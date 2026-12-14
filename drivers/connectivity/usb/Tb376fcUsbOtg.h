// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
// — USB-C OTG Controller & Single-Owner ADSP AltMode (0x800c) Dispatcher:
//   - 100% ABI-compatible upgrade over sealed Tb376fcUsbOtgWifi (all 38 symbols preserved)
//   - Sole owner of PMIC_RTR_ADSP_APPS owner=0x800b (UCSI v2) AND owner=0x800c (DP Alt-Mode):
//       * Sends ALTMODE_PAN_EN (0x10) once upon GLINK mux link-up
//       * Decodes 32-byte USBC_NOTIFY_IND (0xFF010016) with Pin F multi-func fix
//       * Immediately sends ALTMODE_PAN_ACK (0x11) after every 0xFF010016 indication
//       * Dispatches decoded DP Alt-Mode events to registered DP Alt-Mode callback
//   - Hardened USB-C OTG Host role switching strictly gated behind tb376fc-usb-otg-host=1
//     (default 0 = passive Device-safe, 100% preserving PC USB 2.0 debug/NCM mode!)
//   - Exports tb376fc_usbc_vbus_online + CC role/polarity/host telemetry globals
// Target OS: iPadOS 27.0.1 (24A446, xnu-12377.121.6, arm64e)

#ifndef TB376FC_USB_OTG_H
#define TB376FC_USB_OTG_H
#ifndef TB376FC_USB_OTG_H
#define TB376FC_USB_OTG_H
#endif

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
enum {
    TB376FC_OTG_OK                     = 0,
    TB376FC_OTG_ERR_ARG                = -1,
    TB376FC_OTG_ERR_MMIO               = -2,
    TB376FC_OTG_ERR_FORBIDDEN_PA       = -3,
    TB376FC_OTG_ERR_READONLY_VIOLATION = -4,
    TB376FC_OTG_ERR_DEVICE_LOCKED      = -5,
    TB376FC_OTG_ERR_HW_ABSENT          = -6,
    TB376FC_OTG_ERR_TIMEOUT            = -7,
    TB376FC_OTG_ERR_PROTO              = -8,
    TB376FC_OTG_ERR_BUF_TOO_SMALL      = -9,
    TB376FC_OTG_ERR_DMA_BOUNDS         = -10,
    TB376FC_OTG_ERR_XHCI_CMD           = -11,
    TB376FC_OTG_ERR_XHCI_XFER          = -12,
    TB376FC_OTG_ERR_NO_DEVICE          = -13,
    TB376FC_OTG_ERR_SMMU_FAULT         = -14,
    TB376FC_OTG_ERR_STATE              = -15,
    TB376FC_OTG_ERR_NOT_READY          = -16,
    TB376FC_OTG_ERR_NOMEM              = -17,
    TB376FC_OTG_ERR_READONLY           = -18
};

// ============================================================================
// Verified SM8735P TB376FC Physical Memory Map & Guarded Exclusions
// ============================================================================
// SPMI Arbiter v7.0.2 Read-Only Windows (STRICTLY 0 writes to CNFG/INTR/CHNLS)
#define TB376FC_OTG_SPMI_CORE_PA           UINT64_C(0x000000000c400000)
#define TB376FC_OTG_SPMI_CORE_SIZE         UINT64_C(0x0000000000003000)
#define TB376FC_OTG_SPMI_OBSRVR_PA         UINT64_C(0x000000000c440000)
#define TB376FC_OTG_SPMI_OBSRVR_SIZE       UINT64_C(0x0000000000080000)

// Forbidden SPMI Mutating Apertures
#define TB376FC_OTG_SPMI_CNFG_PA           UINT64_C(0x000000000c42d000)
#define TB376FC_OTG_SPMI_CNFG_SIZE         UINT64_C(0x0000000000004000)
#define TB376FC_OTG_SPMI_INTR_PA           UINT64_C(0x000000000c4c0000)
#define TB376FC_OTG_SPMI_INTR_SIZE         UINT64_C(0x0000000000010000)
#define TB376FC_OTG_SPMI_CHNLS_PA          UINT64_C(0x000000000c500000)
#define TB376FC_OTG_SPMI_CHNLS_SIZE        UINT64_C(0x0000000000400000)

// Forbidden Carveouts, USB 2.0 Kill BCRs & Non-SM8735 Addresses
#define TB376FC_OTG_DISP_RDUMP_BEGIN       UINT64_C(0x00000000fc800000)
#define TB376FC_OTG_DISP_RDUMP_END         UINT64_C(0x00000000fd000000)
#define TB376FC_OTG_SPLASH_MAP_END         UINT64_C(0x00000000ff400000)
#define TB376FC_OTG_HIGH_DRAM_RESV_BEGIN   UINT64_C(0x00000009f4110000)
#define TB376FC_OTG_HIGH_DRAM_RESV_END     UINT64_C(0x0000000a00000000)
#define TB376FC_OTG_TLMM_XPU_BEGIN         UINT64_C(0x000000000f000000)
#define TB376FC_OTG_TLMM_XPU_END           UINT64_C(0x000000000f200000)
#define TB376FC_OTG_LEGACY_QMP0_PA         UINT64_C(0x000000000a6eb000)
#define TB376FC_OTG_LEGACY_QMP1_PA         UINT64_C(0x000000000aec2000)
#define TB376FC_OTG_LEGACY_QMP_SIZE        UINT64_C(0x0000000000003000)

// ABSOLUTE HARDWARE SAFETY: USB 2.0 kill BCRs & eUSB2 clkref (NEVER assert!)
#define TB376FC_OTG_FORBID_USB30_BCR_PA    UINT64_C(0x0000000000139000)
#define TB376FC_OTG_FORBID_QUSB2_BCR_PA    UINT64_C(0x0000000000112000)
#define TB376FC_OTG_FORBID_USB2_CLKREF_PA  UINT64_C(0x0000000001fbf004)

// DMA Limits (SM8735P 36-bit physical RAM over apps_smmu SID 0x40; DMA32 preserved for parity)
#define TB376FC_OTG_DMA32_LIMIT            UINT64_C(0x0000000100000000)
#define TB376FC_OTG_DMA32_PAGE_MASK        UINT64_C(0x00000000fffff000)
#define TB376FC_OTG_DMA36_LIMIT            UINT64_C(0x0000001000000000)
#define TB376FC_OTG_DMA36_PAGE_MASK        UINT64_C(0x0000000ffffff000)

// SM8735P DWC3 3.11a, QSCRATCH, PHYs, GCC & APPS SMMU
#define TB376FC_OTG_DWC3_BASE_PA           UINT64_C(0x000000000a600000)
#define TB376FC_OTG_DWC3_CORE_SIZE         UINT64_C(0x000000000000d93c)
#define TB376FC_OTG_DWC3_WINDOW_SIZE       UINT64_C(0x000000000000e000)
#define TB376FC_OTG_DWC3_WRAPPER_SIZE      UINT64_C(0x0000000000100000)
#define TB376FC_OTG_QSCRATCH_PAGE_PA       UINT64_C(0x000000000a6f8000)
#define TB376FC_OTG_QSCRATCH_BASE_PA       UINT64_C(0x000000000a6f8800)
#define TB376FC_OTG_EUSB2_PHY_PA           UINT64_C(0x00000000088e3000)
#define TB376FC_OTG_EUSB2_PHY_SIZE         UINT64_C(0x0000000000000154)
#define TB376FC_OTG_QMP_DP_PHY_PA          UINT64_C(0x00000000088e8000)
#define TB376FC_OTG_QMP_DP_PHY_SIZE        UINT64_C(0x0000000000003000)
#define TB376FC_OTG_APPS_SMMU_PA           UINT64_C(0x0000000015000000)
#define TB376FC_OTG_APPS_SMMU_SIZE         UINT64_C(0x0000000000100000)
#define TB376FC_OTG_SMMU_SID               UINT32_C(0x40)
#define TB376FC_OTG_DWC3_GIC_SPI           UINT32_C(0x85)
#define TB376FC_OTG_DWC3_GIC_INTID         UINT32_C(165)
#define TB376FC_OTG_NUM_HC_INTERRUPTERS    UINT32_C(3)

// GCC USB Clocks (RO inspection)
#define TB376FC_OTG_GCC_BASE_PA            UINT64_C(0x0000000000100000)
#define TB376FC_OTG_GCC_USB30_BCR          UINT32_C(0x39000)
#define TB376FC_OTG_GCC_USB30_GDSCR        UINT32_C(0x39004)
#define TB376FC_OTG_GCC_USB30_MASTER_CBCR  UINT32_C(0x39018)
#define TB376FC_OTG_GCC_CFG_NOC_CBCR       UINT32_C(0x39090)
#define TB376FC_OTG_GCC_AGGRE_CBCR         UINT32_C(0x39094)

// ============================================================================
// SPMI v7.0.2 Observer RO & Type-C Peripheral Constants
// ============================================================================
#define TB376FC_OTG_ARB_V7_MIN             UINT32_C(0x70000000)
#define TB376FC_OTG_ARB_V7_MAX_EXCL        UINT32_C(0x80000000)
#define TB376FC_OTG_ARB_V7_APID_MAP        UINT32_C(0x2000)
#define TB376FC_OTG_ARB_V7_MAX_APIDS       UINT32_C(1024)
#define TB376FC_OTG_ARB_V7_OBS_EE0         UINT32_C(0x0000)
#define TB376FC_OTG_ARB_V7_OBS_STRIDE      UINT32_C(0x0020)
#define TB376FC_OTG_ARB_V7_CHNL_STRIDE     UINT32_C(0x1000)
#define TB376FC_OTG_ARB_OP_EXT_WRITEL      UINT32_C(0)
#define TB376FC_OTG_ARB_OP_EXT_READL       UINT32_C(1)

#define TB376FC_OTG_PPID_SDAM71_USB_MODE   UINT16_C(0x00b6) // PMK8550 SID 0
#define TB376FC_OTG_PPID_SCHG_USB          UINT16_C(0x0713) // PM7550BA SID 7
#define TB376FC_OTG_PPID_SCHG_TYPEC        UINT16_C(0x0715) // PM7550BA SID 7
#define TB376FC_OTG_PPID_EUSB2_REPEATER    UINT16_C(0x07fd) // PM7550BA SID 7

#define TB376FC_OTG_REG_PERPH_TYPE         UINT8_C(0x04)
#define TB376FC_OTG_REG_PERPH_SUBTYPE      UINT8_C(0x05)
#define TB376FC_OTG_SDAM_REG_USB_MODE      UINT8_C(0x50)
#define TB376FC_OTG_SCHG_USB_INT_RT_STS    UINT8_C(0x10)
#define TB376FC_OTG_TYPEC_REG_SNK_STATUS   UINT8_C(0x06)
#define TB376FC_OTG_TYPEC_REG_SRC_STATUS   UINT8_C(0x08)
#define TB376FC_OTG_TYPEC_REG_SM_STATUS    UINT8_C(0x09)
#define TB376FC_OTG_TYPEC_REG_MISC_STATUS  UINT8_C(0x0b)
// PM7550BA eUSB2 Repeater (0x07fd) Host vs Device init, reset, DT tuning & status registers
// (stock phy-msm-snps-eusb2.ko + repeater-qti-pmic-eusb2.ko + running.dts:9654)
#define TB376FC_OTG_EUSB2_REP_STATUS           UINT8_C(0x08)
#define TB376FC_OTG_EUSB2_REP_STATUS_READY     UINT8_C(0x80)
#define TB376FC_OTG_EUSB2_REP_EN_CTL1          UINT8_C(0x46)
#define TB376FC_OTG_EUSB2_REP_EN_CTL1_EN       UINT8_C(0x80)
#define TB376FC_OTG_EUSB2_REP_TUNE_IUSB2       UINT8_C(0x51)
#define TB376FC_OTG_EUSB2_REP_TUNE_IUSB2_VAL   UINT8_C(0x07)
#define TB376FC_OTG_EUSB2_REP_TUNE_HS_DISC     UINT8_C(0x53)
#define TB376FC_OTG_EUSB2_REP_TUNE_HS_DISC_VAL UINT8_C(0x02)
#define TB376FC_OTG_EUSB2_REP_TUNE_RES_FSDIF     UINT8_C(0x54)
#define TB376FC_OTG_EUSB2_REP_TUNE_RES_FSDIF_VAL UINT8_C(0x01)
#define TB376FC_OTG_EUSB2_REP_TUNE_PREEM       UINT8_C(0x57)
#define TB376FC_OTG_EUSB2_REP_TUNE_PREEM_VAL   UINT8_C(0x06)
#define TB376FC_OTG_EUSB2_REP_TUNE_SQUELCH     UINT8_C(0x59)
#define TB376FC_OTG_EUSB2_REP_TUNE_SQUELCH_VAL UINT8_C(0x04)
#define TB376FC_OTG_EUSB2_REP_FORCE_EN5        UINT8_C(0xe8)
#define TB376FC_OTG_EUSB2_REP_FORCE_VAL5       UINT8_C(0xed)
#define TB376FC_OTG_EUSB2_REP_F_CLK_19P2M      UINT8_C(0x40)

// ============================================================================
// ADSP PMIC_RTR_ADSP_APPS GLINK UCSI v2 (0x800b) & AltMode (0x800c)
// ============================================================================
#define TB376FC_OTG_GLINK_CHAN_PMIC_RTR    "PMIC_RTR_ADSP_APPS"
#define TB376FC_OTG_GLINK_OWNER_UCSI       UINT32_C(0x800b)
#define TB376FC_OTG_GLINK_OWNER_ALTMODE    UINT32_C(0x800c)
#define TB376FC_OTG_GLINK_TYPE_REQ_RESP    UINT32_C(0x0001)
#define TB376FC_OTG_GLINK_TYPE_NOTIFY      UINT32_C(0x0002)

#define TB376FC_OTG_UCSI_OP_READ_BUF       UINT32_C(0x0011)
#define TB376FC_OTG_UCSI_OP_WRITE_BUF      UINT32_C(0x0012)
#define TB376FC_OTG_UCSI_OP_NOTIFY_IND     UINT32_C(0x0013)

#define TB376FC_OTG_ALT_OP_CMD_WRITE_REQ   UINT32_C(0x0015)
#define TB376FC_OTG_ALT_OP_NOTIFY_IND      UINT32_C(0x0016)
#define TB376FC_OTG_ALT_CMD_PAN_EN         UINT32_C(0x0010)
#define TB376FC_OTG_ALT_CMD_PAN_ACK        UINT32_C(0x0011)
#define TB376FC_OTG_ALT_SVID_DP            UINT16_C(0xff01)
#define TB376FC_OTG_ALT_OPCODE_DP_NOTIFY   UINT32_C(0xff010016)
#define TB376FC_OTG_ALT_PAN_PKT_BYTES      UINT32_C(24)
#define TB376FC_OTG_ALT_NOTIFY_PKT_BYTES   UINT32_C(32)

#define TB376FC_OTG_UCSI_CMD_PPM_RESET                UINT8_C(0x01)
#define TB376FC_OTG_UCSI_CMD_CANCEL                   UINT8_C(0x02)
#define TB376FC_OTG_UCSI_CMD_CONNECTOR_RESET          UINT8_C(0x03)
#define TB376FC_OTG_UCSI_CMD_ACK_CC_CI                UINT8_C(0x04)
#define TB376FC_OTG_UCSI_CMD_SET_NOTIFICATION_ENABLE  UINT8_C(0x05)
#define TB376FC_OTG_UCSI_CMD_GET_CAPABILITY           UINT8_C(0x06)
#define TB376FC_OTG_UCSI_CMD_GET_CONNECTOR_CAPABILITY UINT8_C(0x07)
#define TB376FC_OTG_UCSI_CMD_SET_CCOM                 UINT8_C(0x08)
#define TB376FC_OTG_UCSI_CMD_SET_UOR                  UINT8_C(0x09)
#define TB376FC_OTG_UCSI_CMD_SET_PDM                  UINT8_C(0x0a)
#define TB376FC_OTG_UCSI_CMD_SET_PDR                  UINT8_C(0x0b)
#define TB376FC_OTG_UCSI_CMD_GET_ALTERNATE_MODES      UINT8_C(0x0c)
#define TB376FC_OTG_UCSI_CMD_GET_CAM_SUPPORTED        UINT8_C(0x0d)
#define TB376FC_OTG_UCSI_CMD_GET_CURRENT_CAM          UINT8_C(0x0e)
#define TB376FC_OTG_UCSI_CMD_SET_NEW_CAM              UINT8_C(0x0f)
#define TB376FC_OTG_UCSI_CMD_GET_PDOS                 UINT8_C(0x10)
#define TB376FC_OTG_UCSI_CMD_GET_CABLE_PROPERTY       UINT8_C(0x11)
#define TB376FC_OTG_UCSI_CMD_GET_CONNECTOR_STATUS     UINT8_C(0x12)
#define TB376FC_OTG_UCSI_CMD_GET_ERROR_STATUS         UINT8_C(0x13)
#define TB376FC_OTG_UCSI_CMD_SET_SINK_PATH            UINT8_C(0x1c)

// Default UCSI SET_NOTIFICATION_ENABLE mask (Linux ucsi_qti_glink.ko standard):
// Satisfies TB376FC ADSP adsp.b17 (NotifyEn & 0x5804) == 0x5804 required for PPM Init Complete ->
// DPM evt=0x0a -> dpm_request_dp_contract(), plus CommandComplete (bit 0) & ConnectChange (bit 14).
#define TB376FC_OTG_UCSI_NOTIFY_EN_DP_MASK UINT16_C(0xdbf7)
#define TB376FC_OTG_UCSI_NOTIFY_EN_ADSP_REQ UINT16_C(0x5804)

// UCSI SET_UOR / SET_PDR role payload flags (UCSI v2 Table 4-35 / 4-37)
#define TB376FC_OTG_UCSI_UOR_DFP           UINT64_C(0x01)
#define TB376FC_OTG_UCSI_UOR_UFP           UINT64_C(0x02)
#define TB376FC_OTG_UCSI_UOR_ACCEPT_SWAP   UINT64_C(0x04)
#define TB376FC_OTG_UCSI_PDR_SOURCE        UINT64_C(0x01)
#define TB376FC_OTG_UCSI_PDR_SINK          UINT64_C(0x02)
#define TB376FC_OTG_UCSI_PDR_ACCEPT_SWAP   UINT64_C(0x04)

// ============================================================================
// Synopsys DWC3 3.11a & xHCI Register Offsets (Base: 0x0a600000)
// ============================================================================
#define TB376FC_OTG_DWC3_GSBUSCFG0         UINT32_C(0xc100)
#define TB376FC_OTG_DWC3_GSBUSCFG1         UINT32_C(0xc104)
#define TB376FC_OTG_DWC3_GCTL              UINT32_C(0xc110)
#define TB376FC_OTG_DWC3_GSTS              UINT32_C(0xc118)
#define TB376FC_OTG_DWC3_GUCTL1            UINT32_C(0xc11c)
#define TB376FC_OTG_DWC3_GSNPSID           UINT32_C(0xc120)
#define TB376FC_OTG_DWC3_GUSB2PHYCFG0      UINT32_C(0xc200)
#define TB376FC_OTG_DWC3_GUSB3PIPECTL0     UINT32_C(0xc2c0)
#define TB376FC_OTG_DWC3_GUCTL3            UINT32_C(0xc60c)
#define TB376FC_OTG_DWC3_DCFG              UINT32_C(0xc700)
#define TB376FC_OTG_DWC3_DCTL              UINT32_C(0xc704)
#define TB376FC_OTG_DWC3_DEVTEN            UINT32_C(0xc708)
#define TB376FC_OTG_DWC3_DSTS              UINT32_C(0xc70c)

#define TB376FC_OTG_DWC3_GSNPSID_3110      UINT32_C(0x33313130)
#define TB376FC_OTG_DWC3_GCTL_DSBLCLKGTNG  (UINT32_C(1) << 0)
#define TB376FC_OTG_DWC3_GCTL_CORESOFTRST  (UINT32_C(1) << 11)
#define TB376FC_OTG_DWC3_GCTL_PRTCAP_SHIFT 12U
#define TB376FC_OTG_DWC3_GCTL_PRTCAP_MASK  (UINT32_C(3) << 12)
#define TB376FC_OTG_DWC3_PRTCAP_HOST       UINT32_C(1)
#define TB376FC_OTG_DWC3_PRTCAP_DEVICE     UINT32_C(2)
#define TB376FC_OTG_DWC3_PRTCAP_OTG        UINT32_C(3)

#define TB376FC_OTG_DWC3_GSTS_CURMOD_MASK  UINT32_C(0x3)
#define TB376FC_OTG_DWC3_CURMOD_DEVICE     UINT32_C(0)
#define TB376FC_OTG_DWC3_CURMOD_HOST       UINT32_C(1)

#define TB376FC_OTG_DWC3_GUSB2PHY_SUSPHY     (UINT32_C(1) << 6)
#define TB376FC_OTG_DWC3_GUSB2PHY_ENBLSLPM   (UINT32_C(1) << 8)
#define TB376FC_OTG_DWC3_GUSB2PHY_PHYSOFTRST (UINT32_C(1) << 31)
#define TB376FC_OTG_DWC3_GUSB3PIPE_SUSPHY    (UINT32_C(1) << 17)
#define TB376FC_OTG_DWC3_GUSB3PIPE_PHYSOFTRST (UINT32_C(1) << 31)
#define TB376FC_OTG_DWC3_GUCTL1_HOST_QUIRK_B8  (UINT32_C(1) << 8)
#define TB376FC_OTG_DWC3_GUCTL1_HOST_QUIRK_B10 (UINT32_C(1) << 10)
#define TB376FC_OTG_DWC3_GUCTL1_IP_GAP_MASK    UINT32_C(0x00e00000)
#define TB376FC_OTG_DWC3_GUCTL1_IP_GAP_1       UINT32_C(0x00200000)
#define TB376FC_OTG_DWC3_GUCTL3_HOST_B16       (UINT32_C(1) << 16)
#define TB376FC_OTG_DWC3_DCTL_RUN_STOP     (UINT32_C(1) << 31)
#define TB376FC_OTG_DWC3_DSTS_DEVCTRLHLT   (UINT32_C(1) << 22)

// xHCI Address Device BSR (Block Set Address Request, xHCI §6.4.3.4) & Escalation Ladder
#define TB376FC_XHCI_ADDR_DEV_BSR          (UINT32_C(1) << 9)
#define TB376FC_OTG_LADDER_MAX_ATTEMPTS    UINT32_C(5)
#define TB376FC_OTG_LADDER_BACKOFF_POLLS   UINT32_C(30)
#define TB376FC_OTG_T_RSTRCY_MS            UINT32_C(15)
#define TB376FC_OTG_T_SETADDR_MS           UINT32_C(5)

// QSCRATCH VBUS override registers (verified from TB376FC stock dwc3-msm.ko)
#define TB376FC_OTG_QSCRATCH_HS_PHY_CTRL_PA UINT64_C(0x000000000a6f8810)
#define TB376FC_OTG_QSCRATCH_SS_PHY_CTRL_PA UINT64_C(0x000000000a6f8830)
#define TB376FC_OTG_QSCRATCH_HS_VBUS_VALID  (UINT32_C(1) << 20)
#define TB376FC_OTG_QSCRATCH_HS_SW_SESSVLD  (UINT32_C(1) << 28)
#define TB376FC_OTG_QSCRATCH_SS_LANE0_PWR   (UINT32_C(1) << 24)

// xHCI Capability Registers
#define TB376FC_XHCI_CAP_CAPLENGTH_VER     UINT32_C(0x00)
#define TB376FC_XHCI_CAP_HCSPARAMS1        UINT32_C(0x04)
#define TB376FC_XHCI_CAP_HCSPARAMS2        UINT32_C(0x08)
#define TB376FC_XHCI_CAP_HCSPARAMS3        UINT32_C(0x0c)
#define TB376FC_XHCI_CAP_HCCPARAMS1        UINT32_C(0x10)
#define TB376FC_XHCI_CAP_DBOFF             UINT32_C(0x14)
#define TB376FC_XHCI_CAP_RTSOFF            UINT32_C(0x18)

// xHCI Operational Register Offsets (from opBase = CAPLENGTH)
#define TB376FC_XHCI_OP_USBCMD             UINT32_C(0x00)
#define TB376FC_XHCI_OP_USBSTS             UINT32_C(0x04)
#define TB376FC_XHCI_OP_PAGESIZE           UINT32_C(0x08)
#define TB376FC_XHCI_OP_DNCTRL             UINT32_C(0x14)
#define TB376FC_XHCI_OP_CRCR_LO            UINT32_C(0x18)
#define TB376FC_XHCI_OP_CRCR_HI            UINT32_C(0x1c)
#define TB376FC_XHCI_OP_DCBAAP_LO          UINT32_C(0x30)
#define TB376FC_XHCI_OP_DCBAAP_HI          UINT32_C(0x34)
#define TB376FC_XHCI_OP_CONFIG             UINT32_C(0x38)
#define TB376FC_XHCI_OP_PORTSC(portIdx)    (UINT32_C(0x400) + (UINT32_C(0x10) * (portIdx)))

// xHCI Runtime Interrupter 0 Offsets (from rtBase = RTSOFF)
#define TB376FC_XHCI_RT_IMAN(i)            (UINT32_C(0x20) + (UINT32_C(0x20) * (i)) + UINT32_C(0x00))
#define TB376FC_XHCI_RT_IMOD(i)            (UINT32_C(0x20) + (UINT32_C(0x20) * (i)) + UINT32_C(0x04))
#define TB376FC_XHCI_RT_ERSTSZ(i)          (UINT32_C(0x20) + (UINT32_C(0x20) * (i)) + UINT32_C(0x08))
#define TB376FC_XHCI_RT_ERSTBA_LO(i)       (UINT32_C(0x20) + (UINT32_C(0x20) * (i)) + UINT32_C(0x10))
#define TB376FC_XHCI_RT_ERSTBA_HI(i)       (UINT32_C(0x20) + (UINT32_C(0x20) * (i)) + UINT32_C(0x14))
#define TB376FC_XHCI_RT_ERDP_LO(i)         (UINT32_C(0x20) + (UINT32_C(0x20) * (i)) + UINT32_C(0x18))
#define TB376FC_XHCI_RT_ERDP_HI(i)         (UINT32_C(0x20) + (UINT32_C(0x20) * (i)) + UINT32_C(0x1c))

// xHCI Bit Definitions
#define TB376FC_XHCI_CMD_RS                (UINT32_C(1) << 0)
#define TB376FC_XHCI_CMD_HCRST             (UINT32_C(1) << 1)
#define TB376FC_XHCI_CMD_INTE              (UINT32_C(1) << 2)
#define TB376FC_XHCI_CMD_HSEE              (UINT32_C(1) << 3)

#define TB376FC_XHCI_STS_HCH               (UINT32_C(1) << 0)
#define TB376FC_XHCI_STS_HSE               (UINT32_C(1) << 2)
#define TB376FC_XHCI_STS_EINT              (UINT32_C(1) << 3)
#define TB376FC_XHCI_STS_PCD               (UINT32_C(1) << 4)
#define TB376FC_XHCI_STS_CNR               (UINT32_C(1) << 11)

#define TB376FC_XHCI_CRCR_RCS              (UINT32_C(1) << 0)
#define TB376FC_XHCI_IMAN_IP               (UINT32_C(1) << 0)
#define TB376FC_XHCI_IMAN_IE               (UINT32_C(1) << 1)
#define TB376FC_XHCI_ERDP_EHB              (UINT32_C(1) << 3)

#define TB376FC_XHCI_PORTSC_CCS            (UINT32_C(1) << 0)
#define TB376FC_XHCI_PORTSC_PED            (UINT32_C(1) << 1)
#define TB376FC_XHCI_PORTSC_PR             (UINT32_C(1) << 4)
#define TB376FC_XHCI_PORTSC_PLS_SHIFT      5U
#define TB376FC_XHCI_PORTSC_PLS_MASK       (UINT32_C(0xf) << 5)
#define TB376FC_XHCI_PORTSC_PP             (UINT32_C(1) << 9)
#define TB376FC_XHCI_PORTSC_SPEED_SHIFT    10U
#define TB376FC_XHCI_PORTSC_SPEED_MASK     (UINT32_C(0xf) << 10)
#define TB376FC_XHCI_PORTSC_CSC            (UINT32_C(1) << 17)
#define TB376FC_XHCI_PORTSC_PEC            (UINT32_C(1) << 18)
#define TB376FC_XHCI_PORTSC_WRC            (UINT32_C(1) << 19)
#define TB376FC_XHCI_PORTSC_OCC            (UINT32_C(1) << 20)
#define TB376FC_XHCI_PORTSC_PRC            (UINT32_C(1) << 21)
#define TB376FC_XHCI_PORTSC_PLC            (UINT32_C(1) << 22)
#define TB376FC_XHCI_PORTSC_CEC            (UINT32_C(1) << 23)
#define TB376FC_XHCI_PORTSC_W1C_MASK       UINT32_C(0x00fe0000)
#define TB376FC_XHCI_PORTSC_PRESERVE_MASK  UINT32_C(0x0e00c200)

// xHCI Speeds
#define TB376FC_XHCI_SPEED_FS              UINT32_C(1)
#define TB376FC_XHCI_SPEED_LS              UINT32_C(2)
#define TB376FC_XHCI_SPEED_HS              UINT32_C(3)
#define TB376FC_XHCI_SPEED_SS              UINT32_C(4)
#define TB376FC_XHCI_SPEED_SSP             UINT32_C(5)

// xHCI TRB Types
#define TB376FC_XHCI_TRB_NORMAL            UINT32_C(1)
#define TB376FC_XHCI_TRB_SETUP_STAGE       UINT32_C(2)
#define TB376FC_XHCI_TRB_DATA_STAGE        UINT32_C(3)
#define TB376FC_XHCI_TRB_STATUS_STAGE      UINT32_C(4)
#define TB376FC_XHCI_TRB_LINK              UINT32_C(6)
#define TB376FC_XHCI_TRB_ENABLE_SLOT       UINT32_C(9)
#define TB376FC_XHCI_TRB_DISABLE_SLOT      UINT32_C(10)
#define TB376FC_XHCI_TRB_ADDRESS_DEVICE    UINT32_C(11)
#define TB376FC_XHCI_TRB_CONFIG_EP         UINT32_C(12)
#define TB376FC_XHCI_TRB_EVAL_CTX          UINT32_C(13)
#define TB376FC_XHCI_TRB_RESET_EP          UINT32_C(14)
#define TB376FC_XHCI_TRB_STOP_EP           UINT32_C(15)
#define TB376FC_XHCI_TRB_SET_TR_DEQ        UINT32_C(16)
#define TB376FC_XHCI_TRB_NOOP_CMD          UINT32_C(23)
#define TB376FC_XHCI_TRB_EVT_TRANSFER      UINT32_C(32)
#define TB376FC_XHCI_TRB_EVT_CMD_COMP      UINT32_C(33)
#define TB376FC_XHCI_TRB_EVT_PORT_CHANGE   UINT32_C(34)

// xHCI Completion Codes
#define TB376FC_XHCI_CC_SUCCESS            UINT32_C(1)
#define TB376FC_XHCI_CC_BABBLE             UINT32_C(3)
#define TB376FC_XHCI_CC_XACT_ERR           UINT32_C(4)
#define TB376FC_XHCI_CC_TRB_ERR            UINT32_C(5)
#define TB376FC_XHCI_CC_STALL              UINT32_C(6)
#define TB376FC_XHCI_CC_SHORT_PACKET       UINT32_C(13)
#define TB376FC_XHCI_CC_RING_UNDERRUN      UINT32_C(15)
#define TB376FC_XHCI_CC_RING_OVERRUN       UINT32_C(16)
#define TB376FC_XHCI_CC_SPLIT_XACT_ERR     UINT32_C(36)

// xHCI Ring & Arena Dimensions (all packed cleanly in a 64 KiB 32-bit DMA arena)
#define TB376FC_XHCI_MAX_SLOTS             UINT32_C(8)
#define TB376FC_XHCI_MAX_PORTS             UINT32_C(8)
#define TB376FC_XHCI_MAX_SCRATCHPADS       UINT32_C(4)
#define TB376FC_XHCI_CMD_RING_TRBS         UINT32_C(32)
#define TB376FC_XHCI_EVT_RING_TRBS         UINT32_C(64)
#define TB376FC_XHCI_XFER_RING_TRBS        UINT32_C(32)
#define TB376FC_XHCI_DMA_ARENA_BYTES       UINT32_C(65536)

// USB Standard / Class Constants
#define TB376FC_USB_DESC_DEVICE            UINT8_C(0x01)
#define TB376FC_USB_DESC_CONFIG            UINT8_C(0x02)
#define TB376FC_USB_DESC_INTERFACE         UINT8_C(0x04)
#define TB376FC_USB_DESC_ENDPOINT          UINT8_C(0x05)
#define TB376FC_USB_DESC_HID               UINT8_C(0x21)
#define TB376FC_USB_DESC_HID_REPORT        UINT8_C(0x22)
#define TB376FC_USB_DESC_HUB               UINT8_C(0x29)
#define TB376FC_USB_DESC_SS_HUB            UINT8_C(0x2a)

#define TB376FC_USB_CLASS_HID              UINT8_C(0x03)
#define TB376FC_USB_HID_SUBCLASS_BOOT      UINT8_C(0x01)
#define TB376FC_USB_HID_PROTO_KEYBOARD     UINT8_C(0x01)
#define TB376FC_USB_HID_PROTO_MOUSE        UINT8_C(0x02)

#define TB376FC_USB_CLASS_MSC              UINT8_C(0x08)
#define TB376FC_USB_MSC_SUBCLASS_SCSI      UINT8_C(0x06)
#define TB376FC_USB_MSC_PROTO_BOT          UINT8_C(0x50)

#define TB376FC_USB_CLASS_HUB              UINT8_C(0x09)
#define TB376FC_USB_HUB_FEAT_PORT_RESET    UINT16_C(4)
#define TB376FC_USB_HUB_FEAT_PORT_POWER    UINT16_C(8)
#define TB376FC_USB_HUB_FEAT_C_PORT_CONN   UINT16_C(16)
#define TB376FC_USB_HUB_FEAT_C_PORT_ENABLE UINT16_C(17)
#define TB376FC_USB_HUB_FEAT_C_PORT_RESET  UINT16_C(20)
#define TB376FC_USB_HUB_REQ_SET_DEPTH      UINT8_C(0x0c)
#define TB376FC_USB_HUB_PORT_STS_CONN      UINT16_C(0x0001)
#define TB376FC_USB_HUB_PORT_STS_ENABLE    UINT16_C(0x0002)
#define TB376FC_USB_HUB_PORT_STS_RESET     UINT16_C(0x0010)
#define TB376FC_USB_HUB_PORT_STS_POWER     UINT16_C(0x0100)
#define TB376FC_USB_HUB_PORT_STS_LS        UINT16_C(0x0200)
#define TB376FC_USB_HUB_PORT_STS_HS        UINT16_C(0x0400)
#define TB376FC_USB_HUB_MAX_DOWNSTREAM     UINT32_C(4)
#define TB376FC_USB_HUB_MAX_DEPTH          UINT8_C(2)

#define TB376FC_USB_MSC_CBW_SIG            UINT32_C(0x43425355) // "USBC"
#define TB376FC_USB_MSC_CSW_SIG            UINT32_C(0x53425355) // "USBS"
#define TB376FC_USB_MSC_BOT_MAX_CHUNK      UINT32_C(4096)

#define TB376FC_OTG_HID_KBD_REPORT_ID      UINT8_C(0x01)
#define TB376FC_OTG_HID_KBD_REPORT_BYTES   UINT32_C(9)
#define TB376FC_OTG_HID_MOUSE_REPORT_ID    UINT8_C(0x02)
#define TB376FC_OTG_HID_MOUSE_REPORT_BYTES UINT32_C(7)
#define TB376FC_OTG_HID_MOUSE_BURST_MAX    UINT32_C(4)

// ============================================================================
// Enumerations & Data Structures
// ============================================================================
typedef enum {
    TB376FC_OTG_CC_NONE = 0,
    TB376FC_OTG_CC_CC1  = 1,
    TB376FC_OTG_CC_CC2  = 2
} Tb376fcOtgCcPolarity;

typedef enum {
    TB376FC_OTG_ROLE_NONE       = 0,
    TB376FC_OTG_ROLE_SINK_UFP   = 1, // Upstream PC Host detected (Rp) -> Device Mode
    TB376FC_OTG_ROLE_SOURCE_DFP = 2, // Downstream Peripheral detected (Rd) -> Host OTG Candidate
    TB376FC_OTG_ROLE_AUDIO_ACC  = 3, // Ra/Ra Audio Accessory
    TB376FC_OTG_ROLE_DEBUG_ACC  = 4  // Rd/Rd Debug Accessory
} Tb376fcOtgCcRole;

typedef enum {
    TB376FC_OTG_RP_NONE        = 0,
    TB376FC_OTG_RP_DEFAULT_USB = 1,
    TB376FC_OTG_RP_1500MA        = 2,
    TB376FC_OTG_RP_3P0A        = 3
} Tb376fcOtgRpLevel;

typedef enum {
    TB376FC_OTG_DEV_KIND_UNKNOWN = 0,
    TB376FC_OTG_DEV_KIND_HID_KBD = 1,
    TB376FC_OTG_DEV_KIND_HID_MOUSE = 2,
    TB376FC_OTG_DEV_KIND_HID_OTHER = 3,
    TB376FC_OTG_DEV_KIND_MSC_BOT = 4,
    TB376FC_OTG_DEV_KIND_HUB = 5
} Tb376fcOtgDeviceKind;

typedef struct {
    bool usbDbgActive;
    bool usbNcmActive;
    bool usbOtgOptIn;
    bool usbOtgAllowSwap;
    uint32_t pollMs;
} Tb376fcOtgBootConfig;

typedef struct {
    void *ctx;
    int (*readCore32)(void *ctx, uint32_t coreOff, uint32_t *outVal);
    int (*readObs32)(void *ctx, uint32_t obsOff, uint32_t *outVal);
    int (*writeObsCmd32)(void *ctx, uint32_t obsCmdOff, uint32_t cmdVal);
    void (*udelay)(void *ctx, uint32_t usec);
} Tb376fcOtgSpmiOps;

typedef struct {
    bool initialized;
    uint32_t arbVersion;
    uint32_t apidMapOff;
    uint32_t maxApids;
    uint32_t obsEeOff;
    uint32_t obsStride;
    int32_t apidSdam71;
    int32_t apidSchgUsb;
    int32_t apidSchgTypec;
    int32_t apidEusb2Rep;
} Tb376fcOtgSpmiLayout;

typedef struct {
    bool valid;
    bool hasSchgTypec;
    bool hasSchgUsb;
    bool hasSdamUsbMode;
    bool hasEusb2Repeater;
    bool attached;
    bool vbusPresent;
    Tb376fcOtgCcPolarity polarity;
    Tb376fcOtgCcRole role;
    Tb376fcOtgRpLevel rpLevel;
    uint8_t rawSnkStatus;
    uint8_t rawSrcStatus;
    uint8_t rawSmStatus;
    uint8_t rawMiscStatus;
    uint8_t rawUsbRtSts;
    uint8_t rawSdamUsbMode;
    uint8_t eusb2PerphType;
    uint8_t eusb2PerphSubtype;
} Tb376fcOtgSpmiSnapshot;

// Decoded DP Alt-Mode event dispatched by sole 0x800c owner -> DP Alt-Mode driver
typedef struct {
    uint8_t portIndex;
    Tb376fcOtgCcPolarity polarity;
    uint8_t pinAssignment; // 0=disc, 1=A, 2=B, 3=C(4L), 4=D(2L+USB3), 5=E(4L), 6=F(2L+USB3)
    uint8_t laneCount;     // 0, 2, or 4
    bool multiFunc;        // true for Pin A/B/D/F (USB3 concurrent), false for Pin C/E (4-lane DP)
    bool hpdHigh;          // bit 6 (0x40) HPD_STATE
    bool hpdIrq;           // bit 7 (0x80) IRQ_HPD short pulse
    uint32_t seq;          // monotonic dispatch counter
} Tb376fcDpAltModeEvent;

typedef void (*Tb376fcDpAltModeNotifyFn)(void *ctx, const Tb376fcDpAltModeEvent *evt);

typedef struct {
    bool hasCapability;
    bool hasConnectorStatus;
    bool hasAltMode;
    uint16_t ucsiVersionBcd;
    uint32_t lastCci;
    uint32_t lastRetCode;
    uint8_t lastPendingCmd;
    uint32_t capAttributes;
    uint8_t numConnectors;
    uint8_t numAltModes;
    uint16_t bcdBcVersion;
    uint16_t bcdPdVersion;
    uint16_t bcdTypecVersion;
    uint16_t statusChangeMask;
    uint8_t powerOpMode;
    bool connected;
    Tb376fcOtgCcRole role;
    bool powerRoleSource;
    bool partnerSupportsUsb;
    bool partnerSupportsAltMode;
    uint32_t rdoRaw;
    uint32_t negotiatedCurrentMa;
    uint8_t altmodePortIndex;
    Tb376fcOtgCcPolarity altmodePolarity;
    uint8_t dpPinAssignment;
    uint8_t dpLaneCount;
    bool dpHpdState;
    bool dpHpdIrq;
    bool usb3SuperSpeedConcurrent;
    // single-owner 0x800c PAN state (appended for compatibility)
    bool altmodePanEnabled;
    uint32_t altmodePanEnAttempts;
    uint32_t altmodePanAckCount;
    uint32_t altmodeNotifyCount;
    uint32_t altmodeDispatchCount;
    // UCSI 0x05/0x10/0x11 decoded telemetry (appended)
    bool notificationEnableSet;
    uint16_t notificationEnableMask;
    bool hasPdos;
    uint8_t pdoCount;
    uint32_t pdos[4];
    uint32_t pdoMaxVoltageMv;
    uint32_t pdoMaxCurrentMa;
    bool hasCableProperty;
    uint16_t cableSpeedMask;
    uint32_t cableCurrentMa;
    bool cableVbusInCable;
    bool cableActive;
    bool cableModeSupport;
    uint8_t cablePlugType;
    uint8_t cableLatency;
    // Live-DP Fix: PAN_EN ACK verification, UCSI init interlock & OTGR diagnostics (appended)
    bool altmodePanAcked;
    uint32_t altmodePanRetryTick;
    uint32_t altmodeRawRxCount;
    bool ucsiNotifEnAfterPanDone;
    bool ucsiLastDiagValid;
    uint32_t ucsiLastDiagCci;
    uint32_t ucsiLastDiagMeta;
    int32_t ucsiLastDiagRc;
} Tb376fcOtgUcsiState;

typedef int (*Tb376fcOtgRepeaterRwFn)(void *ctx, bool isWrite, uint8_t regOff, uint8_t *ioByte);

typedef struct {
    void *ctx;
    int (*read32)(void *ctx, uint64_t physAddr, uint32_t *outVal);
    int (*write32)(void *ctx, uint64_t physAddr, uint32_t val);
    void (*dsb)(void *ctx);
    void (*udelay)(void *ctx, uint32_t usec);
    void (*cacheCleanInvalidate)(void *ctx, void *va, uint64_t pa, size_t bytes);
} Tb376fcOtgMmioOps;

typedef struct {
    void *ctx;
    bool (*muxIsReady)(void *ctx);
    int (*glinkOpen)(void *ctx, const char *channelName, uint32_t ownerFilter, uint16_t *outLcid);
    int (*glinkSend)(void *ctx, uint16_t lcid, const void *payload, uint32_t payloadLen);
    int (*glinkRecv)(void *ctx, uint16_t lcid, uint32_t ownerFilter, void *outBuf, uint32_t outCap, uint32_t *outLen);
} Tb376fcOtgGlinkOps;

typedef struct {
    uint32_t paramLo;
    uint32_t paramHi;
    uint32_t status;
    uint32_t control;
} Tb376fcXhciTrb;

typedef struct {
    uint8_t *virtBase;
    uint64_t physBase;
    uint32_t totalBytes;
} Tb376fcOtgDmaArena;

typedef struct {
    bool     valid;
    bool     hasReportId;
    uint8_t  reportId;
    uint16_t btnBitOff;
    uint8_t  btnCount;
    uint16_t xBitOff;
    uint8_t  xBits;
    bool     xSigned;
    uint16_t yBitOff;
    uint8_t  yBits;
    bool     ySigned;
    uint16_t wheelBitOff;
    uint8_t  wheelBits;
    bool     wheelSigned;
    uint16_t minReportBytes;
} Tb376fcOtgHidMouseLayout;

typedef struct {
    uint8_t buttons;
    int16_t dx;
    int16_t dy;
    int8_t  wheel;
} Tb376fcOtgMouseSample;

typedef struct {
    bool valid;
    uint8_t slotId;
    uint8_t portNum; // 1-based root hub port
    uint8_t speed;   // TB376FC_XHCI_SPEED_*
    uint8_t configValue;
    uint16_t bcdUsb;
    uint16_t vendorId;
    uint16_t productId;
    uint16_t bcdDevice;
    uint8_t devClass;
    uint8_t devSubClass;
    uint8_t devProtocol;
    uint16_t ep0Mps;
    uint8_t numInterfaces;
    uint8_t ifaceNum;
    uint8_t ifaceClass;
    uint8_t ifaceSubClass;
    uint8_t ifaceProtocol;
    Tb376fcOtgDeviceKind kind;
    // HID Boot Endpoint
    uint8_t hidIntInEp;
    uint16_t hidIntInMps;
    uint8_t hidIntInInterval;
    uint16_t hidReportDescLen;
    // MSC BOT Endpoints
    uint8_t mscBulkInEp;
    uint16_t mscBulkInMps;
    uint8_t mscBulkOutEp;
    uint16_t mscBulkOutMps;
    uint8_t mscMaxLun;
    // Per-device transfer ring states (EP0 + up to 2 data endpoints)
    uint32_t ep0EnqIdx;
    uint8_t ep0Cycle;
    uint32_t dataInEnqIdx;
    uint8_t dataInCycle;
    uint32_t dataOutEnqIdx;
    uint8_t dataOutCycle;
    // USB Hub (class 0x09) & non-blocking HID poll extensions (appended)
    bool isHub;
    uint8_t hubNumPorts;
    uint16_t hubPwrOn2PwrGoodMs;
    uint8_t hubTtThinkTime;
    uint8_t hubIntInEp;
    uint16_t hubIntInMps;
    uint8_t hubIntInInterval;
    uint8_t parentSlotId;
    uint8_t parentPortNum;
    uint8_t parentSpeed;
    uint8_t rootHubPortNum;
    uint32_t routeString;
    bool hidInPending;
    bool hidEvtReady;
    uint32_t hidEvtActualLen;
    uint8_t hidLastRaw[8];
    // Composite Dual-HID, Tier-2 Hub Cascade, TT & Stall Recovery (appended)
    uint8_t hubDepth;
    uint8_t ttHubSlotId;
    uint8_t ttPortNum;
    uint16_t hubIgnoredPortMask;
    bool hidLastRawValid;
    uint8_t hidErrCount;
    uint8_t hidEvtCc;
    bool hidOffline;
    Tb376fcOtgDeviceKind hid2Kind;
    uint8_t hid2IfaceNum;
    uint8_t hid2IntInEp;
    uint16_t hid2IntInMps;
    uint8_t hid2IntInInterval;
    uint32_t hid2InEnqIdx;
    uint8_t hid2InCycle;
    bool hid2InPending;
    bool hid2EvtReady;
    uint32_t hid2EvtActualLen;
    uint8_t hid2EvtCc;
    uint8_t hid2ErrCount;
    bool hid2Offline;
    bool hid2LastRawValid;
    uint8_t hid2LastRaw[8];
    // HID Protocol status, Non-Boot/Gaming Mouse descriptor layout & 4-TRB burst FIFO (appended)
    bool hidBootProtoOk;
    bool hid2BootProtoOk;
    uint16_t hid2ReportDescLen;
    Tb376fcOtgHidMouseLayout hidMouseLayout;
    Tb376fcOtgHidMouseLayout hid2MouseLayout;
    bool hidMouseBurstActive;
    uint8_t hidMouseArmedCount;
    uint8_t hidMouseArmIdx;
    uint8_t hidMouseReapIdx;
    uint8_t hidMouseReadyHead;
    uint8_t hidMouseReadyCount;
    uint8_t hidMouseReadyBufSlot[TB376FC_OTG_HID_MOUSE_BURST_MAX];
    uint8_t hidMouseReadyCc[TB376FC_OTG_HID_MOUSE_BURST_MAX];
    uint16_t hidMouseReadyLen[TB376FC_OTG_HID_MOUSE_BURST_MAX];
} Tb376fcOtgUsbDevice;

typedef struct {
    bool valid;
    uint32_t gsnpsid;
    uint32_t gctl;
    uint32_t gsts;
    uint32_t dsts;
    uint32_t dctl;
    uint32_t gusb2phycfg0;
    uint32_t gusb3pipectl0;
    uint32_t curMode;
    uint32_t prtCapDir;
    bool deviceCtrlRunning;
    bool deviceEnumerated;
} Tb376fcOtgDwc3RoSnapshot;

typedef struct {
    bool initialized;
    bool hostActive;
    bool deviceModeLocked;
    bool hostSwapAuthorized;
    bool sawPcUnplugAfterLatch;
    bool everSawSinkUfp;
    Tb376fcOtgBootConfig bootCfg;
    Tb376fcOtgCcRole resolvedRole;
    Tb376fcOtgCcPolarity resolvedPolarity;
    bool resolvedVbusPresent;
    bool resolvedAttached;
    uint32_t savedGctl;
    uint32_t savedGusb2PhyCfg0;
    uint32_t savedGusb3PipeCtl0;
    bool savedRegsValid;
    // xHCI capability/layout
    uint32_t capLength;
    uint16_t hciVersion;
    uint32_t hcsParams1;
    uint32_t hcsParams2;
    uint32_t hcsParams3;
    uint32_t hccParams1;
    uint32_t dbOff;
    uint32_t rtsOff;
    uint32_t maxSlots;
    uint32_t maxPorts;
    uint32_t maxScratchpads;
    uint32_t ctxSize; // 32 or 64 bytes per context
    uint32_t pageSize;
    // Rings & DMA
    Tb376fcOtgDmaArena dma;
    uint32_t cmdEnqIdx;
    uint8_t cmdCycle;
    uint32_t evtDeqIdx;
    uint8_t evtCycle;
    uint32_t cmdTimeoutLoops;
    // Counters & enumerated devices
    uint32_t blockedWrites;
    uint32_t blockedHostSwaps;
    uint32_t commandsCompleted;
    uint32_t transfersCompleted;
    uint32_t enumDeviceCount;
    Tb376fcOtgUsbDevice devices[TB376FC_XHCI_MAX_SLOTS];
    // Silicon-verified Host<->Device + MSC/Hub extensions (appended)
    bool qscratchEnabled;
    bool readOnlyMsc;
    bool hasQscratchSaved;
    uint32_t savedGuctl1;
    uint32_t savedHsPhyCtrl;
    uint32_t savedSsPhyCtrl;
    uint32_t mscCbwTag;
    uint32_t hubEnumCount;
    // Consecutive UCSI conn=0 poll streak while DWC3 Device controller is still running
    uint32_t ucsiDetachStreak;
    // Dynamic Root/Hub Hot-Plug + Recovery telemetry (appended)
    bool rootPortChangePending;
    uint32_t epResetCount;
    uint32_t ep0EvalCount;
    // HS Dock Enumeration Escalation Ladder, CC Telemetry & Stock H1 Revert State (appended)
    Tb376fcXhciTrb lastEvt;
    uint8_t lastEvtCc;
    uint32_t savedGuctl3;
    bool hasGuctl3Saved;
    bool h1HostRegsApplied;
    bool hasRepeaterSaved;
    uint8_t savedRepE8;
    uint8_t savedRepEd;
    int32_t repeaterApid;
    Tb376fcOtgRepeaterRwFn repeaterRw;
    void *repeaterCtx;
    uint32_t rootEnumAttempts[TB376FC_XHCI_MAX_PORTS];
    uint32_t rootEnumBackoff[TB376FC_XHCI_MAX_PORTS];
    uint32_t lastEnumSuccessStage;
    uint32_t lastEnumSuccessAttempt;
    // Bug 1A: Transient pre-DR_SWAP USB-PD/AltMode SINK_UFP poll tracker (appended)
    uint32_t pdPreSwapSinkPolls;
    bool pdPreSwapAfterDetach;
} Tb376fcOtgController;

typedef struct {
    uint8_t peripheralType;
    bool removable;
    char vendor[9];
    char product[17];
    char revision[5];
    uint32_t lastLba;
    uint32_t blockSize;
    uint8_t cswStatus;
    uint32_t cswResidue;
} Tb376fcOtgMscInfo;

// ============================================================================
// Weakly Imported Non-Destructive ADSP GLINK Mux Hooks
// (Strong definitions live in Tb376fcAudio / Tb376fcAudio)
// ============================================================================
bool tb376fc_audio_mux_is_ready(void);
int tb376fc_audio_mux_glink_open(const char *channel_name, uint32_t owner_filter, uint16_t *out_lcid);
int tb376fc_audio_mux_glink_send(uint16_t lcid, const void *payload, uint32_t payload_len);
int tb376fc_audio_mux_glink_recv(uint16_t lcid, uint32_t owner_filter, void *out_buf, uint32_t out_cap, uint32_t *out_len);

// ============================================================================
// Public C API — Preserved Compatibility (Prefix: tb376fc_usb_otg_*)
// ============================================================================
bool tb376fc_usb_otg_is_forbidden_pa(uint64_t physAddr, uint64_t byteLen);
bool tb376fc_usb_otg_validate_dma32(uint64_t physAddr, uint64_t byteLen, uint64_t alignment);
uint32_t tb376fc_usb_otg_spmi_build_obs_cmd(uint8_t regOff);
bool tb376fc_usb_otg_spmi_validate_obs_cmd(uint32_t cmdVal);
int tb376fc_usb_otg_spmi_init(const Tb376fcOtgSpmiOps *ops, Tb376fcOtgSpmiLayout *outLayout);
int tb376fc_usb_otg_spmi_read_byte_ro(
    const Tb376fcOtgSpmiOps *ops,
    const Tb376fcOtgSpmiLayout *layout,
    int32_t apid,
    uint8_t regOff,
    uint8_t *outByte);
void tb376fc_usb_otg_decode_spmi_cc(
    uint8_t snkStatus,
    uint8_t srcStatus,
    uint8_t smStatus,
    uint8_t miscStatus,
    uint8_t usbRtSts,
    uint8_t sdamUsbMode,
    bool hasSchgTypec,
    bool hasSchgUsb,
    bool hasSdamUsbMode,
    Tb376fcOtgSpmiSnapshot *outSnap);
int tb376fc_usb_otg_spmi_sample_ro(
    const Tb376fcOtgSpmiOps *ops,
    const Tb376fcOtgSpmiLayout *layout,
    Tb376fcOtgSpmiSnapshot *outSnap);

void tb376fc_usb_otg_ucsi_init(Tb376fcOtgUcsiState *state);
int tb376fc_usb_otg_ucsi_build_read_req(uint8_t *outBuf, size_t bufCap, size_t *outLen);
int tb376fc_usb_otg_ucsi_build_cmd_req(
    Tb376fcOtgUcsiState *stateOpt,
    uint8_t ucsiCmd,
    uint8_t connectorNum,
    uint64_t controlPayload48,
    bool deviceModeLocked,
    bool allowMutatingCmd,
    uint8_t *outBuf,
    size_t bufCap,
    size_t *outLen);
int tb376fc_usb_otg_ucsi_decode_packet(Tb376fcOtgUcsiState *state, const uint8_t *pkt, size_t pktLen);
int tb376fc_usb_otg_altmode_decode_packet(Tb376fcOtgUcsiState *state, const uint8_t *pkt, size_t pktLen);
int tb376fc_usb_otg_ucsi_poll_via_mux(
    const Tb376fcOtgGlinkOps *glinkOps,
    uint16_t *ioLcid,
    Tb376fcOtgUcsiState *ucsiState,
    bool deviceModeLocked);

void tb376fc_usb_otg_controller_init(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgBootConfig *bootCfg);
int tb376fc_usb_otg_dwc3_probe_ro(
    const Tb376fcOtgMmioOps *ops,
    Tb376fcOtgDwc3RoSnapshot *outSnap);
void tb376fc_usb_otg_eval_drd_policy(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgSpmiSnapshot *spmiOpt,
    const Tb376fcOtgUcsiState *ucsiOpt,
    const Tb376fcOtgDwc3RoSnapshot *dwc3Opt);

int tb376fc_usb_otg_enter_host_mode(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    const Tb376fcOtgDmaArena *dma);
int tb376fc_usb_otg_xhci_noop(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops);
int tb376fc_usb_otg_xhci_enumerate_ports(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops);
int tb376fc_usb_otg_xhci_control_xfer(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex,
    const uint8_t setupPkt[8],
    void *dataBuf,
    uint16_t dataLen,
    bool dirIn,
    uint32_t *outActualLen);
int tb376fc_usb_otg_xhci_read_hid_boot_report(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex,
    uint8_t *outReport,
    uint32_t reportCap,
    uint32_t *outLen);
int tb376fc_usb_otg_xhci_msc_probe_bot(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex,
    Tb376fcOtgMscInfo *outInfo);
int tb376fc_usb_otg_parse_config_desc(
    const uint8_t *cfgBuf,
    size_t cfgLen,
    Tb376fcOtgUsbDevice *dev);
int tb376fc_usb_otg_exit_host_mode(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops);

// ============================================================================
// Public C API — Sole 0x800c PAN_EN/PAN_ACK + Dispatcher
// ============================================================================
bool tb376fc_usb_otg_resolve_host_opt_in(
    bool hasOtgHostArg,
    uint32_t otgHostVal,
    bool hasUsbOtgHostArg,
    uint32_t usbOtgHostVal);
bool tb376fc_usb_otg_resolve_allow_swap(
    bool hasAllowSwapArg,
    uint32_t allowSwapVal,
    bool hasOtgHostArg,
    uint32_t otgHostVal);
// Adaptive OTG poll interval (S2Idle backoff & HID polling cadence)
//   Awake HID active: 4 ms (250 Hz dedicated otgHidPollThread); S2Idle HID active: 100 ms (10 Hz);
//   S2Idle Host active without HID: 2000 ms (0.5 Hz); S2Idle unattached/Device: 10000 ms.
#define TB376FC_OTG_SLEEP_BACKOFF_MS       UINT32_C(10000)
#define TB376FC_OTG_HID_AWAKE_POLL_MS      UINT32_C(4)
#define TB376FC_OTG_HID_S2IDLE_POLL_MS     UINT32_C(100)
#define TB376FC_OTG_HOST_S2IDLE_POLL_MS    UINT32_C(2000)
uint32_t tb376fc_usb_otg_compute_poll_interval_ms(
    uint32_t basePollMs,
    bool panelPowered,
    bool hostActive,
    bool hidPollActive);
bool tb376fc_usb_otg_should_sleep_indefinitely(
    bool hasPanelSym,
    bool panelPowered,
    bool hostActive,
    bool hidPollActive,
    bool dpExtActive);
void tb376fc_usb_otg_notify_wake(void);
int tb376fc_usb_otg_altmode_build_pan_en(uint8_t *outBuf, size_t bufCap, size_t *outLen);
int tb376fc_usb_otg_altmode_build_pan_ack(uint8_t portIndex, uint8_t *outBuf, size_t bufCap, size_t *outLen);
int tb376fc_usb_otg_altmode_poll_and_dispatch(
    const Tb376fcOtgGlinkOps *glinkOps,
    uint16_t *ioLcid,
    Tb376fcOtgUcsiState *ucsiState,
    Tb376fcDpAltModeNotifyFn notifyFn,
    void *notifyCtx,
    uint32_t *outDispatched);
int tb376fc_usb_otg_register_dp_altmode_cb(Tb376fcDpAltModeNotifyFn fn, void *ctx);
void tb376fc_usb_otg_unregister_dp_altmode_cb(Tb376fcDpAltModeNotifyFn fn);
bool tb376fc_usb_otg_get_last_altmode_event(Tb376fcDpAltModeEvent *outEvt);
int tb376fc_usb_otg_request_host_role_ucsi(
    const Tb376fcOtgGlinkOps *glinkOps,
    uint16_t *ioLcid,
    Tb376fcOtgUcsiState *ucsiState,
    const Tb376fcOtgController *ctrl,
    bool requestVbusSource);

// Silicon Switch, Hub (0x09), MSC BOT READ/WRITE(10), and HID Boot Bridge API
bool tb376fc_usb_otg_validate_dma36(uint64_t physAddr, uint64_t byteLen, uint64_t alignment);
void tb376fc_usb_otg_set_qscratch_enabled(Tb376fcOtgController *ctrl, bool enabled);
void tb376fc_usb_otg_set_repeater_ops(
    Tb376fcOtgController *ctrl,
    Tb376fcOtgRepeaterRwFn rwFn,
    void *rwCtx,
    int32_t apidEusb2Rep);
void tb376fc_usb_otg_set_msc_readonly(Tb376fcOtgController *ctrl, bool readOnly);
bool tb376fc_usb_otg_resolve_msc_readonly(
    bool hasRoArg,
    uint32_t roVal,
    bool hasRwArg,
    uint32_t rwVal);
int tb376fc_usb_otg_xhci_enumerate_hub_ports(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t hubDevIndex,
    uint32_t *outDownstreamCount);
static inline bool tb376fc_usb_otg_msc_block_size_supported(uint32_t blockSize) {
    return (blockSize == 512U || blockSize == 1024U || blockSize == 2048U || blockSize == 4096U);
}
int tb376fc_usb_otg_xhci_msc_read10(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex,
    uint32_t lba,
    uint16_t blockCount,
    uint32_t blockSize,
    void *outBuf,
    size_t bufCap);
int tb376fc_usb_otg_xhci_msc_write10(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex,
    uint32_t lba,
    uint16_t blockCount,
    uint32_t blockSize,
    const void *inBuf,
    size_t bufLen);
int tb376fc_usb_otg_xhci_msc_sync10(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex);

typedef struct Tb376fcOtgMscChunkedOps {
    void *ctx;
    void (*lock)(void *ctx);
    void (*unlock)(void *ctx);
    bool (*validateLocked)(
        void *ctx,
        Tb376fcOtgController **outCtrl,
        Tb376fcOtgMmioOps *outMmioOps,
        uint32_t *outActiveHidCount);
    size_t (*readFromClient)(void *ctx, uint64_t byteOffset, void *dst, size_t len);
    size_t (*writeToClient)(void *ctx, uint64_t byteOffset, const void *src, size_t len);
    void (*yieldForHid)(void *ctx);
} Tb376fcOtgMscChunkedOps;

typedef struct Tb376fcOtgMscChunkedResult {
    int      status;
    uint64_t doneBytes;
    uint32_t chunksExecuted;
    uint32_t lockAcquires;
    uint32_t hidYields;
    bool     precheckFailed;
} Tb376fcOtgMscChunkedResult;

int tb376fc_usb_otg_msc_chunked_rw(
    const Tb376fcOtgMscChunkedOps *ops,
    uint32_t devIndex,
    bool isWrite,
    uint64_t startBlock,
    uint64_t nblks,
    uint32_t blockSize,
    uint8_t *bounceBuf,
    size_t bounceCap,
    Tb376fcOtgMscChunkedResult *outRes);
const uint8_t *tb376fc_usb_otg_hid_get_kbd_descriptor(size_t *outLen);
const uint8_t *tb376fc_usb_otg_hid_get_mouse_descriptor(size_t *outLen);
int tb376fc_usb_otg_hid_translate_boot_kbd(
    const uint8_t *inBoot,
    size_t inLen,
    uint8_t outReport[TB376FC_OTG_HID_KBD_REPORT_BYTES]);
int tb376fc_usb_otg_hid_translate_boot_mouse(
    const uint8_t *inBoot,
    size_t inLen,
    uint8_t outReport[TB376FC_OTG_HID_MOUSE_REPORT_BYTES]);
int tb376fc_usb_otg_xhci_poll_hid_nonblocking(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex,
    uint8_t *outReport,
    uint32_t reportCap,
    uint32_t *outLen);
int tb376fc_usb_otg_xhci_poll_hid2_nonblocking(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex,
    uint8_t *outReport,
    uint32_t reportCap,
    uint32_t *outLen);
uint32_t tb376fc_usb_otg_xhci_encode_int_interval(uint8_t speed, uint8_t bInterval);
int tb376fc_usb_otg_xhci_poll_hub_changes(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t *outAddedMask,
    uint32_t *outRemovedMask);
bool tb376fc_usb_otg_hid_should_emit_kbd(
    Tb376fcOtgUsbDevice *dev,
    bool secondary,
    const uint8_t *rawReport,
    size_t rawLen);
bool tb376fc_usb_otg_hid_should_emit_mouse(
    Tb376fcOtgUsbDevice *dev,
    bool secondary,
    const uint8_t *rawReport,
    size_t rawLen);
void tb376fc_usb_otg_hid_build_release_report(
    uint32_t hidRole,
    uint8_t *outReport,
    uint32_t *outLen);
int tb376fc_usb_otg_hid_parse_mouse_report_desc(
    const uint8_t *desc,
    size_t descLen,
    Tb376fcOtgHidMouseLayout *outLayout);
int tb376fc_usb_otg_hid_decode_mouse_packet(
    const Tb376fcOtgHidMouseLayout *layoutOpt,
    const uint8_t *rawReport,
    size_t rawLen,
    Tb376fcOtgMouseSample *outSample);
void tb376fc_usb_otg_hid_encode_mouse_report(
    const Tb376fcOtgMouseSample *sample,
    uint8_t outReport[TB376FC_OTG_HID_MOUSE_REPORT_BYTES]);
uint32_t tb376fc_usb_otg_hid_coalesce_mouse_samples(
    Tb376fcOtgUsbDevice *dev,
    bool secondary,
    const Tb376fcOtgMouseSample *inSamples,
    uint32_t inCount,
    Tb376fcOtgMouseSample *outSamples,
    uint32_t maxOut);
int tb376fc_usb_otg_xhci_poll_hid_mouse_burst(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex,
    bool secondary,
    Tb376fcOtgMouseSample *outSamples,
    uint32_t maxSamples,
    uint32_t *outCount);

// ============================================================================
// Unified Persistent OTG / DP Diagnostic Ring Log ("OTGR")
// ============================================================================
#define TB376FC_OTGR_SRC_OTG               1u
#define TB376FC_OTGR_SRC_DP                2u

#define TB376FC_OTGR_MAGIC                 UINT32_C(0x5247544f) // "OTGR" LE
#define TB376FC_OTGR_VERSION               UINT16_C(1)
#define TB376FC_OTGR_REC_BYTES             UINT16_C(24)
#define TB376FC_OTGR_HEADER_BYTES          UINT32_C(20)
#define TB376FC_OTGR_CAPACITY              UINT32_C(256)
#define TB376FC_OTGR_MAX_SERIAL_BYTES      (TB376FC_OTGR_HEADER_BYTES + (TB376FC_OTGR_CAPACITY * TB376FC_OTGR_REC_BYTES))

// OTG Event IDs (src = TB376FC_OTGR_SRC_OTG)
#define TB376FC_OTGR_EVT_OTG_BOOT          UINT8_C(0x01)
#define TB376FC_OTGR_EVT_OTG_CC_ROLE       UINT8_C(0x02)
#define TB376FC_OTGR_EVT_OTG_UCSI_ROLE     UINT8_C(0x03)
#define TB376FC_OTGR_EVT_OTG_HOST_ENTER    UINT8_C(0x04)
#define TB376FC_OTGR_EVT_OTG_HOST_EXIT     UINT8_C(0x05)
#define TB376FC_OTGR_EVT_OTG_PORT_SPEED    UINT8_C(0x06)
#define TB376FC_OTGR_EVT_OTG_DEV_ENUM      UINT8_C(0x07)
#define TB376FC_OTGR_EVT_OTG_HUB_PORT      UINT8_C(0x08)
#define TB376FC_OTGR_EVT_OTG_MSC_ATTACH    UINT8_C(0x09)
#define TB376FC_OTGR_EVT_OTG_MSC_IO        UINT8_C(0x0a)
#define TB376FC_OTGR_EVT_OTG_HID_ATTACH    UINT8_C(0x0b)
#define TB376FC_OTGR_EVT_OTG_HID_REPORT    UINT8_C(0x0c)
#define TB376FC_OTGR_EVT_OTG_DEV_RECOVER   UINT8_C(0x0d)
#define TB376FC_OTGR_EVT_OTG_ALTMODE_RX    UINT8_C(0x0e)
#define TB376FC_OTGR_EVT_OTG_ERR           UINT8_C(0x0f)
#define TB376FC_OTGR_EVT_OTG_PAN_EN        UINT8_C(0x10)
#define TB376FC_OTGR_EVT_OTG_UCSI_DIAG     UINT8_C(0x11)
#define TB376FC_OTGR_EVT_OTG_ALTMODE_RAW   UINT8_C(0x12)

// DP Alt-Mode Event IDs (src = TB376FC_OTGR_SRC_DP)
#define TB376FC_OTGR_EVT_DP_UCSI_NOTIFY    UINT8_C(0x01)
#define TB376FC_OTGR_EVT_DP_WCD_SBU        UINT8_C(0x02)
#define TB376FC_OTGR_EVT_DP_CLOCKS         UINT8_C(0x03)
#define TB376FC_OTGR_EVT_DP_QMP_PHY        UINT8_C(0x04)
#define TB376FC_OTGR_EVT_DP_AUX_DPCD       UINT8_C(0x05)
#define TB376FC_OTGR_EVT_DP_EDID_MODE      UINT8_C(0x06)
#define TB376FC_OTGR_EVT_DP_PLL_LOCK       UINT8_C(0x07)
#define TB376FC_OTGR_EVT_DP_LINK_TRAIN     UINT8_C(0x08)
#define TB376FC_OTGR_EVT_DP_DPU_START      UINT8_C(0x09)
#define TB376FC_OTGR_EVT_DP_EXT_DISP       UINT8_C(0x0a)
#define TB376FC_OTGR_EVT_DP_DISCONNECT     UINT8_C(0x0b)
#define TB376FC_OTGR_EVT_DP_ARMED          UINT8_C(0x0c)
#define TB376FC_OTGR_EVT_DP_STEP           UINT8_C(0x0d)
#define TB376FC_OTGR_EVT_DP_ERR            UINT8_C(0x0f)

typedef struct {
    uint32_t ts_ms;  // [0..3]   Monotonic uptime ms
    uint8_t  src;    // [4]      TB376FC_OTGR_SRC_OTG (1) or TB376FC_OTGR_SRC_DP (2)
    uint8_t  evt;    // [5]      TB376FC_OTGR_EVT_*
    uint16_t seq;    // [6..7]   Low 16 bits of monotonic sequence counter
    uint32_t a0;     // [8..11]  Event argument 0
    uint32_t a1;     // [12..15] Event argument 1
    uint32_t a2;     // [16..19] Event argument 2
    uint32_t a3;     // [20..23] Event argument 3
} Tb376fcOtgRingRecord;

typedef struct {
    uint32_t magic;          // [0..3]   TB376FC_OTGR_MAGIC ("OTGR")
    uint16_t ver;            // [4..5]   TB376FC_OTGR_VERSION (1)
    uint16_t rec_size;       // [6..7]   TB376FC_OTGR_REC_BYTES (24)
    uint32_t total_written;  // [8..11]  Monotonic total records logged
    uint32_t returned_count; // [12..15] Number of 24-byte records following header
    uint32_t crc32;          // [16..19] IEEE 802.3 CRC-32 over header[0..15] + records[0..returned_count*24-1]
} Tb376fcOtgRingHeader;

#ifdef __cplusplus
static_assert(sizeof(Tb376fcOtgRingRecord) == TB376FC_OTGR_REC_BYTES,
              "Tb376fcOtgRingRecord must be 24 bytes");
static_assert(sizeof(Tb376fcOtgRingHeader) == TB376FC_OTGR_HEADER_BYTES,
              "Tb376fcOtgRingHeader must be 20 bytes");
#else
_Static_assert(sizeof(Tb376fcOtgRingRecord) == TB376FC_OTGR_REC_BYTES,
               "Tb376fcOtgRingRecord must be 24 bytes");
_Static_assert(sizeof(Tb376fcOtgRingHeader) == TB376FC_OTGR_HEADER_BYTES,
               "Tb376fcOtgRingHeader must be 20 bytes");
#endif

void tb376fc_otg_ring_log(uint8_t src, uint8_t evt, uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3);
uint32_t tb376fc_otg_ring_pull(uint8_t *outBuf, uint32_t outCap);
void tb376fc_otg_ring_reset(void);

// ============================================================================
// XNU Entrypoints & Telemetry Globals
// ============================================================================
extern volatile int tb376fc_usb_otg_status;
extern volatile uint32_t tb376fc_usb_otg_cc_role;
extern volatile uint32_t tb376fc_usb_otg_cc_polarity;
extern volatile uint32_t tb376fc_usb_otg_device_locked;
extern volatile uint32_t tb376fc_usb_otg_host_active;
extern volatile uint32_t tb376fc_usb_otg_blocked_host_swaps;
extern volatile uint32_t tb376fc_usb_otg_enum_devices;

// Cross-Subsystem USB-C Telemetry Globals
extern volatile uint32_t tb376fc_usbc_vbus_online;
extern volatile uint32_t tb376fc_usb_otg_altmode_pan_en_sent;
extern volatile uint32_t tb376fc_usb_otg_altmode_pan_acks;
extern volatile uint32_t tb376fc_usb_otg_altmode_events;
extern volatile uint32_t tb376fc_usb_otg_host_role_enabled;

int tb376fc_usb_otg_probe(void);
int tb376fc_usb_otg_start(void);
void tb376fc_usb_otg_stop(void);
bool tb376fc_usb_otg_ensure_registered(void);

#ifdef __cplusplus
}
#endif

#endif // TB376FC_USB_OTG_H
