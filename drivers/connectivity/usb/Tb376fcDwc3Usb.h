// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735 / TUNAP)
// Synopsys DWC3 USB3/USB2 Device (Peripheral) Mode Driver Core & Hardware Definitions
//
// Hardware map verified against:
//   - analysis/runtime/root-capture/running.dts (usb0@a600000, dwc3@a600000, eusb2_phy0@88e3000,
//     usb_qmp_dp_phy@88e8000, apps_smmu@15000000 SID 0x40, anoc_1_qtb@16f2000 36-bit IOVA)
//   - analysis/runtime/root-capture/iomem.txt
//   - backup/device/lun4_vendor_boot_b.img (gcc-tuna.ko, tcsrcc-tuna.ko, dwc3-msm.ko)
#ifndef TB376FC_DWC3_USB_H
#define TB376FC_DWC3_USB_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

// ---------------------------------------------------------------------------
// Error / status codes
// ---------------------------------------------------------------------------
enum {
    TB376FC_USB_OK = 0,
    TB376FC_USB_ERR_ARG = -1,
    TB376FC_USB_ERR_DISABLED = -2,
    TB376FC_USB_ERR_MMIO = -3,
    TB376FC_USB_ERR_CLOCKS_OFF = -4,
    TB376FC_USB_ERR_BAD_SNPSID = -5,
    TB376FC_USB_ERR_SMMU_BOUNDS = -6,
    TB376FC_USB_ERR_SMMU_ADDR_WIDTH = -7,
    TB376FC_USB_ERR_SMMU_FAULT = -8,
    TB376FC_USB_ERR_SMMU_NO_SLOT = -9,
    TB376FC_USB_ERR_SMMU_PROGRAM = -10,
    TB376FC_USB_ERR_DMA_BOUNDS = -11,
    TB376FC_USB_ERR_TIMEOUT = -12,
    TB376FC_USB_ERR_CMD_FAIL = -13,
    TB376FC_USB_ERR_STATE = -14,
    TB376FC_USB_ERR_BUSY = -15,
    TB376FC_USB_ERR_NOMEM = -16,
    TB376FC_USB_ERR_NOT_CONFIGURED = -17,
    TB376FC_USB_ERR_EP_STALLED = -18,
    TB376FC_USB_ERR_READONLY_VIOLATION = -19
};

// ---------------------------------------------------------------------------
// SM8735 (TB376FC) Physical MMIO Bases & Windows (running.dts / gcc-tuna.ko)
// ---------------------------------------------------------------------------
#define TB376FC_USB_GCC_BASE                   UINT64_C(0x00100000)
#define TB376FC_USB_GCC_WINDOW                 UINT64_C(0x00100000)

#define TB376FC_GCC_QUSB2PHY_PRIM_BCR          UINT32_C(0x12000)
#define TB376FC_GCC_USB30_PRIM_BCR             UINT32_C(0x39000)
#define TB376FC_GCC_USB30_PRIM_GDSCR           UINT32_C(0x39004)
#define TB376FC_GCC_USB30_PRIM_MASTER_CBCR     UINT32_C(0x39018)
#define TB376FC_GCC_USB30_PRIM_SLEEP_CBCR      UINT32_C(0x39028)
#define TB376FC_GCC_USB30_PRIM_MOCK_UTMI_CBCR  UINT32_C(0x3902c)
#define TB376FC_GCC_USB3_PRIM_PHY_AUX_CBCR     UINT32_C(0x39064)
#define TB376FC_GCC_USB3_PRIM_PHY_COM_AUX_CBCR UINT32_C(0x39068)
#define TB376FC_GCC_USB3_PRIM_PHY_PIPE_CBCR    UINT32_C(0x3906c)
#define TB376FC_GCC_CFG_NOC_USB3_PRIM_AXI_CBCR UINT32_C(0x39090)
#define TB376FC_GCC_AGGRE_USB3_PRIM_AXI_CBCR   UINT32_C(0x39094)
#define TB376FC_GCC_USB3_DP_PHY_PRIM_BCR       UINT32_C(0x50000)
#define TB376FC_GCC_USB3_PHY_PRIM_BCR          UINT32_C(0x50008)
#define TB376FC_GCC_USB3_PHY_GDSCR             UINT32_C(0x50018)

#define TB376FC_GCC_GDSCR_PWR_ON               UINT32_C(0x80000000)
#define TB376FC_GCC_CBCR_CLK_ENABLE            UINT32_C(0x00000001)
#define TB376FC_GCC_CBCR_CLK_OFF               UINT32_C(0x80000000)

#define TB376FC_USB_TCSRCC_BASE                UINT64_C(0x01fbf000)
#define TB376FC_USB_TCSRCC_WINDOW              UINT64_C(0x00001000)
#define TB376FC_TCSR_USB2_CLKREF_EN            UINT32_C(0x0004)
#define TB376FC_TCSR_USB3_CLKREF_EN            UINT32_C(0x0010)
#define TB376FC_USB_TCSR_DYN_EN_DIS_BASE       UINT64_C(0x01fc6000)

// PHYs & EUD (read-only reference bases from running.dts)
#define TB376FC_USB_EUD_BASE                   UINT64_C(0x088e0000)
#define TB376FC_USB_EUD_ENABLE_REG             UINT64_C(0x088e2000)
#define TB376FC_USB_EUSB2_PHY_BASE             UINT64_C(0x088e3000)
#define TB376FC_USB_EUSB2_PHY_WINDOW           UINT64_C(0x00000154)
#define TB376FC_USB_QMP_DP_PHY_BASE            UINT64_C(0x088e8000)
#define TB376FC_USB_QMP_DP_PHY_WINDOW          UINT64_C(0x00003000)
#define TB376FC_USB_EUD_DETECT_REG             UINT64_C(0x0c278000)

// DWC3 Core & Qualcomm QSCRATCH Wrapper (running.dts + dwc3-msm.ko)
#define TB376FC_USB_WRAPPER_BASE               UINT64_C(0x0a600000)
#define TB376FC_USB_WRAPPER_WINDOW             UINT64_C(0x00100000)
#define TB376FC_USB_DWC3_BASE                  UINT64_C(0x0a600000)
#define TB376FC_USB_DWC3_WINDOW                UINT64_C(0x0000e000)
#define TB376FC_USB_DWC3_DT_SIZE               UINT64_C(0x0000d93c)
#define TB376FC_USB_QSCRATCH_PAGE_BASE         UINT64_C(0x0a6f8000)
#define TB376FC_USB_QSCRATCH_PAGE_WINDOW       UINT64_C(0x00001000)
#define TB376FC_USB_QSCRATCH_BASE              UINT64_C(0x0a6f8800)

// QSCRATCH register offsets from TB376FC_USB_QSCRATCH_BASE
#define TB376FC_QSCRATCH_RAM1_REG              UINT32_C(0x0004)
#define TB376FC_QSCRATCH_GENERAL_CFG           UINT32_C(0x0008)
#define TB376FC_QSCRATCH_HS_PHY_CTRL           UINT32_C(0x0010)
#define TB376FC_QSCRATCH_SS_PHY_CTRL           UINT32_C(0x0030)
#define TB376FC_QSCRATCH_PWR_EVNT_IRQ_STAT     UINT32_C(0x0058)
#define TB376FC_QSCRATCH_PWR_EVNT_IRQ_MASK     UINT32_C(0x005c)
#define TB376FC_QSCRATCH_CGCTL_REG             UINT32_C(0x01e4)

#define TB376FC_QSCRATCH_GCFG_PIPE_UTMI_SEL    (UINT32_C(1) << 0)
#define TB376FC_QSCRATCH_GCFG_DBM_EN           (UINT32_C(1) << 2)
#define TB376FC_QSCRATCH_GCFG_PIPE3_PHYSTAT_SW (UINT32_C(1) << 3)
#define TB376FC_QSCRATCH_GCFG_PIPE_UTMI_DIS    (UINT32_C(1) << 8)
#define TB376FC_QSCRATCH_HS_UTMI_VBUS_VALID    (UINT32_C(1) << 20)
#define TB376FC_QSCRATCH_HS_SW_SESSVLD_SEL     (UINT32_C(1) << 28)
#define TB376FC_QSCRATCH_SS_LANE0_PWR_PRESENT  (UINT32_C(1) << 24)

// GICv3 Interrupts (running.dts)
#define TB376FC_USB_DWC3_GIC_SPI               UINT32_C(0x85)
#define TB376FC_USB_DWC3_GIC_INTID             (TB376FC_USB_DWC3_GIC_SPI + 32U)  // 165
#define TB376FC_USB_PWR_EVNT_GIC_SPI           UINT32_C(0x82)
#define TB376FC_USB_PWR_EVNT_GIC_INTID         (TB376FC_USB_PWR_EVNT_GIC_SPI + 32U)  // 162

// APPS SMMU (qcom,qsmmu-v500 @ 0x15000000, anoc_1_qtb 36-bit IOVA, SID 0x40)
#define TB376FC_USB_APPS_SMMU_BASE             UINT64_C(0x15000000)
#define TB376FC_USB_APPS_SMMU_WINDOW           UINT64_C(0x00100000)
#define TB376FC_USB_SMMU_SID                   UINT32_C(0x40)

#define TB376FC_USB_SMMU_GR0_sCR0              UINT32_C(0x000)
#define TB376FC_USB_SMMU_GR0_IDR0              UINT32_C(0x020)
#define TB376FC_USB_SMMU_GR0_IDR1              UINT32_C(0x024)
#define TB376FC_USB_SMMU_GR0_IDR2              UINT32_C(0x028)
#define TB376FC_USB_SMMU_GR0_sGFSR             UINT32_C(0x048)
#define TB376FC_USB_SMMU_GR0_SMR_BASE          UINT32_C(0x800)
#define TB376FC_USB_SMMU_GR0_S2CR_BASE         UINT32_C(0xc00)
#define TB376FC_USB_SMMU_GR1_CBA2R_OFF         UINT32_C(0x800)
#define TB376FC_USB_SMMU_CB_SCTLR_OFF          UINT32_C(0x000)
#define TB376FC_USB_SMMU_CB_FSR_OFF            UINT32_C(0x058)
#define TB376FC_USB_SMMU_CBAR_S1_BYPASS        UINT32_C(0x10000)
#define TB376FC_USB_SMMU_CBA2R_VA64            UINT32_C(0x1)
// SM8735 QSMMU-500 CB_FSR permanently reports bit 10 (0x400, FSR_FORMAT); mask actual fault bits only
// (matches hardware-verified Tb376fcNovatekTouch.cpp kSmmuCbFsrFaultMask).
#define TB376FC_USB_SMMU_CB_FSR_FAULT_MASK     UINT32_C(0xC00001FE)

// 36-bit DMA physical bounds (anoc_1_qtb qcom,iova-width = 0x24) & rdump guard
#define TB376FC_USB_DMA_ADDR_BITS              UINT32_C(36)
#define TB376FC_USB_DMA_PHYS_MASK              UINT64_C(0x0000000fffffffff)
#define TB376FC_USB_DMA_PAGE_MASK              UINT64_C(0x0000000ffffff000)
#define TB376FC_USB_M6_HIGH_DRAM_BASE          UINT64_C(0x8c0004000)
#define TB376FC_USB_M6_HIGH_DRAM_END           UINT64_C(0x9c0004000)
#define TB376FC_USB_DISP_RDUMP_BEGIN           UINT64_C(0xfc800000)
#define TB376FC_USB_DISP_RDUMP_END             UINT64_C(0xfd000000)

// ---------------------------------------------------------------------------
// Synopsys DWC3 Core Register Offsets (from TB376FC_USB_DWC3_BASE = 0x0a600000)
// ---------------------------------------------------------------------------
#define TB376FC_DWC3_GSBUSCFG0                 UINT32_C(0xc100)
#define TB376FC_DWC3_GSBUSCFG1                 UINT32_C(0xc104)
#define TB376FC_DWC3_GCTL                      UINT32_C(0xc110)
#define TB376FC_DWC3_GSTS                      UINT32_C(0xc118)
#define TB376FC_DWC3_GSNPSID                   UINT32_C(0xc120)
#define TB376FC_DWC3_GGPIO                     UINT32_C(0xc124)
#define TB376FC_DWC3_GUID                      UINT32_C(0xc128)
#define TB376FC_DWC3_GHWPARAMS0                UINT32_C(0xc140)
#define TB376FC_DWC3_GHWPARAMS1                UINT32_C(0xc144)
#define TB376FC_DWC3_GHWPARAMS2                UINT32_C(0xc148)
#define TB376FC_DWC3_GHWPARAMS3                UINT32_C(0xc14c)
#define TB376FC_DWC3_GHWPARAMS4                UINT32_C(0xc150)
#define TB376FC_DWC3_GHWPARAMS5                UINT32_C(0xc154)
#define TB376FC_DWC3_GHWPARAMS6                UINT32_C(0xc158)
#define TB376FC_DWC3_GHWPARAMS7                UINT32_C(0xc15c)
#define TB376FC_DWC3_VER_NUMBER                UINT32_C(0xc1a0)
#define TB376FC_DWC3_VER_TYPE                  UINT32_C(0xc1a4)
#define TB376FC_DWC3_GUSB2PHYCFG0              UINT32_C(0xc200)
#define TB376FC_DWC3_GUSB3PIPECTL0             UINT32_C(0xc2c0)

#define TB376FC_DWC3_GEVNTADRLO(n)             (UINT32_C(0xc400) + (UINT32_C(0x10) * (n)))
#define TB376FC_DWC3_GEVNTADRHI(n)             (UINT32_C(0xc404) + (UINT32_C(0x10) * (n)))
#define TB376FC_DWC3_GEVNTSIZ(n)               (UINT32_C(0xc408) + (UINT32_C(0x10) * (n)))
#define TB376FC_DWC3_GEVNTCOUNT(n)             (UINT32_C(0xc40c) + (UINT32_C(0x10) * (n)))
#define TB376FC_DWC3_GHWPARAMS8                UINT32_C(0xc600)

#define TB376FC_DWC3_DCFG                      UINT32_C(0xc700)
#define TB376FC_DWC3_DCTL                      UINT32_C(0xc704)
#define TB376FC_DWC3_DEVTEN                    UINT32_C(0xc708)
#define TB376FC_DWC3_DSTS                      UINT32_C(0xc70c)
#define TB376FC_DWC3_DGCMDPAR                  UINT32_C(0xc710)
#define TB376FC_DWC3_DGCMD                     UINT32_C(0xc714)
#define TB376FC_DWC3_DALEPENA                  UINT32_C(0xc720)

#define TB376FC_DWC3_DEPCMDPAR2(ep)            (UINT32_C(0xc800) + (UINT32_C(0x10) * (ep)))
#define TB376FC_DWC3_DEPCMDPAR1(ep)            (UINT32_C(0xc804) + (UINT32_C(0x10) * (ep)))
#define TB376FC_DWC3_DEPCMDPAR0(ep)            (UINT32_C(0xc808) + (UINT32_C(0x10) * (ep)))
#define TB376FC_DWC3_DEPCMD(ep)                (UINT32_C(0xc80c) + (UINT32_C(0x10) * (ep)))

// GSNPSID family signatures (upper 16 bits)
#define TB376FC_DWC3_GSNPSID_MASK              UINT32_C(0xffff0000)
#define TB376FC_DWC3_GSNPSID_DWC3              UINT32_C(0x55330000)  // "U3"
#define TB376FC_DWC3_GSNPSID_DWC31             UINT32_C(0x33310000)  // "31"
#define TB376FC_DWC3_GSNPSID_DWC32             UINT32_C(0x33320000)  // "32"

// GCTL bits
#define TB376FC_DWC3_GCTL_DSBLCLKGTNG          (UINT32_C(1) << 0)
#define TB376FC_DWC3_GCTL_CORESOFTRESET        (UINT32_C(1) << 11)
#define TB376FC_DWC3_GCTL_PRTCAPDIR_SHIFT      12U
#define TB376FC_DWC3_GCTL_PRTCAPDIR_MASK       (UINT32_C(3) << 12)
#define TB376FC_DWC3_GCTL_PRTCAP_HOST          UINT32_C(1)
#define TB376FC_DWC3_GCTL_PRTCAP_DEVICE        UINT32_C(2)
#define TB376FC_DWC3_GCTL_PRTCAP_OTG           UINT32_C(3)

// GSTS bits
#define TB376FC_DWC3_GSTS_CURMOD_MASK          UINT32_C(0x3)

// GEVNTSIZ / GEVNTCOUNT bits
#define TB376FC_DWC3_GEVNTSIZ_INTMASK          (UINT32_C(1) << 31)
#define TB376FC_DWC3_GEVNTSIZ_SIZE_MASK        UINT32_C(0xffff)
#define TB376FC_DWC3_GEVNTCOUNT_MASK           UINT32_C(0xfffc)

// DCFG bits
#define TB376FC_DWC3_DCFG_SPEED_MASK           UINT32_C(0x7)
#define TB376FC_DWC3_DCFG_HIGHSPEED            UINT32_C(0)
#define TB376FC_DWC3_DCFG_FULLSPEED            UINT32_C(1)
#define TB376FC_DWC3_DCFG_SUPERSPEED           UINT32_C(4)
#define TB376FC_DWC3_DCFG_SUPERSPEED_PLUS      UINT32_C(5)
#define TB376FC_DWC3_DCFG_DEVADDR_SHIFT        3U
#define TB376FC_DWC3_DCFG_DEVADDR_MASK         (UINT32_C(0x7f) << 3)
#define TB376FC_DWC3_DCFG_NUMP_SHIFT           17U
#define TB376FC_DWC3_DCFG_NUMP_MASK            (UINT32_C(0x1f) << 17)

#define TB376FC_DWC3_GUSB2PHYCFG_SUSPHY        (UINT32_C(1) << 6)
#define TB376FC_DWC3_GUSB2PHYCFG_PHYSOFTRST    (UINT32_C(1) << 31)
#define TB376FC_DWC3_GUSB3PIPECTL_SUSPHY       (UINT32_C(1) << 17)
#define TB376FC_DWC3_GUSB3PIPECTL_PHYSOFTRST   (UINT32_C(1) << 31)

// DCTL bits
#define TB376FC_DWC3_DCTL_RUN_STOP             (UINT32_C(1) << 31)
#define TB376FC_DWC3_DCTL_CSFTRST              (UINT32_C(1) << 30)
#define TB376FC_DWC3_DCTL_INITU2ENA            (UINT32_C(1) << 12)
#define TB376FC_DWC3_DCTL_ACCEPTU2ENA          (UINT32_C(1) << 11)
#define TB376FC_DWC3_DCTL_INITU1ENA            (UINT32_C(1) << 10)
#define TB376FC_DWC3_DCTL_ACCEPTU1ENA          (UINT32_C(1) << 9)

// DEVTEN bits
#define TB376FC_DWC3_DEVTEN_DISCONNEVTEN       (UINT32_C(1) << 0)
#define TB376FC_DWC3_DEVTEN_USBRSTEN           (UINT32_C(1) << 1)
#define TB376FC_DWC3_DEVTEN_CONNECTDONEEVTEN   (UINT32_C(1) << 2)
#define TB376FC_DWC3_DEVTEN_ULSTCNGEN          (UINT32_C(1) << 3)
#define TB376FC_DWC3_DEVTEN_WKUPEVTEN          (UINT32_C(1) << 4)
#define TB376FC_DWC3_DEVTEN_ERRTICERREVTEN     (UINT32_C(1) << 9)
#define TB376FC_DWC3_DEVTEN_EVNTOVERFLOWEN     (UINT32_C(1) << 12)
#define TB376FC_DWC3_DEVTEN_DEFAULT_MASK       (TB376FC_DWC3_DEVTEN_DISCONNEVTEN |     \
                                                TB376FC_DWC3_DEVTEN_USBRSTEN |         \
                                                TB376FC_DWC3_DEVTEN_CONNECTDONEEVTEN | \
                                                TB376FC_DWC3_DEVTEN_ULSTCNGEN |        \
                                                TB376FC_DWC3_DEVTEN_ERRTICERREVTEN |   \
                                                TB376FC_DWC3_DEVTEN_EVNTOVERFLOWEN)

// DSTS bits
#define TB376FC_DWC3_DSTS_CONNECTSPD_MASK      UINT32_C(0x7)
#define TB376FC_DWC3_DSTS_HIGHSPEED            UINT32_C(0)
#define TB376FC_DWC3_DSTS_FULLSPEED            UINT32_C(1)
#define TB376FC_DWC3_DSTS_FULLSPEED_48         UINT32_C(3)
#define TB376FC_DWC3_DSTS_SUPERSPEED           UINT32_C(4)
#define TB376FC_DWC3_DSTS_SUPERSPEED_PLUS      UINT32_C(5)
#define TB376FC_DWC3_DSTS_DEVCTRLHLT           (UINT32_C(1) << 22)
#define TB376FC_DWC3_DSTS_COREIDLE             (UINT32_C(1) << 23)

// DEPCMD opcodes & flags
#define TB376FC_DWC3_DEPCMD_SETEPCONFIG        UINT32_C(0x01)
#define TB376FC_DWC3_DEPCMD_SETTRANSFRESOURCE  UINT32_C(0x02)
#define TB376FC_DWC3_DEPCMD_GETEPSTATE         UINT32_C(0x03)
#define TB376FC_DWC3_DEPCMD_SETSTALL           UINT32_C(0x04)
#define TB376FC_DWC3_DEPCMD_CLEARSTALL         UINT32_C(0x05)
#define TB376FC_DWC3_DEPCMD_STARTTRANSFER      UINT32_C(0x06)
#define TB376FC_DWC3_DEPCMD_UPDATETRANSFER     UINT32_C(0x07)
#define TB376FC_DWC3_DEPCMD_ENDTRANSFER        UINT32_C(0x08)
#define TB376FC_DWC3_DEPCMD_STARTCFG           UINT32_C(0x09)

#define TB376FC_DWC3_DEPCMD_CMDIOC             (UINT32_C(1) << 8)
#define TB376FC_DWC3_DEPCMD_CMDACT             (UINT32_C(1) << 10)
#define TB376FC_DWC3_DEPCMD_HIPRI_FORCERM      (UINT32_C(1) << 11)
#define TB376FC_DWC3_DEPCMD_STATUS_SHIFT       12U
#define TB376FC_DWC3_DEPCMD_STATUS_MASK        UINT32_C(0xf)
#define TB376FC_DWC3_DEPCMD_PARAM_SHIFT        16U
#define TB376FC_DWC3_DEPCMD_PARAM_MASK         UINT32_C(0x7f)

// DEPCFG parameter fields
#define TB376FC_DWC3_DEPCFG_EP_TYPE_SHIFT      1U
#define TB376FC_DWC3_DEPCFG_EP_TYPE_CTRL       UINT32_C(0)
#define TB376FC_DWC3_DEPCFG_EP_TYPE_ISOC       UINT32_C(1)
#define TB376FC_DWC3_DEPCFG_EP_TYPE_BULK       UINT32_C(2)
#define TB376FC_DWC3_DEPCFG_EP_TYPE_INTR       UINT32_C(3)
#define TB376FC_DWC3_DEPCFG_MPS_SHIFT          3U
#define TB376FC_DWC3_DEPCFG_FIFO_SHIFT         17U
#define TB376FC_DWC3_DEPCFG_BURST_SHIFT        22U
#define TB376FC_DWC3_DEPCFG_ACTION_SHIFT       30U
#define TB376FC_DWC3_DEPCFG_ACTION_INIT        UINT32_C(0)
#define TB376FC_DWC3_DEPCFG_ACTION_RESTORE     UINT32_C(1)
#define TB376FC_DWC3_DEPCFG_ACTION_MODIFY      UINT32_C(2)

#define TB376FC_DWC3_DEPCFG_XFER_COMPLETE_EN   (UINT32_C(1) << 8)
#define TB376FC_DWC3_DEPCFG_XFER_IN_PROGRESS   (UINT32_C(1) << 9)
#define TB376FC_DWC3_DEPCFG_XFER_NOT_READY_EN  (UINT32_C(1) << 10)
#define TB376FC_DWC3_DEPCFG_EP_NUM_SHIFT       25U

// Event types
#define TB376FC_DWC3_EVENT_DEVT_BIT            UINT32_C(1)
#define TB376FC_DWC3_DEVT_DISCONN              UINT32_C(0)
#define TB376FC_DWC3_DEVT_USBRST               UINT32_C(1)
#define TB376FC_DWC3_DEVT_CONNECTDONE          UINT32_C(2)
#define TB376FC_DWC3_DEVT_ULSTCNG              UINT32_C(3)
#define TB376FC_DWC3_DEVT_WKUPEVT              UINT32_C(4)
#define TB376FC_DWC3_DEVT_ERRTICERR            UINT32_C(9)
#define TB376FC_DWC3_DEVT_OVERFLOW             UINT32_C(12)

#define TB376FC_DWC3_DEPEVT_XFERCOMPLETE       UINT32_C(1)
#define TB376FC_DWC3_DEPEVT_XFERINPROGRESS     UINT32_C(2)
#define TB376FC_DWC3_DEPEVT_XFERNOTREADY       UINT32_C(3)
#define TB376FC_DWC3_DEPEVT_EPCMDCMPLT         UINT32_C(7)

#define TB376FC_DWC3_DEPEVT_STATUS_CTRL_DATA   UINT32_C(1)
#define TB376FC_DWC3_DEPEVT_STATUS_CTRL_STATUS UINT32_C(2)

// TRB Control bits
#define TB376FC_DWC3_TRB_HWO                   (UINT32_C(1) << 0)
#define TB376FC_DWC3_TRB_LST                   (UINT32_C(1) << 1)
#define TB376FC_DWC3_TRB_CHN                   (UINT32_C(1) << 2)
#define TB376FC_DWC3_TRB_CSP                   (UINT32_C(1) << 3)
#define TB376FC_DWC3_TRB_TRBCTL_SHIFT          4U
#define TB376FC_DWC3_TRB_ISP_IMI               (UINT32_C(1) << 10)
#define TB376FC_DWC3_TRB_IOC                   (UINT32_C(1) << 11)
#define TB376FC_DWC3_TRB_SIZE_MASK             UINT32_C(0x00ffffff)
#define TB376FC_DWC3_TRB_STS_SHIFT             28U

#define TB376FC_DWC3_TRBCTL_NORMAL             UINT32_C(1)
#define TB376FC_DWC3_TRBCTL_CONTROL_SETUP      UINT32_C(2)
#define TB376FC_DWC3_TRBCTL_CONTROL_STATUS2    UINT32_C(3)
#define TB376FC_DWC3_TRBCTL_CONTROL_STATUS3    UINT32_C(4)
#define TB376FC_DWC3_TRBCTL_CONTROL_DATA       UINT32_C(5)
#define TB376FC_DWC3_TRBCTL_LINK               UINT32_C(8)

// Physical endpoint numbering
#define TB376FC_USB_PHY_EP0_OUT                UINT32_C(0)
#define TB376FC_USB_PHY_EP0_IN                 UINT32_C(1)
#define TB376FC_USB_PHY_EP_MUX_OUT             UINT32_C(2)  // USB EP 0x01 (Bulk OUT, Apple USBMux)
#define TB376FC_USB_PHY_EP_MUX_IN              UINT32_C(3)  // USB EP 0x81 (Bulk IN,  Apple USBMux)
#define TB376FC_USB_PHY_EP_DBG_OUT             UINT32_C(4)  // USB EP 0x02 (Bulk OUT, Debug Console)
#define TB376FC_USB_PHY_EP_DBG_IN              UINT32_C(5)  // USB EP 0x82 (Bulk IN,  Debug Console)
#define TB376FC_USB_PHY_EP_NCM_INT_IN          UINT32_C(7)  // USB EP 0x83 (Interrupt IN, CDC-NCM)
#define TB376FC_USB_NUM_ACTIVE_PHY_EPS         UINT32_C(8)

#define TB376FC_USB_EP0_MAX_DATA_BYTES         UINT32_C(512)
#define TB376FC_USB_EVT_BUF_DEFAULT_BYTES      UINT32_C(256)
#define TB376FC_USB_BULK_RING_SLOTS            UINT32_C(16)
#define TB376FC_USB_BULK_RING_TRB_COUNT        (TB376FC_USB_BULK_RING_SLOTS + 1U)  // 16 data + 1 link
#define TB376FC_USB_DMA_PAGE_BYTES             UINT32_C(4096)

// Standard USB 2.0/3.0 Request Codes & Descriptor Types
#define TB376FC_USB_REQ_GET_STATUS             UINT8_C(0x00)
#define TB376FC_USB_REQ_CLEAR_FEATURE          UINT8_C(0x01)
#define TB376FC_USB_REQ_SET_FEATURE            UINT8_C(0x03)
#define TB376FC_USB_REQ_SET_ADDRESS            UINT8_C(0x05)
#define TB376FC_USB_REQ_GET_DESCRIPTOR         UINT8_C(0x06)
#define TB376FC_USB_REQ_GET_CONFIGURATION      UINT8_C(0x08)
#define TB376FC_USB_REQ_SET_CONFIGURATION      UINT8_C(0x09)
#define TB376FC_USB_REQ_GET_INTERFACE          UINT8_C(0x0a)
#define TB376FC_USB_REQ_SET_INTERFACE          UINT8_C(0x0b)

#define TB376FC_USB_DT_DEVICE                  UINT8_C(0x01)
#define TB376FC_USB_DT_CONFIG                  UINT8_C(0x02)
#define TB376FC_USB_DT_STRING                  UINT8_C(0x03)
#define TB376FC_USB_DT_INTERFACE               UINT8_C(0x04)
#define TB376FC_USB_DT_ENDPOINT                UINT8_C(0x05)
#define TB376FC_USB_DT_DEVICE_QUALIFIER        UINT8_C(0x06)
#define TB376FC_USB_DT_BOS                     UINT8_C(0x0f)
#define TB376FC_USB_DT_DEVICE_CAPABILITY       UINT8_C(0x10)
#define TB376FC_USB_DT_SS_EP_COMP              UINT8_C(0x30)

// Apple USBMux / TB376FC Device Identity Defaults
#define TB376FC_USB_DEFAULT_VID                UINT16_C(0x05ac)
#define TB376FC_USB_DEFAULT_PID                UINT16_C(0x12a8)
#define TB376FC_USB_DEFAULT_BCD_DEVICE         UINT16_C(0x0100)
#define TB376FC_USB_USBMUX_CLASS               UINT8_C(0xff)
#define TB376FC_USB_USBMUX_SUBCLASS            UINT8_C(0xfe)
#define TB376FC_USB_USBMUX_PROTOCOL            UINT8_C(0x02)
#define TB376FC_USB_DEBUG_CLASS                UINT8_C(0xff)
#define TB376FC_USB_DEBUG_SUBCLASS             UINT8_C(0xdb)
#define TB376FC_USB_DEBUG_PROTOCOL             UINT8_C(0x01)

// ---------------------------------------------------------------------------
// Hardware I/O Operations Vector (mockable on host, MMIO on XNU arm64e)
// ---------------------------------------------------------------------------
typedef struct {
    void *ctx;
    int (*read32)(void *ctx, uint64_t physAddr, uint32_t *outVal);
    int (*write32)(void *ctx, uint64_t physAddr, uint32_t value);
    void (*dsb)(void *ctx);
    void (*udelay)(void *ctx, uint32_t usec);
    void (*cacheCleanInvalidate)(void *ctx, void *va, uint64_t pa, size_t bytes);
} Tb376fcDwc3Ops;

// ---------------------------------------------------------------------------
// 16-Byte DWC3 TRB Structure
// ---------------------------------------------------------------------------
typedef struct {
    uint32_t bpl;
    uint32_t bph;
    uint32_t size;
    uint32_t ctrl;
} Tb376fcDwc3Trb;

// ---------------------------------------------------------------------------
// 8-Byte USB Control SETUP Packet
// ---------------------------------------------------------------------------
typedef struct {
    uint8_t bmRequestType;
    uint8_t bRequest;
    uint16_t wValue;
    uint16_t wIndex;
    uint16_t wLength;
} Tb376fcUsbSetupPacket;

// ---------------------------------------------------------------------------
// Mode 1 Read-Only Probe Snapshots (ZERO MMIO WRITES)
// ---------------------------------------------------------------------------
typedef struct {
    uint32_t qusb2PhyBcr;
    uint32_t usb30PrimBcr;
    uint32_t usb30PrimGdscr;
    uint32_t usb3PhyGdscr;
    uint32_t masterCbcr;
    uint32_t sleepCbcr;
    uint32_t mockUtmiCbcr;
    uint32_t cfgNocAxiCbcr;
    uint32_t aggreAxiCbcr;
    uint32_t phyAuxCbcr;
    uint32_t phyComAuxCbcr;
    uint32_t phyPipeCbcr;
    bool primGdsOn;
    bool phyGdsOn;
    bool outOfReset;
    bool masterRunning;
    bool cfgNocEnabled;
    bool aggreEnabled;
    bool clocksReady;
} Tb376fcUsbGccSnapshot;

typedef struct {
    uint32_t scr0;
    uint32_t idr0;
    uint32_t idr1;
    uint32_t idr2;
    uint32_t sgfsr;
    uint32_t numCb;
    uint32_t numS2Cb;
    uint32_t numSmrg;
    uint32_t pageShift;
    uint32_t globalPages;
    uint64_t pageSize;
    uint64_t totalBytes;
    uint32_t exids;
    uint32_t useExids;
    uint32_t sms;
    uint32_t iasBits;
    uint32_t oasBits;
    uint32_t ubsBits;
    bool boundsOk;
    bool highDramCovered;
    bool sgfsrClean;
    uint32_t matchingSmrCount;
    int32_t matchingSmrSlot;
    uint32_t matchingSmrVal;
    uint32_t matchingS2crVal;
    bool matchingMaskedOrShared;
    bool alreadyBypass;
    int32_t exclusiveBank;
    uint32_t matchedCbar;
    uint32_t matchedCba2r;
    uint32_t matchedSctlr;
    uint32_t matchedCbFsr;
    int32_t freeSmrSlot;
    int32_t highestFreeBank;
    int32_t targetSmrSlot;
    int32_t targetBank;
    bool reusedExistingSmr;
    bool planValid;
} Tb376fcUsbSmmuSnapshot;

typedef struct {
    bool probed;
    uint32_t ram1Reg;
    uint32_t generalCfg;
    uint32_t hsPhyCtrl;
    uint32_t ssPhyCtrl;
    uint32_t pwrEvntIrqStat;
    uint32_t pwrEvntIrqMask;
    bool pipeUtmiClkSel;
    bool dbmEnabled;
} Tb376fcUsbQscratchSnapshot;

typedef struct {
    bool probed;
    bool snpsidValid;
    bool isDwc31Or32;
    uint32_t gsnpsid;
    uint32_t verNumber;
    uint32_t verType;
    uint32_t guid;
    uint32_t ghwparams[8];
    uint32_t ghwparams8;
    uint32_t gctl;
    uint32_t gsts;
    uint32_t gusb2phycfg0;
    uint32_t gusb3pipectl0;
    uint32_t dcfg;
    uint32_t dctl;
    uint32_t devten;
    uint32_t dsts;
    uint32_t dalepena;
    uint32_t gevntadrlo0;
    uint32_t gevntadrhi0;
    uint32_t gevntsiz0;
    uint32_t gevntcount0;
    uint32_t numEps;
    uint32_t numInEps;
    uint32_t numEvtBufs;
    uint32_t prtCapDir;
    uint32_t curMode;
    uint32_t connectSpeed;
    bool devCtrlHlt;
} Tb376fcUsbCoreSnapshot;

typedef struct {
    int status;
    Tb376fcUsbGccSnapshot gcc;
    Tb376fcUsbSmmuSnapshot smmu;
    Tb376fcUsbQscratchSnapshot qscratch;
    Tb376fcUsbCoreSnapshot core;
    bool activeTakeoverReady;
} Tb376fcDwc3ProbeResult;

// ---------------------------------------------------------------------------
// Mode 2 Active Peripheral Engine Structures
// ---------------------------------------------------------------------------
typedef enum {
    TB376FC_EP0_SETUP = 0,
    TB376FC_EP0_DATA_IN = 1,
    TB376FC_EP0_DATA_OUT = 2,
    TB376FC_EP0_WAIT_STATUS2_IN = 3,
    TB376FC_EP0_WAIT_STATUS3_OUT = 4,
    TB376FC_EP0_WAIT_STATUS3_IN = 5,
    TB376FC_EP0_STATUS_IN = 6,
    TB376FC_EP0_STATUS_OUT = 7
} Tb376fcEp0State;

typedef struct {
    // Event buffer (must be >= 256 bytes, 64-byte aligned, <= 36-bit PA)
    uint8_t *evtVirt;
    uint64_t evtPhys;
    uint32_t evtBytes;

    // Control page layout (>= 4096 bytes, page aligned, <= 36-bit PA):
    //   +0x000: EP0 SETUP/DATA/STATUS TRBs (4 TRBs = 64 bytes)
    //   +0x040: EP0 8-byte SETUP packet DMA buffer (64 bytes reserved)
    //   +0x080: EP0 control data buffer (512 bytes)
    //   +0x400: Bulk EP2 (0x01 OUT) TRB ring (17 TRBs = 272 bytes, 512B stride)
    //   +0x600: Bulk EP3 (0x81 IN)  TRB ring (17 TRBs = 272 bytes, 512B stride)
    //   +0x800: Bulk EP4 (0x02 OUT) TRB ring (17 TRBs = 272 bytes, 512B stride)
    //   +0xa00: Bulk EP5 (0x82 IN)  TRB ring (17 TRBs = 272 bytes, 512B stride)
    uint8_t *ctrlVirt;
    uint64_t ctrlPhys;
    uint32_t ctrlBytes;
} Tb376fcDwc3DmaArena;

typedef struct {
    uint16_t vendorId;
    uint16_t productId;
    uint16_t bcdDevice;
    uint32_t maxSpeed;  // TB376FC_DWC3_DCFG_HIGHSPEED or SUPERSPEED
    bool maskEventIrq;  // true for poll-only bring-up, false when IRQ wired
    bool enableDebugInterface;  // Fail-closed false by default (prod); true only when tb376fc-usb-dbg=1 & probe!=1
    uint32_t cmdTimeoutLoops;
} Tb376fcDwc3Config;

typedef struct {
    bool inUse;
    uint8_t *bufVirt;
    uint64_t bufPhys;
    uint32_t requestedBytes;
    uint32_t tag;
} Tb376fcDwc3BulkReq;

typedef struct {
    bool completed;
    uint32_t phyEp;
    uint32_t tag;
    uint32_t requestedBytes;
    uint32_t actualBytes;
    uint32_t trbStatus;
    int status;
} Tb376fcDwc3BulkCompletion;

typedef void (*Tb376fcDwc3BulkCompleteFn)(void *cbCtx, const Tb376fcDwc3BulkCompletion *comp);

typedef struct {
    bool enabled;
    bool stalled;
    bool xferActive;
    bool isIn;
    uint8_t usbEpAddr;
    uint8_t fifoNum;
    uint16_t mps;
    uint8_t xferRscIdx;
    uint32_t enqueueIdx;
    uint32_t activeSlot;
    uint32_t queuedHead;
    uint32_t queuedTail;
    uint32_t queuedCount;
    Tb376fcDwc3Trb *trbRingVirt;
    uint64_t trbRingPhys;
    Tb376fcDwc3BulkReq pending[TB376FC_USB_BULK_RING_SLOTS];
    uint32_t completedCount;
    uint64_t completedBytesTotal;
} Tb376fcDwc3BulkEpState;

typedef struct {
    Tb376fcDwc3Ops ops;
    Tb376fcDwc3DmaArena dma;
    Tb376fcDwc3Config cfg;
    Tb376fcDwc3ProbeResult probe;

    bool initialized;
    bool running;
    bool faulted;
    bool smmuProgrammed;
    bool smmuUsingBank;
    int32_t smmuSlot;
    int32_t smmuBank;
    uint64_t smmuCbFsrPhys;
    uint32_t lastSgfsr;
    uint32_t lastCbFsr;

    bool connected;
    bool configured;
    uint8_t deviceAddress;
    uint8_t configValue;
    uint32_t speed;
    uint16_t ep0Mps;
    uint16_t bulkMps;
    uint32_t linkState;

    uint32_t evtReadOff;
    uint32_t eventsProcessed;
    uint32_t usbResetCount;
    uint32_t connectDoneCount;
    uint32_t disconnectCount;
    uint32_t ep0SetupCount;
    uint32_t ep0StallCount;
    uint32_t smmuFaultCount;
    uint32_t errEventCount;

    Tb376fcEp0State ep0State;
    uint8_t ep0OutRscIdx;
    uint8_t ep0InRscIdx;
    bool ep0OutActive;
    bool ep0InActive;
    Tb376fcUsbSetupPacket lastSetup;
    uint32_t ep0DataLen;

    Tb376fcDwc3Trb *ep0TrbsVirt;
    uint64_t ep0TrbsPhys;
    uint8_t *ep0SetupVirt;
    uint64_t ep0SetupPhys;
    uint8_t *ep0DataVirt;
    uint64_t ep0DataPhys;

    // Indexed by (phyEp - 2) for phyEp in [2..5]
    Tb376fcDwc3BulkEpState bulkEps[4];

    Tb376fcDwc3BulkCompleteFn bulkCompleteCb;
    void *bulkCompleteCtx;
    Tb376fcDwc3BulkCompletion lastCompletion;
    bool hasLastCompletion;
    uint8_t ncmDataAlt;
    bool ncmIntEnabled;
    bool ncmIntActive;
    uint8_t ncmIntRscIdx;
    uint8_t ncmIntNotifyPending;
    uint32_t ncmIntSentCount;
    uint32_t ncmCtrlCount;
    Tb376fcDwc3Trb *ncmIntTrbVirt;
    uint64_t ncmIntTrbPhys;
    uint8_t *ncmIntBufVirt;
    uint64_t ncmIntBufPhys;
    uint32_t configGeneration;
} Tb376fcDwc3Engine;

// ---------------------------------------------------------------------------
// Core Pure C/C++ API (available in both host test & arm64e XNU builds)
// ---------------------------------------------------------------------------
bool tb376fcDwc3IsValidSnpsId(uint32_t gsnpsid);
bool tb376fcDwc3ValidateDmaRange(uint64_t physAddr, uint64_t bytes, uint64_t alignment);
uint32_t tb376fcDwc3DecodeSmmuAddrBits(uint32_t code);

// Mode 1: Strictly read-only hardware probe (ZERO MMIO writes guaranteed)
int tb376fcDwc3Probe(const Tb376fcDwc3Ops *ops, Tb376fcDwc3ProbeResult *out);

// Mode 2: Active DWC3 peripheral engine lifecycle
void tb376fcDwc3DefaultConfig(Tb376fcDwc3Config *cfg);
bool tb376fcDwc3ResolveDebugInterfaceEnable(
    bool hasDbgArg,
    uint32_t dbgVal,
    bool hasDbgProbeArg,
    uint32_t dbgProbeVal);
int tb376fcDwc3Start(
    Tb376fcDwc3Engine *engine,
    const Tb376fcDwc3Ops *ops,
    const Tb376fcDwc3DmaArena *dma,
    const Tb376fcDwc3Config *cfg);
int tb376fcDwc3PollEvents(Tb376fcDwc3Engine *engine, uint32_t *outProcessed);
int tb376fcDwc3SubmitBulkOut(
    Tb376fcDwc3Engine *engine,
    uint32_t phyEp,
    uint8_t *bufVirt,
    uint64_t bufPhys,
    uint32_t bytes,
    uint32_t tag);
int tb376fcDwc3SubmitBulkIn(
    Tb376fcDwc3Engine *engine,
    uint32_t phyEp,
    const uint8_t *bufVirt,
    uint64_t bufPhys,
    uint32_t bytes,
    uint32_t tag);
void tb376fcDwc3SetBulkCallback(
    Tb376fcDwc3Engine *engine,
    Tb376fcDwc3BulkCompleteFn cb,
    void *cbCtx);
int tb376fcDwc3Disconnect(Tb376fcDwc3Engine *engine);
int tb376fcDwc3SoftReset(Tb376fcDwc3Engine *engine);
void tb376fcDwc3QuiesceOnFault(Tb376fcDwc3Engine *engine);

// ---------------------------------------------------------------------------
// XNU Boot-Arg Gated Entrypoints & Telemetry Globals
// (boot-args: tb376fc-usb-probe=1, tb376fc-usb=1; OFF by default)
// ---------------------------------------------------------------------------
extern volatile uint32_t tb376fc_usb_mode;
extern volatile int tb376fc_usb_probe_status;
extern volatile uint32_t tb376fc_usb_gsnpsid;
extern volatile uint32_t tb376fc_usb_gctl;
extern volatile uint32_t tb376fc_usb_dsts;
extern volatile uint32_t tb376fc_usb_qscratch_gcfg;
extern volatile int tb376fc_usb_start_status;
extern volatile uint32_t tb376fc_usb_connected;
extern volatile uint32_t tb376fc_usb_configured;
extern volatile uint32_t tb376fc_usb_speed;
extern volatile uint32_t tb376fc_usb_smmu_faults;

int tb376fc_dwc3_usb_probe(void);
int tb376fc_dwc3_usb_start(void);
int tb376fc_dwc3_usb_poll(void);
int tb376fc_dwc3_usb_stop(void);

#ifdef __cplusplus
}
#endif

#endif  // TB376FC_DWC3_USB_H
