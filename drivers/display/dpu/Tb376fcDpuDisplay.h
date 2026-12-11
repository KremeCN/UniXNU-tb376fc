// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735, CSOT NT36536 3504x2190 @ 144 Hz):
// - Mode 1: Strictly read-only DPU/DISPCC/DSI/SMMU/Backlight hardware probe (ZERO MMIO writes)
// - Mode 2: Fullscreen 3504x2190 High DRAM scanout relocation ([0x9e0000000, 0x9e2000000))
//           via APPS_SMMU Stage-1 3-level LPAE + active SSPP/CTL flush handshake,
//           preserving disp_rdump_region [0xfc800000, 0xfd000000) 100% untouched
// - Backlight: Dual-channel GENI I2C FIFO external backlight driver (QUPv3_1 SE2 LEFT +
//              QUPv3_2 SE9 RIGHT) supporting AW99706 (0x76, primary) and SY7758/JW1168
// Dual-mode build: host unit tests (-DTB376FC_DISPLAY_HOST_TEST=1) and arm64e iPadOS 27 XNU.
#ifndef TB376FC_DPU_DISPLAY_H
#define TB376FC_DPU_DISPLAY_H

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
    TB376FC_DISP_OK = 0,
    TB376FC_DISP_ERR_ARG = -1,
    TB376FC_DISP_ERR_MMIO = -2,
    TB376FC_DISP_ERR_CLOCKS_OFF = -3,
    TB376FC_DISP_ERR_READONLY_VIOLATION = -4,
    TB376FC_DISP_ERR_RDUMP_OVERLAP = -5,
    TB376FC_DISP_ERR_FB_BOUNDS = -6,
    TB376FC_DISP_ERR_FB_GEOMETRY = -7,
    TB376FC_DISP_ERR_SMMU_BOUNDS = -8,
    TB376FC_DISP_ERR_SMMU_WIDTH = -9,
    TB376FC_DISP_ERR_SMMU_FAULT = -10,
    TB376FC_DISP_ERR_SMMU_NO_BANK = -11,
    TB376FC_DISP_ERR_NO_ACTIVE_PIPE = -12,
    TB376FC_DISP_ERR_CTL_FLUSH_TIMEOUT = -13,
    TB376FC_DISP_ERR_NOT_PROBED = -14,
    TB376FC_DISP_ERR_BL_NOT_READY = -15,
    TB376FC_DISP_ERR_I2C_PROTO = -16,
    TB376FC_DISP_ERR_I2C_NACK = -17,
    TB376FC_DISP_ERR_I2C_TIMEOUT = -18,
    TB376FC_DISP_ERR_BL_NO_CHIP = -19,
    TB376FC_DISP_ERR_PT_TOO_SMALL = -20
};

// ============================================================================
// Panel Geometry, Forbidden disp_rdump_region, and High DRAM Bounds
// ============================================================================
#define TB376FC_DISP_RDUMP_BEGIN          UINT64_C(0x00000000fc800000)
#define TB376FC_DISP_RDUMP_END            UINT64_C(0x00000000fd000000)
#define TB376FC_DISP_RDUMP_SIZE           UINT64_C(0x0000000000800000)

#define TB376FC_ABL_SPLASH_BASE           UINT64_C(0x00000000fc800000)
#define TB376FC_ABL_SPLASH_RESV_SIZE      UINT64_C(0x0000000002b00000) // [0xfc800000, 0xff300000)
#define TB376FC_ABL_SPLASH_MAP_END        UINT64_C(0x00000000ff400000) // 2 MiB rounded end

#define TB376FC_FULL_FB_WIDTH             UINT32_C(3504)
#define TB376FC_FULL_FB_HEIGHT            UINT32_C(2190)
#define TB376FC_FULL_FB_HALF_WIDTH        UINT32_C(1752)
#define TB376FC_FULL_FB_BPP               UINT32_C(4)
#define TB376FC_FULL_FB_STRIDE            UINT32_C(14016)              // 3504 * 4
#define TB376FC_FULL_FB_BYTES             UINT64_C(30695040)           // 3504 * 2190 * 4 = 0x1d45e80

#define TB376FC_HIGH_DRAM_BASE            UINT64_C(0x00000008c0000000)
#define TB376FC_M6_UEFI_END               UINT64_C(0x00000009e0000000) // M6 4.5 GiB UEFI window end
#define TB376FC_HIGH_DRAM_RESV_FLOOR      UINT64_C(0x00000009f4110000) // First High DRAM reservation (iomem.txt)
#define TB376FC_HIGH_DRAM_END             UINT64_C(0x0000000a00000000)
#define TB376FC_DMA_36BIT_LIMIT           UINT64_C(0x0000001000000000) // 2^36 = 64 GiB

#define TB376FC_RELOC_FB_DEFAULT_PA       UINT64_C(0x00000009e0000000)
#define TB376FC_RELOC_FB_WINDOW_BYTES     UINT64_C(0x0000000002000000) // 32 MiB [0x9e0000000, 0x9e2000000)
#define TB376FC_RELOC_FB_DEFAULT_IOVA     UINT32_C(0x80000000)         // 2 MiB-aligned 32-bit DPU IOVA

#define TB376FC_PAGE_SIZE_4K              UINT64_C(0x1000)
#define TB376FC_BLOCK_SIZE_2M             UINT64_C(0x200000)
#define TB376FC_SMMU_PT_MIN_2M_BYTES      (UINT64_C(3) * TB376FC_PAGE_SIZE_4K)  // L1 + L2_reloc + L2_splash
#define TB376FC_SMMU_PT_MIN_4K_BYTES      (UINT64_C(19) * TB376FC_PAGE_SIZE_4K) // + 16 L3 tables (32 MiB)

// ============================================================================
// SM8735 DISPCC (clock-controller@af00000)
// ============================================================================
#define TB376FC_DISPCC_BASE               UINT64_C(0x000000000af00000)
#define TB376FC_DISPCC_SIZE               UINT64_C(0x0000000000020000)
#define TB376FC_DISPCC_MDSS_MDP_CBCR      UINT32_C(0x08010)
#define TB376FC_DISPCC_MDSS_AHB_CBCR      UINT32_C(0x080b0)
#define TB376FC_DISPCC_MDSS_CORE_GDSCR    UINT32_C(0x09000)
#define TB376FC_DISPCC_GDSCR_PWR_ON       UINT32_C(0x80000000)
#define TB376FC_DISPCC_CBCR_CLK_EN        UINT32_C(0x00000001)
#define TB376FC_DISPCC_CBCR_CLK_OFF       UINT32_C(0x80000000)

// ============================================================================
// SM8735 MDSS / DPU (qcom,mdss_mdp@ae00000, verified from running.dts & msm_drm.ko)
// ============================================================================
#define TB376FC_MDSS_BASE                 UINT64_C(0x000000000ae00000)
#define TB376FC_MDSS_SIZE                 UINT64_C(0x0000000000093800)
#define TB376FC_MDSS_HW_VERSION_OFF       UINT32_C(0x00000)
#define TB376FC_MDP_TOP_OFF               UINT32_C(0x01000) // qcom,sde-off

#define TB376FC_DPU_SSPP_COUNT            UINT32_C(7)
#define TB376FC_DPU_CTL_COUNT             UINT32_C(4)
#define TB376FC_DPU_DSI_INTF_COUNT        UINT32_C(2)

// SSPP block offsets from TB376FC_MDSS_BASE (0x0ae00000)
#define TB376FC_SSPP_VIG0_OFF             UINT32_C(0x05000)
#define TB376FC_SSPP_VIG1_OFF             UINT32_C(0x07000)
#define TB376FC_SSPP_DMA0_OFF             UINT32_C(0x25000)
#define TB376FC_SSPP_DMA1_OFF             UINT32_C(0x27000)
#define TB376FC_SSPP_DMA2_OFF             UINT32_C(0x29000)
#define TB376FC_SSPP_DMA3_OFF             UINT32_C(0x2b000)
#define TB376FC_SSPP_DMA4_OFF             UINT32_C(0x2d000)

// SSPP register offsets (relative to SSPP block base)
#define TB376FC_SSPP_SRC_SIZE             UINT32_C(0x000)
#define TB376FC_SSPP_SRC_IMG_SIZE         UINT32_C(0x004)
#define TB376FC_SSPP_SRC_XY               UINT32_C(0x008)
#define TB376FC_SSPP_OUT_SIZE             UINT32_C(0x00c)
#define TB376FC_SSPP_OUT_XY               UINT32_C(0x010)
#define TB376FC_SSPP_SRC0_ADDR            UINT32_C(0x014)
#define TB376FC_SSPP_SRC1_ADDR            UINT32_C(0x018)
#define TB376FC_SSPP_SRC2_ADDR            UINT32_C(0x01c)
#define TB376FC_SSPP_SRC3_ADDR            UINT32_C(0x020)
#define TB376FC_SSPP_SRC_YSTRIDE0         UINT32_C(0x024)
#define TB376FC_SSPP_SRC_YSTRIDE1         UINT32_C(0x028)
#define TB376FC_SSPP_SRC_FORMAT           UINT32_C(0x030)
#define TB376FC_SSPP_SRC_UNPACK_PATTERN   UINT32_C(0x034)
#define TB376FC_SSPP_SRC_OP_MODE          UINT32_C(0x038)
#define TB376FC_SSPP_FETCH_CONFIG         UINT32_C(0x048)

// CTL block offsets from TB376FC_MDSS_BASE (0x0ae00000)
#define TB376FC_CTL0_OFF                  UINT32_C(0x16000)
#define TB376FC_CTL_STRIDE                UINT32_C(0x01000)
#define TB376FC_CTL_LAYER0                UINT32_C(0x000)
#define TB376FC_CTL_LAYER1                UINT32_C(0x004)
#define TB376FC_CTL_LAYER2                UINT32_C(0x008)
#define TB376FC_CTL_LAYER3                UINT32_C(0x00c)
#define TB376FC_CTL_LAYER4                UINT32_C(0x010)
#define TB376FC_CTL_TOP                   UINT32_C(0x014)
#define TB376FC_CTL_FLUSH                 UINT32_C(0x018)
#define TB376FC_CTL_START                 UINT32_C(0x01c)
#define TB376FC_CTL_ACTIVE                UINT32_C(0x0e0)
#define TB376FC_CTL_FETCH_PIPE_ACTIVE     UINT32_C(0x0fc)

// INTF1 (DSI0) & INTF2 (DSI1) offsets from TB376FC_MDSS_BASE (0x0ae00000)
#define TB376FC_INTF1_OFF                 UINT32_C(0x36000)
#define TB376FC_INTF2_OFF                 UINT32_C(0x37000)
#define TB376FC_INTF_TIMING_ENGINE_EN     UINT32_C(0x000)
#define TB376FC_INTF_FRAME_COUNT          UINT32_C(0x0ac)
#define TB376FC_INTF_LINE_COUNT           UINT32_C(0x0b0)

// ============================================================================
// Dual-DSI Controllers (qcom,dsi-ctrl-hw-v2.9)
// ============================================================================
#define TB376FC_DSI0_CTRL_BASE            UINT64_C(0x000000000ae94000)
#define TB376FC_DSI1_CTRL_BASE            UINT64_C(0x000000000ae96000)
#define TB376FC_DSI_CTRL_SIZE             UINT64_C(0x0000000000001000)
#define TB376FC_DSI_REG_CTRL              UINT32_C(0x004)
#define TB376FC_DSI_REG_STATUS            UINT32_C(0x008)
#define TB376FC_DSI_REG_VIDEO_MODE_CTRL   UINT32_C(0x010)
#define TB376FC_DSI_REG_INT_CTRL          UINT32_C(0x110)
#define TB376FC_DSI_REG_CLK_CTRL          UINT32_C(0x11c)
#define TB376FC_DSI_CTRL_EN_BIT           UINT32_C(1u << 0)
#define TB376FC_DSI_CTRL_VIDEO_MODE_BIT   UINT32_C(1u << 1)
#define TB376FC_DSI_CTRL_CMD_MODE_BIT     UINT32_C(1u << 2)

// ============================================================================
// APPS SMMU (apps-smmu@15000000, qcom,qsmmu-v500, Display SIDs 0x800/mask 0x02)
// ============================================================================
#define TB376FC_APPS_SMMU_BASE            UINT64_C(0x0000000015000000)
#define TB376FC_APPS_SMMU_SIZE            UINT64_C(0x0000000000100000)
#define TB376FC_DISP_SMMU_UNSEC_SID       UINT32_C(0x800)
#define TB376FC_DISP_SMMU_UNSEC_MASK      UINT32_C(0x002)
#define TB376FC_DISP_SMMU_SEC_SID         UINT32_C(0x801)

#define TB376FC_SMMU_GR0_sCR0             UINT32_C(0x000)
#define TB376FC_SMMU_GR0_IDR0             UINT32_C(0x020)
#define TB376FC_SMMU_GR0_IDR1             UINT32_C(0x024)
#define TB376FC_SMMU_GR0_IDR2             UINT32_C(0x028)
#define TB376FC_SMMU_GR0_sGFSR            UINT32_C(0x048)
#define TB376FC_SMMU_GR0_SMR_BASE         UINT32_C(0x800)
#define TB376FC_SMMU_GR0_S2CR_BASE        UINT32_C(0xc00)
#define TB376FC_SMMU_GR1_CBAR_OFF         UINT32_C(0x000)
#define TB376FC_SMMU_GR1_CBA2R_OFF        UINT32_C(0x800)

#define TB376FC_SMMU_CB_SCTLR_OFF         UINT32_C(0x000)
#define TB376FC_SMMU_CB_TCR2_OFF          UINT32_C(0x010)
#define TB376FC_SMMU_CB_TTBR0_LO_OFF      UINT32_C(0x020)
#define TB376FC_SMMU_CB_TTBR0_HI_OFF      UINT32_C(0x024)
#define TB376FC_SMMU_CB_TCR_OFF           UINT32_C(0x030)
#define TB376FC_SMMU_CB_MAIR0_OFF         UINT32_C(0x038)
#define TB376FC_SMMU_CB_MAIR1_OFF         UINT32_C(0x03c)
#define TB376FC_SMMU_CB_FSR_OFF           UINT32_C(0x058)
#define TB376FC_SMMU_CB_S1_TLBIALL_OFF    UINT32_C(0x618)
#define TB376FC_SMMU_CB_TLBSYNC_OFF       UINT32_C(0x7f0)
#define TB376FC_SMMU_CB_TLBSTATUS_OFF     UINT32_C(0x7f4)

#define TB376FC_SMMU_CBAR_S1_BYPASS_S2    UINT32_C(0x00010000)
#define TB376FC_SMMU_CBA2R_VA64           UINT32_C(0x00000001)
#define TB376FC_SMMU_CB_SCTLR_M           UINT32_C(1u << 0)
#define TB376FC_SMMU_CB_SCTLR_AFE         UINT32_C(1u << 2)
#define TB376FC_SMMU_CB_SCTLR_HUPCF       UINT32_C(1u << 8)
#define TB376FC_SMMU_CB_TCR2_SEP_NONE     UINT32_C(7u << 15)           // SEP = 7 prevents bit-31 IOVA fault
#define TB376FC_SMMU_CB_TCR_36BIT_4K      UINT32_C(0x0080351c)         // T0SZ=28, IRGN=1, ORGN=1, SH0=3, TG0=0, EPD1=1
#define TB376FC_SMMU_CB_MAIR0_DEFAULT     UINT32_C(0x000044ff)         // Attr0=WB(0xff), Attr1=NC(0x44), Attr2=Dev(0x00)
#define TB376FC_SMMU_CB_TLBSTATUS_SACTIVE UINT32_C(1u << 0)
// SM8735 QSMMU-500 CB_FSR permanently reports bit 10 (0x400, FSR_FORMAT); mask actual fault bits only
// (matches hardware-verified Tb376fcNovatekTouch.cpp kSmmuCbFsrFaultMask).
#define TB376FC_SMMU_CB_FSR_FAULT_MASK    UINT32_C(0xC00001FE)

// ============================================================================
// External Dual-I2C Backlight Hardware (AW99706 / SY7758 / JW1168) + TLMM BL_EN
// ============================================================================
#define TB376FC_TLMM_GPIO_BASE            UINT64_C(0x000000000f100000) // Per-GPIO region; never read [0xf000000, 0xf100000)
#define TB376FC_TLMM_GPIO_STRIDE          UINT64_C(0x0000000000001000)
#define TB376FC_BL_EN_GPIO                UINT32_C(2)                  // qcom,platform-panel-blen-gpio = <&tlmm 2 0>
#define TB376FC_BL_EN_GPIO_PA             (TB376FC_TLMM_GPIO_BASE + (TB376FC_BL_EN_GPIO * TB376FC_TLMM_GPIO_STRIDE))
#define TB376FC_TLMM_REG_CFG              UINT32_C(0x000)
#define TB376FC_TLMM_REG_IN_OUT           UINT32_C(0x004)
#define TB376FC_TLMM_CFG_OE_BIT           UINT32_C(1u << 9)
#define TB376FC_TLMM_IN_BIT               UINT32_C(1u << 0)
#define TB376FC_TLMM_OUT_BIT              UINT32_C(1u << 1)

#define TB376FC_BL_LEFT_I2C_BASE          UINT64_C(0x0000000000a88000) // qupv3_se2_i2c (QUPv3_1 SE2, SPI 0x163)
#define TB376FC_BL_RIGHT_I2C_BASE         UINT64_C(0x0000000000884000) // qupv3_se9_i2c (QUPv3_2 SE9, SPI 0x247)
#define TB376FC_BL_I2C_SIZE               UINT64_C(0x0000000000004000)

// GENI I2C Serial Engine register offsets (verified from i2c-msm-geni.ko)
#define TB376FC_GENI_STATUS               UINT32_C(0x040)
#define TB376FC_GENI_SER_M_CLK_CFG        UINT32_C(0x048)
#define TB376FC_GENI_IF_DISABLE_RO        UINT32_C(0x064)
#define TB376FC_GENI_FW_REVISION_RO       UINT32_C(0x068)
#define TB376FC_GENI_DMA_MODE_EN          UINT32_C(0x258)
#define TB376FC_GENI_I2C_TX_TRANS_LEN     UINT32_C(0x26c)
#define TB376FC_GENI_I2C_RX_TRANS_LEN     UINT32_C(0x270)
#define TB376FC_GENI_I2C_SCL_COUNTERS     UINT32_C(0x278)
#define TB376FC_GENI_M_CMD0               UINT32_C(0x600)
#define TB376FC_GENI_M_CMD_CTRL_REG       UINT32_C(0x604)
#define TB376FC_GENI_M_IRQ_STATUS         UINT32_C(0x610)
#define TB376FC_GENI_M_IRQ_EN             UINT32_C(0x614)
#define TB376FC_GENI_M_IRQ_CLEAR          UINT32_C(0x618)
#define TB376FC_GENI_TX_FIFO0             UINT32_C(0x700)
#define TB376FC_GENI_RX_FIFO0             UINT32_C(0x780)
#define TB376FC_GENI_TX_FIFO_STATUS       UINT32_C(0x800)
#define TB376FC_GENI_RX_FIFO_STATUS       UINT32_C(0x804)
#define TB376FC_GENI_TX_WATERMARK         UINT32_C(0x80c)
#define TB376FC_GENI_RX_WATERMARK         UINT32_C(0x810)
#define TB376FC_GENI_HW_PARAM_0           UINT32_C(0xe24)

#define TB376FC_GENI_PROTO_I2C            UINT32_C(3)
#define TB376FC_GENI_I2C_OP_WRITE         UINT32_C(1)
#define TB376FC_GENI_I2C_OP_READ          UINT32_C(2)
#define TB376FC_GENI_M_OPCODE_SHIFT       UINT32_C(27)
#define TB376FC_GENI_I2C_SLV_ADDR_SHIFT   UINT32_C(9)
#define TB376FC_GENI_I2C_STOP_STRETCH     UINT32_C(1u << 2)
#define TB376FC_GENI_M_CMD_CANCEL         UINT32_C(1u << 2)
#define TB376FC_GENI_M_CMD_ABORT          UINT32_C(1u << 1)
#define TB376FC_GENI_M_IRQ_CMD_DONE       UINT32_C(1u << 0)
#define TB376FC_GENI_M_IRQ_CMD_CANCEL     UINT32_C(1u << 4)
#define TB376FC_GENI_M_IRQ_I2C_NACK       UINT32_C(1u << 10)
#define TB376FC_GENI_M_IRQ_BUS_PROTO_ERR  UINT32_C(1u << 12)
#define TB376FC_GENI_M_IRQ_ARB_LOST       UINT32_C(1u << 13)
#define TB376FC_GENI_M_IRQ_RX_WM          UINT32_C(1u << 26)
#define TB376FC_GENI_M_IRQ_RX_LAST        UINT32_C(1u << 27)
#define TB376FC_GENI_M_IRQ_TX_WM          UINT32_C(1u << 30)
#define TB376FC_GENI_M_IRQ_ERRORS \
    (TB376FC_GENI_M_IRQ_I2C_NACK | TB376FC_GENI_M_IRQ_BUS_PROTO_ERR | TB376FC_GENI_M_IRQ_ARB_LOST | \
     UINT32_C(1u << 1) | UINT32_C(1u << 2) | UINT32_C(1u << 3))

// External backlight IC parameters (verified from msm_drm.ko + uefi-log-readable.txt)
#define TB376FC_BL_AW99706_ADDR           UINT8_C(0x76)
#define TB376FC_BL_AW99706_ID_REG         UINT8_C(0x11)
#define TB376FC_BL_AW99706_ID_VAL         UINT8_C(0x07)
#define TB376FC_BL_AW99706_BRT_MSB_REG    UINT8_C(0x04)
#define TB376FC_BL_AW99706_BRT_LSB_REG    UINT8_C(0x05)

#define TB376FC_BL_SY7758_ADDR            UINT8_C(0x2e)
#define TB376FC_BL_SY7758_ID_REG          UINT8_C(0x03)
#define TB376FC_BL_SY7758_ID_VAL          UINT8_C(0x63)
#define TB376FC_BL_SY7758_BRT_LSB_REG     UINT8_C(0x10)
#define TB376FC_BL_SY7758_BRT_MSB_REG     UINT8_C(0x11)

#define TB376FC_BL_JW1168_ADDR            UINT8_C(0x26)
#define TB376FC_BL_JW1168_ID_REG          UINT8_C(0x0e)
#define TB376FC_BL_JW1168_ID_VAL          UINT8_C(0x68)
#define TB376FC_BL_JW1168_BRT_LSB_REG     UINT8_C(0x0a)
#define TB376FC_BL_JW1168_BRT_MSB_REG     UINT8_C(0x0b)

#define TB376FC_BL_MIN_ACTIVE_LEVEL       UINT32_C(10)   // qcom,mdss-dsi-bl-min-level = <0x0a>
#define TB376FC_BL_MAX_LEVEL              UINT32_C(4095) // qcom,mdss-dsi-bl-max-level = <0xfff>
#define TB376FC_BL_SCALE_NUM              UINT32_C(41)   // stock msm_drm.ko normal scaling: (lvl * 41) / 55
#define TB376FC_BL_SCALE_DEN              UINT32_C(55)
#define TB376FC_BL_MIN_NITS               UINT32_C(2)
#define TB376FC_BL_MID_NITS               UINT32_C(160)
#define TB376FC_BL_MAX_NITS               UINT32_C(600)

typedef enum {
    TB376FC_BL_CHIP_NONE = 0,
    TB376FC_BL_CHIP_AW99706 = 1,
    TB376FC_BL_CHIP_SY7758 = 2,
    TB376FC_BL_CHIP_JW1168 = 3
} Tb376fcBacklightChipKind;

// ============================================================================
// Hardware Operations Table & Snapshots
// ============================================================================
typedef struct {
    void *ctx;
    int (*read32)(void *ctx, uint64_t physAddr, uint32_t *outVal);
    int (*write32)(void *ctx, uint64_t physAddr, uint32_t value);
    void (*dsb)(void *ctx);
    void (*udelay)(void *ctx, uint32_t usec);
    void (*cacheClean)(void *ctx, void *va, uint64_t pa, size_t bytes);
    int (*write64)(void *ctx, uint64_t physAddr, uint64_t value);
} Tb376fcDisplayOps;

typedef struct {
    uint32_t coreGdscr;
    uint32_t mdpCbcr;
    uint32_t ahbCbcr;
    bool coreGdsOn;
    bool mdpClkRunning;
    bool ahbClkRunning;
    bool clocksReady;
} Tb376fcDispCcSnapshot;

typedef struct {
    uint32_t index;         // 0..6 (VIG0, VIG1, DMA0..DMA4)
    uint32_t mdssOffset;
    uint32_t flushBit;
    uint32_t activeBit;
    bool isVig;
    bool active;
    uint32_t srcSize;       // [31:16] h, [15:0] w
    uint32_t srcImgSize;
    uint32_t srcXy;
    uint32_t outSize;
    uint32_t outXy;
    uint32_t src0Addr;
    uint32_t srcYStride0;
    uint32_t srcFormat;
    uint32_t srcUnpackPattern;
    uint32_t srcOpMode;
    uint32_t fetchConfig;
} Tb376fcDpuSsppSnapshot;

typedef struct {
    uint32_t index;         // 0..3
    uint32_t mdssOffset;
    uint32_t layer[5];
    uint32_t top;
    uint32_t flush;
    uint32_t ctlActive;
    uint32_t fetchPipeActive;
} Tb376fcDpuCtlSnapshot;

typedef struct {
    uint32_t index;         // 1 (DSI0) or 2 (DSI1)
    uint32_t mdssOffset;
    uint32_t timingEn;
    uint32_t frameCount;
    uint32_t lineCount;
} Tb376fcDpuIntfSnapshot;

typedef struct {
    uint32_t index;         // 0 or 1
    uint64_t physBase;
    uint32_t ctrl;
    uint32_t status;
    uint32_t videoModeCtrl;
    uint32_t intCtrl;
    uint32_t clkCtrl;
    bool ctrlEnabled;
    bool videoModeEnabled;
    bool cmdModeEnabled;
} Tb376fcDsiCtrlSnapshot;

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
    uint32_t iasBits;
    uint32_t oasBits;
    uint32_t ubsBits;
    bool boundsOk;
    bool highDramCovered;
    bool sgfsrClean;
    int32_t displayUnsecSmrSlot;
    uint32_t displayUnsecSmr;
    uint32_t displayUnsecS2cr;
    uint32_t displayUnsecS2crType;
    int32_t displayUnsecBank;
    int32_t displaySecSmrSlot;
    int32_t displaySecBank;
    uint32_t cbCbar;
    uint32_t cbCba2r;
    uint32_t cbSctlr;
    uint32_t cbTcr;
    uint32_t cbTcr2;
    uint32_t cbTtbr0Lo;
    uint32_t cbTtbr0Hi;
    uint32_t cbFsr;
    bool stage1Enabled;
    bool bypassMode;
    bool bankFaultClean;
    uint32_t cbMair0;
    uint32_t cbMair1;
} Tb376fcDispSmmuSnapshot;

typedef struct {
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
} Tb376fcBacklightBusSnapshot;

typedef struct {
    uint32_t blEnCfg;
    uint32_t blEnInOut;
    bool blEnOutputEnable;
    bool blEnHigh;
    Tb376fcBacklightBusSnapshot leftBus;
    Tb376fcBacklightBusSnapshot rightBus;
    bool hardwareReady;
} Tb376fcBacklightProbeSnapshot;

typedef struct {
    int status;
    Tb376fcDispCcSnapshot dispcc;
    uint32_t mdssHwVersion;
    uint32_t mdpTopVersion;
    Tb376fcDpuSsppSnapshot sspp[TB376FC_DPU_SSPP_COUNT];
    Tb376fcDpuCtlSnapshot ctl[TB376FC_DPU_CTL_COUNT];
    Tb376fcDpuIntfSnapshot intf[TB376FC_DPU_DSI_INTF_COUNT];
    Tb376fcDsiCtrlSnapshot dsi[TB376FC_DPU_DSI_INTF_COUNT];
    Tb376fcDispSmmuSnapshot smmu;
    Tb376fcBacklightProbeSnapshot backlight;
    int32_t activeCtlIdx;
    uint32_t activePipeMask;       // bit i => sspp[i] active
    uint32_t activePipeFlushMask;  // OR of sspp[i].flushBit for active pipes
    uint32_t activeTotalOutWidth;
    uint32_t activeMaxOutHeight;
    bool discoveredFromFallback;
    bool ablSplashVerified;
} Tb376fcDpuProbeResult;

typedef struct {
    void *virt;        // Page-aligned CPU VA for SMMU stage-1 page tables
    uint64_t phys;     // Page-aligned PA (< 36-bit limit, disjoint from disp_rdump_region)
    size_t bytes;      // >= 12 KiB (2 MiB-aligned targetFbPa) or >= 76 KiB (4 KiB-aligned targetFbPa)
} Tb376fcSmmuPageTableBuf;

typedef struct {
    uint64_t targetFbPa;
    uint64_t targetWindowBytes;     // default TB376FC_RELOC_FB_WINDOW_BYTES (32 MiB)
    uint32_t width;                 // must be 3504
    uint32_t height;                // must be 2190
    uint32_t stride;                // default 14016 (>= 14016, 4-byte aligned)
    uint32_t targetIova;            // default TB376FC_RELOC_FB_DEFAULT_IOVA (0x80000000)
    uint32_t flushTimeoutUs;        // default 50000 (50 ms)
    bool allowInsideUefiWindow;     // false by default: requires targetFbPa >= TB376FC_M6_UEFI_END
    bool useWriteBackSmmuAttr;      // false = Normal NC (0x44), true = Normal WB coherent (0xff)
    Tb376fcSmmuPageTableBuf ptBuf;
} Tb376fcRelocateConfig;

typedef struct {
    int status;
    uint64_t relocatedFbPa;
    uint32_t relocatedIova;
    uint32_t programmedBank;
    uint32_t updatedPipeMask;
    uint32_t flushMask;
    uint32_t preFlushFrameCount;
    uint32_t postFlushFrameCount;
    uint32_t postFlushCtlReg;
    uint32_t postSmmuSgfsr;
    uint32_t postSmmuCbFsr;
    uint32_t latchWaitUs;
    bool usedL3Pages;
    bool smmuProgrammed;
    bool flushLatched;
} Tb376fcRelocateResult;

typedef struct {
    bool ready;
    Tb376fcBacklightChipKind chip;
    uint8_t i2cAddr;
    uint8_t leftChipId;
    uint8_t rightChipId;
    uint32_t currentLevel;
    uint32_t hwEncodedLevel;
    bool hbmEnabled;
    uint32_t writeCount;
    uint32_t errorCount;
} Tb376fcBacklightState;

// ============================================================================
// Pure Core Functions (Callable in both Host Unit Tests and XNU Kernel)
// ============================================================================
bool tb376fcDisplayOverlapsRdump(uint64_t physBase, uint64_t bytes);

int tb376fcDisplayValidateFbRange(
    uint64_t physBase,
    uint32_t width,
    uint32_t height,
    uint32_t stride,
    uint64_t regionBytes,
    uint32_t smmuOasBits,
    bool allowInsideUefiWindow);

int tb376fcDisplayProbeReadOnly(
    const Tb376fcDisplayOps *ops,
    Tb376fcDpuProbeResult *out);

int tb376fcDisplayBuildSmmuTables(
    const Tb376fcSmmuPageTableBuf *ptBuf,
    uint32_t relocIova,
    uint64_t targetFbPa,
    uint64_t targetWindowBytes,
    bool useWriteBackAttr,
    bool *outUsedL3);

int tb376fcDisplayRelocateScanout(
    const Tb376fcDisplayOps *ops,
    const Tb376fcDpuProbeResult *probe,
    const Tb376fcRelocateConfig *cfg,
    Tb376fcRelocateResult *out);

uint32_t tb376fcBacklightClampLevel(uint32_t rawLevel, bool allowZero);
uint32_t tb376fcBacklightScaleLevel(uint32_t clampedLevel, bool hbmEnabled);

int tb376fcBacklightEncodeRegs(
    Tb376fcBacklightChipKind chip,
    uint32_t level,
    bool hbmEnabled,
    uint8_t outRegs[2],
    uint8_t outVals[2]);

uint32_t tb376fcBacklightDecodeRegs(
    Tb376fcBacklightChipKind chip,
    uint8_t val0,
    uint8_t val1);

uint32_t tb376fcBacklightNits1616ToLevel(int32_t nits1616);
uint32_t tb376fcBacklightLevelToMilliNits(uint32_t level);

int tb376fcBacklightProbeDevices(
    const Tb376fcDisplayOps *ops,
    const Tb376fcDpuProbeResult *probe,
    Tb376fcBacklightState *state);

int tb376fcBacklightSetLevel(
    const Tb376fcDisplayOps *ops,
    Tb376fcBacklightState *state,
    uint32_t level,
    bool hbmEnabled);

int tb376fcBacklightGetLevel(
    const Tb376fcDisplayOps *ops,
    Tb376fcBacklightState *state,
    uint32_t *outLevel);

// ============================================================================
// UEFI Stage6 v2 Handoff Record (at 0x9e1fff000) & Early XNU FB Probe
// ============================================================================
#define TB376FC_UEFI_DIAG_PA                UINT64_C(0x00000009e1fff000)
#define TB376FC_UEFI_DIAG_MAGIC             UINT64_C(0x5545464952454c39)
#define TB376FC_UEFI_DIAG_FIRST_DRAWN_LEN   24u

typedef struct {
    uint64_t magic;
    uint32_t version;
    uint32_t relocated;
    uint32_t failStep;
    int32_t  probeStatus;
    int32_t  relocStatus;
    uint32_t activePipeMask;
    uint32_t smmuBank;
    uint32_t outWidth;
    uint32_t outHeight;
    uint32_t preSrc0;
    uint32_t postFsr;
    uint32_t latchUs;
    uint32_t gopHeight;
    uint32_t blockedWrites;
    uint64_t frameBufferBase;
    // v2 fields (offset 72..135)
    uint32_t ebsFired;
    uint32_t preEbsTop600NonBlk;
    uint32_t preEbsFullNonBlk;
    uint32_t postEbsTop600NonBlk;
    uint32_t conOutDrawnCnt;
    uint32_t conOutSuppressedCnt;
    uint32_t rawFetchPipeActive;
    uint32_t postSplashPipeMask;
    uint32_t preSplashPipeMask;
    uint32_t flags;
    char     conOutFirstDrawn[TB376FC_UEFI_DIAG_FIRST_DRAWN_LEN];
} Tb376fcUefiDiagRecordV2;

typedef struct {
    uint32_t valid;
    uint32_t top600NonBlk;
    uint32_t fullNonBlk;
    uint32_t greenPx;
    uint32_t textPx;
    int32_t  firstY;
    int32_t  lastY;
} Tb376fcEarlyFbMetrics;

bool tb376fcDpuScanEarlyFb(
    const volatile void *fbVirt,
    uint64_t fbPa,
    uint64_t bytes,
    uint32_t width,
    uint32_t height,
    uint32_t stride,
    Tb376fcEarlyFbMetrics *out);

bool tb376fcDpuParseUefiDiagRecord(
    const void *rawBytes,
    size_t rawLen,
    Tb376fcUefiDiagRecordV2 *out);

// ============================================================================
// XNU Kernel Boot-Arg Gated C Entrypoints & Diagnostic Telemetry
// ============================================================================
extern volatile int tb376fc_dpu_probe_status;
extern volatile int tb376fc_dpu_relocate_status;
extern volatile uint32_t tb376fc_dpu_active_pipe_mask;
extern volatile uint64_t tb376fc_dpu_relocated_pa;
extern volatile uint32_t tb376fc_dpu_relocated_iova;
extern volatile uint32_t tb376fc_bl_chip_kind;
extern volatile uint32_t tb376fc_bl_level;
extern volatile uint32_t tb376fc_bl_ready;
extern volatile uint32_t tb376fc_dpu_blocked_writes;
extern volatile uint32_t tb376fc_uefi_diag_version;
extern volatile uint32_t tb376fc_uefi_ebs_fired;
extern volatile uint32_t tb376fc_uefi_pre_ebs_top600;
extern volatile uint32_t tb376fc_uefi_pre_ebs_full;
extern volatile uint32_t tb376fc_uefi_post_ebs_top600;
extern volatile uint32_t tb376fc_uefi_conout_drawn;
extern volatile uint32_t tb376fc_uefi_conout_supp;
extern volatile uint32_t tb376fc_uefi_raw_fpa;
extern volatile uint32_t tb376fc_uefi_pre_spipe;
extern volatile uint32_t tb376fc_uefi_post_spipe;
extern volatile uint32_t tb376fc_uefi_flags;
extern char tb376fc_uefi_conout_first[TB376FC_UEFI_DIAG_FIRST_DRAWN_LEN];
extern volatile uint32_t tb376fc_early_fb_valid;
extern volatile uint32_t tb376fc_early_fb_top600;
extern volatile uint32_t tb376fc_early_fb_full;
extern volatile uint32_t tb376fc_early_fb_green;
extern volatile uint32_t tb376fc_early_fb_text;
extern volatile int32_t  tb376fc_early_fb_first_y;
extern volatile int32_t  tb376fc_early_fb_last_y;

int tb376fc_dpu_display_probe(void);
int tb376fc_dpu_display_start(void);
int tb376fc_display_set_brightness(uint32_t level);
int tb376fc_display_get_brightness(uint32_t *out_level);

#ifdef __cplusplus
}
#endif

#endif // TB376FC_DPU_DISPLAY_H
