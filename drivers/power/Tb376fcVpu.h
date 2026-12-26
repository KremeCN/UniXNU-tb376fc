/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
 * iPadOS 27.0.1 (24A446, xnu-12377.121.6, arm64e)
 *
 * Qualcomm Iris 3.3 (qcom,tuna-vidc@0x0aa00000) Hardware Video
 * Decode Driver (`Tb376fcIrisVpuService` + `Tb376fcIrisVpuUserClient`).
 *
 * Dual-mode freestanding C11 (-pedantic) / C++17 public header.
 * Unique symbol prefix: tb376fc_iris_vpu_*.
 */
#ifndef TB376FC_IRIS_VPU_H
#define TB376FC_IRIS_VPU_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================== */
/* 1. Verified SM8735P Iris 3.3 Hardware Constants (running.dts + .ko)        */
/* ========================================================================== */

#define TB376FC_VPU_GCC_BASE                   UINT64_C(0x0000000000100000)
#define TB376FC_VPU_GCC_SIZE                   UINT64_C(0x0000000000040000)
#define TB376FC_VPU_GCC_VIDEO_AHB_CBCR         UINT32_C(0x32004)
#define TB376FC_VPU_GCC_QMIP_VCODEC_AHB_CBCR   UINT32_C(0x3200c)
#define TB376FC_VPU_GCC_QMIP_V_CPU_AHB_CBCR    UINT32_C(0x32010)
#define TB376FC_VPU_GCC_VIDEO_AXI0_CBCR        UINT32_C(0x32018)
#define TB376FC_VPU_GCC_VIDEO_XO_CBCR          UINT32_C(0x32038)

#define TB376FC_VPU_VCODEC_BASE                UINT64_C(0x000000000aa00000)
#define TB376FC_VPU_VCODEC_SIZE                UINT64_C(0x00000000000f0000)
#define TB376FC_VPU_VIDEO_CC_BASE              UINT64_C(0x000000000aaf0000)
#define TB376FC_VPU_VIDEO_CC_SIZE              UINT64_C(0x0000000000010000)
#define TB376FC_VPU_SMMU_APPS_BASE             UINT64_C(0x0000000015000000)
#define TB376FC_VPU_SMMU_APPS_SIZE             UINT64_C(0x0000000000100000)
#define TB376FC_VPU_SF_QTB_BASE                UINT64_C(0x00000000017b7000)
#define TB376FC_VPU_SF_QTB_SIZE                UINT64_C(0x0000000000001000)
#define TB376FC_VPU_CARVEOUT_BASE              UINT64_C(0x0000000095f00000)
#define TB376FC_VPU_CARVEOUT_SIZE              UINT64_C(0x0000000000800000) /* 8 MiB */

#define TB376FC_VPU_PAS_ID                     UINT32_C(9)
#define TB376FC_VPU_GIC_SPI                    UINT32_C(174)
#define TB376FC_VPU_GIC_INTID                  UINT32_C(206)
#define TB376FC_VPU_FW_NAME                    "vpu30_2v.mbn"
#define TB376FC_VPU_FW_EXPECTED_BYTES          UINT32_C(2335432)
#define TB376FC_VPU_FW_MAX_BYTES               UINT32_C(4194304) /* 4 MiB staging cap */
#define TB376FC_VPU_FW_ELF_MACHINE_XTENSA      UINT16_C(94)
#define TB376FC_VPU_FW_ENTRY_VA                UINT32_C(0x0f500000)

/* Forbidden SM8735P physical address windows (TZ / ABL / XBL SEC / Ramdump) */
#define TB376FC_VPU_FORBID_LOW_END             UINT64_C(0x0000000000100000)
#define TB376FC_VPU_FORBID0_BASE               UINT64_C(0x000000000f000000)
#define TB376FC_VPU_FORBID0_END                UINT64_C(0x000000000f100000)
#define TB376FC_VPU_FORBID1_BASE               UINT64_C(0x00000000fc800000)
#define TB376FC_VPU_FORBID1_END                UINT64_C(0x00000000fd000000)
#define TB376FC_VPU_FORBID2_BASE               UINT64_C(0x00000009f4110000)
#define TB376FC_VPU_FORBID2_END                UINT64_C(0x0000000a00000000)
#define TB376FC_VPU_PA_36BIT_LIMIT             UINT64_C(0x0000001000000000)

/* VIDEO_CC@0x0aaf0000 Lucid Evo PLL0 registers (verified from clk-qcom.ko & videocc-tuna.ko) */
#define TB376FC_VPU_VCC_PLL0_BASE              UINT32_C(0x0000) /* PLL_MODE */
#define TB376FC_VPU_VCC_PLL0_OPMODE            UINT32_C(0x0004)
#define TB376FC_VPU_VCC_PLL0_STATE             UINT32_C(0x0008)
#define TB376FC_VPU_VCC_PLL0_STATUS            UINT32_C(0x000c)
#define TB376FC_VPU_VCC_PLL0_L_VAL             UINT32_C(0x0010)
#define TB376FC_VPU_VCC_PLL0_ALPHA_VAL         UINT32_C(0x0014)
#define TB376FC_VPU_VCC_PLL0_USER_CTL          UINT32_C(0x0018)
#define TB376FC_VPU_VCC_PLL0_USER_CTL_U        UINT32_C(0x001c)
#define TB376FC_VPU_VCC_PLL0_CONFIG_CTL        UINT32_C(0x0020)
#define TB376FC_VPU_VCC_PLL0_CONFIG_CTL_U      UINT32_C(0x0024)
#define TB376FC_VPU_VCC_PLL0_CONFIG_CTL_U1     UINT32_C(0x0028)
#define TB376FC_VPU_VCC_PLL0_TEST_CTL          UINT32_C(0x002c)
#define TB376FC_VPU_VCC_PLL0_TEST_CTL_U        UINT32_C(0x0030)
#define TB376FC_VPU_VCC_PLL0_TEST_CTL_U1       UINT32_C(0x0034)
#define TB376FC_VPU_VCC_PLL0_TEST_CTL_U2       UINT32_C(0x0038)
#define TB376FC_VPU_VCC_PLL0_L_576MHZ          UINT32_C(0x4444001e) /* ringosc=0x44 | cal=0x44 | L=0x1e (576 MHz) */
#define TB376FC_VPU_VCC_PLL0_USER_CTL_VAL      UINT32_C(0x00000007) /* PLLOUT_MAIN | EVEN | ODD */
#define TB376FC_VPU_VCC_PLL0_USER_CTL_U_VAL    UINT32_C(0x00000005)
#define TB376FC_VPU_VCC_PLL0_CFG_CTL_VAL       UINT32_C(0x20485699)
#define TB376FC_VPU_VCC_PLL0_CFG_CTL_U_VAL     UINT32_C(0x00182261)
#define TB376FC_VPU_VCC_PLL0_CFG_CTL_U1_VAL    UINT32_C(0x82aa299c)
#define TB376FC_VPU_VCC_PLL0_TEST_CTL_VAL      UINT32_C(0x00000000)
#define TB376FC_VPU_VCC_PLL0_TEST_CTL_U_VAL    UINT32_C(0x00000003)
#define TB376FC_VPU_VCC_PLL0_TEST_CTL_U1_VAL   UINT32_C(0x00009000)
#define TB376FC_VPU_VCC_PLL0_TEST_CTL_U2_VAL   UINT32_C(0x00000034)
#define TB376FC_VPU_VCC_PLL0_MODE_OUTCTRL      UINT32_C(0x00000001)
#define TB376FC_VPU_VCC_PLL0_MODE_RESET_N      UINT32_C(0x00000004)
#define TB376FC_VPU_VCC_PLL0_MODE_LOCK_DET     UINT32_C(0x80000000)

#define TB376FC_VPU_VCC_MVS0_CMD_RCGR          UINT32_C(0x8000)
#define TB376FC_VPU_VCC_MVS0_CFG_RCGR          UINT32_C(0x8004)
#define TB376FC_VPU_VCC_AHB_CMD_RCGR           UINT32_C(0x8018)
#define TB376FC_VPU_VCC_AHB_CFG_RCGR           UINT32_C(0x801c)
#define TB376FC_VPU_VCC_MVS0C_BCR              UINT32_C(0x8030)
#define TB376FC_VPU_VCC_MVS0C_GDSCR            UINT32_C(0x8034)
#define TB376FC_VPU_VCC_MVS0C_CFG_GDSCR        UINT32_C(0x8038) /* POLL_CFG_GDSCR PWR_ON */
#define TB376FC_VPU_VCC_MVS0C_CBCR             UINT32_C(0x804c)
#define TB376FC_VPU_VCC_MVS0_BCR               UINT32_C(0x8088)
#define TB376FC_VPU_VCC_MVS0_GDSCR             UINT32_C(0x808c)
#define TB376FC_VPU_VCC_MVS0_CFG_GDSCR         UINT32_C(0x8090) /* POLL_CFG_GDSCR PWR_ON */
#define TB376FC_VPU_VCC_MVS0_CBCR              UINT32_C(0x80a0)
#define TB376FC_VPU_VCC_AHB_BCR                UINT32_C(0x80d8)
#define TB376FC_VPU_VCC_AHB_CBCR               UINT32_C(0x80dc)
#define TB376FC_VPU_VCC_XO_CMD_RCGR            UINT32_C(0x80f4)
#define TB376FC_VPU_VCC_XO_CBCR                UINT32_C(0x810c)
#define TB376FC_VPU_VCC_XO_ARES                UINT32_C(0x810c)
#define TB376FC_VPU_VCC_SLEEP_CMD_RCGR         UINT32_C(0x8110)
#define TB376FC_VPU_VCC_SLEEP_CBCR             UINT32_C(0x8128)
#define TB376FC_VPU_VCC_MVS0_SHIFT_CBCR        UINT32_C(0x8144)
#define TB376FC_VPU_VCC_MVS0C_SHIFT_CBCR       UINT32_C(0x8148)

#define TB376FC_VPU_GDSCR_SW_COLLAPSE          UINT32_C(0x00000001)
#define TB376FC_VPU_GDSCR_HW_CONTROL           UINT32_C(0x00000002)
#define TB376FC_VPU_GDSCR_RETAIN_FF_ENABLE     UINT32_C(0x00000800)
#define TB376FC_VPU_GDSCR_PWR_ON_MASK          UINT32_C(0x80000000)
#define TB376FC_VPU_BCR_BLK_ARES               UINT32_C(0x00000001)
#define TB376FC_VPU_CBCR_CLK_ENABLE            UINT32_C(0x00000001)
#define TB376FC_VPU_CBCR_ARES_BIT              UINT32_C(0x00000004)
#define TB376FC_VPU_CBCR_CLK_OFF_MASK          UINT32_C(0x80000000)
#define TB376FC_VPU_RCGR_CMD_UPDATE            UINT32_C(0x00000001)
#define TB376FC_VPU_RCGR_CFG_PLL0_DIV1         UINT32_C(0x00000101) /* src=1 (PLL0), div=1 */

/* Iris 3.3 (qcom,vidc@0x0aa00000) registers — STRICT UNCLOCKED BARRIER REQUIRED! */
#define TB376FC_VPU_REG_PRESET_10830           UINT32_C(0x00010830) /* tuna_reg_preset_table: 0x33332211 */
#define TB376FC_VPU_REG_PRESET_10834           UINT32_C(0x00010834) /* tuna_reg_preset_table: 0x44444444 */
#define TB376FC_VPU_REG_PRESET_10838           UINT32_C(0x00010838) /* tuna_reg_preset_table: 0x00001011 */
#define TB376FC_VPU_REG_NOC_ERR_LOG_0          UINT32_C(0x00013240) /* Tuna NoC error logger enable: 1 */
#define TB376FC_VPU_REG_NOC_SB_IDLE_0          UINT32_C(0x00013300) /* Tuna NoC sideband idle: bit 15 */
#define TB376FC_VPU_REG_NOC_SB_IDLE_1          UINT32_C(0x00013304) /* Tuna NoC sideband idle: bit 11 */
#define TB376FC_VPU_REG_NOC_SB_IDLE_2          UINT32_C(0x0001330c) /* Tuna NoC sideband idle: bit 23 */
#define TB376FC_VPU_REG_NOC_SB_IDLE_3          UINT32_C(0x00013310) /* Tuna NoC sideband idle: bit 13 */
#define TB376FC_VPU_REG_NOC_ERR_LOG_1          UINT32_C(0x00013508) /* Tuna NoC error logger cfg: 3 */
#define TB376FC_VPU_REG_NOC_ERR_LOG_2          UINT32_C(0x00013518) /* Tuna NoC error logger cfg: 1 */
#define TB376FC_VPU_REG_CPU_CS_A2HSOFTINTCLR   UINT32_C(0x000a001c)
#define TB376FC_VPU_REG_HFI_MMAP_ADDR          UINT32_C(0x000a0024) /* device region base IOVA 0xffade000 */
#define TB376FC_VPU_REG_HFI_MMAP_SIZE          UINT32_C(0x000a0028) /* device region span 0x3000 */
#define TB376FC_VPU_REG_CPU_CS_SCIACMDARG0     UINT32_C(0x000a0048) /* HFI_CTRL_INIT */
#define TB376FC_VPU_REG_CPU_CS_SCIACMDARG1     UINT32_C(0x000a004c) /* HFI_CTRL_STATUS */
#define TB376FC_VPU_REG_HFI_QTBL_INFO          UINT32_C(0x000a0050)
#define TB376FC_VPU_REG_HFI_QTBL_ADDR          UINT32_C(0x000a0054)
#define TB376FC_VPU_REG_HFI_SFR_ADDR           UINT32_C(0x000a005c) /* __boot_firmware_iris33 0x12874 */
#define TB376FC_VPU_REG_HFI_MMAP_BUF_ADDR      UINT32_C(0x000a0060) /* __boot_firmware_iris33 0x128ec (0 on Tuna) */
#define TB376FC_VPU_REG_HFI_UC_REGION_ADDR     UINT32_C(0x000a0064)
#define TB376FC_VPU_REG_HFI_UC_REGION_SIZE     UINT32_C(0x000a0068)
#define TB376FC_VPU_REG_CPU_CS_SYNC_RST        UINT32_C(0x000a013c) /* tuna_reg_preset_table: 0x00000099 */
#define TB376FC_VPU_REG_CPU_CS_H2XSOFTINTEN    UINT32_C(0x000a0148)
#define TB376FC_VPU_REG_CPU_IC_SOFTINT         UINT32_C(0x000a0150)
#define TB376FC_VPU_REG_CPU_CS_X2RPMH          UINT32_C(0x000a0168)

/* tuna_device_region_table (msm_video.ko .rodata+0x18748): 3 device pages mapped in SID 0x1940 */
#define TB376FC_VPU_DEV_REG_RPMH_PA            UINT64_C(0x0000000017421000)
#define TB376FC_VPU_DEV_REG_RPMH_IOVA          UINT32_C(0xffade000)
#define TB376FC_VPU_DEV_REG_AOSS_PA            UINT64_C(0x0000000000508000)
#define TB376FC_VPU_DEV_REG_AOSS_IOVA          UINT32_C(0xffadf000)
#define TB376FC_VPU_DEV_REG_AON_PA             UINT64_C(0x000000000aae0000)
#define TB376FC_VPU_DEV_REG_AON_IOVA           UINT32_C(0xffae0000)
#define TB376FC_VPU_DEV_REG_IOVA_BASE          UINT32_C(0xffade000)
#define TB376FC_VPU_DEV_REG_SIZE               UINT32_C(0x00003000)

#define TB376FC_VPU_REG_WRAPPER_HW_VERSION     UINT32_C(0x000b0000)
#define TB376FC_VPU_REG_WRAPPER_INTR_STATUS    UINT32_C(0x000b000c)
#define TB376FC_VPU_REG_WRAPPER_INTR_MASK      UINT32_C(0x000b0010)
#define TB376FC_VPU_REG_WRAPPER_CORE_CLK_CFG   UINT32_C(0x000b0054)
#define TB376FC_VPU_REG_WRAPPER_CORE_CLK_STAT  UINT32_C(0x000b0058)
#define TB376FC_VPU_REG_WRAPPER_NOC_LPI_CTRL   UINT32_C(0x000b005c)
#define TB376FC_VPU_REG_WRAPPER_NOC_LPI_STAT   UINT32_C(0x000b0060)
#define TB376FC_VPU_REG_WRAPPER_CORE_PWR_STAT  UINT32_C(0x000b0080)
#define TB376FC_VPU_REG_WRAPPER_CORE_PWR_CTRL  UINT32_C(0x000b0084)
#define TB376FC_VPU_REG_WRAPPER_CLOCK_CONFIG   UINT32_C(0x000b0088)

#define TB376FC_VPU_REG_WRAPPER_TZ_CPU_STATUS  UINT32_C(0x000c0010)
#define TB376FC_VPU_REG_WRAPPER_TZ_XTSS_CTRL   UINT32_C(0x000c0014)
#define TB376FC_VPU_REG_WRAPPER_TZ_XTSS_RESET  UINT32_C(0x000c0018)
#define TB376FC_VPU_REG_AON_NOC_LPI_CTRL       UINT32_C(0x000e0000)

#define TB376FC_VPU_HFI_UC_REGION_BYTES        UINT32_C(0x00300000) /* 3 MiB */
#define TB376FC_VPU_HFI_CTRL_INIT_IDLE         UINT32_C(0x00000001)
#define TB376FC_VPU_HFI_CTRL_ERROR_MASK        UINT32_C(0x0000000e)
#define TB376FC_VPU_HFI_CTRL_PC_READY          UINT32_C(0x00000100)
#define TB376FC_VPU_INTR_STATUS_A2H_MASK       UINT32_C(0x4000000c)
#define TB376FC_VPU_INTR_MASK_UNMASK_BITS      UINT32_C(0x0000000c)

/* apps_smmu@0x15000000 SIDs & 32-bit IOVA window (running.dts) */
#define TB376FC_VPU_SID_NS_CMDQ                UINT32_C(0x1940) /* non_secure_cb */
#define TB376FC_VPU_SID_NS_PIXEL               UINT32_C(0x1947) /* non_secure_pixel_cb */
#define TB376FC_VPU_SMMU_BANK_NS_CMDQ          UINT32_C(13)     /* Free bank (>12, !=82) */
#define TB376FC_VPU_SMMU_BANK_NS_PIXEL         UINT32_C(14)     /* Free bank (>12, !=82) */
#define TB376FC_VPU_IOVA_START                 UINT64_C(0x25800000)
#define TB376FC_VPU_IOVA_END                   UINT64_C(0xe0000000)
/* Exact msm_video.ko fw_load + tuna_context_bank_table qcom_scm_mem_protect_video_var args */
#define TB376FC_VPU_CP_START                   UINT32_C(0x00000000)
#define TB376FC_VPU_CP_SIZE                    UINT32_C(0x25800000)
#define TB376FC_VPU_CP_NONPIXEL_START          UINT32_C(0x01000000)
#define TB376FC_VPU_CP_NONPIXEL_SIZE           UINT32_C(0x24800000)
#define TB376FC_VPU_SMMU_CB_FSR_FAULT_MASK     UINT32_C(0xc00001fe)

/* UBWC 4.0 / Adreno 825 / Iris 3.3 parameters (iris-video-facts.json) */
#define TB376FC_VPU_UBWC_MAX_CHANNELS          UINT32_C(8)
#define TB376FC_VPU_UBWC_MAL_LENGTH            UINT32_C(32)
#define TB376FC_VPU_UBWC_HBB                   UINT32_C(16)
#define TB376FC_VPU_UBWC_BANK_SWIZZLE          UINT32_C(6)
#define TB376FC_VPU_UBWC_BANK_SPREADING        UINT32_C(1)
#define TB376FC_VPU_NV12_STRIDE_ALIGN          UINT32_C(128)
#define TB376FC_VPU_NV12_Y_SCAN_ALIGN          UINT32_C(32)
#define TB376FC_VPU_NV12_UV_SCAN_ALIGN         UINT32_C(16)
#define TB376FC_VPU_FOURCC_420V                UINT32_C(0x34323076) /* '420v' */
#define TB376FC_VPU_FOURCC_420F                UINT32_C(0x34323066) /* '420f' */
#define TB376FC_VPU_MAX_DIM                    UINT32_C(8192)
#define TB376FC_VPU_MIN_DIM                    UINT32_C(16)
#define TB376FC_VPU_MAX_SESSIONS               UINT32_C(4)

/* ========================================================================== */
/* 2. Status Codes, Boot Modes & Codec / Pixel Format Enums                   */
/* ========================================================================== */

typedef enum Tb376fcVpuStatus {
    TB376FC_VPU_OK = 0,
    TB376FC_VPU_ERR_DISABLED = -1,
    TB376FC_VPU_ERR_ARG = -2,
    TB376FC_VPU_ERR_FORBIDDEN_PA = -3,
    TB376FC_VPU_ERR_UNCLOCKED = -4,
    TB376FC_VPU_ERR_MMIO = -5,
    TB376FC_VPU_ERR_TIMEOUT = -6,
    TB376FC_VPU_ERR_ELF = -7,
    TB376FC_VPU_ERR_PAS = -8,
    TB376FC_VPU_ERR_SMMU = -9,
    TB376FC_VPU_ERR_SMMU_FAULT = -10,
    TB376FC_VPU_ERR_HFI_FULL = -11,
    TB376FC_VPU_ERR_HFI_EMPTY = -12,
    TB376FC_VPU_ERR_HFI_PROTO = -13,
    TB376FC_VPU_ERR_NO_FW = -14,
    TB376FC_VPU_ERR_STATE = -15,
    TB376FC_VPU_ERR_SESSION = -16,
    TB376FC_VPU_ERR_FORMAT = -17,
    TB376FC_VPU_ERR_BOUNDS = -18,
    TB376FC_VPU_ERR_OVERLAP = -19,
    TB376FC_VPU_ERR_NOMEM = -20,
    TB376FC_VPU_ERR_HW_ERROR = -21,
    TB376FC_VPU_ERR_BUSY = -22
} Tb376fcVpuStatus;

typedef enum Tb376fcVpuBootMode {
    TB376FC_VPU_BOOT_OFF = 0,        /* tb376fc-vpu=0: completely off */
    TB376FC_VPU_BOOT_PASSIVE_RO = 1, /* default or tb376fc-vpu=1: safe RO probe + IOService */
    TB376FC_VPU_BOOT_ACTIVE = 2      /* tb376fc-vpu=2: full power-up + PAS + HFI boot at start */
} Tb376fcVpuBootMode;

typedef enum Tb376fcVpuCodec {
    TB376FC_VPU_CODEC_NONE = 0,
    TB376FC_VPU_CODEC_H264 = 1, /* HFI_CODEC_DECODE_AVC  */
    TB376FC_VPU_CODEC_HEVC = 3, /* HFI_CODEC_DECODE_HEVC */
    TB376FC_VPU_CODEC_VP9  = 5, /* HFI_CODEC_DECODE_VP9  */
    TB376FC_VPU_CODEC_AV1  = 7  /* HFI_CODEC_DECODE_AV1  */
} Tb376fcVpuCodec;

typedef enum Tb376fcVpuColorFormat {
    TB376FC_VPU_COLOR_NV12_LINEAR = 1, /* HFI_COLOR_FMT_NV12      */
    TB376FC_VPU_COLOR_NV12_UBWC   = 2  /* HFI_COLOR_FMT_NV12_UBWC */
} Tb376fcVpuColorFormat;

typedef enum Tb376fcVpuWorkMode {
    TB376FC_VPU_WORK_MODE_1STAGE = 1,
    TB376FC_VPU_WORK_MODE_2STAGE = 2
} Tb376fcVpuWorkMode;

/* ========================================================================== */
/* 3. HFI v4 Wire Protocol Structures & Verified SM8735P Constants            */
/* ========================================================================== */

#define TB376FC_VPU_HFI_NUM_QUEUES             UINT32_C(3)
#define TB376FC_VPU_HFI_QID_CMDQ               UINT32_C(0)
#define TB376FC_VPU_HFI_QID_MSGQ               UINT32_C(1)
#define TB376FC_VPU_HFI_QID_DBGQ               UINT32_C(2)

#define TB376FC_VPU_HFI_QHDR_STATUS_ACTIVE     UINT32_C(1)
#define TB376FC_VPU_HFI_QHDR_TYPE_BASE         UINT32_C(0x01010000)
#define TB376FC_VPU_HFI_QTBL_HDR_BYTES         UINT32_C(32)
#define TB376FC_VPU_HFI_QTBL_QHDR0_COMPACT     UINT32_C(0x020)
#define TB376FC_VPU_HFI_QTBL_QHDR0_IRIS33      UINT32_C(0x120) /* msm_video.ko exact */
#define TB376FC_VPU_HFI_QHDR_BYTES             UINT32_C(56)
#define TB376FC_VPU_HFI_DEFAULT_Q_DWORDS       UINT32_C(4096)  /* 16 KiB per ring (sim/compact) */
#define TB376FC_VPU_HFI_IRIS33_Q_DWORDS        UINT32_C(0x32000) /* 800 KiB per ring (full 3MiB UC) */
#define TB376FC_VPU_HFI_MAX_PACKET_BYTES       UINT32_C(4096)

/* HFI v4 Command Packet Types (verified from msm_video.ko) */
#define TB376FC_VPU_HFI_CMD_INIT               UINT32_C(0x01000001)
#define TB376FC_VPU_HFI_CMD_POWER_COLLAPSE     UINT32_C(0x01000002)
#define TB376FC_VPU_HFI_CMD_OPEN               UINT32_C(0x01000003)
#define TB376FC_VPU_HFI_CMD_CLOSE              UINT32_C(0x01000004)
#define TB376FC_VPU_HFI_CMD_START              UINT32_C(0x01000005)
#define TB376FC_VPU_HFI_CMD_STOP               UINT32_C(0x01000006)
#define TB376FC_VPU_HFI_CMD_DRAIN              UINT32_C(0x01000007)
#define TB376FC_VPU_HFI_CMD_RESUME             UINT32_C(0x01000008)
#define TB376FC_VPU_HFI_CMD_BUFFER             UINT32_C(0x01000009)
#define TB376FC_VPU_HFI_CMD_DELIVERY_MODE      UINT32_C(0x0100000a) /* verified msm_vdec_set_delivery_mode_property 0x23980 */
#define TB376FC_VPU_HFI_CMD_RELEASE_BUFFER     UINT32_C(0x0100000a) /* legacy alias */
#define TB376FC_VPU_HFI_CMD_SUBSCRIBE_MODE     UINT32_C(0x0100000b)
#define TB376FC_VPU_HFI_CMD_PAUSE              UINT32_C(0x0100000c)
#define TB376FC_VPU_HFI_CMD_PSC_RESUME_ID      UINT32_C(0x0100000c) /* msm_vidc_process_resume 0x34228 */
#define TB376FC_VPU_HFI_CMD_SETTINGS_CHANGE    UINT32_C(0x0100000d)

/* HFI v4 Property Packet Types (verified from tuna_vdec_* & hfi_packet_sys_init) */
#define TB376FC_VPU_HFI_PROP_IMAGE_VERSION     UINT32_C(0x03000001)
#define TB376FC_VPU_HFI_PROP_INTRA_FRAME_PC    UINT32_C(0x03000002)
#define TB376FC_VPU_HFI_PROP_UBWC_MAX_CH       UINT32_C(0x03000003)
#define TB376FC_VPU_HFI_PROP_UBWC_MAL_LEN      UINT32_C(0x03000004)
#define TB376FC_VPU_HFI_PROP_UBWC_HBB          UINT32_C(0x03000005)
#define TB376FC_VPU_HFI_PROP_UBWC_SWZL1        UINT32_C(0x03000006)
#define TB376FC_VPU_HFI_PROP_UBWC_SWZL2        UINT32_C(0x03000007)
#define TB376FC_VPU_HFI_PROP_UBWC_SWZL3        UINT32_C(0x03000008)
#define TB376FC_VPU_HFI_PROP_UBWC_SPREAD       UINT32_C(0x03000009)
#define TB376FC_VPU_HFI_PROP_CODEC             UINT32_C(0x03000100)
#define TB376FC_VPU_HFI_PROP_COLOR_FORMAT      UINT32_C(0x03000101) /* verified msm_video.ko 0x22dfc */
#define TB376FC_VPU_HFI_PROP_BITSTREAM_RES     UINT32_C(0x03000103)
#define TB376FC_VPU_HFI_PROP_LINEAR_STRIDE     UINT32_C(0x03000104)
#define TB376FC_VPU_HFI_PROP_CROP_OFFSETS      UINT32_C(0x03000105)
#define TB376FC_VPU_HFI_PROP_PRIORITY          UINT32_C(0x03000106) /* CAP 0xa4: default 4 */
#define TB376FC_VPU_HFI_PROP_PROFILE           UINT32_C(0x03000107)
#define TB376FC_VPU_HFI_PROP_LEVEL             UINT32_C(0x03000108)
#define TB376FC_VPU_HFI_PROP_TIER              UINT32_C(0x03000109)
#define TB376FC_VPU_HFI_PROP_WORK_MODE         UINT32_C(0x0300010a) /* HFI_PROP_STAGE (cap 0x2b: 2) */
#define TB376FC_VPU_HFI_PROP_WORK_ROUTE        UINT32_C(0x0300010b) /* HFI_PROP_PIPE  (cap 0x98: 2) */
#define TB376FC_VPU_HFI_PROP_CONCEAL_COLOR_8B  UINT32_C(0x0300010d) /* CAP 0x8f: 0x08020010 */
#define TB376FC_VPU_HFI_PROP_BIT_DEPTH         UINT32_C(0x0300010f) /* CAP 0x9c: msm_vdec_set_bit_depth@0x25a40 */
#define TB376FC_VPU_HFI_BIT_DEPTH_8B           UINT32_C(0x00080008) /* 8-bit luma | 8-bit chroma */
#define TB376FC_VPU_HFI_BIT_DEPTH_10B          UINT32_C(0x000a000a) /* 10-bit luma | 10-bit chroma */
#define TB376FC_VPU_HFI_PROP_FW_MIN_COUNT      UINT32_C(0x03000120) /* HFI_PROP_CODED_FRAMES (cap 0x9b) */
#define TB376FC_VPU_HFI_PROP_BUF_HOST_MAX_CNT  UINT32_C(0x03000123) /* CAP 0x31/0x32: 64 */
#define TB376FC_VPU_HFI_PROP_BUF_COUNT_ACTUAL  UINT32_C(0x03000124)
#define TB376FC_VPU_HFI_PROP_BUF_HOST_MAX      UINT32_C(0x03000125)
#define TB376FC_VPU_HFI_PROP_PSC_127           UINT32_C(0x03000127) /* MAX_NUM_REORDER_FRAMES (cap 0x9a) */
#define TB376FC_VPU_HFI_PROP_PSC_128           UINT32_C(0x03000128) /* POC (cap 0x99) */
#define TB376FC_VPU_HFI_PROP_PSC_155           UINT32_C(0x03000155) /* COLORSPACE (packed32 0x35020202) */
#define TB376FC_VPU_HFI_PROP_DECODE_ORDER      UINT32_C(0x0300015b) /* HFI_PROP_DECODE_ORDER_OUTPUT (vpu30_2v.mbn 0x14a438) */
#define TB376FC_VPU_HFI_PROP_DEC_DEFAULT_HDR   UINT32_C(0x03000168) /* CAP 0xa0: default 0 */
#define TB376FC_VPU_HFI_PROP_RAP_FRAME         UINT32_C(0x03000169) /* CAP 0xa1: default 1 */
#define TB376FC_VPU_HFI_PROP_SEQ_CHG_AT_SYNC   UINT32_C(0x03000177) /* CAP 0xa2: default 1 */
#define TB376FC_VPU_HFI_PROP_COMV_BUF_COUNT    UINT32_C(0x03000193) /* verified msm_vdec_set_num_comv 0x216a8 */

/* Qualcomm Iris 3.3 HFI v4 Codec Profile / Level / Tier Enums (verified instance_cap_data_tuna_v0) */
#define TB376FC_VPU_HFI_H264_PROFILE_HIGH      UINT32_C(4)
#define TB376FC_VPU_HFI_H264_LEVEL_6           UINT32_C(0x11)
#define TB376FC_VPU_HFI_HEVC_PROFILE_MAIN      UINT32_C(0)  /* cap 0x3a codec=0x0a: 0=Main, 1=MainStill, 2=Main10 */
#define TB376FC_VPU_HFI_HEVC_PROFILE_MAIN_STILL UINT32_C(1)
#define TB376FC_VPU_HFI_HEVC_PROFILE_MAIN10    UINT32_C(2)
#define TB376FC_VPU_HFI_HEVC_LEVEL_6           UINT32_C(10) /* cap 0x8a codec=0x0a: max=0xa (Level 6.0) */
#define TB376FC_VPU_HFI_HEVC_TIER_HIGH         UINT32_C(1)
#define TB376FC_VPU_HFI_VP9_PROFILE_P0         UINT32_C(0)  /* cap 0x3a codec=0x04: 0=P0, 2=P2 */
#define TB376FC_VPU_HFI_VP9_LEVEL_6            UINT32_C(9)  /* cap 0x8a codec=0x04: max=0x9 */
#define TB376FC_VPU_HFI_AV1_PROFILE_MAIN       UINT32_C(0)  /* cap 0x3a codec=0x10: 0=Main */
#define TB376FC_VPU_HFI_AV1_LEVEL_6_0          UINT32_C(13) /* cap 0x8a codec=0x10: max=0xd */
#define TB376FC_VPU_HFI_AV1_TIER_HIGH          UINT32_C(1)

/* SessionConfig.reserved bitflags (zero-defaulted for backward compatibility) */
#define TB376FC_VPU_SESS_FLAG_HEVC_MAIN10      (UINT32_C(1) << 0)

/* HFI v4 Response / Event / Error Packet Types */
#define TB376FC_VPU_HFI_SYS_ERROR_WD_TIMEOUT   UINT32_C(0x04000001)
#define TB376FC_VPU_HFI_ERR_SESSION_INVALID    UINT32_C(0x05000001)
#define TB376FC_VPU_HFI_ERR_SESSION_UNSUPP     UINT32_C(0x05000002)
#define TB376FC_VPU_HFI_MSG_EVENT_NOTIFY       UINT32_C(0x06000006) /* HFI_INFO_PSC_LAST */
#define TB376FC_VPU_HFI_INFO_DRAIN_LAST        UINT32_C(0x06000005)
#define TB376FC_VPU_HFI_INFO_LAST_BUFFER       UINT32_C(0x06000007)
#define TB376FC_VPU_HFI_MSG_BUFFER_DONE        TB376FC_VPU_HFI_CMD_BUFFER

/* HFI v4 Flags, Ports, Payload Types & Buffer Types (verified msm_video.ko) */
#define TB376FC_VPU_HFI_FLAG_NONE              UINT32_C(0x00000000)
#define TB376FC_VPU_HFI_FLAG_RESPONSE_REQ      UINT32_C(0x00000001)
#define TB376FC_VPU_HFI_FLAG_REQUIRED          UINT32_C(0x00000002)
#define TB376FC_VPU_HFI_FLAG_SESSION_CMD_ACK   UINT32_C(0x00000004)
#define TB376FC_VPU_HFI_FLAG_HOST_SESS_CMD     UINT32_C(0x00000003) /* OPEN/START/SUBSCRIBE_MODE */
#define TB376FC_VPU_HFI_FLAG_HOST_CMD_STD      UINT32_C(0x00000007) /* SYS_INIT */
#define TB376FC_VPU_HFI_FLAG_FW_SUCCESS        UINT32_C(0x00000001) /* bit 0 */
#define TB376FC_VPU_HFI_FLAG_FW_INFO           UINT32_C(0x00000002) /* bit 1: HFI_FW_FLAGS_INFORMATION */
#define TB376FC_VPU_HFI_FLAG_FW_SESS_ERR       UINT32_C(0x00000004) /* bit 2: HFI_FW_FLAGS_SESSION_ERROR */
#define TB376FC_VPU_HFI_FLAG_FW_SYS_ERR        UINT32_C(0x00000008) /* bit 3: HFI_FW_FLAGS_SYSTEM_ERROR */
#define TB376FC_VPU_HFI_FLAG_FW_FAIL           UINT32_C(0x0000000c) /* bit 2 | bit 3 */
#define TB376FC_VPU_HFI_FLAG_FW_PSC            UINT32_C(0x00000002) /* PSC carried with INFO flag + MSG_EVENT_NOTIFY */

#define TB376FC_VPU_HFI_PORT_NONE              UINT32_C(0)
#define TB376FC_VPU_HFI_PORT_BITSTREAM         UINT32_C(1)
#define TB376FC_VPU_HFI_PORT_RAW               UINT32_C(2)

#define TB376FC_VPU_HFI_PAYLOAD_NONE           UINT32_C(0)
#define TB376FC_VPU_HFI_PAYLOAD_U32            UINT32_C(1)
#define TB376FC_VPU_HFI_PAYLOAD_S32            UINT32_C(2)
#define TB376FC_VPU_HFI_PAYLOAD_U64            UINT32_C(3)
#define TB376FC_VPU_HFI_PAYLOAD_STRUCTURE      UINT32_C(5)
#define TB376FC_VPU_HFI_PAYLOAD_U32_ENUM       UINT32_C(9)
#define TB376FC_VPU_HFI_PAYLOAD_32_PACKED      UINT32_C(10)
#define TB376FC_VPU_HFI_PAYLOAD_U32_ARRAY      UINT32_C(11)
#define TB376FC_VPU_HFI_PAYLOAD_64_PACKED      UINT32_C(13) /* verified msm_vdec_set_crop_offsets 0x25994 */

/* Exact Tuna Iris 3.3 HFI buffer type enum (verified msm_video.ko get_hfi_buffer 0x20108..0x2017c) */
#define TB376FC_VPU_HFI_BUF_BITSTREAM          UINT32_C(1)
#define TB376FC_VPU_HFI_BUF_RAW                UINT32_C(2)
#define TB376FC_VPU_HFI_BUF_METADATA           UINT32_C(3)
#define TB376FC_VPU_HFI_BUF_PARTIAL_DATA       UINT32_C(5)
#define TB376FC_VPU_HFI_BUF_DPB                UINT32_C(6)
#define TB376FC_VPU_HFI_BUF_BIN                UINT32_C(7)
#define TB376FC_VPU_HFI_BUF_LINE               UINT32_C(8)
#define TB376FC_VPU_HFI_BUF_ARP                UINT32_C(9)
#define TB376FC_VPU_HFI_BUF_COMV               UINT32_C(10)
#define TB376FC_VPU_HFI_BUF_NON_COMV           UINT32_C(11)
#define TB376FC_VPU_HFI_BUF_PERSIST            UINT32_C(12)
#define TB376FC_VPU_HFI_BUF_VPSS               UINT32_C(13)
#define TB376FC_VPU_SCRATCH_MIN_BYTES          UINT32_C(10485760) /* 10 MiB legacy floor (<= 720p H.264/HEVC) */
#define TB376FC_VPU_SCRATCH_MAX_BYTES          UINT32_C(100663296) /* 96 MiB dynamic cap (covers 4K H.264/HEVC) */
#define TB376FC_VPU_SCRATCH_WITH_DPB_BYTES     UINT32_C(12582912) /* +2 MiB (4x 512 KiB DPB for linear NV12) */

#define TB376FC_VPU_HFI_BUF_FLAG_EOS           UINT32_C(0x00000001) /* Public API flag -> wire 0x10 */
#define TB376FC_VPU_HFI_BUF_FLAG_CODECCONFIG   UINT32_C(0x00000004)
#define TB376FC_VPU_HFI_BUF_FLAG_DATACORRUPT   UINT32_C(0x00000008)
#define TB376FC_VPU_HFI_BUF_FLAG_WIRE_EOS      UINT32_C(0x00000010) /* msm_video.ko get_hfi_buffer 0x2021c */
#define TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME      UINT32_C(0x00000100)
#define TB376FC_VPU_HFI_BUF_FLAG_CB_NON_SECURE UINT32_C(0x00000200) /* SID 0x1940 (.rodata+0x1d2c4[0]) */
#define TB376FC_VPU_HFI_BUF_FLAG_CB_NON_SEC_PXL UINT32_C(0x00002000) /* SID 0x1947 (.rodata+0x1d2c4[1]) */
#define TB376FC_VPU_HFI_BUF_FLAG_PSC_LAST      UINT32_C(0x10000000) /* HFI_BUF_FW_FLAG_PSC_LAST (vpu30_2v.mbn 0x04d819) */
#define TB376FC_VPU_HFI_BUF_FLAG_FW_LAST       UINT32_C(0x20000000) /* HFI_BUF_FW_FLAG_LAST (vpu30_2v.mbn 0x04d803) */

/* 32-byte HFI Queue Table Header */
typedef struct Tb376fcVpuHfiQtblHeader {
    uint32_t version;
    uint32_t size;
    uint32_t qhdr0_offset;
    uint32_t qhdr_size;
    uint32_t num_q;
    uint32_t num_active_q;
    uint32_t reserved[2];
} Tb376fcVpuHfiQtblHeader;

/* 56-byte Per-Queue Ring Header (CMDQ=0, MSGQ=1, DBGQ=2) */
typedef struct Tb376fcVpuHfiQueueHeader {
    uint32_t status;
    uint32_t start_addr;    /* 32-bit IOVA in SID 0x1940 */
    uint32_t type;          /* 0x01010000 | q_id */
    uint32_t q_size;        /* ring capacity in 32-bit dwords */
    uint32_t pkt_size;      /* 0 = variable packet size */
    uint32_t pkt_drop_cnt;
    uint32_t rx_wm;
    uint32_t tx_wm;
    uint32_t rx_req;
    uint32_t tx_req;
    uint32_t rx_irq_status;
    uint32_t tx_irq_status;
    uint32_t read_idx;      /* dword index [0..q_size) */
    uint32_t write_idx;     /* dword index [0..q_size) */
} Tb376fcVpuHfiQueueHeader;

/* 32-byte HFI v4 Packet Bundle Header */
typedef struct Tb376fcVpuHfiHeader {
    uint32_t size;
    uint32_t session_id;
    uint32_t header_id;
    uint32_t reserved[4];
    uint32_t num_packets;
} Tb376fcVpuHfiHeader;

/* 32-byte HFI v4 Sub-Packet Header */
typedef struct Tb376fcVpuHfiPacket {
    uint32_t size;
    uint32_t type;
    uint32_t flags;
    uint32_t payload_info;
    uint32_t port;
    uint32_t packet_id;
    uint32_t reserved[2];
} Tb376fcVpuHfiPacket;

/* 64-byte HFI v4 Buffer Descriptor Payload */
typedef struct Tb376fcVpuHfiBuffer {
    uint32_t type;
    uint32_t index;
    uint64_t base_address;
    uint32_t addr_offset;
    uint32_t buffer_size;
    uint32_t data_offset;
    uint32_t data_size;
    uint64_t timestamp;
    uint32_t flags;
    uint32_t attr;
    uint32_t reserved[4];
} Tb376fcVpuHfiBuffer;

/* Parsed HFI v4 message summary */
typedef struct Tb376fcVpuHfiParsedMsg {
    uint32_t session_id;
    uint32_t header_id;
    uint32_t num_packets;
    uint32_t primary_type;
    uint32_t primary_flags;
    uint32_t primary_port;
    uint32_t primary_packet_id;
    bool has_psc_event;
    bool has_psc_crop;
    bool has_buffer_done;
    bool has_bs_done;
    bool has_error;
    bool has_drain_done;
    uint32_t error_code;
    uint32_t psc_width;
    uint32_t psc_height;
    uint32_t psc_crop_left;
    uint32_t psc_crop_top;
    uint32_t psc_crop_right;
    uint32_t psc_crop_bottom;
    uint32_t psc_min_out_bufs;
    uint32_t psc_color_format;
    Tb376fcVpuHfiBuffer done_buf;
} Tb376fcVpuHfiParsedMsg;

/* ========================================================================== */
/* 4. Hardware Ops, PAS ELF, SMMU 4K, 420v/UBWC & Controller Types            */
/* ========================================================================== */

typedef struct Tb376fcVpuMmioOps {
    void *ctx;
    int (*read32)(void *ctx, uint64_t pa, uint32_t *out_val);
    int (*write32)(void *ctx, uint64_t pa, uint32_t val);
    void (*dsb)(void *ctx);
    void (*udelay)(void *ctx, uint32_t usec);
    void (*cache_clean)(void *ctx, void *va, uint64_t pa, size_t bytes);
    void (*cache_invalidate)(void *ctx, void *va, uint64_t pa, size_t bytes);
    bool allow_writes;
    int (*smmu_hw_map)(void *ctx, uint32_t bank, uint64_t iova, uint64_t pa, uint64_t bytes, uint32_t perm);
    int (*smmu_hw_unmap)(void *ctx, uint32_t bank, uint64_t iova, uint64_t bytes);
} Tb376fcVpuMmioOps;

typedef struct Tb376fcVpuSmcOps {
    void *ctx;
    int (*pas_is_supported)(void *ctx, uint32_t pas_id, bool *out_supported);
    int (*pas_init_image)(void *ctx, uint32_t pas_id, uint64_t meta_pa, size_t meta_bytes);
    int (*pas_mem_setup)(void *ctx, uint32_t pas_id, uint64_t addr_pa, uint64_t size);
    int (*pas_auth_and_reset)(void *ctx, uint32_t pas_id);
    int (*pas_shutdown)(void *ctx, uint32_t pas_id);
    int (*mem_protect_video_var)(void *ctx, uint32_t cp_start, uint32_t cp_size,
                                 uint32_t cp_nonpixel_start, uint32_t cp_nonpixel_size);
    bool allow_mutating;
} Tb376fcVpuSmcOps;

typedef struct Tb376fcVpuGateState {
    uint32_t mvs0c_gdscr;
    uint32_t mvs0_gdscr;
    uint32_t mvs0c_cbcr;
    uint32_t mvs0_cbcr;
    bool mvs0c_gdsc_on;
    bool mvs0_gdsc_on;
    bool mvs0c_clk_on;
    bool mvs0_clk_on;
    bool all_clocked;
} Tb376fcVpuGateState;

typedef struct Tb376fcVpuProbeReport {
    int32_t status;
    uint32_t boot_mode;
    Tb376fcVpuGateState gate;
    bool vcodec_sampled;
    uint32_t hw_version;
    uint32_t hw_major;
    uint32_t hw_minor;
    uint32_t hw_step;
    uint32_t intr_status;
    uint32_t clock_config;
    uint32_t ctrl_status;
    bool smmu_clean;
    uint32_t smmu_sgfsr;
    uint32_t videocc_reads;
    uint32_t vcodec_reads;
    uint32_t mmio_writes;
} Tb376fcVpuProbeReport;

/* PAS ELF32/ELF64 parsed descriptor (supports vpu30_2v.mbn 22-phdr layout) */
#define TB376FC_VPU_PAS_MAX_PHDRS              UINT32_C(64)

typedef struct Tb376fcVpuPasSegment {
    uint32_t index;
    uint32_t p_type;
    uint32_t p_flags;
    uint64_t p_offset;
    uint64_t p_vaddr;
    uint64_t p_paddr;
    uint64_t p_filesz;
    uint64_t p_memsz;
    uint64_t p_align;
    bool loadable;
    bool is_hash;
    bool is_relocatable;
} Tb376fcVpuPasSegment;

typedef struct Tb376fcVpuPasElfInfo {
    uint8_t elf_class;     /* 1 = ELF32, 2 = ELF64 */
    uint16_t e_type;
    uint16_t e_machine;
    uint64_t e_entry;
    uint32_t phdr_count;
    uint32_t loadable_count;
    int32_t hash_seg_index;
    uint64_t ehdr_bytes;
    uint64_t hash_offset;
    uint64_t hash_bytes;
    uint64_t metadata_bytes;
    uint64_t min_paddr;
    uint64_t max_paddr;
    uint64_t mem_span_aligned;
    bool relocatable;
    Tb376fcVpuPasSegment segments[TB376FC_VPU_PAS_MAX_PHDRS];
} Tb376fcVpuPasElfInfo;

/* Lightweight Stage-1 4K SMMU domain (for SID 0x1940 & SID 0x1947) */
#define TB376FC_VPU_SMMU_MAX_MAPPINGS          UINT32_C(64)

typedef struct Tb376fcVpuSmmuMapping {
    bool active;
    uint64_t iova;
    uint64_t pa;
    uint64_t bytes;
    uint32_t perm; /* 1=RW, 3=RO */
} Tb376fcVpuSmmuMapping;

typedef struct Tb376fcVpuSmmuContext {
    uint32_t sid;
    uint32_t bank;
    uint64_t iova_start;
    uint64_t iova_end;
    uint64_t alloc_cursor;
    uint32_t active_mappings;
    uint32_t fault_count;
    bool hw_programmed;
    bool use_ipc2_backend;
    void *ipc2_domain; /* Optional Tb376fcIpc2SmmuDomain* */
    Tb376fcVpuSmmuMapping maps[TB376FC_VPU_SMMU_MAX_MAPPINGS];
} Tb376fcVpuSmmuContext;

/* HFI v4 Ring Set mapped in SID 0x1940 */
typedef struct Tb376fcVpuHfiRings {
    uint8_t *base_va;
    uint64_t base_pa;
    uint32_t base_iova;
    size_t total_bytes;
    uint32_t qhdr0_offset;
    uint32_t q_dwords;
    uint32_t q_offsets[TB376FC_VPU_HFI_NUM_QUEUES];
    uint32_t sfr_iova;
    uint32_t next_header_id;
    uint32_t next_packet_id;
    bool initialized;
} Tb376fcVpuHfiRings;

/* '420v' / '420f' NV12 Linear & UBWC Layout Descriptor */
typedef struct Tb376fcVpu420vLayout {
    uint32_t width;
    uint32_t height;
    uint32_t color_format; /* TB376FC_VPU_COLOR_NV12_LINEAR or _UBWC */
    uint32_t y_stride;
    uint32_t y_scanlines;
    uint32_t uv_stride;
    uint32_t uv_scanlines;
    uint64_t y_meta_bytes;
    uint64_t y_data_bytes;
    uint64_t y_plane_bytes;
    uint64_t uv_meta_bytes;
    uint64_t uv_data_bytes;
    uint64_t uv_plane_bytes;
    uint64_t y_offset;
    uint64_t uv_offset;
    uint64_t total_bytes;
    uint32_t min_texel_align;
} Tb376fcVpu420vLayout;

typedef struct Tb376fcVpu420vPlaneDesc {
    uint32_t pixel_format; /* TB376FC_VPU_FOURCC_420V or _420F */
    uint32_t color_format; /* TB376FC_VPU_COLOR_NV12_LINEAR or _UBWC */
    uint32_t width;
    uint32_t height;
    uint64_t y_offset;
    uint32_t y_stride;
    uint64_t uv_offset;
    uint32_t uv_stride;
    uint64_t alloc_bytes;
    uint32_t min_texel_align;
    bool strict_venus_stride;
} Tb376fcVpu420vPlaneDesc;

/* Dynamic Iris 3.3 Internal Scratch Sub-Buffer Layout (4 KiB-aligned offsets) */
typedef struct Tb376fcVpuScratchLayout {
    uint32_t bin_offset;
    uint32_t bin_bytes;
    uint32_t comv_offset;
    uint32_t comv_bytes;
    uint32_t non_comv_offset;
    uint32_t non_comv_bytes;
    uint32_t line_offset;
    uint32_t line_bytes;
    uint32_t persist_offset;
    uint32_t persist_bytes;
    uint32_t comv_count;
    uint32_t total_bytes;
} Tb376fcVpuScratchLayout;

/* Active Decode Session State */
typedef struct Tb376fcVpuSession {
    bool active;
    uint32_t session_id;
    uint32_t owner_client_id;
    uint32_t codec;
    uint32_t width;
    uint32_t height;
    uint32_t display_width;
    uint32_t display_height;
    uint32_t crop_left;
    uint32_t crop_top;
    uint32_t color_format;
    uint32_t work_mode;
    uint32_t min_out_bufs;
    uint32_t frames_decoded;
    uint32_t psc_events;
    uint32_t buf_index_seq;
    uint32_t dpb_next_base_index;
    uint32_t dpb_slot_count;
    uint32_t dpb_slot_bytes;
    uint32_t scratch_bytes;
    uint32_t comv_count;
    uint32_t buffered_returns;
    uint32_t profile_flags;
    uint64_t scratch_iova;
    uint64_t dpb0_iova;
    uint64_t raw_iova;
    uint64_t raw_pa;
    uint32_t raw_bytes;
    uint64_t stuck_nal_iova;
    uint32_t stuck_nal_bytes;
    bool raw_inflight;
    bool drain_active;
    bool drain_eos_seen;
    bool started;
    bool quiesce_dirty;
    bool orphaned;
    Tb376fcVpu420vLayout layout;
} Tb376fcVpuSession;

typedef struct Tb376fcVpuScratchOps {
    void *ctx;
    int (*acquire_scratch)(void *ctx, uint32_t session_id, uint32_t scratch_bytes, uint64_t *out_iova);
    void (*release_scratch)(void *ctx, uint32_t session_id);
} Tb376fcVpuScratchOps;

#define TB376FC_VPU_HFI_SCRATCH_PKT_BYTES      UINT32_C(2048)
#define TB376FC_VPU_PENDING_PER_SESS           UINT32_C(8)
#define TB376FC_VPU_PENDING_MAX_BYTES          UINT32_C(512)

typedef struct Tb376fcVpuParkedPacket {
    uint32_t bytes;
    uint8_t data[TB376FC_VPU_PENDING_MAX_BYTES];
} Tb376fcVpuParkedPacket;

typedef struct Tb376fcVpuSessPendingQueue {
    uint32_t session_id;
    uint32_t head;
    uint32_t count;
    Tb376fcVpuParkedPacket slots[TB376FC_VPU_PENDING_PER_SESS];
} Tb376fcVpuSessPendingQueue;

/* Master Iris 3.3 Controller Context */
typedef struct Tb376fcVpuController {
    Tb376fcVpuBootMode boot_mode;
    Tb376fcVpuMmioOps mmio;
    Tb376fcVpuSmcOps smc;
    Tb376fcVpuHfiRings rings;
    Tb376fcVpuSmmuContext smmu_cmdq;  /* SID 0x1940 */
    Tb376fcVpuSmmuContext smmu_pixel; /* SID 0x1947 */
    Tb376fcVpuSession sessions[TB376FC_VPU_MAX_SESSIONS];
    uint32_t next_session_id;
    bool powered_on;
    bool fw_booted;
    bool sys_inited;
    uint32_t hw_version;
    uint32_t frames_decoded_total;
    uint32_t irq_count;
    uint32_t smmu_faults;
    int32_t last_status;
    uint32_t last_rsp_type;
    uint32_t last_rsp_flags;
    uint32_t last_rsp_port;
    uint32_t last_rsp_err;
    uint32_t last_rsp_pkts;
    uint32_t last_fail_step;
    uint32_t last_raw_bytes;
    uint32_t last_raw_offset;
    uint32_t last_raw_flags;
    uint32_t last_decode_msgs;
    uint32_t last_decode_saw_eos;
    uint64_t last_nal_iova;
    uint64_t last_out_iova;
    uint64_t last_scr_iova;
    uint64_t last_dpb0_iova;
    uint64_t scratch_pa;
    uint64_t scratch_iova;
    uint64_t dpb_iova;
    uint32_t scratch_bytes;
    uint32_t scratch_mapped_bytes;
    bool dma_quiesce_required;
    uint64_t stuck_out_iova;
    uint32_t stuck_out_bytes;
    uint64_t stuck_nal_iova;
    uint32_t stuck_nal_bytes;
    Tb376fcVpuProbeReport last_probe;
    uint8_t hfi_tx_pkt[TB376FC_VPU_HFI_SCRATCH_PKT_BYTES];
    uint8_t hfi_rx_pkt[TB376FC_VPU_HFI_SCRATCH_PKT_BYTES];
    Tb376fcVpuSessPendingQueue sess_pending[TB376FC_VPU_MAX_SESSIONS];
} Tb376fcVpuController;

typedef struct Tb376fcVpuFwUploadState {
    uint32_t expected_total;
    uint32_t next_offset;
} Tb376fcVpuFwUploadState;

/* ========================================================================== */
/* 5. IOUserClient Selectors & Shared Kernel/Userspace ABI Structs            */
/* ========================================================================== */

#define TB376FC_VPU_SERVICE_NAME               "Tb376fcIrisVpuService"
#define TB376FC_VPU_USERCLIENT_NAME            "Tb376fcIrisVpuUserClient"

/* Comma-separated NativeSandboxGrantProcess allowlist (16-char proc_selfname parity) */
#define TB376FC_VPU_SANDBOX_GRANT_PROCESSES \
    "videocodecd,mediaserverd,mediaplaybackd,cameracaptured,avconferenced," \
    "VTDecoderXPCServ,VTEncoderXPCServ,deferredmediad,airplayd,codecctl," \
    "MobileSafari,com.apple.WebKit,SafariViewServic,Photos,MobileSlideShow," \
    "PhotosUIService,PhotosViewServic,Camera,TV,AppleTV,QuickLookSatelli," \
    "Preview,FaceTime,PhotoBooth,Photo Booth,mediaanalysisd"

/* Verify-only grant extension enabled ONLY when tb376fc-e2e-probe != 0 (forbidden in prod) */
#define TB376FC_VPU_SANDBOX_GRANT_PROCESSES_VERIFY \
    TB376FC_VPU_SANDBOX_GRANT_PROCESSES ",vpu_vt_probe,tb376fc-e2e-probe,mtmergeprops"

/* IOUserClient clientMemoryForType() memory types & bitstream input limits */
#define TB376FC_VPU_UC_MEM_TYPE_OUTPUT         UINT32_C(1)
#define TB376FC_VPU_NAL_DMA_MIN_BYTES          UINT32_C(524288)  /* 512 KiB initial staging */
#define TB376FC_VPU_MAX_NAL_BYTES              UINT32_C(2097152) /* 2 MiB max single AU */
#define TB376FC_VPU_STREAM_RAW_SETTLE_POLLS    UINT32_C(1000)    /* 50 ms post-BS settle (50 us/poll) */
#define TB376FC_VPU_FIRST_FRAME_SETTLE_POLLS   UINT32_C(2000)    /* 100 ms first-frame/PSC post-BS settle */

typedef enum Tb376fcVpuUcSelector {
    TB376FC_VPU_UC_GET_CAPS_AND_STATUS = 0,
    TB376FC_VPU_UC_BOOT_FIRMWARE = 1,
    TB376FC_VPU_UC_CREATE_SESSION = 2,
    TB376FC_VPU_UC_DECODE_FRAME = 3,
    TB376FC_VPU_UC_DRAIN_AND_DESTROY_SESSION = 4,
    TB376FC_VPU_UC_SHUTDOWN_VPU = 5,
    TB376FC_VPU_UC_LOAD_FW = 6,
    TB376FC_VPU_UC_GET_OUTPUT_INFO = 7,
    TB376FC_VPU_UC_SELECTOR_COUNT = 8
} Tb376fcVpuUcSelector;

#define TB376FC_VPU_CAPS_CODEC_H264            (UINT32_C(1) << 0)
#define TB376FC_VPU_CAPS_CODEC_HEVC            (UINT32_C(1) << 1)
#define TB376FC_VPU_CAPS_CODEC_VP9             (UINT32_C(1) << 2)
#define TB376FC_VPU_CAPS_CODEC_AV1             (UINT32_C(1) << 3)
#define TB376FC_VPU_CAPS_FMT_NV12_LINEAR       (UINT32_C(1) << 8)
#define TB376FC_VPU_CAPS_FMT_NV12_UBWC         (UINT32_C(1) << 9)
#define TB376FC_VPU_CAPS_UFS_FW_AVAILABLE      (UINT32_C(1) << 16)
#define TB376FC_VPU_CAPS_STAGED_FW_READY       (UINT32_C(1) << 17)
#define TB376FC_VPU_CAPS_MAPPED_OUTPUT         (UINT32_C(1) << 18)
#define TB376FC_VPU_CAPS_OOB_INPUT             (UINT32_C(1) << 19)
#define TB376FC_VPU_CAPS_MULTI_SESSION         (UINT32_C(1) << 20)

typedef struct Tb376fcVpuCapsStatus {
    uint32_t abi_version;
    int32_t driver_status;
    uint32_t boot_mode;
    uint32_t hw_version;
    uint32_t pas_id;
    uint32_t gic_spi;
    uint32_t sid_ns_cmdq;
    uint32_t sid_ns_pixel;
    uint32_t caps_mask;
    uint32_t max_width;
    uint32_t max_height;
    uint32_t active_sessions;
    uint32_t fw_booted;
    uint32_t vcodec_clocked;
    uint32_t frames_decoded;
    uint32_t smmu_faults;
    uint32_t staged_fw_bytes;
    uint32_t ubwc_hbb;
    uint32_t ubwc_mal;
    uint32_t ubwc_swizzle;
} Tb376fcVpuCapsStatus;

typedef struct Tb376fcVpuSessionConfig {
    uint32_t codec;        /* Tb376fcVpuCodec */
    uint32_t width;
    uint32_t height;
    uint32_t color_format; /* Tb376fcVpuColorFormat */
    uint32_t work_mode;    /* Tb376fcVpuWorkMode (0 = auto) */
    uint32_t reserved;
} Tb376fcVpuSessionConfig;

typedef struct Tb376fcVpuSessionInfo {
    uint32_t session_id;
    uint32_t codec;
    uint32_t width;
    uint32_t height;
    uint32_t color_format;
    uint32_t y_stride;
    uint32_t y_scanlines;
    uint32_t uv_stride;
    uint32_t uv_scanlines;
    uint32_t min_out_bufs;
    uint64_t y_offset;
    uint64_t uv_offset;
    uint64_t total_bytes;
} Tb376fcVpuSessionInfo;

typedef struct Tb376fcVpuDecodeResult {
    int32_t status;
    uint32_t session_id;
    uint32_t width;
    uint32_t height;
    uint32_t y_stride;
    uint32_t uv_stride;
    uint64_t uv_offset;
    uint64_t bytes_written;
    uint64_t pts_ns;
    uint32_t flags;
    uint32_t psc_changed;
} Tb376fcVpuDecodeResult;

typedef struct Tb376fcVpuOutputInfo {
    uint32_t session_id;
    uint32_t map_generation;
    uint32_t map_bytes;
    uint32_t width;
    uint32_t height;
    uint32_t color_format;
    uint32_t y_stride;
    uint32_t uv_stride;
    uint64_t y_offset;
    uint64_t uv_offset;
    uint64_t bytes_written;
    uint64_t pts_ns;
    uint32_t flags;
    uint32_t psc_changed;
} Tb376fcVpuOutputInfo;

#define TB376FC_VPU_ABI_VERSION                UINT32_C(0x00010001)

/* ========================================================================== */
/* 6. Public Telemetry Globals & Freestanding C11 / Kernel API                */
/* ========================================================================== */

extern volatile int tb376fc_iris_vpu_status;
extern volatile uint32_t tb376fc_iris_vpu_hw_version;
extern volatile uint32_t tb376fc_iris_vpu_fw_booted;
extern volatile uint32_t tb376fc_iris_vpu_frames_decoded;
extern volatile uint32_t tb376fc_iris_vpu_smmu_faults;

/* Silicon safety & boot-arg parsing */
bool tb376fc_iris_vpu_is_forbidden_pa(uint64_t pa, uint64_t byte_len);
Tb376fcVpuBootMode tb376fc_iris_vpu_resolve_boot_mode(const char *boot_args);

/* Strict VIDEO_CC GDSC+CBCR unclocked barrier & power sequencing */
int tb376fc_iris_vpu_check_clock_gate(
    const Tb376fcVpuMmioOps *ops,
    Tb376fcVpuGateState *out_gate,
    uint32_t *out_reads);
int tb376fc_iris_vpu_vcodec_read32(
    const Tb376fcVpuMmioOps *ops,
    uint32_t reg_off,
    uint32_t *out_val);
int tb376fc_iris_vpu_vcodec_write32(
    const Tb376fcVpuMmioOps *ops,
    uint32_t reg_off,
    uint32_t val);
int tb376fc_iris_vpu_probe_ro(
    Tb376fcVpuBootMode mode,
    const Tb376fcVpuMmioOps *ops,
    Tb376fcVpuProbeReport *out_report);
int tb376fc_iris_vpu_power_up_videocc(const Tb376fcVpuMmioOps *ops);
int tb376fc_iris_vpu_power_down_videocc(const Tb376fcVpuMmioOps *ops);

/* PAS ELF32/ELF64 parser & TZ PAS_ID=9 loader */
int tb376fc_iris_vpu_pas_parse_elf(
    const void *fw_buf,
    size_t fw_len,
    Tb376fcVpuPasElfInfo *out_info);
int tb376fc_iris_vpu_pas_extract_metadata(
    const Tb376fcVpuPasElfInfo *info,
    const void *fw_buf,
    size_t fw_len,
    void *meta_out,
    size_t meta_cap,
    size_t *out_meta_len);
int tb376fc_iris_vpu_pas_load_and_auth(
    const void *fw_buf,
    size_t fw_len,
    void *meta_scratch_va,
    uint64_t meta_scratch_pa,
    size_t meta_scratch_cap,
    void *carveout_va,
    uint64_t carveout_pa,
    uint64_t carveout_size,
    const Tb376fcVpuMmioOps *mmio,
    const Tb376fcVpuSmcOps *smc);

/* SMMU SID 0x1940 & SID 0x1947 helpers */
int tb376fc_iris_vpu_smmu_init(
    Tb376fcVpuSmmuContext *ctx,
    uint32_t sid,
    uint32_t bank,
    uint64_t iova_start,
    uint64_t iova_end);
int tb376fc_iris_vpu_smmu_map(
    Tb376fcVpuSmmuContext *ctx,
    uint64_t pa,
    uint64_t bytes,
    uint32_t perm,
    uint64_t *out_iova);
int tb376fc_iris_vpu_smmu_unmap(
    Tb376fcVpuSmmuContext *ctx,
    uint64_t iova,
    uint64_t bytes);
int tb376fc_iris_vpu_smmu_check_faults_ro(
    const Tb376fcVpuMmioOps *ops,
    uint32_t bank,
    uint32_t *out_sgfsr,
    uint32_t *out_cb_fsr);

/* HFI v4 3-queue lock-free ring transport */
int tb376fc_iris_vpu_hfi_rings_init(
    Tb376fcVpuHfiRings *rings,
    void *mem_va,
    uint64_t mem_pa,
    uint32_t mem_iova,
    size_t mem_bytes,
    uint32_t qhdr0_offset,
    uint32_t q_dwords,
    uint32_t sfr_iova);
int tb376fc_iris_vpu_hfi_queue_push(
    Tb376fcVpuHfiRings *rings,
    uint32_t qid,
    const void *pkt,
    uint32_t pkt_bytes,
    const Tb376fcVpuMmioOps *mmio);
int tb376fc_iris_vpu_hfi_queue_pop(
    Tb376fcVpuHfiRings *rings,
    uint32_t qid,
    void *out_pkt,
    uint32_t out_cap,
    uint32_t *out_bytes,
    const Tb376fcVpuMmioOps *mmio);

/* HFI v4 packet builders & parser */
int tb376fc_iris_vpu_hfi_hdr_init(
    void *buf,
    uint32_t cap,
    uint32_t session_id,
    uint32_t header_id);
int tb376fc_iris_vpu_hfi_pkt_append(
    void *buf,
    uint32_t cap,
    uint32_t type,
    uint32_t flags,
    uint32_t payload_info,
    uint32_t port,
    uint32_t packet_id,
    const void *payload,
    uint32_t payload_bytes);
int tb376fc_iris_vpu_hfi_build_sys_init(
    void *buf,
    uint32_t cap,
    uint32_t header_id,
    uint32_t *io_pkt_id);
int tb376fc_iris_vpu_hfi_build_session_open(
    void *buf,
    uint32_t cap,
    uint32_t session_id,
    uint32_t header_id,
    uint32_t packet_id);
int tb376fc_iris_vpu_hfi_build_session_prop_u32(
    void *buf,
    uint32_t cap,
    uint32_t session_id,
    uint32_t header_id,
    uint32_t packet_id,
    uint32_t prop_type,
    uint32_t payload_info,
    uint32_t port,
    uint32_t val);
int tb376fc_iris_vpu_hfi_build_session_prop_u32x2(
    void *buf,
    uint32_t cap,
    uint32_t session_id,
    uint32_t header_id,
    uint32_t packet_id,
    uint32_t prop_type,
    uint32_t payload_info,
    uint32_t port,
    uint32_t val0,
    uint32_t val1);
int tb376fc_iris_vpu_hfi_build_subscribe_mode(
    void *buf,
    uint32_t cap,
    uint32_t session_id,
    uint32_t header_id,
    uint32_t packet_id,
    uint32_t port,
    uint32_t mode);
int tb376fc_iris_vpu_hfi_build_subscribe_mode_for_codec(
    void *buf,
    uint32_t cap,
    uint32_t session_id,
    uint32_t header_id,
    uint32_t packet_id,
    uint32_t codec,
    uint32_t port,
    uint32_t mode);
int tb376fc_iris_vpu_hfi_build_session_cmd(
    void *buf,
    uint32_t cap,
    uint32_t session_id,
    uint32_t header_id,
    uint32_t packet_id,
    uint32_t cmd_type,
    uint32_t port);
int tb376fc_iris_vpu_hfi_build_buffer(
    void *buf,
    uint32_t cap,
    uint32_t session_id,
    uint32_t header_id,
    uint32_t packet_id,
    uint32_t port,
    const Tb376fcVpuHfiBuffer *hfi_buf);
int tb376fc_iris_vpu_hfi_parse_msg(
    const void *buf,
    uint32_t buf_bytes,
    Tb376fcVpuHfiParsedMsg *out_msg);

/* '420v'/'420f' NV12 Linear & UBWC Layout Validator & Tile Converter */
int tb376fc_iris_vpu_calc_420v_layout(
    uint32_t width,
    uint32_t height,
    uint32_t color_format,
    Tb376fcVpu420vLayout *out_layout);
int tb376fc_iris_vpu_validate_420v_planes(
    const Tb376fcVpu420vPlaneDesc *desc);
int tb376fc_iris_vpu_nv12_linear_to_ubwc_tile(
    const uint8_t *linear_buf,
    size_t linear_bytes,
    uint8_t *ubwc_buf,
    size_t ubwc_bytes,
    uint32_t width,
    uint32_t height);
int tb376fc_iris_vpu_nv12_ubwc_tile_to_linear(
    const uint8_t *ubwc_buf,
    size_t ubwc_bytes,
    uint8_t *linear_buf,
    size_t linear_bytes,
    uint32_t width,
    uint32_t height);

/* Annex-B NAL scanner & VideoToolbox AVCC/HVCC / '420v' bridge helpers */
int tb376fc_iris_vpu_validate_annexb(
    uint32_t codec,
    const uint8_t *nal_buf,
    size_t nal_bytes,
    bool *out_has_idr,
    uint32_t *out_nal_count);
int tb376fc_iris_vpu_append_annexb_nal(
    const uint8_t *nal_payload,
    size_t nal_bytes,
    uint8_t *out_buf,
    size_t out_cap,
    size_t *io_offset);
int tb376fc_iris_vpu_avcc_to_annexb(
    uint32_t codec,
    const uint8_t *param_sets_annexb,
    size_t param_sets_bytes,
    const uint8_t *sample_buf,
    size_t sample_bytes,
    uint32_t length_size,
    uint8_t *out_buf,
    size_t out_cap,
    size_t *out_written,
    bool *out_has_idr,
    uint32_t *out_nal_count);
int tb376fc_iris_vpu_copy_nv12_to_420v_planes(
    const uint8_t *src_buf,
    size_t src_bytes,
    uint64_t src_y_offset,
    uint32_t src_y_stride,
    uint64_t src_uv_offset,
    uint32_t src_uv_stride,
    uint32_t width,
    uint32_t height,
    uint8_t *dst_y,
    size_t dst_y_bytes,
    uint32_t dst_y_stride,
    uint8_t *dst_uv,
    size_t dst_uv_bytes,
    uint32_t dst_uv_stride);
bool tb376fc_iris_vpu_420v_is_zerocopy_compatible(
    const Tb376fcVpu420vPlaneDesc *desc);
bool tb376fc_iris_vpu_sandbox_grant_allows_proc(
    const char *grant_list,
    const char *proc_name);
const char *tb376fc_iris_vpu_select_sandbox_grant_list(uint32_t e2e_probe_mode);

/* Master Iris 3.3 controller lifecycle */
void tb376fc_iris_vpu_ctrl_set_scratch_ops(const Tb376fcVpuScratchOps *ops);
int tb376fc_iris_vpu_calc_scratch_layout(
    uint32_t codec,
    uint32_t width,
    uint32_t height,
    uint32_t comv_count,
    Tb376fcVpuScratchLayout *out_layout);
int tb376fc_iris_vpu_resolve_hfi_profile_level(
    uint32_t codec,
    uint32_t profile_flags,
    uint32_t *out_profile,
    uint32_t *out_level,
    uint32_t *out_tier,
    bool *out_send_tier);
int tb376fc_iris_vpu_ctrl_init(
    Tb376fcVpuController *ctrl,
    Tb376fcVpuBootMode boot_mode,
    const Tb376fcVpuMmioOps *mmio,
    const Tb376fcVpuSmcOps *smc);
int tb376fc_iris_vpu_ctrl_boot_fw(
    Tb376fcVpuController *ctrl,
    const void *fw_buf,
    size_t fw_len,
    void *meta_va,
    uint64_t meta_pa,
    size_t meta_cap,
    void *carveout_va,
    uint64_t carveout_pa,
    uint64_t carveout_size,
    void *uc_va,
    uint64_t uc_pa,
    size_t uc_bytes);
int tb376fc_iris_vpu_ctrl_create_session(
    Tb376fcVpuController *ctrl,
    uint32_t owner_client_id,
    const Tb376fcVpuSessionConfig *cfg,
    Tb376fcVpuSessionInfo *out_info);
int tb376fc_iris_vpu_ctrl_decode_frame(
    Tb376fcVpuController *ctrl,
    uint32_t session_id,
    const uint8_t *nal_va,
    uint64_t nal_pa,
    uint32_t nal_bytes,
    uint8_t *out_va,
    uint64_t out_pa,
    uint32_t out_bytes,
    uint64_t pts_ns,
    uint32_t in_flags,
    Tb376fcVpuDecodeResult *out_res);
int tb376fc_iris_vpu_ctrl_drain_frame(
    Tb376fcVpuController *ctrl,
    uint32_t session_id,
    uint8_t *out_va,
    uint64_t out_pa,
    uint32_t out_bytes,
    Tb376fcVpuDecodeResult *out_res);
int tb376fc_iris_vpu_ctrl_drain_destroy_session(
    Tb376fcVpuController *ctrl,
    uint32_t session_id);
int tb376fc_iris_vpu_ctrl_drain_destroy_session_ex(
    Tb376fcVpuController *ctrl,
    uint32_t session_id,
    bool *out_force_reset);
int tb376fc_iris_vpu_ctrl_close_client_sessions(
    Tb376fcVpuController *ctrl,
    uint32_t owner_client_id,
    uint32_t *out_closed_count,
    bool *out_force_reset);
int tb376fc_iris_vpu_ctrl_shutdown(Tb376fcVpuController *ctrl);
int tb376fc_iris_vpu_ctrl_force_reset(Tb376fcVpuController *ctrl);
bool tb376fc_iris_vpu_ctrl_should_force_reset_on_quiesce(
    const Tb376fcVpuController *ctrl,
    uint32_t owner_client_id);
int tb376fc_vpu_validate_fw_chunk(
    Tb376fcVpuFwUploadState *state,
    bool fw_booted,
    uint32_t staged_fw_bytes,
    uint32_t offset,
    uint32_t total,
    uint32_t chunk,
    bool *out_complete);
int tb376fc_iris_vpu_ctrl_get_caps(
    const Tb376fcVpuController *ctrl,
    uint32_t staged_fw_bytes,
    bool ufs_fw_avail,
    Tb376fcVpuCapsStatus *out_caps);

/* Bounded quarantine pool for closing-client NAL/output DMA descriptors when
 * VPU hardware reset is deferred because another client session is still live.
 * Descriptors remain pinned (neither complete() nor release() called) until
 * hardware quiesce/force_reset completes cleanly. */
#define TB376FC_VPU_MAX_ORPHAN_DMAS (TB376FC_VPU_MAX_SESSIONS * 4U)

typedef struct Tb376fcVpuOrphanDmaPool {
    void    *slots[TB376FC_VPU_MAX_ORPHAN_DMAS];
    uint32_t count;
} Tb376fcVpuOrphanDmaPool;

static inline bool tb376fc_vpu_should_quarantine_client_dma(
    bool force_reset_done,
    int close_rc,
    bool dma_quiesce_required) {
    return !force_reset_done && (close_rc != TB376FC_VPU_OK || dma_quiesce_required);
}

static inline bool tb376fc_vpu_orphan_dma_push(
    Tb376fcVpuOrphanDmaPool *pool,
    void *desc) {
    if (desc == NULL) {
        return true;
    }
    if (pool == NULL) {
        return false;
    }
    for (uint32_t i = 0u; i < pool->count && i < TB376FC_VPU_MAX_ORPHAN_DMAS; ++i) {
        if (pool->slots[i] == desc) {
            return true;
        }
    }
    if (pool->count >= TB376FC_VPU_MAX_ORPHAN_DMAS) {
        return false;
    }
    pool->slots[pool->count] = desc;
    pool->count += 1u;
    return true;
}

static inline uint32_t tb376fc_vpu_orphan_dma_drain(
    Tb376fcVpuOrphanDmaPool *pool,
    void (*release_fn)(void *ctx, void *desc),
    void *ctx) {
    if (pool == NULL) {
        return 0u;
    }
    uint32_t n = pool->count;
    if (n > TB376FC_VPU_MAX_ORPHAN_DMAS) {
        n = TB376FC_VPU_MAX_ORPHAN_DMAS;
    }
    uint32_t drained = 0u;
    for (uint32_t i = 0u; i < n; ++i) {
        void *d = pool->slots[i];
        pool->slots[i] = NULL;
        if (d != NULL) {
            if (release_fn != NULL) {
                release_fn(ctx, d);
            }
            drained += 1u;
        }
    }
    pool->count = 0u;
    return drained;
}

/* Required XNU kernel entrypoints */
int tb376fc_iris_vpu_probe(void);
int tb376fc_iris_vpu_start(void);
int tb376fc_iris_vpu_stop(void);
int tb376fc_iris_vpu_ensure_registered(void);

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_IRIS_VPU_H */
