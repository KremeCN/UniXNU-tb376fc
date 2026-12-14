/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
 * iPadOS 27.0.1 (24A446, xnu-12377.121.6, arm64e)
 *
 * SM8735P ADSP Remoteproc + Quad AW882xx + IOAudio2Device Audio Driver
 *
 * Silicon-Verified SM8735P Audio Driver Architecture:
 *   1. ADSP Dual-PAS Remoteproc from SHNGFW01 UFS container (0 bytes added to 48 MiB FAT32):
 *      - Authenticates & relocates adsp_dtb.mdt+.b00..b02 (pas_id=36 -> [0x99d80000, 512 KiB],
 *        retrying full carveout size 0x80000 if mem_span_aligned=0x25000 is rejected by TZ)
 *        BEFORE adsp.mdt+.b00..b51 (pas_id=1 -> [0x99e00000, 50 MiB], handling p_filesz=0 ph[25]/ph[50]),
 *        using volatile 64/32-bit zeroing (0 dc zva) + dc cvac + dsb sy + fail-closed pas_shutdown rollback.
 *   2. Exact SM8735 SMP2P Item Direction & Bit Indices (smp2p.ko + running.dts):
 *      - Inbound DSP->APPS ("slave-kernel", pid 2->0) = SMEM 443 (0x1bb);
 *      - Outbound APPS->DSP ("master-kernel", pid 0->2) = SMEM 429 (0x1ad);
 *      - SHUTDOWN_ACK = bit 7 (not bit 4), crash reason from SMEM 423 (0x1a7).
 *   3. Exact GLINK Channel Topology (adsp.b10 @ 0x3b2f8):
 *      - Opens GLINK "adsp_apps" (GPR) ONLY; never blocks on non-existent GLINK channel "apr_audio_svc".
 *   4. Post-PRM LPI_TLMM (0x07760000) Mux + Quad AW88461 (HS_0x2308) SmartPA Open-Drain I2C:
 *      - Programs lpi_gpio6..9 -> func2 (8 mA, OE, no-pull) AFTER ADSP boot + PRM clock vote;
 *      - Uses silicon-proven Open-Drain TLMM GPIO 12/13 I2C + gpio175 EGPIO_ENABLE (bit 12) +
 *        ULS_HMUTE = bit 9 (0x0200, SAFE_MUTE = 0x0303, fixing t4's bit 15 permanent-mute bug!).
 *   5. Real AudioReach GPR v0 + 16B-Header TLV SPF Graph (QRD_tuna1_acdb_cal.acdb + adsp.b39):
 *      - Auto-probes APM (0x1 / 0x3) & PRM (0x7 / 0x2) ports, votes LPASS_CORE (0x0800102b) +
 *        QUIN_TDM_IBIT = 0x00000208 (6.144 MHz, fixing t4's 0x30c) via 16B apm_module_param_data_t;
 *      - Maps high-DRAM PCM DMA via apps_smmu CB11 (SID 0x1001/0x80) + SHMEM_MAP_REGIONS;
 *      - Builds real TLV APM_CMD_GRAPH_OPEN (WR_SHARED_MEM_EP 0x07001000 -> PCM_CNV 0x07001003 ->
 *        TDM_SINK 0x0700100e) + factory ACDB APM_CMD_SET_CFG + WR_SH_MEM_EP_MEDIA_FORMAT (0x04001001) +
 *        WR_SH_MEM_EP_DATA_BUFFER_V2 (0x0400100a, accepting 0x05001004 & 0x05001000 done opcodes).
 *   6. Safe -18 dBFS Integer Chime + Live 24A446 Tb376fcAudio2Device Ring->DMA Pump Thread.
 *
 * Dual-mode C11 / C++17 header. Strictly -mgeneral-regs-only, 0 FP/SIMD, 0 __mod_init_func.
 */
#ifndef TB376FC_AUDIO_H
#define TB376FC_AUDIO_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#include "Tb376fcQcomIpcSmmu.h"
#include "Tb376fcUfsFwApi.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================== */
/* 1. Status Codes, Operating Modes, Stage Markers & Silicon Memory Guards    */
/* ========================================================================== */

typedef enum Tb376fcAudioStatus {
    TB376FC_AUDIO_OK               =  0,
    TB376FC_AUDIO_ERR_ARG          = -1,
    TB376FC_AUDIO_ERR_MMIO         = -2,
    TB376FC_AUDIO_ERR_READONLY     = -3,
    TB376FC_AUDIO_ERR_FORBIDDEN_PA = -4,
    TB376FC_AUDIO_ERR_BOUNDS       = -5,
    TB376FC_AUDIO_ERR_NOT_FOUND    = -6,
    TB376FC_AUDIO_ERR_TIMEOUT      = -7,
    TB376FC_AUDIO_ERR_I2C_NACK     = -8,
    TB376FC_AUDIO_ERR_I2C_PROTO    = -9,
    TB376FC_AUDIO_ERR_CHIPID       = -10,
    TB376FC_AUDIO_ERR_ACF_FORMAT   = -11,
    TB376FC_AUDIO_ERR_ACF_CRC      = -12,
    TB376FC_AUDIO_ERR_ACF_CHECKSUM = -13,
    TB376FC_AUDIO_ERR_FW_IO        = -14,
    TB376FC_AUDIO_ERR_PAS          = -15,
    TB376FC_AUDIO_ERR_SMP2P_FATAL  = -16,
    TB376FC_AUDIO_ERR_GLINK        = -17,
    TB376FC_AUDIO_ERR_GPR          = -18,
    TB376FC_AUDIO_ERR_SPF_STATE    = -19,
    TB376FC_AUDIO_ERR_SMMU         = -20,
    TB376FC_AUDIO_ERR_NO_SPACE     = -21,
    TB376FC_AUDIO_ERR_NOT_READY    = -22,
    TB376FC_AUDIO_ERR_DISABLED     = -23
} Tb376fcAudioStatus;

typedef enum Tb376fcAudioMode {
    TB376FC_AUDIO_MODE_OFF         = 0,
    TB376FC_AUDIO_MODE_PROBE       = 1, /* tb376fc-audio-probe=1 (0 writes, strict override) */
    TB376FC_AUDIO_MODE_ACTIVE      = 2, /* tb376fc-audio=1 (ADSP PAS + AudioReach + IOAudio2) */
    TB376FC_AUDIO_MODE_CHIME       = 3  /* tb376fc-audio=2 or tb376fc-audio-chime=1          */
} Tb376fcAudioMode;

typedef enum Tb376fcAudioStage {
    TB376FC_AUDIO_STAGE_IDLE          = 0,
    TB376FC_AUDIO_STAGE_RO_PROBED     = 1,
    TB376FC_AUDIO_STAGE_A1_DTB_PAS    = 2,
    TB376FC_AUDIO_STAGE_A1_ADSP_PAS   = 3,
    TB376FC_AUDIO_STAGE_A1_SMP2P_RDY  = 4,
    TB376FC_AUDIO_STAGE_A1_GLINK_OPEN = 5,
    TB376FC_AUDIO_STAGE_A2_AW_INIT    = 6,
    TB376FC_AUDIO_STAGE_A2_SPF_OPEN   = 7,
    TB376FC_AUDIO_STAGE_A2_IOAUDIO2   = 8,
    TB376FC_AUDIO_STAGE_A2_CHIME_DONE = 9,
    TB376FC_AUDIO_STAGE_STOPPED_STEP  = 10,
    TB376FC_AUDIO_STAGE_A2_NOPAS_OK   = 11,
    TB376FC_AUDIO_STAGE_FAILED        = 255
} Tb376fcAudioStage;

/* Strict SM8735P Forbidden Physical Windows */
#define TB376FC_AUDIO_FORBID_TLMM_LO_START   UINT64_C(0x000000000f000000)
#define TB376FC_AUDIO_FORBID_TLMM_LO_END     UINT64_C(0x000000000f100000)
#define TB376FC_AUDIO_FORBID_SPLASH_START    UINT64_C(0x00000000fc800000)
#define TB376FC_AUDIO_FORBID_SPLASH_END      UINT64_C(0x00000000ff400000)
#define TB376FC_AUDIO_FORBID_TZ_HIGH_START   UINT64_C(0x00000009f4110000)
#define TB376FC_AUDIO_FORBID_TZ_HIGH_END     UINT64_C(0x0000000a00000000)

/* Verified TB376FC ADSP PAS Carveouts inside PIL_Reserved [0x88100000, 0x9df00000) */
#define TB376FC_AUDIO_PAS_ID_ADSP_DTB        UINT32_C(36)
#define TB376FC_AUDIO_PAS_ID_ADSP            UINT32_C(1)
#define TB376FC_AUDIO_DTB_CARVEOUT_PA        UINT64_C(0x0000000099d80000)
#define TB376FC_AUDIO_DTB_CARVEOUT_SIZE      UINT64_C(0x0000000000080000) /* 512 KiB */
#define TB376FC_AUDIO_ADSP_CARVEOUT_PA       UINT64_C(0x0000000099e00000)
#define TB376FC_AUDIO_ADSP_CARVEOUT_SIZE     UINT64_C(0x0000000003200000) /* 50 MiB  */
#define TB376FC_AUDIO_META_SCRATCH_BYTES     UINT32_C(0x00004000)         /* 16 KiB  */
#define TB376FC_AUDIO_ADSP_META_BYTES        UINT32_C(0x00008000)         /* 32 KiB  */

/* Verified SM8735 APPS_RSC (RPMh), AOSS QMP MSGRAM, cmd-db & TZ SHM Bridge */
#define TB376FC_AUDIO_APPS_RSC_BASE          UINT64_C(0x0000000017a20000)
#define TB376FC_AUDIO_APPS_RSC_SIZE          UINT64_C(0x0000000000010000)
#define TB376FC_AUDIO_AOSS_QMP_BASE          UINT64_C(0x000000000c300000)
#define TB376FC_AUDIO_AOSS_QMP_SIZE          UINT64_C(0x0000000000001000)
#define TB376FC_AUDIO_AOSS_QMP_MAGIC         UINT32_C(0x4d41494c)         /* "MAIL" */
#define TB376FC_AUDIO_CMDDB_CX_LVL           UINT32_C(0x00030000)         /* hlvl=7 (0x180) */
#define TB376FC_AUDIO_CMDDB_MX_LVL           UINT32_C(0x00030010)         /* hlvl=9 (0x180) */
#define TB376FC_AUDIO_CMDDB_LCX_LVL          UINT32_C(0x00030030)         /* hlvl=6 (0x180) */
#define TB376FC_AUDIO_CMDDB_LMX_LVL          UINT32_C(0x00030040)         /* hlvl=6 (0x180) */
#define TB376FC_AUDIO_CMDDB_LNOC_LVL         UINT32_C(0x000300b0)         /* hlvl=1 (0x020) */
#define TB376FC_AUDIO_CMDDB_XO_LVL           UINT32_C(0x000300e0)         /* hlvl=3 (0x080) */
#define TB376FC_AUDIO_CMDDB_BCM_MC0          UINT32_C(0x00050000)
#define TB376FC_AUDIO_CMDDB_BCM_SH0          UINT32_C(0x00050004)
#define TB376FC_AUDIO_CMDDB_BCM_SN0          UINT32_C(0x00050010)
#define TB376FC_AUDIO_CMDDB_BCM_CN0          UINT32_C(0x00050030)
#define TB376FC_AUDIO_CMDDB_BCM_LP0          UINT32_C(0x00050050)
#define TB376FC_AUDIO_SMC_SHMBRIDGE_CREATE   UINT32_C(0x42000c1e)
#define TB376FC_AUDIO_SMC_SHMBRIDGE_DELETE   UINT32_C(0x42000c1d)

/* ========================================================================== */
/* 2. Hardware MMIO, LPI_TLMM & Quad AW88461 (0x2308) SmartPA Constants       */
/* ========================================================================== */

#define TB376FC_AUDIO_I2C_SE5_BASE           UINT64_C(0x0000000000a94000)
#define TB376FC_AUDIO_I2C_SE3_BASE           UINT64_C(0x0000000000a8c000)
#define TB376FC_AUDIO_I2C_SE_SIZE            UINT64_C(0x0000000000004000)
#define TB376FC_AUDIO_TLMM_GPIO_BASE         UINT64_C(0x000000000f100000)
#define TB376FC_AUDIO_TLMM_GPIO_SIZE         UINT64_C(0x00000000000c0000)
#define TB376FC_AUDIO_TLMM_GPIO_STRIDE       UINT64_C(0x0000000000001000)
#define TB376FC_AUDIO_LPI_TLMM_BASE          UINT64_C(0x0000000007760000)
#define TB376FC_AUDIO_LPI_TLMM_SIZE          UINT64_C(0x0000000000020000)
#define TB376FC_AUDIO_LPI_TLMM_STRIDE        UINT64_C(0x0000000000001000)

/* LPI_TLMM pinctrl-lpass-lpi.h register layout (pins 6..9 = quin_tdm sck/ws/sd0/sd1) */
#define TB376FC_AUDIO_LPI_GPIO_CFG_REG       UINT32_C(0x00)
#define TB376FC_AUDIO_LPI_GPIO_VAL_REG       UINT32_C(0x04)
#define TB376FC_AUDIO_LPI_PULL_NONE          UINT32_C(0x0)
#define TB376FC_AUDIO_LPI_FUNC_SHIFT         UINT32_C(2)
#define TB376FC_AUDIO_LPI_FUNC_MASK          UINT32_C(0x3c)
#define TB376FC_AUDIO_LPI_FUNC2_TDM          (UINT32_C(2) << 2)
#define TB376FC_AUDIO_LPI_STRENGTH_8MA       (UINT32_C(3) << 6)
#define TB376FC_AUDIO_LPI_OE_MASK            (UINT32_C(1) << 9)
#define TB376FC_AUDIO_LPI_TDM_ACTIVE_CFG \
    (TB376FC_AUDIO_LPI_PULL_NONE | TB376FC_AUDIO_LPI_FUNC2_TDM | \
     TB376FC_AUDIO_LPI_STRENGTH_8MA | TB376FC_AUDIO_LPI_OE_MASK) /* 0x02c8 (low 10b; preserve bit 10+!) */
#define TB376FC_AUDIO_LPI_CFG_LOW10_MASK     UINT32_C(0x03ff)
#define TB376FC_AUDIO_LPI_TDM_FIRST_PIN      UINT32_C(6)
#define TB376FC_AUDIO_LPI_TDM_PIN_COUNT      UINT32_C(4)
/* running.dts quin_tdm_pinctrl: qcom,tlmm-pins = <0x90 0x93> (Main TLMM GPIOs 144..147 EGPIO!) */
#define TB376FC_AUDIO_TLMM_QUIN_TDM_FIRST    UINT32_C(144)
#define TB376FC_AUDIO_TLMM_EGPIO_PRESENT     (UINT32_C(1) << 11)
#define TB376FC_AUDIO_TLMM_EGPIO_ENABLE      (UINT32_C(1) << 12) /* 0=LPI owns pad, 1=APPS TLMM owns pad */

/* Quad Awinic AW88461 (CHIP_ID 0x2308) on i2c@a94000 (SDA=gpio12, SCL=gpio13) */
#define TB376FC_AUDIO_AW_CHANNELS            UINT32_C(4)
#define TB376FC_AUDIO_AW_CH0_ADDR            UINT8_C(0x34)  /* left-up,    rst gpio 38  */
#define TB376FC_AUDIO_AW_CH1_ADDR            UINT8_C(0x36)  /* left-down,  rst gpio 128 */
#define TB376FC_AUDIO_AW_CH2_ADDR            UINT8_C(0x35)  /* right-up,   rst gpio 175 (EGPIO bit 12!) */
#define TB376FC_AUDIO_AW_CH3_ADDR            UINT8_C(0x37)  /* right-down, rst gpio 15  */

#define TB376FC_AUDIO_GPIO_AW_RST_CH0        UINT32_C(38)
#define TB376FC_AUDIO_GPIO_AW_RST_CH1        UINT32_C(128)
#define TB376FC_AUDIO_GPIO_AW_RST_CH2        UINT32_C(175)
#define TB376FC_AUDIO_GPIO_AW_RST_CH3        UINT32_C(15)
#define TB376FC_AUDIO_GPIO_SPEAKER_ID        UINT32_C(171)  /* 0 => 2308hs, 1 => 2308yc */
#define TB376FC_AUDIO_GPIO_WCD_RESET         UINT32_C(150)
#define TB376FC_AUDIO_GPIO_SE5_SDA           UINT32_C(12)
#define TB376FC_AUDIO_GPIO_SE5_SCL           UINT32_C(13)

#define TB376FC_AUDIO_AW_CHIPID_2308         UINT16_C(0x2308)
#define TB376FC_AUDIO_AW_CHIPID_2418         UINT16_C(0x2418)
#define TB376FC_AUDIO_AW_REG_ID              UINT8_C(0x00)
#define TB376FC_AUDIO_AW_REG_SYSST           UINT8_C(0x01)
#define TB376FC_AUDIO_AW_REG_SYSINT          UINT8_C(0x02)
#define TB376FC_AUDIO_AW_REG_SYSINTM         UINT8_C(0x03)
#define TB376FC_AUDIO_AW_REG_SYSCTRL         UINT8_C(0x04)
#define TB376FC_AUDIO_AW_REG_SYSCTRL2        UINT8_C(0x05)
#define TB376FC_AUDIO_AW_REG_I2SCFG1         UINT8_C(0x06)
#define TB376FC_AUDIO_AW_REG_I2SCFG2         UINT8_C(0x07)
#define TB376FC_AUDIO_AW_REG_I2SCFG3         UINT8_C(0x08)

/* Live-Android-16-verified (aw_active_regs.txt: reg 0x04=0x7250, reg 0x01=0x0215) AW88461 (0x2308) SYSCTRL:
 * Factory Music profile = 0xf250 (bit 9=1 active boost/sw, bit 13=1 I2STXEN, bit 15=1 ULS_HMUTE).
 * Active unmuted playback clears PWDN|AMPPD|HMUTE|ULS_HMUTE (0x8103) -> exact 0x7250! */
#define TB376FC_AUDIO_AW_SYSCTRL_PWDN        UINT16_C(0x0001) /* bit 0  */
#define TB376FC_AUDIO_AW_SYSCTRL_AMPPD       UINT16_C(0x0002) /* bit 1  */
#define TB376FC_AUDIO_AW_SYSCTRL_HMUTE       UINT16_C(0x0100) /* bit 8  */
#define TB376FC_AUDIO_AW_SYSCTRL_I2STXEN     UINT16_C(0x2000) /* bit 13 */
#define TB376FC_AUDIO_AW_SYSCTRL_ULS_HMUTE   UINT16_C(0x8000) /* bit 15 (0xf250 ^ 0x7250 == 0x8000!) */
#define TB376FC_AUDIO_AW_SYSCTRL_MUTE_MASK \
    (TB376FC_AUDIO_AW_SYSCTRL_HMUTE | TB376FC_AUDIO_AW_SYSCTRL_ULS_HMUTE) /* 0x8100 */
#define TB376FC_AUDIO_AW_SYSCTRL_SAFE_MUTE \
    (TB376FC_AUDIO_AW_SYSCTRL_PWDN | TB376FC_AUDIO_AW_SYSCTRL_AMPPD | \
     TB376FC_AUDIO_AW_SYSCTRL_MUTE_MASK) /* 0x8103: init=0xf353, active=0x7250! */
/* AW88461 SYSST (reg 0x01) masks (live Android 16 playback = 0x0215: PLLS|CLKS|BSTS, bit 8 unused!) */
#define TB376FC_AUDIO_AW_SYSST_PLLS          UINT16_C(0x0001) /* bit 0: PLL lock  */
#define TB376FC_AUDIO_AW_SYSST_CLKS          UINT16_C(0x0010) /* bit 4: I2S clock */
#define TB376FC_AUDIO_AW_SYSST_SWS           UINT16_C(0x0100) /* bit 8: legacy SW */
#define TB376FC_AUDIO_AW_SYSST_BSTS          UINT16_C(0x0200) /* bit 9: Boost ok  */
#define TB376FC_AUDIO_AW_SYSST_PLL_LOCK_MASK UINT16_C(0x0011) /* PLLS | CLKS      */
#define TB376FC_AUDIO_AW_SYSST_ACTIVE_MASK   UINT16_C(0x0211) /* PLLS|CLKS|BSTS (matches live 0x0215) */

#define TB376FC_AUDIO_AW_VOL_MASK            UINT16_C(0x03ff)
#define TB376FC_AUDIO_AW_VOL_MUTE_RAW        UINT16_C(0x03ff)
#define TB376FC_AUDIO_AW_VOL_0DB_INIT        UINT16_C(0x0016)
#define TB376FC_AUDIO_ACF_MAGIC              UINT32_C(0x0a15f908)
#define TB376FC_AUDIO_ACF_MAX_REGS           UINT32_C(128)

/* ========================================================================== */
/* 3. SMP2P (in=443, out=429), GLINK ("adsp_apps") & AudioReach GPR/SPF Wire  */
/* ========================================================================== */

#define TB376FC_AUDIO_SMP2P_MAGIC            UINT32_C(0x504d5324) /* "$SMP" LE */
#define TB376FC_AUDIO_SMP2P_VER              UINT8_C(1)
#define TB376FC_AUDIO_SMP2P_FEAT_SSR_ACK     UINT32_C(1u << 0)
#define TB376FC_AUDIO_SMP2P_FLAG_RESTART_DONE UINT32_C(1u << 0)
#define TB376FC_AUDIO_SMP2P_FLAG_RESTART_ACK UINT32_C(1u << 1)
#define TB376FC_AUDIO_SMP2P_MAX_ENTRIES      UINT16_C(16)
#define TB376FC_AUDIO_SMP2P_ITEM_BYTES       UINT32_C(340) /* 0x154 = 20B hdr + 16*20B (smp2p.ko) */

/* Verified qcom,smp2p-adsp: qcom,smem = <0x1bb 0x1ad> => in=443 (ADSP->APPS), out=429 (APPS->ADSP)! */
#define TB376FC_AUDIO_SMP2P_IN_SMEM_ID       UINT16_C(443) /* 0x1bb: slave-kernel (pid 2->0) */
#define TB376FC_AUDIO_SMP2P_OUT_SMEM_ID      UINT16_C(429) /* 0x1ad: master-kernel (pid 0->2) */
#define TB376FC_AUDIO_SMEM_ADSP_CRASH        UINT16_C(423) /* 0x1a7 */

/* Verified running.dts:L3240 slave-kernel bits */
#define TB376FC_AUDIO_SMP2P_BIT_FATAL        UINT32_C(1u << 0)
#define TB376FC_AUDIO_SMP2P_BIT_READY        UINT32_C(1u << 1)
#define TB376FC_AUDIO_SMP2P_BIT_HANDOVER     UINT32_C(1u << 2)
#define TB376FC_AUDIO_SMP2P_BIT_STOP_ACK     UINT32_C(1u << 3)
#define TB376FC_AUDIO_SMP2P_BIT_SHUTDOWN_ACK UINT32_C(1u << 7) /* FIXED: bit 7 in running.dts! */
#define TB376FC_AUDIO_SMP2P_MASTER_STOP      UINT32_C(1u << 0)

#define TB376FC_AUDIO_GLINK_CH_GPR           "adsp_apps"
#define TB376FC_AUDIO_GLINK_CH_PMIC          "PMIC_RTR_ADSP_APPS"

/* Hexagon-verified GPR v0 header (24 bytes / 6 words: pkt_bytes in w0[31:8]) */
#define TB376FC_AUDIO_GPR_HDR_BYTES          UINT32_C(24)
#define TB376FC_AUDIO_GPR_HDR_WORDS          UINT32_C(6)
#define TB376FC_AUDIO_GPR_MAX_PAYLOAD        UINT32_C(1024)
#define TB376FC_AUDIO_GPR_DOMAIN_ADSP        UINT8_C(0x02)
#define TB376FC_AUDIO_GPR_DOMAIN_APPS        UINT8_C(0x03)

/* APM / PRM GPR Service Ports (verified in spf_core_dlkm.ko, gpr_dlkm.ko & TB376FC DT) */
#define TB376FC_AUDIO_GPR_PORT_APM_PRIMARY   UINT32_C(0x00000001) /* ADSP APM_MODULE_INSTANCE_ID */
#define TB376FC_AUDIO_GPR_PORT_APM_ALT       UINT32_C(0x00000003) /* APPS spf_core src_port (DT reg=3) */
#define TB376FC_AUDIO_GPR_PORT_PRM_PRIMARY   UINT32_C(0x00000002) /* ADSP PRM_MODULE_INSTANCE_ID */
#define TB376FC_AUDIO_GPR_PORT_PRM_ALT       UINT32_C(0x00000007) /* APPS q6prm src_port (DT reg=7) */
#define TB376FC_AUDIO_GPR_PORT_SPF_CORE      UINT32_C(0x00000003)
#define TB376FC_AUDIO_GPR_PORT_Q6PRM         UINT32_C(0x00000007)
#define TB376FC_AUDIO_GPR_PORT_APPS_CLIENT   UINT32_C(0x00002001)

/* LPASS_QTB SMMU SID MSW: running.dts qcom,smmu-sid-mask=<0x00 0x0f>, iommus=<0x1001 0x80, 0x1041 0x20> */
#define TB376FC_AUDIO_SMMU_LPASS_SID_MSW     UINT32_C(0x1)

/* Built-In Static SPF Module IDs & Instance IDs (verified in adsp.b39) */
#define TB376FC_AUDIO_MOD_WR_SH_MEM_EP       UINT32_C(0x07001000)
#define TB376FC_AUDIO_MOD_PCM_CNV            UINT32_C(0x07001003)
#define TB376FC_AUDIO_MOD_TDM_SINK           UINT32_C(0x0700100e)

/* Exact QRD_tuna1_acdb_cal.acdb IDs (all > 0x4000: adsp.b39:0x13e854 & 0x13d34c enforce id > 0x4000!) */
#define TB376FC_AUDIO_SG_ID_PLAYBACK         UINT32_C(0xb0000110) /* Stream SG (SCENARIO=1 PLAYBACK) */
#define TB376FC_AUDIO_SG_ID_TDM_DEV          UINT32_C(0xb0000002) /* Device SG (SCENARIO=DONT_CARE)  */
#define TB376FC_AUDIO_CONT_ID_PLAYBACK       UINT32_C(0xe000016f) /* GRAPH_POS=1 (STREAM GC)         */
#define TB376FC_AUDIO_CONT_ID_TDM_DEV        UINT32_C(0xe0000002) /* GRAPH_POS=4 (GLOBAL_DEV GC)     */
#define TB376FC_AUDIO_IID_WR_EP              UINT32_C(0x00004702)
#define TB376FC_AUDIO_IID_PCM_CNV            UINT32_C(0x00004705)
#define TB376FC_AUDIO_IID_TDM_SINK           UINT32_C(0x000049ee)

/* AudioReach APM / PRM / Data Command & Response Opcodes */
#define TB376FC_AUDIO_APM_CMD_GRAPH_OPEN          UINT32_C(0x01001000)
#define TB376FC_AUDIO_APM_CMD_GRAPH_PREPARE       UINT32_C(0x01001001)
#define TB376FC_AUDIO_APM_CMD_GRAPH_START         UINT32_C(0x01001002)
#define TB376FC_AUDIO_APM_CMD_GRAPH_STOP          UINT32_C(0x01001003)
#define TB376FC_AUDIO_APM_CMD_GRAPH_CLOSE         UINT32_C(0x01001004)
#define TB376FC_AUDIO_APM_CMD_GRAPH_FLUSH         UINT32_C(0x01001005)
#define TB376FC_AUDIO_APM_CMD_SET_CFG             UINT32_C(0x01001006) /* Verified opcode: 0x1001005 is GRAPH_FLUSH */
#define TB376FC_AUDIO_APM_CMD_SHMEM_MAP_REGIONS   UINT32_C(0x0100100c)
#define TB376FC_AUDIO_APM_CMD_SHMEM_UNMAP_REGIONS UINT32_C(0x0100100d)
#define TB376FC_AUDIO_SHMEM_PROP_OFFSET_MODE      UINT32_C(4)          /* APM_MEMORY_MAP_BIT_MASK_IS_OFFSET_MODE */
#define TB376FC_AUDIO_PRM_CMD_REQUEST_HW_RSC      UINT32_C(0x0100100f)
#define TB376FC_AUDIO_PRM_CMD_RELEASE_HW_RSC      UINT32_C(0x01001010)
#define TB376FC_AUDIO_APM_CMD_GET_SPF_STATE       UINT32_C(0x01001021)

#define TB376FC_AUDIO_APM_RSP_SHMEM_MAP_REGIONS   UINT32_C(0x02001001)
#define TB376FC_AUDIO_PRM_RSP_REQUEST_HW_RSC      UINT32_C(0x02001002)
#define TB376FC_AUDIO_PRM_RSP_RELEASE_HW_RSC      UINT32_C(0x02001003)
#define TB376FC_AUDIO_GPR_IBASIC_RSP_RESULT       UINT32_C(0x02001005)
#define TB376FC_AUDIO_APM_RSP_GET_SPF_STATE       UINT32_C(0x02001007)

#define TB376FC_AUDIO_DATA_CMD_WR_SH_MEM_EP_MEDIA_FMT      UINT32_C(0x04001001)
#define TB376FC_AUDIO_DATA_CMD_WR_SH_MEM_EP_DATA_BUFFER_V2 UINT32_C(0x0400100a)
#define TB376FC_AUDIO_DATA_RSP_WR_SH_MEM_EP_DONE_V2_A      UINT32_C(0x05001004)
#define TB376FC_AUDIO_DATA_RSP_WR_SH_MEM_EP_DONE_V2_B      UINT32_C(0x05001000)

/* AudioReach Parameter IDs (verified in QRD_tuna1_acdb_cal.acdb + audioreach.h) */
#define TB376FC_AUDIO_APM_PARAM_CONTAINER_LIST    UINT32_C(0x08001000)
#define TB376FC_AUDIO_APM_PARAM_SUB_GRAPH_LIST    UINT32_C(0x08001001)
#define TB376FC_AUDIO_APM_PARAM_MODULE_LIST       UINT32_C(0x08001002)
#define TB376FC_AUDIO_APM_PARAM_MODULE_PROP       UINT32_C(0x08001003)
#define TB376FC_AUDIO_APM_PARAM_MODULE_CONN       UINT32_C(0x08001004)
#define TB376FC_AUDIO_APM_PARAM_SUB_GRAPH_ID_LIST UINT32_C(0x08001005) /* PREPARE/START/STOP/CLOSE (adsp.b39:0x13e5f8) */
#define TB376FC_AUDIO_PARAM_PCM_OUTPUT_FMT_CFG    UINT32_C(0x08001008)
#define TB376FC_AUDIO_PARAM_MEDIA_FORMAT          UINT32_C(0x0800100c) /* WR_SH_MEM_EP ACDB media fmt */
#define TB376FC_AUDIO_APM_PROP_PERF_MODE          UINT32_C(0x0800100e)
#define TB376FC_AUDIO_APM_PROP_DIRECTION          UINT32_C(0x0800100f)
#define TB376FC_AUDIO_APM_PROP_SCENARIO_ID        UINT32_C(0x08001010)
#define TB376FC_AUDIO_CONT_PROP_CAPABILITY_ID     UINT32_C(0x08001011)
#define TB376FC_AUDIO_CONT_PROP_GRAPH_POS         UINT32_C(0x08001012)
#define TB376FC_AUDIO_CONT_PROP_STACK_SIZE        UINT32_C(0x08001013)
#define TB376FC_AUDIO_CONT_PROP_PROC_DOMAIN       UINT32_C(0x08001014)
#define TB376FC_AUDIO_MOD_PROP_PORT_INFO          UINT32_C(0x08001015)
#define TB376FC_AUDIO_PARAM_HW_EP_MF_CFG          UINT32_C(0x08001017)
#define TB376FC_AUDIO_PARAM_HW_EP_FRAME_SIZE      UINT32_C(0x08001018)
#define TB376FC_AUDIO_PARAM_TDM_CFG               UINT32_C(0x0800101b)
#define TB376FC_AUDIO_PARAM_PCM_CNV_CFG           UINT32_C(0x0800101f)
#define TB376FC_AUDIO_PRM_PARAM_RSC_LPASS_CORE    UINT32_C(0x0800102b)
#define TB376FC_AUDIO_PRM_PARAM_RSC_AUDIO_HW_CLK  UINT32_C(0x0800102c) /* FIXED: was 0x0100102c in t4! */
#define TB376FC_AUDIO_PRM_PARAM_RSC_HW_CORE       UINT32_C(0x08001032) /* hw_core_id: 1=LPASS_CORE, 2=LPASS_AUDIO */
#define TB376FC_AUDIO_PRM_PARAM_RSC_HW_CORE_V2    UINT32_C(0x08001a6e) /* Live Android 16 PRM LPASS HW vote (val=1) */
#define TB376FC_AUDIO_PARAM_HW_EP_SRC_CH_CFG      UINT32_C(0x0800106a)
#define TB376FC_AUDIO_PARAM_HW_EP_INT_CLK_CFG     UINT32_C(0x0800113c)
#define TB376FC_AUDIO_CONT_PROP_FRAME_SIZE        UINT32_C(0x080010cb) /* 0xffffffff = DONT_CARE (ACDB) */
#define TB376FC_AUDIO_CONT_PROP_HEAP_ID           UINT32_C(0x08001174)
#define TB376FC_AUDIO_CONT_PROP_THREAD_PRIO       UINT32_C(0x0800124d) /* 1 (ACDB factory container prop) */

#define TB376FC_AUDIO_DATA_FMT_FIXED_POINT        UINT32_C(1)
#define TB376FC_AUDIO_MEDIA_FMT_ID_PCM            UINT32_C(0x09001000)
#define TB376FC_AUDIO_CONT_CAP_CD                 UINT32_C(0x0b001001)

/* Verified ACDB Clock IDs (SG 0xb0000002, iid 0x49ee, pid 0x0800113c) */
#define TB376FC_AUDIO_CLK_ID_QUIN_TDM_IBIT        UINT32_C(0x00000208) /* FIXED: was 0x30c in t4! */
#define TB376FC_AUDIO_CLK_ID_LPAIF_VA_CORE        UINT32_C(0x00000307)
#define TB376FC_AUDIO_CLK_ATTR_COUPLE_NO          UINT32_C(1)
#define TB376FC_AUDIO_LPAIF_TYPE_VA               UINT32_C(3)
#define TB376FC_AUDIO_TDM_INTF_PRIMARY            UINT32_C(0)

/* ========================================================================== */
/* 4. PCM Stream, -18 dBFS Safe Chime, -6 dBFS Limiter & 19.2 MHz Clock       */
/* ========================================================================== */

#define TB376FC_AUDIO_SAMPLE_RATE_HZ         UINT32_C(48000)
#define TB376FC_AUDIO_CHANNELS               UINT32_C(4)
#define TB376FC_AUDIO_TDM_SLOT_BITS          UINT32_C(32)
#define TB376FC_AUDIO_FRAME_BYTES_TDM32      UINT32_C(16)      /* 4 ch * 4 B (S32_LE Q31) */
#define TB376FC_AUDIO_FRAME_BYTES_S16        UINT32_C(8)       /* 4 ch * 2 B */
#define TB376FC_AUDIO_PERIOD_FRAMES          UINT32_C(480)     /* 10 ms @ 48 kHz (avoids 4 ms underrun chop) */
#define TB376FC_AUDIO_PERIOD_BYTES           UINT32_C(7680)    /* 480 * 16 B */
#define TB376FC_AUDIO_PREFILL_PERIODS        UINT32_C(4)       /* 4 * 10 ms = 40 ms pre-fill watermark */
#define TB376FC_AUDIO_DMA_PERIOD_SLOTS       UINT32_C(8)       /* 8 * 10 ms = 80 ms ring depth (61,440 B) */
#define TB376FC_AUDIO_DEFAULT_DMA_BYTES      UINT32_C(65536)   /* 64 KiB page-aligned DMA ring */
#define TB376FC_AUDIO_PUMP_POLL_MS           UINT32_C(2)       /* 2 ms refill watermark poll cadence */
#define TB376FC_AUDIO_SMMU_POOL_BYTES        UINT32_C(65536)   /* 16 * 4 KiB Stage-1 PT pool */
#define TB376FC_AUDIO_TDM_BITCLK_HZ          UINT32_C(6144000) /* 48000 * 4 * 32 */
#define TB376FC_AUDIO_VA_CORE_CLK_HZ         UINT32_C(19200000)

#define TB376FC_AUDIO_CNTVCT_HZ              UINT64_C(19200000)
#define TB376FC_AUDIO_TICKS_PER_FRAME_48K    UINT64_C(400)     /* 19,200,000 / 48,000 == 400 */

/* Speaker Protection Constants: -18.06 dBFS chime peak (2^20) & -6.02 dBFS hard ceiling (2^22 - 1) */
#define TB376FC_AUDIO_Q15_UNITY              UINT32_C(32768)
#define TB376FC_AUDIO_DEFAULT_RAMP_FRAMES    UINT32_C(960)     /* 20 ms @ 48 kHz */
#define TB376FC_AUDIO_S24_FULL_SCALE         INT32_C(8388607)  /* +0 dBFS (2^23 - 1) */
#define TB376FC_AUDIO_S24_MINUS6DB_LIMIT     INT32_C(4194303)  /* -6.02 dBFS ceiling */
#define TB376FC_AUDIO_S24_KNEE_START         INT32_C(3145728)  /* -8.52 dBFS soft-knee */
#define TB376FC_AUDIO_S24_CHIME_MINUS18DB    INT32_C(1048576)  /* -18.06 dBFS safe chime peak! */
#define TB376FC_AUDIO_CHIME_FREQ_A4_HZ       UINT32_C(440)
#define TB376FC_AUDIO_CHIME_FREQ_E5_HZ       UINT32_C(660)
#define TB376FC_AUDIO_CHIME_DEFAULT_MS       UINT32_C(320)

/* 24A446 IOAudio2Family Verified ABI Constants */
#define TB376FC_AUDIO_IOAUDIO2_DEV_SIZE      UINT32_C(0xe8)
#define TB376FC_AUDIO_IOAUDIO2_UC_SIZE       UINT32_C(0x110)
#define TB376FC_AUDIO_IOAUDIO2_DEV_SLOTS     UINT32_C(197)

/* Live CoreAudio IOAudio2 + Calibrated Gain & Silent HW-Mute Policy */
#define TB376FC_AUDIO_IO_BUFFER_FRAMES       UINT32_C(15360)   /* 32 * 480 = 320 ms @ 48 kHz (prevents ring-wrap lapping on 2880/4096-frame IO cycles!) */
#define TB376FC_AUDIO_IO_BUFFER_BYTES        UINT32_C(245760)  /* 15360 * 16 B = 60 * 4096 B = 15 * 16384 B exact */
#define TB376FC_AUDIO_OUTPUT_SAFETY_OFFSET   UINT32_C(2880)    /* 6 * 480 = 60 ms true margin (260 ms ring write headroom!) */
#define TB376FC_AUDIO_OUTPUT_LATENCY         UINT32_C(2400)    /* 5 * 480 = 50 ms real acoustic latency (40 ms SPF pipeline + 10 ms period) */
#define TB376FC_AUDIO_DEFAULT_VOL_PCT        UINT32_C(75)      /* -4.24 dB perceptual default */
#define TB376FC_AUDIO_DEFAULT_CAP_DB         UINT32_C(0)       /* Production 0 dB extra cap (limiter intact; override via tb376fc-audio-cap-db) */
#define TB376FC_AUDIO_MIN_CAP_DB             UINT32_C(0)       /* Minimum attenuation cap (dB) */
#define TB376FC_AUDIO_MAX_CAP_DB             UINT32_C(30)      /* Maximum attenuation cap (dB) */
#define TB376FC_AUDIO_HW_FIXED_VOL_PCT       UINT32_C(98)      /* Fixed AW88461 -5.25 dB (0x002a, factory ACF 0x0016 = -2.75 dB), 0 live I2C */
#define TB376FC_AUDIO_AW_UNMUTE_IDLE        UINT32_C(0)
#define TB376FC_AUDIO_AW_UNMUTE_PLL_POLL    UINT32_C(1)
#define TB376FC_AUDIO_AW_UNMUTE_BOOST_POLL  UINT32_C(2)
#define TB376FC_AUDIO_AW_UNMUTE_DONE        UINT32_C(3)
#define TB376FC_AUDIO_RATE_48K_Q32_32        (UINT64_C(48000) << 32)
#define TB376FC_AUDIO_RATE_48K_IEEE_F64      UINT64_C(0x40e7700000000000) /* 48000.0 bit-pattern */
#define TB376FC_AUDIO_VOL_MIN_DB_Q32_32      UINT64_C(0xffffffc400000000) /* -60.0 dB signed Q32.32 (VirtualAudio >= -58 dB check) */
#define TB376FC_AUDIO_VOL_STEP_DB_Q32_32     UINT64_C(0x0000000099999999) /* +0.6 dB/step Q32.32 (100 steps) */
#define TB376FC_AUDIO_TERMINAL_SPEAKER       UINT32_C(0x73706b72)         /* 'spkr' */
#define TB376FC_AUDIO_ENGINE_STATUS_BYTES    UINT32_C(40)                 /* 5 * uint64_t */

typedef enum Tb376fcAudioPcmFormat {
    TB376FC_AUDIO_FMT_S32_LE      = 32, /* 4ch S32_LE Q31 (native SPF/TDM format) */
    TB376FC_AUDIO_FMT_S24_LE      = 24, /* 4ch S24_LE in 32-bit LE container */
    TB376FC_AUDIO_FMT_S16_LE      = 16, /* 4ch S16_LE packed */
    TB376FC_AUDIO_FMT_STEREO_S32  = 33, /* 2ch S32_LE Q31 -> quad upmix (L->ch0/1, R->ch2/3) */
    TB376FC_AUDIO_FMT_STEREO_S24  = 25, /* 2ch S24_LE in 32b -> quad upmix (L->ch0/1, R->ch2/3) */
    TB376FC_AUDIO_FMT_STEREO_S16  = 17  /* 2ch S16_LE packed -> quad upmix */
} Tb376fcAudioPcmFormat;

typedef enum Tb376fcAudioSpfState {
    TB376FC_AUDIO_SPF_IDLE         = 0,
    TB376FC_AUDIO_SPF_READY        = 1,
    TB376FC_AUDIO_SPF_CLK_READY    = 2,
    TB376FC_AUDIO_SPF_SHMEM_MAPPED = 3,
    TB376FC_AUDIO_SPF_OPENED       = 4,
    TB376FC_AUDIO_SPF_CONFIGURED   = 5,
    TB376FC_AUDIO_SPF_PREPARED     = 6,
    TB376FC_AUDIO_SPF_STARTED      = 7,
    TB376FC_AUDIO_SPF_STOPPED      = 8
} Tb376fcAudioSpfState;

/* ========================================================================== */
/* 5. Data Structures                                                         */
/* ========================================================================== */

typedef int (*Tb376fcAudioFwReadFn)(
    void *ctx,
    const char *relpath,
    void *dst,
    size_t dst_cap,
    size_t *out_size);

typedef struct Tb376fcAudioHwOps {
    void *ctx;
    int (*read32)(void *ctx, uint64_t pa, uint32_t *out_val);
    int (*write32)(void *ctx, uint64_t pa, uint32_t val);
    void (*dsb)(void *ctx);
    void (*udelay)(void *ctx, uint32_t usec);
    /* Optional direct I2C override for unit test mocks */
    int (*i2c_read16)(void *ctx, uint8_t addr7, uint8_t reg, uint16_t *out_val);
    int (*i2c_write16)(void *ctx, uint8_t addr7, uint8_t reg, uint16_t val);
    bool prefer_bitbang_i2c; /* Default true on TB376FC (proven 4/4=0xf without QUP1 clocks) */
} Tb376fcAudioHwOps;

typedef struct Tb376fcAudioAwChannelSpec {
    uint8_t channel;
    uint8_t i2c_addr;
    uint32_t reset_gpio;
    uint16_t exp_i2scfg1;
    uint16_t exp_i2scfg2;
    uint16_t exp_i2scfg3;
    const char *label;
} Tb376fcAudioAwChannelSpec;

typedef struct Tb376fcAudioAwRegPair {
    uint16_t reg;
    uint16_t val;
} Tb376fcAudioAwRegPair;

typedef struct Tb376fcAudioAwProfile {
    bool valid;
    uint16_t dev_index;
    uint16_t chip_id;
    uint8_t ddt_crc8;
    uint32_t inner_checksum;
    uint32_t reg_count;
    uint32_t writable_count;
    uint16_t init_sysctrl;
    uint16_t init_sysctrl2;
    uint16_t init_vol_raw;
    uint16_t i2scfg1;
    uint16_t i2scfg2;
    uint16_t i2scfg3;
    char chip_name[16];
    char prof_name[32];
    Tb376fcAudioAwRegPair regs[TB376FC_AUDIO_ACF_MAX_REGS];
} Tb376fcAudioAwProfile;

typedef struct Tb376fcAudioAcfImage {
    bool valid;
    uint32_t magic;
    uint32_t ddt_entries;
    uint32_t monitor_entries;
    uint32_t alt_2418_entries;
    char project[25];
    char vendor[17];
    Tb376fcAudioAwProfile ch[TB376FC_AUDIO_AW_CHANNELS];
} Tb376fcAudioAcfImage;

typedef struct Tb376fcAudioAwState {
    bool initialized;
    bool powered_on;
    bool muted;
    bool egpio_175_enabled;
    bool hw_mute_locked;
    uint8_t detected_mask;
    uint8_t verified_mask;
    uint16_t chip_ids[TB376FC_AUDIO_AW_CHANNELS];
    uint16_t base_sysctrl[TB376FC_AUDIO_AW_CHANNELS];
    uint16_t base_sysctrl2[TB376FC_AUDIO_AW_CHANNELS];
    uint16_t init_vol_raw;
    uint16_t cur_vol_raw;
    uint32_t volume_pct;
    uint32_t regs_written;
} Tb376fcAudioAwState;

typedef struct Tb376fcAudioRoProbe {
    int status;
    bool se5_ready;
    bool speaker_id_hs;
    uint8_t aw_reset_high_mask;
    bool wcd_reset_high;
    bool smem_ok;
    bool smmu_cb11_clean;
    bool smmu_cb12_clean;
    uint32_t ipcc_version;
    uint32_t smem_ptable_entries;
} Tb376fcAudioRoProbe;

typedef struct Tb376fcAudioSmp2pState {
    uint32_t slave_flags;
    uint32_t slave_bits;
    uint16_t in_local_pid;
    uint16_t in_remote_pid;
    bool magic_ok;
    bool pids_ok;
    bool ready;
    bool handover;
    bool stop_ack;
    bool shutdown_ack;
    bool fatal;
    bool ssr_ack_toggled;
    char crash_reason[64];
} Tb376fcAudioSmp2pState;

typedef void *(*Tb376fcAudioMapSegFn)(
    void *ctx,
    uint64_t seg_pa_4k,
    size_t seg_bytes_4k,
    void **out_handle);

typedef void (*Tb376fcAudioUnmapSegFn)(
    void *ctx,
    void *handle);

typedef bool (*Tb376fcAudioStepHookFn)(
    void *ctx,
    uint32_t step_id,
    const char *desc,
    uint64_t arg0,
    uint64_t arg1);

typedef int (*Tb376fcAudioPowerVoteFn)(void *ctx);

typedef struct Tb376fcAudioStageA1Params {
    Tb376fcAudioFwReadFn fw_read;
    void *fw_read_ctx;
    void *mdt_scratch_va;      /* >= 16 KiB buffer to hold adsp_dtb.mdt / adsp.mdt */
    size_t mdt_scratch_cap;
    void *meta_scratch_va;     /* 4K-aligned DMA buffer (< 36-bit) for DTB pas_init_image */
    uint64_t meta_scratch_pa;
    size_t meta_scratch_cap;
    void *dtb_carveout_va;     /* Optional when map_carveout_seg != NULL */
    uint64_t dtb_carveout_pa;
    uint64_t dtb_carveout_size;
    void *adsp_carveout_va;    /* Optional when map_carveout_seg != NULL */
    uint64_t adsp_carveout_pa;
    uint64_t adsp_carveout_size;
    void *smem_virt;
    size_t smem_bytes;
    const Tb376fcIpc2MmioOps *ipc_mmio;
    const Tb376fcIpc2SmcOps *smc_ops;
    Tb376fcIpc2GlinkTransport *glink;
    uint32_t smp2p_poll_iters;
    uint32_t smp2p_poll_delay_us;
    uint32_t glink_poll_iters;
    uint32_t glink_poll_delay_us;
    /* Separate ADSP meta buffer, sparse per-segment mapper, power & step hooks */
    void *adsp_meta_scratch_va;
    uint64_t adsp_meta_scratch_pa;
    size_t adsp_meta_scratch_cap;
    Tb376fcAudioMapSegFn map_carveout_seg;
    Tb376fcAudioUnmapSegFn unmap_carveout_seg;
    void *carveout_map_ctx;
    Tb376fcAudioStepHookFn step_hook;
    void *step_ctx;
    Tb376fcAudioPowerVoteFn power_vote_hook;
    void *power_vote_ctx;
    Tb376fcIpc2PasImage *pas_img_scratch; /* Optional 4.7 KiB scratch to keep kernel stack < 1 KiB */
} Tb376fcAudioStageA1Params;

typedef struct Tb376fcAudioStageA1Result {
    int status;
    Tb376fcIpc2PasBootResult dtb_boot;
    Tb376fcIpc2PasBootResult adsp_boot;
    bool dtb_mem_setup_retried_full;
    bool rollback_shutdown_issued;
    Tb376fcAudioSmp2pState smp2p;
    uint16_t glink_gpr_lcid;
    bool glink_gpr_open;
    uint32_t glink_rx_intents_posted;
    uint32_t smmu_cb11_fsr;
    uint32_t smmu_cb12_fsr;
    bool smmu_fault_free;
    uint32_t last_step;
    uint32_t dtb_holes_skipped;
    uint32_t adsp_holes_skipped;
    bool shm_bridge_used;
    bool stopped_by_max_step;
} Tb376fcAudioStageA1Result;

typedef struct Tb376fcAudioGprHdr {
    uint8_t version;
    uint8_t hdr_words;
    uint32_t pkt_bytes;
    uint8_t dst_domain;
    uint8_t src_domain;
    uint32_t dst_port;
    uint32_t src_port;
    uint32_t token;
    uint32_t opcode;
} Tb376fcAudioGprHdr;

typedef void (*Tb376fcAudioGlinkOtherRxFn)(
    void *ctx,
    uint16_t channel_lcid,
    uint32_t intent_iid,
    const void *payload,
    uint32_t payload_len);

typedef bool (*Tb376fcAudioPumpRenderFn)(
    void *ctx,
    int32_t *dst_tdm32,
    uint32_t period_frames);

typedef struct Tb376fcAudioPumpState {
    uint32_t target_in_flight;
    uint32_t dma_slots;
    uint32_t period_frames;
    uint32_t period_bytes;
    uint32_t next_slot;
    uint32_t max_in_flight;
    uint32_t underruns;
    uint32_t periods_submitted;
    bool prefilled;
} Tb376fcAudioPumpState;

typedef struct Tb376fcAudioSpfSession {
    Tb376fcAudioSpfState state;
    Tb376fcIpc2GlinkTransport *glink;
    const Tb376fcIpc2MmioOps *ipc_mmio;
    uint16_t gpr_lcid;
    uint32_t apm_port;
    uint32_t prm_port;
    uint32_t src_port;
    uint32_t next_token;
    uint64_t dma_pa;
    uint64_t dma_iova32;
    uint32_t dma_bytes;
    uint32_t mem_map_handle;
    uint32_t spf_state_val;
    uint32_t submitted_buffers;
    uint32_t completed_buffers;
    uint32_t last_done_token;
    uint32_t last_done_status;
    bool media_fmt_sent;
    /* Live SPF/GPR silicon diagnostics & SMMU SID MSW state */
    uint32_t last_step;
    int32_t last_tx_rc;
    uint32_t last_rx_opcode;
    uint32_t last_rx_word0;
    uint32_t last_rx_word1;
    uint32_t last_rx_plen;
    uint32_t last_rx_status;
    uint32_t rx_events;
    uint32_t tx_pkts;
    uint32_t shm_addr_msw_used;
    /* 2-SG / PRM diagnostics (hc2 status + SG_DEV vs SG_STR start probe bits) */
    int32_t hw_core2_rc;
    uint32_t hw_core2_status;
    uint32_t start_probe_bits;
    bool prm_tdm_clk_voted;
    bool prm_va_core_clk_voted;
    /* WR_SH_MEM_EP, GRAPH_START, PRM 0x08001a6e, OFFSET-mode & early LPI_TLMM hook */
    int32_t wr_mf_cfg_rc;
    uint32_t wr_mf_cfg_status;
    int32_t wr_mf_cmd_rc;
    uint32_t wr_mf_cmd_status;
    int32_t sg_start_err0_rc;
    uint32_t sg_start_err0_status;
    int32_t hw_core_a6e_rc;
    uint32_t hw_core_a6e_status;
    bool hw_core_a6e_voted;
    bool shm_offset_mode;
    int (*lpi_mux_hook)(void *);
    void *lpi_mux_ctx;
    /* Shared ADSP GLINK side-channel demux (e.g. PMIC_RTR_ADSP_APPS) & underrun counters */
    Tb376fcAudioGlinkOtherRxFn other_rx_fn;
    void *other_rx_ctx;
    uint32_t other_rx_packets;
    uint32_t underrun_events;
    uint32_t max_in_flight;
    uint32_t done_token_floor;
} Tb376fcAudioSpfSession;

typedef struct Tb376fcAudioDspLimiter {
    bool muted;                /* Mandatory true on init! */
    bool ramp_down_to_mute;
    uint32_t target_gain_q15;  /* 0..32768 */
    uint32_t current_gain_q15;
    uint32_t ramp_frames;
    uint32_t ramp_step_q15;
    int32_t ceiling_s24;       /* <= 4194303 (-6.02 dBFS) */
    int32_t knee_s24;          /* 3145728 (-8.52 dBFS) */
    uint64_t frames_processed;
    uint64_t clipped_samples;
    int32_t peak_abs_s24;
} Tb376fcAudioDspLimiter;

typedef struct Tb376fcAudioToneGen {
    uint32_t phase_q16;        /* [23:16] = 0..255 cycle index, [15:0] = frac */
    uint32_t step_q16;
    int32_t amplitude_s24;     /* Clamped <= TB376FC_AUDIO_S24_CHIME_MINUS18DB */
    uint32_t total_frames;
    uint32_t rendered_frames;
    uint32_t fade_frames;
    bool two_note_chime;       /* First half 440 Hz (A4), second half 660 Hz (E5) */
} Tb376fcAudioToneGen;

typedef struct Tb376fcAudioPcmRing {
    uint8_t *buf;
    uint32_t capacity_frames;
    uint32_t frame_bytes;
    volatile uint32_t write_pos;
    volatile uint32_t read_pos;
    uint32_t underruns;
    uint32_t overruns;
    uint64_t anchor_ticks_19m2;
    uint64_t total_frames_rendered;
} Tb376fcAudioPcmRing;

typedef struct Tb376fcAudioEngineStatus {
    uint64_t sample_time;
    uint64_t host_time;
    uint32_t timestamp_seed;
    uint32_t client_input_pos;
    uint32_t client_output_pos;
    uint32_t engine_running;
} Tb376fcAudioEngineStatus;

/* Exact 40-byte 24A446 IOAudio2EngineStatus layout ([IOAudio2Device + 0x90], mapped on kind=0).
 * Matches HALS_IOA2Engine2::GetZeroTimeStamp (+0x00/+0x08/+0x10) and _WriteToStream_Write (+0x20). */
typedef struct Tb376fcAudioIoAudio2EngineStatus {
    uint64_t sample_time;      /* +0x00: monotonic frame count at ring wrap (0, 7680, 15360, ...) */
    uint64_t host_time;        /* +0x08: mach_absolute_time() at sample_time */
    uint64_t seed;             /* +0x10: discontinuity seed (incremented only on startIOEngine) */
    uint64_t input_position;   /* +0x18: client input sample cursor */
    uint64_t output_position;  /* +0x20: client output sample cursor (written by CoreAudio HAL) */
} Tb376fcAudioIoAudio2EngineStatus;

/* Optional external aw882xx_acf.bin fallback (weak 0 B default in Tb376fcAudioAcfBlob.c, strong via libtb376fc_external_blobs.a) */
extern const uint32_t tb376fc_audio_acf_bin_len;
extern const uint8_t tb376fc_audio_acf_bin[];

/* ========================================================================== */
/* 6. Pure-Core Testable API (ADSP PAS + Codec/SPF + DSP + Tone + Ring)       */
/* ========================================================================== */

bool tb376fc_audio_is_forbidden_pa(uint64_t pa, uint64_t size);
void tb376fc_audio_volatile_zero(void *dst_va, size_t bytes);
Tb376fcAudioMode tb376fc_audio_resolve_boot_mode(const char *boot_args);
bool tb376fc_audio_resolve_hw_mute(const char *boot_args);
bool tb376fc_audio_parse_u32_boot_arg(const char *boot_args, const char *key, uint32_t *out_val);

/* --- ADSP Dual-PAS Boot (dtb_pas=36 -> adsp_pas=1) + SMP2P + GLINK --- */
int tb376fc_audio_pas_load_segments_sparse(
    const Tb376fcIpc2PasImage *img,
    const void *mdt_buf,
    size_t mdt_len,
    Tb376fcIpc2ReadSegFn read_seg,
    void *read_seg_ctx,
    void *carveout_va,
    uint64_t carveout_pa,
    uint64_t carveout_size,
    Tb376fcAudioMapSegFn map_seg_fn,
    Tb376fcAudioUnmapSegFn unmap_seg_fn,
    void *map_seg_ctx,
    const Tb376fcIpc2MmioOps *ipc_mmio,
    uint32_t *out_loaded_segments,
    uint32_t *out_holes_skipped);
int tb376fc_audio_pas_boot_single(
    uint32_t pas_id,
    const char *fw_prefix, /* "adsp/adsp_dtb" or "adsp/adsp" */
    Tb376fcAudioFwReadFn fw_read,
    void *fw_read_ctx,
    void *mdt_buf,
    size_t mdt_cap,
    void *meta_va,
    uint64_t meta_pa,
    size_t meta_cap,
    void *carveout_va,
    uint64_t carveout_pa,
    uint64_t carveout_size,
    const Tb376fcIpc2MmioOps *ipc_mmio,
    const Tb376fcIpc2SmcOps *smc_ops,
    bool *out_retried_full_size,
    Tb376fcIpc2PasBootResult *out_res);

int tb376fc_audio_smp2p_init_out(
    void *smem_virt,
    size_t smem_bytes,
    const Tb376fcIpc2MmioOps *ipc_mmio);
int tb376fc_audio_smp2p_set_master_bits(
    void *smem_virt,
    size_t smem_bytes,
    const Tb376fcIpc2MmioOps *ipc_mmio,
    uint32_t set_mask,
    uint32_t clear_mask);
int tb376fc_audio_smp2p_poll_slave(
    void *smem_virt,
    size_t smem_bytes,
    const Tb376fcIpc2MmioOps *ipc_mmio,
    bool ack_ssr_restart,
    Tb376fcAudioSmp2pState *out_state);

int tb376fc_audio_stage_a1_bringup(
    const Tb376fcAudioStageA1Params *params,
    Tb376fcAudioStageA1Result *out_res);

/* --- LPI_TLMM + Quad AW882xx + ACF --- */
const Tb376fcAudioAwChannelSpec *tb376fc_audio_aw_channel_spec(uint32_t ch_idx);
uint8_t tb376fc_audio_aw_crc8(const uint8_t *data, size_t len);
uint16_t tb376fc_audio_aw_pct_to_vol_raw(uint32_t pct, uint16_t init_vol_raw);
uint32_t tb376fc_audio_aw_vol_raw_to_pct(uint16_t raw_atten, uint16_t init_vol_raw);

int tb376fc_audio_lpi_configure_quin_tdm(const Tb376fcAudioHwOps *ops, bool active);
int tb376fc_audio_lpi_check_quin_tdm_ro(const Tb376fcAudioHwOps *ops, bool *out_active);

int tb376fc_audio_aw_parse_acf(
    const void *buf,
    size_t len,
    uint16_t target_chip_id,
    Tb376fcAudioAcfImage *out_acf);
int tb376fc_audio_aw_load_acf(
    Tb376fcAudioFwReadFn fw_read,
    void *fw_read_ctx,
    void *scratch_buf,
    size_t scratch_cap,
    Tb376fcAudioAcfImage *out_acf,
    bool *out_used_ufs);
int tb376fc_audio_aw_init_from_acf(
    const Tb376fcAudioHwOps *ops,
    const Tb376fcAudioAcfImage *acf,
    bool pulse_reset,
    Tb376fcAudioAwState *out_state);
void tb376fc_audio_aw_set_hw_mute_lock(Tb376fcAudioAwState *state, bool locked);
int tb376fc_audio_aw_power_on_step(
    const Tb376fcAudioHwOps *ops,
    Tb376fcAudioAwState *state,
    uint32_t volume_pct,
    uint32_t *io_phase,
    uint32_t *io_poll_tries,
    uint32_t *out_wait_us);
int tb376fc_audio_aw_set_stream_active(
    const Tb376fcAudioHwOps *ops,
    Tb376fcAudioAwState *state,
    bool enable_stream,
    uint32_t volume_pct);
int tb376fc_audio_aw_set_mute(
    const Tb376fcAudioHwOps *ops,
    Tb376fcAudioAwState *state,
    bool mute);
int tb376fc_audio_aw_set_volume_pct(
    const Tb376fcAudioHwOps *ops,
    Tb376fcAudioAwState *state,
    uint32_t pct);
int tb376fc_audio_aw_read_reg16(
    const Tb376fcAudioHwOps *ops,
    uint32_t ch_idx,
    uint8_t reg,
    uint16_t *out_val);
int tb376fc_audio_aw_read_sysst(
    const Tb376fcAudioHwOps *ops,
    uint32_t ch_idx,
    uint16_t *out_sysst);

/* --- AudioReach GPR v0 & Real TLV SPF Graph Builders / Session --- */
int tb376fc_audio_gpr_encode(
    const Tb376fcAudioGprHdr *hdr,
    const void *payload,
    uint32_t payload_len,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_total);
int tb376fc_audio_gpr_decode(
    const void *pkt,
    size_t pkt_len,
    Tb376fcAudioGprHdr *out_hdr,
    const uint8_t **out_payload,
    uint32_t *out_payload_len);

int tb376fc_audio_spf_build_get_state(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len);
int tb376fc_audio_spf_parse_state_rsp(const void *pkt, size_t pkt_len, uint32_t *out_state);

int tb376fc_audio_spf_build_prm_lpass_core(
    uint32_t prm_port,
    uint32_t src_port,
    uint32_t token,
    bool enable,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len);
int tb376fc_audio_spf_build_prm_hw_core(
    uint32_t prm_port,
    uint32_t src_port,
    uint32_t token,
    uint32_t hw_core_id,
    bool enable,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len);
int tb376fc_audio_spf_build_prm_clk_req(
    uint32_t prm_port,
    uint32_t src_port,
    uint32_t token,
    uint32_t clk_id,
    uint32_t freq_hz,
    bool enable,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len);
int tb376fc_audio_spf_build_shmem_map_ex(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint64_t iova32,
    uint32_t shm_addr_msw,
    uint32_t size_bytes,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len);
int tb376fc_audio_spf_build_shmem_map(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint64_t iova32,
    uint32_t size_bytes,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len);
int tb376fc_audio_spf_parse_shmem_map_rsp(const void *pkt, size_t pkt_len, uint32_t *out_handle);
int tb376fc_audio_spf_build_shmem_unmap(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint32_t mem_map_handle,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len);

int tb376fc_audio_spf_build_graph_open_tlv(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len);
int tb376fc_audio_spf_build_tdm_set_cfg_tlv(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len);
int tb376fc_audio_spf_build_graph_cmd(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint32_t opcode,
    uint32_t subgraph_id,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len);
int tb376fc_audio_spf_build_wr_media_fmt(
    uint32_t src_port,
    uint32_t dst_ep_port,
    uint32_t token,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len);
int tb376fc_audio_spf_build_wr_shmem_v2(
    uint32_t src_port,
    uint32_t dst_ep_port,
    uint32_t token,
    uint32_t mem_map_handle,
    uint64_t buf_iova32,
    uint32_t buf_bytes,
    uint64_t ts_us,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len);
int tb376fc_audio_spf_parse_wr_done_v2(
    const void *pkt,
    size_t pkt_len,
    uint32_t *out_token,
    uint32_t *out_status);
int tb376fc_audio_spf_parse_basic_rsp(
    const void *pkt,
    size_t pkt_len,
    uint32_t *out_cmd_opcode,
    uint32_t *out_status);

int tb376fc_audio_spf_session_init(
    Tb376fcAudioSpfSession *sess,
    Tb376fcIpc2GlinkTransport *glink,
    const Tb376fcIpc2MmioOps *ipc_mmio,
    uint16_t gpr_lcid);
int tb376fc_audio_spf_session_map_dma(
    Tb376fcAudioSpfSession *sess,
    Tb376fcIpc2SmmuDomain *lpass_dom,
    const Tb376fcIpc2MmioOps *mmio_ops,
    uint64_t high_dram_pa,
    uint32_t dma_bytes);
int tb376fc_audio_spf_session_open_and_start(
    Tb376fcAudioSpfSession *sess,
    uint32_t max_polls,
    uint32_t poll_delay_us);
int tb376fc_audio_spf_session_submit_period(
    Tb376fcAudioSpfSession *sess,
    uint32_t offset_bytes,
    uint32_t period_bytes,
    uint64_t ts_us,
    uint32_t *out_token);
int tb376fc_audio_spf_session_poll_done(
    Tb376fcAudioSpfSession *sess,
    uint32_t *out_completed_delta);
int tb376fc_audio_spf_session_stop_and_close(
    Tb376fcAudioSpfSession *sess,
    Tb376fcIpc2SmmuDomain *lpass_dom,
    const Tb376fcIpc2MmioOps *mmio_ops,
    uint32_t max_polls,
    uint32_t poll_delay_us);

/* --- Watermark-Driven Pre-Fill DMA Pump Controller (0 Underruns under 12+ ms Jitter) --- */
uint32_t tb376fc_audio_pump_in_flight(const Tb376fcAudioSpfSession *sess);
int tb376fc_audio_pump_init(
    Tb376fcAudioPumpState *pump,
    uint32_t target_in_flight,
    uint32_t dma_slots,
    uint32_t period_frames);
int tb376fc_audio_pump_step(
    Tb376fcAudioPumpState *pump,
    Tb376fcAudioSpfSession *sess,
    void *dma_va,
    uint64_t dma_pa,
    Tb376fcAudioPumpRenderFn render_fn,
    void *render_ctx,
    int32_t *scratch_period_buf,
    uint32_t *out_submitted_now);

/* --- Integer Speaker Limiter, Safe -18 dBFS Chime & Ring/Clock --- */
int32_t tb376fc_audio_s24_to_q31(int32_t s24);
void tb376fc_audio_dsp_init(Tb376fcAudioDspLimiter *dsp, uint32_t ramp_frames);
void tb376fc_audio_dsp_set_mute(Tb376fcAudioDspLimiter *dsp, bool mute, bool immediate);
void tb376fc_audio_dsp_set_gain_q15(Tb376fcAudioDspLimiter *dsp, uint32_t gain_q15);
int32_t tb376fc_audio_dsp_limit_sample_s24(Tb376fcAudioDspLimiter *dsp, int32_t s24_in);
int tb376fc_audio_dsp_process_to_tdm32(
    Tb376fcAudioDspLimiter *dsp,
    const void *src_pcm,
    Tb376fcAudioPcmFormat src_fmt,
    int32_t *dst_tdm32,
    uint32_t frames);
int tb376fc_audio_apply_volume_control(
    bool engine_wanted,
    uint32_t volume_pct,
    bool muted,
    uint32_t *io_target_vol_pct,
    bool *io_target_muted,
    Tb376fcAudioDspLimiter *opt_dsp,
    const Tb376fcAudioHwOps *opt_hw_ops,
    Tb376fcAudioAwState *opt_aw_state,
    bool *io_stream_hw_on);

void tb376fc_audio_tone_init(
    Tb376fcAudioToneGen *gen,
    uint32_t freq_hz,
    int32_t amplitude_s24,
    uint32_t duration_ms,
    bool two_note_chime);
uint32_t tb376fc_audio_tone_render_tdm32(
    Tb376fcAudioToneGen *gen,
    Tb376fcAudioDspLimiter *dsp,
    int32_t *dst_tdm32,
    uint32_t max_frames);

uint64_t tb376fc_audio_clock_ticks_to_frames_48k(uint64_t delta_ticks_19m2);
uint64_t tb376fc_audio_clock_frames_to_ticks_48k(uint64_t frames_48k);
uint64_t tb376fc_audio_clock_ticks_to_us(uint64_t ticks_19m2);

int tb376fc_audio_ring_init(
    Tb376fcAudioPcmRing *ring,
    uint8_t *buf,
    uint32_t capacity_frames,
    uint32_t frame_bytes);
uint32_t tb376fc_audio_ring_avail_read(const Tb376fcAudioPcmRing *ring);
uint32_t tb376fc_audio_ring_avail_write(const Tb376fcAudioPcmRing *ring);
uint32_t tb376fc_audio_ring_write_frames(Tb376fcAudioPcmRing *ring, const void *src, uint32_t frames);
uint32_t tb376fc_audio_ring_read_frames(Tb376fcAudioPcmRing *ring, void *dst, uint32_t frames);
void tb376fc_audio_update_engine_status(
    const Tb376fcAudioPcmRing *ring,
    uint64_t now_ticks_19m2,
    uint32_t seed,
    bool running,
    Tb376fcAudioEngineStatus *out_status);

/* --- Integer Logarithmic Volume LUT, Zero-TS & Erase-Behind Ring Consumer --- */
uint32_t tb376fc_audio_vol_pct_to_q15(uint32_t vol_pct, uint32_t cap_db);
void tb376fc_audio_zero_ts_reset(
    volatile Tb376fcAudioIoAudio2EngineStatus *st,
    uint64_t anchor_host_time,
    uint64_t seed);
bool tb376fc_audio_zero_ts_advance(
    volatile Tb376fcAudioIoAudio2EngineStatus *st,
    uint64_t hw_played_frames,
    uint64_t now_host_time,
    uint64_t io_buf_frames,
    uint64_t seed,
    uint64_t *io_last_wrap_index);
bool tb376fc_audio_zero_ts_advance_pll(
    volatile Tb376fcAudioIoAudio2EngineStatus *st,
    uint64_t hw_played_frames,
    uint64_t now_host_time,
    uint64_t io_buf_frames,
    uint64_t seed,
    uint64_t *io_anchor_host_time,
    uint64_t *io_last_host_time,
    uint64_t *io_last_wrap_index);
uint32_t tb376fc_audio_ioa2_consume_period(
    uint8_t *ring_buf,
    uint32_t cap_frames,
    uint32_t frame_bytes,
    uint64_t *io_hw_cursor,
    void *dst_pcm,
    uint32_t period_frames,
    uint64_t *io_nonzero_frames);
int tb376fc_audio_apply_volume_control_log(
    bool engine_wanted,
    uint32_t volume_pct,
    bool muted,
    uint32_t cap_db,
    uint32_t *io_target_vol_pct,
    bool *io_target_muted,
    uint32_t *io_target_gain_q15,
    Tb376fcAudioDspLimiter *opt_dsp);

int tb376fc_audio_ro_probe_core(
    const Tb376fcAudioHwOps *hw_ops,
    const Tb376fcIpc2MmioOps *ipc_mmio,
    const void *smem_virt,
    size_t smem_bytes,
    Tb376fcAudioRoProbe *out_probe);

/* ========================================================================== */
/* 7. XNU Kernel Runtime Entrypoints & Live Telemetry Symbols                 */
/* ========================================================================== */

extern volatile int tb376fc_audio_status;
extern volatile uint32_t tb376fc_audio_mode;
extern volatile uint32_t tb376fc_audio_stage;
extern volatile uint32_t tb376fc_audio_aw_mask;
extern volatile uint32_t tb376fc_audio_spf_state;
extern volatile uint32_t tb376fc_audio_ioaudio2_registered;
extern volatile uint32_t tb376fc_audio_smmu_faults;
extern volatile uint32_t tb376fc_audio_blocked_writes;
extern volatile uint32_t tb376fc_audio_hw_mute;
extern volatile uint64_t tb376fc_audio_frames_tx;

int tb376fc_audio_probe(void);
int tb376fc_audio_start(void);
int tb376fc_audio_stop(void);
int tb376fc_audio_play_chime(uint32_t duration_ms);
bool tb376fc_audio_is_active(void);
bool tb376fc_audio_ensure_ioaudio2_registered(void);

/* Internal device <-> runtime pump hooks (used by Tb376fcAudio2Device) */
void tb376fc_audio_runtime_attach_ring(
    Tb376fcAudioPcmRing *ring,
    Tb376fcAudioDspLimiter *limiter,
    Tb376fcAudioPcmFormat stream_fmt);
void tb376fc_audio_runtime_attach_status(
    volatile Tb376fcAudioIoAudio2EngineStatus *status_buf,
    uint64_t *io_nonzero_frames);
uint32_t tb376fc_audio_runtime_get_cap_db(void);
bool tb376fc_audio_runtime_is_hw_muted(void);
void tb376fc_audio_runtime_set_seed(uint64_t seed);
void tb376fc_audio_runtime_set_anchor(uint64_t seed, uint64_t anchor_host_time);
int tb376fc_audio_runtime_notify_engine(bool running, uint32_t volume_pct, bool muted);

/* Shared ADSP GLINK Multiplexer Bridge (for SmartBattery "PMIC_RTR_ADSP_APPS" coexistence) */
bool tb376fc_audio_glink_is_ready(void);
int tb376fc_audio_glink_open_channel(const char *name, uint16_t *out_lcid);
int tb376fc_audio_glink_send(uint16_t lcid, const void *payload, uint32_t payload_len);
int tb376fc_audio_glink_recv(
    uint16_t lcid,
    void *out_buf,
    uint32_t out_cap,
    uint32_t *out_len);

/* Non-Destructive Per-Channel/Per-Owner GLINK Mux + GPR TX (0x2002) + LPASS SMMU DMA Bridge */
#define TB376FC_AUDIO_GPR_PORT_TX_CLIENT    UINT32_C(0x00002002)
#define TB376FC_AUDIO_GPR_TX_SENTINEL_LCID  UINT16_C(0xFFFF)
#define TB376FC_AUDIO_PMIC_OWNER_UCSI       UINT32_C(0x0000800B)
#define TB376FC_AUDIO_PMIC_OWNER_ALTMODE    UINT32_C(0x0000800C)

bool tb376fc_audio_mux_is_ready(void);
int tb376fc_audio_mux_glink_open(const char *channel_name, uint32_t owner_filter, uint16_t *out_lcid);
int tb376fc_audio_mux_glink_send(uint16_t lcid, const void *payload, uint32_t payload_len);
int tb376fc_audio_mux_glink_recv(
    uint16_t lcid,
    uint32_t owner_filter,
    void *out_buf,
    uint32_t out_cap,
    uint32_t *out_len);
int tb376fc_audio_gpr_tx_send(const void *gpr_pkt, uint32_t pkt_len);
int tb376fc_audio_gpr_tx_recv(void *out_buf, uint32_t out_cap, uint32_t *out_len);
int tb376fc_audio_lpass_smmu_map_dma(uint64_t pa, uint32_t bytes, uint32_t *out_iova);
int tb376fc_audio_lpass_smmu_unmap_dma(uint32_t iova, uint32_t bytes);

/* Event-driven Wi-Fi WLFW bringup stagger helper (bounded by delayMs cap + safe post-Wi-Fi settle) */
#define TB376FC_AUDIO_WIFI_STAGGER_POLL_MS   UINT32_C(50)
#define TB376FC_AUDIO_WIFI_STAGGER_SETTLE_MS UINT32_C(250)

typedef struct Tb376fcAudioWifiStaggerState {
    uint32_t rem_delay_ms;
    uint32_t settle_rem_ms;
    uint32_t slept_ms;
    bool     wifi_coex;
    bool     settle_armed;
} Tb376fcAudioWifiStaggerState;

static inline void tb376fc_audio_wifi_stagger_init(
    Tb376fcAudioWifiStaggerState *st,
    bool wifi_coex,
    uint32_t rem_delay_ms) {
    if (!st) return;
    st->rem_delay_ms = rem_delay_ms;
    st->settle_rem_ms = 0u;
    st->slept_ms = 0u;
    st->wifi_coex = wifi_coex;
    st->settle_armed = false;
}

static inline uint32_t tb376fc_audio_wifi_stagger_next_sleep_ms(
    Tb376fcAudioWifiStaggerState *st,
    bool wifi_stage1_done) {
    if (!st || st->rem_delay_ms == 0u) {
        return 0u;
    }
    if (st->wifi_coex && wifi_stage1_done && !st->settle_armed) {
        st->settle_armed = true;
        st->settle_rem_ms = (st->rem_delay_ms < TB376FC_AUDIO_WIFI_STAGGER_SETTLE_MS)
            ? st->rem_delay_ms
            : TB376FC_AUDIO_WIFI_STAGGER_SETTLE_MS;
    }
    uint32_t step = 0u;
    if (st->settle_armed) {
        if (st->settle_rem_ms == 0u) {
            return 0u;
        }
        step = (st->settle_rem_ms < TB376FC_AUDIO_WIFI_STAGGER_POLL_MS)
            ? st->settle_rem_ms
            : TB376FC_AUDIO_WIFI_STAGGER_POLL_MS;
        st->settle_rem_ms -= step;
    } else {
        step = (st->rem_delay_ms < TB376FC_AUDIO_WIFI_STAGGER_POLL_MS)
            ? st->rem_delay_ms
            : TB376FC_AUDIO_WIFI_STAGGER_POLL_MS;
    }
    st->rem_delay_ms = (st->rem_delay_ms > step) ? (st->rem_delay_ms - step) : 0u;
    st->slept_ms += step;
    return step;
}

/*
 * Explicit hardware settle after Stage-A1 ADSP GLINK open (before firing the
 * first APM_CMD_GET_SPF_STATE packet) plus bounded retry policy so an early
 * pre-registration GPR drop (-7 timeout) retries cleanly instead of falling
 * back permanently to no-PAS mode.
 */
#define TB376FC_AUDIO_ADSP_GPR_SETTLE_MS         UINT32_C(250)
#define TB376FC_AUDIO_SPF_GET_STATE_MAX_RETRIES  UINT32_C(8)
#define TB376FC_AUDIO_SPF_GET_STATE_EARLY_POLLS  UINT32_C(250)

static inline uint32_t tb376fc_audio_spf_get_state_probe_polls(
    uint32_t max_polls,
    uint32_t retry,
    uint32_t max_retries) {
    if (max_polls == 0u) return 0u;
    if (retry + 1u < max_retries && max_polls > TB376FC_AUDIO_SPF_GET_STATE_EARLY_POLLS) {
        return TB376FC_AUDIO_SPF_GET_STATE_EARLY_POLLS;
    }
    return max_polls;
}

static inline bool tb376fc_audio_spf_get_state_should_retry(
    int rc,
    uint32_t spf_state_val,
    uint32_t retry,
    uint32_t max_retries) {
    if (retry + 1u >= max_retries) {
        return false;
    }
    if (rc == TB376FC_AUDIO_ERR_SPF_STATE && spf_state_val == 0u) {
        return true;
    }
    if (rc == TB376FC_AUDIO_ERR_TIMEOUT) {
        return true;
    }
    return false;
}

#define TB376FC_AUDIO_SPF_RESUME_MAX_RETRIES     UINT32_C(2)

static inline bool tb376fc_audio_spf_can_unmute_amps(
    int resume_rc,
    Tb376fcAudioSpfState spf_state,
    uint32_t graph_quiesced,
    bool hw_muted) {
    if (hw_muted) {
        return false;
    }
    if (resume_rc != TB376FC_AUDIO_OK) {
        return false;
    }
    if (spf_state != TB376FC_AUDIO_SPF_STARTED) {
        return false;
    }
    if (graph_quiesced != 0u) {
        return false;
    }
    return true;
}

static inline bool tb376fc_audio_idle_needs_aw_mute(
    bool no_pas_fallback,
    bool hw_muted,
    bool stream_hw_on,
    bool aw_powered_on) {
    return !no_pas_fallback && !hw_muted && (stream_hw_on || aw_powered_on);
}

static inline bool tb376fc_audio_idle_needs_spf_quiesce(
    bool no_pas_fallback,
    bool spf_quiesce_enabled,
    Tb376fcAudioSpfState spf_state,
    uint32_t graph_quiesced,
    bool already_attempted) {
    return !no_pas_fallback && spf_quiesce_enabled && !already_attempted &&
           (spf_state == TB376FC_AUDIO_SPF_STARTED) &&
           (graph_quiesced == 0u);
}

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_AUDIO_H */
