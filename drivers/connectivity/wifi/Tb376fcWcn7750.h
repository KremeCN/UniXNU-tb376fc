/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC)
 * SoC: Qualcomm SM8735P / qcom,tuna (TUNAP) | Target OS: iPadOS 27.0.1 (24A446, xnu-12377.121.6)
 *
 * Track P1-WiFi (P7 Live Hardware Sprint):
 *   Qualcomm WCN7750 ("Orne") Integrated SNOC ICNSS2 + WPSS PAS + CB10 SMMU +
 *   QRTR/GLINK QMI WLFW (0x45) + CE/SRNG/HTC/WMI Live 2.4G/5G Wi-Fi AP Scan +
 *   BSD en1 / WPA2-PSK / WPA3-SAE Association Readiness.
 *
 * Dual C11 / C++17 clean header. Strictly general-regs-only (0 FP/SIMD, 0 __mod_init_func).
 */
#ifndef TB376FC_WCN7750_H
#define TB376FC_WCN7750_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "Tb376fcQcomIpcSmmu.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================== */
/* 1. Verified SM8735 / WCN7750 ("Orne") Silicon Constants          */
/* ========================================================================== */

/* Forbidden PA windows (Silicon Iron Laws — NEVER read/write/DMA-map!) */
#define TB376FC_WIFI_FORBID_TLMM_TILE_START   UINT64_C(0x000000000f000000)
#define TB376FC_WIFI_FORBID_TLMM_TILE_END     UINT64_C(0x000000000f100000)
#define TB376FC_WIFI_FORBID_DISP_RDUMP_START  UINT64_C(0x00000000fc800000)
#define TB376FC_WIFI_FORBID_DISP_RDUMP_END    UINT64_C(0x00000000ff400000)
#define TB376FC_WIFI_FORBID_GPU_POOL0_START   UINT64_C(0x00000000a8000000)
#define TB376FC_WIFI_FORBID_GPU_POOL0_END     UINT64_C(0x00000000b8000000)
#define TB376FC_WIFI_FORBID_GPU_POOL1_START   UINT64_C(0x00000000dc000000)
#define TB376FC_WIFI_FORBID_GPU_POOL1_END     UINT64_C(0x00000000f3000000)
#define TB376FC_WIFI_FORBID_HIGH_TZ_START     UINT64_C(0x00000009f4110000)
#define TB376FC_WIFI_FORBID_HIGH_TZ_END       UINT64_C(0x0000000a00000000)

/* Safe per-GPIO TLMM aperture (verified rc=0 on silicon in boot-47) */
#define TB376FC_WIFI_TLMM_GPIO_BASE           UINT64_C(0x000000000f100000)
#define TB376FC_WIFI_TLMM_GPIO_SIZE           UINT64_C(0x0000000000100000)
#define TB376FC_WIFI_TLMM_GPIO_STRIDE         UINT32_C(0x00001000)
#define TB376FC_WIFI_TLMM_REG_CFG             UINT32_C(0x00000000)
#define TB376FC_WIFI_TLMM_REG_IN_OUT          UINT32_C(0x00000004)
#define TB376FC_WIFI_GPIO_WLAN_EN             UINT32_C(35)
#define TB376FC_WIFI_GPIO_DEV_SOL             UINT32_C(32)
#define TB376FC_WIFI_GPIO_SW_CTRL             UINT32_C(80)
#define TB376FC_WIFI_GPIO_HOST_SOL            UINT32_C(132)

/* Carveouts & MMIO apertures verified in running.dtb + debugfs-p3-extra.txt */
#define TB376FC_WIFI_WPSS_PAS_ID              UINT32_C(6)
#define TB376FC_WIFI_WPSS_CARVEOUT_PA         UINT64_C(0x0000000097000000)
#define TB376FC_WIFI_WPSS_CARVEOUT_SIZE       UINT64_C(0x0000000001900000) /* 25 MiB */
#define TB376FC_WIFI_WLAN_MSA_PA              UINT64_C(0x00000000a6400000)
#define TB376FC_WIFI_WLAN_MSA_SIZE            UINT64_C(0x0000000000c00000) /* 12 MiB */
#define TB376FC_WIFI_NON_SEC_BAR_PA           UINT64_C(0x0000000041e00000)
#define TB376FC_WIFI_NON_SEC_BAR_SIZE         UINT64_C(0x0000000002000000) /* 32 MiB (CE @ +0x01b80000) */
#define TB376FC_WIFI_MSI_DOORBELL_PA          UINT64_C(0x0000000017110040)
#define TB376FC_WIFI_MSI_PAGE_PA              UINT64_C(0x0000000017110000)
#define TB376FC_WIFI_MSI_IOVA_IPA             UINT64_C(0x00000000c0000000)
#define TB376FC_WIFI_MSI_IOVA_IPA_SIZE        UINT64_C(0x0000000000010000)
#define TB376FC_WIFI_MSI_DOORBELL_IOVA        UINT64_C(0x00000000c0000040)
#define TB376FC_WIFI_MSI_BASE_DATA            UINT32_C(800)
#define TB376FC_WIFI_MSI_TOTAL_VECTORS        UINT32_C(28)

/* SMMU apps_smmu@15000000 CB10 (pcie_qtb@16cd000) layout */
#define TB376FC_WIFI_SMMU_BANK_CB10           UINT32_C(10)
#define TB376FC_WIFI_SMMU_SID_WCN7750         UINT32_C(0x1400)
#define TB376FC_WIFI_SMMU_MASK_WCN7750        UINT32_C(0x0001)
#define TB376FC_WIFI_SMMU_SID_DIRECT_LINK     UINT32_C(0x100f)
#define TB376FC_WIFI_SMMU_MASK_DIRECT_LINK    UINT32_C(0x0000)
#define TB376FC_WIFI_IOVA_START               UINT64_C(0x00000000b0000000)
#define TB376FC_WIFI_IOVA_END                 UINT64_C(0x00000000c0010000)
#define TB376FC_WIFI_IOVA_ADVERTISED_SPAN     UINT64_C(0x0000000050000000) /* 0xb0000000..0x100000000 */
#define TB376FC_WIFI_IOVA_PHY_UCODE           UINT64_C(0x00000000b0080000)
#define TB376FC_WIFI_IOVA_AUX_UCODE           UINT64_C(0x00000000b00d0000)
#define TB376FC_WIFI_IOVA_CE_RING_NC          UINT64_C(0x00000000b0180000) /* 64 KiB NC SRNG rings+shadow */
#define TB376FC_WIFI_IOVA_CE_POOL             UINT64_C(0x00000000b0200000)
#define TB376FC_WIFI_IOVA_HOST_MEM_POOL       UINT64_C(0x00000000b0800000)

/* WPSS SMP2P verified in smp2p.ko + running.dtb: qcom,smem = <0x269 0x268> */
#define TB376FC_WIFI_SMP2P_WPSS_IN_ITEM       UINT16_C(617) /* 0x269 WPSS -> APPS */
#define TB376FC_WIFI_SMP2P_WPSS_OUT_ITEM      UINT16_C(616) /* 0x268 APPS -> WPSS */
#define TB376FC_WIFI_SMP2P_SLAVE_FATAL_BIT    UINT32_C(0)
#define TB376FC_WIFI_SMP2P_SLAVE_READY_BIT    UINT32_C(1)
#define TB376FC_WIFI_SMP2P_SLAVE_HANDOVER_BIT UINT32_C(2)
#define TB376FC_WIFI_SMP2P_SOC_WAKE_CMD_WAKE  UINT16_C(4)
#define TB376FC_WIFI_SMP2P_SOC_WAKE_CMD_REL   UINT16_C(5)

/* AOP QMP mailbox (0x0c300000) + APPS_RSC (0x17a20000) CPR/VRM constants */
#define TB376FC_WIFI_AOP_QMP_PA               UINT64_C(0x000000000c300000)
#define TB376FC_WIFI_AOP_QMP_SIZE             UINT64_C(0x0000000000100000)
#define TB376FC_WIFI_CPR_OL_S3B_MV            UINT32_C(934)

/* Target identity verified on TB376FC */
#define TB376FC_WIFI_CHIP_ID_ORNE             UINT32_C(0x00000021)
#define TB376FC_WIFI_CHIP_FAMILY_ORNE         UINT32_C(0x00000004)
#define TB376FC_WIFI_BOARD_ID_DEFAULT         UINT32_C(0x000000ff)
#define TB376FC_WIFI_SOC_INFO_ORNE            UINT32_C(0x40262100)
#define TB376FC_WIFI_DEVICE_ID_WCN7750        UINT32_C(0x00007750)

/* ========================================================================== */
/* 2. Exact QMI WLFW (0x45, v1, inst 0) IDs from icnss2.ko / wlan_fw_service  */
/* ========================================================================== */

#define TB376FC_WIFI_QMI_SVC_WLFW             UINT32_C(0x0045)
#define TB376FC_WIFI_QMI_VER_WLFW             UINT32_C(1)
#define TB376FC_WIFI_QMI_INS_WLFW_7750        UINT32_C(0)
#define TB376FC_WIFI_WLFW_CLIENT_ID_LENK      UINT32_C(0x4b4e454c) /* "LENK" */

/* QMI message types */
#define TB376FC_WIFI_QMI_TYPE_REQ             UINT8_C(0x00)
#define TB376FC_WIFI_QMI_TYPE_RESP            UINT8_C(0x02)
#define TB376FC_WIFI_QMI_TYPE_IND             UINT8_C(0x04)

/* Exact WLFW request/response message IDs (verified from icnss2.ko qmi_send_request w3) */
#define TB376FC_WIFI_WLFW_IND_REGISTER_REQ            UINT16_C(0x0020)
#define TB376FC_WIFI_WLFW_FW_READY_IND                UINT16_C(0x0021)
#define TB376FC_WIFI_WLFW_WLAN_MODE_REQ               UINT16_C(0x0022)
#define TB376FC_WIFI_WLFW_WLAN_CFG_REQ                UINT16_C(0x0023)
#define TB376FC_WIFI_WLFW_CAP_REQ                     UINT16_C(0x0024)
#define TB376FC_WIFI_WLFW_BDF_DOWNLOAD_REQ            UINT16_C(0x0025)
#define TB376FC_WIFI_WLFW_CAL_REPORT_REQ              UINT16_C(0x0026)
#define TB376FC_WIFI_WLFW_MSA_READY_IND               UINT16_C(0x002b)
#define TB376FC_WIFI_WLFW_PIN_CONNECT_RESULT_IND      UINT16_C(0x002c)
#define TB376FC_WIFI_WLFW_MSA_INFO_REQ                UINT16_C(0x002d)
#define TB376FC_WIFI_WLFW_MSA_READY_REQ               UINT16_C(0x002e)
#define TB376FC_WIFI_WLFW_INI_REQ                     UINT16_C(0x002f)
#define TB376FC_WIFI_WLFW_VBATT_REQ                   UINT16_C(0x0032)
#define TB376FC_WIFI_WLFW_MAC_ADDR_REQ                UINT16_C(0x0033)
#define TB376FC_WIFI_WLFW_HOST_CAP_REQ                UINT16_C(0x0034)
#define TB376FC_WIFI_WLFW_FW_INIT_DONE_IND            UINT16_C(0x0038)
#define TB376FC_WIFI_WLFW_REJUVENATE_IND              UINT16_C(0x0039)
#define TB376FC_WIFI_WLFW_REJUVENATE_ACK_REQ          UINT16_C(0x003a)
#define TB376FC_WIFI_WLFW_DYNAMIC_FEATURE_MASK_REQ    UINT16_C(0x003b)
#define TB376FC_WIFI_WLFW_M3_INFO_REQ                 UINT16_C(0x003c) /* phy_ucode.elf */
#define TB376FC_WIFI_WLFW_CAL_DONE_IND                UINT16_C(0x003e)
#define TB376FC_WIFI_WLFW_QDSS_TRACE_REQ_MEM_IND      UINT16_C(0x003f)
#define TB376FC_WIFI_WLFW_QDSS_TRACE_MEM_INFO_REQ     UINT16_C(0x0040)
#define TB376FC_WIFI_WLFW_QDSS_TRACE_SAVE_IND         UINT16_C(0x0041)
#define TB376FC_WIFI_WLFW_QDSS_TRACE_CONFIG_DNLD_REQ  UINT16_C(0x0044)
#define TB376FC_WIFI_WLFW_QDSS_TRACE_MODE_REQ         UINT16_C(0x0045)
#define TB376FC_WIFI_WLFW_DEVICE_INFO_REQ             UINT16_C(0x004c)
#define TB376FC_WIFI_WLFW_SOC_WAKE_REQ                UINT16_C(0x004f)
#define TB376FC_WIFI_WLFW_POWER_SAVE_REQ              UINT16_C(0x0050)
#define TB376FC_WIFI_WLFW_SUBSYS_RESTART_LEVEL_REQ    UINT16_C(0x0055)
#define TB376FC_WIFI_WLFW_WLAN_HW_INIT_CFG_REQ        UINT16_C(0x0058)
#define TB376FC_WIFI_WLFW_AUX_UC_INFO_REQ             UINT16_C(0x005a) /* aux_ucode.elf */

/* WLFW mode enum (wlfw_driver_mode_enum_v01) */
#define TB376FC_WIFI_WLFW_MODE_MISSION        UINT32_C(0)
#define TB376FC_WIFI_WLFW_MODE_FTM            UINT32_C(1)
#define TB376FC_WIFI_WLFW_MODE_EPPING         UINT32_C(2)
#define TB376FC_WIFI_WLFW_MODE_OFF            UINT32_C(4)
#define TB376FC_WIFI_WLFW_MODE_CALIBRATION    UINT32_C(7) /* COLD_BOOT_CALIBRATION */

/* BDF file types (icnss_wlfw_bdf_dnld_send_sync) */
#define TB376FC_WIFI_BDF_TYPE_BIN             UINT8_C(0)
#define TB376FC_WIFI_BDF_TYPE_ELF             UINT8_C(1)
#define TB376FC_WIFI_BDF_TYPE_REGDB           UINT8_C(4)
#define TB376FC_WIFI_BDF_MAX_CHUNK            UINT32_C(4096) /* <= 6144 QMI max */

/* QRTR control packet types (port 0xfffffffe = -2) */
#define TB376FC_WIFI_QRTR_PORT_CTRL           UINT32_C(0xfffffffe)
#define TB376FC_WIFI_QRTR_CMD_HELLO           UINT32_C(0x00000002)
#define TB376FC_WIFI_QRTR_CMD_BYE             UINT32_C(0x00000003)
#define TB376FC_WIFI_QRTR_CMD_NEW_SERVER      UINT32_C(0x00000004)
#define TB376FC_WIFI_QRTR_CMD_DEL_SERVER      UINT32_C(0x00000005)
#define TB376FC_WIFI_QRTR_CMD_DEL_CLIENT      UINT32_C(0x00000006)
#define TB376FC_WIFI_QRTR_CMD_RESUME_TX       UINT32_C(0x00000007)
#define TB376FC_WIFI_QRTR_CMD_NEW_LOOKUP      UINT32_C(0x0000000a)

/* ========================================================================== */
/* 3. Exact WCN7750 CE / HAL SRNG / HTC / WMI Constants (qca_cld3_wcn7750.ko) */
/* ========================================================================== */

/* Non-Secured BAR (0x41e00000) CE SRNG register base offsets (hw_srng_table_7750) */
#define TB376FC_WIFI_CE_COUNT                 UINT32_C(9)
#define TB376FC_WIFI_CE_REG_STRIDE            UINT32_C(0x00002000)
#define TB376FC_WIFI_CE0_SRC_BASE_OFF         UINT32_C(0x01b80000)
#define TB376FC_WIFI_CE0_SRC_HP_OFF           UINT32_C(0x01b80400)
#define TB376FC_WIFI_CE0_DST_BASE_OFF         UINT32_C(0x01b81000)
#define TB376FC_WIFI_CE0_DST_HP_OFF           UINT32_C(0x01b81400)
#define TB376FC_WIFI_CE0_DST_STATUS_BASE_OFF  UINT32_C(0x01b81058)
#define TB376FC_WIFI_CE0_DST_STATUS_HP_OFF    UINT32_C(0x01b81408)
#define TB376FC_WIFI_CE_DST_STATUS_RING_ID0   UINT32_C(0x64) /* hw_srng_table_7750 +0x164 */

/* Static BAR register windowing (qca_cld3_wcn7750.ko: hal_attach + hal_get_window_address_7750) */
#define TB376FC_WIFI_BAR_WIN_UMAC_OFF         UINT32_C(0x00080000) /* window 0x14: 0x00a0xxxx */
#define TB376FC_WIFI_BAR_WIN_CE_OFF           UINT32_C(0x00100000) /* window 0x37: 0x01b8xxxx */
#define TB376FC_WIFI_BAR_WIN_AUX_OFF          UINT32_C(0x00180000) /* window 0x02: 0x0010xxxx */
#define TB376FC_WIFI_BAR_REMAP_REG            UINT32_C(0x00003278) /* dyn window fallback */

/* SRNG per-ring relative offsets (exact hal_wcn7750_attach @ 0x4022c4..0x40233c) */
#define TB376FC_WIFI_SRNG_REG_BASE_LSB        UINT32_C(0x00)
#define TB376FC_WIFI_SRNG_REG_BASE_MSB        UINT32_C(0x04)
#define TB376FC_WIFI_SRNG_REG_ID              UINT32_C(0x08)
#define TB376FC_WIFI_SRNG_REG_MISC            UINT32_C(0x10)
/* DST rings (CE_DST_STATUS): HW writes HP to +0x14/+0x18; SRC rings (CE_SRC/CE_DST): HW writes TP to +0x1c/+0x20 */
#define TB376FC_WIFI_SRNG_DST_HP_ADDR_LSB     UINT32_C(0x14)
#define TB376FC_WIFI_SRNG_DST_HP_ADDR_MSB     UINT32_C(0x18)
#define TB376FC_WIFI_SRNG_SRC_TP_ADDR_LSB     UINT32_C(0x1c)
#define TB376FC_WIFI_SRNG_SRC_TP_ADDR_MSB     UINT32_C(0x20)
#define TB376FC_WIFI_SRNG_DST_TP_ADDR_LSB     TB376FC_WIFI_SRNG_DST_HP_ADDR_LSB
#define TB376FC_WIFI_SRNG_DST_TP_ADDR_MSB     TB376FC_WIFI_SRNG_DST_HP_ADDR_MSB
#define TB376FC_WIFI_SRNG_SRC_HP_ADDR_LSB     TB376FC_WIFI_SRNG_SRC_TP_ADDR_LSB
#define TB376FC_WIFI_SRNG_SRC_HP_ADDR_MSB     TB376FC_WIFI_SRNG_SRC_TP_ADDR_MSB
#define TB376FC_WIFI_SRNG_DST_PROD_INT_SETUP  UINT32_C(0x24)
#define TB376FC_WIFI_SRNG_SRC_CONS_INT_IX0    UINT32_C(0x30)
#define TB376FC_WIFI_SRNG_SRC_CONS_INT_IX1    UINT32_C(0x34)
#define TB376FC_WIFI_SRNG_REG_MSI1_BASE_LSB   UINT32_C(0x48)
#define TB376FC_WIFI_SRNG_REG_MSI1_BASE_MSB   UINT32_C(0x4c)
#define TB376FC_WIFI_SRNG_REG_MSI1_DATA       UINT32_C(0x50)
#define TB376FC_WIFI_CE_DST_MAX_LEN_OFF       UINT32_C(0xb0) /* hal_srng_setup_idx@0x3fb070: dBase+0xB0[15:0] */
#define TB376FC_WIFI_SRNG_PTR_HP              UINT32_C(0x00)
#define TB376FC_WIFI_SRNG_PTR_TP              UINT32_C(0x04)

/* Copy Engine pipe assignments (target_service_to_ce_map_wcn7750) */
#define TB376FC_WIFI_CE_HTC_CTRL_TX           UINT32_C(0) /* 16 entries, 2048B */
#define TB376FC_WIFI_CE_HTC_HTT_RX            UINT32_C(1) /* 512 entries, 2048B */
#define TB376FC_WIFI_CE_WMI_EVT_RX            UINT32_C(2) /* 256 entries, 3520B */
#define TB376FC_WIFI_CE_WMI_CMD_TX            UINT32_C(3) /* 32 entries, 3520B */
#define TB376FC_WIFI_CE_HTT_DATA_TX           UINT32_C(4) /* 256 entries, 256B */
#define TB376FC_WIFI_CE_PKTLOG_RX             UINT32_C(7) /* 32 entries, 2048B */

/* HTC message & service IDs */
#define TB376FC_WIFI_HTC_HDR_LEN              UINT32_C(8)
#define TB376FC_WIFI_HTC_EP_CTRL              UINT8_C(0)
#define TB376FC_WIFI_HTC_MSG_READY            UINT16_C(0x0001)
#define TB376FC_WIFI_HTC_MSG_CONNECT_SVC      UINT16_C(0x0002)
#define TB376FC_WIFI_HTC_MSG_CONNECT_RESP     UINT16_C(0x0003)
#define TB376FC_WIFI_HTC_MSG_SETUP_COMPLETE   UINT16_C(0x0004)
#define TB376FC_WIFI_HTC_MSG_SETUP_COMP_EX    UINT16_C(0x0005)
#define TB376FC_WIFI_HTC_MSG_READY_EXT        UINT16_C(0x0006)
#define TB376FC_WIFI_HTC_SVC_RSVD_CTRL        UINT16_C(0x0001)
#define TB376FC_WIFI_HTC_SVC_WMI_CONTROL      UINT16_C(0x0100)
#define TB376FC_WIFI_HTC_SVC_WMI_DIAG         UINT16_C(0x0107)
#define TB376FC_WIFI_HTC_SVC_HTT_DATA         UINT16_C(0x0300)
#define TB376FC_WIFI_HTC_CONN_FLAG_NO_CRED_FC UINT8_C(0x08) /* htt_soc_initialize @ 0x886c */
#define TB376FC_WIFI_HTC_FLAG_NEED_CRED_UPD   UINT8_C(0x01) /* HTC_FLAGS_NEED_CREDIT_UPDATE */

/* WMI Unified TLV tags & Command/Event IDs (verified in qca_cld3_wcn7750.ko) */
#define TB376FC_WIFI_WMI_TLV_HDR(tag, len) \
    ((((uint32_t)(tag) & 0xffffu) << 16) | ((uint32_t)(len) & 0xffffu))
#define TB376FC_WIFI_WMI_TLV_TAG(hdr)         (((uint32_t)(hdr) >> 16) & 0xffffu)
#define TB376FC_WIFI_WMI_TLV_LEN(hdr)         ((uint32_t)(hdr) & 0xffffu)

#define TB376FC_WIFI_WMI_TAG_ARRAY_UINT32     UINT16_C(0x0010)
#define TB376FC_WIFI_WMI_TAG_ARRAY_BYTE       UINT16_C(0x0011)
#define TB376FC_WIFI_WMI_TAG_ARRAY_STRUCT     UINT16_C(0x0012)
#define TB376FC_WIFI_WMI_TAG_ARRAY_FIXED_STR  UINT16_C(0x0013)
#define TB376FC_WIFI_WMI_TAG_SERVICE_READY    UINT16_C(0x0021)
#define TB376FC_WIFI_WMI_TAG_READY_EVENT      UINT16_C(0x0023)
#define TB376FC_WIFI_WMI_TAG_SCAN_EVENT       UINT16_C(0x0024) /* evt_attr_list[0x003001]: tag=0x024 sz=0x24 */
#define TB376FC_WIFI_WMI_TAG_MGMT_RX_HDR      UINT16_C(0x002c) /* evt_attr_list[0x007001]: tag=0x02c sz=0x48 */
#define TB376FC_WIFI_WMI_TAG_INIT_CMD         UINT16_C(0x004a)
#define TB376FC_WIFI_WMI_TAG_RESOURCE_CFG     UINT16_C(0x004b)
#define TB376FC_WIFI_WMI_TAG_HOST_MEM_CHUNK   UINT16_C(0x004c)
#define TB376FC_WIFI_WMI_TAG_START_SCAN_CMD   UINT16_C(0x004d)
#define TB376FC_WIFI_WMI_TAG_STOP_SCAN_CMD    UINT16_C(0x004e)
#define TB376FC_WIFI_WMI_TAG_SCAN_CHAN_LIST   UINT16_C(0x004f) /* cmd_attr_list[0x003003]: tag=0x04f sz=0x10 */
#define TB376FC_WIFI_WMI_TAG_CHAN             UINT16_C(0x0050)
#define TB376FC_WIFI_WMI_TAG_SSID             UINT16_C(0x0051)
#define TB376FC_WIFI_WMI_TAG_MAC_ADDR         UINT16_C(0x0052)
#define TB376FC_WIFI_WMI_TAG_PDEV_SET_PARAM   UINT16_C(0x0052) /* send_pdev_param_cmd_tlv @ 0x135940: tag=0x52 len=0x0c */
#define TB376FC_WIFI_WMI_TAG_VDEV_CREATE_CMD  UINT16_C(0x0056)
#define TB376FC_WIFI_WMI_TAG_VDEV_START_CMD   UINT16_C(0x0058)
#define TB376FC_WIFI_WMI_TAG_VDEV_UP_CMD      UINT16_C(0x0059)
#define TB376FC_WIFI_WMI_TAG_VDEV_INSTALL_KEY UINT16_C(0x005e)
#define TB376FC_WIFI_WMI_TAG_VDEV_SET_PARAM   UINT16_C(0x005f) /* send_vdev_set_param_cmd_tlv: tag=0x5f len=0x0c */
#define TB376FC_WIFI_WMI_TAG_PEER_CREATE_CMD  UINT16_C(0x0069)
#define TB376FC_WIFI_WMI_TAG_PEER_ASSOC_CMD   UINT16_C(0x006c)
#define TB376FC_WIFI_WMI_TAG_VDEV_TXRX_STREAMS UINT16_C(0x019b)
#define TB376FC_WIFI_WMI_TAG_SET_COUNTRY      UINT16_C(0x025f) /* send_set_country_cmd_tlv: tag=0x25f len=0x08 */

#define TB376FC_WIFI_WMI_VDEV_TYPE_AP         UINT32_C(1)
#define TB376FC_WIFI_WMI_VDEV_TYPE_STA        UINT32_C(2) /* Verified Android cold_trace L336: w2=2! */

#define TB376FC_WIFI_WMI_INIT_CMDID           UINT32_C(0x00000001)
#define TB376FC_WIFI_WMI_START_SCAN_CMDID     UINT32_C(0x00003001)
#define TB376FC_WIFI_WMI_STOP_SCAN_CMDID      UINT32_C(0x00003002)
#define TB376FC_WIFI_WMI_SCAN_CHAN_LIST_CMDID UINT32_C(0x00003003) /* send_scan_chan_list_cmd_tlv @ 0x138544 */
#define TB376FC_WIFI_WMI_PDEV_SET_PARAM_CMDID UINT32_C(0x00004003) /* send_pdev_param_cmd_tlv @ 0x1358f0 */
#define TB376FC_WIFI_WMI_PDEV_PARAM_IDLE_PS   UINT32_C(0x0000002c) /* wma_set_idle_ps_config @ 0x3cad3c -> wpss 0xc037a590 */
#define TB376FC_WIFI_WMI_PDEV_PARAM_PM_AWAKE  UINT32_C(0x00000035) /* wpss 0xc037a140 */
#define TB376FC_WIFI_WMI_VDEV_CREATE_CMDID    UINT32_C(0x00005001)
#define TB376FC_WIFI_WMI_VDEV_DELETE_CMDID    UINT32_C(0x00005002)
#define TB376FC_WIFI_WMI_VDEV_START_CMDID     UINT32_C(0x00005003)
#define TB376FC_WIFI_WMI_VDEV_UP_CMDID        UINT32_C(0x00005005)
#define TB376FC_WIFI_WMI_VDEV_DOWN_CMDID      UINT32_C(0x00005006)
#define TB376FC_WIFI_WMI_VDEV_SET_PARAM_CMDID UINT32_C(0x00005008) /* send_vdev_set_param_cmd_tlv @ 0x1364c4 */
#define TB376FC_WIFI_WMI_VDEV_INSTALL_KEY_CMDID UINT32_C(0x00005009) /* send_setup_install_key_cmd_tlv @ 0x139f5c */
#define TB376FC_WIFI_WMI_PEER_CREATE_CMDID    UINT32_C(0x00006001)
#define TB376FC_WIFI_WMI_PEER_DELETE_CMDID    UINT32_C(0x00006002)
#define TB376FC_WIFI_WMI_PEER_ASSOC_CMDID     UINT32_C(0x00006005) /* send_peer_assoc_cmd_tlv @ 0x13798c */
#define TB376FC_WIFI_WMI_SET_COUNTRY_CMDID    UINT32_C(0x0003a001) /* send_set_country_cmd_tlv @ 0x1460d0 */

/* Exact WCN7750 WMI Event IDs (verified in qca_cld3_wcn7750.ko: wmi_tlv_attach @ 0x14c314..0x14c3c0) */
#define TB376FC_WIFI_WMI_SERVICE_READY_EVENTID      UINT32_C(0x00000001) /* enum 0x00 */
#define TB376FC_WIFI_WMI_READY_EVENTID              UINT32_C(0x00000002) /* enum 0x01 */
#define TB376FC_WIFI_WMI_SERVICE_AVAILABLE_EVENTID  UINT32_C(0x00000003) /* enum 0x99 */
#define TB376FC_WIFI_WMI_SERVICE_READY_EXT_EVENTID  UINT32_C(0x00004009) /* enum 0x3e */
#define TB376FC_WIFI_WMI_SERVICE_READY_EXT2_EVENTID UINT32_C(0x00004022) /* enum 0xdb */
#define TB376FC_WIFI_WMI_SCAN_EVENTID               UINT32_C(0x00003001) /* enum 0x03 */
#define TB376FC_WIFI_WMI_VDEV_START_RESP_EVENTID    UINT32_C(0x00005001) /* enum 0x07 */
#define TB376FC_WIFI_WMI_MGMT_RX_EVENTID            UINT32_C(0x00007001) /* enum 0x0e (wma_register_mgmt_frm_client) */

/* WMI Scan Event completion bitmask */
#define TB376FC_WIFI_WMI_SCAN_EV_STARTED      UINT32_C(0x0001)
#define TB376FC_WIFI_WMI_SCAN_EV_COMPLETED    UINT32_C(0x0002)
#define TB376FC_WIFI_WMI_SCAN_EV_BSS_CHANNEL  UINT32_C(0x0004)
#define TB376FC_WIFI_WMI_SCAN_EV_DEQUEUED     UINT32_C(0x0080)

/* ========================================================================== */
/* 4. Error Codes, Boot Modes, Status & Scan Data Structures                  */
/* ========================================================================== */

enum Tb376fcWifiErr {
    TB376FC_WIFI_OK               = 0,
    TB376FC_WIFI_ERR_ARG          = -1,
    TB376FC_WIFI_ERR_BOUNDS       = -2,
    TB376FC_WIFI_ERR_FORBIDDEN_PA = -3,
    TB376FC_WIFI_ERR_READONLY     = -4,
    TB376FC_WIFI_ERR_DISABLED     = -5,
    TB376FC_WIFI_ERR_NOT_READY    = -6,
    TB376FC_WIFI_ERR_TIMEOUT      = -7,
    TB376FC_WIFI_ERR_FORMAT       = -8,
    TB376FC_WIFI_ERR_FW_MISSING   = -9,
    TB376FC_WIFI_ERR_SMMU         = -10,
    TB376FC_WIFI_ERR_PAS          = -11,
    TB376FC_WIFI_ERR_SMP2P        = -12,
    TB376FC_WIFI_ERR_GLINK        = -13,
    TB376FC_WIFI_ERR_QMI          = -14,
    TB376FC_WIFI_ERR_CE           = -15,
    TB376FC_WIFI_ERR_HTC          = -16,
    TB376FC_WIFI_ERR_WMI          = -17,
    TB376FC_WIFI_ERR_NO_SPACE     = -18,
    TB376FC_WIFI_ERR_AUTH         = -19
};

typedef enum Tb376fcWifiBootMode {
    TB376FC_WIFI_MODE_OFF    = 0,
    TB376FC_WIFI_MODE_PROBE  = 1, /* tb376fc-wifi-probe=1 (strictly RO, overrides all) */
    TB376FC_WIFI_MODE_STAGE1 = 2, /* tb376fc-wifi=1 (WPSS + CB10 + QMI WLFW -> MISSION) */
    TB376FC_WIFI_MODE_STAGE2 = 3, /* tb376fc-wifi=2 or tb376fc-wifi-scan=1 (+ CE/HTC/WMI 2.4G/5G scan) */
    TB376FC_WIFI_MODE_STAGE3 = 4  /* tb376fc-wifi=3 or tb376fc-wifi-ssid=... (+ en1 & WPA2/WPA3) */
} Tb376fcWifiBootMode;

typedef enum Tb376fcWifiSecType {
    TB376FC_WIFI_SEC_OPEN      = 0,
    TB376FC_WIFI_SEC_WEP       = 1,
    TB376FC_WIFI_SEC_WPA1      = 2,
    TB376FC_WIFI_SEC_WPA2_PSK  = 3,
    TB376FC_WIFI_SEC_WPA3_SAE  = 4,
    TB376FC_WIFI_SEC_WPA2_WPA3 = 5,
    TB376FC_WIFI_SEC_WPA_EAP   = 6,
    TB376FC_WIFI_SEC_OWE       = 7
} Tb376fcWifiSecType;

typedef enum Tb376fcWifiWlfwState {
    TB376FC_WIFI_WLFW_IDLE              = 0,
    TB376FC_WIFI_WLFW_SERVER_UP         = 1,
    TB376FC_WIFI_WLFW_IND_REGISTERED    = 2,
    TB376FC_WIFI_WLFW_HOST_CAP_DONE     = 3,
    TB376FC_WIFI_WLFW_MSA_READY         = 4,
    TB376FC_WIFI_WLFW_TARGET_CAP_DONE   = 5,
    TB376FC_WIFI_WLFW_DEVICE_INFO_DONE  = 6,
    TB376FC_WIFI_WLFW_REGDB_DONE        = 7,
    TB376FC_WIFI_WLFW_BDF_DONE          = 8,
    TB376FC_WIFI_WLFW_PHY_UCODE_DONE    = 9,
    TB376FC_WIFI_WLFW_AUX_UCODE_DONE    = 10,
    TB376FC_WIFI_WLFW_QDSS_CFG_DONE     = 11,
    TB376FC_WIFI_WLFW_FW_INIT_DONE      = 12,
    TB376FC_WIFI_WLFW_COLD_CAL_SENT     = 13,
    TB376FC_WIFI_WLFW_CAL_DONE          = 14,
    TB376FC_WIFI_WLFW_FW_READY          = 15,
    TB376FC_WIFI_WLFW_WLAN_CFG_DONE     = 16,
    TB376FC_WIFI_WLFW_INI_DONE          = 17,
    TB376FC_WIFI_WLFW_MISSION_MODE      = 18,
    TB376FC_WIFI_WLFW_FAILED            = 255
} Tb376fcWifiWlfwState;

typedef struct Tb376fcWifiRoProbeReport {
    int32_t status;
    uint32_t tlmm_wlan_en_cfg;
    uint32_t tlmm_wlan_en_io;
    uint32_t tlmm_sw_ctrl_io;
    uint32_t apps_rsc_id;
    uint32_t ipcc_version;
    uint32_t smmu_cb10_sctlr;
    uint32_t smmu_cb10_fsr;
    uint32_t smmu_sgfsr;
    int32_t smmu_matched_smr_wcn;
    int32_t smmu_matched_smr_direct;
    bool smmu_clean;
    bool smem_wpss_part_ok;
    bool ufs_fw_ready;
} Tb376fcWifiRoProbeReport;

typedef struct Tb376fcWifiDeviceInfo {
    uint64_t bar_pa;
    uint32_t bar_size;
    uint64_t mhi_state_pa;
    uint32_t mhi_state_size;
    uint64_t shared_mem_pa;
    uint32_t shared_mem_size;
    uint32_t chip_id;
    uint32_t chip_family;
    uint32_t board_id;
    uint32_t soc_info;
    uint32_t fw_version;
    char fw_build_id[132];
} Tb376fcWifiDeviceInfo;

/* CAP_RESP OL-CPR voltage (TLV 0x15) & returned TLV mask accessors (preserves P7 ABI size!) */
uint32_t tb376fc_wifi_wlfw_last_cpr_mv(void);
uint32_t tb376fc_wifi_wlfw_last_cap_tlvs(void);

typedef struct Tb376fcWifiWlfwSession {
    Tb376fcWifiWlfwState state;
    uint32_t qrtr_local_node;
    uint32_t qrtr_local_port;
    uint32_t qrtr_fw_node;
    uint32_t qrtr_fw_port;
    uint8_t qrtr_hdr_ver; /* 1 = 8B v1, 3 = 20B v3 */
    uint16_t next_txn_id;
    uint16_t last_req_msg_id;
    uint16_t last_resp_msg_id;
    uint16_t last_qmi_result;
    uint16_t last_qmi_error;
    bool fw_server_seen;
    bool msa_ready_ind_seen;
    bool fw_init_done_seen;
    bool pin_connect_seen;
    bool cal_done_seen;
    bool fw_ready_seen;
    uint32_t bdf_chunks_sent;
    uint32_t regdb_chunks_sent;
    uint32_t qdss_chunks_sent;
    Tb376fcWifiDeviceInfo dev_info;
} Tb376fcWifiWlfwSession;

#define TB376FC_WIFI_MAX_SCAN_APS      64u
#define TB376FC_WIFI_MAX_SSID_BYTES    32u
#define TB376FC_WIFI_MAX_SSID_DISPLAY  132u /* up to 32*4 ("\xHH") + NUL */

typedef struct Tb376fcWifiApEntry {
    uint8_t bssid[6];
    uint8_t ssid_raw[TB376FC_WIFI_MAX_SSID_BYTES];
    uint8_t ssid_len;
    bool hidden_ssid;
    char ssid_utf8[TB376FC_WIFI_MAX_SSID_DISPLAY];
    uint16_t freq_mhz;
    uint8_t channel;
    uint8_t band_5ghz;
    int16_t rssi_dbm;
    uint16_t beacon_int_tu;
    uint16_t capab_info;
    Tb376fcWifiSecType security;
    bool pmf_capable;
    bool pmf_required;
    uint8_t rsn_ie[128];
    uint8_t rsn_ie_len;
    uint32_t seen_frames;
} Tb376fcWifiApEntry;

typedef struct Tb376fcWifiScanTable {
    uint32_t count;
    uint32_t mgmt_rx_frames;
    uint32_t beacons_parsed;
    uint32_t probe_resps_parsed;
    uint32_t malformed_dropped;
    uint32_t scan_events_seen;
    bool scan_started;
    bool scan_completed;
    Tb376fcWifiApEntry aps[TB376FC_WIFI_MAX_SCAN_APS];
} Tb376fcWifiScanTable;

/* Host-testable & kernel-shared WMI Service Ready / Host Mem Chunk descriptor */
#define TB376FC_WIFI_MAX_HOST_MEM_CHUNKS 16u

typedef struct Tb376fcWifiHostMemReq {
    uint32_t req_id;
    uint32_t unit_size;
    uint32_t num_units;
    uint32_t mem_caps;
    uint64_t mapped_iova;
    uint32_t mapped_bytes;
} Tb376fcWifiHostMemReq;

typedef struct Tb376fcWifiWmiCtx {
    uint8_t htc_wmi_ep;
    uint8_t htc_htt_ep;
    uint8_t htc_diag_ep;
    uint16_t htc_credit_count;
    uint16_t htc_credit_size;
    bool htc_ready;
    bool htc_wmi_connected;
    bool htc_htt_connected;
    bool htc_diag_connected;
    bool htc_setup_done;
    bool wmi_service_avail;
    bool wmi_service_ready;
    bool wmi_service_ext_ready;
    bool wmi_service_ext2_ready;
    bool wmi_ready;
    bool vdev0_created;
    uint8_t sta_mac[6];
    uint32_t fw_abi_ver0;
    uint32_t fw_abi_ver1;
    uint32_t preferred_hw_mode_id;
    bool has_preferred_hw_mode;
    uint32_t num_mem_reqs;
    Tb376fcWifiHostMemReq mem_reqs[TB376FC_WIFI_MAX_HOST_MEM_CHUNKS];
} Tb376fcWifiWmiCtx;

/* Stage W3 Association & Security Context */
typedef enum Tb376fcWifiAssocState {
    TB376FC_WIFI_ASSOC_IDLE         = 0,
    TB376FC_WIFI_ASSOC_SCAN_MATCHED = 1,
    TB376FC_WIFI_ASSOC_VDEV_STARTED = 2,
    TB376FC_WIFI_ASSOC_SAE_COMMIT   = 3,
    TB376FC_WIFI_ASSOC_SAE_CONFIRMED= 4,
    TB376FC_WIFI_ASSOC_AUTHENTICATED= 5,
    TB376FC_WIFI_ASSOC_ASSOCIATED   = 6,
    TB376FC_WIFI_ASSOC_4WAY_DONE    = 7,
    TB376FC_WIFI_ASSOC_LINK_UP      = 8,
    TB376FC_WIFI_ASSOC_FAILED       = 255
} Tb376fcWifiAssocState;

typedef struct Tb376fcWifiAssocCtx {
    Tb376fcWifiAssocState state;
    char target_ssid[TB376FC_WIFI_MAX_SSID_BYTES + 1u];
    uint8_t target_ssid_len;
    char passphrase[65];
    uint8_t passphrase_len;
    uint8_t bssid[6];
    uint8_t sta_mac[6];
    uint16_t freq_mhz;
    uint8_t channel;
    Tb376fcWifiSecType security;
    bool pmf_active;
    uint8_t pmk[32];
    uint8_t kck[16];
    uint8_t kek[16];
    uint8_t tk[16];
    uint8_t gtk[16];
    uint8_t igtk[16];
    uint8_t gtk_key_idx;
    uint16_t igtk_key_idx;
    uint8_t anonce[32];
    uint8_t snonce[32];
    bool ptk_valid;
    bool gtk_valid;
} Tb376fcWifiAssocCtx;

/* kern.ctl ("com.tb376fc.wcn7750.ctrl") socket options */
#define TB376FC_WIFI_KCTL_NAME         "com.tb376fc.wcn7750.ctrl"
#define TB376FC_WIFI_KCTL_OPT_STATUS   1
#define TB376FC_WIFI_KCTL_OPT_SCANTEXT 2
#define TB376FC_WIFI_KCTL_OPT_SCANTBL  3

typedef struct Tb376fcWifiStatusSnapshot {
    uint32_t magic; /* 0x57373735 'W775' */
    uint32_t boot_mode;
    int32_t last_rc;
    uint32_t wlfw_state;
    uint32_t assoc_state;
    uint32_t scan_ap_count;
    uint32_t mgmt_rx_frames;
    uint32_t smmu_cb10_fsr;
    uint32_t smmu_sgfsr;
    uint8_t sta_mac[6];
    uint8_t assoc_bssid[6];
    char fw_build_id[64];
} Tb376fcWifiStatusSnapshot;

/* ========================================================================== */
/* 5. Public C APIs (Kernel Entrypoints + Pure Host-Testable Protocol APIs)   */
/* ========================================================================== */

/* Kernel entrypoints (wired into pack_unified_p7.py --with-p1-wifi) */
int tb376fc_wifi_probe(void);
int tb376fc_wifi_start(void);
uint32_t tb376fc_wifi_get_scan_count(void);
int tb376fc_wifi_get_status(Tb376fcWifiStatusSnapshot *out_status);
size_t tb376fc_wifi_copy_scan_text(char *dst, size_t dst_cap);

/* Guard & boot-arg resolution */
bool tb376fc_wifi_is_forbidden_pa(uint64_t pa, uint64_t size);
Tb376fcWifiBootMode tb376fc_wifi_resolve_boot_mode(const char *boot_args);
bool tb376fc_wifi_extract_boot_arg_str(
    const char *boot_args,
    const char *key,
    char *out_buf,
    size_t out_cap);
int tb376fc_wifi_parse_persist_mac(
    const uint8_t *buf,
    size_t len,
    uint8_t out_mac[6]);

/* QRTR + QMI WLFW exact wire encoders/decoders */
size_t tb376fc_wifi_qrtr_pack_v1(
    uint32_t src_node,
    uint32_t src_port,
    uint32_t dst_node,
    uint32_t dst_port,
    uint32_t pkt_type,
    const void *payload,
    size_t payload_len,
    uint8_t *out_buf,
    size_t out_cap);

int tb376fc_wifi_qrtr_unpack_ex(
    const uint8_t *frame,
    size_t frame_len,
    uint8_t *out_ver,
    uint32_t *out_pkt_type,
    uint32_t *out_src_node,
    uint32_t *out_src_port,
    uint32_t *out_dst_node,
    uint32_t *out_dst_port,
    bool *out_confirm_rx,
    const uint8_t **out_payload,
    size_t *out_payload_len);

int tb376fc_wifi_qrtr_unpack(
    const uint8_t *frame,
    size_t frame_len,
    uint8_t *out_ver,
    uint32_t *out_pkt_type,
    uint32_t *out_src_node,
    uint32_t *out_src_port,
    const uint8_t **out_payload,
    size_t *out_payload_len);

void tb376fc_wifi_wlfw_init(Tb376fcWifiWlfwSession *sess);

int tb376fc_wifi_wlfw_encode_ind_register(
    uint16_t txn_id,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len);

int tb376fc_wifi_wlfw_encode_host_cap(
    uint16_t txn_id,
    uint64_t iova_start,
    uint64_t iova_span,
    uint64_t msa_pa,
    uint64_t msa_size,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len);

int tb376fc_wifi_wlfw_encode_msa_info(
    uint16_t txn_id,
    uint64_t msa_pa,
    uint32_t msa_size,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len);

int tb376fc_wifi_wlfw_encode_empty_req(
    uint16_t msg_id,
    uint16_t txn_id,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len);

int tb376fc_wifi_wlfw_encode_bdf_chunk_ex(
    uint16_t txn_id,
    uint32_t file_id,
    uint8_t bdf_type,
    uint32_t total_size,
    uint32_t seg_id,
    const uint8_t *chunk,
    uint16_t chunk_len,
    uint8_t is_end,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len);

int tb376fc_wifi_wlfw_encode_bdf_chunk(
    uint16_t txn_id,
    uint8_t bdf_type,
    uint32_t total_size,
    uint32_t seg_id,
    const uint8_t *chunk,
    uint16_t chunk_len,
    uint8_t is_end,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len);

int tb376fc_wifi_wlfw_encode_ucode_info(
    uint16_t msg_id, /* M3_INFO_REQ (0x003c) or AUX_UC_INFO_REQ (0x005a) */
    uint16_t txn_id,
    uint64_t iova_addr,
    uint32_t size,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len);

int tb376fc_wifi_wlfw_encode_qdss_cfg_chunk(
    uint16_t txn_id,
    uint32_t total_size,
    uint32_t seg_id,
    const uint8_t *chunk,
    uint16_t chunk_len,
    uint8_t is_end,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len);

int tb376fc_wifi_wlfw_encode_wlan_mode(
    uint16_t txn_id,
    uint32_t mode,
    bool hw_debug,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len);

int tb376fc_wifi_wlfw_encode_wlan_cfg_7750(
    uint16_t txn_id,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len);

int tb376fc_wifi_wlfw_encode_u8_opt10(
    uint16_t msg_id, /* INI_REQ (0x002f) or SUBSYS_RESTART_LEVEL_REQ (0x0055) */
    uint16_t txn_id,
    uint8_t val,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len);

int tb376fc_wifi_wlfw_encode_s32_opt10(
    uint16_t msg_id, /* WLAN_HW_INIT_CFG_REQ (0x0058) or SOC_WAKE_REQ (0x004f) */
    uint16_t txn_id,
    int32_t val,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len);

int tb376fc_wifi_wlfw_encode_cal_report(
    uint16_t txn_id,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len);

int tb376fc_wifi_wlfw_handle_rx_qmi(
    Tb376fcWifiWlfwSession *sess,
    const uint8_t *qmi_pkt,
    size_t qmi_len);

/* CE / SRNG / HTC / WMI & IEEE 802.11 Scan Parser APIs */
uint32_t tb376fc_wifi_bar_window_off(uint32_t target_off);

void tb376fc_wifi_ce_pack_src_desc(
    uint64_t buf_iova,
    uint16_t nbytes,
    uint16_t meta_data,
    uint8_t out_desc16[16]);

void tb376fc_wifi_ce_pack_dst_desc(
    uint64_t buf_iova,
    uint8_t out_desc8[8]);

bool tb376fc_wifi_ce_unpack_dst_status_ex(
    const uint8_t desc16[16],
    uint16_t *out_nbytes,
    uint16_t *out_meta,
    bool *out_gather);

bool tb376fc_wifi_ce_unpack_dst_status(
    const uint8_t desc16[16],
    uint16_t *out_nbytes,
    uint16_t *out_meta);

size_t tb376fc_wifi_htc_build_connect_service_ex(
    uint16_t service_id,
    uint8_t conn_flags,
    uint8_t credit_alloc,
    uint8_t *out_pkt,
    size_t out_cap);

size_t tb376fc_wifi_htc_build_connect_service(
    uint16_t service_id,
    uint8_t *out_pkt,
    size_t out_cap);

size_t tb376fc_wifi_htc_build_setup_complete_ex(
    uint8_t *out_pkt,
    size_t out_cap);

int tb376fc_wifi_htc_handle_ctrl_rx(
    Tb376fcWifiWmiCtx *ctx,
    const uint8_t *pkt,
    size_t pkt_len,
    uint16_t expected_service_id);

/* Exact WCN7750 HTT_H2T (CE4 TX, ep=1) RXDMA SRNG + RX Ring Selection CFG builders */
void tb376fc_wifi_rxdma_pack_buf_desc(
    uint64_t buf_iova,
    uint32_t cookie,
    uint8_t rbm,
    uint8_t out_desc8[8]);

size_t tb376fc_wifi_htt_build_ver_req(
    uint8_t htt_ep,
    uint8_t *out_htc_htt,
    size_t out_cap);

size_t tb376fc_wifi_htt_build_sring_setup(
    uint8_t htt_ep,
    uint32_t hdr_w0,
    uint64_t ring_base_iova,
    uint32_t ring_cfg_w3,
    uint64_t hp_iova,
    uint64_t tp_iova,
    uint64_t msi_iova,
    uint32_t msi_data,
    uint32_t intr_w11,
    uint32_t low_th_w12,
    uint8_t *out_htc_htt,
    size_t out_cap);

size_t tb376fc_wifi_htt_build_rx_ring_cfg(
    uint8_t htt_ep,
    uint8_t pdev_id,
    uint8_t ring_id,
    uint16_t rx_buf_size,
    uint8_t *out_htc_htt,
    size_t out_cap);

size_t tb376fc_wifi_wmi_build_init_cmd(
    const Tb376fcWifiWmiCtx *ctx,
    uint8_t *out_htc_wmi,
    size_t out_cap);

size_t tb376fc_wifi_wmi_build_pdev_set_param_cmd(
    uint8_t htc_ep,
    uint32_t pdev_id,
    uint32_t param_id,
    uint32_t param_value,
    uint8_t *out_htc_wmi,
    size_t out_cap);

size_t tb376fc_wifi_wmi_build_set_country_cmd(
    uint8_t htc_ep,
    uint32_t pdev_id,
    const char country_code[2],
    uint8_t *out_htc_wmi,
    size_t out_cap);

size_t tb376fc_wifi_wmi_build_vdev_set_param_cmd(
    uint8_t htc_ep,
    uint32_t vdev_id,
    uint32_t param_id,
    uint32_t param_value,
    uint8_t *out_htc_wmi,
    size_t out_cap);

size_t tb376fc_wifi_wmi_build_vdev_create_cmd(
    uint8_t htc_ep,
    uint32_t vdev_id,
    const uint8_t mac_addr[6],
    uint8_t *out_htc_wmi,
    size_t out_cap);

size_t tb376fc_wifi_wmi_build_scan_chan_list_cmd(
    uint8_t htc_ep,
    const uint32_t *freqs_mhz,
    uint32_t num_freqs,
    uint8_t *out_htc_wmi,
    size_t out_cap);

size_t tb376fc_wifi_wmi_build_start_scan_cmd(
    uint8_t htc_ep,
    uint32_t vdev_id,
    uint32_t scan_id,
    const uint8_t mac_addr[6],
    const uint32_t *freqs_mhz,
    uint32_t num_freqs,
    const uint8_t *opt_ssid,
    uint8_t opt_ssid_len,
    uint8_t *out_htc_wmi,
    size_t out_cap);

uint32_t tb376fc_wifi_default_24g_5g_freqs(
    uint32_t *out_freqs,
    uint32_t max_freqs);

uint8_t tb376fc_wifi_freq_to_channel(uint16_t freq_mhz);
uint16_t tb376fc_wifi_channel_to_freq(uint8_t channel);
const char *tb376fc_wifi_sec_to_str(Tb376fcWifiSecType sec);

void tb376fc_wifi_scan_table_init(Tb376fcWifiScanTable *tbl);

int tb376fc_wifi_parse_80211_mgmt_bss(
    const uint8_t *frame,
    size_t frame_len,
    uint16_t rx_freq_mhz,
    int16_t rx_rssi_dbm,
    Tb376fcWifiScanTable *tbl);

void tb376fc_wifi_scan_table_sort(Tb376fcWifiScanTable *tbl);

size_t tb376fc_wifi_scan_table_format(
    const Tb376fcWifiScanTable *tbl,
    char *out_buf,
    size_t out_cap);

int tb376fc_wifi_wmi_handle_rx_pkt(
    Tb376fcWifiWmiCtx *ctx,
    Tb376fcWifiScanTable *scan_tbl,
    const uint8_t *htc_pkt,
    size_t htc_len);

/* Stage W3 WPA2-PSK & WPA3-SAE pure-integer association helpers */
int tb376fc_wifi_wpa2_derive_pmk(
    const char *passphrase,
    size_t passphrase_len,
    const uint8_t *ssid,
    size_t ssid_len,
    uint8_t out_pmk[32]);

int tb376fc_wifi_wpa_derive_ptk(
    const uint8_t pmk[32],
    const uint8_t aa[6],
    const uint8_t spa[6],
    const uint8_t anonce[32],
    const uint8_t snonce[32],
    bool sha256_kdf,
    uint8_t out_kck[16],
    uint8_t out_kek[16],
    uint8_t out_tk[16]);

int tb376fc_wifi_aes_key_unwrap(
    const uint8_t kek[16],
    const uint8_t *wrapped,
    size_t wrapped_len,
    uint8_t *out_plain,
    size_t *out_plain_len);

int tb376fc_wifi_aes_cmac_128(
    const uint8_t key[16],
    const uint8_t *msg,
    size_t msg_len,
    uint8_t out_mac[16]);

int tb376fc_wifi_sae_p256_derive_commit(
    const char *password,
    size_t password_len,
    const uint8_t sta_mac[6],
    const uint8_t ap_mac[6],
    const uint8_t priv_rand[32],
    const uint8_t mask_rand[32],
    uint8_t out_scalar[32],
    uint8_t out_element_xy[64],
    uint8_t out_pwe_xy[64]);

int tb376fc_wifi_sae_p256_process_peer_commit(
    const uint8_t own_priv[32],
    const uint8_t own_scalar[32],
    const uint8_t own_element_xy[64],
    const uint8_t pwe_xy[64],
    const uint8_t peer_scalar[32],
    const uint8_t peer_element_xy[64],
    uint8_t out_kck[32],
    uint8_t out_pmk[32],
    uint8_t out_confirm_token[32]);

size_t tb376fc_wifi_wmi_build_vdev_start_cmd(
    uint8_t htc_ep,
    uint32_t vdev_id,
    uint16_t freq_mhz,
    const uint8_t *ssid,
    uint8_t ssid_len,
    uint8_t *out_htc_wmi,
    size_t out_cap);

size_t tb376fc_wifi_wmi_build_peer_create_cmd(
    uint8_t htc_ep,
    uint32_t vdev_id,
    const uint8_t peer_mac[6],
    uint8_t *out_htc_wmi,
    size_t out_cap);

size_t tb376fc_wifi_wmi_build_install_key_cmd(
    uint8_t htc_ep,
    uint32_t vdev_id,
    const uint8_t peer_mac[6],
    uint8_t key_idx,
    uint32_t key_flags, /* 0=group, 1=pairwise, 4=IGTK */
    uint32_t key_cipher,/* 4=CCMP-128, 6=BIP-CMAC-128 */
    const uint8_t *key_data,
    uint8_t key_len,
    uint8_t *out_htc_wmi,
    size_t out_cap);

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_WCN7750_H */
