/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, SM8735P)
 * Binary-Verified WCN7750 ("Orne") WMI Association/MgmtTX/Keys
 *               and HAL SRNG 802.3 Hardware Data Plane Codecs.
 *
 * Every CMDID, Event ID, TLV tag/len/offset, UMAC BAR register, SRNG ID,
 * and descriptor bitfield verified against stock qca_cld3_wcn7750.ko.
 *
 * Dual C11 / C++17 clean header. Strictly general-regs-only, 0 FP/SIMD.
 */
#ifndef TB376FC_WCN7750_DATAPATH_H
#define TB376FC_WCN7750_DATAPATH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================== */
/* 1. Binary-Verified WCN7750 WMI Command / Event IDs & TLV Tags              */
/* ========================================================================== */

#define TB376FC_WCN_WMI_STOP_SCAN_CMDID              UINT32_C(0x00003002)
#define TB376FC_WCN_WMI_PDEV_SET_PARAM_CMDID         UINT32_C(0x00004003)
#define TB376FC_WCN_WMI_VDEV_START_CMDID             UINT32_C(0x00005003)
#define TB376FC_WCN_WMI_VDEV_RESTART_CMDID           UINT32_C(0x00005004)
#define TB376FC_WCN_WMI_VDEV_UP_CMDID                UINT32_C(0x00005005)
#define TB376FC_WCN_WMI_VDEV_STOP_CMDID              UINT32_C(0x00005006)
#define TB376FC_WCN_WMI_VDEV_DOWN_CMDID              UINT32_C(0x00005007)
#define TB376FC_WCN_WMI_VDEV_SET_PARAM_CMDID         UINT32_C(0x00005008)
#define TB376FC_WCN_WMI_VDEV_INSTALL_KEY_CMDID       UINT32_C(0x00005009)
#define TB376FC_WCN_WMI_PEER_CREATE_CMDID            UINT32_C(0x00006001)
#define TB376FC_WCN_WMI_PEER_DELETE_CMDID            UINT32_C(0x00006002)
#define TB376FC_WCN_WMI_PEER_SET_PARAM_CMDID         UINT32_C(0x00006004)
#define TB376FC_WCN_WMI_PEER_ASSOC_CMDID             UINT32_C(0x00006005)
#define TB376FC_WCN_WMI_PEER_REORDER_Q_SETUP_CMDID   UINT32_C(0x00006013)
#define TB376FC_WCN_WMI_MGMT_TX_SEND_CMDID           UINT32_C(0x00007008)
#define TB376FC_WCN_WMI_STA_POWERSAVE_MODE_CMDID     UINT32_C(0x00009001)
#define TB376FC_WCN_WMI_STA_POWERSAVE_PARAM_CMDID    UINT32_C(0x00009002)

#define TB376FC_WCN_WMI_VDEV_START_RESP_EVENTID      UINT32_C(0x00005001)
#define TB376FC_WCN_WMI_VDEV_STOPPED_EVENTID         UINT32_C(0x00005002)
#define TB376FC_WCN_WMI_VDEV_INSTALL_KEY_COMP_EVENTID UINT32_C(0x00005003)
#define TB376FC_WCN_WMI_MGMT_RX_EVENTID              UINT32_C(0x00007001)
#define TB376FC_WCN_WMI_MGMT_TX_COMP_EVENTID         UINT32_C(0x00007006)
#define TB376FC_WCN_WMI_MGMT_TX_BUNDLE_COMP_EVENTID  UINT32_C(0x00007007)

/* WMI Parameter IDs */
#define TB376FC_WCN_PDEV_PARAM_IDLE_PS_CONFIG        UINT32_C(0x0000002c)
#define TB376FC_WCN_VDEV_PARAM_DROP_UNENCRY          UINT32_C(0x0000002f)
#define TB376FC_WCN_VDEV_PARAM_TX_ENCAP_TYPE         UINT32_C(0x0000003d)
#define TB376FC_WCN_VDEV_PARAM_RX_DECAP_TYPE         UINT32_C(0x0000003e)
#define TB376FC_WCN_PEER_PARAM_AUTHORIZE             UINT32_C(0x00000003)
#define TB376FC_WCN_PEER_PARAM_DEFAULT_ROUTING       UINT32_C(0x00000013)

/* Encap / Decap modes */
#define TB376FC_WCN_PKT_TYPE_RAW                     UINT32_C(0)
#define TB376FC_WCN_PKT_TYPE_NATIVE_WIFI             UINT32_C(1)
#define TB376FC_WCN_PKT_TYPE_ETHERNET                UINT32_C(2)
#define TB376FC_WCN_PKT_TYPE_802_3                   UINT32_C(3)

/* Key install flags & cipher IDs (send_setup_install_key_cmd_tlv) */
#define TB376FC_WCN_KEY_FLAG_PAIRWISE                UINT32_C(0x00000000)
#define TB376FC_WCN_KEY_FLAG_GROUP                   UINT32_C(0x00000001)
#define TB376FC_WCN_KEY_CIPHER_TKIP                  UINT32_C(2)
#define TB376FC_WCN_KEY_CIPHER_AES_CCM               UINT32_C(4)
#define TB376FC_WCN_KEY_CIPHER_AES_CMAC              UINT32_C(7)
#define TB376FC_WCN_KEY_CIPHER_AES_GCM               UINT32_C(9)

/* FW PHY modes (.rodata+0x1e1d10) */
#define TB376FC_WCN_MODE_11A                         UINT32_C(0)
#define TB376FC_WCN_MODE_11G                         UINT32_C(1)
#define TB376FC_WCN_MODE_11NA_HT20                   UINT32_C(4)
#define TB376FC_WCN_MODE_11NG_HT20                   UINT32_C(5)
#define TB376FC_WCN_MODE_11AC_VHT20                  UINT32_C(8)
#define TB376FC_WCN_MODE_11AC_VHT20_2G               UINT32_C(11)

/* WMI PEER_ASSOC flags */
#define TB376FC_WCN_PEER_FLAG_AUTH                   UINT32_C(0x00000001)
#define TB376FC_WCN_PEER_FLAG_QOS                    UINT32_C(0x00000002)
#define TB376FC_WCN_PEER_FLAG_NEED_PTK_4WAY          UINT32_C(0x00000004)
#define TB376FC_WCN_PEER_FLAG_NEED_GTK_2WAY          UINT32_C(0x00000010)
#define TB376FC_WCN_PEER_FLAG_HT                     UINT32_C(0x00001000)
#define TB376FC_WCN_PEER_FLAG_PMF                    UINT32_C(0x02000000)

/* ========================================================================== */
/* 2. Binary-Verified WCN7750 UMAC HAL SRNG & Register Map (Window 0x14)      */
/* ========================================================================== */

/* UMAC SRNG Base / HP-TP Chip Addresses (mapped via BAR + 0x080000 + (addr & 0x7ffff)) */
#define TB376FC_WCN_SRNG_WBM_IDLE_LINK_R0            UINT32_C(0x00a34d3c)
#define TB376FC_WCN_SRNG_WBM_IDLE_LINK_R1            UINT32_C(0x00a370b8)
#define TB376FC_WCN_SRNG_SW2WBM_REL_R0               UINT32_C(0x00a3437c)
#define TB376FC_WCN_SRNG_SW2WBM_REL_R1               UINT32_C(0x00a37010)
#define TB376FC_WCN_SRNG_SW2TCL1_R0                  UINT32_C(0x00a44918)
#define TB376FC_WCN_SRNG_SW2TCL1_R1                  UINT32_C(0x00a46000)
#define TB376FC_WCN_SRNG_WBM2SW0_R0                  UINT32_C(0x00a34e08)
#define TB376FC_WCN_SRNG_WBM2SW0_R1                  UINT32_C(0x00a370c8)
#define TB376FC_WCN_SRNG_WBM2SW3_R0                  UINT32_C(0x00a34f70)
#define TB376FC_WCN_SRNG_WBM2SW3_R1                  UINT32_C(0x00a370e0)
#define TB376FC_WCN_SRNG_REO2SW1_R0                  UINT32_C(0x00a38500)
#define TB376FC_WCN_SRNG_REO2SW1_R1                  UINT32_C(0x00a3b048)
#define TB376FC_WCN_SRNG_REO_EXC_R0                  UINT32_C(0x00a388c0)
#define TB376FC_WCN_SRNG_REO_EXC_R1                  UINT32_C(0x00a3b088)
#define TB376FC_WCN_SRNG_REO_REINJECT_R0             UINT32_C(0x00a38320)
#define TB376FC_WCN_SRNG_REO_REINJECT_R1             UINT32_C(0x00a3b028)
#define TB376FC_WCN_SRNG_REO_CMD_R0                  UINT32_C(0x00a382a8)
#define TB376FC_WCN_SRNG_REO_CMD_R1                  UINT32_C(0x00a3b020)
#define TB376FC_WCN_SRNG_REO_STATUS_R0               UINT32_C(0x00a38aa0)
#define TB376FC_WCN_SRNG_REO_STATUS_R1               UINT32_C(0x00a3b0a8)

/* TCL Bank Config + DSCP->TID Map */
#define TB376FC_WCN_TCL_DSCP_TID_CTRL_REG            UINT32_C(0x00a44020)
#define TB376FC_WCN_TCL_BANK_CONFIG_0_REG            UINT32_C(0x00a4408c)
#define TB376FC_WCN_TCL_DSCP_TID_MAP0_REG            UINT32_C(0x00a44240)
/* Bank 0 value for STA Ethernet-II: encap=2 ([2:1]), addry_en=1 ([11]), addrx_en=0 ([10]) */
#define TB376FC_WCN_TCL_BANK0_STA_ETH2_VAL           UINT32_C(0x00000804)

/* REO & WBM Hardware Config Registers (qca_cld3_wcn7750.ko hal_reo_setup_generic_be / hal_reo_config_7750) */
#define TB376FC_WCN_REO_GENERAL_CFG_REG              UINT32_C(0x00a38000)
#define TB376FC_WCN_REO_DST_RING_IX0_REG             UINT32_C(0x00a3800c)
#define TB376FC_WCN_REO_DST_RING_IX1_REG             UINT32_C(0x00a38010)
#define TB376FC_WCN_REO_SW_COOKIE_CFG1_REG           UINT32_C(0x00a38070)
#define TB376FC_WCN_REO_AGING_TH_IX0_REG             UINT32_C(0x00a38b2c)
#define TB376FC_WCN_REO_R0_MISC_CTL_REG              UINT32_C(0x00a38ba0)
#define TB376FC_WCN_WBM_SW_COOKIE_CFG1_REG           UINT32_C(0x00a34044)
#define TB376FC_WCN_WBM_SW_COOKIE_CONV_CFG_REG       UINT32_C(0x00a34094)

/* Buffer Manager IDs (Return Buffer Managers) */
#define TB376FC_WCN_RBM_WBM_IDLE_LINK                UINT8_C(1)
#define TB376FC_WCN_RBM_SW0_TX_COMP                  UINT8_C(5) /* WBM2SW0 TX completion */
#define TB376FC_WCN_RBM_SW1_RX_DATA                  UINT8_C(6) /* RXDMA_HOST_BUF -> REO2SW1/WBM2SW3 */

#define TB376FC_WCN_HAL_RX_DESC_BYTES                UINT32_C(120) /* 0x78 compact HAL_RX_DESC */
#define TB376FC_WCN_RX_BUF_ADVERTISED_SIZE           UINT32_C(1664)

/* ========================================================================== */
/* 3. Decoded Event & Data Plane Descriptor Structs                           */
/* ========================================================================== */

typedef struct Tb376fcWcnVdevStartResp {
    uint32_t vdev_id;
    uint32_t req_id;
    uint32_t resp_type;
    uint32_t status;
    uint32_t mac_id;
} Tb376fcWcnVdevStartResp;

typedef struct Tb376fcWcnMgmtTxComp {
    uint32_t desc_id;
    uint32_t status; /* 0=OK, 1=DISCARD, 2=INSPECT, 3=NO_ACK */
    uint32_t ppdu_id;
} Tb376fcWcnMgmtTxComp;

typedef struct Tb376fcWcnMgmtRxFrame {
    const uint8_t *frame;
    size_t         frame_len;
    uint16_t       freq_mhz;
    int16_t        rssi_dbm;
    uint32_t       rx_status;
} Tb376fcWcnMgmtRxFrame;

typedef struct Tb376fcWcnInstallKeyComp {
    uint32_t vdev_id;
    uint32_t key_ix;
    uint32_t key_flags;
    uint32_t status;
    uint8_t  peer_mac[6];
} Tb376fcWcnInstallKeyComp;

typedef struct Tb376fcWcnHttPeerMap {
    uint8_t  vdev_id;
    uint16_t peer_id;
    uint16_t hw_peer_id; /* AST index (e.g. 0x2b) */
    uint8_t  ast_hash;
    uint8_t  mac[6];
} Tb376fcWcnHttPeerMap;

typedef struct Tb376fcWcnWbmTxComp {
    uint32_t cookie;
    uint8_t  release_src;       /* 0=TQM, 3=FW */
    uint8_t  tqm_release_reason;/* 0=ACKED, 2=NO_ACK/MAX_RETRY */
    uint8_t  wbm_internal_err;
    uint8_t  hw_cc_done;
    uint8_t  transmit_cnt;      /* w3[30:24] air transmit attempts */
    uint16_t peer_id;
    uint32_t ppdu_id;           /* w3[23:0] */
} Tb376fcWcnWbmTxComp;

typedef struct Tb376fcWcnRxRingDesc {
    uint64_t paddr;
    uint32_t cookie;
    uint8_t  rbm;
    uint8_t  buf_type;          /* 0=MSDU_BUF */
    uint8_t  push_reason;
    uint8_t  err_src;           /* WBM2SW3: 1=RXDMA, 2=REO */
    uint8_t  rxdma_err_code;
    uint8_t  reo_err_code;      /* 0=QUEUE_DESC_ADDR_0 (valid decapsulated Eth-II!) */
    bool     is_wbm_err_ring;
    bool     valid_data;
} Tb376fcWcnRxRingDesc;

typedef struct Tb376fcWcnHalRxMeta {
    uint16_t msdu_length;
    uint16_t payload_offset;    /* 0x78 + l3_header_padding */
    uint8_t  l3_header_padding;
    uint8_t  decap_format;      /* 0=RAW, 1=NativeWiFi, 2=Eth-II, 3=802.3 */
    uint8_t  tid;
    uint8_t  decrypt_status;
    bool     msdu_done;
    bool     first_msdu;
    bool     last_msdu;
    bool     mcast_bcast;
    bool     null_data;
    bool     fcs_err;
    bool     decrypt_err;
    bool     unencrypted_err;
} Tb376fcWcnHalRxMeta;

/* ========================================================================== */
/* 4. WMI Command Builders (HTC + WMI Unified TLV)                            */
/* ========================================================================== */

size_t tb376fc_wcn_wmi_stop_scan(
    uint8_t htc_ep, uint32_t vdev_id, uint32_t req_type,
    uint8_t *out_pkt, size_t out_cap);

size_t tb376fc_wcn_wmi_sta_ps_mode(
    uint8_t htc_ep, uint32_t vdev_id, uint32_t ps_mode,
    uint8_t *out_pkt, size_t out_cap);

size_t tb376fc_wcn_wmi_vdev_start(
    uint8_t htc_ep, uint32_t vdev_id, uint32_t freq_mhz,
    uint32_t beacon_interval, uint32_t dtim_period, bool pmf_en,
    const uint8_t *ssid, uint8_t ssid_len,
    uint8_t *out_pkt, size_t out_cap);

size_t tb376fc_wcn_wmi_vdev_up(
    uint8_t htc_ep, uint32_t vdev_id, uint16_t assoc_id,
    const uint8_t bssid[6], uint8_t *out_pkt, size_t out_cap);

size_t tb376fc_wcn_wmi_vdev_stop(
    uint8_t htc_ep, uint32_t vdev_id, uint8_t *out_pkt, size_t out_cap);

size_t tb376fc_wcn_wmi_vdev_down(
    uint8_t htc_ep, uint32_t vdev_id, uint8_t *out_pkt, size_t out_cap);

size_t tb376fc_wcn_wmi_peer_create(
    uint8_t htc_ep, uint32_t vdev_id, const uint8_t bssid[6], uint32_t peer_type,
    uint8_t *out_pkt, size_t out_cap);

size_t tb376fc_wcn_wmi_peer_delete(
    uint8_t htc_ep, uint32_t vdev_id, const uint8_t bssid[6],
    uint8_t *out_pkt, size_t out_cap);

size_t tb376fc_wcn_wmi_peer_set_param(
    uint8_t htc_ep, uint32_t vdev_id, const uint8_t bssid[6],
    uint32_t param_id, uint32_t param_val,
    uint8_t *out_pkt, size_t out_cap);

size_t tb376fc_wcn_wmi_peer_assoc(
    uint8_t htc_ep, uint32_t vdev_id, const uint8_t bssid[6],
    uint16_t assoc_id, uint16_t peer_caps, bool band_5ghz, bool wpa2_4way, bool pmf_en,
    uint8_t *out_pkt, size_t out_cap);

size_t tb376fc_wcn_wmi_vdev_install_key(
    uint8_t htc_ep, uint32_t vdev_id, const uint8_t peer_mac[6],
    uint32_t key_ix, uint32_t key_flags, uint32_t key_cipher,
    const uint8_t *key_data, uint32_t key_len, const uint8_t *key_rsc8,
    uint8_t *out_pkt, size_t out_cap);

size_t tb376fc_wcn_wmi_mgmt_tx_send(
    uint8_t htc_ep, uint32_t vdev_id, uint32_t desc_id, uint32_t chanfreq_mhz,
    uint64_t frame_iova, const uint8_t *frame, size_t frame_len,
    uint8_t *out_pkt, size_t out_cap);

size_t tb376fc_wcn_wmi_peer_reorder_q_setup(
    uint8_t htc_ep, uint32_t vdev_id, const uint8_t peer_mac[6],
    uint32_t tid, uint64_t qdesc_iova, uint32_t queue_no, uint32_t ba_win_size,
    uint8_t *out_pkt, size_t out_cap);

/* ========================================================================== */
/* 5. WMI Event & HTC Credit Trailer Parsers                                  */
/* ========================================================================== */

/* Exact qca_cld3_wcn7750.ko htc_rx_completion_handler (0x6ec34) +
 * htc_process_credit_rpt (0x730a0): 4B record hdr {id,len,pad16} + 4B {eid,cred,pad16}. */
uint32_t tb376fc_wcn_htc_parse_credit_trailer(
    const uint8_t *htc_pkt, size_t htc_len, uint8_t target_ep);

bool tb376fc_wcn_parse_vdev_start_resp(
    const uint8_t *htc_pkt, size_t htc_len,
    Tb376fcWcnVdevStartResp *out_resp);

bool tb376fc_wcn_parse_vdev_stopped(
    const uint8_t *htc_pkt, size_t htc_len,
    uint32_t *out_vdev_id);

bool tb376fc_wcn_parse_install_key_comp(
    const uint8_t *htc_pkt, size_t htc_len,
    Tb376fcWcnInstallKeyComp *out_comp);

bool tb376fc_wcn_parse_htt_peer_map(
    const uint8_t *htc_pkt, size_t htc_len,
    Tb376fcWcnHttPeerMap *out_map);

uint32_t tb376fc_wcn_parse_mgmt_tx_comp(
    const uint8_t *htc_pkt, size_t htc_len,
    Tb376fcWcnMgmtTxComp *out_comps, uint32_t max_comps);

bool tb376fc_wcn_parse_mgmt_rx(
    const uint8_t *htc_pkt, size_t htc_len,
    Tb376fcWcnMgmtRxFrame *out_frame);

/* ========================================================================== */
/* 6. HAL SRNG Data Plane Descriptor Codecs & RX Normalization                */
/* ========================================================================== */

void tb376fc_wcn_pack_wbm_idle_link(uint64_t link_desc_iova, uint8_t out_desc8[8]);
void tb376fc_wcn_pack_wbm_idle_link_ex(uint64_t link_desc_iova, uint32_t cookie, uint8_t out_desc8[8]);

void tb376fc_wcn_pack_tcl_data_cmd(
    uint64_t pkt_iova, uint16_t frame_len, uint32_t cookie,
    uint8_t vdev_id, uint8_t tid, uint8_t bank_id, uint8_t out_desc32[32]);

void tb376fc_wcn_pack_tcl_data_cmd_ex(
    uint64_t pkt_iova, uint16_t frame_len, uint32_t cookie,
    uint8_t vdev_id, uint8_t tid, uint8_t bank_id, uint32_t hlm_meta,
    uint8_t out_desc32[32]);

bool tb376fc_wcn_unpack_wbm_tx_comp(
    const uint8_t desc32[32], Tb376fcWcnWbmTxComp *out_comp);

bool tb376fc_wcn_unpack_reo_rx_desc(
    const uint8_t desc32[32], Tb376fcWcnRxRingDesc *out_desc);

bool tb376fc_wcn_unpack_wbm_rx_err_desc(
    const uint8_t desc32[32], Tb376fcWcnRxRingDesc *out_desc);

bool tb376fc_wcn_parse_hal_rx_desc(
    const uint8_t *rx_buf, size_t rx_buf_cap, Tb376fcWcnHalRxMeta *out_meta);

/* Security filter for RX Ethernet-II frames (blocks cleartext data & forged/unencrypted EAPOL post-auth) */
bool tb376fc_wcn_rx_frame_allowed(
    bool ok_meta,
    const Tb376fcWcnHalRxMeta *meta,
    uint16_t eth_type,
    bool is_auth,
    bool is_wpa2,
    bool fourway_complete);

/* Security filter for 802.11 Deauth/Disassoc frames under PMF (802.11w) */
bool tb376fc_wcn_pmf_mgmt_deauth_allowed(
    const uint8_t *frame,
    size_t frame_len,
    uint32_t rx_status,
    bool pmf_en,
    bool is_auth);

/* Normalize decapsulated payload (Eth-II / 802.3 SNAP / NativeWiFi) into Ethernet-II frame */
size_t tb376fc_wcn_normalize_rx_to_eth2(
    const uint8_t *raw_payload, size_t raw_len, uint8_t decap_format,
    uint8_t *out_eth, size_t out_cap);

/* Initialize 128B (non-QoS) or 512B (QoS) 128B-aligned REO queue descriptor */
void tb376fc_wcn_init_reo_qdesc(
    uint8_t *qdesc_buf, size_t qdesc_cap, bool is_qos, uint16_t ba_win_size);

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_WCN7750_DATAPATH_H */
