/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Live Bidirectional H4 HCI Translator & Multiplexer
 * Pure freestanding C11, 0 FP/SIMD, 0 libc builtins, bounded IOLog <= 230 B.
 */
#include "Tb376fcBtHciBridge.h"

volatile uint32_t tb376fc_bt_diag_flags = 0u;

/* Standard Bluetooth Core Spec HCI opcodes we track/translate */
#define HCI_OP_CREATE_CONNECTION        0x0405u
#define HCI_OP_DISCONNECT               0x0406u
#define HCI_OP_CREATE_CONN_CANCEL       0x0408u
#define HCI_OP_ACCEPT_CONNECTION_REQ    0x0409u
#define HCI_OP_REJECT_CONN_REQ          0x040Au
#define HCI_OP_LINK_KEY_REQ_REPLY       0x040Bu
#define HCI_OP_LINK_KEY_REQ_NEG_REPLY   0x040Cu
#define HCI_OP_PIN_CODE_REQ_REPLY       0x040Du
#define HCI_OP_PIN_CODE_REQ_NEG_REPLY   0x040Eu
#define HCI_OP_CHANGE_CONN_PKT_TYPE     0x040Fu
#define HCI_OP_AUTH_REQUESTED           0x0411u
#define HCI_OP_SET_CONN_ENCRYPTION      0x0413u
#define HCI_OP_REMOTE_NAME_REQ          0x0419u
#define HCI_OP_READ_REMOTE_FEATURES     0x041Bu
#define HCI_OP_READ_REMOTE_EXT_FEATURES 0x041Cu
#define HCI_OP_READ_REMOTE_VERSION      0x041Du
#define HCI_OP_SETUP_SYNC_CONN          0x0428u
#define HCI_OP_ACCEPT_SYNC_CONN         0x0429u
#define HCI_OP_REJECT_SYNC_CONN         0x042Au
#define HCI_OP_ENH_SETUP_SYNC_CONN      0x043Du
#define HCI_OP_ENH_ACCEPT_SYNC_CONN     0x043Eu
#define HCI_OP_IO_CAP_REQ_REPLY         0x042Bu
#define HCI_OP_USER_CONFIRM_REQ_REPLY   0x042Cu
#define HCI_OP_USER_CONFIRM_NEG_REPLY   0x042Du
#define HCI_OP_USER_PASSKEY_REPLY       0x042Eu
#define HCI_OP_USER_PASSKEY_NEG_REPLY   0x042Fu
#define HCI_OP_IO_CAP_NEG_REPLY         0x0434u
#define HCI_OP_SNIFF_MODE               0x0803u
#define HCI_OP_EXIT_SNIFF_MODE          0x0804u
#define HCI_OP_SWITCH_ROLE              0x080Bu
#define HCI_OP_WRITE_LINK_POLICY        0x080Du
#define HCI_OP_RESET                    0x0C03u
#define HCI_OP_WRITE_SCAN_ENABLE        0x0C1Au
#define HCI_OP_WRITE_VOICE_SETTING      0x0C26u
#define HCI_OP_WRITE_AUTO_FLUSH_TO      0x0C28u
#define HCI_OP_WRITE_SYNC_FLOW_CTRL     0x0C2Fu
#define HCI_OP_SET_C2H_FLOW_CTRL        0x0C31u
#define HCI_OP_HOST_BUFFER_SIZE         0x0C33u
#define HCI_OP_HOST_NUM_COMP_PKTS       0x0C35u
#define HCI_OP_WRITE_DEF_ERR_DATA_REP   0x0C5Bu
#define HCI_OP_SET_MIN_ENC_KEY_SIZE     0x0C84u
#define HCI_OP_READ_LOCAL_SUP_CMDS      0x1002u
#define HCI_OP_READ_BUFFER_SIZE         0x1005u
#define HCI_OP_READ_BD_ADDR             0x1009u
#define HCI_OP_READ_ENC_KEY_SIZE        0x1408u
#define HCI_OP_LE_SET_EVENT_MASK        0x2001u
#define HCI_OP_LE_READ_BUFFER_SIZE_V1   0x2002u
#define HCI_OP_LE_SET_RANDOM_ADDR       0x2005u
#define HCI_OP_LE_SET_SCAN_PARAMS       0x200Bu
#define HCI_OP_LE_SET_SCAN_ENABLE       0x200Cu
#define HCI_OP_LE_CREATE_CONNECTION     0x200Du
#define HCI_OP_LE_CREATE_CONN_CANCEL    0x200Eu
#define HCI_OP_LE_CLEAR_FAL             0x2010u
#define HCI_OP_LE_ADD_DEV_TO_FAL        0x2011u
#define HCI_OP_LE_REM_DEV_FROM_FAL      0x2012u
#define HCI_OP_LE_CONN_UPDATE           0x2013u
#define HCI_OP_LE_READ_REMOTE_FEATURES  0x2016u
#define HCI_OP_LE_START_ENCRYPTION      0x2019u
#define HCI_OP_LE_LTK_REQ_REPLY         0x201Au
#define HCI_OP_LE_LTK_REQ_NEG_REPLY     0x201Bu
#define HCI_OP_LE_REM_CONN_PARAM_REPLY  0x2020u
#define HCI_OP_LE_SET_PHY               0x2032u
#define HCI_OP_LE_EXT_MIN               0x2035u
#define HCI_OP_LE_SET_ADV_SET_RAND_ADDR 0x2035u
#define HCI_OP_LE_SET_EXT_ADV_PARAMS    0x2036u
#define HCI_OP_LE_SET_EXT_ADV_ENABLE    0x2039u
#define HCI_OP_LE_REMOVE_ADV_SET        0x203Cu
#define HCI_OP_LE_CLEAR_ADV_SETS        0x203Du
#define HCI_OP_LE_SET_EXT_SCAN_PARAMS   0x2041u
#define HCI_OP_LE_SET_EXT_SCAN_ENABLE   0x2042u
#define HCI_OP_LE_EXT_CREATE_CONNECTION 0x2043u
#define HCI_OP_LE_EXT_MAX               0x2046u
#define HCI_OP_LE_READ_BUFFER_SIZE_V2   0x2060u
#define TB376FC_BT_MAP_SWALLOW          0xFFFFu

/* Broadcom / Apple VSC opcodes verified against 24A446 bluetoothd */
#define BCM_OP_WRITE_BD_ADDR              0xFC01u
#define BCM_OP_SET_ENC_KEY_SIZE           0xFC16u /* _BCM_SetEncryptionKeySize @ 0x361b64 (parser 0x6e1e0) */
#define BCM_OP_UPDATE_BAUDRATE            0xFC18u
#define BCM_OP_WRITE_SCO_PCM_INT          0xFC1Cu
#define BCM_OP_WRITE_PCM_DATA_FMT         0xFC1Eu
#define BCM_OP_SET_SLEEPMODE              0xFC27u
#define BCM_OP_WRITE_HI_PRIO_CONN         0xFC57u /* _BCM_WriteHiPrioConn / SetPriorityLe (parser 0x6e1e0) */
#define BCM_OP_WRITE_PCM_CONFIG           0xFC61u /* _BCM_WritePCMConfig @ 0x33cdf4 (parser 0x6e1e0) */
#define BCM_OP_WRITE_I2S_PCM_CONFIG       0xFC6Du /* _BCM_WriteI2sPcmConfig @ 0x33d0f4 (parser 0x6e1e0) */
#define BCM_OP_WRITE_WBS_ENABLE           0xFC7Eu /* _BCM_WriteWBSEnable @ 0x33c96c (hci<=8, parser 0x6e1e0) */
#define BCM_OP_WRITE_WBS_ENABLE_V2        0xFD02u /* _BCM_WriteWBSEnable @ 0x33c940 (hci>8, parser 0x6e1e0) */
#define BCM_OP_WRITE_DYN_ROUTE_CHANGE     0xFC83u /* _BCM_WriteDynRouteChange @ 0x33d268 (parser 0x6e1e0) */
#define BCM_OP_OLYMPIC_COMMON_VSC         0xFCE2u /* Apple/Broadcom Olympic sub-opcoded VSC family (24A446) */
#define BCM_FCE2_SUB_WRITE_LE_SETTINGS    0x0Bu   /* _BCM_OlympicWriteLESettings (Empty, 0B) */
#define BCM_FCE2_SUB_READ_PROF_STATS      0x0Du   /* _BCM_OlympicReadProfilingStats (0x337ea0, 8B = 4x u16) */
#define BCM_FCE2_SUB_COUNTRY_CODE_SEL     0x13u   /* _BCM_OlympicCountryCodeSel (RF table + 4B readback -> UNSUP) */
#define BCM_FCE2_SUB_ANTENNA_PREF         0x15u   /* _BCM_OlympicAntennaPreference (dual-ant HW -> UNSUP) */
#define BCM_FCE2_SUB_SET_MIN_AFH_LE_CH    0x1Cu   /* _BCM_OlympicSetMinAFHLeChannels (Empty, 0B) */
#define BCM_FCE2_SUB_SET_SAR_LOCATION     0x26u   /* _BCM_OlympicSetSARLocation (RF SAR table -> UNSUP) */
#define BCM_FCE2_SUB_ENABLE_HOST_WAKE_REP 0x2Au   /* _BCM_EnableHostWakeReport (Empty, 0B) */
#define BCM_FCE2_SUB_SET_EXT_SCAN_LIMITS  0x2Cu   /* _BCM_OlympicSetExtendedScanLimits (ByteStream >=2B, 4B) */
#define BCM_FCE2_SUB_GET_EXT_ADV_DROPPED  0x2Du   /* _BCM_OlympicGetExtendedAdvNumDropped (0xcb1bc, 4B u32) */
#define BCM_OP_LE_META_VSC                0xFCE9u /* sub=0x34/0x4A/0x5C/0x62 -> 0x2011 FAL; HW offloads -> UNSUP */
#define BCM_FCE9_SUB_ENABLE_FEATURES      0x01u   /* _BCM_LEMetaEnableFeatures (HW offload mask -> UNSUP) */
#define BCM_FCE9_SUB_ADD_IRK              0x02u   /* _BCM_LEMetaAddIrk (HW IRK offload -> UNSUP) */
#define BCM_FCE9_SUB_PCF_SERVICE_UUID     0x05u   /* _BCM_LEMetaPCFServiceUUID (HW PCF filter -> UNSUP) */
#define BCM_FCE9_SUB_CLEAR_MATCH_RULES    0x1Eu   /* _BCM_LEMetaClearAllMatchingRules (HW filter -> UNSUP) */
#define BCM_FCE9_SUB_MATCH_ADDR_LIST      0x35u   /* _BCM_LEMetaMatchingAddressList (HW filter -> UNSUP) */
#define BCM_FCE9_SUB_ADV_MATCH_RULE_V2    0x37u   /* _BCM_LEMetaAdvMatchingRuleEnhanced(V2) (HW filter -> UNSUP) */
#define APPLE_OP_VSC_FD3C                 0xFD3Cu /* _BCM_EmptyEventParser (0x6e1e0) */
#define APPLE_OP_VSC_FD47                 0xFD47u /* _BCM_EmptyEventParser (0x6e1e0), sent before 0xFE37 */
#define BCM_OP_LE_WRITE_REM_PUB_ADDR      0xFD82u /* _BCM_LEWriteRemotePublicAddress @ 0x33c4cc (parser 0x6e1e0) */
#define BCM_OP_LE_SET_PRIO_THRESH         0xFDC1u /* _BCM_LeSetPrioritizationThreshold @ 0x355690 (parser 0x6e1e0) */
#define BCM_OP_READ_PROP_LOCAL_FEATURES   0xFDDAu /* _BCM_ProprietaryLocalFeaturesEventParser @ 0x338078 (4 B mask) */
#define APPLE_OP_VSC_FDFD                 0xFDFDu /* _BCM_EmptyEventParser (0x6e1e0) */
#define BCM_OP_READ_PROP_REMOTE_FEATURES  0xFE0Au /* _BCM_ProprietaryRemoteFeaturesEventParser @ 0x338188 (hdl2 + feat4) */
#define BCM_OP_OLYMPIC_LE_SET_SCAN_ENABLE 0xFE29u /* _BCM_OlympicLESetScanEnable @ 0xea3ec (parser 0x6e1e0) -> 0x2042 */
#define BCM_OP_OLYMPIC_SCAN_POST_FE2A     0xFE2Au /* leScanStartedCb @ 0xa214c (parser 0x6e1e0) */
#define BCM_OP_MATCH_TABLE_CONFIG         0xFE2Cu /* _BCM_MatchTableConfig (sub=0x03 HW MatchTable -> UNSUP) */
#define BCM_FE2C_SUB_MATCH_TABLE_CONFIG   0x03u
#define BCM_OP_OLYMPIC_LE_SET_SCAN_PARAMS 0xFE37u /* _BCM_OlympicLESetScanParametersMultiCore @ 0xe9698 (parser 0x6e1e0) -> 0x2041 */
#define BCM_OP_OLYMPIC_READ_SCAN_STATS    0xFE3Bu /* single call site @ 0x351c98, parser 0x339b34: exact 40 zero B -> b.eq 0x33a474 -> OI_OK! */
#define BCM_OP_HRB_CREATE_CONNECTION      0xFE56u /* _BCM_HRBCreateConnection -> standard 0x0405 (CS->CC!) */
#define APPLE_OP_VSC_FFF2                 0xFFF2u /* parser 0x6e1e0 (5 callers) & 0x338c5c (reads 2 B uint16) */

/* Qualcomm WCN7750 controller diag-over-ACL handle (Linux hci_qca.c: 0x0EDC) */
#define QCA_DIAG_ACL_HANDLE               0x0EDCu

/* HCI Events */
#define HCI_EVT_INQUIRY_COMPLETE          0x01u
#define HCI_EVT_INQUIRY_RESULT            0x02u
#define HCI_EVT_CONN_COMPLETE             0x03u
#define HCI_EVT_CONN_REQUEST              0x04u
#define HCI_EVT_DISCONN_COMPLETE          0x05u
#define HCI_EVT_AUTH_COMPLETE             0x06u
#define HCI_EVT_REMOTE_NAME_COMPLETE      0x07u
#define HCI_EVT_ENCRYPTION_CHANGE         0x08u
#define HCI_EVT_READ_REMOTE_FEAT_COMP     0x0Bu
#define HCI_EVT_READ_REMOTE_VER_COMP      0x0Cu
#define HCI_EVT_CMD_COMPLETE              0x0Eu
#define HCI_EVT_CMD_STATUS                0x0Fu
#define HCI_EVT_HARDWARE_ERROR            0x10u
#define HCI_EVT_ROLE_CHANGE               0x12u
#define HCI_EVT_NUM_COMPLETED_PKTS        0x13u
#define HCI_EVT_LINK_KEY_REQ              0x17u
#define HCI_EVT_LINK_KEY_NOTIFY           0x18u
#define HCI_EVT_DATA_BUF_OVERFLOW         0x1Au
#define HCI_EVT_INQUIRY_RESULT_RSSI       0x22u
#define HCI_EVT_READ_REMOTE_EXT_FEAT      0x23u
#define HCI_EVT_SYNC_CONN_COMPLETE        0x2Cu
#define HCI_EVT_SYNC_CONN_CHANGED         0x2Du
#define HCI_EVT_EXT_INQUIRY_RESULT        0x2Fu
#define HCI_EVT_ENC_KEY_REFRESH           0x30u
#define HCI_EVT_IO_CAP_REQ                0x31u
#define HCI_EVT_IO_CAP_RESP               0x32u
#define HCI_EVT_USER_CONFIRM_REQ          0x33u
#define HCI_EVT_SIMPLE_PAIRING_COMPLETE   0x36u
#define HCI_EVT_LE_META                   0x3Eu
#define HCI_EVT_ENCRYPTION_CHANGE_V2      0x59u
#define HCI_EVT_VENDOR_SPECIFIC           0xFFu
#define HCI_LE_SUBEVT_CONN_COMPLETE       0x01u
#define HCI_LE_SUBEVT_ADV_REPORT          0x02u
#define HCI_LE_SUBEVT_CONN_UPDATE_COMP    0x03u
#define HCI_LE_SUBEVT_READ_REM_FEAT       0x04u
#define HCI_LE_SUBEVT_LTK_REQ             0x05u
#define HCI_LE_SUBEVT_ENH_CONN_COMPLETE   0x0Au
#define HCI_LE_SUBEVT_PHY_UPDATE_COMP     0x0Cu
#define HCI_LE_SUBEVT_EXT_ADV_REPORT      0x0Du
#define HCI_LE_SUBEVT_ENH_CONN_COMPLETE_V2 0x29u

static void br_zero(void *dst, size_t n) {
    uint8_t *p = (uint8_t *)dst;
    for (size_t i = 0u; i < n; ++i) {
        p[i] = 0u;
    }
}

static void br_copy(void *dst, const void *src, size_t n) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    for (size_t i = 0u; i < n; ++i) {
        d[i] = s[i];
    }
}

static uint16_t br_rd_le16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint64_t br_rd_le64(const uint8_t *p) {
    uint64_t v = 0ull;
    for (unsigned i = 0u; i < 8u; ++i) {
        v |= ((uint64_t)p[i]) << (i * 8u);
    }
    return v;
}

static void br_wr_le16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void br_wr_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static void br_wr_le64(uint8_t *p, uint64_t v) {
    for (unsigned i = 0u; i < 8u; ++i) {
        p[i] = (uint8_t)((v >> (i * 8u)) & 0xFFull);
    }
}

static void cc_map_push(uint16_t *q, uint8_t *head, uint8_t *count, uint16_t orig_op) {
    if (*count < TB376FC_BT_BRIDGE_CC_MAP_CAP) {
        const uint8_t idx = (uint8_t)((*head + *count) % TB376FC_BT_BRIDGE_CC_MAP_CAP);
        q[idx] = orig_op;
        (*count)++;
    } else {
        /* Overwrite oldest on overflow so FIFO stays bounded */
        q[*head] = orig_op;
        *head = (uint8_t)((*head + 1u) % TB376FC_BT_BRIDGE_CC_MAP_CAP);
    }
}

static uint16_t cc_map_pop(uint16_t *q, uint8_t *head, uint8_t *count) {
    if (*count == 0u) return 0u;
    const uint16_t orig_op = q[*head];
    *head = (uint8_t)((*head + 1u) % TB376FC_BT_BRIDGE_CC_MAP_CAP);
    (*count)--;
    return orig_op;
}

static void fal_map_push(Tb376fcBtHciBridge *br, uint16_t orig_op, uint8_t subop) {
    if (br->map_fal_add_count < TB376FC_BT_BRIDGE_CC_MAP_CAP) {
        const uint8_t idx = (uint8_t)((br->map_fal_add_head + br->map_fal_add_count) %
                                      TB376FC_BT_BRIDGE_CC_MAP_CAP);
        br->map_fal_add_q[idx] = orig_op;
        br->map_fal_subop_q[idx] = subop;
        br->map_fal_add_count++;
    } else {
        br->map_fal_add_q[br->map_fal_add_head] = orig_op;
        br->map_fal_subop_q[br->map_fal_add_head] = subop;
        br->map_fal_add_head = (uint8_t)((br->map_fal_add_head + 1u) % TB376FC_BT_BRIDGE_CC_MAP_CAP);
    }
}

static uint16_t fal_map_pop(Tb376fcBtHciBridge *br, uint8_t *out_subop) {
    if (out_subop) *out_subop = 0u;
    if (br->map_fal_add_count == 0u) return 0u;
    const uint16_t orig_op = br->map_fal_add_q[br->map_fal_add_head];
    if (out_subop) *out_subop = br->map_fal_subop_q[br->map_fal_add_head];
    br->map_fal_add_head = (uint8_t)((br->map_fal_add_head + 1u) % TB376FC_BT_BRIDGE_CC_MAP_CAP);
    br->map_fal_add_count--;
    return orig_op;
}

static int should_log_err_tuple(Tb376fcBtHciBridge *br, uint32_t key) {
    for (uint32_t i = 0u; i < br->err_track_count; ++i) {
        if (br->err_track[i].key == key) {
            br->err_track[i].count++;
            return (br->err_track[i].count <= 4u) ? 1 : 0;
        }
    }
    if (br->err_track_count < TB376FC_BT_BRIDGE_MAX_ERR_TRACK) {
        br->err_track[br->err_track_count].key = key;
        br->err_track[br->err_track_count].count = 1u;
        br->err_track_count++;
        return 1;
    }
    return 0;
}

/* Tiny integer-only formatter for bounded [tb376fc-bt] logs (no snprintf dependency) */
typedef struct BrStrBuf {
    char   buf[200];
    size_t pos;
} BrStrBuf;

static void sb_init(BrStrBuf *sb) {
    sb->pos = 0u;
    sb->buf[0] = '\0';
}

static void sb_puts(BrStrBuf *sb, const char *s) {
    if (!s) return;
    while (*s && sb->pos + 1u < sizeof(sb->buf)) {
        sb->buf[sb->pos++] = *s++;
    }
    sb->buf[sb->pos] = '\0';
}

static void sb_puthex(BrStrBuf *sb, uint32_t v, unsigned digits) {
    static const char kHex[] = "0123456789abcdef";
    for (unsigned i = 0u; i < digits && sb->pos + 1u < sizeof(sb->buf); ++i) {
        unsigned shift = (digits - 1u - i) * 4u;
        sb->buf[sb->pos++] = kHex[(v >> shift) & 0xFu];
    }
    sb->buf[sb->pos] = '\0';
}

static void sb_putu32(BrStrBuf *sb, uint32_t v) {
    char tmp[12];
    unsigned n = 0u;
    if (v == 0u) {
        tmp[n++] = '0';
    } else {
        while (v > 0u && n < sizeof(tmp)) {
            tmp[n++] = (char)('0' + (v % 10u));
            v /= 10u;
        }
    }
    while (n > 0u && sb->pos + 1u < sizeof(sb->buf)) {
        sb->buf[sb->pos++] = tmp[--n];
    }
    sb->buf[sb->pos] = '\0';
}

static void br_emit_log(Tb376fcBtHciBridge *br, const char *line) {
    if (br && br->log_fn && line) {
        br->log_fn(br->log_ctx, line);
    }
}

static void rb_init(Tb376fcBtRingBuf *rb, uint8_t *storage, uint32_t cap) {
    rb->buf = storage;
    rb->cap = cap;
    rb->head = 0u;
    rb->tail = 0u;
    rb->count = 0u;
    rb->drops = 0u;
}

static void rb_reset(Tb376fcBtRingBuf *rb) {
    rb->head = 0u;
    rb->tail = 0u;
    rb->count = 0u;
}

static uint32_t rb_push_all(Tb376fcBtRingBuf *rb, const uint8_t *data, uint32_t len) {
    if (!rb || !rb->buf || !data || len == 0u) return 0u;
    if (len > rb->cap - rb->count) {
        rb->drops++;
        return 0u;
    }
    for (uint32_t i = 0u; i < len; ++i) {
        rb->buf[rb->head] = data[i];
        rb->head++;
        if (rb->head == rb->cap) rb->head = 0u;
    }
    rb->count += len;
    return len;
}

static size_t rb_pop(Tb376fcBtRingBuf *rb, uint8_t *out, size_t max_len) {
    if (!rb || !rb->buf || !out || max_len == 0u || rb->count == 0u) return 0u;
    size_t n = (size_t)rb->count;
    if (n > max_len) n = max_len;
    for (size_t i = 0u; i < n; ++i) {
        out[i] = rb->buf[rb->tail];
        rb->tail++;
        if (rb->tail == rb->cap) rb->tail = 0u;
    }
    rb->count -= (uint32_t)n;
    return n;
}

static uint8_t rb_peek_at(const Tb376fcBtRingBuf *rb, uint32_t off) {
    uint32_t idx = rb->tail + off;
    if (idx >= rb->cap) idx -= rb->cap;
    return rb->buf[idx];
}

static void reasm_reset(Tb376fcBtH4Reasm *r) {
    r->len = 0u;
    r->expected = 0u;
    r->in_pkt = 0u;
    r->discarding = 0u;
    r->discard_rem = 0u;
}

static uint32_t h4_header_len(uint8_t h4_type) {
    switch (h4_type) {
    case TB376FC_BT_BRIDGE_H4_CMD: return 4u; /* type + op(2) + plen(1) */
    case TB376FC_BT_BRIDGE_H4_ACL: return 5u; /* type + handle(2) + len(2) */
    case TB376FC_BT_BRIDGE_H4_SCO: return 4u; /* type + handle(2) + len(1) */
    case TB376FC_BT_BRIDGE_H4_EVT: return 3u; /* type + evt(1) + plen(1) */
    case TB376FC_BT_BRIDGE_H4_ISO: return 5u; /* type + handle(2) + len14(2) */
    default: return 0u;
    }
}

static uint32_t h4_payload_len(const uint8_t *hdr) {
    switch (hdr[0]) {
    case TB376FC_BT_BRIDGE_H4_CMD: return (uint32_t)hdr[3];
    case TB376FC_BT_BRIDGE_H4_ACL: return (uint32_t)br_rd_le16(hdr + 3u);
    case TB376FC_BT_BRIDGE_H4_SCO: return (uint32_t)hdr[3];
    case TB376FC_BT_BRIDGE_H4_EVT: return (uint32_t)hdr[2];
    case TB376FC_BT_BRIDGE_H4_ISO: return (uint32_t)(br_rd_le16(hdr + 3u) & 0x3FFFu);
    default: return 0u;
    }
}

static uint32_t push_cmd_complete(
    Tb376fcBtHciBridge *br,
    uint16_t opcode,
    uint8_t status,
    const uint8_t *extra,
    uint8_t extra_len) {
    uint8_t evt[260];
    if (extra_len > 251u) extra_len = 251u;
    evt[0] = TB376FC_BT_BRIDGE_H4_EVT;
    evt[1] = HCI_EVT_CMD_COMPLETE;
    evt[2] = (uint8_t)(4u + extra_len);
    evt[3] = 0x01u; /* Num_HCI_Command_Packets */
    br_wr_le16(evt + 4u, opcode);
    evt[6] = status;
    if (extra && extra_len > 0u) {
        br_copy(evt + 7u, extra, extra_len);
    }
    const uint32_t total = 7u + (uint32_t)extra_len;
    const uint32_t pushed = rb_push_all(&br->host_rx_q, evt, total);
    if (pushed > 0u) br->host_rx_pkts++;
    return pushed;
}

static uint32_t push_cmd_status(
    Tb376fcBtHciBridge *br,
    uint16_t opcode,
    uint8_t status) {
    uint8_t evt[7];
    evt[0] = TB376FC_BT_BRIDGE_H4_EVT;
    evt[1] = HCI_EVT_CMD_STATUS;
    evt[2] = 4u;
    evt[3] = status;
    evt[4] = 0x01u; /* Num_HCI_Command_Packets */
    br_wr_le16(evt + 5u, opcode);
    const uint32_t pushed = rb_push_all(&br->host_rx_q, evt, sizeof(evt));
    if (pushed > 0u) br->host_rx_pkts++;
    return pushed;
}

/* Audited Broadcom/Apple radio/offload hardware VSCs that WCN7750 does NOT implement:
 * MUST keep returning HCI status=0x01 (Unknown HCI Command + 4B {subop,0,0,0}) and
 * NEVER be spoofed as 0x00, while suppressing repetitive [diag] vsc-unk boot spam. */
static int is_known_unsupported_bcm_hw_vsc(uint16_t opcode, uint8_t subop) {
    if (opcode == BCM_OP_OLYMPIC_COMMON_VSC) {
        return (subop == BCM_FCE2_SUB_COUNTRY_CODE_SEL ||
                subop == BCM_FCE2_SUB_ANTENNA_PREF ||
                subop == BCM_FCE2_SUB_SET_SAR_LOCATION);
    }
    if (opcode == BCM_OP_LE_META_VSC) {
        return (subop == BCM_FCE9_SUB_ENABLE_FEATURES ||
                subop == BCM_FCE9_SUB_ADD_IRK ||
                subop == BCM_FCE9_SUB_PCF_SERVICE_UUID ||
                subop == BCM_FCE9_SUB_CLEAR_MATCH_RULES ||
                subop == BCM_FCE9_SUB_MATCH_ADDR_LIST ||
                subop == BCM_FCE9_SUB_ADV_MATCH_RULE_V2);
    }
    if (opcode == BCM_OP_MATCH_TABLE_CONFIG) {
        return (subop == BCM_FE2C_SUB_MATCH_TABLE_CONFIG);
    }
    return 0;
}

static void record_vsc(
    Tb376fcBtHciBridge *br,
    uint16_t opcode,
    uint8_t plen,
    uint8_t subop,
    uint8_t status_sent,
    int quiet_known_unsup) {
    br->vsc_intercepted++;
    if (quiet_known_unsup) {
        br->vsc_known_unsupported++;
    }
    for (uint32_t i = 0u; i < br->vsc_log_count; ++i) {
        if (br->vsc_log[i].opcode == opcode && br->vsc_log[i].subop == subop) {
            br->vsc_log[i].count++;
            return;
        }
    }
    if (br->vsc_log_count < TB376FC_BT_BRIDGE_MAX_VSC_TRACK) {
        Tb376fcBtVscRecord *rec = &br->vsc_log[br->vsc_log_count++];
        rec->opcode = opcode;
        rec->plen = plen;
        rec->status_sent = status_sent;
        rec->subop = subop;
        rec->count = 1u;

        if (quiet_known_unsup) {
            return;
        }
        BrStrBuf sb;
        sb_init(&sb);
        if (status_sent != 0x00u) {
            sb_puts(&sb, "[tb376fc-bt][diag] vsc-unk #");
        } else {
            sb_puts(&sb, "[tb376fc-bt][vsc] #");
        }
        sb_putu32(&sb, br->vsc_log_count);
        sb_puts(&sb, " op=0x");
        sb_puthex(&sb, opcode, 4u);
        sb_puts(&sb, " plen=");
        sb_putu32(&sb, plen);
        sb_puts(&sb, " sub=0x");
        sb_puthex(&sb, subop, 2u);
        sb_puts(&sb, " reply_st=0x");
        sb_puthex(&sb, status_sent, 2u);
        br_emit_log(br, sb.buf);
    }
}

static void inject_static_random_addr_if_needed(Tb376fcBtHciBridge *br) {
    if (br->has_random_addr) return;
    uint8_t cmd[10];
    cmd[0] = TB376FC_BT_BRIDGE_H4_CMD;
    br_wr_le16(cmd + 1u, HCI_OP_LE_SET_RANDOM_ADDR);
    cmd[3] = 6u;
    br_copy(cmd + 4u, br->local_bd_addr, 6u);
    /* Static random address: two MSBs of MSB byte (byte 5 in LSB order) must be 11b */
    cmd[9] |= 0xC0u;
    cmd[4] ^= 0x5Au;
    if (rb_push_all(&br->uart_tx_q, cmd, sizeof(cmd)) == sizeof(cmd)) {
        br->uart_tx_pkts++;
        br->has_random_addr = 1u;
        br->swallow_random_addr_cc++;
    }
}

static void sanitize_ext_scan_params(
    const Tb376fcBtHciBridge *br,
    uint8_t own_addr_type,
    uint8_t filter_policy,
    uint8_t scan_type,
    uint16_t interval,
    uint16_t window,
    uint8_t force_yield_wifi,
    uint8_t *out_own,
    uint8_t *out_fp,
    uint8_t *out_type,
    uint16_t *out_iv,
    uint16_t *out_win) {
    if (own_addr_type > 3u) own_addr_type = 1u;
    if ((tb376fc_bt_diag_flags & 0x40u) != 0u) own_addr_type = 0u;
    if (filter_policy > 3u) filter_policy = 0u;
    if (scan_type > 1u) scan_type = 1u;
    if (interval < 0x0004u) interval = 0x0140u;
    if (window < 0x0004u) window = 0x0010u;
    if (window > interval) window = interval;

    if ((tb376fc_bt_diag_flags & 0x4000u) == 0u) {
        /* 2.4 GHz Wi-Fi/BT coex guard (WCN7750 single-radio, coex=2 FREERUN):
         *  - Background / Wi-Fi yield (force_yield_wifi != 0, 0xFE29 bit6=0x40):
         *    strictly PASSIVE (type=0), iv >= 0x01E0 (300 ms), win <= 0x0010 (10 ms) -> <= 3.3%.
         *  - Foreground (force_yield_wifi == 0, Settings > Bluetooth open):
         *    preserve host-requested Active (type=1) or Passive (type=0) so SCAN_RSP-named
         *    BLE mice/keyboards are discovered, while strictly capping duty cycle <= 5.0%
         *    (iv >= 0x0140 200 ms, win <= 0x0010 10 ms). */
        if (force_yield_wifi != 0u) {
            scan_type = 0u;
        }
        const uint16_t min_iv = (force_yield_wifi != 0u) ? 0x01E0u : 0x0140u;
        if (interval < min_iv) interval = min_iv;
        uint16_t max_win = (uint16_t)((uint32_t)interval / 20u); /* <= 5.0% duty cycle */
        if (max_win > 0x0010u) max_win = 0x0010u;
        if (max_win < 0x0004u) max_win = 0x0004u;
        if (window > max_win) window = max_win;
    } else if (br->le_conn_count > 0u) {
        if (interval < 0x0060u) interval = 0x0060u;
        const uint16_t max_win = (uint16_t)(interval / 3u);
        if (window > max_win) window = (max_win >= 0x0010u) ? max_win : 0x0010u;
        if (window > 0x0020u) window = 0x0020u;
    } else {
        const uint16_t max_win = (uint16_t)(interval / 2u);
        if (window > max_win && max_win >= 0x0010u) window = max_win;
    }

    *out_own = own_addr_type;
    *out_fp = filter_policy;
    *out_type = scan_type;
    *out_iv = interval;
    *out_win = window;
}

static uint32_t push_ext_scan_enable_to_orne(
    Tb376fcBtHciBridge *br,
    uint8_t en,
    uint8_t fdup,
    uint16_t dur,
    uint16_t per,
    uint16_t map_op) {
    uint8_t xcmd[10];
    xcmd[0] = TB376FC_BT_BRIDGE_H4_CMD;
    br_wr_le16(xcmd + 1u, HCI_OP_LE_SET_EXT_SCAN_ENABLE);
    xcmd[3] = 6u;
    xcmd[4] = en;
    xcmd[5] = fdup;
    br_wr_le16(xcmd + 6u, dur);
    br_wr_le16(xcmd + 8u, per);
    if (rb_push_all(&br->uart_tx_q, xcmd, sizeof(xcmd)) == sizeof(xcmd)) {
        br->uart_tx_pkts++;
        br->ext_le_active = 1u;
        cc_map_push(br->map_ext_scan_enable_q,
                    &br->map_ext_scan_enable_head,
                    &br->map_ext_scan_enable_count,
                    map_op);
        return 1u;
    }
    return 0u;
}

static uint32_t send_ext_scan_params_to_orne_ex(
    Tb376fcBtHciBridge *br,
    uint16_t orig_op,
    uint8_t own_addr_type,
    uint8_t filter_policy,
    uint8_t scan_type,
    uint16_t interval,
    uint16_t window,
    uint8_t force_yield_wifi,
    int swallow_cc) {
    sanitize_ext_scan_params(br, own_addr_type, filter_policy, scan_type, interval, window,
                             force_yield_wifi,
                             &own_addr_type, &filter_policy, &scan_type, &interval, &window);

    if (own_addr_type == 1u || own_addr_type == 3u) {
        inject_static_random_addr_if_needed(br);
    }

    uint8_t xcmd[12];
    xcmd[0] = TB376FC_BT_BRIDGE_H4_CMD;
    br_wr_le16(xcmd + 1u, HCI_OP_LE_SET_EXT_SCAN_PARAMS);
    xcmd[3] = 8u;
    xcmd[4] = own_addr_type;
    xcmd[5] = filter_policy;
    xcmd[6] = 0x01u; /* LE 1M PHY */
    xcmd[7] = scan_type;
    br_wr_le16(xcmd + 8u, interval);
    br_wr_le16(xcmd + 10u, window);
    if (rb_push_all(&br->uart_tx_q, xcmd, sizeof(xcmd)) == sizeof(xcmd)) {
        br->uart_tx_pkts++;
        br->ext_le_active = 1u;
        br->le_scan_params_set = 1u;
        br->le_scan_last_valid = 1u;
        br->le_scan_last_own = own_addr_type;
        br->le_scan_last_fp = filter_policy;
        br->le_scan_last_type = scan_type;
        br->le_scan_last_iv = interval;
        br->le_scan_last_win = window;
        cc_map_push(br->map_ext_scan_params_q,
                    &br->map_ext_scan_params_head,
                    &br->map_ext_scan_params_count,
                    swallow_cc ? TB376FC_BT_MAP_SWALLOW : orig_op);
        if (!swallow_cc) {
            br->ext_scan_translated++;
        }
        return 1u;
    }
    return 0u;
}

static uint32_t send_ext_scan_params_to_orne(
    Tb376fcBtHciBridge *br,
    uint16_t orig_op,
    uint8_t own_addr_type,
    uint8_t filter_policy,
    uint8_t scan_type,
    uint16_t interval,
    uint16_t window,
    int swallow_cc) {
    return send_ext_scan_params_to_orne_ex(br, orig_op, own_addr_type, filter_policy,
                                           scan_type, interval, window, 0u, swallow_cc);
}

static void replay_pending_adv_rand_addr(Tb376fcBtHciBridge *br, uint8_t adv_hdl) {
    if (!br || adv_hdl >= TB376FC_BT_BRIDGE_MAX_ADV_HDLS) return;
    const uint16_t bit = (uint16_t)(1u << adv_hdl);
    if ((br->ext_adv_pending_rand_mask & bit) == 0u) return;

    uint8_t cmd[11];
    cmd[0] = TB376FC_BT_BRIDGE_H4_CMD;
    br_wr_le16(cmd + 1u, HCI_OP_LE_SET_ADV_SET_RAND_ADDR);
    cmd[3] = 7u;
    cmd[4] = adv_hdl;
    br_copy(cmd + 5u, br->ext_adv_pending_rand_addr[adv_hdl], 6u);
    if (rb_push_all(&br->uart_tx_q, cmd, sizeof(cmd)) == sizeof(cmd)) {
        br->uart_tx_pkts++;
        br->swallow_ext_adv_rand_addr_cc++;
        br->adv_rand_replayed++;
        br->ext_adv_pending_rand_mask &= (uint16_t)(~bit);
        if (br->pair_log_budget > 0u) {
            br->pair_log_budget--;
            BrStrBuf sb;
            sb_init(&sb);
            sb_puts(&sb, "[tb376fc-bt][adv] replayed 0x2035 hdl=");
            sb_putu32(&sb, adv_hdl);
            br_emit_log(br, sb.buf);
        }
    }
}

static int is_pairing_or_conn_cmd(uint16_t op) {
    return (op == HCI_OP_CREATE_CONNECTION ||
            op == HCI_OP_DISCONNECT ||
            op == HCI_OP_CREATE_CONN_CANCEL ||
            op == HCI_OP_ACCEPT_CONNECTION_REQ ||
            op == HCI_OP_REJECT_CONN_REQ ||
            op == HCI_OP_LINK_KEY_REQ_REPLY ||
            op == HCI_OP_LINK_KEY_REQ_NEG_REPLY ||
            op == HCI_OP_PIN_CODE_REQ_REPLY ||
            op == HCI_OP_PIN_CODE_REQ_NEG_REPLY ||
            op == HCI_OP_CHANGE_CONN_PKT_TYPE ||
            op == HCI_OP_AUTH_REQUESTED ||
            op == HCI_OP_SET_CONN_ENCRYPTION ||
            op == HCI_OP_REMOTE_NAME_REQ ||
            op == HCI_OP_READ_REMOTE_FEATURES ||
            op == HCI_OP_READ_REMOTE_EXT_FEATURES ||
            op == HCI_OP_READ_REMOTE_VERSION ||
            op == HCI_OP_SETUP_SYNC_CONN ||
            op == HCI_OP_ACCEPT_SYNC_CONN ||
            (op >= HCI_OP_IO_CAP_REQ_REPLY && op <= HCI_OP_IO_CAP_NEG_REPLY) ||
            op == HCI_OP_SNIFF_MODE ||
            op == HCI_OP_EXIT_SNIFF_MODE ||
            op == HCI_OP_SWITCH_ROLE ||
            op == HCI_OP_WRITE_LINK_POLICY ||
            op == HCI_OP_WRITE_AUTO_FLUSH_TO ||
            op == HCI_OP_SET_MIN_ENC_KEY_SIZE ||
            op == HCI_OP_READ_ENC_KEY_SIZE ||
            op == HCI_OP_LE_CREATE_CONNECTION ||
            op == HCI_OP_LE_CREATE_CONN_CANCEL ||
            op == HCI_OP_LE_CLEAR_FAL ||
            op == HCI_OP_LE_ADD_DEV_TO_FAL ||
            op == HCI_OP_LE_REM_DEV_FROM_FAL ||
            op == HCI_OP_LE_CONN_UPDATE ||
            op == HCI_OP_LE_READ_REMOTE_FEATURES ||
            op == HCI_OP_LE_START_ENCRYPTION ||
            op == HCI_OP_LE_LTK_REQ_REPLY ||
            op == HCI_OP_LE_LTK_REQ_NEG_REPLY ||
            op == HCI_OP_LE_REM_CONN_PARAM_REPLY ||
            op == HCI_OP_LE_EXT_CREATE_CONNECTION);
}

static void log_diag_tx_cmd(
    Tb376fcBtHciBridge *br,
    uint16_t op,
    const uint8_t *p,
    uint8_t plen) {
    if (br->diag_log_budget == 0u) return;
    br->diag_log_budget--;
    BrStrBuf sb;
    sb_init(&sb);
    sb_puts(&sb, "[tb376fc-bt][diag] tx op=0x");
    sb_puthex(&sb, op, 4u);
    sb_puts(&sb, " len=");
    sb_putu32(&sb, plen);
    if ((op == HCI_OP_CREATE_CONNECTION || op == BCM_OP_HRB_CREATE_CONNECTION) && p && plen >= 13u) {
        sb_puts(&sb, " bd=");
        sb_puthex(&sb, p[5], 2u);
        sb_puts(&sb, ":");
        sb_puthex(&sb, p[4], 2u);
        sb_puts(&sb, ":");
        sb_puthex(&sb, p[0], 2u);
        sb_puts(&sb, " rsw=");
        sb_putu32(&sb, p[12]);
    } else if (op == HCI_OP_DISCONNECT && p && plen >= 3u) {
        sb_puts(&sb, " hdl=0x");
        sb_puthex(&sb, br_rd_le16(p), 4u);
        sb_puts(&sb, " rsn=0x");
        sb_puthex(&sb, p[2], 2u);
    } else if ((op == HCI_OP_ACCEPT_CONNECTION_REQ || op == HCI_OP_SWITCH_ROLE) && p && plen >= 7u) {
        sb_puts(&sb, " bd=");
        sb_puthex(&sb, p[5], 2u);
        sb_puts(&sb, ":");
        sb_puthex(&sb, p[4], 2u);
        sb_puts(&sb, "..");
        sb_puthex(&sb, p[0], 2u);
        sb_puts(&sb, " role=");
        sb_putu32(&sb, p[6]);
    } else if (op == HCI_OP_CHANGE_CONN_PKT_TYPE && p && plen >= 4u) {
        sb_puts(&sb, " hdl=0x");
        sb_puthex(&sb, br_rd_le16(p), 4u);
        sb_puts(&sb, " pt=0x");
        sb_puthex(&sb, br_rd_le16(p + 2u), 4u);
    } else if (op == HCI_OP_WRITE_LINK_POLICY && p && plen >= 4u) {
        sb_puts(&sb, " hdl=0x");
        sb_puthex(&sb, br_rd_le16(p), 4u);
        sb_puts(&sb, " pol=0x");
        sb_puthex(&sb, br_rd_le16(p + 2u), 4u);
    } else if (op == HCI_OP_WRITE_AUTO_FLUSH_TO && p && plen >= 4u) {
        sb_puts(&sb, " hdl=0x");
        sb_puthex(&sb, br_rd_le16(p), 4u);
        sb_puts(&sb, " to=");
        sb_putu32(&sb, br_rd_le16(p + 2u));
    } else if (op == HCI_OP_IO_CAP_REQ_REPLY && p && plen >= 9u) {
        sb_puts(&sb, " io=");
        sb_putu32(&sb, p[6]);
        sb_puts(&sb, " oob=");
        sb_putu32(&sb, p[7]);
        sb_puts(&sb, " auth=0x");
        sb_puthex(&sb, p[8], 2u);
    } else if ((op == HCI_OP_AUTH_REQUESTED || op == HCI_OP_SET_CONN_ENCRYPTION ||
                op == HCI_OP_LE_START_ENCRYPTION || op == HCI_OP_READ_ENC_KEY_SIZE) && p && plen >= 2u) {
        sb_puts(&sb, " hdl=0x");
        sb_puthex(&sb, br_rd_le16(p), 4u);
        if (op == HCI_OP_SET_CONN_ENCRYPTION && plen >= 3u) {
            sb_puts(&sb, " en=");
            sb_putu32(&sb, p[2]);
        }
    } else if ((op == HCI_OP_LE_ADD_DEV_TO_FAL || op == HCI_OP_LE_REM_DEV_FROM_FAL) && p && plen >= 7u) {
        sb_puts(&sb, " at=");
        sb_putu32(&sb, p[0]);
        sb_puts(&sb, " bd=");
        sb_puthex(&sb, p[6], 2u);
        sb_puts(&sb, ":");
        sb_puthex(&sb, p[5], 2u);
        sb_puts(&sb, "..");
        sb_puthex(&sb, p[1], 2u);
    } else if ((op == HCI_OP_LE_CONN_UPDATE || op == HCI_OP_LE_REM_CONN_PARAM_REPLY) && p && plen >= 14u) {
        sb_puts(&sb, " hdl=0x");
        sb_puthex(&sb, br_rd_le16(p), 4u);
        sb_puts(&sb, " iv=");
        sb_puthex(&sb, br_rd_le16(p + 2u), 4u);
        sb_puts(&sb, "..");
        sb_puthex(&sb, br_rd_le16(p + 4u), 4u);
        sb_puts(&sb, " lat=");
        sb_putu32(&sb, br_rd_le16(p + 6u));
        sb_puts(&sb, " to=");
        sb_putu32(&sb, br_rd_le16(p + 8u));
    } else if (op == HCI_OP_LE_CREATE_CONNECTION && p && plen >= 13u) {
        sb_puts(&sb, " fp=");
        sb_putu32(&sb, p[4]);
        sb_puts(&sb, " own=");
        sb_putu32(&sb, p[12]);
        sb_puts(&sb, " pat=");
        sb_putu32(&sb, p[5]);
        sb_puts(&sb, br->ext_le_active ? " ->0x2043" : "");
    } else if (op == HCI_OP_LE_EXT_CREATE_CONNECTION && p && plen >= 10u) {
        sb_puts(&sb, " fp=");
        sb_putu32(&sb, p[0]);
        sb_puts(&sb, " own=");
        sb_putu32(&sb, p[1]);
        sb_puts(&sb, " pat=");
        sb_putu32(&sb, p[2]);
        sb_puts(&sb, " phys=0x");
        sb_puthex(&sb, p[9], 2u);
        if (plen >= 26u) {
            sb_puts(&sb, " si=");
            sb_puthex(&sb, br_rd_le16(p + 10u), 4u);
            sb_puts(&sb, "/");
            sb_puthex(&sb, br_rd_le16(p + 12u), 4u);
            sb_puts(&sb, " iv=");
            sb_puthex(&sb, br_rd_le16(p + 14u), 4u);
            sb_puts(&sb, "..");
            sb_puthex(&sb, br_rd_le16(p + 16u), 4u);
            sb_puts(&sb, " lat=");
            sb_putu32(&sb, br_rd_le16(p + 18u));
            sb_puts(&sb, " to=");
            sb_putu32(&sb, br_rd_le16(p + 20u));
            sb_puts(&sb, " ce=");
            sb_puthex(&sb, br_rd_le16(p + 22u), 4u);
            sb_puts(&sb, "..");
            sb_puthex(&sb, br_rd_le16(p + 24u), 4u);
        }
    }
    br_emit_log(br, sb.buf);
}

static void pause_scan_for_le_est(Tb376fcBtHciBridge *br, uint16_t hdl) {
    if ((tb376fc_bt_diag_flags & 0x08u) != 0u) return;
    if (br->le_establishing_hdl != 0xFFFFu) {
        /* Never clobber an active establishing handle (e.g. 2nd LE conn arriving concurrently). */
        return;
    }
    br->le_establishing_hdl = hdl & 0x0FFFu;
    if (br->has_tick_ms != 0u) {
        br->le_est_start_ms = br->last_tick_ms;
        br->le_est_timer_armed = 1u;
    } else {
        br->le_est_start_ms = 0ull;
        br->le_est_timer_armed = 0u;
    }
    if (br->le_scan_active != 0u && br->le_scan_paused_for_est == 0u) {
        uint8_t scmd[10];
        scmd[0] = TB376FC_BT_BRIDGE_H4_CMD;
        br_wr_le16(scmd + 1u, HCI_OP_LE_SET_EXT_SCAN_ENABLE);
        scmd[3] = 6u;
        scmd[4] = 0u; /* disable scan while link establishes */
        scmd[5] = 0u;
        br_wr_le16(scmd + 6u, 0u);
        br_wr_le16(scmd + 8u, 0u);
        if (rb_push_all(&br->uart_tx_q, scmd, sizeof(scmd)) == sizeof(scmd)) {
            br->uart_tx_pkts++;
            cc_map_push(br->map_ext_scan_enable_q,
                        &br->map_ext_scan_enable_head,
                        &br->map_ext_scan_enable_count,
                        TB376FC_BT_MAP_SWALLOW);
            br->le_scan_paused_for_est = 1u;
        }
    }
}

static void finish_le_establishing(Tb376fcBtHciBridge *br, uint16_t hdl) {
    if (br->le_establishing_hdl == 0xFFFFu) return;
    if (br->le_establishing_hdl != (hdl & 0x0FFFu)) return;
    br->le_establishing_hdl = 0xFFFFu;
    br->le_est_timer_armed = 0u;
    br->le_est_start_ms = 0ull;

    if (br->le_scan_paused_for_est != 0u) {
        br->le_scan_paused_for_est = 0u;
        if (br->le_scan_active != 0u) {
            if (br->le_scan_host_valid != 0u) {
                const uint8_t yield_wifi = ((br->le_scan_last_raw_en & 0x40u) != 0u) ? 1u : 0u;
                uint8_t s_own = br->le_scan_last_valid ? br->le_scan_last_own : 1u;
                uint8_t s_fp = br->le_scan_last_valid ? br->le_scan_last_fp : 0u;
                uint8_t s_tp = br->le_scan_host_type;
                uint16_t s_iv = br->le_scan_host_iv;
                uint16_t s_win = br->le_scan_host_win;
                sanitize_ext_scan_params(br, s_own, s_fp, s_tp, s_iv, s_win, yield_wifi,
                                         &s_own, &s_fp, &s_tp, &s_iv, &s_win);
                if (br->le_scan_last_valid == 0u ||
                    br->le_scan_last_own != s_own ||
                    br->le_scan_last_fp != s_fp ||
                    br->le_scan_last_type != s_tp ||
                    br->le_scan_last_iv != s_iv ||
                    br->le_scan_last_win != s_win) {
                    (void)send_ext_scan_params_to_orne_ex(br, 0u, s_own, s_fp, s_tp, s_iv, s_win,
                                                          yield_wifi, 1);
                }
            }
            uint8_t scmd[10];
            scmd[0] = TB376FC_BT_BRIDGE_H4_CMD;
            br_wr_le16(scmd + 1u, HCI_OP_LE_SET_EXT_SCAN_ENABLE);
            scmd[3] = 6u;
            scmd[4] = 1u;
            scmd[5] = br->le_scan_saved_fdup;
            br_wr_le16(scmd + 6u, br->le_scan_saved_dur);
            br_wr_le16(scmd + 8u, br->le_scan_saved_per);
            if (rb_push_all(&br->uart_tx_q, scmd, sizeof(scmd)) == sizeof(scmd)) {
                br->uart_tx_pkts++;
                cc_map_push(br->map_ext_scan_enable_q,
                            &br->map_ext_scan_enable_head,
                            &br->map_ext_scan_enable_count,
                            TB376FC_BT_MAP_SWALLOW);
            }
        }
    }
    if (br->deferred_2043_valid != 0u) {
        const uint8_t def_forced_pub = br->deferred_2043_own_forced_public;
        br->deferred_2043_valid = 0u;
        br->deferred_2043_own_forced_public = 0u;
        if (br->deferred_2043_len >= 10u && br->deferred_2043_len <= sizeof(br->deferred_2043_pkt)) {
            if (rb_push_all(&br->uart_tx_q, br->deferred_2043_pkt, br->deferred_2043_len) == br->deferred_2043_len) {
                br->init_own_forced_public = def_forced_pub;
                if (def_forced_pub != 0u && br->bt_rand_addr_valid != 0u) {
                    br_copy(br->init_rand_addr, br->bt_rand_addr, 6u);
                }
                br->uart_tx_pkts++;
                cc_map_push(br->map_le_create_conn_q,
                            &br->map_le_create_conn_head,
                            &br->map_le_create_conn_count,
                            TB376FC_BT_MAP_SWALLOW);
                if (br->diag_log_budget > 0u) {
                    br->diag_log_budget--;
                    BrStrBuf sb;
                    sb_init(&sb);
                    sb_puts(&sb, "[tb376fc-bt][diag] flush deferred 0x2043 (post-est hdl=0x");
                    sb_puthex(&sb, hdl & 0x0FFFu, 4u);
                    sb_puts(&sb, ")");
                    br_emit_log(br, sb.buf);
                }
            }
        }
    }
}

static int bd_addr_is_nonzero(const uint8_t bd[6]) {
    for (uint32_t i = 0u; i < 6u; ++i) {
        if (bd[i] != 0u) return 1;
    }
    return 0;
}

static int bd_addr_equal(const uint8_t a[6], const uint8_t b[6]) {
    for (uint32_t i = 0u; i < 6u; ++i) {
        if (a[i] != b[i]) return 0;
    }
    return 1;
}

static int classic_conn_remove(Tb376fcBtHciBridge *br, uint16_t hdl, uint8_t *out_bd);

static void le_conn_add(Tb376fcBtHciBridge *br, uint16_t hdl) {
    hdl &= 0x0FFFu;
    (void)classic_conn_remove(br, hdl, NULL);
    if (hdl < 64u) {
        br->le_conn_mask |= (1ull << hdl);
    }
    for (uint8_t i = 0u; i < br->le_conn_count; ++i) {
        if (br->le_conn_hdls[i] == hdl) return;
    }
    if (br->le_conn_count < TB376FC_BT_BRIDGE_MAX_LE_CONNS) {
        br->le_conn_hdls[br->le_conn_count++] = hdl;
    }
}

static void le_conn_remove(Tb376fcBtHciBridge *br, uint16_t hdl) {
    hdl &= 0x0FFFu;
    if (hdl < 64u) {
        br->le_conn_mask &= ~(1ull << hdl);
    }
    for (uint8_t i = 0u; i < br->le_conn_count; ++i) {
        if (br->le_conn_hdls[i] == hdl) {
            br->le_conn_hdls[i] = br->le_conn_hdls[br->le_conn_count - 1u];
            br->le_conn_count--;
            return;
        }
    }
}

static void classic_conn_add(Tb376fcBtHciBridge *br, uint16_t hdl, const uint8_t *bd_addr) {
    hdl &= 0x0FFFu;
    le_conn_remove(br, hdl);
    for (uint8_t i = 0u; i < br->classic_conn_count; ++i) {
        if (br->classic_conn_hdls[i] == hdl) {
            if (bd_addr) {
                br_copy(br->classic_conn_bd[i], bd_addr, 6u);
            }
            return;
        }
    }
    if (br->classic_conn_count < TB376FC_BT_BRIDGE_MAX_CLASSIC_CONNS) {
        const uint8_t idx = br->classic_conn_count++;
        br->classic_conn_hdls[idx] = hdl;
        if (bd_addr) {
            br_copy(br->classic_conn_bd[idx], bd_addr, 6u);
        } else {
            br_zero(br->classic_conn_bd[idx], 6u);
        }
    }
}

static int classic_conn_remove(Tb376fcBtHciBridge *br, uint16_t hdl, uint8_t *out_bd) {
    hdl &= 0x0FFFu;
    for (uint8_t i = 0u; i < br->classic_conn_count; ++i) {
        if (br->classic_conn_hdls[i] == hdl) {
            const uint8_t last = (uint8_t)(br->classic_conn_count - 1u);
            if (out_bd) {
                br_copy(out_bd, br->classic_conn_bd[i], 6u);
            }
            br->classic_conn_hdls[i] = br->classic_conn_hdls[last];
            br_copy(br->classic_conn_bd[i], br->classic_conn_bd[last], 6u);
            br->classic_conn_hdls[last] = 0u;
            br_zero(br->classic_conn_bd[last], 6u);
            br->classic_conn_count--;
            return 1;
        }
    }
    return 0;
}

static int le_conn_contains(const Tb376fcBtHciBridge *br, uint16_t hdl) {
    hdl &= 0x0FFFu;
    if (hdl < 64u && ((br->le_conn_mask & (1ull << hdl)) != 0ull)) {
        return 1;
    }
    for (uint8_t i = 0u; i < br->le_conn_count; ++i) {
        if (br->le_conn_hdls[i] == hdl) return 1;
    }
    return 0;
}

/* ============================================================================
 * /A3 Weak Cross-Archive Hook (strong impl in Tb376fcHidTouch)
 * ============================================================================ */
__attribute__((weak))
void tb376fc_stylus_inject_ble_gesture(uint8_t gesture_mask) {
    (void)gesture_mask;
}

/* ============================================================================
 * HFP SCO-over-HCI Handle Tracking, Exact-60B Pacing & Enhanced Sync
 * Verified against BT Core Spec 5.4 Vol 4 Part E 7.1.45/7.1.46 & net/bluetooth/hci.h
 * ============================================================================ */
static void sco_reset_runtime(Tb376fcBtHciBridge *br) {
    br->sco_nocp_seen = 0u;
    br->sco_air_in_flight = 0u;
    br->sco_host_in_flight = 0u;
    br->sco_reseg_hdl = 0u;
    br->sco_reseg_len = 0u;
    br_zero(br->sco_reseg_buf, sizeof(br->sco_reseg_buf));
    br->sco_reseg_host_bytes = 0u;
    br->sco_last_host_plen = 0u;
    br->sco_host_plen_head = 0u;
    br->sco_host_plen_count = 0u;
    br_zero(br->sco_host_plen_q, sizeof(br->sco_host_plen_q));
    br->sco_healthy_pkts = 0u;
    rb_reset(&br->sco_stage_q);
    tb376fc_bt_msbc_reset(&br->sco_msbc);
    br->sco_msbc_stat_logs = 0u;
    br->sco_cvsd_last_rx_sample = 0;
    br->sco_cvsd_rx_plc = 0u;
    br->sco_cvsd_rx_peak_abs = 0u;
    br->sco_tx_diag_cnt = 0u;
    br->sco_rx_diag_cnt = 0u;
    br->sco_nocp_diag_cnt = 0u;
    br->vse_sco_diag_cnt = 0u;
}

static int sco_cts_aborted_remove(Tb376fcBtHciBridge *br, uint16_t hdl) {
    hdl &= 0x0FFFu;
    for (uint8_t i = 0u; i < br->sco_cts_aborted_count && i < TB376FC_BT_BRIDGE_MAX_SCO_HDLS; ++i) {
        if (br->sco_cts_aborted_hdls[i] == hdl) {
            const uint8_t last = (uint8_t)(br->sco_cts_aborted_count - 1u);
            br->sco_cts_aborted_hdls[i] = br->sco_cts_aborted_hdls[last];
            br->sco_cts_aborted_hdls[last] = 0u;
            br->sco_cts_aborted_count--;
            return 1;
        }
    }
    return 0;
}

static uint32_t sco_cts_try_recover_internal(Tb376fcBtHciBridge *br, const char *reason) {
    if (!br || br->sco_cts_tripped == 0u || br->sco_active_count > 0u) return 0u;
    if (br->sco_cts_consec_aborts >= TB376FC_BT_SCO_CTS_MAX_TRIPS) {
        return 0u; /* Bounded circuit breaker: requires HCI_Reset after MAX_TRIPS consecutive stalls */
    }
    br->sco_cts_tripped = 0u;
    br->sco_cts_aborted_count = 0u;
    br_zero(br->sco_cts_aborted_hdls, sizeof(br->sco_cts_aborted_hdls));
    BrStrBuf sb;
    sb_init(&sb);
    sb_puts(&sb, "[tb376fc-bt][sco] cts-watchdog recovered (");
    sb_puts(&sb, reason ? reason : "auto");
    sb_puts(&sb, ") trips=");
    sb_putu32(&sb, br->sco_cts_consec_aborts);
    sb_puts(&sb, "/");
    sb_putu32(&sb, TB376FC_BT_SCO_CTS_MAX_TRIPS);
    br_emit_log(br, sb.buf);
    return 1u;
}

static void sco_note_healthy_pkt(Tb376fcBtHciBridge *br) {
    if (br->sco_cts_consec_aborts == 0u) return;
    br->sco_healthy_pkts++;
    if (br->sco_healthy_pkts >= TB376FC_BT_SCO_CTS_HEALTHY_PKTS) {
        br->sco_cts_consec_aborts = 0u;
        br->sco_healthy_pkts = 0u;
    }
}

static void sco_host_plen_push(Tb376fcBtHciBridge *br, uint8_t plen) {
    if (plen == 0u) return;
    if (br->sco_host_plen_count < TB376FC_BT_BRIDGE_SCO_PLEN_Q_CAP) {
        const uint8_t idx = (uint8_t)((br->sco_host_plen_head + br->sco_host_plen_count) %
                                      TB376FC_BT_BRIDGE_SCO_PLEN_Q_CAP);
        br->sco_host_plen_q[idx] = plen;
        br->sco_host_plen_count++;
    } else {
        br->sco_host_plen_q[br->sco_host_plen_head] = plen;
        br->sco_host_plen_head = (uint8_t)((br->sco_host_plen_head + 1u) %
                                           TB376FC_BT_BRIDGE_SCO_PLEN_Q_CAP);
    }
}

static uint8_t sco_host_plen_peek(const Tb376fcBtHciBridge *br) {
    if (br->sco_host_plen_count == 0u) return 0u;
    return br->sco_host_plen_q[br->sco_host_plen_head];
}

static uint8_t sco_host_plen_pop(Tb376fcBtHciBridge *br) {
    if (br->sco_host_plen_count == 0u) return 0u;
    const uint8_t v = br->sco_host_plen_q[br->sco_host_plen_head];
    br->sco_host_plen_head = (uint8_t)((br->sco_host_plen_head + 1u) %
                                       TB376FC_BT_BRIDGE_SCO_PLEN_Q_CAP);
    br->sco_host_plen_count--;
    return v;
}

static uint8_t sco_vs_is_cvsd_pcm16(uint16_t vs) {
    const uint8_t air_bits = (uint8_t)(vs & 0x0003u);
    const uint8_t in_coding = (uint8_t)((vs >> 8u) & 0x03u);
    return (air_bits == 0x00u && in_coding == 0x00u && (vs & 0x0020u) != 0u) ? 1u : 0u;
}

static uint16_t sco_cvsd_compute_host_len(const Tb376fcBtHciBridge *br, uint16_t air_len) {
    /* CVSD 64 kbps (8000 B/s) over air <-> 8 kHz 16-bit LE Linear PCM (16000 B/s) over HCI:
     * 1 air slot = 2 * air_len PCM bytes (e.g. 2-EV3 60 B air -> 120 B PCM / 7.5 ms;
     * EV3/HV3 30 B air -> 60 B PCM / 3.75 ms; 3-EV3 120 B air -> 240 B PCM / 15 ms). */
    uint16_t hlen = (air_len > 0u && air_len <= 120u) ? (uint16_t)(air_len * 2u) : 120u;
    const uint16_t max_pkt = (br->sco_ctrl_pkt_len >= 2u && br->sco_ctrl_pkt_len <= 240u)
                             ? (uint16_t)br->sco_ctrl_pkt_len
                             : 240u;
    if (hlen > max_pkt) hlen = max_pkt;
    hlen &= (uint16_t)(~1u); /* Keep 16-bit PCM sample alignment */
    if (hlen == 0u) hlen = 120u;
    return hlen;
}

static int sco_hdl_find(const Tb376fcBtHciBridge *br, uint16_t hdl) {
    hdl &= 0x0FFFu;
    for (uint8_t i = 0u; i < br->sco_active_count; ++i) {
        if (br->sco_active_hdls[i] == hdl) return (int)i;
    }
    return -1;
}

static void sco_hdl_add(
    Tb376fcBtHciBridge *br,
    uint16_t hdl,
    uint16_t tx_air_len,
    uint16_t rx_air_len,
    uint8_t sw_msbc,
    uint8_t cvsd_pcm,
    const uint8_t *peer_bd) {
    hdl &= 0x0FFFu;
    if (tx_air_len == 0u || tx_air_len > 240u) tx_air_len = 60u;
    if (rx_air_len == 0u || rx_air_len > 240u) rx_air_len = tx_air_len;
    const uint16_t tx_host_len = cvsd_pcm ? sco_cvsd_compute_host_len(br, tx_air_len) : tx_air_len;
    const uint16_t rx_host_len = cvsd_pcm ? sco_cvsd_compute_host_len(br, rx_air_len) : rx_air_len;
    if (sw_msbc) {
        br->sco_msbc.rx_slot_bytes = (rx_air_len <= TB376FC_BT_MSBC_H2_PKT_BYTES)
                                     ? (uint8_t)rx_air_len
                                     : (uint8_t)TB376FC_BT_MSBC_H2_PKT_BYTES;
    }
    for (uint8_t i = 0u; i < br->sco_active_count; ++i) {
        if (br->sco_active_hdls[i] == hdl) {
            if (sw_msbc && br->sco_rx_air_len[i] != rx_air_len) {
                br->sco_msbc.rx_air_accum = 0u;
            }
            br->sco_tx_air_len[i] = tx_air_len;
            br->sco_rx_air_len[i] = rx_air_len;
            br->sco_tx_host_len[i] = tx_host_len;
            br->sco_rx_host_len[i] = rx_host_len;
            br->sco_sw_msbc[i] = sw_msbc;
            br->sco_cvsd_pcm[i] = cvsd_pcm;
            if (peer_bd) {
                br_copy(br->sco_peer_bd[i], peer_bd, 6u);
            }
            if (br->sco_reseg_hdl == hdl) {
                br->sco_reseg_len = 0u;
            }
            return;
        }
    }
    if (br->sco_active_count < TB376FC_BT_BRIDGE_MAX_SCO_HDLS) {
        const uint8_t idx = br->sco_active_count++;
        br->sco_active_hdls[idx] = hdl;
        if (peer_bd) {
            br_copy(br->sco_peer_bd[idx], peer_bd, 6u);
        } else {
            br_zero(br->sco_peer_bd[idx], 6u);
        }
        br->sco_tx_air_len[idx] = tx_air_len;
        br->sco_rx_air_len[idx] = rx_air_len;
        br->sco_tx_host_len[idx] = tx_host_len;
        br->sco_rx_host_len[idx] = rx_host_len;
        br->sco_sw_msbc[idx] = sw_msbc;
        br->sco_cvsd_pcm[idx] = cvsd_pcm;
    }
}

static void sco_hdl_remove(Tb376fcBtHciBridge *br, uint16_t hdl) {
    hdl &= 0x0FFFu;
    for (uint8_t i = 0u; i < br->sco_active_count; ++i) {
        if (br->sco_active_hdls[i] == hdl) {
            const uint8_t last = (uint8_t)(br->sco_active_count - 1u);
            br->sco_active_hdls[i] = br->sco_active_hdls[last];
            br_copy(br->sco_peer_bd[i], br->sco_peer_bd[last], 6u);
            br->sco_tx_air_len[i] = br->sco_tx_air_len[last];
            br->sco_rx_air_len[i] = br->sco_rx_air_len[last];
            br->sco_tx_host_len[i] = br->sco_tx_host_len[last];
            br->sco_rx_host_len[i] = br->sco_rx_host_len[last];
            br->sco_sw_msbc[i] = br->sco_sw_msbc[last];
            br->sco_cvsd_pcm[i] = br->sco_cvsd_pcm[last];
            br->sco_active_hdls[last] = 0u;
            br_zero(br->sco_peer_bd[last], 6u);
            br->sco_tx_air_len[last] = 0u;
            br->sco_rx_air_len[last] = 0u;
            br->sco_tx_host_len[last] = 0u;
            br->sco_rx_host_len[last] = 0u;
            br->sco_sw_msbc[last] = 0u;
            br->sco_cvsd_pcm[last] = 0u;
            br->sco_active_count--;
            if (br->sco_reseg_hdl == hdl) {
                br->sco_reseg_hdl = 0u;
                br->sco_reseg_len = 0u;
            }
            if (br->sco_active_count == 0u) {
                sco_reset_runtime(br);
            }
            return;
        }
    }
}

static void sco_bswap16_inplace(uint8_t *buf, uint32_t len) {
    for (uint32_t i = 0u; i + 1u < len; i += 2u) {
        const uint8_t t = buf[i];
        buf[i] = buf[i + 1u];
        buf[i + 1u] = t;
    }
}

static int sco_use_credit_gate(const Tb376fcBtHciBridge *br) {
    if (!br->sco_fc_enabled) return 0;
    /* Auto-bypass credit wait if 6 SCO RX frames arrived (~45ms) with 0 SCO NOCP from controller */
    if (!br->sco_nocp_seen && br->sco_rx_diag_cnt >= 6u) return 0;
    return 1;
}

static uint16_t sco_max_ctrl_bufs(const Tb376fcBtHciBridge *br) {
    return (br->sco_ctrl_num_bufs > 0u) ? br->sco_ctrl_num_bufs : 4u;
}

static void sco_flush_staged(Tb376fcBtHciBridge *br) {
    const uint16_t max_bufs = sco_max_ctrl_bufs(br);
    const int gate = sco_use_credit_gate(br);
    while (br->sco_stage_q.count >= 4u) {
        if (gate && br->sco_air_in_flight >= max_bufs) break;
        const uint8_t h4 = rb_peek_at(&br->sco_stage_q, 0u);
        const uint8_t plen = rb_peek_at(&br->sco_stage_q, 3u);
        const uint32_t flen = 4u + (uint32_t)plen;
        if (h4 != TB376FC_BT_BRIDGE_H4_SCO || flen > br->sco_stage_q.count || flen > 244u) {
            rb_reset(&br->sco_stage_q);
            break;
        }
        if ((br->uart_tx_q.cap - br->uart_tx_q.count) < flen) break;
        uint8_t tmp[244];
        (void)rb_pop(&br->sco_stage_q, tmp, flen);
        if (rb_push_all(&br->uart_tx_q, tmp, flen) == flen) {
            br->uart_tx_pkts++;
            if (br->sco_fc_enabled && br->sco_air_in_flight < 0xFFFFu) {
                br->sco_air_in_flight++;
            }
        }
    }
}

static void sco_emit_air_frame(Tb376fcBtHciBridge *br, const uint8_t *frame, uint32_t flen) {
    const uint16_t max_bufs = sco_max_ctrl_bufs(br);
    if (sco_use_credit_gate(br) && (br->sco_stage_q.count > 0u || br->sco_air_in_flight >= max_bufs)) {
        (void)rb_push_all(&br->sco_stage_q, frame, flen);
        sco_flush_staged(br);
        return;
    }
    if (rb_push_all(&br->uart_tx_q, frame, flen) == flen) {
        br->uart_tx_pkts++;
        if (br->sco_fc_enabled && br->sco_air_in_flight < 0xFFFFu) {
            br->sco_air_in_flight++;
        }
    }
}

/* Passive Classic BR/EDR AVDTP signaling & A2DP media frame telemetry (never mutates/drops). */
static void log_classic_a2dp_snoop(Tb376fcBtHciBridge *br, const uint8_t *pkt, uint32_t len, int is_rx) {
    if (len < 11u || br->diag_log_budget == 0u) return;
    const uint16_t hf = br_rd_le16(pkt + 1u);
    const uint8_t pb = (uint8_t)((hf >> 12u) & 0x3u);
    if (pb != 0u && pb != 2u) return;
    const uint16_t l2len = br_rd_le16(pkt + 5u);
    const uint16_t cid = br_rd_le16(pkt + 7u);
    if (cid <= 0x0007u) return; /* Skip L2CAP signaling/fixed CIDs */

    if (!is_rx && len >= 200u && br->a2dp_tx_diag_cnt < 4u) {
        br->a2dp_tx_diag_cnt++;
        br->diag_log_budget--;
        BrStrBuf sb;
        sb_init(&sb);
        sb_puts(&sb, "[tb376fc-bt][a2dp] media-tx #");
        sb_putu32(&sb, br->a2dp_tx_diag_cnt);
        sb_puts(&sb, " hdl=0x");
        sb_puthex(&sb, hf & 0x0FFFu, 4u);
        sb_puts(&sb, " pb=");
        sb_putu32(&sb, pb);
        sb_puts(&sb, " len=");
        sb_putu32(&sb, len - 5u);
        sb_puts(&sb, " cid=0x");
        sb_puthex(&sb, cid, 4u);
        sb_puts(&sb, " hdr=");
        for (uint32_t j = 9u; j < len && j < 25u; ++j) {
            sb_puthex(&sb, pkt[j], 2u);
        }
        br_emit_log(br, sb.buf);
        return;
    }

    if (l2len >= 2u && l2len <= 48u && br->avdtp_diag_cnt < 12u) {
        const uint8_t b0 = pkt[9];
        const uint8_t mtype = (uint8_t)(b0 & 0x03u);
        const uint8_t ptype = (uint8_t)((b0 >> 2u) & 0x03u);
        const uint8_t sig = (uint8_t)(pkt[10] & 0x3Fu);
        if (ptype == 0u && (mtype == 0u || mtype == 2u) &&
            ((sig == 0x03u && l2len >= 6u) || sig == 0x06u || sig == 0x07u || sig == 0x09u)) {
            br->avdtp_diag_cnt++;
            br->diag_log_budget--;
            BrStrBuf sb;
            sb_init(&sb);
            sb_puts(&sb, is_rx ? "[tb376fc-bt][a2dp] avdtp-rx sig=0x" : "[tb376fc-bt][a2dp] avdtp-tx sig=0x");
            sb_puthex(&sb, sig, 2u);
            sb_puts(&sb, " mt=");
            sb_putu32(&sb, mtype);
            sb_puts(&sb, " cid=0x");
            sb_puthex(&sb, cid, 4u);
            sb_puts(&sb, " l2=");
            sb_putu32(&sb, l2len);
            sb_puts(&sb, " d=");
            for (uint32_t j = 9u; j < len && j < 29u; ++j) {
                sb_puthex(&sb, pkt[j], 2u);
            }
            br_emit_log(br, sb.buf);
        }
    }
}

/* Populate the 57-byte shared tail of 0x043D (after 2B Handle) / 0x043E (after 6B BD_ADDR)
 * from legacy 15-byte src_bw: [0..3]=TxBw, [4..7]=RxBw, [8..9]=MaxLat, [10..11]=VoiceSetting,
 * [12]=RetransEffort, [13..14]=PacketType. Forces Input_Data_Path = Output_Data_Path = 0x00 (HCI). */
static void fill_enhanced_sync_params(uint8_t *dst, const uint8_t *src_bw) {
    br_zero(dst, 57u);
    br_copy(dst + 0u, src_bw + 0u, 4u); /* Transmit_Bandwidth */
    br_copy(dst + 4u, src_bw + 4u, 4u); /* Receive_Bandwidth */

    const uint16_t vs = br_rd_le16(src_bw + 10u);
    const uint8_t air_bits = (uint8_t)(vs & 0x0003u);
    const int is_transparent = (air_bits == 0x03u);
    const int hw_msbc_pcm = (is_transparent && ((tb376fc_bt_diag_flags & 0x0800u) != 0u));
    /* BT Core Spec 5.4 Vol 4 Part E 6.12 Voice_Setting[1:0] -> Coding_Format ID:
     *   0=CVSD(0x02), 1=u-law(0x00), 2=A-law(0x01), 3=Transparent(0x03) */
    const uint8_t air_coding = hw_msbc_pcm ? 0x05u
        : (air_bits == 0x03u ? 0x03u
        : (air_bits == 0x01u ? 0x00u
        : (air_bits == 0x02u ? 0x01u : 0x02u)));

    /* Air coding format (5B each: [0]=coding_id, [1..2]=company_id=0, [3..4]=vendor_codec=0) */
    dst[8u]  = air_coding;
    dst[13u] = air_coding;

    /* Transmit/Receive_Codec_Frame_Size = 0x003C (60 B, matches bluetoothd @ 0x10067f284 & 2-EV3) */
    br_wr_le16(dst + 18u, 0x003Cu);
    br_wr_le16(dst + 20u, 0x003Cu);

    if (hw_msbc_pcm) {
        /* A/B test (bflags 0x0800): request controller HW mSBC <-> 16 kHz 16-bit LE Linear PCM */
        br_wr_le32(dst + 22u, 32000u);       /* Input_Bandwidth = 16 kHz * 2 B */
        br_wr_le32(dst + 26u, 32000u);       /* Output_Bandwidth = 16 kHz * 2 B */
        dst[30u] = 0x04u;                    /* Input_Coding_Format = Linear PCM */
        dst[35u] = 0x04u;                    /* Output_Coding_Format = Linear PCM */
        br_wr_le16(dst + 40u, 16u);          /* Input_Coded_Data_Size = 16 bits */
        br_wr_le16(dst + 42u, 16u);          /* Output_Coded_Data_Size = 16 bits */
        dst[44u] = 0x02u;                    /* Input_PCM_Data_Format = 2's complement */
        dst[45u] = 0x02u;                    /* Output_PCM_Data_Format = 2's complement */
        dst[46u] = 0x00u;                    /* Input_PCM_Sample_Payload_MSB_Position = 0 */
        dst[47u] = 0x00u;                    /* Output_PCM_Sample_Payload_MSB_Position = 0 */
    } else if (is_transparent) {
        br_copy(dst + 22u, src_bw + 0u, 4u); /* Input_Bandwidth = Transmit_Bandwidth */
        br_copy(dst + 26u, src_bw + 4u, 4u); /* Output_Bandwidth = Receive_Bandwidth */
        dst[30u] = 0x03u;                    /* Input_Coding_Format = Transparent */
        dst[35u] = 0x03u;                    /* Output_Coding_Format = Transparent */
        br_wr_le16(dst + 40u, 8u);           /* Input_Coded_Data_Size = 8 bits */
        br_wr_le16(dst + 42u, 8u);           /* Output_Coded_Data_Size = 8 bits */
        dst[44u] = 0x00u;                    /* Input_PCM_Data_Format = N/A */
        dst[45u] = 0x00u;                    /* Output_PCM_Data_Format = N/A */
        dst[46u] = 0x00u;                    /* Input_PCM_Sample_Payload_MSB_Position = N/A */
        dst[47u] = 0x00u;                    /* Output_PCM_Sample_Payload_MSB_Position = N/A */
    } else {
        /* CVSD 8 kHz NBS: map Voice_Setting bits [9:8] (Input Coding), [7:6] (PCM fmt),
         * [5] (16-bit vs 8-bit sample), [4:2] (bit position for 8-bit linear PCM). */
        const uint8_t in_coding = (uint8_t)((vs >> 8u) & 0x03u);
        const uint8_t host_fmt = (in_coding == 1u) ? 0x00u : ((in_coding == 2u) ? 0x01u : 0x04u);
        const uint16_t sample_bits = (host_fmt == 0x04u) ? ((vs & 0x0020u) ? 16u : 8u) : 8u;
        const uint32_t host_bw = (sample_bits == 16u) ? 16000u : 8000u;
        const uint8_t pcm_fmt = (host_fmt == 0x04u) ? (uint8_t)(((vs >> 6u) & 0x03u) + 1u) : 0x00u;
        const uint8_t msb_pos = (host_fmt == 0x04u && sample_bits == 8u)
                                ? (uint8_t)((vs >> 2u) & 0x07u) : 0x00u;
        br_wr_le32(dst + 22u, host_bw);      /* Input_Bandwidth (16000 for 16-bit 8kHz PCM) */
        br_wr_le32(dst + 26u, host_bw);      /* Output_Bandwidth */
        dst[30u] = host_fmt;                 /* Input_Coding_Format (0x04=Linear PCM) */
        dst[35u] = host_fmt;                 /* Output_Coding_Format */
        br_wr_le16(dst + 40u, sample_bits);  /* Input_Coded_Data_Size */
        br_wr_le16(dst + 42u, sample_bits);  /* Output_Coded_Data_Size */
        dst[44u] = pcm_fmt;                  /* Input_PCM_Data_Format (0x02=2's comp for 0x0060) */
        dst[45u] = pcm_fmt;                  /* Output_PCM_Data_Format */
        dst[46u] = msb_pos;                  /* Input_PCM_Sample_Payload_MSB_Position */
        dst[47u] = msb_pos;                  /* Output_PCM_Sample_Payload_MSB_Position */
    }

    dst[48u] = 0x00u;                        /* Input_Data_Path = 0x00 (HCI) */
    dst[49u] = 0x00u;                        /* Output_Data_Path = 0x00 (HCI) */
    dst[50u] = 0x00u;                        /* Input_Transport_Unit_Size = 0x00 (N/A for HCI) */
    dst[51u] = 0x00u;                        /* Output_Transport_Unit_Size = 0x00 (N/A for HCI) */
    br_copy(dst + 52u, src_bw + 8u, 2u);     /* Max_Latency */
    br_copy(dst + 54u, src_bw + 13u, 2u);    /* Packet_Type (swapped before Retrans_Effort!) */
    dst[56u] = src_bw[12u];                  /* Retransmission_Effort */
}

/* ============================================================================
 * /A3: AP501U BLE HOGP Report ID 3 Plaintext ATT Snoop (CID 0x0004)
 * Strictly read-only passive observer: NEVER modifies or drops any ACL packet.
 * Dynamically learns Report ID 3 ({0x03, 0x01}) ATT value handle via:
 *   - GATT Char Decl 0x2803 -> PNP ID 0x2A50, Report Map 0x2A4B, Report 0x2A4D
 *   - GATT Descriptors 0x05 FindInfo / 0x09 ReadByType(0x2908) + 0x0B/0x0D Read/ReadBlob
 *   - Verified by Report Map signature (85 03 ... 0A/1A 00 06) OR PNP ID 17EF:617F
 *   - Cached per peer BD_ADDR across sleep/reconnect within boot
 * On ATT Handle Value Notification (0x1B, hdl==report3_val_hdl, 1B val, val&0x0F!=0):
 *   calls weak tb376fc_stylus_inject_ble_gesture(val & 0x0F).
 * ============================================================================ */
static int pen_bd_eq(const uint8_t a[6], const uint8_t b[6]) {
    for (unsigned i = 0u; i < 6u; ++i) {
        if (a[i] != b[i]) return 0;
    }
    return 1;
}

static int pen_adv_is_known(const Tb376fcBtHciBridge *br, const uint8_t peer_addr[6]) {
    if (!br || !peer_addr) return 0;
    for (unsigned i = 0u; i < br->adv_pen_bd_count && i < TB376FC_BT_PEN_MAX_ADV_BDS; ++i) {
        if (pen_bd_eq(br->adv_pen_bds[i], peer_addr)) return 1;
    }
    return 0;
}

static int pen_ad_match_ascii_prefix(const uint8_t *s, uint32_t slen, const char *prefix) {
    uint32_t i = 0u;
    while (prefix[i] != '\0') {
        if (i >= slen || s[i] != (uint8_t)prefix[i]) return 0;
        i++;
    }
    return 1;
}

static void pen_adv_note_peer(
    Tb376fcBtHciBridge *br,
    const uint8_t peer_addr[6],
    const uint8_t *ad,
    uint32_t ad_len) {
    if (!br || !br->pen_snoop_enabled || !peer_addr || !ad || ad_len < 2u) return;
    int has_pen_app = 0;
    int has_hids = 0;
    int has_pen_name = 0;
    uint32_t pos = 0u;
    while (pos + 1u < ad_len) {
        const uint8_t elen = ad[pos];
        if (elen == 0u || pos + 1u + (uint32_t)elen > ad_len) break;
        const uint8_t etype = ad[pos + 1u];
        const uint8_t *ep = ad + pos + 2u;
        const uint32_t plen = (uint32_t)(elen - 1u);
        if (etype == 0x19u && plen >= 2u) {
            /* Appearance 0x03C7 = HID Digital Pen (AP501U / Picasso) */
            if (br_rd_le16(ep) == 0x03C7u) has_pen_app = 1;
        } else if ((etype == 0x02u || etype == 0x03u) && plen >= 2u) {
            /* 16-bit Service UUID list: check for 0x1812 HIDS */
            for (uint32_t j = 0u; j + 2u <= plen; j += 2u) {
                if (br_rd_le16(ep + j) == 0x1812u) { has_hids = 1; break; }
            }
        } else if ((etype == 0x08u || etype == 0x09u) && plen >= 14u) {
            if (pen_ad_match_ascii_prefix(ep, plen, "Lenovo Tab Pen") ||
                pen_ad_match_ascii_prefix(ep, plen, "LAVIE Tab Digital Pen")) {
                has_pen_name = 1;
            }
        }
        pos += 1u + (uint32_t)elen;
    }
    if (!((has_pen_app && has_hids) || has_pen_name)) return;
    if (!pen_adv_is_known(br, peer_addr)) {
        const uint8_t idx = (br->adv_pen_bd_count < TB376FC_BT_PEN_MAX_ADV_BDS)
                            ? br->adv_pen_bd_count++
                            : 0u;
        br_copy(br->adv_pen_bds[idx], peer_addr, 6u);
    }
    for (unsigned i = 0u; i < TB376FC_BT_PEN_MAX_SLOTS; ++i) {
        if (br->pen_slots[i].active && pen_bd_eq(br->pen_slots[i].peer_addr, peer_addr)) {
            br->pen_slots[i].is_adv_ap501u = 1u;
        }
    }
}

static Tb376fcBtPenSlot *pen_slot_find(Tb376fcBtHciBridge *br, uint16_t hdl) {
    hdl &= 0x0FFFu;
    for (unsigned i = 0u; i < TB376FC_BT_PEN_MAX_SLOTS; ++i) {
        if (br->pen_slots[i].active && br->pen_slots[i].hdl == hdl) {
            return &br->pen_slots[i];
        }
    }
    return NULL;
}

static Tb376fcBtPenSlot *pen_slot_alloc(Tb376fcBtHciBridge *br, uint16_t hdl) {
    hdl &= 0x0FFFu;
    Tb376fcBtPenSlot *slot = pen_slot_find(br, hdl);
    if (slot) return slot;
    for (unsigned i = 0u; i < TB376FC_BT_PEN_MAX_SLOTS; ++i) {
        if (!br->pen_slots[i].active) {
            slot = &br->pen_slots[i];
            br_zero(slot, sizeof(*slot));
            slot->active = 1u;
            slot->hdl = hdl;
            return slot;
        }
    }
    slot = &br->pen_slots[0];
    br_zero(slot, sizeof(*slot));
    slot->active = 1u;
    slot->hdl = hdl;
    return slot;
}

static void pen_slot_clear(Tb376fcBtHciBridge *br, uint16_t hdl) {
    Tb376fcBtPenSlot *slot = pen_slot_find(br, hdl);
    if (slot) {
        br_zero(slot, sizeof(*slot));
    }
}

static void pen_slot_on_encrypt(Tb376fcBtHciBridge *br, uint16_t hdl) {
    Tb376fcBtPenSlot *slot = pen_slot_find(br, hdl);
    if (slot) {
        slot->encrypted = 1u;
    }
}

static void pen_slot_on_le_conn(Tb376fcBtHciBridge *br, uint16_t hdl, const uint8_t peer_addr[6]) {
    Tb376fcBtPenSlot *slot = pen_slot_alloc(br, hdl);
    br_zero(slot, sizeof(*slot));
    slot->active = 1u;
    slot->hdl = hdl & 0x0FFFu;
    if (peer_addr) {
        br_copy(slot->peer_addr, peer_addr, 6u);
        if (pen_adv_is_known(br, peer_addr)) {
            slot->is_adv_ap501u = 1u;
        }
        if (br->learned_pen_valid && br->learned_pen_report3_hdl != 0u &&
            pen_bd_eq(br->learned_pen_bd, peer_addr)) {
            slot->report3_val_hdl = br->learned_pen_report3_hdl;
            slot->report3_inband_id = br->learned_pen_inband_id;
            slot->verified = 1u;
            if (br->pen_log_budget > 0u) {
                br->pen_log_budget--;
                BrStrBuf sb;
                sb_init(&sb);
                sb_puts(&sb, "[tb376fc-bt][pen-snoop] reconnect hdl=0x");
                sb_puthex(&sb, slot->hdl, 4u);
                sb_puts(&sb, " att=0x");
                sb_puthex(&sb, slot->report3_val_hdl, 4u);
                sb_puts(&sb, " inb=");
                sb_putu32(&sb, slot->report3_inband_id);
                br_emit_log(br, sb.buf);
            }
        }
    }
}

static void pen_slot_maybe_verify(Tb376fcBtHciBridge *br, Tb376fcBtPenSlot *slot, const char *src) {
    if (!slot || slot->is_non_pen) return;
    if (slot->report3_val_hdl != 0u &&
        (slot->has_report3_map_sig != 0u || slot->is_pnp_ap501u != 0u || slot->is_adv_ap501u != 0u)) {
        const int first_lock = (slot->verified == 0u);
        slot->verified = 1u;
        br->learned_pen_valid = 1u;
        br->learned_pen_inband_id = slot->report3_inband_id;
        br_copy(br->learned_pen_bd, slot->peer_addr, 6u);
        br->learned_pen_report3_hdl = slot->report3_val_hdl;
        if (first_lock && br->pen_log_budget > 0u) {
            br->pen_log_budget--;
            BrStrBuf sb;
            sb_init(&sb);
            sb_puts(&sb, "[tb376fc-bt][pen-snoop] locked(");
            sb_puts(&sb, src ? src : "?");
            sb_puts(&sb, ") hdl=0x");
            sb_puthex(&sb, slot->hdl, 4u);
            sb_puts(&sb, " att=0x");
            sb_puthex(&sb, slot->report3_val_hdl, 4u);
            sb_puts(&sb, " inb=");
            sb_putu32(&sb, slot->report3_inband_id);
            sb_puts(&sb, " pnp=");
            sb_putu32(&sb, slot->is_pnp_ap501u);
            sb_puts(&sb, " rmap=");
            sb_putu32(&sb, slot->has_report3_map_sig);
            sb_puts(&sb, " adv=");
            sb_putu32(&sb, slot->is_adv_ap501u);
            br_emit_log(br, sb.buf);
        }
    }
}

static void pen_slot_check_pnp_id(Tb376fcBtHciBridge *br, Tb376fcBtPenSlot *slot, const uint8_t *val, uint32_t vlen) {
    if (!slot || !val || vlen < 7u) return;
    slot->gatt_disc_seen = 1u;
    /* BT DIS PnP ID (0x2A50): [0]=vid_src, [1..2]=VID (LE16), [3..4]=PID (LE16), [5..6]=Ver (LE16) */
    const uint16_t vid = br_rd_le16(val + 1u);
    const uint16_t pid = br_rd_le16(val + 3u);
    if (vid == 0x17EFu && pid == 0x617Fu) {
        slot->is_pnp_ap501u = 1u;
        slot->is_non_pen = 0u;
        pen_slot_maybe_verify(br, slot, "pnp");
    } else {
        slot->is_non_pen = 1u;
    }
}

static void pen_slot_scan_report_map(Tb376fcBtHciBridge *br, Tb376fcBtPenSlot *slot) {
    if (!slot || slot->has_report3_map_sig || slot->rmap_len < 5u) return;
    const uint8_t *m = slot->rmap_buf;
    const uint32_t n = (uint32_t)slot->rmap_len;
    for (uint32_t i = 0u; i + 4u < n; ++i) {
        /* HID Global Item: Report ID 2 (0x85 0x02, live AP501U 123B map) or Report ID 3 (0x85 0x03, Picasso 168B map) */
        if (m[i] == 0x85u && (m[i + 1u] == 0x02u || m[i + 1u] == 0x03u)) {
            const uint8_t rid = m[i + 1u];
            const uint32_t end = (i + 64u < n) ? (i + 64u) : n;
            for (uint32_t j = i + 2u; j + 2u < end; ++j) {
                /* Stop if a different Report ID block begins */
                if (m[j] == 0x85u && m[j + 1u] != rid) break;
                /* Local Item: Usage(0x0600) = 0x0A 0x00 0x06 OR UsageMin(0x0600) = 0x1A 0x00 0x06 */
                if ((m[j] == 0x0Au || m[j] == 0x1Au) &&
                    m[j + 1u] == 0x00u && m[j + 2u] == 0x06u) {
                    slot->has_report3_map_sig = 1u;
                    pen_slot_maybe_verify(br, slot, "rmap");
                    return;
                }
            }
        }
    }
}

static void pen_slot_add_report_char(Tb376fcBtPenSlot *slot, uint16_t decl_hdl, uint16_t val_hdl) {
    if (!slot || val_hdl == 0u) return;
    for (uint8_t i = 0u; i < slot->report_count; ++i) {
        if (slot->reports[i].val_hdl == val_hdl) return;
    }
    if (slot->report_count < TB376FC_BT_PEN_MAX_REPORTS) {
        Tb376fcBtPenReportRef *r = &slot->reports[slot->report_count++];
        r->decl_hdl = decl_hdl;
        r->val_hdl = val_hdl;
        r->ref_desc_hdl = 0u;
    }
}

static Tb376fcBtPenReportRef *pen_slot_bind_ref_desc(Tb376fcBtPenSlot *slot, uint16_t desc_hdl) {
    if (!slot || desc_hdl == 0u) return NULL;
    /* Match the nearest preceding 0x2A4D characteristic value handle (< desc_hdl). */
    Tb376fcBtPenReportRef *best = NULL;
    uint16_t best_vh = 0u;
    for (uint8_t i = 0u; i < slot->report_count; ++i) {
        if (slot->reports[i].val_hdl < desc_hdl && slot->reports[i].val_hdl >= best_vh) {
            best = &slot->reports[i];
            best_vh = slot->reports[i].val_hdl;
        }
    }
    if (best) best->ref_desc_hdl = desc_hdl;
    return best;
}

static void pen_slot_on_report_ref_val(
    Tb376fcBtHciBridge *br,
    Tb376fcBtPenSlot *slot,
    uint16_t desc_hdl,
    const uint8_t *val,
    uint32_t vlen) {
    if (!slot || !val || vlen < 2u) return;
    /* Report Reference (0x2908): [0]=Report ID, [1]=Report Type (0x01=Input).
     * AP501U (Picasso_Pen.bin @ 0x26c78) uses a SINGLE muxed 0x2A4D Input Report with
     * {0x00, 0x01} and prepends the 1-byte Report ID in-band ({0x03, mask}, 2B, H4 len=14).
     * Also support dedicated {0x03, 0x01} Input Report (1B {mask}, H4 len=13). */
    if (val[1] == 0x01u && (val[0] == 0x00u || val[0] == 0x03u)) {
        Tb376fcBtPenReportRef *matched = NULL;
        for (uint8_t i = 0u; i < slot->report_count; ++i) {
            if (slot->reports[i].ref_desc_hdl == desc_hdl) {
                matched = &slot->reports[i];
                break;
            }
        }
        if (!matched) {
            matched = pen_slot_bind_ref_desc(slot, desc_hdl);
        }
        if (matched && matched->val_hdl != 0u) {
            slot->report3_val_hdl = matched->val_hdl;
            slot->report3_inband_id = (val[0] == 0x00u) ? 1u : 0u;
            pen_slot_maybe_verify(br, slot, (val[0] == 0x00u) ? "rref0" : "rref3");
        }
    }
}

static void pen_slot_note_battery(Tb376fcBtHciBridge *br, Tb376fcBtPenSlot *slot, uint16_t ahdl, uint8_t pct) {
    if (!br || !slot || pct > 100u) return;
    const int changed = (!slot->batt_valid || slot->batt_pct != pct);
    slot->batt_valid = 1u;
    slot->batt_pct = pct;
    br->pen_last_batt_pct = pct;
    if (changed && br->pen_log_budget > 0u) {
        br->pen_log_budget--;
        BrStrBuf sb;
        sb_init(&sb);
        sb_puts(&sb, "[tb376fc-bt][pen-snoop] batt=");
        sb_putu32(&sb, pct);
        sb_puts(&sb, "% hdl=0x");
        sb_puthex(&sb, slot->hdl, 4u);
        sb_puts(&sb, " att=0x");
        sb_puthex(&sb, ahdl, 4u);
        br_emit_log(br, sb.buf);
    }
}

static int pen_is_ap501u_single_bit_mask(uint8_t b) {
    return (b == 0x01u || b == 0x02u || b == 0x04u || b == 0x08u || b == 0x10u);
}

static void pen_snoop_handle_att_tx(Tb376fcBtHciBridge *br, Tb376fcBtPenSlot *slot, const uint8_t *att, uint32_t alen) {
    (void)br;
    if (!slot || !att || alen < 1u) return;
    const uint8_t op = att[0];
    if (op == 0x08u && alen == 7u) {
        /* ATT_READ_BY_TYPE_REQ (16-bit UUID): [1..2]=start, [3..4]=end, [5..6]=uuid16 */
        slot->pending_op = op;
        slot->pending_uuid16 = br_rd_le16(att + 5u);
        slot->pending_handle = 0u;
        slot->pending_offset = 0u;
    } else if (op == 0x0Au && alen == 3u) {
        /* ATT_READ_REQ: [1..2]=att_handle */
        slot->pending_op = op;
        slot->pending_handle = br_rd_le16(att + 1u);
        slot->pending_offset = 0u;
        slot->pending_uuid16 = 0u;
    } else if (op == 0x0Cu && alen == 5u) {
        /* ATT_READ_BLOB_REQ: [1..2]=att_handle, [3..4]=offset */
        slot->pending_op = op;
        slot->pending_handle = br_rd_le16(att + 1u);
        slot->pending_offset = br_rd_le16(att + 3u);
        slot->pending_uuid16 = 0u;
    } else if (op == 0x04u && alen == 5u) {
        /* ATT_FIND_INFO_REQ */
        slot->pending_op = op;
        slot->pending_uuid16 = 0u;
        slot->pending_handle = 0u;
        slot->pending_offset = 0u;
    } else if (op == 0x06u || op == 0x10u || op == 0x12u) {
        /* Other synchronous ATT requests: clear stale pending state */
        slot->pending_op = op;
        slot->pending_uuid16 = 0u;
        slot->pending_handle = 0u;
        slot->pending_offset = 0u;
    }
}

static void pen_snoop_handle_att_rx(Tb376fcBtHciBridge *br, Tb376fcBtPenSlot *slot, const uint8_t *att, uint32_t alen) {
    if (!br || !slot || !att || alen < 1u) return;
    const uint8_t op = att[0];

    /* Fast path: ATT_HANDLE_VALUE_NTF (0x1B): [1..2]=att_hdl, [3..]=value */
    if (op == 0x1Bu && alen >= 4u) {
        const uint16_t nhdl = br_rd_le16(att + 1u);
        if (slot->batt_val_hdl != 0u && nhdl == slot->batt_val_hdl && alen == 4u && att[3] <= 100u) {
            pen_slot_note_battery(br, slot, nhdl, att[3]);
            return;
        }

        /* Compact throttled hex diagnostic for first 8 ATT 0x1B notifications on AP501U / bonded LE links */
        const int diag_interesting = (!slot->is_non_pen) &&
            (slot->verified || slot->is_pnp_ap501u || slot->has_report3_map_sig ||
             slot->is_adv_ap501u || (slot->encrypted && !slot->gatt_disc_seen && (alen == 4u || alen == 5u)));
        if (diag_interesting && slot->ntf_diag_logged < 8u && br->pen_log_budget > 0u) {
            slot->ntf_diag_logged++;
            br->pen_log_budget--;
            BrStrBuf sb;
            sb_init(&sb);
            sb_puts(&sb, "[tb376fc-bt][pen-snoop] ntf hdl=0x");
            sb_puthex(&sb, slot->hdl, 4u);
            sb_puts(&sb, " att=0x");
            sb_puthex(&sb, nhdl, 4u);
            sb_puts(&sb, " alen=");
            sb_putu32(&sb, alen);
            sb_puts(&sb, " v=");
            for (uint32_t j = 3u; j < alen && j < 11u; ++j) {
                sb_puthex(&sb, att[j], 2u);
            }
            sb_puts(&sb, " ver=");
            sb_putu32(&sb, slot->verified);
            br_emit_log(br, sb.buf);
        }

        /* Cached/bonded reconnect fallback: when iPadOS skips GATT discovery via its UFS cache,
         * lock AP501U's in-band Consumer Report ({0x02|0x03, mask}, alen=5, H4 len=14) dynamically. */
        if (!slot->verified && !slot->is_non_pen &&
            alen == 5u && (att[3] == 0x02u || att[3] == 0x03u) &&
            pen_is_ap501u_single_bit_mask(att[4])) {
            int allow_auto_lock = 0;
            const char *lock_src = "auto";
            if (slot->is_pnp_ap501u || slot->has_report3_map_sig || slot->is_adv_ap501u) {
                allow_auto_lock = 1;
                lock_src = slot->is_adv_ap501u ? "adv" : "id";
            } else if (slot->encrypted && !slot->gatt_disc_seen &&
                       nhdl >= 0x0022u && nhdl <= 0x0030u) {
                allow_auto_lock = 1;
                lock_src = "bond";
            }
            if (allow_auto_lock) {
                slot->report3_val_hdl = nhdl;
                slot->report3_inband_id = 1u;
                slot->verified = 1u;
                br->learned_pen_valid = 1u;
                br->learned_pen_inband_id = 1u;
                br_copy(br->learned_pen_bd, slot->peer_addr, 6u);
                br->learned_pen_report3_hdl = nhdl;
                if (br->pen_log_budget > 0u) {
                    br->pen_log_budget--;
                    BrStrBuf sb;
                    sb_init(&sb);
                    sb_puts(&sb, "[tb376fc-bt][pen-snoop] locked(");
                    sb_puts(&sb, lock_src);
                    sb_puts(&sb, ") hdl=0x");
                    sb_puthex(&sb, slot->hdl, 4u);
                    sb_puts(&sb, " att=0x");
                    sb_puthex(&sb, nhdl, 4u);
                    sb_puts(&sb, " inb=1");
                    br_emit_log(br, sb.buf);
                }
            }
        }

        if (slot->verified && nhdl == slot->report3_val_hdl) {
            int matched = 0;
            uint8_t raw_byte = 0u;
            uint8_t rid = 0u;
            if (slot->report3_inband_id != 0u && alen == 5u &&
                (att[3] == 0x02u || att[3] == 0x03u)) {
                /* AP501U exact H4 len=14: [0x1B, hdl_lo, hdl_hi, 0x02|0x03, mask]
                 * (live AP501U 123B map uses rid=0x02; Picasso_Pen v1.18 168B map uses rid=0x03) */
                rid = att[3];
                raw_byte = att[4];
                matched = 1;
            } else if (slot->report3_inband_id != 1u && alen == 4u) {
                /* Dedicated Report ID 3 H4 len=13: [0x1B, hdl_lo, hdl_hi, mask] */
                rid = 3u;
                raw_byte = att[3];
                matched = 1;
            }
            if (matched) {
                const uint8_t mask = (uint8_t)(raw_byte & 0x0Fu);
                if (mask != 0u) {
                    br->pen_gestures_emitted++;
                    br->pen_last_gesture_mask = mask;
                    tb376fc_stylus_inject_ble_gesture(mask);
                    if (br->pen_log_budget > 0u) {
                        br->pen_log_budget--;
                        BrStrBuf sb;
                        sb_init(&sb);
                        sb_puts(&sb, "[tb376fc-bt][pen-snoop] gesture mask=0x");
                        sb_puthex(&sb, mask, 2u);
                        sb_puts(&sb, " rid=");
                        sb_putu32(&sb, rid);
                        sb_puts(&sb, " att=0x");
                        sb_puthex(&sb, nhdl, 4u);
                        sb_puts(&sb, " cnt=");
                        sb_putu32(&sb, (uint32_t)br->pen_gestures_emitted);
                        sb_puts(&sb, " -> inject");
                        br_emit_log(br, sb.buf);
                    }
                }
            }
        }
        return;
    }

    if (op == 0x01u) {
        /* ATT_ERROR_RSP clears pending request */
        slot->pending_op = 0u;
        return;
    }

    if (op == 0x09u && alen >= 4u) {
        /* ATT_READ_BY_TYPE_RSP: [1]=entry_len, [2..]=entries */
        const uint8_t elen = att[1];
        if (elen >= 3u) {
            if (slot->pending_op == 0x08u && slot->pending_uuid16 == 0x2803u && elen == 7u) {
                /* Characteristic Declaration (16-bit UUID): [0..1]=decl, [2]=props, [3..4]=val, [5..6]=uuid16 */
                slot->gatt_disc_seen = 1u;
                for (uint32_t off = 2u; off + 7u <= alen; off += 7u) {
                    const uint16_t dhdl = br_rd_le16(att + off);
                    const uint16_t vhdl = br_rd_le16(att + off + 3u);
                    const uint16_t cuuid = br_rd_le16(att + off + 5u);
                    if (cuuid == 0x2A50u) {
                        slot->pnp_val_hdl = vhdl;
                    } else if (cuuid == 0x2A4Bu) {
                        slot->report_map_val_hdl = vhdl;
                    } else if (cuuid == 0x2A4Du) {
                        pen_slot_add_report_char(slot, dhdl, vhdl);
                    } else if (cuuid == 0x2A19u) {
                        slot->batt_val_hdl = vhdl;
                    }
                }
            } else if (slot->pending_op == 0x08u && slot->pending_uuid16 == 0x2A50u && elen >= 9u) {
                /* Direct ReadByType of PNP ID (0x2A50) */
                for (uint32_t off = 2u; off + elen <= alen; off += elen) {
                    pen_slot_check_pnp_id(br, slot, att + off + 2u, (uint32_t)(elen - 2u));
                }
            } else if (slot->pending_op == 0x08u && slot->pending_uuid16 == 0x2908u && elen >= 4u) {
                /* Direct ReadByType of Report Reference (0x2908) */
                for (uint32_t off = 2u; off + elen <= alen; off += elen) {
                    const uint16_t dhdl = br_rd_le16(att + off);
                    pen_slot_on_report_ref_val(br, slot, dhdl, att + off + 2u, (uint32_t)(elen - 2u));
                }
            } else if (slot->pending_op == 0x08u && slot->pending_uuid16 == 0x2A19u &&
                       elen >= 3u && alen >= 5u && (2u + (uint32_t)elen) <= alen) {
                /* Direct ReadByType of Battery Level (0x2A19): [0..1]=hdl, [2]=batt_pct */
                const uint16_t bhdl = br_rd_le16(att + 2u);
                slot->batt_val_hdl = bhdl;
                if (att[4] <= 100u) pen_slot_note_battery(br, slot, bhdl, att[4]);
            }
        }
        slot->pending_op = 0u;
    } else if (op == 0x05u && alen >= 6u && att[1] == 0x01u) {
        /* ATT_FIND_INFO_RSP (format=0x01: 16-bit UUID pairs [hdl(2), uuid16(2)]) */
        for (uint32_t off = 2u; off + 4u <= alen; off += 4u) {
            const uint16_t dhdl = br_rd_le16(att + off);
            const uint16_t duuid = br_rd_le16(att + off + 2u);
            if (duuid == 0x2908u) {
                (void)pen_slot_bind_ref_desc(slot, dhdl);
            }
        }
        slot->pending_op = 0u;
    } else if ((op == 0x0Bu || op == 0x0Du) && alen >= 2u) {
        /* ATT_READ_RSP (0x0B) or ATT_READ_BLOB_RSP (0x0D) */
        const uint16_t ahdl = slot->pending_handle;
        const uint16_t aoff = (op == 0x0Du) ? slot->pending_offset : 0u;
        const uint8_t *val = att + 1u;
        const uint32_t vlen = alen - 1u;
        if (ahdl != 0u) {
            if (ahdl == slot->pnp_val_hdl && aoff == 0u) {
                pen_slot_check_pnp_id(br, slot, val, vlen);
            } else if (ahdl == slot->batt_val_hdl && aoff == 0u && vlen == 1u && val[0] <= 100u) {
                pen_slot_note_battery(br, slot, ahdl, val[0]);
            } else if (ahdl == slot->report_map_val_hdl) {
                slot->gatt_disc_seen = 1u;
                if (aoff == 0u) {
                    slot->rmap_len = 0u;
                }
                if (aoff < TB376FC_BT_PEN_RMAP_CAP) {
                    uint32_t copy_n = vlen;
                    if ((uint32_t)aoff + copy_n > TB376FC_BT_PEN_RMAP_CAP) {
                        copy_n = TB376FC_BT_PEN_RMAP_CAP - (uint32_t)aoff;
                    }
                    br_copy(slot->rmap_buf + aoff, val, copy_n);
                    const uint16_t new_end = (uint16_t)((uint32_t)aoff + copy_n);
                    if (new_end > slot->rmap_len) slot->rmap_len = new_end;
                    pen_slot_scan_report_map(br, slot);
                }
            } else if (aoff == 0u && vlen == 2u) {
                int matched_ref = 0;
                for (uint8_t i = 0u; i < slot->report_count; ++i) {
                    if (slot->reports[i].ref_desc_hdl == ahdl) {
                        pen_slot_on_report_ref_val(br, slot, ahdl, val, vlen);
                        matched_ref = 1;
                        break;
                    }
                }
                if (!matched_ref && val[1] == 0x01u && (val[0] == 0x00u || val[0] == 0x03u)) {
                    for (uint8_t i = 0u; i < slot->report_count; ++i) {
                        if (slot->reports[i].ref_desc_hdl == 0u &&
                            ahdl > slot->reports[i].val_hdl &&
                            ahdl <= (uint16_t)(slot->reports[i].val_hdl + 3u)) {
                            slot->reports[i].ref_desc_hdl = ahdl;
                            pen_slot_on_report_ref_val(br, slot, ahdl, val, vlen);
                            break;
                        }
                    }
                }
            }
        }
        slot->pending_op = 0u;
    }
}

static void pen_snoop_feed_l2cap_att(
    Tb376fcBtHciBridge *br,
    const uint8_t *pkt,
    uint32_t len,
    int is_rx) {
    if (!br || !br->pen_snoop_enabled || !pkt || len < 5u || pkt[0] != TB376FC_BT_BRIDGE_H4_ACL) return;
    const uint16_t hf = br_rd_le16(pkt + 1u);
    const uint16_t hdl = hf & 0x0FFFu;
    const uint8_t pb = (uint8_t)((hf >> 12u) & 0x03u);
    if (!le_conn_contains(br, hdl)) return;

    Tb376fcBtPenSlot *slot = pen_slot_find(br, hdl);
    if (!slot) slot = pen_slot_alloc(br, hdl);
    if (!slot) return;

    uint8_t *buf = is_rx ? slot->rx_buf : slot->tx_buf;
    const uint32_t cap = is_rx ? TB376FC_BT_PEN_ATT_BUF_CAP : (uint32_t)sizeof(slot->tx_buf);
    uint8_t *active = is_rx ? &slot->rx_active : &slot->tx_active;
    uint16_t *expected = is_rx ? &slot->rx_expected : &slot->tx_expected;
    uint16_t *cur_len = is_rx ? &slot->rx_len : &slot->tx_len;

    const uint32_t acl_pay_len = len - 5u;
    if (pb == 0u || pb == 2u) {
        *active = 0u;
        *expected = 0u;
        *cur_len = 0u;
        if (acl_pay_len < 4u) return;
        const uint16_t l2len = br_rd_le16(pkt + 5u);
        const uint16_t cid = br_rd_le16(pkt + 7u);
        if (cid != 0x0004u || l2len == 0u || l2len > cap) return;
        const uint32_t frag = acl_pay_len - 4u;
        const uint32_t take = (frag > l2len) ? l2len : frag;
        if (take > 0u) br_copy(buf, pkt + 9u, take);
        if (take >= l2len) {
            if (is_rx) pen_snoop_handle_att_rx(br, slot, buf, l2len);
            else pen_snoop_handle_att_tx(br, slot, buf, l2len);
        } else {
            *active = 1u;
            *expected = l2len;
            *cur_len = (uint16_t)take;
        }
    } else if (pb == 1u && *active != 0u) {
        if (acl_pay_len == 0u) return;
        const uint32_t rem = (uint32_t)(*expected) - (uint32_t)(*cur_len);
        const uint32_t take = (acl_pay_len > rem) ? rem : acl_pay_len;
        br_copy(buf + (*cur_len), pkt + 5u, take);
        *cur_len = (uint16_t)(*cur_len + take);
        if (*cur_len >= *expected) {
            const uint16_t done_len = *expected;
            *active = 0u;
            *expected = 0u;
            *cur_len = 0u;
            if (is_rx) pen_snoop_handle_att_rx(br, slot, buf, done_len);
            else pen_snoop_handle_att_tx(br, slot, buf, done_len);
        }
    }
}

/* ============================================================================
 * Pure scalar C11 AES-128 + BT 5.4 Vol 3 Part H 2.2.3/2.2.4 SMP c1() & s1()
 * (zero FP/SIMD, zero libc builtins, 32B stack — safe in XNU kernel context).
 * Used to transparently bridge SMP Legacy Just-Works (TK=0) when 0x2043 uses
 * Public Own_Address_Type=0 (WCN7750 Orne real-BLE-mouse quirk) while Apple
 * bluetoothd tracks its 0x2005 RPA.
 * ============================================================================ */
static const uint8_t kAesSbox[256] = {
    0x63u,0x7cu,0x77u,0x7bu,0xf2u,0x6bu,0x6fu,0xc5u,0x30u,0x01u,0x67u,0x2bu,0xfeu,0xd7u,0xabu,0x76u,
    0xcau,0x82u,0xc9u,0x7du,0xfau,0x59u,0x47u,0xf0u,0xadu,0xd4u,0xa2u,0xafu,0x9cu,0xa4u,0x72u,0xc0u,
    0xb7u,0xfdu,0x93u,0x26u,0x36u,0x3fu,0xf7u,0xccu,0x34u,0xa5u,0xe5u,0xf1u,0x71u,0xd8u,0x31u,0x15u,
    0x04u,0xc7u,0x23u,0xc3u,0x18u,0x96u,0x05u,0x9au,0x07u,0x12u,0x80u,0xe2u,0xebu,0x27u,0xb2u,0x75u,
    0x09u,0x83u,0x2cu,0x1au,0x1bu,0x6eu,0x5au,0xa0u,0x52u,0x3bu,0xd6u,0xb3u,0x29u,0xe3u,0x2fu,0x84u,
    0x53u,0xd1u,0x00u,0xedu,0x20u,0xfcu,0xb1u,0x5bu,0x6au,0xcbu,0xbeu,0x39u,0x4au,0x4cu,0x58u,0xcfu,
    0xd0u,0xefu,0xaau,0xfbu,0x43u,0x4du,0x33u,0x85u,0x45u,0xf9u,0x02u,0x7fu,0x50u,0x3cu,0x9fu,0xa8u,
    0x51u,0xa3u,0x40u,0x8fu,0x92u,0x9du,0x38u,0xf5u,0xbcu,0xb6u,0xdau,0x21u,0x10u,0xffu,0xf3u,0xd2u,
    0xcdu,0x0cu,0x13u,0xecu,0x5fu,0x97u,0x44u,0x17u,0xc4u,0xa7u,0x7eu,0x3du,0x64u,0x5du,0x19u,0x73u,
    0x60u,0x81u,0x4fu,0xdcu,0x22u,0x2au,0x90u,0x88u,0x46u,0xeeu,0xb8u,0x14u,0xdeu,0x5eu,0x0bu,0xdbu,
    0xe0u,0x32u,0x3au,0x0au,0x49u,0x06u,0x24u,0x5cu,0xc2u,0xd3u,0xacu,0x62u,0x91u,0x95u,0xe4u,0x79u,
    0xe7u,0xc8u,0x37u,0x6du,0x8du,0xd5u,0x4eu,0xa9u,0x6cu,0x56u,0xf4u,0xeau,0x65u,0x7au,0xaeu,0x08u,
    0xbau,0x78u,0x25u,0x2eu,0x1cu,0xa6u,0xb4u,0xc6u,0xe8u,0xddu,0x74u,0x1fu,0x4bu,0xbdu,0x8bu,0x8au,
    0x70u,0x3eu,0xb5u,0x66u,0x48u,0x03u,0xf6u,0x0eu,0x61u,0x35u,0x57u,0xb9u,0x86u,0xc1u,0x1du,0x9eu,
    0xe1u,0xf8u,0x98u,0x11u,0x69u,0xd9u,0x8eu,0x94u,0x9bu,0x1eu,0x87u,0xe9u,0xceu,0x55u,0x28u,0xdfu,
    0x8cu,0xa1u,0x89u,0x0du,0xbfu,0xe6u,0x42u,0x68u,0x41u,0x99u,0x2du,0x0fu,0xb0u,0x54u,0xbbu,0x16u
};

static uint8_t aes_xtime(uint8_t x) {
    return (uint8_t)((uint8_t)(x << 1u) ^ ((x & 0x80u) ? 0x1Bu : 0x00u));
}

static void smp_aes128_e_msb(const uint8_t key_msb[16], const uint8_t in_msb[16], uint8_t out_msb[16]) {
    static const uint8_t kRcon[10] = {
        0x01u, 0x02u, 0x04u, 0x08u, 0x10u, 0x20u, 0x40u, 0x80u, 0x1Bu, 0x36u
    };
    uint8_t st[16];
    uint8_t rk[16];
    for (unsigned i = 0u; i < 16u; ++i) {
        rk[i] = key_msb[i];
        st[i] = (uint8_t)(in_msb[i] ^ rk[i]);
    }
    for (unsigned rnd = 0u; rnd < 10u; ++rnd) {
        /* SubBytes */
        for (unsigned i = 0u; i < 16u; ++i) st[i] = kAesSbox[st[i]];
        /* ShiftRows (column-major AES state: col c, row r -> index c*4 + r) */
        uint8_t t = st[1];
        st[1] = st[5]; st[5] = st[9]; st[9] = st[13]; st[13] = t;
        t = st[2]; st[2] = st[10]; st[10] = t;
        t = st[6]; st[6] = st[14]; st[14] = t;
        t = st[15];
        st[15] = st[11]; st[11] = st[7]; st[7] = st[3]; st[3] = t;
        /* MixColumns (rounds 0..8 only) */
        if (rnd < 9u) {
            for (unsigned c = 0u; c < 4u; ++c) {
                uint8_t *col = st + (c * 4u);
                const uint8_t a0 = col[0], a1 = col[1], a2 = col[2], a3 = col[3];
                const uint8_t xr = (uint8_t)(a0 ^ a1 ^ a2 ^ a3);
                col[0] ^= (uint8_t)(xr ^ aes_xtime((uint8_t)(a0 ^ a1)));
                col[1] ^= (uint8_t)(xr ^ aes_xtime((uint8_t)(a1 ^ a2)));
                col[2] ^= (uint8_t)(xr ^ aes_xtime((uint8_t)(a2 ^ a3)));
                col[3] ^= (uint8_t)(xr ^ aes_xtime((uint8_t)(a3 ^ a0)));
            }
        }
        /* KeyExpansion step for next round */
        rk[0] ^= (uint8_t)(kAesSbox[rk[13]] ^ kRcon[rnd]);
        rk[1] ^= kAesSbox[rk[14]];
        rk[2] ^= kAesSbox[rk[15]];
        rk[3] ^= kAesSbox[rk[12]];
        for (unsigned i = 4u; i < 16u; ++i) {
            rk[i] ^= rk[i - 4u];
        }
        /* AddRoundKey */
        for (unsigned i = 0u; i < 16u; ++i) st[i] ^= rk[i];
    }
    for (unsigned i = 0u; i < 16u; ++i) out_msb[i] = st[i];
}

void tb376fc_bt_smp_c1(
    const uint8_t k_lsb[16],
    const uint8_t r_lsb[16],
    const uint8_t preq_lsb[7],
    const uint8_t pres_lsb[7],
    uint8_t iat,
    const uint8_t ia_lsb[6],
    uint8_t rat,
    const uint8_t ra_lsb[6],
    uint8_t out_lsb[16]) {
    uint8_t k_msb[16], r_msb[16], p1[16], p2[16], x1[16], e1[16], e2[16];
    for (unsigned i = 0u; i < 16u; ++i) {
        k_msb[i] = k_lsb[15u - i];
        r_msb[i] = r_lsb[15u - i];
    }
    /* p1 (MSB..LSB) = pres || preq || rat' || iat' */
    for (unsigned i = 0u; i < 7u; ++i) {
        p1[i]      = pres_lsb[6u - i];
        p1[7u + i] = preq_lsb[6u - i];
    }
    p1[14] = (uint8_t)(rat & 0x01u);
    p1[15] = (uint8_t)(iat & 0x01u);
    /* p2 (MSB..LSB) = padding(4B=0) || ia || ra */
    p2[0] = 0u; p2[1] = 0u; p2[2] = 0u; p2[3] = 0u;
    for (unsigned i = 0u; i < 6u; ++i) {
        p2[4u + i]  = ia_lsb[5u - i];
        p2[10u + i] = ra_lsb[5u - i];
    }
    for (unsigned i = 0u; i < 16u; ++i) x1[i] = (uint8_t)(r_msb[i] ^ p1[i]);
    smp_aes128_e_msb(k_msb, x1, e1);
    for (unsigned i = 0u; i < 16u; ++i) x1[i] = (uint8_t)(e1[i] ^ p2[i]);
    smp_aes128_e_msb(k_msb, x1, e2);
    for (unsigned i = 0u; i < 16u; ++i) out_lsb[i] = e2[15u - i];
}

void tb376fc_bt_smp_s1(
    const uint8_t k_lsb[16],
    const uint8_t r1_lsb[16],
    const uint8_t r2_lsb[16],
    uint8_t out_lsb[16]) {
    uint8_t k_msb[16], rprime[16], emsb[16];
    for (unsigned i = 0u; i < 16u; ++i) k_msb[i] = k_lsb[15u - i];
    for (unsigned i = 0u; i < 8u; ++i) {
        rprime[i]      = r1_lsb[7u - i];
        rprime[8u + i] = r2_lsb[7u - i];
    }
    smp_aes128_e_msb(k_msb, rprime, emsb);
    for (unsigned i = 0u; i < 16u; ++i) out_lsb[i] = emsb[15u - i];
}

static Tb376fcBtSmpSlot *smp_slot_find(Tb376fcBtHciBridge *br, uint16_t hdl) {
    hdl &= 0x0FFFu;
    for (uint8_t i = 0u; i < TB376FC_BT_BRIDGE_MAX_LE_CONNS; ++i) {
        if (br->smp_slots[i].active && br->smp_slots[i].hdl == hdl) {
            return &br->smp_slots[i];
        }
    }
    return NULL;
}

static Tb376fcBtSmpSlot *smp_slot_alloc(Tb376fcBtHciBridge *br, uint16_t hdl) {
    hdl &= 0x0FFFu;
    Tb376fcBtSmpSlot *s = smp_slot_find(br, hdl);
    if (!s) {
        for (uint8_t i = 0u; i < TB376FC_BT_BRIDGE_MAX_LE_CONNS; ++i) {
            if (!br->smp_slots[i].active) {
                s = &br->smp_slots[i];
                break;
            }
        }
    }
    if (!s) s = &br->smp_slots[0];
    br_zero(s, sizeof(*s));
    s->hdl = hdl;
    s->active = 1u;
    return s;
}

static void smp_slot_clear(Tb376fcBtHciBridge *br, uint16_t hdl) {
    Tb376fcBtSmpSlot *s = smp_slot_find(br, hdl);
    if (s) br_zero(s, sizeof(*s));
}

static int br_bd_eq(const uint8_t a[6], const uint8_t b[6]) {
    for (unsigned i = 0u; i < 6u; ++i) {
        if (a[i] != b[i]) return 0;
    }
    return 1;
}

static int br_bd_nonzero(const uint8_t bd[6]) {
    for (unsigned i = 0u; i < 6u; ++i) {
        if (bd[i] != 0u) return 1;
    }
    return 0;
}

static void fal_note_add(Tb376fcBtHciBridge *br, uint8_t atype, const uint8_t bd[6]) {
    if (!br || !bd) return;
    if (br->last_fal_valid == 0u || !br_bd_eq(br->last_fal_bd, bd)) {
        if (br->fal_entry_count < 0xFFu) {
            br->fal_entry_count++;
        }
    }
    br->last_fal_at = atype;
    br_copy(br->last_fal_bd, bd, 6u);
    br->last_fal_valid = 1u;
    br->fal_adv_log_rem = 4u;
}

/* 4-entry LRU cache of peers that require own=1 (RPA) for native SC/Passkey SMP pairing. */
static void rpa_peer_cache_record(Tb376fcBtHciBridge *br, const uint8_t bd[6]) {
    if (!br || !bd || !br_bd_nonzero(bd)) return;
    uint8_t pos = br->rpa_peer_count;
    for (uint8_t i = 0u; i < br->rpa_peer_count && i < TB376FC_BT_RPA_PEER_CACHE_CAP; ++i) {
        if (br_bd_eq(br->rpa_peer_bd[i], bd)) {
            pos = i;
            break;
        }
    }
    if (pos >= TB376FC_BT_RPA_PEER_CACHE_CAP) {
        pos = (uint8_t)(TB376FC_BT_RPA_PEER_CACHE_CAP - 1u);
    } else if (pos == br->rpa_peer_count) {
        br->rpa_peer_count++;
    }
    for (uint8_t i = pos; i > 0u; --i) {
        br_copy(br->rpa_peer_bd[i], br->rpa_peer_bd[i - 1u], 6u);
    }
    br_copy(br->rpa_peer_bd[0], bd, 6u);
}

static int rpa_peer_cache_lookup(Tb376fcBtHciBridge *br, const uint8_t bd[6]) {
    if (!br || !bd || !br_bd_nonzero(bd)) return 0;
    for (uint8_t i = 0u; i < br->rpa_peer_count && i < TB376FC_BT_RPA_PEER_CACHE_CAP; ++i) {
        if (br_bd_eq(br->rpa_peer_bd[i], bd)) {
            if (i > 0u) {
                uint8_t hit[6];
                br_copy(hit, br->rpa_peer_bd[i], 6u);
                for (uint8_t j = i; j > 0u; --j) {
                    br_copy(br->rpa_peer_bd[j], br->rpa_peer_bd[j - 1u], 6u);
                }
                br_copy(br->rpa_peer_bd[0], hit, 6u);
            }
            return 1;
        }
    }
    return 0;
}

static void smp_note_pairing_failed(
    Tb376fcBtHciBridge *br,
    Tb376fcBtSmpSlot *slot,
    uint8_t reason,
    int is_rx) {
    if (!br || !slot || !slot->own_bridged || slot->role != 0u) return;
    /* Trigger RPA fallback when own=0 Public bridge broke SMP:
     *  - Confirm Value Failed (0x04): Passkey/MITM c1() mismatch (or any c1 mismatch on own=0)
     *  - Unspecified Reason (0x08) or Auth Requirements (0x03) after non-Just-Works Pairing Response
     *  - Auth Requirements (0x03) immediately after Pairing Request when bridge stripped SC (0x08) */
    const int confirm_fail = (reason == 0x04u);
    const int non_jw_fail =
        (slot->smp_non_jw != 0u &&
         (reason == 0x04u || reason == 0x08u || reason == 0x03u ||
          reason == 0x07u || reason == 0x0Au || reason == 0x0Bu));
    const int sc_stripped_rej =
        (is_rx &&
         (reason == 0x03u || reason == 0x05u || reason == 0x07u ||
          reason == 0x0Au || reason == 0x0Du) &&
         slot->smp_state >= 1u && (slot->preq_bt[3] & 0x08u) != 0u);
    if (confirm_fail || non_jw_fail || sc_stripped_rej) {
        rpa_peer_cache_record(br, slot->peer_addr);
        if (br->diag_log_budget > 0u) {
            br->diag_log_budget--;
            BrStrBuf sb;
            sb_init(&sb);
            sb_puts(&sb, is_rx ? "[tb376fc-bt][smp-br] rx 0x05 rsn=0x"
                               : "[tb376fc-bt][smp-br] tx 0x05 rsn=0x");
            sb_puthex(&sb, reason, 2u);
            sb_puts(&sb, " -> cache rpa-fallback bd=");
            sb_puthex(&sb, slot->peer_addr[5], 2u);
            sb_puts(&sb, ":");
            sb_puthex(&sb, slot->peer_addr[4], 2u);
            sb_puts(&sb, "..");
            sb_puthex(&sb, slot->peer_addr[0], 2u);
            sb_puts(&sb, " n=");
            sb_putu32(&sb, br->rpa_peer_count);
            br_emit_log(br, sb.buf);
        }
    }
}

static uint32_t smp_push_host_acl_cid6(Tb376fcBtHciBridge *br, uint16_t hdl, uint8_t code, const uint8_t payload[16]) {
    uint8_t pkt[26];
    pkt[0] = TB376FC_BT_BRIDGE_H4_ACL;
    br_wr_le16(pkt + 1u, (uint16_t)((hdl & 0x0FFFu) | 0x2000u)); /* PB=2 First Auto-Flushable (C->H) */
    br_wr_le16(pkt + 3u, 21u);
    br_wr_le16(pkt + 5u, 17u);
    br_wr_le16(pkt + 7u, 0x0006u);
    pkt[9] = code;
    br_copy(pkt + 10u, payload, 16u);
    const uint32_t n = rb_push_all(&br->host_rx_q, pkt, sizeof(pkt));
    if (n == sizeof(pkt)) br->host_rx_pkts++;
    return n;
}

static uint32_t smp_push_host_nocp(Tb376fcBtHciBridge *br, uint16_t hdl, uint16_t count) {
    uint8_t ev[8];
    ev[0] = TB376FC_BT_BRIDGE_H4_EVT;
    ev[1] = HCI_EVT_NUM_COMPLETED_PKTS;
    ev[2] = 5u;
    ev[3] = 1u;
    br_wr_le16(ev + 4u, hdl & 0x0FFFu);
    br_wr_le16(ev + 6u, count);
    const uint32_t n = rb_push_all(&br->host_rx_q, ev, sizeof(ev));
    if (n == sizeof(ev)) br->host_rx_pkts++;
    return n;
}

static int smp_push_uart_acl_cid6(Tb376fcBtHciBridge *br, uint16_t hdl, uint8_t code, const uint8_t payload[16]) {
    uint8_t pkt[26];
    pkt[0] = TB376FC_BT_BRIDGE_H4_ACL;
    br_wr_le16(pkt + 1u, (uint16_t)(hdl & 0x0FFFu)); /* PB=0 First Non-Auto-Flushable (H->C LE) */
    br_wr_le16(pkt + 3u, 21u);
    br_wr_le16(pkt + 5u, 17u);
    br_wr_le16(pkt + 7u, 0x0006u);
    pkt[9] = code;
    br_copy(pkt + 10u, payload, 16u);
    if (rb_push_all(&br->uart_tx_q, pkt, sizeof(pkt)) == sizeof(pkt)) {
        br->uart_tx_pkts++;
        return 1;
    }
    return 0;
}

static uint32_t handle_host_tx_packet(Tb376fcBtHciBridge *br, const uint8_t *pkt, uint32_t len) {
    br->host_tx_pkts++;
    if (len < 4u || pkt[0] != TB376FC_BT_BRIDGE_H4_CMD) {
        /* ACL (0x02), SCO (0x03), ISO (0x05): forward to physical QCA Orne UART.
         * Bluetooth Core Spec Vol 4 Part E 5.4.2 FORBIDS PB=0b10 (flushable) on LE-U ACL
         * handles — Apple/Broadcom bluetoothd sends PB=0b10 on LE handles, which QCA Orne
         * BT 5.4 silently drops! Normalize PB=0b10 -> PB=0b00 strictly on active LE handles. */
        if (pkt[0] == TB376FC_BT_BRIDGE_H4_ACL && len >= 5u) {
            const uint16_t hf = br_rd_le16(pkt + 1u);
            const uint16_t hdl = hf & 0x0FFFu;
            const uint8_t pb = (uint8_t)((hf >> 12u) & 0x3u);
            const int is_le = le_conn_contains(br, hdl);
            const uint8_t new_pb = (is_le && pb == 2u) ? 0u : pb;
            br->acl_tx_pkts++;
            br->acl_tx_bytes += (uint64_t)len;
            if (is_le && br->pen_snoop_enabled) {
                pen_snoop_feed_l2cap_att(br, pkt, len, 0);
            } else if (!is_le) {
                log_classic_a2dp_snoop(br, pkt, len, 0);
            }
            const int is_smp = (is_le && (pb == 0u || pb == 2u) &&
                                len >= 9u && br_rd_le16(pkt + 7u) == 0x0006u);
            if ((br->acl_tx_diag_cnt < 32u || is_smp) && br->diag_log_budget > 0u) {
                br->acl_tx_diag_cnt++;
                br->diag_log_budget--;
                BrStrBuf sb;
                sb_init(&sb);
                sb_puts(&sb, "[tb376fc-bt][diag] acl-tx hdl=0x");
                sb_puthex(&sb, hdl, 4u);
                sb_puts(&sb, " le=");
                sb_putu32(&sb, (uint32_t)is_le);
                sb_puts(&sb, " pb=");
                sb_putu32(&sb, pb);
                if (new_pb != pb) {
                    sb_puts(&sb, "->");
                    sb_putu32(&sb, new_pb);
                }
                sb_puts(&sb, " bc=");
                sb_putu32(&sb, (uint32_t)((hf >> 14u) & 0x3u));
                sb_puts(&sb, " len=");
                sb_putu32(&sb, len - 5u);
                if (len >= 9u) {
                    sb_puts(&sb, " l2=");
                    sb_puthex(&sb, br_rd_le16(pkt + 5u), 4u);
                    sb_puts(&sb, " cid=0x");
                    sb_puthex(&sb, br_rd_le16(pkt + 7u), 4u);
                }
                if (len >= 10u) {
                    sb_puts(&sb, " b0=0x");
                    sb_puthex(&sb, pkt[9], 2u);
                }
                if (is_le && len >= 12u) {
                    sb_puts(&sb, " d=");
                    for (uint32_t j = 10u; j < len && j < 18u; ++j) {
                        sb_puthex(&sb, pkt[j], 2u);
                    }
                }
                br_emit_log(br, sb.buf);
            }
            /* Transparent SMP Legacy Just-Works c1/s1 bridge when 0x2043 used Public Own_Address_Type=0 */
            if (is_le && is_smp && (pb == 0u || pb == 2u) && len >= 10u) {
                Tb376fcBtSmpSlot *slot = smp_slot_find(br, hdl);
                if (slot && slot->own_bridged && slot->role == 0u) {
                    const uint16_t l2len = br_rd_le16(pkt + 5u);
                    const uint8_t code = pkt[9];
                    if (code == 0x01u && l2len == 7u && len >= 16u) {
                        /* Pairing Request: save preq_bt, clear SC(0x08)/CT2(0x20) & LinkKey(0x08) for Legacy */
                        br_copy(slot->preq_bt, pkt + 9u, 7u);
                        br_copy(slot->preq_air, pkt + 9u, 7u);
                        slot->preq_air[3] &= (uint8_t)(~0x28u);
                        slot->preq_air[5] &= (uint8_t)(~0x08u);
                        slot->preq_air[6] &= (uint8_t)(~0x08u);
                        slot->smp_non_jw = 0u;
                        slot->smp_state = 1u;
                        uint8_t txp[16];
                        br_copy(txp, pkt, 16u);
                        txp[2] = (uint8_t)((txp[2] & 0xCFu) | (uint8_t)(new_pb << 4u));
                        br_copy(txp + 9u, slot->preq_air, 7u);
                        if (rb_push_all(&br->uart_tx_q, txp, 16u) == 16u) {
                            br->uart_tx_pkts++;
                        }
                        if (br->diag_log_budget > 0u) {
                            br->diag_log_budget--;
                            BrStrBuf sb;
                            sb_init(&sb);
                            sb_puts(&sb, "[tb376fc-bt][smp-br] tx 0x01 hdl=0x");
                            sb_puthex(&sb, hdl, 4u);
                            sb_puts(&sb, " auth=0x");
                            sb_puthex(&sb, slot->preq_bt[3], 2u);
                            sb_puts(&sb, "->0x");
                            sb_puthex(&sb, slot->preq_air[3], 2u);
                            br_emit_log(br, sb.buf);
                        }
                        return 0u;
                    } else if (code == 0x03u && l2len == 17u && len >= 26u && slot->smp_state == 2u) {
                        /* Central Confirm: generate Mrand_air & compute Mconfirm_air with iat=0 Public BD_ADDR */
                        static const uint8_t kZero16[16] = {0};
                        uint8_t mconfirm_air[16];
                        smp_aes128_e_msb(kZero16, pkt + 10u, slot->mrand_air);
                        tb376fc_bt_smp_c1(kZero16, slot->mrand_air, slot->preq_air, slot->pres_air,
                                          0u, br->local_bd_addr, slot->peer_addr_type, slot->peer_addr,
                                          mconfirm_air);
                        slot->smp_state = 3u;
                        (void)smp_push_uart_acl_cid6(br, hdl, 0x03u, mconfirm_air);
                        if (br->diag_log_budget > 0u) {
                            br->diag_log_budget--;
                            BrStrBuf sb;
                            sb_init(&sb);
                            sb_puts(&sb, "[tb376fc-bt][smp-br] tx 0x03 Mconfirm bridged (iat=0) hdl=0x");
                            sb_puthex(&sb, hdl, 4u);
                            br_emit_log(br, sb.buf);
                        }
                        return 0u;
                    } else if (code == 0x04u && l2len == 17u && len >= 26u && slot->smp_state == 5u) {
                        /* Central Random: Mrand_air already sent to air; synth NOCP(1) + deliver held Srand to host */
                        slot->smp_state = 6u;
                        uint32_t pushed = smp_push_host_nocp(br, hdl, 1u);
                        pushed += smp_push_host_acl_cid6(br, hdl, 0x04u, slot->srand_air);
                        if (br->diag_log_budget > 0u) {
                            br->diag_log_budget--;
                            BrStrBuf sb;
                            sb_init(&sb);
                            sb_puts(&sb, "[tb376fc-bt][smp-br] tx 0x04 captured -> delivered Srand hdl=0x");
                            sb_puthex(&sb, hdl, 4u);
                            br_emit_log(br, sb.buf);
                        }
                        return pushed;
                    } else if (code == 0x05u) {
                        if (len >= 11u) {
                            smp_note_pairing_failed(br, slot, pkt[10], 0);
                        }
                        slot->smp_state = 0u;
                        slot->smp_non_jw = 0u;
                    }
                }
            }
            if (new_pb != pb) {
                if (br->uart_tx_q.count <= br->uart_tx_q.cap &&
                    (br->uart_tx_q.cap - br->uart_tx_q.count) >= len) {
                    uint8_t hdr[5];
                    hdr[0] = pkt[0];
                    hdr[1] = pkt[1];
                    hdr[2] = (uint8_t)((pkt[2] & 0xCFu) | (uint8_t)(new_pb << 4u));
                    hdr[3] = pkt[3];
                    hdr[4] = pkt[4];
                    if (rb_push_all(&br->uart_tx_q, hdr, 5u) == 5u &&
                        (len == 5u || rb_push_all(&br->uart_tx_q, pkt + 5u, len - 5u) == (len - 5u))) {
                        br->uart_tx_pkts++;
                    }
                } else {
                    br->uart_tx_q.drops++;
                }
                return 0u;
            }
        }
        if (pkt[0] == TB376FC_BT_BRIDGE_H4_SCO) {
            /* Forward H4 0x03 SCO packets strictly when SCO-over-HCI is enabled
             * and the handle was confirmed active by Evt 0x2C (status=0x00).
             * For Apple 24A446 WBS (vs=0x0063), bluetoothd/BTAudioHALPlugin sends 16 kHz 16-bit LE
             * Linear PCM (32000 B/s = 240 B/7.5 ms in 192/144/240 B chunks); our pure-integer C11
             * mSBC encoder compresses each 240 B PCM frame into an exact 60 B H2+mSBC air frame. */
            if (br->sco_hci_enabled && !br->sco_cts_tripped && len >= 4u) {
                const uint16_t shdl = br_rd_le16(pkt + 1u) & 0x0FFFu;
                const int sidx = sco_hdl_find(br, shdl);
                if (sidx >= 0) {
                    const uint8_t plen = pkt[3];
                    const uint16_t air_len = br->sco_tx_air_len[sidx];
                    const uint8_t use_sw_msbc = br->sco_sw_msbc[sidx];
                    const uint8_t use_cvsd_pcm = br->sco_cvsd_pcm[sidx];
                    br->sco_tx_pkts++;
                    br->sco_tx_bytes += (uint64_t)len;
                    sco_note_healthy_pkt(br);
                    if (br->sco_fc_enabled && br->sco_host_in_flight < 0xFFFFu) {
                        br->sco_host_in_flight++;
                    }
                    const int log_tx = (br->sco_tx_pkts <= 4u || br->sco_tx_pkts == 50u) &&
                                       (br->diag_log_budget > 0u);
                    if (use_sw_msbc && len == 4u + (uint32_t)plen) {
                        uint8_t first_h2[6] = { 0u, 0u, 0u, 0u, 0u, 0u };
                        int emitted_any = 0;
                        if (br->sco_fc_enabled) {
                            br->sco_last_host_plen = plen;
                            sco_host_plen_push(br, plen);
                        }
                        uint32_t off = 0u;
                        while (off < (uint32_t)plen) {
                            const uint32_t space = TB376FC_BT_MSBC_PCM_BYTES - (uint32_t)br->sco_msbc.tx_pcm_len;
                            const uint32_t rem_in = (uint32_t)plen - off;
                            const uint32_t take = (rem_in < space) ? rem_in : space;
                            br_copy(br->sco_msbc.tx_pcm_buf + br->sco_msbc.tx_pcm_len, pkt + 4u + off, take);
                            br->sco_msbc.tx_pcm_len = (uint16_t)(br->sco_msbc.tx_pcm_len + take);
                            off += take;
                            if (br->sco_msbc.tx_pcm_len == TB376FC_BT_MSBC_PCM_BYTES) {
                                if ((tb376fc_bt_diag_flags & 0x2000u) != 0u) {
                                    sco_bswap16_inplace(br->sco_msbc.tx_pcm_buf, TB376FC_BT_MSBC_PCM_BYTES);
                                }
                                uint8_t h2_pkt[TB376FC_BT_MSBC_H2_PKT_BYTES];
                                tb376fc_bt_msbc_encode_h2(&br->sco_msbc, br->sco_msbc.tx_pcm_buf, h2_pkt);
                                br->sco_msbc.tx_pcm_len = 0u;
                                if (!emitted_any) {
                                    br_copy(first_h2, h2_pkt, 6u);
                                    emitted_any = 1;
                                }
                                if (air_len > 0u && air_len < TB376FC_BT_MSBC_H2_PKT_BYTES &&
                                    air_len <= sizeof(br->sco_reseg_buf)) {
                                    /* BT-HFP-01: EV3 (<60 B, e.g. 30 B or 24 B) air segmentation without runt packets */
                                    if (br->sco_reseg_hdl != shdl || br->sco_reseg_len >= air_len) {
                                        br->sco_reseg_hdl = shdl;
                                        br->sco_reseg_len = 0u;
                                    }
                                    uint32_t hoff = 0u;
                                    while (hoff < TB376FC_BT_MSBC_H2_PKT_BYTES) {
                                        if (br->sco_reseg_len >= air_len) {
                                            br->sco_reseg_len = 0u;
                                        }
                                        const uint32_t rspace = (uint32_t)air_len - (uint32_t)br->sco_reseg_len;
                                        const uint32_t hrem = TB376FC_BT_MSBC_H2_PKT_BYTES - hoff;
                                        const uint32_t htake = (hrem < rspace) ? hrem : rspace;
                                        br_copy(br->sco_reseg_buf + br->sco_reseg_len, h2_pkt + hoff, htake);
                                        br->sco_reseg_len = (uint16_t)(br->sco_reseg_len + htake);
                                        hoff += htake;
                                        if (br->sco_reseg_len == air_len) {
                                            uint8_t frame[4u + TB376FC_BT_MSBC_H2_PKT_BYTES];
                                            frame[0] = TB376FC_BT_BRIDGE_H4_SCO;
                                            frame[1] = (uint8_t)(shdl & 0xFFu);
                                            frame[2] = (uint8_t)((shdl >> 8u) & 0x0Fu);
                                            frame[3] = (uint8_t)air_len;
                                            br_copy(frame + 4u, br->sco_reseg_buf, air_len);
                                            br->sco_reseg_len = 0u;
                                            sco_emit_air_frame(br, frame, 4u + (uint32_t)air_len);
                                        }
                                    }
                                } else {
                                    /* 2-EV3 (60 B) single-packet fast path (100% preserved) */
                                    uint8_t frame[4u + TB376FC_BT_MSBC_H2_PKT_BYTES];
                                    frame[0] = TB376FC_BT_BRIDGE_H4_SCO;
                                    frame[1] = (uint8_t)(shdl & 0xFFu);
                                    frame[2] = (uint8_t)((shdl >> 8u) & 0x0Fu);
                                    frame[3] = (uint8_t)TB376FC_BT_MSBC_H2_PKT_BYTES;
                                    br_copy(frame + 4u, h2_pkt, TB376FC_BT_MSBC_H2_PKT_BYTES);
                                    sco_emit_air_frame(br, frame, sizeof(frame));
                                }
                            }
                        }
                        if (log_tx) {
                            br->sco_tx_diag_cnt++;
                            br->diag_log_budget--;
                            BrStrBuf sb;
                            sb_init(&sb);
                            sb_puts(&sb, "[tb376fc-bt] sco-tx #");
                            sb_putu32(&sb, (uint32_t)br->sco_tx_pkts);
                            sb_puts(&sb, " hdl=0x");
                            sb_puthex(&sb, shdl, 4u);
                            sb_puts(&sb, " len=");
                            sb_putu32(&sb, plen);
                            sb_puts(&sb, " msbc=1 pcm=");
                            for (uint32_t j = 0u; j < 4u && (4u + j) < len; ++j) {
                                sb_puthex(&sb, pkt[4u + j], 2u);
                            }
                            if (emitted_any) {
                                sb_puts(&sb, " h2=");
                                for (uint32_t j = 0u; j < 6u; ++j) sb_puthex(&sb, first_h2[j], 2u);
                            }
                            br_emit_log(br, sb.buf);
                        }
                    } else if (use_cvsd_pcm && len == 4u + (uint32_t)plen) {
                        /* Narrowband CVSD (vs=0x0060, Air=0x02 CVSD, Host=0x04 16-bit 8 kHz Linear PCM):
                         * Pace/re-segment arbitrary Apple HF SendThread bursts (e.g. 96/96/96/72, 192/168,
                         * 240, 48 B) into exact per-slot PCM frames (120 B for 2-EV3 60 B air; 60 B for
                         * EV3/HV3 30 B air) with zero sample splitting and fast-path 1:1 emit when aligned. */
                        const uint16_t frame_len = (br->sco_tx_host_len[sidx] >= 2u && br->sco_tx_host_len[sidx] <= 240u)
                                                   ? br->sco_tx_host_len[sidx]
                                                   : 120u;
                        if (log_tx) {
                            br->sco_tx_diag_cnt++;
                            br->diag_log_budget--;
                            BrStrBuf sb;
                            sb_init(&sb);
                            sb_puts(&sb, "[tb376fc-bt] sco-tx #");
                            sb_putu32(&sb, (uint32_t)br->sco_tx_pkts);
                            sb_puts(&sb, " hdl=0x");
                            sb_puthex(&sb, shdl, 4u);
                            sb_puts(&sb, " len=");
                            sb_putu32(&sb, plen);
                            sb_puts(&sb, " cvsd=1 fl=");
                            sb_putu32(&sb, frame_len);
                            sb_puts(&sb, " pcm=");
                            for (uint32_t j = 0u; j < 6u && (4u + j) < len; ++j) {
                                sb_puthex(&sb, pkt[4u + j], 2u);
                            }
                            br_emit_log(br, sb.buf);
                        }
                        if ((uint16_t)plen == frame_len && br->sco_reseg_len == 0u) {
                            /* Track host packet length in FIFO whenever SCO flow control is enabled
                             * so pipelined aligned -> unaligned bursts never leak NOCP credits. */
                            if (br->sco_fc_enabled) {
                                br->sco_last_host_plen = plen;
                                sco_host_plen_push(br, plen);
                            } else {
                                br->sco_last_host_plen = 0u;
                            }
                            if ((tb376fc_bt_diag_flags & 0x2000u) != 0u && len > 4u && len <= 244u) {
                                uint8_t swp[244];
                                br_copy(swp, pkt, len);
                                sco_bswap16_inplace(swp + 4u, len - 4u);
                                sco_emit_air_frame(br, swp, len);
                            } else {
                                sco_emit_air_frame(br, pkt, len);
                            }
                        } else {
                            if (br->sco_fc_enabled) {
                                br->sco_last_host_plen = plen;
                                sco_host_plen_push(br, plen);
                            }
                            if (br->sco_reseg_hdl != shdl || br->sco_reseg_len >= frame_len ||
                                frame_len > sizeof(br->sco_reseg_buf)) {
                                br->sco_reseg_hdl = shdl;
                                br->sco_reseg_len = 0u;
                            }
                            const uint16_t safe_fl = (frame_len <= sizeof(br->sco_reseg_buf))
                                                     ? frame_len
                                                     : (uint16_t)sizeof(br->sco_reseg_buf);
                            uint32_t off = 0u;
                            while (off < (uint32_t)plen && safe_fl > 0u) {
                                if (br->sco_reseg_len >= safe_fl) {
                                    br->sco_reseg_len = 0u;
                                }
                                const uint32_t space = (uint32_t)safe_fl - (uint32_t)br->sco_reseg_len;
                                const uint32_t rem_in = (uint32_t)plen - off;
                                const uint32_t take = (rem_in < space) ? rem_in : space;
                                br_copy(br->sco_reseg_buf + br->sco_reseg_len, pkt + 4u + off, take);
                                br->sco_reseg_len = (uint16_t)(br->sco_reseg_len + take);
                                off += take;
                                if (br->sco_reseg_len == safe_fl) {
                                    uint8_t frame[4u + 240u];
                                    frame[0] = TB376FC_BT_BRIDGE_H4_SCO;
                                    frame[1] = (uint8_t)(shdl & 0xFFu);
                                    frame[2] = (uint8_t)((shdl >> 8u) & 0x0Fu);
                                    frame[3] = (uint8_t)safe_fl;
                                    br_copy(frame + 4u, br->sco_reseg_buf, safe_fl);
                                    br->sco_reseg_len = 0u;
                                    if ((tb376fc_bt_diag_flags & 0x2000u) != 0u) {
                                        sco_bswap16_inplace(frame + 4u, safe_fl);
                                    }
                                    sco_emit_air_frame(br, frame, 4u + (uint32_t)safe_fl);
                                }
                            }
                        }
                    } else {
                        if (log_tx) {
                            br->sco_tx_diag_cnt++;
                            br->diag_log_budget--;
                            BrStrBuf sb;
                            sb_init(&sb);
                            sb_puts(&sb, "[tb376fc-bt] sco-tx #");
                            sb_putu32(&sb, (uint32_t)br->sco_tx_pkts);
                            sb_puts(&sb, " hdl=0x");
                            sb_puthex(&sb, shdl, 4u);
                            sb_puts(&sb, " len=");
                            sb_putu32(&sb, plen);
                            sb_puts(&sb, " air=");
                            sb_putu32(&sb, air_len);
                            sb_puts(&sb, " msbc=0 d=");
                            for (uint32_t j = 0u; j < 6u && (4u + j) < len; ++j) {
                                sb_puthex(&sb, pkt[4u + j], 2u);
                            }
                            br_emit_log(br, sb.buf);
                        }
                        if ((tb376fc_bt_diag_flags & 0x1000u) != 0u &&
                            plen > air_len && air_len > 0u && air_len <= 240u &&
                            air_len <= sizeof(br->sco_reseg_buf) && len == 4u + (uint32_t)plen) {
                            if (br->sco_fc_enabled) {
                                br->sco_last_host_plen = plen;
                                sco_host_plen_push(br, plen);
                            }
                            if (br->sco_reseg_hdl != shdl || br->sco_reseg_len >= air_len) {
                                br->sco_reseg_hdl = shdl;
                                br->sco_reseg_len = 0u;
                            }
                            uint32_t off = 0u;
                            while (off < (uint32_t)plen) {
                                if (br->sco_reseg_len >= air_len) {
                                    br->sco_reseg_len = 0u;
                                }
                                const uint32_t space = (uint32_t)air_len - (uint32_t)br->sco_reseg_len;
                                const uint32_t rem_in = (uint32_t)plen - off;
                                const uint32_t take = (rem_in < space) ? rem_in : space;
                                br_copy(br->sco_reseg_buf + br->sco_reseg_len, pkt + 4u + off, take);
                                br->sco_reseg_len = (uint16_t)(br->sco_reseg_len + take);
                                off += take;
                                if (br->sco_reseg_len == air_len) {
                                    uint8_t frame[4u + 240u];
                                    frame[0] = TB376FC_BT_BRIDGE_H4_SCO;
                                    frame[1] = pkt[1];
                                    frame[2] = pkt[2];
                                    frame[3] = (uint8_t)air_len;
                                    br_copy(frame + 4u, br->sco_reseg_buf, air_len);
                                    br->sco_reseg_len = 0u;
                                    sco_emit_air_frame(br, frame, 4u + (uint32_t)air_len);
                                }
                            }
                        } else {
                            if (br->sco_fc_enabled &&
                                (br->sco_host_plen_count > 0u || br->sco_last_host_plen > 0u)) {
                                br->sco_last_host_plen = plen;
                                sco_host_plen_push(br, plen);
                            } else {
                                br->sco_last_host_plen = 0u;
                            }
                            if ((tb376fc_bt_diag_flags & 0x2000u) != 0u && len > 4u && len <= 244u) {
                                uint8_t swp[244];
                                br_copy(swp, pkt, len);
                                sco_bswap16_inplace(swp + 4u, len - 4u);
                                sco_emit_air_frame(br, swp, len);
                            } else {
                                sco_emit_air_frame(br, pkt, len);
                            }
                        }
                    }
                    return 0u;
                }
            }
            return 0u;
        }
        if (rb_push_all(&br->uart_tx_q, pkt, len) == len) {
            br->uart_tx_pkts++;
        }
        return 0u;
    }

    const uint16_t op = br_rd_le16(pkt + 1u);
    const uint8_t plen = pkt[3];
    const uint8_t *p = (len > 4u) ? (pkt + 4u) : NULL;
    const uint8_t ogf = (uint8_t)(op >> 10u);
    const uint8_t subop = (p && plen >= 1u) ? p[0] : 0u;

    if (ogf != 0x3Fu && br->cmd_log_budget > 0u) {
        br->cmd_log_budget--;
        BrStrBuf sb;
        sb_init(&sb);
        sb_puts(&sb, "[tb376fc-bt][hci-tx] op=0x");
        sb_puthex(&sb, op, 4u);
        sb_puts(&sb, " plen=");
        sb_putu32(&sb, plen);
        sb_puts(&sb, " (live->Orne)");
        br_emit_log(br, sb.buf);
    }
    if (is_pairing_or_conn_cmd(op) || op == BCM_OP_HRB_CREATE_CONNECTION ||
        (br->le_conn_count > 0u && ogf != 0x3Fu && op != HCI_OP_HOST_NUM_COMP_PKTS)) {
        log_diag_tx_cmd(br, op, p, plen);
    }

    /* 1. Intercept ALL Vendor-Specific Commands (OGF=0x3F: 0xFC00..0xFFFF) so Broadcom/Apple
     *    opcodes never confuse Qualcomm WCN7750 firmware. */
    if (ogf == 0x3Fu) {
        uint8_t st = 0x01u; /* Default fail-safe: Unknown HCI Command (prevents ByteStream SIGABRT!) */
        uint8_t extra[48];
        uint8_t extra_len = 0u;
        br_zero(extra, sizeof(extra));

        if (br->vsc_mode == TB376FC_BT_VSC_MODE_ALWAYS_OK) {
            st = 0x00u;
        } else if (br->vsc_mode == TB376FC_BT_VSC_MODE_UNKNOWN_CMD) {
            st = 0x01u;
            /* Always echo subopcode + 3 zero bytes (4 B) on st=0x01 so _BCM_SubOpcodeChecker (0x60958),
             * _BCM_ByteStreamEventParser (0xe757c: avail > 1), and 0x2a51d4 (avail >= 1) ALL invoke hlCb()
             * instead of returning early and deadlocking SyncWait_timeout_0x6b034 for 15,000 ms! */
            extra[0] = subop;
            extra_len = 4u;
        } else {
            /* SMART mode: translate verified Apple/Broadcom Olympic LE scan VSCs, Filter Accept List
             * VSCs (0xFCE9), and HRB Create Connection (0xFE56) to real standard HCI commands on
             * physical QCA Orne silicon, and only return status=0x00 for verified parsers! */
            if (op == BCM_OP_LE_META_VSC && p && plen >= 8u &&
                (subop == 0x34u || subop == 0x4Au || subop == 0x5Cu || subop == 0x62u)) {
                /* 0xFCE9 (_BCM_LEMetaAddToFilterAcceptListWithInterval/Options, parser 0x6e1e0):
                 * p[0]=subop, p[1]=addr_type, p[2..7]=bd_addr[6].
                 * Translate live to standard 0x2011 (HCI_LE_Add_Device_To_Filter_Accept_List) on Orne! */
                const uint8_t raw_atype = p[1];
                const uint8_t fal_atype = (raw_atype == 0xFFu) ? 0xFFu : (uint8_t)(raw_atype & 0x01u);
                uint8_t fcmd[11];
                fcmd[0] = TB376FC_BT_BRIDGE_H4_CMD;
                br_wr_le16(fcmd + 1u, HCI_OP_LE_ADD_DEV_TO_FAL);
                fcmd[3] = 7u;
                fcmd[4] = fal_atype;
                br_copy(fcmd + 5u, p + 2u, 6u);
                fal_note_add(br, fal_atype, p + 2u);
                record_vsc(br, op, plen, subop, 0x00u, 0);
                if (br->diag_log_budget > 0u) {
                    br->diag_log_budget--;
                    BrStrBuf sb;
                    sb_init(&sb);
                    sb_puts(&sb, "[tb376fc-bt][diag] fal 0xfce9 sub=0x");
                    sb_puthex(&sb, subop, 2u);
                    sb_puts(&sb, " at=");
                    sb_putu32(&sb, fal_atype);
                    sb_puts(&sb, " ->0x2011");
                    br_emit_log(br, sb.buf);
                }
                if (rb_push_all(&br->uart_tx_q, fcmd, sizeof(fcmd)) == sizeof(fcmd)) {
                    br->uart_tx_pkts++;
                    br->fal_translated++;
                    fal_map_push(br, op, subop);
                    return 0u;
                }
                extra[0] = subop;
                return push_cmd_complete(br, op, 0x00u, extra, 1u);
            } else if (op == BCM_OP_HRB_CREATE_CONNECTION && p && plen >= 13u) {
                /* 0xFE56 (_BCM_HRBCreateConnection): translate live to standard Classic 0x0405. */
                uint8_t ccmd[17];
                ccmd[0] = TB376FC_BT_BRIDGE_H4_CMD;
                br_wr_le16(ccmd + 1u, HCI_OP_CREATE_CONNECTION);
                ccmd[3] = 13u;
                br_copy(ccmd + 4u, p, 13u);
                record_vsc(br, op, plen, subop, 0x00u, 0);
                if (rb_push_all(&br->uart_tx_q, ccmd, sizeof(ccmd)) == sizeof(ccmd)) {
                    br->uart_tx_pkts++;
                    br->classic_conn_translated++;
                    cc_map_push(br->map_classic_create_conn_q,
                                &br->map_classic_create_conn_head,
                                &br->map_classic_create_conn_count,
                                op);
                    return 0u;
                }
                return push_cmd_complete(br, op, 0x00u, NULL, 0u);
            } else if (op == BCM_OP_OLYMPIC_LE_SET_SCAN_PARAMS) {
                /* 0xFE37 (_BCM_OlympicLESetScanParametersMultiCore @ 0xe9698, parser 0x6e1e0):
                 * p[0]=own_addr_type, p[1]=filter_policy, p[2]=scanning_phys,
                 * p[3]=core_flags, p[4]=core_mask (1=Main, 2=LP, 4=ScanCore, 8=ScanCoreELNA),
                 * p[5]=scan_type[0], p[6..7]=interval[0], p[8..9]=window[0], p[10..11]=extra[0]. */
                br->fe37_rx_count++;
                const uint8_t core_mask = (p && plen >= 5u) ? p[4] : 0u;
                const int core_ok = (p && plen >= 12u &&
                                     (br->le_scan_params_set == 0u || core_mask == 0x01u));
                uint8_t s_own = 1u, s_fp = 0u, s_tp = 0u;
                uint16_t s_iv = 0x0140u, s_win = 0x0010u;
                const uint8_t yield_wifi =
                    (br->le_scan_active != 0u && (br->le_scan_last_raw_en & 0x40u) != 0u) ? 1u : 0u;
                if (core_ok) {
                    br->le_scan_host_valid = 1u;
                    br->le_scan_host_type = (p[5] > 1u) ? 1u : p[5];
                    br->le_scan_host_iv = br_rd_le16(p + 6u);
                    br->le_scan_host_win = br_rd_le16(p + 8u);
                    sanitize_ext_scan_params(br, p[0], p[1], p[5],
                                             br_rd_le16(p + 6u), br_rd_le16(p + 8u),
                                             yield_wifi,
                                             &s_own, &s_fp, &s_tp, &s_iv, &s_win);
                }
                const int params_changed =
                    (br->le_scan_last_valid == 0u ||
                     br->le_scan_last_own != s_own ||
                     br->le_scan_last_fp != s_fp ||
                     br->le_scan_last_type != s_tp ||
                     br->le_scan_last_iv != s_iv ||
                     br->le_scan_last_win != s_win);
                const int active_live = (br->le_scan_active != 0u && br->le_scan_paused_for_est == 0u);
                const int do_direct = (core_ok && !active_live);
                const int do_reconf = (core_ok && active_live && params_changed &&
                                       (br->uart_tx_q.cap - br->uart_tx_q.count) >= 44u &&
                                       (uint32_t)br->map_ext_scan_enable_count + 2u <= TB376FC_BT_BRIDGE_CC_MAP_CAP &&
                                       (uint32_t)br->map_ext_scan_params_count + 1u <= TB376FC_BT_BRIDGE_CC_MAP_CAP);
                if (br->olympic_scan_log_budget > 0u && p && plen >= 12u) {
                    br->olympic_scan_log_budget--;
                    BrStrBuf sb;
                    sb_init(&sb);
                    sb_puts(&sb, "[tb376fc-bt][scan] 0xfe37 core=0x");
                    sb_puthex(&sb, core_mask, 2u);
                    sb_puts(&sb, " tp=");
                    sb_putu32(&sb, p[5]);
                    sb_puts(&sb, " iv=0x");
                    sb_puthex(&sb, br_rd_le16(p + 6u), 4u);
                    sb_puts(&sb, " win=0x");
                    sb_puthex(&sb, br_rd_le16(p + 8u), 4u);
                    if (do_direct || do_reconf) {
                        sb_puts(&sb, do_reconf ? " -> reconf(" : " -> 0x2041(");
                        sb_putu32(&sb, s_tp);
                        sb_puts(&sb, "/0x");
                        sb_puthex(&sb, s_iv, 4u);
                        sb_puts(&sb, "/0x");
                        sb_puthex(&sb, s_win, 4u);
                        sb_puts(&sb, ")");
                    } else {
                        sb_puts(&sb, " -> synth-ok");
                    }
                    br_emit_log(br, sb.buf);
                }
                record_vsc(br, op, plen, subop, 0x00u, 0);
                if (do_direct) {
                    if (send_ext_scan_params_to_orne_ex(br, op, s_own, s_fp, s_tp, s_iv, s_win, yield_wifi, 0)) {
                        return 0u;
                    }
                } else if (do_reconf) {
                    /* Bluetooth Core Spec 7.8.64: 0x2041 returns 0x0C while scanning is active,
                     * so atomically pause(0x2042=0,swallow) -> update(0x2041->0xFE37) -> resume(0x2042=1,swallow). */
                    if (push_ext_scan_enable_to_orne(br, 0u, 0u, 0u, 0u, TB376FC_BT_MAP_SWALLOW) &&
                        send_ext_scan_params_to_orne_ex(br, op, s_own, s_fp, s_tp, s_iv, s_win, yield_wifi, 0) &&
                        push_ext_scan_enable_to_orne(br, 1u, br->le_scan_saved_fdup,
                                                     br->le_scan_saved_dur, br->le_scan_saved_per,
                                                     TB376FC_BT_MAP_SWALLOW)) {
                        return 0u;
                    }
                }
                return push_cmd_complete(br, op, 0x00u, NULL, 0u);
            } else if (op == BCM_OP_OLYMPIC_LE_SET_SCAN_ENABLE) {
                /* 0xFE29 (_BCM_OlympicLESetScanEnable @ 0xea3ec, parser 0x6e1e0):
                 * p[0]=enable_flags (0=stop, bit0=enable, bit6=0x40 priorityConfig/yield-to-WiFi),
                 * p[1]=mode, p[2]=filter_duplicates, p[3]=extra, p[4]=core_mask, p[5..6]=duration, p[7..8]=period. */
                br->fe29_rx_count++;
                const uint8_t raw_en = (p && plen >= 1u) ? p[0] : 0u;
                const uint8_t en = (raw_en != 0u) ? 1u : 0u;
                const uint8_t yield_wifi = ((raw_en & 0x40u) != 0u) ? 1u : 0u;
                const uint8_t fdup = (p && plen >= 3u && p[2] <= 2u) ? p[2] : 0u;
                const uint8_t core_mask = (p && plen >= 5u) ? p[4] : 0u;
                const uint16_t dur = (p && plen >= 7u) ? br_rd_le16(p + 5u) : 0u;
                const uint16_t per = (p && plen >= 9u) ? br_rd_le16(p + 7u) : 0u;
                br->le_scan_last_raw_en = raw_en;

                /* Compute desired sanitized params for en==1 from the host's requested scan intent
                 * (le_scan_host_*) so 0xFE29 toggling bit6 (0x41 background <-> 0x01 Settings foreground)
                 * cleanly transitions passive 3.3% (0/0x01E0/0x0010) <-> foreground active <=5% (1/0x0140/0x0010)
                 * without waiting for a new 0xFE37, while cold-start without prior 0xFE37 stays passive 3.3%. */
                uint8_t s_own = br->le_scan_last_valid ? br->le_scan_last_own : 1u;
                uint8_t s_fp  = br->le_scan_last_valid ? br->le_scan_last_fp  : 0u;
                uint8_t s_tp  = br->le_scan_host_valid
                                    ? br->le_scan_host_type
                                    : (br->le_scan_last_valid ? br->le_scan_last_type : 0u);
                uint16_t s_iv = br->le_scan_host_valid
                                    ? br->le_scan_host_iv
                                    : (br->le_scan_last_valid ? br->le_scan_last_iv : 0x01E0u);
                uint16_t s_win = br->le_scan_host_valid
                                    ? br->le_scan_host_win
                                    : (br->le_scan_last_valid ? br->le_scan_last_win : 0x0010u);
                if (en != 0u) {
                    sanitize_ext_scan_params(br, s_own, s_fp, s_tp, s_iv, s_win,
                                             yield_wifi,
                                             &s_own, &s_fp, &s_tp, &s_iv, &s_win);
                }
                const int need_param_update =
                    (en != 0u &&
                     (br->le_scan_last_valid == 0u ||
                      br->le_scan_last_own != s_own ||
                      br->le_scan_last_fp != s_fp ||
                      br->le_scan_last_type != s_tp ||
                      br->le_scan_last_iv != s_iv ||
                      br->le_scan_last_win != s_win));
                const int skip_redundant_stop = (en == 0u && br->le_scan_active == 0u);
                const int skip_redundant_start =
                    (en == 1u && br->le_scan_active != 0u && br->le_scan_paused_for_est == 0u &&
                     !need_param_update &&
                     fdup == br->le_scan_saved_fdup &&
                     dur == br->le_scan_saved_dur &&
                     per == br->le_scan_saved_per);

                if (br->olympic_scan_log_budget > 0u) {
                    br->olympic_scan_log_budget--;
                    BrStrBuf sb;
                    sb_init(&sb);
                    sb_puts(&sb, "[tb376fc-bt][scan] 0xfe29 en=");
                    sb_putu32(&sb, en);
                    sb_puts(&sb, "(raw=0x");
                    sb_puthex(&sb, raw_en, 2u);
                    sb_puts(&sb, ") fdup=");
                    sb_putu32(&sb, fdup);
                    sb_puts(&sb, " core=0x");
                    sb_puthex(&sb, core_mask, 2u);
                    sb_puts(&sb, " dur=0x");
                    sb_puthex(&sb, dur, 4u);
                    if (skip_redundant_stop || skip_redundant_start) {
                        sb_puts(&sb, " -> synth-ok");
                    } else if (en == 1u && br->le_scan_active != 0u &&
                               br->le_scan_paused_for_est == 0u && need_param_update) {
                        sb_puts(&sb, " -> reconf(");
                        sb_putu32(&sb, s_tp);
                        sb_puts(&sb, "/0x");
                        sb_puthex(&sb, s_iv, 4u);
                        sb_puts(&sb, "/0x");
                        sb_puthex(&sb, s_win, 4u);
                        sb_puts(&sb, ")");
                    } else {
                        sb_puts(&sb, " -> 0x2042");
                    }
                    br_emit_log(br, sb.buf);
                }
                record_vsc(br, op, plen, subop, 0x00u, 0);
                if (br->le_scan_paused_for_est != 0u) {
                    br->le_scan_active = en;
                    if (en == 0u) {
                        br->le_scan_paused_for_est = 0u;
                        br->le_scan_params_set = 0u;
                    } else {
                        br->le_scan_saved_fdup = fdup;
                        br->le_scan_saved_dur = dur;
                        br->le_scan_saved_per = per;
                    }
                    return push_cmd_complete(br, op, 0x00u, NULL, 0u);
                }
                if (skip_redundant_stop) {
                    br->le_scan_params_set = 0u;
                    return push_cmd_complete(br, op, 0x00u, NULL, 0u);
                }
                if (skip_redundant_start) {
                    return push_cmd_complete(br, op, 0x00u, NULL, 0u);
                }
                if (en == 1u && br->le_scan_active != 0u && need_param_update) {
                    /* Active scan running while bit6 (0x40) tightens duty cycle: stop->reparam->restart */
                    if ((br->uart_tx_q.cap - br->uart_tx_q.count) >= 44u &&
                        (uint32_t)br->map_ext_scan_enable_count + 2u <= TB376FC_BT_BRIDGE_CC_MAP_CAP &&
                        (uint32_t)br->map_ext_scan_params_count + 1u <= TB376FC_BT_BRIDGE_CC_MAP_CAP &&
                        push_ext_scan_enable_to_orne(br, 0u, 0u, 0u, 0u, TB376FC_BT_MAP_SWALLOW) &&
                        send_ext_scan_params_to_orne_ex(br, 0u, s_own, s_fp, s_tp, s_iv, s_win, yield_wifi, 1) &&
                        push_ext_scan_enable_to_orne(br, 1u, fdup, dur, per, op)) {
                        br->le_scan_saved_fdup = fdup;
                        br->le_scan_saved_dur = dur;
                        br->le_scan_saved_per = per;
                        br->ext_scan_translated++;
                        return 0u;
                    }
                    return push_cmd_complete(br, op, 0x00u, NULL, 0u);
                }
                if (en == 1u && br->le_scan_active == 0u) {
                    if (need_param_update) {
                        /* Only push 0x2041 when never configured or bit6 tightened params;
                         * NEVER inject legacy 50% active 0x0060/0x0030 fallback! */
                        (void)send_ext_scan_params_to_orne_ex(br, 0u, s_own, s_fp, s_tp, s_iv, s_win, yield_wifi, 1);
                    } else if (br->le_scan_last_valid != 0u) {
                        br->le_scan_params_set = 1u;
                    }
                }
                if (push_ext_scan_enable_to_orne(br, en, fdup, dur, per, op)) {
                    br->le_scan_active = en;
                    if (en != 0u) {
                        br->le_scan_saved_fdup = fdup;
                        br->le_scan_saved_dur = dur;
                        br->le_scan_saved_per = per;
                    } else {
                        br->le_scan_params_set = 0u;
                    }
                    br->ext_scan_translated++;
                    return 0u;
                }
                return push_cmd_complete(br, op, 0x00u, NULL, 0u);
            } else if (op == BCM_OP_WRITE_BD_ADDR && p && plen >= 6u) {
                br_copy(br->local_bd_addr, p, 6u);
                st = 0x00u;
            } else if (op == BCM_OP_READ_PROP_LOCAL_FEATURES) {
                /* 0xFDDA (_BCM_ReadProprietaryLocalFeatures): 4 zero bytes = standard HCI only */
                st = 0x00u;
                extra_len = 4u;
            } else if (op == BCM_OP_READ_PROP_REMOTE_FEATURES) {
                /* 0xFE0A (_BCM_ReadProprietaryRemoteFeatures, parser 0x338188):
                 * Reads uint16 handle + uint32 proprietary_features (6 B after status). */
                st = 0x00u;
                if (p && plen >= 2u) {
                    extra[0] = p[0];
                    extra[1] = p[1];
                }
                extra_len = 6u;
            } else if (op == BCM_OP_OLYMPIC_READ_SCAN_STATS) {
                /* 0xFE3B (single call site @ 0x351c98, parser 0x339b34):
                 * Reads 10x uint32 (0x28 = 40 B), checks (avail - 40) < 2 -> b.eq 0x33a474 ->
                 * zeroes extended stats & invokes leScanStartedCb callback 0x3af510(OI_OK)! */
                st = 0x00u;
                extra_len = 40u;
            } else if (op == APPLE_OP_VSC_FFF2) {
                /* 0xFFF2: 5 callers use 0x6e1e0 (ignores trailing), 1 caller (0x3602d8) uses 0x338c5c
                 * which reads 2-byte uint16 on st=0x00. Return 2 zero bytes so both parsers succeed. */
                st = 0x00u;
                extra_len = 2u;
            } else if (op == BCM_OP_OLYMPIC_COMMON_VSC && p && plen >= 1u) {
                /* Binary-verified 24A446 bluetoothd 0xFCE2 sub-opcodes:
                 *  - Safe benign telemetry/stats/config hints -> st=0x00 with exact parser payload.
                 *  - Broadcom RF/antenna/SAR HW tables (0x13/0x15/0x26) & unknown -> st=0x01 + 4B! */
                if (subop == BCM_FCE2_SUB_WRITE_LE_SETTINGS ||
                    subop == BCM_FCE2_SUB_SET_MIN_AFH_LE_CH ||
                    subop == BCM_FCE2_SUB_ENABLE_HOST_WAKE_REP) {
                    st = 0x00u;
                    br->vsc_benign_handled++;
                } else if (subop == BCM_FCE2_SUB_READ_PROF_STATS) {
                    /* _BCM_ProfilingStatsEventParser (0x100337ea0) reads 4x uint16 (8 B) on st=0x00 */
                    st = 0x00u;
                    extra_len = 8u;
                    br->vsc_benign_handled++;
                } else if (subop == BCM_FCE2_SUB_SET_EXT_SCAN_LIMITS) {
                    /* _BCM_ByteStreamEventParser (0x1000e757c) requires avail > 1 (>= 2 B) */
                    st = 0x00u;
                    extra[0] = subop;
                    extra_len = 4u;
                    br->vsc_benign_handled++;
                } else if (subop == BCM_FCE2_SUB_GET_EXT_ADV_DROPPED) {
                    /* _BCM_GetExtendedAdvNumDroppedEventParser (0x1000cb1bc) reads uint32 (4 B) */
                    st = 0x00u;
                    extra_len = 4u;
                    br->vsc_benign_handled++;
                } else {
                    st = 0x01u;
                    extra[0] = subop;
                    extra_len = 4u;
                }
            } else if (op == BCM_OP_SET_ENC_KEY_SIZE ||
                       op == BCM_OP_UPDATE_BAUDRATE ||
                       op == BCM_OP_SET_SLEEPMODE ||
                       op == BCM_OP_WRITE_SCO_PCM_INT ||
                       op == BCM_OP_WRITE_PCM_DATA_FMT ||
                       op == BCM_OP_WRITE_HI_PRIO_CONN ||
                       op == BCM_OP_WRITE_PCM_CONFIG ||
                       op == BCM_OP_WRITE_I2S_PCM_CONFIG ||
                       op == BCM_OP_WRITE_WBS_ENABLE ||
                       op == BCM_OP_WRITE_WBS_ENABLE_V2 ||
                       op == BCM_OP_WRITE_DYN_ROUTE_CHANGE ||
                       op == BCM_OP_LE_WRITE_REM_PUB_ADDR ||
                       op == BCM_OP_LE_SET_PRIO_THRESH ||
                       op == APPLE_OP_VSC_FD3C ||
                       op == APPLE_OP_VSC_FD47 ||
                       op == APPLE_OP_VSC_FDFD ||
                       op == BCM_OP_OLYMPIC_SCAN_POST_FE2A) {
                st = 0x00u;
            } else {
                st = 0x01u;
                extra[0] = subop;
                extra_len = 4u;
            }
        }
        const int quiet_unsup = (br->vsc_mode == TB376FC_BT_VSC_MODE_SMART &&
                                 st != 0x00u &&
                                 p != NULL && plen >= 1u &&
                                 is_known_unsupported_bcm_hw_vsc(op, subop)) ? 1 : 0;
        record_vsc(br, op, plen, subop, st, quiet_unsup);
        return push_cmd_complete(br, op, st, extra_len ? extra : NULL, extra_len);
    }

    /* 2. Track & guard standard Bluetooth Core Spec commands for QCA WCN7750 parity */
    if (op == 0x0C6Du || op == 0x2024u || op == 0x2031u || op == 0x2074u || op == 0x207Du) {
        if (br->diag_log_budget > 0u) {
            br->diag_log_budget--;
            BrStrBuf sb;
            sb_init(&sb);
            sb_puts(&sb, "[tb376fc-bt][diag] le-init op=0x");
            sb_puthex(&sb, op, 4u);
            sb_puts(&sb, " p=");
            for (uint32_t j = 0u; p && j < plen && j < 12u; ++j) {
                sb_puthex(&sb, p[j], 2u);
            }
            if (op == 0x0C6Du && p && plen >= 2u && p[1] != 0x00u) {
                sb_puts(&sb, " -> sim=0");
            } else if (op == 0x2074u || op == 0x207Du) {
                sb_puts(&sb, " -> synth-ok");
            }
            br_emit_log(br, sb.buf);
        }
        if (op == 0x0C6Du && p && plen >= 2u && p[1] != 0x00u) {
            /* BT Core Spec Vol 4 Part E 7.3.79: Simultaneous_LE_Host SHALL be 0x00 in BT 5.x! */
            uint8_t fix6d[6] = { TB376FC_BT_BRIDGE_H4_CMD, 0x6Du, 0x0Cu, 0x02u, p[0], 0x00u };
            if (rb_push_all(&br->uart_tx_q, fix6d, sizeof(fix6d)) == sizeof(fix6d)) {
                br->uart_tx_pkts++;
            }
            return 0u;
        }
        /* NOTE: Pass 0x2031 (LE_Set_Default_PHY: TX=2M, RX=2M) verbatim to QCA Orne!
         * bluetoothd gates GATT/SMP on le_sub=0x0C (LE_PHY_Update_Complete) whenever the remote
         * advertises LE 2M PHY in le_sub=0x04 (e.g. ROG HARPE MINI 0x4125). Adding 1M to 0x2031
         * prevented Orne from initiating LL_PHY_REQ, stalling ROG HARPE MINI until timeout! */
        if (op == 0x2074u || op == 0x207Du) {
            return push_cmd_complete(br, op, 0x00u, NULL, 0u);
        }
    }
    if (op == HCI_OP_LE_READ_BUFFER_SIZE_V2) {
        /* Prime QCA WCN7750 LE ACL buffer table via V1 (0x2002) right before V2 (0x2060) */
        uint8_t v1[4] = { TB376FC_BT_BRIDGE_H4_CMD, 0x02u, 0x20u, 0x00u };
        if (rb_push_all(&br->uart_tx_q, v1, sizeof(v1)) == sizeof(v1)) {
            br->uart_tx_pkts++;
            br->swallow_le_buf_v1_cc++;
        }
    }
    if (op == HCI_OP_HOST_BUFFER_SIZE || op == HCI_OP_SET_C2H_FLOW_CTRL) {
        /* 24A446 bluetoothd @ 0x329d20..0x329e50 sends 0x0C33 with Host_Total_Num_ACL_Data_Packets=1
         * and enables 0x0C31 Controller-to-Host ACL flow control (designed for Broadcom BCM4378).
         * On Qualcomm WCN7750 (Orne), neither Android nor Linux ever enables 0x0C31 (4-wire UART
         * hardware RTS/CTS handles flow control): enabling 0x0C31 with num_acl=1 starves LE ACL RX
         * completely (acl_tx=1 ATT_MTU_REQ, acl_rx=0 -> 30s timeout on BLE HOGP mice!).
         * Synthesize CC(0x00) for 0x0C33/0x0C31 and silently consume 0x0C35 (no CC per BT Spec 7.3.40)
         * so QCA Orne keeps native C2H flow-control OFF and delivers all Classic & LE ACL RX! */
        if (br->diag_log_budget > 0u) {
            br->diag_log_budget--;
            BrStrBuf sb;
            sb_init(&sb);
            sb_puts(&sb, "[tb376fc-bt][diag] c2h-fc bypass op=0x");
            sb_puthex(&sb, op, 4u);
            if (op == HCI_OP_HOST_BUFFER_SIZE && p && plen >= 7u) {
                sb_puts(&sb, " acl_len=");
                sb_putu32(&sb, br_rd_le16(p));
                sb_puts(&sb, " num_acl=");
                sb_putu32(&sb, br_rd_le16(p + 3u));
            } else if (op == HCI_OP_SET_C2H_FLOW_CTRL && p && plen >= 1u) {
                sb_puts(&sb, " en=");
                sb_putu32(&sb, p[0]);
            }
            sb_puts(&sb, " -> synth-ok");
            br_emit_log(br, sb.buf);
        }
        return push_cmd_complete(br, op, 0x00u, NULL, 0u);
    }
    if (op == HCI_OP_HOST_NUM_COMP_PKTS) {
        /* Per BT Core Spec Vol 4 Part E 7.3.40, 0x0C35 generates no Command Complete event.
         * Consume locally because controller-side 0x0C31 C2H flow control is kept OFF on Orne. */
        return 0u;
    }
    if (op == HCI_OP_WRITE_DEF_ERR_DATA_REP) {
        /* 24A446 bluetoothd (0x329ec8, desc[124] sup=0x1208) requires 0x0C5B unconditionally right
         * after 0x0C31; WCN7750 does not implement 0x0C5B, so synthesize clean CC(status=0x00). */
        return push_cmd_complete(br, op, 0x00u, NULL, 0u);
    }
    if (op == HCI_OP_WRITE_VOICE_SETTING && p && plen >= 2u) {
        br->last_voice_setting = br_rd_le16(p);
    }
    if (op == HCI_OP_WRITE_SYNC_FLOW_CTRL && p && plen >= 1u) {
        br->sco_fc_enabled = p[0] ? 1u : 0u;
        if (!br->sco_fc_enabled) {
            /* BT-HFP-03: 0x0C2F en=0 disables controller SCO NOCP; clear credit counters & plen FIFO
             * and release any staged frames immediately so counters never wrap on long calls. */
            br->sco_air_in_flight = 0u;
            br->sco_host_in_flight = 0u;
            br->sco_reseg_host_bytes = 0u;
            br->sco_last_host_plen = 0u;
            br->sco_host_plen_head = 0u;
            br->sco_host_plen_count = 0u;
            br_zero(br->sco_host_plen_q, sizeof(br->sco_host_plen_q));
            if (br->sco_stage_q.count > 0u) {
                sco_flush_staged(br);
            }
        }
        if (br->diag_log_budget > 0u) {
            br->diag_log_budget--;
            BrStrBuf sb;
            sb_init(&sb);
            sb_puts(&sb, "[tb376fc-bt] 0x0c2f en=");
            sb_putu32(&sb, br->sco_fc_enabled);
            br_emit_log(br, sb.buf);
        }
    }
    if (op == HCI_OP_SWITCH_ROLE && (tb376fc_bt_diag_flags & 0x0200u) != 0u) {
        if (br->diag_log_budget > 0u) {
            br->diag_log_budget--;
            br_emit_log(br, "[tb376fc-bt][a2dp] suppress 0x080b Switch_Role -> CS(0x21)");
        }
        return push_cmd_status(br, op, 0x21u); /* Role Change Not Allowed */
    }
    if (op == HCI_OP_WRITE_AUTO_FLUSH_TO && p && plen >= 4u && len == 8u &&
        (tb376fc_bt_diag_flags & 0x0400u) != 0u && br_rd_le16(p + 2u) != 0u) {
        uint8_t fix[8];
        br_copy(fix, pkt, 8u);
        fix[6] = 0u;
        fix[7] = 0u; /* Infinite flush timeout (0 = no premature A2DP flush) */
        if (rb_push_all(&br->uart_tx_q, fix, 8u) == 8u) {
            br->uart_tx_pkts++;
        }
        return 0u;
    }
    if (op == HCI_OP_RESET) {
        br->ext_le_active = 0u;
        br->has_random_addr = 0u;
        br->le_scan_active = 0u;
        br->le_scan_params_set = 0u;
        br->le_scan_last_valid = 0u;
        br->le_scan_last_own = 0u;
        br->le_scan_last_fp = 0u;
        br->le_scan_last_type = 0u;
        br->le_scan_last_raw_en = 0u;
        br->classic_scan_enable = 0u;
        br->le_scan_last_iv = 0u;
        br->le_scan_last_win = 0u;
        br->le_scan_host_valid = 0u;
        br->le_scan_host_type = 0u;
        br->le_scan_host_iv = 0u;
        br->le_scan_host_win = 0u;
        br->le_scan_saved_dur = 0u;
        br->le_scan_saved_per = 0u;
        br->swallow_random_addr_cc = 0u;
        br->swallow_ext_scan_params_cc = 0u;
        br->swallow_ext_adv_rand_addr_cc = 0u;
        br->swallow_reject_sco_cs = 0u;
        br->swallow_le_buf_v1_cc = 0u;
        br->swallow_set_phy_cs = 0u;
        br->le_conn_mask = 0ull;
        br->le_conn_count = 0u;
        br->classic_conn_count = 0u;
        br_zero(br->classic_conn_hdls, sizeof(br->classic_conn_hdls));
        br_zero(br->classic_conn_bd, sizeof(br->classic_conn_bd));
        br_zero(br->smp_slots, sizeof(br->smp_slots));
        br_zero(br->pen_slots, sizeof(br->pen_slots));
        br->sco_cts_tripped = 0u;
        br->sco_cts_consec_aborts = 0u;
        br->sco_cts_aborted_count = 0u;
        br_zero(br->sco_cts_aborted_hdls, sizeof(br->sco_cts_aborted_hdls));
        br->sco_active_count = 0u;
        br_zero(br->sco_active_hdls, sizeof(br->sco_active_hdls));
        br_zero(br->sco_peer_bd, sizeof(br->sco_peer_bd));
        br_zero(br->sco_tx_air_len, sizeof(br->sco_tx_air_len));
        br_zero(br->sco_rx_air_len, sizeof(br->sco_rx_air_len));
        br_zero(br->sco_tx_host_len, sizeof(br->sco_tx_host_len));
        br_zero(br->sco_rx_host_len, sizeof(br->sco_rx_host_len));
        br_zero(br->sco_sw_msbc, sizeof(br->sco_sw_msbc));
        br_zero(br->sco_cvsd_pcm, sizeof(br->sco_cvsd_pcm));
        br->sco_pending_sw_msbc = 0u;
        br->sco_pending_cvsd_pcm = 0u;
        br->sco_fc_enabled = 0u;
        sco_reset_runtime(br);
        br->last_voice_setting = 0x0060u;
        br->logged_1005 = 0u;
        br->logged_1002 = 0u;
        br->a2dp_tx_diag_cnt = 0u;
        br->avdtp_diag_cnt = 0u;
        br->vse_seen_sub_cnt = 0u;
        br->map_sync_conn_head = 0u;
        br->map_sync_conn_count = 0u;
        br->bt_rand_addr_valid = 0u;
        br->init_own_forced_public = 0u;
        br->last_fal_valid = 0u;
        br->fal_entry_count = 0u;
        br->fal_adv_log_rem = 0u;
        br->le_establishing_hdl = 0xFFFFu;
        br->le_scan_paused_for_est = 0u;
        br->le_scan_saved_fdup = 0u;
        br->deferred_2043_valid = 0u;
        br->deferred_2043_own_forced_public = 0u;
        br->suppressed_2043_active = 0u;
        br->deferred_2043_len = 0u;
        br->deferred_2043_orig_op = 0u;
        br->le_est_timer_armed = 0u;
        br->le_est_start_ms = 0ull;
        br->map_ext_scan_params_head = 0u;
        br->map_ext_scan_params_count = 0u;
        br->map_ext_scan_enable_head = 0u;
        br->map_ext_scan_enable_count = 0u;
        br->map_fal_add_head = 0u;
        br->map_fal_add_count = 0u;
        br->map_le_create_conn_head = 0u;
        br->map_le_create_conn_count = 0u;
        br->map_classic_create_conn_head = 0u;
        br->map_classic_create_conn_count = 0u;
        br->ext_adv_created_mask = 0u;
        br->ext_adv_pending_rand_mask = 0u;
        br->ext_adv_create_head = 0u;
        br->ext_adv_create_count = 0u;
        br->err_track_count = 0u;
        if ((tb376fc_bt_diag_flags & 0x20000u) != 0u) {
            if (br->diag_log_budget > 0u) {
                br->diag_log_budget--;
                br_emit_log(br, "[tb376fc-bt][diag] suppress 0x0c03 (dflags 0x20000) -> synth-ok");
            }
            return push_cmd_complete(br, HCI_OP_RESET, 0x00u, NULL, 0u);
        }
    } else if (op == HCI_OP_LE_SET_EVENT_MASK && p && plen >= 8u) {
        br->le_event_mask = br_rd_le64(p);
        if (!br->le_mask_logged) {
            br->le_mask_logged = 1u;
            BrStrBuf sb;
            sb_init(&sb);
            sb_puts(&sb, "[tb376fc-bt][hci-tx] le_event_mask=0x");
            sb_puthex(&sb, (uint32_t)(br->le_event_mask >> 32u), 8u);
            sb_puthex(&sb, (uint32_t)(br->le_event_mask & 0xFFFFFFFFull), 8u);
            br_emit_log(br, sb.buf);
        }
        /* Always enable bit 12 (LE Extended Advertising Report 0x0D) on physical QCA Orne so
         * 0x2042 extended scanning always delivers reports (down-converted to 0x02 if host cleared bit 12),
         * and clear bit 40 (LE Enhanced Connection Complete v2 0x29) so Orne emits standard BT 5.0 0x0A. */
        const uint64_t want_mask = (br->le_event_mask | (1ull << 12u)) & (~(1ull << 40u));
        if (want_mask != br->le_event_mask) {
            uint8_t mcmd[12];
            mcmd[0] = TB376FC_BT_BRIDGE_H4_CMD;
            br_wr_le16(mcmd + 1u, HCI_OP_LE_SET_EVENT_MASK);
            mcmd[3] = 8u;
            br_wr_le64(mcmd + 4u, want_mask);
            if (rb_push_all(&br->uart_tx_q, mcmd, sizeof(mcmd)) == sizeof(mcmd)) {
                br->uart_tx_pkts++;
            }
            return 0u;
        }
    } else if (op == HCI_OP_LE_SET_RANDOM_ADDR && plen >= 6u) {
        br->has_random_addr = 1u;
        if (p) {
            br_copy(br->bt_rand_addr, p, 6u);
            br->bt_rand_addr_valid = 1u;
        }
        if (p && br->diag_log_budget > 0u) {
            br->diag_log_budget--;
            BrStrBuf sb;
            sb_init(&sb);
            sb_puts(&sb, "[tb376fc-bt][diag] tx op=0x2005 rand=");
            for (int j = 5; j >= 0; --j) {
                if (j < 5) sb_puts(&sb, ":");
                sb_puthex(&sb, p[j], 2u);
            }
            br_emit_log(br, sb.buf);
        }
    } else if (op >= HCI_OP_LE_EXT_MIN && op <= HCI_OP_LE_EXT_MAX) {
        br->ext_le_active = 1u;
        if (op == HCI_OP_LE_SET_ADV_SET_RAND_ADDR && p && plen >= 7u) {
            /* bluetoothd calls 0x2035 before 0x2036 creates the set; QCA Orne rejects with 0x42.
             * Cache until 0x2036 creates the handle, then replay immediately before 0x2039! */
            const uint8_t adv_hdl = p[0];
            if (adv_hdl < TB376FC_BT_BRIDGE_MAX_ADV_HDLS) {
                const uint16_t bit = (uint16_t)(1u << adv_hdl);
                if ((br->ext_adv_created_mask & bit) == 0u) {
                    br_copy(br->ext_adv_pending_rand_addr[adv_hdl], p + 1u, 6u);
                    br->ext_adv_pending_rand_mask |= bit;
                    if (br->pair_log_budget > 0u) {
                        br->pair_log_budget--;
                        BrStrBuf sb;
                        sb_init(&sb);
                        sb_puts(&sb, "[tb376fc-bt][adv] cache 0x2035 hdl=");
                        sb_putu32(&sb, adv_hdl);
                        sb_puts(&sb, " (pre-0x2036)");
                        br_emit_log(br, sb.buf);
                    }
                    return push_cmd_complete(br, op, 0x00u, NULL, 0u);
                }
                br->ext_adv_pending_rand_mask &= (uint16_t)(~bit);
            }
        } else if (op == HCI_OP_LE_SET_EXT_ADV_PARAMS && p && plen >= 1u) {
            cc_map_push(br->ext_adv_create_q,
                        &br->ext_adv_create_head,
                        &br->ext_adv_create_count,
                        (uint16_t)p[0]);
        } else if (op == HCI_OP_LE_SET_EXT_ADV_ENABLE && p && plen >= 2u) {
            const uint8_t en = p[0];
            const uint8_t nsets = p[1];
            if (en != 0u) {
                for (uint8_t s = 0u; s < nsets; ++s) {
                    const uint32_t soff = 2u + ((uint32_t)s * 4u);
                    if (soff < plen) {
                        replay_pending_adv_rand_addr(br, p[soff]);
                    }
                }
            }
        } else if (op == HCI_OP_LE_REMOVE_ADV_SET && p && plen >= 1u) {
            if (p[0] < TB376FC_BT_BRIDGE_MAX_ADV_HDLS) {
                const uint16_t bit = (uint16_t)(1u << p[0]);
                br->ext_adv_created_mask &= (uint16_t)(~bit);
                br->ext_adv_pending_rand_mask &= (uint16_t)(~bit);
            }
        } else if (op == HCI_OP_LE_CLEAR_ADV_SETS) {
            br->ext_adv_created_mask = 0u;
            br->ext_adv_pending_rand_mask = 0u;
            br->ext_adv_create_head = 0u;
            br->ext_adv_create_count = 0u;
        } else if (op == HCI_OP_LE_SET_EXT_SCAN_PARAMS && p && plen >= 2u) {
            if (p[0] == 1u || p[0] == 3u) {
                inject_static_random_addr_if_needed(br);
            }
            br->le_scan_params_set = 1u;
            if (plen >= 8u) {
                br->le_scan_last_valid = 1u;
                br->le_scan_last_own = p[0];
                br->le_scan_last_fp = p[1];
                br->le_scan_last_type = p[3];
                br->le_scan_last_iv = br_rd_le16(p + 4u);
                br->le_scan_last_win = br_rd_le16(p + 6u);
                br->le_scan_host_valid = 1u;
                br->le_scan_host_type = (p[3] > 1u) ? 1u : p[3];
                br->le_scan_host_iv = br->le_scan_last_iv;
                br->le_scan_host_win = br->le_scan_last_win;
            }
            cc_map_push(br->map_ext_scan_params_q,
                        &br->map_ext_scan_params_head,
                        &br->map_ext_scan_params_count,
                        0u);
        } else if (op == HCI_OP_LE_SET_EXT_SCAN_ENABLE && p && plen >= 1u) {
            const uint8_t en = (p[0] != 0u) ? 1u : 0u;
            const uint8_t fdup = (plen >= 2u) ? p[1] : 0u;
            if (br->le_scan_paused_for_est != 0u) {
                br->le_scan_active = en;
                if (en == 0u) {
                    br->le_scan_paused_for_est = 0u;
                    br->le_scan_params_set = 0u;
                } else {
                    br->le_scan_saved_fdup = fdup;
                }
                return push_cmd_complete(br, op, 0x00u, NULL, 0u);
            }
            br->le_scan_active = en;
            if (en != 0u) br->le_scan_saved_fdup = fdup;
            if (br->le_scan_active == 0u) br->le_scan_params_set = 0u;
            cc_map_push(br->map_ext_scan_enable_q,
                        &br->map_ext_scan_enable_head,
                        &br->map_ext_scan_enable_count,
                        0u);
        } else if (op == HCI_OP_LE_EXT_CREATE_CONNECTION && p && plen >= 10u) {
            const uint32_t dflags = tb376fc_bt_diag_flags;
            if ((dflags & 0x8000u) != 0u) {
                br->suppressed_2043_active = 1u;
                if (br->diag_log_budget > 0u) {
                    br->diag_log_budget--;
                    br_emit_log(br, "[tb376fc-bt][diag] suppress 0x2043 (dflags 0x8000) -> synth-cs");
                }
                return push_cmd_status(br, HCI_OP_LE_EXT_CREATE_CONNECTION, 0x00u);
            }
            if (br->deferred_2043_valid != 0u) {
                /* Reject overlapping 2nd 0x2043 with Command Disallowed (0x0C) instead of
                 * silently overwriting the already-deferred packet after CS(0x00). */
                return push_cmd_status(br, HCI_OP_LE_EXT_CREATE_CONNECTION, 0x0Cu);
            }
            /* QCA WCN7750 Orne real-BLE-mouse quirk:
             *   0x2043 with Own_Address_Type=1 (RPA) hits ~99% rsn=0x3e against real BLE mice
             *   (MCHOSE K7 ULTRA, ROG HARPE MINI), while Own_Address_Type=0 (Public BD_ADDR)
             *   connects immediately (4/5) with 2M PHY + 251B DLE!
             *   Default (dflags bit 0 == 0): when bluetoothd already sent 0x2005 (bt_rand_addr_valid),
             *   rewrite 0x2043 Own_Address_Type 1/3 -> 0 and snapshot bt_rand_addr so our transparent
             *   SMP Legacy c1/s1 bridge keeps bluetoothd & peripheral cryptographically synced.
             *   Per-peer RPA fallback (): if a Passkey/SC-only peer previously failed SMP on
             *   own=0 (recorded in rpa_peer_bd[]), keep native own=1 (RPA) on subsequent reconnects
             *   for that BD_ADDR while keeping all other peers (BLE mice) on fast own=0. */
            const int rpa_peer_hit =
                ((p[0] == 0u && rpa_peer_cache_lookup(br, p + 3u)) ||
                 (p[0] == 1u && br->fal_entry_count == 1u && br->last_fal_valid != 0u &&
                  rpa_peer_cache_lookup(br, br->last_fal_bd)));
            const int want_pub_bridge = ((dflags & 0x01u) == 0u &&
                                         br->bt_rand_addr_valid != 0u &&
                                         !rpa_peer_hit &&
                                         (p[1] == 1u || p[1] == 3u));
            if (rpa_peer_hit && (dflags & 0x01u) == 0u && (p[1] == 1u || p[1] == 3u) &&
                br->diag_log_budget > 0u) {
                br->diag_log_budget--;
                const uint8_t *rbd = (p[0] == 0u) ? (p + 3u) : br->last_fal_bd;
                BrStrBuf sb;
                sb_init(&sb);
                sb_puts(&sb, "[tb376fc-bt][smp-br] 0x2043 rpa-fallback own=");
                sb_putu32(&sb, p[1]);
                sb_puts(&sb, " fp=");
                sb_putu32(&sb, p[0]);
                sb_puts(&sb, " bd=");
                sb_puthex(&sb, rbd[5], 2u);
                sb_puts(&sb, ":");
                sb_puthex(&sb, rbd[4], 2u);
                sb_puts(&sb, "..");
                sb_puthex(&sb, rbd[0], 2u);
                br_emit_log(br, sb.buf);
            }
            if (!want_pub_bridge && (p[1] == 1u || p[1] == 3u)) {
                inject_static_random_addr_if_needed(br);
            }
            if (len <= 260u && len >= 30u) {
                uint8_t fix[260];
                uint32_t out_len = len;
                int modified = 0;
                const uint8_t local_forced_public = want_pub_bridge ? 1u : 0u;
                br_copy(fix, pkt, len);
                if (want_pub_bridge) {
                    fix[5] = 0x00u; /* Public BD_ADDR on air + SMP c1/s1 bridge */
                    modified = 1;
                } else if ((dflags & 0x20u) != 0u && fix[4] == 0x01u && br->last_fal_valid != 0u) {
                    /* Live A/B (bflags=0x21): test own=1 with fp=0 direct peer from last 0x2011 */
                    fix[4] = 0x00u;
                    fix[6] = (uint8_t)(br->last_fal_at & 0x01u);
                    br_copy(fix + 7u, br->last_fal_bd, 6u);
                    modified = 1;
                }
                if (p[2] > 1u) {
                    fix[6] = (uint8_t)(p[2] & 0x01u);
                    modified = 1;
                }
                if ((dflags & 0x04u) == 0u) {
                    if ((p[9] & 0x01u) != 0u && p[9] != 0x01u) {
                        fix[13] = 0x01u; /* LE 1M PHY only */
                        fix[3] = 26u;    /* 10B fixed + 16B 1M params */
                        out_len = 30u;
                        modified = 1;
                    }
                    const uint8_t phys = fix[13];
                    uint32_t poff = 14u; /* H4(4) + fixed 10B header */
                    for (unsigned bit = 0u; bit < 3u; ++bit) {
                        if ((phys & (1u << bit)) != 0u) {
                            if (poff + 16u <= out_len) {
                                uint16_t siv = br_rd_le16(fix + poff);
                                uint16_t swin = br_rd_le16(fix + poff + 2u);
                                const uint16_t orig_siv = siv;
                                const uint16_t orig_swin = swin;
                                uint16_t ivmin = br_rd_le16(fix + poff + 4u);
                                uint16_t ivmax = br_rd_le16(fix + poff + 6u);
                                uint16_t lat = br_rd_le16(fix + poff + 8u);
                                uint16_t sto = br_rd_le16(fix + poff + 10u);
                                uint16_t cemin = br_rd_le16(fix + poff + 12u);
                                uint16_t cemax = br_rd_le16(fix + poff + 14u);
                                if (siv < 0x0004u) { siv = 0x0140u; modified = 1; }
                                if (swin < 0x0004u) { swin = 0x0010u; modified = 1; }
                                if (swin > siv) { swin = siv; modified = 1; }
                                if ((dflags & 0x4000u) == 0u) {
                                    /* 2.4 GHz Wi-Fi/BT coex guard:
                                     * - Short user-tapped foreground connect bursts (e.g. bluetoothd's ~6 s
                                     *   si=0030/0030 before auto-downgrading to 01e0/0030): preserve a 20 ms
                                     *   contiguous RX window (40ms/20ms = 50% idle, 80ms/20ms = 25% when an
                                     *   active 15 ms BLE mouse is connected) so the initiating window is not
                                     *   starved by concurrent HID polling.
                                     * - Continuous background reconnects (orig_siv > 0x0060 or low duty,
                                     *   e.g. si=01e0/0030): cap <= 10 ms at siv >= 0x0140 (200 ms -> <= 5.0%). */
                                    const int fg_burst = (orig_siv >= 0x0004u &&
                                                          orig_siv <= 0x0060u &&
                                                          orig_swin >= (uint16_t)(orig_siv / 2u));
                                    if (fg_burst) {
                                        const uint16_t min_siv = (br->le_conn_count > 0u) ? 0x0080u : 0x0040u;
                                        if (siv < min_siv) { siv = min_siv; modified = 1; }
                                        uint16_t max_win = (br->le_conn_count > 0u)
                                            ? (uint16_t)(siv / 4u)
                                            : (uint16_t)(siv / 2u);
                                        if (max_win > 0x0020u) max_win = 0x0020u;
                                        if (max_win < 0x0010u) max_win = 0x0010u;
                                        if (swin > max_win) { swin = max_win; modified = 1; }
                                    } else {
                                        if (siv < 0x0140u) { siv = 0x0140u; modified = 1; }
                                        uint16_t max_win = (uint16_t)(((uint32_t)siv * 3u) / 20u);
                                        if (max_win > 0x0010u) max_win = 0x0010u;
                                        if (max_win < 0x0004u) max_win = 0x0004u;
                                        if (swin > max_win) { swin = max_win; modified = 1; }
                                    }
                                } else if (br->le_conn_count > 0u) {
                                    if (siv < 0x00C0u) { siv = 0x00C0u; modified = 1; }
                                    if (swin > 0x0020u) { swin = 0x0020u; modified = 1; }
                                } else {
                                    const uint16_t half = (uint16_t)(siv / 2u);
                                    if (swin > half && half >= 0x0010u) { swin = half; modified = 1; }
                                }
                                if ((dflags & 0x02u) != 0u) {
                                    ivmin = 0x0024u; /* 45ms */
                                    ivmax = 0x0030u; /* 60ms */
                                    modified = 1;
                                } else {
                                    /* Preserve mouse-class interactive intervals (7.5..15 ms, 67..133 Hz)
                                     * instead of raising ivmin->15ms / ivmax->30ms (33 Hz on 120 Hz display). */
                                    if (ivmin < 0x0006u) { ivmin = 0x0006u; modified = 1; }
                                    if (ivmax < ivmin) { ivmax = ivmin; modified = 1; }
                                    if (ivmin <= 0x000Cu && ivmax > 0x000Cu) { ivmax = 0x000Cu; modified = 1; }
                                }
                                if (lat > 0x01F3u) { lat = 0x01F3u; modified = 1; }
                                if ((dflags & 0x02u) == 0u && ivmin <= 0x000Cu && lat > 4u) {
                                    lat = 4u;
                                    modified = 1;
                                }
                                if (sto < 0x0190u) { sto = 0x0190u; modified = 1; }
                                if (sto > 0x0C80u) { sto = 0x0C80u; modified = 1; }
                                if (ivmax > 0u &&
                                    (uint32_t)(1u + (uint32_t)lat) * (uint32_t)ivmax >= (uint32_t)sto * 4u) {
                                    const uint32_t max_mult = ((uint32_t)sto * 4u - 1u) / (uint32_t)ivmax;
                                    lat = (max_mult > 1u) ? (uint16_t)(max_mult - 1u) : 0u;
                                    modified = 1;
                                }
                                if (cemin != 0u || cemax != 0u) { cemin = 0u; cemax = 0u; modified = 1; }
                                br_wr_le16(fix + poff, siv);
                                br_wr_le16(fix + poff + 2u, swin);
                                br_wr_le16(fix + poff + 4u, ivmin);
                                br_wr_le16(fix + poff + 6u, ivmax);
                                br_wr_le16(fix + poff + 8u, lat);
                                br_wr_le16(fix + poff + 10u, sto);
                                br_wr_le16(fix + poff + 12u, cemin);
                                br_wr_le16(fix + poff + 14u, cemax);
                            }
                            poff += 16u;
                        }
                    }
                }
                const uint16_t wire_siv = (out_len >= 18u) ? br_rd_le16(fix + 14u) : 0u;
                const uint16_t wire_swin = (out_len >= 18u) ? br_rd_le16(fix + 16u) : 0u;
                if ((!br->logged_2043_wire_done ||
                     br->logged_2043_wire_flags != dflags ||
                     br->logged_2043_wire_siv != wire_siv ||
                     br->logged_2043_wire_swin != wire_swin) &&
                    br->diag_log_budget > 0u) {
                    br->logged_2043_wire_done = 1u;
                    br->logged_2043_wire_flags = dflags;
                    br->logged_2043_wire_siv = wire_siv;
                    br->logged_2043_wire_swin = wire_swin;
                    br->diag_log_budget--;
                    BrStrBuf sb;
                    sb_init(&sb);
                    sb_puts(&sb, "[tb376fc-bt][diag] wire-2043 f=0x");
                    sb_puthex(&sb, dflags, 2u);
                    sb_puts(&sb, " len=");
                    sb_putu32(&sb, out_len);
                    sb_puts(&sb, " hex=");
                    for (uint32_t j = 0u; j < out_len && j < 46u; ++j) {
                        sb_puthex(&sb, fix[j], 2u);
                    }
                    br_emit_log(br, sb.buf);
                }
                if ((dflags & 0x08u) == 0u &&
                    br->le_establishing_hdl != 0xFFFFu && out_len <= sizeof(br->deferred_2043_pkt)) {
                    br_copy(br->deferred_2043_pkt, fix, out_len);
                    br->deferred_2043_len = (uint8_t)out_len;
                    br->deferred_2043_orig_op = HCI_OP_LE_EXT_CREATE_CONNECTION;
                    br->deferred_2043_own_forced_public = local_forced_public;
                    br->deferred_2043_valid = 1u;
                    if (br->diag_log_budget > 0u) {
                        br->diag_log_budget--;
                        BrStrBuf sb;
                        sb_init(&sb);
                        sb_puts(&sb, "[tb376fc-bt][diag] defer 0x2043 (est hdl=0x");
                        sb_puthex(&sb, br->le_establishing_hdl, 4u);
                        sb_puts(&sb, ")");
                        br_emit_log(br, sb.buf);
                    }
                    return push_cmd_status(br, HCI_OP_LE_EXT_CREATE_CONNECTION, 0x00u);
                }
                br->init_own_forced_public = local_forced_public;
                if (local_forced_public != 0u && br->bt_rand_addr_valid != 0u) {
                    br_copy(br->init_rand_addr, br->bt_rand_addr, 6u);
                }
                cc_map_push(br->map_le_create_conn_q,
                            &br->map_le_create_conn_head,
                            &br->map_le_create_conn_count,
                            0u);
                if (modified) {
                    if (rb_push_all(&br->uart_tx_q, fix, out_len) == out_len) {
                        br->uart_tx_pkts++;
                    }
                    return 0u;
                }
            } else {
                br->init_own_forced_public = 0u;
                cc_map_push(br->map_le_create_conn_q,
                            &br->map_le_create_conn_head,
                            &br->map_le_create_conn_count,
                            0u);
            }
        }
    } else if (op == HCI_OP_SETUP_SYNC_CONN ||
               op == HCI_OP_ACCEPT_SYNC_CONN ||
               op == HCI_OP_ENH_SETUP_SYNC_CONN ||
               op == HCI_OP_ENH_ACCEPT_SYNC_CONN) {
        if (br->sco_hci_enabled && !br->sco_cts_tripped) {
            /* Translate legacy 0x0428 (17B) -> BT 5.4 0x043D (59B) and
             * 0x0429 (21B) -> 0x043E (63B) with Input/Output_Data_Path = 0x00 (HCI) so
             * WCN7750 routes eSCO/SCO over UART HCI instead of unclocked SoundWire swr4. */
            if (op == HCI_OP_SETUP_SYNC_CONN && p && plen == 17u) {
                uint8_t ecmd[63]; /* 4B H4 + 59B params */
                const uint16_t vs = br_rd_le16(p + 12u);
                const uint8_t is_trans = ((vs & 0x0003u) == 0x0003u) ? 1u : 0u;
                const uint8_t pend_sw_msbc = (is_trans && ((tb376fc_bt_diag_flags & 0x1800u) == 0u)) ? 1u : 0u;
                const uint8_t pend_cvsd_pcm = (!is_trans && sco_vs_is_cvsd_pcm16(vs)) ? 1u : 0u;
                ecmd[0] = TB376FC_BT_BRIDGE_H4_CMD;
                br_wr_le16(ecmd + 1u, HCI_OP_ENH_SETUP_SYNC_CONN);
                ecmd[3] = 59u;
                ecmd[4] = p[0]; /* Connection_Handle */
                ecmd[5] = p[1];
                fill_enhanced_sync_params(ecmd + 6u, p + 2u);
                if (rb_push_all(&br->uart_tx_q, ecmd, sizeof(ecmd)) == sizeof(ecmd)) {
                    br->sco_pending_sw_msbc = pend_sw_msbc;
                    br->sco_pending_cvsd_pcm = pend_cvsd_pcm;
                    br->uart_tx_pkts++;
                    br->sco_translated++;
                    cc_map_push(br->map_sync_conn_q,
                                &br->map_sync_conn_head,
                                &br->map_sync_conn_count,
                                HCI_OP_SETUP_SYNC_CONN);
                    if (br->diag_log_budget > 0u) {
                        br->diag_log_budget--;
                        BrStrBuf sb;
                        sb_init(&sb);
                        sb_puts(&sb, "[tb376fc-bt] 0x0428->0x043d hdl=0x");
                        sb_puthex(&sb, br_rd_le16(p), 4u);
                        sb_puts(&sb, " vs=0x");
                        sb_puthex(&sb, vs, 4u);
                        sb_puts(&sb, " dp=0x00 sw_msbc=");
                        sb_putu32(&sb, br->sco_pending_sw_msbc);
                        sb_puts(&sb, " cvsd=");
                        sb_putu32(&sb, br->sco_pending_cvsd_pcm);
                        sb_puts(&sb, " air=0x");
                        sb_puthex(&sb, ecmd[14], 2u);
                        sb_puts(&sb, " host=0x");
                        sb_puthex(&sb, ecmd[36], 2u);
                        br_emit_log(br, sb.buf);
                    }
                    return 0u;
                }
                return push_cmd_status(br, op, 0x0Cu);
            }
            if (op == HCI_OP_ACCEPT_SYNC_CONN && p && plen == 21u) {
                uint8_t ecmd[67]; /* 4B H4 + 63B params */
                const uint16_t vs = br_rd_le16(p + 16u);
                const uint8_t is_trans = ((vs & 0x0003u) == 0x0003u) ? 1u : 0u;
                const uint8_t pend_sw_msbc = (is_trans && ((tb376fc_bt_diag_flags & 0x1800u) == 0u)) ? 1u : 0u;
                const uint8_t pend_cvsd_pcm = (!is_trans && sco_vs_is_cvsd_pcm16(vs)) ? 1u : 0u;
                ecmd[0] = TB376FC_BT_BRIDGE_H4_CMD;
                br_wr_le16(ecmd + 1u, HCI_OP_ENH_ACCEPT_SYNC_CONN);
                ecmd[3] = 63u;
                br_copy(ecmd + 4u, p, 6u); /* BD_ADDR */
                fill_enhanced_sync_params(ecmd + 10u, p + 6u);
                if (rb_push_all(&br->uart_tx_q, ecmd, sizeof(ecmd)) == sizeof(ecmd)) {
                    br->sco_pending_sw_msbc = pend_sw_msbc;
                    br->sco_pending_cvsd_pcm = pend_cvsd_pcm;
                    br->uart_tx_pkts++;
                    br->sco_translated++;
                    cc_map_push(br->map_sync_conn_q,
                                &br->map_sync_conn_head,
                                &br->map_sync_conn_count,
                                HCI_OP_ACCEPT_SYNC_CONN);
                    if (br->diag_log_budget > 0u) {
                        br->diag_log_budget--;
                        BrStrBuf sb;
                        sb_init(&sb);
                        sb_puts(&sb, "[tb376fc-bt] 0x0429->0x043e vs=0x");
                        sb_puthex(&sb, vs, 4u);
                        sb_puts(&sb, " dp=0x00 sw_msbc=");
                        sb_putu32(&sb, br->sco_pending_sw_msbc);
                        sb_puts(&sb, " cvsd=");
                        sb_putu32(&sb, br->sco_pending_cvsd_pcm);
                        br_emit_log(br, sb.buf);
                    }
                    return 0u;
                }
                return push_cmd_status(br, op, 0x0Cu);
            }
            if ((op == HCI_OP_ENH_SETUP_SYNC_CONN && p && plen == 59u && len == 63u) ||
                (op == HCI_OP_ENH_ACCEPT_SYNC_CONN && p && plen == 63u && len == 67u)) {
                uint8_t fix[67];
                br_copy(fix, pkt, len);
                const uint32_t base_off = (op == HCI_OP_ENH_SETUP_SYNC_CONN) ? 6u : 10u;
                const uint32_t dp_off = (op == HCI_OP_ENH_SETUP_SYNC_CONN) ? (4u + 50u) : (4u + 54u);
                const uint8_t air_cf = fix[base_off + 8u];
                const uint8_t host_cf = fix[base_off + 30u];
                const uint16_t host_bits = br_rd_le16(fix + base_off + 40u);
                const int want_direct_sw_msbc =
                    ((air_cf == 0x03u || air_cf == 0x05u) &&
                     host_cf == 0x04u && host_bits == 16u &&
                     ((tb376fc_bt_diag_flags & 0x1800u) == 0u)) ? 1 : 0;
                const uint8_t pend_sw_msbc = want_direct_sw_msbc ? 1u : 0u;
                const uint8_t pend_cvsd_pcm = (air_cf == 0x02u && host_cf == 0x04u && host_bits == 16u) ? 1u : 0u;
                if (want_direct_sw_msbc) {
                    /* Host sends 16-bit Linear PCM over HCI for WBS mSBC: bridge in SW over Transparent air */
                    fix[base_off + 8u]  = 0x03u;
                    fix[base_off + 13u] = 0x03u;
                    br_copy(fix + base_off + 22u, fix + base_off + 0u, 4u);
                    br_copy(fix + base_off + 26u, fix + base_off + 4u, 4u);
                    fix[base_off + 30u] = 0x03u;
                    fix[base_off + 35u] = 0x03u;
                    br_wr_le16(fix + base_off + 40u, 8u);
                    br_wr_le16(fix + base_off + 42u, 8u);
                    fix[base_off + 44u] = 0x00u;
                    fix[base_off + 45u] = 0x00u;
                    fix[base_off + 46u] = 0x00u;
                    fix[base_off + 47u] = 0x00u;
                }
                fix[dp_off + 0u] = 0x00u; /* Input_Data_Path = HCI */
                fix[dp_off + 1u] = 0x00u; /* Output_Data_Path = HCI */
                fix[dp_off + 2u] = 0x00u; /* Input_Transport_Unit_Size = 0 */
                fix[dp_off + 3u] = 0x00u; /* Output_Transport_Unit_Size = 0 */
                if (rb_push_all(&br->uart_tx_q, fix, len) == len) {
                    br->sco_pending_sw_msbc = pend_sw_msbc;
                    br->sco_pending_cvsd_pcm = pend_cvsd_pcm;
                    br->uart_tx_pkts++;
                    cc_map_push(br->map_sync_conn_q,
                                &br->map_sync_conn_head,
                                &br->map_sync_conn_count,
                                0u);
                    return 0u;
                }
                return push_cmd_status(br, op, 0x0Cu);
            }
        }
        /* Kill-switch tb376fc-bt-sco=0 or CTS watchdog tripped: revert to clean reject. */
        if ((op == HCI_OP_ACCEPT_SYNC_CONN || op == HCI_OP_ENH_ACCEPT_SYNC_CONN) &&
            p && plen >= 6u) {
            uint8_t rcmd[11];
            rcmd[0] = TB376FC_BT_BRIDGE_H4_CMD;
            br_wr_le16(rcmd + 1u, HCI_OP_REJECT_SYNC_CONN);
            rcmd[3] = 7u;
            br_copy(rcmd + 4u, p, 6u); /* BD_ADDR */
            rcmd[10] = 0x11u;          /* Reason: Unsupported Feature or Parameter Value */
            if (rb_push_all(&br->uart_tx_q, rcmd, sizeof(rcmd)) == sizeof(rcmd)) {
                br->uart_tx_pkts++;
                br->swallow_reject_sco_cs++;
            }
        }
        if (br->diag_log_budget > 0u) {
            br->diag_log_budget--;
            BrStrBuf sb;
            sb_init(&sb);
            sb_puts(&sb, "[tb376fc-bt][diag] sco-reject op=0x");
            sb_puthex(&sb, op, 4u);
            sb_puts(&sb, (op == HCI_OP_ACCEPT_SYNC_CONN || op == HCI_OP_ENH_ACCEPT_SYNC_CONN)
                             ? " -> 0x042a+CS(0x11)"
                             : " -> CS st=0x11");
            br_emit_log(br, sb.buf);
        }
        return push_cmd_status(br, op, 0x11u);
    } else if (op == HCI_OP_CREATE_CONNECTION) {
        cc_map_push(br->map_classic_create_conn_q,
                    &br->map_classic_create_conn_head,
                    &br->map_classic_create_conn_count,
                    0u);
    } else if (op == HCI_OP_LE_CREATE_CONN_CANCEL) {
        br->init_own_forced_public = 0u;
        if (br->deferred_2043_valid != 0u || br->suppressed_2043_active != 0u) {
            br->deferred_2043_valid = 0u;
            br->deferred_2043_own_forced_public = 0u;
            br->suppressed_2043_active = 0u;
            uint32_t pushed = push_cmd_complete(br, HCI_OP_LE_CREATE_CONN_CANCEL, 0x00u, NULL, 0u);
            if ((br->le_event_mask & (1ull << 9u)) != 0ull) {
                uint8_t ev[34];
                br_zero(ev, sizeof(ev));
                ev[0] = TB376FC_BT_BRIDGE_H4_EVT;
                ev[1] = HCI_EVT_LE_META;
                ev[2] = 31u;
                ev[3] = HCI_LE_SUBEVT_ENH_CONN_COMPLETE;
                ev[4] = 0x02u; /* Unknown Connection Identifier (canceled) */
                const uint32_t ep = rb_push_all(&br->host_rx_q, ev, sizeof(ev));
                if (ep > 0u) br->host_rx_pkts++;
                pushed += ep;
            } else {
                uint8_t ev[22];
                br_zero(ev, sizeof(ev));
                ev[0] = TB376FC_BT_BRIDGE_H4_EVT;
                ev[1] = HCI_EVT_LE_META;
                ev[2] = 19u;
                ev[3] = HCI_LE_SUBEVT_CONN_COMPLETE;
                ev[4] = 0x02u;
                const uint32_t ep = rb_push_all(&br->host_rx_q, ev, sizeof(ev));
                if (ep > 0u) br->host_rx_pkts++;
                pushed += ep;
            }
            return pushed;
        }
    } else if (op == HCI_OP_LE_CLEAR_FAL) {
        br->fal_entry_count = 0u;
        br->last_fal_valid = 0u;
        br->fal_adv_log_rem = 0u;
    } else if (op == HCI_OP_LE_ADD_DEV_TO_FAL) {
        if (p && plen >= 7u) {
            fal_note_add(br, p[0], p + 1u);
        }
        fal_map_push(br, 0u, 0u);
    } else if (op == HCI_OP_LE_REM_DEV_FROM_FAL) {
        if (br->fal_entry_count > 0u) {
            br->fal_entry_count--;
        }
        if (br->fal_entry_count == 0u ||
            (p && plen >= 7u && br->last_fal_valid != 0u && br_bd_eq(br->last_fal_bd, p + 1u))) {
            br->last_fal_valid = 0u;
            br->fal_adv_log_rem = 0u;
        }
    } else if (op == HCI_OP_LE_START_ENCRYPTION && p && plen == 28u && len == 32u) {
        const uint16_t ehdl = br_rd_le16(p) & 0x0FFFu;
        Tb376fcBtSmpSlot *slot = smp_slot_find(br, ehdl);
        if (slot && slot->own_bridged && slot->smp_state == 6u) {
            int rand_ediv_zero = 1;
            for (unsigned j = 2u; j < 12u; ++j) {
                if (p[j] != 0u) { rand_ediv_zero = 0; break; }
            }
            if (rand_ediv_zero) {
                /* Legacy SMP STK phase (Rand==0 && EDIV==0): replace STK_bt with STK_air = s1(0, Srand, Mrand_air) */
                static const uint8_t kZero16[16] = {0};
                uint8_t fix[32];
                br_copy(fix, pkt, 32u);
                tb376fc_bt_smp_s1(kZero16, slot->srand_air, slot->mrand_air, fix + 16u);
                slot->smp_state = 0u;
                if (rb_push_all(&br->uart_tx_q, fix, sizeof(fix)) == sizeof(fix)) {
                    br->uart_tx_pkts++;
                }
                if (br->diag_log_budget > 0u) {
                    br->diag_log_budget--;
                    BrStrBuf sb;
                    sb_init(&sb);
                    sb_puts(&sb, "[tb376fc-bt][smp-br] tx 0x2019 STK replaced hdl=0x");
                    sb_puthex(&sb, ehdl, 4u);
                    br_emit_log(br, sb.buf);
                }
                return 0u;
            }
        }
    } else if (op == HCI_OP_LE_CREATE_CONNECTION && p && plen == 25u) {
        const uint8_t own_addr_type = p[12];
        br->init_own_forced_public = 0u;
        if (own_addr_type == 1u || own_addr_type == 3u) {
            inject_static_random_addr_if_needed(br);
        }
        if (br->ext_le_active) {
            /* Translate legacy 0x200D -> extended 0x2043 (1M PHY) while Orne is in Extended LE mode.
             * BT 5.0 7.8.66 requires Peer_Address_Type in {0x00, 0x01} (0x02/0x03 identity types -> mask & 1)
             * and 0x0004 <= Scan_Window <= Scan_Interval! */
            uint16_t scan_iv = br_rd_le16(p + 0u);
            uint16_t scan_win = br_rd_le16(p + 2u);
            if (scan_iv < 0x0004u) scan_iv = 0x0060u;
            if (scan_win < 0x0004u) scan_win = 0x0030u;
            if (scan_win > scan_iv) scan_win = scan_iv;

            uint8_t xcmd[30];
            xcmd[0] = TB376FC_BT_BRIDGE_H4_CMD;
            br_wr_le16(xcmd + 1u, HCI_OP_LE_EXT_CREATE_CONNECTION);
            xcmd[3] = 26u;
            xcmd[4] = p[4];                         /* Initiator_Filter_Policy */
            xcmd[5] = own_addr_type;                /* Own_Address_Type */
            xcmd[6] = (uint8_t)(p[5] & 0x01u);      /* Peer_Address_Type (0x00/0x01 only in 0x2043!) */
            br_copy(xcmd + 7u, p + 6u, 6u);         /* Peer_Address */
            xcmd[13] = 0x01u;                       /* Initiating_PHYs = LE 1M PHY */
            br_wr_le16(xcmd + 14u, scan_iv);        /* Scan_Interval */
            br_wr_le16(xcmd + 16u, scan_win);       /* Scan_Window */
            br_copy(xcmd + 18u, p + 13u, 12u);      /* Conn_Interval_Min..Max_CE_Length */
            {
                uint16_t ivmin = br_rd_le16(xcmd + 18u);
                uint16_t ivmax = br_rd_le16(xcmd + 20u);
                uint16_t lat = br_rd_le16(xcmd + 22u);
                uint16_t sto = br_rd_le16(xcmd + 24u);
                if (ivmin < 0x0006u) ivmin = 0x0006u;
                if (ivmax < ivmin) ivmax = ivmin;
                if (ivmin <= 0x000Cu && ivmax > 0x000Cu) ivmax = 0x000Cu;
                if (lat > 0x01F3u) lat = 0x01F3u;
                if (ivmin <= 0x000Cu && lat > 4u) lat = 4u;
                if (sto < 0x0190u) sto = 0x0190u;
                if (sto > 0x0C80u) sto = 0x0C80u;
                if (ivmax > 0u &&
                    (uint32_t)(1u + (uint32_t)lat) * (uint32_t)ivmax >= (uint32_t)sto * 4u) {
                    const uint32_t max_mult = ((uint32_t)sto * 4u - 1u) / (uint32_t)ivmax;
                    lat = (max_mult > 1u) ? (uint16_t)(max_mult - 1u) : 0u;
                }
                br_wr_le16(xcmd + 18u, ivmin);
                br_wr_le16(xcmd + 20u, ivmax);
                br_wr_le16(xcmd + 22u, lat);
                br_wr_le16(xcmd + 24u, sto);
                br_wr_le16(xcmd + 26u, 0u);
                br_wr_le16(xcmd + 28u, 0u);
            }
            if (rb_push_all(&br->uart_tx_q, xcmd, sizeof(xcmd)) == sizeof(xcmd)) {
                br->uart_tx_pkts++;
                br->le_conn_translated++;
                cc_map_push(br->map_le_create_conn_q,
                            &br->map_le_create_conn_head,
                            &br->map_le_create_conn_count,
                            HCI_OP_LE_CREATE_CONNECTION);
            }
            return 0u;
        }
    } else if (op == HCI_OP_LE_SET_SCAN_PARAMS && p && plen >= 7u) {
        const uint8_t scan_type = p[0];
        const uint16_t interval = br_rd_le16(p + 1u);
        const uint16_t window = br_rd_le16(p + 3u);
        const uint8_t own_addr_type = p[5];
        const uint8_t filter_policy = p[6];
        if (own_addr_type == 1u || own_addr_type == 3u) {
            inject_static_random_addr_if_needed(br);
        }
        br->le_scan_host_valid = 1u;
        br->le_scan_host_type = (scan_type > 1u) ? 1u : scan_type;
        br->le_scan_host_iv = interval;
        br->le_scan_host_win = window;
        if (br->ext_le_active) {
            /* Translate legacy 0x200B -> extended 0x2041 (1M PHY) for QCA WCN7750 */
            (void)send_ext_scan_params_to_orne(br, HCI_OP_LE_SET_SCAN_PARAMS,
                                               own_addr_type, filter_policy,
                                               scan_type, interval, window, 0);
            return 0u;
        }
        br->le_scan_params_set = 1u;
    } else if (op == HCI_OP_LE_SET_SCAN_ENABLE && p && plen >= 2u) {
        const uint8_t en = (p[0] != 0u) ? 1u : 0u;
        const uint8_t fdup = p[1];
        if (br->le_scan_paused_for_est != 0u) {
            br->le_scan_active = en;
            if (en == 0u) {
                br->le_scan_paused_for_est = 0u;
                br->le_scan_params_set = 0u;
            } else {
                br->le_scan_saved_fdup = fdup;
            }
            return push_cmd_complete(br, op, 0x00u, NULL, 0u);
        }
        if (br->ext_le_active) {
            /* Translate legacy 0x200C -> extended 0x2042 for QCA WCN7750 */
            uint8_t xcmd[10];
            xcmd[0] = TB376FC_BT_BRIDGE_H4_CMD;
            br_wr_le16(xcmd + 1u, HCI_OP_LE_SET_EXT_SCAN_ENABLE);
            xcmd[3] = 6u;
            xcmd[4] = en;   /* Enable */
            xcmd[5] = fdup; /* Filter_Duplicates */
            xcmd[6] = 0u;   /* Duration = continuous */
            xcmd[7] = 0u;
            xcmd[8] = 0u;   /* Period = 0 */
            xcmd[9] = 0u;
            if (rb_push_all(&br->uart_tx_q, xcmd, sizeof(xcmd)) == sizeof(xcmd)) {
                br->uart_tx_pkts++;
                br->le_scan_active = en;
                if (en != 0u) br->le_scan_saved_fdup = fdup;
                if (en == 0u) br->le_scan_params_set = 0u;
                cc_map_push(br->map_ext_scan_enable_q,
                            &br->map_ext_scan_enable_head,
                            &br->map_ext_scan_enable_count,
                            HCI_OP_LE_SET_SCAN_ENABLE);
                br->ext_scan_translated++;
            }
            return 0u;
        }
        br->le_scan_active = en;
        if (en != 0u) br->le_scan_saved_fdup = fdup;
        if (en == 0u) br->le_scan_params_set = 0u;
    } else if (op == HCI_OP_WRITE_SCAN_ENABLE && p && plen >= 1u) {
        if ((tb376fc_bt_diag_flags & 0x10000u) != 0u) {
            br->classic_scan_enable = 0u;
            if (br->diag_log_budget > 0u) {
                br->diag_log_budget--;
                br_emit_log(br, "[tb376fc-bt][diag] suppress 0x0c1a (dflags 0x10000) -> synth-ok");
            }
            return push_cmd_complete(br, HCI_OP_WRITE_SCAN_ENABLE, 0x00u, NULL, 0u);
        }
        br->classic_scan_enable = p[0];
    }

    /* Forward standard HCI command verbatim to physical QCA Orne UART */
    if (rb_push_all(&br->uart_tx_q, pkt, len) == len) {
        br->uart_tx_pkts++;
    }
    return 0u;
}

static uint32_t try_downconvert_ext_adv_report(
    Tb376fcBtHciBridge *br,
    const uint8_t *pkt,
    uint32_t len) {
    /* pkt: [0]=0x04, [1]=0x3E, [2]=plen, [3]=0x0D (subevt), [4]=num_reports, [5..]=reports */
    if (len < 6u) return 0u;
    const uint8_t num_reports = pkt[4];
    uint32_t off = 5u;
    uint32_t pushed_total = 0u;

    for (uint8_t r = 0u; r < num_reports; ++r) {
        if (off + 24u > len) break;
        const uint16_t evt_type = br_rd_le16(pkt + off);
        const uint8_t addr_type = pkt[off + 2u];
        const uint8_t *addr = pkt + off + 3u;
        const int8_t rssi = (int8_t)pkt[off + 13u];
        const uint8_t data_len = pkt[off + 23u];
        off += 24u;
        if (off + data_len > len) break;
        const uint8_t *ad = pkt + off;
        off += data_len;

        /* Map extended event_type bitmask -> legacy Event_Type (0..4) */
        uint8_t leg_type = 0x03u; /* ADV_NONCONN_IND */
        if (evt_type & 0x0008u) {
            leg_type = 0x04u; /* SCAN_RSP */
        } else if ((evt_type & 0x0003u) == 0x0003u) {
            leg_type = 0x00u; /* ADV_IND */
        } else if (evt_type & 0x0004u) {
            leg_type = 0x01u; /* ADV_DIRECT_IND */
        } else if (evt_type & 0x0002u) {
            leg_type = 0x02u; /* ADV_SCAN_IND */
        }

        const uint8_t copy_len = (data_len > 31u) ? 31u : data_len;
        uint8_t leg[64];
        leg[0] = TB376FC_BT_BRIDGE_H4_EVT;
        leg[1] = HCI_EVT_LE_META;
        leg[2] = (uint8_t)(12u + copy_len);
        leg[3] = HCI_LE_SUBEVT_ADV_REPORT;
        leg[4] = 1u; /* Num_Reports = 1 */
        leg[5] = leg_type;
        leg[6] = (uint8_t)(addr_type & 0x03u);
        br_copy(leg + 7u, addr, 6u);
        leg[13] = copy_len;
        if (copy_len > 0u) br_copy(leg + 14u, ad, copy_len);
        leg[14u + copy_len] = (uint8_t)rssi;

        const uint32_t leg_total = 15u + (uint32_t)copy_len;
        const uint32_t p = rb_push_all(&br->host_rx_q, leg, leg_total);
        if (p > 0u) {
            pushed_total += p;
            br->host_rx_pkts++;
            br->ext_adv_downconverted++;
        }
    }
    return pushed_total;
}

static uint32_t handle_uart_rx_packet(Tb376fcBtHciBridge *br, uint8_t *pkt, uint32_t len) {
    br->uart_rx_pkts++;
    if (len >= 4u && pkt[0] == TB376FC_BT_BRIDGE_H4_SCO) {
        if (br->sco_hci_enabled && !br->sco_cts_tripped) {
            const uint16_t raw_hf = br_rd_le16(pkt + 1u);
            const uint16_t shdl = raw_hf & 0x0FFFu;
            const uint8_t psf = (uint8_t)((raw_hf >> 12u) & 0x03u);
            const int sidx = sco_hdl_find(br, shdl);
            if (sidx >= 0) {
                br->sco_rx_pkts++;
                br->sco_rx_bytes += (uint64_t)len;
                if (psf == 0u) {
                    sco_note_healthy_pkt(br);
                }
                if (br->sco_rx_diag_cnt < 8u) {
                    br->sco_rx_diag_cnt++;
                }
                const int log_rx = (br->sco_rx_pkts <= 3u || br->sco_rx_pkts == 20u ||
                                    br->sco_rx_pkts == 50u || br->sco_rx_pkts == 100u ||
                                    br->sco_rx_pkts == 200u) && (br->diag_log_budget > 0u);
                if (log_rx) {
                    br->diag_log_budget--;
                    BrStrBuf sb;
                    sb_init(&sb);
                    sb_puts(&sb, "[tb376fc-bt] sco-rx #");
                    sb_putu32(&sb, (uint32_t)br->sco_rx_pkts);
                    sb_puts(&sb, " hdl=0x");
                    sb_puthex(&sb, shdl, 4u);
                    sb_puts(&sb, " psf=");
                    sb_putu32(&sb, psf);
                    sb_puts(&sb, " len=");
                    sb_putu32(&sb, pkt[3]);
                    sb_puts(&sb, " d=");
                    for (uint32_t j = 0u; j < 12u && (4u + j) < len; ++j) {
                        sb_puthex(&sb, pkt[4u + j], 2u);
                    }
                    br_emit_log(br, sb.buf);
                }
                if (br->sco_stage_q.count > 0u && !sco_use_credit_gate(br)) {
                    sco_flush_staged(br);
                }
                if (br->sco_sw_msbc[sidx]) {
                    uint8_t out_pkt[4u + TB376FC_BT_MSBC_PCM_BYTES];
                    br_zero(out_pkt, sizeof(out_pkt));
                    out_pkt[0] = TB376FC_BT_BRIDGE_H4_SCO;
                    out_pkt[1] = (uint8_t)(shdl & 0xFFu);
                    out_pkt[2] = (uint8_t)((shdl >> 8u) & 0x0Fu); /* psf=0: clean decoded/PLC PCM */
                    out_pkt[3] = (uint8_t)TB376FC_BT_MSBC_PCM_BYTES;
                    const uint32_t rx_plen = (len > 4u) ? (len - 4u) : 0u;
                    const int dec_rc = tb376fc_bt_msbc_rx_push_and_decode(
                        &br->sco_msbc, pkt + 4u, rx_plen, psf, out_pkt + 4u);
                    if (dec_rc < 0) {
                        /* BT-HFP-01: EV3 partial fragment buffered (NEED_MORE) or decode error */
                        return 0u;
                    }
                    if ((tb376fc_bt_diag_flags & 0x4000u) == 0u) {
                        const uint32_t gpk = tb376fc_bt_msbc_apply_uplink_gain(out_pkt + 4u);
                        if (gpk > br->sco_msbc.rx_peak_abs) {
                            br->sco_msbc.rx_peak_abs = gpk;
                        }
                    }
                    if ((tb376fc_bt_diag_flags & 0x2000u) != 0u) {
                        sco_bswap16_inplace(out_pkt + 4u, TB376FC_BT_MSBC_PCM_BYTES);
                    }
                    if ((br->sco_rx_pkts % 200ull) == 0ull &&
                        br->sco_msbc_stat_logs < 8u && br->diag_log_budget > 0u) {
                        br->sco_msbc_stat_logs++;
                        br->diag_log_budget--;
                        BrStrBuf sb;
                        sb_init(&sb);
                        sb_puts(&sb, "[tb376fc-bt] msbc-stat ok=");
                        sb_putu32(&sb, br->sco_msbc.dec_ok);
                        sb_puts(&sb, " plc=");
                        sb_putu32(&sb, br->sco_msbc.dec_plc);
                        sb_puts(&sb, " resync=");
                        sb_putu32(&sb, br->sco_msbc.dec_resync);
                        sb_puts(&sb, " rx_pk=");
                        sb_putu32(&sb, br->sco_msbc.rx_peak_abs);
                        sb_puts(&sb, " tx=");
                        sb_putu32(&sb, br->sco_msbc.enc_frames);
                        sb_puts(&sb, " tx_pk=");
                        sb_putu32(&sb, br->sco_msbc.tx_peak_abs);
                        br_emit_log(br, sb.buf);
                    }
                    const uint32_t pushed = rb_push_all(&br->host_rx_q, out_pkt, sizeof(out_pkt));
                    if (pushed > 0u) br->host_rx_pkts++;
                    return pushed;
                }
                if (br->sco_cvsd_pcm[sidx]) {
                    /* Narrowband CVSD (Air=0x02, Host=0x04 16-bit 8 kHz LE Linear PCM):
                     *  - psf==0 valid even PCM: apply +7.5 dB soft-knee uplink boost (unless bflags 0x4000)
                     *    and forward clean 16-bit LE Linear PCM (120 B/7.5 ms for 2-EV3) to BTAudioHALPlugin.
                     *  - psf!=0 (e.g. psf=2 lost slot with plen=0) or malformed odd/empty payload: emit clean
                     *    smooth-decay PLC silence frame of exact rx_host_len bytes with psf=0 (zero pops). */
                    uint8_t out_pkt[4u + 240u];
                    br_zero(out_pkt, sizeof(out_pkt));
                    const uint8_t rx_plen = pkt[3];
                    out_pkt[0] = TB376FC_BT_BRIDGE_H4_SCO;
                    out_pkt[1] = (uint8_t)(shdl & 0xFFu);
                    out_pkt[2] = (uint8_t)((shdl >> 8u) & 0x0Fu); /* psf=0: clean PCM/PLC */
                    if (psf == 0u && rx_plen >= 2u && (rx_plen & 1u) == 0u &&
                        rx_plen <= 240u && len == 4u + (uint32_t)rx_plen) {
                        out_pkt[3] = rx_plen;
                        br_copy(out_pkt + 4u, pkt + 4u, rx_plen);
                        if ((tb376fc_bt_diag_flags & 0x4000u) == 0u) {
                            const uint32_t gpk = tb376fc_bt_pcm16_apply_uplink_gain(
                                out_pkt + 4u, (uint32_t)rx_plen >> 1u);
                            if (gpk > br->sco_cvsd_rx_peak_abs) {
                                br->sco_cvsd_rx_peak_abs = gpk;
                            }
                        }
                        br->sco_cvsd_last_rx_sample = (int16_t)br_rd_le16(out_pkt + 4u + (uint32_t)rx_plen - 2u);
                        if ((tb376fc_bt_diag_flags & 0x2000u) != 0u) {
                            sco_bswap16_inplace(out_pkt + 4u, rx_plen);
                        }
                        const uint32_t pushed = rb_push_all(&br->host_rx_q, out_pkt, 4u + (uint32_t)rx_plen);
                        if (pushed > 0u) br->host_rx_pkts++;
                        return pushed;
                    }
                    uint16_t plc_len = (rx_plen >= 2u && (rx_plen & 1u) == 0u && rx_plen <= 240u)
                                       ? (uint16_t)rx_plen
                                       : br->sco_rx_host_len[sidx];
                    if (plc_len < 2u || plc_len > 240u) plc_len = 120u;
                    plc_len &= (uint16_t)(~1u);
                    out_pkt[3] = (uint8_t)plc_len;
                    int32_t s = (int32_t)br->sco_cvsd_last_rx_sample;
                    const uint32_t nsamp = (uint32_t)plc_len >> 1u;
                    for (uint32_t i = 0u; i < nsamp; ++i) {
                        s = (s * 15) / 16;
                        br_wr_le16(out_pkt + 4u + i * 2u, (uint16_t)(int16_t)s);
                    }
                    br->sco_cvsd_last_rx_sample = (int16_t)s;
                    br->sco_cvsd_rx_plc++;
                    if ((tb376fc_bt_diag_flags & 0x2000u) != 0u) {
                        sco_bswap16_inplace(out_pkt + 4u, plc_len);
                    }
                    const uint32_t pushed = rb_push_all(&br->host_rx_q, out_pkt, 4u + (uint32_t)plc_len);
                    if (pushed > 0u) br->host_rx_pkts++;
                    return pushed;
                }
                if ((tb376fc_bt_diag_flags & 0x2000u) != 0u && len > 4u) {
                    sco_bswap16_inplace(pkt + 4u, len - 4u);
                }
                const uint32_t pushed = rb_push_all(&br->host_rx_q, pkt, len);
                if (pushed > 0u) br->host_rx_pkts++;
                return pushed;
            }
        }
        return 0u;
    }
    if (len >= 5u && pkt[0] == TB376FC_BT_BRIDGE_H4_ACL) {
        if ((br_rd_le16(pkt + 1u) & 0x0FFFu) == QCA_DIAG_ACL_HANDLE) {
            /* Drop Qualcomm WCN7750 controller diag-over-ACL frames (handle 0x0EDC, observed on hardware)
             * so bluetoothd never receives unsolicited Qualcomm debug ACL packets. */
            br->qca_vse_dropped++;
            if ((tb376fc_bt_diag_flags & 0x10u) != 0u) {
                tb376fc_bt_diag_flags &= ~0x10u;
                br->qca_diag_dump_rem = 8u;
            }
            if ((br->qca_vse_dropped <= 4u || br->qca_diag_dump_rem > 0u) && br->diag_log_budget > 0u) {
                if (br->qca_diag_dump_rem > 0u) br->qca_diag_dump_rem--;
                br->diag_log_budget--;
                BrStrBuf sb;
                sb_init(&sb);
                sb_puts(&sb, "[tb376fc-bt][hci-rx] drop QCA Diag ACL #");
                sb_putu32(&sb, (uint32_t)br->qca_vse_dropped);
                sb_puts(&sb, " hdl=0x");
                sb_puthex(&sb, br_rd_le16(pkt + 1u), 4u);
                sb_puts(&sb, " len=");
                sb_putu32(&sb, len);
                sb_puts(&sb, " d=");
                for (uint32_t j = 5u; j < len && j < 25u; ++j) {
                    sb_puthex(&sb, pkt[j], 2u);
                }
                br_emit_log(br, sb.buf);
            }
            return 0u;
        }
        br->acl_rx_pkts++;
        br->acl_rx_bytes += (uint64_t)len;
        finish_le_establishing(br, br_rd_le16(pkt + 1u));
        if (br->pen_snoop_enabled) {
            pen_snoop_feed_l2cap_att(br, pkt, len, 1);
        }
        const uint16_t rx_hf = br_rd_le16(pkt + 1u);
        const uint8_t rx_pb = (uint8_t)((rx_hf >> 12u) & 0x3u);
        const int rx_is_le = le_conn_contains(br, rx_hf & 0x0FFFu);
        if (!rx_is_le) {
            log_classic_a2dp_snoop(br, pkt, len, 1);
        }
        const int is_smp_rx = (rx_is_le && (rx_pb == 0u || rx_pb == 2u) &&
                               len >= 9u && br_rd_le16(pkt + 7u) == 0x0006u);
        if ((br->acl_rx_diag_cnt < 32u || is_smp_rx) && br->diag_log_budget > 0u) {
            const uint16_t hf = br_rd_le16(pkt + 1u);
            br->acl_rx_diag_cnt++;
            br->diag_log_budget--;
            BrStrBuf sb;
            sb_init(&sb);
            sb_puts(&sb, "[tb376fc-bt][diag] acl-rx hdl=0x");
            sb_puthex(&sb, hf & 0x0FFFu, 4u);
            sb_puts(&sb, " pb=");
            sb_putu32(&sb, (uint32_t)((hf >> 12u) & 0x3u));
            sb_puts(&sb, " len=");
            sb_putu32(&sb, len - 5u);
            if (len >= 9u) {
                sb_puts(&sb, " cid=0x");
                sb_puthex(&sb, br_rd_le16(pkt + 7u), 4u);
            }
            if (len >= 10u) {
                sb_puts(&sb, " b0=0x");
                sb_puthex(&sb, pkt[9], 2u);
            }
            if (is_smp_rx && len >= 11u) {
                sb_puts(&sb, " d=");
                for (uint32_t j = 10u; j < len && j < 18u; ++j) {
                    sb_puthex(&sb, pkt[j], 2u);
                }
            }
            br_emit_log(br, sb.buf);
        }
        /* Transparent SMP Legacy Just-Works c1/s1 bridge (Controller -> Host RX) */
        if (is_smp_rx && len >= 10u) {
            const uint16_t hf = br_rd_le16(pkt + 1u);
            const uint16_t rhdl = hf & 0x0FFFu;
            const uint8_t rpb = (uint8_t)((hf >> 12u) & 0x3u);
            Tb376fcBtSmpSlot *slot = smp_slot_find(br, rhdl);
            if (slot && slot->own_bridged && slot->role == 0u && rpb == 2u) {
                const uint16_t l2len = br_rd_le16(pkt + 5u);
                const uint8_t code = pkt[9];
                if (code == 0x02u && l2len == 7u && len >= 16u && slot->smp_state == 1u) {
                    /* Pairing Response: per BT Core Spec Vol 3 Part H 2.3.5.1, SC is used only
                     * when BOTH preq and pres set SC=1. Because we stripped SC/CT2/LinkKey from
                     * preq_air, a BLE 4.2/5.x mouse advertising its local SC=1 capability in
                     * pres_air runs Legacy Pairing on air; strip SC/CT2/LinkKey in pres_bt
                     * delivered to bluetoothd so bluetoothd also runs Legacy Pairing instead of
                     * sending 0x0C Public Key. Keep pres_air intact for air-side c1(). */
                    br_copy(slot->pres_air, pkt + 9u, 7u);
                    br_copy(slot->pres_bt, pkt + 9u, 7u);
                    slot->pres_bt[3] &= (uint8_t)(~0x28u);
                    slot->pres_bt[5] &= (uint8_t)(~0x08u);
                    slot->pres_bt[6] &= (uint8_t)(~0x08u);
                    br_copy(pkt + 9u, slot->pres_bt, 7u);
                    const int sc = (((slot->preq_air[3] & 0x08u) != 0u) && ((slot->pres_air[3] & 0x08u) != 0u));
                    const int oob = (slot->preq_air[2] != 0u && slot->pres_air[2] != 0u);
                    const int mitm = (((slot->preq_air[3] & 0x04u) != 0u) || ((slot->pres_air[3] & 0x04u) != 0u));
                    const int jw = (!sc && !oob && (!mitm || slot->pres_air[1] == 0x03u || slot->preq_air[1] == 0x03u));
                    slot->smp_non_jw = jw ? 0u : 1u;
                    slot->smp_state = jw ? 2u : 0u;
                    if (br->diag_log_budget > 0u) {
                        br->diag_log_budget--;
                        BrStrBuf sb;
                        sb_init(&sb);
                        sb_puts(&sb, "[tb376fc-bt][smp-br] rx 0x02 hdl=0x");
                        sb_puthex(&sb, rhdl, 4u);
                        sb_puts(&sb, " io=");
                        sb_putu32(&sb, slot->pres_air[1]);
                        sb_puts(&sb, " auth=0x");
                        sb_puthex(&sb, slot->pres_air[3], 2u);
                        sb_puts(&sb, "->0x");
                        sb_puthex(&sb, slot->pres_bt[3], 2u);
                        sb_puts(&sb, " jw=");
                        sb_putu32(&sb, (uint32_t)jw);
                        br_emit_log(br, sb.buf);
                    }
                } else if (code == 0x03u && l2len == 17u && len >= 26u && slot->smp_state == 3u) {
                    /* Peripheral Confirm: hold until Srand arrives, immediately send Mrand_air to air! */
                    br_copy(slot->sconfirm_air, pkt + 10u, 16u);
                    if (smp_push_uart_acl_cid6(br, rhdl, 0x04u, slot->mrand_air)) {
                        slot->swallow_nocp++;
                        slot->smp_state = 4u;
                        if (br->diag_log_budget > 0u) {
                            br->diag_log_budget--;
                            BrStrBuf sb;
                            sb_init(&sb);
                            sb_puts(&sb, "[tb376fc-bt][smp-br] rx 0x03 held -> injected TX 0x04 Mrand_air hdl=0x");
                            sb_puthex(&sb, rhdl, 4u);
                            br_emit_log(br, sb.buf);
                        }
                        return 0u;
                    }
                    slot->smp_state = 0u;
                } else if (code == 0x04u && l2len == 17u && len >= 26u && slot->smp_state == 4u) {
                    /* Peripheral Random: verify Sconfirm_air, compute Sconfirm_bt (iat=1 RPA), deliver Sconfirm_bt! */
                    static const uint8_t kZero16[16] = {0};
                    uint8_t expect_air[16], sconfirm_bt[16];
                    br_copy(slot->srand_air, pkt + 10u, 16u);
                    tb376fc_bt_smp_c1(kZero16, slot->srand_air, slot->preq_air, slot->pres_air,
                                      0u, br->local_bd_addr, slot->peer_addr_type, slot->peer_addr,
                                      expect_air);
                    int match = 1;
                    for (unsigned j = 0u; j < 16u; ++j) {
                        if (expect_air[j] != slot->sconfirm_air[j]) { match = 0; break; }
                    }
                    if (match) {
                        tb376fc_bt_smp_c1(kZero16, slot->srand_air, slot->preq_bt, slot->pres_bt,
                                          slot->bt_iat, slot->bt_ia, slot->peer_addr_type, slot->peer_addr,
                                          sconfirm_bt);
                    } else {
                        br_copy(sconfirm_bt, slot->sconfirm_air, 16u);
                    }
                    slot->smp_state = 5u;
                    const uint32_t pushed = smp_push_host_acl_cid6(br, rhdl, 0x03u, sconfirm_bt);
                    if (br->diag_log_budget > 0u) {
                        br->diag_log_budget--;
                        BrStrBuf sb;
                        sb_init(&sb);
                        sb_puts(&sb, "[tb376fc-bt][smp-br] rx 0x04 Srand match=");
                        sb_putu32(&sb, (uint32_t)match);
                        sb_puts(&sb, " -> delivered Sconfirm_bt hdl=0x");
                        sb_puthex(&sb, rhdl, 4u);
                        br_emit_log(br, sb.buf);
                    }
                    return pushed;
                } else if (code == 0x05u) {
                    if (len >= 11u) {
                        smp_note_pairing_failed(br, slot, pkt[10], 1);
                    }
                    slot->smp_state = 0u;
                    slot->smp_non_jw = 0u;
                }
            }
        }
    } else if (len >= 3u && pkt[0] == TB376FC_BT_BRIDGE_H4_EVT && pkt[1] == HCI_EVT_VENDOR_SPECIFIC) {
        /* Drop Qualcomm WCN7750 vendor-specific debug/diag events (0xFF) so Apple bluetoothd
         * never misinterprets them as Broadcom/Apple controller crash or core-dump VSEs!
         * Still log every distinct subcode (once) and any crash/SSR or SCO-window VSE (capped). */
        br->qca_vse_dropped++;
        const uint8_t sub = (len >= 4u) ? pkt[3] : 0u;
        int is_new_sub = 1;
        for (uint8_t k = 0u; k < br->vse_seen_sub_cnt && k < 16u; ++k) {
            if (br->vse_seen_subs[k] == sub) { is_new_sub = 0; break; }
        }
        if (is_new_sub && br->vse_seen_sub_cnt < 16u) {
            br->vse_seen_subs[br->vse_seen_sub_cnt++] = sub;
        }
        const int is_crash_sub = (sub == 0x02u || sub == 0x08u || sub == 0x0Bu || sub == 0x0Fu);
        const int log_sco_vse = ((br->sco_active_count > 0u || is_crash_sub) && br->vse_sco_diag_cnt < 12u);
        if (br->qca_vse_dropped <= 6u || is_new_sub || log_sco_vse) {
            if (log_sco_vse) br->vse_sco_diag_cnt++;
            BrStrBuf sb;
            sb_init(&sb);
            sb_puts(&sb, "[tb376fc-bt][hci-rx] drop QCA VSE 0xFF #");
            sb_putu32(&sb, (uint32_t)br->qca_vse_dropped);
            sb_puts(&sb, " sub=0x");
            sb_puthex(&sb, sub, 2u);
            sb_puts(&sb, " len=");
            sb_putu32(&sb, len);
            if (len >= 5u && (is_new_sub || log_sco_vse)) {
                sb_puts(&sb, " d=");
                for (uint32_t j = 4u; j < len && j < 16u; ++j) {
                    sb_puthex(&sb, pkt[j], 2u);
                }
            }
            br_emit_log(br, sb.buf);
        }
        return 0u;
    }
    if (len >= 7u && pkt[0] == TB376FC_BT_BRIDGE_H4_EVT && pkt[1] == HCI_EVT_CMD_COMPLETE) {
        uint16_t op = br_rd_le16(pkt + 4u);
        const uint8_t st = pkt[6];
        if (op != 0x0000u) {
            br->uart_rx_cmd_evt_pkts++;
        }

        if (op == HCI_OP_READ_LOCAL_SUP_CMDS && st == 0x00u && len >= 71u) {
            /* Advertise HCI_Write_Default_Erroneous_Data_Reporting (0x0C5B: Octet 18 Bit 3)
             * required unconditionally by 24A446 bluetoothd @ 0x329ec8 (desc[124] sup=0x1208). */
            pkt[7u + 18u] |= 0x08u;
            if (!br->logged_1002) {
                br->logged_1002 = 1u;
                const uint8_t o29 = pkt[7u + 29u];
                BrStrBuf sb;
                sb_init(&sb);
                sb_puts(&sb, "[tb376fc-bt] 0x1002 o29=0x");
                sb_puthex(&sb, o29, 2u);
                sb_puts(&sb, " (043d=");
                sb_putu32(&sb, (o29 >> 3u) & 1u);
                sb_puts(&sb, " 043e=");
                sb_putu32(&sb, (o29 >> 4u) & 1u);
                sb_puts(&sb, ") sco=");
                sb_putu32(&sb, br->sco_hci_enabled);
                sb_puts(&sb, " pen=");
                sb_putu32(&sb, br->pen_snoop_enabled);
                br_emit_log(br, sb.buf);
            }
        }
        if (op == HCI_OP_READ_BUFFER_SIZE && st == 0x00u && len >= 14u) {
            const uint8_t raw_sco_len = pkt[9];
            const uint16_t raw_sco_num = br_rd_le16(pkt + 12u);
            br->sco_ctrl_pkt_len = raw_sco_len;
            br->sco_ctrl_num_bufs = raw_sco_num;
            if ((tb376fc_bt_diag_flags & 0x0100u) != 0u && raw_sco_len > 60u) {
                /* Optional A/B clamp (bflags 0x0100); default preserves native 240B for 16 kHz Linear PCM. */
                pkt[9] = 60u;
            }
            if (!br->logged_1005) {
                br->logged_1005 = 1u;
                BrStrBuf sb;
                sb_init(&sb);
                sb_puts(&sb, "[tb376fc-bt] 0x1005 acl=");
                sb_putu32(&sb, br_rd_le16(pkt + 7u));
                sb_puts(&sb, "x");
                sb_putu32(&sb, br_rd_le16(pkt + 10u));
                sb_puts(&sb, " sco=");
                sb_putu32(&sb, raw_sco_len);
                if (pkt[9] != raw_sco_len) {
                    sb_puts(&sb, "->");
                    sb_putu32(&sb, pkt[9]);
                }
                sb_puts(&sb, "x");
                sb_putu32(&sb, raw_sco_num);
                br_emit_log(br, sb.buf);
            }
        }
        if (op == HCI_OP_LE_READ_BUFFER_SIZE_V1 && br->swallow_le_buf_v1_cc > 0u) {
            br->swallow_le_buf_v1_cc--;
            return 0u;
        }
        if (op == HCI_OP_READ_BD_ADDR && st == 0x00u && len >= 13u) {
            br_copy(br->local_bd_addr, pkt + 7u, 6u);
        }
        if (op == HCI_OP_LE_SET_RANDOM_ADDR && br->swallow_random_addr_cc > 0u) {
            br->swallow_random_addr_cc--;
            return 0u;
        }
        if (op == HCI_OP_LE_SET_RANDOM_ADDR && st == 0x0Cu && (tb376fc_bt_diag_flags & 0x01u) == 0u) {
            /* While 0x2043 uses Public BD_ADDR + SMP bridge, mask periodic RPA rotation 0x0C
             * (Command Disallowed while scanning/initiating) -> 0x00 so bluetoothd stays synced. */
            pkt[6] = 0x00u;
        }
        if (op == HCI_OP_LE_SET_ADV_SET_RAND_ADDR && br->swallow_ext_adv_rand_addr_cc > 0u) {
            br->swallow_ext_adv_rand_addr_cc--;
            return 0u;
        }
        if (op == HCI_OP_LE_SET_EXT_ADV_PARAMS) {
            const uint16_t hdl = cc_map_pop(br->ext_adv_create_q,
                                            &br->ext_adv_create_head,
                                            &br->ext_adv_create_count);
            if (st == 0x00u && hdl < TB376FC_BT_BRIDGE_MAX_ADV_HDLS) {
                br->ext_adv_created_mask |= (uint16_t)(1u << hdl);
                replay_pending_adv_rand_addr(br, (uint8_t)hdl);
            }
        } else if (op == HCI_OP_LE_ADD_DEV_TO_FAL) {
            uint8_t mapped_subop = 0u;
            const uint16_t mapped = fal_map_pop(br, &mapped_subop);
            if (mapped != 0u) {
                op = mapped;
                if (op == BCM_OP_LE_META_VSC) {
                    /* Echo subopcode byte after status so _BCM_SubOpcodeChecker (0x60958)
                     * matches the exact 0xFCE9 subopcode even when multiple 0xFCE9 cmds pipeline! */
                    uint8_t cc8[8];
                    cc8[0] = TB376FC_BT_BRIDGE_H4_EVT;
                    cc8[1] = HCI_EVT_CMD_COMPLETE;
                    cc8[2] = 5u;
                    cc8[3] = pkt[3]; /* Num_HCI_Command_Packets */
                    br_wr_le16(cc8 + 4u, op);
                    cc8[6] = st;
                    cc8[7] = mapped_subop;
                    if (st != 0x00u) {
                        br->hci_err_evts++;
                        if (br->diag_log_budget > 0u &&
                            should_log_err_tuple(br, ((uint32_t)op << 8u) | (uint32_t)st)) {
                            br->diag_log_budget--;
                            BrStrBuf sb;
                            sb_init(&sb);
                            sb_puts(&sb, "[tb376fc-bt][diag] CC-ERR op=0x");
                            sb_puthex(&sb, op, 4u);
                            sb_puts(&sb, " sub=0x");
                            sb_puthex(&sb, mapped_subop, 2u);
                            sb_puts(&sb, " st=0x");
                            sb_puthex(&sb, st, 2u);
                            br_emit_log(br, sb.buf);
                        }
                    }
                    const uint32_t pushed = rb_push_all(&br->host_rx_q, cc8, sizeof(cc8));
                    if (pushed > 0u) br->host_rx_pkts++;
                    return pushed;
                }
                br_wr_le16(pkt + 4u, op);
            }
        } else if (op == HCI_OP_LE_EXT_CREATE_CONNECTION) {
            if (st != 0x00u) {
                br->init_own_forced_public = 0u;
            }
            const uint16_t mapped = cc_map_pop(br->map_le_create_conn_q,
                                               &br->map_le_create_conn_head,
                                               &br->map_le_create_conn_count);
            if (mapped == TB376FC_BT_MAP_SWALLOW) {
                if (st != 0x00u) {
                    /* Host already received a synthetic CS(status=0x00) when 0x2043 was deferred;
                     * synthesize an LE [Enhanced] Connection Complete error so bluetoothd does
                     * not hang waiting for a connection complete event that will never arrive. */
                    br->hci_err_evts++;
                    if ((br->le_event_mask & (1ull << 9u)) != 0ull) {
                        uint8_t ev[34];
                        br_zero(ev, sizeof(ev));
                        ev[0] = TB376FC_BT_BRIDGE_H4_EVT;
                        ev[1] = HCI_EVT_LE_META;
                        ev[2] = 31u;
                        ev[3] = HCI_LE_SUBEVT_ENH_CONN_COMPLETE;
                        ev[4] = st;
                        const uint32_t ep = rb_push_all(&br->host_rx_q, ev, sizeof(ev));
                        if (ep > 0u) br->host_rx_pkts++;
                        return ep;
                    } else {
                        uint8_t ev[22];
                        br_zero(ev, sizeof(ev));
                        ev[0] = TB376FC_BT_BRIDGE_H4_EVT;
                        ev[1] = HCI_EVT_LE_META;
                        ev[2] = 19u;
                        ev[3] = HCI_LE_SUBEVT_CONN_COMPLETE;
                        ev[4] = st;
                        const uint32_t ep = rb_push_all(&br->host_rx_q, ev, sizeof(ev));
                        if (ep > 0u) br->host_rx_pkts++;
                        return ep;
                    }
                }
                return 0u;
            }
            if (mapped != 0u) {
                op = mapped;
                br_wr_le16(pkt + 4u, op);
            }
        } else if (op == HCI_OP_CREATE_CONNECTION) {
            const uint16_t mapped = cc_map_pop(br->map_classic_create_conn_q,
                                               &br->map_classic_create_conn_head,
                                               &br->map_classic_create_conn_count);
            if (mapped != 0u) {
                op = mapped;
                br_wr_le16(pkt + 4u, op);
            }
        } else if (op == HCI_OP_LE_SET_EXT_SCAN_PARAMS) {
            if (br->swallow_ext_scan_params_cc > 0u) {
                br->swallow_ext_scan_params_cc--;
                return 0u;
            }
            const uint16_t mapped = cc_map_pop(br->map_ext_scan_params_q,
                                               &br->map_ext_scan_params_head,
                                               &br->map_ext_scan_params_count);
            if (mapped == TB376FC_BT_MAP_SWALLOW) {
                return 0u;
            }
            if (mapped != 0u) {
                op = mapped;
                br_wr_le16(pkt + 4u, op);
            }
        } else if (op == HCI_OP_LE_SET_EXT_SCAN_ENABLE) {
            const uint16_t mapped = cc_map_pop(br->map_ext_scan_enable_q,
                                               &br->map_ext_scan_enable_head,
                                               &br->map_ext_scan_enable_count);
            if (mapped == TB376FC_BT_MAP_SWALLOW) {
                return 0u;
            }
            if (mapped != 0u) {
                op = mapped;
                br_wr_le16(pkt + 4u, op);
                if (op == BCM_OP_OLYMPIC_LE_SET_SCAN_ENABLE &&
                    br->le_scan_active == 0u && pkt[6] == 0x0Cu) {
                    /* Redundant stop-scan on WCN7750: never fail bluetoothd leScanStop */
                    pkt[6] = 0x00u;
                }
            }
        }

        const uint8_t final_st = pkt[6];
        if (final_st != 0x00u) {
            br->hci_err_evts++;
            if (br->diag_log_budget > 0u &&
                should_log_err_tuple(br, ((uint32_t)op << 8u) | (uint32_t)final_st)) {
                br->diag_log_budget--;
                BrStrBuf sb;
                sb_init(&sb);
                sb_puts(&sb, "[tb376fc-bt][diag] CC-ERR op=0x");
                sb_puthex(&sb, op, 4u);
                sb_puts(&sb, " st=0x");
                sb_puthex(&sb, final_st, 2u);
                sb_puts(&sb, " len=");
                sb_putu32(&sb, len);
                br_emit_log(br, sb.buf);
            }
        }
        const int routine_scan_cc = (final_st == 0x00u &&
                                     (op == BCM_OP_OLYMPIC_LE_SET_SCAN_PARAMS ||
                                      op == BCM_OP_OLYMPIC_LE_SET_SCAN_ENABLE) &&
                                     br->olympic_scan_log_budget == 0u);
        if (!routine_scan_cc && br->evt_log_budget > 0u) {
            br->evt_log_budget--;
            BrStrBuf sb;
            sb_init(&sb);
            sb_puts(&sb, "[tb376fc-bt][hci-rx] CC op=0x");
            sb_puthex(&sb, op, 4u);
            sb_puts(&sb, " st=0x");
            sb_puthex(&sb, final_st, 2u);
            sb_puts(&sb, " len=");
            sb_putu32(&sb, len);
            if (op == HCI_OP_LE_READ_BUFFER_SIZE_V2 || op == HCI_OP_READ_BUFFER_SIZE || op == 0x2003u) {
                sb_puts(&sb, " d=");
                for (uint32_t j = 7u; j < len && j < 17u; ++j) {
                    sb_puthex(&sb, pkt[j], 2u);
                }
            }
            br_emit_log(br, sb.buf);
        } else if (br->diag_log_budget > 0u && is_pairing_or_conn_cmd(op)) {
            br->diag_log_budget--;
            BrStrBuf sb;
            sb_init(&sb);
            sb_puts(&sb, "[tb376fc-bt][diag] CC op=0x");
            sb_puthex(&sb, op, 4u);
            sb_puts(&sb, " st=0x");
            sb_puthex(&sb, final_st, 2u);
            if (op == HCI_OP_READ_ENC_KEY_SIZE && len >= 10u) {
                sb_puts(&sb, " hdl=0x");
                sb_puthex(&sb, br_rd_le16(pkt + 7u), 4u);
                sb_puts(&sb, " ksz=");
                sb_putu32(&sb, pkt[9]);
            }
            br_emit_log(br, sb.buf);
        }
    } else if (len >= 7u && pkt[0] == TB376FC_BT_BRIDGE_H4_EVT && pkt[1] == HCI_EVT_CMD_STATUS) {
        const uint8_t st = pkt[3];
        const uint8_t ncmd = pkt[4];
        uint16_t op = br_rd_le16(pkt + 5u);
        if (op != 0x0000u) {
            br->uart_rx_cmd_evt_pkts++;
        }
        if (op == HCI_OP_REJECT_SYNC_CONN && br->swallow_reject_sco_cs > 0u) {
            br->swallow_reject_sco_cs--;
            return 0u;
        }
        if (op == HCI_OP_LE_SET_PHY && br->swallow_set_phy_cs > 0u) {
            br->swallow_set_phy_cs--;
            return 0u;
        }
        if (op == HCI_OP_DISCONNECT && st != 0x00u &&
            br->sco_cts_tripped != 0u && br->sco_active_count == 0u && br->sco_cts_aborted_count > 0u) {
            /* BT-HFP-02: Controller rejected our injected 0x0406 (e.g. 0x02 Unknown Conn ID because
             * peer already tore down SCO). Controller UART is alive & link gone -> bounded recovery. */
            br->sco_cts_aborted_count--;
            if (br->sco_cts_aborted_count == 0u) {
                (void)sco_cts_try_recover_internal(br, "disc-cs-err");
            }
        }
        if (op == HCI_OP_ENH_SETUP_SYNC_CONN || op == HCI_OP_ENH_ACCEPT_SYNC_CONN) {
            if (st != 0x00u) {
                br->sco_pending_sw_msbc = 0u;
                br->sco_pending_cvsd_pcm = 0u;
            }
            const uint16_t mapped = cc_map_pop(br->map_sync_conn_q,
                                               &br->map_sync_conn_head,
                                               &br->map_sync_conn_count);
            if (mapped == TB376FC_BT_MAP_SWALLOW) {
                return 0u;
            }
            if (mapped != 0u) {
                op = mapped;
                br_wr_le16(pkt + 5u, op);
            }
        } else if (op == HCI_OP_LE_EXT_CREATE_CONNECTION) {
            if (st != 0x00u) {
                br->init_own_forced_public = 0u;
            }
            const uint16_t mapped = cc_map_pop(br->map_le_create_conn_q,
                                               &br->map_le_create_conn_head,
                                               &br->map_le_create_conn_count);
            if (mapped == TB376FC_BT_MAP_SWALLOW) {
                if (st != 0x00u) {
                    /* Host already received a synthetic CS(status=0x00) when 0x2043 was deferred;
                     * synthesize an LE [Enhanced] Connection Complete error so bluetoothd does
                     * not hang waiting for a connection complete event that will never arrive. */
                    br->hci_err_evts++;
                    if ((br->le_event_mask & (1ull << 9u)) != 0ull) {
                        uint8_t ev[34];
                        br_zero(ev, sizeof(ev));
                        ev[0] = TB376FC_BT_BRIDGE_H4_EVT;
                        ev[1] = HCI_EVT_LE_META;
                        ev[2] = 31u;
                        ev[3] = HCI_LE_SUBEVT_ENH_CONN_COMPLETE;
                        ev[4] = st;
                        const uint32_t ep = rb_push_all(&br->host_rx_q, ev, sizeof(ev));
                        if (ep > 0u) br->host_rx_pkts++;
                        return ep;
                    } else {
                        uint8_t ev[22];
                        br_zero(ev, sizeof(ev));
                        ev[0] = TB376FC_BT_BRIDGE_H4_EVT;
                        ev[1] = HCI_EVT_LE_META;
                        ev[2] = 19u;
                        ev[3] = HCI_LE_SUBEVT_CONN_COMPLETE;
                        ev[4] = st;
                        const uint32_t ep = rb_push_all(&br->host_rx_q, ev, sizeof(ev));
                        if (ep > 0u) br->host_rx_pkts++;
                        return ep;
                    }
                }
                return 0u;
            }
            if (mapped != 0u) {
                op = mapped;
                br_wr_le16(pkt + 5u, op);
            }
        } else if (op == HCI_OP_CREATE_CONNECTION) {
            const uint16_t mapped = cc_map_pop(br->map_classic_create_conn_q,
                                               &br->map_classic_create_conn_head,
                                               &br->map_classic_create_conn_count);
            if (mapped == BCM_OP_HRB_CREATE_CONNECTION) {
                /* CRITICAL 24A446 bluetoothd fix (verified @ 0x648b8 desc[279] & 0x683c & 0x131edc):
                 * _BCM_HRBCreateConnection (0xFE56) expects 0x0E Command Complete, NOT 0x0F Command Status!
                 * Sending 0x0F(st=0x00) for 0xFE56 causes _handle_CommandStatus to overwrite st=0x00 with
                 * 0x301 (OI_HCI_UNEXPECTED_EVENT_ERROR)! Convert 0x0F(0x0405) -> 0x0E(0xFE56) cleanly! */
                uint8_t cc[7];
                cc[0] = TB376FC_BT_BRIDGE_H4_EVT;
                cc[1] = HCI_EVT_CMD_COMPLETE;
                cc[2] = 4u;
                cc[3] = ncmd;
                br_wr_le16(cc + 4u, BCM_OP_HRB_CREATE_CONNECTION);
                cc[6] = st;
                if (st != 0x00u) br->hci_err_evts++;
                if (br->diag_log_budget > 0u) {
                    br->diag_log_budget--;
                    BrStrBuf sb;
                    sb_init(&sb);
                    sb_puts(&sb, "[tb376fc-bt][diag] CS(0x0405)->CC(0xfe56) st=0x");
                    sb_puthex(&sb, st, 2u);
                    br_emit_log(br, sb.buf);
                }
                const uint32_t pushed = rb_push_all(&br->host_rx_q, cc, sizeof(cc));
                if (pushed > 0u) br->host_rx_pkts++;
                return pushed;
            }
            if (mapped != 0u) {
                op = mapped;
                br_wr_le16(pkt + 5u, op);
            }
        }
        if (st != 0x00u) {
            br->hci_err_evts++;
            if (br->diag_log_budget > 0u &&
                should_log_err_tuple(br, 0x80000000u | ((uint32_t)op << 8u) | (uint32_t)st)) {
                br->diag_log_budget--;
                BrStrBuf sb;
                sb_init(&sb);
                sb_puts(&sb, "[tb376fc-bt][diag] CS-ERR op=0x");
                sb_puthex(&sb, op, 4u);
                sb_puts(&sb, " st=0x");
                sb_puthex(&sb, st, 2u);
                br_emit_log(br, sb.buf);
            }
        }
        if (br->evt_log_budget > 0u) {
            br->evt_log_budget--;
            BrStrBuf sb;
            sb_init(&sb);
            sb_puts(&sb, "[tb376fc-bt][hci-rx] CS op=0x");
            sb_puthex(&sb, op, 4u);
            sb_puts(&sb, " st=0x");
            sb_puthex(&sb, st, 2u);
            br_emit_log(br, sb.buf);
        } else if (br->diag_log_budget > 0u && (is_pairing_or_conn_cmd(op) || op == BCM_OP_HRB_CREATE_CONNECTION)) {
            br->diag_log_budget--;
            BrStrBuf sb;
            sb_init(&sb);
            sb_puts(&sb, "[tb376fc-bt][diag] CS op=0x");
            sb_puthex(&sb, op, 4u);
            sb_puts(&sb, " st=0x");
            sb_puthex(&sb, st, 2u);
            br_emit_log(br, sb.buf);
        }
    } else if (len >= 4u && pkt[0] == TB376FC_BT_BRIDGE_H4_EVT && pkt[1] == HCI_EVT_HARDWARE_ERROR) {
        /* Always log Hardware_Error code byte (never gated by budget!) */
        br->hci_err_evts++;
        BrStrBuf sb;
        sb_init(&sb);
        sb_puts(&sb, "[tb376fc-bt][hci-rx] HW-ERROR code=0x");
        sb_puthex(&sb, pkt[3], 2u);
        sb_puts(&sb, " len=");
        sb_putu32(&sb, len);
        sb_puts(&sb, " sco=");
        sb_putu32(&sb, br->sco_active_count);
        sb_puts(&sb, " inf=");
        sb_putu32(&sb, br->sco_air_in_flight);
        br_emit_log(br, sb.buf);
    } else if (len >= 4u && pkt[0] == TB376FC_BT_BRIDGE_H4_EVT && pkt[1] == HCI_EVT_DATA_BUF_OVERFLOW) {
        br->hci_err_evts++;
        BrStrBuf sb;
        sb_init(&sb);
        sb_puts(&sb, "[tb376fc-bt][hci-rx] BUF-OVERFLOW lt=");
        sb_putu32(&sb, pkt[3]);
        br_emit_log(br, sb.buf);
    } else if (len >= 4u && pkt[0] == TB376FC_BT_BRIDGE_H4_EVT && pkt[1] == HCI_EVT_NUM_COMPLETED_PKTS) {
        br->num_comp_evts++;
        /* Exact BT 5.4 Vol 4 Part E 7.7.19 multi-handle NOCP accounting for SMP bridge + SCO pacing */
        const uint8_t nh = pkt[3];
        if (nh > 0u && len >= (4u + ((uint32_t)nh * 4u))) {
            int need_rewrite = 0;
            for (uint8_t k = 0u; k < nh; ++k) {
                const uint16_t h = br_rd_le16(pkt + 4u + ((uint32_t)k * 2u)) & 0x0FFFu;
                const uint16_t c = br_rd_le16(pkt + 4u + ((uint32_t)nh * 2u) + ((uint32_t)k * 2u));
                Tb376fcBtSmpSlot *slot = smp_slot_find(br, h);
                if (slot && slot->swallow_nocp > 0u) {
                    need_rewrite = 1;
                }
                const int sidx = sco_hdl_find(br, h);
                if (sidx >= 0) {
                    const int was_bypassed = (!br->sco_nocp_seen && br->sco_rx_diag_cnt >= 6u);
                    br->sco_nocp_seen = 1u;
                    if (was_bypassed) {
                        const uint16_t max_bufs = sco_max_ctrl_bufs(br);
                        if (br->sco_air_in_flight > max_bufs) {
                            /* Re-sync in-flight count when a delayed SCO NOCP re-engages the
                             * credit gate after auto-bypass, preventing permanent TX stall. */
                            br->sco_air_in_flight = max_bufs;
                        }
                    }
                    if (c >= br->sco_air_in_flight) br->sco_air_in_flight = 0u;
                    else br->sco_air_in_flight = (uint16_t)(br->sco_air_in_flight - c);
                    if (br->sco_nocp_diag_cnt < 12u && br->diag_log_budget > 0u) {
                        br->sco_nocp_diag_cnt++;
                        br->diag_log_budget--;
                        BrStrBuf sb;
                        sb_init(&sb);
                        sb_puts(&sb, "[tb376fc-bt] sco-nocp hdl=0x");
                        sb_puthex(&sb, h, 4u);
                        sb_puts(&sb, " n=");
                        sb_putu32(&sb, c);
                        sb_puts(&sb, " inf=");
                        sb_putu32(&sb, br->sco_air_in_flight);
                        sb_puts(&sb, " stg=");
                        sb_putu32(&sb, br->sco_stage_q.count);
                        br_emit_log(br, sb.buf);
                    }
                    sco_flush_staged(br);
                    if (br->sco_last_host_plen > 0u || br->sco_host_plen_count > 0u) {
                        need_rewrite = 1;
                    } else {
                        if (c >= br->sco_host_in_flight) br->sco_host_in_flight = 0u;
                        else br->sco_host_in_flight = (uint16_t)(br->sco_host_in_flight - c);
                    }
                }
            }
            if (need_rewrite) {
                uint16_t out_h[64], out_c[64];
                uint8_t out_n = 0u;
                for (uint8_t k = 0u; k < nh && k < 64u; ++k) {
                    const uint16_t h = br_rd_le16(pkt + 4u + ((uint32_t)k * 2u));
                    uint16_t c = br_rd_le16(pkt + 4u + ((uint32_t)nh * 2u) + ((uint32_t)k * 2u));
                    const uint16_t h12 = h & 0x0FFFu;
                    Tb376fcBtSmpSlot *slot = smp_slot_find(br, h12);
                    if (slot && slot->swallow_nocp > 0u && c > 0u) {
                        const uint16_t take = (c < slot->swallow_nocp) ? c : (uint16_t)slot->swallow_nocp;
                        c = (uint16_t)(c - take);
                        slot->swallow_nocp = (uint8_t)(slot->swallow_nocp - take);
                    }
                    const int sidx = sco_hdl_find(br, h12);
                    if (sidx >= 0 && (br->sco_last_host_plen > 0u || br->sco_host_plen_count > 0u) && c > 0u) {
                        const uint16_t msbc_air = (br->sco_tx_air_len[sidx] > 0u &&
                                                   br->sco_tx_air_len[sidx] < TB376FC_BT_MSBC_H2_PKT_BYTES)
                                                  ? br->sco_tx_air_len[sidx]
                                                  : (uint16_t)TB376FC_BT_MSBC_H2_PKT_BYTES;
                        const uint16_t host_bytes_per_air = br->sco_sw_msbc[sidx]
                            ? (uint16_t)(msbc_air * 4u)
                            : (br->sco_cvsd_pcm[sidx]
                               ? ((br->sco_tx_host_len[sidx] >= 2u) ? br->sco_tx_host_len[sidx] : 120u)
                               : br->sco_tx_air_len[sidx]);
                        br->sco_reseg_host_bytes += (uint32_t)c * (uint32_t)host_bytes_per_air;
                        uint16_t hc = 0u;
                        if (br->sco_host_plen_count > 0u) {
                            while (br->sco_host_plen_count > 0u) {
                                const uint8_t front = sco_host_plen_peek(br);
                                if (front == 0u || br->sco_reseg_host_bytes < (uint32_t)front) break;
                                br->sco_reseg_host_bytes -= (uint32_t)front;
                                (void)sco_host_plen_pop(br);
                                hc++;
                            }
                        } else if (br->sco_last_host_plen > 0u) {
                            hc = (uint16_t)(br->sco_reseg_host_bytes / (uint32_t)br->sco_last_host_plen);
                            br->sco_reseg_host_bytes %= (uint32_t)br->sco_last_host_plen;
                        }
                        if (hc == 0u && br->sco_air_in_flight == 0u && br->sco_stage_q.count == 0u &&
                            br->sco_host_in_flight > 0u) {
                            hc = br->sco_host_in_flight;
                            br->sco_reseg_host_bytes = 0u;
                            br->sco_host_plen_head = 0u;
                            br->sco_host_plen_count = 0u;
                        }
                        if (hc > br->sco_host_in_flight) hc = br->sco_host_in_flight;
                        br->sco_host_in_flight = (uint16_t)(br->sco_host_in_flight - hc);
                        if (br->sco_air_in_flight == 0u && br->sco_stage_q.count == 0u &&
                            br->sco_host_in_flight == 0u && br->sco_host_plen_count == 0u) {
                            br->sco_reseg_host_bytes = 0u;
                        }
                        c = hc;
                    }
                    if (c > 0u) {
                        out_h[out_n] = h;
                        out_c[out_n] = c;
                        out_n++;
                    }
                }
                if (out_n == 0u) return 0u;
                pkt[2] = (uint8_t)(1u + ((uint32_t)out_n * 4u));
                pkt[3] = out_n;
                for (uint8_t k = 0u; k < out_n; ++k) {
                    br_wr_le16(pkt + 4u + ((uint32_t)k * 2u), out_h[k]);
                    br_wr_le16(pkt + 4u + ((uint32_t)out_n * 2u) + ((uint32_t)k * 2u), out_c[k]);
                }
                len = 4u + ((uint32_t)out_n * 4u);
            }
        }
        if (br->num_comp_diag_cnt < 8u && br->diag_log_budget > 0u && len >= 8u) {
            br->num_comp_diag_cnt++;
            br->diag_log_budget--;
            BrStrBuf sb;
            sb_init(&sb);
            sb_puts(&sb, "[tb376fc-bt][diag] num-comp hdl=0x");
            sb_puthex(&sb, br_rd_le16(pkt + 4u) & 0x0FFFu, 4u);
            sb_puts(&sb, " n=");
            sb_putu32(&sb, br_rd_le16(pkt + 6u));
            br_emit_log(br, sb.buf);
        }
    } else if (len >= 4u && pkt[0] == TB376FC_BT_BRIDGE_H4_EVT &&
               (pkt[1] == HCI_EVT_CONN_COMPLETE ||
                pkt[1] == HCI_EVT_CONN_REQUEST ||
                pkt[1] == HCI_EVT_DISCONN_COMPLETE ||
                pkt[1] == HCI_EVT_AUTH_COMPLETE ||
                pkt[1] == HCI_EVT_REMOTE_NAME_COMPLETE ||
                pkt[1] == HCI_EVT_ENCRYPTION_CHANGE ||
                pkt[1] == HCI_EVT_ENCRYPTION_CHANGE_V2 ||
                pkt[1] == HCI_EVT_READ_REMOTE_FEAT_COMP ||
                pkt[1] == HCI_EVT_READ_REMOTE_VER_COMP ||
                pkt[1] == HCI_EVT_ROLE_CHANGE ||
                pkt[1] == HCI_EVT_LINK_KEY_REQ ||
                pkt[1] == HCI_EVT_LINK_KEY_NOTIFY ||
                pkt[1] == HCI_EVT_READ_REMOTE_EXT_FEAT ||
                pkt[1] == HCI_EVT_SYNC_CONN_COMPLETE ||
                pkt[1] == HCI_EVT_SYNC_CONN_CHANGED ||
                pkt[1] == HCI_EVT_ENC_KEY_REFRESH ||
                (pkt[1] >= HCI_EVT_IO_CAP_REQ && pkt[1] <= HCI_EVT_SIMPLE_PAIRING_COMPLETE))) {
        br->pair_evts++;
        if (pkt[1] == HCI_EVT_CONN_COMPLETE && len >= 14u && pkt[3] == 0x00u) {
            if (pkt[12] == 0x01u) {
                classic_conn_add(br, br_rd_le16(pkt + 4u), pkt + 6u);
            }
            br->acl_tx_diag_cnt = 0u;
            br->acl_rx_diag_cnt = 0u;
            br->a2dp_tx_diag_cnt = 0u;
            br->avdtp_diag_cnt = 0u;
        }
        if (pkt[1] == HCI_EVT_SYNC_CONN_COMPLETE && len >= 19u) {
            const uint8_t sw_msbc = br->sco_pending_sw_msbc;
            const uint8_t cvsd_pcm = br->sco_pending_cvsd_pcm;
            br->sco_pending_sw_msbc = 0u;
            br->sco_pending_cvsd_pcm = 0u;
            if (pkt[3] == 0x00u) {
                const uint16_t shdl = br_rd_le16(pkt + 4u) & 0x0FFFu;
                const uint16_t rx_len = br_rd_le16(pkt + 15u);
                const uint16_t tx_len = br_rd_le16(pkt + 17u);
                const uint8_t air_mode = (len >= 20u) ? pkt[19] : 0xFFu;
                if (br->sco_cts_tripped != 0u) {
                    (void)sco_cts_try_recover_internal(br, "sco-up");
                }
                if (br->sco_active_count == 0u) {
                    sco_reset_runtime(br);
                }
                sco_hdl_add(br, shdl, tx_len, rx_len, sw_msbc, cvsd_pcm, pkt + 6u);
                const int sidx = sco_hdl_find(br, shdl);
                const uint16_t htx = (sidx >= 0) ? br->sco_tx_host_len[sidx] : tx_len;
                if (br->diag_log_budget > 0u) {
                    br->diag_log_budget--;
                    BrStrBuf sb;
                    sb_init(&sb);
                    sb_puts(&sb, "[tb376fc-bt] sco-up hdl=0x");
                    sb_puthex(&sb, shdl, 4u);
                    sb_puts(&sb, " lt=");
                    sb_putu32(&sb, pkt[12]);
                    sb_puts(&sb, " iv=");
                    sb_putu32(&sb, pkt[13]);
                    sb_puts(&sb, " rx=");
                    sb_putu32(&sb, rx_len);
                    sb_puts(&sb, " tx=");
                    sb_putu32(&sb, tx_len);
                    sb_puts(&sb, " am=");
                    sb_putu32(&sb, air_mode);
                    sb_puts(&sb, " msbc=");
                    sb_putu32(&sb, sw_msbc);
                    sb_puts(&sb, " cvsd=");
                    sb_putu32(&sb, cvsd_pcm);
                    sb_puts(&sb, " htx=");
                    sb_putu32(&sb, htx);
                    br_emit_log(br, sb.buf);
                }
            }
        }
        if (pkt[1] == HCI_EVT_SYNC_CONN_CHANGED && len >= 12u && pkt[3] == 0x00u) {
            const uint16_t shdl = br_rd_le16(pkt + 4u) & 0x0FFFu;
            const int sidx = sco_hdl_find(br, shdl);
            if (sidx >= 0) {
                const uint16_t rx_len = br_rd_le16(pkt + 8u);
                const uint16_t tx_len = br_rd_le16(pkt + 10u);
                sco_hdl_add(br, shdl, tx_len, rx_len, br->sco_sw_msbc[sidx], br->sco_cvsd_pcm[sidx], NULL);
                if (br->diag_log_budget > 0u) {
                    br->diag_log_budget--;
                    BrStrBuf sb;
                    sb_init(&sb);
                    sb_puts(&sb, "[tb376fc-bt] sco-chg hdl=0x");
                    sb_puthex(&sb, shdl, 4u);
                    sb_puts(&sb, " rx=");
                    sb_putu32(&sb, rx_len);
                    sb_puts(&sb, " tx=");
                    sb_putu32(&sb, tx_len);
                    sb_puts(&sb, " htx=");
                    sb_putu32(&sb, br->sco_tx_host_len[sidx]);
                    br_emit_log(br, sb.buf);
                }
            }
        }
        if (pkt[1] == HCI_EVT_DISCONN_COMPLETE && len >= 7u && pkt[3] == 0x00u) {
            const uint16_t dhdl = br_rd_le16(pkt + 4u) & 0x0FFFu;
            uint8_t disc_bd[6];
            br_zero(disc_bd, sizeof(disc_bd));
            le_conn_remove(br, dhdl);
            const int was_classic_acl = classic_conn_remove(br, dhdl, disc_bd);
            smp_slot_clear(br, dhdl);
            sco_hdl_remove(br, dhdl);
            if (was_classic_acl && br->sco_active_count > 0u) {
                /* Tear down any orphaned SCO/eSCO handle bound to the dropped Classic ACL link
                 * (or all remaining SCO handles once zero Classic ACL links remain) so S2Idle
                 * never pins at 1 kHz after an abrupt link supervision timeout. */
                if (bd_addr_is_nonzero(disc_bd)) {
                    uint8_t i = 0u;
                    while (i < br->sco_active_count) {
                        if (bd_addr_equal(br->sco_peer_bd[i], disc_bd)) {
                            sco_hdl_remove(br, br->sco_active_hdls[i]);
                        } else {
                            ++i;
                        }
                    }
                }
                if (br->classic_conn_count == 0u && br->sco_active_count > 0u) {
                    while (br->sco_active_count > 0u) {
                        sco_hdl_remove(br, br->sco_active_hdls[0]);
                    }
                }
            }
            const int was_aborted_sco = sco_cts_aborted_remove(br, dhdl);
            if (br->sco_cts_tripped != 0u && br->sco_active_count == 0u &&
                ((was_aborted_sco && br->sco_cts_aborted_count == 0u) || was_classic_acl)) {
                (void)sco_cts_try_recover_internal(br, was_aborted_sco ? "sco-disc" : "acl-disc");
            }
            pen_slot_clear(br, dhdl);
            finish_le_establishing(br, dhdl);
            if (pkt[6] == 0x3Eu && br->qca_diag_dump_triggers < 2u) {
                br->qca_diag_dump_triggers++;
                br->qca_diag_dump_rem = 6u;
            }
        } else if (pkt[1] == HCI_EVT_READ_REMOTE_VER_COMP && len >= 6u) {
            finish_le_establishing(br, br_rd_le16(pkt + 4u));
        } else if (((pkt[1] == HCI_EVT_ENCRYPTION_CHANGE && len >= 7u) ||
                    (pkt[1] == HCI_EVT_ENCRYPTION_CHANGE_V2 && len >= 8u)) &&
                   pkt[3] == 0x00u && pkt[6] != 0x00u) {
            pen_slot_on_encrypt(br, br_rd_le16(pkt + 4u));
        }
        if (br->diag_log_budget > 0u) {
            br->diag_log_budget--;
            BrStrBuf sb;
            sb_init(&sb);
            sb_puts(&sb, "[tb376fc-bt][diag] evt=0x");
            sb_puthex(&sb, pkt[1], 2u);
            if (pkt[1] == HCI_EVT_CONN_COMPLETE && len >= 14u) {
                sb_puts(&sb, " st=0x");
                sb_puthex(&sb, pkt[3], 2u);
                sb_puts(&sb, " hdl=0x");
                sb_puthex(&sb, br_rd_le16(pkt + 4u), 4u);
                sb_puts(&sb, " lt=");
                sb_putu32(&sb, pkt[12]);
                sb_puts(&sb, " enc=");
                sb_putu32(&sb, pkt[13]);
            } else if (pkt[1] == HCI_EVT_DISCONN_COMPLETE && len >= 7u) {
                const uint16_t dhdl = br_rd_le16(pkt + 4u) & 0x0FFFu;
                if (pkt[3] == 0x00u) {
                    le_conn_remove(br, dhdl);
                }
                sb_puts(&sb, " st=0x");
                sb_puthex(&sb, pkt[3], 2u);
                sb_puts(&sb, " hdl=0x");
                sb_puthex(&sb, br_rd_le16(pkt + 4u), 4u);
                sb_puts(&sb, " rsn=0x");
                sb_puthex(&sb, pkt[6], 2u);
                sb_puts(&sb, " bs=");
                sb_putu32(&sb, br->uart_rx_reasm.bad_syncs);
                sb_puts(&sb, " qd=");
                sb_putu32(&sb, (uint32_t)br->qca_vse_dropped);
            } else if ((pkt[1] == HCI_EVT_ENCRYPTION_CHANGE && len >= 7u) ||
                       (pkt[1] == HCI_EVT_ENCRYPTION_CHANGE_V2 && len >= 8u)) {
                sb_puts(&sb, " st=0x");
                sb_puthex(&sb, pkt[3], 2u);
                sb_puts(&sb, " hdl=0x");
                sb_puthex(&sb, br_rd_le16(pkt + 4u), 4u);
                sb_puts(&sb, " en=");
                sb_putu32(&sb, pkt[6]);
                if (pkt[1] == HCI_EVT_ENCRYPTION_CHANGE_V2) {
                    sb_puts(&sb, " ksz=");
                    sb_putu32(&sb, pkt[7]);
                }
            } else if ((pkt[1] == HCI_EVT_AUTH_COMPLETE ||
                        pkt[1] == HCI_EVT_READ_REMOTE_FEAT_COMP ||
                        pkt[1] == HCI_EVT_READ_REMOTE_VER_COMP ||
                        pkt[1] == HCI_EVT_READ_REMOTE_EXT_FEAT ||
                        pkt[1] == HCI_EVT_SYNC_CONN_COMPLETE ||
                        pkt[1] == HCI_EVT_SYNC_CONN_CHANGED ||
                        pkt[1] == HCI_EVT_ENC_KEY_REFRESH) && len >= 6u) {
                sb_puts(&sb, " st=0x");
                sb_puthex(&sb, pkt[3], 2u);
                sb_puts(&sb, " hdl=0x");
                sb_puthex(&sb, br_rd_le16(pkt + 4u), 4u);
            } else if (pkt[1] == HCI_EVT_ROLE_CHANGE && len >= 11u) {
                sb_puts(&sb, " st=0x");
                sb_puthex(&sb, pkt[3], 2u);
                sb_puts(&sb, " role=");
                sb_putu32(&sb, pkt[10]);
            } else if (pkt[1] == HCI_EVT_CONN_REQUEST && len >= 13u) {
                sb_puts(&sb, " lt=");
                sb_putu32(&sb, pkt[12]);
                sb_puts(&sb, " cod=0x");
                sb_puthex(&sb, ((uint32_t)pkt[11] << 16u) | ((uint32_t)pkt[10] << 8u) | pkt[9], 6u);
            } else if (pkt[1] == HCI_EVT_LINK_KEY_NOTIFY && len >= 26u) {
                sb_puts(&sb, " ktype=");
                sb_putu32(&sb, pkt[25]);
            } else if (pkt[1] == HCI_EVT_IO_CAP_RESP && len >= 12u) {
                sb_puts(&sb, " io=");
                sb_putu32(&sb, pkt[9]);
                sb_puts(&sb, " oob=");
                sb_putu32(&sb, pkt[10]);
                sb_puts(&sb, " auth=0x");
                sb_puthex(&sb, pkt[11], 2u);
            } else {
                sb_puts(&sb, " b3=0x");
                sb_puthex(&sb, pkt[3], 2u);
                sb_puts(&sb, " len=");
                sb_putu32(&sb, len);
            }
            br_emit_log(br, sb.buf);
        }
    } else if (len >= 5u && pkt[0] == TB376FC_BT_BRIDGE_H4_EVT &&
               pkt[1] == HCI_EVT_LE_META &&
               pkt[3] != HCI_LE_SUBEVT_ADV_REPORT &&
               pkt[3] != HCI_LE_SUBEVT_EXT_ADV_REPORT) {
        br->pair_evts++;
        if ((pkt[3] == HCI_LE_SUBEVT_CONN_COMPLETE ||
             pkt[3] == HCI_LE_SUBEVT_ENH_CONN_COMPLETE ||
             pkt[3] == HCI_LE_SUBEVT_ENH_CONN_COMPLETE_V2) &&
            len >= 15u && pkt[4] == 0x00u) {
            const uint16_t lhdl = br_rd_le16(pkt + 5u) & 0x0FFFu;
            le_conn_add(br, lhdl);
            {
                Tb376fcBtSmpSlot *slot = smp_slot_alloc(br, lhdl);
                const uint8_t role = pkt[7];
                const uint8_t raw_pat = pkt[8];
                slot->role = role;
                /* Use Peer_RPA if Enhanced CC reports resolved identity address (raw_pat >= 2) + non-zero Peer_RPA */
                int has_peer_rpa = 0;
                if (pkt[3] == HCI_LE_SUBEVT_ENH_CONN_COMPLETE && raw_pat >= 2u && len >= 27u) {
                    for (unsigned j = 0u; j < 6u; ++j) {
                        if (pkt[21u + j] != 0u) { has_peer_rpa = 1; break; }
                    }
                }
                if (has_peer_rpa) {
                    slot->peer_addr_type = 1u;
                    br_copy(slot->peer_addr, pkt + 21u, 6u);
                } else {
                    slot->peer_addr_type = (uint8_t)(raw_pat & 0x01u);
                    br_copy(slot->peer_addr, pkt + 9u, 6u);
                }
                if (role == 0u && br->init_own_forced_public != 0u && br->bt_rand_addr_valid != 0u) {
                    slot->own_bridged = 1u;
                    slot->bt_iat = 1u;
                    br_copy(slot->bt_ia, br->init_rand_addr, 6u);
                }
                if (role == 0u) {
                    br->init_own_forced_public = 0u;
                }
                pen_slot_on_le_conn(br, lhdl, slot->peer_addr);
            }
            pause_scan_for_le_est(br, lhdl);
            br->acl_tx_diag_cnt = 0u;
            br->acl_rx_diag_cnt = 0u;
        } else if ((pkt[3] == HCI_LE_SUBEVT_CONN_COMPLETE ||
                    pkt[3] == HCI_LE_SUBEVT_ENH_CONN_COMPLETE ||
                    pkt[3] == HCI_LE_SUBEVT_ENH_CONN_COMPLETE_V2) &&
                   len >= 5u && pkt[4] != 0x00u) {
            br->init_own_forced_public = 0u;
        } else if (pkt[3] == 0x0Cu && len >= 7u) {
            /* LE PHY Update Complete: record that bluetoothd's readyState=4 gate is satisfied */
            Tb376fcBtSmpSlot *slot = smp_slot_find(br, br_rd_le16(pkt + 5u));
            if (slot) slot->phy_update_seen = 1u;
        } else if (pkt[3] == 0x04u && len >= 7u) {
            /* LE Read Remote Features Complete: link is established! */
            const uint16_t fhdl = br_rd_le16(pkt + 5u) & 0x0FFFu;
            finish_le_establishing(br, fhdl);
            /* Apple 24A446 bluetoothd @ 0x1003a5efc stalls in readyState=4 waiting for
             * le_sub=0x0C (LE_PHY_Update_Complete) whenever remote advertises EDL (bit 5) or
             * LE 2M PHY (bit 8). Broadcom auto-triggers LL_PHY_REQ; QCA Orne does not when the
             * peripheral doesn't initiate (e.g. ROG HARPE MINI feat=0x4125). Inject standard
             * HCI 0x2032 LE_Set_PHY so Orne emits a real le_sub=0x0C and unblocks GATT/SMP! */
            if (len >= 15u && pkt[4] == 0x00u) {
                Tb376fcBtSmpSlot *slot = smp_slot_find(br, fhdl);
                const int remote_edl = (pkt[7] & 0x20u) != 0u;
                const int remote_2m  = (pkt[8] & 0x01u) != 0u;
                if (slot && slot->role == 0u && !slot->phy_update_seen && !slot->phy_req_sent &&
                    (remote_2m || remote_edl)) {
                    const uint8_t want_phy = remote_2m ? 0x02u : 0x01u;
                    uint8_t pcmd[11];
                    pcmd[0] = TB376FC_BT_BRIDGE_H4_CMD;
                    br_wr_le16(pcmd + 1u, HCI_OP_LE_SET_PHY);
                    pcmd[3] = 7u;
                    br_wr_le16(pcmd + 4u, fhdl);
                    pcmd[6] = 0x00u;    /* ALL_PHYS: host prefers TX/RX */
                    pcmd[7] = want_phy; /* TX_PHYS */
                    pcmd[8] = want_phy; /* RX_PHYS */
                    pcmd[9] = 0x00u;    /* PHY_Options = 0 */
                    pcmd[10] = 0x00u;
                    if (rb_push_all(&br->uart_tx_q, pcmd, sizeof(pcmd)) == sizeof(pcmd)) {
                        br->uart_tx_pkts++;
                        br->swallow_set_phy_cs++;
                        slot->phy_req_sent = 1u;
                        if (br->diag_log_budget > 0u) {
                            br->diag_log_budget--;
                            BrStrBuf sb;
                            sb_init(&sb);
                            sb_puts(&sb, "[tb376fc-bt][diag] auto-phy 0x2032 hdl=0x");
                            sb_puthex(&sb, fhdl, 4u);
                            sb_puts(&sb, " phy=0x");
                            sb_puthex(&sb, want_phy, 2u);
                            br_emit_log(br, sb.buf);
                        }
                    }
                }
            }
        }
        if (br->diag_log_budget > 0u) {
            br->diag_log_budget--;
            BrStrBuf sb;
            sb_init(&sb);
            sb_puts(&sb, "[tb376fc-bt][diag] le_sub=0x");
            sb_puthex(&sb, pkt[3], 2u);
            sb_puts(&sb, " len=");
            sb_putu32(&sb, len);
            if ((pkt[3] == HCI_LE_SUBEVT_CONN_COMPLETE ||
                 pkt[3] == HCI_LE_SUBEVT_ENH_CONN_COMPLETE ||
                 pkt[3] == HCI_LE_SUBEVT_ENH_CONN_COMPLETE_V2) && len >= 9u) {
                sb_puts(&sb, " st=0x");
                sb_puthex(&sb, pkt[4], 2u);
                sb_puts(&sb, " hdl=0x");
                sb_puthex(&sb, br_rd_le16(pkt + 5u), 4u);
                sb_puts(&sb, " role=");
                sb_putu32(&sb, pkt[7]);
                sb_puts(&sb, " pat=");
                sb_putu32(&sb, pkt[8]);
                if (len >= 15u) {
                    sb_puts(&sb, " bd=");
                    sb_puthex(&sb, pkt[14], 2u);
                    sb_puts(&sb, ":");
                    sb_puthex(&sb, pkt[13], 2u);
                    sb_puts(&sb, "..");
                    sb_puthex(&sb, pkt[9], 2u);
                }
                if (pkt[3] == HCI_LE_SUBEVT_ENH_CONN_COMPLETE && len >= 34u) {
                    sb_puts(&sb, " iv=");
                    sb_puthex(&sb, br_rd_le16(pkt + 27u), 4u);
                    sb_puts(&sb, " lat=");
                    sb_putu32(&sb, br_rd_le16(pkt + 29u));
                    sb_puts(&sb, " to=");
                    sb_putu32(&sb, br_rd_le16(pkt + 31u));
                }
            } else if (pkt[3] == HCI_LE_SUBEVT_CONN_UPDATE_COMP && len >= 13u) {
                sb_puts(&sb, " st=0x");
                sb_puthex(&sb, pkt[4], 2u);
                sb_puts(&sb, " hdl=0x");
                sb_puthex(&sb, br_rd_le16(pkt + 5u), 4u);
                sb_puts(&sb, " iv=");
                sb_puthex(&sb, br_rd_le16(pkt + 7u), 4u);
                sb_puts(&sb, " lat=");
                sb_putu32(&sb, br_rd_le16(pkt + 9u));
                sb_puts(&sb, " to=");
                sb_putu32(&sb, br_rd_le16(pkt + 11u));
            } else {
                sb_puts(&sb, " raw=");
                for (uint32_t j = 4u; j < len && j < 18u; ++j) {
                    sb_puthex(&sb, pkt[j], 2u);
                }
            }
            br_emit_log(br, sb.buf);
        }
    } else if (len >= 6u && pkt[0] == TB376FC_BT_BRIDGE_H4_EVT &&
               pkt[1] == HCI_EVT_LE_META &&
               (pkt[3] == HCI_LE_SUBEVT_ADV_REPORT || pkt[3] == HCI_LE_SUBEVT_EXT_ADV_REPORT)) {
        br->le_adv_reports++;
        if (br->le_adv_reports == 1u || br->le_adv_reports == 10u ||
            br->le_adv_reports == 50u || br->le_adv_reports == 200u) {
            BrStrBuf sb;
            sb_init(&sb);
            sb_puts(&sb, "[tb376fc-bt][hci-rx] live LE adv report #");
            sb_putu32(&sb, (uint32_t)br->le_adv_reports);
            sb_puts(&sb, " sub=0x");
            sb_puthex(&sb, pkt[3], 2u);
            sb_puts(&sb, " len=");
            sb_putu32(&sb, len);
            br_emit_log(br, sb.buf);
        }
        if (br->pen_snoop_enabled && len >= 6u) {
            const uint8_t num_rep = pkt[4];
            if (pkt[3] == HCI_LE_SUBEVT_EXT_ADV_REPORT) {
                uint32_t off = 5u;
                for (uint8_t r = 0u; r < num_rep && off + 24u <= len; ++r) {
                    const uint8_t rdlen = pkt[off + 23u];
                    if (off + 24u + (uint32_t)rdlen > len) break;
                    pen_adv_note_peer(br, pkt + off + 3u, pkt + off + 24u, (uint32_t)rdlen);
                    off += 24u + (uint32_t)rdlen;
                }
            } else if (pkt[3] == HCI_LE_SUBEVT_ADV_REPORT) {
                uint32_t off = 5u;
                for (uint8_t r = 0u; r < num_rep && off + 10u <= len; ++r) {
                    const uint8_t rdlen = pkt[off + 8u];
                    if (off + 10u + (uint32_t)rdlen > len) break;
                    pen_adv_note_peer(br, pkt + off + 2u, pkt + off + 9u, (uint32_t)rdlen);
                    off += 10u + (uint32_t)rdlen;
                }
            }
        }
        if (pkt[3] == HCI_LE_SUBEVT_EXT_ADV_REPORT && len >= 29u &&
            br->last_fal_valid != 0u && br->fal_adv_log_rem > 0u && br->diag_log_budget > 0u) {
            const uint8_t num_rep = pkt[4];
            uint32_t off = 5u;
            for (uint8_t r = 0u; r < num_rep && off + 24u <= len && br->fal_adv_log_rem > 0u && br->diag_log_budget > 0u; ++r) {
                const uint8_t rdlen = pkt[off + 23u];
                if (off + 24u + (uint32_t)rdlen > len) break;
                if (br_bd_eq(pkt + off + 3u, br->last_fal_bd)) {
                    br->fal_adv_log_rem--;
                    br->diag_log_budget--;
                    BrStrBuf sb;
                    sb_init(&sb);
                    sb_puts(&sb, "[tb376fc-bt][diag] fal-adv et=0x");
                    sb_puthex(&sb, br_rd_le16(pkt + off), 4u);
                    sb_puts(&sb, " at=");
                    sb_putu32(&sb, pkt[off + 2u]);
                    sb_puts(&sb, " bd=");
                    sb_puthex(&sb, pkt[off + 8u], 2u);
                    sb_puts(&sb, ":");
                    sb_puthex(&sb, pkt[off + 7u], 2u);
                    sb_puts(&sb, "..");
                    sb_puthex(&sb, pkt[off + 3u], 2u);
                    {
                        const int8_t rssi = (int8_t)pkt[off + 13u];
                        sb_puts(&sb, " rssi=");
                        if (rssi < 0) {
                            sb_puts(&sb, "-");
                            sb_putu32(&sb, (uint32_t)(-(int32_t)rssi));
                        } else {
                            sb_putu32(&sb, (uint32_t)rssi);
                        }
                    }
                    sb_puts(&sb, " dlen=");
                    sb_putu32(&sb, rdlen);
                    br_emit_log(br, sb.buf);
                }
                off += 24u + (uint32_t)rdlen;
            }
        }
        if (pkt[3] == HCI_LE_SUBEVT_EXT_ADV_REPORT && len >= 29u && br->pair_log_budget > 0u) {
            const uint8_t dlen = pkt[28];
            int match_hid = 0;
            if (pkt[13] == 0x98u && pkt[12] == 0x5Fu && pkt[8] == 0xDCu) match_hid = 1;
            for (uint32_t k = 29u; !match_hid && k + 1u < len && k + 1u < 29u + (uint32_t)dlen; ++k) {
                if (pkt[k] == 0x12u && pkt[k + 1u] == 0x18u) match_hid = 1;
            }
            if (match_hid && br->pair_log_budget > 78u) {
                br->pair_log_budget--;
                BrStrBuf sb;
                sb_init(&sb);
                sb_puts(&sb, "[tb376fc-bt][diag] le-hid-adv et=0x");
                sb_puthex(&sb, br_rd_le16(pkt + 5u), 4u);
                sb_puts(&sb, " at=");
                sb_putu32(&sb, pkt[7]);
                sb_puts(&sb, " bd=");
                sb_puthex(&sb, pkt[13], 2u);
                sb_puts(&sb, ":");
                sb_puthex(&sb, pkt[12], 2u);
                sb_puts(&sb, "..");
                sb_puthex(&sb, pkt[8], 2u);
                {
                    const int8_t rssi = (int8_t)pkt[18];
                    const int8_t txp  = (int8_t)pkt[17];
                    sb_puts(&sb, " rssi=");
                    if (rssi < 0) {
                        sb_puts(&sb, "-");
                        sb_putu32(&sb, (uint32_t)(-(int32_t)rssi));
                    } else {
                        sb_putu32(&sb, (uint32_t)rssi);
                    }
                    sb_puts(&sb, " txp=");
                    if (txp < 0) {
                        sb_puts(&sb, "-");
                        sb_putu32(&sb, (uint32_t)(-(int32_t)txp));
                    } else {
                        sb_putu32(&sb, (uint32_t)txp);
                    }
                }
                sb_puts(&sb, " dlen=");
                sb_putu32(&sb, dlen);
                sb_puts(&sb, " ad=");
                for (uint32_t j = 0u; j < 12u && (29u + j) < len && j < dlen; ++j) {
                    sb_puthex(&sb, pkt[29u + j], 2u);
                }
                br_emit_log(br, sb.buf);
            }
        }
        if (pkt[3] == HCI_LE_SUBEVT_EXT_ADV_REPORT &&
            ((br->le_event_mask & (1ull << 12u)) == 0ull)) {
            return try_downconvert_ext_adv_report(br, pkt, len);
        }
    } else if (len >= 4u && pkt[0] == TB376FC_BT_BRIDGE_H4_EVT &&
               (pkt[1] == HCI_EVT_INQUIRY_RESULT ||
                pkt[1] == HCI_EVT_INQUIRY_RESULT_RSSI ||
                pkt[1] == HCI_EVT_EXT_INQUIRY_RESULT)) {
        br->inq_reports++;
        if (br->inq_reports == 1u || br->inq_reports == 10u || br->inq_reports == 50u) {
            BrStrBuf sb;
            sb_init(&sb);
            sb_puts(&sb, "[tb376fc-bt][hci-rx] live Classic Inquiry result #");
            sb_putu32(&sb, (uint32_t)br->inq_reports);
            sb_puts(&sb, " evt=0x");
            sb_puthex(&sb, pkt[1], 2u);
            sb_puts(&sb, " len=");
            sb_putu32(&sb, len);
            br_emit_log(br, sb.buf);
        }
    } else if (br->evt_log_budget > 0u || (br->le_conn_count > 0u && br->diag_log_budget > 0u)) {
        if (br->evt_log_budget > 0u) br->evt_log_budget--;
        else br->diag_log_budget--;
        BrStrBuf sb;
        sb_init(&sb);
        sb_puts(&sb, "[tb376fc-bt][hci-rx] other h4=0x");
        sb_puthex(&sb, pkt[0], 2u);
        sb_puts(&sb, " b1=0x");
        sb_puthex(&sb, (len >= 2u) ? (uint32_t)pkt[1] : 0u, 2u);
        sb_puts(&sb, " len=");
        sb_putu32(&sb, len);
        br_emit_log(br, sb.buf);
    }

    const uint32_t pushed = rb_push_all(&br->host_rx_q, pkt, len);
    if (pushed > 0u) br->host_rx_pkts++;
    return pushed;
}

static uint32_t feed_reasm_stream(
    Tb376fcBtHciBridge *br,
    Tb376fcBtH4Reasm *r,
    const uint8_t *data,
    size_t len,
    int is_uart_rx) {
    uint32_t host_rx_added = 0u;
    for (size_t i = 0u; i < len; ++i) {
        const uint8_t b = data[i];
        if (r->discarding) {
            if (r->discard_rem > 0u) {
                r->discard_rem--;
            }
            if (r->discard_rem == 0u) {
                reasm_reset(r);
            }
            continue;
        }

        if (!r->in_pkt) {
            if (is_uart_rx &&
                (b == TB376FC_BT_BRIDGE_IBS_SLEEP_IND ||
                 b == TB376FC_BT_BRIDGE_IBS_WAKE_IND ||
                 b == TB376FC_BT_BRIDGE_IBS_WAKE_ACK)) {
                br->ibs_stripped++;
                if (b == TB376FC_BT_BRIDGE_IBS_WAKE_IND) {
                    const uint8_t wake_ack = TB376FC_BT_BRIDGE_IBS_WAKE_ACK;
                    if (rb_push_all(&br->uart_tx_q, &wake_ack, 1u) == 1u) {
                        br->ibs_wake_acks_sent++;
                    }
                }
                continue;
            }
            const uint32_t hlen = h4_header_len(b);
            if (hlen == 0u) {
                r->bad_syncs++;
                continue;
            }
            r->pkt[0] = b;
            r->len = 1u;
            r->expected = hlen;
            r->in_pkt = 1u;
            continue;
        }

        r->pkt[r->len++] = b;
        const uint32_t hlen = h4_header_len(r->pkt[0]);
        if (r->len == hlen) {
            const uint32_t plen = h4_payload_len(r->pkt);
            const uint32_t total = hlen + plen;
            if (total > TB376FC_BT_BRIDGE_MAX_PKT) {
                r->bad_syncs++;
                if (plen == 0u) {
                    reasm_reset(r);
                } else {
                    r->discarding = 1u;
                    r->discard_rem = plen;
                }
                continue;
            }
            r->expected = total;
        }

        if (r->len == r->expected) {
            if (is_uart_rx) {
                host_rx_added += handle_uart_rx_packet(br, r->pkt, r->len);
            } else {
                host_rx_added += handle_host_tx_packet(br, r->pkt, r->len);
            }
            reasm_reset(r);
        }
    }
    return host_rx_added;
}

void tb376fc_bt_hci_bridge_init(
    Tb376fcBtHciBridge *br,
    const uint8_t local_bd_addr_lsb[6],
    uint8_t vsc_mode,
    Tb376fcBtBridgeLogFn log_fn,
    void *log_ctx) {
    if (!br) return;
    br_zero(br, sizeof(*br));
    rb_init(&br->uart_tx_q, br->uart_tx_storage, TB376FC_BT_BRIDGE_TXQ_CAP);
    rb_init(&br->host_rx_q, br->host_rx_storage, TB376FC_BT_BRIDGE_RXQ_CAP);
    rb_init(&br->sco_stage_q, br->sco_stage_storage, TB376FC_BT_BRIDGE_SCO_STAGE_CAP);
    if (local_bd_addr_lsb) {
        br_copy(br->local_bd_addr, local_bd_addr_lsb, 6u);
    }
    br->vsc_mode = (vsc_mode <= TB376FC_BT_VSC_MODE_UNKNOWN_CMD) ? vsc_mode : TB376FC_BT_VSC_MODE_SMART;
    br->sco_hci_enabled = 1u;
    br->pen_snoop_enabled = 1u;
    br->pen_log_budget = 32u;
    br->pen_last_batt_pct = 0xFFu;
    br->last_voice_setting = 0x0060u;
    br->le_event_mask = 0x000000000000001Full; /* Bluetooth Core Spec default: bits 0..4 */
    br->le_establishing_hdl = 0xFFFFu;
    br->olympic_scan_log_budget = 6u;
    br->cmd_log_budget = 32u;
    br->evt_log_budget = 32u;
    br->pair_log_budget = 96u;
    br->diag_log_budget = 4096u;
    br->log_fn = log_fn;
    br->log_ctx = log_ctx;
}

void tb376fc_bt_hci_bridge_reset_session(Tb376fcBtHciBridge *br) {
    if (!br) return;
    rb_reset(&br->uart_tx_q);
    rb_reset(&br->host_rx_q);
    reasm_reset(&br->host_tx_reasm);
    reasm_reset(&br->uart_rx_reasm);
    br->ext_le_active = 0u;
    br->has_random_addr = 0u;
    br->le_scan_active = 0u;
    br->le_scan_params_set = 0u;
    br->le_scan_last_valid = 0u;
    br->le_scan_last_own = 0u;
    br->le_scan_last_fp = 0u;
    br->le_scan_last_type = 0u;
    br->le_scan_last_raw_en = 0u;
    br->classic_scan_enable = 0u;
    br->le_scan_last_iv = 0u;
    br->le_scan_last_win = 0u;
    br->le_scan_host_valid = 0u;
    br->le_scan_host_type = 0u;
    br->le_scan_host_iv = 0u;
    br->le_scan_host_win = 0u;
    br->le_scan_saved_dur = 0u;
    br->le_scan_saved_per = 0u;
    br->fe37_rx_count = 0u;
    br->fe29_rx_count = 0u;
    br->le_mask_logged = 0u;
    br->olympic_scan_log_budget = 6u;
    br->swallow_random_addr_cc = 0u;
    br->swallow_ext_scan_params_cc = 0u;
    br->swallow_ext_adv_rand_addr_cc = 0u;
    br->swallow_reject_sco_cs = 0u;
    br->swallow_le_buf_v1_cc = 0u;
    br->swallow_set_phy_cs = 0u;
    br->map_ext_scan_params_head = 0u;
    br->map_ext_scan_params_count = 0u;
    br->map_ext_scan_enable_head = 0u;
    br->map_ext_scan_enable_count = 0u;
    br->map_fal_add_head = 0u;
    br->map_fal_add_count = 0u;
    br->map_le_create_conn_head = 0u;
    br->map_le_create_conn_count = 0u;
    br->map_classic_create_conn_head = 0u;
    br->map_classic_create_conn_count = 0u;
    br->map_sync_conn_head = 0u;
    br->map_sync_conn_count = 0u;
    br->sco_cts_tripped = 0u;
    br->sco_cts_consec_aborts = 0u;
    br->sco_cts_aborted_count = 0u;
    br_zero(br->sco_cts_aborted_hdls, sizeof(br->sco_cts_aborted_hdls));
    br->sco_active_count = 0u;
    br_zero(br->sco_active_hdls, sizeof(br->sco_active_hdls));
    br_zero(br->sco_peer_bd, sizeof(br->sco_peer_bd));
    br_zero(br->sco_tx_air_len, sizeof(br->sco_tx_air_len));
    br_zero(br->sco_rx_air_len, sizeof(br->sco_rx_air_len));
    br_zero(br->sco_tx_host_len, sizeof(br->sco_tx_host_len));
    br_zero(br->sco_rx_host_len, sizeof(br->sco_rx_host_len));
    br_zero(br->sco_sw_msbc, sizeof(br->sco_sw_msbc));
    br_zero(br->sco_cvsd_pcm, sizeof(br->sco_cvsd_pcm));
    br->sco_pending_sw_msbc = 0u;
    br->sco_pending_cvsd_pcm = 0u;
    br->sco_fc_enabled = 0u;
    sco_reset_runtime(br);
    br->uart_tx_pkt_rem = 0u;
    br->a2dp_tx_diag_cnt = 0u;
    br->avdtp_diag_cnt = 0u;
    br->vse_seen_sub_cnt = 0u;
    br->last_voice_setting = 0x0060u;
    br->logged_1005 = 0u;
    br->logged_1002 = 0u;
    br_zero(br->pen_slots, sizeof(br->pen_slots));
    br->pen_log_budget = 32u;
    br->pen_last_batt_pct = 0xFFu;
    br->ext_adv_created_mask = 0u;
    br->ext_adv_pending_rand_mask = 0u;
    br->ext_adv_create_head = 0u;
    br->ext_adv_create_count = 0u;
    br->le_event_mask = 0x000000000000001Full;
    br->le_conn_mask = 0ull;
    br->le_conn_count = 0u;
    br->classic_conn_count = 0u;
    br_zero(br->classic_conn_hdls, sizeof(br->classic_conn_hdls));
    br_zero(br->classic_conn_bd, sizeof(br->classic_conn_bd));
    br_zero(br->smp_slots, sizeof(br->smp_slots));
    br->bt_rand_addr_valid = 0u;
    br->init_own_forced_public = 0u;
    br->last_fal_valid = 0u;
    br->fal_entry_count = 0u;
    br->fal_adv_log_rem = 0u;
    br->le_establishing_hdl = 0xFFFFu;
    br->le_scan_paused_for_est = 0u;
    br->le_scan_saved_fdup = 0u;
    br->deferred_2043_valid = 0u;
    br->deferred_2043_own_forced_public = 0u;
    br->suppressed_2043_active = 0u;
    br->deferred_2043_len = 0u;
    br->deferred_2043_orig_op = 0u;
    br->le_est_timer_armed = 0u;
    br->le_est_start_ms = 0ull;
    br->cmd_log_budget = 32u;
    br->evt_log_budget = 32u;
    br->pair_log_budget = 96u;
    br->diag_log_budget = 4096u;
    br->acl_tx_diag_cnt = 0u;
    br->acl_rx_diag_cnt = 0u;
    br->num_comp_diag_cnt = 0u;
    br->qca_diag_dump_rem = 0u;
    br->qca_diag_dump_triggers = 0u;
    br->logged_2043_wire_done = 0u;
    br->logged_2043_wire_flags = 0u;
    br->logged_2043_wire_siv = 0u;
    br->logged_2043_wire_swin = 0u;
    br->err_track_count = 0u;
}

uint32_t tb376fc_bt_hci_bridge_feed_host_tx(
    Tb376fcBtHciBridge *br,
    const uint8_t *data,
    size_t len) {
    if (!br || !data || len == 0u) return 0u;
    br->host_tx_bytes += (uint64_t)len;
    return feed_reasm_stream(br, &br->host_tx_reasm, data, len, 0);
}

uint32_t tb376fc_bt_hci_bridge_feed_uart_rx(
    Tb376fcBtHciBridge *br,
    const uint8_t *data,
    size_t len) {
    if (!br || !data || len == 0u) return 0u;
    br->uart_rx_bytes += (uint64_t)len;
    return feed_reasm_stream(br, &br->uart_rx_reasm, data, len, 1);
}

size_t tb376fc_bt_hci_bridge_pop_uart_tx(
    Tb376fcBtHciBridge *br,
    uint8_t *out,
    size_t max_len) {
    if (!br || !out || max_len == 0u || br->uart_tx_q.count == 0u) return 0u;

    size_t total = 0u;
    if (br->uart_tx_pkt_rem > 0u) {
        size_t want = (size_t)br->uart_tx_pkt_rem;
        if (want > max_len) want = max_len;
        const size_t got = rb_pop(&br->uart_tx_q, out, want);
        total += got;
        if (got >= (size_t)br->uart_tx_pkt_rem) br->uart_tx_pkt_rem = 0u;
        else br->uart_tx_pkt_rem -= (uint32_t)got;
        if (br->uart_tx_pkt_rem > 0u) return total;
    }

    /* Pack complete H4 packets into out[total..max_len) without splitting any packet
     * that fits in max_len. Only split if a single head packet exceeds caller's max_len. */
    while (br->uart_tx_q.count > 0u && total < max_len) {
        const uint8_t b0 = rb_peek_at(&br->uart_tx_q, 0u);
        uint32_t pkt_len = 0u;
        uint16_t cmd_op = 0u;
        if (b0 == TB376FC_BT_BRIDGE_IBS_WAKE_ACK ||
            b0 == TB376FC_BT_BRIDGE_IBS_WAKE_IND ||
            b0 == TB376FC_BT_BRIDGE_IBS_SLEEP_IND) {
            pkt_len = 1u;
        } else {
            const uint32_t hlen = h4_header_len(b0);
            if (hlen > 0u && br->uart_tx_q.count >= hlen) {
                uint8_t hdr[5] = { 0u, 0u, 0u, 0u, 0u };
                for (uint32_t i = 0u; i < hlen; ++i) {
                    hdr[i] = rb_peek_at(&br->uart_tx_q, i);
                }
                pkt_len = hlen + h4_payload_len(hdr);
                if (b0 == TB376FC_BT_BRIDGE_H4_CMD && hlen >= 3u) {
                    cmd_op = br_rd_le16(hdr + 1u);
                }
            }
        }
        if (pkt_len == 0u || pkt_len > br->uart_tx_q.count) {
            /* Fallback: raw drain if stream is not H4-framed */
            total += rb_pop(&br->uart_tx_q, out + total, max_len - total);
            break;
        }
        if ((size_t)pkt_len <= (max_len - total)) {
            total += rb_pop(&br->uart_tx_q, out + total, (size_t)pkt_len);
            if (b0 == TB376FC_BT_BRIDGE_H4_CMD && cmd_op != HCI_OP_HOST_NUM_COMP_PKTS) {
                br->uart_tx_cmd_pkts++;
            }
        } else if (total == 0u) {
            /* Single packet exceeds caller buffer: pop first slice and track remainder */
            const size_t got = rb_pop(&br->uart_tx_q, out, max_len);
            total += got;
            br->uart_tx_pkt_rem = (pkt_len > (uint32_t)got) ? (pkt_len - (uint32_t)got) : 0u;
            if (b0 == TB376FC_BT_BRIDGE_H4_CMD && cmd_op != HCI_OP_HOST_NUM_COMP_PKTS) {
                br->uart_tx_cmd_pkts++;
            }
            break;
        } else {
            /* Leave complete next H4 packet intact for next GENI TX transaction */
            break;
        }
    }
    return total;
}

size_t tb376fc_bt_hci_bridge_pop_host_rx(
    Tb376fcBtHciBridge *br,
    uint8_t *out,
    size_t max_len) {
    if (!br) return 0u;
    return rb_pop(&br->host_rx_q, out, max_len);
}

void tb376fc_bt_hci_bridge_drain_host_rx(Tb376fcBtHciBridge *br) {
    if (!br) return;
    rb_reset(&br->host_rx_q);
}

uint32_t tb376fc_bt_hci_bridge_tick(Tb376fcBtHciBridge *br, uint64_t now_ms) {
    if (!br) return 0u;
    br->last_tick_ms = now_ms;
    br->has_tick_ms = 1u;
    if (br->le_establishing_hdl == 0xFFFFu) {
        br->le_est_timer_armed = 0u;
        br->le_est_start_ms = 0ull;
        return 0u;
    }
    if (br->le_est_timer_armed == 0u) {
        br->le_est_start_ms = now_ms;
        br->le_est_timer_armed = 1u;
        return 0u;
    }
    if (now_ms >= br->le_est_start_ms &&
        (now_ms - br->le_est_start_ms) >= TB376FC_BT_LE_EST_TIMEOUT_MS) {
        const uint16_t expired_hdl = br->le_establishing_hdl;
        if (br->diag_log_budget > 0u) {
            br->diag_log_budget--;
            BrStrBuf sb;
            sb_init(&sb);
            sb_puts(&sb, "[tb376fc-bt][diag] expire stale le_est hdl=0x");
            sb_puthex(&sb, expired_hdl, 4u);
            br_emit_log(br, sb.buf);
        }
        finish_le_establishing(br, expired_hdl);
        return 1u;
    }
    return 0u;
}

uint32_t tb376fc_bt_hci_bridge_uart_tx_avail(const Tb376fcBtHciBridge *br) {
    return br ? br->uart_tx_q.count : 0u;
}

uint32_t tb376fc_bt_hci_bridge_host_rx_avail(const Tb376fcBtHciBridge *br) {
    return br ? br->host_rx_q.count : 0u;
}

uint32_t tb376fc_bt_hci_bridge_uart_tx_free(const Tb376fcBtHciBridge *br) {
    if (!br || br->uart_tx_q.count >= br->uart_tx_q.cap) return 0u;
    return br->uart_tx_q.cap - br->uart_tx_q.count;
}

uint32_t tb376fc_bt_hci_bridge_host_rx_free(const Tb376fcBtHciBridge *br) {
    if (!br || br->host_rx_q.count >= br->host_rx_q.cap) return 0u;
    return br->host_rx_q.cap - br->host_rx_q.count;
}

void tb376fc_bt_hci_bridge_set_config(
    Tb376fcBtHciBridge *br,
    uint8_t sco_hci_enabled,
    uint8_t pen_snoop_enabled) {
    if (!br) return;
    br->sco_hci_enabled = sco_hci_enabled ? 1u : 0u;
    br->pen_snoop_enabled = pen_snoop_enabled ? 1u : 0u;
}

uint32_t tb376fc_bt_hci_bridge_sco_active_count(const Tb376fcBtHciBridge *br) {
    return br ? (uint32_t)br->sco_active_count : 0u;
}

uint32_t tb376fc_bt_hci_bridge_is_le_pending(const Tb376fcBtHciBridge *br) {
    if (!br) return 0u;
    if (br->le_establishing_hdl != 0xFFFFu) return 1u;
    if (br->deferred_2043_valid != 0u) return 1u;
    if (br->map_le_create_conn_count != 0u) return 1u;
    if (br->map_classic_create_conn_count != 0u) return 1u;
    return 0u;
}

uint32_t tb376fc_bt_hci_bridge_active_conn_count(const Tb376fcBtHciBridge *br) {
    if (!br) return 0u;
    return (uint32_t)br->le_conn_count + (uint32_t)br->classic_conn_count;
}

uint32_t tb376fc_bt_hci_bridge_sco_cts_abort(Tb376fcBtHciBridge *br) {
    if (!br || br->sco_active_count == 0u) return 0u;
    const uint8_t n = br->sco_active_count;
    uint16_t hdls[TB376FC_BT_BRIDGE_MAX_SCO_HDLS];
    uint8_t saved = 0u;
    for (uint8_t i = 0u; i < n && i < TB376FC_BT_BRIDGE_MAX_SCO_HDLS; ++i) {
        hdls[i] = br->sco_active_hdls[i];
        br->sco_cts_aborted_hdls[saved++] = br->sco_active_hdls[i];
    }
    br->sco_cts_aborted_count = saved;
    br->sco_active_count = 0u;
    br_zero(br->sco_active_hdls, sizeof(br->sco_active_hdls));
    br_zero(br->sco_peer_bd, sizeof(br->sco_peer_bd));
    br_zero(br->sco_tx_air_len, sizeof(br->sco_tx_air_len));
    br_zero(br->sco_rx_air_len, sizeof(br->sco_rx_air_len));
    br_zero(br->sco_tx_host_len, sizeof(br->sco_tx_host_len));
    br_zero(br->sco_rx_host_len, sizeof(br->sco_rx_host_len));
    br_zero(br->sco_sw_msbc, sizeof(br->sco_sw_msbc));
    br_zero(br->sco_cvsd_pcm, sizeof(br->sco_cvsd_pcm));
    sco_reset_runtime(br);
    br->sco_cts_tripped = 1u;
    br->sco_cts_aborts++;
    if (br->sco_cts_consec_aborts < 255u) {
        br->sco_cts_consec_aborts++;
    }

    uint32_t sent = 0u;
    for (uint8_t i = 0u; i < saved; ++i) {
        uint8_t dcmd[7];
        dcmd[0] = TB376FC_BT_BRIDGE_H4_CMD;
        br_wr_le16(dcmd + 1u, HCI_OP_DISCONNECT);
        dcmd[3] = 3u;
        br_wr_le16(dcmd + 4u, hdls[i]);
        dcmd[6] = 0x13u; /* Remote User Terminated Connection */
        if (rb_push_all(&br->uart_tx_q, dcmd, sizeof(dcmd)) == sizeof(dcmd)) {
            br->uart_tx_pkts++;
            sent++;
        }
        BrStrBuf sb;
        sb_init(&sb);
        sb_puts(&sb, "[tb376fc-bt][sco] cts-watchdog tripped -> 0x0406 hdl=0x");
        sb_puthex(&sb, hdls[i], 4u);
        sb_puts(&sb, " trips=");
        sb_putu32(&sb, br->sco_cts_consec_aborts);
        sb_puts(&sb, "/");
        sb_putu32(&sb, TB376FC_BT_SCO_CTS_MAX_TRIPS);
        if (br->sco_cts_consec_aborts >= TB376FC_BT_SCO_CTS_MAX_TRIPS) {
            sb_puts(&sb, " (latched)");
        }
        br_emit_log(br, sb.buf);
    }
    return sent;
}

uint32_t tb376fc_bt_hci_bridge_sco_cts_try_recover(Tb376fcBtHciBridge *br) {
    return sco_cts_try_recover_internal(br, "cooldown");
}
