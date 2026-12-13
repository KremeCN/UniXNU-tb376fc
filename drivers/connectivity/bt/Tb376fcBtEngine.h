// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735 / TUNAP, WCN7750 Orne BT 6.0)
// Freestanding HCI Scanner (BLE Legacy/Extended + Classic GIAC Inquiry),
// Just-Works SMP + ATT/GATT BLE HOGP (0x1812) + Classic HID (0x0011/0x0013) Host Engine,
// Universal HID Report Translator, and Userspace Transport / Shadow HCI Bridge.
#ifndef TB376FC_BT_ENG_ENGINE_H
#define TB376FC_BT_ENG_ENGINE_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

// ===========================================================================
// Status & Limits
// ===========================================================================
enum {
    TB376FC_BT_ENG_OK                 = 0,
    TB376FC_BT_ENG_ERR_ARG            = -1,
    TB376FC_BT_ENG_ERR_OVERFLOW       = -2,
    TB376FC_BT_ENG_ERR_PROTO          = -3,
    TB376FC_BT_ENG_ERR_NOT_FOUND      = -4,
    TB376FC_BT_ENG_ERR_BUSY           = -5,
    TB376FC_BT_ENG_ERR_AUTH           = -6,
    TB376FC_BT_ENG_ERR_FORBIDDEN_MENU = -7
};

#define TB376FC_BT_ENG_MAX_DEVICES        64U
#define TB376FC_BT_ENG_MAX_UUID16         8U
#define TB376FC_BT_ENG_MAX_NAME_LEN       64U
#define TB376FC_BT_ENG_MAX_TX_QUEUE       16U
#define TB376FC_BT_ENG_MAX_TX_WIRE        288U
#define TB376FC_BT_ENG_H4_MAX_WIRE        1056U
#define TB376FC_BT_ENG_L2CAP_MAX_SDU      512U
#define TB376FC_BT_ENG_REPORT_MAP_MAX     384U
#define TB376FC_BT_ENG_MAX_INPUT_CHARS    8U
#define TB376FC_BT_ENG_MAX_BONDS          8U
#define TB376FC_BT_ENG_CONN_HANDLE_NONE   0xFFFFU

// Control socket & UDP port constants
#define TB376FC_BT_ENG_KCTL_CTRL_NAME     "com.tb376fc.bt"
#define TB376FC_BT_ENG_UDP_PORT           37670U

// HID Report Descriptor & Canonical Report Sizes
// 1. Keyboard + Safe Consumer Media Descriptor (Report ID 1: 9B Kbd, Report ID 3: 2B Consumer)
//    Strictly excludes Consumer Menu 0x0C/0x40!
#define TB376FC_BT_ENG_KBD_CONS_DESC_BYTES 87U
#define TB376FC_BT_ENG_MOUSE_DESC_BYTES    75U

#define TB376FC_BT_ENG_REPORT_ID_KBD       0x01U
#define TB376FC_BT_ENG_REPORT_ID_MOUSE     0x02U
#define TB376FC_BT_ENG_REPORT_ID_CONSUMER  0x03U

#define TB376FC_BT_ENG_KBD_REPORT_BYTES    9U
#define TB376FC_BT_ENG_MOUSE_REPORT_BYTES  8U
#define TB376FC_BT_ENG_CONS_REPORT_BYTES   2U

// Consumer Media Bitmask (Report ID 3 byte 1 — 0x0C/0x40 Menu strictly ABSENT)
#define TB376FC_BT_ENG_MEDIA_VOL_UP        (1U << 0) // 0x00E9
#define TB376FC_BT_ENG_MEDIA_VOL_DOWN      (1U << 1) // 0x00EA
#define TB376FC_BT_ENG_MEDIA_MUTE          (1U << 2) // 0x00E2
#define TB376FC_BT_ENG_MEDIA_PLAY_PAUSE    (1U << 3) // 0x00CD
#define TB376FC_BT_ENG_MEDIA_NEXT_TRACK    (1U << 4) // 0x00B5
#define TB376FC_BT_ENG_MEDIA_PREV_TRACK    (1U << 5) // 0x00B6
#define TB376FC_BT_ENG_MEDIA_SEARCH        (1U << 6) // 0x0221 AC Search

// Device radio transport flags
#define TB376FC_BT_ENG_DEV_TYPE_BLE        1U
#define TB376FC_BT_ENG_DEV_TYPE_CLASSIC    2U
#define TB376FC_BT_ENG_DEV_TYPE_DUAL       3U

// Scanner State Machine Phases
enum {
    TB376FC_BT_ENG_SCAN_UNINIT             = 0U,
    TB376FC_BT_ENG_SCAN_INIT_EVT_MASK      = 1U,
    TB376FC_BT_ENG_SCAN_INIT_LE_MASK       = 2U,
    TB376FC_BT_ENG_SCAN_INIT_SSP_MODE      = 3U,
    TB376FC_BT_ENG_SCAN_INIT_INQ_MODE      = 4U,
    TB376FC_BT_ENG_SCAN_INIT_LE_HOST       = 5U,
    TB376FC_BT_ENG_SCAN_INIT_LE_BUF        = 6U,
    TB376FC_BT_ENG_SCAN_INIT_ACL_BUF       = 7U,
    TB376FC_BT_ENG_SCAN_INIT_LE_FEAT       = 8U,
    TB376FC_BT_ENG_SCAN_INIT_RAND_ADDR     = 9U,
    TB376FC_BT_ENG_SCAN_IDLE               = 10U,
    TB376FC_BT_ENG_SCAN_BLE_SET_PARAM      = 11U,
    TB376FC_BT_ENG_SCAN_BLE_SET_ENABLE     = 12U,
    TB376FC_BT_ENG_SCAN_BLE_ACTIVE         = 13U,
    TB376FC_BT_ENG_SCAN_BLE_DISABLE        = 14U,
    TB376FC_BT_ENG_SCAN_CLASSIC_INQUIRY    = 15U,
    TB376FC_BT_ENG_SCAN_CLASSIC_WAIT       = 16U,
    TB376FC_BT_ENG_SCAN_CLASSIC_RNR        = 17U
};

// HID Host Connection State Machine Phases
enum {
    TB376FC_BT_ENG_CONN_IDLE               = 0U,
    TB376FC_BT_ENG_CONN_STOPPING_SCAN      = 1U,
    TB376FC_BT_ENG_CONN_WAIT_LE_COMPLETE   = 2U,
    TB376FC_BT_ENG_CONN_BLE_SMP_PAIRING    = 3U,
    TB376FC_BT_ENG_CONN_BLE_WAIT_ENCRYPT   = 4U,
    TB376FC_BT_ENG_CONN_GATT_MTU           = 5U,
    TB376FC_BT_ENG_CONN_GATT_PRIM_SVC      = 6U,
    TB376FC_BT_ENG_CONN_GATT_CHARS         = 7U,
    TB376FC_BT_ENG_CONN_GATT_REPORT_MAP    = 8U,
    TB376FC_BT_ENG_CONN_GATT_FIND_DESC     = 9U,
    TB376FC_BT_ENG_CONN_GATT_READ_RPT_REF  = 10U,
    TB376FC_BT_ENG_CONN_GATT_SUB_CCCD      = 11U,
    TB376FC_BT_ENG_CONN_BLE_READY          = 12U,
    TB376FC_BT_ENG_CONN_WAIT_CLASSIC       = 13U,
    TB376FC_BT_ENG_CONN_CLASSIC_AUTH       = 14U,
    TB376FC_BT_ENG_CONN_CLASSIC_ENCRYPT    = 15U,
    TB376FC_BT_ENG_CONN_L2CAP_CTRL_OPEN    = 16U,
    TB376FC_BT_ENG_CONN_L2CAP_CTRL_CFG     = 17U,
    TB376FC_BT_ENG_CONN_L2CAP_INTR_OPEN    = 18U,
    TB376FC_BT_ENG_CONN_L2CAP_INTR_CFG     = 19U,
    TB376FC_BT_ENG_CONN_CLASSIC_READY      = 20U
};

// ===========================================================================
// Stateful H4 Deframer
// ===========================================================================
struct Tb376fcBtEngH4Packet {
    uint8_t  type;     // 0x01 CMD, 0x02 ACL, 0x03 SCO, 0x04 EVT, 0x05 ISO
    uint8_t  hdrLen;
    uint16_t payloadLen;
    uint16_t wireLen;
    uint8_t  wire[TB376FC_BT_ENG_H4_MAX_WIRE];
};

struct Tb376fcBtH4Stream {
    uint8_t  state;
    uint8_t  pktType;
    uint8_t  hdrTarget;
    uint16_t wirePos;
    uint16_t wireTarget;
    uint8_t  wireBuf[TB376FC_BT_ENG_H4_MAX_WIRE];
    uint32_t packetsOk;
    uint32_t syncDrops;
    uint32_t ibsBytes;
};

// ===========================================================================
// Discovered Device Record (Deduplicated by 6-byte LSB BD_ADDR)
// ===========================================================================
struct Tb376fcBtDiscoveredDev {
    uint8_t  valid;
    uint8_t  devIndex;          // 1-based discovery index (#1..#64)
    uint8_t  bdAddr[6];         // HCI LSB-first wire order (display MSB = [5]..[0])
    uint8_t  addrType;          // 0=Public, 1=Random, 2=PubId, 3=RandId
    uint8_t  transportMask;     // TB376FC_BT_ENG_DEV_TYPE_BLE | CLASSIC
    uint8_t  connectable;
    uint8_t  isHid;             // 1 if 0x1812, 0x1124, CoD Peripheral 0x05xx, or Appearance 0x03Cx
    uint8_t  hasHogp1812;
    uint8_t  hasClassic1124;
    uint8_t  nameIsComplete;    // 1 if AD 0x09 or RNR; 0 if AD 0x08 shortened or unset
    uint8_t  loggedOnce;
    uint8_t  loggedWithName;
    uint8_t  rnrRequested;
    int8_t   rssiDbm;
    int8_t   txPowerDbm;
    uint16_t appearance;        // 0x03C1 Keyboard, 0x03C2 Mouse, etc.
    uint32_t classOfDevice;     // 24-bit BR/EDR CoD
    uint8_t  uuid16Count;
    uint16_t uuid16List[TB376FC_BT_ENG_MAX_UUID16];
    uint32_t seenCount;
    uint64_t lastSeenMs;
    char     name[TB376FC_BT_ENG_MAX_NAME_LEN];
};

// ===========================================================================
// Parsed Remote HID Report Map Layout (supports 8/12/16-bit BLE Mice & Keyboards)
// ===========================================================================
struct Tb376fcBtMouseFieldSpec {
    uint8_t  present;
    uint8_t  reportId;          // 0 if no report ID prefix in Report Map
    uint8_t  buttonBits;
    uint16_t buttonBitOff;
    uint8_t  xyBits;            // 8, 12, or 16
    uint16_t xBitOff;
    uint16_t yBitOff;
    uint8_t  wheelBits;         // 0 or 8
    uint16_t wheelBitOff;
    uint8_t  panBits;           // 0 or 8
    uint16_t panBitOff;
};

struct Tb376fcBtHidLayout {
    uint8_t  parsedFromMap;
    uint8_t  usesReportIds;
    uint8_t  kbdPresent;
    uint8_t  kbdReportId;
    uint8_t  consPresent;
    uint8_t  consReportId;
    uint8_t  consIsArray16;     // 1 if Consumer report carries 16-bit Usage codes; 0 if bitmap
    struct Tb376fcBtMouseFieldSpec mouse;
};

struct Tb376fcBtGattInputChar {
    uint16_t declHandle;
    uint16_t valueHandle;
    uint16_t endScanHandle;
    uint16_t uuid16;            // 0x2A4D Report, 0x2A22 Boot Kbd, 0x2A33 Boot Mouse
    uint16_t cccdHandle;        // 0x2902 handle
    uint16_t reportRefHandle;   // 0x2908 handle
    uint8_t  reportId;          // from 0x2908 Report Reference
    uint8_t  reportType;        // 1=Input, 2=Output, 3=Feature (0 if unknown -> assume Input if Notify)
    uint8_t  properties;
    uint8_t  subscribed;
};

struct Tb376fcBtBondEntry {
    uint8_t  valid;
    uint8_t  isBle;
    uint8_t  addrType;
    uint8_t  bdAddr[6];
    uint8_t  key[16];           // BLE Peer LTK (or STK) / Classic Link Key (LSB wire order)
    uint16_t ediv;
    uint8_t  rand8[8];
};

// ===========================================================================
// Engine Callbacks & Runtime State
// ===========================================================================
struct Tb376fcBtCallbacks {
    void *ctx;
    void (*onLogLine)(void *ctx, const char *line);
    void (*onKbdReport)(void *ctx, const uint8_t report[TB376FC_BT_ENG_KBD_REPORT_BYTES]);
    void (*onMouseReport)(void *ctx, const uint8_t report[TB376FC_BT_ENG_MOUSE_REPORT_BYTES]);
    void (*onConsumerReport)(void *ctx, const uint8_t report[TB376FC_BT_ENG_CONS_REPORT_BYTES]);
};

struct Tb376fcBtTxFrame {
    uint16_t len;
    uint8_t  wire[TB376FC_BT_ENG_MAX_TX_WIRE];
};

struct Tb376fcBtEngine {
    struct Tb376fcBtCallbacks cb;
    struct Tb376fcBtH4Stream  rxH4;

    // Outgoing H4 TX queue (commands + ACL frames)
    struct Tb376fcBtTxFrame   txQueue[TB376FC_BT_ENG_MAX_TX_QUEUE];
    uint8_t  txHead;
    uint8_t  txTail;
    uint8_t  txCount;

    // Controller capabilities & flow control
    uint8_t  localBdAddr[6];    // LSB wire order (fe c2 36 72 44 50)
    uint8_t  localRandAddr[6];  // Static random address (LSB wire order: fe c2 36 72 44 df)
    uint64_t leFeaturesMask;
    uint8_t  leExtAdvSupported;
    uint8_t  useExtScan;
    uint8_t  randAddrSet;
    uint8_t  initDone;
    uint8_t  cmdCredits;
    uint16_t pendingCmdOpcode;
    uint64_t pendingCmdSentMs;
    uint16_t leAclMaxLen;
    uint8_t  leAclTotalPkts;
    uint16_t classicAclMaxLen;
    uint16_t classicAclTotalPkts;
    uint8_t  aclInFlight;

    // Scan configuration & state
    uint8_t  scanEnabledCfg;
    uint8_t  autoConnectHid;
    uint8_t  hasTargetMac;
    uint8_t  targetMac[6];      // LSB wire order
    char     targetNamePrefix[32];
    uint32_t bleScanWindowMs;
    uint8_t  classicInquiryLen128; // N * 1.28s
    uint8_t  scanState;
    uint8_t  bleScanActiveOnCtrl;
    uint8_t  inquiryActiveOnCtrl;
    uint8_t  initialScanCompleted;
    uint64_t stateEnteredMs;
    uint32_t scanCyclesCompleted;

    // Deduplicated device table
    uint32_t devCount;
    struct Tb376fcBtDiscoveredDev devs[TB376FC_BT_ENG_MAX_DEVICES];

    // Active HID connection state (BLE HOGP or Classic HID)
    uint8_t  connState;
    uint8_t  connIsBle;
    uint8_t  connPeerAddrType;
    uint8_t  connPeerAddr[6];
    char     connPeerName[TB376FC_BT_ENG_MAX_NAME_LEN];
    uint16_t connHandle;
    uint8_t  connEncrypted;
    uint64_t connStateMs;
    uint64_t prngState;

    // ACL -> L2CAP reassembly buffer
    uint16_t aclReasmLen;
    uint16_t aclReasmHave;
    uint8_t  aclReasmBuf[TB376FC_BT_ENG_L2CAP_MAX_SDU + 4U];

    // BLE SMP Just-Works state
    uint8_t  smpInitiated;
    uint8_t  smpPreq[7];
    uint8_t  smpPres[7];
    uint8_t  smpMrand[16];
    uint8_t  smpSrand[16];
    uint8_t  smpSconfirm[16];
    uint8_t  smpHaveSconfirm;
    uint8_t  smpStk[16];
    uint8_t  smpPeerLtk[16];
    uint8_t  smpHavePeerLtk;

    // BLE ATT / GATT HOGP discovery state
    uint16_t attMtu;
    uint8_t  hogpSvcCount;
    uint16_t hogpStartHandles[4];
    uint16_t hogpEndHandles[4];
    uint8_t  hogpCurSvcIdx;
    uint16_t gattCursorHandle;
    uint16_t protoModeValHandle;
    uint16_t reportMapValHandle;
    uint16_t reportMapLen;
    uint8_t  reportMap[TB376FC_BT_ENG_REPORT_MAP_MAX];
    uint8_t  inputCharCount;
    uint8_t  curCharIdx;
    struct Tb376fcBtGattInputChar inputChars[TB376FC_BT_ENG_MAX_INPUT_CHARS];
    struct Tb376fcBtHidLayout     hidLayout;

    // Classic BR/EDR L2CAP HIDP (0x0011 / 0x0013) state
    uint8_t  l2capNextIdent;
    uint16_t hidCtrlLocalCid;
    uint16_t hidCtrlRemoteCid;
    uint8_t  hidCtrlCfgLocalDone;
    uint8_t  hidCtrlCfgRemoteDone;
    uint16_t hidIntrLocalCid;
    uint16_t hidIntrRemoteCid;
    uint8_t  hidIntrCfgLocalDone;
    uint8_t  hidIntrCfgRemoteDone;

    // Bond table (RAM cache across reconnects)
    struct Tb376fcBtBondEntry bonds[TB376FC_BT_ENG_MAX_BONDS];

    // Telemetry counters
    uint32_t hciEvtsParsed;
    uint32_t advReportsParsed;
    uint32_t inqReportsParsed;
    uint32_t hogpNotifsRx;
    uint32_t hidpInputsRx;
    uint32_t kbdReportsEmitted;
    uint32_t mouseReportsEmitted;
    uint32_t consReportsEmitted;
    uint32_t smpPairingsOk;
    uint32_t classicPairingsOk;
};

// ===========================================================================
// Exported Descriptors & Pure C11 API
// ===========================================================================
extern const uint8_t tb376fc_bt_eng_kbd_consumer_descriptor[TB376FC_BT_ENG_KBD_CONS_DESC_BYTES];
extern const uint8_t tb376fc_bt_eng_mouse_pointer_descriptor[TB376FC_BT_ENG_MOUSE_DESC_BYTES];

int tb376fc_bt_eng_validate_hid_descriptor(const uint8_t *desc, size_t len);

// AES-128 & BLE SMP Just-Works Crypto (0 FP/SIMD)
void tb376fc_bt_eng_aes128_be(const uint8_t keyBe[16], const uint8_t plainBe[16], uint8_t outBe[16]);
void tb376fc_bt_eng_smp_e_le(const uint8_t keyLe[16], const uint8_t plainLe[16], uint8_t outLe[16]);
void tb376fc_bt_eng_smp_c1_le(
    const uint8_t kLe[16],
    const uint8_t rLe[16],
    const uint8_t preqWire[7],
    const uint8_t presWire[7],
    uint8_t iat,
    const uint8_t iaLe[6],
    uint8_t rat,
    const uint8_t raLe[6],
    uint8_t outConfirmLe[16]);
void tb376fc_bt_eng_smp_s1_le(
    const uint8_t kLe[16],
    const uint8_t r1SrandLe[16],
    const uint8_t r2MrandLe[16],
    uint8_t outStkLe[16]);

// H4 Framing & Stateful Stream Deframing
void tb376fc_bt_eng_h4_init(struct Tb376fcBtH4Stream *st);
int  tb376fc_bt_eng_h4_feed_byte(struct Tb376fcBtH4Stream *st, uint8_t byte, struct Tb376fcBtEngH4Packet *outPkt);
int  tb376fc_bt_eng_pack_cmd(uint16_t opcode, const uint8_t *params, uint8_t paramLen, uint8_t *outWire, size_t cap, uint16_t *outLen);
int  tb376fc_bt_eng_pack_acl(uint16_t handle, uint8_t pbFlag, uint16_t l2capCid, const uint8_t *pdu, uint16_t pduLen, uint8_t *outWire, size_t cap, uint16_t *outLen);

/* Pre-check L2CAP ACL fragment count against remaining TX queue capacity so
 * multi-fragment PDUs never leak truncated fragments when txQueue is nearly full. */
static inline bool tb376fc_bt_eng_l2cap_tx_fits(
    uint8_t txCount,
    uint16_t pduLen,
    uint16_t maxPayload) {
    if (maxPayload < 27U) maxPayload = 27U;
    if (maxPayload > (TB376FC_BT_ENG_MAX_TX_WIRE - 5U)) {
        maxPayload = (uint16_t)(TB376FC_BT_ENG_MAX_TX_WIRE - 5U);
    }
    const uint32_t totalL2 = 4U + (uint32_t)pduLen;
    if (totalL2 > (TB376FC_BT_ENG_L2CAP_MAX_SDU + 4U)) return false;
    const uint32_t neededFrags = (totalL2 + (uint32_t)maxPayload - 1U) / (uint32_t)maxPayload;
    return ((uint32_t)txCount + neededFrags) <= TB376FC_BT_ENG_MAX_TX_QUEUE;
}

// MAC String Helpers ("XX:XX:XX:XX:XX:XX" <-> 6-byte LSB wire order)
bool tb376fc_bt_eng_parse_mac_str(const char *str, uint8_t outLsb[6]);
void tb376fc_bt_eng_format_mac_msb(const uint8_t addrLsb[6], char outStr[18]);

// Engine Lifecycle, Event/UART Feed, Tick, TX Drain & HID Translation
void tb376fc_bt_eng_engine_init(
    struct Tb376fcBtEngine *eng,
    const uint8_t localBdAddrLsb[6],
    uint64_t seed,
    const struct Tb376fcBtCallbacks *cb);
void tb376fc_bt_eng_start_post_fw_init(struct Tb376fcBtEngine *eng, uint64_t nowMs);
int  tb376fc_bt_eng_trigger_scan(struct Tb376fcBtEngine *eng, uint32_t bleWindowMs, uint64_t nowMs);
int  tb376fc_bt_eng_connect_addr(struct Tb376fcBtEngine *eng, const uint8_t addrLsb[6], uint8_t isBle, uint8_t addrType, uint64_t nowMs);
int  tb376fc_bt_eng_connect_by_name(struct Tb376fcBtEngine *eng, const char *prefix, uint64_t nowMs);
int  tb376fc_bt_eng_disconnect(struct Tb376fcBtEngine *eng, uint64_t nowMs);

void tb376fc_bt_eng_feed_uart_rx(struct Tb376fcBtEngine *eng, const uint8_t *bytes, size_t len, uint64_t nowMs);
void tb376fc_bt_eng_tick(struct Tb376fcBtEngine *eng, uint64_t nowMs);
bool tb376fc_bt_eng_pop_tx(struct Tb376fcBtEngine *eng, uint8_t *outWire, size_t cap, uint16_t *outLen);
bool tb376fc_bt_eng_is_busy(const struct Tb376fcBtEngine *eng);

// Remote Report Map Parser & Raw HID Report Translator
void tb376fc_bt_eng_parse_report_map(const uint8_t *mapBytes, size_t mapLen, struct Tb376fcBtHidLayout *outLayout);
int  tb376fc_bt_eng_translate_hid_input(
    struct Tb376fcBtEngine *eng,
    uint16_t charUuid16,
    uint8_t explicitReportId,
    const uint8_t *data,
    size_t len);

// Runtime Control Command Handler (com.tb376fc.bt / UDP 10.77.0.2:37670) & JSON Formatter
int  tb376fc_bt_eng_format_status_json(const struct Tb376fcBtEngine *eng, char *outBuf, size_t cap);
int  tb376fc_bt_eng_handle_control_cmd(
    struct Tb376fcBtEngine *eng,
    const char *cmdLine,
    uint64_t nowMs,
    char *replyBuf,
    size_t replyCap,
    uint32_t *outSelftestReq);

// Shadow Virtual HCI Responder for stock 24A446 bluetoothd (tb376fc-bt-user-bridge=2)
size_t tb376fc_bt_eng_shadow_hci_handle_cmd(
    const struct Tb376fcBtEngine *eng,
    const uint8_t *h4Cmd,
    size_t cmdLen,
    uint8_t *outH4Evts,
    size_t outCap);

// Kernel Exported Query Helpers
uint32_t tb376fc_bt_eng_get_scan_count(void);
uint32_t tb376fc_bt_eng_get_hid_connected(void);

#ifdef __cplusplus
}
#endif

#endif // TB376FC_BT_ENG_ENGINE_H
