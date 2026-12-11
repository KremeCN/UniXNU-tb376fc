// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735 / TUNAP)
// USB-NCM (CDC-NCM 1.0 NTB16) & iPadOS 27.0.1 (24A446) AppleUSBDeviceNCM Bridge
//
// Layers cleanly on top of device-verified UniXNU-tb376fc/package/Tb376fcDwc3Usb.{h,cpp}
// Bulk EP 0x01 (OUT) / 0x81 (IN) without modifying UniXNU-tb376fc/.
//
// Safety posture:
//   - Fail-closed OFF by default.
//   - Boot-arg precedence: tb376fc-usb-ncm-probe=1 (strictly RO, write32=nullptr, 0 MMIO writes)
//     always overrides tb376fc-usb-ncm=1.
//   - Enforces 36-bit DMA ceiling (anoc_1_qtb) and hard refusal of both
//     disp_rdump_region [0xfc800000, 0xfd000000) and High-DRAM reserved top [0x9f4110000, 0xa00000000).
//   - Enforces SM8735 QSMMU-500 CB_FSR fault mask 0xC00001FEU (ignores permanent bit 10 FSR_FORMAT).
#ifndef TB376FC_USB_NCM_H
#define TB376FC_USB_NCM_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#include "Tb376fcDwc3Usb.h"
#include "Tb376fcUsbDebugLog.h"

#ifdef __cplusplus
extern "C" {
#endif

// ---------------------------------------------------------------------------
// Error / status codes
// ---------------------------------------------------------------------------
enum {
    TB376FC_USBNCM_OK = 0,
    TB376FC_USBNCM_ERR_ARG = -1,
    TB376FC_USBNCM_ERR_DISABLED = -2,
    TB376FC_USBNCM_ERR_STATE = -3,
    TB376FC_USBNCM_ERR_DMA_BOUNDS = -4,
    TB376FC_USBNCM_ERR_TOO_SMALL = -5,
    TB376FC_USBNCM_ERR_FULL = -6,
    TB376FC_USBNCM_ERR_MALFORMED = -7,
    TB376FC_USBNCM_ERR_BAD_CRC = -8,
    TB376FC_USBNCM_ERR_UNSUPPORTED = -9,
    TB376FC_USBNCM_ERR_SMMU_FAULT = -10,
    TB376FC_USBNCM_ERR_NOT_CONFIGURED = -11,
    TB376FC_USBNCM_ERR_BUSY = -12,
    TB376FC_USBNCM_ERR_READONLY = -13,
    TB376FC_USBNCM_ERR_MMIO = -14,
    TB376FC_USBNCM_ERR_NOMEM = -15,
    TB376FC_USBNCM_ERR_FILTERED = -16
};

// ---------------------------------------------------------------------------
// Hardware Safety Constants (SM8735 / TB376FC Iron Laws)
// ---------------------------------------------------------------------------
#define TB376FC_USBNCM_SMMU_CB_FSR_FAULT_MASK  UINT32_C(0xC00001FE)
#define TB376FC_USBNCM_HIGH_DRAM_RESV_BEGIN    UINT64_C(0x9f4110000)
#define TB376FC_USBNCM_HIGH_DRAM_RESV_END      UINT64_C(0xa00000000)

// ---------------------------------------------------------------------------
// USB-IF CDC-NCM 1.0 Wire Protocol Constants
// ---------------------------------------------------------------------------
#define TB376FC_NCM_NTH16_SIG                  UINT32_C(0x484D434E)  // "NCMH" LE
#define TB376FC_NCM_NTH16_LEN                  UINT16_C(12)
#define TB376FC_NCM_NDP16_NOCRC_SIG            UINT32_C(0x304D434E)  // "NCM0" LE
#define TB376FC_NCM_NDP16_CRC_SIG              UINT32_C(0x314D434E)  // "NCM1" LE
#define TB376FC_NCM_NDP16_HDR_LEN              UINT16_C(8)
#define TB376FC_NCM_NDP16_MIN_LEN              UINT16_C(16)
#define TB376FC_NCM_NTB_PARAMS_LEN             UINT16_C(28)

#define TB376FC_NCM_MIN_NTB_SIZE               UINT32_C(2048)
#define TB376FC_NCM_DEFAULT_NTB_SIZE           UINT32_C(4096)
#define TB376FC_NCM_MAX_NTB_SIZE               UINT32_C(16384)
#define TB376FC_NCM_MAX_DATAGRAMS_PER_NTB      UINT32_C(32)
#define TB376FC_NCM_MAX_NDP_CHAIN              UINT32_C(16)

// IEEE 802.3 Ethernet Constants
#define TB376FC_ETH_ADDR_LEN                   UINT32_C(6)
#define TB376FC_ETH_HDR_LEN                    UINT32_C(14)
#define TB376FC_ETH_VLAN_HDR_LEN               UINT32_C(18)
#define TB376FC_ETH_MIN_FRAME_LEN              UINT32_C(14)
#define TB376FC_ETH_MIN_WIRE_FRAME_LEN         UINT32_C(60)
#define TB376FC_ETH_DEFAULT_MTU                UINT32_C(1500)
#define TB376FC_ETH_DEFAULT_MAX_FRAME_LEN      UINT32_C(1514)
#define TB376FC_ETH_MAX_VLAN_FRAME_LEN         UINT32_C(1518)
#define TB376FC_ETH_ABS_MAX_DATAGRAM_LEN       UINT32_C(2048)
#define TB376FC_ETH_CRC_LEN                    UINT32_C(4)
#define TB376FC_ETH_TYPE_IPV4                  UINT16_C(0x0800)
#define TB376FC_ETH_TYPE_ARP                   UINT16_C(0x0806)
#define TB376FC_ETH_TYPE_VLAN                  UINT16_C(0x8100)
#define TB376FC_ETH_TYPE_IPV6                  UINT16_C(0x86DD)

// CDC-NCM Class-Specific Control Request Codes (USB CDC-NCM 1.0 Table 6-2)
#define TB376FC_NCM_REQ_SET_ETH_PKT_FILTER     UINT8_C(0x43)
#define TB376FC_NCM_REQ_GET_NTB_PARAMETERS     UINT8_C(0x80)
#define TB376FC_NCM_REQ_GET_NET_ADDRESS        UINT8_C(0x81)
#define TB376FC_NCM_REQ_SET_NET_ADDRESS        UINT8_C(0x82)
#define TB376FC_NCM_REQ_GET_NTB_FORMAT         UINT8_C(0x83)
#define TB376FC_NCM_REQ_SET_NTB_FORMAT         UINT8_C(0x84)
#define TB376FC_NCM_REQ_GET_NTB_INPUT_SIZE     UINT8_C(0x85)
#define TB376FC_NCM_REQ_SET_NTB_INPUT_SIZE     UINT8_C(0x86)
#define TB376FC_NCM_REQ_GET_MAX_DATAGRAM_SIZE  UINT8_C(0x87)
#define TB376FC_NCM_REQ_SET_MAX_DATAGRAM_SIZE  UINT8_C(0x88)
#define TB376FC_NCM_REQ_GET_CRC_MODE           UINT8_C(0x89)
#define TB376FC_NCM_REQ_SET_CRC_MODE           UINT8_C(0x8A)

// CDC-NCM Notification Codes (USB CDC-NCM 1.0 Section 6.3)
#define TB376FC_NCM_NOTIFY_NETWORK_CONNECTION  UINT8_C(0x00)
#define TB376FC_NCM_NOTIFY_SPEED_CHANGE        UINT8_C(0x2A)

// Ethernet Packet Filter Bits (USB CDC-ECM 1.2 Table 8)
#define TB376FC_NCM_PKT_FILTER_PROMISCUOUS     UINT16_C(1u << 0)
#define TB376FC_NCM_PKT_FILTER_ALL_MULTICAST   UINT16_C(1u << 1)
#define TB376FC_NCM_PKT_FILTER_DIRECTED        UINT16_C(1u << 2)
#define TB376FC_NCM_PKT_FILTER_BROADCAST       UINT16_C(1u << 3)
#define TB376FC_NCM_PKT_FILTER_MULTICAST       UINT16_C(1u << 4)
#define TB376FC_NCM_PKT_FILTER_DEFAULT         (TB376FC_NCM_PKT_FILTER_DIRECTED | TB376FC_NCM_PKT_FILTER_BROADCAST)

// USB CDC-NCM Descriptor Class / Subclass / Protocol Constants
#define TB376FC_USB_CLASS_CDC                  UINT8_C(0x02)
#define TB376FC_USB_SUBCLASS_NCM               UINT8_C(0x0D)
#define TB376FC_USB_CLASS_CDC_DATA             UINT8_C(0x0A)
#define TB376FC_USB_PROTO_NCM_NTB              UINT8_C(0x01)
#define TB376FC_USB_DT_IAD                     UINT8_C(0x0B)
#define TB376FC_USB_DT_CS_INTERFACE            UINT8_C(0x24)

// ---------------------------------------------------------------------------
// 24A446 Kernelcache Verified ABI Metadata (usb-ncm-24A446.json)
// ---------------------------------------------------------------------------
typedef struct {
    uint64_t collectionSlide;
    uint64_t ioUsbDevCtrlMetaClass;
    uint64_t ioUsbDevCtrlZtv;
    uint64_t ioUsbDevCtrlC2;
    uint64_t ioUsbDevCtrlD2;
    uint32_t ioUsbDevCtrlInstanceSize;
    uint32_t ioUsbDevCtrlTotalSlots;
    uint32_t ioUsbDevCtrlPureSlots;
    uint64_t ioUsbDevIfaceMetaClass;
    uint32_t ioUsbDevIfaceInstanceSize;
    uint32_t ioUsbDevIfaceTotalSlots;
    uint64_t appleNcm11CtrlMetaClass;
    uint32_t appleNcm11CtrlInstanceSize;
    uint32_t appleNcm11CtrlTotalSlots;
    uint64_t appleNcm11DataMetaClass;
    uint32_t appleNcm11DataInstanceSize;
    uint32_t appleNcm11DataTotalSlots;
    uint64_t ioEthCtrlMetaClass;
    uint32_t ioEthCtrlInstanceSize;
    uint32_t ioEthCtrlTotalSlots;
    const char *configTypeNcmBringup;
    const char *funcNcmControl;
    const char *funcNcmData;
} Tb376fcUsbNcm24A446Abi;

// ---------------------------------------------------------------------------
// CDC-NCM 1.0 NTB16 Parameters & Framing Structures
// ---------------------------------------------------------------------------
typedef struct {
    uint16_t formatsSupported;       // 0x0001 (NTB16)
    uint32_t ntbInMaxSize;
    uint16_t ndpInDivisor;
    uint16_t ndpInPayloadRemainder;
    uint16_t ndpInAlignment;
    uint32_t ntbOutMaxSize;
    uint16_t ndpOutDivisor;
    uint16_t ndpOutPayloadRemainder;
    uint16_t ndpOutAlignment;
    uint16_t ntbOutMaxDatagrams;
} Tb376fcNcmNtbParams;

typedef struct {
    uint8_t dstMac[TB376FC_ETH_ADDR_LEN];
    uint8_t srcMac[TB376FC_ETH_ADDR_LEN];
    uint16_t etherType;
    bool hasVlan;
    uint16_t vlanTci;
    const uint8_t *payload;
    uint32_t payloadLen;
} Tb376fcEthFrameView;

typedef struct {
    uint16_t offset;
    uint16_t length;
} Tb376fcNcmDatagramEntry;

typedef struct {
    uint8_t *buf;
    uint32_t bufCap;
    uint32_t maxNtbSize;
    uint32_t maxDatagramSize;
    uint16_t divisor;
    uint16_t payloadRemainder;
    uint16_t ndpAlignment;
    uint16_t maxDatagrams;
    uint16_t sequence;
    bool crcMode;
    bool active;
    uint32_t cursor;
    uint16_t datagramCount;
    Tb376fcNcmDatagramEntry entries[TB376FC_NCM_MAX_DATAGRAMS_PER_NTB];
} Tb376fcNcmTxBuilder;

typedef struct {
    uint16_t sequence;
    uint16_t blockLength;
    uint16_t ndpCount;
    uint16_t datagramCount;
    bool crcUsed;
} Tb376fcNcmUnpackInfo;

typedef void (*Tb376fcNcmRxFrameFn)(
    void *ctx,
    const uint8_t *frame,
    uint32_t frameLen,
    uint16_t ntbSequence);

// ---------------------------------------------------------------------------
// Active USB-NCM Transport Engine (Layered over DWC3 EP 0x01 OUT / 0x81 IN)
// ---------------------------------------------------------------------------
typedef struct {
    Tb376fcDwc3Engine *engine;
    Tb376fcUsbBulkRouter *router;

    Tb376fcNcmNtbParams params;
    uint32_t activeNtbInSize;
    uint16_t activeMaxDatagramSize;
    uint16_t packetFilter;
    bool crcEnabled;
    bool linkUp;

    uint8_t deviceMac[TB376FC_ETH_ADDR_LEN];
    uint8_t hostMac[TB376FC_ETH_ADDR_LEN];

    uint8_t *txBufVirt;
    uint64_t txBufPhys;
    uint32_t txBufBytes;

    uint8_t *rxBufVirt;
    uint64_t rxBufPhys;
    uint32_t rxBufBytes;

    Tb376fcNcmTxBuilder txBuilder;
    Tb376fcNcmRxFrameFn rxFrameCb;
    void *rxFrameCtx;

    bool initialized;
    bool attached;
    bool readOnlyMode;
    bool faulted;
    bool txInFlight;
    bool rxArmed;

    uint16_t nextTxSeq;
    uint32_t nextTxTag;
    uint32_t nextRxTag;

    uint64_t txNtbsSent;
    uint64_t txFramesSent;
    uint64_t txBytesSent;
    uint64_t rxNtbsReceived;
    uint64_t rxFramesDelivered;
    uint64_t rxFramesFiltered;
    uint64_t rxMalformedNtbs;
    uint64_t rxCrcErrors;
    uint32_t ctrlReqsHandled;
    uint32_t smmuFaultCount;
} Tb376fcUsbNcmEngine;

typedef struct {
    int status;
    Tb376fcDwc3ProbeResult dwc3;
    Tb376fcUsbNcm24A446Abi abi;
    bool smmuCbFsrClean;
    bool bulkEndpointsPresent;
    bool readyForActive;
} Tb376fcUsbNcmProbeResult;

// ---------------------------------------------------------------------------
// Core Pure C/C++ API (host-testable + arm64e XNU)
// ---------------------------------------------------------------------------
bool tb376fcUsbNcmValidateDmaRange(uint64_t physAddr, uint64_t bytes, uint64_t alignment);
uint32_t tb376fcUsbNcmCrc32(const uint8_t *data, size_t len);
void tb376fcUsbNcmGet24A446Abi(Tb376fcUsbNcm24A446Abi *outAbi);
void tb376fcUsbNcmDefaultParams(Tb376fcNcmNtbParams *outParams, uint32_t maxNtbSize);
void tb376fcUsbNcmDefaultMacs(uint8_t deviceMac[6], uint8_t hostMac[6]);
void tb376fcUsbNcmFormatMacHex(const uint8_t mac[6], char outHex13[13]);

// Ethernet Frame Encode / Decode / Filter
int tb376fcUsbNcmEthBuildFrame(
    const uint8_t dstMac[6],
    const uint8_t srcMac[6],
    uint16_t etherType,
    const uint8_t *payload,
    uint32_t payloadLen,
    bool padToMin60,
    uint8_t *outFrame,
    uint32_t outCap,
    uint32_t *outFrameLen);
int tb376fcUsbNcmEthParseFrame(
    const uint8_t *frame,
    uint32_t frameLen,
    Tb376fcEthFrameView *outView);
bool tb376fcUsbNcmEthFilterAccepts(
    uint16_t packetFilter,
    const uint8_t deviceMac[6],
    const uint8_t dstMac[6]);

// CDC-NCM 1.0 NTB16 Pack / Unpack
int tb376fcUsbNcmEncodeNtbParams(
    const Tb376fcNcmNtbParams *params,
    uint8_t *outBuf,
    uint32_t outCap,
    uint32_t *outLen);
int tb376fcUsbNcmTxBegin(
    Tb376fcNcmTxBuilder *builder,
    uint8_t *buf,
    uint32_t bufCap,
    const Tb376fcNcmNtbParams *params,
    uint32_t activeMaxNtbSize,
    uint16_t maxDatagramSize,
    uint16_t sequence,
    bool crcMode);
int tb376fcUsbNcmTxAddDatagram(
    Tb376fcNcmTxBuilder *builder,
    const uint8_t *frame,
    uint32_t frameLen);
int tb376fcUsbNcmTxFinalize(
    Tb376fcNcmTxBuilder *builder,
    uint16_t bulkMps,
    uint32_t *outNtbLen,
    bool *outNeedsZlp);
int tb376fcUsbNcmUnpackNtb16(
    const uint8_t *ntbBuf,
    uint32_t rxBytes,
    uint16_t maxDatagramSize,
    Tb376fcNcmRxFrameFn frameCb,
    void *frameCtx,
    Tb376fcNcmUnpackInfo *outInfo);

// CDC-NCM Descriptors, Class Control Requests & Link Notifications
uint32_t tb376fcUsbNcmBuildConfigDescriptor(
    uint16_t bulkMps,
    bool superSpeed,
    uint8_t iMacStringIndex,
    uint8_t *outBuf,
    uint32_t outCap);
int tb376fcUsbNcmHandleControlRequest(
    Tb376fcUsbNcmEngine *ncm,
    const Tb376fcUsbSetupPacket *setup,
    const uint8_t *dataOut,
    uint32_t dataOutLen,
    uint8_t *dataIn,
    uint32_t dataInCap,
    uint32_t *outDataInLen);
int tb376fcUsbNcmBuildLinkNotification(
    uint8_t ctrlIfaceNum,
    bool connected,
    uint8_t *outBuf,
    uint32_t outCap,
    uint32_t *outLen);
int tb376fcUsbNcmBuildSpeedNotification(
    uint8_t ctrlIfaceNum,
    uint32_t dlBitRate,
    uint32_t ulBitRate,
    uint8_t *outBuf,
    uint32_t outCap,
    uint32_t *outLen);

// Strictly Read-Only Hardware Probe (ZERO MMIO WRITES)
int tb376fcUsbNcmProbeReadOnly(const Tb376fcDwc3Ops *ops, Tb376fcUsbNcmProbeResult *out);

// Active USB-NCM Engine Lifecycle
int tb376fcUsbNcmInit(
    Tb376fcUsbNcmEngine *ncm,
    uint8_t *txBufVirt,
    uint64_t txBufPhys,
    uint32_t txBufBytes,
    uint8_t *rxBufVirt,
    uint64_t rxBufPhys,
    uint32_t rxBufBytes);
void tb376fcUsbNcmSetRxCallback(
    Tb376fcUsbNcmEngine *ncm,
    Tb376fcNcmRxFrameFn cb,
    void *ctx);
int tb376fcUsbNcmAttachEngine(
    Tb376fcUsbNcmEngine *ncm,
    Tb376fcDwc3Engine *engine,
    Tb376fcUsbBulkRouter *router);
int tb376fcUsbNcmEnqueueTxFrame(
    Tb376fcUsbNcmEngine *ncm,
    const uint8_t *frame,
    uint32_t frameLen);
int tb376fcUsbNcmFlushTx(Tb376fcUsbNcmEngine *ncm);
int tb376fcUsbNcmPoll(Tb376fcUsbNcmEngine *ncm);
void tb376fcUsbNcmOnBulkComplete(void *ncmCtx, const Tb376fcDwc3BulkCompletion *comp);
void tb376fcUsbNcmDetach(Tb376fcUsbNcmEngine *ncm);

// ---------------------------------------------------------------------------
// XNU Boot-Arg Gated Entrypoints & Telemetry Globals
// Boot-args: tb376fc-usb-ncm-probe=1 (strictly RO, takes precedence)
//            tb376fc-usb-ncm=1       (active NCM bridge, OFF by default)
// ---------------------------------------------------------------------------
extern volatile uint32_t tb376fc_usb_ncm_mode;
extern volatile int tb376fc_usb_ncm_status;
extern volatile uint64_t tb376fc_usb_ncm_tx_frames;
extern volatile uint64_t tb376fc_usb_ncm_rx_frames;
extern volatile uint64_t tb376fc_usb_ncm_rx_malformed;
extern volatile uint32_t tb376fc_usb_ncm_link_up;
extern volatile uint32_t tb376fc_usb_ncm_smmu_faults;

int tb376fc_usb_ncm_probe(void);
int tb376fc_usb_ncm_start(void);
int tb376fc_usb_ncm_bind_engine(Tb376fcDwc3Engine *engine, Tb376fcUsbBulkRouter *router);
int tb376fc_usb_ncm_tx_frame(const uint8_t *frame, uint32_t frameLen);
int tb376fc_usb_ncm_poll(void);
int tb376fc_usb_ncm_stop(void);

#ifdef __cplusplus
}
#endif

#endif  // TB376FC_USB_NCM_H
