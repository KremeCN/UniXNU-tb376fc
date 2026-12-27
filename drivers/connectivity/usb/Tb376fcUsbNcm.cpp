// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735 / TUNAP)
// USB-NCM (CDC-NCM 1.0 NTB16) & iPadOS 27.0.1 (24A446) AppleUSBDeviceNCM Bridge
#include "Tb376fcUsbNcm.h"

#if !defined(TB376FC_USB_HOST_TEST) || !TB376FC_USB_HOST_TEST
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <kern/task.h>
#include <pexpert/pexpert.h>
#endif

// ============================================================================
// Exported Diagnostic Telemetry Globals (No C++ Global Constructors)
// ============================================================================
extern "C" {
volatile uint32_t tb376fc_usb_ncm_mode = 0u;
volatile int tb376fc_usb_ncm_status = TB376FC_USBNCM_ERR_DISABLED;
volatile uint64_t tb376fc_usb_ncm_tx_frames = 0ull;
volatile uint64_t tb376fc_usb_ncm_rx_frames = 0ull;
volatile uint64_t tb376fc_usb_ncm_rx_malformed = 0ull;
volatile uint32_t tb376fc_usb_ncm_link_up = 0u;
volatile uint32_t tb376fc_usb_ncm_smmu_faults = 0u;
}

namespace {

static inline void zeroBytes(void *dst, size_t n) {
    uint8_t *p = static_cast<uint8_t *>(dst);
    for (size_t i = 0u; i < n; ++i) {
        p[i] = 0u;
    }
}

static inline void copyBytes(void *dst, const void *src, size_t n) {
    uint8_t *d = static_cast<uint8_t *>(dst);
    const uint8_t *s = static_cast<const uint8_t *>(src);
    for (size_t i = 0u; i < n; ++i) {
        d[i] = s[i];
    }
}

static inline void writeLe16(uint8_t *p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xffu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xffu);
}

static inline void writeLe32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xffu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xffu);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xffu);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xffu);
}

static inline uint16_t readLe16(const uint8_t *p) {
    return static_cast<uint16_t>(
        static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}

static inline uint32_t readLe32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

static inline uint16_t readBe16(const uint8_t *p) {
    return static_cast<uint16_t>(
        (static_cast<uint16_t>(p[0]) << 8) | static_cast<uint16_t>(p[1]));
}

static inline void writeBe16(uint8_t *p, uint16_t v) {
    p[0] = static_cast<uint8_t>((v >> 8) & 0xffu);
    p[1] = static_cast<uint8_t>(v & 0xffu);
}

static inline bool isPowerOfTwoU16(uint16_t v) {
    return v != 0u && (v & (v - 1u)) == 0u;
}

static inline bool rangesOverlapU64(uint64_t aBegin, uint64_t aLen, uint64_t bBegin, uint64_t bEnd) {
    if (aLen == 0ull || aLen - 1ull > UINT64_MAX - aBegin) {
        return true;
    }
    const uint64_t aEnd = aBegin + aLen;
    return (aBegin < bEnd) && (aEnd > bBegin);
}

static inline bool spansOverlapU32(uint32_t aBegin, uint32_t aEnd, uint32_t bBegin, uint32_t bEnd) {
    return (aBegin < bEnd) && (aEnd > bBegin);
}

static inline uint32_t alignUpPow2(uint32_t value, uint16_t align) {
    const uint32_t a = static_cast<uint32_t>(align);
    return (value + (a - 1u)) & ~(a - 1u);
}

static inline uint32_t alignDatagramOffset(uint32_t offset, uint16_t divisor, uint16_t remainder) {
    const uint32_t div = static_cast<uint32_t>(divisor);
    const uint32_t rem = static_cast<uint32_t>(remainder);
    const uint32_t curRem = offset & (div - 1u);
    const uint32_t delta = (rem >= curRem) ? (rem - curRem) : (div - curRem + rem);
    return offset + delta;
}

static inline bool isEngineSmmuFaulted(const Tb376fcDwc3Engine *engine) {
    if (!engine) {
        return true;
    }
    if (engine->faulted) {
        return true;
    }
    if (engine->lastSgfsr != 0u ||
        (engine->lastCbFsr & TB376FC_USBNCM_SMMU_CB_FSR_FAULT_MASK) != 0u) {
        return true;
    }
    return false;
}

static inline bool macEquals(const uint8_t a[6], const uint8_t b[6]) {
    for (uint32_t i = 0u; i < 6u; ++i) {
        if (a[i] != b[i]) {
            return false;
        }
    }
    return true;
}

static inline bool isBroadcastMac(const uint8_t mac[6]) {
    for (uint32_t i = 0u; i < 6u; ++i) {
        if (mac[i] != 0xffu) {
            return false;
        }
    }
    return true;
}

static inline bool isZeroMac(const uint8_t mac[6]) {
    for (uint32_t i = 0u; i < 6u; ++i) {
        if (mac[i] != 0u) {
            return false;
        }
    }
    return true;
}

static inline bool isMulticastMac(const uint8_t mac[6]) {
    return (mac[0] & 0x01u) != 0u && !isBroadcastMac(mac);
}

static void rxFilterDeliverThunk(
    void *ctx,
    const uint8_t *frame,
    uint32_t frameLen,
    uint16_t ntbSequence) {
    Tb376fcUsbNcmEngine *ncm = static_cast<Tb376fcUsbNcmEngine *>(ctx);
    if (!ncm || !frame || frameLen < TB376FC_ETH_HDR_LEN) {
        return;
    }
    const uint16_t rxMask = static_cast<uint16_t>(ncm->packetFilter | TB376FC_NCM_PKT_FILTER_DEFAULT | TB376FC_NCM_PKT_FILTER_ALL_MULTICAST);
    if (!tb376fcUsbNcmEthFilterAccepts(rxMask, ncm->deviceMac, frame)) {
        ncm->rxFramesFiltered += 1ull;
        return;
    }
    ncm->rxFramesDelivered += 1ull;
    if (ncm->rxFrameCb) {
        ncm->rxFrameCb(ncm->rxFrameCtx, frame, frameLen, ntbSequence);
    }
}

static int armNcmRxOutIfIdle(Tb376fcUsbNcmEngine *ncm) {
    if (!ncm || !ncm->initialized || !ncm->attached || !ncm->engine) {
        return TB376FC_USBNCM_ERR_STATE;
    }
    if (ncm->readOnlyMode) {
        return TB376FC_USBNCM_ERR_READONLY;
    }
    if (ncm->rxArmed || !ncm->engine->configured || ncm->engine->ncmDataAlt != 1u) {
        return TB376FC_USBNCM_OK;
    }
    if (isEngineSmmuFaulted(ncm->engine)) {
        ncm->faulted = true;
        ncm->smmuFaultCount += 1u;
        return TB376FC_USBNCM_ERR_SMMU_FAULT;
    }
    if (!tb376fcUsbNcmValidateDmaRange(ncm->rxBufPhys, ncm->rxBufBytes, 64ull)) {
        return TB376FC_USBNCM_ERR_DMA_BOUNDS;
    }
    const uint32_t tag = ++ncm->nextRxTag;
    const int rc = tb376fcDwc3SubmitBulkOut(
        ncm->engine,
        TB376FC_USB_PHY_EP_MUX_OUT,
        ncm->rxBufVirt,
        ncm->rxBufPhys,
        ncm->rxBufBytes,
        tag);
    if (rc == TB376FC_USB_OK) {
        ncm->rxArmed = true;
        return TB376FC_USBNCM_OK;
    }
    if (rc == TB376FC_USB_ERR_SMMU_FAULT) {
        ncm->faulted = true;
        ncm->smmuFaultCount += 1u;
        return TB376FC_USBNCM_ERR_SMMU_FAULT;
    }
    if (rc == TB376FC_USB_ERR_NOT_CONFIGURED) {
        return TB376FC_USBNCM_ERR_NOT_CONFIGURED;
    }
    return TB376FC_USBNCM_ERR_BUSY;
}

}  // namespace

// ============================================================================
// DMA Bounds, CRC-32, 24A446 ABI Metadata, Defaults
// ============================================================================
extern "C" bool tb376fcUsbNcmValidateDmaRange(uint64_t physAddr, uint64_t bytes, uint64_t alignment) {
    if (!tb376fcDwc3ValidateDmaRange(physAddr, bytes, alignment)) {
        return false;
    }
    // Strictly refuse both hard-forbidden SM8735/TB376FC physical ranges:
    // 1. disp_rdump_region [0xfc800000, 0xfd000000)
    // 2. High-DRAM reserved top [0x9f4110000, 0xa00000000)
    if (rangesOverlapU64(physAddr, bytes, TB376FC_USB_DISP_RDUMP_BEGIN, TB376FC_USB_DISP_RDUMP_END)) {
        return false;
    }
    if (rangesOverlapU64(physAddr, bytes, TB376FC_USBNCM_HIGH_DRAM_RESV_BEGIN, TB376FC_USBNCM_HIGH_DRAM_RESV_END)) {
        return false;
    }
    return true;
}

extern "C" uint32_t tb376fcUsbNcmCrc32(const uint8_t *data, size_t len) {
    return tb376fcUsbDbgCrc32(data, len);
}

extern "C" void tb376fcUsbNcmGet24A446Abi(Tb376fcUsbNcm24A446Abi *outAbi) {
    if (!outAbi) {
        return;
    }
    zeroBytes(outAbi, sizeof(*outAbi));
    // Values extracted directly from UniXNU/out/ipsw/24A446/kernelcache.decompressed
    // and pinned in usb-ncm-24A446.json.
    outAbi->collectionSlide = UINT64_C(0x1f000000000);
    outAbi->ioUsbDevCtrlMetaClass = UINT64_C(0xfffffe000bb68940);
    outAbi->ioUsbDevCtrlZtv = UINT64_C(0xfffffe00083efe80);
    outAbi->ioUsbDevCtrlC2 = UINT64_C(0xfffffe000a670f9c);
    outAbi->ioUsbDevCtrlD2 = UINT64_C(0xfffffe000a670fd4);
    outAbi->ioUsbDevCtrlInstanceSize = UINT32_C(0x448);
    outAbi->ioUsbDevCtrlTotalSlots = UINT32_C(242);
    outAbi->ioUsbDevCtrlPureSlots = UINT32_C(18);
    outAbi->ioUsbDevIfaceMetaClass = UINT64_C(0xfffffe000bb68878);
    outAbi->ioUsbDevIfaceInstanceSize = UINT32_C(0x138);
    outAbi->ioUsbDevIfaceTotalSlots = UINT32_C(199);
    outAbi->appleNcm11CtrlMetaClass = UINT64_C(0xfffffe000bb27b38);
    outAbi->appleNcm11CtrlInstanceSize = UINT32_C(0x168);
    outAbi->appleNcm11CtrlTotalSlots = UINT32_C(180);
    outAbi->appleNcm11DataMetaClass = UINT64_C(0xfffffe000bb27b10);
    outAbi->appleNcm11DataInstanceSize = UINT32_C(0x230);
    outAbi->appleNcm11DataTotalSlots = UINT32_C(255);
    outAbi->ioEthCtrlMetaClass = UINT64_C(0xfffffe000bb620e8);
    outAbi->ioEthCtrlInstanceSize = UINT32_C(0x118);
    outAbi->ioEthCtrlTotalSlots = UINT32_C(250);
    outAbi->configTypeNcmBringup = "ncmBringup";
    outAbi->funcNcmControl = "AppleUSBNCMControl";
    outAbi->funcNcmData = "AppleUSBNCMData";
}

extern "C" void tb376fcUsbNcmDefaultParams(Tb376fcNcmNtbParams *outParams, uint32_t maxNtbSize) {
    if (!outParams) {
        return;
    }
    if (maxNtbSize < TB376FC_NCM_MIN_NTB_SIZE) {
        maxNtbSize = TB376FC_NCM_MIN_NTB_SIZE;
    }
    if (maxNtbSize > TB376FC_NCM_MAX_NTB_SIZE) {
        maxNtbSize = TB376FC_NCM_MAX_NTB_SIZE;
    }
    zeroBytes(outParams, sizeof(*outParams));
    outParams->formatsSupported = 0x0001u;  // NTB16 only
    outParams->ntbInMaxSize = maxNtbSize;
    outParams->ndpInDivisor = 4u;
    outParams->ndpInPayloadRemainder = 0u;
    outParams->ndpInAlignment = 4u;
    outParams->ntbOutMaxSize = maxNtbSize;
    outParams->ndpOutDivisor = 4u;
    outParams->ndpOutPayloadRemainder = 0u;
    outParams->ndpOutAlignment = 4u;
    outParams->ntbOutMaxDatagrams = static_cast<uint16_t>(TB376FC_NCM_MAX_DATAGRAMS_PER_NTB);
}

extern "C" void tb376fcUsbNcmDefaultMacs(uint8_t deviceMac[6], uint8_t hostMac[6]) {
    // Locally-administered unicast MACs (bit 1 set, bit 0 clear) derived for TB376FC.
    static const uint8_t kDevMac[6] = { 0x02u, 0x54u, 0x42u, 0x37u, 0x6fu, 0xc1u };
    static const uint8_t kHostMac[6] = { 0x02u, 0x54u, 0x42u, 0x37u, 0x6fu, 0xc2u };
    if (deviceMac) {
        copyBytes(deviceMac, kDevMac, 6u);
    }
    if (hostMac) {
        copyBytes(hostMac, kHostMac, 6u);
    }
}

extern "C" void tb376fcUsbNcmFormatMacHex(const uint8_t mac[6], char outHex13[13]) {
    if (!mac || !outHex13) {
        return;
    }
    static const char kHex[17] = "0123456789ABCDEF";
    for (uint32_t i = 0u; i < 6u; ++i) {
        outHex13[i * 2u] = kHex[(mac[i] >> 4) & 0xfu];
        outHex13[i * 2u + 1u] = kHex[mac[i] & 0xfu];
    }
    outHex13[12] = '\0';
}

// ============================================================================
// Ethernet Frame Encode / Decode / Packet Filtering
// ============================================================================
extern "C" int tb376fcUsbNcmEthBuildFrame(
    const uint8_t dstMac[6],
    const uint8_t srcMac[6],
    uint16_t etherType,
    const uint8_t *payload,
    uint32_t payloadLen,
    bool padToMin60,
    uint8_t *outFrame,
    uint32_t outCap,
    uint32_t *outFrameLen) {
    if (!dstMac || !srcMac || !outFrame || !outFrameLen) {
        return TB376FC_USBNCM_ERR_ARG;
    }
    if (payloadLen > 0u && !payload) {
        return TB376FC_USBNCM_ERR_ARG;
    }
    if (payloadLen > TB376FC_ETH_ABS_MAX_DATAGRAM_LEN - TB376FC_ETH_HDR_LEN) {
        return TB376FC_USBNCM_ERR_ARG;
    }

    uint32_t totalLen = TB376FC_ETH_HDR_LEN + payloadLen;
    if (padToMin60 && totalLen < TB376FC_ETH_MIN_WIRE_FRAME_LEN) {
        totalLen = TB376FC_ETH_MIN_WIRE_FRAME_LEN;
    }
    if (outCap < totalLen) {
        return TB376FC_USBNCM_ERR_TOO_SMALL;
    }

    copyBytes(outFrame + 0u, dstMac, 6u);
    copyBytes(outFrame + 6u, srcMac, 6u);
    writeBe16(outFrame + 12u, etherType);
    if (payloadLen > 0u) {
        copyBytes(outFrame + TB376FC_ETH_HDR_LEN, payload, payloadLen);
    }
    if (totalLen > TB376FC_ETH_HDR_LEN + payloadLen) {
        zeroBytes(outFrame + TB376FC_ETH_HDR_LEN + payloadLen, totalLen - (TB376FC_ETH_HDR_LEN + payloadLen));
    }
    *outFrameLen = totalLen;
    return TB376FC_USBNCM_OK;
}

extern "C" int tb376fcUsbNcmEthParseFrame(
    const uint8_t *frame,
    uint32_t frameLen,
    Tb376fcEthFrameView *outView) {
    if (!frame || !outView) {
        return TB376FC_USBNCM_ERR_ARG;
    }
    if (frameLen < TB376FC_ETH_HDR_LEN || frameLen > TB376FC_ETH_ABS_MAX_DATAGRAM_LEN) {
        return TB376FC_USBNCM_ERR_MALFORMED;
    }

    zeroBytes(outView, sizeof(*outView));
    copyBytes(outView->dstMac, frame + 0u, 6u);
    copyBytes(outView->srcMac, frame + 6u, 6u);
    const uint16_t ethType = readBe16(frame + 12u);

    if (ethType == TB376FC_ETH_TYPE_VLAN) {
        if (frameLen < TB376FC_ETH_VLAN_HDR_LEN) {
            return TB376FC_USBNCM_ERR_MALFORMED;
        }
        outView->hasVlan = true;
        outView->vlanTci = readBe16(frame + 14u);
        outView->etherType = readBe16(frame + 16u);
        outView->payload = (frameLen > TB376FC_ETH_VLAN_HDR_LEN) ? (frame + TB376FC_ETH_VLAN_HDR_LEN) : nullptr;
        outView->payloadLen = frameLen - TB376FC_ETH_VLAN_HDR_LEN;
    } else {
        outView->hasVlan = false;
        outView->vlanTci = 0u;
        outView->etherType = ethType;
        outView->payload = (frameLen > TB376FC_ETH_HDR_LEN) ? (frame + TB376FC_ETH_HDR_LEN) : nullptr;
        outView->payloadLen = frameLen - TB376FC_ETH_HDR_LEN;
    }
    return TB376FC_USBNCM_OK;
}

extern "C" bool tb376fcUsbNcmEthFilterAccepts(
    uint16_t packetFilter,
    const uint8_t deviceMac[6],
    const uint8_t dstMac[6]) {
    if (!deviceMac || !dstMac) {
        return false;
    }
    if ((packetFilter & TB376FC_NCM_PKT_FILTER_PROMISCUOUS) != 0u) {
        return true;
    }
    if (isBroadcastMac(dstMac)) {
        return (packetFilter & TB376FC_NCM_PKT_FILTER_BROADCAST) != 0u;
    }
    if (isMulticastMac(dstMac)) {
        return (packetFilter & (TB376FC_NCM_PKT_FILTER_ALL_MULTICAST | TB376FC_NCM_PKT_FILTER_MULTICAST)) != 0u;
    }
    if ((packetFilter & TB376FC_NCM_PKT_FILTER_DIRECTED) != 0u && macEquals(deviceMac, dstMac)) {
        return true;
    }
    return false;
}

// ============================================================================
// CDC-NCM 1.0 NTB16 Pack / Unpack
// ============================================================================
extern "C" int tb376fcUsbNcmEncodeNtbParams(
    const Tb376fcNcmNtbParams *params,
    uint8_t *outBuf,
    uint32_t outCap,
    uint32_t *outLen) {
    if (!params || !outBuf || !outLen) {
        return TB376FC_USBNCM_ERR_ARG;
    }
    if (outCap < TB376FC_NCM_NTB_PARAMS_LEN) {
        return TB376FC_USBNCM_ERR_TOO_SMALL;
    }
    zeroBytes(outBuf, TB376FC_NCM_NTB_PARAMS_LEN);
    writeLe16(outBuf + 0u, TB376FC_NCM_NTB_PARAMS_LEN);
    writeLe16(outBuf + 2u, params->formatsSupported);
    writeLe32(outBuf + 4u, params->ntbInMaxSize);
    writeLe16(outBuf + 8u, params->ndpInDivisor);
    writeLe16(outBuf + 10u, params->ndpInPayloadRemainder);
    writeLe16(outBuf + 12u, params->ndpInAlignment);
    writeLe16(outBuf + 14u, 0u);  // wReserved
    writeLe32(outBuf + 16u, params->ntbOutMaxSize);
    writeLe16(outBuf + 20u, params->ndpOutDivisor);
    writeLe16(outBuf + 22u, params->ndpOutPayloadRemainder);
    writeLe16(outBuf + 24u, params->ndpOutAlignment);
    writeLe16(outBuf + 26u, params->ntbOutMaxDatagrams);
    *outLen = TB376FC_NCM_NTB_PARAMS_LEN;
    return TB376FC_USBNCM_OK;
}

extern "C" int tb376fcUsbNcmTxBegin(
    Tb376fcNcmTxBuilder *builder,
    uint8_t *buf,
    uint32_t bufCap,
    const Tb376fcNcmNtbParams *params,
    uint32_t activeMaxNtbSize,
    uint16_t maxDatagramSize,
    uint16_t sequence,
    bool crcMode) {
    if (!builder || !buf || !params) {
        return TB376FC_USBNCM_ERR_ARG;
    }
    if (!isPowerOfTwoU16(params->ndpInDivisor) || params->ndpInDivisor < 4u ||
        params->ndpInPayloadRemainder >= params->ndpInDivisor ||
        !isPowerOfTwoU16(params->ndpInAlignment) || params->ndpInAlignment < 4u) {
        return TB376FC_USBNCM_ERR_ARG;
    }
    uint32_t limit = activeMaxNtbSize;
    if (limit == 0u || limit > params->ntbInMaxSize) {
        limit = params->ntbInMaxSize;
    }
    if (limit > bufCap) {
        limit = bufCap;
    }
    if (limit > 0xffffu) {
        limit = 0xffffu;  // NTB16 wBlockLength is uint16_t
    }
    if (limit < TB376FC_NCM_NTH16_LEN + TB376FC_NCM_NDP16_MIN_LEN + TB376FC_ETH_MIN_FRAME_LEN) {
        return TB376FC_USBNCM_ERR_TOO_SMALL;
    }
    if (maxDatagramSize < TB376FC_ETH_MIN_FRAME_LEN || maxDatagramSize > TB376FC_ETH_ABS_MAX_DATAGRAM_LEN) {
        return TB376FC_USBNCM_ERR_ARG;
    }

    zeroBytes(builder, sizeof(*builder));
    builder->buf = buf;
    builder->bufCap = bufCap;
    builder->maxNtbSize = limit;
    builder->maxDatagramSize = maxDatagramSize;
    builder->divisor = params->ndpInDivisor;
    builder->payloadRemainder = params->ndpInPayloadRemainder;
    builder->ndpAlignment = params->ndpInAlignment;
    builder->maxDatagrams = (params->ntbOutMaxDatagrams > 0u &&
                             params->ntbOutMaxDatagrams <= TB376FC_NCM_MAX_DATAGRAMS_PER_NTB)
                                ? params->ntbOutMaxDatagrams
                                : static_cast<uint16_t>(TB376FC_NCM_MAX_DATAGRAMS_PER_NTB);
    builder->sequence = sequence;
    builder->crcMode = crcMode;
    builder->cursor = TB376FC_NCM_NTH16_LEN;
    builder->datagramCount = 0u;
    builder->active = true;
    return TB376FC_USBNCM_OK;
}

extern "C" int tb376fcUsbNcmTxAddDatagram(
    Tb376fcNcmTxBuilder *builder,
    const uint8_t *frame,
    uint32_t frameLen) {
    if (!builder || !builder->active || !frame) {
        return TB376FC_USBNCM_ERR_ARG;
    }
    if (frameLen < TB376FC_ETH_MIN_FRAME_LEN || frameLen > builder->maxDatagramSize) {
        return TB376FC_USBNCM_ERR_ARG;
    }
    if (builder->datagramCount >= builder->maxDatagrams ||
        builder->datagramCount >= TB376FC_NCM_MAX_DATAGRAMS_PER_NTB) {
        return TB376FC_USBNCM_ERR_FULL;
    }

    const uint32_t wireLen = frameLen + (builder->crcMode ? TB376FC_ETH_CRC_LEN : 0u);
    if (wireLen > 0xffffu) {
        return TB376FC_USBNCM_ERR_ARG;
    }

    const uint32_t dgramOff = alignDatagramOffset(builder->cursor, builder->divisor, builder->payloadRemainder);
    if (dgramOff > 0xffffu || dgramOff + wireLen > builder->maxNtbSize) {
        return TB376FC_USBNCM_ERR_FULL;
    }

    // Reserve exact room for tail NDP16: 8-byte header + 4*(count + 1) entries + 4-byte null terminator.
    const uint32_t afterDgram = dgramOff + wireLen;
    const uint32_t ndpOff = alignUpPow2(afterDgram, builder->ndpAlignment);
    const uint32_t ndpLen = TB376FC_NCM_NDP16_HDR_LEN + 4u * (static_cast<uint32_t>(builder->datagramCount) + 2u);
    if (ndpOff > 0xffffu || ndpOff + ndpLen > builder->maxNtbSize) {
        return TB376FC_USBNCM_ERR_FULL;
    }

    // Zero inter-datagram padding for deterministic wire output.
    if (dgramOff > builder->cursor) {
        zeroBytes(builder->buf + builder->cursor, dgramOff - builder->cursor);
    }
    copyBytes(builder->buf + dgramOff, frame, frameLen);
    if (builder->crcMode) {
        const uint32_t crc = tb376fcUsbNcmCrc32(frame, frameLen);
        writeLe32(builder->buf + dgramOff + frameLen, crc);
    }

    builder->entries[builder->datagramCount].offset = static_cast<uint16_t>(dgramOff);
    builder->entries[builder->datagramCount].length = static_cast<uint16_t>(wireLen);
    builder->datagramCount += 1u;
    builder->cursor = afterDgram;
    return TB376FC_USBNCM_OK;
}

extern "C" int tb376fcUsbNcmTxFinalize(
    Tb376fcNcmTxBuilder *builder,
    uint16_t bulkMps,
    uint32_t *outNtbLen,
    bool *outNeedsZlp) {
    if (!builder || !builder->active || !outNtbLen) {
        return TB376FC_USBNCM_ERR_ARG;
    }
    if (builder->datagramCount == 0u) {
        return TB376FC_USBNCM_ERR_STATE;
    }

    const uint32_t ndpOff = alignUpPow2(builder->cursor, builder->ndpAlignment);
    const uint32_t ndpLen = TB376FC_NCM_NDP16_HDR_LEN + 4u * (static_cast<uint32_t>(builder->datagramCount) + 1u);
    const uint32_t blockLen = ndpOff + ndpLen;
    if (blockLen > builder->maxNtbSize || blockLen > 0xffffu) {
        return TB376FC_USBNCM_ERR_FULL;
    }

    if (ndpOff > builder->cursor) {
        zeroBytes(builder->buf + builder->cursor, ndpOff - builder->cursor);
    }

    // Write 12-byte NTH16 header at offset 0.
    writeLe32(builder->buf + 0u, TB376FC_NCM_NTH16_SIG);
    writeLe16(builder->buf + 4u, TB376FC_NCM_NTH16_LEN);
    writeLe16(builder->buf + 6u, builder->sequence);
    writeLe16(builder->buf + 8u, static_cast<uint16_t>(blockLen));
    writeLe16(builder->buf + 10u, static_cast<uint16_t>(ndpOff));

    // Write NDP16 table at ndpOff.
    uint8_t *ndp = builder->buf + ndpOff;
    writeLe32(ndp + 0u, builder->crcMode ? TB376FC_NCM_NDP16_CRC_SIG : TB376FC_NCM_NDP16_NOCRC_SIG);
    writeLe16(ndp + 4u, static_cast<uint16_t>(ndpLen));
    writeLe16(ndp + 6u, 0u);  // wNextNdpIndex = 0 (single NDP16)
    for (uint32_t i = 0u; i < builder->datagramCount; ++i) {
        writeLe16(ndp + 8u + 4u * i, builder->entries[i].offset);
        writeLe16(ndp + 10u + 4u * i, builder->entries[i].length);
    }
    // Null (0, 0) terminator pair
    writeLe16(ndp + 8u + 4u * builder->datagramCount, 0u);
    writeLe16(ndp + 10u + 4u * builder->datagramCount, 0u);

    builder->active = false;
    *outNtbLen = blockLen;
    if (outNeedsZlp) {
        *outNeedsZlp = (bulkMps > 0u) && ((blockLen % bulkMps) == 0u) && (blockLen < builder->maxNtbSize);
    }
    return TB376FC_USBNCM_OK;
}

extern "C" int tb376fcUsbNcmUnpackNtb16(
    const uint8_t *ntbBuf,
    uint32_t rxBytes,
    uint16_t maxDatagramSize,
    Tb376fcNcmRxFrameFn frameCb,
    void *frameCtx,
    Tb376fcNcmUnpackInfo *outInfo) {
    if (!ntbBuf) {
        return TB376FC_USBNCM_ERR_ARG;
    }
    if (maxDatagramSize < TB376FC_ETH_MIN_FRAME_LEN || maxDatagramSize > TB376FC_ETH_ABS_MAX_DATAGRAM_LEN) {
        return TB376FC_USBNCM_ERR_ARG;
    }
    if (rxBytes < TB376FC_NCM_NTH16_LEN + TB376FC_NCM_NDP16_MIN_LEN) {
        return TB376FC_USBNCM_ERR_MALFORMED;
    }

    const uint32_t nthSig = readLe32(ntbBuf + 0u);
    const uint16_t hdrLen = readLe16(ntbBuf + 4u);
    const uint16_t seq = readLe16(ntbBuf + 6u);
    const uint16_t blockLen = readLe16(ntbBuf + 8u);
    const uint16_t firstNdpOff = readLe16(ntbBuf + 10u);

    if (nthSig != TB376FC_NCM_NTH16_SIG ||
        hdrLen != TB376FC_NCM_NTH16_LEN ||
        blockLen < TB376FC_NCM_NTH16_LEN + TB376FC_NCM_NDP16_MIN_LEN ||
        static_cast<uint32_t>(blockLen) > rxBytes ||
        firstNdpOff < TB376FC_NCM_NTH16_LEN ||
        (firstNdpOff & 3u) != 0u) {
        return TB376FC_USBNCM_ERR_MALFORMED;
    }

    struct NdpDesc {
        uint32_t begin;
        uint32_t end;
        bool hasCrc;
    };
    NdpDesc ndps[TB376FC_NCM_MAX_NDP_CHAIN];
    uint32_t ndpCount = 0u;

    // Pass 1: Walk & validate the NDP16 chain (cycle-proof and overlap-proof).
    uint32_t curNdpOff = firstNdpOff;
    while (curNdpOff != 0u) {
        if (ndpCount >= TB376FC_NCM_MAX_NDP_CHAIN) {
            return TB376FC_USBNCM_ERR_MALFORMED;
        }
        if (curNdpOff < TB376FC_NCM_NTH16_LEN ||
            (curNdpOff & 3u) != 0u ||
            curNdpOff + TB376FC_NCM_NDP16_MIN_LEN > static_cast<uint32_t>(blockLen)) {
            return TB376FC_USBNCM_ERR_MALFORMED;
        }

        const uint32_t ndpSig = readLe32(ntbBuf + curNdpOff + 0u);
        const uint16_t ndpLen = readLe16(ntbBuf + curNdpOff + 4u);
        const uint16_t nextNdpOff = readLe16(ntbBuf + curNdpOff + 6u);

        bool hasCrc = false;
        if (ndpSig == TB376FC_NCM_NDP16_NOCRC_SIG) {
            hasCrc = false;
        } else if (ndpSig == TB376FC_NCM_NDP16_CRC_SIG) {
            hasCrc = true;
        } else {
            return TB376FC_USBNCM_ERR_MALFORMED;
        }

        if (ndpLen < TB376FC_NCM_NDP16_MIN_LEN ||
            (ndpLen & 3u) != 0u ||
            curNdpOff + static_cast<uint32_t>(ndpLen) > static_cast<uint32_t>(blockLen)) {
            return TB376FC_USBNCM_ERR_MALFORMED;
        }

        const uint32_t ndpEnd = curNdpOff + static_cast<uint32_t>(ndpLen);
        for (uint32_t prev = 0u; prev < ndpCount; ++prev) {
            if (spansOverlapU32(curNdpOff, ndpEnd, ndps[prev].begin, ndps[prev].end)) {
                return TB376FC_USBNCM_ERR_MALFORMED;
            }
        }

        ndps[ndpCount].begin = curNdpOff;
        ndps[ndpCount].end = ndpEnd;
        ndps[ndpCount].hasCrc = hasCrc;
        ndpCount += 1u;
        curNdpOff = nextNdpOff;
    }

    // Pass 2 (validate) + Pass 3 (deliver) for atomic all-or-nothing datagram delivery.
    uint32_t totalDatagrams = 0u;
    bool anyCrc = false;
    for (int pass = 0; pass < 2; ++pass) {
        const bool deliver = (pass == 1);
        uint32_t countThisPass = 0u;

        for (uint32_t n = 0u; n < ndpCount; ++n) {
            const uint32_t ndpBegin = ndps[n].begin;
            const uint32_t ndpEnd = ndps[n].end;
            const bool hasCrc = ndps[n].hasCrc;
            if (hasCrc) {
                anyCrc = true;
            }

            bool foundTerminator = false;
            for (uint32_t pos = ndpBegin + TB376FC_NCM_NDP16_HDR_LEN; pos + 4u <= ndpEnd; pos += 4u) {
                const uint16_t dIdx = readLe16(ntbBuf + pos + 0u);
                const uint16_t dLen = readLe16(ntbBuf + pos + 2u);
                if (dIdx == 0u && dLen == 0u) {
                    foundTerminator = true;
                    break;
                }
                if (dIdx == 0u || dLen == 0u) {
                    return TB376FC_USBNCM_ERR_MALFORMED;
                }

                const uint32_t dBegin = static_cast<uint32_t>(dIdx);
                const uint32_t dWireLen = static_cast<uint32_t>(dLen);
                if (dBegin < TB376FC_NCM_NTH16_LEN ||
                    dBegin + dWireLen > static_cast<uint32_t>(blockLen)) {
                    return TB376FC_USBNCM_ERR_MALFORMED;
                }
                const uint32_t dEnd = dBegin + dWireLen;

                // Datagram must not overlap any NDP16 table in the block.
                for (uint32_t k = 0u; k < ndpCount; ++k) {
                    if (spansOverlapU32(dBegin, dEnd, ndps[k].begin, ndps[k].end)) {
                        return TB376FC_USBNCM_ERR_MALFORMED;
                    }
                }

                uint32_t ethLen = dWireLen;
                if (hasCrc) {
                    if (dWireLen < TB376FC_ETH_MIN_FRAME_LEN + TB376FC_ETH_CRC_LEN) {
                        return TB376FC_USBNCM_ERR_MALFORMED;
                    }
                    ethLen = dWireLen - TB376FC_ETH_CRC_LEN;
                    if (!deliver) {
                        const uint32_t expectedCrc = readLe32(ntbBuf + dBegin + ethLen);
                        const uint32_t computedCrc = tb376fcUsbNcmCrc32(ntbBuf + dBegin, ethLen);
                        if (computedCrc != expectedCrc) {
                            return TB376FC_USBNCM_ERR_BAD_CRC;
                        }
                    }
                }

                if (ethLen < TB376FC_ETH_MIN_FRAME_LEN || ethLen > static_cast<uint32_t>(maxDatagramSize)) {
                    return TB376FC_USBNCM_ERR_MALFORMED;
                }

                countThisPass += 1u;
                if (countThisPass > TB376FC_NCM_MAX_DATAGRAMS_PER_NTB * TB376FC_NCM_MAX_NDP_CHAIN) {
                    return TB376FC_USBNCM_ERR_MALFORMED;
                }

                if (deliver && frameCb) {
                    frameCb(frameCtx, ntbBuf + dBegin, ethLen, seq);
                }
            }
            if (!foundTerminator) {
                return TB376FC_USBNCM_ERR_MALFORMED;
            }
        }
        totalDatagrams = countThisPass;
    }

    if (outInfo) {
        outInfo->sequence = seq;
        outInfo->blockLength = blockLen;
        outInfo->ndpCount = static_cast<uint16_t>(ndpCount);
        outInfo->datagramCount = static_cast<uint16_t>(totalDatagrams);
        outInfo->crcUsed = anyCrc;
    }
    return TB376FC_USBNCM_OK;
}

// ============================================================================
// CDC-NCM Configuration Descriptor, Control Requests & Link Notifications
// ============================================================================
extern "C" uint32_t tb376fcUsbNcmBuildConfigDescriptor(
    uint16_t bulkMps,
    bool superSpeed,
    uint8_t iMacStringIndex,
    uint8_t *outBuf,
    uint32_t outCap) {
    if (!outBuf || outCap < 112u) {
        return 0u;
    }
    if (bulkMps == 0u) {
        bulkMps = superSpeed ? UINT16_C(1024) : UINT16_C(512);
    }

    uint32_t off = 9u;  // Configuration descriptor header filled last

    // Interface Association Descriptor (IAD): groups Control IF 0 + Data IF 1 as CDC-NCM
    outBuf[off++] = 8u;
    outBuf[off++] = TB376FC_USB_DT_IAD;
    outBuf[off++] = 0u;  // bFirstInterface
    outBuf[off++] = 2u;  // bInterfaceCount
    outBuf[off++] = TB376FC_USB_CLASS_CDC;
    outBuf[off++] = TB376FC_USB_SUBCLASS_NCM;
    outBuf[off++] = 0u;
    outBuf[off++] = 0u;

    // Interface 0: CDC-NCM Control (no interrupt EP required when ncm-interrupt-ep-disabled or optional EP)
    outBuf[off++] = 9u;
    outBuf[off++] = TB376FC_USB_DT_INTERFACE;
    outBuf[off++] = 0u;  // bInterfaceNumber
    outBuf[off++] = 0u;  // bAlternateSetting
    outBuf[off++] = 0u;  // bNumEndpoints (control via EP0; avoids consuming extra DWC3 IN FIFO)
    outBuf[off++] = TB376FC_USB_CLASS_CDC;
    outBuf[off++] = TB376FC_USB_SUBCLASS_NCM;
    outBuf[off++] = 0u;
    outBuf[off++] = 0u;

    // CDC Header Functional Descriptor (5 bytes)
    outBuf[off++] = 5u;
    outBuf[off++] = TB376FC_USB_DT_CS_INTERFACE;
    outBuf[off++] = 0x00u;  // Header
    outBuf[off++] = 0x10u;  // bcdCDC 1.10
    outBuf[off++] = 0x01u;

    // CDC Union Functional Descriptor (5 bytes): Control IF 0, Subordinate Data IF 1
    outBuf[off++] = 5u;
    outBuf[off++] = TB376FC_USB_DT_CS_INTERFACE;
    outBuf[off++] = 0x06u;  // Union
    outBuf[off++] = 0u;     // bControlInterface
    outBuf[off++] = 1u;     // bSubordinateInterface0

    // CDC Ethernet Networking Functional Descriptor (13 bytes)
    outBuf[off++] = 13u;
    outBuf[off++] = TB376FC_USB_DT_CS_INTERFACE;
    outBuf[off++] = 0x0Fu;  // Ethernet Networking
    outBuf[off++] = iMacStringIndex;
    outBuf[off++] = 0u; outBuf[off++] = 0u; outBuf[off++] = 0u; outBuf[off++] = 0u;  // bmEthernetStatistics
    writeLe16(outBuf + off, static_cast<uint16_t>(TB376FC_ETH_DEFAULT_MAX_FRAME_LEN));
    off += 2u;
    outBuf[off++] = 0u; outBuf[off++] = 0u;  // wNumberMCFilters
    outBuf[off++] = 0u;                      // bNumberPowerFilters

    // CDC NCM Functional Descriptor (6 bytes)
    outBuf[off++] = 6u;
    outBuf[off++] = TB376FC_USB_DT_CS_INTERFACE;
    outBuf[off++] = 0x1Au;  // NCM
    outBuf[off++] = 0x00u;  // bcdNcmVersion 1.00
    outBuf[off++] = 0x01u;
    outBuf[off++] = 0x1Fu;  // bmNetworkCapabilities (filter, netaddr, maxdatagram, crcmode)

    // Interface 1 Alt 0: CDC-NCM Data (inactive, 0 endpoints per USB CDC-NCM spec)
    outBuf[off++] = 9u;
    outBuf[off++] = TB376FC_USB_DT_INTERFACE;
    outBuf[off++] = 1u;
    outBuf[off++] = 0u;
    outBuf[off++] = 0u;
    outBuf[off++] = TB376FC_USB_CLASS_CDC_DATA;
    outBuf[off++] = 0u;
    outBuf[off++] = TB376FC_USB_PROTO_NCM_NTB;
    outBuf[off++] = 0u;

    // Interface 1 Alt 1: CDC-NCM Data (active, Bulk OUT 0x01 + Bulk IN 0x81)
    outBuf[off++] = 9u;
    outBuf[off++] = TB376FC_USB_DT_INTERFACE;
    outBuf[off++] = 1u;
    outBuf[off++] = 1u;
    outBuf[off++] = 2u;
    outBuf[off++] = TB376FC_USB_CLASS_CDC_DATA;
    outBuf[off++] = 0u;
    outBuf[off++] = TB376FC_USB_PROTO_NCM_NTB;
    outBuf[off++] = 0u;

    const uint8_t eps[2] = { 0x01u, 0x81u };
    for (uint32_t i = 0u; i < 2u; ++i) {
        if (off + (superSpeed ? 13u : 7u) > outCap) {
            return 0u;
        }
        outBuf[off++] = 7u;
        outBuf[off++] = TB376FC_USB_DT_ENDPOINT;
        outBuf[off++] = eps[i];
        outBuf[off++] = 0x02u;  // Bulk
        writeLe16(outBuf + off, bulkMps);
        off += 2u;
        outBuf[off++] = 0u;
        if (superSpeed) {
            outBuf[off++] = 6u;
            outBuf[off++] = TB376FC_USB_DT_SS_EP_COMP;
            outBuf[off++] = 3u;
            outBuf[off++] = 0u;
            outBuf[off++] = 0u;
            outBuf[off++] = 0u;
        }
    }

    // Configuration Descriptor header
    outBuf[0] = 9u;
    outBuf[1] = TB376FC_USB_DT_CONFIG;
    writeLe16(outBuf + 2u, static_cast<uint16_t>(off));
    outBuf[4] = 2u;     // bNumInterfaces
    outBuf[5] = 1u;     // bConfigurationValue
    outBuf[6] = 0u;
    outBuf[7] = 0xc0u;  // Self-powered
    outBuf[8] = 250u;   // 500 mA
    return off;
}

extern "C" int tb376fcUsbNcmHandleControlRequest(
    Tb376fcUsbNcmEngine *ncm,
    const Tb376fcUsbSetupPacket *setup,
    const uint8_t *dataOut,
    uint32_t dataOutLen,
    uint8_t *dataIn,
    uint32_t dataInCap,
    uint32_t *outDataInLen) {
    if (!ncm || !ncm->initialized || !setup) {
        return TB376FC_USBNCM_ERR_ARG;
    }
    if (outDataInLen) {
        *outDataInLen = 0u;
    }
    if (ncm->readOnlyMode) {
        return TB376FC_USBNCM_ERR_READONLY;
    }

    const uint8_t reqType = setup->bmRequestType & 0x60u;  // Must be Class (0x20)
    const uint8_t recipient = setup->bmRequestType & 0x1fu;  // Must be Interface (0x01)
    const bool dirIn = (setup->bmRequestType & 0x80u) != 0u;
    if (reqType != 0x20u || recipient != 0x01u) {
        return TB376FC_USBNCM_ERR_UNSUPPORTED;
    }

    switch (setup->bRequest) {
        case TB376FC_NCM_REQ_GET_NTB_PARAMETERS: {
            if (!dirIn || setup->wValue != 0u || !dataIn || !outDataInLen) {
                return TB376FC_USBNCM_ERR_MALFORMED;
            }
            uint8_t tmp[TB376FC_NCM_NTB_PARAMS_LEN];
            uint32_t encLen = 0u;
            const int rc = tb376fcUsbNcmEncodeNtbParams(&ncm->params, tmp, sizeof(tmp), &encLen);
            if (rc != TB376FC_USBNCM_OK) {
                return rc;
            }
            const uint32_t xferLen = (setup->wLength < encLen) ? setup->wLength : encLen;
            if (dataInCap < xferLen) {
                return TB376FC_USBNCM_ERR_TOO_SMALL;
            }
            copyBytes(dataIn, tmp, xferLen);
            *outDataInLen = xferLen;
            ncm->ctrlReqsHandled += 1u;
            return TB376FC_USBNCM_OK;
        }

        case TB376FC_NCM_REQ_GET_NET_ADDRESS: {
            if (!dirIn || setup->wValue != 0u || setup->wLength < 6u || !dataIn || dataInCap < 6u || !outDataInLen) {
                return TB376FC_USBNCM_ERR_MALFORMED;
            }
            copyBytes(dataIn, ncm->deviceMac, 6u);
            *outDataInLen = 6u;
            ncm->ctrlReqsHandled += 1u;
            return TB376FC_USBNCM_OK;
        }

        case TB376FC_NCM_REQ_SET_NET_ADDRESS: {
            if (dirIn || setup->wValue != 0u || setup->wLength != 6u || !dataOut || dataOutLen < 6u) {
                return TB376FC_USBNCM_ERR_MALFORMED;
            }
            // Reject zero, broadcast, or multicast device MAC addresses.
            if (isZeroMac(dataOut) || (dataOut[0] & 0x01u) != 0u) {
                return TB376FC_USBNCM_ERR_ARG;
            }
            copyBytes(ncm->deviceMac, dataOut, 6u);
            ncm->ctrlReqsHandled += 1u;
            return TB376FC_USBNCM_OK;
        }

        case TB376FC_NCM_REQ_GET_NTB_FORMAT: {
            if (!dirIn || setup->wValue != 0u || setup->wLength < 2u || !dataIn || dataInCap < 2u || !outDataInLen) {
                return TB376FC_USBNCM_ERR_MALFORMED;
            }
            writeLe16(dataIn, 0x0000u);  // NTB16
            *outDataInLen = 2u;
            ncm->ctrlReqsHandled += 1u;
            return TB376FC_USBNCM_OK;
        }

        case TB376FC_NCM_REQ_SET_NTB_FORMAT: {
            if (dirIn || setup->wLength != 0u) {
                return TB376FC_USBNCM_ERR_MALFORMED;
            }
            if (setup->wValue != 0x0000u) {
                return TB376FC_USBNCM_ERR_UNSUPPORTED;  // Only NTB16 is supported
            }
            ncm->ctrlReqsHandled += 1u;
            return TB376FC_USBNCM_OK;
        }

        case TB376FC_NCM_REQ_GET_NTB_INPUT_SIZE: {
            if (!dirIn || setup->wValue != 0u || setup->wLength < 4u || !dataIn || dataInCap < 4u || !outDataInLen) {
                return TB376FC_USBNCM_ERR_MALFORMED;
            }
            writeLe32(dataIn, ncm->activeNtbInSize);
            *outDataInLen = 4u;
            ncm->ctrlReqsHandled += 1u;
            return TB376FC_USBNCM_OK;
        }

        case TB376FC_NCM_REQ_SET_NTB_INPUT_SIZE: {
            if (dirIn || setup->wValue != 0u || (setup->wLength != 4u && setup->wLength != 8u) || !dataOut || dataOutLen < 4u) {
                return TB376FC_USBNCM_ERR_MALFORMED;
            }
            const uint32_t reqSize = readLe32(dataOut);
            if (reqSize < TB376FC_NCM_MIN_NTB_SIZE || reqSize > ncm->params.ntbInMaxSize) {
                return TB376FC_USBNCM_ERR_ARG;
            }
            ncm->activeNtbInSize = reqSize;
            ncm->ctrlReqsHandled += 1u;
            return TB376FC_USBNCM_OK;
        }

        case TB376FC_NCM_REQ_GET_MAX_DATAGRAM_SIZE: {
            if (!dirIn || setup->wValue != 0u || setup->wLength < 2u || !dataIn || dataInCap < 2u || !outDataInLen) {
                return TB376FC_USBNCM_ERR_MALFORMED;
            }
            writeLe16(dataIn, ncm->activeMaxDatagramSize);
            *outDataInLen = 2u;
            ncm->ctrlReqsHandled += 1u;
            return TB376FC_USBNCM_OK;
        }

        case TB376FC_NCM_REQ_SET_MAX_DATAGRAM_SIZE: {
            if (dirIn || setup->wValue != 0u || setup->wLength != 2u || !dataOut || dataOutLen < 2u) {
                return TB376FC_USBNCM_ERR_MALFORMED;
            }
            const uint16_t reqMax = readLe16(dataOut);
            if (reqMax < TB376FC_ETH_MIN_WIRE_FRAME_LEN || reqMax > TB376FC_ETH_ABS_MAX_DATAGRAM_LEN) {
                return TB376FC_USBNCM_ERR_ARG;
            }
            ncm->activeMaxDatagramSize = reqMax;
            ncm->ctrlReqsHandled += 1u;
            return TB376FC_USBNCM_OK;
        }

        case TB376FC_NCM_REQ_GET_CRC_MODE: {
            if (!dirIn || setup->wValue != 0u || setup->wLength < 2u || !dataIn || dataInCap < 2u || !outDataInLen) {
                return TB376FC_USBNCM_ERR_MALFORMED;
            }
            writeLe16(dataIn, ncm->crcEnabled ? 1u : 0u);
            *outDataInLen = 2u;
            ncm->ctrlReqsHandled += 1u;
            return TB376FC_USBNCM_OK;
        }

        case TB376FC_NCM_REQ_SET_CRC_MODE: {
            if (dirIn || setup->wLength != 0u || setup->wValue > 1u) {
                return TB376FC_USBNCM_ERR_MALFORMED;
            }
            ncm->crcEnabled = (setup->wValue == 1u);
            ncm->ctrlReqsHandled += 1u;
            return TB376FC_USBNCM_OK;
        }

        case TB376FC_NCM_REQ_SET_ETH_PKT_FILTER: {
            if (dirIn || setup->wLength != 0u) {
                return TB376FC_USBNCM_ERR_MALFORMED;
            }
            ncm->packetFilter = setup->wValue;
            ncm->ctrlReqsHandled += 1u;
            return TB376FC_USBNCM_OK;
        }

        default:
            return TB376FC_USBNCM_ERR_UNSUPPORTED;
    }
}

extern "C" int tb376fcUsbNcmBuildLinkNotification(
    uint8_t ctrlIfaceNum,
    bool connected,
    uint8_t *outBuf,
    uint32_t outCap,
    uint32_t *outLen) {
    if (!outBuf || !outLen) {
        return TB376FC_USBNCM_ERR_ARG;
    }
    if (outCap < 8u) {
        return TB376FC_USBNCM_ERR_TOO_SMALL;
    }
    outBuf[0] = 0xA1u;  // Device-to-Host | Class | Interface
    outBuf[1] = TB376FC_NCM_NOTIFY_NETWORK_CONNECTION;
    writeLe16(outBuf + 2u, connected ? 1u : 0u);
    writeLe16(outBuf + 4u, ctrlIfaceNum);
    writeLe16(outBuf + 6u, 0u);
    *outLen = 8u;
    return TB376FC_USBNCM_OK;
}

extern "C" int tb376fcUsbNcmBuildSpeedNotification(
    uint8_t ctrlIfaceNum,
    uint32_t dlBitRate,
    uint32_t ulBitRate,
    uint8_t *outBuf,
    uint32_t outCap,
    uint32_t *outLen) {
    if (!outBuf || !outLen) {
        return TB376FC_USBNCM_ERR_ARG;
    }
    if (outCap < 16u) {
        return TB376FC_USBNCM_ERR_TOO_SMALL;
    }
    outBuf[0] = 0xA1u;
    outBuf[1] = TB376FC_NCM_NOTIFY_SPEED_CHANGE;
    writeLe16(outBuf + 2u, 0u);
    writeLe16(outBuf + 4u, ctrlIfaceNum);
    writeLe16(outBuf + 6u, 8u);
    writeLe32(outBuf + 8u, dlBitRate);
    writeLe32(outBuf + 12u, ulBitRate);
    *outLen = 16u;
    return TB376FC_USBNCM_OK;
}

// ============================================================================
// Strictly Read-Only Hardware Probe (ZERO MMIO WRITES)
// ============================================================================
extern "C" int tb376fcUsbNcmProbeReadOnly(const Tb376fcDwc3Ops *ops, Tb376fcUsbNcmProbeResult *out) {
    if (!ops || !ops->read32 || !out) {
        return TB376FC_USBNCM_ERR_ARG;
    }
    zeroBytes(out, sizeof(*out));
    tb376fcUsbNcmGet24A446Abi(&out->abi);

    // Strip write32 unconditionally to enforce zero MMIO writes.
    Tb376fcDwc3Ops roOps = *ops;
    roOps.write32 = nullptr;

    const int prc = tb376fcDwc3Probe(&roOps, &out->dwc3);
    out->smmuCbFsrClean =
        (out->dwc3.smmu.sgfsr == 0u) &&
        ((out->dwc3.smmu.matchedCbFsr & TB376FC_USBNCM_SMMU_CB_FSR_FAULT_MASK) == 0u);
    out->bulkEndpointsPresent = (out->dwc3.core.numEps >= 4u);
    out->readyForActive =
        (prc == TB376FC_USB_OK) &&
        out->dwc3.activeTakeoverReady &&
        out->smmuCbFsrClean &&
        out->bulkEndpointsPresent;

    if (prc == TB376FC_USB_ERR_SMMU_FAULT || !out->smmuCbFsrClean) {
        out->status = TB376FC_USBNCM_ERR_SMMU_FAULT;
        return out->status;
    }
    if (prc != TB376FC_USB_OK) {
        out->status = TB376FC_USBNCM_ERR_MMIO;
        return out->status;
    }
    out->status = TB376FC_USBNCM_OK;
    return TB376FC_USBNCM_OK;
}

// ============================================================================
// Active USB-NCM DWC3 Transport Engine
// ============================================================================
extern "C" int tb376fcUsbNcmInit(
    Tb376fcUsbNcmEngine *ncm,
    uint8_t *txBufVirt,
    uint64_t txBufPhys,
    uint32_t txBufBytes,
    uint8_t *rxBufVirt,
    uint64_t rxBufPhys,
    uint32_t rxBufBytes) {
    if (!ncm || !txBufVirt || !rxBufVirt) {
        return TB376FC_USBNCM_ERR_ARG;
    }
    if (txBufBytes < TB376FC_NCM_MIN_NTB_SIZE || rxBufBytes < TB376FC_NCM_MIN_NTB_SIZE) {
        return TB376FC_USBNCM_ERR_TOO_SMALL;
    }
    if (!tb376fcUsbNcmValidateDmaRange(txBufPhys, txBufBytes, 64ull) ||
        !tb376fcUsbNcmValidateDmaRange(rxBufPhys, rxBufBytes, 64ull)) {
        return TB376FC_USBNCM_ERR_DMA_BOUNDS;
    }

    zeroBytes(ncm, sizeof(*ncm));
    const uint32_t maxNtb = (txBufBytes < rxBufBytes) ? txBufBytes : rxBufBytes;
    tb376fcUsbNcmDefaultParams(&ncm->params, maxNtb);
    tb376fcUsbNcmDefaultMacs(ncm->deviceMac, ncm->hostMac);

    ncm->activeNtbInSize = ncm->params.ntbInMaxSize;
    ncm->activeMaxDatagramSize = static_cast<uint16_t>(TB376FC_ETH_DEFAULT_MAX_FRAME_LEN);
    ncm->packetFilter = TB376FC_NCM_PKT_FILTER_DEFAULT;
    ncm->crcEnabled = false;
    ncm->txBufVirt = txBufVirt;
    ncm->txBufPhys = txBufPhys;
    ncm->txBufBytes = txBufBytes;
    ncm->rxBufVirt = rxBufVirt;
    ncm->rxBufPhys = rxBufPhys;
    ncm->rxBufBytes = rxBufBytes;
    ncm->initialized = true;
    return TB376FC_USBNCM_OK;
}

extern "C" void tb376fcUsbNcmSetRxCallback(
    Tb376fcUsbNcmEngine *ncm,
    Tb376fcNcmRxFrameFn cb,
    void *ctx) {
    if (!ncm) {
        return;
    }
    ncm->rxFrameCb = cb;
    ncm->rxFrameCtx = ctx;
}

extern "C" int tb376fcUsbNcmAttachEngine(
    Tb376fcUsbNcmEngine *ncm,
    Tb376fcDwc3Engine *engine,
    Tb376fcUsbBulkRouter *router) {
    if (!ncm || !ncm->initialized || !engine) {
        return TB376FC_USBNCM_ERR_ARG;
    }
    if (ncm->readOnlyMode) {
        return TB376FC_USBNCM_ERR_READONLY;
    }
    if (isEngineSmmuFaulted(engine)) {
        ncm->faulted = true;
        ncm->smmuFaultCount += 1u;
        return TB376FC_USBNCM_ERR_SMMU_FAULT;
    }

    ncm->engine = engine;
    ncm->router = router;
    ncm->attached = true;
    ncm->txInFlight = false;
    ncm->rxArmed = false;
    ncm->boundConfigGen = engine->configGeneration;
    ncm->linkUp = engine->configured && (engine->ncmDataAlt == 1u);

    if (router) {
        (void)tb376fcUsbBulkRouterSetHandler(router, TB376FC_USB_PHY_EP_MUX_OUT, tb376fcUsbNcmOnBulkComplete, ncm);
        (void)tb376fcUsbBulkRouterSetHandler(router, TB376FC_USB_PHY_EP_MUX_IN, tb376fcUsbNcmOnBulkComplete, ncm);
        (void)tb376fcUsbBulkRouterAttach(router, engine);
    } else {
        tb376fcDwc3SetBulkCallback(engine, tb376fcUsbNcmOnBulkComplete, ncm);
    }
    return TB376FC_USBNCM_OK;
}

extern "C" int tb376fcUsbNcmEnqueueTxFrame(
    Tb376fcUsbNcmEngine *ncm,
    const uint8_t *frame,
    uint32_t frameLen) {
    if (!ncm || !ncm->initialized || !frame) {
        return TB376FC_USBNCM_ERR_ARG;
    }
    if (ncm->readOnlyMode) {
        return TB376FC_USBNCM_ERR_READONLY;
    }
    if (ncm->faulted) {
        return TB376FC_USBNCM_ERR_SMMU_FAULT;
    }
    if (ncm->txInFlight) {
        return TB376FC_USBNCM_ERR_BUSY;
    }
    if (!ncm->txBuilder.active) {
        const int brc = tb376fcUsbNcmTxBegin(
            &ncm->txBuilder,
            ncm->txBufVirt,
            ncm->txBufBytes,
            &ncm->params,
            ncm->activeNtbInSize,
            ncm->activeMaxDatagramSize,
            ncm->nextTxSeq,
            ncm->crcEnabled);
        if (brc != TB376FC_USBNCM_OK) {
            return brc;
        }
    }
    return tb376fcUsbNcmTxAddDatagram(&ncm->txBuilder, frame, frameLen);
}

extern "C" int tb376fcUsbNcmFlushTx(Tb376fcUsbNcmEngine *ncm) {
    if (!ncm || !ncm->initialized) {
        return TB376FC_USBNCM_ERR_STATE;
    }
    if (ncm->readOnlyMode) {
        return TB376FC_USBNCM_ERR_READONLY;
    }
    if (ncm->faulted) {
        return TB376FC_USBNCM_ERR_SMMU_FAULT;
    }
    if (!ncm->attached || !ncm->engine) {
        return TB376FC_USBNCM_ERR_STATE;
    }
    if (isEngineSmmuFaulted(ncm->engine)) {
        ncm->faulted = true;
        ncm->smmuFaultCount += 1u;
        return TB376FC_USBNCM_ERR_SMMU_FAULT;
    }
    if (ncm->boundConfigGen != ncm->engine->configGeneration) {
        ncm->boundConfigGen = ncm->engine->configGeneration;
        ncm->txInFlight = false;
        ncm->rxArmed = false;
        ncm->txBuilder.active = false;
    }
    if (!ncm->engine->configured || ncm->engine->ncmDataAlt != 1u) {
        ncm->linkUp = false;
        return TB376FC_USBNCM_ERR_NOT_CONFIGURED;
    }
    ncm->linkUp = true;
    if (ncm->txInFlight || !ncm->txBuilder.active || ncm->txBuilder.datagramCount == 0u) {
        return TB376FC_USBNCM_OK;
    }
    if (!tb376fcUsbNcmValidateDmaRange(ncm->txBufPhys, ncm->txBufBytes, 64ull)) {
        return TB376FC_USBNCM_ERR_DMA_BOUNDS;
    }

    const uint16_t bulkMps = (ncm->engine->bulkMps > 0u) ? ncm->engine->bulkMps : UINT16_C(512);
    const uint16_t framesInBatch = ncm->txBuilder.datagramCount;
    uint32_t ntbLen = 0u;
    bool needsZlp = false;
    const int frc = tb376fcUsbNcmTxFinalize(&ncm->txBuilder, bulkMps, &ntbLen, &needsZlp);
    if (frc != TB376FC_USBNCM_OK) {
        return frc;
    }
    if (needsZlp && ntbLen + 4u <= ncm->activeNtbInSize && ntbLen + 4u <= ncm->txBufBytes) {
        zeroBytes(ncm->txBufVirt + ntbLen, 4u);
        ntbLen += 4u;
        writeLe16(ncm->txBufVirt + 8u, static_cast<uint16_t>(ntbLen));
    }

    const uint32_t tag = ++ncm->nextTxTag;
    const int rc = tb376fcDwc3SubmitBulkIn(
        ncm->engine,
        TB376FC_USB_PHY_EP_MUX_IN,
        ncm->txBufVirt,
        ncm->txBufPhys,
        ntbLen,
        tag);
    if (rc == TB376FC_USB_OK) {
        ncm->txInFlight = true;
        ncm->nextTxSeq = static_cast<uint16_t>(ncm->nextTxSeq + 1u);
        ncm->txFramesSent += static_cast<uint64_t>(framesInBatch);
        return TB376FC_USBNCM_OK;
    }
    if (rc == TB376FC_USB_ERR_SMMU_FAULT) {
        ncm->faulted = true;
        ncm->smmuFaultCount += 1u;
        return TB376FC_USBNCM_ERR_SMMU_FAULT;
    }
    if (rc == TB376FC_USB_ERR_NOT_CONFIGURED) {
        ncm->txBuilder.active = true;
        return TB376FC_USBNCM_ERR_NOT_CONFIGURED;
    }
    ncm->txBuilder.active = true;
    return TB376FC_USBNCM_ERR_BUSY;
}

extern "C" int tb376fcUsbNcmPoll(Tb376fcUsbNcmEngine *ncm) {
    if (!ncm || !ncm->initialized) {
        return TB376FC_USBNCM_ERR_STATE;
    }
    if (ncm->readOnlyMode) {
        return TB376FC_USBNCM_ERR_READONLY;
    }
    if (ncm->faulted) {
        return TB376FC_USBNCM_ERR_SMMU_FAULT;
    }
    if (!ncm->attached || !ncm->engine) {
        return TB376FC_USBNCM_OK;
    }
    if (isEngineSmmuFaulted(ncm->engine)) {
        ncm->faulted = true;
        ncm->smmuFaultCount += 1u;
        return TB376FC_USBNCM_ERR_SMMU_FAULT;
    }
    if (ncm->boundConfigGen != ncm->engine->configGeneration) {
        ncm->boundConfigGen = ncm->engine->configGeneration;
        ncm->txInFlight = false;
        ncm->rxArmed = false;
        ncm->txBuilder.active = false;
    }
    if (!ncm->engine->configured || ncm->engine->ncmDataAlt != 1u) {
        ncm->linkUp = false;
        ncm->txInFlight = false;
        ncm->rxArmed = false;
        return TB376FC_USBNCM_ERR_NOT_CONFIGURED;
    }
    ncm->linkUp = true;

    const int rxRc = armNcmRxOutIfIdle(ncm);
    if (rxRc != TB376FC_USBNCM_OK) {
        return rxRc;
    }
    return tb376fcUsbNcmFlushTx(ncm);
}

extern "C" void tb376fcUsbNcmOnBulkComplete(void *ncmCtx, const Tb376fcDwc3BulkCompletion *comp) {
    if (!ncmCtx || !comp) {
        return;
    }
    Tb376fcUsbNcmEngine *ncm = static_cast<Tb376fcUsbNcmEngine *>(ncmCtx);
    if (!ncm->initialized || !ncm->attached) {
        return;
    }

    if (comp->phyEp == TB376FC_USB_PHY_EP_MUX_IN) {
        ncm->txInFlight = false;
        if (comp->status == TB376FC_USB_OK) {
            ncm->txNtbsSent += 1ull;
            ncm->txBytesSent += static_cast<uint64_t>(comp->actualBytes);
        }
        return;
    }

    if (comp->phyEp == TB376FC_USB_PHY_EP_MUX_OUT) {
        ncm->rxArmed = false;
        if (comp->status == TB376FC_USB_OK && comp->actualBytes > 0u &&
            comp->actualBytes <= ncm->rxBufBytes) {
            Tb376fcNcmUnpackInfo info;
            zeroBytes(&info, sizeof(info));
            const int urc = tb376fcUsbNcmUnpackNtb16(
                ncm->rxBufVirt,
                comp->actualBytes,
                ncm->activeMaxDatagramSize,
                rxFilterDeliverThunk,
                ncm,
                &info);
            if (urc == TB376FC_USBNCM_OK) {
                ncm->rxNtbsReceived += 1ull;
            } else if (urc == TB376FC_USBNCM_ERR_BAD_CRC) {
                ncm->rxCrcErrors += 1ull;
                ncm->rxMalformedNtbs += 1ull;
            } else {
                ncm->rxMalformedNtbs += 1ull;
            }
        }
        if (!ncm->faulted && ncm->engine && ncm->engine->configured && ncm->engine->ncmDataAlt == 1u) {
            (void)armNcmRxOutIfIdle(ncm);
        }
    }
}

extern "C" void tb376fcUsbNcmDetach(Tb376fcUsbNcmEngine *ncm) {
    if (!ncm) {
        return;
    }
    if (ncm->router) {
        (void)tb376fcUsbBulkRouterSetHandler(ncm->router, TB376FC_USB_PHY_EP_MUX_OUT, nullptr, nullptr);
        (void)tb376fcUsbBulkRouterSetHandler(ncm->router, TB376FC_USB_PHY_EP_MUX_IN, nullptr, nullptr);
    }
    ncm->engine = nullptr;
    ncm->router = nullptr;
    ncm->attached = false;
    ncm->linkUp = false;
    ncm->txInFlight = false;
    ncm->rxArmed = false;
    ncm->txBuilder.active = false;
}

// ============================================================================
// XNU arm64e Kernel Integration (Boot-Arg Gated, Fail-Closed OFF Default)
// ============================================================================
#if !defined(TB376FC_USB_HOST_TEST) || !TB376FC_USB_HOST_TEST

namespace {

struct NcmRoWindow {
    uint64_t physBase;
    uint64_t bytes;
    IODeviceMemory *mem;
    IOMemoryMap *map;
    uintptr_t virt;
};

struct NcmRoMmioCtx {
    NcmRoWindow gcc;
    NcmRoWindow smmu;
    NcmRoWindow dwc3;
    NcmRoWindow qscratch;
};

static Tb376fcUsbNcmEngine gNcmEngine;
static Tb376fcUsbNcmProbeResult gNcmLastProbe;
static IOBufferMemoryDescriptor *gNcmTxDesc = nullptr;
static IOBufferMemoryDescriptor *gNcmRxDesc = nullptr;

static bool mapNcmRoWindow(uint64_t pa, uint64_t bytes, NcmRoWindow *w) {
    w->physBase = pa;
    w->bytes = bytes;
    w->mem = IODeviceMemory::withRange(static_cast<IOPhysicalAddress>(pa), static_cast<IOPhysicalLength>(bytes));
    if (!w->mem) {
        return false;
    }
    w->map = w->mem->map(kIOMapAnywhere | kIOMapInhibitCache);
    if (!w->map) {
        OSSafeReleaseNULL(w->mem);
        return false;
    }
    w->virt = static_cast<uintptr_t>(w->map->getVirtualAddress());
    if (!w->virt || w->map->getLength() < bytes) {
        OSSafeReleaseNULL(w->map);
        OSSafeReleaseNULL(w->mem);
        w->virt = 0u;
        return false;
    }
    return true;
}

static void unmapNcmRoWindow(NcmRoWindow *w) {
    w->virt = 0u;
    OSSafeReleaseNULL(w->map);
    OSSafeReleaseNULL(w->mem);
}

static int ncmRoRead32(void *rawCtx, uint64_t pa, uint32_t *outVal) {
    const NcmRoMmioCtx *ctx = static_cast<const NcmRoMmioCtx *>(rawCtx);
    if (!ctx || !outVal) {
        return -1;
    }
    if (rangesOverlapU64(pa, 4ull, TB376FC_USB_DISP_RDUMP_BEGIN, TB376FC_USB_DISP_RDUMP_END) ||
        rangesOverlapU64(pa, 4ull, TB376FC_USBNCM_HIGH_DRAM_RESV_BEGIN, TB376FC_USBNCM_HIGH_DRAM_RESV_END)) {
        return -1;
    }
    const NcmRoWindow *wins[4] = { &ctx->gcc, &ctx->smmu, &ctx->dwc3, &ctx->qscratch };
    for (unsigned i = 0u; i < 4u; ++i) {
        const NcmRoWindow *w = wins[i];
        if (!w->virt || pa < w->physBase) {
            continue;
        }
        const uint64_t off = pa - w->physBase;
        if (off <= w->bytes - 4ull && (off & 3ull) == 0ull) {
            *outVal = *reinterpret_cast<volatile uint32_t *>(w->virt + static_cast<uintptr_t>(off));
            return 0;
        }
    }
    return -1;
}

static bool allocNcmDmaBuf(
    size_t bytes,
    IOBufferMemoryDescriptor **outDesc,
    uint8_t **outVirt,
    uint64_t *outPhys) {
    const IOOptionBits opts =
        static_cast<IOOptionBits>(kIODirectionInOut) |
        static_cast<IOOptionBits>(kIOMemoryMapperNone) |
        static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous);
    IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, opts, bytes, TB376FC_USB_DMA_PAGE_MASK);
    if (!desc) {
        return false;
    }
    if (desc->prepare() != kIOReturnSuccess) {
        desc->release();
        return false;
    }
    IOByteCount segLen = 0u;
    const addr64_t phys = desc->getPhysicalSegment(0u, &segLen, kIOMemoryMapperNone);
    uint8_t *virt = static_cast<uint8_t *>(desc->getBytesNoCopy());
    if (!virt || segLen < bytes ||
        !tb376fcUsbNcmValidateDmaRange(static_cast<uint64_t>(phys), bytes, 64ull)) {
        (void)desc->complete();
        desc->release();
        return false;
    }
    *outDesc = desc;
    *outVirt = virt;
    *outPhys = static_cast<uint64_t>(phys);
    return true;
}

static void releaseNcmDma(void) {
    if (gNcmTxDesc) {
        (void)gNcmTxDesc->complete();
        OSSafeReleaseNULL(gNcmTxDesc);
    }
    if (gNcmRxDesc) {
        (void)gNcmRxDesc->complete();
        OSSafeReleaseNULL(gNcmRxDesc);
    }
}

static bool isNcmProbeBootArgSet(void) {
    uint32_t probeArg = 0u;
    return PE_parse_boot_argn("tb376fc-usb-ncm-probe", &probeArg, sizeof(probeArg)) && probeArg == 1u;
}

static bool isNcmActiveBootArgSet(void) {
    uint32_t activeArg = 0u;
    return PE_parse_boot_argn("tb376fc-usb-ncm", &activeArg, sizeof(activeArg)) && activeArg == 1u;
}

static void syncNcmTelemetry(void) {
    tb376fc_usb_ncm_tx_frames = gNcmEngine.txFramesSent;
    tb376fc_usb_ncm_rx_frames = gNcmEngine.rxFramesDelivered;
    tb376fc_usb_ncm_rx_malformed = gNcmEngine.rxMalformedNtbs;
    tb376fc_usb_ncm_link_up = gNcmEngine.linkUp ? 1u : 0u;
    tb376fc_usb_ncm_smmu_faults = gNcmEngine.smmuFaultCount;
}

}  // namespace

extern "C" int tb376fc_usb_ncm_probe(void) {
    if (!isNcmProbeBootArgSet()) {
        return TB376FC_USBNCM_ERR_DISABLED;
    }
    tb376fc_usb_ncm_mode = 1u;

    NcmRoMmioCtx mmio;
    zeroBytes(&mmio, sizeof(mmio));
    if (!mapNcmRoWindow(TB376FC_USB_GCC_BASE, TB376FC_USB_GCC_WINDOW, &mmio.gcc) ||
        !mapNcmRoWindow(TB376FC_USB_APPS_SMMU_BASE, TB376FC_USB_APPS_SMMU_WINDOW, &mmio.smmu) ||
        !mapNcmRoWindow(TB376FC_USB_DWC3_BASE, TB376FC_USB_DWC3_WINDOW, &mmio.dwc3) ||
        !mapNcmRoWindow(TB376FC_USB_QSCRATCH_PAGE_BASE, TB376FC_USB_QSCRATCH_PAGE_WINDOW, &mmio.qscratch)) {
        unmapNcmRoWindow(&mmio.qscratch);
        unmapNcmRoWindow(&mmio.dwc3);
        unmapNcmRoWindow(&mmio.smmu);
        unmapNcmRoWindow(&mmio.gcc);
        tb376fc_usb_ncm_status = TB376FC_USBNCM_ERR_MMIO;
        return TB376FC_USBNCM_ERR_MMIO;
    }

    Tb376fcDwc3Ops roOps;
    zeroBytes(&roOps, sizeof(roOps));
    roOps.ctx = &mmio;
    roOps.read32 = ncmRoRead32;
    roOps.write32 = nullptr;  // Strictly RO: 0 MMIO writes guaranteed.

    const int rc = tb376fcUsbNcmProbeReadOnly(&roOps, &gNcmLastProbe);
    unmapNcmRoWindow(&mmio.qscratch);
    unmapNcmRoWindow(&mmio.dwc3);
    unmapNcmRoWindow(&mmio.smmu);
    unmapNcmRoWindow(&mmio.gcc);

    tb376fc_usb_ncm_status = rc;
    IOLog("[tb376fc-usb-ncm] RO probe status=%d snpsid=0x%08x eps=%u smmu_clean=%u abi_ctrl_slots=%u ready=%u\n",
          rc,
          static_cast<unsigned>(gNcmLastProbe.dwc3.core.gsnpsid),
          static_cast<unsigned>(gNcmLastProbe.dwc3.core.numEps),
          gNcmLastProbe.smmuCbFsrClean ? 1u : 0u,
          static_cast<unsigned>(gNcmLastProbe.abi.ioUsbDevCtrlTotalSlots),
          gNcmLastProbe.readyForActive ? 1u : 0u);
    return rc;
}

extern "C" int tb376fc_usb_ncm_start(void) {
    // Strictly enforce RO probe precedence: if tb376fc-usb-ncm-probe=1 is set, refuse active mode.
    if (isNcmProbeBootArgSet()) {
        return tb376fc_usb_ncm_probe();
    }
    if (!isNcmActiveBootArgSet()) {
        tb376fc_usb_ncm_mode = 0u;
        tb376fc_usb_ncm_status = TB376FC_USBNCM_ERR_DISABLED;
        return TB376FC_USBNCM_ERR_DISABLED;
    }

    tb376fc_usb_ncm_mode = 2u;
    releaseNcmDma();

    uint8_t *txVirt = nullptr;
    uint64_t txPhys = 0ull;
    uint8_t *rxVirt = nullptr;
    uint64_t rxPhys = 0ull;
    if (!allocNcmDmaBuf(TB376FC_NCM_DEFAULT_NTB_SIZE, &gNcmTxDesc, &txVirt, &txPhys) ||
        !allocNcmDmaBuf(TB376FC_NCM_DEFAULT_NTB_SIZE, &gNcmRxDesc, &rxVirt, &rxPhys)) {
        releaseNcmDma();
        tb376fc_usb_ncm_status = TB376FC_USBNCM_ERR_NOMEM;
        return TB376FC_USBNCM_ERR_NOMEM;
    }

    const int rc = tb376fcUsbNcmInit(
        &gNcmEngine,
        txVirt, txPhys, TB376FC_NCM_DEFAULT_NTB_SIZE,
        rxVirt, rxPhys, TB376FC_NCM_DEFAULT_NTB_SIZE);
    if (rc != TB376FC_USBNCM_OK) {
        releaseNcmDma();
        tb376fc_usb_ncm_status = rc;
        return rc;
    }

    char macHex[13];
    tb376fcUsbNcmFormatMacHex(gNcmEngine.deviceMac, macHex);
    tb376fc_usb_ncm_status = TB376FC_USBNCM_OK;
    syncNcmTelemetry();
    IOLog("[tb376fc-usb-ncm] active ntb=%uB tx_pa=0x%llx rx_pa=0x%llx mac=%s\n",
          static_cast<unsigned>(TB376FC_NCM_DEFAULT_NTB_SIZE),
          static_cast<unsigned long long>(txPhys),
          static_cast<unsigned long long>(rxPhys),
          macHex);
    return TB376FC_USBNCM_OK;
}

extern "C" int tb376fc_usb_ncm_bind_engine(Tb376fcDwc3Engine *engine, Tb376fcUsbBulkRouter *router) {
    if (tb376fc_usb_ncm_mode != 2u || !gNcmEngine.initialized) {
        return TB376FC_USBNCM_ERR_DISABLED;
    }
    const int rc = tb376fcUsbNcmAttachEngine(&gNcmEngine, engine, router);
    syncNcmTelemetry();
    return rc;
}

extern "C" int tb376fc_usb_ncm_tx_frame(const uint8_t *frame, uint32_t frameLen) {
    if (tb376fc_usb_ncm_mode != 2u || !gNcmEngine.initialized) {
        return TB376FC_USBNCM_ERR_DISABLED;
    }
    const int rc = tb376fcUsbNcmEnqueueTxFrame(&gNcmEngine, frame, frameLen);
    syncNcmTelemetry();
    return rc;
}

extern "C" int tb376fc_usb_ncm_poll(void) {
    if (tb376fc_usb_ncm_mode != 2u || !gNcmEngine.initialized) {
        return TB376FC_USBNCM_ERR_DISABLED;
    }
    const int rc = tb376fcUsbNcmPoll(&gNcmEngine);
    syncNcmTelemetry();
    return rc;
}

extern "C" Tb376fcUsbNcmEngine *tb376fc_usb_ncm_get_engine(void) {
    return gNcmEngine.initialized ? &gNcmEngine : nullptr;
}

extern "C" int tb376fc_usb_ncm_handle_ep0(
    const Tb376fcUsbSetupPacket *setup,
    const uint8_t *dataOut,
    uint32_t dataOutLen,
    uint8_t *dataIn,
    uint32_t dataInCap,
    uint32_t *outDataInLen) {
    if (tb376fc_usb_ncm_mode != 2u || !gNcmEngine.initialized) {
        return TB376FC_USBNCM_ERR_DISABLED;
    }
    const int rc = tb376fcUsbNcmHandleControlRequest(
        &gNcmEngine, setup, dataOut, dataOutLen, dataIn, dataInCap, outDataInLen);
    syncNcmTelemetry();
    return rc;
}

extern "C" void tb376fc_usb_ncm_on_alt_setting(uint8_t altSetting) {
    if (!gNcmEngine.initialized) return;
    gNcmEngine.txInFlight = false;
    gNcmEngine.rxArmed = false;
    gNcmEngine.txBuilder.active = false;
    gNcmEngine.linkUp = (altSetting == 1u);
    syncNcmTelemetry();
    IOLog("[tb376fc-usb-ncm] data_if alt=%u link=%u ctrl_reqs=%u\n",
          static_cast<unsigned>(altSetting),
          gNcmEngine.linkUp ? 1u : 0u,
          static_cast<unsigned>(gNcmEngine.ctrlReqsHandled));
}

extern "C" int tb376fc_usb_ncm_stop(void) {
    tb376fcUsbNcmDetach(&gNcmEngine);
    gNcmEngine.initialized = false;
    releaseNcmDma();
    tb376fc_usb_ncm_mode = 0u;
    tb376fc_usb_ncm_status = TB376FC_USBNCM_ERR_DISABLED;
    syncNcmTelemetry();
    return TB376FC_USBNCM_OK;
}

#else  // TB376FC_USB_HOST_TEST

extern "C" int tb376fc_usb_ncm_probe(void) {
    return TB376FC_USBNCM_ERR_DISABLED;
}

extern "C" int tb376fc_usb_ncm_start(void) {
    return TB376FC_USBNCM_ERR_DISABLED;
}

extern "C" int tb376fc_usb_ncm_bind_engine(Tb376fcDwc3Engine *engine, Tb376fcUsbBulkRouter *router) {
    (void)engine;
    (void)router;
    return TB376FC_USBNCM_ERR_DISABLED;
}

extern "C" int tb376fc_usb_ncm_tx_frame(const uint8_t *frame, uint32_t frameLen) {
    (void)frame;
    (void)frameLen;
    return TB376FC_USBNCM_ERR_DISABLED;
}

extern "C" int tb376fc_usb_ncm_poll(void) {
    return TB376FC_USBNCM_ERR_DISABLED;
}

extern "C" int tb376fc_usb_ncm_stop(void) {
    return TB376FC_USBNCM_ERR_DISABLED;
}

extern "C" __attribute__((weak)) int tb376fc_usb_ncm_handle_ep0(
    const Tb376fcUsbSetupPacket *setup,
    const uint8_t *dataOut,
    uint32_t dataOutLen,
    uint8_t *dataIn,
    uint32_t dataInCap,
    uint32_t *outDataInLen) {
    (void)setup;
    (void)dataOut;
    (void)dataOutLen;
    (void)dataIn;
    (void)dataInCap;
    if (outDataInLen) *outDataInLen = 0u;
    return TB376FC_USBNCM_ERR_DISABLED;
}

extern "C" __attribute__((weak)) void tb376fc_usb_ncm_on_alt_setting(uint8_t altSetting) {
    (void)altSetting;
}

#endif  // TB376FC_USB_HOST_TEST
