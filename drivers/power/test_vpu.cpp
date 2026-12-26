/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Host ASan+UBSan Unit & Iris 3.3 Firmware Simulator Test Suite.
 */
#include "Tb376fcVpu.h"
#include "Tb376fcStandbyTier1.h"

#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {

struct FakeVpuHw {
    uint32_t mvs0cGdscr = TB376FC_VPU_GDSCR_SW_COLLAPSE;
    uint32_t mvs0Gdscr = TB376FC_VPU_GDSCR_SW_COLLAPSE;
    uint32_t mvs0cCbcr = TB376FC_VPU_CBCR_CLK_OFF_MASK;
    uint32_t mvs0Cbcr = TB376FC_VPU_CBCR_CLK_OFF_MASK;
    uint32_t hwVersion = 0x33000001u;
    uint32_t ctrlStatus = 0u;
    uint32_t tzCpuStatus = 0u;
    uint32_t corePwrCtrl = 0u;
    uint32_t corePwrCtrlPreMvs0Writes = 0u;
    uint32_t corePwrStatReads = 0u;
    uint32_t gccAxi0Cbcr = TB376FC_VPU_CBCR_CLK_OFF_MASK;
    uint32_t axiResetPulses = 0u;
    uint32_t mvs0cResetPulses = 0u;
    uint32_t mvs0ResetPulses = 0u;
    uint32_t mvs0ResetPulsesWhileOn = 0u;
    uint32_t mvs0ResetPulsesWhileClocked = 0u;
    uint32_t mvs0cBcr = 0u;
    uint32_t mvs0Bcr = 0u;
    uint32_t mvs0cBcrPulses = 0u;
    uint32_t mvs0BcrPulses = 0u;
    uint32_t mvs0cRetainAtOffAres = 0xffffffffu;
    uint32_t mvs0RetainAtOffAres = 0xffffffffu;
    uint32_t lastHfiSfrAddr = 0u;
    uint32_t lastHfiMmapBufAddr = 0xffffffffu;
    uint32_t hfiMmapBufWrites = 0u;
    bool axiResetAsserted = false;
    bool mvs0cResetAsserted = false;
    bool mvs0ResetAsserted = false;
    bool mvs0ResetAssertedWhileOn = false;
    bool mvs0ResetAssertedWhileClocked = false;
    bool mvs0cBcrAsserted = false;
    bool mvs0BcrAsserted = false;
    uint32_t vcodecIdleReq = 0u;
    uint32_t cpuNocLpiCtrl = 0u;
    uint32_t nocSbIdlePolls = 0u;
    uint32_t nocSbBusyRemaining = 0u;
    uint32_t nocErrLogMask = 0u;
    uint32_t syncRstWritesBeforePasAuth = 0u;
    uint32_t intrMaskWritesBeforePasAuth = 0u;
    uint32_t syncRstWritesAfterPasAuth = 0u;
    uint32_t lastResetDeassertUdelay = 0u;
    bool awaitingPostResetDeassertDelay = false;
    uint32_t postDeassertDelayBeforeAonXoUs = 0u;
    bool injectFwLastEmptyRaw = false;
    uint32_t injectFwLastEmptyRawCount = 0u;
    bool injectPscLastEmptyRaw = false;
    uint32_t pendingPostPscFwLastFlushes = 0u;
    bool pendingDecodedRawAfterRequeue = false;
    uint32_t pendingRawSid = 0u;
    Tb376fcVpuHfiBuffer pendingRawTemplate{};
    uint32_t rawBufQueuedCount = 0u;
    size_t maxUcCacheCleanBytes = 0u;
    uint32_t aonMvpLpiCtrl = 0u;
    uint32_t aonMvpLpiSetCount = 0u;
    uint32_t aonMvpLpiClearCount = 0u;
    uint32_t ahbBridgeRstStage = 0u;
    uint32_t ahbBridgeRstCount = 0u;
    bool aonMvpLpiHangsVcodec = true;
    bool seenPcPrep = false;
    uint32_t vcodecReads = 0u;
    uint32_t vcodecWrites = 0u;
    uint32_t doorbells = 0u;
    uint32_t smcInit = 0u;
    uint32_t smcMem = 0u;
    uint32_t smcAuth = 0u;
    uint32_t smcMpv = 0u;
    uint32_t smcShut = 0u;
    bool injectPscOnDecode = true;
    uint32_t pscInjectWidth = 1280u;
    uint32_t pscInjectHeight = 720u;
    Tb376fcVpuHfiRings *simRings = nullptr;
    Tb376fcVpuMmioOps *simMmio = nullptr;
    uint32_t simRespSeq = 100u;
    uint32_t internalBufMask = 0u;
    uint32_t dpbBufCount = 0u;
    std::vector<uint32_t> dpbIndicesSeen;
    std::vector<uint32_t> dpbSizesSeen;
    uint32_t openCmds = 0u;
    bool seenPersistPortBs = false;
    bool seenSubInProp = false;
    bool seenSubOutProp = false;
    bool seenDeliveryMode = false;
    bool seenStartRaw = false;
    bool seenComvBufCount = false;
    bool seenDecodeOrderProp = false;
    uint32_t lastDecodeOrderVal = 0u;
    uint32_t resumeCmds = 0u;
    bool injectSplitPscDuplicate = false;
    bool injectSessionErrWithDbgq = false;
    bool seenCropOffsets64 = false;
    bool seenLinearStride64 = false;
    bool seenRawBufFlags = false;
    bool seenBsBufFlags = false;
    bool failCloseAck = false;
    bool failStopAck = false;
    bool failPasMem = false;
    bool failPasAuth = false;
    bool failMemProtect = false;
    bool dropDecodeReply = false;
    bool injectEmptyEosRaw = false;
    uint32_t closeCmds = 0u;
    uint32_t stopRawCmds = 0u;
    uint32_t stopBsCmds = 0u;
    uint32_t smmuMapCalls = 0u;
    uint32_t smmuUnmapCalls = 0u;
    /* Lucid Evo VIDEO_CC_PLL0 + MVS0 RCG simulation */
    uint32_t pll0Mode = 0u;
    uint32_t pll0Opmode = 0u;
    uint32_t pll0LVal = 0u;
    uint32_t pll0AlphaVal = 0u;
    uint32_t pll0UserCtl = 0u;
    uint32_t pll0UserCtlU = 0u;
    uint32_t pll0CfgCtl = 0u;
    uint32_t pll0CfgCtlU = 0u;
    uint32_t pll0CfgCtlU1 = 0u;
    uint32_t mvs0CfgRcgr = 0u;
    uint32_t mvs0CmdRcgrUpdates = 0u;
    bool pll0FailLock = false;
    uint32_t pll0EnableCount = 0u;
    uint32_t pll0DisableCount = 0u;
    /* Codec / scratch / multi-frame / BS-done inspection */
    std::vector<uint32_t> lastSubMode1Props;
    std::vector<uint32_t> lastSubOutProps;
    uint32_t lastPropProfile = 0xffffffffu;
    uint32_t lastPropLevel = 0xffffffffu;
    uint32_t lastPropTier = 0xffffffffu;
    uint32_t lastPropBitDepth = 0u;
    uint32_t lastComvCount = 0u;
    uint32_t lastBinSize = 0u;
    uint32_t lastComvSize = 0u;
    uint32_t lastNonComvSize = 0u;
    uint32_t lastLineSize = 0u;
    uint32_t lastPersistSize = 0u;
    uint32_t linearStrideWrites = 0u;
    bool seenProp120 = false;
    bool seenProp128 = false;
    uint32_t pscInjectMinOutBufs = 0u;
    bool pscInjectCrop = false;
    uint32_t pscCropLeft = 0u;
    uint32_t pscCropTop = 0u;
    uint32_t pscCropRight = 0u;
    uint32_t pscCropBottom = 0u;
    uint32_t lastCropWord0 = 0xffffffffu;
    uint32_t lastCropWord1 = 0xffffffffu;
    bool emitBsDoneBeforeRaw = false;
    bool emitBsDoneAfterRaw = false;
    bool bundleBsAndRawDone = false;
    uint32_t bsDoneSentCount = 0u;
    /* Streaming B-frame DPB hold + HFI_CMD_DRAIN simulation */
    bool bframeReorderMode = false;
    uint32_t bframeHoldDepth = 0u;
    uint32_t drainCmds = 0u;
    bool rawSlotAvailable = false;
    uint32_t rawSlotSid = 0u;
    Tb376fcVpuHfiBuffer rawSlotBuf{};
    std::vector<uint64_t> hwDpbPtsQueue;
    bool hwDraining = false;

    void emitOneBframeRawIfReady() {
        if (!bframeReorderMode || !rawSlotAvailable || !simRings) return;
        const bool canEmit = hwDraining ? !hwDpbPtsQueue.empty()
                                        : (hwDpbPtsQueue.size() > bframeHoldDepth);
        uint8_t rspBuf[512];
        if (canEmit) {
            /* Pop lowest PTS from DPB (mimicking Iris 3.3 display-order reorder) */
            size_t minIdx = 0u;
            for (size_t i = 1u; i < hwDpbPtsQueue.size(); ++i) {
                if (hwDpbPtsQueue[i] < hwDpbPtsQueue[minIdx]) minIdx = i;
            }
            const uint64_t emitPts = hwDpbPtsQueue[minIdx];
            hwDpbPtsQueue.erase(hwDpbPtsQueue.begin() + static_cast<ptrdiff_t>(minIdx));
            Tb376fcVpuHfiBuffer out = rawSlotBuf;
            out.type = TB376FC_VPU_HFI_BUF_RAW;
            out.data_size = 1382400u;
            out.timestamp = emitPts;
            out.flags = TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME;
            rawSlotAvailable = false;
            const uint32_t hdrId = simRespSeq++;
            const uint32_t pktId = simRespSeq++;
            assert(tb376fc_iris_vpu_hfi_build_buffer(
                       rspBuf, sizeof(rspBuf), rawSlotSid, hdrId, pktId,
                       TB376FC_VPU_HFI_PORT_RAW, &out) == TB376FC_VPU_OK);
            auto *rh = reinterpret_cast<Tb376fcVpuHfiHeader *>(rspBuf);
            assert(tb376fc_iris_vpu_hfi_queue_push(
                       simRings, TB376FC_VPU_HFI_QID_MSGQ, rspBuf, rh->size, nullptr) == TB376FC_VPU_OK);
        } else if (hwDraining && hwDpbPtsQueue.empty()) {
            Tb376fcVpuHfiBuffer eosRaw = rawSlotBuf;
            eosRaw.type = TB376FC_VPU_HFI_BUF_RAW;
            eosRaw.data_size = 0u;
            eosRaw.timestamp = 0ull;
            eosRaw.flags = TB376FC_VPU_HFI_BUF_FLAG_WIRE_EOS | TB376FC_VPU_HFI_BUF_FLAG_FW_LAST;
            rawSlotAvailable = false;
            hwDraining = false;
            const uint32_t hdrId = simRespSeq++;
            const uint32_t pktId = simRespSeq++;
            assert(tb376fc_iris_vpu_hfi_build_buffer(
                       rspBuf, sizeof(rspBuf), rawSlotSid, hdrId, pktId,
                       TB376FC_VPU_HFI_PORT_RAW, &eosRaw) == TB376FC_VPU_OK);
            auto *rh = reinterpret_cast<Tb376fcVpuHfiHeader *>(rspBuf);
            assert(tb376fc_iris_vpu_hfi_queue_push(
                       simRings, TB376FC_VPU_HFI_QID_MSGQ, rspBuf, rh->size, nullptr) == TB376FC_VPU_OK);
        }
    }

    bool controllerClocked() const {
        return (mvs0cGdscr & TB376FC_VPU_GDSCR_PWR_ON_MASK) != 0u &&
               (mvs0cCbcr & TB376FC_VPU_CBCR_CLK_OFF_MASK) == 0u;
    }

    bool clocked() const {
        return controllerClocked() &&
               (mvs0Gdscr & TB376FC_VPU_GDSCR_PWR_ON_MASK) != 0u &&
               (mvs0Cbcr & TB376FC_VPU_CBCR_CLK_OFF_MASK) == 0u;
    }

    void processDoorbell() {
        if (!simRings || !simRings->initialized) return;
        uint8_t cmdBuf[TB376FC_VPU_HFI_MAX_PACKET_BYTES];
        uint32_t cmdBytes = 0u;
        while (tb376fc_iris_vpu_hfi_queue_pop(
                   simRings, TB376FC_VPU_HFI_QID_CMDQ, cmdBuf, sizeof(cmdBuf), &cmdBytes, nullptr) == TB376FC_VPU_OK) {
            Tb376fcVpuHfiParsedMsg m;
            assert(tb376fc_iris_vpu_hfi_parse_msg(cmdBuf, cmdBytes, &m) == TB376FC_VPU_OK);
            uint8_t rspBuf[512];
            if (m.primary_type == TB376FC_VPU_PC_HFI_CMD_POWER_COLLAPSE) {
                seenPcPrep = true;
                ctrlStatus = TB376FC_VPU_HFI_CTRL_INIT_IDLE | TB376FC_VPU_PC_CTRL_READY_BIT;
                tzCpuStatus = 1u;
            } else if (m.primary_type == TB376FC_VPU_HFI_CMD_INIT || m.primary_type == TB376FC_VPU_HFI_CMD_OPEN ||
                m.primary_type == TB376FC_VPU_HFI_CMD_SUBSCRIBE_MODE || m.primary_type == TB376FC_VPU_HFI_CMD_DELIVERY_MODE ||
                m.primary_type == TB376FC_VPU_HFI_CMD_START || m.primary_type == TB376FC_VPU_HFI_CMD_DRAIN ||
                m.primary_type == TB376FC_VPU_HFI_CMD_STOP || m.primary_type == TB376FC_VPU_HFI_CMD_CLOSE) {
                uint32_t rspSid = m.session_id;
                if (m.primary_type == TB376FC_VPU_HFI_CMD_CLOSE) {
                    closeCmds += 1u;
                    if (failCloseAck) {
                        continue;
                    }
                    /* All sessions closed -> FW enters IDLE + WFI ready for SYS_PC_PREP */
                    ctrlStatus = TB376FC_VPU_HFI_CTRL_INIT_IDLE | TB376FC_VPU_PC_CTRL_IDLE_BIT;
                    tzCpuStatus = 1u;
                }
                if (m.primary_type == TB376FC_VPU_HFI_CMD_STOP) {
                    if (m.primary_port == TB376FC_VPU_HFI_PORT_RAW) stopRawCmds += 1u;
                    if (m.primary_port == TB376FC_VPU_HFI_PORT_BITSTREAM) stopBsCmds += 1u;
                    if (failStopAck || (aonMvpLpiHangsVcodec && aonMvpLpiCtrl != 0u)) {
                        continue;
                    }
                }
                if (m.primary_type == TB376FC_VPU_HFI_CMD_OPEN) {
                    /* Verify exact msm_video.ko HFI_CMD_OPEN layout: header.sid=0, payload=u32 sid */
                    openCmds += 1u;
                    assert(m.session_id == 0u);
                    assert(cmdBytes >= sizeof(Tb376fcVpuHfiHeader) + sizeof(Tb376fcVpuHfiPacket) + 4u);
                    std::memcpy(&rspSid, cmdBuf + sizeof(Tb376fcVpuHfiHeader) + sizeof(Tb376fcVpuHfiPacket), 4u);
                    assert(rspSid != 0u);
                }
                if (m.primary_type == TB376FC_VPU_HFI_CMD_SUBSCRIBE_MODE) {
                    /* Exact msm_video.ko tuna_vdec_psc_avc/input/output_properties_avc:
                     * NEVER subscribe COLOR_FORMAT (0x03000101) or unsupported 0x0300018b! */
                    const size_t pOff = sizeof(Tb376fcVpuHfiHeader) + sizeof(Tb376fcVpuHfiPacket);
                    assert(cmdBytes >= pOff + 16u);
                    uint32_t subMode = 0u;
                    std::memcpy(&subMode, cmdBuf + pOff, 4u);
                    if (subMode == 1u) {
                        assert(cmdBytes >= pOff + 40u);
                        lastSubMode1Props.clear();
                    }
                    if (subMode == 2u && m.primary_port == TB376FC_VPU_HFI_PORT_BITSTREAM) seenSubInProp = true;
                    if (subMode == 2u && m.primary_port == TB376FC_VPU_HFI_PORT_RAW) {
                        seenSubOutProp = true;
                        lastSubOutProps.clear();
                    }
                    for (size_t k = pOff + 4u; k + 4u <= cmdBytes; k += 4u) {
                        uint32_t pid = 0u;
                        std::memcpy(&pid, cmdBuf + k, 4u);
                        assert(pid != TB376FC_VPU_HFI_PROP_COLOR_FORMAT);
                        assert(pid != UINT32_C(0x0300018b));
                        if (subMode == 1u) lastSubMode1Props.push_back(pid);
                        if (subMode == 2u && m.primary_port == TB376FC_VPU_HFI_PORT_RAW) lastSubOutProps.push_back(pid);
                    }
                }
                if (m.primary_type == TB376FC_VPU_HFI_CMD_DELIVERY_MODE) {
                    assert(m.primary_port == TB376FC_VPU_HFI_PORT_RAW);
                    seenDeliveryMode = true;
                }
                if (m.primary_type == TB376FC_VPU_HFI_CMD_START && m.primary_port == TB376FC_VPU_HFI_PORT_RAW) {
                    seenStartRaw = true;
                }
                if (m.primary_type == TB376FC_VPU_HFI_CMD_DRAIN) {
                    drainCmds += 1u;
                    if (bframeReorderMode) {
                        hwDraining = true;
                        emitOneBframeRawIfReady();
                        continue;
                    }
                }
                assert(tb376fc_iris_vpu_hfi_hdr_init(rspBuf, sizeof(rspBuf), rspSid, simRespSeq++) == TB376FC_VPU_OK);
                const uint32_t rtype = (m.primary_type == TB376FC_VPU_HFI_CMD_DRAIN) ? TB376FC_VPU_HFI_INFO_DRAIN_LAST : m.primary_type;
                const uint32_t rflags = TB376FC_VPU_HFI_FLAG_FW_SUCCESS |
                    ((m.primary_type == TB376FC_VPU_HFI_CMD_OPEN) ? TB376FC_VPU_HFI_FLAG_FW_INFO : 0u);
                assert(tb376fc_iris_vpu_hfi_pkt_append(
                           rspBuf, sizeof(rspBuf), rtype, rflags,
                           TB376FC_VPU_HFI_PAYLOAD_NONE, m.primary_port, m.primary_packet_id, nullptr, 0u) == TB376FC_VPU_OK);
                auto *rh = reinterpret_cast<Tb376fcVpuHfiHeader *>(rspBuf);
                assert(tb376fc_iris_vpu_hfi_queue_push(simRings, TB376FC_VPU_HFI_QID_MSGQ, rspBuf, rh->size, nullptr) == TB376FC_VPU_OK);
            } else if (m.primary_type == TB376FC_VPU_HFI_CMD_RESUME) {
                resumeCmds += 1u;
            } else if (m.primary_type == TB376FC_VPU_HFI_PROP_DECODE_ORDER) {
                assert(m.primary_port == TB376FC_VPU_HFI_PORT_BITSTREAM);
                seenDecodeOrderProp = true;
                if (cmdBytes >= sizeof(Tb376fcVpuHfiHeader) + sizeof(Tb376fcVpuHfiPacket) + 4u) {
                    std::memcpy(&lastDecodeOrderVal, cmdBuf + sizeof(Tb376fcVpuHfiHeader) + sizeof(Tb376fcVpuHfiPacket), 4u);
                }
            } else if (m.primary_type == TB376FC_VPU_HFI_PROP_COMV_BUF_COUNT) {
                seenComvBufCount = true;
                if (cmdBytes >= sizeof(Tb376fcVpuHfiHeader) + sizeof(Tb376fcVpuHfiPacket) + 4u) {
                    std::memcpy(&lastComvCount, cmdBuf + sizeof(Tb376fcVpuHfiHeader) + sizeof(Tb376fcVpuHfiPacket), 4u);
                }
            } else if (m.primary_type == TB376FC_VPU_HFI_PROP_PROFILE ||
                       m.primary_type == TB376FC_VPU_HFI_PROP_LEVEL ||
                       m.primary_type == TB376FC_VPU_HFI_PROP_TIER ||
                       m.primary_type == TB376FC_VPU_HFI_PROP_BIT_DEPTH ||
                       m.primary_type == TB376FC_VPU_HFI_PROP_FW_MIN_COUNT ||
                       m.primary_type == TB376FC_VPU_HFI_PROP_PSC_128) {
                uint32_t pval = 0u;
                if (cmdBytes >= sizeof(Tb376fcVpuHfiHeader) + sizeof(Tb376fcVpuHfiPacket) + 4u) {
                    std::memcpy(&pval, cmdBuf + sizeof(Tb376fcVpuHfiHeader) + sizeof(Tb376fcVpuHfiPacket), 4u);
                }
                if (m.primary_type == TB376FC_VPU_HFI_PROP_PROFILE) lastPropProfile = pval;
                else if (m.primary_type == TB376FC_VPU_HFI_PROP_LEVEL) lastPropLevel = pval;
                else if (m.primary_type == TB376FC_VPU_HFI_PROP_TIER) lastPropTier = pval;
                else if (m.primary_type == TB376FC_VPU_HFI_PROP_BIT_DEPTH) lastPropBitDepth = pval;
                else if (m.primary_type == TB376FC_VPU_HFI_PROP_FW_MIN_COUNT) seenProp120 = true;
                else if (m.primary_type == TB376FC_VPU_HFI_PROP_PSC_128) seenProp128 = true;
            } else if (m.primary_type == TB376FC_VPU_HFI_PROP_CROP_OFFSETS) {
                Tb376fcVpuHfiPacket pkt{};
                std::memcpy(&pkt, cmdBuf + sizeof(Tb376fcVpuHfiHeader), sizeof(pkt));
                assert(pkt.payload_info == TB376FC_VPU_HFI_PAYLOAD_64_PACKED && pkt.size == sizeof(pkt) + 8u);
                std::memcpy(&lastCropWord0, cmdBuf + sizeof(Tb376fcVpuHfiHeader) + sizeof(pkt), 4u);
                std::memcpy(&lastCropWord1, cmdBuf + sizeof(Tb376fcVpuHfiHeader) + sizeof(pkt) + 4u, 4u);
                seenCropOffsets64 = true;
            } else if (m.primary_type == TB376FC_VPU_HFI_PROP_LINEAR_STRIDE) {
                Tb376fcVpuHfiPacket pkt{};
                std::memcpy(&pkt, cmdBuf + sizeof(Tb376fcVpuHfiHeader), sizeof(pkt));
                assert(pkt.payload_info == TB376FC_VPU_HFI_PAYLOAD_U64 && pkt.size == sizeof(pkt) + 8u);
                seenLinearStride64 = true;
                linearStrideWrites += 1u;
            } else if (m.primary_type == TB376FC_VPU_HFI_CMD_BUFFER && m.has_buffer_done &&
                       m.done_buf.type == TB376FC_VPU_HFI_BUF_DPB) {
                assert(m.primary_port == TB376FC_VPU_HFI_PORT_RAW);
                assert(seenStartRaw);
                assert((m.done_buf.flags & TB376FC_VPU_HFI_BUF_FLAG_CB_NON_SEC_PXL) != 0u);
                dpbBufCount += 1u;
                dpbIndicesSeen.push_back(m.done_buf.index);
                dpbSizesSeen.push_back(m.done_buf.buffer_size);
            } else if (m.primary_type == TB376FC_VPU_HFI_CMD_BUFFER && m.has_buffer_done &&
                       m.done_buf.type >= TB376FC_VPU_HFI_BUF_BIN &&
                       m.done_buf.type <= TB376FC_VPU_HFI_BUF_PERSIST) {
                assert((m.done_buf.flags & TB376FC_VPU_HFI_BUF_FLAG_CB_NON_SECURE) != 0u);
                internalBufMask |= (1u << m.done_buf.type);
                if (m.done_buf.type == TB376FC_VPU_HFI_BUF_BIN) lastBinSize = m.done_buf.buffer_size;
                else if (m.done_buf.type == TB376FC_VPU_HFI_BUF_COMV) lastComvSize = m.done_buf.buffer_size;
                else if (m.done_buf.type == TB376FC_VPU_HFI_BUF_NON_COMV) lastNonComvSize = m.done_buf.buffer_size;
                else if (m.done_buf.type == TB376FC_VPU_HFI_BUF_LINE) lastLineSize = m.done_buf.buffer_size;
                else if (m.done_buf.type == TB376FC_VPU_HFI_BUF_PERSIST) {
                    lastPersistSize = m.done_buf.buffer_size;
                    if (m.primary_port == TB376FC_VPU_HFI_PORT_BITSTREAM) {
                        seenPersistPortBs = true;
                    }
                }
            } else if (m.primary_type == TB376FC_VPU_HFI_CMD_BUFFER && m.has_buffer_done &&
                       m.done_buf.type == TB376FC_VPU_HFI_BUF_RAW) {
                assert((m.done_buf.flags & TB376FC_VPU_HFI_BUF_FLAG_CB_NON_SEC_PXL) != 0u);
                seenRawBufFlags = true;
                rawBufQueuedCount += 1u;
                if (bframeReorderMode) {
                    rawSlotAvailable = true;
                    rawSlotSid = m.session_id;
                    rawSlotBuf = m.done_buf;
                    emitOneBframeRawIfReady();
                    continue;
                }
                if (pendingPostPscFwLastFlushes > 0u) {
                    pendingPostPscFwLastFlushes -= 1u;
                    Tb376fcVpuHfiBuffer flushed2 = pendingRawTemplate;
                    flushed2.type = TB376FC_VPU_HFI_BUF_RAW;
                    flushed2.index = m.done_buf.index;
                    flushed2.data_size = 0u;
                    flushed2.flags = TB376FC_VPU_HFI_BUF_FLAG_FW_LAST;
                    const uint32_t hdrId = simRespSeq++;
                    const uint32_t pktId = simRespSeq++;
                    assert(tb376fc_iris_vpu_hfi_build_buffer(
                               rspBuf, sizeof(rspBuf), pendingRawSid, hdrId, pktId,
                               TB376FC_VPU_HFI_PORT_RAW, &flushed2) == TB376FC_VPU_OK);
                    auto *rh = reinterpret_cast<Tb376fcVpuHfiHeader *>(rspBuf);
                    assert(tb376fc_iris_vpu_hfi_queue_push(simRings, TB376FC_VPU_HFI_QID_MSGQ, rspBuf, rh->size, nullptr) == TB376FC_VPU_OK);
                } else if (pendingDecodedRawAfterRequeue) {
                    pendingDecodedRawAfterRequeue = false;
                    Tb376fcVpuHfiBuffer decoded = pendingRawTemplate;
                    decoded.type = TB376FC_VPU_HFI_BUF_RAW;
                    decoded.index = m.done_buf.index;
                    decoded.data_size = 24576u;
                    decoded.flags = TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME;
                    const uint32_t hdrId = simRespSeq++;
                    const uint32_t pktId = simRespSeq++;
                    assert(tb376fc_iris_vpu_hfi_build_buffer(
                               rspBuf, sizeof(rspBuf), pendingRawSid, hdrId, pktId,
                               TB376FC_VPU_HFI_PORT_RAW, &decoded) == TB376FC_VPU_OK);
                    auto *rh = reinterpret_cast<Tb376fcVpuHfiHeader *>(rspBuf);
                    assert(tb376fc_iris_vpu_hfi_queue_push(simRings, TB376FC_VPU_HFI_QID_MSGQ, rspBuf, rh->size, nullptr) == TB376FC_VPU_OK);
                } else if (injectFwLastEmptyRawCount > 0u) {
                    injectFwLastEmptyRawCount -= 1u;
                    Tb376fcVpuHfiBuffer done = pendingRawTemplate;
                    done.type = TB376FC_VPU_HFI_BUF_RAW;
                    done.index = m.done_buf.index;
                    done.data_size = 0u;
                    done.flags = TB376FC_VPU_HFI_BUF_FLAG_FW_LAST;
                    const uint32_t hdrId = simRespSeq++;
                    const uint32_t pktId = simRespSeq++;
                    assert(tb376fc_iris_vpu_hfi_build_buffer(
                               rspBuf, sizeof(rspBuf), pendingRawSid, hdrId, pktId,
                               TB376FC_VPU_HFI_PORT_RAW, &done) == TB376FC_VPU_OK);
                    auto *rh = reinterpret_cast<Tb376fcVpuHfiHeader *>(rspBuf);
                    assert(tb376fc_iris_vpu_hfi_queue_push(simRings, TB376FC_VPU_HFI_QID_MSGQ, rspBuf, rh->size, nullptr) == TB376FC_VPU_OK);
                }
            } else if (m.primary_type == TB376FC_VPU_HFI_CMD_BUFFER && m.has_buffer_done &&
                       m.done_buf.type == TB376FC_VPU_HFI_BUF_BITSTREAM) {
                assert((m.done_buf.flags & TB376FC_VPU_HFI_BUF_FLAG_CB_NON_SECURE) != 0u);
                seenBsBufFlags = true;
                if (dropDecodeReply || (aonMvpLpiHangsVcodec && aonMvpLpiCtrl != 0u) || vcodecIdleReq != 0u) {
                    continue;
                }
                if (injectSessionErrWithDbgq) {
                    injectSessionErrWithDbgq = false;
                    uint8_t dbgMsg[128]{};
                    const uint32_t dbgSize = 104u;
                    std::memcpy(dbgMsg, &dbgSize, 4u);
                    static const char kDbgTxt[] = "Resume error attach internal buffers";
                    std::memcpy(dbgMsg + 64u, kDbgTxt, sizeof(kDbgTxt));
                    assert(tb376fc_iris_vpu_hfi_queue_push(
                               simRings, TB376FC_VPU_HFI_QID_DBGQ, dbgMsg, dbgSize, nullptr) == TB376FC_VPU_OK);
                    assert(tb376fc_iris_vpu_hfi_hdr_init(rspBuf, sizeof(rspBuf), m.session_id, simRespSeq++) == TB376FC_VPU_OK);
                    assert(tb376fc_iris_vpu_hfi_pkt_append(
                               rspBuf, sizeof(rspBuf), TB376FC_VPU_HFI_ERR_SESSION_INVALID,
                               TB376FC_VPU_HFI_FLAG_FW_SESS_ERR, TB376FC_VPU_HFI_PAYLOAD_NONE,
                               TB376FC_VPU_HFI_PORT_RAW, simRespSeq++, nullptr, 0u) == TB376FC_VPU_OK);
                    auto *eh = reinterpret_cast<Tb376fcVpuHfiHeader *>(rspBuf);
                    assert(tb376fc_iris_vpu_hfi_queue_push(simRings, TB376FC_VPU_HFI_QID_MSGQ, rspBuf, eh->size, nullptr) == TB376FC_VPU_OK);
                    continue;
                }
                if (injectSplitPscDuplicate) {
                    injectSplitPscDuplicate = false;
                    /* Msg 1: standalone BITSTREAM_RES + BUF_COUNT_ACTUAL=18 before PSC marker */
                    assert(tb376fc_iris_vpu_hfi_hdr_init(rspBuf, sizeof(rspBuf), m.session_id, simRespSeq++) == TB376FC_VPU_OK);
                    uint32_t packed = (pscInjectWidth << 16) | (pscInjectHeight & 0xffffu);
                    assert(tb376fc_iris_vpu_hfi_pkt_append(
                               rspBuf, sizeof(rspBuf), TB376FC_VPU_HFI_PROP_BITSTREAM_RES, 0u,
                               TB376FC_VPU_HFI_PAYLOAD_32_PACKED, TB376FC_VPU_HFI_PORT_BITSTREAM, simRespSeq++, &packed, 4u) == TB376FC_VPU_OK);
                    uint32_t minOut = pscInjectMinOutBufs;
                    assert(tb376fc_iris_vpu_hfi_pkt_append(
                               rspBuf, sizeof(rspBuf), TB376FC_VPU_HFI_PROP_BUF_COUNT_ACTUAL, 0u,
                               TB376FC_VPU_HFI_PAYLOAD_U32, TB376FC_VPU_HFI_PORT_BITSTREAM, simRespSeq++, &minOut, 4u) == TB376FC_VPU_OK);
                    auto *m1 = reinterpret_cast<Tb376fcVpuHfiHeader *>(rspBuf);
                    assert(tb376fc_iris_vpu_hfi_queue_push(simRings, TB376FC_VPU_HFI_QID_MSGQ, rspBuf, m1->size, nullptr) == TB376FC_VPU_OK);

                    /* Msg 2: SETTINGS_CHANGE (0x0100000c) */
                    assert(tb376fc_iris_vpu_hfi_hdr_init(rspBuf, sizeof(rspBuf), m.session_id, simRespSeq++) == TB376FC_VPU_OK);
                    assert(tb376fc_iris_vpu_hfi_pkt_append(
                               rspBuf, sizeof(rspBuf), TB376FC_VPU_HFI_CMD_PSC_RESUME_ID, TB376FC_VPU_HFI_FLAG_FW_PSC,
                               TB376FC_VPU_HFI_PAYLOAD_NONE, TB376FC_VPU_HFI_PORT_BITSTREAM, simRespSeq++, nullptr, 0u) == TB376FC_VPU_OK);
                    auto *m2 = reinterpret_cast<Tb376fcVpuHfiHeader *>(rspBuf);
                    assert(tb376fc_iris_vpu_hfi_queue_push(simRings, TB376FC_VPU_HFI_QID_MSGQ, rspBuf, m2->size, nullptr) == TB376FC_VPU_OK);

                    /* Msg 3: Duplicate HFI_INFO_PSC_LAST (0x06000006) — must NOT trigger second RESUME! */
                    assert(tb376fc_iris_vpu_hfi_hdr_init(rspBuf, sizeof(rspBuf), m.session_id, simRespSeq++) == TB376FC_VPU_OK);
                    assert(tb376fc_iris_vpu_hfi_pkt_append(
                               rspBuf, sizeof(rspBuf), TB376FC_VPU_HFI_MSG_EVENT_NOTIFY, TB376FC_VPU_HFI_FLAG_FW_PSC,
                               TB376FC_VPU_HFI_PAYLOAD_NONE, TB376FC_VPU_HFI_PORT_RAW, simRespSeq++, nullptr, 0u) == TB376FC_VPU_OK);
                    auto *m3 = reinterpret_cast<Tb376fcVpuHfiHeader *>(rspBuf);
                    assert(tb376fc_iris_vpu_hfi_queue_push(simRings, TB376FC_VPU_HFI_QID_MSGQ, rspBuf, m3->size, nullptr) == TB376FC_VPU_OK);
                }
                if (bframeReorderMode) {
                    Tb376fcVpuHfiBuffer bsDone = m.done_buf;
                    bsDone.type = TB376FC_VPU_HFI_BUF_BITSTREAM;
                    const uint32_t bsHdr = simRespSeq++;
                    const uint32_t bsPkt = simRespSeq++;
                    assert(tb376fc_iris_vpu_hfi_build_buffer(
                               rspBuf, sizeof(rspBuf), m.session_id, bsHdr, bsPkt,
                               TB376FC_VPU_HFI_PORT_BITSTREAM, &bsDone) == TB376FC_VPU_OK);
                    auto *bh = reinterpret_cast<Tb376fcVpuHfiHeader *>(rspBuf);
                    assert(tb376fc_iris_vpu_hfi_queue_push(
                               simRings, TB376FC_VPU_HFI_QID_MSGQ, rspBuf, bh->size, nullptr) == TB376FC_VPU_OK);
                    bsDoneSentCount += 1u;
                    hwDpbPtsQueue.push_back(m.done_buf.timestamp);
                    emitOneBframeRawIfReady();
                    continue;
                }
                if (injectPscLastEmptyRaw) {
                    injectPscLastEmptyRaw = false;
                    /* Mirror exact Iris 3.3 live-silicon sequence:
                     *   pre-PSC 0B RAW (0x10000000 PSC_LAST) -> PSC -> re-queue #1 ->
                     *   post-PSC 0B RAW (0x20000000 FW_LAST) -> re-queue #2 -> decoded 24576B RAW! */
                    Tb376fcVpuHfiBuffer flushed = m.done_buf;
                    flushed.type = TB376FC_VPU_HFI_BUF_RAW;
                    flushed.data_size = 0u;
                    flushed.flags = TB376FC_VPU_HFI_BUF_FLAG_PSC_LAST;
                    const uint32_t flushHdr = simRespSeq++;
                    const uint32_t flushPkt = simRespSeq++;
                    assert(tb376fc_iris_vpu_hfi_build_buffer(
                               rspBuf, sizeof(rspBuf), m.session_id, flushHdr, flushPkt,
                               TB376FC_VPU_HFI_PORT_RAW, &flushed) == TB376FC_VPU_OK);
                    auto *fh = reinterpret_cast<Tb376fcVpuHfiHeader *>(rspBuf);
                    assert(tb376fc_iris_vpu_hfi_queue_push(simRings, TB376FC_VPU_HFI_QID_MSGQ, rspBuf, fh->size, nullptr) == TB376FC_VPU_OK);

                    assert(tb376fc_iris_vpu_hfi_hdr_init(rspBuf, sizeof(rspBuf), m.session_id, simRespSeq++) == TB376FC_VPU_OK);
                    assert(tb376fc_iris_vpu_hfi_pkt_append(
                               rspBuf, sizeof(rspBuf), TB376FC_VPU_HFI_MSG_EVENT_NOTIFY, TB376FC_VPU_HFI_FLAG_FW_PSC,
                               TB376FC_VPU_HFI_PAYLOAD_NONE, TB376FC_VPU_HFI_PORT_BITSTREAM, simRespSeq++, nullptr, 0u) == TB376FC_VPU_OK);
                    uint32_t packed = (128u << 16) | 128u;
                    assert(tb376fc_iris_vpu_hfi_pkt_append(
                               rspBuf, sizeof(rspBuf), TB376FC_VPU_HFI_PROP_BITSTREAM_RES, 0u,
                               TB376FC_VPU_HFI_PAYLOAD_32_PACKED, TB376FC_VPU_HFI_PORT_BITSTREAM, simRespSeq++, &packed, 4u) == TB376FC_VPU_OK);
                    auto *ph = reinterpret_cast<Tb376fcVpuHfiHeader *>(rspBuf);
                    assert(tb376fc_iris_vpu_hfi_queue_push(simRings, TB376FC_VPU_HFI_QID_MSGQ, rspBuf, ph->size, nullptr) == TB376FC_VPU_OK);

                    pendingPostPscFwLastFlushes = 1u;
                    pendingDecodedRawAfterRequeue = true;
                    pendingRawSid = m.session_id;
                    pendingRawTemplate = m.done_buf;
                    continue;
                }
                if (injectPscOnDecode) {
                    injectPscOnDecode = false;
                    assert(tb376fc_iris_vpu_hfi_hdr_init(rspBuf, sizeof(rspBuf), m.session_id, simRespSeq++) == TB376FC_VPU_OK);
                    assert(tb376fc_iris_vpu_hfi_pkt_append(
                               rspBuf, sizeof(rspBuf), TB376FC_VPU_HFI_MSG_EVENT_NOTIFY, TB376FC_VPU_HFI_FLAG_FW_PSC,
                               TB376FC_VPU_HFI_PAYLOAD_NONE, TB376FC_VPU_HFI_PORT_BITSTREAM, simRespSeq++, nullptr, 0u) == TB376FC_VPU_OK);
                    uint32_t packed = (pscInjectWidth << 16) | (pscInjectHeight & 0xffffu);
                    assert(tb376fc_iris_vpu_hfi_pkt_append(
                               rspBuf, sizeof(rspBuf), TB376FC_VPU_HFI_PROP_BITSTREAM_RES, 0u,
                               TB376FC_VPU_HFI_PAYLOAD_32_PACKED, TB376FC_VPU_HFI_PORT_BITSTREAM, simRespSeq++, &packed, 4u) == TB376FC_VPU_OK);
                    if (pscInjectMinOutBufs != 0u) {
                        uint32_t minOut = pscInjectMinOutBufs;
                        assert(tb376fc_iris_vpu_hfi_pkt_append(
                                   rspBuf, sizeof(rspBuf), TB376FC_VPU_HFI_PROP_BUF_COUNT_ACTUAL, 0u,
                                   TB376FC_VPU_HFI_PAYLOAD_U32, TB376FC_VPU_HFI_PORT_BITSTREAM, simRespSeq++, &minOut, 4u) == TB376FC_VPU_OK);
                    }
                    if (pscInjectCrop) {
                        const uint32_t cropPay[2] = {
                            (pscCropLeft << 16) | (pscCropTop & 0xffffu),
                            (pscCropRight << 16) | (pscCropBottom & 0xffffu)
                        };
                        assert(tb376fc_iris_vpu_hfi_pkt_append(
                                   rspBuf, sizeof(rspBuf), TB376FC_VPU_HFI_PROP_CROP_OFFSETS, 0u,
                                   TB376FC_VPU_HFI_PAYLOAD_64_PACKED, TB376FC_VPU_HFI_PORT_BITSTREAM,
                                   simRespSeq++, cropPay, sizeof(cropPay)) == TB376FC_VPU_OK);
                    }
                    auto *rh = reinterpret_cast<Tb376fcVpuHfiHeader *>(rspBuf);
                    assert(tb376fc_iris_vpu_hfi_queue_push(simRings, TB376FC_VPU_HFI_QID_MSGQ, rspBuf, rh->size, nullptr) == TB376FC_VPU_OK);
                }
                Tb376fcVpuHfiBuffer bsDone = m.done_buf;
                bsDone.type = TB376FC_VPU_HFI_BUF_BITSTREAM;
                if (emitBsDoneBeforeRaw && !bundleBsAndRawDone) {
                    const uint32_t bsHdr = simRespSeq++;
                    const uint32_t bsPkt = simRespSeq++;
                    assert(tb376fc_iris_vpu_hfi_build_buffer(
                               rspBuf, sizeof(rspBuf), m.session_id, bsHdr, bsPkt,
                               TB376FC_VPU_HFI_PORT_BITSTREAM, &bsDone) == TB376FC_VPU_OK);
                    auto *bh = reinterpret_cast<Tb376fcVpuHfiHeader *>(rspBuf);
                    assert(tb376fc_iris_vpu_hfi_queue_push(simRings, TB376FC_VPU_HFI_QID_MSGQ, rspBuf, bh->size, nullptr) == TB376FC_VPU_OK);
                    bsDoneSentCount += 1u;
                }
                Tb376fcVpuHfiBuffer done = m.done_buf;
                done.type = TB376FC_VPU_HFI_BUF_RAW;
                if (injectEmptyEosRaw) {
                    injectEmptyEosRaw = false;
                    done.data_size = 0u;
                    done.flags = TB376FC_VPU_HFI_BUF_FLAG_WIRE_EOS;
                } else if (injectFwLastEmptyRaw) {
                    injectFwLastEmptyRaw = false;
                    done.data_size = 0u;
                    done.flags = TB376FC_VPU_HFI_BUF_FLAG_FW_LAST;
                    pendingRawSid = m.session_id;
                    pendingRawTemplate = m.done_buf;
                    injectFwLastEmptyRawCount = 2u; /* 2 more empty FW_LAST after re-queues -> terminal EOS */
                } else {
                    done.data_size = 1382400u;
                    done.flags = TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME;
                }
                if (bundleBsAndRawDone) {
                    /* Deliberately place RAW first and BITSTREAM second in one multi-packet HFI header! */
                    assert(tb376fc_iris_vpu_hfi_hdr_init(rspBuf, sizeof(rspBuf), m.session_id, simRespSeq++) == TB376FC_VPU_OK);
                    assert(tb376fc_iris_vpu_hfi_pkt_append(
                               rspBuf, sizeof(rspBuf), TB376FC_VPU_HFI_MSG_BUFFER_DONE, TB376FC_VPU_HFI_FLAG_FW_SUCCESS,
                               TB376FC_VPU_HFI_PAYLOAD_STRUCTURE, TB376FC_VPU_HFI_PORT_RAW, simRespSeq++, &done, sizeof(done)) == TB376FC_VPU_OK);
                    assert(tb376fc_iris_vpu_hfi_pkt_append(
                               rspBuf, sizeof(rspBuf), TB376FC_VPU_HFI_MSG_BUFFER_DONE, TB376FC_VPU_HFI_FLAG_FW_SUCCESS,
                               TB376FC_VPU_HFI_PAYLOAD_STRUCTURE, TB376FC_VPU_HFI_PORT_BITSTREAM, simRespSeq++, &bsDone, sizeof(bsDone)) == TB376FC_VPU_OK);
                    auto *rh = reinterpret_cast<Tb376fcVpuHfiHeader *>(rspBuf);
                    assert(tb376fc_iris_vpu_hfi_queue_push(simRings, TB376FC_VPU_HFI_QID_MSGQ, rspBuf, rh->size, nullptr) == TB376FC_VPU_OK);
                    bsDoneSentCount += 1u;
                } else {
                    const uint32_t hdrId = simRespSeq++;
                    const uint32_t pktId = simRespSeq++;
                    assert(tb376fc_iris_vpu_hfi_build_buffer(
                               rspBuf, sizeof(rspBuf), m.session_id, hdrId, pktId,
                               TB376FC_VPU_HFI_PORT_RAW, &done) == TB376FC_VPU_OK);
                    auto *rh = reinterpret_cast<Tb376fcVpuHfiHeader *>(rspBuf);
                    assert(tb376fc_iris_vpu_hfi_queue_push(simRings, TB376FC_VPU_HFI_QID_MSGQ, rspBuf, rh->size, nullptr) == TB376FC_VPU_OK);
                    if (emitBsDoneAfterRaw) {
                        const uint32_t bsHdr = simRespSeq++;
                        const uint32_t bsPkt = simRespSeq++;
                        assert(tb376fc_iris_vpu_hfi_build_buffer(
                                   rspBuf, sizeof(rspBuf), m.session_id, bsHdr, bsPkt,
                                   TB376FC_VPU_HFI_PORT_BITSTREAM, &bsDone) == TB376FC_VPU_OK);
                        auto *bh = reinterpret_cast<Tb376fcVpuHfiHeader *>(rspBuf);
                        assert(tb376fc_iris_vpu_hfi_queue_push(simRings, TB376FC_VPU_HFI_QID_MSGQ, rspBuf, bh->size, nullptr) == TB376FC_VPU_OK);
                        bsDoneSentCount += 1u;
                    }
                }
            }
        }
    }
};

int simRead32(void *ctx, uint64_t pa, uint32_t *outVal) {
    auto *hw = static_cast<FakeVpuHw *>(ctx);
    if (pa == TB376FC_VPU_GCC_BASE + TB376FC_VPU_GCC_VIDEO_AXI0_CBCR) { *outVal = hw->gccAxi0Cbcr; return 0; }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_PLL0_BASE) {
        const bool locked = !hw->pll0FailLock &&
                            ((hw->pll0Mode & TB376FC_VPU_VCC_PLL0_MODE_RESET_N) != 0u) &&
                            ((hw->pll0Opmode & 1u) != 0u);
        *outVal = hw->pll0Mode | (locked ? TB376FC_VPU_VCC_PLL0_MODE_LOCK_DET : 0u);
        return 0;
    }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_PLL0_OPMODE) { *outVal = hw->pll0Opmode; return 0; }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0_CFG_RCGR) { *outVal = hw->mvs0CfgRcgr; return 0; }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0_CMD_RCGR) { *outVal = 0u; return 0; }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0C_BCR) { *outVal = hw->mvs0cBcr; return 0; }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0_BCR) { *outVal = hw->mvs0Bcr; return 0; }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0C_GDSCR) { *outVal = hw->mvs0cGdscr; return 0; }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0_GDSCR) { *outVal = hw->mvs0Gdscr; return 0; }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0C_CBCR) { *outVal = hw->mvs0cCbcr; return 0; }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0_CBCR) { *outVal = hw->mvs0Cbcr; return 0; }
    if (pa >= TB376FC_VPU_VCODEC_BASE && pa < TB376FC_VPU_VCODEC_BASE + TB376FC_VPU_VCODEC_SIZE) {
        const uint32_t off = static_cast<uint32_t>(pa - TB376FC_VPU_VCODEC_BASE);
        const bool isCtrlReg = (off >= UINT32_C(0x0a0000));
        assert((isCtrlReg ? hw->controllerClocked() : hw->clocked()) &&
               "FATAL: unclocked VCODEC read would SError on SM8735P!");
        hw->vcodecReads += 1u;
        if (off == TB376FC_VPU_REG_WRAPPER_HW_VERSION) *outVal = hw->hwVersion;
        else if (off == TB376FC_VPU_REG_CPU_CS_SCIACMDARG1) *outVal = hw->ctrlStatus;
        else if (off == TB376FC_VPU_PC_REG_TZ_CPU_STATUS) *outVal = hw->tzCpuStatus;
        else if (off == TB376FC_VPU_PC_REG_CORE_PWR_STAT) {
            hw->corePwrStatReads += 1u;
            *outVal = (hw->clocked() && hw->corePwrCtrl == 0u) ? TB376FC_VPU_PC_CORE_PWR_ON_BIT : 0u;
        }
        else if (off == TB376FC_VPU_PC_REG_VCODEC_IDLE_REQ) *outVal = hw->vcodecIdleReq;
        else if (off == TB376FC_VPU_PC_REG_VCODEC_IDLE_STATUS0) *outVal = TB376FC_VPU_PC_VCODEC_IDLE_BIT;
        else if (off == TB376FC_VPU_REG_NOC_SB_IDLE_0) {
            hw->nocSbIdlePolls += 1u;
            if (hw->nocSbBusyRemaining > 0u) {
                hw->nocSbBusyRemaining -= 1u;
                *outVal = UINT32_C(1) << 15;
            } else {
                *outVal = 0u;
            }
        }
        else if (off == TB376FC_VPU_REG_NOC_SB_IDLE_1 ||
                 off == TB376FC_VPU_REG_NOC_SB_IDLE_2 ||
                 off == TB376FC_VPU_REG_NOC_SB_IDLE_3) *outVal = 0u;
        else if (off == TB376FC_VPU_PC_REG_CPU_NOC_LPI_CTRL) *outVal = hw->cpuNocLpiCtrl;
        else if (off == TB376FC_VPU_PC_REG_AON_MVP_LPI_CTRL) *outVal = hw->aonMvpLpiCtrl;
        else if (off == TB376FC_VPU_PC_REG_AON_MVP_LPI_STAT) *outVal = (hw->aonMvpLpiCtrl != 0u) ? 1u : 0u;
        else if (off == TB376FC_VPU_PC_REG_CPU_NOC_LPI_STAT) *outVal = 1u;
        else *outVal = 0u;
        return 0;
    }
    *outVal = 0u;
    return 0;
}

int simWrite32(void *ctx, uint64_t pa, uint32_t val) {
    auto *hw = static_cast<FakeVpuHw *>(ctx);
    if (pa == TB376FC_VPU_GCC_BASE + TB376FC_VPU_GCC_VIDEO_AXI0_CBCR) {
        if ((val & TB376FC_VPU_CBCR_ARES_BIT) != 0u) {
            hw->axiResetAsserted = true;
        } else if (hw->axiResetAsserted) {
            hw->axiResetAsserted = false;
            hw->axiResetPulses += 1u;
        }
        hw->gccAxi0Cbcr = (val & TB376FC_VPU_CBCR_CLK_ENABLE) ? TB376FC_VPU_CBCR_CLK_ENABLE : TB376FC_VPU_CBCR_CLK_OFF_MASK;
        return 0;
    }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_PLL0_BASE) {
        const uint32_t prev = hw->pll0Mode;
        hw->pll0Mode = val & ~TB376FC_VPU_VCC_PLL0_MODE_LOCK_DET;
        if ((val & (TB376FC_VPU_VCC_PLL0_MODE_RESET_N | TB376FC_VPU_VCC_PLL0_MODE_OUTCTRL)) ==
            (TB376FC_VPU_VCC_PLL0_MODE_RESET_N | TB376FC_VPU_VCC_PLL0_MODE_OUTCTRL)) {
            hw->pll0EnableCount += 1u;
        } else if (val == 0u && prev != 0u) {
            hw->pll0DisableCount += 1u;
        }
        return 0;
    }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_PLL0_OPMODE) { hw->pll0Opmode = val; return 0; }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_PLL0_L_VAL) { hw->pll0LVal = val; return 0; }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_PLL0_ALPHA_VAL) { hw->pll0AlphaVal = val; return 0; }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_PLL0_USER_CTL) { hw->pll0UserCtl = val; return 0; }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_PLL0_USER_CTL_U) { hw->pll0UserCtlU = val; return 0; }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_PLL0_CONFIG_CTL) { hw->pll0CfgCtl = val; return 0; }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_PLL0_CONFIG_CTL_U) { hw->pll0CfgCtlU = val; return 0; }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_PLL0_CONFIG_CTL_U1) { hw->pll0CfgCtlU1 = val; return 0; }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0_CFG_RCGR) { hw->mvs0CfgRcgr = val; return 0; }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0_CMD_RCGR) {
        if ((val & TB376FC_VPU_RCGR_CMD_UPDATE) != 0u) hw->mvs0CmdRcgrUpdates += 1u;
        return 0;
    }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0C_BCR) {
        if ((val & TB376FC_VPU_BCR_BLK_ARES) != 0u) {
            hw->mvs0cBcrAsserted = true;
        } else if (hw->mvs0cBcrAsserted) {
            hw->mvs0cBcrAsserted = false;
            hw->mvs0cBcrPulses += 1u;
        }
        hw->mvs0cBcr = val;
        return 0;
    }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0_BCR) {
        if ((val & TB376FC_VPU_BCR_BLK_ARES) != 0u) {
            hw->mvs0BcrAsserted = true;
        } else if (hw->mvs0BcrAsserted) {
            hw->mvs0BcrAsserted = false;
            hw->mvs0BcrPulses += 1u;
        }
        hw->mvs0Bcr = val;
        return 0;
    }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0C_GDSCR) {
        const uint32_t retBit = val & TB376FC_VPU_GDSCR_RETAIN_FF_ENABLE;
        hw->mvs0cGdscr = retBit | ((val & TB376FC_VPU_GDSCR_SW_COLLAPSE) ? TB376FC_VPU_GDSCR_SW_COLLAPSE : TB376FC_VPU_GDSCR_PWR_ON_MASK);
        return 0;
    }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0_GDSCR) {
        const uint32_t retBit = val & TB376FC_VPU_GDSCR_RETAIN_FF_ENABLE;
        hw->mvs0Gdscr = retBit | ((val & TB376FC_VPU_GDSCR_SW_COLLAPSE) ? TB376FC_VPU_GDSCR_SW_COLLAPSE : TB376FC_VPU_GDSCR_PWR_ON_MASK);
        return 0;
    }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0C_CBCR) {
        const bool mvs0On = (hw->mvs0Gdscr & TB376FC_VPU_GDSCR_PWR_ON_MASK) != 0u;
        if ((val & TB376FC_VPU_CBCR_ARES_BIT) != 0u) {
            hw->mvs0cResetAsserted = true;
            if (!mvs0On && (hw->mvs0cCbcr & TB376FC_VPU_CBCR_CLK_OFF_MASK) == 0u) {
                hw->mvs0cRetainAtOffAres =
                    val & (TB376FC_VPU_PC_CBCR_RETAIN_MEM | TB376FC_VPU_PC_CBCR_RETAIN_PERIPH);
            }
        } else if (hw->mvs0cResetAsserted) {
            hw->mvs0cResetAsserted = false;
            hw->mvs0cResetPulses += 1u;
            hw->awaitingPostResetDeassertDelay = true;
            hw->lastResetDeassertUdelay = 0u;
        }
        const uint32_t keep = val & ~(TB376FC_VPU_CBCR_CLK_OFF_MASK | TB376FC_VPU_CBCR_CLK_ENABLE);
        hw->mvs0cCbcr = keep | ((val & TB376FC_VPU_CBCR_CLK_ENABLE) ? TB376FC_VPU_CBCR_CLK_ENABLE : TB376FC_VPU_CBCR_CLK_OFF_MASK);
        return 0;
    }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0_CBCR) {
        const bool mvs0On = (hw->mvs0Gdscr & TB376FC_VPU_GDSCR_PWR_ON_MASK) != 0u;
        const bool mvs0ClkEn = (val & TB376FC_VPU_CBCR_CLK_ENABLE) != 0u;
        if ((val & TB376FC_VPU_CBCR_ARES_BIT) != 0u) {
            hw->mvs0ResetAsserted = true;
            hw->mvs0ResetAssertedWhileOn = mvs0On;
            hw->mvs0ResetAssertedWhileClocked = mvs0On && mvs0ClkEn;
            if (!mvs0On) {
                hw->mvs0RetainAtOffAres =
                    val & (TB376FC_VPU_PC_CBCR_RETAIN_MEM | TB376FC_VPU_PC_CBCR_RETAIN_PERIPH);
            }
        } else if (hw->mvs0ResetAsserted) {
            hw->mvs0ResetAsserted = false;
            hw->mvs0ResetPulses += 1u;
            if (hw->mvs0ResetAssertedWhileOn && mvs0On) {
                hw->mvs0ResetPulsesWhileOn += 1u;
            }
            if (hw->mvs0ResetAssertedWhileClocked && mvs0On && mvs0ClkEn) {
                hw->mvs0ResetPulsesWhileClocked += 1u;
            }
            hw->mvs0ResetAssertedWhileOn = false;
            hw->mvs0ResetAssertedWhileClocked = false;
        }
        const uint32_t keep = val & ~(TB376FC_VPU_CBCR_CLK_OFF_MASK | TB376FC_VPU_CBCR_CLK_ENABLE);
        hw->mvs0Cbcr = keep | ((val & TB376FC_VPU_CBCR_CLK_ENABLE) ? TB376FC_VPU_CBCR_CLK_ENABLE : TB376FC_VPU_CBCR_CLK_OFF_MASK);
        return 0;
    }
    if (pa >= TB376FC_VPU_VCODEC_BASE && pa < TB376FC_VPU_VCODEC_BASE + TB376FC_VPU_VCODEC_SIZE) {
        const uint32_t off = static_cast<uint32_t>(pa - TB376FC_VPU_VCODEC_BASE);
        const bool isCtrlReg = (off >= UINT32_C(0x0a0000));
        assert((isCtrlReg ? hw->controllerClocked() : hw->clocked()) &&
               "FATAL: unclocked VCODEC write would SError on SM8735P!");
        hw->vcodecWrites += 1u;
        if (off == TB376FC_VPU_REG_CPU_CS_SCIACMDARG0 && (val & TB376FC_VPU_HFI_CTRL_INIT_IDLE)) {
            hw->ctrlStatus = TB376FC_VPU_HFI_CTRL_INIT_IDLE | TB376FC_VPU_HFI_CTRL_PC_READY;
        } else if (off == TB376FC_VPU_REG_HFI_SFR_ADDR) {
            hw->lastHfiSfrAddr = val;
        } else if (off == TB376FC_VPU_REG_HFI_MMAP_BUF_ADDR) {
            hw->lastHfiMmapBufAddr = val;
            hw->hfiMmapBufWrites += 1u;
        } else if (off == TB376FC_VPU_PC_REG_VCODEC_IDLE_REQ) {
            hw->vcodecIdleReq = val & 1u;
        } else if (off == TB376FC_VPU_PC_REG_CPU_NOC_LPI_CTRL) {
            hw->cpuNocLpiCtrl = val & 1u;
        } else if (off == TB376FC_VPU_PC_REG_AON_XO_CTRL1 && (val & 1u) != 0u) {
            if (hw->awaitingPostResetDeassertDelay) {
                hw->postDeassertDelayBeforeAonXoUs = hw->lastResetDeassertUdelay;
                hw->awaitingPostResetDeassertDelay = false;
            }
        } else if (off == TB376FC_VPU_REG_CPU_CS_SYNC_RST && val == UINT32_C(0x99)) {
            if (hw->smcAuth == hw->smcShut) hw->syncRstWritesBeforePasAuth += 1u;
            else hw->syncRstWritesAfterPasAuth += 1u;
        } else if (off == TB376FC_VPU_REG_WRAPPER_INTR_MASK) {
            if (hw->smcAuth == hw->smcShut) hw->intrMaskWritesBeforePasAuth += 1u;
        } else if (off == TB376FC_VPU_REG_NOC_ERR_LOG_2 && val == 1u) {
            hw->nocErrLogMask |= 1u;
        } else if (off == TB376FC_VPU_REG_NOC_ERR_LOG_1 && val == 3u) {
            hw->nocErrLogMask |= 2u;
        } else if (off == TB376FC_VPU_REG_NOC_ERR_LOG_0 && val == 1u) {
            hw->nocErrLogMask |= 4u;
        } else if (off == TB376FC_VPU_REG_WRAPPER_CORE_PWR_CTRL) {
            hw->corePwrCtrl = val;
            if (val == 0u && (hw->mvs0Gdscr & TB376FC_VPU_GDSCR_PWR_ON_MASK) == 0u) {
                hw->corePwrCtrlPreMvs0Writes += 1u;
            }
        } else if (off == TB376FC_VPU_PC_REG_AON_MVP_LPI_CTRL) {
            hw->aonMvpLpiCtrl = val & 1u;
            if (hw->aonMvpLpiCtrl != 0u) hw->aonMvpLpiSetCount += 1u;
            else hw->aonMvpLpiClearCount += 1u;
        } else if (off == TB376FC_VPU_PC_REG_AHB_BRIDGE_SYNC_RST) {
            if (val == 3u) hw->ahbBridgeRstStage = 1u;
            else if (val == 2u && hw->ahbBridgeRstStage == 1u) hw->ahbBridgeRstStage = 2u;
            else if (val == 0u && hw->ahbBridgeRstStage == 2u) {
                hw->ahbBridgeRstStage = 0u;
                hw->ahbBridgeRstCount += 1u;
            } else {
                hw->ahbBridgeRstStage = 0u;
            }
        } else if (off == TB376FC_VPU_REG_CPU_IC_SOFTINT) {
            hw->doorbells += 1u;
            hw->processDoorbell();
        }
        return 0;
    }
    return 0;
}

int simPasSup(void *, uint32_t pasId, bool *outSup) { *outSup = (pasId == TB376FC_VPU_PAS_ID); return 0; }
int simPasInit(void *ctx, uint32_t pasId, uint64_t, size_t metaBytes) {
    assert(pasId == TB376FC_VPU_PAS_ID && metaBytes > 0u);
    static_cast<FakeVpuHw *>(ctx)->smcInit += 1u;
    return 0;
}
int simPasMem(void *ctx, uint32_t pasId, uint64_t pa, uint64_t sz) {
    assert(pasId == TB376FC_VPU_PAS_ID && pa == TB376FC_VPU_CARVEOUT_BASE && sz > 0u);
    auto *hw = static_cast<FakeVpuHw *>(ctx);
    hw->smcMem += 1u;
    return hw->failPasMem ? -1 : 0;
}
int simPasAuth(void *ctx, uint32_t pasId) {
    assert(pasId == TB376FC_VPU_PAS_ID);
    auto *hw = static_cast<FakeVpuHw *>(ctx);
    hw->smcAuth += 1u;
    return hw->failPasAuth ? -1 : 0;
}
int simPasShut(void *ctx, uint32_t pasId) {
    assert(pasId == TB376FC_VPU_PAS_ID);
    static_cast<FakeVpuHw *>(ctx)->smcShut += 1u;
    return 0;
}
int simMemProtectVideoVar(void *ctx, uint32_t cpStart, uint32_t cpSize, uint32_t cpNpStart, uint32_t cpNpSize) {
    auto *hw = static_cast<FakeVpuHw *>(ctx);
    assert(hw->smcAuth >= 1u);
    assert(cpStart == 0x00000000u && cpSize == 0x25800000u &&
           cpNpStart == 0x01000000u && cpNpSize == 0x24800000u);
    hw->smcMpv += 1u;
    return hw->failMemProtect ? -1 : 0;
}

}  // namespace

static void testSuite1SafetyAndUnclockedBarrier() {
    assert(tb376fc_iris_vpu_is_forbidden_pa(0x0ull, 4u));
    assert(tb376fc_iris_vpu_is_forbidden_pa(0x0f000000ull, 4u));
    assert(tb376fc_iris_vpu_is_forbidden_pa(0xfc800000ull, 4u));
    assert(tb376fc_iris_vpu_is_forbidden_pa(0x9f4110000ull, 4u));
    assert(tb376fc_iris_vpu_is_forbidden_pa(0x1000000000ull, 4u));
    assert(!tb376fc_iris_vpu_is_forbidden_pa(TB376FC_VPU_CARVEOUT_BASE, TB376FC_VPU_CARVEOUT_SIZE));

    FakeVpuHw hw;
    Tb376fcVpuMmioOps mmio{};
    mmio.ctx = &hw;
    mmio.read32 = simRead32;
    mmio.write32 = simWrite32;
    mmio.allow_writes = false;

    uint32_t v = 0u;
    assert(tb376fc_iris_vpu_vcodec_read32(&mmio, TB376FC_VPU_REG_WRAPPER_HW_VERSION, &v) == TB376FC_VPU_ERR_UNCLOCKED);
    assert(hw.vcodecReads == 0u);

    Tb376fcVpuProbeReport rep{};
    assert(tb376fc_iris_vpu_probe_ro(TB376FC_VPU_BOOT_PASSIVE_RO, &mmio, &rep) == TB376FC_VPU_OK);
    assert(!rep.gate.all_clocked && !rep.vcodec_sampled && rep.vcodec_reads == 0u && rep.videocc_reads == 4u);

    mmio.allow_writes = true;
    assert(tb376fc_iris_vpu_power_up_videocc(&mmio) == TB376FC_VPU_OK);
    const uint32_t readsBefore = hw.vcodecReads;
    assert(tb376fc_iris_vpu_vcodec_read32(&mmio, TB376FC_VPU_REG_WRAPPER_HW_VERSION, &v) == TB376FC_VPU_OK);
    assert(v == 0x33000001u && hw.vcodecReads == readsBefore + 1u);
}

static void testSuite2RealElfAndSmmu(const char *realFwPath) {
    Tb376fcVpuSmmuContext ctx{};
    assert(tb376fc_iris_vpu_smmu_init(&ctx, TB376FC_VPU_SID_NS_CMDQ, 12u, TB376FC_VPU_IOVA_START, TB376FC_VPU_IOVA_END) == TB376FC_VPU_ERR_SMMU);
    assert(tb376fc_iris_vpu_smmu_init(&ctx, TB376FC_VPU_SID_NS_CMDQ, 82u, TB376FC_VPU_IOVA_START, TB376FC_VPU_IOVA_END) == TB376FC_VPU_ERR_SMMU);
    assert(tb376fc_iris_vpu_smmu_init(&ctx, TB376FC_VPU_SID_NS_CMDQ, 13u, TB376FC_VPU_IOVA_START, TB376FC_VPU_IOVA_END) == TB376FC_VPU_OK);
    uint64_t iova = 0ull;
    assert(tb376fc_iris_vpu_smmu_map(&ctx, 0x0f000000ull, 4096u, 1u, &iova) == TB376FC_VPU_ERR_FORBIDDEN_PA);
    assert(tb376fc_iris_vpu_smmu_map(&ctx, 0xa0000000ull, 8192u, 1u, &iova) == TB376FC_VPU_OK);
    assert(iova == TB376FC_VPU_IOVA_START && ctx.active_mappings == 1u);
    assert(tb376fc_iris_vpu_smmu_unmap(&ctx, iova, 8192u) == TB376FC_VPU_OK && ctx.active_mappings == 0u);

    if (realFwPath && realFwPath[0] != '\0') {
        FILE *f = std::fopen(realFwPath, "rb");
        if (f) {
            std::fseek(f, 0, SEEK_END);
            long sz = std::ftell(f);
            std::fseek(f, 0, SEEK_SET);
            std::vector<uint8_t> fw(static_cast<size_t>(sz));
            assert(std::fread(fw.data(), 1u, fw.size(), f) == fw.size());
            std::fclose(f);
            Tb376fcVpuPasElfInfo info{};
            assert(tb376fc_iris_vpu_pas_parse_elf(fw.data(), fw.size(), &info) == TB376FC_VPU_OK);
            assert(info.elf_class == 1u && info.e_machine == TB376FC_VPU_FW_ELF_MACHINE_XTENSA);
            assert(info.phdr_count >= 10u && info.hash_seg_index >= 0 && info.mem_span_aligned <= TB376FC_VPU_CARVEOUT_SIZE);
            std::vector<uint8_t> meta(static_cast<size_t>(info.metadata_bytes));
            size_t gotMeta = 0u;
            assert(tb376fc_iris_vpu_pas_extract_metadata(&info, fw.data(), fw.size(), meta.data(), meta.size(), &gotMeta) == TB376FC_VPU_OK);
            assert(gotMeta == info.metadata_bytes);
            std::printf("  [ELF] Verified real vpu30_2v.mbn: %zu B, phdrs=%u, loadable=%u, hash_idx=%d, span=0x%llx\n",
                        fw.size(), info.phdr_count, info.loadable_count, info.hash_seg_index,
                        static_cast<unsigned long long>(info.mem_span_aligned));
        }
    }
}

static void testSuite3LayoutAndUbwcRoundtrip() {
    Tb376fcVpu420vLayout lin{}, ub{};
    assert(tb376fc_iris_vpu_calc_420v_layout(1280u, 720u, TB376FC_VPU_COLOR_NV12_LINEAR, &lin) == TB376FC_VPU_OK);
    assert(lin.y_stride == 1280u && lin.y_scanlines == 736u && lin.uv_offset >= lin.y_data_bytes);
    assert(tb376fc_iris_vpu_calc_420v_layout(1280u, 720u, TB376FC_VPU_COLOR_NV12_UBWC, &ub) == TB376FC_VPU_OK);
    assert(ub.y_meta_bytes >= 4096ull && ub.uv_meta_bytes >= 4096ull);

    Tb376fcVpu420vPlaneDesc pd{};
    pd.pixel_format = TB376FC_VPU_FOURCC_420V;
    pd.color_format = TB376FC_VPU_COLOR_NV12_LINEAR;
    pd.width = 1280u; pd.height = 720u;
    pd.y_offset = lin.y_offset; pd.y_stride = lin.y_stride;
    pd.uv_offset = lin.uv_offset; pd.uv_stride = lin.uv_stride;
    pd.alloc_bytes = lin.total_bytes; pd.strict_venus_stride = true;
    assert(tb376fc_iris_vpu_validate_420v_planes(&pd) == TB376FC_VPU_OK);
    pd.uv_offset = 4096ull; /* overlap! */
    assert(tb376fc_iris_vpu_validate_420v_planes(&pd) == TB376FC_VPU_ERR_OVERLAP);

    /* Bit-exact 128x64 linear -> UBWC tile -> linear roundtrip */
    Tb376fcVpu420vLayout sLin{}, sUb{};
    assert(tb376fc_iris_vpu_calc_420v_layout(128u, 64u, TB376FC_VPU_COLOR_NV12_LINEAR, &sLin) == TB376FC_VPU_OK);
    assert(tb376fc_iris_vpu_calc_420v_layout(128u, 64u, TB376FC_VPU_COLOR_NV12_UBWC, &sUb) == TB376FC_VPU_OK);
    std::vector<uint8_t> src(static_cast<size_t>(sLin.total_bytes), 0u);
    std::vector<uint8_t> tiled(static_cast<size_t>(sUb.total_bytes), 0u);
    std::vector<uint8_t> dst(static_cast<size_t>(sLin.total_bytes), 0u);
    for (uint32_t y = 0u; y < 64u; ++y)
        for (uint32_t x = 0u; x < 128u; ++x)
            src[y * sLin.y_stride + x] = static_cast<uint8_t>((y * 7u + x * 3u) & 0xffu);
    for (uint32_t y = 0u; y < 32u; ++y)
        for (uint32_t x = 0u; x < 128u; ++x)
            src[sLin.uv_offset + y * sLin.uv_stride + x] = static_cast<uint8_t>((y * 11u + x * 5u + 0x40u) & 0xffu);
    assert(tb376fc_iris_vpu_nv12_linear_to_ubwc_tile(src.data(), src.size(), tiled.data(), tiled.size(), 128u, 64u) == TB376FC_VPU_OK);
    assert(tb376fc_iris_vpu_nv12_ubwc_tile_to_linear(tiled.data(), tiled.size(), dst.data(), dst.size(), 128u, 64u) == TB376FC_VPU_OK);
    assert(std::memcmp(src.data(), dst.data(), src.size()) == 0);
}

static void testSuite4FullControllerDecode(const char *realFwPath) {
    /* Load real vpu30_2v.mbn if available, else build minimal synthetic valid ELF32 */
    std::vector<uint8_t> fw;
    if (realFwPath && realFwPath[0] != '\0') {
        if (FILE *f = std::fopen(realFwPath, "rb")) {
            std::fseek(f, 0, SEEK_END);
            long sz = std::ftell(f);
            std::fseek(f, 0, SEEK_SET);
            fw.resize(static_cast<size_t>(sz));
            assert(std::fread(fw.data(), 1u, fw.size(), f) == fw.size());
            std::fclose(f);
        }
    }
    if (fw.empty()) {
        /* Build a minimal synthetic little-endian ELF32 image with 1 HASH + 1 PT_LOAD segment */
        fw.assign(8192u, 0u);
        auto wr16 = [&](size_t off, uint16_t v) {
            fw[off] = static_cast<uint8_t>(v & 0xffu);
            fw[off + 1u] = static_cast<uint8_t>((v >> 8u) & 0xffu);
        };
        auto wr32 = [&](size_t off, uint32_t v) {
            for (size_t i = 0u; i < 4u; ++i) {
                fw[off + i] = static_cast<uint8_t>((v >> (i * 8u)) & 0xffu);
            }
        };
        fw[0] = 0x7fu; fw[1] = 'E'; fw[2] = 'L'; fw[3] = 'F';
        fw[4] = 1u; fw[5] = 1u; fw[6] = 1u;
        wr16(16u, 2u);          /* ET_EXEC */
        wr16(18u, 40u);         /* EM_ARM */
        wr32(20u, 1u);          /* EV_CURRENT */
        wr32(24u, 0x00100000u); /* e_entry */
        wr32(28u, 52u);         /* e_phoff */
        wr16(40u, 52u);         /* e_ehsize */
        wr16(42u, 32u);         /* e_phentsize */
        wr16(44u, 2u);          /* e_phnum */
        /* phdr[0]: Qualcomm HASH segment (p_flags bit[26:24] == 0x02000000) */
        const size_t ph0 = 52u;
        wr32(ph0 + 0u, 0u);          /* PT_NULL */
        wr32(ph0 + 4u, 0x1000u);     /* p_offset */
        wr32(ph0 + 8u, 0x000ff000u); /* p_vaddr */
        wr32(ph0 + 12u, 0x000ff000u);/* p_paddr */
        wr32(ph0 + 16u, 0x100u);     /* p_filesz */
        wr32(ph0 + 20u, 0x100u);     /* p_memsz */
        wr32(ph0 + 24u, 0x02000000u);/* HASH */
        wr32(ph0 + 28u, 0x1000u);
        /* phdr[1]: Relocatable PT_LOAD code segment */
        const size_t ph1 = 52u + 32u;
        wr32(ph1 + 0u, 1u);          /* PT_LOAD */
        wr32(ph1 + 4u, 0x1100u);     /* p_offset */
        wr32(ph1 + 8u, 0x00100000u); /* p_vaddr */
        wr32(ph1 + 12u, 0x00100000u);/* p_paddr */
        wr32(ph1 + 16u, 0x0800u);    /* p_filesz */
        wr32(ph1 + 20u, 0x1000u);    /* p_memsz */
        wr32(ph1 + 24u, 0x08000005u);/* RELOC | PF_R | PF_X */
        wr32(ph1 + 28u, 0x1000u);
        fw[0x1000u] = 0xa5u;
        fw[0x1100u] = 0x5au;
    }
    assert(!fw.empty());

    FakeVpuHw hw;
    Tb376fcVpuMmioOps mmio{};
    mmio.ctx = &hw; mmio.read32 = simRead32; mmio.write32 = simWrite32; mmio.allow_writes = true;
    Tb376fcVpuSmcOps smc{};
    smc.ctx = &hw; smc.pas_is_supported = simPasSup; smc.pas_init_image = simPasInit;
    smc.pas_mem_setup = simPasMem; smc.pas_auth_and_reset = simPasAuth; smc.pas_shutdown = simPasShut;
    smc.mem_protect_video_var = simMemProtectVideoVar;
    smc.allow_mutating = true;

    Tb376fcVpuController ctrl{};
    assert(tb376fc_iris_vpu_ctrl_init(&ctrl, TB376FC_VPU_BOOT_ACTIVE, &mmio, &smc) == TB376FC_VPU_OK);
    hw.simRings = &ctrl.rings;
    hw.simMmio = &ctrl.mmio;

    std::vector<uint8_t> meta(65536u, 0u);
    std::vector<uint8_t> carveout(TB376FC_VPU_CARVEOUT_SIZE, 0u);
    std::vector<uint8_t> uc(TB376FC_VPU_HFI_UC_REGION_BYTES, 0u);
    assert(tb376fc_iris_vpu_ctrl_boot_fw(
               &ctrl, fw.data(), fw.size(),
               meta.data(), 0xa1000000ull, meta.size(),
               carveout.data(), TB376FC_VPU_CARVEOUT_BASE, carveout.size(),
               uc.data(), 0xa2000000ull, uc.size()) == TB376FC_VPU_OK);
    assert(ctrl.fw_booted && ctrl.sys_inited && hw.smcInit == 1u && hw.smcMem == 1u && hw.smcAuth == 1u && hw.smcMpv == 1u);

    ctrl.scratch_pa = 0xa5000000ull;
    ctrl.scratch_bytes = 12u * 1024u * 1024u;

    Tb376fcVpuSessionConfig cfg{TB376FC_VPU_CODEC_H264, 640u, 360u, TB376FC_VPU_COLOR_NV12_LINEAR, TB376FC_VPU_WORK_MODE_2STAGE, 0u};
    Tb376fcVpuSessionInfo sinfo{};
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 1u, &cfg, &sinfo) == TB376FC_VPU_OK);
    assert(sinfo.session_id == 1u);
    /* Verify exact msm_video.ko HFI_PROP_COMV_BUF_COUNT (0x03000193) + all 5 internal buffers queued before START! */
    const uint32_t expectedIntMask =
        (1u << TB376FC_VPU_HFI_BUF_PERSIST) | (1u << TB376FC_VPU_HFI_BUF_BIN) |
        (1u << TB376FC_VPU_HFI_BUF_COMV) | (1u << TB376FC_VPU_HFI_BUF_NON_COMV) |
        (1u << TB376FC_VPU_HFI_BUF_LINE);
    assert(hw.seenComvBufCount && hw.seenDecodeOrderProp && hw.lastDecodeOrderVal == 1u &&
           hw.seenPersistPortBs && hw.seenSubInProp && hw.seenSubOutProp &&
           hw.seenDeliveryMode && hw.seenStartRaw &&
           hw.seenCropOffsets64 && hw.seenLinearStride64 && hw.dpbBufCount == 4u &&
           (hw.internalBufMask & expectedIntMask) == expectedIntMask);

    const uint8_t h264Idr[] = {0, 0, 0, 1, 0x67, 0x42, 0xc0, 0x1f, 0, 0, 0, 1, 0x65, 0x88, 0x84, 0x00};
    bool hasIdr = false; uint32_t nals = 0u;
    assert(tb376fc_iris_vpu_validate_annexb(TB376FC_VPU_CODEC_H264, h264Idr, sizeof(h264Idr), &hasIdr, &nals) == TB376FC_VPU_OK);
    assert(hasIdr && nals == 2u);

    std::vector<uint8_t> outPix(2u * 1024u * 1024u, 0u);
    Tb376fcVpuDecodeResult res{};
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, sinfo.session_id, h264Idr, 0xa3000000ull, sizeof(h264Idr),
               outPix.data(), 0xa4000000ull, static_cast<uint32_t>(outPix.size()),
               33333333ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME, &res) == TB376FC_VPU_OK);
    assert(res.status == TB376FC_VPU_OK && res.psc_changed == 1u && res.width == 1280u && res.height == 720u);
    assert(hw.seenRawBufFlags && hw.seenBsBufFlags);
    assert(ctrl.frames_decoded_total == 1u && tb376fc_iris_vpu_frames_decoded == 1u);

    Tb376fcVpuCapsStatus caps{};
    assert(tb376fc_iris_vpu_ctrl_get_caps(&ctrl, static_cast<uint32_t>(fw.size()), true, &caps) == TB376FC_VPU_OK);
    assert(caps.fw_booted == 1u && caps.frames_decoded == 1u && caps.active_sessions == 1u);

    assert(tb376fc_iris_vpu_ctrl_drain_destroy_session(&ctrl, sinfo.session_id) == TB376FC_VPU_OK);
    assert(tb376fc_iris_vpu_ctrl_shutdown(&ctrl) == TB376FC_VPU_OK);
    assert(hw.seenPcPrep && hw.smcShut == 1u && !ctrl.fw_booted && !ctrl.powered_on);
}

void testSuite5StandbyTierBootArgCompat() {
    assert(tb376fc_a1_parse_tier_from_bootargs(nullptr) == TB376FC_A1_TIER_OFF);
    assert(tb376fc_a1_parse_tier_from_bootargs("") == TB376FC_A1_TIER_OFF);
    assert(tb376fc_a1_parse_tier_from_bootargs("serial=0 tb376fc-vpu=2") == TB376FC_A1_TIER_OFF);

    // Primary key: tb376fc-standby-tier
    assert(tb376fc_a1_parse_tier_from_bootargs("tb376fc-standby-tier=0") == TB376FC_A1_TIER_OFF);
    assert(tb376fc_a1_parse_tier_from_bootargs("tb376fc-standby-tier=4") == TB376FC_A1_TIER_T4_PSCI_RPMH);
    assert(tb376fc_a1_parse_tier_from_bootargs("tb376fc-standby-tier=31") == TB376FC_A1_TIER_T3_STAGE_3A1);
    assert(tb376fc_a1_parse_tier_from_bootargs("tb376fc-standby-tier=32") == TB376FC_A1_TIER_T3_STAGE_3A2);
    assert(tb376fc_a1_parse_tier_from_bootargs("tb376fc-standby-tier=9") == TB376FC_A1_TIER_T4_PSCI_RPMH);

    // Fallback key: tb376fc-a1-tier (used by pack.py and sibling drivers)
    assert(tb376fc_a1_parse_tier_from_bootargs("serial=0 tb376fc-a1-tier=4 tb376fc-vpu=2") ==
           TB376FC_A1_TIER_T4_PSCI_RPMH);
    assert(tb376fc_a1_parse_tier_from_bootargs("tb376fc-a1-tier=0") == TB376FC_A1_TIER_OFF);
    assert(tb376fc_a1_parse_tier_from_bootargs("tb376fc-a1-tier=2") == TB376FC_A1_TIER_T2_SUBSYSTEM);
    assert(tb376fc_a1_parse_tier_from_bootargs("tb376fc-a1-tier=31") == TB376FC_A1_TIER_T3_STAGE_3A1);
    assert(tb376fc_a1_parse_tier_from_bootargs("tb376fc-a1-tier=32") == TB376FC_A1_TIER_T3_STAGE_3A2);

    // Precedence: explicit tb376fc-standby-tier overrides tb376fc-a1-tier (including kill-switch =0)
    assert(tb376fc_a1_parse_tier_from_bootargs("tb376fc-a1-tier=4 tb376fc-standby-tier=0") ==
           TB376FC_A1_TIER_OFF);
    assert(tb376fc_a1_parse_tier_from_bootargs("tb376fc-standby-tier=2 tb376fc-a1-tier=4") ==
           TB376FC_A1_TIER_T2_SUBSYSTEM);
}

extern "C" {
void tb376fc_iris_vpu_ctrl_set_dpb_ops(const Tb376fcVpuDpbOps *ops);
void tb376fc_iris_vpu_ctrl_unmap_scratch(Tb376fcVpuController *ctrl);
}

int simSmmuHwMap(void *ctx, uint32_t, uint64_t, uint64_t, uint64_t, uint32_t) {
    static_cast<FakeVpuHw *>(ctx)->smmuMapCalls += 1u;
    return 0;
}

int simSmmuHwUnmap(void *ctx, uint32_t, uint64_t, uint64_t) {
    static_cast<FakeVpuHw *>(ctx)->smmuUnmapCalls += 1u;
    return 0;
}

int failAcquireDpb(void *, uint32_t, uint32_t, uint32_t, Tb376fcVpuDpbSlot *) {
    return TB376FC_VPU_ERR_NOMEM;
}

void testSuite6SessionAbortAndPscSafety() {
    std::vector<uint8_t> fw(8192u, 0u);
    auto wr16 = [&](size_t off, uint16_t v) {
        fw[off] = static_cast<uint8_t>(v & 0xffu);
        fw[off + 1u] = static_cast<uint8_t>((v >> 8u) & 0xffu);
    };
    auto wr32 = [&](size_t off, uint32_t v) {
        for (size_t i = 0u; i < 4u; ++i) {
            fw[off + i] = static_cast<uint8_t>((v >> (i * 8u)) & 0xffu);
        }
    };
    fw[0] = 0x7fu; fw[1] = 'E'; fw[2] = 'L'; fw[3] = 'F';
    fw[4] = 1u; fw[5] = 1u; fw[6] = 1u;
    wr16(16u, 2u); wr16(18u, 40u); wr32(20u, 1u);
    wr32(24u, 0x00100000u); wr32(28u, 52u); wr16(40u, 52u); wr16(42u, 32u); wr16(44u, 2u);
    const size_t ph0 = 52u;
    wr32(ph0 + 0u, 0u); wr32(ph0 + 4u, 0x1000u); wr32(ph0 + 8u, 0x000ff000u); wr32(ph0 + 12u, 0x000ff000u);
    wr32(ph0 + 16u, 0x100u); wr32(ph0 + 20u, 0x100u); wr32(ph0 + 24u, 0x02000000u); wr32(ph0 + 28u, 0x1000u);
    const size_t ph1 = 52u + 32u;
    wr32(ph1 + 0u, 1u); wr32(ph1 + 4u, 0x1100u); wr32(ph1 + 8u, 0x00100000u); wr32(ph1 + 12u, 0x00100000u);
    wr32(ph1 + 16u, 0x0800u); wr32(ph1 + 20u, 0x1000u); wr32(ph1 + 24u, 0x08000005u); wr32(ph1 + 28u, 0x1000u);

    FakeVpuHw hw;
    Tb376fcVpuMmioOps mmio{};
    mmio.ctx = &hw; mmio.read32 = simRead32; mmio.write32 = simWrite32; mmio.allow_writes = true;
    mmio.smmu_hw_map = simSmmuHwMap; mmio.smmu_hw_unmap = simSmmuHwUnmap;
    Tb376fcVpuSmcOps smc{};
    smc.ctx = &hw; smc.pas_is_supported = simPasSup; smc.pas_init_image = simPasInit;
    smc.pas_mem_setup = simPasMem; smc.pas_auth_and_reset = simPasAuth; smc.pas_shutdown = simPasShut;
    smc.mem_protect_video_var = simMemProtectVideoVar;
    smc.allow_mutating = true;

    Tb376fcVpuController ctrl{};
    assert(tb376fc_iris_vpu_ctrl_init(&ctrl, TB376FC_VPU_BOOT_ACTIVE, &mmio, &smc) == TB376FC_VPU_OK);
    hw.simRings = &ctrl.rings;
    hw.simMmio = &ctrl.mmio;

    std::vector<uint8_t> meta(65536u, 0u);
    std::vector<uint8_t> carveout(TB376FC_VPU_CARVEOUT_SIZE, 0u);
    std::vector<uint8_t> uc(TB376FC_VPU_HFI_UC_REGION_BYTES, 0u);
    assert(tb376fc_iris_vpu_ctrl_boot_fw(
               &ctrl, fw.data(), fw.size(),
               meta.data(), 0xa1000000ull, meta.size(),
               carveout.data(), TB376FC_VPU_CARVEOUT_BASE, carveout.size(),
               uc.data(), 0xa2000000ull, uc.size()) == TB376FC_VPU_OK);
    ctrl.scratch_pa = 0xa5000000ull;
    ctrl.scratch_bytes = 12u * 1024u * 1024u;

    /* Case A: create_session fails at Step 8 (DPB NOMEM) -> closes FW session & allows safe scratch unmap. */
    Tb376fcVpuDpbOps badDpbOps{};
    badDpbOps.acquire_dpb = failAcquireDpb;
    tb376fc_iris_vpu_ctrl_set_dpb_ops(&badDpbOps);
    Tb376fcVpuSessionConfig cfg{TB376FC_VPU_CODEC_H264, 640u, 360u, TB376FC_VPU_COLOR_NV12_LINEAR, TB376FC_VPU_WORK_MODE_2STAGE, 0u};
    Tb376fcVpuSessionInfo sinfo{};
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 1u, &cfg, &sinfo) == TB376FC_VPU_ERR_NOMEM);
    assert(hw.closeCmds == 1u);
    assert(!ctrl.sessions[0].active);
    assert(ctrl.scratch_iova != 0ull);
    tb376fc_iris_vpu_ctrl_unmap_scratch(&ctrl);
    assert(ctrl.scratch_iova == 0ull);

    /* Case B: create_session fails at Step 8 AND FW fails CLOSE ACK -> fail-closed keeps slot active & scratch pinned. */
    ctrl.scratch_pa = 0xa5000000ull;
    ctrl.scratch_bytes = 12u * 1024u * 1024u;
    hw.failCloseAck = true;
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 2u, &cfg, &sinfo) == TB376FC_VPU_ERR_NOMEM);
    assert(ctrl.sessions[0].active);
    assert(ctrl.scratch_iova != 0ull);
    tb376fc_iris_vpu_ctrl_unmap_scratch(&ctrl);
    assert(ctrl.scratch_iova != 0ull);
    hw.failCloseAck = false;
    assert(tb376fc_iris_vpu_ctrl_drain_destroy_session(&ctrl, ctrl.sessions[0].session_id) == TB376FC_VPU_OK);
    tb376fc_iris_vpu_ctrl_unmap_scratch(&ctrl);
    assert(ctrl.scratch_iova == 0ull);
    tb376fc_iris_vpu_ctrl_set_dpb_ops(nullptr);

    /* Case C: decode_frame PSC growth hits ERR_BOUNDS -> STOPs both ports before SMMU unmap and stops session. */
    ctrl.scratch_pa = 0xa5000000ull;
    ctrl.scratch_bytes = 12u * 1024u * 1024u;
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 3u, &cfg, &sinfo) == TB376FC_VPU_OK);
    const uint8_t h264Idr[] = {0, 0, 0, 1, 0x67, 0x42, 0xc0, 0x1f, 0, 0, 0, 1, 0x65, 0x88, 0x84, 0x00};
    std::vector<uint8_t> smallOut(768u * 1024u, 0u);
    Tb376fcVpuDecodeResult res{};
    hw.injectPscOnDecode = true;
    hw.stopRawCmds = 0u;
    hw.stopBsCmds = 0u;
    hw.smmuUnmapCalls = 0u;
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, sinfo.session_id, h264Idr, 0xa3000000ull, sizeof(h264Idr),
               smallOut.data(), 0xa4000000ull, static_cast<uint32_t>(smallOut.size()),
               1000ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME, &res) == TB376FC_VPU_ERR_BOUNDS);
    assert(hw.stopRawCmds == 1u && hw.stopBsCmds == 1u);
    assert(hw.smmuUnmapCalls == 2u);
    assert(!ctrl.sessions[0].started);
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, sinfo.session_id, h264Idr, 0xa3000000ull, sizeof(h264Idr),
               smallOut.data(), 0xa4000000ull, static_cast<uint32_t>(smallOut.size()),
               2000ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME, &res) == TB376FC_VPU_ERR_SESSION);
    assert(tb376fc_iris_vpu_ctrl_drain_destroy_session(&ctrl, sinfo.session_id) == TB376FC_VPU_OK);

    /* Case D: decode_frame PSC ERR_BOUNDS with missing STOP ACK -> fail-closed keeps live IOVAs mapped. */
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 4u, &cfg, &sinfo) == TB376FC_VPU_OK);
    hw.injectPscOnDecode = true;
    hw.failStopAck = true;
    hw.smmuUnmapCalls = 0u;
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, sinfo.session_id, h264Idr, 0xa3000000ull, sizeof(h264Idr),
               smallOut.data(), 0xa4000000ull, static_cast<uint32_t>(smallOut.size()),
               3000ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME, &res) == TB376FC_VPU_ERR_BOUNDS);
    assert(hw.smmuUnmapCalls == 0u);
    assert(!ctrl.sessions[0].started);
    hw.failStopAck = false;
    assert(tb376fc_iris_vpu_ctrl_drain_destroy_session(&ctrl, sinfo.session_id) == TB376FC_VPU_OK);
    assert(tb376fc_iris_vpu_ctrl_shutdown(&ctrl) == TB376FC_VPU_OK);
}

static void testSuite7BootRollbackTimeoutAndFwUpload() {
    std::vector<uint8_t> fw(8192u, 0u);
    auto wr16 = [&](size_t off, uint16_t v) {
        fw[off] = static_cast<uint8_t>(v & 0xffu);
        fw[off + 1u] = static_cast<uint8_t>((v >> 8u) & 0xffu);
    };
    auto wr32 = [&](size_t off, uint32_t v) {
        for (size_t i = 0u; i < 4u; ++i) fw[off + i] = static_cast<uint8_t>((v >> (i * 8u)) & 0xffu);
    };
    fw[0] = 0x7fu; fw[1] = 'E'; fw[2] = 'L'; fw[3] = 'F';
    fw[4] = 1u; fw[5] = 1u; fw[6] = 1u;
    wr16(16u, 2u); wr16(18u, 40u); wr32(20u, 1u); wr32(24u, 0x00100000u);
    wr32(28u, 52u); wr16(40u, 52u); wr16(42u, 32u); wr16(44u, 2u);
    wr32(52u + 4u, 0x1000u); wr32(52u + 8u, 0x000ff000u); wr32(52u + 12u, 0x000ff000u);
    wr32(52u + 16u, 0x100u); wr32(52u + 20u, 0x100u); wr32(52u + 24u, 0x02000000u); wr32(52u + 28u, 0x1000u);
    const size_t ph1 = 84u;
    wr32(ph1 + 0u, 1u); wr32(ph1 + 4u, 0x1100u); wr32(ph1 + 8u, 0x00100000u); wr32(ph1 + 12u, 0x00100000u);
    wr32(ph1 + 16u, 0x0800u); wr32(ph1 + 20u, 0x1000u); wr32(ph1 + 24u, 0x08000005u); wr32(ph1 + 28u, 0x1000u);
    fw[0x1000u] = 0xa5u; fw[0x1100u] = 0x5au;

    std::vector<uint8_t> meta(65536u, 0u);
    std::vector<uint8_t> carveout(TB376FC_VPU_CARVEOUT_SIZE, 0u);
    std::vector<uint8_t> uc(256u * 1024u, 0u);

    /* Case A: PAS mem_setup / auth failure calls pas_shutdown(9) and collapses VideoCC. */
    {
        FakeVpuHw hw;
        hw.failPasMem = true;
        Tb376fcVpuMmioOps mmio{};
        mmio.ctx = &hw; mmio.read32 = simRead32; mmio.write32 = simWrite32; mmio.allow_writes = true;
        Tb376fcVpuSmcOps smc{};
        smc.ctx = &hw; smc.pas_is_supported = simPasSup; smc.pas_init_image = simPasInit;
        smc.pas_mem_setup = simPasMem; smc.pas_auth_and_reset = simPasAuth; smc.pas_shutdown = simPasShut;
        smc.mem_protect_video_var = simMemProtectVideoVar; smc.allow_mutating = true;
        Tb376fcVpuController ctrl{};
        assert(tb376fc_iris_vpu_ctrl_init(&ctrl, TB376FC_VPU_BOOT_ACTIVE, &mmio, &smc) == TB376FC_VPU_OK);
        assert(tb376fc_iris_vpu_ctrl_boot_fw(
                   &ctrl, fw.data(), fw.size(), meta.data(), 0xa0000000ull, meta.size(),
                   carveout.data(), TB376FC_VPU_CARVEOUT_BASE, carveout.size(),
                   uc.data(), 0xa1000000ull, uc.size()) == TB376FC_VPU_ERR_PAS);
        assert(hw.smcInit == 1u && hw.smcMem == 1u && hw.smcShut == 1u);
        assert(!ctrl.powered_on && !ctrl.fw_booted && !ctrl.sys_inited && !hw.clocked());
    }

    /* Case B: Boot failure after PAS_AUTH (mem_protect_video_var failure) shuts down PAS + VideoCC. */
    {
        FakeVpuHw hw;
        hw.failMemProtect = true;
        Tb376fcVpuMmioOps mmio{};
        mmio.ctx = &hw; mmio.read32 = simRead32; mmio.write32 = simWrite32; mmio.allow_writes = true;
        Tb376fcVpuSmcOps smc{};
        smc.ctx = &hw; smc.pas_is_supported = simPasSup; smc.pas_init_image = simPasInit;
        smc.pas_mem_setup = simPasMem; smc.pas_auth_and_reset = simPasAuth; smc.pas_shutdown = simPasShut;
        smc.mem_protect_video_var = simMemProtectVideoVar; smc.allow_mutating = true;
        Tb376fcVpuController ctrl{};
        assert(tb376fc_iris_vpu_ctrl_init(&ctrl, TB376FC_VPU_BOOT_ACTIVE, &mmio, &smc) == TB376FC_VPU_OK);
        assert(tb376fc_iris_vpu_ctrl_boot_fw(
                   &ctrl, fw.data(), fw.size(), meta.data(), 0xa0000000ull, meta.size(),
                   carveout.data(), TB376FC_VPU_CARVEOUT_BASE, carveout.size(),
                   uc.data(), 0xa1000000ull, uc.size()) == TB376FC_VPU_ERR_PAS);
        assert(hw.smcAuth == 1u && hw.smcMpv == 1u && hw.smcShut == 1u);
        assert(!ctrl.powered_on && !ctrl.fw_booted && !ctrl.sys_inited && !hw.clocked());
    }

    /* Case C: Non-PSC decode timeout STOPs both ports; missing STOP ACK flags dma_quiesce_required
     * and force_reset halts PAS + VideoCC before unmapping stuck IOVAs. */
    {
        FakeVpuHw hw;
        hw.injectPscOnDecode = false;
        Tb376fcVpuMmioOps mmio{};
        mmio.ctx = &hw; mmio.read32 = simRead32; mmio.write32 = simWrite32; mmio.allow_writes = true;
        mmio.smmu_hw_map = [](void *ctx, uint32_t, uint64_t, uint64_t, uint64_t, uint32_t) -> int {
            static_cast<FakeVpuHw *>(ctx)->smmuMapCalls += 1u; return 0;
        };
        mmio.smmu_hw_unmap = [](void *ctx, uint32_t, uint64_t, uint64_t) -> int {
            static_cast<FakeVpuHw *>(ctx)->smmuUnmapCalls += 1u; return 0;
        };
        Tb376fcVpuSmcOps smc{};
        smc.ctx = &hw; smc.pas_is_supported = simPasSup; smc.pas_init_image = simPasInit;
        smc.pas_mem_setup = simPasMem; smc.pas_auth_and_reset = simPasAuth; smc.pas_shutdown = simPasShut;
        smc.mem_protect_video_var = simMemProtectVideoVar; smc.allow_mutating = true;

        Tb376fcVpuController ctrl{};
        assert(tb376fc_iris_vpu_ctrl_init(&ctrl, TB376FC_VPU_BOOT_ACTIVE, &mmio, &smc) == TB376FC_VPU_OK);
        hw.simRings = &ctrl.rings;
        assert(tb376fc_iris_vpu_ctrl_boot_fw(
                   &ctrl, fw.data(), fw.size(), meta.data(), 0xa0000000ull, meta.size(),
                   carveout.data(), TB376FC_VPU_CARVEOUT_BASE, carveout.size(),
                   uc.data(), 0xa1000000ull, uc.size()) == TB376FC_VPU_OK);

        Tb376fcVpuSessionConfig cfg{TB376FC_VPU_CODEC_H264, 640u, 360u, TB376FC_VPU_COLOR_NV12_LINEAR, 0u, 0u};
        Tb376fcVpuSessionInfo sinfo{};
        ctrl.scratch_pa = 0xa5000000ull;
        ctrl.scratch_bytes = 12u * 1024u * 1024u;
        assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 10u, &cfg, &sinfo) == TB376FC_VPU_OK);
        const uint8_t h264Idr[] = {0, 0, 0, 1, 0x67, 0x42, 0xc0, 0x1f, 0, 0, 0, 1, 0x65, 0x88, 0x84, 0x00};
        std::vector<uint8_t> outBuf(2u * 1024u * 1024u, 0u);
        Tb376fcVpuDecodeResult res{};

        /* Timeout with working STOP ACK -> stops both ports and unmaps cleanly. */
        hw.dropDecodeReply = true;
        hw.failStopAck = false;
        hw.stopRawCmds = 0u; hw.stopBsCmds = 0u; hw.smmuUnmapCalls = 0u;
        assert(tb376fc_iris_vpu_ctrl_decode_frame(
                   &ctrl, sinfo.session_id, h264Idr, 0xa3000000ull, sizeof(h264Idr),
                   outBuf.data(), 0xa4000000ull, static_cast<uint32_t>(outBuf.size()),
                   4000ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME, &res) == TB376FC_VPU_ERR_TIMEOUT);
        assert(hw.stopRawCmds == 1u && hw.stopBsCmds == 1u);
        assert(hw.smmuUnmapCalls == 2u);
        assert(!ctrl.dma_quiesce_required);
        assert(tb376fc_iris_vpu_ctrl_drain_destroy_session(&ctrl, sinfo.session_id) == TB376FC_VPU_OK);

        /* Timeout with missing STOP ACK -> flags dma_quiesce_required, then force_reset tears down cleanly. */
        assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 11u, &cfg, &sinfo) == TB376FC_VPU_OK);
        hw.failStopAck = true;
        hw.smmuUnmapCalls = 0u;
        assert(tb376fc_iris_vpu_ctrl_decode_frame(
                   &ctrl, sinfo.session_id, h264Idr, 0xa3000000ull, sizeof(h264Idr),
                   outBuf.data(), 0xa4000000ull, static_cast<uint32_t>(outBuf.size()),
                   5000ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME, &res) == TB376FC_VPU_ERR_TIMEOUT);
        assert(hw.smmuUnmapCalls == 0u);
        assert(ctrl.dma_quiesce_required);
        assert(tb376fc_iris_vpu_ctrl_force_reset(&ctrl) == TB376FC_VPU_OK);
        assert(hw.smcShut == 1u);
        assert(!hw.clocked() && !ctrl.powered_on && !ctrl.fw_booted && !ctrl.sys_inited);
        assert(!ctrl.dma_quiesce_required);
        assert(hw.smmuUnmapCalls >= 2u);
    }

    /* Case D: Contiguous firmware upload validation + reject after boot/staged. */
    {
        Tb376fcVpuFwUploadState up{};
        bool done = false;
        /* Out-of-order start at offset > 0 rejected. */
        assert(tb376fc_vpu_validate_fw_chunk(&up, false, 0u, 4096u, 8192u, 4096u, &done) == TB376FC_VPU_ERR_ARG);
        /* Valid sequential two-chunk upload. */
        assert(tb376fc_vpu_validate_fw_chunk(&up, false, 0u, 0u, 8192u, 4096u, &done) == TB376FC_VPU_OK && !done);
        /* Gap or mismatched total rejected. */
        assert(tb376fc_vpu_validate_fw_chunk(&up, false, 0u, 5120u, 8192u, 3072u, &done) == TB376FC_VPU_ERR_ARG);
        assert(tb376fc_vpu_validate_fw_chunk(&up, false, 0u, 4096u, 16384u, 4096u, &done) == TB376FC_VPU_ERR_ARG);
        /* Exact contiguous final chunk completes upload. */
        assert(tb376fc_vpu_validate_fw_chunk(&up, false, 0u, 4096u, 8192u, 4096u, &done) == TB376FC_VPU_OK && done);
        /* Subsequent upload after staged or booted rejected with ERR_STATE. */
        assert(tb376fc_vpu_validate_fw_chunk(&up, false, 8192u, 0u, 8192u, 8192u, &done) == TB376FC_VPU_ERR_STATE);
        assert(tb376fc_vpu_validate_fw_chunk(&up, true, 0u, 0u, 8192u, 8192u, &done) == TB376FC_VPU_ERR_STATE);
    }
}

static void testSuite8ConcurrencyCloseRecoveryAndMultiPsc() {
    std::vector<uint8_t> fw(8192u, 0u);
    auto wr16 = [&](size_t off, uint16_t v) {
        fw[off] = static_cast<uint8_t>(v & 0xffu);
        fw[off + 1u] = static_cast<uint8_t>((v >> 8u) & 0xffu);
    };
    auto wr32 = [&](size_t off, uint32_t v) {
        for (size_t i = 0u; i < 4u; ++i) fw[off + i] = static_cast<uint8_t>((v >> (i * 8u)) & 0xffu);
    };
    fw[0] = 0x7fu; fw[1] = 'E'; fw[2] = 'L'; fw[3] = 'F';
    fw[4] = 1u; fw[5] = 1u; fw[6] = 1u;
    wr16(16u, 2u); wr16(18u, 40u); wr32(20u, 1u); wr32(24u, 0x00100000u);
    wr32(28u, 52u); wr16(40u, 52u); wr16(42u, 32u); wr16(44u, 2u);
    wr32(52u + 4u, 0x1000u); wr32(52u + 8u, 0x000ff000u); wr32(52u + 12u, 0x000ff000u);
    wr32(52u + 16u, 0x100u); wr32(52u + 20u, 0x100u); wr32(52u + 24u, 0x02000000u); wr32(52u + 28u, 0x1000u);
    const size_t ph1 = 84u;
    wr32(ph1 + 0u, 1u); wr32(ph1 + 4u, 0x1100u); wr32(ph1 + 8u, 0x00100000u); wr32(ph1 + 12u, 0x00100000u);
    wr32(ph1 + 16u, 0x0800u); wr32(ph1 + 20u, 0x1000u); wr32(ph1 + 24u, 0x08000005u); wr32(ph1 + 28u, 0x1000u);
    fw[0x1000u] = 0xa5u; fw[0x1100u] = 0x5au;

    struct SimDpbPoolMgr {
        struct Pool {
            bool inUse = false;
            uint32_t sessionId = 0u;
            uint32_t gen = 0u;
            uint32_t slotBytes = 0u;
        };
        enum : uint32_t { kCap = TB376FC_VPU_MAX_SESSIONS * 2u }; /* 8 pools (matches Tb376fcVpu.cpp) */
        Pool pools[kCap];
        uint32_t nextGen = 0u;
        uint64_t nextIova = 0x50000000ull;
        uint32_t acquireCalls = 0u;
        uint32_t releaseCalls = 0u;
        uint32_t supersededReleaseCalls = 0u;
        uint32_t supersededPoolsFreed = 0u;
        uint32_t livePools = 0u;
        uint32_t peakPools = 0u;

        static int acquireFn(void *raw, uint32_t sid, uint32_t slotCount, uint32_t slotBytes, Tb376fcVpuDpbSlot *outSlots) {
            auto *m = static_cast<SimDpbPoolMgr *>(raw);
            m->acquireCalls += 1u;
            Pool *p = nullptr;
            for (uint32_t i = 0u; i < kCap; ++i) {
                if (!m->pools[i].inUse) { p = &m->pools[i]; break; }
            }
            if (!p) return TB376FC_VPU_ERR_NOMEM;
            p->inUse = true;
            p->sessionId = sid;
            p->gen = ++m->nextGen;
            p->slotBytes = slotBytes;
            m->livePools += 1u;
            if (m->livePools > m->peakPools) m->peakPools = m->livePools;
            for (uint32_t d = 0u; d < slotCount; ++d) {
                outSlots[d].iova = m->nextIova;
                outSlots[d].bytes = slotBytes;
                outSlots[d].reserved = 0u;
                m->nextIova += static_cast<uint64_t>(slotBytes);
            }
            return TB376FC_VPU_OK;
        }
        static void releaseFn(void *raw, uint32_t sid) {
            auto *m = static_cast<SimDpbPoolMgr *>(raw);
            m->releaseCalls += 1u;
            for (uint32_t i = 0u; i < kCap; ++i) {
                if (m->pools[i].inUse && m->pools[i].sessionId == sid) {
                    m->pools[i] = Pool{};
                    m->livePools -= 1u;
                }
            }
        }
        static void releaseSupersededFn(void *raw, uint32_t sid) {
            auto *m = static_cast<SimDpbPoolMgr *>(raw);
            m->supersededReleaseCalls += 1u;
            uint32_t newestGen = 0u;
            for (uint32_t i = 0u; i < kCap; ++i) {
                if (m->pools[i].inUse && m->pools[i].sessionId == sid && m->pools[i].gen > newestGen) {
                    newestGen = m->pools[i].gen;
                }
            }
            for (uint32_t i = 0u; i < kCap; ++i) {
                if (m->pools[i].inUse && m->pools[i].sessionId == sid && m->pools[i].gen < newestGen) {
                    m->pools[i] = Pool{};
                    m->livePools -= 1u;
                    m->supersededPoolsFreed += 1u;
                }
            }
        }
    };

    FakeVpuHw hw;
    hw.injectPscOnDecode = false;
    Tb376fcVpuMmioOps mmio{};
    mmio.ctx = &hw; mmio.read32 = simRead32; mmio.write32 = simWrite32; mmio.allow_writes = true;
    mmio.smmu_hw_map = simSmmuHwMap; mmio.smmu_hw_unmap = simSmmuHwUnmap;
    Tb376fcVpuSmcOps smc{};
    smc.ctx = &hw; smc.pas_is_supported = simPasSup; smc.pas_init_image = simPasInit;
    smc.pas_mem_setup = simPasMem; smc.pas_auth_and_reset = simPasAuth; smc.pas_shutdown = simPasShut;
    smc.mem_protect_video_var = simMemProtectVideoVar; smc.allow_mutating = true;

    SimDpbPoolMgr dpbMgr;
    Tb376fcVpuDpbOps dpbOps = {
        &dpbMgr, &SimDpbPoolMgr::acquireFn, &SimDpbPoolMgr::releaseFn, &SimDpbPoolMgr::releaseSupersededFn
    };
    tb376fc_iris_vpu_ctrl_set_dpb_ops(&dpbOps);

    Tb376fcVpuController ctrl{};
    assert(tb376fc_iris_vpu_ctrl_init(&ctrl, TB376FC_VPU_BOOT_ACTIVE, &mmio, &smc) == TB376FC_VPU_OK);
    hw.simRings = &ctrl.rings;
    hw.simMmio = &ctrl.mmio;

    std::vector<uint8_t> meta(65536u, 0u);
    std::vector<uint8_t> carveout(TB376FC_VPU_CARVEOUT_SIZE, 0u);
    std::vector<uint8_t> uc(TB376FC_VPU_HFI_UC_REGION_BYTES, 0u);
    assert(tb376fc_iris_vpu_ctrl_boot_fw(
               &ctrl, fw.data(), fw.size(),
               meta.data(), 0xa1000000ull, meta.size(),
               carveout.data(), TB376FC_VPU_CARVEOUT_BASE, carveout.size(),
               uc.data(), 0xa2000000ull, uc.size()) == TB376FC_VPU_OK);
    ctrl.scratch_pa = 0xa5000000ull;
    ctrl.scratch_bytes = 12u * 1024u * 1024u;

    const uint8_t h264Idr[] = {0, 0, 0, 1, 0x67, 0x42, 0xc0, 0x1f, 0, 0, 0, 1, 0x65, 0x88, 0x84, 0x00};
    std::vector<uint8_t> outBuf4k(16u * 1024u * 1024u, 0u);

    /* Case A: Concurrent session guard prevents 2nd session from colliding on global ctrl->scratch_iova. */
    Tb376fcVpuSessionConfig cfg480{
        TB376FC_VPU_CODEC_H264, 640u, 480u, TB376FC_VPU_COLOR_NV12_LINEAR, TB376FC_VPU_WORK_MODE_2STAGE, 0u
    };
    Tb376fcVpuSessionInfo s1{}, s2{};
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 42u, &cfg480, &s1) == TB376FC_VPU_OK);
    assert(hw.openCmds == 1u && dpbMgr.livePools == 1u);
    assert(ctrl.sessions[0].dpb_next_base_index == TB376FC_VPU_DPB_SLOT_COUNT);
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 99u, &cfg480, &s2) == TB376FC_VPU_ERR_BUSY);
    assert(hw.openCmds == 1u); /* Zero HFI_CMD_OPEN sent when busy! */
    assert(dpbMgr.livePools == 1u);

    /* Case B: Multi-PSC adaptive-bitrate growth 480p -> 720p -> 1080p -> 4K (+ shrink + 9-step ABR stress). */
    const struct { uint32_t w; uint32_t h; } pscSteps[] = {
        { 1280u, 720u },
        { 1920u, 1080u },
        { 3840u, 2160u },
    };
    for (uint32_t k = 0u; k < 3u; ++k) {
        hw.injectPscOnDecode = true;
        hw.pscInjectWidth = pscSteps[k].w;
        hw.pscInjectHeight = pscSteps[k].h;
        Tb376fcVpuDecodeResult res{};
        assert(tb376fc_iris_vpu_ctrl_decode_frame(
                   &ctrl, s1.session_id, h264Idr, 0xa3000000ull, sizeof(h264Idr),
                   outBuf4k.data(), 0xa4000000ull, static_cast<uint32_t>(outBuf4k.size()),
                   1000ull * (k + 1u), TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME, &res) == TB376FC_VPU_OK);
        assert(res.psc_changed == 1u && res.width == pscSteps[k].w && res.height == pscSteps[k].h);
        assert(ctrl.sessions[0].dpb_next_base_index == (k + 2u) * TB376FC_VPU_DPB_SLOT_COUNT);
        assert(dpbMgr.livePools == 1u); /* Superseded pool freed immediately after PSC flush! */
    }
    assert(hw.dpbIndicesSeen.size() == 16u);
    for (uint32_t idx = 0u; idx < 16u; ++idx) {
        assert(hw.dpbIndicesSeen[idx] == idx); /* Strictly unique DPB indices 0..15 — ZERO collisions! */
    }
    assert(dpbMgr.peakPools == 2u && dpbMgr.supersededPoolsFreed == 3u);

    /* Resolution shrink 4K -> 1080p reuses existing 4K DPB pool without realloc or baseIndex bump. */
    const uint32_t prevAcq = dpbMgr.acquireCalls;
    hw.injectPscOnDecode = true;
    hw.pscInjectWidth = 1920u;
    hw.pscInjectHeight = 1080u;
    {
        Tb376fcVpuDecodeResult res{};
        assert(tb376fc_iris_vpu_ctrl_decode_frame(
                   &ctrl, s1.session_id, h264Idr, 0xa3000000ull, sizeof(h264Idr),
                   outBuf4k.data(), 0xa4000000ull, static_cast<uint32_t>(outBuf4k.size()),
                   5000ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME, &res) == TB376FC_VPU_OK);
        assert(res.psc_changed == 1u && res.width == 1920u && res.height == 1080u);
    }
    assert(dpbMgr.acquireCalls == prevAcq && dpbMgr.livePools == 1u);
    assert(ctrl.sessions[0].dpb_next_base_index == 16u);

    /* Close session 1 cleanly -> frees active DPB pool & unlocks next session. */
    assert(tb376fc_iris_vpu_ctrl_drain_destroy_session(&ctrl, s1.session_id) == TB376FC_VPU_OK);
    assert(dpbMgr.livePools == 0u);

    /* Case C: 9 consecutive PSC growths exceed the 8-slot dpbPools[] cap — proves ZERO pool leaks! */
    Tb376fcVpuSessionConfig cfgSmall{
        TB376FC_VPU_CODEC_H264, 320u, 240u, TB376FC_VPU_COLOR_NV12_LINEAR, TB376FC_VPU_WORK_MODE_2STAGE, 0u
    };
    hw.dpbIndicesSeen.clear();
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 77u, &cfgSmall, &s2) == TB376FC_VPU_OK);
    for (uint32_t step = 1u; step <= 9u; ++step) {
        hw.injectPscOnDecode = true;
        hw.pscInjectWidth = 384u * step;
        hw.pscInjectHeight = 240u * step;
        Tb376fcVpuDecodeResult res{};
        assert(tb376fc_iris_vpu_ctrl_decode_frame(
                   &ctrl, s2.session_id, h264Idr, 0xa3000000ull, sizeof(h264Idr),
                   outBuf4k.data(), 0xa4000000ull, static_cast<uint32_t>(outBuf4k.size()),
                   10000ull + step, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME, &res) == TB376FC_VPU_OK);
        assert(dpbMgr.livePools == 1u);
    }
    assert(dpbMgr.peakPools == 2u);
    for (size_t i = 0u; i < hw.dpbIndicesSeen.size(); ++i) {
        assert(hw.dpbIndicesSeen[i] == static_cast<uint32_t>(i));
    }

    /* Case D: Failed clientClose() (hung FW fails CLOSE ACK) escalates to force_reset + DPB/scratch release
     *         so no session is orphaned and VPU S2Idle collapse + subsequent re-boot succeed cleanly! */
    Tb376fcVpuIdleFsm idleFsm{};
    tb376fc_vpu_idle_init(&idleFsm, 1u);
    tb376fc_vpu_idle_on_fw_booted(&idleFsm, 0ull);
    tb376fc_vpu_idle_on_session_open(&idleFsm, 10ull);
    hw.failCloseAck = true;
    hw.smcShut = 0u;
    uint32_t closedCnt = 0u;
    bool didForceReset = false;
    assert(tb376fc_iris_vpu_ctrl_close_client_sessions(&ctrl, 77u, &closedCnt, &didForceReset) == TB376FC_VPU_OK);
    assert(closedCnt == 0u && didForceReset);
    assert(hw.smcShut == 1u && !hw.clocked());
    assert(!ctrl.powered_on && !ctrl.fw_booted && !ctrl.sys_inited);
    assert(!ctrl.sessions[0].active && dpbMgr.livePools == 0u && ctrl.scratch_iova == 0ull);

    /* Simulate clientClose() idle FSM completion & verify clean re-boot + new session decode! */
    idleFsm.active_sessions = 0u;
    tb376fc_vpu_idle_on_collapsed(&idleFsm);
    assert(idleFsm.state == TB376FC_VPU_IDLE_STATE_COLLAPSED && idleFsm.collapse_count == 1u);

    hw.failCloseAck = false;
    assert(tb376fc_iris_vpu_ctrl_boot_fw(
               &ctrl, fw.data(), fw.size(),
               meta.data(), 0xa1000000ull, meta.size(),
               carveout.data(), TB376FC_VPU_CARVEOUT_BASE, carveout.size(),
               uc.data(), 0xa2000000ull, uc.size()) == TB376FC_VPU_OK);
    tb376fc_vpu_idle_on_fw_booted(&idleFsm, 100ull);
    assert(idleFsm.rewake_count == 1u);
    ctrl.scratch_pa = 0xa5000000ull;
    ctrl.scratch_bytes = 12u * 1024u * 1024u;
    Tb376fcVpuSessionInfo s3{};
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 88u, &cfg480, &s3) == TB376FC_VPU_OK);
    assert(tb376fc_iris_vpu_ctrl_close_client_sessions(&ctrl, 88u, &closedCnt, &didForceReset) == TB376FC_VPU_OK);
    assert(closedCnt == 1u && !didForceReset && dpbMgr.livePools == 0u);
    assert(tb376fc_iris_vpu_ctrl_shutdown(&ctrl) == TB376FC_VPU_OK);
    tb376fc_iris_vpu_ctrl_set_dpb_ops(nullptr);
}

static void testSuite9VideoToolboxBridgeHelpers() {
    /* 1. Annex-B NAL append + AVCC (H.264) -> Annex-B conversion */
    const uint8_t sps[] = {0x67, 0x42, 0xc0, 0x1e, 0xda, 0x08};
    const uint8_t pps[] = {0x68, 0xce, 0x0f, 0x2c};
    const uint8_t idr[] = {0x65, 0x88, 0x84, 0x19, 0xc4};
    const uint8_t nonIdr[] = {0x41, 0x9a, 0x01, 0x02};

    uint8_t psBuf[64]{};
    size_t psPos = 0u;
    assert(tb376fc_iris_vpu_append_annexb_nal(sps, sizeof(sps), psBuf, sizeof(psBuf), &psPos) == TB376FC_VPU_OK);
    assert(tb376fc_iris_vpu_append_annexb_nal(pps, sizeof(pps), psBuf, sizeof(psBuf), &psPos) == TB376FC_VPU_OK);
    assert(psPos == (4u + sizeof(sps) + 4u + sizeof(pps)));
    assert(tb376fc_iris_vpu_append_annexb_nal(sps, sizeof(sps), psBuf, psPos + 3u, &psPos) == TB376FC_VPU_ERR_BOUNDS);
    assert(tb376fc_iris_vpu_append_annexb_nal(nullptr, 4u, psBuf, sizeof(psBuf), &psPos) == TB376FC_VPU_ERR_ARG);
    assert(tb376fc_iris_vpu_append_annexb_nal(sps, 0u, psBuf, sizeof(psBuf), &psPos) == TB376FC_VPU_ERR_ARG);

    /* 4-byte AVCC sample containing IDR + non-IDR */
    std::vector<uint8_t> avcc4;
    avcc4.insert(avcc4.end(), {0x00, 0x00, 0x00, static_cast<uint8_t>(sizeof(idr))});
    avcc4.insert(avcc4.end(), idr, idr + sizeof(idr));
    avcc4.insert(avcc4.end(), {0x00, 0x00, 0x00, static_cast<uint8_t>(sizeof(nonIdr))});
    avcc4.insert(avcc4.end(), nonIdr, nonIdr + sizeof(nonIdr));

    uint8_t annexOut[128]{};
    size_t written = 0u;
    bool hasIdr = false;
    uint32_t nalCount = 0u;
    assert(tb376fc_iris_vpu_avcc_to_annexb(
               TB376FC_VPU_CODEC_H264, psBuf, psPos, avcc4.data(), avcc4.size(), 4u,
               annexOut, sizeof(annexOut), &written, &hasIdr, &nalCount) == TB376FC_VPU_OK);
    assert(written == psPos + 4u + sizeof(idr) + 4u + sizeof(nonIdr));
    assert(hasIdr && nalCount == 4u);
    bool valIdr = false;
    uint32_t valCount = 0u;
    assert(tb376fc_iris_vpu_validate_annexb(
               TB376FC_VPU_CODEC_H264, annexOut, written, &valIdr, &valCount) == TB376FC_VPU_OK);
    assert(valIdr && valCount == 4u);

    /* 2-byte and 1-byte AVCC non-IDR */
    std::vector<uint8_t> avcc2{0x00, static_cast<uint8_t>(sizeof(nonIdr))};
    avcc2.insert(avcc2.end(), nonIdr, nonIdr + sizeof(nonIdr));
    assert(tb376fc_iris_vpu_avcc_to_annexb(
               TB376FC_VPU_CODEC_H264, nullptr, 0u, avcc2.data(), avcc2.size(), 2u,
               annexOut, sizeof(annexOut), &written, &hasIdr, &nalCount) == TB376FC_VPU_OK);
    assert(!hasIdr && nalCount == 1u && written == 4u + sizeof(nonIdr));

    std::vector<uint8_t> avcc1{static_cast<uint8_t>(sizeof(nonIdr))};
    avcc1.insert(avcc1.end(), nonIdr, nonIdr + sizeof(nonIdr));
    assert(tb376fc_iris_vpu_avcc_to_annexb(
               TB376FC_VPU_CODEC_H264, nullptr, 0u, avcc1.data(), avcc1.size(), 1u,
               annexOut, sizeof(annexOut), &written, &hasIdr, &nalCount) == TB376FC_VPU_OK);
    assert(!hasIdr && nalCount == 1u && written == 4u + sizeof(nonIdr));

    /* 2. HEVC HVCC -> Annex-B (VPS + SPS + PPS + IDR_W_RADL / CRA_NUT) */
    const uint8_t hevcVps[] = {0x40, 0x01, 0x0c, 0x01};
    const uint8_t hevcSps[] = {0x42, 0x01, 0x01, 0x01};
    const uint8_t hevcPps[] = {0x44, 0x01, 0xc0, 0xf2};
    const uint8_t hevcIdr[] = {0x26, 0x01, 0xaf, 0x08, 0x10}; /* NAL type 19 = IDR_W_RADL */
    const uint8_t hevcCra[] = {0x2a, 0x01, 0x55, 0xaa};       /* NAL type 21 = CRA_NUT */
    uint8_t hevcPs[64]{};
    size_t hevcPsPos = 0u;
    assert(tb376fc_iris_vpu_append_annexb_nal(hevcVps, sizeof(hevcVps), hevcPs, sizeof(hevcPs), &hevcPsPos) == TB376FC_VPU_OK);
    assert(tb376fc_iris_vpu_append_annexb_nal(hevcSps, sizeof(hevcSps), hevcPs, sizeof(hevcPs), &hevcPsPos) == TB376FC_VPU_OK);
    assert(tb376fc_iris_vpu_append_annexb_nal(hevcPps, sizeof(hevcPps), hevcPs, sizeof(hevcPs), &hevcPsPos) == TB376FC_VPU_OK);
    std::vector<uint8_t> hvcc4{0x00, 0x00, 0x00, static_cast<uint8_t>(sizeof(hevcIdr))};
    hvcc4.insert(hvcc4.end(), hevcIdr, hevcIdr + sizeof(hevcIdr));
    assert(tb376fc_iris_vpu_avcc_to_annexb(
               TB376FC_VPU_CODEC_HEVC, hevcPs, hevcPsPos, hvcc4.data(), hvcc4.size(), 4u,
               annexOut, sizeof(annexOut), &written, &hasIdr, &nalCount) == TB376FC_VPU_OK);
    assert(hasIdr && nalCount == 4u);
    assert(tb376fc_iris_vpu_validate_annexb(
               TB376FC_VPU_CODEC_HEVC, annexOut, written, &valIdr, &valCount) == TB376FC_VPU_OK);
    assert(valIdr && valCount == 4u);

    std::vector<uint8_t> hvccCra{0x00, 0x00, 0x00, static_cast<uint8_t>(sizeof(hevcCra))};
    hvccCra.insert(hvccCra.end(), hevcCra, hevcCra + sizeof(hevcCra));
    assert(tb376fc_iris_vpu_avcc_to_annexb(
               TB376FC_VPU_CODEC_HEVC, nullptr, 0u, hvccCra.data(), hvccCra.size(), 4u,
               annexOut, sizeof(annexOut), &written, &hasIdr, &nalCount) == TB376FC_VPU_OK);
    assert(hasIdr && nalCount == 1u);

    /* Malformed AVCC / HVCC inputs fail closed */
    assert(tb376fc_iris_vpu_avcc_to_annexb(
               TB376FC_VPU_CODEC_H264, nullptr, 0u, avcc4.data(), avcc4.size(), 3u,
               annexOut, sizeof(annexOut), &written, nullptr, nullptr) == TB376FC_VPU_ERR_FORMAT);
    assert(tb376fc_iris_vpu_avcc_to_annexb(
               TB376FC_VPU_CODEC_VP9, nullptr, 0u, avcc4.data(), avcc4.size(), 4u,
               annexOut, sizeof(annexOut), &written, nullptr, nullptr) == TB376FC_VPU_ERR_FORMAT);
    const uint8_t badZeroLen[] = {0x00, 0x00, 0x00, 0x00};
    assert(tb376fc_iris_vpu_avcc_to_annexb(
               TB376FC_VPU_CODEC_H264, nullptr, 0u, badZeroLen, sizeof(badZeroLen), 4u,
               annexOut, sizeof(annexOut), &written, nullptr, nullptr) == TB376FC_VPU_ERR_FORMAT);
    const uint8_t badOverflowLen[] = {0xff, 0xff, 0xff, 0xff, 0x65};
    assert(tb376fc_iris_vpu_avcc_to_annexb(
               TB376FC_VPU_CODEC_H264, nullptr, 0u, badOverflowLen, sizeof(badOverflowLen), 4u,
               annexOut, sizeof(annexOut), &written, nullptr, nullptr) == TB376FC_VPU_ERR_FORMAT);
    const uint8_t badTruncLen[] = {0x00, 0x00};
    assert(tb376fc_iris_vpu_avcc_to_annexb(
               TB376FC_VPU_CODEC_H264, nullptr, 0u, badTruncLen, sizeof(badTruncLen), 4u,
               annexOut, sizeof(annexOut), &written, nullptr, nullptr) == TB376FC_VPU_ERR_FORMAT);
    assert(tb376fc_iris_vpu_avcc_to_annexb(
               TB376FC_VPU_CODEC_H264, psBuf, psPos, avcc4.data(), avcc4.size(), 4u,
               annexOut, 10u, &written, nullptr, nullptr) == TB376FC_VPU_ERR_BOUNDS);
    const uint8_t badPsNoSc[] = {0x67, 0x42, 0xc0, 0x1e, 0xda};
    assert(tb376fc_iris_vpu_avcc_to_annexb(
               TB376FC_VPU_CODEC_H264, badPsNoSc, sizeof(badPsNoSc), avcc4.data(), avcc4.size(), 4u,
               annexOut, sizeof(annexOut), &written, nullptr, nullptr) == TB376FC_VPU_ERR_FORMAT);
    assert(tb376fc_iris_vpu_avcc_to_annexb(
               TB376FC_VPU_CODEC_H264, nullptr, 8u, avcc4.data(), avcc4.size(), 4u,
               annexOut, sizeof(annexOut), &written, nullptr, nullptr) == TB376FC_VPU_ERR_ARG);

    /* 3. Iris linear NV12 -> IOSurface '420v'/'420f' planar stride copy + non-zero raw_offset */
    const uint32_t w = 336u;
    const uint32_t h = 192u;
    Tb376fcVpu420vLayout irisLay{};
    assert(tb376fc_iris_vpu_calc_420v_layout(w, h, TB376FC_VPU_COLOR_NV12_LINEAR, &irisLay) == TB376FC_VPU_OK);
    assert(irisLay.y_stride == 384u && irisLay.uv_stride == 384u);
    const uint64_t rawOff = 64ull;
    std::vector<uint8_t> irisSrc(static_cast<size_t>(irisLay.total_bytes + rawOff), 0x5au);
    for (uint32_t y = 0u; y < h; ++y) {
        for (uint32_t x = 0u; x < w; ++x) {
            irisSrc[static_cast<size_t>(rawOff + irisLay.y_offset) + y * irisLay.y_stride + x] =
                static_cast<uint8_t>((y * 7u + x * 3u) & 0xffu);
        }
    }
    for (uint32_t y = 0u; y < h / 2u; ++y) {
        for (uint32_t x = 0u; x < w; ++x) {
            irisSrc[static_cast<size_t>(rawOff + irisLay.uv_offset) + y * irisLay.uv_stride + x] =
                static_cast<uint8_t>((0x80u + y * 5u + x) & 0xffu);
        }
    }

    const uint32_t dstYStride = 352u;
    const uint32_t dstUvStride = 368u;
    std::vector<uint8_t> dstY(static_cast<size_t>(dstYStride) * h, 0xeeu);
    std::vector<uint8_t> dstUv(static_cast<size_t>(dstUvStride) * (h / 2u), 0xddu);
    assert(tb376fc_iris_vpu_copy_nv12_to_420v_planes(
               irisSrc.data(), irisSrc.size(),
               rawOff + irisLay.y_offset, irisLay.y_stride,
               rawOff + irisLay.uv_offset, irisLay.uv_stride,
               w, h,
               dstY.data(), dstY.size(), dstYStride,
               dstUv.data(), dstUv.size(), dstUvStride) == TB376FC_VPU_OK);
    for (uint32_t y = 0u; y < h; ++y) {
        for (uint32_t x = 0u; x < w; ++x) {
            assert(dstY[y * dstYStride + x] == static_cast<uint8_t>((y * 7u + x * 3u) & 0xffu));
        }
        for (uint32_t x = w; x < dstYStride; ++x) {
            assert(dstY[y * dstYStride + x] == 0xeeu);
        }
    }
    for (uint32_t y = 0u; y < h / 2u; ++y) {
        for (uint32_t x = 0u; x < w; ++x) {
            assert(dstUv[y * dstUvStride + x] == static_cast<uint8_t>((0x80u + y * 5u + x) & 0xffu));
        }
        for (uint32_t x = w; x < dstUvStride; ++x) {
            assert(dstUv[y * dstUvStride + x] == 0xddu);
        }
    }

    /* Negative bounds, format, and overlap checks */
    assert(tb376fc_iris_vpu_copy_nv12_to_420v_planes(
               irisSrc.data(), irisSrc.size(), rawOff, irisLay.y_stride,
               rawOff + irisLay.uv_offset, irisLay.uv_stride, 335u, h,
               dstY.data(), dstY.size(), dstYStride, dstUv.data(), dstUv.size(), dstUvStride) == TB376FC_VPU_ERR_FORMAT);
    assert(tb376fc_iris_vpu_copy_nv12_to_420v_planes(
               irisSrc.data(), irisSrc.size(), rawOff, 320u,
               rawOff + irisLay.uv_offset, irisLay.uv_stride, w, h,
               dstY.data(), dstY.size(), dstYStride, dstUv.data(), dstUv.size(), dstUvStride) == TB376FC_VPU_ERR_FORMAT);
    assert(tb376fc_iris_vpu_copy_nv12_to_420v_planes(
               irisSrc.data(), irisSrc.size(), rawOff, irisLay.y_stride,
               rawOff + irisLay.uv_offset, irisLay.uv_stride, w, h,
               dstY.data(), static_cast<size_t>(h - 1u) * dstYStride + w - 1u, dstYStride,
               dstUv.data(), dstUv.size(), dstUvStride) == TB376FC_VPU_ERR_BOUNDS);
    assert(tb376fc_iris_vpu_copy_nv12_to_420v_planes(
               irisSrc.data(), irisSrc.size(), rawOff, irisLay.y_stride,
               rawOff + 1024ull, irisLay.uv_stride, w, h,
               dstY.data(), dstY.size(), dstYStride, dstUv.data(), dstUv.size(), dstUvStride) == TB376FC_VPU_ERR_OVERLAP);
    std::vector<uint8_t> sharedDst(static_cast<size_t>(dstYStride) * h + 4096u, 0u);
    assert(tb376fc_iris_vpu_copy_nv12_to_420v_planes(
               irisSrc.data(), irisSrc.size(), rawOff, irisLay.y_stride,
               rawOff + irisLay.uv_offset, irisLay.uv_stride, w, h,
               sharedDst.data(), sharedDst.size(), dstYStride,
               sharedDst.data() + 1024u, sharedDst.size() - 1024u, dstUvStride) == TB376FC_VPU_ERR_OVERLAP);
    assert(tb376fc_iris_vpu_copy_nv12_to_420v_planes(
               irisSrc.data(), irisSrc.size(), rawOff, irisLay.y_stride,
               rawOff + irisLay.uv_offset, irisLay.uv_stride, w, h,
               irisSrc.data() + rawOff, static_cast<size_t>(irisLay.y_plane_bytes), irisLay.y_stride,
               dstUv.data(), dstUv.size(), dstUvStride) == TB376FC_VPU_ERR_OVERLAP);

    /* 4. Zero-copy IOSurface '420v'/'420f' compatibility detector */
    Tb376fcVpu420vLayout fhdLay{};
    assert(tb376fc_iris_vpu_calc_420v_layout(1920u, 1080u, TB376FC_VPU_COLOR_NV12_LINEAR, &fhdLay) == TB376FC_VPU_OK);
    Tb376fcVpu420vPlaneDesc zc{};
    zc.pixel_format = TB376FC_VPU_FOURCC_420V;
    zc.color_format = TB376FC_VPU_COLOR_NV12_LINEAR;
    zc.width = 1920u;
    zc.height = 1080u;
    zc.y_offset = 0ull;
    zc.y_stride = fhdLay.y_stride;
    zc.uv_offset = fhdLay.uv_offset;
    zc.uv_stride = fhdLay.uv_stride;
    zc.alloc_bytes = fhdLay.total_bytes;
    assert(tb376fc_iris_vpu_420v_is_zerocopy_compatible(&zc));
    zc.pixel_format = TB376FC_VPU_FOURCC_420F;
    assert(tb376fc_iris_vpu_420v_is_zerocopy_compatible(&zc));
    zc.y_stride = 1920u + 64u;
    assert(!tb376fc_iris_vpu_420v_is_zerocopy_compatible(&zc));
    zc.y_stride = fhdLay.y_stride;
    zc.uv_offset = fhdLay.uv_offset + 4096ull;
    assert(!tb376fc_iris_vpu_420v_is_zerocopy_compatible(&zc));
    zc.uv_offset = fhdLay.uv_offset;
    zc.color_format = TB376FC_VPU_COLOR_NV12_UBWC;
    assert(!tb376fc_iris_vpu_420v_is_zerocopy_compatible(&zc));
    assert(!tb376fc_iris_vpu_420v_is_zerocopy_compatible(nullptr));

    /* 5. NativeSandboxGrantProcess allowlist parity (16-char proc_selfname matching) */
    assert(tb376fc_iris_vpu_sandbox_grant_allows_proc(TB376FC_VPU_SANDBOX_GRANT_PROCESSES, "videocodecd"));
    assert(tb376fc_iris_vpu_sandbox_grant_allows_proc(TB376FC_VPU_SANDBOX_GRANT_PROCESSES, "mediaserverd"));
    assert(tb376fc_iris_vpu_sandbox_grant_allows_proc(TB376FC_VPU_SANDBOX_GRANT_PROCESSES, "mediaplaybackd"));
    assert(tb376fc_iris_vpu_sandbox_grant_allows_proc(TB376FC_VPU_SANDBOX_GRANT_PROCESSES, "cameracaptured"));
    assert(tb376fc_iris_vpu_sandbox_grant_allows_proc(TB376FC_VPU_SANDBOX_GRANT_PROCESSES, "avconferenced"));
    assert(tb376fc_iris_vpu_sandbox_grant_allows_proc(TB376FC_VPU_SANDBOX_GRANT_PROCESSES, "VTDecoderXPCService"));
    assert(tb376fc_iris_vpu_sandbox_grant_allows_proc(TB376FC_VPU_SANDBOX_GRANT_PROCESSES, "VTEncoderXPCService"));
    assert(tb376fc_iris_vpu_sandbox_grant_allows_proc(TB376FC_VPU_SANDBOX_GRANT_PROCESSES, "MobileSafari"));
    assert(tb376fc_iris_vpu_sandbox_grant_allows_proc(TB376FC_VPU_SANDBOX_GRANT_PROCESSES, "com.apple.WebKit.GPU"));
    assert(tb376fc_iris_vpu_sandbox_grant_allows_proc(TB376FC_VPU_SANDBOX_GRANT_PROCESSES, "Photos"));
    assert(tb376fc_iris_vpu_sandbox_grant_allows_proc(TB376FC_VPU_SANDBOX_GRANT_PROCESSES, "Camera"));
    assert(tb376fc_iris_vpu_sandbox_grant_allows_proc(TB376FC_VPU_SANDBOX_GRANT_PROCESSES, "TV"));
    assert(tb376fc_iris_vpu_sandbox_grant_allows_proc(TB376FC_VPU_SANDBOX_GRANT_PROCESSES, "Photo Booth"));
    assert(tb376fc_iris_vpu_sandbox_grant_allows_proc(TB376FC_VPU_SANDBOX_GRANT_PROCESSES, "codecctl"));
    assert(!tb376fc_iris_vpu_sandbox_grant_allows_proc(TB376FC_VPU_SANDBOX_GRANT_PROCESSES, "videocodec"));
    assert(!tb376fc_iris_vpu_sandbox_grant_allows_proc(TB376FC_VPU_SANDBOX_GRANT_PROCESSES, "videocodecd2"));
    assert(!tb376fc_iris_vpu_sandbox_grant_allows_proc(TB376FC_VPU_SANDBOX_GRANT_PROCESSES, "Safari"));
    assert(!tb376fc_iris_vpu_sandbox_grant_allows_proc(TB376FC_VPU_SANDBOX_GRANT_PROCESSES, "UnknownProcess"));
    assert(!tb376fc_iris_vpu_sandbox_grant_allows_proc(TB376FC_VPU_SANDBOX_GRANT_PROCESSES, ""));
    assert(!tb376fc_iris_vpu_sandbox_grant_allows_proc(TB376FC_VPU_SANDBOX_GRANT_PROCESSES, nullptr));
    /* Prod allowlist (e2e_probe_mode=0) MUST NOT grant diagnostic probe binaries;
     * verify allowlist (e2e_probe_mode=1) grants vpu_vt_probe + e2e harness cleanly. */
    const char *prodGrant = tb376fc_iris_vpu_select_sandbox_grant_list(0u);
    const char *verifyGrant = tb376fc_iris_vpu_select_sandbox_grant_list(1u);
    assert(tb376fc_iris_vpu_sandbox_grant_allows_proc(prodGrant, "videocodecd"));
    assert(!tb376fc_iris_vpu_sandbox_grant_allows_proc(prodGrant, "vpu_vt_probe"));
    assert(!tb376fc_iris_vpu_sandbox_grant_allows_proc(prodGrant, "tb376fc-e2e-probe"));
    assert(!tb376fc_iris_vpu_sandbox_grant_allows_proc(prodGrant, "mtmergeprops"));
    assert(tb376fc_iris_vpu_sandbox_grant_allows_proc(verifyGrant, "videocodecd"));
    assert(tb376fc_iris_vpu_sandbox_grant_allows_proc(verifyGrant, "vpu_vt_probe"));
    assert(tb376fc_iris_vpu_sandbox_grant_allows_proc(verifyGrant, "tb376fc-e2e-probe"));
    assert(tb376fc_iris_vpu_sandbox_grant_allows_proc(verifyGrant, "mtmergeprops"));

    /* 6. UserClient selector & capability mask checks */
    assert(TB376FC_VPU_UC_GET_OUTPUT_INFO == 7);
    assert(TB376FC_VPU_UC_SELECTOR_COUNT == 8);
    assert(TB376FC_VPU_UC_MEM_TYPE_OUTPUT == 1u);
    Tb376fcVpuController dummyCtrl{};
    Tb376fcVpuCapsStatus caps{};
    assert(tb376fc_iris_vpu_ctrl_get_caps(&dummyCtrl, 0u, false, &caps) == TB376FC_VPU_OK);
    assert((caps.caps_mask & TB376FC_VPU_CAPS_MAPPED_OUTPUT) != 0u);
    assert((caps.caps_mask & TB376FC_VPU_CAPS_OOB_INPUT) != 0u);
    assert((caps.caps_mask & TB376FC_VPU_CAPS_CODEC_H264) != 0u);
    assert((caps.caps_mask & TB376FC_VPU_CAPS_CODEC_HEVC) != 0u);
    assert((caps.caps_mask & TB376FC_VPU_CAPS_FMT_NV12_LINEAR) != 0u);
}

static void testSuite10MultiSessionScratchAndHevcProfile() {
    /* 1. Codec profile / level / tier HFI v4 resolver */
    uint32_t prof = 0u, lvl = 0u, tier = 0u;
    bool sendTier = false;
    assert(tb376fc_iris_vpu_resolve_hfi_profile_level(
               TB376FC_VPU_CODEC_H264, 0u, &prof, &lvl, &tier, &sendTier) == TB376FC_VPU_OK);
    assert(prof == TB376FC_VPU_HFI_H264_PROFILE_HIGH && lvl == TB376FC_VPU_HFI_H264_LEVEL_6 && !sendTier);

    assert(tb376fc_iris_vpu_resolve_hfi_profile_level(
               TB376FC_VPU_CODEC_HEVC, 0u, &prof, &lvl, &tier, &sendTier) == TB376FC_VPU_OK);
    assert(prof == TB376FC_VPU_HFI_HEVC_PROFILE_MAIN && lvl == TB376FC_VPU_HFI_HEVC_LEVEL_6 &&
           tier == TB376FC_VPU_HFI_HEVC_TIER_HIGH && sendTier);

    assert(tb376fc_iris_vpu_resolve_hfi_profile_level(
               TB376FC_VPU_CODEC_HEVC, TB376FC_VPU_SESS_FLAG_HEVC_MAIN10, &prof, &lvl, &tier, &sendTier) == TB376FC_VPU_OK);
    assert(prof == TB376FC_VPU_HFI_HEVC_PROFILE_MAIN10 && lvl == TB376FC_VPU_HFI_HEVC_LEVEL_6 &&
           tier == TB376FC_VPU_HFI_HEVC_TIER_HIGH && sendTier);

    assert(tb376fc_iris_vpu_resolve_hfi_profile_level(
               TB376FC_VPU_CODEC_VP9, 0u, &prof, &lvl, &tier, &sendTier) == TB376FC_VPU_OK);
    assert(prof == TB376FC_VPU_HFI_VP9_PROFILE_P0 && lvl == TB376FC_VPU_HFI_VP9_LEVEL_6 && !sendTier);

    assert(tb376fc_iris_vpu_resolve_hfi_profile_level(
               TB376FC_VPU_CODEC_AV1, 0u, &prof, &lvl, &tier, &sendTier) == TB376FC_VPU_OK);
    assert(prof == TB376FC_VPU_HFI_AV1_PROFILE_MAIN && lvl == TB376FC_VPU_HFI_AV1_LEVEL_6_0 &&
           tier == TB376FC_VPU_HFI_AV1_TIER_HIGH && sendTier);

    assert(tb376fc_iris_vpu_resolve_hfi_profile_level(
               TB376FC_VPU_CODEC_NONE, 0u, &prof, &lvl, &tier, &sendTier) == TB376FC_VPU_ERR_FORMAT);
    assert(tb376fc_iris_vpu_resolve_hfi_profile_level(
               TB376FC_VPU_CODEC_H264, 0u, nullptr, &lvl, &tier, &sendTier) == TB376FC_VPU_ERR_ARG);

    /* 2. Per-session scratch ops -> up to TB376FC_VPU_MAX_SESSIONS (4) concurrent sessions */
    std::vector<uint8_t> fw(8192u, 0u);
    auto wr16 = [&](size_t off, uint16_t v) {
        fw[off] = static_cast<uint8_t>(v & 0xffu);
        fw[off + 1u] = static_cast<uint8_t>((v >> 8u) & 0xffu);
    };
    auto wr32 = [&](size_t off, uint32_t v) {
        for (size_t i = 0u; i < 4u; ++i) fw[off + i] = static_cast<uint8_t>((v >> (i * 8u)) & 0xffu);
    };
    fw[0] = 0x7fu; fw[1] = 'E'; fw[2] = 'L'; fw[3] = 'F';
    fw[4] = 1u; fw[5] = 1u; fw[6] = 1u;
    wr16(16u, 2u); wr16(18u, 40u); wr32(20u, 1u); wr32(24u, 0x00100000u);
    wr32(28u, 52u); wr16(40u, 52u); wr16(42u, 32u); wr16(44u, 2u);
    wr32(52u + 4u, 0x1000u); wr32(52u + 8u, 0x000ff000u); wr32(52u + 12u, 0x000ff000u);
    wr32(52u + 16u, 0x100u); wr32(52u + 20u, 0x100u); wr32(52u + 24u, 0x02000000u); wr32(52u + 28u, 0x1000u);
    const size_t ph1 = 84u;
    wr32(ph1 + 0u, 1u); wr32(ph1 + 4u, 0x1100u); wr32(ph1 + 8u, 0x00100000u); wr32(ph1 + 12u, 0x00100000u);
    wr32(ph1 + 16u, 0x0800u); wr32(ph1 + 20u, 0x1000u); wr32(ph1 + 24u, 0x08000005u); wr32(ph1 + 28u, 0x1000u);
    fw[0x1000u] = 0xa5u; fw[0x1100u] = 0x5au;

    struct SimScratchMgr {
        struct Entry { bool inUse = false; uint32_t sid = 0u; uint32_t bytes = 0u; uint64_t iova = 0ull; };
        Entry entries[TB376FC_VPU_MAX_SESSIONS]{};
        uint32_t live = 0u;
        uint32_t totalAcquired = 0u;
        uint64_t nextIova = UINT64_C(0x38000000);

        static int acquireFn(void *raw, uint32_t sid, uint32_t bytes, uint64_t *outIova) {
            auto *m = static_cast<SimScratchMgr *>(raw);
            if (!m || !outIova ||
                bytes < TB376FC_VPU_SCRATCH_MIN_BYTES ||
                bytes > TB376FC_VPU_SCRATCH_MAX_BYTES ||
                (bytes & 0xfffu) != 0u) {
                return TB376FC_VPU_ERR_ARG;
            }
            for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
                if (!m->entries[i].inUse) {
                    m->entries[i].inUse = true;
                    m->entries[i].sid = sid;
                    m->entries[i].bytes = bytes;
                    m->entries[i].iova = m->nextIova;
                    m->nextIova += (static_cast<uint64_t>(bytes) + UINT64_C(0xfffff)) & ~UINT64_C(0xfffff);
                    m->live += 1u;
                    m->totalAcquired += 1u;
                    *outIova = m->entries[i].iova;
                    return TB376FC_VPU_OK;
                }
            }
            return TB376FC_VPU_ERR_NOMEM;
        }
        static void releaseFn(void *raw, uint32_t sid) {
            auto *m = static_cast<SimScratchMgr *>(raw);
            if (!m) return;
            for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
                if (m->entries[i].inUse && m->entries[i].sid == sid) {
                    m->entries[i] = Entry{};
                    m->live -= 1u;
                }
            }
        }
    };

    struct SimDpbMgr {
        struct Pool { bool inUse = false; uint32_t sid = 0u; };
        Pool pools[TB376FC_VPU_MAX_SESSIONS * 2u]{};
        uint32_t live = 0u;
        uint64_t nextIova = UINT64_C(0x50000000);

        static int acquireFn(void *raw, uint32_t sid, uint32_t cnt, uint32_t bytes, Tb376fcVpuDpbSlot *out) {
            auto *m = static_cast<SimDpbMgr *>(raw);
            for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS * 2u; ++i) {
                if (!m->pools[i].inUse) {
                    m->pools[i].inUse = true;
                    m->pools[i].sid = sid;
                    m->live += 1u;
                    for (uint32_t d = 0u; d < cnt; ++d) {
                        out[d].iova = m->nextIova;
                        out[d].bytes = bytes;
                        out[d].reserved = 0u;
                        m->nextIova += (static_cast<uint64_t>(bytes) + 0xffffull) & ~0xffffull;
                    }
                    return TB376FC_VPU_OK;
                }
            }
            return TB376FC_VPU_ERR_NOMEM;
        }
        static void releaseFn(void *raw, uint32_t sid) {
            auto *m = static_cast<SimDpbMgr *>(raw);
            for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS * 2u; ++i) {
                if (m->pools[i].inUse && m->pools[i].sid == sid) {
                    m->pools[i] = Pool{};
                    m->live -= 1u;
                }
            }
        }
    };

    FakeVpuHw hw;
    hw.injectPscOnDecode = false;
    Tb376fcVpuMmioOps mmio{};
    mmio.ctx = &hw; mmio.read32 = simRead32; mmio.write32 = simWrite32; mmio.allow_writes = true;
    mmio.smmu_hw_map = simSmmuHwMap; mmio.smmu_hw_unmap = simSmmuHwUnmap;
    Tb376fcVpuSmcOps smc{};
    smc.ctx = &hw; smc.pas_is_supported = simPasSup; smc.pas_init_image = simPasInit;
    smc.pas_mem_setup = simPasMem; smc.pas_auth_and_reset = simPasAuth; smc.pas_shutdown = simPasShut;
    smc.mem_protect_video_var = simMemProtectVideoVar; smc.allow_mutating = true;

    SimScratchMgr scratchMgr;
    SimDpbMgr dpbMgr;
    Tb376fcVpuScratchOps scratchOps = {&scratchMgr, &SimScratchMgr::acquireFn, &SimScratchMgr::releaseFn};
    Tb376fcVpuDpbOps dpbOps = {&dpbMgr, &SimDpbMgr::acquireFn, &SimDpbMgr::releaseFn, nullptr};
    tb376fc_iris_vpu_ctrl_set_scratch_ops(&scratchOps);
    tb376fc_iris_vpu_ctrl_set_dpb_ops(&dpbOps);

    Tb376fcVpuController ctrl{};
    assert(tb376fc_iris_vpu_ctrl_init(&ctrl, TB376FC_VPU_BOOT_ACTIVE, &mmio, &smc) == TB376FC_VPU_OK);
    hw.simRings = &ctrl.rings;
    hw.simMmio = &ctrl.mmio;

    std::vector<uint8_t> meta(65536u, 0u);
    std::vector<uint8_t> carveout(TB376FC_VPU_CARVEOUT_SIZE, 0u);
    std::vector<uint8_t> uc(TB376FC_VPU_HFI_UC_REGION_BYTES, 0u);
    assert(tb376fc_iris_vpu_ctrl_boot_fw(
               &ctrl, fw.data(), fw.size(),
               meta.data(), 0xa1000000ull, meta.size(),
               carveout.data(), TB376FC_VPU_CARVEOUT_BASE, carveout.size(),
               uc.data(), 0xa2000000ull, uc.size()) == TB376FC_VPU_OK);

    Tb376fcVpuCapsStatus caps{};
    assert(tb376fc_iris_vpu_ctrl_get_caps(&ctrl, 0u, false, &caps) == TB376FC_VPU_OK);
    assert((caps.caps_mask & TB376FC_VPU_CAPS_MULTI_SESSION) != 0u);

    const Tb376fcVpuSessionConfig cfgs[TB376FC_VPU_MAX_SESSIONS] = {
        {TB376FC_VPU_CODEC_H264, 1920u, 1080u, TB376FC_VPU_COLOR_NV12_LINEAR, TB376FC_VPU_WORK_MODE_2STAGE, 0u},
        {TB376FC_VPU_CODEC_HEVC, 1280u, 720u,  TB376FC_VPU_COLOR_NV12_LINEAR, TB376FC_VPU_WORK_MODE_2STAGE, 0u},
        {TB376FC_VPU_CODEC_HEVC, 3840u, 2160u, TB376FC_VPU_COLOR_NV12_LINEAR, TB376FC_VPU_WORK_MODE_2STAGE, TB376FC_VPU_SESS_FLAG_HEVC_MAIN10},
        {TB376FC_VPU_CODEC_H264, 640u,  480u,  TB376FC_VPU_COLOR_NV12_LINEAR, TB376FC_VPU_WORK_MODE_2STAGE, 0u},
    };
    Tb376fcVpuSessionInfo infos[TB376FC_VPU_MAX_SESSIONS]{};
    for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
        assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 100u + i, &cfgs[i], &infos[i]) == TB376FC_VPU_OK);
        assert(ctrl.sessions[i].scratch_iova != 0ull);
        for (uint32_t j = 0u; j < i; ++j) {
            assert(ctrl.sessions[i].scratch_iova != ctrl.sessions[j].scratch_iova);
        }
    }
    assert(scratchMgr.live == TB376FC_VPU_MAX_SESSIONS && dpbMgr.live == TB376FC_VPU_MAX_SESSIONS);
    assert(ctrl.sessions[0].scratch_bytes > TB376FC_VPU_SCRATCH_MIN_BYTES); /* 1080p H.264 dynamic scratch */
    assert(ctrl.sessions[2].scratch_bytes > (80u * 1024u * 1024u));         /* 4K HEVC dynamic scratch */
    assert(ctrl.sessions[3].scratch_bytes >= TB376FC_VPU_SCRATCH_MIN_BYTES &&
           ctrl.sessions[3].scratch_bytes <= (12u * 1024u * 1024u));        /* 480p with 18 COMV slots */
    assert(ctrl.sessions[2].profile_flags == TB376FC_VPU_SESS_FLAG_HEVC_MAIN10);

    /* 5th concurrent session rejected cleanly with BUSY without sending HFI_CMD_OPEN */
    const uint32_t opensBefore = hw.openCmds;
    Tb376fcVpuSessionInfo extra{};
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 200u, &cfgs[0], &extra) == TB376FC_VPU_ERR_BUSY);
    assert(hw.openCmds == opensBefore);

    /* Independent decode on H.264 session 0 and HEVC session 1 */
    const uint8_t h264Idr[] = {0, 0, 0, 1, 0x67, 0x42, 0xc0, 0x1f, 0, 0, 0, 1, 0x65, 0x88, 0x84, 0x00};
    const uint8_t hevcIdr[] = {0, 0, 0, 1, 0x40, 0x01, 0x0c, 0x01, 0, 0, 0, 1, 0x26, 0x01, 0xaf, 0x08};
    std::vector<uint8_t> outBuf(4u * 1024u * 1024u, 0u);
    Tb376fcVpuDecodeResult res0{}, res1{};
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, infos[0].session_id, h264Idr, 0xa3000000ull, sizeof(h264Idr),
               outBuf.data(), 0xa4000000ull, static_cast<uint32_t>(outBuf.size()),
               1000ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME, &res0) == TB376FC_VPU_OK);
    assert(res0.width == 1920u && res0.height == 1080u);
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, infos[1].session_id, hevcIdr, 0xa3000000ull, sizeof(hevcIdr),
               outBuf.data(), 0xa4000000ull, static_cast<uint32_t>(outBuf.size()),
               2000ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME, &res1) == TB376FC_VPU_OK);
    assert(res1.width == 1280u && res1.height == 720u);

    /* Destroy session 1 -> frees ONLY session 1's scratch & DPB; sessions 0/2/3 remain live */
    assert(tb376fc_iris_vpu_ctrl_drain_destroy_session(&ctrl, infos[1].session_id) == TB376FC_VPU_OK);
    assert(scratchMgr.live == 3u && dpbMgr.live == 3u);

    /* Failed clientClose on client 100 while clients 102/103 are live MUST NOT force-reset VPU;
     * it detaches client 100 ownership and marks the slot orphaned with dma_quiesce_required! */
    hw.failCloseAck = true;
    uint32_t closedCnt = 0u;
    bool didForceReset = false;
    assert(tb376fc_iris_vpu_ctrl_close_client_sessions(&ctrl, 100u, &closedCnt, &didForceReset) == TB376FC_VPU_ERR_TIMEOUT);
    assert(!didForceReset && ctrl.powered_on && ctrl.sys_inited && scratchMgr.live == 3u);
    assert(ctrl.sessions[0].active && ctrl.sessions[0].orphaned &&
           ctrl.sessions[0].owner_client_id == 0u && ctrl.dma_quiesce_required);

    /* Recover orphaned slot directly & close remaining healthy sessions cleanly */
    hw.failCloseAck = false;
    assert(tb376fc_iris_vpu_ctrl_drain_destroy_session(&ctrl, infos[0].session_id) == TB376FC_VPU_OK);
    assert(!ctrl.dma_quiesce_required && scratchMgr.live == 2u && dpbMgr.live == 2u);
    assert(tb376fc_iris_vpu_ctrl_close_client_sessions(&ctrl, 102u, &closedCnt, &didForceReset) == TB376FC_VPU_OK);
    assert(closedCnt == 1u && !didForceReset);
    assert(tb376fc_iris_vpu_ctrl_close_client_sessions(&ctrl, 103u, &closedCnt, &didForceReset) == TB376FC_VPU_OK);
    assert(closedCnt == 1u && !didForceReset);
    assert(scratchMgr.live == 0u && dpbMgr.live == 0u);

    assert(tb376fc_iris_vpu_ctrl_shutdown(&ctrl) == TB376FC_VPU_OK);
    tb376fc_iris_vpu_ctrl_set_scratch_ops(nullptr);
    tb376fc_iris_vpu_ctrl_set_dpb_ops(nullptr);
}

static void testSuite11IdleCollapseRewakeAndAonLpi() {
    /* Regression test for live-silicon idle_collapse -> re-wake decode_abort rc=-6:
     * AON_WRAPPER_MVP_NOC_LPI_CONTROL (0x0e0000) lives in the Always-On domain and persists
     * across MVS0/MVS0C GDSC collapse + PAS_SHUTDOWN(9). If left latched at 1 after
     * power_down_videocc(), re-wake boots Xtensa (MVS0C) and completes HFI session setup
     * cleanly, then times out on the very first MVS0 VCODEC decode + HFI_CMD_STOP (rc=-6,
     * dma_quiesce_required=true). */
    std::vector<uint8_t> fw(8192u, 0u);
    auto wr16 = [&](size_t off, uint16_t v) {
        fw[off] = static_cast<uint8_t>(v & 0xffu);
        fw[off + 1u] = static_cast<uint8_t>((v >> 8u) & 0xffu);
    };
    auto wr32 = [&](size_t off, uint32_t v) {
        for (size_t i = 0u; i < 4u; ++i) fw[off + i] = static_cast<uint8_t>((v >> (i * 8u)) & 0xffu);
    };
    fw[0] = 0x7fu; fw[1] = 'E'; fw[2] = 'L'; fw[3] = 'F';
    fw[4] = 1u; fw[5] = 1u; fw[6] = 1u;
    wr16(16u, 2u); wr16(18u, 40u); wr32(20u, 1u); wr32(24u, 0x00100000u);
    wr32(28u, 52u); wr16(40u, 52u); wr16(42u, 32u); wr16(44u, 2u);
    wr32(52u + 4u, 0x1000u); wr32(52u + 8u, 0x000ff000u); wr32(52u + 12u, 0x000ff000u);
    wr32(52u + 16u, 0x100u); wr32(52u + 20u, 0x100u); wr32(52u + 24u, 0x02000000u); wr32(52u + 28u, 0x1000u);
    const size_t ph1 = 84u;
    wr32(ph1 + 0u, 1u); wr32(ph1 + 4u, 0x1100u); wr32(ph1 + 8u, 0x00100000u); wr32(ph1 + 12u, 0x00100000u);
    wr32(ph1 + 16u, 0x0800u); wr32(ph1 + 20u, 0x1000u); wr32(ph1 + 24u, 0x08000005u); wr32(ph1 + 28u, 0x1000u);
    fw[0x1000u] = 0xa5u; fw[0x1100u] = 0x5au;

    FakeVpuHw hw;
    hw.injectPscOnDecode = false;
    Tb376fcVpuMmioOps mmio{};
    mmio.ctx = &hw; mmio.read32 = simRead32; mmio.write32 = simWrite32; mmio.allow_writes = true;
    mmio.cache_clean = [](void *ctx, void *, uint64_t, size_t bytes) {
        auto *h = static_cast<FakeVpuHw *>(ctx);
        if (bytes > h->maxUcCacheCleanBytes) h->maxUcCacheCleanBytes = bytes;
    };
    mmio.smmu_hw_map = simSmmuHwMap; mmio.smmu_hw_unmap = simSmmuHwUnmap;
    Tb376fcVpuSmcOps smc{};
    smc.ctx = &hw; smc.pas_is_supported = simPasSup; smc.pas_init_image = simPasInit;
    smc.pas_mem_setup = simPasMem; smc.pas_auth_and_reset = simPasAuth; smc.pas_shutdown = simPasShut;
    smc.mem_protect_video_var = simMemProtectVideoVar; smc.allow_mutating = true;

    Tb376fcVpuController ctrl{};
    assert(tb376fc_iris_vpu_ctrl_init(&ctrl, TB376FC_VPU_BOOT_ACTIVE, &mmio, &smc) == TB376FC_VPU_OK);
    hw.simRings = &ctrl.rings;
    hw.simMmio = &ctrl.mmio;

    std::vector<uint8_t> meta(65536u, 0u);
    std::vector<uint8_t> carveout(TB376FC_VPU_CARVEOUT_SIZE, 0u);
    std::vector<uint8_t> uc(TB376FC_VPU_HFI_UC_REGION_BYTES, 0u);
    const uint8_t h264Idr[] = {0, 0, 0, 1, 0x67, 0x42, 0xc0, 0x1e, 0, 0, 0, 1, 0x65, 0x88, 0x84, 0x00};
    std::vector<uint8_t> outBuf(2u * 1024u * 1024u, 0u);
    Tb376fcVpuSessionConfig cfg{
        TB376FC_VPU_CODEC_H264, 128u, 128u, TB376FC_VPU_COLOR_NV12_LINEAR, TB376FC_VPU_WORK_MODE_2STAGE, 0u
    };

    auto bootAndDecode = [&](uint32_t clientId, uint64_t pts) {
        assert(tb376fc_iris_vpu_ctrl_boot_fw(
                   &ctrl, fw.data(), fw.size(),
                   meta.data(), 0xa1000000ull, meta.size(),
                   carveout.data(), TB376FC_VPU_CARVEOUT_BASE, carveout.size(),
                   uc.data(), 0xa2000000ull, uc.size()) == TB376FC_VPU_OK);
        assert(hw.aonMvpLpiCtrl == 0u);
        ctrl.scratch_pa = 0xa5000000ull;
        ctrl.scratch_bytes = TB376FC_VPU_SCRATCH_MIN_BYTES;
        Tb376fcVpuSessionInfo sinfo{};
        assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, clientId, &cfg, &sinfo) == TB376FC_VPU_OK);
        Tb376fcVpuDecodeResult res{};
        assert(tb376fc_iris_vpu_ctrl_decode_frame(
                   &ctrl, sinfo.session_id, h264Idr, 0xa3000000ull, sizeof(h264Idr),
                   outBuf.data(), 0xa4000000ull, static_cast<uint32_t>(outBuf.size()),
                   pts, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME, &res) == TB376FC_VPU_OK);
        assert(!ctrl.dma_quiesce_required);
        assert(tb376fc_iris_vpu_ctrl_drain_destroy_session(&ctrl, sinfo.session_id) == TB376FC_VPU_OK);
    };

    /* 1. Boot #1 (selftest) -> decode -> clean idle_collapse: verifies full UC cache clean,
     *    power-on AXI/MVS0C reset pulse, pre-MVS0 CORE_PWR_CTRL=0, CORE_PWR_STAT poll,
     *    diagnostic IOVA recording, AON LPI deassert, and AHB bridge reset. */
    bootAndDecode(0u, 1000ull);
    assert(hw.maxUcCacheCleanBytes >= TB376FC_VPU_HFI_UC_REGION_BYTES);
    assert(hw.axiResetPulses >= 1u && hw.mvs0cResetPulses >= 1u);
    assert(hw.corePwrCtrlPreMvs0Writes == 1u);
    assert(hw.corePwrStatReads >= 1u);
    assert(ctrl.last_nal_iova != 0ull && ctrl.last_out_iova != 0ull && ctrl.last_scr_iova != 0ull);
    assert(ctrl.last_decode_saw_eos == 0u);
    assert(tb376fc_iris_vpu_ctrl_shutdown(&ctrl) == TB376FC_VPU_OK);
    assert(hw.aonMvpLpiSetCount >= 1u);
    assert(hw.aonMvpLpiClearCount >= 1u);
    assert(hw.aonMvpLpiCtrl == 0u);
    assert(hw.ahbBridgeRstCount == 1u);
    assert(!hw.clocked() && !ctrl.powered_on && !ctrl.fw_booted);

    /* 2. Boot #2 (client re-wake after idle_collapse) -> decode succeeds cleanly with zero timeout! */
    hw.maxUcCacheCleanBytes = 0u;
    bootAndDecode(1u, 2000ull);
    assert(hw.maxUcCacheCleanBytes >= TB376FC_VPU_HFI_UC_REGION_BYTES);
    assert(hw.corePwrCtrlPreMvs0Writes == 2u);
    assert(tb376fc_iris_vpu_ctrl_shutdown(&ctrl) == TB376FC_VPU_OK);
    assert(hw.aonMvpLpiCtrl == 0u && hw.ahbBridgeRstCount == 2u);

    /* 3. Empty WIRE_EOS RAW response surfaces last_decode_saw_eos=1 + IOVA diagnostics without force_reset. */
    assert(tb376fc_iris_vpu_ctrl_boot_fw(
               &ctrl, fw.data(), fw.size(),
               meta.data(), 0xa1000000ull, meta.size(),
               carveout.data(), TB376FC_VPU_CARVEOUT_BASE, carveout.size(),
               uc.data(), 0xa2000000ull, uc.size()) == TB376FC_VPU_OK);
    ctrl.scratch_pa = 0xa5000000ull;
    ctrl.scratch_bytes = TB376FC_VPU_SCRATCH_MIN_BYTES;
    {
        Tb376fcVpuSessionInfo eosInfo{};
        assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 2u, &cfg, &eosInfo) == TB376FC_VPU_OK);
        hw.injectEmptyEosRaw = true;
        Tb376fcVpuDecodeResult eosRes{};
        assert(tb376fc_iris_vpu_ctrl_decode_frame(
                   &ctrl, eosInfo.session_id, h264Idr, 0xa3000000ull, sizeof(h264Idr),
                   outBuf.data(), 0xa4000000ull, static_cast<uint32_t>(outBuf.size()),
                   2500ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME | TB376FC_VPU_HFI_BUF_FLAG_EOS, &eosRes) == TB376FC_VPU_ERR_TIMEOUT);
        assert(!ctrl.dma_quiesce_required);
        assert(ctrl.last_decode_saw_eos == 1u);
        assert(ctrl.last_nal_iova != 0ull && ctrl.last_out_iova != 0ull && ctrl.last_scr_iova != 0ull);
        assert(tb376fc_iris_vpu_ctrl_drain_destroy_session(&ctrl, eosInfo.session_id) == TB376FC_VPU_OK);
        assert(tb376fc_iris_vpu_ctrl_shutdown(&ctrl) == TB376FC_VPU_OK);
    }

    /* 4. Pre-latched AON MVP LPI=1 across collapse (e.g. bootloader/prior reset) is cleared by boot_fw(). */
    hw.aonMvpLpiCtrl = 1u;
    bootAndDecode(2u, 3000ull);
    assert(tb376fc_iris_vpu_ctrl_shutdown(&ctrl) == TB376FC_VPU_OK);
    assert(hw.aonMvpLpiCtrl == 0u && hw.ahbBridgeRstCount == 4u);

    /* 5. Negative injection: latching AON MVP LPI=1 AFTER boot_fw() reproduces exact rc=-6 + dma_quiesce,
     *    and force_reset() + re-wake clears AON MVP LPI and recovers full decode cleanly! */
    assert(tb376fc_iris_vpu_ctrl_boot_fw(
               &ctrl, fw.data(), fw.size(),
               meta.data(), 0xa1000000ull, meta.size(),
               carveout.data(), TB376FC_VPU_CARVEOUT_BASE, carveout.size(),
               uc.data(), 0xa2000000ull, uc.size()) == TB376FC_VPU_OK);
    ctrl.scratch_pa = 0xa5000000ull;
    ctrl.scratch_bytes = TB376FC_VPU_SCRATCH_MIN_BYTES;
    Tb376fcVpuSessionInfo stuckInfo{};
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 3u, &cfg, &stuckInfo) == TB376FC_VPU_OK);
    hw.aonMvpLpiCtrl = 1u;
    Tb376fcVpuDecodeResult failRes{};
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, stuckInfo.session_id, h264Idr, 0xa3000000ull, sizeof(h264Idr),
               outBuf.data(), 0xa4000000ull, static_cast<uint32_t>(outBuf.size()),
               4000ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME, &failRes) == TB376FC_VPU_ERR_TIMEOUT);
    assert(ctrl.dma_quiesce_required);
    assert(tb376fc_iris_vpu_ctrl_force_reset(&ctrl) == TB376FC_VPU_OK);
    assert(!ctrl.dma_quiesce_required && hw.aonMvpLpiCtrl == 0u && hw.ahbBridgeRstCount == 5u);

    /* Boot #6 after force_reset recovers cleanly! */
    bootAndDecode(4u, 5000ull);
    assert(tb376fc_iris_vpu_ctrl_shutdown(&ctrl) == TB376FC_VPU_OK);
    assert(hw.aonMvpLpiCtrl == 0u && hw.ahbBridgeRstCount == 6u);
}

static void testSuite12RewakeResetOrderingAndMemoryScrub() {
    /* Verify all Iris 3.3 re-wake invariants:
     *   1. MVS0 BCR + clocked MVS0 ARES reset runs while MVS0 GDSC & clock are ON, clearing VCODEC_SS_IDLE_REQ + CPU_NOC_LPI.
     *   2. RMW on MVS0_CBCR / MVS0C_CBCR preserves upper hardware bits across power cycles, and clears RETAIN_MEM/PERIPH
     *      and GDSC RETAIN_FF_ENABLE before BCR/CBCR ARES & collapse on power-down.
     *   3. power_down_videocc polls Tuna NoC sideband idle (0x13300..10) and delays 450 us
     *      between reset deassert and AON XO reset.
     *   4. tuna_reg_preset_table (0x0a013c=0x99), Tuna NoC error logger (0x13518/13508/13240),
     *      WRAPPER_INTR_MASK unmask run BEFORE PAS_AUTH_AND_RESET(9), and HFI_SFR_ADDR (0x0a005c)
     *      gets sfrIova while HFI_MMAP_BUF_ADDR (0x0a0060) is zeroed.
     *   5. Full 3 MiB UC_REGION (including [0x2581c8..0x2ff000)) and full carveout inter-segment
     *      gaps are scrubbed to zero on every re-wake.
     *   6. HFI_BUF_FW_FLAG_PSC_LAST (0x10000000) on pre-PSC empty RAW re-queues RAW and decodes cleanly,
     *      while HFI_BUF_FW_FLAG_LAST (0x20000000) exits immediately without re-queue. */
    std::vector<uint8_t> fw(16384u, 0u);
    auto wr16 = [&](size_t off, uint16_t v) {
        fw[off] = static_cast<uint8_t>(v & 0xffu);
        fw[off + 1u] = static_cast<uint8_t>((v >> 8u) & 0xffu);
    };
    auto wr32 = [&](size_t off, uint32_t v) {
        for (size_t i = 0u; i < 4u; ++i) fw[off + i] = static_cast<uint8_t>((v >> (i * 8u)) & 0xffu);
    };
    /* 3 phdrs: hash + load seg 0 [0x00100000..0x00100800) + load seg 1 [0x00103000..0x00103800)
     * leaving an intentional inter-segment gap [0x0800..0x3000) in the carveout. */
    fw[0] = 0x7fu; fw[1] = 'E'; fw[2] = 'L'; fw[3] = 'F';
    fw[4] = 1u; fw[5] = 1u; fw[6] = 1u;
    wr16(16u, 2u); wr16(18u, 94u); wr32(20u, 1u); wr32(24u, 0x00100000u);
    wr32(28u, 52u); wr16(40u, 52u); wr16(42u, 32u); wr16(44u, 3u);
    /* Phdr 0: hash */
    wr32(52u + 4u, 0x1000u); wr32(52u + 8u, 0x000ff000u); wr32(52u + 12u, 0x000ff000u);
    wr32(52u + 16u, 0x100u); wr32(52u + 20u, 0x100u); wr32(52u + 24u, 0x02000000u); wr32(52u + 28u, 0x1000u);
    /* Phdr 1: seg 0 */
    const size_t ph1 = 52u + 32u;
    wr32(ph1 + 0u, 1u); wr32(ph1 + 4u, 0x1100u); wr32(ph1 + 8u, 0x00100000u); wr32(ph1 + 12u, 0x00100000u);
    wr32(ph1 + 16u, 0x0800u); wr32(ph1 + 20u, 0x0800u); wr32(ph1 + 24u, 0x08000005u); wr32(ph1 + 28u, 0x1000u);
    /* Phdr 2: seg 1 after gap [0x0800..0x3000) */
    const size_t ph2 = 52u + 64u;
    wr32(ph2 + 0u, 1u); wr32(ph2 + 4u, 0x2000u); wr32(ph2 + 8u, 0x00103000u); wr32(ph2 + 12u, 0x00103000u);
    wr32(ph2 + 16u, 0x0800u); wr32(ph2 + 20u, 0x0800u); wr32(ph2 + 24u, 0x08000006u); wr32(ph2 + 28u, 0x1000u);
    fw[0x1000u] = 0xa5u; fw[0x1100u] = 0x5au; fw[0x2000u] = 0x3cu;

    FakeVpuHw hw;
    hw.injectPscOnDecode = false;
    hw.mvs0cCbcr |= UINT32_C(0x00200000);
    hw.mvs0Cbcr |= UINT32_C(0x00200000);
    hw.nocSbBusyRemaining = 2u;

    Tb376fcVpuMmioOps mmio{};
    mmio.ctx = &hw; mmio.read32 = simRead32; mmio.write32 = simWrite32; mmio.allow_writes = true;
    mmio.udelay = [](void *ctx, uint32_t us) {
        auto *h = static_cast<FakeVpuHw *>(ctx);
        if (h->awaitingPostResetDeassertDelay) h->lastResetDeassertUdelay += us;
    };
    mmio.smmu_hw_map = simSmmuHwMap; mmio.smmu_hw_unmap = simSmmuHwUnmap;
    Tb376fcVpuSmcOps smc{};
    smc.ctx = &hw; smc.pas_is_supported = simPasSup; smc.pas_init_image = simPasInit;
    smc.pas_mem_setup = simPasMem; smc.pas_auth_and_reset = simPasAuth; smc.pas_shutdown = simPasShut;
    smc.mem_protect_video_var = simMemProtectVideoVar; smc.allow_mutating = true;

    Tb376fcVpuController ctrl{};
    assert(tb376fc_iris_vpu_ctrl_init(&ctrl, TB376FC_VPU_BOOT_ACTIVE, &mmio, &smc) == TB376FC_VPU_OK);
    hw.simRings = &ctrl.rings;
    hw.simMmio = &ctrl.mmio;

    std::vector<uint8_t> meta(65536u, 0u);
    std::vector<uint8_t> carveout(TB376FC_VPU_CARVEOUT_SIZE, 0xadu);
    std::vector<uint8_t> uc(TB376FC_VPU_HFI_UC_REGION_BYTES, 0xdeu);
    const uint8_t h264Idr[] = {0, 0, 0, 1, 0x67, 0x42, 0xc0, 0x1e, 0, 0, 0, 1, 0x65, 0x88, 0x84, 0x00};
    std::vector<uint8_t> outBuf(2u * 1024u * 1024u, 0u);
    Tb376fcVpuSessionConfig cfg{
        TB376FC_VPU_CODEC_H264, 128u, 128u, TB376FC_VPU_COLOR_NV12_LINEAR, TB376FC_VPU_WORK_MODE_2STAGE, 0u
    };

    for (uint32_t cycle = 0u; cycle < 3u; ++cycle) {
        /* Poison UC heap region [0x2581c8..0x2ff000) and carveout gap [0x0800..0x3000) before each boot! */
        std::memset(uc.data() + 0x2581c8u, 0xde, 0x2ff000u - 0x2581c8u);
        std::memset(carveout.data() + 0x0800u, 0xad, 0x3000u - 0x0800u);

        assert(tb376fc_iris_vpu_ctrl_boot_fw(
                   &ctrl, fw.data(), fw.size(),
                   meta.data(), 0xa1000000ull, meta.size(),
                   carveout.data(), TB376FC_VPU_CARVEOUT_BASE, carveout.size(),
                   uc.data(), 0xa2000000ull, uc.size()) == TB376FC_VPU_OK);

        /* Verify clocked MVS0 reset + BCR ran while powered, VCODEC_SS_IDLE_REQ + CPU_NOC_LPI cleared, RMW preserved CBCR upper bits */
        assert(hw.mvs0ResetPulsesWhileOn == cycle + 1u);
        assert(hw.mvs0ResetPulsesWhileClocked == cycle + 1u);
        assert(hw.mvs0BcrPulses >= (cycle * 2u) + 1u && hw.mvs0cBcrPulses >= (cycle * 2u) + 1u);
        assert(hw.vcodecIdleReq == 0u && hw.cpuNocLpiCtrl == 0u && hw.aonMvpLpiCtrl == 0u);
        assert((hw.mvs0cGdscr & TB376FC_VPU_GDSCR_RETAIN_FF_ENABLE) != 0u);
        assert((hw.mvs0Gdscr & TB376FC_VPU_GDSCR_RETAIN_FF_ENABLE) != 0u);
        assert((hw.mvs0cCbcr & UINT32_C(0x00200000)) != 0u);
        assert((hw.mvs0Cbcr & UINT32_C(0x00200000)) != 0u);
        /* Verify HFI_SFR_ADDR (0x000a005c) and HFI_MMAP_BUF_ADDR (0x000a0060) are NOT swapped */
        assert(hw.lastHfiSfrAddr == ctrl.rings.sfr_iova && hw.lastHfiSfrAddr != 0u);
        if (cycle == 0u) {
            assert(hw.lastHfiSfrAddr == static_cast<uint32_t>(TB376FC_VPU_IOVA_START + TB376FC_VPU_HFI_UC_REGION_BYTES - 4096u));
        }
        assert(hw.lastHfiMmapBufAddr == 0u && hw.hfiMmapBufWrites == cycle + 1u);
        /* Verify presets, NoC error logger, and IRQ unmask ran BEFORE PAS_AUTH_AND_RESET(9) */
        assert(hw.syncRstWritesBeforePasAuth == cycle + 1u && hw.syncRstWritesAfterPasAuth == 0u);
        assert(hw.intrMaskWritesBeforePasAuth == cycle + 1u);
        assert(hw.nocErrLogMask == 7u);

        /* Verify full UC region heap scrub + valid SFR buf_size=4096 */
        for (size_t off = 0x2581c8u; off < 0x2ff000u; off += 4096u) {
            assert(uc[off] == 0u && uc[off + 4095u] == 0u);
        }
        uint32_t sfrSz = 0u;
        std::memcpy(&sfrSz, uc.data() + 0x2ff000u, 4u);
        assert(sfrSz == 4096u);

        /* Verify carveout inter-segment gap [0x0800..0x3000) scrubbed while segments loaded cleanly */
        assert(carveout[0x0000u] == 0x5au && carveout[0x3000u] == 0x3cu);
        for (size_t off = 0x0800u; off < 0x3000u; ++off) {
            assert(carveout[off] == 0u);
        }

        ctrl.scratch_pa = 0xa5000000ull;
        ctrl.scratch_bytes = TB376FC_VPU_SCRATCH_MIN_BYTES;
        Tb376fcVpuSessionInfo sinfo{};
        assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, cycle + 1u, &cfg, &sinfo) == TB376FC_VPU_OK);
        Tb376fcVpuDecodeResult res{};
        assert(tb376fc_iris_vpu_ctrl_decode_frame(
                   &ctrl, sinfo.session_id, h264Idr, 0xa3000000ull, sizeof(h264Idr),
                   outBuf.data(), 0xa4000000ull, static_cast<uint32_t>(outBuf.size()),
                   1000ull * (cycle + 1u), TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME, &res) == TB376FC_VPU_OK);
        assert(tb376fc_iris_vpu_ctrl_drain_destroy_session(&ctrl, sinfo.session_id) == TB376FC_VPU_OK);

        /* Shutdown sets vcodecIdleReq=1, clears RETAIN_FF_ENABLE + RETAIN_MEM/PERIPH before BCR/ARES,
         * polls NoC sideband idle, and waits 450 us before AON XO reset. */
        hw.postDeassertDelayBeforeAonXoUs = 0u;
        hw.mvs0cRetainAtOffAres = 0xffffffffu;
        hw.mvs0RetainAtOffAres = 0xffffffffu;
        assert(tb376fc_iris_vpu_ctrl_shutdown(&ctrl) == TB376FC_VPU_OK);
        assert(hw.vcodecIdleReq == 1u);
        assert(hw.nocSbIdlePolls >= (cycle == 0u ? 3u : 1u));
        assert(hw.postDeassertDelayBeforeAonXoUs >= 450u);
        assert((hw.mvs0Gdscr & TB376FC_VPU_GDSCR_RETAIN_FF_ENABLE) == 0u);
        assert((hw.mvs0cGdscr & TB376FC_VPU_GDSCR_RETAIN_FF_ENABLE) == 0u);
        assert(hw.mvs0cRetainAtOffAres == 0u && hw.mvs0RetainAtOffAres == 0u);
        assert((hw.mvs0cCbcr & UINT32_C(0x00200000)) != 0u);
        assert((hw.mvs0Cbcr & UINT32_C(0x00200000)) != 0u);
    }

    /* Verify BOTH pre-PSC empty RAW (0x10000000 PSC_LAST) AND post-PSC empty RAW (0x20000000 FW_LAST)
     * re-queue RAW (rawBufQueuedCount == 3), handle PSC, and decode cleanly (rc == OK, 24576 B). */
    assert(tb376fc_iris_vpu_ctrl_boot_fw(
               &ctrl, fw.data(), fw.size(),
               meta.data(), 0xa1000000ull, meta.size(),
               carveout.data(), TB376FC_VPU_CARVEOUT_BASE, carveout.size(),
               uc.data(), 0xa2000000ull, uc.size()) == TB376FC_VPU_OK);
    ctrl.scratch_pa = 0xa5000000ull;
    ctrl.scratch_bytes = TB376FC_VPU_SCRATCH_MIN_BYTES;
    {
        Tb376fcVpuSessionInfo pscInfo{};
        assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 8u, &cfg, &pscInfo) == TB376FC_VPU_OK);
        hw.rawBufQueuedCount = 0u;
        hw.injectPscLastEmptyRaw = true;
        Tb376fcVpuDecodeResult pscRes{};
        assert(tb376fc_iris_vpu_ctrl_decode_frame(
                   &ctrl, pscInfo.session_id, h264Idr, 0xa3000000ull, sizeof(h264Idr),
                   outBuf.data(), 0xa4000000ull, static_cast<uint32_t>(outBuf.size()),
                   8000ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME | TB376FC_VPU_HFI_BUF_FLAG_EOS, &pscRes) == TB376FC_VPU_OK);
        assert(pscRes.psc_changed == 1u && pscRes.bytes_written == 24576u);
        assert(ctrl.last_decode_saw_eos == 0u);
        assert(hw.rawBufQueuedCount == 3u); /* Initial RAW + re-queue after 0x10000000 PSC_LAST + re-queue after 0x20000000 FW_LAST! */
        assert(!ctrl.dma_quiesce_required);
        assert(tb376fc_iris_vpu_ctrl_drain_destroy_session(&ctrl, pscInfo.session_id) == TB376FC_VPU_OK);
    }

    /* Verify terminal empty RAW BUFFER_DONE with HFI_BUF_FW_FLAG_LAST (0x20000000) after exhausting
     * 2 RAW re-queues cleanly sets sawEmptyEosRaw without triggering dma_quiesce_required. */
    Tb376fcVpuSessionInfo lastInfo{};
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 9u, &cfg, &lastInfo) == TB376FC_VPU_OK);
    hw.rawBufQueuedCount = 0u;
    hw.injectFwLastEmptyRaw = true;
    Tb376fcVpuDecodeResult lastRes{};
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, lastInfo.session_id, h264Idr, 0xa3000000ull, sizeof(h264Idr),
               outBuf.data(), 0xa4000000ull, static_cast<uint32_t>(outBuf.size()),
               9000ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME | TB376FC_VPU_HFI_BUF_FLAG_EOS, &lastRes) == TB376FC_VPU_ERR_TIMEOUT);
    assert(ctrl.last_decode_saw_eos == 1u);
    assert(hw.rawBufQueuedCount == 3u); /* Initial RAW + 2 re-queues -> 3rd empty FW_LAST exits cleanly */
    assert(!ctrl.dma_quiesce_required);
    assert(tb376fc_iris_vpu_ctrl_drain_destroy_session(&ctrl, lastInfo.session_id) == TB376FC_VPU_OK);
    assert(tb376fc_iris_vpu_ctrl_shutdown(&ctrl) == TB376FC_VPU_OK);
}

static void testSuite13RealWorldHevc1080pMultiFrameAndPll0() {
    /* 1. Exact msm_video.ko HFI v4 wire enums (instance_cap_data_tuna_v0) */
    assert(TB376FC_VPU_HFI_HEVC_PROFILE_MAIN == 0u);
    assert(TB376FC_VPU_HFI_HEVC_PROFILE_MAIN_STILL == 1u);
    assert(TB376FC_VPU_HFI_HEVC_PROFILE_MAIN10 == 2u);
    assert(TB376FC_VPU_HFI_HEVC_LEVEL_6 == 10u);
    assert(TB376FC_VPU_HFI_VP9_PROFILE_P0 == 0u);
    assert(TB376FC_VPU_HFI_VP9_LEVEL_6 == 9u);
    assert(TB376FC_VPU_HFI_AV1_PROFILE_MAIN == 0u);
    assert(TB376FC_VPU_HFI_AV1_LEVEL_6_0 == 13u);
    assert(tb376fc_vpu_dpb_clamp_slot_count(0u) == TB376FC_VPU_DPB_SLOT_COUNT);
    assert(tb376fc_vpu_dpb_clamp_slot_count(6u) == 6u);
    assert(tb376fc_vpu_dpb_clamp_slot_count(99u) == TB376FC_VPU_DPB_MAX_SLOTS);

    uint32_t prof = 99u, lvl = 99u, tier = 99u;
    bool sendTier = false;
    assert(tb376fc_iris_vpu_resolve_hfi_profile_level(
               TB376FC_VPU_CODEC_HEVC, 0u, &prof, &lvl, &tier, &sendTier) == TB376FC_VPU_OK);
    assert(prof == 0u && lvl == 10u && tier == TB376FC_VPU_HFI_HEVC_TIER_HIGH && sendTier);
    assert(tb376fc_iris_vpu_resolve_hfi_profile_level(
               TB376FC_VPU_CODEC_HEVC, TB376FC_VPU_SESS_FLAG_HEVC_MAIN10, &prof, &lvl, &tier, &sendTier) == TB376FC_VPU_OK);
    assert(prof == 2u && lvl == 10u && tier == TB376FC_VPU_HFI_HEVC_TIER_HIGH && sendTier);

    /* 2. Exact Iris 3.3 dynamic scratch layout sizing across 128x128 / 1080p / 4K H.264 & HEVC */
    auto checkScratchLayout = [](uint32_t codec, uint32_t w, uint32_t h, uint32_t minTotal, uint32_t maxTotal, uint32_t expectComvCnt) {
        Tb376fcVpuScratchLayout lay{};
        assert(tb376fc_iris_vpu_calc_scratch_layout(codec, w, h, 0u, &lay) == TB376FC_VPU_OK);
        assert(lay.comv_count == expectComvCnt);
        assert(lay.persist_offset == 0u);
        assert((lay.persist_bytes & 0xfffu) == 0u && lay.persist_bytes >= UINT32_C(0x61000));
        assert((lay.bin_offset & 0xfffu) == 0u && lay.bin_offset >= lay.persist_offset + lay.persist_bytes);
        assert((lay.bin_bytes & 0xfffu) == 0u && lay.bin_bytes > 0u);
        assert((lay.comv_offset & 0xfffu) == 0u && lay.comv_offset >= lay.bin_offset + lay.bin_bytes);
        assert((lay.comv_bytes & 0xfffu) == 0u && lay.comv_bytes > 0u);
        assert((lay.non_comv_offset & 0xfffu) == 0u && lay.non_comv_offset >= lay.comv_offset + lay.comv_bytes);
        assert((lay.non_comv_bytes & 0xfffu) == 0u && lay.non_comv_bytes > 0u);
        assert((lay.line_offset & 0xfffu) == 0u && lay.line_offset >= lay.non_comv_offset + lay.non_comv_bytes);
        assert((lay.line_bytes & 0xfffu) == 0u && lay.line_bytes > 0u);
        assert((lay.total_bytes & 0xfffu) == 0u);
        assert(lay.total_bytes >= lay.line_offset + lay.line_bytes);
        assert(lay.total_bytes >= minTotal && lay.total_bytes <= maxTotal);
        return lay;
    };
    const auto lay128Avc  = checkScratchLayout(TB376FC_VPU_CODEC_H264, 128u,  128u,  TB376FC_VPU_SCRATCH_MIN_BYTES, TB376FC_VPU_SCRATCH_MIN_BYTES, 18u);
    const auto lay128Hevc = checkScratchLayout(TB376FC_VPU_CODEC_HEVC, 128u,  128u,  TB376FC_VPU_SCRATCH_MIN_BYTES, TB376FC_VPU_SCRATCH_MIN_BYTES, 18u);
    assert(lay128Avc.non_comv_bytes >= 128u * 1024u);
    assert(lay128Hevc.non_comv_bytes >= 876u * 1024u); /* HEVC needs >= 876 KiB NON_COMV even at 128x128! */
    const auto lay1080Avc  = checkScratchLayout(TB376FC_VPU_CODEC_H264, 1920u, 1080u, 32u * 1024u * 1024u, 36u * 1024u * 1024u, 16u);
    const auto lay1080Hevc = checkScratchLayout(TB376FC_VPU_CODEC_HEVC, 1920u, 1080u, 46u * 1024u * 1024u, 50u * 1024u * 1024u, 16u);
    assert(lay1080Avc.bin_bytes >= 11u * 1024u * 1024u && lay1080Avc.line_bytes >= 3u * 1024u * 1024u);
    assert(lay1080Hevc.comv_bytes >= 28u * 1024u * 1024u);
    (void)checkScratchLayout(TB376FC_VPU_CODEC_H264, 3840u, 2160u, 78u * 1024u * 1024u, 85u * 1024u * 1024u, 6u);
    (void)checkScratchLayout(TB376FC_VPU_CODEC_HEVC, 3840u, 2160u, 82u * 1024u * 1024u, TB376FC_VPU_SCRATCH_MAX_BYTES, 4u);
    Tb376fcVpuScratchLayout badLay{};
    assert(tb376fc_iris_vpu_calc_scratch_layout(TB376FC_VPU_CODEC_NONE, 1920u, 1080u, 0u, &badLay) == TB376FC_VPU_ERR_FORMAT);
    assert(tb376fc_iris_vpu_calc_scratch_layout(TB376FC_VPU_CODEC_H264, 8192u, 4320u, 0u, &badLay) == TB376FC_VPU_ERR_BOUNDS);
    assert(tb376fc_iris_vpu_calc_scratch_layout(TB376FC_VPU_CODEC_H264, 9000u, 4320u, 0u, &badLay) == TB376FC_VPU_ERR_ARG);

    /* 3. Codec-aware SUBSCRIBE_MODE (HEVC vs AVC exact tuna_vdec_psc_hevc / output_properties_hevc) */
    uint8_t subBuf[256]{};
    assert(tb376fc_iris_vpu_hfi_build_subscribe_mode_for_codec(
               subBuf, sizeof(subBuf), 1u, 1u, 1u, TB376FC_VPU_CODEC_HEVC, TB376FC_VPU_HFI_PORT_BITSTREAM, 1u) == TB376FC_VPU_OK);
    auto hasPropInSub = [](const uint8_t *buf, uint32_t prop) -> bool {
        Tb376fcVpuHfiHeader hdr{};
        std::memcpy(&hdr, buf, sizeof(hdr));
        const size_t pOff = sizeof(Tb376fcVpuHfiHeader) + sizeof(Tb376fcVpuHfiPacket) + 4u;
        for (size_t k = pOff; k + 4u <= hdr.size; k += 4u) {
            uint32_t pid = 0u;
            std::memcpy(&pid, buf + k, 4u);
            if (pid == prop) return true;
        }
        return false;
    };
    assert(hasPropInSub(subBuf, TB376FC_VPU_HFI_PROP_BIT_DEPTH));
    assert(hasPropInSub(subBuf, TB376FC_VPU_HFI_PROP_TIER));
    assert(!hasPropInSub(subBuf, TB376FC_VPU_HFI_PROP_FW_MIN_COUNT));
    assert(!hasPropInSub(subBuf, TB376FC_VPU_HFI_PROP_PSC_128));
    assert(tb376fc_iris_vpu_hfi_build_subscribe_mode_for_codec(
               subBuf, sizeof(subBuf), 1u, 2u, 2u, TB376FC_VPU_CODEC_HEVC, TB376FC_VPU_HFI_PORT_RAW, 2u) == TB376FC_VPU_OK);
    assert(hasPropInSub(subBuf, UINT32_C(0x03000174)));
    assert(!hasPropInSub(subBuf, UINT32_C(0x03000121))); /* AVC-only omitted for HEVC */
    assert(tb376fc_iris_vpu_hfi_build_subscribe_mode_for_codec(
               subBuf, sizeof(subBuf), 1u, 3u, 3u, TB376FC_VPU_CODEC_H264, TB376FC_VPU_HFI_PORT_RAW, 2u) == TB376FC_VPU_OK);
    assert(hasPropInSub(subBuf, UINT32_C(0x03000121)));

    /* 4. Lucid Evo VIDEO_CC_PLL0 576 MHz lock, clean disable, and fail-closed XO fallback */
    FakeVpuHw hw;
    Tb376fcVpuMmioOps mmio{};
    mmio.ctx = &hw; mmio.read32 = simRead32; mmio.write32 = simWrite32; mmio.allow_writes = true;
    mmio.smmu_hw_map = simSmmuHwMap; mmio.smmu_hw_unmap = simSmmuHwUnmap;
    Tb376fcVpuSmcOps smc{};
    smc.ctx = &hw; smc.pas_is_supported = simPasSup; smc.pas_init_image = simPasInit;
    smc.pas_mem_setup = simPasMem; smc.pas_auth_and_reset = simPasAuth; smc.pas_shutdown = simPasShut;
    smc.mem_protect_video_var = simMemProtectVideoVar; smc.allow_mutating = true;

    assert(tb376fc_iris_vpu_power_up_videocc(&mmio) == TB376FC_VPU_OK);
    assert(hw.pll0LVal == TB376FC_VPU_VCC_PLL0_L_576MHZ);
    assert(hw.pll0AlphaVal == 0u);
    assert(hw.pll0UserCtl == TB376FC_VPU_VCC_PLL0_USER_CTL_VAL);
    assert(hw.pll0UserCtlU == TB376FC_VPU_VCC_PLL0_USER_CTL_U_VAL);
    assert(hw.pll0CfgCtl == TB376FC_VPU_VCC_PLL0_CFG_CTL_VAL);
    assert(hw.pll0CfgCtlU == TB376FC_VPU_VCC_PLL0_CFG_CTL_U_VAL);
    assert(hw.pll0CfgCtlU1 == TB376FC_VPU_VCC_PLL0_CFG_CTL_U1_VAL);
    assert(hw.pll0Opmode == 1u);
    assert(hw.pll0Mode == (TB376FC_VPU_VCC_PLL0_MODE_RESET_N | TB376FC_VPU_VCC_PLL0_MODE_OUTCTRL));
    assert(hw.mvs0CfgRcgr == TB376FC_VPU_RCGR_CFG_PLL0_DIV1);
    assert(hw.pll0EnableCount == 1u);

    assert(tb376fc_iris_vpu_power_down_videocc(&mmio) == TB376FC_VPU_OK);
    assert(hw.mvs0CfgRcgr == 0u);
    assert(hw.pll0Opmode == 0u && hw.pll0Mode == 0u && hw.pll0DisableCount >= 1u);

    /* Unlocked PLL0 must fail-closed cleanly onto 19.2 MHz bi_tcxo (rcg=0) without breaking boot */
    hw.pll0FailLock = true;
    assert(tb376fc_iris_vpu_power_up_videocc(&mmio) == TB376FC_VPU_OK);
    assert(hw.mvs0CfgRcgr == 0u && hw.pll0Opmode == 0u && hw.pll0Mode == 0u);
    assert(tb376fc_iris_vpu_power_down_videocc(&mmio) == TB376FC_VPU_OK);
    hw.pll0FailLock = false;

    /* 5. Full HEVC session setup + 10-frame multi-frame decode + DPB min_out_bufs top-up (4 -> 6)
     *    + all 3 BS/RAW BUFFER_DONE orderings (BS-first, RAW-first, bundled RAW+BS multi-packet) */
    std::vector<uint8_t> fw(8192u, 0u);
    auto wr16 = [&](size_t off, uint16_t v) {
        fw[off] = static_cast<uint8_t>(v & 0xffu);
        fw[off + 1u] = static_cast<uint8_t>((v >> 8u) & 0xffu);
    };
    auto wr32 = [&](size_t off, uint32_t v) {
        for (size_t i = 0u; i < 4u; ++i) fw[off + i] = static_cast<uint8_t>((v >> (i * 8u)) & 0xffu);
    };
    fw[0] = 0x7fu; fw[1] = 'E'; fw[2] = 'L'; fw[3] = 'F';
    fw[4] = 1u; fw[5] = 1u; fw[6] = 1u;
    wr16(16u, 2u); wr16(18u, 40u); wr32(20u, 1u); wr32(24u, 0x00100000u);
    wr32(28u, 52u); wr16(40u, 52u); wr16(42u, 32u); wr16(44u, 2u);
    wr32(52u + 4u, 0x1000u); wr32(52u + 8u, 0x000ff000u); wr32(52u + 12u, 0x000ff000u);
    wr32(52u + 16u, 0x100u); wr32(52u + 20u, 0x100u); wr32(52u + 24u, 0x02000000u); wr32(52u + 28u, 0x1000u);
    const size_t ph1 = 84u;
    wr32(ph1 + 0u, 1u); wr32(ph1 + 4u, 0x1100u); wr32(ph1 + 8u, 0x00100000u); wr32(ph1 + 12u, 0x00100000u);
    wr32(ph1 + 16u, 0x0800u); wr32(ph1 + 20u, 0x1000u); wr32(ph1 + 24u, 0x08000005u); wr32(ph1 + 28u, 0x1000u);
    fw[0x1000u] = 0xa5u; fw[0x1100u] = 0x5au;

    struct MultiScratchMgr {
        uint32_t live = 0u;
        uint32_t lastBytes = 0u;
        uint64_t nextIova = UINT64_C(0x3a000000);
        static int acquireFn(void *raw, uint32_t, uint32_t bytes, uint64_t *outIova) {
            auto *m = static_cast<MultiScratchMgr *>(raw);
            if (!m || !outIova || bytes < TB376FC_VPU_SCRATCH_MIN_BYTES || bytes > TB376FC_VPU_SCRATCH_MAX_BYTES) {
                return TB376FC_VPU_ERR_ARG;
            }
            m->live += 1u;
            m->lastBytes = bytes;
            *outIova = m->nextIova;
            m->nextIova += (static_cast<uint64_t>(bytes) + UINT64_C(0xfffff)) & ~UINT64_C(0xfffff);
            return TB376FC_VPU_OK;
        }
        static void releaseFn(void *raw, uint32_t) {
            auto *m = static_cast<MultiScratchMgr *>(raw);
            if (m && m->live > 0u) m->live -= 1u;
        }
    };
    struct MultiDpbMgr {
        uint32_t livePools = 0u;
        uint32_t liveSlots = 0u;
        uint32_t supersededCalls = 0u;
        uint64_t nextIova = UINT64_C(0x52000000);
        static int acquireFn(void *raw, uint32_t, uint32_t cnt, uint32_t bytes, Tb376fcVpuDpbSlot *out) {
            auto *m = static_cast<MultiDpbMgr *>(raw);
            if (!m || !out || cnt == 0u || cnt > TB376FC_VPU_DPB_MAX_SLOTS) return TB376FC_VPU_ERR_ARG;
            m->livePools += 1u;
            m->liveSlots += cnt;
            for (uint32_t d = 0u; d < cnt; ++d) {
                out[d].iova = m->nextIova;
                out[d].bytes = bytes;
                out[d].reserved = 0u;
                m->nextIova += (static_cast<uint64_t>(bytes) + 0xffffull) & ~0xffffull;
            }
            return TB376FC_VPU_OK;
        }
        static void releaseFn(void *raw, uint32_t) {
            auto *m = static_cast<MultiDpbMgr *>(raw);
            if (m) { m->livePools = 0u; m->liveSlots = 0u; }
        }
        static void releaseSupersededFn(void *raw, uint32_t) {
            auto *m = static_cast<MultiDpbMgr *>(raw);
            if (m) m->supersededCalls += 1u;
        }
    };
    MultiScratchMgr scMgr;
    MultiDpbMgr dpbMgr;
    Tb376fcVpuScratchOps scOps = {&scMgr, &MultiScratchMgr::acquireFn, &MultiScratchMgr::releaseFn};
    Tb376fcVpuDpbOps dpbOps = {&dpbMgr, &MultiDpbMgr::acquireFn, &MultiDpbMgr::releaseFn, &MultiDpbMgr::releaseSupersededFn};
    tb376fc_iris_vpu_ctrl_set_scratch_ops(&scOps);
    tb376fc_iris_vpu_ctrl_set_dpb_ops(&dpbOps);

    Tb376fcVpuController ctrl{};
    assert(tb376fc_iris_vpu_ctrl_init(&ctrl, TB376FC_VPU_BOOT_ACTIVE, &mmio, &smc) == TB376FC_VPU_OK);
    hw.simRings = &ctrl.rings;
    hw.simMmio = &ctrl.mmio;

    std::vector<uint8_t> meta(65536u, 0u);
    std::vector<uint8_t> carveout(TB376FC_VPU_CARVEOUT_SIZE, 0u);
    std::vector<uint8_t> uc(TB376FC_VPU_HFI_UC_REGION_BYTES, 0u);
    assert(tb376fc_iris_vpu_ctrl_boot_fw(
               &ctrl, fw.data(), fw.size(),
               meta.data(), 0xa1000000ull, meta.size(),
               carveout.data(), TB376FC_VPU_CARVEOUT_BASE, carveout.size(),
               uc.data(), 0xa2000000ull, uc.size()) == TB376FC_VPU_OK);
    assert(hw.mvs0CfgRcgr == TB376FC_VPU_RCGR_CFG_PLL0_DIV1);

    /* Open 1080p HEVC 8-bit Main session and verify exact HEVC HFI protocol + dynamic scratch */
    Tb376fcVpuSessionConfig hevcCfg{
        TB376FC_VPU_CODEC_HEVC, 1920u, 1080u, TB376FC_VPU_COLOR_NV12_LINEAR, TB376FC_VPU_WORK_MODE_2STAGE, 0u
    };
    Tb376fcVpuSessionInfo sinfo{};
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 77u, &hevcCfg, &sinfo) == TB376FC_VPU_OK);
    assert(hw.lastPropProfile == TB376FC_VPU_HFI_HEVC_PROFILE_MAIN);
    assert(hw.lastPropLevel == TB376FC_VPU_HFI_HEVC_LEVEL_6);
    assert(hw.lastPropTier == TB376FC_VPU_HFI_HEVC_TIER_HIGH);
    assert(hw.lastPropBitDepth == TB376FC_VPU_HFI_BIT_DEPTH_8B);
    assert(!hw.seenProp120 && !hw.seenProp128);
    assert(hw.lastComvCount == 16u);
    assert(hw.lastNonComvSize >= 896u * 1024u);
    assert(scMgr.lastBytes == lay1080Hevc.total_bytes);
    assert(dpbMgr.liveSlots == 4u && ctrl.sessions[0].dpb_slot_count == 4u);

    const uint8_t hevcIdr[] = {0, 0, 0, 1, 0x40, 0x01, 0x0c, 0x01, 0, 0, 0, 1, 0x26, 0x01, 0xaf, 0x08};
    const uint8_t hevcTrail[] = {0, 0, 0, 1, 0x02, 0x01, 0xd0, 0x11, 0x22, 0x33};
    std::vector<uint8_t> outBuf(4u * 1024u * 1024u, 0u);

    /* Frame 0: PSC at same 1920x1080 resolution requesting min_out_bufs=6 -> delta DPB top-up (4 -> 6) */
    hw.injectPscOnDecode = true;
    hw.pscInjectWidth = 1920u;
    hw.pscInjectHeight = 1080u;
    hw.pscInjectMinOutBufs = 6u;
    hw.emitBsDoneBeforeRaw = true;
    hw.emitBsDoneAfterRaw = false;
    hw.bundleBsAndRawDone = false;
    Tb376fcVpuDecodeResult res{};
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, sinfo.session_id, hevcIdr, 0xa3000000ull, sizeof(hevcIdr),
               outBuf.data(), 0xa4000000ull, static_cast<uint32_t>(outBuf.size()),
               1000ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME, &res) == TB376FC_VPU_OK);
    assert(res.psc_changed == 1u && res.width == 1920u && res.height == 1080u);
    assert(ctrl.sessions[0].dpb_slot_count == 6u && ctrl.sessions[0].dpb_next_base_index == 6u);
    assert(dpbMgr.livePools == 2u && dpbMgr.liveSlots == 6u && dpbMgr.supersededCalls == 0u);
    assert(hw.dpbIndicesSeen.size() == 6u && hw.dpbIndicesSeen[4] == 4u && hw.dpbIndicesSeen[5] == 5u);

    /* Frames 1..9: test all 3 BS/RAW completion orders sequentially in ONE session without leaks! */
    for (uint32_t f = 1u; f < 10u; ++f) {
        hw.injectPscOnDecode = false;
        hw.emitBsDoneBeforeRaw = (f <= 3u);
        hw.emitBsDoneAfterRaw = (f >= 4u && f <= 6u);
        hw.bundleBsAndRawDone = (f >= 7u);
        Tb376fcVpuDecodeResult fr{};
        assert(tb376fc_iris_vpu_ctrl_decode_frame(
                   &ctrl, sinfo.session_id, hevcTrail, 0xa3000000ull, sizeof(hevcTrail),
                   outBuf.data(), 0xa4000000ull, static_cast<uint32_t>(outBuf.size()),
                   (f + 1u) * 33333333ull, 0u, &fr) == TB376FC_VPU_OK);
        assert(fr.width == 1920u && fr.height == 1080u && fr.pts_ns == (f + 1u) * 33333333ull);
    }
    assert(hw.bsDoneSentCount == 10u);
    assert(ctrl.sessions[0].frames_decoded == 10u);
    /* Verify MSGQ is completely drained after 10 sequential frames (zero stale BITSTREAM backlog!) */
    uint8_t remBuf[64]{};
    uint32_t remBytes = 0u;
    assert(tb376fc_iris_vpu_hfi_queue_pop(
               &ctrl.rings, TB376FC_VPU_HFI_QID_MSGQ, remBuf, sizeof(remBuf), &remBytes, &ctrl.mmio) ==
           TB376FC_VPU_ERR_HFI_EMPTY);

    /* Clean teardown: zero leaked scratch/DPB pools and balanced SMMU map/unmap */
    assert(tb376fc_iris_vpu_ctrl_drain_destroy_session(&ctrl, sinfo.session_id) == TB376FC_VPU_OK);
    assert(scMgr.live == 0u && dpbMgr.livePools == 0u && dpbMgr.liveSlots == 0u);
    assert(tb376fc_iris_vpu_ctrl_shutdown(&ctrl) == TB376FC_VPU_OK);
    /* 1 persistent UC region map + 1 persistent RAW map + 10x nal maps = 12 maps;
     * 10x nal unmaps + 1 persistent RAW unmap on session destroy = 11 unmaps */
    assert(hw.smmuMapCalls == 12u && hw.smmuUnmapCalls == 11u);
    tb376fc_iris_vpu_ctrl_set_scratch_ops(nullptr);
    tb376fc_iris_vpu_ctrl_set_dpb_ops(nullptr);

    /* 6. Verify 1920x1080 linear NV12 -> 420v plane copy fast path with padded destination strides */
    Tb376fcVpu420vLayout fhdLay{};
    assert(tb376fc_iris_vpu_calc_420v_layout(1920u, 1080u, TB376FC_VPU_COLOR_NV12_LINEAR, &fhdLay) == TB376FC_VPU_OK);
    assert(fhdLay.y_stride == 1920u && fhdLay.y_scanlines == 1088u && fhdLay.total_bytes == 3133440u);
    std::vector<uint8_t> srcNv12(fhdLay.total_bytes, 0u);
    for (uint32_t y = 0u; y < 1080u; ++y) {
        srcNv12[fhdLay.y_offset + y * fhdLay.y_stride] = static_cast<uint8_t>(y & 0xffu);
        srcNv12[fhdLay.y_offset + y * fhdLay.y_stride + 1919u] = static_cast<uint8_t>((y ^ 0x5au) & 0xffu);
    }
    for (uint32_t y = 0u; y < 540u; ++y) {
        srcNv12[fhdLay.uv_offset + y * fhdLay.uv_stride] = 0x60u;
        srcNv12[fhdLay.uv_offset + y * fhdLay.uv_stride + 1919u] = 0xb0u;
    }
    const uint32_t dstYStride = 1984u;
    const uint32_t dstUvStride = 2048u;
    std::vector<uint8_t> dstY(static_cast<size_t>(dstYStride) * 1080u, 0xeeu);
    std::vector<uint8_t> dstUv(static_cast<size_t>(dstUvStride) * 540u, 0xddu);
    assert(tb376fc_iris_vpu_copy_nv12_to_420v_planes(
               srcNv12.data(), srcNv12.size(),
               fhdLay.y_offset, fhdLay.y_stride,
               fhdLay.uv_offset, fhdLay.uv_stride,
               1920u, 1080u,
               dstY.data(), dstY.size(), dstYStride,
               dstUv.data(), dstUv.size(), dstUvStride) == TB376FC_VPU_OK);
    assert(dstY[0] == 0u && dstY[1919] == 0x5au && dstY[1920] == 0xeeu);
    assert(dstY[1079u * dstYStride] == static_cast<uint8_t>(1079u & 0xffu));
    assert(dstY[1079u * dstYStride + 1919u] == static_cast<uint8_t>((1079u ^ 0x5au) & 0xffu));
    assert(dstUv[0] == 0x60u && dstUv[1919] == 0xb0u && dstUv[1920] == 0xddu);
    assert(dstUv[539u * dstUvStride + 1919u] == 0xb0u);
}

static void testSuite14PscCropOffsetsAndDisplayDims() {
    std::vector<uint8_t> fw(8192u, 0u);
    auto wr16 = [&](size_t off, uint16_t v) {
        fw[off] = static_cast<uint8_t>(v & 0xffu);
        fw[off + 1u] = static_cast<uint8_t>((v >> 8u) & 0xffu);
    };
    auto wr32 = [&](size_t off, uint32_t v) {
        for (size_t i = 0u; i < 4u; ++i) fw[off + i] = static_cast<uint8_t>((v >> (i * 8u)) & 0xffu);
    };
    fw[0] = 0x7fu; fw[1] = 'E'; fw[2] = 'L'; fw[3] = 'F';
    fw[4] = 1u; fw[5] = 1u; fw[6] = 1u;
    wr16(16u, 2u); wr16(18u, 40u); wr32(20u, 1u); wr32(24u, 0x00100000u);
    wr32(28u, 52u); wr16(40u, 52u); wr16(42u, 32u); wr16(44u, 2u);
    wr32(52u + 4u, 0x1000u); wr32(52u + 8u, 0x000ff000u); wr32(52u + 12u, 0x000ff000u);
    wr32(52u + 16u, 0x100u); wr32(52u + 20u, 0x100u); wr32(52u + 24u, 0x02000000u); wr32(52u + 28u, 0x1000u);
    const size_t ph1 = 84u;
    wr32(ph1 + 0u, 1u); wr32(ph1 + 4u, 0x1100u); wr32(ph1 + 8u, 0x00100000u); wr32(ph1 + 12u, 0x00100000u);
    wr32(ph1 + 16u, 0x0800u); wr32(ph1 + 20u, 0x1000u); wr32(ph1 + 24u, 0x08000005u); wr32(ph1 + 28u, 0x1000u);
    fw[0x1000u] = 0xa5u; fw[0x1100u] = 0x5au;

    struct CropScratchMgr {
        uint32_t live = 0u;
        uint64_t nextIova = UINT64_C(0x3b000000);
        static int acquireFn(void *raw, uint32_t, uint32_t bytes, uint64_t *outIova) {
            auto *m = static_cast<CropScratchMgr *>(raw);
            m->live += 1u;
            *outIova = m->nextIova;
            m->nextIova += (static_cast<uint64_t>(bytes) + UINT64_C(0xfffff)) & ~UINT64_C(0xfffff);
            return TB376FC_VPU_OK;
        }
        static void releaseFn(void *raw, uint32_t) {
            auto *m = static_cast<CropScratchMgr *>(raw);
            if (m && m->live > 0u) m->live -= 1u;
        }
    };
    struct CropDpbMgr {
        uint32_t live = 0u;
        uint64_t nextIova = UINT64_C(0x54000000);
        static int acquireFn(void *raw, uint32_t, uint32_t cnt, uint32_t bytes, Tb376fcVpuDpbSlot *out) {
            auto *m = static_cast<CropDpbMgr *>(raw);
            m->live += 1u;
            for (uint32_t d = 0u; d < cnt; ++d) {
                out[d].iova = m->nextIova;
                out[d].bytes = bytes;
                out[d].reserved = 0u;
                m->nextIova += (static_cast<uint64_t>(bytes) + 0xffffull) & ~0xffffull;
            }
            return TB376FC_VPU_OK;
        }
        static void releaseFn(void *raw, uint32_t) { static_cast<CropDpbMgr *>(raw)->live = 0u; }
    };

    FakeVpuHw hw;
    Tb376fcVpuMmioOps mmio{};
    mmio.ctx = &hw; mmio.read32 = simRead32; mmio.write32 = simWrite32; mmio.allow_writes = true;
    mmio.smmu_hw_map = simSmmuHwMap; mmio.smmu_hw_unmap = simSmmuHwUnmap;
    Tb376fcVpuSmcOps smc{};
    smc.ctx = &hw; smc.pas_is_supported = simPasSup; smc.pas_init_image = simPasInit;
    smc.pas_mem_setup = simPasMem; smc.pas_auth_and_reset = simPasAuth; smc.pas_shutdown = simPasShut;
    smc.mem_protect_video_var = simMemProtectVideoVar; smc.allow_mutating = true;

    CropScratchMgr scMgr;
    CropDpbMgr dpbMgr;
    Tb376fcVpuScratchOps scOps = {&scMgr, &CropScratchMgr::acquireFn, &CropScratchMgr::releaseFn};
    Tb376fcVpuDpbOps dpbOps = {&dpbMgr, &CropDpbMgr::acquireFn, &CropDpbMgr::releaseFn, nullptr};
    tb376fc_iris_vpu_ctrl_set_scratch_ops(&scOps);
    tb376fc_iris_vpu_ctrl_set_dpb_ops(&dpbOps);

    Tb376fcVpuController ctrl{};
    assert(tb376fc_iris_vpu_ctrl_init(&ctrl, TB376FC_VPU_BOOT_ACTIVE, &mmio, &smc) == TB376FC_VPU_OK);
    hw.simRings = &ctrl.rings;
    hw.simMmio = &ctrl.mmio;

    std::vector<uint8_t> meta(65536u, 0u);
    std::vector<uint8_t> carveout(TB376FC_VPU_CARVEOUT_SIZE, 0u);
    std::vector<uint8_t> uc(TB376FC_VPU_HFI_UC_REGION_BYTES, 0u);
    assert(tb376fc_iris_vpu_ctrl_boot_fw(
               &ctrl, fw.data(), fw.size(),
               meta.data(), 0xa1000000ull, meta.size(),
               carveout.data(), TB376FC_VPU_CARVEOUT_BASE, carveout.size(),
               uc.data(), 0xa2000000ull, uc.size()) == TB376FC_VPU_OK);

    const uint8_t h264Idr[] = {0, 0, 0, 1, 0x67, 0x4d, 0x40, 0x28, 0, 0, 0, 1, 0x65, 0x88, 0x84, 0x00};
    std::vector<uint8_t> outBuf(4u * 1024u * 1024u, 0u);

    /* Case A: 1920x1080 session -> PSC coded 1920x1088 + CROP_OFFSETS (0, 0, 0, 8) */
    Tb376fcVpuSessionConfig fhdCfg{
        TB376FC_VPU_CODEC_H264, 1920u, 1080u, TB376FC_VPU_COLOR_NV12_LINEAR, TB376FC_VPU_WORK_MODE_2STAGE, 0u
    };
    Tb376fcVpuSessionInfo sinfo{};
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 88u, &fhdCfg, &sinfo) == TB376FC_VPU_OK);
    assert(hw.lastCropWord0 == 0u && hw.lastCropWord1 == 0u);
    hw.injectPscOnDecode = true;
    hw.pscInjectWidth = 1920u;
    hw.pscInjectHeight = 1088u;
    hw.pscInjectCrop = true;
    hw.pscCropLeft = 0u; hw.pscCropTop = 0u; hw.pscCropRight = 0u; hw.pscCropBottom = 8u;
    hw.emitBsDoneBeforeRaw = true;
    Tb376fcVpuDecodeResult res{};
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, sinfo.session_id, h264Idr, 0xa3000000ull, sizeof(h264Idr),
               outBuf.data(), 0xa4000000ull, static_cast<uint32_t>(outBuf.size()),
               1000ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME, &res) == TB376FC_VPU_OK);
    /* Coded dims stay 1920x1088 (uv_offset = 1920*1088 = 2,088,960), display dims are 1920x1080! */
    assert(ctrl.sessions[0].width == 1920u && ctrl.sessions[0].height == 1088u);
    assert(ctrl.sessions[0].display_width == 1920u && ctrl.sessions[0].display_height == 1080u);
    assert(ctrl.sessions[0].crop_left == 0u && ctrl.sessions[0].crop_top == 0u);
    assert(res.width == 1920u && res.height == 1080u);
    assert(res.y_stride == 1920u && res.uv_stride == 1920u && res.uv_offset == 2088960ull);

    /* Case B: Non-zero left/top/right/bottom crop (16, 8, 16, 8) -> 1888x1072 + shifted UV offset */
    hw.injectPscOnDecode = true;
    hw.pscInjectWidth = 1920u;
    hw.pscInjectHeight = 1088u;
    hw.pscInjectCrop = true;
    hw.pscCropLeft = 16u; hw.pscCropTop = 8u; hw.pscCropRight = 16u; hw.pscCropBottom = 8u;
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, sinfo.session_id, h264Idr, 0xa3000000ull, sizeof(h264Idr),
               outBuf.data(), 0xa4000000ull, static_cast<uint32_t>(outBuf.size()),
               2000ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME, &res) == TB376FC_VPU_OK);
    assert(ctrl.sessions[0].display_width == 1888u && ctrl.sessions[0].display_height == 1072u);
    assert(ctrl.sessions[0].crop_left == 16u && ctrl.sessions[0].crop_top == 8u);
    assert(res.width == 1888u && res.height == 1072u);
    assert(res.uv_offset == 2088960ull + 4ull * 1920ull + 16ull);
    assert(tb376fc_iris_vpu_ctrl_drain_destroy_session(&ctrl, sinfo.session_id) == TB376FC_VPU_OK);

    /* Case C: 1920x1080 session -> PSC coded 1920x1088 WITHOUT CROP_OFFSETS preserves 1920x1080 display */
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 89u, &fhdCfg, &sinfo) == TB376FC_VPU_OK);
    hw.injectPscOnDecode = true;
    hw.pscInjectWidth = 1920u;
    hw.pscInjectHeight = 1088u;
    hw.pscInjectCrop = false;
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, sinfo.session_id, h264Idr, 0xa3000000ull, sizeof(h264Idr),
               outBuf.data(), 0xa4000000ull, static_cast<uint32_t>(outBuf.size()),
               3000ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME, &res) == TB376FC_VPU_OK);
    assert(res.width == 1920u && res.height == 1080u && res.uv_offset == 2088960ull);

    /* Case D: True resolution change (1920x1088 -> 1280x720 without crop) updates display cleanly */
    hw.injectPscOnDecode = true;
    hw.pscInjectWidth = 1280u;
    hw.pscInjectHeight = 720u;
    hw.pscInjectCrop = false;
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, sinfo.session_id, h264Idr, 0xa3000000ull, sizeof(h264Idr),
               outBuf.data(), 0xa4000000ull, static_cast<uint32_t>(outBuf.size()),
               4000ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME, &res) == TB376FC_VPU_OK);
    assert(res.width == 1280u && res.height == 720u);

    assert(tb376fc_iris_vpu_ctrl_drain_destroy_session(&ctrl, sinfo.session_id) == TB376FC_VPU_OK);
    assert(scMgr.live == 0u && dpbMgr.live == 0u);
    assert(tb376fc_iris_vpu_ctrl_shutdown(&ctrl) == TB376FC_VPU_OK);
    tb376fc_iris_vpu_ctrl_set_scratch_ops(nullptr);
    tb376fc_iris_vpu_ctrl_set_dpb_ops(nullptr);
}

/* Suite 15: Streaming B-frame DPB buffering (0-byte OK without STOP) & HFI_CMD_DRAIN tail pop */
static void testSuite15StreamingBFramePipelineAndDrain() {
    std::vector<uint8_t> fw(8192u, 0u);
    auto wr16 = [&](size_t off, uint16_t v) {
        fw[off] = static_cast<uint8_t>(v & 0xffu);
        fw[off + 1u] = static_cast<uint8_t>((v >> 8u) & 0xffu);
    };
    auto wr32 = [&](size_t off, uint32_t v) {
        for (size_t i = 0u; i < 4u; ++i) fw[off + i] = static_cast<uint8_t>((v >> (i * 8u)) & 0xffu);
    };
    fw[0] = 0x7fu; fw[1] = 'E'; fw[2] = 'L'; fw[3] = 'F';
    fw[4] = 1u; fw[5] = 1u; fw[6] = 1u;
    wr16(16u, 2u); wr16(18u, 40u); wr32(20u, 1u); wr32(24u, 0x00100000u);
    wr32(28u, 52u); wr16(40u, 52u); wr16(42u, 32u); wr16(44u, 2u);
    wr32(52u + 4u, 0x1000u); wr32(52u + 8u, 0x000ff000u); wr32(52u + 12u, 0x000ff000u);
    wr32(52u + 16u, 0x100u); wr32(52u + 20u, 0x100u); wr32(52u + 24u, 0x02000000u); wr32(52u + 28u, 0x1000u);
    const size_t ph1 = 84u;
    wr32(ph1 + 0u, 1u); wr32(ph1 + 4u, 0x1100u); wr32(ph1 + 8u, 0x00100000u); wr32(ph1 + 12u, 0x00100000u);
    wr32(ph1 + 16u, 0x400u); wr32(ph1 + 20u, 0x1000u); wr32(ph1 + 24u, 5u); wr32(ph1 + 28u, 0x1000u);

    FakeVpuHw hw;
    hw.bframeReorderMode = true;
    hw.bframeHoldDepth = 2u; /* Hold first 2 frames in HW DPB, then emit in ascending PTS display order */

    Tb376fcVpuMmioOps mmio{};
    mmio.ctx = &hw;
    mmio.read32 = simRead32;
    mmio.write32 = simWrite32;
    mmio.smmu_hw_map = simSmmuHwMap;
    mmio.smmu_hw_unmap = simSmmuHwUnmap;
    mmio.allow_writes = true;

    Tb376fcVpuSmcOps smc{};
    smc.ctx = &hw;
    smc.pas_is_supported = simPasSup;
    smc.pas_init_image = simPasInit;
    smc.pas_mem_setup = simPasMem;
    smc.pas_auth_and_reset = simPasAuth;
    smc.pas_shutdown = simPasShut;
    smc.mem_protect_video_var = simMemProtectVideoVar;
    smc.allow_mutating = true;

    Tb376fcVpuController ctrl{};
    assert(tb376fc_iris_vpu_ctrl_init(&ctrl, TB376FC_VPU_BOOT_ACTIVE, &mmio, &smc) == TB376FC_VPU_OK);
    std::vector<uint8_t> meta(65536u, 0u);
    std::vector<uint8_t> carve(TB376FC_VPU_CARVEOUT_SIZE, 0u);
    std::vector<uint8_t> uc(256u * 1024u, 0u);
    hw.simRings = &ctrl.rings;
    hw.simMmio = &ctrl.mmio;
    assert(tb376fc_iris_vpu_ctrl_boot_fw(
               &ctrl, fw.data(), fw.size(),
               meta.data(), 0xa0000000ull, meta.size(),
               carve.data(), TB376FC_VPU_CARVEOUT_BASE, carve.size(),
               uc.data(), 0xa2000000ull, uc.size()) == TB376FC_VPU_OK);

    Tb376fcVpuSessionConfig cfg{};
    cfg.codec = TB376FC_VPU_CODEC_H264;
    cfg.width = 1280u;
    cfg.height = 720u;
    cfg.color_format = TB376FC_VPU_COLOR_NV12_LINEAR;
    Tb376fcVpuSessionInfo sinfo{};
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 1u, &cfg, &sinfo) == TB376FC_VPU_OK);

    const uint8_t au[] = {0, 0, 0, 1, 0x67, 0x64, 0x00, 0x1f, 0, 0, 0, 1, 0x65, 0x88, 0x84, 0x00};
    std::vector<uint8_t> outBuf(2u * 1024u * 1024u, 0u);

    /* Decode order: I(0), P(300), B(100), B(200) -> first 2 buffer cleanly (0 B, no STOP!), next 2 emit 0, 100 */
    const uint64_t inPts[4] = {0ull, 300ull, 100ull, 200ull};
    std::vector<uint64_t> emittedPts;
    for (uint32_t i = 0u; i < 4u; ++i) {
        Tb376fcVpuDecodeResult res{};
        assert(tb376fc_iris_vpu_ctrl_decode_frame(
                   &ctrl, sinfo.session_id, au, 0xa3000000ull, sizeof(au),
                   outBuf.data(), 0xa4000000ull, static_cast<uint32_t>(outBuf.size()),
                   inPts[i], 0u, &res) == TB376FC_VPU_OK);
        if (i < 2u) {
            assert(res.bytes_written == 0ull);
            assert(ctrl.sessions[0].raw_inflight);
        } else {
            assert(res.bytes_written > 0ull);
            assert(!ctrl.sessions[0].raw_inflight);
            emittedPts.push_back(res.pts_ns);
        }
    }
    assert(hw.stopRawCmds == 0u && hw.stopBsCmds == 0u);
    /* Persistent RAW queued only 2 times across 4 frames (Frame 0, skipped on Frame 1 & 2, re-queued on Frame 3) */
    assert(hw.rawBufQueuedCount == 2u);
    assert(emittedPts.size() == 2u && emittedPts[0] == 0ull && emittedPts[1] == 100ull);

    /* Drain remaining 2 DPB frames via tb376fc_iris_vpu_ctrl_drain_frame() -> 200, 300, then 0B WIRE_EOS */
    for (uint32_t d = 0u; d < 2u; ++d) {
        Tb376fcVpuDecodeResult dr{};
        assert(tb376fc_iris_vpu_ctrl_drain_frame(
                   &ctrl, sinfo.session_id, outBuf.data(), 0xa4000000ull,
                   static_cast<uint32_t>(outBuf.size()), &dr) == TB376FC_VPU_OK);
        assert(dr.bytes_written > 0ull);
        emittedPts.push_back(dr.pts_ns);
    }
    Tb376fcVpuDecodeResult eosDr{};
    assert(tb376fc_iris_vpu_ctrl_drain_frame(
               &ctrl, sinfo.session_id, outBuf.data(), 0xa4000000ull,
               static_cast<uint32_t>(outBuf.size()), &eosDr) == TB376FC_VPU_OK);
    assert(eosDr.bytes_written == 0ull && (eosDr.flags & TB376FC_VPU_HFI_BUF_FLAG_WIRE_EOS) != 0u);
    assert(hw.drainCmds == 1u);
    assert(emittedPts.size() == 4u &&
           emittedPts[0] == 0ull && emittedPts[1] == 100ull &&
           emittedPts[2] == 200ull && emittedPts[3] == 300ull);

    assert(tb376fc_iris_vpu_ctrl_drain_destroy_session(&ctrl, sinfo.session_id) == TB376FC_VPU_OK);
    assert(tb376fc_iris_vpu_ctrl_shutdown(&ctrl) == TB376FC_VPU_OK);
    /* 1 UC + 1 persistent RAW + 4 NAL = 6 maps; 4 NAL + 1 RAW = 5 unmaps (0 leaks) */
    assert(hw.smmuMapCalls == 6u && hw.smmuUnmapCalls == 5u);
}

/* Suite 16: HFI_PROP_DECODE_ORDER_OUTPUT=1, split-PSC single-RESUME + 18-slot DPB growth,
 * and preserved last_rsp_* + Q2 DBGQ across rc=-21 error teardown. */
static void testSuite16DecodeOrderSplitPscAndErrorDiagnostics() {
    std::vector<uint8_t> fw(8192u, 0u);
    auto wr16 = [&](size_t off, uint16_t v) {
        fw[off] = static_cast<uint8_t>(v & 0xffu);
        fw[off + 1u] = static_cast<uint8_t>((v >> 8u) & 0xffu);
    };
    auto wr32 = [&](size_t off, uint32_t v) {
        for (size_t i = 0u; i < 4u; ++i) fw[off + i] = static_cast<uint8_t>((v >> (i * 8u)) & 0xffu);
    };
    fw[0] = 0x7fu; fw[1] = 'E'; fw[2] = 'L'; fw[3] = 'F';
    fw[4] = 1u; fw[5] = 1u; fw[6] = 1u;
    wr16(16u, 2u); wr16(18u, 40u); wr32(20u, 1u); wr32(24u, 0x00100000u);
    wr32(28u, 52u); wr16(40u, 52u); wr16(42u, 32u); wr16(44u, 2u);
    wr32(52u + 4u, 0x1000u); wr32(52u + 8u, 0x000ff000u); wr32(52u + 12u, 0x000ff000u);
    wr32(52u + 16u, 0x100u); wr32(52u + 20u, 0x100u); wr32(52u + 24u, 0x02000000u); wr32(52u + 28u, 0x1000u);
    const size_t ph1 = 84u;
    wr32(ph1 + 0u, 1u); wr32(ph1 + 4u, 0x1100u); wr32(ph1 + 8u, 0x00100000u); wr32(ph1 + 12u, 0x00100000u);
    wr32(ph1 + 16u, 0x400u); wr32(ph1 + 20u, 0x1000u); wr32(ph1 + 24u, 5u); wr32(ph1 + 28u, 0x1000u);

    struct SplitScratchMgr {
        uint32_t live = 0u;
        uint64_t nextIova = UINT64_C(0x3c000000);
        static int acquireFn(void *raw, uint32_t, uint32_t bytes, uint64_t *outIova) {
            auto *m = static_cast<SplitScratchMgr *>(raw);
            m->live += 1u;
            *outIova = m->nextIova;
            m->nextIova += (static_cast<uint64_t>(bytes) + UINT64_C(0xfffff)) & ~UINT64_C(0xfffff);
            return TB376FC_VPU_OK;
        }
        static void releaseFn(void *raw, uint32_t) {
            auto *m = static_cast<SplitScratchMgr *>(raw);
            if (m && m->live > 0u) m->live -= 1u;
        }
    };
    struct SplitDpbMgr {
        uint32_t liveSlots = 0u;
        uint64_t nextIova = UINT64_C(0x56000000);
        static int acquireFn(void *raw, uint32_t, uint32_t cnt, uint32_t bytes, Tb376fcVpuDpbSlot *out) {
            auto *m = static_cast<SplitDpbMgr *>(raw);
            if (cnt == 0u || cnt > TB376FC_VPU_DPB_MAX_SLOTS) return TB376FC_VPU_ERR_ARG;
            m->liveSlots += cnt;
            for (uint32_t d = 0u; d < cnt; ++d) {
                out[d].iova = m->nextIova;
                out[d].bytes = bytes;
                out[d].reserved = 0u;
                m->nextIova += (static_cast<uint64_t>(bytes) + 0xffffull) & ~0xffffull;
            }
            return TB376FC_VPU_OK;
        }
        static void releaseFn(void *raw, uint32_t) { static_cast<SplitDpbMgr *>(raw)->liveSlots = 0u; }
    };

    FakeVpuHw hw;
    hw.injectPscOnDecode = false;
    Tb376fcVpuMmioOps mmio{};
    mmio.ctx = &hw; mmio.read32 = simRead32; mmio.write32 = simWrite32; mmio.allow_writes = true;
    mmio.smmu_hw_map = simSmmuHwMap; mmio.smmu_hw_unmap = simSmmuHwUnmap;
    Tb376fcVpuSmcOps smc{};
    smc.ctx = &hw; smc.pas_is_supported = simPasSup; smc.pas_init_image = simPasInit;
    smc.pas_mem_setup = simPasMem; smc.pas_auth_and_reset = simPasAuth; smc.pas_shutdown = simPasShut;
    smc.mem_protect_video_var = simMemProtectVideoVar; smc.allow_mutating = true;

    SplitScratchMgr scMgr;
    SplitDpbMgr dpbMgr;
    Tb376fcVpuScratchOps scOps = {&scMgr, &SplitScratchMgr::acquireFn, &SplitScratchMgr::releaseFn};
    Tb376fcVpuDpbOps dpbOps = {&dpbMgr, &SplitDpbMgr::acquireFn, &SplitDpbMgr::releaseFn, nullptr};
    tb376fc_iris_vpu_ctrl_set_scratch_ops(&scOps);
    tb376fc_iris_vpu_ctrl_set_dpb_ops(&dpbOps);

    Tb376fcVpuController ctrl{};
    assert(tb376fc_iris_vpu_ctrl_init(&ctrl, TB376FC_VPU_BOOT_ACTIVE, &mmio, &smc) == TB376FC_VPU_OK);
    std::vector<uint8_t> meta(65536u, 0u);
    std::vector<uint8_t> carve(TB376FC_VPU_CARVEOUT_SIZE, 0u);
    std::vector<uint8_t> uc(TB376FC_VPU_HFI_UC_REGION_BYTES, 0u);
    hw.simRings = &ctrl.rings;
    hw.simMmio = &ctrl.mmio;
    assert(tb376fc_iris_vpu_ctrl_boot_fw(
               &ctrl, fw.data(), fw.size(),
               meta.data(), 0xa0000000ull, meta.size(),
               carve.data(), TB376FC_VPU_CARVEOUT_BASE, carve.size(),
               uc.data(), 0xa2000000ull, uc.size()) == TB376FC_VPU_OK);

    Tb376fcVpuSessionConfig cfg{
        TB376FC_VPU_CODEC_H264, 1280u, 720u, TB376FC_VPU_COLOR_NV12_LINEAR, TB376FC_VPU_WORK_MODE_2STAGE, 0u
    };
    Tb376fcVpuSessionInfo sinfo{};
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 11u, &cfg, &sinfo) == TB376FC_VPU_OK);
    assert(hw.seenDecodeOrderProp && hw.lastDecodeOrderVal == 1u);
    assert(hw.lastComvCount == 18u && ctrl.sessions[0].comv_count == 18u);

    const uint8_t au[] = {0, 0, 0, 1, 0x67, 0x64, 0x00, 0x1f, 0, 0, 0, 1, 0x65, 0x88, 0x84, 0x00};
    std::vector<uint8_t> outBuf(4u * 1024u * 1024u, 0u);

    /* Case A: Split-message PSC (props in msg1, 0x0100000c in msg2, 0x06000006 in msg3) grows DPB to 18
     * slots (<= TB376FC_VPU_DPB_MAX_SLOTS=20) and sends HFI_CMD_RESUME ONCE (2 port packets, NOT 4!). */
    hw.resumeCmds = 0u;
    hw.pscInjectWidth = 1280u;
    hw.pscInjectHeight = 720u;
    hw.pscInjectMinOutBufs = 18u;
    hw.injectSplitPscDuplicate = true;
    Tb376fcVpuDecodeResult res{};
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, sinfo.session_id, au, 0xa3000000ull, sizeof(au),
               outBuf.data(), 0xa4000000ull, static_cast<uint32_t>(outBuf.size()),
               1000ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME, &res) == TB376FC_VPU_OK);
    assert(res.psc_changed == 1u && res.bytes_written > 0ull);
    assert(ctrl.sessions[0].dpb_slot_count == 18u && dpbMgr.liveSlots == 18u);
    assert(hw.resumeCmds == 2u); /* Exactly 1 PORT_BITSTREAM + 1 PORT_RAW RESUME */

    /* Case B: Firmware session error (rc=-21) preserves last_rsp_* AND leaves Q2 DBGQ unread across STOP! */
    hw.injectSessionErrWithDbgq = true;
    Tb376fcVpuDecodeResult errRes{};
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, sinfo.session_id, au, 0xa3000000ull, sizeof(au),
               outBuf.data(), 0xa4000000ull, static_cast<uint32_t>(outBuf.size()),
               2000ull, 0u, &errRes) == TB376FC_VPU_ERR_HW_ERROR);
    assert(ctrl.last_rsp_type == TB376FC_VPU_HFI_ERR_SESSION_INVALID);
    assert(ctrl.last_rsp_port == TB376FC_VPU_HFI_PORT_RAW);
    assert(ctrl.last_rsp_err == TB376FC_VPU_HFI_ERR_SESSION_INVALID);
    assert((ctrl.last_rsp_flags & TB376FC_VPU_HFI_FLAG_FW_SESS_ERR) != 0u);
    uint8_t dbgOut[256]{};
    uint32_t dbgGot = 0u;
    assert(tb376fc_iris_vpu_hfi_queue_pop(
               &ctrl.rings, TB376FC_VPU_HFI_QID_DBGQ, dbgOut, sizeof(dbgOut), &dbgGot, &ctrl.mmio) == TB376FC_VPU_OK);
    assert(dbgGot > 64u && std::strstr(reinterpret_cast<const char *>(dbgOut + 64u), "Resume error") != nullptr);

    assert(tb376fc_iris_vpu_ctrl_drain_destroy_session(&ctrl, sinfo.session_id) == TB376FC_VPU_OK);
    assert(scMgr.live == 0u && dpbMgr.liveSlots == 0u);
    assert(tb376fc_iris_vpu_ctrl_shutdown(&ctrl) == TB376FC_VPU_OK);
    tb376fc_iris_vpu_ctrl_set_scratch_ops(nullptr);
    tb376fc_iris_vpu_ctrl_set_dpb_ops(nullptr);
}

/* Suite 17: Concurrent HFI MSGQ isolation, teardown preservation, drain_frame EOF/has_drain_done
 * reconciliation, and otherClientLive quiesce guard. */
static void testSuite17ConcurrentMsgqIsolationDrainEofAndQuiesceGuard() {
    std::vector<uint8_t> fw(8192u, 0u);
    auto wr16 = [&](size_t off, uint16_t v) {
        fw[off] = static_cast<uint8_t>(v & 0xffu);
        fw[off + 1u] = static_cast<uint8_t>((v >> 8u) & 0xffu);
    };
    auto wr32 = [&](size_t off, uint32_t v) {
        for (size_t i = 0u; i < 4u; ++i) fw[off + i] = static_cast<uint8_t>((v >> (i * 8u)) & 0xffu);
    };
    fw[0] = 0x7fu; fw[1] = 'E'; fw[2] = 'L'; fw[3] = 'F';
    fw[4] = 1u; fw[5] = 1u; fw[6] = 1u;
    wr16(16u, 2u); wr16(18u, 40u); wr32(20u, 1u); wr32(24u, 0x00100000u);
    wr32(28u, 52u); wr16(40u, 52u); wr16(42u, 32u); wr16(44u, 2u);
    wr32(52u + 4u, 0x1000u); wr32(52u + 8u, 0x000ff000u); wr32(52u + 12u, 0x000ff000u);
    wr32(52u + 16u, 0x100u); wr32(52u + 20u, 0x100u); wr32(52u + 24u, 0x02000000u); wr32(52u + 28u, 0x1000u);
    const size_t ph1 = 84u;
    wr32(ph1 + 0u, 1u); wr32(ph1 + 4u, 0x1100u); wr32(ph1 + 8u, 0x00100000u); wr32(ph1 + 12u, 0x00100000u);
    wr32(ph1 + 16u, 0x400u); wr32(ph1 + 20u, 0x1000u); wr32(ph1 + 24u, 5u); wr32(ph1 + 28u, 0x1000u);

    struct IsoScratchMgr {
        uint32_t live = 0u;
        uint64_t nextIova = UINT64_C(0x3d000000);
        static int acquireFn(void *raw, uint32_t, uint32_t bytes, uint64_t *outIova) {
            auto *m = static_cast<IsoScratchMgr *>(raw);
            m->live += 1u;
            *outIova = m->nextIova;
            m->nextIova += (static_cast<uint64_t>(bytes) + UINT64_C(0xfffff)) & ~UINT64_C(0xfffff);
            return TB376FC_VPU_OK;
        }
        static void releaseFn(void *raw, uint32_t) {
            auto *m = static_cast<IsoScratchMgr *>(raw);
            if (m && m->live > 0u) m->live -= 1u;
        }
    };
    struct IsoDpbMgr {
        uint32_t liveSessions = 0u;
        uint64_t nextIova = UINT64_C(0x58000000);
        static int acquireFn(void *raw, uint32_t, uint32_t cnt, uint32_t bytes, Tb376fcVpuDpbSlot *out) {
            auto *m = static_cast<IsoDpbMgr *>(raw);
            m->liveSessions += 1u;
            for (uint32_t d = 0u; d < cnt; ++d) {
                out[d].iova = m->nextIova;
                out[d].bytes = bytes;
                out[d].reserved = 0u;
                m->nextIova += (static_cast<uint64_t>(bytes) + 0xffffull) & ~0xffffull;
            }
            return TB376FC_VPU_OK;
        }
        static void releaseFn(void *raw, uint32_t) {
            auto *m = static_cast<IsoDpbMgr *>(raw);
            if (m && m->liveSessions > 0u) m->liveSessions -= 1u;
        }
    };

    FakeVpuHw hw;
    hw.injectPscOnDecode = false;
    Tb376fcVpuMmioOps mmio{};
    mmio.ctx = &hw; mmio.read32 = simRead32; mmio.write32 = simWrite32; mmio.allow_writes = true;
    mmio.smmu_hw_map = simSmmuHwMap; mmio.smmu_hw_unmap = simSmmuHwUnmap;
    Tb376fcVpuSmcOps smc{};
    smc.ctx = &hw; smc.pas_is_supported = simPasSup; smc.pas_init_image = simPasInit;
    smc.pas_mem_setup = simPasMem; smc.pas_auth_and_reset = simPasAuth; smc.pas_shutdown = simPasShut;
    smc.mem_protect_video_var = simMemProtectVideoVar; smc.allow_mutating = true;

    IsoScratchMgr scMgr;
    IsoDpbMgr dpbMgr;
    Tb376fcVpuScratchOps scOps = {&scMgr, &IsoScratchMgr::acquireFn, &IsoScratchMgr::releaseFn};
    Tb376fcVpuDpbOps dpbOps = {&dpbMgr, &IsoDpbMgr::acquireFn, &IsoDpbMgr::releaseFn, nullptr};
    tb376fc_iris_vpu_ctrl_set_scratch_ops(&scOps);
    tb376fc_iris_vpu_ctrl_set_dpb_ops(&dpbOps);

    Tb376fcVpuController ctrl{};
    assert(tb376fc_iris_vpu_ctrl_init(&ctrl, TB376FC_VPU_BOOT_ACTIVE, &mmio, &smc) == TB376FC_VPU_OK);
    std::vector<uint8_t> meta(65536u, 0u);
    std::vector<uint8_t> carve(TB376FC_VPU_CARVEOUT_SIZE, 0u);
    std::vector<uint8_t> uc(256u * 1024u, 0u);
    hw.simRings = &ctrl.rings;
    hw.simMmio = &ctrl.mmio;
    assert(tb376fc_iris_vpu_ctrl_boot_fw(
               &ctrl, fw.data(), fw.size(),
               meta.data(), 0xa0000000ull, meta.size(),
               carve.data(), TB376FC_VPU_CARVEOUT_BASE, carve.size(),
               uc.data(), 0xa2000000ull, uc.size()) == TB376FC_VPU_OK);

    auto pushRawMsg = [&](uint32_t sid, uint32_t dataBytes, uint64_t pts, uint32_t flags) {
        uint8_t pkt[256];
        Tb376fcVpuHfiBuffer b{};
        b.type = TB376FC_VPU_HFI_BUF_RAW;
        b.data_size = dataBytes;
        b.timestamp = pts;
        b.flags = flags;
        assert(tb376fc_iris_vpu_hfi_build_buffer(
                   pkt, sizeof(pkt), sid, hw.simRespSeq++, hw.simRespSeq++,
                   TB376FC_VPU_HFI_PORT_RAW, &b) == TB376FC_VPU_OK);
        auto *h = reinterpret_cast<Tb376fcVpuHfiHeader *>(pkt);
        assert(tb376fc_iris_vpu_hfi_queue_push(
                   &ctrl.rings, TB376FC_VPU_HFI_QID_MSGQ, pkt, h->size, nullptr) == TB376FC_VPU_OK);
    };
    auto pushBsDoneMsg = [&](uint32_t sid, uint64_t pts) {
        uint8_t pkt[256];
        Tb376fcVpuHfiBuffer b{};
        b.type = TB376FC_VPU_HFI_BUF_BITSTREAM;
        b.data_size = 16u;
        b.timestamp = pts;
        assert(tb376fc_iris_vpu_hfi_build_buffer(
                   pkt, sizeof(pkt), sid, hw.simRespSeq++, hw.simRespSeq++,
                   TB376FC_VPU_HFI_PORT_BITSTREAM, &b) == TB376FC_VPU_OK);
        auto *h = reinterpret_cast<Tb376fcVpuHfiHeader *>(pkt);
        assert(tb376fc_iris_vpu_hfi_queue_push(
                   &ctrl.rings, TB376FC_VPU_HFI_QID_MSGQ, pkt, h->size, nullptr) == TB376FC_VPU_OK);
    };
    auto pushCmdAckMsg = [&](uint32_t sid, uint32_t cmdType, uint32_t port) {
        uint8_t pkt[256];
        assert(tb376fc_iris_vpu_hfi_hdr_init(pkt, sizeof(pkt), sid, hw.simRespSeq++) == TB376FC_VPU_OK);
        assert(tb376fc_iris_vpu_hfi_pkt_append(
                   pkt, sizeof(pkt), cmdType, TB376FC_VPU_HFI_FLAG_FW_SUCCESS,
                   TB376FC_VPU_HFI_PAYLOAD_NONE, port, hw.simRespSeq++, nullptr, 0u) == TB376FC_VPU_OK);
        auto *h = reinterpret_cast<Tb376fcVpuHfiHeader *>(pkt);
        assert(tb376fc_iris_vpu_hfi_queue_push(
                   &ctrl.rings, TB376FC_VPU_HFI_QID_MSGQ, pkt, h->size, nullptr) == TB376FC_VPU_OK);
    };

    const uint8_t au[] = {0, 0, 0, 1, 0x67, 0x64, 0x00, 0x1f, 0, 0, 0, 1, 0x65, 0x88, 0x84, 0x00};
    std::vector<uint8_t> outBuf1(2u * 1024u * 1024u, 0u);
    std::vector<uint8_t> outBuf2(2u * 1024u * 1024u, 0u);

    Tb376fcVpuSessionConfig cfg{
        TB376FC_VPU_CODEC_H264, 1280u, 720u, TB376FC_VPU_COLOR_NV12_LINEAR, TB376FC_VPU_WORK_MODE_2STAGE, 0u
    };
    Tb376fcVpuSessionInfo s1{}, s2{};
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 101u, &cfg, &s1) == TB376FC_VPU_OK);
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 102u, &cfg, &s2) == TB376FC_VPU_OK);

    /* 1. Interleaved MSGQ packets across Session 1 & Session 2 + Session 1 teardown isolation:
     *    Push Session 2's RAW(7777) + BS_DONE ahead of Session 1's RAW(1111) + BS_DONE. */
    hw.dropDecodeReply = true;
    pushRawMsg(s2.session_id, 1382400u, 7777ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME);
    pushBsDoneMsg(s2.session_id, 7777ull);
    pushRawMsg(s1.session_id, 1382400u, 1111ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME);
    pushBsDoneMsg(s1.session_id, 1111ull);

    Tb376fcVpuDecodeResult r1{};
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, s1.session_id, au, 0xa3000000ull, sizeof(au),
               outBuf1.data(), 0xa4000000ull, static_cast<uint32_t>(outBuf1.size()),
               1111ull, 0u, &r1) == TB376FC_VPU_OK);
    assert(r1.pts_ns == 1111ull && r1.bytes_written == 1382400u);

    /* Push another Session 2 RAW(8888) + BS_DONE into MSGQ BEFORE destroying Session 1:
     * Session 1 teardown (STOP/CLOSE ACKs + trailing MSGQ drain) MUST NOT discard Session 2's packets! */
    pushRawMsg(s2.session_id, 1382400u, 8888ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME);
    pushBsDoneMsg(s2.session_id, 8888ull);
    assert(tb376fc_iris_vpu_ctrl_drain_destroy_session(&ctrl, s1.session_id) == TB376FC_VPU_OK);

    /* Open Session 3 while Session 2's packets are parked + push a 3rd packet for Session 2 in HW MSGQ:
     * Session 3 create_session() (pollMsgQueue + drainAsyncErrors) MUST preserve Session 2's packets! */
    pushRawMsg(s2.session_id, 1382400u, 9999ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME);
    pushBsDoneMsg(s2.session_id, 9999ull);
    Tb376fcVpuSessionInfo s3{};
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 103u, &cfg, &s3) == TB376FC_VPU_OK);

    /* Session 2 MUST still retrieve ALL 3 parked frames (7777, 8888, 9999) in exact FIFO order! */
    const uint64_t expectedS2Pts[3] = {7777ull, 8888ull, 9999ull};
    for (uint32_t k = 0u; k < 3u; ++k) {
        Tb376fcVpuDecodeResult r2{};
        assert(tb376fc_iris_vpu_ctrl_decode_frame(
                   &ctrl, s2.session_id, au, 0xa3100000ull, sizeof(au),
                   outBuf2.data(), 0xa5000000ull, static_cast<uint32_t>(outBuf2.size()),
                   expectedS2Pts[k], 0u, &r2) == TB376FC_VPU_OK);
        assert(r2.pts_ns == expectedS2Pts[k] && r2.bytes_written == 1382400u);
    }
    hw.dropDecodeReply = false;
    assert(tb376fc_iris_vpu_ctrl_drain_destroy_session(&ctrl, s3.session_id) == TB376FC_VPU_OK);

    /* 2a. drain_frame(): terminal output carrying data_size > 0 + WIRE_EOS clears drain_active
     *     and marks drain_eos_seen so the next drain_frame() returns clean 0B EOF without queuing
     *     a stray RAW buffer or timing out! */
    pushRawMsg(
        s2.session_id, 1382400u, 4200ull,
        TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME | TB376FC_VPU_HFI_BUF_FLAG_WIRE_EOS);
    Tb376fcVpuDecodeResult dr1{};
    assert(tb376fc_iris_vpu_ctrl_drain_frame(
               &ctrl, s2.session_id, outBuf2.data(), 0xa5000000ull,
               static_cast<uint32_t>(outBuf2.size()), &dr1) == TB376FC_VPU_OK);
    assert(dr1.bytes_written == 1382400u && dr1.pts_ns == 4200ull);
    assert((dr1.flags & TB376FC_VPU_HFI_BUF_FLAG_WIRE_EOS) != 0u);
    int s2Idx = -1;
    for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
        if (ctrl.sessions[i].active && ctrl.sessions[i].session_id == s2.session_id) s2Idx = static_cast<int>(i);
    }
    assert(s2Idx >= 0);
    assert(!ctrl.sessions[s2Idx].drain_active && ctrl.sessions[s2Idx].drain_eos_seen && !ctrl.sessions[s2Idx].raw_inflight);
    const uint32_t rawQueuedBefore = hw.rawBufQueuedCount;
    const uint32_t stopRawBefore = hw.stopRawCmds;
    Tb376fcVpuDecodeResult dr2{};
    assert(tb376fc_iris_vpu_ctrl_drain_frame(
               &ctrl, s2.session_id, outBuf2.data(), 0xa5000000ull,
               static_cast<uint32_t>(outBuf2.size()), &dr2) == TB376FC_VPU_OK);
    assert(dr2.bytes_written == 0ull && (dr2.flags & TB376FC_VPU_HFI_BUF_FLAG_WIRE_EOS) != 0u);
    assert(hw.rawBufQueuedCount == rawQueuedBefore);
    assert(hw.stopRawCmds == stopRawBefore && ctrl.sessions[s2Idx].started);
    assert(tb376fc_iris_vpu_ctrl_drain_destroy_session(&ctrl, s2.session_id) == TB376FC_VPU_OK);

    /* 2b. drain_frame(): terminal output carrying data_size > 0 + FW_LAST behaves identically */
    Tb376fcVpuSessionInfo s4{};
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 104u, &cfg, &s4) == TB376FC_VPU_OK);
    pushRawMsg(
        s4.session_id, 1382400u, 4300ull,
        TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME | TB376FC_VPU_HFI_BUF_FLAG_FW_LAST);
    Tb376fcVpuDecodeResult drFw{};
    assert(tb376fc_iris_vpu_ctrl_drain_frame(
               &ctrl, s4.session_id, outBuf2.data(), 0xa5000000ull,
               static_cast<uint32_t>(outBuf2.size()), &drFw) == TB376FC_VPU_OK);
    assert(drFw.bytes_written == 1382400u && drFw.pts_ns == 4300ull);
    const uint32_t rawQueuedBeforeFw = hw.rawBufQueuedCount;
    Tb376fcVpuDecodeResult drFwEof{};
    assert(tb376fc_iris_vpu_ctrl_drain_frame(
               &ctrl, s4.session_id, outBuf2.data(), 0xa5000000ull,
               static_cast<uint32_t>(outBuf2.size()), &drFwEof) == TB376FC_VPU_OK);
    assert(drFwEof.bytes_written == 0ull && hw.rawBufQueuedCount == rawQueuedBeforeFw);
    assert(tb376fc_iris_vpu_ctrl_drain_destroy_session(&ctrl, s4.session_id) == TB376FC_VPU_OK);

    /* 2c. drain_frame(): HFI_INFO_DRAIN_LAST arriving while raw_inflight == true (with no RAW reply)
     *     cleanly reconciles raw_inflight = false without leaving an orphaned buffer! */
    Tb376fcVpuSessionInfo s5{};
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 105u, &cfg, &s5) == TB376FC_VPU_OK);
    Tb376fcVpuDecodeResult dr5{};
    assert(tb376fc_iris_vpu_ctrl_drain_frame(
               &ctrl, s5.session_id, outBuf2.data(), 0xa5000000ull,
               static_cast<uint32_t>(outBuf2.size()), &dr5) == TB376FC_VPU_OK);
    assert(dr5.bytes_written == 0ull && (dr5.flags & TB376FC_VPU_HFI_BUF_FLAG_WIRE_EOS) != 0u);
    int s5Idx = -1;
    for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
        if (ctrl.sessions[i].active && ctrl.sessions[i].session_id == s5.session_id) s5Idx = static_cast<int>(i);
    }
    assert(s5Idx >= 0 && !ctrl.sessions[s5Idx].raw_inflight && !ctrl.sessions[s5Idx].drain_active);
    assert(tb376fc_iris_vpu_ctrl_drain_destroy_session(&ctrl, s5.session_id) == TB376FC_VPU_OK);

    /* 2d. drain_frame(): HFI_CMD_DRAIN ACK arriving BEFORE accompanying RAW BUFFER_DONE while
     *     raw_inflight == true still captures the decoded frame instead of returning premature EOF! */
    Tb376fcVpuSessionInfo s6{};
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 106u, &cfg, &s6) == TB376FC_VPU_OK);
    pushCmdAckMsg(s6.session_id, TB376FC_VPU_HFI_CMD_DRAIN, TB376FC_VPU_HFI_PORT_BITSTREAM);
    pushRawMsg(
        s6.session_id, 1382400u, 5500ull,
        TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME | TB376FC_VPU_HFI_BUF_FLAG_WIRE_EOS);
    Tb376fcVpuDecodeResult dr6{};
    assert(tb376fc_iris_vpu_ctrl_drain_frame(
               &ctrl, s6.session_id, outBuf2.data(), 0xa5000000ull,
               static_cast<uint32_t>(outBuf2.size()), &dr6) == TB376FC_VPU_OK);
    assert(dr6.bytes_written == 1382400u && dr6.pts_ns == 5500ull);
    assert(tb376fc_iris_vpu_ctrl_drain_destroy_session(&ctrl, s6.session_id) == TB376FC_VPU_OK);

    /* 3. otherClientLive guard on DECODE_FRAME dma_quiesce_required:
     *    When client 201 times out with STOP ACK failure while client 202 is live,
     *    tb376fc_iris_vpu_ctrl_should_force_reset_on_quiesce() MUST return false so client 202
     *    keeps decoding undisturbed; once client 202 closes, force_reset is permitted! */
    Tb376fcVpuSessionInfo sA{}, sB{};
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 201u, &cfg, &sA) == TB376FC_VPU_OK);
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 202u, &cfg, &sB) == TB376FC_VPU_OK);

    hw.dropDecodeReply = true;
    hw.failStopAck = true;
    Tb376fcVpuDecodeResult failA{};
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, sA.session_id, au, 0xa3200000ull, sizeof(au),
               outBuf1.data(), 0xa4100000ull, static_cast<uint32_t>(outBuf1.size()),
               6000ull, 0u, &failA) == TB376FC_VPU_ERR_TIMEOUT);
    assert(ctrl.dma_quiesce_required);
    assert(!tb376fc_iris_vpu_ctrl_should_force_reset_on_quiesce(&ctrl, 201u));

    /* Client 202 continues decoding and closes cleanly without force_reset killing it */
    hw.dropDecodeReply = false;
    hw.failStopAck = false;
    Tb376fcVpuDecodeResult okB{};
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, sB.session_id, au, 0xa3300000ull, sizeof(au),
               outBuf2.data(), 0xa5100000ull, static_cast<uint32_t>(outBuf2.size()),
               6100ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME, &okB) == TB376FC_VPU_OK);
    assert(okB.bytes_written > 0ull);
    assert(tb376fc_iris_vpu_ctrl_drain_destroy_session(&ctrl, sB.session_id) == TB376FC_VPU_OK);

    /* Now no other client is live -> force_reset is permitted and reclaims everything cleanly */
    assert(tb376fc_iris_vpu_ctrl_should_force_reset_on_quiesce(&ctrl, 201u));
    assert(tb376fc_iris_vpu_ctrl_force_reset(&ctrl) == TB376FC_VPU_OK);
    assert(!ctrl.dma_quiesce_required && scMgr.live == 0u && dpbMgr.liveSessions == 0u);
    tb376fc_iris_vpu_ctrl_set_scratch_ops(nullptr);
    tb376fc_iris_vpu_ctrl_set_dpb_ops(nullptr);
}

/* Suite 18: Multi-session deferred force_reset() cleanup across all 3 exit orders
 * (without manually calling tb376fc_iris_vpu_ctrl_force_reset()). */
static void testSuite18MultiSessionDeferredForceResetOrders() {
    std::vector<uint8_t> fw(8192u, 0u);
    auto wr16 = [&](size_t off, uint16_t v) {
        fw[off] = static_cast<uint8_t>(v & 0xffu);
        fw[off + 1u] = static_cast<uint8_t>((v >> 8u) & 0xffu);
    };
    auto wr32 = [&](size_t off, uint32_t v) {
        for (size_t i = 0u; i < 4u; ++i) fw[off + i] = static_cast<uint8_t>((v >> (i * 8u)) & 0xffu);
    };
    fw[0] = 0x7fu; fw[1] = 'E'; fw[2] = 'L'; fw[3] = 'F';
    fw[4] = 1u; fw[5] = 1u; fw[6] = 1u;
    wr16(16u, 2u); wr16(18u, 40u); wr32(20u, 1u); wr32(24u, 0x00100000u);
    wr32(28u, 52u); wr16(40u, 52u); wr16(42u, 32u); wr16(44u, 2u);
    wr32(52u + 4u, 0x1000u); wr32(52u + 8u, 0x000ff000u); wr32(52u + 12u, 0x000ff000u);
    wr32(52u + 16u, 0x100u); wr32(52u + 20u, 0x100u); wr32(52u + 24u, 0x02000000u); wr32(52u + 28u, 0x1000u);
    const size_t ph1 = 84u;
    wr32(ph1 + 0u, 1u); wr32(ph1 + 4u, 0x1100u); wr32(ph1 + 8u, 0x00100000u); wr32(ph1 + 12u, 0x00100000u);
    wr32(ph1 + 16u, 0x400u); wr32(ph1 + 20u, 0x1000u); wr32(ph1 + 24u, 5u); wr32(ph1 + 28u, 0x1000u);

    struct DefScratchMgr {
        struct Entry { bool inUse = false; uint32_t sid = 0u; };
        Entry entries[TB376FC_VPU_MAX_SESSIONS]{};
        uint32_t live = 0u;
        uint64_t nextIova = UINT64_C(0x3e000000);
        static int acquireFn(void *raw, uint32_t sid, uint32_t bytes, uint64_t *outIova) {
            auto *m = static_cast<DefScratchMgr *>(raw);
            for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
                if (!m->entries[i].inUse) {
                    m->entries[i].inUse = true;
                    m->entries[i].sid = sid;
                    m->live += 1u;
                    *outIova = m->nextIova;
                    m->nextIova += (static_cast<uint64_t>(bytes) + UINT64_C(0xfffff)) & ~UINT64_C(0xfffff);
                    return TB376FC_VPU_OK;
                }
            }
            return TB376FC_VPU_ERR_NOMEM;
        }
        static void releaseFn(void *raw, uint32_t sid) {
            auto *m = static_cast<DefScratchMgr *>(raw);
            for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
                if (m->entries[i].inUse && m->entries[i].sid == sid) {
                    m->entries[i] = Entry{};
                    m->live -= 1u;
                }
            }
        }
    };
    struct DefDpbMgr {
        struct Pool { bool inUse = false; uint32_t sid = 0u; };
        Pool pools[TB376FC_VPU_MAX_SESSIONS * 2u]{};
        uint32_t live = 0u;
        uint64_t nextIova = UINT64_C(0x5a000000);
        static int acquireFn(void *raw, uint32_t sid, uint32_t cnt, uint32_t bytes, Tb376fcVpuDpbSlot *out) {
            auto *m = static_cast<DefDpbMgr *>(raw);
            for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS * 2u; ++i) {
                if (!m->pools[i].inUse) {
                    m->pools[i].inUse = true;
                    m->pools[i].sid = sid;
                    m->live += 1u;
                    for (uint32_t d = 0u; d < cnt; ++d) {
                        out[d].iova = m->nextIova;
                        out[d].bytes = bytes;
                        out[d].reserved = 0u;
                        m->nextIova += (static_cast<uint64_t>(bytes) + 0xffffull) & ~0xffffull;
                    }
                    return TB376FC_VPU_OK;
                }
            }
            return TB376FC_VPU_ERR_NOMEM;
        }
        static void releaseFn(void *raw, uint32_t sid) {
            auto *m = static_cast<DefDpbMgr *>(raw);
            for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS * 2u; ++i) {
                if (m->pools[i].inUse && m->pools[i].sid == sid) {
                    m->pools[i] = Pool{};
                    m->live -= 1u;
                }
            }
        }
    };

    FakeVpuHw hw;
    hw.injectPscOnDecode = false;
    Tb376fcVpuMmioOps mmio{};
    mmio.ctx = &hw; mmio.read32 = simRead32; mmio.write32 = simWrite32; mmio.allow_writes = true;
    mmio.smmu_hw_map = simSmmuHwMap; mmio.smmu_hw_unmap = simSmmuHwUnmap;
    Tb376fcVpuSmcOps smc{};
    smc.ctx = &hw; smc.pas_is_supported = simPasSup; smc.pas_init_image = simPasInit;
    smc.pas_mem_setup = simPasMem; smc.pas_auth_and_reset = simPasAuth; smc.pas_shutdown = simPasShut;
    smc.mem_protect_video_var = simMemProtectVideoVar; smc.allow_mutating = true;

    DefScratchMgr scMgr;
    DefDpbMgr dpbMgr;
    Tb376fcVpuScratchOps scOps = {&scMgr, &DefScratchMgr::acquireFn, &DefScratchMgr::releaseFn};
    Tb376fcVpuDpbOps dpbOps = {&dpbMgr, &DefDpbMgr::acquireFn, &DefDpbMgr::releaseFn, nullptr};
    tb376fc_iris_vpu_ctrl_set_scratch_ops(&scOps);
    tb376fc_iris_vpu_ctrl_set_dpb_ops(&dpbOps);

    Tb376fcVpuController ctrl{};
    assert(tb376fc_iris_vpu_ctrl_init(&ctrl, TB376FC_VPU_BOOT_ACTIVE, &mmio, &smc) == TB376FC_VPU_OK);
    std::vector<uint8_t> meta(65536u, 0u);
    std::vector<uint8_t> carve(TB376FC_VPU_CARVEOUT_SIZE, 0u);
    std::vector<uint8_t> uc(256u * 1024u, 0u);
    hw.simRings = &ctrl.rings;
    hw.simMmio = &ctrl.mmio;

    auto countActive = [&]() -> uint32_t {
        uint32_t n = 0u;
        for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
            if (ctrl.sessions[i].active) ++n;
        }
        return n;
    };
    auto findSess = [&](uint32_t sid) -> const Tb376fcVpuSession * {
        for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
            if (ctrl.sessions[i].active && ctrl.sessions[i].session_id == sid) {
                return &ctrl.sessions[i];
            }
        }
        return nullptr;
    };
    auto rebootFw = [&]() {
        assert(tb376fc_iris_vpu_smmu_init(
                   &ctrl.smmu_cmdq, TB376FC_VPU_SID_NS_CMDQ, TB376FC_VPU_SMMU_BANK_NS_CMDQ,
                   TB376FC_VPU_IOVA_START, TB376FC_VPU_IOVA_START + 0x20000000ull) == TB376FC_VPU_OK);
        assert(tb376fc_iris_vpu_smmu_init(
                   &ctrl.smmu_pixel, TB376FC_VPU_SID_NS_PIXEL, TB376FC_VPU_SMMU_BANK_NS_PIXEL,
                   TB376FC_VPU_IOVA_START + 0x20000000ull, TB376FC_VPU_IOVA_END) == TB376FC_VPU_OK);
        assert(tb376fc_iris_vpu_ctrl_boot_fw(
                   &ctrl, fw.data(), fw.size(),
                   meta.data(), 0xa0000000ull, meta.size(),
                   carve.data(), TB376FC_VPU_CARVEOUT_BASE, carve.size(),
                   uc.data(), 0xa2000000ull, uc.size()) == TB376FC_VPU_OK);
    };

    const uint8_t au[] = {0, 0, 0, 1, 0x67, 0x64, 0x00, 0x1f, 0, 0, 0, 1, 0x65, 0x88, 0x84, 0x00};
    std::vector<uint8_t> outA(2u * 1024u * 1024u, 0u);
    std::vector<uint8_t> outB(2u * 1024u * 1024u, 0u);
    std::vector<uint8_t> outC(2u * 1024u * 1024u, 0u);
    Tb376fcVpuSessionConfig cfg{
        TB376FC_VPU_CODEC_H264, 1280u, 720u, TB376FC_VPU_COLOR_NV12_LINEAR, TB376FC_VPU_WORK_MODE_2STAGE, 0u
    };

    /* Order 1A (close_client_sessions path):
     *   A decode fails (STOP ACK fails, reset deferred because B live) ->
     *   A exits with CLOSE ACK failure (marked orphaned) ->
     *   B decodes and exits cleanly => deferred force_reset() triggers automatically,
     *   active == 0, dma_quiesce_required == false, subsequent session C opens/decodes
     *   and idle collapse succeeds. */
    Tb376fcVpuIdleFsm idleFsm{};
    tb376fc_vpu_idle_init(&idleFsm, 1u);
    rebootFw();
    tb376fc_vpu_idle_on_fw_booted(&idleFsm, 0ull);

    Tb376fcVpuSessionInfo sA{}, sB{};
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 301u, &cfg, &sA) == TB376FC_VPU_OK);
    tb376fc_vpu_idle_on_session_open(&idleFsm, 10ull);
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 302u, &cfg, &sB) == TB376FC_VPU_OK);
    tb376fc_vpu_idle_on_session_open(&idleFsm, 11ull);
    assert(scMgr.live == 2u && dpbMgr.live == 2u && countActive() == 2u);

    hw.dropDecodeReply = true;
    hw.failStopAck = true;
    Tb376fcVpuDecodeResult resFail{};
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, sA.session_id, au, 0xa3000000ull, sizeof(au),
               outA.data(), 0xa4000000ull, static_cast<uint32_t>(outA.size()),
               1000ull, 0u, &resFail) == TB376FC_VPU_ERR_TIMEOUT);
    const Tb376fcVpuSession *slotA = findSess(sA.session_id);
    assert(slotA != nullptr && slotA->quiesce_dirty && !slotA->orphaned);
    assert(ctrl.dma_quiesce_required);
    assert(!tb376fc_iris_vpu_ctrl_should_force_reset_on_quiesce(&ctrl, 301u));

    hw.failCloseAck = true;
    uint32_t closedCnt = 0u;
    bool didForceReset = false;
    assert(tb376fc_iris_vpu_ctrl_close_client_sessions(&ctrl, 301u, &closedCnt, &didForceReset) == TB376FC_VPU_ERR_TIMEOUT);
    assert(closedCnt == 0u && !didForceReset);
    assert(ctrl.powered_on && ctrl.sys_inited && ctrl.dma_quiesce_required);
    assert(scMgr.live == 2u && dpbMgr.live == 2u && countActive() == 2u);
    slotA = findSess(sA.session_id);
    assert(slotA != nullptr && slotA->orphaned && slotA->owner_client_id == 0u);
    /* Orphaned session A no longer blocks B if B were to check quiesce reset eligibility */
    assert(tb376fc_iris_vpu_ctrl_should_force_reset_on_quiesce(&ctrl, 302u));

    /* B continues decoding cleanly while A is orphaned, then B exits cleanly -> automatic deferred force_reset */
    hw.dropDecodeReply = false;
    hw.failStopAck = false;
    hw.failCloseAck = false;
    Tb376fcVpuDecodeResult resB{};
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, sB.session_id, au, 0xa3100000ull, sizeof(au),
               outB.data(), 0xa5000000ull, static_cast<uint32_t>(outB.size()),
               2000ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME, &resB) == TB376FC_VPU_OK);
    assert(resB.bytes_written > 0ull);
    const uint32_t smcShutBefore1 = hw.smcShut;
    assert(tb376fc_iris_vpu_ctrl_close_client_sessions(&ctrl, 302u, &closedCnt, &didForceReset) == TB376FC_VPU_OK);
    assert(closedCnt == 1u && didForceReset);
    assert(hw.smcShut == smcShutBefore1 + 1u);
    assert(!hw.clocked() && !ctrl.powered_on && !ctrl.fw_booted && !ctrl.sys_inited);
    assert(countActive() == 0u && !ctrl.dma_quiesce_required);
    assert(ctrl.stuck_out_iova == 0ull && ctrl.stuck_nal_iova == 0ull);
    assert(scMgr.live == 0u && dpbMgr.live == 0u);
    Tb376fcVpuCapsStatus caps{};
    assert(tb376fc_iris_vpu_ctrl_get_caps(&ctrl, 0u, false, &caps) == TB376FC_VPU_OK);
    assert(caps.active_sessions == 0u);

    idleFsm.active_sessions = 0u;
    tb376fc_vpu_idle_on_collapsed(&idleFsm);
    assert(idleFsm.state == TB376FC_VPU_IDLE_STATE_COLLAPSED && idleFsm.collapse_count == 1u);

    /* Subsequent session C re-wakes VPU, opens, decodes, closes cleanly, and idle collapse succeeds */
    rebootFw();
    tb376fc_vpu_idle_on_fw_booted(&idleFsm, 100ull);
    assert(idleFsm.rewake_count == 1u);
    Tb376fcVpuSessionInfo sC{};
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 303u, &cfg, &sC) == TB376FC_VPU_OK);
    tb376fc_vpu_idle_on_session_open(&idleFsm, 101ull);
    Tb376fcVpuDecodeResult resC{};
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, sC.session_id, au, 0xa3200000ull, sizeof(au),
               outC.data(), 0xa6000000ull, static_cast<uint32_t>(outC.size()),
               3000ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME, &resC) == TB376FC_VPU_OK);
    assert(resC.bytes_written > 0ull);
    assert(tb376fc_iris_vpu_ctrl_close_client_sessions(&ctrl, 303u, &closedCnt, &didForceReset) == TB376FC_VPU_OK);
    assert(closedCnt == 1u && !didForceReset && countActive() == 0u && !ctrl.dma_quiesce_required);
    assert(tb376fc_vpu_idle_on_session_close(&idleFsm, 102ull));
    hw.seenPcPrep = false;
    assert(tb376fc_iris_vpu_ctrl_shutdown(&ctrl) == TB376FC_VPU_OK);
    assert(hw.seenPcPrep && !ctrl.powered_on);
    tb376fc_vpu_idle_on_collapsed(&idleFsm);
    assert(idleFsm.collapse_count == 2u);

    /* Order 1B (single-session drain_destroy_session_ex path):
     *   A decode fails -> A destroy fails CLOSE ACK (orphaned while B live) ->
     *   B destroys cleanly via drain_destroy_session_ex => automatic deferred force_reset(). */
    rebootFw();
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 311u, &cfg, &sA) == TB376FC_VPU_OK);
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 312u, &cfg, &sB) == TB376FC_VPU_OK);
    hw.dropDecodeReply = true;
    hw.failStopAck = true;
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, sA.session_id, au, 0xa3000000ull, sizeof(au),
               outA.data(), 0xa4000000ull, static_cast<uint32_t>(outA.size()),
               3100ull, 0u, &resFail) == TB376FC_VPU_ERR_TIMEOUT);
    hw.failCloseAck = true;
    didForceReset = false;
    assert(tb376fc_iris_vpu_ctrl_drain_destroy_session_ex(&ctrl, sA.session_id, &didForceReset) == TB376FC_VPU_ERR_TIMEOUT);
    assert(!didForceReset && ctrl.powered_on && ctrl.dma_quiesce_required);
    slotA = findSess(sA.session_id);
    assert(slotA != nullptr && slotA->orphaned && slotA->owner_client_id == 0u);
    hw.dropDecodeReply = false;
    hw.failStopAck = false;
    hw.failCloseAck = false;
    assert(tb376fc_iris_vpu_ctrl_drain_destroy_session_ex(&ctrl, sB.session_id, &didForceReset) == TB376FC_VPU_OK);
    assert(didForceReset && !ctrl.powered_on && countActive() == 0u && !ctrl.dma_quiesce_required);
    assert(scMgr.live == 0u && dpbMgr.live == 0u);

    /* Order 2A (close_client_sessions path):
     *   A decode fails (STOP ACK fails, reset deferred because B live) ->
     *   B exits cleanly FIRST (A stays live, no reset yet) ->
     *   A exits with CLOSE ACK error => immediate force_reset(), active == 0, dma_quiesce_required == false. */
    rebootFw();
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 401u, &cfg, &sA) == TB376FC_VPU_OK);
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 402u, &cfg, &sB) == TB376FC_VPU_OK);
    hw.dropDecodeReply = true;
    hw.failStopAck = true;
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, sA.session_id, au, 0xa3000000ull, sizeof(au),
               outA.data(), 0xa4000000ull, static_cast<uint32_t>(outA.size()),
               4000ull, 0u, &resFail) == TB376FC_VPU_ERR_TIMEOUT);
    assert(ctrl.dma_quiesce_required && !tb376fc_iris_vpu_ctrl_should_force_reset_on_quiesce(&ctrl, 401u));

    hw.dropDecodeReply = false;
    hw.failStopAck = false;
    hw.failCloseAck = false;
    assert(tb376fc_iris_vpu_ctrl_close_client_sessions(&ctrl, 402u, &closedCnt, &didForceReset) == TB376FC_VPU_OK);
    assert(closedCnt == 1u && !didForceReset);
    assert(ctrl.powered_on && ctrl.sys_inited && ctrl.dma_quiesce_required && countActive() == 1u);

    hw.failCloseAck = true;
    const uint32_t smcShutBefore2 = hw.smcShut;
    assert(tb376fc_iris_vpu_ctrl_close_client_sessions(&ctrl, 401u, &closedCnt, &didForceReset) == TB376FC_VPU_OK);
    assert(closedCnt == 0u && didForceReset);
    assert(hw.smcShut == smcShutBefore2 + 1u);
    assert(!ctrl.powered_on && !ctrl.fw_booted && countActive() == 0u && !ctrl.dma_quiesce_required);
    assert(scMgr.live == 0u && dpbMgr.live == 0u);

    /* Order 2B (single-session drain_destroy_session_ex path):
     *   B destroys cleanly -> A destroys with CLOSE ACK failure => immediate force_reset(). */
    hw.failCloseAck = false;
    rebootFw();
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 411u, &cfg, &sA) == TB376FC_VPU_OK);
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 412u, &cfg, &sB) == TB376FC_VPU_OK);
    hw.dropDecodeReply = true;
    hw.failStopAck = true;
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, sA.session_id, au, 0xa3000000ull, sizeof(au),
               outA.data(), 0xa4000000ull, static_cast<uint32_t>(outA.size()),
               4100ull, 0u, &resFail) == TB376FC_VPU_ERR_TIMEOUT);
    hw.dropDecodeReply = false;
    hw.failStopAck = false;
    assert(tb376fc_iris_vpu_ctrl_drain_destroy_session_ex(&ctrl, sB.session_id, &didForceReset) == TB376FC_VPU_OK);
    assert(!didForceReset && ctrl.powered_on && ctrl.dma_quiesce_required && countActive() == 1u);
    hw.failCloseAck = true;
    assert(tb376fc_iris_vpu_ctrl_drain_destroy_session_ex(&ctrl, sA.session_id, &didForceReset) == TB376FC_VPU_OK);
    assert(didForceReset && !ctrl.powered_on && countActive() == 0u && !ctrl.dma_quiesce_required);
    assert(scMgr.live == 0u && dpbMgr.live == 0u);

    /* Order 3:
     *   A sets quiesce_dirty (STOP ACK fails while B live), recovers and closes cleanly ->
     *   dma_quiesce_required clears & A's stuck out/nal IOVAs unmap cleanly ->
     *   B decodes and closes cleanly => NO spurious force_reset(), active == 0,
     *   dma_quiesce_required == false, and graceful shutdown succeeds. */
    hw.failCloseAck = false;
    rebootFw();
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 501u, &cfg, &sA) == TB376FC_VPU_OK);
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 502u, &cfg, &sB) == TB376FC_VPU_OK);
    const uint32_t smcShutBefore3 = hw.smcShut;
    hw.dropDecodeReply = true;
    hw.failStopAck = true;
    hw.smmuUnmapCalls = 0u;
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, sA.session_id, au, 0xa3000000ull, sizeof(au),
               outA.data(), 0xa4000000ull, static_cast<uint32_t>(outA.size()),
               5000ull, 0u, &resFail) == TB376FC_VPU_ERR_TIMEOUT);
    assert(ctrl.dma_quiesce_required && hw.smmuUnmapCalls == 0u);
    assert(ctrl.stuck_out_iova != 0ull && ctrl.stuck_nal_iova != 0ull);
    assert(!tb376fc_iris_vpu_ctrl_should_force_reset_on_quiesce(&ctrl, 501u));

    /* A recovers and closes cleanly -> clears stale dma_quiesce_required and unmaps stuck out + nal IOVAs */
    hw.dropDecodeReply = false;
    hw.failStopAck = false;
    hw.failCloseAck = false;
    assert(tb376fc_iris_vpu_ctrl_close_client_sessions(&ctrl, 501u, &closedCnt, &didForceReset) == TB376FC_VPU_OK);
    assert(closedCnt == 1u && !didForceReset);
    assert(!ctrl.dma_quiesce_required);
    assert(ctrl.stuck_out_iova == 0ull && ctrl.stuck_nal_iova == 0ull);
    assert(hw.smmuUnmapCalls == 2u); /* Both raw_iova and stuck_nal_iova unmapped after CLOSE ACK */
    assert(ctrl.powered_on && ctrl.sys_inited && countActive() == 1u);
    assert(scMgr.live == 1u && dpbMgr.live == 1u);

    /* B decodes & closes cleanly -> NO spurious force_reset! */
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, sB.session_id, au, 0xa3100000ull, sizeof(au),
               outB.data(), 0xa5000000ull, static_cast<uint32_t>(outB.size()),
               5100ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME, &resB) == TB376FC_VPU_OK);
    assert(resB.bytes_written > 0ull);
    assert(tb376fc_iris_vpu_ctrl_close_client_sessions(&ctrl, 502u, &closedCnt, &didForceReset) == TB376FC_VPU_OK);
    assert(closedCnt == 1u && !didForceReset);
    assert(countActive() == 0u && !ctrl.dma_quiesce_required);
    assert(ctrl.powered_on && ctrl.sys_inited && hw.smcShut == smcShutBefore3);
    assert(scMgr.live == 0u && dpbMgr.live == 0u);
    hw.seenPcPrep = false;
    assert(tb376fc_iris_vpu_ctrl_shutdown(&ctrl) == TB376FC_VPU_OK);
    assert(hw.seenPcPrep && !ctrl.powered_on);

    /* Bonus 3-session multi-dirty recompute check:
     *   A & B both hit quiesce_dirty while C is live; A recovers and closes cleanly ->
     *   dma_quiesce_required MUST stay true for B; B exits with CLOSE ACK failure (orphaned) ->
     *   C closes cleanly => deferred force_reset() reclaims B cleanly with zero leaks. */
    rebootFw();
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 601u, &cfg, &sA) == TB376FC_VPU_OK);
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 602u, &cfg, &sB) == TB376FC_VPU_OK);
    assert(tb376fc_iris_vpu_ctrl_create_session(&ctrl, 603u, &cfg, &sC) == TB376FC_VPU_OK);
    hw.dropDecodeReply = true;
    hw.failStopAck = true;
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, sA.session_id, au, 0xa3000000ull, sizeof(au),
               outA.data(), 0xa4000000ull, static_cast<uint32_t>(outA.size()),
               6000ull, 0u, &resFail) == TB376FC_VPU_ERR_TIMEOUT);
    assert(tb376fc_iris_vpu_ctrl_decode_frame(
               &ctrl, sB.session_id, au, 0xa3100000ull, sizeof(au),
               outB.data(), 0xa5000000ull, static_cast<uint32_t>(outB.size()),
               6001ull, 0u, &resFail) == TB376FC_VPU_ERR_TIMEOUT);
    assert(ctrl.dma_quiesce_required);

    hw.dropDecodeReply = false;
    hw.failStopAck = false;
    hw.failCloseAck = false;
    assert(tb376fc_iris_vpu_ctrl_close_client_sessions(&ctrl, 601u, &closedCnt, &didForceReset) == TB376FC_VPU_OK);
    assert(closedCnt == 1u && !didForceReset && ctrl.dma_quiesce_required); /* B still dirty! */

    hw.failCloseAck = true;
    assert(tb376fc_iris_vpu_ctrl_close_client_sessions(&ctrl, 602u, &closedCnt, &didForceReset) == TB376FC_VPU_ERR_TIMEOUT);
    assert(closedCnt == 0u && !didForceReset && ctrl.dma_quiesce_required);

    hw.failCloseAck = false;
    assert(tb376fc_iris_vpu_ctrl_close_client_sessions(&ctrl, 603u, &closedCnt, &didForceReset) == TB376FC_VPU_OK);
    assert(closedCnt == 1u && didForceReset);
    assert(countActive() == 0u && !ctrl.dma_quiesce_required && !ctrl.powered_on);
    assert(scMgr.live == 0u && dpbMgr.live == 0u);

    tb376fc_iris_vpu_ctrl_set_scratch_ops(nullptr);
    tb376fc_iris_vpu_ctrl_set_dpb_ops(nullptr);
}

static void testSuite19OrphanedClientDmaQuarantine() {
    // 1. Policy predicate: quarantine ONLY when force_reset did NOT run AND
    //    either close failed or dma_quiesce_required remains active.
    assert(!tb376fc_vpu_should_quarantine_client_dma(false, TB376FC_VPU_OK, false));
    assert(!tb376fc_vpu_should_quarantine_client_dma(true, TB376FC_VPU_OK, false));
    assert(!tb376fc_vpu_should_quarantine_client_dma(true, TB376FC_VPU_ERR_TIMEOUT, true));
    assert(tb376fc_vpu_should_quarantine_client_dma(false, TB376FC_VPU_ERR_TIMEOUT, false));
    assert(tb376fc_vpu_should_quarantine_client_dma(false, TB376FC_VPU_OK, true));
    assert(tb376fc_vpu_should_quarantine_client_dma(false, TB376FC_VPU_ERR_TIMEOUT, true));

    // 2. End-to-end multi-session deferred force_reset lifecycle with simulated
    //    client NAL/output DMA descriptors: A's DMA buffers MUST stay pinned while
    //    B is still running, and drain strictly AFTER B closes and triggers force_reset.
    Tb376fcVpuOrphanDmaPool pool{};
    struct MockDmaLog {
        std::vector<void *> freed;
    } log;
    auto releaseCb = [](void *ctx, void *desc) {
        static_cast<MockDmaLog *>(ctx)->freed.push_back(desc);
    };

    int fakeNalA = 1, fakeOutA = 2;
    // NULL is a no-op; duplicate pointer push deduplicates cleanly.
    assert(tb376fc_vpu_orphan_dma_push(&pool, nullptr));
    assert(pool.count == 0u);
    assert(tb376fc_vpu_orphan_dma_push(&pool, &fakeNalA));
    assert(tb376fc_vpu_orphan_dma_push(&pool, &fakeNalA)); // dedup
    assert(tb376fc_vpu_orphan_dma_push(&pool, &fakeOutA));
    assert(pool.count == 2u);
    assert(log.freed.empty()); // Still pinned while client B is active!

    // Deferred force_reset completes -> drain releases both in order and empties pool.
    const uint32_t drained = tb376fc_vpu_orphan_dma_drain(&pool, releaseCb, &log);
    assert(drained == 2u);
    assert(pool.count == 0u);
    assert(log.freed.size() == 2u && log.freed[0] == &fakeNalA && log.freed[1] == &fakeOutA);
    assert(tb376fc_vpu_orphan_dma_drain(&pool, releaseCb, &log) == 0u);

    // 3. Capacity boundary check (TB376FC_VPU_MAX_ORPHAN_DMAS slots -> overflow fails closed).
    int bufs[TB376FC_VPU_MAX_ORPHAN_DMAS + 1u];
    for (uint32_t i = 0u; i < TB376FC_VPU_MAX_ORPHAN_DMAS; ++i) {
        bufs[i] = static_cast<int>(i);
        assert(tb376fc_vpu_orphan_dma_push(&pool, &bufs[i]));
    }
    assert(pool.count == TB376FC_VPU_MAX_ORPHAN_DMAS);
    assert(!tb376fc_vpu_orphan_dma_push(&pool, &bufs[TB376FC_VPU_MAX_ORPHAN_DMAS]));
    log.freed.clear();
    assert(tb376fc_vpu_orphan_dma_drain(&pool, releaseCb, &log) == TB376FC_VPU_MAX_ORPHAN_DMAS);
    assert(pool.count == 0u && log.freed.size() == TB376FC_VPU_MAX_ORPHAN_DMAS);
}

int main(int argc, char **argv) {
    const char *fwPath = (argc > 1) ? argv[1] : "";
    testSuite1SafetyAndUnclockedBarrier();
    testSuite2RealElfAndSmmu(fwPath);
    testSuite3LayoutAndUbwcRoundtrip();
    testSuite4FullControllerDecode(fwPath);
    testSuite5StandbyTierBootArgCompat();
    testSuite6SessionAbortAndPscSafety();
    testSuite7BootRollbackTimeoutAndFwUpload();
    testSuite8ConcurrencyCloseRecoveryAndMultiPsc();
    testSuite9VideoToolboxBridgeHelpers();
    testSuite10MultiSessionScratchAndHevcProfile();
    testSuite11IdleCollapseRewakeAndAonLpi();
    testSuite12RewakeResetOrderingAndMemoryScrub();
    testSuite13RealWorldHevc1080pMultiFrameAndPll0();
    testSuite14PscCropOffsetsAndDisplayDims();
    testSuite15StreamingBFramePipelineAndDrain();
    testSuite16DecodeOrderSplitPscAndErrorDiagnostics();
    testSuite17ConcurrentMsgqIsolationDrainEofAndQuiesceGuard();
    testSuite18MultiSessionDeferredForceResetOrders();
    testSuite19OrphanedClientDmaQuarantine();
    std::printf("PASS [test_vpu]: 19/19 suites PASS (unclocked barrier, real vpu30_2v.mbn PAS ELF, SMMU 0x1940/0x1947, 420v+UBWC roundtrip, HFI v4 H.264 decode+PSC+shutdown, standby-tier/a1-tier boot-arg compat, session abort & PSC SMMU safety, boot rollback & timeout force-reset & contiguous FW upload, single-session scratch guard & failed clientClose recovery & multi-PSC DPB pool growth, VideoToolbox AVCC/HVCC->Annex-B & 420v bridge & sandbox grant parity, 4-session per-session scratch & HEVC Main/Main10 HFI profile/level/tier, idle-collapse re-wake & AON MVP NoC LPI recovery, MVS0 retained-reset & pre-PAS preset ordering & UC/carveout scrub & FW_LAST, real-world HEVC wire enums/dynamic scratch/Lucid Evo 576MHz PLL0/10-frame BS+RAW drain & DPB top-up/1080p fast copy, PSC HFI_PROP_CROP_OFFSETS 1920x1088->1920x1080 & non-zero crop, streaming B-frame DPB buffering & HFI_CMD_DRAIN, decode-order output & split-PSC single-RESUME & preserved error/DBGQ diagnostics, concurrent MSGQ isolation & drain EOF/has_drain_done & otherClientLive quiesce guard, multi-session deferred force_reset exit orders 1/2/3 & stale dma_quiesce_required recovery, orphaned client NAL/output DMA quarantine & post-quiesce drain)\n");
    return 0;
}
