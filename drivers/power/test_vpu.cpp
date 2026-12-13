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
    uint32_t closeCmds = 0u;
    uint32_t stopRawCmds = 0u;
    uint32_t stopBsCmds = 0u;
    uint32_t smmuMapCalls = 0u;
    uint32_t smmuUnmapCalls = 0u;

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
                    if (failStopAck) {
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
                    if (subMode == 1u) assert(cmdBytes >= pOff + 40u);
                    if (subMode == 2u && m.primary_port == TB376FC_VPU_HFI_PORT_BITSTREAM) seenSubInProp = true;
                    if (subMode == 2u && m.primary_port == TB376FC_VPU_HFI_PORT_RAW) seenSubOutProp = true;
                    for (size_t k = pOff + 4u; k + 4u <= cmdBytes; k += 4u) {
                        uint32_t pid = 0u;
                        std::memcpy(&pid, cmdBuf + k, 4u);
                        assert(pid != TB376FC_VPU_HFI_PROP_COLOR_FORMAT);
                        assert(pid != UINT32_C(0x0300018b));
                    }
                }
                if (m.primary_type == TB376FC_VPU_HFI_CMD_DELIVERY_MODE) {
                    assert(m.primary_port == TB376FC_VPU_HFI_PORT_RAW);
                    seenDeliveryMode = true;
                }
                if (m.primary_type == TB376FC_VPU_HFI_CMD_START && m.primary_port == TB376FC_VPU_HFI_PORT_RAW) {
                    seenStartRaw = true;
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
            } else if (m.primary_type == TB376FC_VPU_HFI_PROP_COMV_BUF_COUNT) {
                seenComvBufCount = true;
            } else if (m.primary_type == TB376FC_VPU_HFI_PROP_CROP_OFFSETS) {
                Tb376fcVpuHfiPacket pkt{};
                std::memcpy(&pkt, cmdBuf + sizeof(Tb376fcVpuHfiHeader), sizeof(pkt));
                assert(pkt.payload_info == TB376FC_VPU_HFI_PAYLOAD_64_PACKED && pkt.size == sizeof(pkt) + 8u);
                seenCropOffsets64 = true;
            } else if (m.primary_type == TB376FC_VPU_HFI_PROP_LINEAR_STRIDE) {
                Tb376fcVpuHfiPacket pkt{};
                std::memcpy(&pkt, cmdBuf + sizeof(Tb376fcVpuHfiHeader), sizeof(pkt));
                assert(pkt.payload_info == TB376FC_VPU_HFI_PAYLOAD_U64 && pkt.size == sizeof(pkt) + 8u);
                seenLinearStride64 = true;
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
                if (m.done_buf.type == TB376FC_VPU_HFI_BUF_PERSIST && m.primary_port == TB376FC_VPU_HFI_PORT_BITSTREAM) {
                    seenPersistPortBs = true;
                }
            } else if (m.primary_type == TB376FC_VPU_HFI_CMD_BUFFER && m.has_buffer_done &&
                       m.done_buf.type == TB376FC_VPU_HFI_BUF_RAW) {
                assert((m.done_buf.flags & TB376FC_VPU_HFI_BUF_FLAG_CB_NON_SEC_PXL) != 0u);
                seenRawBufFlags = true;
            } else if (m.primary_type == TB376FC_VPU_HFI_CMD_BUFFER && m.has_buffer_done &&
                       m.done_buf.type == TB376FC_VPU_HFI_BUF_BITSTREAM) {
                assert((m.done_buf.flags & TB376FC_VPU_HFI_BUF_FLAG_CB_NON_SECURE) != 0u);
                seenBsBufFlags = true;
                if (dropDecodeReply) {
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
                    auto *rh = reinterpret_cast<Tb376fcVpuHfiHeader *>(rspBuf);
                    assert(tb376fc_iris_vpu_hfi_queue_push(simRings, TB376FC_VPU_HFI_QID_MSGQ, rspBuf, rh->size, nullptr) == TB376FC_VPU_OK);
                }
                Tb376fcVpuHfiBuffer done = m.done_buf;
                done.type = TB376FC_VPU_HFI_BUF_RAW;
                done.data_size = 1382400u;
                done.flags = TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME;
                const uint32_t hdrId = simRespSeq++;
                const uint32_t pktId = simRespSeq++;
                assert(tb376fc_iris_vpu_hfi_build_buffer(
                           rspBuf, sizeof(rspBuf), m.session_id, hdrId, pktId,
                           TB376FC_VPU_HFI_PORT_RAW, &done) == TB376FC_VPU_OK);
                auto *rh = reinterpret_cast<Tb376fcVpuHfiHeader *>(rspBuf);
                assert(tb376fc_iris_vpu_hfi_queue_push(simRings, TB376FC_VPU_HFI_QID_MSGQ, rspBuf, rh->size, nullptr) == TB376FC_VPU_OK);
            }
        }
    }
};

int simRead32(void *ctx, uint64_t pa, uint32_t *outVal) {
    auto *hw = static_cast<FakeVpuHw *>(ctx);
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
        else if (off == TB376FC_VPU_PC_REG_CPU_NOC_LPI_STAT) *outVal = 1u;
        else *outVal = 0u;
        return 0;
    }
    *outVal = 0u;
    return 0;
}

int simWrite32(void *ctx, uint64_t pa, uint32_t val) {
    auto *hw = static_cast<FakeVpuHw *>(ctx);
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0C_GDSCR) {
        hw->mvs0cGdscr = (val & TB376FC_VPU_GDSCR_SW_COLLAPSE) ? TB376FC_VPU_GDSCR_SW_COLLAPSE : TB376FC_VPU_GDSCR_PWR_ON_MASK;
        return 0;
    }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0_GDSCR) {
        hw->mvs0Gdscr = (val & TB376FC_VPU_GDSCR_SW_COLLAPSE) ? TB376FC_VPU_GDSCR_SW_COLLAPSE : TB376FC_VPU_GDSCR_PWR_ON_MASK;
        return 0;
    }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0C_CBCR) {
        hw->mvs0cCbcr = (val & TB376FC_VPU_CBCR_CLK_ENABLE) ? TB376FC_VPU_CBCR_CLK_ENABLE : TB376FC_VPU_CBCR_CLK_OFF_MASK;
        return 0;
    }
    if (pa == TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0_CBCR) {
        hw->mvs0Cbcr = (val & TB376FC_VPU_CBCR_CLK_ENABLE) ? TB376FC_VPU_CBCR_CLK_ENABLE : TB376FC_VPU_CBCR_CLK_OFF_MASK;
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
    assert(tb376fc_iris_vpu_vcodec_read32(&mmio, TB376FC_VPU_REG_WRAPPER_HW_VERSION, &v) == TB376FC_VPU_OK);
    assert(v == 0x33000001u && hw.vcodecReads == 1u);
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
    assert(hw.seenComvBufCount && hw.seenPersistPortBs && hw.seenSubInProp && hw.seenSubOutProp &&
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
    ctrl.scratch_bytes = TB376FC_VPU_SCRATCH_MIN_BYTES;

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
    ctrl.scratch_bytes = TB376FC_VPU_SCRATCH_MIN_BYTES;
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
        struct Entry { bool inUse = false; uint32_t sid = 0u; uint64_t iova = 0ull; };
        Entry entries[TB376FC_VPU_MAX_SESSIONS]{};
        uint32_t live = 0u;
        uint32_t totalAcquired = 0u;
        uint64_t nextIova = UINT64_C(0x38000000);

        static int acquireFn(void *raw, uint32_t sid, uint32_t bytes, uint64_t *outIova) {
            auto *m = static_cast<SimScratchMgr *>(raw);
            if (!m || !outIova || bytes != TB376FC_VPU_SCRATCH_MIN_BYTES) return TB376FC_VPU_ERR_ARG;
            for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
                if (!m->entries[i].inUse) {
                    m->entries[i].inUse = true;
                    m->entries[i].sid = sid;
                    m->entries[i].iova = m->nextIova;
                    m->nextIova += UINT64_C(0x01000000);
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

    /* Failed clientClose on client 100 while clients 102/103 are live MUST NOT force-reset VPU! */
    hw.failCloseAck = true;
    uint32_t closedCnt = 0u;
    bool didForceReset = false;
    assert(tb376fc_iris_vpu_ctrl_close_client_sessions(&ctrl, 100u, &closedCnt, &didForceReset) == TB376FC_VPU_ERR_TIMEOUT);
    assert(!didForceReset && ctrl.powered_on && ctrl.sys_inited && scratchMgr.live == 3u);

    /* Recover & close all remaining sessions cleanly */
    hw.failCloseAck = false;
    assert(tb376fc_iris_vpu_ctrl_close_client_sessions(&ctrl, 100u, &closedCnt, &didForceReset) == TB376FC_VPU_OK);
    assert(closedCnt == 1u && !didForceReset && scratchMgr.live == 2u && dpbMgr.live == 2u);
    assert(tb376fc_iris_vpu_ctrl_close_client_sessions(&ctrl, 102u, &closedCnt, &didForceReset) == TB376FC_VPU_OK);
    assert(tb376fc_iris_vpu_ctrl_close_client_sessions(&ctrl, 103u, &closedCnt, &didForceReset) == TB376FC_VPU_OK);
    assert(scratchMgr.live == 0u && dpbMgr.live == 0u);

    assert(tb376fc_iris_vpu_ctrl_shutdown(&ctrl) == TB376FC_VPU_OK);
    tb376fc_iris_vpu_ctrl_set_scratch_ops(nullptr);
    tb376fc_iris_vpu_ctrl_set_dpb_ops(nullptr);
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
    std::printf("PASS [test_vpu]: 10/10 suites PASS (unclocked barrier, real vpu30_2v.mbn PAS ELF, SMMU 0x1940/0x1947, 420v+UBWC roundtrip, HFI v4 H.264 decode+PSC+shutdown, standby-tier/a1-tier boot-arg compat, session abort & PSC SMMU safety, boot rollback & timeout force-reset & contiguous FW upload, single-session scratch guard & failed clientClose recovery & multi-PSC DPB pool growth, VideoToolbox AVCC/HVCC->Annex-B & 420v bridge & sandbox grant parity, 4-session per-session scratch & HEVC Main/Main10 HFI profile/level/tier)\n");
    return 0;
}
