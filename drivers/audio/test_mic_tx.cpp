// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan Exhaustive Test Suite for TB376FC Microphone TX Driver:
//   1. WCD939x / SWR2 / VA-TX RO probe & setup sequence + ZERO speaker/quin_tdm touches
//   2. GPR v0 + ADSP SPF TX (CODEC_DMA_SOURCE -> PCM_CONVERTER -> RD_SH_MEM_EP) wire & state machine
//   3. RD_SH_MEM_EP_DATA_BUFFER_V2 DMA capture -> IOAudio2 input ring producer + ambient/RMS/DC/clip + 24 MHz PLL
//   4. Forbidden PA + WC safety + weak-hook absent degradation + adversarial corrupted GPR/DMA inputs
#include "Tb376fcMicTx.h"
#include "Tb376fcQcomIpcSmmu.h"
#include "Tb376fcStandbyTier1.h"

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <map>
#include <vector>

namespace {

static uint32_t rdLe32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

static void wrLe32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xffu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xffu);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xffu);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xffu);
}

/* ========================================================================== */
/* Mock Hardware MMIO + SoundWire2 + WCD939x Slave Simulator                  */
/* ========================================================================== */

struct MockMicHw {
    std::map<uint64_t, uint32_t> mmio;
    std::map<uint16_t, uint8_t> wcdRegs;
    uint32_t totalReads = 0u;
    uint32_t totalWrites = 0u;
    uint32_t speakerTouches = 0u;
    uint32_t resetLowCount = 0u;
    uint32_t resetHighCount = 0u;
    uint32_t lastRdFifoRsp = 0u;
    uint8_t wcdDevNum = 2u;

    void initDefaults() {
        mmio.clear();
        wcdRegs.clear();
        totalReads = totalWrites = speakerTouches = resetLowCount = resetHighCount = 0u;
        /* TLMM GPIOs 138/139/140/152 (TX SWR EGPIO: lpi 0,1,2,14) + GPIO 150 (WCD reset) */
        for (uint32_t g : {138u, 139u, 140u, 152u}) {
            mmio[TB376FC_MIC_TLMM_GPIO_BASE + static_cast<uint64_t>(g) * 0x1000ull] =
                TB376FC_MIC_TLMM_EGPIO_PRESENT | TB376FC_MIC_TLMM_EGPIO_ENABLE;
        }
        mmio[TB376FC_MIC_TLMM_GPIO_BASE + 139ull * 0x1000ull + 8ull] = (1u << 7); /* starts in sleep wakeup */
        /* Real SM8735P silicon: TLMM 150 = lpi_gpio12, so EGPIO_PRESENT (0x800) IS set! */
        mmio[TB376FC_MIC_TLMM_GPIO_BASE + 150ull * 0x1000ull] = TB376FC_MIC_TLMM_EGPIO_PRESENT;
        mmio[TB376FC_MIC_TLMM_GPIO_BASE + 150ull * 0x1000ull + 4ull] = 0u;
        /* LPI_TLMM tx_swr_clk_data_pinctrl pins (0, 1, 2, 14) */
        for (uint32_t p : {0u, 1u, 2u, 14u}) {
            mmio[TB376FC_MIC_LPI_TLMM_BASE + static_cast<uint64_t>(p) * 0x1000ull] = 0x0400u;
        }
        /* swr2 (va_swr_master@0x07630000): SWRM v2.0.0 + wcd939x-tx-slave <0x0e 0x01170223> at slot 2 */
        mmio[TB376FC_MIC_SWR2_BASE + TB376FC_MIC_SWRM_COMP_HW_VERSION] = 0x02000000u;
        mmio[TB376FC_MIC_SWR2_BASE + TB376FC_MIC_SWRM_COMP_MASTER_ID] = TB376FC_MIC_SWR2_MASTER_ID;
        mmio[TB376FC_MIC_SWR2_BASE + TB376FC_MIC_SWRM_ENUMERATOR_CFG] = 0u;
        mmio[TB376FC_MIC_SWR2_BASE + TB376FC_MIC_SWRM_ENUM_SLV_ID1_BASE + (wcdDevNum << 3)] = TB376FC_MIC_WCD939X_SWR_ID_LO;
        mmio[TB376FC_MIC_SWR2_BASE + TB376FC_MIC_SWRM_ENUM_SLV_ID2_BASE + (wcdDevNum << 3)] = TB376FC_MIC_WCD939X_SWR_ID_HI;
        /* VA_MACRO & TX_MACRO (seed VA_DMIC_CLK_CTL bit7=1 & TX_PATH_MUTE_CTL bit0=1 to prove both get cleared!) */
        mmio[TB376FC_MIC_VA_MACRO_BASE + TB376FC_MIC_VA_TOP_CFG0] = 0u;
        mmio[TB376FC_MIC_VA_MACRO_BASE + TB376FC_MIC_VA_DMIC_CLK_CTL] = 0x80u;
        mmio[TB376FC_MIC_TX_MACRO_BASE + TB376FC_MIC_TX_TOP_CFG0] = 0u;
        mmio[TB376FC_MIC_TX_MACRO_BASE + TB376FC_MIC_TX_PATH_MUTE_CTL_BASE + 2u * 0x80u] = 0x01u;
        /* WCD939x chip ID0 */
        wcdRegs[TB376FC_MIC_WCD939X_CHIP_ID0] = 0x39u;
    }

    static int read32(void *ctx, uint64_t pa, uint32_t *outVal) {
        auto *m = static_cast<MockMicHw *>(ctx);
        m->totalReads += 1u;
        if (tb376fc_mic_is_forbidden_speaker_pa(pa, 4ull)) {
            m->speakerTouches += 1u;
            return -1;
        }
        const uint64_t rdFifoPa = TB376FC_MIC_SWR2_BASE + TB376FC_MIC_SWRM_CMD_FIFO_DATA_BASE +
                                  (static_cast<uint64_t>(TB376FC_MIC_SWR2_EE_VAL) << 12);
        if (pa == rdFifoPa) {
            *outVal = m->lastRdFifoRsp;
            return 0;
        }
        auto it = m->mmio.find(pa);
        *outVal = (it != m->mmio.end()) ? it->second : 0u;
        return 0;
    }

    static int write32(void *ctx, uint64_t pa, uint32_t val) {
        auto *m = static_cast<MockMicHw *>(ctx);
        m->totalWrites += 1u;
        if (tb376fc_mic_is_forbidden_speaker_pa(pa, 4ull)) {
            m->speakerTouches += 1u;
            return -1;
        }
        m->mmio[pa] = val;
        const uint64_t rstIoPa = TB376FC_MIC_TLMM_GPIO_BASE + 150ull * 0x1000ull + 4ull;
        if (pa == rstIoPa) {
            if (val == 0u) m->resetLowCount += 1u;
            if ((val & TB376FC_MIC_TLMM_OUT_HIGH) != 0u) m->resetHighCount += 1u;
        }
        const uint64_t wrFifoPa = TB376FC_MIC_SWR2_BASE + TB376FC_MIC_SWRM_CMD_FIFO_WR_BASE +
                                  (static_cast<uint64_t>(TB376FC_MIC_SWR2_EE_VAL) << 12);
        const uint64_t rdCmdPa  = TB376FC_MIC_SWR2_BASE + TB376FC_MIC_SWRM_CMD_FIFO_RD_BASE +
                                  (static_cast<uint64_t>(TB376FC_MIC_SWR2_EE_VAL) << 12);
        if (pa == wrFifoPa) {
            const uint8_t dev = static_cast<uint8_t>((val >> 20) & 0x0fu);
            const uint16_t reg = static_cast<uint16_t>(val & 0xffffu);
            const uint8_t data = static_cast<uint8_t>((val >> 24) & 0xffu);
            if (dev == m->wcdDevNum) m->wcdRegs[reg] = data;
        } else if (pa == rdCmdPa) {
            const uint8_t dev = static_cast<uint8_t>((val >> 20) & 0x0fu);
            const uint8_t cid = static_cast<uint8_t>((val >> 16) & 0x0fu);
            const uint16_t reg = static_cast<uint16_t>(val & 0xffffu);
            uint8_t v = 0u;
            if (dev == m->wcdDevNum && m->wcdRegs.count(reg)) v = m->wcdRegs[reg];
            m->lastRdFifoRsp = (static_cast<uint32_t>(cid) << 8) | static_cast<uint32_t>(v);
        }
        return 0;
    }

    static void dsb(void *) {}
    static void udelay(void *, uint32_t) {}

    Tb376fcMicHwOps makeOps() {
        Tb376fcMicHwOps ops{};
        ops.ctx = this;
        ops.read32 = read32;
        ops.write32 = write32;
        ops.dsb = dsb;
        ops.udelay = udelay;
        return ops;
    }
};

/* ========================================================================== */
/* Mock ADSP SPF TX Capture Engine (CODEC_DMA_SOURCE -> PCM_CNV -> RD_EP)     */
/* ========================================================================== */

struct MockAdspTx {
    bool ready = true;
    bool graphDevOpened = false;
    bool graphStreamOpened = false;
    bool setCfgSeen = false;
    bool prepared = false;
    bool started = false;
    bool mapped = false;
    uint32_t memHandle = 0x55aa1001u;
    uint32_t lastLpaifType = 0u;
    uint32_t lastIntfIdx = 0u;
    uint32_t lastChMask = 0u;
    uint32_t forceBasicRspStatus = 0u;
    uint32_t forceRdDoneStatus = 0u;
    uint32_t forceRdBasicRspErr = 0u;
    uint32_t failPrmParamId = 0u;
    uint32_t failPrmSubId = 0u;
    uint32_t failPrmStatus = 0u;
    bool failGraphOpenStream = false;
    bool use8BytePrmRsp = false;
    int32_t lpassCoreVotes = 0;
    int32_t hwCore1Votes = 0;
    int32_t hwCore2Votes = 0;
    int32_t hwCoreA6eVotes = 0;
    int32_t vaClkVotes = 0;
    int32_t txClkVotes = 0;
    int32_t rxTxClkVotes = 0;
    int32_t peakLpassCoreVotes = 0;
    int32_t peakHwCore1Votes = 0;
    int32_t peakHwCore2Votes = 0;
    uint32_t prmUnderflows = 0u;
    uint32_t graphStopCount = 0u;
    uint32_t graphCloseCount = 0u;
    uint8_t *dmaMem = nullptr;
    uint32_t dmaMemBytes = 0u;
    uint64_t nextTsUs = 1000000ull;
    uint32_t synthPhase = 0u;
    std::deque<std::vector<uint8_t>> rxQueue;

    void pushGpr(uint32_t srcPort, uint32_t dstPort, uint32_t token, uint32_t opcode, const std::vector<uint8_t> &pl) {
        Tb376fcMicGprHdr h{};
        h.hdr_words = TB376FC_MIC_GPR_HDR_WORDS;
        h.dst_domain = TB376FC_MIC_GPR_DOMAIN_APPS;
        h.src_domain = TB376FC_MIC_GPR_DOMAIN_ADSP;
        h.src_port = srcPort;
        h.dst_port = dstPort;
        h.token = token;
        h.opcode = opcode;
        std::vector<uint8_t> pkt(TB376FC_MIC_GPR_HDR_BYTES + pl.size());
        uint32_t outLen = 0u;
        const int rc = tb376fc_mic_gpr_encode(&h, pl.empty() ? nullptr : pl.data(),
                                                  static_cast<uint32_t>(pl.size()),
                                                  pkt.data(), pkt.size(), &outLen);
        assert(rc == TB376FC_MIC_OK);
        pkt.resize(outLen);
        rxQueue.push_back(std::move(pkt));
    }

    void pushBasicRsp(const Tb376fcMicGprHdr &req, uint32_t status) {
        std::vector<uint8_t> pl(8u, 0u);
        wrLe32(pl.data() + 0u, req.opcode);
        wrLe32(pl.data() + 4u, status);
        pushGpr(req.dst_port, req.src_port, req.token, TB376FC_MIC_GPR_IBASIC_RSP_RESULT, pl);
    }

    void synthesizeAmbientPcm(uint8_t *dst, uint32_t bytes) {
        /* 48 kHz 2-ch S32_LE live ambient mic waveform (non-zero varying AC signal, ~ -24 dBFS, no clipping) */
        const uint32_t frames = bytes / 8u;
        for (uint32_t f = 0u; f < frames; ++f) {
            const double ph = static_cast<double>(synthPhase++) * (2.0 * 3.14159265358979 / 48.0); /* 1 kHz + harmonics */
            const int32_t s0 = static_cast<int32_t>(std::sin(ph) * 120000000.0 + std::sin(ph * 0.37) * 35000000.0);
            const int32_t s1 = static_cast<int32_t>(std::cos(ph) * 110000000.0 - std::sin(ph * 0.53) * 25000000.0);
            wrLe32(dst + f * 8u + 0u, static_cast<uint32_t>(s0));
            wrLe32(dst + f * 8u + 4u, static_cast<uint32_t>(s1));
        }
    }

    static bool isReady(void *ctx) {
        return static_cast<MockAdspTx *>(ctx)->ready;
    }

    static int send(void *ctx, const void *pkt, uint32_t len) {
        auto *a = static_cast<MockAdspTx *>(ctx);
        if (!a->ready) return TB376FC_MIC_ERR_NOT_READY;
        Tb376fcMicGprHdr h{};
        const uint8_t *pl = nullptr;
        uint32_t plen = 0u;
        assert(tb376fc_mic_gpr_decode(pkt, len, &h, &pl, &plen) == TB376FC_MIC_OK);
        assert(h.src_port == TB376FC_MIC_GPR_PORT_MIC_TX_CLIENT);

        if (h.opcode == TB376FC_MIC_APM_CMD_GET_SPF_STATE) {
            std::vector<uint8_t> rsp(4u, 0u);
            wrLe32(rsp.data(), 1u);
            a->pushGpr(h.dst_port, h.src_port, h.token, TB376FC_MIC_APM_RSP_GET_SPF_STATE, rsp);
        } else if (h.opcode == TB376FC_MIC_PRM_CMD_REQUEST_HW_RSC ||
                   h.opcode == TB376FC_MIC_PRM_CMD_RELEASE_HW_RSC) {
            const bool isReq = (h.opcode == TB376FC_MIC_PRM_CMD_REQUEST_HW_RSC);
            uint32_t pid = 0u;
            uint32_t subId = 0u;
            if (plen >= 36u) {
                pid = rdLe32(pl + 20u);
                if (pid == TB376FC_MIC_PRM_PARAM_RSC_HW_CORE) {
                    subId = rdLe32(pl + 32u);
                } else if (pid == TB376FC_MIC_PRM_PARAM_RSC_AUDIO_HW_CLK && plen >= 40u) {
                    subId = rdLe32(pl + 36u);
                }
            }
            uint32_t st = 0u;
            if (isReq && a->failPrmParamId != 0u && pid == a->failPrmParamId &&
                (a->failPrmSubId == 0u || subId == a->failPrmSubId)) {
                st = (a->failPrmStatus != 0u) ? a->failPrmStatus : 5u;
            }
            if (st == 0u) {
                auto adjust = [&](int32_t &cnt, int32_t *peak) {
                    if (isReq) {
                        cnt += 1;
                        if (peak && cnt > *peak) *peak = cnt;
                    } else {
                        cnt -= 1;
                        if (cnt < 0) a->prmUnderflows += 1u;
                    }
                };
                if (pid == TB376FC_MIC_PRM_PARAM_RSC_LPASS_CORE) {
                    adjust(a->lpassCoreVotes, &a->peakLpassCoreVotes);
                } else if (pid == TB376FC_MIC_PRM_PARAM_RSC_HW_CORE &&
                           subId == TB376FC_MIC_PRM_HW_CORE_LPASS_CORE) {
                    adjust(a->hwCore1Votes, &a->peakHwCore1Votes);
                } else if (pid == TB376FC_MIC_PRM_PARAM_RSC_HW_CORE &&
                           subId == TB376FC_MIC_PRM_HW_CORE_LPASS_AUDIO) {
                    adjust(a->hwCore2Votes, &a->peakHwCore2Votes);
                } else if (pid == TB376FC_MIC_PRM_PARAM_RSC_HW_CORE_V2) {
                    adjust(a->hwCoreA6eVotes, nullptr);
                } else if (pid == TB376FC_MIC_PRM_PARAM_RSC_AUDIO_HW_CLK &&
                           subId == TB376FC_MIC_CLK_ID_VA_CORE) {
                    adjust(a->vaClkVotes, nullptr);
                } else if (pid == TB376FC_MIC_PRM_PARAM_RSC_AUDIO_HW_CLK &&
                           subId == TB376FC_MIC_CLK_ID_TX_CORE) {
                    adjust(a->txClkVotes, nullptr);
                } else if (pid == TB376FC_MIC_PRM_PARAM_RSC_AUDIO_HW_CLK &&
                           subId == TB376FC_MIC_CLK_ID_RX_TX_CORE) {
                    adjust(a->rxTxClkVotes, nullptr);
                }
            }
            const uint32_t rspOp = isReq ? TB376FC_MIC_PRM_RSP_REQUEST_HW_RSC
                                         : TB376FC_MIC_PRM_RSP_RELEASE_HW_RSC;
            if (a->use8BytePrmRsp || st != 0u) {
                std::vector<uint8_t> rsp(8u, 0u);
                wrLe32(rsp.data() + 0u, pid);
                wrLe32(rsp.data() + 4u, st);
                a->pushGpr(h.dst_port, h.src_port, h.token, rspOp, rsp);
            } else {
                a->pushGpr(h.dst_port, h.src_port, h.token, rspOp, {0, 0, 0, 0});
            }
        } else if (h.opcode == TB376FC_MIC_APM_CMD_SHMEM_MAP_REGIONS) {
            assert(plen == 20u);
            a->mapped = true;
            std::vector<uint8_t> rsp(4u, 0u);
            wrLe32(rsp.data(), a->memHandle);
            a->pushGpr(h.dst_port, h.src_port, h.token, TB376FC_MIC_APM_RSP_SHMEM_MAP_REGIONS, rsp);
        } else if (h.opcode == TB376FC_MIC_APM_CMD_SHMEM_UNMAP_REGIONS) {
            a->mapped = false;
            a->pushBasicRsp(h, 0u);
        } else if (h.opcode == TB376FC_MIC_APM_CMD_GRAPH_OPEN) {
            assert(plen > 16u);
            const uint32_t tlvSz = rdLe32(pl + 12u);
            assert(16u + tlvSz == plen);
            bool isStreamOpen = false;
            /* Scan TLVs to verify CODEC_DMA_SOURCE & RD_SH_MEM_EP */
            for (uint32_t off = 16u; off + 16u <= plen; ) {
                const uint32_t pid = rdLe32(pl + off + 4u);
                const uint32_t psz = rdLe32(pl + off + 8u);
                if (pid == TB376FC_MIC_APM_PARAM_MODULE_LIST && psz >= 24u) {
                    const uint32_t sg = rdLe32(pl + off + 20u);
                    if (sg == TB376FC_MIC_SG_ID_TX_DEV) a->graphDevOpened = true;
                    if (sg == TB376FC_MIC_SG_ID_TX_STREAM) {
                        isStreamOpen = true;
                        if (!a->failGraphOpenStream) a->graphStreamOpened = true;
                    }
                }
                off += 16u + ((psz + 7u) & ~7u);
            }
            const uint32_t st = (isStreamOpen && a->failGraphOpenStream) ? 7u : a->forceBasicRspStatus;
            a->pushBasicRsp(h, st);
        } else if (h.opcode == TB376FC_MIC_APM_CMD_SET_CFG) {
            for (uint32_t off = 16u; off + 16u <= plen; ) {
                const uint32_t miid = rdLe32(pl + off + 0u);
                const uint32_t pid = rdLe32(pl + off + 4u);
                const uint32_t psz = rdLe32(pl + off + 8u);
                if (miid == TB376FC_MIC_IID_CODEC_DMA_SRC &&
                    pid == TB376FC_MIC_PARAM_CODEC_DMA_INTF_CFG && psz == 12u) {
                    a->lastLpaifType = rdLe32(pl + off + 16u);
                    a->lastIntfIdx = rdLe32(pl + off + 20u);
                    a->lastChMask = rdLe32(pl + off + 24u);
                    a->setCfgSeen = true;
                }
                off += 16u + ((psz + 7u) & ~7u);
            }
            a->pushBasicRsp(h, a->forceBasicRspStatus);
        } else if (h.opcode == TB376FC_MIC_APM_CMD_GRAPH_PREPARE) {
            a->prepared = true;
            a->pushBasicRsp(h, a->forceBasicRspStatus);
        } else if (h.opcode == TB376FC_MIC_APM_CMD_GRAPH_START) {
            a->started = true;
            a->pushBasicRsp(h, a->forceBasicRspStatus);
        } else if (h.opcode == TB376FC_MIC_APM_CMD_GRAPH_STOP) {
            a->started = false;
            a->graphStopCount += 1u;
            a->pushBasicRsp(h, 0u);
        } else if (h.opcode == TB376FC_MIC_APM_CMD_GRAPH_CLOSE) {
            a->graphDevOpened = false;
            a->graphStreamOpened = false;
            a->graphCloseCount += 1u;
            a->pushBasicRsp(h, 0u);
        } else if (h.opcode == TB376FC_MIC_DATA_CMD_RD_SH_MEM_DATA_V2) {
            assert(plen == 32u);
            const uint32_t addrLsw = rdLe32(pl + 0u);
            const uint32_t addrMsw = rdLe32(pl + 4u);
            const uint32_t hnd = rdLe32(pl + 8u);
            const uint32_t bufSz = rdLe32(pl + 12u);
            assert(hnd == a->memHandle);
            if (a->forceRdBasicRspErr != 0u) {
                a->pushBasicRsp(h, a->forceRdBasicRspErr);
                return TB376FC_MIC_OK;
            }
            if (a->dmaMem && addrLsw + bufSz <= a->dmaMemBytes) {
                if (a->forceRdDoneStatus != 0u) {
                    std::memset(a->dmaMem + addrLsw, 0xde, bufSz);
                } else {
                    a->synthesizeAmbientPcm(a->dmaMem + addrLsw, bufSz);
                }
            }
            /* Exact libar-gsl.so gsl_handle_read_buff_done (0x374d0..0x37544) layout (no offset field!):
             * +0:status +4:addr_lsw +8:addr_msw +12:handle +16:data_size +20:ts_lsw +24:ts_msw +28:flags +32:num_frames */
            std::vector<uint8_t> rsp(56u, 0u);
            wrLe32(rsp.data() + 0u, a->forceRdDoneStatus);
            wrLe32(rsp.data() + 4u, addrLsw);
            wrLe32(rsp.data() + 8u, addrMsw);
            wrLe32(rsp.data() + 12u, hnd);
            wrLe32(rsp.data() + 16u, (a->forceRdDoneStatus != 0u) ? 0u : bufSz);
            wrLe32(rsp.data() + 20u, static_cast<uint32_t>(a->nextTsUs & 0xffffffffull));
            wrLe32(rsp.data() + 24u, static_cast<uint32_t>(a->nextTsUs >> 32));
            wrLe32(rsp.data() + 28u, 1u << 31); /* timestamp valid */
            wrLe32(rsp.data() + 32u, 1u);       /* num_frames */
            a->nextTsUs += 10000ull; /* +10 ms */
            a->pushGpr(h.dst_port, h.src_port, h.token, TB376FC_MIC_DATA_RSP_RD_SH_MEM_DONE_V2, rsp);
        }
        return TB376FC_MIC_OK;
    }

    static int recv(void *ctx, void *outBuf, uint32_t outCap, uint32_t *outLen) {
        auto *a = static_cast<MockAdspTx *>(ctx);
        if (a->rxQueue.empty()) {
            if (outLen) *outLen = 0u;
            return TB376FC_MIC_ERR_NOT_FOUND;
        }
        const auto &front = a->rxQueue.front();
        const uint32_t n = static_cast<uint32_t>(front.size());
        if (n > outCap) return TB376FC_MIC_ERR_NO_SPACE;
        std::memcpy(outBuf, front.data(), n);
        if (outLen) *outLen = n;
        a->rxQueue.pop_front();
        return TB376FC_MIC_OK;
    }

    static void udelay(void *, uint32_t) {}

    Tb376fcMicGprOps makeOps() {
        Tb376fcMicGprOps ops{};
        ops.ctx = this;
        ops.is_ready = isReady;
        ops.send = send;
        ops.recv = recv;
        ops.udelay = udelay;
        return ops;
    }
};

/* ========================================================================== */
/* Test 1: WCD939x / SWR2 / VA-TX RO Probe & Setup + ZERO Speaker Touches     */
/* ========================================================================== */

static void testCodecSwr2AndSpeakerSafety() {
    MockMicHw hw;
    hw.initDefaults();
    const Tb376fcMicHwOps ops = hw.makeOps();

    /* 1a. Strictly RO probe: 0 writes, detects WCD939x TX slave <0x0e 0x01170223> */
    Tb376fcMicCodecRoProbe pr{};
    assert(tb376fc_mic_codec_ro_probe(&ops, &pr) == TB376FC_MIC_OK);
    assert(hw.totalWrites == 0u);
    assert(hw.speakerTouches == 0u);
    assert(pr.tlmm_wcd_rst_ok && pr.tlmm_tx_swr_ok && pr.lpi_tx_swr_ok);
    assert(pr.swr2_ok && pr.va_macro_ok && pr.tx_macro_ok);
    assert(pr.swr2_hw_version == 0x02000000u && pr.swr2_master_id == 3u);
    assert(pr.wcd_tx_slave_found && pr.wcd_tx_dev_num == 2u);
    assert(pr.wcd_tx_dev_id48 == TB376FC_MIC_WCD939X_SWR_DEVID48);

    /* 1b. Setup blocked when allow_writes=false */
    Tb376fcMicCodecState st{};
    assert(tb376fc_mic_codec_setup(&ops, TB376FC_MIC_ROUTE_RXTX_TX3_STEREO, false, &st) == TB376FC_MIC_ERR_READONLY);
    assert(hw.totalWrites == 0u);

    /* 1c. Full setup on CODEC_DMA-LPAIF_RXTX-TX-3 stereo (AMIC1 + AMIC3) */
    assert(tb376fc_mic_codec_setup(&ops, TB376FC_MIC_ROUTE_RXTX_TX3_STEREO, true, &st) == TB376FC_MIC_OK);
    assert(st.initialized && st.swr_enumerated && st.micbias_on && st.adcs_enabled && st.macros_enabled);
    assert(st.wcd_dev_num == 2u && st.wcd_chip_id0 == 0x39u);
    assert(hw.resetLowCount == 1u && hw.resetHighCount == 1u);
    assert(hw.speakerTouches == 0u);
    assert(tb376fc_mic_speaker_writes_must_be_zero == 0u);
    /* Verify exact swrm_master_init + wcd939x_init_reg + wcd939x_enable_micbias (0xa4) + wcd939x_enable_req! */
    assert(hw.mmio[TB376FC_MIC_SWR2_BASE + TB376FC_MIC_SWRM_COMP_SW_RESET] == 0x01u);
    assert(hw.mmio[TB376FC_MIC_SWR2_BASE + TB376FC_MIC_SWRM_MCP_BUS_CTRL] == 0x01u);
    assert(hw.mmio[TB376FC_MIC_SWR2_BASE + TB376FC_MIC_SWRM_COMP_CFG_ADDR] == 0x03u);
    assert(hw.mmio[TB376FC_MIC_SWR2_BASE + TB376FC_MIC_SWRM_MCP_CFG_ADDR] == 0x002f0008u);
    assert(hw.mmio[TB376FC_MIC_SWR2_BASE + TB376FC_MIC_SWRM_MCP_FRAME_CTRL_BK1] == 0x0005000fu);
    assert((hw.mmio[TB376FC_MIC_SWR2_BASE + TB376FC_MIC_SWRM_ENUMERATOR_CFG] & 0x80000000u) != 0u);
    assert(hw.mmio[TB376FC_MIC_SWR2_BASE + TB376FC_MIC_SWRM_BUS_CTRL_BASE + (1ull << 12)] == 0x01u);
    assert(hw.mmio[TB376FC_MIC_VA_MACRO_BASE + TB376FC_MIC_VA_SWR_CLK_RST] == 0x01u);
    assert(hw.mmio[TB376FC_MIC_TX_MACRO_BASE + TB376FC_MIC_TX_CLK_MCLK_CTRL] == 0x01u);
    assert(hw.mmio[TB376FC_MIC_TX_MACRO_BASE + TB376FC_MIC_TX_CLK_FS_CNT_CTRL] == 0x01u);
    assert(hw.mmio[TB376FC_MIC_TX_MACRO_BASE + TB376FC_MIC_TX_CLK_SWR_CTRL] == 0x01u);
    assert(hw.wcdRegs[TB376FC_MIC_WCD939X_ANA_BIAS] == 0x80u);
    assert(hw.wcdRegs[TB376FC_MIC_WCD939X_TX_ANA_MODE_01] == 0x00u);
    assert(hw.wcdRegs[TB376FC_MIC_WCD939X_ANA_CLK_CTL] == 0x18u);
    assert(hw.wcdRegs[TB376FC_MIC_WCD939X_DIG_SWR_TX_CLK] == 0x02u);
    assert(hw.wcdRegs[TB376FC_MIC_WCD939X_DIG_TX_REQ_12] == 0x33u);
    assert(hw.wcdRegs[TB376FC_MIC_WCD939X_DIG_CLK_CTL] == 0xf0u);
    assert(hw.wcdRegs[TB376FC_MIC_WCD939X_ANA_TX_CH1] == TB376FC_MIC_WCD939X_ANA_TX_CH1_VAL);
    assert(hw.wcdRegs[TB376FC_MIC_WCD939X_ANA_TX_CH2] == TB376FC_MIC_WCD939X_ANA_TX_CH2_RUN);
    assert(hw.wcdRegs[TB376FC_MIC_WCD939X_ANA_MICB1] == 0xa4u);
    assert(hw.wcdRegs[TB376FC_MIC_WCD939X_ANA_MICB2] == 0xa4u);
    assert(hw.wcdRegs[TB376FC_MIC_WCD939X_ANA_MICB3] == 0xa4u);
    assert(hw.wcdRegs[TB376FC_MIC_WCD939X_TX_CH12_MUX_SEL] == 0x19u);
    assert(st.wcd_r10_rb == 0x33u && st.wcd_micb1_rb == 0xa4u && st.wcd_micb3_rb == 0xa4u);
    /* Verify ALL 4 TX SWR TLMM EGPIOs (138,139,140,152) cleared to LPI & TLMM 139 wakeup bit 7 CLEARED! */
    for (uint32_t g : {138u, 139u, 140u, 152u}) {
        assert((hw.mmio[TB376FC_MIC_TLMM_GPIO_BASE + static_cast<uint64_t>(g) * 0x1000ull] &
                TB376FC_MIC_TLMM_EGPIO_ENABLE) == 0u);
    }
    assert((hw.mmio[TB376FC_MIC_TLMM_GPIO_BASE + 139ull * 0x1000ull + 8ull] & (1u << 7)) == 0u);
    /* Verify TLMM 150 (WCD_RESET_N = lpi_gpio12) SETS BOTH EGPIO_PRESENT | EGPIO_ENABLE | DRV_16MA | OE (0x1bc0)! */
    const uint32_t wantT150 = TB376FC_MIC_TLMM_EGPIO_PRESENT | TB376FC_MIC_TLMM_EGPIO_ENABLE |
                              TB376FC_MIC_TLMM_DRV_16MA | TB376FC_MIC_TLMM_OE_BIT;
    assert(wantT150 == 0x1bc0u);
    assert(hw.mmio[TB376FC_MIC_TLMM_GPIO_BASE + 150ull * 0x1000ull] == wantT150);
    assert(st.tlmm_150_cfg == wantT150);
    /* Verify LPI_TLMM pin 0 wrote ONLY [9:0] (no bit 11 corruption) */
    assert((hw.mmio[TB376FC_MIC_LPI_TLMM_BASE] & 0x1800u) == 0u);
    assert((hw.mmio[TB376FC_MIC_LPI_TLMM_BASE] & 0x03ffu) == TB376FC_MIC_LPI_SWR_CLK_ACTIVE_CFG);
    /* Verify exact lpass_cdc_tx/va_macro_dlkm.ko registers:
     *   VA_MACRO: 0x0094 bit7=0 (SWR_MIC!), 0x00d0/d4/d8=0xcc (EVEN on RXTX_TX3!)
     *   TX_MACRO: 0x042c=0x0a, CFG0=0xc0 (bit7=1 SWR_MIC!), MUTE_CTL(0x0408) bit0=0, CTL=0x24, VOL=92! */
    assert((hw.mmio[TB376FC_MIC_VA_MACRO_BASE + TB376FC_MIC_VA_DMIC_CLK_CTL] & 0x80u) == 0u);
    assert((st.va_r94_rb & 0x80u) == 0u);
    assert(hw.mmio[TB376FC_MIC_VA_MACRO_BASE + TB376FC_MIC_VA_SWR_MIC_CTL0] == 0xccu);
    assert(hw.mmio[TB376FC_MIC_VA_MACRO_BASE + TB376FC_MIC_VA_SWR_MIC_CTL1] == 0xccu);
    assert(hw.mmio[TB376FC_MIC_VA_MACRO_BASE + TB376FC_MIC_VA_SWR_MIC_CTL2] == 0xccu);
    assert(hw.mmio[TB376FC_MIC_TX_MACRO_BASE + TB376FC_MIC_TX_TOP_CFG0] == 0x00u);
    assert(hw.mmio[TB376FC_MIC_TX_MACRO_BASE + TB376FC_MIC_TX_PATH_SEC2] == 0x0au);
    assert(hw.mmio[TB376FC_MIC_TX_MACRO_BASE + TB376FC_MIC_TX_INP_MUX_CFG0_BASE + 1u * 8u] == 0x05u);
    assert(hw.mmio[TB376FC_MIC_TX_MACRO_BASE + TB376FC_MIC_TX_INP_MUX_CFG1_BASE + 1u * 8u] == 0x01u);
    assert(hw.mmio[TB376FC_MIC_TX_MACRO_BASE + TB376FC_MIC_TX_INP_MUX_CFG0_BASE + 2u * 8u] == 0x06u);
    assert(hw.mmio[TB376FC_MIC_TX_MACRO_BASE + TB376FC_MIC_TX_INP_MUX_CFG1_BASE + 2u * 8u] == 0x01u);
    assert(hw.mmio[TB376FC_MIC_TX_MACRO_BASE + TB376FC_MIC_TX_PATH_CFG0_BASE + 2u * 0x80u] == 0xc0u);
    assert(st.tx_dec2_cfg0_rb == 0xc0u);
    assert((hw.mmio[TB376FC_MIC_TX_MACRO_BASE + TB376FC_MIC_TX_PATH_MUTE_CTL_BASE + 2u * 0x80u] & 0x01u) == 0u);
    assert(hw.mmio[TB376FC_MIC_TX_MACRO_BASE + TB376FC_MIC_TX_PATH_CTL_BASE + 2u * 0x80u] == 0x24u);
    assert(st.tx_dec2_ctl_rb == 0x24u);
    assert(hw.mmio[TB376FC_MIC_TX_MACRO_BASE + TB376FC_MIC_TX_VOL_CTL_BASE + 2u * 0x80u] == TB376FC_MIC_TX_DEC_VOL_DEFAULT);
    assert(hw.mmio[TB376FC_MIC_TX_MACRO_BASE + TB376FC_MIC_TX_VOL_CTL_BASE + 3u * 0x80u] == TB376FC_MIC_TX_DEC_VOL_DEFAULT);
    assert(hw.mmio[TB376FC_MIC_TX_MACRO_BASE + TB376FC_MIC_TX_PATH_CFG1_BASE + 2u * 0x80u] == 0x01u);
    /* Verify exact 1-bit PDM Slave DP1 (NO PCM-only 0x01d4/0x01cc/0x01c4!) + Master Port 3 (0x1368=1 bp_mode, 0x137c=0 si>>8)! */
    assert(hw.wcdRegs.find(0x01d4u) == hw.wcdRegs.end());
    assert(hw.wcdRegs.find(0x01ccu) == hw.wcdRegs.end());
    assert(hw.wcdRegs.find(0x01c4u) == hw.wcdRegs.end());
    assert(hw.wcdRegs[0x0130u] == 0x03u && hw.wcdRegs[0x0132u] == 0x01u &&
           hw.wcdRegs[0x0136u] == 0xf0u && hw.wcdRegs[0x0137u] == 0x01u && hw.wcdRegs[0x0138u] == 0x01u);
    assert(hw.mmio[TB376FC_MIC_SWR2_BASE + 0x1364u] == 0x03000001u);
    assert(hw.mmio[TB376FC_MIC_SWR2_BASE + 0x1368u] == 0x01u);
    assert(hw.mmio[TB376FC_MIC_SWR2_BASE + 0x1374u] == 0xf0u);
    assert(hw.mmio[TB376FC_MIC_SWR2_BASE + 0x1378u] == 0x01u);
    assert(hw.mmio[TB376FC_MIC_SWR2_BASE + 0x137cu] == 0x00u);
    assert(hw.mmio.find(TB376FC_MIC_FORBID_SPK_I2C_START) == hw.mmio.end());
    for (uint32_t spkPin = 6u; spkPin <= 9u; ++spkPin) {
        assert(hw.mmio.find(TB376FC_MIC_LPI_TLMM_BASE + static_cast<uint64_t>(spkPin) * 0x1000ull) == hw.mmio.end());
    }

    /* 1d. Teardown mutes decimators & disables MICBIAS while preserving 2.8V code */
    assert(tb376fc_mic_codec_teardown(&ops, &st) == TB376FC_MIC_OK);
    assert(!st.initialized && !st.micbias_on);
    assert(hw.wcdRegs[TB376FC_MIC_WCD939X_ANA_MICB1] == TB376FC_MIC_WCD939X_MICB_2800MV);
    assert(hw.mmio[TB376FC_MIC_TX_MACRO_BASE + TB376FC_MIC_TX_PATH_CTL_BASE + 2u * 0x80u] == TB376FC_MIC_TX_DEC_CTL_MUTE);
    assert(hw.speakerTouches == 0u);

    /* 1e. VA_TX0 stereo route setup + teardown */
    hw.initDefaults();
    assert(tb376fc_mic_codec_setup(&ops, TB376FC_MIC_ROUTE_VA_TX0_STEREO, true, &st) == TB376FC_MIC_OK);
    assert((hw.mmio[TB376FC_MIC_VA_MACRO_BASE + TB376FC_MIC_VA_DMIC_CLK_CTL] & 0x80u) == 0u);
    assert(hw.mmio[TB376FC_MIC_VA_MACRO_BASE + TB376FC_MIC_VA_SWR_MIC_CTL0] == 0xccu);
    assert(hw.mmio[TB376FC_MIC_VA_MACRO_BASE + TB376FC_MIC_VA_SWR_MIC_CTL1] == 0xccu);
    assert(hw.mmio[TB376FC_MIC_VA_MACRO_BASE + TB376FC_MIC_VA_SWR_MIC_CTL2] == 0xccu);
    assert(hw.mmio[TB376FC_MIC_VA_MACRO_BASE + TB376FC_MIC_VA_TX_PATH_CFG0_BASE] == 0xc0u);
    assert(st.tx_dec2_cfg0_rb == 0xc0u);
    assert(hw.mmio[TB376FC_MIC_VA_MACRO_BASE + TB376FC_MIC_VA_TX_PATH_CTL_BASE + 3u * 0x80u] == TB376FC_MIC_TX_DEC_CTL_48K_EN);
    assert(hw.mmio[TB376FC_MIC_VA_MACRO_BASE + TB376FC_MIC_VA_TX_PATH_CTL_BASE + 1u * 0x80u] == TB376FC_MIC_TX_DEC_CTL_48K_EN);
    assert(tb376fc_mic_codec_teardown(&ops, &st) == TB376FC_MIC_OK);
    assert(hw.speakerTouches == 0u);

    /* 1f. Verify every forbidden speaker PA is rejected */
    const uint64_t spkPas[] = {
        0x00a94000ull, 0x00a94100ull, 0x00a97fffull,
        0x07766000ull, 0x07767000ull, 0x07768000ull, 0x07769000ull,
        0x0f10c000ull, 0x0f10d000ull, 0x0f10f000ull, 0x0f126000ull,
        0x0f180000ull, 0x0f190000ull, 0x0f193000ull, 0x0f1ab000ull, 0x0f1af000ull
    };
    for (uint64_t pa : spkPas) {
        assert(tb376fc_mic_is_forbidden_speaker_pa(pa, 4ull));
    }
    /* Allowed mic PAs must NOT be flagged */
    assert(!tb376fc_mic_is_forbidden_speaker_pa(0x0f18b000ull, 4ull)); /* TLMM 139 */
    assert(!tb376fc_mic_is_forbidden_speaker_pa(0x0f196000ull, 4ull)); /* TLMM 150 */
    assert(!tb376fc_mic_is_forbidden_speaker_pa(0x07760000ull, 4ull)); /* LPI 0 */
    assert(!tb376fc_mic_is_forbidden_speaker_pa(0x0776e000ull, 4ull)); /* LPI 14 */
    assert(!tb376fc_mic_is_forbidden_speaker_pa(TB376FC_MIC_SWR2_BASE, 4ull));
    assert(!tb376fc_mic_is_forbidden_speaker_pa(TB376FC_MIC_VA_MACRO_BASE, 4ull));
    assert(!tb376fc_mic_is_forbidden_speaker_pa(TB376FC_MIC_TX_MACRO_BASE, 4ull));
}

/* ========================================================================== */
/* Test 2: GPR v0 + ADSP SPF TX Capture Graph & State Machine                 */
/* ========================================================================== */

static void testGprAndSpfTxCaptureSession() {
    std::vector<uint8_t> dmaRing(TB376FC_MIC_DMA_RING_BYTES, 0u);
    MockAdspTx adsp;
    adsp.dmaMem = dmaRing.data();
    adsp.dmaMemBytes = static_cast<uint32_t>(dmaRing.size());
    const Tb376fcMicGprOps gops = adsp.makeOps();

    /* 2a. Weak-hook absent degradation check (mux not ready => ERR_NOT_READY, no crash) */
    adsp.ready = false;
    Tb376fcMicSpfSession sess{};
    assert(tb376fc_mic_spf_session_init(&sess, &gops, TB376FC_MIC_ROUTE_RXTX_TX3_STEREO,
                                            TB376FC_MIC_FMT_S32_LE_2CH) == TB376FC_MIC_OK);
    assert(tb376fc_mic_spf_session_open_and_start(&sess, 0x20000000u, TB376FC_MIC_DMA_RING_BYTES, 4u, 0u) ==
           TB376FC_MIC_ERR_NOT_READY);
    assert(sess.state == TB376FC_MIC_SPF_IDLE);
    assert(!tb376fc_audio_mux_is_ready());
    uint32_t dummyLen = 99u, dummyIova = 99u;
    assert(tb376fc_audio_gpr_tx_send(dmaRing.data(), 24u) == TB376FC_MIC_ERR_NOT_READY);
    assert(tb376fc_audio_gpr_tx_recv(dmaRing.data(), 64u, &dummyLen) == TB376FC_MIC_ERR_NOT_READY && dummyLen == 0u);
    assert(tb376fc_audio_lpass_smmu_map_dma(0x90000000ull, 4096u, &dummyIova) == TB376FC_MIC_ERR_NOT_READY && dummyIova == 0u);
    assert(tb376fc_audio_lpass_smmu_unmap_dma(0x20000000u, 4096u) == TB376FC_MIC_ERR_NOT_READY);

    /* 2b. Full CODEC_DMA-LPAIF_RXTX-TX-3 Stereo session lifecycle */
    adsp.ready = true;
    assert(tb376fc_mic_spf_session_open_and_start(&sess, 0x20000000u, TB376FC_MIC_DMA_RING_BYTES, 8u, 0u) ==
           TB376FC_MIC_OK);
    assert(sess.state == TB376FC_MIC_SPF_STARTED);
    assert(sess.mem_map_handle == adsp.memHandle);
    assert(sess.va_clk_voted && sess.tx_clk_voted && sess.rx_tx_clk_voted && sess.hw_core_a6e_voted);
    assert(adsp.mapped && adsp.graphDevOpened && adsp.graphStreamOpened && adsp.setCfgSeen && adsp.prepared && adsp.started);
    assert(adsp.lastLpaifType == TB376FC_MIC_LPAIF_TYPE_RXTX);
    assert(adsp.lastIntfIdx == TB376FC_MIC_CODEC_DMA_RXTX_TX3_INTF);
    assert(adsp.lastChMask == 0x06u);

    /* 2c. Stop & close releases clocks, unmaps SHMEM, closes graphs */
    assert(tb376fc_mic_spf_session_stop_and_close(&sess, 8u, 0u) == TB376FC_MIC_OK);
    assert(sess.state == TB376FC_MIC_SPF_STOPPED);
    assert(!adsp.started && !adsp.mapped && !sess.va_clk_voted && !sess.tx_clk_voted &&
           !sess.rx_tx_clk_voted && !sess.hw_core_a6e_voted && sess.mem_map_handle == 0u);

    /* 2d. CODEC_DMA-LPAIF_VA-TX-0 Mono S16_LE session */
    MockAdspTx adspVa;
    adspVa.dmaMem = dmaRing.data();
    adspVa.dmaMemBytes = static_cast<uint32_t>(dmaRing.size());
    const Tb376fcMicGprOps gopsVa = adspVa.makeOps();
    assert(tb376fc_mic_spf_session_init(&sess, &gopsVa, TB376FC_MIC_ROUTE_VA_TX0_MONO,
                                            TB376FC_MIC_FMT_S16_LE_1CH) == TB376FC_MIC_OK);
    assert(tb376fc_mic_spf_session_open_and_start(&sess, 0x20100000u, TB376FC_MIC_DMA_RING_BYTES, 8u, 0u) ==
           TB376FC_MIC_OK);
    assert(adspVa.lastLpaifType == TB376FC_MIC_LPAIF_TYPE_VA);
    assert(adspVa.lastIntfIdx == TB376FC_MIC_CODEC_DMA_VA_TX0_INTF);
    assert(adspVa.lastChMask == 0x01u);
    assert(tb376fc_mic_spf_session_stop_and_close(&sess, 8u, 0u) == TB376FC_MIC_OK);
}

/* ========================================================================== */
/* Test 3: End-to-End DMA Capture -> IOAudio2 Ring Producer, Stats & 24M PLL  */
/* ========================================================================== */

static void testDmaCaptureToIoAudio2RingAndPll() {
    std::vector<uint8_t> dmaRing(TB376FC_MIC_DMA_RING_BYTES, 0u);
    MockAdspTx adsp;
    adsp.dmaMem = dmaRing.data();
    adsp.dmaMemBytes = static_cast<uint32_t>(dmaRing.size());
    const Tb376fcMicGprOps gops = adsp.makeOps();

    Tb376fcMicSpfSession sess{};
    assert(tb376fc_mic_spf_session_init(&sess, &gops, TB376FC_MIC_ROUTE_RXTX_TX3_STEREO,
                                            TB376FC_MIC_FMT_S32_LE_2CH) == TB376FC_MIC_OK);
    assert(tb376fc_mic_spf_session_open_and_start(&sess, 0x20000000u, TB376FC_MIC_DMA_RING_BYTES, 8u, 0u) ==
           TB376FC_MIC_OK);

    /* Allocate 15,360-frame IOAudio2 capture ring & 40B engine status */
    std::vector<uint8_t> ioa2Buf(TB376FC_MIC_IO_BUFFER_BYTES, 0u);
    Tb376fcMicPcmRing ring{};
    assert(tb376fc_mic_ring_init(&ring, ioa2Buf.data(), TB376FC_MIC_IO_BUFFER_FRAMES,
                                     TB376FC_MIC_FRAME_BYTES_S32_2CH) == TB376FC_MIC_OK);
    volatile Tb376fcMicIoAudio2EngineStatus engStatus{};
    const uint64_t t0 = UINT64_C(1000000000);
    const uint64_t seed = 2ull;
    tb376fc_mic_zero_ts_reset(&engStatus, t0, seed);

    Tb376fcMicGainState gs{};
    tb376fc_mic_gain_init(&gs, 100u, false);
    std::vector<uint8_t> convBuf(TB376FC_MIC_PERIOD_BYTES_S32, 0u);

    uint64_t anchor = t0, lastHost = t0, lastWrap = 0ull, pendingObs = 0ull, nzTotal = 0ull;
    uint32_t wrapsPublished = 0u;
    const uint32_t kTotalPeriods = 160u; /* 1.6 seconds = 5 exact 320 ms wraps @ 48 kHz */

    for (uint32_t p = 0u; p < kTotalPeriods; ++p) {
        const uint32_t slot = p % TB376FC_MIC_DMA_SLOTS;
        const uint32_t off = slot * TB376FC_MIC_PERIOD_BYTES_S32;
        uint32_t tok = 0u;
        assert(tb376fc_mic_spf_session_post_rx_buf(&sess, off, TB376FC_MIC_PERIOD_BYTES_S32, &tok) ==
               TB376FC_MIC_OK);

        Tb376fcMicRdDoneInfo done{};
        bool got = false;
        assert(tb376fc_mic_spf_session_poll_rx_done(&sess, &done, &got) == TB376FC_MIC_OK && got);
        assert(done.token == tok && done.actual_data_size == TB376FC_MIC_PERIOD_BYTES_S32 && done.status == 0u);

        const uint8_t *slotPtr = dmaRing.data() + done.buf_addr_lsw + done.offset;
        Tb376fcMicPcmStats stats{};
        assert(tb376fc_mic_analyze_pcm(slotPtr, TB376FC_MIC_FMT_S32_LE_2CH,
                                           TB376FC_MIC_PERIOD_FRAMES, &stats) == TB376FC_MIC_OK);
        assert(stats.ambient_detected);
        assert(stats.nonzero_frames > 450u);
        assert(stats.rms_abs > 40000000u && stats.peak_abs >= stats.rms_abs);
        assert(stats.clipped_samples == 0u);
        assert(std::abs(stats.dc_mean_ch0) < 10000000);

        assert(tb376fc_mic_convert_pcm(&gs, slotPtr, TB376FC_MIC_FMT_S32_LE_2CH,
                                           convBuf.data(), TB376FC_MIC_FMT_S32_LE_2CH,
                                           TB376FC_MIC_PERIOD_FRAMES) == TB376FC_MIC_OK);
        const uint32_t nz = tb376fc_mic_ioa2_produce_period(
            &ring, &engStatus, convBuf.data(), TB376FC_MIC_PERIOD_FRAMES, &nzTotal);
        assert(nz > 450u);

        /* Simulate 24 MHz wall clock (tpf=500) with +/-400 us OS poll jitter */
        const uint64_t capturedFrames = static_cast<uint64_t>(p + 1u) * TB376FC_MIC_PERIOD_FRAMES;
        const int64_t jitterTicks = (static_cast<int64_t>((p * 17u) % 19u) - 4) * 1200; /* -200..+750 us */
        const uint64_t nowTicks = t0 + capturedFrames * TB376FC_MIC_TICKS_PER_FRAME_24M +
                                  static_cast<uint64_t>((jitterTicks > 0) ? jitterTicks : 0);
        const uint64_t prevSt = engStatus.sample_time;
        const uint64_t prevHt = engStatus.host_time;
        if (tb376fc_mic_zero_ts_advance_pll(
                &engStatus, capturedFrames, nowTicks, TB376FC_MIC_IO_BUFFER_FRAMES,
                seed, &anchor, &lastHost, &lastWrap, &pendingObs, TB376FC_MIC_TICKS_PER_FRAME_24M)) {
            wrapsPublished += 1u;
            assert(engStatus.sample_time > prevSt);
            assert(engStatus.host_time > prevHt);
            assert(engStatus.host_time <= nowTicks); /* HALS_IOClock.cpp:105 invariant! */
            assert(engStatus.seed == seed);
        }
    }
    assert(ring.total_frames_written == static_cast<uint64_t>(kTotalPeriods) * TB376FC_MIC_PERIOD_FRAMES);
    assert(engStatus.input_position == ring.total_frames_written);
    assert(nzTotal > 70000ull);
    assert(wrapsPublished == 5u);
    assert(sess.dma_errors == 0u);

    /* Verify S32_LE -> S16_LE 2-ch conversion + mute ramp */
    std::vector<uint8_t> s16Out(TB376FC_MIC_PERIOD_BYTES_S16, 0u);
    assert(tb376fc_mic_convert_pcm(&gs, dmaRing.data(), TB376FC_MIC_FMT_S32_LE_2CH,
                                       s16Out.data(), TB376FC_MIC_FMT_S16_LE_2CH,
                                       TB376FC_MIC_PERIOD_FRAMES) == TB376FC_MIC_OK);
    Tb376fcMicPcmStats st16{};
    assert(tb376fc_mic_analyze_pcm(s16Out.data(), TB376FC_MIC_FMT_S16_LE_2CH,
                                       TB376FC_MIC_PERIOD_FRAMES, &st16) == TB376FC_MIC_OK);
    assert(st16.ambient_detected && st16.rms_abs > 500u && st16.clipped_samples == 0u);

    /* Verify J820AP AID2029 4-ch S32_LE & S16_LE upmix (L,R -> L,R,L,R) and 245,760 B ring */
    std::vector<uint8_t> s32Quad(TB376FC_MIC_PERIOD_BYTES_S32_4CH, 0u);
    assert(tb376fc_mic_convert_pcm(&gs, dmaRing.data(), TB376FC_MIC_FMT_S32_LE_2CH,
                                       s32Quad.data(), TB376FC_MIC_FMT_S32_LE_4CH,
                                       TB376FC_MIC_PERIOD_FRAMES) == TB376FC_MIC_OK);
    for (uint32_t f = 0u; f < TB376FC_MIC_PERIOD_FRAMES; ++f) {
        const uint8_t *q = s32Quad.data() + static_cast<size_t>(f) * TB376FC_MIC_FRAME_BYTES_S32_4CH;
        const uint32_t c0 = rdLe32(q + 0u);
        const uint32_t c1 = rdLe32(q + 4u);
        const uint32_t c2 = rdLe32(q + 8u);
        const uint32_t c3 = rdLe32(q + 12u);
        assert(c2 == c0 && c3 == c1);
    }
    Tb376fcMicPcmStats stQuad{};
    assert(tb376fc_mic_analyze_pcm(s32Quad.data(), TB376FC_MIC_FMT_S32_LE_4CH,
                                       TB376FC_MIC_PERIOD_FRAMES, &stQuad) == TB376FC_MIC_OK);
    assert(stQuad.ambient_detected && stQuad.nonzero_frames > 450u && stQuad.clipped_samples == 0u);

    std::vector<uint8_t> ioa2QuadBuf(TB376FC_MIC_IO_BUFFER_BYTES_4CH, 0u);
    Tb376fcMicPcmRing quadRing{};
    assert(tb376fc_mic_ring_init(&quadRing, ioa2QuadBuf.data(), TB376FC_MIC_IO_BUFFER_FRAMES,
                                     TB376FC_MIC_FRAME_BYTES_S32_4CH) == TB376FC_MIC_OK);
    uint64_t quadNz = 0ull;
    const uint32_t qProduced = tb376fc_mic_ioa2_produce_period(
        &quadRing, nullptr, s32Quad.data(), TB376FC_MIC_PERIOD_FRAMES, &quadNz);
    assert(qProduced > 450u && quadNz == static_cast<uint64_t>(qProduced));

    std::vector<uint8_t> s16Quad(TB376FC_MIC_PERIOD_BYTES_S16_4CH, 0u);
    assert(tb376fc_mic_convert_pcm(&gs, dmaRing.data(), TB376FC_MIC_FMT_S32_LE_2CH,
                                       s16Quad.data(), TB376FC_MIC_FMT_S16_LE_4CH,
                                       TB376FC_MIC_PERIOD_FRAMES) == TB376FC_MIC_OK);
    Tb376fcMicPcmStats stQuad16{};
    assert(tb376fc_mic_analyze_pcm(s16Quad.data(), TB376FC_MIC_FMT_S16_LE_4CH,
                                       TB376FC_MIC_PERIOD_FRAMES, &stQuad16) == TB376FC_MIC_OK);
    assert(stQuad16.ambient_detected && stQuad16.rms_abs > 500u && stQuad16.clipped_samples == 0u);

    /* Verify pure-integer 1-pole DC blocker strips ~+1.8e9 / -2.0e9 WCD939x DC offset cleanly without pop */
    Tb376fcMicGainState dcGs{};
    tb376fc_mic_gain_init(&dcGs, 100u, false);
    dcGs.current_gain_q15 = TB376FC_MIC_Q15_UNITY;
    dcGs.dc_block_enable = true;
    std::vector<int32_t> dcBiased(TB376FC_MIC_PERIOD_FRAMES * 2u, 0);
    for (uint32_t f = 0u; f < TB376FC_MIC_PERIOD_FRAMES; ++f) {
        const int32_t ac = static_cast<int32_t>(
            std::sin(2.0 * 3.14159265358979323846 * 1000.0 * static_cast<double>(f) / 48000.0) * 50000000.0);
        dcBiased[f * 2u + 0u] = 1800000000 + ac;
        dcBiased[f * 2u + 1u] = -1950000000 - ac;
    }
    std::vector<uint8_t> dcCleanOut(TB376FC_MIC_PERIOD_BYTES_S16_4CH, 0u);
    /* Run 6 periods (~60 ms) so filter settles completely, checking sample 0 pop on period 0 */
    for (uint32_t p = 0u; p < 6u; ++p) {
        assert(tb376fc_mic_convert_pcm(&dcGs, dcBiased.data(), TB376FC_MIC_FMT_S32_LE_2CH,
                                           dcCleanOut.data(), TB376FC_MIC_FMT_S16_LE_4CH,
                                           TB376FC_MIC_PERIOD_FRAMES) == TB376FC_MIC_OK);
        if (p == 0u) {
            const int16_t firstS0 = static_cast<int16_t>(
                static_cast<uint16_t>(dcCleanOut[0]) | (static_cast<uint16_t>(dcCleanOut[1]) << 8));
            assert(firstS0 == 0);
        }
    }
    Tb376fcMicPcmStats stDcClean{};
    assert(tb376fc_mic_analyze_pcm(dcCleanOut.data(), TB376FC_MIC_FMT_S16_LE_4CH,
                                       TB376FC_MIC_PERIOD_FRAMES, &stDcClean) == TB376FC_MIC_OK);
    assert(stDcClean.ambient_detected);
    assert(stDcClean.clipped_samples == 0u);
    assert(stDcClean.peak_abs > 500u && stDcClean.peak_abs < 1200u);
    assert(std::abs(stDcClean.dc_mean_ch0) < 32 && std::abs(stDcClean.dc_mean_ch1) < 32);

    /* Verify silence, DC-stuck rail, and clipping detection */
    std::vector<int32_t> silent(TB376FC_MIC_PERIOD_FRAMES * 2u, 0);
    Tb376fcMicPcmStats stSil{};
    assert(tb376fc_mic_analyze_pcm(silent.data(), TB376FC_MIC_FMT_S32_LE_2CH,
                                       TB376FC_MIC_PERIOD_FRAMES, &stSil) == TB376FC_MIC_OK);
    assert(!stSil.ambient_detected && stSil.nonzero_frames == 0u && stSil.peak_abs == 0u);

    std::vector<int32_t> dcStuck(TB376FC_MIC_PERIOD_FRAMES * 2u, 0x7fffffff);
    Tb376fcMicPcmStats stDc{};
    assert(tb376fc_mic_analyze_pcm(dcStuck.data(), TB376FC_MIC_FMT_S32_LE_2CH,
                                       TB376FC_MIC_PERIOD_FRAMES, &stDc) == TB376FC_MIC_OK);
    assert(!stDc.ambient_detected);
    assert(stDc.clipped_samples == TB376FC_MIC_PERIOD_FRAMES * 2u);
    assert(stDc.dc_mean_ch0 == 0x7fffffff);

    /* Verify 19.2 MHz (tpf=400) PLL future-timestamp deferral */
    volatile Tb376fcMicIoAudio2EngineStatus st19{};
    tb376fc_mic_zero_ts_reset(&st19, t0, 7ull);
    uint64_t a19 = t0, lh19 = t0, lw19 = 0ull, po19 = 0ull;
    const uint64_t earlyNow = t0 + TB376FC_MIC_IO_BUFFER_FRAMES * 400ull - 80000ull; /* 4.16 ms early */
    /* First poll is too early -> PLL must defer rather than publish host_time > now */
    const bool pubEarly = tb376fc_mic_zero_ts_advance_pll(
        &st19, TB376FC_MIC_IO_BUFFER_FRAMES, earlyNow, TB376FC_MIC_IO_BUFFER_FRAMES,
        7ull, &a19, &lh19, &lw19, &po19, TB376FC_MIC_TICKS_PER_FRAME_19M2);
    assert(!pubEarly && st19.sample_time == 0ull && po19 != 0ull);
    const uint64_t onTime = t0 + TB376FC_MIC_IO_BUFFER_FRAMES * 400ull + 1000ull;
    const bool pubOk = tb376fc_mic_zero_ts_advance_pll(
        &st19, TB376FC_MIC_IO_BUFFER_FRAMES, onTime, TB376FC_MIC_IO_BUFFER_FRAMES,
        7ull, &a19, &lh19, &lw19, &po19, TB376FC_MIC_TICKS_PER_FRAME_19M2);
    assert(pubOk && st19.sample_time == TB376FC_MIC_IO_BUFFER_FRAMES && st19.host_time <= onTime);

    assert(tb376fc_mic_spf_session_stop_and_close(&sess, 8u, 0u) == TB376FC_MIC_OK);
}

/* ========================================================================== */
/* Test 4: Forbidden PA, WC Safety & Adversarial Corrupted GPR/DMA Inputs     */
/* ========================================================================== */

static void testAdversarialAndSafetyGuards() {
    /* 4a. Forbidden PA boundaries & 64-bit wraparound */
    assert(tb376fc_mic_is_forbidden_pa(0x0f000000ull, 4ull));
    assert(tb376fc_mic_is_forbidden_pa(0x0f0ffffcull, 4ull));
    assert(!tb376fc_mic_is_forbidden_pa(0x0f100000ull, 4ull));
    assert(tb376fc_mic_is_forbidden_pa(0xfc800000ull, 4ull));
    assert(tb376fc_mic_is_forbidden_pa(0xfc7ffff0ull, 32ull)); /* straddling start */
    assert(tb376fc_mic_is_forbidden_pa(0x9f4110000ull, 4096ull));
    assert(tb376fc_mic_is_forbidden_pa(UINT64_MAX - 8ull, 32ull)); /* overflow */

    /* 4b. SHMEM_MAP & RD_SH_MEM_V2 bounds / alignment / forbidden-PA rejection */
    uint8_t pkt[256];
    uint32_t plen = 0u;
    assert(tb376fc_mic_spf_build_shmem_map(1u, 0x2002u, 1u, 0xfc800000ull, 1u, 4096u, pkt, sizeof(pkt), &plen) ==
           TB376FC_MIC_ERR_FORBIDDEN_PA);
    assert(tb376fc_mic_spf_build_shmem_map(1u, 0x2002u, 1u, 0x20000004ull, 1u, 4096u, pkt, sizeof(pkt), &plen) ==
           TB376FC_MIC_ERR_BOUNDS); /* not 4K aligned */
    assert(tb376fc_mic_spf_build_shmem_map(1u, 0x2002u, 1u, 0x100000000ull, 1u, 4096u, pkt, sizeof(pkt), &plen) ==
           TB376FC_MIC_ERR_BOUNDS); /* >= 4 GiB */
    assert(tb376fc_mic_spf_build_rd_shmem_v2(0x2002u, 0x4029u, 1u, 0u, 0x1000u, 0u, 3840u, pkt, sizeof(pkt), &plen) ==
           TB376FC_MIC_ERR_BOUNDS); /* handle == 0 */
    assert(tb376fc_mic_spf_build_rd_shmem_v2(0x2002u, 0x4029u, 1u, 0x1234u, 0x1000u, 0u, 3u, pkt, sizeof(pkt), &plen) ==
           TB376FC_MIC_ERR_BOUNDS); /* odd byte size */
    assert(tb376fc_mic_spf_build_rd_shmem_v2(0x2002u, 0x4029u, 1u, 0x1234u, 0xfc800000ull, 0u, 3840u, pkt, sizeof(pkt), &plen) ==
           TB376FC_MIC_ERR_FORBIDDEN_PA);

    /* 4c. Adversarial corrupted GPR / RD_DONE_V2 packets */
    Tb376fcMicGprHdr h{};
    const uint8_t *pl = nullptr;
    uint32_t plLen = 0u;
    uint8_t bad[64] = {};
    assert(tb376fc_mic_gpr_decode(bad, 12u, &h, &pl, &plLen) == TB376FC_MIC_ERR_GPR); /* truncated */
    wrLe32(bad, (64u << 8) | (6u << 4) | 1u); /* bad version = 1 */
    assert(tb376fc_mic_gpr_decode(bad, sizeof(bad), &h, &pl, &plLen) == TB376FC_MIC_ERR_GPR);
    wrLe32(bad, (128u << 8) | (6u << 4) | 0u); /* declared sz > pkt_len */
    assert(tb376fc_mic_gpr_decode(bad, sizeof(bad), &h, &pl, &plLen) == TB376FC_MIC_ERR_GPR);
    wrLe32(bad, (24u << 8) | (4u << 4) | 0u); /* hdr_words < 6 */
    assert(tb376fc_mic_gpr_decode(bad, sizeof(bad), &h, &pl, &plLen) == TB376FC_MIC_ERR_GPR);

    /* Valid GPR header with RD_DONE_V2 payload, then mutate handle & actual_data_size */
    uint8_t rdDonePkt[64] = {};
    wrLe32(rdDonePkt + 0u, (60u << 8) | (6u << 4) | 0u);
    wrLe32(rdDonePkt + 20u, TB376FC_MIC_DATA_RSP_RD_SH_MEM_DONE_V2);
    wrLe32(rdDonePkt + 24u + 12u, 0xdeadbeefu); /* mismatched handle */
    wrLe32(rdDonePkt + 24u + 16u, 3840u);
    Tb376fcMicRdDoneInfo info{};
    assert(tb376fc_mic_spf_parse_rd_done_v2(rdDonePkt, 60u, 0x55aa1001u, 65536u, &info) ==
           TB376FC_MIC_ERR_DMA);
    /* Fix handle, overflow actual_data_size past DMA ring */
    wrLe32(rdDonePkt + 24u + 12u, 0x55aa1001u);
    wrLe32(rdDonePkt + 24u + 16u, 80000u);
    assert(tb376fc_mic_spf_parse_rd_done_v2(rdDonePkt, 60u, 0x55aa1001u, 65536u, &info) ==
           TB376FC_MIC_ERR_BOUNDS);
    /* Verify large timestamp_lsw at +20 (> DMA ring size!) is NOT misread as offset */
    wrLe32(rdDonePkt + 24u + 16u, 3840u);
    wrLe32(rdDonePkt + 24u + 20u, 0x12345678u);
    wrLe32(rdDonePkt + 24u + 24u, 0x00000001u);
    wrLe32(rdDonePkt + 24u + 28u, 0x80000000u);
    assert(tb376fc_mic_spf_parse_rd_done_v2(rdDonePkt, 60u, 0x55aa1001u, 65536u, &info) ==
           TB376FC_MIC_OK);
    assert(info.offset == 0u && info.actual_data_size == 3840u &&
           info.timestamp_us == UINT64_C(0x0000000112345678) && info.flags == 0x80000000u);
    /* Truncated RD_DONE payload (only 20 B instead of >= 32 B) */
    wrLe32(rdDonePkt + 0u, (44u << 8) | (6u << 4) | 0u);
    assert(tb376fc_mic_spf_parse_rd_done_v2(rdDonePkt, 44u, 0x55aa1001u, 65536u, &info) ==
           TB376FC_MIC_ERR_GPR);
}

static uint32_t gMicDrv2Locks = 0u;
static uint32_t gMicDrv2Unlocks = 0u;
static int32_t  gMicDrv2Depth = 0;

static void testMicVrmSingleCmdRpmhSequence() {
    struct MockMicRsc {
        uint32_t irqEn = 0x1fu;
        uint32_t irqSt = 0u;
        uint32_t status[5] = { 1u, 1u, 1u, 1u, 1u };
        uint32_t ctrl[5] = {};
        uint32_t cmdEn[5] = {};
        uint32_t waitCmpl[5] = {};
        uint32_t cmdAddr[5][4] = {};
        uint32_t cmdData[5][4] = {};
        uint32_t cmdStat[5][4] = {};
        uint32_t trigCount = 0u;
        uint32_t addrs[12] = {};
        uint32_t datas[12] = {};
        uint32_t enMasks[12] = {};
        bool sawUnlocked = false;
        uint32_t lastTcs = 0u;
        uint32_t postDelay = 0u;
        bool inFlight = false;

        static uint32_t rd32(void *p, uint32_t off) {
            auto *h = static_cast<MockMicRsc *>(p);
            if (gMicDrv2Depth != 1) h->sawUnlocked = true;
            if (off == 0u) return 0x00030000u;
            if (off == 0x0d00u) return h->irqEn;
            if (off == 0x0d04u) return h->irqSt;
            const uint32_t rel = off - 0x0d00u;
            const uint32_t t = rel / 0x02a0u;
            const uint32_t r = rel % 0x02a0u;
            if (t < 5u) {
                if (r == 0x20u) return h->waitCmpl[t];
                if (r == 0x24u) return h->ctrl[t];
                if (r == 0x28u) {
                    if (h->inFlight && t == h->lastTcs && h->postDelay >= 20u) {
                        h->status[t] = 1u;
                        h->irqSt |= (1u << t);
                        h->cmdStat[t][0] = TB376FC_IPC2_RPMH_CMD_STAT_ISSUED | TB376FC_IPC2_RPMH_CMD_STAT_COMPL;
                    }
                    return h->status[t];
                }
                if (r == 0x2cu) return h->cmdEn[t];
                if (r == 0x40u) return h->cmdStat[t][0];
            }
            return 0u;
        }
        static void wr32(void *p, uint32_t off, uint32_t val) {
            auto *h = static_cast<MockMicRsc *>(p);
            if (gMicDrv2Depth != 1) h->sawUnlocked = true;
            if (off == 0x0d00u) { h->irqEn = val; return; }
            if (off == 0x0d08u) { h->irqSt &= ~val; return; }
            const uint32_t rel = off - 0x0d00u;
            const uint32_t t = rel / 0x02a0u;
            const uint32_t r = rel % 0x02a0u;
            if (t < 5u) {
                if (r == 0x20u) h->waitCmpl[t] = val;
                else if (r == 0x2cu) h->cmdEn[t] = val;
                else if (r == 0x38u) h->cmdAddr[t][0] = val;
                else if (r == 0x3cu) h->cmdData[t][0] = val;
                else if (r == 0x24u) {
                    const uint32_t prev = h->ctrl[t];
                    h->ctrl[t] = val;
                    if ((prev & TB376FC_IPC2_RPMH_TCS_CTRL_TRIGGER) == 0u &&
                        (val & TB376FC_IPC2_RPMH_TCS_CTRL_TRIGGER) != 0u) {
                        if (h->trigCount < 12u) {
                            h->addrs[h->trigCount] = h->cmdAddr[t][0];
                            h->datas[h->trigCount] = h->cmdData[t][0];
                            h->enMasks[h->trigCount] = h->cmdEn[t];
                        }
                        h->trigCount += 1u;
                        h->lastTcs = t;
                        h->postDelay = 0u;
                        h->inFlight = true;
                        h->status[t] = 0u;
                        h->cmdStat[t][0] = TB376FC_IPC2_RPMH_CMD_STAT_ISSUED;
                    }
                }
            }
        }
        static void udelay(void *p, uint32_t us) {
            auto *h = static_cast<MockMicRsc *>(p);
            if (h->inFlight) h->postDelay += us;
        }
    } rsc;

    gMicDrv2Locks = gMicDrv2Unlocks = 0u;
    gMicDrv2Depth = 0;
    const Tb376fcIpc2RpmhIoOps io = { &rsc, MockMicRsc::rd32, MockMicRsc::wr32, MockMicRsc::udelay };
    const uint32_t candTcs[4] = { 4u, 3u, 1u, 0u };
    /* Exact 3 WCD939x codec rails: ldob5 (1200mV NPM), ldob7 (1800mV NPM), bobb1 (3300mV AUTO) */
    assert(tb376fc_ipc2_rpmh_vote_vrm_rail(&io, candTcs, 4u, 0x40f00u, 1200u, 4u, true, 200u) == 0);
    assert(tb376fc_ipc2_rpmh_vote_vrm_rail(&io, candTcs, 4u, 0x41b00u, 1800u, 4u, true, 200u) == 0);
    assert(tb376fc_ipc2_rpmh_vote_vrm_rail(&io, candTcs, 4u, 0x40300u, 3300u, 2u, true, 200u) == 0);
    assert(rsc.trigCount == 9u);
    assert(!rsc.sawUnlocked);
    assert(gMicDrv2Locks == 9u && gMicDrv2Unlocks == 9u && gMicDrv2Depth == 0);
    for (uint32_t i = 0u; i < 9u; ++i) {
        assert(rsc.enMasks[i] == 0x1u); /* strictly 1 cmd per Active TCS */
    }
    /* Verify strict VOLT (+0x0) -> MODE (+0x8) -> ENABLE (+0x4) order for all 3 rails */
    assert(rsc.addrs[0] == 0x40f00u && rsc.datas[0] == 1200u);
    assert(rsc.addrs[1] == 0x40f08u && rsc.datas[1] == 4u);
    assert(rsc.addrs[2] == 0x40f04u && rsc.datas[2] == 1u);
    assert(rsc.addrs[3] == 0x41b00u && rsc.datas[3] == 1800u);
    assert(rsc.addrs[4] == 0x41b08u && rsc.datas[4] == 4u);
    assert(rsc.addrs[5] == 0x41b04u && rsc.datas[5] == 1u);
    assert(rsc.addrs[6] == 0x40300u && rsc.datas[6] == 3300u);
    assert(rsc.addrs[7] == 0x40308u && rsc.datas[7] == 2u);
    assert(rsc.addrs[8] == 0x40304u && rsc.datas[8] == 1u);
}

static void testMicRingConfigChangeAndBounds() {
    std::vector<uint8_t> backing(TB376FC_MIC_IO_BUFFER_BYTES_4CH, 0xAAu);
    Tb376fcMicPcmRing ring{};
    assert(tb376fc_mic_ring_init(&ring, backing.data(), TB376FC_MIC_IO_BUFFER_FRAMES,
                                 TB376FC_MIC_FRAME_BYTES_S16_4CH) == TB376FC_MIC_OK);
    std::vector<uint8_t> periodSrc(TB376FC_MIC_PERIOD_BYTES_S32_4CH, 0x55u);
    volatile Tb376fcMicIoAudio2EngineStatus st{};
    uint64_t nz = 0ull;

    /* Produce at S16_4CH (8 B/frame), then reconfig across all supported formats cleanly */
    assert(tb376fc_mic_ioa2_produce_period(&ring, &st, periodSrc.data(),
                                           TB376FC_MIC_PERIOD_FRAMES, &nz) == TB376FC_MIC_PERIOD_FRAMES);
    assert(ring.hw_write_cursor == TB376FC_MIC_PERIOD_FRAMES);

    const uint32_t strides[] = { 16u, 8u, 4u, 2u, 16u };
    for (uint32_t bpf : strides) {
        assert(tb376fc_mic_ring_reconfig(&ring, bpf, backing.size()) == TB376FC_MIC_OK);
        assert(ring.frame_bytes == bpf && ring.hw_write_cursor == 0ull);
        /* Verify stale ring data was wiped to zero */
        uint8_t any = 0u;
        for (size_t i = 0u; i < 256u; ++i) any |= backing[i];
        assert(any == 0u);
        assert(tb376fc_mic_ioa2_produce_period(&ring, &st, periodSrc.data(),
                                               TB376FC_MIC_PERIOD_FRAMES, &nz) == TB376FC_MIC_PERIOD_FRAMES);
        assert(ring.hw_write_cursor == TB376FC_MIC_PERIOD_FRAMES);
    }

    /* Negative guards: invalid frame_bytes, undersized backing, oversized period_frames */
    assert(tb376fc_mic_ring_reconfig(&ring, 0u, backing.size()) == TB376FC_MIC_ERR_ARG);
    assert(tb376fc_mic_ring_reconfig(&ring, 3u, backing.size()) == TB376FC_MIC_ERR_ARG);
    assert(tb376fc_mic_ring_reconfig(&ring, 32u, backing.size()) == TB376FC_MIC_ERR_ARG);
    assert(tb376fc_mic_ring_reconfig(&ring, 16u, backing.size() - 1u) == TB376FC_MIC_ERR_BOUNDS);
    assert(ring.frame_bytes == 16u); /* failed reconfig left state intact */
    assert(tb376fc_mic_ioa2_produce_period(&ring, &st, periodSrc.data(),
                                           TB376FC_MIC_IO_BUFFER_FRAMES + 1u, &nz) == 0u);
}

static void testDmaErrorSlotRetirementAndS2IdlePark() {
    std::vector<uint8_t> dmaRing(TB376FC_MIC_DMA_RING_BYTES, 0u);
    MockAdspTx adsp;
    adsp.dmaMem = dmaRing.data();
    adsp.dmaMemBytes = static_cast<uint32_t>(dmaRing.size());
    adsp.use8BytePrmRsp = true;
    const Tb376fcMicGprOps gops = adsp.makeOps();

    Tb376fcMicSpfSession sess{};
    assert(tb376fc_mic_spf_session_init(&sess, &gops, TB376FC_MIC_ROUTE_RXTX_TX3_STEREO,
                                        TB376FC_MIC_FMT_S32_LE_2CH) == TB376FC_MIC_OK);
    assert(tb376fc_mic_spf_session_open_and_start(&sess, 0x20000000u, TB376FC_MIC_DMA_RING_BYTES, 8u, 0u) ==
           TB376FC_MIC_OK);

    /* 7a. Inject 4 consecutive RD_SH_MEM_DONE_V2 DMA errors (status != 0):
     *     every slot MUST retire (*out_got_done == true, ERR_DMA) so inFlightSlots drops to 0
     *     and tb376fc_a1_mic_should_park_indefinite() unblocks S2Idle park! */
    adsp.forceRdDoneStatus = 0x10u;
    uint32_t inFlight = 0u;
    uint32_t nextSlot = 0u;
    for (uint32_t k = 0u; k < TB376FC_MIC_PREPOST_SLOTS; ++k) {
        const uint32_t off = (nextSlot % TB376FC_MIC_DMA_SLOTS) * TB376FC_MIC_PERIOD_BYTES_S32;
        assert(tb376fc_mic_spf_session_post_rx_buf(&sess, off, TB376FC_MIC_PERIOD_BYTES_S32, nullptr) ==
               TB376FC_MIC_OK);
        nextSlot += 1u;
        inFlight += 1u;
    }
    assert(inFlight == TB376FC_MIC_PREPOST_SLOTS);
    assert(tb376fc_a1_mic_should_park_indefinite(TB376FC_A1_TIER_T1_POLL_VPU_AHIT, 0u, inFlight) == 0);

    /* Drain all 4 errored completions (mimicking idle drain after stopIOEngine) */
    for (uint32_t d = 0u; d < TB376FC_MIC_PREPOST_SLOTS; ++d) {
        Tb376fcMicRdDoneInfo done{};
        bool got = false;
        const int rc = tb376fc_mic_spf_session_poll_rx_done(&sess, &done, &got);
        assert(rc == TB376FC_MIC_ERR_DMA);
        assert(got);
        assert(done.status == 0x10u);
        inFlight -= 1u;
    }
    assert(inFlight == 0u);
    assert(sess.dma_errors == TB376FC_MIC_PREPOST_SLOTS);
    assert(sess.completed_buffers == TB376FC_MIC_PREPOST_SLOTS);
    assert(tb376fc_a1_mic_should_park_indefinite(TB376FC_A1_TIER_T1_POLL_VPU_AHIT, 0u, inFlight) == 1);

    /* 7b. Live recovery past >4 DMA errors: retire & re-post without wedging capture or copying corrupt PCM */
    std::vector<uint8_t> ringMem(TB376FC_MIC_IO_BUFFER_BYTES, 0u);
    Tb376fcMicPcmRing ring{};
    assert(tb376fc_mic_ring_init(&ring, ringMem.data(), TB376FC_MIC_IO_BUFFER_FRAMES,
                                 TB376FC_MIC_FRAME_BYTES_S32_2CH) == TB376FC_MIC_OK);
    for (uint32_t k = 0u; k < TB376FC_MIC_PREPOST_SLOTS; ++k) {
        const uint32_t off = (nextSlot % TB376FC_MIC_DMA_SLOTS) * TB376FC_MIC_PERIOD_BYTES_S32;
        assert(tb376fc_mic_spf_session_post_rx_buf(&sess, off, TB376FC_MIC_PERIOD_BYTES_S32, nullptr) ==
               TB376FC_MIC_OK);
        nextSlot += 1u;
        inFlight += 1u;
    }
    uint32_t goodPeriods = 0u;
    uint32_t errPeriods = 0u;
    for (uint32_t step = 0u; step < 12u; ++step) {
        if (step == 2u) {
            /* 4 pre-posted + 2 re-posted = 6 consecutive DMA errors (> PREPOST_SLOTS==4) before clearing! */
            adsp.forceRdDoneStatus = 0u;
        }
        Tb376fcMicRdDoneInfo done{};
        bool got = false;
        const int rc = tb376fc_mic_spf_session_poll_rx_done(&sess, &done, &got);
        assert(got);
        inFlight -= 1u;
        if (rc == TB376FC_MIC_OK && done.status == 0u) {
            assert(done.actual_data_size == TB376FC_MIC_PERIOD_BYTES_S32);
            Tb376fcMicPcmStats st{};
            assert(tb376fc_mic_analyze_pcm(dmaRing.data() + done.buf_addr_lsw,
                                           TB376FC_MIC_FMT_S32_LE_2CH,
                                           TB376FC_MIC_PERIOD_FRAMES, &st) == TB376FC_MIC_OK);
            assert(st.ambient_detected);
            assert(tb376fc_mic_ioa2_produce_period(&ring, nullptr,
                                                   dmaRing.data() + done.buf_addr_lsw,
                                                   TB376FC_MIC_PERIOD_FRAMES, nullptr) ==
                   TB376FC_MIC_PERIOD_FRAMES);
            goodPeriods += 1u;
        } else {
            assert(rc == TB376FC_MIC_ERR_DMA);
            assert(ring.hw_write_cursor == 0ull); /* never copied corrupt PCM during error burst */
            errPeriods += 1u;
        }
        const uint32_t off = (nextSlot % TB376FC_MIC_DMA_SLOTS) * TB376FC_MIC_PERIOD_BYTES_S32;
        assert(tb376fc_mic_spf_session_post_rx_buf(&sess, off, TB376FC_MIC_PERIOD_BYTES_S32, nullptr) ==
               TB376FC_MIC_OK);
        nextSlot += 1u;
        inFlight += 1u;
    }
    assert(errPeriods == 6u && goodPeriods == 6u && inFlight == TB376FC_MIC_PREPOST_SLOTS);

    /* Drain remaining 4 in-flight slots, then verify IBASIC_RSP_RESULT error on RD_SH_MEM_DATA_V2 retires too */
    for (uint32_t d = 0u; d < TB376FC_MIC_PREPOST_SLOTS; ++d) {
        Tb376fcMicRdDoneInfo done{};
        bool got = false;
        (void)tb376fc_mic_spf_session_poll_rx_done(&sess, &done, &got);
        assert(got);
        inFlight -= 1u;
    }
    assert(inFlight == 0u);
    adsp.forceRdBasicRspErr = 3u;
    assert(tb376fc_mic_spf_session_post_rx_buf(&sess, 0u, TB376FC_MIC_PERIOD_BYTES_S32, nullptr) ==
           TB376FC_MIC_OK);
    inFlight += 1u;
    Tb376fcMicRdDoneInfo errDone{};
    bool errGot = false;
    assert(tb376fc_mic_spf_session_poll_rx_done(&sess, &errDone, &errGot) == TB376FC_MIC_ERR_DMA);
    assert(errGot && errDone.status == 3u);
    inFlight -= 1u;
    assert(inFlight == 0u);
    assert(tb376fc_a1_mic_should_park_indefinite(TB376FC_A1_TIER_T1_POLL_VPU_AHIT, 0u, inFlight) == 1);

    assert(tb376fc_mic_spf_session_stop_and_close(&sess, 8u, 0u) == TB376FC_MIC_OK);
}

static void testPrmStatusValidationAndCoreVoteLifecycle() {
    std::vector<uint8_t> dmaRing(TB376FC_MIC_DMA_RING_BYTES, 0u);

    /* 8a. Full open -> close -> reopen (switchSpfToVaTx0): all 3 core votes + clocks tracked,
     *     ZERO leaks on close, ZERO double-voting on reopen, and idempotent double stop_and_close! */
    {
        MockAdspTx adsp;
        adsp.dmaMem = dmaRing.data();
        adsp.dmaMemBytes = static_cast<uint32_t>(dmaRing.size());
        adsp.use8BytePrmRsp = true;
        const Tb376fcMicGprOps gops = adsp.makeOps();

        Tb376fcMicSpfSession sess{};
        assert(tb376fc_mic_spf_session_init(&sess, &gops, TB376FC_MIC_ROUTE_RXTX_TX3_STEREO,
                                            TB376FC_MIC_FMT_S32_LE_2CH) == TB376FC_MIC_OK);
        assert(tb376fc_mic_spf_session_open_and_start(&sess, 0x20000000u, TB376FC_MIC_DMA_RING_BYTES, 8u, 0u) ==
               TB376FC_MIC_OK);
        assert(sess.lpass_core_voted && sess.hw_core1_voted && sess.hw_core2_voted && sess.hw_core_a6e_voted);
        assert(sess.va_clk_voted && sess.tx_clk_voted && sess.rx_tx_clk_voted);
        assert(adsp.lpassCoreVotes == 1 && adsp.hwCore1Votes == 1 && adsp.hwCore2Votes == 1 &&
               adsp.hwCoreA6eVotes == 1 && adsp.vaClkVotes == 1 && adsp.txClkVotes == 1 && adsp.rxTxClkVotes == 1);

        assert(tb376fc_mic_spf_session_stop_and_close(&sess, 8u, 0u) == TB376FC_MIC_OK);
        assert(!sess.lpass_core_voted && !sess.hw_core1_voted && !sess.hw_core2_voted && !sess.hw_core_a6e_voted);
        assert(!sess.va_clk_voted && !sess.tx_clk_voted && !sess.rx_tx_clk_voted);
        assert(adsp.lpassCoreVotes == 0 && adsp.hwCore1Votes == 0 && adsp.hwCore2Votes == 0 &&
               adsp.hwCoreA6eVotes == 0 && adsp.vaClkVotes == 0 && adsp.txClkVotes == 0 && adsp.rxTxClkVotes == 0);
        assert(adsp.prmUnderflows == 0u);

        /* Idempotent second stop_and_close sends 0 extra STOP/CLOSE/PRM packets */
        const uint32_t stopsBefore = adsp.graphStopCount;
        const uint32_t closesBefore = adsp.graphCloseCount;
        assert(tb376fc_mic_spf_session_stop_and_close(&sess, 8u, 0u) == TB376FC_MIC_OK);
        assert(adsp.graphStopCount == stopsBefore && adsp.graphCloseCount == closesBefore);
        assert(adsp.prmUnderflows == 0u);

        /* Reopen on VA_TX0 (switchSpfToVaTx0 path): peak core votes must remain strictly 1 (0 double-vote) */
        assert(tb376fc_mic_spf_session_init(&sess, &gops, TB376FC_MIC_ROUTE_VA_TX0_STEREO,
                                            TB376FC_MIC_FMT_S32_LE_2CH) == TB376FC_MIC_OK);
        assert(tb376fc_mic_spf_session_open_and_start(&sess, 0x20000000u, TB376FC_MIC_DMA_RING_BYTES, 8u, 0u) ==
               TB376FC_MIC_OK);
        assert(adsp.peakLpassCoreVotes == 1 && adsp.peakHwCore1Votes == 1 && adsp.peakHwCore2Votes == 1);
        assert(tb376fc_mic_spf_session_stop_and_close(&sess, 8u, 0u) == TB376FC_MIC_OK);
        assert(adsp.lpassCoreVotes == 0 && adsp.hwCore1Votes == 0 && adsp.hwCore2Votes == 0 &&
               adsp.hwCoreA6eVotes == 0 && adsp.vaClkVotes == 0 && adsp.txClkVotes == 0 && adsp.rxTxClkVotes == 0);
        assert(adsp.prmUnderflows == 0u);
    }

    /* 8b. PRM 8-byte response error status (rdLe32(pl+4) != 0) MUST fail open_and_start
     *     AND roll back every previously voted PRM core cleanly! */
    {
        MockAdspTx adsp;
        adsp.dmaMem = dmaRing.data();
        adsp.dmaMemBytes = static_cast<uint32_t>(dmaRing.size());
        adsp.use8BytePrmRsp = true;
        adsp.failPrmParamId = TB376FC_MIC_PRM_PARAM_RSC_HW_CORE;
        adsp.failPrmSubId = TB376FC_MIC_PRM_HW_CORE_LPASS_AUDIO;
        adsp.failPrmStatus = 0x05u;
        const Tb376fcMicGprOps gops = adsp.makeOps();

        Tb376fcMicSpfSession sess{};
        assert(tb376fc_mic_spf_session_init(&sess, &gops, TB376FC_MIC_ROUTE_RXTX_TX3_STEREO,
                                            TB376FC_MIC_FMT_S32_LE_2CH) == TB376FC_MIC_OK);
        assert(tb376fc_mic_spf_session_open_and_start(&sess, 0x20000000u, TB376FC_MIC_DMA_RING_BYTES, 8u, 0u) ==
               TB376FC_MIC_ERR_SPF_STATE);
        assert(sess.last_rx_status == 0x05u);
        assert(!sess.lpass_core_voted && !sess.hw_core1_voted && !sess.hw_core2_voted);
        assert(adsp.lpassCoreVotes == 0 && adsp.hwCore1Votes == 0 && adsp.hwCore2Votes == 0);
        assert(adsp.prmUnderflows == 0u);
    }

    /* 8c. Partial-open failure at GRAPH_OPEN(stream) after PRM votes + SHMEM_MAP + GRAPH_OPEN(dev):
     *     automatic rollback closes dev SG, unmaps SHMEM, and releases ALL 7 PRM votes! */
    {
        MockAdspTx adsp;
        adsp.dmaMem = dmaRing.data();
        adsp.dmaMemBytes = static_cast<uint32_t>(dmaRing.size());
        adsp.use8BytePrmRsp = true;
        adsp.failGraphOpenStream = true;
        const Tb376fcMicGprOps gops = adsp.makeOps();

        Tb376fcMicSpfSession sess{};
        assert(tb376fc_mic_spf_session_init(&sess, &gops, TB376FC_MIC_ROUTE_RXTX_TX3_STEREO,
                                            TB376FC_MIC_FMT_S32_LE_2CH) == TB376FC_MIC_OK);
        assert(tb376fc_mic_spf_session_open_and_start(&sess, 0x20000000u, TB376FC_MIC_DMA_RING_BYTES, 8u, 0u) ==
               TB376FC_MIC_ERR_SPF_STATE);
        assert(sess.last_rx_status == 7u);
        assert(!adsp.mapped && !adsp.graphDevOpened && !adsp.graphStreamOpened);
        assert(adsp.lpassCoreVotes == 0 && adsp.hwCore1Votes == 0 && adsp.hwCore2Votes == 0 &&
               adsp.hwCoreA6eVotes == 0 && adsp.vaClkVotes == 0 && adsp.txClkVotes == 0 && adsp.rxTxClkVotes == 0);
        assert(adsp.prmUnderflows == 0u);
    }
}

static void testMicRpmhStreamHoldLifecycle() {
    /* 9a. Exhaustive predicate truth table for tb376fc_mic_should_hold_rpmh() */
    assert(!tb376fc_mic_should_hold_rpmh(false, false, 0u));
    assert(tb376fc_mic_should_hold_rpmh(true,  false, 0u));
    assert(tb376fc_mic_should_hold_rpmh(false, true,  0u));
    assert(tb376fc_mic_should_hold_rpmh(true,  true,  4u));
    assert(tb376fc_mic_should_hold_rpmh(false, false, 1u));
    assert(tb376fc_mic_should_hold_rpmh(false, false, TB376FC_MIC_PREPOST_SLOTS));

    /* 9b. End-to-end start -> capture -> stop -> in-flight drain -> release & indefinite park parity */
    std::vector<uint8_t> dmaRing(TB376FC_MIC_DMA_RING_BYTES, 0u);
    MockAdspTx adsp;
    adsp.dmaMem = dmaRing.data();
    adsp.dmaMemBytes = static_cast<uint32_t>(dmaRing.size());
    adsp.use8BytePrmRsp = true;
    const Tb376fcMicGprOps gops = adsp.makeOps();

    Tb376fcMicSpfSession sess{};
    assert(tb376fc_mic_spf_session_init(&sess, &gops, TB376FC_MIC_ROUTE_RXTX_TX3_STEREO,
                                        TB376FC_MIC_FMT_S32_LE_2CH) == TB376FC_MIC_OK);
    assert(tb376fc_mic_spf_session_open_and_start(&sess, 0x20000000u, TB376FC_MIC_DMA_RING_BYTES, 8u, 0u) ==
           TB376FC_MIC_OK);

    bool wanted = true;
    bool liveActive = true;
    uint32_t inFlight = 0u;
    for (uint32_t k = 0u; k < TB376FC_MIC_PREPOST_SLOTS; ++k) {
        assert(tb376fc_mic_spf_session_post_rx_buf(
                   &sess, k * TB376FC_MIC_PERIOD_BYTES_S32, TB376FC_MIC_PERIOD_BYTES_S32, nullptr) ==
               TB376FC_MIC_OK);
        inFlight += 1u;
    }
    assert(tb376fc_mic_should_hold_rpmh(wanted, liveActive, inFlight));

    /* stopIO arrives: liveActive clears, but hold MUST stay asserted while 4 slots drain! */
    wanted = false;
    liveActive = false;
    for (uint32_t d = 0u; d < TB376FC_MIC_PREPOST_SLOTS; ++d) {
        assert(tb376fc_mic_should_hold_rpmh(wanted, liveActive, inFlight));
        assert(tb376fc_a1_mic_should_park_indefinite(TB376FC_A1_TIER_T1_POLL_VPU_AHIT, 0u, inFlight) == 0);
        Tb376fcMicRdDoneInfo done{};
        bool got = false;
        assert(tb376fc_mic_spf_session_poll_rx_done(&sess, &done, &got) == TB376FC_MIC_OK && got);
        inFlight -= 1u;
    }
    assert(inFlight == 0u);
    assert(!tb376fc_mic_should_hold_rpmh(wanted, liveActive, inFlight));
    assert(tb376fc_a1_mic_should_park_indefinite(TB376FC_A1_TIER_T1_POLL_VPU_AHIT, 0u, inFlight) == 1);
    assert(tb376fc_mic_spf_session_stop_and_close(&sess, 8u, 0u) == TB376FC_MIC_OK);
}

}  // namespace

extern "C" void tb376fc_rpmh_drv2_lock(void) {
    gMicDrv2Locks += 1u;
    gMicDrv2Depth += 1;
}

extern "C" void tb376fc_rpmh_drv2_unlock(void) {
    gMicDrv2Unlocks += 1u;
    gMicDrv2Depth -= 1;
}

int main() {
    testCodecSwr2AndSpeakerSafety();
    testGprAndSpfTxCaptureSession();
    testDmaCaptureToIoAudio2RingAndPll();
    testAdversarialAndSafetyGuards();
    testMicVrmSingleCmdRpmhSequence();
    testMicRingConfigChangeAndBounds();
    testDmaErrorSlotRetirementAndS2IdlePark();
    testPrmStatusValidationAndCoreVoteLifecycle();
    testMicRpmhStreamHoldLifecycle();
    std::printf(
        "PASS [test_mic_tx]: 9/9 suites PASS (WCD939x/SWR2/VA-TX + 0 speaker touches, "
        "GPR/SPF TX CODEC_DMA_SOURCE->RD_SH_MEM_EP, DMA->IOAudio2 ring/stats/24MHz-PLL, "
        "forbidden-PA & adversarial corrupted GPR/DMA, 3x1-cmd VOLT->MODE->ENABLE VRM, "
        "ring PerformConfigChange & bounds, DMA-error slot retirement + S2Idle park, "
        "PRM status validation + 3 core vote release/rollback, RPMh stream-hold lifecycle)\n");
    return 0;
}
