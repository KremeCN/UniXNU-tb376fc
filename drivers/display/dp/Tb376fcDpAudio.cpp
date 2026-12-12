// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (TB376FC / SM8735P, iPadOS 27.0.1 / 24A446)
// DisplayPort Audio ADSP SPF Playback Engine & Isolated IOAudio2Device
//   - Binary-verified SM8735P ADSP SPF DisplayPort Sink DAI:
//       SG_DEV=0xb0000093 / CONT_DEV=0xe00000c2 / MODULE_ID_DISPLAY_PORT_SINK=0x07001069 (IID 0x434d)
//       SG_STR=0xb0000193 / CONT_STR=0xe00001c2 / WR_SH_MEM_EP=0x07001000 (0x4792) -> PCM_CNV=0x07001003 (0x4795)
//       Disjoint APPS GPR client port 0x2005 (sentinel LCID 0xfffd), 100% isolated from Speaker (0x2001) & Mic (0x2002).
//   - Isolated second IOAudio2Device (Tb376fcDpAudio2Device, UID="DisplayPort", transport='hdmi',
//     clock domain=2, 2-ch 48 kHz S32_LE/S16_LE, Q15 integer soft volume/mute, 40 B IOAudio2EngineStatus).
//   - ZERO references to built-in AW88461 speaker codec (0x34..0x37) or r04=0xf353 hardware mute guard.
//   - Fail-closed default: tb376fc-dp-audio=0 -> 0 allocations, 0 SMMU maps, 0 GPR packets, 0 IOAudio2 registration.
//   - Strictly -mgeneral-regs-only, 0 FP/SIMD, 0 dc zva, 0 WC builtins, 0 __mod_init_func, IOLog <= 220 B.

#include "Tb376fcDpAltMode.h"

#if !defined(TB376FC_DP_HOST_TEST)
#include "Tb376fcIoAudio2Abi.h"
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOService.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <pexpert/pexpert.h>
#endif

// ============================================================================
// Exported Telemetry Globals (16 B mutable __DATA)
// ============================================================================
extern "C" {
volatile uint32_t tb376fc_dp_audio_mode      = 0U;
volatile uint32_t tb376fc_dp_audio_streaming = 0U;
volatile uint64_t tb376fc_dp_audio_frames_tx = 0ULL;
}

#if !defined(TB376FC_DP_HOST_TEST)
// Weak cross-archive stubs for standby ADSP mux/SMMU/RPMh hooks so standalone DP links ALWAYS
// succeed with 0 unresolved symbols and full kernel links bind strongly to Tb376fcAudio!
extern "C" {
__attribute__((weak)) bool tb376fc_audio_mux_is_ready(void) {
    return false;
}

__attribute__((weak)) int tb376fc_audio_gpr_tx_send(const void *gprPkt, uint32_t pktLen) {
    (void)gprPkt;
    (void)pktLen;
    return TB376FC_DP_ERR_NOT_READY;
}

__attribute__((weak)) int tb376fc_audio_gpr_dp_recv(void *outBuf, uint32_t outCap, uint32_t *outLen) {
    (void)outBuf;
    (void)outCap;
    if (outLen) {
        *outLen = 0U;
    }
    return TB376FC_DP_ERR_NOT_READY;
}

__attribute__((weak)) int tb376fc_audio_lpass_smmu_map_dma(uint64_t pa, uint32_t bytes, uint32_t *outIova) {
    (void)pa;
    (void)bytes;
    if (outIova) {
        *outIova = 0U;
    }
    return TB376FC_DP_ERR_NOT_READY;
}

__attribute__((weak)) int tb376fc_audio_lpass_smmu_unmap_dma(uint32_t iova, uint32_t bytes) {
    (void)iova;
    (void)bytes;
    return TB376FC_DP_OK;
}

__attribute__((weak)) int tb376fc_audio_rpmh_stream_hold(bool hold) {
    (void)hold;
    return TB376FC_DP_OK;
}

// Verified 24A446 XNU kernel exports for newUserClient owner PID/name lookup
extern int  task_pid(task_t task);
extern int  proc_selfpid(void);
extern void proc_name(int pid, char *buf, int size);
}
#endif

namespace {

// Strict WC-safe byte helpers (zero libc memcpy/memset/bzero builtins, zero FP/SIMD)
void dpAudZeroMem(void *dst, size_t n) {
    volatile uint8_t *p = static_cast<volatile uint8_t *>(dst);
    for (size_t i = 0U; i < n; ++i) {
        p[i] = 0U;
    }
}

void dpAudCopyMem(void *dst, const void *src, size_t n) {
    volatile uint8_t *d = static_cast<volatile uint8_t *>(dst);
    const uint8_t *s    = static_cast<const uint8_t *>(src);
    for (size_t i = 0U; i < n; ++i) {
        d[i] = s[i];
    }
}

inline void dpAudWrLe16(uint8_t *p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xffU);
    p[1] = static_cast<uint8_t>((v >> 8U) & 0xffU);
}

inline void dpAudWrLe32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xffU);
    p[1] = static_cast<uint8_t>((v >> 8U) & 0xffU);
    p[2] = static_cast<uint8_t>((v >> 16U) & 0xffU);
    p[3] = static_cast<uint8_t>((v >> 24U) & 0xffU);
}

inline uint16_t dpAudRdLe16(const uint8_t *p) {
    return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) |
                                 (static_cast<uint16_t>(p[1]) << 8U));
}

inline uint32_t dpAudRdLe32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8U) |
           (static_cast<uint32_t>(p[2]) << 16U) |
           (static_cast<uint32_t>(p[3]) << 24U);
}

#if !defined(TB376FC_DP_HOST_TEST)
inline uint64_t dpAudRdLe64(const void *raw) {
    const uint8_t *p = static_cast<const uint8_t *>(raw);
    return static_cast<uint64_t>(dpAudRdLe32(p)) |
           (static_cast<uint64_t>(dpAudRdLe32(p + 4U)) << 32U);
}
#endif

inline uint32_t dpAudAlign8(uint32_t n) {
    return (n + 7U) & ~7U;
}

// Perceptual 101-entry Q15 volume LUT over [-48.0 dB .. 0.0 dB] (const -> __TEXT,__const, 0 B __DATA)
static const uint16_t kDpVolPctToQ15[101] = {
        0U,   144U,   158U,   174U,   191U,   210U,   230U,   252U,   276U,   302U,
      331U,   362U,   395U,   431U,   470U,   512U,   558U,   607U,   660U,   717U,
      779U,   845U,   916U,   992U,  1073U,  1161U,  1254U,  1355U,  1462U,  1576U,
     1697U,  1827U,  1965U,  2112U,  2268U,  2433U,  2608U,  2794U,  2991U,  3198U,
     3418U,  3649U,  3893U,  4150U,  4420U,  4703U,  5001U,  5313U,  5639U,  5981U,
     6338U,  6710U,  7098U,  7502U,  7921U,  8357U,  8810U,  9278U,  9762U, 10263U,
    10779U, 11312U, 11859U, 12422U, 12999U, 13590U, 14195U, 14812U, 15442U, 16082U,
    16734U, 17394U, 18063U, 18738U, 19420U, 20106U, 20794U, 21484U, 22174U, 22861U,
    23545U, 24223U, 24892U, 25552U, 26200U, 26834U, 27450U, 28048U, 28624U, 29176U,
    29701U, 30197U, 30660U, 31088U, 31477U, 31824U, 32127U, 32379U, 32576U, 32711U,
    32768U
};

#if !defined(TB376FC_DP_HOST_TEST)
// Quarter-wave Q15 sine LUT for opt-in diagnostic tb376fc-dp-audio-tone=1 ONLY (default 0 strictly silent!)
static const uint16_t kDpQuarterSineQ15[65] = {
        0U,   804U,  1608U,  2410U,  3212U,  4011U,  4808U,  5602U,
     6393U,  7179U,  7962U,  8739U,  9512U, 10278U, 11039U, 11793U,
    12539U, 13279U, 14010U, 14732U, 15446U, 16151U, 16846U, 17530U,
    18204U, 18868U, 19519U, 20159U, 20787U, 21403U, 22005U, 22594U,
    23170U, 23731U, 24279U, 24811U, 25329U, 25832U, 26319U, 26790U,
    27245U, 27683U, 28105U, 28510U, 28898U, 29268U, 29621U, 29956U,
    30273U, 30571U, 30852U, 31113U, 31356U, 31580U, 31785U, 31971U,
    32137U, 32285U, 32412U, 32521U, 32609U, 32678U, 32728U, 32757U,
    32767U
};
#endif

// Exact AudioReach APM / container / module property IDs (verified vs QRD_tuna1_acdb_cal.acdb & adsp.b39)
constexpr uint32_t kApmPropPerfMode         = 0x0800100eU;
constexpr uint32_t kApmPropDirection        = 0x0800100fU;
constexpr uint32_t kApmPropScenarioId       = 0x08001010U;
constexpr uint32_t kContPropCapId           = 0x08001011U;
constexpr uint32_t kContPropGraphPos        = 0x08001012U;
constexpr uint32_t kContPropStackSize       = 0x08001013U;
constexpr uint32_t kContPropProcDomain      = 0x08001014U;
constexpr uint32_t kContPropHeapId          = 0x08001174U; // APM_CONTAINER_PROP_ID_HEAP_ID (QRD_tuna1_acdb_cal.acdb)
constexpr uint32_t kContPropFrameSize       = 0x080010cbU; // APM_CONTAINER_PROP_ID_FRAME_SIZE
constexpr uint32_t kContPropThreadPrio      = 0x0800124dU; // APM_CONTAINER_PROP_ID_THREAD_PRIORITY
constexpr uint32_t kContCapGeneric          = 0x0b001001U; // APM_CONTAINER_CAP_ID_CD
constexpr uint32_t kModPropPortInfo         = 0x08001015U;
constexpr uint32_t kParamMediaFormat        = 0x0800100cU; // PARAM_ID_MEDIA_FORMAT
constexpr uint32_t kDataFmtFixedPoint       = 1U;
constexpr uint32_t kMediaFmtIdPcm           = 0x09001000U;
constexpr uint32_t kShmemPoolId4k           = 3U;
constexpr uint32_t kShmemPropOffsetMode     = 4U;

bool appendDpTlvWords(
    uint8_t *buf,
    uint32_t *ioOff,
    uint32_t cap,
    uint32_t miid,
    uint32_t paramId,
    const uint32_t *words,
    uint32_t paramBytes) {
    if (!buf || !ioOff || (!words && paramBytes > 0U)) {
        return false;
    }
    const uint32_t padded = dpAudAlign8(paramBytes);
    const uint32_t need   = 16U + padded;
    if (*ioOff > cap || need > cap - *ioOff) {
        return false;
    }
    uint8_t *dst = buf + *ioOff;
    dpAudZeroMem(dst, need);
    dpAudWrLe32(dst + 0U, miid);
    dpAudWrLe32(dst + 4U, paramId);
    dpAudWrLe32(dst + 8U, paramBytes);
    dpAudWrLe32(dst + 12U, 0U);
    const uint32_t nWords = paramBytes / 4U;
    for (uint32_t i = 0U; i < nWords; ++i) {
        dpAudWrLe32(dst + 16U + i * 4U, words[i]);
    }
    *ioOff += need;
    return true;
}

int encodeDpInbandCmd(
    uint32_t dstPort,
    uint32_t token,
    uint32_t opcode,
    const uint8_t *tlvBody,
    uint32_t tlvBytes,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outLen) {
    if (!tlvBody && tlvBytes > 0U) {
        return TB376FC_DP_ERR_ARG;
    }
    const uint32_t plBytes = 16U + tlvBytes;
    if (plBytes > TB376FC_DP_AUD_GPR_MAX_PAYLOAD) {
        return TB376FC_DP_ERR_ARG;
    }
    uint8_t pl[TB376FC_DP_AUD_GPR_MAX_PAYLOAD];
    dpAudZeroMem(pl, plBytes);
    dpAudWrLe32(pl + 12U, tlvBytes);
    if (tlvBytes > 0U) {
        dpAudCopyMem(pl + 16U, tlvBody, tlvBytes);
    }
    Tb376fcDpAudGprHdr h;
    dpAudZeroMem(&h, sizeof(h));
    h.hdr_words  = TB376FC_DP_AUD_GPR_HDR_WORDS;
    h.dst_domain = TB376FC_DP_AUD_GPR_DOMAIN_ADSP;
    h.src_domain = TB376FC_DP_AUD_GPR_DOMAIN_APPS;
    h.src_port   = TB376FC_DP_AUD_GPR_PORT_CLIENT;
    h.dst_port   = dstPort;
    h.token      = token;
    h.opcode     = opcode;
    return tb376fc_dp_audio_gpr_encode(&h, pl, plBytes, outBuf, outCap, outLen);
}

inline int32_t applyQ15Gain(int32_t sample, uint32_t gainQ15) {
    if (gainQ15 == 0U) {
        return 0;
    }
    if (gainQ15 >= 32768U) {
        return sample;
    }
    if (sample >= 0) {
        const uint64_t mag = static_cast<uint64_t>(static_cast<uint32_t>(sample));
        const uint64_t res = (mag * static_cast<uint64_t>(gainQ15)) >> 15U;
        return (res > 0x7fffffffULL) ? 0x7fffffff : static_cast<int32_t>(res);
    }
    const uint64_t mag = static_cast<uint64_t>(0U - static_cast<uint32_t>(sample));
    const uint64_t res = (mag * static_cast<uint64_t>(gainQ15)) >> 15U;
    if (res >= 0x80000000ULL) {
        return static_cast<int32_t>(0x80000000U);
    }
    return static_cast<int32_t>(0U - static_cast<uint32_t>(res));
}

int dpAudRunCmdSync(
    Tb376fcDpAudSpfSession *sess,
    const uint8_t *pkt,
    uint32_t pktLen,
    uint32_t expectCmdOpcode,
    uint32_t expectRspOpcode,
    uint32_t maxPolls,
    uint32_t pollDelayUs,
    uint32_t *outWord0) {
    if (outWord0) {
        *outWord0 = 0U;
    }
    if (!sess || !sess->ops.sendGpr || !sess->ops.recvGpr || !pkt || pktLen < TB376FC_DP_AUD_GPR_HDR_BYTES) {
        return TB376FC_DP_ERR_ARG;
    }
    const uint32_t sentToken = dpAudRdLe32(pkt + 16U);
    const int txRc = sess->ops.sendGpr(sess->ops.ctx, pkt, pktLen);
    if (txRc != TB376FC_DP_OK) {
        return txRc;
    }
    sess->txPkts += 1U;

    const uint32_t polls = (maxPolls == 0U) ? 64U : maxPolls;
    uint8_t rxBuf[512];
    for (uint32_t p = 0U; p < polls; ++p) {
        uint32_t rxLen = 0U;
        const int rxRc = sess->ops.recvGpr(sess->ops.ctx, rxBuf, sizeof(rxBuf), &rxLen);
        if (rxRc == TB376FC_DP_OK && rxLen >= TB376FC_DP_AUD_GPR_HDR_BYTES) {
            Tb376fcDpAudGprHdr rh;
            const uint8_t *pl = nullptr;
            uint32_t plen = 0U;
            if (tb376fc_dp_audio_gpr_decode(rxBuf, rxLen, &rh, &pl, &plen) == TB376FC_DP_OK) {
                sess->rxPkts += 1U;
                sess->lastRxOpcode = rh.opcode;
                if (rh.opcode == TB376FC_DP_AUD_DATA_RSP_WR_DONE_V2_A ||
                    rh.opcode == TB376FC_DP_AUD_DATA_RSP_WR_DONE_V2_B) {
                    sess->completedBuffers += 1U;
                    sess->lastDoneToken  = rh.token;
                    sess->lastDoneStatus = (plen >= 16U) ? dpAudRdLe32(pl + 12U)
                                         : ((plen >= 12U) ? dpAudRdLe32(pl + 8U) : 0U);
                    continue;
                }
                if (expectRspOpcode != 0U && rh.opcode == expectRspOpcode) {
                    if (sentToken != 0U && rh.token != sentToken) {
                        continue;
                    }
                    if (expectRspOpcode == TB376FC_DP_AUD_PRM_RSP_REQ_HW_RSC ||
                        expectRspOpcode == TB376FC_DP_AUD_PRM_RSP_REL_HW_RSC) {
                        // SM8735P silicon + Linux q6prm.c: param_id at +0, status at +4 (0 = OK)
                        const uint32_t prmSt = (plen >= 8U)
                            ? dpAudRdLe32(pl + 4U)
                            : ((plen >= 4U) ? dpAudRdLe32(pl + 0U) : 0U);
                        sess->lastRxStatus = prmSt;
                        return (prmSt == 0U) ? TB376FC_DP_OK : TB376FC_DP_ERR_STATE;
                    }
                    if (plen >= 4U && outWord0) {
                        *outWord0 = dpAudRdLe32(pl + 0U);
                    }
                    sess->lastRxStatus = 0U;
                    return TB376FC_DP_OK;
                }
                if (rh.opcode == TB376FC_DP_AUD_GPR_IBASIC_RSP && plen >= 8U) {
                    if (sentToken != 0U && rh.token != sentToken) {
                        continue;
                    }
                    const uint32_t cmdOp = dpAudRdLe32(pl + 0U);
                    const uint32_t st    = dpAudRdLe32(pl + 4U);
                    sess->lastRxStatus = st;
                    if (cmdOp == expectCmdOpcode) {
                        return (st == 0U) ? TB376FC_DP_OK : TB376FC_DP_ERR_STATE;
                    }
                }
            }
        }
        if (sess->ops.udelay && pollDelayUs > 0U) {
            sess->ops.udelay(sess->ops.ctx, pollDelayUs);
        }
    }
    return TB376FC_DP_ERR_TIMEOUT;
}

} // namespace

// ============================================================================
// Pure Core Public API (Host ASan+UBSan & Arm64e Kernel Shared)
// ============================================================================
extern "C" uint32_t tb376fc_dp_audio_resolve_mode(bool hasArg, uint32_t rawArg) {
    if (!hasArg || rawArg == 0U) {
        return TB376FC_DP_AUD_MODE_OFF;
    }
    if (rawArg == 1U) {
        return TB376FC_DP_AUD_MODE_EDID;
    }
    return TB376FC_DP_AUD_MODE_FORCE;
}

extern "C" uint32_t tb376fc_dp_audio_resolve_ladder_mode(bool hasArg, uint32_t rawArg) {
    // Strictly fail-closed default 0: only explicit tb376fc-dp-aud-ladder=1 enables one-shot fallback!
    if (hasArg && rawArg == TB376FC_DP_AUD_LADDER_ON) {
        return TB376FC_DP_AUD_LADDER_ON;
    }
    return TB376FC_DP_AUD_LADDER_OFF;
}

extern "C" uint32_t tb376fc_dp_audio_resolve_sim_mode(bool hasArg, uint32_t rawArg) {
    // Strictly fail-closed default 0: only explicit test-only tb376fc-dp-aud-sim=1 enables sim connect!
    if (hasArg && rawArg == TB376FC_DP_AUD_SIM_ON) {
        return TB376FC_DP_AUD_SIM_ON;
    }
    return TB376FC_DP_AUD_SIM_OFF;
}

extern "C" uint32_t tb376fc_dp_audio_resolve_propset(bool hasArg, uint32_t rawArg) {
    // Default PropSet 0 ('thun' -> Device_Thunderbolt_Aspen with real HardwareVolumeControl);
    // explicit tb376fc-dp-aud-propset=1 selects PropSet 1 ('hdmi' -> Device_HDMI_Aspen fallback).
    if (hasArg && rawArg == TB376FC_DP_AUD_PROPSET_SPEAKER_PARITY) {
        return TB376FC_DP_AUD_PROPSET_SPEAKER_PARITY;
    }
    return TB376FC_DP_AUD_PROPSET_R2_FULL;
}

extern "C" void tb376fc_dp_audio_fill_sim_edid(Tb376fcDpEdidInfo *outEdid) {
    if (!outEdid) {
        return;
    }
    dpAudZeroMem(outEdid, sizeof(*outEdid));
    outEdid->valid               = true;
    outEdid->basicAudioSupported = true;
    outEdid->lpcmSupported       = true;
    outEdid->audioMaxChannels    = TB376FC_DP_AUD_CHANNELS;
    outEdid->audioSampleRateMask = 0x04U; // 48 kHz LPCM
    outEdid->audioBitDepthMask   = 0x05U; // 16-bit & 24-bit LPCM (selects 24 bps)
    outEdid->speakerAllocMask    = 0x01U; // FL/FR stereo
    dpAudCopyMem(outEdid->monitorName, "SimDPMonitor", 13U);
}

extern "C" uint32_t tb376fc_dp_audio_pack_name_tag(const char *procName) {
    if (!procName) {
        return 0U;
    }
    uint32_t tag = 0U;
    for (uint32_t i = 0U; i < 4U; ++i) {
        const uint8_t ch = static_cast<uint8_t>(procName[i]);
        if (ch == 0U) {
            break;
        }
        tag = (tag << 8U) | static_cast<uint32_t>(ch);
    }
    return tag;
}

extern "C" bool tb376fc_dp_audio_is_client_restart(
    uint32_t firstPid,
    const char *firstName,
    uint32_t curPid,
    const char *curName) {
    if (firstPid == 0U || curPid == 0U || firstPid == curPid) {
        return false;
    }
    if (!firstName || !curName || firstName[0] == '\0' || curName[0] == '\0') {
        return false;
    }
    for (uint32_t i = 0U; i < 16U; ++i) {
        const char a = firstName[i];
        const char b = curName[i];
        if (a != b) {
            return false;
        }
        if (a == '\0') {
            return true;
        }
    }
    return true;
}

extern "C" bool tb376fc_dp_audio_should_ladder_fallback(
    uint32_t ladderMode,
    bool attempted,
    bool restartDetected,
    uint32_t ucSeenCount,
    uint32_t mapStreamCount,
    uint64_t nowTicks,
    uint64_t firstUcTicks,
    uint64_t delayTicks,
    bool ioOrToneBusy) {
    if (ladderMode != TB376FC_DP_AUD_LADDER_ON) {
        return false;
    }
    if (attempted || restartDetected || ioOrToneBusy) {
        return false;
    }
    if (ucSeenCount == 0U || mapStreamCount != 0U) {
        return false;
    }
    if (firstUcTicks == 0ULL || nowTicks < firstUcTicks) {
        return false;
    }
    return (nowTicks - firstUcTicks) >= delayTicks;
}

extern "C" bool tb376fc_dp_audio_should_poll_ladder_timer(
    bool suspended,
    uint32_t ladderMode,
    bool attempted,
    bool restartDetected,
    uint32_t ucSeenCount,
    uint32_t mapStreamCount) {
    if (suspended || ladderMode != TB376FC_DP_AUD_LADDER_ON) {
        return false;
    }
    if (attempted || restartDetected) {
        return false;
    }
    return (ucSeenCount > 0U) && (mapStreamCount == 0U);
}

extern "C" void tb376fc_dp_audio_get_prop_policy(
    uint32_t propSet,
    Tb376fcDpAudPropPolicy *outPolicy) {
    if (!outPolicy) {
        return;
    }
    dpAudZeroMem(outPolicy, sizeof(*outPolicy));
    // Binary- & silicon-verified 24A446 VirtualAudio.plugin + MediaExperience/J820 (AID2028):
    //   - PropSet 0 (default): Apple-native 'thun'/'hdmi' -> Device_Thunderbolt_Aspen ('ptbo' /
    //     Thunderbolt Output @ 0x204700, 0x234d48..0x235398). Calls CreateOutputMuteControlFromHAL
    //     (0x4c77d0 -> 'mute'/'outp'/0) & CreateOutputVolumeControlFromHAL (0x4c7e18 -> 'vold'/'outp'/0)
    //     to bind real HardwareVolumeControl (0x150f80, 'vcsp'=1/'divc'=1) to our ID=1/ID=2 controls,
    //     enabling iPadOS Control Center volume slider & Vol+/Vol- buttons (J820 RoutesThatShareVolumes:
    //     'Thunderbolt' -> 'LineOut') with ZERO USB/'lcID' preconditions!
    //   - PropSet 1 (tb376fc-dp-aud-propset=1 or one-shot ladder fallback): minimal 'hdmi'/'hdmi' ->
    //     Device_HDMI_Aspen ('phdm' / HDMIOutput; NullVolumeControl, fixed unity volume).
    outPolicy->terminalType          = TB376FC_DP_AUD_TERMINAL_HDMI;
    if (propSet == TB376FC_DP_AUD_PROPSET_SPEAKER_PARITY) {
        outPolicy->propSet              = TB376FC_DP_AUD_PROPSET_SPEAKER_PARITY;
        outPolicy->transportType        = TB376FC_DP_AUD_TRANSPORT_HDMI;
        outPolicy->publishUiSupported   = false;
        outPolicy->publishLegacyUidList = false;
    } else {
        outPolicy->propSet              = TB376FC_DP_AUD_PROPSET_R2_FULL;
        outPolicy->transportType        = TB376FC_DP_AUD_TRANSPORT_THUNDERBOLT;
        outPolicy->publishUiSupported   = true;
        outPolicy->publishLegacyUidList = true;
    }
    // Binary-verified 24A446 CoreAudio HALS_IOA2Device ('auto' @ 0x2296b86e8 / 0x2296bc520):
    // OSNumber(1, 32) -> CFNumber(SInt32) == 1. Keep on BOTH PropSets!
    outPolicy->allowsAutoRoute       = 1U;
    // Binary-verified 24A446 IOAVAudioDriver (0xfffffe0009f2a4a0 / 0xfffffe0009f2d148) &
    // CoreAudio HALS_IOA2UCDevice (0x22961f6d4): OSArray[OSNumber(1,32), OSNumber(2,32)] = [Left, Right].
    outPolicy->outputChCount         = TB376FC_DP_AUD_CHANNELS;
    outPolicy->outputChLabels[0]     = TB376FC_DP_AUD_CH_LABEL_LEFT;
    outPolicy->outputChLabels[1]     = TB376FC_DP_AUD_CH_LABEL_RIGHT;
    // NEVER set "wants output trap" / "wants input trap": 24A446 CoreAudio (0x22961fe04 -> 0x2297cc8a4,
    // 0x2298a8748 -> 0x229a10f44) switches to IOConnectTrap6 when true; stock IOAVAudioDriver omits it
    // unless debug boot-args av_wav_buffer_size/av_audio_pattern are set (0xfffffe0009f29bbc..9c60).
    outPolicy->wantsOutputTrap       = false;
    outPolicy->wantsInputTrap        = false;
    // NEVER expose 'parr' (0x70617272) or "custom property info":
    //   1) VirtualAudio.plugin (0x2029cc, 0x463668, 0x3bd938) uses 'parr' as mIsParrot (Apple Parrot
    //      eARC/MAT/AC3 mode -> mat_format_in_parrot & "cull stereo and mono LPCM"), NOT auto-route!
    //   2) CoreAudio "custom property info" (0x2296b8ef0 / 0x2296bc59c) ALWAYS returns 8-byte CFTypeRef,
    //      which would overflow VirtualAudio 0x4db34's 4-byte uint32_t stack buffer.
    outPolicy->publishCustomPropInfo = false;
    outPolicy->publishParrotProp     = false;
}

extern "C" uint8_t tb376fc_dp_audio_select_bps(bool hasArg, uint32_t rawArg, uint8_t edidBitDepthMask) {
    if (hasArg) {
        if (rawArg == 16U) {
            return 16U;
        }
        if (rawArg == 24U) {
            return 24U;
        }
    }
    // CEA-861 LPCM SAD byte 2 bits [2:0]: bit 0 = 16-bit, bit 1 = 20-bit, bit 2 = 24-bit.
    // Default to stock Tuna QRD 24-bit unless EDID SAD explicitly advertises non-24-bit only!
    if (edidBitDepthMask != 0U && (edidBitDepthMask & 0x04U) == 0U) {
        return 16U;
    }
    return 24U;
}

extern "C" bool tb376fc_dp_audio_plan_resume_reanchor(
    bool engineWanted,
    uint64_t *ioSeed,
    uint64_t *ioAnchorTicks,
    uint64_t *ioReadCursor,
    uint64_t nowTicks) {
    if (!engineWanted || !ioSeed || !ioAnchorTicks || !ioReadCursor) {
        return false;
    }
    *ioSeed        = (*ioSeed != 0ULL) ? (*ioSeed + 1ULL) : 1ULL;
    *ioAnchorTicks = nowTicks;
    *ioReadCursor  = 0ULL;
    return true;
}

extern "C" uint32_t tb376fc_dp_audio_vol_pct_to_q15(uint32_t volPct, bool muted) {
    if (muted || volPct == 0U) {
        return 0U;
    }
    const uint32_t clamped = (volPct > 100U) ? 100U : volPct;
    return static_cast<uint32_t>(kDpVolPctToQ15[clamped]);
}

extern "C" void tb376fc_dp_audio_mix_s32_period(
    const void *srcRing,
    uint32_t ringFrames,
    uint64_t readCursor,
    bool srcIsS16,
    uint32_t volPct,
    bool muted,
    int32_t *outStereoS32,
    uint32_t frames,
    uint32_t *outNonZeroFrames) {
    if (outNonZeroFrames) {
        *outNonZeroFrames = 0U;
    }
    if (!outStereoS32 || frames == 0U) {
        return;
    }
    const uint32_t gainQ15 = tb376fc_dp_audio_vol_pct_to_q15(volPct, muted);
    if (!srcRing || ringFrames == 0U || gainQ15 == 0U) {
        dpAudZeroMem(outStereoS32, static_cast<size_t>(frames) * 2U * sizeof(int32_t));
        return;
    }

    const uint8_t *ringBytes = static_cast<const uint8_t *>(srcRing);
    const uint32_t frameBytes = srcIsS16 ? 4U : 8U;
    uint32_t nz = 0U;
    for (uint32_t i = 0U; i < frames; ++i) {
        const uint32_t slot = static_cast<uint32_t>((readCursor + static_cast<uint64_t>(i)) %
                                                    static_cast<uint64_t>(ringFrames));
        const uint8_t *src = ringBytes + static_cast<size_t>(slot) * frameBytes;
        int32_t sL = 0;
        int32_t sR = 0;
        if (srcIsS16) {
            const uint32_t uL = static_cast<uint32_t>(dpAudRdLe16(src + 0U));
            const uint32_t uR = static_cast<uint32_t>(dpAudRdLe16(src + 2U));
            sL = static_cast<int32_t>(uL << 16U);
            sR = static_cast<int32_t>(uR << 16U);
        } else {
            sL = static_cast<int32_t>(dpAudRdLe32(src + 0U));
            sR = static_cast<int32_t>(dpAudRdLe32(src + 4U));
        }
        const int32_t oL = applyQ15Gain(sL, gainQ15);
        const int32_t oR = applyQ15Gain(sR, gainQ15);
        outStereoS32[i * 2U + 0U] = oL;
        outStereoS32[i * 2U + 1U] = oR;
        if ((static_cast<uint32_t>(oL) | static_cast<uint32_t>(oR)) != 0U) {
            nz += 1U;
        }
    }
    if (outNonZeroFrames) {
        *outNonZeroFrames = nz;
    }
}

extern "C" int tb376fc_dp_audio_gpr_encode(
    const Tb376fcDpAudGprHdr *hdr,
    const void *payload,
    uint32_t payloadLen,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outTotal) {
    if (!hdr || !outBuf || !outTotal) {
        return TB376FC_DP_ERR_ARG;
    }
    if (payloadLen > TB376FC_DP_AUD_GPR_MAX_PAYLOAD || (payloadLen > 0U && !payload)) {
        return TB376FC_DP_ERR_ARG;
    }
    const uint32_t total = TB376FC_DP_AUD_GPR_HDR_BYTES + payloadLen;
    if (total > outCap || total > 0x00ffffffU) {
        return TB376FC_DP_ERR_ARG;
    }
    const uint32_t words = (hdr->hdr_words != 0U) ? (hdr->hdr_words & 0x0fU) : TB376FC_DP_AUD_GPR_HDR_WORDS;
    const uint32_t w0    = static_cast<uint32_t>(hdr->version & 0x0fU) | (words << 4U) | (total << 8U);
    dpAudWrLe32(outBuf + 0U, w0);
    outBuf[4] = hdr->dst_domain;
    outBuf[5] = hdr->src_domain;
    outBuf[6] = 0U;
    outBuf[7] = 0U;
    // Verified spf_core_dlkm.ko:0x130 & gpr_dlkm.ko:0xba4: +0x08=src_port, +0x0c=dst_port
    dpAudWrLe32(outBuf + 8U, hdr->src_port);
    dpAudWrLe32(outBuf + 12U, hdr->dst_port);
    dpAudWrLe32(outBuf + 16U, hdr->token);
    dpAudWrLe32(outBuf + 20U, hdr->opcode);
    if (payloadLen > 0U) {
        dpAudCopyMem(outBuf + TB376FC_DP_AUD_GPR_HDR_BYTES, payload, payloadLen);
    }
    *outTotal = total;
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_audio_gpr_decode(
    const void *pkt,
    size_t pktLen,
    Tb376fcDpAudGprHdr *outHdr,
    const uint8_t **outPayload,
    uint32_t *outPayloadLen) {
    if (!pkt || !outHdr || !outPayload || !outPayloadLen) {
        return TB376FC_DP_ERR_ARG;
    }
    if (pktLen < TB376FC_DP_AUD_GPR_HDR_BYTES) {
        return TB376FC_DP_ERR_ARG;
    }
    const uint8_t *raw     = static_cast<const uint8_t *>(pkt);
    const uint32_t w0      = dpAudRdLe32(raw + 0U);
    const uint8_t  ver     = static_cast<uint8_t>(w0 & 0x0fU);
    const uint8_t  words   = static_cast<uint8_t>((w0 >> 4U) & 0x0fU);
    const uint32_t sz      = (w0 >> 8U) & 0x00ffffffU;
    const uint32_t hdrB    = static_cast<uint32_t>(words) * 4U;
    if (ver != 0U || words < TB376FC_DP_AUD_GPR_HDR_WORDS || sz < hdrB || sz > pktLen) {
        return TB376FC_DP_ERR_ARG;
    }
    outHdr->version    = ver;
    outHdr->hdr_words  = words;
    outHdr->pkt_bytes  = sz;
    outHdr->dst_domain = raw[4];
    outHdr->src_domain = raw[5];
    outHdr->src_port   = dpAudRdLe32(raw + 8U);
    outHdr->dst_port   = dpAudRdLe32(raw + 12U);
    outHdr->token      = dpAudRdLe32(raw + 16U);
    outHdr->opcode     = dpAudRdLe32(raw + 20U);
    *outPayload        = raw + hdrB;
    *outPayloadLen     = sz - hdrB;
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_audio_build_prm_core(
    uint32_t paramId,
    uint32_t token,
    bool enable,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outLen) {
    if (paramId != TB376FC_DP_AUD_PRM_RSC_LPASS_CORE &&
        paramId != TB376FC_DP_AUD_PRM_RSC_HW_CORE_V2) {
        return TB376FC_DP_ERR_ARG;
    }
    uint8_t tlv[32];
    uint32_t off = 0U;
    const uint32_t val = 1U;
    if (!appendDpTlvWords(tlv, &off, sizeof(tlv), TB376FC_DP_AUD_GPR_PORT_PRM, paramId, &val, 4U)) {
        return TB376FC_DP_ERR_ARG;
    }
    return encodeDpInbandCmd(
        TB376FC_DP_AUD_GPR_PORT_PRM,
        token,
        enable ? TB376FC_DP_AUD_PRM_CMD_REQ_HW_RSC : TB376FC_DP_AUD_PRM_CMD_REL_HW_RSC,
        tlv,
        off,
        outBuf,
        outCap,
        outLen);
}

extern "C" int tb376fc_dp_audio_build_prm_hw_core(
    uint32_t hwCoreId,
    uint32_t token,
    bool enable,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outLen) {
    if (hwCoreId == 0U) {
        return TB376FC_DP_ERR_ARG;
    }
    uint8_t tlv[32];
    uint32_t off = 0U;
    if (!appendDpTlvWords(tlv, &off, sizeof(tlv), TB376FC_DP_AUD_GPR_PORT_PRM,
                          TB376FC_DP_AUD_PRM_RSC_HW_CORE, &hwCoreId, 4U)) {
        return TB376FC_DP_ERR_ARG;
    }
    return encodeDpInbandCmd(
        TB376FC_DP_AUD_GPR_PORT_PRM,
        token,
        enable ? TB376FC_DP_AUD_PRM_CMD_REQ_HW_RSC : TB376FC_DP_AUD_PRM_CMD_REL_HW_RSC,
        tlv,
        off,
        outBuf,
        outCap,
        outLen);
}

extern "C" int tb376fc_dp_audio_build_shmem_map(
    uint32_t token,
    uint32_t iova32,
    uint32_t sizeBytes,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outLen) {
    // Validate virtual LPASS SMMU CB11 IOVA inside [0x80000000, 0xf0000000) (Tb376fcQcomIpcSmmuV2.h).
    // Physical DMA PA safety is enforced separately on the 36-bit PA in dpAudEnsureDmaMapped() and
    // tb376fc_audio_lpass_smmu_map_dma(); NEVER pass a CB11 virtual IOVA (e.g. 0x80060000/0x80070000)
    // to tb376fc_dp_is_forbidden_pa(), whose TZ physical carveout [0x80000000, 0x81300000) overlaps CB11!
    if (sizeBytes == 0U || (iova32 & 0xfffU) != 0U ||
        iova32 < TB376FC_DP_AUD_SMMU_LPASS_IOVA_START ||
        iova32 >= TB376FC_DP_AUD_SMMU_LPASS_IOVA_END ||
        static_cast<uint64_t>(iova32) + static_cast<uint64_t>(sizeBytes) >
            static_cast<uint64_t>(TB376FC_DP_AUD_SMMU_LPASS_IOVA_END)) {
        return TB376FC_DP_ERR_ARG;
    }
    uint8_t pl[20];
    dpAudZeroMem(pl, sizeof(pl));
    dpAudWrLe16(pl + 0U, static_cast<uint16_t>(kShmemPoolId4k));
    dpAudWrLe16(pl + 2U, 1U);
    dpAudWrLe32(pl + 4U, kShmemPropOffsetMode);
    dpAudWrLe32(pl + 8U, iova32);
    dpAudWrLe32(pl + 12U, TB376FC_DP_AUD_SMMU_LPASS_SID_MSW);
    dpAudWrLe32(pl + 16U, sizeBytes);

    Tb376fcDpAudGprHdr h;
    dpAudZeroMem(&h, sizeof(h));
    h.hdr_words  = TB376FC_DP_AUD_GPR_HDR_WORDS;
    h.dst_domain = TB376FC_DP_AUD_GPR_DOMAIN_ADSP;
    h.src_domain = TB376FC_DP_AUD_GPR_DOMAIN_APPS;
    h.src_port   = TB376FC_DP_AUD_GPR_PORT_CLIENT;
    h.dst_port   = TB376FC_DP_AUD_GPR_PORT_APM;
    h.token      = token;
    h.opcode     = TB376FC_DP_AUD_APM_CMD_SHMEM_MAP;
    return tb376fc_dp_audio_gpr_encode(&h, pl, sizeof(pl), outBuf, outCap, outLen);
}

extern "C" int tb376fc_dp_audio_build_shmem_unmap(
    uint32_t token,
    uint32_t memMapHandle,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outLen) {
    if (memMapHandle == 0U) {
        return TB376FC_DP_ERR_ARG;
    }
    uint8_t pl[4];
    dpAudWrLe32(pl, memMapHandle);
    Tb376fcDpAudGprHdr h;
    dpAudZeroMem(&h, sizeof(h));
    h.hdr_words  = TB376FC_DP_AUD_GPR_HDR_WORDS;
    h.dst_domain = TB376FC_DP_AUD_GPR_DOMAIN_ADSP;
    h.src_domain = TB376FC_DP_AUD_GPR_DOMAIN_APPS;
    h.src_port   = TB376FC_DP_AUD_GPR_PORT_CLIENT;
    h.dst_port   = TB376FC_DP_AUD_GPR_PORT_APM;
    h.token      = token;
    h.opcode     = TB376FC_DP_AUD_APM_CMD_SHMEM_UNMAP;
    return tb376fc_dp_audio_gpr_encode(&h, pl, sizeof(pl), outBuf, outCap, outLen);
}

extern "C" int tb376fc_dp_audio_build_graph_open_dev(
    uint32_t token,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outLen) {
    // Packet 1 (<= 512 B): Exact QRD_tuna1_acdb_cal.acdb DeviceRX_HDMI_Rx SG 0xb0000093 +
    // CONT_DEV 0xe00000c2 (all 7 props, POS=4 GLOBAL_DEV, STACK=0x2000) + MODULE_ID_DISPLAY_PORT_SINK 0x07001069 (0x434d)
    uint8_t tlv[320];
    uint32_t off = 0U;
    const uint32_t miid = TB376FC_DP_AUD_GPR_PORT_APM;

    const uint32_t sgWords[12] = {
        1U, TB376FC_DP_AUD_SG_DEV, 3U,
        kApmPropPerfMode,   4U, 2U,          // LOW_LATENCY = 2
        kApmPropDirection,  4U, 2U,          // RX = 2
        kApmPropScenarioId, 4U, 0xffffffffU  // DONT_CARE
    };
    const uint32_t contWords[25] = {
        1U, TB376FC_DP_AUD_CONT_DEV, 7U,
        kContPropCapId,      8U, 1U, kContCapGeneric,
        kContPropGraphPos,   4U, 4U,          // GLOBAL_DEV
        kContPropStackSize,  4U, 0x2000U,     // Exact ACDB DP sink container stack size
        kContPropProcDomain, 4U, 2U,          // ADSP
        kContPropHeapId,     4U, 1U,          // DEFAULT
        kContPropFrameSize,  4U, 0xffffffffU,
        kContPropThreadPrio, 4U, 1U
    };
    const uint32_t modWords[6] = {
        1U, TB376FC_DP_AUD_SG_DEV, TB376FC_DP_AUD_CONT_DEV, 1U,
        TB376FC_DP_AUD_MOD_DP_SINK, TB376FC_DP_AUD_IID_DP_SINK
    };
    const uint32_t propWords[7] = {
        1U, TB376FC_DP_AUD_IID_DP_SINK, 1U, kModPropPortInfo, 8U, 1U, 0U
    };

    if (!appendDpTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_DP_AUD_PARAM_SG_LIST, sgWords, sizeof(sgWords)) ||
        !appendDpTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_DP_AUD_PARAM_CONT_LIST, contWords, sizeof(contWords)) ||
        !appendDpTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_DP_AUD_PARAM_MOD_LIST, modWords, sizeof(modWords)) ||
        !appendDpTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_DP_AUD_PARAM_MOD_PROP, propWords, sizeof(propWords))) {
        return TB376FC_DP_ERR_ARG;
    }
    return encodeDpInbandCmd(
        TB376FC_DP_AUD_GPR_PORT_APM, token, TB376FC_DP_AUD_APM_CMD_GRAPH_OPEN,
        tlv, off, outBuf, outCap, outLen);
}

extern "C" int tb376fc_dp_audio_build_graph_open_stream(
    uint32_t token,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outLen) {
    // Packet 2 (<= 512 B): Disjoint Stream SG 0xb0000193 + CONT_STR 0xe00001c2 (POS=1 STREAM, STACK=0x1000)
    // + WR_SH_MEM_EP (0x4792) -> PCM_CNV (0x4795) -> DP_SINK (0x434d) connections.
    uint8_t tlv[416];
    uint32_t off = 0U;
    const uint32_t miid = TB376FC_DP_AUD_GPR_PORT_APM;

    const uint32_t sgWords[12] = {
        1U, TB376FC_DP_AUD_SG_STREAM, 3U,
        kApmPropPerfMode,   4U, 2U, // LOW_LATENCY
        kApmPropDirection,  4U, 2U, // RX
        kApmPropScenarioId, 4U, 1U  // AUDIO_PLAYBACK
    };
    const uint32_t contWords[25] = {
        1U, TB376FC_DP_AUD_CONT_STREAM, 7U,
        kContPropCapId,      8U, 1U, kContCapGeneric,
        kContPropGraphPos,   4U, 1U, // STREAM
        kContPropStackSize,  4U, 0x1000U,
        kContPropProcDomain, 4U, 2U, // ADSP
        kContPropHeapId,     4U, 1U, // DEFAULT
        kContPropFrameSize,  4U, 0xffffffffU,
        kContPropThreadPrio, 4U, 1U
    };
    const uint32_t modWords[8] = {
        1U, TB376FC_DP_AUD_SG_STREAM, TB376FC_DP_AUD_CONT_STREAM, 2U,
        TB376FC_DP_AUD_MOD_WR_EP,   TB376FC_DP_AUD_IID_WR_EP,
        TB376FC_DP_AUD_MOD_PCM_CNV, TB376FC_DP_AUD_IID_PCM_CNV
    };
    const uint32_t propWords[13] = {
        2U,
        TB376FC_DP_AUD_IID_WR_EP,   1U, kModPropPortInfo, 8U, 0U, 1U,
        TB376FC_DP_AUD_IID_PCM_CNV, 1U, kModPropPortInfo, 8U, 1U, 1U
    };
    const uint32_t connWords[9] = {
        2U,
        TB376FC_DP_AUD_IID_WR_EP,   1U, TB376FC_DP_AUD_IID_PCM_CNV, 2U,
        TB376FC_DP_AUD_IID_PCM_CNV, 1U, TB376FC_DP_AUD_IID_DP_SINK, 2U
    };

    if (!appendDpTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_DP_AUD_PARAM_SG_LIST, sgWords, sizeof(sgWords)) ||
        !appendDpTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_DP_AUD_PARAM_CONT_LIST, contWords, sizeof(contWords)) ||
        !appendDpTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_DP_AUD_PARAM_MOD_LIST, modWords, sizeof(modWords)) ||
        !appendDpTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_DP_AUD_PARAM_MOD_PROP, propWords, sizeof(propWords)) ||
        !appendDpTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_DP_AUD_PARAM_MOD_CONN, connWords, sizeof(connWords))) {
        return TB376FC_DP_ERR_ARG;
    }
    return encodeDpInbandCmd(
        TB376FC_DP_AUD_GPR_PORT_APM, token, TB376FC_DP_AUD_APM_CMD_GRAPH_OPEN,
        tlv, off, outBuf, outCap, outLen);
}

extern "C" int tb376fc_dp_audio_build_set_cfg(
    uint32_t token,
    uint8_t bps,
    uint8_t channelAlloc,
    uint32_t mstIdx,
    uint32_t dptxIdx,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outLen) {
    if (bps != 24U && bps != 16U) {
        return TB376FC_DP_ERR_ARG;
    }
    uint8_t tlv[384];
    uint32_t off = 0U;

    // 1. PCM_CONVERTER (0x4795) output format (verified libar-pal.so:0x2a4e00 & QRD_tuna1_acdb_cal.acdb)
    const uint32_t bwAlign   = (bps == 24U) ? 0x00020018U : 0x00010010U; // 24b MSB (2) vs 16b LSB (1)
    const uint32_t bpsQfact  = (bps == 24U) ? 0x001b0020U : 0x000f0010U; // 32b/Q27 vs 16b/Q15
    const uint32_t pcmOutFmt[8] = {
        kDataFmtFixedPoint,
        kMediaFmtIdPcm,
        20U,
        bwAlign,
        bpsQfact,
        0x00030001U, // endianness=1 (LE), interleaved=3 (PCM_DEINTERLEAVED_UNPACKED)
        0x00020000U, // reserved=0, num_channels=2
        0x00000201U  // ch_map = {FL=1, FR=2}
    };
    const uint32_t pcmCnvCfg[1] = { 0U };

    // 2. DISPLAY_PORT_SINK (0x434d) HW EP media format, 1ms frame size factor, & DP intf cfg (0x08001154)
    const uint32_t dpMf[3] = {
        TB376FC_DP_AUD_SAMPLE_RATE_HZ,
        (2U << 16U) | static_cast<uint32_t>(bps),
        kDataFmtFixedPoint
    };
    const uint32_t dpFs[1] = { 1U };
    const uint32_t dpIntf[3] = {
        static_cast<uint32_t>(channelAlloc),
        mstIdx,
        dptxIdx
    };

    // Required SET_CFG: PCM_CONVERTER (0x4795) + DISPLAY_PORT_SINK (0x434d) TLVs only!
    // Matches live-proven Tb376fcAudioSpf.cpp — WR_SH_MEM_EP 0x0800100c is sent in a
    // separate best-effort packet (tb376fc_dp_audio_build_wr_ep_set_cfg) so optional rejection
    // on WR_SH_MEM_EP can never abort the mandatory PCM_CNV + DP_SINK configuration!
    if (!appendDpTlvWords(tlv, &off, sizeof(tlv), TB376FC_DP_AUD_IID_PCM_CNV,
                          TB376FC_DP_AUD_PARAM_PCM_OUT_FMT, pcmOutFmt, sizeof(pcmOutFmt)) ||
        !appendDpTlvWords(tlv, &off, sizeof(tlv), TB376FC_DP_AUD_IID_PCM_CNV,
                          TB376FC_DP_AUD_PARAM_PCM_CNV_CFG, pcmCnvCfg, sizeof(pcmCnvCfg)) ||
        !appendDpTlvWords(tlv, &off, sizeof(tlv), TB376FC_DP_AUD_IID_DP_SINK,
                          TB376FC_DP_AUD_PARAM_HW_EP_MF_CFG, dpMf, sizeof(dpMf)) ||
        !appendDpTlvWords(tlv, &off, sizeof(tlv), TB376FC_DP_AUD_IID_DP_SINK,
                          TB376FC_DP_AUD_PARAM_HW_EP_FRAME_SIZE, dpFs, sizeof(dpFs)) ||
        !appendDpTlvWords(tlv, &off, sizeof(tlv), TB376FC_DP_AUD_IID_DP_SINK,
                          TB376FC_DP_AUD_PARAM_DP_INTF_CFG, dpIntf, sizeof(dpIntf))) {
        return TB376FC_DP_ERR_ARG;
    }
    return encodeDpInbandCmd(
        TB376FC_DP_AUD_GPR_PORT_APM, token, TB376FC_DP_AUD_APM_CMD_SET_CFG,
        tlv, off, outBuf, outCap, outLen);
}

extern "C" int tb376fc_dp_audio_build_wr_ep_set_cfg(
    uint32_t token,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outLen) {
    // Separate best-effort WR_SH_MEM_EP (0x4792) PARAM_ID_MEDIA_FORMAT (0x0800100c): 48 kHz 2-ch S32_LE Q31
    uint8_t tlv[64];
    uint32_t off = 0U;
    const uint32_t wrMf[8] = {
        kDataFmtFixedPoint,
        kMediaFmtIdPcm,
        20U,
        TB376FC_DP_AUD_SAMPLE_RATE_HZ,
        (1U << 16U) | 32U,  // bit_width=32, alignment=1 (LSB)
        (31U << 16U) | 32U, // bits_per_sample=32, q_factor=31
        (2U << 16U) | 1U,   // endianness=1 (LE), num_channels=2
        0x00000201U         // ch_map = {FL=1, FR=2}
    };
    if (!appendDpTlvWords(tlv, &off, sizeof(tlv), TB376FC_DP_AUD_IID_WR_EP,
                          kParamMediaFormat, wrMf, sizeof(wrMf))) {
        return TB376FC_DP_ERR_ARG;
    }
    return encodeDpInbandCmd(
        TB376FC_DP_AUD_GPR_PORT_APM, token, TB376FC_DP_AUD_APM_CMD_SET_CFG,
        tlv, off, outBuf, outCap, outLen);
}

extern "C" int tb376fc_dp_audio_build_graph_cmd(
    uint32_t token,
    uint32_t opcode,
    bool bothSubgraphs,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outLen) {
    if (opcode != TB376FC_DP_AUD_APM_CMD_GRAPH_PREPARE &&
        opcode != TB376FC_DP_AUD_APM_CMD_GRAPH_START &&
        opcode != TB376FC_DP_AUD_APM_CMD_GRAPH_STOP &&
        opcode != TB376FC_DP_AUD_APM_CMD_GRAPH_CLOSE &&
        opcode != TB376FC_DP_AUD_APM_CMD_GRAPH_FLUSH) {
        return TB376FC_DP_ERR_ARG;
    }
    uint8_t tlv[40];
    uint32_t off = 0U;
    if (bothSubgraphs) {
        const uint32_t sgWords[3] = { 2U, TB376FC_DP_AUD_SG_STREAM, TB376FC_DP_AUD_SG_DEV };
        if (!appendDpTlvWords(tlv, &off, sizeof(tlv), TB376FC_DP_AUD_GPR_PORT_APM,
                              TB376FC_DP_AUD_PARAM_SG_ID_LIST, sgWords, sizeof(sgWords))) {
            return TB376FC_DP_ERR_ARG;
        }
    } else {
        const uint32_t sgWords[2] = { 1U, TB376FC_DP_AUD_SG_STREAM };
        if (!appendDpTlvWords(tlv, &off, sizeof(tlv), TB376FC_DP_AUD_GPR_PORT_APM,
                              TB376FC_DP_AUD_PARAM_SG_ID_LIST, sgWords, sizeof(sgWords))) {
            return TB376FC_DP_ERR_ARG;
        }
    }
    return encodeDpInbandCmd(
        TB376FC_DP_AUD_GPR_PORT_APM, token, opcode, tlv, off, outBuf, outCap, outLen);
}

extern "C" int tb376fc_dp_audio_build_wr_media_fmt(
    uint32_t token,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outLen) {
    uint8_t pl[32];
    dpAudZeroMem(pl, sizeof(pl));
    dpAudWrLe32(pl + 0U, kDataFmtFixedPoint);
    dpAudWrLe32(pl + 4U, kMediaFmtIdPcm);
    dpAudWrLe32(pl + 8U, 20U);
    dpAudWrLe32(pl + 12U, TB376FC_DP_AUD_SAMPLE_RATE_HZ);
    dpAudWrLe16(pl + 16U, 32U); // bit_width = 32
    dpAudWrLe16(pl + 18U, 1U);  // alignment = 1 (LSB)
    dpAudWrLe16(pl + 20U, 32U); // bits_per_sample = 32
    dpAudWrLe16(pl + 22U, 31U); // q_factor = 31
    dpAudWrLe16(pl + 24U, 1U);  // endianness = 1 (LE)
    dpAudWrLe16(pl + 26U, 2U);  // num_channels = 2
    pl[28] = 1U;                // FL
    pl[29] = 2U;                // FR

    Tb376fcDpAudGprHdr h;
    dpAudZeroMem(&h, sizeof(h));
    h.hdr_words  = TB376FC_DP_AUD_GPR_HDR_WORDS;
    h.dst_domain = TB376FC_DP_AUD_GPR_DOMAIN_ADSP;
    h.src_domain = TB376FC_DP_AUD_GPR_DOMAIN_APPS;
    h.src_port   = TB376FC_DP_AUD_GPR_PORT_CLIENT;
    h.dst_port   = TB376FC_DP_AUD_IID_WR_EP;
    h.token      = token;
    h.opcode     = TB376FC_DP_AUD_DATA_CMD_WR_MEDIA_FMT;
    return tb376fc_dp_audio_gpr_encode(&h, pl, sizeof(pl), outBuf, outCap, outLen);
}

extern "C" int tb376fc_dp_audio_build_wr_data_v2(
    uint32_t token,
    uint32_t memMapHandle,
    uint32_t offsetBytes,
    uint32_t sizeBytes,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outLen) {
    if (memMapHandle == 0U || sizeBytes == 0U || (sizeBytes % TB376FC_DP_AUD_FRAME_BYTES_S32) != 0U) {
        return TB376FC_DP_ERR_ARG;
    }
    // Exact 44 B apm_data_cmd_wr_sh_mem_ep_data_buffer_v2 in OFFSET_MODE (buf_addr_lsw=offsetBytes, msw=0)
    uint8_t pl[44];
    dpAudZeroMem(pl, sizeof(pl));
    dpAudWrLe32(pl + 0U, offsetBytes);
    dpAudWrLe32(pl + 4U, 0U);
    dpAudWrLe32(pl + 8U, memMapHandle);
    dpAudWrLe32(pl + 12U, sizeBytes);

    Tb376fcDpAudGprHdr h;
    dpAudZeroMem(&h, sizeof(h));
    h.hdr_words  = TB376FC_DP_AUD_GPR_HDR_WORDS;
    h.dst_domain = TB376FC_DP_AUD_GPR_DOMAIN_ADSP;
    h.src_domain = TB376FC_DP_AUD_GPR_DOMAIN_APPS;
    h.src_port   = TB376FC_DP_AUD_GPR_PORT_CLIENT;
    h.dst_port   = TB376FC_DP_AUD_IID_WR_EP;
    h.token      = token;
    h.opcode     = TB376FC_DP_AUD_DATA_CMD_WR_BUFFER_V2;
    return tb376fc_dp_audio_gpr_encode(&h, pl, sizeof(pl), outBuf, outCap, outLen);
}

extern "C" void tb376fc_dp_audio_spf_init(
    Tb376fcDpAudSpfSession *sess,
    const Tb376fcDpAudSpfOps *ops,
    uint32_t dmaIova32,
    uint32_t dmaBytes,
    uint8_t bps) {
    if (!sess) {
        return;
    }
    dpAudZeroMem(sess, sizeof(*sess));
    if (ops) {
        sess->ops = *ops;
    }
    sess->dmaIova32 = dmaIova32;
    sess->dmaBytes  = dmaBytes;
    sess->bps       = (bps == 16U) ? 16U : 24U;
    sess->nextToken = 0x5000U;
    sess->state     = TB376FC_DP_AUD_SPF_IDLE;
}

namespace {

void dpAudRollbackStartFail(
    Tb376fcDpAudSpfSession *sess,
    uint8_t step,
    uint32_t maxPolls,
    uint32_t pollDelayUs) {
    if (!sess) {
        return;
    }
    const uint32_t failSt = sess->lastRxStatus;
    const uint32_t failOp = sess->lastRxOpcode;
    (void)tb376fc_dp_audio_spf_stop_and_close(sess, maxPolls, pollDelayUs);
    sess->lastFailStep = step;
    sess->lastRxStatus = failSt;
    sess->lastRxOpcode = failOp;
}

} // namespace

extern "C" int tb376fc_dp_audio_spf_start(
    Tb376fcDpAudSpfSession *sess,
    uint32_t maxPolls,
    uint32_t pollDelayUs) {
    if (!sess || !sess->ops.sendGpr || !sess->ops.recvGpr ||
        sess->dmaIova32 == 0U || sess->dmaBytes < TB376FC_DP_AUD_PERIOD_BYTES) {
        return TB376FC_DP_ERR_ARG;
    }
    if (sess->state == TB376FC_DP_AUD_SPF_STARTED) {
        return TB376FC_DP_OK;
    }
    if (sess->ops.isReady && !sess->ops.isReady(sess->ops.ctx)) {
        return TB376FC_DP_ERR_NOT_READY;
    }

    sess->lastFailStep = 0U;
    sess->lastRxStatus = 0U;
    sess->lastRxOpcode = 0U;

    // 1. Acquire Audio Tier-4 RPMh hold while DP audio graph is open
    if (sess->ops.rpmhHold && !sess->rpmhHeld) {
        const int rRc = sess->ops.rpmhHold(sess->ops.ctx, true);
        if (rRc != TB376FC_DP_OK) {
            sess->lastFailStep = 1U;
            return rRc;
        }
        sess->rpmhHeld = true;
    }

    uint8_t pkt[512];
    uint32_t len = 0U;
    int rc = TB376FC_DP_OK;

    // 2. Request PRM LPASS core resources: 0x0800102b (fallback hw_core_id=1) +
    //    best-effort hw_core_id=2 (LPASS_AUDIO_HW_CORE) + best-effort 0x08001a6e (matching Speaker ADSP)
    if (!sess->prmCoreHeld) {
        rc = tb376fc_dp_audio_build_prm_core(
            TB376FC_DP_AUD_PRM_RSC_LPASS_CORE, sess->nextToken++, true, pkt, sizeof(pkt), &len);
        if (rc == TB376FC_DP_OK) {
            rc = dpAudRunCmdSync(sess, pkt, len, TB376FC_DP_AUD_PRM_CMD_REQ_HW_RSC,
                                 TB376FC_DP_AUD_PRM_RSP_REQ_HW_RSC, maxPolls, pollDelayUs, nullptr);
        }
        if (rc == TB376FC_DP_ERR_STATE) {
            rc = tb376fc_dp_audio_build_prm_hw_core(
                1U, sess->nextToken++, true, pkt, sizeof(pkt), &len);
            if (rc == TB376FC_DP_OK) {
                rc = dpAudRunCmdSync(sess, pkt, len, TB376FC_DP_AUD_PRM_CMD_REQ_HW_RSC,
                                     TB376FC_DP_AUD_PRM_RSP_REQ_HW_RSC, maxPolls, pollDelayUs, nullptr);
            }
            if (rc == TB376FC_DP_OK) {
                sess->prmUsedHwCoreFallback = true;
            }
        }
        if (rc != TB376FC_DP_OK) {
            dpAudRollbackStartFail(sess, 2U, maxPolls, pollDelayUs);
            return rc;
        }
        // Best-effort PRM LPASS_AUDIO HW core vote (hw_core_id=2, exact Speaker ADSP parity)
        sess->prmHwCore2Held = false;
        if (tb376fc_dp_audio_build_prm_hw_core(
                2U, sess->nextToken++, true, pkt, sizeof(pkt), &len) == TB376FC_DP_OK) {
            if (dpAudRunCmdSync(sess, pkt, len, TB376FC_DP_AUD_PRM_CMD_REQ_HW_RSC,
                                TB376FC_DP_AUD_PRM_RSP_REQ_HW_RSC, maxPolls, pollDelayUs, nullptr) == TB376FC_DP_OK) {
                sess->prmHwCore2Held = true;
            }
        }
        // Best-effort v2 core vote (matching SM8735P PRM sequence)
        if (tb376fc_dp_audio_build_prm_core(
                TB376FC_DP_AUD_PRM_RSC_HW_CORE_V2, sess->nextToken++, true, pkt, sizeof(pkt), &len) == TB376FC_DP_OK) {
            (void)dpAudRunCmdSync(sess, pkt, len, TB376FC_DP_AUD_PRM_CMD_REQ_HW_RSC,
                                  TB376FC_DP_AUD_PRM_RSP_REQ_HW_RSC, maxPolls, pollDelayUs, nullptr);
        }
        sess->prmCoreHeld = true;
    }

    // 3. SHMEM_MAP (pool=3, OFFSET_MODE=4, msw=1)
    if (sess->memMapHandle == 0U) {
        sess->lastRxStatus = 0U;
        sess->lastRxOpcode = 0U;
        uint32_t handle = 0U;
        rc = tb376fc_dp_audio_build_shmem_map(
            sess->nextToken++, sess->dmaIova32, sess->dmaBytes, pkt, sizeof(pkt), &len);
        if (rc == TB376FC_DP_OK) {
            rc = dpAudRunCmdSync(sess, pkt, len, TB376FC_DP_AUD_APM_CMD_SHMEM_MAP,
                                 TB376FC_DP_AUD_APM_RSP_SHMEM_MAP, maxPolls, pollDelayUs, &handle);
        }
        if (rc != TB376FC_DP_OK || handle == 0U) {
            dpAudRollbackStartFail(sess, 3U, maxPolls, pollDelayUs);
            return (rc != TB376FC_DP_OK) ? rc : TB376FC_DP_ERR_STATE;
        }
        sess->memMapHandle = handle;
        sess->state        = TB376FC_DP_AUD_SPF_MAPPED;
    }

    // 4..5. Two-packet GRAPH_OPEN (<= 512 B each): Device SG (0xb0000093) then Stream SG (0xb0000193) + Conn
    sess->lastRxStatus = 0U;
    sess->lastRxOpcode = 0U;
    rc = tb376fc_dp_audio_build_graph_open_dev(sess->nextToken++, pkt, sizeof(pkt), &len);
    if (rc == TB376FC_DP_OK) {
        rc = dpAudRunCmdSync(sess, pkt, len, TB376FC_DP_AUD_APM_CMD_GRAPH_OPEN, 0U, maxPolls, pollDelayUs, nullptr);
    }
    if (rc != TB376FC_DP_OK) {
        dpAudRollbackStartFail(sess, 4U, maxPolls, pollDelayUs);
        return rc;
    }
    sess->state = TB376FC_DP_AUD_SPF_OPENED;

    sess->lastRxStatus = 0U;
    sess->lastRxOpcode = 0U;
    rc = tb376fc_dp_audio_build_graph_open_stream(sess->nextToken++, pkt, sizeof(pkt), &len);
    if (rc == TB376FC_DP_OK) {
        rc = dpAudRunCmdSync(sess, pkt, len, TB376FC_DP_AUD_APM_CMD_GRAPH_OPEN, 0U, maxPolls, pollDelayUs, nullptr);
    }
    if (rc != TB376FC_DP_OK) {
        dpAudRollbackStartFail(sess, 5U, maxPolls, pollDelayUs);
        return rc;
    }

    // 6. Required SET_CFG (PCM_CNV 0x4795 + DP_SINK 0x434d)
    sess->lastRxStatus = 0U;
    sess->lastRxOpcode = 0U;
    rc = tb376fc_dp_audio_build_set_cfg(
        sess->nextToken++, sess->bps, 0U, 0U, 0U, pkt, sizeof(pkt), &len);
    if (rc == TB376FC_DP_OK) {
        rc = dpAudRunCmdSync(sess, pkt, len, TB376FC_DP_AUD_APM_CMD_SET_CFG, 0U, maxPolls, pollDelayUs, nullptr);
    }
    if (rc != TB376FC_DP_OK) {
        dpAudRollbackStartFail(sess, 6U, maxPolls, pollDelayUs);
        return rc;
    }

    // 6b. Best-effort WR_SH_MEM_EP (0x4792) PARAM_ID_MEDIA_FORMAT (0x0800100c), matching Speaker ADSP!
    if (tb376fc_dp_audio_build_wr_ep_set_cfg(sess->nextToken++, pkt, sizeof(pkt), &len) == TB376FC_DP_OK) {
        (void)dpAudRunCmdSync(sess, pkt, len, TB376FC_DP_AUD_APM_CMD_SET_CFG, 0U, maxPolls, pollDelayUs, nullptr);
    }

    // 7. GRAPH_PREPARE (both SGs)
    sess->lastRxStatus = 0U;
    sess->lastRxOpcode = 0U;
    rc = tb376fc_dp_audio_build_graph_cmd(
        sess->nextToken++, TB376FC_DP_AUD_APM_CMD_GRAPH_PREPARE, true, pkt, sizeof(pkt), &len);
    if (rc == TB376FC_DP_OK) {
        rc = dpAudRunCmdSync(sess, pkt, len, TB376FC_DP_AUD_APM_CMD_GRAPH_PREPARE, 0U, maxPolls, pollDelayUs, nullptr);
    }
    if (rc != TB376FC_DP_OK) {
        dpAudRollbackStartFail(sess, 7U, maxPolls, pollDelayUs);
        return rc;
    }

    // 8. Synchronized sde_dp audio MMIO enable STRICTLY BEFORE GRAPH_START (stock hdmi_dlkm.ko ordering!)
    if (sess->ops.dpLinkEnable) {
        sess->lastRxStatus = 0U;
        sess->lastRxOpcode = 0U;
        rc = sess->ops.dpLinkEnable(sess->ops.ctx, true, sess->bps);
        if (rc != TB376FC_DP_OK) {
            dpAudRollbackStartFail(sess, 8U, maxPolls, pollDelayUs);
            return rc;
        }
        sess->dpLinkAudOn = true;
    }

    // 9. GRAPH_START (both SGs)
    sess->lastRxStatus = 0U;
    sess->lastRxOpcode = 0U;
    rc = tb376fc_dp_audio_build_graph_cmd(
        sess->nextToken++, TB376FC_DP_AUD_APM_CMD_GRAPH_START, true, pkt, sizeof(pkt), &len);
    if (rc == TB376FC_DP_OK) {
        rc = dpAudRunCmdSync(sess, pkt, len, TB376FC_DP_AUD_APM_CMD_GRAPH_START, 0U, maxPolls, pollDelayUs, nullptr);
    }
    if (rc != TB376FC_DP_OK) {
        dpAudRollbackStartFail(sess, 9U, maxPolls, pollDelayUs);
        return rc;
    }

    // 10. DATA_CMD_WR_SH_MEM_EP_MEDIA_FMT to 0x4792 (best-effort sync, matching Speaker ADSP sequence)
    if (tb376fc_dp_audio_build_wr_media_fmt(sess->nextToken++, pkt, sizeof(pkt), &len) == TB376FC_DP_OK) {
        (void)dpAudRunCmdSync(
            sess, pkt, len, TB376FC_DP_AUD_DATA_CMD_WR_MEDIA_FMT, 0U,
            (maxPolls > 200U) ? 200U : maxPolls, pollDelayUs, nullptr);
    }

    // Reconcile any counter drift (both under- and over-completion) from a prior closed session before streaming.
    sess->completedBuffers = sess->submittedBuffers;

    sess->state = TB376FC_DP_AUD_SPF_STARTED;
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_audio_spf_submit_period(
    Tb376fcDpAudSpfSession *sess,
    uint32_t offsetBytes,
    uint32_t sizeBytes,
    uint32_t *outToken) {
    if (!sess || !sess->ops.sendGpr || sess->state != TB376FC_DP_AUD_SPF_STARTED ||
        sess->memMapHandle == 0U || sizeBytes == 0U ||
        offsetBytes > sess->dmaBytes || sizeBytes > sess->dmaBytes - offsetBytes) {
        return TB376FC_DP_ERR_ARG;
    }
    uint8_t pkt[96];
    uint32_t len = 0U;
    const uint32_t tok = sess->nextToken++;
    int rc = tb376fc_dp_audio_build_wr_data_v2(
        tok, sess->memMapHandle, offsetBytes, sizeBytes, pkt, sizeof(pkt), &len);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    rc = sess->ops.sendGpr(sess->ops.ctx, pkt, len);
    if (rc == TB376FC_DP_OK) {
        sess->txPkts           += 1U;
        sess->submittedBuffers += 1U;
        if (outToken) {
            *outToken = tok;
        }
    }
    return rc;
}

extern "C" int tb376fc_dp_audio_spf_prime_silent(
    Tb376fcDpAudSpfSession *sess,
    uint8_t *dmaVa,
    uint32_t dmaSlots,
    uint32_t slotStride,
    uint32_t periodBytes,
    uint32_t targetInFlight,
    uint32_t *ioNextSlot,
    void (*cacheClean)(void *ctx, const void *va, size_t bytes),
    void *cacheCtx,
    uint32_t *outSubmitted) {
    if (outSubmitted) {
        *outSubmitted = 0U;
    }
    if (!sess || !dmaVa || !ioNextSlot || dmaSlots == 0U || slotStride == 0U ||
        periodBytes == 0U || periodBytes > slotStride ||
        sess->state != TB376FC_DP_AUD_SPF_STARTED) {
        return TB376FC_DP_ERR_ARG;
    }
    const uint64_t totalNeed = static_cast<uint64_t>(dmaSlots) * static_cast<uint64_t>(slotStride);
    if (totalNeed > static_cast<uint64_t>(sess->dmaBytes)) {
        return TB376FC_DP_ERR_ARG;
    }
    uint32_t inFlight = (sess->submittedBuffers >= sess->completedBuffers)
                      ? (sess->submittedBuffers - sess->completedBuffers)
                      : 0U;
    uint32_t nextSlot  = (*ioNextSlot) % dmaSlots;
    uint32_t submitted = 0U;
    int lastRc = TB376FC_DP_OK;
    while (inFlight < targetInFlight) {
        const uint32_t slotOff = nextSlot * slotStride;
        uint8_t *slotVa        = dmaVa + slotOff;
        dpAudZeroMem(slotVa, periodBytes);
        if (cacheClean) {
            cacheClean(cacheCtx, slotVa, periodBytes);
        }
        uint32_t tok = 0U;
        lastRc = tb376fc_dp_audio_spf_submit_period(sess, slotOff, periodBytes, &tok);
        if (lastRc != TB376FC_DP_OK) {
            break;
        }
        nextSlot   = (nextSlot + 1U) % dmaSlots;
        inFlight  += 1U;
        submitted += 1U;
    }
    *ioNextSlot = nextSlot;
    if (outSubmitted) {
        *outSubmitted = submitted;
    }
    return (submitted > 0U || inFlight >= targetInFlight) ? TB376FC_DP_OK : lastRc;
}

extern "C" int tb376fc_dp_audio_spf_poll_done(
    Tb376fcDpAudSpfSession *sess,
    uint32_t *outDoneDelta) {
    if (outDoneDelta) {
        *outDoneDelta = 0U;
    }
    if (!sess || !sess->ops.recvGpr) {
        return TB376FC_DP_ERR_ARG;
    }
    uint32_t delta = 0U;
    uint8_t rxBuf[512];
    for (uint32_t iter = 0U; iter < 32U; ++iter) {
        uint32_t rxLen = 0U;
        const int rc = sess->ops.recvGpr(sess->ops.ctx, rxBuf, sizeof(rxBuf), &rxLen);
        if (rc != TB376FC_DP_OK || rxLen < TB376FC_DP_AUD_GPR_HDR_BYTES) {
            break;
        }
        Tb376fcDpAudGprHdr rh;
        const uint8_t *pl = nullptr;
        uint32_t plen = 0U;
        if (tb376fc_dp_audio_gpr_decode(rxBuf, rxLen, &rh, &pl, &plen) != TB376FC_DP_OK) {
            continue;
        }
        sess->rxPkts += 1U;
        sess->lastRxOpcode = rh.opcode;
        if (rh.opcode == TB376FC_DP_AUD_DATA_RSP_WR_DONE_V2_A ||
            rh.opcode == TB376FC_DP_AUD_DATA_RSP_WR_DONE_V2_B) {
            sess->completedBuffers += 1U;
            sess->lastDoneToken  = rh.token;
            sess->lastDoneStatus = (plen >= 16U) ? dpAudRdLe32(pl + 12U)
                                 : ((plen >= 12U) ? dpAudRdLe32(pl + 8U) : 0U);
            delta += 1U;
        } else if (rh.opcode == TB376FC_DP_AUD_GPR_IBASIC_RSP && plen >= 8U) {
            sess->lastRxStatus = dpAudRdLe32(pl + 4U);
        }
    }
    if (outDoneDelta) {
        *outDoneDelta = delta;
    }
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_audio_spf_stop_and_close(
    Tb376fcDpAudSpfSession *sess,
    uint32_t maxPolls,
    uint32_t pollDelayUs) {
    if (!sess) {
        return TB376FC_DP_ERR_ARG;
    }
    uint8_t pkt[128];
    uint32_t len = 0U;

    // 1. GRAPH_STOP (both SGs) while link is still clocking
    if (sess->state == TB376FC_DP_AUD_SPF_STARTED) {
        if (tb376fc_dp_audio_build_graph_cmd(
                sess->nextToken++, TB376FC_DP_AUD_APM_CMD_GRAPH_STOP, true, pkt, sizeof(pkt), &len) == TB376FC_DP_OK) {
            (void)dpAudRunCmdSync(sess, pkt, len, TB376FC_DP_AUD_APM_CMD_GRAPH_STOP, 0U, maxPolls, pollDelayUs, nullptr);
        }
        sess->state = TB376FC_DP_AUD_SPF_OPENED;
    }

    // 2. Clear DP_AUDIO_CFG[0] = 0 STRICTLY AFTER GRAPH_STOP!
    if (sess->dpLinkAudOn && sess->ops.dpLinkEnable) {
        (void)sess->ops.dpLinkEnable(sess->ops.ctx, false, sess->bps);
        sess->dpLinkAudOn = false;
    }

    // 3. GRAPH_CLOSE (both SGs)
    if (sess->state >= TB376FC_DP_AUD_SPF_OPENED) {
        if (tb376fc_dp_audio_build_graph_cmd(
                sess->nextToken++, TB376FC_DP_AUD_APM_CMD_GRAPH_CLOSE, true, pkt, sizeof(pkt), &len) == TB376FC_DP_OK) {
            (void)dpAudRunCmdSync(sess, pkt, len, TB376FC_DP_AUD_APM_CMD_GRAPH_CLOSE, 0U, maxPolls, pollDelayUs, nullptr);
        }
        sess->state = (sess->memMapHandle != 0U) ? TB376FC_DP_AUD_SPF_MAPPED : TB376FC_DP_AUD_SPF_IDLE;
    }

    // 4. SHMEM_UNMAP
    if (sess->memMapHandle != 0U) {
        if (tb376fc_dp_audio_build_shmem_unmap(
                sess->nextToken++, sess->memMapHandle, pkt, sizeof(pkt), &len) == TB376FC_DP_OK) {
            (void)dpAudRunCmdSync(sess, pkt, len, TB376FC_DP_AUD_APM_CMD_SHMEM_UNMAP, 0U, maxPolls, pollDelayUs, nullptr);
        }
        sess->memMapHandle = 0U;
    }

    // 5. Release PRM core votes (0x08001a6e, hw_core_id=2 if held, then LPASS_CORE / hw_core_id=1)
    if (sess->prmCoreHeld) {
        if (tb376fc_dp_audio_build_prm_core(
                TB376FC_DP_AUD_PRM_RSC_HW_CORE_V2, sess->nextToken++, false, pkt, sizeof(pkt), &len) == TB376FC_DP_OK) {
            (void)dpAudRunCmdSync(sess, pkt, len, TB376FC_DP_AUD_PRM_CMD_REL_HW_RSC,
                                  TB376FC_DP_AUD_PRM_RSP_REL_HW_RSC, maxPolls, pollDelayUs, nullptr);
        }
        if (sess->prmHwCore2Held) {
            if (tb376fc_dp_audio_build_prm_hw_core(
                    2U, sess->nextToken++, false, pkt, sizeof(pkt), &len) == TB376FC_DP_OK) {
                (void)dpAudRunCmdSync(sess, pkt, len, TB376FC_DP_AUD_PRM_CMD_REL_HW_RSC,
                                      TB376FC_DP_AUD_PRM_RSP_REL_HW_RSC, maxPolls, pollDelayUs, nullptr);
            }
            sess->prmHwCore2Held = false;
        }
        const int relRc = sess->prmUsedHwCoreFallback
            ? tb376fc_dp_audio_build_prm_hw_core(1U, sess->nextToken++, false, pkt, sizeof(pkt), &len)
            : tb376fc_dp_audio_build_prm_core(
                  TB376FC_DP_AUD_PRM_RSC_LPASS_CORE, sess->nextToken++, false, pkt, sizeof(pkt), &len);
        if (relRc == TB376FC_DP_OK) {
            (void)dpAudRunCmdSync(sess, pkt, len, TB376FC_DP_AUD_PRM_CMD_REL_HW_RSC,
                                  TB376FC_DP_AUD_PRM_RSP_REL_HW_RSC, maxPolls, pollDelayUs, nullptr);
        }
        sess->prmCoreHeld = false;
        sess->prmUsedHwCoreFallback = false;
    }

    // 6. Release Audio Tier-4 RPMh hold
    if (sess->rpmhHeld && sess->ops.rpmhHold) {
        (void)sess->ops.rpmhHold(sess->ops.ctx, false);
        sess->rpmhHeld = false;
    }

    // 7. Drain any trailing WR_DONE_V2 completions and reconcile buffers dropped/late on GRAPH_CLOSE
    //    so a subsequent start or resume session begins with zero stale in-flight count.
    if (sess->ops.recvGpr) {
        uint32_t drainDelta = 0U;
        (void)tb376fc_dp_audio_spf_poll_done(sess, &drainDelta);
    }
    sess->completedBuffers = sess->submittedBuffers;

    sess->state = TB376FC_DP_AUD_SPF_IDLE;
    return TB376FC_DP_OK;
}

// ============================================================================
// XNU Isolated Second IOAudio2Device (Tb376fcDpAudio2Device) & Worker Thread
// ============================================================================
#if !defined(TB376FC_DP_HOST_TEST)

class Tb376fcDpAudio2Device;

namespace {

// Exact 40-byte 24A446 IOAudio2EngineStatus layout ([IOAudio2Device + 0x90])
struct DpIoAudio2EngineStatus {
    uint64_t sample_time;
    uint64_t host_time;
    uint64_t seed;
    uint64_t input_position;
    uint64_t output_position;
};

static_assert(sizeof(DpIoAudio2EngineStatus) == 40U, "IOAudio2EngineStatus must be exact 40 bytes");

inline void dpAudWriteZeroTsPair(volatile DpIoAudio2EngineStatus *st, uint64_t sampleTime, uint64_t hostTime) {
#if defined(__aarch64__)
    __atomic_thread_fence(__ATOMIC_RELEASE);
    __asm__ volatile("stp %0, %1, [%2]" :: "r"(sampleTime), "r"(hostTime), "r"(st) : "memory");
    __atomic_thread_fence(__ATOMIC_RELEASE);
#else
    __atomic_thread_fence(__ATOMIC_RELEASE);
    st->sample_time = sampleTime;
    st->host_time   = hostTime;
    __atomic_thread_fence(__ATOMIC_RELEASE);
#endif
}

inline void dpAudResetZeroTs(volatile DpIoAudio2EngineStatus *st, uint64_t anchorTicks, uint64_t seed) {
    if (!st) {
        return;
    }
    st->input_position  = 0ULL;
    st->output_position = 0ULL;
    dpAudWriteZeroTsPair(st, 0ULL, anchorTicks);
    st->seed = seed;
    __atomic_thread_fence(__ATOMIC_RELEASE);
}

inline void dpAudCleanCacheRange(const void *va, size_t len) {
#if defined(__aarch64__)
    const uintptr_t start = reinterpret_cast<uintptr_t>(va) & ~static_cast<uintptr_t>(63U);
    const uintptr_t end   = reinterpret_cast<uintptr_t>(va) + len;
    for (uintptr_t p = start; p < end; p += 64U) {
        __asm__ volatile("dc cvac, %0" :: "r"(p) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
#else
    (void)va;
    (void)len;
#endif
}

void dpAudSetDictU32(OSDictionary *d, const char *k, uint32_t v) {
    if (!d || !k) return;
    if (OSNumber *n = OSNumber::withNumber(static_cast<unsigned long long>(v), 32U)) {
        d->setObject(k, n);
        n->release();
    }
}

void dpAudSetDictU64(OSDictionary *d, const char *k, uint64_t v) {
    if (!d || !k) return;
    if (OSNumber *n = OSNumber::withNumber(static_cast<unsigned long long>(v), 64U)) {
        d->setObject(k, n);
        n->release();
    }
}

void dpAudSetDictStr(OSDictionary *d, const char *k, const char *v) {
    if (!d || !k || !v) return;
    if (OSString *s = OSString::withCString(v)) {
        d->setObject(k, s);
        s->release();
    }
}

bool dpAudIsRate48k(uint64_t rawRate) {
    return (rawRate == TB376FC_DP_AUD_RATE_48K_Q32_32) ||
           (rawRate == TB376FC_DP_AUD_RATE_48K_IEEE_F64);
}

OSDictionary *dpAudMakeAvailFmt(uint32_t bitsPerCh, uint32_t frameBytes) {
    OSDictionary *d = OSDictionary::withCapacity(10U);
    if (!d) return nullptr;
    dpAudSetDictU64(d, "min sample rate", TB376FC_DP_AUD_RATE_48K_Q32_32);
    dpAudSetDictU64(d, "max sample rate", TB376FC_DP_AUD_RATE_48K_Q32_32);
    dpAudSetDictU32(d, "format ID", 0x6c70636dU);    // 'lpcm'
    dpAudSetDictU32(d, "format flags", 0x0000000cU); // SignedInteger | Packed
    dpAudSetDictU32(d, "bytes per packet", frameBytes);
    dpAudSetDictU32(d, "frames per packet", 1U);
    dpAudSetDictU32(d, "bytes per frame", frameBytes);
    dpAudSetDictU32(d, "channels per frame", TB376FC_DP_AUD_CHANNELS);
    dpAudSetDictU32(d, "bits per channel", bitsPerCh);
    return d;
}

int32_t dpAudEvalSineQ15(uint32_t phaseQ16) {
    const uint32_t idx256 = (phaseQ16 >> 16U) & 0xffU;
    const uint32_t frac   = phaseQ16 & 0xffffU;
    const uint32_t quad   = idx256 >> 6U;
    const uint32_t pos    = idx256 & 0x3fU;
    uint32_t i0 = pos;
    uint32_t i1 = pos + 1U;
    if ((quad & 1U) != 0U) {
        i0 = 64U - pos;
        i1 = 63U - pos;
    }
    const uint32_t y0 = static_cast<uint32_t>(kDpQuarterSineQ15[i0]);
    const uint32_t y1 = static_cast<uint32_t>(kDpQuarterSineQ15[i1]);
    uint32_t interp = y0;
    if (y1 >= y0) {
        interp = y0 + static_cast<uint32_t>((static_cast<uint64_t>(y1 - y0) * static_cast<uint64_t>(frac)) >> 16U);
    } else {
        interp = y0 - static_cast<uint32_t>((static_cast<uint64_t>(y0 - y1) * static_cast<uint64_t>(frac)) >> 16U);
    }
    return ((quad & 2U) != 0U) ? static_cast<int32_t>(0U - interp) : static_cast<int32_t>(interp);
}

// Heap-allocated runtime state (0 static array bloat -> mutable __DATA << 64 B!)
struct XnuDpAudioRt {
    IOLock                           *stateLock;
    IOLock                           *wakeLock;
    uint32_t                          wakeToken;
    uint32_t                          threadActive;
    uint32_t                          threadExited;
    bool                              stopping;
    bool                              suspended;
    bool                              workerParked;
    bool                              ladderPendingResume;
    bool                              engineWanted;
    bool                              streamIsS16;
    bool                              userMuted;
    bool                              diagToneEnabled;
    bool                              dmaFailLogged;
    bool                              dmaOkLogged;
    bool                              ladderAttempted;
    bool                              restartDetected;
    uint32_t                          ladderMode;
    uint32_t                          activePropSet;
    uint32_t                          ucSeenCount;
    uint32_t                          mapStreamCount;
    uint32_t                          spkUcMirrors;
    uint32_t                          firstUcPid;
    uint32_t                          traceCounts[5]; // 0=MAP_STREAM, 1=STREAM_ACT, 2=SET_CTRL, 3=SET_FMT, 4=SET_RATE
    uint64_t                          firstUcTicks;
    uint64_t                          ladderDelayTicks;
    uint32_t                          diagToneFramesLeft;
    uint32_t                          diagTonePhaseQ16;
    uint32_t                          volPct;
    uint8_t                           bps;
    uint64_t                          engineSeed;
    uint64_t                          engineAnchorTicks;
    uint64_t                          ticksPerFrame48k;
    uint64_t                          hwReadCursor;
    uint64_t                          nonZeroFrames;
    uint8_t                          *pcmRingVa;
    volatile DpIoAudio2EngineStatus  *engineStatus;
    Tb376fcDpLinkAudioCb              linkCb;
    void                             *linkCtx;
    Tb376fcDpAudio2Device            *dev;
    Tb376fcDpAudio2Device            *drainingDev;
    IOService                        *provider;
    IOBufferMemoryDescriptor         *dmaDesc;
    uint8_t                          *dmaVa;
    uint64_t                          dmaPa;
    uint32_t                          dmaIova32;
    Tb376fcDpAudSpfSession            spf;
    int32_t                           mixScratch[TB376FC_DP_AUD_PERIOD_FRAMES * TB376FC_DP_AUD_CHANNELS];
    char                              firstUcName[16];
    char                              deviceName[32];
};

void dpAudCopyProcName16(char dst[16], const char *src) {
    dpAudZeroMem(dst, 16U);
    if (!src) {
        return;
    }
    for (size_t i = 0U; i < 15U && src[i] != '\0'; ++i) {
        const char ch = src[i];
        dst[i] = (ch >= 0x20 && ch <= 0x7e) ? ch : '?';
    }
    dst[15] = '\0';
}

// Tiny file-scope POD control state (24 B mutable __DATA; +0 B for test-only sim bit in gDpAudLockState!)
constexpr uint32_t kDpAudLockStateMask = 0x00000003U;
constexpr uint32_t kDpAudSimCheckedBit = 0x00010000U;
IOLock       *gDpAudLock      = nullptr;
uint32_t      gDpAudLockState = 0U;
XnuDpAudioRt *gDpAudRt        = nullptr;

IOLock *ensureDpAudLock() {
    for (;;) {
        uint32_t st = __atomic_load_n(&gDpAudLockState, __ATOMIC_ACQUIRE);
        const uint32_t lkSt = st & kDpAudLockStateMask;
        if (lkSt == 2U) {
            return gDpAudLock;
        }
        if (lkSt == 0U) {
            const uint32_t want = (st & ~kDpAudLockStateMask) | 1U;
            if (__atomic_compare_exchange_n(&gDpAudLockState, &st, want, false,
                                            __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
                IOLock *lk = IOLockAlloc();
                if (!lk) {
                    uint32_t cur = __atomic_load_n(&gDpAudLockState, __ATOMIC_RELAXED);
                    while (!__atomic_compare_exchange_n(
                               &gDpAudLockState, &cur, (cur & ~kDpAudLockStateMask), false,
                               __ATOMIC_RELEASE, __ATOMIC_RELAXED)) {
                    }
                    return nullptr;
                }
                gDpAudLock = lk;
                uint32_t cur = __atomic_load_n(&gDpAudLockState, __ATOMIC_RELAXED);
                while (!__atomic_compare_exchange_n(
                           &gDpAudLockState, &cur, (cur & ~kDpAudLockStateMask) | 2U, false,
                           __ATOMIC_RELEASE, __ATOMIC_RELAXED)) {
                }
                return lk;
            }
        }
        IOSleep(1U);
    }
}

void dpAudSimConnectThread(void *, wait_result_t) {
    IOSleep(TB376FC_DP_AUD_SIM_DELAY_MS);
    if (__atomic_load_n(&gDpAudRt, __ATOMIC_ACQUIRE) == nullptr) {
        Tb376fcDpEdidInfo *simEdid =
            static_cast<Tb376fcDpEdidInfo *>(IOMallocData(sizeof(Tb376fcDpEdidInfo)));
        if (simEdid) {
            tb376fc_dp_audio_fill_sim_edid(simEdid);
            IOLog("[tb376fc-dp-aud] sim connect (test-only tb376fc-dp-aud-sim=1)\n");
            tb376fc_dp_audio_on_dp_connect(IOService::getResourceService(), simEdid, nullptr, nullptr);
            IOFreeData(simEdid, sizeof(Tb376fcDpEdidInfo));
        }
    }
    thread_terminate(current_thread());
}

void dpAudWakeWorker(XnuDpAudioRt *rt) {
    if (!rt || !rt->wakeLock) {
        return;
    }
    IOLockLock(rt->wakeLock);
    rt->wakeToken += 1U;
    IOLockWakeup(rt->wakeLock, &rt->wakeToken, false);
    IOLockUnlock(rt->wakeLock);
}

// SPF transport callbacks bridging directly to standby 3rd-client GPR mux (0x2005 / 0xfffd)
bool xnuDpSpfIsReady(void *) {
    return tb376fc_audio_mux_is_ready();
}

int xnuDpSpfSendGpr(void *, const void *pkt, uint32_t len) {
    return (tb376fc_audio_gpr_tx_send(pkt, len) == 0) ? TB376FC_DP_OK : TB376FC_DP_ERR_NOT_READY;
}

int xnuDpSpfRecvGpr(void *, void *outBuf, uint32_t outCap, uint32_t *outLen) {
    return (tb376fc_audio_gpr_dp_recv(outBuf, outCap, outLen) == 0) ? TB376FC_DP_OK : TB376FC_DP_ERR_NOT_READY;
}

int xnuDpSpfRpmhHold(void *, bool hold) {
    return (tb376fc_audio_rpmh_stream_hold(hold) == 0) ? TB376FC_DP_OK : TB376FC_DP_ERR_NOT_READY;
}

int xnuDpSpfLinkEnable(void *ctx, bool enable, uint8_t bps) {
    XnuDpAudioRt *rt = static_cast<XnuDpAudioRt *>(ctx);
    if (!rt || !rt->stateLock) {
        return TB376FC_DP_ERR_NOT_READY;
    }
    IOLockLock(rt->stateLock);
    Tb376fcDpLinkAudioCb cb = rt->linkCb;
    void *cbCtx             = rt->linkCtx;
    IOLockUnlock(rt->stateLock);
    if (!cb) {
        return enable ? TB376FC_DP_ERR_NOT_READY : TB376FC_DP_OK;
    }
    return cb(cbCtx, enable, bps);
}

void xnuDpSpfUdelay(void *, uint32_t us) {
    if (us >= 1000U) {
        IOSleep(us / 1000U);
    } else if (us > 0U) {
        IODelay(us);
    }
}

void dpAudSanitizeDeviceName(const Tb376fcDpEdidInfo *edid, char outName[32]) {
    const char *fallback = "DisplayPort";
    if (!edid || edid->monitorName[0] == '\0') {
        dpAudCopyMem(outName, fallback, 12U);
        return;
    }
    size_t len = 0U;
    for (size_t i = 0U; i < 13U && edid->monitorName[i] != '\0'; ++i) {
        const char ch = edid->monitorName[i];
        if (ch >= 0x20 && ch <= 0x7e) {
            outName[len++] = ch;
        }
    }
    while (len > 0U && outName[len - 1U] == ' ') {
        len -= 1U;
    }
    if (len == 0U) {
        dpAudCopyMem(outName, fallback, 12U);
        return;
    }
    outName[len] = '\0';
}

// Erase-behind read of 480 frames from CoreAudio KernelUserShared ring (prevents stale replay!)
void dpAudConsumeAndMixPeriod(
    uint8_t *ringVa,
    uint32_t ringFrames,
    uint64_t *ioCursor,
    bool srcIsS16,
    uint32_t volPct,
    bool muted,
    int32_t *outStereoS32,
    uint32_t frames,
    uint32_t *outNz) {
    if (outNz) {
        *outNz = 0U;
    }
    if (!outStereoS32 || frames == 0U) {
        return;
    }
    if (!ringVa || !ioCursor || ringFrames == 0U) {
        dpAudZeroMem(outStereoS32, static_cast<size_t>(frames) * 2U * sizeof(int32_t));
        return;
    }
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    tb376fc_dp_audio_mix_s32_period(
        ringVa, ringFrames, *ioCursor, srcIsS16, volPct, muted, outStereoS32, frames, outNz);
    // Erase-behind consumed ring slots (4-byte aligned volatile stores)
    const uint32_t wordsPerFrame = srcIsS16 ? 1U : 2U;
    volatile uint32_t *ring32 = reinterpret_cast<volatile uint32_t *>(ringVa);
    uint64_t cur = *ioCursor;
    for (uint32_t i = 0U; i < frames; ++i) {
        const uint32_t slot = static_cast<uint32_t>(cur % static_cast<uint64_t>(ringFrames));
        volatile uint32_t *p = ring32 + static_cast<size_t>(slot) * wordsPerFrame;
        for (uint32_t w = 0U; w < wordsPerFrame; ++w) {
            p[w] = 0U;
        }
        cur += 1ULL;
    }
    __atomic_thread_fence(__ATOMIC_RELEASE);
    *ioCursor = cur;
}

} // namespace

// ============================================================================
// Tb376fcDpAudio2Device : public IOAudio2Device (24A446 197-slot PAC ABI)
// ============================================================================
class Tb376fcDpAudio2Device : public IOAudio2Device {
    OSDeclareDefaultStructors(Tb376fcDpAudio2Device)
private:
    IOLock                          *fStateLock;
    IOBufferMemoryDescriptor        *fPcmMem;
    volatile DpIoAudio2EngineStatus *fEngineStatus;
    XnuDpAudioRt                    *fRt;
    uint64_t                         fTimestampSeed;
    uint32_t                         fVolumePct;
    uint32_t                         fMapStreamLogs;
    uint32_t                         fSetCtrlLogs;
    uint32_t                         fUserClientLogs;
    uint32_t                         fOpenUcCount;
    uint32_t                         fStartFailStage;
    uint32_t                         fPropSet;
    bool                             fUserMuted;
    bool                             fEngineStarted;
    bool                             fStreamActive;
    bool                             fStreamIsS16;
    char                             fDevName[32];

    void publishControlsLocked();
    void publishAudioPropertiesLocked();
    bool noteCallbackTrace(uint32_t slotIdx, IOReturn rc, bool isMapSuccess, uint32_t *outPropSet);

public:
    void bindRuntime(XnuDpAudioRt *rt, const char *devName, uint32_t propSet = TB376FC_DP_AUD_PROPSET_R2_FULL) {
        if (fStateLock) IOLockLock(fStateLock);
        fRt      = rt;
        fPropSet = (propSet == TB376FC_DP_AUD_PROPSET_SPEAKER_PARITY)
            ? TB376FC_DP_AUD_PROPSET_SPEAKER_PARITY
            : TB376FC_DP_AUD_PROPSET_R2_FULL;
        if (devName && devName[0] != '\0') {
            size_t i = 0U;
            for (; i < 31U && devName[i] != '\0'; ++i) {
                fDevName[i] = devName[i];
            }
            fDevName[i] = '\0';
        }
        if (fStateLock) IOLockUnlock(fStateLock);
    }

    void detachRuntime() {
        if (fStateLock) IOLockLock(fStateLock);
        fRt = nullptr;
        fEngineStarted = false;
        if (fStateLock) IOLockUnlock(fStateLock);
    }

    uint32_t openUcCount() const {
        return __atomic_load_n(&fOpenUcCount, __ATOMIC_ACQUIRE);
    }

    uint32_t startFailStage() const {
        return __atomic_load_n(&fStartFailStage, __ATOMIC_ACQUIRE);
    }

    bool init(OSDictionary *properties = nullptr) override;
    void free() override;
    IOReturn setProperties(OSObject *properties) override;
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    bool handleOpen(IOService *forClient, IOOptionBits options, void *arg) override;
    void handleClose(IOService *forClient, IOOptionBits options) override;
    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type,
                           OSDictionary *properties, IOUserClient **handler) override;
    IOReturn startIOEngine() override;
    IOReturn stopIOEngine() override;
    IOReturn setControlValue(UInt32 controlID, UInt32 value, UInt32 *outValue) override;
    IOReturn _ioa2SetNominalSampleRate_02615(const void *rateData, size_t rateSize) override;
    IOReturn _ioa2SetStreamCurrentFormat_0179e(UInt32 streamID, const void *fmtData, size_t fmtSize) override;
    IOReturn setStreamActive(UInt32 streamID, UInt32 active) override;
    IOReturn _ioa2ClientMemoryForStream_0c914(UInt32 streamID, IOOptionBits *options,
                                              IOMemoryDescriptor **memory) override;
};

OSDefineMetaClassAndStructors(Tb376fcDpAudio2Device, IOAudio2Device)
static_assert(sizeof(Tb376fcDpAudio2Device) > 0xe8U,
              "Tb376fcDpAudio2Device must extend 0xe8 IOAudio2Device base");

bool Tb376fcDpAudio2Device::init(OSDictionary *properties) {
    if (!IOAudio2Device::init(properties)) {
        return false;
    }
    fStateLock = IOLockAlloc();
    if (!fStateLock) {
        return false;
    }
    fPcmMem             = nullptr;
    fEngineStatus       = nullptr;
    fRt                 = nullptr;
    fTimestampSeed      = 1ULL;
    fVolumePct          = 75U;
    fMapStreamLogs      = 0U;
    fSetCtrlLogs        = 0U;
    fUserClientLogs     = 0U;
    fOpenUcCount        = 0U;
    fStartFailStage     = 0U;
    fPropSet            = TB376FC_DP_AUD_PROPSET_R2_FULL;
    fUserMuted          = false;
    fEngineStarted      = false;
    fStreamActive       = true;
    fStreamIsS16        = false;
    dpAudCopyMem(fDevName, "DisplayPort", 12U);
    return true;
}

bool Tb376fcDpAudio2Device::noteCallbackTrace(
    uint32_t slotIdx,
    IOReturn rc,
    bool isMapSuccess,
    uint32_t *outPropSet) {
    uint32_t propSet = fPropSet;
    bool shouldTrace = (rc != kIOReturnSuccess);
    if (fStateLock) IOLockLock(fStateLock);
    XnuDpAudioRt *rt = fRt;
    if (rt && rt->stateLock && slotIdx < 5U) {
        IOLockLock(rt->stateLock);
        propSet = rt->activePropSet;
        if (isMapSuccess) {
            rt->mapStreamCount += 1U;
        }
        const uint32_t cnt = ++rt->traceCounts[slotIdx];
        if (cnt <= 2U || rc != kIOReturnSuccess) {
            shouldTrace = true;
        }
        IOLockUnlock(rt->stateLock);
    }
    if (fStateLock) IOLockUnlock(fStateLock);
    if (outPropSet) {
        *outPropSet = propSet;
    }
    return shouldTrace;
}

bool Tb376fcDpAudio2Device::handleOpen(IOService *forClient, IOOptionBits options, void *arg) {
    const bool ok = IOService::handleOpen(forClient, options, arg);
    if (ok) {
        __atomic_fetch_add(&fOpenUcCount, 1U, __ATOMIC_ACQ_REL);
    }
    return ok;
}

void Tb376fcDpAudio2Device::handleClose(IOService *forClient, IOOptionBits options) {
    const bool wasOpen = IOService::handleIsOpen(forClient);
    IOService::handleClose(forClient, options);
    if (wasOpen) {
        uint32_t cur = __atomic_load_n(&fOpenUcCount, __ATOMIC_RELAXED);
        while (cur > 0U &&
               !__atomic_compare_exchange_n(&fOpenUcCount, &cur, cur - 1U, false,
                                            __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
        }
    }
}

void Tb376fcDpAudio2Device::free() {
    fRt           = nullptr;
    fEngineStatus = nullptr;
    OSSafeReleaseNULL(fPcmMem);
    if (fStateLock) {
        IOLockFree(fStateLock);
        fStateLock = nullptr;
    }
    IOAudio2Device::free();
}

void Tb376fcDpAudio2Device::publishControlsLocked() {
    OSArray *ctrls        = OSArray::withCapacity(2U);
    OSDictionary *vol     = OSDictionary::withCapacity(12U);
    OSDictionary *mute    = OSDictionary::withCapacity(9U);
    OSArray *rangeMap     = OSArray::withCapacity(1U);
    OSDictionary *range0  = OSDictionary::withCapacity(4U);

    if (ctrls && vol && mute && rangeMap && range0) {
        dpAudSetDictU32(range0, "start int value", 0U);
        dpAudSetDictU64(range0, "start db value", TB376FC_DP_AUD_VOL_MIN_DB_Q32_32);
        dpAudSetDictU32(range0, "integer steps", 100U);
        dpAudSetDictU64(range0, "db per step", TB376FC_DP_AUD_VOL_STEP_DB_Q32_32);
        rangeMap->setObject(range0);

        dpAudSetDictU32(vol, "control ID", 1U);
        dpAudSetDictU32(vol, "base class", 0x6c65766cU); // 'levl'
        dpAudSetDictU32(vol, "class", 0x766c6d65U);      // 'vlme'
        dpAudSetDictU32(vol, "scope", 0x6f757470U);      // 'outp'
        dpAudSetDictU32(vol, "element", 0U);
        vol->setObject("read only", kOSBooleanFalse);
        dpAudSetDictU32(vol, "variant", 0U);
        dpAudSetDictStr(vol, "name", "Volume");
        dpAudSetDictU32(vol, "minimum value", 0U);
        dpAudSetDictU32(vol, "maximum value", 100U);
        dpAudSetDictU32(vol, "value", fVolumePct);
        dpAudSetDictU32(vol, "transfer function", 0U);
        vol->setObject("range map", rangeMap);

        dpAudSetDictU32(mute, "control ID", 2U);
        dpAudSetDictU32(mute, "base class", 0x746f676cU); // 'togl'
        dpAudSetDictU32(mute, "class", 0x6d757465U);      // 'mute'
        dpAudSetDictU32(mute, "scope", 0x6f757470U);      // 'outp'
        dpAudSetDictU32(mute, "element", 0U);
        mute->setObject("read only", kOSBooleanFalse);
        dpAudSetDictU32(mute, "variant", 0U);
        dpAudSetDictStr(mute, "name", "Mute");
        mute->setObject("value", fUserMuted ? kOSBooleanTrue : kOSBooleanFalse);

        ctrls->setObject(vol);
        ctrls->setObject(mute);
        setProperty("controls", ctrls);
    }

    OSSafeReleaseNULL(range0);
    OSSafeReleaseNULL(rangeMap);
    OSSafeReleaseNULL(mute);
    OSSafeReleaseNULL(vol);
    OSSafeReleaseNULL(ctrls);
}

void Tb376fcDpAudio2Device::publishAudioPropertiesLocked() {
    // PropSet 0 (R2-full, default): Apple-native 'thun'/'hdmi' + IOAV UI/legacy UID -> Device_Thunderbolt_Aspen ('ptbo' + HardwareVolumeControl).
    // PropSet 1 (tb376fc-dp-aud-propset=1 or ladder fallback): minimal 'hdmi'/'hdmi' -> Device_HDMI_Aspen ('phdm'/HDMIOutput).
    const uint32_t propSet = fPropSet;
    Tb376fcDpAudPropPolicy pol;
    tb376fc_dp_audio_get_prop_policy(propSet, &pol);

    setProperty("IOAudio2", kOSBooleanTrue);
    setProperty("device name", fDevName);
    setProperty("device manufacturer", "Apple Inc.");
    setProperty("device UID", "DisplayPort");
    setProperty("model UID", "DisplayPort");
    setProperty("transport type", static_cast<uint64_t>(pol.transportType), 32U);
    setProperty("is private", kOSBooleanFalse);
    setProperty("allows auto route", static_cast<uint64_t>(pol.allowsAutoRoute), 32U);
    if (pol.publishUiSupported) {
        setProperty("IOAVAudioDriverUserInterfaceSupported", kOSBooleanTrue);
    }
    setProperty("clock domain", static_cast<uint64_t>(TB376FC_DP_AUD_CLOCK_DOMAIN), 32U);
    setProperty("sample rate", TB376FC_DP_AUD_RATE_48K_Q32_32, 64U);
    setProperty("io buffer frame size", static_cast<uint64_t>(TB376FC_DP_AUD_IO_RING_FRAMES), 32U);
    setProperty("output safety offset", static_cast<uint64_t>(TB376FC_DP_AUD_OUTPUT_SAFETY_OFFSET), 32U);
    setProperty("output latency", static_cast<uint64_t>(TB376FC_DP_AUD_OUTPUT_LATENCY), 32U);

    // Stock 24A446 IOAVAudioDriver (0xfffffe0009f2a4a0 -> 0xfffffe0009f2d148) & CoreAudio HALS_IOA2UCDevice
    // (0x22961f6d4): stereo [kAudioChannelLabel_Left (1), kAudioChannelLabel_Right (2)] as OSArray of OSNumber(32).
    OSArray *chLayout = OSArray::withCapacity(pol.outputChCount);
    OSNumber *chLeft  = OSNumber::withNumber(static_cast<unsigned long long>(pol.outputChLabels[0]), 32U);
    OSNumber *chRight = OSNumber::withNumber(static_cast<unsigned long long>(pol.outputChLabels[1]), 32U);
    if (chLayout && chLeft && chRight) {
        chLayout->setObject(chLeft);
        chLayout->setObject(chRight);
        setProperty("output channel layout", chLayout);
    }
    OSSafeReleaseNULL(chRight);
    OSSafeReleaseNULL(chLeft);
    OSSafeReleaseNULL(chLayout);

    if (pol.publishLegacyUidList) {
        OSArray *legacyUids = OSArray::withCapacity(1U);
        OSString *uidStr    = OSString::withCString("DisplayPort");
        if (legacyUids && uidStr) {
            legacyUids->setObject(uidStr);
            setProperty("legacy UID list", legacyUids);
        }
        OSSafeReleaseNULL(uidStr);
        OSSafeReleaseNULL(legacyUids);
    }

    const uint32_t curBpc = fStreamIsS16 ? 16U : 32U;
    const uint32_t curBpf = fStreamIsS16 ? 4U : TB376FC_DP_AUD_FRAME_BYTES_S32;

    OSDictionary *curFmt    = OSDictionary::withCapacity(9U);
    OSDictionary *availS32  = dpAudMakeAvailFmt(32U, TB376FC_DP_AUD_FRAME_BYTES_S32);
    OSArray *availFmts      = OSArray::withCapacity(1U);
    OSDictionary *stream    = OSDictionary::withCapacity(7U);
    OSArray *streams        = OSArray::withCapacity(1U);

    if (curFmt && availS32 && availFmts && stream && streams) {
        dpAudSetDictU64(curFmt, "sample rate", TB376FC_DP_AUD_RATE_48K_Q32_32);
        dpAudSetDictU32(curFmt, "format ID", 0x6c70636dU);
        dpAudSetDictU32(curFmt, "format flags", 0x0000000cU);
        dpAudSetDictU32(curFmt, "bytes per packet", curBpf);
        dpAudSetDictU32(curFmt, "frames per packet", 1U);
        dpAudSetDictU32(curFmt, "bytes per frame", curBpf);
        dpAudSetDictU32(curFmt, "channels per frame", TB376FC_DP_AUD_CHANNELS);
        dpAudSetDictU32(curFmt, "bits per channel", curBpc);

        availFmts->setObject(availS32);

        dpAudSetDictU32(stream, "stream ID", 1U);
        dpAudSetDictU32(stream, "starting channel", 1U);
        dpAudSetDictU32(stream, "terminal type", pol.terminalType);
        stream->setObject("current format", curFmt);
        stream->setObject("available formats", availFmts);
        streams->setObject(stream);
        setProperty("output streams", streams);
    }

    OSSafeReleaseNULL(streams);
    OSSafeReleaseNULL(stream);
    OSSafeReleaseNULL(availFmts);
    OSSafeReleaseNULL(availS32);
    OSSafeReleaseNULL(curFmt);

    publishControlsLocked();
}

IOReturn Tb376fcDpAudio2Device::setProperties(OSObject *properties) {
    OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
    if (dict) {
        bool changed = false;
        IOLockLock(fStateLock);
        auto applyCtrl = [&](OSDictionary *cd) {
            if (!cd) return;
            OSNumber *cidN = OSDynamicCast(OSNumber, cd->getObject("control ID"));
            if (!cidN) return;
            const uint32_t cid = cidN->unsigned32BitValue();
            OSObject *valObj = cd->getObject("value");
            if (cid == 1U) {
                if (OSNumber *vn = OSDynamicCast(OSNumber, valObj)) {
                    const uint32_t v = vn->unsigned32BitValue();
                    fVolumePct = (v > 100U) ? 100U : v;
                    changed = true;
                }
            } else if (cid == 2U) {
                if (OSBoolean *vb = OSDynamicCast(OSBoolean, valObj)) {
                    fUserMuted = vb->getValue();
                    changed = true;
                } else if (OSNumber *vn = OSDynamicCast(OSNumber, valObj)) {
                    fUserMuted = (vn->unsigned32BitValue() != 0U);
                    changed = true;
                }
            }
        };
        if (OSNumber *vn = OSDynamicCast(OSNumber, dict->getObject("volume"))) {
            const uint32_t v = vn->unsigned32BitValue();
            fVolumePct = (v > 100U) ? 100U : v;
            changed = true;
        }
        if (OSBoolean *mb = OSDynamicCast(OSBoolean, dict->getObject("mute"))) {
            fUserMuted = mb->getValue();
            changed = true;
        } else if (OSNumber *mn = OSDynamicCast(OSNumber, dict->getObject("mute"))) {
            fUserMuted = (mn->unsigned32BitValue() != 0U);
            changed = true;
        }
        applyCtrl(dict);
        if (OSArray *arr = OSDynamicCast(OSArray, dict->getObject("controls"))) {
            const unsigned int n = arr->getCount();
            for (unsigned int i = 0U; i < n; ++i) {
                applyCtrl(OSDynamicCast(OSDictionary, arr->getObject(i)));
            }
        }
        if (changed) {
            publishControlsLocked();
            if (fRt && fRt->stateLock) {
                IOLockLock(fRt->stateLock);
                fRt->volPct    = fVolumePct;
                fRt->userMuted = fUserMuted;
                IOLockUnlock(fRt->stateLock);
            }
        }
        IOLockUnlock(fStateLock);
        if (changed) {
            return kIOReturnSuccess;
        }
    }
    return IOAudio2Device::setProperties(properties);
}

bool Tb376fcDpAudio2Device::start(IOService *provider) {
    __atomic_store_n(&fStartFailStage, 0U, __ATOMIC_RELEASE);
    IOLockLock(fStateLock);
    if (!fPcmMem) {
        fPcmMem = IOBufferMemoryDescriptor::withOptions(
            static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryKernelUserShared),
            TB376FC_DP_AUD_IO_RING_BYTES,
            4096U);
        if (!fPcmMem || !fPcmMem->getBytesNoCopy()) {
            OSSafeReleaseNULL(fPcmMem);
            __atomic_store_n(&fStartFailStage, 10U, __ATOMIC_RELEASE);
            IOLockUnlock(fStateLock);
            return false;
        }
        dpAudZeroMem(fPcmMem->getBytesNoCopy(), TB376FC_DP_AUD_IO_RING_BYTES);
    }
    publishAudioPropertiesLocked();
    const uint32_t propSet = fPropSet;
    IOLockUnlock(fStateLock);

    if (!IOAudio2Device::start(provider)) {
        IOLockLock(fStateLock);
        OSSafeReleaseNULL(fPcmMem);
        __atomic_store_n(&fStartFailStage, 11U, __ATOMIC_RELEASE);
        IOLockUnlock(fStateLock);
        return false;
    }

    void *statusRaw = this->_ioa2GetEngineStatus_0489d();
    IOLockLock(fStateLock);
    fEngineStatus = static_cast<volatile DpIoAudio2EngineStatus *>(statusRaw);
    if (fEngineStatus) {
        dpAudResetZeroTs(fEngineStatus, mach_absolute_time(), fTimestampSeed);
    }
    uint8_t bpsSnap = 24U;
    if (fRt && fRt->stateLock) {
        IOLockLock(fRt->stateLock);
        fRt->pcmRingVa    = fPcmMem ? static_cast<uint8_t *>(fPcmMem->getBytesNoCopy()) : nullptr;
        fRt->engineStatus = fEngineStatus;
        fRt->volPct       = fVolumePct;
        fRt->userMuted    = fUserMuted;
        fRt->streamIsS16  = fStreamIsS16;
        bpsSnap           = fRt->bps;
        IOLockUnlock(fRt->stateLock);
    }
    IOLockUnlock(fStateLock);

    IOLog("[tb376fc-dp-aud] dev start uid=DisplayPort name=%s buf=%u bps=%u ps=%u\n",
          fDevName,
          static_cast<unsigned>(TB376FC_DP_AUD_IO_RING_FRAMES),
          static_cast<unsigned>(bpsSnap),
          static_cast<unsigned>(propSet));
    return true;
}

void Tb376fcDpAudio2Device::stop(IOService *provider) {
    (void)stopIOEngine();
    IOLockLock(fStateLock);
    if (fRt && fRt->stateLock) {
        IOLockLock(fRt->stateLock);
        fRt->engineWanted = false;
        fRt->pcmRingVa    = nullptr;
        fRt->engineStatus = nullptr;
        IOLockUnlock(fRt->stateLock);
        dpAudWakeWorker(fRt);
    }
    fEngineStatus = nullptr;
    IOLockUnlock(fStateLock);
    IOAudio2Device::stop(provider);
}

IOReturn Tb376fcDpAudio2Device::newUserClient(
    task_t owningTask,
    void *securityID,
    UInt32 type,
    OSDictionary *properties,
    IOUserClient **handler) {
    const IOReturn rc = IOAudio2Device::newUserClient(owningTask, securityID, type, properties, handler);
    const int rawPid  = owningTask ? task_pid(owningTask) : proc_selfpid();
    const uint32_t pidU32 = (rawPid > 0) ? static_cast<uint32_t>(rawPid) : 0U;
    char procBuf[16];
    dpAudZeroMem(procBuf, sizeof(procBuf));
    if (rawPid > 0) {
        proc_name(rawPid, procBuf, static_cast<int>(sizeof(procBuf)));
        procBuf[sizeof(procBuf) - 1U] = '\0';
    }
    const uint32_t nameTag = tb376fc_dp_audio_pack_name_tag(procBuf);

    uint32_t ucIdx       = 0U;
    uint32_t propSet     = fPropSet;
    bool logRestart      = false;
    uint32_t prevPid     = 0U;
    XnuDpAudioRt *wakeRt = nullptr;

    IOLockLock(fStateLock);
    ucIdx = ++fUserClientLogs;
    if (fRt && fRt->stateLock) {
        IOLockLock(fRt->stateLock);
        propSet = fRt->activePropSet;
        if (rc == kIOReturnSuccess) {
            fRt->ucSeenCount += 1U;
            if (fRt->firstUcTicks == 0ULL) {
                fRt->firstUcTicks = mach_absolute_time();
                fRt->firstUcPid   = pidU32;
                dpAudCopyProcName16(fRt->firstUcName, procBuf);
            } else if (!fRt->restartDetected &&
                       tb376fc_dp_audio_is_client_restart(fRt->firstUcPid, fRt->firstUcName, pidU32, procBuf)) {
                fRt->restartDetected = true;
                logRestart           = true;
                prevPid              = fRt->firstUcPid;
            }
            wakeRt = fRt;
        }
        IOLockUnlock(fRt->stateLock);
        if (wakeRt) {
            dpAudWakeWorker(wakeRt);
        }
    }
    IOLockUnlock(fStateLock);

    const uint32_t a2 = ((static_cast<uint32_t>(type) & 0x0fU) << 28U) |
                        ((propSet & 0x0fU) << 24U) |
                        (pidU32 & 0x00ffffffU);
    tb376fc_dp_altmode_trace_dp_audio(
        TB376FC_DP_AUD_TRACE_USER_CLIENT, static_cast<int>(rc), a2, nameTag, (rc != kIOReturnSuccess));
    IOLog("[tb376fc-dp-aud] newUserClient #%u t=%u rc=0x%x pid=%d p=%s ps=%u\n",
          static_cast<unsigned>(ucIdx),
          static_cast<unsigned>(type),
          static_cast<unsigned>(rc),
          rawPid,
          procBuf[0] ? procBuf : "?",
          static_cast<unsigned>(propSet));

    if (logRestart) {
        tb376fc_dp_altmode_trace_dp_audio(
            TB376FC_DP_AUD_TRACE_RESTART, TB376FC_DP_OK, prevPid, pidU32, true);
        IOLog("[tb376fc-dp-aud] RESTART proc=%s pid %u->%u (ladder aborted)\n",
              procBuf[0] ? procBuf : "?",
              static_cast<unsigned>(prevPid),
              static_cast<unsigned>(pidU32));
    }
    return rc;
}

IOReturn Tb376fcDpAudio2Device::startIOEngine() {
    IOLockLock(fStateLock);
    XnuDpAudioRt *rt   = fRt;
    const uint32_t vol = fVolumePct;
    const bool mut     = fUserMuted;
    const bool isS16   = fStreamIsS16;
    uint64_t seed      = 0ULL;
    uint64_t t0        = 0ULL;
    if (rt && rt->stateLock) {
        IOLockLock(rt->stateLock);
        if (fPcmMem && fPcmMem->getBytesNoCopy()) {
            dpAudZeroMem(fPcmMem->getBytesNoCopy(), TB376FC_DP_AUD_IO_RING_BYTES);
        }
        if (rt->engineSeed > fTimestampSeed) {
            fTimestampSeed = rt->engineSeed;
        }
        fTimestampSeed += 1ULL;
        seed = fTimestampSeed;
        t0   = mach_absolute_time();
        if (fEngineStatus) {
            dpAudResetZeroTs(fEngineStatus, t0, seed);
        }
        fEngineStarted        = true;
        rt->engineSeed        = seed;
        rt->engineAnchorTicks = t0;
        rt->hwReadCursor      = 0ULL;
        rt->volPct            = vol;
        rt->userMuted         = mut;
        rt->streamIsS16       = isS16;
        rt->engineWanted      = true;
        IOLockUnlock(rt->stateLock);
        dpAudWakeWorker(rt);
    } else {
        if (fPcmMem && fPcmMem->getBytesNoCopy()) {
            dpAudZeroMem(fPcmMem->getBytesNoCopy(), TB376FC_DP_AUD_IO_RING_BYTES);
        }
        fTimestampSeed += 1ULL;
        seed = fTimestampSeed;
        t0   = mach_absolute_time();
        if (fEngineStatus) {
            dpAudResetZeroTs(fEngineStatus, t0, seed);
        }
        fEngineStarted = true;
    }
    IOLockUnlock(fStateLock);

    const IOReturn rc = IOAudio2Device::startIOEngine();
    tb376fc_dp_altmode_trace_dp_audio(
        TB376FC_DP_AUD_TRACE_START_IO,
        static_cast<int>(rc),
        static_cast<uint32_t>(seed & 0xffffffffULL),
        (vol << 8U) | (mut ? 1U : 0U) | (isS16 ? 2U : 0U),
        false);
    IOLog("[tb376fc-dp-aud] startIO rc=0x%x seed=%llu vol=%u mut=%u s16=%u\n",
          static_cast<unsigned>(rc),
          static_cast<unsigned long long>(seed),
          static_cast<unsigned>(vol),
          mut ? 1U : 0U,
          isS16 ? 1U : 0U);
    return rc;
}

IOReturn Tb376fcDpAudio2Device::stopIOEngine() {
    IOLockLock(fStateLock);
    const bool wasStarted = fEngineStarted;
    fEngineStarted = false;
    XnuDpAudioRt *rt = fRt;
    uint64_t nz = 0ULL;
    uint32_t sub = 0U;
    if (rt && rt->stateLock) {
        IOLockLock(rt->stateLock);
        rt->engineWanted = false;
        nz  = rt->nonZeroFrames;
        sub = rt->spf.submittedBuffers;
        IOLockUnlock(rt->stateLock);
        dpAudWakeWorker(rt);
    }
    IOLockUnlock(fStateLock);

    const IOReturn rc = IOAudio2Device::stopIOEngine();
    if (wasStarted) {
        tb376fc_dp_altmode_trace_dp_audio(
            TB376FC_DP_AUD_TRACE_STOP_IO,
            static_cast<int>(rc),
            static_cast<uint32_t>(nz & 0xffffffffULL),
            sub,
            false);
        IOLog("[tb376fc-dp-aud] stopIO rc=0x%x nz_frm=%llu\n",
              static_cast<unsigned>(rc), static_cast<unsigned long long>(nz));
    }
    return rc;
}

IOReturn Tb376fcDpAudio2Device::setControlValue(UInt32 controlID, UInt32 value, UInt32 *outValue) {
    uint32_t propSet = 0U;
    if (controlID != 1U && controlID != 2U) {
        if (noteCallbackTrace(2U, kIOReturnBadArgument, false, &propSet)) {
            tb376fc_dp_altmode_trace_dp_audio(
                TB376FC_DP_AUD_TRACE_SET_CTRL, static_cast<int>(kIOReturnBadArgument),
                (propSet << 16U) | (static_cast<uint32_t>(controlID) & 0xffffU), value, true);
        }
        return kIOReturnBadArgument;
    }
    IOLockLock(fStateLock);
    if (controlID == 1U) {
        const uint32_t v = (value > 100U) ? 100U : value;
        fVolumePct = v;
        if (outValue) *outValue = v;
    } else {
        const uint32_t m = (value != 0U) ? 1U : 0U;
        fUserMuted = (m != 0U);
        if (outValue) *outValue = m;
    }
    publishControlsLocked();
    if (fRt && fRt->stateLock) {
        IOLockLock(fRt->stateLock);
        fRt->volPct    = fVolumePct;
        fRt->userMuted = fUserMuted;
        IOLockUnlock(fRt->stateLock);
    }
    const uint32_t logIdx = ++fSetCtrlLogs;
    const uint32_t vol = fVolumePct;
    const bool mut     = fUserMuted;
    IOLockUnlock(fStateLock);

    if (noteCallbackTrace(2U, kIOReturnSuccess, false, &propSet)) {
        tb376fc_dp_altmode_trace_dp_audio(
            TB376FC_DP_AUD_TRACE_SET_CTRL, TB376FC_DP_OK,
            (propSet << 16U) | (static_cast<uint32_t>(controlID) & 0xffffU),
            (controlID == 1U) ? vol : (mut ? 1U : 0U), false);
    }
    if (logIdx <= 16U || (logIdx & 7U) == 0U) {
        IOLog("[tb376fc-dp-aud] setCtrl #%u id=%u vol=%u mut=%u\n",
              static_cast<unsigned>(logIdx),
              static_cast<unsigned>(controlID),
              static_cast<unsigned>(vol),
              mut ? 1U : 0U);
    }
    return kIOReturnSuccess;
}

IOReturn Tb376fcDpAudio2Device::_ioa2SetNominalSampleRate_02615(const void *rateData, size_t rateSize) {
    uint32_t propSet = 0U;
    if (!rateData || rateSize < 8U) {
        if (noteCallbackTrace(4U, kIOReturnBadArgument, false, &propSet)) {
            tb376fc_dp_altmode_trace_dp_audio(
                TB376FC_DP_AUD_TRACE_SET_RATE, static_cast<int>(kIOReturnBadArgument),
                propSet, static_cast<uint32_t>(rateSize), true);
        }
        return kIOReturnBadArgument;
    }
    const uint64_t rawRate = dpAudRdLe64(rateData);
    const IOReturn rc      = dpAudIsRate48k(rawRate) ? kIOReturnSuccess : kIOReturnUnsupported;
    if (noteCallbackTrace(4U, rc, false, &propSet)) {
        tb376fc_dp_altmode_trace_dp_audio(
            TB376FC_DP_AUD_TRACE_SET_RATE, static_cast<int>(rc),
            static_cast<uint32_t>(rawRate >> 32U),
            static_cast<uint32_t>(rawRate & 0xffffffffULL),
            (rc != kIOReturnSuccess));
    }
    return rc;
}

IOReturn Tb376fcDpAudio2Device::_ioa2SetStreamCurrentFormat_0179e(
    UInt32 streamID,
    const void *fmtData,
    size_t fmtSize) {
    uint32_t propSet = 0U;
    if (streamID != 1U || !fmtData || fmtSize < 36U) {
        if (noteCallbackTrace(3U, kIOReturnBadArgument, false, &propSet)) {
            tb376fc_dp_altmode_trace_dp_audio(
                TB376FC_DP_AUD_TRACE_SET_FMT, static_cast<int>(kIOReturnBadArgument),
                (propSet << 16U) | (static_cast<uint32_t>(streamID) & 0xffffU),
                static_cast<uint32_t>(fmtSize), true);
        }
        return kIOReturnBadArgument;
    }
    const uint8_t *b    = static_cast<const uint8_t *>(fmtData);
    const uint64_t rate = dpAudRdLe64(b + 0U);
    const uint32_t fid  = dpAudRdLe32(b + 8U);
    const uint32_t bpf  = dpAudRdLe32(b + 24U);
    const uint32_t ch   = dpAudRdLe32(b + 28U);
    const uint32_t bpc  = dpAudRdLe32(b + 32U);
    const uint32_t a2   = ((static_cast<uint32_t>(streamID) & 0xffU) << 16U) |
                          ((ch & 0xffU) << 8U) | (bpc & 0xffU);
    if ((rate != 0ULL && !dpAudIsRate48k(rate)) || fid != 0x6c70636dU || ch != TB376FC_DP_AUD_CHANNELS) {
        if (noteCallbackTrace(3U, kIOReturnUnsupported, false, &propSet)) {
            tb376fc_dp_altmode_trace_dp_audio(
                TB376FC_DP_AUD_TRACE_SET_FMT, static_cast<int>(kIOReturnUnsupported), a2, fid, true);
        }
        return kIOReturnUnsupported;
    }
    const bool wantS16 = (bpc == 16U && bpf == 4U);
    const bool wantS32 = (bpc == 32U && bpf == TB376FC_DP_AUD_FRAME_BYTES_S32);
    if (!wantS16 && !wantS32) {
        if (noteCallbackTrace(3U, kIOReturnUnsupported, false, &propSet)) {
            tb376fc_dp_altmode_trace_dp_audio(
                TB376FC_DP_AUD_TRACE_SET_FMT, static_cast<int>(kIOReturnUnsupported), a2, bpf, true);
        }
        return kIOReturnUnsupported;
    }
    IOLockLock(fStateLock);
    fStreamIsS16 = wantS16;
    if (fRt && fRt->stateLock) {
        IOLockLock(fRt->stateLock);
        fRt->streamIsS16 = wantS16;
        IOLockUnlock(fRt->stateLock);
    }
    IOLockUnlock(fStateLock);
    if (noteCallbackTrace(3U, kIOReturnSuccess, false, &propSet)) {
        tb376fc_dp_altmode_trace_dp_audio(
            TB376FC_DP_AUD_TRACE_SET_FMT, TB376FC_DP_OK, a2, fid, false);
    }
    return kIOReturnSuccess;
}

IOReturn Tb376fcDpAudio2Device::setStreamActive(UInt32 streamID, UInt32 active) {
    uint32_t propSet = 0U;
    if (streamID != 1U) {
        if (noteCallbackTrace(1U, kIOReturnBadArgument, false, &propSet)) {
            tb376fc_dp_altmode_trace_dp_audio(
                TB376FC_DP_AUD_TRACE_STREAM_ACT, static_cast<int>(kIOReturnBadArgument),
                (propSet << 16U) | (static_cast<uint32_t>(streamID) & 0xffffU), active, true);
        }
        return kIOReturnBadArgument;
    }
    IOLockLock(fStateLock);
    fStreamActive = (active != 0U);
    IOLockUnlock(fStateLock);
    if (noteCallbackTrace(1U, kIOReturnSuccess, false, &propSet)) {
        tb376fc_dp_altmode_trace_dp_audio(
            TB376FC_DP_AUD_TRACE_STREAM_ACT, TB376FC_DP_OK,
            (propSet << 16U) | (static_cast<uint32_t>(streamID) & 0xffffU), active, false);
    }
    return kIOReturnSuccess;
}

IOReturn Tb376fcDpAudio2Device::_ioa2ClientMemoryForStream_0c914(
    UInt32 streamID,
    IOOptionBits *options,
    IOMemoryDescriptor **memory) {
    uint32_t propSet = 0U;
    if (!memory) {
        if (noteCallbackTrace(0U, kIOReturnBadArgument, false, &propSet)) {
            tb376fc_dp_altmode_trace_dp_audio(
                TB376FC_DP_AUD_TRACE_MAP_STREAM, static_cast<int>(kIOReturnBadArgument),
                (propSet << 16U) | (static_cast<uint32_t>(streamID) & 0xffffU), 0U, true);
        }
        return kIOReturnBadArgument;
    }
    IOLockLock(fStateLock);
    if (streamID == 1U && fPcmMem != nullptr) {
        if (options) *options = 0U;
        fPcmMem->retain();
        *memory = fPcmMem;
        const uint32_t n = ++fMapStreamLogs;
        IOLockUnlock(fStateLock);
        if (noteCallbackTrace(0U, kIOReturnSuccess, true, &propSet)) {
            tb376fc_dp_altmode_trace_dp_audio(
                TB376FC_DP_AUD_TRACE_MAP_STREAM, TB376FC_DP_OK,
                (propSet << 16U) | (static_cast<uint32_t>(streamID) & 0xffffU),
                TB376FC_DP_AUD_IO_RING_BYTES, false);
        }
        if (n <= 4U) {
            IOLog("[tb376fc-dp-aud] mapStream #%u id=%u bytes=%u ps=%u\n",
                  static_cast<unsigned>(n),
                  static_cast<unsigned>(streamID),
                  static_cast<unsigned>(TB376FC_DP_AUD_IO_RING_BYTES),
                  static_cast<unsigned>(propSet));
        }
        return kIOReturnSuccess;
    }
    IOLockUnlock(fStateLock);
    if (noteCallbackTrace(0U, kIOReturnNotFound, false, &propSet)) {
        tb376fc_dp_altmode_trace_dp_audio(
            TB376FC_DP_AUD_TRACE_MAP_STREAM, static_cast<int>(kIOReturnNotFound),
            (propSet << 16U) | (static_cast<uint32_t>(streamID) & 0xffffU), 0U, true);
    }
    return kIOReturnNotFound;
}

namespace {

bool dpAudEnsureDmaMapped(XnuDpAudioRt *rt) {
    if (!rt) {
        return false;
    }
    if (rt->dmaDesc && rt->dmaVa && rt->dmaIova32 != 0U) {
        return true;
    }
    if (!rt->dmaDesc) {
        // Exact allocContig36 parity with live-proven Speaker & Mic drivers:
        // SM8735P free DRAM is 36-bit high RAM (0x8_8000_0000..0x9_f411_0000); LPASS SMMU CB11 maps to 32-bit IOVA!
        const IOOptionBits opts =
            static_cast<IOOptionBits>(kIODirectionInOut) |
            static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous);
        IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
            kernel_task, opts, TB376FC_DP_AUD_DMA_TOTAL_BYTES, TB376FC_DP_AUD_DMA_PHYS_MASK36);
        if (!desc) {
            if (!rt->dmaFailLogged) {
                rt->dmaFailLogged = true;
                tb376fc_dp_altmode_trace_dp_audio(
                    TB376FC_DP_AUD_TRACE_DMA, TB376FC_DP_ERR_NOMEM, 1U, TB376FC_DP_AUD_DMA_TOTAL_BYTES, true);
                IOLog("[tb376fc-dp-aud] err: 36-bit contig DMA alloc failed (%u B)\n",
                      static_cast<unsigned>(TB376FC_DP_AUD_DMA_TOTAL_BYTES));
            }
            return false;
        }
        const IOReturn prepRc = desc->prepare();
        if (prepRc != kIOReturnSuccess) {
            desc->release();
            if (!rt->dmaFailLogged) {
                rt->dmaFailLogged = true;
                tb376fc_dp_altmode_trace_dp_audio(
                    TB376FC_DP_AUD_TRACE_DMA, TB376FC_DP_ERR_STATE, 2U, static_cast<uint32_t>(prepRc), true);
                IOLog("[tb376fc-dp-aud] err: DMA prepare rc=0x%x\n", static_cast<unsigned>(prepRc));
            }
            return false;
        }
        IOByteCount segLen = 0U;
        const addr64_t phys = desc->getPhysicalSegment(0U, &segLen, kIOMemoryMapperNone);
        uint8_t *va = static_cast<uint8_t *>(desc->getBytesNoCopy());
        if (!va || phys == 0ULL || segLen < TB376FC_DP_AUD_DMA_TOTAL_BYTES ||
            tb376fc_dp_is_forbidden_pa(static_cast<uint64_t>(phys), TB376FC_DP_AUD_DMA_TOTAL_BYTES, true)) {
            (void)desc->complete();
            desc->release();
            if (!rt->dmaFailLogged) {
                rt->dmaFailLogged = true;
                tb376fc_dp_altmode_trace_dp_audio(
                    TB376FC_DP_AUD_TRACE_DMA, TB376FC_DP_ERR_FORBIDDEN_PA, 3U,
                    static_cast<uint32_t>(static_cast<uint64_t>(phys) >> 12U), true);
                IOLog("[tb376fc-dp-aud] err: bad DMA phys=0x%llx len=%llu\n",
                      static_cast<unsigned long long>(phys), static_cast<unsigned long long>(segLen));
            }
            return false;
        }
        dpAudZeroMem(va, TB376FC_DP_AUD_DMA_TOTAL_BYTES);
        dpAudCleanCacheRange(va, TB376FC_DP_AUD_DMA_TOTAL_BYTES);
        rt->dmaDesc = desc;
        rt->dmaVa   = va;
        rt->dmaPa   = static_cast<uint64_t>(phys);
    }
    if (rt->dmaIova32 == 0U && tb376fc_audio_mux_is_ready()) {
        uint32_t iova = 0U;
        const int mapRc = tb376fc_audio_lpass_smmu_map_dma(rt->dmaPa, TB376FC_DP_AUD_DMA_TOTAL_BYTES, &iova);
        if (mapRc == 0 && iova != 0U) {
            rt->dmaIova32 = iova;
            rt->spf.dmaIova32 = iova;
            rt->spf.dmaBytes  = TB376FC_DP_AUD_DMA_TOTAL_BYTES;
            if (!rt->dmaOkLogged) {
                rt->dmaOkLogged = true;
                tb376fc_dp_altmode_trace_dp_audio(
                    TB376FC_DP_AUD_TRACE_DMA, TB376FC_DP_OK,
                    static_cast<uint32_t>(rt->dmaPa >> 12U), iova, true);
                IOLog("[tb376fc-dp-aud] dma mapped pa=0x%llx iova=0x%x\n",
                      static_cast<unsigned long long>(rt->dmaPa), static_cast<unsigned>(iova));
            }
        } else if (!rt->dmaFailLogged) {
            rt->dmaFailLogged = true;
            tb376fc_dp_altmode_trace_dp_audio(
                TB376FC_DP_AUD_TRACE_DMA, mapRc, 4U, static_cast<uint32_t>(rt->dmaPa >> 12U), true);
            IOLog("[tb376fc-dp-aud] err: smmu map rc=%d pa=0x%llx\n",
                  mapRc, static_cast<unsigned long long>(rt->dmaPa));
        }
    }
    return (rt->dmaIova32 != 0U);
}

void dpAudPublishLadderReplacement(XnuDpAudioRt *rt, uint32_t targetPs, uint32_t waitMs) {
    if (!rt || !rt->stateLock) {
        return;
    }
    IOService *prov = nullptr;
    IOLockLock(rt->stateLock);
    if (rt->stopping || rt->suspended || rt->dev != nullptr) {
        IOLockUnlock(rt->stateLock);
        return;
    }
    prov = rt->provider;
    if (prov) {
        prov->retain();
    }
    IOLockUnlock(rt->stateLock);
    if (!prov) {
        return;
    }

    // Guard 4: republish with EXACT same "DisplayPort" UID & Speaker-parity properties (propSet=1)
    Tb376fcDpAudio2Device *newDev = new Tb376fcDpAudio2Device;
    if (!newDev || !newDev->init()) {
        const uint32_t st = newDev ? 2U : 1U;
        tb376fc_dp_altmode_trace_dp_audio(
            TB376FC_DP_AUD_TRACE_LADDER, TB376FC_DP_ERR_NOMEM,
            (targetPs << 16U) | (TB376FC_DP_AUD_LADDER_PHASE_FAILED << 8U) | st, 0U, true);
        IOLog("[tb376fc-dp-aud] ladder fail st=%u sub=0\n", static_cast<unsigned>(st));
        OSSafeReleaseNULL(newDev);
        prov->release();
        return;
    }
    newDev->bindRuntime(rt, rt->deviceName, targetPs);
    newDev->setName("Tb376fcDpAudio2Device");
    const bool attached = newDev->attach(prov);
    const bool started  = attached ? newDev->start(prov) : false;
    if (!attached || !started) {
        const uint32_t st  = attached ? 4U : 3U;
        const uint32_t sub = newDev->startFailStage();
        tb376fc_dp_altmode_trace_dp_audio(
            TB376FC_DP_AUD_TRACE_LADDER, TB376FC_DP_ERR_STATE,
            (targetPs << 16U) | (TB376FC_DP_AUD_LADDER_PHASE_FAILED << 8U) | st, sub, true);
        IOLog("[tb376fc-dp-aud] ladder fail st=%u sub=%u\n",
              static_cast<unsigned>(st), static_cast<unsigned>(sub));
        newDev->detachRuntime();
        if (newDev->getProvider() == prov) {
            newDev->detach(prov);
        }
        newDev->release();
        prov->release();
        return;
    }

    bool adopted = false;
    IOLockLock(rt->stateLock);
    if (!rt->stopping && !rt->suspended && rt->dev == nullptr) {
        rt->dev                 = newDev;
        rt->activePropSet       = targetPs;
        rt->ladderPendingResume = false;
        adopted                 = true;
    } else if (!rt->stopping && rt->suspended && rt->dev == nullptr) {
        // Suspended mid-publish: defer re-publish cleanly to wake so DP audio never strands nullptr!
        rt->ladderPendingResume = true;
    }
    IOLockUnlock(rt->stateLock);

    if (!adopted) {
        newDev->detachRuntime();
        newDev->terminate(kIOServiceRequired | kIOServiceSynchronous);
        if (newDev->getProvider() == prov) {
            newDev->stop(prov);
            newDev->detach(prov);
        }
        newDev->release();
        tb376fc_dp_altmode_trace_dp_audio(
            TB376FC_DP_AUD_TRACE_LADDER, TB376FC_DP_ERR_STATE,
            (targetPs << 16U) | (TB376FC_DP_AUD_LADDER_PHASE_SKIPPED << 8U) | 3U,
            waitMs, true);
        prov->release();
        return;
    }

    tb376fc_dp_altmode_trace_dp_audio(
        TB376FC_DP_AUD_TRACE_LADDER, TB376FC_DP_OK,
        (targetPs << 16U) | (TB376FC_DP_AUD_LADDER_PHASE_REPUBLISHED << 8U) | 1U,
        waitMs, true);
    IOLog("[tb376fc-dp-aud] ladder ok ps=1 uid=DisplayPort drain=%ums\n", static_cast<unsigned>(waitMs));
    prov->release();
}

void dpAudTryFinishPendingLadder(XnuDpAudioRt *rt) {
    if (!rt || !rt->stateLock) {
        return;
    }
    Tb376fcDpAudio2Device *drainRef = nullptr;
    IOService *prov                 = nullptr;
    bool pending                    = false;
    IOLockLock(rt->stateLock);
    if (rt->stopping || rt->suspended) {
        IOLockUnlock(rt->stateLock);
        return;
    }
    pending  = rt->ladderPendingResume;
    drainRef = rt->drainingDev;
    prov     = rt->provider;
    if (drainRef) drainRef->retain();
    if (prov)     prov->retain();
    IOLockUnlock(rt->stateLock);

    if (!pending) {
        OSSafeReleaseNULL(drainRef);
        OSSafeReleaseNULL(prov);
        return;
    }
    if (drainRef) {
        if (drainRef->isOpen(nullptr) || drainRef->openUcCount() != 0U || drainRef->getClient() != nullptr) {
            drainRef->release();
            OSSafeReleaseNULL(prov);
            return; // Still waiting for user client to close; will retry on next timer tick
        }
        if (prov && drainRef->getProvider() == prov) {
            drainRef->stop(prov);
            drainRef->detach(prov);
        }
        Tb376fcDpAudio2Device *rtDrain = nullptr;
        IOLockLock(rt->stateLock);
        if (rt->drainingDev == drainRef) {
            rtDrain         = rt->drainingDev;
            rt->drainingDev = nullptr;
        }
        IOLockUnlock(rt->stateLock);
        OSSafeReleaseNULL(rtDrain);
        drainRef->release();
    }
    OSSafeReleaseNULL(prov);
    dpAudPublishLadderReplacement(rt, TB376FC_DP_AUD_PROPSET_SPEAKER_PARITY, TB376FC_DP_AUD_LADDER_UC_DRAIN_MS);
}

void dpAudRunOneShotLadder(XnuDpAudioRt *rt, uint32_t ucSeen, uint32_t elapsedMs) {
    if (!rt || !rt->stateLock) {
        return;
    }
    const uint32_t targetPs = TB376FC_DP_AUD_PROPSET_SPEAKER_PARITY;
    Tb376fcDpAudio2Device *oldDev = nullptr;
    IOService *prov               = nullptr;

    IOLockLock(rt->stateLock);
    if (rt->ladderAttempted || rt->restartDetected || rt->stopping || rt->suspended ||
        rt->mapStreamCount != 0U || rt->engineWanted ||
        (rt->diagToneEnabled && rt->diagToneFramesLeft > 0U)) {
        IOLockUnlock(rt->stateLock);
        return;
    }
    // Guard 2: latch one-shot BEFORE unpublish; never re-arms until next connect after disconnect!
    rt->ladderAttempted = true;
    oldDev = rt->dev;
    prov   = rt->provider;
    if (oldDev) oldDev->retain();
    if (prov)   prov->retain();
    IOLockUnlock(rt->stateLock);

    if (!oldDev || !prov) {
        OSSafeReleaseNULL(oldDev);
        OSSafeReleaseNULL(prov);
        return;
    }

    tb376fc_dp_altmode_trace_dp_audio(
        TB376FC_DP_AUD_TRACE_LADDER, TB376FC_DP_OK,
        (targetPs << 16U) | (TB376FC_DP_AUD_LADDER_PHASE_START << 8U) | (ucSeen & 0xffU),
        elapsedMs, true);

    // Guard 3: request clean async termination & wait up to 2000 ms for UC count == 0!
    // Never force-free if a client remains open past timeout — defer republish cleanly until closed/resumed.
    oldDev->terminate(kIOServiceRequired);

    uint32_t waitMs = 0U;
    bool drained    = false;
    bool stoppingNow = false;
    bool suspendedNow = false;
    while (waitMs < TB376FC_DP_AUD_LADDER_UC_DRAIN_MS) {
        IOLockLock(rt->stateLock);
        stoppingNow  = rt->stopping;
        suspendedNow = rt->suspended;
        IOLockUnlock(rt->stateLock);
        if (stoppingNow || suspendedNow) {
            break;
        }
        if (!oldDev->isOpen(nullptr) && oldDev->openUcCount() == 0U && oldDev->getClient() == nullptr) {
            drained = true;
            break;
        }
        IOSleep(20U);
        waitMs += 20U;
    }
    if (!stoppingNow && !suspendedNow && !drained) {
        drained = (!oldDev->isOpen(nullptr) && oldDev->openUcCount() == 0U && oldDev->getClient() == nullptr);
    }

    if (stoppingNow) {
        oldDev->release();
        prov->release();
        return;
    }

    if (!drained) {
        const bool isOpenNow  = oldDev->isOpen(nullptr);
        const uint32_t openUc = oldDev->openUcCount();
        const bool hasCli     = (oldDev->getClient() != nullptr);
        const int skipRc = suspendedNow ? TB376FC_DP_ERR_STATE : TB376FC_DP_ERR_TIMEOUT;
        const uint32_t a3 = (isOpenNow ? 1U : 0U) |
                            ((openUc & 0xffU) << 4U) |
                            (hasCli ? 0x1000U : 0U) |
                            ((waitMs & 0xffffU) << 16U);
        tb376fc_dp_altmode_trace_dp_audio(
            TB376FC_DP_AUD_TRACE_LADDER, skipRc,
            (targetPs << 16U) | (TB376FC_DP_AUD_LADDER_PHASE_SKIPPED << 8U) | (suspendedNow ? 1U : 0U),
            a3, true);
        IOLog("[tb376fc-dp-aud] ladder defer rc=%d open=%u uc=%u cli=%u ms=%u\n",
              skipRc, isOpenNow ? 1U : 0U, static_cast<unsigned>(openUc),
              hasCli ? 1U : 0U, static_cast<unsigned>(waitMs));
        // oldDev is already terminating: detach runtime & move to drainingDev so worker finishes
        // republishing once clients close (or after suspend resumes) without stranding DP audio!
        oldDev->detachRuntime();
        IOLockLock(rt->stateLock);
        rt->pcmRingVa    = nullptr;
        rt->engineStatus = nullptr;
        if (rt->dev == oldDev) {
            rt->drainingDev = rt->dev;
            rt->dev         = nullptr;
        }
        rt->ladderPendingResume = true;
        IOLockUnlock(rt->stateLock);
        oldDev->release();
        prov->release();
        return;
    }

    // All user-clients closed & detached cleanly -> detach old device & release
    oldDev->detachRuntime();
    if (oldDev->getProvider() == prov) {
        oldDev->stop(prov);
        oldDev->detach(prov);
    }
    Tb376fcDpAudio2Device *rtOldRef = nullptr;
    IOLockLock(rt->stateLock);
    rt->pcmRingVa    = nullptr;
    rt->engineStatus = nullptr;
    if (rt->dev == oldDev) {
        rtOldRef = rt->dev;
        rt->dev  = nullptr;
    }
    IOLockUnlock(rt->stateLock);
    if (rtOldRef) {
        rtOldRef->release();
    }
    oldDev->release();

    // Guard 3 settle gap: >= 500 ms before republishing the same "DisplayPort" UID
    for (uint32_t sMs = 0U; sMs < TB376FC_DP_AUD_LADDER_SETTLE_MS; sMs += 25U) {
        IOLockLock(rt->stateLock);
        const bool stopNow = rt->stopping;
        const bool suspNow = rt->suspended;
        if (!stopNow && suspNow) {
            rt->ladderPendingResume = true;
        }
        IOLockUnlock(rt->stateLock);
        if (stopNow || suspNow) {
            tb376fc_dp_altmode_trace_dp_audio(
                TB376FC_DP_AUD_TRACE_LADDER, TB376FC_DP_ERR_STATE,
                (targetPs << 16U) | (TB376FC_DP_AUD_LADDER_PHASE_SKIPPED << 8U) | 2U,
                sMs, true);
            prov->release();
            return;
        }
        IOSleep(25U);
    }

    prov->release();
    dpAudPublishLadderReplacement(rt, targetPs, waitMs);
}

void xnuDpCacheCleanCb(void *, const void *va, size_t len) {
    dpAudCleanCacheRange(va, len);
}

void dpAudWorkerThread(void *arg, wait_result_t) {
    XnuDpAudioRt *rt = static_cast<XnuDpAudioRt *>(arg);
    if (!rt || !rt->stateLock || !rt->wakeLock) {
        if (rt) {
            __atomic_store_n(&rt->threadExited, 1U, __ATOMIC_RELEASE);
        }
        thread_terminate(current_thread());
        return;
    }

    uint32_t startCompleted  = 0U;
    uint32_t nextDmaSlot     = 0U;
    uint64_t lastWrapIdx     = 0ULL;
    uint64_t activeSeed      = 0ULL;
    uint64_t anchorTicks     = 0ULL;
    uint64_t lastZtHostTime  = 0ULL;
    uint32_t startFailCount  = 0U;

    for (;;) {
        // Sample wakeToken BEFORE locking stateLock so a concurrent startIOEngine/newUserClient/
        // suspend/resume/disconnect can NEVER bump wakeToken between our state read and IOLockSleep.
        uint32_t tokSnap = 0U;
        IOLockLock(rt->wakeLock);
        tokSnap = rt->wakeToken;
        IOLockUnlock(rt->wakeLock);

        IOLockLock(rt->stateLock);
        rt->workerParked        = false;
        const bool stopping     = rt->stopping;
        const bool suspended    = rt->suspended;
        const bool wantStream   = (!stopping) && (!suspended) &&
                                  (rt->engineWanted || (rt->diagToneEnabled && rt->diagToneFramesLeft > 0U));
        uint64_t reqSeed        = rt->engineSeed;
        uint64_t reqAnc         = rt->engineAnchorTicks;
        IOLockUnlock(rt->stateLock);

        if (!wantStream) {
            if (rt->spf.state != TB376FC_DP_AUD_SPF_IDLE) {
                (void)tb376fc_dp_audio_spf_stop_and_close(&rt->spf, 120U, 500U);
                __atomic_store_n(&tb376fc_dp_audio_streaming, 0U, __ATOMIC_RELEASE);
                IOLog("[tb376fc-dp-aud] spf stopped tx=%u done=%u susp=%u stop=%u\n",
                      static_cast<unsigned>(rt->spf.submittedBuffers),
                      static_cast<unsigned>(rt->spf.completedBuffers),
                      suspended ? 1U : 0U,
                      stopping ? 1U : 0U);
            }
            if (stopping) {
                break;
            }
            bool needLadderTimer = false;
            if (!suspended) {
                uint32_t ldrMode = 0U, ucSeen = 0U, mapCnt = 0U;
                bool ldrAtt = false, rstDet = false, busy = false, curSusp = false, ldrPend = false;
                uint64_t firstUcT = 0ULL, delayT = 0ULL;
                IOLockLock(rt->stateLock);
                curSusp  = rt->suspended;
                ldrMode  = rt->ladderMode;
                ldrAtt   = rt->ladderAttempted;
                ldrPend  = rt->ladderPendingResume;
                rstDet   = rt->restartDetected;
                ucSeen   = rt->ucSeenCount;
                mapCnt   = rt->mapStreamCount;
                firstUcT = rt->firstUcTicks;
                delayT   = rt->ladderDelayTicks;
                busy     = rt->engineWanted || (rt->diagToneEnabled && rt->diagToneFramesLeft > 0U);
                IOLockUnlock(rt->stateLock);

                if (!curSusp) {
                    if (ldrPend) {
                        dpAudTryFinishPendingLadder(rt);
                        IOLockLock(rt->stateLock);
                        const bool stillPend = rt->ladderPendingResume && !rt->stopping && !rt->suspended;
                        IOLockUnlock(rt->stateLock);
                        needLadderTimer = stillPend;
                    } else {
                        const uint64_t nowT = mach_absolute_time();
                        if (tb376fc_dp_audio_should_ladder_fallback(
                                ldrMode, ldrAtt, rstDet, ucSeen, mapCnt, nowT, firstUcT, delayT, busy)) {
                            uint64_t elapsedNs = 0ULL;
                            absolutetime_to_nanoseconds(nowT - firstUcT, &elapsedNs);
                            dpAudRunOneShotLadder(rt, ucSeen, static_cast<uint32_t>(elapsedNs / 1000000ULL));
                            continue;
                        }
                        needLadderTimer = !busy && tb376fc_dp_audio_should_poll_ladder_timer(
                            curSusp, ldrMode, ldrAtt, rstDet, ucSeen, mapCnt);
                    }
                }
            }
            startFailCount = 0U;
            // Publish workerParked=true ONLY when SPF is confirmed IDLE and no stream/stop is pending,
            // so on_dp_suspend() never exits early while spf_start()/DMA/ladder is active!
            bool stillIdleToPark = false;
            IOLockLock(rt->stateLock);
            stillIdleToPark = (!rt->stopping) &&
                              (rt->suspended || (!rt->engineWanted && !(rt->diagToneEnabled && rt->diagToneFramesLeft > 0U))) &&
                              (rt->spf.state == TB376FC_DP_AUD_SPF_IDLE);
            if (stillIdleToPark) {
                rt->workerParked = true;
            }
            IOLockUnlock(rt->stateLock);
            if (!stillIdleToPark) {
                continue;
            }
            if (needLadderTimer) {
                AbsoluteTime dl = 0ULL;
                clock_interval_to_deadline(250U, kMillisecondScale, &dl);
                IOLockLock(rt->wakeLock);
                if (rt->wakeToken == tokSnap) {
                    (void)IOLockSleepDeadline(rt->wakeLock, &rt->wakeToken, dl, THREAD_UNINT);
                }
                IOLockUnlock(rt->wakeLock);
            } else {
                // True 0 Hz indefinite park during S2Idle and steady-state idle.
                IOLockLock(rt->wakeLock);
                if (rt->wakeToken == tokSnap) {
                    (void)IOLockSleep(rt->wakeLock, &rt->wakeToken, THREAD_UNINT);
                }
                IOLockUnlock(rt->wakeLock);
            }
            IOLockLock(rt->stateLock);
            rt->workerParked = false;
            IOLockUnlock(rt->stateLock);
            continue;
        }

        // Bring up ADSP SPF DisplayPort playback graph on demand
        if (rt->spf.state != TB376FC_DP_AUD_SPF_STARTED) {
            if (!tb376fc_audio_mux_is_ready() || !dpAudEnsureDmaMapped(rt)) {
                IOSleep(25U);
                continue;
            }
            const int sRc = tb376fc_dp_audio_spf_start(&rt->spf, 200U, 500U);
            if (sRc != TB376FC_DP_OK) {
                startFailCount += 1U;
                if (startFailCount <= 4U) {
                    if (startFailCount == 1U) {
                        const uint32_t failA2 =
                            (static_cast<uint32_t>(rt->spf.lastFailStep) << 24U) |
                            (rt->spf.lastRxStatus & 0x00ffffffU);
                        tb376fc_dp_altmode_trace_dp_audio(
                            TB376FC_DP_AUD_TRACE_SPF_START, sRc,
                            failA2, rt->spf.lastRxOpcode, true);
                    }
                    IOLog("[tb376fc-dp-aud] spf_start rc=%d step=%u st=0x%x op=0x%x\n",
                          sRc,
                          static_cast<unsigned>(rt->spf.lastFailStep),
                          static_cast<unsigned>(rt->spf.lastRxStatus),
                          static_cast<unsigned>(rt->spf.lastRxOpcode));
                }
                IOSleep(100U);
                continue;
            }
            // Re-read the latest engine seed/anchor after blocking spf_start so rapid restarts stay synchronized.
            IOLockLock(rt->stateLock);
            reqSeed = rt->engineSeed;
            reqAnc  = rt->engineAnchorTicks;
            IOLockUnlock(rt->stateLock);

            startFailCount  = 0U;
            nextDmaSlot     = 0U;
            lastWrapIdx     = 0ULL;
            activeSeed      = reqSeed;
            anchorTicks     = (reqAnc != 0ULL) ? reqAnc : mach_absolute_time();
            lastZtHostTime  = anchorTicks;
            // Prime ADSP's 60 ms in-flight cushion (6 x 10 ms) with all-zero silence WITHOUT
            // advancing rt->hwReadCursor (Speaker parity: Tb376fcAudio.cpp),
            // keeping hwReadCursor == hwPlayed locked 1:1 to ZeroTimeStamp & behind CoreAudio's 30 ms safety offset!
            uint32_t preSub = 0U;
            (void)tb376fc_dp_audio_spf_prime_silent(
                &rt->spf,
                rt->dmaVa,
                TB376FC_DP_AUD_DMA_SLOTS,
                TB376FC_DP_AUD_DMA_SLOT_STRIDE,
                TB376FC_DP_AUD_PERIOD_BYTES,
                TB376FC_DP_AUD_TARGET_IN_FLIGHT,
                &nextDmaSlot,
                xnuDpCacheCleanCb,
                nullptr,
                &preSub);
            if (preSub > 0U) {
                __atomic_fetch_add(&tb376fc_dp_audio_frames_tx,
                                   static_cast<uint64_t>(preSub) *
                                       static_cast<uint64_t>(TB376FC_DP_AUD_PERIOD_FRAMES),
                                   __ATOMIC_RELAXED);
            }
            startCompleted  = rt->spf.completedBuffers;
            __atomic_store_n(&tb376fc_dp_audio_streaming, 1U, __ATOMIC_RELEASE);
            tb376fc_dp_altmode_trace_dp_audio(
                TB376FC_DP_AUD_TRACE_SPF_START, TB376FC_DP_OK,
                rt->spf.memMapHandle, rt->dmaIova32, true);
            IOLog("[tb376fc-dp-aud] spf STARTED bps=%u hdl=0x%x iova=0x%x pre=%u\n",
                  static_cast<unsigned>(rt->bps),
                  static_cast<unsigned>(rt->spf.memMapHandle),
                  static_cast<unsigned>(rt->dmaIova32),
                  static_cast<unsigned>(preSub));
        }

        // Handle rapid stop->start seed change while graph stayed active
        if (reqSeed != activeSeed && reqSeed != 0ULL) {
            activeSeed     = reqSeed;
            anchorTicks    = (reqAnc != 0ULL) ? reqAnc : mach_absolute_time();
            lastZtHostTime = anchorTicks;
            lastWrapIdx    = 0ULL;
            startCompleted = rt->spf.completedBuffers;
        }

        // 1. Poll ADSP WR_DONE_V2 completions & advance 40 B IOAudio2EngineStatus ZeroTimeStamp
        uint32_t doneDelta = 0U;
        (void)tb376fc_dp_audio_spf_poll_done(&rt->spf, &doneDelta);
        if (rt->spf.completedBuffers >= startCompleted) {
            const uint64_t hwPlayed = static_cast<uint64_t>(rt->spf.completedBuffers - startCompleted) *
                                      static_cast<uint64_t>(TB376FC_DP_AUD_PERIOD_FRAMES);
            const uint64_t wrapIdx  = hwPlayed / static_cast<uint64_t>(TB376FC_DP_AUD_IO_RING_FRAMES);
            if (wrapIdx > lastWrapIdx) {
                const uint64_t nowTicks = mach_absolute_time();
                const uint64_t tpf      = (rt->ticksPerFrame48k != 0ULL) ? rt->ticksPerFrame48k : 400ULL;
                uint64_t nextHt         = anchorTicks + wrapIdx * static_cast<uint64_t>(TB376FC_DP_AUD_IO_RING_FRAMES) * tpf;
                if (nextHt > nowTicks) {
                    nextHt = nowTicks;
                }
                if (nextHt <= lastZtHostTime) {
                    nextHt = lastZtHostTime + 1ULL;
                }
                if (nextHt <= nowTicks) {
                    IOLockLock(rt->stateLock);
                    volatile DpIoAudio2EngineStatus *curEngSt = rt->engineStatus;
                    if (curEngSt && rt->engineWanted && !rt->stopping && !rt->suspended &&
                        rt->engineSeed == activeSeed) {
                        lastWrapIdx    = wrapIdx;
                        lastZtHostTime = nextHt;
                        curEngSt->seed = activeSeed;
                        dpAudWriteZeroTsPair(
                            curEngSt,
                            wrapIdx * static_cast<uint64_t>(TB376FC_DP_AUD_IO_RING_FRAMES),
                            nextHt);
                    }
                    IOLockUnlock(rt->stateLock);
                }
            }
        }

        // 2. Keep TARGET_IN_FLIGHT (6 x 10 ms = 60 ms) periods queued to WR_SH_MEM_EP (0x4792)
        uint32_t inFlight = (rt->spf.submittedBuffers >= rt->spf.completedBuffers)
                          ? (rt->spf.submittedBuffers - rt->spf.completedBuffers)
                          : 0U;
        while (inFlight < TB376FC_DP_AUD_TARGET_IN_FLIGHT) {
            uint32_t nz = 0U;
            bool runDiagTone = false;
            bool abortSubmit = false;
            IOLockLock(rt->stateLock);
            if (rt->stopping || rt->suspended) {
                abortSubmit = true;
            } else if (rt->diagToneEnabled && rt->diagToneFramesLeft > 0U && !rt->engineWanted) {
                runDiagTone = true;
            } else if (!rt->engineWanted || rt->engineSeed != activeSeed || !rt->pcmRingVa) {
                abortSubmit = true;
            } else {
                uint64_t cur = rt->hwReadCursor;
                dpAudConsumeAndMixPeriod(
                    rt->pcmRingVa,
                    TB376FC_DP_AUD_IO_RING_FRAMES,
                    &cur,
                    rt->streamIsS16,
                    rt->volPct,
                    rt->userMuted,
                    rt->mixScratch,
                    TB376FC_DP_AUD_PERIOD_FRAMES,
                    &nz);
                rt->hwReadCursor   = cur;
                rt->nonZeroFrames += static_cast<uint64_t>(nz);
            }
            IOLockUnlock(rt->stateLock);
            if (abortSubmit) {
                break;
            }
            if (runDiagTone) {
                // Opt-in diagnostic -18 dBFS 1 kHz stereo sine (tb376fc-dp-audio-tone=1 ONLY!)
                const uint32_t stepQ16 = static_cast<uint32_t>((UINT64_C(1000) * UINT64_C(16777216)) /
                                                               TB376FC_DP_AUD_SAMPLE_RATE_HZ);
                for (uint32_t f = 0U; f < TB376FC_DP_AUD_PERIOD_FRAMES; ++f) {
                    if (rt->diagToneFramesLeft > 0U) {
                        const int32_t q15 = dpAudEvalSineQ15(rt->diagTonePhaseQ16);
                        rt->diagTonePhaseQ16 = (rt->diagTonePhaseQ16 + stepQ16) & 0x00ffffffU;
                        // -18 dBFS => scale Q15 (+/-32767) into Q31 (+/-268,435,456) -> << 13
                        const int32_t s32 = static_cast<int32_t>(static_cast<int64_t>(q15) * 8192LL);
                        rt->mixScratch[f * 2U + 0U] = s32;
                        rt->mixScratch[f * 2U + 1U] = s32;
                        rt->diagToneFramesLeft -= 1U;
                        nz += 1U;
                    } else {
                        rt->mixScratch[f * 2U + 0U] = 0;
                        rt->mixScratch[f * 2U + 1U] = 0;
                    }
                }
            }

            const uint32_t slotOff = nextDmaSlot * TB376FC_DP_AUD_DMA_SLOT_STRIDE;
            uint8_t *slotVa        = rt->dmaVa + slotOff;
            dpAudCopyMem(slotVa, rt->mixScratch, TB376FC_DP_AUD_PERIOD_BYTES);
            dpAudCleanCacheRange(slotVa, TB376FC_DP_AUD_PERIOD_BYTES);

            uint32_t tok = 0U;
            const int subRc = tb376fc_dp_audio_spf_submit_period(
                &rt->spf, slotOff, TB376FC_DP_AUD_PERIOD_BYTES, &tok);
            if (subRc != TB376FC_DP_OK) {
                break;
            }
            nextDmaSlot = (nextDmaSlot + 1U) % TB376FC_DP_AUD_DMA_SLOTS;
            inFlight   += 1U;
            __atomic_fetch_add(&tb376fc_dp_audio_frames_tx,
                               static_cast<uint64_t>(TB376FC_DP_AUD_PERIOD_FRAMES),
                               __ATOMIC_RELAXED);
        }

        AbsoluteTime dl = 0ULL;
        clock_interval_to_deadline(3U, kMillisecondScale, &dl);
        IOLockLock(rt->wakeLock);
        if (rt->wakeToken == tokSnap) {
            (void)IOLockSleepDeadline(rt->wakeLock, &rt->wakeToken, dl, THREAD_UNINT);
        }
        IOLockUnlock(rt->wakeLock);
    }

    __atomic_store_n(&rt->threadExited, 1U, __ATOMIC_RELEASE);
    thread_terminate(current_thread());
}

} // namespace

// ============================================================================
// XNU Lifecycle Entry Points Called From Tb376fcDpAltMode.cpp
// ============================================================================
extern "C" void tb376fc_dp_audio_on_dp_connect(
    void *providerService,
    const Tb376fcDpEdidInfo *edid,
    Tb376fcDpLinkAudioCb linkCb,
    void *linkCtx) {
    // STRICT FAIL-CLOSED: tb376fc-dp-audio=0 -> 0 allocations, 0 IOAudio2, 0 GPR, 0 MMIO!
    uint32_t rawMode = 0U;
    const bool hasMode = PE_parse_boot_argn("tb376fc-dp-audio", &rawMode, sizeof(rawMode));
    const uint32_t mode = tb376fc_dp_audio_resolve_mode(hasMode, rawMode);
    __atomic_store_n(&tb376fc_dp_audio_mode, mode, __ATOMIC_RELEASE);
    if (mode == TB376FC_DP_AUD_MODE_OFF) {
        return;
    }

    const bool edidHasAudio = (edid != nullptr) && (edid->basicAudioSupported || edid->lpcmSupported);
    if (mode == TB376FC_DP_AUD_MODE_EDID && !edidHasAudio) {
        tb376fc_dp_altmode_trace_dp_audio(
            TB376FC_DP_AUD_TRACE_CONNECT, TB376FC_DP_ERR_NOT_READY, (mode << 8U), 0U, true);
        IOLog("[tb376fc-dp-aud] skip connect: EDID reports no CEA-861 audio\n");
        return;
    }

    // Prefer IOService::getResourceService() (exact parity with live-proven Speaker & Mic IOAudio2Devices!)
    IOService *resSvc = IOService::getResourceService();
    const bool usedResSvc = (resSvc != nullptr);
    IOService *prov = resSvc ? resSvc : static_cast<IOService *>(providerService);
    if (!prov) {
        tb376fc_dp_altmode_trace_dp_audio(
            TB376FC_DP_AUD_TRACE_CONNECT, TB376FC_DP_ERR_ARG, (mode << 8U) | (edidHasAudio ? 1U : 0U), 0U, true);
        return;
    }

    IOLock *lk = ensureDpAudLock();
    if (!lk) {
        return;
    }

    // Tear down any prior DP audio instance before publishing a fresh monitor connect
    tb376fc_dp_audio_on_dp_disconnect();

    uint32_t rawBps = 0U;
    const bool hasBps = PE_parse_boot_argn("tb376fc-dp-audio-bps", &rawBps, sizeof(rawBps));
    const uint8_t bps = tb376fc_dp_audio_select_bps(hasBps, rawBps, edid ? edid->audioBitDepthMask : 0U);
    uint32_t rawLadder = 0U;
    const bool hasLadder = PE_parse_boot_argn("tb376fc-dp-aud-ladder", &rawLadder, sizeof(rawLadder));
    const uint32_t ladderMode = tb376fc_dp_audio_resolve_ladder_mode(hasLadder, rawLadder);
    uint32_t rawPropSet = 0U;
    const bool hasPropSet = PE_parse_boot_argn("tb376fc-dp-aud-propset", &rawPropSet, sizeof(rawPropSet));
    const uint32_t initPropSet = tb376fc_dp_audio_resolve_propset(hasPropSet, rawPropSet);
    tb376fc_dp_altmode_trace_dp_audio(
        TB376FC_DP_AUD_TRACE_CONNECT, TB376FC_DP_OK,
        (mode << 8U) | (ladderMode << 4U) | (initPropSet << 2U) | (edidHasAudio ? 1U : 0U) | (usedResSvc ? 2U : 0U),
        static_cast<uint32_t>(bps), true);

    if (!tb376fc_dp_audio_ensure_metaclass()) {
        tb376fc_dp_altmode_trace_dp_audio(
            TB376FC_DP_AUD_TRACE_METACLASS, TB376FC_DP_ERR_STATE, 0U, 0U, true);
        IOLog("[tb376fc-dp-aud] err: IOAudio2Device metaclass unavailable\n");
        return;
    }
    tb376fc_dp_altmode_trace_dp_audio(
        TB376FC_DP_AUD_TRACE_METACLASS, TB376FC_DP_OK, 1U, 0U, true);

    uint32_t rawTone = 0U;
    const bool diagTone = PE_parse_boot_argn("tb376fc-dp-audio-tone", &rawTone, sizeof(rawTone)) && (rawTone == 1U);

    XnuDpAudioRt *rt = static_cast<XnuDpAudioRt *>(IOMallocData(sizeof(XnuDpAudioRt)));
    if (!rt) {
        return;
    }
    dpAudZeroMem(rt, sizeof(*rt));
    rt->stateLock = IOLockAlloc();
    rt->wakeLock  = IOLockAlloc();
    if (!rt->stateLock || !rt->wakeLock) {
        if (rt->stateLock) IOLockFree(rt->stateLock);
        if (rt->wakeLock)  IOLockFree(rt->wakeLock);
        IOFreeData(rt, sizeof(XnuDpAudioRt));
        return;
    }

    // Exact Speaker/Mic detectTicksPerFrame48k() rounding for CoreAudio HALS_IOClock stability!
    uint64_t ticksPerSec = 0ULL;
    clock_interval_to_absolutetime_interval(1000U, kMillisecondScale, &ticksPerSec);
    uint64_t tpf48k = 400ULL;
    if (ticksPerSec >= TB376FC_DP_AUD_SAMPLE_RATE_HZ) {
        const uint64_t cand = (ticksPerSec + (TB376FC_DP_AUD_SAMPLE_RATE_HZ / 2U)) / TB376FC_DP_AUD_SAMPLE_RATE_HZ;
        if (cand >= 100ULL && cand <= 4000ULL) {
            tpf48k = cand;
        }
    }
    uint64_t ladderDelayTicks = 0ULL;
    clock_interval_to_absolutetime_interval(TB376FC_DP_AUD_LADDER_DELAY_MS, kMillisecondScale, &ladderDelayTicks);
    rt->ticksPerFrame48k   = tpf48k;
    rt->ladderMode         = ladderMode;
    rt->ladderAttempted    = (initPropSet != TB376FC_DP_AUD_PROPSET_R2_FULL);
    rt->activePropSet      = initPropSet;
    rt->ladderDelayTicks   = ladderDelayTicks;
    rt->bps                = bps;
    rt->volPct             = 75U;
    rt->linkCb             = linkCb;
    rt->linkCtx            = linkCtx;
    rt->diagToneEnabled    = diagTone;
    rt->diagToneFramesLeft = diagTone ? (TB376FC_DP_AUD_SAMPLE_RATE_HZ / 2U) : 0U; // Bounded 500 ms diagnostic tone
    dpAudSanitizeDeviceName(edid, rt->deviceName);

    Tb376fcDpAudSpfOps spfOps;
    dpAudZeroMem(&spfOps, sizeof(spfOps));
    spfOps.ctx          = rt;
    spfOps.isReady      = xnuDpSpfIsReady;
    spfOps.sendGpr      = xnuDpSpfSendGpr;
    spfOps.recvGpr      = xnuDpSpfRecvGpr;
    spfOps.rpmhHold     = xnuDpSpfRpmhHold;
    spfOps.dpLinkEnable = xnuDpSpfLinkEnable;
    spfOps.udelay       = xnuDpSpfUdelay;
    tb376fc_dp_audio_spf_init(&rt->spf, &spfOps, 0U, TB376FC_DP_AUD_DMA_TOTAL_BYTES, bps);

    Tb376fcDpAudio2Device *dev = new Tb376fcDpAudio2Device;
    if (!dev || !dev->init()) {
        const uint32_t failStage = dev ? 2U : 1U;
        tb376fc_dp_altmode_trace_dp_audio(
            TB376FC_DP_AUD_TRACE_DEV_START, TB376FC_DP_ERR_NOMEM, failStage, usedResSvc ? 1U : 0U, true);
        OSSafeReleaseNULL(dev);
        IOLockFree(rt->wakeLock);
        IOLockFree(rt->stateLock);
        IOFreeData(rt, sizeof(XnuDpAudioRt));
        return;
    }
    dev->bindRuntime(rt, rt->deviceName, initPropSet);
    dev->setName("Tb376fcDpAudio2Device");
    const bool attached = dev->attach(prov);
    const bool started  = attached ? dev->start(prov) : false;
    if (!attached || !started) {
        const uint32_t failStage = attached ? 4U : 3U;
        const uint32_t subStage  = dev->startFailStage();
        tb376fc_dp_altmode_trace_dp_audio(
            TB376FC_DP_AUD_TRACE_DEV_START, TB376FC_DP_ERR_STATE,
            (failStage << 8U) | subStage, usedResSvc ? 1U : 0U, true);
        dev->detachRuntime();
        if (dev->getProvider() == prov) {
            dev->detach(prov);
        }
        dev->release();
        IOLockFree(rt->wakeLock);
        IOLockFree(rt->stateLock);
        IOFreeData(rt, sizeof(XnuDpAudioRt));
        IOLog("[tb376fc-dp-aud] err: dev start failed st=%u sub=%u\n",
              static_cast<unsigned>(failStage), static_cast<unsigned>(subStage));
        return;
    }
    tb376fc_dp_altmode_trace_dp_audio(
        TB376FC_DP_AUD_TRACE_DEV_START, TB376FC_DP_OK,
        TB376FC_DP_AUD_IO_RING_FRAMES,
        (static_cast<uint32_t>(tpf48k) << 8U) | (usedResSvc ? 1U : 0U), true);

    prov->retain();
    rt->dev      = dev;
    rt->provider = prov;

    __atomic_store_n(&rt->threadExited, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&rt->threadActive, 1U, __ATOMIC_RELEASE);
    thread_t thr = THREAD_NULL;
    if (kernel_thread_start(dpAudWorkerThread, rt, &thr) != KERN_SUCCESS || thr == THREAD_NULL) {
        __atomic_store_n(&rt->threadActive, 0U, __ATOMIC_RELEASE);
        __atomic_store_n(&rt->threadExited, 1U, __ATOMIC_RELEASE);
        IOLog("[tb376fc-dp-aud] err: worker thread start failed; rolling back device\n");
        dev->detachRuntime();
        dev->terminate(kIOServiceRequired | kIOServiceSynchronous);
        if (dev->getProvider() == prov) {
            dev->stop(prov);
            dev->detach(prov);
        }
        dev->release();
        prov->release();
        IOLockFree(rt->wakeLock);
        IOLockFree(rt->stateLock);
        IOFreeData(rt, sizeof(XnuDpAudioRt));
        return;
    }
    thread_deallocate(thr);

    IOLockLock(lk);
    __atomic_store_n(&gDpAudRt, rt, __ATOMIC_RELEASE);
    IOLockUnlock(lk);

    IOLog("[tb376fc-dp-aud] ready mode=%u bps=%u tone=%u ldr=%u ps=%u name=%s\n",
          static_cast<unsigned>(mode),
          static_cast<unsigned>(bps),
          diagTone ? 1U : 0U,
          static_cast<unsigned>(ladderMode),
          static_cast<unsigned>(initPropSet),
          rt->deviceName);
}

extern "C" void tb376fc_dp_audio_on_dp_suspend(void) {
    IOLock *lk = gDpAudLock;
    if (!lk) {
        return;
    }
    IOLockLock(lk);
    XnuDpAudioRt *rt = gDpAudRt;
    if (!rt) {
        IOLockUnlock(lk);
        return;
    }
    IOLockLock(rt->stateLock);
    rt->suspended = true;
    IOLockUnlock(rt->stateLock);
    dpAudWakeWorker(rt);
    IOLockUnlock(lk);

    // Wait cleanly until worker stops SPF graph, finishes any in-flight start/DMA/ladder op,
    // releases RPMh, and explicitly parks in idle BEFORE DP clocks drop!
    // Re-check gDpAudRt under gDpAudLock on each slice so a concurrent disconnect can never UAF rt.
    for (uint32_t ms = 0U; ms < 2000U; ms += 5U) {
        bool idle = false;
        IOLockLock(lk);
        if (gDpAudRt != rt) {
            idle = true;
        } else {
            IOLockLock(rt->stateLock);
            const bool exited = (__atomic_load_n(&rt->threadExited, __ATOMIC_ACQUIRE) != 0U);
            idle = exited ||
                   (rt->workerParked &&
                    __atomic_load_n(&tb376fc_dp_audio_streaming, __ATOMIC_ACQUIRE) == 0U &&
                    rt->spf.state == TB376FC_DP_AUD_SPF_IDLE);
            IOLockUnlock(rt->stateLock);
        }
        IOLockUnlock(lk);
        if (idle) {
            break;
        }
        IOSleep(5U);
    }
}

extern "C" void tb376fc_dp_audio_on_dp_resume(
    Tb376fcDpLinkAudioCb linkCb,
    void *linkCtx) {
    IOLock *lk = gDpAudLock;
    if (!lk) {
        return;
    }
    IOLockLock(lk);
    XnuDpAudioRt *rt = gDpAudRt;
    if (rt && rt->stateLock) {
        IOLockLock(rt->stateLock);
        rt->linkCb    = linkCb;
        rt->linkCtx   = linkCtx;
        const uint64_t nowTicks = mach_absolute_time();
        if (tb376fc_dp_audio_plan_resume_reanchor(
                rt->engineWanted,
                &rt->engineSeed,
                &rt->engineAnchorTicks,
                &rt->hwReadCursor,
                nowTicks)) {
            if (rt->engineStatus) {
                dpAudResetZeroTs(rt->engineStatus, rt->engineAnchorTicks, rt->engineSeed);
            }
        }
        rt->suspended = false;
        IOLockUnlock(rt->stateLock);
        dpAudWakeWorker(rt);
    }
    IOLockUnlock(lk);
}

extern "C" void tb376fc_dp_audio_on_dp_disconnect(void) {
    IOLock *lk = gDpAudLock;
    if (!lk) {
        return;
    }
    IOLockLock(lk);
    XnuDpAudioRt *rt = gDpAudRt;
    __atomic_store_n(&gDpAudRt, nullptr, __ATOMIC_RELEASE);
    IOLockUnlock(lk);
    if (!rt) {
        return;
    }

    // 1. Signal worker stop & join BEFORE releasing device or DMA buffers (zero UAF!)
    IOLockLock(rt->stateLock);
    rt->stopping     = true;
    rt->engineWanted = false;
    IOLockUnlock(rt->stateLock);
    dpAudWakeWorker(rt);

    if (__atomic_load_n(&rt->threadActive, __ATOMIC_ACQUIRE) != 0U) {
        uint32_t waitedMs = 0U;
        bool warnedSlow   = false;
        while (__atomic_load_n(&rt->threadExited, __ATOMIC_ACQUIRE) == 0U) {
            dpAudWakeWorker(rt);
            IOSleep(10U);
            waitedMs += 10U;
            if (!warnedSlow && waitedMs >= 5000U) {
                warnedSlow = true;
                IOLog("[tb376fc-dp-aud] warn: waiting for worker exit before teardown (%ums)\n",
                      static_cast<unsigned>(waitedMs));
            }
        }
        __atomic_store_n(&rt->threadActive, 0U, __ATOMIC_RELEASE);
    }

    // 2. Detach & terminate Tb376fcDpAudio2Device (plus any deferred ladder drainingDev)
    //    so VirtualAudio restores built-in Speaker route cleanly
    if (rt->dev) {
        rt->dev->detachRuntime();
        rt->dev->terminate(kIOServiceRequired | kIOServiceSynchronous);
        if (rt->provider && rt->dev->getProvider() == rt->provider) {
            rt->dev->stop(rt->provider);
            rt->dev->detach(rt->provider);
        }
        OSSafeReleaseNULL(rt->dev);
    }
    if (rt->drainingDev) {
        rt->drainingDev->detachRuntime();
        rt->drainingDev->terminate(kIOServiceRequired | kIOServiceSynchronous);
        if (rt->provider && rt->drainingDev->getProvider() == rt->provider) {
            rt->drainingDev->stop(rt->provider);
            rt->drainingDev->detach(rt->provider);
        }
        OSSafeReleaseNULL(rt->drainingDev);
    }
    OSSafeReleaseNULL(rt->provider);

    // 3. Unmap LPASS SMMU DMA & free contiguous DMA buffer
    if (rt->dmaIova32 != 0U) {
        (void)tb376fc_audio_lpass_smmu_unmap_dma(rt->dmaIova32, TB376FC_DP_AUD_DMA_TOTAL_BYTES);
        rt->dmaIova32 = 0U;
    }
    if (rt->dmaDesc) {
        (void)rt->dmaDesc->complete();
        OSSafeReleaseNULL(rt->dmaDesc);
        rt->dmaVa = nullptr;
        rt->dmaPa = 0ULL;
    }
    __atomic_store_n(&tb376fc_dp_audio_streaming, 0U, __ATOMIC_RELEASE);

    const uint32_t subTotal  = rt->spf.submittedBuffers;
    const uint32_t doneTotal = rt->spf.completedBuffers;
    if (rt->wakeLock) {
        IOLockFree(rt->wakeLock);
        rt->wakeLock = nullptr;
    }
    if (rt->stateLock) {
        IOLockFree(rt->stateLock);
        rt->stateLock = nullptr;
    }
    IOFreeData(rt, sizeof(XnuDpAudioRt));
    tb376fc_dp_altmode_trace_dp_audio(
        TB376FC_DP_AUD_TRACE_DISCONNECT, TB376FC_DP_OK, subTotal, doneTotal, true);
    IOLog("[tb376fc-dp-aud] disconnected & cleaned up\n");
}

extern "C" void tb376fc_dp_audio_note_speaker_uc(
    uint32_t type,
    int rc,
    int pid,
    const char *procName) {
    // Fast lockless exit when DP audio is not connected (0 overhead during normal boot/Speaker ops!)
    if (__atomic_load_n(&gDpAudRt, __ATOMIC_ACQUIRE) == nullptr) {
        // Test-only one-shot simulated DP audio connect (tb376fc-dp-aud-sim=1; fail-closed default 0, NEVER in prod!)
        if (rc == 0 && (__atomic_load_n(&gDpAudLockState, __ATOMIC_ACQUIRE) & kDpAudSimCheckedBit) == 0U) {
            const uint32_t prev = __atomic_fetch_or(&gDpAudLockState, kDpAudSimCheckedBit, __ATOMIC_ACQ_REL);
            if ((prev & kDpAudSimCheckedBit) == 0U) {
                uint32_t rawSim = 0U;
                const bool hasSim = PE_parse_boot_argn("tb376fc-dp-aud-sim", &rawSim, sizeof(rawSim));
                if (tb376fc_dp_audio_resolve_sim_mode(hasSim, rawSim) == TB376FC_DP_AUD_SIM_ON) {
                    thread_t thr = THREAD_NULL;
                    if (kernel_thread_start(dpAudSimConnectThread, nullptr, &thr) == KERN_SUCCESS && thr != THREAD_NULL) {
                        thread_deallocate(thr);
                    }
                }
            }
        }
        return;
    }
    IOLock *lk = gDpAudLock;
    if (!lk) {
        return;
    }
    const uint32_t pidU32  = (pid > 0) ? static_cast<uint32_t>(pid) : 0U;
    const uint32_t nameTag = tb376fc_dp_audio_pack_name_tag(procName);
    bool shouldTrace       = false;
    bool logRestart        = false;
    uint32_t prevPid       = 0U;

    IOLockLock(lk);
    XnuDpAudioRt *rt = gDpAudRt;
    if (rt && rt->stateLock) {
        IOLockLock(rt->stateLock);
        if (rt->spkUcMirrors < 2U || rc != 0) {
            rt->spkUcMirrors += 1U;
            shouldTrace       = true;
        }
        if (rc == 0 && !rt->restartDetected &&
            tb376fc_dp_audio_is_client_restart(rt->firstUcPid, rt->firstUcName, pidU32, procName)) {
            rt->restartDetected = true;
            logRestart          = true;
            prevPid             = rt->firstUcPid;
        }
        IOLockUnlock(rt->stateLock);
    }
    IOLockUnlock(lk);

    if (shouldTrace) {
        const uint32_t a2 = ((type & 0xffU) << 24U) | (pidU32 & 0x00ffffffU);
        tb376fc_dp_altmode_trace_dp_audio(
            TB376FC_DP_AUD_TRACE_SPK_UC, rc, a2, nameTag, true);
    }
    if (logRestart) {
        tb376fc_dp_altmode_trace_dp_audio(
            TB376FC_DP_AUD_TRACE_RESTART, TB376FC_DP_OK, prevPid, pidU32 | 0x80000000U, true);
        IOLog("[tb376fc-dp-aud] RESTART via spk proc=%s pid %u->%u (ladder aborted)\n",
              (procName && procName[0] != '\0') ? procName : "?",
              static_cast<unsigned>(prevPid),
              static_cast<unsigned>(pidU32));
    }
}

#else // TB376FC_DP_HOST_TEST

extern "C" void tb376fc_dp_audio_on_dp_connect(
    void *,
    const Tb376fcDpEdidInfo *,
    Tb376fcDpLinkAudioCb,
    void *) {
}

extern "C" void tb376fc_dp_audio_on_dp_suspend(void) {
}

extern "C" void tb376fc_dp_audio_on_dp_resume(Tb376fcDpLinkAudioCb, void *) {
}

extern "C" void tb376fc_dp_audio_on_dp_disconnect(void) {
}

extern "C" void tb376fc_dp_audio_note_speaker_uc(uint32_t, int, int, const char *) {
}

extern "C" bool tb376fc_dp_audio_ensure_metaclass(void) {
    return false;
}

#endif // !TB376FC_DP_HOST_TEST
