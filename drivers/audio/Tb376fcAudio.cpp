// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (TB376FC / SM8735P) — Quad-Speaker Audio XNU Runtime, IOAudio2 & PCM Pump
// Strictly -mgeneral-regs-only, 0 FP/SIMD, 0 __mod_init_func, fail-closed non-panicking rollback.
#include "Tb376fcAudioInternal.h"
#include "Tb376fcAudioDownstream.h"
#include "Tb376fcAudioMatrix.h"
#include "Tb376fcAudioQaProbe.h"
#include "Tb376fcAudioTap.h"
#include "Tb376fcAudioZeroTs.h"
#include "Tb376fcStandbyTier1.h"
#include "Tb376fcStandbyAudioPower.h"

#if !defined(TB376FC_AUDIO_HOST_TEST) || !TB376FC_AUDIO_HOST_TEST
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOService.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/OSReturn.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
extern kern_return_t OSKextLoadKextWithIdentifier(const char *identifier);
extern void tb376fc_audio_device_static_init(void)
    __asm__("__GLOBAL__sub_I_Tb376fcAudioDevice.cpp");
extern const uint8_t _IOAudio2Device_gMetaClass[]
    __asm__("__ZN14IOAudio2Device10gMetaClassE");

__attribute__((weak)) int tb376fc_ufs_fw_read(
    const char *relpath, void *dst, size_t dst_cap, size_t *out_size) {
    (void)relpath; (void)dst; (void)dst_cap;
    if (out_size) *out_size = 0u;
    return TB376FC_UFS_FW_ERR_NODEV;
}

__attribute__((weak)) int tb376fc_ufs_fw_ready(void) {
    return 0;
}

extern volatile uint32_t tb376fc_display_panel_powered __attribute__((weak_import));
extern volatile uint32_t tb376fc_s2idle_current_state __attribute__((weak_import));
extern volatile uint32_t tb376fc_pwr_last_usb_online __attribute__((weak_import));
extern volatile uint32_t tb376fc_pwr_update_count __attribute__((weak_import));
extern volatile uint32_t tb376fc_usb_connected __attribute__((weak_import));
extern volatile uint32_t tb376fc_usb_configured __attribute__((weak_import));
extern volatile uint32_t tb376fc_imu_last_orient __attribute__((weak_import));
extern volatile uint32_t tb376fc_wifi_stage1_done __attribute__((weak_import));

extern int tb376fc_audio_aw_power_on_step_paced(
    const Tb376fcAudioHwOps *ops,
    Tb376fcAudioAwState *state,
    uint32_t volume_pct,
    uint32_t *io_phase,
    uint32_t *io_poll_tries,
    uint32_t *io_substep,
    uint32_t *out_wait_us);

volatile uint32_t tb376fc_audio_t4_rpmh_active = 1u;
volatile uint32_t tb376fc_audio_t4_rpmh_refcount = 0u;
volatile uint32_t tb376fc_audio_t4_rpmh_drops = 0u;
volatile uint32_t tb376fc_audio_t4_rpmh_revotes = 0u;
}

namespace {

using namespace tb376fc_audio_detail;

struct AudioMmioWin {
    uint64_t pa;
    uint64_t bytes;
    IODeviceMemory *mem;
    IOMemoryMap *map;
    uintptr_t va;
};

struct AudioContigBuf {
    IOBufferMemoryDescriptor *desc;
    void *va;
    uint64_t pa;
    size_t bytes;
};

struct AudioSideRxSlot {
    uint16_t lcid;
    uint16_t len;
    uint32_t owner;
    uint32_t seq;
    uint8_t used;
    uint8_t reserved[3];
    uint8_t data[512];
};

static constexpr uint32_t kAudioSideRxCap = 32u;

struct AudioRuntime {
    IOLock *hwLock;
    IOLock *wakeLock;
    uint32_t wakePending;
    uint32_t a1Tier;
    AudioMmioWin se5;
    AudioMmioWin tlmm;
    AudioMmioWin lpiTlmm;
    AudioMmioWin segWin;
    AudioMmioWin appsRsc;
    Tb376fcAudioRpmhRefcount rpmhRef;
    bool rpmhStreamHeld;
    bool dpRpmhHeld;
    bool micRpmhHeld;
    AudioContigBuf smmuPool;
    AudioContigBuf dmaBuf;
    Tb376fcAudioHwOps hwOps;
    Tb376fcIpc2MmioOps safeIpcOps;
    Tb376fcIpc2GlinkTransport glink;
    Tb376fcIpc2SmmuDomain lpassDom;
    Tb376fcAudioSpfSession spf;
    Tb376fcAudioAcfImage acf;
    Tb376fcAudioAwState awState;
    Tb376fcAudioStageA1Result a1Res;
    Tb376fcAudioRoProbe lastRoProbe;
    Tb376fcIpc2PasImage pasImg;
    alignas(4) uint8_t rawPcmBuf[TB376FC_AUDIO_PERIOD_BYTES];
    int32_t tdmOutBuf[TB376FC_AUDIO_PERIOD_FRAMES * TB376FC_AUDIO_CHANNELS];
    int32_t chimeBuf[TB376FC_AUDIO_PERIOD_FRAMES * TB376FC_AUDIO_CHANNELS];
    AudioSideRxSlot sideRx[kAudioSideRxCap];
    uint32_t sideRxHead;
    uint32_t sideRxTail;
    uint32_t sideRxDrops;
    uint16_t awInitSysctrl;
    IOService *publishedDev;
    Tb376fcAudioPcmRing *devRing;
    Tb376fcAudioDspLimiter *devLimiter;
    volatile Tb376fcAudioIoAudio2EngineStatus *devStatus;
    uint64_t *devNonZeroFrames;
    Tb376fcAudioPcmFormat devFmt;
    uint64_t hwReadCursor;
    uint64_t engineSeed;
    uint64_t activePumpSeed;
    uint64_t engineStartCompleted;
    uint64_t streamPeriodsConsumed;
    uint64_t lastObsHwPlayed;
    uint64_t ticksPerFrame48k;
    uint64_t noPasPlayedFrames;
    uint32_t primeSilentQuota;
    uint32_t dmaPeriodSlot;
    uint32_t targetVolPct;
    uint32_t targetGainQ15;
    uint32_t daytimeCapDb;
    uint32_t maxStep;
    bool pasEnabled;
    bool apssDirectLpi;
    bool noPasFallback;
    bool hwMuteLock;
    bool targetMuted;
    bool engineWanted;
    bool streamHwOn;
    bool dspRampReady;
    bool spk4Enabled;
    bool firstNzLogged;
    bool ringZeroed;
    bool coreMapped;
    bool allowWrites;
    bool lpiTlmmMuxed;
    bool stageA1Done;
    bool stageA2Done;
    bool workerStarted;
    bool stopRequested;
    volatile uint32_t workerRunning;
    IOLock *ringLock;
    Tb376fcAudioMode bootMode;
    uint64_t startIoTicks;
    uint32_t qaSidCounter;
    Tb376fcAudioMatrixState mat;
    Tb376fcAudioQaState qa;
    Tb376fcAudioZeroTsState zt;
    Tb376fcAudioHbState hb;
    Tb376fcAudioStartupTrace stTrace;
    uint64_t stTraceLastComp;
    IOLock *tapLock;
    Tb376fcAudioTap *tap;
    uint32_t tapTickCompBatch;
    uint32_t tapTickPeriodIdx;
    uint32_t tapTickUnderruns;
    uint32_t tapTickPrevUnderruns;
    uint8_t tapTickAbsorbed;
    uint8_t tapTickAwOn;
    Tb376fcAudioSpfDiag spfDiag;
    Tb376fcAudioDownstreamWin st4Win;
    uint32_t st4TickPeriodIdx;
    uint32_t st4AwProbePending;
    bool spfQuiesceEnabled;
};

static AudioRuntime *gAudioRtPtr = nullptr;
static uint32_t gAudioRegState = 0u; /* 0=uninit, 1=in-progress, 2=ready, 3=failed */
static uint32_t gAudioStartOnce = 0u;

static AudioRuntime *ensureAudioRt(void) {
    AudioRuntime *p = __atomic_load_n(&gAudioRtPtr, __ATOMIC_ACQUIRE);
    if (p) return p;
    AudioRuntime *fresh = static_cast<AudioRuntime *>(IOMalloc(sizeof(AudioRuntime)));
    if (!fresh) return nullptr;
    zeroMem(fresh, sizeof(AudioRuntime));
    AudioRuntime *expected = nullptr;
    if (!__atomic_compare_exchange_n(&gAudioRtPtr, &expected, fresh, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        IOFree(fresh, sizeof(AudioRuntime));
        return expected;
    }
    return fresh;
}

#define gAudioRt (*gAudioRtPtr)

static const OSMetaClass *findMeta(const char *name) {
    const OSSymbol *sym = OSSymbol::withCString(name);
    if (!sym) return nullptr;
    const OSMetaClass *m = OSMetaClass::getMetaClassWithName(sym);
    sym->release();
    return m;
}

static bool mapMmioWin(uint64_t pa, uint64_t bytes, IOOptionBits cacheMode, AudioMmioWin *out) {
    zeroMem(out, sizeof(*out));
    if (tb376fc_audio_is_forbidden_pa(pa, bytes)) return false;
    out->pa = pa;
    out->bytes = bytes;
    out->mem = IODeviceMemory::withRange(
        static_cast<IOPhysicalAddress>(pa), static_cast<IOPhysicalLength>(bytes));
    if (!out->mem) return false;
    out->map = out->mem->map(kIOMapAnywhere | cacheMode);
    if (!out->map) {
        OSSafeReleaseNULL(out->mem);
        return false;
    }
    out->va = static_cast<uintptr_t>(out->map->getVirtualAddress());
    if (!out->va || out->map->getLength() < bytes) {
        OSSafeReleaseNULL(out->map);
        OSSafeReleaseNULL(out->mem);
        out->va = 0u;
        return false;
    }
    return true;
}

static void unmapMmioWin(AudioMmioWin *w) {
    if (!w) return;
    w->va = 0u;
    OSSafeReleaseNULL(w->map);
    OSSafeReleaseNULL(w->mem);
}

static bool allocContig36(size_t bytes, AudioContigBuf *out) {
    zeroMem(out, sizeof(*out));
    out->desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task,
        static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous),
        bytes, 0x0000000FFFFFF000ULL);
    if (!out->desc) return false;
    if (out->desc->prepare() != kIOReturnSuccess) {
        OSSafeReleaseNULL(out->desc);
        return false;
    }
    IOByteCount segLen = 0u;
    const addr64_t pa = out->desc->getPhysicalSegment(0u, &segLen, kIOMemoryMapperNone);
    void *va = out->desc->getBytesNoCopy();
    if (!va || pa == 0ull || segLen < bytes ||
        tb376fc_audio_is_forbidden_pa(pa, bytes)) {
        out->desc->complete();
        OSSafeReleaseNULL(out->desc);
        return false;
    }
    out->va = va;
    out->pa = pa;
    out->bytes = bytes;
    tb376fc_audio_volatile_zero(va, bytes);
    return true;
}

static void freeContig36(AudioContigBuf *b) {
    if (!b || !b->desc) return;
    b->va = nullptr;
    b->pa = 0ull;
    b->desc->complete();
    OSSafeReleaseNULL(b->desc);
}

static IOLock *ensureAudioRingLock(AudioRuntime *rt) {
    if (!rt) return nullptr;
    IOLock *lk = __atomic_load_n(&rt->ringLock, __ATOMIC_ACQUIRE);
    if (lk) return lk;
    IOLock *fresh = IOLockAlloc();
    if (!fresh) return nullptr;
    IOLock *exp = nullptr;
    if (!__atomic_compare_exchange_n(&rt->ringLock, &exp, fresh, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        IOLockFree(fresh);
        return exp;
    }
    return fresh;
}

static bool ensureBaseWindows(AudioRuntime *rt) {
    if (__atomic_load_n(&rt->coreMapped, __ATOMIC_ACQUIRE)) return true;
    if (!rt->hwLock) {
        rt->hwLock = IOLockAlloc();
        if (!rt->hwLock) return false;
    }
    if (!rt->wakeLock) {
        rt->wakeLock = IOLockAlloc();
    }
    (void)ensureAudioRingLock(rt);
    if (!__atomic_load_n(&rt->tapLock, __ATOMIC_ACQUIRE)) {
        IOLock *lk = IOLockAlloc();
        if (lk) {
            IOLock *expLk = nullptr;
            if (!__atomic_compare_exchange_n(&rt->tapLock, &expLk, lk, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
                IOLockFree(lk);
            }
        }
    }
    if (!mapMmioWin(TB376FC_AUDIO_I2C_SE5_BASE, TB376FC_AUDIO_I2C_SE_SIZE, kIOMapInhibitCache, &rt->se5) ||
        !mapMmioWin(TB376FC_AUDIO_TLMM_GPIO_BASE, TB376FC_AUDIO_TLMM_GPIO_SIZE, kIOMapInhibitCache, &rt->tlmm)) {
        unmapMmioWin(&rt->tlmm);
        unmapMmioWin(&rt->se5);
        return false;
    }
    __atomic_store_n(&rt->coreMapped, true, __ATOMIC_RELEASE);
    return true;
}

static bool resolveAudioMmio(const AudioRuntime *rt, uint64_t pa, uintptr_t *outVa) {
    const AudioMmioWin *wins[3] = { &rt->se5, &rt->tlmm, &rt->lpiTlmm };
    for (uint32_t i = 0u; i < 3u; ++i) {
        const AudioMmioWin *w = wins[i];
        if (!w->va || pa < w->pa) continue;
        const uint64_t off = pa - w->pa;
        if (off <= w->bytes - 4ull && (off & 3ull) == 0ull) {
            *outVa = w->va + static_cast<uintptr_t>(off);
            return true;
        }
    }
    return false;
}

static int xnuAudioRead32(void *raw, uint64_t pa, uint32_t *outVal) {
    const AudioRuntime *rt = static_cast<const AudioRuntime *>(raw);
    uintptr_t va = 0u;
    if (!rt || !outVal || tb376fc_audio_is_forbidden_pa(pa, 4ull) || !resolveAudioMmio(rt, pa, &va)) {
        return -1;
    }
    *outVal = *reinterpret_cast<volatile uint32_t *>(va);
    return 0;
}

static int xnuAudioWrite32(void *raw, uint64_t pa, uint32_t val) {
    const AudioRuntime *rt = static_cast<const AudioRuntime *>(raw);
    uintptr_t va = 0u;
    if (!rt || !__atomic_load_n(&rt->allowWrites, __ATOMIC_ACQUIRE) ||
        tb376fc_audio_is_forbidden_pa(pa, 4ull) || !resolveAudioMmio(rt, pa, &va)) {
        (void)__atomic_fetch_add(&tb376fc_audio_blocked_writes, 1u, __ATOMIC_RELAXED);
        return -1;
    }
    *reinterpret_cast<volatile uint32_t *>(va) = val;
    return 0;
}

static void xnuAudioDsb(void *) {
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy\n " ::: "memory");
#endif
}

static void xnuAudioUdelay(void *, uint32_t us) {
    IODelay(us);
}

struct StageA1FwCtx {
    void *stageVa;
    size_t stageCap;
};

static int ufsFwReadAdapter(void *raw, const char *relpath, void *dst, size_t dst_cap, size_t *out_size) {
    const StageA1FwCtx *c = static_cast<const StageA1FwCtx *>(raw);
    if (c && c->stageVa && dst && dst_cap > 0u && dst_cap <= c->stageCap) {
        /* Read & SHA-256 verify in cached kernel RAM first (0 reads back from WC carveout!) */
        size_t got = 0u;
        const int rc = tb376fc_ufs_fw_read(relpath, c->stageVa, c->stageCap, &got);
        if (out_size) *out_size = got;
        if (rc != TB376FC_UFS_FW_OK) return rc;
        if (got > dst_cap) return TB376FC_UFS_FW_ERR_NOSPC;
        copyMem(dst, c->stageVa, got);
        return TB376FC_UFS_FW_OK;
    }
    return tb376fc_ufs_fw_read(relpath, dst, dst_cap, out_size);
}

static void *xnuMapCarveoutSeg(void *raw, uint64_t segPa4k, size_t segBytes4k, void **outHandle) {
    AudioRuntime *rt = static_cast<AudioRuntime *>(raw);
    if (outHandle) *outHandle = nullptr;
    if (!rt || segBytes4k == 0u) return nullptr;
    unmapMmioWin(&rt->segWin);
    if (!mapMmioWin(segPa4k, segBytes4k, kIOMapWriteCombineCache, &rt->segWin)) {
        return nullptr;
    }
    if (outHandle) *outHandle = &rt->segWin;
    return reinterpret_cast<void *>(rt->segWin.va);
}

static void xnuUnmapCarveoutSeg(void *, void *handle) {
    unmapMmioWin(static_cast<AudioMmioWin *>(handle));
}

static bool rtStepLog(AudioRuntime *rt, uint32_t stepId, const char *desc, uint64_t a0, uint64_t a1) {
    if (rt && rt->maxStep > 0u && stepId > rt->maxStep) {
        IOLog("[tb376fc-audio] max-step=%u reached before step=%u (%s) — clean stop\n",
              static_cast<unsigned>(rt->maxStep), static_cast<unsigned>(stepId), desc ? desc : "?");
        IOSleep(80u);
        return false;
    }
    IOLog("[tb376fc-audio] step=%u %s a0=0x%llx a1=0x%llx\n",
          static_cast<unsigned>(stepId), desc ? desc : "?",
          static_cast<unsigned long long>(a0), static_cast<unsigned long long>(a1));
    if (rt && rt->maxStep != 0u) {
        IOSleep(80u);
    }
    return true;
}

static bool rtStepHookCb(void *raw, uint32_t stepId, const char *desc, uint64_t a0, uint64_t a1) {
    return rtStepLog(static_cast<AudioRuntime *>(raw), stepId, desc, a0, a1);
}

static void audioSideChannelRxCb(
    void *ctx,
    uint16_t channel_lcid,
    uint32_t intent_iid,
    const void *payload,
    uint32_t payload_len) {
    (void)intent_iid;
    AudioRuntime *rt = static_cast<AudioRuntime *>(ctx);
    if (!rt || !payload || payload_len == 0u || channel_lcid == 0u) return;

    uint32_t targetIdx = kAudioSideRxCap;
    uint32_t oldestIdx = 0u;
    uint32_t oldestSeq = 0xFFFFFFFFu;
    for (uint32_t i = 0u; i < kAudioSideRxCap; ++i) {
        if (!rt->sideRx[i].used) {
            targetIdx = i;
            break;
        }
        if (rt->sideRx[i].seq < oldestSeq) {
            oldestSeq = rt->sideRx[i].seq;
            oldestIdx = i;
        }
    }
    if (targetIdx >= kAudioSideRxCap) {
        rt->sideRxDrops += 1u;
        targetIdx = oldestIdx;
    }

    AudioSideRxSlot &slot = rt->sideRx[targetIdx];
    const uint32_t copyLen = (payload_len <= sizeof(slot.data)) ? payload_len : static_cast<uint32_t>(sizeof(slot.data));
    const uint8_t *raw = static_cast<const uint8_t *>(payload);
    slot.lcid  = channel_lcid;
    slot.len   = static_cast<uint16_t>(copyLen);
    slot.owner = (copyLen >= 4u)
                     ? (static_cast<uint32_t>(raw[0]) |
                        (static_cast<uint32_t>(raw[1]) << 8) |
                        (static_cast<uint32_t>(raw[2]) << 16) |
                        (static_cast<uint32_t>(raw[3]) << 24))
                     : 0u;
    slot.seq   = ++rt->sideRxHead;
    copyMem(slot.data, payload, copyLen);
    slot.used  = 1u;
}

static int audioMuxPopSideRxLocked(
    AudioRuntime *rt,
    uint16_t lcid,
    uint32_t ownerFilter,
    bool excludeUcsi,
    void *outBuf,
    uint32_t outCap,
    uint32_t *outLen) {
    if (outLen) *outLen = 0u;
    if (!rt || lcid == 0u || !outBuf || outCap == 0u || !outLen) return TB376FC_AUDIO_ERR_ARG;

    uint32_t bestIdx = kAudioSideRxCap;
    uint32_t bestSeq = 0xFFFFFFFFu;
    for (uint32_t i = 0u; i < kAudioSideRxCap; ++i) {
        const AudioSideRxSlot &s = rt->sideRx[i];
        if (!s.used || s.lcid != lcid) continue;
        if (ownerFilter != 0u) {
            if (s.owner != ownerFilter) continue;
        } else if (excludeUcsi) {
            if (s.owner == TB376FC_AUDIO_PMIC_OWNER_UCSI ||
                s.owner == TB376FC_AUDIO_PMIC_OWNER_ALTMODE) {
                continue;
            }
        }
        if (bestIdx >= kAudioSideRxCap || s.seq < bestSeq) {
            bestIdx = i;
            bestSeq = s.seq;
        }
    }
    if (bestIdx >= kAudioSideRxCap) {
        return TB376FC_AUDIO_ERR_NOT_FOUND;
    }
    AudioSideRxSlot &slot = rt->sideRx[bestIdx];
    const uint32_t copyLen = (slot.len <= outCap) ? static_cast<uint32_t>(slot.len) : outCap;
    copyMem(outBuf, slot.data, copyLen);
    *outLen = copyLen;
    slot.used = 0u;
    rt->sideRxTail += 1u;
    return TB376FC_AUDIO_OK;
}

static Tb376fcAudioMode queryAudioBootMode(void) {
    uint32_t probeArg = 0u, activeArg = 0u, chimeArg = 0u, hwMuteArg = 0u;
    if (PE_parse_boot_argn("tb376fc-audio-probe", &probeArg, sizeof(probeArg)) && probeArg == 1u) {
        return TB376FC_AUDIO_MODE_PROBE;
    }
    const bool hasActive = PE_parse_boot_argn("tb376fc-audio", &activeArg, sizeof(activeArg));
    const bool hasChimeArg = PE_parse_boot_argn("tb376fc-audio-chime", &chimeArg, sizeof(chimeArg));
    const bool hwMuted = PE_parse_boot_argn("tb376fc-audio-hw-mute", &hwMuteArg, sizeof(hwMuteArg)) && (hwMuteArg != 0u);
    /* Safety rule: default tb376fc-audio-chime is 0 (ACTIVE, strictly silent).
     * Explicit tb376fc-audio-chime=0 OR tb376fc-audio-hw-mute=1 ALWAYS prevents chime mode! */
    const bool chimeBlocked = hwMuted || (hasChimeArg && (chimeArg == 0u));
    const bool chimeEnabled = hasChimeArg && (chimeArg == 1u);
    if (!chimeBlocked &&
        ((hasActive && activeArg == 2u) || (hasActive && activeArg == 1u && chimeEnabled) || (!hasActive && chimeEnabled))) {
        return TB376FC_AUDIO_MODE_CHIME;
    }
    if (hasActive && (activeArg == 1u || (chimeBlocked && activeArg == 2u))) {
        return TB376FC_AUDIO_MODE_ACTIVE;
    }
    return TB376FC_AUDIO_MODE_OFF;
}

static bool waitForIpc2Active(uint32_t timeoutMs) {
    (void)tb376fc_ipc2_start();
    const uint32_t steps = (timeoutMs + 9u) / 10u;
    for (uint32_t i = 0u; i <= steps; ++i) {
        if (tb376fc_ipc2_is_active()) return true;
        IOSleep(10u);
    }
    return false;
}

static int submitDmaPeriodLocked(AudioRuntime *rt, const int32_t *tdm32Frames) {
    if (!rt->stageA2Done) return TB376FC_AUDIO_ERR_NOT_READY;
    if (rt->noPasFallback) {
        (void)tdm32Frames;
        rt->dmaPeriodSlot += 1u;
        (void)__atomic_fetch_add(&tb376fc_audio_frames_tx, TB376FC_AUDIO_PERIOD_FRAMES, __ATOMIC_RELAXED);
        return TB376FC_AUDIO_OK;
    }
    if (!rt->dmaBuf.va) return TB376FC_AUDIO_ERR_NOT_READY;
    const uint32_t slot = rt->dmaPeriodSlot % TB376FC_AUDIO_DMA_PERIOD_SLOTS;
    rt->dmaPeriodSlot += 1u;
    const uint32_t off = slot * TB376FC_AUDIO_PERIOD_BYTES;
    uint8_t *dst = static_cast<uint8_t *>(rt->dmaBuf.va) + off;
    copyMem(dst, tdm32Frames, TB376FC_AUDIO_PERIOD_BYTES);
    const Tb376fcIpc2MmioOps *ipcMmio = tb376fc_ipc2_get_mmio_ops();
    if (ipcMmio && ipcMmio->cache_clean) {
        ipcMmio->cache_clean(ipcMmio->ctx, dst, rt->dmaBuf.pa + off, TB376FC_AUDIO_PERIOD_BYTES);
    }
    xnuAudioDsb(nullptr);
    uint32_t tok = 0u;
    /* Pass ts_us=0 (flags=0, immediate playback per libar-gsl.so:0x36864 — no AVTIMER mismatch!) */
    const int rc = tb376fc_audio_spf_session_submit_period(
        &rt->spf, off, TB376FC_AUDIO_PERIOD_BYTES, 0ull, &tok);
    if (rc == TB376FC_AUDIO_OK) {
        (void)__atomic_fetch_add(&tb376fc_audio_frames_tx, TB376FC_AUDIO_PERIOD_FRAMES, __ATOMIC_RELAXED);
    }
    uint32_t doneDelta = 0u;
    (void)tb376fc_audio_spf_session_poll_done(&rt->spf, &doneDelta);
    return rc;
}

}  // namespace

extern "C" bool tb376fc_audio_ensure_ioaudio2_registered(void) {
    const uint32_t st = __atomic_load_n(&gAudioRegState, __ATOMIC_ACQUIRE);
    if (st == 2u) return true;
    if (st == 3u) return false;
    if (findMeta("Tb376fcAudio2Device") != nullptr) {
        __atomic_store_n(&gAudioRegState, 2u, __ATOMIC_RELEASE);
        tb376fc_audio_ioaudio2_registered = 1u;
        return true;
    }

    uint32_t exp = 0u;
    if (!__atomic_compare_exchange_n(&gAudioRegState, &exp, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        while (__atomic_load_n(&gAudioRegState, __ATOMIC_ACQUIRE) == 1u) IOSleep(2u);
        return __atomic_load_n(&gAudioRegState, __ATOMIC_ACQUIRE) == 2u;
    }

    if (findMeta("IOAudio2Device") == nullptr) {
        (void)OSKextLoadKextWithIdentifier("com.apple.iokit.IOAudio2Family");
        uint64_t deadline = 0ull;
        clock_interval_to_deadline(6000u, kMillisecondScale, &deadline);
        while (findMeta("IOAudio2Device") == nullptr && mach_absolute_time() < deadline) {
            IOSleep(5u);
        }
    }

    const OSMetaClass *baseMeta = findMeta("IOAudio2Device");
    const void *expBase = static_cast<const void *>(_IOAudio2Device_gMetaClass);
    if (!baseMeta || static_cast<const void *>(baseMeta) != expBase ||
        baseMeta->getClassSize() != TB376FC_AUDIO_IOAUDIO2_DEV_SIZE) {
        IOLog("[tb376fc-audio] ERROR: IOAudio2Device ABI mismatch (got=%p exp=%p)\n", baseMeta, expBase);
        __atomic_store_n(&gAudioRegState, 3u, __ATOMIC_RELEASE);
        return false;
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        __atomic_store_n(&gAudioRegState, 3u, __ATOMIC_RELEASE);
        return false;
    }
    if (OSMetaClass::checkModLoad(handle)) {
        tb376fc_audio_device_static_init();
    }
    const bool good = OSMetaClass::checkModLoad(handle);
    const OSReturn prc = OSMetaClass::postModLoad(handle);
    const OSMetaClass *childMeta = findMeta("Tb376fcAudio2Device");
    if (!good || prc != kOSReturnSuccess || !childMeta || childMeta->getSuperClass() != baseMeta) {
        IOLog("[tb376fc-audio] ERROR: postModLoad failed good=%d rc=0x%x\n",
              good ? 1 : 0, static_cast<unsigned>(prc));
        __atomic_store_n(&gAudioRegState, 3u, __ATOMIC_RELEASE);
        return false;
    }

    tb376fc_audio_ioaudio2_registered = 1u;
    __atomic_store_n(&gAudioRegState, 2u, __ATOMIC_RELEASE);
    return true;
}

namespace {

struct RpmhSimpleCmd {
    uint32_t addr;
    uint32_t data;
    bool wait;
};

static inline uint32_t mmioRd32At(uintptr_t base, uint32_t off) {
    return *reinterpret_cast<volatile uint32_t *>(base + static_cast<uintptr_t>(off));
}

static inline void mmioWr32At(uintptr_t base, uint32_t off, uint32_t val) {
    *reinterpret_cast<volatile uint32_t *>(base + static_cast<uintptr_t>(off)) = val;
    xnuAudioDsb(nullptr);
}

static bool waitMmioEq(uintptr_t base, uint32_t off, uint32_t exp, uint32_t limitUs) {
    for (uint32_t i = 0u; i < limitUs; ++i) {
        if (mmioRd32At(base, off) == exp) return true;
        IODelay(1u);
    }
    return false;
}

static uint32_t audioRscRdCb(void *ctx, uint32_t off) {
    return mmioRd32At(reinterpret_cast<uintptr_t>(ctx), off);
}

static void audioRscWrCb(void *ctx, uint32_t off, uint32_t val) {
    mmioWr32At(reinterpret_cast<uintptr_t>(ctx), off, val);
}

static void audioRscDelayCb(void *, uint32_t us) {
    IODelay(us);
}

static bool rpmhSendCmdBatch(uintptr_t rscVa, const RpmhSimpleCmd *cmds, uint32_t cmdCount) {
    if (!rscVa || !cmds || cmdCount == 0u || cmdCount > TB376FC_IPC2_RPMH_MAX_CMDS) return false;
    Tb376fcIpc2RpmhIoOps io{};
    io.ctx = reinterpret_cast<void *>(rscVa);
    io.rd32 = audioRscRdCb;
    io.wr32 = audioRscWrCb;
    io.udelay = audioRscDelayCb;
    Tb376fcIpc2RpmhCmd raw[TB376FC_IPC2_RPMH_MAX_CMDS];
    for (uint32_t i = 0u; i < cmdCount; ++i) {
        raw[i].addr = cmds[i].addr;
        raw[i].data = cmds[i].data;
        raw[i].wait = cmds[i].wait;
    }
    /* Prefer dedicated ACTIVE_TCS slots 3..4 (running.dts:1747), fallback 0..1 */
    static const uint32_t kCandTcs[4] = { 3u, 4u, 0u, 1u };
    return tb376fc_ipc2_rpmh_send_active_tcs(&io, kCandTcs, 4u, raw, cmdCount, 5000u, nullptr);
}

static uint64_t audioNowMs(void) {
    uint64_t ns = 0ull;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ull;
}

static uint32_t audioReadPanelOn(void) {
    if (&tb376fc_display_panel_powered == nullptr) return 1u;
    return (__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0u) ? 1u : 0u;
}

static uint32_t audioReadS2IdleState(void) {
    if (&tb376fc_s2idle_current_state == nullptr) return TB376FC_T4_S2IDLE_STATE_ACTIVE;
    return __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE);
}

static uint32_t audioReadImuOrient(void) {
    if (&tb376fc_imu_last_orient == nullptr) return TB376FC_AUDIO_ORI_LANDSCAPE_LEFT;
    return __atomic_load_n(&tb376fc_imu_last_orient, __ATOMIC_ACQUIRE);
}

static int isPreExpandedStereoFmt(Tb376fcAudioPcmFormat fmt) {
    return (fmt == TB376FC_AUDIO_FMT_STEREO_S32 ||
            fmt == TB376FC_AUDIO_FMT_STEREO_S24 ||
            fmt == TB376FC_AUDIO_FMT_STEREO_S16) ? 1 : 0;
}

/* Fail-closed USB online detector: whenever USB is connected/configured/online
 * or SmartBattery has not yet produced a sample, report usb_online=1 so
 * cxCollapseAllowed stays strictly 0! */
static uint32_t audioReadUsbOnline(void) {
    if (&tb376fc_usb_connected != nullptr &&
        __atomic_load_n(&tb376fc_usb_connected, __ATOMIC_ACQUIRE) != 0u) {
        return 1u;
    }
    if (&tb376fc_usb_configured != nullptr &&
        __atomic_load_n(&tb376fc_usb_configured, __ATOMIC_ACQUIRE) != 0u) {
        return 1u;
    }
    if (&tb376fc_pwr_last_usb_online == nullptr || &tb376fc_pwr_update_count == nullptr) {
        return 1u;
    }
    if (__atomic_load_n(&tb376fc_pwr_update_count, __ATOMIC_ACQUIRE) == 0u) {
        return 1u;
    }
    return (__atomic_load_n(&tb376fc_pwr_last_usb_online, __ATOMIC_ACQUIRE) != 0u) ? 1u : 0u;
}

static void syncAudioT4Telemetry(const AudioRuntime *rt) {
    if (!rt) return;
    __atomic_store_n(&tb376fc_audio_t4_rpmh_active, rt->rpmhRef.voted_active, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_audio_t4_rpmh_refcount, rt->rpmhRef.refcount, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_audio_t4_rpmh_drops, rt->rpmhRef.sleep_drop_count, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_audio_t4_rpmh_revotes, rt->rpmhRef.revote_count, __ATOMIC_RELEASE);
}

/* Executes a Tier-4 Audio cx/mx/xo RPMh batch under hwLock after strict allowlist firewall check.
 * NEVER touches shared mxc.lvl (0x300a0), mmcx.lvl (0x30080), MM0 (0x50028), ldob2, or ldob4! */
static bool sendAudioT4RpmhBatchLocked(
    AudioRuntime *rt,
    const Tb376fcT4RpmhCmd *cmds,
    uint32_t count) {
    if (!rt || !tb376fc_t4_audio_rpmh_validate_batch(cmds, count)) {
        if (rt) rt->rpmhRef.firewall_blocks++;
        return false;
    }
    if (!rt->appsRsc.va &&
        !mapMmioWin(TB376FC_AUDIO_APPS_RSC_BASE, TB376FC_AUDIO_APPS_RSC_SIZE,
                    kIOMapInhibitCache, &rt->appsRsc)) {
        return false;
    }
    RpmhSimpleCmd raw[TB376FC_T4_AUDIO_RPMH_BATCH_LEN];
    for (uint32_t i = 0u; i < count; ++i) {
        raw[i].addr = cmds[i].addr;
        raw[i].data = cmds[i].data;
        raw[i].wait = (cmds[i].wait != 0u);
    }
    const bool ok = rpmhSendCmdBatch(rt->appsRsc.va, raw, count);
    if (ok) {
        IODelay(200u);
    }
    return ok;
}

static void wakeAudioWorker(void);

static bool audioRpmhAcquireLocked(AudioRuntime *rt, bool *outRevoted = nullptr) {
    if (outRevoted) *outRevoted = false;
    if (!rt) return false;
    uint32_t needRevote = 0u;
    Tb376fcT4RpmhCmd cmds[TB376FC_T4_AUDIO_RPMH_BATCH_LEN];
    uint32_t cmdCount = 0u;
    const int acq = tb376fc_t4_audio_rpmh_acquire(
        &rt->rpmhRef, audioNowMs(), &needRevote, cmds, &cmdCount);
    if (acq == 0) return false;
    if (needRevote != 0u && cmdCount > 0u) {
        const bool ok = sendAudioT4RpmhBatchLocked(rt, cmds, cmdCount);
        tb376fc_t4_audio_rpmh_commit_revote(&rt->rpmhRef, ok ? 1 : 0);
        if (ok && outRevoted) {
            *outRevoted = true;
        }
        IOLog("[tb376fc-audio-t4] rpmh revote ok=%u cx=%u mx=%u xo=%u ref=%u\n",
              ok ? 1u : 0u,
              static_cast<unsigned>(rt->rpmhRef.active_cx_lvl),
              static_cast<unsigned>(rt->rpmhRef.active_mx_lvl),
              static_cast<unsigned>(rt->rpmhRef.active_xo_lvl),
              static_cast<unsigned>(rt->rpmhRef.refcount));
    }
    syncAudioT4Telemetry(rt);
    return true;
}

static void audioRpmhReleaseLocked(AudioRuntime *rt) {
    if (!rt) return;
    (void)tb376fc_t4_audio_rpmh_release(&rt->rpmhRef, audioNowMs());
    syncAudioT4Telemetry(rt);
}

static bool audioRpmhPollSleepLocked(AudioRuntime *rt, uint32_t audioWanted, uint32_t hwBusy) {
    if (!rt) return false;
    Tb376fcAudioRpmhEnv env;
    env.a1_tier = rt->a1Tier;
    env.panel_on = audioReadPanelOn();
    env.s2idle_state = audioReadS2IdleState();
    env.usb_online = audioReadUsbOnline();
    env.audio_wanted = audioWanted;
    env.hw_busy = hwBusy;
    env.now_ms = audioNowMs();

    Tb376fcT4RpmhCmd cmds[TB376FC_T4_AUDIO_RPMH_BATCH_LEN];
    uint32_t cmdCount = 0u;
    bool revoteFailed = false;
    const uint32_t act = tb376fc_t4_audio_rpmh_poll_sleep(&rt->rpmhRef, &env, cmds, &cmdCount);
    if (act == TB376FC_T4_RPMH_ACTION_DROP && cmdCount > 0u) {
        const bool ok = sendAudioT4RpmhBatchLocked(rt, cmds, cmdCount);
        tb376fc_t4_audio_rpmh_commit_drop(&rt->rpmhRef, ok ? 1 : 0);
        IOLog("[tb376fc-audio-t4] rpmh sleep drop ok=%u cx=0 mx=0 xo=0 drops=%u\n",
              ok ? 1u : 0u, static_cast<unsigned>(rt->rpmhRef.sleep_drop_count));
    } else if (act == TB376FC_T4_RPMH_ACTION_REVOTE && cmdCount > 0u) {
        const bool ok = sendAudioT4RpmhBatchLocked(rt, cmds, cmdCount);
        tb376fc_t4_audio_rpmh_commit_revote(&rt->rpmhRef, ok ? 1 : 0);
        revoteFailed = !ok;
        IOLog("[tb376fc-audio-t4] rpmh wake revote ok=%u cx=%u usb=%u pan=%u\n",
              ok ? 1u : 0u, static_cast<unsigned>(rt->rpmhRef.active_cx_lvl),
              static_cast<unsigned>(env.usb_online), static_cast<unsigned>(env.panel_on));
    }
    syncAudioT4Telemetry(rt);
    return revoteFailed;
}

struct AudioHwAndRpmhGuard {
    AudioRuntime *rt;
    bool held;
    bool revoted;
    explicit AudioHwAndRpmhGuard(AudioRuntime *r) : rt(r), held(false), revoted(false) {
        if (rt && rt->hwLock) {
            IOLockLock(rt->hwLock);
            held = audioRpmhAcquireLocked(rt, &revoted);
        }
    }
    ~AudioHwAndRpmhGuard() {
        if (rt && rt->hwLock) {
            bool wakeAfter = revoted;
            if (held) {
                audioRpmhReleaseLocked(rt);
                wakeAfter = tb376fc_audio_rpmh_guard_should_wake(
                    rt->rpmhRef.refcount, audioReadPanelOn(), revoted);
            }
            IOLockUnlock(rt->hwLock);
            if (wakeAfter) {
                wakeAudioWorker();
            }
        }
    }
};

struct AudioChimeRpmhGuard {
    AudioRuntime *rt;
    bool held;
    explicit AudioChimeRpmhGuard(AudioRuntime *r) : rt(r), held(false) {
        if (rt && rt->hwLock) {
            IOLockLock(rt->hwLock);
            held = audioRpmhAcquireLocked(rt);
            IOLockUnlock(rt->hwLock);
        }
    }
    ~AudioChimeRpmhGuard() {
        if (rt && rt->hwLock && held) {
            IOLockLock(rt->hwLock);
            audioRpmhReleaseLocked(rt);
            IOLockUnlock(rt->hwLock);
        }
    }
};

static bool voteAdspRpmhRails(AudioRuntime *rt) {
    AudioMmioWin rsc{};
    if (!mapMmioWin(TB376FC_AUDIO_APPS_RSC_BASE, TB376FC_AUDIO_APPS_RSC_SIZE, kIOMapInhibitCache, &rsc)) {
        return false;
    }
    /* Verified live TB376FC cmd-db.txt ARC rail hlvl + LPASS->DDR BCM votes.
     * Coexistence: when Wi-Fi (tb376fc-wifi!=0) is enabled, preserve WPSS CX>=9 & SH0/MC0>=5. */
    uint32_t wifiEn = 0u;
    (void)PE_parse_boot_argn("tb376fc-wifi", &wifiEn, sizeof(wifiEn));
    const uint32_t cxLvl = (wifiEn != 0u) ? 9u : 7u;
    const uint32_t mcVote = (wifiEn != 0u) ? 0x60270005u : 0x60004001u;
    const RpmhSimpleCmd arcCmds[6] = {
        { TB376FC_AUDIO_CMDDB_CX_LVL,   cxLvl, true },
        { TB376FC_AUDIO_CMDDB_MX_LVL,   9u, true },
        { TB376FC_AUDIO_CMDDB_LCX_LVL,  6u, true },
        { TB376FC_AUDIO_CMDDB_LMX_LVL,  6u, true },
        { TB376FC_AUDIO_CMDDB_LNOC_LVL, 1u, true },
        { TB376FC_AUDIO_CMDDB_XO_LVL,   3u, true },
    };
    const RpmhSimpleCmd bcmCmds[4] = {
        { TB376FC_AUDIO_CMDDB_BCM_LP0, 0x60004001u, false },
        { TB376FC_AUDIO_CMDDB_BCM_SN0, 0x62204aafu, false },
        { TB376FC_AUDIO_CMDDB_BCM_SH0, mcVote, false },
        { TB376FC_AUDIO_CMDDB_BCM_MC0, mcVote, true  },
    };
    const bool okArc = rpmhSendCmdBatch(rsc.va, arcCmds, 6u);
    const bool okBcm = rpmhSendCmdBatch(rsc.va, bcmCmds, 4u);
    unmapMmioWin(&rsc);
    if (rt && okArc) {
        tb376fc_t4_audio_rpmh_note_boot_voted(&rt->rpmhRef, wifiEn, audioNowMs());
        syncAudioT4Telemetry(rt);
    }
    IOLog("[tb376fc-audio] step=8a rpmh_vote arc=%u bcm=%u cx=%u\n",
          okArc ? 1u : 0u, okBcm ? 1u : 0u, static_cast<unsigned>(cxLvl));
    if (rt && rt->maxStep != 0u) {
        IOSleep(80u);
    }
    return okArc && okBcm;
}

static void sendAossQmpAdspOn(const Tb376fcIpc2MmioOps *ipcMmio) {
    AudioMmioWin qmp{};
    if (!ipcMmio || !mapMmioWin(TB376FC_AUDIO_AOSS_QMP_BASE, TB376FC_AUDIO_AOSS_QMP_SIZE, kIOMapInhibitCache, &qmp)) {
        return;
    }
    const uint32_t magic = mmioRd32At(qmp.va, 0x00u);
    const uint32_t ver = mmioRd32At(qmp.va, 0x04u);
    const uint32_t mboxSize = mmioRd32At(qmp.va, 0x34u);
    const uint32_t mboxOff = mmioRd32At(qmp.va, 0x38u);
    bool ackOk = false;
    /* Hardware-verified qcom_aoss.ko QMP mailbox layout: mboxSize=0x2d8, mboxOff=0x128, msg=0x64 B */
    if (magic == TB376FC_AUDIO_AOSS_QMP_MAGIC && ver == 1u &&
        mboxSize >= 0x64u && mboxOff >= 0x3cu && mboxOff + 0x68u <= 0x400u && (mboxOff & 3u) == 0u) {
        if ((mmioRd32At(qmp.va, 0x28u) & 0xffffu) != 0xffffu) {
            mmioWr32At(qmp.va, 0x10u, mmioRd32At(qmp.va, 0x0cu));
            mmioWr32At(qmp.va, 0x24u, 0xffffu);
            (void)tb376fc_ipc2_ipcc_trigger_tx(ipcMmio, TB376FC_IPC2_IPCC_CLIENT_AOP, 0u);
            for (uint32_t i = 0u; i < 1000u && (mmioRd32At(qmp.va, 0x28u) & 0xffffu) != 0xffffu; ++i) IODelay(5u);
        }
        if ((mmioRd32At(qmp.va, 0x30u) & 0xffffu) != 0xffffu) {
            mmioWr32At(qmp.va, 0x2cu, 0xffffu);
            (void)tb376fc_ipc2_ipcc_trigger_tx(ipcMmio, TB376FC_IPC2_IPCC_CLIENT_AOP, 0u);
            for (uint32_t i = 0u; i < 1000u && (mmioRd32At(qmp.va, 0x30u) & 0xffffu) != 0xffffu; ++i) IODelay(5u);
        }
        if (!waitMmioEq(qmp.va, mboxOff, 0u, 5000u)) {
            mmioWr32At(qmp.va, mboxOff, 0u);
        }
        static const char kMsg[] = "{class: image, res: load_state, name: adsp, val: on}";
        uint8_t pkt[100];
        zeroMem(pkt, sizeof(pkt));
        copyMem(pkt, kMsg, sizeof(kMsg) - 1u);
        for (uint32_t off = 0u; off < 100u; off += 4u) {
            mmioWr32At(qmp.va, mboxOff + 4u + off, rdLe32(pkt + off));
        }
        mmioWr32At(qmp.va, mboxOff, 0x64u);
        (void)tb376fc_ipc2_ipcc_trigger_tx(ipcMmio, TB376FC_IPC2_IPCC_CLIENT_AOP, 0u);
        ackOk = waitMmioEq(qmp.va, mboxOff, 0u, 20000u);
        if (!ackOk) mmioWr32At(qmp.va, mboxOff, 0u);
    }
    unmapMmioWin(&qmp);
    IOLog("[tb376fc-audio] step=8b aoss_qmp magic=0x%x sz=0x%x off=0x%x ack=%u\n",
          static_cast<unsigned>(magic), static_cast<unsigned>(mboxSize),
          static_cast<unsigned>(mboxOff), ackOk ? 1u : 0u);
    if (gAudioRt.maxStep != 0u) {
        IOSleep(80u);
    }
}

static int xnuAdspPowerAndQmpVoteCb(void *raw) {
    AudioRuntime *rt = static_cast<AudioRuntime *>(raw);
    (void)voteAdspRpmhRails(rt);
    sendAossQmpAdspOn(tb376fc_ipc2_get_mmio_ops());
    return TB376FC_AUDIO_OK;
}

static int xnuEarlyLpiMuxCb(void *raw) {
    AudioRuntime *rt = static_cast<AudioRuntime *>(raw);
    if (!rt) return TB376FC_AUDIO_ERR_ARG;
    if (rt->lpiTlmmMuxed) return TB376FC_AUDIO_OK;
    if (!rt->lpiTlmm.va &&
        !mapMmioWin(TB376FC_AUDIO_LPI_TLMM_BASE, TB376FC_AUDIO_LPI_TLMM_SIZE, kIOMapInhibitCache, &rt->lpiTlmm)) {
        return TB376FC_AUDIO_ERR_MMIO;
    }
    uint32_t t144Pre = 0u, t144Post = 0u, g6Pre = 0u, g6Post = 0u;
    const uint64_t t144Pa = TB376FC_AUDIO_TLMM_GPIO_BASE +
                            static_cast<uint64_t>(TB376FC_AUDIO_TLMM_QUIN_TDM_FIRST) * TB376FC_AUDIO_TLMM_GPIO_STRIDE;
    const uint64_t g6Pa = TB376FC_AUDIO_LPI_TLMM_BASE + 6ull * TB376FC_AUDIO_LPI_TLMM_STRIDE;
    (void)xnuAudioRead32(rt, t144Pa, &t144Pre);
    (void)xnuAudioRead32(rt, g6Pa, &g6Pre);
    const int rc = tb376fc_audio_lpi_configure_quin_tdm(&rt->hwOps, true);
    (void)xnuAudioRead32(rt, t144Pa, &t144Post);
    (void)xnuAudioRead32(rt, g6Pa, &g6Post);
    if (rc == TB376FC_AUDIO_OK) rt->lpiTlmmMuxed = true;
    IOLog("[tb376fc-audio] step=15c early_lpi_mux rc=%d tlmm144=(0x%x->0x%x) lpi_gpio6=(0x%x->0x%x)\n",
          rc, static_cast<unsigned>(t144Pre), static_cast<unsigned>(t144Post),
          static_cast<unsigned>(g6Pre), static_cast<unsigned>(g6Post));
    if (rt->maxStep != 0u) {
        IOSleep(40u);
    }
    return rc;
}

static int safeIpcRead32(void *raw, uint64_t pa, uint32_t *outVal) {
    if (!outVal) return -1;
    if (pa >= TB376FC_IPC2_TCSR_MUTEX_BASE &&
        pa < (TB376FC_IPC2_TCSR_MUTEX_BASE + TB376FC_IPC2_TCSR_MUTEX_SIZE)) {
        *outVal = TB376FC_IPC2_TCSR_MUTEX_APPS_PID; /* SM8735P EL2 rule: NEVER touch 0x01f40000! */
        return 0;
    }
    const Tb376fcIpc2MmioOps *base = static_cast<const Tb376fcIpc2MmioOps *>(raw);
    return (base && base->read32) ? base->read32(base->ctx, pa, outVal) : -1;
}

static int safeIpcWrite32(void *raw, uint64_t pa, uint32_t val) {
    if (pa >= TB376FC_IPC2_TCSR_MUTEX_BASE &&
        pa < (TB376FC_IPC2_TCSR_MUTEX_BASE + TB376FC_IPC2_TCSR_MUTEX_SIZE)) {
        return 0; /* SM8735P EL2 rule: 0x01f43000 is Gunyah EL2 Stage-2 trapped! */
    }
    const Tb376fcIpc2MmioOps *base = static_cast<const Tb376fcIpc2MmioOps *>(raw);
    return (base && base->write32) ? base->write32(base->ctx, pa, val) : -1;
}

static void safeIpcDsb(void *raw) {
    const Tb376fcIpc2MmioOps *base = static_cast<const Tb376fcIpc2MmioOps *>(raw);
    if (base && base->dsb) base->dsb(base->ctx);
    else xnuAudioDsb(nullptr);
}

static void safeIpcUdelay(void *raw, uint32_t us) {
    const Tb376fcIpc2MmioOps *base = static_cast<const Tb376fcIpc2MmioOps *>(raw);
    if (base && base->udelay) base->udelay(base->ctx, us);
    else IODelay(us);
}

static void safeIpcCacheClean(void *raw, void *va, uint64_t pa, size_t bytes) {
    const Tb376fcIpc2MmioOps *base = static_cast<const Tb376fcIpc2MmioOps *>(raw);
    if (base && base->cache_clean) base->cache_clean(base->ctx, va, pa, bytes);
}

static Tb376fcIpc2MmioOps wrapSafeIpcMmio(const Tb376fcIpc2MmioOps *rawIpc) {
    Tb376fcIpc2MmioOps out{};
    out.ctx = const_cast<Tb376fcIpc2MmioOps *>(rawIpc);
    out.read32 = safeIpcRead32;
    out.write32 = (rawIpc && rawIpc->write32) ? safeIpcWrite32 : nullptr;
    out.dsb = safeIpcDsb;
    out.udelay = safeIpcUdelay;
    out.cache_clean = safeIpcCacheClean;
    return out;
}

static void clearWarmBootSlaveSmp2p(void *smemVirt, size_t smemBytes) {
    Tb376fcIpc2SmemSlice inSlice{};
    if (!smemVirt || smemBytes < 16384u) return;
    if (audioSmemGetPrivateItem(
            smemVirt, smemBytes, TB376FC_IPC2_SMEM_HOST_ADSP,
            TB376FC_AUDIO_SMP2P_IN_SMEM_ID, &inSlice) != TB376FC_IPC2_OK ||
        inSlice.size < 40u) {
        return;
    }
    uint8_t *hdr = static_cast<uint8_t *>(inSlice.virt);
    if (rdLe32(hdr + 0u) != TB376FC_AUDIO_SMP2P_MAGIC) return;
    const uint16_t valid = rdLe16(hdr + 14u);
    for (uint16_t i = 0u; i < valid && i < TB376FC_AUDIO_SMP2P_MAX_ENTRIES; ++i) {
        uint8_t *ent = hdr + 20u + static_cast<size_t>(i) * 20u;
        if (ent[0] == 's' && ent[1] == 'l' && ent[2] == 'a' && ent[3] == 'v' && ent[4] == 'e') {
            wrLe32(ent + 16u, 0u); /* Clear stale Android READY/FATAL bits before PAS boot */
        }
    }
    __atomic_thread_fence(__ATOMIC_RELEASE);
}

static int32_t findFreeAudioSmrSlot(
    const Tb376fcIpc2MmioOps *ipcMmio,
    uint32_t numSmrg,
    uint32_t useExids,
    int32_t skipSlot) {
    if (!ipcMmio || !ipcMmio->read32 || numSmrg <= 8u) return -1;
    /* ARM SMMUv2 GR0 SMR/S2CR window is 512 B (slots 0..127); scan 63..8 beside WiFi's (60,61)! */
    const uint32_t scanTop = (numSmrg > 64u) ? 64u : numSmrg;
    for (uint32_t s = scanTop; s > 8u; ) {
        --s;
        const int32_t si = static_cast<int32_t>(s);
        if (si == skipSlot || s == 60u || s == 61u || tb376fc_ipc2_smmu_is_smr_slot_locked(si)) {
            continue;
        }
        uint32_t smr = 0u, s2cr = 0u;
        if (ipcMmio->read32(ipcMmio->ctx, TB376FC_IPC2_SMMU_APPS_BASE + TB376FC_IPC2_SMMU_GR0_SMR_BASE + 4ull * s, &smr) != 0 ||
            ipcMmio->read32(ipcMmio->ctx, TB376FC_IPC2_SMMU_APPS_BASE + TB376FC_IPC2_SMMU_GR0_S2CR_BASE + 4ull * s, &s2cr) != 0) {
            continue;
        }
        const bool valid = (useExids != 0u) ? ((s2cr & (1u << 10)) != 0u) : ((smr & (1u << 31)) != 0u);
        if (!valid) return si;
    }
    return -1;
}

static __attribute__((noinline)) int initAndProgramAudioSmmuCb11(
    AudioRuntime *rt,
    const Tb376fcIpc2MmioOps *ipcMmio) {
    if (!rt || !ipcMmio) return TB376FC_AUDIO_ERR_ARG;
    Tb376fcIpc2SmmuBankInfo info0{}, info1{};
    int rc0 = tb376fc_ipc2_smmu_probe_bank_ro(
        ipcMmio, TB376FC_IPC2_SMMU_BANK_LPASS_PRIMARY, TB376FC_IPC2_SMMU_SID_LPASS_ION0, &info0);
    int rc1 = tb376fc_ipc2_smmu_probe_bank_ro(
        ipcMmio, TB376FC_IPC2_SMMU_BANK_LPASS_PRIMARY, TB376FC_IPC2_SMMU_SID_LPASS_ION1, &info1);
    if (rc0 != TB376FC_IPC2_OK || rc1 != TB376FC_IPC2_OK || !info0.bounds_ok) {
        return mapIpc2Rc((rc0 != TB376FC_IPC2_OK) ? rc0 : rc1);
    }

    int32_t slot0 = (info0.matched_smr_slot >= 0 && !tb376fc_ipc2_smmu_is_smr_slot_locked(info0.matched_smr_slot))
        ? info0.matched_smr_slot
        : findFreeAudioSmrSlot(ipcMmio, info0.num_smrg, info0.use_exids, -1);
    int32_t slot1 = (info1.matched_smr_slot >= 0 && info1.matched_smr_slot != slot0 &&
                     !tb376fc_ipc2_smmu_is_smr_slot_locked(info1.matched_smr_slot))
        ? info1.matched_smr_slot
        : findFreeAudioSmrSlot(ipcMmio, info0.num_smrg, info0.use_exids, slot0);

    int rc = TB376FC_AUDIO_ERR_NO_SPACE;
    if (slot0 >= 0 && slot1 >= 0 && slot0 != slot1) {
        /* Bind BOTH DT msm-audio-ion SIDs (<0x1001 0x80>, <0x1041 0x20>) to CB11 before program_bank! */
        Tb376fcIpc2SidSpec sids[2];
        sids[0].sid = TB376FC_IPC2_SMMU_SID_LPASS_ION0;
        sids[0].mask = TB376FC_IPC2_SMMU_MASK_LPASS_ION0;
        sids[0].smr_slot = slot0;
        sids[1].sid = TB376FC_IPC2_SMMU_SID_LPASS_ION1;
        sids[1].mask = TB376FC_IPC2_SMMU_MASK_LPASS_ION1;
        sids[1].smr_slot = slot1;

        rc = mapIpc2Rc(tb376fc_ipc2_smmu_domain_init(
            &rt->lpassDom, TB376FC_IPC2_SMMU_BANK_LPASS_PRIMARY, sids, 2u,
            TB376FC_IPC2_SMMU_LPASS_IOVA_START, TB376FC_IPC2_SMMU_LPASS_IOVA_END,
            rt->smmuPool.va, rt->smmuPool.pa, rt->smmuPool.bytes));
        if (rc == TB376FC_AUDIO_OK) {
            rc = tb376fc_audio_spf_session_init(&rt->spf, &rt->glink, ipcMmio, rt->a1Res.glink_gpr_lcid);
            if (rc == TB376FC_AUDIO_OK) {
                rt->spf.other_rx_fn = audioSideChannelRxCb;
                rt->spf.other_rx_ctx = rt;
            }
        }
        if (rc == TB376FC_AUDIO_OK) {
            rc = tb376fc_audio_spf_session_map_dma(
                &rt->spf, &rt->lpassDom, ipcMmio, rt->dmaBuf.pa, TB376FC_AUDIO_DEFAULT_DMA_BYTES);
        }
        if (rc == TB376FC_AUDIO_OK) {
            rc = mapIpc2Rc(tb376fc_ipc2_smmu_program_bank(ipcMmio, &rt->lpassDom));
        }
    }

    uint32_t sgfsr = 0u, cbFsr = 0u;
    uint64_t cbFar = 0ull;
    if (rt->lpassDom.hw_programmed) {
        (void)tb376fc_ipc2_smmu_check_faults_ro(
            ipcMmio, rt->lpassDom.bank, rt->lpassDom.global_pages_cached,
            rt->lpassDom.hw_page_size_cached, &sgfsr, &cbFsr, &cbFar);
    }
    IOLog("[tb376fc-audio] step=15b smmu_cb11 rc=%d smrg=%u exids=%u slots=(%d,%d) match=(%d,%d) iova=0x%llx pa=0x%llx sgfsr=0x%x fsr=0x%x\n",
          rc, static_cast<unsigned>(info0.num_smrg), static_cast<unsigned>(info0.use_exids),
          static_cast<int>(slot0), static_cast<int>(slot1),
          static_cast<int>(info0.matched_smr_slot), static_cast<int>(info1.matched_smr_slot),
          static_cast<unsigned long long>(rt->spf.dma_iova32),
          static_cast<unsigned long long>(rt->dmaBuf.pa),
          static_cast<unsigned>(sgfsr), static_cast<unsigned>(cbFsr));
    if (rt->maxStep != 0u) {
        IOSleep(80u);
    }
    return rc;
}

static int runStageA1AndA2Bringup(AudioRuntime *rt) {
    if (!rtStepLog(rt, 1u, "wait_ufs_and_ipc2", rt->pasEnabled ? 1u : 0u, 0u)) {
        rt->a1Res.stopped_by_max_step = true;
        return TB376FC_AUDIO_OK;
    }
    for (uint32_t w = 0u; w < 200u; ++w) {
        if (tb376fc_ufs_fw_ready() != 0) break;
        IOSleep(100u);
    }
    const bool ufsOnline = (tb376fc_ufs_fw_ready() != 0);
    void *mdtBuf = IOMalloc(16384u);
    if (!mdtBuf) return TB376FC_AUDIO_ERR_NO_SPACE;

    int pasSpfRc = TB376FC_AUDIO_ERR_DISABLED;
    if (rt->pasEnabled && ufsOnline && waitForIpc2Active(3000u)) {
        void *smemVirt = nullptr;
        size_t smemBytes = 0u;
        const Tb376fcIpc2MmioOps *rawIpcMmio = tb376fc_ipc2_get_mmio_ops();
        const Tb376fcIpc2SmcOps *smcOps = tb376fc_ipc2_get_smc_ops();
        if (rawIpcMmio && smcOps && tb376fc_ipc2_get_smem_region(&smemVirt, &smemBytes) == TB376FC_IPC2_OK) {
            rt->safeIpcOps = wrapSafeIpcMmio(rawIpcMmio);
            const Tb376fcIpc2MmioOps *ipcMmio = &rt->safeIpcOps;
            if (!rtStepLog(rt, 2u, "smem_clear_stale_443", smemBytes, 0u)) {
                rt->a1Res.stopped_by_max_step = true;
                IOFree(mdtBuf, 16384u);
                return TB376FC_AUDIO_OK;
            }
            clearWarmBootSlaveSmp2p(smemVirt, smemBytes);

            Tb376fcIpc2SmemPart adspPart;
            zeroMem(&adspPart, sizeof(adspPart));
            const bool hasAdspPart =
                (tb376fc_ipc2_smem_find_partition(
                    smemVirt, smemBytes, TB376FC_IPC2_SMEM_HOST_APPS,
                    TB376FC_IPC2_SMEM_HOST_ADSP, &adspPart) == TB376FC_IPC2_OK) &&
                adspPart.valid;
            IOLog("[tb376fc-audio] step=2a smem_adsp_part found=%u off=0x%x sz=0x%x unc=0x%x cac=0x%x\n",
                  hasAdspPart ? 1u : 0u,
                  static_cast<unsigned>(adspPart.offset),
                  static_cast<unsigned>(adspPart.size),
                  static_cast<unsigned>(adspPart.offset_free_uncached),
                  static_cast<unsigned>(adspPart.offset_free_cached));
            if (rt->maxStep != 0u) {
                IOSleep(80u);
            }

            Tb376fcIpc2SmemSlice s478{}, s479{}, s480{};
            const bool glinkExisted =
                (audioSmemGetPrivateItem(smemVirt, smemBytes, TB376FC_IPC2_SMEM_HOST_ADSP,
                                      TB376FC_IPC2_SMEM_ITEM_GLINK_DESC, &s478) == TB376FC_IPC2_OK) &&
                (audioSmemGetPrivateItem(smemVirt, smemBytes, TB376FC_IPC2_SMEM_HOST_ADSP,
                                      TB376FC_IPC2_SMEM_ITEM_GLINK_FIFO_0, &s479) == TB376FC_IPC2_OK);
            if (!hasAdspPart) {
                /* SMEM safety rule: NEVER fall back to XBL/TZ XPU-locked HOST_GLOBAL SMEM heap! */
                pasSpfRc = TB376FC_AUDIO_ERR_NOT_FOUND;
            } else {
                if (!rtStepLog(rt, 3u, "glink_smem_init_no_tcsr", glinkExisted ? 1u : 0u, 0u)) {
                    rt->a1Res.stopped_by_max_step = true;
                    IOFree(mdtBuf, 16384u);
                    return TB376FC_AUDIO_OK;
                }
                /* SM8735P EL2 rule: NEVER touch TCSR_MUTEX @ 0x01f43000; pass nullptr during SMEM alloc! */
                pasSpfRc = mapIpc2Rc(tb376fc_ipc2_glink_init_from_smem(
                    &rt->glink, smemVirt, smemBytes, nullptr,
                    TB376FC_IPC2_SMEM_HOST_ADSP, TB376FC_IPC2_IPCC_CLIENT_LPASS,
                    TB376FC_IPC2_IPCC_SIG_GLINK, TB376FC_IPC2_GLINK_DEFAULT_FIFO_SIZE, true));
                rt->glink.ipcc_ops = ipcMmio;
                /* Unbind rx_fifo if private item 480 does not exist yet! */
                if (audioSmemGetPrivateItem(smemVirt, smemBytes, TB376FC_IPC2_SMEM_HOST_ADSP,
                                         TB376FC_IPC2_SMEM_ITEM_GLINK_FIFO_1, &s480) != TB376FC_IPC2_OK) {
                    zeroMem(&rt->glink.rx_fifo, sizeof(rt->glink.rx_fifo));
                }
            }

            if (pasSpfRc == TB376FC_AUDIO_OK) {
                AudioContigBuf dtbMeta{}, adspMeta{};
                const size_t kStageBytes = 8u * 1024u * 1024u;
                IOBufferMemoryDescriptor *fwStageDesc = IOBufferMemoryDescriptor::withCapacity(
                    kStageBytes, kIODirectionInOut);
                if (fwStageDesc && fwStageDesc->prepare() != kIOReturnSuccess) {
                    OSSafeReleaseNULL(fwStageDesc);
                }
                StageA1FwCtx fwCtx{
                    fwStageDesc ? fwStageDesc->getBytesNoCopy() : nullptr,
                    fwStageDesc ? kStageBytes : 0u
                };
                if (allocContig36(TB376FC_AUDIO_META_SCRATCH_BYTES, &dtbMeta) &&
                    allocContig36(TB376FC_AUDIO_ADSP_META_BYTES, &adspMeta)) {
                    Tb376fcAudioStageA1Params a1p{};
                    a1p.fw_read = ufsFwReadAdapter;
                    a1p.fw_read_ctx = &fwCtx;
                    a1p.mdt_scratch_va = mdtBuf;
                    a1p.mdt_scratch_cap = 16384u;
                    a1p.meta_scratch_va = dtbMeta.va;
                    a1p.meta_scratch_pa = dtbMeta.pa;
                    a1p.meta_scratch_cap = dtbMeta.bytes;
                    a1p.adsp_meta_scratch_va = adspMeta.va;
                    a1p.adsp_meta_scratch_pa = adspMeta.pa;
                    a1p.adsp_meta_scratch_cap = adspMeta.bytes;
                    a1p.dtb_carveout_pa = TB376FC_AUDIO_DTB_CARVEOUT_PA;
                    a1p.dtb_carveout_size = TB376FC_AUDIO_DTB_CARVEOUT_SIZE;
                    a1p.adsp_carveout_pa = TB376FC_AUDIO_ADSP_CARVEOUT_PA;
                    a1p.adsp_carveout_size = TB376FC_AUDIO_ADSP_CARVEOUT_SIZE;
                    a1p.map_carveout_seg = xnuMapCarveoutSeg;
                    a1p.unmap_carveout_seg = xnuUnmapCarveoutSeg;
                    a1p.carveout_map_ctx = rt;
                    a1p.smem_virt = smemVirt;
                    a1p.smem_bytes = smemBytes;
                    a1p.ipc_mmio = ipcMmio;
                    a1p.smc_ops = smcOps;
                    a1p.glink = &rt->glink;
                    a1p.smp2p_poll_iters = 1500u;
                    a1p.smp2p_poll_delay_us = 2000u;
                    a1p.glink_poll_iters = 1500u;
                    a1p.glink_poll_delay_us = 2000u;
                    a1p.step_hook = rtStepHookCb;
                    a1p.step_ctx = rt;
                    a1p.power_vote_hook = xnuAdspPowerAndQmpVoteCb;
                    a1p.power_vote_ctx = rt;
                    a1p.pas_img_scratch = &rt->pasImg;

                    pasSpfRc = tb376fc_audio_stage_a1_bringup(&a1p, &rt->a1Res);
                    unmapMmioWin(&rt->segWin);
                } else {
                    pasSpfRc = TB376FC_AUDIO_ERR_NO_SPACE;
                }
                freeContig36(&adspMeta);
                freeContig36(&dtbMeta);
                if (fwStageDesc) {
                    fwStageDesc->complete();
                    OSSafeReleaseNULL(fwStageDesc);
                }
                if (rt->a1Res.stopped_by_max_step) {
                    IOFree(mdtBuf, 16384u);
                    return TB376FC_AUDIO_OK;
                }
            }

            if (pasSpfRc == TB376FC_AUDIO_OK) {
                rt->stageA1Done = true;
                IOLog("[tb376fc-audio] STAGE-A1 PASS dtb_segs=%u adsp_segs=%u holes=%u smp2p=0x%x glink_lcid=%u\n",
                      static_cast<unsigned>(rt->a1Res.dtb_boot.loaded_segments),
                      static_cast<unsigned>(rt->a1Res.adsp_boot.loaded_segments),
                      static_cast<unsigned>(rt->a1Res.adsp_holes_skipped),
                      static_cast<unsigned>(rt->a1Res.smp2p.slave_bits),
                      static_cast<unsigned>(rt->a1Res.glink_gpr_lcid));
                /* Allow ADSP GPR/APM to finish registering its RX callback after GLINK open. */
                IOSleep(TB376FC_AUDIO_ADSP_GPR_SETTLE_MS);

                if (!rtStepLog(rt, 15u, "smmu_cb11_and_spf_start", 0u, 0u)) {
                    rt->a1Res.stopped_by_max_step = true;
                    IOFree(mdtBuf, 16384u);
                    return TB376FC_AUDIO_OK;
                }
                if (!allocContig36(TB376FC_AUDIO_SMMU_POOL_BYTES, &rt->smmuPool) ||
                    !allocContig36(TB376FC_AUDIO_DEFAULT_DMA_BYTES, &rt->dmaBuf)) {
                    pasSpfRc = TB376FC_AUDIO_ERR_NO_SPACE;
                } else if ((pasSpfRc = initAndProgramAudioSmmuCb11(rt, ipcMmio)) == TB376FC_AUDIO_OK) {
                    /* Prepare hwOps + early LPI_TLMM hook so GPIO 6..9 mux runs BEFORE PRM_CLK & GRAPH_START. */
                    __atomic_store_n(&rt->allowWrites, true, __ATOMIC_RELEASE);
                    rt->hwOps.ctx = rt;
                    rt->hwOps.read32 = xnuAudioRead32;
                    rt->hwOps.write32 = xnuAudioWrite32;
                    rt->hwOps.dsb = xnuAudioDsb;
                    rt->hwOps.udelay = xnuAudioUdelay;
                    rt->hwOps.prefer_bitbang_i2c = true;
                    rt->spf.lpi_mux_hook = xnuEarlyLpiMuxCb;
                    rt->spf.lpi_mux_ctx = rt;
                    pasSpfRc = tb376fc_audio_spf_session_open_and_start(&rt->spf, 1000u, 2000u);
                    if (pasSpfRc == TB376FC_AUDIO_OK) {
                        tb376fc_audio_stage = static_cast<uint32_t>(TB376FC_AUDIO_STAGE_A2_SPF_OPEN);
                    }
                    uint32_t remCnt = 0u;
                    for (uint32_t c = 0u; c < TB376FC_IPC2_GLINK_MAX_CHANNELS; ++c) {
                        if (rt->glink.channels[c].allocated && rt->glink.channels[c].lcid == rt->a1Res.glink_gpr_lcid) {
                            for (uint32_t s = 0u; s < TB376FC_IPC2_GLINK_MAX_INTENTS; ++s) {
                                if (rt->glink.channels[c].remote_intents[s].in_use) remCnt += 1u;
                            }
                            break;
                        }
                    }
                    const uint32_t txTail = (rt->glink.tx_fifo.tail) ? *rt->glink.tx_fifo.tail : 0u;
                    const uint32_t txHead = (rt->glink.tx_fifo.head) ? *rt->glink.tx_fifo.head : 0u;
                    const uint32_t rxTail = (rt->glink.rx_fifo.tail) ? *rt->glink.rx_fifo.tail : 0u;
                    const uint32_t rxHead = (rt->glink.rx_fifo.head) ? *rt->glink.rx_fifo.head : 0u;
                    IOLog("[tb376fc-audio] step=15a spf rc=%d st=%u sstep=%u tx=%u rx=%u op=0x%x bst=0x%x hnd=0x%x msw=%u rem=%u\n",
                          pasSpfRc, static_cast<unsigned>(rt->spf.state), static_cast<unsigned>(rt->spf.last_step),
                          static_cast<unsigned>(rt->spf.tx_pkts), static_cast<unsigned>(rt->spf.rx_events),
                          static_cast<unsigned>(rt->spf.last_rx_opcode), static_cast<unsigned>(rt->spf.last_rx_status),
                          static_cast<unsigned>(rt->spf.mem_map_handle), static_cast<unsigned>(rt->spf.shm_addr_msw_used),
                          static_cast<unsigned>(remCnt));
                    IOLog("[tb376fc-audio] step=15a2 hc2=(%d,0x%x) hca=(%d,0x%x) clk=(%u,%u) spb=0x%x mf=(%d,%d) fifo=(%u/%u %u/%u)\n",
                          static_cast<int>(rt->spf.hw_core2_rc), static_cast<unsigned>(rt->spf.hw_core2_status),
                          static_cast<int>(rt->spf.hw_core_a6e_rc), static_cast<unsigned>(rt->spf.hw_core_a6e_status),
                          rt->spf.prm_va_core_clk_voted ? 1u : 0u, rt->spf.prm_tdm_clk_voted ? 1u : 0u,
                          static_cast<unsigned>(rt->spf.start_probe_bits),
                          static_cast<int>(rt->spf.wr_mf_cfg_rc), static_cast<int>(rt->spf.wr_mf_cmd_rc),
                          static_cast<unsigned>(txTail), static_cast<unsigned>(txHead),
                          static_cast<unsigned>(rxTail), static_cast<unsigned>(rxHead));
                    if (rt->maxStep != 0u) {
                        IOSleep(80u);
                    }
                }
            }
        }
    }

    if (pasSpfRc != TB376FC_AUDIO_OK) {
        rt->noPasFallback = true;
        IOLog("[tb376fc-audio] FALLBACK no-PAS speaker+IOAudio2 mode (pas_en=%u rc=%d smp2p=0x%x crash=%s)\n",
              rt->pasEnabled ? 1u : 0u, pasSpfRc,
              static_cast<unsigned>(rt->a1Res.smp2p.slave_bits), rt->a1Res.smp2p.crash_reason);
        IOSleep(80u);
    }

    /* LPI_TLMM mux: enable ONLY if ADSP SPF PRM is running or apss-direct=1! */
    __atomic_store_n(&rt->allowWrites, true, __ATOMIC_RELEASE);
    rt->hwOps.ctx = rt;
    rt->hwOps.read32 = xnuAudioRead32;
    rt->hwOps.write32 = xnuAudioWrite32;
    rt->hwOps.dsb = xnuAudioDsb;
    rt->hwOps.udelay = xnuAudioUdelay;
    rt->hwOps.prefer_bitbang_i2c = true;
    if ((!rt->noPasFallback || rt->apssDirectLpi) && !rt->lpiTlmmMuxed) {
        if (rt->noPasFallback && rt->apssDirectLpi) {
            (void)voteAdspRpmhRails(rt);
        }
        if (!rtStepLog(rt, 16u, "lpi_tlmm_quin_tdm_mux", TB376FC_AUDIO_LPI_TLMM_BASE, 0u)) {
            rt->a1Res.stopped_by_max_step = true;
            IOFree(mdtBuf, 16384u);
            return TB376FC_AUDIO_OK;
        }
        if (rt->lpiTlmm.va || mapMmioWin(TB376FC_AUDIO_LPI_TLMM_BASE, TB376FC_AUDIO_LPI_TLMM_SIZE, kIOMapInhibitCache, &rt->lpiTlmm)) {
            uint32_t t144Pre = 0u, t144Post = 0u, g6Pre = 0u, g6Post = 0u;
            const uint64_t t144Pa = TB376FC_AUDIO_TLMM_GPIO_BASE +
                                    static_cast<uint64_t>(TB376FC_AUDIO_TLMM_QUIN_TDM_FIRST) * TB376FC_AUDIO_TLMM_GPIO_STRIDE;
            const uint64_t g6Pa = TB376FC_AUDIO_LPI_TLMM_BASE + 6ull * TB376FC_AUDIO_LPI_TLMM_STRIDE;
            (void)xnuAudioRead32(rt, t144Pa, &t144Pre);
            (void)xnuAudioRead32(rt, g6Pa, &g6Pre);
            if (tb376fc_audio_lpi_configure_quin_tdm(&rt->hwOps, true) == TB376FC_AUDIO_OK) {
                rt->lpiTlmmMuxed = true;
            }
            (void)xnuAudioRead32(rt, t144Pa, &t144Post);
            (void)xnuAudioRead32(rt, g6Pa, &g6Post);
            IOLog("[tb376fc-audio] step=16a tlmm144=(0x%x->0x%x) lpi_gpio6=(0x%x->0x%x)\n",
                  static_cast<unsigned>(t144Pre), static_cast<unsigned>(t144Post),
                  static_cast<unsigned>(g6Pre), static_cast<unsigned>(g6Post));
            if (rt->maxStep != 0u) {
                IOSleep(80u);
            }
        }
    }

    if (!rtStepLog(rt, 17u, "aw88461_quad_acf_init", ufsOnline ? 1u : 0u, 0u)) {
        rt->a1Res.stopped_by_max_step = true;
        IOFree(mdtBuf, 16384u);
        return TB376FC_AUDIO_OK;
    }
    bool usedUfsAcf = false;
    int rc = tb376fc_audio_aw_load_acf(
        ufsOnline ? ufsFwReadAdapter : nullptr, nullptr, mdtBuf, 16384u, &rt->acf, &usedUfsAcf);
    IOFree(mdtBuf, 16384u);
    if (rc != TB376FC_AUDIO_OK) return rc;

    IOLockLock(rt->hwLock);
    tb376fc_audio_aw_set_hw_mute_lock(&rt->awState, rt->hwMuteLock);
    rc = tb376fc_audio_aw_init_from_acf(&rt->hwOps, &rt->acf, true, &rt->awState);
    if (rc == TB376FC_AUDIO_OK) {
        tb376fc_audio_aw_set_hw_mute_lock(&rt->awState, rt->hwMuteLock);
        /* Capture initial safe-muted SYSCTRL (expected 0xf353) once during init, outside PCM streaming */
        (void)tb376fc_audio_aw_read_reg16(&rt->hwOps, 0u, TB376FC_AUDIO_AW_REG_SYSCTRL, &rt->awInitSysctrl);
    }
    IOLockUnlock(rt->hwLock);
    if (rc != TB376FC_AUDIO_OK) {
        IOLog("[tb376fc-audio] STAGE-A2 AW882XX FAIL rc=%d mask=0x%x\n",
              rc, static_cast<unsigned>(rt->awState.verified_mask));
        IOSleep(80u);
        return rc;
    }
    IOLog("[tb376fc-audio] step=17a aw88461_ok mask=0x%x ufs_acf=%u aw_ctrl=0x%04x\n",
          static_cast<unsigned>(rt->awState.verified_mask), usedUfsAcf ? 1u : 0u,
          static_cast<unsigned>(rt->awInitSysctrl));
    if (rt->maxStep != 0u) {
        IOSleep(80u);
    }
    tb376fc_audio_stage = static_cast<uint32_t>(
        rt->noPasFallback ? TB376FC_AUDIO_STAGE_A2_NOPAS_OK : TB376FC_AUDIO_STAGE_A2_AW_INIT);
    rt->stageA2Done = true;

    /* IOAudio2 publish: register 24A446 Tb376fcAudio2Device for coreaudiod BEFORE first DMA prime */
    if (!rtStepLog(rt, 18u, "ioaudio2_register_attach", 0u, 0u)) {
        rt->a1Res.stopped_by_max_step = true;
        return TB376FC_AUDIO_OK;
    }
    if (tb376fc_audio_ensure_ioaudio2_registered()) {
        const OSMetaClass *meta = findMeta("Tb376fcAudio2Device");
        IOService *res = IOService::getResourceService();
        if (meta && res) {
            if (IOService *dev = OSDynamicCast(IOService, meta->alloc())) {
                if (dev->init()) {
                    dev->setName("Tb376fcAudio2Device");
                    if (dev->attach(res) && dev->start(res)) {
                        __atomic_store_n(&rt->publishedDev, dev, __ATOMIC_RELEASE);
                        tb376fc_audio_stage = static_cast<uint32_t>(
                            rt->noPasFallback ? TB376FC_AUDIO_STAGE_A2_NOPAS_OK
                                              : TB376FC_AUDIO_STAGE_A2_IOAUDIO2);
                    } else {
                        if (dev->getProvider() == res) dev->detach(res);
                        dev->release();
                    }
                } else {
                    dev->release();
                }
            }
        }
    }

    if (!rt->noPasFallback) {
        if (!rtStepLog(rt, 19u, "spf_prime_dma_v2", rt->spf.dma_iova32, rt->spf.shm_addr_msw_used)) {
            rt->a1Res.stopped_by_max_step = true;
            return TB376FC_AUDIO_OK;
        }
        zeroMem(rt->tdmOutBuf, sizeof(rt->tdmOutBuf));
        IOLockLock(rt->hwLock);
        const int prc0 = submitDmaPeriodLocked(rt, rt->tdmOutBuf);
        const int prc1 = submitDmaPeriodLocked(rt, rt->tdmOutBuf);
        IOLockUnlock(rt->hwLock);
        IOSleep(20u);
        IOLockLock(rt->hwLock);
        uint32_t doneDelta = 0u;
        (void)tb376fc_audio_spf_session_poll_done(&rt->spf, &doneDelta);
        IOLockUnlock(rt->hwLock);
        uint32_t sgfsr = 0u, cbFsr = 0u;
        uint64_t cbFar = 0ull;
        if (rt->lpassDom.hw_programmed) {
            (void)tb376fc_ipc2_smmu_check_faults_ro(
                &rt->safeIpcOps, rt->lpassDom.bank, rt->lpassDom.global_pages_cached,
                rt->lpassDom.hw_page_size_cached, &sgfsr, &cbFsr, &cbFar);
        }
        IOLog("[tb376fc-audio] step=19a prime rc=(%d,%d) sub=%u done=%u done_st=0x%x rx=%u rx_op=0x%x w0=0x%x w1=0x%x sgfsr=0x%x cb11_fsr=0x%x far=0x%llx\n",
              prc0, prc1, static_cast<unsigned>(rt->spf.submitted_buffers),
              static_cast<unsigned>(rt->spf.completed_buffers),
              static_cast<unsigned>(rt->spf.last_done_status),
              static_cast<unsigned>(rt->spf.rx_events),
              static_cast<unsigned>(rt->spf.last_rx_opcode),
              static_cast<unsigned>(rt->spf.last_rx_word0),
              static_cast<unsigned>(rt->spf.last_rx_word1),
              static_cast<unsigned>(sgfsr), static_cast<unsigned>(cbFsr),
              static_cast<unsigned long long>(cbFar));
        if (rt->maxStep != 0u) {
            IOSleep(80u);
        }
        if (sgfsr != 0u || tb376fc_ipc2_smmu_fsr_has_fault(cbFsr)) {
            (void)__atomic_fetch_add(&tb376fc_audio_smmu_faults, 1u, __ATOMIC_RELAXED);
            rt->noPasFallback = true;
            tb376fc_audio_stage = static_cast<uint32_t>(TB376FC_AUDIO_STAGE_A2_NOPAS_OK);
        } else if (rt->spfQuiesceEnabled) {
            /* Quiesce SPF graph after boot prime (EOS -> STOP -> FLUSH) so
             * SG_PLAYBACK/SG_TDM_DEV accumulate 0 idle underruns between boot and sid=1! */
            for (uint32_t d = 0u; d < 12u; ++d) {
                IOLockLock(rt->hwLock);
                uint32_t remDone = 0u;
                (void)tb376fc_audio_spf_session_poll_done(&rt->spf, &remDone);
                const uint32_t remFlt = tb376fc_audio_pump_in_flight(&rt->spf);
                IOLockUnlock(rt->hwLock);
                if (remFlt == 0u) break;
                IOSleep(2u);
            }
            IOLockLock(rt->hwLock);
            const int qrc = tb376fc_audio_spf_stream_quiesce(&rt->spf, &rt->spfDiag, 250u, 200u);
            IOLockUnlock(rt->hwLock);
            IOLog("[tb376fc-audio-st4] boot q=%u qrc=%d rc=%d,%d,%d st=%x,%x dn=%u/%u/%u\n",
                  static_cast<unsigned>(rt->spfDiag.graph_quiesced), qrc,
                  static_cast<int>(rt->spfDiag.eos_rc),
                  static_cast<int>(rt->spfDiag.stop_rc),
                  static_cast<int>(rt->spfDiag.flush_rc),
                  static_cast<unsigned>(rt->spfDiag.stop_status),
                  static_cast<unsigned>(rt->spfDiag.flush_status),
                  static_cast<unsigned>(rt->spfDiag.done_count),
                  static_cast<unsigned>(rt->spfDiag.done_err_count),
                  static_cast<unsigned>(rt->spfDiag.done_ooo_count));
            if (rt->maxStep != 0u) {
                IOSleep(40u);
            }
        }
    }

    IOLog("[tb376fc-audio] STAGE-A2 PASS nopas=%u aw_mask=0x%x aw_ctrl=0x%04x ufs_acf=%u apm=0x%x prm=0x%x iova=0x%llx ioaudio2=%u\n",
          rt->noPasFallback ? 1u : 0u,
          static_cast<unsigned>(rt->awState.verified_mask),
          static_cast<unsigned>(rt->awInitSysctrl),
          usedUfsAcf ? 1u : 0u,
          static_cast<unsigned>(rt->spf.apm_port), static_cast<unsigned>(rt->spf.prm_port),
          static_cast<unsigned long long>(rt->spf.dma_iova32),
          static_cast<unsigned>(tb376fc_audio_ioaudio2_registered));
    if (rt->maxStep != 0u) {
        IOSleep(80u);
    }
    return TB376FC_AUDIO_OK;
}

struct ChimePumpCtx {
    Tb376fcAudioToneGen *gen;
    Tb376fcAudioDspLimiter *lim;
    uint32_t trailingSilencePeriods;
};

static bool chimePumpRenderCb(void *raw, int32_t *dstTdm32, uint32_t periodFrames) {
    ChimePumpCtx *c = static_cast<ChimePumpCtx *>(raw);
    if (!c || !c->gen || !dstTdm32) return false;
    if (c->gen->rendered_frames < c->gen->total_frames) {
        (void)tb376fc_audio_tone_render_tdm32(c->gen, c->lim, dstTdm32, periodFrames);
        return true;
    }
    if (c->trailingSilencePeriods > 0u) {
        zeroMem(dstTdm32, static_cast<size_t>(periodFrames) * TB376FC_AUDIO_FRAME_BYTES_TDM32);
        c->trailingSilencePeriods -= 1u;
        return true;
    }
    return false;
}

static uint32_t qaElapsedMs(uint64_t startTicks, uint64_t nowTicks) {
    if (nowTicks <= startTicks) return 0u;
    uint64_t ns = 0ull;
    absolutetime_to_nanoseconds(nowTicks - startTicks, &ns);
    return static_cast<uint32_t>(ns / 1000000ull);
}

static void qaLogReport(const Tb376fcAudioQaState *qa, uint32_t durMs) {
    if (!qa) return;
    char tl[kTb376fcAudioQaBuckets + 1u];
    tb376fcAudioQaFormatTimeline(qa, tl);
    const uint32_t avgAbs = tb376fcAudioQaMeanAbs(qa);
    IOLog("[tb376fc-audio-qa] sid=%u dur_ms=%u aw_on=%u ca_nz=%d dma_nz=%d r04=0x%x r05=0x%x p=%u nz=%u drop=%u ufln=%u max=%u avg=%u ch=%u/%u/%u/%u m=%u\n",
          static_cast<unsigned>(qa->sid),
          static_cast<unsigned>(durMs),
          static_cast<unsigned>(qa->t_aw_on_ms),
          static_cast<int>(qa->t_first_ca_nz_ms),
          static_cast<int>(qa->t_first_dma_nz_ms),
          static_cast<unsigned>(qa->aw_r04),
          static_cast<unsigned>(qa->aw_r05),
          static_cast<unsigned>(qa->periods_2s),
          static_cast<unsigned>(qa->nz_periods_2s),
          static_cast<unsigned>(qa->dropout_2s),
          static_cast<unsigned>(qa->underruns_2s),
          static_cast<unsigned>(qa->max_abs),
          static_cast<unsigned>(avgAbs),
          static_cast<unsigned>(qa->ch_nz[0]),
          static_cast<unsigned>(qa->ch_nz[1]),
          static_cast<unsigned>(qa->ch_nz[2]),
          static_cast<unsigned>(qa->ch_nz[3]),
          static_cast<unsigned>(qa->mat_code));
    IOLog("[tb376fc-audio-tl] sid=%u tl=%s pre=%u caz=%u pz=%u lead=%d..%d zt=%u/%u tdm=%u/%u/%u/%u\n",
          static_cast<unsigned>(qa->sid),
          tl,
          static_cast<unsigned>(qa->t_pre_ms),
          static_cast<unsigned>(qa->ca_zeros_2s),
          static_cast<unsigned>(qa->partial_zero_2s),
          static_cast<int>(qa->has_lead ? qa->min_lead_ms : -1),
          static_cast<int>(qa->has_lead ? qa->max_lead_ms : -1),
          static_cast<unsigned>(qa->zt_wraps),
          static_cast<unsigned>(qa->zt_defer),
          static_cast<unsigned>(qa->tdm_nz[0]),
          static_cast<unsigned>(qa->tdm_nz[1]),
          static_cast<unsigned>(qa->tdm_nz[2]),
          static_cast<unsigned>(qa->tdm_nz[3]));
    if (qa->dropout_2s > 0u || qa->partial_zero_2s > 0u) {
        IOLog("[tb376fc-audio-dx] sid=%u p0=%d fd=%d ln=%u l0=%d ld=%d lr=%d rpk=%u m=%s\n",
              static_cast<unsigned>(qa->sid),
              static_cast<int>(qa->dx_first_nz_pidx),
              static_cast<int>(qa->dx_first_fault_pidx),
              static_cast<unsigned>(qa->dx_last_nz_pidx),
              static_cast<int>(qa->dx_lead_p0),
              static_cast<int>(qa->dx_lead_fault),
              static_cast<int>(qa->dx_lead_resume),
              static_cast<unsigned>(qa->dx_raw_peak_after_fault),
              (qa->dx_map_len > 0u) ? qa->dx_map : "-");
    }
}

static void hbLogReport(const Tb376fcAudioHbSnapshot *snap) {
    if (!snap) return;
    IOLog("[tb376fc-audio-hb] sid=%u s=%u drop=%u ufln=%u zt=%u/%u lead=%d..%d skew=%d nz=%u%% abs=%u cal=%u\n",
          static_cast<unsigned>(snap->sid),
          static_cast<unsigned>(snap->elapsed_sec),
          static_cast<unsigned>(snap->total_drop),
          static_cast<unsigned>(snap->ufln),
          static_cast<unsigned>(snap->zt_pub),
          static_cast<unsigned>(snap->zt_def),
          static_cast<int>(snap->lead_min_ms),
          static_cast<int>(snap->lead_max_ms),
          static_cast<int>(snap->skew_ppm),
          static_cast<unsigned>(snap->nz_pct),
          static_cast<unsigned>(snap->prime_absorbed),
          static_cast<unsigned>(snap->wrap1_calibrated));
}

static void startupTraceLogReport(Tb376fcAudioStartupTrace *st) {
    if (!st || st->active == 0u || st->logged != 0u) return;
    st->logged = 1u;
    const int32_t nz0 = (st->ca_first_nz_frame == TB376FC_AUDIO_ST_INVALID_FRAME)
        ? -1
        : static_cast<int32_t>(st->ca_first_nz_frame);
    IOLog("[tb376fc-audio-st1] sid=%u wk=%u dt=%u,%u,%u,%u,%u,%u,%u,%u am=0x%x bm=%u nz0=%d op0=%u wg=%u wu=%u geo=%u/%u/%u\n",
          static_cast<unsigned>(st->sid),
          static_cast<unsigned>(st->wake_delay_us),
          static_cast<unsigned>(st->comp_dt_us[0]),
          static_cast<unsigned>(st->comp_dt_us[1]),
          static_cast<unsigned>(st->comp_dt_us[2]),
          static_cast<unsigned>(st->comp_dt_us[3]),
          static_cast<unsigned>(st->comp_dt_us[4]),
          static_cast<unsigned>(st->comp_dt_us[5]),
          static_cast<unsigned>(st->comp_dt_us[6]),
          static_cast<unsigned>(st->comp_dt_us[7]),
          static_cast<unsigned>(st->abs_mask),
          static_cast<unsigned>(st->batch_max),
          static_cast<int>(nz0),
          static_cast<unsigned>(st->ca_first_outpos),
          static_cast<unsigned>(st->wr_max_gap_ms),
          static_cast<unsigned>(st->wr_updates_2s),
          static_cast<unsigned>(st->safety_offset),
          static_cast<unsigned>(st->out_latency),
          static_cast<unsigned>(st->ring_frames));
    if (st->wrap_count > 0u) {
        IOLog("[tb376fc-audio-st2] sid=%u w1=%u/%u/%d/%u/%d w2=%u/%u/%d/%u/%d w3=%u/%u/%d/%u/%d\n",
              static_cast<unsigned>(st->sid),
              static_cast<unsigned>(st->wraps[0].sample_time),
              static_cast<unsigned>(st->wraps[0].delta_host_us),
              static_cast<int>(st->wraps[0].obs_margin_us),
              static_cast<unsigned>(st->wraps[0].read_idx),
              static_cast<int>(st->wraps[0].lead_frames),
              static_cast<unsigned>(st->wraps[1].sample_time),
              static_cast<unsigned>(st->wraps[1].delta_host_us),
              static_cast<int>(st->wraps[1].obs_margin_us),
              static_cast<unsigned>(st->wraps[1].read_idx),
              static_cast<int>(st->wraps[1].lead_frames),
              static_cast<unsigned>(st->wraps[2].sample_time),
              static_cast<unsigned>(st->wraps[2].delta_host_us),
              static_cast<int>(st->wraps[2].obs_margin_us),
              static_cast<unsigned>(st->wraps[2].read_idx),
              static_cast<int>(st->wraps[2].lead_frames));
    }
    if (st->wrap_count > 3u) {
        IOLog("[tb376fc-audio-st3] sid=%u w4=%u/%u/%d/%u/%d w5=%u/%u/%d/%u/%d w6=%u/%u/%d/%u/%d\n",
              static_cast<unsigned>(st->sid),
              static_cast<unsigned>(st->wraps[3].sample_time),
              static_cast<unsigned>(st->wraps[3].delta_host_us),
              static_cast<int>(st->wraps[3].obs_margin_us),
              static_cast<unsigned>(st->wraps[3].read_idx),
              static_cast<int>(st->wraps[3].lead_frames),
              static_cast<unsigned>(st->wraps[4].sample_time),
              static_cast<unsigned>(st->wraps[4].delta_host_us),
              static_cast<int>(st->wraps[4].obs_margin_us),
              static_cast<unsigned>(st->wraps[4].read_idx),
              static_cast<int>(st->wraps[4].lead_frames),
              static_cast<unsigned>(st->wraps[5].sample_time),
              static_cast<unsigned>(st->wraps[5].delta_host_us),
              static_cast<int>(st->wraps[5].obs_margin_us),
              static_cast<unsigned>(st->wraps[5].read_idx),
              static_cast<int>(st->wraps[5].lead_frames));
    }
}

static void st4SampleAwDiagLocked(AudioRuntime *rt, uint32_t slot) {
    if (!rt || rt->noPasFallback || __atomic_load_n(&rt->hwMuteLock, __ATOMIC_ACQUIRE)) return;
    if (!rt->streamHwOn && !rt->awState.powered_on) return;
    uint32_t probeCh = 0u;
    for (uint32_t c = 0u; c < TB376FC_AUDIO_AW_CHANNELS; ++c) {
        if ((rt->awState.verified_mask & (1u << c)) != 0u) {
            probeCh = c;
            break;
        }
    }
    uint16_t sysst = 0u, sysint = 0u;
    if (tb376fc_audio_aw_read_diag_ch(&rt->hwOps, probeCh, &sysst, &sysint) == TB376FC_AUDIO_OK) {
        tb376fc_audio_st4_win_note_aw(&rt->st4Win, slot, sysst, sysint);
    }
}

static void st4LogReport(const AudioRuntime *rt, const char *tag) {
    if (!rt) return;
    const Tb376fcAudioSpfDiag *sd = &rt->spfDiag;
    const Tb376fcAudioDownstreamWin *w = &rt->st4Win;
    const uint32_t minFlt = (w->p256_periods > 0u) ? w->p256_min_in_flight : 0u;
    const uint16_t stB = w->aw_sampled_4s ? w->aw_sysst_4s : w->aw_sysst_stop;
    const uint16_t inB = w->aw_sampled_4s ? w->aw_sysint_4s : w->aw_sysint_stop;
    IOLog("[tb376fc-audio-st4] sid=%u %s q=%u/%u rc=%d,%d,%d,%d,%d dn=%u/%u/%x/%u w256=%u/%u/%u/%u/%u aw=%x,%x/%x,%x\n",
          static_cast<unsigned>(w->sid), tag ? tag : "?",
          static_cast<unsigned>(sd->stream_cycles),
          static_cast<unsigned>(sd->graph_quiesced),
          static_cast<int>(sd->eos_rc), static_cast<int>(sd->stop_rc),
          static_cast<int>(sd->flush_rc), static_cast<int>(sd->prep_rc),
          static_cast<int>(sd->start_rc),
          static_cast<unsigned>(sd->done_count),
          static_cast<unsigned>(sd->done_err_count),
          static_cast<unsigned>(sd->done_last_err),
          static_cast<unsigned>(sd->done_ooo_count),
          static_cast<unsigned>(w->p256_periods),
          static_cast<unsigned>(w->p256_max_dt_us),
          static_cast<unsigned>(w->p256_max_batch),
          static_cast<unsigned>(minFlt),
          static_cast<unsigned>(w->p256_dt_gt20ms),
          static_cast<unsigned>(w->aw_sysst_1s),
          static_cast<unsigned>(w->aw_sysint_1s),
          static_cast<unsigned>(stB),
          static_cast<unsigned>(inB));
}

static void waitForFreeDmaSlot(AudioRuntime *rt) {
    if (!rt || !rt->hwLock) return;
    for (uint32_t w = 0u; w < 10u; ++w) {
        IOLockLock(rt->hwLock);
        uint32_t doneDelta = 0u;
        (void)tb376fc_audio_spf_session_poll_done(&rt->spf, &doneDelta);
        const uint32_t flt = tb376fc_audio_pump_in_flight(&rt->spf);
        IOLockUnlock(rt->hwLock);
        if (flt < TB376FC_AUDIO_DMA_PERIOD_SLOTS ||
            __atomic_load_n(&rt->engineWanted, __ATOMIC_ACQUIRE)) {
            return;
        }
        IOSleep(TB376FC_AUDIO_PUMP_POLL_MS);
    }
}

static bool workerPrimeSilentRenderCb(void *raw, int32_t *dstTdm32, uint32_t periodFrames) {
    AudioRuntime *rt = static_cast<AudioRuntime *>(raw);
    if (!rt || !dstTdm32 ||
        !__atomic_load_n(&rt->engineWanted, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&rt->engineSeed, __ATOMIC_ACQUIRE) != rt->activePumpSeed) {
        return false;
    }
    zeroMem(dstTdm32, static_cast<size_t>(periodFrames) * TB376FC_AUDIO_FRAME_BYTES_TDM32);
    return true;
}

static Tb376fcAudioTap *ensureAudioTap(AudioRuntime *rt) {
    if (!rt) return nullptr;
    IOLock *lk = __atomic_load_n(&rt->tapLock, __ATOMIC_ACQUIRE);
    if (!lk) {
        IOLock *freshLk = IOLockAlloc();
        if (!freshLk) return nullptr;
        IOLock *expLk = nullptr;
        if (!__atomic_compare_exchange_n(&rt->tapLock, &expLk, freshLk, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            IOLockFree(freshLk);
            lk = expLk;
        } else {
            lk = freshLk;
        }
    }
    Tb376fcAudioTap *tp = __atomic_load_n(&rt->tap, __ATOMIC_ACQUIRE);
    if (tp) return tp;
    Tb376fcAudioTap *fresh = static_cast<Tb376fcAudioTap *>(IOMallocData(sizeof(Tb376fcAudioTap)));
    if (!fresh) return nullptr;
    zeroMem(fresh, sizeof(Tb376fcAudioTap));
    IOLockLock(lk);
    Tb376fcAudioTap *cur = __atomic_load_n(&rt->tap, __ATOMIC_ACQUIRE);
    if (!cur) {
        __atomic_store_n(&rt->tap, fresh, __ATOMIC_RELEASE);
        cur = fresh;
        fresh = nullptr;
    }
    IOLockUnlock(lk);
    if (fresh) {
        IOFreeData(fresh, sizeof(Tb376fcAudioTap));
    }
    return cur;
}

static bool workerPumpRenderCb(void *raw, int32_t *dstTdm32, uint32_t periodFrames) {
    AudioRuntime *rt = static_cast<AudioRuntime *>(raw);
    if (!rt || !dstTdm32 ||
        !__atomic_load_n(&rt->engineWanted, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&rt->engineSeed, __ATOMIC_ACQUIRE) != rt->activePumpSeed) {
        return false;
    }
    const size_t pBytes = static_cast<size_t>(periodFrames) * TB376FC_AUDIO_FRAME_BYTES_TDM32;
    /* AUD-ZT-01: Refill absorbed early ADSP FIFO completions with silence so hwReadCursor
     * stays strictly 1:1 locked to ZeroTimeStamp (hwPlayed) without advancing CoreAudio read! */
    if (rt->primeSilentQuota > 0u) {
        rt->primeSilentQuota -= 1u;
        zeroMem(dstTdm32, pBytes);
        return true;
    }
    rt->streamPeriodsConsumed += 1ull;
    zeroMem(rt->rawPcmBuf, pBytes);
    IOLock *ringLk = ensureAudioRingLock(rt);
    if (ringLk) IOLockLock(ringLk);
    Tb376fcAudioPcmRing *ring = __atomic_load_n(&rt->devRing, __ATOMIC_ACQUIRE);
    Tb376fcAudioDspLimiter *lim = __atomic_load_n(&rt->devLimiter, __ATOMIC_ACQUIRE);
    uint64_t *nzCtr = __atomic_load_n(&rt->devNonZeroFrames, __ATOMIC_ACQUIRE);
    const Tb376fcAudioPcmFormat devFmt = __atomic_load_n(&rt->devFmt, __ATOMIC_ACQUIRE);
    const uint64_t readStartCursor = rt->hwReadCursor;
    uint32_t nzNow = 0u;
    bool caNonZero = false;
    if (ring && ring->buf && ring->capacity_frames >= periodFrames) {
        if (tb376fc_audio_ring_avail_read(ring) > 0u) {
            const uint32_t rd = tb376fc_audio_ring_read_frames(ring, rt->rawPcmBuf, periodFrames);
            const size_t scanBytes = static_cast<size_t>(rd) * ring->frame_bytes;
            const size_t limBytes = (scanBytes <= pBytes) ? scanBytes : pBytes;
            for (size_t i = 0u; i < limBytes; ++i) {
                if (rt->rawPcmBuf[i] != 0u) {
                    caNonZero = true;
                    break;
                }
            }
        } else {
            /* IOAudio2 mmap circular ring: read & erase-behind at monotonic hwReadCursor */
            nzNow = tb376fc_audio_ioa2_consume_period(
                ring->buf, ring->capacity_frames, ring->frame_bytes,
                &rt->hwReadCursor, rt->rawPcmBuf, periodFrames, nzCtr);
            caNonZero = (nzNow > 0u);
        }
    }
    if (caNonZero) {
        rt->ringZeroed = false;
        if (rt->stTrace.active != 0u &&
            rt->stTrace.ca_first_nz_frame == TB376FC_AUDIO_ST_INVALID_FRAME) {
            uint32_t firstOff = 0u;
            if (ring && ring->frame_bytes == TB376FC_AUDIO_FRAME_BYTES_TDM32) {
                const uint32_t *w32 = reinterpret_cast<const uint32_t *>(rt->rawPcmBuf);
                for (uint32_t f = 0u; f < periodFrames; ++f) {
                    const uint32_t b = f * 4u;
                    if ((w32[b] | w32[b + 1u] | w32[b + 2u] | w32[b + 3u]) != 0u) {
                        firstOff = f;
                        break;
                    }
                }
            }
            volatile Tb376fcAudioIoAudio2EngineStatus *stNz =
                __atomic_load_n(&rt->devStatus, __ATOMIC_ACQUIRE);
            tb376fc_audio_st_note_first_nz(
                &rt->stTrace, readStartCursor + static_cast<uint64_t>(firstOff),
                stNz ? stNz->output_position : 0ull);
        }
    }
    const uint32_t gainQ15 = __atomic_load_n(&rt->targetGainQ15, __ATOMIC_ACQUIRE);
    const bool userMuted = __atomic_load_n(&rt->targetMuted, __ATOMIC_ACQUIRE);
    const bool dspRampReady = __atomic_load_n(&rt->dspRampReady, __ATOMIC_ACQUIRE);
    const int32_t *rawS32 = (devFmt == TB376FC_AUDIO_FMT_S32_LE)
        ? reinterpret_cast<const int32_t *>(rt->rawPcmBuf)
        : nullptr;
    if (lim) {
        tb376fc_audio_dsp_set_gain_q15(lim, gainQ15);
        /* AUD-RAMP-01: Hold DSP muted until AW88461 Phase 3 HMUTE release completes so the
         * 20 ms Q15 soft ramp-in executes cleanly into unmuted amps instead of while muted! */
        tb376fc_audio_dsp_set_mute(lim, userMuted || (gainQ15 == 0u) || !dspRampReady, false);
        (void)tb376fc_audio_dsp_process_to_tdm32(lim, rt->rawPcmBuf, devFmt, dstTdm32, periodFrames);
        /* AUD-ORIENT-01: Map stereo [L, R, 0, 0] (or 4-ch Quad) onto all 4 physical AW88461 TDM slots
         * according to live IMU planar orientation with glitch-free 20 ms Q15 crossfade! */
        tb376fc_audio_matrix_apply_tdm32(
            &rt->mat, dstTdm32, rawS32, periodFrames,
            audioReadImuOrient(), isPreExpandedStereoFmt(devFmt));
    } else {
        zeroMem(dstTdm32, pBytes);
    }
    volatile Tb376fcAudioIoAudio2EngineStatus *stSnap =
        __atomic_load_n(&rt->devStatus, __ATOMIC_ACQUIRE);
    const uint64_t outPosSnap = stSnap ? stSnap->output_position : 0ull;
    if (ringLk) IOLockUnlock(ringLk);

    if (rt->qa.active) {
        tb376fcAudioQaNoteMatrix(&rt->qa, tb376fc_audio_matrix_qa_code(&rt->mat));
        tb376fcAudioQaObservePeriodEx(
            &rt->qa, dstTdm32, rawS32, periodFrames, TB376FC_AUDIO_CHANNELS,
            caNonZero, qaElapsedMs(rt->qa.start_ticks, mach_absolute_time()));
        if (stSnap) {
            tb376fcAudioQaNoteWriteLead(&rt->qa, outPosSnap, rt->hwReadCursor, caNonZero);
        }
    }
    if (rt->hb.active != 0u) {
        tb376fc_audio_hb_observe_period(
            &rt->hb, caNonZero ? 1 : 0, outPosSnap, rt->hwReadCursor);
    }
    Tb376fcAudioTap *tp = __atomic_load_n(&rt->tap, __ATOMIC_ACQUIRE);
    IOLock *tpLk = __atomic_load_n(&rt->tapLock, __ATOMIC_ACQUIRE);
    if (tp && tpLk && tb376fc_audio_tap_needs_work(tp) != 0) {
        const uint64_t tapNow = mach_absolute_time();
        const uint32_t cb = (rt->tapTickPeriodIdx == 0u) ? rt->tapTickCompBatch : 0u;
        const uint32_t inFlt = rt->noPasFallback
            ? TB376FC_T4_AUDIO_STEADY_PREFILL
            : tb376fc_audio_pump_in_flight(&rt->spf);
        const uint32_t slot3 = static_cast<uint32_t>(
            (rt->dmaPeriodSlot + rt->tapTickPeriodIdx) & 7u);
        uint16_t tFlags = static_cast<uint16_t>(slot3 << TB376FC_AUDIO_TAP_FLAG_SLOT_SHIFT);
        if (dspRampReady) tFlags |= TB376FC_AUDIO_TAP_FLAG_DSP_READY;
        if (rt->tapTickAwOn != 0u) tFlags |= TB376FC_AUDIO_TAP_FLAG_AW_ON;
        if (rt->tapTickPeriodIdx == 0u && rt->tapTickAbsorbed != 0u) {
            tFlags |= TB376FC_AUDIO_TAP_FLAG_ABSORBED;
        }
        if (rt->tapTickPeriodIdx == 0u && rt->tapTickUnderruns > rt->tapTickPrevUnderruns) {
            tFlags |= TB376FC_AUDIO_TAP_FLAG_UNDERRUN;
        }
        const uint64_t opTap = outPosSnap;
        IOLockLock(tpLk);
        tb376fc_audio_tap_record_period(
            tp, dstTdm32, rawS32, periodFrames, tapNow, cb, inFlt,
            opTap, rt->hwReadCursor, caNonZero ? 1 : 0, tFlags,
            rt->zt.prime_absorbed, rt->tapTickUnderruns);
        IOLockUnlock(tpLk);
        rt->tapTickPeriodIdx += 1u;
    }
    if (rt->st4Win.active != 0u) {
        const uint64_t obsNow = mach_absolute_time();
        const uint32_t obsCb = (rt->st4TickPeriodIdx == 0u) ? rt->tapTickCompBatch : 0u;
        const uint32_t obsFlt = rt->noPasFallback
            ? TB376FC_T4_AUDIO_STEADY_PREFILL
            : tb376fc_audio_pump_in_flight(&rt->spf);
        const uint32_t obsAct = tb376fc_audio_st4_win_observe_period(
            &rt->st4Win, obsNow, obsCb, obsFlt);
        if ((obsAct & TB376FC_AUDIO_OBS_SAMPLE_AW_1S) != 0u) {
            rt->st4AwProbePending = 1u;
        } else if ((obsAct & TB376FC_AUDIO_OBS_SAMPLE_AW_4S) != 0u) {
            rt->st4AwProbePending = 2u;
        }
        rt->st4TickPeriodIdx += 1u;
    }
    if (nzNow > 0u && !rt->firstNzLogged) {
        rt->firstNzLogged = true;
        IOLog("[tb376fc-audio] live PCM active nz=%u q15=%u vol=%u mut=%u\n",
              static_cast<unsigned>(nzNow),
              static_cast<unsigned>(gainQ15),
              static_cast<unsigned>(__atomic_load_n(&rt->targetVolPct, __ATOMIC_RELAXED)),
              userMuted ? 1u : 0u);
    }
    return true;
}

static bool strEqZ(const char *a, const char *b, size_t maxLen) {
    if (!a || !b) return false;
    for (size_t i = 0u; i < maxLen; ++i) {
        if (a[i] != b[i]) return false;
        if (a[i] == '\0') return true;
    }
    return true;
}

static Tb376fcIpc2GlinkChannel *findGlinkChByNameRt(Tb376fcIpc2GlinkTransport *glink, const char *name) {
    if (!glink || !name) return nullptr;
    for (uint32_t i = 0u; i < TB376FC_IPC2_GLINK_MAX_CHANNELS; ++i) {
        if (glink->channels[i].allocated &&
            strEqZ(glink->channels[i].name, name, TB376FC_IPC2_GLINK_MAX_NAME)) {
            return &glink->channels[i];
        }
    }
    return nullptr;
}

static Tb376fcIpc2GlinkChannel *findGlinkChByLcidRt(Tb376fcIpc2GlinkTransport *glink, uint16_t lcid) {
    if (!glink || lcid == 0u) return nullptr;
    for (uint32_t i = 0u; i < TB376FC_IPC2_GLINK_MAX_CHANNELS; ++i) {
        if (glink->channels[i].allocated && glink->channels[i].lcid == lcid) {
            return &glink->channels[i];
        }
    }
    return nullptr;
}

static bool chHasRemoteIntentRt(const Tb376fcIpc2GlinkTransport *glink, const Tb376fcIpc2GlinkChannel *ch, uint32_t need) {
    if (!glink || !ch) return false;
    const bool intentless = (glink->smem_virt == nullptr) &&
                            ((glink->negotiated_features & TB376FC_IPC2_GLINK_FEAT_INTENTLESS) != 0u);
    if (intentless) return true;
    for (uint32_t s = 0u; s < TB376FC_IPC2_GLINK_MAX_INTENTS; ++s) {
        if (ch->remote_intents[s].in_use && ch->remote_intents[s].size >= need) {
            return true;
        }
    }
    return false;
}

}  // namespace

extern "C" int tb376fc_audio_play_chime(uint32_t duration_ms) {
    if (!__atomic_load_n(&gAudioRtPtr, __ATOMIC_ACQUIRE)) return TB376FC_AUDIO_ERR_NOT_READY;
    if (!gAudioRt.stageA2Done || !gAudioRt.hwLock) return TB376FC_AUDIO_ERR_NOT_READY;
    if (__atomic_load_n(&gAudioRt.hwMuteLock, __ATOMIC_ACQUIRE)) {
        return TB376FC_AUDIO_OK; /* Silent safety switch (hw-mute=1): strictly 0 sound / 0 AW unmute. */
    }
    AudioChimeRpmhGuard chimeRpmh(&gAudioRt);
    const uint32_t dur = (duration_ms == 0u) ? TB376FC_AUDIO_CHIME_DEFAULT_MS : duration_ms;

    Tb376fcAudioToneGen gen;
    Tb376fcAudioDspLimiter lim;
    tb376fc_audio_tone_init(&gen, TB376FC_AUDIO_CHIME_FREQ_A4_HZ,
                               TB376FC_AUDIO_S24_CHIME_MINUS18DB, dur, true);
    tb376fc_audio_dsp_init(&lim, TB376FC_AUDIO_DEFAULT_RAMP_FRAMES);
    tb376fc_audio_dsp_set_mute(&lim, false, false);

    Tb376fcAudioPumpState pump;
    (void)tb376fc_audio_pump_init(
        &pump, TB376FC_AUDIO_PREFILL_PERIODS,
        TB376FC_AUDIO_DMA_PERIOD_SLOTS, TB376FC_AUDIO_PERIOD_FRAMES);
    pump.next_slot = gAudioRt.dmaPeriodSlot;

    ChimePumpCtx pCtx{ &gen, &lim, 1u };
    int rc = TB376FC_AUDIO_OK;
    uint16_t awCtrl = gAudioRt.awInitSysctrl, awSysst = 0u, awInt = 0u;

    /* Pre-fill 4 periods (40 ms) BEFORE unmuting/starting, drive refill off
     * spf_session_poll_done() in_flight < 4 watermark (2 ms poll), and ZERO bit-bang I2C reads
     * anywhere inside the active PCM streaming or drain loops! */
    if (!gAudioRt.noPasFallback && gAudioRt.dmaBuf.va) {
        IOLockLock(gAudioRt.hwLock);
        if (gAudioRt.spfDiag.graph_quiesced != 0u) {
            rc = tb376fc_audio_spf_stream_resume(&gAudioRt.spf, &gAudioRt.spfDiag, 500u, 200u);
        }
        uint32_t preSub = 0u;
        if (rc == TB376FC_AUDIO_OK) {
            rc = tb376fc_audio_pump_step(
                &pump, &gAudioRt.spf, gAudioRt.dmaBuf.va, gAudioRt.dmaBuf.pa,
                chimePumpRenderCb, &pCtx, gAudioRt.chimeBuf, &preSub);
        }
        if (rc == TB376FC_AUDIO_OK && preSub > 0u) {
            (void)__atomic_fetch_add(
                &tb376fc_audio_frames_tx,
                static_cast<uint64_t>(preSub) * TB376FC_AUDIO_PERIOD_FRAMES,
                __ATOMIC_RELAXED);
            gAudioRt.dmaPeriodSlot = pump.next_slot;
        }
        if (rc == TB376FC_AUDIO_OK) {
            /* 92% AW88461 (-12.75 dB) + -18 dBFS digital chime = -30.75 dBFS coil-safe tone */
            rc = tb376fc_audio_aw_set_stream_active(&gAudioRt.hwOps, &gAudioRt.awState, true, 92u);
        }
        IOLockUnlock(gAudioRt.hwLock);
        if (rc != TB376FC_AUDIO_OK) return rc;
    }

    while ((gen.rendered_frames < gen.total_frames || pCtx.trailingSilencePeriods > 0u) &&
           !__atomic_load_n(&gAudioRt.stopRequested, __ATOMIC_ACQUIRE)) {
        if (gAudioRt.noPasFallback) {
            (void)chimePumpRenderCb(&pCtx, gAudioRt.chimeBuf, TB376FC_AUDIO_PERIOD_FRAMES);
            IOLockLock(gAudioRt.hwLock);
            rc = submitDmaPeriodLocked(&gAudioRt, gAudioRt.chimeBuf);
            IOLockUnlock(gAudioRt.hwLock);
            if (rc != TB376FC_AUDIO_OK) break;
            IOSleep(10u);
            continue;
        }
        IOLockLock(gAudioRt.hwLock);
        uint32_t subNow = 0u;
        rc = tb376fc_audio_pump_step(
            &pump, &gAudioRt.spf, gAudioRt.dmaBuf.va, gAudioRt.dmaBuf.pa,
            chimePumpRenderCb, &pCtx, gAudioRt.chimeBuf, &subNow);
        if (subNow > 0u) {
            (void)__atomic_fetch_add(
                &tb376fc_audio_frames_tx,
                static_cast<uint64_t>(subNow) * TB376FC_AUDIO_PERIOD_FRAMES,
                __ATOMIC_RELAXED);
            gAudioRt.dmaPeriodSlot = pump.next_slot;
        }
        IOLockUnlock(gAudioRt.hwLock);
        if (rc != TB376FC_AUDIO_OK) break;
        IOSleep(TB376FC_AUDIO_PUMP_POLL_MS);
    }

    if (!gAudioRt.noPasFallback) {
        /* Drain all queued DMA periods (0 I2C reads while audio is still playing!) */
        for (uint32_t d = 0u; d < 125u; ++d) {
            IOLockLock(gAudioRt.hwLock);
            uint32_t doneDelta = 0u;
            (void)tb376fc_audio_spf_session_poll_done(&gAudioRt.spf, &doneDelta);
            const uint32_t remInFlight = tb376fc_audio_pump_in_flight(&gAudioRt.spf);
            IOLockUnlock(gAudioRt.hwLock);
            if (remInFlight == 0u) break;
            IOSleep(TB376FC_AUDIO_PUMP_POLL_MS);
        }
        /* ONLY after all PCM periods have drained and TDM is silent: read status & hardware-mute */
        IOLockLock(gAudioRt.hwLock);
        (void)tb376fc_audio_aw_read_reg16(&gAudioRt.hwOps, 0u, TB376FC_AUDIO_AW_REG_SYSCTRL, &awCtrl);
        (void)tb376fc_audio_aw_read_sysst(&gAudioRt.hwOps, 0u, &awSysst);
        (void)tb376fc_audio_aw_read_reg16(&gAudioRt.hwOps, 0u, TB376FC_AUDIO_AW_REG_SYSINT, &awInt);
        if (!gAudioRt.engineWanted) {
            (void)tb376fc_audio_aw_set_stream_active(&gAudioRt.hwOps, &gAudioRt.awState, false, 0u);
            gAudioRt.streamHwOn = false;
            if (gAudioRt.spfQuiesceEnabled) {
                (void)tb376fc_audio_spf_stream_quiesce(&gAudioRt.spf, &gAudioRt.spfDiag, 250u, 200u);
            }
        }
        IOLockUnlock(gAudioRt.hwLock);
    }

    if (rc == TB376FC_AUDIO_OK) {
        uint32_t sgfsr = 0u, cbFsr = 0u;
        uint64_t cbFar = 0ull;
        if (!gAudioRt.noPasFallback && gAudioRt.lpassDom.hw_programmed) {
            (void)tb376fc_ipc2_smmu_check_faults_ro(
                &gAudioRt.safeIpcOps, gAudioRt.lpassDom.bank, gAudioRt.lpassDom.global_pages_cached,
                gAudioRt.lpassDom.hw_page_size_cached, &sgfsr, &cbFsr, &cbFar);
            if (sgfsr != 0u || tb376fc_ipc2_smmu_fsr_has_fault(cbFsr)) {
                (void)__atomic_fetch_add(&tb376fc_audio_smmu_faults, 1u, __ATOMIC_RELAXED);
            }
        }
        tb376fc_audio_stage = static_cast<uint32_t>(TB376FC_AUDIO_STAGE_A2_CHIME_DONE);
        IOLog("[tb376fc-audio] CHIME PASS dur=%u frm=%u pk=%d aw=(0x%04x,0x%04x,0x%04x) sub=%u done=%u ufln=%u maxq=%u fsr=0x%x flt=%u\n",
              static_cast<unsigned>(dur), static_cast<unsigned>(gen.rendered_frames),
              static_cast<int>(lim.peak_abs_s24),
              static_cast<unsigned>(awCtrl), static_cast<unsigned>(awSysst), static_cast<unsigned>(awInt),
              static_cast<unsigned>(gAudioRt.spf.submitted_buffers),
              static_cast<unsigned>(gAudioRt.spf.completed_buffers),
              static_cast<unsigned>(pump.underruns),
              static_cast<unsigned>(pump.max_in_flight),
              static_cast<unsigned>(cbFsr),
              static_cast<unsigned>(tb376fc_audio_smmu_faults));
        IOSleep(80u);
    }
    return rc;
}

namespace {

static uint64_t detectTicksPerFrame48k(void) {
    uint64_t ticksPerSec = 0ull;
    clock_interval_to_absolutetime_interval(1000u, kMillisecondScale, &ticksPerSec);
    if (ticksPerSec >= 48000ull) {
        const uint64_t tpf = (ticksPerSec + 24000ull) / 48000ull;
        if (tpf >= 100ull && tpf <= 4000ull) {
            return tpf;
        }
    }
    return TB376FC_AUDIO_TICKS_PER_FRAME_48K;
}

static void wakeAudioWorker(void) {
    AudioRuntime *rt = __atomic_load_n(&gAudioRtPtr, __ATOMIC_ACQUIRE);
    if (!rt) return;
    IOLock *wk = rt->wakeLock;
    if (wk) {
        IOLockLock(wk);
        __atomic_store_n(&rt->wakePending, 1u, __ATOMIC_RELEASE);
        IOLockWakeup(wk, &rt->wakePending, false);
        IOLockUnlock(wk);
    } else {
        __atomic_store_n(&rt->wakePending, 1u, __ATOMIC_RELEASE);
    }
}

static void sleepAudioIdleMs(uint32_t sleepMs, bool indefinite, uint32_t usbOnlineSnap) {
    if (sleepMs == 0u && !indefinite) return;
    AudioRuntime *rt = __atomic_load_n(&gAudioRtPtr, __ATOMIC_ACQUIRE);
    const bool isSleepMode = indefinite || (sleepMs >= TB376FC_T4_AUDIO_PRE_DROP_POLL_MS);
    if (isSleepMode && audioReadPanelOn() != 0u) {
        return; /* Screen woke before entering S2Idle sleep -> immediate revote pass! */
    }
    if ((!indefinite && sleepMs <= TB376FC_A1_AUDIO_ACTIVE_POLL_MS) || !rt || !rt->wakeLock) {
        IOSleep(sleepMs > 0u ? sleepMs : TB376FC_T4_AUDIO_DEEP_SLEEP_POLL_MS);
        return;
    }
    IOLockLock(rt->wakeLock);
    const bool panelOnLocked = (audioReadPanelOn() != 0u);
    const bool usbChangedLocked = indefinite && (audioReadUsbOnline() != usbOnlineSnap);
    if (__atomic_exchange_n(&rt->wakePending, 0u, __ATOMIC_ACQ_REL) == 0u &&
        !__atomic_load_n(&rt->engineWanted, __ATOMIC_ACQUIRE) &&
        !__atomic_load_n(&rt->stopRequested, __ATOMIC_ACQUIRE) &&
        !(isSleepMode && panelOnLocked) &&
        !usbChangedLocked) {
        if (indefinite) {
            (void)IOLockSleep(rt->wakeLock, &rt->wakePending, THREAD_UNINT);
        } else {
            uint64_t dl = 0ull;
            clock_interval_to_deadline(sleepMs, kMillisecondScale, &dl);
            (void)IOLockSleepDeadline(rt->wakeLock, &rt->wakePending, dl, THREAD_UNINT);
        }
        __atomic_store_n(&rt->wakePending, 0u, __ATOMIC_RELEASE);
    }
    IOLockUnlock(rt->wakeLock);
}

static void audioWorkerThread(void *, wait_result_t) {
    IOSleep(2500u); /* Ensure USB console & firmware partition are fully online */
    uint32_t pasArg = 1u, maxStepArg = 0u, apssDirArg = 0u, wifiArg = 0u, delayArg = 0u, hwMuteArg = 0u;
    uint32_t spk4Arg = 1u, spfQuiesceArg = 1u;
    uint32_t capDbArg = TB376FC_AUDIO_DEFAULT_CAP_DB;
    gAudioRt.a1Tier = tb376fc_a1_parse_tier_from_bootargs(PE_boot_args());
    (void)PE_parse_boot_argn("tb376fc-audio-pas", &pasArg, sizeof(pasArg));
    (void)PE_parse_boot_argn("tb376fc-audio-max-step", &maxStepArg, sizeof(maxStepArg));
    (void)PE_parse_boot_argn("tb376fc-audio-apss-direct", &apssDirArg, sizeof(apssDirArg));
    (void)PE_parse_boot_argn("tb376fc-audio-hw-mute", &hwMuteArg, sizeof(hwMuteArg));
    (void)PE_parse_boot_argn("tb376fc-audio-4sp", &spk4Arg, sizeof(spk4Arg));
    (void)PE_parse_boot_argn("tb376fc-audio-spf-quiesce", &spfQuiesceArg, sizeof(spfQuiesceArg));
    if (PE_parse_boot_argn("tb376fc-audio-cap-db", &capDbArg, sizeof(capDbArg))) {
        if (capDbArg > TB376FC_AUDIO_MAX_CAP_DB) capDbArg = TB376FC_AUDIO_MAX_CAP_DB;
    }
    uint32_t delayMs = 2500u;
    if (PE_parse_boot_argn("tb376fc-wifi", &wifiArg, sizeof(wifiArg)) && wifiArg != 0u) {
        delayMs = 13000u; /* Auto-stagger Audio behind Wi-Fi bring-up stages */
    }
    if (PE_parse_boot_argn("tb376fc-audio-delay-ms", &delayArg, sizeof(delayArg)) && delayArg <= 60000u) {
        delayMs = delayArg;
    }
    gAudioRt.pasEnabled = (pasArg != 0u);
    gAudioRt.maxStep = maxStepArg;
    gAudioRt.apssDirectLpi = (apssDirArg == 1u);
    gAudioRt.spk4Enabled = (spk4Arg != 0u);
    gAudioRt.spfQuiesceEnabled = (spfQuiesceArg != 0u);
    tb376fc_audio_spf_diag_init(&gAudioRt.spfDiag);
    tb376fc_audio_spf_set_diag(&gAudioRt.spf, &gAudioRt.spfDiag);
    tb376fc_audio_matrix_init(&gAudioRt.mat, gAudioRt.spk4Enabled ? 1u : 0u, audioReadImuOrient());
    tb376fc_t4_audio_rpmh_init(&gAudioRt.rpmhRef, wifiArg, TB376FC_T4_AUDIO_RPMH_IDLE_HOLD_MS);
    gAudioRt.rpmhStreamHeld = false;
    gAudioRt.micRpmhHeld = false;
    syncAudioT4Telemetry(&gAudioRt);
    const bool hwMuted = (hwMuteArg != 0u);
    __atomic_store_n(&gAudioRt.hwMuteLock, hwMuted, __ATOMIC_RELEASE);
    tb376fc_audio_hw_mute = hwMuted ? 1u : 0u;
    __atomic_store_n(&gAudioRt.daytimeCapDb, capDbArg, __ATOMIC_RELEASE);
    gAudioRt.ticksPerFrame48k = detectTicksPerFrame48k();

    IOLog("[tb376fc-audio] worker start mode=%u pas=%u cap_db=%u hw_mute=%u 4sp=%u delay=%u wifi=%u tpf=%u\n",
          static_cast<unsigned>(gAudioRt.bootMode), gAudioRt.pasEnabled ? 1u : 0u,
          static_cast<unsigned>(capDbArg), hwMuted ? 1u : 0u,
          gAudioRt.spk4Enabled ? 1u : 0u,
          static_cast<unsigned>(delayMs), static_cast<unsigned>(wifiArg),
          static_cast<unsigned>(gAudioRt.ticksPerFrame48k));
    if (gAudioRt.maxStep != 0u) {
        IOSleep(80u);
    }
    if (delayMs > 2500u) {
        Tb376fcAudioWifiStaggerState stag;
        tb376fc_audio_wifi_stagger_init(&stag, wifiArg != 0u, delayMs - 2500u);
        while (!__atomic_load_n(&gAudioRt.stopRequested, __ATOMIC_ACQUIRE)) {
            const bool wifiDone = (&tb376fc_wifi_stage1_done != nullptr) &&
                (__atomic_load_n(&tb376fc_wifi_stage1_done, __ATOMIC_ACQUIRE) != 0u);
            const uint32_t step = tb376fc_audio_wifi_stagger_next_sleep_ms(&stag, wifiDone);
            if (step == 0u) {
                break;
            }
            IOSleep(step);
        }
        IOLog("[tb376fc-audio] stagger done slept=%ums cap=%ums wifi_done=%u\n",
              static_cast<unsigned>(stag.slept_ms),
              static_cast<unsigned>(delayMs - 2500u),
              stag.settle_armed ? 1u : 0u);
    }
    if (__atomic_load_n(&gAudioRt.stopRequested, __ATOMIC_ACQUIRE)) {
        __atomic_store_n(&gAudioRt.workerRunning, 0u, __ATOMIC_RELEASE);
        thread_terminate(current_thread());
        return;
    }

    const int rc = runStageA1AndA2Bringup(&gAudioRt);
    tb376fc_audio_status = rc;
    if (rc != TB376FC_AUDIO_OK || gAudioRt.a1Res.stopped_by_max_step || !gAudioRt.stageA2Done) {
        if (rc != TB376FC_AUDIO_OK) {
            tb376fc_audio_stage = static_cast<uint32_t>(TB376FC_AUDIO_STAGE_FAILED);
        }
        __atomic_store_n(&gAudioRt.workerRunning, 0u, __ATOMIC_RELEASE);
        thread_terminate(current_thread());
        return;
    }

    if (gAudioRt.bootMode == TB376FC_AUDIO_MODE_CHIME && !hwMuted) {
        (void)tb376fc_audio_play_chime(TB376FC_AUDIO_CHIME_DEFAULT_MS);
    }

    Tb376fcAudioPumpState workerPump;
    (void)tb376fc_audio_pump_init(
        &workerPump, TB376FC_T4_AUDIO_STEADY_PREFILL,
        TB376FC_AUDIO_DMA_PERIOD_SLOTS, TB376FC_AUDIO_PERIOD_FRAMES);
    workerPump.next_slot = gAudioRt.dmaPeriodSlot;
    bool liveActive = false;
    bool idleSpfQuiesceTried = false;
    uint64_t activeSeed = 0ull;
    uint32_t awUnmutePhase = TB376FC_AUDIO_AW_UNMUTE_IDLE;
    uint32_t awUnmuteTries = 0u;
    uint32_t awUnmuteSubstep = 0u;
    uint64_t awUnmuteNextTicks = 0ull;
    uint32_t lastPreSub = 0u;
    uint64_t activeStartTicks = 0ull;

    while (!__atomic_load_n(&gAudioRt.stopRequested, __ATOMIC_ACQUIRE)) {
        const bool wanted = __atomic_load_n(&gAudioRt.engineWanted, __ATOMIC_ACQUIRE);
        if (!wanted) {
            if (liveActive) {
                const uint64_t stopTicks = mach_absolute_time();
                bool restartAborted = __atomic_load_n(&gAudioRt.engineWanted, __ATOMIC_ACQUIRE);
                /* AUD-POP-01: Smooth ~6.67 ms (320-frame) DSP ramp-down BEFORE trailing zero
                 * period and race-free worker-owned ring->buf zeroing AFTER fade-out consumption,
                 * then drain SPF (aborting immediately on rapid restart) and mute AW88461 to 0xf353. */
                IOLock *ringLk = ensureAudioRingLock(&gAudioRt);
                if (!gAudioRt.noPasFallback && gAudioRt.dmaBuf.va) {
                    bool preparedFadeOut = false;
                    if (!restartAborted) {
                        if (ringLk) IOLockLock(ringLk);
                        Tb376fcAudioDspLimiter *lim = __atomic_load_n(&gAudioRt.devLimiter, __ATOMIC_ACQUIRE);
                        Tb376fcAudioPcmRing *stopRing = __atomic_load_n(&gAudioRt.devRing, __ATOMIC_ACQUIRE);
                        const Tb376fcAudioPcmFormat stopFmt = __atomic_load_n(&gAudioRt.devFmt, __ATOMIC_ACQUIRE);
                        if (lim && !lim->muted && lim->current_gain_q15 > 0u) {
                            zeroMem(gAudioRt.rawPcmBuf, sizeof(gAudioRt.rawPcmBuf));
                            if (stopRing && stopRing->buf &&
                                stopRing->capacity_frames >= TB376FC_AUDIO_PERIOD_FRAMES) {
                                if (tb376fc_audio_ring_avail_read(stopRing) > 0u) {
                                    (void)tb376fc_audio_ring_read_frames(
                                        stopRing, gAudioRt.rawPcmBuf, TB376FC_AUDIO_PERIOD_FRAMES);
                                } else {
                                    (void)tb376fc_audio_ioa2_consume_period(
                                        stopRing->buf, stopRing->capacity_frames, stopRing->frame_bytes,
                                        &gAudioRt.hwReadCursor, gAudioRt.rawPcmBuf,
                                        TB376FC_AUDIO_PERIOD_FRAMES, nullptr);
                                }
                            }
                            const uint32_t savedStep = lim->ramp_step_q15;
                            lim->ramp_step_q15 = tb376fc_t4_audio_stop_fade_step(
                                lim->current_gain_q15, TB376FC_T4_AUDIO_STOP_FADEOUT_FRAMES);
                            tb376fc_audio_dsp_set_mute(lim, true, false);
                            (void)tb376fc_audio_dsp_process_to_tdm32(
                                lim, gAudioRt.rawPcmBuf, stopFmt,
                                gAudioRt.tdmOutBuf, TB376FC_AUDIO_PERIOD_FRAMES);
                            const int32_t *stopRawS32 = (stopFmt == TB376FC_AUDIO_FMT_S32_LE)
                                ? reinterpret_cast<const int32_t *>(gAudioRt.rawPcmBuf)
                                : nullptr;
                            tb376fc_audio_matrix_apply_tdm32(
                                &gAudioRt.mat, gAudioRt.tdmOutBuf, stopRawS32,
                                TB376FC_AUDIO_PERIOD_FRAMES, audioReadImuOrient(),
                                isPreExpandedStereoFmt(stopFmt));
                            lim->ramp_step_q15 = savedStep;
                            preparedFadeOut = true;
                        }
                        if (ringLk) IOLockUnlock(ringLk);
                    }
                    if (preparedFadeOut) {
                        waitForFreeDmaSlot(&gAudioRt);
                        restartAborted = __atomic_load_n(&gAudioRt.engineWanted, __ATOMIC_ACQUIRE);
                        if (!restartAborted) {
                            IOLockLock(gAudioRt.hwLock);
                            (void)submitDmaPeriodLocked(&gAudioRt, gAudioRt.tdmOutBuf);
                            workerPump.next_slot = gAudioRt.dmaPeriodSlot;
                            IOLockUnlock(gAudioRt.hwLock);
                            restartAborted = __atomic_load_n(&gAudioRt.engineWanted, __ATOMIC_ACQUIRE);
                        }
                    }
                    if (ringLk) IOLockLock(ringLk);
                    if (Tb376fcAudioDspLimiter *limMute = __atomic_load_n(&gAudioRt.devLimiter, __ATOMIC_ACQUIRE)) {
                        tb376fc_audio_dsp_set_mute(limMute, true, true);
                    }
                    /* Zero shared CoreAudio ring cleanly AFTER worker finishes fade-out read! */
                    if (!restartAborted &&
                        !__atomic_load_n(&gAudioRt.engineWanted, __ATOMIC_ACQUIRE) &&
                        !__atomic_load_n(&gAudioRt.stopRequested, __ATOMIC_ACQUIRE)) {
                        Tb376fcAudioPcmRing *stopRing = __atomic_load_n(&gAudioRt.devRing, __ATOMIC_ACQUIRE);
                        if (stopRing && stopRing->buf &&
                            stopRing->capacity_frames > 0u && stopRing->frame_bytes > 0u) {
                            tb376fc_audio_volatile_zero(
                                stopRing->buf,
                                static_cast<size_t>(stopRing->capacity_frames) * stopRing->frame_bytes);
                            gAudioRt.ringZeroed = true;
                        }
                    }
                    if (ringLk) IOLockUnlock(ringLk);
                    if (!restartAborted) {
                        waitForFreeDmaSlot(&gAudioRt);
                        restartAborted = __atomic_load_n(&gAudioRt.engineWanted, __ATOMIC_ACQUIRE);
                    }
                    if (!restartAborted) {
                        zeroMem(gAudioRt.tdmOutBuf, sizeof(gAudioRt.tdmOutBuf));
                        IOLockLock(gAudioRt.hwLock);
                        (void)submitDmaPeriodLocked(&gAudioRt, gAudioRt.tdmOutBuf);
                        workerPump.next_slot = gAudioRt.dmaPeriodSlot;
                        IOLockUnlock(gAudioRt.hwLock);
                        for (uint32_t d = 0u; d < 80u; ++d) {
                            if (__atomic_load_n(&gAudioRt.engineWanted, __ATOMIC_ACQUIRE) ||
                                __atomic_load_n(&gAudioRt.stopRequested, __ATOMIC_ACQUIRE)) {
                                restartAborted = true;
                                break;
                            }
                            IOLockLock(gAudioRt.hwLock);
                            uint32_t doneDelta = 0u;
                            (void)tb376fc_audio_spf_session_poll_done(&gAudioRt.spf, &doneDelta);
                            const uint32_t rem = tb376fc_audio_pump_in_flight(&gAudioRt.spf);
                            IOLockUnlock(gAudioRt.hwLock);
                            if (rem == 0u) break;
                            if (__atomic_load_n(&gAudioRt.engineWanted, __ATOMIC_ACQUIRE) ||
                                __atomic_load_n(&gAudioRt.stopRequested, __ATOMIC_ACQUIRE)) {
                                restartAborted = true;
                                break;
                            }
                            IOSleep(TB376FC_AUDIO_PUMP_POLL_MS);
                        }
                    }
                    if (!restartAborted && __atomic_load_n(&gAudioRt.engineWanted, __ATOMIC_ACQUIRE)) {
                        restartAborted = true;
                    }
                    if (!hwMuted && !restartAborted) {
                        IOLockLock(gAudioRt.hwLock);
                        if (gAudioRt.streamHwOn || gAudioRt.awState.powered_on) {
                            if (gAudioRt.st4Win.active != 0u && gAudioRt.st4Win.aw_sampled_stop == 0u) {
                                st4SampleAwDiagLocked(&gAudioRt, TB376FC_AUDIO_AW_SLOT_STOP);
                            }
                            (void)tb376fc_audio_aw_set_stream_active(&gAudioRt.hwOps, &gAudioRt.awState, false, 0u);
                            gAudioRt.streamHwOn = false;
                        }
                        IOLockUnlock(gAudioRt.hwLock);
                    }
                    if (!restartAborted && gAudioRt.spfQuiesceEnabled &&
                        !__atomic_load_n(&gAudioRt.engineWanted, __ATOMIC_ACQUIRE)) {
                        IOLockLock(gAudioRt.hwLock);
                        if (!__atomic_load_n(&gAudioRt.engineWanted, __ATOMIC_ACQUIRE)) {
                            (void)tb376fc_audio_spf_stream_quiesce(&gAudioRt.spf, &gAudioRt.spfDiag, 250u, 200u);
                            idleSpfQuiesceTried = true;
                        }
                        IOLockUnlock(gAudioRt.hwLock);
                    }
                } else {
                    if (ringLk) IOLockLock(ringLk);
                    if (Tb376fcAudioDspLimiter *limMute = __atomic_load_n(&gAudioRt.devLimiter, __ATOMIC_ACQUIRE)) {
                        tb376fc_audio_dsp_set_mute(limMute, true, true);
                    }
                    if (!restartAborted &&
                        !__atomic_load_n(&gAudioRt.engineWanted, __ATOMIC_ACQUIRE) &&
                        !__atomic_load_n(&gAudioRt.stopRequested, __ATOMIC_ACQUIRE)) {
                        Tb376fcAudioPcmRing *stopRing = __atomic_load_n(&gAudioRt.devRing, __ATOMIC_ACQUIRE);
                        if (stopRing && stopRing->buf &&
                            stopRing->capacity_frames > 0u && stopRing->frame_bytes > 0u) {
                            tb376fc_audio_volatile_zero(
                                stopRing->buf,
                                static_cast<size_t>(stopRing->capacity_frames) * stopRing->frame_bytes);
                            gAudioRt.ringZeroed = true;
                        }
                    }
                    if (ringLk) IOLockUnlock(ringLk);
                }
                __atomic_store_n(&gAudioRt.dspRampReady, false, __ATOMIC_RELEASE);
                workerPump.target_in_flight = TB376FC_T4_AUDIO_STEADY_PREFILL;
                gAudioRt.primeSilentQuota = 0u;
                tb376fc_audio_hb_stop(&gAudioRt.hb);
                uint64_t nzVal = 0ull;
                if (ringLk) IOLockLock(ringLk);
                const uint64_t *nzPtr = __atomic_load_n(&gAudioRt.devNonZeroFrames, __ATOMIC_ACQUIRE);
                if (nzPtr) nzVal = __atomic_load_n(nzPtr, __ATOMIC_RELAXED);
                if (ringLk) IOLockUnlock(ringLk);
                IOLog("[tb376fc-audio] stream off aw_mute=%u ufln=%u nz=%llu\n",
                      (hwMuted || !gAudioRt.streamHwOn) ? 1u : 0u,
                      static_cast<unsigned>(workerPump.underruns),
                      static_cast<unsigned long long>(nzVal));
                if (gAudioRt.qa.active) {
                    tb376fcAudioQaObserveUnderruns(&gAudioRt.qa, workerPump.underruns);
                    qaLogReport(&gAudioRt.qa, qaElapsedMs(gAudioRt.qa.start_ticks, stopTicks));
                    gAudioRt.qa.active = false;
                }
                startupTraceLogReport(&gAudioRt.stTrace);
                gAudioRt.stTrace.active = 0u;
                if (gAudioRt.st4Win.active != 0u && gAudioRt.st4Win.logged_5s == 0u) {
                    gAudioRt.st4Win.logged_5s = 1u;
                    st4LogReport(&gAudioRt, "stop");
                }
                gAudioRt.st4Win.active = 0u;
                gAudioRt.st4AwProbePending = 0u;
                if (Tb376fcAudioTap *tpStop = __atomic_load_n(&gAudioRt.tap, __ATOMIC_ACQUIRE)) {
                    if (IOLock *tpLk = __atomic_load_n(&gAudioRt.tapLock, __ATOMIC_ACQUIRE)) {
                        IOLockLock(tpLk);
                        tb376fc_audio_tap_stop(tpStop);
                        IOLockUnlock(tpLk);
                    }
                }
                workerPump.prefilled = false;
                awUnmutePhase = TB376FC_AUDIO_AW_UNMUTE_IDLE;
                awUnmuteTries = 0u;
                awUnmuteSubstep = 0u;
                liveActive = false;
                if (gAudioRt.rpmhStreamHeld && gAudioRt.hwLock) {
                    IOLockLock(gAudioRt.hwLock);
                    if (gAudioRt.rpmhStreamHeld) {
                        audioRpmhReleaseLocked(&gAudioRt);
                        gAudioRt.rpmhStreamHeld = false;
                    }
                    IOLockUnlock(gAudioRt.hwLock);
                }
                if (restartAborted) {
                    idleSpfQuiesceTried = false;
                    continue;
                }
            } else if (tb376fc_audio_idle_needs_aw_mute(
                           gAudioRt.noPasFallback, hwMuted,
                           gAudioRt.streamHwOn, gAudioRt.awState.powered_on) ||
                       tb376fc_audio_idle_needs_spf_quiesce(
                           gAudioRt.noPasFallback, gAudioRt.spfQuiesceEnabled,
                           gAudioRt.spf.state, gAudioRt.spfDiag.graph_quiesced,
                           idleSpfQuiesceTried)) {
                /* Safety net: if a prior aborted stopIO->startIO was immediately cancelled by a
                 * second stopIO before !liveActive ran, guarantee both AW88461 returns to 0xf353
                 * idle and Speaker SPF quiesces cleanly before S2Idle! */
                IOLockLock(gAudioRt.hwLock);
                if (!__atomic_load_n(&gAudioRt.engineWanted, __ATOMIC_ACQUIRE)) {
                    if (tb376fc_audio_idle_needs_aw_mute(
                            gAudioRt.noPasFallback, hwMuted,
                            gAudioRt.streamHwOn, gAudioRt.awState.powered_on)) {
                        (void)tb376fc_audio_aw_set_stream_active(&gAudioRt.hwOps, &gAudioRt.awState, false, 0u);
                        gAudioRt.streamHwOn = false;
                    }
                    if (tb376fc_audio_idle_needs_spf_quiesce(
                            gAudioRt.noPasFallback, gAudioRt.spfQuiesceEnabled,
                            gAudioRt.spf.state, gAudioRt.spfDiag.graph_quiesced,
                            idleSpfQuiesceTried)) {
                        const bool qHeld = audioRpmhAcquireLocked(&gAudioRt);
                        (void)tb376fc_audio_spf_stream_quiesce(&gAudioRt.spf, &gAudioRt.spfDiag, 250u, 200u);
                        idleSpfQuiesceTried = true;
                        if (qHeld) {
                            audioRpmhReleaseLocked(&gAudioRt);
                        }
                    }
                }
                IOLockUnlock(gAudioRt.hwLock);
            }
            const uint32_t hwBusy = (gAudioRt.streamHwOn || gAudioRt.awState.powered_on) ? 1u : 0u;
            uint32_t rpmhVotedActive = 1u;
            uint32_t cxCollapseAllowed = 0u;
            uint32_t rpmhRefcount = 0u;
            bool revoteFailed = false;
            const uint32_t usbOnlineSnap = audioReadUsbOnline();
            if (!gAudioRt.noPasFallback && gAudioRt.hwLock != nullptr &&
                (tb376fc_t4_effective_major_tier(gAudioRt.a1Tier) >= TB376FC_T4_TIER_MIN_AUDIO_RPMH ||
                 __atomic_load_n(&tb376fc_audio_t4_rpmh_active, __ATOMIC_ACQUIRE) == 0u)) {
                IOLockLock(gAudioRt.hwLock);
                revoteFailed = audioRpmhPollSleepLocked(&gAudioRt, 0u, hwBusy);
                rpmhVotedActive = gAudioRt.rpmhRef.voted_active;
                cxCollapseAllowed = gAudioRt.rpmhRef.cx_collapse_allowed;
                rpmhRefcount = gAudioRt.rpmhRef.refcount;
                IOLockUnlock(gAudioRt.hwLock);
            }
            const uint32_t hasPanelSym = (&tb376fc_display_panel_powered != nullptr) ? 1u : 0u;
            const uint32_t panelOnSnap = audioReadPanelOn();
            const uint32_t idleMs = tb376fc_t4_audio_idle_poll_ms_ex(
                gAudioRt.a1Tier, 0u, panelOnSnap, hwBusy,
                rpmhVotedActive, cxCollapseAllowed, revoteFailed ? 1u : 0u);
            const bool indefSleep = (tb376fc_t4_audio_should_sleep_indefinitely(
                gAudioRt.a1Tier, 0u, hasPanelSym, panelOnSnap, hwBusy,
                rpmhVotedActive, cxCollapseAllowed, rpmhRefcount) != 0);
            sleepAudioIdleMs(idleMs, indefSleep, usbOnlineSnap);
            continue;
        }

        const uint64_t curSeed = __atomic_load_n(&gAudioRt.engineSeed, __ATOMIC_ACQUIRE);
        if (liveActive && curSeed != activeSeed) {
            /* Rapid stopIO->startIO before idle poll saw wanted==false: flush prior QA & resync cleanly */
            if (gAudioRt.qa.active) {
                tb376fcAudioQaObserveUnderruns(&gAudioRt.qa, workerPump.underruns);
                qaLogReport(&gAudioRt.qa, qaElapsedMs(gAudioRt.qa.start_ticks, mach_absolute_time()));
                gAudioRt.qa.active = false;
            }
            startupTraceLogReport(&gAudioRt.stTrace);
            gAudioRt.stTrace.active = 0u;
            if (gAudioRt.st4Win.active != 0u && gAudioRt.st4Win.logged_5s == 0u) {
                gAudioRt.st4Win.logged_5s = 1u;
                st4LogReport(&gAudioRt, "rst");
            }
            gAudioRt.st4Win.active = 0u;
            gAudioRt.st4AwProbePending = 0u;
            if (Tb376fcAudioTap *tpStop = __atomic_load_n(&gAudioRt.tap, __ATOMIC_ACQUIRE)) {
                if (IOLock *tpLk = __atomic_load_n(&gAudioRt.tapLock, __ATOMIC_ACQUIRE)) {
                    IOLockLock(tpLk);
                    tb376fc_audio_tap_stop(tpStop);
                    IOLockUnlock(tpLk);
                }
            }
            tb376fc_audio_hb_stop(&gAudioRt.hb);
            gAudioRt.primeSilentQuota = 0u;
            workerPump.prefilled = false;
            liveActive = false;
        }

        if (!liveActive) {
            idleSpfQuiesceTried = false;
            /* Fresh startIO transition: reset ring cursor, crystal-locked PLL, limiter ramp, and prime
             * SPF with constant 60 ms silent periods WITHOUT advancing hwReadCursor so hwReadCursor
             * stays strictly 1:1 locked to ZeroTimeStamp (hwPlayed) on BOTH cold start & rapid restart! */
            activeSeed = curSeed;
            gAudioRt.activePumpSeed = activeSeed;
            gAudioRt.hwReadCursor = 0ull;
            gAudioRt.streamPeriodsConsumed = 0ull;
            gAudioRt.lastObsHwPlayed = 0ull;
            gAudioRt.primeSilentQuota = 0u;
            gAudioRt.noPasPlayedFrames = 0ull;
            gAudioRt.firstNzLogged = false;
            workerPump.prefilled = false;
            workerPump.underruns = 0u;
            workerPump.next_slot = gAudioRt.dmaPeriodSlot;

            /* Rapid-restart stale-ring guard: if previous stopIO aborted before zeroing ring->buf
             * and CoreAudio has not yet written any frames for this seed, zero cleanly before pumping! */
            IOLock *initRingLk = ensureAudioRingLock(&gAudioRt);
            if (!gAudioRt.ringZeroed) {
                if (initRingLk) IOLockLock(initRingLk);
                volatile Tb376fcAudioIoAudio2EngineStatus *stInit =
                    __atomic_load_n(&gAudioRt.devStatus, __ATOMIC_ACQUIRE);
                Tb376fcAudioPcmRing *initRing =
                    __atomic_load_n(&gAudioRt.devRing, __ATOMIC_ACQUIRE);
                if (stInit && stInit->output_position == 0ull &&
                    initRing && initRing->buf &&
                    initRing->capacity_frames > 0u && initRing->frame_bytes > 0u) {
                    tb376fc_audio_volatile_zero(
                        initRing->buf,
                        static_cast<size_t>(initRing->capacity_frames) * initRing->frame_bytes);
                    gAudioRt.ringZeroed = true;
                }
                if (initRingLk) IOLockUnlock(initRingLk);
            }

            uint64_t startTicks = __atomic_load_n(&gAudioRt.startIoTicks, __ATOMIC_ACQUIRE);
            if (startTicks == 0ull) startTicks = mach_absolute_time();
            activeStartTicks = startTicks;
            gAudioRt.qaSidCounter += 1u;
            tb376fc_audio_zt_init(
                &gAudioRt.zt, startTicks, TB376FC_AUDIO_IO_BUFFER_FRAMES,
                TB376FC_AUDIO_PERIOD_FRAMES, gAudioRt.ticksPerFrame48k);
            if (gAudioRt.noPasFallback) {
                gAudioRt.zt.phase_aligned = 1u;
            }
            tb376fc_audio_hb_begin(&gAudioRt.hb, gAudioRt.qaSidCounter);
            tb376fc_audio_st_begin(
                &gAudioRt.stTrace, gAudioRt.qaSidCounter, startTicks, gAudioRt.ticksPerFrame48k,
                TB376FC_AUDIO_IO_BUFFER_FRAMES, TB376FC_AUDIO_OUTPUT_SAFETY_OFFSET,
                TB376FC_T4_AUDIO_OUTPUT_LATENCY);
            gAudioRt.stTraceLastComp = static_cast<uint64_t>(gAudioRt.spf.completed_buffers);
            tb376fc_audio_st4_win_begin(&gAudioRt.st4Win, gAudioRt.qaSidCounter, gAudioRt.ticksPerFrame48k);
            gAudioRt.st4TickPeriodIdx = 0u;
            gAudioRt.st4AwProbePending = 0u;
            gAudioRt.tapTickCompBatch = 0u;
            gAudioRt.tapTickPeriodIdx = 0u;
            gAudioRt.tapTickUnderruns = 0u;
            gAudioRt.tapTickPrevUnderruns = 0u;
            gAudioRt.tapTickAbsorbed = 0u;
            gAudioRt.tapTickAwOn = (hwMuted || gAudioRt.noPasFallback || gAudioRt.streamHwOn) ? 1u : 0u;
            if (Tb376fcAudioTap *tpInit = ensureAudioTap(&gAudioRt)) {
                if (IOLock *tpLk = __atomic_load_n(&gAudioRt.tapLock, __ATOMIC_ACQUIRE)) {
                    IOLockLock(tpLk);
                    tb376fc_audio_tap_begin(
                        tpInit, gAudioRt.qaSidCounter, startTicks, gAudioRt.ticksPerFrame48k,
                        TB376FC_AUDIO_PERIOD_FRAMES, TB376FC_AUDIO_IO_BUFFER_FRAMES,
                        TB376FC_AUDIO_OUTPUT_SAFETY_OFFSET, TB376FC_T4_AUDIO_OUTPUT_LATENCY,
                        hwMuted ? 1u : 0u, gAudioRt.noPasFallback ? 1u : 0u);
                    IOLockUnlock(tpLk);
                }
            }
            tb376fcAudioQaBegin(&gAudioRt.qa, gAudioRt.qaSidCounter, startTicks, 0u);
            tb376fc_audio_matrix_reset_stream(
                &gAudioRt.mat, gAudioRt.spk4Enabled ? 1u : 0u,
                audioReadImuOrient(), TB376FC_AUDIO_MAT_XFADE_FRAMES);
            tb376fcAudioQaNoteMatrix(&gAudioRt.qa, tb376fc_audio_matrix_qa_code(&gAudioRt.mat));

            if (initRingLk) IOLockLock(initRingLk);
            Tb376fcAudioDspLimiter *lim = __atomic_load_n(&gAudioRt.devLimiter, __ATOMIC_ACQUIRE);
            if (lim) {
                tb376fc_audio_dsp_init(lim, TB376FC_AUDIO_DEFAULT_RAMP_FRAMES);
            }
            if (initRingLk) IOLockUnlock(initRingLk);
            /* AUD-RAMP-01 + AUD-ZT-01: Hold DSP muted until AW88461 Phase 3 clears HMUTE, and keep
             * target_in_flight constant at 60 ms (6/8 DMA slots) across cold start & steady state
             * so hwReadCursor NEVER freezes mid-stream and stopIO fade+zero fits within 8 slots! */
            const bool ampAlreadyReady = (hwMuted || gAudioRt.noPasFallback || gAudioRt.streamHwOn);
            __atomic_store_n(&gAudioRt.dspRampReady, ampAlreadyReady, __ATOMIC_RELEASE);
            workerPump.target_in_flight = tb376fc_t4_audio_cold_prefill_target(
                hwMuted ? 1u : 0u, gAudioRt.streamHwOn ? 1u : 0u, workerPump.dma_slots);
            if (!gAudioRt.noPasFallback && gAudioRt.dmaBuf.va) {
                uint32_t preSub = 0u;
                const uint64_t preStartTicks = mach_absolute_time();
                IOLockLock(gAudioRt.hwLock);
                if (!gAudioRt.rpmhStreamHeld) {
                    gAudioRt.rpmhStreamHeld = audioRpmhAcquireLocked(&gAudioRt);
                }
                tb376fc_audio_spf_diag_reset_stream(&gAudioRt.spfDiag);
                int resumeRc = TB376FC_AUDIO_OK;
                if (gAudioRt.spfDiag.graph_quiesced != 0u ||
                    gAudioRt.spf.state != TB376FC_AUDIO_SPF_STARTED) {
                    for (uint32_t attempt = 0u;
                         attempt < TB376FC_AUDIO_SPF_RESUME_MAX_RETRIES;
                         ++attempt) {
                        resumeRc = tb376fc_audio_spf_stream_resume(
                            &gAudioRt.spf, &gAudioRt.spfDiag, 500u, 200u);
                        if (resumeRc == TB376FC_AUDIO_OK &&
                            gAudioRt.spf.state == TB376FC_AUDIO_SPF_STARTED) {
                            break;
                        }
                    }
                }
                const bool spfRunning =
                    (resumeRc == TB376FC_AUDIO_OK && gAudioRt.spf.state == TB376FC_AUDIO_SPF_STARTED);
                uint32_t doneDrain = 0u;
                (void)tb376fc_audio_spf_session_poll_done(&gAudioRt.spf, &doneDrain);
                if (spfRunning) {
                    (void)tb376fc_audio_pump_step(
                        &workerPump, &gAudioRt.spf, gAudioRt.dmaBuf.va, gAudioRt.dmaBuf.pa,
                        workerPrimeSilentRenderCb, &gAudioRt, gAudioRt.tdmOutBuf, &preSub);
                } else {
                    if (!hwMuted && (gAudioRt.streamHwOn || gAudioRt.awState.powered_on)) {
                        (void)tb376fc_audio_aw_set_stream_active(&gAudioRt.hwOps, &gAudioRt.awState, false, 0u);
                        gAudioRt.streamHwOn = false;
                    }
                    __atomic_store_n(&gAudioRt.dspRampReady, false, __ATOMIC_RELEASE);
                }
                const uint64_t preDoneTicks = mach_absolute_time();
                tb376fc_audio_st_note_wake(&gAudioRt.stTrace, preStartTicks, preDoneTicks);
                const uint64_t compNow = static_cast<uint64_t>(gAudioRt.spf.completed_buffers);
                gAudioRt.stTraceLastComp = compNow;
                const uint64_t subNowPrime = static_cast<uint64_t>(gAudioRt.spf.submitted_buffers);
                const uint64_t targetInFlight = static_cast<uint64_t>(workerPump.target_in_flight);
                gAudioRt.engineStartCompleted = (subNowPrime > compNow + targetInFlight)
                    ? (subNowPrime - targetInFlight)
                    : compNow;
                tb376fcAudioQaObserveUnderruns(&gAudioRt.qa, workerPump.underruns);
                tb376fcAudioQaNotePrefillDone(&gAudioRt.qa, qaElapsedMs(startTicks, preDoneTicks));
                if (preSub > 0u) {
                    (void)__atomic_fetch_add(
                        &tb376fc_audio_frames_tx,
                        static_cast<uint64_t>(preSub) * TB376FC_AUDIO_PERIOD_FRAMES,
                        __ATOMIC_RELAXED);
                    gAudioRt.dmaPeriodSlot = workerPump.next_slot;
                }
                IOLockUnlock(gAudioRt.hwLock);
                lastPreSub = preSub;

                if (hwMuted) {
                    /* Silent safety switch (hw-mute=1): 0 unmute I2C writes; record cached 0xf353/0xc3ff */
                    gAudioRt.streamHwOn = false;
                    gAudioRt.qa.aw_r04 = (gAudioRt.awInitSysctrl != 0u) ? gAudioRt.awInitSysctrl : 0xf353u;
                    gAudioRt.qa.aw_r05 = static_cast<uint16_t>(
                        (gAudioRt.awState.base_sysctrl2[0] & static_cast<uint16_t>(~TB376FC_AUDIO_AW_VOL_MASK)) |
                        TB376FC_AUDIO_AW_VOL_MUTE_RAW);
                    awUnmutePhase = TB376FC_AUDIO_AW_UNMUTE_DONE;
                    awUnmuteTries = 0u;
                    awUnmuteSubstep = 0u;
                    IOLog("[tb376fc-audio] stream on aw_hw=0 aw_vol=0 pre=%u cap_db=%u hw_mute=1\n",
                          static_cast<unsigned>(preSub),
                          static_cast<unsigned>(__atomic_load_n(&gAudioRt.daytimeCapDb, __ATOMIC_RELAXED)));
                } else if (!tb376fc_audio_spf_can_unmute_amps(
                               resumeRc, gAudioRt.spf.state, gAudioRt.spfDiag.graph_quiesced, hwMuted)) {
                    /* SPF stayed STOPPED after resume retries: hold AW88461 muted! */
                    awUnmutePhase = TB376FC_AUDIO_AW_UNMUTE_DONE;
                    awUnmuteTries = 0u;
                    awUnmuteSubstep = 0u;
                    IOLog("[tb376fc-audio] stream resume fail rc=%d spf_st=%u q=%u -> holding aw_hw=0\n",
                          resumeRc,
                          static_cast<unsigned>(gAudioRt.spf.state),
                          static_cast<unsigned>(gAudioRt.spfDiag.graph_quiesced));
                } else if (gAudioRt.streamHwOn) {
                    /* Already powered & unmuted across rapid restart */
                    const uint16_t r04 = static_cast<uint16_t>(
                        gAudioRt.awState.base_sysctrl[0] & static_cast<uint16_t>(~TB376FC_AUDIO_AW_SYSCTRL_SAFE_MUTE));
                    const uint16_t r05 = static_cast<uint16_t>(
                        (gAudioRt.awState.base_sysctrl2[0] & static_cast<uint16_t>(~TB376FC_AUDIO_AW_VOL_MASK)) |
                        gAudioRt.awState.cur_vol_raw);
                    tb376fcAudioQaNoteAwOn(&gAudioRt.qa, qaElapsedMs(startTicks, mach_absolute_time()), r04, r05);
                    awUnmutePhase = TB376FC_AUDIO_AW_UNMUTE_DONE;
                    awUnmuteTries = 0u;
                    awUnmuteSubstep = 0u;
                    IOLog("[tb376fc-audio] stream on aw_hw=1 aw_vol=%u pre=%u cap_db=%u hw_mute=0\n",
                          static_cast<unsigned>(TB376FC_AUDIO_HW_FIXED_VOL_PCT),
                          static_cast<unsigned>(preSub),
                          static_cast<unsigned>(__atomic_load_n(&gAudioRt.daytimeCapDb, __ATOMIC_RELAXED)));
                } else {
                    awUnmutePhase = TB376FC_AUDIO_AW_UNMUTE_IDLE;
                    awUnmuteTries = 0u;
                    awUnmuteSubstep = 0u;
                    awUnmuteNextTicks = mach_absolute_time();
                }
            }
            liveActive = true;
        }

        IOLock *tickRingLk = ensureAudioRingLock(&gAudioRt);

        if (gAudioRt.noPasFallback) {
            gAudioRt.tapTickCompBatch = 1u;
            gAudioRt.tapTickPeriodIdx = 0u;
            gAudioRt.st4TickPeriodIdx = 0u;
            gAudioRt.tapTickAbsorbed = 0u;
            gAudioRt.tapTickAwOn = 1u;
            gAudioRt.tapTickPrevUnderruns = workerPump.underruns;
            gAudioRt.tapTickUnderruns = workerPump.underruns;
            if (workerPumpRenderCb(&gAudioRt, gAudioRt.tdmOutBuf, TB376FC_AUDIO_PERIOD_FRAMES)) {
                IOLockLock(gAudioRt.hwLock);
                (void)submitDmaPeriodLocked(&gAudioRt, gAudioRt.tdmOutBuf);
                IOLockUnlock(gAudioRt.hwLock);
                gAudioRt.noPasPlayedFrames += static_cast<uint64_t>(TB376FC_AUDIO_PERIOD_FRAMES);
                const uint64_t nowNp = mach_absolute_time();
                tb376fc_audio_zt_observe_period(&gAudioRt.zt, gAudioRt.noPasPlayedFrames, nowNp);
                if (__atomic_load_n(&gAudioRt.engineWanted, __ATOMIC_ACQUIRE) &&
                    __atomic_load_n(&gAudioRt.engineSeed, __ATOMIC_ACQUIRE) == activeSeed) {
                    const uint64_t wantWrapNp = gAudioRt.noPasPlayedFrames / TB376FC_AUDIO_IO_BUFFER_FRAMES;
                    const uint64_t prevWrapNp = gAudioRt.zt.last_wrap_index;
                    if (tickRingLk) IOLockLock(tickRingLk);
                    volatile Tb376fcAudioIoAudio2EngineStatus *stNp =
                        __atomic_load_n(&gAudioRt.devStatus, __ATOMIC_ACQUIRE);
                    const bool ztAdvNp = tb376fc_audio_zero_ts_advance_ext(
                        stNp, &gAudioRt.zt, gAudioRt.noPasPlayedFrames, nowNp, activeSeed);
                    const uint64_t outPosNp = stNp ? stNp->output_position : 0ull;
                    if (tickRingLk) IOLockUnlock(tickRingLk);
                    if (ztAdvNp) {
                        tb376fc_audio_st_note_wrap(
                            &gAudioRt.stTrace, &gAudioRt.zt, gAudioRt.hwReadCursor, outPosNp);
                        if (Tb376fcAudioTap *tpW = __atomic_load_n(&gAudioRt.tap, __ATOMIC_ACQUIRE)) {
                            if (IOLock *tpLk = __atomic_load_n(&gAudioRt.tapLock, __ATOMIC_ACQUIRE)) {
                                IOLockLock(tpLk);
                                tb376fc_audio_tap_mark_last_wrap(tpW);
                                IOLockUnlock(tpLk);
                            }
                        }
                    }
                    if (ztAdvNp || wantWrapNp > prevWrapNp) {
                        tb376fcAudioQaNoteZeroTs(&gAudioRt.qa, ztAdvNp);
                    }
                }
            }
            if (gAudioRt.qa.active && !gAudioRt.qa.logged_2s) {
                const uint32_t durNow = qaElapsedMs(gAudioRt.qa.start_ticks, mach_absolute_time());
                if (gAudioRt.qa.periods_2s >= kTb376fcAudioQaMaxPeriods || durNow >= 2000u) {
                    gAudioRt.qa.logged_2s = true;
                    qaLogReport(&gAudioRt.qa, durNow);
                    startupTraceLogReport(&gAudioRt.stTrace);
                }
            }
            if (__atomic_load_n(&gAudioRt.engineWanted, __ATOMIC_ACQUIRE) && gAudioRt.hb.active != 0u) {
                Tb376fcAudioHbSnapshot hbSnap;
                if (tb376fc_audio_hb_poll_emit(
                        &gAudioRt.hb, qaElapsedMs(activeStartTicks, mach_absolute_time()),
                        workerPump.underruns, &gAudioRt.zt, &hbSnap) != 0) {
                    hbLogReport(&hbSnap);
                }
            }
            IOSleep(10u);
            continue;
        }

        /* 1. Poll SPF completions FIRST and capture pollTicks BEFORE any DSP/matrix/submit work
         *    (AUD-ZT-01: keeps startup phase absorption armed across completions #1..#24 while
         *     silent/muted so both AW88461 I2C poll jitter on comp #1 and delayed ADSP FIFO bursts
         *     on comps #2..#10 are absorbed cleanly with silent refills -> zt_def == 0, 0 ppm!). */
        IOLockLock(gAudioRt.hwLock);
        uint32_t pollDone = 0u;
        (void)tb376fc_audio_spf_session_poll_done(&gAudioRt.spf, &pollDone);
        const uint64_t pollTicks = mach_absolute_time();
        const uint64_t compPre = static_cast<uint64_t>(gAudioRt.spf.completed_buffers);
        const uint64_t accountedComp = gAudioRt.engineStartCompleted + gAudioRt.streamPeriodsConsumed;
        const uint64_t newComps = (compPre > accountedComp) ? (compPre - accountedComp) : 0ull;
        const bool audioStarted =
            gAudioRt.firstNzLogged || gAudioRt.qa.seen_nz_cont || (gAudioRt.hb.seen_nz != 0u);
        const bool dspRampReadyNow = __atomic_load_n(&gAudioRt.dspRampReady, __ATOMIC_ACQUIRE);
        const int canAbsorbNow = (!audioStarted || !dspRampReadyNow) ? 1 : 0;
        uint64_t absorbNow = 0ull;
        if (gAudioRt.zt.last_wrap_index == 0ull && newComps > 0ull) {
            const uint64_t curPlayedFrames =
                gAudioRt.streamPeriodsConsumed * static_cast<uint64_t>(TB376FC_AUDIO_PERIOD_FRAMES);
            absorbNow = tb376fc_audio_zt_absorb_startup(
                &gAudioRt.zt, curPlayedFrames, newComps, pollTicks, canAbsorbNow);
            if (absorbNow > 0ull) {
                gAudioRt.engineStartCompleted += absorbNow;
                gAudioRt.primeSilentQuota += static_cast<uint32_t>(absorbNow);
                gAudioRt.lastObsHwPlayed = curPlayedFrames;
            }
        }
        if (compPre > gAudioRt.stTraceLastComp) {
            const uint64_t traceDelta = compPre - gAudioRt.stTraceLastComp;
            gAudioRt.stTraceLastComp = compPre;
            tb376fc_audio_st_note_comps(&gAudioRt.stTrace, traceDelta, absorbNow, pollTicks);
        }
        if (tickRingLk) IOLockLock(tickRingLk);
        volatile Tb376fcAudioIoAudio2EngineStatus *stPoll =
            __atomic_load_n(&gAudioRt.devStatus, __ATOMIC_ACQUIRE);
        if (stPoll) {
            tb376fc_audio_st_note_outpos(&gAudioRt.stTrace, stPoll->output_position, pollTicks);
        }
        if (tickRingLk) IOLockUnlock(tickRingLk);
        uint32_t subNow = 0u;
        const uint32_t uflnPreTick = workerPump.underruns;
        bool underrunChecked = false;
        if (gAudioRt.primeSilentQuota > 0u) {
            if (workerPump.prefilled && tb376fc_audio_pump_in_flight(&gAudioRt.spf) == 0u) {
                workerPump.underruns += 1u;
                gAudioRt.spf.underrun_events += 1u;
            }
            underrunChecked = true;
            zeroMem(gAudioRt.tdmOutBuf, sizeof(gAudioRt.tdmOutBuf));
            while (gAudioRt.primeSilentQuota > 0u &&
                   tb376fc_audio_pump_in_flight(&gAudioRt.spf) < workerPump.target_in_flight &&
                   __atomic_load_n(&gAudioRt.engineWanted, __ATOMIC_ACQUIRE)) {
                const int prc = submitDmaPeriodLocked(&gAudioRt, gAudioRt.tdmOutBuf);
                workerPump.next_slot = gAudioRt.dmaPeriodSlot;
                if (prc != TB376FC_AUDIO_OK) break;
                gAudioRt.primeSilentQuota -= 1u;
                workerPump.periods_submitted += 1u;
                const uint32_t flt = tb376fc_audio_pump_in_flight(&gAudioRt.spf);
                if (flt > workerPump.max_in_flight) workerPump.max_in_flight = flt;
            }
        }
        const bool allAbsorbedNow = (newComps > 0ull && absorbNow == newComps && gAudioRt.primeSilentQuota == 0u);
        if (gAudioRt.spf.state != TB376FC_AUDIO_SPF_STARTED) {
            /* SPF stayed STOPPED after failed stream_resume; hold off pumping until recovery. */
        } else if (gAudioRt.zt.phase_aligned == 0u || allAbsorbedNow) {
            if (!underrunChecked && workerPump.prefilled &&
                tb376fc_audio_pump_in_flight(&gAudioRt.spf) == 0u) {
                workerPump.underruns += 1u;
                gAudioRt.spf.underrun_events += 1u;
            }
        } else {
            gAudioRt.tapTickCompBatch = (newComps > 255ull) ? 255u : static_cast<uint32_t>(newComps);
            gAudioRt.tapTickPeriodIdx = 0u;
            gAudioRt.st4TickPeriodIdx = 0u;
            gAudioRt.tapTickAbsorbed = (absorbNow > 0ull) ? 1u : 0u;
            gAudioRt.tapTickAwOn = gAudioRt.streamHwOn ? 1u : 0u;
            gAudioRt.tapTickPrevUnderruns = uflnPreTick;
            gAudioRt.tapTickUnderruns = workerPump.underruns;
            (void)tb376fc_audio_pump_step(
                &workerPump, &gAudioRt.spf, gAudioRt.dmaBuf.va, gAudioRt.dmaBuf.pa,
                workerPumpRenderCb, &gAudioRt, gAudioRt.tdmOutBuf, &subNow);
        }
        tb376fcAudioQaObserveUnderruns(&gAudioRt.qa, workerPump.underruns);
        if (subNow > 0u) {
            (void)__atomic_fetch_add(
                &tb376fc_audio_frames_tx,
                static_cast<uint64_t>(subNow) * TB376FC_AUDIO_PERIOD_FRAMES,
                __ATOMIC_RELAXED);
            gAudioRt.dmaPeriodSlot = workerPump.next_slot;
        }
        const uint64_t curComp = static_cast<uint64_t>(gAudioRt.spf.completed_buffers);
        const uint64_t postTicks = (curComp == compPre) ? pollTicks : mach_absolute_time();
        if (curComp > gAudioRt.stTraceLastComp) {
            const uint64_t postDelta = curComp - gAudioRt.stTraceLastComp;
            gAudioRt.stTraceLastComp = curComp;
            tb376fc_audio_st_note_comps(&gAudioRt.stTrace, postDelta, 0ull, postTicks);
        }
        const uint64_t hwPlayed = (curComp >= gAudioRt.engineStartCompleted)
            ? ((curComp - gAudioRt.engineStartCompleted) * static_cast<uint64_t>(TB376FC_AUDIO_PERIOD_FRAMES))
            : 0ull;
        if (gAudioRt.zt.phase_aligned != 0u && !allAbsorbedNow && hwPlayed > gAudioRt.lastObsHwPlayed) {
            tb376fc_audio_zt_observe_period(&gAudioRt.zt, hwPlayed, postTicks);
            gAudioRt.lastObsHwPlayed = hwPlayed;
        }
        IOLockUnlock(gAudioRt.hwLock);

        /* 2. Advance crystal-locked minimum-envelope ZeroTimeStamp (0 deferrals, 0 ppm deadband,
         *    guarded by engineWanted + seed so a racing stopIO->startIO cannot be clobbered!) */
        if (__atomic_load_n(&gAudioRt.engineWanted, __ATOMIC_ACQUIRE) &&
            __atomic_load_n(&gAudioRt.engineSeed, __ATOMIC_ACQUIRE) == activeSeed) {
            const uint64_t wantWrap = hwPlayed / TB376FC_AUDIO_IO_BUFFER_FRAMES;
            const uint64_t prevWrap = gAudioRt.zt.last_wrap_index;
            if (tickRingLk) IOLockLock(tickRingLk);
            volatile Tb376fcAudioIoAudio2EngineStatus *stAdv =
                __atomic_load_n(&gAudioRt.devStatus, __ATOMIC_ACQUIRE);
            const bool ztAdv = tb376fc_audio_zero_ts_advance_ext(
                stAdv, &gAudioRt.zt, hwPlayed, mach_absolute_time(), activeSeed);
            const uint64_t outPosAdv = stAdv ? stAdv->output_position : 0ull;
            if (tickRingLk) IOLockUnlock(tickRingLk);
            if (ztAdv) {
                tb376fc_audio_st_note_wrap(
                    &gAudioRt.stTrace, &gAudioRt.zt, gAudioRt.hwReadCursor, outPosAdv);
                if (Tb376fcAudioTap *tpW = __atomic_load_n(&gAudioRt.tap, __ATOMIC_ACQUIRE)) {
                    if (IOLock *tpLk = __atomic_load_n(&gAudioRt.tapLock, __ATOMIC_ACQUIRE)) {
                        IOLockLock(tpLk);
                        tb376fc_audio_tap_mark_last_wrap(tpW);
                        IOLockUnlock(tpLk);
                    }
                }
            }
            if (ztAdv || wantWrap > prevWrap) {
                tb376fcAudioQaNoteZeroTs(&gAudioRt.qa, ztAdv);
            }
        }

        /* 3. Advance per-chip paced AW88461 unmute state machine (1 chip/step, ZERO 40 ms stall!) */
        bool awImmediateNext = false;
        if (!hwMuted && awUnmutePhase < TB376FC_AUDIO_AW_UNMUTE_DONE &&
            tb376fc_audio_spf_can_unmute_amps(
                TB376FC_AUDIO_OK, gAudioRt.spf.state, gAudioRt.spfDiag.graph_quiesced, hwMuted) &&
            mach_absolute_time() >= awUnmuteNextTicks) {
            uint32_t waitUs = 0u;
            IOLockLock(gAudioRt.hwLock);
            const int awRc = tb376fc_audio_aw_power_on_step_paced(
                &gAudioRt.hwOps, &gAudioRt.awState, TB376FC_AUDIO_HW_FIXED_VOL_PCT,
                &awUnmutePhase, &awUnmuteTries, &awUnmuteSubstep, &waitUs);
            if (awRc != TB376FC_AUDIO_OK) {
                if (gAudioRt.awState.powered_on) {
                    (void)tb376fc_audio_aw_set_stream_active(&gAudioRt.hwOps, &gAudioRt.awState, false, 0u);
                }
                awUnmutePhase = TB376FC_AUDIO_AW_UNMUTE_DONE;
                awUnmuteSubstep = 0u;
                gAudioRt.streamHwOn = false;
                __atomic_store_n(&gAudioRt.dspRampReady, false, __ATOMIC_RELEASE);
            } else if (awUnmutePhase >= TB376FC_AUDIO_AW_UNMUTE_DONE) {
                gAudioRt.streamHwOn = (gAudioRt.awState.powered_on && !gAudioRt.awState.muted);
                /* AUD-RAMP-01 + AUD-ZT-01: Release DSP 20 ms soft ramp-in ONLY NOW after Phase 3
                 * clears HMUTE, keep target_in_flight constant at 60 ms (ZERO cursor freeze!),
                 * and use software-tracked r04/r05 (ZERO slow bit-bang I2C reads under hwLock). */
                __atomic_store_n(&gAudioRt.dspRampReady, gAudioRt.streamHwOn, __ATOMIC_RELEASE);
                const uint32_t awOnMs = qaElapsedMs(activeStartTicks, mach_absolute_time());
                uint32_t probeCh = 0u;
                for (uint32_t c = 0u; c < TB376FC_AUDIO_AW_CHANNELS; ++c) {
                    if ((gAudioRt.awState.verified_mask & (1u << c)) != 0u) {
                        probeCh = c;
                        break;
                    }
                }
                const uint16_t r04 = gAudioRt.streamHwOn
                    ? static_cast<uint16_t>(
                          gAudioRt.awState.base_sysctrl[probeCh] &
                          static_cast<uint16_t>(~TB376FC_AUDIO_AW_SYSCTRL_SAFE_MUTE))
                    : static_cast<uint16_t>(
                          gAudioRt.awState.base_sysctrl[probeCh] | TB376FC_AUDIO_AW_SYSCTRL_SAFE_MUTE);
                const uint16_t r05 = static_cast<uint16_t>(
                    (gAudioRt.awState.base_sysctrl2[probeCh] &
                     static_cast<uint16_t>(~TB376FC_AUDIO_AW_VOL_MASK)) |
                    gAudioRt.awState.cur_vol_raw);
                tb376fcAudioQaNoteAwOn(&gAudioRt.qa, awOnMs, r04, r05);
            }
            IOLockUnlock(gAudioRt.hwLock);
            if (awUnmutePhase >= TB376FC_AUDIO_AW_UNMUTE_DONE) {
                IOLog("[tb376fc-audio] stream on aw_hw=%u aw_vol=%u pre=%u cap_db=%u hw_mute=0\n",
                      gAudioRt.streamHwOn ? 1u : 0u,
                      static_cast<unsigned>(TB376FC_AUDIO_HW_FIXED_VOL_PCT),
                      static_cast<unsigned>(lastPreSub),
                      static_cast<unsigned>(__atomic_load_n(&gAudioRt.daytimeCapDb, __ATOMIC_RELAXED)));
            } else if (waitUs > 0u) {
                clock_interval_to_deadline(waitUs, kMicrosecondScale, &awUnmuteNextTicks);
            } else {
                awImmediateNext = true;
            }
        }

        /* 3b. Non-blocking RO AW88461 SYSST/SYSINT check at t=1s & t=4s (0 writes, 0 ops when hwMuted!) */
        if (gAudioRt.st4AwProbePending != 0u && !hwMuted && !gAudioRt.noPasFallback &&
            gAudioRt.streamHwOn && awUnmutePhase >= TB376FC_AUDIO_AW_UNMUTE_DONE) {
            const uint32_t awSlot = (gAudioRt.st4AwProbePending == 1u)
                ? TB376FC_AUDIO_AW_SLOT_1S
                : TB376FC_AUDIO_AW_SLOT_4S;
            gAudioRt.st4AwProbePending = 0u;
            IOLockLock(gAudioRt.hwLock);
            st4SampleAwDiagLocked(&gAudioRt, awSlot);
            IOLockUnlock(gAudioRt.hwLock);
        }

        if (gAudioRt.qa.active && !gAudioRt.qa.logged_2s) {
            const uint32_t durNow = qaElapsedMs(gAudioRt.qa.start_ticks, mach_absolute_time());
            if (gAudioRt.qa.periods_2s >= kTb376fcAudioQaMaxPeriods || durNow >= 2000u) {
                gAudioRt.qa.logged_2s = true;
                qaLogReport(&gAudioRt.qa, durNow);
                startupTraceLogReport(&gAudioRt.stTrace);
                if (gAudioRt.st4Win.active != 0u && gAudioRt.st4Win.logged_2s == 0u) {
                    gAudioRt.st4Win.logged_2s = 1u;
                    st4LogReport(&gAudioRt, "2s");
                }
            }
        }
        if (gAudioRt.st4Win.active != 0u && gAudioRt.st4Win.logged_5s == 0u &&
            gAudioRt.st4Win.total_periods >= TB376FC_AUDIO_WIN_END_PERIOD) {
            gAudioRt.st4Win.logged_5s = 1u;
            st4LogReport(&gAudioRt, "5s");
        }

        /* 4. Lightweight bounded mid-stream QA heartbeat (<= 1 compact IOLog every 10s while active) */
        if (__atomic_load_n(&gAudioRt.engineWanted, __ATOMIC_ACQUIRE) && gAudioRt.hb.active != 0u) {
            Tb376fcAudioHbSnapshot hbSnap;
            if (tb376fc_audio_hb_poll_emit(
                    &gAudioRt.hb, qaElapsedMs(activeStartTicks, mach_absolute_time()),
                    workerPump.underruns, &gAudioRt.zt, &hbSnap) != 0) {
                hbLogReport(&hbSnap);
            }
        }

        if (!awImmediateNext) {
            const bool inStartupAlign =
                (gAudioRt.zt.last_wrap_index == 0ull) &&
                (gAudioRt.streamPeriodsConsumed < TB376FC_AUDIO_ZT_STARTUP_ALIGN_PERIODS) &&
                (gAudioRt.zt.prime_absorbed < TB376FC_AUDIO_ZT_MAX_PRIME_ABSORB) &&
                (!(gAudioRt.firstNzLogged || gAudioRt.qa.seen_nz_cont || (gAudioRt.hb.seen_nz != 0u)) ||
                 !__atomic_load_n(&gAudioRt.dspRampReady, __ATOMIC_ACQUIRE));
            IOSleep((gAudioRt.zt.phase_aligned == 0u || inStartupAlign || awUnmutePhase < TB376FC_AUDIO_AW_UNMUTE_DONE)
                        ? 1u
                        : TB376FC_AUDIO_PUMP_POLL_MS);
        }
    }
    if ((gAudioRt.rpmhStreamHeld || gAudioRt.dpRpmhHeld || gAudioRt.micRpmhHeld) && gAudioRt.hwLock) {
        IOLockLock(gAudioRt.hwLock);
        if (gAudioRt.rpmhStreamHeld) {
            audioRpmhReleaseLocked(&gAudioRt);
            gAudioRt.rpmhStreamHeld = false;
        }
        if (gAudioRt.dpRpmhHeld) {
            audioRpmhReleaseLocked(&gAudioRt);
            gAudioRt.dpRpmhHeld = false;
        }
        if (gAudioRt.micRpmhHeld) {
            audioRpmhReleaseLocked(&gAudioRt);
            gAudioRt.micRpmhHeld = false;
        }
        IOLockUnlock(gAudioRt.hwLock);
    }
    __atomic_store_n(&gAudioRt.workerRunning, 0u, __ATOMIC_RELEASE);
    thread_terminate(current_thread());
}

}  // namespace

extern "C" bool tb376fc_audio_glink_is_ready(void) {
    if (!__atomic_load_n(&gAudioRtPtr, __ATOMIC_ACQUIRE)) return false;
    return gAudioRt.stageA1Done && gAudioRt.stageA2Done && !gAudioRt.noPasFallback &&
           !__atomic_load_n(&gAudioRt.stopRequested, __ATOMIC_ACQUIRE) &&
           gAudioRt.hwLock != nullptr;
}

extern "C" int tb376fc_audio_glink_open_channel(const char *name, uint16_t *out_lcid) {
    if (!name || !out_lcid || name[0] == '\0') return TB376FC_AUDIO_ERR_ARG;
    *out_lcid = 0u;
    if (!tb376fc_audio_glink_is_ready()) return TB376FC_AUDIO_ERR_NOT_READY;

    AudioHwAndRpmhGuard hwGuard(&gAudioRt);
    Tb376fcIpc2GlinkChannel *ch = findGlinkChByNameRt(&gAudioRt.glink, name);
    int rc = TB376FC_AUDIO_OK;
    if (!ch || !ch->local_open) {
        uint16_t newLcid = 0u;
        rc = mapIpc2Rc(tb376fc_ipc2_glink_open_channel(&gAudioRt.glink, name, &newLcid));
        ch = findGlinkChByNameRt(&gAudioRt.glink, name);
    }
    if (rc == TB376FC_AUDIO_OK) {
        /* Drain pending RX events briefly (max 4 ms) while preserving Audio GPR packets */
        for (uint32_t i = 0u; i < 8u; ++i) {
            uint32_t doneDelta = 0u;
            (void)tb376fc_audio_spf_session_poll_done(&gAudioRt.spf, &doneDelta);
            ch = findGlinkChByNameRt(&gAudioRt.glink, name);
            if (ch && ch->local_open_acked && ch->remote_open && ch->lcid != 0u) break;
            IODelay(500u);
        }
        if (ch && ch->local_open_acked && ch->remote_open && ch->lcid != 0u) {
            /* Ensure >= 4 local RX intents (1024 B each) are posted for BATTMGR responses/notifies */
            while (ch->next_local_iid <= 4u) {
                uint32_t iid = 0u;
                if (tb376fc_ipc2_glink_post_rx_intent(&gAudioRt.glink, ch->lcid, 1024u, &iid) != TB376FC_IPC2_OK) {
                    break;
                }
            }
            *out_lcid = ch->lcid;
            rc = TB376FC_AUDIO_OK;
        } else {
            rc = TB376FC_AUDIO_ERR_NOT_READY;
        }
    }
    return rc;
}

extern "C" int tb376fc_audio_glink_send(uint16_t lcid, const void *payload, uint32_t payload_len) {
    if (lcid == 0u || !payload || payload_len == 0u) return TB376FC_AUDIO_ERR_ARG;
    if (!tb376fc_audio_glink_is_ready()) return TB376FC_AUDIO_ERR_NOT_READY;

    AudioHwAndRpmhGuard hwGuard(&gAudioRt);
    Tb376fcIpc2GlinkChannel *ch = findGlinkChByLcidRt(&gAudioRt.glink, lcid);
    if (!ch || !ch->local_open_acked || !ch->remote_open) {
        return TB376FC_AUDIO_ERR_NOT_READY;
    }
    if (!chHasRemoteIntentRt(&gAudioRt.glink, ch, payload_len)) {
        const uint32_t reqSz = (payload_len < 512u) ? 512u : payload_len;
        (void)tb376fc_ipc2_glink_send_rx_intent_req(&gAudioRt.glink, lcid, reqSz);
        for (uint32_t i = 0u; i < 8u; ++i) {
            uint32_t doneDelta = 0u;
            (void)tb376fc_audio_spf_session_poll_done(&gAudioRt.spf, &doneDelta);
            if (chHasRemoteIntentRt(&gAudioRt.glink, ch, payload_len)) break;
            IODelay(200u);
        }
    }
    int rc = TB376FC_AUDIO_ERR_NOT_READY;
    if (chHasRemoteIntentRt(&gAudioRt.glink, ch, payload_len)) {
        rc = mapIpc2Rc(tb376fc_ipc2_glink_send_tx_data(&gAudioRt.glink, lcid, payload, payload_len, 0u));
    }
    return rc;
}

extern "C" int tb376fc_audio_glink_recv(
    uint16_t lcid,
    void *out_buf,
    uint32_t out_cap,
    uint32_t *out_len) {
    if (out_len) *out_len = 0u;
    if (lcid == 0u || !out_buf || out_cap == 0u || !out_len) return TB376FC_AUDIO_ERR_ARG;
    if (!tb376fc_audio_glink_is_ready()) return TB376FC_AUDIO_ERR_NOT_READY;

    AudioHwAndRpmhGuard hwGuard(&gAudioRt);
    uint32_t doneDelta = 0u;
    (void)tb376fc_audio_spf_session_poll_done(&gAudioRt.spf, &doneDelta);
    /* Legacy SmartBattery path: non-destructive pop excluding UCSI/AltMode owners (0x800b/0x800c) */
    return audioMuxPopSideRxLocked(&gAudioRt, lcid, 0u, true, out_buf, out_cap, out_len);
}

extern "C" bool tb376fc_audio_mux_is_ready(void) {
    return tb376fc_audio_glink_is_ready();
}

extern "C" int tb376fc_audio_mux_glink_open(
    const char *channel_name,
    uint32_t owner_filter,
    uint16_t *out_lcid) {
    (void)owner_filter;
    return tb376fc_audio_glink_open_channel(channel_name, out_lcid);
}

extern "C" int tb376fc_audio_mux_glink_send(
    uint16_t lcid,
    const void *payload,
    uint32_t payload_len) {
    return tb376fc_audio_glink_send(lcid, payload, payload_len);
}

extern "C" int tb376fc_audio_mux_glink_recv(
    uint16_t lcid,
    uint32_t owner_filter,
    void *out_buf,
    uint32_t out_cap,
    uint32_t *out_len) {
    if (out_len) *out_len = 0u;
    if (lcid == 0u || !out_buf || out_cap == 0u || !out_len) return TB376FC_AUDIO_ERR_ARG;
    if (!tb376fc_audio_glink_is_ready()) return TB376FC_AUDIO_ERR_NOT_READY;

    AudioHwAndRpmhGuard hwGuard(&gAudioRt);
    uint32_t doneDelta = 0u;
    (void)tb376fc_audio_spf_session_poll_done(&gAudioRt.spf, &doneDelta);
    return audioMuxPopSideRxLocked(&gAudioRt, lcid, owner_filter, false, out_buf, out_cap, out_len);
}

extern "C" int tb376fc_audio_gpr_tx_send(const void *gpr_pkt, uint32_t pkt_len) {
    if (!gpr_pkt || pkt_len < TB376FC_AUDIO_GPR_HDR_BYTES) return TB376FC_AUDIO_ERR_ARG;
    if (!tb376fc_audio_glink_is_ready() || gAudioRt.a1Res.glink_gpr_lcid == 0u) {
        return TB376FC_AUDIO_ERR_NOT_READY;
    }
    return tb376fc_audio_glink_send(gAudioRt.a1Res.glink_gpr_lcid, gpr_pkt, pkt_len);
}

extern "C" int tb376fc_audio_gpr_tx_recv(void *out_buf, uint32_t out_cap, uint32_t *out_len) {
    return tb376fc_audio_mux_glink_recv(
        TB376FC_AUDIO_GPR_TX_SENTINEL_LCID, 0u, out_buf, out_cap, out_len);
}

extern "C" int tb376fc_audio_gpr_dp_recv(void *out_buf, uint32_t out_cap, uint32_t *out_len) {
    return tb376fc_audio_mux_glink_recv(
        TB376FC_AUDIO_GPR_DP_SENTINEL_LCID, 0u, out_buf, out_cap, out_len);
}

static int audioRpmhExternalHold(bool *slotHeld, bool hold) {
    if (!slotHeld) return TB376FC_AUDIO_ERR_ARG;
    if (!tb376fc_audio_glink_is_ready()) {
        return hold ? TB376FC_AUDIO_ERR_NOT_READY : TB376FC_AUDIO_OK;
    }
    bool revoted = false;
    bool wakeAfter = false;
    IOLockLock(gAudioRt.hwLock);
    if (hold) {
        if (!*slotHeld) {
            *slotHeld = audioRpmhAcquireLocked(&gAudioRt, &revoted);
            if (revoted) {
                wakeAfter = true;
            }
        }
    } else if (*slotHeld) {
        audioRpmhReleaseLocked(&gAudioRt);
        *slotHeld = false;
        wakeAfter = tb376fc_audio_rpmh_guard_should_wake(
            gAudioRt.rpmhRef.refcount, audioReadPanelOn(), false);
    }
    const bool nowHeld = *slotHeld;
    IOLockUnlock(gAudioRt.hwLock);
    if (wakeAfter) {
        wakeAudioWorker();
    }
    return (hold && !nowHeld) ? TB376FC_AUDIO_ERR_NOT_READY : TB376FC_AUDIO_OK;
}

extern "C" int tb376fc_audio_rpmh_stream_hold(bool hold) {
    return audioRpmhExternalHold(&gAudioRt.dpRpmhHeld, hold);
}

extern "C" int tb376fc_audio_rpmh_mic_hold(bool hold) {
    return audioRpmhExternalHold(&gAudioRt.micRpmhHeld, hold);
}

extern "C" int tb376fc_audio_lpass_smmu_map_dma(
    uint64_t pa,
    uint32_t bytes,
    uint32_t *out_iova) {
    if (out_iova) *out_iova = 0u;
    if (!out_iova || bytes == 0u || tb376fc_audio_is_forbidden_pa(pa, bytes)) {
        return TB376FC_AUDIO_ERR_ARG;
    }
    if (!tb376fc_audio_glink_is_ready() || !gAudioRt.lpassDom.hw_programmed) {
        return TB376FC_AUDIO_ERR_NOT_READY;
    }
    uint64_t iova64 = 0ull;
    int rc = TB376FC_AUDIO_ERR_NOT_READY;
    {
        AudioHwAndRpmhGuard hwGuard(&gAudioRt);
        rc = mapIpc2Rc(tb376fc_ipc2_smmu_alloc_and_map(
            &gAudioRt.lpassDom, &gAudioRt.safeIpcOps, pa, bytes, 0x1000ull,
            TB376FC_IPC2_SMMU_PERM_RW, TB376FC_IPC2_SMMU_ATTR_WB, &iova64));
    }
    if (rc == TB376FC_AUDIO_OK) {
        *out_iova = static_cast<uint32_t>(iova64);
    }
    return rc;
}

extern "C" int tb376fc_audio_lpass_smmu_unmap_dma(uint32_t iova, uint32_t bytes) {
    if (iova == 0u || bytes == 0u) return TB376FC_AUDIO_ERR_ARG;
    if (!tb376fc_audio_glink_is_ready() || !gAudioRt.lpassDom.hw_programmed) {
        return TB376FC_AUDIO_ERR_NOT_READY;
    }
    AudioHwAndRpmhGuard hwGuard(&gAudioRt);
    return mapIpc2Rc(tb376fc_ipc2_smmu_unmap_range(
        &gAudioRt.lpassDom, &gAudioRt.safeIpcOps, static_cast<uint64_t>(iova), bytes));
}

extern "C" void tb376fc_audio_runtime_attach_ring(
    Tb376fcAudioPcmRing *ring,
    Tb376fcAudioDspLimiter *limiter,
    Tb376fcAudioPcmFormat stream_fmt) {
    if (!ensureAudioRt()) return;
    IOLock *lk = ensureAudioRingLock(&gAudioRt);
    if (lk) IOLockLock(lk);
    __atomic_store_n(&gAudioRt.devFmt, stream_fmt, __ATOMIC_RELEASE);
    gAudioRt.hwReadCursor = 0ull;
    gAudioRt.ringZeroed = true;
    __atomic_store_n(&gAudioRt.devLimiter, limiter, __ATOMIC_RELEASE);
    __atomic_store_n(&gAudioRt.devRing, ring, __ATOMIC_RELEASE);
    if (lk) IOLockUnlock(lk);
}

extern "C" void tb376fc_audio_runtime_attach_status(
    volatile Tb376fcAudioIoAudio2EngineStatus *status_buf,
    uint64_t *io_nonzero_frames) {
    if (!ensureAudioRt()) return;
    IOLock *lk = ensureAudioRingLock(&gAudioRt);
    if (lk) IOLockLock(lk);
    __atomic_store_n(&gAudioRt.devNonZeroFrames, io_nonzero_frames, __ATOMIC_RELEASE);
    __atomic_store_n(&gAudioRt.devStatus, status_buf, __ATOMIC_RELEASE);
    if (lk) IOLockUnlock(lk);
}

extern "C" uint32_t tb376fc_audio_runtime_get_cap_db(void) {
    if (!__atomic_load_n(&gAudioRtPtr, __ATOMIC_ACQUIRE)) return TB376FC_AUDIO_DEFAULT_CAP_DB;
    const uint32_t c = __atomic_load_n(&gAudioRt.daytimeCapDb, __ATOMIC_ACQUIRE);
    return (c <= TB376FC_AUDIO_MAX_CAP_DB) ? c : TB376FC_AUDIO_DEFAULT_CAP_DB;
}

extern "C" bool tb376fc_audio_runtime_is_hw_muted(void) {
    if (!__atomic_load_n(&gAudioRtPtr, __ATOMIC_ACQUIRE)) return false;
    return __atomic_load_n(&gAudioRt.hwMuteLock, __ATOMIC_ACQUIRE);
}

extern "C" void tb376fc_audio_runtime_set_seed(uint64_t seed) {
    if (!ensureAudioRt()) return;
    __atomic_store_n(&gAudioRt.engineSeed, seed, __ATOMIC_RELEASE);
}

extern "C" void tb376fc_audio_runtime_set_anchor(uint64_t seed, uint64_t anchor_host_time) {
    if (!ensureAudioRt()) return;
    __atomic_store_n(&gAudioRt.startIoTicks, anchor_host_time, __ATOMIC_RELEASE);
    __atomic_store_n(&gAudioRt.engineSeed, seed, __ATOMIC_RELEASE);
}

extern "C" int tb376fc_audio_runtime_notify_engine(bool running, uint32_t volume_pct, bool muted) {
    if (!ensureAudioRt()) return TB376FC_AUDIO_ERR_NOT_READY;
    /* Lock-free atomic state handoff to audioWorkerThread:
     * ZERO hwLock contention and ZERO bit-bang I2C on audiomxd's Mach IPC thread! */
    const uint32_t capDb = tb376fc_audio_runtime_get_cap_db();
    uint32_t clampedVol = 0u;
    bool normMuted = false;
    uint32_t gainQ15 = 0u;
    (void)tb376fc_audio_apply_volume_control_log(
        running, volume_pct, muted, capDb,
        &clampedVol, &normMuted, &gainQ15, nullptr);
    const bool wasWanted = __atomic_load_n(&gAudioRt.engineWanted, __ATOMIC_ACQUIRE);
    if (running && !wasWanted && __atomic_load_n(&gAudioRt.startIoTicks, __ATOMIC_ACQUIRE) == 0ull) {
        __atomic_store_n(&gAudioRt.startIoTicks, mach_absolute_time(), __ATOMIC_RELEASE);
    }
    __atomic_store_n(&gAudioRt.targetVolPct, clampedVol, __ATOMIC_RELEASE);
    __atomic_store_n(&gAudioRt.targetMuted, normMuted, __ATOMIC_RELEASE);
    __atomic_store_n(&gAudioRt.targetGainQ15, gainQ15, __ATOMIC_RELEASE);
    __atomic_store_n(&gAudioRt.engineWanted, running, __ATOMIC_RELEASE);
    wakeAudioWorker();
    return TB376FC_AUDIO_OK;
}

extern "C" void tb376fc_audio_notify_wake(void) {
    /* AUD-SLEEP-01: Instant wakeup out of 5000 ms post-T4 S2Idle sleep via IOLockWakeup
     * so APPS_RSC_DRV2 cx/mx/xo re-vote executes immediately on display/S2Idle wake! */
    wakeAudioWorker();
}

extern "C" int tb376fc_audio_probe(void) {
    if (queryAudioBootMode() != TB376FC_AUDIO_MODE_PROBE) return TB376FC_AUDIO_OK;
    if (!ensureAudioRt()) return TB376FC_AUDIO_ERR_MMIO;
    tb376fc_audio_mode = static_cast<uint32_t>(TB376FC_AUDIO_MODE_PROBE);
    if (!ensureBaseWindows(&gAudioRt)) {
        tb376fc_audio_status = TB376FC_AUDIO_ERR_MMIO;
        return TB376FC_AUDIO_ERR_MMIO;
    }
    __atomic_store_n(&gAudioRt.allowWrites, false, __ATOMIC_RELEASE);
    (void)tb376fc_ipc2_probe();

    void *smemVirt = nullptr;
    size_t smemBytes = 0u;
    (void)tb376fc_ipc2_get_smem_region(&smemVirt, &smemBytes);

    Tb376fcAudioHwOps roOps{};
    roOps.ctx = &gAudioRt;
    roOps.read32 = xnuAudioRead32;
    roOps.dsb = xnuAudioDsb;
    roOps.udelay = xnuAudioUdelay;

    const int rc = tb376fc_audio_ro_probe_core(
        &roOps, tb376fc_ipc2_get_mmio_ops(), smemVirt, smemBytes, &gAudioRt.lastRoProbe);
    tb376fc_audio_aw_mask = gAudioRt.lastRoProbe.aw_reset_high_mask;
    tb376fc_audio_stage = static_cast<uint32_t>(TB376FC_AUDIO_STAGE_RO_PROBED);
    tb376fc_audio_status = rc;
    IOLog("[tb376fc-audio] RO probe rc=%d se5=%u spk_hs=%u aw_rst=0x%x smem=%u cb11_clean=%u\n",
          rc, gAudioRt.lastRoProbe.se5_ready ? 1u : 0u, gAudioRt.lastRoProbe.speaker_id_hs ? 1u : 0u,
          static_cast<unsigned>(gAudioRt.lastRoProbe.aw_reset_high_mask),
          gAudioRt.lastRoProbe.smem_ok ? 1u : 0u, gAudioRt.lastRoProbe.smmu_cb11_clean ? 1u : 0u);
    return rc;
}

extern "C" {
__attribute__((weak)) int tb376fc_imu_start(void) { return -19; }
__attribute__((weak)) int tb376fc_mic_start(void) { return -19; }
__attribute__((weak)) int tb376fc_iris_vpu_start(void) { return -19; }
__attribute__((weak)) int tb376fc_usb_otg_start(void) { return -19; }
__attribute__((weak)) void tb376fc_dp_audio_note_speaker_uc(uint32_t, int, int, const char *) {}
}

static volatile uint32_t gPeriphLauncherOnce = 0u;

static void periphLauncherThread(void *, wait_result_t) {
    /* Guarantee USB console is fully online before peripheral MMIO launch */
    IOSleep(4000u);
    uint32_t periphEn = 1u;
    if (PE_parse_boot_argn("tb376fc-periph", &periphEn, sizeof(periphEn)) && periphEn == 0u) {
        IOLog("[tb376fc-periph] disabled by tb376fc-periph=0\n");
        thread_terminate(current_thread());
        return;
    }

    IOLog("[tb376fc-periph] launching imu\n");
    IOSleep(500u);
    (void)tb376fc_imu_start();

    IOLog("[tb376fc-periph] launching mic\n");
    IOSleep(500u);
    (void)tb376fc_mic_start();

    IOLog("[tb376fc-periph] launching vpu\n");
    IOSleep(500u);
    (void)tb376fc_iris_vpu_start();

    IOLog("[tb376fc-periph] launching usb_otg\n");
    IOSleep(500u);
    (void)tb376fc_usb_otg_start();

    IOLog("[tb376fc-periph] all 4 peripheral workers launched\n");
    thread_terminate(current_thread());
}

extern "C" int tb376fc_audio_start(void) {
    const Tb376fcAudioMode mode = queryAudioBootMode();
    if (mode == TB376FC_AUDIO_MODE_PROBE) return tb376fc_audio_probe();
    if (mode == TB376FC_AUDIO_MODE_OFF) {
        tb376fc_audio_mode = static_cast<uint32_t>(TB376FC_AUDIO_MODE_OFF);
        return TB376FC_AUDIO_OK;
    }
    if (__atomic_exchange_n(&gAudioStartOnce, 1u, __ATOMIC_ACQ_REL) != 0u) {
        return TB376FC_AUDIO_OK;
    }
    if (!ensureAudioRt()) {
        tb376fc_audio_status = TB376FC_AUDIO_ERR_MMIO;
        return TB376FC_AUDIO_ERR_MMIO;
    }
    gAudioRt.bootMode = mode;
    tb376fc_audio_mode = static_cast<uint32_t>(mode);
    if (!ensureBaseWindows(&gAudioRt)) {
        tb376fc_audio_status = TB376FC_AUDIO_ERR_MMIO;
        return TB376FC_AUDIO_ERR_MMIO;
    }
    thread_t th = THREAD_NULL;
    __atomic_store_n(&gAudioRt.stopRequested, false, __ATOMIC_RELEASE);
    __atomic_store_n(&gAudioRt.workerRunning, 1u, __ATOMIC_RELEASE);
    if (kernel_thread_start(audioWorkerThread, nullptr, &th) != KERN_SUCCESS) {
        __atomic_store_n(&gAudioRt.workerRunning, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gAudioStartOnce, 0u, __ATOMIC_RELEASE);
        tb376fc_audio_status = TB376FC_AUDIO_ERR_NOT_READY;
        return TB376FC_AUDIO_ERR_NOT_READY;
    }
    thread_deallocate(th);
    gAudioRt.workerStarted = true;
    /* Defer secondary peripheral launches to async worker after USB console is online */
    if (__atomic_exchange_n(&gPeriphLauncherOnce, 1u, __ATOMIC_ACQ_REL) == 0u) {
        thread_t periphTh = THREAD_NULL;
        if (kernel_thread_start(periphLauncherThread, nullptr, &periphTh) == KERN_SUCCESS && periphTh != THREAD_NULL) {
            thread_deallocate(periphTh);
        }
    }
    return TB376FC_AUDIO_OK;
}

extern "C" int tb376fc_audio_stop(void) {
    if (!__atomic_load_n(&gAudioRtPtr, __ATOMIC_ACQUIRE)) return TB376FC_AUDIO_OK;
    __atomic_store_n(&gAudioRt.stopRequested, true, __ATOMIC_RELEASE);
    __atomic_store_n(&gAudioRt.engineWanted, false, __ATOMIC_RELEASE);
    wakeAudioWorker();
    /* Join audioWorkerThread BEFORE tearing down SPF/codec/appsRsc/publishedDev */
    for (uint32_t wait = 0u; wait < 500u; ++wait) {
        if (__atomic_load_n(&gAudioRt.workerRunning, __ATOMIC_ACQUIRE) == 0u) break;
        wakeAudioWorker();
        IOSleep(10u);
    }
    const bool workerStopped = (__atomic_load_n(&gAudioRt.workerRunning, __ATOMIC_ACQUIRE) == 0u);
    IOService *dev = __atomic_exchange_n(&gAudioRt.publishedDev, nullptr, __ATOMIC_ACQ_REL);
    if (dev) {
        (void)dev->terminate(kIOServiceRequired | kIOServiceSynchronous);
        dev->release();
    }
    if (gAudioRt.stageA2Done && gAudioRt.hwLock && !gAudioRt.noPasFallback) {
        {
            AudioHwAndRpmhGuard hwGuard(&gAudioRt);
            (void)tb376fc_audio_aw_set_stream_active(&gAudioRt.hwOps, &gAudioRt.awState, false, 0u);
            (void)tb376fc_audio_spf_session_stop_and_close(
                &gAudioRt.spf, &gAudioRt.lpassDom, tb376fc_ipc2_get_mmio_ops(), 256u, 1000u);
            gAudioRt.streamHwOn = false;
        }
        if (workerStopped) {
            IOLockLock(gAudioRt.hwLock);
            unmapMmioWin(&gAudioRt.appsRsc);
            IOLockUnlock(gAudioRt.hwLock);
        }
    }
    if (workerStopped) {
        gAudioRt.workerStarted = false;
    }
    return TB376FC_AUDIO_OK;
}

extern "C" bool tb376fc_audio_is_active(void) {
    if (!__atomic_load_n(&gAudioRtPtr, __ATOMIC_ACQUIRE)) return false;
    return gAudioRt.stageA2Done;
}

/* Strong override for USB-DBG CMD_AUDIO_TAP_PULL (0x8C, magic "AUDT", PKT 0x09).
 * Takes ONLY tapLock (never hwLock -> zero deadlock risk, <= 25 us copy). */
extern "C" uint32_t tb376fc_audio_tap_pull(uint8_t *outBuf, uint32_t outCap) {
    if (!outBuf || outCap < TB376FC_AUDIO_TAP_HEADER_BYTES) return 0u;
    AudioRuntime *rt = __atomic_load_n(&gAudioRtPtr, __ATOMIC_ACQUIRE);
    if (!rt) return 0u;
    IOLock *lk = __atomic_load_n(&rt->tapLock, __ATOMIC_ACQUIRE);
    if (!lk) return 0u;
    IOLockLock(lk);
    Tb376fcAudioTap *tp = __atomic_load_n(&rt->tap, __ATOMIC_ACQUIRE);
    const uint32_t got = tp ? tb376fc_audio_tap_serialize(tp, outBuf, outCap) : 0u;
    IOLockUnlock(lk);
    return got;
}

#else // TB376FC_AUDIO_HOST_TEST

extern "C" uint32_t tb376fc_audio_tap_pull(uint8_t *outBuf, uint32_t outCap) {
    (void)outBuf;
    (void)outCap;
    return 0u;
}

extern "C" int tb376fc_audio_probe(void) { return TB376FC_AUDIO_ERR_DISABLED; }
extern "C" int tb376fc_audio_start(void) { return TB376FC_AUDIO_ERR_DISABLED; }
extern "C" int tb376fc_audio_stop(void) { return TB376FC_AUDIO_ERR_DISABLED; }
extern "C" int tb376fc_audio_play_chime(uint32_t) { return TB376FC_AUDIO_ERR_DISABLED; }
extern "C" bool tb376fc_audio_is_active(void) { return false; }
extern "C" bool tb376fc_audio_ensure_ioaudio2_registered(void) { return false; }
extern "C" void tb376fc_audio_runtime_attach_ring(
    Tb376fcAudioPcmRing *, Tb376fcAudioDspLimiter *, Tb376fcAudioPcmFormat) {}
extern "C" void tb376fc_audio_runtime_attach_status(
    volatile Tb376fcAudioIoAudio2EngineStatus *, uint64_t *) {}
extern "C" uint32_t tb376fc_audio_runtime_get_cap_db(void) { return TB376FC_AUDIO_DEFAULT_CAP_DB; }
extern "C" bool tb376fc_audio_runtime_is_hw_muted(void) { return false; }
extern "C" void tb376fc_audio_runtime_set_seed(uint64_t) {}
extern "C" void tb376fc_audio_runtime_set_anchor(uint64_t, uint64_t) {}
extern "C" int tb376fc_audio_runtime_notify_engine(bool, uint32_t, bool) { return TB376FC_AUDIO_OK; }
extern "C" void tb376fc_audio_notify_wake(void) {}
extern "C" bool tb376fc_audio_glink_is_ready(void) { return false; }
extern "C" int tb376fc_audio_glink_open_channel(const char *, uint16_t *out_lcid) {
    if (out_lcid) *out_lcid = 0u;
    return TB376FC_AUDIO_ERR_DISABLED;
}
extern "C" int tb376fc_audio_glink_send(uint16_t, const void *, uint32_t) {
    return TB376FC_AUDIO_ERR_DISABLED;
}
extern "C" int tb376fc_audio_glink_recv(uint16_t, void *, uint32_t, uint32_t *out_len) {
    if (out_len) *out_len = 0u;
    return TB376FC_AUDIO_ERR_DISABLED;
}
extern "C" bool tb376fc_audio_mux_is_ready(void) { return false; }
extern "C" int tb376fc_audio_mux_glink_open(const char *, uint32_t, uint16_t *out_lcid) {
    if (out_lcid) *out_lcid = 0u;
    return TB376FC_AUDIO_ERR_DISABLED;
}
extern "C" int tb376fc_audio_mux_glink_send(uint16_t, const void *, uint32_t) {
    return TB376FC_AUDIO_ERR_DISABLED;
}
extern "C" int tb376fc_audio_mux_glink_recv(uint16_t, uint32_t, void *, uint32_t, uint32_t *out_len) {
    if (out_len) *out_len = 0u;
    return TB376FC_AUDIO_ERR_DISABLED;
}
extern "C" int tb376fc_audio_gpr_tx_send(const void *, uint32_t) {
    return TB376FC_AUDIO_ERR_DISABLED;
}
extern "C" int tb376fc_audio_gpr_tx_recv(void *, uint32_t, uint32_t *out_len) {
    if (out_len) *out_len = 0u;
    return TB376FC_AUDIO_ERR_DISABLED;
}
extern "C" int tb376fc_audio_gpr_dp_recv(void *, uint32_t, uint32_t *out_len) {
    if (out_len) *out_len = 0u;
    return TB376FC_AUDIO_ERR_DISABLED;
}
extern "C" int tb376fc_audio_rpmh_stream_hold(bool) {
    return TB376FC_AUDIO_ERR_DISABLED;
}
extern "C" int tb376fc_audio_rpmh_mic_hold(bool) {
    return TB376FC_AUDIO_ERR_DISABLED;
}
extern "C" int tb376fc_audio_lpass_smmu_map_dma(uint64_t, uint32_t, uint32_t *out_iova) {
    if (out_iova) *out_iova = 0u;
    return TB376FC_AUDIO_ERR_DISABLED;
}
extern "C" int tb376fc_audio_lpass_smmu_unmap_dma(uint32_t, uint32_t) {
    return TB376FC_AUDIO_ERR_DISABLED;
}

#endif // TB376FC_AUDIO_HOST_TEST
