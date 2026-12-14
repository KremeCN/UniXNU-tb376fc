// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (TB376FC / SM8735P) — Microphone TX XNU Runtime, IOAudio2 & TX DMA Pump
// CRITICAL SAFETY LAW: ZERO SPEAKER AUDIO (never touches speaker I2C 0xa94000 or quin_tdm lpi_gpio6..9).
// Strictly -mgeneral-regs-only, 0 FP/SIMD, 0 dc zva, 0 __mod_init_func, 0 WC-unsafe builtins.
#include "Tb376fcMicTxInternal.h"
#include "Tb376fcStandbyTier1.h"
#include "Tb376fcQcomIpcSmmu.h"

extern "C" {
volatile int32_t  tb376fc_mic_status = 0;
volatile uint64_t tb376fc_mic_frames_rx = 0ull;
volatile uint64_t tb376fc_mic_nonzero_frames = 0ull;
volatile uint32_t tb376fc_mic_peak_abs = 0u;
volatile uint32_t tb376fc_mic_swr_enumerated = 0u;
volatile uint32_t tb376fc_mic_dma_errors = 0u;
volatile uint32_t tb376fc_mic_speaker_writes_must_be_zero = 0u;

/* Weak audio-mux hooks (strongly overridden by Tb376fcAudio when linked).
 * When linked against stock libTb376fcAudio.a, these fail-closed stubs ensure 0 unresolved
 * symbols and clean RO / passive degradation. */
__attribute__((weak)) bool tb376fc_audio_mux_is_ready(void) {
    return false;
}
__attribute__((weak)) int tb376fc_audio_gpr_tx_send(const void *gpr_pkt, uint32_t pkt_len) {
    (void)gpr_pkt;
    (void)pkt_len;
    return TB376FC_MIC_ERR_NOT_READY;
}
__attribute__((weak)) int tb376fc_audio_gpr_tx_recv(void *out_buf, uint32_t out_cap, uint32_t *out_len) {
    (void)out_buf;
    (void)out_cap;
    if (out_len) *out_len = 0u;
    return TB376FC_MIC_ERR_NOT_READY;
}
__attribute__((weak)) int tb376fc_audio_lpass_smmu_map_dma(uint64_t pa, uint32_t bytes, uint32_t *out_iova) {
    (void)pa;
    (void)bytes;
    if (out_iova) *out_iova = 0u;
    return TB376FC_MIC_ERR_NOT_READY;
}
__attribute__((weak)) int tb376fc_audio_lpass_smmu_unmap_dma(uint32_t iova, uint32_t bytes) {
    (void)iova;
    (void)bytes;
    return TB376FC_MIC_ERR_NOT_READY;
}
__attribute__((weak)) int tb376fc_audio_rpmh_mic_hold(bool hold) {
    (void)hold;
    return TB376FC_MIC_OK;
}
extern volatile uint32_t tb376fc_display_panel_powered __attribute__((weak_import));
}

#if !defined(TB376FC_MIC_HOST_TEST) || !TB376FC_MIC_HOST_TEST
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
extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void tb376fc_mic_device_static_init(void)
    __asm__("__GLOBAL__sub_I_Tb376fcMicTxDevice.cpp");
extern const uint8_t _IOAudio2Device_gMetaClass[]
    __asm__("__ZN14IOAudio2Device10gMetaClassE");
}

namespace {

using namespace tb376fc_mic_detail;

struct MicMmioWin {
    uint64_t pa;
    uint64_t bytes;
    IODeviceMemory *mem;
    IOMemoryMap *map;
    uintptr_t va;
};

struct MicContigBuf {
    IOBufferMemoryDescriptor *desc;
    void *va;
    uint64_t pa;
    size_t bytes;
};

struct MicRuntime {
    IOLock *hwLock;
    IOLock *wakeLock;
    IOLock *ringLock;
    volatile uint32_t workerRunning;
    uint32_t wakePending;
    uint32_t a1Tier;
    MicMmioWin tlmm;
    MicMmioWin lpiTlmm;
    MicMmioWin swr2;
    MicMmioWin vaMacro;
    MicMmioWin txMacro;
    vm_offset_t appsRscVa;
    MicContigBuf dmaBuf;
    Tb376fcMicHwOps hwOps;
    Tb376fcMicCodecRoProbe lastProbe;
    Tb376fcMicCodecState codecState;
    Tb376fcMicSpfSession spf;
    Tb376fcMicGainState gainState;
    alignas(4) uint8_t convBuf[TB376FC_MIC_PERIOD_BYTES_S32_4CH];
    IOService *publishedDev;
    Tb376fcMicPcmRing *devRing;
    volatile Tb376fcMicIoAudio2EngineStatus *devStatus;
    uint64_t *devNonZeroFrames;
    Tb376fcMicPcmFormat devFmt;
    Tb376fcMicRoute route;
    Tb376fcMicMode bootMode;
    Tb376fcMicStage stage;
    uint32_t dmaIova32;
    uint32_t nextPostSlot;
    uint32_t inFlightSlots;
    uint32_t livePeriods;
    uint32_t liveRxLogs;
    uint32_t targetGainPct;
    uint32_t lastRxRel;
    uint32_t lastRxBytes;
    uint32_t lastRxWords[4];
    uint32_t lastOutPeak;
    uint32_t lastOutPeak0;
    uint32_t lastOutPeak1;
    int32_t lastOutDc0;
    uint64_t engineSeed;
    uint64_t startIoTicks;
    uint64_t anchorTicks;
    uint64_t lastHostTime;
    uint64_t lastWrapIdx;
    uint64_t pendingWrapObs;
    uint64_t ticksPerFrame48k;
    uint64_t sessionFrames;
    uint64_t liveNzFrames;
    bool coreMapped;
    bool lpassMapped;
    bool allowWrites;
    bool muxReady;
    bool dmaMapped;
    bool spfActive;
    bool gate3Mode;
    bool vaFallbackTried;
    bool targetMuted;
    bool engineWanted;
    bool workerStarted;
    bool stopRequested;
    bool rpmhHeld;
};

static MicRuntime gMicRt;
static uint32_t gMicRegState = 0u; /* 0=uninit, 1=in-progress, 2=ready, 3=failed */
static uint32_t gMicStartOnce = 0u;

static const OSMetaClass *findMeta(const char *name) {
    const OSSymbol *sym = OSSymbol::withCString(name);
    if (!sym) return nullptr;
    const OSMetaClass *m = OSMetaClass::getMetaClassWithName(sym);
    sym->release();
    return m;
}

static void micDsb(void *) {
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy\n" ::: "memory");
#endif
}

static void micCacheInvalRange(void *va, size_t bytes) {
#if defined(__arm64__) || defined(__aarch64__)
    if (!va || bytes == 0u) return;
    uintptr_t p = reinterpret_cast<uintptr_t>(va) & ~static_cast<uintptr_t>(63u);
    const uintptr_t end = reinterpret_cast<uintptr_t>(va) + bytes;
    while (p < end) {
        __asm__ volatile("dc civac, %0\n" :: "r"(p) : "memory");
        p += 64u;
    }
    __asm__ volatile("dsb sy\n" ::: "memory");
#else
    (void)va;
    (void)bytes;
#endif
}

static bool mapMmioWin(uint64_t pa, uint64_t bytes, MicMmioWin *out) {
    zeroMem(out, sizeof(*out));
    if (tb376fc_mic_is_forbidden_pa(pa, bytes)) return false;
    /* Note: TLMM & LPI_TLMM contain both mic and speaker pins; individual speaker offsets
     * are strictly blocked per-access inside xnuMicRead32/xnuMicWrite32! Never map speaker I2C. */
    if (pa >= TB376FC_MIC_FORBID_SPK_I2C_START && pa < TB376FC_MIC_FORBID_SPK_I2C_END) {
        return false;
    }
    out->pa = pa;
    out->bytes = bytes;
    out->mem = IODeviceMemory::withRange(
        static_cast<IOPhysicalAddress>(pa), static_cast<IOPhysicalLength>(bytes));
    if (!out->mem) return false;
    out->map = out->mem->map(kIOMapAnywhere | kIOMapInhibitCache);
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

static void unmapMmioWin(MicMmioWin *w) {
    if (!w) return;
    w->va = 0u;
    OSSafeReleaseNULL(w->map);
    OSSafeReleaseNULL(w->mem);
}

static bool allocContig36(size_t bytes, MicContigBuf *out) {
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
        tb376fc_mic_is_forbidden_pa(pa, bytes)) {
        out->desc->complete();
        OSSafeReleaseNULL(out->desc);
        return false;
    }
    out->va = va;
    out->pa = pa;
    out->bytes = bytes;
    tb376fc_mic_volatile_zero(va, bytes);
    micCacheInvalRange(va, bytes);
    return true;
}

static void freeContig36(MicContigBuf *b) {
    if (!b || !b->desc) return;
    b->va = nullptr;
    b->pa = 0ull;
    b->desc->complete();
    OSSafeReleaseNULL(b->desc);
}

static IOLock *ensureMicRingLock(MicRuntime *rt) {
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

static bool ensureBaseWindows(MicRuntime *rt) {
    if (__atomic_load_n(&rt->coreMapped, __ATOMIC_ACQUIRE)) return true;
    if (!rt->hwLock) {
        rt->hwLock = IOLockAlloc();
        if (!rt->hwLock) return false;
    }
    if (!rt->wakeLock) {
        rt->wakeLock = IOLockAlloc();
    }
    (void)ensureMicRingLock(rt);
    if (!mapMmioWin(TB376FC_MIC_TLMM_GPIO_BASE, TB376FC_MIC_TLMM_GPIO_SIZE, &rt->tlmm)) {
        return false;
    }
    __atomic_store_n(&rt->coreMapped, true, __ATOMIC_RELEASE);
    return true;
}

static bool ensureLpassWindows(MicRuntime *rt) {
    if (__atomic_load_n(&rt->lpassMapped, __ATOMIC_ACQUIRE)) return true;
    /* Map LPASS MMIO ONLY after ADSP/PRM clocks are online! */
    const bool okLpi = mapMmioWin(TB376FC_MIC_LPI_TLMM_BASE, TB376FC_MIC_LPI_TLMM_SIZE, &rt->lpiTlmm);
    const bool okSwr = mapMmioWin(TB376FC_MIC_SWR2_BASE, TB376FC_MIC_SWR2_SIZE, &rt->swr2);
    const bool okVa  = mapMmioWin(TB376FC_MIC_VA_MACRO_BASE, TB376FC_MIC_VA_MACRO_SIZE, &rt->vaMacro);
    const bool okTx  = mapMmioWin(TB376FC_MIC_TX_MACRO_BASE, TB376FC_MIC_TX_MACRO_SIZE, &rt->txMacro);
    if (!okLpi || !okSwr || !okVa || !okTx) {
        unmapMmioWin(&rt->txMacro);
        unmapMmioWin(&rt->vaMacro);
        unmapMmioWin(&rt->swr2);
        unmapMmioWin(&rt->lpiTlmm);
        return false;
    }
    __atomic_store_n(&rt->lpassMapped, true, __ATOMIC_RELEASE);
    return true;
}

static bool resolveMicMmio(const MicRuntime *rt, uint64_t pa, uintptr_t *outVa) {
    const MicMmioWin *wins[5] = { &rt->tlmm, &rt->lpiTlmm, &rt->swr2, &rt->vaMacro, &rt->txMacro };
    for (uint32_t i = 0u; i < 5u; ++i) {
        const MicMmioWin *w = wins[i];
        if (!w->va || pa < w->pa) continue;
        const uint64_t off = pa - w->pa;
        if (off <= w->bytes - 4ull && (off & 3ull) == 0ull) {
            *outVa = w->va + static_cast<uintptr_t>(off);
            return true;
        }
    }
    return false;
}

static int xnuMicRead32(void *raw, uint64_t pa, uint32_t *outVal) {
    const MicRuntime *rt = static_cast<const MicRuntime *>(raw);
    uintptr_t va = 0u;
    if (!rt || !outVal ||
        tb376fc_mic_is_forbidden_pa(pa, 4ull) ||
        tb376fc_mic_is_forbidden_speaker_pa(pa, 4ull) ||
        !resolveMicMmio(rt, pa, &va)) {
        return -1;
    }
    *outVal = *reinterpret_cast<volatile uint32_t *>(va);
    return 0;
}

static int xnuMicWrite32(void *raw, uint64_t pa, uint32_t val) {
    const MicRuntime *rt = static_cast<const MicRuntime *>(raw);
    uintptr_t va = 0u;
    if (!rt || !__atomic_load_n(&rt->allowWrites, __ATOMIC_ACQUIRE) ||
        tb376fc_mic_is_forbidden_pa(pa, 4ull) ||
        tb376fc_mic_is_forbidden_speaker_pa(pa, 4ull) ||
        !resolveMicMmio(rt, pa, &va)) {
        return -1;
    }
    *reinterpret_cast<volatile uint32_t *>(va) = val;
    return 0;
}

static void xnuMicUdelay(void *, uint32_t us) {
    IODelay(us);
}

static int mapAudioMuxRc(int rc) {
    /* Translate audio-mux (Tb376fcAudioStatus) error codes into Tb376fcMicStatus */
    switch (rc) {
        case 0:   return TB376FC_MIC_OK;
        case -1:  return TB376FC_MIC_ERR_ARG;
        case -6:  return TB376FC_MIC_ERR_NOT_FOUND; /* TB376FC_AUDIO_ERR_NOT_FOUND */
        case -7:  return TB376FC_MIC_ERR_TIMEOUT;   /* TB376FC_AUDIO_ERR_TIMEOUT   */
        case -21: return TB376FC_MIC_ERR_NO_SPACE;  /* TB376FC_AUDIO_ERR_NO_SPACE  */
        case -22: return TB376FC_MIC_ERR_NOT_READY; /* TB376FC_AUDIO_ERR_NOT_READY */
        case -23: return TB376FC_MIC_ERR_DISABLED;  /* TB376FC_AUDIO_ERR_DISABLED  */
        default:  return (rc == TB376FC_MIC_ERR_NOT_READY)
                             ? TB376FC_MIC_ERR_NOT_READY
                             : TB376FC_MIC_ERR_GPR;
    }
}

static bool muxIsReadyCb(void *) {
    return tb376fc_audio_mux_is_ready();
}

static int muxSendCb(void *, const void *pkt, uint32_t len) {
    return mapAudioMuxRc(tb376fc_audio_gpr_tx_send(pkt, len));
}

static int muxRecvCb(void *, void *outBuf, uint32_t outCap, uint32_t *outLen) {
    return mapAudioMuxRc(tb376fc_audio_gpr_tx_recv(outBuf, outCap, outLen));
}

static void syncMicRpmhHold(MicRuntime *rt, bool wantHold) {
    if (!rt) return;
    if (wantHold) {
        if (!rt->rpmhHeld && tb376fc_audio_rpmh_mic_hold(true) == 0) {
            rt->rpmhHeld = true;
        }
    } else if (rt->rpmhHeld) {
        (void)tb376fc_audio_rpmh_mic_hold(false);
        rt->rpmhHeld = false;
    }
}

static uint64_t detectTicksPerFrame48k(void) {
    uint64_t ticksPerSec = 0ull;
    clock_interval_to_absolutetime_interval(1000u, kMillisecondScale, &ticksPerSec);
    if (ticksPerSec >= 48000ull) {
        const uint64_t tpf = (ticksPerSec + 24000ull) / 48000ull;
        if (tpf >= 100ull && tpf <= 4000ull) return tpf;
    }
    return TB376FC_MIC_TICKS_PER_FRAME_24M;
}

static Tb376fcMicMode queryMicBootMode(bool *outGate3, Tb376fcMicRoute *outRoute) {
    uint32_t probeArg = 0u, activeArg = 0u, shortArg = 0u, gateArg = 0u, vaArg = 0u;
    const bool hasProbe = PE_parse_boot_argn("tb376fc-mic-probe", &probeArg, sizeof(probeArg)) && (probeArg != 0u);
    (void)PE_parse_boot_argn("tb376fc-mic", &activeArg, sizeof(activeArg));
    (void)PE_parse_boot_argn("tb376fc-mic", &shortArg, sizeof(shortArg));
    (void)PE_parse_boot_argn("tb376fc-periph-gate", &gateArg, sizeof(gateArg));
    (void)PE_parse_boot_argn("tb376fc-mic-va", &vaArg, sizeof(vaArg));
    if (outGate3) *outGate3 = (gateArg == 3u);
    if (outRoute) {
        *outRoute = (vaArg != 0u)
            ? TB376FC_MIC_ROUTE_VA_TX0_STEREO
            : TB376FC_MIC_ROUTE_RXTX_TX3_STEREO;
    }
    const uint32_t effActive = (activeArg != 0u || shortArg != 0u || gateArg == 3u) ? 1u : 0u;
    return tb376fc_mic_resolve_boot_mode(hasProbe, effActive);
}

static void registerAndPublishMicDevice(MicRuntime *rt) {
    if (!rt || __atomic_load_n(&rt->publishedDev, __ATOMIC_ACQUIRE) != nullptr) return;
    if (!tb376fc_mic_ensure_ioaudio2_registered()) return;
    const OSMetaClass *meta = findMeta("Tb376fcMicAudio2Device");
    IOService *res = IOService::getResourceService();
    if (!meta || !res) return;
    OSObject *raw = meta->alloc();
    if (IOService *dev = OSDynamicCast(IOService, raw)) {
        if (dev->init()) {
            dev->setName("Tb376fcMicAudio2Device");
            if (dev->attach(res) && dev->start(res)) {
                __atomic_store_n(&rt->publishedDev, dev, __ATOMIC_RELEASE);
                rt->stage = TB376FC_MIC_STAGE_IOAUDIO2;
            } else {
                if (dev->getProvider() == res) dev->detach(res);
                dev->release();
            }
        } else {
            dev->release();
        }
    } else if (raw) {
        raw->release();
    }
}

static void postNextRxSlotLocked(MicRuntime *rt) {
    if (!rt || !rt->spfActive || !rt->dmaBuf.va) return;
    const uint32_t periodBytes = TB376FC_MIC_PERIOD_BYTES_S32;
    const uint32_t slot = rt->nextPostSlot % TB376FC_MIC_DMA_SLOTS;
    const uint32_t off = slot * periodBytes;
    if (off + periodBytes > rt->dmaBuf.bytes) return;
    uint8_t *slotVa = static_cast<uint8_t *>(rt->dmaBuf.va) + off;
    volatile uint32_t *w = reinterpret_cast<volatile uint32_t *>(slotVa);
    w[0] = 0x5a5a5a5au;
    w[1] = 0x5a5a5a5au;
    w[2] = 0x5a5a5a5au;
    w[3] = 0x5a5a5a5au;
    micCacheInvalRange(slotVa, periodBytes);
    uint32_t tok = 0u;
    const int rc = tb376fc_mic_spf_session_post_rx_buf(&rt->spf, off, periodBytes, &tok);
    if (rc == TB376FC_MIC_OK) {
        rt->nextPostSlot += 1u;
        rt->inFlightSlots += 1u;
    } else {
        (void)__atomic_fetch_add(&tb376fc_mic_dma_errors, 1u, __ATOMIC_RELAXED);
    }
}

static inline uint32_t micRscRd(uintptr_t base, uint32_t off) {
    return *reinterpret_cast<volatile uint32_t *>(base + static_cast<uintptr_t>(off));
}

static inline void micRscWr(uintptr_t base, uint32_t off, uint32_t val) {
    *reinterpret_cast<volatile uint32_t *>(base + static_cast<uintptr_t>(off)) = val;
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy\n" ::: "memory");
#endif
}

static uint32_t micRscRdCb(void *ctx, uint32_t off) {
    return micRscRd(reinterpret_cast<uintptr_t>(ctx), off);
}

static void micRscWrCb(void *ctx, uint32_t off, uint32_t val) {
    micRscWr(reinterpret_cast<uintptr_t>(ctx), off, val);
}

static void micRscDelayCb(void *, uint32_t us) {
    IODelay(us);
}

static int voteOneVrmRail(uintptr_t rscVa, uint32_t vrmBase, uint32_t mv, uint32_t mode) {
    if (!rscVa) return -3;
    Tb376fcIpc2RpmhIoOps io{};
    io.ctx = reinterpret_cast<void *>(rscVa);
    io.rd32 = micRscRdCb;
    io.wr32 = micRscWrCb;
    io.udelay = micRscDelayCb;
    /* SM8735P proven 3x 1-cmd Active TCS sequence: VOLT (+0x0) -> MODE (+0x8) -> ENABLE (+0x4). */
    static const uint32_t kCandTcs[4] = { 4u, 3u, 1u, 0u };
    return tb376fc_ipc2_rpmh_vote_vrm_rail(&io, kCandTcs, 4u, vrmBase, mv, mode, true, 5000u);
}

static int voteWcdBobb1Rail(MicRuntime *rt) {
    /* Exact running.dts wcd939x-codec + cmd-db.txt rails (wcd939x_probe order!):
     *   1. ldob5 (L5B, pmxr2230_l5, cdc-vdd-px):        VRM 0x40f00, 1200 mV, NPM(4)
     *   2. ldob7 (L7B, pmxr2230_l7, cdc-vdd-buck/tx/rx):VRM 0x41b00, 1800 mV, NPM(4)
     *   3. bobb1 (BOB, pmxr2230_bob, cdc-vdd-mic-bias): VRM 0x40300, 3300 mV, AUTO(2)
     * Zero touch of speaker rails or CX/MX/MC0/SH0! */
    if (!rt) return -1;
    if (!rt->appsRscVa) {
        rt->appsRscVa = ml_io_map(static_cast<vm_offset_t>(UINT64_C(0x0000000017a20000)), 0x10000u);
        if (!rt->appsRscVa) return -2;
    }
    const uintptr_t rscVa = static_cast<uintptr_t>(rt->appsRscVa);
    const int rc5 = voteOneVrmRail(rscVa, 0x40f00u, 1200u, 4u);
    const int rc7 = voteOneVrmRail(rscVa, 0x41b00u, 1800u, 4u);
    const int rcb = voteOneVrmRail(rscVa, 0x40300u, 3300u, 2u);
    if (rc5 != 0) return rc5 - 10;
    if (rc7 != 0) return rc7 - 20;
    return rcb;
}

static void processCompletedRxBuffer(
    MicRuntime *rt,
    const Tb376fcMicRdDoneInfo *done,
    bool produceToRing,
    uint64_t expectedSeed,
    Tb376fcMicPcmStats *optStats) {
    if (!rt || !done || !rt->dmaBuf.va) return;
    if (done->status != 0u) {
        (void)__atomic_fetch_add(&tb376fc_mic_dma_errors, 1u, __ATOMIC_RELAXED);
        return;
    }
    const uint32_t relBase = (rt->dmaIova32 != 0u &&
                              done->buf_addr_lsw >= rt->dmaIova32 &&
                              done->buf_addr_lsw - rt->dmaIova32 < rt->dmaBuf.bytes)
        ? (done->buf_addr_lsw - rt->dmaIova32)
        : done->buf_addr_lsw;
    const uint32_t off = relBase + done->offset;
    const uint32_t bytes = done->actual_data_size;
    if (bytes == 0u || off > rt->dmaBuf.bytes || bytes > rt->dmaBuf.bytes - off) {
        (void)__atomic_fetch_add(&tb376fc_mic_dma_errors, 1u, __ATOMIC_RELAXED);
        return;
    }
    uint8_t *slotVa = static_cast<uint8_t *>(rt->dmaBuf.va) + off;
    micCacheInvalRange(slotVa, bytes);
    rt->lastRxRel = off;
    rt->lastRxBytes = bytes;
    if (bytes >= 16u) {
        const uint32_t *w = reinterpret_cast<const uint32_t *>(slotVa);
        rt->lastRxWords[0] = w[0];
        rt->lastRxWords[1] = w[1];
        rt->lastRxWords[2] = w[2];
        rt->lastRxWords[3] = w[3];
    }

    const uint32_t srcFbytes = fmtFrameBytes(rt->spf.dma_fmt);
    if (srcFbytes == 0u) return;
    uint32_t frames = bytes / srcFbytes;
    if (frames > TB376FC_MIC_PERIOD_FRAMES) frames = TB376FC_MIC_PERIOD_FRAMES;
    if (frames == 0u) return;

    Tb376fcMicPcmStats stats;
    (void)tb376fc_mic_analyze_pcm(slotVa, rt->spf.dma_fmt, frames, &stats);
    if (optStats) *optStats = stats;

    (void)__atomic_fetch_add(&tb376fc_mic_frames_rx, static_cast<uint64_t>(frames), __ATOMIC_RELAXED);
    (void)__atomic_fetch_add(&tb376fc_mic_nonzero_frames, static_cast<uint64_t>(stats.nonzero_frames), __ATOMIC_RELAXED);
    const uint32_t prevPeak = __atomic_load_n(&tb376fc_mic_peak_abs, __ATOMIC_RELAXED);
    if (stats.peak_abs > prevPeak) {
        __atomic_store_n(&tb376fc_mic_peak_abs, stats.peak_abs, __ATOMIC_RELAXED);
    }

    if (produceToRing) {
        if (!__atomic_load_n(&rt->engineWanted, __ATOMIC_ACQUIRE) ||
            __atomic_load_n(&rt->engineSeed, __ATOMIC_ACQUIRE) != expectedSeed) {
            return;
        }
        IOLock *ringLk = ensureMicRingLock(rt);
        if (ringLk) IOLockLock(ringLk);
        Tb376fcMicPcmRing *ring = __atomic_load_n(&rt->devRing, __ATOMIC_ACQUIRE);
        volatile Tb376fcMicIoAudio2EngineStatus *st = __atomic_load_n(&rt->devStatus, __ATOMIC_ACQUIRE);
        uint64_t *nzCtr = __atomic_load_n(&rt->devNonZeroFrames, __ATOMIC_ACQUIRE);
        const Tb376fcMicPcmFormat dstFmt = __atomic_load_n(&rt->devFmt, __ATOMIC_ACQUIRE);
        rt->gainState.muted = __atomic_load_n(&rt->targetMuted, __ATOMIC_ACQUIRE);
        rt->gainState.target_gain_q15 = rt->gainState.muted
            ? 0u
            : tb376fc_mic_gain_pct_to_q15(__atomic_load_n(&rt->targetGainPct, __ATOMIC_ACQUIRE));
        const uint32_t expBpf = fmtFrameBytes(dstFmt);
        if (ring && expBpf > 0u && ring->frame_bytes == expBpf &&
            tb376fc_mic_convert_pcm(&rt->gainState, slotVa, rt->spf.dma_fmt,
                                    rt->convBuf, dstFmt, frames) == TB376FC_MIC_OK) {
            Tb376fcMicPcmStats outSt;
            if (tb376fc_mic_analyze_pcm(rt->convBuf, dstFmt, frames, &outSt) == TB376FC_MIC_OK) {
                rt->lastOutPeak = outSt.peak_abs;
                rt->lastOutDc0 = outSt.dc_mean_ch0;
            }
            {
                const uint32_t dCh = fmtChannels(dstFmt);
                const uint32_t dBits = fmtBitsPerSample(dstFmt);
                const uint32_t dStep = (dBits >> 3) * dCh;
                uint32_t pk0 = 0u, pk1 = 0u;
                for (uint32_t fi = 0u; fi < frames; ++fi) {
                    const uint8_t *p = rt->convBuf + static_cast<size_t>(fi) * dStep;
                    int32_t s0 = 0, s1 = 0;
                    if (dBits == 32u) {
                        s0 = static_cast<int32_t>(rdLe32(p));
                        s1 = (dCh >= 2u) ? static_cast<int32_t>(rdLe32(p + 4u)) : s0;
                    } else {
                        s0 = static_cast<int32_t>(static_cast<int16_t>(rdLe16(p)));
                        s1 = (dCh >= 2u) ? static_cast<int32_t>(static_cast<int16_t>(rdLe16(p + 2u))) : s0;
                    }
                    const uint32_t a0 = (s0 < 0) ? (0u - static_cast<uint32_t>(s0)) : static_cast<uint32_t>(s0);
                    const uint32_t a1 = (s1 < 0) ? (0u - static_cast<uint32_t>(s1)) : static_cast<uint32_t>(s1);
                    if (a0 > pk0) pk0 = a0;
                    if (a1 > pk1) pk1 = a1;
                }
                rt->lastOutPeak0 = pk0;
                rt->lastOutPeak1 = pk1;
            }
            if (!__atomic_load_n(&rt->engineWanted, __ATOMIC_ACQUIRE) ||
                __atomic_load_n(&rt->engineSeed, __ATOMIC_ACQUIRE) != expectedSeed) {
                if (ringLk) IOLockUnlock(ringLk);
                return;
            }
            (void)tb376fc_mic_ioa2_produce_period(ring, st, rt->convBuf, frames, nzCtr);
        }
        if (!__atomic_load_n(&rt->engineWanted, __ATOMIC_ACQUIRE) ||
            __atomic_load_n(&rt->engineSeed, __ATOMIC_ACQUIRE) != expectedSeed) {
            if (ringLk) IOLockUnlock(ringLk);
            return;
        }
        rt->sessionFrames += static_cast<uint64_t>(frames);
        (void)tb376fc_mic_zero_ts_advance_pll(
            st, rt->sessionFrames, mach_absolute_time(),
            TB376FC_MIC_IO_BUFFER_FRAMES,
            expectedSeed,
            &rt->anchorTicks, &rt->lastHostTime, &rt->lastWrapIdx,
            &rt->pendingWrapObs, rt->ticksPerFrame48k);
        if (ringLk) IOLockUnlock(ringLk);
    }
}

struct MicPostClkCtx {
    MicRuntime *rt;
    int bobRc;
    int cdcRc;
    bool bobVoted;
};

static int micPostClkCodecSetupHook(void *raw) {
    MicPostClkCtx *ctx = static_cast<MicPostClkCtx *>(raw);
    if (!ctx || !ctx->rt) return TB376FC_MIC_ERR_ARG;
    MicRuntime *rt = ctx->rt;
    __atomic_store_n(&rt->allowWrites, true, __ATOMIC_RELEASE);
    if (!ctx->bobVoted) {
        ctx->bobRc = voteWcdBobb1Rail(rt);
        ctx->bobVoted = true;
        if (ctx->bobRc == 0) IOSleep(15u);
    }
    ctx->cdcRc = tb376fc_mic_codec_setup(&rt->hwOps, rt->route, true, &rt->codecState);
    tb376fc_mic_swr_enumerated = rt->codecState.swr_enumerated ? 1u : 0u;
    return ctx->cdcRc;
}

static int switchSpfToVaTx0(MicRuntime *rt) {
    if (!rt || !rt->hwLock || rt->route == TB376FC_MIC_ROUTE_VA_TX0_STEREO) return TB376FC_MIC_ERR_SPF_STATE;
    IOLockLock(rt->hwLock);
    if (__atomic_load_n(&rt->stopRequested, __ATOMIC_ACQUIRE)) {
        IOLockUnlock(rt->hwLock);
        return TB376FC_MIC_ERR_NOT_READY;
    }
    rt->vaFallbackTried = true;
    Tb376fcMicGprOps gops2;
    zeroMem(&gops2, sizeof(gops2));
    gops2.is_ready = muxIsReadyCb;
    gops2.send = muxSendCb;
    gops2.recv = muxRecvCb;
    gops2.udelay = xnuMicUdelay;
    MicPostClkCtx postClk2;
    zeroMem(&postClk2, sizeof(postClk2));
    postClk2.rt = rt;
    postClk2.bobVoted = true;
    postClk2.bobRc = 0;
    postClk2.cdcRc = TB376FC_MIC_ERR_NOT_READY;
    (void)tb376fc_mic_spf_session_stop_and_close(&rt->spf, 40u, 1000u);
    rt->spfActive = false;
    rt->inFlightSlots = 0u;
    rt->nextPostSlot = 0u;
    rt->route = TB376FC_MIC_ROUTE_VA_TX0_STEREO;
    int r2 = tb376fc_mic_spf_session_init(&rt->spf, &gops2, rt->route, TB376FC_MIC_FMT_S32_LE_2CH);
    if (r2 == TB376FC_MIC_OK) {
        rt->spf.post_clk_hook = micPostClkCodecSetupHook;
        rt->spf.post_clk_ctx = &postClk2;
        r2 = tb376fc_mic_spf_session_open_and_start(
            &rt->spf, rt->dmaIova32, TB376FC_MIC_DMA_RING_BYTES, 200u, 2000u);
    }
    if (r2 == TB376FC_MIC_OK) {
        rt->spfActive = true;
    } else {
        (void)tb376fc_mic_spf_session_stop_and_close(&rt->spf, 40u, 1000u);
    }
    IOLockUnlock(rt->hwLock);
    if (r2 == TB376FC_MIC_OK) {
        IOLog("[tb376fc-mic] va_tx0 cdc=%d bk=%u->%u d0=0x%x c0=0x%x v94=0x%x\n",
              postClk2.cdcRc,
              static_cast<unsigned>(rt->codecState.swr_bank_before),
              static_cast<unsigned>(rt->codecState.swr_bank_after),
              static_cast<unsigned>(rt->codecState.tx_dec2_ctl_rb),
              static_cast<unsigned>(rt->codecState.tx_dec2_cfg0_rb),
              static_cast<unsigned>(rt->codecState.va_r94_rb));
    }
    return r2;
}

static void wakeMicWorker(void) {
    IOLock *wk = gMicRt.wakeLock;
    if (wk) {
        IOLockLock(wk);
        __atomic_store_n(&gMicRt.wakePending, 1u, __ATOMIC_RELEASE);
        IOLockWakeup(wk, &gMicRt.wakePending, false);
        IOLockUnlock(wk);
    } else {
        __atomic_store_n(&gMicRt.wakePending, 1u, __ATOMIC_RELEASE);
    }
}

static void sleepMicIdleMs(uint32_t sleepMs, bool parkIndefinite) {
    if (parkIndefinite && gMicRt.wakeLock) {
        IOLockLock(gMicRt.wakeLock);
        if (__atomic_exchange_n(&gMicRt.wakePending, 0u, __ATOMIC_ACQ_REL) == 0u &&
            !__atomic_load_n(&gMicRt.engineWanted, __ATOMIC_ACQUIRE) &&
            !__atomic_load_n(&gMicRt.stopRequested, __ATOMIC_ACQUIRE)) {
            (void)IOLockSleep(gMicRt.wakeLock, &gMicRt.wakePending, THREAD_UNINT);
        }
        IOLockUnlock(gMicRt.wakeLock);
        return;
    }
    if (sleepMs <= TB376FC_A1_MIC_ACTIVE_POLL_MS || !gMicRt.wakeLock) {
        IOSleep(sleepMs);
        return;
    }
    uint64_t dl = 0ull;
    clock_interval_to_deadline(sleepMs, kMillisecondScale, &dl);
    IOLockLock(gMicRt.wakeLock);
    if (__atomic_exchange_n(&gMicRt.wakePending, 0u, __ATOMIC_ACQ_REL) == 0u &&
        !__atomic_load_n(&gMicRt.engineWanted, __ATOMIC_ACQUIRE) &&
        !__atomic_load_n(&gMicRt.stopRequested, __ATOMIC_ACQUIRE)) {
        (void)IOLockSleepDeadline(gMicRt.wakeLock, &gMicRt.wakePending, dl, THREAD_UNINT);
    }
    IOLockUnlock(gMicRt.wakeLock);
}

static void micWorkerThread(void *, wait_result_t) {
    /* Stagger behind speaker ADSP PAS/AudioReach boot (interruptible on stopRequested) */
    for (uint32_t s = 0u; s < 70u && !__atomic_load_n(&gMicRt.stopRequested, __ATOMIC_ACQUIRE); ++s) {
        IOSleep(50u);
    }
    if (__atomic_load_n(&gMicRt.stopRequested, __ATOMIC_ACQUIRE)) {
        __atomic_store_n(&gMicRt.workerRunning, 0u, __ATOMIC_RELEASE);
        thread_terminate(current_thread());
        return;
    }
    gMicRt.a1Tier = tb376fc_a1_parse_tier_from_bootargs(PE_boot_args());
    gMicRt.ticksPerFrame48k = detectTicksPerFrame48k();
    tb376fc_mic_gain_init(&gMicRt.gainState, TB376FC_MIC_DEFAULT_GAIN_PCT, false);
    gMicRt.gainState.dc_block_enable = true;

    /* Wait up to 12 s for audio-mux (Tb376fcAudio) to come online;
     * if weak hooks are absent (stock libTb376fcAudio.a), degrade cleanly to RO probe! */
    bool muxUp = false;
    for (uint32_t w = 0u; w < 250u && !__atomic_load_n(&gMicRt.stopRequested, __ATOMIC_ACQUIRE); ++w) {
        if (tb376fc_audio_mux_is_ready()) {
            muxUp = true;
            break;
        }
        IOSleep(100u);
    }
    gMicRt.muxReady = muxUp;

    gMicRt.hwOps.ctx = &gMicRt;
    gMicRt.hwOps.read32 = xnuMicRead32;
    gMicRt.hwOps.write32 = xnuMicWrite32;
    gMicRt.hwOps.dsb = micDsb;
    gMicRt.hwOps.udelay = xnuMicUdelay;

    if (!muxUp) {
        __atomic_store_n(&gMicRt.allowWrites, false, __ATOMIC_RELEASE);
        (void)tb376fc_mic_codec_ro_probe(&gMicRt.hwOps, &gMicRt.lastProbe);
        tb376fc_mic_swr_enumerated = gMicRt.lastProbe.wcd_tx_slave_found ? 1u : 0u;
        gMicRt.stage = TB376FC_MIC_STAGE_DEGRADED_RO;
        tb376fc_mic_status = TB376FC_MIC_OK;
        registerAndPublishMicDevice(&gMicRt);
        IOLog("[tb376fc-mic] audio-mux absent -> RO degrade tlmm=%u swr=%u spk_wr=%u\n",
              gMicRt.lastProbe.tlmm_wcd_rst_ok ? 1u : 0u,
              static_cast<unsigned>(tb376fc_mic_swr_enumerated),
              static_cast<unsigned>(tb376fc_mic_speaker_writes_must_be_zero));
        __atomic_store_n(&gMicRt.workerRunning, 0u, __ATOMIC_RELEASE);
        thread_terminate(current_thread());
        return;
    }

    if (__atomic_load_n(&gMicRt.stopRequested, __ATOMIC_ACQUIRE)) {
        __atomic_store_n(&gMicRt.workerRunning, 0u, __ATOMIC_RELEASE);
        thread_terminate(current_thread());
        return;
    }

    /* Full active path: map LPASS windows + DMA ring + SMMU map + SPF TX + WCD939x/SWR2 setup */
    int rc = TB376FC_MIC_OK;
    if (!ensureLpassWindows(&gMicRt) || !allocContig36(TB376FC_MIC_DMA_RING_BYTES, &gMicRt.dmaBuf)) {
        rc = TB376FC_MIC_ERR_NO_SPACE;
    } else {
        uint32_t iova = 0u;
        rc = mapAudioMuxRc(tb376fc_audio_lpass_smmu_map_dma(gMicRt.dmaBuf.pa, TB376FC_MIC_DMA_RING_BYTES, &iova));
        if (rc == TB376FC_MIC_OK && iova != 0u) {
            IOLockLock(gMicRt.hwLock);
            gMicRt.dmaIova32 = iova;
            gMicRt.dmaMapped = true;
            Tb376fcMicGprOps gops;
            zeroMem(&gops, sizeof(gops));
            gops.is_ready = muxIsReadyCb;
            gops.send = muxSendCb;
            gops.recv = muxRecvCb;
            gops.udelay = xnuMicUdelay;

            MicPostClkCtx postClk;
            zeroMem(&postClk, sizeof(postClk));
            postClk.rt = &gMicRt;
            postClk.bobRc = -99;
            postClk.cdcRc = TB376FC_MIC_ERR_NOT_READY;

            rc = tb376fc_mic_spf_session_init(
                &gMicRt.spf, &gops, gMicRt.route, TB376FC_MIC_FMT_S32_LE_2CH);
            if (rc == TB376FC_MIC_OK) {
                gMicRt.spf.post_clk_hook = micPostClkCodecSetupHook;
                gMicRt.spf.post_clk_ctx = &postClk;
                rc = tb376fc_mic_spf_session_open_and_start(
                    &gMicRt.spf, gMicRt.dmaIova32, TB376FC_MIC_DMA_RING_BYTES, 200u, 2000u);
            }
            if (rc != TB376FC_MIC_OK && gMicRt.route == TB376FC_MIC_ROUTE_RXTX_TX3_STEREO) {
                IOLog("[tb376fc-mic] rxtx_tx3 fail rc=%d st=%u op=0x%x rsp=0x%x -> trying va_tx0\n",
                      rc, static_cast<unsigned>(gMicRt.spf.state),
                      static_cast<unsigned>(gMicRt.spf.last_rx_opcode),
                      static_cast<unsigned>(gMicRt.spf.last_rx_status));
                (void)tb376fc_mic_spf_session_stop_and_close(&gMicRt.spf, 40u, 1000u);
                gMicRt.route = TB376FC_MIC_ROUTE_VA_TX0_STEREO;
                rc = tb376fc_mic_spf_session_init(
                    &gMicRt.spf, &gops, gMicRt.route, TB376FC_MIC_FMT_S32_LE_2CH);
                if (rc == TB376FC_MIC_OK) {
                    gMicRt.spf.post_clk_hook = micPostClkCodecSetupHook;
                    gMicRt.spf.post_clk_ctx = &postClk;
                    rc = tb376fc_mic_spf_session_open_and_start(
                        &gMicRt.spf, gMicRt.dmaIova32, TB376FC_MIC_DMA_RING_BYTES, 200u, 2000u);
                }
            }
            if (rc == TB376FC_MIC_OK) {
                gMicRt.spfActive = true;
                gMicRt.stage = (postClk.cdcRc == TB376FC_MIC_OK)
                    ? TB376FC_MIC_STAGE_CODEC_READY
                    : TB376FC_MIC_STAGE_SPF_OPEN;
            }
            IOLockUnlock(gMicRt.hwLock);
            if (rc == TB376FC_MIC_OK) {
                IOLog("[tb376fc-mic] bringup spf=0 cdc=%d swr=%u dev=%u cid=0x%x pwr=%d hwv=0x%x s64=0x%x spk_wr=%u\n",
                      postClk.cdcRc,
                      static_cast<unsigned>(tb376fc_mic_swr_enumerated),
                      static_cast<unsigned>(gMicRt.codecState.wcd_dev_num),
                      static_cast<unsigned>(gMicRt.codecState.wcd_chip_id0),
                      postClk.bobRc,
                      static_cast<unsigned>(gMicRt.codecState.swr_hw_version),
                      static_cast<unsigned>(gMicRt.codecState.swr_bus_status),
                      static_cast<unsigned>(tb376fc_mic_speaker_writes_must_be_zero));
                if (gMicRt.codecState.first_slv_dev != 0u) {
                    IOLog("[tb376fc-mic] swr_slv d=%u id1=0x%x id2=0x%x bk=%u->%u r10=0x%x micb1=0x%x micb3=0x%x d2=0x%x\n",
                          static_cast<unsigned>(gMicRt.codecState.first_slv_dev),
                          static_cast<unsigned>(gMicRt.codecState.first_slv_id1),
                          static_cast<unsigned>(gMicRt.codecState.first_slv_id2),
                          static_cast<unsigned>(gMicRt.codecState.swr_bank_before),
                          static_cast<unsigned>(gMicRt.codecState.swr_bank_after),
                          static_cast<unsigned>(gMicRt.codecState.wcd_r10_rb),
                          static_cast<unsigned>(gMicRt.codecState.wcd_micb1_rb),
                          static_cast<unsigned>(gMicRt.codecState.wcd_micb3_rb),
                          static_cast<unsigned>(gMicRt.codecState.tx_dec2_ctl_rb));
                    IOLog("[tb376fc-mic] swr_dp dp1=(%x,%x,%x) m3=(%x,%x,%x) c0=0x%x v94=0x%x ist=0x%x\n",
                          static_cast<unsigned>(gMicRt.codecState.wcd_dp1_stat),
                          static_cast<unsigned>(gMicRt.codecState.wcd_dp1_chen),
                          static_cast<unsigned>(gMicRt.codecState.wcd_dp1_lane),
                          static_cast<unsigned>(gMicRt.codecState.swr_m3_ctrl),
                          static_cast<unsigned>(gMicRt.codecState.swr_m3_b3),
                          static_cast<unsigned>(gMicRt.codecState.swr_m3_lane),
                          static_cast<unsigned>(gMicRt.codecState.tx_dec2_cfg0_rb),
                          static_cast<unsigned>(gMicRt.codecState.va_r94_rb),
                          static_cast<unsigned>(gMicRt.codecState.swr_int_status));
                } else if (!gMicRt.codecState.swr_enumerated) {
                    IOLog("[tb376fc-mic] swr_dbg cfg=0x%x s1090=0x%x t138=0x%x t139=0x%x t150=(0x%x,0x%x) lpi0=0x%x ist=0x%x d2=0x%x\n",
                          static_cast<unsigned>(gMicRt.codecState.swr_comp_cfg),
                          static_cast<unsigned>(gMicRt.codecState.swr_slv_status_1090),
                          static_cast<unsigned>(gMicRt.codecState.tlmm_138_cfg),
                          static_cast<unsigned>(gMicRt.codecState.tlmm_139_cfg),
                          static_cast<unsigned>(gMicRt.codecState.tlmm_150_cfg),
                          static_cast<unsigned>(gMicRt.codecState.tlmm_rst_io),
                          static_cast<unsigned>(gMicRt.codecState.lpi_clk_cfg),
                          static_cast<unsigned>(gMicRt.codecState.swr_int_status),
                          static_cast<unsigned>(gMicRt.codecState.tx_dec2_ctl_rb));
                }
            }
        }
    }

    tb376fc_mic_status = rc;
    registerAndPublishMicDevice(&gMicRt);

    if (rc != TB376FC_MIC_OK || !gMicRt.spfActive) {
        gMicRt.stage = TB376FC_MIC_STAGE_FAILED;
        IOLog("[tb376fc-mic] bringup fail rc=%d spf_st=%u op=0x%x rsp=0x%x spk_wr=%u\n",
              rc, static_cast<unsigned>(gMicRt.spf.state),
              static_cast<unsigned>(gMicRt.spf.last_rx_opcode),
              static_cast<unsigned>(gMicRt.spf.last_rx_status),
              static_cast<unsigned>(tb376fc_mic_speaker_writes_must_be_zero));
        if (gMicRt.hwLock) {
            IOLockLock(gMicRt.hwLock);
            if (gMicRt.codecState.initialized) {
                (void)tb376fc_mic_codec_teardown(&gMicRt.hwOps, &gMicRt.codecState);
            }
            if (gMicRt.spf.ops.send != nullptr) {
                (void)tb376fc_mic_spf_session_stop_and_close(&gMicRt.spf, 40u, 1000u);
            }
            IOLockUnlock(gMicRt.hwLock);
        }
        __atomic_store_n(&gMicRt.workerRunning, 0u, __ATOMIC_RELEASE);
        thread_terminate(current_thread());
        return;
    }

    /* Gate 3B safe self-capture verification burst (zero speaker touches!) */
    if (gMicRt.gate3Mode) {
        syncMicRpmhHold(&gMicRt, true);
        IOLockLock(gMicRt.hwLock);
        for (uint32_t k = 0u; k < TB376FC_MIC_PREPOST_SLOTS; ++k) {
            postNextRxSlotLocked(&gMicRt);
        }
        IOLockUnlock(gMicRt.hwLock);

        Tb376fcMicPcmStats lastSt;
        zeroMem(&lastSt, sizeof(lastSt));
        uint32_t gotPeriods = 0u;
        for (uint32_t poll = 0u; poll < 250u && gotPeriods < 10u; ++poll) {
            Tb376fcMicRdDoneInfo done;
            bool got = false;
            IOLockLock(gMicRt.hwLock);
            const int pRc = tb376fc_mic_spf_session_poll_rx_done(&gMicRt.spf, &done, &got);
            if (got) {
                if (gMicRt.inFlightSlots > 0u) gMicRt.inFlightSlots -= 1u;
                if (pRc == TB376FC_MIC_OK && done.status == 0u) {
                    processCompletedRxBuffer(&gMicRt, &done, false, 0ull, &lastSt);
                    gotPeriods += 1u;
                } else {
                    (void)__atomic_fetch_add(&tb376fc_mic_dma_errors, 1u, __ATOMIC_RELAXED);
                }
                if (gotPeriods + gMicRt.inFlightSlots < 10u &&
                    gMicRt.inFlightSlots < TB376FC_MIC_PREPOST_SLOTS) {
                    postNextRxSlotLocked(&gMicRt);
                }
            }
            IOLockUnlock(gMicRt.hwLock);
            IOSleep(2u);
        }
        /* If 0 periods OR 0 nonzero frames arrived on RXTX_TX3, cleanly fall back to VA_TX0
         * (same VA_MACRO domain directly adjacent to swr2, codec_setup inside post_clk_hook!). */
        if ((gotPeriods == 0u ||
             __atomic_load_n(&tb376fc_mic_nonzero_frames, __ATOMIC_RELAXED) == 0ull) &&
            gMicRt.route != TB376FC_MIC_ROUTE_VA_TX0_STEREO) {
            IOLog("[tb376fc-mic] rxtx_nz0 p=%u w=(%x,%x,%x,%x) -> trying va_tx0\n",
                  static_cast<unsigned>(gotPeriods),
                  static_cast<unsigned>(gMicRt.lastRxWords[0]),
                  static_cast<unsigned>(gMicRt.lastRxWords[1]),
                  static_cast<unsigned>(gMicRt.lastRxWords[2]),
                  static_cast<unsigned>(gMicRt.lastRxWords[3]));
            if (switchSpfToVaTx0(&gMicRt) == TB376FC_MIC_OK) {
                gotPeriods = 0u;
                IOLockLock(gMicRt.hwLock);
                for (uint32_t k = 0u; k < TB376FC_MIC_PREPOST_SLOTS; ++k) {
                    postNextRxSlotLocked(&gMicRt);
                }
                IOLockUnlock(gMicRt.hwLock);
                for (uint32_t poll = 0u; poll < 250u && gotPeriods < 10u; ++poll) {
                    Tb376fcMicRdDoneInfo done;
                    bool got = false;
                    IOLockLock(gMicRt.hwLock);
                    const int pRc2 = tb376fc_mic_spf_session_poll_rx_done(&gMicRt.spf, &done, &got);
                    if (got) {
                        if (gMicRt.inFlightSlots > 0u) gMicRt.inFlightSlots -= 1u;
                        if (pRc2 == TB376FC_MIC_OK && done.status == 0u) {
                            processCompletedRxBuffer(&gMicRt, &done, false, 0ull, &lastSt);
                            gotPeriods += 1u;
                        } else {
                            (void)__atomic_fetch_add(&tb376fc_mic_dma_errors, 1u, __ATOMIC_RELAXED);
                        }
                        if (gotPeriods + gMicRt.inFlightSlots < 10u &&
                            gMicRt.inFlightSlots < TB376FC_MIC_PREPOST_SLOTS) {
                            postNextRxSlotLocked(&gMicRt);
                        }
                    }
                    IOLockUnlock(gMicRt.hwLock);
                    IOSleep(2u);
                }
            }
        }
        IOLog("[tb376fc-mic-tx] frames=%llu nz=%llu dma_err=%u\n",
              static_cast<unsigned long long>(__atomic_load_n(&tb376fc_mic_frames_rx, __ATOMIC_RELAXED)),
              static_cast<unsigned long long>(__atomic_load_n(&tb376fc_mic_nonzero_frames, __ATOMIC_RELAXED)),
              static_cast<unsigned>(__atomic_load_n(&tb376fc_mic_dma_errors, __ATOMIC_RELAXED)));
        IOLog("[tb376fc-mic] gate3 rt=%u pk=%u rms=%u dc=(%d,%d) clip=%u amb=%u swr=%u spk_wr=%u\n",
              static_cast<unsigned>(gMicRt.route),
              static_cast<unsigned>(lastSt.peak_abs),
              static_cast<unsigned>(lastSt.rms_abs),
              static_cast<int>(lastSt.dc_mean_ch0),
              static_cast<int>(lastSt.dc_mean_ch1),
              static_cast<unsigned>(lastSt.clipped_samples),
              lastSt.ambient_detected ? 1u : 0u,
              static_cast<unsigned>(tb376fc_mic_swr_enumerated),
              static_cast<unsigned>(tb376fc_mic_speaker_writes_must_be_zero));
        IOLog("[tb376fc-mic] spf_diag post=%u done=%u rx=%u derr=%u rel=0x%x sz=%u w=(%x,%x,%x,%x)\n",
              static_cast<unsigned>(gMicRt.spf.posted_buffers),
              static_cast<unsigned>(gMicRt.spf.completed_buffers),
              static_cast<unsigned>(gMicRt.spf.rx_pkts),
              static_cast<unsigned>(gMicRt.spf.dma_errors),
              static_cast<unsigned>(gMicRt.lastRxRel),
              static_cast<unsigned>(gMicRt.lastRxBytes),
              static_cast<unsigned>(gMicRt.lastRxWords[0]),
              static_cast<unsigned>(gMicRt.lastRxWords[1]),
              static_cast<unsigned>(gMicRt.lastRxWords[2]),
              static_cast<unsigned>(gMicRt.lastRxWords[3]));
        syncMicRpmhHold(&gMicRt, tb376fc_mic_should_hold_rpmh(false, false, gMicRt.inFlightSlots));
    }

    /* Live CoreAudio capture loop: services RD_SH_MEM_EP_DATA_BUFFER_V2 while startIOEngine active */
    bool liveActive = false;
    uint64_t activeSeed = 0ull;
    while (!__atomic_load_n(&gMicRt.stopRequested, __ATOMIC_ACQUIRE)) {
        const bool wanted = __atomic_load_n(&gMicRt.engineWanted, __ATOMIC_ACQUIRE);
        if (!wanted) {
            if (liveActive) {
                liveActive = false;
                if (!__atomic_load_n(&gMicRt.engineWanted, __ATOMIC_ACQUIRE)) {
                    IOLock *ringLk = ensureMicRingLock(&gMicRt);
                    if (ringLk) IOLockLock(ringLk);
                    Tb376fcMicPcmRing *stopRing = __atomic_load_n(&gMicRt.devRing, __ATOMIC_ACQUIRE);
                    if (stopRing && stopRing->buf && stopRing->capacity_frames > 0u && stopRing->frame_bytes > 0u) {
                        zeroMem(stopRing->buf,
                                static_cast<size_t>(stopRing->capacity_frames) * stopRing->frame_bytes);
                        stopRing->hw_write_cursor = 0ull;
                    }
                    if (ringLk) IOLockUnlock(ringLk);
                }
                gMicRt.stage = TB376FC_MIC_STAGE_IOAUDIO2;
                IOLog("[tb376fc-mic-tx] frames=%llu nz=%llu dma_err=%u\n",
                      static_cast<unsigned long long>(__atomic_load_n(&tb376fc_mic_frames_rx, __ATOMIC_RELAXED)),
                      static_cast<unsigned long long>(__atomic_load_n(&tb376fc_mic_nonzero_frames, __ATOMIC_RELAXED)),
                      static_cast<unsigned>(__atomic_load_n(&tb376fc_mic_dma_errors, __ATOMIC_RELAXED)));
            }
            /* Drain any in-flight completions cleanly so GPR TX RX queue stays spotless across restarts */
            if (gMicRt.inFlightSlots > 0u) {
                IOLockLock(gMicRt.hwLock);
                for (uint32_t d = 0u; d < 4u && gMicRt.inFlightSlots > 0u; ++d) {
                    Tb376fcMicRdDoneInfo done;
                    bool got = false;
                    const int pRc = tb376fc_mic_spf_session_poll_rx_done(&gMicRt.spf, &done, &got);
                    if (!got) break;
                    if (pRc != TB376FC_MIC_OK || done.status != 0u) {
                        (void)__atomic_fetch_add(&tb376fc_mic_dma_errors, 1u, __ATOMIC_RELAXED);
                    }
                    gMicRt.inFlightSlots -= 1u;
                }
                IOLockUnlock(gMicRt.hwLock);
            }
            const bool wantHold = tb376fc_mic_should_hold_rpmh(
                __atomic_load_n(&gMicRt.engineWanted, __ATOMIC_ACQUIRE),
                liveActive,
                gMicRt.inFlightSlots);
            syncMicRpmhHold(&gMicRt, wantHold);
            const bool parkInf = (tb376fc_a1_mic_should_park_indefinite(
                gMicRt.a1Tier, 0u, gMicRt.inFlightSlots) != 0);
            const uint32_t panelOn = (&tb376fc_display_panel_powered != nullptr)
                ? ((__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0u) ? 1u : 0u)
                : 1u;
            const uint32_t idleMs = tb376fc_a1_mic_idle_poll_ms(
                gMicRt.a1Tier, 0u, panelOn, gMicRt.inFlightSlots);
            sleepMicIdleMs(idleMs, parkInf);
            continue;
        }
        const uint64_t curSeed = __atomic_load_n(&gMicRt.engineSeed, __ATOMIC_ACQUIRE);
        if (liveActive && curSeed != activeSeed) {
            /* Rapid stopIO -> startIO before idle poll saw wanted == false: force clean session reset. */
            liveActive = false;
        }
        syncMicRpmhHold(&gMicRt, tb376fc_mic_should_hold_rpmh(true, liveActive, gMicRt.inFlightSlots));
        if (!liveActive) {
            activeSeed = curSeed;
            uint64_t t0 = __atomic_load_n(&gMicRt.startIoTicks, __ATOMIC_ACQUIRE);
            if (t0 == 0ull) t0 = mach_absolute_time();
            gMicRt.anchorTicks = t0;
            gMicRt.lastHostTime = t0;
            gMicRt.lastWrapIdx = 0ull;
            gMicRt.pendingWrapObs = 0ull;
            gMicRt.sessionFrames = 0ull;
            gMicRt.livePeriods = 0u;
            gMicRt.liveNzFrames = 0ull;
            gMicRt.lastOutPeak = 0u;
            gMicRt.lastOutPeak0 = 0u;
            gMicRt.lastOutPeak1 = 0u;
            gMicRt.lastOutDc0 = 0;
            gMicRt.gainState.dc_block_enable = true;
            gMicRt.gainState.dc_seeded = false;
            gMicRt.gainState.current_gain_q15 = 0u;
            IOLock *ringLk = ensureMicRingLock(&gMicRt);
            if (ringLk) IOLockLock(ringLk);
            Tb376fcMicPcmRing *ring = __atomic_load_n(&gMicRt.devRing, __ATOMIC_ACQUIRE);
            volatile Tb376fcMicIoAudio2EngineStatus *st0 = __atomic_load_n(&gMicRt.devStatus, __ATOMIC_ACQUIRE);
            if (ring) {
                if (ring->buf && ring->capacity_frames > 0u && ring->frame_bytes > 0u) {
                    zeroMem(ring->buf, static_cast<size_t>(ring->capacity_frames) * ring->frame_bytes);
                }
                ring->hw_write_cursor = 0ull;
                /* Pre-fill 1 period (480 frames = 10 ms) of clean silence so CoreAudio's reader
                 * (at now - 960 frames safetyOffset) never catches up to hw_write_cursor during
                 * first-buffer SPF DMA latency (~10-15 ms), preventing startup clicks/glitches. */
                zeroMem(gMicRt.convBuf, sizeof(gMicRt.convBuf));
                (void)tb376fc_mic_ioa2_produce_period(ring, st0, gMicRt.convBuf, TB376FC_MIC_PERIOD_FRAMES, nullptr);
                gMicRt.sessionFrames = TB376FC_MIC_PERIOD_FRAMES;
            }
            if (ringLk) IOLockUnlock(ringLk);
            IOLockLock(gMicRt.hwLock);
            /* Drain any stale completed packets from a prior stop before pre-posting */
            for (uint32_t d = 0u; d < TB376FC_MIC_DMA_SLOTS; ++d) {
                Tb376fcMicRdDoneInfo stale;
                bool got = false;
                const int pRc = tb376fc_mic_spf_session_poll_rx_done(&gMicRt.spf, &stale, &got);
                if (!got) break;
                if (pRc != TB376FC_MIC_OK || stale.status != 0u) {
                    (void)__atomic_fetch_add(&tb376fc_mic_dma_errors, 1u, __ATOMIC_RELAXED);
                }
                if (gMicRt.inFlightSlots > 0u) gMicRt.inFlightSlots -= 1u;
            }
            while (gMicRt.inFlightSlots < TB376FC_MIC_PREPOST_SLOTS) {
                const uint32_t before = gMicRt.inFlightSlots;
                postNextRxSlotLocked(&gMicRt);
                if (gMicRt.inFlightSlots == before) break;
            }
            IOLockUnlock(gMicRt.hwLock);
            gMicRt.stage = TB376FC_MIC_STAGE_CAPTURING;
            liveActive = true;
        }

        bool needVaFallback = false;
        IOLockLock(gMicRt.hwLock);
        for (uint32_t burst = 0u; burst < 4u; ++burst) {
            if (!__atomic_load_n(&gMicRt.engineWanted, __ATOMIC_ACQUIRE) ||
                __atomic_load_n(&gMicRt.engineSeed, __ATOMIC_ACQUIRE) != activeSeed) {
                break;
            }
            Tb376fcMicRdDoneInfo done;
            bool got = false;
            const int pRc = tb376fc_mic_spf_session_poll_rx_done(&gMicRt.spf, &done, &got);
            if (!got) break;
            if (gMicRt.inFlightSlots > 0u) gMicRt.inFlightSlots -= 1u;
            if (pRc != TB376FC_MIC_OK || done.status != 0u) {
                (void)__atomic_fetch_add(&tb376fc_mic_dma_errors, 1u, __ATOMIC_RELAXED);
                if (__atomic_load_n(&gMicRt.engineWanted, __ATOMIC_ACQUIRE) &&
                    gMicRt.inFlightSlots < TB376FC_MIC_PREPOST_SLOTS) {
                    postNextRxSlotLocked(&gMicRt);
                }
                continue;
            }
            Tb376fcMicPcmStats st;
            zeroMem(&st, sizeof(st));
            processCompletedRxBuffer(&gMicRt, &done, true, activeSeed, &st);
            gMicRt.livePeriods += 1u;
            gMicRt.liveNzFrames += static_cast<uint64_t>(st.nonzero_frames);
            if (gMicRt.inFlightSlots < TB376FC_MIC_PREPOST_SLOTS) {
                postNextRxSlotLocked(&gMicRt);
            }
            if ((gMicRt.livePeriods == 1u || (gMicRt.livePeriods % 100u) == 0u) && gMicRt.liveRxLogs < 16u) {
                gMicRt.liveRxLogs += 1u;
                IOLog("[tb376fc-mic] live_rx p=%u rt=%u frm=%llu nz=%llu pk=%u dc=(%d,%d) clip=%u out_pk=(%u,%u) dc0=%d spk_wr=%u\n",
                      static_cast<unsigned>(gMicRt.livePeriods),
                      static_cast<unsigned>(gMicRt.route),
                      static_cast<unsigned long long>(gMicRt.sessionFrames),
                      static_cast<unsigned long long>(gMicRt.liveNzFrames),
                      static_cast<unsigned>(st.peak_abs),
                      static_cast<int>(st.dc_mean_ch0),
                      static_cast<int>(st.dc_mean_ch1),
                      static_cast<unsigned>(st.clipped_samples),
                      static_cast<unsigned>(gMicRt.lastOutPeak0),
                      static_cast<unsigned>(gMicRt.lastOutPeak1),
                      static_cast<int>(gMicRt.lastOutDc0),
                      static_cast<unsigned>(tb376fc_mic_speaker_writes_must_be_zero));
            }
            if (gMicRt.livePeriods == 6u && gMicRt.liveNzFrames == 0ull &&
                !gMicRt.vaFallbackTried && gMicRt.route == TB376FC_MIC_ROUTE_RXTX_TX3_STEREO) {
                needVaFallback = true;
                break;
            }
        }
        IOLockUnlock(gMicRt.hwLock);

        if (needVaFallback) {
            IOLog("[tb376fc-mic] live rxtx_nz0 -> trying va_tx0\n");
            if (switchSpfToVaTx0(&gMicRt) == TB376FC_MIC_OK) {
                IOLockLock(gMicRt.hwLock);
                while (gMicRt.inFlightSlots < TB376FC_MIC_PREPOST_SLOTS) {
                    const uint32_t before = gMicRt.inFlightSlots;
                    postNextRxSlotLocked(&gMicRt);
                    if (gMicRt.inFlightSlots == before) break;
                }
                IOLockUnlock(gMicRt.hwLock);
            }
        }
        IOSleep(2u);
    }

    syncMicRpmhHold(&gMicRt, false);
    __atomic_store_n(&gMicRt.workerRunning, 0u, __ATOMIC_RELEASE);
    thread_terminate(current_thread());
}

}  // namespace

extern "C" bool tb376fc_mic_ensure_ioaudio2_registered(void) {
    const uint32_t st = __atomic_load_n(&gMicRegState, __ATOMIC_ACQUIRE);
    if (st == 2u) return true;
    if (st == 3u) return false;
    if (findMeta("Tb376fcMicAudio2Device") != nullptr) {
        __atomic_store_n(&gMicRegState, 2u, __ATOMIC_RELEASE);
        return true;
    }
    uint32_t exp = 0u;
    if (!__atomic_compare_exchange_n(&gMicRegState, &exp, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        while (__atomic_load_n(&gMicRegState, __ATOMIC_ACQUIRE) == 1u) IOSleep(2u);
        return __atomic_load_n(&gMicRegState, __ATOMIC_ACQUIRE) == 2u;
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
        baseMeta->getClassSize() != TB376FC_MIC_IOAUDIO2_DEV_SIZE) {
        IOLog("[tb376fc-mic] ERROR: IOAudio2Device ABI mismatch (%p vs %p)\n", baseMeta, expBase);
        __atomic_store_n(&gMicRegState, 3u, __ATOMIC_RELEASE);
        return false;
    }
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        __atomic_store_n(&gMicRegState, 3u, __ATOMIC_RELEASE);
        return false;
    }
    if (OSMetaClass::checkModLoad(handle)) {
        tb376fc_mic_device_static_init();
    }
    const bool good = OSMetaClass::checkModLoad(handle);
    const OSReturn prc = OSMetaClass::postModLoad(handle);
    const OSMetaClass *childMeta = findMeta("Tb376fcMicAudio2Device");
    if (!good || prc != kOSReturnSuccess || !childMeta || childMeta->getSuperClass() != baseMeta) {
        IOLog("[tb376fc-mic] ERROR: postModLoad failed good=%d rc=0x%x\n",
              good ? 1 : 0, static_cast<unsigned>(prc));
        __atomic_store_n(&gMicRegState, 3u, __ATOMIC_RELEASE);
        return false;
    }
    __atomic_store_n(&gMicRegState, 2u, __ATOMIC_RELEASE);
    return true;
}

extern "C" void tb376fc_mic_runtime_attach_ring(
    Tb376fcMicPcmRing *ring,
    Tb376fcMicPcmFormat stream_fmt) {
    IOLock *lk = ensureMicRingLock(&gMicRt);
    if (lk) IOLockLock(lk);
    __atomic_store_n(&gMicRt.devFmt, stream_fmt, __ATOMIC_RELEASE);
    __atomic_store_n(&gMicRt.devRing, ring, __ATOMIC_RELEASE);
    if (lk) IOLockUnlock(lk);
}

extern "C" void tb376fc_mic_runtime_reconfig_ring(
    Tb376fcMicPcmRing *ring,
    uint32_t new_frame_bytes,
    Tb376fcMicPcmFormat stream_fmt,
    size_t backing_bytes) {
    IOLock *lk = ensureMicRingLock(&gMicRt);
    if (lk) IOLockLock(lk);
    if (ring) {
        (void)tb376fc_mic_ring_reconfig(ring, new_frame_bytes, backing_bytes);
    }
    __atomic_store_n(&gMicRt.devFmt, stream_fmt, __ATOMIC_RELEASE);
    __atomic_store_n(&gMicRt.devRing, ring, __ATOMIC_RELEASE);
    if (lk) IOLockUnlock(lk);
}

extern "C" void tb376fc_mic_runtime_attach_status(
    volatile Tb376fcMicIoAudio2EngineStatus *status_buf,
    uint64_t *io_nonzero_frames) {
    IOLock *lk = ensureMicRingLock(&gMicRt);
    if (lk) IOLockLock(lk);
    __atomic_store_n(&gMicRt.devNonZeroFrames, io_nonzero_frames, __ATOMIC_RELEASE);
    __atomic_store_n(&gMicRt.devStatus, status_buf, __ATOMIC_RELEASE);
    if (lk) IOLockUnlock(lk);
}

extern "C" void tb376fc_mic_runtime_set_anchor(uint64_t seed, uint64_t anchor_host_time) {
    __atomic_store_n(&gMicRt.startIoTicks, anchor_host_time, __ATOMIC_RELEASE);
    __atomic_store_n(&gMicRt.engineSeed, seed, __ATOMIC_RELEASE);
}

extern "C" int tb376fc_mic_runtime_notify_engine(
    bool running,
    uint32_t gain_pct,
    bool muted,
    Tb376fcMicPcmFormat stream_fmt) {
    const uint32_t clamped = (gain_pct > 100u) ? 100u : gain_pct;
    IOLock *lk = ensureMicRingLock(&gMicRt);
    if (lk) IOLockLock(lk);
    __atomic_store_n(&gMicRt.targetGainPct, clamped, __ATOMIC_RELEASE);
    __atomic_store_n(&gMicRt.targetMuted, muted, __ATOMIC_RELEASE);
    __atomic_store_n(&gMicRt.devFmt, stream_fmt, __ATOMIC_RELEASE);
    __atomic_store_n(&gMicRt.engineWanted, running, __ATOMIC_RELEASE);
    if (lk) IOLockUnlock(lk);
    wakeMicWorker();
    return TB376FC_MIC_OK;
}

extern "C" int tb376fc_mic_probe(void) {
    if (!ensureBaseWindows(&gMicRt)) {
        tb376fc_mic_status = TB376FC_MIC_ERR_MMIO;
        return TB376FC_MIC_ERR_MMIO;
    }
    __atomic_store_n(&gMicRt.allowWrites, false, __ATOMIC_RELEASE);
    Tb376fcMicHwOps roOps;
    zeroMem(&roOps, sizeof(roOps));
    roOps.ctx = &gMicRt;
    roOps.read32 = xnuMicRead32;
    roOps.dsb = micDsb;
    roOps.udelay = xnuMicUdelay;

    const int rc = tb376fc_mic_codec_ro_probe(&roOps, &gMicRt.lastProbe);
    tb376fc_mic_swr_enumerated = gMicRt.lastProbe.wcd_tx_slave_found ? 1u : 0u;
    gMicRt.stage = TB376FC_MIC_STAGE_RO_PROBED;
    tb376fc_mic_status = rc;
    IOLog("[tb376fc-mic] RO probe rc=%d rst=0x%x swr2=%u wcd_slv=%u mux=%u spk_wr=%u\n",
          rc,
          static_cast<unsigned>(gMicRt.lastProbe.tlmm_wcd_rst_cfg),
          gMicRt.lastProbe.swr2_ok ? 1u : 0u,
          static_cast<unsigned>(tb376fc_mic_swr_enumerated),
          tb376fc_audio_mux_is_ready() ? 1u : 0u,
          static_cast<unsigned>(tb376fc_mic_speaker_writes_must_be_zero));
    return rc;
}

extern "C" int tb376fc_mic_start(void) {
    bool gate3 = false;
    Tb376fcMicRoute route = TB376FC_MIC_ROUTE_RXTX_TX3_STEREO;
    const Tb376fcMicMode mode = queryMicBootMode(&gate3, &route);
    if (mode == TB376FC_MIC_MODE_PROBE) return tb376fc_mic_probe();
    if (mode == TB376FC_MIC_MODE_OFF) return TB376FC_MIC_OK;
    if (__atomic_exchange_n(&gMicStartOnce, 1u, __ATOMIC_ACQ_REL) != 0u) return TB376FC_MIC_OK;

    gMicRt.bootMode = mode;
    gMicRt.gate3Mode = gate3;
    gMicRt.route = route;
    if (!ensureBaseWindows(&gMicRt)) {
        tb376fc_mic_status = TB376FC_MIC_ERR_MMIO;
        return TB376FC_MIC_ERR_MMIO;
    }
    thread_t th = THREAD_NULL;
    __atomic_store_n(&gMicRt.stopRequested, false, __ATOMIC_RELEASE);
    __atomic_store_n(&gMicRt.workerRunning, 1u, __ATOMIC_RELEASE);
    if (kernel_thread_start(micWorkerThread, nullptr, &th) != KERN_SUCCESS) {
        __atomic_store_n(&gMicRt.workerRunning, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gMicStartOnce, 0u, __ATOMIC_RELEASE);
        tb376fc_mic_status = TB376FC_MIC_ERR_NOT_READY;
        return TB376FC_MIC_ERR_NOT_READY;
    }
    thread_deallocate(th);
    gMicRt.workerStarted = true;
    return TB376FC_MIC_OK;
}

extern "C" int tb376fc_mic_stop(void) {
    __atomic_store_n(&gMicRt.stopRequested, true, __ATOMIC_RELEASE);
    __atomic_store_n(&gMicRt.engineWanted, false, __ATOMIC_RELEASE);
    wakeMicWorker();
    /* Join micWorkerThread BEFORE tearing down SPF/codec/SMMU/DMA buffers */
    for (uint32_t wait = 0u; wait < 500u; ++wait) {
        if (__atomic_load_n(&gMicRt.workerRunning, __ATOMIC_ACQUIRE) == 0u) break;
        wakeMicWorker();
        IOSleep(10u);
    }
    const bool workerStopped = (__atomic_load_n(&gMicRt.workerRunning, __ATOMIC_ACQUIRE) == 0u);
    IOService *dev = __atomic_exchange_n(&gMicRt.publishedDev, nullptr, __ATOMIC_ACQ_REL);
    if (dev) {
        (void)dev->terminate(kIOServiceRequired | kIOServiceSynchronous);
        dev->release();
    }
    if (gMicRt.hwLock) {
        IOLockLock(gMicRt.hwLock);
        if (gMicRt.codecState.initialized) {
            (void)tb376fc_mic_codec_teardown(&gMicRt.hwOps, &gMicRt.codecState);
        }
        if (gMicRt.spfActive) {
            (void)tb376fc_mic_spf_session_stop_and_close(&gMicRt.spf, 64u, 1000u);
            gMicRt.spfActive = false;
        }
        if (workerStopped) {
            if (gMicRt.dmaMapped && gMicRt.dmaIova32 != 0u) {
                (void)tb376fc_audio_lpass_smmu_unmap_dma(gMicRt.dmaIova32, TB376FC_MIC_DMA_RING_BYTES);
                gMicRt.dmaMapped = false;
                gMicRt.dmaIova32 = 0u;
            }
            freeContig36(&gMicRt.dmaBuf);
        }
        IOLockUnlock(gMicRt.hwLock);
    }
    if (workerStopped) {
        gMicRt.workerStarted = false;
    }
    gMicRt.stage = TB376FC_MIC_STAGE_STOPPED;
    return TB376FC_MIC_OK;
}

extern "C" bool tb376fc_mic_is_active(void) {
    return gMicRt.spfActive && gMicRt.codecState.initialized;
}

#else // TB376FC_MIC_HOST_TEST

extern "C" int tb376fc_mic_probe(void) { return TB376FC_MIC_ERR_DISABLED; }
extern "C" int tb376fc_mic_start(void) { return TB376FC_MIC_ERR_DISABLED; }
extern "C" int tb376fc_mic_stop(void) { return TB376FC_MIC_ERR_DISABLED; }
extern "C" bool tb376fc_mic_is_active(void) { return false; }
extern "C" bool tb376fc_mic_ensure_ioaudio2_registered(void) { return false; }
extern "C" void tb376fc_mic_runtime_attach_ring(Tb376fcMicPcmRing *, Tb376fcMicPcmFormat) {}
extern "C" void tb376fc_mic_runtime_reconfig_ring(Tb376fcMicPcmRing *, uint32_t, Tb376fcMicPcmFormat, size_t) {}
extern "C" void tb376fc_mic_runtime_attach_status(volatile Tb376fcMicIoAudio2EngineStatus *, uint64_t *) {}
extern "C" void tb376fc_mic_runtime_set_anchor(uint64_t, uint64_t) {}
extern "C" int tb376fc_mic_runtime_notify_engine(bool, uint32_t, bool, Tb376fcMicPcmFormat) {
    return TB376FC_MIC_OK;
}

#endif // !TB376FC_MIC_HOST_TEST
