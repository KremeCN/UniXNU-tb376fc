// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB376FC Adreno 825 (Gen8.6.0, SM8735) Persistent KMD v8 Internal Header
// Silicon-verified Adreno 825 KMD internal definitions + TZ PAS Zap & Scanout Bridge.
// Dual-mode: XNU arm64e kernel (default) and Host ASan+UBSan unit tests (-DTB376FC_A825_HOST_TEST=1).
#ifndef TB376FC_ADRENO825_V8_INTERNAL_H
#define TB376FC_ADRENO825_V8_INTERNAL_H

#include "Tb376fcAdreno825Runtime.h"
#include "Tb376fcAdreno825Ifpc.h"
#include "Tb376fcAdreno825Scheduler.h"

#ifndef TB376FC_A825_HOST_TEST
#include "Tb376fcIoGpuProvider.h"
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include "NativeAdrenoPool.h"
#include <kern/thread_call.h>
#endif

extern "C" {
extern const uint8_t tb376fc_gpu_gmu_bin[];
extern const uint32_t tb376fc_gpu_gmu_bin_len;
extern const uint8_t tb376fc_gpu_sqe_fw[];
extern const uint32_t tb376fc_gpu_sqe_fw_len;
extern const uint8_t tb376fc_gpu_aqe_fw[];
extern const uint32_t tb376fc_gpu_aqe_fw_len;
extern const uint8_t tb376fc_gpu_zap_mbn[];
extern const uint32_t tb376fc_gpu_zap_mbn_len;
}

// ============================================================================
// Pure-Core Constants & Error Codes (Shared by XNU Kernel and Host Tests)
// ============================================================================
enum {
    TB376FC_A825_OK                =  0,
    TB376FC_A825_ERR_ARG           = -1,
    TB376FC_A825_ERR_ELF_FMT       = -2,
    TB376FC_A825_ERR_BOUNDS        = -3,
    TB376FC_A825_ERR_FORBIDDEN_PA  = -4,
    TB376FC_A825_ERR_NOMEM         = -5,
    TB376FC_A825_ERR_PAS_INIT      = -6,
    TB376FC_A825_ERR_PAS_MEM       = -7,
    TB376FC_A825_ERR_PAS_AUTH      = -8,
    TB376FC_A825_ERR_TIMEOUT       = -9,
    TB376FC_A825_ERR_PERM          = -10,
};

constexpr uint32_t kA825SmcPasInitImage    = 0xC2000201u; // SiP PIL pas_init_image (svc=0x02, cmd=0x01)
constexpr uint32_t kA825SmcPasMemSetup     = 0xC2000202u; // SiP PIL pas_mem_setup  (svc=0x02, cmd=0x02)
constexpr uint32_t kA825SmcPasAuthAndReset = 0xC2000205u; // SiP PIL pas_auth_reset (svc=0x02, cmd=0x05)
constexpr uint32_t kA825SmcPasShutdown     = 0xC2000206u; // SiP PIL pas_shutdown   (svc=0x02, cmd=0x06)
constexpr uint32_t kA825SmcGpuInitRegs     = 0xC2002801u; // SiP GPU init_cx_regs   (svc=0x28, cmd=0x01)
constexpr uint32_t kA825SmcWqAck           = 0x42002401u; // TZ WAITQ wq_ack        (svc=0x24, cmd=0x01)
constexpr uint32_t kA825SmcWqResume        = 0x42002402u; // TZ WAITQ wq_resume     (svc=0x24, cmd=0x02)

constexpr uint32_t kA825SmcArgInfoPasInit  = 0x00000082u; // nargs=2: VAL(0), RW(2)
constexpr uint32_t kA825SmcArgInfoPasMem   = 0x00000003u; // nargs=3: VAL, VAL, VAL
constexpr uint32_t kA825SmcArgInfoPasAuth  = 0x00000001u; // nargs=1: VAL
constexpr uint32_t kA825SmcMaxRetries      = 64u;

constexpr uint64_t kA825ForbiddenRdumpBase = 0x00000000FC800000ULL;
constexpr uint64_t kA825ForbiddenRdumpEnd  = 0x00000000FD000000ULL;
constexpr uint64_t kA825ForbiddenHighBase  = 0x00000009F4110000ULL;
constexpr uint64_t kA825ForbiddenHighEnd   = 0x0000000A00000000ULL;
constexpr uint64_t kA825Phys36Limit        = (UINT64_C(1) << 36);

constexpr uint32_t kA825RbDwords           = 8192u;
constexpr uint32_t kA825RbMask             = kA825RbDwords - 1u;
constexpr uint32_t kA825FenceIovaLo        = UINT32_C(0x00050100);
constexpr uint32_t kA825BvFenceIovaLo      = UINT32_C(0x0005010C);
constexpr uint32_t kA825StampBaseIovaLo    = UINT32_C(0x00050400);
constexpr uint32_t kA825StampSlots         = 64u;
constexpr uint32_t kA825PtPrivRwx          = 0u;
constexpr uint32_t kA825PtUserRx           = 1u;
constexpr uint32_t kA825PtUserRw           = 2u;

// ============================================================================
// Pure-Core ELF32/MBN-v7 Zap Shader Plan & SMC64 PAS Runner
// ============================================================================
constexpr uint32_t kA825ZapMaxLoadSegs = 8u;

struct Tb376fcA825ZapSegment {
    uint32_t fileOffset;
    uint32_t fileBytes;
    uint32_t memBytes;
    uint32_t paddr;
    uint32_t flags;
};

struct Tb376fcA825ZapPlan {
    uint32_t elfHdrBytes;
    uint32_t hashOffset;
    uint32_t hashBytes;
    uint32_t metadataBytes;
    uint32_t minAddr;
    uint32_t maxAddrAligned;
    uint32_t memSetupBytes;
    uint32_t rawLoadSpanBytes;
    bool relocatable;
    uint32_t loadSegCount;
    Tb376fcA825ZapSegment loadSegs[kA825ZapMaxLoadSegs];
};

typedef int64_t (*Tb376fcA825SmcInvokeFn)(
    void *cookie,
    uint64_t x0, uint64_t x1, uint64_t x2, uint64_t x3, uint64_t x4, uint64_t x5, uint64_t x6,
    uint64_t *outRes1, uint64_t *outRes2, uint64_t *outX6);

typedef void (*Tb376fcA825SmcDelayUsFn)(void *cookie, uint32_t delayUs);

struct Tb376fcA825ZapPasOps {
    void *cookie;
    Tb376fcA825SmcInvokeFn smcInvoke;
    void (*cacheCleanMeta)(void *cookie, void *va, size_t bytes);
    void (*barrierCarveout)(void *cookie, void *va, size_t bytes);
    Tb376fcA825SmcDelayUsFn delayUs;
};

struct Tb376fcA825ZapPasResult {
    int status;
    int32_t initRc;
    int32_t memSetupRc;
    int32_t authRc;
    int32_t shutdownRc;
    bool shutdownIssued;
    uint32_t usedMemSetupBytes;
    uint32_t retries;
};

bool tb376fcA825IsForbiddenPhys(uint64_t physAddr, uint64_t bytes);
int tb376fcA825ZapBuildPlan(const uint8_t *mbn, size_t mbnBytes, uint64_t carveoutPhys, uint64_t carveoutCapBytes, Tb376fcA825ZapPlan *outPlan);
int tb376fcA825ZapAssembleMetadata(const uint8_t *mbn, size_t mbnBytes, const Tb376fcA825ZapPlan *plan, uint8_t *outMeta, size_t metaCapBytes, size_t *outMetaBytes);
int tb376fcA825ZapStageCarveout(const uint8_t *mbn, size_t mbnBytes, const Tb376fcA825ZapPlan *plan, uint8_t *carveoutVirt, size_t carveoutBytes);
int64_t tb376fcA825SmcCallRetry(
    Tb376fcA825SmcInvokeFn fn,
    void *cookie,
    Tb376fcA825SmcDelayUsFn delayFn,
    uint64_t fnId,
    uint64_t argInfo,
    uint64_t a0,
    uint64_t a1,
    uint64_t a2,
    uint64_t *outRes1,
    uint32_t *outRetries);
int tb376fcA825ZapRunPas(
    const uint8_t *mbn, size_t mbnBytes, const Tb376fcA825ZapPlan *plan, uint32_t pasId,
    void *metaVirt, uint64_t metaPhys, size_t metaCapBytes,
    void *carveoutVirt, uint64_t carveoutPhys, size_t carveoutBytes,
    const Tb376fcA825ZapPasOps *ops, Tb376fcA825ZapPasResult *outRes);

// ============================================================================
// Pure-Core Gen8 PM4 Encoders, Scanout Guard/Blit, SMMU PT & BO Guard
// ============================================================================
uint32_t tb376fcA825OddParity32(uint32_t v);
uint32_t tb376fcA825Pkt7Hdr(uint32_t opcode, uint32_t cnt);
uint32_t tb376fcA825Pkt4Hdr(uint32_t reg, uint32_t cnt);
size_t tb376fcA825EncodeSetSecureMode(uint32_t *outWords, size_t capWords, uint32_t secureMode);
size_t tb376fcA825EncodeSubmitIb1(
    volatile uint32_t *ringWords,
    uint32_t ringCapDwords,
    uint32_t *inOutWptr,
    const Tb376fcA825IbDesc *ibs,
    uint32_t ibCount,
    uint64_t bvFenceIova,
    uint64_t brFenceIova,
    uint32_t fenceVal);
size_t tb376fcA825EncodeSubmitIb1Ex(
    volatile uint32_t *ringWords,
    uint32_t ringCapDwords,
    uint32_t *inOutWptr,
    const Tb376fcA825IbDesc *ibs,
    uint32_t ibCount,
    uint64_t bvFenceIova,
    uint64_t brFenceIova,
    uint32_t fenceVal,
    bool resetContext,
    uint32_t prevFence,
    uint64_t stampIova);

constexpr uint32_t kA825SubmitFlagResetCtx         = (1u << 0);
constexpr uint32_t kA825SubmitFlagWaitPrev         = (1u << 1);
constexpr uint32_t kA825SubmitFlagSkipPrologueFlush = (1u << 2);
constexpr uint32_t kA825SubmitFlagSkipPrologueWfi  = (1u << 3);

size_t tb376fcA825EncodeSubmitIb1V2(
    volatile uint32_t *ringWords,
    uint32_t ringCapDwords,
    uint32_t *inOutWptr,
    const Tb376fcA825IbDesc *ibs,
    uint32_t ibCount,
    uint64_t bvFenceIova,
    uint64_t brFenceIova,
    uint32_t fenceVal,
    uint32_t submitFlags,
    uint32_t prevFence,
    uint64_t stampIova);

int tb376fcA825ValidateScanoutWindow(uint64_t physAddr, uint64_t mapBytes, uint32_t width, uint32_t height, uint32_t stride);

// Comma-separated AGXAccelerator NativeSandboxGrantProcess allowlist read by XNU
// IOUserClient.cpp::native_sandbox_grant() (matched against 16-char proc_selfname).
static constexpr const char kTb376fcA825NativeSandboxGrantProcesses[] =
    "backboardd,SpringBoard,Spotlight,iconservicesagent,iconservicesd,Preferences,Settings,SettingsServices,"
    "WidgetRenderer_D,PosterBoard,AegirPoster,KaleidoscopePost,ChronoCore,mediaanalysisd,MTLCompilerService,"
    "adrenoprobed,CoreServicesUIAg,QuickLookSatelli,MobileSafari,Photos,MobileSlideShow,MobileNotes,Files,"
    "DocumentsApp,AppStore,Preview,Calculator,MobileCal,MobileTimer,Weather,Maps,Tips,Freeform,Contacts,"
    "MobileAddressBoo,Reminders,Music,TV,Books,iBooks,Shortcuts,Camera,VoiceMemos,FindMy,Passwords,Journal,"
    "searchd,duetexpertd,com.apple.WebKit,RenderBox,com.apple.IconSe,AppleTV,Podcasts,Stocks,News,Health,"
    "Fitness,Home,Games,MobileMail,MobileSMS,MobileStore,FaceTime,Translate,SequoiaTranslato,TVRemote,"
    "TVRemoteApp,MobilePhone,DockFolderViewSe,SafariViewServic,PhotosUIService,PhotosViewServic,"
    "BrowserKitViewSe,PreviewShell,com.apple.Safari,com.apple.mobile,CalendarWidgetEx,WorldClockWidget,"
    "CalculatorWidget,RemindersWidgetE,WeatherWidget,SharingUIService,LocalAuthenticat,MediaRemoteUI,"
    "com.apple.MapKit,FitnessWidget,mediaplaybackd,MercuryPosterExt,CollectionsPoste,PhotosPosterProv,"
    "ImagePlaygroundP,LegacyPoster,LoadingPoster,NullPoster,AmbientPhotoFram,AvatarPosterExte,"
    "ClockPosterExten,DynamicBackgroun,GradientBackgrou,EmojiPoster,EmojiPosterExten,GradientPoster,"
    "GradientPosterEx,HelloPoster,HelloPosterExten,PridePosterApp,PridePosterExten,ExtragalacticPos,"
    "RhizomePoster,Unity2025Poster,UnityPoster,UnityPosterApp,WeatherPoster,WeatherPosterApp,"
    "InfographPoster,MonogramPosterEx,WallpaperDiagnos,WallpaperSetting,TVWidgetExtensio,BatteriesWidgetE,"
    "BatteriesAvocado,ScreenTimeWidget,SleepWidgetExten,PeopleWidget_iOS,GCWidgets,BarcodeScanner,"
    "avconferenced,VTDecoderXPCServ,VTEncoderXPCServ,cameracaptured,UVCAssistant,mediaserverd,Magnifier,"
    "Measure,PhotoBooth,Photo Booth";

// Exact model of XNU IOUserClient.cpp::native_sandbox_grant() 16-char proc_selfname matching.
static inline bool tb376fcA825SandboxGrantAllowsProc(const char *grantList, const char *procName) {
    if (!grantList || !procName || procName[0] == '\0') {
        return false;
    }
    char name16[17];
    size_t nlen = 0u;
    while (nlen < 16u && procName[nlen] != '\0') {
        name16[nlen] = procName[nlen];
        ++nlen;
    }
    name16[nlen] = '\0';
    for (const char *at = grantList; *at != '\0';) {
        size_t len = 0u;
        while (at[len] != '\0' && at[len] != ',') {
            ++len;
        }
        const size_t cmpLen = (len < 16u) ? len : 16u;
        if (cmpLen > 0u) {
            bool eq = true;
            for (size_t i = 0u; i < cmpLen; ++i) {
                if (name16[i] != at[i]) {
                    eq = false;
                    break;
                }
            }
            if (eq && (len >= 16u || name16[len] == '\0')) {
                return true;
            }
        }
        at += len + (at[len] == ',' ? 1u : 0u);
    }
    return false;
}
int tb376fcA825BlitScanoutRect(
    uint8_t *dstScanout, size_t dstBytes, uint32_t dstWidth, uint32_t dstHeight, uint32_t dstStride,
    const uint8_t *srcPixels, size_t srcBytes, uint32_t srcStride,
    uint32_t rectX, uint32_t rectY, uint32_t rectW, uint32_t rectH);

int tb376fcA825CheckBoMapIova(uint64_t iova, uint64_t bytes);
bool tb376fcA825ClientVaWindow(uint32_t ownerClientId, uint64_t *outStart, uint64_t *outSize);
int tb376fcA825CheckClientBoMapIova(uint32_t ownerClientId, uint64_t iova, uint64_t bytes);
int tb376fcA825CheckIbRangeInBo(uint64_t boIova, uint64_t boBytes, uint64_t ibIova, uint32_t dwords);
int tb376fcA825CheckSubmitIb(
    uint32_t ownerClientId,
    uint64_t boIova,
    uint64_t boBytes,
    uint64_t ibHandle,
    uint64_t ibIova,
    uint32_t dwords);
bool tb376fcA825ShouldRecoverFault(
    uint32_t timeoutMs,
    uint32_t rptr,
    uint32_t wptr,
    uint32_t cpIntG,
    uint32_t brInt,
    uint32_t bvInt,
    uint32_t cb0Fsr);

struct Tb376fcA825PtArena {
    uint64_t *l0Virt;
    uint64_t l0Phys;
    uint64_t **poolVirts;
    uint64_t *poolPhys;
    uint32_t poolCap;
    uint32_t poolUsed;
};

int tb376fcA825PtMapPage(Tb376fcA825PtArena *arena, uint64_t iova, uint64_t pa, uint32_t perms, uint32_t writeback);
void tb376fcA825PtUnmapPage(Tb376fcA825PtArena *arena, uint64_t iova);
bool tb376fcA825PtWalk(const Tb376fcA825PtArena *arena, uint64_t iova, uint64_t *outPa, uint64_t *outPte);

// ============================================================================
// Pure-Core: O(1) L3-Reclaiming SMMU PT Pool, Cool DCVS/EPSS Governor, TSENS v2
// ============================================================================
constexpr uint32_t kA825PtMaxPages = 8192u;
constexpr uint32_t kA825PtFreeNone = 0xFFFFFFFFu;

typedef void (*Tb376fcA825PtFlushFn)(const void *addr, size_t len);

struct A825PtPool {
    uint64_t *virtBase;
    uint64_t physBase;
    uint32_t totalPages;
    uint32_t usedPages;
    uint32_t bumpPages;
    uint32_t freeHead;
    uint32_t freeCount;
    uint32_t pendingFreeHead;
    uint32_t pendingFreeTail;
    uint32_t pendingFreeCount;
    uint32_t reclaimedTotal;
    uint32_t reusedTotal;
    uint16_t *livePteCount;
    uint32_t *parentL2Slot;
    uint32_t *freeNext;
};

void tb376fcA825PtPoolInit(
    A825PtPool *pool,
    uint64_t *virtBase,
    uint64_t physBase,
    uint32_t totalPages,
    uint16_t *livePteCount,
    uint32_t *parentL2Slot,
    uint32_t *freeNext);
bool tb376fcA825PtPoolAllocPage(A825PtPool *pool, Tb376fcA825PtFlushFn flushFn, uint32_t *outIdx);
bool tb376fcA825PtPoolMapRange4k(
    A825PtPool *pool,
    uint32_t l0Idx,
    uint64_t iova,
    uint64_t phys,
    size_t bytes,
    uint32_t attrIdx,
    uint32_t permMode,
    Tb376fcA825PtFlushFn flushFn);
void tb376fcA825PtPoolUnmapRange4k(
    A825PtPool *pool,
    uint32_t l0Idx,
    uint64_t iova,
    size_t bytes,
    Tb376fcA825PtFlushFn flushFn);
uint32_t tb376fcA825PtPoolCommitTlbFlush(A825PtPool *pool);

enum A825CpuTier : uint32_t {
    kA825CpuTierIdle        = 0u,
    kA825CpuTierThermalCap  = 1u,
    kA825CpuTierActiveEff   = 2u,
    kA825CpuTierLaunchTurbo = 3u,
    kA825CpuTierCount       = 4u,
};

struct A825GovInput {
    uint64_t nowNs;
    bool touchActive;
    bool gpuBusy;
    uint32_t recentGpuUs;
    bool launchTurboActive;
    bool tsensValid;
    int32_t tsensMaxDeciC;
    int32_t tsensCpuDeciC;
    int32_t tsensGpuDeciC;
    uint32_t idleOppFloor;
    uint32_t idleBwFloor;
};

struct A825GovState {
    uint64_t lastTickNs;
    uint32_t idleMs;
    uint32_t heavyHoldMs;
    uint32_t curOpp;
    uint32_t curBw;
    bool turboThermalBlocked;
    bool thermalCapped;
    bool gpuThermalCapped;
    bool severeThermal;
};

struct A825GovOutput {
    uint32_t tgtOpp;
    uint32_t tgtBw;
    uint32_t cpuTier;
    bool turboThermalBlocked;
    bool thermalCapped;
    bool gpuThermalCapped;
    bool severeThermal;
};

void tb376fcA825EvalGovernor(A825GovState *st, const A825GovInput *in, A825GovOutput *out);
bool tb376fcA825DecodeTsensV2(uint32_t rawStatus, int32_t *outDeciC);
uint32_t tb376fcA825PickEpssRow(const uint32_t *mhz, const uint32_t *cores, uint32_t rows, uint32_t domainIdx, uint32_t targetMhz);

// ============================================================================
// Pure-Core: LLCC-Only Import Attr Selection + 0x7102 Clean Range + 0x7104 Perf Batch
// ============================================================================
constexpr uint32_t kA825MethodCleanImportRange    = UINT32_C(0x7102);
constexpr uint32_t kA825MethodPerfEmitBatch       = UINT32_C(0x7104);
constexpr uint32_t kA825PerfBatchEventBytes       = 32u;
constexpr uint32_t kA825PerfBatchMaxEvents        = 16u;
constexpr uint32_t kA825PerfBatchMaxBytes         = kA825PerfBatchMaxEvents * kA825PerfBatchEventBytes;
constexpr uint64_t kA825PerfMaxClockSkewTicks     = UINT64_C(24000000) * UINT64_C(5);
constexpr uint16_t kA825PerfEvtMetalCommit        = 3u;
constexpr uint16_t kA825PerfEvtMetalWusWait       = 4u;
constexpr uint16_t kA825PerfEvtM2vEncodeDone      = 5u;
constexpr uint16_t kA825PerfEvtRenderPassStats    = 15u;
constexpr uint16_t kA825PerfEvtMetalCpuDetail     = 17u;
constexpr uint16_t kA825PerfEvtRenderPassGpuSpan  = 18u;
constexpr uint16_t kA825PerfEvtThermalSample      = 19u; // kernel-only; rejected from userspace 0x7104
constexpr uint16_t kA825PerfEvtMetalCbFenceBind   = 20u; // Turnip exact causal Metal CB <-> KMD fence binding
constexpr uint16_t kA825PerfEvtShaderMeta         = 21u; // Turnip one-time per-sig12 IR3 shader & RT metadata
constexpr uint16_t kA825PerfUserForbiddenFlags    = UINT16_C(0x0030); // IRQ_CTX (0x10) | GPU_CLK (0x20)
constexpr uint16_t kA825PerfUserIrqCtxFlag        = UINT16_C(0x0010); // IRQ_CTX (forbidden on all userspace events)

struct Tb376fcA825PerfWireEvent {
    uint64_t tsTicks;
    uint32_t pid;
    uint16_t type;
    uint16_t cpuFlags;
    uint32_t arg0;
    uint32_t arg1;
    uint64_t aux;
};
static_assert(sizeof(Tb376fcA825PerfWireEvent) == kA825PerfBatchEventBytes,
              "Tb376fcA825PerfWireEvent must match 32-byte PRF1 ABI");

static inline bool tb376fcA825PerfEventTypeAllowed(uint16_t type) {
    return type == kA825PerfEvtMetalCommit ||
           type == kA825PerfEvtMetalWusWait ||
           type == kA825PerfEvtM2vEncodeDone ||
           type == kA825PerfEvtRenderPassStats ||
           type == kA825PerfEvtMetalCpuDetail ||
           type == kA825PerfEvtRenderPassGpuSpan ||
           type == kA825PerfEvtMetalCbFenceBind ||
           type == kA825PerfEvtShaderMeta;
}

static inline uint64_t tb376fcA825SanitizePerfTimestamp(uint64_t userTs, uint64_t nowTicks) {
    if (userTs == 0ull) {
        return nowTicks;
    }
    const uint64_t diff = (userTs >= nowTicks) ? (userTs - nowTicks) : (nowTicks - userTs);
    if (diff > kA825PerfMaxClockSkewTicks) {
        return nowTicks;
    }
    return userTs;
}

static inline uint16_t tb376fcA825SanitizePerfCpuFlags(uint16_t rawFlags) {
    return static_cast<uint16_t>(rawFlags & static_cast<uint16_t>(~kA825PerfUserForbiddenFlags));
}

static inline uint16_t tb376fcA825SanitizePerfCpuFlagsForType(uint16_t type, uint16_t rawFlags) {
    // Allow TB376FC_PERF_FLAG_GPU_CLK (0x0020) specifically on RENDER_PASS_GPU_SPAN (18)
    // whose aux payload carries hardware 19.2 MHz GPU ticks; always strip IRQ_CTX (0x0010).
    const uint16_t forbidden = (type == kA825PerfEvtRenderPassGpuSpan)
        ? kA825PerfUserIrqCtxFlag
        : kA825PerfUserForbiddenFlags;
    return static_cast<uint16_t>(rawFlags & static_cast<uint16_t>(~forbidden));
}

// Pure-core soak watch continuation and PRF1 thermal sample packers (0 FP/SIMD, host-testable).
static constexpr uint32_t kA825WatchProdWindows    = 36u;
static constexpr uint32_t kA825WatchSoakTimeoutSec = 600u;

static inline bool tb376fcA825WatchContinuousEnabled(
    bool perfTraceBootArg,
    uint32_t loopTimeoutSec) {
    return perfTraceBootArg || (loopTimeoutSec > kA825WatchSoakTimeoutSec);
}

static inline bool tb376fcA825WatchShouldContinue(
    uint32_t iter,
    bool continuousSoak,
    bool perfTraceRuntimeOn) {
    return continuousSoak || perfTraceRuntimeOn || (iter < kA825WatchProdWindows);
}

static inline uint16_t tb376fcA825ClampDeciC16(int32_t deciC) {
    if (deciC <= 0) return 0u;
    return (deciC > 0xFFFF) ? static_cast<uint16_t>(0xFFFFu) : static_cast<uint16_t>(deciC);
}

static inline uint8_t tb376fcA825PackThermalCapMask8(uint32_t packedThermalCapRaw) {
    const uint32_t top   = packedThermalCapRaw & 0x3u;
    const uint32_t cTier = (packedThermalCapRaw >> 8u) & 0x3u;
    const uint32_t gTier = (packedThermalCapRaw >> 16u) & 0x3u;
    return static_cast<uint8_t>(top | (cTier << 2u) | (gTier << 4u));
}

static inline uint32_t tb376fcA825PackThermalArg0(int32_t cpuDeciC, int32_t gpuDeciC) {
    return (static_cast<uint32_t>(tb376fcA825ClampDeciC16(cpuDeciC)) << 16u) |
           static_cast<uint32_t>(tb376fcA825ClampDeciC16(gpuDeciC));
}

static inline uint32_t tb376fcA825PackThermalArg1(
    int32_t peakDeciC,
    uint32_t packedThermalCapRaw,
    uint32_t gpuOpp) {
    return (static_cast<uint32_t>(tb376fcA825ClampDeciC16(peakDeciC)) << 16u) |
           (static_cast<uint32_t>(tb376fcA825PackThermalCapMask8(packedThermalCapRaw)) << 8u) |
           (gpuOpp & 0xFFu);
}

static inline uint64_t tb376fcA825PackThermalAux(int32_t battDeciC, uint32_t epssTier) {
    return (static_cast<uint64_t>(tb376fcA825ClampDeciC16(battDeciC)) << 16u) |
           static_cast<uint64_t>(epssTier & 0xFFFFu);
}

typedef uint64_t (*Tb376fcA825PerfNowFn)(void *ctx);
typedef void (*Tb376fcA825PerfEmitAtFn)(
    void *ctx,
    uint64_t tsTicks,
    uint16_t type,
    uint32_t pid,
    uint16_t cpuFlags,
    uint32_t arg0,
    uint32_t arg1,
    uint64_t aux);

struct Tb376fcA825PerfBatchResult {
    int status;
    uint32_t enabled;
    uint32_t accepted;
    uint32_t rejected;
};

static inline uint16_t tb376fcA825PerfRdLe16(const uint8_t *p) {
    return static_cast<uint16_t>(
        static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8u));
}

static inline uint32_t tb376fcA825PerfRdLe32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8u) |
           (static_cast<uint32_t>(p[2]) << 16u) |
           (static_cast<uint32_t>(p[3]) << 24u);
}

static inline uint64_t tb376fcA825PerfRdLe64(const uint8_t *p) {
    return static_cast<uint64_t>(tb376fcA825PerfRdLe32(p)) |
           (static_cast<uint64_t>(tb376fcA825PerfRdLe32(p + 4u)) << 32u);
}

static inline void tb376fcA825PerfWrLe32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8u) & 0xFFu);
    p[2] = static_cast<uint8_t>((v >> 16u) & 0xFFu);
    p[3] = static_cast<uint8_t>((v >> 24u) & 0xFFu);
}

static inline Tb376fcA825PerfBatchResult tb376fcA825IngestPerfBatch(
    const void *inBuf,
    size_t inSz,
    void *outBuf,
    size_t outSz,
    uint32_t perfEnabled,
    uint32_t authPid,
    Tb376fcA825PerfNowFn nowFn,
    Tb376fcA825PerfEmitAtFn emitFn,
    void *ctx) {
    const uint32_t fullOn = (perfEnabled & 1u);
    Tb376fcA825PerfBatchResult res = {
        TB376FC_A825_OK,
        fullOn,
        0u,
        0u,
    };
    if (inSz == 0u) {
        if (outBuf && outSz >= sizeof(uint32_t)) {
            tb376fcA825PerfWrLe32(static_cast<uint8_t *>(outBuf), fullOn ? perfEnabled : 0u);
        }
        return res;
    }
    if (!inBuf || (inSz % kA825PerfBatchEventBytes) != 0u || inSz > kA825PerfBatchMaxBytes) {
        res.status = TB376FC_A825_ERR_ARG;
        return res;
    }
    if (res.enabled == 0u) {
        if (outBuf && outSz >= sizeof(uint32_t)) {
            tb376fcA825PerfWrLe32(static_cast<uint8_t *>(outBuf), 0u);
        }
        return res;
    }

    const uint64_t nowTicks = nowFn ? nowFn(ctx) : 0ull;
    const uint8_t *raw = static_cast<const uint8_t *>(inBuf);
    const size_t count = inSz / kA825PerfBatchEventBytes;
    for (size_t i = 0u; i < count; ++i) {
        const uint8_t *rec = raw + (i * kA825PerfBatchEventBytes);
        const uint64_t userTs   = tb376fcA825PerfRdLe64(rec + 0u);
        const uint16_t evType   = tb376fcA825PerfRdLe16(rec + 12u);
        const uint16_t rawFlags = tb376fcA825PerfRdLe16(rec + 14u);
        const uint32_t arg0     = tb376fcA825PerfRdLe32(rec + 16u);
        const uint32_t arg1     = tb376fcA825PerfRdLe32(rec + 20u);
        const uint64_t aux      = tb376fcA825PerfRdLe64(rec + 24u);
        if (!tb376fcA825PerfEventTypeAllowed(evType)) {
            ++res.rejected;
            continue;
        }
        const uint64_t ts = tb376fcA825SanitizePerfTimestamp(userTs, nowTicks);
        const uint16_t flags = tb376fcA825SanitizePerfCpuFlagsForType(evType, rawFlags);
        if (emitFn) {
            emitFn(ctx, ts, evType, authPid, flags, arg0, arg1, aux);
        }
        ++res.accepted;
    }

    if (res.accepted == 0u && res.rejected > 0u) {
        res.status = TB376FC_A825_ERR_ARG;
        return res;
    }
    if (outBuf && outSz >= sizeof(uint32_t)) {
        tb376fcA825PerfWrLe32(static_cast<uint8_t *>(outBuf), perfEnabled);
    }
    return res;
}
constexpr uint32_t kA825CleanFlagInvalidate       = (1u << 0);  // dc civac (GPU->CPU readback) instead of dc cvac
constexpr uint32_t kA825CleanFlagRegisterClient   = (1u << 1);  // opt client into precision userspace seed flush
constexpr uint32_t kA825CleanFlagWrapped          = (1u << 2);  // telemetry tag: dirty/GPU-written wrapped no-copy buffer
constexpr uint32_t kA825CleanResCacheable         = (1u << 0);  // range had cacheable DRAM pages (hc=1)
constexpr uint32_t kA825CleanResBoHit             = (1u << 1);  // matched existing wired BO slot (zero prepare)
constexpr uint32_t kA825MaxDpuScanPa0             = 8u;         // 8-entry ring (4 internal + 4 external active scanouts)
constexpr uint64_t kA825DpuScanFlagLlcc          = UINT64_C(1); // Bit 0 in page-aligned dpuScanPa0[]: preserve attrIdx=2 LLCC

enum Tb376fcA825DpuScanMode : uint32_t {
    kA825DpuScanNone = 0u,
    kA825DpuScanNc   = 1u, // Legacy NC DPU/DP scanout: downgrade GPU PTE -> attrIdx=1 NC, clear hasCacheable
    kA825DpuScanLlcc = 2u, // LLCC DPU scanout (dpu-llcc=1): preserve GPU PTE attrIdx=2 WBWA-LLCC, clear hasCacheable
};

uint32_t tb376fcA825CalcImportAttrIdx(
    bool isImport,
    bool isDpuScan,
    uint32_t writeback,
    bool mairLlccPool,
    bool llccImports);

static inline Tb376fcA825DpuScanMode tb376fcA825LookupDpuScanMode(
    const uint64_t *table,
    uint32_t count,
    uint64_t pa0) {
    if (!table || pa0 == 0ull || (pa0 & UINT64_C(0xfff)) != 0ull || count == 0u) {
        return kA825DpuScanNone;
    }
    const uint32_t n = (count < kA825MaxDpuScanPa0) ? count : kA825MaxDpuScanPa0;
    for (uint32_t i = 0u; i < n; ++i) {
        if ((table[i] & ~UINT64_C(0xfff)) == pa0) {
            return ((table[i] & kA825DpuScanFlagLlcc) != 0ull) ? kA825DpuScanLlcc : kA825DpuScanNc;
        }
    }
    return kA825DpuScanNone;
}

static inline bool tb376fcA825HasDpuScanPa0(
    const uint64_t *table,
    uint32_t count,
    uint64_t pa0) {
    return tb376fcA825LookupDpuScanMode(table, count, pa0) == kA825DpuScanNc;
}

static inline bool tb376fcA825RecordDpuScanPa0(
    uint64_t *table,
    uint32_t *ioCount,
    uint64_t pa0) {
    if (!table || !ioCount || pa0 == 0ull || (pa0 & UINT64_C(0xfff)) != 0ull) return false;
    const uint32_t n = (*ioCount < kA825MaxDpuScanPa0) ? *ioCount : kA825MaxDpuScanPa0;
    for (uint32_t i = 0u; i < n; ++i) {
        if ((table[i] & ~UINT64_C(0xfff)) == pa0) {
            if ((table[i] & kA825DpuScanFlagLlcc) != 0ull) {
                // Upgrade LLCC entry to strict NC when an NC reader (e.g. external DP or dpu-llcc=0) maps it.
                table[i] = pa0;
                return true;
            }
            return false;
        }
    }
    const uint32_t idx = (*ioCount) & (kA825MaxDpuScanPa0 - 1u);
    table[idx] = pa0;
    *ioCount = (*ioCount == UINT32_MAX) ? kA825MaxDpuScanPa0 : (*ioCount + 1u);
    return true;
}

static inline bool tb376fcA825RecordDpuScanLlccPa0(
    uint64_t *table,
    uint32_t *ioCount,
    uint64_t pa0) {
    if (!table || !ioCount || pa0 == 0ull || (pa0 & UINT64_C(0xfff)) != 0ull) return false;
    const uint32_t n = (*ioCount < kA825MaxDpuScanPa0) ? *ioCount : kA825MaxDpuScanPa0;
    for (uint32_t i = 0u; i < n; ++i) {
        if ((table[i] & ~UINT64_C(0xfff)) == pa0) {
            // Already tracked (preserve existing NC entry if present; dedup existing LLCC entry).
            return false;
        }
    }
    const uint32_t idx = (*ioCount) & (kA825MaxDpuScanPa0 - 1u);
    table[idx] = pa0 | kA825DpuScanFlagLlcc;
    *ioCount = (*ioCount == UINT32_MAX) ? kA825MaxDpuScanPa0 : (*ioCount + 1u);
    return true;
}

// Pure-core state transition for tb376fc_a825_mark_dpu_scanout_llcc_pa():
// Clears CPU-cacheable tracking (turning subsequent 0x7102 flushes into no-ops)
// and sets isDpuScanout=true without downgrading GPU PTE attrIdx=2 (WBWA-LLCC).
// Returns true iff ONE initial clean+invalidate is needed.
static inline bool tb376fcA825ApplyDpuScanoutLlccToBo(
    bool *ioHasCacheable,
    bool *ioCacheableDram,
    bool *ioCoherentImport,
    bool *ioIsDpuScanout,
    bool *outRemovedFromCacheList) {
    if (outRemovedFromCacheList) *outRemovedFromCacheList = false;
    const bool hadCacheable = ioHasCacheable ? *ioHasCacheable : false;
    const bool hadCacheDram = ioCacheableDram ? *ioCacheableDram : false;
    if (ioCoherentImport) *ioCoherentImport = false;
    if (ioHasCacheable) *ioHasCacheable = false;
    if (ioCacheableDram) *ioCacheableDram = false;
    if (ioIsDpuScanout) *ioIsDpuScanout = true;
    if (outRemovedFromCacheList) *outRemovedFromCacheList = hadCacheDram;
    return hadCacheable || hadCacheDram;
}

// Pure-core 0x7102 CleanImportRange BO-hit predicate:
// returns true iff CPU cache maintenance (dc cvac/civac) must run.
static inline bool tb376fcA825CleanImportBoHitNeedsFlush(bool boHasCacheable) {
    return boHasCacheable;
}
bool tb376fcA825PageAlignRange(
    uint64_t addr,
    uint64_t bytes,
    uint64_t maxBytes,
    uint64_t *outAddr,
    uint64_t *outBytes);
bool tb376fcA825MatchImportRange(
    uint64_t boUserAddr,
    uint64_t boBytes,
    uint64_t reqAddr,
    uint64_t reqBytes,
    uint64_t *outSubOff);

// ============================================================================
// Bug 3 Pure-Core: Pageable Overflow Cache Policy & Low-Pool Graveyard Reap
// ============================================================================
// 8-slot (<= 128 MiB single, <= 512 MiB total) same-PID pageable-wc overflow reuse cache
// matching backboardd 64 MiB + 80 MiB transients cleanly on 12 GiB RAM.
static constexpr uint32_t kA825MaxOverflow            = 8u;
static constexpr uint64_t kA825OverflowMinBytes       = (16ull << 20);
static constexpr uint64_t kA825OverflowMaxSingleBytes = (128ull << 20);
static constexpr uint64_t kA825OverflowMaxTotalBytes  = (512ull << 20);
static constexpr uint32_t kA825LowPoolGraveReapKiB    = (128u << 10);

static inline bool tb376fcA825CanParkOverflow(uint64_t boBytes, uint32_t curCount, uint64_t curBytes) {
    if (boBytes < kA825OverflowMinBytes || boBytes > kA825OverflowMaxSingleBytes) return false;
    if (curCount >= kA825MaxOverflow) return false;
    if (curBytes > kA825OverflowMaxTotalBytes || boBytes > (kA825OverflowMaxTotalBytes - curBytes)) return false;
    return true;
}

static inline bool tb376fcA825ShouldReapGraveInline(
    uint32_t fastSubMode,
    bool irqAttached,
    uint32_t graveCount,
    uint64_t graveBytes,
    uint32_t poolFreeKiB) {
    if (graveCount == 0u) return false;
    return (fastSubMode == 0u || !irqAttached || graveCount >= 32u ||
            graveBytes >= (64ull << 20) || poolFreeKiB < kA825LowPoolGraveReapKiB);
}

// SIGBUS (EXC_ARM_DA_ALIGN 0x101) Defense-in-Depth:
// Multi-run (grant->count > 1) Tb376fcPoolView descriptors clear DEVICE_PAGER_CONTIGUOUS
// so XNU vm_fault queries pmap_cache_attributes(pn). Only allow multi-run pool views when
// boot probe verified pmap_cache_attributes() returns VM_WIMG_WCOMB (0x6, pmap.o);
// otherwise fail-closed to single-run pool views + XNU DRAM pageable-WC fallback (never VM_WIMG_IO!).
static constexpr uint32_t kA825VmWimgMask  = 0x3fu;
static constexpr uint32_t kA825VmWimgWcomb = 0x06u;

static inline bool tb376fcA825PmapWimgIsWcomb(uint32_t wimg) {
    return (wimg & kA825VmWimgMask) == kA825VmWimgWcomb;
}

static inline bool tb376fcA825PoolRunsAllowed(uint32_t runCount, bool pmapWcombOk) {
    return (runCount > 0u) && (runCount == 1u || pmapWcombOk);
}

// ============================================================================
// Pure-Core: NativeAdrenoABI Query MemoryPressure & RequireUncached BoMap Probe
// ============================================================================
// Exact wire parity with NativeAdrenoABI.h.
// HARD SM8735P SILICON INVARIANT: Adreno 825 TPL1/UCHE only snoops LLCC (SCID=9,
// MAIR 0xF4, attrIdx=2), NEVER Cortex-X4/A720 DSU L1/L2/L3. Therefore
// kA825AbiParamsImportRwCoherent (128) MUST remain 0 (disabled) on SM8735P.
static constexpr uint32_t kA825AbiParamsHostImport          = 1u;
static constexpr uint32_t kA825AbiParamsMemoryPressure      = 4u;
static constexpr uint32_t kA825AbiParamsImportRwCoherent    = 128u;
static constexpr uint32_t kA825AbiParamsImportUncachedProbe = 256u;
static constexpr uint32_t kA825AbiParamsPerfTrace           = 512u;
static constexpr uint32_t kA825AbiMapFlagRequireUncached    = 1u;

// Pool memory-pressure hysteresis thresholds (KiB) and 2-bit latch state.
static constexpr uint32_t kA825PoolPressureLowKiB           = (256u << 10); // assert < 256 MiB free
static constexpr uint32_t kA825PoolPressureClearKiB         = (384u << 10); // clear >= 384 MiB free
static constexpr uint8_t  kA825PressureBitLowWater          = (1u << 0);
static constexpr uint8_t  kA825PressureBitFallback          = (1u << 1);

static inline uint8_t tb376fcA825StepPoolPressure(
    uint8_t prevState,
    bool poolEnabled,
    uint32_t poolTotalKiB,
    uint32_t poolFreeKiB,
    bool fallbackHit,
    bool allocSucceeded) {
    uint8_t st = static_cast<uint8_t>(prevState & (kA825PressureBitLowWater | kA825PressureBitFallback));
    if (fallbackHit) {
        st = static_cast<uint8_t>(st | kA825PressureBitFallback);
    } else if (allocSucceeded) {
        st = static_cast<uint8_t>(st & ~kA825PressureBitFallback);
    }
    if (poolEnabled && poolTotalKiB > 0u) {
        const uint32_t clearKiB = (poolTotalKiB > kA825PoolPressureClearKiB)
            ? kA825PoolPressureClearKiB
            : (poolTotalKiB / 2u);
        const uint32_t lowKiB = (clearKiB > kA825PoolPressureLowKiB)
            ? kA825PoolPressureLowKiB
            : (clearKiB / 2u);
        if (poolFreeKiB < lowKiB) {
            st = static_cast<uint8_t>(st | kA825PressureBitLowWater);
        } else if (poolFreeKiB >= clearKiB) {
            st = static_cast<uint8_t>(st & ~kA825PressureBitLowWater);
        }
    } else {
        st = static_cast<uint8_t>(st & ~kA825PressureBitLowWater);
    }
    return st;
}

static inline uint32_t tb376fcA825BuildQueryFlags(bool poolPressure) {
    return kA825AbiParamsHostImport |
           (poolPressure ? kA825AbiParamsMemoryPressure : 0u) |
           kA825AbiParamsImportUncachedProbe;
}

static inline uint32_t tb376fcA825BuildQueryFlagsEx(bool poolPressure, bool perfTraceEnabled) {
    return tb376fcA825BuildQueryFlags(poolPressure) |
           (perfTraceEnabled ? kA825AbiParamsPerfTrace : 0u);
}

enum Tb376fcA825BoMapProbeStatus : int {
    kA825BoMapProbeOk          =  0,
    kA825BoMapProbeBadArg      = -1,
    kA825BoMapProbeUnsupported = -9,
};

static inline int tb376fcA825ValidateBoMapRequest(
    uint32_t permissions,
    uint32_t writeback,
    uint32_t shareability,
    uint32_t reserved) {
    const bool reqUncached = (reserved == kA825AbiMapFlagRequireUncached);
    if ((reserved != 0u && !reqUncached) ||
        (permissions & 1u) == 0u ||
        (permissions & ~3u) != 0u ||
        writeback > 1u ||
        (shareability != 2u && shareability != 3u)) {
        return kA825BoMapProbeBadArg;
    }
    return kA825BoMapProbeOk;
}

static inline int tb376fcA825CheckBoMapRequireUncached(
    bool boIsImport,
    bool boReadOnly,
    bool boOwnerUncached,
    uint32_t permissions,
    uint32_t writeback,
    uint32_t shareability,
    uint32_t reserved) {
    const int reqRc = tb376fcA825ValidateBoMapRequest(permissions, writeback, shareability, reserved);
    if (reqRc != kA825BoMapProbeOk) return reqRc;
    if (reserved != kA825AbiMapFlagRequireUncached) return kA825BoMapProbeOk;
    const uint32_t effPerms = boReadOnly ? (permissions & ~2u) : permissions;
    if (!boIsImport || (effPerms & 2u) == 0u || writeback != 0u || shareability != 2u) {
        return kA825BoMapProbeBadArg;
    }
    return boOwnerUncached ? kA825BoMapProbeOk : kA825BoMapProbeUnsupported;
}

static inline uint32_t tb376fcA825ClampWaitTimeoutMs(uint64_t timeoutNs) {
    static constexpr uint64_t kMaxWaitMs = 5000ull;
    static constexpr uint64_t kMaxWaitNs = kMaxWaitMs * UINT64_C(1000000);
    if (timeoutNs >= kMaxWaitNs) {
        return static_cast<uint32_t>(kMaxWaitMs);
    }
    return static_cast<uint32_t>((timeoutNs + UINT64_C(999999)) / UINT64_C(1000000));
}

static inline bool tb376fcA825FenceNeedsWait(uint32_t observedFence, uint32_t targetFence) {
    return (targetFence != 0u) && (static_cast<int32_t>(observedFence - targetFence) < 0);
}

static inline bool tb376fcA825FenceReached(uint32_t observedFence, uint32_t targetFence) {
    return !tb376fcA825FenceNeedsWait(observedFence, targetFence);
}

static inline bool tb376fcA825FenceIsNewer(uint32_t candidateFence, uint32_t currentFence) {
    return (candidateFence != currentFence) &&
           (static_cast<int32_t>(candidateFence - currentFence) > 0);
}

static inline uint32_t tb376fcA825FenceUnretired(uint32_t observedFence, uint32_t lastFence) {
    return tb376fcA825FenceNeedsWait(observedFence, lastFence)
        ? (lastFence - observedFence)
        : 0u;
}

// Dekker writer-side entry for 0x7100 cache export vs USB-DBG CMD_CACHE_PULL:
// MUST clear cacheReady with SEQ_CST BEFORE checking pullBusy with SEQ_CST so
// neither side can enter concurrently (prevents IOFree UAF while USB streams).
static inline bool tb376fcA825CacheExportBegin(volatile uint32_t *cacheReady,
                                               volatile uint32_t *pullBusy) {
    if (!cacheReady || !pullBusy) return false;
    __atomic_store_n(cacheReady, 0u, __ATOMIC_SEQ_CST);
    return __atomic_load_n(pullBusy, __ATOMIC_SEQ_CST) == 0u;
}

enum A825BoDeferKind : uint8_t {
    kA825BoDeferNone      = 0u,
    kA825BoDeferGraveyard = 1u,
    kA825BoDeferOverflow  = 2u,
};

struct A825BoDeferred {
    uint8_t  kind;
    uint8_t  pad0;
    uint16_t spanCount;
    uint16_t ownerClientId;
    uint16_t pad1;
    uint32_t ownerPid;
    uint32_t fence;
    uint32_t graveToken;
    uint32_t sessionGen;
    uint64_t iova;
    uint64_t bytes;
};

enum A825GraveCommitAction : uint8_t {
    kA825GraveCommitCompleteOnly   = 0u,
    kA825GraveCommitAttachReserved = 1u,
    kA825GraveCommitInsertDirect   = 2u,
    kA825GraveCommitReapAndRetry   = 3u,
    kA825GraveCommitWaitFullFence  = 4u,
    kA825GraveCommitPinUnretired   = 5u,
    kA825GraveCommitUnmapRelease   = 6u,
};

static inline bool tb376fcA825GraveRangeOverlaps(
    uint64_t aIova,
    uint64_t aBytes,
    uint64_t bIova,
    uint64_t bBytes) {
    if (aBytes == 0ull || bBytes == 0ull) return false;
    if (aIova > UINT64_MAX - aBytes || bIova > UINT64_MAX - bBytes) return true;
    return (aIova < bIova + bBytes) && (bIova < aIova + aBytes);
}

static inline bool tb376fcA825GraveEntryCanReap(
    bool started,
    uint32_t observedFence,
    uint32_t retireFence,
    bool hasDesc) {
    if (!hasDesc) return false;
    return !started || tb376fcA825FenceReached(observedFence, retireFence);
}

static inline A825GraveCommitAction tb376fcA825DecideGraveCommit(
    bool started,
    bool fenceNeedsWait,
    bool hasReservedSlot,
    uint32_t graveCount,
    uint32_t maxGrave,
    bool alreadyReaped,
    bool alreadyWaited) {
    if (!started) return kA825GraveCommitCompleteOnly;
    if (!fenceNeedsWait) return kA825GraveCommitUnmapRelease;
    if (hasReservedSlot) return kA825GraveCommitAttachReserved;
    if (graveCount < maxGrave) return kA825GraveCommitInsertDirect;
    if (!alreadyReaped) return kA825GraveCommitReapAndRetry;
    if (!alreadyWaited) return kA825GraveCommitWaitFullFence;
    return kA825GraveCommitPinUnretired;
}

static inline A825GraveCommitAction tb376fcA825DecideGraveCommitForSession(
    bool started,
    uint32_t curSessionGen,
    uint32_t defSessionGen,
    uint32_t defGraveToken,
    bool fenceNeedsWait,
    bool hasReservedSlot,
    uint32_t graveCount,
    uint32_t maxGrave,
    bool alreadyReaped,
    bool alreadyWaited) {
    // Reject deferred commits from a prior stop/restart GPU session (or whose reserved
    // graveyard slot was cleared) so stale IOVAs never unmap or enter a new session's gfxL0.
    if (!started || defSessionGen != curSessionGen || (defGraveToken != 0u && !hasReservedSlot)) {
        return kA825GraveCommitCompleteOnly;
    }
    return tb376fcA825DecideGraveCommit(
        started, fenceNeedsWait, hasReservedSlot, graveCount, maxGrave, alreadyReaped, alreadyWaited);
}

static inline bool tb376fcA825WaitFenceTimeoutCanInspect(
    bool started,
    uintptr_t smmuBase,
    const void *gfxBufVirt,
    const volatile uint32_t *scratch) {
    return started && (smmuBase != 0u) && (gfxBufVirt != nullptr) && (scratch != nullptr);
}

static inline bool tb376fcA825CanDecrementBusyClean(
    bool slotInUse,
    uint64_t slotHandle,
    uint64_t savedHandle,
    uint32_t busyClean) {
    return slotInUse && (slotHandle == savedHandle) && (busyClean > 0u);
}

static inline int tb376fcA825ValidatePresentRequest(
    uint64_t address,
    uint32_t width,
    uint32_t height,
    uint32_t stride,
    uint64_t reqBytes,
    uint32_t maxWidth,
    uint32_t maxHeight,
    uint64_t maxSrcBytes,
    uint64_t *outSrcBytes) {
    if (outSrcBytes) *outSrcBytes = 0ull;
    if (!address || width == 0u || height == 0u || width > maxWidth || height > maxHeight) {
        return TB376FC_A825_ERR_ARG;
    }
    const uint64_t rowBytes = static_cast<uint64_t>(width) * 4ull;
    if (static_cast<uint64_t>(stride) < rowBytes) {
        return TB376FC_A825_ERR_ARG;
    }
    const uint64_t minSrcBytes =
        static_cast<uint64_t>(height - 1u) * static_cast<uint64_t>(stride) + rowBytes;
    if (minSrcBytes == 0ull || minSrcBytes > maxSrcBytes) {
        return TB376FC_A825_ERR_BOUNDS;
    }
    if (reqBytes > maxSrcBytes) {
        return TB376FC_A825_ERR_BOUNDS;
    }
    const uint64_t srcBytes = (reqBytes >= minSrcBytes) ? reqBytes : minSrcBytes;
    if (outSrcBytes) *outSrcBytes = srcBytes;
    return TB376FC_A825_OK;
}

// ============================================================================
// XNU Kernel State & Hardware Helpers (Verbatim V7 + v8 Extensions)
// ============================================================================
#ifndef TB376FC_A825_HOST_TEST

static constexpr uint32_t kV8MaxBos     = TB376FC_A825_MAX_BOS;
static constexpr uint64_t kV8MaxBoBytes = TB376FC_A825_MAX_BO_BYTES;
static constexpr uint32_t kV8MaxClients = 64u;

struct A825MmioWin {
    IOMemoryDescriptor *desc;
    IOMemoryMap *map;
    uintptr_t virt;
    uint64_t phys;
    uint64_t size;
};

struct A825DmaBuf {
    IOBufferMemoryDescriptor *desc;
    uint8_t *virt;
    uint64_t phys;
    size_t size;
};

struct A825BoSlot {
    bool inUse;
    bool mapped;
    bool isImport;
    bool readOnly;
    uint32_t token;
    uint32_t ownerClientId;
    uint64_t handle;
    uint64_t iova;
    uint64_t bytes;
    uint32_t perms;
    uint32_t writeback;
    uint32_t spanCount;
    bool cacheableDram;
    bool coherentImport;
    bool hasCacheable;
    bool ownerUncached;  // Verified per-page !hasCacheable at BoImport (uses existing pad before pa0)
    bool isPool;
    bool isPageable;
    uint8_t mappedAttr;
    bool isDpuScanout;   // Packed into existing 1-byte pad before pa0 (+0 B sizeof(A825BoSlot))
    uint64_t pa0;
    uint64_t userAddr;
    uint32_t pendFence;
    uint16_t cachePos;
    uint16_t impPos;
    uint16_t mappedPos;
    uint16_t mappedActive;
    uint32_t busyClean;
    IOMemoryDescriptor *desc;
    uint32_t metaLen;
    uint8_t meta[64];
};

static constexpr uint32_t kA825MaxGrave = 512u;
struct A825MappedRange {
    uint64_t lo;
    uint64_t hi;
    uint16_t boIdx;
    uint16_t pad;
    uint32_t cid;
};
struct A825GraveEntry {
    IOMemoryDescriptor *desc;
    uint64_t iova;
    uint64_t bytes;
    uint32_t retireFence;
    uint32_t token;  // Non-zero while reserved by two-phase detach->commit (+0 B size)
};
static_assert(sizeof(A825GraveEntry) == 32u, "Keep A825GraveEntry 32 B");

// Overflow slot state (repacked to exact 32 B -> +0 B __DATA!)
struct A825OverflowSlot {
    IOMemoryDescriptor *desc;
    uint64_t parkedNs;
    uint32_t bytes;
    uint32_t ownerPid;
    uint16_t spans;
    uint16_t ownerClientId;
    bool clean;
    bool scrubbing;
    bool orphan;
};
static_assert(sizeof(A825OverflowSlot) == 32u, "Keep A825OverflowSlot 32 B (+0 B __DATA)");
static_assert(kA825OverflowMaxSingleBytes <= UINT32_MAX, "Overflow slot bytes must fit uint32_t");
static_assert((kA825OverflowMaxSingleBytes / 4096ull) <= UINT16_MAX, "Overflow spans must fit uint16_t");
static_assert(kV8MaxClients <= UINT16_MAX, "Overflow ownerClientId must fit uint16_t");

struct A825EpssDomain {
    A825MmioWin win;
    bool ok;
    uint8_t bootTurboRow;  // Packed into existing 3-byte pad before rows (+0 B __DATA)
    uint32_t rows;
    uint32_t mhz[40];
    uint32_t cores[40];
    uint32_t tierRow[kA825CpuTierCount];
    uint32_t curRow;
};

struct A825TsensCtl {
    A825MmioWin srot;
    A825MmioWin tm;
    bool ok;
    uint32_t hwVer;
};

struct A825CoreState {
    IOLock *lock;
    bool bridgeRegistered;
    bool started;
    bool oobHeld;
    bool gxOn;
    bool cb0Ok;
    bool cb5Ok;
    uintptr_t gccVirt;
    void *rpmhCookie;
    Tb376fcA825RpmhVoteFn rpmhFn;

    A825MmioWin qfprom;
    A825MmioWin gpuSubsys;
    uintptr_t smmuBase;
    uint64_t gr1Off;
    uint64_t cb0Off;
    uint64_t cb5Off;

    A825DmaBuf ptBuf;
    A825DmaBuf gmuBuf;
    A825DmaBuf gfxBuf;
    A825PtPool ptPool;
    uint32_t gmuL0;
    uint32_t gfxL0;

    volatile uint32_t *rb0;
    volatile uint32_t *scratch;
    uint32_t rbWptr;
    uint32_t nextFence;
    uint32_t observedFence;
    uint32_t submits;
    uint32_t faults;
    uint32_t suspends;

    uint32_t hwId;
    uint32_t speedBin;
    uint32_t gmuVer0;
    uint32_t gmuVer2;

    uint64_t nextHandle;
    A825BoSlot *bos;  // Hotfix-R12: heap, kV8MaxBos slots (allocated in tb376fc_a825_register_bridge)
    Tb376fcA825V8Diag v8Diag;
    IOLock *waitLock;
    uint32_t clientLastFence[kV8MaxClients + 1u];
    uint32_t perfPub, perfAcq, perfSkip, perfSleeps, perfFreshMaps;
    uint64_t perfCleanBytes, perfCleanNs;
    uint16_t *cacheIdx;  // heap, kV8MaxBos entries
    uint32_t cacheCount;
    uint16_t *impIdx;    // heap, kV8MaxBos entries (O(1) dense live-import lookup for 0x7102)
    uint32_t impCount;
    bool clientPrecisionFlush[kV8MaxClients + 1u];
    uint32_t perfImpCleans;
    uint64_t perfImpCleanBytes;
    uint64_t perfImpCleanNs;
    uint32_t perfSeedCleans;
    uint32_t perfSeedInvCleans;
    uint32_t perfSeedWrapped;
    uint32_t perfSeedWcSkips;
    uint32_t perfSeedBoHits;
    uint64_t perfSeedCleanBytes;
    uint64_t perfSeedCleanNs;
    uint64_t dbgBadHandle;
    uint32_t dbgBadIdx, dbgBadCount;
    bool poolEnabled;
    bool ioCoherent;
    bool poolPmapWcombOk;  // pmap_cache_attributes(pool_pa) == VM_WIMG_WCOMB (uses existing 2B pad, +0 B __DATA)
    uint8_t poolPressure;  // 2-bit low-water / fallback latch (uses final 1B pad before compositorClientId, +0 B __DATA)
    uint32_t compositorClientId;
    thread_call_t fenceWakeCall;
    bool irqAttached;
    uint32_t perfIrqs, perfFenceIrqs, perfIrqWakes, perfIrqAwake;
    IOLock *hfiLock;
    IOLock *dcvsLock;
    bool dcvsEnabled;
    uint32_t dcvsOpp, dcvsBw, dcvsUps, dcvsDowns, dcvsErrs;
    // Context reset tracking + per-submit GPU exec/queue diagnostics
    uint32_t lastSubmitClient;
    uint32_t lastSubmitFence;
    uint32_t perfCtxResets;
    struct StampMeta {
        uint32_t fence;
        uint32_t submitPid;  // Submitting client PID (repacked into exact 24 B, +0 B __DATA)
        uint64_t submitNs;
        uint16_t flags;      // bit0=isComp, bit1=retired
        uint16_t submitOpp;  // Latched submit-time dcvsOpp
        uint32_t clientId;   // Submitting ownerClientId
    } stampMeta[64];
    static_assert(sizeof(StampMeta) == 24u, "Keep StampMeta 24 B (+0 B __DATA)");
    uint32_t xrayBbSub;
    uint64_t xrayBbGpuUs;
    uint32_t xrayBbGpuMaxUs;
    uint64_t xrayBbTotUs;
    uint32_t xrayBbTotMaxUs;
    uint32_t xrayBgSub;
    uint64_t xrayBgGpuUs;
    uint32_t xrayBgGpuMaxUs;
    uint64_t xrayBgTotUs;
    uint32_t xrayBgTotMaxUs;
    uint32_t xrayStampValid;
    // Touch DCVS boost + windowed high-load telemetry
    uint32_t dcvsTouchBoosts;
    uint32_t wBbN, wBbSlow8, wBbSlow16, wBbMaxUs, wBbMaxOpp;
    uint64_t wBbUs;
    uint32_t wBgN, wBgMaxUs;
    uint64_t wBgUs;
    uint32_t wBbLockMaxUs, wBbLockSlow;
    uint32_t wTlbi, wTlbiMaxUs;
    uint64_t wTlbiNs;
    uint32_t mvUs, mvFlips, mvHitch50, mvHitch100, mvMaxGapMs;
    // LLCC MAIR 0xF4 toggle + Gen8.6.0 hardware perf counters + IB/dword tracking
    bool mairLlccPool;
    bool llccImports;
    uint64_t dpuScanPa0[8];
    uint32_t dpuScanPa0Count;
    bool asyncFree;
    A825GraveEntry *grave;
    uint32_t graveCount;
    uint32_t graveTokenSeq;  // Reuses alignment pad before graveBytes (+0 B __DATA)
    uint32_t sessionGen;     // Monotonic GPU start generation (guards deferred BO commits)
    uint64_t graveBytes;
    uint32_t wGraveDef, wGraveReap, wGraveOvlp, wGraveForce;
    bool hwCtrReady;
    uint64_t prevGbif[6];
    uint64_t prevCpCyc, prevRbbmCyc;
    uint64_t prevUcheBusy, prevUcheArb, prevUcheTpRd;
    uint64_t prevTpBusy, prevSpBusy, prevSpAlu, prevSpStallTp, prevRbBusy;
    uint32_t wBbIbs;
    uint64_t wBbDwords;
    // Multi-client fast-sub + direct GPU->Display fence signal + off-hot-path graveyard reap + compact BO handles
    uint32_t fastSubMode;
    uint32_t perfDispKicks;
    uint32_t perfCtxResetSkipNop;
    uint32_t perfCtxResetSkipWait;
    uint32_t perfGraveIrqReap;
    uint32_t boSlotCursor;
    // Per-client PID ownership for Same-PID Pool Zero-Skip + eager graveyard reap + per-client pool/import accounting
    uint32_t clientOwnerPid[kV8MaxClients + 1u];
    char clientProcName[kV8MaxClients + 1u][16];
    uint32_t clientPoolCount[kV8MaxClients + 1u];
    uint64_t clientPoolBytes[kV8MaxClients + 1u];
    uint32_t clientImpCount[kV8MaxClients + 1u];
    uint64_t clientImpBytes[kV8MaxClients + 1u];
    uint32_t perfGraveEagerReap;
    uint32_t perfPoolFbLog;
    A825OverflowSlot ovf[kA825MaxOverflow];
    uint32_t ovfCount;
    uint64_t ovfBytes;
    uint32_t perfOvfHits;
    uint64_t perfOvfHitKiB;
    // Zero-ghosting background scrubber + overflow clean accounting + Dynamic EPSS + Cool DCVS + RO TSENS
    IOLock *scrubberLock;
    volatile uint32_t scrubberRunning;
    volatile uint32_t scrubberStop;
    uint32_t perfOvfCleanHits;
    uint32_t perfOvfSyncZero;
    uint32_t perfOvfBgZero;
    uint32_t recentBbGpuMaxUs;
    uint32_t idleOppFloor;
    uint32_t idleBwFloor;
    uint32_t epssMode;
    A825EpssDomain epss[4];
    uint32_t cpuTier;
    uint32_t epssSwitches;
    uint64_t cpuTurboUntilNs;
    uint32_t bootTurboActive;
    uint32_t dcvsWakePending;
    uint32_t compInFlightFence;
    uint32_t compInFlightSampledFence;
    uint64_t compInFlightStartNs;
    A825TsensCtl tsens[3];
    bool tsensReady;
    bool tsensValid;
    uint8_t compHeavyHint;       // Packed into existing 2-byte padding before tsensCpuDeciC (+0 B __DATA)
    uint8_t epssBootLiftActive;  // Packed into final 1-byte pad before tsensCpuDeciC (+0 B __DATA)
    int32_t tsensCpuDeciC;
    int32_t tsensGpuDeciC;
    int32_t tsensMaxDeciC;
    int32_t tsensPeakDeciC;
    uint32_t thermalCapped;
    // Live-BO overlap table, submit diagnostics, bounded GX/CP recovery
    A825MappedRange *mappedRanges;
    uint32_t mappedCount;
    uint64_t lastSubmitIb0Iova;
    uint32_t lastSubmitIb0Dwords;
    uint32_t lastSubmitIbCount;
    uint32_t guardRejects;
    uint32_t recoverCount;
    bool recovering;
    uint8_t camPaceEnabled;      // packed in pad after recovering (tb376fc-gpu-cam-pace=0 kill-switch, default 1)
    volatile uint8_t dcvsRunning; // packed in existing pad before lastBgSubmitNs (+0 B __DATA)
    uint32_t recentGpuSumUs;     // Rolling retired GPU exec sum for 120 Hz DCVS window (packed into pad, +0 B __DATA)
    uint64_t lastBgSubmitNs;     // monotonic ns of last non-compositor GPU client submit (atomic relaxed)
    // Standby Tier-2C + GMU GX IFPC + OOB_GPU + Mode 2A BW=0 + Mode 2B CX Slumber
    Tb376fcA825IfpcState ifpc;
    int (*gmuPrepSlumberFn)(uint32_t bwIdx, uint32_t perfLvl, uint32_t *outFwErr);
    bool (*gmuCxClksGdscOffFn)(uint32_t *outCxGdsc, uint32_t *outHwCtrl);
    int (*gmuWarmRebootFn)(void);
    // Heap-allocated SW priority scheduler runtime (+8 B __DATA) & IRQ delay timestamp (+8 B __DATA)
    struct A825SchedRuntime *sched;
    volatile uint64_t lastFenceIrqTicks;
};

extern A825CoreState gA825;

static inline uint32_t a825Rd32(uintptr_t base, uint64_t off) {
    const uint32_t v = *reinterpret_cast<volatile uint32_t *>(base + static_cast<uintptr_t>(off));
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}

static inline void a825Wr32(uintptr_t base, uint64_t off, uint32_t val) {
    *reinterpret_cast<volatile uint32_t *>(base + static_cast<uintptr_t>(off)) = val;
    __asm__ volatile("dsb st" ::: "memory");
}

static inline uint32_t a825GpuRd(uintptr_t gpuBase, uint32_t regIdx) {
    return a825Rd32(gpuBase, static_cast<uint64_t>(regIdx) << 2);
}

static inline void a825GpuWr(uintptr_t gpuBase, uint32_t regIdx, uint32_t val) {
    a825Wr32(gpuBase, static_cast<uint64_t>(regIdx) << 2, val);
}

static inline void a825DcacheCleanInv(const void *addr, size_t len) {
    uintptr_t p = reinterpret_cast<uintptr_t>(addr) & ~UINT64_C(63);
    const uintptr_t end = reinterpret_cast<uintptr_t>(addr) + len;
    __asm__ volatile("dsb ish" ::: "memory");
    for (; p < end; p += 64u) {
        __asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

static inline uint32_t a825Pm4Type7(uint8_t opcode, uint16_t count) {
    return tb376fcA825Pkt7Hdr(opcode, count);
}

static inline uint64_t a825RdCntvctEl0(void) {
    uint64_t v = 0ull;
    __asm__ volatile("isb\n\tmrs %0, cntvct_el0" : "=r"(v));
    return v;
}

struct A825GmuHfiDiag {
    int64_t scmRc;
    int rcPerf;
    int rcBw;
    int rcFw;
    int rcVote;
    int rcStart;
    bool oobOk;
    uint32_t fwErr;
    uint32_t pwrClkPre;
    uint32_t pwrClkPost;
};

int64_t a825SmcInvokeRaw(
    void *cookie,
    uint64_t x0, uint64_t x1, uint64_t x2, uint64_t x3, uint64_t x4, uint64_t x5, uint64_t x6,
    uint64_t *outRes1, uint64_t *outRes2, uint64_t *outX6);
void a825SmcDelayUs(void *cookie, uint32_t delayUs);
int64_t a825ScmGpuInitRegs(uint32_t reqMask);
void a825HfiInitTable(volatile uint32_t *hfiW, uint32_t kHfi);
bool a825RunGmuHfiBringup(A825GmuHfiDiag *diag);
int a825GmuVotePerfBw(uint32_t oppIdx, uint32_t bwIdx, uint32_t *outFwErr);
uint32_t a825RefreshObservedFence(void);

bool a825AllocDma(size_t bytes, A825DmaBuf *out);
void a825FreeDma(A825DmaBuf *b);
bool a825PtMapRange4k(uint32_t l0Idx, uint64_t iova, uint64_t phys, size_t bytes, uint32_t attrIdx, uint32_t permMode);
void a825PtUnmapRange4k(uint32_t l0Idx, uint64_t iova, size_t bytes);
void a825SmmuTlbSyncCb0(void);
int a825CoreStartLocked(void);
int a825CoreStopLocked(void);
int a825RecoverGxLocked(void);

int a825LoadZapAndExitSecureLocked(void);
IOReturn a825ScanoutHandoffCall(uint32_t op, task_t task, const void *in, size_t inSize, void *out, size_t outSize);
IOMemoryDescriptor *a825ScanoutHandoffMemory(void);

int a825BoAllocForClient(uint64_t bytes, uint32_t alignLog2, uint32_t ownerClientId, uint64_t *outHandle, void **outVirt);
int a825BoImportForClient(void *task, uint64_t address, uint64_t bytes, uint32_t ownerClientId, uint64_t *outHandle, uint32_t *outSpanCount);
int a825BoMapForClientEx(uint64_t handle, uint32_t ownerClientId, uint64_t iova, uint32_t permissions, uint32_t writeback, uint32_t shareability, uint32_t mapFlags);
int a825BoMapForClient(uint64_t handle, uint32_t ownerClientId, uint64_t iova, uint32_t permissions, uint32_t writeback);
bool a825QueryPoolPressure(void);
int a825BoDetachForClientEx(uint64_t handle, uint32_t ownerClientId, IOMemoryDescriptor **outDesc, A825BoDeferred *outDef);
void a825BoCommitDeferred(IOMemoryDescriptor *d, const A825BoDeferred *def);
int a825BoDetachForClient(uint64_t handle, uint32_t ownerClientId, IOMemoryDescriptor **outDesc);
bool a825BoDetachNextForClient(uint32_t ownerClientId, IOMemoryDescriptor **outDesc);
void a825OverflowDrainForClient(uint32_t ownerClientId);
void a825OverflowPrewarmForClient(uint32_t ownerClientId);
bool a825ZeroDescWc(IOMemoryDescriptor *desc, uint64_t bytes);
bool a825ScrubNextOverflowSlot(void);
void a825WakeScrubber(void);
void a825StopScrubber(void);
void a825WakeDcvs(void);
void a825WakeWatch(void);
bool a825HasActiveTouchHint(void);
void a825InitCpuEpssDynamic(void);
void a825ApplyCpuEpssTier(uint32_t tier);
void a825InitTsensRo(void);
bool a825SampleTsensRo(int32_t *outCpuDeciC, int32_t *outGpuDeciC, int32_t *outMaxDeciC);
void a825TeardownEpssAndTsens(void);
int a825BoQueryForClient(uint64_t handle, uint32_t ownerClientId, void **outDesc, void **outVirt, uint64_t *outBytes, uint64_t *outIova, uint32_t *outToken);
int a825BoFindByTokenForClient(uint32_t token, uint32_t ownerClientId, void **outDesc, uint64_t *outBytes);
int a825BoRetainByTokenForClient(uint32_t token, uint32_t ownerClientId, IOMemoryDescriptor **outDesc, uint64_t *outBytes);
IOMemoryDescriptor *a825CreatePoolViewDesc(NativeAdrenoPoolGrant *grant);
int a825BoSetMetaForClient(uint64_t handle, uint32_t ownerClientId, const void *data, uint32_t bytes);
int a825BoGetMetaForClient(uint64_t handle, uint32_t ownerClientId, void *outData, uint32_t cap, uint32_t *outBytes);
int a825SubmitIb1ForClient(uint32_t ownerClientId, const Tb376fcA825IbDesc *ibs, uint32_t count, uint32_t *outFence);
int a825SubmitIb1ForClientEx(
    uint32_t ownerClientId,
    uint64_t queueId,
    int32_t gpuRole,
    const Tb376fcA825IbDesc *ibs,
    uint32_t count,
    uint32_t *outFence);
void a825SchedInitMode(uint32_t mode);
void a825SchedNotifyFence(uint32_t observedFence);
void a825SchedResetAndWakeAll(uint32_t observedFence);
void a825SchedSetClientPriority(uint32_t clientId, uint32_t prioFg, uint32_t prioBg);
void a825SchedClearClient(uint32_t clientId);
void a825SchedBoostForFenceWait(uint32_t callerClientId, int32_t callerGpuRole, uint32_t waitFence);
void a825TryRetireStampsFromIrq(uint32_t obsFence);

extern "C" {
extern uint32_t tb376fcPerfTraceEnabled(void);
extern uint32_t tb376fcPerfTraceKmdStatus(void);
extern void tb376fcPerfTraceRecord(
    uint16_t type,
    uint32_t pid,
    uint16_t cpuFlags,
    uint32_t arg0,
    uint32_t arg1,
    uint64_t aux);
extern void tb376fcPerfTraceRecordAt(
    uint64_t tsTicks,
    uint16_t type,
    uint32_t pid,
    uint16_t cpuFlags,
    uint32_t arg0,
    uint32_t arg1,
    uint64_t aux);
extern void tb376fc_a825_mark_dpu_scanout_pa(uint64_t pa0);
extern bool tb376fc_a825_mark_dpu_scanout_llcc_pa(uint64_t pa0);
extern void tb376fc_a825_set_dpu_latch_pending(bool pending, uint64_t shownPa0);
}
void a825DpuLatchGuardInit(uint32_t mode);
void a825DpuLatchGuardWakeAll(void);
void a825BoReleaseAllForClient(uint32_t ownerClientId);
void a825ReapGraveyard(bool forceAll);
void a825PublishClientImports(uint32_t ownerClientId);
void a825AcquireClientImports(uint32_t ownerClientId);
int a825CleanImportRangeForClient(
    void *task,
    uint32_t ownerClientId,
    uint64_t addr,
    uint64_t bytes,
    uint32_t flags,
    uint64_t *outCleanedBytes,
    uint32_t *outResultFlags);

extern "C" int tb376fc_a825_bo_import(void *task, uint64_t address, uint64_t bytes, uint64_t *outHandle, uint32_t *outSpanCount);

// ============================================================================
// Standby Tier-2C: Static-Inline Kernel IFPC/OOB/Slumber Wrappers
// (Zero extra exported symbols -> 100% exact symbol parity with KMD!)
// ============================================================================
static inline uint32_t a825IfpcCbReadReg(void *, uint32_t reg) {
    return a825GpuRd(gA825.gpuSubsys.virt, reg);
}

static inline void a825IfpcCbWriteReg(void *, uint32_t reg, uint32_t val) {
    a825GpuWr(gA825.gpuSubsys.virt, reg, val);
}

static inline void a825IfpcCbDelayUs(void *, uint32_t us) {
    if (us >= 1000u) {
        IOSleep(us / 1000u);
    } else if (us > 0u) {
        IODelay(us);
    }
}

static inline int a825IfpcCbHfiVote(void *, uint32_t oppIdx, uint32_t bwIdx, uint32_t *outFwErr) {
    return a825GmuVotePerfBw(oppIdx, bwIdx, outFwErr);
}

static inline void a825IfpcCbSetOobHeld(void *, bool held) {
    __atomic_store_n(&gA825.oobHeld, held, __ATOMIC_RELEASE);
    __asm__ volatile("dsb sy" ::: "memory");
}

static inline int a825IfpcCbHfiPrepSlumber(void *, uint32_t bwIdx, uint32_t perfLvl, uint32_t *outFwErr) {
    return gA825.gmuPrepSlumberFn ? gA825.gmuPrepSlumberFn(bwIdx, perfLvl, outFwErr) : -10;
}

static inline bool a825IfpcCbCxClksGdscOff(void *, uint32_t *outCxGdsc, uint32_t *outHwCtrl) {
    return gA825.gmuCxClksGdscOffFn ? gA825.gmuCxClksGdscOffFn(outCxGdsc, outHwCtrl) : false;
}

static inline int a825IfpcCbWarmRebootGmu(void *) {
    return gA825.gmuWarmRebootFn ? gA825.gmuWarmRebootFn() : -10;
}

// Bounded Mode 2B (tb376fc-gpu-ifpc=3) first-attempt checkpoint logger (<= 64 B + 15 ms USB flush).
// Wired ONLY in Mode 3 while bit 14 (enter) / bit 15 (wake) is clear; steady-state S2Idle has 0 spam.
static inline void a825IfpcCbCxCheckpoint(void *, uint32_t step, uint32_t a, uint32_t b) {
    IOLog("[tb376fc-gpu-ifpc] cx_st=%u a=0x%x b=0x%x\n", step, a, b);
    IOSleep(15);
}

static inline void a825IfpcMakeOps(Tb376fcA825IfpcHwOps *ops) {
    ops->ctx = nullptr;
    ops->readReg = a825IfpcCbReadReg;
    ops->writeReg = a825IfpcCbWriteReg;
    ops->delayUs = a825IfpcCbDelayUs;
    ops->hfiVotePerfBw = a825IfpcCbHfiVote;
    ops->setOobHeldAtomic = a825IfpcCbSetOobHeld;
    ops->hfiPrepareSlumber = gA825.gmuPrepSlumberFn ? a825IfpcCbHfiPrepSlumber : nullptr;
    ops->cxClksGdscOff = gA825.gmuCxClksGdscOffFn ? a825IfpcCbCxClksGdscOff : nullptr;
    ops->warmRebootGmu = gA825.gmuWarmRebootFn ? a825IfpcCbWarmRebootGmu : nullptr;
    ops->cxCheckpoint = (gA825.ifpc.mode >= kA825IfpcModeCxSlumber &&
                         (gA825.ifpc.lastLogMask & (UINT32_C(1) << 14)) == 0u)
                        ? a825IfpcCbCxCheckpoint : nullptr;
}

// MUST be called with gA825.lock held BEFORE any GX MMIO touch or command submission!
static inline int a825EnsureGpuAwakeLocked(void) {
    if (__builtin_expect(gA825.oobHeld && !gA825.ifpc.slumberActive && !gA825.ifpc.cxCollapsed, 1)) {
        return 0;
    }
    if (!gA825.started || !gA825.gxOn || !gA825.gpuSubsys.virt) {
        return -1;
    }
    gA825.ifpc.oobHeld = gA825.oobHeld ? 1u : 0u;
    Tb376fcA825IfpcHwOps ops;
    a825IfpcMakeOps(&ops);
    uint32_t restOpp = 0u, restBw = 0u;
    const uint8_t wasSlumber = gA825.ifpc.slumberActive;
    const uint8_t wasCx = gA825.ifpc.cxCollapsed;
    const int rc = tb376fcA825IfpcEnsureAwake(&gA825.ifpc, &ops, gA825.irqAttached, &restOpp, &restBw);
    if (wasCx) {
        gA825.ifpc.lastLogMask |= (UINT32_C(1) << 15);
    }
    if (rc == 0) {
        if ((wasSlumber || wasCx) && restOpp >= 1u && restBw >= 1u) {
            __atomic_store_n(&gA825.dcvsOpp, restOpp, __ATOMIC_RELEASE);
            __atomic_store_n(&gA825.dcvsBw, restBw, __ATOMIC_RELEASE);
        }
        if (gA825.ifpc.sleepEnterNs != 0ull) {
            const uint64_t nowTk = a825RdCntvctEl0();
            if (nowTk > gA825.ifpc.sleepEnterNs) {
                gA825.ifpc.totalSleepMs += (nowTk - gA825.ifpc.sleepEnterNs) / 19200ull;
            }
            gA825.ifpc.sleepEnterNs = 0ull;
        }
        if (wasCx && (gA825.ifpc.lastLogMask & 16u) == 0u) {
            gA825.ifpc.lastLogMask |= 16u;
            IOLog("[tb376fc-gpu-ifpc] cx_wake ok cnt=%u opp=%u bw=%u f=%u/%u pt=%u fl=0x%x\n",
                  gA825.ifpc.cxWakeCount, restOpp, restBw,
                  gA825.observedFence, (gA825.nextFence > 1u) ? (gA825.nextFence - 1u) : 0u,
                  gA825.ptPool.usedPages, gA825.ifpc.mode2bFlags);
            IOSleep(75);
        }
    } else if ((gA825.ifpc.lastLogMask & 1u) == 0u) {
        gA825.ifpc.lastLogMask |= 1u;
        const uint32_t pwr = gA825.ifpc.cxCollapsed
            ? a825Rd32(gA825.gpuSubsys.virt, kA825GpuccCxGdscHwCtrlOff)
            : a825GpuRd(gA825.gpuSubsys.virt, kA825RegGmuSptpracPwrClkStatus);
        IOLog("[tb376fc-gpu-ifpc] wake FAILED rc=%d st=%u a=0x%x fails=%u oob=%u cx=%u pwr=0x%x\n",
              rc, gA825.ifpc.cxLastFailStep, gA825.ifpc.cxFailA, gA825.ifpc.oobWakeFails,
              gA825.oobHeld ? 1u : 0u, gA825.ifpc.cxCollapsed, pwr);
    }
    return rc;
}

// MUST be called with gA825.lock held from a825DcvsEntry when GPU appears idle/asleep!
static inline Tb376fcA825IfpcIdleRc a825TryEnterGpuIdleLocked(bool isAsleep, uint32_t idleMs) {
    if (!gA825.started || !gA825.gxOn || !gA825.gpuSubsys.virt || gA825.ifpc.mode < kA825IfpcModeGxOob) {
        return kA825IfpcIdleNoopDisabled;
    }
    const uint32_t obsF = a825RefreshObservedFence();
    const uint32_t lastF = (gA825.nextFence > 1u) ? (gA825.nextFence - 1u) : 0u;
    const uint32_t unretired = tb376fcA825FenceUnretired(obsF, lastF);
    const uint32_t inFlight = __atomic_load_n(&gA825.ifpc.inFlightSubmitOps, __ATOMIC_ACQUIRE);
    const uint32_t activeSubmits = unretired + inFlight;
    const uint32_t wptr = gA825.rbWptr & kA825RbMask;
    uint32_t rptr = wptr;
    uint32_t bvRptr = wptr;
    gA825.ifpc.oobHeld = gA825.oobHeld ? 1u : 0u;
    if (gA825.oobHeld && !gA825.ifpc.cxCollapsed) {
        rptr = a825GpuRd(gA825.gpuSubsys.virt, 0x00806u) & kA825RbMask;
        bvRptr = a825GpuRd(gA825.gpuSubsys.virt, 0x0080au) & kA825RbMask;
    }
    Tb376fcA825IfpcHwOps ops;
    a825IfpcMakeOps(&ops);
    const uint32_t curOpp = __atomic_load_n(&gA825.dcvsOpp, __ATOMIC_RELAXED);
    const uint32_t curBw = __atomic_load_n(&gA825.dcvsBw, __ATOMIC_RELAXED);
    uint32_t votedOpp = curOpp;
    uint32_t votedBw = curBw;
    if (gA825.ifpc.mode >= kA825IfpcModeCxSlumber && isAsleep && gA825.oobHeld &&
        !gA825.ifpc.cxCollapsed && !gA825.ifpc.slumberBlocked && !gA825.recovering &&
        activeSubmits == 0u && rptr == wptr && bvRptr == wptr &&
        idleMs >= kA825IfpcIdleGraceSleepMs && (gA825.ifpc.lastLogMask & (UINT32_C(1) << 13)) == 0u) {
        gA825.ifpc.lastLogMask |= (UINT32_C(1) << 13);
        IOLog("[tb376fc-gpu-ifpc] cx_slumber try pwr=0x%x st=0x%x busy=0x%x hyst=0x%x gx=0x%x fl=0x%x\n",
              a825GpuRd(gA825.gpuSubsys.virt, kA825RegGmuRpmhPowerState),
              a825GpuRd(gA825.gpuSubsys.virt, kA825RegGmuSptpracPwrClkStatus),
              a825GpuRd(gA825.gpuSubsys.virt, kA825RegGmuAoCm3Status),
              a825GpuRd(gA825.gpuSubsys.virt, kA825RegGmuPwrColInterFrameHyst),
              a825Rd32(gA825.gpuSubsys.virt, kA825GxClkctlGdscOff),
              gA825.ifpc.mode2bFlags);
    }
    uint32_t cxGdscSnap = 0u, hwCtrlSnap = 0u;
    const Tb376fcA825IfpcIdleRc rc = tb376fcA825IfpcTryEnterIdle(
        &gA825.ifpc, &ops, activeSubmits, rptr, bvRptr, wptr, gA825.recovering,
        isAsleep, idleMs, curOpp, curBw,
        gA825.idleOppFloor ? gA825.idleOppFloor : 1u,
        gA825.idleBwFloor ? gA825.idleBwFloor : 3u,
        &votedOpp, &votedBw, &cxGdscSnap, &hwCtrlSnap);
    if (rc == kA825IfpcIdleEnteredOobRelease || rc == kA825IfpcIdleEnteredSlumber ||
        rc == kA825IfpcIdleEnteredCxSlumber || rc == kA825IfpcIdleEnteredCxSuspendFallback) {
        if (gA825.ifpc.mode >= kA825IfpcModeCxSlumber && isAsleep) {
            gA825.ifpc.lastLogMask |= (UINT32_C(1) << 14);
        }
        if (gA825.ifpc.sleepEnterNs == 0ull) {
            gA825.ifpc.sleepEnterNs = a825RdCntvctEl0();
        }
        if (rc == kA825IfpcIdleEnteredCxSlumber || rc == kA825IfpcIdleEnteredCxSuspendFallback) {
            if ((gA825.ifpc.lastLogMask & 8u) == 0u) {
                gA825.ifpc.lastLogMask |= 8u;
                IOLog("[tb376fc-gpu-ifpc] cx_slumber enter cln=%u off=%u st=%u cnt=%u fb=%u cx=0x%x hw=0x%x fl=0x%x\n",
                      (rc == kA825IfpcIdleEnteredCxSlumber) ? 1u : 0u,
                      gA825.ifpc.cxGdscOffConfirmed, gA825.ifpc.cxLastFailStep,
                      gA825.ifpc.cxEnterCount, gA825.ifpc.cxSuspendFallbackCount,
                      cxGdscSnap, hwCtrlSnap, gA825.ifpc.mode2bFlags);
            }
        } else if (rc == kA825IfpcIdleEnteredSlumber) {
            __atomic_store_n(&gA825.dcvsOpp, votedOpp, __ATOMIC_RELEASE);
            __atomic_store_n(&gA825.dcvsBw, votedBw, __ATOMIC_RELEASE);
            if ((gA825.ifpc.lastLogMask & 2u) == 0u) {
                gA825.ifpc.lastLogMask |= 2u;
                IOLog("[tb376fc-gpu-ifpc] slumber enter opp=%u bw=%u opp0=%u bw0=%u fb=%u rel=%u\n",
                      votedOpp, votedBw, gA825.ifpc.slumberOppZeroOk, gA825.ifpc.slumberBwZeroOk,
                      gA825.ifpc.slumberFallbackCount, gA825.ifpc.oobReleaseCount);
            }
        } else if ((gA825.ifpc.lastLogMask & 4u) == 0u) {
            gA825.ifpc.lastLogMask |= 4u;
            IOLog("[tb376fc-gpu-ifpc] oob_release mode=%u asleep=%u idle=%ums rel=%u\n",
                  gA825.ifpc.mode, isAsleep ? 1u : 0u, idleMs, gA825.ifpc.oobReleaseCount);
        }
        if (gA825.ifpc.cxLastFailStep != 0u &&
            (rc == kA825IfpcIdleEnteredOobRelease || rc == kA825IfpcIdleEnteredCxSuspendFallback)) {
            const uint32_t fbBit = UINT32_C(1) << (5u + (gA825.ifpc.cxLastFailStep & 7u));
            if ((gA825.ifpc.lastLogMask & fbBit) == 0u) {
                gA825.ifpc.lastLogMask |= fbBit;
                IOLog("[tb376fc-gpu-ifpc] cx_slumber_fb step=%u a=0x%x b=0x%x c=0x%x d=0x%x\n",
                      gA825.ifpc.cxLastFailStep, gA825.ifpc.cxFailA, gA825.ifpc.cxFailB,
                      gA825.ifpc.cxFailC, gA825.ifpc.cxFailD);
            }
        }
    }
    return rc;
}

// Area 2B: Bounded idle-TTL (>=30s), pool-healthy (free>=512MiB -> <=1 slot / <=80MiB),
// and S2Idle standby trim of parked (free, unmapped) gA825.ovf[] buffers.
// Static-inline -> 0 extra exported symbols (exact symbol parity) and +0 B __DATA!
// Locking discipline matches a825OverflowDrainForClient 100%:
//   - Detach non-scrubbing descriptors (or orphan in-flight scrubbing slots) under gA825.lock
//   - Call complete() + release() strictly OUTSIDE gA825.lock!
static inline uint32_t a825OverflowTrim(
    uint64_t nowNs,
    bool standbyDrain,
    uint64_t *outFreedBytes = nullptr,
    uint32_t *outOrphaned = nullptr) {
    if (outFreedBytes) *outFreedBytes = 0ull;
    if (outOrphaned) *outOrphaned = 0u;
    if (!gA825.lock || __atomic_load_n(&gA825.ovfCount, __ATOMIC_RELAXED) == 0u) {
        return 0u;
    }

    IOMemoryDescriptor *toFree[kA825MaxOverflow] A825_UNINIT;
    Tb376fcA825OvfSlotView views[kA825MaxOverflow] A825_UNINIT;
    uint32_t nFree = 0u;
    uint32_t nOrphan = 0u;
    uint64_t freedBytes = 0ull;
    const uint32_t poolFreeKiB = gA825.poolEnabled
        ? __atomic_load_n(&native_adreno_pool_state[2], __ATOMIC_RELAXED)
        : 0u;

    IOLockLock(gA825.lock);
    if (gA825.ovfCount > 0u) {
        for (uint32_t oi = 0u; oi < kA825MaxOverflow; ++oi) {
            const A825OverflowSlot &os = gA825.ovf[oi];
            views[oi].bytes     = static_cast<uint64_t>(os.bytes);
            views[oi].parkedNs  = os.parkedNs;
            views[oi].occupied  = (os.desc != nullptr);
            views[oi].clean     = os.clean;
            views[oi].scrubbing = os.scrubbing;
            views[oi].orphan    = os.orphan;
        }
        const uint32_t mask = tb376fcA825SelectOverflowTrimMask(
            views, kA825MaxOverflow, nowNs, poolFreeKiB, standbyDrain);
        if (mask != 0u) {
            for (uint32_t oi = 0u; oi < kA825MaxOverflow; ++oi) {
                if ((mask & (UINT32_C(1) << oi)) == 0u) continue;
                A825OverflowSlot &os = gA825.ovf[oi];
                if (!os.desc || os.orphan) continue;
                if (os.scrubbing) {
                    os.orphan = true;
                    os.ownerClientId = 0u;
                    os.ownerPid = 0u;
                    nOrphan++;
                } else {
                    const uint64_t sb = static_cast<uint64_t>(os.bytes);
                    toFree[nFree++] = os.desc;
                    freedBytes += sb;
                    if (gA825.ovfCount > 0u) gA825.ovfCount--;
                    if (gA825.ovfBytes >= sb) gA825.ovfBytes -= sb;
                    else gA825.ovfBytes = 0ull;
                    tb376fcA825ZeroBytes(&os, sizeof(os));
                }
            }
        }
    }
    IOLockUnlock(gA825.lock);

    for (uint32_t i = 0u; i < nFree; ++i) {
        if (toFree[i]) {
            (void)toFree[i]->complete();
            toFree[i]->release();
        }
    }
    if (outFreedBytes) *outFreedBytes = freedBytes;
    if (outOrphaned) *outOrphaned = nOrphan;
    return nFree;
}

#endif  // !TB376FC_A825_HOST_TEST

#endif  // TB376FC_ADRENO825_V8_INTERNAL_H
