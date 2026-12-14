// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, SM8735P, iPadOS 27.0.1 / 24A446)
// Native CMIOExtension Daemon (`Tb376fcCameraExtension`)
//
// Exposes two native virtual external cameras via CoreMediaIO.framework:
//   - Front Camera: GC08A8 (1632x1224 @ 30fps, 1280x720 @ 30fps, '420v'/'420f' NV12)
//   - Rear Camera:  OV13B10 (1920x1080 @ 30fps, 1440x1080 @ 30fps, '420v'/'420f' NV12)
//
// Power & Safety Invariants:
//   - Connects to Tb376fcCameraService ONLY during active startStream.
//   - Unconditionally calls Close/PowerOff on stopStream, client disconnect,
//     error, SIGTERM/SIGINT, and atexit -> 0 mW hardware power when unused.
//   - Supports Adreno 825 Metal2VK compute ISP with audited ARM64 NEON fallback.
//   - Supports synthetic RAW10 test-pattern mode and CLI --selftest / --probe-cmio.
#import <Foundation/Foundation.h>
#import <CoreFoundation/CoreFoundation.h>
#import <CoreMedia/CoreMedia.h>
#import <CoreVideo/CoreVideo.h>
#import <IOSurface/IOSurfaceRef.h>
#include <dispatch/dispatch.h>
#include <dlfcn.h>
#include <errno.h>
#include <objc/message.h>
#include <os/log.h>
#include <pthread.h>
#include <signal.h>
#include <stdarg.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <vector>

#import "Tb376fcCMIOExtensionShim.h"
#include "Tb376fcCameraIpc.h"
#include "Tb376fcCameraIpcClient.h"
#include "Tb376fcCameraIsp.h"
#include "Tb376fcCameraMetalIsp.h"
#include "Tb376fcCameraDiagCore.h"

extern "C" id os_transaction_create(const char *description) NS_RETURNS_RETAINED;

namespace {

static os_log_t cam_log() {
    static os_log_t log = nullptr;
    static dispatch_once_t once;
    dispatch_once(&once, ^{
        log = os_log_create("com.apple.cmio.uvcassistantextension", "daemon");
    });
    return log;
}

static uint64_t monotonic_time_ns() {
    return clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
}

struct StreamFormatSpec {
    uint32_t out_width;
    uint32_t out_height;
    uint32_t fps;
    Tb376fcCamIpcModeId mode_id;
    OSType pixel_format;
};

static const StreamFormatSpec kFrontFormats[] = {
    { TB376FC_CAM_IPC_FRONT_OUT_W, TB376FC_CAM_IPC_FRONT_OUT_H, 30u, TB376FC_CAM_MODE_FULL_4X3, kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange },
    { TB376FC_CAM_IPC_FRONT_OUT_W, TB376FC_CAM_IPC_FRONT_OUT_H, 30u, TB376FC_CAM_MODE_FULL_4X3, kCVPixelFormatType_420YpCbCr8BiPlanarFullRange },
    { 1280u, 720u, 30u, TB376FC_CAM_MODE_FULL_4X3, kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange },
    { 1280u, 720u, 30u, TB376FC_CAM_MODE_FULL_4X3, kCVPixelFormatType_420YpCbCr8BiPlanarFullRange },
};

static const StreamFormatSpec kRearFormats[] = {
    { TB376FC_CAM_IPC_REAR_16X9_OUT_W, TB376FC_CAM_IPC_REAR_16X9_OUT_H, 30u, TB376FC_CAM_MODE_CROP_16X9, kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange },
    { TB376FC_CAM_IPC_REAR_16X9_OUT_W, TB376FC_CAM_IPC_REAR_16X9_OUT_H, 30u, TB376FC_CAM_MODE_CROP_16X9, kCVPixelFormatType_420YpCbCr8BiPlanarFullRange },
    { TB376FC_CAM_EXT_REAR_4X3_OUT_W,  TB376FC_CAM_EXT_REAR_4X3_OUT_H,  30u, TB376FC_CAM_MODE_FULL_4X3,  kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange },
    { TB376FC_CAM_EXT_REAR_4X3_OUT_W,  TB376FC_CAM_EXT_REAR_4X3_OUT_H,  30u, TB376FC_CAM_MODE_FULL_4X3,  kCVPixelFormatType_420YpCbCr8BiPlanarFullRange },
    { 1280u, 720u, 30u, TB376FC_CAM_MODE_CROP_16X9, kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange },
    { 1280u, 720u, 30u, TB376FC_CAM_MODE_CROP_16X9, kCVPixelFormatType_420YpCbCr8BiPlanarFullRange },
    { TB376FC_CAM_EXT_REAR_4K_OUT_W,   TB376FC_CAM_EXT_REAR_4K_OUT_H,   30u, TB376FC_CAM_MODE_CROP_16X9, kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange },
    { TB376FC_CAM_EXT_REAR_4K_OUT_W,   TB376FC_CAM_EXT_REAR_4K_OUT_H,   30u, TB376FC_CAM_MODE_CROP_16X9, kCVPixelFormatType_420YpCbCr8BiPlanarFullRange },
};
static constexpr NSUInteger kRearFormatsNo4KCount = 6u;

static CMVideoFormatDescriptionRef create_nv12_format_desc(uint32_t width, uint32_t height, OSType pixelFormat) {
    NSDictionary *ext = @{
        (id)kCVImageBufferColorPrimariesKey:          (id)kCVImageBufferColorPrimaries_ITU_R_709_2,
        (id)kCVImageBufferTransferFunctionKey:        (id)kCVImageBufferTransferFunction_ITU_R_709_2,
        (id)kCVImageBufferYCbCrMatrixKey:             (id)kCVImageBufferYCbCrMatrix_ITU_R_709_2,
        (id)kCVImageBufferChromaLocationTopFieldKey:  (id)kCVImageBufferChromaLocation_Left,
        (id)kCVImageBufferChromaLocationBottomFieldKey: (id)kCVImageBufferChromaLocation_Left,
        (id)kCVImageBufferFieldCountKey:              @1,
    };
    CMVideoFormatDescriptionRef desc = nullptr;
    OSStatus st = CMVideoFormatDescriptionCreate(
        kCFAllocatorDefault,
        pixelFormat,
        static_cast<int32_t>(width),
        static_cast<int32_t>(height),
        (__bridge CFDictionaryRef)ext,
        &desc);
    return (st == noErr) ? desc : nullptr;
}

static CVPixelBufferPoolRef create_nv12_iosurface_pool(uint32_t width,
                                                       uint32_t height,
                                                       OSType pixelFormat,
                                                       Tb376fcCamNv12PoolBudget *outBudget) {
    /* Resolution-aware bounded IOSurface pool:
     *   - <=1080p: 8..14 buffers, retain=4 (keeps UVCAssistant <= 69 MB with 10 free headroom).
     *   - 4K 3840x2160 (11.87 MiB/surface): 4..5 buffers, retain=2 (<= 59.3 MiB <= 64 MiB GPU/Jetsam cap). */
    Tb376fcCamNv12PoolBudget budget{};
    if (!tb376fc_cam_compute_nv12_pool_budget(width, height, &budget)) {
        return nullptr;
    }
    NSDictionary *poolAttrs = @{
        (id)kCVPixelBufferPoolMinimumBufferCountKey: @(budget.min_buffers),
    };
    NSDictionary *ioProps = @{
        @"IOSurfaceCoreAnimationCompatibility": @YES,
    };
    NSDictionary *pbAttrs = @{
        (id)kCVPixelBufferPixelFormatTypeKey:       @(pixelFormat),
        (id)kCVPixelBufferWidthKey:                 @(width),
        (id)kCVPixelBufferHeightKey:                @(height),
        (id)kCVPixelBufferBytesPerRowAlignmentKey:  @64,
        (id)kCVPixelBufferIOSurfacePropertiesKey:   ioProps,
        (id)kCVPixelBufferMetalCompatibilityKey:    @YES,
    };
    CVPixelBufferPoolRef pool = nullptr;
    CVReturn rc = CVPixelBufferPoolCreate(
        kCFAllocatorDefault,
        (__bridge CFDictionaryRef)poolAttrs,
        (__bridge CFDictionaryRef)pbAttrs,
        &pool);
    if (rc != kCVReturnSuccess || !pool) {
        return nullptr;
    }
    if (outBudget) {
        *outBudget = budget;
    }
    return pool;
}

static uint32_t parse_antibanding_hz_env() {
    const char *envHz = std::getenv("TB376FC_CAM_ANTIBANDING_HZ");
    if (!envHz) return 0u;
    if (std::strcmp(envHz, "50") == 0) return 50u;
    if (std::strcmp(envHz, "60") == 0) return 60u;
    return 0u;
}

static void configure_ae_for_slot(Tb376fcAeConfig *cfg, Tb376fcCamIpcSensorSlot slot, uint32_t lineTimeNs) {
    if (!cfg) return;
    const bool isRear = (slot == TB376FC_CAM_SLOT_REAR);
    tb376fc_ae_default_config(cfg, isRear ? 3176u : 2532u);
    cfg->max_gain_q8 = isRear ? 3968u : 4096u;
    const uint32_t hz = parse_antibanding_hz_env();
    if (hz != 0u) {
        const uint32_t lt = (lineTimeNs > 0u) ? lineTimeNs : (isRear ? 10469u : 13083u);
        cfg->flicker_period_lines = tb376fc_ae_flicker_period_lines(lt, hz);
    }
}

static void attach_bt709_to_pixel_buffer(CVPixelBufferRef pb) {
    CVBufferSetAttachment(pb, kCVImageBufferColorPrimariesKey,
                          kCVImageBufferColorPrimaries_ITU_R_709_2,
                          kCVAttachmentMode_ShouldPropagate);
    CVBufferSetAttachment(pb, kCVImageBufferTransferFunctionKey,
                          kCVImageBufferTransferFunction_ITU_R_709_2,
                          kCVAttachmentMode_ShouldPropagate);
    CVBufferSetAttachment(pb, kCVImageBufferYCbCrMatrixKey,
                          kCVImageBufferYCbCrMatrix_ITU_R_709_2,
                          kCVAttachmentMode_ShouldPropagate);
    CVBufferSetAttachment(pb, kCVImageBufferChromaLocationTopFieldKey,
                          kCVImageBufferChromaLocation_Left,
                          kCVAttachmentMode_ShouldPropagate);
    CVBufferSetAttachment(pb, kCVImageBufferChromaLocationBottomFieldKey,
                          kCVImageBufferChromaLocation_Left,
                          kCVAttachmentMode_ShouldPropagate);
    CVBufferSetAttachment(pb, kCVImageBufferFieldCountKey,
                          (__bridge CFTypeRef)@1,
                          kCVAttachmentMode_ShouldPropagate);
    /* Propagate BT.709 matrix directly on IOSurface so cross-process consumers & Metal see it */
    IOSurfaceRef surf = CVPixelBufferGetIOSurface(pb);
    if (surf) {
        IOSurfaceSetValue(surf, CFSTR("IOSurfaceYCbCrMatrix"), kCVImageBufferYCbCrMatrix_ITU_R_709_2);
    }
}

// Strict lock ordering (deadlock-free):
//   g_lifecycleMutex (outer, NEVER acquired by capture worker)
//     -> pthread_join(worker)
//     -> g_hwMutex (protects hardware IPC & g_liveHwStream)
//     -> _stateMutex (lightweight stream state)
static std::mutex g_lifecycleMutex;
static std::mutex g_hwMutex;
static std::atomic<bool> g_useIpcE2eLog{false};

// Emit a diagnostic [e2e] breadcrumb from UVCAssistant:
// Tries sysctlbyname("kern.tb376fc_e2e_log") first; if blocked by the builtin
// "UVCAssistant" Seatbelt profile (rc != 0 && rc != -ENOENT), falls back to
// strict 0 mW TB376FC_CAM_SEL_E2E_LOG (selector 6 on Tb376fcCameraUserClient).
// Silent no-op when tb376fc-e2e-probe=0.
static void uvc_e2e_emit_on_client_raw(Tb376fcCamIpcClient *client, bool also_stdout, const char *line) {
    if (!line || line[0] == '\0') return;
    if (!g_useIpcE2eLog.load()) {
        int rc = tb376fc_e2e_emit_line(line, also_stdout);
        if (rc == 0 || rc == -ENOENT) {
            return;
        }
        g_useIpcE2eLog.store(true);
        (void)tb376fc_cam_ipc_e2e_log_on_client(client, line);
        return;
    }
    if (also_stdout) {
        char sbuf[TB376FC_E2E_LOG_BUF_BYTES];
        if (tb376fc_e2e_sanitize_line(line, sbuf, sizeof(sbuf)) > 0u) {
            std::printf("[e2e] %s\n", sbuf);
            std::fflush(stdout);
        }
    }
    (void)tb376fc_cam_ipc_e2e_log_on_client(client, line);
}

static void uvc_e2e_emit_raw(bool also_stdout, const char *line) {
    uvc_e2e_emit_on_client_raw(nullptr, also_stdout, line);
}

static void uvc_e2e_emitf(bool also_stdout, const char *fmt, ...)
    __attribute__((format(printf, 2, 3)));
static void uvc_e2e_emitf(bool also_stdout, const char *fmt, ...) {
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    uvc_e2e_emit_raw(also_stdout, buf);
}

static const char *tail_cstr(const char *s, size_t max_chars) {
    if (!s || s[0] == '\0') return "nil";
    const size_t n = std::strlen(s);
    return (n > max_chars) ? (s + (n - max_chars)) : s;
}

static std::string format_prop_keys(NSArray *keys) {
    if (!keys || keys.count == 0u) return "none";
    std::string out;
    NSUInteger shown = 0u;
    static const char kPfx[] = "CMIOExtensionProperty";
    constexpr size_t kPfxLen = sizeof(kPfx) - 1u;
    for (id k in keys) {
        if (![k isKindOfClass:[NSString class]]) continue;
        if (shown >= 4u) {
            out += ",+";
            break;
        }
        const char *cs = static_cast<NSString *>(k).UTF8String;
        if (!cs) continue;
        if (std::strncmp(cs, kPfx, kPfxLen) == 0 && cs[kPfxLen] != '\0') {
            cs += kPfxLen;
        }
        const char *sk = tail_cstr(cs, 18u);
        if (!out.empty()) out.push_back(',');
        out += sk;
        ++shown;
    }
    if (out.size() > 72u) out.resize(72u);
    return out.empty() ? "none" : out;
}

} // namespace

@class Tb376fcCameraStreamSource;
@class Tb376fcCameraDeviceSource;
@class Tb376fcCameraProviderSource;

// Global pointers for emergency SIGTERM/SIGINT/atexit 0 mW hardware teardown
// and single-IFE-Lite Front<->Rear mutual exclusion.
static Tb376fcCameraProviderSource *__unsafe_unretained g_activeProvider = nil;
static Tb376fcCameraStreamSource *__unsafe_unretained g_liveHwStream = nil;
static id g_osTransaction = nil;

// ============================================================================
// Stream Source (handles startStream / stopStream / 30fps ISP -> IOSurface)
// ============================================================================
@interface Tb376fcCameraStreamSource : NSObject <CMIOExtensionStreamSource> {
    Tb376fcCamIpcSensorSlot _sensorSlot;
    NSInteger _devicePosition;
    const StreamFormatSpec *_formatSpecs;
    NSUInteger _formatCount;
    NSUInteger _activeFormatIndex;
    NSUInteger _runningFormatIndex;
    bool _syntheticMode;
    bool _allowSyntheticFallback;
    bool _preferMetal;

    std::atomic<bool> _streaming;
    std::atomic<bool> _sleepParked;
    std::atomic<uint32_t> _logStmPropsCnt;
    std::atomic<uint32_t> _logSetPropsCnt;
    std::atomic<uint32_t> _logAuthCnt;
    pthread_t _workerThread;
    bool _workerRunning;
    bool _startParkedForSleep;
    int _startSleepParkRc;
    std::mutex _stateMutex;

    Tb376fcCamIpcClient _ipc;
    bool _usingSyntheticRuntime;
    Tb376fcMetalIspContext *_metalIsp;
    CVPixelBufferPoolRef _pixelPool;
    Tb376fcCamNv12PoolBudget _poolBudget;
    CMVideoFormatDescriptionRef _activeFmtDesc;
    std::vector<CVPixelBufferRef> _retainedBuffers;
    Tb376fcAwbState _awb;
    Tb376fcAeState _ae;
    Tb376fcAeConfig _aeCfg;
    Tb376fcAfState _af;
    bool _afSupported;
    uint64_t _frameSeq;
    uint32_t _tornDrops;
    uint32_t _busyDrops;
    uint32_t _gpuFrames;
    uint32_t _recoveries;
    uint32_t _ispFrames;
    uint64_t _ispTotalNs;
    uint32_t _bpSkips;
    uint64_t _e2sTotalUs;
    uint32_t _e2sFrames;
}
@property (strong, nonatomic) CMIOExtensionStream *stream;
@property (strong, nonatomic) NSArray<CMIOExtensionStreamFormat *> *streamFormats;
- (instancetype)initWithName:(NSString *)name
                    streamID:(NSUUID *)streamID
                  sensorSlot:(Tb376fcCamIpcSensorSlot)slot
                    position:(NSInteger)position
                 formatSpecs:(const StreamFormatSpec *)specs
                 formatCount:(NSUInteger)count
               syntheticMode:(bool)synthetic
       allowSyntheticFallback:(bool)allowFallback
                 preferMetal:(bool)preferMetal;
- (void)forceEmergencyStop;
@end

static void *tb376fc_stream_worker_trampoline(void *arg);

@implementation Tb376fcCameraStreamSource

- (instancetype)initWithName:(NSString *)name
                    streamID:(NSUUID *)streamID
                  sensorSlot:(Tb376fcCamIpcSensorSlot)slot
                    position:(NSInteger)position
                 formatSpecs:(const StreamFormatSpec *)specs
                 formatCount:(NSUInteger)count
               syntheticMode:(bool)synthetic
       allowSyntheticFallback:(bool)allowFallback
                 preferMetal:(bool)preferMetal {
    self = [super init];
    if (!self) return nil;

    _sensorSlot = slot;
    _devicePosition = position;
    _formatSpecs = specs;
    _formatCount = count;
    _activeFormatIndex = 0u;
    _runningFormatIndex = 0u;
    _syntheticMode = synthetic;
    _allowSyntheticFallback = allowFallback;
    _preferMetal = preferMetal;
    _streaming.store(false);
    _sleepParked.store(false);
    _logStmPropsCnt.store(0u);
    _logSetPropsCnt.store(0u);
    _logAuthCnt.store(0u);
    _workerRunning = false;
    _startParkedForSleep = false;
    _startSleepParkRc = 0;
    _usingSyntheticRuntime = synthetic;
    _metalIsp = nullptr;
    _pixelPool = nullptr;
    _activeFmtDesc = nullptr;
    _frameSeq = 0u;
    _tornDrops = 0u;
    _busyDrops = 0u;
    _gpuFrames = 0u;
    _recoveries = 0u;
    _ispFrames = 0u;
    _ispTotalNs = 0u;
    _bpSkips = 0u;
    _e2sTotalUs = 0u;
    _e2sFrames = 0u;

    tb376fc_cam_ipc_init(&_ipc, nullptr);
    tb376fc_awb_init_for_sensor(&_awb, static_cast<uint32_t>(slot), synthetic);
    configure_ae_for_slot(&_aeCfg, slot, 0u);
    tb376fc_ae_init(&_ae,
                    (slot == TB376FC_CAM_SLOT_REAR) ? 3088u : 2308u,
                    (slot == TB376FC_CAM_SLOT_REAR) ? 1984u : 1024u);
    tb376fc_af_init(&_af, TB376FC_AF_DAC_DEFAULT);
    _afSupported = (slot == TB376FC_CAM_SLOT_REAR);

    NSMutableArray<CMIOExtensionStreamFormat *> *fmts = [NSMutableArray arrayWithCapacity:count];
    for (NSUInteger i = 0; i < count; ++i) {
        CMVideoFormatDescriptionRef desc =
            create_nv12_format_desc(specs[i].out_width, specs[i].out_height, specs[i].pixel_format);
        if (desc) {
            CMTime dur = CMTimeMake(1, static_cast<int32_t>(specs[i].fps));
            CMTime maxDur = CMTimeMake(1, 15);
            CMIOExtensionStreamFormat *sf =
                [[CMIOExtensionStreamFormat alloc] initWithFormatDescription:desc
                                                            maxFrameDuration:maxDur
                                                            minFrameDuration:dur
                                                         validFrameDurations:nil];
            if (sf) {
                [fmts addObject:sf];
            }
            CFRelease(desc);
        }
    }
    _streamFormats = [fmts copy];
    _stream = [[CMIOExtensionStream alloc] initWithLocalizedName:name
                                                        streamID:streamID
                                                       direction:CMIOExtensionStreamDirectionSource
                                                       clockType:CMIOExtensionStreamClockTypeHostTime
                                                          source:self];
    return self;
}

- (void)dealloc {
    [self forceEmergencyStop];
}

- (NSArray<CMIOExtensionStreamFormat *> *)formats {
    return _streamFormats;
}

- (NSSet<CMIOExtensionProperty> *)availableProperties {
    return [NSSet setWithObjects:
        CMIOExtensionPropertyStreamActiveFormatIndex,
        CMIOExtensionPropertyStreamFrameDuration,
        CMIOExtensionPropertyStreamMaxFrameDuration,
        kTb376fcCMIOPropertyPosition,
        nil];
}

- (nullable CMIOExtensionStreamProperties *)streamPropertiesForProperties:(NSSet<CMIOExtensionProperty> *)properties
                                                                    error:(NSError * _Nullable * _Nullable)outError {
    (void)outError;
    if (_logStmPropsCnt.fetch_add(1u) < 4u) {
        std::string ks = format_prop_keys(properties.allObjects);
        uvc_e2e_emitf(false, "uvc stm_props slot=%u n=%lu k=%s",
                      static_cast<unsigned>(_sensorSlot),
                      static_cast<unsigned long>(properties.count),
                      ks.c_str());
    }
    NSUInteger fmtIdx = 0u;
    {
        std::lock_guard<std::mutex> lk(_stateMutex);
        fmtIdx = _activeFormatIndex;
    }
    CMIOExtensionStreamProperties *props = [CMIOExtensionStreamProperties streamPropertiesWithDictionary:@{}];
    const StreamFormatSpec &spec = _formatSpecs[fmtIdx];
    if ([properties containsObject:CMIOExtensionPropertyStreamActiveFormatIndex]) {
        props.activeFormatIndex = @(fmtIdx);
    }
    if ([properties containsObject:CMIOExtensionPropertyStreamFrameDuration]) {
        NSDictionary *fd = CFBridgingRelease(CMTimeCopyAsDictionary(CMTimeMake(1, static_cast<int32_t>(spec.fps)), kCFAllocatorDefault));
        props.frameDuration = fd;
    }
    if ([properties containsObject:CMIOExtensionPropertyStreamMaxFrameDuration]) {
        NSDictionary *mfd = CFBridgingRelease(CMTimeCopyAsDictionary(CMTimeMake(1, 15), kCFAllocatorDefault));
        props.maxFrameDuration = mfd;
    }
    if ([properties containsObject:kTb376fcCMIOPropertyPosition]) {
        CMIOExtensionPropertyState *st = [CMIOExtensionPropertyState
            propertyStateWithValue:@(_devicePosition)
                        attributes:[CMIOExtensionPropertyAttributes readOnlyPropertyAttribute]];
        [props setPropertyState:st forProperty:kTb376fcCMIOPropertyPosition];
    }
    return props;
}

- (BOOL)setStreamProperties:(CMIOExtensionStreamProperties *)streamProperties
                      error:(NSError * _Nullable * _Nullable)outError {
    if (_logSetPropsCnt.fetch_add(1u) < 8u) {
        long fi = streamProperties.activeFormatIndex ? streamProperties.activeFormatIndex.longValue : -1L;
        NSDictionary *pd = streamProperties.propertiesDictionary;
        std::string ks = format_prop_keys(pd ? pd.allKeys : nil);
        uvc_e2e_emitf(false, "uvc set_props slot=%u fmt=%ld n=%lu k=%s",
                      static_cast<unsigned>(_sensorSlot), fi,
                      static_cast<unsigned long>(pd ? pd.count : 0u),
                      ks.c_str());
    }
    if (streamProperties.activeFormatIndex != nil) {
        NSUInteger idx = streamProperties.activeFormatIndex.unsignedIntegerValue;
        if (idx >= _formatCount) {
            if (outError) {
                *outError = [NSError errorWithDomain:NSOSStatusErrorDomain code:-50 userInfo:nil];
            }
            return NO;
        }
        bool changed = false;
        {
            std::lock_guard<std::mutex> lk(_stateMutex);
            if (_activeFormatIndex != idx) {
                _activeFormatIndex = idx;
                changed = true;
            }
        }
        if (changed && _stream) {
            CMIOExtensionPropertyState *st = [CMIOExtensionPropertyState propertyStateWithValue:@(idx)];
            [_stream notifyPropertiesChanged:@{ CMIOExtensionPropertyStreamActiveFormatIndex: st }];
        }
    }
    return YES;
}

- (BOOL)authorizedToStartStreamForClient:(CMIOExtensionClient *)client {
    if (_logAuthCnt.fetch_add(1u) < 4u) {
        uvc_e2e_emitf(false, "uvc auth_stm slot=%u pid=%d",
                      static_cast<unsigned>(_sensorSlot),
                      client ? static_cast<int>(client.pid) : -1);
    }
    return YES;
}

- (void)teardownRuntimeLocked {
    if (_ipc.service_opened || _ipc.powered_on || _ipc.ring_mapped) {
        Tb376fcCamIpcCloseResp cresp{};
        tb376fc_cam_ipc_close_stream(&_ipc, &cresp);
        os_log_info(cam_log(), "[tb376fc-cam-ext] slot=%u closed off=%u frames=%llu drop=%llu",
                    static_cast<unsigned>(_sensorSlot),
                    cresp.audit_all_off,
                    static_cast<unsigned long long>(cresp.frames_captured),
                    static_cast<unsigned long long>(cresp.frames_dropped));
        const uint32_t avgIspMs = (_ispFrames > 0u)
            ? static_cast<uint32_t>((_ispTotalNs / _ispFrames) / 1000000ULL)
            : 0u;
        const uint32_t avgE2sMs = (_e2sFrames > 0u)
            ? static_cast<uint32_t>(((_e2sTotalUs / _e2sFrames) + 500ULL) / 1000ULL)
            : 0u;
        uvc_e2e_emitf(false, "uvc stop_stm slot=%u off=%u frames=%llu drop=%llu sent=%llu torn=%u isp_ms=%u e2s=%u",
                      static_cast<unsigned>(_sensorSlot),
                      cresp.audit_all_off,
                      static_cast<unsigned long long>(cresp.frames_captured),
                      static_cast<unsigned long long>(cresp.frames_dropped),
                      static_cast<unsigned long long>(_frameSeq),
                      _tornDrops,
                      avgIspMs,
                      avgE2sMs);
        uvc_e2e_emitf(false, "uvc stat slot=%u gpu=%u busy=%u torn=%u drop=%llu rec=%u bp=%u",
                      static_cast<unsigned>(_sensorSlot),
                      _gpuFrames,
                      _busyDrops,
                      _tornDrops,
                      static_cast<unsigned long long>(cresp.frames_dropped),
                      _recoveries,
                      _bpSkips);
    }
    for (CVPixelBufferRef rpb : _retainedBuffers) {
        if (rpb) CVPixelBufferRelease(rpb);
    }
    _retainedBuffers.clear();
    if (_metalIsp) {
        tb376fc_metal_isp_destroy(_metalIsp);
        _metalIsp = nullptr;
    }
    if (_pixelPool) {
        CVPixelBufferPoolFlush(_pixelPool, kCVPixelBufferPoolFlushExcessBuffers);
        CVPixelBufferPoolRelease(_pixelPool);
        _pixelPool = nullptr;
    }
    _startParkedForSleep = false;
    _startSleepParkRc = 0;
    _sleepParked.store(false);
    if (_activeFmtDesc) {
        CFRelease(_activeFmtDesc);
        _activeFmtDesc = nullptr;
    }
}

- (void)stopStreamUnderLifecycleLock {
    // Caller MUST hold g_lifecycleMutex (and MUST NOT hold g_hwMutex or _stateMutex).
    // Capture worker never acquires g_lifecycleMutex, so pthread_join here is 100% deadlock-free
    // and guarantees no concurrent forceEmergencyStop / startStream UAF or teardown race.
    _streaming.store(false);
    pthread_t thr{};
    bool joinable = false;
    {
        std::lock_guard<std::mutex> lk(_stateMutex);
        if (_workerRunning) {
            thr = _workerThread;
            _workerRunning = false;
            joinable = true;
        }
    }
    if (joinable) {
        pthread_join(thr, nullptr);
    }
    std::lock_guard<std::mutex> hwLk(g_hwMutex);
    std::lock_guard<std::mutex> lk(_stateMutex);
    if (g_liveHwStream == self) {
        g_liveHwStream = nil;
    }
    [self teardownRuntimeLocked];
}

- (BOOL)startStreamAndReturnError:(NSError * _Nullable * _Nullable)outError {
    std::lock_guard<std::mutex> lifeLk(g_lifecycleMutex);

    // If the opposite sensor currently holds Titan 975 IFE-Lite0, stop & power it off cleanly
    // while holding g_lifecycleMutex so no TOCTOU -EBUSY race can slip between stop and open.
    Tb376fcCameraStreamSource *prevHw = nil;
    {
        std::lock_guard<std::mutex> hwLk(g_hwMutex);
        if (g_liveHwStream && g_liveHwStream != self) {
            prevHw = g_liveHwStream;
        }
    }
    if (prevHw) {
        [prevHw stopStreamUnderLifecycleLock];
    }

    // Reap any exited worker thread or stop a dead/aborted stream cleanly before starting fresh.
    bool needCleanupSelf = false;
    {
        std::lock_guard<std::mutex> hwLk(g_hwMutex);
        std::lock_guard<std::mutex> lk(_stateMutex);
        if (!_streaming.load() && _workerRunning) {
            needCleanupSelf = true;
        } else if (_streaming.load() && !_usingSyntheticRuntime &&
                   !_sleepParked.load() &&
                   !tb376fc_cam_ipc_is_ring_streaming(&_ipc)) {
            needCleanupSelf = true;
        }
    }
    if (needCleanupSelf) {
        [self stopStreamUnderLifecycleLock];
    }

    std::lock_guard<std::mutex> hwLk(g_hwMutex);
    std::lock_guard<std::mutex> lk(_stateMutex);
    if (_streaming.load()) {
        return YES;
    }

    _runningFormatIndex = _activeFormatIndex;
    StreamFormatSpec spec = _formatSpecs[_runningFormatIndex];
    uvc_e2e_emitf(false, "uvc start_req slot=%u fmt=%ux%u synth=%d",
                  static_cast<unsigned>(_sensorSlot),
                  spec.out_width, spec.out_height,
                  _syntheticMode ? 1 : 0);
    _activeFmtDesc = create_nv12_format_desc(spec.out_width, spec.out_height, spec.pixel_format);
    _pixelPool = create_nv12_iosurface_pool(spec.out_width, spec.out_height, spec.pixel_format, &_poolBudget);
    // Graceful high-res fallback: if 4K/high-res IOSurface pool allocation fails under memory
    // pressure, step down cleanly to format index 0 (1080p default) instead of aborting stream start.
    if ((!_activeFmtDesc || !_pixelPool) && _runningFormatIndex != 0u && _formatCount > 0u) {
        if (_pixelPool) { CVPixelBufferPoolRelease(_pixelPool); _pixelPool = nullptr; }
        if (_activeFmtDesc) { CFRelease(_activeFmtDesc); _activeFmtDesc = nullptr; }
        _runningFormatIndex = 0u;
        _activeFormatIndex = 0u;
        spec = _formatSpecs[0];
        _activeFmtDesc = create_nv12_format_desc(spec.out_width, spec.out_height, spec.pixel_format);
        _pixelPool = create_nv12_iosurface_pool(spec.out_width, spec.out_height, spec.pixel_format, &_poolBudget);
        if (_activeFmtDesc && _pixelPool && _stream) {
            CMIOExtensionPropertyState *st = [CMIOExtensionPropertyState propertyStateWithValue:@(0u)];
            [_stream notifyPropertiesChanged:@{ CMIOExtensionPropertyStreamActiveFormatIndex: st }];
            uvc_e2e_emitf(false, "uvc start_fb slot=%u fmt=%ux%u",
                          static_cast<unsigned>(_sensorSlot), spec.out_width, spec.out_height);
        }
    }
    if (!_activeFmtDesc || !_pixelPool) {
        uvc_e2e_emitf(false, "uvc start_fail slot=%u why=pool fmt=%d pool=%d",
                      static_cast<unsigned>(_sensorSlot),
                      _activeFmtDesc ? 1 : 0, _pixelPool ? 1 : 0);
        [self teardownRuntimeLocked];
        if (outError) {
            *outError = [NSError errorWithDomain:NSOSStatusErrorDomain code:-108 userInfo:nil];
        }
        return NO;
    }

    _metalIsp = tb376fc_metal_isp_create(_preferMetal);
    tb376fc_awb_init_for_sensor(&_awb, static_cast<uint32_t>(_sensorSlot), _syntheticMode);
    configure_ae_for_slot(&_aeCfg, _sensorSlot, 0u);
    tb376fc_ae_init(&_ae,
                    (_sensorSlot == TB376FC_CAM_SLOT_REAR) ? 3088u : 2308u,
                    (_sensorSlot == TB376FC_CAM_SLOT_REAR) ? 1984u : 1024u);
    tb376fc_af_init(&_af, TB376FC_AF_DAC_DEFAULT);
    _afSupported = (_sensorSlot == TB376FC_CAM_SLOT_REAR);
    _frameSeq = 0u;
    _tornDrops = 0u;
    _busyDrops = 0u;
    _gpuFrames = 0u;
    _recoveries = 0u;
    _ispFrames = 0u;
    _ispTotalNs = 0u;
    _bpSkips = 0u;
    _e2sTotalUs = 0u;
    _e2sFrames = 0u;
    _usingSyntheticRuntime = _syntheticMode;
    _startParkedForSleep = false;
    _startSleepParkRc = 0;
    _sleepParked.store(false);

    if (!_usingSyntheticRuntime) {
        Tb376fcCamIpcOpenResp oresp{};
        int rc = tb376fc_cam_ipc_open_stream(&_ipc, _sensorSlot, spec.mode_id, spec.fps, 0u, &oresp);
        if (rc != 0) {
            if (tb376fc_cam_start_should_park_for_sleep(rc)) {
                _startParkedForSleep = true;
                _startSleepParkRc = rc;
                _sleepParked.store(true);
                os_log_info(cam_log(), "[tb376fc-cam-ext] open_stream slot=%u deferred to 0mW sleep-park rc=%d",
                            static_cast<unsigned>(_sensorSlot), rc);
                uvc_e2e_emitf(false, "uvc start_park slot=%u fmt=%ux%u rc=%d",
                              static_cast<unsigned>(_sensorSlot), spec.out_width, spec.out_height, rc);
            } else {
                os_log_error(cam_log(), "[tb376fc-cam-ext] open_stream slot=%u failed rc=%d",
                             static_cast<unsigned>(_sensorSlot), rc);
                uvc_e2e_emitf(false, "uvc start_stm slot=%u fmt=%ux%u rc=%d",
                              static_cast<unsigned>(_sensorSlot), spec.out_width, spec.out_height, rc);
                if (_allowSyntheticFallback) {
                    os_log_info(cam_log(), "[tb376fc-cam-ext] falling back to synthetic test-pattern stream");
                    _usingSyntheticRuntime = true;
                    tb376fc_awb_init_for_sensor(&_awb, static_cast<uint32_t>(_sensorSlot), true);
                } else {
                    [self teardownRuntimeLocked];
                    if (outError) {
                        *outError = [NSError errorWithDomain:NSPOSIXErrorDomain code:(-rc > 0 ? -rc : EIO) userInfo:nil];
                    }
                    return NO;
                }
            }
        } else {
            const bool isColorBar = ((oresp.mode.flags & TB376FC_CAM_IPC_FLAG_COLOR_BAR) != 0u);
            tb376fc_awb_init_for_sensor(&_awb, static_cast<uint32_t>(_sensorSlot), isColorBar);
            os_log_info(cam_log(), "[tb376fc-cam-ext] open_stream slot=%u sensor=0x%04x %ux%u->%ux%u isp=%s",
                        static_cast<unsigned>(_sensorSlot),
                        oresp.sensor_id,
                        oresp.mode.raw_width, oresp.mode.raw_height,
                        spec.out_width, spec.out_height,
                        tb376fc_metal_isp_backend_name(_metalIsp));
            uvc_e2e_emitf(false, "uvc start_stm slot=%u id=0x%04x %ux%u->%ux%u isp=%s",
                          static_cast<unsigned>(_sensorSlot), oresp.sensor_id,
                          oresp.mode.raw_width, oresp.mode.raw_height,
                          spec.out_width, spec.out_height,
                          tb376fc_metal_isp_backend_name(_metalIsp));
        }
    }

    _streaming.store(true);
    void *retainedSelf = const_cast<void *>(CFBridgingRetain(self));
    int prc = pthread_create(&_workerThread, nullptr, tb376fc_stream_worker_trampoline, retainedSelf);
    if (prc != 0) {
        uvc_e2e_emitf(false, "uvc start_fail slot=%u why=thr rc=%d",
                      static_cast<unsigned>(_sensorSlot), prc);
        _streaming.store(false);
        (void)CFBridgingRelease(retainedSelf);
        [self teardownRuntimeLocked];
        if (outError) {
            *outError = [NSError errorWithDomain:NSPOSIXErrorDomain code:prc userInfo:nil];
        }
        return NO;
    }
    _workerRunning = true;
    if (!_usingSyntheticRuntime) {
        g_liveHwStream = self;
    }
    return YES;
}

- (BOOL)stopStreamAndReturnError:(NSError * _Nullable * _Nullable)outError {
    (void)outError;
    [self forceEmergencyStop];
    return YES;
}

- (void)forceEmergencyStop {
    std::lock_guard<std::mutex> lifeLk(g_lifecycleMutex);
    [self stopStreamUnderLifecycleLock];
}

- (void)runCaptureLoop {
    StreamFormatSpec spec = _formatSpecs[_runningFormatIndex];
    uint64_t framePeriodNs = 1000000000ULL / (spec.fps > 0u ? spec.fps : 30u);

    // Reusable synthetic RAW10 buffer (only allocated if synthetic mode is active)
    std::vector<uint8_t> synthRaw;
    const uint32_t synthW = (_sensorSlot == TB376FC_CAM_SLOT_REAR) ? 1280u : 1280u;
    const uint32_t synthH = (_sensorSlot == TB376FC_CAM_SLOT_REAR) ? 720u : 960u;
    const uint32_t synthStride = ((synthW / 4u) * 5u + 15u) & ~15u;
    if (_usingSyntheticRuntime) {
        synthRaw.resize(static_cast<size_t>(synthStride) * synthH);
    }

    uint32_t consecutiveErrs = 0u;
    uint32_t recoveryAttempts = 0u;
    static constexpr uint32_t kMaxRecoveryAttempts = TB376FC_CAM_RECOVERY_MAX_ATTEMPTS;
    bool abnormalExit = false;
    bool needAeSync = true;
    bool forceTimeDisc = true;
    bool droppedSinceLastSend = false;
    uint64_t prevMetaSeq = 0u;
    uint64_t lastHostNs = 0u;
    std::vector<uint8_t> safeRawCopy;
    Tb376fcCamNv12PoolBudget poolBudget = _poolBudget;
    const uint32_t envPinMax = tb376fc_cam_bp_parse_pin_max(
        std::getenv("TB376FC_CAM_BP_PIN_MAX"), TB376FC_CAM_BP_DEFAULT_PIN_MAX);
    auto makeBpConfig = [&](const Tb376fcCamNv12PoolBudget &b) -> Tb376fcCamBpConfig {
        const uint32_t pinThr = (envPinMax > 0u && envPinMax < b.bp_pin_threshold)
            ? envPinMax : b.bp_pin_threshold;
        return Tb376fcCamBpConfig{ pinThr, TB376FC_CAM_BP_MAX_CONSEC_SKIPS };
    };
    Tb376fcCamBpConfig bpCfg = makeBpConfig(poolBudget);
    Tb376fcCamBpState bpState{};
    tb376fc_cam_bp_init(&bpState);
    Tb376fcAeSyncState aeSync{};
    tb376fc_ae_sync_init(&aeSync);
    Tb376fcCamAppliedLatch appliedLatch{};
    tb376fc_cam_applied_latch_reset(&appliedLatch);
    uint32_t afConsecErrs = 0u;
    Tb376fcCamHbWindow hbWin{};
    tb376fc_cam_hb_reset(&hbWin, monotonic_time_ns());

    auto emitHbIfDue = [&](uint64_t nowNs) {
        if (tb376fc_cam_hb_should_emit(&hbWin, nowNs)) {
            char hbLine[TB376FC_CAM_IPC_E2E_LOG_MAX_TEXT + 1u];
            if (tb376fc_cam_hb_format(&hbWin, static_cast<uint32_t>(_sensorSlot), hbLine, sizeof(hbLine)) > 0u) {
                uvc_e2e_emit_on_client_raw(_usingSyntheticRuntime ? nullptr : &_ipc, false, hbLine);
            }
            tb376fc_cam_hb_reset(&hbWin, nowNs);
        }
    };

    auto sleepInterruptibleMs = [&](uint32_t totalMs) {
        uint32_t done = 0u;
        while (done < totalMs && _streaming.load()) {
            const uint32_t step = (totalMs - done > 20u) ? 20u : (totalMs - done);
            usleep(step * 1000u);
            done += step;
        }
    };

    auto fallbackRawBytesForMode = [&](Tb376fcCamIpcModeId modeId) -> size_t {
        if (_sensorSlot == TB376FC_CAM_SLOT_FRONT) {
            return TB376FC_CAM_IPC_FRONT_FRAME_BYTES;
        }
        if (_sensorSlot == TB376FC_CAM_SLOT_REAR) {
            return (modeId == TB376FC_CAM_MODE_FULL_4X3)
                ? TB376FC_CAM_IPC_REAR_4X3_BYTES
                : TB376FC_CAM_IPC_REAR_16X9_BYTES;
        }
        if (_sensorSlot == TB376FC_CAM_SLOT_TPG) {
            return TB376FC_CAM_IPC_TPG_FRAME_BYTES;
        }
        return 0u;
    };

    auto prepareSafeRawCopyForMode = [&](const Tb376fcCamIpcModeDesc &mode, Tb376fcCamIpcModeId modeId) {
        if (_usingSyntheticRuntime) {
            return;
        }
        const size_t targetBytes = tb376fc_isp_expected_raw_copy_bytes(
            mode.raw_frame_bytes, mode.raw_stride, mode.raw_height,
            fallbackRawBytesForMode(modeId));
        if (targetBytes == 0u) {
            return;
        }
        if (safeRawCopy.size() < targetBytes) {
            safeRawCopy.resize(targetBytes);
        }
        (void)tb376fc_isp_prefault_buffer(safeRawCopy.data(), targetBytes, 0u);
    };

    auto resetPostOpenState = [&](const Tb376fcCamIpcOpenResp &oresp, bool resetRec) {
        consecutiveErrs = 0u;
        if (resetRec) recoveryAttempts = 0u;
        needAeSync = true;
        tb376fc_ae_sync_init(&aeSync);
        tb376fc_cam_applied_latch_reset(&appliedLatch);
        afConsecErrs = 0u;
        forceTimeDisc = true;
        droppedSinceLastSend = true;
        prevMetaSeq = 0u;
        bpState.consec_skips = 0u;
        const bool isColorBar = ((oresp.mode.flags & TB376FC_CAM_IPC_FLAG_COLOR_BAR) != 0u);
        tb376fc_awb_init_for_sensor(&_awb, static_cast<uint32_t>(_sensorSlot), isColorBar);
        tb376fc_af_init(&_af, TB376FC_AF_DAC_DEFAULT);
        _afSupported = (_sensorSlot == TB376FC_CAM_SLOT_REAR);
        prepareSafeRawCopyForMode(oresp.mode, spec.mode_id);
    };

    auto parkForSleepAndResume = [&](int triggerRc, int kernErr) -> bool {
        if (_usingSyntheticRuntime || !_streaming.load()) {
            _sleepParked.store(false);
            return false;
        }
        struct SleepParkFlagGuard {
            std::atomic<bool> &flag;
            ~SleepParkFlagGuard() { flag.store(false); }
        };
        _sleepParked.store(true);
        SleepParkFlagGuard parkGuard{_sleepParked};
        uvc_e2e_emitf(false, "uvc park_sleep slot=%u rc=%d kerr=%d",
                      static_cast<unsigned>(_sensorSlot), triggerRc, kernErr);
        {
            std::lock_guard<std::mutex> hwLk(g_hwMutex);
            Tb376fcCamIpcCloseResp cresp{};
            tb376fc_cam_ipc_close_stream(&_ipc, &cresp);
        }
        for (CVPixelBufferRef rpb : _retainedBuffers) {
            if (rpb) CVPixelBufferRelease(rpb);
        }
        _retainedBuffers.clear();
        if (_pixelPool) {
            CVPixelBufferPoolFlush(_pixelPool, kCVPixelBufferPoolFlushExcessBuffers);
        }

        uint32_t postWakeErrs = 0u;
        uint32_t probes = 0u;
        while (_streaming.load()) {
            const uint32_t probeSlices = tb376fc_cam_sleep_park_probe_slices(probes);
            const uint32_t probeSliceMs = tb376fc_cam_sleep_park_probe_slice_ms(probes);
            for (uint32_t sl = 0u; sl < probeSlices && _streaming.load(); ++sl) {
                usleep(probeSliceMs * 1000u);
            }
            if (!_streaming.load()) {
                return false;
            }
            Tb376fcCamIpcOpenResp oresp{};
            int orc = -EIO;
            {
                std::lock_guard<std::mutex> hwLk(g_hwMutex);
                if (!_streaming.load()) {
                    return false;
                }
                orc = tb376fc_cam_ipc_open_stream(&_ipc, _sensorSlot, spec.mode_id, spec.fps, 0u, &oresp);
            }
            probes += 1u;
            const Tb376fcCamSleepParkAction act = tb376fc_cam_sleep_park_step(orc, &postWakeErrs);
            if (act == TB376FC_CAM_SLEEP_PARK_RESUME) {
                resetPostOpenState(oresp, true);
                uvc_e2e_emitf(false, "uvc resume_sleep slot=%u p=%u",
                              static_cast<unsigned>(_sensorSlot), probes);
                return true;
            }
            if (act == TB376FC_CAM_SLEEP_PARK_ABORT) {
                uvc_e2e_emitf(false, "uvc park_abort slot=%u rc=%d p=%u",
                              static_cast<unsigned>(_sensorSlot), orc, probes);
                return false;
            }
        }
        return false;
    };

    auto tryRecoverStream = [&](int triggerRc) -> bool {
        if (_usingSyntheticRuntime || !_streaming.load()) {
            return false;
        }
        // Inspect kernel ring last_error BEFORE unmapping: S2Idle sleep abort parks at 0 mW!
        const int kernErr = tb376fc_cam_ipc_ring_last_error(&_ipc);
        if (tb376fc_cam_ipc_is_sleep_abort_dequeue(triggerRc, kernErr) ||
            tb376fc_cam_ipc_is_sleep_abort_open(triggerRc)) {
            return parkForSleepAndResume(triggerRc, kernErr);
        }
        while (recoveryAttempts < kMaxRecoveryAttempts && _streaming.load()) {
            recoveryAttempts += 1u;
            _recoveries += 1u;
            uvc_e2e_emitf(false, "uvc recover slot=%u try=%u rc=%d kerr=%d",
                          static_cast<unsigned>(_sensorSlot), recoveryAttempts, triggerRc, kernErr);
            {
                std::lock_guard<std::mutex> hwLk(g_hwMutex);
                Tb376fcCamIpcCloseResp cresp{};
                tb376fc_cam_ipc_close_stream(&_ipc, &cresp);
            }
            sleepInterruptibleMs(tb376fc_cam_recovery_backoff_ms(recoveryAttempts));
            if (!_streaming.load()) {
                return false;
            }
            Tb376fcCamIpcOpenResp oresp{};
            int orc = -EIO;
            {
                std::lock_guard<std::mutex> hwLk(g_hwMutex);
                if (!_streaming.load()) {
                    return false;
                }
                orc = tb376fc_cam_ipc_open_stream(&_ipc, _sensorSlot, spec.mode_id, spec.fps, 0u, &oresp);
            }
            const Tb376fcCamRecoveryAction act =
                tb376fc_cam_recovery_step(orc, recoveryAttempts, kMaxRecoveryAttempts);
            if (act == TB376FC_CAM_RECOVERY_OK) {
                resetPostOpenState(oresp, false);
                uvc_e2e_emitf(false, "uvc recover_ok slot=%u try=%u",
                              static_cast<unsigned>(_sensorSlot), recoveryAttempts);
                return true;
            }
            if (act == TB376FC_CAM_RECOVERY_SLEEP_PARK) {
                return parkForSleepAndResume(orc, kernErr);
            }
            uvc_e2e_emitf(false, "uvc recover_fail slot=%u try=%u rc=%d",
                          static_cast<unsigned>(_sensorSlot), recoveryAttempts, orc);
            triggerRc = orc;
            if (act == TB376FC_CAM_RECOVERY_ABORT) {
                break;
            }
        }
        if (_streaming.load()) {
            uvc_e2e_emitf(false, "uvc abort_stm slot=%u rc=%d kerr=%d rec=%u",
                          static_cast<unsigned>(_sensorSlot), triggerRc, kernErr, recoveryAttempts);
        }
        return false;
    };

    // Elevate camera ISP worker thread to USER_INTERACTIVE so XNU schedules it on P-cores
    // instead of E-cores during heavy SpringBoard / FaceTime load (cuts ISP latency 5-10x).
    (void)pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
    NSDictionary *poolAux = @{
        (id)kCVPixelBufferPoolAllocationThresholdKey: @(poolBudget.max_buffers),
    };
    if (_startParkedForSleep) {
        const int parkRc = _startSleepParkRc;
        _startParkedForSleep = false;
        _startSleepParkRc = 0;
        if (!parkForSleepAndResume(parkRc, TB376FC_CAM_IPC_ERR_SLEEP_ABORT)) {
            if (_streaming.load()) {
                abnormalExit = true;
                _streaming.store(false);
            }
        }
    } else {
        // Pre-allocate and pre-fault safeRawCopy BEFORE entering the dequeue loop / sampling
        // genBefore so Frame #1 never incurs 10-16 MiB cold allocation + demand-zero page faults
        // inside the live 30 fps DMA ring slot_gen window.
        prepareSafeRawCopyForMode(_ipc.open_resp.mode, spec.mode_id);
    }
    while (_streaming.load()) {
        @autoreleasepool {
            // Handle live format switching (e.g. FaceTime / AVConference switching 720p <-> 1080p
            // or Code Scanner switching '420v' <-> '420f' while stream is active).
            {
                NSUInteger wantIdx = _runningFormatIndex;
                {
                    std::lock_guard<std::mutex> lk(_stateMutex);
                    wantIdx = _activeFormatIndex;
                }
                if (wantIdx < _formatCount && wantIdx != _runningFormatIndex) {
                    const StreamFormatSpec newSpec = _formatSpecs[wantIdx];
                    const bool modeChanged = (newSpec.mode_id != spec.mode_id);
                    const bool resChanged = (newSpec.out_width != spec.out_width) ||
                                            (newSpec.out_height != spec.out_height);
                    CMVideoFormatDescriptionRef newDesc =
                        create_nv12_format_desc(newSpec.out_width, newSpec.out_height, newSpec.pixel_format);
                    Tb376fcCamNv12PoolBudget newBudget{};
                    CVPixelBufferPoolRef newPool =
                        create_nv12_iosurface_pool(newSpec.out_width, newSpec.out_height, newSpec.pixel_format, &newBudget);
                    const bool allocOk = (newDesc != nullptr && newPool != nullptr);
                    Tb376fcCamFmtSwitchResult swRes{};
                    {
                        std::lock_guard<std::mutex> lk(_stateMutex);
                        swRes = tb376fc_cam_fmt_switch_resolve(
                            static_cast<uint32_t>(_runningFormatIndex),
                            static_cast<uint32_t>(wantIdx),
                            static_cast<uint32_t>(_activeFormatIndex),
                            allocOk);
                        if (swRes.reverted_active) {
                            _activeFormatIndex = swRes.next_active_idx;
                        }
                    }
                    if (swRes.commit_new_pool) {
                        if (swRes.clear_retained) {
                            for (CVPixelBufferRef rpb : _retainedBuffers) {
                                if (rpb) CVPixelBufferRelease(rpb);
                            }
                            _retainedBuffers.clear();
                            bpState.consec_skips = 0u;
                        }
                        if (_pixelPool) {
                            CVPixelBufferPoolFlush(_pixelPool, kCVPixelBufferPoolFlushExcessBuffers);
                            CVPixelBufferPoolRelease(_pixelPool);
                        }
                        if (_activeFmtDesc) CFRelease(_activeFmtDesc);
                        _pixelPool = newPool;
                        _activeFmtDesc = newDesc;
                        _poolBudget = newBudget;
                        poolBudget = newBudget;
                        poolAux = @{
                            (id)kCVPixelBufferPoolAllocationThresholdKey: @(poolBudget.max_buffers),
                        };
                        bpCfg = makeBpConfig(poolBudget);
                        spec = newSpec;
                        _runningFormatIndex = swRes.next_running_idx;
                        framePeriodNs = 1000000000ULL / (spec.fps > 0u ? spec.fps : 30u);
                        if (modeChanged && !_usingSyntheticRuntime) {
                            int rrc = 0;
                            Tb376fcCamIpcOpenResp oresp{};
                            {
                                std::lock_guard<std::mutex> hwLk(g_hwMutex);
                                Tb376fcCamIpcCloseResp cresp{};
                                tb376fc_cam_ipc_close_stream(&_ipc, &cresp);
                                if (_streaming.load()) {
                                    rrc = tb376fc_cam_ipc_open_stream(
                                        &_ipc, _sensorSlot, newSpec.mode_id, newSpec.fps, 0u, &oresp);
                                }
                            }
                            if (!_streaming.load()) {
                                break;
                            }
                            if (rrc != 0) {
                                uvc_e2e_emitf(false, "uvc fmt_reopen_err slot=%u mode=%u rc=%d",
                                              static_cast<unsigned>(_sensorSlot),
                                              static_cast<unsigned>(newSpec.mode_id), rrc);
                                if (!tryRecoverStream(rrc)) {
                                    if (_streaming.load()) {
                                        abnormalExit = true;
                                        _streaming.store(false);
                                    }
                                    break;
                                }
                            } else {
                                resetPostOpenState(oresp, false);
                            }
                        } else if (resChanged && _sensorSlot == TB376FC_CAM_SLOT_REAR && _afSupported) {
                            // Live resolution switch (e.g. 1080p <-> 720p) preserves focus without
                            // hunting while re-baselining lock_score for the new pixel pitch.
                            tb376fc_af_on_format_change(&_af);
                        }
                        forceTimeDisc = true;
                        uvc_e2e_emitf(false, "uvc fmt_sw slot=%u idx=%lu %ux%u %s",
                                      static_cast<unsigned>(_sensorSlot),
                                      static_cast<unsigned long>(wantIdx),
                                      spec.out_width, spec.out_height,
                                      spec.pixel_format == kCVPixelFormatType_420YpCbCr8BiPlanarFullRange ? "420f" : "420v");
                    } else {
                        if (newDesc) CFRelease(newDesc);
                        if (newPool) CVPixelBufferPoolRelease(newPool);
                        if (swRes.notify_cmio && _stream) {
                            CMIOExtensionPropertyState *st =
                                [CMIOExtensionPropertyState propertyStateWithValue:@(swRes.next_active_idx)];
                            [_stream notifyPropertiesChanged:@{ CMIOExtensionPropertyStreamActiveFormatIndex: st }];
                        }
                        uvc_e2e_emitf(false, "uvc fmt_sw_fail slot=%u want=%lu keep=%lu",
                                      static_cast<unsigned>(_sensorSlot),
                                      static_cast<unsigned long>(wantIdx),
                                      static_cast<unsigned long>(_runningFormatIndex));
                    }
                }
            }

            const uint64_t tStart = monotonic_time_ns();
            const uint8_t *rawPtr = nullptr;
            size_t rawBytes = 0u;
            uint32_t genBefore = 0u;
            Tb376fcCamIpcFrameMeta meta{};
            bool thermalThrottle = false;

            if (_usingSyntheticRuntime) {
                tb376fc_isp_generate_raw10_pattern(
                    synthRaw.data(), synthRaw.size(),
                    synthW, synthH, synthStride,
                    TB376FC_BAYER_RGGB, TB376FC_CAM_IPC_BLACK_LEVEL_RAW10,
                    static_cast<uint32_t>(_frameSeq),
                    256u, 256u, 256u);
                rawPtr = synthRaw.data();
                rawBytes = synthRaw.size();
                meta.raw_width = synthW;
                meta.raw_height = synthH;
                meta.raw_stride = synthStride;
                meta.bayer_order = TB376FC_CAM_BAYER_RGGB;
                meta.black_level = TB376FC_CAM_IPC_BLACK_LEVEL_RAW10;
                meta.timestamp_ns = tStart;
                meta.seq = _frameSeq + 1u;
            } else {
                int drc = tb376fc_cam_ipc_dequeue_frame(
                    &_ipc, 100u, 0u, &meta, &rawPtr, &rawBytes, &genBefore);
                if (drc != 0) {
                    if (!_streaming.load()) break;
                    const int kernErr = tb376fc_cam_ipc_ring_last_error(&_ipc);
                    if (tb376fc_cam_ipc_is_sleep_abort_dequeue(drc, kernErr)) {
                        if (parkForSleepAndResume(drc, kernErr)) {
                            continue;
                        }
                        if (_streaming.load()) {
                            abnormalExit = true;
                            _streaming.store(false);
                        }
                        break;
                    }
                    if (tb376fc_cam_ipc_is_terminal_dequeue_error(drc)) {
                        if (tryRecoverStream(drc)) {
                            continue;
                        }
                        if (_streaming.load()) {
                            os_log_info(cam_log(), "[tb376fc-cam-ext] slot=%u stream closed/aborted rc=%d; immediate 0mW teardown",
                                        static_cast<unsigned>(_sensorSlot), drc);
                            abnormalExit = true;
                            _streaming.store(false);
                        }
                        break;
                    }
                    consecutiveErrs += 1u;
                    if (consecutiveErrs >= 22u) {
                        if (tryRecoverStream(drc)) {
                            continue;
                        }
                        if (_streaming.load()) {
                            os_log_error(cam_log(), "[tb376fc-cam-ext] dequeue timeout/err=%d x22; powering off", drc);
                            abnormalExit = true;
                            _streaming.store(false);
                        }
                        break;
                    }
                    usleep(5000);
                    continue;
                }
                consecutiveErrs = 0u;
                thermalThrottle = ((meta.flags & TB376FC_CAM_IPC_FLAG_THERMAL_WARN) != 0u);
                tb376fc_cam_applied_latch_observe(&appliedLatch, meta.flags);
            }

            // Single-clock monotonic host timestamp sampled right when RAW frame arrives.
            const CMTime rawHostPts = CMClockGetTime(CMClockGetHostTimeClock());
            uint64_t hostNs = CMTIME_IS_VALID(rawHostPts)
                ? static_cast<uint64_t>(CMTimeConvertScale(rawHostPts, 1000000000, kCMTimeRoundingMethod_Default).value)
                : monotonic_time_ns();
            if (hostNs <= lastHostNs) {
                hostNs = lastHostNs + 1ULL;
            }
            lastHostNs = hostNs;
            const CMTime hostPts = CMTimeMake(static_cast<int64_t>(hostNs), 1000000000);

            if (prevMetaSeq != 0u && meta.seq > prevMetaSeq + 1u) {
                droppedSinceLastSend = true;
                const uint64_t missed = meta.seq - prevMetaSeq - 1u;
                const uint32_t room = UINT32_MAX - hbWin.seq_skips;
                hbWin.seq_skips += static_cast<uint32_t>(missed < room ? missed : room);
            }
            prevMetaSeq = meta.seq;

            // Downstream Backpressure Cap: scan our 4 retained buffers (<1 us, 0 pool churn).
            // Only when ALL pinThreshold (default 4, >=133 ms) retained buffers remain pinned by
            // downstream consumers (IOSurfaceGetUseCount > 1), skip this raw frame pre-ISP
            // (bounded by max_consec_skips=2 for >=10 FPS anti-deadlock floor).
            uint32_t retainedPinned = 0u;
            for (CVPixelBufferRef rpb : _retainedBuffers) {
                IOSurfaceRef rsurf = rpb ? CVPixelBufferGetIOSurface(rpb) : nullptr;
                if (rsurf && IOSurfaceGetUseCount(rsurf) > 1) {
                    retainedPinned += 1u;
                }
            }
            tb376fc_cam_hb_record_pin(&hbWin, retainedPinned, 0u);
            if (tb376fc_cam_bp_should_skip(&bpCfg, &bpState, retainedPinned)) {
                _bpSkips += 1u;
                hbWin.bp_skips += 1u;
                droppedSinceLastSend = true;
                emitHbIfDue(monotonic_time_ns());
                continue;
            }

            // Always snapshot the live RAW10 DMA ring slot via 4-stripe P-core parallel copy (<0.7 ms)
            // and immediately verify slot_gen BEFORE pool acquisition & NEON ISP: eliminates tears
            // while keeping 100% full-frame coverage for every downstream reader (Quad/Malvar/3A/Metal).
            const uint8_t *ispRawPtr = rawPtr;
            uint32_t copyUs = 0u;
            if (!_usingSyntheticRuntime) {
                if (safeRawCopy.size() < rawBytes) {
                    safeRawCopy.resize(rawBytes);
                }
                const uint64_t tCopy0 = monotonic_time_ns();
                tb376fc_isp_copy_raw_parallel(safeRawCopy.data(), rawPtr, rawBytes);
                copyUs = tb376fc_cam_hb_delta_us(tCopy0, monotonic_time_ns());
                if (!tb376fc_cam_ipc_verify_slot_gen(&_ipc, meta.slot_index, genBefore)) {
                    _tornDrops += 1u;
                    droppedSinceLastSend = true;
                    continue;
                }
                ispRawPtr = safeRawCopy.data();
            }

            // Acquire an idle CVPixelBuffer whose IOSurface is strictly NOT held by an external
            // GPU/encoder consumer. Note: on Darwin CoreVideo, a live CVPixelBuffer holds useCount=1
            // on its own IOSurface (so IOSurfaceIsInUse() is always true); useCount > 1 indicates
            // an external consumer still pins the surface!
            CVPixelBufferRef pb = nullptr;
            std::vector<CVPixelBufferRef> busyHold;
            for (uint32_t tryIdx = 0u; tryIdx < poolBudget.max_buffers; ++tryIdx) {
                CVPixelBufferRef cand = nullptr;
                CVReturn prc = CVPixelBufferPoolCreatePixelBufferWithAuxAttributes(
                    kCFAllocatorDefault, _pixelPool, (__bridge CFDictionaryRef)poolAux, &cand);
                if (prc != kCVReturnSuccess || !cand) {
                    break;
                }
                IOSurfaceRef csurf = CVPixelBufferGetIOSurface(cand);
                if (csurf && IOSurfaceGetUseCount(csurf) > 1) {
                    busyHold.push_back(cand);
                    continue;
                }
                pb = cand;
                break;
            }
            const uint32_t busyHoldCount = static_cast<uint32_t>(busyHold.size());
            for (CVPixelBufferRef bpb : busyHold) {
                CVPixelBufferRelease(bpb);
            }
            tb376fc_cam_hb_record_pin(&hbWin, retainedPinned, busyHoldCount);
            if (!pb) {
                _busyDrops += 1u;
                hbWin.busy_drops += 1u;
                if (_frameSeq == 0u && !droppedSinceLastSend) {
                    uvc_e2e_emitf(false, "uvc pool_busy slot=%u held=%u",
                                  static_cast<unsigned>(_sensorSlot),
                                  static_cast<unsigned>(busyHoldCount));
                }
                droppedSinceLastSend = true;
                emitHbIfDue(monotonic_time_ns());
                usleep(4000);
                continue;
            }

            CVPixelBufferLockBaseAddress(pb, 0);
            uint8_t *yPtr = static_cast<uint8_t *>(CVPixelBufferGetBaseAddressOfPlane(pb, 0));
            uint8_t *uvPtr = static_cast<uint8_t *>(CVPixelBufferGetBaseAddressOfPlane(pb, 1));
            const size_t yStride = CVPixelBufferGetBytesPerRowOfPlane(pb, 0);
            const size_t uvStride = CVPixelBufferGetBytesPerRowOfPlane(pb, 1);

            const bool isColorBar = _usingSyntheticRuntime ||
                                    (_sensorSlot == TB376FC_CAM_SLOT_TPG) ||
                                    ((meta.flags & TB376FC_CAM_IPC_FLAG_COLOR_BAR) != 0u);
            Tb376fcIspParams ip{};
            ip.raw_width = meta.raw_width;
            ip.raw_height = meta.raw_height;
            ip.raw_stride = meta.raw_stride;
            ip.raw_packing = TB376FC_ISP_RAW_MIPI10;
            ip.bayer_order = static_cast<Tb376fcBayerOrder>(meta.bayer_order & 3u);
            ip.demosaic_mode = TB376FC_DEMOSAIC_AUTO;
            ip.out_width = spec.out_width;
            ip.out_height = spec.out_height;
            ip.y_stride = static_cast<uint32_t>(yStride);
            ip.uv_stride = static_cast<uint32_t>(uvStride);
            ip.black_level = static_cast<uint16_t>(meta.black_level > 0u ? meta.black_level : TB376FC_CAM_IPC_BLACK_LEVEL_RAW10);
            ip.awb_gain_r_q8 = isColorBar ? 256u : _awb.gain_r_q8;
            ip.awb_gain_g_q8 = isColorBar ? 256u : _awb.gain_g_q8;
            ip.awb_gain_b_q8 = isColorBar ? 256u : _awb.gain_b_q8;
            ip.digital_gain_q8 = 256u;
            // Front GC08A8 (0x0101=0x00) was observed vertically flipped (upside down) on live TB376FC
            // hardware when opened via CMIOExtension with DeviceType=2 (BuiltInWideAngleCamera);
            // apply Bayer-phase-safe vertical flip in ISP for Front while keeping Rear upright (mx=0, fy=0).
            // AVCaptureConnection.videoMirrored handles FaceTime selfie horizontal mirroring natively.
            ip.mirror_x = false;
            ip.flip_y   = (_sensorSlot == TB376FC_CAM_SLOT_FRONT);
            ip.full_range = (spec.pixel_format == kCVPixelFormatType_420YpCbCr8BiPlanarFullRange);
            tb376fc_isp_default_ccm(static_cast<uint32_t>(_sensorSlot), isColorBar, ip.ccm_q10, &ip.ccm_enable);

            Tb376fcIspStats stats{};
            bool usedGpu = false;
            const uint64_t tIsp0 = monotonic_time_ns();
            int ispRc = tb376fc_metal_isp_process(
                _metalIsp, &ip,
                ispRawPtr, rawBytes,
                yPtr, yStride * spec.out_height,
                uvPtr, uvStride * (spec.out_height / 2u),
                &stats, &usedGpu);
            const uint64_t tIsp1 = monotonic_time_ns();
            const uint32_t ispUs = tb376fc_cam_hb_delta_us(tIsp0, tIsp1);
            if (ispRc == 0 && tIsp1 >= tIsp0) {
                _ispTotalNs += (tIsp1 - tIsp0);
                _ispFrames += 1u;
                if (usedGpu) _gpuFrames += 1u;
            }
            uint32_t qTL = 0u, qTR = 0u, qBL = 0u, qBR = 0u;
            if (_frameSeq == 0u && ispRc == 0 && yPtr && spec.out_width >= 8u && spec.out_height >= 8u) {
                const uint32_t hw = spec.out_width >> 1u, hh = spec.out_height >> 1u;
                uint64_t s[4] = {};
                uint32_t c[4] = {};
                for (uint32_t y = 0u; y < spec.out_height; y += 8u) {
                    const uint8_t *row = yPtr + static_cast<size_t>(y) * yStride;
                    const uint32_t bi = (y >= hh) ? 2u : 0u;
                    for (uint32_t x = 0u; x < spec.out_width; x += 8u) {
                        const uint32_t qi = bi | ((x >= hw) ? 1u : 0u);
                        s[qi] += row[x];
                        c[qi] += 1u;
                    }
                }
                qTL = c[0] ? static_cast<uint32_t>(s[0] / c[0]) : 0u;
                qTR = c[1] ? static_cast<uint32_t>(s[1] / c[1]) : 0u;
                qBL = c[2] ? static_cast<uint32_t>(s[2] / c[2]) : 0u;
                qBR = c[3] ? static_cast<uint32_t>(s[3] / c[3]) : 0u;
            }
            CVPixelBufferUnlockBaseAddress(pb, 0);

            if (ispRc == 0) {
                recoveryAttempts = 0u;
                // Sync AE state to kernel's true applied exposure/gain on frame 0 or after mode switch/recovery.
                if (needAeSync && !_usingSyntheticRuntime &&
                    meta.exposure_lines > 0u && meta.gain_x256 >= 256u) {
                    const uint32_t abHz = parse_antibanding_hz_env();
                    if (abHz != 0u && meta.line_time_ns > 0u) {
                        _aeCfg.flicker_period_lines = tb376fc_ae_flicker_period_lines(meta.line_time_ns, abHz);
                    }
                    const uint32_t syncExp = std::clamp<uint32_t>(
                        meta.exposure_lines, _aeCfg.min_exposure_lines, _aeCfg.max_exposure_lines);
                    const uint16_t syncGain = static_cast<uint16_t>(std::clamp<uint32_t>(
                        meta.gain_x256, _aeCfg.min_gain_q8, _aeCfg.max_gain_q8));
                    tb376fc_ae_init(&_ae, syncExp, syncGain);
                    tb376fc_ae_sync_init(&aeSync);
                    appliedLatch.ae_applied = false;
                    needAeSync = false;
                }
                // Run Gray-World AWB every 2nd frame (skip on ColorBar / TPG so neutral test bars stay 1.0x).
                if ((_frameSeq & 1u) == 0u && !isColorBar) {
                    tb376fc_awb_update(&_awb, &stats);
                }
                // Optical AE gated on kernel AE_UPDATED + 2-frame CMOS pipeline settle (evaluated every frame
                // so the one-shot AE_UPDATED flag is never missed, even across pre-ISP skips/drops).
                if (!_usingSyntheticRuntime && !isColorBar) {
                    const bool aeApplied = tb376fc_cam_applied_latch_take_ae(&appliedLatch, meta.flags);
                    if (tb376fc_ae_sync_can_update(&aeSync, aeApplied)) {
                        const Tb376fcAeState prevAe = _ae;
                        if (tb376fc_ae_update_ex(&_ae, &_aeCfg, stats.mean_luma, stats.highlight_permille)) {
                            Tb376fcCamIpcAeGainResp aeResp{};
                            if (tb376fc_cam_ipc_set_ae_gain(&_ipc, _ae.exposure_lines, _ae.gain_q8, &aeResp) == 0) {
                                tb376fc_ae_sync_on_write(&aeSync);
                                appliedLatch.ae_applied = false;
                                if (aeResp.applied_exposure_lines > 0u) {
                                    _ae.exposure_lines = aeResp.applied_exposure_lines;
                                }
                                if (aeResp.applied_gain_x256 >= 256u) {
                                    _ae.gain_q8 = static_cast<uint16_t>(aeResp.applied_gain_x256);
                                }
                                if (aeResp.min_exposure_lines > 0u && aeResp.max_exposure_lines >= aeResp.min_exposure_lines) {
                                    _aeCfg.min_exposure_lines = aeResp.min_exposure_lines;
                                    _aeCfg.max_exposure_lines = aeResp.max_exposure_lines;
                                }
                                if (aeResp.min_gain_x256 >= 256u && aeResp.max_gain_x256 >= aeResp.min_gain_x256) {
                                    _aeCfg.min_gain_q8 = static_cast<uint16_t>(aeResp.min_gain_x256);
                                    _aeCfg.max_gain_q8 = static_cast<uint16_t>(aeResp.max_gain_x256);
                                }
                                const uint32_t abHz = parse_antibanding_hz_env();
                                if (abHz != 0u && aeResp.line_time_ns > 0u) {
                                    _aeCfg.flicker_period_lines =
                                        tb376fc_ae_flicker_period_lines(aeResp.line_time_ns, abHz);
                                }
                            } else {
                                // Roll back uncommitted AE step on transient IPC failure so controller stays synced.
                                _ae = prevAe;
                            }
                        }
                    }
                }
                // Rear OV13B10 Contrast-AF (GT9772 VCM): synchronized to kernel FOCUS_UPDATED + settle.
                if (_sensorSlot == TB376FC_CAM_SLOT_REAR && !_usingSyntheticRuntime && !isColorBar && _afSupported) {
                    const uint8_t prevPhase = _af.phase;
                    const bool focusApplied = tb376fc_cam_applied_latch_take_focus(&appliedLatch, meta.flags);
                    const Tb376fcAfState prevAf = _af;
                    uint32_t nextDac = _af.cur_dac;
                    if (tb376fc_af_update_synced(&_af, stats.mean_luma, _aeCfg.target_luma,
                                                 stats.focus_score, focusApplied, &nextDac)) {
                        Tb376fcCamIpcFocusResp fResp{};
                        const int frc = tb376fc_cam_ipc_set_focus(&_ipc, nextDac, 0u, &fResp);
                        if (tb376fc_af_should_disable_on_error(frc, fResp.vcm_ready, &afConsecErrs)) {
                            _afSupported = false;
                        } else if (frc != 0) {
                            // Roll back transient IPC failure so AF retries cleanly on next frame without
                            // stalling 6 frames or attributing the old lens position to nextDac.
                            _af = prevAf;
                        }
                    }
                    if (_afSupported && prevPhase != TB376FC_AF_LOCKED && _af.phase == TB376FC_AF_LOCKED) {
                        uvc_e2e_emitf(false, "uvc af_lock dac=%u score=%u",
                                      static_cast<unsigned>(_af.cur_dac),
                                      static_cast<unsigned>(_af.lock_score));
                    }
                }

                attach_bt709_to_pixel_buffer(pb);
                CMSampleTimingInfo timing{};
                timing.duration = CMTimeMake(1, static_cast<int32_t>(thermalThrottle ? 15u : spec.fps));
                timing.presentationTimeStamp = hostPts;
                timing.decodeTimeStamp = kCMTimeInvalid;

                CMIOExtensionStreamDiscontinuityFlags disc = CMIOExtensionStreamDiscontinuityFlagNone;
                if (forceTimeDisc || _frameSeq == 0u) {
                    disc = CMIOExtensionStreamDiscontinuityFlagTime;
                } else if (droppedSinceLastSend || ((meta.flags & TB376FC_CAM_IPC_FLAG_DROPPED_BEFORE) != 0u)) {
                    disc = CMIOExtensionStreamDiscontinuityFlagSampleDropped;
                }

                CMSampleBufferRef sbuf = nullptr;
                OSStatus sst = CMIOSampleBufferCreateForImageBuffer(
                    kCFAllocatorDefault, pb, _activeFmtDesc, &timing,
                    _frameSeq, static_cast<uint32_t>(disc), &sbuf);
                if (sst == noErr && sbuf) {
                    forceTimeDisc = false;
                    droppedSinceLastSend = false;
                    if (_frameSeq == 0u) {
                        IOSurfaceRef fs = CVPixelBufferGetIOSurface(pb);
                        uvc_e2e_emitf(false, "uvc first_frm slot=%u y=%u gpu=%d mx=%d fy=%d q=(%u,%u,%u,%u) %s id=%u",
                                      static_cast<unsigned>(_sensorSlot),
                                      static_cast<unsigned>(stats.mean_luma),
                                      usedGpu ? 1 : 0,
                                      ip.mirror_x ? 1 : 0,
                                      ip.flip_y ? 1 : 0,
                                      qTL, qTR, qBL, qBR,
                                      ip.full_range ? "420f" : "420v",
                                      fs ? static_cast<unsigned>(IOSurfaceGetID(fs)) : 0u);
                    }
                    // Retain sent CVPixelBuffer in FIFO ring (depth 4, reinforced by Part A in-flight
                    // GPU IOSurfaceIncrementUseCount) so pool cannot recycle mid-XPC/GPU read while
                    // preserving 10 free downstream pool buffers out of PoolMax=14!
                    CVPixelBufferRetain(pb);
                    _retainedBuffers.push_back(pb);
                    [_stream sendSampleBuffer:sbuf discontinuity:disc hostTimeInNanoseconds:hostNs];
                    CFRelease(sbuf);
                    tb376fc_cam_bp_on_send(&bpState);
                    const uint64_t tSendDone = monotonic_time_ns();
                    const uint32_t e2sUs = tb376fc_cam_hb_delta_us(meta.timestamp_ns, tSendDone);
                    _e2sTotalUs += e2sUs;
                    _e2sFrames += 1u;
                    tb376fc_cam_hb_record_send(&hbWin, e2sUs, copyUs, ispUs, retainedPinned, busyHoldCount);
                    if (_retainedBuffers.size() > poolBudget.retain_depth) {
                        CVPixelBufferRelease(_retainedBuffers.front());
                        _retainedBuffers.erase(_retainedBuffers.begin());
                    }
                    _frameSeq += 1u;
                    emitHbIfDue(tSendDone);
                } else if (_frameSeq == 0u) {
                    uvc_e2e_emitf(false, "uvc first_frm_err slot=%u sst=%d",
                                  static_cast<unsigned>(_sensorSlot), static_cast<int>(sst));
                }
            }
            CVPixelBufferRelease(pb);

            if (_usingSyntheticRuntime || thermalThrottle) {
                const uint64_t targetNs = thermalThrottle ? (framePeriodNs * 2ULL) : framePeriodNs;
                const uint64_t elapsed = monotonic_time_ns() - tStart;
                if (elapsed < targetNs) {
                    usleep(static_cast<useconds_t>((targetNs - elapsed) / 1000ULL));
                }
            }
        }
    }

    // If the loop exited abnormally (e.g. S2Idle/watchdog abort or consecutive dequeue errors)
    // rather than via forceEmergencyStop, immediately unmap the shared ring, power off
    // hardware & release runtime state to 0 mW.
    if (abnormalExit || _streaming.exchange(false)) {
        std::lock_guard<std::mutex> hwLk(g_hwMutex);
        std::lock_guard<std::mutex> lk(_stateMutex);
        if (g_liveHwStream == self) {
            g_liveHwStream = nil;
        }
        [self teardownRuntimeLocked];
    }
}

@end

static void *tb376fc_stream_worker_trampoline(void *arg) {
    @autoreleasepool {
        Tb376fcCameraStreamSource *src = CFBridgingRelease(arg);
        [src runCaptureLoop];
    }
    return nullptr;
}

// ============================================================================
// Device Source (Front GC08A8 or Rear OV13B10)
// ============================================================================
@interface Tb376fcCameraDeviceSource : NSObject <CMIOExtensionDeviceSource> {
    std::atomic<bool> _loggedDevProps;
    std::atomic<uint32_t> _logSetDevPropsCnt;
    Tb376fcCamIpcSensorSlot _slot;
}
@property (strong, nonatomic) CMIOExtensionDevice *device;
@property (strong, nonatomic) Tb376fcCameraStreamSource *streamSource;
@property (copy, nonatomic) NSString *modelName;
@property (assign, nonatomic) NSInteger devicePosition;
- (instancetype)initWithName:(NSString *)name
                    deviceID:(NSUUID *)deviceID
              legacyDeviceID:(NSString *)legacyID
                    streamID:(NSUUID *)streamID
                   modelName:(NSString *)modelName
                  sensorSlot:(Tb376fcCamIpcSensorSlot)slot
                    position:(NSInteger)position
                 formatSpecs:(const StreamFormatSpec *)specs
                 formatCount:(NSUInteger)count
               syntheticMode:(bool)synthetic
       allowSyntheticFallback:(bool)allowFallback
                 preferMetal:(bool)preferMetal;
@end

@implementation Tb376fcCameraDeviceSource

- (instancetype)initWithName:(NSString *)name
                    deviceID:(NSUUID *)deviceID
              legacyDeviceID:(NSString *)legacyID
                    streamID:(NSUUID *)streamID
                   modelName:(NSString *)modelName
                  sensorSlot:(Tb376fcCamIpcSensorSlot)slot
                    position:(NSInteger)position
                 formatSpecs:(const StreamFormatSpec *)specs
                 formatCount:(NSUInteger)count
               syntheticMode:(bool)synthetic
       allowSyntheticFallback:(bool)allowFallback
                 preferMetal:(bool)preferMetal {
    self = [super init];
    if (!self) return nil;

    _modelName = [modelName copy];
    _devicePosition = position;
    _slot = slot;
    _loggedDevProps.store(false);
    _logSetDevPropsCnt.store(0u);
    _device = [[CMIOExtensionDevice alloc] initWithLocalizedName:name
                                                        deviceID:deviceID
                                                  legacyDeviceID:legacyID
                                                          source:self];
    _streamSource = [[Tb376fcCameraStreamSource alloc]
        initWithName:[name stringByAppendingString:@" Stream"]
            streamID:streamID
          sensorSlot:slot
            position:position
         formatSpecs:specs
         formatCount:count
       syntheticMode:synthetic
allowSyntheticFallback:allowFallback
         preferMetal:preferMetal];

    NSError *err = nil;
    if (![_device addStream:_streamSource.stream error:&err]) {
        os_log_error(cam_log(), "[tb376fc-cam-ext] addStream failed for %@: %@", name, err);
        return nil;
    }
    return self;
}

- (NSSet<CMIOExtensionProperty> *)availableProperties {
    return [NSSet setWithObjects:
        CMIOExtensionPropertyDeviceModel,
        CMIOExtensionPropertyDeviceTransportType,
        CMIOExtensionPropertyDeviceIsSuspended,
        kTb376fcCMIOPropertyPosition,
        nil];
}

- (nullable CMIOExtensionDeviceProperties *)devicePropertiesForProperties:(NSSet<CMIOExtensionProperty> *)properties
                                                                    error:(NSError * _Nullable * _Nullable)outError {
    (void)outError;
    if (!_loggedDevProps.exchange(true)) {
        std::string ks = format_prop_keys(properties.allObjects);
        uvc_e2e_emitf(false, "uvc dev_props slot=%u n=%lu k=%s",
                      static_cast<unsigned>(_slot),
                      static_cast<unsigned long>(properties.count),
                      ks.c_str());
    }
    CMIOExtensionDeviceProperties *props = [CMIOExtensionDeviceProperties devicePropertiesWithDictionary:@{}];
    if ([properties containsObject:CMIOExtensionPropertyDeviceModel]) {
        props.model = _modelName;
    }
    if ([properties containsObject:CMIOExtensionPropertyDeviceTransportType]) {
        // Match stock 24A446 UVCExtensionDevice ('usb ' = 0x75736220) for iPadOS AVCaptureDeviceTypeExternal.
        props.transportType = @(kTb376fcTransportTypeUSB);
    }
    if ([properties containsObject:CMIOExtensionPropertyDeviceIsSuspended]) {
        props.suspended = @NO;
    }
    if ([properties containsObject:kTb376fcCMIOPropertyPosition]) {
        CMIOExtensionPropertyState *st = [CMIOExtensionPropertyState
            propertyStateWithValue:@(_devicePosition)
                        attributes:[CMIOExtensionPropertyAttributes readOnlyPropertyAttribute]];
        [props setPropertyState:st forProperty:kTb376fcCMIOPropertyPosition];
    }
    return props;
}

- (BOOL)setDeviceProperties:(CMIOExtensionDeviceProperties *)deviceProperties
                      error:(NSError * _Nullable * _Nullable)outError {
    (void)outError;
    if (_logSetDevPropsCnt.fetch_add(1u) < 4u) {
        NSDictionary *pd = deviceProperties.propertiesDictionary;
        std::string ks = format_prop_keys(pd ? pd.allKeys : nil);
        uvc_e2e_emitf(false, "uvc set_dev_props slot=%u n=%lu k=%s",
                      static_cast<unsigned>(_slot),
                      static_cast<unsigned long>(pd ? pd.count : 0u),
                      ks.c_str());
    }
    return YES;
}

@end

// ============================================================================
// Provider Source (Registers Front GC08A8 + Rear OV13B10)
// ============================================================================
@interface Tb376fcCameraProviderSource : NSObject <CMIOExtensionProviderSource>
@property (strong, nonatomic) CMIOExtensionProvider *provider;
@property (strong, nonatomic) Tb376fcCameraDeviceSource *frontDevice;
@property (strong, nonatomic) Tb376fcCameraDeviceSource *rearDevice;
- (instancetype)initWithQueue:(dispatch_queue_t)queue
                syntheticMode:(bool)synthetic
        allowSyntheticFallback:(bool)allowFallback
                  preferMetal:(bool)preferMetal;
- (void)stopAllStreamsAndPowerOff;
@end

@implementation Tb376fcCameraProviderSource

- (instancetype)initWithQueue:(dispatch_queue_t)queue
                syntheticMode:(bool)synthetic
        allowSyntheticFallback:(bool)allowFallback
                  preferMetal:(bool)preferMetal {
    self = [super init];
    if (!self) return nil;

    _provider = [[CMIOExtensionProvider alloc] initWithSource:self clientQueue:queue];

    _frontDevice = [[Tb376fcCameraDeviceSource alloc]
        initWithName:@"TB376FC Front Camera (GC08A8)"
            deviceID:[[NSUUID alloc] initWithUUIDString:@"A7376FC0-0001-4B15-8A80-08A800000001"]
      legacyDeviceID:@"com.tb376fc.camera.front.gc08a8"
            streamID:[[NSUUID alloc] initWithUUIDString:@"A7376FC0-0001-4B15-8A80-08A800000101"]
           modelName:@"Lenovo TB376FC Front 8MP (GC08A8)"
          sensorSlot:TB376FC_CAM_SLOT_FRONT
            position:kTb376fcDevicePositionFront
         formatSpecs:kFrontFormats
         formatCount:sizeof(kFrontFormats) / sizeof(kFrontFormats[0])
       syntheticMode:synthetic
allowSyntheticFallback:allowFallback
         preferMetal:preferMetal];

    const char *envNo4k = std::getenv("TB376FC_CAM_DISABLE_4K");
    const NSUInteger rearFmtCount = (envNo4k && std::strcmp(envNo4k, "1") == 0)
        ? kRearFormatsNo4KCount
        : (sizeof(kRearFormats) / sizeof(kRearFormats[0]));
    _rearDevice = [[Tb376fcCameraDeviceSource alloc]
        initWithName:@"TB376FC Rear Camera (OV13B10)"
            deviceID:[[NSUUID alloc] initWithUUIDString:@"A7376FC0-0002-4B15-8A80-0D4200000002"]
      legacyDeviceID:@"com.tb376fc.camera.rear.ov13b10"
            streamID:[[NSUUID alloc] initWithUUIDString:@"A7376FC0-0002-4B15-8A80-0D4200000201"]
           modelName:@"Lenovo TB376FC Rear 13MP (OV13B10)"
          sensorSlot:TB376FC_CAM_SLOT_REAR
            position:kTb376fcDevicePositionBack
         formatSpecs:kRearFormats
         formatCount:rearFmtCount
       syntheticMode:synthetic
allowSyntheticFallback:allowFallback
         preferMetal:preferMetal];

    // Register Rear before Front to mirror stock iPadOS built-in ordering (built-in_video:0=Back, :1=Front).
    // AVFCapture systemPreferredCamera still selects Front (position=2) by position, while
    // defaultDeviceWithMediaType:AVMediaTypeVideo and Code Scanner naturally prefer Rear (position=1).
    NSError *err = nil;
    if (!_rearDevice || ![_provider addDevice:_rearDevice.device error:&err]) {
        os_log_error(cam_log(), "[tb376fc-cam-ext] addDevice rear failed: %@", err);
        return nil;
    }
    if (!_frontDevice || ![_provider addDevice:_frontDevice.device error:&err]) {
        os_log_error(cam_log(), "[tb376fc-cam-ext] addDevice front failed: %@", err);
        return nil;
    }
    return self;
}

- (void)stopAllStreamsAndPowerOff {
    [_frontDevice.streamSource forceEmergencyStop];
    [_rearDevice.streamSource forceEmergencyStop];
}

- (BOOL)connectClient:(CMIOExtensionClient *)client error:(NSError * _Nullable * _Nullable)outError {
    (void)outError;
    os_log_info(cam_log(), "[tb376fc-cam-ext] connectClient pid=%d id=%@", client.pid, client.clientID);
    uvc_e2e_emitf(false, "uvc conn pid=%d n=%lu",
                  static_cast<int>(client.pid),
                  static_cast<unsigned long>(_provider.connectedClients.count));
    return YES;
}

- (void)disconnectClient:(CMIOExtensionClient *)client {
    os_log_info(cam_log(), "[tb376fc-cam-ext] disconnectClient pid=%d", client.pid);
    uvc_e2e_emitf(false, "uvc disc pid=%d n=%lu",
                  static_cast<int>(client.pid),
                  static_cast<unsigned long>(_provider.connectedClients.count));
    if (_provider.connectedClients.count == 0u) {
        [self stopAllStreamsAndPowerOff];
    }
}

- (NSSet<CMIOExtensionProperty> *)availableProperties {
    return [NSSet setWithObjects:
        CMIOExtensionPropertyProviderName,
        CMIOExtensionPropertyProviderManufacturer,
        nil];
}

- (nullable CMIOExtensionProviderProperties *)providerPropertiesForProperties:(NSSet<CMIOExtensionProperty> *)properties
                                                                        error:(NSError * _Nullable * _Nullable)outError {
    (void)outError;
    CMIOExtensionProviderProperties *props = [CMIOExtensionProviderProperties providerPropertiesWithDictionary:@{}];
    if ([properties containsObject:CMIOExtensionPropertyProviderName]) {
        props.name = @"TB376FC Native Camera Extension";
    }
    if ([properties containsObject:CMIOExtensionPropertyProviderManufacturer]) {
        props.manufacturer = @"Lenovo TB376FC (SM8735P Titan 975)";
    }
    return props;
}

- (BOOL)setProviderProperties:(CMIOExtensionProviderProperties *)providerProperties
                        error:(NSError * _Nullable * _Nullable)outError {
    (void)providerProperties;
    (void)outError;
    return YES;
}

@end

// ============================================================================
// Emergency Exit Cleanup & On-Device Self-Test Modes
// ============================================================================
static void tb376fc_atexit_poweroff(void) {
    if (g_activeProvider) {
        [g_activeProvider stopAllStreamsAndPowerOff];
    }
    if (g_osTransaction != nil) {
        g_osTransaction = nil;
    }
}

static int run_on_device_selftest(const char *mode, uint32_t numFrames, bool preferMetal, bool fullRange) {
    (void)pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
    @autoreleasepool {
        const bool isSynth = (std::strcmp(mode, "synthetic") == 0);
        Tb376fcCamIpcSensorSlot slot = TB376FC_CAM_SLOT_TPG;
        Tb376fcCamIpcModeId modeId = TB376FC_CAM_MODE_FULL_4X3;
        uint32_t outW = 640u, outH = 480u;
        if (std::strcmp(mode, "front") == 0) {
            slot = TB376FC_CAM_SLOT_FRONT;
            modeId = TB376FC_CAM_MODE_FULL_4X3;
            outW = TB376FC_CAM_IPC_FRONT_OUT_W;
            outH = TB376FC_CAM_IPC_FRONT_OUT_H;
        } else if (std::strcmp(mode, "rear") == 0) {
            slot = TB376FC_CAM_SLOT_REAR;
            modeId = TB376FC_CAM_MODE_CROP_16X9;
            outW = TB376FC_CAM_IPC_REAR_16X9_OUT_W;
            outH = TB376FC_CAM_IPC_REAR_16X9_OUT_H;
        } else if (std::strcmp(mode, "rear-4k") == 0) {
            slot = TB376FC_CAM_SLOT_REAR;
            modeId = TB376FC_CAM_MODE_CROP_16X9;
            outW = TB376FC_CAM_EXT_REAR_4K_OUT_W;
            outH = TB376FC_CAM_EXT_REAR_4K_OUT_H;
        } else if (std::strcmp(mode, "rear-4x3") == 0) {
            slot = TB376FC_CAM_SLOT_REAR;
            modeId = TB376FC_CAM_MODE_FULL_4X3;
            outW = TB376FC_CAM_EXT_REAR_4X3_OUT_W;
            outH = TB376FC_CAM_EXT_REAR_4X3_OUT_H;
        } else if (std::strcmp(mode, "tpg") == 0) {
            slot = TB376FC_CAM_SLOT_TPG;
            modeId = TB376FC_CAM_MODE_FULL_4X3;
            outW = 640u;
            outH = 480u;
        } else {
            outW = 1280u;
            outH = 720u;
        }

        const OSType pixFmt = fullRange
            ? kCVPixelFormatType_420YpCbCr8BiPlanarFullRange
            : kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange;
        Tb376fcMetalIspContext *isp = tb376fc_metal_isp_create(preferMetal);
        Tb376fcCamNv12PoolBudget selfBudget{};
        CVPixelBufferPoolRef pool = create_nv12_iosurface_pool(outW, outH, pixFmt, &selfBudget);
        CMVideoFormatDescriptionRef fdesc = create_nv12_format_desc(outW, outH, pixFmt);
        if (!pool || !fdesc) {
            std::fprintf(stderr, "[tb376fc-cam-ext] SELFTEST FAIL: CVPixelBufferPool/FormatDesc init failed\n");
            if (pool) CVPixelBufferPoolRelease(pool);
            if (fdesc) CFRelease(fdesc);
            tb376fc_metal_isp_destroy(isp);
            return 2;
        }

        Tb376fcCamIpcClient ipc{};
        tb376fc_cam_ipc_init(&ipc, nullptr);
        Tb376fcCamIpcOpenResp oresp{};
        if (!isSynth) {
            int orc = tb376fc_cam_ipc_open_stream(&ipc, slot, modeId, 30u, 0u, &oresp);
            if (orc != 0) {
                std::fprintf(stderr, "[tb376fc-cam-ext] SELFTEST FAIL: open_stream(%s) rc=%d\n", mode, orc);
                CVPixelBufferPoolRelease(pool);
                CFRelease(fdesc);
                tb376fc_metal_isp_destroy(isp);
                return 3;
            }
        }

        Tb376fcAwbState awb{};
        Tb376fcAeState ae{};
        Tb376fcAeConfig aeCfg{};
        Tb376fcAeSyncState aeSync{};
        Tb376fcAfState af{};
        Tb376fcCamAppliedLatch appliedLatch{};
        const bool openCb = isSynth || (slot == TB376FC_CAM_SLOT_TPG) ||
                            ((oresp.mode.flags & TB376FC_CAM_IPC_FLAG_COLOR_BAR) != 0u);
        tb376fc_awb_init_for_sensor(&awb, static_cast<uint32_t>(slot), openCb);
        configure_ae_for_slot(&aeCfg, slot, 0u);
        tb376fc_ae_init(&ae,
                        (slot == TB376FC_CAM_SLOT_REAR) ? 3088u : 2308u,
                        (slot == TB376FC_CAM_SLOT_REAR) ? 1984u : 1024u);
        tb376fc_ae_sync_init(&aeSync);
        tb376fc_af_init(&af, TB376FC_AF_DAC_DEFAULT);
        tb376fc_cam_applied_latch_reset(&appliedLatch);
        bool needAeSync = !isSynth;
        bool afSupported = (slot == TB376FC_CAM_SLOT_REAR) && !isSynth;
        uint32_t afConsecErrs = 0u;

        std::vector<uint8_t> synthBuf;
        std::vector<uint8_t> safeRawCopy;
        const uint32_t sW = 2560u, sH = 1440u, sStride = 3200u;
        if (isSynth) {
            synthBuf.resize(static_cast<size_t>(sStride) * sH);
        } else {
            const size_t fallbackBytes = (slot == TB376FC_CAM_SLOT_FRONT)
                ? TB376FC_CAM_IPC_FRONT_FRAME_BYTES
                : ((slot == TB376FC_CAM_SLOT_REAR)
                    ? ((modeId == TB376FC_CAM_MODE_FULL_4X3)
                        ? TB376FC_CAM_IPC_REAR_4X3_BYTES
                        : TB376FC_CAM_IPC_REAR_16X9_BYTES)
                    : TB376FC_CAM_IPC_TPG_FRAME_BYTES);
            const size_t initCopyBytes = tb376fc_isp_expected_raw_copy_bytes(
                oresp.mode.raw_frame_bytes, oresp.mode.raw_stride, oresp.mode.raw_height, fallbackBytes);
            if (initCopyBytes > 0u) {
                safeRawCopy.resize(initCopyBytes);
                (void)tb376fc_isp_prefault_buffer(safeRawCopy.data(), initCopyBytes, 0u);
            }
        }

        uint32_t okFrames = 0u, gpuFrames = 0u, surfaceOk = 0u, tornDrops = 0u;
        uint32_t deqErrs = 0u, poolErrs = 0u, ispErrs = 0u, cmioErrs = 0u;
        uint32_t aeWrites = 0u, afWrites = 0u, ispDone = 0u;
        OSStatus lastCmioStatus = noErr;
        uint64_t copyTotalNs = 0u, ispTotalNs = 0u, lastHostNs = 0u;
        uint8_t lastLuma = 0u;
        uint32_t firstChecksum = 0u, lastChecksum = 0u;
        NSDictionary *selfPoolAux = @{
            (id)kCVPixelBufferPoolAllocationThresholdKey: @(selfBudget.max_buffers),
        };
        const uint32_t maxAttempts = numFrames * 3u + 8u;

        for (uint32_t attempt = 0u; attempt < maxAttempts && okFrames < numFrames; ++attempt) {
            const uint8_t *rawPtr = nullptr;
            size_t rawBytes = 0u;
            uint32_t genBefore = 0u;
            Tb376fcCamIpcFrameMeta meta{};
            if (isSynth) {
                tb376fc_isp_generate_raw10_pattern(
                    synthBuf.data(), synthBuf.size(),
                    sW, sH, sStride, TB376FC_BAYER_RGGB, 64u, okFrames, 256u, 320u, 210u);
                rawPtr = synthBuf.data();
                rawBytes = synthBuf.size();
                meta.raw_width = sW;
                meta.raw_height = sH;
                meta.raw_stride = sStride;
                meta.bayer_order = TB376FC_CAM_BAYER_RGGB;
                meta.black_level = 64u;
            } else {
                int drc = tb376fc_cam_ipc_dequeue_frame(&ipc, 500u, 0u, &meta, &rawPtr, &rawBytes, &genBefore);
                if (drc != 0) {
                    if (tb376fc_cam_ipc_is_terminal_dequeue_error(drc)) break;
                    deqErrs += 1u;
                    usleep(2000);
                    continue;
                }
                tb376fc_cam_applied_latch_observe(&appliedLatch, meta.flags);
            }

            // Snapshot DMA ring slot via 4-stripe P-core copy and verify generation BEFORE pool/ISP
            // (matches runCaptureLoop so 4K GPU/CPU ISP never races kernel DMA slot reuse).
            const uint8_t *ispRawPtr = rawPtr;
            if (!isSynth) {
                if (safeRawCopy.size() < rawBytes) {
                    safeRawCopy.resize(rawBytes);
                }
                const uint64_t tCopy0 = monotonic_time_ns();
                tb376fc_isp_copy_raw_parallel(safeRawCopy.data(), rawPtr, rawBytes);
                const uint64_t tCopy1 = monotonic_time_ns();
                if (tCopy1 >= tCopy0) copyTotalNs += (tCopy1 - tCopy0);
                if (!tb376fc_cam_ipc_verify_slot_gen(&ipc, meta.slot_index, genBefore)) {
                    tornDrops += 1u;
                    continue;
                }
                ispRawPtr = safeRawCopy.data();
            }

            const CMTime rawHostPts = CMClockGetTime(CMClockGetHostTimeClock());
            uint64_t hostNs = CMTIME_IS_VALID(rawHostPts)
                ? static_cast<uint64_t>(CMTimeConvertScale(rawHostPts, 1000000000, kCMTimeRoundingMethod_Default).value)
                : monotonic_time_ns();
            if (hostNs <= lastHostNs) {
                hostNs = lastHostNs + 1ULL;
            }
            lastHostNs = hostNs;
            const CMTime hostPts = CMTimeMake(static_cast<int64_t>(hostNs), 1000000000);

            CVPixelBufferRef pb = nullptr;
            if (CVPixelBufferPoolCreatePixelBufferWithAuxAttributes(
                    kCFAllocatorDefault, pool, (__bridge CFDictionaryRef)selfPoolAux, &pb) != kCVReturnSuccess || !pb) {
                poolErrs += 1u;
                continue;
            }
            const bool hasIoSurf = (CVPixelBufferGetIOSurface(pb) != nullptr);
            CVPixelBufferLockBaseAddress(pb, 0);
            uint8_t *yPtr = static_cast<uint8_t *>(CVPixelBufferGetBaseAddressOfPlane(pb, 0));
            uint8_t *uvPtr = static_cast<uint8_t *>(CVPixelBufferGetBaseAddressOfPlane(pb, 1));
            const size_t yStride = CVPixelBufferGetBytesPerRowOfPlane(pb, 0);
            const size_t uvStride = CVPixelBufferGetBytesPerRowOfPlane(pb, 1);

            const bool frameCb = isSynth || (slot == TB376FC_CAM_SLOT_TPG) ||
                                 ((meta.flags & TB376FC_CAM_IPC_FLAG_COLOR_BAR) != 0u);
            Tb376fcIspParams ip{};
            ip.raw_width = meta.raw_width;
            ip.raw_height = meta.raw_height;
            ip.raw_stride = meta.raw_stride;
            ip.raw_packing = TB376FC_ISP_RAW_MIPI10;
            ip.bayer_order = static_cast<Tb376fcBayerOrder>(meta.bayer_order & 3u);
            ip.demosaic_mode = TB376FC_DEMOSAIC_AUTO;
            ip.out_width = outW;
            ip.out_height = outH;
            ip.y_stride = static_cast<uint32_t>(yStride);
            ip.uv_stride = static_cast<uint32_t>(uvStride);
            ip.black_level = static_cast<uint16_t>(meta.black_level > 0u ? meta.black_level : 64u);
            ip.awb_gain_r_q8 = frameCb ? 256u : awb.gain_r_q8;
            ip.awb_gain_g_q8 = frameCb ? 256u : awb.gain_g_q8;
            ip.awb_gain_b_q8 = frameCb ? 256u : awb.gain_b_q8;
            ip.digital_gain_q8 = 256u;
            ip.flip_y = (slot == TB376FC_CAM_SLOT_FRONT);
            ip.full_range = fullRange;
            tb376fc_isp_default_ccm(static_cast<uint32_t>(slot), frameCb, ip.ccm_q10, &ip.ccm_enable);

            Tb376fcIspStats stats{};
            bool usedGpu = false;
            const uint64_t tIsp0 = monotonic_time_ns();
            int rc = tb376fc_metal_isp_process(
                isp, &ip, ispRawPtr, rawBytes,
                yPtr, yStride * outH, uvPtr, uvStride * (outH / 2u),
                &stats, &usedGpu);
            const uint64_t tIsp1 = monotonic_time_ns();
            if (rc == 0 && tIsp1 >= tIsp0) {
                ispTotalNs += (tIsp1 - tIsp0);
                ispDone += 1u;
            }

            uint32_t csum = 0u;
            if (rc == 0) {
                for (uint32_t y = 0u; y < outH; y += 16u) {
                    const uint8_t *row = yPtr + static_cast<size_t>(y) * yStride;
                    for (uint32_t x = 0u; x < outW; x += 16u) {
                        csum = (csum * 33u) ^ row[x];
                    }
                }
            } else {
                ispErrs += 1u;
            }
            CVPixelBufferUnlockBaseAddress(pb, 0);

            if (rc == 0) {
                if (okFrames == 0u) firstChecksum = csum;
                lastChecksum = csum;
                lastLuma = stats.mean_luma;
                if (usedGpu) gpuFrames += 1u;

                if (needAeSync && meta.exposure_lines > 0u && meta.gain_x256 >= 256u) {
                    const uint32_t syncExp = std::clamp<uint32_t>(
                        meta.exposure_lines, aeCfg.min_exposure_lines, aeCfg.max_exposure_lines);
                    const uint16_t syncGain = static_cast<uint16_t>(std::clamp<uint32_t>(
                        meta.gain_x256, aeCfg.min_gain_q8, aeCfg.max_gain_q8));
                    tb376fc_ae_init(&ae, syncExp, syncGain);
                    tb376fc_ae_sync_init(&aeSync);
                    appliedLatch.ae_applied = false;
                    needAeSync = false;
                }
                if (isSynth || !frameCb) {
                    tb376fc_awb_update(&awb, &stats);
                }
                if (!isSynth && !frameCb) {
                    const bool aeApplied = tb376fc_cam_applied_latch_take_ae(&appliedLatch, meta.flags);
                    if (tb376fc_ae_sync_can_update(&aeSync, aeApplied)) {
                        const Tb376fcAeState prevAe = ae;
                        if (tb376fc_ae_update_ex(&ae, &aeCfg, stats.mean_luma, stats.highlight_permille)) {
                            Tb376fcCamIpcAeGainResp aeResp{};
                            if (tb376fc_cam_ipc_set_ae_gain(&ipc, ae.exposure_lines, ae.gain_q8, &aeResp) == 0) {
                                tb376fc_ae_sync_on_write(&aeSync);
                                appliedLatch.ae_applied = false;
                                aeWrites += 1u;
                                if (aeResp.applied_exposure_lines > 0u) ae.exposure_lines = aeResp.applied_exposure_lines;
                                if (aeResp.applied_gain_x256 >= 256u) ae.gain_q8 = static_cast<uint16_t>(aeResp.applied_gain_x256);
                            } else {
                                ae = prevAe;
                            }
                        }
                    }
                    if (afSupported) {
                        const bool focusApplied = tb376fc_cam_applied_latch_take_focus(&appliedLatch, meta.flags);
                        const Tb376fcAfState prevAf = af;
                        uint32_t nextDac = af.cur_dac;
                        if (tb376fc_af_update_synced(&af, stats.mean_luma, aeCfg.target_luma,
                                                     stats.focus_score, focusApplied, &nextDac)) {
                            Tb376fcCamIpcFocusResp fResp{};
                            const int frc = tb376fc_cam_ipc_set_focus(&ipc, nextDac, 0u, &fResp);
                            if (tb376fc_af_should_disable_on_error(frc, fResp.vcm_ready, &afConsecErrs)) {
                                afSupported = false;
                            } else if (frc == 0) {
                                afWrites += 1u;
                            } else {
                                af = prevAf;
                            }
                        }
                    }
                } else {
                    tb376fc_ae_update_ex(&ae, &aeCfg, stats.mean_luma, stats.highlight_permille);
                }

                // Propagate BT.709 color & chroma-location attachments matching fdesc extensions
                // (required by CMIOSampleBufferCreateForImageBuffer; otherwise fails with -12737).
                attach_bt709_to_pixel_buffer(pb);
                CMSampleTimingInfo timing{};
                timing.duration = CMTimeMake(1, 30);
                timing.presentationTimeStamp = hostPts;
                timing.decodeTimeStamp = kCMTimeInvalid;
                const CMIOExtensionStreamDiscontinuityFlags disc = (okFrames == 0u)
                    ? CMIOExtensionStreamDiscontinuityFlagTime
                    : CMIOExtensionStreamDiscontinuityFlagNone;
                CMSampleBufferRef sbuf = nullptr;
                OSStatus sst = CMIOSampleBufferCreateForImageBuffer(
                    kCFAllocatorDefault, pb, fdesc, &timing, okFrames, static_cast<uint32_t>(disc), &sbuf);
                if (sst == noErr && sbuf) {
                    if (hasIoSurf) surfaceOk += 1u;
                    okFrames += 1u;
                    CFRelease(sbuf);
                } else {
                    cmioErrs += 1u;
                    lastCmioStatus = sst;
                }
            }
            CVPixelBufferRelease(pb);
        }

        uint32_t auditOff = isSynth ? 1u : 0u;
        if (!isSynth) {
            Tb376fcCamIpcCloseResp cresp{};
            tb376fc_cam_ipc_close_stream(&ipc, &cresp);
            auditOff = cresp.audit_all_off;
        }

        const bool pass = (okFrames == numFrames) && (surfaceOk == numFrames) &&
                          (lastLuma >= 20u && lastLuma <= 235u) &&
                          (numFrames < 2u || firstChecksum != lastChecksum || !isSynth) &&
                          (auditOff == 1u);
        const double avgCopyMs = (ispDone > 0u) ? (static_cast<double>(copyTotalNs) / (static_cast<double>(ispDone) * 1e6)) : 0.0;
        const double avgIspMs = (ispDone > 0u) ? (static_cast<double>(ispTotalNs) / (static_cast<double>(ispDone) * 1e6)) : 0.0;

        std::printf("[tb376fc-cam-ext] SELFTEST %s mode=%s %ux%u pool=%u..%u backend=%s frames=%u/%u gpu=%u iosurf=%u torn=%u deq_err=%u pool_err=%u isp_err=%u cmio_err=%u(%d) copy_ms=%.2f isp_ms=%.2f luma=%u awb=(%u,%u,%u) ae_wr=%u af=(st=%u,dac=%u,wr=%u) off=%u\n",
                    pass ? "PASS" : "FAIL",
                    mode,
                    outW, outH,
                    selfBudget.min_buffers, selfBudget.max_buffers,
                    tb376fc_metal_isp_backend_name(isp),
                    okFrames, numFrames, gpuFrames, surfaceOk, tornDrops,
                    deqErrs, poolErrs, ispErrs, cmioErrs, static_cast<int>(lastCmioStatus),
                    avgCopyMs, avgIspMs,
                    static_cast<unsigned>(lastLuma),
                    static_cast<unsigned>(awb.gain_r_q8),
                    static_cast<unsigned>(awb.gain_g_q8),
                    static_cast<unsigned>(awb.gain_b_q8),
                    aeWrites,
                    static_cast<unsigned>(af.phase),
                    static_cast<unsigned>(af.cur_dac),
                    afWrites,
                    auditOff);

        CVPixelBufferPoolRelease(pool);
        CFRelease(fdesc);
        tb376fc_metal_isp_destroy(isp);
        return pass ? 0 : 1;
    }
}

int main(int argc, const char *argv[]) {
    signal(SIGPIPE, SIG_IGN);
    bool selftest = false;
    bool probeCmio = false;
    bool synthetic = false;
    bool allowFallback = false;
    bool preferMetal = true;
    bool selfFullRange = false;
    const char *selfMode = "synthetic";
    uint32_t selfFrames = 8u;

    if (const char *envSyn = std::getenv("TB376FC_CAM_SYNTHETIC")) {
        if (std::strcmp(envSyn, "1") == 0) synthetic = true;
    }
    if (const char *envFb = std::getenv("TB376FC_CAM_FALLBACK_SYNTHETIC")) {
        if (std::strcmp(envFb, "1") == 0) allowFallback = true;
    }

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--selftest") == 0) {
            selftest = true;
        } else if (std::strcmp(argv[i], "--probe-cmio") == 0) {
            probeCmio = true;
        } else if (std::strcmp(argv[i], "--synthetic") == 0) {
            synthetic = true;
            selfMode = "synthetic";
        } else if (std::strcmp(argv[i], "--tpg") == 0) {
            selfMode = "tpg";
        } else if (std::strcmp(argv[i], "--front") == 0) {
            selfMode = "front";
        } else if (std::strcmp(argv[i], "--rear") == 0) {
            selfMode = "rear";
        } else if (std::strcmp(argv[i], "--rear-4k") == 0) {
            selfMode = "rear-4k";
        } else if (std::strcmp(argv[i], "--rear-4x3") == 0) {
            selfMode = "rear-4x3";
        } else if (std::strcmp(argv[i], "--cpu") == 0) {
            preferMetal = false;
        } else if (std::strcmp(argv[i], "--420f") == 0) {
            selfFullRange = true;
        } else if (std::strcmp(argv[i], "--fallback-synthetic") == 0) {
            allowFallback = true;
        } else if (std::strcmp(argv[i], "--frames") == 0 && i + 1 < argc) {
            int n = std::atoi(argv[++i]);
            if (n > 0 && n <= 300) selfFrames = static_cast<uint32_t>(n);
        }
    }

    if (selftest) {
        return run_on_device_selftest(selfMode, selfFrames, preferMetal, selfFullRange);
    }

    @autoreleasepool {
        dispatch_queue_t q = dispatch_queue_create("com.apple.cmio.uvcassistantextension.client", DISPATCH_QUEUE_SERIAL);
        Tb376fcCameraProviderSource *providerSource =
            [[Tb376fcCameraProviderSource alloc] initWithQueue:q
                                                 syntheticMode:synthetic
                                         allowSyntheticFallback:allowFallback
                                                   preferMetal:preferMetal];
        if (!providerSource) {
            std::fprintf(stderr, "[tb376fc-cam-ext] FATAL: failed to construct CMIOExtensionProviderSource\n");
            return 1;
        }

        if (probeCmio) {
            NSArray<CMIOExtensionDevice *> *devs = providerSource.provider.devices;
            std::printf("[tb376fc-cam-ext] PROBE_CMIO PASS devices=%lu front_fmts=%lu rear_fmts=%lu\n",
                        static_cast<unsigned long>(devs.count),
                        static_cast<unsigned long>(providerSource.frontDevice.streamSource.formats.count),
                        static_cast<unsigned long>(providerSource.rearDevice.streamSource.formats.count));
            return (devs.count == 2u) ? 0 : 1;
        }

        // Early startup breadcrumb BEFORE 0 mW IPC probe:
        // Probe sysctlbyname directly first; if blocked by builtin UVCAssistant Seatbelt profile
        // (sys_rc != 0 && sys_rc != -ENOENT), latch IPC fallback and report exact sys_rc via sel=6.
        {
            char initLine[160];
            std::snprintf(initLine, sizeof(initLine), "uvc init pid=%d uid=%u devs=%lu",
                          static_cast<int>(getpid()),
                          static_cast<unsigned>(getuid()),
                          static_cast<unsigned long>(providerSource.provider.devices.count));
            int sysRc = tb376fc_e2e_emit_line(initLine, true);
            if (sysRc != 0 && sysRc != -ENOENT) {
                g_useIpcE2eLog.store(true);
                char initFb[160];
                std::snprintf(initFb, sizeof(initFb), "uvc init pid=%d uid=%u sys_rc=%d devs=%lu",
                              static_cast<int>(getpid()),
                              static_cast<unsigned>(getuid()),
                              sysRc,
                              static_cast<unsigned long>(providerSource.provider.devices.count));
                (void)tb376fc_cam_ipc_e2e_log(nullptr, initFb);
            }
        }

        // One-shot strict 0 mW startup probe (IOServiceOpen + SEL_SET_MODE + IOServiceClose):
        // verifies live Tb376fcCameraService IPC ABI without powering on sensors, and produces
        // an auditable kernel attach event in unattended USB-DBG boot logs.
        int probeRc = 0;
        if (!synthetic) {
            Tb376fcCamIpcModeResp probeResp{};
            probeRc = tb376fc_cam_ipc_probe_zero_power(nullptr, &probeResp);
            os_log_info(cam_log(), "[tb376fc-cam-ext] startup 0mW probe rc=%d abi=0x%x front=%ux%u",
                        probeRc, probeResp.abi_version,
                        probeResp.mode.raw_width, probeResp.mode.raw_height);
        }
        uvc_e2e_emitf(true, "uvc probe pid=%d prc=%d",
                      static_cast<int>(getpid()), probeRc);

        // Hold an os_transaction while our 2 camera devices are published so launchd's
        // EnablePressuredExit=true on com.apple.cmio.uvcassistantextension does not idle-kill us.
        g_osTransaction = os_transaction_create("com.apple.cmio.uvcassistantextension.devices");

        g_activeProvider = providerSource;
        std::atexit(tb376fc_atexit_poweroff);

        [CMIOExtensionProvider ignoreSIGTERM];
        signal(SIGTERM, SIG_IGN);
        signal(SIGINT, SIG_IGN);

        dispatch_source_t sigTermSrc = dispatch_source_create(DISPATCH_SOURCE_TYPE_SIGNAL, SIGTERM, 0, q);
        dispatch_source_set_event_handler(sigTermSrc, ^{
            os_log_info(cam_log(), "[tb376fc-cam-ext] SIGTERM received: stopping streams & powering off");
            uvc_e2e_emitf(false, "uvc exit sig=15 pid=%d", static_cast<int>(getpid()));
            [providerSource stopAllStreamsAndPowerOff];
            [CMIOExtensionProvider stopServiceWithProvider:providerSource.provider];
            g_osTransaction = nil;
            _exit(0);
        });
        dispatch_resume(sigTermSrc);

        dispatch_source_t sigIntSrc = dispatch_source_create(DISPATCH_SOURCE_TYPE_SIGNAL, SIGINT, 0, q);
        dispatch_source_set_event_handler(sigIntSrc, ^{
            os_log_info(cam_log(), "[tb376fc-cam-ext] SIGINT received: stopping streams & powering off");
            uvc_e2e_emitf(false, "uvc exit sig=2 pid=%d", static_cast<int>(getpid()));
            [providerSource stopAllStreamsAndPowerOff];
            [CMIOExtensionProvider stopServiceWithProvider:providerSource.provider];
            g_osTransaction = nil;
            _exit(0);
        });
        dispatch_resume(sigIntSrc);

        // Verify live NSBundle.mainBundle Info.plist + proc_pidinfo(PROC_PIDUNIQIDENTIFIERINFO)
        // which CMIOExtensionProviderServer init/start checks silently.
        int uuidRc = -999;
        using FnProcPidInfo = int (*)(int, int, uint64_t, void *, int);
        FnProcPidInfo fnPidInfo = reinterpret_cast<FnProcPidInfo>(dlsym(RTLD_DEFAULT, "proc_pidinfo"));
        if (fnPidInfo) {
            uint8_t ubuf[56] = {0};
            errno = 0;
            int r = fnPidInfo(static_cast<int>(getpid()), 17 /* PROC_PIDUNIQIDENTIFIERINFO */, 1u, ubuf, 56);
            uuidRc = (r < 0) ? (errno ? -errno : -1) : r;
        }

        NSBundle *mb = [NSBundle mainBundle];
        NSString *bid = mb.bundleIdentifier ?: @"nil";
        NSString *bpath = mb.bundlePath ?: @"nil";
        id cmioDict = [mb objectForInfoDictionaryKey:@"CMIOExtension"];
        NSString *machSvc = ([cmioDict isKindOfClass:[NSDictionary class]] && cmioDict[@"CMIOExtensionMachServiceName"])
                                ? [cmioDict[@"CMIOExtensionMachServiceName"] description]
                                : @"nil";
        uvc_e2e_emitf(true, "uvc start pid=%d uuid_rc=%d txn=%d bid=%s",
                      static_cast<int>(getpid()),
                      uuidRc, (g_osTransaction != nil) ? 1 : 0,
                      bid.UTF8String ? bid.UTF8String : "nil");
        uvc_e2e_emitf(true, "uvc cfg mach=%s bp=%s",
                      machSvc.UTF8String ? machSvc.UTF8String : "nil",
                      tail_cstr(bpath.UTF8String, 48u));

        os_log_info(cam_log(), "[tb376fc-cam-ext] starting CMIOExtensionProvider (bundle=com.apple.cmio.uvcassistantextension, 2 devices: Front GC08A8, Rear OV13B10, synthetic=%d, txn=%d)",
                    synthetic ? 1 : 0, (g_osTransaction != nil) ? 1 : 0);
        @try {
            [CMIOExtensionProvider startServiceWithProvider:providerSource.provider];
        } @catch (NSException *ex) {
            uvc_e2e_emitf(true, "uvc start_exc %s: %s",
                          ex.name.UTF8String ? ex.name.UTF8String : "?",
                          ex.reason.UTF8String ? ex.reason.UTF8String : "?");
            @throw;
        }

        int srvOk = -1;
        int srvDaemon = -1;
        Class srvCls = NSClassFromString(@"CMIOExtensionProviderServer");
        SEL selShared = NSSelectorFromString(@"sharedServer");
        if (srvCls && [srvCls respondsToSelector:selShared]) {
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Warc-performSelector-leaks"
            id srv = [srvCls performSelector:selShared];
#pragma clang diagnostic pop
            srvOk = (srv != nil) ? 1 : 0;
            SEL selDaemon = NSSelectorFromString(@"internalDaemon");
            if (srv && [srv respondsToSelector:selDaemon]) {
                BOOL (*fnBool)(id, SEL) = reinterpret_cast<BOOL (*)(id, SEL)>(objc_msgSend);
                srvDaemon = fnBool(srv, selDaemon) ? 1 : 0;
            }
        }
        uvc_e2e_emitf(true, "uvc started pid=%d srv=%d(d=%d)",
                      static_cast<int>(getpid()), srvOk, srvDaemon);

        // One-shot 15s post-start heartbeat proving dispatch_main() is live & client count
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, static_cast<int64_t>(15) * NSEC_PER_SEC), q, ^{
            uvc_e2e_emitf(false, "uvc alive pid=%d cli=%lu devs=%lu",
                          static_cast<int>(getpid()),
                          static_cast<unsigned long>(providerSource.provider.connectedClients.count),
                          static_cast<unsigned long>(providerSource.provider.devices.count));
        });
        dispatch_main();
    }
    return 0;
}
