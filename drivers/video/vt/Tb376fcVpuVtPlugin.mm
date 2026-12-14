/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Apple iPadOS 27 VideoToolbox hardware decoder plugin backed by Qualcomm
 * Iris 3.3 VPU (`Tb376fcIrisVpuService` / `Tb376fcIrisVpuUserClient`).
 *
 * Implements the native iPadOS 27.0.1 (24A446) CoreMedia CMBaseObject and
 * VideoToolbox VTVideoDecoder binary ABI (including arm64e address-diversified
 * pointer authentication discriminators) and exports `H8Register()` for
 * automatic discovery from `/System/Library/VideoDecoders/H8.videodecoder`
 * inside `videocodecd` and sandboxed applications.
 */
#include "Tb376fcVpuVtPlugin.h"
#include "Tb376fcVpuVtCore.h"

#if defined(__APPLE__)

#include <CoreFoundation/CoreFoundation.h>
#include <CoreMedia/CoreMedia.h>
#include <CoreVideo/CoreVideo.h>
#include <IOSurface/IOSurfaceRef.h>
#include <VideoToolbox/VideoToolbox.h>
#include <pthread.h>

#if defined(__has_feature)
#if __has_feature(ptrauth_calls)
#include <ptrauth.h>
#define TB376FC_VT_PTRAUTH_DATA(disc) __ptrauth(ptrauth_key_asda, 1, disc)
#define TB376FC_VT_PTRAUTH_FUNC(disc) __ptrauth(ptrauth_key_asia, 1, disc)
#endif
#endif

#ifndef TB376FC_VT_PTRAUTH_DATA
#define TB376FC_VT_PTRAUTH_DATA(disc)
#define TB376FC_VT_PTRAUTH_FUNC(disc)
#endif

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#define TB376FC_VT_EXPORT __attribute__((visibility("default")))

/* ========================================================================== */
/* CoreMedia CMBaseObject & VideoToolbox Private Plugin SPI (24A446 arm64e)   */
/* ========================================================================== */

typedef struct OpaqueCMBaseObject *CMBaseObjectRef;
typedef struct OpaqueCMBaseClassID *CMBaseClassID;
typedef struct OpaqueVTDecoderSession *VTDecoderSessionRef;
typedef struct OpaqueVTVideoDecoder *VTVideoDecoderRef;

/* 3-argument standard factory used by VTRegisterVideoDecoderWithInfo() */
typedef OSStatus (*VTVideoDecoderFactoryFunction)(
    CMVideoCodecType codecType,
    CFAllocatorRef allocator,
    VTVideoDecoderRef *decoderOut);

/* CoreMedia CMBaseVTable (version 1, 0x60 bytes, arm64e PAC discriminators
 * verified against 24A446 CoreMedia.framework) */
typedef struct Tb376fcCmBaseVTable {
    size_t version;
    size_t derivedStorageSize;
    Boolean (* TB376FC_VT_PTRAUTH_FUNC(0x201c) equal)(CMBaseObjectRef, CMBaseObjectRef);
    void (* TB376FC_VT_PTRAUTH_FUNC(0x3af8) invalidate)(CMBaseObjectRef);
    void (* TB376FC_VT_PTRAUTH_FUNC(0x5680) finalize)(CMBaseObjectRef);
    CFStringRef (* TB376FC_VT_PTRAUTH_FUNC(0xf18e) copyDebugDescription)(CMBaseObjectRef);
    OSStatus (* TB376FC_VT_PTRAUTH_FUNC(0x9725) copyProperty)(
        CMBaseObjectRef, CFStringRef, CFAllocatorRef, void *);
    OSStatus (* TB376FC_VT_PTRAUTH_FUNC(0x2724) setProperty)(
        CMBaseObjectRef, CFStringRef, CFTypeRef);
    uintptr_t reserved[4];
} Tb376fcCmBaseVTable;

/* VideoToolbox VTVideoDecoderVTable (version 2, arm64e PAC discriminators
 * verified against 24A446 VideoToolbox.framework) */
typedef struct Tb376fcVtDecoderVTable {
    size_t version;
    OSStatus (* TB376FC_VT_PTRAUTH_FUNC(0x7be9) startSession)(
        VTVideoDecoderRef decoder,
        VTDecoderSessionRef session,
        CMVideoFormatDescriptionRef formatDescription);
    OSStatus (* TB376FC_VT_PTRAUTH_FUNC(0xaf83) decodeFrame)(
        VTVideoDecoderRef decoder,
        void *sourceFrameRefCon,
        CMSampleBufferRef sampleBuffer,
        VTDecodeFrameFlags decodeFlags,
        VTDecodeInfoFlags *infoFlagsOut);
    OSStatus (* TB376FC_VT_PTRAUTH_FUNC(0x50eb) copySupportedPropertyDictionary)(
        VTVideoDecoderRef decoder,
        CFDictionaryRef *supportedPropertiesOut);
    OSStatus (* TB376FC_VT_PTRAUTH_FUNC(0x2568) setProperties)(
        VTVideoDecoderRef decoder,
        CFDictionaryRef propertyDictionary);
    OSStatus (* TB376FC_VT_PTRAUTH_FUNC(0xb0f8) copySerializableProperties)(
        VTVideoDecoderRef decoder,
        CFDictionaryRef *propertiesOut);
    Boolean (* TB376FC_VT_PTRAUTH_FUNC(0x3f3c) canAcceptFormatDescription)(
        VTVideoDecoderRef decoder,
        CMVideoFormatDescriptionRef newFormatDescription);
    OSStatus (* TB376FC_VT_PTRAUTH_FUNC(0xbfc3) finishDelayedFrames)(
        VTVideoDecoderRef decoder);
} Tb376fcVtDecoderVTable;

typedef struct Tb376fcCmBaseClass {
    size_t version;
    const Tb376fcCmBaseVTable * TB376FC_VT_PTRAUTH_DATA(0xb911) baseVTable;
    const Tb376fcVtDecoderVTable * TB376FC_VT_PTRAUTH_DATA(0x2356) decoderVTable;
} Tb376fcCmBaseClass;

extern "C" {
extern const CFStringRef kVTVideoDecoder_CodecTypeKey __attribute__((weak_import));
extern const CFStringRef kVTVideoDecoder_IsHardwareAccelerated __attribute__((weak_import));
extern const CFStringRef kVTVideoDecoder_AllowSandboxedDecode __attribute__((weak_import));
extern const CFStringRef kVTVideoDecoderInfo_Rating __attribute__((weak_import));
extern const CFStringRef kVTVideoDecoderInfo_MaxDecodeLevel __attribute__((weak_import));

extern OSStatus CMDerivedObjectCreate(
    CFAllocatorRef allocator,
    const Tb376fcCmBaseClass *derivedClass,
    CMBaseClassID baseClassID,
    CMBaseObjectRef *objectOut) __attribute__((weak_import));

extern void *CMBaseObjectGetDerivedStorage(
    CMBaseObjectRef object) __attribute__((weak_import));

extern CMBaseClassID VTVideoDecoderGetClassID(void) __attribute__((weak_import));

extern CMBaseObjectRef VTVideoDecoderGetCMBaseObject(
    VTVideoDecoderRef decoder) __attribute__((weak_import));

extern OSStatus VTRegisterVideoDecoderWithInfo(
    CMVideoCodecType codecType,
    CFDictionaryRef info,
    VTVideoDecoderFactoryFunction factory) __attribute__((weak_import));

extern OSStatus VTDecoderSessionSetPixelBufferAttributes(
    VTDecoderSessionRef session,
    CFDictionaryRef pixelBufferAttributes) __attribute__((weak_import));

extern OSStatus VTDecoderSessionCreatePixelBuffer(
    VTDecoderSessionRef session,
    void *sourceFrameRefCon,
    CVPixelBufferRef *pixelBufferOut) __attribute__((weak_import));

extern OSStatus VTDecoderSessionEmitDecodedFrame(
    VTDecoderSessionRef session,
    void *sourceFrameRefCon,
    OSStatus status,
    VTDecodeInfoFlags infoFlags,
    CVPixelBufferRef imageBuffer) __attribute__((weak_import));

typedef uint32_t tb376fc_io_object_t;
extern CFMutableDictionaryRef IOServiceMatching(const char *name);
extern tb376fc_io_object_t IOServiceGetMatchingService(uint32_t mainPort, CFDictionaryRef matching);
extern CFTypeRef IORegistryEntryCreateCFProperty(
    tb376fc_io_object_t entry,
    CFStringRef key,
    CFAllocatorRef allocator,
    uint32_t options);
extern int32_t IOObjectRelease(tb376fc_io_object_t object);
}

/* ========================================================================== */
/* Derived Storage for CMBaseObject-backed VTVideoDecoder                     */
/* ========================================================================== */

struct Tb376fcVtPluginInstance {
    CMVideoCodecType registeredCodec;
    VTDecoderSessionRef vtSession;
    CMVideoFormatDescriptionRef formatDesc;
    Tb376fcVtDecoder core;
    uint8_t *sampleCopyBuf;
    size_t sampleCopyCap;
    bool realTimeHint;
    pthread_mutex_t lock;
    bool lockInit;
};

namespace {

struct InstanceLockGuard {
    Tb376fcVtPluginInstance *inst;
    explicit InstanceLockGuard(Tb376fcVtPluginInstance *p) : inst(p) {
        if (inst && inst->lockInit) pthread_mutex_lock(&inst->lock);
    }
    ~InstanceLockGuard() {
        if (inst && inst->lockInit) pthread_mutex_unlock(&inst->lock);
    }
    InstanceLockGuard(const InstanceLockGuard &) = delete;
    InstanceLockGuard &operator=(const InstanceLockGuard &) = delete;
};

static Tb376fcVtPluginInstance *storageFromBase(CMBaseObjectRef obj) {
    if (!obj || CMBaseObjectGetDerivedStorage == nullptr) return nullptr;
    return static_cast<Tb376fcVtPluginInstance *>(CMBaseObjectGetDerivedStorage(obj));
}

static Tb376fcVtPluginInstance *storageFromDecoder(VTVideoDecoderRef dec) {
    if (!dec || VTVideoDecoderGetCMBaseObject == nullptr) return nullptr;
    return storageFromBase(VTVideoDecoderGetCMBaseObject(dec));
}

static OSStatus errnoToOSStatus(int err) {
    switch (err) {
        case 0:
            return noErr;
        case -EINVAL:
        case -ERANGE:
            return kVTParameterErr;
        case -ENOTSUP:
            return kVTVideoDecoderUnsupportedDataFormatErr;
        case -EBADMSG:
        case -EMSGSIZE:
            return kVTVideoDecoderBadDataErr;
        case -ENOMEM:
            return kVTAllocationFailedErr;
        case -ENODEV:
        case -ENOTCONN:
            return kVTVideoDecoderNotAvailableNowErr;
        default:
            return kVTVideoDecoderMalfunctionErr;
    }
}

static bool extractFormatConfig(
    CMVideoFormatDescriptionRef fmtDesc,
    Tb376fcVtDecoderConfig *outCfg,
    Tb376fcVtParamSetSlice *psStorage,
    uint32_t psCapacity) {
    if (!fmtDesc || !outCfg || !psStorage || psCapacity == 0u) return false;
    memset(outCfg, 0, sizeof(*outCfg));

    const FourCharCode codec = CMFormatDescriptionGetMediaSubType(fmtDesc);
    if (codec != kCMVideoCodecType_H264 && codec != kCMVideoCodecType_HEVC) {
        return false;
    }

    const CMVideoDimensions dims = CMVideoFormatDescriptionGetDimensions(fmtDesc);
    if (dims.width <= 0 || dims.height <= 0 ||
        !tb376fc_vt_dims_supported(static_cast<uint32_t>(dims.width), static_cast<uint32_t>(dims.height))) {
        return false;
    }

    /* Fail closed on >8-bit streams advertised via CoreMedia format extensions. */
    CFTypeRef bitsPerComp = CMFormatDescriptionGetExtension(
        fmtDesc, kCMFormatDescriptionExtension_BitsPerComponent);
    if (bitsPerComp != nullptr && CFGetTypeID(bitsPerComp) == CFNumberGetTypeID()) {
        int32_t bpc = 8;
        if (CFNumberGetValue(static_cast<CFNumberRef>(bitsPerComp), kCFNumberSInt32Type, &bpc) &&
            bpc > 8) {
            return false;
        }
    }

    /* Detect video-range ('420v') vs full-range ('420f') from format extension. */
    uint32_t outputFmt = TB376FC_VT_PIXEL_FMT_420V;
    CFTypeRef fullRange = CMFormatDescriptionGetExtension(
        fmtDesc, kCMFormatDescriptionExtension_FullRangeVideo);
    if (fullRange != nullptr && CFGetTypeID(fullRange) == CFBooleanGetTypeID() &&
        CFBooleanGetValue(static_cast<CFBooleanRef>(fullRange))) {
        outputFmt = TB376FC_VT_PIXEL_FMT_420F;
    }

    size_t psCount = 0u;
    int nalLenSize = 4;
    OSStatus st = noErr;
    if (codec == kCMVideoCodecType_H264) {
        st = CMVideoFormatDescriptionGetH264ParameterSetAtIndex(
            fmtDesc, 0u, nullptr, nullptr, &psCount, &nalLenSize);
    } else {
        st = CMVideoFormatDescriptionGetHEVCParameterSetAtIndex(
            fmtDesc, 0u, nullptr, nullptr, &psCount, &nalLenSize);
    }
    if (st != noErr || (nalLenSize != 1 && nalLenSize != 2 && nalLenSize != 4)) {
        return false;
    }

    uint32_t extracted = 0u;
    for (size_t i = 0u; i < psCount && extracted < psCapacity; ++i) {
        const uint8_t *ptr = nullptr;
        size_t sz = 0u;
        OSStatus pst = (codec == kCMVideoCodecType_H264)
            ? CMVideoFormatDescriptionGetH264ParameterSetAtIndex(fmtDesc, i, &ptr, &sz, nullptr, nullptr)
            : CMVideoFormatDescriptionGetHEVCParameterSetAtIndex(fmtDesc, i, &ptr, &sz, nullptr, nullptr);
        if (pst == noErr && ptr != nullptr && sz > 0u) {
            psStorage[extracted].data = ptr;
            psStorage[extracted].bytes = sz;
            extracted += 1u;
        }
    }

    /* Validate SPS/PPS/VPS profile, 8-bit 4:2:0 chroma, progressive, and <=4K fail-closed. */
    Tb376fcVtStreamInfo streamInfo{};
    if (tb376fc_vt_validate_param_sets(
            static_cast<uint32_t>(codec), psStorage, extracted,
            static_cast<uint32_t>(dims.width), static_cast<uint32_t>(dims.height),
            &streamInfo) != 0) {
        return false;
    }

    outCfg->codec_fourcc = static_cast<uint32_t>(codec);
    outCfg->width = static_cast<uint32_t>(dims.width);
    outCfg->height = static_cast<uint32_t>(dims.height);
    outCfg->nal_length_size = static_cast<uint32_t>(nalLenSize);
    outCfg->output_pixel_format = outputFmt;
    outCfg->profile_flags = 0u;
    outCfg->param_sets = (extracted > 0u) ? psStorage : nullptr;
    outCfg->param_set_count = extracted;
    outCfg->max_reorder_frames = 0u;
    return true;
}

static void attachColorimetryFromFormatDesc(
    CVPixelBufferRef pb,
    CMVideoFormatDescriptionRef fmtDesc) {
    if (!pb || !fmtDesc) return;
    const CFStringRef keys[3] = {
        kCVImageBufferColorPrimariesKey,
        kCVImageBufferTransferFunctionKey,
        kCVImageBufferYCbCrMatrixKey
    };
    const CFStringRef extKeys[3] = {
        kCMFormatDescriptionExtension_ColorPrimaries,
        kCMFormatDescriptionExtension_TransferFunction,
        kCMFormatDescriptionExtension_YCbCrMatrix
    };
    for (uint32_t i = 0u; i < 3u; ++i) {
        CFTypeRef val = CMFormatDescriptionGetExtension(fmtDesc, extKeys[i]);
        if (val != nullptr) {
            CVBufferSetAttachment(pb, keys[i], val, kCVAttachmentMode_ShouldPropagate);
        }
    }
}

static int vtEmitConfigurePixelBufferAttrs(
    void *ctx,
    uint32_t width,
    uint32_t height,
    uint32_t pixel_format,
    uint32_t stride_align) {
    auto *inst = static_cast<Tb376fcVtPluginInstance *>(ctx);
    if (!inst || !inst->vtSession || VTDecoderSessionSetPixelBufferAttributes == nullptr) {
        return 0;
    }

    const int32_t wVal = static_cast<int32_t>(width);
    const int32_t hVal = static_cast<int32_t>(height);
    const int32_t fmtVal = static_cast<int32_t>(pixel_format);
    const int32_t alignVal = static_cast<int32_t>(stride_align);

    CFNumberRef wNum = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &wVal);
    CFNumberRef hNum = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &hVal);
    CFNumberRef fmtNum = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &fmtVal);
    CFNumberRef alignNum = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &alignVal);
    CFDictionaryRef ioSurfProps = CFDictionaryCreate(
        kCFAllocatorDefault, nullptr, nullptr, 0,
        &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);

    int rc = -ENOMEM;
    if (wNum && hNum && fmtNum && alignNum && ioSurfProps) {
        const void *keys[5] = {
            kCVPixelBufferPixelFormatTypeKey,
            kCVPixelBufferWidthKey,
            kCVPixelBufferHeightKey,
            kCVPixelBufferBytesPerRowAlignmentKey,
            kCVPixelBufferIOSurfacePropertiesKey
        };
        const void *vals[5] = { fmtNum, wNum, hNum, alignNum, ioSurfProps };
        CFDictionaryRef attrs = CFDictionaryCreate(
            kCFAllocatorDefault, keys, vals, 5,
            &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
        if (attrs) {
            const OSStatus st = VTDecoderSessionSetPixelBufferAttributes(inst->vtSession, attrs);
            CFRelease(attrs);
            rc = (st == noErr) ? 0 : -EIO;
        }
    }
    if (wNum) CFRelease(wNum);
    if (hNum) CFRelease(hNum);
    if (fmtNum) CFRelease(fmtNum);
    if (alignNum) CFRelease(alignNum);
    if (ioSurfProps) CFRelease(ioSurfProps);
    return rc;
}

static CVPixelBufferRef createIosurfaceBackedNv12Buffer(
    uint32_t width,
    uint32_t height,
    uint32_t pixel_format) {
    CVPixelBufferRef pb = nullptr;
    const int32_t alignVal = static_cast<int32_t>(TB376FC_VPU_NV12_STRIDE_ALIGN);
    CFNumberRef alignNum = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &alignVal);
    CFDictionaryRef ioSurfProps = CFDictionaryCreate(
        kCFAllocatorDefault, nullptr, nullptr, 0,
        &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    CFDictionaryRef attrs = nullptr;
    if (ioSurfProps && alignNum) {
        const void *keys[2] = {
            kCVPixelBufferIOSurfacePropertiesKey,
            kCVPixelBufferBytesPerRowAlignmentKey
        };
        const void *vals[2] = { ioSurfProps, alignNum };
        attrs = CFDictionaryCreate(
            kCFAllocatorDefault, keys, vals, 2,
            &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    }
    const CVReturn cvr = CVPixelBufferCreate(
        kCFAllocatorDefault, width, height, static_cast<OSType>(pixel_format), attrs, &pb);
    if (attrs) CFRelease(attrs);
    if (ioSurfProps) CFRelease(ioSurfProps);
    if (alignNum) CFRelease(alignNum);
    if (cvr != kCVReturnSuccess) {
        if (pb) CVPixelBufferRelease(pb);
        return nullptr;
    }
    return pb;
}

static bool pixelBufferIsUsableNv12(
    CVPixelBufferRef pb,
    uint32_t width,
    uint32_t height) {
    if (!pb) return false;
    const OSType fmt = CVPixelBufferGetPixelFormatType(pb);
    if (fmt != kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange &&
        fmt != kCVPixelFormatType_420YpCbCr8BiPlanarFullRange) {
        return false;
    }
    if (CVPixelBufferGetPlaneCount(pb) < 2u) return false;
    if (CVPixelBufferGetWidth(pb) != width || CVPixelBufferGetHeight(pb) != height) return false;
    return true;
}

static int vtEmitAcquirePixelBuffer(
    void *ctx,
    void *frame_refcon,
    uint32_t width,
    uint32_t height,
    uint32_t pixel_format,
    Tb376fcVtPixelBufferView *out_view) {
    auto *inst = static_cast<Tb376fcVtPluginInstance *>(ctx);
    if (!inst || !out_view) return -EINVAL;
    memset(out_view, 0, sizeof(*out_view));

    CVPixelBufferRef pb = nullptr;
    if (inst->vtSession != nullptr && VTDecoderSessionCreatePixelBuffer != nullptr) {
        CVPixelBufferRef pooled = nullptr;
        if (VTDecoderSessionCreatePixelBuffer(inst->vtSession, frame_refcon, &pooled) == noErr &&
            pooled != nullptr) {
            if (pixelBufferIsUsableNv12(pooled, width, height) &&
                CVPixelBufferGetIOSurface(pooled) != nullptr) {
                pb = pooled;
            } else {
                CVPixelBufferRelease(pooled);
            }
        }
    }
    if (pb == nullptr) {
        pb = createIosurfaceBackedNv12Buffer(width, height, pixel_format);
    }
    if (pb == nullptr) {
        return -ENOMEM;
    }

    attachColorimetryFromFormatDesc(pb, inst->formatDesc);

    if (CVPixelBufferLockBaseAddress(pb, 0) != kCVReturnSuccess) {
        CVPixelBufferRelease(pb);
        return -EIO;
    }
    uint8_t *yPtr = static_cast<uint8_t *>(CVPixelBufferGetBaseAddressOfPlane(pb, 0));
    uint8_t *uvPtr = static_cast<uint8_t *>(CVPixelBufferGetBaseAddressOfPlane(pb, 1));
    const size_t yStride = CVPixelBufferGetBytesPerRowOfPlane(pb, 0);
    const size_t yH = CVPixelBufferGetHeightOfPlane(pb, 0);
    const size_t uvStride = CVPixelBufferGetBytesPerRowOfPlane(pb, 1);
    const size_t uvH = CVPixelBufferGetHeightOfPlane(pb, 1);
    if (!yPtr || !uvPtr || yStride < width || uvStride < width || yH < height || uvH < (height / 2u)) {
        CVPixelBufferUnlockBaseAddress(pb, 0);
        CVPixelBufferRelease(pb);
        return -ERANGE;
    }

    out_view->handle = pb;
    out_view->y_ptr = yPtr;
    out_view->y_bytes = yStride * yH;
    out_view->y_stride = static_cast<uint32_t>(yStride);
    out_view->uv_ptr = uvPtr;
    out_view->uv_bytes = uvStride * uvH;
    out_view->uv_stride = static_cast<uint32_t>(uvStride);
    out_view->width = width;
    out_view->height = height;
    out_view->pixel_format = static_cast<uint32_t>(CVPixelBufferGetPixelFormatType(pb));
    return 0;
}

static int vtEmitPixelBuffer(
    void *ctx,
    void *frame_refcon,
    void *pb_handle,
    uint64_t /*pts_ns*/,
    int32_t status,
    uint32_t info_flags) {
    auto *inst = static_cast<Tb376fcVtPluginInstance *>(ctx);
    CVPixelBufferRef pb = static_cast<CVPixelBufferRef>(pb_handle);
    if (pb != nullptr) {
        CVPixelBufferUnlockBaseAddress(pb, 0);
    }
    int rc = 0;
    if (inst && inst->vtSession && VTDecoderSessionEmitDecodedFrame != nullptr) {
        const OSStatus st = VTDecoderSessionEmitDecodedFrame(
            inst->vtSession,
            frame_refcon,
            errnoToOSStatus(status),
            static_cast<VTDecodeInfoFlags>(info_flags),
            pb);
        if (st != noErr) rc = -EIO;
    }
    if (pb != nullptr) {
        CVPixelBufferRelease(pb);
    }
    return rc;
}

static void vtEmitReleasePixelBuffer(void * /*ctx*/, void *pb_handle) {
    CVPixelBufferRef pb = static_cast<CVPixelBufferRef>(pb_handle);
    if (pb != nullptr) {
        CVPixelBufferUnlockBaseAddress(pb, 0);
        CVPixelBufferRelease(pb);
    }
}

/* ========================================================================== */
/* CMBaseVTable Methods                                                       */
/* ========================================================================== */

static void pluginInvalidate(CMBaseObjectRef obj) {
    Tb376fcVtPluginInstance *inst = storageFromBase(obj);
    if (!inst) return;
    InstanceLockGuard guard(inst);
    tb376fc_vt_decoder_end_session(&inst->core);
    inst->vtSession = nullptr;
}

static void pluginFinalize(CMBaseObjectRef obj) {
    Tb376fcVtPluginInstance *inst = storageFromBase(obj);
    if (!inst) return;
    if (inst->lockInit) pthread_mutex_lock(&inst->lock);
    tb376fc_vt_decoder_end_session(&inst->core);
    if (inst->formatDesc != nullptr) {
        CFRelease(inst->formatDesc);
        inst->formatDesc = nullptr;
    }
    free(inst->sampleCopyBuf);
    inst->sampleCopyBuf = nullptr;
    inst->sampleCopyCap = 0u;
    inst->vtSession = nullptr;
    if (inst->lockInit) {
        pthread_mutex_unlock(&inst->lock);
        pthread_mutex_destroy(&inst->lock);
        inst->lockInit = false;
    }
}

static CFStringRef pluginCopyDebugDescription(CMBaseObjectRef obj) {
    Tb376fcVtPluginInstance *inst = storageFromBase(obj);
    if (!inst) {
        return CFStringCreateWithFormat(
            kCFAllocatorDefault, nullptr, CFSTR("<Tb376fcVpuVTDecoder %p>"), obj);
    }
    return CFStringCreateWithFormat(
        kCFAllocatorDefault, nullptr,
        CFSTR("<Tb376fcVpuVTDecoder %p codec=0x%08x %ux%u active=%u>"),
        obj,
        static_cast<unsigned>(inst->registeredCodec),
        static_cast<unsigned>(inst->core.width),
        static_cast<unsigned>(inst->core.height),
        inst->core.active ? 1u : 0u);
}

static OSStatus pluginCopyProperty(
    CMBaseObjectRef obj,
    CFStringRef propertyKey,
    CFAllocatorRef /*allocator*/,
    void *propertyValueOut) {
    Tb376fcVtPluginInstance *inst = storageFromBase(obj);
    if (!inst || !propertyKey || !propertyValueOut) return kVTParameterErr;
    if (CFEqual(propertyKey, kVTDecompressionPropertyKey_UsingHardwareAcceleratedVideoDecoder)) {
        *static_cast<CFTypeRef *>(propertyValueOut) = CFRetain(kCFBooleanTrue);
        return noErr;
    }
    if (CFEqual(propertyKey, kVTDecompressionPropertyKey_RealTime)) {
        *static_cast<CFTypeRef *>(propertyValueOut) =
            CFRetain(inst->realTimeHint ? kCFBooleanTrue : kCFBooleanFalse);
        return noErr;
    }
    return kVTPropertyNotSupportedErr;
}

static OSStatus pluginSetProperty(
    CMBaseObjectRef obj,
    CFStringRef propertyKey,
    CFTypeRef propertyValue) {
    Tb376fcVtPluginInstance *inst = storageFromBase(obj);
    if (!inst || !propertyKey) return kVTParameterErr;
    if (CFEqual(propertyKey, kVTDecompressionPropertyKey_RealTime)) {
        if (propertyValue != nullptr && CFGetTypeID(propertyValue) == CFBooleanGetTypeID()) {
            inst->realTimeHint = CFBooleanGetValue(static_cast<CFBooleanRef>(propertyValue));
        }
        return noErr;
    }
    return kVTPropertyNotSupportedErr;
}

/* ========================================================================== */
/* VTVideoDecoderVTable Methods                                               */
/* ========================================================================== */

static OSStatus pluginStartSession(
    VTVideoDecoderRef decoder,
    VTDecoderSessionRef session,
    CMVideoFormatDescriptionRef formatDesc) {
    Tb376fcVtPluginInstance *inst = storageFromDecoder(decoder);
    if (!inst || !session || !formatDesc) return kVTParameterErr;

    Tb376fcVtParamSetSlice slices[16];
    Tb376fcVtDecoderConfig cfg;
    if (!extractFormatConfig(formatDesc, &cfg, slices, 16u)) {
        return kVTVideoDecoderUnsupportedDataFormatErr;
    }

    InstanceLockGuard guard(inst);
    if (inst->core.active) {
        tb376fc_vt_decoder_end_session(&inst->core);
    }
    inst->vtSession = session;
    if (inst->formatDesc != nullptr) {
        CFRelease(inst->formatDesc);
        inst->formatDesc = nullptr;
    }
    inst->formatDesc = static_cast<CMVideoFormatDescriptionRef>(CFRetain(formatDesc));

    const int rc = tb376fc_vt_decoder_begin_session(&inst->core, &cfg);
    if (rc != 0) {
        if (inst->formatDesc != nullptr) {
            CFRelease(inst->formatDesc);
            inst->formatDesc = nullptr;
        }
        inst->vtSession = nullptr;
        return errnoToOSStatus(rc);
    }
    return noErr;
}

static bool sampleAttachmentBool(CMSampleBufferRef sb, CFStringRef key, bool defaultVal) {
    CFArrayRef arr = CMSampleBufferGetSampleAttachmentsArray(sb, false);
    if (!arr || CFArrayGetCount(arr) == 0) return defaultVal;
    CFDictionaryRef dict = static_cast<CFDictionaryRef>(CFArrayGetValueAtIndex(arr, 0));
    if (!dict || CFGetTypeID(dict) != CFDictionaryGetTypeID()) return defaultVal;
    CFTypeRef val = CFDictionaryGetValue(dict, key);
    if (!val || CFGetTypeID(val) != CFBooleanGetTypeID()) return defaultVal;
    return CFBooleanGetValue(static_cast<CFBooleanRef>(val));
}

static OSStatus pluginDecodeFrame(
    VTVideoDecoderRef decoder,
    void *sourceFrameRefCon,
    CMSampleBufferRef sampleBuffer,
    VTDecodeFrameFlags decodeFlags,
    VTDecodeInfoFlags *infoFlagsOut) {
    if (infoFlagsOut) *infoFlagsOut = 0u;
    Tb376fcVtPluginInstance *inst = storageFromDecoder(decoder);
    if (!inst || !sampleBuffer) return kVTParameterErr;
    InstanceLockGuard guard(inst);
    if (!inst->core.active) return kVTParameterErr;

    /* Handle mid-stream format description updates fail-closed (auto-next / ABR). */
    CMFormatDescriptionRef sampleFmt = CMSampleBufferGetFormatDescription(sampleBuffer);
    if (sampleFmt != nullptr &&
        (inst->formatDesc == nullptr || !CFEqual(sampleFmt, inst->formatDesc))) {
        Tb376fcVtParamSetSlice slices[16];
        Tb376fcVtDecoderConfig newCfg;
        if (!extractFormatConfig(sampleFmt, &newCfg, slices, 16u)) {
            return kVTVideoDecoderUnsupportedDataFormatErr;
        }
        const int recRc = tb376fc_vt_decoder_reconfigure(&inst->core, &newCfg);
        if (recRc != 0) {
            return errnoToOSStatus(recRc);
        }
        if (inst->formatDesc != nullptr) CFRelease(inst->formatDesc);
        inst->formatDesc = static_cast<CMVideoFormatDescriptionRef>(CFRetain(sampleFmt));
    }

    CMBlockBufferRef blockBuf = CMSampleBufferGetDataBuffer(sampleBuffer);
    if (!blockBuf) return kVTVideoDecoderBadDataErr;
    const size_t totalLen = CMBlockBufferGetDataLength(blockBuf);
    if (totalLen == 0u || totalLen > TB376FC_VPU_MAX_NAL_BYTES) {
        return kVTVideoDecoderBadDataErr;
    }

    const uint8_t *samplePtr = nullptr;
    size_t contigLen = 0u;
    char *rawPtr = nullptr;
    if (CMBlockBufferGetDataPointer(blockBuf, 0u, &contigLen, nullptr, &rawPtr) == kCMBlockBufferNoErr &&
        rawPtr != nullptr && contigLen >= totalLen) {
        samplePtr = reinterpret_cast<const uint8_t *>(rawPtr);
    } else {
        if (inst->sampleCopyBuf == nullptr || inst->sampleCopyCap < totalLen) {
            uint8_t *nb = static_cast<uint8_t *>(malloc(totalLen));
            if (!nb) return kVTAllocationFailedErr;
            free(inst->sampleCopyBuf);
            inst->sampleCopyBuf = nb;
            inst->sampleCopyCap = totalLen;
        }
        if (CMBlockBufferCopyDataBytes(blockBuf, 0u, totalLen, inst->sampleCopyBuf) != kCMBlockBufferNoErr) {
            return kVTVideoDecoderBadDataErr;
        }
        samplePtr = inst->sampleCopyBuf;
    }

    const CMTime pts = CMSampleBufferGetPresentationTimeStamp(sampleBuffer);
    uint64_t ptsNs = 0ull;
    if (CMTIME_IS_NUMERIC(pts) && pts.timescale > 0) {
        const CMTime nsTime = CMTimeConvertScale(pts, 1000000000, kCMTimeRoundingMethod_Default);
        if (CMTIME_IS_NUMERIC(nsTime)) {
            /* Add a fixed +1000 s bias so negative fMP4/DASH edit-list pre-roll PTSs remain
             * distinct and strictly ordered across HFI u64 timestamps (VT emits via refcon). */
            static constexpr int64_t kPtsBiasNs = INT64_C(1000000000000);
            const int64_t biased = (nsTime.value > -kPtsBiasNs + 1) ? (nsTime.value + kPtsBiasNs) : 1;
            ptsNs = static_cast<uint64_t>(biased);
        }
    }

    uint32_t coreFlags = 0u;
    if ((decodeFlags & kVTDecodeFrame_DoNotOutputFrame) != 0u) {
        coreFlags |= TB376FC_VT_DECODE_FLAG_DO_NOT_OUTPUT;
    }
    /* Match Apple VCPHEVC / H264H8 / AVD: emit every decoded frame 1-for-1 in
     * decode order via VTDecoderSessionEmitDecodedFrame (do NOT hold Frame 0 in
     * a plugin SW reorder queue on kVTDecodeFrame_EnableTemporalProcessing). */
    CFTypeRef resetAtt = CMGetAttachment(
        sampleBuffer, kCMSampleBufferAttachmentKey_ResetDecoderBeforeDecoding, nullptr);
    if ((resetAtt != nullptr && CFGetTypeID(resetAtt) == CFBooleanGetTypeID() &&
         CFBooleanGetValue(static_cast<CFBooleanRef>(resetAtt))) ||
        sampleAttachmentBool(
            sampleBuffer, kCMSampleBufferAttachmentKey_ResetDecoderBeforeDecoding, false)) {
        coreFlags |= TB376FC_VT_DECODE_FLAG_DISCONTINUITY;
    }
    if (!sampleAttachmentBool(sampleBuffer, kCMSampleAttachmentKey_NotSync, true)) {
        coreFlags |= TB376FC_VT_DECODE_FLAG_KEYFRAME;
    }

    Tb376fcVtSampleInput inSample{};
    inSample.sample_data = samplePtr;
    inSample.sample_bytes = totalLen;
    inSample.pts_ns = ptsNs;
    inSample.frame_refcon = sourceFrameRefCon;
    inSample.decode_flags = coreFlags;

    const int rc = tb376fc_vt_decoder_decode_sample(&inst->core, &inSample);
    if (rc == 0 && (coreFlags & TB376FC_VT_DECODE_FLAG_DO_NOT_OUTPUT) != 0u && infoFlagsOut) {
        *infoFlagsOut = kVTDecodeInfo_FrameDropped;
    }
    return errnoToOSStatus(rc);
}

static OSStatus pluginCopySupportedProperties(
    VTVideoDecoderRef /*decoder*/,
    CFDictionaryRef *supportedPropertiesOut) {
    if (!supportedPropertiesOut) return kVTParameterErr;
    *supportedPropertiesOut = nullptr;

    CFMutableDictionaryRef root = CFDictionaryCreateMutable(
        kCFAllocatorDefault, 2,
        &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    if (!root) return kVTAllocationFailedErr;

    const void *roKeys[1] = { kVTPropertyReadWriteStatusKey };
    const void *roVals[1] = { kVTPropertyReadWriteStatus_ReadOnly };
    CFDictionaryRef roDict = CFDictionaryCreate(
        kCFAllocatorDefault, roKeys, roVals, 1,
        &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);

    const void *rwKeys[1] = { kVTPropertyReadWriteStatusKey };
    const void *rwVals[1] = { kVTPropertyReadWriteStatus_ReadWrite };
    CFDictionaryRef rwDict = CFDictionaryCreate(
        kCFAllocatorDefault, rwKeys, rwVals, 1,
        &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);

    if (roDict) {
        CFDictionarySetValue(root, kVTDecompressionPropertyKey_UsingHardwareAcceleratedVideoDecoder, roDict);
        CFRelease(roDict);
    }
    if (rwDict) {
        CFDictionarySetValue(root, kVTDecompressionPropertyKey_RealTime, rwDict);
        CFRelease(rwDict);
    }
    *supportedPropertiesOut = root;
    return noErr;
}

static Boolean pluginCanAcceptFormat(
    VTVideoDecoderRef decoder,
    CMVideoFormatDescriptionRef newFormatDesc) {
    Tb376fcVtPluginInstance *inst = storageFromDecoder(decoder);
    if (!inst || !newFormatDesc) return false;
    InstanceLockGuard guard(inst);
    if (!inst->core.active) return false;
    Tb376fcVtParamSetSlice slices[16];
    Tb376fcVtDecoderConfig cfg;
    if (!extractFormatConfig(newFormatDesc, &cfg, slices, 16u)) {
        return false;
    }
    if (!tb376fc_vt_decoder_can_accept_format_change(
            &inst->core, cfg.codec_fourcc, cfg.width, cfg.height, cfg.nal_length_size)) {
        return false;
    }
    /* Return false on dimension or pixel-format range changes so VideoToolbox/MediaToolbox
     * cleanly recreates the session and CVPixelBufferPool (e.g. MSE auto-next / ABR). */
    return cfg.width == inst->core.width &&
           cfg.height == inst->core.height &&
           cfg.output_pixel_format == inst->core.output_pixel_format;
}

static OSStatus pluginFinishDelayedFrames(VTVideoDecoderRef decoder) {
    Tb376fcVtPluginInstance *inst = storageFromDecoder(decoder);
    if (!inst) return kVTParameterErr;
    InstanceLockGuard guard(inst);
    return inst->core.active
        ? errnoToOSStatus(tb376fc_vt_decoder_flush(&inst->core))
        : noErr;
}

static const Tb376fcCmBaseVTable kTb376fcCmBaseVTable = {
    1u,
    sizeof(Tb376fcVtPluginInstance),
    nullptr,
    pluginInvalidate,
    pluginFinalize,
    pluginCopyDebugDescription,
    pluginCopyProperty,
    pluginSetProperty,
    { 0u, 0u, 0u, 0u }
};

static const Tb376fcVtDecoderVTable kTb376fcVtDecoderVTable = {
    2u,
    pluginStartSession,
    pluginDecodeFrame,
    pluginCopySupportedProperties,
    nullptr,
    nullptr,
    pluginCanAcceptFormat,
    pluginFinishDelayedFrames
};

static const Tb376fcCmBaseClass kTb376fcVtBaseClass = {
    0u,
    &kTb376fcCmBaseVTable,
    &kTb376fcVtDecoderVTable
};

static CFDictionaryRef buildDecoderInfoDict(CMVideoCodecType codecType) {
    CFMutableDictionaryRef dict = CFDictionaryCreateMutable(
        kCFAllocatorDefault, 8,
        &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    if (!dict) return nullptr;

    const int32_t codecVal = static_cast<int32_t>(codecType);
    const int32_t ratingVal = 100;
    const int32_t maxLevelVal = (codecType == kCMVideoCodecType_H264) ? 52 : 156;
    CFNumberRef codecNum = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &codecVal);
    CFNumberRef ratingNum = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &ratingVal);
    CFNumberRef levelNum = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &maxLevelVal);

    if (kVTVideoDecoder_CodecTypeKey && codecNum) {
        CFDictionarySetValue(dict, kVTVideoDecoder_CodecTypeKey, codecNum);
    }
    if (kVTVideoDecoder_IsHardwareAccelerated) {
        CFDictionarySetValue(dict, kVTVideoDecoder_IsHardwareAccelerated, kCFBooleanTrue);
    }
    if (kVTVideoDecoder_AllowSandboxedDecode) {
        CFDictionarySetValue(dict, kVTVideoDecoder_AllowSandboxedDecode, kCFBooleanTrue);
    }
    if (kVTVideoDecoderInfo_Rating && ratingNum) {
        CFDictionarySetValue(dict, kVTVideoDecoderInfo_Rating, ratingNum);
    }
    if (kVTVideoDecoderInfo_MaxDecodeLevel && levelNum) {
        CFDictionarySetValue(dict, kVTVideoDecoderInfo_MaxDecodeLevel, levelNum);
    }

    if (codecNum) CFRelease(codecNum);
    if (ratingNum) CFRelease(ratingNum);
    if (levelNum) CFRelease(levelNum);
    return dict;
}

static pthread_mutex_t gRegistrationLock = PTHREAD_MUTEX_INITIALIZER;
static bool gDecodersRegistered = false;

/* Pure read-only IORegistry readiness probe (zero IOServiceOpen / zero MACF
 * noise in sandboxed apps). Returns:
 *   1 = Tb376fcIrisVpuService advertises active mapped-output HW decode,
 *   0 = service absent or explicitly passive/inactive (fail-closed),
 *  -1 = service lacks Tb376fcVpuActive property (caller may fall back to IPC). */
static int probeVpuServiceRegistryReady(void) {
    CFMutableDictionaryRef match = IOServiceMatching(TB376FC_VPU_SERVICE_NAME);
    if (!match) return 0;
    tb376fc_io_object_t svc = IOServiceGetMatchingService(0u, match);
    if (svc == 0u) return 0;

    CFTypeRef activeProp = IORegistryEntryCreateCFProperty(
        svc, CFSTR("Tb376fcVpuActive"), kCFAllocatorDefault, 0u);
    CFTypeRef mappedProp = IORegistryEntryCreateCFProperty(
        svc, CFSTR("Tb376fcVpuMappedOutput"), kCFAllocatorDefault, 0u);
    (void)IOObjectRelease(svc);

    int result = -1;
    if (activeProp != nullptr && CFGetTypeID(activeProp) == CFBooleanGetTypeID()) {
        const bool isActive = CFBooleanGetValue(static_cast<CFBooleanRef>(activeProp));
        const bool isMapped = (mappedProp != nullptr &&
                               CFGetTypeID(mappedProp) == CFBooleanGetTypeID() &&
                               CFBooleanGetValue(static_cast<CFBooleanRef>(mappedProp)));
        result = (isActive && isMapped) ? 1 : 0;
    }
    if (activeProp != nullptr) CFRelease(activeProp);
    if (mappedProp != nullptr) CFRelease(mappedProp);
    return result;
}

}  // namespace

extern "C" {

TB376FC_VT_EXPORT
OSStatus Tb376fcVpuVTDecoderFactory(
    CMVideoCodecType codecType,
    CFAllocatorRef allocator,
    VTVideoDecoderRef *decoderOut) {
    if (!decoderOut) return kVTParameterErr;
    *decoderOut = nullptr;

    if (codecType != kCMVideoCodecType_H264 && codecType != kCMVideoCodecType_HEVC) {
        return kVTVideoDecoderUnsupportedDataFormatErr;
    }
    if (CMDerivedObjectCreate == nullptr ||
        CMBaseObjectGetDerivedStorage == nullptr ||
        VTVideoDecoderGetClassID == nullptr ||
        VTVideoDecoderGetCMBaseObject == nullptr) {
        return kVTVideoDecoderNotAvailableNowErr;
    }

    CMBaseObjectRef baseObj = nullptr;
    const OSStatus st = CMDerivedObjectCreate(
        allocator ? allocator : kCFAllocatorDefault,
        &kTb376fcVtBaseClass,
        VTVideoDecoderGetClassID(),
        &baseObj);
    if (st != noErr || baseObj == nullptr) {
        return (st != noErr) ? st : kVTAllocationFailedErr;
    }

    auto *inst = static_cast<Tb376fcVtPluginInstance *>(CMBaseObjectGetDerivedStorage(baseObj));
    if (!inst) {
        CFRelease(baseObj);
        return kVTAllocationFailedErr;
    }
    memset(inst, 0, sizeof(*inst));
    inst->registeredCodec = codecType;
    pthread_mutexattr_t mattr;
    if (pthread_mutexattr_init(&mattr) == 0) {
        (void)pthread_mutexattr_settype(&mattr, PTHREAD_MUTEX_RECURSIVE);
        if (pthread_mutex_init(&inst->lock, &mattr) == 0) {
            inst->lockInit = true;
        }
        (void)pthread_mutexattr_destroy(&mattr);
    }

    Tb376fcVtEmitOps emitOps{};
    emitOps.ctx = inst;
    emitOps.configure_pixel_buffer_attrs = vtEmitConfigurePixelBufferAttrs;
    emitOps.acquire_pixel_buffer = vtEmitAcquirePixelBuffer;
    emitOps.emit_pixel_buffer = vtEmitPixelBuffer;
    emitOps.release_pixel_buffer = vtEmitReleasePixelBuffer;
    tb376fc_vt_decoder_init(&inst->core, nullptr, &emitOps);

    *decoderOut = reinterpret_cast<VTVideoDecoderRef>(baseObj);
    return noErr;
}

TB376FC_VT_EXPORT
bool tb376fc_vpu_vt_is_hw_ready(void) {
    const int regReady = probeVpuServiceRegistryReady();
    if (regReady >= 0) {
        return regReady > 0;
    }
    Tb376fcVpuIpcClient client;
    tb376fc_vpu_ipc_init(&client, nullptr);
    if (tb376fc_vpu_ipc_open(&client) != 0) {
        return false;
    }
    Tb376fcVpuCapsStatus caps;
    const int rc = tb376fc_vpu_ipc_get_caps(&client, &caps);
    tb376fc_vpu_ipc_close(&client);
    if (rc != 0) return false;
    const uint32_t need =
        TB376FC_VPU_CAPS_CODEC_H264 |
        TB376FC_VPU_CAPS_FMT_NV12_LINEAR |
        TB376FC_VPU_CAPS_MAPPED_OUTPUT |
        TB376FC_VPU_CAPS_OOB_INPUT;
    return (caps.caps_mask & need) == need;
}

TB376FC_VT_EXPORT
int32_t tb376fc_vpu_vt_register_decoders(void) {
    pthread_mutex_lock(&gRegistrationLock);
    if (gDecodersRegistered) {
        pthread_mutex_unlock(&gRegistrationLock);
        return 0;
    }
    if (VTRegisterVideoDecoderWithInfo == nullptr ||
        CMDerivedObjectCreate == nullptr ||
        VTVideoDecoderGetClassID == nullptr) {
        pthread_mutex_unlock(&gRegistrationLock);
        return -ENOTSUP;
    }
    if (!tb376fc_vpu_vt_is_hw_ready()) {
        pthread_mutex_unlock(&gRegistrationLock);
        return -ENODEV;
    }

    const CMVideoCodecType codecs[2] = {
        kCMVideoCodecType_H264,
        kCMVideoCodecType_HEVC
    };
    for (uint32_t i = 0u; i < 2u; ++i) {
        CFDictionaryRef info = buildDecoderInfoDict(codecs[i]);
        if (!info) {
            pthread_mutex_unlock(&gRegistrationLock);
            return -ENOMEM;
        }
        const OSStatus st = VTRegisterVideoDecoderWithInfo(
            codecs[i], info, Tb376fcVpuVTDecoderFactory);
        CFRelease(info);
        if (st != noErr) {
            pthread_mutex_unlock(&gRegistrationLock);
            return static_cast<int32_t>(st);
        }
    }
    gDecodersRegistered = true;
    pthread_mutex_unlock(&gRegistrationLock);
    return 0;
}

TB376FC_VT_EXPORT
void H8Register(void) {
    (void)tb376fc_vpu_vt_register_decoders();
}

}  // extern "C"

#else /* Non-Apple host build stub */

extern "C" {
void H8Register(void) {}
bool tb376fc_vpu_vt_is_hw_ready(void) { return false; }
int32_t tb376fc_vpu_vt_register_decoders(void) { return -95; }
}

#endif
