/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Apple iPadOS 27 VideoToolbox hardware decoder plugin backed by Qualcomm
 * Iris 3.3 VPU (`Tb376fcIrisVpuService` / `Tb376fcIrisVpuUserClient`).
 *
 * Bridges CoreMedia / VideoToolbox (`VTRegisterVideoDecoderWithInfo`,
 * `VTDecoderSession*`, `CMVideoFormatDescription`, `CMSampleBuffer`,
 * `CVPixelBuffer`) onto the platform-neutral `Tb376fcVtDecoder` state machine.
 */
#include "Tb376fcVpuVtPlugin.h"
#include "Tb376fcVpuVtCore.h"

#if defined(__APPLE__)

#include <CoreFoundation/CoreFoundation.h>
#include <CoreMedia/CoreMedia.h>
#include <CoreVideo/CoreVideo.h>
#include <IOSurface/IOSurfaceRef.h>
#include <VideoToolbox/VideoToolbox.h>

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#define TB376FC_VT_EXPORT __attribute__((visibility("default")))

/* ========================================================================== */
/* VideoToolbox Private Plugin SPI Declarations (verified in 24A446 .tbd)     */
/* ========================================================================== */

typedef struct OpaqueVTDecoderSession *VTDecoderSessionRef;
typedef struct OpaqueVTVideoDecoder *VTVideoDecoderRef;

typedef OSStatus (*VTVideoDecoderFactoryFunction)(
    CFAllocatorRef allocator,
    VTDecoderSessionRef session,
    CFDictionaryRef decoderSpecification,
    CMVideoFormatDescriptionRef videoFormatDescription,
    VTVideoDecoderRef *decoderOut);

extern "C" {
extern const CFStringRef kVTVideoDecoder_CodecTypeKey __attribute__((weak_import));
extern const CFStringRef kVTVideoDecoder_IsHardwareAccelerated __attribute__((weak_import));
extern const CFStringRef kVTVideoDecoder_AllowSandboxedDecode __attribute__((weak_import));
extern const CFStringRef kVTVideoDecoderInfo_Rating __attribute__((weak_import));
extern const CFStringRef kVTVideoDecoderInfo_SupportedProfileArray __attribute__((weak_import));
extern const CFStringRef kVTVideoDecoderInfo_MaxDecodeLevel __attribute__((weak_import));

extern OSStatus VTRegisterVideoDecoderWithInfo(
    VTVideoDecoderFactoryFunction factory,
    CMVideoCodecType codecType,
    CFDictionaryRef info) __attribute__((weak_import));

extern OSStatus VTDecoderSessionSetPixelBufferAttributes(
    VTDecoderSessionRef session,
    CFDictionaryRef pixelBufferAttributes) __attribute__((weak_import));

extern OSStatus VTDecoderSessionCreatePixelBuffer(
    VTDecoderSessionRef session,
    CVPixelBufferRef *pixelBufferOut) __attribute__((weak_import));

extern OSStatus VTDecoderSessionEmitDecodedFrame(
    VTDecoderSessionRef session,
    void *sourceFrameRefCon,
    OSStatus status,
    VTDecodeInfoFlags infoFlags,
    CVPixelBufferRef imageBuffer,
    CMTime presentationTimeStamp,
    CMTime presentationDuration) __attribute__((weak_import));
}

/* ========================================================================== */
/* Plugin Instance & VTVideoDecoder VTable                                    */
/* ========================================================================== */

typedef struct Tb376fcVtPluginInstance Tb376fcVtPluginInstance;

typedef struct Tb376fcVtDecoderVTable {
    CFIndex version;
    OSStatus (*beginSession)(
        Tb376fcVtPluginInstance *inst,
        CMVideoFormatDescriptionRef formatDesc,
        CFDictionaryRef decoderSpec);
    OSStatus (*decodeFrame)(
        Tb376fcVtPluginInstance *inst,
        CMSampleBufferRef sampleBuffer,
        VTDecodeFrameFlags decodeFlags,
        void *sourceFrameRefCon,
        VTDecodeInfoFlags *infoFlagsOut);
    OSStatus (*waitForAsynchronousFrames)(Tb376fcVtPluginInstance *inst);
    OSStatus (*endSession)(Tb376fcVtPluginInstance *inst);
    Boolean (*canAcceptFormatDescription)(
        Tb376fcVtPluginInstance *inst,
        CMVideoFormatDescriptionRef newFormatDesc);
    OSStatus (*resetForNewFormatDescription)(
        Tb376fcVtPluginInstance *inst,
        CMVideoFormatDescriptionRef newFormatDesc);
    OSStatus (*copyProperty)(
        Tb376fcVtPluginInstance *inst,
        CFStringRef propertyKey,
        CFAllocatorRef allocator,
        void *propertyValueOut);
} Tb376fcVtDecoderVTable;

struct Tb376fcVtPluginInstance {
    const Tb376fcVtDecoderVTable *vtable;
    VTDecoderSessionRef vtSession;
    Tb376fcVtDecoder core;
    uint8_t *sampleCopyBuf;
    size_t sampleCopyCap;
    CMTime lastDuration;
};

namespace {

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
    const CMVideoDimensions dims = CMVideoFormatDescriptionGetDimensions(fmtDesc);
    if (dims.width < static_cast<int32_t>(TB376FC_VPU_MIN_DIM) ||
        dims.height < static_cast<int32_t>(TB376FC_VPU_MIN_DIM)) {
        return false;
    }

    size_t psCount = 0u;
    int nalLenSize = 4;
    OSStatus st = noErr;
    if (codec == kCMVideoCodecType_H264) {
        st = CMVideoFormatDescriptionGetH264ParameterSetAtIndex(
            fmtDesc, 0u, nullptr, nullptr, &psCount, &nalLenSize);
    } else if (codec == kCMVideoCodecType_HEVC) {
        st = CMVideoFormatDescriptionGetHEVCParameterSetAtIndex(
            fmtDesc, 0u, nullptr, nullptr, &psCount, &nalLenSize);
    } else {
        return false;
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

    outCfg->codec_fourcc = static_cast<uint32_t>(codec);
    outCfg->width = static_cast<uint32_t>(dims.width);
    outCfg->height = static_cast<uint32_t>(dims.height);
    outCfg->nal_length_size = static_cast<uint32_t>(nalLenSize);
    outCfg->output_pixel_format = TB376FC_VT_PIXEL_FMT_420V;
    outCfg->profile_flags = 0u;
    outCfg->param_sets = (extracted > 0u) ? psStorage : nullptr;
    outCfg->param_set_count = extracted;
    return true;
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

static int vtEmitAcquirePixelBuffer(
    void *ctx,
    uint32_t width,
    uint32_t height,
    uint32_t pixel_format,
    Tb376fcVtPixelBufferView *out_view) {
    auto *inst = static_cast<Tb376fcVtPluginInstance *>(ctx);
    if (!inst || !out_view) return -EINVAL;
    memset(out_view, 0, sizeof(*out_view));

    CVPixelBufferRef pb = nullptr;
    if (inst->vtSession != nullptr && VTDecoderSessionCreatePixelBuffer != nullptr) {
        if (VTDecoderSessionCreatePixelBuffer(inst->vtSession, &pb) != noErr || pb == nullptr) {
            return -ENOMEM;
        }
    } else {
        CFDictionaryRef ioSurfProps = CFDictionaryCreate(
            kCFAllocatorDefault, nullptr, nullptr, 0,
            &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
        const void *keys[1] = { kCVPixelBufferIOSurfacePropertiesKey };
        const void *vals[1] = { ioSurfProps };
        CFDictionaryRef attrs = ioSurfProps
            ? CFDictionaryCreate(
                  kCFAllocatorDefault, keys, vals, 1,
                  &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks)
            : nullptr;
        const CVReturn cvr = CVPixelBufferCreate(
            kCFAllocatorDefault, width, height, static_cast<OSType>(pixel_format), attrs, &pb);
        if (attrs) CFRelease(attrs);
        if (ioSurfProps) CFRelease(ioSurfProps);
        if (cvr != kCVReturnSuccess || pb == nullptr) {
            return -ENOMEM;
        }
    }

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
    out_view->pixel_format = pixel_format;
    return 0;
}

static int vtEmitPixelBuffer(
    void *ctx,
    void *frame_refcon,
    void *pb_handle,
    uint64_t pts_ns,
    int32_t status,
    uint32_t info_flags) {
    auto *inst = static_cast<Tb376fcVtPluginInstance *>(ctx);
    CVPixelBufferRef pb = static_cast<CVPixelBufferRef>(pb_handle);
    if (pb != nullptr) {
        CVPixelBufferUnlockBaseAddress(pb, 0);
    }
    int rc = 0;
    if (inst && inst->vtSession && VTDecoderSessionEmitDecodedFrame != nullptr) {
        const CMTime pts = CMTimeMake(static_cast<int64_t>(pts_ns), 1000000000);
        const OSStatus st = VTDecoderSessionEmitDecodedFrame(
            inst->vtSession,
            frame_refcon,
            errnoToOSStatus(status),
            static_cast<VTDecodeInfoFlags>(info_flags),
            pb,
            pts,
            inst->lastDuration);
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

static OSStatus pluginBeginSession(
    Tb376fcVtPluginInstance *inst,
    CMVideoFormatDescriptionRef formatDesc,
    CFDictionaryRef /*decoderSpec*/) {
    if (!inst || !formatDesc) return kVTParameterErr;
    Tb376fcVtParamSetSlice slices[16];
    Tb376fcVtDecoderConfig cfg;
    if (!extractFormatConfig(formatDesc, &cfg, slices, 16u)) {
        return kVTVideoDecoderUnsupportedDataFormatErr;
    }
    return errnoToOSStatus(tb376fc_vt_decoder_begin_session(&inst->core, &cfg));
}

static OSStatus pluginDecodeFrame(
    Tb376fcVtPluginInstance *inst,
    CMSampleBufferRef sampleBuffer,
    VTDecodeFrameFlags decodeFlags,
    void *sourceFrameRefCon,
    VTDecodeInfoFlags *infoFlagsOut) {
    if (infoFlagsOut) *infoFlagsOut = 0u;
    if (!inst || !sampleBuffer) return kVTParameterErr;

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
    inst->lastDuration = CMSampleBufferGetDuration(sampleBuffer);
    uint64_t ptsNs = 0ull;
    if (CMTIME_IS_NUMERIC(pts) && pts.timescale > 0 && pts.value >= 0) {
        const CMTime nsTime = CMTimeConvertScale(pts, 1000000000, kCMTimeRoundingMethod_Default);
        if (CMTIME_IS_NUMERIC(nsTime) && nsTime.value >= 0) {
            ptsNs = static_cast<uint64_t>(nsTime.value);
        }
    }

    uint32_t coreFlags = 0u;
    if ((decodeFlags & kVTDecodeFrame_DoNotOutputFrame) != 0u) {
        coreFlags |= TB376FC_VT_DECODE_FLAG_DO_NOT_OUTPUT;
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

static OSStatus pluginWaitForAsync(Tb376fcVtPluginInstance *inst) {
    if (!inst) return kVTParameterErr;
    return errnoToOSStatus(tb376fc_vt_decoder_flush(&inst->core));
}

static OSStatus pluginEndSession(Tb376fcVtPluginInstance *inst) {
    if (!inst) return noErr;
    tb376fc_vt_decoder_end_session(&inst->core);
    free(inst->sampleCopyBuf);
    inst->sampleCopyBuf = nullptr;
    inst->sampleCopyCap = 0u;
    free(inst);
    return noErr;
}

static Boolean pluginCanAcceptFormat(
    Tb376fcVtPluginInstance *inst,
    CMVideoFormatDescriptionRef newFormatDesc) {
    if (!inst || !newFormatDesc) return false;
    Tb376fcVtParamSetSlice slices[16];
    Tb376fcVtDecoderConfig cfg;
    if (!extractFormatConfig(newFormatDesc, &cfg, slices, 16u)) {
        return false;
    }
    return tb376fc_vt_decoder_can_accept_format_change(
        &inst->core, cfg.codec_fourcc, cfg.width, cfg.height, cfg.nal_length_size);
}

static OSStatus pluginResetForFormat(
    Tb376fcVtPluginInstance *inst,
    CMVideoFormatDescriptionRef newFormatDesc) {
    if (!inst || !newFormatDesc) return kVTParameterErr;
    Tb376fcVtParamSetSlice slices[16];
    Tb376fcVtDecoderConfig cfg;
    if (!extractFormatConfig(newFormatDesc, &cfg, slices, 16u)) {
        return kVTVideoDecoderUnsupportedDataFormatErr;
    }
    return errnoToOSStatus(
        tb376fc_vt_decoder_update_param_sets(&inst->core, cfg.param_sets, cfg.param_set_count));
}

static OSStatus pluginCopyProperty(
    Tb376fcVtPluginInstance * /*inst*/,
    CFStringRef propertyKey,
    CFAllocatorRef /*allocator*/,
    void *propertyValueOut) {
    if (!propertyKey || !propertyValueOut) return kVTParameterErr;
    if (CFEqual(propertyKey, kVTDecompressionPropertyKey_UsingHardwareAcceleratedVideoDecoder)) {
        *static_cast<CFTypeRef *>(propertyValueOut) = CFRetain(kCFBooleanTrue);
        return noErr;
    }
    return kVTPropertyNotSupportedErr;
}

static const Tb376fcVtDecoderVTable kTb376fcVtVTable = {
    1,
    pluginBeginSession,
    pluginDecodeFrame,
    pluginWaitForAsync,
    pluginEndSession,
    pluginCanAcceptFormat,
    pluginResetForFormat,
    pluginCopyProperty
};

static CFDictionaryRef buildDecoderInfoDict(CMVideoCodecType codecType) {
    CFMutableDictionaryRef dict = CFDictionaryCreateMutable(
        kCFAllocatorDefault, 8,
        &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    if (!dict) return nullptr;

    const int32_t codecVal = static_cast<int32_t>(codecType);
    const int32_t ratingVal = 100;
    const int32_t maxLevelVal = (codecType == kCMVideoCodecType_H264) ? 62 : 186;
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

}  // namespace

extern "C" {

TB376FC_VT_EXPORT
OSStatus Tb376fcVpuVTDecoderFactory(
    CFAllocatorRef /*allocator*/,
    VTDecoderSessionRef session,
    CFDictionaryRef decoderSpecification,
    CMVideoFormatDescriptionRef videoFormatDescription,
    VTVideoDecoderRef *decoderOut) {
    if (!decoderOut) return kVTParameterErr;
    *decoderOut = nullptr;

    auto *inst = static_cast<Tb376fcVtPluginInstance *>(calloc(1u, sizeof(Tb376fcVtPluginInstance)));
    if (!inst) return kVTAllocationFailedErr;

    inst->vtable = &kTb376fcVtVTable;
    inst->vtSession = session;
    inst->lastDuration = kCMTimeInvalid;

    Tb376fcVtEmitOps emitOps{};
    emitOps.ctx = inst;
    emitOps.configure_pixel_buffer_attrs = vtEmitConfigurePixelBufferAttrs;
    emitOps.acquire_pixel_buffer = vtEmitAcquirePixelBuffer;
    emitOps.emit_pixel_buffer = vtEmitPixelBuffer;
    emitOps.release_pixel_buffer = vtEmitReleasePixelBuffer;
    tb376fc_vt_decoder_init(&inst->core, nullptr, &emitOps);

    if (videoFormatDescription != nullptr) {
        const OSStatus st = pluginBeginSession(inst, videoFormatDescription, decoderSpecification);
        if (st != noErr) {
            pluginEndSession(inst);
            return st;
        }
    }

    *decoderOut = reinterpret_cast<VTVideoDecoderRef>(inst);
    return noErr;
}

TB376FC_VT_EXPORT
bool tb376fc_vpu_vt_is_hw_ready(void) {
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
    if (VTRegisterVideoDecoderWithInfo == nullptr) {
        return -ENOTSUP;
    }
    if (!tb376fc_vpu_vt_is_hw_ready()) {
        return -ENODEV;
    }

    const CMVideoCodecType codecs[2] = {
        kCMVideoCodecType_H264,
        kCMVideoCodecType_HEVC
    };
    for (uint32_t i = 0u; i < 2u; ++i) {
        CFDictionaryRef info = buildDecoderInfoDict(codecs[i]);
        if (!info) return -ENOMEM;
        const OSStatus st = VTRegisterVideoDecoderWithInfo(
            Tb376fcVpuVTDecoderFactory, codecs[i], info);
        CFRelease(info);
        if (st != noErr) {
            return static_cast<int32_t>(st);
        }
    }
    return 0;
}

}  // extern "C"

#else /* Non-Apple host build stub */

extern "C" {
bool tb376fc_vpu_vt_is_hw_ready(void) { return false; }
int32_t tb376fc_vpu_vt_register_decoders(void) { return -95; }
}

#endif
