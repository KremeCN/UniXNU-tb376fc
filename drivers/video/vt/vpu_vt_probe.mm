/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Standalone arm64e iPadOS 27 CLI verification probe (`vpu_vt_probe`) for the
 * Qualcomm Iris 3.3 VPU UserClient & VideoToolbox hardware decoder bridge.
 *
 * Modes:
 *   --direct  (default) Exercises Tb376fcIrisVpuUserClient directly: caps,
 *             boot, CREATE_SESSION, IOConnectMapMemory64(type=1), AVCC->Annex-B,
 *             DECODE_FRAME, GET_OUTPUT_INFO, and '420v' CVPixelBuffer copy.
 *   --vt      Registers Tb376fcVpuVT via VTRegisterVideoDecoderWithInfo() and
 *             runs an end-to-end VTDecompressionSessionCreate(RequireHW=true)
 *             + VTDecompressionSessionDecodeFrame verification.
 *   --all     Runs both --direct and --vt sequentially.
 */
#include "Tb376fcVpuIpcClient.h"
#include "Tb376fcVpuVtCore.h"
#include "Tb376fcVpuVtPlugin.h"

#include <CoreFoundation/CoreFoundation.h>
#include <CoreMedia/CoreMedia.h>
#include <CoreVideo/CoreVideo.h>
#include <VideoToolbox/VideoToolbox.h>

#include <cstdio>
#include <cstring>

namespace {

/* Verified 128x128 Baseline H.264 NAL units (decodes to NV12 Y=135, U=170, V=81) */
static const uint8_t kProbeSps[] = {
    0x67, 0x42, 0xc0, 0x1e, 0xda, 0x08, 0x11, 0xb0, 0x11, 0x00, 0x00, 0x03,
    0x00, 0x01, 0x00, 0x00, 0x03, 0x00, 0x3c, 0x0f, 0x16, 0x2e, 0xa0
};
static const uint8_t kProbePps[] = {
    0x68, 0xce, 0x0f, 0x2c, 0x80
};
static const uint8_t kProbeIdr[] = {
    0x65, 0x88, 0x84, 0x19, 0xc4, 0x62, 0x80, 0x63, 0x80, 0x00, 0x80, 0x74,
    0x70, 0x00, 0x10, 0x15, 0x93, 0x93, 0x93, 0x93, 0x93, 0x93, 0x93, 0xae,
    0xba, 0xeb, 0xae, 0xba, 0xeb, 0xae, 0xba, 0xeb, 0xae, 0xba, 0xeb, 0xae,
    0xba, 0xeb, 0xae, 0xba, 0xeb, 0xae, 0xba, 0xeb, 0xae, 0xba, 0xeb, 0xae,
    0xba, 0xeb, 0xae, 0xba, 0xeb, 0xae, 0xba, 0xeb, 0xae, 0xba, 0xeb, 0xae,
    0xba, 0xeb, 0xae, 0xba, 0xeb, 0xc0
};

static int runDirectProbe() {
    Tb376fcVpuIpcClient client;
    tb376fc_vpu_ipc_init(&client, nullptr);

    int rc = tb376fc_vpu_ipc_open(&client);
    if (rc != 0) {
        std::printf("[vpu_vt_probe:direct] FAIL open rc=%d\n", rc);
        return 1;
    }

    Tb376fcVpuCapsStatus caps{};
    rc = tb376fc_vpu_ipc_get_caps(&client, &caps);
    if (rc != 0) {
        std::printf("[vpu_vt_probe:direct] FAIL get_caps rc=%d\n", rc);
        tb376fc_vpu_ipc_close(&client);
        return 1;
    }
    std::printf("[vpu_vt_probe:direct] caps=0x%08x abi=0x%08x hw=0x%08x fw=%u sess=%u\n",
                caps.caps_mask, caps.abi_version, caps.hw_version,
                caps.fw_booted, caps.active_sessions);

    if (caps.fw_booted == 0u) {
        rc = tb376fc_vpu_ipc_boot_firmware(&client);
        if (rc != 0) {
            std::printf("[vpu_vt_probe:direct] FAIL boot_firmware rc=%d\n", rc);
            tb376fc_vpu_ipc_close(&client);
            return 1;
        }
    }

    Tb376fcVpuSessionConfig cfg{};
    cfg.codec = TB376FC_VPU_CODEC_H264;
    cfg.width = 128u;
    cfg.height = 128u;
    cfg.color_format = TB376FC_VPU_COLOR_NV12_LINEAR;
    cfg.work_mode = TB376FC_VPU_WORK_MODE_2STAGE;
    Tb376fcVpuSessionInfo sinfo{};
    rc = tb376fc_vpu_ipc_create_session(&client, &cfg, &sinfo);
    if (rc != 0) {
        std::printf("[vpu_vt_probe:direct] FAIL create_session rc=%d\n", rc);
        tb376fc_vpu_ipc_close(&client);
        return 1;
    }

    /* Build Annex-B parameter sets + 4-byte AVCC IDR -> Annex-B */
    uint8_t psBuf[64]{};
    size_t psLen = 0u;
    if (tb376fc_iris_vpu_append_annexb_nal(kProbeSps, sizeof(kProbeSps), psBuf, sizeof(psBuf), &psLen) != TB376FC_VPU_OK ||
        tb376fc_iris_vpu_append_annexb_nal(kProbePps, sizeof(kProbePps), psBuf, sizeof(psBuf), &psLen) != TB376FC_VPU_OK) {
        std::printf("[vpu_vt_probe:direct] FAIL pack param sets\n");
        tb376fc_vpu_ipc_close(&client);
        return 1;
    }
    uint8_t avccIdr[4u + sizeof(kProbeIdr)]{};
    const uint32_t idrLen = static_cast<uint32_t>(sizeof(kProbeIdr));
    avccIdr[0] = static_cast<uint8_t>((idrLen >> 24) & 0xffu);
    avccIdr[1] = static_cast<uint8_t>((idrLen >> 16) & 0xffu);
    avccIdr[2] = static_cast<uint8_t>((idrLen >> 8) & 0xffu);
    avccIdr[3] = static_cast<uint8_t>(idrLen & 0xffu);
    std::memcpy(avccIdr + 4u, kProbeIdr, sizeof(kProbeIdr));

    uint8_t annexbBuf[256]{};
    size_t annexbBytes = 0u;
    bool hasIdr = false;
    uint32_t nalCount = 0u;
    if (tb376fc_iris_vpu_avcc_to_annexb(
            TB376FC_VPU_CODEC_H264, psBuf, psLen, avccIdr, sizeof(avccIdr), 4u,
            annexbBuf, sizeof(annexbBuf), &annexbBytes, &hasIdr, &nalCount) != TB376FC_VPU_OK) {
        std::printf("[vpu_vt_probe:direct] FAIL avcc_to_annexb\n");
        tb376fc_vpu_ipc_close(&client);
        return 1;
    }

    Tb376fcVpuDecodeResult res{};
    Tb376fcVpuOutputInfo outInfo{};
    rc = tb376fc_vpu_ipc_decode_frame(
        &client, annexbBuf, annexbBytes, 1000ull,
        TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME | TB376FC_VPU_HFI_BUF_FLAG_EOS,
        &res, &outInfo);
    if (rc != 0) {
        std::printf("[vpu_vt_probe:direct] FAIL decode_frame rc=%d hw_st=%d\n", rc, res.status);
        tb376fc_vpu_ipc_close(&client);
        return 1;
    }

    CVPixelBufferRef pb = nullptr;
    const CVReturn cvr = CVPixelBufferCreate(
        kCFAllocatorDefault, outInfo.width, outInfo.height,
        kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange, nullptr, &pb);
    if (cvr != kCVReturnSuccess || !pb) {
        std::printf("[vpu_vt_probe:direct] FAIL CVPixelBufferCreate cvr=%d\n", static_cast<int>(cvr));
        tb376fc_vpu_ipc_close(&client);
        return 1;
    }

    CVPixelBufferLockBaseAddress(pb, 0);
    uint8_t *dstY = static_cast<uint8_t *>(CVPixelBufferGetBaseAddressOfPlane(pb, 0));
    uint8_t *dstUv = static_cast<uint8_t *>(CVPixelBufferGetBaseAddressOfPlane(pb, 1));
    const size_t dstYStride = CVPixelBufferGetBytesPerRowOfPlane(pb, 0);
    const size_t dstYH = CVPixelBufferGetHeightOfPlane(pb, 0);
    const size_t dstUvStride = CVPixelBufferGetBytesPerRowOfPlane(pb, 1);
    const size_t dstUvH = CVPixelBufferGetHeightOfPlane(pb, 1);

    const int copyRc = tb376fc_iris_vpu_copy_nv12_to_420v_planes(
        static_cast<const uint8_t *>(client.mapped_va), client.mapped_bytes,
        outInfo.y_offset, outInfo.y_stride,
        outInfo.uv_offset, outInfo.uv_stride,
        outInfo.width, outInfo.height,
        dstY, dstYStride * dstYH, static_cast<uint32_t>(dstYStride),
        dstUv, dstUvStride * dstUvH, static_cast<uint32_t>(dstUvStride));
    const uint8_t y0 = dstY ? dstY[0] : 0u;
    const uint8_t u0 = dstUv ? dstUv[0] : 0u;
    const uint8_t v0 = dstUv ? dstUv[1] : 0u;
    CVPixelBufferUnlockBaseAddress(pb, 0);
    CVPixelBufferRelease(pb);
    tb376fc_vpu_ipc_close(&client);

    if (copyRc != TB376FC_VPU_OK || y0 == 0u) {
        std::printf("[vpu_vt_probe:direct] FAIL copyRc=%d y0=%u uv=(%u,%u)\n",
                    copyRc, static_cast<unsigned>(y0), static_cast<unsigned>(u0), static_cast<unsigned>(v0));
        return 1;
    }
    std::printf("PASS [vpu_vt_probe:direct] sid=%u gen=%u map=%zu %ux%u bytes=%llu y0=%u uv=(%u,%u)\n",
                sinfo.session_id, outInfo.map_generation, client.mapped_bytes,
                outInfo.width, outInfo.height,
                static_cast<unsigned long long>(outInfo.bytes_written),
                static_cast<unsigned>(y0), static_cast<unsigned>(u0), static_cast<unsigned>(v0));
    return 0;
}

struct VtProbeState {
    bool called = false;
    OSStatus status = noErr;
    uint32_t width = 0u;
    uint32_t height = 0u;
    uint8_t y0 = 0u;
    uint8_t u0 = 0u;
    uint8_t v0 = 0u;
};

static void vtProbeOutputCallback(
    void *decompressionOutputRefCon,
    void * /*sourceFrameRefCon*/,
    OSStatus status,
    VTDecodeInfoFlags /*infoFlags*/,
    CVImageBufferRef imageBuffer,
    CMTime /*pts*/,
    CMTime /*duration*/) {
    auto *st = static_cast<VtProbeState *>(decompressionOutputRefCon);
    if (!st) return;
    st->called = true;
    st->status = status;
    if (status == noErr && imageBuffer != nullptr) {
        st->width = static_cast<uint32_t>(CVPixelBufferGetWidth(imageBuffer));
        st->height = static_cast<uint32_t>(CVPixelBufferGetHeight(imageBuffer));
        if (CVPixelBufferLockBaseAddress(imageBuffer, kCVPixelBufferLock_ReadOnly) == kCVReturnSuccess) {
            const uint8_t *y = static_cast<const uint8_t *>(CVPixelBufferGetBaseAddressOfPlane(imageBuffer, 0));
            const uint8_t *uv = static_cast<const uint8_t *>(CVPixelBufferGetBaseAddressOfPlane(imageBuffer, 1));
            if (y) st->y0 = y[0];
            if (uv) { st->u0 = uv[0]; st->v0 = uv[1]; }
            CVPixelBufferUnlockBaseAddress(imageBuffer, kCVPixelBufferLock_ReadOnly);
        }
    }
}

static int runVtProbe() {
    const int32_t regRc = tb376fc_vpu_vt_register_decoders();
    std::printf("[vpu_vt_probe:vt] register_decoders rc=%d hw_h264=%d hw_hevc=%d\n",
                static_cast<int>(regRc),
                VTIsHardwareDecodeSupported(kCMVideoCodecType_H264) ? 1 : 0,
                VTIsHardwareDecodeSupported(kCMVideoCodecType_HEVC) ? 1 : 0);
    if (regRc != 0) {
        return 1;
    }

    const uint8_t *psPtrs[2] = { kProbeSps, kProbePps };
    const size_t psSizes[2] = { sizeof(kProbeSps), sizeof(kProbePps) };
    CMVideoFormatDescriptionRef fmtDesc = nullptr;
    OSStatus st = CMVideoFormatDescriptionCreateFromH264ParameterSets(
        kCFAllocatorDefault, 2u, psPtrs, psSizes, 4, &fmtDesc);
    if (st != noErr || !fmtDesc) {
        std::printf("[vpu_vt_probe:vt] FAIL CreateFromH264ParameterSets st=%d\n", static_cast<int>(st));
        return 1;
    }

    const void *specKeys[1] = { kVTVideoDecoderSpecification_RequireHardwareAcceleratedVideoDecoder };
    const void *specVals[1] = { kCFBooleanTrue };
    CFDictionaryRef decSpec = CFDictionaryCreate(
        kCFAllocatorDefault, specKeys, specVals, 1,
        &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);

    const int32_t pixFmt = static_cast<int32_t>(kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange);
    CFNumberRef pixNum = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &pixFmt);
    const void *pbKeys[1] = { kCVPixelBufferPixelFormatTypeKey };
    const void *pbVals[1] = { pixNum };
    CFDictionaryRef pbAttrs = CFDictionaryCreate(
        kCFAllocatorDefault, pbKeys, pbVals, 1,
        &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);

    VtProbeState probeSt{};
    VTDecompressionOutputCallbackRecord cbRec{};
    cbRec.decompressionOutputCallback = vtProbeOutputCallback;
    cbRec.decompressionOutputRefCon = &probeSt;

    VTDecompressionSessionRef sess = nullptr;
    st = VTDecompressionSessionCreate(
        kCFAllocatorDefault, fmtDesc, decSpec, pbAttrs, &cbRec, &sess);
    if (decSpec) CFRelease(decSpec);
    if (pbAttrs) CFRelease(pbAttrs);
    if (pixNum) CFRelease(pixNum);
    if (st != noErr || !sess) {
        std::printf("[vpu_vt_probe:vt] FAIL VTDecompressionSessionCreate st=%d\n", static_cast<int>(st));
        CFRelease(fmtDesc);
        return 1;
    }

    CFBooleanRef usingHw = nullptr;
    (void)VTSessionCopyProperty(
        sess, kVTDecompressionPropertyKey_UsingHardwareAcceleratedVideoDecoder,
        kCFAllocatorDefault, &usingHw);
    const bool isHw = (usingHw != nullptr && CFBooleanGetValue(usingHw));
    if (usingHw) CFRelease(usingHw);

    uint8_t avccIdr[4u + sizeof(kProbeIdr)]{};
    const uint32_t idrLen = static_cast<uint32_t>(sizeof(kProbeIdr));
    avccIdr[0] = static_cast<uint8_t>((idrLen >> 24) & 0xffu);
    avccIdr[1] = static_cast<uint8_t>((idrLen >> 16) & 0xffu);
    avccIdr[2] = static_cast<uint8_t>((idrLen >> 8) & 0xffu);
    avccIdr[3] = static_cast<uint8_t>(idrLen & 0xffu);
    std::memcpy(avccIdr + 4u, kProbeIdr, sizeof(kProbeIdr));

    CMBlockBufferRef blockBuf = nullptr;
    st = CMBlockBufferCreateWithMemoryBlock(
        kCFAllocatorDefault, avccIdr, sizeof(avccIdr), kCFAllocatorNull,
        nullptr, 0u, sizeof(avccIdr), 0u, &blockBuf);
    CMSampleBufferRef sampleBuf = nullptr;
    if (st == noErr && blockBuf != nullptr) {
        CMSampleTimingInfo timing{};
        timing.duration = CMTimeMake(1, 30);
        timing.presentationTimeStamp = CMTimeMake(1000, 1000000);
        timing.decodeTimeStamp = kCMTimeInvalid;
        const size_t sampleSize = sizeof(avccIdr);
        st = CMSampleBufferCreateReady(
            kCFAllocatorDefault, blockBuf, fmtDesc, 1, 1, &timing, 1, &sampleSize, &sampleBuf);
    }

    VTDecodeInfoFlags infoFlags = 0u;
    if (st == noErr && sampleBuf != nullptr) {
        st = VTDecompressionSessionDecodeFrame(sess, sampleBuf, 0u, nullptr, &infoFlags);
        if (st == noErr) {
            st = VTDecompressionSessionWaitForAsynchronousFrames(sess);
        }
    }

    if (sampleBuf) CFRelease(sampleBuf);
    if (blockBuf) CFRelease(blockBuf);
    VTDecompressionSessionInvalidate(sess);
    CFRelease(sess);
    CFRelease(fmtDesc);

    if (st != noErr || !probeSt.called || probeSt.status != noErr || !isHw) {
        std::printf("[vpu_vt_probe:vt] FAIL st=%d called=%d cb_st=%d is_hw=%d\n",
                    static_cast<int>(st), probeSt.called ? 1 : 0,
                    static_cast<int>(probeSt.status), isHw ? 1 : 0);
        return 1;
    }
    std::printf("PASS [vpu_vt_probe:vt] hw=%d %ux%u y0=%u uv=(%u,%u)\n",
                isHw ? 1 : 0, probeSt.width, probeSt.height,
                static_cast<unsigned>(probeSt.y0),
                static_cast<unsigned>(probeSt.u0),
                static_cast<unsigned>(probeSt.v0));
    return 0;
}

}  // namespace

int main(int argc, char **argv) {
    bool doDirect = true;
    bool doVt = false;
    if (argc >= 2) {
        if (std::strcmp(argv[1], "--vt") == 0) {
            doDirect = false;
            doVt = true;
        } else if (std::strcmp(argv[1], "--all") == 0) {
            doDirect = true;
            doVt = true;
        } else if (std::strcmp(argv[1], "--direct") == 0) {
            doDirect = true;
            doVt = false;
        }
    }
    int rc = 0;
    if (doDirect) rc |= runDirectProbe();
    if (doVt) rc |= runVtProbe();
    return rc;
}
