/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Host ASan+UBSan test suite for the Qualcomm Iris 3.3 VideoToolbox hardware
 * decoder bridge (`Tb376fcVpuIpcClient` + `Tb376fcVpuVtCore` + `Tb376fcVpuFmt`).
 */
#include "Tb376fcVpuVtCore.h"

#include <cassert>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <memory>
#include <vector>

namespace {

struct MockConn {
    bool open = false;
    uint32_t sessionId = 0u;
    uint32_t codec = 0u;
    uint32_t width = 0u;
    uint32_t height = 0u;
    uint32_t profileFlags = 0u;
    uint32_t mapGen = 0u;
    std::vector<uint8_t> outDma;
    uint32_t lastRawOff = 0u;
    Tb376fcVpuDecodeResult lastRes{};
    std::vector<uint8_t> lastInput;
    uint32_t lastFlags = 0u;
    uint64_t lastPts = 0ull;
    bool injectPsc = false;
    uint32_t pscW = 0u;
    uint32_t pscH = 0u;
    uint32_t pscRawOff = 0u;
    bool injectDecodeFail = false;
    bool injectCorruptOffset = false;
};

struct MockVpuKernel {
    uint32_t capsMask =
        TB376FC_VPU_CAPS_CODEC_H264 |
        TB376FC_VPU_CAPS_CODEC_HEVC |
        TB376FC_VPU_CAPS_FMT_NV12_LINEAR |
        TB376FC_VPU_CAPS_MAPPED_OUTPUT |
        TB376FC_VPU_CAPS_OOB_INPUT |
        TB376FC_VPU_CAPS_MULTI_SESSION;
    bool fwBooted = false;
    uint32_t bootCalls = 0u;
    uint32_t nextSid = 10u;
    uint32_t mapCalls = 0u;
    uint32_t unmapCalls = 0u;
    uint32_t decodeCalls = 0u;
    bool failCreateSession = false;
    MockConn conns[8];

    MockConn *lookup(uintptr_t handle) {
        if (handle == 0u || handle > 8u) return nullptr;
        MockConn *mc = &conns[handle - 1u];
        return mc->open ? mc : nullptr;
    }

    static uint8_t patternY(uint32_t sid, uint32_t x, uint32_t y) {
        return static_cast<uint8_t>(((sid * 17u) + (y * 5u) + (x * 3u)) & 0xffu);
    }
    static uint8_t patternUv(uint32_t sid, uint32_t x, uint32_t y) {
        return static_cast<uint8_t>((0x40u + (sid * 11u) + (y * 7u) + x) & 0xffu);
    }

    void fillPattern(MockConn *mc, uint32_t rawOff) {
        Tb376fcVpu420vLayout lay{};
        assert(tb376fc_iris_vpu_calc_420v_layout(mc->width, mc->height, TB376FC_VPU_COLOR_NV12_LINEAR, &lay) == TB376FC_VPU_OK);
        const size_t need = static_cast<size_t>(lay.total_bytes + rawOff);
        if (mc->outDma.size() < need) {
            mc->outDma.assign(need + 65536u, 0x33u);
            mc->mapGen += 1u;
        }
        std::memset(mc->outDma.data(), 0x22, mc->outDma.size());
        for (uint32_t y = 0u; y < mc->height; ++y) {
            for (uint32_t x = 0u; x < mc->width; ++x) {
                mc->outDma[rawOff + lay.y_offset + y * lay.y_stride + x] = patternY(mc->sessionId, x, y);
            }
        }
        for (uint32_t y = 0u; y < mc->height / 2u; ++y) {
            for (uint32_t x = 0u; x < mc->width; ++x) {
                mc->outDma[rawOff + lay.uv_offset + y * lay.uv_stride + x] = patternUv(mc->sessionId, x, y);
            }
        }
        mc->lastRawOff = rawOff;
    }

    static int openFn(void *raw, const char *name, uintptr_t *outConn) {
        auto *k = static_cast<MockVpuKernel *>(raw);
        assert(std::strcmp(name, TB376FC_VPU_SERVICE_NAME) == 0);
        for (size_t i = 0u; i < 8u; ++i) {
            if (!k->conns[i].open) {
                k->conns[i] = MockConn{};
                k->conns[i].open = true;
                *outConn = i + 1u;
                return 0;
            }
        }
        return -EBUSY;
    }

    static void closeFn(void *raw, uintptr_t handle) {
        auto *k = static_cast<MockVpuKernel *>(raw);
        if (MockConn *mc = k->lookup(handle)) {
            mc->open = false;
            mc->sessionId = 0u;
            mc->outDma.clear();
        }
    }

    static int callFn(
        void *raw,
        uintptr_t handle,
        uint32_t selector,
        const uint64_t *scalarIn,
        uint32_t scalarInCnt,
        const void *structIn,
        size_t structInBytes,
        uint64_t * /*scalarOut*/,
        uint32_t * /*scalarOutCnt*/,
        void *structOut,
        size_t *structOutBytes) {
        auto *k = static_cast<MockVpuKernel *>(raw);
        MockConn *mc = k->lookup(handle);
        if (!mc) return -EBADF;

        switch (selector) {
            case TB376FC_VPU_UC_GET_CAPS_AND_STATUS: {
                assert(structOut && structOutBytes && *structOutBytes >= sizeof(Tb376fcVpuCapsStatus));
                Tb376fcVpuCapsStatus caps{};
                caps.abi_version = TB376FC_VPU_ABI_VERSION;
                caps.caps_mask = k->capsMask;
                caps.fw_booted = k->fwBooted ? 1u : 0u;
                caps.max_width = TB376FC_VPU_MAX_DIM;
                caps.max_height = TB376FC_VPU_MAX_DIM;
                std::memcpy(structOut, &caps, sizeof(caps));
                *structOutBytes = sizeof(caps);
                return 0;
            }
            case TB376FC_VPU_UC_BOOT_FIRMWARE:
                k->bootCalls += 1u;
                k->fwBooted = true;
                return 0;
            case TB376FC_VPU_UC_CREATE_SESSION: {
                if (k->failCreateSession) return -EBUSY;
                assert(structIn && structInBytes == sizeof(Tb376fcVpuSessionConfig));
                assert(structOut && structOutBytes && *structOutBytes >= sizeof(Tb376fcVpuSessionInfo));
                Tb376fcVpuSessionConfig cfg{};
                std::memcpy(&cfg, structIn, sizeof(cfg));
                Tb376fcVpu420vLayout lay{};
                if (tb376fc_iris_vpu_calc_420v_layout(cfg.width, cfg.height, cfg.color_format, &lay) != TB376FC_VPU_OK) {
                    return -EINVAL;
                }
                mc->sessionId = k->nextSid++;
                mc->codec = cfg.codec;
                mc->width = cfg.width;
                mc->height = cfg.height;
                mc->profileFlags = cfg.reserved;
                mc->outDma.assign(static_cast<size_t>(lay.total_bytes) + 65536u, 0u);
                mc->mapGen = 1u;
                mc->lastRawOff = 0u;
                mc->lastRes = Tb376fcVpuDecodeResult{};
                Tb376fcVpuSessionInfo info{};
                info.session_id = mc->sessionId;
                info.codec = cfg.codec;
                info.width = lay.width;
                info.height = lay.height;
                info.color_format = lay.color_format;
                info.y_stride = lay.y_stride;
                info.y_scanlines = lay.y_scanlines;
                info.uv_stride = lay.uv_stride;
                info.uv_scanlines = lay.uv_scanlines;
                info.min_out_bufs = 4u;
                info.y_offset = lay.y_offset;
                info.uv_offset = lay.uv_offset;
                info.total_bytes = lay.total_bytes;
                std::memcpy(structOut, &info, sizeof(info));
                *structOutBytes = sizeof(info);
                return 0;
            }
            case TB376FC_VPU_UC_DECODE_FRAME: {
                assert(scalarIn && scalarInCnt >= 3u);
                assert(structIn && structInBytes > 0u && structInBytes <= TB376FC_VPU_MAX_NAL_BYTES);
                assert(structOut && structOutBytes && *structOutBytes >= sizeof(Tb376fcVpuDecodeResult));
                assert(static_cast<uint32_t>(scalarIn[0]) == mc->sessionId);
                k->decodeCalls += 1u;
                mc->lastInput.assign(
                    static_cast<const uint8_t *>(structIn),
                    static_cast<const uint8_t *>(structIn) + structInBytes);
                mc->lastPts = scalarIn[1];
                mc->lastFlags = static_cast<uint32_t>(scalarIn[2]);

                /* Validate Annex-B just like Tb376fcVpuCtrl.cpp */
                if (tb376fc_iris_vpu_validate_annexb(mc->codec, mc->lastInput.data(), mc->lastInput.size(), nullptr, nullptr) != TB376FC_VPU_OK) {
                    return -EIO;
                }
                if (mc->injectDecodeFail) {
                    Tb376fcVpuDecodeResult failRes{};
                    failRes.status = TB376FC_VPU_ERR_HW_ERROR;
                    failRes.session_id = mc->sessionId;
                    std::memcpy(structOut, &failRes, sizeof(failRes));
                    *structOutBytes = sizeof(failRes);
                    return -EIO;
                }

                uint32_t pscFlag = 0u;
                uint32_t rawOff = 0u;
                if (mc->injectPsc) {
                    mc->width = mc->pscW;
                    mc->height = mc->pscH;
                    rawOff = mc->pscRawOff;
                    mc->injectPsc = false;
                    pscFlag = 1u;
                }
                k->fillPattern(mc, rawOff);
                Tb376fcVpu420vLayout lay{};
                assert(tb376fc_iris_vpu_calc_420v_layout(mc->width, mc->height, TB376FC_VPU_COLOR_NV12_LINEAR, &lay) == TB376FC_VPU_OK);
                Tb376fcVpuDecodeResult res{};
                res.status = TB376FC_VPU_OK;
                res.session_id = mc->sessionId;
                res.width = lay.width;
                res.height = lay.height;
                res.y_stride = lay.y_stride;
                res.uv_stride = lay.uv_stride;
                res.uv_offset = lay.uv_offset + rawOff;
                res.bytes_written = lay.total_bytes;
                res.pts_ns = mc->lastPts;
                res.flags = mc->lastFlags;
                res.psc_changed = pscFlag;
                mc->lastRes = res;
                std::memcpy(structOut, &res, sizeof(res));
                *structOutBytes = sizeof(res);
                return 0;
            }
            case TB376FC_VPU_UC_GET_OUTPUT_INFO: {
                assert(scalarIn && scalarInCnt >= 1u);
                assert(structOut && structOutBytes && *structOutBytes >= sizeof(Tb376fcVpuOutputInfo));
                assert(static_cast<uint32_t>(scalarIn[0]) == mc->sessionId);
                Tb376fcVpu420vLayout lay{};
                assert(tb376fc_iris_vpu_calc_420v_layout(mc->width, mc->height, TB376FC_VPU_COLOR_NV12_LINEAR, &lay) == TB376FC_VPU_OK);
                Tb376fcVpuOutputInfo out{};
                out.session_id = mc->sessionId;
                out.map_generation = mc->mapGen;
                out.map_bytes = static_cast<uint32_t>(mc->outDma.size());
                out.width = lay.width;
                out.height = lay.height;
                out.color_format = TB376FC_VPU_COLOR_NV12_LINEAR;
                out.y_stride = lay.y_stride;
                out.uv_stride = lay.uv_stride;
                out.y_offset = mc->injectCorruptOffset ? (mc->outDma.size() + 4096u) : (lay.y_offset + mc->lastRawOff);
                out.uv_offset = lay.uv_offset + mc->lastRawOff;
                out.bytes_written = mc->lastRes.bytes_written;
                out.pts_ns = mc->lastRes.pts_ns;
                out.flags = mc->lastRes.flags;
                out.psc_changed = mc->lastRes.psc_changed;
                std::memcpy(structOut, &out, sizeof(out));
                *structOutBytes = sizeof(out);
                return 0;
            }
            case TB376FC_VPU_UC_DRAIN_AND_DESTROY_SESSION:
                assert(scalarIn && scalarInCnt >= 1u && static_cast<uint32_t>(scalarIn[0]) == mc->sessionId);
                mc->sessionId = 0u;
                return 0;
            default:
                return -ENOTSUP;
        }
    }

    static int mapFn(void *raw, uintptr_t handle, uint32_t memType, void **outVa, size_t *outBytes) {
        auto *k = static_cast<MockVpuKernel *>(raw);
        MockConn *mc = k->lookup(handle);
        if (!mc || memType != TB376FC_VPU_UC_MEM_TYPE_OUTPUT || mc->outDma.empty()) return -EINVAL;
        k->mapCalls += 1u;
        *outVa = mc->outDma.data();
        *outBytes = mc->outDma.size();
        return 0;
    }

    static void unmapFn(void *raw, uintptr_t handle, uint32_t memType, void *va, size_t bytes) {
        auto *k = static_cast<MockVpuKernel *>(raw);
        assert(handle != 0u && memType == TB376FC_VPU_UC_MEM_TYPE_OUTPUT && va != nullptr && bytes > 0u);
        k->unmapCalls += 1u;
    }

    Tb376fcVpuIpcOps ops() {
        Tb376fcVpuIpcOps o{};
        o.ctx = this;
        o.service_open = openFn;
        o.service_close = closeFn;
        o.call_method = callFn;
        o.map_memory = mapFn;
        o.unmap_memory = unmapFn;
        return o;
    }
};

struct MockPixelBuffer {
    uint32_t width = 0u;
    uint32_t height = 0u;
    uint32_t pixelFormat = 0u;
    uint32_t yStride = 0u;
    uint32_t uvStride = 0u;
    std::vector<uint8_t> yPlane;
    std::vector<uint8_t> uvPlane;
};

struct EmittedFrame {
    void *refcon = nullptr;
    uint64_t ptsNs = 0ull;
    int32_t status = 0;
    uint32_t infoFlags = 0u;
    std::unique_ptr<MockPixelBuffer> pb;
};

struct MockVtSession {
    uint32_t configureCalls = 0u;
    uint32_t lastCfgW = 0u;
    uint32_t lastCfgH = 0u;
    uint32_t lastCfgFmt = 0u;
    uint32_t lastCfgAlign = 0u;
    uint32_t acquireCalls = 0u;
    uint32_t releaseCalls = 0u;
    uint32_t extraStridePad = 16u; /* Non-128B stride to force stride-adjusted copy */
    std::vector<EmittedFrame> emitted;

    static int cfgFn(void *raw, uint32_t w, uint32_t h, uint32_t fmt, uint32_t align) {
        auto *s = static_cast<MockVtSession *>(raw);
        s->configureCalls += 1u;
        s->lastCfgW = w;
        s->lastCfgH = h;
        s->lastCfgFmt = fmt;
        s->lastCfgAlign = align;
        return 0;
    }

    static int acquireFn(void *raw, uint32_t w, uint32_t h, uint32_t fmt, Tb376fcVtPixelBufferView *out) {
        auto *s = static_cast<MockVtSession *>(raw);
        s->acquireCalls += 1u;
        auto *pb = new MockPixelBuffer();
        pb->width = w;
        pb->height = h;
        pb->pixelFormat = fmt;
        pb->yStride = w + s->extraStridePad;
        pb->uvStride = w + s->extraStridePad + 16u;
        pb->yPlane.assign(static_cast<size_t>(pb->yStride) * h, 0xeeu);
        pb->uvPlane.assign(static_cast<size_t>(pb->uvStride) * (h / 2u), 0xddu);
        out->handle = pb;
        out->y_ptr = pb->yPlane.data();
        out->y_bytes = pb->yPlane.size();
        out->y_stride = pb->yStride;
        out->uv_ptr = pb->uvPlane.data();
        out->uv_bytes = pb->uvPlane.size();
        out->uv_stride = pb->uvStride;
        out->width = w;
        out->height = h;
        out->pixel_format = fmt;
        return 0;
    }

    static int emitFn(void *raw, void *refcon, void *pbHandle, uint64_t ptsNs, int32_t status, uint32_t flags) {
        auto *s = static_cast<MockVtSession *>(raw);
        EmittedFrame f;
        f.refcon = refcon;
        f.ptsNs = ptsNs;
        f.status = status;
        f.infoFlags = flags;
        f.pb.reset(static_cast<MockPixelBuffer *>(pbHandle));
        s->emitted.push_back(std::move(f));
        return 0;
    }

    static void releaseFn(void *raw, void *pbHandle) {
        auto *s = static_cast<MockVtSession *>(raw);
        s->releaseCalls += 1u;
        delete static_cast<MockPixelBuffer *>(pbHandle);
    }

    Tb376fcVtEmitOps ops() {
        Tb376fcVtEmitOps o{};
        o.ctx = this;
        o.configure_pixel_buffer_attrs = cfgFn;
        o.acquire_pixel_buffer = acquireFn;
        o.emit_pixel_buffer = emitFn;
        o.release_pixel_buffer = releaseFn;
        return o;
    }
};

static std::vector<uint8_t> wrapLen4(const uint8_t *nal, size_t n) {
    std::vector<uint8_t> out(4u + n);
    out[0] = static_cast<uint8_t>((n >> 24) & 0xffu);
    out[1] = static_cast<uint8_t>((n >> 16) & 0xffu);
    out[2] = static_cast<uint8_t>((n >> 8) & 0xffu);
    out[3] = static_cast<uint8_t>(n & 0xffu);
    std::memcpy(out.data() + 4u, nal, n);
    return out;
}

static void verifyFramePixels(const MockPixelBuffer &pb, uint32_t sid) {
    for (uint32_t y = 0u; y < pb.height; ++y) {
        for (uint32_t x = 0u; x < pb.width; ++x) {
            assert(pb.yPlane[y * pb.yStride + x] == MockVpuKernel::patternY(sid, x, y));
        }
        for (uint32_t x = pb.width; x < pb.yStride; ++x) {
            assert(pb.yPlane[y * pb.yStride + x] == 0xeeu);
        }
    }
    for (uint32_t y = 0u; y < pb.height / 2u; ++y) {
        for (uint32_t x = 0u; x < pb.width; ++x) {
            assert(pb.uvPlane[y * pb.uvStride + x] == MockVpuKernel::patternUv(sid, x, y));
        }
        for (uint32_t x = pb.width; x < pb.uvStride; ++x) {
            assert(pb.uvPlane[y * pb.uvStride + x] == 0xddu);
        }
    }
}

/* Suite 1: H.264 'avc1' end-to-end lifecycle (auto-boot, SPS/PPS prepend, IDR + P-frame, drop flag) */
static void testSuite1H264Lifecycle() {
    MockVpuKernel kern;
    MockVtSession vt;
    Tb376fcVpuIpcOps iops = kern.ops();
    Tb376fcVtEmitOps eops = vt.ops();

    Tb376fcVtDecoder dec;
    tb376fc_vt_decoder_init(&dec, &iops, &eops);

    const uint8_t sps[] = {0x67, 0x42, 0xc0, 0x1f, 0xda, 0x08};
    const uint8_t pps[] = {0x68, 0xce, 0x0f, 0x2c};
    const Tb376fcVtParamSetSlice ps[2] = {{sps, sizeof(sps)}, {pps, sizeof(pps)}};

    Tb376fcVtDecoderConfig cfg{};
    cfg.codec_fourcc = TB376FC_VT_CODEC_AVC1;
    cfg.width = 336u;
    cfg.height = 192u;
    cfg.nal_length_size = 4u;
    cfg.output_pixel_format = TB376FC_VT_PIXEL_FMT_420V;
    cfg.param_sets = ps;
    cfg.param_set_count = 2u;

    assert(tb376fc_vt_decoder_begin_session(&dec, &cfg) == 0);
    assert(kern.bootCalls == 1u && kern.fwBooted);
    assert(kern.mapCalls == 1u && kern.unmapCalls == 0u);
    assert(vt.configureCalls == 1u && vt.lastCfgW == 336u && vt.lastCfgH == 192u);
    assert(vt.lastCfgFmt == TB376FC_VT_PIXEL_FMT_420V && vt.lastCfgAlign == TB376FC_VPU_NV12_STRIDE_ALIGN);

    /* Frame 1: IDR (without explicit KEYFRAME flag -> auto-detected IDR + SPS/PPS prepended!) */
    const uint8_t idr[] = {0x65, 0x88, 0x84, 0x19, 0xc4, 0xaa};
    auto avccIdr = wrapLen4(idr, sizeof(idr));
    Tb376fcVtSampleInput s1{avccIdr.data(), avccIdr.size(), 33333333ull, reinterpret_cast<void *>(0x101), 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &s1) == 0);
    assert(vt.emitted.size() == 1u);
    assert(vt.emitted[0].status == 0 && vt.emitted[0].ptsNs == 33333333ull && vt.emitted[0].pb != nullptr);
    verifyFramePixels(*vt.emitted[0].pb, dec.ipc.session_id);
    /* Verify SPS + PPS + IDR (3 NALs) were sent to kernel and KEYFRAME flag auto-tagged */
    MockConn *mc = kern.lookup(dec.ipc.conn);
    assert(mc != nullptr);
    bool seenIdr = false;
    uint32_t seenNals = 0u;
    assert(tb376fc_iris_vpu_validate_annexb(TB376FC_VPU_CODEC_H264, mc->lastInput.data(), mc->lastInput.size(), &seenIdr, &seenNals) == TB376FC_VPU_OK);
    assert(seenIdr && seenNals == 3u && (mc->lastFlags & TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME) != 0u);

    /* Frame 2: P-frame (SPS/PPS NOT redundantly prepended!) */
    const uint8_t pSlice[] = {0x41, 0x9a, 0x11, 0x22, 0x33};
    auto avccP = wrapLen4(pSlice, sizeof(pSlice));
    Tb376fcVtSampleInput s2{avccP.data(), avccP.size(), 66666666ull, reinterpret_cast<void *>(0x102), 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &s2) == 0);
    assert(vt.emitted.size() == 2u && vt.emitted[1].ptsNs == 66666666ull && vt.emitted[1].pb != nullptr);
    assert(tb376fc_iris_vpu_validate_annexb(TB376FC_VPU_CODEC_H264, mc->lastInput.data(), mc->lastInput.size(), &seenIdr, &seenNals) == TB376FC_VPU_OK);
    assert(!seenIdr && seenNals == 1u);

    /* Frame 3: DO_NOT_OUTPUT frame -> decoded for DPB, zero CVPixelBuffer allocated, emitted as dropped */
    const uint32_t acqBefore = vt.acquireCalls;
    Tb376fcVtSampleInput s3{avccP.data(), avccP.size(), 99999999ull, reinterpret_cast<void *>(0x103), TB376FC_VT_DECODE_FLAG_DO_NOT_OUTPUT};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &s3) == 0);
    assert(vt.acquireCalls == acqBefore);
    assert(vt.emitted.size() == 3u && vt.emitted[2].pb == nullptr &&
           (vt.emitted[2].infoFlags & TB376FC_VT_EMIT_FLAG_FRAME_DROPPED) != 0u);

    Tb376fcVtStats st{};
    tb376fc_vt_decoder_get_stats(&dec, &st);
    assert(st.frames_decoded == 2u && st.frames_dropped == 1u && st.hw_errors == 0u);

    tb376fc_vt_decoder_end_session(&dec);
    assert(kern.mapCalls == kern.unmapCalls);
}

/* Suite 2: Large >4 KiB OOB bitstream payload (64 KiB IDR keyframe) */
static void testSuite2LargeOobKeyframe() {
    MockVpuKernel kern;
    kern.fwBooted = true;
    MockVtSession vt;
    Tb376fcVpuIpcOps iops = kern.ops();
    Tb376fcVtEmitOps eops = vt.ops();

    Tb376fcVtDecoder dec;
    tb376fc_vt_decoder_init(&dec, &iops, &eops);

    Tb376fcVtDecoderConfig cfg{};
    cfg.codec_fourcc = TB376FC_VT_CODEC_AVC1;
    cfg.width = 1920u;
    cfg.height = 1080u;
    cfg.nal_length_size = 4u;
    assert(tb376fc_vt_decoder_begin_session(&dec, &cfg) == 0);

    std::vector<uint8_t> bigIdr(65536u, 0x77u);
    bigIdr[0] = 0x65u;
    auto avccBig = wrapLen4(bigIdr.data(), bigIdr.size());
    Tb376fcVtSampleInput s{avccBig.data(), avccBig.size(), 5000ull, nullptr, TB376FC_VT_DECODE_FLAG_KEYFRAME};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &s) == 0);
    MockConn *mc = kern.lookup(dec.ipc.conn);
    assert(mc != nullptr && mc->lastInput.size() == 4u + 65536u);
    assert(vt.emitted.size() == 1u && vt.emitted[0].pb != nullptr);
    assert(vt.emitted[0].pb->width == 1920u && vt.emitted[0].pb->height == 1080u);

    tb376fc_vt_decoder_end_session(&dec);
    assert(kern.mapCalls == kern.unmapCalls);
}

/* Suite 3: HEVC 'hvc1' Main10 + VPS/SPS/PPS + '420f' full-range output */
static void testSuite3HevcMain10() {
    MockVpuKernel kern;
    kern.fwBooted = true;
    MockVtSession vt;
    Tb376fcVpuIpcOps iops = kern.ops();
    Tb376fcVtEmitOps eops = vt.ops();

    Tb376fcVtDecoder dec;
    tb376fc_vt_decoder_init(&dec, &iops, &eops);

    const uint8_t vps[] = {0x40, 0x01, 0x0c, 0x01};
    const uint8_t sps[] = {0x42, 0x01, 0x01, 0x01};
    const uint8_t pps[] = {0x44, 0x01, 0xc0, 0xf2};
    const Tb376fcVtParamSetSlice ps[3] = {{vps, sizeof(vps)}, {sps, sizeof(sps)}, {pps, sizeof(pps)}};

    Tb376fcVtDecoderConfig cfg{};
    cfg.codec_fourcc = TB376FC_VT_CODEC_HVC1;
    cfg.width = 640u;
    cfg.height = 360u;
    cfg.nal_length_size = 4u;
    cfg.output_pixel_format = TB376FC_VT_PIXEL_FMT_420F;
    cfg.profile_flags = TB376FC_VPU_SESS_FLAG_HEVC_MAIN10;
    cfg.param_sets = ps;
    cfg.param_set_count = 3u;
    assert(tb376fc_vt_decoder_begin_session(&dec, &cfg) == 0);

    MockConn *mc = kern.lookup(dec.ipc.conn);
    assert(mc != nullptr && mc->codec == TB376FC_VPU_CODEC_HEVC &&
           mc->profileFlags == TB376FC_VPU_SESS_FLAG_HEVC_MAIN10);

    const uint8_t hevcIdr[] = {0x26, 0x01, 0xaf, 0x08, 0x10};
    auto hvcc = wrapLen4(hevcIdr, sizeof(hevcIdr));
    Tb376fcVtSampleInput s{hvcc.data(), hvcc.size(), 12345ull, nullptr, 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &s) == 0);
    assert(vt.emitted.size() == 1u && vt.emitted[0].pb->pixelFormat == TB376FC_VT_PIXEL_FMT_420F);
    verifyFramePixels(*vt.emitted[0].pb, dec.ipc.session_id);

    bool seenIdr = false;
    uint32_t seenNals = 0u;
    assert(tb376fc_iris_vpu_validate_annexb(TB376FC_VPU_CODEC_HEVC, mc->lastInput.data(), mc->lastInput.size(), &seenIdr, &seenNals) == TB376FC_VPU_OK);
    assert(seenIdr && seenNals == 4u);

    tb376fc_vt_decoder_end_session(&dec);
    assert(kern.mapCalls == kern.unmapCalls);
}

/* Suite 4: Dynamic PSC resolution growth (480p -> 1080p -> 4K) + map_generation remap + raw_offset */
static void testSuite4PscRemapAndRawOffset() {
    MockVpuKernel kern;
    kern.fwBooted = true;
    MockVtSession vt;
    Tb376fcVpuIpcOps iops = kern.ops();
    Tb376fcVtEmitOps eops = vt.ops();

    Tb376fcVtDecoder dec;
    tb376fc_vt_decoder_init(&dec, &iops, &eops);

    Tb376fcVtDecoderConfig cfg{};
    cfg.codec_fourcc = TB376FC_VT_CODEC_AVC1;
    cfg.width = 640u;
    cfg.height = 480u;
    cfg.nal_length_size = 4u;
    assert(tb376fc_vt_decoder_begin_session(&dec, &cfg) == 0);
    assert(dec.ipc.mapped_gen == 1u);

    const uint8_t idr[] = {0x65, 0x88, 0x84, 0x00};
    auto avcc = wrapLen4(idr, sizeof(idr));

    /* Grow 480p -> 1080p with non-zero raw_offset=128 */
    MockConn *mc = kern.lookup(dec.ipc.conn);
    mc->injectPsc = true;
    mc->pscW = 1920u;
    mc->pscH = 1080u;
    mc->pscRawOff = 128u;
    Tb376fcVtSampleInput s1{avcc.data(), avcc.size(), 1000ull, nullptr, TB376FC_VT_DECODE_FLAG_KEYFRAME};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &s1) == 0);
    assert(dec.ipc.mapped_gen == 2u && dec.ipc.remap_count == 1u);
    assert(vt.configureCalls == 2u && vt.lastCfgW == 1920u && vt.lastCfgH == 1080u);
    assert(vt.emitted.back().pb->width == 1920u && vt.emitted.back().pb->height == 1080u);
    verifyFramePixels(*vt.emitted.back().pb, dec.ipc.session_id);

    /* Grow 1080p -> 3840x2160 with raw_offset=256 */
    mc->injectPsc = true;
    mc->pscW = 3840u;
    mc->pscH = 2160u;
    mc->pscRawOff = 256u;
    Tb376fcVtSampleInput s2{avcc.data(), avcc.size(), 2000ull, nullptr, TB376FC_VT_DECODE_FLAG_KEYFRAME};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &s2) == 0);
    assert(dec.ipc.mapped_gen == 3u && dec.ipc.remap_count == 2u);
    assert(vt.configureCalls == 3u && vt.lastCfgW == 3840u && vt.lastCfgH == 2160u);
    verifyFramePixels(*vt.emitted.back().pb, dec.ipc.session_id);

    Tb376fcVtStats st{};
    tb376fc_vt_decoder_get_stats(&dec, &st);
    assert(st.psc_events == 2u && st.map_remaps == 2u && st.current_width == 3840u && st.current_height == 2160u);

    tb376fc_vt_decoder_end_session(&dec);
    assert(kern.mapCalls == kern.unmapCalls);
}

/* Suite 5: Format-change acceptance & flush re-prepending parameter sets */
static void testSuite5FormatChangeAndFlush() {
    MockVpuKernel kern;
    kern.fwBooted = true;
    MockVtSession vt;
    Tb376fcVpuIpcOps iops = kern.ops();
    Tb376fcVtEmitOps eops = vt.ops();

    Tb376fcVtDecoder dec;
    tb376fc_vt_decoder_init(&dec, &iops, &eops);

    const uint8_t sps[] = {0x67, 0x42, 0xc0, 0x1e};
    const uint8_t pps[] = {0x68, 0xce, 0x0f, 0x2c};
    const Tb376fcVtParamSetSlice ps[2] = {{sps, sizeof(sps)}, {pps, sizeof(pps)}};
    Tb376fcVtDecoderConfig cfg{TB376FC_VT_CODEC_AVC1, 640u, 480u, 4u, 0u, 0u, ps, 2u};
    assert(tb376fc_vt_decoder_begin_session(&dec, &cfg) == 0);

    assert(tb376fc_vt_decoder_can_accept_format_change(&dec, TB376FC_VT_CODEC_AVC1, 1920u, 1080u, 4u));
    assert(!tb376fc_vt_decoder_can_accept_format_change(&dec, TB376FC_VT_CODEC_HVC1, 1920u, 1080u, 4u));
    assert(!tb376fc_vt_decoder_can_accept_format_change(&dec, TB376FC_VT_CODEC_AVC1, 1921u, 1080u, 4u));
    assert(!tb376fc_vt_decoder_can_accept_format_change(&dec, TB376FC_VT_CODEC_AVC1, 1920u, 1080u, 3u));

    const uint8_t pSlice[] = {0x41, 0x9a, 0x01, 0x02};
    auto avccP = wrapLen4(pSlice, sizeof(pSlice));
    Tb376fcVtSampleInput s1{avccP.data(), avccP.size(), 100ull, nullptr, 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &s1) == 0);
    assert(dec.sent_param_sets);

    /* Flush forces param sets to be re-prepended on the next sample */
    assert(tb376fc_vt_decoder_flush(&dec) == 0);
    assert(!dec.sent_param_sets);
    assert(tb376fc_vt_decoder_decode_sample(&dec, &s1) == 0);
    MockConn *mc = kern.lookup(dec.ipc.conn);
    uint32_t seenNals = 0u;
    assert(tb376fc_iris_vpu_validate_annexb(TB376FC_VPU_CODEC_H264, mc->lastInput.data(), mc->lastInput.size(), nullptr, &seenNals) == TB376FC_VPU_OK);
    assert(seenNals == 3u);

    tb376fc_vt_decoder_end_session(&dec);
    assert(kern.mapCalls == kern.unmapCalls);
}

/* Suite 6: Error handling, fail-closed bounds, and zero leaks */
static void testSuite6ErrorsAndFailClosed() {
    MockVpuKernel kern;
    kern.fwBooted = true;
    MockVtSession vt;
    Tb376fcVpuIpcOps iops = kern.ops();
    Tb376fcVtEmitOps eops = vt.ops();

    /* Missing MAPPED_OUTPUT cap -> rejected cleanly without leaking connection */
    kern.capsMask &= ~TB376FC_VPU_CAPS_MAPPED_OUTPUT;
    Tb376fcVtDecoder dec;
    tb376fc_vt_decoder_init(&dec, &iops, &eops);
    Tb376fcVtDecoderConfig cfg{TB376FC_VT_CODEC_AVC1, 320u, 240u, 4u, 0u, 0u, nullptr, 0u};
    assert(tb376fc_vt_decoder_begin_session(&dec, &cfg) == -ENOTSUP);
    assert(dec.ipc.conn == 0u && !dec.active);

    /* CREATE_SESSION busy -> closes connection cleanly */
    kern.capsMask |= TB376FC_VPU_CAPS_MAPPED_OUTPUT;
    kern.failCreateSession = true;
    assert(tb376fc_vt_decoder_begin_session(&dec, &cfg) == -EBUSY);
    assert(dec.ipc.conn == 0u && !dec.active);
    kern.failCreateSession = false;

    /* Active session error paths */
    assert(tb376fc_vt_decoder_begin_session(&dec, &cfg) == 0);

    /* Malformed AVCC sample rejected BEFORE calling kernel */
    const uint8_t badAvcc[] = {0x00, 0x00, 0x00, 0x99, 0x65};
    Tb376fcVtSampleInput badS{badAvcc, sizeof(badAvcc), 10ull, nullptr, 0u};
    const uint32_t decBefore = kern.decodeCalls;
    assert(tb376fc_vt_decoder_decode_sample(&dec, &badS) == -EBADMSG);
    assert(kern.decodeCalls == decBefore);

    /* HW decode failure -> emits error status with nullptr pixel buffer */
    const uint8_t idr[] = {0x65, 0x88, 0x84, 0x00};
    auto avcc = wrapLen4(idr, sizeof(idr));
    MockConn *mc = kern.lookup(dec.ipc.conn);
    mc->injectDecodeFail = true;
    Tb376fcVtSampleInput sFail{avcc.data(), avcc.size(), 20ull, reinterpret_cast<void *>(0xdead), 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &sFail) == -EIO);
    assert(vt.emitted.size() == 1u && vt.emitted[0].status == -EIO && vt.emitted[0].pb == nullptr);
    mc->injectDecodeFail = false;

    /* Out-of-bounds GET_OUTPUT_INFO offset rejected fail-closed */
    mc->injectCorruptOffset = true;
    assert(tb376fc_vt_decoder_decode_sample(&dec, &sFail) == -ERANGE);
    mc->injectCorruptOffset = false;

    Tb376fcVtStats st{};
    tb376fc_vt_decoder_get_stats(&dec, &st);
    assert(st.format_errors == 1u && st.hw_errors == 2u);

    tb376fc_vt_decoder_end_session(&dec);
    tb376fc_vt_decoder_end_session(&dec); /* Idempotent double-end */
    assert(kern.mapCalls == kern.unmapCalls);
}

/* Suite 7: 2 concurrent independent decoder sessions (H.264 1080p + HEVC 720p) */
static void testSuite7ConcurrentDecoders() {
    MockVpuKernel kern;
    kern.fwBooted = true;
    MockVtSession vtA, vtB;
    Tb376fcVpuIpcOps iops = kern.ops();
    Tb376fcVtEmitOps eopsA = vtA.ops();
    Tb376fcVtEmitOps eopsB = vtB.ops();

    Tb376fcVtDecoder decA, decB;
    tb376fc_vt_decoder_init(&decA, &iops, &eopsA);
    tb376fc_vt_decoder_init(&decB, &iops, &eopsB);

    Tb376fcVtDecoderConfig cfgA{TB376FC_VT_CODEC_AVC1, 1920u, 1080u, 4u, TB376FC_VT_PIXEL_FMT_420V, 0u, nullptr, 0u};
    Tb376fcVtDecoderConfig cfgB{TB376FC_VT_CODEC_HVC1, 1280u, 720u,  4u, TB376FC_VT_PIXEL_FMT_420F, 0u, nullptr, 0u};
    assert(tb376fc_vt_decoder_begin_session(&decA, &cfgA) == 0);
    assert(tb376fc_vt_decoder_begin_session(&decB, &cfgB) == 0);
    assert(decA.ipc.conn != decB.ipc.conn && decA.ipc.session_id != decB.ipc.session_id);

    const uint8_t h264Idr[] = {0x65, 0x88, 0x84, 0x00};
    const uint8_t hevcIdr[] = {0x26, 0x01, 0xaf, 0x08};
    auto avcc = wrapLen4(h264Idr, sizeof(h264Idr));
    auto hvcc = wrapLen4(hevcIdr, sizeof(hevcIdr));
    Tb376fcVtSampleInput sA{avcc.data(), avcc.size(), 1000ull, nullptr, TB376FC_VT_DECODE_FLAG_KEYFRAME};
    Tb376fcVtSampleInput sB{hvcc.data(), hvcc.size(), 2000ull, nullptr, TB376FC_VT_DECODE_FLAG_KEYFRAME};

    assert(tb376fc_vt_decoder_decode_sample(&decA, &sA) == 0);
    assert(tb376fc_vt_decoder_decode_sample(&decB, &sB) == 0);
    verifyFramePixels(*vtA.emitted[0].pb, decA.ipc.session_id);
    verifyFramePixels(*vtB.emitted[0].pb, decB.ipc.session_id);

    tb376fc_vt_decoder_end_session(&decA);
    assert(tb376fc_vt_decoder_decode_sample(&decB, &sB) == 0);
    verifyFramePixels(*vtB.emitted[1].pb, decB.ipc.session_id);

    tb376fc_vt_decoder_end_session(&decB);
    assert(kern.mapCalls == kern.unmapCalls);
}

/* Suite 8: Direct IPC client guards & IOReturn errno mapping */
static void testSuite8DirectIpcBoundaries() {
    assert(tb376fc_vpu_ipc_map_ioreturn(0) == 0);
    assert(tb376fc_vpu_ipc_map_ioreturn(static_cast<int32_t>(0xe00002bdu)) == -ENOMEM);
    assert(tb376fc_vpu_ipc_map_ioreturn(static_cast<int32_t>(0xe00002c1u)) == -EACCES);
    assert(tb376fc_vpu_ipc_map_ioreturn(static_cast<int32_t>(0xe00002c2u)) == -EINVAL);
    assert(tb376fc_vpu_ipc_map_ioreturn(static_cast<int32_t>(0xe00002d5u)) == -EBUSY);
    assert(tb376fc_vpu_ipc_map_ioreturn(static_cast<int32_t>(0xe00002d6u)) == -ETIMEDOUT);

    assert(tb376fc_vt_codec_fourcc_to_vpu(TB376FC_VT_CODEC_AVC1) == TB376FC_VPU_CODEC_H264);
    assert(tb376fc_vt_codec_fourcc_to_vpu(TB376FC_VT_CODEC_HVC1) == TB376FC_VPU_CODEC_HEVC);
    assert(tb376fc_vt_codec_fourcc_to_vpu(TB376FC_VT_CODEC_HEV1) == TB376FC_VPU_CODEC_HEVC);
    assert(tb376fc_vt_codec_fourcc_to_vpu(0x6d703476u) == TB376FC_VPU_CODEC_NONE);

    MockVpuKernel kern;
    Tb376fcVpuIpcOps iops = kern.ops();
    Tb376fcVpuIpcClient c;
    tb376fc_vpu_ipc_init(&c, &iops);

    const uint8_t dummy[8] = {0, 0, 0, 1, 0x65, 0x88, 0x84, 0x00};
    assert(tb376fc_vpu_ipc_decode_frame(&c, dummy, sizeof(dummy), 0ull, 0u, nullptr, nullptr) == -ENOTCONN);
    assert(tb376fc_vpu_ipc_open(&c) == 0);
    assert(tb376fc_vpu_ipc_decode_frame(&c, dummy, sizeof(dummy), 0ull, 0u, nullptr, nullptr) == -ENOTCONN);
    assert(tb376fc_vpu_ipc_decode_frame(&c, dummy, TB376FC_VPU_MAX_NAL_BYTES + 1u, 0ull, 0u, nullptr, nullptr) == -EINVAL);
    tb376fc_vpu_ipc_close(&c);
    tb376fc_vpu_ipc_close(&c);
}

}  // namespace

int main() {
    testSuite1H264Lifecycle();
    testSuite2LargeOobKeyframe();
    testSuite3HevcMain10();
    testSuite4PscRemapAndRawOffset();
    testSuite5FormatChangeAndFlush();
    testSuite6ErrorsAndFailClosed();
    testSuite7ConcurrentDecoders();
    testSuite8DirectIpcBoundaries();
    std::printf("PASS [test_vpu_vt]: 8/8 suites PASS (H.264 avc1 lifecycle, 64KiB OOB keyframe, HEVC hvc1 Main10+420f, PSC 480p->1080p->4K map_generation remap+raw_offset, format-change & flush, fail-closed errors & zero leaks, 2x concurrent decoders, direct IPC boundaries)\n");
    return 0;
}
