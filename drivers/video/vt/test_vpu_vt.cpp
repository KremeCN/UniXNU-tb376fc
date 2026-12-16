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

/* Bitstream writer helper for constructing valid ISO/IEC 14496-10 (H.264) and
 * ISO/IEC 23008-2 (HEVC) RBSP SPS NAL units for unit testing. */
struct BitWriter {
    std::vector<uint8_t> bytes;
    uint8_t cur = 0u;
    uint32_t bits = 0u;

    void writeBits(uint32_t val, uint32_t n) {
        for (uint32_t i = n; i > 0u; --i) {
            const uint8_t b = static_cast<uint8_t>((val >> (i - 1u)) & 1u);
            cur = static_cast<uint8_t>((cur << 1) | b);
            bits += 1u;
            if (bits == 8u) {
                bytes.push_back(cur);
                cur = 0u;
                bits = 0u;
            }
        }
    }

    void writeUe(uint32_t val) {
        const uint32_t code = val + 1u;
        uint32_t len = 0u;
        for (uint32_t tmp = code; tmp > 0u; tmp >>= 1) len += 1u;
        for (uint32_t i = 0u; i + 1u < len; ++i) writeBits(0u, 1u);
        writeBits(code, len);
    }

    void finishRbsp() {
        writeBits(1u, 1u); /* rbsp_stop_one_bit */
        while (bits != 0u) writeBits(0u, 1u);
    }

    std::vector<uint8_t> wrapNal(const uint8_t *hdr, size_t hdrLen) const {
        std::vector<uint8_t> out(hdr, hdr + hdrLen);
        uint32_t zeros = 0u;
        for (uint8_t b : bytes) {
            if (zeros >= 2u && b <= 0x03u) {
                out.push_back(0x03u);
                zeros = 0u;
            }
            out.push_back(b);
            zeros = (b == 0u) ? (zeros + 1u) : 0u;
        }
        return out;
    }
};

static std::vector<uint8_t> makeH264Sps(
    uint8_t profileIdc,
    uint8_t levelIdc,
    uint32_t chromaIdc,
    uint32_t bdLumaMinus8,
    uint32_t bdChromaMinus8,
    uint32_t widthPx,
    uint32_t heightPx,
    bool frameMbsOnly,
    bool withVuiReorder,
    uint32_t maxReorderFrames) {
    BitWriter bw;
    bw.writeBits(profileIdc, 8u);
    bw.writeBits(0x00u, 8u); /* constraints */
    bw.writeBits(levelIdc, 8u);
    bw.writeUe(0u); /* sps_id */
    if (profileIdc == 100u || profileIdc == 110u || profileIdc == 122u || profileIdc == 244u) {
        bw.writeUe(chromaIdc);
        if (chromaIdc == 3u) bw.writeBits(0u, 1u);
        bw.writeUe(bdLumaMinus8);
        bw.writeUe(bdChromaMinus8);
        bw.writeBits(0u, 1u); /* qpprime_y_zero_transform_bypass_flag */
        bw.writeBits(0u, 1u); /* seq_scaling_matrix_present_flag */
    }
    bw.writeUe(0u); /* log2_max_frame_num_minus4 */
    bw.writeUe(0u); /* pic_order_cnt_type = 0 */
    bw.writeUe(0u); /* log2_max_pic_order_cnt_lsb_minus4 */
    bw.writeUe(4u); /* max_num_ref_frames */
    bw.writeBits(0u, 1u); /* gaps_in_frame_num_value_allowed_flag */
    bw.writeUe((widthPx / 16u) - 1u);
    bw.writeUe((heightPx / 16u) - 1u);
    bw.writeBits(frameMbsOnly ? 1u : 0u, 1u);
    if (!frameMbsOnly) bw.writeBits(0u, 1u); /* mb_adaptive_frame_field_flag */
    bw.writeBits(1u, 1u); /* direct_8x8_inference_flag */
    bw.writeBits(0u, 1u); /* frame_cropping_flag */
    bw.writeBits(withVuiReorder ? 1u : 0u, 1u); /* vui_parameters_present_flag */
    if (withVuiReorder) {
        bw.writeBits(0u, 1u); /* aspect_ratio */
        bw.writeBits(0u, 1u); /* overscan */
        bw.writeBits(0u, 1u); /* video_signal_type */
        bw.writeBits(0u, 1u); /* chroma_loc */
        bw.writeBits(0u, 1u); /* timing_info */
        bw.writeBits(0u, 1u); /* nal_hrd */
        bw.writeBits(0u, 1u); /* vcl_hrd */
        bw.writeBits(0u, 1u); /* pic_struct */
        bw.writeBits(1u, 1u); /* bitstream_restriction_flag */
        bw.writeBits(1u, 1u); /* motion_vectors_over_pic_boundaries */
        bw.writeUe(0u); /* max_bytes_per_pic_denom */
        bw.writeUe(0u); /* max_bits_per_mb_denom */
        bw.writeUe(11u); /* log2_max_mv_length_horizontal */
        bw.writeUe(11u); /* log2_max_mv_length_vertical */
        bw.writeUe(maxReorderFrames);
        bw.writeUe(4u); /* max_dec_frame_buffering */
    }
    bw.finishRbsp();
    const uint8_t hdr[1] = {0x67u};
    return bw.wrapNal(hdr, sizeof(hdr));
}

static std::vector<uint8_t> makeHevcSps(
    uint8_t profileIdc,
    uint8_t levelIdc,
    uint32_t chromaIdc,
    uint32_t widthPx,
    uint32_t heightPx,
    uint32_t bdLumaMinus8,
    uint32_t bdChromaMinus8,
    uint32_t maxReorderPics) {
    BitWriter bw;
    bw.writeBits(0u, 4u); /* sps_video_parameter_set_id */
    bw.writeBits(0u, 3u); /* sps_max_sub_layers_minus1 = 0 */
    bw.writeBits(1u, 1u); /* sps_temporal_id_nesting_flag */
    /* profile_tier_level(1, 0) */
    bw.writeBits(0u, 2u); /* general_profile_space */
    bw.writeBits(0u, 1u); /* general_tier_flag */
    bw.writeBits(profileIdc, 5u);
    bw.writeBits((profileIdc == 1u) ? (UINT32_C(1) << 30) : (UINT32_C(1) << 29), 32u); /* compat */
    bw.writeBits(0u, 24u);
    bw.writeBits(0u, 24u);
    bw.writeBits(levelIdc, 8u);
    bw.writeUe(0u); /* sps_seq_parameter_set_id */
    bw.writeUe(chromaIdc);
    if (chromaIdc == 3u) bw.writeBits(0u, 1u);
    bw.writeUe(widthPx);
    bw.writeUe(heightPx);
    bw.writeBits(0u, 1u); /* conformance_window_flag */
    bw.writeUe(bdLumaMinus8);
    bw.writeUe(bdChromaMinus8);
    bw.writeUe(4u); /* log2_max_pic_order_cnt_lsb_minus4 */
    bw.writeBits(0u, 1u); /* sps_sub_layer_ordering_info_present_flag */
    bw.writeUe(4u); /* sps_max_dec_pic_buffering_minus1 */
    bw.writeUe(maxReorderPics);
    bw.writeUe(0u); /* sps_max_latency_increase_plus1 */
    bw.finishRbsp();
    const uint8_t hdr[2] = {0x42u, 0x01u};
    return bw.wrapNal(hdr, sizeof(hdr));
}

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
    bool stampPtsInPixel = false;
    bool overrideOutputPts = false;
    uint64_t forcedOutputPts = 0ull;
    uint32_t hwReorderDelay = 0u;
    std::vector<uint64_t> hwDpbPts;
    uint32_t drainCalls = 0u;
    bool drainTagLastWithWireEos = false;
    bool drainForcePtsMismatch = false;
    bool drainEmitExtraOrphan = false;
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
    uint32_t createCalls = 0u;
    uint32_t destroyCalls = 0u;
    bool failCreateSession = false;
    bool failDestroySession = false;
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

    void fillPattern(MockConn *mc, uint32_t rawOff, uint64_t pts) {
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
                uint8_t px = patternY(mc->sessionId, x, y);
                if (mc->stampPtsInPixel && x == 0u && y == 0u) {
                    px = static_cast<uint8_t>((pts / 100ull) & 0xffu);
                }
                mc->outDma[rawOff + lay.y_offset + y * lay.y_stride + x] = px;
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
                k->createCalls += 1u;
                mc->sessionId = k->nextSid++;
                mc->codec = cfg.codec;
                mc->width = cfg.width;
                mc->height = cfg.height;
                mc->profileFlags = cfg.reserved;
                mc->outDma.assign(static_cast<size_t>(lay.total_bytes) + 65536u, 0u);
                mc->mapGen += 1u;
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
                assert(structOut && structOutBytes && *structOutBytes >= sizeof(Tb376fcVpuDecodeResult));
                assert(static_cast<uint32_t>(scalarIn[0]) == mc->sessionId);
                const uint32_t inFlags = static_cast<uint32_t>(scalarIn[2]);
                const bool isDrainOnly = (structInBytes == 0u && (inFlags & TB376FC_VPU_HFI_BUF_FLAG_EOS) != 0u);
                if (isDrainOnly) {
                    mc->drainCalls += 1u;
                    Tb376fcVpu420vLayout lay{};
                    assert(tb376fc_iris_vpu_calc_420v_layout(mc->width, mc->height, TB376FC_VPU_COLOR_NV12_LINEAR, &lay) == TB376FC_VPU_OK);
                    Tb376fcVpuDecodeResult res{};
                    res.status = TB376FC_VPU_OK;
                    res.session_id = mc->sessionId;
                    res.width = lay.width;
                    res.height = lay.height;
                    res.y_stride = lay.y_stride;
                    res.uv_stride = lay.uv_stride;
                    res.uv_offset = lay.uv_offset;
                    if (!mc->hwDpbPts.empty()) {
                        size_t minIdx = 0u;
                        for (size_t i = 1u; i < mc->hwDpbPts.size(); ++i) {
                            if (mc->hwDpbPts[i] < mc->hwDpbPts[minIdx]) minIdx = i;
                        }
                        const uint64_t emitPts = mc->hwDpbPts[minIdx];
                        mc->hwDpbPts.erase(mc->hwDpbPts.begin() + static_cast<ptrdiff_t>(minIdx));
                        k->fillPattern(mc, 0u, emitPts);
                        res.bytes_written = lay.total_bytes;
                        res.pts_ns = mc->drainForcePtsMismatch ? (emitPts + 999999ull) : emitPts;
                        if (mc->drainTagLastWithWireEos && mc->hwDpbPts.empty()) {
                            res.flags = TB376FC_VPU_HFI_BUF_FLAG_WIRE_EOS;
                        }
                    } else if (mc->drainEmitExtraOrphan) {
                        mc->drainEmitExtraOrphan = false;
                        k->fillPattern(mc, 0u, 888888ull);
                        res.bytes_written = lay.total_bytes;
                        res.pts_ns = 888888ull;
                        res.flags = TB376FC_VPU_HFI_BUF_FLAG_FW_LAST;
                    } else {
                        res.bytes_written = 0ull;
                        res.flags = TB376FC_VPU_HFI_BUF_FLAG_WIRE_EOS;
                    }
                    mc->lastRes = res;
                    std::memcpy(structOut, &res, sizeof(res));
                    *structOutBytes = sizeof(res);
                    return 0;
                }
                assert(structIn && structInBytes > 0u && structInBytes <= TB376FC_VPU_MAX_NAL_BYTES);
                k->decodeCalls += 1u;
                mc->lastInput.assign(
                    static_cast<const uint8_t *>(structIn),
                    static_cast<const uint8_t *>(structIn) + structInBytes);
                mc->lastPts = scalarIn[1];
                mc->lastFlags = inFlags;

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
                Tb376fcVpu420vLayout lay{};
                assert(tb376fc_iris_vpu_calc_420v_layout(mc->width, mc->height, TB376FC_VPU_COLOR_NV12_LINEAR, &lay) == TB376FC_VPU_OK);
                if (mc->hwReorderDelay > 0u) {
                    mc->hwDpbPts.push_back(mc->lastPts);
                    if (mc->hwDpbPts.size() <= mc->hwReorderDelay) {
                        Tb376fcVpuDecodeResult bufRes{};
                        bufRes.status = TB376FC_VPU_OK;
                        bufRes.session_id = mc->sessionId;
                        bufRes.width = lay.width;
                        bufRes.height = lay.height;
                        bufRes.y_stride = lay.y_stride;
                        bufRes.uv_stride = lay.uv_stride;
                        bufRes.uv_offset = lay.uv_offset;
                        bufRes.bytes_written = 0ull;
                        bufRes.psc_changed = pscFlag;
                        mc->lastRes = bufRes;
                        std::memcpy(structOut, &bufRes, sizeof(bufRes));
                        *structOutBytes = sizeof(bufRes);
                        return 0;
                    }
                    size_t minIdx = 0u;
                    for (size_t i = 1u; i < mc->hwDpbPts.size(); ++i) {
                        if (mc->hwDpbPts[i] < mc->hwDpbPts[minIdx]) minIdx = i;
                    }
                    mc->forcedOutputPts = mc->hwDpbPts[minIdx];
                    mc->overrideOutputPts = true;
                    mc->hwDpbPts.erase(mc->hwDpbPts.begin() + static_cast<ptrdiff_t>(minIdx));
                }
                const uint64_t outPts = mc->overrideOutputPts ? mc->forcedOutputPts : mc->lastPts;
                mc->overrideOutputPts = false;
                k->fillPattern(mc, rawOff, outPts);
                Tb376fcVpuDecodeResult res{};
                res.status = TB376FC_VPU_OK;
                res.session_id = mc->sessionId;
                res.width = lay.width;
                res.height = lay.height;
                res.y_stride = lay.y_stride;
                res.uv_stride = lay.uv_stride;
                res.uv_offset = lay.uv_offset + rawOff;
                res.bytes_written = lay.total_bytes;
                res.pts_ns = outPts;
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
                if (k->failDestroySession) {
                    return -ETIMEDOUT;
                }
                k->destroyCalls += 1u;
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
    void *acquiredRefcon = nullptr;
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
    uint32_t extraStridePad = 16u;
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

    static int acquireFn(
        void *raw,
        void *frameRefcon,
        uint32_t w,
        uint32_t h,
        uint32_t fmt,
        Tb376fcVtPixelBufferView *out) {
        auto *s = static_cast<MockVtSession *>(raw);
        s->acquireCalls += 1u;
        auto *pb = new MockPixelBuffer();
        pb->width = w;
        pb->height = h;
        pb->pixelFormat = fmt;
        pb->yStride = w + s->extraStridePad;
        pb->uvStride = w + s->extraStridePad + 16u;
        pb->acquiredRefcon = frameRefcon;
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

static std::vector<uint8_t> appendLen4(std::vector<uint8_t> base, const uint8_t *nal, size_t n) {
    auto chunk = wrapLen4(nal, n);
    base.insert(base.end(), chunk.begin(), chunk.end());
    return base;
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

    const uint8_t idr[] = {0x65, 0x88, 0x84, 0x19, 0xc4, 0xaa};
    auto avccIdr = wrapLen4(idr, sizeof(idr));
    Tb376fcVtSampleInput s1{avccIdr.data(), avccIdr.size(), 33333333ull, reinterpret_cast<void *>(0x101), 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &s1) == 0);
    assert(vt.emitted.size() == 1u);
    assert(vt.emitted[0].status == 0 && vt.emitted[0].ptsNs == 33333333ull && vt.emitted[0].pb != nullptr);
    assert(vt.emitted[0].pb->acquiredRefcon == reinterpret_cast<void *>(0x101));
    verifyFramePixels(*vt.emitted[0].pb, dec.ipc.session_id);
    MockConn *mc = kern.lookup(dec.ipc.conn);
    assert(mc != nullptr);
    bool seenIdr = false;
    uint32_t seenNals = 0u;
    assert(tb376fc_iris_vpu_validate_annexb(TB376FC_VPU_CODEC_H264, mc->lastInput.data(), mc->lastInput.size(), &seenIdr, &seenNals) == TB376FC_VPU_OK);
    assert(seenIdr && seenNals == 3u && (mc->lastFlags & TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME) != 0u);

    const uint8_t pSlice[] = {0x41, 0x9a, 0x11, 0x22, 0x33};
    auto avccP = wrapLen4(pSlice, sizeof(pSlice));
    Tb376fcVtSampleInput s2{avccP.data(), avccP.size(), 66666666ull, reinterpret_cast<void *>(0x102), 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &s2) == 0);
    assert(vt.emitted.size() == 2u && vt.emitted[1].ptsNs == 66666666ull && vt.emitted[1].pb != nullptr);
    assert(tb376fc_iris_vpu_validate_annexb(TB376FC_VPU_CODEC_H264, mc->lastInput.data(), mc->lastInput.size(), &seenIdr, &seenNals) == TB376FC_VPU_OK);
    assert(!seenIdr && seenNals == 1u);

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

/* Suite 3: HEVC 'hvc1' 8-bit Main + VPS/SPS/PPS + '420f' & Main10 fail-closed rejection */
static void testSuite3HevcMainAndMain10Reject() {
    MockVpuKernel kern;
    kern.fwBooted = true;
    MockVtSession vt;
    Tb376fcVpuIpcOps iops = kern.ops();
    Tb376fcVtEmitOps eops = vt.ops();

    Tb376fcVtDecoder dec;
    tb376fc_vt_decoder_init(&dec, &iops, &eops);

    const uint8_t vps[] = {0x40, 0x01, 0x0c, 0x01};
    auto sps8 = makeHevcSps(1u, 120u, 1u, 640u, 360u, 0u, 0u, 0u);
    const uint8_t pps[] = {0x44, 0x01, 0xc0, 0xf2};
    const Tb376fcVtParamSetSlice ps[3] = {
        {vps, sizeof(vps)}, {sps8.data(), sps8.size()}, {pps, sizeof(pps)}
    };

    /* Main10 flag MUST be rejected fail-closed so VideoToolbox falls back to SW for 10-bit HDR10. */
    Tb376fcVtDecoderConfig badCfg{};
    badCfg.codec_fourcc = TB376FC_VT_CODEC_HVC1;
    badCfg.width = 640u;
    badCfg.height = 360u;
    badCfg.nal_length_size = 4u;
    badCfg.output_pixel_format = TB376FC_VT_PIXEL_FMT_420F;
    badCfg.profile_flags = TB376FC_VPU_SESS_FLAG_HEVC_MAIN10;
    badCfg.param_sets = ps;
    badCfg.param_set_count = 3u;
    assert(tb376fc_vt_decoder_begin_session(&dec, &badCfg) == -ENOTSUP);
    assert(!dec.active);

    /* Valid 8-bit HEVC Main with '420f' succeeds cleanly. */
    Tb376fcVtDecoderConfig cfg = badCfg;
    cfg.profile_flags = 0u;
    assert(tb376fc_vt_decoder_begin_session(&dec, &cfg) == 0);

    MockConn *mc = kern.lookup(dec.ipc.conn);
    assert(mc != nullptr && mc->codec == TB376FC_VPU_CODEC_HEVC && mc->profileFlags == 0u);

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

    /* HEVC CRA (NAL 21) and BLA (NAL 16) trigger IRAP parameter-set prepend & KEYFRAME flag. */
    const uint8_t hevcCra[] = {0x2a, 0x01, 0xaf, 0x08, 0x10}; /* (0x2a >> 1) & 0x3f == 21 (CRA_NUT) */
    auto hvccCra = wrapLen4(hevcCra, sizeof(hevcCra));
    Tb376fcVtSampleInput sCra{hvccCra.data(), hvccCra.size(), 22345ull, nullptr, 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &sCra) == 0);
    assert(tb376fc_iris_vpu_validate_annexb(TB376FC_VPU_CODEC_HEVC, mc->lastInput.data(), mc->lastInput.size(), &seenIdr, &seenNals) == TB376FC_VPU_OK);
    assert(seenIdr && seenNals == 4u && (mc->lastFlags & TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME) != 0u);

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
    Tb376fcVtDecoderConfig cfg{TB376FC_VT_CODEC_AVC1, 640u, 480u, 4u, 0u, 0u, ps, 2u, 0u};
    assert(tb376fc_vt_decoder_begin_session(&dec, &cfg) == 0);

    assert(tb376fc_vt_decoder_can_accept_format_change(&dec, TB376FC_VT_CODEC_AVC1, 1920u, 1080u, 4u));
    assert(tb376fc_vt_decoder_can_accept_format_change(&dec, TB376FC_VT_CODEC_AVC1, 3840u, 2160u, 4u));
    assert(tb376fc_vt_decoder_can_accept_format_change(&dec, TB376FC_VT_CODEC_AVC1, 2160u, 3840u, 4u));
    assert(!tb376fc_vt_decoder_can_accept_format_change(&dec, TB376FC_VT_CODEC_AVC1, 7680u, 4320u, 4u));
    assert(!tb376fc_vt_decoder_can_accept_format_change(&dec, TB376FC_VT_CODEC_HVC1, 1920u, 1080u, 4u));
    assert(!tb376fc_vt_decoder_can_accept_format_change(&dec, TB376FC_VT_CODEC_AVC1, 1921u, 1080u, 4u));
    assert(!tb376fc_vt_decoder_can_accept_format_change(&dec, TB376FC_VT_CODEC_AVC1, 1920u, 1080u, 3u));

    const uint8_t pSlice[] = {0x41, 0x9a, 0x01, 0x02};
    auto avccP = wrapLen4(pSlice, sizeof(pSlice));
    Tb376fcVtSampleInput s1{avccP.data(), avccP.size(), 100ull, nullptr, 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &s1) == 0);
    assert(dec.sent_param_sets);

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

    kern.capsMask &= ~TB376FC_VPU_CAPS_MAPPED_OUTPUT;
    Tb376fcVtDecoder dec;
    tb376fc_vt_decoder_init(&dec, &iops, &eops);
    Tb376fcVtDecoderConfig cfg{TB376FC_VT_CODEC_AVC1, 320u, 240u, 4u, 0u, 0u, nullptr, 0u, 0u};
    assert(tb376fc_vt_decoder_begin_session(&dec, &cfg) == -ENOTSUP);
    assert(dec.ipc.conn == 0u && !dec.active);

    kern.capsMask |= TB376FC_VPU_CAPS_MAPPED_OUTPUT;
    kern.failCreateSession = true;
    assert(tb376fc_vt_decoder_begin_session(&dec, &cfg) == -EBUSY);
    assert(dec.ipc.conn == 0u && !dec.active);
    kern.failCreateSession = false;

    assert(tb376fc_vt_decoder_begin_session(&dec, &cfg) == 0);

    const uint8_t badAvcc[] = {0x00, 0x00, 0x00, 0x99, 0x65};
    Tb376fcVtSampleInput badS{badAvcc, sizeof(badAvcc), 10ull, nullptr, 0u};
    const uint32_t decBefore = kern.decodeCalls;
    assert(tb376fc_vt_decoder_decode_sample(&dec, &badS) == -EBADMSG);
    assert(kern.decodeCalls == decBefore);

    const uint8_t idr[] = {0x65, 0x88, 0x84, 0x00};
    auto avcc = wrapLen4(idr, sizeof(idr));
    MockConn *mc = kern.lookup(dec.ipc.conn);
    mc->injectDecodeFail = true;
    Tb376fcVtSampleInput sFail{avcc.data(), avcc.size(), 20ull, reinterpret_cast<void *>(0xdead), 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &sFail) == -EIO);
    assert(vt.emitted.size() == 1u && vt.emitted[0].status == -EIO && vt.emitted[0].pb == nullptr);
    mc->injectDecodeFail = false;

    mc->injectCorruptOffset = true;
    assert(tb376fc_vt_decoder_decode_sample(&dec, &sFail) == -ERANGE);
    mc->injectCorruptOffset = false;

    Tb376fcVtStats st{};
    tb376fc_vt_decoder_get_stats(&dec, &st);
    assert(st.format_errors == 1u && st.hw_errors == 2u);

    tb376fc_vt_decoder_end_session(&dec);
    tb376fc_vt_decoder_end_session(&dec);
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

    Tb376fcVtDecoderConfig cfgA{TB376FC_VT_CODEC_AVC1, 1920u, 1080u, 4u, TB376FC_VT_PIXEL_FMT_420V, 0u, nullptr, 0u, 0u};
    Tb376fcVtDecoderConfig cfgB{TB376FC_VT_CODEC_HVC1, 1280u, 720u,  4u, TB376FC_VT_PIXEL_FMT_420F, 0u, nullptr, 0u, 0u};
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
    assert(tb376fc_vpu_ipc_map_ioreturn(static_cast<int32_t>(0xe00002e2u)) == -EPERM);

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

/* Suite 9: H.264/HEVC SPS/PPS/VPS RBSP validation & fail-closed 10-bit / 4:2:2 / 4:4:4 / interlaced / >4K rejection */
static void testSuite9ParamSetValidationAndFailClosed() {
    Tb376fcVtStreamInfo info{};
    const uint8_t h264Pps[] = {0x68, 0xce, 0x0f, 0x2c};
    const uint8_t hevcVps[] = {0x40, 0x01, 0x0c, 0x01};
    const uint8_t hevcPps[] = {0x44, 0x01, 0xc0, 0xf2};

    /* Valid H.264 High 8-bit 4:2:0 1080p with VUI max_num_reorder_frames=2 */
    auto h264HighOk = makeH264Sps(100u, 41u, 1u, 0u, 0u, 1920u, 1088u, true, true, 2u);
    Tb376fcVtParamSetSlice h264OkSlices[2] = {
        {h264HighOk.data(), h264HighOk.size()}, {h264Pps, sizeof(h264Pps)}
    };
    assert(tb376fc_vt_validate_param_sets(TB376FC_VT_CODEC_AVC1, h264OkSlices, 2u, 1920u, 1080u, &info) == 0);
    assert(info.has_sps && info.has_pps && info.profile_idc == 100u && info.bit_depth_luma == 8u &&
           info.chroma_format_idc == 1u && info.has_explicit_reorder && info.max_reorder_frames == 2u);

    /* H.264 High 10 (profile_idc=110), 4:2:2 (122), 4:4:4 (244) -> -ENOTSUP */
    for (uint8_t badProf : {uint8_t{110u}, uint8_t{122u}, uint8_t{244u}}) {
        auto badSps = makeH264Sps(badProf, 41u, 1u, 2u, 2u, 1920u, 1088u, true, false, 0u);
        Tb376fcVtParamSetSlice sl[1] = {{badSps.data(), badSps.size()}};
        assert(tb376fc_vt_validate_param_sets(TB376FC_VT_CODEC_AVC1, sl, 1u, 1920u, 1080u, nullptr) == -ENOTSUP);
    }
    /* H.264 High with 10-bit depth, 4:2:2 chroma, interlaced, or 5K >4K -> -ENOTSUP */
    {
        auto sps10b = makeH264Sps(100u, 41u, 1u, 2u, 2u, 1920u, 1088u, true, false, 0u);
        Tb376fcVtParamSetSlice sl[1] = {{sps10b.data(), sps10b.size()}};
        assert(tb376fc_vt_validate_param_sets(TB376FC_VT_CODEC_AVC1, sl, 1u, 1920u, 1080u, nullptr) == -ENOTSUP);

        auto sps422 = makeH264Sps(100u, 41u, 2u, 0u, 0u, 1920u, 1088u, true, false, 0u);
        sl[0] = {sps422.data(), sps422.size()};
        assert(tb376fc_vt_validate_param_sets(TB376FC_VT_CODEC_AVC1, sl, 1u, 1920u, 1080u, nullptr) == -ENOTSUP);

        auto spsInt = makeH264Sps(100u, 41u, 1u, 0u, 0u, 1920u, 1088u, false, false, 0u);
        sl[0] = {spsInt.data(), spsInt.size()};
        assert(tb376fc_vt_validate_param_sets(TB376FC_VT_CODEC_AVC1, sl, 1u, 1920u, 1080u, nullptr) == -ENOTSUP);

        auto sps5k = makeH264Sps(100u, 60u, 1u, 0u, 0u, 5120u, 2880u, true, false, 0u);
        sl[0] = {sps5k.data(), sps5k.size()};
        assert(tb376fc_vt_validate_param_sets(TB376FC_VT_CODEC_AVC1, sl, 1u, 1920u, 1080u, nullptr) == -ENOTSUP);
    }

    /* Valid HEVC Main 8-bit 4:2:0 4K landscape & portrait + reorder=3 */
    auto hevc4kOk = makeHevcSps(1u, 153u, 1u, 3840u, 2160u, 0u, 0u, 3u);
    Tb376fcVtParamSetSlice hevcOkSlices[3] = {
        {hevcVps, sizeof(hevcVps)}, {hevc4kOk.data(), hevc4kOk.size()}, {hevcPps, sizeof(hevcPps)}
    };
    assert(tb376fc_vt_validate_param_sets(TB376FC_VT_CODEC_HVC1, hevcOkSlices, 3u, 3840u, 2160u, &info) == 0);
    assert(info.has_vps && info.has_sps && info.has_pps && info.profile_idc == 1u &&
           info.bit_depth_luma == 8u && info.has_explicit_reorder && info.max_reorder_frames == 3u);

    auto hevcPortraitOk = makeHevcSps(1u, 153u, 1u, 2160u, 3840u, 0u, 0u, 1u);
    hevcOkSlices[1] = {hevcPortraitOk.data(), hevcPortraitOk.size()};
    assert(tb376fc_vt_validate_param_sets(TB376FC_VT_CODEC_HVC1, hevcOkSlices, 3u, 2160u, 3840u, &info) == 0);

    /* HEVC Main10 (profile=2), RExt (profile=4), 10-bit depth, 4:2:2, and 8K >4K -> -ENOTSUP */
    {
        auto hevcMain10 = makeHevcSps(2u, 153u, 1u, 3840u, 2160u, 2u, 2u, 2u);
        Tb376fcVtParamSetSlice sl[1] = {{hevcMain10.data(), hevcMain10.size()}};
        assert(tb376fc_vt_validate_param_sets(TB376FC_VT_CODEC_HVC1, sl, 1u, 3840u, 2160u, nullptr) == -ENOTSUP);

        auto hevcRext = makeHevcSps(4u, 153u, 2u, 1920u, 1080u, 0u, 0u, 0u);
        sl[0] = {hevcRext.data(), hevcRext.size()};
        assert(tb376fc_vt_validate_param_sets(TB376FC_VT_CODEC_HVC1, sl, 1u, 1920u, 1080u, nullptr) == -ENOTSUP);

        auto hevc10bMain = makeHevcSps(1u, 153u, 1u, 1920u, 1080u, 2u, 2u, 0u);
        sl[0] = {hevc10bMain.data(), hevc10bMain.size()};
        assert(tb376fc_vt_validate_param_sets(TB376FC_VT_CODEC_HVC1, sl, 1u, 1920u, 1080u, nullptr) == -ENOTSUP);

        auto hevc8k = makeHevcSps(1u, 183u, 1u, 7680u, 4320u, 0u, 0u, 2u);
        sl[0] = {hevc8k.data(), hevc8k.size()};
        assert(tb376fc_vt_validate_param_sets(TB376FC_VT_CODEC_HVC1, sl, 1u, 3840u, 2160u, nullptr) == -ENOTSUP);
    }

    /* Inline SPS+PPS deduplication, start-code normalization, and mid-stream 10-bit inline rejection */
    MockVpuKernel kern;
    kern.fwBooted = true;
    MockVtSession vt;
    Tb376fcVpuIpcOps iops = kern.ops();
    Tb376fcVtEmitOps eops = vt.ops();
    Tb376fcVtDecoder dec;
    tb376fc_vt_decoder_init(&dec, &iops, &eops);

    /* Supply param sets WITH pre-existing 4-byte Annex-B start codes -> stripped cleanly */
    std::vector<uint8_t> spsWithSc = {0, 0, 0, 1};
    spsWithSc.insert(spsWithSc.end(), h264HighOk.begin(), h264HighOk.end());
    Tb376fcVtParamSetSlice scSlices[2] = {
        {spsWithSc.data(), spsWithSc.size()}, {h264Pps, sizeof(h264Pps)}
    };
    Tb376fcVtDecoderConfig cfg{TB376FC_VT_CODEC_AVC1, 1920u, 1080u, 4u, 0u, 0u, scSlices, 2u, 0u};
    assert(tb376fc_vt_decoder_begin_session(&dec, &cfg) == 0);

    const uint8_t idr[] = {0x65, 0x88, 0x84, 0x19};
    auto inlineAu = appendLen4(appendLen4(wrapLen4(h264HighOk.data(), h264HighOk.size()), h264Pps, sizeof(h264Pps)), idr, sizeof(idr));
    Tb376fcVtSampleInput sInline{inlineAu.data(), inlineAu.size(), 1000ull, reinterpret_cast<void *>(0x91), 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &sInline) == 0);
    MockConn *mc = kern.lookup(dec.ipc.conn);
    uint32_t nalCount = 0u;
    assert(tb376fc_iris_vpu_validate_annexb(TB376FC_VPU_CODEC_H264, mc->lastInput.data(), mc->lastInput.size(), nullptr, &nalCount) == TB376FC_VPU_OK);
    assert(nalCount == 3u); /* Inline SPS+PPS+IDR NOT duplicated to 5 NALs! */

    /* Mid-stream inline High 10 SPS rejected BEFORE kernel decode */
    auto badInlineSps = makeH264Sps(110u, 41u, 1u, 2u, 2u, 1920u, 1088u, true, false, 0u);
    auto badInlineAu = appendLen4(wrapLen4(badInlineSps.data(), badInlineSps.size()), idr, sizeof(idr));
    const uint32_t decCallsBefore = kern.decodeCalls;
    Tb376fcVtSampleInput sBadInline{badInlineAu.data(), badInlineAu.size(), 2000ull, reinterpret_cast<void *>(0x92), 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &sBadInline) == -ENOTSUP);
    assert(kern.decodeCalls == decCallsBefore);

    tb376fc_vt_decoder_end_session(&dec);
    assert(kern.mapCalls == kern.unmapCalls);
}

/* Suite 10: B-frame POC/PTS reordering & exact frame_refcon + pixel pairing */
static void testSuite10BFrameReorder() {
    MockVpuKernel kern;
    kern.fwBooted = true;
    MockVtSession vt;
    Tb376fcVpuIpcOps iops = kern.ops();
    Tb376fcVtEmitOps eops = vt.ops();

    Tb376fcVtDecoder dec;
    tb376fc_vt_decoder_init(&dec, &iops, &eops);

    /* SPS advertises max_num_reorder_frames = 2; default begin_session keeps reorder_depth=0
     * for 1-for-1 VideoToolbox emission, and ENABLE_REORDER opts into SPS reorder depth=2. */
    auto h264Sps = makeH264Sps(100u, 41u, 1u, 0u, 0u, 640u, 368u, true, true, 2u);
    const uint8_t pps[] = {0x68, 0xce, 0x0f, 0x2c};
    Tb376fcVtParamSetSlice ps[2] = {{h264Sps.data(), h264Sps.size()}, {pps, sizeof(pps)}};
    Tb376fcVtDecoderConfig cfg{TB376FC_VT_CODEC_AVC1, 640u, 360u, 4u, 0u, 0u, ps, 2u, 0u};
    assert(tb376fc_vt_decoder_begin_session(&dec, &cfg) == 0);
    assert(dec.reorder_depth == 0u);

    MockConn *mc = kern.lookup(dec.ipc.conn);
    assert(mc != nullptr);
    mc->stampPtsInPixel = true;

    const uint8_t idr[] = {0x65, 0x88, 0x84, 0x19};
    const uint8_t nonIdr[] = {0x41, 0x9a, 0x11, 0x22};
    auto avccIdr = wrapLen4(idr, sizeof(idr));
    auto avccSlice = wrapLen4(nonIdr, sizeof(nonIdr));

    struct FrameSpec {
        bool isIdr;
        uint64_t pts;
        uintptr_t tag;
    };
    /* Decode order: I0(0), P3(300), B1(100), B2(200), P6(600), B4(400), B5(500) */
    const FrameSpec gop1[7] = {
        {true,  0ull,   0x1000u},
        {false, 300ull, 0x1003u},
        {false, 100ull, 0x1001u},
        {false, 200ull, 0x1002u},
        {false, 600ull, 0x1006u},
        {false, 400ull, 0x1004u},
        {false, 500ull, 0x1005u},
    };
    for (const auto &f : gop1) {
        const auto &buf = f.isIdr ? avccIdr : avccSlice;
        Tb376fcVtSampleInput in{
            buf.data(), buf.size(), f.pts, reinterpret_cast<void *>(f.tag),
            TB376FC_VT_DECODE_FLAG_ENABLE_REORDER
        };
        assert(tb376fc_vt_decoder_decode_sample(&dec, &in) == 0);
    }
    /* At reorder_depth=2, 5 frames emitted so far, 2 remaining buffered until FinishDelayedFrames. */
    assert(vt.emitted.size() == 5u && dec.reorder_count == 2u);

    /* Closed-GOP IDR boundary drains the remaining 2 frames of GOP 1 cleanly BEFORE emitting GOP 2 IDR! */
    Tb376fcVtSampleInput gop2Idr{
        avccIdr.data(), avccIdr.size(), 700ull, reinterpret_cast<void *>(0x1007u),
        TB376FC_VT_DECODE_FLAG_ENABLE_REORDER
    };
    assert(tb376fc_vt_decoder_decode_sample(&dec, &gop2Idr) == 0);
    assert(vt.emitted.size() == 7u && dec.reorder_count == 1u);

    /* Flush drains the final GOP 2 IDR. */
    assert(tb376fc_vt_decoder_flush(&dec) == 0);
    assert(vt.emitted.size() == 8u && dec.reorder_count == 0u);

    /* Verify strict monotonic PTS display order, exact refcon pairing, and per-PTS pixel signature! */
    for (uint32_t i = 0u; i < 8u; ++i) {
        const uint64_t expectedPts = static_cast<uint64_t>(i) * 100ull;
        const auto expectedRef = reinterpret_cast<void *>(static_cast<uintptr_t>(0x1000u + i));
        assert(vt.emitted[i].status == 0);
        assert(vt.emitted[i].ptsNs == expectedPts);
        assert(vt.emitted[i].refcon == expectedRef);
        assert(vt.emitted[i].pb != nullptr);
        assert(vt.emitted[i].pb->acquiredRefcon == expectedRef);
        assert(vt.emitted[i].pb->yPlane[0] == static_cast<uint8_t>(i));
    }

    Tb376fcVtStats st{};
    tb376fc_vt_decoder_get_stats(&dec, &st);
    assert(st.frames_decoded == 8u && st.frames_reordered >= 4u && st.flushes == 1u);

    tb376fc_vt_decoder_end_session(&dec);
    assert(kern.mapCalls == kern.unmapCalls);
}

/* Suite 11: Mid-GOP seek / discontinuity reset discards stale frames & recreates HW DPB cleanly */
static void testSuite11SeekResetWithoutStaleFrames() {
    MockVpuKernel kern;
    kern.fwBooted = true;
    MockVtSession vt;
    Tb376fcVpuIpcOps iops = kern.ops();
    Tb376fcVtEmitOps eops = vt.ops();

    Tb376fcVtDecoder dec;
    tb376fc_vt_decoder_init(&dec, &iops, &eops);

    auto hevcSps = makeHevcSps(1u, 120u, 1u, 640u, 360u, 0u, 0u, 3u);
    const uint8_t vps[] = {0x40, 0x01, 0x0c, 0x01};
    const uint8_t pps[] = {0x44, 0x01, 0xc0, 0xf2};
    Tb376fcVtParamSetSlice ps[3] = {
        {vps, sizeof(vps)}, {hevcSps.data(), hevcSps.size()}, {pps, sizeof(pps)}
    };
    Tb376fcVtDecoderConfig cfg{TB376FC_VT_CODEC_HVC1, 640u, 360u, 4u, 0u, 0u, ps, 3u, 3u};
    assert(tb376fc_vt_decoder_begin_session(&dec, &cfg) == 0);
    assert(dec.reorder_depth == 3u);
    const uint32_t preSeekSid = dec.ipc.session_id;

    MockConn *mc = kern.lookup(dec.ipc.conn);
    mc->stampPtsInPixel = true;

    const uint8_t hevcIdr[] = {0x26, 0x01, 0xaf, 0x08};
    const uint8_t hevcTrail[] = {0x02, 0x01, 0x11, 0x22};
    auto hvccIdr = wrapLen4(hevcIdr, sizeof(hevcIdr));
    auto hvccTrail = wrapLen4(hevcTrail, sizeof(hevcTrail));

    /* Decode 3 pre-seek frames into reorder queue (all 3 held at reorder_depth=3). */
    Tb376fcVtSampleInput pre1{hvccIdr.data(), hvccIdr.size(), 1000ull, reinterpret_cast<void *>(0x2001u), 0u};
    Tb376fcVtSampleInput pre2{hvccTrail.data(), hvccTrail.size(), 4000ull, reinterpret_cast<void *>(0x2004u), 0u};
    Tb376fcVtSampleInput pre3{hvccTrail.data(), hvccTrail.size(), 2000ull, reinterpret_cast<void *>(0x2002u), 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &pre1) == 0);
    assert(tb376fc_vt_decoder_decode_sample(&dec, &pre2) == 0);
    assert(tb376fc_vt_decoder_decode_sample(&dec, &pre3) == 0);
    assert(dec.reorder_count == 3u && vt.emitted.empty() && vt.releaseCalls == 0u);

    /* Seek backward to PTS=500 with DISCONTINUITY flag -> discards all 3 stale pre-seek pixel buffers,
     * recreates HW session (fresh DPB), re-prepends VPS+SPS+PPS, and queues ONLY the post-seek frame! */
    Tb376fcVtSampleInput postSeek{
        hvccIdr.data(), hvccIdr.size(), 500ull, reinterpret_cast<void *>(0x3005u),
        TB376FC_VT_DECODE_FLAG_DISCONTINUITY
    };
    assert(tb376fc_vt_decoder_decode_sample(&dec, &postSeek) == 0);

    /* Verify all 3 stale pixel buffers were released (NOT emitted with pixels!) and marked dropped. */
    assert(vt.releaseCalls == 3u);
    assert(vt.emitted.size() == 3u);
    for (uint32_t i = 0u; i < 3u; ++i) {
        assert(vt.emitted[i].pb == nullptr);
        assert((vt.emitted[i].infoFlags & TB376FC_VT_EMIT_FLAG_FRAME_DROPPED) != 0u);
    }
    /* Verify HW session was destroyed & recreated with a new session_id and VPS+SPS+PPS prepended! */
    assert(dec.ipc.session_id != preSeekSid);
    assert(kern.destroyCalls == 1u && kern.createCalls == 2u);
    uint32_t nalCount = 0u;
    assert(tb376fc_iris_vpu_validate_annexb(TB376FC_VPU_CODEC_HEVC, mc->lastInput.data(), mc->lastInput.size(), nullptr, &nalCount) == TB376FC_VPU_OK);
    assert(nalCount == 4u);

    /* Flush emits ONLY the post-seek frame (PTS=500, ref=0x3005, y0=5). */
    assert(tb376fc_vt_decoder_flush(&dec) == 0);
    assert(vt.emitted.size() == 4u);
    assert(vt.emitted[3].ptsNs == 500ull);
    assert(vt.emitted[3].refcon == reinterpret_cast<void *>(0x3005u));
    assert(vt.emitted[3].pb != nullptr && vt.emitted[3].pb->yPlane[0] == 5u);

    Tb376fcVtStats st{};
    tb376fc_vt_decoder_get_stats(&dec, &st);
    assert(st.seek_resets == 1u && st.frames_dropped == 3u && st.frames_decoded == 1u);

    tb376fc_vt_decoder_end_session(&dec);
    assert(kern.mapCalls == kern.unmapCalls);
}

/* Suite 12: Real ffmpeg-generated 10-frame H.264 Baseline, 1080p Main CABAC, and HEVC 8-bit Main streams */
static void testSuite12RealWorldStreamsAndMultiFrame() {
    /* Exact parameter sets & slices matching vpu_vt_probe (--mode multi, --mode 1080p, --mode hevc) */
    const uint8_t multiSps[22] = {
        0x67, 0x42, 0xc0, 0x1e, 0xda, 0x08, 0x11, 0xa1, 0x00, 0x00, 0x03, 0x00, 0x01, 0x00, 0x00, 0x03,
        0x00, 0x3c, 0x0f, 0x16, 0x2e, 0xa0,
    };
    const uint8_t multiPps[4] = {0x68, 0xce, 0x32, 0xc8};
    const uint8_t multiIdr[16] = {
        0x65, 0x88, 0x84, 0x3f, 0x11, 0x8a, 0x00, 0x02, 0x22, 0xf1, 0xc0, 0x00, 0x40, 0x9a, 0x38, 0x00,
    };
    const uint8_t multiP[12] = {
        0x41, 0x9a, 0x23, 0xe6, 0xff, 0xff, 0x82, 0x28, 0xa0, 0x00, 0x20, 0x13,
    };
    const uint8_t fhdSps[24] = {
        0x67, 0x4d, 0x40, 0x28, 0xda, 0x01, 0xe0, 0x08, 0x9f, 0x96, 0x10, 0x00, 0x00, 0x03, 0x00, 0x10,
        0x00, 0x00, 0x03, 0x03, 0xc0, 0xf1, 0x83, 0x2a,
    };
    const uint8_t fhdPps[4] = {0x68, 0xef, 0x32, 0xc8};
    const uint8_t fhdIdr[16] = {
        0x65, 0x88, 0x84, 0x3f, 0xfe, 0x24, 0x47, 0xc0, 0x9e, 0xa4, 0xe6, 0x02, 0x8f, 0xc9, 0xcb, 0x83,
    };
    const uint8_t hevcVps[24] = {
        0x40, 0x01, 0x0c, 0x01, 0xff, 0xff, 0x01, 0x60, 0x00, 0x00, 0x03, 0x00, 0x90, 0x00, 0x00, 0x03,
        0x00, 0x00, 0x03, 0x00, 0x1e, 0xba, 0x02, 0x40,
    };
    const uint8_t hevcSps[40] = {
        0x42, 0x01, 0x01, 0x01, 0x60, 0x00, 0x00, 0x03, 0x00, 0x90, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03,
        0x00, 0x1e, 0xa0, 0x10, 0x20, 0x20, 0x59, 0x6e, 0xa4, 0x93, 0x2b, 0x9a, 0x02, 0x00, 0x00, 0x03,
        0x00, 0x02, 0x00, 0x00, 0x03, 0x00, 0x3c, 0x10,
    };
    const uint8_t hevcPps[6] = {0x44, 0x01, 0xc1, 0x71, 0xa1, 0x12};
    const uint8_t hevcIdrNLp[26] = {
        0x28, 0x01, 0xaf, 0x3e, 0xeb, 0x41, 0xe1, 0x67, 0xe1, 0xa0, 0xd9, 0x32, 0x1f, 0xc1, 0x58, 0x7d,
        0x43, 0x46, 0x92, 0x67, 0xa7, 0x6e, 0x22, 0xc4, 0x01, 0x15,
    };

    /* 1. Validate real RBSP parameter sets (exact dimensions, profile, 8-bit 4:2:0) */
    Tb376fcVtStreamInfo info{};
    const Tb376fcVtParamSetSlice multiPs[2] = {{multiSps, sizeof(multiSps)}, {multiPps, sizeof(multiPps)}};
    assert(tb376fc_vt_validate_param_sets(TB376FC_VT_CODEC_AVC1, multiPs, 2u, 128u, 128u, &info) == 0);
    assert(info.profile_idc == 66u && info.coded_width == 128u && info.coded_height == 128u && info.bit_depth_luma == 8u);

    const Tb376fcVtParamSetSlice fhdPs[2] = {{fhdSps, sizeof(fhdSps)}, {fhdPps, sizeof(fhdPps)}};
    assert(tb376fc_vt_validate_param_sets(TB376FC_VT_CODEC_AVC1, fhdPs, 2u, 1920u, 1080u, &info) == 0);
    assert(info.profile_idc == 77u && info.coded_width == 1920u && info.coded_height == 1080u && info.bit_depth_luma == 8u);

    const Tb376fcVtParamSetSlice hevcPs[3] = {
        {hevcVps, sizeof(hevcVps)}, {hevcSps, sizeof(hevcSps)}, {hevcPps, sizeof(hevcPps)}
    };
    assert(tb376fc_vt_validate_param_sets(TB376FC_VT_CODEC_HVC1, hevcPs, 3u, 128u, 128u, &info) == 0);
    assert(info.has_vps && info.has_sps && info.has_pps &&
           info.profile_idc == 1u && info.coded_width == 128u && info.coded_height == 128u && info.bit_depth_luma == 8u);

    /* 2. Decode 10 sequential frames in ONE VT session (IDR + 9 P-frames) */
    MockVpuKernel kern;
    kern.fwBooted = true;
    MockVtSession vt;
    Tb376fcVpuIpcOps iops = kern.ops();
    Tb376fcVtEmitOps eops = vt.ops();

    Tb376fcVtDecoder dec;
    tb376fc_vt_decoder_init(&dec, &iops, &eops);
    Tb376fcVtDecoderConfig multiCfg{};
    multiCfg.codec_fourcc = TB376FC_VT_CODEC_AVC1;
    multiCfg.width = 128u;
    multiCfg.height = 128u;
    multiCfg.nal_length_size = 4u;
    multiCfg.output_pixel_format = TB376FC_VT_PIXEL_FMT_420V;
    multiCfg.param_sets = multiPs;
    multiCfg.param_set_count = 2u;
    assert(tb376fc_vt_decoder_begin_session(&dec, &multiCfg) == 0);

    auto avccIdr = wrapLen4(multiIdr, sizeof(multiIdr));
    auto avccP = wrapLen4(multiP, sizeof(multiP));
    for (uint32_t i = 0u; i < 10u; ++i) {
        const auto &buf = (i == 0u) ? avccIdr : avccP;
        Tb376fcVtSampleInput s{buf.data(), buf.size(), (i + 1u) * 33333333ull,
                               reinterpret_cast<void *>(static_cast<uintptr_t>(0x5000u + i)), 0u};
        assert(tb376fc_vt_decoder_decode_sample(&dec, &s) == 0);
    }
    assert(vt.emitted.size() == 10u);
    for (uint32_t i = 0u; i < 10u; ++i) {
        assert(vt.emitted[i].status == 0 && vt.emitted[i].pb != nullptr);
        assert(vt.emitted[i].ptsNs == (i + 1u) * 33333333ull);
        verifyFramePixels(*vt.emitted[i].pb, dec.ipc.session_id);
    }
    tb376fc_vt_decoder_end_session(&dec);
    assert(kern.mapCalls == kern.unmapCalls);

    /* 3. Decode real 1920x1080 H.264 Main CABAC IDR */
    vt.emitted.clear();
    Tb376fcVtDecoderConfig fhdCfg{};
    fhdCfg.codec_fourcc = TB376FC_VT_CODEC_AVC1;
    fhdCfg.width = 1920u;
    fhdCfg.height = 1080u;
    fhdCfg.nal_length_size = 4u;
    fhdCfg.output_pixel_format = TB376FC_VT_PIXEL_FMT_420V;
    fhdCfg.param_sets = fhdPs;
    fhdCfg.param_set_count = 2u;
    assert(tb376fc_vt_decoder_begin_session(&dec, &fhdCfg) == 0);
    auto avccFhd = wrapLen4(fhdIdr, sizeof(fhdIdr));
    Tb376fcVtSampleInput sFhd{avccFhd.data(), avccFhd.size(), 1000000ull, nullptr, 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &sFhd) == 0);
    assert(vt.emitted.size() == 1u && vt.emitted[0].pb->width == 1920u && vt.emitted[0].pb->height == 1080u);
    verifyFramePixels(*vt.emitted[0].pb, dec.ipc.session_id);
    tb376fc_vt_decoder_end_session(&dec);
    assert(kern.mapCalls == kern.unmapCalls);

    /* 4. Decode real 128x128 HEVC 8-bit Main IDR_N_LP (NAL type 20 -> 0x28 0x01) */
    vt.emitted.clear();
    Tb376fcVtDecoderConfig hevcCfg{};
    hevcCfg.codec_fourcc = TB376FC_VT_CODEC_HVC1;
    hevcCfg.width = 128u;
    hevcCfg.height = 128u;
    hevcCfg.nal_length_size = 4u;
    hevcCfg.output_pixel_format = TB376FC_VT_PIXEL_FMT_420V;
    hevcCfg.param_sets = hevcPs;
    hevcCfg.param_set_count = 3u;
    assert(tb376fc_vt_decoder_begin_session(&dec, &hevcCfg) == 0);
    auto hvccIdr = wrapLen4(hevcIdrNLp, sizeof(hevcIdrNLp));
    Tb376fcVtSampleInput sHevc{hvccIdr.data(), hvccIdr.size(), 2000000ull, nullptr, 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &sHevc) == 0);
    assert(vt.emitted.size() == 1u && vt.emitted[0].pb != nullptr);
    verifyFramePixels(*vt.emitted[0].pb, dec.ipc.session_id);
    MockConn *mc = kern.lookup(dec.ipc.conn);
    assert(mc != nullptr && (mc->lastFlags & TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME) != 0u);
    bool seenIdr = false;
    uint32_t seenNals = 0u;
    assert(tb376fc_iris_vpu_validate_annexb(TB376FC_VPU_CODEC_HEVC, mc->lastInput.data(), mc->lastInput.size(), &seenIdr, &seenNals) == TB376FC_VPU_OK);
    assert(seenIdr && seenNals == 4u); /* VPS + SPS + PPS + IDR_N_LP */
    tb376fc_vt_decoder_end_session(&dec);
    assert(kern.mapCalls == kern.unmapCalls);
    assert(kern.createCalls == kern.destroyCalls);
}

/* Suite 13: 1080p coded-1088 crop preservation & synchronous invalidate-before-finalize session release */
static void testSuite13CodedHeightCropAndSyncInvalidate() {
    const uint8_t fhdSps[24] = {
        0x67, 0x4d, 0x40, 0x28, 0xda, 0x01, 0xe0, 0x08, 0x9f, 0x96, 0x10, 0x00, 0x00, 0x03, 0x00, 0x10,
        0x00, 0x00, 0x03, 0x03, 0xc0, 0xf1, 0x83, 0x2a,
    };
    const uint8_t fhdPps[4] = {0x68, 0xef, 0x32, 0xc8};
    const uint8_t fhdIdr[16] = {
        0x65, 0x88, 0x84, 0x3f, 0xfe, 0x24, 0x47, 0xc0, 0x9e, 0xa4, 0xe6, 0x02, 0x8f, 0xc9, 0xcb, 0x83,
    };
    const Tb376fcVtParamSetSlice fhdPs[2] = {{fhdSps, sizeof(fhdSps)}, {fhdPps, sizeof(fhdPps)}};

    MockVpuKernel kern;
    kern.fwBooted = true;
    MockVtSession vt;
    Tb376fcVpuIpcOps iops = kern.ops();
    Tb376fcVtEmitOps eops = vt.ops();

    Tb376fcVtDecoder dec;
    tb376fc_vt_decoder_init(&dec, &iops, &eops);

    Tb376fcVtDecoderConfig fhdCfg{};
    fhdCfg.codec_fourcc = TB376FC_VT_CODEC_AVC1;
    fhdCfg.width = 1920u;
    fhdCfg.height = 1080u;
    fhdCfg.nal_length_size = 4u;
    fhdCfg.output_pixel_format = TB376FC_VT_PIXEL_FMT_420V;
    fhdCfg.param_sets = fhdPs;
    fhdCfg.param_set_count = 2u;
    assert(tb376fc_vt_decoder_begin_session(&dec, &fhdCfg) == 0);
    assert(vt.configureCalls == 1u && vt.lastCfgW == 1920u && vt.lastCfgH == 1080u);

    /* Inject PSC reporting macroblock-padded coded height 1920x1088 (uv_offset = 1920*1088):
     * userspace defense-in-depth must keep 1920x1080 display CVPixelBuffer & skip redundant pool reconfig! */
    MockConn *mc = kern.lookup(dec.ipc.conn);
    assert(mc != nullptr);
    mc->injectPsc = true;
    mc->pscW = 1920u;
    mc->pscH = 1088u;
    mc->pscRawOff = 0u;

    auto avccFhd = wrapLen4(fhdIdr, sizeof(fhdIdr));
    Tb376fcVtSampleInput s{avccFhd.data(), avccFhd.size(), 1000000ull, reinterpret_cast<void *>(0x8080u), 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &s) == 0);
    assert(vt.emitted.size() == 1u && vt.emitted[0].pb != nullptr);
    assert(vt.emitted[0].pb->width == 1920u && vt.emitted[0].pb->height == 1080u);
    assert(vt.configureCalls == 1u);
    verifyFramePixels(*vt.emitted[0].pb, dec.ipc.session_id);

    /* Model pluginInvalidate() -> synchronous end_session immediately destroys kernel session & unmaps,
     * post-invalidate decode/flush/canAccept fail closed, and subsequent pluginFinalize() end_session is idempotent! */
    tb376fc_vt_decoder_end_session(&dec);
    assert(!dec.active && kern.destroyCalls == kern.createCalls && kern.mapCalls == kern.unmapCalls);
    assert(!tb376fc_vt_decoder_can_accept_format_change(&dec, TB376FC_VT_CODEC_AVC1, 1920u, 1080u, 4u));
    assert(tb376fc_vt_decoder_decode_sample(&dec, &s) == -EINVAL);
    assert(tb376fc_vt_decoder_flush(&dec) == -EINVAL);
    tb376fc_vt_decoder_end_session(&dec);
    assert(kern.destroyCalls == kern.createCalls && kern.mapCalls == kern.unmapCalls);
}

/* Suite 14: End-to-end HW-buffered B-frame streaming (0-byte buffered returns) & flush HW drain + post-flush GOP */
static void testSuite14HwBufferedBFrameStreamingAndDrain() {
    auto sps = makeH264Sps(100u, 40u, 1u, 0u, 0u, 1280u, 720u, true, true, 2u);
    const uint8_t pps[] = {0x68u, 0xeeu, 0x3cu, 0x80u};
    const Tb376fcVtParamSetSlice ps[2] = {{sps.data(), sps.size()}, {pps, sizeof(pps)}};

    MockVpuKernel kern;
    kern.fwBooted = true;
    MockVtSession vt;
    Tb376fcVpuIpcOps iops = kern.ops();
    Tb376fcVtEmitOps eops = vt.ops();

    Tb376fcVtDecoder dec;
    tb376fc_vt_decoder_init(&dec, &iops, &eops);

    Tb376fcVtDecoderConfig cfg{};
    cfg.codec_fourcc = TB376FC_VT_CODEC_AVC1;
    cfg.width = 1280u;
    cfg.height = 720u;
    cfg.nal_length_size = 4u;
    cfg.output_pixel_format = TB376FC_VT_PIXEL_FMT_420V;
    cfg.param_sets = ps;
    cfg.param_set_count = 2u;
    assert(tb376fc_vt_decoder_begin_session(&dec, &cfg) == 0);

    MockConn *mc = kern.lookup(dec.ipc.conn);
    assert(mc != nullptr);
    mc->hwReorderDelay = 2u;
    mc->stampPtsInPixel = true;

    const uint8_t idrNal[] = {0x65u, 0x88u, 0x84u, 0x00u};
    const uint8_t nonIdrNal[] = {0x41u, 0x9au, 0x22u, 0x11u};
    auto idrSample = wrapLen4(idrNal, sizeof(idrNal));
    auto pSample = wrapLen4(nonIdrNal, sizeof(nonIdrNal));

    /* Feed decode-order GOP: I(100), P(400), B(200), B(300) */
    const uint64_t ptsSeq[4] = {100ull, 400ull, 200ull, 300ull};
    for (uint32_t i = 0u; i < 4u; ++i) {
        const auto &buf = (i == 0u) ? idrSample : pSample;
        Tb376fcVtSampleInput s{
            buf.data(), buf.size(), ptsSeq[i],
            reinterpret_cast<void *>(static_cast<uintptr_t>(0x9000u + ptsSeq[i])),
            TB376FC_VT_DECODE_FLAG_ENABLE_REORDER
        };
        assert(tb376fc_vt_decoder_decode_sample(&dec, &s) == 0);
    }
    /* HW buffered 2 frames; flush must drain both HW DPB frames + SW reorder queue in ascending PTS order */
    assert(dec.hw_buffered_frames == 2u);
    assert(tb376fc_vt_decoder_flush(&dec) == 0);
    assert(dec.hw_buffered_frames == 0u);
    assert(dec.needs_hw_session_reset);
    assert(mc->drainCalls == 3u); /* 2 drained frames + 1 terminal 0B WIRE_EOS */
    assert(vt.emitted.size() == 4u);
    const uint64_t expectPts[4] = {100ull, 200ull, 300ull, 400ull};
    for (uint32_t i = 0u; i < 4u; ++i) {
        assert(vt.emitted[i].status == 0 && vt.emitted[i].pb != nullptr);
        assert(vt.emitted[i].ptsNs == expectPts[i]);
        assert(vt.emitted[i].refcon == reinterpret_cast<void *>(static_cast<uintptr_t>(0x9000u + expectPts[i])));
        assert(vt.emitted[i].pb->yPlane[0] == static_cast<uint8_t>((expectPts[i] / 100ull) & 0xffu));
    }

    /* Post-flush new GOP transparently recreates the drained HW session and decodes cleanly */
    const uint32_t createsBefore = kern.createCalls;
    mc->hwReorderDelay = 0u;
    Tb376fcVtSampleInput postGop{
        idrSample.data(), idrSample.size(), 500ull,
        reinterpret_cast<void *>(0x9500u), TB376FC_VT_DECODE_FLAG_ENABLE_REORDER
    };
    assert(tb376fc_vt_decoder_decode_sample(&dec, &postGop) == 0);
    assert(kern.createCalls == createsBefore + 1u);
    assert(!dec.needs_hw_session_reset);
    assert(tb376fc_vt_decoder_flush(&dec) == 0);
    assert(vt.emitted.size() == 5u && vt.emitted[4].ptsNs == 500ull);

    tb376fc_vt_decoder_end_session(&dec);
    assert(kern.createCalls == kern.destroyCalls && kern.mapCalls == kern.unmapCalls);
}

/* Suite 15: Default 1-for-1 immediate emission for HEVC/H.264 with sps_max_num_reorder_pics > 0 */
static void testSuite15DefaultImmediateEmissionForHevc() {
    MockVpuKernel kern;
    kern.fwBooted = true;
    MockVtSession vt;
    Tb376fcVpuIpcOps iops = kern.ops();
    Tb376fcVtEmitOps eops = vt.ops();

    Tb376fcVtDecoder dec;
    tb376fc_vt_decoder_init(&dec, &iops, &eops);

    /* Real-world HEVC 640x360 stream with sps_max_num_reorder_pics=3 and default cfg.max_reorder_frames=0 */
    auto hevcSps = makeHevcSps(1u, 120u, 1u, 640u, 360u, 0u, 0u, 3u);
    const uint8_t vps[] = {0x40, 0x01, 0x0c, 0x01};
    const uint8_t pps[] = {0x44, 0x01, 0xc0, 0xf2};
    Tb376fcVtParamSetSlice ps[3] = {
        {vps, sizeof(vps)}, {hevcSps.data(), hevcSps.size()}, {pps, sizeof(pps)}
    };
    Tb376fcVtDecoderConfig cfg{TB376FC_VT_CODEC_HVC1, 640u, 360u, 4u, 0u, 0u, ps, 3u, 0u};
    assert(tb376fc_vt_decoder_begin_session(&dec, &cfg) == 0);
    assert(dec.stream_info.has_explicit_reorder && dec.stream_info.max_reorder_frames == 3u);
    assert(dec.reorder_depth == 0u);

    const uint8_t hevcIdr[] = {0x26, 0x01, 0xaf, 0x08};
    const uint8_t hevcTrail[] = {0x02, 0x01, 0x11, 0x22};
    auto hvccIdr = wrapLen4(hevcIdr, sizeof(hevcIdr));
    auto hvccTrail = wrapLen4(hevcTrail, sizeof(hevcTrail));

    /* Frame 0 (IDR) with decode_flags=0 MUST emit immediately (never swallowed into reorder_queue!) */
    Tb376fcVtSampleInput f0{hvccIdr.data(), hvccIdr.size(), 1000ull, reinterpret_cast<void *>(0x4001u), 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &f0) == 0);
    assert(vt.emitted.size() == 1u && dec.reorder_count == 0u);
    assert(vt.emitted[0].refcon == reinterpret_cast<void *>(0x4001u) && vt.emitted[0].pb != nullptr);

    /* Subsequent P/B frames also emit 1-for-1 in decode order with exact refcon pairing */
    Tb376fcVtSampleInput f1{hvccTrail.data(), hvccTrail.size(), 3000ull, reinterpret_cast<void *>(0x4003u), 0u};
    Tb376fcVtSampleInput f2{hvccTrail.data(), hvccTrail.size(), 2000ull, reinterpret_cast<void *>(0x4002u), 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &f1) == 0);
    assert(tb376fc_vt_decoder_decode_sample(&dec, &f2) == 0);
    assert(vt.emitted.size() == 3u && dec.reorder_count == 0u);
    assert(vt.emitted[1].refcon == reinterpret_cast<void *>(0x4003u));
    assert(vt.emitted[2].refcon == reinterpret_cast<void *>(0x4002u));

    tb376fc_vt_decoder_end_session(&dec);
    assert(kern.mapCalls == kern.unmapCalls);
}

/* Suite 16: Mid-stream / MSE auto-next reconfigure (same-res, downscale, upscale, range switch,
 * metadata no-op, and fail-closed Main10 reject) preserves reorder_depth=0 immediate emission */
static void testSuite16AutoNextReconfigureKeepsImmediateEmission() {
    MockVpuKernel kern;
    kern.fwBooted = true;
    MockVtSession vt;
    Tb376fcVpuIpcOps iops = kern.ops();
    Tb376fcVtEmitOps eops = vt.ops();

    Tb376fcVtDecoder dec;
    tb376fc_vt_decoder_init(&dec, &iops, &eops);

    const uint8_t vps1[] = {0x40, 0x01, 0x0c, 0x01};
    const uint8_t pps1[] = {0x44, 0x01, 0xc0, 0xf2};
    auto sps1080a = makeHevcSps(1u, 120u, 1u, 1920u, 1080u, 0u, 0u, 3u);
    Tb376fcVtParamSetSlice ps1080a[3] = {
        {vps1, sizeof(vps1)}, {sps1080a.data(), sps1080a.size()}, {pps1, sizeof(pps1)}
    };
    Tb376fcVtDecoderConfig cfg1080a{
        TB376FC_VT_CODEC_HVC1, 1920u, 1080u, 4u, TB376FC_VT_PIXEL_FMT_420V, 0u, ps1080a, 3u, 0u
    };
    assert(tb376fc_vt_decoder_begin_session(&dec, &cfg1080a) == 0);
    assert(dec.reorder_depth == 0u && kern.createCalls == 1u && vt.configureCalls == 1u);

    const uint8_t hevcIdr[] = {0x26, 0x01, 0xaf, 0x08};
    auto hvccIdr = wrapLen4(hevcIdr, sizeof(hevcIdr));
    Tb376fcVtSampleInput v1f0{hvccIdr.data(), hvccIdr.size(), 1000ull, reinterpret_cast<void *>(0x5100u), 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &v1f0) == 0);
    assert(vt.emitted.size() == 1u && vt.emitted[0].refcon == reinterpret_cast<void *>(0x5100u));

    /* 1. Auto-next same-resolution 1080p HEVC video with different SPS (sps_max_num_reorder_pics=2):
     *    MUST reset kernel VPU session, keep reorder_depth==0, and emit Frame 0 immediately. */
    const uint8_t pps2[] = {0x44, 0x01, 0xc1, 0xe0};
    auto sps1080b = makeHevcSps(1u, 123u, 1u, 1920u, 1080u, 0u, 0u, 2u);
    Tb376fcVtParamSetSlice ps1080b[3] = {
        {vps1, sizeof(vps1)}, {sps1080b.data(), sps1080b.size()}, {pps2, sizeof(pps2)}
    };
    Tb376fcVtDecoderConfig cfg1080b{
        TB376FC_VT_CODEC_HVC1, 1920u, 1080u, 4u, TB376FC_VT_PIXEL_FMT_420V, 0u, ps1080b, 3u, 0u
    };
    assert(tb376fc_vt_decoder_reconfigure(&dec, &cfg1080b) == 0);
    assert(dec.reorder_depth == 0u && dec.configured_reorder_depth == 0u);
    assert(kern.createCalls == 2u && kern.destroyCalls == 1u);
    assert(vt.configureCalls == 1u); /* Same dims & pixel format */
    Tb376fcVtSampleInput v2f0{hvccIdr.data(), hvccIdr.size(), 2000ull, reinterpret_cast<void *>(0x5200u), 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &v2f0) == 0);
    assert(vt.emitted.size() == 2u && dec.reorder_count == 0u);
    assert(vt.emitted[1].refcon == reinterpret_cast<void *>(0x5200u));
    assert(vt.emitted[1].pb != nullptr && vt.emitted[1].pb->width == 1920u && vt.emitted[1].pb->height == 1080u);

    /* 2. Auto-next downscale 1920x1080 -> 640x360 HEVC (sps_max_num_reorder_pics=3):
     *    MUST reset kernel VPU session, reconfigure pixel buffer attrs to 640x360, keep reorder_depth==0. */
    auto sps360 = makeHevcSps(1u, 93u, 1u, 640u, 360u, 0u, 0u, 3u);
    Tb376fcVtParamSetSlice ps360[3] = {
        {vps1, sizeof(vps1)}, {sps360.data(), sps360.size()}, {pps1, sizeof(pps1)}
    };
    Tb376fcVtDecoderConfig cfg360{
        TB376FC_VT_CODEC_HVC1, 640u, 360u, 4u, TB376FC_VT_PIXEL_FMT_420V, 0u, ps360, 3u, 0u
    };
    assert(tb376fc_vt_decoder_reconfigure(&dec, &cfg360) == 0);
    assert(dec.reorder_depth == 0u && dec.width == 640u && dec.height == 360u);
    assert(kern.createCalls == 3u && kern.destroyCalls == 2u);
    assert(vt.configureCalls == 2u && vt.lastCfgW == 640u && vt.lastCfgH == 360u);
    Tb376fcVtSampleInput v3f0{hvccIdr.data(), hvccIdr.size(), 3000ull, reinterpret_cast<void *>(0x5300u), 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &v3f0) == 0);
    assert(vt.emitted.size() == 3u && dec.reorder_count == 0u);
    assert(vt.emitted[2].refcon == reinterpret_cast<void *>(0x5300u));
    assert(vt.emitted[2].pb != nullptr && vt.emitted[2].pb->width == 640u && vt.emitted[2].pb->height == 360u);

    /* 3. Upscale + full-range switch 640x360 '420v' -> 1280x720 '420f' */
    auto sps720 = makeHevcSps(1u, 120u, 1u, 1280u, 720u, 0u, 0u, 2u);
    Tb376fcVtParamSetSlice ps720[3] = {
        {vps1, sizeof(vps1)}, {sps720.data(), sps720.size()}, {pps2, sizeof(pps2)}
    };
    Tb376fcVtDecoderConfig cfg720f{
        TB376FC_VT_CODEC_HVC1, 1280u, 720u, 4u, TB376FC_VT_PIXEL_FMT_420F, 0u, ps720, 3u, 0u
    };
    assert(tb376fc_vt_decoder_reconfigure(&dec, &cfg720f) == 0);
    assert(dec.reorder_depth == 0u && dec.width == 1280u && dec.height == 720u);
    assert(dec.output_pixel_format == TB376FC_VT_PIXEL_FMT_420F);
    assert(kern.createCalls == 4u && kern.destroyCalls == 3u);
    assert(vt.configureCalls == 3u && vt.lastCfgW == 1280u && vt.lastCfgH == 720u &&
           vt.lastCfgFmt == TB376FC_VT_PIXEL_FMT_420F);
    Tb376fcVtSampleInput v4f0{hvccIdr.data(), hvccIdr.size(), 4000ull, reinterpret_cast<void *>(0x5400u), 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &v4f0) == 0);
    assert(vt.emitted.size() == 4u && vt.emitted[3].refcon == reinterpret_cast<void *>(0x5400u));
    assert(vt.emitted[3].pb != nullptr && vt.emitted[3].pb->width == 1280u && vt.emitted[3].pb->height == 720u);

    /* 4. Metadata-only reconfigure with identical dims, pixel format, and param sets: NO VPU reset */
    assert(tb376fc_vt_decoder_reconfigure(&dec, &cfg720f) == 0);
    assert(kern.createCalls == 4u && kern.destroyCalls == 3u && vt.configureCalls == 3u);
    assert(dec.reorder_depth == 0u);

    /* 5. Fail-closed rejection of mid-stream 10-bit HEVC Main10 keeps existing 720p session intact */
    auto spsMain10 = makeHevcSps(2u, 120u, 1u, 1920u, 1080u, 2u, 2u, 2u);
    Tb376fcVtParamSetSlice psMain10[3] = {
        {vps1, sizeof(vps1)}, {spsMain10.data(), spsMain10.size()}, {pps2, sizeof(pps2)}
    };
    Tb376fcVtDecoderConfig cfgMain10{
        TB376FC_VT_CODEC_HVC1, 1920u, 1080u, 4u, TB376FC_VT_PIXEL_FMT_420V, 0u, psMain10, 3u, 0u
    };
    assert(tb376fc_vt_decoder_reconfigure(&dec, &cfgMain10) == -ENOTSUP);
    assert(dec.active && dec.width == 1280u && dec.height == 720u && dec.reorder_depth == 0u);
    assert(kern.createCalls == 4u && kern.destroyCalls == 3u);

    tb376fc_vt_decoder_end_session(&dec);
    assert(kern.createCalls == kern.destroyCalls && kern.mapCalls == kern.unmapCalls);
}

/* Suite 17: Failed destroy/reset/reconfigure recovery (no poisoned -ENOTCONN state,
 * full metadata/param-set rollback) and EOF flush refcon safety edge cases. */
static void testSuite17FailedResetReconfigureRecoveryAndFlushSafety() {
    MockVpuKernel kern;
    kern.fwBooted = true;
    MockVtSession vt;
    Tb376fcVpuIpcOps iops = kern.ops();
    Tb376fcVtEmitOps eops = vt.ops();

    Tb376fcVtDecoder dec;
    tb376fc_vt_decoder_init(&dec, &iops, &eops);

    const uint8_t vps1[] = {0x40, 0x01, 0x0c, 0x01};
    const uint8_t pps1[] = {0x44, 0x01, 0xc0, 0xf2};
    const uint8_t pps2[] = {0x44, 0x01, 0xc1, 0xe0};
    auto sps1080 = makeHevcSps(1u, 120u, 1u, 1920u, 1080u, 0u, 0u, 2u);
    auto sps360 = makeHevcSps(1u, 93u, 1u, 640u, 360u, 0u, 0u, 2u);
    auto sps720 = makeHevcSps(1u, 120u, 1u, 1280u, 720u, 0u, 0u, 2u);
    Tb376fcVtParamSetSlice ps1080[3] = {{vps1, sizeof(vps1)}, {sps1080.data(), sps1080.size()}, {pps1, sizeof(pps1)}};
    Tb376fcVtParamSetSlice ps360[3] = {{vps1, sizeof(vps1)}, {sps360.data(), sps360.size()}, {pps2, sizeof(pps2)}};
    Tb376fcVtParamSetSlice ps720[3] = {{vps1, sizeof(vps1)}, {sps720.data(), sps720.size()}, {pps1, sizeof(pps1)}};
    Tb376fcVtDecoderConfig cfg1080{
        TB376FC_VT_CODEC_HVC1, 1920u, 1080u, 4u, TB376FC_VT_PIXEL_FMT_420V, 0u, ps1080, 3u, 0u
    };
    Tb376fcVtDecoderConfig cfg360{
        TB376FC_VT_CODEC_HVC1, 640u, 360u, 4u, TB376FC_VT_PIXEL_FMT_420V, 0u, ps360, 3u, 0u
    };
    Tb376fcVtDecoderConfig cfg720f{
        TB376FC_VT_CODEC_HVC1, 1280u, 720u, 4u, TB376FC_VT_PIXEL_FMT_420F, 0u, ps720, 3u, 0u
    };

    const uint8_t hevcIdr[] = {0x26, 0x01, 0xaf, 0x08};
    auto hvccIdr = wrapLen4(hevcIdr, sizeof(hevcIdr));

    assert(tb376fc_vt_decoder_begin_session(&dec, &cfg1080) == 0);
    Tb376fcVtSampleInput f0{hvccIdr.data(), hvccIdr.size(), 1000ull, reinterpret_cast<void *>(0x6100u), 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &f0) == 0);
    assert(vt.emitted.size() == 1u);

    /* 1. Failed destroy_session() inside reset() MUST NOT leave active==true with session_id==0;
     *    next decode transparently reopens IPC + creates fresh HW session instead of returning -ENOTCONN! */
    kern.failDestroySession = true;
    assert(tb376fc_vt_decoder_reset(&dec) == -ETIMEDOUT);
    assert(!dec.active && dec.needs_hw_session_reset && dec.ipc.session_id == 0u && dec.ipc.conn == 0u);
    assert(kern.mapCalls == kern.unmapCalls);
    kern.failDestroySession = false;

    Tb376fcVtSampleInput f1{hvccIdr.data(), hvccIdr.size(), 2000ull, reinterpret_cast<void *>(0x6101u), 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &f1) == 0);
    assert(dec.active && !dec.needs_hw_session_reset && dec.ipc.session_id != 0u);
    assert(vt.emitted.size() == 2u && vt.emitted[1].refcon == reinterpret_cast<void *>(0x6101u));
    assert(vt.emitted[1].pb != nullptr && vt.emitted[1].pb->width == 1920u && vt.emitted[1].pb->height == 1080u);

    /* 2. Failed create_session() inside reset() also marks active=false + needs_hw_session_reset=true
     *    and cleanly recovers on the next decode_sample(). */
    kern.failCreateSession = true;
    assert(tb376fc_vt_decoder_reset(&dec) == -EBUSY);
    assert(!dec.active && dec.needs_hw_session_reset && dec.ipc.session_id == 0u);
    kern.failCreateSession = false;

    Tb376fcVtSampleInput f2{hvccIdr.data(), hvccIdr.size(), 3000ull, reinterpret_cast<void *>(0x6102u), 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &f2) == 0);
    assert(dec.active && !dec.needs_hw_session_reset && dec.ipc.session_id != 0u);
    assert(vt.emitted.size() == 3u && vt.emitted[2].refcon == reinterpret_cast<void *>(0x6102u));

    /* 3a. Failed reconfigure() during destroy_session() rolls back width/height/format/param_sets
     *     and lets a retry of reconfigure() succeed cleanly! */
    const std::vector<uint8_t> saved1080Ps(dec.param_sets_buf, dec.param_sets_buf + dec.param_sets_bytes);
    const uint32_t cfgCallsBefore = vt.configureCalls;
    kern.failDestroySession = true;
    assert(tb376fc_vt_decoder_reconfigure(&dec, &cfg360) == -ETIMEDOUT);
    assert(!dec.active && dec.needs_hw_session_reset && dec.ipc.session_id == 0u);
    assert(dec.width == 1920u && dec.height == 1080u && dec.output_pixel_format == TB376FC_VT_PIXEL_FMT_420V);
    assert(dec.param_sets_bytes == saved1080Ps.size() &&
           std::memcmp(dec.param_sets_buf, saved1080Ps.data(), saved1080Ps.size()) == 0);
    assert(vt.configureCalls == cfgCallsBefore);
    kern.failDestroySession = false;

    assert(tb376fc_vt_decoder_reconfigure(&dec, &cfg360) == 0);
    assert(dec.active && !dec.needs_hw_session_reset && dec.width == 640u && dec.height == 360u);
    assert(vt.configureCalls == cfgCallsBefore + 1u && vt.lastCfgW == 640u && vt.lastCfgH == 360u);
    Tb376fcVtSampleInput f3{hvccIdr.data(), hvccIdr.size(), 4000ull, reinterpret_cast<void *>(0x6103u), 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &f3) == 0);
    assert(vt.emitted.size() == 4u && vt.emitted[3].pb != nullptr &&
           vt.emitted[3].pb->width == 640u && vt.emitted[3].pb->height == 360u);

    /* 3b. Failed reconfigure() during create_session() rolls back to 640x360 '420v' and recovers
     *     transparently on a direct decode_sample() call! */
    kern.failCreateSession = true;
    assert(tb376fc_vt_decoder_reconfigure(&dec, &cfg720f) == -EBUSY);
    assert(!dec.active && dec.needs_hw_session_reset && dec.ipc.session_id == 0u);
    assert(dec.width == 640u && dec.height == 360u && dec.output_pixel_format == TB376FC_VT_PIXEL_FMT_420V);
    kern.failCreateSession = false;

    Tb376fcVtSampleInput f4{hvccIdr.data(), hvccIdr.size(), 5000ull, reinterpret_cast<void *>(0x6104u), 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &f4) == 0);
    assert(dec.active && !dec.needs_hw_session_reset && dec.width == 640u && dec.height == 360u);
    assert(vt.emitted.size() == 5u && vt.emitted[4].refcon == reinterpret_cast<void *>(0x6104u));

    /* 4. end_session() from failed-reset recovery state fails closed cleanly with zero leaks */
    kern.failCreateSession = true;
    assert(tb376fc_vt_decoder_reset(&dec) == -EBUSY);
    assert(!dec.active && dec.needs_hw_session_reset);
    kern.failCreateSession = false;
    tb376fc_vt_decoder_end_session(&dec);
    assert(!dec.active && !dec.needs_hw_session_reset);
    assert(kern.mapCalls == kern.unmapCalls);
    assert(tb376fc_vt_decoder_decode_sample(&dec, &f4) == -EINVAL);
    assert(tb376fc_vt_decoder_reset(&dec) == -EINVAL);
    assert(tb376fc_vt_decoder_reconfigure(&dec, &cfg360) == -EINVAL);

    /* 5. EOF flush() edge cases:
     *    5a) Terminal WIRE_EOS on last non-empty drained frame stops drain loop without extra IPC.
     *    5b) PTS-mismatched drained frame still pairs with oldest pending refcon (never NULL),
     *        and extra orphan drained frame with no pending inputs is not emitted with NULL refcon.
     *    5c) hw_buffered_frames == 0 with leftover unmatched pending_inputs still emits FRAME_DROPPED. */
    vt.emitted.clear();
    auto avcSps = makeH264Sps(100u, 40u, 1u, 0u, 0u, 1280u, 720u, true, true, 2u);
    const uint8_t avcPps[] = {0x68u, 0xeeu, 0x3cu, 0x80u};
    const Tb376fcVtParamSetSlice avcPs[2] = {{avcSps.data(), avcSps.size()}, {avcPps, sizeof(avcPps)}};
    Tb376fcVtDecoderConfig avcCfg{
        TB376FC_VT_CODEC_AVC1, 1280u, 720u, 4u, TB376FC_VT_PIXEL_FMT_420V, 0u, avcPs, 2u, 0u
    };
    const uint8_t idrNal[] = {0x65u, 0x88u, 0x84u, 0x00u};
    const uint8_t pNal[] = {0x41u, 0x9au, 0x22u, 0x11u};
    auto avccIdr = wrapLen4(idrNal, sizeof(idrNal));
    auto avccP = wrapLen4(pNal, sizeof(pNal));

    assert(tb376fc_vt_decoder_begin_session(&dec, &avcCfg) == 0);
    MockConn *mc = kern.lookup(dec.ipc.conn);
    assert(mc != nullptr);
    mc->hwReorderDelay = 2u;
    mc->drainTagLastWithWireEos = true;
    const uint64_t ptsA[3] = {100ull, 300ull, 200ull};
    for (uint32_t i = 0u; i < 3u; ++i) {
        const auto &b = (i == 0u) ? avccIdr : avccP;
        Tb376fcVtSampleInput s{
            b.data(), b.size(), ptsA[i],
            reinterpret_cast<void *>(static_cast<uintptr_t>(0x7100u + i)),
            TB376FC_VT_DECODE_FLAG_ENABLE_REORDER
        };
        assert(tb376fc_vt_decoder_decode_sample(&dec, &s) == 0);
    }
    assert(dec.hw_buffered_frames == 2u);
    assert(tb376fc_vt_decoder_flush(&dec) == 0);
    assert(mc->drainCalls == 2u); /* Stopped on terminal WIRE_EOS without redundant 3rd drain! */
    assert(vt.emitted.size() == 3u);
    for (uint32_t i = 0u; i < 3u; ++i) {
        assert(vt.emitted[i].refcon != nullptr && vt.emitted[i].pb != nullptr);
    }

    /* 5b) Mismatched PTS drained frame + extra orphan drained frame with no pending inputs */
    vt.emitted.clear();
    assert(tb376fc_vt_decoder_reset(&dec) == 0);
    mc = kern.lookup(dec.ipc.conn);
    assert(mc != nullptr);
    mc->hwReorderDelay = 1u;
    mc->drainTagLastWithWireEos = false;
    mc->drainForcePtsMismatch = true;
    mc->drainEmitExtraOrphan = true;
    mc->drainCalls = 0u;
    Tb376fcVtSampleInput m0{avccIdr.data(), avccIdr.size(), 1000ull, reinterpret_cast<void *>(0x7201u), 0u};
    Tb376fcVtSampleInput m1{avccP.data(), avccP.size(), 2000ull, reinterpret_cast<void *>(0x7202u), 0u};
    assert(tb376fc_vt_decoder_decode_sample(&dec, &m0) == 0);
    assert(tb376fc_vt_decoder_decode_sample(&dec, &m1) == 0);
    assert(dec.hw_buffered_frames == 1u);
    assert(tb376fc_vt_decoder_flush(&dec) == 0);
    /* Exactly 2 emitted frames (m0 + m1 with real non-NULL refcons); extra orphan frame NOT emitted with NULL! */
    assert(vt.emitted.size() == 2u);
    assert(vt.emitted[0].refcon != nullptr && vt.emitted[1].refcon != nullptr);
    assert(vt.emitted[1].refcon == reinterpret_cast<void *>(0x7202u));

    /* 5c) hw_buffered_frames == 0 with leftover unmatched pending_inputs -> emits FRAME_DROPPED */
    vt.emitted.clear();
    assert(tb376fc_vt_decoder_reset(&dec) == 0);
    dec.pending_inputs[0].in_use = true;
    dec.pending_inputs[0].pts_ns = 9000ull;
    dec.pending_inputs[0].decode_seq = 1ull;
    dec.pending_inputs[0].frame_refcon = reinterpret_cast<void *>(0x7300u);
    dec.pending_inputs[0].do_not_output = false;
    assert(dec.hw_buffered_frames == 0u);
    assert(tb376fc_vt_decoder_flush(&dec) == 0);
    assert(!dec.pending_inputs[0].in_use);
    assert(vt.emitted.size() == 1u);
    assert(vt.emitted[0].refcon == reinterpret_cast<void *>(0x7300u));
    assert(vt.emitted[0].pb == nullptr && (vt.emitted[0].infoFlags & TB376FC_VT_EMIT_FLAG_FRAME_DROPPED) != 0u);

    tb376fc_vt_decoder_end_session(&dec);
    assert(kern.mapCalls == kern.unmapCalls);
}

}  // namespace

int main() {
    testSuite1H264Lifecycle();
    testSuite2LargeOobKeyframe();
    testSuite3HevcMainAndMain10Reject();
    testSuite4PscRemapAndRawOffset();
    testSuite5FormatChangeAndFlush();
    testSuite6ErrorsAndFailClosed();
    testSuite7ConcurrentDecoders();
    testSuite8DirectIpcBoundaries();
    testSuite9ParamSetValidationAndFailClosed();
    testSuite10BFrameReorder();
    testSuite11SeekResetWithoutStaleFrames();
    testSuite12RealWorldStreamsAndMultiFrame();
    testSuite13CodedHeightCropAndSyncInvalidate();
    testSuite14HwBufferedBFrameStreamingAndDrain();
    testSuite15DefaultImmediateEmissionForHevc();
    testSuite16AutoNextReconfigureKeepsImmediateEmission();
    testSuite17FailedResetReconfigureRecoveryAndFlushSafety();
    std::printf("PASS [test_vpu_vt]: 17/17 suites PASS (H.264/HEVC lifecycle, 64KiB OOB, SPS/PPS/VPS 10-bit/4:2:2/4:4:4/interlaced/>4K fail-closed, B-frame PTS reorder & refcon pairing, seek/discontinuity DPB reset, PSC remap, concurrent sessions, direct IPC, real 10-frame/1080p/HEVC streams, 1080p coded-1088 crop & sync invalidate, HW-buffered B-frame streaming & drain, default 1-for-1 immediate emission, MSE auto-next reconfigure & downscale/upscale, failed reset/reconfigure recovery & EOF flush refcon safety)\n");
    return 0;
}
