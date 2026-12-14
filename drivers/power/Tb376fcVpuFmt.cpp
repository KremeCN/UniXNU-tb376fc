/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * '420v'/'420f' NV12 Linear & UBWC 4.0 Layout,
 * Tile Converter, and Annex-B H.264/HEVC NAL Validator.
 */
#include "Tb376fcVpuInternal.h"

#if !defined(KERNEL) && !defined(XNU_KERNEL_PRIVATE) && !defined(MACH_KERNEL_PRIVATE)
#include <string.h>
#endif

using namespace tb376fc_vpu_detail;

extern "C" {

int tb376fc_iris_vpu_calc_420v_layout(
    uint32_t width,
    uint32_t height,
    uint32_t color_format,
    Tb376fcVpu420vLayout *out_layout) {
    if (!out_layout || width < TB376FC_VPU_MIN_DIM || height < TB376FC_VPU_MIN_DIM ||
        width > TB376FC_VPU_MAX_DIM || height > TB376FC_VPU_MAX_DIM ||
        (width & 1u) != 0u || (height & 1u) != 0u) {
        return TB376FC_VPU_ERR_FORMAT;
    }
    if (color_format != TB376FC_VPU_COLOR_NV12_LINEAR && color_format != TB376FC_VPU_COLOR_NV12_UBWC) {
        return TB376FC_VPU_ERR_FORMAT;
    }
    vpuZero(out_layout, sizeof(*out_layout));
    out_layout->width = width;
    out_layout->height = height;
    out_layout->color_format = color_format;
    out_layout->y_stride = alignUpU32(width, TB376FC_VPU_NV12_STRIDE_ALIGN);
    out_layout->y_scanlines = alignUpU32(height, TB376FC_VPU_NV12_Y_SCAN_ALIGN);
    out_layout->uv_stride = alignUpU32(width, TB376FC_VPU_NV12_STRIDE_ALIGN);
    out_layout->uv_scanlines = alignUpU32(height / 2u, TB376FC_VPU_NV12_UV_SCAN_ALIGN);
    out_layout->min_texel_align = TB376FC_VPU_NV12_STRIDE_ALIGN;

    if (color_format == TB376FC_VPU_COLOR_NV12_LINEAR) {
        out_layout->y_meta_bytes = 0ull;
        out_layout->y_data_bytes = static_cast<uint64_t>(out_layout->y_stride) * out_layout->y_scanlines;
        out_layout->y_plane_bytes = alignUpU64(out_layout->y_data_bytes, 4096ull);
        out_layout->uv_meta_bytes = 0ull;
        out_layout->uv_data_bytes = static_cast<uint64_t>(out_layout->uv_stride) * out_layout->uv_scanlines;
        out_layout->uv_plane_bytes = alignUpU64(out_layout->uv_data_bytes, 4096ull);
    } else {
        /* UBWC 4.0: 32x8 Y tiles (meta 64x16 aligned), 16x8 UV tiles */
        const uint32_t yMetaStride = alignUpU32((width + 31u) / 32u, 64u);
        const uint32_t yMetaHeight = alignUpU32((height + 7u) / 8u, 16u);
        out_layout->y_meta_bytes = alignUpU64(static_cast<uint64_t>(yMetaStride) * yMetaHeight, 4096ull);
        out_layout->y_data_bytes = alignUpU64(static_cast<uint64_t>(out_layout->y_stride) * out_layout->y_scanlines, 4096ull);
        out_layout->y_plane_bytes = out_layout->y_meta_bytes + out_layout->y_data_bytes;

        const uint32_t uvMetaStride = alignUpU32(((width / 2u) + 15u) / 16u, 64u);
        const uint32_t uvMetaHeight = alignUpU32(((height / 2u) + 7u) / 8u, 16u);
        out_layout->uv_meta_bytes = alignUpU64(static_cast<uint64_t>(uvMetaStride) * uvMetaHeight, 4096ull);
        out_layout->uv_data_bytes = alignUpU64(static_cast<uint64_t>(out_layout->uv_stride) * out_layout->uv_scanlines, 4096ull);
        out_layout->uv_plane_bytes = out_layout->uv_meta_bytes + out_layout->uv_data_bytes;
    }
    out_layout->y_offset = 0ull;
    out_layout->uv_offset = out_layout->y_plane_bytes;
    out_layout->total_bytes = out_layout->y_plane_bytes + out_layout->uv_plane_bytes;
    return TB376FC_VPU_OK;
}

int tb376fc_iris_vpu_validate_420v_planes(const Tb376fcVpu420vPlaneDesc *desc) {
    if (!desc) return TB376FC_VPU_ERR_ARG;
    if (desc->pixel_format != TB376FC_VPU_FOURCC_420V && desc->pixel_format != TB376FC_VPU_FOURCC_420F) {
        return TB376FC_VPU_ERR_FORMAT;
    }
    Tb376fcVpu420vLayout req;
    int rc = tb376fc_iris_vpu_calc_420v_layout(desc->width, desc->height, desc->color_format, &req);
    if (rc != TB376FC_VPU_OK) return rc;
    const uint32_t align = desc->strict_venus_stride ? TB376FC_VPU_NV12_STRIDE_ALIGN :
                           ((desc->min_texel_align != 0u) ? desc->min_texel_align : 16u);
    if (desc->y_stride < desc->width || desc->uv_stride < desc->width) return TB376FC_VPU_ERR_FORMAT;
    if ((desc->y_stride % align) != 0u || (desc->uv_stride % align) != 0u) return TB376FC_VPU_ERR_FORMAT;
    if (desc->strict_venus_stride && (desc->y_stride < req.y_stride || desc->uv_stride < req.uv_stride)) {
        return TB376FC_VPU_ERR_FORMAT;
    }
    const uint64_t yNeed = req.y_meta_bytes + static_cast<uint64_t>(desc->y_stride) * req.y_scanlines;
    const uint64_t uvNeed = req.uv_meta_bytes + static_cast<uint64_t>(desc->uv_stride) * req.uv_scanlines;
    if (desc->y_offset > desc->alloc_bytes || yNeed > (desc->alloc_bytes - desc->y_offset)) return TB376FC_VPU_ERR_BOUNDS;
    if (desc->uv_offset > desc->alloc_bytes || uvNeed > (desc->alloc_bytes - desc->uv_offset)) return TB376FC_VPU_ERR_BOUNDS;
    if (rangesOverlapU64(desc->y_offset, desc->y_offset + yNeed, desc->uv_offset, desc->uv_offset + uvNeed)) {
        return TB376FC_VPU_ERR_OVERLAP;
    }
    return TB376FC_VPU_OK;
}

int tb376fc_iris_vpu_nv12_linear_to_ubwc_tile(
    const uint8_t *linear_buf,
    size_t linear_bytes,
    uint8_t *ubwc_buf,
    size_t ubwc_bytes,
    uint32_t width,
    uint32_t height) {
    if (!linear_buf || !ubwc_buf) return TB376FC_VPU_ERR_ARG;
    Tb376fcVpu420vLayout linLay, ubLay;
    if (tb376fc_iris_vpu_calc_420v_layout(width, height, TB376FC_VPU_COLOR_NV12_LINEAR, &linLay) != TB376FC_VPU_OK ||
        tb376fc_iris_vpu_calc_420v_layout(width, height, TB376FC_VPU_COLOR_NV12_UBWC, &ubLay) != TB376FC_VPU_OK) {
        return TB376FC_VPU_ERR_FORMAT;
    }
    if (linear_bytes < linLay.total_bytes || ubwc_bytes < ubLay.total_bytes) return TB376FC_VPU_ERR_BOUNDS;
    vpuZero(ubwc_buf, static_cast<size_t>(ubLay.total_bytes));
    /* Mark metadata blocks uncompressed (0xff) and tile 32x8 Y / 32x8 UV into data regions */
    for (uint64_t i = 0ull; i < ubLay.y_meta_bytes; ++i) ubwc_buf[i] = 0xffu;
    uint8_t *ubY = ubwc_buf + ubLay.y_meta_bytes;
    const uint32_t tilesX = ubLay.y_stride / 32u;
    for (uint32_t y = 0u; y < height; ++y) {
        const uint32_t ty = y / 8u;
        const uint32_t ry = y % 8u;
        for (uint32_t tx = 0u; tx < tilesX; ++tx) {
            const uint32_t x = tx * 32u;
            if (x >= width) break;
            const uint32_t copyW = (width - x >= 32u) ? 32u : (width - x);
            const size_t dstOff = (static_cast<size_t>(ty) * tilesX + tx) * 256u + static_cast<size_t>(ry) * 32u;
            const size_t srcOff = static_cast<size_t>(y) * linLay.y_stride + x;
            vpuCopy(ubY + dstOff, linear_buf + srcOff, copyW);
        }
    }
    uint8_t *ubUvBase = ubwc_buf + ubLay.uv_offset;
    for (uint64_t i = 0ull; i < ubLay.uv_meta_bytes; ++i) ubUvBase[i] = 0xffu;
    uint8_t *ubUv = ubUvBase + ubLay.uv_meta_bytes;
    const uint8_t *linUv = linear_buf + linLay.uv_offset;
    const uint32_t uvTilesX = ubLay.uv_stride / 32u;
    for (uint32_t y = 0u; y < height / 2u; ++y) {
        const uint32_t ty = y / 8u;
        const uint32_t ry = y % 8u;
        for (uint32_t tx = 0u; tx < uvTilesX; ++tx) {
            const uint32_t x = tx * 32u;
            if (x >= width) break;
            const uint32_t copyW = (width - x >= 32u) ? 32u : (width - x);
            const size_t dstOff = (static_cast<size_t>(ty) * uvTilesX + tx) * 256u + static_cast<size_t>(ry) * 32u;
            const size_t srcOff = static_cast<size_t>(y) * linLay.uv_stride + x;
            vpuCopy(ubUv + dstOff, linUv + srcOff, copyW);
        }
    }
    return TB376FC_VPU_OK;
}

int tb376fc_iris_vpu_nv12_ubwc_tile_to_linear(
    const uint8_t *ubwc_buf,
    size_t ubwc_bytes,
    uint8_t *linear_buf,
    size_t linear_bytes,
    uint32_t width,
    uint32_t height) {
    if (!ubwc_buf || !linear_buf) return TB376FC_VPU_ERR_ARG;
    Tb376fcVpu420vLayout linLay, ubLay;
    if (tb376fc_iris_vpu_calc_420v_layout(width, height, TB376FC_VPU_COLOR_NV12_LINEAR, &linLay) != TB376FC_VPU_OK ||
        tb376fc_iris_vpu_calc_420v_layout(width, height, TB376FC_VPU_COLOR_NV12_UBWC, &ubLay) != TB376FC_VPU_OK) {
        return TB376FC_VPU_ERR_FORMAT;
    }
    if (linear_bytes < linLay.total_bytes || ubwc_bytes < ubLay.total_bytes) return TB376FC_VPU_ERR_BOUNDS;
    vpuZero(linear_buf, static_cast<size_t>(linLay.total_bytes));
    const uint8_t *ubY = ubwc_buf + ubLay.y_meta_bytes;
    const uint32_t tilesX = ubLay.y_stride / 32u;
    for (uint32_t y = 0u; y < height; ++y) {
        const uint32_t ty = y / 8u;
        const uint32_t ry = y % 8u;
        for (uint32_t tx = 0u; tx < tilesX; ++tx) {
            const uint32_t x = tx * 32u;
            if (x >= width) break;
            const uint32_t copyW = (width - x >= 32u) ? 32u : (width - x);
            const size_t srcOff = (static_cast<size_t>(ty) * tilesX + tx) * 256u + static_cast<size_t>(ry) * 32u;
            const size_t dstOff = static_cast<size_t>(y) * linLay.y_stride + x;
            vpuCopy(linear_buf + dstOff, ubY + srcOff, copyW);
        }
    }
    const uint8_t *ubUv = ubwc_buf + ubLay.uv_offset + ubLay.uv_meta_bytes;
    uint8_t *linUv = linear_buf + linLay.uv_offset;
    const uint32_t uvTilesX = ubLay.uv_stride / 32u;
    for (uint32_t y = 0u; y < height / 2u; ++y) {
        const uint32_t ty = y / 8u;
        const uint32_t ry = y % 8u;
        for (uint32_t tx = 0u; tx < uvTilesX; ++tx) {
            const uint32_t x = tx * 32u;
            if (x >= width) break;
            const uint32_t copyW = (width - x >= 32u) ? 32u : (width - x);
            const size_t srcOff = (static_cast<size_t>(ty) * uvTilesX + tx) * 256u + static_cast<size_t>(ry) * 32u;
            const size_t dstOff = static_cast<size_t>(y) * linLay.uv_stride + x;
            vpuCopy(linUv + dstOff, ubUv + srcOff, copyW);
        }
    }
    return TB376FC_VPU_OK;
}

int tb376fc_iris_vpu_validate_annexb(
    uint32_t codec,
    const uint8_t *nal_buf,
    size_t nal_bytes,
    bool *out_has_idr,
    uint32_t *out_nal_count) {
    if (!nal_buf || nal_bytes < 4u) return TB376FC_VPU_ERR_ARG;
    if (codec != TB376FC_VPU_CODEC_H264 && codec != TB376FC_VPU_CODEC_HEVC) {
        return TB376FC_VPU_ERR_FORMAT;
    }
    bool hasIdr = false;
    uint32_t nalCount = 0u;
    size_t i = 0u;
    while (i + 3u < nal_bytes) {
        size_t scLen = 0u;
        if (nal_buf[i] == 0u && nal_buf[i + 1u] == 0u && nal_buf[i + 2u] == 1u) {
            scLen = 3u;
        } else if (i + 4u < nal_bytes && nal_buf[i] == 0u && nal_buf[i + 1u] == 0u &&
                   nal_buf[i + 2u] == 0u && nal_buf[i + 3u] == 1u) {
            scLen = 4u;
        }
        if (scLen > 0u) {
            const uint8_t hdr = nal_buf[i + scLen];
            ++nalCount;
            if (codec == TB376FC_VPU_CODEC_H264) {
                if ((hdr & 0x1fu) == 5u) hasIdr = true;
            } else {
                const uint8_t nt = (hdr >> 1) & 0x3fu;
                if (nt == 19u || nt == 20u || nt == 21u) hasIdr = true;
            }
            i += scLen + 1u;
        } else {
            ++i;
        }
    }
    if (nalCount == 0u) return TB376FC_VPU_ERR_FORMAT;
    if (out_has_idr) *out_has_idr = hasIdr;
    if (out_nal_count) *out_nal_count = nalCount;
    return TB376FC_VPU_OK;
}

static bool vpuNalByteIsIdr(uint32_t codec, uint8_t hdr) {
    if (codec == TB376FC_VPU_CODEC_H264) {
        return (hdr & 0x1fu) == 5u;
    }
    const uint8_t nt = (hdr >> 1) & 0x3fu;
    return (nt == 19u || nt == 20u || nt == 21u);
}

int tb376fc_iris_vpu_append_annexb_nal(
    const uint8_t *nal_payload,
    size_t nal_bytes,
    uint8_t *out_buf,
    size_t out_cap,
    size_t *io_offset) {
    if (!nal_payload || nal_bytes == 0u || !out_buf || !io_offset) {
        return TB376FC_VPU_ERR_ARG;
    }
    const size_t pos = *io_offset;
    if (pos > out_cap) {
        return TB376FC_VPU_ERR_BOUNDS;
    }
    const size_t rem = out_cap - pos;
    if (rem < 4u || nal_bytes > (rem - 4u)) {
        return TB376FC_VPU_ERR_BOUNDS;
    }
    out_buf[pos] = 0x00u;
    out_buf[pos + 1u] = 0x00u;
    out_buf[pos + 2u] = 0x00u;
    out_buf[pos + 3u] = 0x01u;
    vpuCopy(out_buf + pos + 4u, nal_payload, nal_bytes);
    *io_offset = pos + 4u + nal_bytes;
    return TB376FC_VPU_OK;
}

int tb376fc_iris_vpu_avcc_to_annexb(
    uint32_t codec,
    const uint8_t *param_sets_annexb,
    size_t param_sets_bytes,
    const uint8_t *sample_buf,
    size_t sample_bytes,
    uint32_t length_size,
    uint8_t *out_buf,
    size_t out_cap,
    size_t *out_written,
    bool *out_has_idr,
    uint32_t *out_nal_count) {
    if (out_written) *out_written = 0u;
    if (out_has_idr) *out_has_idr = false;
    if (out_nal_count) *out_nal_count = 0u;
    if (!sample_buf || sample_bytes == 0u || !out_buf || !out_written) {
        return TB376FC_VPU_ERR_ARG;
    }
    if (codec != TB376FC_VPU_CODEC_H264 && codec != TB376FC_VPU_CODEC_HEVC) {
        return TB376FC_VPU_ERR_FORMAT;
    }
    if (length_size != 1u && length_size != 2u && length_size != 4u) {
        return TB376FC_VPU_ERR_FORMAT;
    }

    size_t pos = 0u;
    bool hasIdr = false;
    uint32_t totalNals = 0u;

    if (param_sets_bytes > 0u) {
        if (!param_sets_annexb) {
            return TB376FC_VPU_ERR_ARG;
        }
        const bool startsWithSc =
            (param_sets_bytes >= 4u && param_sets_annexb[0] == 0u &&
             param_sets_annexb[1] == 0u && param_sets_annexb[2] == 1u) ||
            (param_sets_bytes >= 5u && param_sets_annexb[0] == 0u &&
             param_sets_annexb[1] == 0u && param_sets_annexb[2] == 0u &&
             param_sets_annexb[3] == 1u);
        if (!startsWithSc) {
            return TB376FC_VPU_ERR_FORMAT;
        }
        bool psIdr = false;
        uint32_t psNals = 0u;
        const int vrc = tb376fc_iris_vpu_validate_annexb(
            codec, param_sets_annexb, param_sets_bytes, &psIdr, &psNals);
        if (vrc != TB376FC_VPU_OK) {
            return vrc;
        }
        if (param_sets_bytes > out_cap) {
            return TB376FC_VPU_ERR_BOUNDS;
        }
        vpuCopy(out_buf, param_sets_annexb, param_sets_bytes);
        pos = param_sets_bytes;
        hasIdr = psIdr;
        totalNals = psNals;
    }

    size_t srcOff = 0u;
    uint32_t sampleNals = 0u;
    while (srcOff < sample_bytes) {
        if ((sample_bytes - srcOff) < static_cast<size_t>(length_size)) {
            return TB376FC_VPU_ERR_FORMAT;
        }
        uint32_t nalLen = 0u;
        for (uint32_t b = 0u; b < length_size; ++b) {
            nalLen = (nalLen << 8) | static_cast<uint32_t>(sample_buf[srcOff + b]);
        }
        srcOff += static_cast<size_t>(length_size);
        if (nalLen == 0u || static_cast<size_t>(nalLen) > (sample_bytes - srcOff)) {
            return TB376FC_VPU_ERR_FORMAT;
        }
        const int arc = tb376fc_iris_vpu_append_annexb_nal(
            sample_buf + srcOff, static_cast<size_t>(nalLen), out_buf, out_cap, &pos);
        if (arc != TB376FC_VPU_OK) {
            return arc;
        }
        if (vpuNalByteIsIdr(codec, sample_buf[srcOff])) {
            hasIdr = true;
        }
        srcOff += static_cast<size_t>(nalLen);
        sampleNals += 1u;
    }
    if (sampleNals == 0u) {
        return TB376FC_VPU_ERR_FORMAT;
    }
    *out_written = pos;
    if (out_has_idr) *out_has_idr = hasIdr;
    if (out_nal_count) *out_nal_count = totalNals + sampleNals;
    return TB376FC_VPU_OK;
}

int tb376fc_iris_vpu_copy_nv12_to_420v_planes(
    const uint8_t *src_buf,
    size_t src_bytes,
    uint64_t src_y_offset,
    uint32_t src_y_stride,
    uint64_t src_uv_offset,
    uint32_t src_uv_stride,
    uint32_t width,
    uint32_t height,
    uint8_t *dst_y,
    size_t dst_y_bytes,
    uint32_t dst_y_stride,
    uint8_t *dst_uv,
    size_t dst_uv_bytes,
    uint32_t dst_uv_stride) {
    if (!src_buf || !dst_y || !dst_uv) {
        return TB376FC_VPU_ERR_ARG;
    }
    if (width < TB376FC_VPU_MIN_DIM || height < TB376FC_VPU_MIN_DIM ||
        width > TB376FC_VPU_MAX_DIM || height > TB376FC_VPU_MAX_DIM ||
        (width & 1u) != 0u || (height & 1u) != 0u) {
        return TB376FC_VPU_ERR_FORMAT;
    }
    if (src_y_stride < width || src_uv_stride < width ||
        dst_y_stride < width || dst_uv_stride < width) {
        return TB376FC_VPU_ERR_FORMAT;
    }

    const uint32_t uvRows = height / 2u;
    const uint64_t srcYNeed = static_cast<uint64_t>(height - 1u) * src_y_stride + width;
    const uint64_t srcUvNeed = static_cast<uint64_t>(uvRows - 1u) * src_uv_stride + width;
    const uint64_t dstYNeed = static_cast<uint64_t>(height - 1u) * dst_y_stride + width;
    const uint64_t dstUvNeed = static_cast<uint64_t>(uvRows - 1u) * dst_uv_stride + width;

    if (src_y_offset > static_cast<uint64_t>(src_bytes) ||
        srcYNeed > (static_cast<uint64_t>(src_bytes) - src_y_offset)) {
        return TB376FC_VPU_ERR_BOUNDS;
    }
    if (src_uv_offset > static_cast<uint64_t>(src_bytes) ||
        srcUvNeed > (static_cast<uint64_t>(src_bytes) - src_uv_offset)) {
        return TB376FC_VPU_ERR_BOUNDS;
    }
    if (dstYNeed > static_cast<uint64_t>(dst_y_bytes) ||
        dstUvNeed > static_cast<uint64_t>(dst_uv_bytes)) {
        return TB376FC_VPU_ERR_BOUNDS;
    }
    if (rangesOverlapU64(src_y_offset, src_y_offset + srcYNeed,
                         src_uv_offset, src_uv_offset + srcUvNeed)) {
        return TB376FC_VPU_ERR_OVERLAP;
    }

    const uint64_t srcYAddr = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(src_buf + src_y_offset));
    const uint64_t srcUvAddr = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(src_buf + src_uv_offset));
    const uint64_t dstYAddr = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(dst_y));
    const uint64_t dstUvAddr = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(dst_uv));
    if (rangesOverlapU64(dstYAddr, dstYAddr + dstYNeed, dstUvAddr, dstUvAddr + dstUvNeed) ||
        rangesOverlapU64(srcYAddr, srcYAddr + srcYNeed, dstYAddr, dstYAddr + dstYNeed) ||
        rangesOverlapU64(srcYAddr, srcYAddr + srcYNeed, dstUvAddr, dstUvAddr + dstUvNeed) ||
        rangesOverlapU64(srcUvAddr, srcUvAddr + srcUvNeed, dstYAddr, dstYAddr + dstYNeed) ||
        rangesOverlapU64(srcUvAddr, srcUvAddr + srcUvNeed, dstUvAddr, dstUvAddr + dstUvNeed)) {
        return TB376FC_VPU_ERR_OVERLAP;
    }

    const uint8_t *srcY = src_buf + src_y_offset;
    for (uint32_t y = 0u; y < height; ++y) {
#if !defined(KERNEL) && !defined(XNU_KERNEL_PRIVATE) && !defined(MACH_KERNEL_PRIVATE)
        memcpy(dst_y + static_cast<size_t>(y) * dst_y_stride,
               srcY + static_cast<size_t>(y) * src_y_stride,
               static_cast<size_t>(width));
#else
        vpuCopy(dst_y + static_cast<size_t>(y) * dst_y_stride,
                srcY + static_cast<size_t>(y) * src_y_stride,
                static_cast<size_t>(width));
#endif
    }
    const uint8_t *srcUv = src_buf + src_uv_offset;
    for (uint32_t y = 0u; y < uvRows; ++y) {
#if !defined(KERNEL) && !defined(XNU_KERNEL_PRIVATE) && !defined(MACH_KERNEL_PRIVATE)
        memcpy(dst_uv + static_cast<size_t>(y) * dst_uv_stride,
               srcUv + static_cast<size_t>(y) * src_uv_stride,
               static_cast<size_t>(width));
#else
        vpuCopy(dst_uv + static_cast<size_t>(y) * dst_uv_stride,
                srcUv + static_cast<size_t>(y) * src_uv_stride,
                static_cast<size_t>(width));
#endif
    }
    return TB376FC_VPU_OK;
}

bool tb376fc_iris_vpu_420v_is_zerocopy_compatible(
    const Tb376fcVpu420vPlaneDesc *desc) {
    if (!desc || desc->color_format != TB376FC_VPU_COLOR_NV12_LINEAR) {
        return false;
    }
    if (desc->pixel_format != TB376FC_VPU_FOURCC_420V &&
        desc->pixel_format != TB376FC_VPU_FOURCC_420F) {
        return false;
    }
    Tb376fcVpu420vLayout req;
    if (tb376fc_iris_vpu_calc_420v_layout(
            desc->width, desc->height, TB376FC_VPU_COLOR_NV12_LINEAR, &req) != TB376FC_VPU_OK) {
        return false;
    }
    if ((desc->y_offset & UINT64_C(4095)) != 0ull) {
        return false;
    }
    if (desc->y_stride != req.y_stride || desc->uv_stride != req.uv_stride) {
        return false;
    }
    if (desc->y_offset > (UINT64_MAX - req.total_bytes)) {
        return false;
    }
    if (desc->uv_offset != (desc->y_offset + req.uv_offset)) {
        return false;
    }
    return desc->alloc_bytes >= (desc->y_offset + req.total_bytes);
}

bool tb376fc_iris_vpu_sandbox_grant_allows_proc(
    const char *grant_list,
    const char *proc_name) {
    if (!grant_list || !proc_name || proc_name[0] == '\0') {
        return false;
    }
    char name16[17];
    size_t nlen = 0u;
    while (nlen < 16u && proc_name[nlen] != '\0') {
        name16[nlen] = proc_name[nlen];
        ++nlen;
    }
    name16[nlen] = '\0';
    for (const char *at = grant_list; *at != '\0';) {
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
        at += len + ((at[len] == ',') ? 1u : 0u);
    }
    return false;
}

const char *tb376fc_iris_vpu_select_sandbox_grant_list(uint32_t e2e_probe_mode) {
    return (e2e_probe_mode != 0u)
        ? TB376FC_VPU_SANDBOX_GRANT_PROCESSES_VERIFY
        : TB376FC_VPU_SANDBOX_GRANT_PROCESSES;
}

}  // extern "C"
