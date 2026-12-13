/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Platform-neutral VideoToolbox hardware decoder session engine backed by
 * Qualcomm Iris 3.3 VPU.
 */
#include "Tb376fcVpuVtCore.h"

#include <errno.h>
#include <stdlib.h>
#include <string.h>

namespace {

static bool emit_ops_valid(const Tb376fcVtEmitOps *ops) {
    return ops != nullptr &&
           ops->configure_pixel_buffer_attrs != nullptr &&
           ops->acquire_pixel_buffer != nullptr &&
           ops->emit_pixel_buffer != nullptr &&
           ops->release_pixel_buffer != nullptr;
}

static bool sample_contains_idr_nal(
    uint32_t vpu_codec,
    const uint8_t *sample,
    size_t sample_bytes,
    uint32_t length_size) {
    if (!sample || sample_bytes == 0u ||
        (length_size != 1u && length_size != 2u && length_size != 4u)) {
        return false;
    }
    size_t off = 0u;
    while (off < sample_bytes) {
        if ((sample_bytes - off) < static_cast<size_t>(length_size)) {
            return false;
        }
        uint32_t nalLen = 0u;
        for (uint32_t b = 0u; b < length_size; ++b) {
            nalLen = (nalLen << 8) | static_cast<uint32_t>(sample[off + b]);
        }
        off += static_cast<size_t>(length_size);
        if (nalLen == 0u || static_cast<size_t>(nalLen) > (sample_bytes - off)) {
            return false;
        }
        const uint8_t hdr = sample[off];
        if (vpu_codec == TB376FC_VPU_CODEC_H264) {
            if ((hdr & 0x1fu) == 5u) return true;
        } else if (vpu_codec == TB376FC_VPU_CODEC_HEVC) {
            const uint8_t nt = (hdr >> 1) & 0x3fu;
            if (nt == 19u || nt == 20u || nt == 21u) return true;
        }
        off += static_cast<size_t>(nalLen);
    }
    return false;
}

static int ensure_staging_capacity(Tb376fcVtDecoder *dec, size_t need_bytes) {
    if (!dec || need_bytes == 0u || need_bytes > TB376FC_VPU_MAX_NAL_BYTES) {
        return -EINVAL;
    }
    if (dec->staging_buf != nullptr && dec->staging_cap >= need_bytes) {
        return 0;
    }
    size_t target = (need_bytes + 65535u) & ~static_cast<size_t>(65535u);
    if (target < 65536u) target = 65536u;
    if (target > TB376FC_VPU_MAX_NAL_BYTES) target = TB376FC_VPU_MAX_NAL_BYTES;
    uint8_t *buf = static_cast<uint8_t *>(malloc(target));
    if (!buf) {
        return -ENOMEM;
    }
    free(dec->staging_buf);
    dec->staging_buf = buf;
    dec->staging_cap = target;
    return 0;
}

static int estimate_annexb_upper_bound(
    size_t param_sets_bytes,
    const uint8_t *sample,
    size_t sample_bytes,
    uint32_t length_size,
    size_t *out_need) {
    if (!sample || sample_bytes == 0u || !out_need ||
        (length_size != 1u && length_size != 2u && length_size != 4u)) {
        return -EINVAL;
    }
    size_t need = param_sets_bytes;
    size_t off = 0u;
    uint32_t nalCount = 0u;
    while (off < sample_bytes) {
        if ((sample_bytes - off) < static_cast<size_t>(length_size)) {
            return -EBADMSG;
        }
        uint32_t nalLen = 0u;
        for (uint32_t b = 0u; b < length_size; ++b) {
            nalLen = (nalLen << 8) | static_cast<uint32_t>(sample[off + b]);
        }
        off += static_cast<size_t>(length_size);
        if (nalLen == 0u || static_cast<size_t>(nalLen) > (sample_bytes - off)) {
            return -EBADMSG;
        }
        if (need > TB376FC_VPU_MAX_NAL_BYTES ||
            (TB376FC_VPU_MAX_NAL_BYTES - need) < (4u + static_cast<size_t>(nalLen))) {
            return -EMSGSIZE;
        }
        need += 4u + static_cast<size_t>(nalLen);
        off += static_cast<size_t>(nalLen);
        nalCount += 1u;
    }
    if (nalCount == 0u) {
        return -EBADMSG;
    }
    *out_need = need;
    return 0;
}

}  // namespace

extern "C" {

uint32_t tb376fc_vt_codec_fourcc_to_vpu(uint32_t codec_fourcc) {
    switch (codec_fourcc) {
        case TB376FC_VT_CODEC_AVC1:
            return TB376FC_VPU_CODEC_H264;
        case TB376FC_VT_CODEC_HVC1:
        case TB376FC_VT_CODEC_HEV1:
            return TB376FC_VPU_CODEC_HEVC;
        default:
            return TB376FC_VPU_CODEC_NONE;
    }
}

void tb376fc_vt_decoder_init(
    Tb376fcVtDecoder *dec,
    const Tb376fcVpuIpcOps *ipc_ops,
    const Tb376fcVtEmitOps *emit_ops) {
    if (!dec) return;
    memset(dec, 0, sizeof(*dec));
    tb376fc_vpu_ipc_init(&dec->ipc, ipc_ops);
    if (emit_ops != nullptr) {
        dec->emit_ops = *emit_ops;
    }
}

int tb376fc_vt_decoder_update_param_sets(
    Tb376fcVtDecoder *dec,
    const Tb376fcVtParamSetSlice *param_sets,
    uint32_t count) {
    if (!dec) return -EINVAL;
    if (count == 0u) {
        dec->param_sets_bytes = 0u;
        dec->sent_param_sets = false;
        return 0;
    }
    if (!param_sets) return -EINVAL;

    size_t totalNeed = 0u;
    for (uint32_t i = 0u; i < count; ++i) {
        if (!param_sets[i].data || param_sets[i].bytes == 0u) {
            return -EINVAL;
        }
        if (param_sets[i].bytes > TB376FC_VT_MAX_PARAM_SETS_BYTES ||
            totalNeed > (TB376FC_VT_MAX_PARAM_SETS_BYTES - 4u - param_sets[i].bytes)) {
            return -EMSGSIZE;
        }
        totalNeed += 4u + param_sets[i].bytes;
    }

    if (dec->param_sets_buf == nullptr || dec->param_sets_cap < totalNeed) {
        uint8_t *buf = static_cast<uint8_t *>(malloc(totalNeed));
        if (!buf) {
            return -ENOMEM;
        }
        free(dec->param_sets_buf);
        dec->param_sets_buf = buf;
        dec->param_sets_cap = totalNeed;
    }

    size_t pos = 0u;
    for (uint32_t i = 0u; i < count; ++i) {
        const int arc = tb376fc_iris_vpu_append_annexb_nal(
            param_sets[i].data, param_sets[i].bytes, dec->param_sets_buf, dec->param_sets_cap, &pos);
        if (arc != TB376FC_VPU_OK) {
            dec->param_sets_bytes = 0u;
            return -EINVAL;
        }
    }
    dec->param_sets_bytes = pos;
    dec->sent_param_sets = false;
    return 0;
}

int tb376fc_vt_decoder_begin_session(
    Tb376fcVtDecoder *dec,
    const Tb376fcVtDecoderConfig *cfg) {
    if (!dec || !cfg || !emit_ops_valid(&dec->emit_ops)) {
        return -EINVAL;
    }
    if (dec->active) {
        return -EBUSY;
    }
    const uint32_t vpuCodec = tb376fc_vt_codec_fourcc_to_vpu(cfg->codec_fourcc);
    if (vpuCodec == TB376FC_VPU_CODEC_NONE) {
        return -ENOTSUP;
    }
    if (cfg->width < TB376FC_VPU_MIN_DIM || cfg->height < TB376FC_VPU_MIN_DIM ||
        cfg->width > TB376FC_VPU_MAX_DIM || cfg->height > TB376FC_VPU_MAX_DIM ||
        (cfg->width & 1u) != 0u || (cfg->height & 1u) != 0u) {
        return -EINVAL;
    }
    if (cfg->nal_length_size != 1u && cfg->nal_length_size != 2u && cfg->nal_length_size != 4u) {
        return -EINVAL;
    }
    const uint32_t pixFmt = (cfg->output_pixel_format == 0u)
        ? TB376FC_VT_PIXEL_FMT_420V
        : cfg->output_pixel_format;
    if (pixFmt != TB376FC_VT_PIXEL_FMT_420V && pixFmt != TB376FC_VT_PIXEL_FMT_420F) {
        return -ENOTSUP;
    }

    int rc = tb376fc_vt_decoder_update_param_sets(dec, cfg->param_sets, cfg->param_set_count);
    if (rc != 0) {
        return rc;
    }

    rc = tb376fc_vpu_ipc_open(&dec->ipc);
    if (rc != 0) {
        return rc;
    }

    Tb376fcVpuCapsStatus caps;
    rc = tb376fc_vpu_ipc_get_caps(&dec->ipc, &caps);
    if (rc != 0) {
        tb376fc_vpu_ipc_close(&dec->ipc);
        return rc;
    }
    const uint32_t requiredCaps =
        TB376FC_VPU_CAPS_FMT_NV12_LINEAR |
        TB376FC_VPU_CAPS_MAPPED_OUTPUT |
        TB376FC_VPU_CAPS_OOB_INPUT |
        ((vpuCodec == TB376FC_VPU_CODEC_H264) ? TB376FC_VPU_CAPS_CODEC_H264 : TB376FC_VPU_CAPS_CODEC_HEVC);
    if ((caps.caps_mask & requiredCaps) != requiredCaps) {
        tb376fc_vpu_ipc_close(&dec->ipc);
        return -ENOTSUP;
    }
    if (caps.fw_booted == 0u) {
        rc = tb376fc_vpu_ipc_boot_firmware(&dec->ipc);
        if (rc != 0) {
            tb376fc_vpu_ipc_close(&dec->ipc);
            return rc;
        }
    }

    Tb376fcVpuSessionConfig scfg;
    memset(&scfg, 0, sizeof(scfg));
    scfg.codec = vpuCodec;
    scfg.width = cfg->width;
    scfg.height = cfg->height;
    scfg.color_format = TB376FC_VPU_COLOR_NV12_LINEAR;
    scfg.work_mode = TB376FC_VPU_WORK_MODE_2STAGE;
    scfg.reserved = cfg->profile_flags;

    Tb376fcVpuSessionInfo sinfo;
    rc = tb376fc_vpu_ipc_create_session(&dec->ipc, &scfg, &sinfo);
    if (rc != 0) {
        tb376fc_vpu_ipc_close(&dec->ipc);
        return rc;
    }

    rc = dec->emit_ops.configure_pixel_buffer_attrs(
        dec->emit_ops.ctx, sinfo.width, sinfo.height, pixFmt, TB376FC_VPU_NV12_STRIDE_ALIGN);
    if (rc != 0) {
        tb376fc_vpu_ipc_close(&dec->ipc);
        return rc;
    }

    dec->active = true;
    dec->sent_param_sets = false;
    dec->codec_fourcc = cfg->codec_fourcc;
    dec->vpu_codec = vpuCodec;
    dec->width = sinfo.width;
    dec->height = sinfo.height;
    dec->nal_length_size = cfg->nal_length_size;
    dec->output_pixel_format = pixFmt;
    dec->profile_flags = cfg->profile_flags;
    memset(&dec->stats, 0, sizeof(dec->stats));
    dec->stats.current_width = sinfo.width;
    dec->stats.current_height = sinfo.height;
    return 0;
}

bool tb376fc_vt_decoder_can_accept_format_change(
    const Tb376fcVtDecoder *dec,
    uint32_t codec_fourcc,
    uint32_t width,
    uint32_t height,
    uint32_t nal_length_size) {
    if (!dec || !dec->active) return false;
    if (tb376fc_vt_codec_fourcc_to_vpu(codec_fourcc) != dec->vpu_codec) return false;
    if (width < TB376FC_VPU_MIN_DIM || height < TB376FC_VPU_MIN_DIM ||
        width > TB376FC_VPU_MAX_DIM || height > TB376FC_VPU_MAX_DIM ||
        (width & 1u) != 0u || (height & 1u) != 0u) {
        return false;
    }
    return (nal_length_size == 1u || nal_length_size == 2u || nal_length_size == 4u);
}

int tb376fc_vt_decoder_decode_sample(
    Tb376fcVtDecoder *dec,
    const Tb376fcVtSampleInput *sample) {
    if (!dec || !sample || !dec->active || !emit_ops_valid(&dec->emit_ops)) {
        return -EINVAL;
    }
    if (!sample->sample_data || sample->sample_bytes == 0u) {
        dec->stats.format_errors += 1u;
        return -EINVAL;
    }

    const bool sampleIsIdr = sample_contains_idr_nal(
        dec->vpu_codec, sample->sample_data, sample->sample_bytes, dec->nal_length_size);
    const bool prependPs =
        dec->param_sets_bytes > 0u &&
        (!dec->sent_param_sets ||
         sampleIsIdr ||
         (sample->decode_flags &
          (TB376FC_VT_DECODE_FLAG_KEYFRAME | TB376FC_VT_DECODE_FLAG_FORCE_PARAM_SETS)) != 0u);
    const uint8_t *psPtr = prependPs ? dec->param_sets_buf : nullptr;
    const size_t psLen = prependPs ? dec->param_sets_bytes : 0u;

    size_t needBytes = 0u;
    int rc = estimate_annexb_upper_bound(
        psLen, sample->sample_data, sample->sample_bytes, dec->nal_length_size, &needBytes);
    if (rc != 0) {
        dec->stats.format_errors += 1u;
        return rc;
    }
    rc = ensure_staging_capacity(dec, needBytes);
    if (rc != 0) {
        return rc;
    }

    size_t annexbBytes = 0u;
    bool hasIdr = false;
    uint32_t nalCount = 0u;
    const int cvtRc = tb376fc_iris_vpu_avcc_to_annexb(
        dec->vpu_codec, psPtr, psLen,
        sample->sample_data, sample->sample_bytes, dec->nal_length_size,
        dec->staging_buf, dec->staging_cap, &annexbBytes, &hasIdr, &nalCount);
    if (cvtRc != TB376FC_VPU_OK || annexbBytes == 0u) {
        dec->stats.format_errors += 1u;
        return -EBADMSG;
    }

    uint32_t hfiFlags = 0u;
    if (hasIdr || (sample->decode_flags & TB376FC_VT_DECODE_FLAG_KEYFRAME) != 0u) {
        hfiFlags |= TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME;
    }
    if ((sample->decode_flags & TB376FC_VT_DECODE_FLAG_EOS) != 0u) {
        hfiFlags |= TB376FC_VPU_HFI_BUF_FLAG_EOS;
    }

    const uint32_t remapsBefore = dec->ipc.remap_count;
    Tb376fcVpuDecodeResult res;
    Tb376fcVpuOutputInfo outInfo;
    memset(&res, 0, sizeof(res));
    memset(&outInfo, 0, sizeof(outInfo));
    rc = tb376fc_vpu_ipc_decode_frame(
        &dec->ipc, dec->staging_buf, annexbBytes, sample->pts_ns, hfiFlags, &res, &outInfo);
    if (rc != 0) {
        dec->stats.hw_errors += 1u;
        (void)dec->emit_ops.emit_pixel_buffer(
            dec->emit_ops.ctx, sample->frame_refcon, nullptr, sample->pts_ns, rc, 0u);
        return rc;
    }

    if (prependPs) {
        dec->sent_param_sets = true;
    }
    if (dec->ipc.remap_count > remapsBefore) {
        dec->stats.map_remaps += (dec->ipc.remap_count - remapsBefore);
    }

    const uint32_t frameW = (outInfo.width != 0u) ? outInfo.width : dec->width;
    const uint32_t frameH = (outInfo.height != 0u) ? outInfo.height : dec->height;
    if (outInfo.psc_changed != 0u || frameW != dec->width || frameH != dec->height) {
        dec->width = frameW;
        dec->height = frameH;
        dec->stats.current_width = frameW;
        dec->stats.current_height = frameH;
        dec->stats.psc_events += 1u;
        (void)dec->emit_ops.configure_pixel_buffer_attrs(
            dec->emit_ops.ctx, frameW, frameH, dec->output_pixel_format, TB376FC_VPU_NV12_STRIDE_ALIGN);
    }

    if ((sample->decode_flags & TB376FC_VT_DECODE_FLAG_DO_NOT_OUTPUT) != 0u) {
        dec->stats.frames_dropped += 1u;
        return dec->emit_ops.emit_pixel_buffer(
            dec->emit_ops.ctx, sample->frame_refcon, nullptr,
            outInfo.pts_ns, 0, TB376FC_VT_EMIT_FLAG_FRAME_DROPPED);
    }

    if (!dec->ipc.mapped_va || dec->ipc.mapped_bytes == 0u) {
        dec->stats.hw_errors += 1u;
        return -EIO;
    }

    Tb376fcVtPixelBufferView pb;
    memset(&pb, 0, sizeof(pb));
    rc = dec->emit_ops.acquire_pixel_buffer(
        dec->emit_ops.ctx, frameW, frameH, dec->output_pixel_format, &pb);
    if (rc != 0 || pb.handle == nullptr) {
        if (pb.handle != nullptr) {
            dec->emit_ops.release_pixel_buffer(dec->emit_ops.ctx, pb.handle);
        }
        return (rc != 0) ? rc : -ENOMEM;
    }

    const int copyRc = tb376fc_iris_vpu_copy_nv12_to_420v_planes(
        static_cast<const uint8_t *>(dec->ipc.mapped_va),
        dec->ipc.mapped_bytes,
        outInfo.y_offset,
        outInfo.y_stride,
        outInfo.uv_offset,
        outInfo.uv_stride,
        frameW,
        frameH,
        pb.y_ptr,
        pb.y_bytes,
        pb.y_stride,
        pb.uv_ptr,
        pb.uv_bytes,
        pb.uv_stride);
    if (copyRc != TB376FC_VPU_OK) {
        dec->emit_ops.release_pixel_buffer(dec->emit_ops.ctx, pb.handle);
        dec->stats.hw_errors += 1u;
        return -ERANGE;
    }

    rc = dec->emit_ops.emit_pixel_buffer(
        dec->emit_ops.ctx, sample->frame_refcon, pb.handle, outInfo.pts_ns, 0, 0u);
    if (rc != 0) {
        return rc;
    }
    dec->stats.frames_decoded += 1u;
    return 0;
}

int tb376fc_vt_decoder_flush(Tb376fcVtDecoder *dec) {
    if (!dec || !dec->active) return -EINVAL;
    /* Re-send SPS/PPS/VPS on the next access unit after a seek/flush boundary. */
    dec->sent_param_sets = false;
    return 0;
}

void tb376fc_vt_decoder_end_session(Tb376fcVtDecoder *dec) {
    if (!dec) return;
    tb376fc_vpu_ipc_close(&dec->ipc);
    free(dec->param_sets_buf);
    free(dec->staging_buf);
    dec->param_sets_buf = nullptr;
    dec->param_sets_bytes = 0u;
    dec->param_sets_cap = 0u;
    dec->staging_buf = nullptr;
    dec->staging_cap = 0u;
    dec->active = false;
    dec->sent_param_sets = false;
}

void tb376fc_vt_decoder_get_stats(
    const Tb376fcVtDecoder *dec,
    Tb376fcVtStats *out_stats) {
    if (!dec || !out_stats) return;
    *out_stats = dec->stats;
}

}  // extern "C"
