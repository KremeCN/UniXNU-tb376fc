/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Platform-neutral VideoToolbox hardware decoder session engine backed by
 * Qualcomm Iris 3.3 VPU (`Tb376fcVpuIpcClient` + `Tb376fcVpuFmt`).
 *
 * Dual-mode C11 (-pedantic) / C++17 public header.
 */
#ifndef TB376FC_VPU_VT_CORE_H
#define TB376FC_VPU_VT_CORE_H

#include "Tb376fcVpuIpcClient.h"

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* CoreMedia / CoreVideo FourCC constants */
#define TB376FC_VT_CODEC_AVC1                   UINT32_C(0x61766331) /* 'avc1' */
#define TB376FC_VT_CODEC_HVC1                   UINT32_C(0x68766331) /* 'hvc1' */
#define TB376FC_VT_CODEC_HEV1                   UINT32_C(0x68657631) /* 'hev1' */
#define TB376FC_VT_PIXEL_FMT_420V               TB376FC_VPU_FOURCC_420V
#define TB376FC_VT_PIXEL_FMT_420F               TB376FC_VPU_FOURCC_420F

/* Input sample decode flags */
#define TB376FC_VT_DECODE_FLAG_KEYFRAME         (UINT32_C(1) << 0)
#define TB376FC_VT_DECODE_FLAG_EOS              (UINT32_C(1) << 1)
#define TB376FC_VT_DECODE_FLAG_FORCE_PARAM_SETS (UINT32_C(1) << 2)
#define TB376FC_VT_DECODE_FLAG_DO_NOT_OUTPUT    (UINT32_C(1) << 3)

/* Output emit info flags (matching VTDecodeInfoFlags bits) */
#define TB376FC_VT_EMIT_FLAG_FRAME_DROPPED      (UINT32_C(1) << 1)

/* Parameter-set Annex-B staging limit (covers VPS+SPS+PPS+SEI) */
#define TB376FC_VT_MAX_PARAM_SETS_BYTES         UINT32_C(65536)

typedef struct Tb376fcVtParamSetSlice {
    const uint8_t *data;
    size_t bytes;
} Tb376fcVtParamSetSlice;

typedef struct Tb376fcVtDecoderConfig {
    uint32_t codec_fourcc;
    uint32_t width;
    uint32_t height;
    uint32_t nal_length_size;     /* 1, 2, or 4 */
    uint32_t output_pixel_format; /* '420v', '420f', or 0 (default '420v') */
    uint32_t profile_flags;       /* 0 or TB376FC_VPU_SESS_FLAG_HEVC_MAIN10 */
    const Tb376fcVtParamSetSlice *param_sets;
    uint32_t param_set_count;
} Tb376fcVtDecoderConfig;

typedef struct Tb376fcVtPixelBufferView {
    void *handle;
    uint8_t *y_ptr;
    size_t y_bytes;
    uint32_t y_stride;
    uint8_t *uv_ptr;
    size_t uv_bytes;
    uint32_t uv_stride;
    uint32_t width;
    uint32_t height;
    uint32_t pixel_format;
} Tb376fcVtPixelBufferView;

typedef struct Tb376fcVtEmitOps {
    void *ctx;
    int (*configure_pixel_buffer_attrs)(
        void *ctx,
        uint32_t width,
        uint32_t height,
        uint32_t pixel_format,
        uint32_t stride_align);
    int (*acquire_pixel_buffer)(
        void *ctx,
        uint32_t width,
        uint32_t height,
        uint32_t pixel_format,
        Tb376fcVtPixelBufferView *out_view);
    int (*emit_pixel_buffer)(
        void *ctx,
        void *frame_refcon,
        void *pb_handle,
        uint64_t pts_ns,
        int32_t status,
        uint32_t info_flags);
    void (*release_pixel_buffer)(void *ctx, void *pb_handle);
} Tb376fcVtEmitOps;

typedef struct Tb376fcVtSampleInput {
    const uint8_t *sample_data;
    size_t sample_bytes;
    uint64_t pts_ns;
    void *frame_refcon;
    uint32_t decode_flags;
} Tb376fcVtSampleInput;

typedef struct Tb376fcVtStats {
    uint32_t frames_decoded;
    uint32_t frames_dropped;
    uint32_t psc_events;
    uint32_t map_remaps;
    uint32_t hw_errors;
    uint32_t format_errors;
    uint32_t current_width;
    uint32_t current_height;
} Tb376fcVtStats;

typedef struct Tb376fcVtDecoder {
    Tb376fcVpuIpcClient ipc;
    Tb376fcVtEmitOps emit_ops;
    bool active;
    bool sent_param_sets;
    uint32_t codec_fourcc;
    uint32_t vpu_codec;
    uint32_t width;
    uint32_t height;
    uint32_t nal_length_size;
    uint32_t output_pixel_format;
    uint32_t profile_flags;
    uint8_t *param_sets_buf;
    size_t param_sets_bytes;
    size_t param_sets_cap;
    uint8_t *staging_buf;
    size_t staging_cap;
    Tb376fcVtStats stats;
} Tb376fcVtDecoder;

uint32_t tb376fc_vt_codec_fourcc_to_vpu(uint32_t codec_fourcc);
void tb376fc_vt_decoder_init(
    Tb376fcVtDecoder *dec,
    const Tb376fcVpuIpcOps *ipc_ops,
    const Tb376fcVtEmitOps *emit_ops);
int tb376fc_vt_decoder_begin_session(
    Tb376fcVtDecoder *dec,
    const Tb376fcVtDecoderConfig *cfg);
int tb376fc_vt_decoder_update_param_sets(
    Tb376fcVtDecoder *dec,
    const Tb376fcVtParamSetSlice *param_sets,
    uint32_t count);
bool tb376fc_vt_decoder_can_accept_format_change(
    const Tb376fcVtDecoder *dec,
    uint32_t codec_fourcc,
    uint32_t width,
    uint32_t height,
    uint32_t nal_length_size);
int tb376fc_vt_decoder_decode_sample(
    Tb376fcVtDecoder *dec,
    const Tb376fcVtSampleInput *sample);
int tb376fc_vt_decoder_flush(Tb376fcVtDecoder *dec);
void tb376fc_vt_decoder_end_session(Tb376fcVtDecoder *dec);
void tb376fc_vt_decoder_get_stats(
    const Tb376fcVtDecoder *dec,
    Tb376fcVtStats *out_stats);

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_VPU_VT_CORE_H */
