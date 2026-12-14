// SPDX-License-Identifier: BSD-2-Clause-Patent
// Adreno 825 Metal2VK Compute ISP Engine with transparent ARM64 NEON/CPU fallback
// for Lenovo TB376FC (SM8735P, iPadOS 27.0.1 / 24A446) .
#ifndef TB376FC_CAMERA_METAL_ISP_H
#define TB376FC_CAMERA_METAL_ISP_H

#include "Tb376fcCameraIsp.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct Tb376fcMetalIspContext Tb376fcMetalIspContext;

// 128-byte uniform block passed at [[buffer(4)]] to `cs_raw10_to_nv12` (MTLB v2.8 AIR64).
// Matches `Tb376fcMetalIspUniforms` in `Tb376fcCameraIsp.metal` and `gen_camera_isp_metallib.py`.
typedef struct Tb376fcMetalIspUniforms {
    uint32_t raw_cfg[4];  // Quad: crop_qw*2, crop_qh*2, raw_stride, bayer; Fullres: raw_w, raw_h, raw_stride, bayer
    uint32_t out_cfg[4];  // out_w, out_h, y_stride_u32, uv_stride_u32
    uint32_t isp_cfg[4];  // black_level, scale_r_q12, scale_g_q12, scale_b_q12
    uint32_t flags[4];    // Quad: mirror_x, 0, crop_qx, crop_qy; Fullres: mirror_x, (crop_rh<<16)|crop_rw, crop_rx, crop_ry
    float    ccm_row0[4]; // Linear 3x3 CCM row 0 (xyz) + pad (matches MSL float3 16 B stride)
    float    ccm_row1[4]; // Linear 3x3 CCM row 1 (xyz) + pad
    float    ccm_row2[4]; // Linear 3x3 CCM row 2 (xyz) + pad
    uint32_t ccm_cfg[4];  // x=ccm_enable, y=flip_y, z=full_range (0='420v', 1='420f'), w=fullres_mode (0=quad, 1=2x2 fullres)
} Tb376fcMetalIspUniforms;

// Create Metal ISP context (loads precompiled MTLB v2.8 cs_raw10_to_nv12 onto Adreno 825
// if available and permitted; gracefully degrades to NEON/CPU fallback if Metal is unavailable).
// Pass prefer_metal=false to force NEON/CPU fallback explicitly.
Tb376fcMetalIspContext *tb376fc_metal_isp_create(bool prefer_metal);

// Release all Metal buffers, pipeline state, queue, and device.
void tb376fc_metal_isp_destroy(Tb376fcMetalIspContext *ctx);

// Returns true if Adreno 825 Metal compute pipeline is initialized and ready.
bool tb376fc_metal_isp_is_gpu_ready(const Tb376fcMetalIspContext *ctx);

// Human-readable device / backend description (e.g. "Metal(Adreno (TM) 825)" or "ARM64-NEON-CPU").
const char *tb376fc_metal_isp_backend_name(const Tb376fcMetalIspContext *ctx);

// Pure dispatch eligibility gates shared between Metal runtime and host unit tests:
//   - tb376fc_metal_isp_can_use_gpu: 4x2 aligned 2x2-quad MIPI RAW10 GPU fast-path (out <= raw/2)
//   - tb376fc_metal_isp_can_use_gpu_fullres: 4x2 aligned full-res 2x2-window MIPI RAW10 GPU
//     fast-path for 4K / high-res output (out > raw/2 && out <= raw, or explicit FULLRES_2X2)
bool tb376fc_metal_isp_can_use_gpu(const Tb376fcIspParams *params,
                                   size_t raw_buf_bytes,
                                   size_t y_plane_bytes,
                                   size_t uv_plane_bytes);

bool tb376fc_metal_isp_can_use_gpu_fullres(const Tb376fcIspParams *params,
                                           size_t raw_buf_bytes,
                                           size_t y_plane_bytes,
                                           size_t uv_plane_bytes);

// Consecutive GPU failure threshold before permanently falling back to NEON/CPU.
#define TB376FC_METAL_ISP_MAX_CONSEC_FAILURES 3u

// Check whether a caller buffer satisfies host vm_page_size alignment for newBufferWithBytesNoCopy:.
static inline bool tb376fc_metal_isp_nocopy_aligned(uintptr_t ptr_addr,
                                                    size_t buf_bytes,
                                                    size_t need_bytes,
                                                    size_t page_size) {
    if (page_size == 0u || (page_size & (page_size - 1u)) != 0u || need_bytes == 0u) {
        return false;
    }
    const size_t mask = page_size - 1u;
    return ((ptr_addr & (uintptr_t)mask) == 0u) &&
           ((buf_bytes & mask) == 0u) &&
           (buf_bytes >= need_bytes);
}

// Reset consecutive GPU failure streak on a completed command buffer.
static inline void tb376fc_metal_isp_note_gpu_success(uint32_t *gpu_failures) {
    if (gpu_failures) *gpu_failures = 0u;
}

// Record a GPU dispatch failure; returns true when consecutive failures reach the fallback
// threshold (caller should latch CPU fallback and release staging MTLBuffers).
static inline bool tb376fc_metal_isp_note_gpu_failure(uint32_t *gpu_failures, bool *gpu_ready) {
    if (!gpu_failures || !gpu_ready) return false;
    *gpu_failures += 1u;
    if (*gpu_failures >= TB376FC_METAL_ISP_MAX_CONSEC_FAILURES) {
        *gpu_ready = false;
        return true;
    }
    return false;
}

// Populate the 128-byte Metal uniform block from `params` (single source of truth
// shared between Metal runtime dispatch and host unit tests).
void tb376fc_metal_isp_fill_uniforms(const Tb376fcIspParams *params,
                                     Tb376fcMetalIspUniforms *out_uniforms);

// Map full-range BT.709 Y [0..255] ('420f') to video-range BT.709 Y [16..235] ('420v')
// so AE luma convergence on the GPU path matches the CPU/NEON reference path identically.
uint8_t tb376fc_isp_luma_full_to_video(uint8_t y_full);

// Compute fast 32x24 subsampled 3A statistics (gray-world AWB, video-range AE luma,
// and center-25% focus sharpness) on a GPU-produced NV12 Y plane ('420v' or '420f').
void tb376fc_metal_isp_compute_3a_stats(const Tb376fcIspParams *params,
                                        const uint8_t *raw_buf,
                                        const uint8_t *y_plane,
                                        Tb376fcIspStats *out_stats);

// Run RAW10 -> NV12 ('420v' video-range or '420f' full-range, BT.709) conversion.
// Uses Adreno 825 Metal compute shader when GPU is ready and geometry fits 4x2 aligned 2x2 quad
// MIPI RAW10 fast-path; otherwise falls back seamlessly to tb376fc_isp_raw10_to_nv12() (NEON/CPU).
// Always populates `out_stats` (gray-world AWB & center-weighted AE luma) when non-NULL.
int tb376fc_metal_isp_process(Tb376fcMetalIspContext *ctx,
                              const Tb376fcIspParams *params,
                              const uint8_t *raw_buf,
                              size_t raw_buf_bytes,
                              uint8_t *y_plane,
                              size_t y_plane_bytes,
                              uint8_t *uv_plane,
                              size_t uv_plane_bytes,
                              Tb376fcIspStats *out_stats,
                              bool *out_used_gpu);

#ifdef __cplusplus
}
#endif

#endif // TB376FC_CAMERA_METAL_ISP_H
