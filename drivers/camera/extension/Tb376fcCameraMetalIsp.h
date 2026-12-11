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

// Create Metal ISP context (loads precompiled MTLB v2.8 cs_raw10_to_nv12 onto Adreno 825
// if available and permitted; gracefully degrades to NEON/CPU fallback if Metal is unavailable).
// Pass prefer_metal=false to force NEON/CPU fallback explicitly.
Tb376fcMetalIspContext *tb376fc_metal_isp_create(bool prefer_metal);

// Release all Metal buffers, pipeline state, queue, and device.
void tb376fc_metal_isp_destroy(Tb376fcMetalIspContext *ctx);

// Returns true if Adreno 825 Metal compute pipeline is initialized and ready.
bool tb376fc_metal_isp_is_gpu_ready(const Tb376fcMetalIspContext *ctx);

// Human-readable device / backend description (e.g. "Adreno825-Metal2VK" or "ARM64-NEON-CPU").
const char *tb376fc_metal_isp_backend_name(const Tb376fcMetalIspContext *ctx);

// Run RAW10 -> NV12 ('420v') conversion.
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
