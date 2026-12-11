// SPDX-License-Identifier: BSD-2-Clause-Patent
// Adreno 825 Metal2VK Compute ISP Engine with transparent ARM64 NEON/CPU fallback
// for Lenovo TB376FC (SM8735P, iPadOS 27.0.1 / 24A446) .
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#include <dispatch/dispatch.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "Tb376fcCameraMetalIsp.h"
#include "Tb376fcCameraIspMetallibData.h"

namespace {

struct MetalIspUniforms {
    uint32_t raw_cfg[4];  // crop_qw*2, crop_qh*2, raw_stride, bayer_order
    uint32_t out_cfg[4];  // out_w, out_h, y_stride_u32, uv_stride_u32
    uint32_t isp_cfg[4];  // black_level, scale_r_q12, scale_g_q12, scale_b_q12
    uint32_t flags[4];    // mirror_x, raw_packing, crop_qx, crop_qy
    float    ccm_row0[4]; // Linear 3x3 CCM row 0 (xyz) + pad (matches MSL float3 16 B stride)
    float    ccm_row1[4]; // Linear 3x3 CCM row 1 (xyz) + pad
    float    ccm_row2[4]; // Linear 3x3 CCM row 2 (xyz) + pad
    uint32_t ccm_cfg[4];  // x=ccm_enable (0 or 1), y=flip_y (0 or 1), z/w=0
};

static_assert(sizeof(MetalIspUniforms) == 128u, "MetalIspUniforms must be 128 bytes");

static inline uint16_t read_mipi10_px(const uint8_t *raw_buf,
                                      uint32_t raw_stride,
                                      uint32_t rx,
                                      uint32_t ry,
                                      uint16_t bl) {
    const size_t base = static_cast<size_t>(ry) * raw_stride + static_cast<size_t>(rx >> 2u) * 5u;
    const uint32_t lane = rx & 3u;
    const uint16_t hi = raw_buf[base + lane];
    const uint16_t lsb = raw_buf[base + 4u];
    const uint16_t v = static_cast<uint16_t>((hi << 2u) | ((lsb >> (lane << 1u)) & 3u));
    return (v > bl) ? static_cast<uint16_t>(v - bl) : 0u;
}

// Fast 32x24 (768-pt) subsampled 3A statistics after GPU compute (< 60 us on CPU)
static void compute_gpu_path_3a_stats(const Tb376fcIspParams &p,
                                      const uint8_t *raw_buf,
                                      const uint8_t *y_plane,
                                      Tb376fcIspStats &stats) {
    std::memset(&stats, 0, sizeof(stats));
    const uint32_t bl = (p.black_level < 1000u) ? p.black_level : 0u;
    const uint32_t range = 1023u - bl;
    const uint32_t dig = (p.digital_gain_q8 > 0u) ? p.digital_gain_q8 : 256u;
    const uint64_t base_q12 = (1023ULL * 4096ULL + (range / 2ULL)) / range;
    const uint32_t neutral_q12 = static_cast<uint32_t>(std::min<uint64_t>((base_q12 * dig + 128ULL) >> 8, 65535ULL));

    const Tb376fcIspQuadCrop crop = tb376fc_isp_compute_quad_crop(
        p.raw_width, p.raw_height, p.out_width, p.out_height);
    const uint32_t grid_x = 32u;
    const uint32_t grid_y = 24u;

    for (uint32_t gy = 0u; gy < grid_y; ++gy) {
        const uint32_t oy = ((gy * 2u + 1u) * p.out_height) / (grid_y * 2u);
        const uint32_t eff_oy = p.flip_y ? (p.out_height - 1u - oy) : oy;
        const uint32_t qy = crop.qy + static_cast<uint32_t>((static_cast<uint64_t>(eff_oy) * crop.qh) / p.out_height);
        const uint32_t ry = qy << 1u;
        const bool cy = (oy >= (p.out_height >> 2u)) && (oy < (p.out_height - (p.out_height >> 2u)));

        for (uint32_t gx = 0u; gx < grid_x; ++gx) {
            const uint32_t ox = ((gx * 2u + 1u) * p.out_width) / (grid_x * 2u);
            const uint32_t eff_ox = p.mirror_x ? (p.out_width - 1u - ox) : ox;
            const uint32_t qx = crop.qx + static_cast<uint32_t>((static_cast<uint64_t>(eff_ox) * crop.qw) / p.out_width);
            const uint32_t rx = qx << 1u;

            const uint16_t px00 = read_mipi10_px(raw_buf, p.raw_stride, rx,      ry,      p.black_level);
            const uint16_t px10 = read_mipi10_px(raw_buf, p.raw_stride, rx + 1u, ry,      p.black_level);
            const uint16_t px01 = read_mipi10_px(raw_buf, p.raw_stride, rx,      ry + 1u, p.black_level);
            const uint16_t px11 = read_mipi10_px(raw_buf, p.raw_stride, rx + 1u, ry + 1u, p.black_level);

            uint16_t rl = px00, gl = static_cast<uint16_t>((px10 + px01 + 1u) >> 1u), blc = px11;
            if (p.bayer_order == TB376FC_BAYER_GRBG) {
                rl = px10; gl = static_cast<uint16_t>((px00 + px11 + 1u) >> 1u); blc = px01;
            } else if (p.bayer_order == TB376FC_BAYER_GBRG) {
                rl = px01; gl = static_cast<uint16_t>((px00 + px11 + 1u) >> 1u); blc = px10;
            } else if (p.bayer_order == TB376FC_BAYER_BGGR) {
                rl = px11; gl = static_cast<uint16_t>((px10 + px01 + 1u) >> 1u); blc = px00;
            }

            const uint32_t rn = std::min<uint32_t>((static_cast<uint32_t>(rl) * neutral_q12 + 2048u) >> 12u, 1023u);
            const uint32_t gn = std::min<uint32_t>((static_cast<uint32_t>(gl) * neutral_q12 + 2048u) >> 12u, 1023u);
            const uint32_t bn = std::min<uint32_t>((static_cast<uint32_t>(blc) * neutral_q12 + 2048u) >> 12u, 1023u);
            if (gn > 6u && (rn > 3u || bn > 3u) && rn < 900u && gn < 900u && bn < 900u) {
                stats.sum_r += rn;
                stats.sum_g += gn;
                stats.sum_b += bn;
                stats.awb_samples += 1u;
            }

            const uint8_t yv = y_plane[static_cast<size_t>(oy) * p.y_stride + ox];
            const bool cx = (ox >= (p.out_width >> 2u)) && (ox < (p.out_width - (p.out_width >> 2u)));
            if (cx && cy) {
                stats.sum_y_center += yv;
                stats.center_samples += 1u;
            } else {
                stats.sum_y_outer += yv;
                stats.outer_samples += 1u;
            }
        }
    }

    const uint64_t num = stats.sum_y_center * 3ULL + stats.sum_y_outer;
    const uint64_t den = static_cast<uint64_t>(stats.center_samples) * 3ULL +
                         static_cast<uint64_t>(stats.outer_samples);
    if (den > 0ULL) {
        const uint32_t m = static_cast<uint32_t>((num + den / 2ULL) / den);
        stats.mean_luma = static_cast<uint8_t>(std::clamp<uint32_t>(m, 16u, 235u));
    } else {
        stats.mean_luma = 16u;
    }
    tb376fc_isp_compute_focus_stats(y_plane, p.out_width, p.out_height, p.y_stride, &stats);
}

static size_t align4(size_t n) {
    return (n + 3u) & ~size_t(3u);
}

} // namespace

struct Tb376fcMetalIspContext {
    id<MTLDevice> device;
    id<MTLCommandQueue> queue;
    id<MTLComputePipelineState> pso;
    id<MTLBuffer> srgbLutBuf;
    id<MTLBuffer> rawStageBuf;
    id<MTLBuffer> yStageBuf;
    id<MTLBuffer> uvStageBuf;
    size_t rawStageCap;
    size_t yStageCap;
    size_t uvStageCap;
    bool gpuReady;
    uint32_t gpuFailures;
    char backendName[64];
};

extern "C" {

Tb376fcMetalIspContext *tb376fc_metal_isp_create(bool prefer_metal) {
    tb376fc_isp_init_tables();
    auto *ctx = new Tb376fcMetalIspContext();
    ctx->device = nil;
    ctx->queue = nil;
    ctx->pso = nil;
    ctx->srgbLutBuf = nil;
    ctx->rawStageBuf = nil;
    ctx->yStageBuf = nil;
    ctx->uvStageBuf = nil;
    ctx->rawStageCap = 0u;
    ctx->yStageCap = 0u;
    ctx->uvStageCap = 0u;
    ctx->gpuReady = false;
    ctx->gpuFailures = 0u;
    std::snprintf(ctx->backendName, sizeof(ctx->backendName), "ARM64-NEON-CPU");

    const char *envBackend = std::getenv("TB376FC_CAM_ISP_BACKEND");
    if (envBackend && (std::strcmp(envBackend, "cpu") == 0 || std::strcmp(envBackend, "neon") == 0)) {
        prefer_metal = false;
    }
    if (!prefer_metal) {
        return ctx;
    }

    @autoreleasepool {
        id<MTLDevice> dev = MTLCreateSystemDefaultDevice();
        if (!dev) {
            std::snprintf(ctx->backendName, sizeof(ctx->backendName), "ARM64-NEON-CPU(no_dev)");
            return ctx;
        }
        id<MTLCommandQueue> q = [dev newCommandQueue];
        if (!q) {
            std::snprintf(ctx->backendName, sizeof(ctx->backendName), "ARM64-NEON-CPU(no_q)");
            return ctx;
        }

        NSError *err = nil;
        dispatch_data_t libData = dispatch_data_create(
            kTb376fcCameraIspMetallib,
            kTb376fcCameraIspMetallibSize,
            dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0),
            DISPATCH_DATA_DESTRUCTOR_DEFAULT);
        id<MTLLibrary> lib = libData ? [dev newLibraryWithData:libData error:&err] : nil;
        id<MTLFunction> fn = lib ? [lib newFunctionWithName:@"cs_raw10_to_nv12"] : nil;
        id<MTLComputePipelineState> pso = fn ? [dev newComputePipelineStateWithFunction:fn error:&err] : nil;
        if (!pso) {
            std::snprintf(ctx->backendName, sizeof(ctx->backendName), "ARM64-NEON-CPU(%s)",
                          !lib ? "no_lib" : (!fn ? "no_fn" : "no_pso"));
            return ctx;
        }

        // Upload 1024-entry uint32_t sRGB LUT once
        uint32_t lut32[1024];
        const uint8_t *lut8 = tb376fc_isp_srgb_lut();
        for (uint32_t i = 0u; i < 1024u; ++i) {
            lut32[i] = lut8[i];
        }
        id<MTLBuffer> lutBuf = [dev newBufferWithBytes:lut32
                                                length:sizeof(lut32)
                                               options:MTLResourceStorageModeShared];
        if (!lutBuf) {
            return ctx;
        }

        ctx->device = dev;
        ctx->queue = q;
        ctx->pso = pso;
        ctx->srgbLutBuf = lutBuf;
        ctx->gpuReady = true;
        NSString *devName = dev.name ?: @"MetalGPU";
        std::snprintf(ctx->backendName, sizeof(ctx->backendName), "Metal(%s)", devName.UTF8String);
    }
    return ctx;
}

void tb376fc_metal_isp_destroy(Tb376fcMetalIspContext *ctx) {
    if (!ctx) return;
    @autoreleasepool {
        ctx->rawStageBuf = nil;
        ctx->yStageBuf = nil;
        ctx->uvStageBuf = nil;
        ctx->srgbLutBuf = nil;
        ctx->pso = nil;
        ctx->queue = nil;
        ctx->device = nil;
    }
    delete ctx;
}

bool tb376fc_metal_isp_is_gpu_ready(const Tb376fcMetalIspContext *ctx) {
    return ctx && ctx->gpuReady;
}

const char *tb376fc_metal_isp_backend_name(const Tb376fcMetalIspContext *ctx) {
    return ctx ? ctx->backendName : "ARM64-NEON-CPU";
}

int tb376fc_metal_isp_process(Tb376fcMetalIspContext *ctx,
                              const Tb376fcIspParams *params,
                              const uint8_t *raw_buf,
                              size_t raw_buf_bytes,
                              uint8_t *y_plane,
                              size_t y_plane_bytes,
                              uint8_t *uv_plane,
                              size_t uv_plane_bytes,
                              Tb376fcIspStats *out_stats,
                              bool *out_used_gpu) {
    if (out_used_gpu) *out_used_gpu = false;
    if (!params || !raw_buf || !y_plane || !uv_plane) return -1;

    const Tb376fcIspParams &p = *params;
    const bool wants_quad = (p.demosaic_mode == TB376FC_DEMOSAIC_QUAD_2X2) ||
        (p.demosaic_mode == TB376FC_DEMOSAIC_AUTO &&
         p.out_width <= (p.raw_width / 2u) && p.out_height <= (p.raw_height / 2u));

    const size_t min_raw_row = (static_cast<size_t>(p.raw_width) / 4u) * 5u;
    const bool can_use_gpu = ctx && ctx->gpuReady && wants_quad && !p.full_range &&
        (p.raw_packing == TB376FC_ISP_RAW_MIPI10) &&
        (p.raw_width >= 4u) && (p.raw_height >= 4u) &&
        ((p.raw_width & 3u) == 0u) && ((p.raw_height & 1u) == 0u) &&
        (p.out_width >= 4u) && (p.out_height >= 2u) &&
        ((p.out_width & 3u) == 0u) && ((p.out_height & 1u) == 0u) &&
        (p.raw_stride >= min_raw_row) &&
        (p.y_stride >= p.out_width) && (p.uv_stride >= p.out_width) &&
        ((p.y_stride & 3u) == 0u) && ((p.uv_stride & 3u) == 0u) &&
        (static_cast<size_t>(p.raw_stride) * p.raw_height <= raw_buf_bytes) &&
        (static_cast<size_t>(p.y_stride) * p.out_height <= y_plane_bytes) &&
        (static_cast<size_t>(p.uv_stride) * (p.out_height / 2u) <= uv_plane_bytes);

    if (can_use_gpu) {
        @autoreleasepool {
            const size_t rawNeed = align4(static_cast<size_t>(p.raw_stride) * p.raw_height);
            const size_t yNeed = align4(static_cast<size_t>(p.y_stride) * p.out_height);
            const size_t uvNeed = align4(static_cast<size_t>(p.uv_stride) * (p.out_height / 2u));

            // Ensure reusable shared staging buffers (fallback when caller memory isn't 4 KiB aligned)
            auto ensureBuf = [&](id<MTLBuffer> __strong &buf, size_t &cap, size_t need) -> bool {
                if (buf && cap >= need) return true;
                buf = [ctx->device newBufferWithLength:need options:MTLResourceStorageModeShared];
                cap = buf ? need : 0u;
                return buf != nil;
            };

            // Try zero-copy import on 4 KiB-aligned kernel ring buffer; otherwise stage into reusable buffer
            const bool rawNoCopyOk = (((reinterpret_cast<uintptr_t>(raw_buf) & 4095u) == 0u) &&
                                      ((raw_buf_bytes & 4095u) == 0u) && (raw_buf_bytes >= rawNeed));
            id<MTLBuffer> rawBuf = nil;
            if (rawNoCopyOk) {
                rawBuf = [ctx->device newBufferWithBytesNoCopy:const_cast<uint8_t *>(raw_buf)
                                                        length:raw_buf_bytes
                                                       options:MTLResourceStorageModeShared
                                                   deallocator:nil];
            }
            if (!rawBuf) {
                if (ensureBuf(ctx->rawStageBuf, ctx->rawStageCap, rawNeed)) {
                    std::memcpy(ctx->rawStageBuf.contents, raw_buf, static_cast<size_t>(p.raw_stride) * p.raw_height);
                    rawBuf = ctx->rawStageBuf;
                }
            }

            if (rawBuf && ensureBuf(ctx->yStageBuf, ctx->yStageCap, yNeed) &&
                ensureBuf(ctx->uvStageBuf, ctx->uvStageCap, uvNeed)) {

                const uint32_t bl = (p.black_level < 1000u) ? p.black_level : 0u;
                const uint32_t range = 1023u - bl;
                const uint32_t dig = (p.digital_gain_q8 > 0u) ? p.digital_gain_q8 : 256u;
                const uint32_t awb_r = (p.awb_gain_r_q8 > 0u) ? p.awb_gain_r_q8 : 256u;
                const uint32_t awb_g = (p.awb_gain_g_q8 > 0u) ? p.awb_gain_g_q8 : 256u;
                const uint32_t awb_b = (p.awb_gain_b_q8 > 0u) ? p.awb_gain_b_q8 : 256u;
                const uint64_t base_q12 = (1023ULL * 4096ULL + (range / 2ULL)) / range;
                const uint64_t neutral_q12 = (base_q12 * dig + 128ULL) >> 8;

                const Tb376fcIspQuadCrop crop = tb376fc_isp_compute_quad_crop(
                    p.raw_width, p.raw_height, p.out_width, p.out_height);

                MetalIspUniforms u{};
                u.raw_cfg[0] = crop.qw << 1u;
                u.raw_cfg[1] = crop.qh << 1u;
                u.raw_cfg[2] = p.raw_stride;
                u.raw_cfg[3] = static_cast<uint32_t>(p.bayer_order);
                u.out_cfg[0] = p.out_width;
                u.out_cfg[1] = p.out_height;
                u.out_cfg[2] = p.y_stride >> 2u;
                u.out_cfg[3] = p.uv_stride >> 2u;
                u.isp_cfg[0] = bl;
                u.isp_cfg[1] = static_cast<uint32_t>(std::min<uint64_t>((neutral_q12 * awb_r + 128ULL) >> 8, 262143ULL));
                u.isp_cfg[2] = static_cast<uint32_t>(std::min<uint64_t>((neutral_q12 * awb_g + 128ULL) >> 8, 262143ULL));
                u.isp_cfg[3] = static_cast<uint32_t>(std::min<uint64_t>((neutral_q12 * awb_b + 128ULL) >> 8, 262143ULL));
                u.flags[0]   = p.mirror_x ? 1u : 0u;
                u.flags[1]   = 0u;
                u.flags[2]   = crop.qx;
                u.flags[3]   = crop.qy;
                static constexpr float kInv1024 = 1.0f / 1024.0f;
                if (p.ccm_enable) {
                    u.ccm_row0[0] = static_cast<float>(p.ccm_q10[0]) * kInv1024;
                    u.ccm_row0[1] = static_cast<float>(p.ccm_q10[1]) * kInv1024;
                    u.ccm_row0[2] = static_cast<float>(p.ccm_q10[2]) * kInv1024;
                    u.ccm_row1[0] = static_cast<float>(p.ccm_q10[3]) * kInv1024;
                    u.ccm_row1[1] = static_cast<float>(p.ccm_q10[4]) * kInv1024;
                    u.ccm_row1[2] = static_cast<float>(p.ccm_q10[5]) * kInv1024;
                    u.ccm_row2[0] = static_cast<float>(p.ccm_q10[6]) * kInv1024;
                    u.ccm_row2[1] = static_cast<float>(p.ccm_q10[7]) * kInv1024;
                    u.ccm_row2[2] = static_cast<float>(p.ccm_q10[8]) * kInv1024;
                    u.ccm_cfg[0]  = 1u;
                } else {
                    u.ccm_row0[0] = 1.0f;
                    u.ccm_row1[1] = 1.0f;
                    u.ccm_row2[2] = 1.0f;
                    u.ccm_cfg[0]  = 0u;
                }
                u.ccm_cfg[1] = p.flip_y ? 1u : 0u;

                id<MTLCommandBuffer> cb = [ctx->queue commandBuffer];
                id<MTLComputeCommandEncoder> ce = cb ? [cb computeCommandEncoder] : nil;
                if (ce) {
                    [ce setComputePipelineState:ctx->pso];
                    [ce setBuffer:rawBuf offset:0 atIndex:0];
                    [ce setBuffer:ctx->yStageBuf offset:0 atIndex:1];
                    [ce setBuffer:ctx->uvStageBuf offset:0 atIndex:2];
                    [ce setBuffer:ctx->srgbLutBuf offset:0 atIndex:3];
                    [ce setBytes:&u length:sizeof(u) atIndex:4];

                    const NSUInteger tilesX = p.out_width >> 2u;
                    const NSUInteger tilesY = p.out_height >> 1u;
                    const NSUInteger tgW = 8u;
                    const NSUInteger tgH = 8u;
                    [ce dispatchThreadgroups:MTLSizeMake((tilesX + tgW - 1u) / tgW, (tilesY + tgH - 1u) / tgH, 1u)
                       threadsPerThreadgroup:MTLSizeMake(tgW, tgH, 1u)];
                    [ce endEncoding];
                    [cb commit];
                    [cb waitUntilCompleted];

                    if (cb.status == MTLCommandBufferStatusCompleted) {
                        std::memcpy(y_plane, ctx->yStageBuf.contents, static_cast<size_t>(p.y_stride) * p.out_height);
                        std::memcpy(uv_plane, ctx->uvStageBuf.contents, static_cast<size_t>(p.uv_stride) * (p.out_height / 2u));
                        if (out_stats) {
                            compute_gpu_path_3a_stats(p, raw_buf, y_plane, *out_stats);
                        }
                        if (out_used_gpu) *out_used_gpu = true;
                        return 0;
                    }
                }
            }

            // If Metal failed repeatedly, latch fallback to NEON/CPU so streaming stays 30 fps
            ctx->gpuFailures += 1u;
            if (ctx->gpuFailures >= 3u) {
                ctx->gpuReady = false;
                std::snprintf(ctx->backendName, sizeof(ctx->backendName), "ARM64-NEON-CPU(fallback)");
            }
        }
    }

    return tb376fc_isp_raw10_to_nv12(
        params, raw_buf, raw_buf_bytes,
        y_plane, y_plane_bytes, uv_plane, uv_plane_bytes,
        out_stats);
}

} // extern "C"
