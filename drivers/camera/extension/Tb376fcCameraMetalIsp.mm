// SPDX-License-Identifier: BSD-2-Clause-Patent
// Adreno 825 Metal2VK Compute ISP Engine with transparent ARM64 NEON/CPU fallback
// for Lenovo TB376FC (SM8735P, iPadOS 27.0.1 / 24A446) .
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#include <dispatch/dispatch.h>
#include <unistd.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "Tb376fcCameraMetalIsp.h"
#include "Tb376fcCameraIspMetallibData.h"

namespace {

static_assert(sizeof(Tb376fcMetalIspUniforms) == 128u, "Tb376fcMetalIspUniforms must be 128 bytes");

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
    const bool can_use_gpu = ctx && ctx->gpuReady &&
        (tb376fc_metal_isp_can_use_gpu(params, raw_buf_bytes, y_plane_bytes, uv_plane_bytes) ||
         tb376fc_metal_isp_can_use_gpu_fullres(params, raw_buf_bytes, y_plane_bytes, uv_plane_bytes));

    if (can_use_gpu) {
        @autoreleasepool {
            const size_t rawNeed = align4(static_cast<size_t>(p.raw_stride) * p.raw_height);
            const size_t yNeed = align4(static_cast<size_t>(p.y_stride) * p.out_height);
            const size_t uvNeed = align4(static_cast<size_t>(p.uv_stride) * (p.out_height / 2u));

            // Ensure reusable shared staging buffers (reclaim oversized >2x buffers when stepping
            // down from 4K to 1080p so UVCAssistant stays well within its Jetsam footprint).
            auto ensureBuf = [&](id<MTLBuffer> __strong &buf, size_t &cap, size_t need) -> bool {
                if (buf && cap >= need && cap <= (need * 2u + 65536u)) return true;
                buf = nil;
                cap = 0u;
                buf = [ctx->device newBufferWithLength:need options:MTLResourceStorageModeShared];
                cap = buf ? need : 0u;
                return buf != nil;
            };

            // Try zero-copy import when caller memory satisfies vm_page_size (16 KiB on arm64e);
            // otherwise stage into reusable shared buffer.
            const int pg = getpagesize();
            const size_t pageSize = (pg > 0) ? static_cast<size_t>(pg) : 16384u;
            const bool rawNoCopyOk = tb376fc_metal_isp_nocopy_aligned(
                reinterpret_cast<uintptr_t>(raw_buf), raw_buf_bytes, rawNeed, pageSize);
            id<MTLBuffer> rawBuf = nil;
            if (rawNoCopyOk) {
                rawBuf = [ctx->device newBufferWithBytesNoCopy:const_cast<uint8_t *>(raw_buf)
                                                        length:raw_buf_bytes
                                                       options:MTLResourceStorageModeShared
                                                   deallocator:nil];
            }
            if (!rawBuf) {
                if (ensureBuf(ctx->rawStageBuf, ctx->rawStageCap, rawNeed)) {
                    tb376fc_isp_copy_raw_parallel(
                        static_cast<uint8_t *>(ctx->rawStageBuf.contents),
                        raw_buf,
                        static_cast<size_t>(p.raw_stride) * p.raw_height);
                    rawBuf = ctx->rawStageBuf;
                }
            }

            if (rawBuf && ensureBuf(ctx->yStageBuf, ctx->yStageCap, yNeed) &&
                ensureBuf(ctx->uvStageBuf, ctx->uvStageCap, uvNeed)) {

                Tb376fcMetalIspUniforms u{};
                tb376fc_metal_isp_fill_uniforms(params, &u);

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
                        tb376fc_metal_isp_note_gpu_success(&ctx->gpuFailures);
                        tb376fc_isp_copy_raw_parallel(
                            y_plane,
                            static_cast<const uint8_t *>(ctx->yStageBuf.contents),
                            static_cast<size_t>(p.y_stride) * p.out_height);
                        tb376fc_isp_copy_raw_parallel(
                            uv_plane,
                            static_cast<const uint8_t *>(ctx->uvStageBuf.contents),
                            static_cast<size_t>(p.uv_stride) * (p.out_height / 2u));
                        if (out_stats) {
                            tb376fc_metal_isp_compute_3a_stats(params, raw_buf, y_plane, out_stats);
                        }
                        if (out_used_gpu) *out_used_gpu = true;
                        return 0;
                    }
                }
            }

            // If Metal fails 3 consecutive times, latch NEON/CPU fallback and release dead staging buffers
            if (tb376fc_metal_isp_note_gpu_failure(&ctx->gpuFailures, &ctx->gpuReady)) {
                ctx->rawStageBuf = nil;
                ctx->yStageBuf = nil;
                ctx->uvStageBuf = nil;
                ctx->rawStageCap = 0u;
                ctx->yStageCap = 0u;
                ctx->uvStageCap = 0u;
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
