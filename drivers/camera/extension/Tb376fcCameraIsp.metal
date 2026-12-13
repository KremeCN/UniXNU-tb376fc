// SPDX-License-Identifier: BSD-2-Clause-Patent
// Adreno 825 Metal2VK Compute Shader: MIPI RAW10 -> NV12 ('420v' Video Range / '420f' Full Range, BT.709)
// Lenovo TB376FC (SM8735P, iPadOS 27.0.1 / 24A446) .
//
// Each thread processes one 4x2 output NV12 tile (4 aligned bytes of Y0, 4 aligned bytes
// of Y1, and 4 aligned bytes of interleaved Cb0/Cr0/Cb1/Cr1) using 32-bit word loads/stores
// for 100% compatibility with Turnip/Metal2VK storage buffers without VK_KHR_8bit_storage.
#include <metal_stdlib>
using namespace metal;

struct Tb376fcMetalIspUniforms {
    uint4 raw_cfg;   // x=crop_qw*2, y=crop_qh*2, z=raw_stride_bytes, w=bayer_order (0=RGGB,1=GRBG,2=GBRG,3=BGGR)
    uint4 out_cfg;   // x=out_w, y=out_h, z=y_stride_u32, w=uv_stride_u32
    uint4 isp_cfg;   // x=black_level, y=scale_r_q12, z=scale_g_q12, w=scale_b_q12
    uint4 flags;     // x=mirror_x, y=raw_packing (0=MIPI10, 1=PLAIN16), z=crop_qx, w=crop_qy
    float3 ccm_row0; // Linear-space 3x3 CCM row 0 (16 B stride in MSL)
    float3 ccm_row1; // Linear-space 3x3 CCM row 1 (16 B stride in MSL)
    float3 ccm_row2; // Linear-space 3x3 CCM row 2 (16 B stride in MSL)
    uint4 ccm_cfg;   // x=ccm_enable (0=bypass, 1=apply), y=flip_y (0=normal, 1=vflip), z=full_range (0='420v', 1='420f'), w=0
};

static inline uint load_u8(device const uint *buf, uint byte_off) {
    uint word = buf[byte_off >> 2u];
    return (word >> ((byte_off & 3u) << 3u)) & 0xffu;
}

static inline uint read_raw_px(device const uint *raw_u32,
                               uint raw_stride,
                               uint raw_packing,
                               uint rx,
                               uint ry,
                               uint black_level) {
    uint val = 0u;
    if (raw_packing != 0u) {
        uint off = ry * raw_stride + rx * 2u;
        uint lo = load_u8(raw_u32, off);
        uint hi = load_u8(raw_u32, off + 1u);
        val = ((hi << 8u) | lo) & 0x3ffu;
    } else {
        uint grp = rx >> 2u;
        uint lane = rx & 3u;
        uint base = ry * raw_stride + grp * 5u;
        uint hi = load_u8(raw_u32, base + lane);
        uint lsb = load_u8(raw_u32, base + 4u);
        val = (hi << 2u) | ((lsb >> (lane << 1u)) & 3u);
    }
    return (val > black_level) ? (val - black_level) : 0u;
}

static inline uint3 sample_quad_srgb8(device const uint *raw_u32,
                                      device const uint *srgb_lut,
                                      constant Tb376fcMetalIspUniforms &u,
                                      uint ox,
                                      uint oy) {
    uint raw_w = u.raw_cfg.x;
    uint raw_h = u.raw_cfg.y;
    uint raw_stride = u.raw_cfg.z;
    uint bayer = u.raw_cfg.w;
    uint out_w = u.out_cfg.x;
    uint out_h = u.out_cfg.y;
    uint bl = u.isp_cfg.x;
    uint eff_ox = (u.flags.x != 0u) ? (out_w - 1u - ox) : ox;
    uint eff_oy = (u.ccm_cfg.y != 0u) ? (out_h - 1u - oy) : oy;

    uint qx = u.flags.z + (eff_ox * (raw_w >> 1u)) / out_w;
    uint qy = u.flags.w + (eff_oy * (raw_h >> 1u)) / out_h;
    uint rx = qx << 1u;
    uint ry = qy << 1u;

    uint px00 = read_raw_px(raw_u32, raw_stride, u.flags.y, rx,      ry,      bl);
    uint px10 = read_raw_px(raw_u32, raw_stride, u.flags.y, rx + 1u, ry,      bl);
    uint px01 = read_raw_px(raw_u32, raw_stride, u.flags.y, rx,      ry + 1u, bl);
    uint px11 = read_raw_px(raw_u32, raw_stride, u.flags.y, rx + 1u, ry + 1u, bl);

    uint rl = 0u, gl = 0u, bl_c = 0u;
    if (bayer == 0u) {        // RGGB
        rl = px00; gl = (px10 + px01 + 1u) >> 1u; bl_c = px11;
    } else if (bayer == 1u) { // GRBG
        rl = px10; gl = (px00 + px11 + 1u) >> 1u; bl_c = px01;
    } else if (bayer == 2u) { // GBRG
        rl = px01; gl = (px00 + px11 + 1u) >> 1u; bl_c = px10;
    } else {                  // BGGR
        rl = px11; gl = (px10 + px01 + 1u) >> 1u; bl_c = px00;
    }

    uint r_idx = min((rl * u.isp_cfg.y + 2048u) >> 12u, 1023u);
    uint g_idx = min((gl * u.isp_cfg.z + 2048u) >> 12u, 1023u);
    uint b_idx = min((bl_c * u.isp_cfg.w + 2048u) >> 12u, 1023u);

    if (u.ccm_cfg.x != 0u) {
        float3 rgb_lin = float3(float(r_idx), float(g_idx), float(b_idx));
        float rr = clamp(dot(u.ccm_row0, rgb_lin) + 0.5f, 0.0f, 1023.0f);
        float gg = clamp(dot(u.ccm_row1, rgb_lin) + 0.5f, 0.0f, 1023.0f);
        float bb = clamp(dot(u.ccm_row2, rgb_lin) + 0.5f, 0.0f, 1023.0f);
        r_idx = uint(rr);
        g_idx = uint(gg);
        b_idx = uint(bb);
    }

    return uint3(srgb_lut[r_idx] & 0xffu,
                 srgb_lut[g_idx] & 0xffu,
                 srgb_lut[b_idx] & 0xffu);
}

static inline uint rgb_to_y709(uint3 rgb, bool full_range) {
    if (full_range) {
        int y = (54 * int(rgb.x) + 183 * int(rgb.y) + 19 * int(rgb.z) + 128) >> 8;
        return uint(clamp(y, 0, 255));
    }
    int y = 16 + ((47 * int(rgb.x) + 157 * int(rgb.y) + 16 * int(rgb.z) + 128) >> 8);
    return uint(clamp(y, 16, 235));
}

static inline uint2 rgb_to_cbcr709(uint3 rgb, bool full_range) {
    if (full_range) {
        int cb = 128 + ((-29 * int(rgb.x) - 99 * int(rgb.y) + 128 * int(rgb.z) + 128) >> 8);
        int cr = 128 + ((128 * int(rgb.x) - 116 * int(rgb.y) - 12 * int(rgb.z) + 128) >> 8);
        return uint2(uint(clamp(cb, 0, 255)), uint(clamp(cr, 0, 255)));
    }
    int cb = 128 + ((-26 * int(rgb.x) - 86 * int(rgb.y) + 112 * int(rgb.z) + 128) >> 8);
    int cr = 128 + ((112 * int(rgb.x) - 102 * int(rgb.y) - 10 * int(rgb.z) + 128) >> 8);
    return uint2(uint(clamp(cb, 16, 240)), uint(clamp(cr, 16, 240)));
}

kernel void cs_raw10_to_nv12(device const uint *raw_u32 [[buffer(0)]],
                             device uint *y_plane_u32   [[buffer(1)]],
                             device uint *uv_plane_u32  [[buffer(2)]],
                             device const uint *srgb_lut [[buffer(3)]],
                             constant Tb376fcMetalIspUniforms &u [[buffer(4)]],
                             uint2 gid [[thread_position_in_grid]]) {
    uint ox = gid.x << 2u;
    uint oy = gid.y << 1u;
    if (ox + 3u >= u.out_cfg.x || oy + 1u >= u.out_cfg.y) {
        return;
    }

    const bool full_range = (u.ccm_cfg.z != 0u);

    uint3 c00 = sample_quad_srgb8(raw_u32, srgb_lut, u, ox + 0u, oy + 0u);
    uint3 c01 = sample_quad_srgb8(raw_u32, srgb_lut, u, ox + 1u, oy + 0u);
    uint3 c02 = sample_quad_srgb8(raw_u32, srgb_lut, u, ox + 2u, oy + 0u);
    uint3 c03 = sample_quad_srgb8(raw_u32, srgb_lut, u, ox + 3u, oy + 0u);

    uint3 c10 = sample_quad_srgb8(raw_u32, srgb_lut, u, ox + 0u, oy + 1u);
    uint3 c11 = sample_quad_srgb8(raw_u32, srgb_lut, u, ox + 1u, oy + 1u);
    uint3 c12 = sample_quad_srgb8(raw_u32, srgb_lut, u, ox + 2u, oy + 1u);
    uint3 c13 = sample_quad_srgb8(raw_u32, srgb_lut, u, ox + 3u, oy + 1u);

    uint y0_word = rgb_to_y709(c00, full_range)
                 | (rgb_to_y709(c01, full_range) << 8u)
                 | (rgb_to_y709(c02, full_range) << 16u)
                 | (rgb_to_y709(c03, full_range) << 24u);

    uint y1_word = rgb_to_y709(c10, full_range)
                 | (rgb_to_y709(c11, full_range) << 8u)
                 | (rgb_to_y709(c12, full_range) << 16u)
                 | (rgb_to_y709(c13, full_range) << 24u);

    uint3 avg0 = (c00 + c01 + c10 + c11 + uint3(2u)) >> 2u;
    uint3 avg1 = (c02 + c03 + c12 + c13 + uint3(2u)) >> 2u;
    uint2 uv0 = rgb_to_cbcr709(avg0, full_range);
    uint2 uv1 = rgb_to_cbcr709(avg1, full_range);

    uint uv_word = uv0.x | (uv0.y << 8u) | (uv1.x << 16u) | (uv1.y << 24u);

    y_plane_u32[oy * u.out_cfg.z + gid.x]        = y0_word;
    y_plane_u32[(oy + 1u) * u.out_cfg.z + gid.x] = y1_word;
    uv_plane_u32[gid.y * u.out_cfg.w + gid.x]    = uv_word;
}
