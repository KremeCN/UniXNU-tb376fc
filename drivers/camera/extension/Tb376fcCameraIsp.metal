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
    uint4 raw_cfg;   // Quad: (crop_qw*2, crop_qh*2, raw_stride, bayer); Fullres: (raw_w, raw_h, raw_stride, bayer)
    uint4 out_cfg;   // x=out_w, y=out_h, z=y_stride_u32, w=uv_stride_u32
    uint4 isp_cfg;   // x=black_level, y=scale_r_q12, z=scale_g_q12, w=scale_b_q12
    uint4 flags;     // Quad: (mirror_x, raw_packing, crop_qx, crop_qy); Fullres: (mirror_x, (crop_rh<<16)|crop_rw, crop_rx, crop_ry)
    float3 ccm_row0; // Linear-space 3x3 CCM row 0 (16 B stride in MSL)
    float3 ccm_row1; // Linear-space 3x3 CCM row 1 (16 B stride in MSL)
    float3 ccm_row2; // Linear-space 3x3 CCM row 2 (16 B stride in MSL)
    uint4 ccm_cfg;   // x=ccm_enable, y=flip_y, z=full_range (0='420v', 1='420f'), w=fullres_mode (0=quad, 1=2x2 fullres)
};

static inline uint load_u8(device const uint *buf, uint byte_off) {
    uint word = buf[byte_off >> 2u];
    return (word >> ((byte_off & 3u) << 3u)) & 0xffu;
}

static inline uint2 read_raw_pair(device const uint *raw_u32,
                                  uint row_off,
                                  uint raw_packing,
                                  uint rx0,
                                  uint grp5,
                                  uint lane0,
                                  uint black_level) {
    uint v0 = 0u, v1 = 0u;
    if (raw_packing != 0u) {
        uint off0 = row_off + rx0 * 2u;
        v0 = ((load_u8(raw_u32, off0 + 1u) << 8u) | load_u8(raw_u32, off0)) & 0x3ffu;
        v1 = ((load_u8(raw_u32, off0 + 3u) << 8u) | load_u8(raw_u32, off0 + 2u)) & 0x3ffu;
    } else {
        // rx0 is always even (qx << 1), so rx0 and rx0+1 share one 5-byte MIPI RAW10 group & LSB byte.
        uint base = row_off + grp5;
        uint hi0 = load_u8(raw_u32, base + lane0);
        uint hi1 = load_u8(raw_u32, base + (lane0 | 1u));
        uint lsb = load_u8(raw_u32, base + 4u);
        uint sh0 = lane0 << 1u;
        v0 = (hi0 << 2u) | ((lsb >> sh0) & 3u);
        v1 = (hi1 << 2u) | ((lsb >> (sh0 + 2u)) & 3u);
    }
    return uint2((v0 > black_level) ? (v0 - black_level) : 0u,
                 (v1 > black_level) ? (v1 - black_level) : 0u);
}

static inline uint3 sample_quad_srgb8(device const uint *raw_u32,
                                      device const uint *srgb_lut,
                                      constant Tb376fcMetalIspUniforms &u,
                                      uint roff0,
                                      uint roff1,
                                      uint rx0,
                                      uint grp5,
                                      uint lane0) {
    uint bayer = u.raw_cfg.w;
    uint bl = u.isp_cfg.x;

    uint2 top = read_raw_pair(raw_u32, roff0, u.flags.y, rx0, grp5, lane0, bl);
    uint2 bot = read_raw_pair(raw_u32, roff1, u.flags.y, rx0, grp5, lane0, bl);
    uint px00 = top.x;
    uint px10 = top.y;
    uint px01 = bot.x;
    uint px11 = bot.y;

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

static inline uint read_mipi10_single(device const uint *raw_u32,
                                      uint row_off,
                                      uint rx,
                                      uint black_level) {
    uint base = row_off + (rx >> 2u) * 5u;
    uint lane = rx & 3u;
    uint hi = load_u8(raw_u32, base + lane);
    uint lb = load_u8(raw_u32, base + 4u);
    uint v = (hi << 2u) | ((lb >> (lane << 1u)) & 3u);
    return (v > black_level) ? (v - black_level) : 0u;
}

static inline uint3 demosaic_2x2_srgb8(device const uint *srgb_lut,
                                       constant Tb376fcMetalIspUniforms &u,
                                       uint px00,
                                       uint px10,
                                       uint px01,
                                       uint px11,
                                       uint ph) {
    const uint g_avg = (px10 + px01 + 1u) >> 1u;
    uint rl = 0u, gl = 0u, bl_c = 0u;
    if (ph == 0u) {        // R site
        rl = px00; gl = g_avg; bl_c = px11;
    } else if (ph == 1u) { // Gr site
        rl = px10; gl = px00;  bl_c = px01;
    } else if (ph == 2u) { // Gb site
        rl = px01; gl = px00;  bl_c = px10;
    } else {               // B site
        rl = px11; gl = g_avg; bl_c = px00;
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

static inline uint3 sample_fullres_2x2_srgb8(device const uint *raw_u32,
                                             device const uint *srgb_lut,
                                             constant Tb376fcMetalIspUniforms &u,
                                             uint r0_off,
                                             uint r1_off,
                                             uint rx,
                                             uint rx1,
                                             uint ry_odd_sh1) {
    const uint bl = u.isp_cfg.x;
    const uint px00 = read_mipi10_single(raw_u32, r0_off, rx,  bl);
    const uint px10 = read_mipi10_single(raw_u32, r0_off, rx1, bl);
    const uint px01 = read_mipi10_single(raw_u32, r1_off, rx,  bl);
    const uint px11 = read_mipi10_single(raw_u32, r1_off, rx1, bl);
    const uint ph = (ry_odd_sh1 | (rx & 1u)) ^ u.raw_cfg.w;
    return demosaic_2x2_srgb8(srgb_lut, u, px00, px10, px01, px11, ph);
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
    const uint raw_stride = u.raw_cfg.z;
    const uint out_w = u.out_cfg.x;
    const uint out_h = u.out_cfg.y;
    const uint eff_y0 = (u.ccm_cfg.y != 0u) ? (out_h - 1u - oy) : oy;
    const uint eff_y1 = (u.ccm_cfg.y != 0u) ? (out_h - 2u - oy) : (oy + 1u);

    uint y0_word = 0u;
    uint y1_word = 0u;
    uint3 sum0 = uint3(0u);
    uint3 sum1 = uint3(0u);

    if (u.ccm_cfg.w != 0u) {
        // Full-resolution 2x2 sliding Bayer-window path (4K 3840x2160 from 4208x2368 RAW10).
        // The precompiled AIR64 kernel dispatches a 1:1 coalesced 4-word/row fast path (12 raw
        // u32 loads per 4x2 tile, 0 udivs) whenever crop_rw==out_w && crop_rh==out_h && !mirror_x
        // && !flip_y && (crop_rx & 3)==0 && crop_rx+out_w+12<=raw_w && crop_ry+out_h<raw_h.
        const uint raw_w = u.raw_cfg.x;
        const uint raw_h = u.raw_cfg.y;
        const uint crop_rw = u.flags.y & 0xffffu;
        const uint crop_rh = u.flags.y >> 16u;
        const uint ry0 = u.flags.w + (eff_y0 * crop_rh) / out_h;
        const uint ry1 = u.flags.w + (eff_y1 * crop_rh) / out_h;
        const uint ry0_nb = (ry0 + 1u < raw_h) ? (ry0 + 1u) : (ry0 - 1u);
        const uint ry1_nb = (ry1 + 1u < raw_h) ? (ry1 + 1u) : (ry1 - 1u);
        const uint r0a_off = ry0 * raw_stride;
        const uint r0b_off = ry0_nb * raw_stride;
        const uint r1a_off = ry1 * raw_stride;
        const uint r1b_off = ry1_nb * raw_stride;
        const uint ry0_sh1 = (ry0 & 1u) << 1u;
        const uint ry1_sh1 = (ry1 & 1u) << 1u;
        for (uint col = 0u; col < 4u; ++col) {
            const uint eff_x = (u.flags.x != 0u) ? (out_w - 1u - (ox + col)) : (ox + col);
            const uint rx = u.flags.z + (eff_x * crop_rw) / out_w;
            const uint rx1 = (rx + 1u < raw_w) ? (rx + 1u) : (rx - 1u);
            uint3 c0 = sample_fullres_2x2_srgb8(raw_u32, srgb_lut, u, r0a_off, r0b_off, rx, rx1, ry0_sh1);
            uint3 c1 = sample_fullres_2x2_srgb8(raw_u32, srgb_lut, u, r1a_off, r1b_off, rx, rx1, ry1_sh1);
            y0_word |= (rgb_to_y709(c0, full_range) << (col << 3u));
            y1_word |= (rgb_to_y709(c1, full_range) << (col << 3u));
            if (col < 2u) {
                sum0 += c0 + c1;
            } else {
                sum1 += c0 + c1;
            }
        }
    } else {
        const uint qw = u.raw_cfg.x >> 1u;
        const uint qh = u.raw_cfg.y >> 1u;
        // Hoist vertical row mapping once per 4x2 tile (2 udivs instead of 8).
        const uint qy0 = u.flags.w + (eff_y0 * qh) / out_h;
        const uint qy1 = u.flags.w + (eff_y1 * qh) / out_h;
        const uint roff00 = (qy0 << 1u) * raw_stride;
        const uint roff01 = ((qy0 << 1u) + 1u) * raw_stride;
        const uint roff10 = (qy1 << 1u) * raw_stride;
        const uint roff11 = ((qy1 << 1u) + 1u) * raw_stride;
        for (uint col = 0u; col < 4u; ++col) {
            const uint eff_x = (u.flags.x != 0u) ? (out_w - 1u - (ox + col)) : (ox + col);
            const uint qx = u.flags.z + (eff_x * qw) / out_w;
            const uint rx0 = qx << 1u;
            const uint grp5 = (rx0 >> 2u) * 5u;
            const uint lane0 = rx0 & 3u;

            uint3 c0 = sample_quad_srgb8(raw_u32, srgb_lut, u, roff00, roff01, rx0, grp5, lane0);
            uint3 c1 = sample_quad_srgb8(raw_u32, srgb_lut, u, roff10, roff11, rx0, grp5, lane0);
            y0_word |= (rgb_to_y709(c0, full_range) << (col << 3u));
            y1_word |= (rgb_to_y709(c1, full_range) << (col << 3u));
            if (col < 2u) {
                sum0 += c0 + c1;
            } else {
                sum1 += c0 + c1;
            }
        }
    }

    uint3 avg0 = (sum0 + uint3(2u)) >> 2u;
    uint3 avg1 = (sum1 + uint3(2u)) >> 2u;
    uint2 uv0 = rgb_to_cbcr709(avg0, full_range);
    uint2 uv1 = rgb_to_cbcr709(avg1, full_range);

    uint uv_word = uv0.x | (uv0.y << 8u) | (uv1.x << 16u) | (uv1.y << 24u);

    y_plane_u32[oy * u.out_cfg.z + gid.x]        = y0_word;
    y_plane_u32[(oy + 1u) * u.out_cfg.z + gid.x] = y1_word;
    uv_plane_u32[gid.y * u.out_cfg.w + gid.x]    = uv_word;
}
