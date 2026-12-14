// SPDX-License-Identifier: BSD-2-Clause-Patent
// Portable + ARM64 NEON RAW10 -> NV12 ('420v') Software ISP, Gray-World AWB,
// Center-Weighted Luma AE, and Synthetic RAW10 Test Pattern Generator
// for Lenovo TB376FC (SM8735P, iPadOS 27.0.1 / 24A446) .
#include "Tb376fcCameraIsp.h"
#include "Tb376fcCameraMetalIsp.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <mutex>
#include <vector>

#if defined(__APPLE__)
#include <dispatch/dispatch.h>
#endif

#if defined(__ARM_NEON) || defined(__aarch64__)
#include <arm_neon.h>
#define TB376FC_HAVE_NEON 1
#else
#define TB376FC_HAVE_NEON 0
#endif

namespace {

static uint8_t g_srgb_lut[1024];
static std::once_flag g_srgb_once;

static void build_srgb_lut_once() {
    for (uint32_t i = 0; i < 1024u; ++i) {
        const double x = static_cast<double>(i) / 1023.0;
        double s = 0.0;
        if (x <= 0.0031308) {
            s = 12.92 * x;
        } else {
            s = 1.055 * std::pow(x, 1.0 / 2.4) - 0.055;
        }
        int v = static_cast<int>(std::lround(s * 255.0));
        if (v < 0) v = 0;
        if (v > 255) v = 255;
        g_srgb_lut[i] = static_cast<uint8_t>(v);
    }
}

static inline uint16_t clamp10(int32_t v) {
    if (v <= 0) return 0u;
    if (v >= 1023) return 1023u;
    return static_cast<uint16_t>(v);
}

static inline uint8_t clamp_y_video(int32_t v) {
    if (v < 16) return 16u;
    if (v > 235) return 235u;
    return static_cast<uint8_t>(v);
}

static inline uint8_t clamp_c_video(int32_t v) {
    if (v < 16) return 16u;
    if (v > 240) return 240u;
    return static_cast<uint8_t>(v);
}

// Compute effective per-channel multipliers combining black-level normalization,
// digital gain, and AWB gains into a single Q12 multiplier:
//   norm_val = min(1023, ((raw - bl) * scale_q12) >> 12)
struct ChannelScaleQ12 {
    uint32_t r;
    uint32_t g;
    uint32_t b;
    uint32_t neutral; // Without AWB (for pre-AWB stats)
};

static ChannelScaleQ12 compute_channel_scales(const Tb376fcIspParams &p) {
    const uint32_t bl = (p.black_level < 1000u) ? p.black_level : 0u;
    const uint32_t range = 1023u - bl;
    const uint32_t dig = (p.digital_gain_q8 > 0u) ? p.digital_gain_q8 : 256u;
    const uint32_t awb_r = (p.awb_gain_r_q8 > 0u) ? p.awb_gain_r_q8 : 256u;
    const uint32_t awb_g = (p.awb_gain_g_q8 > 0u) ? p.awb_gain_g_q8 : 256u;
    const uint32_t awb_b = (p.awb_gain_b_q8 > 0u) ? p.awb_gain_b_q8 : 256u;

    // base_q12 = round((1023 / range) * 4096)
    const uint64_t base_q12 = (1023ULL * 4096ULL + (range / 2ULL)) / range;
    const uint64_t neutral_q12 = (base_q12 * dig + 128ULL) >> 8;

    ChannelScaleQ12 s{};
    s.neutral = static_cast<uint32_t>(std::min<uint64_t>(neutral_q12, 65535ULL));
    s.r = static_cast<uint32_t>(std::min<uint64_t>((neutral_q12 * awb_r + 128ULL) >> 8, 262143ULL));
    s.g = static_cast<uint32_t>(std::min<uint64_t>((neutral_q12 * awb_g + 128ULL) >> 8, 262143ULL));
    s.b = static_cast<uint32_t>(std::min<uint64_t>((neutral_q12 * awb_b + 128ULL) >> 8, 262143ULL));
    return s;
}

static inline uint16_t apply_scale_q12(uint16_t v, uint32_t scale_q12) {
    const uint32_t scaled = (static_cast<uint32_t>(v) * scale_q12 + 2048u) >> 12;
    return (scaled > 1023u) ? 1023u : static_cast<uint16_t>(scaled);
}

static inline uint16_t sub_bl(uint16_t raw, uint16_t bl) {
    return (raw > bl) ? static_cast<uint16_t>(raw - bl) : 0u;
}

// Bayer phase encoding:
//   color(x, y) in {0=R, 1=Gr, 2=Gb, 3=B}
//   RGGB: (0,0)=R  (1,0)=Gr (0,1)=Gb (1,1)=B
//   GRBG: (0,0)=Gr (1,0)=R  (0,1)=B  (1,1)=Gb
//   GBRG: (0,0)=Gb (1,0)=B  (0,1)=R  (1,1)=Gr
//   BGGR: (0,0)=B  (1,0)=Gb (0,1)=Gr (1,1)=R
static inline uint8_t bayer_color_at(Tb376fcBayerOrder order, uint32_t x, uint32_t y) {
    const uint32_t px = x & 1u;
    const uint32_t py = y & 1u;
    switch (order) {
        case TB376FC_BAYER_RGGB: return static_cast<uint8_t>((py << 1) | px);           // 0,1,2,3
        case TB376FC_BAYER_GRBG: return static_cast<uint8_t>((py << 1) | (px ^ 1u));    // 1,0,3,2
        case TB376FC_BAYER_GBRG: return static_cast<uint8_t>(((py ^ 1u) << 1) | px);    // 2,3,0,1
        case TB376FC_BAYER_BGGR: return static_cast<uint8_t>(((py ^ 1u) << 1) | (px ^ 1u)); // 3,2,1,0
    }
    return 0u;
}

// Extract (R, G, B) linear 10-bit values from a 2x2 Bayer quad (px00, px10, px01, px11).
static inline void quad_to_rgb10(Tb376fcBayerOrder order,
                                 uint16_t px00, uint16_t px10,
                                 uint16_t px01, uint16_t px11,
                                 uint16_t &r, uint16_t &g, uint16_t &b) {
    switch (order) {
        case TB376FC_BAYER_RGGB:
            r = px00;
            g = static_cast<uint16_t>((static_cast<uint32_t>(px10) + px01 + 1u) >> 1);
            b = px11;
            break;
        case TB376FC_BAYER_GRBG:
            r = px10;
            g = static_cast<uint16_t>((static_cast<uint32_t>(px00) + px11 + 1u) >> 1);
            b = px01;
            break;
        case TB376FC_BAYER_GBRG:
            r = px01;
            g = static_cast<uint16_t>((static_cast<uint32_t>(px00) + px11 + 1u) >> 1);
            b = px10;
            break;
        case TB376FC_BAYER_BGGR:
        default:
            r = px11;
            g = static_cast<uint16_t>((static_cast<uint32_t>(px10) + px01 + 1u) >> 1);
            b = px00;
            break;
    }
}

// Unpack either MIPI RAW10 or PLAIN16 row into uint16_t[width] with fused saturating BL subtraction.
#if defined(__clang__) || defined(__GNUC__)
__attribute__((noinline))
#endif
static void unpack_row_bl_span(const Tb376fcIspParams &p,
                               const uint8_t *raw_row,
                               size_t row_bytes,
                               uint32_t start_px,
                               uint32_t count_px,
                               uint16_t *dst) {
    const uint16_t bl = (p.black_level < 1000u) ? p.black_level : 0u;
    if (p.raw_packing == TB376FC_ISP_RAW_PLAIN16) {
        const uint32_t end_px = start_px + count_px;
        for (uint32_t x = start_px; x < end_px; ++x) {
            const uint16_t v = static_cast<uint16_t>(
                (static_cast<uint16_t>(raw_row[x * 2u]) |
                 (static_cast<uint16_t>(raw_row[x * 2u + 1u]) << 8)) & 0x03ffu);
            dst[x] = sub_bl(v, bl);
        }
        return;
    }

    (void)row_bytes;
    uint32_t px = start_px;
    const uint32_t end_px = start_px + count_px;
    size_t bi = (static_cast<size_t>(start_px) >> 2u) * 5u;
#if TB376FC_HAVE_NEON && defined(__aarch64__)
    // Pure-NEON 16-pixel (20-byte) MIPI RAW10 unpack + saturating black-level subtraction.
    // Loads raw_row[bi..bi+15] and raw_row[bi+4..bi+19] (exact 20-byte window, zero overread),
    // separates high 8-bit lanes and replicated LSB bytes via vqtbl2q_u8 (2x `tbl`), shifts
    // each 2-bit LSB lane in-register via `ushl`, and writes 2x uint16x8_t vectors.
    static constexpr uint8_t kMipi10HiIdx[16] = {
        0u,  1u,  2u,  3u,
        5u,  6u,  7u,  8u,
        10u, 11u, 12u, 13u,
        27u, 28u, 29u, 30u,
    };
    static constexpr uint8_t kMipi10LoIdx[16] = {
        4u,  4u,  4u,  4u,
        9u,  9u,  9u,  9u,
        14u, 14u, 14u, 14u,
        31u, 31u, 31u, 31u,
    };
    static constexpr int8_t kMipi10LsbShift[16] = {
        0, -2, -4, -6,
        0, -2, -4, -6,
        0, -2, -4, -6,
        0, -2, -4, -6,
    };
    const uint8x16_t vhi_idx = vld1q_u8(kMipi10HiIdx);
    const uint8x16_t vlo_idx = vld1q_u8(kMipi10LoIdx);
    const int8x16_t  vlsb_sh = vld1q_s8(kMipi10LsbShift);
    const uint8x16_t vmask3  = vdupq_n_u8(3u);
    const uint16x8_t vbl     = vdupq_n_u16(bl);
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
    while (px + 16u <= end_px) {
        uint8x16x2_t raw2;
        raw2.val[0] = vld1q_u8(raw_row + bi);
        raw2.val[1] = vld1q_u8(raw_row + bi + 4u);
        const uint8x16_t vhi8 = vqtbl2q_u8(raw2, vhi_idx);
        const uint8x16_t vlo8 = vandq_u8(vshlq_u8(vqtbl2q_u8(raw2, vlo_idx), vlsb_sh), vmask3);
        const uint16x8_t p_lo = vqsubq_u16(
            vorrq_u16(vshll_n_u8(vget_low_u8(vhi8), 2), vmovl_u8(vget_low_u8(vlo8))), vbl);
        const uint16x8_t p_hi = vqsubq_u16(
            vorrq_u16(vshll_high_n_u8(vhi8, 2), vmovl_high_u8(vlo8)), vbl);
        vst1q_u16(dst + px, p_lo);
        vst1q_u16(dst + px + 8u, p_hi);
        px += 16u;
        bi += 20u;
    }
#elif TB376FC_HAVE_NEON
    // Single-pass fused NEON MIPI RAW10 unpack + saturating black-level subtraction (8 px / iter).
    const uint16x8_t vbl = vdupq_n_u16(bl);
    while (px + 8u <= end_px) {
        uint32_t w0 = 0u, w1 = 0u;
        std::memcpy(&w0, raw_row + bi, 4u);
        std::memcpy(&w1, raw_row + bi + 5u, 4u);
        const uint8_t b4 = raw_row[bi + 4u];
        const uint8_t b9 = raw_row[bi + 9u];
        const uint64_t hi64 = static_cast<uint64_t>(w0) | (static_cast<uint64_t>(w1) << 32u);
        const uint64_t lo64 =
            static_cast<uint64_t>(b4 & 3u) |
            (static_cast<uint64_t>((b4 >> 2u) & 3u) << 8u) |
            (static_cast<uint64_t>((b4 >> 4u) & 3u) << 16u) |
            (static_cast<uint64_t>((b4 >> 6u) & 3u) << 24u) |
            (static_cast<uint64_t>(b9 & 3u) << 32u) |
            (static_cast<uint64_t>((b9 >> 2u) & 3u) << 40u) |
            (static_cast<uint64_t>((b9 >> 4u) & 3u) << 48u) |
            (static_cast<uint64_t>((b9 >> 6u) & 3u) << 56u);
        const uint16x8_t vhi = vshll_n_u8(vreinterpret_u8_u64(vdup_n_u64(hi64)), 2);
        const uint16x8_t vlo = vmovl_u8(vreinterpret_u8_u64(vdup_n_u64(lo64)));
        vst1q_u16(dst + px, vqsubq_u16(vorrq_u16(vhi, vlo), vbl));
        px += 8u;
        bi += 10u;
    }
#endif
    while (px < end_px) {
        const uint8_t b0 = raw_row[bi + 0u];
        const uint8_t b1 = raw_row[bi + 1u];
        const uint8_t b2 = raw_row[bi + 2u];
        const uint8_t b3 = raw_row[bi + 3u];
        const uint8_t b4 = raw_row[bi + 4u];
        dst[px + 0u] = sub_bl(static_cast<uint16_t>((static_cast<uint16_t>(b0) << 2) | ((b4 >> 0u) & 3u)), bl);
        dst[px + 1u] = sub_bl(static_cast<uint16_t>((static_cast<uint16_t>(b1) << 2) | ((b4 >> 2u) & 3u)), bl);
        dst[px + 2u] = sub_bl(static_cast<uint16_t>((static_cast<uint16_t>(b2) << 2) | ((b4 >> 4u) & 3u)), bl);
        dst[px + 3u] = sub_bl(static_cast<uint16_t>((static_cast<uint16_t>(b3) << 2) | ((b4 >> 6u) & 3u)), bl);
        px += 4u;
        bi += 5u;
    }
}

// Reusable per-thread ISP scratch buffers & pre-composed 10-bit gain+sRGB LUTs
// (eliminates 9 per-frame heap allocations and 6M per-frame multiply/clamp ops).
struct IspThreadScratch {
    std::vector<uint8_t> r0, g0, b0, r1, g1, b1;
    std::vector<uint16_t> row_even, row_odd;
    std::vector<uint16_t> qx_map;
    std::vector<uint16_t> ring[5];

    uint32_t cached_out_w = 0u;
    uint32_t cached_crop_qx = 0u;
    uint32_t cached_crop_qw = 0u;
    bool cached_mirror = false;
    bool rx_map_valid = false;

    uint32_t cached_sc_r = UINT32_MAX;
    uint32_t cached_sc_g = UINT32_MAX;
    uint32_t cached_sc_b = UINT32_MAX;
    uint32_t cached_sc_n = UINT32_MAX;
    uint8_t lut_r[1024];
    uint8_t lut_g[1024];
    uint8_t lut_b[1024];
    uint16_t lut_lin_r[1024];
    uint16_t lut_lin_g[1024];
    uint16_t lut_lin_b[1024];
    uint16_t lut_neutral[1024];

    void prepare_luts(const uint8_t *srgb_lut, const ChannelScaleQ12 &sc) {
        if (cached_sc_r == sc.r && cached_sc_g == sc.g &&
            cached_sc_b == sc.b && cached_sc_n == sc.neutral) {
            return;
        }
        for (uint32_t v = 0u; v < 1024u; ++v) {
            const uint16_t rl = apply_scale_q12(static_cast<uint16_t>(v), sc.r);
            const uint16_t gl = apply_scale_q12(static_cast<uint16_t>(v), sc.g);
            const uint16_t bl = apply_scale_q12(static_cast<uint16_t>(v), sc.b);
            lut_lin_r[v] = rl;
            lut_lin_g[v] = gl;
            lut_lin_b[v] = bl;
            lut_r[v] = srgb_lut[rl];
            lut_g[v] = srgb_lut[gl];
            lut_b[v] = srgb_lut[bl];
            lut_neutral[v] = apply_scale_q12(static_cast<uint16_t>(v), sc.neutral);
        }
        cached_sc_r = sc.r;
        cached_sc_g = sc.g;
        cached_sc_b = sc.b;
        cached_sc_n = sc.neutral;
    }

    void prepare_quad_buffers(uint32_t raw_w, uint32_t out_w, uint32_t crop_qx, uint32_t crop_qw, bool mirror_x) {
        if (r0.size() < out_w) {
            r0.resize(out_w); g0.resize(out_w); b0.resize(out_w);
            r1.resize(out_w); g1.resize(out_w); b1.resize(out_w);
        }
        if (row_even.size() < raw_w) {
            row_even.resize(raw_w);
            row_odd.resize(raw_w);
        }
        if (!rx_map_valid || cached_out_w != out_w ||
            cached_crop_qx != crop_qx || cached_crop_qw != crop_qw ||
            cached_mirror != mirror_x) {
            qx_map.resize(out_w);
            for (uint32_t ox = 0u; ox < out_w; ++ox) {
                const uint32_t eff_ox = mirror_x ? (out_w - 1u - ox) : ox;
                const uint32_t qx = crop_qx + static_cast<uint32_t>((static_cast<uint64_t>(eff_ox) * crop_qw) / out_w);
                qx_map[ox] = static_cast<uint16_t>(qx);
            }
            cached_out_w = out_w;
            cached_crop_qx = crop_qx;
            cached_crop_qw = crop_qw;
            cached_mirror = mirror_x;
            rx_map_valid = true;
        }
    }
};

static thread_local IspThreadScratch g_isp_scratch;

static inline void apply_ccm_srgb_scalar(uint16_t rl_awb, uint16_t gl_awb, uint16_t bl_awb,
                                         const int16_t ccm[9],
                                         const uint8_t *srgb_lut,
                                         uint8_t &out_r, uint8_t &out_g, uint8_t &out_b) {
    const int32_t r = static_cast<int32_t>(rl_awb);
    const int32_t g = static_cast<int32_t>(gl_awb);
    const int32_t b = static_cast<int32_t>(bl_awb);
    const uint16_t rc = clamp10((static_cast<int32_t>(ccm[0]) * r +
                                 static_cast<int32_t>(ccm[1]) * g +
                                 static_cast<int32_t>(ccm[2]) * b + 512) >> 10);
    const uint16_t gc = clamp10((static_cast<int32_t>(ccm[3]) * r +
                                 static_cast<int32_t>(ccm[4]) * g +
                                 static_cast<int32_t>(ccm[5]) * b + 512) >> 10);
    const uint16_t bc = clamp10((static_cast<int32_t>(ccm[6]) * r +
                                 static_cast<int32_t>(ccm[7]) * g +
                                 static_cast<int32_t>(ccm[8]) * b + 512) >> 10);
    out_r = srgb_lut[rc];
    out_g = srgb_lut[gc];
    out_b = srgb_lut[bc];
}

#if TB376FC_HAVE_NEON
// Vectorized Q12 AWB/BL scale + Q10 linear 3x3 CCM (bit-exact to scalar apply_scale_q12 + apply_ccm_srgb_scalar).
static inline void scale_ccm_neon_8(uint16x8_t vr, uint16x8_t vg, uint16x8_t vb,
                                    const ChannelScaleQ12 &sc,
                                    const uint16_t *lut_lin_r,
                                    const uint16_t *lut_lin_g,
                                    const uint16_t *lut_lin_b,
                                    const int16_t ccm[9],
                                    uint16_t out_rc[8],
                                    uint16_t out_gc[8],
                                    uint16_t out_bc[8]) {
    int16x8_t sr, sg, sb;
    if (sc.r <= 65535u && sc.g <= 65535u && sc.b <= 65535u) {
        const uint16x8_t v1023u = vdupq_n_u16(1023u);
        const uint16_t scr = static_cast<uint16_t>(sc.r);
        const uint16_t scg = static_cast<uint16_t>(sc.g);
        const uint16_t scb = static_cast<uint16_t>(sc.b);
        const uint16x8_t ur = vminq_u16(
            vcombine_u16(vrshrn_n_u32(vmull_n_u16(vget_low_u16(vr), scr), 12),
                         vrshrn_n_u32(vmull_n_u16(vget_high_u16(vr), scr), 12)),
            v1023u);
        const uint16x8_t ug = vminq_u16(
            vcombine_u16(vrshrn_n_u32(vmull_n_u16(vget_low_u16(vg), scg), 12),
                         vrshrn_n_u32(vmull_n_u16(vget_high_u16(vg), scg), 12)),
            v1023u);
        const uint16x8_t ub = vminq_u16(
            vcombine_u16(vrshrn_n_u32(vmull_n_u16(vget_low_u16(vb), scb), 12),
                         vrshrn_n_u32(vmull_n_u16(vget_high_u16(vb), scb), 12)),
            v1023u);
        sr = vreinterpretq_s16_u16(ur);
        sg = vreinterpretq_s16_u16(ug);
        sb = vreinterpretq_s16_u16(ub);
    } else {
        uint16_t ra[8], ga[8], ba[8];
        vst1q_u16(ra, vr);
        vst1q_u16(ga, vg);
        vst1q_u16(ba, vb);
        for (uint32_t k = 0u; k < 8u; ++k) {
            ra[k] = lut_lin_r[ra[k]];
            ga[k] = lut_lin_g[ga[k]];
            ba[k] = lut_lin_b[ba[k]];
        }
        sr = vreinterpretq_s16_u16(vld1q_u16(ra));
        sg = vreinterpretq_s16_u16(vld1q_u16(ga));
        sb = vreinterpretq_s16_u16(vld1q_u16(ba));
    }

    const int32x4_t v512 = vdupq_n_s32(512);
    const int16x8_t v0 = vdupq_n_s16(0);
    const int16x8_t v1023 = vdupq_n_s16(1023);
    const int16x4_t sr_lo = vget_low_s16(sr), sr_hi = vget_high_s16(sr);
    const int16x4_t sg_lo = vget_low_s16(sg), sg_hi = vget_high_s16(sg);
    const int16x4_t sb_lo = vget_low_s16(sb), sb_hi = vget_high_s16(sb);

    int32x4_t r_lo = vmlal_n_s16(v512, sr_lo, ccm[0]);
    r_lo = vmlal_n_s16(r_lo, sg_lo, ccm[1]);
    r_lo = vmlal_n_s16(r_lo, sb_lo, ccm[2]);
    int32x4_t r_hi = vmlal_n_s16(v512, sr_hi, ccm[0]);
    r_hi = vmlal_n_s16(r_hi, sg_hi, ccm[1]);
    r_hi = vmlal_n_s16(r_hi, sb_hi, ccm[2]);
    const int16x8_t rc = vminq_s16(
        vmaxq_s16(vcombine_s16(vqshrn_n_s32(r_lo, 10), vqshrn_n_s32(r_hi, 10)), v0), v1023);

    int32x4_t g_lo = vmlal_n_s16(v512, sr_lo, ccm[3]);
    g_lo = vmlal_n_s16(g_lo, sg_lo, ccm[4]);
    g_lo = vmlal_n_s16(g_lo, sb_lo, ccm[5]);
    int32x4_t g_hi = vmlal_n_s16(v512, sr_hi, ccm[3]);
    g_hi = vmlal_n_s16(g_hi, sg_hi, ccm[4]);
    g_hi = vmlal_n_s16(g_hi, sb_hi, ccm[5]);
    const int16x8_t gc = vminq_s16(
        vmaxq_s16(vcombine_s16(vqshrn_n_s32(g_lo, 10), vqshrn_n_s32(g_hi, 10)), v0), v1023);

    int32x4_t b_lo = vmlal_n_s16(v512, sr_lo, ccm[6]);
    b_lo = vmlal_n_s16(b_lo, sg_lo, ccm[7]);
    b_lo = vmlal_n_s16(b_lo, sb_lo, ccm[8]);
    int32x4_t b_hi = vmlal_n_s16(v512, sr_hi, ccm[6]);
    b_hi = vmlal_n_s16(b_hi, sg_hi, ccm[7]);
    b_hi = vmlal_n_s16(b_hi, sb_hi, ccm[8]);
    const int16x8_t bc = vminq_s16(
        vmaxq_s16(vcombine_s16(vqshrn_n_s32(b_lo, 10), vqshrn_n_s32(b_hi, 10)), v0), v1023);

    vst1q_u16(out_rc, vreinterpretq_u16_s16(rc));
    vst1q_u16(out_gc, vreinterpretq_u16_s16(gc));
    vst1q_u16(out_bc, vreinterpretq_u16_s16(bc));
}
#endif

#if defined(__clang__) || defined(__GNUC__)
__attribute__((noinline))
#endif
static void demosaic_quad_row_1to1(const uint16_t *ev,
                                   const uint16_t *od,
                                   Tb376fcBayerOrder order,
                                   uint32_t out_w,
                                   bool mirror_x,
                                   bool ccm_enable,
                                   const int16_t ccm[9],
                                   const ChannelScaleQ12 &sc,
                                   const uint8_t *srgb_lut,
                                   const IspThreadScratch &tBuf,
                                   uint8_t *dr,
                                   uint8_t *dg,
                                   uint8_t *db) {
    const bool r_odd_row = (order == TB376FC_BAYER_GBRG || order == TB376FC_BAYER_BGGR);
    const bool r_odd_col = (order == TB376FC_BAYER_GRBG || order == TB376FC_BAYER_BGGR);
    const uint16_t *row_r = r_odd_row ? od : ev;
    const uint16_t *row_b = r_odd_row ? ev : od;

    uint32_t qx = 0u;
    const uint8_t *out_lut_r = ccm_enable ? srgb_lut : tBuf.lut_r;
    const uint8_t *out_lut_g = ccm_enable ? srgb_lut : tBuf.lut_g;
    const uint8_t *out_lut_b = ccm_enable ? srgb_lut : tBuf.lut_b;
    (void)sc;
#if TB376FC_HAVE_NEON
    // Process 8 Bayer quads (16 source pixels) per iteration via NEON vld2q_u16 + vrhaddq_u16.
    // vrhaddq_u16(a, b) computes exact (a + b + 1) >> 1 (bit-exact to scalar quad_to_rgb10).
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
    for (; qx + 8u <= out_w; qx += 8u) {
        const uint16x8x2_t rv = vld2q_u16(row_r + qx * 2u);
        const uint16x8x2_t bv = vld2q_u16(row_b + qx * 2u);
        const uint16x8_t vr = r_odd_col ? rv.val[1] : rv.val[0];
        const uint16x8_t vg = vrhaddq_u16(r_odd_col ? rv.val[0] : rv.val[1],
                                          r_odd_col ? bv.val[1] : bv.val[0]);
        const uint16x8_t vb = r_odd_col ? bv.val[0] : bv.val[1];
        uint16_t ra[8], ga[8], ba[8];
        if (ccm_enable) {
            scale_ccm_neon_8(vr, vg, vb, sc, tBuf.lut_lin_r, tBuf.lut_lin_g, tBuf.lut_lin_b,
                             ccm, ra, ga, ba);
        } else {
            vst1q_u16(ra, vr);
            vst1q_u16(ga, vg);
            vst1q_u16(ba, vb);
        }
        if (!mirror_x) {
            for (uint32_t k = 0u; k < 8u; ++k) {
                dr[qx + k] = out_lut_r[ra[k]];
                dg[qx + k] = out_lut_g[ga[k]];
                db[qx + k] = out_lut_b[ba[k]];
            }
        } else {
            const uint32_t base = out_w - 1u - qx;
            for (uint32_t k = 0u; k < 8u; ++k) {
                dr[base - k] = out_lut_r[ra[k]];
                dg[base - k] = out_lut_g[ga[k]];
                db[base - k] = out_lut_b[ba[k]];
            }
        }
    }
#endif
    for (; qx < out_w; ++qx) {
        const uint32_t rx = qx * 2u;
        const uint16_t r0 = row_r[rx], r1 = row_r[rx + 1u];
        const uint16_t b0 = row_b[rx], b1 = row_b[rx + 1u];
        const uint16_t rl = r_odd_col ? r1 : r0;
        const uint16_t gl = r_odd_col
            ? static_cast<uint16_t>((static_cast<uint32_t>(r0) + b1 + 1u) >> 1)
            : static_cast<uint16_t>((static_cast<uint32_t>(r1) + b0 + 1u) >> 1);
        const uint16_t bl = r_odd_col ? b0 : b1;
        const uint32_t ox = mirror_x ? (out_w - 1u - qx) : qx;
        if (ccm_enable) {
            apply_ccm_srgb_scalar(tBuf.lut_lin_r[rl], tBuf.lut_lin_g[gl], tBuf.lut_lin_b[bl],
                                  ccm, srgb_lut, dr[ox], dg[ox], db[ox]);
        } else {
            dr[ox] = out_lut_r[rl];
            dg[ox] = out_lut_g[gl];
            db[ox] = out_lut_b[bl];
        }
    }
}

#if defined(__clang__) || defined(__GNUC__)
__attribute__((noinline))
#endif
static void demosaic_quad_row_scaled(const uint16_t *ev,
                                     const uint16_t *od,
                                     Tb376fcBayerOrder order,
                                     const uint16_t *qx_map,
                                     uint32_t out_w,
                                     bool ccm_enable,
                                     const int16_t ccm[9],
                                     const ChannelScaleQ12 &sc,
                                     const uint8_t *srgb_lut,
                                     const IspThreadScratch &tBuf,
                                     uint8_t *dr,
                                     uint8_t *dg,
                                     uint8_t *db) {
    // Reduce all 4 Bayer orders to a single code path by swapping (row_r, row_b) once per row:
    //   RGGB / GBRG -> r_odd_col=false: row_r={R,G}, row_b={G,B}
    //   GRBG / BGGR -> r_odd_col=true:  row_r={G,R}, row_b={B,G}
    const bool r_odd_row = (order == TB376FC_BAYER_GBRG || order == TB376FC_BAYER_BGGR);
    const bool r_odd_col = (order == TB376FC_BAYER_GRBG || order == TB376FC_BAYER_BGGR);
    const uint16_t *row_r = r_odd_row ? od : ev;
    const uint16_t *row_b = r_odd_row ? ev : od;

    uint32_t ox = 0u;
    const uint8_t *out_lut_r = ccm_enable ? srgb_lut : tBuf.lut_r;
    const uint8_t *out_lut_g = ccm_enable ? srgb_lut : tBuf.lut_g;
    const uint8_t *out_lut_b = ccm_enable ? srgb_lut : tBuf.lut_b;
    (void)sc;
#if TB376FC_HAVE_NEON && defined(__aarch64__)
    // Fast AArch64 NEON scaled 2x2 Bayer quad gather: loads 8 aligned 32-bit {lo16,hi16} pairs
    // from row_r and row_b directly into NEON lanes (16x 32-bit loads vs 32x 16-bit),
    // deinterleaves via uzp1/uzp2, averages green via vrhaddq_u16 (bit-exact to scalar), and
    // feeds registers directly into scale_ccm_neon_8 (handles both CCM and ColorBar/TPG).
    auto load_pair32 = [](const uint16_t *row, uint16_t q) -> uint32_t {
        uint32_t w = 0u;
        std::memcpy(&w, row + (static_cast<size_t>(q) << 1u), 4u);
        return w;
    };
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
    for (; ox + 8u <= out_w; ox += 8u) {
        const uint16_t q0 = qx_map[ox + 0u], q1 = qx_map[ox + 1u];
        const uint16_t q2 = qx_map[ox + 2u], q3 = qx_map[ox + 3u];
        const uint16_t q4 = qx_map[ox + 4u], q5 = qx_map[ox + 5u];
        const uint16_t q6 = qx_map[ox + 6u], q7 = qx_map[ox + 7u];

        uint32x4_t rw0 = vdupq_n_u32(0u), rw1 = vdupq_n_u32(0u);
        rw0 = vsetq_lane_u32(load_pair32(row_r, q0), rw0, 0);
        rw0 = vsetq_lane_u32(load_pair32(row_r, q1), rw0, 1);
        rw0 = vsetq_lane_u32(load_pair32(row_r, q2), rw0, 2);
        rw0 = vsetq_lane_u32(load_pair32(row_r, q3), rw0, 3);
        rw1 = vsetq_lane_u32(load_pair32(row_r, q4), rw1, 0);
        rw1 = vsetq_lane_u32(load_pair32(row_r, q5), rw1, 1);
        rw1 = vsetq_lane_u32(load_pair32(row_r, q6), rw1, 2);
        rw1 = vsetq_lane_u32(load_pair32(row_r, q7), rw1, 3);

        uint32x4_t bw0 = vdupq_n_u32(0u), bw1 = vdupq_n_u32(0u);
        bw0 = vsetq_lane_u32(load_pair32(row_b, q0), bw0, 0);
        bw0 = vsetq_lane_u32(load_pair32(row_b, q1), bw0, 1);
        bw0 = vsetq_lane_u32(load_pair32(row_b, q2), bw0, 2);
        bw0 = vsetq_lane_u32(load_pair32(row_b, q3), bw0, 3);
        bw1 = vsetq_lane_u32(load_pair32(row_b, q4), bw1, 0);
        bw1 = vsetq_lane_u32(load_pair32(row_b, q5), bw1, 1);
        bw1 = vsetq_lane_u32(load_pair32(row_b, q6), bw1, 2);
        bw1 = vsetq_lane_u32(load_pair32(row_b, q7), bw1, 3);

        const uint16x8_t r0 = vuzp1q_u16(vreinterpretq_u16_u32(rw0), vreinterpretq_u16_u32(rw1));
        const uint16x8_t r1 = vuzp2q_u16(vreinterpretq_u16_u32(rw0), vreinterpretq_u16_u32(rw1));
        const uint16x8_t b0 = vuzp1q_u16(vreinterpretq_u16_u32(bw0), vreinterpretq_u16_u32(bw1));
        const uint16x8_t b1 = vuzp2q_u16(vreinterpretq_u16_u32(bw0), vreinterpretq_u16_u32(bw1));

        const uint16x8_t vr = r_odd_col ? r1 : r0;
        const uint16x8_t vg = vrhaddq_u16(r_odd_col ? r0 : r1, r_odd_col ? b1 : b0);
        const uint16x8_t vb = r_odd_col ? b0 : b1;

        uint16_t rc[8], gc[8], bc[8];
        if (ccm_enable) {
            scale_ccm_neon_8(vr, vg, vb, sc, tBuf.lut_lin_r, tBuf.lut_lin_g, tBuf.lut_lin_b,
                             ccm, rc, gc, bc);
        } else {
            vst1q_u16(rc, vr);
            vst1q_u16(gc, vg);
            vst1q_u16(bc, vb);
        }
        for (uint32_t k = 0u; k < 8u; ++k) {
            dr[ox + k] = out_lut_r[rc[k]];
            dg[ox + k] = out_lut_g[gc[k]];
            db[ox + k] = out_lut_b[bc[k]];
        }
    }
#endif
    for (; ox < out_w; ++ox) {
        const uint32_t rx = static_cast<uint32_t>(qx_map[ox]) * 2u;
        const uint16_t r0 = row_r[rx], r1 = row_r[rx + 1u];
        const uint16_t b0 = row_b[rx], b1 = row_b[rx + 1u];
        const uint16_t rl = r_odd_col ? r1 : r0;
        const uint16_t gl = r_odd_col
            ? static_cast<uint16_t>((static_cast<uint32_t>(r0) + b1 + 1u) >> 1)
            : static_cast<uint16_t>((static_cast<uint32_t>(r1) + b0 + 1u) >> 1);
        const uint16_t bl = r_odd_col ? b0 : b1;
        if (ccm_enable) {
            apply_ccm_srgb_scalar(tBuf.lut_lin_r[rl], tBuf.lut_lin_g[gl], tBuf.lut_lin_b[bl],
                                  ccm, srgb_lut, dr[ox], dg[ox], db[ox]);
        } else {
            dr[ox] = out_lut_r[rl];
            dg[ox] = out_lut_g[gl];
            db[ox] = out_lut_b[bl];
        }
    }
}

// Convert two rows of planar sRGB8 (R0,G0,B0 and R1,G1,B1, length = out_w, even)
// into two NV12 Y rows (Y0, Y1) and one interleaved CbCr row (UV, length = out_w).
// BT.709 video-range ('420v', full_range == false):
//   Y  = 16  + (( 47*R + 157*G +  16*B + 128) >> 8)   [16..235]
//   Cb = 128 + ((-26*R -  86*G + 112*B + 128) >> 8)   [16..240]
//   Cr = 128 + ((112*R - 102*G -  10*B + 128) >> 8)   [16..240]
// BT.709 full-range ('420f', full_range == true):
//   Y  = clamp(0..255, ( 54*R + 183*G +  19*B + 128) >> 8)
//   Cb = clamp(0..255, 128 + ((-29*R -  99*G + 128*B + 128) >> 8))
//   Cr = clamp(0..255, 128 + ((128*R - 116*G -  12*B + 128) >> 8))
static void encode_rgb8_pair_to_nv12(const uint8_t *r0, const uint8_t *g0, const uint8_t *b0,
                                     const uint8_t *r1, const uint8_t *g1, const uint8_t *b1,
                                     uint32_t width,
                                     bool full_range,
                                     uint8_t *y0_out, uint8_t *y1_out, uint8_t *uv_out) {
    uint32_t x = 0;
#if TB376FC_HAVE_NEON
    const uint8x8_t c_yr = vdup_n_u8(full_range ? 54u : 47u);
    const uint8x8_t c_yg = vdup_n_u8(full_range ? 183u : 157u);
    const uint8x8_t c_yb = vdup_n_u8(full_range ? 19u : 16u);
    const uint16x8_t c_y128 = vdupq_n_u16(128u);
    const uint8x8_t c_yoff = vdup_n_u8(full_range ? 0u : 16u);
    const uint8x8_t c_ymin = vdup_n_u8(full_range ? 0u : 16u);
    const uint8x8_t c_ymax = vdup_n_u8(full_range ? 255u : 235u);

    const int16x4_t c_cbr4 = vdup_n_s16(full_range ? -29 : -26);
    const int16x4_t c_cbg4 = vdup_n_s16(full_range ? -99 : -86);
    const int16x4_t c_cbb4 = vdup_n_s16(full_range ? 128 : 112);
    const int16x4_t c_crr4 = vdup_n_s16(full_range ? 128 : 112);
    const int16x4_t c_crg4 = vdup_n_s16(full_range ? -116 : -102);
    const int16x4_t c_crb4 = vdup_n_s16(full_range ? -12 : -10);
    const int32x4_t c_c128_32 = vdupq_n_s32(128);
    const int16x8_t c_c128 = vdupq_n_s16(128);
    const uint8x8_t c_uvmin = vdup_n_u8(full_range ? 0u : 16u);
    const uint8x8_t c_uvmax = vdup_n_u8(full_range ? 255u : 240u);

    for (; x + 16u <= width; x += 16u) {
        // Row 0 & Row 1 Y (two 8-pixel halves)
        for (uint32_t half = 0; half < 2u; ++half) {
            const uint32_t o = x + half * 8u;
            const uint8x8_t vr0 = vld1_u8(r0 + o);
            const uint8x8_t vg0 = vld1_u8(g0 + o);
            const uint8x8_t vb0 = vld1_u8(b0 + o);
            uint16x8_t acc0 = vmlal_u8(c_y128, vr0, c_yr);
            acc0 = vmlal_u8(acc0, vg0, c_yg);
            acc0 = vmlal_u8(acc0, vb0, c_yb);
            uint8x8_t vy0 = vqadd_u8(vqshrn_n_u16(acc0, 8), c_yoff);
            vy0 = vmin_u8(vmax_u8(vy0, c_ymin), c_ymax);
            vst1_u8(y0_out + o, vy0);

            const uint8x8_t vr1 = vld1_u8(r1 + o);
            const uint8x8_t vg1 = vld1_u8(g1 + o);
            const uint8x8_t vb1 = vld1_u8(b1 + o);
            uint16x8_t acc1 = vmlal_u8(c_y128, vr1, c_yr);
            acc1 = vmlal_u8(acc1, vg1, c_yg);
            acc1 = vmlal_u8(acc1, vb1, c_yb);
            uint8x8_t vy1 = vqadd_u8(vqshrn_n_u16(acc1, 8), c_yoff);
            vy1 = vmin_u8(vmax_u8(vy1, c_ymin), c_ymax);
            vst1_u8(y1_out + o, vy1);
        }

        // 2x2 chroma averages for 8 UV pairs (16 horizontal pixels)
        const uint8x16_t vr0q = vld1q_u8(r0 + x);
        const uint8x16_t vr1q = vld1q_u8(r1 + x);
        const uint8x16_t vg0q = vld1q_u8(g0 + x);
        const uint8x16_t vg1q = vld1q_u8(g1 + x);
        const uint8x16_t vb0q = vld1q_u8(b0 + x);
        const uint8x16_t vb1q = vld1q_u8(b1 + x);

        const uint16x8_t r_sum = vaddq_u16(vpaddlq_u8(vr0q), vpaddlq_u8(vr1q));
        const uint16x8_t g_sum = vaddq_u16(vpaddlq_u8(vg0q), vpaddlq_u8(vg1q));
        const uint16x8_t b_sum = vaddq_u16(vpaddlq_u8(vb0q), vpaddlq_u8(vb1q));

        const int16x8_t r_avg = vreinterpretq_s16_u16(vrshrq_n_u16(r_sum, 2));
        const int16x8_t g_avg = vreinterpretq_s16_u16(vrshrq_n_u16(g_sum, 2));
        const int16x8_t b_avg = vreinterpretq_s16_u16(vrshrq_n_u16(b_sum, 2));

        const int16x4_t r_lo = vget_low_s16(r_avg), r_hi = vget_high_s16(r_avg);
        const int16x4_t g_lo = vget_low_s16(g_avg), g_hi = vget_high_s16(g_avg);
        const int16x4_t b_lo = vget_low_s16(b_avg), b_hi = vget_high_s16(b_avg);

        // Widen chroma MAC to int32x4_t: in full-range '420f', pure Red/Blue has
        // 128 + 255*128 = +32768 which overflows signed int16_t (+32767 -> -32768 -> 0!).
        int32x4_t cb_lo = vmlal_s16(c_c128_32, r_lo, c_cbr4);
        cb_lo = vmlal_s16(cb_lo, g_lo, c_cbg4);
        cb_lo = vmlal_s16(cb_lo, b_lo, c_cbb4);
        int32x4_t cb_hi = vmlal_s16(c_c128_32, r_hi, c_cbr4);
        cb_hi = vmlal_s16(cb_hi, g_hi, c_cbg4);
        cb_hi = vmlal_s16(cb_hi, b_hi, c_cbb4);
        const int16x8_t cb_v = vaddq_s16(vcombine_s16(vshrn_n_s32(cb_lo, 8), vshrn_n_s32(cb_hi, 8)), c_c128);
        const uint8x8_t cb8 = vmin_u8(vmax_u8(vqmovun_s16(cb_v), c_uvmin), c_uvmax);

        int32x4_t cr_lo = vmlal_s16(c_c128_32, r_lo, c_crr4);
        cr_lo = vmlal_s16(cr_lo, g_lo, c_crg4);
        cr_lo = vmlal_s16(cr_lo, b_lo, c_crb4);
        int32x4_t cr_hi = vmlal_s16(c_c128_32, r_hi, c_crr4);
        cr_hi = vmlal_s16(cr_hi, g_hi, c_crg4);
        cr_hi = vmlal_s16(cr_hi, b_hi, c_crb4);
        const int16x8_t cr_v = vaddq_s16(vcombine_s16(vshrn_n_s32(cr_lo, 8), vshrn_n_s32(cr_hi, 8)), c_c128);
        const uint8x8_t cr8 = vmin_u8(vmax_u8(vqmovun_s16(cr_v), c_uvmin), c_uvmax);

        uint8x8x2_t uv_pair;
        uv_pair.val[0] = cb8;
        uv_pair.val[1] = cr8;
        vst2_u8(uv_out + x, uv_pair);
    }
#endif

    for (; x + 2u <= width; x += 2u) {
        const int32_t R00 = r0[x], G00 = g0[x], B00 = b0[x];
        const int32_t R01 = r0[x + 1u], G01 = g0[x + 1u], B01 = b0[x + 1u];
        const int32_t R10 = r1[x], G10 = g1[x], B10 = b1[x];
        const int32_t R11 = r1[x + 1u], G11 = g1[x + 1u], B11 = b1[x + 1u];

        const int32_t Ra = (R00 + R01 + R10 + R11 + 2) >> 2;
        const int32_t Ga = (G00 + G01 + G10 + G11 + 2) >> 2;
        const int32_t Ba = (B00 + B01 + B10 + B11 + 2) >> 2;

        if (full_range) {
            y0_out[x]      = static_cast<uint8_t>(std::clamp((54 * R00 + 183 * G00 + 19 * B00 + 128) >> 8, 0, 255));
            y0_out[x + 1u] = static_cast<uint8_t>(std::clamp((54 * R01 + 183 * G01 + 19 * B01 + 128) >> 8, 0, 255));
            y1_out[x]      = static_cast<uint8_t>(std::clamp((54 * R10 + 183 * G10 + 19 * B10 + 128) >> 8, 0, 255));
            y1_out[x + 1u] = static_cast<uint8_t>(std::clamp((54 * R11 + 183 * G11 + 19 * B11 + 128) >> 8, 0, 255));
            const int32_t cb = 128 + ((-29 * Ra - 99 * Ga + 128 * Ba + 128) >> 8);
            const int32_t cr = 128 + ((128 * Ra - 116 * Ga - 12 * Ba + 128) >> 8);
            uv_out[x]      = static_cast<uint8_t>(std::clamp(cb, 0, 255));
            uv_out[x + 1u] = static_cast<uint8_t>(std::clamp(cr, 0, 255));
        } else {
            y0_out[x]      = clamp_y_video(16 + ((47 * R00 + 157 * G00 + 16 * B00 + 128) >> 8));
            y0_out[x + 1u] = clamp_y_video(16 + ((47 * R01 + 157 * G01 + 16 * B01 + 128) >> 8));
            y1_out[x]      = clamp_y_video(16 + ((47 * R10 + 157 * G10 + 16 * B10 + 128) >> 8));
            y1_out[x + 1u] = clamp_y_video(16 + ((47 * R11 + 157 * G11 + 16 * B11 + 128) >> 8));
            const int32_t cb = 128 + ((-26 * Ra - 86 * Ga + 112 * Ba + 128) >> 8);
            const int32_t cr = 128 + ((112 * Ra - 102 * Ga - 10 * Ba + 128) >> 8);
            uv_out[x]      = clamp_c_video(cb);
            uv_out[x + 1u] = clamp_c_video(cr);
        }
    }
}

static inline bool awb_pixel_valid(uint32_t r_lin, uint32_t g_lin, uint32_t b_lin) {
    // Exclude deep noise floor (while still converging in dim scenes g_lin=8..15),
    // near-saturated highlights (>= 900), and extreme chromatic outliers (>4:1 channel
    // imbalance) so vivid foliage/clothing/screens never pull Gray-World into green or
    // magenta casts while all real illuminants (2500K..9000K) remain cleanly accepted.
    if (g_lin <= 6u || r_lin < 3u || b_lin < 3u) return false;
    if (r_lin >= 900u || g_lin >= 900u || b_lin >= 900u) return false;
    if (r_lin * 4u < g_lin || r_lin > g_lin * 4u) return false;
    if (b_lin * 4u < g_lin || b_lin > g_lin * 4u) return false;
    return true;
}

static inline void accumulate_3a_stats(Tb376fcIspStats &stats,
                                       uint32_t ox, uint32_t oy,
                                       uint32_t out_w, uint32_t out_h,
                                       uint16_t r_lin, uint16_t g_lin, uint16_t b_lin,
                                       uint8_t y_val) {
    // Subsample every 4th pixel horizontally & every 2nd row for ultra-low overhead
    if ((ox & 3u) != 0u) return;

    if (awb_pixel_valid(r_lin, g_lin, b_lin)) {
        stats.sum_r += r_lin;
        stats.sum_g += g_lin;
        stats.sum_b += b_lin;
        stats.awb_samples += 1u;
    }

    if (y_val >= 228u) {
        stats.highlight_samples += 1u;
    }

    const bool in_center =
        (ox >= (out_w >> 2)) && (ox < (out_w - (out_w >> 2))) &&
        (oy >= (out_h >> 2)) && (oy < (out_h - (out_h >> 2)));
    if (in_center) {
        stats.sum_y_center += y_val;
        stats.center_samples += 1u;
    } else {
        stats.sum_y_outer += y_val;
        stats.outer_samples += 1u;
    }
}

static inline void accumulate_focus_pair(const uint8_t *y0,
                                         const uint8_t *y1,
                                         uint32_t out_w,
                                         Tb376fcIspStats &stats) {
    const uint32_t x_lo = out_w >> 2u;
    const uint32_t x_hi_raw = out_w - x_lo;
    if (x_hi_raw <= x_lo + 2u) return;
    const uint32_t x_hi = x_hi_raw - 2u;
    uint32_t x = x_lo;
    uint64_t row_energy = 0ULL;
#if TB376FC_HAVE_NEON
    const uint8x16_t vcore = vdupq_n_u8(2u);
    uint32x4_t acc = vdupq_n_u32(0u);
    for (; x + 16u <= x_hi; x += 16u) {
        const uint8x16_t v0  = vld1q_u8(y0 + x);
        const uint8x16_t v0r = vld1q_u8(y0 + x + 2u);
        const uint8x16_t v1  = vld1q_u8(y1 + x);
        // Soft-core +/-2 LSB sensor shot noise to zero before squaring (bit-exact with scalar).
        const uint8x16_t gx  = vqsubq_u8(vabdq_u8(v0r, v0), vcore);
        const uint8x16_t gy  = vqsubq_u8(vabdq_u8(v1, v0), vcore);
        acc = vpadalq_u16(acc, vmull_u8(vget_low_u8(gx),  vget_low_u8(gx)));
        acc = vpadalq_u16(acc, vmull_u8(vget_high_u8(gx), vget_high_u8(gx)));
        acc = vpadalq_u16(acc, vmull_u8(vget_low_u8(gy),  vget_low_u8(gy)));
        acc = vpadalq_u16(acc, vmull_u8(vget_high_u8(gy), vget_high_u8(gy)));
    }
    const uint64x2_t acc64 = vpaddlq_u32(acc);
    row_energy += vgetq_lane_u64(acc64, 0) + vgetq_lane_u64(acc64, 1);
#endif
    for (; x < x_hi; ++x) {
        const uint32_t c = y0[x];
        const uint32_t r = y0[x + 2u];
        const uint32_t d = y1[x];
        const uint32_t gx_raw = (r >= c) ? (r - c) : (c - r);
        const uint32_t gy_raw = (d >= c) ? (d - c) : (c - d);
        const uint32_t gx = (gx_raw > 2u) ? (gx_raw - 2u) : 0u;
        const uint32_t gy = (gy_raw > 2u) ? (gy_raw - 2u) : 0u;
        row_energy += static_cast<uint64_t>(gx * gx + gy * gy);
    }
    stats.focus_energy += row_energy;
    stats.focus_samples += (x_hi - x_lo);
}

static void finalize_focus_score(Tb376fcIspStats &stats, bool full_range) {
    if (stats.focus_samples == 0u) {
        stats.focus_score = 0u;
        return;
    }
    uint64_t avg_y = (stats.center_samples > 0u)
        ? (stats.sum_y_center / static_cast<uint64_t>(stats.center_samples))
        : static_cast<uint64_t>(stats.mean_luma);
    if (avg_y < 16ULL) avg_y = 16ULL;
    // Normalize full-range ('420f', [0..255]) squared gradient energy onto video-range
    // ('420v', [16..235]) scale by (219/255)^2 = 47961/65025 so AF scores stay invariant
    // across '420v' <-> '420f' transitions (FaceTime / Camera.app / Code Scanner).
    uint64_t energy = stats.focus_energy;
    if (full_range) {
        const uint64_t q = energy / 65025ULL;
        const uint64_t r = energy % 65025ULL;
        energy = q * 47961ULL + (r * 47961ULL + 32512ULL) / 65025ULL;
    }
    const uint64_t denom = static_cast<uint64_t>(stats.focus_samples) * avg_y * avg_y;
    const uint64_t num = (energy > (UINT64_MAX / 256ULL))
        ? UINT64_MAX
        : (energy * 256ULL);
    const uint64_t score = (denom > 0ULL) ? (num / denom) : 0ULL;
    stats.focus_score = static_cast<uint32_t>(std::min<uint64_t>(score, UINT32_MAX));
}

static void finalize_highlight_stats(Tb376fcIspStats &stats) {
    const uint64_t total = static_cast<uint64_t>(stats.center_samples) +
                           static_cast<uint64_t>(stats.outer_samples);
    if (total > 0ULL) {
        const uint64_t pm = (static_cast<uint64_t>(stats.highlight_samples) * 1000ULL + total / 2ULL) / total;
        stats.highlight_permille = static_cast<uint16_t>(std::min<uint64_t>(pm, 1000ULL));
    } else {
        stats.highlight_permille = 0u;
    }
}

static void finalize_stats(Tb376fcIspStats &stats, bool full_range) {
    // Center-weighted mean luma: 3x center + 1x outer
    const uint64_t num = stats.sum_y_center * 3ULL + stats.sum_y_outer;
    const uint64_t den = static_cast<uint64_t>(stats.center_samples) * 3ULL +
                         static_cast<uint64_t>(stats.outer_samples);
    if (den > 0ULL) {
        stats.mean_luma = clamp_y_video(static_cast<int32_t>((num + den / 2ULL) / den));
    } else {
        stats.mean_luma = 16u;
    }
    finalize_highlight_stats(stats);
    finalize_focus_score(stats, full_range);
}

// Malvar-He-Cutler 5x5 gradient-corrected linear demosaic at pixel (x, y)
// using a 5-row sliding window (row pointers r_m2, r_m1, r_0, r_p1, r_p2).
static inline void malvar_5x5_pixel(Tb376fcBayerOrder order,
                                    uint32_t x, uint32_t y, uint32_t w,
                                    const uint16_t *rm2, const uint16_t *rm1,
                                    const uint16_t *r0,  const uint16_t *rp1,
                                    const uint16_t *rp2,
                                    uint16_t &out_r, uint16_t &out_g, uint16_t &out_b) {
    const uint32_t xm2 = (x >= 2u) ? (x - 2u) : 0u;
    const uint32_t xm1 = (x >= 1u) ? (x - 1u) : 0u;
    const uint32_t xp1 = (x + 1u < w) ? (x + 1u) : (w - 1u);
    const uint32_t xp2 = (x + 2u < w) ? (x + 2u) : (w - 1u);

    const int32_t c    = r0[x];
    const int32_t n1   = rm1[x], s1 = rp1[x], w1 = r0[xm1], e1 = r0[xp1];
    const int32_t n2   = rm2[x], s2 = rp2[x], w2 = r0[xm2], e2 = r0[xp2];
    const int32_t nw   = rm1[xm1], ne = rm1[xp1], sw = rp1[xm1], se = rp1[xp1];

    const uint8_t ph = bayer_color_at(order, x, y);
    if (ph == 0u || ph == 3u) {
        // At R (0) or B (3) site:
        // G at R/B: (4*C + 2*(N1+S1+W1+E1) - (N2+S2+W2+E2)) / 8
        const int32_t g_val = (4 * c + 2 * (n1 + s1 + w1 + e1) - (n2 + s2 + w2 + e2) + 4) >> 3;
        // Opposite chroma (B at R, or R at B):
        // (6*C + 2*(NW+NE+SW+SE) - 3/2*(N2+S2+W2+E2)) / 8
        // = (12*C + 4*(NW+NE+SW+SE) - 3*(N2+S2+W2+E2) + 8) >> 4
        const int32_t opp_val = (12 * c + 4 * (nw + ne + sw + se) - 3 * (n2 + s2 + w2 + e2) + 8) >> 4;
        if (ph == 0u) {
            out_r = clamp10(c);
            out_g = clamp10(g_val);
            out_b = clamp10(opp_val);
        } else {
            out_r = clamp10(opp_val);
            out_g = clamp10(g_val);
            out_b = clamp10(c);
        }
    } else {
        // At Gr (1: R is horizontal W1/E1, B is vertical N1/S1) or
        // Gb (2: B is horizontal W1/E1, R is vertical N1/S1):
        // Horiz channel: (5*C + 4*(W1+E1) - (W2+E2+NW+NE+SW+SE) + 1/2*(N2+S2)) / 8
        //              = (10*C + 8*(W1+E1) - 2*(W2+E2+NW+NE+SW+SE) + (N2+S2) + 8) >> 4
        const int32_t h_val = (10 * c + 8 * (w1 + e1) - 2 * (w2 + e2 + nw + ne + sw + se) + (n2 + s2) + 8) >> 4;
        // Vert channel: (10*C + 8*(N1+S1) - 2*(N2+S2+NW+NE+SW+SE) + (W2+E2) + 8) >> 4
        const int32_t v_val = (10 * c + 8 * (n1 + s1) - 2 * (n2 + s2 + nw + ne + sw + se) + (w2 + e2) + 8) >> 4;
        if (ph == 1u) {
            out_r = clamp10(h_val);
            out_g = clamp10(c);
            out_b = clamp10(v_val);
        } else {
            out_r = clamp10(v_val);
            out_g = clamp10(c);
            out_b = clamp10(h_val);
        }
    }
}

// Full-resolution 2x2 sliding Bayer-window demosaic (0-LSB bit-exact match with Metal fullres kernel).
// Uses parity-preserving border mirror (rx-1 / ry-1) on the final edge pixel so every 2x2 window
// always contains exactly {1 R, 1 Gr, 1 Gb, 1 B} with exact native 4K Green at all G sites.
static inline void fullres_2x2_pixel(Tb376fcBayerOrder order,
                                     uint32_t rx, uint32_t ry, uint32_t raw_w,
                                     const uint16_t *rr0,
                                     const uint16_t *rr1,
                                     uint16_t &out_r, uint16_t &out_g, uint16_t &out_b) {
    const uint32_t rx1 = (rx + 1u < raw_w) ? (rx + 1u) : (rx - 1u);
    const uint32_t px00 = rr0[rx];
    const uint32_t px10 = rr0[rx1];
    const uint32_t px01 = rr1[rx];
    const uint32_t px11 = rr1[rx1];

    const uint16_t g_avg = static_cast<uint16_t>((px10 + px01 + 1u) >> 1u);
    const uint32_t ph = (((ry & 1u) << 1u) | (rx & 1u)) ^ static_cast<uint32_t>(order);
    if (ph == 0u) {
        out_r = static_cast<uint16_t>(px00);
        out_g = g_avg;
        out_b = static_cast<uint16_t>(px11);
    } else if (ph == 1u) {
        out_r = static_cast<uint16_t>(px10);
        out_g = static_cast<uint16_t>(px00);
        out_b = static_cast<uint16_t>(px01);
    } else if (ph == 2u) {
        out_r = static_cast<uint16_t>(px01);
        out_g = static_cast<uint16_t>(px00);
        out_b = static_cast<uint16_t>(px10);
    } else {
        out_r = static_cast<uint16_t>(px11);
        out_g = g_avg;
        out_b = static_cast<uint16_t>(px00);
    }
}

static inline bool isp_wants_fullres_gpu(const Tb376fcIspParams &p) {
    if (p.demosaic_mode == TB376FC_DEMOSAIC_FULLRES_2X2) {
        return true;
    }
    return (p.demosaic_mode == TB376FC_DEMOSAIC_AUTO) &&
           (p.out_width > (p.raw_width / 2u) || p.out_height > (p.raw_height / 2u));
}

} // namespace

extern "C" {

bool tb376fc_cam_compute_nv12_pool_budget(uint32_t out_width,
                                          uint32_t out_height,
                                          Tb376fcCamNv12PoolBudget *out_budget) {
    if (!out_budget) return false;
    std::memset(out_budget, 0, sizeof(*out_budget));
    if (out_width < 4u || out_height < 2u ||
        (out_width & 1u) != 0u || (out_height & 1u) != 0u ||
        out_width > 16384u || out_height > 16384u) {
        return false;
    }
    const uint32_t stride = (out_width + 63u) & ~63u;
    const uint64_t y_bytes = static_cast<uint64_t>(stride) * static_cast<uint64_t>(out_height);
    const uint64_t uv_bytes = static_cast<uint64_t>(stride) * static_cast<uint64_t>(out_height / 2u);
    const uint64_t surf_bytes = y_bytes + uv_bytes;
    if (surf_bytes == 0ULL) {
        return false;
    }

    out_budget->y_stride = stride;
    out_budget->uv_stride = stride;
    out_budget->surface_bytes = surf_bytes;

    if (surf_bytes <= TB376FC_CAM_POOL_HD_SURFACE_LIMIT) {
        // <=1080p streams preserve exact existing 8..14 buffer pool (4-frame retain, 10 free headroom).
        out_budget->min_buffers = 8u;
        out_budget->max_buffers = 14u;
        out_budget->retain_depth = 4u;
        out_budget->bp_pin_threshold = 4u;
        return true;
    }

    // High-res / 4K streams cap total IOSurface footprint strictly <= 64 MiB GPU/Jetsam budget.
    const uint64_t fit = static_cast<uint64_t>(TB376FC_CAM_POOL_MAX_BYTES) / surf_bytes;
    const uint32_t max_bufs = static_cast<uint32_t>(std::clamp<uint64_t>(fit, 3ULL, 14ULL));
    const uint32_t min_bufs = std::clamp<uint32_t>((max_bufs > 2u) ? (max_bufs - 1u) : 2u, 2u, 8u);
    const uint32_t retain = std::clamp<uint32_t>(max_bufs / 2u, 1u, 4u);
    out_budget->min_buffers = min_bufs;
    out_budget->max_buffers = max_bufs;
    out_budget->retain_depth = retain;
    out_budget->bp_pin_threshold = retain;
    return true;
}

Tb376fcIspFullresCrop tb376fc_isp_compute_fullres_crop(uint32_t raw_width,
                                                       uint32_t raw_height,
                                                       uint32_t out_width,
                                                       uint32_t out_height) {
    const uint32_t rw_even = raw_width & ~1u;
    const uint32_t rh_even = raw_height & ~1u;
    Tb376fcIspFullresCrop c{0u, 0u, rw_even, rh_even};
    if (out_width == 0u || out_height == 0u || rw_even < 2u || rh_even < 2u) {
        return c;
    }

    // 1. Exact 1:1 Bayer-phase-preserving center-crop when source is within ~16% of output
    //    (e.g., Rear OV13B10 4208x2368 -> 3840x2160 4K: rx=184, ry=104, rw=3840, rh=2160;
    //     4208x3120 -> 4032x3024: rx=88, ry=48, rw=4032, rh=3024; 1:1 raw==out: rx=0, ry=0).
    if (rw_even >= out_width && rh_even >= out_height &&
        static_cast<uint64_t>(rw_even) * 100ULL <= static_cast<uint64_t>(out_width) * 116ULL &&
        static_cast<uint64_t>(rh_even) * 100ULL <= static_cast<uint64_t>(out_height) * 116ULL) {
        c.rw = out_width & ~1u;
        c.rh = out_height & ~1u;
        c.rx = ((rw_even - c.rw) >> 1u) & ~1u;
        c.ry = ((rh_even - c.rh) >> 1u) & ~1u;
        return c;
    }

    // 2. Otherwise aspect-preserving even-aligned center-crop for 1:1 square pixels.
    const uint64_t lhs = static_cast<uint64_t>(rw_even) * static_cast<uint64_t>(out_height);
    const uint64_t rhs = static_cast<uint64_t>(rh_even) * static_cast<uint64_t>(out_width);
    if (lhs < rhs) {
        uint32_t target_rh = static_cast<uint32_t>((lhs + (out_width / 2u)) / out_width) & ~1u;
        if (target_rh < 2u) target_rh = 2u;
        if (target_rh > rh_even) target_rh = rh_even;
        c.rw = rw_even;
        c.rh = target_rh;
        c.rx = 0u;
        c.ry = ((rh_even - target_rh) >> 1u) & ~1u;
    } else if (lhs > rhs) {
        uint32_t target_rw = static_cast<uint32_t>((rhs + (out_height / 2u)) / out_height) & ~1u;
        if (target_rw < 2u) target_rw = 2u;
        if (target_rw > rw_even) target_rw = rw_even;
        c.rw = target_rw;
        c.rh = rh_even;
        c.rx = ((rw_even - target_rw) >> 1u) & ~1u;
        c.ry = 0u;
    }
    return c;
}

Tb376fcIspQuadCrop tb376fc_isp_compute_quad_crop(uint32_t raw_width,
                                                 uint32_t raw_height,
                                                 uint32_t out_width,
                                                 uint32_t out_height) {
    const uint32_t quad_w = raw_width >> 1u;
    const uint32_t quad_h = raw_height >> 1u;
    Tb376fcIspQuadCrop c{0u, 0u, quad_w, quad_h};
    if (out_width == 0u || out_height == 0u || quad_w == 0u || quad_h == 0u) {
        return c;
    }

    // 1. Exact 1:1 center-crop when source quads are within 12.5% of output dimensions
    //    (e.g., Rear OV13B10 2104x1184 -> 1920x1080: qx=92, qy=52, 91.3% FOV,
    //     hits zero-aliasing 1:1 NEON demosaic_quad_row_1to1 fast path!).
    if (quad_w >= out_width && quad_h >= out_height &&
        static_cast<uint64_t>(quad_w) * 8ULL <= static_cast<uint64_t>(out_width) * 9ULL &&
        static_cast<uint64_t>(quad_h) * 8ULL <= static_cast<uint64_t>(out_height) * 9ULL) {
        c.qw = out_width;
        c.qh = out_height;
        c.qx = (quad_w - out_width) >> 1u;
        c.qy = (quad_h - out_height) >> 1u;
        return c;
    }

    // 2. Otherwise aspect-preserving center-crop for 1:1 square pixels
    //    (e.g., Front GC08A8 1632x1224 4:3 -> 1280x720 16:9: qw=1632, qh=918, qy=153).
    const uint64_t lhs = static_cast<uint64_t>(quad_w) * static_cast<uint64_t>(out_height);
    const uint64_t rhs = static_cast<uint64_t>(quad_h) * static_cast<uint64_t>(out_width);
    if (lhs < rhs) {
        uint32_t target_qh = static_cast<uint32_t>((lhs + (out_width / 2u)) / out_width);
        if (target_qh < 1u) target_qh = 1u;
        if (target_qh > quad_h) target_qh = quad_h;
        c.qw = quad_w;
        c.qh = target_qh;
        c.qx = 0u;
        c.qy = (quad_h - target_qh) >> 1u;
    } else if (lhs > rhs) {
        uint32_t target_qw = static_cast<uint32_t>((rhs + (out_height / 2u)) / out_height);
        if (target_qw < 1u) target_qw = 1u;
        if (target_qw > quad_w) target_qw = quad_w;
        c.qw = target_qw;
        c.qh = quad_h;
        c.qx = (quad_w - target_qw) >> 1u;
        c.qy = 0u;
    }
    return c;
}

void tb376fc_isp_init_tables(void) {
    std::call_once(g_srgb_once, build_srgb_lut_once);
}

const uint8_t *tb376fc_isp_srgb_lut(void) {
    tb376fc_isp_init_tables();
    return g_srgb_lut;
}

bool tb376fc_isp_unpack_raw10_row(const uint8_t *raw_row,
                                  size_t raw_bytes,
                                  uint16_t *out_pixels,
                                  uint32_t width) {
    if (!raw_row || !out_pixels || width == 0u || (width & 3u) != 0u) {
        return false;
    }
    const size_t needed = (static_cast<size_t>(width) / 4u) * 5u;
    if (raw_bytes < needed) {
        return false;
    }
    Tb376fcIspParams p{};
    p.raw_packing = TB376FC_ISP_RAW_MIPI10;
    p.black_level = 0u;
    unpack_row_bl_span(p, raw_row, raw_bytes, 0u, width, out_pixels);
    return true;
}

bool tb376fc_isp_pack_raw10_row(const uint16_t *in_pixels,
                                uint32_t width,
                                uint8_t *raw_row,
                                size_t raw_bytes) {
    if (!in_pixels || !raw_row || width == 0u || (width & 3u) != 0u) {
        return false;
    }
    const size_t needed = (static_cast<size_t>(width) / 4u) * 5u;
    if (raw_bytes < needed) {
        return false;
    }
    for (uint32_t px = 0u, bi = 0u; px < width; px += 4u, bi += 5u) {
        const uint16_t p0 = in_pixels[px + 0u] & 0x03ffu;
        const uint16_t p1 = in_pixels[px + 1u] & 0x03ffu;
        const uint16_t p2 = in_pixels[px + 2u] & 0x03ffu;
        const uint16_t p3 = in_pixels[px + 3u] & 0x03ffu;
        raw_row[bi + 0u] = static_cast<uint8_t>(p0 >> 2);
        raw_row[bi + 1u] = static_cast<uint8_t>(p1 >> 2);
        raw_row[bi + 2u] = static_cast<uint8_t>(p2 >> 2);
        raw_row[bi + 3u] = static_cast<uint8_t>(p3 >> 2);
        raw_row[bi + 4u] = static_cast<uint8_t>(
            ((p0 & 3u) << 0u) |
            ((p1 & 3u) << 2u) |
            ((p2 & 3u) << 4u) |
            ((p3 & 3u) << 6u));
    }
    return true;
}

size_t tb376fc_isp_expected_raw_copy_bytes(uint32_t raw_frame_bytes,
                                           uint32_t raw_stride,
                                           uint32_t raw_height,
                                           size_t fallback_bytes) {
    const uint64_t geom64 = static_cast<uint64_t>(raw_stride) * static_cast<uint64_t>(raw_height);
    const size_t geom = (geom64 <= static_cast<uint64_t>(SIZE_MAX))
        ? static_cast<size_t>(geom64)
        : static_cast<size_t>(SIZE_MAX);
    const size_t declared = static_cast<size_t>(raw_frame_bytes);
    const size_t best = (declared >= geom) ? declared : geom;
    return (best > 0u) ? best : fallback_bytes;
}

size_t tb376fc_isp_prefault_buffer(uint8_t *buf,
                                   size_t bytes,
                                   size_t page_bytes) {
    if (!buf || bytes == 0u) {
        return 0u;
    }
    const size_t stride = (page_bytes > 0u)
        ? page_bytes
        : static_cast<size_t>(TB376FC_ISP_PREFAULT_DEFAULT_PAGE_BYTES);
    volatile uint8_t *vp = buf;
    size_t touched = 0u;
    size_t off = 0u;
    for (;;) {
        vp[off] = 0u;
        touched += 1u;
        if (stride >= (bytes - off)) {
            break;
        }
        off += stride;
    }
    if (off < bytes - 1u) {
        const uintptr_t last_page = reinterpret_cast<uintptr_t>(buf + (bytes - 1u)) / stride;
        const uintptr_t prev_page = reinterpret_cast<uintptr_t>(buf + off) / stride;
        if (last_page != prev_page) {
            vp[bytes - 1u] = 0u;
            touched += 1u;
        }
    }
    return touched;
}

void tb376fc_isp_stripe_byte_range(size_t total_bytes,
                                   size_t stripe_idx,
                                   size_t num_stripes,
                                   size_t *out_start,
                                   size_t *out_end) {
    if (!out_start || !out_end) return;
    if (total_bytes == 0u || num_stripes == 0u || stripe_idx >= num_stripes) {
        *out_start = 0u;
        *out_end = 0u;
        return;
    }
    if (num_stripes == 1u || total_bytes < 4096u) {
        *out_start = (stripe_idx == 0u) ? 0u : total_bytes;
        *out_end = total_bytes;
        return;
    }
    const size_t chunk = ((total_bytes / num_stripes) + 63u) & ~size_t(63u);
    const size_t start = (stripe_idx * chunk < total_bytes) ? (stripe_idx * chunk) : total_bytes;
    size_t end = total_bytes;
    if (stripe_idx + 1u < num_stripes) {
        const size_t next = (stripe_idx + 1u) * chunk;
        end = (next < total_bytes) ? next : total_bytes;
    }
    *out_start = start;
    *out_end = end;
}

void tb376fc_isp_copy_raw_parallel(uint8_t *dst,
                                   const uint8_t *src,
                                   size_t total_bytes) {
    if (!dst || !src || total_bytes == 0u || dst == src) return;
    if (total_bytes < 65536u) {
        std::memcpy(dst, src, total_bytes);
        return;
    }
    static constexpr size_t kCopyStripes = 4u;
#if defined(__APPLE__)
    struct CopyCtx {
        uint8_t *dst;
        const uint8_t *src;
        size_t total_bytes;
    };
    CopyCtx cctx{dst, src, total_bytes};
    auto copy_trampoline = [](void *vctx, size_t si) {
        auto *c = static_cast<CopyCtx *>(vctx);
        size_t s = 0u, e = 0u;
        tb376fc_isp_stripe_byte_range(c->total_bytes, si, kCopyStripes, &s, &e);
        if (e > s) {
            std::memcpy(c->dst + s, c->src + s, e - s);
        }
    };
    dispatch_queue_t q = dispatch_get_global_queue(QOS_CLASS_USER_INTERACTIVE, 0);
    dispatch_apply_f(kCopyStripes, q, &cctx, copy_trampoline);
#else
    for (size_t si = 0u; si < kCopyStripes; ++si) {
        size_t s = 0u, e = 0u;
        tb376fc_isp_stripe_byte_range(total_bytes, si, kCopyStripes, &s, &e);
        if (e > s) {
            std::memcpy(dst + s, src + s, e - s);
        }
    }
#endif
}

int tb376fc_isp_raw10_to_nv12(const Tb376fcIspParams *params,
                              const uint8_t *raw_buf,
                              size_t raw_buf_bytes,
                              uint8_t *y_plane,
                              size_t y_plane_bytes,
                              uint8_t *uv_plane,
                              size_t uv_plane_bytes,
                              Tb376fcIspStats *out_stats) {
    if (!params || !raw_buf || !y_plane || !uv_plane) return -1;
    const Tb376fcIspParams &p = *params;
    if (p.raw_width < 4u || p.raw_height < 4u || (p.raw_width & 3u) != 0u || (p.raw_height & 1u) != 0u) {
        return -2;
    }
    if (p.out_width < 2u || p.out_height < 2u || (p.out_width & 1u) != 0u || (p.out_height & 1u) != 0u) {
        return -3;
    }
    const size_t min_raw_row = (p.raw_packing == TB376FC_ISP_RAW_PLAIN16)
        ? (static_cast<size_t>(p.raw_width) * 2u)
        : ((static_cast<size_t>(p.raw_width) / 4u) * 5u);
    if (p.raw_stride < min_raw_row) return -4;
    if (static_cast<size_t>(p.raw_stride) * static_cast<size_t>(p.raw_height) > raw_buf_bytes) {
        return -5;
    }
    if (p.y_stride < p.out_width || p.uv_stride < p.out_width) return -6;
    if (static_cast<size_t>(p.y_stride) * static_cast<size_t>(p.out_height) > y_plane_bytes) {
        return -7;
    }
    if (static_cast<size_t>(p.uv_stride) * static_cast<size_t>(p.out_height / 2u) > uv_plane_bytes) {
        return -8;
    }

    tb376fc_isp_init_tables();
    const uint8_t *lut = g_srgb_lut;
    const ChannelScaleQ12 sc = compute_channel_scales(p);

    Tb376fcIspStats stats{};
    stats.used_neon = TB376FC_HAVE_NEON ? 1u : 0u;

    const bool use_fullres_2x2 = (p.demosaic_mode == TB376FC_DEMOSAIC_FULLRES_2X2);
    const bool use_malvar = !use_fullres_2x2 &&
        ((p.demosaic_mode == TB376FC_DEMOSAIC_MALVAR_5X5) ||
         (p.demosaic_mode == TB376FC_DEMOSAIC_AUTO &&
          (p.out_width > p.raw_width / 2u || p.out_height > p.raw_height / 2u)));
    const bool use_fullres = use_fullres_2x2 || use_malvar;
    stats.used_malvar = use_malvar ? 1u : 0u;

    IspThreadScratch &scBuf = g_isp_scratch;
    scBuf.prepare_luts(lut, sc);

    if (!use_fullres) {
        // Zero-malloc, L1-LUT + 4-stripe P-core parallel NEON 2x2 Bayer Quad Demosaic
        // with aspect-preserving / 1:1 Bayer-phase-preserving quad center-crop.
        const Tb376fcIspQuadCrop crop = tb376fc_isp_compute_quad_crop(
            p.raw_width, p.raw_height, p.out_width, p.out_height);
        const bool is_1to1 = (p.out_width == crop.qw);
        const uint32_t raw_col_off = crop.qx * 2u;
        const bool want_stats = (out_stats != nullptr);
        const uint32_t unpack_start = (raw_col_off & ~3u);
        const uint32_t unpack_end = std::min<uint32_t>(p.raw_width, ((raw_col_off + crop.qw * 2u + 3u) & ~3u));
        const uint32_t unpack_count = (unpack_end > unpack_start) ? (unpack_end - unpack_start) : p.raw_width;

        auto run_quad_stripe = [&](uint32_t oy_begin, uint32_t oy_end, Tb376fcIspStats *st_out) {
            IspThreadScratch &tBuf = g_isp_scratch;
            tBuf.prepare_luts(lut, sc);
            tBuf.prepare_quad_buffers(p.raw_width, p.out_width, crop.qx, crop.qw, p.mirror_x);

            uint8_t *r0 = tBuf.r0.data(), *g0 = tBuf.g0.data(), *b0 = tBuf.b0.data();
            uint8_t *r1 = tBuf.r1.data(), *g1 = tBuf.g1.data(), *b1 = tBuf.b1.data();
            uint16_t *row_even = tBuf.row_even.data();
            uint16_t *row_odd = tBuf.row_odd.data();
            const uint16_t *qx_map = tBuf.qx_map.data();

            uint32_t cached_qy = UINT32_MAX;
            auto demosaic_quad_row = [&](uint32_t oy, uint8_t *dr, uint8_t *dg, uint8_t *db, bool collect_awb) {
                const uint32_t eff_oy = p.flip_y ? (p.out_height - 1u - oy) : oy;
                const uint32_t qy = crop.qy + static_cast<uint32_t>((static_cast<uint64_t>(eff_oy) * crop.qh) / p.out_height);
                if (qy != cached_qy) {
                    const uint32_t ry0 = qy * 2u;
                    const uint32_t ry1 = ry0 + 1u;
                    unpack_row_bl_span(p, raw_buf + static_cast<size_t>(ry0) * p.raw_stride, p.raw_stride, unpack_start, unpack_count, row_even);
                    unpack_row_bl_span(p, raw_buf + static_cast<size_t>(ry1) * p.raw_stride, p.raw_stride, unpack_start, unpack_count, row_odd);
                    cached_qy = qy;
                }
                if (is_1to1) {
                    const uint16_t *ev_crop = row_even + raw_col_off;
                    const uint16_t *od_crop = row_odd + raw_col_off;
                    demosaic_quad_row_1to1(ev_crop, od_crop, p.bayer_order, p.out_width, p.mirror_x,
                                           p.ccm_enable, p.ccm_q10, sc, lut, tBuf, dr, dg, db);
                } else {
                    demosaic_quad_row_scaled(row_even, row_odd, p.bayer_order, qx_map, p.out_width,
                                             p.ccm_enable, p.ccm_q10, sc, lut, tBuf, dr, dg, db);
                }
                if (collect_awb && st_out) {
                    // Sparse 3A subsampling (every 8th row x every 8th col) keeps AWB/AE identical at <0.1 ms/frame.
                    for (uint32_t ox = 0u; ox < p.out_width; ox += 8u) {
                        const uint32_t rx = static_cast<uint32_t>(qx_map[ox]) * 2u;
                        uint16_t rl = 0u, gl = 0u, bl = 0u;
                        quad_to_rgb10(p.bayer_order, row_even[rx], row_even[rx + 1u], row_odd[rx], row_odd[rx + 1u], rl, gl, bl);
                        const uint16_t rn = tBuf.lut_neutral[rl];
                        const uint16_t gn = tBuf.lut_neutral[gl];
                        const uint16_t bn = tBuf.lut_neutral[bl];
                        const uint8_t yv = clamp_y_video(16 + ((47 * dr[ox] + 157 * dg[ox] + 16 * db[ox] + 128) >> 8));
                        accumulate_3a_stats(*st_out, ox, oy, p.out_width, p.out_height, rn, gn, bn, yv);
                    }
                }
            };

            const uint32_t y_roi_lo = p.out_height >> 2u;
            const uint32_t y_roi_hi = p.out_height - y_roi_lo;
            for (uint32_t oy = oy_begin; oy < oy_end; oy += 2u) {
                const bool sample_row = want_stats && ((oy & 7u) == 0u);
                demosaic_quad_row(oy,      r0, g0, b0, sample_row);
                demosaic_quad_row(oy + 1u, r1, g1, b1, false);
                uint8_t *y0_ptr = y_plane + static_cast<size_t>(oy) * p.y_stride;
                uint8_t *y1_ptr = y_plane + static_cast<size_t>(oy + 1u) * p.y_stride;
                encode_rgb8_pair_to_nv12(
                    r0, g0, b0,
                    r1, g1, b1,
                    p.out_width,
                    p.full_range,
                    y0_ptr,
                    y1_ptr,
                    uv_plane + static_cast<size_t>(oy / 2u) * p.uv_stride);
                if (st_out && ((oy & 3u) == 0u) && oy >= y_roi_lo && oy < y_roi_hi) {
                    accumulate_focus_pair(y0_ptr, y1_ptr, p.out_width, *st_out);
                }
            }
        };

#if defined(__APPLE__)
        if (p.out_height >= 256u) {
            static constexpr size_t kStripes = 4u;
            const uint32_t totalPairs = p.out_height / 2u;
            Tb376fcIspStats partial[kStripes] = {};
            struct StripeCtx {
                decltype(run_quad_stripe) *fn;
                uint32_t totalPairs;
                bool wantStats;
                Tb376fcIspStats *partial;
            };
            StripeCtx sctx{&run_quad_stripe, totalPairs, want_stats, partial};
            auto trampoline = [](void *vctx, size_t si) {
                auto *c = static_cast<StripeCtx *>(vctx);
                const uint32_t oy0 = static_cast<uint32_t>((si * c->totalPairs) / kStripes) * 2u;
                const uint32_t oy1 = static_cast<uint32_t>(((si + 1u) * c->totalPairs) / kStripes) * 2u;
                (*(c->fn))(oy0, oy1, c->wantStats ? &c->partial[si] : nullptr);
            };
            dispatch_queue_t q = dispatch_get_global_queue(QOS_CLASS_USER_INTERACTIVE, 0);
            dispatch_apply_f(kStripes, q, &sctx, trampoline);
            if (want_stats) {
                for (size_t si = 0u; si < kStripes; ++si) {
                    stats.sum_r += partial[si].sum_r;
                    stats.sum_g += partial[si].sum_g;
                    stats.sum_b += partial[si].sum_b;
                    stats.awb_samples += partial[si].awb_samples;
                    stats.sum_y_center += partial[si].sum_y_center;
                    stats.center_samples += partial[si].center_samples;
                    stats.sum_y_outer += partial[si].sum_y_outer;
                    stats.outer_samples += partial[si].outer_samples;
                    stats.focus_energy += partial[si].focus_energy;
                    stats.focus_samples += partial[si].focus_samples;
                    stats.highlight_samples += partial[si].highlight_samples;
                }
            }
        } else
#endif
        {
            run_quad_stripe(0u, p.out_height, want_stats ? &stats : nullptr);
        }
    } else {
        // Full-Resolution 4-Stripe Parallel Demosaic (Malvar 5x5 or 2x2 sliding Bayer window)
        // with Bayer-phase-preserving full-res center-crop (1:1 for 4208x2368 -> 3840x2160 4K).
        const Tb376fcIspFullresCrop fcrop = tb376fc_isp_compute_fullres_crop(
            p.raw_width, p.raw_height, p.out_width, p.out_height);
        const bool want_stats = (out_stats != nullptr);
        std::vector<uint32_t> rx_map(p.out_width);
        for (uint32_t ox = 0u; ox < p.out_width; ++ox) {
            const uint32_t eff_ox = p.mirror_x ? (p.out_width - 1u - ox) : ox;
            rx_map[ox] = fcrop.rx + static_cast<uint32_t>((static_cast<uint64_t>(eff_ox) * fcrop.rw) / p.out_width);
        }
        const uint32_t pad_cols = use_fullres_2x2 ? 1u : 2u;
        const uint32_t span_lo = (fcrop.rx > pad_cols) ? ((fcrop.rx - pad_cols) & ~3u) : 0u;
        const uint32_t span_hi = std::min<uint32_t>(p.raw_width, ((fcrop.rx + fcrop.rw + pad_cols + 3u) & ~3u));
        const uint32_t span_cnt = (span_hi > span_lo) ? (span_hi - span_lo) : p.raw_width;

        auto run_fullres_stripe = [&](uint32_t oy_begin, uint32_t oy_end, Tb376fcIspStats *st_out) {
            IspThreadScratch &tBuf = g_isp_scratch;
            tBuf.prepare_luts(lut, sc);
            if (tBuf.r0.size() < p.out_width) {
                tBuf.r0.resize(p.out_width); tBuf.g0.resize(p.out_width); tBuf.b0.resize(p.out_width);
                tBuf.r1.resize(p.out_width); tBuf.g1.resize(p.out_width); tBuf.b1.resize(p.out_width);
            }
            uint8_t *r0 = tBuf.r0.data(), *g0 = tBuf.g0.data(), *b0 = tBuf.b0.data();
            uint8_t *r1 = tBuf.r1.data(), *g1 = tBuf.g1.data(), *b1 = tBuf.b1.data();
            int64_t ring_row[5] = {-1, -1, -1, -1, -1};
            for (int k = 0; k < 5; ++k) {
                if (tBuf.ring[k].size() < p.raw_width) tBuf.ring[k].resize(p.raw_width);
            }

            auto fetch_raw_row = [&](int32_t ry) -> const uint16_t * {
                if (ry < 0) ry = 0;
                if (static_cast<uint32_t>(ry) >= p.raw_height) ry = static_cast<int32_t>(p.raw_height - 1u);
                const uint32_t slot = static_cast<uint32_t>(ry) % 5u;
                if (ring_row[slot] != ry) {
                    unpack_row_bl_span(p, raw_buf + static_cast<size_t>(ry) * p.raw_stride,
                                       p.raw_stride, span_lo, span_cnt, tBuf.ring[slot].data());
                    ring_row[slot] = ry;
                }
                return tBuf.ring[slot].data();
            };

            auto demosaic_fullres_row = [&](uint32_t oy, uint8_t *dr, uint8_t *dg, uint8_t *db, bool collect_awb) {
                const uint32_t eff_oy = p.flip_y ? (p.out_height - 1u - oy) : oy;
                const int32_t ry = static_cast<int32_t>(
                    fcrop.ry + static_cast<uint32_t>((static_cast<uint64_t>(eff_oy) * fcrop.rh) / p.out_height));
                const uint16_t *rm2 = use_fullres_2x2 ? nullptr : fetch_raw_row(ry - 2);
                const uint16_t *rm1 = use_fullres_2x2 ? nullptr : fetch_raw_row(ry - 1);
                const uint16_t *rr0 = fetch_raw_row(ry);
                const int32_t ry_nb = (static_cast<uint32_t>(ry + 1) < p.raw_height) ? (ry + 1) : (ry - 1);
                const uint16_t *rp1 = fetch_raw_row(use_fullres_2x2 ? ry_nb : (ry + 1));
                const uint16_t *rp2 = use_fullres_2x2 ? nullptr : fetch_raw_row(ry + 2);

                for (uint32_t ox = 0u; ox < p.out_width; ++ox) {
                    const uint32_t rx = rx_map[ox];
                    uint16_t rl = 0u, gl = 0u, bl = 0u;
                    if (use_fullres_2x2) {
                        fullres_2x2_pixel(p.bayer_order, rx, static_cast<uint32_t>(ry), p.raw_width,
                                          rr0, rp1, rl, gl, bl);
                    } else {
                        malvar_5x5_pixel(p.bayer_order, rx, static_cast<uint32_t>(ry), p.raw_width,
                                         rm2, rm1, rr0, rp1, rp2, rl, gl, bl);
                    }
                    uint8_t r8 = 0u, g8 = 0u, b8 = 0u;
                    if (p.ccm_enable) {
                        apply_ccm_srgb_scalar(tBuf.lut_lin_r[rl], tBuf.lut_lin_g[gl], tBuf.lut_lin_b[bl],
                                              p.ccm_q10, lut, r8, g8, b8);
                    } else {
                        r8 = tBuf.lut_r[rl];
                        g8 = tBuf.lut_g[gl];
                        b8 = tBuf.lut_b[bl];
                    }
                    dr[ox] = r8;
                    dg[ox] = g8;
                    db[ox] = b8;
                    if (collect_awb && st_out && ((ox & 7u) == 0u)) {
                        const uint16_t rn = tBuf.lut_neutral[rl];
                        const uint16_t gn = tBuf.lut_neutral[gl];
                        const uint16_t bn = tBuf.lut_neutral[bl];
                        const uint8_t yv = clamp_y_video(16 + ((47 * r8 + 157 * g8 + 16 * b8 + 128) >> 8));
                        accumulate_3a_stats(*st_out, ox, oy, p.out_width, p.out_height, rn, gn, bn, yv);
                    }
                }
            };

            const uint32_t y_roi_lo = p.out_height >> 2u;
            const uint32_t y_roi_hi = p.out_height - y_roi_lo;
            for (uint32_t oy = oy_begin; oy < oy_end; oy += 2u) {
                const bool sample_row = want_stats && ((oy & 7u) == 0u);
                demosaic_fullres_row(oy,      r0, g0, b0, sample_row);
                demosaic_fullres_row(oy + 1u, r1, g1, b1, false);
                uint8_t *y0_ptr = y_plane + static_cast<size_t>(oy) * p.y_stride;
                uint8_t *y1_ptr = y_plane + static_cast<size_t>(oy + 1u) * p.y_stride;
                encode_rgb8_pair_to_nv12(
                    r0, g0, b0,
                    r1, g1, b1,
                    p.out_width,
                    p.full_range,
                    y0_ptr,
                    y1_ptr,
                    uv_plane + static_cast<size_t>(oy / 2u) * p.uv_stride);
                if (st_out && ((oy & 3u) == 0u) && oy >= y_roi_lo && oy < y_roi_hi) {
                    accumulate_focus_pair(y0_ptr, y1_ptr, p.out_width, *st_out);
                }
            }
        };

#if defined(__APPLE__)
        if (p.out_height >= 256u) {
            static constexpr size_t kStripes = 4u;
            const uint32_t totalPairs = p.out_height / 2u;
            Tb376fcIspStats partial[kStripes] = {};
            struct FullresStripeCtx {
                decltype(run_fullres_stripe) *fn;
                uint32_t totalPairs;
                bool wantStats;
                Tb376fcIspStats *partial;
            };
            FullresStripeCtx fctx{&run_fullres_stripe, totalPairs, want_stats, partial};
            auto trampoline = [](void *vctx, size_t si) {
                auto *c = static_cast<FullresStripeCtx *>(vctx);
                const uint32_t oy0 = static_cast<uint32_t>((si * c->totalPairs) / kStripes) * 2u;
                const uint32_t oy1 = static_cast<uint32_t>(((si + 1u) * c->totalPairs) / kStripes) * 2u;
                (*(c->fn))(oy0, oy1, c->wantStats ? &c->partial[si] : nullptr);
            };
            dispatch_queue_t q = dispatch_get_global_queue(QOS_CLASS_USER_INTERACTIVE, 0);
            dispatch_apply_f(kStripes, q, &fctx, trampoline);
            if (want_stats) {
                for (size_t si = 0u; si < kStripes; ++si) {
                    stats.sum_r += partial[si].sum_r;
                    stats.sum_g += partial[si].sum_g;
                    stats.sum_b += partial[si].sum_b;
                    stats.awb_samples += partial[si].awb_samples;
                    stats.sum_y_center += partial[si].sum_y_center;
                    stats.center_samples += partial[si].center_samples;
                    stats.sum_y_outer += partial[si].sum_y_outer;
                    stats.outer_samples += partial[si].outer_samples;
                    stats.focus_energy += partial[si].focus_energy;
                    stats.focus_samples += partial[si].focus_samples;
                    stats.highlight_samples += partial[si].highlight_samples;
                }
            }
        } else
#endif
        {
            run_fullres_stripe(0u, p.out_height, want_stats ? &stats : nullptr);
        }
    }

    finalize_stats(stats, p.full_range);
    if (out_stats) {
        *out_stats = stats;
    }
    return 0;
}

void tb376fc_awb_init(Tb376fcAwbState *awb) {
    if (!awb) return;
    awb->gain_r_q8 = 256u;
    awb->gain_g_q8 = 256u;
    awb->gain_b_q8 = 256u;
    awb->frames = 0u;
}

void tb376fc_awb_init_for_sensor(Tb376fcAwbState *awb,
                                 uint32_t sensor_slot,
                                 bool is_color_bar) {
    if (!awb) return;
    awb->gain_g_q8 = 256u;
    awb->frames = 0u;
    if (!is_color_bar && sensor_slot == 0u) {
        // Front GC08A8 stock MWBGainV1 D65 prior: (1.80, 1.0, 2.07)
        awb->gain_r_q8 = 460u;
        awb->gain_b_q8 = 530u;
    } else if (!is_color_bar && sensor_slot == 1u) {
        // Rear OV13B10 stock MWBGainV1 D65 prior: (1.69, 1.0, 1.96)
        awb->gain_r_q8 = 432u;
        awb->gain_b_q8 = 502u;
    } else {
        // TPG (slot 2) or hardware/synthetic color-bar: 1.0x identity
        awb->gain_r_q8 = 256u;
        awb->gain_b_q8 = 256u;
    }
}

void tb376fc_isp_default_ccm(uint32_t sensor_slot,
                             bool is_color_bar,
                             int16_t out_q10[9],
                             bool *out_enable) {
    static const int16_t kFrontGc08a8Ccm[9] = {
        1921, -907,   10,
          71, 1159, -206,
         189, -895, 1730
    };
    static const int16_t kRearOv13b10Ccm[9] = {
        1606, -362, -220,
        -216, 1604, -364,
         -77, -377, 1478
    };
    static const int16_t kIdentityCcm[9] = {
        1024,    0,    0,
           0, 1024,    0,
           0,    0, 1024
    };
    const int16_t *src = kIdentityCcm;
    bool en = false;
    if (!is_color_bar && sensor_slot == 0u) {
        src = kFrontGc08a8Ccm;
        en = true;
    } else if (!is_color_bar && sensor_slot == 1u) {
        src = kRearOv13b10Ccm;
        en = true;
    }
    if (out_q10) {
        std::memcpy(out_q10, src, sizeof(kIdentityCcm));
    }
    if (out_enable) {
        *out_enable = en;
    }
}

void tb376fc_awb_update(Tb376fcAwbState *awb, const Tb376fcIspStats *stats) {
    if (!awb || !stats || stats->awb_samples < 32u) return;
    if (stats->sum_g == 0ULL) return;

    const uint64_t min_ch_sum = static_cast<uint64_t>(stats->awb_samples);
    const bool valid_r = (stats->sum_r >= min_ch_sum);
    const bool valid_b = (stats->sum_b >= min_ch_sum);
    if (!valid_r && !valid_b) return;

    // Clamp AWB gains to [180..700] (0.70x..2.73x) to cover stock sensor D65 priors
    // (GC08A8 460/530, OV13B10 432/502) and real illuminants (2700K..7500K) cleanly.
    // Scale EMA responsiveness by sample confidence (0.25 at >=64 samples, 0.125 at 32..63)
    // and apply a +/-3 Q8 interior deadband to suppress steady-state chroma shimmer.
    const uint64_t alpha_q8 = (stats->awb_samples >= 64u) ? 64ULL : 32ULL;
    const uint64_t keep_q8  = 256ULL - alpha_q8;
    auto step_channel = [&](uint16_t cur_q8, uint64_t ch_sum) -> uint16_t {
        const uint64_t tgt = std::clamp<uint64_t>(
            (stats->sum_g * 256ULL + ch_sum / 2ULL) / ch_sum, 180ULL, 700ULL);
        const int32_t delta = static_cast<int32_t>(tgt) - static_cast<int32_t>(cur_q8);
        const int32_t deadband = (tgt > 180ULL && tgt < 700ULL) ? 3 : 1;
        if (delta >= -deadband && delta <= deadband) {
            return cur_q8;
        }
        const uint32_t next = static_cast<uint32_t>(
            (static_cast<uint64_t>(cur_q8) * keep_q8 + tgt * alpha_q8 + 128ULL) >> 8);
        return static_cast<uint16_t>(std::clamp<uint32_t>(next, 180u, 700u));
    };

    if (valid_r) {
        awb->gain_r_q8 = step_channel(awb->gain_r_q8, stats->sum_r);
    }
    if (valid_b) {
        awb->gain_b_q8 = step_channel(awb->gain_b_q8, stats->sum_b);
    }
    awb->gain_g_q8 = 256u;
    awb->frames += 1u;
}

void tb376fc_ae_default_config(Tb376fcAeConfig *cfg, uint32_t max_exposure_lines) {
    if (!cfg) return;
    cfg->target_luma = 118u;
    cfg->deadband = 6u;
    cfg->min_gain_q8 = 256u;   // 1.0x
    cfg->max_gain_q8 = 4096u;  // 16.0x
    cfg->min_exposure_lines = 4u;
    cfg->max_exposure_lines = (max_exposure_lines >= 16u) ? max_exposure_lines : 2400u;
    cfg->flicker_period_lines = 0u;
}

uint32_t tb376fc_ae_flicker_period_lines(uint32_t line_time_ns, uint32_t mains_hz) {
    if (line_time_ns == 0u || (mains_hz != 50u && mains_hz != 60u)) {
        return 0u;
    }
    // Half-cycle period of AC mains illumination: 10.000 ms (50 Hz) or 8.333 ms (60 Hz).
    const uint64_t half_cycle_ns = (mains_hz == 50u) ? 10000000ULL : 8333333ULL;
    const uint64_t lines = (half_cycle_ns + static_cast<uint64_t>(line_time_ns) / 2ULL) /
                           static_cast<uint64_t>(line_time_ns);
    return (lines > 0ULL && lines <= UINT32_MAX) ? static_cast<uint32_t>(lines) : 0u;
}

void tb376fc_ae_init(Tb376fcAeState *ae, uint32_t initial_exposure, uint16_t initial_gain_q8) {
    if (!ae) return;
    ae->exposure_lines = (initial_exposure > 0u) ? initial_exposure : 400u;
    ae->gain_q8 = (initial_gain_q8 >= 256u) ? initial_gain_q8 : 256u;
    ae->reserved = 0u;
    ae->integral_err = 0;
    ae->frames = 0u;
}

bool tb376fc_ae_update_ex(Tb376fcAeState *ae,
                          const Tb376fcAeConfig *cfg,
                          uint8_t mean_luma,
                          uint16_t highlight_permille) {
    if (!ae || !cfg) return false;
    ae->frames += 1u;

    // Continuous highlight-clipping protection: above 5% clipped highlights (e.g. backlit
    // window or bright phone-screen QR code), smoothly pull target luma down by up to 42
    // units (floor 72) so bright detail stays readable without crushing shadow regions.
    int32_t target = static_cast<int32_t>(cfg->target_luma);
    if (highlight_permille > 50u) {
        const int32_t excess = std::min<int32_t>(static_cast<int32_t>(highlight_permille) - 50, 350);
        const int32_t pull = (excess * 42) / 350;
        target = std::max<int32_t>(target - pull, 72);
    }

    const int32_t cur = std::max<int32_t>(static_cast<int32_t>(mean_luma), 18);
    const int32_t err = target - cur;
    if (err >= -static_cast<int32_t>(cfg->deadband) && err <= static_cast<int32_t>(cfg->deadband)) {
        // Decay residual integrator toward 0 inside deadband to prevent steady-state target bias
        if (ae->integral_err > 0) {
            ae->integral_err -= 1;
        } else if (ae->integral_err < 0) {
            ae->integral_err += 1;
        }
        return false;
    }

    const double cur_ev = static_cast<double>(ae->exposure_lines) * (static_cast<double>(ae->gain_q8) / 256.0);
    const double min_ev = static_cast<double>(cfg->min_exposure_lines) * (static_cast<double>(cfg->min_gain_q8) / 256.0);
    const double max_ev = static_cast<double>(cfg->max_exposure_lines) * (static_cast<double>(cfg->max_gain_q8) / 256.0);

    // Anti-windup PI integrator:
    //   - On sign reversal (dark <-> bright step), halve stale bias immediately.
    //   - Do not integrate further when already saturated against min_ev or max_ev.
    const bool sat_high = (err > 0) && (cur_ev >= max_ev - 0.5);
    const bool sat_low  = (err < 0) && (cur_ev <= min_ev + 0.5);
    if ((err > 0 && ae->integral_err < 0) || (err < 0 && ae->integral_err > 0)) {
        ae->integral_err /= 2;
    }
    if (!sat_high && !sat_low) {
        ae->integral_err = std::clamp<int32_t>(ae->integral_err + (err / 4), -48, 48);
    }

    // Symmetric gamma-aware log-EV damped step:
    // sRGB luma ~ linear^(1/2.2), so damped log-EV ratio is (tgt_lin/cur_lin)^(2.2 * damp).
    // damp=0.60 (exp=1.32) is critically damped (loop gain ~0.60..0.75 < 1.0 -> zero overshoot)
    // and symmetric in stops ([0.625x .. 1.60x], +/-0.68 stops); severe highlight clipping
    // engages faster 0.48x recovery (damp=0.84, exp=1.85).
    const int32_t effective_target = std::clamp<int32_t>(target + (ae->integral_err / 4), 24, 220);
    const double cur_lin = static_cast<double>(std::max<int32_t>(cur - 16, 4));
    const double tgt_lin = static_cast<double>(std::max<int32_t>(effective_target - 16, 8));
    const bool bright_clipped = ((mean_luma >= 225u) || (highlight_permille >= 150u)) && (err < 0);
    const double exp_gamma = bright_clipped ? 1.85 : 1.32;
    const double min_ratio = bright_clipped ? 0.48 : 0.625;
    double ratio = std::pow(tgt_lin / cur_lin, exp_gamma);
    ratio = std::clamp(ratio, min_ratio, 1.60);

    const double next_ev = std::clamp(cur_ev * ratio, min_ev, max_ev);

    // Split EV into (exposure_lines, gain_q8):
    //   1. If 50/60 Hz anti-flicker period is configured and exposure >= 1 half-cycle, lock
    //      exposure_lines to an integer multiple of flicker_period_lines and absorb the small
    //      fractional multiplier in analog gain (relaxing to max_exposure_lines only in
    //      extreme low light when gain would otherwise saturate).
    //   2. Otherwise maximize exposure up to max_exposure_lines first at min_gain_q8, then
    //      raise analog gain to minimize noise. For ultra-short sunlight exposures (<16 lines)
    //      where a 1-line jump exceeds the luma deadband, use fractional analog gain to avoid
    //      1-line flip-flop flicker.
    const double min_gain_x = static_cast<double>(cfg->min_gain_q8) / 256.0;
    const double max_gain_x = static_cast<double>(cfg->max_gain_q8) / 256.0;
    const double max_exp_at_min_gain = static_cast<double>(cfg->max_exposure_lines) * min_gain_x;

    uint32_t new_exp = ae->exposure_lines;
    uint16_t new_gain = ae->gain_q8;
    const uint32_t band = cfg->flicker_period_lines;
    const bool use_antibanding =
        (band >= cfg->min_exposure_lines) &&
        (band <= cfg->max_exposure_lines) &&
        (next_ev >= static_cast<double>(band) * min_gain_x);

    if (use_antibanding) {
        const uint32_t max_mult = cfg->max_exposure_lines / band;
        const uint32_t max_band_exp = max_mult * band;
        const double max_band_ev = static_cast<double>(max_band_exp) * max_gain_x;
        if (next_ev <= max_band_ev) {
            uint32_t mult = static_cast<uint32_t>(std::floor(next_ev / (static_cast<double>(band) * min_gain_x)));
            mult = std::clamp<uint32_t>(mult, 1u, max_mult);
            new_exp = mult * band;
        } else {
            new_exp = cfg->max_exposure_lines;
        }
        const double gain_x = next_ev / static_cast<double>(new_exp);
        const int32_t gq8 = static_cast<int32_t>(std::lround(gain_x * 256.0));
        new_gain = static_cast<uint16_t>(std::clamp<int32_t>(gq8, cfg->min_gain_q8, cfg->max_gain_q8));
    } else if (next_ev <= max_exp_at_min_gain) {
        const double exp_f = next_ev / min_gain_x;
        if (exp_f < 16.0) {
            uint32_t base_exp = static_cast<uint32_t>(std::floor(exp_f));
            base_exp = std::clamp(base_exp, cfg->min_exposure_lines, cfg->max_exposure_lines);
            new_exp = base_exp;
            const int32_t gq8 = static_cast<int32_t>(std::lround((next_ev / static_cast<double>(base_exp)) * 256.0));
            new_gain = static_cast<uint16_t>(std::clamp<int32_t>(gq8, cfg->min_gain_q8, cfg->max_gain_q8));
        } else {
            new_exp = static_cast<uint32_t>(std::lround(exp_f));
            new_exp = std::clamp(new_exp, cfg->min_exposure_lines, cfg->max_exposure_lines);
            new_gain = cfg->min_gain_q8;
        }
    } else {
        new_exp = cfg->max_exposure_lines;
        const double gain_x = next_ev / static_cast<double>(new_exp);
        const int32_t gq8 = static_cast<int32_t>(std::lround(gain_x * 256.0));
        new_gain = static_cast<uint16_t>(std::clamp<int32_t>(gq8, cfg->min_gain_q8, cfg->max_gain_q8));
    }

    const bool changed = (new_exp != ae->exposure_lines) || (new_gain != ae->gain_q8);
    ae->exposure_lines = new_exp;
    ae->gain_q8 = new_gain;
    return changed;
}

bool tb376fc_ae_update(Tb376fcAeState *ae, const Tb376fcAeConfig *cfg, uint8_t mean_luma) {
    return tb376fc_ae_update_ex(ae, cfg, mean_luma, 0u);
}

void tb376fc_isp_compute_focus_stats_ex(const uint8_t *y_plane,
                                        uint32_t out_width,
                                        uint32_t out_height,
                                        uint32_t y_stride,
                                        bool full_range,
                                        Tb376fcIspStats *stats) {
    if (!y_plane || !stats || out_width < 4u || out_height < 2u || y_stride < out_width) {
        return;
    }
    stats->focus_energy = 0ULL;
    stats->focus_samples = 0u;
    stats->focus_score = 0u;
    const uint32_t y_lo = out_height >> 2u;
    const uint32_t y_hi = out_height - y_lo;
    for (uint32_t oy = (y_lo + 3u) & ~3u; oy < y_hi && (oy + 1u) < out_height; oy += 4u) {
        const uint8_t *y0 = y_plane + static_cast<size_t>(oy) * y_stride;
        accumulate_focus_pair(y0, y0 + y_stride, out_width, *stats);
    }
    finalize_focus_score(*stats, full_range);
}

void tb376fc_isp_compute_focus_stats(const uint8_t *y_plane,
                                     uint32_t out_width,
                                     uint32_t out_height,
                                     uint32_t y_stride,
                                     Tb376fcIspStats *stats) {
    tb376fc_isp_compute_focus_stats_ex(y_plane, out_width, out_height, y_stride, false, stats);
}

static const uint16_t kAfCoarseDacs[8] = {
    180u, 237u, 294u, 351u, 408u, 465u, 522u, 579u
};

uint16_t tb376fc_af_clamp_hw_dac(int32_t raw_dac) {
    if (raw_dac <= 0) return 0u;
    if (raw_dac >= static_cast<int32_t>(TB376FC_AF_DAC_HW_MAX)) {
        return static_cast<uint16_t>(TB376FC_AF_DAC_HW_MAX);
    }
    return static_cast<uint16_t>(raw_dac);
}

uint16_t tb376fc_af_clamp_active_dac(int32_t raw_dac) {
    if (raw_dac <= static_cast<int32_t>(TB376FC_AF_DAC_INF)) {
        return static_cast<uint16_t>(TB376FC_AF_DAC_INF);
    }
    if (raw_dac >= static_cast<int32_t>(TB376FC_AF_DAC_MACRO)) {
        return static_cast<uint16_t>(TB376FC_AF_DAC_MACRO);
    }
    return static_cast<uint16_t>(raw_dac);
}

uint16_t tb376fc_af_slew_step(uint16_t cur_dac, uint16_t target_dac, uint16_t max_step) {
    const uint16_t cur = tb376fc_af_clamp_hw_dac(static_cast<int32_t>(cur_dac));
    const uint16_t tgt = tb376fc_af_clamp_hw_dac(static_cast<int32_t>(target_dac));
    if (max_step == 0u || cur == tgt) {
        return tgt;
    }
    if (tgt > cur) {
        const uint16_t diff = static_cast<uint16_t>(tgt - cur);
        return (diff <= max_step) ? tgt : static_cast<uint16_t>(cur + max_step);
    }
    const uint16_t diff = static_cast<uint16_t>(cur - tgt);
    return (diff <= max_step) ? tgt : static_cast<uint16_t>(cur - max_step);
}

static inline uint16_t af_clamp_dac(uint32_t dac) {
    if (dac < TB376FC_AF_DAC_INF) return static_cast<uint16_t>(TB376FC_AF_DAC_INF);
    if (dac > TB376FC_AF_DAC_MACRO) return static_cast<uint16_t>(TB376FC_AF_DAC_MACRO);
    return static_cast<uint16_t>(dac);
}

static inline uint32_t af_median3_u32(uint32_t a, uint32_t b, uint32_t c) {
    if (a > b) std::swap(a, b);
    if (b > c) std::swap(b, c);
    if (a > b) std::swap(a, b);
    return b;
}

static inline uint8_t af_median3_u8(uint8_t a, uint8_t b, uint8_t c) {
    if (a > b) std::swap(a, b);
    if (b > c) std::swap(b, c);
    if (a > b) std::swap(a, b);
    return b;
}

static void af_seed_windows(Tb376fcAfState *af, uint32_t score, uint8_t luma) {
    af->score_win[0] = score;
    af->score_win[1] = score;
    af->score_win[2] = score;
    af->luma_win[0] = luma;
    af->luma_win[1] = luma;
    af->luma_win[2] = luma;
    af->win_idx = 0u;
    af->af_flags = static_cast<uint8_t>(af->af_flags | TB376FC_AF_FLAG_WIN_VALID);
}

static bool af_command_dac(Tb376fcAfState *af, uint16_t dest_dac, uint8_t arrive_settle, uint32_t *out_dac) {
    const uint16_t tgt = af_clamp_dac(dest_dac);
    af->target_dac = tgt;
    const uint16_t next = (af->slew_max_step > 0u)
        ? af_clamp_dac(tb376fc_af_slew_step(af->cur_dac, tgt, af->slew_max_step))
        : tgt;
    const bool changed = (next != af->cur_dac);
    af->cur_dac = next;
    af->settle_left = (next == tgt) ? arrive_settle : 0u;
    if (changed || arrive_settle > 0u) {
        af->af_flags = static_cast<uint8_t>(af->af_flags | TB376FC_AF_FLAG_AWAITING_APPLY);
        af->apply_wait = 0u;
    }
    if (out_dac) *out_dac = af->cur_dac;
    return true;
}

static bool af_step_slew_if_pending(Tb376fcAfState *af, uint8_t arrive_settle, uint32_t *out_dac) {
    if (af->cur_dac == af->target_dac) {
        return false;
    }
    const uint16_t next = (af->slew_max_step > 0u)
        ? af_clamp_dac(tb376fc_af_slew_step(af->cur_dac, af->target_dac, af->slew_max_step))
        : af->target_dac;
    af->cur_dac = next;
    af->settle_left = (next == af->target_dac) ? arrive_settle : 0u;
    af->af_flags = static_cast<uint8_t>(af->af_flags | TB376FC_AF_FLAG_AWAITING_APPLY);
    af->apply_wait = 0u;
    if (out_dac) *out_dac = af->cur_dac;
    return true;
}

// Compute golden-section probe point (phi^-2 = 0.382) inside (gs_lo_dac, gs_hi_dac).
// Returns 0 if bracket is too narrow to probe a distinct interior DAC.
static uint16_t af_pick_golden_probe(const Tb376fcAfState *af) {
    if (af->gs_hi_dac <= af->gs_lo_dac + 2u) {
        return 0u;
    }
    if (af->gs_has_mid == 0u) {
        const uint32_t span = static_cast<uint32_t>(af->gs_hi_dac - af->gs_lo_dac);
        uint32_t off = (span * 382u + 500u) / 1000u;
        if (off < 1u) off = 1u;
        if (off >= span) off = span - 1u;
        const uint16_t p = (af->gs_hi_score > af->gs_lo_score)
            ? static_cast<uint16_t>(af->gs_hi_dac - off)
            : static_cast<uint16_t>(af->gs_lo_dac + off);
        return (p > af->gs_lo_dac && p < af->gs_hi_dac) ? p : 0u;
    }

    const uint32_t left_span = (af->gs_mid_dac > af->gs_lo_dac)
        ? static_cast<uint32_t>(af->gs_mid_dac - af->gs_lo_dac) : 0u;
    const uint32_t right_span = (af->gs_hi_dac > af->gs_mid_dac)
        ? static_cast<uint32_t>(af->gs_hi_dac - af->gs_mid_dac) : 0u;
    if (left_span < 2u && right_span < 2u) {
        return 0u;
    }

    bool probe_right = false;
    if (af->gs_lo_score > af->gs_mid_score && left_span >= 2u) {
        probe_right = false;
    } else if (af->gs_hi_score > af->gs_mid_score && right_span >= 2u) {
        probe_right = true;
    } else if (right_span > left_span) {
        probe_right = true;
    } else if (left_span > right_span) {
        probe_right = false;
    } else {
        probe_right = (af->gs_hi_score >= af->gs_lo_score);
    }

    if (probe_right) {
        uint32_t off = (right_span * 382u + 500u) / 1000u;
        if (off < 1u) off = 1u;
        if (off >= right_span) off = right_span - 1u;
        const uint16_t p = static_cast<uint16_t>(af->gs_mid_dac + off);
        return (p > af->gs_mid_dac && p < af->gs_hi_dac) ? p : 0u;
    }
    uint32_t off = (left_span * 382u + 500u) / 1000u;
    if (off < 1u) off = 1u;
    if (off >= left_span) off = left_span - 1u;
    const uint16_t p = static_cast<uint16_t>(af->gs_mid_dac - off);
    return (p > af->gs_lo_dac && p < af->gs_mid_dac) ? p : 0u;
}

// Exact unequal-spacing 3-point parabolic vertex interpolation with concavity & half-interval guards.
static uint16_t af_parabolic_vertex_unequal(uint16_t x0, uint32_t y0,
                                            uint16_t x1, uint32_t y1,
                                            uint16_t x2, uint32_t y2) {
    uint16_t best_x = x1;
    uint32_t best_y = y1;
    if (y0 > best_y) { best_x = x0; best_y = y0; }
    if (y2 > best_y) { best_x = x2; best_y = y2; }

    if (!(x0 < x1 && x1 < x2)) {
        return af_clamp_dac(best_x);
    }
    const int64_t a = static_cast<int64_t>(x1 - x0);
    const int64_t b = static_cast<int64_t>(x2 - x1);
    const int64_t dyL = static_cast<int64_t>(y1) - static_cast<int64_t>(y0);
    const int64_t dyR = static_cast<int64_t>(y1) - static_cast<int64_t>(y2);
    const int64_t denom = 2 * (a * dyR + b * dyL);
    if (denom <= 0) {
        return af_clamp_dac(best_x);
    }

    const int64_t num = (b * b * dyL) - (a * a * dyR);
    int64_t delta = (num >= 0) ? ((num + denom / 2) / denom) : -((-num + denom / 2) / denom);
    if (y1 >= y0 && y1 >= y2) {
        delta = std::clamp<int64_t>(delta, -(a / 2), b / 2);
        return af_clamp_dac(static_cast<uint32_t>(std::max<int64_t>(static_cast<int64_t>(x1) + delta, 0)));
    }
    if (y0 > y1 && delta <= 0) {
        delta = std::clamp<int64_t>(delta, -a, 0);
        return af_clamp_dac(static_cast<uint32_t>(std::max<int64_t>(static_cast<int64_t>(x1) + delta, 0)));
    }
    if (y2 > y1 && delta >= 0) {
        delta = std::clamp<int64_t>(delta, 0, b);
        return af_clamp_dac(static_cast<uint32_t>(std::max<int64_t>(static_cast<int64_t>(x1) + delta, 0)));
    }
    return af_clamp_dac(best_x);
}

static bool af_lock_at(Tb376fcAfState *af,
                       uint16_t locked_dac,
                       uint32_t lock_score,
                       uint8_t mean_luma,
                       bool flat,
                       uint32_t *out_dac) {
    const uint16_t clamped = af_clamp_dac(locked_dac);
    af->phase = TB376FC_AF_LOCKED;
    af->best_dac = clamped;
    af->best_score = lock_score;
    af->lock_score = lock_score;
    af->lock_luma = mean_luma;
    af->cooldown_left = 45u;
    af->defocus_streak = 0u;
    af->golden_left = 0u;
    af->af_flags = flat ? TB376FC_AF_FLAG_LOCKED_FLAT : 0u;
    af->apply_wait = 0u;
    af_seed_windows(af, lock_score, mean_luma);
    af->target_dac = clamped;
    const uint16_t next = (af->slew_max_step > 0u)
        ? af_clamp_dac(tb376fc_af_slew_step(af->cur_dac, clamped, af->slew_max_step))
        : clamped;
    const bool changed = (af->cur_dac != next);
    af->cur_dac = next;
    if (af->cur_dac != af->target_dac) {
        af->af_flags = static_cast<uint8_t>(af->af_flags | TB376FC_AF_FLAG_AWAITING_APPLY);
        af->settle_left = 0u;
    } else {
        af->settle_left = 0u;
    }
    if (out_dac) *out_dac = af->cur_dac;
    return changed;
}

void tb376fc_ae_sync_init(Tb376fcAeSyncState *sync) {
    if (!sync) return;
    std::memset(sync, 0, sizeof(*sync));
}

void tb376fc_ae_sync_on_write(Tb376fcAeSyncState *sync) {
    if (!sync) return;
    sync->awaiting_apply = 1u;
    sync->wait_frames = 0u;
    sync->settle_left = TB376FC_AE_SYNC_SETTLE_FRAMES;
}

bool tb376fc_ae_sync_can_update(Tb376fcAeSyncState *sync, bool ae_applied_flag) {
    if (!sync) return true;
    if (sync->awaiting_apply != 0u) {
        if (ae_applied_flag) {
            sync->awaiting_apply = 0u;
            sync->wait_frames = 0u;
            return false;
        }
        sync->wait_frames = static_cast<uint8_t>(sync->wait_frames + 1u);
        if (sync->wait_frames >= TB376FC_AE_SYNC_MAX_WAIT) {
            sync->awaiting_apply = 0u;
            sync->wait_frames = 0u;
            sync->settle_left = 0u;
            return true;
        }
        return false;
    }
    if (sync->settle_left > 0u) {
        sync->settle_left = static_cast<uint8_t>(sync->settle_left - 1u);
        return false;
    }
    return true;
}

static bool af_begin_coarse(Tb376fcAfState *af, uint32_t *out_dac) {
    af->phase = TB376FC_AF_COARSE_SWEEP;
    af->step_idx = 0u;
    af->defocus_streak = 0u;
    af->golden_left = 0u;
    af->gs_has_mid = 0u;
    af->best_score = 0u;
    af->min_score = UINT32_MAX;
    af->best_dac = static_cast<uint16_t>(TB376FC_AF_DAC_HYPERFOCAL);
    af->af_flags = 0u;
    af->apply_wait = 0u;
    return af_command_dac(af, kAfCoarseDacs[0], 2u, out_dac);
}

static bool af_wait_apply_and_settle(Tb376fcAfState *af, bool focus_applied) {
    if ((af->af_flags & TB376FC_AF_FLAG_AWAITING_APPLY) != 0u) {
        if (focus_applied) {
            af->af_flags = static_cast<uint8_t>(af->af_flags & ~TB376FC_AF_FLAG_AWAITING_APPLY);
            af->apply_wait = 0u;
            if (af->settle_left > 0u) {
                af->settle_left = static_cast<uint8_t>(af->settle_left - 1u);
                return true;
            }
            return false;
        }
        af->apply_wait = static_cast<uint8_t>(af->apply_wait + 1u);
        if (af->apply_wait < TB376FC_AF_MAX_APPLY_WAIT) {
            return true;
        }
        af->af_flags = static_cast<uint8_t>(af->af_flags & ~TB376FC_AF_FLAG_AWAITING_APPLY);
        af->apply_wait = 0u;
        if (af->settle_left > 0u) {
            af->settle_left = static_cast<uint8_t>(af->settle_left - 1u);
            return true;
        }
        return false;
    }
    if (af->settle_left > 0u) {
        af->settle_left = static_cast<uint8_t>(af->settle_left - 1u);
        return true;
    }
    return false;
}

void tb376fc_af_init(Tb376fcAfState *af, uint32_t initial_dac) {
    if (!af) return;
    std::memset(af, 0, sizeof(*af));
    af->phase = TB376FC_AF_WAIT_AE_STABLE;
    af->cur_dac = af_clamp_dac((initial_dac > 0u) ? initial_dac : TB376FC_AF_DAC_DEFAULT);
    af->best_dac = af->cur_dac;
    af->target_dac = af->cur_dac;
    af->min_score = UINT32_MAX;
}

void tb376fc_af_set_slew_limit(Tb376fcAfState *af, uint16_t max_step) {
    if (!af) return;
    af->slew_max_step = max_step;
}

void tb376fc_af_on_format_change(Tb376fcAfState *af) {
    if (!af) return;
    if (af->phase == TB376FC_AF_LOCKED) {
        // Keep current sharp focus position across live resolution/format changes
        // (e.g. 1080p <-> 4K <-> 720p) and refresh lock_score at the new pixel pitch without hunting.
        af->af_flags = static_cast<uint8_t>((af->af_flags | TB376FC_AF_FLAG_REFRESH_BASELINE) &
                                            ~TB376FC_AF_FLAG_WIN_VALID);
        af->defocus_streak = 0u;
    } else if (af->phase == TB376FC_AF_COARSE_SWEEP ||
               af->phase == TB376FC_AF_FINE_SWEEP ||
               af->phase == TB376FC_AF_GOLDEN_REFINE) {
        // Abort mixed-resolution sweep cleanly and restart fresh after brief settle.
        af->phase = TB376FC_AF_WAIT_AE_STABLE;
        af->step_idx = 0u;
        af->settle_left = 0u;
        af->wait_frames = 8u;
        af->defocus_streak = 0u;
        af->golden_left = 0u;
        af->gs_has_mid = 0u;
        af->af_flags = 0u;
        af->apply_wait = 0u;
        af->best_score = 0u;
        af->min_score = UINT32_MAX;
        af->target_dac = af->cur_dac;
    }
}

bool tb376fc_af_update_synced(Tb376fcAfState *af,
                              uint8_t mean_luma,
                              uint8_t target_luma,
                              uint32_t focus_score,
                              bool focus_applied,
                              uint32_t *out_dac) {
    if (!af) return false;
    if (out_dac) *out_dac = af->cur_dac;

    switch (af->phase) {
        case TB376FC_AF_WAIT_AE_STABLE: {
            af->wait_frames += 1u;
            const int32_t diff = std::abs(static_cast<int32_t>(mean_luma) - static_cast<int32_t>(target_luma));
            if (diff <= 16 || af->wait_frames >= 12u) {
                return af_begin_coarse(af, out_dac);
            }
            return false;
        }

        case TB376FC_AF_COARSE_SWEEP: {
            if (af_wait_apply_and_settle(af, focus_applied)) {
                return false;
            }
            if (af_step_slew_if_pending(af, 2u, out_dac)) {
                return true;
            }
            const uint8_t idx = af->step_idx;
            if (focus_score < af->min_score) {
                af->min_score = focus_score;
            }
            if (idx == 0u || focus_score > af->best_score) {
                af->best_score = focus_score;
                af->best_dac = kAfCoarseDacs[idx];
            }
            af->step_idx = static_cast<uint8_t>(idx + 1u);
            if (af->step_idx < 8u) {
                return af_command_dac(af, kAfCoarseDacs[af->step_idx], 2u, out_dac);
            }

            // Coarse sweep finished: park at hyperfocal on flat/featureless scenes.
            const bool flat = (af->best_score < 8u) ||
                (static_cast<uint64_t>(af->best_score) * 100ULL <
                 static_cast<uint64_t>(af->min_score) * 108ULL);
            if (flat) {
                return af_lock_at(af, static_cast<uint16_t>(TB376FC_AF_DAC_HYPERFOCAL),
                                  af->best_score, mean_luma, true, out_dac);
            }

            // Build compact 5-point fine bracket covering the full 57-DAC coarse gap,
            // followed by 2-probe golden-section narrowing + unequal-spacing parabola:
            //   - INF edge (180):      5 points [180..236] step 14
            //   - MACRO edge (579):    5 points [523..579] step 14
            //   - Interior (237..522): 5 points [best-32..best+32] step 16 (3.5 DAC overlap)
            uint32_t fine_lo = TB376FC_AF_DAC_INF;
            uint32_t fine_step = 16u;
            const uint8_t target_cnt = 5u;
            if (af->best_dac <= TB376FC_AF_DAC_INF) {
                fine_lo = TB376FC_AF_DAC_INF;
                fine_step = 14u;
            } else if (af->best_dac >= TB376FC_AF_DAC_MACRO) {
                fine_lo = TB376FC_AF_DAC_MACRO - 56u;
                fine_step = 14u;
            } else {
                const uint32_t raw_lo = (af->best_dac > TB376FC_AF_DAC_INF + 32u)
                    ? (static_cast<uint32_t>(af->best_dac) - 32u) : TB376FC_AF_DAC_INF;
                fine_lo = (raw_lo + 64u <= TB376FC_AF_DAC_MACRO)
                    ? raw_lo : (TB376FC_AF_DAC_MACRO - 64u);
                fine_step = 16u;
            }
            uint8_t cnt = 0u;
            for (uint8_t i = 0u; i < target_cnt && cnt < 7u; ++i) {
                const uint32_t d = fine_lo + static_cast<uint32_t>(i) * fine_step;
                if (d > TB376FC_AF_DAC_MACRO) break;
                af->fine_dacs[cnt] = static_cast<uint16_t>(d);
                af->fine_scores[cnt] = 0u;
                cnt += 1u;
            }
            af->phase = TB376FC_AF_FINE_SWEEP;
            af->fine_count = cnt;
            af->step_idx = 0u;
            af->af_flags = 0u;
            return af_command_dac(af, af->fine_dacs[0], 2u, out_dac);
        }

        case TB376FC_AF_FINE_SWEEP: {
            if (af_wait_apply_and_settle(af, focus_applied)) {
                return false;
            }
            if (af_step_slew_if_pending(af, 2u, out_dac)) {
                return true;
            }
            const uint8_t idx = af->step_idx;
            af->fine_scores[idx] = focus_score;
            af->step_idx = static_cast<uint8_t>(idx + 1u);
            if (af->step_idx < af->fine_count) {
                return af_command_dac(af, af->fine_dacs[af->step_idx], 2u, out_dac);
            }

            uint8_t peak_i = 0u;
            for (uint8_t i = 1u; i < af->fine_count; ++i) {
                if (af->fine_scores[i] > af->fine_scores[peak_i]) {
                    peak_i = i;
                }
            }
            // If scene went blank/dark/occluded mid-fine-sweep, fall back cleanly to
            // hyperfocal LOCKED_FLAT so texture_appeared can still wake AF later.
            if (af->fine_scores[peak_i] < 8u) {
                return af_lock_at(af, static_cast<uint16_t>(TB376FC_AF_DAC_HYPERFOCAL),
                                  af->fine_scores[peak_i], mean_luma, true, out_dac);
            }

            // Initialize golden-section narrowing bracket around fine peak (covers interior & edges).
            if (peak_i > 0u && static_cast<uint8_t>(peak_i + 1u) < af->fine_count) {
                af->gs_lo_dac = af->fine_dacs[peak_i - 1u];
                af->gs_lo_score = af->fine_scores[peak_i - 1u];
                af->gs_mid_dac = af->fine_dacs[peak_i];
                af->gs_mid_score = af->fine_scores[peak_i];
                af->gs_hi_dac = af->fine_dacs[peak_i + 1u];
                af->gs_hi_score = af->fine_scores[peak_i + 1u];
                af->gs_has_mid = 1u;
            } else if (peak_i == 0u && af->fine_count >= 2u) {
                af->gs_lo_dac = af->fine_dacs[0];
                af->gs_lo_score = af->fine_scores[0];
                af->gs_hi_dac = af->fine_dacs[1];
                af->gs_hi_score = af->fine_scores[1];
                af->gs_mid_dac = af->gs_lo_dac;
                af->gs_mid_score = af->gs_lo_score;
                af->gs_has_mid = 0u;
            } else if (af->fine_count >= 2u) {
                af->gs_lo_dac = af->fine_dacs[peak_i - 1u];
                af->gs_lo_score = af->fine_scores[peak_i - 1u];
                af->gs_hi_dac = af->fine_dacs[peak_i];
                af->gs_hi_score = af->fine_scores[peak_i];
                af->gs_mid_dac = af->gs_hi_dac;
                af->gs_mid_score = af->gs_hi_score;
                af->gs_has_mid = 0u;
            } else {
                return af_lock_at(af, af->fine_dacs[peak_i], af->fine_scores[peak_i], mean_luma, false, out_dac);
            }

            const uint16_t probe = af_pick_golden_probe(af);
            if (probe == 0u) {
                const uint16_t vtx = (af->gs_has_mid != 0u)
                    ? af_parabolic_vertex_unequal(af->gs_lo_dac, af->gs_lo_score,
                                                  af->gs_mid_dac, af->gs_mid_score,
                                                  af->gs_hi_dac, af->gs_hi_score)
                    : af->fine_dacs[peak_i];
                return af_lock_at(af, vtx, af->fine_scores[peak_i], mean_luma, false, out_dac);
            }

            af->phase = TB376FC_AF_GOLDEN_REFINE;
            af->golden_left = 2u;
            af->gs_probe_dac = probe;
            af->af_flags = 0u;
            return af_command_dac(af, probe, 2u, out_dac);
        }

        case TB376FC_AF_GOLDEN_REFINE: {
            if (af_wait_apply_and_settle(af, focus_applied)) {
                return false;
            }
            if (af_step_slew_if_pending(af, 2u, out_dac)) {
                return true;
            }

            const uint16_t px = af->gs_probe_dac;
            if (af->gs_has_mid == 0u) {
                af->gs_mid_dac = px;
                af->gs_mid_score = focus_score;
                af->gs_has_mid = 1u;
            } else if (px < af->gs_mid_dac) {
                if (focus_score > af->gs_mid_score) {
                    af->gs_hi_dac = af->gs_mid_dac;
                    af->gs_hi_score = af->gs_mid_score;
                    af->gs_mid_dac = px;
                    af->gs_mid_score = focus_score;
                } else {
                    af->gs_lo_dac = px;
                    af->gs_lo_score = focus_score;
                }
            } else if (px > af->gs_mid_dac) {
                if (focus_score > af->gs_mid_score) {
                    af->gs_lo_dac = af->gs_mid_dac;
                    af->gs_lo_score = af->gs_mid_score;
                    af->gs_mid_dac = px;
                    af->gs_mid_score = focus_score;
                } else {
                    af->gs_hi_dac = px;
                    af->gs_hi_score = focus_score;
                }
            }

            if (af->golden_left > 0u) {
                af->golden_left = static_cast<uint8_t>(af->golden_left - 1u);
            }
            if (af->golden_left > 0u) {
                const uint16_t next_probe = af_pick_golden_probe(af);
                if (next_probe != 0u) {
                    af->gs_probe_dac = next_probe;
                    return af_command_dac(af, next_probe, 2u, out_dac);
                }
            }

            const uint32_t peak_score = std::max(af->gs_mid_score, std::max(af->gs_lo_score, af->gs_hi_score));
            if (peak_score < 8u) {
                return af_lock_at(af, static_cast<uint16_t>(TB376FC_AF_DAC_HYPERFOCAL),
                                  peak_score, mean_luma, true, out_dac);
            }
            const uint16_t locked_dac = af_parabolic_vertex_unequal(
                af->gs_lo_dac, af->gs_lo_score,
                af->gs_mid_dac, af->gs_mid_score,
                af->gs_hi_dac, af->gs_hi_score);
            return af_lock_at(af, locked_dac, peak_score, mean_luma, false, out_dac);
        }

        case TB376FC_AF_LOCKED:
        default: {
            if ((af->af_flags & TB376FC_AF_FLAG_REFRESH_BASELINE) != 0u) {
                af->af_flags = static_cast<uint8_t>(af->af_flags & ~TB376FC_AF_FLAG_REFRESH_BASELINE);
                af->lock_score = focus_score;
                af->lock_luma = mean_luma;
                af->defocus_streak = 0u;
                if (focus_score < 8u) {
                    af->af_flags = static_cast<uint8_t>(af->af_flags | TB376FC_AF_FLAG_LOCKED_FLAT);
                } else {
                    af->af_flags = static_cast<uint8_t>(af->af_flags & ~TB376FC_AF_FLAG_LOCKED_FLAT);
                }
                af_seed_windows(af, focus_score, mean_luma);
                return false;
            }
            if (af->slew_max_step > 0u && af->cur_dac != af->target_dac) {
                if (af_wait_apply_and_settle(af, focus_applied)) {
                    return false;
                }
                if (af_step_slew_if_pending(af, 0u, out_dac)) {
                    return true;
                }
            }
            if (af->cooldown_left > 0u) {
                af->cooldown_left -= 1u;
                af->defocus_streak = 0u;
                af_seed_windows(af, af->lock_score, af->lock_luma);
                return false;
            }
            if ((af->af_flags & TB376FC_AF_FLAG_WIN_VALID) == 0u) {
                af_seed_windows(af, af->lock_score, af->lock_luma);
            }

            const uint8_t wi = af->win_idx % 3u;
            af->score_win[wi] = focus_score;
            af->luma_win[wi] = mean_luma;
            af->win_idx = static_cast<uint8_t>((wi + 1u) % 3u);

            const uint32_t med_score = af_median3_u32(af->score_win[0], af->score_win[1], af->score_win[2]);
            const uint8_t med_luma = af_median3_u8(af->luma_win[0], af->luma_win[1], af->luma_win[2]);

            const bool lockedFlat = ((af->af_flags & TB376FC_AF_FLAG_LOCKED_FLAT) != 0u);
            const int32_t raw_luma_delta = std::abs(static_cast<int32_t>(mean_luma) - static_cast<int32_t>(af->lock_luma));
            const int32_t med_luma_delta = std::abs(static_cast<int32_t>(med_luma) - static_cast<int32_t>(af->lock_luma));

            // Asymmetric hysteresis exit deadband: a clean in-focus frame immediately clears
            // transient streak and re-anchors the 3-sample median window against sensor noise.
            const bool clean_recovery = (raw_luma_delta <= 12) && (lockedFlat
                ? ((focus_score < 16u) ||
                   (static_cast<uint64_t>(focus_score) * 100ULL <
                    static_cast<uint64_t>(af->lock_score) * 135ULL))
                : ((af->lock_score < 8u) ||
                   ((static_cast<uint64_t>(focus_score) * 100ULL >=
                     static_cast<uint64_t>(af->lock_score) * 86ULL) &&
                    (focus_score < 24u ||
                     static_cast<uint64_t>(focus_score) * 100ULL <=
                     static_cast<uint64_t>(af->lock_score) * 140ULL))));
            if (clean_recovery) {
                af->defocus_streak = 0u;
                af_seed_windows(af, af->lock_score, af->lock_luma);
                return false;
            }

            // Hysteresis enter vs sustain thresholds evaluated on 3-sample median (100% single-frame spike immune).
            const bool active = (af->defocus_streak > 0u);
            const uint64_t drop_pct  = active ? 86ULL : 78ULL;
            const uint64_t surge_pct = active ? 150ULL : 165ULL;
            const uint64_t tex_pct   = active ? 135ULL : 150ULL;
            const int32_t  luma_thr  = active ? 16 : 22;

            const bool score_drop = !lockedFlat && (af->lock_score >= 8u) &&
                (static_cast<uint64_t>(med_score) * 100ULL <
                 static_cast<uint64_t>(af->lock_score) * drop_pct);
            const bool score_surge = !lockedFlat &&
                (med_score >= 24u) &&
                (static_cast<uint64_t>(med_score) * 100ULL >=
                 static_cast<uint64_t>(af->lock_score) * surge_pct);
            const bool texture_appeared = lockedFlat &&
                (med_score >= 16u) &&
                (static_cast<uint64_t>(med_score) * 100ULL >=
                 static_cast<uint64_t>(af->lock_score) * tex_pct);
            const bool luma_jump = (med_luma_delta >= luma_thr);

            if (score_drop || score_surge || texture_appeared || luma_jump) {
                // Fast scene-change re-trigger (+2/frame -> 5 frames / 167 ms) on severe defocus
                // collapse (>55% drop), abrupt luma shift (>=36), or >2.8x contrast surge,
                // while moderate changes keep standard 8-frame (267 ms) anti-hunting debounce.
                const bool severe = !lockedFlat && (
                    ((af->lock_score >= 8u) &&
                     (static_cast<uint64_t>(med_score) * 100ULL <
                      static_cast<uint64_t>(af->lock_score) * 45ULL)) ||
                    (med_luma_delta >= 36) ||
                    (med_score >= 64u &&
                     static_cast<uint64_t>(med_score) * 100ULL >=
                     static_cast<uint64_t>(af->lock_score) * 280ULL));
                const uint32_t next_streak = static_cast<uint32_t>(af->defocus_streak) + (severe ? 2u : 1u);
                af->defocus_streak = static_cast<uint8_t>(std::min<uint32_t>(next_streak, 255u));
                if (af->defocus_streak >= 7u) {
                    return af_begin_coarse(af, out_dac);
                }
            } else if (af->defocus_streak > 0u) {
                // Leaky decay inside deadband prevents cumulative drift under random noise.
                af->defocus_streak = static_cast<uint8_t>(af->defocus_streak - 1u);
            }
            return false;
        }
    }
}

bool tb376fc_af_update(Tb376fcAfState *af,
                       uint8_t mean_luma,
                       uint8_t target_luma,
                       uint32_t focus_score,
                       uint32_t *out_dac) {
    return tb376fc_af_update_synced(af, mean_luma, target_luma, focus_score, true, out_dac);
}

bool tb376fc_af_should_disable_on_error(int ipc_rc,
                                        uint32_t vcm_ready,
                                        uint32_t *io_consec_errs) {
    if (ipc_rc == 0) {
        if (vcm_ready == 0u) {
            return true;
        }
        if (io_consec_errs) {
            *io_consec_errs = 0u;
        }
        return false;
    }
    if (!io_consec_errs) {
        return true;
    }
    *io_consec_errs += 1u;
    return (*io_consec_errs >= TB376FC_AF_MAX_CONSEC_ERRS);
}

int tb376fc_isp_generate_raw10_pattern(uint8_t *raw_buf,
                                       size_t raw_buf_bytes,
                                       uint32_t width,
                                       uint32_t height,
                                       uint32_t stride,
                                       Tb376fcBayerOrder bayer_order,
                                       uint16_t black_level,
                                       uint32_t frame_seq,
                                       uint16_t scale_q8,
                                       uint16_t r_tint_q8,
                                       uint16_t b_tint_q8) {
    if (!raw_buf || width < 4u || height < 4u || (width & 3u) != 0u || (height & 1u) != 0u) {
        return -1;
    }
    const size_t min_row = (static_cast<size_t>(width) / 4u) * 5u;
    if (stride < min_row || static_cast<size_t>(stride) * static_cast<size_t>(height) > raw_buf_bytes) {
        return -2;
    }

    // 8 SMPTE-style linear 10-bit RGB bars (0..768 linear amplitude above black level):
    // White, Yellow, Cyan, Green, Magenta, Red, Blue, Dark-Gray
    static const uint16_t kBars[8][3] = {
        { 700u, 700u, 700u }, // White
        { 700u, 700u,  40u }, // Yellow
        {  40u, 700u, 700u }, // Cyan
        {  40u, 700u,  40u }, // Green
        { 700u,  40u, 700u }, // Magenta
        { 700u,  40u,  40u }, // Red
        {  40u,  40u, 700u }, // Blue
        { 120u, 120u, 120u }, // Dark neutral gray
    };

    const uint32_t sweep_y0 = (frame_seq * 16u) % height;
    const uint32_t sweep_h = std::max<uint32_t>(height / 20u, 8u);
    const uint32_t scale = (scale_q8 > 0u) ? scale_q8 : 256u;
    const uint32_t rtint = (r_tint_q8 > 0u) ? r_tint_q8 : 256u;
    const uint32_t btint = (b_tint_q8 > 0u) ? b_tint_q8 : 256u;

    std::vector<uint16_t> row10(width);
    for (uint32_t y = 0u; y < height; ++y) {
        const bool in_sweep = (y >= sweep_y0 && y < sweep_y0 + sweep_h) ||
                              (sweep_y0 + sweep_h > height && y < (sweep_y0 + sweep_h - height));
        for (uint32_t x = 0u; x < width; ++x) {
            uint32_t r_lin, g_lin, b_lin;
            if (in_sweep) {
                // Smooth horizontal neutral gradient in the animated motion bar
                const uint32_t grad = (x * 760u) / width;
                r_lin = grad;
                g_lin = grad;
                b_lin = grad;
            } else {
                const uint32_t bar = (x * 8u) / width;
                r_lin = kBars[bar][0];
                g_lin = kBars[bar][1];
                b_lin = kBars[bar][2];
            }

            r_lin = (r_lin * scale * rtint) >> 16;
            g_lin = (g_lin * scale) >> 8;
            b_lin = (b_lin * scale * btint) >> 16;

            const uint8_t ph = bayer_color_at(bayer_order, x, y);
            uint32_t ch = (ph == 0u) ? r_lin : ((ph == 3u) ? b_lin : g_lin);
            ch += black_level;
            if (ch > 1023u) ch = 1023u;
            row10[x] = static_cast<uint16_t>(ch);
        }
        uint8_t *dst = raw_buf + static_cast<size_t>(y) * stride;
        if (stride > min_row) {
            std::memset(dst + min_row, 0, stride - min_row);
        }
        if (!tb376fc_isp_pack_raw10_row(row10.data(), width, dst, stride)) {
            return -3;
        }
    }
    return 0;
}

static_assert(sizeof(Tb376fcMetalIspUniforms) == 128u, "Tb376fcMetalIspUniforms must be 128 bytes");

bool tb376fc_metal_isp_can_use_gpu(const Tb376fcIspParams *params,
                                   size_t raw_buf_bytes,
                                   size_t y_plane_bytes,
                                   size_t uv_plane_bytes) {
    if (!params) return false;
    const Tb376fcIspParams &p = *params;
    const bool wants_quad = (p.demosaic_mode == TB376FC_DEMOSAIC_QUAD_2X2) ||
        (p.demosaic_mode == TB376FC_DEMOSAIC_AUTO &&
         p.out_width <= (p.raw_width / 2u) && p.out_height <= (p.raw_height / 2u));
    if (!wants_quad) return false;
    if (p.raw_packing != TB376FC_ISP_RAW_MIPI10) return false;
    if (p.raw_width < 4u || p.raw_height < 4u ||
        (p.raw_width & 3u) != 0u || (p.raw_height & 1u) != 0u) {
        return false;
    }
    if (p.out_width < 4u || p.out_height < 2u ||
        (p.out_width & 3u) != 0u || (p.out_height & 1u) != 0u) {
        return false;
    }
    const size_t min_raw_row = (static_cast<size_t>(p.raw_width) / 4u) * 5u;
    if (p.raw_stride < min_raw_row) return false;
    if (p.y_stride < p.out_width || p.uv_stride < p.out_width) return false;
    if ((p.y_stride & 3u) != 0u || (p.uv_stride & 3u) != 0u) return false;
    if (static_cast<uint64_t>(p.raw_stride) * static_cast<uint64_t>(p.raw_height) >
        static_cast<uint64_t>(raw_buf_bytes)) {
        return false;
    }
    if (static_cast<uint64_t>(p.y_stride) * static_cast<uint64_t>(p.out_height) >
        static_cast<uint64_t>(y_plane_bytes)) {
        return false;
    }
    if (static_cast<uint64_t>(p.uv_stride) * static_cast<uint64_t>(p.out_height / 2u) >
        static_cast<uint64_t>(uv_plane_bytes)) {
        return false;
    }
    return true;
}

bool tb376fc_metal_isp_can_use_gpu_fullres(const Tb376fcIspParams *params,
                                           size_t raw_buf_bytes,
                                           size_t y_plane_bytes,
                                           size_t uv_plane_bytes) {
    if (!params) return false;
    const Tb376fcIspParams &p = *params;
    if (!isp_wants_fullres_gpu(p)) return false;
    if (p.raw_packing != TB376FC_ISP_RAW_MIPI10) return false;
    if (p.raw_width < 4u || p.raw_height < 4u ||
        p.raw_width > 65535u || p.raw_height > 65535u ||
        (p.raw_width & 3u) != 0u || (p.raw_height & 1u) != 0u) {
        return false;
    }
    if (p.out_width < 4u || p.out_height < 2u ||
        p.out_width > p.raw_width || p.out_height > p.raw_height ||
        (p.out_width & 3u) != 0u || (p.out_height & 1u) != 0u) {
        return false;
    }
    const size_t min_raw_row = (static_cast<size_t>(p.raw_width) / 4u) * 5u;
    if (p.raw_stride < min_raw_row) return false;
    if (p.y_stride < p.out_width || p.uv_stride < p.out_width) return false;
    if ((p.y_stride & 3u) != 0u || (p.uv_stride & 3u) != 0u) return false;
    if (static_cast<uint64_t>(p.raw_stride) * static_cast<uint64_t>(p.raw_height) >
        static_cast<uint64_t>(raw_buf_bytes)) {
        return false;
    }
    if (static_cast<uint64_t>(p.y_stride) * static_cast<uint64_t>(p.out_height) >
        static_cast<uint64_t>(y_plane_bytes)) {
        return false;
    }
    if (static_cast<uint64_t>(p.uv_stride) * static_cast<uint64_t>(p.out_height / 2u) >
        static_cast<uint64_t>(uv_plane_bytes)) {
        return false;
    }
    return true;
}

void tb376fc_metal_isp_fill_uniforms(const Tb376fcIspParams *params,
                                     Tb376fcMetalIspUniforms *out_uniforms) {
    if (!out_uniforms) return;
    std::memset(out_uniforms, 0, sizeof(*out_uniforms));
    if (!params) return;

    const Tb376fcIspParams &p = *params;
    const uint32_t bl = (p.black_level < 1000u) ? p.black_level : 0u;
    const ChannelScaleQ12 sc = compute_channel_scales(p);
    const bool is_fullres = isp_wants_fullres_gpu(p);

    Tb376fcMetalIspUniforms &u = *out_uniforms;
    if (is_fullres) {
        const Tb376fcIspFullresCrop fcrop = tb376fc_isp_compute_fullres_crop(
            p.raw_width, p.raw_height, p.out_width, p.out_height);
        u.raw_cfg[0] = p.raw_width;
        u.raw_cfg[1] = p.raw_height;
        u.raw_cfg[2] = p.raw_stride;
        u.raw_cfg[3] = static_cast<uint32_t>(p.bayer_order);
        u.flags[0]   = p.mirror_x ? 1u : 0u;
        u.flags[1]   = ((fcrop.rh & 0xffffu) << 16u) | (fcrop.rw & 0xffffu);
        u.flags[2]   = fcrop.rx;
        u.flags[3]   = fcrop.ry;
    } else {
        const Tb376fcIspQuadCrop crop = tb376fc_isp_compute_quad_crop(
            p.raw_width, p.raw_height, p.out_width, p.out_height);
        u.raw_cfg[0] = crop.qw << 1u;
        u.raw_cfg[1] = crop.qh << 1u;
        u.raw_cfg[2] = p.raw_stride;
        u.raw_cfg[3] = static_cast<uint32_t>(p.bayer_order);
        u.flags[0]   = p.mirror_x ? 1u : 0u;
        u.flags[1]   = 0u;
        u.flags[2]   = crop.qx;
        u.flags[3]   = crop.qy;
    }
    u.out_cfg[0] = p.out_width;
    u.out_cfg[1] = p.out_height;
    u.out_cfg[2] = p.y_stride >> 2u;
    u.out_cfg[3] = p.uv_stride >> 2u;
    u.isp_cfg[0] = bl;
    u.isp_cfg[1] = sc.r;
    u.isp_cfg[2] = sc.g;
    u.isp_cfg[3] = sc.b;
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
    u.ccm_cfg[2] = p.full_range ? 1u : 0u;
    u.ccm_cfg[3] = is_fullres ? 1u : 0u;
}

uint8_t tb376fc_isp_luma_full_to_video(uint8_t y_full) {
    return static_cast<uint8_t>(16u + ((static_cast<uint32_t>(y_full) * 219u + 127u) / 255u));
}

void tb376fc_metal_isp_compute_3a_stats(const Tb376fcIspParams *params,
                                        const uint8_t *raw_buf,
                                        const uint8_t *y_plane,
                                        Tb376fcIspStats *out_stats) {
    if (!out_stats) return;
    std::memset(out_stats, 0, sizeof(*out_stats));
    if (!params || !raw_buf || !y_plane ||
        params->out_width == 0u || params->out_height == 0u ||
        params->raw_width < 4u || params->raw_height < 4u) {
        out_stats->mean_luma = 16u;
        return;
    }

    const Tb376fcIspParams &p = *params;
    Tb376fcIspStats &stats = *out_stats;
    const uint16_t bl = (p.black_level < 1000u) ? p.black_level : 0u;
    const ChannelScaleQ12 sc = compute_channel_scales(p);
    const uint32_t neutral_q12 = sc.neutral;
    const bool is_fullres = isp_wants_fullres_gpu(p);
    const Tb376fcIspQuadCrop crop = tb376fc_isp_compute_quad_crop(
        p.raw_width, p.raw_height, p.out_width, p.out_height);
    const Tb376fcIspFullresCrop fcrop = tb376fc_isp_compute_fullres_crop(
        p.raw_width, p.raw_height, p.out_width, p.out_height);

    auto read_mipi10_px = [&](uint32_t rx, uint32_t ry) -> uint16_t {
        const size_t base = static_cast<size_t>(ry) * p.raw_stride + static_cast<size_t>(rx >> 2u) * 5u;
        const uint32_t lane = rx & 3u;
        const uint16_t hi = raw_buf[base + lane];
        const uint16_t lsb = raw_buf[base + 4u];
        const uint16_t v = static_cast<uint16_t>((hi << 2u) | ((lsb >> (lane << 1u)) & 3u));
        return sub_bl(v, bl);
    };

    const uint32_t grid_x = 32u;
    const uint32_t grid_y = 24u;
    for (uint32_t gy = 0u; gy < grid_y; ++gy) {
        const uint32_t oy = ((gy * 2u + 1u) * p.out_height) / (grid_y * 2u);
        const uint32_t eff_oy = p.flip_y ? (p.out_height - 1u - oy) : oy;
        uint32_t ry = 0u;
        if (is_fullres) {
            ry = (fcrop.ry + static_cast<uint32_t>((static_cast<uint64_t>(eff_oy) * fcrop.rh) / p.out_height)) & ~1u;
            if (ry + 1u >= p.raw_height) ry = (p.raw_height - 2u) & ~1u;
        } else {
            const uint32_t qy = crop.qy + static_cast<uint32_t>((static_cast<uint64_t>(eff_oy) * crop.qh) / p.out_height);
            ry = qy << 1u;
        }
        const bool cy = (oy >= (p.out_height >> 2u)) && (oy < (p.out_height - (p.out_height >> 2u)));

        for (uint32_t gx = 0u; gx < grid_x; ++gx) {
            const uint32_t ox = ((gx * 2u + 1u) * p.out_width) / (grid_x * 2u);
            const uint32_t eff_ox = p.mirror_x ? (p.out_width - 1u - ox) : ox;
            uint32_t rx = 0u;
            if (is_fullres) {
                rx = (fcrop.rx + static_cast<uint32_t>((static_cast<uint64_t>(eff_ox) * fcrop.rw) / p.out_width)) & ~1u;
                if (rx + 1u >= p.raw_width) rx = (p.raw_width - 2u) & ~1u;
            } else {
                const uint32_t qx = crop.qx + static_cast<uint32_t>((static_cast<uint64_t>(eff_ox) * crop.qw) / p.out_width);
                rx = qx << 1u;
            }

            const uint16_t px00 = read_mipi10_px(rx,      ry);
            const uint16_t px10 = read_mipi10_px(rx + 1u, ry);
            const uint16_t px01 = read_mipi10_px(rx,      ry + 1u);
            const uint16_t px11 = read_mipi10_px(rx + 1u, ry + 1u);

            uint16_t rl = 0u, gl = 0u, blc = 0u;
            quad_to_rgb10(p.bayer_order, px00, px10, px01, px11, rl, gl, blc);

            const uint32_t rn = apply_scale_q12(rl, neutral_q12);
            const uint32_t gn = apply_scale_q12(gl, neutral_q12);
            const uint32_t bn = apply_scale_q12(blc, neutral_q12);
            if (awb_pixel_valid(rn, gn, bn)) {
                stats.sum_r += rn;
                stats.sum_g += gn;
                stats.sum_b += bn;
                stats.awb_samples += 1u;
            }

            const uint8_t y_raw = y_plane[static_cast<size_t>(oy) * p.y_stride + ox];
            const uint8_t yv = p.full_range ? tb376fc_isp_luma_full_to_video(y_raw) : y_raw;
            if (yv >= 228u) {
                stats.highlight_samples += 1u;
            }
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
    finalize_highlight_stats(stats);
    tb376fc_isp_compute_focus_stats_ex(y_plane, p.out_width, p.out_height, p.y_stride, p.full_range, &stats);
}

} // extern "C"
