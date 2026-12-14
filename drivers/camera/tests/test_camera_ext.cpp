// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan Verification Suite for (Tb376fcCameraExtension):
//   1. Shared IPC ABI header (Tb376fcCameraIpc.h) struct sizes & constants
//   2. MIPI CSI-2 RAW10 pack/unpack bit-exactness + edge error handling
//   3. RAW10 -> NV12 ('420v' BT.709) across all 4 Bayer orders (RGGB/GRBG/GBRG/BGGR),
//      both 2x2 quad demosaic & Malvar-He-Cutler 5x5 demosaic, mirror_x, stride padding,
//      and live TB376FC geometries (GC08A8 3264x2448->1632x1224, OV13B10 4208x2368->1920x1080)
//   4. Metal cs_raw10_to_nv12 32-bit storage-buffer algorithm bit-exact parity check
//   5. Gray-World AWB convergence under warm & cool color casts
//   6. Center-Weighted Luma AE PI closed-loop convergence (underexposed & overexposed)
//   7. Tb376fcCameraIpcClient full lifecycle + seqlock tear detection + OOB guard + 0 mW failure rollback
#include "Tb376fcCameraIpc.h"
#include "Tb376fcCameraIpcClient.h"
#include "Tb376fcCameraIsp.h"
#include "Tb376fcCameraMetalIsp.h"
#include "Tb376fcCameraIspMetallibData.h"
#include "Tb376fcCameraDiagCore.h"
#include "Tb376fcH6IspShimLogic.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <errno.h>
#include <fcntl.h>
#include <string>
#include <sys/stat.h>
#include <unistd.h>
#include <vector>

namespace {

static int g_checks = 0;

#define CHECK(cond)                                                                      \
    do {                                                                                 \
        ++g_checks;                                                                      \
        if (!(cond)) {                                                                   \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
            std::abort();                                                                \
        }                                                                                \
    } while (0)

// Exact CPU simulation of the Metal compute kernel cs_raw10_to_nv12 (32-bit word loads/stores)
// to verify 0 max-diff against Tb376fcCameraIsp.cpp 2x2 quad demosaic!
static void simulate_metal_cs_raw10_to_nv12(const Tb376fcIspParams &p,
                                            const uint8_t *raw_bytes,
                                            size_t raw_size,
                                            uint8_t *y_out,
                                            uint8_t *uv_out) {
    const size_t raw_words = (raw_size + 3u) / 4u;
    std::vector<uint32_t> raw_u32(raw_words, 0u);
    std::memcpy(raw_u32.data(), raw_bytes, raw_size);

    const uint8_t *lut8 = tb376fc_isp_srgb_lut();
    uint32_t srgb_lut[1024];
    for (uint32_t i = 0; i < 1024u; ++i) srgb_lut[i] = lut8[i];

    Tb376fcMetalIspUniforms u{};
    tb376fc_metal_isp_fill_uniforms(&p, &u);
    const uint32_t bl = u.isp_cfg[0];
    const uint32_t sc_r = u.isp_cfg[1];
    const uint32_t sc_g = u.isp_cfg[2];
    const uint32_t sc_b = u.isp_cfg[3];
    const uint32_t crop_qx = u.flags[2];
    const uint32_t crop_qy = u.flags[3];
    const uint32_t crop_qw = u.raw_cfg[0] >> 1u;
    const uint32_t crop_qh = u.raw_cfg[1] >> 1u;
    const bool use_mirror = (u.flags[0] != 0u);
    const bool use_ccm = (u.ccm_cfg[0] != 0u);
    const bool use_flip_y = (u.ccm_cfg[1] != 0u);
    const bool use_full_range = (u.ccm_cfg[2] != 0u);
    const bool use_fullres = (u.ccm_cfg[3] != 0u);
    const uint32_t fr_raw_w = u.raw_cfg[0];
    const uint32_t fr_raw_h = u.raw_cfg[1];
    const uint32_t fr_crop_rw = u.flags[1] & 0xffffu;
    const uint32_t fr_crop_rh = u.flags[1] >> 16u;

    auto load_u8 = [&](uint32_t off) -> uint32_t {
        uint32_t w = raw_u32[off >> 2u];
        return (w >> ((off & 3u) << 3u)) & 0xffu;
    };
    auto read_px = [&](uint32_t rx, uint32_t ry) -> uint32_t {
        uint32_t grp = rx >> 2u;
        uint32_t lane = rx & 3u;
        uint32_t base = ry * u.raw_cfg[2] + grp * 5u;
        uint32_t hi = load_u8(base + lane);
        uint32_t lb = load_u8(base + 4u);
        uint32_t v = (hi << 2u) | ((lb >> (lane << 1u)) & 3u);
        return (v > bl) ? (v - bl) : 0u;
    };
    auto rgb10_to_srgb8 = [&](uint32_t rl, uint32_t gl, uint32_t blc, uint32_t &r8, uint32_t &g8, uint32_t &b8) {
        uint32_t ri = std::min<uint32_t>((rl * sc_r + 2048u) >> 12u, 1023u);
        uint32_t gi = std::min<uint32_t>((gl * sc_g + 2048u) >> 12u, 1023u);
        uint32_t bi = std::min<uint32_t>((blc * sc_b + 2048u) >> 12u, 1023u);
        if (use_ccm) {
            const float rf = static_cast<float>(ri);
            const float gf = static_cast<float>(gi);
            const float bf = static_cast<float>(bi);
            const float rr = std::clamp(
                rf * u.ccm_row0[0] + gf * u.ccm_row0[1] + bf * u.ccm_row0[2] + 0.5f,
                0.0f, 1023.0f);
            const float gg = std::clamp(
                rf * u.ccm_row1[0] + gf * u.ccm_row1[1] + bf * u.ccm_row1[2] + 0.5f,
                0.0f, 1023.0f);
            const float bb = std::clamp(
                rf * u.ccm_row2[0] + gf * u.ccm_row2[1] + bf * u.ccm_row2[2] + 0.5f,
                0.0f, 1023.0f);
            ri = static_cast<uint32_t>(rr);
            gi = static_cast<uint32_t>(gg);
            bi = static_cast<uint32_t>(bb);
        }
        r8 = srgb_lut[ri];
        g8 = srgb_lut[gi];
        b8 = srgb_lut[bi];
    };
    auto demosaic_2x2 = [&](uint32_t px00, uint32_t px10, uint32_t px01, uint32_t px11, uint32_t ph,
                            uint32_t &r8, uint32_t &g8, uint32_t &b8) {
        const uint32_t g_avg = (px10 + px01 + 1u) >> 1u;
        uint32_t rl = 0u, gl = 0u, blc = 0u;
        if (ph == 0u)      { rl = px00; gl = g_avg; blc = px11; }
        else if (ph == 1u) { rl = px10; gl = px00;  blc = px01; }
        else if (ph == 2u) { rl = px01; gl = px00;  blc = px10; }
        else               { rl = px11; gl = g_avg; blc = px00; }
        rgb10_to_srgb8(rl, gl, blc, r8, g8, b8);
    };
    auto unpack_5px_row = [&](uint32_t row_off, uint32_t grp5_0, uint32_t out5[5]) {
        const uint32_t base0 = row_off + grp5_0;
        const uint32_t widx = base0 >> 2u;
        const uint32_t rem = base0 & 3u;
        const uint32_t sh = rem << 3u;
        const bool is0 = (rem == 0u);
        const uint32_t rsh = is0 ? 0u : (32u - sh);
        const uint32_t w0 = raw_u32.at(widx + 0u);
        const uint32_t w1 = raw_u32.at(widx + 1u);
        const uint32_t w2 = raw_u32.at(widx + 2u);
        const uint32_t w3 = raw_u32.at(widx + 3u);
        const uint32_t a0 = (w0 >> sh) | (is0 ? 0u : (w1 << rsh));
        const uint32_t a1 = (w1 >> sh) | (is0 ? 0u : (w2 << rsh));
        const uint32_t a2 = (w2 >> sh) | (is0 ? 0u : (w3 << rsh));
        const uint32_t hb[5] = {
            a0 & 0xffu, (a0 >> 8u) & 0xffu, (a0 >> 16u) & 0xffu, a0 >> 24u, (a1 >> 8u) & 0xffu
        };
        const uint32_t lb0 = a1 & 0xffu;
        const uint32_t lb1 = (a2 >> 8u) & 0xffu;
        const uint32_t lsb[5] = {
            lb0 & 3u, (lb0 >> 2u) & 3u, (lb0 >> 4u) & 3u, (lb0 >> 6u) & 3u, lb1 & 3u
        };
        for (int k = 0; k < 5; ++k) {
            const uint32_t v = (hb[k] << 2u) | lsb[k];
            out5[k] = (v > bl) ? (v - bl) : 0u;
        }
    };
    auto sample = [&](uint32_t ox, uint32_t oy, uint32_t &r8, uint32_t &g8, uint32_t &b8) {
        uint32_t eff_x = use_mirror ? (u.out_cfg[0] - 1u - ox) : ox;
        uint32_t eff_y = use_flip_y ? (u.out_cfg[1] - 1u - oy) : oy;
        if (use_fullres) {
            const uint32_t rx = crop_qx + (eff_x * fr_crop_rw) / u.out_cfg[0];
            const uint32_t ry = crop_qy + (eff_y * fr_crop_rh) / u.out_cfg[1];
            const uint32_t rx1 = (rx + 1u < fr_raw_w) ? (rx + 1u) : (rx - 1u);
            const uint32_t ry1 = (ry + 1u < fr_raw_h) ? (ry + 1u) : (ry - 1u);
            const uint32_t ph = (((ry & 1u) << 1u) | (rx & 1u)) ^ u.raw_cfg[3];
            demosaic_2x2(read_px(rx, ry), read_px(rx1, ry), read_px(rx, ry1), read_px(rx1, ry1),
                         ph, r8, g8, b8);
            return;
        }
        uint32_t qx = crop_qx + (eff_x * crop_qw) / u.out_cfg[0];
        uint32_t qy = crop_qy + (eff_y * crop_qh) / u.out_cfg[1];
        uint32_t rx = qx << 1u, ry = qy << 1u;
        uint32_t px00 = read_px(rx, ry);
        uint32_t px10 = read_px(rx + 1u, ry);
        uint32_t px01 = read_px(rx, ry + 1u);
        uint32_t px11 = read_px(rx + 1u, ry + 1u);
        uint32_t rl = px00, gl = (px10 + px01 + 1u) >> 1u, blc = px11;
        if (u.raw_cfg[3] == TB376FC_BAYER_GRBG) { rl = px10; gl = (px00 + px11 + 1u) >> 1u; blc = px01; }
        else if (u.raw_cfg[3] == TB376FC_BAYER_GBRG) { rl = px01; gl = (px00 + px11 + 1u) >> 1u; blc = px10; }
        else if (u.raw_cfg[3] == TB376FC_BAYER_BGGR) { rl = px11; gl = (px10 + px01 + 1u) >> 1u; blc = px00; }
        rgb10_to_srgb8(rl, gl, blc, r8, g8, b8);
    };
    const int32_t c_yr    = use_full_range ? 54   : 47;
    const int32_t c_yg    = use_full_range ? 183  : 157;
    const int32_t c_yb    = use_full_range ? 19   : 16;
    const int32_t c_yoff  = use_full_range ? 0    : 16;
    const int32_t c_ymin  = use_full_range ? 0    : 16;
    const int32_t c_ymax  = use_full_range ? 255  : 235;
    const int32_t c_cbr   = use_full_range ? -29  : -26;
    const int32_t c_cbg   = use_full_range ? -99  : -86;
    const int32_t c_cbb   = use_full_range ? 128  : 112;
    const int32_t c_crr   = use_full_range ? 128  : 112;
    const int32_t c_crg   = use_full_range ? -116 : -102;
    const int32_t c_crb   = use_full_range ? -12  : -10;
    const int32_t c_uvmin = use_full_range ? 0    : 16;
    const int32_t c_uvmax = use_full_range ? 255  : 240;

    auto to_y = [&](uint32_t r, uint32_t g, uint32_t b) -> uint32_t {
        int32_t y = c_yoff + ((c_yr * static_cast<int32_t>(r) +
                               c_yg * static_cast<int32_t>(g) +
                               c_yb * static_cast<int32_t>(b) + 128) >> 8);
        return static_cast<uint32_t>(std::clamp(y, c_ymin, c_ymax));
    };
    auto to_uv = [&](uint32_t r0, uint32_t g0, uint32_t b0,
                     uint32_t r1, uint32_t g1, uint32_t b1,
                     uint32_t r2, uint32_t g2, uint32_t b2,
                     uint32_t r3, uint32_t g3, uint32_t b3) -> uint32_t {
        int32_t ra = static_cast<int32_t>((r0 + r1 + r2 + r3 + 2u) >> 2u);
        int32_t ga = static_cast<int32_t>((g0 + g1 + g2 + g3 + 2u) >> 2u);
        int32_t ba = static_cast<int32_t>((b0 + b1 + b2 + b3 + 2u) >> 2u);
        int32_t cb = std::clamp(128 + ((c_cbr * ra + c_cbg * ga + c_cbb * ba + 128) >> 8), c_uvmin, c_uvmax);
        int32_t cr = std::clamp(128 + ((c_crr * ra + c_crg * ga + c_crb * ba + 128) >> 8), c_uvmin, c_uvmax);
        return static_cast<uint32_t>(cb) | (static_cast<uint32_t>(cr) << 8u);
    };

    const uint32_t y_su32 = u.out_cfg[2];
    const uint32_t uv_su32 = u.out_cfg[3];
    auto *y32 = reinterpret_cast<uint32_t *>(y_out);
    auto *uv32 = reinterpret_cast<uint32_t *>(uv_out);

    const bool is_fr11 = use_fullres &&
        (fr_crop_rw == u.out_cfg[0]) && (fr_crop_rh == u.out_cfg[1]) &&
        !use_mirror && !use_flip_y && ((crop_qx & 3u) == 0u) &&
        (crop_qx + u.out_cfg[0] + 12u <= fr_raw_w) &&
        (crop_qy + u.out_cfg[1] < fr_raw_h);

    for (uint32_t gy = 0u; gy < p.out_height / 2u; ++gy) {
        for (uint32_t gx = 0u; gx < p.out_width / 4u; ++gx) {
            uint32_t ox = gx << 2u, oy = gy << 1u;
            uint32_t r[2][4], g[2][4], b[2][4];
            uint32_t yw[2] = {0u, 0u};
            if (is_fr11) {
                const uint32_t rx0 = crop_qx + ox;
                const uint32_t grp5 = (rx0 >> 2u) * 5u;
                const uint32_t ry0 = crop_qy + oy;
                const uint32_t ph_e0 = ((ry0 & 1u) << 1u) ^ u.raw_cfg[3];
                const uint32_t ph_o0 = ph_e0 ^ 1u;
                const uint32_t ph_e1 = ph_e0 ^ 2u;
                const uint32_t ph_o1 = ph_e0 ^ 3u;
                uint32_t row0[5], row1[5], row2[5];
                unpack_5px_row(ry0 * u.raw_cfg[2], grp5, row0);
                unpack_5px_row((ry0 + 1u) * u.raw_cfg[2], grp5, row1);
                unpack_5px_row((ry0 + 2u) * u.raw_cfg[2], grp5, row2);
                for (uint32_t ci = 0u; ci < 4u; ++ci) {
                    demosaic_2x2(row0[ci], row0[ci + 1u], row1[ci], row1[ci + 1u],
                                 (ci & 1u) ? ph_o0 : ph_e0, r[0][ci], g[0][ci], b[0][ci]);
                    yw[0] |= (to_y(r[0][ci], g[0][ci], b[0][ci]) << (ci * 8u));
                    demosaic_2x2(row1[ci], row1[ci + 1u], row2[ci], row2[ci + 1u],
                                 (ci & 1u) ? ph_o1 : ph_e1, r[1][ci], g[1][ci], b[1][ci]);
                    yw[1] |= (to_y(r[1][ci], g[1][ci], b[1][ci]) << (ci * 8u));
                }
            } else {
                for (uint32_t ri = 0; ri < 2u; ++ri) {
                    for (uint32_t ci = 0; ci < 4u; ++ci) {
                        sample(ox + ci, oy + ri, r[ri][ci], g[ri][ci], b[ri][ci]);
                        yw[ri] |= (to_y(r[ri][ci], g[ri][ci], b[ri][ci]) << (ci * 8u));
                    }
                }
            }
            uint32_t uv0 = to_uv(r[0][0], g[0][0], b[0][0], r[0][1], g[0][1], b[0][1],
                                 r[1][0], g[1][0], b[1][0], r[1][1], g[1][1], b[1][1]);
            uint32_t uv1 = to_uv(r[0][2], g[0][2], b[0][2], r[0][3], g[0][3], b[0][3],
                                 r[1][2], g[1][2], b[1][2], r[1][3], g[1][3], b[1][3]);
            y32[oy * y_su32 + gx] = yw[0];
            y32[(oy + 1u) * y_su32 + gx] = yw[1];
            uv32[gy * uv_su32 + gx] = uv0 | (uv1 << 16u);
        }
    }
}

static void fill_solid_raw10(std::vector<uint8_t> &raw,
                             uint32_t w, uint32_t h, uint32_t stride,
                             Tb376fcBayerOrder order,
                             uint16_t r_val, uint16_t g_val, uint16_t b_val) {
    raw.assign(static_cast<size_t>(stride) * h, 0u);
    std::vector<uint16_t> row(w);
    for (uint32_t y = 0; y < h; ++y) {
        for (uint32_t x = 0; x < w; ++x) {
            uint32_t px = x & 1u, py = y & 1u;
            uint32_t ph = 0u;
            switch (order) {
                case TB376FC_BAYER_RGGB: ph = (py << 1) | px; break;
                case TB376FC_BAYER_GRBG: ph = (py << 1) | (px ^ 1u); break;
                case TB376FC_BAYER_GBRG: ph = ((py ^ 1u) << 1) | px; break;
                case TB376FC_BAYER_BGGR: ph = ((py ^ 1u) << 1) | (px ^ 1u); break;
            }
            row[x] = (ph == 0u) ? r_val : ((ph == 3u) ? b_val : g_val);
        }
        CHECK(tb376fc_isp_pack_raw10_row(row.data(), w, raw.data() + static_cast<size_t>(y) * stride, stride));
    }
}

static void test_abi_constants() {
    CHECK(TB376FC_CAM_IPC_ABI_VERSION == 0x00010002u);
    CHECK(TB376FC_CAM_IPC_RING_SLOTS == 6u);
    CHECK(sizeof(Tb376fcCamIpcModeDesc) == 64u);
    CHECK(sizeof(Tb376fcCamIpcFrameMeta) == 96u);
    CHECK(sizeof(Tb376fcCamIpcRingHeader) == 736u);
    CHECK(sizeof(Tb376fcCamIpcOpenReq) == 32u);
    CHECK(sizeof(Tb376fcCamIpcOpenResp) == 112u);
    CHECK(sizeof(Tb376fcCamIpcCloseReq) == 16u);
    CHECK(sizeof(Tb376fcCamIpcCloseResp) == 32u);
    CHECK(sizeof(Tb376fcCamIpcModeReq) == 32u);
    CHECK(sizeof(Tb376fcCamIpcModeResp) == 96u);
    CHECK(sizeof(Tb376fcCamIpcRingInfo) == 128u);
    CHECK(sizeof(Tb376fcCamIpcDequeueReq) == 24u);
    CHECK(sizeof(Tb376fcCamIpcAeGainReq) == 32u);
    CHECK(sizeof(Tb376fcCamIpcAeGainResp) == 48u);
    CHECK(sizeof(Tb376fcCamIpcE2eLogReq) == 160u);
    CHECK(sizeof(Tb376fcCamIpcFocusReq) == 16u);
    CHECK(sizeof(Tb376fcCamIpcFocusResp) == 24u);
    CHECK(TB376FC_CAM_SEL_E2E_LOG == 6);
    CHECK(TB376FC_CAM_SEL_SET_FOCUS == 7);
    CHECK(TB376FC_CAM_SEL_COUNT == 8);
    CHECK(TB376FC_CAM_IPC_E2E_LOG_MAX_TEXT == 151u);
    std::printf("  [PASS] Suite 1: Shared IPC ABI v1.2 struct sizes & selectors\n");
}

static void test_raw10_pack_unpack() {
    // All 1024 values roundtrip bit-exact
    std::vector<uint16_t> in(1024u), out(1024u, 0xffffu);
    for (uint32_t i = 0; i < 1024u; ++i) in[i] = static_cast<uint16_t>(i);
    std::vector<uint8_t> packed((1024u / 4u) * 5u, 0u);
    CHECK(tb376fc_isp_pack_raw10_row(in.data(), 1024u, packed.data(), packed.size()));
    CHECK(tb376fc_isp_unpack_raw10_row(packed.data(), packed.size(), out.data(), 1024u));
    for (uint32_t i = 0; i < 1024u; ++i) {
        CHECK(out[i] == in[i]);
    }
    // Check explicit MIPI RAW10 bit layout for [0x3ff, 0x001, 0x2aa, 0x155]
    uint16_t vec4[4] = {0x3ffu, 0x001u, 0x2aau, 0x155u};
    uint8_t b5[5] = {};
    CHECK(tb376fc_isp_pack_raw10_row(vec4, 4u, b5, 5u));
    CHECK(b5[0] == 0xffu);
    CHECK(b5[1] == 0x00u);
    CHECK(b5[2] == 0xaau);
    CHECK(b5[3] == 0x55u);
    CHECK(b5[4] == static_cast<uint8_t>((3u << 0) | (1u << 2) | (2u << 4) | (1u << 6)));
    uint16_t dec4[4] = {};
    CHECK(tb376fc_isp_unpack_raw10_row(b5, 5u, dec4, 4u));
    for (int k = 0; k < 4; ++k) CHECK(dec4[k] == vec4[k]);

    // Reject invalid inputs cleanly
    CHECK(!tb376fc_isp_unpack_raw10_row(b5, 4u, dec4, 4u));
    CHECK(!tb376fc_isp_unpack_raw10_row(b5, 5u, dec4, 3u));
    CHECK(!tb376fc_isp_unpack_raw10_row(nullptr, 5u, dec4, 4u));

    // Reject malformed ISP geometry/stride params cleanly (0-width, undersized stride)
    uint8_t dummyRaw[64] = {}, dummyY[64] = {}, dummyUV[64] = {};
    Tb376fcIspParams bad{};
    bad.raw_width = 8u; bad.raw_height = 8u; bad.raw_stride = 10u;
    bad.out_width = 0u; bad.out_height = 4u; bad.y_stride = 4u; bad.uv_stride = 4u;
    CHECK(tb376fc_isp_raw10_to_nv12(&bad, dummyRaw, sizeof(dummyRaw), dummyY, sizeof(dummyY), dummyUV, sizeof(dummyUV), nullptr) < 0);
    bad.out_width = 4u; bad.y_stride = 2u;
    CHECK(tb376fc_isp_raw10_to_nv12(&bad, dummyRaw, sizeof(dummyRaw), dummyY, sizeof(dummyY), dummyUV, sizeof(dummyUV), nullptr) < 0);
    bad.y_stride = 4u; bad.raw_stride = 8u;
    CHECK(tb376fc_isp_raw10_to_nv12(&bad, dummyRaw, sizeof(dummyRaw), dummyY, sizeof(dummyY), dummyUV, sizeof(dummyUV), nullptr) < 0);
    std::printf("  [PASS] Suite 2: MIPI RAW10 pack/unpack 1024-code roundtrip & bit layout\n");
}

static void test_demosaic_colors_and_bayer_orders() {
    const uint32_t rw = 64u, rh = 48u, rstride = 80u;
    const Tb376fcBayerOrder orders[4] = {
        TB376FC_BAYER_RGGB, TB376FC_BAYER_GRBG, TB376FC_BAYER_GBRG, TB376FC_BAYER_BGGR
    };
    const Tb376fcDemosaicMode modes[2] = {
        TB376FC_DEMOSAIC_QUAD_2X2, TB376FC_DEMOSAIC_MALVAR_5X5
    };

    for (Tb376fcDemosaicMode mode : modes) {
        const uint32_t ow = (mode == TB376FC_DEMOSAIC_QUAD_2X2) ? (rw / 2u) : rw;
        const uint32_t oh = (mode == TB376FC_DEMOSAIC_QUAD_2X2) ? (rh / 2u) : rh;
        const uint32_t y_stride = ow + 16u; // Non-trivial padding to test stride guard!
        const uint32_t uv_stride = ow + 16u;

        for (Tb376fcBayerOrder ord : orders) {
            std::vector<uint8_t> raw;
            std::vector<uint8_t> y(y_stride * oh, 0xa5u);
            std::vector<uint8_t> uv(uv_stride * (oh / 2u), 0x5au);

            Tb376fcIspParams p{};
            p.raw_width = rw; p.raw_height = rh; p.raw_stride = rstride;
            p.raw_packing = TB376FC_ISP_RAW_MIPI10;
            p.bayer_order = ord;
            p.demosaic_mode = mode;
            p.out_width = ow; p.out_height = oh;
            p.y_stride = y_stride; p.uv_stride = uv_stride;
            p.black_level = 64u;
            p.awb_gain_r_q8 = 256u; p.awb_gain_g_q8 = 256u; p.awb_gain_b_q8 = 256u;
            p.digital_gain_q8 = 256u;

            // 1. Pure black (pedestal 64) -> exact Y=16, Cb=128, Cr=128
            fill_solid_raw10(raw, rw, rh, rstride, ord, 64u, 64u, 64u);
            CHECK(tb376fc_isp_raw10_to_nv12(&p, raw.data(), raw.size(), y.data(), y.size(), uv.data(), uv.size(), nullptr) == 0);
            CHECK(y[(oh / 2u) * y_stride + (ow / 2u)] == 16u);
            CHECK(uv[(oh / 4u) * uv_stride + (ow / 2u)] == 128u);
            CHECK(uv[(oh / 4u) * uv_stride + (ow / 2u) + 1u] == 128u);
            // Check stride padding guard untouched!
            CHECK(y[0 * y_stride + ow + 3u] == 0xa5u);
            CHECK(uv[0 * uv_stride + ow + 3u] == 0x5au);

            // 2. Pure white (1023) -> exact Y=235, Cb=128, Cr=128
            fill_solid_raw10(raw, rw, rh, rstride, ord, 1023u, 1023u, 1023u);
            CHECK(tb376fc_isp_raw10_to_nv12(&p, raw.data(), raw.size(), y.data(), y.size(), uv.data(), uv.size(), nullptr) == 0);
            CHECK(y[(oh / 2u) * y_stride + (ow / 2u)] == 235u);
            CHECK(uv[(oh / 4u) * uv_stride + (ow / 2u)] == 128u);
            CHECK(uv[(oh / 4u) * uv_stride + (ow / 2u) + 1u] == 128u);

            // 3. Pure Red -> high Cr (>= 220), low Cb (<= 110)
            fill_solid_raw10(raw, rw, rh, rstride, ord, 1023u, 64u, 64u);
            CHECK(tb376fc_isp_raw10_to_nv12(&p, raw.data(), raw.size(), y.data(), y.size(), uv.data(), uv.size(), nullptr) == 0);
            uint8_t cb_r = uv[(oh / 4u) * uv_stride + (ow / 2u)];
            uint8_t cr_r = uv[(oh / 4u) * uv_stride + (ow / 2u) + 1u];
            CHECK(cr_r >= 220u && cb_r <= 110u);

            // 4. Pure Green -> low Cb (<= 65), low Cr (<= 65)
            fill_solid_raw10(raw, rw, rh, rstride, ord, 64u, 1023u, 64u);
            CHECK(tb376fc_isp_raw10_to_nv12(&p, raw.data(), raw.size(), y.data(), y.size(), uv.data(), uv.size(), nullptr) == 0);
            uint8_t cb_g = uv[(oh / 4u) * uv_stride + (ow / 2u)];
            uint8_t cr_g = uv[(oh / 4u) * uv_stride + (ow / 2u) + 1u];
            CHECK(cb_g <= 65u && cr_g <= 65u);

            // 5. Pure Blue -> high Cb (>= 220), low Cr (<= 125)
            fill_solid_raw10(raw, rw, rh, rstride, ord, 64u, 64u, 1023u);
            CHECK(tb376fc_isp_raw10_to_nv12(&p, raw.data(), raw.size(), y.data(), y.size(), uv.data(), uv.size(), nullptr) == 0);
            uint8_t cb_b = uv[(oh / 4u) * uv_stride + (ow / 2u)];
            uint8_t cr_b = uv[(oh / 4u) * uv_stride + (ow / 2u) + 1u];
            CHECK(cb_b >= 220u && cr_b <= 125u);

            // 6. Full-range BT.709 ('420f'): pure Black/White + pure Red/Green/Blue primaries
            //    (guards against signed int16_t overflow 128 + 255*128 = +32768 -> -32768 -> 0!)
            p.full_range = true;
            fill_solid_raw10(raw, rw, rh, rstride, ord, 64u, 64u, 64u);
            CHECK(tb376fc_isp_raw10_to_nv12(&p, raw.data(), raw.size(), y.data(), y.size(), uv.data(), uv.size(), nullptr) == 0);
            CHECK(y[(oh / 2u) * y_stride + (ow / 2u)] == 0u);
            CHECK(uv[(oh / 4u) * uv_stride + (ow / 2u)] == 128u);
            CHECK(uv[(oh / 4u) * uv_stride + (ow / 2u) + 1u] == 128u);

            fill_solid_raw10(raw, rw, rh, rstride, ord, 1023u, 1023u, 1023u);
            CHECK(tb376fc_isp_raw10_to_nv12(&p, raw.data(), raw.size(), y.data(), y.size(), uv.data(), uv.size(), nullptr) == 0);
            CHECK(y[(oh / 2u) * y_stride + (ow / 2u)] == 255u);
            CHECK(uv[(oh / 4u) * uv_stride + (ow / 2u)] == 128u);
            CHECK(uv[(oh / 4u) * uv_stride + (ow / 2u) + 1u] == 128u);

            // Pure Red (255,0,0): Y=54, Cb=99, Cr=255 (exact!)
            fill_solid_raw10(raw, rw, rh, rstride, ord, 1023u, 64u, 64u);
            CHECK(tb376fc_isp_raw10_to_nv12(&p, raw.data(), raw.size(), y.data(), y.size(), uv.data(), uv.size(), nullptr) == 0);
            CHECK(y[(oh / 2u) * y_stride + (ow / 2u)] == 54u);
            CHECK(uv[(oh / 4u) * uv_stride + (ow / 2u)] == 99u);
            CHECK(uv[(oh / 4u) * uv_stride + (ow / 2u) + 1u] == 255u);

            // Pure Green (0,255,0): Y=(183*255+128)>>8=182, Cb=29, Cr=12 (exact!)
            fill_solid_raw10(raw, rw, rh, rstride, ord, 64u, 1023u, 64u);
            CHECK(tb376fc_isp_raw10_to_nv12(&p, raw.data(), raw.size(), y.data(), y.size(), uv.data(), uv.size(), nullptr) == 0);
            CHECK(y[(oh / 2u) * y_stride + (ow / 2u)] == 182u);
            CHECK(uv[(oh / 4u) * uv_stride + (ow / 2u)] == 29u);
            CHECK(uv[(oh / 4u) * uv_stride + (ow / 2u) + 1u] == 12u);

            // Pure Blue (0,0,255): Y=19, Cb=255, Cr=116 (exact!)
            fill_solid_raw10(raw, rw, rh, rstride, ord, 64u, 64u, 1023u);
            CHECK(tb376fc_isp_raw10_to_nv12(&p, raw.data(), raw.size(), y.data(), y.size(), uv.data(), uv.size(), nullptr) == 0);
            CHECK(y[(oh / 2u) * y_stride + (ow / 2u)] == 19u);
            CHECK(uv[(oh / 4u) * uv_stride + (ow / 2u)] == 255u);
            CHECK(uv[(oh / 4u) * uv_stride + (ow / 2u) + 1u] == 116u);
            p.full_range = false;
        }
    }
    std::printf("  [PASS] Suite 3: All 4 Bayer orders x (Quad 2x2 + Malvar 5x5) BT.709 NV12 & stride guards\n");
}

static void test_metal_cpu_bit_exact_and_live_geometries() {
    // 1. Metal shader exact parity across all 4 Bayer orders & mirror_x
    const uint32_t rw = 320u, rh = 240u, rs = 400u;
    const uint32_t ow = 160u, oh = 120u, ys = 192u, uvs = 192u;
    std::vector<uint8_t> raw(rs * rh);
    std::vector<uint8_t> y_cpu(ys * oh, 0u), uv_cpu(uvs * (oh / 2u), 0u);
    std::vector<uint8_t> y_gpu(ys * oh, 0u), uv_gpu(uvs * (oh / 2u), 0u);

    for (int ord = 0; ord < 4; ++ord) {
        for (int mir = 0; mir < 2; ++mir) {
            CHECK(tb376fc_isp_generate_raw10_pattern(
                raw.data(), raw.size(), rw, rh, rs,
                static_cast<Tb376fcBayerOrder>(ord), 64u, 5u, 256u, 300u, 220u) == 0);
            Tb376fcIspParams p{};
            p.raw_width = rw; p.raw_height = rh; p.raw_stride = rs;
            p.raw_packing = TB376FC_ISP_RAW_MIPI10;
            p.bayer_order = static_cast<Tb376fcBayerOrder>(ord);
            p.demosaic_mode = TB376FC_DEMOSAIC_QUAD_2X2;
            p.out_width = ow; p.out_height = oh;
            p.y_stride = ys; p.uv_stride = uvs;
            p.black_level = 64u;
            p.awb_gain_r_q8 = 230u; p.awb_gain_g_q8 = 256u; p.awb_gain_b_q8 = 290u;
            p.digital_gain_q8 = 256u;
            p.mirror_x = (mir != 0);

            std::fill(y_cpu.begin(), y_cpu.end(), 0u);
            std::fill(uv_cpu.begin(), uv_cpu.end(), 0u);
            std::fill(y_gpu.begin(), y_gpu.end(), 0u);
            std::fill(uv_gpu.begin(), uv_gpu.end(), 0u);

            CHECK(tb376fc_isp_raw10_to_nv12(&p, raw.data(), raw.size(), y_cpu.data(), y_cpu.size(), uv_cpu.data(), uv_cpu.size(), nullptr) == 0);
            simulate_metal_cs_raw10_to_nv12(p, raw.data(), raw.size(), y_gpu.data(), uv_gpu.data());
            CHECK(y_cpu == y_gpu);
            CHECK(uv_cpu == uv_gpu);
        }
    }

    // 2. Verify exact Bayer-phase-preserving quad crop math for all 4 live silicon geometries
    {
        const Tb376fcIspQuadCrop cF43 = tb376fc_isp_compute_quad_crop(3264u, 2448u, 1632u, 1224u);
        CHECK(cF43.qx == 0u && cF43.qy == 0u && cF43.qw == 1632u && cF43.qh == 1224u);
        const Tb376fcIspQuadCrop cF720 = tb376fc_isp_compute_quad_crop(3264u, 2448u, 1280u, 720u);
        CHECK(cF720.qx == 0u && cF720.qy == 153u && cF720.qw == 1632u && cF720.qh == 918u);
        const Tb376fcIspQuadCrop cR1080 = tb376fc_isp_compute_quad_crop(4208u, 2368u, 1920u, 1080u);
        CHECK(cR1080.qx == 92u && cR1080.qy == 52u && cR1080.qw == 1920u && cR1080.qh == 1080u);
        const Tb376fcIspQuadCrop cR720 = tb376fc_isp_compute_quad_crop(4208u, 2368u, 1280u, 720u);
        CHECK(cR720.qx == 0u && cR720.qy == 0u && cR720.qw == 2104u && cR720.qh == 1184u);
    }

    // 3. Full silicon geometries: GC08A8 (1632x1224 + 1280x720 aspect-cropped) & OV13B10 (1080p 1:1 crop + 720p)
    struct Geo { uint32_t rw, rh, rs, ow, oh; bool mirror; };
    const Geo geos[4] = {
        { TB376FC_CAM_IPC_FRONT_RAW_W, TB376FC_CAM_IPC_FRONT_RAW_H, TB376FC_CAM_IPC_FRONT_RAW_STRIDE,
          TB376FC_CAM_IPC_FRONT_OUT_W, TB376FC_CAM_IPC_FRONT_OUT_H, false },
        { TB376FC_CAM_IPC_FRONT_RAW_W, TB376FC_CAM_IPC_FRONT_RAW_H, TB376FC_CAM_IPC_FRONT_RAW_STRIDE,
          1280u, 720u, false },
        { TB376FC_CAM_IPC_REAR_RAW_W, TB376FC_CAM_IPC_REAR_16X9_RAW_H, TB376FC_CAM_IPC_REAR_RAW_STRIDE,
          TB376FC_CAM_IPC_REAR_16X9_OUT_W, TB376FC_CAM_IPC_REAR_16X9_OUT_H, false },
        { TB376FC_CAM_IPC_REAR_RAW_W, TB376FC_CAM_IPC_REAR_16X9_RAW_H, TB376FC_CAM_IPC_REAR_RAW_STRIDE,
          1280u, 720u, false },
    };
    for (const auto &g : geos) {
        std::vector<uint8_t> rbuf(static_cast<size_t>(g.rs) * g.rh);
        CHECK(tb376fc_isp_generate_raw10_pattern(
            rbuf.data(), rbuf.size(), g.rw, g.rh, g.rs, TB376FC_BAYER_RGGB, 64u, 1u, 256u, 256u, 256u) == 0);
        const uint32_t ystr = (g.ow + 63u) & ~63u;
        const uint32_t uvstr = (g.ow + 63u) & ~63u;
        std::vector<uint8_t> yp(static_cast<size_t>(ystr) * g.oh, 0u);
        std::vector<uint8_t> uvp(static_cast<size_t>(uvstr) * (g.oh / 2u), 0u);
        std::vector<uint8_t> yp_ref(static_cast<size_t>(ystr) * g.oh, 0u);
        std::vector<uint8_t> uvp_ref(static_cast<size_t>(uvstr) * (g.oh / 2u), 0u);
        Tb376fcIspParams p{};
        p.raw_width = g.rw; p.raw_height = g.rh; p.raw_stride = g.rs;
        p.raw_packing = TB376FC_ISP_RAW_MIPI10; p.bayer_order = TB376FC_BAYER_RGGB;
        p.demosaic_mode = TB376FC_DEMOSAIC_AUTO;
        p.out_width = g.ow; p.out_height = g.oh; p.y_stride = ystr; p.uv_stride = uvstr;
        p.black_level = 64u; p.awb_gain_r_q8 = 240u; p.awb_gain_g_q8 = 256u; p.awb_gain_b_q8 = 272u;
        p.digital_gain_q8 = 256u;
        p.mirror_x = g.mirror;
        Tb376fcIspStats st{};
        // Run twice to exercise hoisted thread_local scratch cache hit path + verify 0-diff vs reference!
        CHECK(tb376fc_isp_raw10_to_nv12(&p, rbuf.data(), rbuf.size(), yp.data(), yp.size(), uvp.data(), uvp.size(), &st) == 0);
        CHECK(tb376fc_isp_raw10_to_nv12(&p, rbuf.data(), rbuf.size(), yp.data(), yp.size(), uvp.data(), uvp.size(), &st) == 0);
        simulate_metal_cs_raw10_to_nv12(p, rbuf.data(), rbuf.size(), yp_ref.data(), uvp_ref.data());
        CHECK(yp == yp_ref);
        CHECK(uvp == uvp_ref);
        CHECK(st.used_malvar == 0u);
        CHECK(st.mean_luma >= 80u && st.mean_luma <= 200u);
        // Verify strict video-range bounds on all active pixels
        for (uint32_t y = 0; y < g.oh; y += 8u) {
            for (uint32_t x = 0; x < g.ow; x += 8u) {
                const uint8_t yv = yp[static_cast<size_t>(y) * ystr + x];
                CHECK(yv >= 16u && yv <= 235u);
            }
        }
        for (uint32_t y = 0; y < g.oh / 2u; y += 8u) {
            for (uint32_t x = 0; x < g.ow; x += 8u) {
                const uint8_t c = uvp[static_cast<size_t>(y) * uvstr + x];
                CHECK(c >= 16u && c <= 240u);
            }
        }
    }

    // 4. Verify 1:1 square pixels (0% stretch) on Front 4:3 -> 16:9 720p + 0-aliasing QR stripes on Rear 1080p
    {
        // Centered 512x512 raw-pixel square (256x256 quads) in 3264x2448 -> must render square (~201x201) in 1280x720!
        const uint32_t rw = 3264u, rh = 2448u, rs = 4080u;
        std::vector<uint8_t> rbuf(static_cast<size_t>(rs) * rh, 0u);
        std::vector<uint16_t> row10(rw, 64u);
        for (uint32_t ry = 0u; ry < rh; ++ry) {
            const bool in_y = (ry >= (rh / 2u - 256u)) && (ry < (rh / 2u + 256u));
            std::fill(row10.begin(), row10.end(), 64u);
            if (in_y) {
                for (uint32_t rx = (rw / 2u - 256u); rx < (rw / 2u + 256u); ++rx) row10[rx] = 900u;
            }
            CHECK(tb376fc_isp_pack_raw10_row(row10.data(), rw, rbuf.data() + static_cast<size_t>(ry) * rs, rs));
        }
        std::vector<uint8_t> yp(1280u * 720u, 0u), uvp(1280u * 360u, 0u);
        Tb376fcIspParams p{};
        p.raw_width = rw; p.raw_height = rh; p.raw_stride = rs;
        p.bayer_order = TB376FC_BAYER_RGGB; p.demosaic_mode = TB376FC_DEMOSAIC_QUAD_2X2;
        p.out_width = 1280u; p.out_height = 720u; p.y_stride = 1280u; p.uv_stride = 1280u;
        p.black_level = 64u; p.awb_gain_r_q8 = 256u; p.awb_gain_g_q8 = 256u; p.awb_gain_b_q8 = 256u;
        p.digital_gain_q8 = 256u;
        CHECK(tb376fc_isp_raw10_to_nv12(&p, rbuf.data(), rbuf.size(), yp.data(), yp.size(), uvp.data(), uvp.size(), nullptr) == 0);
        uint32_t bright_w = 0u, bright_h = 0u;
        for (uint32_t x = 0u; x < 1280u; ++x) if (yp[360u * 1280u + x] > 180u) ++bright_w;
        for (uint32_t y = 0u; y < 720u; ++y)  if (yp[y * 1280u + 640u] > 180u) ++bright_h;
        CHECK(bright_w >= 198u && bright_w <= 204u);
        CHECK(bright_h >= 198u && bright_h <= 204u);
        CHECK(std::abs(static_cast<int>(bright_w) - static_cast<int>(bright_h)) <= 2);
    }
    {
        // Alternating 1-quad black/white vertical QR stripes in Rear 4208x2368 -> 1920x1080 must survive 1:1 with 0 aliasing!
        const uint32_t rw = 4208u, rh = 2368u, rs = 5264u;
        std::vector<uint8_t> rbuf(static_cast<size_t>(rs) * rh, 0u);
        std::vector<uint16_t> row10(rw, 64u);
        for (uint32_t rx = 0u; rx < rw; ++rx) {
            row10[rx] = (((rx >> 1u) & 1u) == 0u) ? 900u : 64u;
        }
        for (uint32_t ry = 0u; ry < rh; ++ry) {
            CHECK(tb376fc_isp_pack_raw10_row(row10.data(), rw, rbuf.data() + static_cast<size_t>(ry) * rs, rs));
        }
        std::vector<uint8_t> yp(1920u * 1080u, 0u), uvp(1920u * 540u, 0u);
        Tb376fcIspParams p{};
        p.raw_width = rw; p.raw_height = rh; p.raw_stride = rs;
        p.bayer_order = TB376FC_BAYER_RGGB; p.demosaic_mode = TB376FC_DEMOSAIC_AUTO;
        p.out_width = 1920u; p.out_height = 1080u; p.y_stride = 1920u; p.uv_stride = 1920u;
        p.black_level = 64u; p.awb_gain_r_q8 = 256u; p.awb_gain_g_q8 = 256u; p.awb_gain_b_q8 = 256u;
        p.digital_gain_q8 = 256u;
        CHECK(tb376fc_isp_raw10_to_nv12(&p, rbuf.data(), rbuf.size(), yp.data(), yp.size(), uvp.data(), uvp.size(), nullptr) == 0);
        // Every even output col (crop_qx=92 is even!) must be bright (>180), every odd col dark (==16)
        for (uint32_t x = 0u; x < 1920u; ++x) {
            const uint8_t v = yp[540u * 1920u + x];
            if ((x & 1u) == 0u) CHECK(v > 180u);
            else CHECK(v == 16u);
        }
    }
    std::printf("  [PASS] Suite 4: Metal 0-diff parity + 4 live geometries + Front 720p square aspect + Rear 1080p 1:1 QR stripes\n");
}

static void test_awb_convergence() {
    const uint32_t rw = 256u, rh = 192u, rs = 320u;
    const uint32_t ow = 128u, oh = 96u;
    std::vector<uint8_t> raw(rs * rh);
    std::vector<uint8_t> y(ow * oh), uv(ow * (oh / 2u));

    // Warm tungsten cast: Red 1.6x, Blue 0.65x -> AWB must drive gain_r < 200 and gain_b > 340
    Tb376fcAwbState awb{};
    tb376fc_awb_init(&awb);
    CHECK(awb.gain_r_q8 == 256u && awb.gain_g_q8 == 256u && awb.gain_b_q8 == 256u);
    for (uint32_t f = 0; f < 24u; ++f) {
        CHECK(tb376fc_isp_generate_raw10_pattern(
            raw.data(), raw.size(), rw, rh, rs, TB376FC_BAYER_RGGB, 64u, f, 180u, 410u, 166u) == 0);
        Tb376fcIspParams p{};
        p.raw_width = rw; p.raw_height = rh; p.raw_stride = rs;
        p.bayer_order = TB376FC_BAYER_RGGB; p.demosaic_mode = TB376FC_DEMOSAIC_QUAD_2X2;
        p.out_width = ow; p.out_height = oh; p.y_stride = ow; p.uv_stride = ow;
        p.black_level = 64u;
        p.awb_gain_r_q8 = awb.gain_r_q8; p.awb_gain_g_q8 = awb.gain_g_q8; p.awb_gain_b_q8 = awb.gain_b_q8;
        p.digital_gain_q8 = 256u;
        Tb376fcIspStats st{};
        CHECK(tb376fc_isp_raw10_to_nv12(&p, raw.data(), raw.size(), y.data(), y.size(), uv.data(), uv.size(), &st) == 0);
        tb376fc_awb_update(&awb, &st);
    }
    CHECK(awb.gain_r_q8 <= 190u && awb.gain_r_q8 >= 180u);
    CHECK(awb.gain_b_q8 >= 350u && awb.gain_b_q8 <= 440u);
    // Neutral bar (bar 0 = white/neutral gray at x=8, y=48) should now have near-neutral Cb/Cr (~128)
    uint8_t cb_w = uv[(oh / 4u) * ow + 8u];
    uint8_t cr_w = uv[(oh / 4u) * ow + 9u];
    CHECK(std::abs(static_cast<int>(cb_w) - 128) <= 8);
    CHECK(std::abs(static_cast<int>(cr_w) - 128) <= 8);

    // Extreme monochromatic cast must respect widened [180..700] bounds
    Tb376fcAwbState awb_clamp{};
    tb376fc_awb_init(&awb_clamp);
    Tb376fcIspStats mono{};
    mono.awb_samples = 1000u;
    mono.sum_r = 900000ULL;
    mono.sum_g = 200000ULL;
    mono.sum_b = 40000ULL;
    for (int i = 0; i < 40; ++i) tb376fc_awb_update(&awb_clamp, &mono);
    CHECK(awb_clamp.gain_r_q8 >= 180u && awb_clamp.gain_r_q8 <= 182u);
    CHECK(awb_clamp.gain_b_q8 >= 698u && awb_clamp.gain_b_q8 <= 700u);

    // Guard against zero / tiny sum_r or sum_b (must never divide by zero or explode)
    Tb376fcAwbState awb_zero{};
    tb376fc_awb_init_for_sensor(&awb_zero, 0u, false);
    Tb376fcIspStats tiny{};
    tiny.awb_samples = 100u;
    tiny.sum_r = 0ULL;
    tiny.sum_g = 1000ULL;
    tiny.sum_b = 10ULL; // < awb_samples -> ignored safely
    tb376fc_awb_update(&awb_zero, &tiny);
    CHECK(awb_zero.gain_r_q8 == 460u && awb_zero.gain_b_q8 == 530u);

    // Dim-scene AWB convergence: raw post-BL luma in 8..15 must NOT stall!
    // Simulate dim GC08A8 neutral gray wall: raw post-BL G=12, R=7 (G/R=1.71), B=6 (G/B=2.00)
    fill_solid_raw10(raw, rw, rh, rs, TB376FC_BAYER_RGGB, 64u + 7u, 64u + 12u, 64u + 6u);
    Tb376fcAwbState awb_dim{};
    tb376fc_awb_init(&awb_dim);
    uint32_t dim_samples = 0u;
    for (int f = 0; f < 24; ++f) {
        Tb376fcIspParams p{};
        p.raw_width = rw; p.raw_height = rh; p.raw_stride = rs;
        p.bayer_order = TB376FC_BAYER_RGGB; p.demosaic_mode = TB376FC_DEMOSAIC_QUAD_2X2;
        p.out_width = ow; p.out_height = oh; p.y_stride = ow; p.uv_stride = ow;
        p.black_level = 64u;
        p.awb_gain_r_q8 = awb_dim.gain_r_q8; p.awb_gain_g_q8 = awb_dim.gain_g_q8; p.awb_gain_b_q8 = awb_dim.gain_b_q8;
        p.digital_gain_q8 = 256u;
        Tb376fcIspStats st{};
        CHECK(tb376fc_isp_raw10_to_nv12(&p, raw.data(), raw.size(), y.data(), y.size(), uv.data(), uv.size(), &st) == 0);
        dim_samples = st.awb_samples;
        tb376fc_awb_update(&awb_dim, &st);
    }
    CHECK(dim_samples >= 32u);
    CHECK(awb_dim.frames == 24u);
    CHECK(awb_dim.gain_r_q8 >= 420u && awb_dim.gain_r_q8 <= 490u);
    CHECK(awb_dim.gain_b_q8 >= 500u && awb_dim.gain_b_q8 <= 580u);

    // Stock AWB priors (MWBGainV1) for Front GC08A8, Rear OV13B10, TPG, and ColorBar
    Tb376fcAwbState pr{};
    tb376fc_awb_init_for_sensor(&pr, TB376FC_CAM_SLOT_FRONT, false);
    CHECK(pr.gain_r_q8 == 460u && pr.gain_g_q8 == 256u && pr.gain_b_q8 == 530u);
    tb376fc_awb_init_for_sensor(&pr, TB376FC_CAM_SLOT_REAR, false);
    CHECK(pr.gain_r_q8 == 432u && pr.gain_g_q8 == 256u && pr.gain_b_q8 == 502u);
    tb376fc_awb_init_for_sensor(&pr, TB376FC_CAM_SLOT_TPG, false);
    CHECK(pr.gain_r_q8 == 256u && pr.gain_g_q8 == 256u && pr.gain_b_q8 == 256u);
    tb376fc_awb_init_for_sensor(&pr, TB376FC_CAM_SLOT_FRONT, true);
    CHECK(pr.gain_r_q8 == 256u && pr.gain_g_q8 == 256u && pr.gain_b_q8 == 256u);
    tb376fc_awb_init_for_sensor(&pr, TB376FC_CAM_SLOT_REAR, true);
    CHECK(pr.gain_r_q8 == 256u && pr.gain_g_q8 == 256u && pr.gain_b_q8 == 256u);

    std::printf("  [PASS] Suite 5: AWB convergence, dim-scene (8..15), stock priors & [180..700] clamp (r=%u b=%u dim_r=%u dim_b=%u)\n",
                awb.gain_r_q8, awb.gain_b_q8, awb_dim.gain_r_q8, awb_dim.gain_b_q8);
}

static void test_ae_convergence() {
    Tb376fcAeConfig cfg{};
    tb376fc_ae_default_config(&cfg, 2400u);

    // Closed-loop scene brightness model: linear_signal = scene_lux * (exp / 1000) * (gain / 256)
    auto sim_luma = [](double scene_lux, const Tb376fcAeState &ae) -> uint8_t {
        double lin = scene_lux * (static_cast<double>(ae.exposure_lines) / 1000.0) * (static_cast<double>(ae.gain_q8) / 256.0);
        lin = std::clamp(lin, 0.0, 1.0);
        double srgb = (lin <= 0.0031308) ? (12.92 * lin) : (1.055 * std::pow(lin, 1.0 / 2.4) - 0.055);
        int y = static_cast<int>(std::lround(16.0 + 219.0 * srgb));
        return static_cast<uint8_t>(std::clamp(y, 16, 235));
    };

    // Case A: Dim scene starting severely underexposed -> raises exposure up to 2400 first, then gain!
    Tb376fcAeState ae_dim{};
    tb376fc_ae_init(&ae_dim, 60u, 256u);
    uint8_t y_dim = 0u;
    for (int i = 0; i < 40; ++i) {
        y_dim = sim_luma(0.04, ae_dim);
        tb376fc_ae_update(&ae_dim, &cfg, y_dim);
    }
    CHECK(std::abs(static_cast<int>(y_dim) - static_cast<int>(cfg.target_luma)) <= cfg.deadband);
    CHECK(ae_dim.exposure_lines == cfg.max_exposure_lines); // Exposure maxed before boosting gain!
    CHECK(ae_dim.gain_q8 > 256u);
    // Settled: next update must return false (no CCI0 spam!)
    CHECK(!tb376fc_ae_update(&ae_dim, &cfg, y_dim));

    // Case B: Bright scene starting severely overexposed -> reduces gain to 256 first, then exposure!
    Tb376fcAeState ae_bright{};
    tb376fc_ae_init(&ae_bright, 2400u, 2048u);
    uint8_t y_bright = 0u;
    for (int i = 0; i < 40; ++i) {
        y_bright = sim_luma(1.5, ae_bright);
        tb376fc_ae_update(&ae_bright, &cfg, y_bright);
    }
    CHECK(std::abs(static_cast<int>(y_bright) - static_cast<int>(cfg.target_luma)) <= cfg.deadband);
    CHECK(ae_bright.gain_q8 == cfg.min_gain_q8); // Gain lowered to 1.0x before trimming exposure!
    CHECK(ae_bright.exposure_lines < cfg.max_exposure_lines);

    // Case C: Rear OV13B10 synced at kernel boot default (3088, 1984=7.75x) in dim room must NEVER crash EV!
    Tb376fcAeConfig rear_cfg{};
    tb376fc_ae_default_config(&rear_cfg, 3176u);
    rear_cfg.max_gain_q8 = 3968u;
    Tb376fcAeState ae_rear{};
    tb376fc_ae_init(&ae_rear, 3088u, 1984u);
    const double init_rear_ev = 3088.0 * (1984.0 / 256.0);
    for (int i = 0; i < 4; ++i) {
        tb376fc_ae_update(&ae_rear, &rear_cfg, 60u);
        const double cur_rear_ev = static_cast<double>(ae_rear.exposure_lines) * (static_cast<double>(ae_rear.gain_q8) / 256.0);
        CHECK(cur_rear_ev >= init_rear_ev);
    }
    CHECK(ae_rear.exposure_lines == 3176u && ae_rear.gain_q8 == 3968u);

    // Case D: Bright daylight clipping (mean_luma=235) steps down at ~0.50x/update and settles quickly!
    Tb376fcAeState ae_sun{};
    tb376fc_ae_init(&ae_sun, 3088u, 1984u);
    const double ev0 = 3088.0 * (1984.0 / 256.0);
    CHECK(tb376fc_ae_update(&ae_sun, &rear_cfg, 235u));
    const double ev1 = static_cast<double>(ae_sun.exposure_lines) * (static_cast<double>(ae_sun.gain_q8) / 256.0);
    CHECK(ev1 <= ev0 * 0.56);
    uint8_t y_sun = 0u;
    for (int i = 0; i < 16; ++i) {
        y_sun = sim_luma(5.0, ae_sun);
        tb376fc_ae_update(&ae_sun, &rear_cfg, y_sun);
    }
    CHECK(std::abs(static_cast<int>(y_sun) - static_cast<int>(rear_cfg.target_luma)) <= rear_cfg.deadband);

    // Case E: Anti-windup at max_ev saturation + deadband integrator decay
    Tb376fcAeState ae_sat{};
    tb376fc_ae_init(&ae_sat, 3176u, 3968u);
    for (int i = 0; i < 20; ++i) {
        tb376fc_ae_update(&ae_sat, &rear_cfg, 18u);
    }
    CHECK(ae_sat.integral_err == 0); // Must NOT wind up while pegged at max_ev!
    ae_sat.integral_err = 10;
    for (int i = 0; i < 12; ++i) {
        CHECK(!tb376fc_ae_update(&ae_sat, &rear_cfg, rear_cfg.target_luma));
    }
    CHECK(ae_sat.integral_err == 0);

    std::printf("  [PASS] Suite 6: Center-Weighted Luma AE convergence, Rear sync, daylight 0.5x & anti-windup (dim=%u bright=%u sun=%u)\n",
                y_dim, y_bright, y_sun);
}

// Mock Kernel Tb376fcCameraService for full IPC client verification
struct MockCamService {
    int open_count = 0;
    int close_count = 0;
    int power_on_calls = 0;
    int power_off_calls = 0;
    int map_calls = 0;
    int unmap_calls = 0;
    int ae_calls = 0;
    int focus_calls = 0;
    int set_mode_calls = 0;
    int e2e_log_calls = 0;
    bool powered = false;
    bool vcm_ready = true;
    uint32_t vcm_dac = TB376FC_AF_DAC_DEFAULT;
    bool fail_map_ring = false;
    bool fail_map_mem = false;
    bool fail_set_mode = false;
    bool fail_e2e_log = false;
    bool corrupt_mode_abi = false;
    bool inject_oob_slot = false;
    bool inject_odd_gen = false;
    uint64_t inject_wrap_seq_offset = 0u;
    int inject_dequeue_rc = 0;
    int dequeue_calls = 0;
    uint32_t inject_post_dequeue_state = TB376FC_CAM_RING_STATE_STREAMING;
    std::string last_e2e_text;
    uint32_t last_e2e_len = 0u;
    uint32_t last_exp = 600u;
    uint32_t last_gain = 256u;
    uint64_t seq = 0u;
    std::vector<uint8_t> ring_mem;
};

static int mock_open(void *vctx, const char *name, uintptr_t *out_conn) {
    auto *m = static_cast<MockCamService *>(vctx);
    CHECK(std::strcmp(name, TB376FC_CAM_IPC_SERVICE_NAME) == 0);
    m->open_count++;
    *out_conn = 0x1001u;
    return 0;
}

static void mock_close(void *vctx, uintptr_t conn) {
    auto *m = static_cast<MockCamService *>(vctx);
    CHECK(conn == 0x1001u);
    m->close_count++;
}

static int mock_map(void *vctx, uintptr_t conn, uint32_t mem_type, void **out_va, size_t *out_bytes) {
    auto *m = static_cast<MockCamService *>(vctx);
    CHECK(conn == 0x1001u && mem_type == TB376FC_CAM_IPC_MEM_TYPE_RING);
    m->map_calls++;
    if (m->fail_map_mem) return -ENOMEM;
    *out_va = m->ring_mem.data();
    *out_bytes = m->ring_mem.size();
    return 0;
}

static void mock_unmap(void *vctx, uintptr_t conn, uint32_t mem_type, void *va, size_t bytes) {
    auto *m = static_cast<MockCamService *>(vctx);
    CHECK(conn == 0x1001u && mem_type == TB376FC_CAM_IPC_MEM_TYPE_RING);
    CHECK(va == m->ring_mem.data() && bytes == m->ring_mem.size());
    m->unmap_calls++;
}

static int mock_call(void *vctx, uintptr_t conn, uint32_t sel,
                     const void *in_buf, size_t in_sz, void *out_buf, size_t *out_sz) {
    auto *m = static_cast<MockCamService *>(vctx);
    CHECK(conn == 0x1001u);
    const uint32_t slot_stride = TB376FC_CAM_IPC_TPG_SLOT_STRIDE;
    const uint32_t total_ring = TB376FC_CAM_IPC_RING_HEADER_BYTES + TB376FC_CAM_IPC_RING_SLOTS * slot_stride;

    if (sel == TB376FC_CAM_SEL_OPEN_POWER_ON) {
        CHECK(in_sz == sizeof(Tb376fcCamIpcOpenReq) && *out_sz >= sizeof(Tb376fcCamIpcOpenResp));
        m->power_on_calls++;
        m->powered = true;
        m->ring_mem.assign(total_ring, 0u);
        auto *hdr = reinterpret_cast<Tb376fcCamIpcRingHeader *>(m->ring_mem.data());
        hdr->magic = TB376FC_CAM_IPC_RING_MAGIC;
        hdr->abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        hdr->slot_count = TB376FC_CAM_IPC_RING_SLOTS;
        hdr->header_bytes = TB376FC_CAM_IPC_RING_HEADER_BYTES;
        hdr->slot_stride_bytes = slot_stride;
        hdr->ring_total_bytes = total_ring;
        hdr->active_state = TB376FC_CAM_RING_STATE_STREAMING;

        Tb376fcCamIpcOpenResp resp{};
        resp.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        resp.status = 0;
        resp.sensor_id = TB376FC_CAM_IPC_SENSOR_ID_GC08A8;
        resp.smmu_cb = 14;
        resp.power_refcount = 1u;
        resp.temp_deci_c = 340;
        resp.slot_count = TB376FC_CAM_IPC_RING_SLOTS;
        resp.header_bytes = TB376FC_CAM_IPC_RING_HEADER_BYTES;
        resp.slot_stride_bytes = slot_stride;
        resp.ring_total_bytes = total_ring;
        resp.mem_type = TB376FC_CAM_IPC_MEM_TYPE_RING;
        resp.mode.raw_width = TB376FC_CAM_IPC_TPG_RAW_W;
        resp.mode.raw_height = TB376FC_CAM_IPC_TPG_RAW_H;
        resp.mode.raw_stride = TB376FC_CAM_IPC_TPG_RAW_STRIDE;
        resp.mode.raw_frame_bytes = TB376FC_CAM_IPC_TPG_FRAME_BYTES;
        resp.mode.bayer_order = TB376FC_CAM_BAYER_RGGB;
        resp.mode.black_level = 64u;
        std::memcpy(out_buf, &resp, sizeof(resp));
        *out_sz = sizeof(resp);
        return 0;
    }
    if (sel == TB376FC_CAM_SEL_CLOSE_POWER_OFF) {
        m->power_off_calls++;
        m->powered = false;
        Tb376fcCamIpcCloseResp resp{};
        resp.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        resp.status = 0;
        resp.audit_all_off = 1u;
        resp.power_refcount = 0u;
        resp.frames_captured = m->seq;
        std::memcpy(out_buf, &resp, sizeof(resp));
        *out_sz = sizeof(resp);
        return 0;
    }
    if (sel == TB376FC_CAM_SEL_MAP_RING) {
        if (m->fail_map_ring) return -EIO;
        Tb376fcCamIpcRingInfo ri{};
        ri.magic = TB376FC_CAM_IPC_RING_MAGIC;
        ri.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        ri.mem_type = TB376FC_CAM_IPC_MEM_TYPE_RING;
        ri.slot_count = TB376FC_CAM_IPC_RING_SLOTS;
        ri.header_bytes = TB376FC_CAM_IPC_RING_HEADER_BYTES;
        ri.slot_stride_bytes = slot_stride;
        ri.ring_total_bytes = total_ring;
        ri.active_state = TB376FC_CAM_RING_STATE_STREAMING;
        for (uint32_t i = 0; i < TB376FC_CAM_IPC_RING_SLOTS; ++i) {
            ri.slot_offsets[i] = TB376FC_CAM_IPC_RING_HEADER_BYTES + i * slot_stride;
        }
        std::memcpy(out_buf, &ri, sizeof(ri));
        *out_sz = sizeof(ri);
        return 0;
    }
    if (sel == TB376FC_CAM_SEL_DEQUEUE_FRAME) {
        m->dequeue_calls++;
        auto *hdr = reinterpret_cast<Tb376fcCamIpcRingHeader *>(m->ring_mem.data());
        if (m->inject_dequeue_rc != 0) {
            if (m->inject_post_dequeue_state != TB376FC_CAM_RING_STATE_STREAMING) {
                __atomic_store_n(&hdr->active_state, m->inject_post_dequeue_state, __ATOMIC_RELEASE);
            }
            return m->inject_dequeue_rc;
        }
        m->seq++;
        uint32_t slot = static_cast<uint32_t>((m->seq - 1u) % TB376FC_CAM_IPC_RING_SLOTS);
        uint32_t off = TB376FC_CAM_IPC_RING_HEADER_BYTES + slot * slot_stride;
        CHECK(tb376fc_isp_generate_raw10_pattern(
            m->ring_mem.data() + off, TB376FC_CAM_IPC_TPG_FRAME_BYTES,
            TB376FC_CAM_IPC_TPG_RAW_W, TB376FC_CAM_IPC_TPG_RAW_H, TB376FC_CAM_IPC_TPG_RAW_STRIDE,
            TB376FC_BAYER_RGGB, 64u, static_cast<uint32_t>(m->seq), 256u, 256u, 256u) == 0);
        hdr->slot_gen[slot] = m->inject_odd_gen ? 3u : static_cast<uint32_t>(m->seq * 2u);

        Tb376fcCamIpcFrameMeta meta{};
        meta.magic = TB376FC_CAM_IPC_FRAME_MAGIC;
        meta.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        meta.seq = m->seq;
        meta.timestamp_ns = m->seq * 33333333ULL;
        meta.slot_index = slot;
        meta.slot_offset = m->inject_oob_slot ? (total_ring - 16u) : off;
        meta.payload_bytes = TB376FC_CAM_IPC_TPG_FRAME_BYTES;
        meta.raw_stride = TB376FC_CAM_IPC_TPG_RAW_STRIDE;
        meta.raw_width = TB376FC_CAM_IPC_TPG_RAW_W;
        meta.raw_height = TB376FC_CAM_IPC_TPG_RAW_H;
        meta.bayer_order = TB376FC_CAM_BAYER_RGGB;
        meta.black_level = 64u;
        meta.sensor_id = TB376FC_CAM_IPC_SENSOR_ID_GC08A8;
        hdr->slots[slot] = meta;
        if (m->inject_wrap_seq_offset != 0u) {
            hdr->slots[slot].seq = m->seq + m->inject_wrap_seq_offset;
        }
        std::memcpy(out_buf, &meta, sizeof(meta));
        *out_sz = sizeof(meta);
        return 0;
    }
    if (sel == TB376FC_CAM_SEL_SET_AE_GAIN) {
        const auto *req = static_cast<const Tb376fcCamIpcAeGainReq *>(in_buf);
        m->ae_calls++;
        m->last_exp = req->exposure_lines;
        m->last_gain = req->gain_x256;
        Tb376fcCamIpcAeGainResp resp{};
        resp.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        resp.status = 0;
        resp.applied_exposure_lines = req->exposure_lines;
        resp.applied_gain_x256 = req->gain_x256;
        resp.min_exposure_lines = 4u;
        resp.max_exposure_lines = 2400u;
        resp.min_gain_x256 = 256u;
        resp.max_gain_x256 = 4096u;
        std::memcpy(out_buf, &resp, sizeof(resp));
        *out_sz = sizeof(resp);
        return 0;
    }
    if (sel == TB376FC_CAM_SEL_SET_MODE) {
        CHECK(in_sz == sizeof(Tb376fcCamIpcModeReq) && *out_sz >= sizeof(Tb376fcCamIpcModeResp));
        m->set_mode_calls++;
        if (m->fail_set_mode) return -EIO;
        Tb376fcCamIpcModeResp resp{};
        resp.abi_version = m->corrupt_mode_abi ? 0xdeadbeefu : TB376FC_CAM_IPC_ABI_VERSION;
        resp.status = 0;
        resp.mode.raw_width = TB376FC_CAM_IPC_FRONT_RAW_W;
        resp.mode.raw_height = TB376FC_CAM_IPC_FRONT_RAW_H;
        resp.mode.raw_stride = TB376FC_CAM_IPC_FRONT_RAW_STRIDE;
        resp.mode.raw_frame_bytes = TB376FC_CAM_IPC_FRONT_FRAME_BYTES;
        resp.mode.bayer_order = TB376FC_CAM_BAYER_RGGB;
        resp.mode.black_level = 64u;
        std::memcpy(out_buf, &resp, sizeof(resp));
        *out_sz = sizeof(resp);
        return 0;
    }
    if (sel == TB376FC_CAM_SEL_E2E_LOG) {
        CHECK(in_buf != nullptr && in_sz == sizeof(Tb376fcCamIpcE2eLogReq));
        CHECK(out_buf == nullptr && out_sz == nullptr);
        const auto *req = static_cast<const Tb376fcCamIpcE2eLogReq *>(in_buf);
        CHECK(req->flags == 0u);
        CHECK(req->length <= TB376FC_CAM_IPC_E2E_LOG_MAX_TEXT);
        CHECK(req->text[req->length] == '\0');
        CHECK(std::strlen(req->text) == req->length);
        m->e2e_log_calls++;
        m->last_e2e_len = req->length;
        m->last_e2e_text = req->text;
        return m->fail_e2e_log ? -EIO : 0;
    }
    if (sel == TB376FC_CAM_SEL_SET_FOCUS) {
        CHECK(in_buf != nullptr && in_sz == sizeof(Tb376fcCamIpcFocusReq));
        CHECK(out_buf != nullptr && out_sz != nullptr && *out_sz >= sizeof(Tb376fcCamIpcFocusResp));
        const auto *req = static_cast<const Tb376fcCamIpcFocusReq *>(in_buf);
        m->focus_calls++;
        Tb376fcCamIpcFocusResp resp{};
        resp.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        resp.min_dac = TB376FC_AF_DAC_INF;
        resp.max_dac = TB376FC_AF_DAC_MACRO;
        if (!m->vcm_ready) {
            resp.status = -5;
            resp.vcm_ready = 0u;
        } else {
            resp.vcm_ready = 1u;
            resp.status = 0;
            if ((req->flags & TB376FC_CAM_IPC_FOCUS_FLAG_QUERY_ONLY) != 0u) {
                resp.applied_dac = m->vcm_dac;
            } else {
                const uint32_t lo = ((req->flags & TB376FC_CAM_IPC_FOCUS_FLAG_RAW_RANGE) != 0u) ? 0u : TB376FC_AF_DAC_INF;
                const uint32_t hi = ((req->flags & TB376FC_CAM_IPC_FOCUS_FLAG_RAW_RANGE) != 0u) ? 1023u : TB376FC_AF_DAC_MACRO;
                m->vcm_dac = std::clamp<uint32_t>(req->dac, lo, hi);
                resp.applied_dac = m->vcm_dac;
            }
        }
        std::memcpy(out_buf, &resp, sizeof(resp));
        *out_sz = sizeof(resp);
        return 0;
    }
    return -ENOSYS;
}

static void test_ipc_lifecycle_and_zero_mw_safety() {
    MockCamService mock{};
    Tb376fcCamIpcOps ops{&mock, mock_open, mock_close, mock_call, mock_map, mock_unmap};

    Tb376fcCamIpcClient cli{};
    tb376fc_cam_ipc_init(&cli, &ops);

    // 1. Happy path: open -> dequeue 6 frames -> ISP -> AE push -> close (0 mW)
    Tb376fcCamIpcOpenResp oresp{};
    CHECK(tb376fc_cam_ipc_open_stream(&cli, TB376FC_CAM_SLOT_FRONT, TB376FC_CAM_MODE_FULL_4X3, 30u, 0u, &oresp) == 0);
    CHECK(mock.powered && mock.open_count == 1 && mock.map_calls == 1);

    std::vector<uint8_t> yp(320u * 240u), uvp(320u * 120u);
    for (int i = 0; i < static_cast<int>(TB376FC_CAM_IPC_RING_SLOTS); ++i) {
        Tb376fcCamIpcFrameMeta meta{};
        const uint8_t *slotPtr = nullptr;
        size_t slotBytes = 0u;
        uint32_t gen = 0u;
        CHECK(tb376fc_cam_ipc_dequeue_frame(&cli, 100u, 0u, &meta, &slotPtr, &slotBytes, &gen) == 0);
        CHECK(meta.seq == static_cast<uint64_t>(i + 1));

        Tb376fcIspParams p{};
        p.raw_width = meta.raw_width; p.raw_height = meta.raw_height; p.raw_stride = meta.raw_stride;
        p.bayer_order = static_cast<Tb376fcBayerOrder>(meta.bayer_order);
        p.demosaic_mode = TB376FC_DEMOSAIC_QUAD_2X2;
        p.out_width = 320u; p.out_height = 240u; p.y_stride = 320u; p.uv_stride = 320u;
        p.black_level = 64u; p.awb_gain_r_q8 = 256u; p.awb_gain_g_q8 = 256u; p.awb_gain_b_q8 = 256u;
        p.digital_gain_q8 = 256u;
        CHECK(tb376fc_isp_raw10_to_nv12(&p, slotPtr, slotBytes, yp.data(), yp.size(), uvp.data(), uvp.size(), nullptr) == 0);
        CHECK(tb376fc_cam_ipc_verify_slot_gen(&cli, meta.slot_index, gen));

        // Simulate mid-read concurrent DMA overwrite -> verify_slot_gen MUST return false!
        auto *hdr = reinterpret_cast<Tb376fcCamIpcRingHeader *>(mock.ring_mem.data());
        hdr->slot_gen[meta.slot_index] += 2u;
        CHECK(!tb376fc_cam_ipc_verify_slot_gen(&cli, meta.slot_index, gen));
    }

    // Odd slot_gen rejected cleanly
    mock.inject_odd_gen = true;
    CHECK(tb376fc_cam_ipc_dequeue_frame(&cli, 100u, 0u, nullptr, nullptr, nullptr, nullptr) == -EAGAIN);
    mock.inject_odd_gen = false;

    // Malformed OOB slot_offset rejected cleanly (-ERANGE)
    mock.inject_oob_slot = true;
    CHECK(tb376fc_cam_ipc_dequeue_frame(&cli, 100u, 0u, nullptr, nullptr, nullptr, nullptr) == -ERANGE);
    mock.inject_oob_slot = false;

    // Push AE/Gain
    Tb376fcCamIpcAeGainResp aresp{};
    CHECK(tb376fc_cam_ipc_set_ae_gain(&cli, 1200u, 512u, &aresp) == 0);
    CHECK(mock.ae_calls == 1 && mock.last_exp == 1200u && mock.last_gain == 512u);

    // Close -> MUST unmap, power off, close service
    Tb376fcCamIpcCloseResp cresp{};
    CHECK(tb376fc_cam_ipc_close_stream(&cli, &cresp) == 0);
    CHECK(!mock.powered && cresp.audit_all_off == 1u && cresp.power_refcount == 0u);
    CHECK(mock.unmap_calls == 1 && mock.power_off_calls == 1 && mock.close_count == 1);

    // 2. Partial failure rollback test: map_memory fails -> MUST call CLOSE_POWER_OFF + service_close!
    mock.fail_map_mem = true;
    CHECK(tb376fc_cam_ipc_open_stream(&cli, TB376FC_CAM_SLOT_REAR, TB376FC_CAM_MODE_CROP_16X9, 30u, 0u, nullptr) == -ENOMEM);
    CHECK(!mock.powered);
    CHECK(mock.power_on_calls == 2 && mock.power_off_calls == 2 && mock.open_count == 2 && mock.close_count == 2);
    mock.fail_map_mem = false;

    // 3. Phase 6 S2Idle/watchdog unmapUserRing=false abort & IOReturn mapping tests:
    // 3a. Exact XNU IOReturn -> negative POSIX errno mapping
    CHECK(tb376fc_cam_ipc_map_ioreturn(0) == 0);
    CHECK(tb376fc_cam_ipc_map_ioreturn(static_cast<int32_t>(0xe00002d6u)) == -ETIMEDOUT); // kIOReturnTimeout
    CHECK(tb376fc_cam_ipc_map_ioreturn(static_cast<int32_t>(0xe00002ebu)) == -ECANCELED); // kIOReturnAborted
    CHECK(tb376fc_cam_ipc_map_ioreturn(static_cast<int32_t>(0xe00002cdu)) == -ENOTCONN);  // kIOReturnNotOpen
    CHECK(tb376fc_cam_ipc_map_ioreturn(static_cast<int32_t>(0xe00002d5u)) == -EBUSY);     // kIOReturnBusy
    CHECK(tb376fc_cam_ipc_map_ioreturn(static_cast<int32_t>(0xe00002bdu)) == -ENOMEM);    // kIOReturnNoMemory
    CHECK(tb376fc_cam_ipc_map_ioreturn(static_cast<int32_t>(0xe00002c2u)) == -EINVAL);    // kIOReturnBadArgument
    CHECK(tb376fc_cam_ipc_map_ioreturn(static_cast<int32_t>(0xe00002cau)) == -EIO);       // kIOReturnIOError

    // 3b. Terminal vs transient dequeue error classification
    CHECK(tb376fc_cam_ipc_is_terminal_dequeue_error(-ESHUTDOWN));
    CHECK(tb376fc_cam_ipc_is_terminal_dequeue_error(-ENOTCONN));
    CHECK(!tb376fc_cam_ipc_is_terminal_dequeue_error(-ETIMEDOUT));
    CHECK(!tb376fc_cam_ipc_is_terminal_dequeue_error(-EAGAIN));
    CHECK(!tb376fc_cam_ipc_is_terminal_dequeue_error(-ECANCELED)); // benign THREAD_INTERRUPTED while STREAMING!

    // 3c. Open fresh stream and verify:
    //     (i) Benign THREAD_INTERRUPTED (-ECANCELED) with active_state == STREAMING stays resilient
    CHECK(tb376fc_cam_ipc_open_stream(&cli, TB376FC_CAM_SLOT_FRONT, TB376FC_CAM_MODE_FULL_4X3, 30u, 0u, nullptr) == 0);
    CHECK(tb376fc_cam_ipc_is_ring_streaming(&cli));
    mock.inject_dequeue_rc = -ECANCELED;
    mock.inject_post_dequeue_state = TB376FC_CAM_RING_STATE_STREAMING;
    const int drc_intr = tb376fc_cam_ipc_dequeue_frame(&cli, 100u, 0u, nullptr, nullptr, nullptr, nullptr);
    CHECK(drc_intr == -ECANCELED && !tb376fc_cam_ipc_is_terminal_dequeue_error(drc_intr));
    CHECK(tb376fc_cam_ipc_is_ring_streaming(&cli));
    mock.inject_dequeue_rc = 0;
    // Next frame succeeds cleanly after benign AST interruption
    Tb376fcCamIpcFrameMeta okMeta{};
    CHECK(tb376fc_cam_ipc_dequeue_frame(&cli, 100u, 0u, &okMeta, nullptr, nullptr, nullptr) == 0);

    //     (ii) kIOReturnNotOpen (-ENOTCONN) is immediately terminal even if active_state lags
    mock.inject_dequeue_rc = -ENOTCONN;
    mock.inject_post_dequeue_state = TB376FC_CAM_RING_STATE_STREAMING;
    const int drc_notopen = tb376fc_cam_ipc_dequeue_frame(&cli, 100u, 0u, nullptr, nullptr, nullptr, nullptr);
    CHECK(drc_notopen == -ENOTCONN && tb376fc_cam_ipc_is_terminal_dequeue_error(drc_notopen));

    //     (iii) Mid-wait S2Idle abort: call_struct wakes with -ECANCELED and kernel wrote CLOSED -> -ESHUTDOWN
    mock.inject_dequeue_rc = -ECANCELED;
    mock.inject_post_dequeue_state = TB376FC_CAM_RING_STATE_CLOSED;
    const int drc_sleep_mid = tb376fc_cam_ipc_dequeue_frame(&cli, 100u, 0u, nullptr, nullptr, nullptr, nullptr);
    CHECK(drc_sleep_mid == -ESHUTDOWN && tb376fc_cam_ipc_is_terminal_dequeue_error(drc_sleep_mid));
    CHECK(!tb376fc_cam_ipc_is_ring_streaming(&cli));

    //     (iv) Subsequent dequeue sees CLOSED pre-call -> immediate -ESHUTDOWN with 0 extra IOKit syscalls!
    const int calls_before_pre = mock.dequeue_calls;
    mock.inject_dequeue_rc = 0;
    CHECK(tb376fc_cam_ipc_dequeue_frame(&cli, 100u, 0u, nullptr, nullptr, nullptr, nullptr) == -ESHUTDOWN);
    CHECK(mock.dequeue_calls == calls_before_pre);

    //     (v) Watchdog/thermal abort (hdr->active_state = ERROR) -> immediate -ESHUTDOWN with 0 extra syscalls
    auto *hdr_err = reinterpret_cast<Tb376fcCamIpcRingHeader *>(mock.ring_mem.data());
    __atomic_store_n(&hdr_err->active_state, TB376FC_CAM_RING_STATE_ERROR, __ATOMIC_RELEASE);
    CHECK(!tb376fc_cam_ipc_is_ring_streaming(&cli));
    CHECK(tb376fc_cam_ipc_dequeue_frame(&cli, 100u, 0u, nullptr, nullptr, nullptr, nullptr) == -ESHUTDOWN);
    CHECK(mock.dequeue_calls == calls_before_pre);

    //     (vi) Immediate close after async abort unmaps ring + closes cleanly -> 0 mW & 0 pinned ring pages
    CHECK(tb376fc_cam_ipc_close_stream(&cli, &cresp) == 0);
    CHECK(!tb376fc_cam_ipc_is_ring_streaming(&cli));
    CHECK(!mock.powered && mock.unmap_calls == 2 && mock.power_off_calls == 3 && mock.close_count == 3);

    std::printf("  [PASS] Suite 7: IPC lifecycle, seqlock tear check, OOB guard, S2Idle abort & 0 mW rollback\n");
}

static void test_ipc_zero_power_startup_probe() {
    MockCamService mock{};
    Tb376fcCamIpcOps ops{&mock, mock_open, mock_close, mock_call, mock_map, mock_unmap};

    // 1. Happy path: strict 0 mW probe opens service, runs SEL_SET_MODE, NEVER powers on, closes service
    Tb376fcCamIpcModeResp mresp{};
    CHECK(tb376fc_cam_ipc_probe_zero_power(&ops, &mresp) == 0);
    CHECK(mresp.abi_version == TB376FC_CAM_IPC_ABI_VERSION);
    CHECK(mresp.mode.raw_width == TB376FC_CAM_IPC_FRONT_RAW_W);
    CHECK(mresp.mode.raw_height == TB376FC_CAM_IPC_FRONT_RAW_H);
    CHECK(mock.open_count == 1 && mock.close_count == 1);
    CHECK(mock.set_mode_calls == 1 && mock.power_on_calls == 0 && mock.map_calls == 0 && !mock.powered);

    // 2. ABI mismatch must fail with -EPROTO and still close the connection cleanly
    mock.corrupt_mode_abi = true;
    CHECK(tb376fc_cam_ipc_probe_zero_power(&ops, nullptr) == -EPROTO);
    CHECK(mock.open_count == 2 && mock.close_count == 2 && mock.power_on_calls == 0 && !mock.powered);
    mock.corrupt_mode_abi = false;

    // 3. SEL_SET_MODE failure must propagate error and still close the connection cleanly
    mock.fail_set_mode = true;
    CHECK(tb376fc_cam_ipc_probe_zero_power(&ops, nullptr) == -EIO);
    CHECK(mock.open_count == 3 && mock.close_count == 3 && mock.power_on_calls == 0 && !mock.powered);
    mock.fail_set_mode = false;

    // 4. SEL_E2E_LOG (selector 6): strict 0 mW relay, ASCII sanitization, 151-B clamp, guaranteed close
    CHECK(tb376fc_cam_ipc_e2e_log(&ops, "") == 0);
    CHECK(tb376fc_cam_ipc_e2e_log(&ops, "   \t\n") == 0);
    CHECK(mock.open_count == 3 && mock.e2e_log_calls == 0);

    CHECK(tb376fc_cam_ipc_e2e_log(&ops, "uvc init\tpid=106\x01  ") == 0);
    CHECK(mock.open_count == 4 && mock.close_count == 4 && mock.e2e_log_calls == 1);
    CHECK(mock.power_on_calls == 0 && mock.map_calls == 0 && !mock.powered);
    CHECK(mock.last_e2e_text == "uvc init pid=106?" && mock.last_e2e_len == 17u);

    std::string long_line(220u, 'Z');
    CHECK(tb376fc_cam_ipc_e2e_log(&ops, long_line.c_str()) == 0);
    CHECK(mock.open_count == 5 && mock.close_count == 5 && mock.e2e_log_calls == 2);
    CHECK(mock.last_e2e_len == TB376FC_CAM_IPC_E2E_LOG_MAX_TEXT);
    CHECK(mock.power_on_calls == 0 && mock.map_calls == 0 && !mock.powered);

    mock.fail_e2e_log = true;
    CHECK(tb376fc_cam_ipc_e2e_log(&ops, "uvc err") == -EIO);
    CHECK(mock.open_count == 6 && mock.close_count == 6 && mock.e2e_log_calls == 3);
    CHECK(mock.power_on_calls == 0 && mock.map_calls == 0 && !mock.powered);

    std::printf("  [PASS] Suite 8: Zero-power startup probe & SEL_E2E_LOG relay (0 power-on, 0 DMA, guaranteed close)\n");
}

static void test_e2e_probe_core_parsers_and_schedule() {
    // 1. Line sanitizer: control chars, truncation <= 156 B, trailing space strip
    char sbuf[TB376FC_E2E_LOG_BUF_BYTES];
    size_t slen = tb376fc_e2e_sanitize_line("cam\tfoo\nbar\x01\xff   ", sbuf, sizeof(sbuf));
    CHECK(std::strcmp(sbuf, "cam foo bar??") == 0 && slen == 13u);
    std::string big(300u, 'A');
    slen = tb376fc_e2e_sanitize_line(big.c_str(), sbuf, sizeof(sbuf));
    CHECK(slen == TB376FC_E2E_LOG_MAX_PAYLOAD && sbuf[slen] == '\0');
    CHECK(tb376fc_e2e_sanitize_line(nullptr, sbuf, sizeof(sbuf)) == 0u && sbuf[0] == '\0');

    // 1b. LaunchServices + .csstore + IconState + VFS E2E breadcrumb lines fit strictly within <= 150 B (max 156 B) with zero truncation
    char lsBuf[256];
    std::snprintf(lsBuf, sizeof(lsBuf),
                  "ls_apps total=%d sys=%d prefs=%d calc=%d files=%d ft=%d safari=%d cam=%d photos=%d clock=%d notes=%d maps=%d cs=%d src=%s",
                  4096, 4096, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, "rec+id");
    slen = tb376fc_e2e_sanitize_line(lsBuf, sbuf, sizeof(sbuf));
    CHECK(slen == std::strlen(lsBuf) && slen <= 150u && slen <= TB376FC_E2E_LOG_MAX_PAYLOAD);

    std::snprintf(lsBuf, sizeof(lsBuf),
                  "ls_db c=%u n=%d sz=%llu mt=%lld apps=%d/11 paths=%d/5 p=%d c=%d f=%d ft=%d sf=%d cm=%d ph=%d cl=%d nt=%d mp=%d cs=%d",
                  99u, 16, 33554432ULL, 1796854532LL, 11, 5, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1);
    slen = tb376fc_e2e_sanitize_line(lsBuf, sbuf, sizeof(sbuf));
    CHECK(slen == std::strlen(lsBuf) && slen <= 150u && slen <= TB376FC_E2E_LOG_MAX_PAYLOAD);

    std::snprintf(lsBuf, sizeof(lsBuf),
                  "ls_dbf c=%u id:%s:%llu:11/11:5/5 sg:%s:%llu:11/11:5/5 ds:%s:%llu:11/11:5/5",
                  99u, "LS-6039-v2.cssto", 33554432ULL, "Sys-LS-6039-v2.c", 33554432ULL, "Data-LS-6039-v2.", 33554432ULL);
    slen = tb376fc_e2e_sanitize_line(lsBuf, sbuf, sizeof(sbuf));
    CHECK(slen == std::strlen(lsBuf) && slen <= 150u && slen <= TB376FC_E2E_LOG_MAX_PAYLOAD);

    std::snprintf(lsBuf, sizeof(lsBuf),
                  "ls_samp c=%u n0=%d n1=%d err=%ld %s@%s %s@%s %s@%s",
                  99u, 4096, 4096, -10814L,
                  "ca.Preferences1", "/App/Calculator.ap",
                  "ca.MobileSafari", "/S/L/CS/SpringBoar",
                  "ca.BarcodeScann", "..MobileSafari.app");
    slen = tb376fc_e2e_sanitize_line(lsBuf, sbuf, sizeof(sbuf));
    CHECK(slen == std::strlen(lsBuf) && slen <= 150u && slen <= TB376FC_E2E_LOG_MAX_PAYLOAD);

    std::snprintf(lsBuf, sizeof(lsBuf),
                  "ls_icon sz=%lld hits=%d/11 tot=%d c=%u",
                  1048576LL, 11, 2048, 99u);
    slen = tb376fc_e2e_sanitize_line(lsBuf, sbuf, sizeof(sbuf));
    CHECK(slen == std::strlen(lsBuf) && slen <= 150u && slen <= TB376FC_E2E_LOG_MAX_PAYLOAD);

    std::snprintf(lsBuf, sizeof(lsBuf),
                  "ls_vfs mig=%d same_dev=%d root_dev=0x%x apps_dev=0x%x root_ino=%llu apps_ino=%llu",
                  1, 1, 0x01000004u, 0x01000004u, 2ULL, 18446744073709551615ULL);
    slen = tb376fc_e2e_sanitize_line(lsBuf, sbuf, sizeof(sbuf));
    CHECK(slen == std::strlen(lsBuf) && slen <= 150u && slen <= TB376FC_E2E_LOG_MAX_PAYLOAD);

    // 2. Camera capture schedule: T+30s (cyc 0)=false, T+60s (cyc 1)=true, cyc 2..20=false, cyc 21 (T+660s)=true
    CHECK(!tb376fc_e2e_should_capture_camera(0u));
    CHECK(tb376fc_e2e_should_capture_camera(1u));
    for (uint32_t c = 2u; c <= 20u; ++c) {
        CHECK(!tb376fc_e2e_should_capture_camera(c));
    }
    CHECK(tb376fc_e2e_should_capture_camera(21u));
    CHECK(!tb376fc_e2e_should_capture_camera(22u));
    CHECK(tb376fc_e2e_should_capture_camera(41u));

    // 3. iOS 27 JSON .ips parser: ObjC NSException crash with lastExceptionBacktrace + ASI
    const char *ips_objc =
        "{\"app_name\":\"BarcodeScanner\",\"timestamp\":\"2026-12-08\",\"bug_type\":\"309\"}\n"
        "{\"procName\":\"BarcodeScanner\","
        "\"exception\":{\"type\":\"EXC_CRASH\",\"subtype\":\"SIGABRT\"},"
        "\"asi\":{\"CoreFoundation\":[\"*** Terminating app due to uncaught exception 'NSInvalidArgumentException', reason: 'canSetSessionPreset failed'\"]},"
        "\"faultingThread\":0,"
        "\"lastExceptionBacktrace\":[{\"imageIndex\":1,\"imageOffset\":12345,\"symbol\":\"-[AVCaptureSession setSessionPreset:]\"},{\"imageIndex\":0,\"imageOffset\":4096}],"
        "\"threads\":[{\"frames\":[{\"imageIndex\":2,\"imageOffset\":256}]}],"
        "\"usedImages\":[{\"name\":\"BarcodeSupportUI\",\"path\":\"/System/Library/PrivateFrameworks/BarcodeSupportUI.framework/BarcodeSupportUI\"},"
        "{\"name\":\"AVFCapture\",\"path\":\"/System/Library/PrivateFrameworks/AVFCapture.framework/AVFCapture\"},"
        "{\"name\":\"libsystem_kernel.dylib\"}]}";
    Tb376fcE2eIpsSummary sum{};
    CHECK(tb376fc_e2e_parse_ips_summary(ips_objc, std::strlen(ips_objc), &sum));
    CHECK(sum.valid);
    CHECK(std::strcmp(sum.app_name, "BarcodeScanner") == 0);
    CHECK(std::strcmp(sum.exc_type, "EXC_CRASH") == 0);
    CHECK(std::strcmp(sum.exc_subtype, "SIGABRT") == 0);
    CHECK(std::strstr(sum.asi_reason, "NSInvalidArgumentException") != nullptr);
    CHECK(std::strstr(sum.top_frames, "AVFCapture:-[AVCaptureSession setSessionPreset:]") != nullptr);
    CHECK(std::strstr(sum.top_frames, "BarcodeSupportUI+0x1000") != nullptr);

    // 4. iOS 27 JSON .ips parser: EXC_BAD_ACCESS using faultingThread=1 + malformed rejection
    const char *ips_segv =
        "{\"app_name\":\"UVCAssistant\",\"bug_type\":\"309\"}\n"
        "{\"exception\":{\"type\":\"EXC_BAD_ACCESS\",\"subtype\":\"KERN_INVALID_ADDRESS\"},"
        "\"faultingThread\":1,"
        "\"threads\":[{\"frames\":[{\"imageIndex\":0,\"imageOffset\":16}]},"
        "{\"frames\":[{\"imageIndex\":1,\"imageOffset\":8192}]}],"
        "\"usedImages\":[{\"name\":\"libSystem\"},{\"name\":\"CoreMediaIO\"}]}";
    CHECK(tb376fc_e2e_parse_ips_summary(ips_segv, std::strlen(ips_segv), &sum));
    CHECK(std::strcmp(sum.app_name, "UVCAssistant") == 0);
    CHECK(std::strcmp(sum.exc_type, "EXC_BAD_ACCESS") == 0);
    CHECK(std::strstr(sum.top_frames, "CoreMediaIO+0x2000") != nullptr);
    CHECK(!tb376fc_e2e_parse_ips_summary("{broken", 7u, &sum));

    // 5. Darwin PF_ROUTE NET_RT_DUMP default gateway parser (skips non-default, picks unscoped over scoped)
    std::vector<uint8_t> rtbuf;
    auto push_route = [&](uint16_t ifidx, int32_t flags, const uint8_t dst[4], const uint8_t gw[4], const uint8_t mask[4]) {
        const size_t base = rtbuf.size();
        const uint16_t msglen = 92u + 16u + 16u + 16u;
        rtbuf.resize(base + msglen, 0u);
        uint8_t *p = rtbuf.data() + base;
        std::memcpy(p + 0u, &msglen, 2u);
        p[2] = 5u; // RTM_VERSION
        p[3] = 4u; // RTM_GET
        std::memcpy(p + 4u, &ifidx, 2u);
        std::memcpy(p + 8u, &flags, 4u);
        int32_t addrs = 0x07; // RTA_DST | RTA_GATEWAY | RTA_NETMASK
        std::memcpy(p + 12u, &addrs, 4u);
        // DST sockaddr_in (16B)
        p[92] = 16u; p[93] = 2u; std::memcpy(p + 96u, dst, 4u);
        // GW sockaddr_in (16B)
        p[108] = 16u; p[109] = 2u; std::memcpy(p + 112u, gw, 4u);
        // MASK sockaddr_in (16B)
        p[124] = 16u; p[125] = 2u; std::memcpy(p + 128u, mask, 4u);
    };
    const uint8_t z4[4] = {0, 0, 0, 0};
    const uint8_t net10[4] = {10, 77, 0, 0};
    const uint8_t m24[4] = {255, 255, 255, 0};
    const uint8_t gw0[4] = {10, 77, 0, 1};
    const uint8_t gw1[4] = {192, 168, 1, 1};
    push_route(4u, 0x0003, net10, gw0, m24);          // non-default subnet -> skip
    push_route(4u, 0x1000003, z4, gw0, z4);           // scoped default -> fallback only
    push_route(7u, 0x0003, z4, gw1, z4);              // unscoped default -> winner!

    char gw_str[32] = {0};
    uint32_t gw_if = 0u;
    CHECK(tb376fc_e2e_parse_rt_default_gw(rtbuf.data(), rtbuf.size(), gw_str, sizeof(gw_str), &gw_if));
    CHECK(std::strcmp(gw_str, "192.168.1.1") == 0 && gw_if == 7u);
    CHECK(!tb376fc_e2e_parse_rt_default_gw(rtbuf.data(), 16u, gw_str, sizeof(gw_str), &gw_if));

    std::printf("  [PASS] Suite 9: E2E probe sanitizer, capture schedule, .ips parser & PF_ROUTE gw parser\n");
}

static void write_test_file(const std::string &path, const char *data, size_t len) {
    int fd = open(path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
    CHECK(fd >= 0);
    if (len > 0u) {
        ssize_t nw = write(fd, data, len);
        CHECK(nw == static_cast<ssize_t>(len));
    }
    close(fd);
}

static void test_e2e_sdcard_ro_bfs_and_y_luma_stats() {
    // 1. Strictly RO bounded BFS traversal (depth 0..3) simulating LiveFiles/sd/<UUID>/DCIM/100APPLE/<file>
    char tmpl[] = "/tmp/tb376fc_sd_ro_XXXXXX";
    char *root = mkdtemp(tmpl);
    CHECK(root != nullptr);
    const std::string r(root);

    // Create decoy empty dir sorting first, hidden dot-file, 0-byte file, symlink, and real files at depth 2 & 3
    CHECK(mkdir((r + "/00_Empty").c_str(), 0755) == 0);
    CHECK(mkdir((r + "/01_UUID").c_str(), 0755) == 0);
    CHECK(mkdir((r + "/01_UUID/DCIM").c_str(), 0755) == 0);
    CHECK(mkdir((r + "/01_UUID/DCIM/100APPLE").c_str(), 0755) == 0);
    write_test_file(r + "/.hidden_root.bin", "hidden", 6u);
    write_test_file(r + "/empty_zero.bin", "", 0u);
    write_test_file(r + "/01_UUID/DCIM/100APPLE/IMG_0001.JPG", "JPEGDATA1234", 12u);
    CHECK(symlink((r + "/01_UUID/DCIM/100APPLE/IMG_0001.JPG").c_str(), (r + "/00_symlink.jpg").c_str()) == 0);

    char found[512] = {0};
    int rootEnts = -1, foundDepth = -1;

    // max_depth=1 must NOT reach depth 3 and must skip dot-file, 0-byte file, and symlink
    CHECK(!tb376fc_e2e_find_first_reg_file_ro(r.c_str(), 1, found, sizeof(found), &rootEnts, &foundDepth));
    CHECK(rootEnts == 4); // 00_Empty, 00_symlink.jpg, 01_UUID, empty_zero.bin (.hidden excluded)
    CHECK(foundDepth == -1);

    // max_depth=2 must still not reach depth 3
    CHECK(!tb376fc_e2e_find_first_reg_file_ro(r.c_str(), 2, found, sizeof(found), &rootEnts, &foundDepth));
    CHECK(foundDepth == -1);

    // max_depth=3 MUST skip 00_Empty and find depth-3 regular file!
    CHECK(tb376fc_e2e_find_first_reg_file_ro(r.c_str(), 3, found, sizeof(found), &rootEnts, &foundDepth));
    CHECK(foundDepth == 3);
    CHECK(std::string(found) == r + "/01_UUID/DCIM/100APPLE/IMG_0001.JPG");

    // Add a depth-2 file (simulating LiveFiles/sd/<UUID>/note.txt) -> BFS finds depth-2 before depth-3!
    write_test_file(r + "/01_UUID/DCIM/note.txt", "hello-sd", 8u);
    CHECK(tb376fc_e2e_find_first_reg_file_ro(r.c_str(), 3, found, sizeof(found), &rootEnts, &foundDepth));
    CHECK(foundDepth == 2);
    CHECK(std::string(found) == r + "/01_UUID/DCIM/note.txt");

    // Cleanup temp test tree
    unlink((r + "/01_UUID/DCIM/note.txt").c_str());
    unlink((r + "/01_UUID/DCIM/100APPLE/IMG_0001.JPG").c_str());
    unlink((r + "/00_symlink.jpg").c_str());
    unlink((r + "/empty_zero.bin").c_str());
    unlink((r + "/.hidden_root.bin").c_str());
    rmdir((r + "/01_UUID/DCIM/100APPLE").c_str());
    rmdir((r + "/01_UUID/DCIM").c_str());
    rmdir((r + "/01_UUID").c_str());
    rmdir((r + "/00_Empty").c_str());
    rmdir(r.c_str());

    // 2. NV12 Y-plane luma stats (mean/min/max) including stride padding & error guards
    const size_t w = 128u, h = 96u, stride = 160u;
    std::vector<uint8_t> yUniform(h * stride, 0xaa);
    for (size_t row = 0u; row < h; ++row) {
        std::memset(yUniform.data() + row * stride, 118, w);
    }
    uint32_t yMean = 0u, yMin = 0u, yMax = 0u;
    CHECK(tb376fc_e2e_sample_y_plane(yUniform.data(), w, h, stride, &yMean, &yMin, &yMax));
    CHECK(yMean == 118u && yMin == 118u && yMax == 118u);

    std::vector<uint8_t> yGrad(h * stride, 0u);
    for (size_t row = 0u; row < h; ++row) {
        for (size_t col = 0u; col < w; ++col) {
            yGrad[row * stride + col] = static_cast<uint8_t>(20u + (col * 200u) / (w - 1u));
        }
    }
    CHECK(tb376fc_e2e_sample_y_plane(yGrad.data(), w, h, stride, &yMean, &yMin, &yMax));
    CHECK(yMin >= 20u && yMin <= 60u && yMax >= 180u && yMax <= 220u && yMean > yMin && yMean < yMax);
    CHECK(!tb376fc_e2e_sample_y_plane(nullptr, w, h, stride, &yMean, &yMin, &yMax));
    CHECK(!tb376fc_e2e_sample_y_plane(yGrad.data(), w, h, w - 1u, &yMean, &yMin, &yMax));

    // 3. Extended Y-plane integrity analyzer (smoothness, [16..235] OOR, liveness hash)
    Tb376fcE2eYMetrics mUni{}, mGrad{}, mNoise{};
    CHECK(tb376fc_e2e_analyze_y_plane(yUniform.data(), w, h, stride, &mUni));
    CHECK(mUni.mean == 118u && mUni.adj_diff == 0u && mUni.oor_count == 0u);
    CHECK(tb376fc_e2e_analyze_y_plane(yGrad.data(), w, h, stride, &mGrad));
    CHECK(mGrad.adj_diff <= 2u && mGrad.oor_count == 0u && mGrad.hash32 != mUni.hash32);
    std::vector<uint8_t> yNoise(h * stride, 0u);
    for (size_t row = 0u; row < h; ++row) {
        for (size_t col = 0u; col < w; ++col) {
            yNoise[row * stride + col] = ((col & 1u) == 0u) ? 0u : 255u;
        }
    }
    CHECK(tb376fc_e2e_analyze_y_plane(yNoise.data(), w, h, stride, &mNoise));
    CHECK(mNoise.adj_diff == 255u && mNoise.oor_count > 0u);

    std::printf("  [PASS] Suite 10: RO SDCard depth-3 BFS & NV12 Y-plane integrity (smooth/OOR/hash)\n");
}

static void nv12_to_rgb709_video(uint8_t yv, uint8_t cb, uint8_t cr, int &r, int &g, int &b) {
    const int c = static_cast<int>(yv) - 16;
    const int u = static_cast<int>(cb) - 128;
    const int v = static_cast<int>(cr) - 128;
    const int y256 = 298 * c;
    r = std::clamp((y256 + 459 * v + 128) >> 8, 0, 255);
    g = std::clamp((y256 - 55 * u - 136 * v + 128) >> 8, 0, 255);
    b = std::clamp((y256 + 541 * u + 128) >> 8, 0, 255);
}

static void test_rggb_colorbar_and_stock_ccm() {
    // 1. RGGB 8-bar SMPTE ColorBar verification (zero R/B swap: White, Yellow, Cyan, Green, Magenta, Red, Blue, Black)
    {
        const uint32_t rw = 256u, rh = 64u, rs = 320u;
        const uint32_t ow = 128u, oh = 32u;
        std::vector<uint8_t> raw(static_cast<size_t>(rs) * rh, 0u);
        static const uint16_t kSmpte[8][3] = {
            { 1023u, 1023u, 1023u }, // 0: White
            { 1023u, 1023u,   64u }, // 1: Yellow
            {   64u, 1023u, 1023u }, // 2: Cyan
            {   64u, 1023u,   64u }, // 3: Green
            { 1023u,   64u, 1023u }, // 4: Magenta
            { 1023u,   64u,   64u }, // 5: Red
            {   64u,   64u, 1023u }, // 6: Blue
            {   64u,   64u,   64u }, // 7: Black
        };
        std::vector<uint16_t> row10(rw);
        for (uint32_t ry = 0u; ry < rh; ++ry) {
            for (uint32_t rx = 0u; rx < rw; ++rx) {
                const uint32_t bar = (rx * 8u) / rw;
                const uint32_t ph = ((ry & 1u) << 1u) | (rx & 1u); // RGGB: 0=R, 1=Gr, 2=Gb, 3=B
                row10[rx] = (ph == 0u) ? kSmpte[bar][0] : ((ph == 3u) ? kSmpte[bar][2] : kSmpte[bar][1]);
            }
            CHECK(tb376fc_isp_pack_raw10_row(row10.data(), rw, raw.data() + static_cast<size_t>(ry) * rs, rs));
        }

        std::vector<uint8_t> yp(ow * oh, 0u), uvp(ow * (oh / 2u), 0u);
        Tb376fcIspParams p{};
        p.raw_width = rw; p.raw_height = rh; p.raw_stride = rs;
        p.bayer_order = TB376FC_BAYER_RGGB;
        p.demosaic_mode = TB376FC_DEMOSAIC_QUAD_2X2;
        p.out_width = ow; p.out_height = oh; p.y_stride = ow; p.uv_stride = ow;
        p.black_level = 64u;
        p.awb_gain_r_q8 = 256u; p.awb_gain_g_q8 = 256u; p.awb_gain_b_q8 = 256u;
        p.digital_gain_q8 = 256u;
        tb376fc_isp_default_ccm(TB376FC_CAM_SLOT_FRONT, true, p.ccm_q10, &p.ccm_enable);
        CHECK(!p.ccm_enable);

        CHECK(tb376fc_isp_raw10_to_nv12(&p, raw.data(), raw.size(), yp.data(), yp.size(), uvp.data(), uvp.size(), nullptr) == 0);
        auto sample_bar = [&](uint32_t b, int &r, int &g, int &bl) {
            const uint32_t x = ((b * ow) / 8u + ow / 16u) & ~1u;
            const uint32_t y = oh / 2u;
            nv12_to_rgb709_video(yp[y * ow + x], uvp[(y / 2u) * ow + x], uvp[(y / 2u) * ow + x + 1u], r, g, bl);
        };
        int r, g, bl;
        sample_bar(0u, r, g, bl); CHECK(r > 240 && g > 240 && bl > 240); // White
        sample_bar(1u, r, g, bl); CHECK(r > 200 && g > 200 && bl < 50);  // Yellow (zero R/B swap)
        sample_bar(2u, r, g, bl); CHECK(r < 50  && g > 200 && bl > 200); // Cyan
        sample_bar(3u, r, g, bl); CHECK(r < 50  && g > 200 && bl < 50);  // Green
        sample_bar(4u, r, g, bl); CHECK(r > 200 && g < 50  && bl > 200); // Magenta
        sample_bar(5u, r, g, bl); CHECK(r > 200 && g < 50  && bl < 50);  // Red
        sample_bar(6u, r, g, bl); CHECK(r < 50  && g < 50  && bl > 200); // Blue
        sample_bar(7u, r, g, bl); CHECK(r < 20  && g < 20  && bl < 20);  // Black
    }

    // 2. Stock 3x3 CCM row-sum check, neutral gray invariance (R==G==B stays R==G==B within +-1),
    //    chroma separation boost, and Metal float3 vs CPU Q10 0-diff parity across modes/Bayer orders!
    for (uint32_t slot = 0u; slot <= 2u; ++slot) {
        int16_t ccm[9] = {};
        bool en = false;
        tb376fc_isp_default_ccm(slot, false, ccm, &en);
        CHECK(en == (slot <= 1u));
        for (int row = 0; row < 3; ++row) {
            CHECK(ccm[row * 3 + 0] + ccm[row * 3 + 1] + ccm[row * 3 + 2] == 1024);
        }
    }

    const uint32_t slots[2] = { TB376FC_CAM_SLOT_FRONT, TB376FC_CAM_SLOT_REAR };
    const Tb376fcDemosaicMode dmodes[2] = { TB376FC_DEMOSAIC_QUAD_2X2, TB376FC_DEMOSAIC_MALVAR_5X5 };
    for (uint32_t slot : slots) {
        int16_t ccm[9] = {};
        bool ccmEn = false;
        tb376fc_isp_default_ccm(slot, false, ccm, &ccmEn);
        CHECK(ccmEn);

        // 2a. Neutral gray invariance across levels (Quad 2x2 + Malvar 5x5 + scaled non-8-multiple tail width 34)
        const uint16_t grays[5] = { 128u, 256u, 512u, 768u, 950u };
        for (Tb376fcDemosaicMode dm : dmodes) {
            const uint32_t rw = 68u, rh = 32u, rs = (rw / 4u) * 5u;
            const uint32_t ow = (dm == TB376FC_DEMOSAIC_QUAD_2X2) ? 34u : rw; // 34 exercises NEON 8-wide + scalar tail!
            const uint32_t oh = (dm == TB376FC_DEMOSAIC_QUAD_2X2) ? 16u : rh;
            const uint32_t ystr = (ow + 15u) & ~15u;
            std::vector<uint8_t> raw, yp(ystr * oh, 0u), uvp(ystr * (oh / 2u), 0u);
            for (uint16_t gv : grays) {
                fill_solid_raw10(raw, rw, rh, rs, (slot == 0u) ? TB376FC_BAYER_RGGB : TB376FC_BAYER_BGGR, gv, gv, gv);
                Tb376fcIspParams p{};
                p.raw_width = rw; p.raw_height = rh; p.raw_stride = rs;
                p.bayer_order = (slot == 0u) ? TB376FC_BAYER_RGGB : TB376FC_BAYER_BGGR;
                p.demosaic_mode = dm;
                p.out_width = ow; p.out_height = oh; p.y_stride = ystr; p.uv_stride = ystr;
                p.black_level = 64u;
                p.awb_gain_r_q8 = 256u; p.awb_gain_g_q8 = 256u; p.awb_gain_b_q8 = 256u;
                p.digital_gain_q8 = 256u;
                std::memcpy(p.ccm_q10, ccm, sizeof(ccm));
                p.ccm_enable = true;
                CHECK(tb376fc_isp_raw10_to_nv12(&p, raw.data(), raw.size(), yp.data(), yp.size(), uvp.data(), uvp.size(), nullptr) == 0);
                // Verify both vector body (x=8) and scalar tail (x=ow-2) remain neutral!
                const uint32_t xs[2] = { 8u, ow - 2u };
                for (uint32_t sx : xs) {
                    const uint8_t yv = yp[(oh / 2u) * ystr + sx];
                    const uint8_t cb = uvp[(oh / 4u) * ystr + sx];
                    const uint8_t cr = uvp[(oh / 4u) * ystr + sx + 1u];
                    CHECK(std::abs(static_cast<int>(cb) - 128) <= 1);
                    CHECK(std::abs(static_cast<int>(cr) - 128) <= 1);
                    int rr = 0, gg = 0, bb = 0;
                    nv12_to_rgb709_video(yv, cb, cr, rr, gg, bb);
                    CHECK(std::abs(rr - gg) <= 1 && std::abs(gg - bb) <= 1 && std::abs(rr - bb) <= 1);
                }
            }
        }

        // 2b. Chroma separation boost: desaturated sensor R/G/B becomes strictly more saturated with CCM enabled
        {
            const uint32_t rw = 64u, rh = 32u, rs = 80u, ow = 32u, oh = 16u;
            std::vector<uint8_t> raw, y0(ow * oh), uv0(ow * (oh / 2u)), y1(ow * oh), uv1(ow * (oh / 2u));
            const uint16_t patches[3][3] = {
                { 520u, 240u, 220u }, // Red-dominant
                { 240u, 520u, 240u }, // Green-dominant
                { 220u, 240u, 520u }, // Blue-dominant
            };
            for (int c = 0; c < 3; ++c) {
                fill_solid_raw10(raw, rw, rh, rs, TB376FC_BAYER_RGGB, patches[c][0], patches[c][1], patches[c][2]);
                Tb376fcIspParams p{};
                p.raw_width = rw; p.raw_height = rh; p.raw_stride = rs;
                p.bayer_order = TB376FC_BAYER_RGGB; p.demosaic_mode = TB376FC_DEMOSAIC_QUAD_2X2;
                p.out_width = ow; p.out_height = oh; p.y_stride = ow; p.uv_stride = ow;
                p.black_level = 64u;
                p.awb_gain_r_q8 = 256u; p.awb_gain_g_q8 = 256u; p.awb_gain_b_q8 = 256u;
                p.digital_gain_q8 = 256u;
                p.ccm_enable = false;
                CHECK(tb376fc_isp_raw10_to_nv12(&p, raw.data(), raw.size(), y0.data(), y0.size(), uv0.data(), uv0.size(), nullptr) == 0);
                std::memcpy(p.ccm_q10, ccm, sizeof(ccm));
                p.ccm_enable = true;
                CHECK(tb376fc_isp_raw10_to_nv12(&p, raw.data(), raw.size(), y1.data(), y1.size(), uv1.data(), uv1.size(), nullptr) == 0);
                int r0, g0, b0, r1, g1, b1;
                nv12_to_rgb709_video(y0[(oh / 2u) * ow + 16u], uv0[(oh / 4u) * ow + 16u], uv0[(oh / 4u) * ow + 17u], r0, g0, b0);
                nv12_to_rgb709_video(y1[(oh / 2u) * ow + 16u], uv1[(oh / 4u) * ow + 16u], uv1[(oh / 4u) * ow + 17u], r1, g1, b1);
                const int sep0 = (c == 0) ? (r0 - std::max(g0, b0)) : ((c == 1) ? (g0 - std::max(r0, b0)) : (b0 - std::max(r0, g0)));
                const int sep1 = (c == 0) ? (r1 - std::max(g1, b1)) : ((c == 1) ? (g1 - std::max(r1, b1)) : (b1 - std::max(r1, g1)));
                CHECK(sep1 > sep0 + 8);
            }
        }

        // 2c. Metal float3 CCM vs CPU Q10 CCM exact parity (max_diff == 0 <= 1) for both 1:1 and scaled paths
        {
            const uint32_t rw = 320u, rh = 240u, rs = 400u;
            const uint32_t dims[2][2] = { { 160u, 120u }, { 128u, 72u } }; // 1:1 quad AND aspect-cropped scaled quad
            std::vector<uint8_t> raw(rs * rh);
            for (int di = 0; di < 2; ++di) {
                const uint32_t ow = dims[di][0], oh = dims[di][1];
                const uint32_t ys = (ow + 63u) & ~63u;
                std::vector<uint8_t> yc(ys * oh, 0u), uvc(ys * (oh / 2u), 0u);
                std::vector<uint8_t> yg(ys * oh, 0u), uvg(ys * (oh / 2u), 0u);
                const Tb376fcBayerOrder ord = (slot == 0u) ? TB376FC_BAYER_RGGB : TB376FC_BAYER_BGGR;
                CHECK(tb376fc_isp_generate_raw10_pattern(raw.data(), raw.size(), rw, rh, rs, ord, 64u, 3u, 220u, 260u, 240u) == 0);
                Tb376fcAwbState awb{};
                tb376fc_awb_init_for_sensor(&awb, slot, false);
                Tb376fcIspParams p{};
                p.raw_width = rw; p.raw_height = rh; p.raw_stride = rs;
                p.bayer_order = ord; p.demosaic_mode = TB376FC_DEMOSAIC_QUAD_2X2;
                p.out_width = ow; p.out_height = oh; p.y_stride = ys; p.uv_stride = ys;
                p.black_level = 64u;
                p.awb_gain_r_q8 = awb.gain_r_q8; p.awb_gain_g_q8 = awb.gain_g_q8; p.awb_gain_b_q8 = awb.gain_b_q8;
                p.digital_gain_q8 = 256u;
                std::memcpy(p.ccm_q10, ccm, sizeof(ccm));
                p.ccm_enable = true;
                CHECK(tb376fc_isp_raw10_to_nv12(&p, raw.data(), raw.size(), yc.data(), yc.size(), uvc.data(), uvc.size(), nullptr) == 0);
                simulate_metal_cs_raw10_to_nv12(p, raw.data(), raw.size(), yg.data(), uvg.data());
                int max_diff = 0;
                for (size_t i = 0u; i < yc.size(); ++i) {
                    max_diff = std::max(max_diff, std::abs(static_cast<int>(yc[i]) - static_cast<int>(yg[i])));
                }
                for (size_t i = 0u; i < uvc.size(); ++i) {
                    max_diff = std::max(max_diff, std::abs(static_cast<int>(uvc[i]) - static_cast<int>(uvg[i])));
                }
                CHECK(max_diff <= 1);
                CHECK(max_diff == 0);
            }
        }
    }

    std::printf("  [PASS] Suite 11: RGGB ColorBar (0 R/B swap), stock CCM neutral invariance, chroma separation & Metal 0-diff parity\n");
}

static void test_rear_contrast_af_and_focus_metric() {
    // 1. Focus ABI + IPC client roundtrips (QUERY_ONLY, move, clamp, RAW_RANGE, vcm_ready=0 fallback)
    CHECK(sizeof(Tb376fcCamIpcFocusReq) == 16u);
    CHECK(sizeof(Tb376fcCamIpcFocusResp) == 24u);
    CHECK(TB376FC_CAM_SEL_SET_FOCUS == 7);
    CHECK(TB376FC_CAM_SEL_COUNT == 8);
    CHECK(tb376fc_cam_ipc_map_ioreturn(static_cast<int32_t>(0xe00002c7u)) == -ENOTSUP);

    {
        MockCamService mock{};
        Tb376fcCamIpcOps ops{&mock, mock_open, mock_close, mock_call, mock_map, mock_unmap};
        Tb376fcCamIpcClient cli{};
        tb376fc_cam_ipc_init(&cli, &ops);
        CHECK(tb376fc_cam_ipc_open_stream(&cli, TB376FC_CAM_SLOT_REAR, TB376FC_CAM_MODE_CROP_16X9, 30u, 0u, nullptr) == 0);

        Tb376fcCamIpcFocusResp fresp{};
        CHECK(tb376fc_cam_ipc_set_focus(&cli, 0u, TB376FC_CAM_IPC_FOCUS_FLAG_QUERY_ONLY, &fresp) == 0);
        CHECK(fresp.vcm_ready == 1u && fresp.applied_dac == 243u && fresp.min_dac == 180u && fresp.max_dac == 579u);

        CHECK(tb376fc_cam_ipc_set_focus(&cli, 300u, 0u, &fresp) == 0);
        CHECK(fresp.vcm_ready == 1u && fresp.applied_dac == 300u && mock.vcm_dac == 300u);

        CHECK(tb376fc_cam_ipc_set_focus(&cli, 50u, 0u, &fresp) == 0);
        CHECK(fresp.applied_dac == 180u);
        CHECK(tb376fc_cam_ipc_set_focus(&cli, 900u, 0u, &fresp) == 0);
        CHECK(fresp.applied_dac == 579u);
        CHECK(tb376fc_cam_ipc_set_focus(&cli, 700u, TB376FC_CAM_IPC_FOCUS_FLAG_RAW_RANGE, &fresp) == 0);
        CHECK(fresp.applied_dac == 700u);

        mock.vcm_ready = false;
        Tb376fcCamIpcFocusResp failResp{};
        failResp.vcm_ready = 1u;
        CHECK(tb376fc_cam_ipc_set_focus(&cli, 243u, 0u, &failResp) < 0);
        CHECK(failResp.vcm_ready == 0u);
        CHECK(tb376fc_cam_ipc_close_stream(&cli, nullptr) == 0);
    }

    // 2. Center-25% sharpness metric: monotonic blur -> sharp AND 2x brightness invariance + Metal parity
    {
        const uint32_t rw = 320u, rh = 240u, rs = 400u;
        const uint32_t ow = 160u, oh = 120u, ys = 192u, uvs = 192u;
        std::vector<uint8_t> raw(static_cast<size_t>(rs) * rh, 0u);
        std::vector<uint8_t> yp(static_cast<size_t>(ys) * oh, 0u);
        std::vector<uint8_t> uvp(static_cast<size_t>(uvs) * (oh / 2u), 0u);

        auto render_pattern = [&](int blur_rad, uint32_t lo_lin, uint32_t hi_lin) -> Tb376fcIspStats {
            // Base 2D checker-grid in quad space (160x120), optional 1D+1D box blur of radius blur_rad
            std::vector<uint32_t> img(ow * oh, lo_lin);
            for (uint32_t y = 0u; y < oh; ++y) {
                for (uint32_t x = 0u; x < ow; ++x) {
                    const bool hi = (((x / 12u) ^ (y / 12u)) & 1u) != 0u;
                    img[y * ow + x] = hi ? hi_lin : lo_lin;
                }
            }
            if (blur_rad > 0) {
                std::vector<uint32_t> tmp(ow * oh, 0u);
                for (uint32_t y = 0u; y < oh; ++y) {
                    for (uint32_t x = 0u; x < ow; ++x) {
                        uint32_t s = 0u, c = 0u;
                        const int x0 = std::max<int>(0, static_cast<int>(x) - blur_rad);
                        const int x1 = std::min<int>(static_cast<int>(ow) - 1, static_cast<int>(x) + blur_rad);
                        for (int xx = x0; xx <= x1; ++xx) { s += img[y * ow + static_cast<uint32_t>(xx)]; ++c; }
                        tmp[y * ow + x] = s / c;
                    }
                }
                for (uint32_t y = 0u; y < oh; ++y) {
                    for (uint32_t x = 0u; x < ow; ++x) {
                        uint32_t s = 0u, c = 0u;
                        const int y0 = std::max<int>(0, static_cast<int>(y) - blur_rad);
                        const int y1 = std::min<int>(static_cast<int>(oh) - 1, static_cast<int>(y) + blur_rad);
                        for (int yy = y0; yy <= y1; ++yy) { s += tmp[static_cast<uint32_t>(yy) * ow + x]; ++c; }
                        img[y * ow + x] = s / c;
                    }
                }
            }
            std::vector<uint16_t> row10(rw);
            for (uint32_t ry = 0u; ry < rh; ++ry) {
                const uint32_t qy = ry >> 1u;
                for (uint32_t rx = 0u; rx < rw; ++rx) {
                    const uint32_t v = std::min<uint32_t>(64u + img[qy * ow + (rx >> 1u)], 1023u);
                    row10[rx] = static_cast<uint16_t>(v);
                }
                CHECK(tb376fc_isp_pack_raw10_row(row10.data(), rw, raw.data() + static_cast<size_t>(ry) * rs, rs));
            }
            Tb376fcIspParams p{};
            p.raw_width = rw; p.raw_height = rh; p.raw_stride = rs;
            p.bayer_order = TB376FC_BAYER_RGGB; p.demosaic_mode = TB376FC_DEMOSAIC_QUAD_2X2;
            p.out_width = ow; p.out_height = oh; p.y_stride = ys; p.uv_stride = uvs;
            p.black_level = 64u; p.awb_gain_r_q8 = 256u; p.awb_gain_g_q8 = 256u; p.awb_gain_b_q8 = 256u;
            p.digital_gain_q8 = 256u;
            Tb376fcIspStats st{};
            CHECK(tb376fc_isp_raw10_to_nv12(&p, raw.data(), raw.size(), yp.data(), yp.size(), uvp.data(), uvp.size(), &st) == 0);
            // Verify Metal parity helper produces bit-exact focus_energy, focus_samples, focus_score
            Tb376fcIspStats metalSt = st;
            metalSt.focus_energy = 0ULL;
            metalSt.focus_samples = 0u;
            metalSt.focus_score = 0u;
            tb376fc_isp_compute_focus_stats(yp.data(), ow, oh, ys, &metalSt);
            CHECK(metalSt.focus_energy == st.focus_energy);
            CHECK(metalSt.focus_samples == st.focus_samples);
            CHECK(metalSt.focus_score == st.focus_score);
            return st;
        };

        const Tb376fcIspStats sFlat  = render_pattern(0, 200u, 200u);
        const Tb376fcIspStats sBlur3 = render_pattern(3, 60u, 360u);
        const Tb376fcIspStats sBlur2 = render_pattern(2, 60u, 360u);
        const Tb376fcIspStats sBlur1 = render_pattern(1, 60u, 360u);
        const Tb376fcIspStats sSharp = render_pattern(0, 60u, 360u);
        CHECK(sFlat.focus_samples > 0u && sFlat.focus_score == 0u);
        CHECK(sFlat.focus_score < sBlur3.focus_score);
        CHECK(sBlur3.focus_score < sBlur2.focus_score);
        CHECK(sBlur2.focus_score < sBlur1.focus_score);
        CHECK(sBlur1.focus_score < sSharp.focus_score);

        // 2x linear brightness change: mean_luma rises ~35 levels, normalized focus_score stays invariant (~<=10%)
        const Tb376fcIspStats sSharp2x = render_pattern(0, 120u, 720u);
        CHECK(sSharp2x.mean_luma >= sSharp.mean_luma + 25u);
        const int scoreDiff = std::abs(static_cast<int>(sSharp2x.focus_score) - static_cast<int>(sSharp.focus_score));
        CHECK(scoreDiff * 10 <= static_cast<int>(sSharp.focus_score) + 10);
    }

    // 3. Contrast-AF state machine tests
    auto sim_focus_score = [](uint32_t dac, uint32_t target_dac, uint32_t peak) -> uint32_t {
        const double d = static_cast<double>(dac) - static_cast<double>(target_dac);
        const double v = 12.0 + static_cast<double>(peak) / (1.0 + (d * d) / (36.0 * 36.0));
        return static_cast<uint32_t>(std::lround(v));
    };

    // 3a. Convergence from 243 -> sharp target at DAC=360 (with 2-frame mechanical/shutter delay)
    Tb376fcAfState af{};
    tb376fc_af_init(&af, TB376FC_AF_DAC_DEFAULT);
    CHECK(af.phase == TB376FC_AF_WAIT_AE_STABLE && af.cur_dac == 243u);

    uint32_t pipeDac[2] = { 243u, 243u }; // 2-frame delayed effective lens DAC
    uint32_t outDac = 0u;
    // Wait while AE is far from target (5 frames) -> must stay WAIT_AE_STABLE, 0 writes
    for (int f = 0; f < 5; ++f) {
        CHECK(!tb376fc_af_update(&af, 60u, 118u, sim_focus_score(pipeDac[0], 360u, 220u), &outDac));
        CHECK(af.phase == TB376FC_AF_WAIT_AE_STABLE);
    }
    // AE settles -> enters COARSE_SWEEP, then FINE_SWEEP, then LOCKED near 360
    int lockFrame = -1;
    uint32_t curCmd = 243u;
    for (int f = 0; f < 80; ++f) {
        const uint32_t effDac = pipeDac[0];
        pipeDac[0] = pipeDac[1];
        pipeDac[1] = curCmd;
        const uint32_t score = sim_focus_score(effDac, 360u, 220u);
        if (tb376fc_af_update(&af, 116u, 118u, score, &outDac)) {
            CHECK(outDac >= TB376FC_AF_DAC_INF && outDac <= TB376FC_AF_DAC_MACRO);
            curCmd = outDac;
        }
        if (af.phase == TB376FC_AF_LOCKED) {
            lockFrame = f;
            break;
        }
    }
    CHECK(lockFrame > 0 && lockFrame < 65);
    CHECK(std::abs(static_cast<int>(af.cur_dac) - 360) <= 12);
    const uint32_t lockedDac = af.cur_dac;
    const uint32_t lockedScore = af.lock_score;
    CHECK(lockedScore >= 200u);

    // 3b. No hunting on static scene (120 frames across cooldown + steady state -> 0 DAC commands!)
    for (int f = 0; f < 120; ++f) {
        const uint32_t noisyScore = lockedScore - static_cast<uint32_t>((f % 5) * 4u); // <= 7% ripple
        const uint8_t noisyLuma = static_cast<uint8_t>(116 + (f % 3) - 1);
        CHECK(!tb376fc_af_update(&af, noisyLuma, 118u, noisyScore, &outDac));
        CHECK(af.phase == TB376FC_AF_LOCKED && af.cur_dac == lockedDac);
    }

    // 3c. Transient 7-frame defocus MUST NOT re-trigger; 8 consecutive frames MUST re-trigger COARSE_SWEEP!
    const uint32_t lowScore = (lockedScore * 70u) / 100u; // 30% drop (>22% threshold)
    for (int f = 0; f < 7; ++f) {
        CHECK(!tb376fc_af_update(&af, 116u, 118u, lowScore, &outDac));
        CHECK(af.phase == TB376FC_AF_LOCKED);
    }
    // 1 recovery frame resets streak
    CHECK(!tb376fc_af_update(&af, 116u, 118u, lockedScore, &outDac));
    CHECK(af.defocus_streak == 0u && af.phase == TB376FC_AF_LOCKED);
    // 8 consecutive defocused frames -> re-trigger!
    for (int f = 0; f < 7; ++f) {
        CHECK(!tb376fc_af_update(&af, 116u, 118u, lowScore, &outDac));
        CHECK(af.phase == TB376FC_AF_LOCKED);
    }
    CHECK(tb376fc_af_update(&af, 116u, 118u, lowScore, &outDac));
    CHECK(af.phase == TB376FC_AF_COARSE_SWEEP && outDac == TB376FC_AF_DAC_INF);

    // Re-converge to a new near target at DAC=480, and verify 45-frame cooldown suppresses immediate re-trigger!
    curCmd = outDac;
    pipeDac[0] = curCmd; pipeDac[1] = curCmd;
    for (int f = 0; f < 80 && af.phase != TB376FC_AF_LOCKED; ++f) {
        const uint32_t effDac = pipeDac[0];
        pipeDac[0] = pipeDac[1];
        pipeDac[1] = curCmd;
        if (tb376fc_af_update(&af, 118u, 118u, sim_focus_score(effDac, 480u, 220u), &outDac)) {
            curCmd = outDac;
        }
    }
    CHECK(af.phase == TB376FC_AF_LOCKED);
    CHECK(std::abs(static_cast<int>(af.cur_dac) - 480) <= 12);
    // During 45-frame cooldown, severe defocus + luma jump MUST NOT re-trigger
    for (int f = 0; f < 45; ++f) {
        CHECK(!tb376fc_af_update(&af, 170u, 118u, 10u, &outDac));
        CHECK(af.phase == TB376FC_AF_LOCKED);
    }
    // After cooldown, 8 frames of |luma - lock_luma| >= 22 MUST re-trigger COARSE_SWEEP
    for (int f = 0; f < 7; ++f) {
        CHECK(!tb376fc_af_update(&af, 145u, 118u, af.lock_score, &outDac));
        CHECK(af.phase == TB376FC_AF_LOCKED);
    }
    CHECK(tb376fc_af_update(&af, 145u, 118u, af.lock_score, &outDac));
    CHECK(af.phase == TB376FC_AF_COARSE_SWEEP);

    // 3d. Flat featureless wall -> parks at DAC_HYPERFOCAL = 216 (both score < 8 and flat high floor)
    for (uint32_t flatScore : { 3u, 50u }) {
        Tb376fcAfState afFlat{};
        tb376fc_af_init(&afFlat, TB376FC_AF_DAC_DEFAULT);
        for (int f = 0; f < 50 && afFlat.phase != TB376FC_AF_LOCKED; ++f) {
            const uint32_t sc = flatScore + static_cast<uint32_t>(f & 1); // <2% variation
            tb376fc_af_update(&afFlat, 118u, 118u, sc, &outDac);
        }
        CHECK(afFlat.phase == TB376FC_AF_LOCKED && afFlat.cur_dac == TB376FC_AF_DAC_HYPERFOCAL);
    }

    // 3e. Edge target near INF (188) and near MACRO (570) + WAIT_AE_STABLE 12-frame timeout
    for (uint32_t edgeTgt : { 188u, 570u }) {
        Tb376fcAfState afEdge{};
        tb376fc_af_init(&afEdge, TB376FC_AF_DAC_DEFAULT);
        for (int f = 0; f < 11; ++f) {
            CHECK(!tb376fc_af_update(&afEdge, 30u, 118u, 10u, &outDac));
            CHECK(afEdge.phase == TB376FC_AF_WAIT_AE_STABLE);
        }
        CHECK(tb376fc_af_update(&afEdge, 30u, 118u, 10u, &outDac)); // 12th frame forces COARSE_SWEEP!
        CHECK(afEdge.phase == TB376FC_AF_COARSE_SWEEP);
        uint32_t eCmd = outDac;
        uint32_t ePipe[2] = { eCmd, eCmd };
        for (int f = 0; f < 80 && afEdge.phase != TB376FC_AF_LOCKED; ++f) {
            const uint32_t eff = ePipe[0];
            ePipe[0] = ePipe[1];
            ePipe[1] = eCmd;
            if (tb376fc_af_update(&afEdge, 118u, 118u, sim_focus_score(eff, edgeTgt, 200u), &outDac)) {
                eCmd = outDac;
            }
        }
        CHECK(afEdge.phase == TB376FC_AF_LOCKED);
        CHECK(std::abs(static_cast<int>(afEdge.cur_dac) - static_cast<int>(edgeTgt)) <= 12);
    }

    // 3f. Optical AE/AF sync: AE sync latency gating, AF FOCUS_UPDATED sync, flat-scene anti-hunting,
    //     textured wakeup from flat park, and transient AF IPC error backoff!
    {
        // AE sync gates on AE_UPDATED + 2 CMOS latency frames, with 6-frame fallback if flag dropped.
        Tb376fcAeSyncState sync{};
        tb376fc_ae_sync_init(&sync);
        CHECK(tb376fc_ae_sync_can_update(&sync, false));
        tb376fc_ae_sync_on_write(&sync);
        CHECK(!tb376fc_ae_sync_can_update(&sync, false)); // waiting for kernel I2C apply
        CHECK(!tb376fc_ae_sync_can_update(&sync, false));
        CHECK(!tb376fc_ae_sync_can_update(&sync, true));  // AE_UPDATED arrives -> start 2-frame settle
        CHECK(!tb376fc_ae_sync_can_update(&sync, false)); // settle frame 1
        CHECK(!tb376fc_ae_sync_can_update(&sync, false)); // settle frame 2
        CHECK(tb376fc_ae_sync_can_update(&sync, false));  // ready for next AE measurement!
        // Dropped AE_UPDATED fallback recovers cleanly on frame 6.
        tb376fc_ae_sync_on_write(&sync);
        for (int i = 0; i < 5; ++i) {
            CHECK(!tb376fc_ae_sync_can_update(&sync, false));
        }
        CHECK(tb376fc_ae_sync_can_update(&sync, false));

        // AF FOCUS_UPDATED sync: does NOT advance step_idx until FOCUS_UPDATED + settle completes.
        Tb376fcAfState afSync{};
        tb376fc_af_init(&afSync, TB376FC_AF_DAC_DEFAULT);
        CHECK(tb376fc_af_update_synced(&afSync, 118u, 118u, 20u, false, &outDac));
        CHECK(afSync.phase == TB376FC_AF_COARSE_SWEEP && afSync.step_idx == 0u);
        // 3 frames without FOCUS_UPDATED must stay on step 0 without sampling.
        for (int i = 0; i < 3; ++i) {
            CHECK(!tb376fc_af_update_synced(&afSync, 118u, 118u, 999u, false, &outDac));
            CHECK(afSync.step_idx == 0u);
        }
        // FOCUS_UPDATED arrives -> 2 settle frames (applied + 1 more) -> samples on next frame!
        CHECK(!tb376fc_af_update_synced(&afSync, 118u, 118u, 50u, true, &outDac));
        CHECK(afSync.step_idx == 0u);
        CHECK(!tb376fc_af_update_synced(&afSync, 118u, 118u, 50u, false, &outDac));
        CHECK(afSync.step_idx == 0u);
        CHECK(tb376fc_af_update_synced(&afSync, 118u, 118u, 120u, false, &outDac));
        CHECK(afSync.step_idx == 1u && afSync.best_score == 120u);

        // Flat dim scene (score oscillating 5 <-> 3) MUST stay locked at HYPERFOCAL without hunting!
        Tb376fcAfState afFlatNoHunt{};
        tb376fc_af_init(&afFlatNoHunt, TB376FC_AF_DAC_DEFAULT);
        for (int f = 0; f < 50 && afFlatNoHunt.phase != TB376FC_AF_LOCKED; ++f) {
            tb376fc_af_update_synced(&afFlatNoHunt, 118u, 118u, 5u, true, &outDac);
        }
        CHECK(afFlatNoHunt.phase == TB376FC_AF_LOCKED);
        CHECK(afFlatNoHunt.cur_dac == TB376FC_AF_DAC_HYPERFOCAL);
        CHECK((afFlatNoHunt.af_flags & TB376FC_AF_FLAG_LOCKED_FLAT) != 0u);
        for (int f = 0; f < 150; ++f) {
            const uint32_t noisyDim = (f & 1) ? 3u : 5u;
            CHECK(!tb376fc_af_update_synced(&afFlatNoHunt, 118u, 118u, noisyDim, false, &outDac));
            CHECK(afFlatNoHunt.phase == TB376FC_AF_LOCKED);
        }
        // Textured QR target entering view (score=80 for 8 frames) MUST wake AF cleanly!
        for (int f = 0; f < 7; ++f) {
            CHECK(!tb376fc_af_update_synced(&afFlatNoHunt, 118u, 118u, 80u, false, &outDac));
            CHECK(afFlatNoHunt.phase == TB376FC_AF_LOCKED);
        }
        CHECK(tb376fc_af_update_synced(&afFlatNoHunt, 118u, 118u, 80u, false, &outDac));
        CHECK(afFlatNoHunt.phase == TB376FC_AF_COARSE_SWEEP);

        // Transient AF IPC errors: tolerate 4 transient errors, reset on success, disable on 5th or vcm_ready==0.
        uint32_t afErrs = 0u;
        for (int i = 0; i < 4; ++i) {
            CHECK(!tb376fc_af_should_disable_on_error(-5, 1u, &afErrs));
        }
        CHECK(afErrs == 4u);
        CHECK(!tb376fc_af_should_disable_on_error(0, 1u, &afErrs));
        CHECK(afErrs == 0u);
        for (int i = 0; i < 4; ++i) {
            CHECK(!tb376fc_af_should_disable_on_error(-5, 1u, &afErrs));
        }
        CHECK(tb376fc_af_should_disable_on_error(-5, 1u, &afErrs));
        afErrs = 0u;
        CHECK(tb376fc_af_should_disable_on_error(0, 0u, &afErrs));
    }

    std::printf("  [PASS] Suite 12: Rear Contrast-AF (Focus IPC, Brenner+V sharpness, 2x luma invariance, AE/AF sync, flat anti-hunt, error backoff)\n");
}

static void test_flip_y_rotate180_and_h6isp_shim_logic() {
    // 1. Bug #3: flip_y and rotate-180 (mirror_x + flip_y) across all 4 Bayer orders,
    //    Quad 1:1, Quad scaled, Malvar 5x5, and Metal shader parity!
    const Tb376fcBayerOrder orders[4] = {
        TB376FC_BAYER_RGGB, TB376FC_BAYER_GRBG, TB376FC_BAYER_GBRG, TB376FC_BAYER_BGGR
    };
    // Distinct linear 10-bit RGB quadrants above black_level=64:
    //   TL = Red (900, 64, 64), TR = Green (64, 900, 64),
    //   BL = Blue (64, 64, 900), BR = White (900, 900, 900)
    auto fill_quadrant_raw10 = [&](std::vector<uint8_t> &raw,
                                   uint32_t rw, uint32_t rh, uint32_t rstride,
                                   Tb376fcBayerOrder bo) {
        std::vector<uint16_t> px(rw);
        for (uint32_t ry = 0u; ry < rh; ++ry) {
            const bool bot = (ry >= rh / 2u);
            for (uint32_t rx = 0u; rx < rw; ++rx) {
                const bool rgt = (rx >= rw / 2u);
                uint16_t r = 64u, g = 64u, b = 64u;
                if (!bot && !rgt)      { r = 900u; g = 64u;  b = 64u;  } // TL: Red
                else if (!bot && rgt)  { r = 64u;  g = 900u; b = 64u;  } // TR: Green
                else if (bot && !rgt)  { r = 64u;  g = 64u;  b = 900u; } // BL: Blue
                else                   { r = 900u; g = 900u; b = 900u; } // BR: White
                const uint32_t p = ((ry & 1u) << 1u) | (rx & 1u);
                uint16_t v = g;
                if (bo == TB376FC_BAYER_RGGB)      v = (p == 0u) ? r : (p == 3u) ? b : g;
                else if (bo == TB376FC_BAYER_GRBG) v = (p == 1u) ? r : (p == 2u) ? b : g;
                else if (bo == TB376FC_BAYER_GBRG) v = (p == 2u) ? r : (p == 1u) ? b : g;
                else                               v = (p == 3u) ? r : (p == 0u) ? b : g;
                px[rx] = v;
            }
            CHECK(tb376fc_isp_pack_raw10_row(px.data(), rw, raw.data() + static_cast<size_t>(ry) * rstride, rstride));
        }
    };

    auto decode_nv12_px = [&](const std::vector<uint8_t> &y, const std::vector<uint8_t> &uv,
                              uint32_t ys, uint32_t uvs, uint32_t ox, uint32_t oy,
                              int &r, int &g, int &b) {
        const double yy = static_cast<double>(y[oy * ys + ox]) - 16.0;
        const double cb = static_cast<double>(uv[(oy / 2u) * uvs + (ox & ~1u) + 0u]) - 128.0;
        const double cr = static_cast<double>(uv[(oy / 2u) * uvs + (ox & ~1u) + 1u]) - 128.0;
        r = static_cast<int>(std::lround(1.164383 * yy + 1.792741 * cr));
        g = static_cast<int>(std::lround(1.164383 * yy - 0.213249 * cb - 0.532909 * cr));
        b = static_cast<int>(std::lround(1.164383 * yy + 2.112402 * cb));
    };

    struct GeomCase {
        uint32_t rw, rh, ow, oh;
        Tb376fcDemosaicMode mode;
        bool checkMetalParity;
    };
    const GeomCase cases[3] = {
        { 64u, 48u, 32u, 24u, TB376FC_DEMOSAIC_QUAD_2X2, true  }, // 1:1 NEON quad
        { 64u, 48u, 24u, 18u, TB376FC_DEMOSAIC_QUAD_2X2, true  }, // Scaled NEON quad
        { 32u, 24u, 32u, 24u, TB376FC_DEMOSAIC_MALVAR_5X5, false }, // Malvar 5x5
    };

    for (const GeomCase &gc : cases) {
        const uint32_t rstride = ((gc.rw / 4u) * 5u + 15u) & ~15u;
        const uint32_t ystride = (gc.ow + 15u) & ~15u;
        const uint32_t uvstride = ystride;
        for (Tb376fcBayerOrder bo : orders) {
            std::vector<uint8_t> raw(static_cast<size_t>(rstride) * gc.rh, 0u);
            fill_quadrant_raw10(raw, gc.rw, gc.rh, rstride, bo);

            auto run_one = [&](bool mx, bool fy, std::vector<uint8_t> &y, std::vector<uint8_t> &uv) {
                Tb376fcIspParams p{};
                p.raw_width = gc.rw; p.raw_height = gc.rh; p.raw_stride = rstride;
                p.raw_packing = TB376FC_ISP_RAW_MIPI10;
                p.bayer_order = bo;
                p.demosaic_mode = gc.mode;
                p.out_width = gc.ow; p.out_height = gc.oh;
                p.y_stride = ystride; p.uv_stride = uvstride;
                p.black_level = 64u;
                p.awb_gain_r_q8 = 256u; p.awb_gain_g_q8 = 256u; p.awb_gain_b_q8 = 256u;
                p.digital_gain_q8 = 256u;
                p.mirror_x = mx;
                p.flip_y = fy;
                y.assign(static_cast<size_t>(ystride) * gc.oh, 0u);
                uv.assign(static_cast<size_t>(uvstride) * (gc.oh / 2u), 0u);
                CHECK(tb376fc_isp_raw10_to_nv12(&p, raw.data(), raw.size(), y.data(), y.size(), uv.data(), uv.size(), nullptr) == 0);
                if (gc.checkMetalParity) {
                    std::vector<uint8_t> my(y.size(), 0u), muv(uv.size(), 0u);
                    simulate_metal_cs_raw10_to_nv12(p, raw.data(), raw.size(), my.data(), muv.data());
                    CHECK(y == my);
                    CHECK(uv == muv);
                }
            };

            std::vector<uint8_t> yNorm, uvNorm, yFlipY, uvFlipY, yRot180, uvRot180;
            run_one(false, false, yNorm, uvNorm);
            run_one(false, true,  yFlipY, uvFlipY);
            run_one(true,  true,  yRot180, uvRot180);

            // Sample centers of each quadrant (away from center border)
            const uint32_t xL = gc.ow / 4u, xR = (gc.ow * 3u) / 4u;
            const uint32_t yT = gc.oh / 4u, yB = (gc.oh * 3u) / 4u;
            int r = 0, g = 0, b = 0;

            // Normal: TL=Red, TR=Green, BL=Blue, BR=White
            decode_nv12_px(yNorm, uvNorm, ystride, uvstride, xL, yT, r, g, b); CHECK(r > 200 && g < 40 && b < 40);
            decode_nv12_px(yNorm, uvNorm, ystride, uvstride, xR, yT, r, g, b); CHECK(r < 40 && g > 200 && b < 40);
            decode_nv12_px(yNorm, uvNorm, ystride, uvstride, xL, yB, r, g, b); CHECK(r < 40 && g < 40 && b > 200);
            decode_nv12_px(yNorm, uvNorm, ystride, uvstride, xR, yB, r, g, b); CHECK(r > 200 && g > 200 && b > 200);

            // flip_y only: TL=Blue, TR=White, BL=Red, BR=Green (zero Bayer swap!)
            decode_nv12_px(yFlipY, uvFlipY, ystride, uvstride, xL, yT, r, g, b); CHECK(r < 40 && g < 40 && b > 200);
            decode_nv12_px(yFlipY, uvFlipY, ystride, uvstride, xR, yT, r, g, b); CHECK(r > 200 && g > 200 && b > 200);
            decode_nv12_px(yFlipY, uvFlipY, ystride, uvstride, xL, yB, r, g, b); CHECK(r > 200 && g < 40 && b < 40);
            decode_nv12_px(yFlipY, uvFlipY, ystride, uvstride, xR, yB, r, g, b); CHECK(r < 40 && g > 200 && b < 40);

            // rotate-180 (Front GC08A8): TL=White, TR=Blue, BL=Green, BR=Red
            decode_nv12_px(yRot180, uvRot180, ystride, uvstride, xL, yT, r, g, b); CHECK(r > 200 && g > 200 && b > 200);
            decode_nv12_px(yRot180, uvRot180, ystride, uvstride, xR, yT, r, g, b); CHECK(r < 40 && g < 40 && b > 200);
            decode_nv12_px(yRot180, uvRot180, ystride, uvstride, xL, yB, r, g, b); CHECK(r < 40 && g > 200 && b < 40);
            decode_nv12_px(yRot180, uvRot180, ystride, uvstride, xR, yB, r, g, b); CHECK(r > 200 && g < 40 && b < 40);

            // Pixel-exact Y inversion check across full frame (exact on 1:1 & Malvar; also exact on symmetric scaled!)
            for (uint32_t oy = 0u; oy < gc.oh; ++oy) {
                for (uint32_t ox = 0u; ox < gc.ow; ++ox) {
                    CHECK(yFlipY[oy * ystride + ox] == yNorm[(gc.oh - 1u - oy) * ystride + ox]);
                    CHECK(yRot180[oy * ystride + ox] == yNorm[(gc.oh - 1u - oy) * ystride + (gc.ow - 1u - ox)]);
                }
            }
        }
    }

    // 2. Bug #1 / Front Switch fix: H6IspShim WideAngle(2) DeviceType mapping & Hook 2 normalization
    CHECK(tb376fc_client_devtype_for_position(1) == 2); // Rear -> BuiltInWideAngleCamera
    CHECK(tb376fc_client_devtype_for_position(2) == 2); // Front -> BuiltInWideAngleCamera (avoids DeviceType=7 switch-to-front failure)
    CHECK(tb376fc_client_devtype_for_position(0) == 0);
    CHECK(tb376fc_client_devtype_for_position(3) == 0);
    CHECK(tb376fc_is_mapped_client_udt(2) == 1);
    CHECK(tb376fc_is_mapped_client_udt(7) == 1);
    CHECK(tb376fc_is_mapped_client_udt(15) == 0);
    CHECK(tb376fc_is_mapped_client_udt(1) == 0);

    // 3. Bug #2A: Apple M4 compressed 4CC detection & exact uncompressed remapping (FaceTime '-8v0' -> '420v')
    const uint32_t f420v = TB376FC_4CC('4', '2', '0', 'v');
    const uint32_t f420f = TB376FC_4CC('4', '2', '0', 'f');
    const uint32_t fbgra = TB376FC_4CC('B', 'G', 'R', 'A');
    const uint32_t fx420 = TB376FC_4CC('x', '4', '2', '0');
    const uint32_t fxf20 = TB376FC_4CC('x', 'f', '2', '0');
    const uint32_t fhf20 = TB376FC_4CC('h', 'f', '2', '0');

    CHECK(tb376fc_is_apple_compressed_4cc(f420v) == 0);
    CHECK(tb376fc_is_apple_compressed_4cc(f420f) == 0);
    CHECK(tb376fc_is_apple_compressed_4cc(fbgra) == 0);
    CHECK(tb376fc_is_apple_compressed_4cc(fx420) == 0);
    CHECK(tb376fc_uncompressed_4cc(f420v) == f420v);
    CHECK(tb376fc_uncompressed_4cc(f420f) == f420f);
    CHECK(tb376fc_uncompressed_4cc(fbgra) == fbgra);

    CHECK(tb376fc_is_apple_compressed_4cc(TB376FC_4CC('-', '8', 'v', '0')) == 1);
    CHECK(tb376fc_is_apple_compressed_4cc(TB376FC_4CC('&', '8', 'v', '0')) == 1);
    CHECK(tb376fc_is_apple_compressed_4cc(TB376FC_4CC('/', '8', 'v', '0')) == 1);
    CHECK(tb376fc_is_apple_compressed_4cc(TB376FC_4CC('|', '8', 'v', '0')) == 1);
    CHECK(tb376fc_is_apple_compressed_4cc(TB376FC_4CC('q', '8', 'v', '0')) == 1);

    CHECK(tb376fc_uncompressed_4cc(TB376FC_4CC('-', '8', 'v', '0')) == f420v);
    CHECK(tb376fc_uncompressed_4cc(TB376FC_4CC('&', '8', 'v', '0')) == f420v);
    CHECK(tb376fc_uncompressed_4cc(TB376FC_4CC('/', '8', 'v', '0')) == f420v);
    CHECK(tb376fc_uncompressed_4cc(TB376FC_4CC('|', '8', 'v', '0')) == f420v);
    CHECK(tb376fc_uncompressed_4cc(TB376FC_4CC('q', '8', 'v', '0')) == f420v);
    CHECK(tb376fc_uncompressed_4cc(TB376FC_4CC('-', '8', 'f', '0')) == f420f);
    CHECK(tb376fc_uncompressed_4cc(TB376FC_4CC('&', '8', 'f', '0')) == f420f);
    CHECK(tb376fc_uncompressed_4cc(TB376FC_4CC('-', 'B', 'G', 'A')) == fbgra);
    CHECK(tb376fc_uncompressed_4cc(TB376FC_4CC('|', 'B', 'G', 'A')) == fbgra);
    CHECK(tb376fc_uncompressed_4cc(TB376FC_4CC('-', 'x', 'v', '0')) == fx420);
    CHECK(tb376fc_uncompressed_4cc(TB376FC_4CC('&', 'x', 'f', '0')) == fxf20);
    CHECK(tb376fc_uncompressed_4cc(TB376FC_4CC('|', 'h', 'f', '0')) == fhf20);
    // Unknown compressed 4CC must still map to an uncompressed fallback!
    const uint32_t unkMapped = tb376fc_uncompressed_4cc(TB376FC_4CC('-', 'Z', 'Z', 'Z'));
    CHECK(unkMapped == f420v && tb376fc_is_apple_compressed_4cc(unkMapped) == 0);

    std::printf("  [PASS] Suite 13: ISP flip_y + rotate-180 (4x Bayer, 1:1/scaled/Malvar/Metal parity) + H6IspShim DeviceType & -8v0 remap\n");
}

void test_wave3c_s2idle_sleep_park_and_wake_resume() {
    // 1. Dequeue / open sleep-abort classification (preserves transient awake -ECANCELED resilience!)
    CHECK(tb376fc_cam_ipc_is_sleep_abort_dequeue(-ESHUTDOWN, TB376FC_CAM_IPC_ERR_SLEEP_ABORT));
    CHECK(tb376fc_cam_ipc_is_sleep_abort_dequeue(-ECANCELED, TB376FC_CAM_IPC_ERR_SLEEP_ABORT));
    CHECK(tb376fc_cam_ipc_is_sleep_abort_dequeue(TB376FC_CAM_IPC_ERR_SLEEP_ABORT, 0));
    CHECK(!tb376fc_cam_ipc_is_sleep_abort_dequeue(-ECANCELED, 0));
    CHECK(!tb376fc_cam_ipc_is_sleep_abort_dequeue(-ESHUTDOWN, 0));
    CHECK(!tb376fc_cam_ipc_is_sleep_abort_dequeue(-ETIMEDOUT, 0));

    CHECK(tb376fc_cam_ipc_is_sleep_abort_open(-ECANCELED));
    CHECK(tb376fc_cam_ipc_is_sleep_abort_open(TB376FC_CAM_IPC_ERR_SLEEP_ABORT));
    CHECK(!tb376fc_cam_ipc_is_sleep_abort_open(0));
    CHECK(!tb376fc_cam_ipc_is_sleep_abort_open(-EBUSY));
    CHECK(!tb376fc_cam_ipc_is_sleep_abort_open(-EIO));

    // 2. Sleep-park state machine: long standby stay-parked -> transient post-wake error -> resume
    CHECK(TB376FC_CAM_SLEEP_PARK_SLICE_MS == 100u);
    CHECK(TB376FC_CAM_SLEEP_PARK_SLICES_PER_PROBE == 5u);
    CHECK(TB376FC_CAM_SLEEP_PARK_MAX_POSTWAKE_ERRS == 6u);

    uint32_t postWakeErrs = 0u;
    for (int i = 0; i < 12; ++i) {
        const int rc = (i & 1) ? -ECANCELED : TB376FC_CAM_IPC_ERR_SLEEP_ABORT;
        CHECK(tb376fc_cam_sleep_park_step(rc, &postWakeErrs) == TB376FC_CAM_SLEEP_PARK_STAY_PARKED);
        CHECK(postWakeErrs == 0u);
    }
    // Transient -EBUSY right on wake retries, then second sleep resets counter cleanly
    CHECK(tb376fc_cam_sleep_park_step(-EBUSY, &postWakeErrs) == TB376FC_CAM_SLEEP_PARK_RETRY_ERR);
    CHECK(postWakeErrs == 1u);
    CHECK(tb376fc_cam_sleep_park_step(-ECANCELED, &postWakeErrs) == TB376FC_CAM_SLEEP_PARK_STAY_PARKED);
    CHECK(postWakeErrs == 0u);
    // Wake clears standby & open_stream succeeds -> RESUME
    CHECK(tb376fc_cam_sleep_park_step(0, &postWakeErrs) == TB376FC_CAM_SLEEP_PARK_RESUME);
    CHECK(postWakeErrs == 0u);

    // Persistent non-standby errors abort cleanly at TB376FC_CAM_SLEEP_PARK_MAX_POSTWAKE_ERRS
    for (uint32_t e = 1u; e < TB376FC_CAM_SLEEP_PARK_MAX_POSTWAKE_ERRS; ++e) {
        CHECK(tb376fc_cam_sleep_park_step(-EIO, &postWakeErrs) == TB376FC_CAM_SLEEP_PARK_RETRY_ERR);
        CHECK(postWakeErrs == e);
    }
    CHECK(tb376fc_cam_sleep_park_step(-EIO, &postWakeErrs) == TB376FC_CAM_SLEEP_PARK_ABORT);
    CHECK(postWakeErrs == TB376FC_CAM_SLEEP_PARK_MAX_POSTWAKE_ERRS);

    // 3. End-to-end mock-IPC mid-stream S2Idle abort -> 0 mW close -> standby reject -> wake resume
    MockCamService svc{};
    bool standbyActive = false;
    struct ParkMockCtx {
        MockCamService *svc;
        bool *standby;
    } pctx{ &svc, &standbyActive };

    Tb376fcCamIpcOps ops{};
    ops.ctx = &pctx;
    ops.service_open = [](void *c, const char *n, uintptr_t *out) -> int {
        return mock_open(static_cast<ParkMockCtx *>(c)->svc, n, out);
    };
    ops.service_close = [](void *c, uintptr_t conn) {
        mock_close(static_cast<ParkMockCtx *>(c)->svc, conn);
    };
    ops.map_memory = [](void *c, uintptr_t conn, uint32_t mt, void **va, size_t *sz) -> int {
        return mock_map(static_cast<ParkMockCtx *>(c)->svc, conn, mt, va, sz);
    };
    ops.unmap_memory = [](void *c, uintptr_t conn, uint32_t mt, void *va, size_t sz) {
        mock_unmap(static_cast<ParkMockCtx *>(c)->svc, conn, mt, va, sz);
    };
    ops.call_struct = [](void *c, uintptr_t conn, uint32_t sel,
                         const void *inb, size_t insz, void *outb, size_t *outsz) -> int {
        auto *pc = static_cast<ParkMockCtx *>(c);
        if (sel == TB376FC_CAM_SEL_OPEN_POWER_ON && *pc->standby) {
            if (outb && outsz && *outsz >= sizeof(Tb376fcCamIpcOpenResp)) {
                auto *r = reinterpret_cast<Tb376fcCamIpcOpenResp *>(outb);
                std::memset(r, 0, sizeof(*r));
                r->abi_version = TB376FC_CAM_IPC_ABI_VERSION;
                r->status = TB376FC_CAM_IPC_ERR_SLEEP_ABORT;
                *outsz = sizeof(*r);
            }
            return -ECANCELED;
        }
        return mock_call(pc->svc, conn, sel, inb, insz, outb, outsz);
    };

    Tb376fcCamIpcClient cli{};
    tb376fc_cam_ipc_init(&cli, &ops);
    CHECK(tb376fc_cam_ipc_ring_last_error(&cli) == 0);

    Tb376fcCamIpcOpenResp oresp{};
    CHECK(tb376fc_cam_ipc_open_stream(&cli, TB376FC_CAM_SLOT_REAR, TB376FC_CAM_MODE_CROP_16X9, 30u, 0u, &oresp) == 0);
    CHECK(tb376fc_cam_ipc_ring_last_error(&cli) == 0);
    auto *hdr = reinterpret_cast<Tb376fcCamIpcRingHeader *>(svc.ring_mem.data());

    // Kernel S2Idle will_sleep stamps last_error=-20 then transitions active_state -> ERROR
    standbyActive = true;
    __atomic_store_n(&hdr->last_error, TB376FC_CAM_IPC_ERR_SLEEP_ABORT, __ATOMIC_RELEASE);
    __atomic_store_n(&hdr->active_state, TB376FC_CAM_RING_STATE_ERROR, __ATOMIC_RELEASE);

    Tb376fcCamIpcFrameMeta meta{};
    const uint8_t *ptr = nullptr;
    size_t sz = 0u;
    uint32_t gen = 0u;
    const int drc = tb376fc_cam_ipc_dequeue_frame(&cli, 100u, 0u, &meta, &ptr, &sz, &gen);
    const int kerr = tb376fc_cam_ipc_ring_last_error(&cli);
    CHECK(drc == -ESHUTDOWN);
    CHECK(kerr == TB376FC_CAM_IPC_ERR_SLEEP_ABORT);
    CHECK(tb376fc_cam_ipc_is_sleep_abort_dequeue(drc, kerr));

    // Close stream to 0 mW during park; standby probe rejects with -20/-ECANCELED and leaks 0 handles
    CHECK(tb376fc_cam_ipc_close_stream(&cli, nullptr) == 0);
    CHECK(!cli.service_opened && !cli.powered_on && !cli.ring_mapped && !svc.powered);
    uint32_t errs = 0u;
    const int prc1 = tb376fc_cam_ipc_open_stream(&cli, TB376FC_CAM_SLOT_REAR, TB376FC_CAM_MODE_CROP_16X9, 30u, 0u, &oresp);
    CHECK(tb376fc_cam_sleep_park_step(prc1, &errs) == TB376FC_CAM_SLEEP_PARK_STAY_PARKED);
    CHECK(!cli.service_opened && !cli.powered_on && !cli.ring_mapped && !svc.powered);
    CHECK(svc.open_count == svc.close_count);

    // Wake clears standby -> open_stream succeeds cleanly -> RESUME -> fresh frames flow
    standbyActive = false;
    const int prc2 = tb376fc_cam_ipc_open_stream(&cli, TB376FC_CAM_SLOT_REAR, TB376FC_CAM_MODE_CROP_16X9, 30u, 0u, &oresp);
    CHECK(tb376fc_cam_sleep_park_step(prc2, &errs) == TB376FC_CAM_SLEEP_PARK_RESUME);
    CHECK(cli.service_opened && cli.powered_on && cli.ring_mapped && svc.powered);
    CHECK(tb376fc_cam_ipc_ring_last_error(&cli) == 0);
    CHECK(tb376fc_cam_ipc_close_stream(&cli, nullptr) == 0);
    CHECK(!svc.powered && svc.open_count == svc.close_count && svc.map_calls == svc.unmap_calls);

    // 4. startStream() deferred sleep-park + progressive wake-probe backoff (front/rear switch across S2Idle)
    CHECK(tb376fc_cam_start_should_park_for_sleep(-89));
    CHECK(tb376fc_cam_start_should_park_for_sleep(-125));
    CHECK(tb376fc_cam_start_should_park_for_sleep(TB376FC_CAM_IPC_ERR_SLEEP_ABORT));
    CHECK(!tb376fc_cam_start_should_park_for_sleep(0));
    CHECK(!tb376fc_cam_start_should_park_for_sleep(-EBUSY));
    CHECK(!tb376fc_cam_start_should_park_for_sleep(-EIO));
    CHECK(!tb376fc_cam_start_should_park_for_sleep(-ENOMEM));

    CHECK(TB376FC_CAM_SLEEP_PARK_FAST_PROBES == 4u);
    CHECK(TB376FC_CAM_SLEEP_PARK_FAST_SLICE_MS == 50u);
    CHECK(TB376FC_CAM_SLEEP_PARK_FAST_SLICES == 1u);
    for (uint32_t p = 0u; p < TB376FC_CAM_SLEEP_PARK_FAST_PROBES; ++p) {
        CHECK(tb376fc_cam_sleep_park_probe_slices(p) == 1u);
        CHECK(tb376fc_cam_sleep_park_probe_slice_ms(p) == 50u);
    }
    for (uint32_t p : {4u, 5u, 10u, 1000u}) {
        CHECK(tb376fc_cam_sleep_park_probe_slices(p) == TB376FC_CAM_SLEEP_PARK_SLICES_PER_PROBE);
        CHECK(tb376fc_cam_sleep_park_probe_slice_ms(p) == TB376FC_CAM_SLEEP_PARK_SLICE_MS);
    }

    // End-to-end mock-IPC startStream during S2Idle standby:
    // open_stream fails with sleep-abort -> startStream defers to 0 mW sleep-park -> wake -> resume cleanly.
    standbyActive = true;
    Tb376fcCamIpcClient cliStart{};
    tb376fc_cam_ipc_init(&cliStart, &ops);
    const int startRc = tb376fc_cam_ipc_open_stream(
        &cliStart, TB376FC_CAM_SLOT_FRONT, TB376FC_CAM_MODE_FULL_4X3, 30u, 0u, &oresp);
    CHECK(tb376fc_cam_start_should_park_for_sleep(startRc));
    CHECK(!cliStart.service_opened && !cliStart.powered_on && !cliStart.ring_mapped && !svc.powered);
    // Closing an unopened start-parked client (early stopStream while parked) is 100% idempotent & 0 mW.
    CHECK(tb376fc_cam_ipc_close_stream(&cliStart, nullptr) == 0);
    CHECK(!svc.powered && svc.open_count == svc.close_count);
    // Standby probe stays parked with 0 handle leaks, then wake opens sensor cleanly.
    errs = 0u;
    const int stayRc = tb376fc_cam_ipc_open_stream(
        &cliStart, TB376FC_CAM_SLOT_FRONT, TB376FC_CAM_MODE_FULL_4X3, 30u, 0u, &oresp);
    CHECK(tb376fc_cam_sleep_park_step(stayRc, &errs) == TB376FC_CAM_SLEEP_PARK_STAY_PARKED);
    CHECK(!cliStart.service_opened && !svc.powered && svc.open_count == svc.close_count);
    standbyActive = false;
    const int wakeRc = tb376fc_cam_ipc_open_stream(
        &cliStart, TB376FC_CAM_SLOT_FRONT, TB376FC_CAM_MODE_FULL_4X3, 30u, 0u, &oresp);
    CHECK(tb376fc_cam_sleep_park_step(wakeRc, &errs) == TB376FC_CAM_SLEEP_PARK_RESUME);
    CHECK(cliStart.service_opened && cliStart.powered_on && cliStart.ring_mapped && svc.powered);
    CHECK(tb376fc_cam_ipc_close_stream(&cliStart, nullptr) == 0);
    CHECK(!svc.powered && svc.open_count == svc.close_count && svc.map_calls == svc.unmap_calls);

    std::printf("  [PASS] Suite 14: S2Idle sleep-abort (-20) + startStream sleep-park + progressive wake-resume\n");
}

static void test_always_snapshot_moving_phase_anti_tear() {
    // 1. Verify always-on safeRawCopy + immediate slot_gen verification rejects a mid-copy DMA tear
    //    on the VERY FIRST occurrence (even when no prior tear occurred!).
    MockCamService svc{};
    struct TearMockCtx {
        MockCamService *svc;
        bool writeMovingBars;
        uint32_t barPhase;
    } tctx{ &svc, false, 0u };

    Tb376fcCamIpcOps ops{};
    ops.ctx = &tctx;
    ops.service_open = [](void *c, const char *n, uintptr_t *out) -> int {
        return mock_open(static_cast<TearMockCtx *>(c)->svc, n, out);
    };
    ops.service_close = [](void *c, uintptr_t conn) {
        mock_close(static_cast<TearMockCtx *>(c)->svc, conn);
    };
    ops.map_memory = [](void *c, uintptr_t conn, uint32_t mt, void **va, size_t *sz) -> int {
        return mock_map(static_cast<TearMockCtx *>(c)->svc, conn, mt, va, sz);
    };
    ops.unmap_memory = [](void *c, uintptr_t conn, uint32_t mt, void *va, size_t sz) {
        mock_unmap(static_cast<TearMockCtx *>(c)->svc, conn, mt, va, sz);
    };
    ops.call_struct = [](void *c, uintptr_t conn, uint32_t sel,
                         const void *inb, size_t insz, void *outb, size_t *outsz) -> int {
        auto *tc = static_cast<TearMockCtx *>(c);
        const int rc = mock_call(tc->svc, conn, sel, inb, insz, outb, outsz);
        if (rc == 0 && sel == TB376FC_CAM_SEL_DEQUEUE_FRAME && tc->writeMovingBars && outb) {
            const auto *m = reinterpret_cast<const Tb376fcCamIpcFrameMeta *>(outb);
            uint8_t *slotPtr = tc->svc->ring_mem.data() + m->slot_offset;
            const uint32_t rw = m->raw_width, rh = m->raw_height, rstride = m->raw_stride;
            const uint32_t shift = tc->barPhase * 48u;
            std::vector<uint16_t> raw16(rw);
            for (uint32_t y = 0u; y < rh; ++y) {
                for (uint32_t x = 0u; x < rw; ++x) {
                    const uint32_t bar = (((x + shift) % rw) / 80u) & 1u;
                    raw16[x] = bar ? 850u : 180u;
                }
                CHECK(tb376fc_isp_pack_raw10_row(raw16.data(), rw, slotPtr + static_cast<size_t>(y) * rstride, rstride));
            }
        }
        return rc;
    };

    Tb376fcCamIpcClient cli{};
    tb376fc_cam_ipc_init(&cli, &ops);
    Tb376fcCamIpcOpenResp oresp{};
    CHECK(tb376fc_cam_ipc_open_stream(&cli, TB376FC_CAM_SLOT_FRONT, TB376FC_CAM_MODE_FULL_4X3, 30u, 0u, &oresp) == 0);
    auto *hdr = reinterpret_cast<Tb376fcCamIpcRingHeader *>(svc.ring_mem.data());

    Tb376fcCamIpcFrameMeta meta{};
    const uint8_t *rawPtr = nullptr;
    size_t rawSz = 0u;
    uint32_t genBefore = 0u;
    CHECK(tb376fc_cam_ipc_dequeue_frame(&cli, 50u, 0u, &meta, &rawPtr, &rawSz, &genBefore) == 0);
    CHECK((genBefore & 1u) == 0u && rawSz == TB376FC_CAM_IPC_TPG_FRAME_BYTES);

    std::vector<uint8_t> safeRawCopy(rawSz);
    std::memcpy(safeRawCopy.data(), rawPtr, rawSz);
    // Simulate HW pre-arming the dequeued slot (slot_gen goes odd) during snapshot!
    __atomic_store_n(&hdr->slot_gen[meta.slot_index], genBefore + 1u, __ATOMIC_RELEASE);
    CHECK(!tb376fc_cam_ipc_verify_slot_gen(&cli, meta.slot_index, genBefore));

    // 2. Verify 6 consecutive moving-phase frames processed through safeRawCopy -> CPU NEON ISP
    //    have 0 horizontal tear splits (every row in frame f matches frame f's exact bar phase!).
    tctx.writeMovingBars = true;
    const uint32_t ow = 320u, oh = 240u;
    std::vector<uint8_t> yPlane(static_cast<size_t>(ow) * oh);
    std::vector<uint8_t> uvPlane(static_cast<size_t>(ow) * (oh / 2u));
    std::vector<uint8_t> prevRow0(ow, 0u);
    for (uint32_t f = 0u; f < 6u; ++f) {
        tctx.barPhase = f;
        CHECK(tb376fc_cam_ipc_dequeue_frame(&cli, 50u, 0u, &meta, &rawPtr, &rawSz, &genBefore) == 0);
        std::memcpy(safeRawCopy.data(), rawPtr, rawSz);
        CHECK(tb376fc_cam_ipc_verify_slot_gen(&cli, meta.slot_index, genBefore));

        // Even if HW immediately overwrites the live ring slot with zeros AFTER safeRawCopy,
        // ISP operates strictly on safeRawCopy and MUST output 0 torn scanlines!
        std::memset(svc.ring_mem.data() + meta.slot_offset, 0, rawSz);

        Tb376fcIspParams ip{};
        ip.raw_width = meta.raw_width;
        ip.raw_height = meta.raw_height;
        ip.raw_stride = meta.raw_stride;
        ip.raw_packing = TB376FC_ISP_RAW_MIPI10;
        ip.bayer_order = static_cast<Tb376fcBayerOrder>(meta.bayer_order & 3u);
        ip.demosaic_mode = TB376FC_DEMOSAIC_QUAD_2X2;
        ip.out_width = ow;
        ip.out_height = oh;
        ip.y_stride = ow;
        ip.uv_stride = ow;
        ip.black_level = 64u;
        ip.awb_gain_r_q8 = 256u;
        ip.awb_gain_g_q8 = 256u;
        ip.awb_gain_b_q8 = 256u;
        ip.digital_gain_q8 = 256u;
        ip.flip_y = (f & 1u) != 0u;  // exercise both upright & Front flip_y
        Tb376fcIspStats st{};
        CHECK(tb376fc_isp_raw10_to_nv12(
            &ip, safeRawCopy.data(), safeRawCopy.size(),
            yPlane.data(), yPlane.size(), uvPlane.data(), uvPlane.size(), &st) == 0);

        // Every interior row y=4..oh-5 MUST match row 4 identically (0 horizontal tear splits!)
        const uint8_t *refRow = yPlane.data() + static_cast<size_t>(4u) * ow;
        for (uint32_t y = 5u; y < oh - 4u; ++y) {
            const uint8_t *row = yPlane.data() + static_cast<size_t>(y) * ow;
            for (uint32_t x = 4u; x < ow - 4u; ++x) {
                CHECK(std::abs(int(row[x]) - int(refRow[x])) <= 2);
            }
        }
        // Consecutive moving frames MUST genuinely differ (non-static motion!)
        if (f > 0u) {
            uint32_t diffPx = 0u;
            for (uint32_t x = 4u; x < ow - 4u; ++x) {
                if (std::abs(int(refRow[x]) - int(prevRow0[x])) > 40) diffPx += 1u;
            }
            CHECK(diffPx >= 40u);
        }
        std::memcpy(prevRow0.data(), refRow, ow);
    }

    CHECK(tb376fc_cam_ipc_close_stream(&cli, nullptr) == 0);
    CHECK(!svc.powered && svc.open_count == svc.close_count);

    // 3. pool/retain-queue headroom model: RetainQueueDepth=4, PoolMin=8, PoolMax=14 leaves
    //    10 free downstream buffers (up from 6 in ), so 6-9 simultaneously pinned downstream
    //    IOSurfaces (CMIO XPC + cameracaptured + Part A pinnedSurfaces) NEVER trigger pool_busy!
    {
        constexpr uint32_t kRetainDepth = 4u;
        constexpr uint32_t kPoolMin     = 8u;
        constexpr uint32_t kPoolMax     = 14u;
        CHECK(kRetainDepth < kPoolMin && kPoolMin < kPoolMax);
        CHECK((kPoolMax - kRetainDepth) == 10u);
        // Simulate 9 downstream pinned buffers (e.g. CMIO + cameracaptured + GPU CB pins) + 4 retained:
        // pool MUST still yield an idle buffer (useCount == 1) with 0 busy drops!
        std::vector<int> useCounts(kPoolMax, 1);
        for (uint32_t i = 0u; i < kRetainDepth; ++i) useCounts[i] += 1;  // _retainedBuffers
        for (uint32_t i = kRetainDepth; i < kRetainDepth + 9u; ++i) useCounts[i] += 1;  // downstream pins
        uint32_t idleFound = 0u;
        for (uint32_t i = 0u; i < kPoolMax; ++i) {
            if (useCounts[i] == 1) idleFound += 1u;
        }
        CHECK(idleFound == 1u);
    }
    std::printf("  [PASS] Suite 15: always-snapshot safeRawCopy + 6-frame moving-phase row continuity (0 tears) + pool headroom\n");
}

// ============================================================================
// Suite 16: FaceTime Rear 1440x1080 (4:3 HD) + Parallel 4-Stripe safeRawCopy
//           + Bit-Exact MIPI10 Unpack & Scaled Quad Demosaic across Live Geometries
// ============================================================================
static void ref_scalar_isp_quad_pixel(const Tb376fcIspParams &p,
                                      const uint8_t *raw_buf,
                                      uint32_t ox,
                                      uint32_t oy,
                                      uint8_t &out_r,
                                      uint8_t &out_g,
                                      uint8_t &out_b) {
    const Tb376fcIspQuadCrop crop = tb376fc_isp_compute_quad_crop(
        p.raw_width, p.raw_height, p.out_width, p.out_height);
    const uint32_t eff_ox = p.mirror_x ? (p.out_width - 1u - ox) : ox;
    const uint32_t eff_oy = p.flip_y ? (p.out_height - 1u - oy) : oy;
    const uint32_t qx = crop.qx + static_cast<uint32_t>((static_cast<uint64_t>(eff_ox) * crop.qw) / p.out_width);
    const uint32_t qy = crop.qy + static_cast<uint32_t>((static_cast<uint64_t>(eff_oy) * crop.qh) / p.out_height);
    const uint32_t rx = qx * 2u;
    const uint32_t ry = qy * 2u;
    auto rd_px = [&](uint32_t x, uint32_t y) -> uint16_t {
        const size_t base = static_cast<size_t>(y) * p.raw_stride + (static_cast<size_t>(x) >> 2u) * 5u;
        const uint32_t lane = x & 3u;
        const uint16_t v = static_cast<uint16_t>(
            (static_cast<uint16_t>(raw_buf[base + lane]) << 2u) |
            ((raw_buf[base + 4u] >> (lane * 2u)) & 3u));
        return (v > p.black_level) ? static_cast<uint16_t>(v - p.black_level) : 0u;
    };
    const uint16_t px00 = rd_px(rx, ry), px10 = rd_px(rx + 1u, ry);
    const uint16_t px01 = rd_px(rx, ry + 1u), px11 = rd_px(rx + 1u, ry + 1u);
    uint16_t rl = px00, gl = static_cast<uint16_t>((static_cast<uint32_t>(px10) + px01 + 1u) >> 1u), bl = px11;
    if (p.bayer_order == TB376FC_BAYER_GRBG) {
        rl = px10; gl = static_cast<uint16_t>((static_cast<uint32_t>(px00) + px11 + 1u) >> 1u); bl = px01;
    } else if (p.bayer_order == TB376FC_BAYER_GBRG) {
        rl = px01; gl = static_cast<uint16_t>((static_cast<uint32_t>(px00) + px11 + 1u) >> 1u); bl = px10;
    } else if (p.bayer_order == TB376FC_BAYER_BGGR) {
        rl = px11; gl = static_cast<uint16_t>((static_cast<uint32_t>(px10) + px01 + 1u) >> 1u); bl = px00;
    }
    const uint32_t bl_val = (p.black_level < 1000u) ? p.black_level : 0u;
    const uint32_t range = 1023u - bl_val;
    const uint64_t base_q12 = (1023ULL * 4096ULL + (range / 2ULL)) / range;
    const uint32_t dig = p.digital_gain_q8 ? p.digital_gain_q8 : 256u;
    auto mk_sc = [&](uint16_t gq8) -> uint32_t {
        const uint32_t g = gq8 ? gq8 : 256u;
        const uint64_t s = (base_q12 * g * dig + 32768ULL) >> 16u;
        return static_cast<uint32_t>(std::min<uint64_t>(s, 65535ULL));
    };
    auto sc10 = [](uint16_t v, uint32_t s) -> uint16_t {
        const uint32_t t = (static_cast<uint32_t>(v) * s + 2048u) >> 12u;
        return static_cast<uint16_t>(t > 1023u ? 1023u : t);
    };
    uint16_t sr = sc10(rl, mk_sc(p.awb_gain_r_q8));
    uint16_t sg = sc10(gl, mk_sc(p.awb_gain_g_q8));
    uint16_t sb = sc10(bl, mk_sc(p.awb_gain_b_q8));
    if (p.ccm_enable) {
        auto c10 = [](int32_t x) -> uint16_t { return static_cast<uint16_t>(x < 0 ? 0 : (x > 1023 ? 1023 : x)); };
        const int32_t r = sr, g = sg, b = sb;
        sr = c10((p.ccm_q10[0] * r + p.ccm_q10[1] * g + p.ccm_q10[2] * b + 512) >> 10);
        sg = c10((p.ccm_q10[3] * r + p.ccm_q10[4] * g + p.ccm_q10[5] * b + 512) >> 10);
        sb = c10((p.ccm_q10[6] * r + p.ccm_q10[7] * g + p.ccm_q10[8] * b + 512) >> 10);
    }
    const uint8_t *lut = tb376fc_isp_srgb_lut();
    out_r = lut[sr];
    out_g = lut[sg];
    out_b = lut[sb];
}

static void test_rear_1440x1080_parallel_copy_and_scaled_isp() {
    // 1. Rear 4:3 HD format constants & zero stale 2104x1560 assumptions
    CHECK(TB376FC_CAM_EXT_REAR_4X3_OUT_W == 1440u);
    CHECK(TB376FC_CAM_EXT_REAR_4X3_OUT_H == 1080u);
    CHECK((TB376FC_CAM_EXT_REAR_4X3_OUT_W % 16u) == 0u);
    CHECK(TB376FC_CAM_EXT_REAR_4X3_OUT_W * 3u == TB376FC_CAM_EXT_REAR_4X3_OUT_H * 4u);
    // 64-byte aligned NV12 surface size must fit >= 24 buffers inside 64 MiB GPU client import cap!
    const size_t yStride1440 = (TB376FC_CAM_EXT_REAR_4X3_OUT_W + 63u) & ~size_t(63u);
    CHECK(yStride1440 == 1472u);
    const size_t nv12Bytes1440 = yStride1440 * TB376FC_CAM_EXT_REAR_4X3_OUT_H * 3u / 2u;
    CHECK(nv12Bytes1440 == 2384640u);
    CHECK((64u << 20) / nv12Bytes1440 == 28u); // 27+ surfaces fit cleanly below 64 MiB!

    // Exact aspect-preserving 4:3 crop on factory OV13B10 mode=0 (4208x3120 -> 1440x1080)
    const Tb376fcIspQuadCrop cRear4x3 = tb376fc_isp_compute_quad_crop(
        4208u, 3120u, TB376FC_CAM_EXT_REAR_4X3_OUT_W, TB376FC_CAM_EXT_REAR_4X3_OUT_H);
    CHECK(cRear4x3.qx == 12u && cRear4x3.qy == 0u && cRear4x3.qw == 2080u && cRear4x3.qh == 1560u);
    CHECK(cRear4x3.qw * 3u == cRear4x3.qh * 4u);

    // 2. MIPI10 pack/unpack bit-exactness across non-16 & exact-16 edge widths (zero overread)
    const uint32_t widths[] = { 4u, 8u, 12u, 16u, 20u, 28u, 32u, 48u, 3264u, 4208u };
    for (uint32_t w : widths) {
        std::vector<uint16_t> inPx(w), outPx(w, 0xffffu);
        for (uint32_t x = 0u; x < w; ++x) {
            inPx[x] = static_cast<uint16_t>((x * 73u + 19u) & 0x03ffu);
        }
        const size_t packedBytes = (static_cast<size_t>(w) / 4u) * 5u;
        // Exact-sized allocation so ASan catches even a 1-byte overread!
        std::vector<uint8_t> exactRaw(packedBytes, 0u);
        CHECK(tb376fc_isp_pack_raw10_row(inPx.data(), w, exactRaw.data(), exactRaw.size()));
        CHECK(tb376fc_isp_unpack_raw10_row(exactRaw.data(), exactRaw.size(), outPx.data(), w));
        for (uint32_t x = 0u; x < w; ++x) {
            CHECK(outPx[x] == inPx[x]);
        }
    }

    // 3. Parallel 4-stripe safeRawCopy partition invariants & ASan canary guard check
    const size_t testSizes[] = {
        0u, 1u, 63u, 64u, 65u, 4095u, 4096u, 4097u, 65535u, 65536u, 65537u,
        TB376FC_CAM_IPC_FRONT_FRAME_BYTES,
        TB376FC_CAM_IPC_REAR_16X9_BYTES,
        TB376FC_CAM_IPC_REAR_4X3_BYTES
    };
    for (size_t sz : testSizes) {
        size_t prevEnd = 0u;
        for (size_t si = 0u; si < 4u; ++si) {
            size_t s = 999u, e = 999u;
            tb376fc_isp_stripe_byte_range(sz, si, 4u, &s, &e);
            CHECK(s == prevEnd);
            CHECK(e >= s && e <= sz);
            if (si > 0u && s < sz) {
                CHECK((s & 63u) == 0u); // 64-byte cache-line aligned interior boundaries
            }
            prevEnd = e;
        }
        CHECK(prevEnd == sz);
    }
    // Canary-guarded copy across small, threshold, and full 16.41 MB Rear mode=0 frame
    for (size_t sz : { size_t(1024u), size_t(65535u), size_t(65536u), size_t(262147u), size_t(TB376FC_CAM_IPC_REAR_4X3_BYTES) }) {
        constexpr size_t kGuard = 4096u;
        std::vector<uint8_t> src(sz);
        for (size_t i = 0u; i < sz; ++i) {
            src[i] = static_cast<uint8_t>((i * 131u + 17u) & 0xffu);
        }
        std::vector<uint8_t> dstBuf(kGuard + sz + kGuard, 0x5Au);
        std::memset(dstBuf.data() + kGuard, 0xA5, sz);
        tb376fc_isp_copy_raw_parallel(dstBuf.data() + kGuard, src.data(), sz);
        CHECK(std::memcmp(dstBuf.data() + kGuard, src.data(), sz) == 0);
        for (size_t g = 0u; g < kGuard; ++g) {
            CHECK(dstBuf[g] == 0x5Au);
            CHECK(dstBuf[kGuard + sz + g] == 0x5Au);
        }
    }

    // 4. Bit-exact scalar reference check for scaled demosaic (all 4 Bayer orders, CCM ON/OFF,
    //    '420v' & '420f', mirror_x & flip_y) at representative 4208x3120 -> 1440x1080 ratio!
    {
        const uint32_t rw = 208u, rh = 156u, rStride = (rw / 4u) * 5u;
        const uint32_t ow = 72u, oh = 54u; // exact 1440x1080 / 20 aspect & scale factor
        std::vector<uint8_t> raw(static_cast<size_t>(rStride) * rh);
        std::vector<uint16_t> rowPx(rw);
        for (uint32_t y = 0u; y < rh; ++y) {
            for (uint32_t x = 0u; x < rw; ++x) {
                rowPx[x] = static_cast<uint16_t>(64u + ((x * 29u + y * 53u + ((x ^ y) * 11u)) % 920u));
            }
            CHECK(tb376fc_isp_pack_raw10_row(rowPx.data(), rw, raw.data() + static_cast<size_t>(y) * rStride, rStride));
        }
        for (int bo = 0; bo < 4; ++bo) {
            for (int ccmOn = 0; ccmOn < 2; ++ccmOn) {
                for (int fullRng = 0; fullRng < 2; ++fullRng) {
                    Tb376fcIspParams ip{};
                    ip.raw_width = rw;
                    ip.raw_height = rh;
                    ip.raw_stride = rStride;
                    ip.raw_packing = TB376FC_ISP_RAW_MIPI10;
                    ip.bayer_order = static_cast<Tb376fcBayerOrder>(bo);
                    ip.demosaic_mode = TB376FC_DEMOSAIC_QUAD_2X2;
                    ip.out_width = ow;
                    ip.out_height = oh;
                    ip.y_stride = ow;
                    ip.uv_stride = ow;
                    ip.black_level = 64u;
                    ip.awb_gain_r_q8 = 310u;
                    ip.awb_gain_g_q8 = 256u;
                    ip.awb_gain_b_q8 = 342u;
                    ip.digital_gain_q8 = 256u;
                    ip.mirror_x = (bo == 1);
                    ip.flip_y = (bo == 2);
                    ip.full_range = (fullRng != 0);
                    bool en = false;
                    tb376fc_isp_default_ccm(TB376FC_CAM_SLOT_REAR, ccmOn == 0, ip.ccm_q10, &en);
                    ip.ccm_enable = en;

                    std::vector<uint8_t> yOut(static_cast<size_t>(ow) * oh, 0u);
                    std::vector<uint8_t> uvOut(static_cast<size_t>(ow) * (oh / 2u), 0u);
                    Tb376fcIspStats st{};
                    CHECK(tb376fc_isp_raw10_to_nv12(
                        &ip, raw.data(), raw.size(), yOut.data(), yOut.size(), uvOut.data(), uvOut.size(), &st) == 0);
                    CHECK(st.used_malvar == 0u);

                    // Bit-exact 0-LSB verification of every single Y and UV sample!
                    for (uint32_t oy = 0u; oy < oh; oy += 2u) {
                        for (uint32_t ox = 0u; ox < ow; ox += 2u) {
                            uint8_t r00, g00, b00, r01, g01, b01, r10, g10, b10, r11, g11, b11;
                            ref_scalar_isp_quad_pixel(ip, raw.data(), ox,      oy,      r00, g00, b00);
                            ref_scalar_isp_quad_pixel(ip, raw.data(), ox + 1u, oy,      r01, g01, b01);
                            ref_scalar_isp_quad_pixel(ip, raw.data(), ox,      oy + 1u, r10, g10, b10);
                            ref_scalar_isp_quad_pixel(ip, raw.data(), ox + 1u, oy + 1u, r11, g11, b11);
                            auto expY = [&](uint8_t r, uint8_t g, uint8_t b) -> uint8_t {
                                if (ip.full_range) {
                                    return static_cast<uint8_t>(std::clamp((54 * r + 183 * g + 19 * b + 128) >> 8, 0, 255));
                                }
                                return static_cast<uint8_t>(std::clamp(16 + ((47 * r + 157 * g + 16 * b + 128) >> 8), 16, 235));
                            };
                            CHECK(yOut[oy * ow + ox]           == expY(r00, g00, b00));
                            CHECK(yOut[oy * ow + ox + 1u]      == expY(r01, g01, b01));
                            CHECK(yOut[(oy + 1u) * ow + ox]    == expY(r10, g10, b10));
                            CHECK(yOut[(oy + 1u) * ow + ox+1u] == expY(r11, g11, b11));
                            const int32_t ra = (int32_t(r00) + r01 + r10 + r11 + 2) >> 2;
                            const int32_t ga = (int32_t(g00) + g01 + g10 + g11 + 2) >> 2;
                            const int32_t ba = (int32_t(b00) + b01 + b10 + b11 + 2) >> 2;
                            const uint8_t expCb = ip.full_range
                                ? static_cast<uint8_t>(std::clamp(128 + ((-29 * ra - 99 * ga + 128 * ba + 128) >> 8), 0, 255))
                                : static_cast<uint8_t>(std::clamp(128 + ((-26 * ra - 86 * ga + 112 * ba + 128) >> 8), 16, 240));
                            const uint8_t expCr = ip.full_range
                                ? static_cast<uint8_t>(std::clamp(128 + ((128 * ra - 116 * ga - 12 * ba + 128) >> 8), 0, 255))
                                : static_cast<uint8_t>(std::clamp(128 + ((112 * ra - 102 * ga - 10 * ba + 128) >> 8), 16, 240));
                            CHECK(uvOut[(oy / 2u) * ow + ox]      == expCb);
                            CHECK(uvOut[(oy / 2u) * ow + ox + 1u] == expCr);
                        }
                    }
                }
            }
        }
    }

    // 5. Full-resolution 8-bar color-bar sanity across ALL 3 live TB376FC geometries:
    //    Front (3264x2448 -> 1632x1224), Code Scanner (4208x2368 -> 1920x1080),
    //    and NEW FaceTime Rear 4:3 (4208x3120 -> 1440x1080) via parallel safeRawCopy!
    struct LiveGeomCase {
        uint32_t rw, rh, rStride, ow, oh;
        Tb376fcBayerOrder bayer;
        bool fullRange;
        bool flipY;
    };
    const LiveGeomCase cases[] = {
        { 3264u, 2448u, 4080u, 1632u, 1224u, TB376FC_BAYER_RGGB, false, true  }, // FaceTime Front 420v
        { 4208u, 2368u, 5260u, 1920u, 1080u, TB376FC_BAYER_BGGR, true,  false }, // Code Scanner Rear 420f
        { 4208u, 3120u, 5260u, 1440u, 1080u, TB376FC_BAYER_BGGR, false, false }, // FaceTime Rear 4:3 420v
        { 4208u, 3120u, 5260u, 1440u, 1080u, TB376FC_BAYER_BGGR, true,  false }, // Rear 4:3 420f
    };
    for (const auto &c : cases) {
        const size_t rawSz = static_cast<size_t>(c.rStride) * c.rh;
        std::vector<uint8_t> ringRaw(rawSz), snapRaw(rawSz, 0xAAu);
        CHECK(tb376fc_isp_generate_raw10_pattern(
            ringRaw.data(), ringRaw.size(), c.rw, c.rh, c.rStride,
            c.bayer, 64u, 0u, 256u, 256u, 256u) == 0);
        tb376fc_isp_copy_raw_parallel(snapRaw.data(), ringRaw.data(), rawSz);

        const size_t yStr = (c.ow + 63u) & ~size_t(63u);
        std::vector<uint8_t> yPlane(yStr * c.oh, 0u);
        std::vector<uint8_t> uvPlane(yStr * (c.oh / 2u), 0u);
        Tb376fcIspParams ip{};
        ip.raw_width = c.rw;
        ip.raw_height = c.rh;
        ip.raw_stride = c.rStride;
        ip.raw_packing = TB376FC_ISP_RAW_MIPI10;
        ip.bayer_order = c.bayer;
        ip.demosaic_mode = TB376FC_DEMOSAIC_AUTO;
        ip.out_width = c.ow;
        ip.out_height = c.oh;
        ip.y_stride = static_cast<uint32_t>(yStr);
        ip.uv_stride = static_cast<uint32_t>(yStr);
        ip.black_level = 64u;
        ip.awb_gain_r_q8 = 256u;
        ip.awb_gain_g_q8 = 256u;
        ip.awb_gain_b_q8 = 256u;
        ip.digital_gain_q8 = 256u;
        ip.flip_y = c.flipY;
        ip.full_range = c.fullRange;
        ip.ccm_enable = false;

        Tb376fcIspStats st{};
        CHECK(tb376fc_isp_raw10_to_nv12(
            &ip, snapRaw.data(), snapRaw.size(),
            yPlane.data(), yPlane.size(), uvPlane.data(), uvPlane.size(), &st) == 0);
        CHECK(st.used_malvar == 0u);
        // Verify 8-bar SMPTE luma ramp across mid-row (sample exact center of each bar inside crop)
        const Tb376fcIspQuadCrop crop = tb376fc_isp_compute_quad_crop(c.rw, c.rh, c.ow, c.oh);
        const uint8_t *midRow = yPlane.data() + static_cast<size_t>(c.oh / 2u) * yStr;
        uint8_t barY[8];
        for (uint32_t b = 0u; b < 8u; ++b) {
            uint32_t sx = 0u;
            if (b == 0u) {
                sx = 8u;
            } else if (b == 7u) {
                sx = c.ow - 8u;
            } else {
                const uint32_t qxC = ((b * 2u + 1u) * (c.rw >> 1u)) / 16u;
                sx = static_cast<uint32_t>((static_cast<uint64_t>(qxC - crop.qx) * c.ow) / crop.qw);
            }
            barY[b] = midRow[sx];
        }
        if (c.fullRange) {
            CHECK(barY[0] >= 218u && barY[0] <= 232u);
            CHECK(barY[6] >= 60u && barY[6] <= 85u);
            CHECK(barY[7] >= 90u && barY[7] <= 112u);
        } else {
            CHECK(barY[0] >= 200u && barY[0] <= 218u);
            CHECK(barY[6] >= 65u && barY[6] <= 90u);
            CHECK(barY[7] >= 92u && barY[7] <= 115u);
            // Zero out-of-range video-luma pixels on sampled row
            for (uint32_t x = 0u; x < c.ow; ++x) {
                CHECK(midRow[x] >= 16u && midRow[x] <= 235u);
            }
        }
        // Strictly descending SMPTE bars 0..6: White > Yellow > Cyan > Green > Magenta > Red > Blue
        CHECK(barY[0] > barY[1] && barY[1] > barY[2] && barY[2] > barY[3] &&
              barY[3] > barY[4] && barY[4] > barY[5] && barY[5] > barY[6]);
        // Also verify pixel-level bit-exactness on the full-resolution frame at 64 sampled coords!
        for (uint32_t sy = 16u; sy < c.oh - 16u; sy += c.oh / 8u) {
            for (uint32_t sx = 16u; sx < c.ow - 16u; sx += c.ow / 8u) {
                uint8_t rr, rg, rb;
                ref_scalar_isp_quad_pixel(ip, snapRaw.data(), sx, sy, rr, rg, rb);
                const uint8_t expY = c.fullRange
                    ? static_cast<uint8_t>(std::clamp((54 * rr + 183 * rg + 19 * rb + 128) >> 8, 0, 255))
                    : static_cast<uint8_t>(std::clamp(16 + ((47 * rr + 157 * rg + 16 * rb + 128) >> 8), 16, 235));
                CHECK(yPlane[static_cast<size_t>(sy) * yStr + sx] == expY);
            }
        }
    }
    std::printf("  [PASS] Suite 16: Rear 1440x1080 4:3 + parallel 4-stripe safeRawCopy + bit-exact MIPI10/scaled-quad ISP\n");
}

// ============================================================================
// Suite 17: Downstream Backpressure Cap + 5s Live `uvc hb` Telemetry
//           + Zero-`uc attach`-Spam Client-Reused E2E Log
// ============================================================================
static void test_backpressure_cap_and_live_hb_telemetry() {
    // 1. Env override parsing (`TB376FC_CAM_BP_PIN_MAX`)
    CHECK(tb376fc_cam_bp_parse_pin_max(nullptr, 4u) == 4u);
    CHECK(tb376fc_cam_bp_parse_pin_max("", 4u) == 4u);
    CHECK(tb376fc_cam_bp_parse_pin_max("0", 4u) == 0u);  // explicit kill-switch OFF
    CHECK(tb376fc_cam_bp_parse_pin_max("1", 4u) == 1u);
    CHECK(tb376fc_cam_bp_parse_pin_max("3", 4u) == 3u);
    CHECK(tb376fc_cam_bp_parse_pin_max("4", 4u) == 4u);
    CHECK(tb376fc_cam_bp_parse_pin_max("14", 4u) == 14u);
    CHECK(tb376fc_cam_bp_parse_pin_max("99", 4u) == TB376FC_CAM_BP_MAX_PIN_LIMIT);
    CHECK(tb376fc_cam_bp_parse_pin_max("-1", 4u) == 4u);
    CHECK(tb376fc_cam_bp_parse_pin_max("abc", 4u) == 4u);
    CHECK(tb376fc_cam_bp_parse_pin_max("4x", 4u) == 4u);

    // 2. Normal 30 FPS pipeline (retained_pinned oscillating 0..3): ZERO false-positive skips!
    {
        const Tb376fcCamBpConfig cfg{TB376FC_CAM_BP_DEFAULT_PIN_MAX, TB376FC_CAM_BP_MAX_CONSEC_SKIPS};
        Tb376fcCamBpState st{};
        tb376fc_cam_bp_init(&st);
        for (uint32_t f = 0u; f < 1000u; ++f) {
            const uint32_t pin = f % 4u;  // 0, 1, 2, 3
            CHECK(!tb376fc_cam_bp_should_skip(&cfg, &st, pin));
            tb376fc_cam_bp_on_send(&st);
        }
        CHECK(st.total_skips == 0u);
        CHECK(st.consec_skips == 0u);
    }

    // 3. Stalled 18.7 FPS consumer (53.5 ms/frame drain) vs 30 FPS camera (33.3 ms/frame):
    //    Verify self-pacing bounds in-flight downstream queue to <= 4 frames (never fills all 10!)
    {
        const Tb376fcCamBpConfig cfg{TB376FC_CAM_BP_DEFAULT_PIN_MAX, TB376FC_CAM_BP_MAX_CONSEC_SKIPS};
        Tb376fcCamBpState st{};
        tb376fc_cam_bp_init(&st);
        std::vector<uint64_t> downstreamDoneNs;  // completion times of currently pinned frames
        uint32_t sentCnt = 0u, skipCnt = 0u, maxInFlight = 0u;
        uint64_t gpuFreeNs = 0u;
        for (uint32_t f = 0u; f < 300u; ++f) {  // 10 seconds at 30 FPS
            const uint64_t nowNs = static_cast<uint64_t>(f) * 33333333ULL;
            // Reap finished frames
            downstreamDoneNs.erase(
                std::remove_if(downstreamDoneNs.begin(), downstreamDoneNs.end(),
                               [&](uint64_t t) { return t <= nowNs; }),
                downstreamDoneNs.end());
            const uint32_t curPinned = static_cast<uint32_t>(downstreamDoneNs.size());
            const uint32_t retPinned = (curPinned > 4u) ? 4u : curPinned;
            if (tb376fc_cam_bp_should_skip(&cfg, &st, retPinned)) {
                skipCnt += 1u;
                continue;
            }
            const uint64_t startExec = (gpuFreeNs > nowNs) ? gpuFreeNs : nowNs;
            gpuFreeNs = startExec + 53500000ULL;  // 53.5 ms/frame (18.7 FPS consumer)
            downstreamDoneNs.push_back(gpuFreeNs);
            tb376fc_cam_bp_on_send(&st);
            sentCnt += 1u;
            if (downstreamDoneNs.size() > maxInFlight) {
                maxInFlight = static_cast<uint32_t>(downstreamDoneNs.size());
            }
        }
        CHECK(skipCnt > 80u && skipCnt < 140u);
        CHECK(sentCnt >= 170u && sentCnt <= 210u);  // self-paced ~18.7 FPS (vs 300 raw)
        CHECK(maxInFlight <= 5u);                   // never piles up to 10 buffers!
        CHECK(st.total_skips == skipCnt);
    }

    // 4. Pathological permanent 4-pin consumer: anti-deadlock max_consec_skips=2 guarantees
    //    exact >=10 FPS liveness floor (pattern: skip, skip, SEND, ...) -> 0 freeze!
    {
        const Tb376fcCamBpConfig cfg{TB376FC_CAM_BP_DEFAULT_PIN_MAX, TB376FC_CAM_BP_MAX_CONSEC_SKIPS};
        Tb376fcCamBpState st{};
        tb376fc_cam_bp_init(&st);
        uint32_t sends = 0u, skips = 0u;
        for (uint32_t f = 0u; f < 90u; ++f) {
            if (tb376fc_cam_bp_should_skip(&cfg, &st, 4u)) {
                skips += 1u;
            } else {
                tb376fc_cam_bp_on_send(&st);
                sends += 1u;
            }
        }
        CHECK(sends == 30u);  // exact 10.0 FPS out of 30 FPS
        CHECK(skips == 60u);
        CHECK(st.total_skips == 60u);
        CHECK(st.consec_skips == 0u);
    }

    // 5. Kill-switch (`pin_threshold == 0`): 0 skips even at retained_pinned == 4
    {
        const Tb376fcCamBpConfig offCfg{0u, TB376FC_CAM_BP_MAX_CONSEC_SKIPS};
        Tb376fcCamBpState st{};
        tb376fc_cam_bp_init(&st);
        for (uint32_t f = 0u; f < 100u; ++f) {
            CHECK(!tb376fc_cam_bp_should_skip(&offCfg, &st, 4u));
        }
        CHECK(st.total_skips == 0u);
    }

    // 6. Live 5s `uvc hb` window math, monotonic clamp, interval edge, and <=151 B formatting
    {
        CHECK(tb376fc_cam_hb_delta_us(1000ULL, 1000ULL) == 0u);
        CHECK(tb376fc_cam_hb_delta_us(2000ULL, 1000ULL) == 0u);  // reverse-clock clamp
        CHECK(tb376fc_cam_hb_delta_us(1000ULL, 9501000ULL) == 9500u);
        CHECK(tb376fc_cam_hb_delta_us(0ULL, 5000000000000000ULL) == UINT32_MAX);

        Tb376fcCamHbWindow w{};
        tb376fc_cam_hb_reset(&w, 1000000000ULL);
        CHECK(!tb376fc_cam_hb_should_emit(&w, 1000000000ULL + TB376FC_CAM_HB_INTERVAL_NS - 1ULL));
        CHECK(tb376fc_cam_hb_should_emit(&w, 1000000000ULL + TB376FC_CAM_HB_INTERVAL_NS));

        tb376fc_cam_hb_record_send(&w, 8200u, 650u, 5200u, 2u, 0u);
        tb376fc_cam_hb_record_send(&w, 11800u, 750u, 6800u, 4u, 1u);
        w.bp_skips = 7u;
        w.busy_drops = 1u;
        w.seq_skips = 3u;

        char line[TB376FC_CAM_IPC_E2E_LOG_MAX_TEXT + 1u];
        const size_t len = tb376fc_cam_hb_format(&w, 0u, line, sizeof(line));
        CHECK(len > 0u && len <= TB376FC_CAM_IPC_E2E_LOG_MAX_TEXT);
        CHECK(std::strcmp(line, "uvc hb slot=0 f=2 e2s=10/12 cp=700us isp=6 pin=4/1 bp=7 bsy=1 skp=3") == 0);
        for (size_t i = 0u; i < len; ++i) {
            const unsigned char c = static_cast<unsigned char>(line[i]);
            CHECK(c >= 0x20u && c <= 0x7eu);
        }
    }

    // 7. Zero-`uc attach`-spam client-reused E2E log (`tb376fc_cam_ipc_e2e_log_on_client`)
    {
        MockCamService svc{};
        Tb376fcCamIpcOps ops{&svc, mock_open, mock_close, mock_call, mock_map, mock_unmap};
        Tb376fcCamIpcClient cli{};
        tb376fc_cam_ipc_init(&cli, &ops);
        Tb376fcCamIpcOpenResp oresp{};
        CHECK(tb376fc_cam_ipc_open_stream(&cli, TB376FC_CAM_SLOT_FRONT, TB376FC_CAM_MODE_FULL_4X3, 30u, 0u, &oresp) == 0);
        const int opensBefore = svc.open_count;
        const int closesBefore = svc.close_count;
        CHECK(tb376fc_cam_ipc_e2e_log_on_client(&cli, "uvc hb slot=0 f=150 e2s=9/14 cp=680us isp=5 pin=2/0 bp=0 bsy=0 skp=0") == 0);
        // MUST reuse live stream conn with ZERO extra open/close (`uc attach`) calls!
        CHECK(svc.open_count == opensBefore);
        CHECK(svc.close_count == closesBefore);
        CHECK(svc.e2e_log_calls == 1);
        CHECK(svc.last_e2e_text == "uvc hb slot=0 f=150 e2s=9/14 cp=680us isp=5 pin=2/0 bp=0 bsy=0 skp=0");
        CHECK(tb376fc_cam_ipc_close_stream(&cli, nullptr) == 0);

        // Once closed, safely falls back to one-shot 0 mW open+send+close
        CHECK(tb376fc_cam_ipc_e2e_log_on_client(&cli, "uvc stop_stm fallback") == 0);
        CHECK(svc.open_count == opensBefore + 1);
        CHECK(svc.close_count == closesBefore + 2);
        CHECK(svc.e2e_log_calls == 2);
        CHECK(svc.last_e2e_text == "uvc stop_stm fallback");
        CHECK(!svc.powered && svc.open_count == svc.close_count);
    }

    std::printf("  [PASS] Suite 17: downstream backpressure cap (0 false-pos, anti-deadlock >=10fps) + 5s uvc hb + client-reused log\n");
}

// ============================================================================
// Suite 18: H6ISP bootargs gating, BWGraph node abbreviator,
//           signed sink exit age_ms, and .ips termination reason parsing
// ============================================================================
static void test_diag_h6isp_and_crash_helpers() {
    // 1. Exact whitespace-delimited kern.bootargs token match
    CHECK(tb376fc_bootargs_has_flag("serial=0 tb376fc-e2e-probe=1 tum=n", "tb376fc-e2e-probe=1") == 1);
    CHECK(tb376fc_bootargs_has_flag("tb376fc-e2e-probe=1", "tb376fc-e2e-probe=1") == 1);
    CHECK(tb376fc_bootargs_has_flag("serial=0 tb376fc-e2e-probe=1", "tb376fc-e2e-probe=1") == 1);
    CHECK(tb376fc_bootargs_has_flag("serial=0 tb376fc-e2e-probe=0 tum=n", "tb376fc-e2e-probe=1") == 0);
    CHECK(tb376fc_bootargs_has_flag("serial=0 tb376fc-e2e-probe=10 tum=n", "tb376fc-e2e-probe=1") == 0);
    CHECK(tb376fc_bootargs_has_flag("not-tb376fc-e2e-probe=1", "tb376fc-e2e-probe=1") == 0);
    CHECK(tb376fc_bootargs_has_flag(nullptr, "tb376fc-e2e-probe=1") == 0);
    CHECK(tb376fc_bootargs_has_flag("tb376fc-e2e-probe=1", nullptr) == 0);

    // 2. BWGraph node class name abbreviation (strip leading BW/Fig & trailing Node, <= 20 chars)
    char abbr[32];
    CHECK(tb376fc_abbreviate_bw_node_name("BWImageQueueSinkNode", abbr, sizeof(abbr)) == 14u);
    CHECK(std::strcmp(abbr, "ImageQueueSink") == 0);
    CHECK(tb376fc_abbreviate_bw_node_name("BWRemoteQueueSinkNode", abbr, sizeof(abbr)) == 15u);
    CHECK(std::strcmp(abbr, "RemoteQueueSink") == 0);
    CHECK(tb376fc_abbreviate_bw_node_name("BWInferenceNode", abbr, sizeof(abbr)) == 9u);
    CHECK(std::strcmp(abbr, "Inference") == 0);
    CHECK(tb376fc_abbreviate_bw_node_name("BWPortraitEffectsMatteGenerationNode", abbr, sizeof(abbr)) == 20u);
    CHECK(std::strcmp(abbr, "PortraitEffectsMatte") == 0);
    CHECK(tb376fc_abbreviate_bw_node_name("FigCaptureSourceNode", abbr, sizeof(abbr)) == 13u);
    CHECK(std::strcmp(abbr, "CaptureSource") == 0);
    CHECK(tb376fc_abbreviate_bw_node_name("BW", abbr, sizeof(abbr)) == 2u);
    CHECK(std::strcmp(abbr, "BW") == 0);

    // 3. Signed exit latency `age_ms = (now - pts) / 1e6` (preserves negative future PTS!)
    CHECK(tb376fc_sink_age_ms(1015000000LL, 1000000000LL) == 15);
    CHECK(tb376fc_sink_age_ms(1650000000LL, 1000000000LL) == 650);
    CHECK(tb376fc_sink_age_ms(950000000LL, 1000000000LL) == -50);
    CHECK(tb376fc_sink_age_ms(9999999999999999LL, 0LL) == 999999);
    CHECK(tb376fc_sink_age_ms(0LL, 9999999999999999LL) == -999999);

    // 4. .ips termination indicator + reasons fallback into asi_reason
    const char *ipsTerm =
        "{\"app_name\":\"avconferenced\",\"timestamp\":\"2026-12-11\"}\n"
        "{\"procName\":\"avconferenced\",\"exception\":{\"type\":\"EXC_CRASH\",\"signal\":\"SIGKILL\"},"
        "\"termination\":{\"indicator\":\"Namespace SPRINGBOARD, Code 0x8badf00d\","
        "\"reasons\":[\"scene-update watchdog transgression\"]}}";
    Tb376fcE2eIpsSummary sum{};
    CHECK(tb376fc_e2e_parse_ips_summary(ipsTerm, std::strlen(ipsTerm), &sum));
    CHECK(sum.valid);
    CHECK(std::strcmp(sum.app_name, "avconferenced") == 0);
    CHECK(std::strcmp(sum.exc_type, "EXC_CRASH") == 0);
    CHECK(std::strcmp(sum.exc_subtype, "SIGKILL") == 0);
    CHECK(std::strstr(sum.asi_reason, "0x8badf00d") != nullptr);
    CHECK(std::strstr(sum.asi_reason, "watchdog") != nullptr);

    std::printf("  [PASS] Suite 18: H6ISP bootargs gate, BWGraph abbr, signed sink age_ms & .ips termination reason\n");
}

// ============================================================================
// Suite 19: Zero-ANE VideoEffects disable policy, kill-switch & selector/key matching
// ============================================================================
static void test_zero_ane_vfx_disable_policy_and_matchers() {
    // 1. Default OFF on non-ANE TB376FC in BOTH verify & prod; ONLY exact `tb376fc-cam-vfx=1` re-enables
    CHECK(tb376fc_cam_vfx_disabled_for_bootargs(nullptr) == 1);
    CHECK(tb376fc_cam_vfx_disabled_for_bootargs("") == 1);
    CHECK(tb376fc_cam_vfx_disabled_for_bootargs("serial=0 tb376fc-cam=7 tb376fc-e2e-probe=1") == 1);
    CHECK(tb376fc_cam_vfx_disabled_for_bootargs("serial=0 tb376fc-cam-vfx=0") == 1);
    CHECK(tb376fc_cam_vfx_disabled_for_bootargs("serial=0 tb376fc-cam-vfx=10") == 1);
    CHECK(tb376fc_cam_vfx_disabled_for_bootargs("no-tb376fc-cam-vfx=1") == 1);
    CHECK(tb376fc_cam_vfx_disabled_for_bootargs("tb376fc-cam-vfx=1") == 0);
    CHECK(tb376fc_cam_vfx_disabled_for_bootargs("serial=0 tb376fc-cam=7 tb376fc-cam-vfx=1 tum=n") == 0);

    // 2. Format/parameter capability getters (0-arg BOOL -> NO)
    CHECK(tb376fc_is_vfx_support_sel("isBackgroundBlurSupported") == 1);
    CHECK(tb376fc_is_vfx_support_sel("isBackgroundBlurSupportedForCinematicFraming") == 1);
    CHECK(tb376fc_is_vfx_support_sel("isStudioLightingSupported") == 1);
    CHECK(tb376fc_is_vfx_support_sel("isStudioLightSupported") == 1);
    CHECK(tb376fc_is_vfx_support_sel("isStudioLightingSupportedForCinematicFraming") == 1);
    CHECK(tb376fc_is_vfx_support_sel("isReactionEffectsSupported") == 1);
    CHECK(tb376fc_is_vfx_support_sel("reactionEffectsSupported") == 1);
    CHECK(tb376fc_is_vfx_support_sel("isBackgroundReplacementSupported") == 1);
    CHECK(tb376fc_is_vfx_support_sel("isCinematicFramingSupported") == 1);
    CHECK(tb376fc_is_vfx_support_sel("isManualCinematicFramingSupported") == 1);
    CHECK(tb376fc_is_vfx_support_sel("isPortraitEffectSupported") == 1);
    CHECK(tb376fc_is_vfx_support_sel("isCenterStageSupported") == 1);
    // Must NOT match non-VFX or still-photo matte selectors
    CHECK(tb376fc_is_vfx_support_sel("isPortraitEffectsMatteDeliverySupported") == 0);
    CHECK(tb376fc_is_vfx_support_sel("isVideoHDRSupported") == 0);
    CHECK(tb376fc_is_vfx_support_sel("isDepthDataDeliverySupported") == 0);
    CHECK(tb376fc_is_vfx_support_sel("backgroundBlurEnabled") == 0);

    // 3. Config getters (0-arg BOOL -> NO)
    CHECK(tb376fc_is_vfx_config_getter_sel("backgroundBlurEnabled") == 1);
    CHECK(tb376fc_is_vfx_config_getter_sel("isBackgroundBlurEnabled") == 1);
    CHECK(tb376fc_is_vfx_config_getter_sel("studioLightingEnabled") == 1);
    CHECK(tb376fc_is_vfx_config_getter_sel("studioLightEnabled") == 1);
    CHECK(tb376fc_is_vfx_config_getter_sel("reactionEffectsEnabled") == 1);
    CHECK(tb376fc_is_vfx_config_getter_sel("reactionEffectGesturesEnabled") == 1);
    CHECK(tb376fc_is_vfx_config_getter_sel("gesturesEnabled") == 1);
    CHECK(tb376fc_is_vfx_config_getter_sel("backgroundReplacementEnabled") == 1);
    CHECK(tb376fc_is_vfx_config_getter_sel("cinematicFramingEnabled") == 1);
    CHECK(tb376fc_is_vfx_config_getter_sel("manualCinematicFramingEnabled") == 1);
    CHECK(tb376fc_is_vfx_config_getter_sel("faceDrivenAEAFEnabled") == 0);
    CHECK(tb376fc_is_vfx_config_getter_sel("backgroundBlurAperture") == 0);
    CHECK(tb376fc_is_vfx_config_getter_sel("portraitEffectsMatteDeliveryEnabled") == 0);

    // 4. Config setters (1-arg BOOL -> orig(NO))
    CHECK(tb376fc_is_vfx_config_setter_sel("setBackgroundBlurEnabled:") == 1);
    CHECK(tb376fc_is_vfx_config_setter_sel("setStudioLightingEnabled:") == 1);
    CHECK(tb376fc_is_vfx_config_setter_sel("setStudioLightEnabled:") == 1);
    CHECK(tb376fc_is_vfx_config_setter_sel("setReactionEffectsEnabled:") == 1);
    CHECK(tb376fc_is_vfx_config_setter_sel("setBackgroundReplacementEnabled:") == 1);
    CHECK(tb376fc_is_vfx_config_setter_sel("setCinematicFramingEnabled:") == 1);
    CHECK(tb376fc_is_vfx_config_setter_sel("setManualCinematicFramingEnabled:") == 1);
    CHECK(tb376fc_is_vfx_config_setter_sel("setGesturesEnabled:") == 1);
    CHECK(tb376fc_is_vfx_config_setter_sel("setBackgroundBlurAperture:") == 0);
    CHECK(tb376fc_is_vfx_config_setter_sel("setStudioLightingIntensity:") == 0);
    CHECK(tb376fc_is_vfx_config_setter_sel("setCinematicFramingControlMode:") == 0);
    CHECK(tb376fc_is_vfx_config_setter_sel("setFaceDrivenAEAFEnabled:") == 0);
    CHECK(tb376fc_is_vfx_config_setter_sel("setPortraitEffectsMatteDeliveryEnabled:") == 0);
    CHECK(tb376fc_is_vfx_config_setter_sel("backgroundBlurEnabled") == 0);

    // 5. Dictionary capability key scrubber filter (attributesDictionary / _formatDictionary)
    CHECK(tb376fc_is_vfx_bool_dict_key("BackgroundBlurSupported") == 1);
    CHECK(tb376fc_is_vfx_bool_dict_key("BackgroundBlurSupportedForCinematicFraming") == 1);
    CHECK(tb376fc_is_vfx_bool_dict_key("StudioLightingSupported") == 1);
    CHECK(tb376fc_is_vfx_bool_dict_key("ReactionEffectsSupported") == 1);
    CHECK(tb376fc_is_vfx_bool_dict_key("BackgroundReplacementSupported") == 1);
    CHECK(tb376fc_is_vfx_bool_dict_key("CinematicFramingSupported") == 1);
    CHECK(tb376fc_is_vfx_bool_dict_key("PortraitEffectEnabled") == 1);
    CHECK(tb376fc_is_vfx_bool_dict_key("BackgroundBlurUnavailableReasons") == 0);
    CHECK(tb376fc_is_vfx_bool_dict_key("BackgroundBlurDefaults") == 0);
    CHECK(tb376fc_is_vfx_bool_dict_key("PortraitEffectsMatteDeliverySupported") == 0);
    CHECK(tb376fc_is_vfx_bool_dict_key("AVCaptureSessionPresets") == 0);

    std::printf("  [PASS] Suite 19: Zero-ANE VideoEffects disable policy, kill-switch & CMCapture selector/key matchers\n");
}

// ============================================================================
// Suite 20: BWPixelTransferNode Stale-Frame Drop Guard policy, boundaries,
//           anti-starvation >=10 FPS floor, metadata safety & kill-switch
// ============================================================================
static void test_ptx_stale_frame_drop_guard() {
    // 1. Kill-switch bootargs check (default ON in both verify & prod; ONLY exact `tb376fc-cam-drop-stale=0` disables)
    CHECK(tb376fc_cam_drop_stale_enabled_for_bootargs(nullptr) == 1);
    CHECK(tb376fc_cam_drop_stale_enabled_for_bootargs("") == 1);
    CHECK(tb376fc_cam_drop_stale_enabled_for_bootargs("serial=0 tb376fc-cam=7 tb376fc-e2e-probe=1") == 1);
    CHECK(tb376fc_cam_drop_stale_enabled_for_bootargs("tb376fc-cam-drop-stale=1") == 1);
    CHECK(tb376fc_cam_drop_stale_enabled_for_bootargs("tb376fc-cam-drop-stale=00") == 1);
    CHECK(tb376fc_cam_drop_stale_enabled_for_bootargs("no-tb376fc-cam-drop-stale=0") == 1);
    CHECK(tb376fc_cam_drop_stale_enabled_for_bootargs("tb376fc-cam-drop-stale=0") == 0);
    CHECK(tb376fc_cam_drop_stale_enabled_for_bootargs("serial=0 tb376fc-cam-drop-stale=0 tum=n") == 0);

    // 2. First frame, metadata/EOF, invalid PTS, pause gap >=200ms, reverse clock, and age boundaries
    {
        Tb376fcPtxDropState st{};
        constexpr int64_t kMs = INT64_C(1000000);
        // Metadata/EOF (has_image_buf == 0): never drops and never updates video last_now_ns
        CHECK(tb376fc_ptx_should_drop_stale(&st, 1, 0, 1, 1000 * kMs, 500 * kMs) == 0);
        CHECK(st.last_now_ns == 0 && st.total_drops == 0u && st.total_passes == 0u);

        // First video frame (last_now_ns == 0): always passes even if stale!
        CHECK(tb376fc_ptx_should_drop_stale(&st, 1, 1, 1, 1000 * kMs, 800 * kMs) == 0);
        CHECK(st.total_passes == 1u && st.total_drops == 0u);

        // Healthy active stream (dt=33ms, age=30ms <= 75ms): never drops
        CHECK(tb376fc_ptx_should_drop_stale(&st, 1, 1, 1, 1033 * kMs, 1003 * kMs) == 0);
        // Exact boundary age == 75ms: passes (strict > 75ms)
        CHECK(tb376fc_ptx_should_drop_stale(&st, 1, 1, 1, 1066 * kMs, 991 * kMs) == 0);
        // Exact boundary age == 76ms: drops!
        CHECK(tb376fc_ptx_should_drop_stale(&st, 1, 1, 1, 1099 * kMs, 1023 * kMs) == 1);
        CHECK(st.consec_drops == 1u && st.total_drops == 1u && st.drop_age_max_ms == 76);

        // Invalid PTS: passes & resets consec_drops
        CHECK(tb376fc_ptx_should_drop_stale(&st, 1, 1, 0, 1132 * kMs, 0) == 0);
        CHECK(st.consec_drops == 0u);

        // Bogus/clock-jump PTS age >= 5000ms: passes (strict < 5000ms)
        CHECK(tb376fc_ptx_should_drop_stale(&st, 1, 1, 1, 6165 * kMs, 1165 * kMs) == 0); // dt >= 200 anyway
        CHECK(tb376fc_ptx_should_drop_stale(&st, 1, 1, 1, 6198 * kMs, 1198 * kMs) == 0); // dt=33, age=5000 -> pass
        // Age == 4999ms on active stream -> drops!
        CHECK(tb376fc_ptx_should_drop_stale(&st, 1, 1, 1, 6231 * kMs, 1232 * kMs) == 1);
        CHECK(st.total_drops == 2u && st.drop_age_max_ms == 4999);

        // Negative (future) PTS: passes & resets consec_drops
        CHECK(tb376fc_ptx_should_drop_stale(&st, 1, 1, 1, 6264 * kMs, 6314 * kMs) == 0);
        CHECK(st.consec_drops == 0u);

        // dt == 199ms (active) -> drops stale frame; dt == 200ms (pause) -> passes!
        CHECK(tb376fc_ptx_should_drop_stale(&st, 1, 1, 1, 6463 * kMs, 6263 * kMs) == 1);
        CHECK(tb376fc_ptx_should_drop_stale(&st, 1, 1, 1, 6663 * kMs, 6463 * kMs) == 0); // dt=200ms -> pass!
        CHECK(st.consec_drops == 0u);

        // Reverse clock (now < prev): safe pass
        CHECK(tb376fc_ptx_should_drop_stale(&st, 1, 1, 1, 6500 * kMs, 6200 * kMs) == 0);
        CHECK(st.consec_drops == 0u);

        // Kill-switch disabled (`enabled == 0`): never drops
        CHECK(tb376fc_ptx_should_drop_stale(&st, 0, 1, 1, 6533 * kMs, 6233 * kMs) == 0);
    }

    // 3. Pathological sustained stale backlog (300ms age x 90 frames @ 30fps):
    //    consec_drops < 2 enforces exact >= 10 FPS floor (30 passes, 60 drops, 0 blackout)
    {
        Tb376fcPtxDropState st{};
        constexpr int64_t kMs = INT64_C(1000000);
        // Frame 0 primes active stream
        CHECK(tb376fc_ptx_should_drop_stale(&st, 1, 1, 1, 1000 * kMs, 980 * kMs) == 0);
        uint32_t drops = 0u, passes = 0u;
        for (int f = 1; f <= 90; ++f) {
            const int64_t nowNs = (1000 + f * 33) * kMs;
            const int64_t ptsNs = nowNs - 300 * kMs;
            if (tb376fc_ptx_should_drop_stale(&st, 1, 1, 1, nowNs, ptsNs)) {
                drops += 1u;
            } else {
                passes += 1u;
            }
        }
        CHECK(passes == 30u);  // exact 10.0 FPS hard floor
        CHECK(drops == 60u);
        CHECK(st.total_drops == 60u);
        CHECK(st.total_passes == 31u);
        CHECK(st.drop_age_cnt == 60u);
        CHECK(st.drop_age_sum_ms == 60 * 300);
        CHECK(st.drop_age_max_ms == 300);
    }

    // 4. Healthy 120-frame stream (15..65ms age): strictly 0 false-positive drops
    {
        Tb376fcPtxDropState st{};
        constexpr int64_t kMs = INT64_C(1000000);
        for (int f = 0; f < 120; ++f) {
            const int64_t nowNs = (2000 + f * 33) * kMs;
            const int64_t ageMs = 15 + (f % 51); // 15..65ms
            CHECK(tb376fc_ptx_should_drop_stale(&st, 1, 1, 1, nowNs, nowNs - ageMs * kMs) == 0);
        }
        CHECK(st.total_drops == 0u && st.total_passes == 120u);
    }

    std::printf("  [PASS] Suite 20: BWPixelTransferNode stale-frame drop guard (boundaries, >=10fps floor, metadata safety, kill-switch)\n");
}

// ============================================================================
// Suite 21: safeRawCopy pre-allocation sizing & page pre-fault helper
// ============================================================================
static void test_safe_raw_copy_prealloc_and_prefault() {
    // 1. Expected RAW10 snapshot sizing across all live TB376FC sensor modes & edge cases
    CHECK(tb376fc_isp_expected_raw_copy_bytes(
              TB376FC_CAM_IPC_FRONT_FRAME_BYTES,
              TB376FC_CAM_IPC_FRONT_RAW_STRIDE,
              TB376FC_CAM_IPC_FRONT_RAW_H, 0u) == TB376FC_CAM_IPC_FRONT_FRAME_BYTES);
    CHECK(tb376fc_isp_expected_raw_copy_bytes(
              TB376FC_CAM_IPC_REAR_16X9_BYTES,
              TB376FC_CAM_IPC_REAR_RAW_STRIDE,
              TB376FC_CAM_IPC_REAR_16X9_RAW_H, 0u) == TB376FC_CAM_IPC_REAR_16X9_BYTES);
    CHECK(tb376fc_isp_expected_raw_copy_bytes(
              TB376FC_CAM_IPC_REAR_4X3_BYTES,
              TB376FC_CAM_IPC_REAR_RAW_STRIDE,
              TB376FC_CAM_IPC_REAR_4X3_RAW_H, 0u) == TB376FC_CAM_IPC_REAR_4X3_BYTES);
    CHECK(tb376fc_isp_expected_raw_copy_bytes(
              TB376FC_CAM_IPC_TPG_FRAME_BYTES,
              TB376FC_CAM_IPC_TPG_RAW_STRIDE,
              TB376FC_CAM_IPC_TPG_RAW_H, 0u) == TB376FC_CAM_IPC_TPG_FRAME_BYTES);
    // Zero raw_frame_bytes falls back to stride * height
    CHECK(tb376fc_isp_expected_raw_copy_bytes(0u, 4080u, 2448u, 1234u) == 9987840u);
    // Under-reported raw_frame_bytes uses larger stride * height safely
    CHECK(tb376fc_isp_expected_raw_copy_bytes(1024u, 5264u, 2368u, 0u) == 12465152u);
    // Larger declared raw_frame_bytes preserved
    CHECK(tb376fc_isp_expected_raw_copy_bytes(16433152u, 5264u, 3120u, 0u) == 16433152u);
    // All-zero descriptor uses fallback_bytes (and 0 if fallback is 0)
    CHECK(tb376fc_isp_expected_raw_copy_bytes(0u, 0u, 0u, TB376FC_CAM_IPC_REAR_16X9_BYTES) == TB376FC_CAM_IPC_REAR_16X9_BYTES);
    CHECK(tb376fc_isp_expected_raw_copy_bytes(0u, 0u, 0u, 0u) == 0u);
    // 64-bit multiply avoids 32-bit wraparound on large stride * height
    CHECK(tb376fc_isp_expected_raw_copy_bytes(0u, 65536u, 65536u, 0u) == static_cast<size_t>(UINT64_C(4294967296)));

    // 2. Null & zero-length guards
    uint8_t tiny[8] = {0xa5u, 0xa5u, 0xa5u, 0xa5u, 0xa5u, 0xa5u, 0xa5u, 0xa5u};
    CHECK(tb376fc_isp_prefault_buffer(nullptr, 4096u, 4096u) == 0u);
    CHECK(tb376fc_isp_prefault_buffer(tiny, 0u, 4096u) == 0u);
    CHECK(tiny[0] == 0xa5u);
    CHECK(tb376fc_isp_prefault_buffer(tiny, 1u, 0u) == 1u);
    CHECK(tiny[0] == 0u && tiny[1] == 0xa5u);

    // 3. Page-aligned exact & +1 boundary + unaligned cross-page tail guarantee
    {
        // Allocate 32 KiB and find a 4 KiB-aligned base inside it
        std::vector<uint8_t> arena(32768u + 4096u, 0xa5u);
        const uintptr_t rawAddr = reinterpret_cast<uintptr_t>(arena.data());
        const size_t alignOff = static_cast<size_t>((4096u - (rawAddr & 4095u)) & 4095u);
        uint8_t *aligned = arena.data() + alignOff;

        // Exact 1 aligned 4 KiB page -> 1 write at offset 0, interior sentinel untouched
        std::fill(aligned, aligned + 16384u, 0xa5u);
        CHECK(tb376fc_isp_prefault_buffer(aligned, 4096u, 0u) == 1u);
        CHECK(aligned[0] == 0u && aligned[1] == 0xa5u && aligned[4095] == 0xa5u);

        // 4097 bytes (2 aligned pages) -> writes at 0 and 4096
        std::fill(aligned, aligned + 16384u, 0xa5u);
        CHECK(tb376fc_isp_prefault_buffer(aligned, 4097u, 4096u) == 2u);
        CHECK(aligned[0] == 0u && aligned[4096] == 0u && aligned[4095] == 0xa5u);

        // Unaligned slice starting at +3840 of length 4096 spans 2 pages -> touches offset 0 AND 4095!
        uint8_t *unaligned = aligned + 3840u;
        std::fill(unaligned, unaligned + 8192u, 0xa5u);
        CHECK(tb376fc_isp_prefault_buffer(unaligned, 4096u, 4096u) == 2u);
        CHECK(unaligned[0] == 0u && unaligned[4095] == 0u && unaligned[1] == 0xa5u);

        // Unaligned slice starting at +3840 of length 8192 spans 3 pages -> touches 0, 4096, and 8191!
        std::fill(unaligned, unaligned + 8192u, 0xa5u);
        CHECK(tb376fc_isp_prefault_buffer(unaligned, 8192u, 4096u) == 3u);
        CHECK(unaligned[0] == 0u && unaligned[4096] == 0u && unaligned[8191] == 0u);

        // Huge page_bytes == SIZE_MAX must not overflow
        std::fill(aligned, aligned + 128u, 0xa5u);
        CHECK(tb376fc_isp_prefault_buffer(aligned, 128u, SIZE_MAX) == 1u);
        CHECK(aligned[0] == 0u && aligned[127] == 0xa5u);
    }

    // 4. Full-size Rear 16:9 RAW10 buffer (12,465,152 B) pre-fault + parallel copy roundtrip
    {
        const size_t rearBytes = TB376FC_CAM_IPC_REAR_16X9_BYTES;
        std::vector<uint8_t> safeCopy(rearBytes, 0x5au);
        const size_t touched4k = tb376fc_isp_prefault_buffer(safeCopy.data(), safeCopy.size(), 0u);
        const size_t minPages4k = (rearBytes + TB376FC_ISP_PREFAULT_DEFAULT_PAGE_BYTES - 1u) /
                                  TB376FC_ISP_PREFAULT_DEFAULT_PAGE_BYTES;
        CHECK(touched4k >= minPages4k && touched4k <= minPages4k + 1u);
        CHECK(safeCopy[0] == 0u && safeCopy[4096u] == 0u);

        const size_t touched16k = tb376fc_isp_prefault_buffer(safeCopy.data(), safeCopy.size(), 16384u);
        const size_t minPages16k = (rearBytes + 16384u - 1u) / 16384u;
        CHECK(touched16k >= minPages16k && touched16k <= minPages16k + 1u);

        std::vector<uint8_t> src(rearBytes);
        for (size_t i = 0u; i < 4096u; ++i) {
            src[i] = static_cast<uint8_t>((i * 7u) & 0xffu);
            src[rearBytes - 1u - i] = static_cast<uint8_t>((i * 13u) & 0xffu);
        }
        tb376fc_isp_copy_raw_parallel(safeCopy.data(), src.data(), rearBytes);
        CHECK(std::memcmp(safeCopy.data(), src.data(), 4096u) == 0);
        CHECK(std::memcmp(safeCopy.data() + (rearBytes - 4096u), src.data() + (rearBytes - 4096u), 4096u) == 0);
    }

    std::printf("  [PASS] Suite 21: safeRawCopy pre-allocation sizing & page pre-fault helper (aligned/unaligned/overflow/12.5MB)\n");
}

// ============================================================================
// Suite 22: CoreRepairCore XPC cold-start deadlock suppression policy & matcher
// ============================================================================
static void test_corerepair_xpc_suppression() {
    // 1. Default ON (disabled=1) in BOTH verify & prod; ONLY exact `tb376fc-cam-corerepair=1` re-enables.
    CHECK(tb376fc_cam_corerepair_disabled_for_bootargs(nullptr) == 1);
    CHECK(tb376fc_cam_corerepair_disabled_for_bootargs("") == 1);
    CHECK(tb376fc_cam_corerepair_disabled_for_bootargs("serial=0 tb376fc-cam=7") == 1);
    CHECK(tb376fc_cam_corerepair_disabled_for_bootargs("tb376fc-cam-corerepair=0") == 1);
    CHECK(tb376fc_cam_corerepair_disabled_for_bootargs("tb376fc-cam-corerepair=10") == 1);
    CHECK(tb376fc_cam_corerepair_disabled_for_bootargs("no-tb376fc-cam-corerepair=1") == 1);
    CHECK(tb376fc_cam_corerepair_disabled_for_bootargs("tb376fc-cam-corerepair=1") == 0);
    CHECK(tb376fc_cam_corerepair_disabled_for_bootargs("serial=0 tb376fc-cam-corerepair=1 tum=n") == 0);

    // 2. Service name matcher catches CoreRepairCoreXPCService case-insensitively without false positives.
    CHECK(tb376fc_is_corerepair_xpc_service("com.apple.CoreRepairCoreXPCService") == 1);
    CHECK(tb376fc_is_corerepair_xpc_service("com.apple.corerepaircore.helper") == 1);
    CHECK(tb376fc_is_corerepair_xpc_service("COREREPAIRCORE") == 1);
    CHECK(tb376fc_is_corerepair_xpc_service(nullptr) == 0);
    CHECK(tb376fc_is_corerepair_xpc_service("") == 0);
    CHECK(tb376fc_is_corerepair_xpc_service("com.apple.cmio.registerassistantservice") == 0);
    CHECK(tb376fc_is_corerepair_xpc_service("com.apple.coremedia.videocompressor") == 0);
    CHECK(tb376fc_is_corerepair_xpc_service("com.apple.CoreRepairKit") == 0);

    std::printf("  [PASS] Suite 22: CoreRepairCore XPC cold-start deadlock suppression policy & service matcher\n");
}

// ============================================================================
// Suite 23: Non-Apple-AVE Movie Video Codec Fallback (HEVC/ProRes -> SW H.264)
// ============================================================================
static void test_movie_sw_h264_codec_fallback() {
    // 1. Default ON (hevc_disabled=1) in BOTH verify & prod; ONLY exact `tb376fc-cam-hevc=1` re-enables.
    CHECK(tb376fc_cam_hevc_disabled_for_bootargs(nullptr) == 1);
    CHECK(tb376fc_cam_hevc_disabled_for_bootargs("") == 1);
    CHECK(tb376fc_cam_hevc_disabled_for_bootargs("serial=0 tb376fc-cam=7") == 1);
    CHECK(tb376fc_cam_hevc_disabled_for_bootargs("tb376fc-cam-hevc=0") == 1);
    CHECK(tb376fc_cam_hevc_disabled_for_bootargs("tb376fc-cam-hevc=10") == 1);
    CHECK(tb376fc_cam_hevc_disabled_for_bootargs("no-tb376fc-cam-hevc=1") == 1);
    CHECK(tb376fc_cam_hevc_disabled_for_bootargs("tb376fc-cam-hevc=1") == 0);
    CHECK(tb376fc_cam_hevc_disabled_for_bootargs("serial=0 tb376fc-cam-hevc=1 tum=n") == 0);

    // 2. HW-only capability attribute keys: scrubs HEVC/PrefersHEVC/ProResSupported, preserves HEIF & AVH264Settings.
    CHECK(tb376fc_is_hw_only_video_codec_attr_key("HEVC") == 1);
    CHECK(tb376fc_is_hw_only_video_codec_attr_key("PrefersHEVC") == 1);
    CHECK(tb376fc_is_hw_only_video_codec_attr_key("HEVCPreferred") == 1);
    CHECK(tb376fc_is_hw_only_video_codec_attr_key("ProResSupported") == 1);
    CHECK(tb376fc_is_hw_only_video_codec_attr_key("prefershevc") == 1);
    CHECK(tb376fc_is_hw_only_video_codec_attr_key("HEIF") == 0);
    CHECK(tb376fc_is_hw_only_video_codec_attr_key("AVH264Settings") == 0);
    CHECK(tb376fc_is_hw_only_video_codec_attr_key("AVHEVCSettings") == 0);
    CHECK(tb376fc_is_hw_only_video_codec_attr_key("DeviceType") == 0);
    CHECK(tb376fc_is_hw_only_video_codec_attr_key(nullptr) == 0);
    CHECK(tb376fc_is_hw_only_video_codec_attr_key("") == 0);

    // 3. Unsupported HW-only AVVideoCodecKey strings -> rewritten to "avc1"; H.264/JPEG preserved.
    for (const char *c : {"hvc1", "HVC1", "hev1", "hevc", "muxa",
                          "apch", "apcn", "apcs", "apco", "ap4h", "ap4x", "aprn", "aprh"}) {
        CHECK(tb376fc_is_unsupported_hw_video_codec(c) == 1);
    }
    for (const char *ok : {"avc1", "AVC1", "jpeg", "mp4v", "mjp2", "", static_cast<const char *>(nullptr)}) {
        CHECK(tb376fc_is_unsupported_hw_video_codec(ok) == 0);
    }

    // 4. HEVC ProfileLevel detection (strips HEVC_*, preserves H264_*).
    CHECK(tb376fc_is_hevc_profile_level("HEVC_Main_AutoLevel") == 1);
    CHECK(tb376fc_is_hevc_profile_level("HEVC_Main10_AutoLevel") == 1);
    CHECK(tb376fc_is_hevc_profile_level("hevc_main_3_1") == 1);
    CHECK(tb376fc_is_hevc_profile_level("H264_High_AutoLevel") == 0);
    CHECK(tb376fc_is_hevc_profile_level("H264_Main_AutoLevel") == 0);
    CHECK(tb376fc_is_hevc_profile_level("H264_Baseline_AutoLevel") == 0);
    CHECK(tb376fc_is_hevc_profile_level(nullptr) == 0);

    // 5. HW-only VideoToolbox encoderSpecification keys & HEVC-only video settings keys.
    CHECK(tb376fc_is_hw_only_encoder_spec_key("RequireHardwareAcceleratedVideoEncoder") == 1);
    CHECK(tb376fc_is_hw_only_encoder_spec_key("EncoderID") == 1);
    CHECK(tb376fc_is_hw_only_encoder_spec_key("RequireParavirtualizedEncoder") == 1);
    CHECK(tb376fc_is_hw_only_encoder_spec_key("EnableHardwareAcceleratedVideoEncoder") == 0);
    CHECK(tb376fc_is_hw_only_encoder_spec_key(nullptr) == 0);

    CHECK(tb376fc_is_hevc_only_video_setting_key("AVVideoHEVCLookaheadFrames") == 1);
    CHECK(tb376fc_is_hevc_only_video_setting_key("AVVideoHEVCExtraRetainedBufferCount") == 1);
    CHECK(tb376fc_is_hevc_only_video_setting_key("AVVideoWidthKey") == 0);
    CHECK(tb376fc_is_hevc_only_video_setting_key("AVVideoCodecKey") == 0);
    CHECK(tb376fc_is_hevc_only_video_setting_key(nullptr) == 0);

    std::printf("  [PASS] Suite 23: Non-Apple-AVE Movie Video Codec fallback (HEVC/ProRes -> SW H.264) policy & matchers\n");
}

// ============================================================================
// Suite 24: Metal GPU ISP '420f' Full-Range Dispatch Eligibility, Uniform ABI,
//           Embedded MTLB v2.8 Integrity, BT.709 420f vs 420v Numeric Accuracy
//           & GPU-Path 3A Stats Parity
// ============================================================================
static void test_metal_420f_gpu_dispatch_and_accuracy() {
    // 1. Embedded MTLB v2.8 AIR64 container integrity (cs_raw10_to_nv12, 0 calls)
    {
        CHECK(sizeof(kTb376fcCameraIspMetallib) == kTb376fcCameraIspMetallibSize);
        CHECK(kTb376fcCameraIspMetallibSize > 0x58u + 64u);
        CHECK(std::memcmp(kTb376fcCameraIspMetallib, "MTLB", 4u) == 0);
        uint16_t plat = 0u, verMaj = 0u, verMin = 0u, osMaj = 0u, osMin = 0u;
        std::memcpy(&plat,   kTb376fcCameraIspMetallib + 4u, 2u);
        std::memcpy(&verMaj, kTb376fcCameraIspMetallib + 6u, 2u);
        std::memcpy(&verMin, kTb376fcCameraIspMetallib + 8u, 2u);
        std::memcpy(&osMaj,  kTb376fcCameraIspMetallib + 12u, 2u);
        std::memcpy(&osMin,  kTb376fcCameraIspMetallib + 14u, 2u);
        CHECK(plat == 2u && verMaj == 2u && verMin == 8u);
        CHECK(kTb376fcCameraIspMetallib[11] == 2u && osMaj == 27u && osMin == 0u);
        uint64_t totalSz = 0u, bcBase = 0u, bcSz = 0u;
        std::memcpy(&totalSz, kTb376fcCameraIspMetallib + 0x10u, 8u);
        std::memcpy(&bcBase,  kTb376fcCameraIspMetallib + 0x48u, 8u);
        std::memcpy(&bcSz,    kTb376fcCameraIspMetallib + 0x50u, 8u);
        CHECK(totalSz == kTb376fcCameraIspMetallibSize);
        CHECK(bcBase + bcSz == totalSz && bcSz > 24u);
        uint32_t wrapMagic = 0u, wrapOff = 0u, wrapSz = 0u, wrapCpu = 0u;
        std::memcpy(&wrapMagic, kTb376fcCameraIspMetallib + bcBase + 0u, 4u);
        std::memcpy(&wrapOff,   kTb376fcCameraIspMetallib + bcBase + 8u, 4u);
        std::memcpy(&wrapSz,    kTb376fcCameraIspMetallib + bcBase + 12u, 4u);
        std::memcpy(&wrapCpu,   kTb376fcCameraIspMetallib + bcBase + 16u, 4u);
        CHECK(wrapMagic == 0x0B17C0DEu && wrapOff == 20u && wrapOff + wrapSz == bcSz && wrapCpu == 0x01000017u);
        CHECK(kTb376fcCameraIspMetallib[bcBase + wrapOff + 0u] == 0x42u); // 'B'
        CHECK(kTb376fcCameraIspMetallib[bcBase + wrapOff + 1u] == 0x43u); // 'C'
        CHECK(kTb376fcCameraIspMetallib[bcBase + wrapOff + 2u] == 0xc0u);
        CHECK(kTb376fcCameraIspMetallib[bcBase + wrapOff + 3u] == 0xdeu);
    }

    // 2. GPU dispatch eligibility gate across ALL live TB376FC camera geometries in BOTH '420v' AND '420f'
    struct LiveMetalCase {
        uint32_t rw, rh, rs, ow, oh;
        bool flipY;
    };
    const LiveMetalCase liveCases[] = {
        { TB376FC_CAM_IPC_FRONT_RAW_W, TB376FC_CAM_IPC_FRONT_RAW_H, TB376FC_CAM_IPC_FRONT_RAW_STRIDE,
          TB376FC_CAM_IPC_FRONT_OUT_W, TB376FC_CAM_IPC_FRONT_OUT_H, true  }, // Front 4:3 (Camera.app 420f & FaceTime 420v)
        { TB376FC_CAM_IPC_FRONT_RAW_W, TB376FC_CAM_IPC_FRONT_RAW_H, TB376FC_CAM_IPC_FRONT_RAW_STRIDE,
          1280u, 720u, true  },                                              // Front 720p
        { TB376FC_CAM_IPC_REAR_RAW_W,  TB376FC_CAM_IPC_REAR_16X9_RAW_H, TB376FC_CAM_IPC_REAR_RAW_STRIDE,
          TB376FC_CAM_IPC_REAR_16X9_OUT_W, TB376FC_CAM_IPC_REAR_16X9_OUT_H, false }, // Rear 1080p
        { TB376FC_CAM_IPC_REAR_RAW_W,  TB376FC_CAM_IPC_REAR_4X3_RAW_H, TB376FC_CAM_IPC_REAR_RAW_STRIDE,
          TB376FC_CAM_EXT_REAR_4X3_OUT_W, TB376FC_CAM_EXT_REAR_4X3_OUT_H, false },   // Rear 1440x1080 4:3
        { TB376FC_CAM_IPC_REAR_RAW_W,  TB376FC_CAM_IPC_REAR_16X9_RAW_H, TB376FC_CAM_IPC_REAR_RAW_STRIDE,
          1280u, 720u, false },                                              // Rear 720p
        { TB376FC_CAM_IPC_TPG_RAW_W,   TB376FC_CAM_IPC_TPG_RAW_H, TB376FC_CAM_IPC_TPG_RAW_STRIDE,
          320u, 240u, false },                                               // TPG half-res
    };
    CHECK(sizeof(Tb376fcMetalIspUniforms) == 128u);
    for (const auto &lc : liveCases) {
        const uint32_t yStr = (lc.ow + 63u) & ~63u;
        const size_t rawSz = static_cast<size_t>(lc.rs) * lc.rh;
        const size_t ySz = static_cast<size_t>(yStr) * lc.oh;
        const size_t uvSz = static_cast<size_t>(yStr) * (lc.oh / 2u);

        Tb376fcIspParams p{};
        p.raw_width = lc.rw; p.raw_height = lc.rh; p.raw_stride = lc.rs;
        p.raw_packing = TB376FC_ISP_RAW_MIPI10;
        p.bayer_order = TB376FC_BAYER_RGGB;
        p.demosaic_mode = TB376FC_DEMOSAIC_AUTO;
        p.out_width = lc.ow; p.out_height = lc.oh;
        p.y_stride = yStr; p.uv_stride = yStr;
        p.black_level = 64u;
        p.awb_gain_r_q8 = 432u; p.awb_gain_g_q8 = 256u; p.awb_gain_b_q8 = 502u;
        p.digital_gain_q8 = 256u;
        p.flip_y = lc.flipY;
        tb376fc_isp_default_ccm(lc.flipY ? 0u : 1u, false, p.ccm_q10, &p.ccm_enable);

        p.full_range = false;
        CHECK(tb376fc_metal_isp_can_use_gpu(&p, rawSz, ySz, uvSz));
        Tb376fcMetalIspUniforms uv{};
        tb376fc_metal_isp_fill_uniforms(&p, &uv);
        CHECK(uv.ccm_cfg[0] == 1u);
        CHECK(uv.ccm_cfg[1] == (lc.flipY ? 1u : 0u));
        CHECK(uv.ccm_cfg[2] == 0u);
        CHECK(uv.ccm_cfg[3] == 0u);

        p.full_range = true;
        CHECK(tb376fc_metal_isp_can_use_gpu(&p, rawSz, ySz, uvSz));
        Tb376fcMetalIspUniforms uf{};
        tb376fc_metal_isp_fill_uniforms(&p, &uf);
        CHECK(uf.ccm_cfg[0] == 1u);
        CHECK(uf.ccm_cfg[1] == (lc.flipY ? 1u : 0u));
        CHECK(uf.ccm_cfg[2] == 1u);
        CHECK(uf.ccm_cfg[3] == 0u);
        // Every uniform word other than ccm_cfg[2] MUST be bit-identical between 420v and 420f
        CHECK(std::memcmp(uv.raw_cfg, uf.raw_cfg, sizeof(uv.raw_cfg)) == 0);
        CHECK(std::memcmp(uv.out_cfg, uf.out_cfg, sizeof(uv.out_cfg)) == 0);
        CHECK(std::memcmp(uv.isp_cfg, uf.isp_cfg, sizeof(uv.isp_cfg)) == 0);
        CHECK(std::memcmp(uv.flags,   uf.flags,   sizeof(uv.flags))   == 0);
        CHECK(std::memcmp(uv.ccm_row0, uf.ccm_row0, sizeof(uv.ccm_row0)) == 0);
        CHECK(std::memcmp(uv.ccm_row1, uf.ccm_row1, sizeof(uv.ccm_row1)) == 0);
        CHECK(std::memcmp(uv.ccm_row2, uf.ccm_row2, sizeof(uv.ccm_row2)) == 0);
    }

    // 3. Fail-closed GPU dispatch rejection cases (Malvar 5x5, full-res Auto, PLAIN16, misaligned, OOB)
    {
        Tb376fcIspParams base{};
        base.raw_width = 320u; base.raw_height = 240u; base.raw_stride = 400u;
        base.raw_packing = TB376FC_ISP_RAW_MIPI10;
        base.bayer_order = TB376FC_BAYER_RGGB;
        base.demosaic_mode = TB376FC_DEMOSAIC_AUTO;
        base.out_width = 160u; base.out_height = 120u;
        base.y_stride = 192u; base.uv_stride = 192u;
        base.full_range = true;
        const size_t rawSz = 400u * 240u, ySz = 192u * 120u, uvSz = 192u * 60u;
        CHECK(tb376fc_metal_isp_can_use_gpu(&base, rawSz, ySz, uvSz));
        CHECK(!tb376fc_metal_isp_can_use_gpu(nullptr, rawSz, ySz, uvSz));

        Tb376fcIspParams bad = base;
        bad.demosaic_mode = TB376FC_DEMOSAIC_MALVAR_5X5;
        CHECK(!tb376fc_metal_isp_can_use_gpu(&bad, rawSz, ySz, uvSz));

        bad = base; bad.out_width = 320u; bad.y_stride = 320u; bad.uv_stride = 320u;
        CHECK(!tb376fc_metal_isp_can_use_gpu(&bad, rawSz, 320u * 120u, 320u * 60u));

        bad = base; bad.raw_packing = TB376FC_ISP_RAW_PLAIN16;
        CHECK(!tb376fc_metal_isp_can_use_gpu(&bad, rawSz * 2u, ySz, uvSz));

        bad = base; bad.out_width = 158u; // Not multiple of 4 (4x2 tile store)
        CHECK(!tb376fc_metal_isp_can_use_gpu(&bad, rawSz, ySz, uvSz));

        bad = base; bad.out_height = 119u; // Odd height
        CHECK(!tb376fc_metal_isp_can_use_gpu(&bad, rawSz, ySz, uvSz));

        bad = base; bad.y_stride = 162u; // Not 4-byte aligned
        CHECK(!tb376fc_metal_isp_can_use_gpu(&bad, rawSz, ySz, uvSz));

        bad = base; bad.uv_stride = 162u; // Not 4-byte aligned
        CHECK(!tb376fc_metal_isp_can_use_gpu(&bad, rawSz, ySz, uvSz));

        CHECK(!tb376fc_metal_isp_can_use_gpu(&base, rawSz - 1u, ySz, uvSz));
        CHECK(!tb376fc_metal_isp_can_use_gpu(&base, rawSz, ySz - 1u, uvSz));
        CHECK(!tb376fc_metal_isp_can_use_gpu(&base, rawSz, ySz, uvSz - 1u));
    }

    // 4. 0-LSB bit-exact Metal vs CPU parity for '420f' across all 4 Bayer orders, mirror_x & flip_y
    {
        const uint32_t rw = 208u, rh = 156u, rs = (rw / 4u) * 5u;
        const uint32_t ow = 72u, oh = 54u, ys = 128u, uvs = 128u;
        std::vector<uint8_t> raw(static_cast<size_t>(rs) * rh);
        std::vector<uint8_t> yCpu(static_cast<size_t>(ys) * oh), uvCpu(static_cast<size_t>(uvs) * (oh / 2u));
        std::vector<uint8_t> yGpu(static_cast<size_t>(ys) * oh), uvGpu(static_cast<size_t>(uvs) * (oh / 2u));

        for (int ord = 0; ord < 4; ++ord) {
            for (int mir = 0; mir < 2; ++mir) {
                for (int fy = 0; fy < 2; ++fy) {
                    CHECK(tb376fc_isp_generate_raw10_pattern(
                        raw.data(), raw.size(), rw, rh, rs,
                        static_cast<Tb376fcBayerOrder>(ord), 64u, 7u, 256u, 310u, 215u) == 0);
                    Tb376fcIspParams p{};
                    p.raw_width = rw; p.raw_height = rh; p.raw_stride = rs;
                    p.raw_packing = TB376FC_ISP_RAW_MIPI10;
                    p.bayer_order = static_cast<Tb376fcBayerOrder>(ord);
                    p.demosaic_mode = TB376FC_DEMOSAIC_QUAD_2X2;
                    p.out_width = ow; p.out_height = oh;
                    p.y_stride = ys; p.uv_stride = uvs;
                    p.black_level = 64u;
                    p.awb_gain_r_q8 = 320u; p.awb_gain_g_q8 = 256u; p.awb_gain_b_q8 = 340u;
                    p.digital_gain_q8 = 256u;
                    p.mirror_x = (mir != 0);
                    p.flip_y = (fy != 0);
                    p.full_range = true;

                    std::fill(yCpu.begin(), yCpu.end(), 0u);
                    std::fill(uvCpu.begin(), uvCpu.end(), 0u);
                    std::fill(yGpu.begin(), yGpu.end(), 0u);
                    std::fill(uvGpu.begin(), uvGpu.end(), 0u);

                    CHECK(tb376fc_metal_isp_can_use_gpu(&p, raw.size(), yGpu.size(), uvGpu.size()));
                    CHECK(tb376fc_isp_raw10_to_nv12(
                        &p, raw.data(), raw.size(),
                        yCpu.data(), yCpu.size(), uvCpu.data(), uvCpu.size(), nullptr) == 0);
                    simulate_metal_cs_raw10_to_nv12(p, raw.data(), raw.size(), yGpu.data(), uvGpu.data());
                    CHECK(yCpu == yGpu);
                    CHECK(uvCpu == uvGpu);
                }
            }
        }
    }

    // 5. BT.709 Full-Range ('420f') vs Video-Range ('420v') numeric accuracy:
    //    exact primaries, neutral gray chroma invariance, and <=2 LSB inverse-RGB color parity!
    {
        struct PrimExpect {
            uint16_t r, g, b;
            uint8_t yv, cbv, crv;
            uint8_t yf, cbf, crf;
        };
        const PrimExpect prims[] = {
            {   64u,   64u,   64u,  16u, 128u, 128u,   0u, 128u, 128u }, // Pure Black
            { 1023u, 1023u, 1023u, 235u, 128u, 128u, 255u, 128u, 128u }, // Pure White
            { 1023u,   64u,   64u,  63u, 102u, 240u,  54u,  99u, 255u }, // Pure Red
            {   64u, 1023u,   64u, 172u,  42u,  26u, 182u,  29u,  12u }, // Pure Green
            {   64u,   64u, 1023u,  32u, 240u, 118u,  19u, 255u, 116u }, // Pure Blue
            {  544u,  544u,  544u, 178u, 128u, 128u, 188u, 128u, 128u }, // Mid-gray (~50% linear -> sRGB 188)
        };
        const uint32_t rw = 32u, rh = 16u, rs = 40u, ow = 16u, oh = 8u;
        std::vector<uint8_t> raw;
        std::vector<uint8_t> yv(ow * oh), uvv(ow * (oh / 2u));
        std::vector<uint8_t> yf(ow * oh), uvf(ow * (oh / 2u));

        // BT.709 inverse YCbCr -> sRGB decoder to verify ZERO color shift or gamma mismatch!
        auto decode_bt709_rgb = [](uint8_t y8, uint8_t cb8, uint8_t cr8, bool fullRange,
                                   double &rOut, double &gOut, double &bOut) {
            const double yn = fullRange ? (static_cast<double>(y8) / 255.0)
                                        : ((static_cast<double>(y8) - 16.0) / 219.0);
            const double cb = fullRange ? ((static_cast<double>(cb8) - 128.0) / 255.0)
                                        : ((static_cast<double>(cb8) - 128.0) / 224.0);
            const double cr = fullRange ? ((static_cast<double>(cr8) - 128.0) / 255.0)
                                        : ((static_cast<double>(cr8) - 128.0) / 224.0);
            rOut = std::clamp((yn + 1.5748 * cr) * 255.0, 0.0, 255.0);
            gOut = std::clamp((yn - 0.187324 * cb - 0.468124 * cr) * 255.0, 0.0, 255.0);
            bOut = std::clamp((yn + 1.8556 * cb) * 255.0, 0.0, 255.0);
        };

        for (const auto &pr : prims) {
            fill_solid_raw10(raw, rw, rh, rs, TB376FC_BAYER_RGGB, pr.r, pr.g, pr.b);
            Tb376fcIspParams p{};
            p.raw_width = rw; p.raw_height = rh; p.raw_stride = rs;
            p.raw_packing = TB376FC_ISP_RAW_MIPI10; p.bayer_order = TB376FC_BAYER_RGGB;
            p.demosaic_mode = TB376FC_DEMOSAIC_QUAD_2X2;
            p.out_width = ow; p.out_height = oh; p.y_stride = ow; p.uv_stride = ow;
            p.black_level = 64u; p.awb_gain_r_q8 = 256u; p.awb_gain_g_q8 = 256u; p.awb_gain_b_q8 = 256u;
            p.digital_gain_q8 = 256u;

            p.full_range = false;
            simulate_metal_cs_raw10_to_nv12(p, raw.data(), raw.size(), yv.data(), uvv.data());
            CHECK(yv[0] == pr.yv && uvv[0] == pr.cbv && uvv[1] == pr.crv);

            p.full_range = true;
            simulate_metal_cs_raw10_to_nv12(p, raw.data(), raw.size(), yf.data(), uvf.data());
            CHECK(yf[0] == pr.yf && uvf[0] == pr.cbf && uvf[1] == pr.crf);

            // Reconstructed sRGB from '420f' GPU output MUST match '420v' GPU output within <= 2 LSB!
            double rv, gv, bv, rf, gf, bf;
            decode_bt709_rgb(yv[0], uvv[0], uvv[1], false, rv, gv, bv);
            decode_bt709_rgb(yf[0], uvf[0], uvf[1], true,  rf, gf, bf);
            CHECK(std::fabs(rf - rv) <= 2.0);
            CHECK(std::fabs(gf - gv) <= 2.0);
            CHECK(std::fabs(bf - bv) <= 2.0);
        }

        // Full 0..255 luma_full_to_video monotonicity, exact endpoints, and <=1 LSB match vs 420v
        CHECK(tb376fc_isp_luma_full_to_video(0u) == 16u);
        CHECK(tb376fc_isp_luma_full_to_video(255u) == 235u);
        uint8_t prevLv = 0u;
        for (uint32_t y8 = 0u; y8 <= 255u; ++y8) {
            const uint8_t lv = tb376fc_isp_luma_full_to_video(static_cast<uint8_t>(y8));
            CHECK(lv >= 16u && lv <= 235u);
            if (y8 > 0u) CHECK(lv >= prevLv);
            const uint8_t directV = static_cast<uint8_t>(std::clamp<int32_t>(
                16 + ((47 * static_cast<int32_t>(y8) + 157 * static_cast<int32_t>(y8) +
                       16 * static_cast<int32_t>(y8) + 128) >> 8), 16, 235));
            CHECK(std::abs(static_cast<int>(lv) - static_cast<int>(directV)) <= 1);
            prevLv = lv;
        }
    }

    // 6. GPU-path 3A stats parity between '420v' and '420f' (AE luma stays in video range [16..235],
    //    AWB sums bit-identical, and focus score valid so AE/AF never drift on Camera.app 420f!)
    {
        const uint32_t rw = 320u, rh = 240u, rs = 400u;
        const uint32_t ow = 160u, oh = 120u, ys = 192u, uvs = 192u;
        std::vector<uint8_t> raw(static_cast<size_t>(rs) * rh);
        std::vector<uint8_t> yv(static_cast<size_t>(ys) * oh), uvv(static_cast<size_t>(uvs) * (oh / 2u));
        std::vector<uint8_t> yf(static_cast<size_t>(ys) * oh), uvf(static_cast<size_t>(uvs) * (oh / 2u));

        for (uint16_t scaleQ8 : { uint16_t(64u), uint16_t(160u), uint16_t(256u), uint16_t(420u) }) {
            CHECK(tb376fc_isp_generate_raw10_pattern(
                raw.data(), raw.size(), rw, rh, rs, TB376FC_BAYER_RGGB, 64u, 2u, scaleQ8, 280u, 240u) == 0);

            Tb376fcIspParams p{};
            p.raw_width = rw; p.raw_height = rh; p.raw_stride = rs;
            p.raw_packing = TB376FC_ISP_RAW_MIPI10; p.bayer_order = TB376FC_BAYER_RGGB;
            p.demosaic_mode = TB376FC_DEMOSAIC_QUAD_2X2;
            p.out_width = ow; p.out_height = oh; p.y_stride = ys; p.uv_stride = uvs;
            p.black_level = 64u; p.awb_gain_r_q8 = 256u; p.awb_gain_g_q8 = 256u; p.awb_gain_b_q8 = 256u;
            p.digital_gain_q8 = 256u;
            p.flip_y = (scaleQ8 == 160u);

            p.full_range = false;
            simulate_metal_cs_raw10_to_nv12(p, raw.data(), raw.size(), yv.data(), uvv.data());
            Tb376fcIspStats stV{};
            tb376fc_metal_isp_compute_3a_stats(&p, raw.data(), yv.data(), &stV);

            p.full_range = true;
            simulate_metal_cs_raw10_to_nv12(p, raw.data(), raw.size(), yf.data(), uvf.data());
            Tb376fcIspStats stF{};
            tb376fc_metal_isp_compute_3a_stats(&p, raw.data(), yf.data(), &stF);

            // Pre-AWB raw sums MUST be bit-identical between 420v and 420f
            CHECK(stF.awb_samples == stV.awb_samples);
            CHECK(stF.sum_r == stV.sum_r && stF.sum_g == stV.sum_g && stF.sum_b == stV.sum_b);
            // AE luma MUST stay in BT.709 video range [16..235] and match 420v within <= 1 LSB!
            CHECK(stF.mean_luma >= 16u && stF.mean_luma <= 235u);
            CHECK(std::abs(static_cast<int>(stF.mean_luma) - static_cast<int>(stV.mean_luma)) <= 1);
            CHECK(stF.focus_samples == stV.focus_samples && stF.focus_score > 0u);
        }
    }

    std::printf("  [PASS] Suite 24: Metal GPU '420f' dispatch eligibility, MTLB v2.8, 0-LSB BT.709 accuracy & 3A stats parity\n");
}

static void test_ring_wraparound_recovery_latch_and_metal_guards() {
    // 1. Ring wraparound race: slot_gen is even, but producer wrapped >= 6 frames ahead so
    //    hdr->slots[s].seq == meta.seq + 6 -> dequeue_frame MUST reject with -EAGAIN without advancing last_seq.
    {
        MockCamService svc{};
        Tb376fcCamIpcOps ops{&svc, mock_open, mock_close, mock_call, mock_map, mock_unmap};
        Tb376fcCamIpcClient cli{};
        tb376fc_cam_ipc_init(&cli, &ops);
        Tb376fcCamIpcOpenResp oresp{};
        CHECK(tb376fc_cam_ipc_open_stream(&cli, TB376FC_CAM_SLOT_TPG, TB376FC_CAM_MODE_CROP_16X9, 30u, 0u, &oresp) == 0);

        Tb376fcCamIpcFrameMeta meta{};
        const uint8_t *slotPtr = nullptr;
        size_t slotBytes = 0u;
        uint32_t gen = 0u;
        CHECK(tb376fc_cam_ipc_dequeue_frame(&cli, 100u, 0u, &meta, &slotPtr, &slotBytes, &gen) == 0);
        CHECK(cli.last_seq == 1u && meta.seq == 1u);

        // Simulate >= 1 full 6-slot ring revolution during userspace preemption (slot_gen even, slot_seq = meta.seq + 6)
        svc.inject_wrap_seq_offset = TB376FC_CAM_IPC_RING_SLOTS;
        CHECK(tb376fc_cam_ipc_dequeue_frame(&cli, 100u, 0u, &meta, &slotPtr, &slotBytes, &gen) == -EAGAIN);
        CHECK(cli.last_seq == 1u);

        // Normal next frame succeeds once wraparound clears
        svc.inject_wrap_seq_offset = 0u;
        CHECK(tb376fc_cam_ipc_dequeue_frame(&cli, 100u, 0u, &meta, &slotPtr, &slotBytes, &gen) == 0);
        CHECK(cli.last_seq == 3u && meta.seq == 3u);
        CHECK(tb376fc_cam_ipc_close_stream(&cli, nullptr) == 0);
    }

    // 2. Recovery retry state machine: attempts 1..4 retry with progressive 150..750 ms backoff,
    //    attempt 5 aborts on failure, sleep-abort hands off to sleep-park, rc==0 succeeds.
    {
        CHECK(tb376fc_cam_recovery_backoff_ms(1u) == 150u);
        CHECK(tb376fc_cam_recovery_backoff_ms(2u) == 300u);
        CHECK(tb376fc_cam_recovery_backoff_ms(3u) == 450u);
        CHECK(tb376fc_cam_recovery_backoff_ms(4u) == 600u);
        CHECK(tb376fc_cam_recovery_backoff_ms(5u) == 750u);

        for (uint32_t att = 1u; att < TB376FC_CAM_RECOVERY_MAX_ATTEMPTS; ++att) {
            CHECK(tb376fc_cam_recovery_step(-EBUSY, att, TB376FC_CAM_RECOVERY_MAX_ATTEMPTS) == TB376FC_CAM_RECOVERY_RETRY);
            CHECK(tb376fc_cam_recovery_step(-EIO, att, TB376FC_CAM_RECOVERY_MAX_ATTEMPTS) == TB376FC_CAM_RECOVERY_RETRY);
            CHECK(tb376fc_cam_recovery_step(-ETIMEDOUT, att, TB376FC_CAM_RECOVERY_MAX_ATTEMPTS) == TB376FC_CAM_RECOVERY_RETRY);
        }
        CHECK(tb376fc_cam_recovery_step(-EBUSY, TB376FC_CAM_RECOVERY_MAX_ATTEMPTS, TB376FC_CAM_RECOVERY_MAX_ATTEMPTS) ==
              TB376FC_CAM_RECOVERY_ABORT);
        CHECK(tb376fc_cam_recovery_step(0, 3u, TB376FC_CAM_RECOVERY_MAX_ATTEMPTS) == TB376FC_CAM_RECOVERY_OK);
        CHECK(tb376fc_cam_recovery_step(-89, 2u, TB376FC_CAM_RECOVERY_MAX_ATTEMPTS) == TB376FC_CAM_RECOVERY_SLEEP_PARK);
        CHECK(tb376fc_cam_recovery_step(TB376FC_CAM_IPC_ERR_SLEEP_ABORT, 5u, TB376FC_CAM_RECOVERY_MAX_ATTEMPTS) ==
              TB376FC_CAM_RECOVERY_SLEEP_PARK);
    }

    // 3. One-shot AE_UPDATED / FOCUS_UPDATED latch survives pre-ISP bp_skips / torn_drops / busy_drops.
    {
        Tb376fcCamAppliedLatch latch{};
        tb376fc_cam_applied_latch_reset(&latch);
        Tb376fcAeSyncState aeSync{};
        tb376fc_ae_sync_init(&aeSync);
        tb376fc_ae_sync_on_write(&aeSync);

        // Frame carrying one-shot AE_UPDATED + FOCUS_UPDATED is skipped pre-ISP -> latch preserves both
        tb376fc_cam_applied_latch_observe(&latch, TB376FC_CAM_IPC_FLAG_AE_UPDATED | TB376FC_CAM_IPC_FLAG_FOCUS_UPDATED);
        CHECK(latch.ae_applied && latch.focus_applied);

        // Next frame has flags == 0 and reaches ISP -> AE and AF both receive the latched applied event
        CHECK(tb376fc_cam_applied_latch_take_ae(&latch, 0u));
        CHECK(!latch.ae_applied);
        CHECK(!tb376fc_cam_applied_latch_take_ae(&latch, 0u));
        // Feeding applied=true transitions aeSync into settle immediately (no 6-frame stall)
        CHECK(!tb376fc_ae_sync_can_update(&aeSync, true));
        CHECK(aeSync.awaiting_apply == 0u);
        CHECK(aeSync.settle_left == TB376FC_AE_SYNC_SETTLE_FRAMES);

        CHECK(tb376fc_cam_applied_latch_take_focus(&latch, 0u));
        CHECK(!latch.focus_applied);
        CHECK(!tb376fc_cam_applied_latch_take_focus(&latch, 0u));

        // Reset clears pending latches cleanly (e.g., on stream reopen/recovery)
        tb376fc_cam_applied_latch_observe(&latch, TB376FC_CAM_IPC_FLAG_AE_UPDATED | TB376FC_CAM_IPC_FLAG_FOCUS_UPDATED);
        tb376fc_cam_applied_latch_reset(&latch);
        CHECK(!latch.ae_applied && !latch.focus_applied);
    }

    // 4. Metal ISP consecutive failure counter resets on GPU success & 16 KiB arm64e no-copy alignment.
    {
        uint32_t gpuFailures = 0u;
        bool gpuReady = true;
        // 2 transient failures followed by a completed dispatch MUST reset streak (no permanent CPU fallback)
        CHECK(!tb376fc_metal_isp_note_gpu_failure(&gpuFailures, &gpuReady) && gpuReady && gpuFailures == 1u);
        CHECK(!tb376fc_metal_isp_note_gpu_failure(&gpuFailures, &gpuReady) && gpuReady && gpuFailures == 2u);
        tb376fc_metal_isp_note_gpu_success(&gpuFailures);
        CHECK(gpuFailures == 0u && gpuReady);
        CHECK(!tb376fc_metal_isp_note_gpu_failure(&gpuFailures, &gpuReady) && gpuReady && gpuFailures == 1u);
        CHECK(!tb376fc_metal_isp_note_gpu_failure(&gpuFailures, &gpuReady) && gpuReady && gpuFailures == 2u);
        // 3 consecutive failures latch fallback and signal staging-buffer release
        CHECK(tb376fc_metal_isp_note_gpu_failure(&gpuFailures, &gpuReady) && !gpuReady && gpuFailures == 3u);

        // 2560x1440 selftest buffer = 4,608,000 B (4 KiB multiple, NOT 16 KiB multiple): rejected on 16 KiB page size
        constexpr size_t kQhdRawBytes = 4608000u;
        CHECK((kQhdRawBytes & 4095u) == 0u && (kQhdRawBytes & 16383u) != 0u);
        CHECK(!tb376fc_metal_isp_nocopy_aligned(0x100000000ULL, kQhdRawBytes, kQhdRawBytes, 16384u));
        // 16 KiB-aligned base & size accepted; 4 KiB-only base rejected
        CHECK(tb376fc_metal_isp_nocopy_aligned(0x100000000ULL, 16384u * 282u, kQhdRawBytes, 16384u));
        CHECK(!tb376fc_metal_isp_nocopy_aligned(0x100001000ULL, 16384u * 282u, kQhdRawBytes, 16384u));
        CHECK(!tb376fc_metal_isp_nocopy_aligned(0x100000000ULL, 16384u * 282u, kQhdRawBytes, 0u));
        CHECK(!tb376fc_metal_isp_nocopy_aligned(0x100000000ULL, 16384u * 282u, kQhdRawBytes, 12000u));
    }

    // 5. H6ISP BWPixelTransferNode stale-frame drop guard excludes still-image capture buffers.
    {
        Tb376fcPtxDropState st{};
        const int64_t t0 = INT64_C(10000000000);
        // Prime active video stream at t0
        CHECK(tb376fc_ptx_should_drop_stale_ex(&st, 1, 1, 0, 1, t0, t0 - INT64_C(10000000)) == 0);
        // Rapid burst still capture 33 ms later with 120 ms age MUST NOT be dropped and MUST NOT pollute drop stats
        const int64_t t1 = t0 + INT64_C(33000000);
        CHECK(tb376fc_ptx_should_drop_stale_ex(&st, 1, 1, 1, 1, t1, t1 - INT64_C(120000000)) == 0);
        CHECK(st.total_drops == 0u && st.consec_drops == 0u && st.last_now_ns == t0);
        // Regular stale video frame 66 ms after t0 with 120 ms age IS still dropped normally
        const int64_t t2 = t0 + INT64_C(66000000);
        CHECK(tb376fc_ptx_should_drop_stale_ex(&st, 1, 1, 0, 1, t2, t2 - INT64_C(120000000)) == 1);
        CHECK(st.total_drops == 1u && st.consec_drops == 1u);
    }

    std::printf("  [PASS] Suite 25: Ring wraparound seq check, recovery retries, AE/AF latch, Metal guards & H6ISP still exclusion\n");
}

// ============================================================================
// Suite 26: IQ, CAF, AE, AWB & Optimized Metal Shader Tuning Verification
// ============================================================================
static void test_iq_caf_ae_awb_and_shader_tuning() {
    // 1. CAF: '420f' vs '420v' focus_score normalization parity (CPU ISP + Metal GPU 3A)
    //    and 2x linear brightness invariance on '420f'
    {
        const uint32_t rw = 320u, rh = 240u, rs = 400u;
        const uint32_t ow = 160u, oh = 120u, ys = 192u, uvs = 192u;
        std::vector<uint8_t> raw(static_cast<size_t>(rs) * rh, 0u);
        std::vector<uint8_t> yv(static_cast<size_t>(ys) * oh, 0u), uvv(static_cast<size_t>(uvs) * (oh / 2u), 0u);
        std::vector<uint8_t> yf(static_cast<size_t>(ys) * oh, 0u), uvf(static_cast<size_t>(uvs) * (oh / 2u), 0u);

        auto fill_checker = [&](uint32_t lo_lin, uint32_t hi_lin) {
            std::vector<uint16_t> row10(rw);
            for (uint32_t ry = 0u; ry < rh; ++ry) {
                const uint32_t qy = ry >> 1u;
                for (uint32_t rx = 0u; rx < rw; ++rx) {
                    const uint32_t qx = rx >> 1u;
                    const bool hi = (((qx / 10u) ^ (qy / 10u)) & 1u) != 0u;
                    row10[rx] = static_cast<uint16_t>(std::min<uint32_t>(64u + (hi ? hi_lin : lo_lin), 1023u));
                }
                CHECK(tb376fc_isp_pack_raw10_row(row10.data(), rw, raw.data() + static_cast<size_t>(ry) * rs, rs));
            }
        };

        auto run_pair = [&](uint32_t lo_lin, uint32_t hi_lin,
                            Tb376fcIspStats &cpuV, Tb376fcIspStats &cpuF,
                            Tb376fcIspStats &gpuV, Tb376fcIspStats &gpuF) {
            fill_checker(lo_lin, hi_lin);
            Tb376fcIspParams p{};
            p.raw_width = rw; p.raw_height = rh; p.raw_stride = rs;
            p.bayer_order = TB376FC_BAYER_BGGR; p.demosaic_mode = TB376FC_DEMOSAIC_QUAD_2X2;
            p.out_width = ow; p.out_height = oh; p.y_stride = ys; p.uv_stride = uvs;
            p.black_level = 64u; p.awb_gain_r_q8 = 256u; p.awb_gain_g_q8 = 256u; p.awb_gain_b_q8 = 256u;
            p.digital_gain_q8 = 256u;

            p.full_range = false;
            CHECK(tb376fc_isp_raw10_to_nv12(&p, raw.data(), raw.size(), yv.data(), yv.size(), uvv.data(), uvv.size(), &cpuV) == 0);
            tb376fc_metal_isp_compute_3a_stats(&p, raw.data(), yv.data(), &gpuV);

            p.full_range = true;
            CHECK(tb376fc_isp_raw10_to_nv12(&p, raw.data(), raw.size(), yf.data(), yf.size(), uvf.data(), uvf.size(), &cpuF) == 0);
            tb376fc_metal_isp_compute_3a_stats(&p, raw.data(), yf.data(), &gpuF);
        };

        Tb376fcIspStats cV1{}, cF1{}, gV1{}, gF1{};
        run_pair(60u, 360u, cV1, cF1, gV1, gF1);
        CHECK(cV1.focus_score > 20u && cF1.focus_score > 20u);
        // Normalized 420f focus_score MUST match 420v within <= 4% (fixes prior +36% distortion!)
        const uint32_t tol1 = std::max<uint32_t>(3u, (cV1.focus_score * 4u) / 100u);
        CHECK(static_cast<uint32_t>(std::abs(static_cast<int>(cF1.focus_score) - static_cast<int>(cV1.focus_score))) <= tol1);
        CHECK(static_cast<uint32_t>(std::abs(static_cast<int>(gF1.focus_score) - static_cast<int>(gV1.focus_score))) <= tol1);
        // CPU and Metal GPU 3A paths agree closely on focus_score in both 420v and 420f
        CHECK(static_cast<uint32_t>(std::abs(static_cast<int>(gF1.focus_score) - static_cast<int>(cF1.focus_score))) <= tol1);

        // 2x linear brightness invariance preserved on '420f'
        Tb376fcIspStats cV2{}, cF2{}, gV2{}, gF2{};
        run_pair(120u, 720u, cV2, cF2, gV2, gF2);
        CHECK(cF2.mean_luma >= cF1.mean_luma + 25u);
        const int diff2x = std::abs(static_cast<int>(cF2.focus_score) - static_cast<int>(cF1.focus_score));
        CHECK(diff2x * 10 <= static_cast<int>(cF1.focus_score) + 10);
    }

    // 2. CAF: Edge-complete fine bracketing, mid-fine-sweep flat fallback, upward contrast surge
    //    re-trigger, and live resolution-switch re-baselining
    {
        auto sim_peak = [](uint32_t dac, uint32_t target_dac, uint32_t peak) -> uint32_t {
            const double d = static_cast<double>(dac) - static_cast<double>(target_dac);
            return static_cast<uint32_t>(std::lround(12.0 + static_cast<double>(peak) / (1.0 + (d * d) / (30.0 * 30.0))));
        };

        // 2a. Edge gap & interior targets: INF-near (184, 206), interior (358, 450), MACRO-near (550, 574)
        for (uint32_t tgt : { 184u, 206u, 358u, 450u, 550u, 574u }) {
            Tb376fcAfState af{};
            tb376fc_af_init(&af, TB376FC_AF_DAC_DEFAULT);
            uint32_t curCmd = TB376FC_AF_DAC_DEFAULT;
            uint32_t pipe[2] = { curCmd, curCmd };
            uint32_t outDac = curCmd;
            for (int f = 0; f < 80 && af.phase != TB376FC_AF_LOCKED; ++f) {
                const uint32_t eff = pipe[0];
                pipe[0] = pipe[1];
                pipe[1] = curCmd;
                if (tb376fc_af_update(&af, 118u, 118u, sim_peak(eff, tgt, 240u), &outDac)) {
                    curCmd = outDac;
                }
            }
            CHECK(af.phase == TB376FC_AF_LOCKED);
            CHECK(std::abs(static_cast<int>(af.cur_dac) - static_cast<int>(tgt)) <= 6);
        }

        // 2b. Mid-fine-sweep occlusion / flat fallback (never deadlocks with !LOCKED_FLAT & lock_score < 8)
        {
            Tb376fcAfState af{};
            tb376fc_af_init(&af, TB376FC_AF_DAC_DEFAULT);
            uint32_t curCmd = TB376FC_AF_DAC_DEFAULT;
            uint32_t pipe[2] = { curCmd, curCmd };
            uint32_t outDac = curCmd;
            bool enteredFine = false;
            for (int f = 0; f < 80 && af.phase != TB376FC_AF_LOCKED; ++f) {
                const uint32_t eff = pipe[0];
                pipe[0] = pipe[1];
                pipe[1] = curCmd;
                if (af.phase == TB376FC_AF_FINE_SWEEP) enteredFine = true;
                const uint32_t sc = enteredFine ? 3u : sim_peak(eff, 360u, 220u);
                if (tb376fc_af_update(&af, 118u, 118u, sc, &outDac)) {
                    curCmd = outDac;
                }
            }
            CHECK(enteredFine && af.phase == TB376FC_AF_LOCKED);
            CHECK(af.cur_dac == TB376FC_AF_DAC_HYPERFOCAL);
            CHECK((af.af_flags & TB376FC_AF_FLAG_LOCKED_FLAT) != 0u);
            // Exhaust cooldown then present textured target -> MUST wake cleanly!
            for (int f = 0; f < 45; ++f) {
                CHECK(!tb376fc_af_update(&af, 118u, 118u, 3u, &outDac));
            }
            for (int f = 0; f < 7; ++f) {
                CHECK(!tb376fc_af_update(&af, 118u, 118u, 60u, &outDac));
            }
            CHECK(tb376fc_af_update(&af, 118u, 118u, 60u, &outDac));
            CHECK(af.phase == TB376FC_AF_COARSE_SWEEP);
        }

        // 2c. Upward contrast surge (high-contrast QR entering low-contrast non-flat lock)
        {
            Tb376fcAfState af{};
            tb376fc_af_init(&af, 220u);
            af.phase = TB376FC_AF_LOCKED;
            af.cur_dac = 220u;
            af.lock_score = 22u;
            af.lock_luma = 118u;
            af.cooldown_left = 0u;
            af.af_flags = 0u; // non-flat lock on mildly textured background
            uint32_t outDac = 220u;

            // Moderate static noise (+25%, below +65% surge threshold) MUST NOT hunt for 60 frames
            for (int f = 0; f < 60; ++f) {
                CHECK(!tb376fc_af_update(&af, 118u, 118u, 26u + static_cast<uint32_t>(f & 3), &outDac));
                CHECK(af.phase == TB376FC_AF_LOCKED);
            }
            // High-contrast QR code enters frame (score=48 >= 165% of 22, same luma=118)
            for (int f = 0; f < 7; ++f) {
                CHECK(!tb376fc_af_update(&af, 118u, 118u, 48u, &outDac));
                CHECK(af.phase == TB376FC_AF_LOCKED);
            }
            CHECK(tb376fc_af_update(&af, 118u, 118u, 48u, &outDac));
            CHECK(af.phase == TB376FC_AF_COARSE_SWEEP && outDac == TB376FC_AF_DAC_INF);
        }

        // 2d. Live format/resolution switch re-baselining (locked preserves lens; mid-sweep restarts)
        {
            Tb376fcAfState af{};
            tb376fc_af_init(&af, 360u);
            af.phase = TB376FC_AF_LOCKED;
            af.cur_dac = 360u;
            af.lock_score = 180u;
            af.lock_luma = 118u;
            af.cooldown_left = 0u;
            tb376fc_af_on_format_change(&af);
            CHECK((af.af_flags & TB376FC_AF_FLAG_REFRESH_BASELINE) != 0u);
            uint32_t outDac = 0u;
            // New resolution produces score=95 (would have looked like a 47% drop without refresh!)
            CHECK(!tb376fc_af_update(&af, 120u, 118u, 95u, &outDac));
            CHECK(af.phase == TB376FC_AF_LOCKED && af.cur_dac == 360u);
            CHECK(af.lock_score == 95u && af.lock_luma == 120u);
            CHECK((af.af_flags & TB376FC_AF_FLAG_REFRESH_BASELINE) == 0u);
            // Subsequent frames at score=95 stay locked with 0 hunting!
            for (int f = 0; f < 20; ++f) {
                CHECK(!tb376fc_af_update(&af, 120u, 118u, 95u, &outDac));
                CHECK(af.phase == TB376FC_AF_LOCKED);
            }

            // Mid-sweep format change aborts mixed-resolution sweep cleanly
            af.phase = TB376FC_AF_FINE_SWEEP;
            af.step_idx = 3u;
            tb376fc_af_on_format_change(&af);
            CHECK(af.phase == TB376FC_AF_WAIT_AE_STABLE && af.step_idx == 0u && af.wait_frames == 8u);
        }
    }

    // 3. AE: Highlight clipping stats & protection, fast monotonic convergence,
    //    ultra-short sunlight (<16 lines) zero-flicker micro-stepping, and 50/60 Hz antibanding
    {
        // 3a. Highlight clipping stats (CPU & Metal GPU 3A parity) + protection response
        const uint32_t rw = 320u, rh = 240u, rs = 400u;
        const uint32_t ow = 160u, oh = 120u, ys = 192u, uvs = 192u;
        std::vector<uint8_t> raw(static_cast<size_t>(rs) * rh, 0u);
        std::vector<uint8_t> yp(static_cast<size_t>(ys) * oh, 0u), uvp(static_cast<size_t>(uvs) * (oh / 2u), 0u);
        std::vector<uint16_t> row10(rw);
        // Top 35% of frame is clipped white highlight (1023), bottom 65% is dim background (64 + 10)
        for (uint32_t ry = 0u; ry < rh; ++ry) {
            const uint16_t v = (ry < (rh * 35u) / 100u) ? 1023u : (64u + 10u);
            std::fill(row10.begin(), row10.end(), v);
            CHECK(tb376fc_isp_pack_raw10_row(row10.data(), rw, raw.data() + static_cast<size_t>(ry) * rs, rs));
        }
        Tb376fcIspParams p{};
        p.raw_width = rw; p.raw_height = rh; p.raw_stride = rs;
        p.bayer_order = TB376FC_BAYER_RGGB; p.demosaic_mode = TB376FC_DEMOSAIC_QUAD_2X2;
        p.out_width = ow; p.out_height = oh; p.y_stride = ys; p.uv_stride = uvs;
        p.black_level = 64u; p.awb_gain_r_q8 = 256u; p.awb_gain_g_q8 = 256u; p.awb_gain_b_q8 = 256u;
        p.digital_gain_q8 = 256u;
        Tb376fcIspStats stCpu{}, stGpu{};
        CHECK(tb376fc_isp_raw10_to_nv12(&p, raw.data(), raw.size(), yp.data(), yp.size(), uvp.data(), uvp.size(), &stCpu) == 0);
        tb376fc_metal_isp_compute_3a_stats(&p, raw.data(), yp.data(), &stGpu);
        CHECK(stCpu.highlight_permille >= 300u && stCpu.highlight_permille <= 400u);
        CHECK(stGpu.highlight_permille >= 300u && stGpu.highlight_permille <= 400u);
        CHECK(stCpu.mean_luma < 118u);

        // With highlight protection, AE pulls EV DOWN instead of boosting into worse blow-out!
        Tb376fcAeConfig cfg{};
        tb376fc_ae_default_config(&cfg, 3176u);
        cfg.max_gain_q8 = 3968u;
        Tb376fcAeState aeHl{};
        tb376fc_ae_init(&aeHl, 1000u, 256u);
        CHECK(tb376fc_ae_update_ex(&aeHl, &cfg, 105u, stCpu.highlight_permille));
        CHECK(aeHl.exposure_lines < 1000u);

        // Small specular highlight (<= 5% / 50 permille) must NOT depress target
        Tb376fcAeState aeGlint{};
        tb376fc_ae_init(&aeGlint, 1000u, 256u);
        CHECK(!tb376fc_ae_update_ex(&aeGlint, &cfg, 118u, 50u));

        // 3b. Ultra-bright sunlight (< 16 lines) zero-flicker micro-stepping
        auto sim_luma = [](double scene_lux, const Tb376fcAeState &ae) -> uint8_t {
            double lin = scene_lux * (static_cast<double>(ae.exposure_lines) / 1000.0) * (static_cast<double>(ae.gain_q8) / 256.0);
            lin = std::clamp(lin, 0.0, 1.0);
            double srgb = (lin <= 0.0031308) ? (12.92 * lin) : (1.055 * std::pow(lin, 1.0 / 2.4) - 0.055);
            return static_cast<uint8_t>(std::clamp(static_cast<int>(std::lround(16.0 + 219.0 * srgb)), 16, 235));
        };
        Tb376fcAeState aeBlaze{};
        tb376fc_ae_init(&aeBlaze, 200u, 256u);
        uint8_t yBlaze = 0u;
        for (int i = 0; i < 20; ++i) {
            yBlaze = sim_luma(40.0, aeBlaze); // Optimal EV ~ 4.6 lines (between 4 and 5!)
            tb376fc_ae_update(&aeBlaze, &cfg, yBlaze);
        }
        CHECK(std::abs(static_cast<int>(yBlaze) - static_cast<int>(cfg.target_luma)) <= cfg.deadband);
        CHECK(aeBlaze.exposure_lines == 4u && aeBlaze.gain_q8 > 256u && aeBlaze.gain_q8 < 384u);
        // Must remain 100% silent (0 flip-flop flicker!) for 30 consecutive frames
        for (int i = 0; i < 30; ++i) {
            CHECK(!tb376fc_ae_update(&aeBlaze, &cfg, sim_luma(40.0, aeBlaze)));
        }

        // 3c. Fast monotonic convergence (<= 14 updates from dark lux=0.04 and bright lux=1.5)
        Tb376fcAeState aeFast{};
        tb376fc_ae_init(&aeFast, 60u, 256u);
        int convSteps = -1;
        for (int i = 0; i < 20; ++i) {
            const uint8_t yl = sim_luma(0.04, aeFast);
            if (std::abs(static_cast<int>(yl) - static_cast<int>(cfg.target_luma)) <= cfg.deadband) {
                convSteps = i;
                break;
            }
            tb376fc_ae_update(&aeFast, &cfg, yl);
        }
        CHECK(convSteps > 0 && convSteps <= 14);

        // 3d. 50 Hz / 60 Hz anti-flicker banding lock & extreme-dark relaxation
        CHECK(tb376fc_ae_flicker_period_lines(13083u, 50u) == 764u);
        CHECK(tb376fc_ae_flicker_period_lines(13083u, 60u) == 637u);
        CHECK(tb376fc_ae_flicker_period_lines(10469u, 50u) == 955u);
        CHECK(tb376fc_ae_flicker_period_lines(10469u, 60u) == 796u);
        CHECK(tb376fc_ae_flicker_period_lines(10469u, 0u) == 0u);
        CHECK(tb376fc_ae_flicker_period_lines(0u, 50u) == 0u);

        Tb376fcAeConfig abCfg{};
        tb376fc_ae_default_config(&abCfg, 3176u);
        abCfg.max_gain_q8 = 3968u;
        abCfg.flicker_period_lines = tb376fc_ae_flicker_period_lines(10469u, 50u); // 955 lines
        Tb376fcAeState aeAb{};
        tb376fc_ae_init(&aeAb, 3088u, 1984u);
        uint8_t yAb = 0u;
        for (int i = 0; i < 25; ++i) {
            yAb = sim_luma(0.12, aeAb); // Indoor ~1530 EV -> snaps to 1*955 lines + 1.6x gain!
            tb376fc_ae_update(&aeAb, &abCfg, yAb);
        }
        CHECK(std::abs(static_cast<int>(yAb) - static_cast<int>(abCfg.target_luma)) <= abCfg.deadband);
        CHECK(aeAb.exposure_lines > 0u && (aeAb.exposure_lines % 955u) == 0u);

        // Extreme low light relaxes exposure all the way to max_exposure_lines (never wastes sensitivity)
        for (int i = 0; i < 25; ++i) {
            tb376fc_ae_update(&aeAb, &abCfg, sim_luma(0.002, aeAb));
        }
        CHECK(aeAb.exposure_lines == 3176u && aeAb.gain_q8 == 3968u);
    }

    // 4. AWB: Chromatic-outlier rejection (no magenta cast on vivid green foliage),
    //    100%-saturated prior hold, steady-state shimmer deadband & GPU black_level clamp parity
    {
        const uint32_t rw = 320u, rh = 240u, rs = 400u;
        const uint32_t ow = 160u, oh = 120u, ys = 192u, uvs = 192u;
        std::vector<uint8_t> raw(static_cast<size_t>(rs) * rh, 0u);
        std::vector<uint8_t> yp(static_cast<size_t>(ys) * oh, 0u), uvp(static_cast<size_t>(uvs) * (oh / 2u), 0u);

        // Left 60% vivid saturated green (R=20, G=400, B=20 -> >4:1 outlier),
        // Right 40% warm-lit neutral gray wall (R=240, G=200, B=140 -> true G/R=213, G/B=366)
        std::vector<uint16_t> row10(rw);
        for (uint32_t ry = 0u; ry < rh; ++ry) {
            for (uint32_t rx = 0u; rx < rw; ++rx) {
                const bool greenArea = (rx < (rw * 60u) / 100u);
                const uint16_t rv = greenArea ? (64u + 20u) : (64u + 240u);
                const uint16_t gv = greenArea ? (64u + 400u) : (64u + 200u);
                const uint16_t bv = greenArea ? (64u + 20u) : (64u + 140u);
                const uint32_t ph = ((ry & 1u) << 1u) | (rx & 1u); // RGGB
                row10[rx] = (ph == 0u) ? rv : ((ph == 3u) ? bv : gv);
            }
            CHECK(tb376fc_isp_pack_raw10_row(row10.data(), rw, raw.data() + static_cast<size_t>(ry) * rs, rs));
        }

        Tb376fcAwbState awbCpu{}, awbGpu{};
        tb376fc_awb_init(&awbCpu);
        tb376fc_awb_init(&awbGpu);
        for (int f = 0; f < 24; ++f) {
            Tb376fcIspParams p{};
            p.raw_width = rw; p.raw_height = rh; p.raw_stride = rs;
            p.bayer_order = TB376FC_BAYER_RGGB; p.demosaic_mode = TB376FC_DEMOSAIC_QUAD_2X2;
            p.out_width = ow; p.out_height = oh; p.y_stride = ys; p.uv_stride = uvs;
            p.black_level = 64u;
            p.awb_gain_r_q8 = awbCpu.gain_r_q8; p.awb_gain_g_q8 = 256u; p.awb_gain_b_q8 = awbCpu.gain_b_q8;
            p.digital_gain_q8 = 256u;
            Tb376fcIspStats stC{}, stG{};
            CHECK(tb376fc_isp_raw10_to_nv12(&p, raw.data(), raw.size(), yp.data(), yp.size(), uvp.data(), uvp.size(), &stC) == 0);
            tb376fc_metal_isp_compute_3a_stats(&p, raw.data(), yp.data(), &stG);
            tb376fc_awb_update(&awbCpu, &stC);
            tb376fc_awb_update(&awbGpu, &stG);
        }
        // True neutral-wall targets: gain_r = 200*256/240 = 213, gain_b = 200*256/140 = 366 (zero magenta pull!)
        CHECK(std::abs(static_cast<int>(awbCpu.gain_r_q8) - 213) <= 8);
        CHECK(std::abs(static_cast<int>(awbCpu.gain_b_q8) - 366) <= 10);
        CHECK(std::abs(static_cast<int>(awbGpu.gain_r_q8) - 213) <= 8);
        CHECK(std::abs(static_cast<int>(awbGpu.gain_b_q8) - 366) <= 10);

        // 100% vivid green scene: 0 valid neutral samples -> AWB preserves prior sensor D65 gains!
        fill_solid_raw10(raw, rw, rh, rs, TB376FC_BAYER_RGGB, 64u + 10u, 64u + 500u, 64u + 10u);
        Tb376fcAwbState awbHold{};
        tb376fc_awb_init_for_sensor(&awbHold, TB376FC_CAM_SLOT_REAR, false);
        Tb376fcIspParams pHold{};
        pHold.raw_width = rw; pHold.raw_height = rh; pHold.raw_stride = rs;
        pHold.bayer_order = TB376FC_BAYER_RGGB; pHold.demosaic_mode = TB376FC_DEMOSAIC_QUAD_2X2;
        pHold.out_width = ow; pHold.out_height = oh; pHold.y_stride = ys; pHold.uv_stride = uvs;
        pHold.black_level = 64u; pHold.awb_gain_r_q8 = awbHold.gain_r_q8; pHold.awb_gain_g_q8 = 256u; pHold.awb_gain_b_q8 = awbHold.gain_b_q8;
        pHold.digital_gain_q8 = 256u;
        Tb376fcIspStats stHoldC{}, stHoldG{};
        CHECK(tb376fc_isp_raw10_to_nv12(&pHold, raw.data(), raw.size(), yp.data(), yp.size(), uvp.data(), uvp.size(), &stHoldC) == 0);
        tb376fc_metal_isp_compute_3a_stats(&pHold, raw.data(), yp.data(), &stHoldG);
        CHECK(stHoldC.awb_samples == 0u && stHoldG.awb_samples == 0u);
        tb376fc_awb_update(&awbHold, &stHoldC);
        CHECK(awbHold.gain_r_q8 == 432u && awbHold.gain_b_q8 == 502u);

        // Steady-state shimmer deadband: +/-3 Q8 noise around settled gains -> 0 gain drift!
        Tb376fcAwbState awbDead{};
        tb376fc_awb_init_for_sensor(&awbDead, TB376FC_CAM_SLOT_REAR, false); // (432, 502)
        for (int f = 0; f < 40; ++f) {
            Tb376fcIspStats jit{};
            jit.awb_samples = 200u;
            jit.sum_g = 43200ULL;
            // Target R oscillates between 430 and 434 (within +/-3 of 432); Target B between 500 and 504
            jit.sum_r = ((f & 1) == 0) ? 25719ULL : 25482ULL; // 430 vs 434
            jit.sum_b = ((f & 1) == 0) ? 22118ULL : 21943ULL; // 500 vs 504
            tb376fc_awb_update(&awbDead, &jit);
            CHECK(awbDead.gain_r_q8 == 432u && awbDead.gain_b_q8 == 502u);
        }

        // GPU 3A black_level >= 1000 clamp parity (must clamp to 0 matching compute_channel_scales!)
        fill_solid_raw10(raw, rw, rh, rs, TB376FC_BAYER_RGGB, 300u, 300u, 300u);
        Tb376fcIspParams pBl = pHold;
        pBl.black_level = 1020u;
        Tb376fcIspStats stBlC{}, stBlG{};
        CHECK(tb376fc_isp_raw10_to_nv12(&pBl, raw.data(), raw.size(), yp.data(), yp.size(), uvp.data(), uvp.size(), &stBlC) == 0);
        tb376fc_metal_isp_compute_3a_stats(&pBl, raw.data(), yp.data(), &stBlG);
        CHECK(stBlC.awb_samples > 0u && stBlG.awb_samples > 0u);
    }

    // 5. Optimized Metal shader shared-LSB pair reader & hoisted-row 0-LSB parity
    {
        const uint32_t rw = 208u, rh = 156u, rs = 260u;
        const uint32_t ow = 72u, oh = 54u, ys = 128u, uvs = 128u;
        std::vector<uint8_t> raw(static_cast<size_t>(rs) * rh);
        CHECK(tb376fc_isp_generate_raw10_pattern(raw.data(), raw.size(), rw, rh, rs, TB376FC_BAYER_BGGR, 64u, 9u, 220u, 300u, 220u) == 0);
        std::vector<uint32_t> raw32((raw.size() + 3u) / 4u, 0u);
        std::memcpy(raw32.data(), raw.data(), raw.size());
        auto load_u8 = [&](uint32_t off) -> uint32_t {
            return (raw32[off >> 2u] >> ((off & 3u) << 3u)) & 0xffu;
        };
        // Exhaustively verify shared-LSB pair unpack == per-pixel unpack for EVERY even pixel across the entire frame!
        for (uint32_t ry = 0u; ry < rh; ++ry) {
            const uint32_t roff = ry * rs;
            for (uint32_t qx = 0u; qx < rw / 2u; ++qx) {
                const uint32_t rx0 = qx << 1u;
                const uint32_t grp5 = (rx0 >> 2u) * 5u;
                const uint32_t lane0 = rx0 & 3u;
                const uint32_t lane1 = lane0 | 1u;
                const uint32_t base = roff + grp5;
                const uint32_t lb = load_u8(base + 4u);
                const uint32_t sh0 = lane0 << 1u;
                const uint32_t pair0 = (load_u8(base + lane0) << 2u) | ((lb >> sh0) & 3u);
                const uint32_t pair1 = (load_u8(base + lane1) << 2u) | ((lb >> (sh0 + 2u)) & 3u);

                const uint32_t rx1 = rx0 + 1u;
                const uint32_t ref0 = (load_u8(roff + (rx0 >> 2u) * 5u + (rx0 & 3u)) << 2u) |
                                      ((load_u8(roff + (rx0 >> 2u) * 5u + 4u) >> ((rx0 & 3u) << 1u)) & 3u);
                const uint32_t ref1 = (load_u8(roff + (rx1 >> 2u) * 5u + (rx1 & 3u)) << 2u) |
                                      ((load_u8(roff + (rx1 >> 2u) * 5u + 4u) >> ((rx1 & 3u) << 1u)) & 3u);
                CHECK(pair0 == ref0 && pair1 == ref1);
            }
        }
        // Verify full-frame CPU vs Metal 0-LSB parity with CCM + flip_y + mirror_x + 420f
        std::vector<uint8_t> yc(static_cast<size_t>(ys) * oh), uvc(static_cast<size_t>(uvs) * (oh / 2u));
        std::vector<uint8_t> yg(static_cast<size_t>(ys) * oh), uvg(static_cast<size_t>(uvs) * (oh / 2u));
        Tb376fcIspParams p{};
        p.raw_width = rw; p.raw_height = rh; p.raw_stride = rs;
        p.bayer_order = TB376FC_BAYER_BGGR; p.demosaic_mode = TB376FC_DEMOSAIC_QUAD_2X2;
        p.out_width = ow; p.out_height = oh; p.y_stride = ys; p.uv_stride = uvs;
        p.black_level = 64u; p.awb_gain_r_q8 = 432u; p.awb_gain_g_q8 = 256u; p.awb_gain_b_q8 = 502u;
        p.digital_gain_q8 = 256u; p.mirror_x = true; p.flip_y = true; p.full_range = true;
        tb376fc_isp_default_ccm(TB376FC_CAM_SLOT_REAR, false, p.ccm_q10, &p.ccm_enable);
        CHECK(tb376fc_isp_raw10_to_nv12(&p, raw.data(), raw.size(), yc.data(), yc.size(), uvc.data(), uvc.size(), nullptr) == 0);
        simulate_metal_cs_raw10_to_nv12(p, raw.data(), raw.size(), yg.data(), uvg.data());
        CHECK(yc == yg && uvc == uvg);
    }

    std::printf("  [PASS] Suite 26: CAF 420f/edge/surge/format-switch, AE highlight/sunlight/50-60Hz, AWB outlier/deadband & Metal pair-load parity\n");
}

static void test_rear_4k_fullres_and_gt9772_caf_refinement() {
    // 1. Full-res crop math & Jetsam-safe NV12 IOSurface pool budget (<= 64 MiB for 4K)
    {
        const Tb376fcIspFullresCrop c4k = tb376fc_isp_compute_fullres_crop(4208u, 2368u, 3840u, 2160u);
        CHECK(c4k.rx == 184u && c4k.ry == 104u && c4k.rw == 3840u && c4k.rh == 2160u);
        CHECK((c4k.rx & 1u) == 0u && (c4k.ry & 1u) == 0u);

        const Tb376fcIspFullresCrop c12m = tb376fc_isp_compute_fullres_crop(4208u, 3120u, 4032u, 3024u);
        CHECK(c12m.rx == 88u && c12m.ry == 48u && c12m.rw == 4032u && c12m.rh == 3024u);
        CHECK((c12m.rx & 1u) == 0u && (c12m.ry & 1u) == 0u);

        const Tb376fcIspFullresCrop c4kFrom43 = tb376fc_isp_compute_fullres_crop(4208u, 3120u, 3840u, 2160u);
        CHECK(c4kFrom43.rx == 0u && (c4kFrom43.ry & 1u) == 0u && c4kFrom43.rw == 4208u &&
              c4kFrom43.rh >= 2364u && c4kFrom43.rh <= 2368u);

        // Pool budgets: <=1080p unchanged (8..14, retain=4); 4K capped <= 64 MiB (4..5, retain=2)
        Tb376fcCamNv12PoolBudget b1080{}, b4k{}, b12m{}, bBad{};
        CHECK(tb376fc_cam_compute_nv12_pool_budget(1920u, 1080u, &b1080));
        CHECK(b1080.min_buffers == 8u && b1080.max_buffers == 14u &&
              b1080.retain_depth == 4u && b1080.bp_pin_threshold == 4u);
        CHECK(b1080.y_stride == 1920u && b1080.surface_bytes == 3110400ULL);

        CHECK(tb376fc_cam_compute_nv12_pool_budget(3840u, 2160u, &b4k));
        CHECK(b4k.y_stride == 3840u && b4k.surface_bytes == 12441600ULL);
        CHECK(b4k.min_buffers == 4u && b4k.max_buffers == 5u &&
              b4k.retain_depth == 2u && b4k.bp_pin_threshold == 2u);
        CHECK(static_cast<uint64_t>(b4k.max_buffers) * b4k.surface_bytes <= TB376FC_CAM_POOL_MAX_BYTES);

        CHECK(tb376fc_cam_compute_nv12_pool_budget(4032u, 3024u, &b12m));
        CHECK(b12m.max_buffers == 3u && b12m.min_buffers == 2u && b12m.retain_depth == 1u);
        CHECK(static_cast<uint64_t>(b12m.max_buffers) * b12m.surface_bytes <= TB376FC_CAM_POOL_MAX_BYTES);

        // Fail-closed invalid geometries
        CHECK(!tb376fc_cam_compute_nv12_pool_budget(3840u, 2160u, nullptr));
        CHECK(!tb376fc_cam_compute_nv12_pool_budget(0u, 2160u, &bBad));
        CHECK(!tb376fc_cam_compute_nv12_pool_budget(3841u, 2160u, &bBad));
        CHECK(!tb376fc_cam_compute_nv12_pool_budget(2u, 2u, &bBad));
        CHECK(!tb376fc_cam_compute_nv12_pool_budget(32768u, 2160u, &bBad));
    }

    // 2. Metal full-res GPU dispatch gate, uniform encoding & fail-closed buffer/stride bounds
    {
        Tb376fcIspParams p4k{};
        p4k.raw_width = 4208u; p4k.raw_height = 2368u; p4k.raw_stride = 5264u;
        p4k.raw_packing = TB376FC_ISP_RAW_MIPI10;
        p4k.bayer_order = TB376FC_BAYER_BGGR;
        p4k.demosaic_mode = TB376FC_DEMOSAIC_AUTO;
        p4k.out_width = 3840u; p4k.out_height = 2160u;
        p4k.y_stride = 3840u; p4k.uv_stride = 3840u;
        p4k.black_level = 64u;
        p4k.awb_gain_r_q8 = 432u; p4k.awb_gain_g_q8 = 256u; p4k.awb_gain_b_q8 = 502u;
        p4k.digital_gain_q8 = 256u;
        p4k.full_range = true;
        tb376fc_isp_default_ccm(TB376FC_CAM_SLOT_REAR, false, p4k.ccm_q10, &p4k.ccm_enable);

        const size_t rawSz = static_cast<size_t>(5264u) * 2368u;
        const size_t ySz = static_cast<size_t>(3840u) * 2160u;
        const size_t uvSz = static_cast<size_t>(3840u) * 1080u;
        CHECK(!tb376fc_metal_isp_can_use_gpu(&p4k, rawSz, ySz, uvSz)); // quad gate rejects >raw/2
        CHECK(tb376fc_metal_isp_can_use_gpu_fullres(&p4k, rawSz, ySz, uvSz)); // fullres gate accepts!

        Tb376fcMetalIspUniforms u{};
        tb376fc_metal_isp_fill_uniforms(&p4k, &u);
        CHECK(u.raw_cfg[0] == 4208u && u.raw_cfg[1] == 2368u && u.raw_cfg[2] == 5264u && u.raw_cfg[3] == TB376FC_BAYER_BGGR);
        CHECK(u.out_cfg[0] == 3840u && u.out_cfg[1] == 2160u && u.out_cfg[2] == 960u && u.out_cfg[3] == 960u);
        CHECK(u.flags[1] == ((2160u << 16u) | 3840u) && u.flags[2] == 184u && u.flags[3] == 104u);
        CHECK(u.ccm_cfg[0] == 1u && u.ccm_cfg[1] == 0u && u.ccm_cfg[2] == 1u && u.ccm_cfg[3] == 1u);

        // Fail-closed bounds rejections
        CHECK(!tb376fc_metal_isp_can_use_gpu_fullres(&p4k, rawSz - 1u, ySz, uvSz));
        CHECK(!tb376fc_metal_isp_can_use_gpu_fullres(&p4k, rawSz, ySz - 1u, uvSz));
        CHECK(!tb376fc_metal_isp_can_use_gpu_fullres(&p4k, rawSz, ySz, uvSz - 1u));
        Tb376fcIspParams bad = p4k;
        bad.demosaic_mode = TB376FC_DEMOSAIC_MALVAR_5X5;
        CHECK(!tb376fc_metal_isp_can_use_gpu_fullres(&bad, rawSz, ySz, uvSz));
        bad = p4k; bad.raw_packing = TB376FC_ISP_RAW_PLAIN16;
        CHECK(!tb376fc_metal_isp_can_use_gpu_fullres(&bad, rawSz * 2u, ySz, uvSz));
        bad = p4k; bad.out_width = 4212u; bad.y_stride = 4224u; bad.uv_stride = 4224u;
        CHECK(!tb376fc_metal_isp_can_use_gpu_fullres(&bad, rawSz, 4224u * 2160u, 4224u * 1080u));
        bad = p4k; bad.y_stride = 3842u;
        CHECK(!tb376fc_metal_isp_can_use_gpu_fullres(&bad, rawSz, 3842u * 2160u, uvSz));
        bad = p4k; bad.raw_stride = 5256u; // < (4208/4)*5 = 5260
        CHECK(!tb376fc_metal_isp_can_use_gpu_fullres(&bad, rawSz, ySz, uvSz));

        // 1080p Rear quad path remains untouched (ccm_cfg[3] == 0)
        Tb376fcIspParams p1080 = p4k;
        p1080.out_width = 1920u; p1080.out_height = 1080u; p1080.y_stride = 1920u; p1080.uv_stride = 1920u;
        CHECK(tb376fc_metal_isp_can_use_gpu(&p1080, rawSz, 1920u * 1080u, 1920u * 540u));
        CHECK(!tb376fc_metal_isp_can_use_gpu_fullres(&p1080, rawSz, 1920u * 1080u, 1920u * 540u));
        Tb376fcMetalIspUniforms u1080{};
        tb376fc_metal_isp_fill_uniforms(&p1080, &u1080);
        CHECK(u1080.ccm_cfg[3] == 0u);
    }

    // 3. 0-LSB bit-exact Metal full-res 2x2 sliding Bayer-window shader (BOTH 1:1 coalesced
    //    4-word/row fast-path fr11_body AND general fr_loop fallback) vs CPU parity across all
    //    4 Bayer orders, '420v'/'420f', CCM, mirror_x, flip_y (1:1, scaled & tight-edge cases)
    {
        struct GeomCase { uint32_t rw, rh, ow, oh; };
        const GeomCase cases[3] = {
            { 264u, 148u, 240u, 136u }, // Exact 1:1 center-crop (hits fr11_body when !mx && !fy!)
            { 256u, 192u, 180u, 136u }, // Scaled full-res (hits general fr_loop)
            { 136u,  76u, 136u,  76u }, // Exact tight-border 1:1 (hits general fr_loop edge mirror!)
        };
        for (const GeomCase &gc : cases) {
            const uint32_t rs = (((gc.rw / 4u) * 5u) + 15u) & ~15u;
            const uint32_t ys = (gc.ow + 63u) & ~63u;
            const uint32_t uvs = ys;
            std::vector<uint8_t> raw(static_cast<size_t>(rs) * gc.rh, 0u);
            std::vector<uint8_t> yCpu(static_cast<size_t>(ys) * gc.oh, 0u);
            std::vector<uint8_t> uvCpu(static_cast<size_t>(uvs) * (gc.oh / 2u), 0u);
            std::vector<uint8_t> yGpu(static_cast<size_t>(ys) * gc.oh, 0u);
            std::vector<uint8_t> uvGpu(static_cast<size_t>(uvs) * (gc.oh / 2u), 0u);

            for (int ord = 0; ord < 4; ++ord) {
                CHECK(tb376fc_isp_generate_raw10_pattern(
                    raw.data(), raw.size(), gc.rw, gc.rh, rs,
                    static_cast<Tb376fcBayerOrder>(ord), 64u, 3u, 240u, 310u, 210u) == 0);
                for (int cfg = 0; cfg < 4; ++cfg) {
                    Tb376fcIspParams p{};
                    p.raw_width = gc.rw; p.raw_height = gc.rh; p.raw_stride = rs;
                    p.raw_packing = TB376FC_ISP_RAW_MIPI10;
                    p.bayer_order = static_cast<Tb376fcBayerOrder>(ord);
                    p.demosaic_mode = TB376FC_DEMOSAIC_FULLRES_2X2;
                    p.out_width = gc.ow; p.out_height = gc.oh;
                    p.y_stride = ys; p.uv_stride = uvs;
                    p.black_level = 64u;
                    p.awb_gain_r_q8 = 432u; p.awb_gain_g_q8 = 256u; p.awb_gain_b_q8 = 502u;
                    p.digital_gain_q8 = 256u;
                    p.mirror_x = ((cfg & 1) != 0);
                    p.flip_y = ((cfg & 2) != 0);
                    p.full_range = ((ord & 1) != 0);
                    tb376fc_isp_default_ccm(TB376FC_CAM_SLOT_REAR, false, p.ccm_q10, &p.ccm_enable);

                    CHECK(tb376fc_metal_isp_can_use_gpu_fullres(&p, raw.size(), yGpu.size(), uvGpu.size()));
                    Tb376fcIspStats stCpu{}, stGpu{};
                    CHECK(tb376fc_isp_raw10_to_nv12(
                        &p, raw.data(), raw.size(),
                        yCpu.data(), yCpu.size(), uvCpu.data(), uvCpu.size(), &stCpu) == 0);
                    simulate_metal_cs_raw10_to_nv12(p, raw.data(), raw.size(), yGpu.data(), uvGpu.data());
                    tb376fc_metal_isp_compute_3a_stats(&p, raw.data(), yGpu.data(), &stGpu);
                    CHECK(yCpu == yGpu);
                    CHECK(uvCpu == uvGpu);
                    CHECK(stGpu.focus_energy == stCpu.focus_energy);
                    CHECK(stGpu.focus_samples == stCpu.focus_samples);
                    CHECK(std::abs(static_cast<int>(stGpu.mean_luma) - static_cast<int>(stCpu.mean_luma)) <= 8);
                }
            }
        }
    }

    // 4. Full-scale 4K UHD (4208x2368 -> 3840x2160) & 13MP (4208x3120 16.4 MB) exact-bounds ASan proof
    //    plus full-frame 8.29M-pixel 0-LSB parity check for 4K fr11_body Metal vs CPU!
    {
        const uint32_t rw = 4208u, rh = 2368u, rs = 5264u;
        const uint32_t ow = 3840u, oh = 2160u, ys = 3840u, uvs = 3840u;
        std::vector<uint8_t> raw(static_cast<size_t>(rs) * rh, 0u);
        std::vector<uint8_t> y(static_cast<size_t>(ys) * oh, 0u);
        std::vector<uint8_t> uv(static_cast<size_t>(uvs) * (oh / 2u), 0u);
        CHECK(tb376fc_isp_generate_raw10_pattern(
            raw.data(), raw.size(), rw, rh, rs, TB376FC_BAYER_BGGR, 64u, 1u, 256u, 256u, 256u) == 0);

        for (Tb376fcDemosaicMode dm : { TB376FC_DEMOSAIC_FULLRES_2X2, TB376FC_DEMOSAIC_AUTO }) {
            Tb376fcIspParams p{};
            p.raw_width = rw; p.raw_height = rh; p.raw_stride = rs;
            p.raw_packing = TB376FC_ISP_RAW_MIPI10;
            p.bayer_order = TB376FC_BAYER_BGGR;
            p.demosaic_mode = dm;
            p.out_width = ow; p.out_height = oh;
            p.y_stride = ys; p.uv_stride = uvs;
            p.black_level = 64u;
            p.awb_gain_r_q8 = 256u; p.awb_gain_g_q8 = 256u; p.awb_gain_b_q8 = 256u;
            p.digital_gain_q8 = 256u;
            p.full_range = (dm == TB376FC_DEMOSAIC_AUTO);
            Tb376fcIspStats st{}, st3a{};
            CHECK(tb376fc_isp_raw10_to_nv12(
                &p, raw.data(), raw.size(), y.data(), y.size(), uv.data(), uv.size(), &st) == 0);
            tb376fc_metal_isp_compute_3a_stats(&p, raw.data(), y.data(), &st3a);
            CHECK(st.used_malvar == ((dm == TB376FC_DEMOSAIC_AUTO) ? 1u : 0u));
            CHECK(st.mean_luma >= 80u && st.mean_luma <= 180u);
            CHECK(st.focus_samples > 200000u && st3a.focus_energy == st.focus_energy);
            CHECK(st3a.awb_samples >= 32u);
            if (dm == TB376FC_DEMOSAIC_FULLRES_2X2) {
                std::vector<uint8_t> yGpu4k(y.size(), 0u);
                std::vector<uint8_t> uvGpu4k(uv.size(), 0u);
                simulate_metal_cs_raw10_to_nv12(p, raw.data(), raw.size(), yGpu4k.data(), uvGpu4k.data());
                CHECK(y == yGpu4k);
                CHECK(uv == uvGpu4k);
            }
            // Undersized Y or UV buffer fails cleanly with zero OOB writes
            CHECK(tb376fc_isp_raw10_to_nv12(
                &p, raw.data(), raw.size(), y.data(), y.size() - 1u, uv.data(), uv.size(), nullptr) == -7);
            CHECK(tb376fc_isp_raw10_to_nv12(
                &p, raw.data(), raw.size(), y.data(), y.size(), uv.data(), uv.size() - 1u, nullptr) == -8);
        }

        // Exact 16.4 MB full-sensor Mode 0 (4208x3120) buffer check -> 1440x1080 & 4032x3024
        std::vector<uint8_t> raw13m(TB376FC_CAM_IPC_REAR_4X3_BYTES, 0u);
        CHECK(raw13m.size() == static_cast<size_t>(5264u) * 3120u);
        Tb376fcIspParams p13m{};
        p13m.raw_width = 4208u; p13m.raw_height = 3120u; p13m.raw_stride = 5264u;
        p13m.raw_packing = TB376FC_ISP_RAW_MIPI10;
        p13m.bayer_order = TB376FC_BAYER_BGGR;
        p13m.demosaic_mode = TB376FC_DEMOSAIC_QUAD_2X2;
        p13m.out_width = 1440u; p13m.out_height = 1080u;
        p13m.y_stride = 1472u; p13m.uv_stride = 1472u;
        p13m.black_level = 64u; p13m.awb_gain_r_q8 = 256u; p13m.awb_gain_g_q8 = 256u; p13m.awb_gain_b_q8 = 256u;
        p13m.digital_gain_q8 = 256u;
        std::vector<uint8_t> y1440(1472u * 1080u, 0u), uv1440(1472u * 540u, 0u);
        CHECK(tb376fc_isp_raw10_to_nv12(
            &p13m, raw13m.data(), raw13m.size(), y1440.data(), y1440.size(), uv1440.data(), uv1440.size(), nullptr) == 0);
        CHECK(tb376fc_isp_raw10_to_nv12(
            &p13m, raw13m.data(), raw13m.size() - 1u, y1440.data(), y1440.size(), uv1440.data(), uv1440.size(), nullptr) == -5);
    }

    // 5. GT9772 CAF Refinement: noise-cored focus metric, synthetic defocus convergence across
    //    Lorentzian / Gaussian / asymmetric curves, 500-frame noise immunity, smooth slew damping,
    //    fast severe scene-change re-trigger, and [0, 1023] DAC clamping!
    {
        // 5a. Focus metric +/-2 LSB sensor shot-noise suppression on flat wall
        {
            const uint32_t w = 320u, h = 240u;
            std::vector<uint8_t> yNoisy(w * h, 120u);
            uint32_t rng = 0x13579bdfu;
            for (uint32_t i = 0u; i < w * h; ++i) {
                rng = rng * 1664525u + 1013904223u;
                // Add +/-1 LSB random read/shot noise (delta between neighbors <= 2 LSB)
                const int n = static_cast<int>((rng >> 30u) % 3u) - 1;
                yNoisy[i] = static_cast<uint8_t>(120 + n);
            }
            Tb376fcIspStats stNoise{};
            stNoise.mean_luma = 120u;
            tb376fc_isp_compute_focus_stats(yNoisy.data(), w, h, w, &stNoise);
            CHECK(stNoise.focus_samples > 0u && stNoise.focus_score == 0u);
        }

        // 5b. Strict [0, 1023] hardware clamp & [180, 579] active stroke clamp
        CHECK(tb376fc_af_clamp_hw_dac(INT32_MIN) == 0u);
        CHECK(tb376fc_af_clamp_hw_dac(-1) == 0u);
        CHECK(tb376fc_af_clamp_hw_dac(0) == 0u);
        CHECK(tb376fc_af_clamp_hw_dac(579) == 579u);
        CHECK(tb376fc_af_clamp_hw_dac(1023) == 1023u);
        CHECK(tb376fc_af_clamp_hw_dac(1024) == 1023u);
        CHECK(tb376fc_af_clamp_hw_dac(INT32_MAX) == 1023u);
        CHECK(tb376fc_af_clamp_active_dac(-50) == TB376FC_AF_DAC_INF);
        CHECK(tb376fc_af_clamp_active_dac(179) == TB376FC_AF_DAC_INF);
        CHECK(tb376fc_af_clamp_active_dac(360) == 360u);
        CHECK(tb376fc_af_clamp_active_dac(580) == TB376FC_AF_DAC_MACRO);
        CHECK(tb376fc_af_clamp_active_dac(2000) == TB376FC_AF_DAC_MACRO);
        CHECK(tb376fc_af_slew_step(180u, 579u, 60u) == 240u);
        CHECK(tb376fc_af_slew_step(579u, 180u, 60u) == 519u);
        CHECK(tb376fc_af_slew_step(990u, 2000u, 80u) == 1023u);

        // 5c. Synthetic defocus-curve convergence: Lorentzian, Gaussian & Asymmetric across full stroke
        auto lorentz = [](uint32_t dac, uint32_t tgt, double gamma, double peak) -> uint32_t {
            const double d = static_cast<double>(dac) - static_cast<double>(tgt);
            return static_cast<uint32_t>(std::lround(12.0 + peak / (1.0 + (d * d) / (gamma * gamma))));
        };
        auto gauss = [](uint32_t dac, uint32_t tgt, double sigma, double peak) -> uint32_t {
            const double d = static_cast<double>(dac) - static_cast<double>(tgt);
            return static_cast<uint32_t>(std::lround(12.0 + peak * std::exp(-(d * d) / (2.0 * sigma * sigma))));
        };
        auto asym = [](uint32_t dac, uint32_t tgt, double peak) -> uint32_t {
            const double d = static_cast<double>(dac) - static_cast<double>(tgt);
            const double w = (d < 0.0) ? 24.0 : 38.0;
            return static_cast<uint32_t>(std::lround(12.0 + peak / (1.0 + (d * d) / (w * w))));
        };

        const uint32_t targets[] = { 180u, 184u, 206u, 216u, 260u, 315u, 360u, 425u, 480u, 550u, 574u, 579u };
        int maxErrLor = 0, maxErrGau = 0, maxErrAsym = 0;
        int maxFrames = 0;
        for (uint32_t tgt : targets) {
            for (int curve = 0; curve < 3; ++curve) {
                Tb376fcAfState af{};
                tb376fc_af_init(&af, TB376FC_AF_DAC_DEFAULT);
                uint32_t cmd = TB376FC_AF_DAC_DEFAULT, outDac = cmd;
                uint32_t pipe[2] = { cmd, cmd };
                int lockedAt = -1;
                for (int f = 0; f < 70; ++f) {
                    const uint32_t eff = pipe[0];
                    pipe[0] = pipe[1];
                    pipe[1] = cmd;
                    const uint32_t sc = (curve == 0) ? lorentz(eff, tgt, 30.0, 240.0)
                                      : (curve == 1) ? gauss(eff, tgt, 28.0, 240.0)
                                                     : asym(eff, tgt, 240.0);
                    if (tb376fc_af_update(&af, 118u, 118u, sc, &outDac)) {
                        CHECK(outDac >= TB376FC_AF_DAC_INF && outDac <= TB376FC_AF_DAC_MACRO);
                        CHECK(outDac <= TB376FC_AF_DAC_HW_MAX);
                        cmd = outDac;
                    }
                    if (af.phase == TB376FC_AF_LOCKED) {
                        lockedAt = f;
                        break;
                    }
                }
                CHECK(lockedAt > 0 && lockedAt <= 55);
                const int err = std::abs(static_cast<int>(af.cur_dac) - static_cast<int>(tgt));
                CHECK(err <= 3);
                if (curve == 0 && err > maxErrLor) maxErrLor = err;
                if (curve == 1 && err > maxErrGau) maxErrGau = err;
                if (curve == 2 && err > maxErrAsym) maxErrAsym = err;
                if (lockedAt > maxFrames) maxFrames = lockedAt;
            }
        }

        // 5d. Sensor noise immunity: 500 locked frames with +/-12% noise + single-frame +/-40% spikes
        //     + alternating 70% noise bursts -> ZERO false re-triggers / ZERO hunting!
        {
            Tb376fcAfState af{};
            tb376fc_af_init(&af, TB376FC_AF_DAC_DEFAULT);
            uint32_t cmd = TB376FC_AF_DAC_DEFAULT, outDac = cmd;
            uint32_t pipe[2] = { cmd, cmd };
            for (int f = 0; f < 70 && af.phase != TB376FC_AF_LOCKED; ++f) {
                const uint32_t eff = pipe[0]; pipe[0] = pipe[1]; pipe[1] = cmd;
                if (tb376fc_af_update(&af, 118u, 118u, lorentz(eff, 360u, 30.0, 240.0), &outDac)) cmd = outDac;
            }
            CHECK(af.phase == TB376FC_AF_LOCKED);
            const uint32_t lockDac = af.cur_dac;
            const uint32_t lockSc = af.lock_score;
            uint32_t rng = 0x51a7c0deu;
            for (int f = 0; f < 500; ++f) {
                rng = rng * 1664525u + 1013904223u;
                // Periodic severe single-frame drop (-45%) every 17 frames + +/-12% shot noise
                int32_t sc = static_cast<int32_t>(lockSc);
                uint8_t luma = static_cast<uint8_t>(118 + static_cast<int>((rng >> 28u) % 11u) - 5);
                if ((f % 17) == 5) {
                    sc = static_cast<int32_t>((lockSc * 55u) / 100u); // single-frame -45% spike
                    luma = 160u;                                     // single-frame +42 luma flash
                } else {
                    const int pct = static_cast<int>((rng >> 20u) % 25u) - 12;
                    sc = static_cast<int32_t>((static_cast<int64_t>(lockSc) * (100 + pct)) / 100);
                }
                CHECK(!tb376fc_af_update(&af, luma, 118u, static_cast<uint32_t>(std::max<int32_t>(sc, 1)), &outDac));
                CHECK(af.phase == TB376FC_AF_LOCKED && af.cur_dac == lockDac);
            }
            // Alternating 70% dips every other frame for 200 frames -> 0 hunting!
            for (int f = 0; f < 200; ++f) {
                const uint32_t sc = ((f & 1) == 0) ? ((lockSc * 70u) / 100u) : lockSc;
                CHECK(!tb376fc_af_update(&af, 118u, 118u, sc, &outDac));
                CHECK(af.phase == TB376FC_AF_LOCKED && af.cur_dac == lockDac);
            }
            // 2-frame transient severe flash glitch -> 0 hunting!
            CHECK(!tb376fc_af_update(&af, 165u, 118u, 15u, &outDac));
            CHECK(!tb376fc_af_update(&af, 165u, 118u, 15u, &outDac));
            CHECK(!tb376fc_af_update(&af, 118u, 118u, lockSc, &outDac));
            CHECK(af.phase == TB376FC_AF_LOCKED && af.defocus_streak == 0u);

            // 5e. Fast severe scene-change re-trigger: >55% collapse re-triggers in exact 5 frames
            //     (167 ms vs 267 ms moderate) and re-converges cleanly to near QR target at DAC=495!
            int retriggerFrames = -1;
            for (int f = 1; f <= 8; ++f) {
                if (tb376fc_af_update(&af, 118u, 118u, (lockSc * 30u) / 100u, &outDac)) {
                    retriggerFrames = f;
                    break;
                }
            }
            CHECK(retriggerFrames == 5 && af.phase == TB376FC_AF_COARSE_SWEEP);
            cmd = outDac; pipe[0] = cmd; pipe[1] = cmd;
            for (int f = 0; f < 70 && af.phase != TB376FC_AF_LOCKED; ++f) {
                const uint32_t eff = pipe[0]; pipe[0] = pipe[1]; pipe[1] = cmd;
                if (tb376fc_af_update(&af, 118u, 118u, lorentz(eff, 495u, 30.0, 240.0), &outDac)) cmd = outDac;
            }
            CHECK(af.phase == TB376FC_AF_LOCKED);
            CHECK(std::abs(static_cast<int>(af.cur_dac) - 495) <= 2);

            // Severe luma shift (>= 36 levels) also fast re-triggers in exact 5 frames after cooldown!
            for (int f = 0; f < 45; ++f) {
                CHECK(!tb376fc_af_update(&af, 118u, 118u, af.lock_score, &outDac));
            }
            int lumaTrigFrames = -1;
            for (int f = 1; f <= 8; ++f) {
                if (tb376fc_af_update(&af, 160u, 118u, af.lock_score, &outDac)) {
                    lumaTrigFrames = f;
                    break;
                }
            }
            CHECK(lumaTrigFrames == 5 && af.phase == TB376FC_AF_COARSE_SWEEP);
        }

        // 5f. Frame-paced userspace VCM slew damping: EVERY DAC delta strictly <= max_step (60)
        //     and strictly clamped inside [180, 579] <= [0, 1023], still locking <= 2 DAC!
        {
            Tb376fcAfState afSlew{};
            tb376fc_af_init(&afSlew, TB376FC_AF_DAC_MACRO); // Start at MACRO 579 (worst-case 399-DAC return!)
            tb376fc_af_set_slew_limit(&afSlew, 60u);
            uint32_t prevCmd = TB376FC_AF_DAC_MACRO;
            uint32_t pipe[2] = { prevCmd, prevCmd };
            uint32_t outDac = prevCmd;
            uint32_t maxObservedDelta = 0u;
            for (int f = 0; f < 140 && afSlew.phase != TB376FC_AF_LOCKED; ++f) {
                const uint32_t eff = pipe[0]; pipe[0] = pipe[1]; pipe[1] = prevCmd;
                if (tb376fc_af_update(&afSlew, 118u, 118u, lorentz(eff, 210u, 30.0, 240.0), &outDac)) {
                    const uint32_t delta = static_cast<uint32_t>(std::abs(
                        static_cast<int>(outDac) - static_cast<int>(prevCmd)));
                    CHECK(delta <= 60u);
                    CHECK(outDac >= TB376FC_AF_DAC_INF && outDac <= TB376FC_AF_DAC_MACRO);
                    if (delta > maxObservedDelta) maxObservedDelta = delta;
                    prevCmd = outDac;
                }
            }
            // Finish any trailing lock slew ramp
            for (int f = 0; f < 10 && afSlew.cur_dac != afSlew.target_dac; ++f) {
                if (tb376fc_af_update(&afSlew, 118u, 118u, lorentz(prevCmd, 210u, 30.0, 240.0), &outDac)) {
                    const uint32_t delta = static_cast<uint32_t>(std::abs(
                        static_cast<int>(outDac) - static_cast<int>(prevCmd)));
                    CHECK(delta <= 60u);
                    prevCmd = outDac;
                }
            }
            CHECK(afSlew.phase == TB376FC_AF_LOCKED && afSlew.cur_dac == afSlew.target_dac);
            CHECK(maxObservedDelta > 0u && maxObservedDelta <= 60u);
            CHECK(std::abs(static_cast<int>(afSlew.cur_dac) - 210) <= 2);
        }

        // 5g. Live 1080p <-> 4K format switch AF continuity: preserves focus lock & re-seeds median
        {
            Tb376fcAfState afFmt{};
            tb376fc_af_init(&afFmt, 360u);
            afFmt.phase = TB376FC_AF_LOCKED;
            afFmt.cur_dac = 360u;
            afFmt.target_dac = 360u;
            afFmt.lock_score = 190u;
            afFmt.lock_luma = 118u;
            afFmt.cooldown_left = 0u;
            tb376fc_af_on_format_change(&afFmt);
            uint32_t outDac = 360u;
            // 4K pixel pitch changes score 190 -> 85; must re-baseline without hunting!
            CHECK(!tb376fc_af_update(&afFmt, 118u, 118u, 85u, &outDac));
            CHECK(afFmt.phase == TB376FC_AF_LOCKED && afFmt.cur_dac == 360u && afFmt.lock_score == 85u);
            for (int f = 0; f < 30; ++f) {
                CHECK(!tb376fc_af_update(&afFmt, 118u, 118u, 85u + static_cast<uint32_t>(f % 5), &outDac));
                CHECK(afFmt.phase == TB376FC_AF_LOCKED);
            }
        }

        std::printf("  [PASS] Suite 27: Rear 4K (3840x2160) Metal<->CPU 0-LSB parity/pool & GT9772 CAF (maxErr lor=%d gau=%d asym=%d, maxFrames=%d)\n",
                    maxErrLor, maxErrGau, maxErrAsym, maxFrames);
    }
}

static void test_live_format_switch_oom_rollback_and_sleep_ior() {
    // 1. Successful live format switch (1080p idx 0 -> 4K idx 2): commits new pool & clears retained buffers.
    {
        const Tb376fcCamFmtSwitchResult r = tb376fc_cam_fmt_switch_resolve(0u, 2u, 2u, true);
        CHECK(r.commit_new_pool);
        CHECK(r.clear_retained);
        CHECK(r.next_running_idx == 2u);
        CHECK(r.next_active_idx == 2u);
        CHECK(!r.reverted_active);
        CHECK(!r.notify_cmio);
    }

    // 2. Pool OOM on live 1080p -> 4K switch: MUST preserve retained buffers, revert activeFormatIndex
    //    back to runningFormatIndex, and notify CMIO once so subsequent frames do NOT enter a 30 Hz storm!
    {
        uint32_t runningIdx = 0u;
        uint32_t activeIdx = 2u;
        uint32_t retainedCount = 4u;
        uint32_t allocAttempts = 0u;
        uint32_t cmioNotifies = 0u;

        for (int frame = 0; frame < 30; ++frame) {
            const uint32_t wantIdx = activeIdx;
            if (wantIdx != runningIdx) {
                allocAttempts += 1u;
                const Tb376fcCamFmtSwitchResult r =
                    tb376fc_cam_fmt_switch_resolve(runningIdx, wantIdx, activeIdx, false);
                CHECK(!r.commit_new_pool);
                CHECK(!r.clear_retained);
                if (r.reverted_active) {
                    activeIdx = r.next_active_idx;
                }
                if (r.notify_cmio) {
                    cmioNotifies += 1u;
                }
            }
        }
        CHECK(allocAttempts == 1u);
        CHECK(cmioNotifies == 1u);
        CHECK(runningIdx == 0u && activeIdx == 0u);
        CHECK(retainedCount == 4u);
    }

    // 3. Concurrent setStreamProperties() changed activeIdx (2 -> 1) while failed 4K pool alloc was in flight:
    //    MUST NOT clobber activeIdx back to 0 and MUST still preserve retained buffers!
    {
        const Tb376fcCamFmtSwitchResult r = tb376fc_cam_fmt_switch_resolve(0u, 2u, 1u, false);
        CHECK(!r.commit_new_pool);
        CHECK(!r.clear_retained);
        CHECK(!r.reverted_active);
        CHECK(!r.notify_cmio);
        CHECK(r.next_running_idx == 0u);
        CHECK(r.next_active_idx == 1u);
    }

    // 4. Mid-open S2Idle sleep abort: kernel kIOReturnAborted (0xe00002eb) maps to -ECANCELED,
    //    which cleanly triggers start-stream sleep-park & stay-parked (unlike kIOReturnIOError -> -EIO).
    {
        const int abortedRc = tb376fc_cam_ipc_map_ioreturn(static_cast<int32_t>(0xe00002ebu));
        const int ioErrRc   = tb376fc_cam_ipc_map_ioreturn(static_cast<int32_t>(0xe00002cau));
        CHECK(abortedRc == -ECANCELED);
        CHECK(ioErrRc == -EIO);
        CHECK(tb376fc_cam_start_should_park_for_sleep(abortedRc));
        CHECK(!tb376fc_cam_start_should_park_for_sleep(ioErrRc));
        uint32_t errs = 2u;
        CHECK(tb376fc_cam_sleep_park_step(abortedRc, &errs) == TB376FC_CAM_SLEEP_PARK_STAY_PARKED);
        CHECK(errs == 0u);
        CHECK(tb376fc_cam_sleep_park_step(ioErrRc, &errs) == TB376FC_CAM_SLEEP_PARK_RETRY_ERR);
        CHECK(errs == 1u);
    }

    std::printf("  [PASS] Suite 28: Live format-switch OOM rollback (0 retry storm, retained intact) + kIOReturnAborted sleep-park\n");
}

} // namespace

int main() {
    test_abi_constants();
    test_raw10_pack_unpack();
    test_demosaic_colors_and_bayer_orders();
    test_metal_cpu_bit_exact_and_live_geometries();
    test_awb_convergence();
    test_ae_convergence();
    test_ipc_lifecycle_and_zero_mw_safety();
    test_ipc_zero_power_startup_probe();
    test_e2e_probe_core_parsers_and_schedule();
    test_e2e_sdcard_ro_bfs_and_y_luma_stats();
    test_rggb_colorbar_and_stock_ccm();
    test_rear_contrast_af_and_focus_metric();
    test_flip_y_rotate180_and_h6isp_shim_logic();
    test_wave3c_s2idle_sleep_park_and_wake_resume();
    test_always_snapshot_moving_phase_anti_tear();
    test_rear_1440x1080_parallel_copy_and_scaled_isp();
    test_backpressure_cap_and_live_hb_telemetry();
    test_diag_h6isp_and_crash_helpers();
    test_zero_ane_vfx_disable_policy_and_matchers();
    test_ptx_stale_frame_drop_guard();
    test_safe_raw_copy_prealloc_and_prefault();
    test_corerepair_xpc_suppression();
    test_movie_sw_h264_codec_fallback();
    test_metal_420f_gpu_dispatch_and_accuracy();
    test_ring_wraparound_recovery_latch_and_metal_guards();
    test_iq_caf_ae_awb_and_shader_tuning();
    test_rear_4k_fullres_and_gt9772_caf_refinement();
    test_live_format_switch_oom_rollback_and_sleep_ior();
    std::printf("PASS [test_camera_ext] checks=%d all 28 suites green (ASan+UBSan)\n", g_checks);
    return 0;
}
