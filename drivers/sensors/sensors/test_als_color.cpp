// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "Tb376fcAlsColor.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

static double bitsToDouble(uint64_t b) {
    double d = 0.0;
    std::memcpy(&d, &b, sizeof(d));
    return d;
}

int main() {
    // 1. Exact IEEE-754 binary64 encoding check across wide range
    const struct { uint64_t n, d; } cases[] = {
        { 1, 1 }, { 300, 1 }, { 100000, 1 }, { 3135, 3237 },
        { 300ULL * 4599ULL, 4106ULL }, { 1, 1000 }, { 123456789ULL, 98765ULL }
    };
    for (const auto &c : cases) {
        const double got = bitsToDouble(tb376fc_als_u64_div_to_f64_bits(c.n, c.d));
        const double want = static_cast<double>(c.n) / static_cast<double>(c.d);
        const double rel = std::fabs(got - want) / (want > 0.0 ? want : 1.0);
        assert(rel < 1e-12);
    }
    assert(bitsToDouble(tb376fc_als_u64_div_to_f64_bits(0, 100)) == 0.0);

    // 2. Planckian locus D65 (6500K) & Warm Incandescent (2700K) & Cool (9000K)
    uint64_t xb = 0, yb = 0, zb = 0;
    tb376fc_als_to_xyz_f64_bits(400u, 6500u, 0u, 0u, &xb, &yb, &zb);
    double X = bitsToDouble(xb), Y = bitsToDouble(yb), Z = bitsToDouble(zb);
    double S = X + Y + Z;
    assert(std::fabs(Y - 400.0) < 1e-9);
    assert(std::fabs(X / S - 0.3135) < 0.001);
    assert(std::fabs(Y / S - 0.3237) < 0.001);

    tb376fc_als_to_xyz_f64_bits(200u, 2700u, 0u, 0u, &xb, &yb, &zb);
    X = bitsToDouble(xb); Y = bitsToDouble(yb); Z = bitsToDouble(zb); S = X + Y + Z;
    assert(std::fabs(X / S - 0.4599) < 0.001);
    assert(std::fabs(Y / S - 0.4106) < 0.001);

    // 3. Zero lux never divides by zero (clamps Y >= 1.0 so chromaticity stays valid)
    tb376fc_als_to_xyz_f64_bits(0u, 4000u, 0u, 0u, &xb, &yb, &zb);
    X = bitsToDouble(xb); Y = bitsToDouble(yb); Z = bitsToDouble(zb); S = X + Y + Z;
    assert(Y == 1.0 && std::fabs(X / S - 0.3804) < 0.001);

    // 4. Direct RGB -> (x, y, cct) neutral white vs warm yellow
    uint32_t rx = 0, ry = 0, rcct = 0;
    tb376fc_als_rgb_to_xy_cct(1000u, 1000u, 1000u, &rx, &ry, &rcct);
    assert(rcct >= 6000u && rcct <= 7000u);
    tb376fc_als_rgb_to_xy_cct(1000u, 700u, 250u, &rx, &ry, &rcct);
    assert(rcct >= 2500u && rcct <= 3800u);

    // 5. sub-lux dark-room milli-lux precision (0.1 lux floor, exact sub-lux Y, valid chromaticity)
    tb376fc_als_mlux_to_xyz_f64_bits(0u, 6500u, 0u, 0u, &xb, &yb, &zb);
    X = bitsToDouble(xb); Y = bitsToDouble(yb); Z = bitsToDouble(zb); S = X + Y + Z;
    assert(std::fabs(Y - 0.1) < 1e-12);
    assert(std::fabs(X / S - 0.3135) < 0.001 && std::fabs(Y / S - 0.3237) < 0.001);

    tb376fc_als_mlux_to_xyz_f64_bits(50u, 4000u, 0u, 0u, &xb, &yb, &zb);
    X = bitsToDouble(xb); Y = bitsToDouble(yb); Z = bitsToDouble(zb); S = X + Y + Z;
    assert(std::fabs(Y - 0.1) < 1e-12);
    assert(std::fabs(X / S - 0.3804) < 0.001);

    tb376fc_als_mlux_to_xyz_f64_bits(350u, 2700u, 0u, 0u, &xb, &yb, &zb);
    X = bitsToDouble(xb); Y = bitsToDouble(yb); Z = bitsToDouble(zb); S = X + Y + Z;
    assert(std::fabs(Y - 0.35) < 1e-12);
    assert(std::fabs(X / S - 0.4599) < 0.001 && std::fabs(Y / S - 0.4106) < 0.001);

    tb376fc_als_mlux_to_xyz_f64_bits(400000u, 6500u, 3135u, 3237u, &xb, &yb, &zb);
    X = bitsToDouble(xb); Y = bitsToDouble(yb); Z = bitsToDouble(zb); S = X + Y + Z;
    assert(std::fabs(Y - 400.0) < 1e-9);
    assert(std::fabs(X / S - 0.3135) < 0.001 && std::fabs(Y / S - 0.3237) < 0.001);

    // 6. P2-SNS-4: Bit-63 u64 inputs must never trigger negative-shift UB and keep <1e-12 accuracy
    const struct { uint64_t n, d; } bit63Cases[] = {
        { UINT64_MAX, 1ULL },
        { 1ULL, UINT64_MAX },
        { UINT64_C(1) << 63, UINT64_C(1) << 63 },
        { UINT64_C(0xC000000000000000), UINT64_C(0x8000000000000000) },
        { UINT64_C(0x8000000000000001), UINT64_C(0x8000000000000000) },
        { UINT64_MAX, UINT64_C(1000) }
    };
    for (const auto &c : bit63Cases) {
        const double got = bitsToDouble(tb376fc_als_u64_div_to_f64_bits(c.n, c.d));
        const double want = static_cast<double>(c.n) / static_cast<double>(c.d);
        const double rel = std::fabs(got - want) / (want > 0.0 ? want : 1.0);
        assert(std::isfinite(got) && rel < 1e-12);
    }

    std::printf("PASS [test_als_color] all assertions passed!\n");
    return 0;
}
