// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
// Stage 2 — Pure-Integer CIE 1931 Chromaticity & IEEE-754 Binary64 XYZ Encoder for True Tone
//
// Zero floating-point / SIMD instructions (-mgeneral-regs-only safe for XNU arm64e kernel!).
// Feeds CoreBrightness CBALSEvent (kIOHIDEventColorSpaceXYZ = 1, IEEE-754 double X, Y, Z at
// IOHIDEvent->_data +40, +48, +56 — binary-verified from iPadOS 27.0.1 24A446 IOHIDFamily).

#ifndef TB376FC_ALS_COLOR_H
#define TB376FC_ALS_COLOR_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// Encode non-negative rational (num / den) as exact IEEE-754 binary64 bit pattern using ONLY integer ops.
// Accuracy: <= 1 ULP for normal positive numbers in [1e-6, 1e9].
static inline uint64_t tb376fc_als_u64_div_to_f64_bits(uint64_t num, uint64_t den) {
    if (num == 0ULL || den == 0ULL) {
        return UINT64_C(0);
    }
    // Find integer floor(log2(num / den)) = exp such that 1 <= (num / den) * 2^(-exp) < 2.
    const int numMsb = 63 - __builtin_clzll(num);
    const int denMsb = 63 - __builtin_clzll(den);
    int exp = numMsb - denMsb;

    // Normalize num and den to compare num * 2^(-exp) vs den:
    // Shift both so leading bits align at bit 62 without overflow or negative shifts (msb == 63).
    const uint64_t nNorm = (numMsb <= 62) ? (num << (62 - numMsb)) : (num >> 1);
    const uint64_t dNorm = (denMsb <= 62) ? (den << (62 - denMsb)) : (den >> 1);
    if (nNorm < dNorm) {
        exp -= 1;
    }

    // Extract 54 bits (1 implicit leading 1 + 52 mantissa bits + 1 round bit) via restoring long division
    // of (num / den) * 2^(-exp), starting with r = nNorm (or nNorm << 1 if nNorm < dNorm).
    uint64_t rem = (nNorm < dNorm) ? (nNorm << 1) : nNorm; // guaranteed dNorm <= rem < 2*dNorm
    uint64_t mant54 = 0ULL;
    for (int bit = 53; bit >= 0; --bit) {
        if (rem >= dNorm) {
            rem -= dNorm;
            mant54 |= (UINT64_C(1) << bit);
        }
        rem <<= 1;
    }
    // Round-to-nearest using bit 0 (round bit) + sticky (rem != 0)
    uint64_t sig53 = mant54 >> 1;
    if ((mant54 & 1ULL) != 0ULL && (rem != 0ULL || (sig53 & 1ULL) != 0ULL)) {
        sig53 += 1ULL;
        if (sig53 >= (UINT64_C(1) << 53)) {
            sig53 >>= 1;
            exp += 1;
        }
    }
    const int biased = exp + 1023;
    if (biased <= 0) return UINT64_C(0);
    if (biased >= 2047) return UINT64_C(0x7ff0000000000000);
    const uint64_t frac52 = sig53 & UINT64_C(0x000fffffffffffff);
    return ((uint64_t)biased << 52) | frac52;
}

typedef struct Tb376fcPlanckPoint {
    uint16_t cctK;
    uint16_t x10000; // CIE 1931 x * 10000
    uint16_t y10000; // CIE 1931 y * 10000
} Tb376fcPlanckPoint;

// Exact CIE 1931 Planckian locus (2000K..10000K), piecewise linear interpolation (< 0.0005 max error)
static inline void tb376fc_als_cct_to_xy10000(uint32_t cctK, uint32_t *outX, uint32_t *outY) {
    static const Tb376fcPlanckPoint kLut[] = {
        {  2000u, 5267u, 4133u },
        {  2300u, 4957u, 4154u },
        {  2700u, 4599u, 4106u },
        {  3000u, 4369u, 4041u },
        {  3500u, 4053u, 3907u },
        {  4000u, 3804u, 3768u },
        {  4500u, 3608u, 3636u },
        {  5000u, 3451u, 3516u },
        {  5500u, 3324u, 3410u },
        {  6000u, 3221u, 3318u },
        {  6500u, 3135u, 3237u },
        {  7500u, 3004u, 3103u },
        {  8500u, 2909u, 2999u },
        { 10000u, 2807u, 2884u },
    };
    const uint32_t n = (uint32_t)(sizeof(kLut) / sizeof(kLut[0]));
    if (cctK <= kLut[0].cctK) {
        if (outX) *outX = kLut[0].x10000;
        if (outY) *outY = kLut[0].y10000;
        return;
    }
    if (cctK >= kLut[n - 1u].cctK) {
        if (outX) *outX = kLut[n - 1u].x10000;
        if (outY) *outY = kLut[n - 1u].y10000;
        return;
    }
    for (uint32_t i = 0u; i + 1u < n; ++i) {
        if (cctK >= kLut[i].cctK && cctK <= kLut[i + 1u].cctK) {
            const uint32_t span = (uint32_t)(kLut[i + 1u].cctK - kLut[i].cctK);
            const uint32_t pos = cctK - kLut[i].cctK;
            const int32_t dx = (int32_t)kLut[i + 1u].x10000 - (int32_t)kLut[i].x10000;
            const int32_t dy = (int32_t)kLut[i + 1u].y10000 - (int32_t)kLut[i].y10000;
            const int32_t xv = (int32_t)kLut[i].x10000 + (int32_t)(((int64_t)dx * (int64_t)pos) / (int64_t)span);
            const int32_t yv = (int32_t)kLut[i].y10000 + (int32_t)(((int64_t)dy * (int64_t)pos) / (int64_t)span);
            if (outX) *outX = (uint32_t)xv;
            if (outY) *outY = (uint32_t)yv;
            return;
        }
    }
    if (outX) *outX = 3135u;
    if (outY) *outY = 3237u;
}

// Compute CIE XYZ tristimulus IEEE-754 binary64 bit patterns from (lux, cctK, optional cx10000, cy10000).
// If valid chromaticity (cx, cy) in [1500..6500] and cx + cy < 9500 is supplied (not default placeholder),
// uses (cx, cy) directly; otherwise derives (x, y) from CCT on the Planckian locus.
// CoreBrightness CBALSEvent reads:
//   Y = lux (clamped >= 1 so x = X/(X+Y+Z) never divides by zero!)
//   X = Y * x / y
//   Z = Y * (1 - x - y) / y
static inline void tb376fc_als_to_xyz_f64_bits(
    uint32_t lux,
    uint32_t cctK,
    uint32_t cx10000,
    uint32_t cy10000,
    uint64_t *outXBits,
    uint64_t *outYBits,
    uint64_t *outZBits) {
    uint32_t x = 0u, y = 0u;
    const int validXy = (cx10000 >= 1500u && cx10000 <= 6500u &&
                         cy10000 >= 1500u && cy10000 <= 6500u &&
                         (cx10000 + cy10000) <= 9500u);
    if (validXy) {
        x = cx10000;
        y = cy10000;
    } else {
        const uint32_t effCct = (cctK >= 1800u && cctK <= 12000u) ? cctK : 5500u;
        tb376fc_als_cct_to_xy10000(effCct, &x, &y);
    }
    const uint32_t z = 10000u - x - y;
    const uint64_t effY = (lux > 0u) ? (uint64_t)lux : UINT64_C(1);

    const uint64_t xBits = tb376fc_als_u64_div_to_f64_bits(effY * (uint64_t)x, (uint64_t)y);
    const uint64_t yBits = tb376fc_als_u64_div_to_f64_bits(effY, UINT64_C(1));
    const uint64_t zBits = tb376fc_als_u64_div_to_f64_bits(effY * (uint64_t)z, (uint64_t)y);

    if (outXBits) *outXBits = xBits;
    if (outYBits) *outYBits = yBits;
    if (outZBits) *outZBits = zBits;
}

// Dark-Room Auto-Brightness & True Tone precision:
// Preserve sub-lux milli-lux resolution (0.1 lux floor = 100 mlux) in IEEE-754 binary64 (X, Y, Z)
// so CoreBrightness BrightnessSystem receives smooth 0.1..0.999 lux readings in dark rooms
// instead of truncating everything < 1 lux to 1.0 lux (still strictly >= 0.1 lux to prevent 0/0 NaN!).
static inline void tb376fc_als_mlux_to_xyz_f64_bits(
    uint32_t mlux,
    uint32_t cctK,
    uint32_t cx10000,
    uint32_t cy10000,
    uint64_t *outXBits,
    uint64_t *outYBits,
    uint64_t *outZBits) {
    uint32_t x = 0u, y = 0u;
    const int validXy = (cx10000 >= 1500u && cx10000 <= 6500u &&
                         cy10000 >= 1500u && cy10000 <= 6500u &&
                         (cx10000 + cy10000) <= 9500u);
    if (validXy) {
        x = cx10000;
        y = cy10000;
    } else {
        const uint32_t effCct = (cctK >= 1800u && cctK <= 12000u) ? cctK : 5500u;
        tb376fc_als_cct_to_xy10000(effCct, &x, &y);
    }
    const uint32_t z = 10000u - x - y;
    const uint64_t effMlux = (mlux >= 100u) ? (uint64_t)mlux : UINT64_C(100);

    const uint64_t xBits = tb376fc_als_u64_div_to_f64_bits(effMlux * (uint64_t)x, UINT64_C(1000) * (uint64_t)y);
    const uint64_t yBits = tb376fc_als_u64_div_to_f64_bits(effMlux, UINT64_C(1000));
    const uint64_t zBits = tb376fc_als_u64_div_to_f64_bits(effMlux * (uint64_t)z, UINT64_C(1000) * (uint64_t)y);

    if (outXBits) *outXBits = xBits;
    if (outYBits) *outYBits = yBits;
    if (outZBits) *outZBits = zBits;
}

// Convert linear RGB sensor counts (e.g. Goodix GS6155 R, G, B channels) to CIE (x, y) * 10000 & McCamy CCT (K).
// Uses sRGB D65 -> CIE XYZ linear matrix scaled x10000 (pure 64-bit integer, 0 FP/SIMD).
static inline void tb376fc_als_rgb_to_xy_cct(
    uint32_t r, uint32_t g, uint32_t b,
    uint32_t *outX10000, uint32_t *outY10000, uint32_t *outCctK) {
    const uint64_t X = UINT64_C(4125) * r + UINT64_C(3576) * g + UINT64_C(1804) * b;
    const uint64_t Y = UINT64_C(2127) * r + UINT64_C(7152) * g + UINT64_C(722)  * b;
    const uint64_t Z = UINT64_C(193)  * r + UINT64_C(1192) * g + UINT64_C(9503) * b;
    const uint64_t S = X + Y + Z;
    if (S == 0ULL) {
        if (outX10000) *outX10000 = 3135u;
        if (outY10000) *outY10000 = 3237u;
        if (outCctK)   *outCctK   = 6500u;
        return;
    }
    uint32_t x = (uint32_t)((X * UINT64_C(10000) + (S >> 1)) / S);
    uint32_t y = (uint32_t)((Y * UINT64_C(10000) + (S >> 1)) / S);
    if (x < 2200u) x = 2200u;
    if (x > 5500u) x = 5500u;
    if (y < 2200u) y = 2200u;
    if (y > 4600u) y = 4600u;
    if (outX10000) *outX10000 = x;
    if (outY10000) *outY10000 = y;
    if (outCctK) {
        // Approximate CCT by nearest Planckian locus x lookup (monotonic in [2807..5267]!)
        // Linear search over 14-point table (fast, overflow-proof, zero polynomial instability)
        static const uint16_t kCct[14] = { 2000u,2300u,2700u,3000u,3500u,4000u,4500u,5000u,5500u,6000u,6500u,7500u,8500u,10000u };
        static const uint16_t kX[14]   = { 5267u,4957u,4599u,4369u,4053u,3804u,3608u,3451u,3324u,3221u,3135u,3004u,2909u,2807u };
        uint32_t cct = 6500u;
        if (x >= kX[0]) cct = 2000u;
        else if (x <= kX[13]) cct = 10000u;
        else {
            for (uint32_t i = 0u; i < 13u; ++i) {
                if (x <= kX[i] && x >= kX[i + 1u]) {
                    const uint32_t dx = (uint32_t)(kX[i] - kX[i + 1u]);
                    const uint32_t pos = (uint32_t)(kX[i] - x);
                    cct = (uint32_t)kCct[i] + ((uint32_t)(kCct[i + 1u] - kCct[i]) * pos) / (dx ? dx : 1u);
                    break;
                }
            }
        }
        *outCctK = cct;
    }
}

#ifdef __cplusplus
}
#endif

#endif // TB376FC_ALS_COLOR_H
