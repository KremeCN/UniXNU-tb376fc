// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <cassert>
#include <cstdint>
#include <cstdio>
#include "Tb376fcAdreno825Internal.h"

int main() {
    // 1. TSENS v2.8.0 12-bit signed two's complement decode
    int32_t dC = 0;
    assert(tb376fcA825DecodeTsensV2((1u << 21) | 385u, &dC) && dC == 385);        // +38.5 C
    assert(tb376fcA825DecodeTsensV2((1u << 21) | 0u, &dC) && dC == 0);            // 0.0 C
    assert(tb376fcA825DecodeTsensV2((1u << 21) | 0xfceu, &dC) && dC == -50);      // -5.0 C
    assert(!tb376fcA825DecodeTsensV2(385u, &dC));                                 // VALID bit 21 == 0
    assert(!tb376fcA825DecodeTsensV2((1u << 21) | 1300u, &dC));                   // > 125.0 C out of range
    assert(!tb376fcA825DecodeTsensV2((1u << 21) | 0xe70u, &dC));                  // -40.0 C out of range

    // 2. SM8735 4-domain EPSS LUT picker (including single-core boost exclusion + prime headroom)
    const uint32_t dom0Mhz[5]   = { 364, 700, 1200, 1500, 2016 };
    const uint32_t dom0Cores[5] = { 0,   0,   0,    0,    1 }; // row 4 is single-core only
    assert(tb376fcA825PickEpssRow(dom0Mhz, dom0Cores, 5, 0, 700) == 1u);
    assert(tb376fcA825PickEpssRow(dom0Mhz, dom0Cores, 5, 0, 1500) == 3u);
    assert(tb376fcA825PickEpssRow(dom0Mhz, dom0Cores, 5, 0, 2050) == 3u); // skips cores==1 row 4!

    const uint32_t dom2Mhz[5]   = { 480, 800, 1600, 3014, 3206 };
    const uint32_t dom2Cores[5] = { 1,   1,   1,    1,    1 };
    assert(tb376fcA825PickEpssRow(dom2Mhz, dom2Cores, 5, 2, 800) == 1u);
    assert(tb376fcA825PickEpssRow(dom2Mhz, dom2Cores, 5, 2, 3300) == 3u); // 1 step below 3206 MHz peak

    // 3. Dynamic Cool GPU DCVS + CPU EPSS + Hysteresis & Per-Domain Thermal Caps
    A825GovState st{};
    A825GovOutput out{};
    uint64_t tNs = UINT64_C(1000000000);
    auto stepEx = [&](uint32_t dtMs, bool touch, bool gpu, uint32_t gpuUs, bool turbo,
                      bool tValid, int32_t tMax, int32_t tCpu, int32_t tGpu) {
        tNs += static_cast<uint64_t>(dtMs) * 1000000ull;
        A825GovInput in{};
        in.nowNs = tNs; in.touchActive = touch; in.gpuBusy = gpu; in.recentGpuUs = gpuUs;
        in.launchTurboActive = turbo; in.tsensValid = tValid;
        in.tsensMaxDeciC = tMax; in.tsensCpuDeciC = tCpu; in.tsensGpuDeciC = tGpu;
        in.idleOppFloor = 1u; in.idleBwFloor = 3u;
        tb376fcA825EvalGovernor(&st, &in, &out);
    };
    auto step = [&](uint32_t dtMs, bool touch, bool gpu, uint32_t gpuUs, bool turbo, bool tValid, int32_t tDeci) {
        stepEx(dtMs, touch, gpu, gpuUs, turbo, tValid, tDeci, 0, 0);
    };

    // Active normal touch/scroll (3200 us GPU frame, 55 C die) -> cool OPP 5 (688 MHz) + ActiveEff CPU
    step(20, true, true, 3200, false, true, 550);
    assert(out.tgtOpp == 5u && out.tgtBw == 7u && out.cpuTier == kA825CpuTierActiveEff && !out.thermalCapped);

    // Boot CPU launch turbo while GPU is idle >= 1.2s and die < 68 C -> CPU LaunchTurbo (t3) + GPU OPP 1!
    for (int i = 0; i < 65; ++i) stepEx(20, false, false, 0, true, true, 550, 550, 460);
    assert(out.tgtOpp == 1u && out.tgtBw == 3u && out.cpuTier == kA825CpuTierLaunchTurbo &&
           !out.turboThermalBlocked && !out.thermalCapped);

    // Proactive 68 C Turbo Soft-Yield (t3 -> t2 BEFORE 78 C ThermalCap!):
    // Prevents 93-97 C boot junction spikes while keeping sustained N3E knee (t2) + GPU OPP 1!
    stepEx(20, false, false, 0, true, true, 680, 680, 520);
    assert(out.tgtOpp == 1u && out.tgtBw == 3u && out.cpuTier == kA825CpuTierActiveEff &&
           out.turboThermalBlocked && !out.thermalCapped && !out.gpuThermalCapped);
    // Hysteresis holds t2 at 64 C (no t3<->t2 bounce!)
    stepEx(20, false, false, 0, true, true, 640, 640, 510);
    assert(out.tgtOpp == 1u && out.cpuTier == kA825CpuTierActiveEff && out.turboThermalBlocked && !out.thermalCapped);
    // Clears cleanly at <= 60 C -> resumes LaunchTurbo (t3)
    stepEx(20, false, false, 0, true, true, 600, 600, 490);
    assert(out.tgtOpp == 1u && out.cpuTier == kA825CpuTierLaunchTurbo && !out.turboThermalBlocked && !out.thermalCapped);

    // Backup 78 C TSENS CPU soft cap STILL strictly gates boot turbo -> CPU ThermalCap (t1), GPU still OPP 1!
    stepEx(20, false, false, 0, true, true, 785, 785, 490);
    assert(out.tgtOpp == 1u && out.tgtBw == 3u && out.cpuTier == kA825CpuTierThermalCap &&
           out.thermalCapped && out.turboThermalBlocked && !out.gpuThermalCapped);
    // Cool to 69.5 C -> clears 78 C ThermalCap (back to t2 while turboThermalBlocked still active!)
    stepEx(20, false, false, 0, true, true, 695, 695, 480);
    assert(out.tgtOpp == 1u && out.cpuTier == kA825CpuTierActiveEff && !out.thermalCapped && out.turboThermalBlocked);
    // Cool to 59.0 C -> clears turboThermalBlocked -> resumes LaunchTurbo (t3)!
    stepEx(20, false, false, 0, true, true, 590, 590, 470);
    assert(out.tgtOpp == 1u && out.cpuTier == kA825CpuTierLaunchTurbo && !out.thermalCapped && !out.turboThermalBlocked);

    // Active GPU + launch turbo: < 68 C gets t3, >= 68 C stays cleanly in t2 (no 78 C spike on app open!)
    stepEx(20, false, true, 3000, true, true, 620, 620, 550);
    assert(out.tgtOpp == 5u && out.cpuTier == kA825CpuTierLaunchTurbo);
    stepEx(20, false, true, 3000, true, true, 700, 700, 600);
    assert(out.tgtOpp == 5u && out.cpuTier == kA825CpuTierActiveEff && out.turboThermalBlocked && !out.thermalCapped);
    stepEx(20, false, true, 3000, false, true, 590, 590, 540); // reset turboThermalBlocked

    // 120 Hz budget step-up: >3600 -> OPP 8, >5200 -> OPP 10, >7000 (<75C GPU) -> OPP 11
    stepEx(8, true, true, 4000, false, true, 640, 640, 580);
    assert(out.tgtOpp == 8u && out.tgtBw == 9u);
    stepEx(8, true, true, 5600, false, true, 680, 680, 620);
    assert(out.tgtOpp == 10u && out.tgtBw == 11u);
    stepEx(8, true, true, 7400, false, true, 730, 730, 660);
    assert(out.tgtOpp == 11u && out.tgtBw == 11u);

    // Monotonic Hold: at OPP 11, a 4800 us (> 4500 us) frame holds OPP 11 (NO 11->8->11 oscillation!)
    stepEx(8, true, true, 4800, false, true, 730, 730, 660);
    assert(out.tgtOpp == 11u && out.tgtBw == 11u);

    // Avoid Camping at OPP 11 on Light 3.77 ms Frames (light-frame boost floor):
    // After 1.2s of 3800 us (<= 4500 us) frames, steps smoothly OPP 11 -> OPP 8 (0x180) and holds OPP 8 on 4600 us!
    for (int i = 0; i < 61; ++i) stepEx(20, true, true, 3800, false, true, 700, 700, 660); // 1220 ms
    assert(out.tgtOpp == 8u && out.tgtBw == 9u);
    for (int i = 0; i < 30; ++i) stepEx(20, true, true, 4600, false, true, 700, 700, 660); // holds OPP 8 cleanly
    assert(out.tgtOpp == 8u && out.tgtBw == 9u);

    // Re-boost to OPP 11 and verify 500 ms inter-frame / inter-sweep gap survival!
    stepEx(8, true, true, 7400, false, true, 700, 700, 640);
    assert(out.tgtOpp == 11u && out.tgtBw == 11u);
    for (int i = 0; i < 25; ++i) stepEx(20, false, false, 0, false, true, 700, 700, 640); // 500 ms gap
    assert(out.tgtOpp == 11u && out.tgtBw == 11u);

    // Decoupled CPU vs GPU Soft Thermal Cap: spiky 80 C CPU core caps CPU to t1, keeps cool 68 C GPU at OPP 11!
    stepEx(8, true, true, 7800, false, true, 800, 800, 680);
    assert(out.thermalCapped && !out.gpuThermalCapped && !out.severeThermal);
    assert(out.cpuTier == kA825CpuTierThermalCap && out.tgtOpp == 11u && out.tgtBw == 11u);
    // Clear CPU soft cap <= 70 C
    stepEx(8, true, true, 7800, false, true, 690, 690, 660);
    assert(!out.thermalCapped && out.cpuTier == kA825CpuTierActiveEff && out.tgtOpp == 11u);

    // Active Gradual 1-tier Step-down after 1.2s of light (< 3.6 ms) frames: 11 -> 8 (400ms) -> 5
    for (int i = 0; i < 61; ++i) stepEx(20, true, true, 2200, false, true, 650, 650, 600); // 1220 ms
    assert(out.tgtOpp == 8u && out.tgtBw == 9u);
    for (int i = 0; i < 21; ++i) stepEx(20, true, true, 2200, false, true, 650, 650, 600); // +420 ms
    assert(out.tgtOpp == 5u && out.tgtBw == 7u);

    // Freshly Retired Slow Frame on !touch && !gpuBusy tick MUST NOT be discarded!
    stepEx(8, false, false, 12000, false, true, 720, 720, 680);
    assert(out.tgtOpp == 11u && out.tgtBw == 11u);

    // GPU die >= 75.0 C avoids 0x1b0 OPP 11, uses OPP 10 (1100 MHz, BW 11)!
    stepEx(8, true, true, 7800, false, true, 755, 755, 755);
    assert(out.tgtOpp == 10u && out.tgtBw == 11u);

    // GPU + CPU soft thermal cap engages at >= 78.0 C -> caps GPU <= OPP 5 & CPU = ThermalCap!
    step(20, true, true, 8500, true, true, 780);
    assert(out.thermalCapped && out.gpuThermalCapped && !out.severeThermal &&
           out.tgtOpp == 5u && out.tgtBw == 7u && out.cpuTier == kA825CpuTierThermalCap);

    // Hysteresis holds soft cap at 73.0 C die
    step(20, true, true, 7000, true, true, 730);
    assert(out.thermalCapped && out.gpuThermalCapped && !out.severeThermal &&
           out.tgtOpp == 5u && out.cpuTier == kA825CpuTierThermalCap);

    // Severe thermal >= 86.0 C pkg -> caps GPU <= OPP 3 & CPU = ThermalCap
    step(20, true, true, 8000, false, true, 860);
    assert(out.severeThermal && out.tgtOpp == 3u && out.tgtBw == 6u && out.cpuTier == kA825CpuTierThermalCap);

    // Severe cap releases cleanly at <= 78.0 C (still soft-capped), soft cap clears at <= 70.0 C!
    step(20, true, true, 6000, false, true, 775);
    assert(out.thermalCapped && out.gpuThermalCapped && !out.severeThermal && out.tgtOpp == 5u);
    step(20, true, true, 3000, false, true, 700);
    assert(!out.thermalCapped && !out.gpuThermalCapped && !out.severeThermal &&
           out.tgtOpp == 5u && out.cpuTier == kA825CpuTierActiveEff);

    // Clean idle ramp-down: >= 600 ms -> OPP 3 (510 MHz, BW 6), >= 1200 ms -> OPP 1 (264 MHz, BW 3) + CPU Idle!
    stepEx(8, true, true, 7800, false, true, 650, 650, 620); // boost to OPP 11 first
    assert(out.tgtOpp == 11u);
    for (int i = 0; i < 31; ++i) step(20, false, false, 0, false, true, 520); // 620 ms idle
    assert(out.tgtOpp == 3u && out.tgtBw == 6u);
    for (int i = 0; i < 31; ++i) step(20, false, false, 0, false, true, 500); // 1240 ms idle
    assert(out.tgtOpp == 1u && out.tgtBw == 3u && out.cpuTier == kA825CpuTierIdle);

    std::printf("PASS: EPSS Thermal Governor + EPSS LUT + TSENS v2.8.0 ASan+UBSan (68C t3->t2 yield, opp11->8 4.5ms, 1200ms hold, 500ms gap, 78C/86C rails, idle=opp1/t0)\n");
    return 0;
}
