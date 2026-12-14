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

    // Active touch/scroll (3200 us GPU frame, 55 C die) -> active-touch floor OPP 8 (937 MHz, BW 9) + ActiveEff CPU
    step(20, true, true, 3200, false, true, 550);
    assert(out.tgtOpp == 8u && out.tgtBw == 9u && out.cpuTier == kA825CpuTierActiveEff && !out.thermalCapped);

    // Non-touch light active GPU (3200 us, !touchActive) after hold expiry stays cool at OPP 5 (688 MHz, BW 7)
    for (int i = 0; i < 65; ++i) step(20, false, true, 3200, false, true, 550);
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

    // Active touch with light (< 3.6 ms) frames: after 1.2s at OPP 11 steps smoothly to OPP 8 (BW 9)
    // and HOLDS OPP 8 while touchActive stays true (never drops to OPP 5 mid-gesture!)
    for (int i = 0; i < 61; ++i) stepEx(20, true, true, 2200, false, true, 650, 650, 600); // 1220 ms
    assert(out.tgtOpp == 8u && out.tgtBw == 9u);
    for (int i = 0; i < 30; ++i) stepEx(20, true, true, 2200, false, true, 650, 650, 600); // +600 ms still touching
    assert(out.tgtOpp == 8u && out.tgtBw == 9u);
    // Once touch lifts (!touchActive), non-touch light (< 3.6 ms) frames step cleanly 8 -> 5 (BW 7)
    for (int i = 0; i < 65; ++i) stepEx(20, false, true, 2200, false, true, 650, 650, 600); // +1300 ms no touch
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

    // Severe cap releases cleanly at <= 78.0 C (still soft-capped), soft cap clears at <= 70.0 C ->
    // active touch immediately lifts back to OPP 8 (937 MHz, BW 9), while non-touch stays OPP 5!
    step(20, true, true, 6000, false, true, 775);
    assert(out.thermalCapped && out.gpuThermalCapped && !out.severeThermal && out.tgtOpp == 5u);
    step(20, true, true, 3000, false, true, 700);
    assert(!out.thermalCapped && !out.gpuThermalCapped && !out.severeThermal &&
           out.tgtOpp == 8u && out.tgtBw == 9u && out.cpuTier == kA825CpuTierActiveEff);
    for (int i = 0; i < 65; ++i) step(20, false, true, 3000, false, true, 700);
    assert(out.tgtOpp == 5u && out.tgtBw == 7u && out.cpuTier == kA825CpuTierActiveEff);

    // Clean idle ramp-down: >= 600 ms -> OPP 3 (510 MHz, BW 6), >= 1200 ms -> OPP 1 (264 MHz, BW 3) + CPU Idle!
    stepEx(8, true, true, 7800, false, true, 650, 650, 620); // boost to OPP 11 first
    assert(out.tgtOpp == 11u);
    for (int i = 0; i < 31; ++i) step(20, false, false, 0, false, true, 520); // 620 ms idle
    assert(out.tgtOpp == 3u && out.tgtBw == 6u);
    for (int i = 0; i < 31; ++i) step(20, false, false, 0, false, true, 500); // 1240 ms idle
    assert(out.tgtOpp == 1u && out.tgtBw == 3u && out.cpuTier == kA825CpuTierIdle);

    // 4. Hardware OPP Table Consistency & Smooth Thermal Stair-Step (OPP 8 -> 7 -> 6 -> 5 -> 3)
    {
        static_assert(kA825OppCount == 12u, "Adreno 825 OPP table must have 12 entries");
        static_assert(kA825OppTable[3].khz == 510000u && kA825OppTable[3].vlvl == 0x080u, "OPP 3 SVS");
        static_assert(kA825OppTable[5].khz == 688000u && kA825OppTable[5].vlvl == 0x0e0u, "OPP 5 NOM");
        static_assert(kA825OppTable[6].khz == 763000u && kA825OppTable[6].vlvl == 0x100u, "OPP 6 NOM_L1");
        static_assert(kA825OppTable[7].khz == 873000u && kA825OppTable[7].vlvl == 0x140u, "OPP 7 NOM_L2");
        static_assert(kA825OppTable[8].khz == 937000u && kA825OppTable[8].vlvl == 0x180u, "OPP 8 TURBO");
        for (uint32_t idx = 1u; idx < kA825OppCount; ++idx) {
            assert(kA825OppTable[idx].khz > kA825OppTable[idx - 1u].khz);
            assert(kA825OppTable[idx].vlvl > kA825OppTable[idx - 1u].vlvl);
        }

        // 4a. Non-cpuSevere GPU thermal stair-step ramp UP (11 -> 10 -> 8 -> 7 -> 6 -> 5 -> 3)
        //     and hysteretic ramp DOWN (5 -> 6 -> 7 -> 8 -> 10), keeping <85 C hard rail at 83 C!
        Tb376fcA825SmoothGovState sst{};
        Tb376fcA825SmoothGovOutput sout{};
        uint64_t sMs = 100000u;
        auto sStep = [&](uint32_t dtMs, bool touch, bool busy, uint32_t gpuUs, bool heavy,
                         int32_t cpuD, int32_t gpuD, int32_t pkgD) {
            sMs += dtMs;
            Tb376fcA825SmoothGovInput in{};
            in.nowNs = sMs * UINT64_C(1000000);
            in.touchActive = touch;
            in.gpuBusy = busy;
            in.recentGpuUs = gpuUs;
            in.recentGpuSumUs = gpuUs;
            in.heavyCompHint = heavy;
            in.tsensValid = true;
            in.tsensCpuDeciC = cpuD;
            in.tsensGpuDeciC = gpuD;
            in.tsensMaxDeciC = pkgD;
            in.idleOppFloor = 1u;
            in.idleBwFloor = 3u;
            tb376fcA825EvalSmoothGovP14(&sst, &in, 0u, 200u, &sout);
        };

        sStep(8u, true, true, 9000u, true, 650, 680, 680);
        assert(sout.tgtOpp == 11u && sout.tgtBw == 11u && sout.gpuThermalCeilOpp == 11u);

        sStep(8u, true, true, 9000u, true, 680, 690, 690);
        assert(sout.tgtOpp == 10u && sout.tgtBw == 11u && sout.gpuThermalCeilOpp == 10u);

        // 73.0 C -> OPP 8 (937 MHz, vlvl 0x180, BW 11)
        sStep(8u, true, true, 9000u, true, 700, 730, 730);
        assert(sout.gpuThermalMid && !sout.gpuThermalStep7 && !sout.gpuThermalCapped && !sout.gpuThermalStep5);
        assert(sout.tgtOpp == 8u && sout.tgtBw == 11u && sout.gpuThermalCeilOpp == 8u);

        // 74.5 C -> OPP 7 (873 MHz, vlvl 0x140, BW 11)
        sStep(8u, true, true, 9000u, true, 710, 745, 745);
        assert(sout.gpuThermalMid && sout.gpuThermalStep7 && !sout.gpuThermalCapped && !sout.gpuThermalStep5);
        assert(sout.tgtOpp == 7u && sout.tgtBw == 11u && sout.gpuThermalCeilOpp == 7u);
        // Verify packed thermal cap reports exact OPP 7 ceiling -> zero wasted submit/retire wakes!
        const uint32_t pk7 = tb376fcA825PackThermalCapState(
            sout.thermalCapped, sout.cpuSevereThermal, sout.gpuThermalMid || sout.gpuThermalStep7,
            sout.gpuThermalCapped, sout.severeThermal, sout.gpuThermalCeilOpp);
        assert(tb376fcA825ThermalCapOppCeil(pk7) == 7u);
        assert(!tb376fcA825ShouldWakeDcvsOnSubmit(7u, 2u, 9000u, 9000u, true, true, true, 7u));
        assert(!tb376fcA825ShouldWakeDcvsOnRetire(7u, 9000u, 9000u, 7u));
        assert(tb376fcA825ShouldWakeDcvsOnSubmit(5u, 2u, 3000u, 3000u, false, false, true, 7u));

        // 76.0 C -> OPP 6 (763 MHz, vlvl 0x100, BW 11)
        sStep(8u, true, true, 9000u, true, 730, 760, 760);
        assert(sout.gpuThermalStep7 && sout.gpuThermalCapped && !sout.gpuThermalStep5 && !sout.severeThermal);
        assert(sout.tgtOpp == 6u && sout.tgtBw == 11u && sout.gpuThermalCeilOpp == 6u);
        const uint32_t pk6 = tb376fcA825PackThermalCapState(
            sout.thermalCapped, sout.cpuSevereThermal, sout.gpuThermalMid || sout.gpuThermalStep7,
            sout.gpuThermalCapped, sout.severeThermal, sout.gpuThermalCeilOpp);
        assert(tb376fcA825ThermalCapOppCeil(pk6) == 6u);
        assert(!tb376fcA825ShouldWakeDcvsOnSubmit(6u, 2u, 9000u, 9000u, true, true, true, 6u));
        assert(tb376fcA825ShouldWakeDcvsOnSubmit(5u, 2u, 3000u, 3000u, false, false, true, 6u));

        // 77.5 C -> OPP 5 (688 MHz, vlvl 0x0e0, BW 11) pre-severe thermal cushion
        sStep(8u, true, true, 9000u, true, 740, 775, 775);
        assert(sout.gpuThermalCapped && sout.gpuThermalStep5 && !sout.severeThermal);
        assert(sout.tgtOpp == 5u && sout.tgtBw == 11u && sout.gpuThermalCeilOpp == 5u);

        // Hysteretic cool-down from 77.5 C: holds OPP 5 at 75.5 C, steps to OPP 6 at 75.0 C,
        // holds OPP 6 at 74.0 C, steps to OPP 7 at 73.5 C, holds OPP 7 at 72.5 C, steps to OPP 8 at 72.0 C,
        // holds OPP 8 at 70.5 C, steps to OPP 10 at 70.0 C!
        sStep(8u, true, true, 9000u, true, 730, 755, 755);
        assert(sout.gpuThermalStep5 && sout.tgtOpp == 5u && sout.tgtBw == 11u);
        sStep(8u, true, true, 9000u, true, 730, 750, 750);
        assert(!sout.gpuThermalStep5 && sout.gpuThermalCapped && sout.tgtOpp == 6u && sout.tgtBw == 11u);
        sStep(8u, true, true, 9000u, true, 720, 740, 740);
        assert(sout.gpuThermalCapped && sout.tgtOpp == 6u && sout.tgtBw == 11u);
        sStep(8u, true, true, 9000u, true, 720, 735, 735);
        assert(!sout.gpuThermalCapped && sout.gpuThermalStep7 && sout.tgtOpp == 7u && sout.tgtBw == 11u);
        sStep(8u, true, true, 9000u, true, 710, 725, 725);
        assert(sout.gpuThermalStep7 && sout.tgtOpp == 7u && sout.tgtBw == 11u);
        sStep(8u, true, true, 9000u, true, 710, 720, 720);
        assert(!sout.gpuThermalStep7 && sout.gpuThermalMid && sout.tgtOpp == 8u && sout.tgtBw == 11u);
        sStep(8u, true, true, 9000u, true, 700, 705, 705);
        assert(sout.gpuThermalMid && sout.tgtOpp == 8u && sout.tgtBw == 11u);
        sStep(8u, true, true, 9000u, true, 700, 700, 700);
        assert(!sout.gpuThermalMid && sout.tgtOpp == 10u && sout.tgtBw == 11u);

        // Balanced severe safety rail: >= 79.0 C MUST immediately clamp to OPP 3 / BW 6 + CPU t1!
        sStep(8u, true, true, 15000u, true, 740, 790, 790);
        assert(sout.severeThermal && sout.tgtOpp == 3u && sout.tgtBw == 6u && sout.cpuTier == 1u);
        assert(sout.gpuThermalCeilOpp == 3u);
        const uint32_t pk3 = tb376fcA825PackThermalCapState(
            sout.thermalCapped, sout.cpuSevereThermal, sout.gpuThermalMid || sout.gpuThermalStep7,
            sout.gpuThermalCapped, sout.severeThermal, sout.gpuThermalCeilOpp);
        assert(tb376fcA825ThermalCapOppCeil(pk3) == 3u);

        // 4b. Decoupled cpuSevere (cpu=81 C) + warm GPU (73-77 C):
        //     Stair-steps cleanly 8 -> 7 -> 6 -> 5 -> 3 with >= 2.0 C hysteresis (zero 0.1 C LSB jitter!)
        Tb376fcA825SmoothGovState cst{};
        Tb376fcA825SmoothGovOutput cout{};
        uint64_t cMs = 200000u;
        auto cStep = [&](uint32_t dtMs, int32_t cpuD, int32_t gpuD, int32_t pkgD) {
            cMs += dtMs;
            Tb376fcA825SmoothGovInput in{};
            in.nowNs = cMs * UINT64_C(1000000);
            in.touchActive = true;
            in.gpuBusy = true;
            in.recentGpuUs = 8500u;
            in.recentGpuSumUs = 8500u;
            in.heavyCompHint = true;
            in.tsensValid = true;
            in.tsensCpuDeciC = cpuD;
            in.tsensGpuDeciC = gpuD;
            in.tsensMaxDeciC = pkgD;
            in.idleOppFloor = 1u;
            in.idleBwFloor = 3u;
            tb376fcA825EvalSmoothGovP14(&cst, &in, 0u, 200u, &cout);
        };
        cStep(8u, 810, 730, 810);
        assert(cout.cpuSevereThermal && !cout.severeThermal && cout.cpuTier == 1u);
        assert(cout.tgtOpp == 8u && cout.tgtBw == 11u);

        // 74.0 C under cpuSevere latches OPP 7; jittering back to 73.9 C holds OPP 7 (zero bounce!)
        cStep(8u, 810, 740, 810);
        assert(cout.cpuSevereThermal && cout.gpuThermalStep7 && !cout.gpuThermalCapped);
        assert(cout.tgtOpp == 7u && cout.tgtBw == 11u && cout.cpuTier == 1u);
        cStep(8u, 810, 739, 810);
        assert(cout.gpuThermalStep7 && cout.tgtOpp == 7u && cout.tgtBw == 11u);

        // 75.5 C under cpuSevere latches OPP 6; jittering back to 75.4 C holds OPP 6!
        cStep(8u, 810, 755, 810);
        assert(cout.gpuThermalCapped && !cout.gpuThermalStep5 && cout.tgtOpp == 6u && cout.tgtBw == 11u);
        cStep(8u, 810, 754, 810);
        assert(cout.gpuThermalCapped && cout.tgtOpp == 6u && cout.tgtBw == 11u);

        // 77.0 C under cpuSevere latches OPP 5; 79.0 C hard-clamps OPP 3 / BW 6!
        cStep(8u, 810, 770, 810);
        assert(cout.gpuThermalStep5 && !cout.severeThermal && cout.tgtOpp == 5u && cout.tgtBw == 11u);
        cStep(8u, 810, 790, 810);
        assert(cout.severeThermal && cout.tgtOpp == 3u && cout.tgtBw == 6u && cout.cpuTier == 1u);
    }

    std::printf("PASS: EPSS Thermal Governor + EPSS LUT + TSENS v2.8.0 + GPU OPP 8->7->6->5->3 Stair-Step ASan+UBSan\n");
    return 0;
}
