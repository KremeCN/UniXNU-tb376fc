# TB376FC Board Support for UniXNU

Standalone open-source board support package, kernel drivers, upstream patch
series, and deterministic image-packaging toolchain for running **UniXNU**
(iPadOS 27.0.1 / build `24A446`, `arm64e`) on the **Lenovo Xiaoxin Pad Pro 13
(TB376FC / Qualcomm SM8735P)**.

This repository contains **source code, build scripts, ABI descriptors, and
patches only**. It ships zero Apple, Qualcomm, or device-extracted proprietary
firmware binaries or per-device calibration dumps (see
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for license attributions and
hardware-interoperability register tables). A complete bootable Android v4 `boot.img` and userspace GPU addon
can be built reproducibly from this repository together with an external
UniXNU checkout, Mesa checkout, iOS SDK, and user-supplied stock/device assets.

## Highlights

- **14 freestanding arm64e kernel driver components** (`-mgeneral-regs-only
  -fno-builtin -fno-stack-protector -Os`): Adreno 825 GPU KMD with
  dependency-preserving priority scheduler, LLCC scanout caching, cool 120 Hz
  DCVS with smooth warm-band `OPP 7 (873 MHz)` / `OPP 6 (763 MHz)` thermal
  stair-stepping (`< 85 C` hard safety rail), utility-priority (`pri=20`)
  touch-deferred pool scrubber, and GMU HFI/IFPC (0 Hz S2Idle park); 120 Hz
  ProMotion DPU display with instant first-touch `60 -> 120 Hz` ramp,
  per-surface pacing, XNU timer-slop pre-compensation & frame-rollover latch
  guard + 4K60 DisplayPort Alt-Mode (DisplayID parsing, dual-LM clock scaling,
  external DP LLCC scanout parity, deduplicated hot-unplug, gated
  `tb376fc-dp-max-hz`) + DP Audio; Spectra CAMSS rear OV13B10 4K (`3840x2160`)
  + GT9772 VCM CAF, OOM-safe live format-switch rollback, clean S2Idle
  sleep-abort, and front camera; quad AW88461 speaker audio (partial Phase-1
  `PWDN` rollback, idle SPF quiesce) + WCD939x dual-mic capture (dedicated
  Audio RPMh stream hold) via ADSP/AudioReach SPF; WCN7750 Wi-Fi 7 (with
  active-touch background RF scan deferral) + hardened Bluetooth/BLE HID/SCO;
  hardened DWC3 USB device/OTG host/dock/CDC-NCM; UFS 4.0 storage + persistent
  NVRAM/COW; SDHC microSD; Iris 3.3 / Venus VPU hardware H.264/HEVC decoder
  (`576 MHz` Lucid Evo PLL, dynamic scratch sizing, `1920x1080` HFI crop
  offsets, 16-slot multi-frame DPB reuse); PMK8550 SPMI smart battery
  (coalesced `IOPMPowerSource::updateStatus()`)/backlight/RTC/keys + calibrated
  cool asymmetric EPSS governor with warm-band Eff-core avoidance; Novatek SPI
  10-finger multi-touch + active stylus + palm rejection + lock-free ProMotion
  touch boost + 120.00 Hz deadline-paced touch benchmark profiles; and QSH
  IMU/ALS/Hall sensors with throttled diagnostic IORegistry churn.
- **Userspace graphics, camera & video stack**:
  - `NativeAdrenoMetal` (Metal bridge + `patches/adreno-metal/0001..0022` +
    iPadOS 27 shim, with RB0-ordered sync policy, prod Mach-trap scrub,
    `128`-slot / `288 MiB` RenderServer held-import fast path, deferred
    alias-VA FFI, zero-ARC `@package _commandBuffer` + 512-slot inline
    `TbMetalOwnerTable` + lifetime-immutable `_tbPurgeFixed`, 16-slot TLS
    encoder magazine, busy-coalescing `encodeFlush()` with per-CB
    `os_unfair_lock`-ordered cross-thread `EncodeBatch` handoff, encoder
    hot-path dedup, Rust dependency batching, and async RenderServer encoding
    default) and Mesa Freedreno Turnip (`patches/turnip/0001..0011`, with NoBin
    GMEM policy, exact-height linear RT GMEM + predicated A8xx hybrid
    interior-row `BLIT_EVENT` + CCU-invalidation/WFI/native-clear hardening +
    1.5x linear SYSMEM RMW bandwidth weighting, fragment-hash autotune prior
    table, A825 `AVOID_CCU` Depth-CCU clamp [`992 KiB`] + 8-entry tiling cache,
    lazy `patchpoints_ctx` & dynamic input-attachment draw states,
    `StoreDontCare`, `TILE6_3+UBWC 5.0`, FP16 + vector fragment-output lowering,
    single-reap monotonic FIFO fence pruning, and mode-aware BO cache) built by
    `tools/build_gpu_addon.py` with 4K Mach-O signing and 2x bit-exact
    determinism verification.
  - `UVCAssistant` (`CMIOExtensionProvider`, 12x faster Adreno 825 Metal GPU ISP
    demosaic for `420v` and `420f`, rear 4K `3840x2160` + BT.709 color metadata
    + GT9772 VCM CAF, OOM-safe live format switching, reproducible AIR64
    metallib) and `H6ISP.mediacapture` (photo + H.264 `.mov` video capture for
    rear and front sensors) built from `drivers/camera/`.
  - `H8.videodecoder` (`drivers/video/vt/`): live-verified iPadOS 27
    `VideoToolbox` hardware H.264/HEVC decoder plug-in backed by the `576 MHz`
    Qualcomm Iris 3.3 VPU (`auto=(1,1) hw=1 iosurf=1`, synchronous teardown on
    `VTDecompressionSessionInvalidate`, 10-frame sequential IDR+9P at
    `6.44 ms/frame` [`~155 FPS`], `1920x1080` Main CABAC with exact display
    crop [`23.45 ms`], 8-bit Main HEVC [`9.81 ms`], 0 leaks, 0 SMMU faults).
- **Verified 120 Hz smoothness & reliability**:
  - Final post-hardening counterbalanced 3x `AB/BA/AB` native `3504x2190`
    profiling (`33.3 C` cold-matched, `DPU_LATCH`, `0` dropped events, `100.00%`
    causal CB<->Fence, untouched daily `79 C` thermal ladder) sweeps **9/9**
    runs (`66.58 -> 71.16` 4-Scene Pooled AG FPS [`+6.9%`], Lean `gpu_exec`
    Mean/P99 `-28.3%/-17.3%`, `kmd_queue_wait` P99 `-34.4%`, causal
    `touch_to_latch` P50 `-2.14 ms`; Full `5/5` named scenarios `OK`,
    `metal_encode_cpu` P99 `-29.7%`, `metal_queue_wait` P99 `-63.3%`),
    sustained across a matched 15x (>17-minute) thermal soak (**15/15** wins,
    hot steady-state 4-Scene AG `63.94 -> 68.28 FPS` [`+6.8%`], `4/4`
    continuity scenarios `OK`, `CONTROL_CENTER` P99 `-14.4%`, `-1.5 C` CPU /
    `-1.1 C` GPU cooler, `+0.71` GPU OPP, `0` hangs, `0` SMMU faults),
    `backboardd` A720-Big residency **`85.5-93.9%`**, `0x7102` CPU cache-flush
    traffic **`-98.2%`**, instant first-touch `60 -> 120 Hz` ProMotion ramp
    (`rsn=1 sk=0 uf=(0,0)`), DPU `>= 80`-line latch overshoots
    **`17.5% -> 0.00-0.05%`**, and `7/7` final lossless `FBCAP001` `3504x2190`
    scene-progression frames (`validate_fbcap=VALID`, `blk16=0`, `hrow=0`).
- **Zero-legacy standalone build, CI, diagnostics & packaging**:
  - `tools/test.py` runs **85 host verification targets** (64 ASan+UBSan C/C++
    driver & XNU helper test suites, 11 strict C11/C++17 header syntax checks,
    and 10 hygiene, pack/codesign/guard, camera metallib, VPU VideoToolbox pack,
    and trace-tooling (`analyze_perf_trace`, `usb_perf_client`,
    `compare_ab_runs`, `test_perf_tools`) self-test checks), enforced
    continuously by `.github/workflows/ci.yml`.
  - `tools/build.py` cross-compiles all 17 components (14 kernel archives +
    `camera-ext` + `gpu-metal-shim` + `vpu-vt`, 19 artifacts, 97 TUs) and
    enforces 0 FP/SIMD, 0 `dc zva`, 0 stack-protector imports, and 0
    `__mod_init_func` sections.
  - `tools/perf/` (`analyze_perf_trace.py`, `usb_perf_client.py`,
    `compare_ab_runs.py`) pulls and analyzes binary `PRF1` kernel traces when
    enabled via diagnostic-only `tb376fc-perf-trace=1` (0 RAM when disabled,
    explicitly forbidden in `--mode prod`).
  - `tools/pack.py` applies all 22 XNU patches, generates 5-family `24A446`
    arm64e PAC ABI bindings, links and prelinks the kernel fileset, and packs a
    deterministic Android v4 `boot.img` with strict `--mode prod` vs
    `--mode verify` isolation.

## Quick Start

```bash
# 1. Run all 85 host verification targets (64 ASan+UBSan suites + 11 headers + 10 hygiene/tooling checks)
python3 -B tools/test.py

# 2. Run repository hygiene & binary-blob check standalone
python3 -B tools/check_hygiene.py

# 3. Cross-compile all 17 components (14 kernel archives + camera-ext + gpu-metal-shim + vpu-vt)
python3 -B tools/build.py \
  --unixnu-root /path/to/UniXNU \
  --sdk-root /path/to/sdks/iphoneos-26.2 \
  --out-dir /tmp/tb376fc-build

# 4. Build the deterministic Metal + Turnip userspace GPU addon (2x verified)
python3 -B tools/build_gpu_addon.py \
  --unixnu-root /path/to/UniXNU \
  --mesa-src /path/to/mesa \
  --mesa-build /path/to/mesa-build-arm64e \
  --bridge-archive /path/to/libNativeMetalBridge_pac.a \
  --sdk-root /path/to/sdks/iphoneos-26.2 \
  --static-trustcache /path/to/assets/static.trustcache \
  --system-trustcache /path/to/assets/system.trustcache \
  --out-dir /tmp/tb376fc-gpu-addon \
  --verify-determinism

# 5. Pack a clean production boot image (zero test/debug flags or test harnesses)
python3 -B tools/pack.py \
  --unixnu-root /path/to/UniXNU \
  --assets-dir /path/to/assets \
  --firmware-dir /path/to/firmware \
  --gpu-addon /tmp/tb376fc-gpu-addon/gpuaddon.bin \
  --gpu-trustcache /tmp/tb376fc-gpu-addon/trustcache.bin \
  --sdk-root /path/to/sdks/iphoneos-26.2 \
  --mode prod \
  --out /tmp/boot-tb376fc-prod.img \
  --report-out /tmp/boot-tb376fc-prod.json
```

See [docs/build-guide.md](docs/build-guide.md) for full prerequisite details,
external asset contracts, and `--mode verify` usage.

## Documentation

- [docs/architecture.md](docs/architecture.md) — Boot flow, XNU fileset
  prelinking, `24A446` arm64e PAC ABI bridge, kernel safety gates, and power /
  memory / display architecture.
- [docs/hardware-matrix.md](docs/hardware-matrix.md) — Subsystem-by-subsystem
  hardware support status, SoC blocks, boot arguments, host test coverage, and
  verified runtime metrics.
- [docs/build-guide.md](docs/build-guide.md) — Toolchains, external input
  layout, reproducible build/pack workflow, and verification gates.
- [patches/README.md](patches/README.md) — Unified upstream patch series index
  (`xnu`, `unixnu`, `adreno-metal`, `turnip`, `metal2vulkan`).
- [CONTRIBUTING.md](CONTRIBUTING.md) — Contributor guidelines, kernel safety
  invariants, and local CI verification commands.
- [SECURITY.md](SECURITY.md) — Security boundaries and vulnerability reporting
  policy.

## Repository Layout

| Directory | Contents |
|---|---|
| `drivers/audio/` | Quad AW88461 speakers, ADSP/SPF/GPR audio, WCD939x dual-mic capture ([README](drivers/audio/README.md)) |
| `drivers/camera/` | Qualcomm Spectra CAMSS kernel driver, `UVCAssistant` CMIO extension, `H6ISP` shim ([README](drivers/camera/README.md)) |
| `drivers/common/` | Shared QCOM IPC/SMMU/PAS bridge, late `OSMetaClass` registration, `IOAudio2Device` ABI, opt-in `PRF1` PerfTrace ring, standby coordination ([README](drivers/common/README.md)) |
| `drivers/connectivity/` | WCN7750 Wi-Fi 7, Bluetooth/BLE HID/SCO, DWC3 USB device/OTG/dock/CDC-NCM, microSD ([README](drivers/connectivity/README.md)) |
| `drivers/display/` | DPU 120 Hz ProMotion internal display, pacing, ULPS, color pipeline, DP Alt-Mode & DP Audio ([README](drivers/display/README.md)) |
| `drivers/gpu/` | Adreno 825 KMD, priority scheduler, GMU HFI/IFPC, `NativeAdrenoPool`, iPadOS 27 Metal shim & tests ([README](drivers/gpu/README.md)) |
| `drivers/input/` | Novatek SPI touch + active stylus + LPWG tap-to-wake + 120 Hz touch benchmark gestures, SPMI power/volume keys ([README](drivers/input/README.md)) |
| `drivers/power/` | PMK8550 smart battery, dual-DSI backlight, RTC, calibrated EPSS governor, Iris 3.3 / Venus VPU decoder ([README](drivers/power/README.md)) |
| `drivers/sensors/` | QSH IMU (accel/gyro), ALS/color sensor, Hall smart-cover wake, peripheral helpers ([README](drivers/sensors/README.md)) |
| `drivers/storage/` | UFS 4.0 RO/RW storage, persistent NVRAM & COW store, verified block & memory helpers ([README](drivers/storage/README.md)) |
| `drivers/video/vt/` | iPadOS 27 `H8.videodecoder` `VideoToolbox` hardware H.264/HEVC decoder plug-in & probe CLI ([README](drivers/video/vt/README.md)) |
| `patches/` | Clean `--fuzz=0` upstream patches for XNU, UniXNU, AdrenoMetal, Turnip, and Metal2Vulkan ([README](patches/README.md)) |
| `tools/` | `test.py`, `check_hygiene.py`, `build.py`, `build_gpu_addon.py`, `pack.py`, `abi_gen.py`, `codesign4k.py`, `retained_emit.py`, `perf/` (`analyze_perf_trace.py`, `usb_perf_client.py`, `compare_ab_runs.py`), `boot_stub/`, `abi/`, `policies/` |
| `tests/` | Hygiene scanner tests (`test_check_hygiene.py`), pack/codesign tests (`test_pack_and_codesign.py`), and ISO C11 XNU helper tests (`test_warm_ls_stamp.c`, `test_psci_deep_idle.c`, `test_native_swap_guard.c`) |

## External Assets & Legal Notice

This project is an independent open-source hardware enablement effort and is
not affiliated with Apple Inc., Qualcomm Technologies, Inc., or Lenovo Group
Ltd. Users must supply their own lawfully obtained Apple OS payloads, stock
device boot image, and device firmware blobs outside this repository via the
CLI arguments documented in [docs/build-guide.md](docs/build-guide.md).

## License

All original source code, scripts, and documentation in this repository are
licensed under the **BSD-2-Clause-Patent** license (see [LICENSE](LICENSE)),
except:

- Files explicitly marked `SPDX-License-Identifier: MIT` under `drivers/gpu/`
  (derived from or integrated with MIT-licensed upstream UniXNU `Adreno740` /
  `AdrenoMetal` components), which retain the **MIT** license.
- Upstream patch series under `patches/`, which follow their respective
  upstream project licenses (`APSL-2.0` for XNU in [LICENSES/APSL-2.0.txt](LICENSES/APSL-2.0.txt), `MIT` for AdrenoMetal /
  Turnip / Metal2Vulkan, and `BSD-2-Clause-Patent` for UniXNU).
