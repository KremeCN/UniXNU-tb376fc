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
  -fno-builtin -fno-stack-protector -Os`): Adreno 825 GPU KMD + GMU HFI/IFPC
  (0 Hz S2Idle park), 120 Hz ProMotion DPU display + 4K60 DisplayPort Alt-Mode +
  DP Audio, Spectra CAMSS dual-sensor camera, quad AW88461 speaker audio +
  WCD939x dual-mic capture via ADSP/AudioReach SPF, WCN7750 Wi-Fi 7 +
  Bluetooth/BLE HID/SCO, DWC3 USB device/OTG host/CDC-NCM, UFS 4.0 storage +
  persistent NVRAM/COW, SDHC microSD, Venus VPU H.264/HEVC decoder, PMK8550 SPMI
  smart battery/backlight/RTC/keys, Novatek SPI 10-finger multi-touch + active
  stylus + palm rejection, and QSH IMU/ALS/Hall sensors.
- **Userspace graphics & camera stack**:
  - `NativeAdrenoMetal` (Metal bridge + `patches/adreno-metal/0001..0016` +
    iPadOS 27 shim) and Mesa Freedreno Turnip (`patches/turnip/0001..0004`)
    built by `tools/build_gpu_addon.py` with 4K Mach-O signing and 2x bit-exact
    determinism verification.
  - `UVCAssistant` (`CMIOExtensionProvider`, Adreno 825 Metal GPU ISP for both
    `420v` and `420f` full-range streams with reproducible AIR64 metallib
    generation) and `H6ISP.mediacapture` (photo + H.264 `.mov` video capture for
    rear and front sensors) built from `drivers/camera/`.
- **Zero-legacy standalone build, CI & packaging**:
  - `tools/test.py` runs **66 host verification targets** (53 ASan+UBSan C/C++
    driver & XNU helper test suites, 8 strict C11/C++17 header syntax checks, 2
    repository hygiene checks, 2 pack/codesign/guard verifiers, and 1 camera
    metallib reproducibility check), enforced continuously by
    `.github/workflows/ci.yml`.
  - `tools/build.py` cross-compiles all 17 components (14 kernel archives +
    `camera-ext` + `gpu-metal-shim` + `vpu-vt`, 19 artifacts, 96 TUs) and
    enforces 0 FP/SIMD, 0 `dc zva`, 0 stack-protector imports, and 0
    `__mod_init_func` sections.
  - `tools/pack.py` applies all 22 XNU patches, generates 5-family `24A446`
    arm64e PAC ABI bindings, links and prelinks the kernel fileset, and packs a
    deterministic Android v4 `boot.img` with strict `--mode prod` vs
    `--mode verify` isolation.

## Quick Start

```bash
# 1. Run all 66 host verification targets (53 ASan+UBSan suites + headers + tools + hygiene)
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
| `drivers/common/` | Shared QCOM IPC/SMMU/PAS bridge, late `OSMetaClass` registration, `IOAudio2Device` ABI, standby coordination ([README](drivers/common/README.md)) |
| `drivers/connectivity/` | WCN7750 Wi-Fi 7, Bluetooth/BLE HID/SCO, DWC3 USB device/OTG/CDC-NCM, microSD ([README](drivers/connectivity/README.md)) |
| `drivers/display/` | DPU 120 Hz ProMotion internal display, ULPS, color pipeline, DP Alt-Mode & DP Audio ([README](drivers/display/README.md)) |
| `drivers/gpu/` | Adreno 825 KMD, GMU HFI/IFPC, `NativeAdrenoPool`, iPadOS 27 Metal shim & tests ([README](drivers/gpu/README.md)) |
| `drivers/input/` | Novatek SPI touch + active stylus + LPWG tap-to-wake, SPMI power/volume keys ([README](drivers/input/README.md)) |
| `drivers/power/` | PMK8550 smart battery, dual-DSI backlight, RTC, EPSS governor, Venus VPU decoder ([README](drivers/power/README.md)) |
| `drivers/sensors/` | QSH IMU (accel/gyro), ALS/color sensor, Hall smart-cover wake, peripheral helpers ([README](drivers/sensors/README.md)) |
| `drivers/storage/` | UFS 4.0 RO/RW storage, persistent NVRAM & COW store, verified block & memory helpers ([README](drivers/storage/README.md)) |
| `patches/` | Clean `--fuzz=0` upstream patches for XNU, UniXNU, AdrenoMetal, Turnip, and Metal2Vulkan ([README](patches/README.md)) |
| `tools/` | `test.py`, `check_hygiene.py`, `build.py`, `build_gpu_addon.py`, `pack.py`, `abi_gen.py`, `codesign4k.py`, `retained_emit.py`, `boot_stub/`, `abi/`, `policies/` |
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
