# TB376FC Board Support for UniXNU

English | [中文](README.zh-CN.md)

Open-source board support package, kernel drivers, upstream patch series, and
deterministic image-packaging toolchain for running **UniXNU** (iPadOS 27.0.1,
build `24A446`, `arm64e`) on the **Lenovo Xiaoxin Pad Pro 13 (TB376FC /
Qualcomm SM8735P)**.

This repository contains source code, build scripts, ABI descriptors, and
patches only. It ships zero Apple, Qualcomm, or device-extracted proprietary
firmware binaries or per-device calibration dumps (see
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for license attributions and
hardware-interoperability register tables). Paired with the companion
[`uefi-tb376fc`](https://github.com/KremeCN/uefi-tb376fc) UEFI firmware
repository, the shared
[`UniXNU-sm8735-common`](https://github.com/KremeCN/UniXNU-sm8735-common) SoC
profile repository, an external UniXNU checkout, Mesa and Metal2Vulkan
checkouts, an iOS SDK, and user-supplied stock/device assets, it reproducibly
builds a complete Android v4 `boot.img` and userspace GPU addon.

> [!WARNING]
> **Experimental Software — Data Persistence & RAM-Only Boot**
> - **Back up your device first:** This is experimental system software intended
>   for experienced developers. Although booting via `fastboot boot` does not
>   flash Android boot partitions, the running OS writes persistent state to
>   configured UFS Data extents (`SHNGDAT1`, NVRAM, COW, and swap). Ensure you
>   have a full backup and a working fastboot/recovery workflow before testing.
> - **Do NOT flash `boot.img`:** The assembled monolithic `boot.img` is
>   `105.0 MiB` (`110,071,808 B`, embedding the 48 MiB FAT32 ESP) for
>   **RAM-only `fastboot boot`**, whereas physical UFS `boot_a` / `boot_b`
>   partitions on TB376FC are `96 MiB` (`100,663,296 B`). Never run
>   `fastboot flash boot`.
> - **Target hardware & storage SKU:** Validated exclusively on the Lenovo
>   Xiaoxin Pad Pro 13 (`TB376FC`, `SM8735P`, **12 GiB LPDDR5X / 256 GB UFS 4.0**
>   Wi-Fi SKU). The UFS storage driver validates the on-disk `userdata` GPT
>   layout against the expected 256 GB partition geometry (`board.toml` and
>   `drivers/storage/Sm8735UfsRoProbe.h`) and refuses to mount mismatched
>   layouts. Compatibility with other storage SKUs or `SM8735`-family devices is
>   not claimed.

> **UniXNU Format 2 Support:** This repository provides Format 2 board metadata ([board.toml](board.toml)),
> kernel defconfig ([configs/tb376fc_defconfig](configs/tb376fc_defconfig)),
> board device tree ([dts/tb376fc.dts](dts/tb376fc.dts)), pinned `sm8735` SoC
> profile resolution ([feeds.toml](feeds.toml), [unixnu.lock](unixnu.lock)),
> four-layer XNU patch inheritance, native `arm64e` kernel + 14-driver archive
> compilation and retained-corecrypto `MH_FILESET` prelinking
> (`./unixnu build kernel` / `./unixnu build prelink`), the upstream packaging
> entrypoint ([scripts/package.sh](scripts/package.sh) `--check`), the
> structured porting record ([porting.toml](porting.toml)), and the firmware
> manifest ([proprietary-files.txt](proprietary-files.txt)). Full Android v4
> `boot.img` assembly builds UEFI firmware via `tools/build_uefi.py` in
> [`uefi-tb376fc`](https://github.com/KremeCN/uefi-tb376fc) and packs the final
> image via `tools/pack.py` in this repository (required for TB376FC's
> `DynamicBoot` trampoline and two-pass SEC + High-DRAM DXE UEFI layout).

## Overview

- **14 freestanding `arm64e` kernel driver components**:
  - **Graphics and display**: Adreno 825 GPU KMD with software priority
    scheduling, coherent direct-scanout tracking, VBlank latch protection,
    thermal stair-stepping, and GMU HFI/IFPC power management; 60/120 Hz
    ProMotion Dual-DSI DPU internal display (3504x2190) with per-surface pacing,
    `IOMobileFramebuffer` VBlank feedback, optional QSEED4 render scaling, and
    USB-C DisplayPort Alt-Mode external output (up to 3840x2160 at 60 Hz SDR
    with DP Audio).
  - **Media and audio**: Qualcomm Spectra CAMSS dual-camera driver (rear
    OV13B10 4K with GT9772 VCM continuous autofocus and front GC08A8
    1632x1224); Iris 3.3 / Venus VPU hardware 8-bit 4:2:0 H.264 and HEVC
    decoder; quad AW88461 orientation-aware speakers and WCD939x dual-microphone
    capture over ADSP AudioReach SPF.
  - **Connectivity, storage, input, and power**: WCN7750 2.4/5 GHz single-link
    Wi-Fi station and Bluetooth/BLE HID/SCO; DWC3 USB peripheral CDC-NCM
    networking, USB-OTG host HID/Mass Storage, and USB-C dock role switching;
    VerifiedRoot UFS 4.0 RO/RW storage with persistent NVRAM/COW and microSD
    support; PMK8550 smart battery telemetry, backlight, RTC, power/volume keys,
    EPSS CPU thermal/frequency governance, and S2Idle standby; Novatek SPI
    multi-touch, active stylus, LPWG tap-to-wake, and QSH IMU/ALS/Hall sensors.
- **Userspace graphics, media, and connectivity components**:
  - `NativeAdrenoMetal`, `metal2vulkan-runtime` (built deterministically via
    `tools/build_rust_bridge.py` and `tools/policies/Cargo.bridge.lock`), and
    Mesa Freedreno Turnip, packaged and 4 KiB-page signed by
    `tools/build_gpu_addon.py`.
  - `UVCAssistant` (`CMIOExtensionProvider` with Adreno 825 Metal GPU ISP
    demosaic) and `H6ISP.mediacapture` built from `drivers/camera/`.
  - `H8.videodecoder` (`drivers/video/vt/`), an iPadOS 27 `VideoToolbox`
    hardware 8-bit 4:2:0 H.264/HEVC decoder plug-in.
  - `sbin/BlueTool` (`drivers/connectivity/bt/userspace/BlueTool.c`), an
    in-repository Bluetooth daemon/CLI helper built by `tools/build.py`.
- **Production and verification builds**:
  - Production images (`--mode prod`) retain CDC-NCM networking and USB-OTG
    functionality without exposing the USB debug interface. Verification images
    (`--mode verify`) additionally enable the USB debug console and automated
    testing features, and support opt-in `PRF1` performance tracing
    (`tb376fc-perf-trace=1`). Both modes share the same kernel binary.
  - See [docs/build-guide.md](docs/build-guide.md) for configuration details
    and [docs/hardware-matrix.md](docs/hardware-matrix.md) for per-subsystem
    status tiers, validation coverage, and known limitations.
- **Host test and CI verification**:
  - `tools/test.py` runs 88 host verification targets (65 ASan+UBSan C/C++
    driver and XNU helper suites, 11 C11/C++17 header checks, and 12 repository
    hygiene, packaging, signing, lockfile, and trace-tooling checks), configured
    in `.github/workflows/ci.yml` and runnable locally.
  - `tools/build.py` cross-compiles all 18 kernel and userspace components and
    audits kernel objects for zero FP/SIMD instructions, zero `dc zva`
    instructions, zero stack-protector imports, and zero `__mod_init_func`
    sections.

## Quick Start

> [!NOTE]
> Running steps 1–2 (**host verification tests and repository hygiene**) does
> not require an iOS SDK, external device firmware, or Apple OS images — only
> standard host tools (`python3`, `clang`/`lld`/`llvm`, `g++`, `dtc`, `patch`,
> and `libssl-dev`). Steps 3–6 require the external checkouts, SDK, UEFI
> artifacts, and device/OS assets documented in
> [docs/build-guide.md](docs/build-guide.md).

```bash
# 1. Run all 88 host verification targets
python3 -B tools/test.py

# 2. Run the standalone repository hygiene and binary-blob check
python3 -B tools/check_hygiene.py

# 3. Cross-compile all 18 kernel and userspace components
python3 -B tools/build.py \
  --unixnu-root /path/to/UniXNU \
  --sdk-root /path/to/sdks/iphoneos-26.2 \
  --out-dir /tmp/tb376fc-build

# 4. Build the deterministic arm64e Rust Metal2Vulkan bridge archive
python3 -B tools/build_rust_bridge.py \
  --unixnu-root /path/to/UniXNU \
  --metal2vulkan-src /path/to/metal2vulkan \
  --sdk-root /path/to/sdks/iphoneos-26.2 \
  --out /tmp/tb376fc-bridge/libNativeMetalBridge_pac.a

# 5. Build the Metal + Turnip userspace GPU addon (2x determinism check)
python3 -B tools/build_gpu_addon.py \
  --unixnu-root /path/to/UniXNU \
  --mesa-src /path/to/UniXNU/.cache/mesa-work \
  --mesa-build /path/to/UniXNU/build/mesa-tu-ios27 \
  --bridge-archive /tmp/tb376fc-bridge/libNativeMetalBridge_pac.a \
  --sdk-root /path/to/sdks/iphoneos-26.2 \
  --static-trustcache /path/to/assets/static.trustcache \
  --system-trustcache /path/to/assets/system.trustcache \
  --out-dir /tmp/tb376fc-gpu-addon \
  --verify-determinism

# 6. Pack a production boot image (paired with uefi-tb376fc SEC + DXE outputs)
python3 -B tools/pack.py \
  --unixnu-root /path/to/UniXNU \
  --uefi-sec /tmp/tb376fc-uefi/TB376FCMinimalSec.efi \
  --uefi-fd /tmp/tb376fc-uefi/TB376FC_MINIMAL_DXE.fd \
  --assets-dir /path/to/assets \
  --firmware-dir /path/to/firmware \
  --gpu-addon /tmp/tb376fc-gpu-addon/gpuaddon.bin \
  --gpu-trustcache /tmp/tb376fc-gpu-addon/trustcache.bin \
  --sdk-root /path/to/sdks/iphoneos-26.2 \
  --mode prod \
  --out /tmp/boot-tb376fc-prod.img \
  --report-out /tmp/boot-tb376fc-prod.json
```

See [docs/build-guide.md](docs/build-guide.md) for prerequisite setup, external
asset preparation, `tools/prepare_app_cryptex_addon.py`, `--ufs-trust-anchors`,
and `--mode verify` usage.

## Documentation

- [docs/architecture.md](docs/architecture.md) — Boot chain, XNU fileset
  prelinking, `24A446` `arm64e` PAC ABI bridge, kernel safety invariants, and
  subsystem coordination.
- [docs/hardware-matrix.md](docs/hardware-matrix.md) — Per-subsystem support
  status, validation evidence levels, known limitations, and measured hardware
  baselines.
- [docs/build-guide.md](docs/build-guide.md) — Toolchains, external input
  preparation, reproducible build/pack workflow, and verification gates.
- [patches/README.md](patches/README.md) — Upstream patch series index (`xnu`,
  `unixnu`, `adreno-metal`, `turnip`, `metal2vulkan`).
- [CONTRIBUTING.md](CONTRIBUTING.md) — Contributor guidelines, kernel safety
  rules, and local CI commands.
- [SECURITY.md](SECURITY.md) — Security boundaries and vulnerability reporting
  policy.

## Repository Layout

| Directory | Contents |
|---|---|
| `drivers/audio/` | Quad AW88461 speakers, ADSP/SPF/GPR audio, WCD939x dual-mic capture ([README](drivers/audio/README.md)) |
| `drivers/camera/` | Qualcomm Spectra CAMSS kernel driver, `UVCAssistant` CMIO extension, `H6ISP` shim ([README](drivers/camera/README.md)) |
| `drivers/common/` | Shared QCOM IPC/SMMU/PAS bridge, late `OSMetaClass` registration, `IOAudio2Device` ABI, `PRF1` PerfTrace ring, standby coordination ([README](drivers/common/README.md)) |
| `drivers/connectivity/` | WCN7750 2.4/5 GHz Wi-Fi STA, Bluetooth/BLE HID/SCO + `BlueTool`, DWC3 USB device/OTG/dock/CDC-NCM, microSD ([README](drivers/connectivity/README.md)) |
| `drivers/display/` | DPU 120 Hz ProMotion internal display, pacing, ULPS, color pipeline, DP Alt-Mode and DP Audio ([README](drivers/display/README.md)) |
| `drivers/gpu/` | Adreno 825 KMD, priority scheduler, GMU HFI/IFPC, `NativeAdrenoPool`, iPadOS 27 Metal shim and tests ([README](drivers/gpu/README.md)) |
| `drivers/input/` | Novatek SPI touch, active stylus, LPWG tap-to-wake, SPMI power/volume keys ([README](drivers/input/README.md)) |
| `drivers/power/` | PMK8550 smart battery, dual-DSI backlight, RTC, EPSS governor, Iris 3.3 / Venus VPU decoder ([README](drivers/power/README.md)) |
| `drivers/sensors/` | QSH IMU (accel/gyro), ALS/color sensor, Hall smart-cover wake, peripheral helpers ([README](drivers/sensors/README.md)) |
| `drivers/storage/` | UFS 4.0 RO/RW storage, persistent NVRAM and COW store, verified block and memory helpers ([README](drivers/storage/README.md)) |
| `drivers/video/vt/` | iPadOS 27 `H8.videodecoder` `VideoToolbox` hardware 8-bit H.264/HEVC decoder plug-in and probe CLI ([README](drivers/video/vt/README.md)) |
| `patches/` | Upstream patches for XNU, UniXNU, AdrenoMetal, Turnip, and Metal2Vulkan ([README](patches/README.md)) |
| `tools/` | `test.py`, `check_hygiene.py`, `build.py`, `build_rust_bridge.py`, `build_gpu_addon.py`, `prepare_app_cryptex_addon.py`, `extract_sensor_registry.py`, `pack.py`, `abi_gen.py`, `codesign4k.py`, `retained_emit.py`, `perf/`, `boot_stub/`, `abi/`, `policies/` |
| `tests/` | Hygiene scanner tests (`test_check_hygiene.py`), pack/codesign tests (`test_pack_and_codesign.py`), and C11 XNU helper tests |
| `reports/` | Sanitized host test, packaging determinism, and hardware verification reports referenced by `porting.toml` |
| `configs/`, `dts/`, `scripts/` | Format 2 kernel configuration (`tb376fc_defconfig`), board device tree (`tb376fc.dts`), upstream `package.sh` entrypoint, and prelink regression policy |
| `board.toml`, `feeds.toml`, `unixnu.lock`, `local.toml.example`, `porting.toml`, `proprietary-files.txt`, `AGENTS.md` | UniXNU Format 2 board metadata, pinned `sm8735` SoC feed/lockfile, local override template, structured subsystem porting record, required firmware SHA-256 manifest, and contributor/agent guide |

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
  `AdrenoMetal` components), which retain the **MIT** license (see
  [LICENSES/MIT.txt](LICENSES/MIT.txt) and
  [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)).
- Upstream patch series under `patches/`, which follow their respective
  upstream project licenses (`APSL-2.0` for XNU in [LICENSES/APSL-2.0.txt](LICENSES/APSL-2.0.txt), `MIT` for AdrenoMetal /
  Turnip / Metal2Vulkan, and `BSD-2-Clause-Patent` for UniXNU; see
  [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)).
