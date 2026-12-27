# UniXNU-tb376fc Build & Packaging Guide

This guide explains how to run the host unit test suite, cross-compile all
kernel and userspace components, build the deterministic GPU userspace addon,
prepare external board/OS assets, and pack an Android v4 `boot.img` from
`UniXNU-tb376fc/`, `uefi-tb376fc/`, and user-supplied upstream/device inputs.

## 1. Prerequisites

### Host Tools

- **Linux x86_64/arm64 host** with Python 3.11+ (`tomllib` stdlib), GNU
  `patch`, `mtools` (`mformat`, `mmd`, `mcopy`, `mdir`), `dosfstools`
  (`fsck.fat`), and OpenSSL development headers (`libssl-dev` / `-lcrypto` for
  `test_ufs_storage`).
- **Host Clang/LLVM** for ASan+UBSan unit tests, freestanding AArch64
  `boot_stub` compilation, and `check_camera_metallib`: `clang`, `clang++`,
  `ld.lld`, `llvm-nm`, and `llvm-as`.
- **Rust Nightly + `rust-src`** for `tools/build_rust_bridge.py`: `cargo` and
  `rustc` supporting `-Z build-std=std,panic_unwind` targeting
  `arm64e-apple-ios`.
- **UniXNU Cross-Toolchain** (overrideable via CLI flags or environment
  variables):
  - `UNIXNU_LLVM_BIN` (default `/opt/unixnu-linux/llvm/bin`): `clang`,
    `clang++`, `llvm-objcopy`, `llvm-objdump`.
  - `UNIXNU_CLT_BIN` (default `/opt/unixnu-linux/CommandLineTools/usr/bin`):
    Apple/cctools `ld`, `ar`, `nm`, `otool`, `strip`.

### External Checkouts (Read-Only Inputs)

None of the build scripts modify external checkouts or the `UniXNU-tb376fc/`
working tree; patching and intermediate compilation run inside temporary
directories or `--out-dir`.

1. **`--unixnu-root` (`UNIXNU_ROOT`)**: A pre-built UniXNU checkout (upstream
   `UniXNU@7b12379` with `patches/unixnu/` top-level and submodule patches
   applied — see [patches/README.md](../patches/README.md)) containing:
   - Built XNU object tree (`out/**/build/xnu/ios-obj/DEVELOPMENT_ARM64_*` with
     `link.filelist`, `.LDFLAGS`, `*.json` compile recipes, and
     `fileset-reference/mach.release.*.unstripped.noctf`).
   - `out/feeds/IOStorageFamily-*/IOBlockStorageDevice.cpp`.
   - `profiles/os/ipados-27.0.1-24A446/profile.toml`, `kits/XnuPrelink/`,
     `drivers/{ArmCpu,AdrenoMetal,Adreno740,RamBlock,GopFramebuffer,QcomGeniSpi,SoftwareAES,AppleKeyStoreState}`,
     `kits/{AdrenoPM4,VerifiedRoot}`, and
     `scripts/{macho-self-bind-weak-imports.py,rust-pac-rewrite.py,build-turnip-darwin.py,make-adt.py,prepare-owner-data-fixture.py,make-owner-trust-bundle.py}`.
2. **UEFI Firmware (`uefi-tb376fc`)**: Built reproducibly from the companion
   `uefi-tb376fc` repository (`python3 -B tools/build_uefi.py --unixnu-root
   /path/to/UniXNU --out-dir /tmp/tb376fc-uefi --verify-determinism`) and
   passed to `tools/pack.py` via `--uefi-sec` and `--uefi-fd`.
3. **`--sdk-root` (`IPHONEOS_SDK_ROOT`)**: iOS SDK directory containing
   `iPhoneOS.sdk/` (frameworks and `CoreMediaIO.tbd` for `camera-ext`),
   `iPhoneOS-ld64.sdk/`, and `darwin/` (`libclang_rt.ios.a`).
4. **GPU Addon Inputs** (for `tools/build_rust_bridge.py` and
   `tools/build_gpu_addon.py`):
   - `--metal2vulkan-src`: Pinned `metal2vulkan@87a869f7fc4b` git checkout
     (`https://github.com/UniXNU/metal2vulkan`).
   - `--mesa-src` and `--mesa-build`: Upstream Mesa
     `85fda3b36405bcaea8bffc64aa4f2651dc90770d`
     (`https://gitlab.freedesktop.org/mesa/mesa`) preconfigured for `arm64e`
     iOS 27 via upstream `UniXNU`'s Turnip helper:
     ```bash
     python3 /path/to/UniXNU/scripts/build-turnip-darwin.py --target ios27 --configure-only
     ```
     `tools/build_gpu_addon.py` copies `--mesa-src` into an isolated temporary
     directory and applies `patches/turnip/0001..0011` at `--fuzz=0` without
     mutating `<UniXNU>/.cache/mesa-work`.
   - `--bridge-archive`: Deterministic `arm64e` `libNativeMetalBridge_pac.a`
     built by `tools/build_rust_bridge.py` using
     `tools/policies/Cargo.bridge.lock` (applies upstream bridge patches,
     `patches/metal2vulkan/0001..0004`, and
     `patches/adreno-metal/{0007,0009,0010,0011,0013,0015,0016,0018}`,
     assembles the 4 AIR shader fixtures, remaps Cargo/Rust host paths, builds
     with `-Z build-std=std,panic_unwind` and
     `-C llvm-args=-enable-machine-outliner=never`, and rewrites the 7
     `_nmb_pac_*` callback symbols).

### External Non-OSS Asset Directories

Because this repository ships zero proprietary blobs, supply two external
directories to `tools/pack.py`:

#### `--assets-dir` (Stock OS Extracts, Partition Manifests & Optional App Cryptex Bundle)

1. **Stock OS & Device Boot Extracts**:

| Filename | Description |
|---|---|
| `kernelcache.decompressed` | Decompressed stock `24A446` iPadOS `MH_FILESET` kernelcache |
| `static.trustcache` | Stock `24A446` static TrustCache (raw v2 or DER IM4P-wrapped; passed to `build_gpu_addon.py`) |
| `system.trustcache` | Stock `24A446` system TrustCache (raw v2 or DER IM4P-wrapped; passed to `build_gpu_addon.py`) |
| `stock-boot.img` | Stock TB376FC Android v4 `boot.img` header/layout template |

2. **Board Device Tree & VerifiedRoot Partition Artifacts** (generated with
   upstream `UniXNU/scripts/{make-adt.py,prepare-owner-data-fixture.py,make-owner-trust-bundle.py}`):

| Filename | Description |
|---|---|
| `kernel.macho.adt` | Base Apple Device Tree blob for TB376FC (`make-adt.py`) |
| `owner-data.packed` | Packed initial owner Data volume seed (`prepare-owner-data-fixture.py`) |
| `shngext1.bin` | Verified UFS SystemOS/Cache extent manifest (`SHNGEXT1`, `make-owner-trust-bundle.py`) |
| `shngdat1.bin` | Verified UFS Data partition extent allowlist (`SHNGDAT1`, `make-owner-trust-bundle.py`) |
| `shngfw01.bin` | Verified UFS Firmware container manifest (`SHNGFW01`, `make-owner-trust-bundle.py`) |

> **Custom VerifiedRoot Signing Keys (`--ufs-trust-anchors`)**: When generating
> your own `shngext1.bin` / `shngdat1.bin` / `shngfw01.bin` manifests and
> VerifiedRoot Ed25519 keypair, pass
> `--ufs-trust-anchors /path/to/MyTrustAnchors.inc` to `tools/build.py` and
> `tools/pack.py` to compile your trust-anchor header into
> `drivers/storage/Tb376fcUfsStorage.cpp` without modifying the working tree.

3. **Optional App Cryptex & Default Wallpaper Overlay** (auto-discovered when
   present in `--assets-dir`, generated via
   `tools/prepare_app_cryptex_addon.py`):

| Filename | Description |
|---|---|
| `app-cryptex-addon.ngpuadd2` | Deterministic `NGPUADD2` overlay bundling stock `24A446` App Cryptex system apps (`Safari`, `Preferences` icon frameworks) and default light/dark wallpaper payloads |
| `app-cryptex-cdhashes.json` | Sorted 4K-page Mach-O CDHashes for `app-cryptex-addon.ngpuadd2` merged into TrustCache module 0 |

```bash
python3 -B tools/prepare_app_cryptex_addon.py \
  --restore-zip /path/to/ipados-24A446-restore-archive \
  --os-root /path/to/extracted-24A446-os-root \
  --out-dir /path/to/assets
```

#### `--firmware-dir` (Extracted Device Firmware & Sensor Registry Blobs)

All 11 device firmware and calibration blobs are read from `--firmware-dir`
(`gpu_*`, `bt_*`, `touch_novatek.bin`, `aw882xx_acf.bin`, and
`qsh_sensor_registry.bin` link into read-only kernel Mach-O sections via
`libtb376fc_external_blobs.a`; `vpu30_2v.mbn` packs into `NGPUADD2` as
`usr/local/share/vpu30_2v.mbn`). Expected source partition paths and SHA-256
digests are listed in [proprietary-files.txt](../proprietary-files.txt):

| Filename | Target Subsystem |
|---|---|
| `gpu_gmu.bin` | Adreno 825 GMU CM3 firmware |
| `gpu_sqe.fw` | Adreno 825 SQE microcode |
| `gpu_aqe.fw` | Adreno 825 AQE microcode |
| `gpu_zap.mbn` | Adreno 825 TZ PAS Zap shader (`PAS_ID=13`) |
| `bt_tlv.bin` | WCN7750 Bluetooth RAM patch TLV |
| `bt_nvm.bin` | WCN7750 Bluetooth NVM configuration |
| `bt_ver.bin` | WCN7750 Bluetooth firmware version metadata |
| `touch_novatek.bin` | Novatek NT36536 touch and active-stylus firmware |
| `aw882xx_acf.bin` | Awinic AW88461 quad-speaker SmartPA profile (`/vendor/firmware/aw882xx_acf.bin`) |
| `qsh_sensor_registry.bin` | Packed `TBQSHRG1` QSH sensor topology and per-unit factory IMU/ALS calibration (`tools/extract_sensor_registry.py`) |
| `vpu30_2v.mbn` | Qualcomm Iris 3.3 / Venus VPU30 video decoder firmware (`PAS_ID=9`) |

Generate `qsh_sensor_registry.bin` from your own TB376FC `persist` and `super`
(or `vendor`) partition backups so your tablet's factory IMU/ALS calibration is
preserved without redistributing device-extracted data:

```bash
python3 -B tools/extract_sensor_registry.py \
  --persist-img /path/to/persist.img \
  --super-img /path/to/super.img \
  --out /path/to/firmware/qsh_sensor_registry.bin
```

## 2. Step-by-Step Build & Verification

### Step 1: Run All Host Unit Tests & Hygiene Gates

```bash
# Run all 88 targets (65 ASan+UBSan suites, 11 header checks, 12 hygiene/tooling checks)
python3 -B tools/test.py

# Filter by subsystem when iterating on one driver area
python3 -B tools/test.py --suite gpu --suite display

# Run repository hygiene check with optional extra forbidden local tokens
TB376FC_EXTRA_FORBIDDEN="${USER}:<DEVICE_SERIAL>" python3 -B tools/check_hygiene.py
```

### Step 2: Cross-Compile All 18 Kernel & Userspace Components (Optional Standalone Check)

`tools/pack.py` runs `tools/abi_gen.py` and `tools/build.py` automatically
(building 14 kernel archives plus `camera-ext`, `gpu-metal-shim`, `vpu-vt`, and
`bt-userspace` `sbin/BlueTool` — 20 artifacts across 98 translation units), or
you can invoke them directly to inspect objects or verify 2x determinism:

```bash
python3 -B tools/abi_gen.py --out-dir /tmp/tb376fc-abi

python3 -B tools/build.py \
  --unixnu-root /path/to/UniXNU \
  --hid-abi-dir /tmp/tb376fc-abi/include \
  --sdk-root /path/to/sdks/iphoneos-26.2 \
  --out-dir /tmp/tb376fc-drivers \
  --verify-determinism
```

Every kernel component is checked for 0 FP/SIMD instructions, 0 `dc zva`
instructions, 0 stack-protector imports, and 0 `__mod_init_func` sections.

### Step 3: Build the Userspace GPU Addon

```bash
python3 -B tools/build_rust_bridge.py \
  --unixnu-root /path/to/UniXNU \
  --metal2vulkan-src /path/to/metal2vulkan \
  --sdk-root /path/to/sdks/iphoneos-26.2 \
  --out /tmp/tb376fc-bridge/libNativeMetalBridge_pac.a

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
```

`tools/build_gpu_addon.py` runs the 25-suite host ASan+UBSan GPU addon tests,
audits `--bridge-archive` (`OUTLINED_FUNCTION=0`, 0 raw PAC callback undefs, 0
host path leaks, and required bridge patch markers), applies
`patches/adreno-metal/0001..0022` and `patches/turnip/0001..0011` at
`--fuzz=0`, runs `rust-pac-rewrite.py` (`raw_blr=0`,
`quartzcore_linked=False`), signs both Mach-O binaries with 4 KiB pages,
unwraps DER IM4P trustcaches when needed, emits `gpuaddon.bin` +
`trustcache.bin` + `gpu-addon-manifest.json`, and verifies 2x bit-exact
SHA-256 outputs when `--verify-determinism` is set.

### Step 4: Pack the Boot Image (`--mode prod` vs `--mode verify`)

Both modes link the same kernel binary and prelinked fileset, differing in
generated `boot-args`, watchdog policy, and allowed userspace overlays.

#### Production Image (`--mode prod`)

- **Boot-args budget**: Enforces `PROD_MAX_BOOT_ARGS_BYTES = 900` B (project
  production gate) below XNU's 1023 B `boot-args` limit. With default
  persistent storage enabled, `--mode prod` generates 748 B of `boot-args`
  (152 B headroom below the 900 B production gate; 275 B below XNU's 1023 B
  limit).
- **Diagnostic isolation**: Strips and rejects debug, test, and mute parameters
  (`tb376fc-usb-dbg`, `tb376fc-usb-dbg-probe`, `tb376fc-standby-log`,
  `tb376fc-audio-hw-mute`, `tb376fc-loop-timeout`, `tb376fc-perf-trace`,
  `tb376fc-cam-cbar`, `tb376fc-fbcap`, `tb376fc-fbcap-preclean`), rejects
  `--extra-addon`, `--extra-trustcache`, and verification CLI probes
  (`vpu_vt_probe`), and disables the unattended reboot watchdog.
- **USB behavior**: Retains `tb376fc-usb-ncm=1` on the 3-interface CDC-NCM DWC3
  configuration while omitting the USB debug interface and leaving Bulk
  endpoints `0x02`/`0x82` unconfigured (see
  [drivers/connectivity/README.md](../drivers/connectivity/README.md)).
- **Bundled userspace payloads**: Signs and packs `UVCAssistant`,
  `H6ISP.mediacapture`, `H8.videodecoder`, `sbin/BlueTool`, and
  `usr/local/share/vpu30_2v.mbn`, then runs a binary hygiene scan on the final
  image before writing `--out`.

```bash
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
  --report-out /tmp/boot-tb376fc-prod.json \
  -j "$(nproc)"
```

#### Verification Image (`--mode verify`)

Enables USB debug telemetry (`tb376fc-usb-dbg=1`), standby heartbeat logs
(`tb376fc-standby-log=1`), hardware-muted speakers (`tb376fc-audio-hw-mute=1`,
`STRICT_SILENT_PASS`), bounded watchdog reboot (`--watchdog 60..7200`),
optional CLI probes (`vpu_vt_probe`), and optional `PRF1` trace or `FBCAP001`
framebuffer capture (`tb376fc-perf-trace=1`, `tb376fc-fbcap=1`):

```bash
python3 -B tools/pack.py \
  --unixnu-root /path/to/UniXNU \
  --uefi-sec /tmp/tb376fc-uefi/TB376FCMinimalSec.efi \
  --uefi-fd /tmp/tb376fc-uefi/TB376FC_MINIMAL_DXE.fd \
  --assets-dir /path/to/assets \
  --firmware-dir /path/to/firmware \
  --gpu-addon /tmp/tb376fc-gpu-addon/gpuaddon.bin \
  --gpu-trustcache /tmp/tb376fc-gpu-addon/trustcache.bin \
  --sdk-root /path/to/sdks/iphoneos-26.2 \
  --mode verify \
  --watchdog 240 \
  --extra tb376fc-perf-trace=1 tb376fc-fbcap=1 \
  --out /tmp/boot-tb376fc-verify.img \
  --report-out /tmp/boot-tb376fc-verify.json \
  -j "$(nproc)"
```

#### Booting on Hardware (RAM-Only `fastboot boot`)

> **Important:** Physical `boot_a` and `boot_b` partitions on TB376FC are
> `96 MiB` (`100,663,296 B`), whereas the monolithic `boot.img` is `105.0 MiB`
> (`110,071,808 B`) because it embeds the 48 MiB trailing FAT32 ESP inside
> ABL's RAM download buffer. Always boot in RAM with `fastboot boot` — **never**
> run `fastboot flash boot`. Back up your device first, as the running OS
> writes persistent Data, NVRAM, COW, and swap state to configured UFS Data
> extents.

```bash
fastboot boot /tmp/boot-tb376fc-prod.img
```

#### Diagnostic Performance Profiling (`tools/perf/`, Verification-Only)

When booting a `--mode verify` image with `--extra tb376fc-perf-trace=1`, the
kernel lazily allocates the 8 MiB `PRF1` trace ring (0 B allocated when unset
or `0`, and rejected in `--mode prod`). Traces are pulled over the
verification-only USB Debug Bulk endpoints (`0x02` OUT / `0x82` IN) using
`TDBG` protocol commands `0x8E` (`CMD_PERF_CTRL`) and `0x8F` (`CMD_PERF_PULL`)
and analyzed offline:

```bash
# Run offline self-tests (no USB hardware required)
python3 -B tools/perf/analyze_perf_trace.py --self-test
python3 -B tools/perf/usb_perf_client.py --self-test
python3 -B tools/perf/compare_ab_runs.py --self-test

# Convert a captured .prf1 trace into JSON summary, per-frame CSV, Perfetto JSON & Markdown report
python3 -B tools/perf/analyze_perf_trace.py /path/to/run.prf1 \
  --json-out /tmp/run.summary.json \
  --csv-out /tmp/run.frames.csv \
  --perfetto-out /tmp/run.perfetto.json \
  --markdown-out /tmp/run.report.md

# Compare baseline vs candidate trace summary directories
python3 -B tools/perf/compare_ab_runs.py \
  --variant A=/path/to/baseline_dir \
  --variant B=/path/to/candidate_dir \
  --out-md /tmp/ab-compare.md
```

### Format 2 Kernel & Prelink Build (`./unixnu build kernel`)

Upstream `UniXNU`'s Format 2 CLI compiles XNU with the 4-layer patch stack
(`arch`, `soc`, `os`, `device`), builds all 14 TB376FC kernel driver archives
and external blob archives via `scripts/build-tb376fc-kernel-archives.py`,
compiles the isolated `RELEASE --lto` comparison kernel via
`scripts/build-tb376fc-fileset-reference.py`, and emits the retained-corecrypto
`MH_FILESET` collection directly to
`<OUT>/tb376fc/ipados-27.0.1-24A446/tb376fc/kernel/kernel.macho` via
`scripts/emit-tb376fc-prelink.py`:

```bash
cd /path/to/UniXNU
./unixnu fetch -D /path/to/UniXNU-tb376fc --out /tmp/unixnu-out
./unixnu defconfig tb376fc_defconfig -D /path/to/UniXNU-tb376fc --out /tmp/unixnu-out

UNIXNU_FIRMWARE_DIR=/path/to/firmware \
UNIXNU_ASSETS_DIR=/path/to/assets \
./unixnu build kernel \
  -D /path/to/UniXNU-tb376fc \
  --out /tmp/unixnu-out \
  --kernelcache /path/to/assets/kernelcache.decompressed \
  -j "$(nproc)"
```

Explicit `--firmware-dir` / `UNIXNU_FIRMWARE_DIR` and `--assets-dir` /
`UNIXNU_ASSETS_DIR` paths never fall back silently to `.cache/` directories, and
all three `VerifiedRoot` manifests (`shngext1.bin`, `shngdat1.bin`,
`shngfw01.bin`) must come from a single directory.

Full Android v4 `boot.img` assembly continues to use `tools/build_uefi.py` and
`tools/pack.py` so TB376FC's `DynamicBoot` trampoline, two-pass `CLANGDWARF`
`SEC`, and High-DRAM `DXE` firmware relocation remain intact. Note how the two
flows relate:

- `./unixnu build kernel` emits a standalone prelinked `kernel/kernel.macho`
  directly under `--out`.
- `tools/pack.py` consumes the built XNU object tree (`DEVELOPMENT_ARM64_*` and
  its `fileset-reference` comparison kernel) and performs its own deterministic
  XNU overlay link, `MH_FILESET` prelink, userspace addon / `TrustCache` v2
  assembly, and Android v4 `boot.img` packaging.

When `./unixnu build kernel` writes to an external `--out` directory (or when
multiple matching candidate XNU build trees exist under `<unixnu-root>/out`
after preferring `tb376fc` targets, where `tools/pack.py` refuses ambiguous
auto-discovery), pass `--unixnu-out` (or `UNIXNU_OUT`, or an explicit
`--xnu-obj-dir`) to `tools/pack.py`:

```bash
python3 -B tools/pack.py \
  --unixnu-root /path/to/UniXNU \
  --unixnu-out /tmp/unixnu-out \
  --uefi-sec /tmp/tb376fc-uefi/TB376FCMinimalSec.efi \
  --uefi-fd /tmp/tb376fc-uefi/TB376FC_MINIMAL_DXE.fd \
  --assets-dir /path/to/assets \
  --firmware-dir /path/to/firmware \
  --gpu-addon /tmp/tb376fc-gpu-addon/gpuaddon.bin \
  --gpu-trustcache /tmp/tb376fc-gpu-addon/trustcache.bin \
  --sdk-root /path/to/sdks/iphoneos-26.2 \
  --mode prod \
  --out /tmp/boot-tb376fc-prod.img \
  --report-out /tmp/boot-tb376fc-prod.json \
  -j "$(nproc)"
```

## 3. Verification Gates Summary

| Gate | Enforced By | Requirement |
|---|---|---|
| Host unit tests | `tools/test.py` | 88/88 PASS (65 ASan+UBSan suites, 11 header checks, 12 hygiene/packaging/tooling checks) |
| Repository hygiene | `tools/check_hygiene.py` | 0 binary blobs, 0 local path/serial leaks, 0 non-release tag filenames |
| Kernel safety | `tools/build.py` | 0 FP/SIMD, 0 `dc zva`, 0 stack-chk, 0 `__mod_init_func`, `-Wall -Wextra -Werror` |
| GPU KMD WC safety | `tools/pack.py` | 0 `_bzero`/`_memset`/`_memcpy`/`_memmove`/`_bcopy` imports in `libtb376fc_gpu_kmd.a` |
| Kernel link & fileset | `tools/pack.py` | 0 undefined symbols, `__DATA < 0x1e8000`, `__TEXT_EXEC + __KLD <= 0xb90000`, prelink `1/11` |
| Boot-args & FAT32 | `tools/pack.py` | `<= 900 B` (`prod`) / `<= 1023 B` (`verify`), image `110,071,808 B`, FAT32 free `>= 2.00 MiB`, binary hygiene scan PASS |
| Determinism | `--verify-determinism` / 2x pack | Bit-exact identical SHA-256 across isolated runs |
