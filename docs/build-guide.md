# UniXNU-tb376fc Build & Packaging Guide

This guide explains how to run the host unit test suite, cross-compile all
kernel and userspace components, build the deterministic GPU userspace addon,
and pack a complete Android v4 `boot.img` strictly from `UniXNU-tb376fc/` and
external upstream/device inputs.

## 1. Prerequisites

### Host Tools

- **Linux x86_64/arm64 host** with Python 3.11+ (`tomllib` stdlib), GNU `patch`,
  **`mtools`** (`mformat`, `mmd`, `mcopy`, `mdir`), **`dosfstools`** (`fsck.fat`),
  and OpenSSL development headers (`libssl-dev` / `-lcrypto` for `test_ufs_storage`).
- **Host Clang/LLVM** (for ASan+UBSan unit tests, freestanding AArch64
  `boot_stub` compilation, and `check_camera_metallib`: `clang`, `clang++`,
  `ld.lld`, `llvm-nm`, and `llvm-as` from the `llvm` package).
- **UniXNU Cross-Toolchain** (default paths can be overridden via CLI flags or
  environment variables):
  - `UNIXNU_LLVM_BIN` (default `/opt/unixnu-linux/llvm/bin`): `clang`,
    `clang++`, `llvm-objcopy`, `llvm-objdump`.
  - `UNIXNU_CLT_BIN` (default `/opt/unixnu-linux/CommandLineTools/usr/bin`):
    Apple/cctools `ld`, `ar`, `nm`, `otool`, `strip`.

### External Checkouts (Read-Only Inputs)

None of the build scripts modify external checkouts or the `UniXNU-tb376fc/`
working tree; all patching and intermediate compilation happen inside temporary
directories or `--out-dir`.

1. **`--unixnu-root` (`UNIXNU_ROOT`)**: A pre-built UniXNU checkout (from
   upstream `UniXNU@7b12379` with `patches/unixnu/` top-level and submodule
   patches applied — see [patches/README.md](../patches/README.md)) containing:
   - Built XNU object tree (`out/**/build/xnu/ios-obj/DEVELOPMENT_ARM64_*` with
     `link.filelist`, `.LDFLAGS`, `*.json` compile recipes, and
     `fileset-reference/mach.release.*.unstripped.noctf`).
   - `out/feeds/IOStorageFamily-*/IOBlockStorageDevice.cpp`.
   - `out/uefi-stage6m6/Build/TB376FCStage6M6/RELEASE_CLANGDWARF/{AARCH64/TB376FCMinimalSec.efi,FV/TB376FC_MINIMAL_DXE.fd}`.
   - `profiles/os/ipados-27.0.1-24A446/profile.toml`, `kits/XnuPrelink/`,
     `drivers/{ArmCpu,AdrenoMetal,Adreno740,RamBlock,GopFramebuffer,QcomGeniSpi,SoftwareAES,AppleKeyStoreState}`,
     `kits/{AdrenoPM4,VerifiedRoot}`, and `scripts/{macho-self-bind-weak-imports.py,rust-pac-rewrite.py}`.
2. **`--sdk-root` (`IPHONEOS_SDK_ROOT`)**: iOS SDK directory containing
   `iPhoneOS.sdk/` (frameworks & `CoreMediaIO.tbd` for `camera-ext`),
   `iPhoneOS-ld64.sdk/`, and `darwin/` (`libclang_rt.ios.a`).
3. **GPU Addon Inputs** (for `tools/build_gpu_addon.py`):
   - `--mesa-src`: Mesa Freedreno A8xx source checkout.
   - `--mesa-build`: Preconfigured arm64e Mesa build directory containing
     `compile_commands.json` and `build.ninja`.
   - `--bridge-archive`: Prebuilt arm64e `libNativeMetalBridge_pac.a` (built
     from pinned `metal2vulkan@87a869f7` + upstream UniXNU bridge patches +
     `patches/metal2vulkan/0001..0004` (`0001-shared-memory-coherent-fallback`,
     `0002-heap-alias-overwrite-no-split`,
     `0003-merge-interpass-back-barriers`,
     `0004-render-scratch-and-pf-fastpath`), paired with
     `drivers/AdrenoMetal/{bridge/,shaders/}` patched with
     `patches/adreno-metal/{0007,0009,0010,0011,0013,0015,0016,0018}` and
     assembled `shaders/scanout_convert.ll` -> `NMB_SCANOUT_AIR`, compiled with
     `-C llvm-args=-enable-machine-outliner=never` and the 7 `_nmb_pac_*`
     callback symbol renames; keep the Cargo crate lockfile / vendored crates
     such as `serde` and `serde_json` pinned for bit-exact offline rebuilds).

### External Non-OSS Asset Directories

Because this repository ships zero Apple, Qualcomm, or OEM binary blobs, supply
two external directories to `tools/pack.py`:

#### `--assets-dir` (Stock OS & Device Assets)

| Filename | Description |
|---|---|
| `kernelcache.decompressed` | Decompressed stock `24A446` iPadOS `MH_FILESET` kernelcache |
| `static.trustcache` | Stock `24A446` static TrustCache (raw v2 or DER IM4P-wrapped) |
| `system.trustcache` | Stock `24A446` system TrustCache (raw v2 or DER IM4P-wrapped) |
| `stock-boot.img` | Stock TB376FC Android v4 `boot.img` header/layout template |
| `kernel.macho.adt` | Base Apple Device Tree blob for TB376FC |
| `owner-data.packed` | Packed initial owner Data volume seed |
| `shngext1.bin` | Verified UFS SystemOS/Cache extent manifest (`SHNGEXT1`) |
| `shngdat1.bin` | Verified UFS Data partition manifest (`SHNGDAT1`) |
| `shngfw01.bin` | Verified UFS Firmware partition manifest (`SHNGFW01`) |
| `app-cryptex-addon.ngpuadd2` + `app-cryptex-cdhashes.json` | *(Optional, auto-discovered)* App cryptex overlay addon & CDHashes |
| `bt-addon.ngpuadd2` + `bt-cdhashes.json` | *(Optional, auto-discovered)* Bluetooth userspace helper addon & CDHashes |
| `periph-addon.ngpuadd2` + `periph-cdhashes.json` | *(Optional, auto-discovered)* Peripheral userspace helpers (VPU VideoToolbox bridge) & CDHashes |

#### `--firmware-dir` (Extracted Device Firmware Blobs)

| Filename | Target Subsystem |
|---|---|
| `gpu_gmu.bin` | Adreno 825 GMU CM3 firmware |
| `gpu_sqe.fw` | Adreno 825 SQE microcode |
| `gpu_aqe.fw` | Adreno 825 AQE microcode |
| `gpu_zap.mbn` | Adreno 825 TZ PAS Zap shader (`PAS_ID=13`) |
| `bt_tlv.bin` | WCN7750 Bluetooth RAM patch TLV |
| `bt_nvm.bin` | WCN7750 Bluetooth NVM configuration |
| `bt_ver.bin` | WCN7750 Bluetooth firmware version metadata |
| `touch_novatek.bin` | Novatek NT36536 touch & active-stylus firmware |

## 2. Step-by-Step Build & Verification

### Step 1: Run All Host Unit Tests & Hygiene Gates

```bash
# Run all 86 targets (65 ASan+UBSan suites, 11 header checks, 10 hygiene/tooling/packaging checks)
python3 -B tools/test.py

# Filter by subsystem if iterating on one driver area
python3 -B tools/test.py --suite gpu --suite display

# Run strict hygiene check with optional extra forbidden local tokens
TB376FC_EXTRA_FORBIDDEN="${USER}:<DEVICE_SERIAL>" python3 -B tools/check_hygiene.py
```

### Step 2: Standalone Kernel & Camera-Ext Cross-Build (Optional Standalone Check)

`tools/pack.py` invokes `tools/abi_gen.py` and `tools/build.py` automatically,
but you can run them independently to audit driver objects or verify 2x
determinism (when `--hid-abi-dir` is omitted, `tools/build.py` auto-generates
the `24A446` HID ABI headers into its temporary staging directory):

```bash
python3 -B tools/abi_gen.py --out-dir /tmp/tb376fc-abi

python3 -B tools/build.py \
  --unixnu-root /path/to/UniXNU \
  --hid-abi-dir /tmp/tb376fc-abi/include \
  --sdk-root /path/to/sdks/iphoneos-26.2 \
  --out-dir /tmp/tb376fc-drivers \
  --verify-determinism
```

Every kernel component is audited for 0 FP/SIMD instructions, 0 `dc zva`
instructions, 0 stack-protector undefined symbols, and 0 `__mod_init_func`
sections.

### Step 3: Build the Userspace GPU Addon (`NativeAdrenoMetal` + Turnip)

```bash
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
```

`tools/build_gpu_addon.py` runs the 25-suite host ASan+UBSan GPU addon test
suite, audits `--bridge-archive` (`OUTLINED_FUNCTION=0`, 0 raw PAC callback
undefs, and required Rust bridge patch markers), applies
`patches/adreno-metal/0001..0022` and `patches/turnip/0001..0011` at
`--fuzz=0`, runs `rust-pac-rewrite.py` and asserts `raw_blr=0` and
`quartzcore_linked=False`, signs both Mach-O binaries with 4 KiB pages (with
full page- and special-slot SHA-256 verification), transparently unwraps DER
IM4P stock trustcaches if needed, emits `gpuaddon.bin` + `trustcache.bin` +
`gpu-addon-manifest.json`, and verifies 2x bit-exact SHA-256 identity when
`--verify-determinism` is passed.

### Step 4: Pack the Boot Image (`--mode prod` vs `--mode verify`)

#### Production Image (`--mode prod`)

Produces a clean daily-use boot image with zero test/debug/mute boot-args
(`<= 900 B`), zero test harnesses, and post-pack binary verification:

```bash
python3 -B tools/pack.py \
  --unixnu-root /path/to/UniXNU \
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

`--mode prod` **fails closed** if `--extra-addon`, `--extra-trustcache`, any
probe binary (`e2e-probe`, `vpu_vt_probe`), or any test/debug/mute boot-arg
(`tb376fc-loop-timeout`, `tb376fc-audio-hw-mute`, `tb376fc-e2e-probe`,
`tb376fc-perf-trace`, `tb376fc-cam-cbar`, `tb376fc-fbcap`, etc.) is supplied,
and scans the final binary bytes before writing `--out`.

#### Hardware-Muted Automated Verification Image (`--mode verify`)

For automated unattended hardware testing with hardware-muted speakers
(`tb376fc-audio-hw-mute=1`, `STRICT_SILENT_PASS`), bounded watchdog reboot
(`--watchdog 60..7200`), optional verify-only test harness addons, and optional
diagnostic `PRF1` trace capture (`tb376fc-perf-trace=1`):

```bash
python3 -B tools/pack.py \
  --unixnu-root /path/to/UniXNU \
  --assets-dir /path/to/assets \
  --firmware-dir /path/to/firmware \
  --gpu-addon /tmp/tb376fc-gpu-addon/gpuaddon.bin \
  --gpu-trustcache /tmp/tb376fc-gpu-addon/trustcache.bin \
  --sdk-root /path/to/sdks/iphoneos-26.2 \
  --mode verify \
  --watchdog 240 \
  --extra tb376fc-e2e-probe=1 tb376fc-cam-cbar=0 tb376fc-fbcap=1 \
  --extra-addon /path/to/verify-extra/e2e-probe-addon.ngpuadd2 \
  --extra-trustcache /path/to/verify-extra/e2e-probe-cdhashes.json \
  --out /tmp/boot-tb376fc-verify.img \
  --report-out /tmp/boot-tb376fc-verify.json \
  -j "$(nproc)"
```

#### Diagnostic Performance Profiling (`tools/perf/`, Verify-Only)

When booting a `--mode verify` image with `--extra tb376fc-perf-trace=1`, the
kernel lazily allocates the 8 MiB `PRF1` trace ring (`0 B` allocated when unset
or `0`, and forbidden in `--mode prod`). Traces can be pulled over the USB debug
endpoint (`0x8E`/`0x8F`) and analyzed offline:

```bash
# Run synthetic self-tests offline (zero hardware required)
python3 -B tools/perf/analyze_perf_trace.py --self-test
python3 -B tools/perf/usb_perf_client.py --self-test
python3 -B tools/perf/compare_ab_runs.py --self-test

# Analyze a captured .prf1 trace into JSON summary, per-frame CSV, Perfetto JSON & Markdown report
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

## 3. Verification Gates Summary

| Gate | Enforced By | Requirement |
|---|---|---|
| Host unit tests | `tools/test.py` | 86/86 PASS (65 ASan+UBSan suites, 11 header checks, 10 hygiene/pack/codesign/guard/metallib/VPU-pack/trace-tooling checks, including `usb_perf_client`, `compare_ab_runs` & `test_perf_tools`) |
| Repository hygiene | `tools/check_hygiene.py` | 0 binary blobs, 0 privacy/path/serial leaks, 0 non-release tag filenames |
| Kernel safety | `tools/build.py` | 0 FP/SIMD, 0 `dc zva`, 0 stack-chk, 0 `__mod_init_func`, `-Wall -Wextra -Werror` |
| GPU KMD WC safety | `tools/pack.py` | 0 `_bzero`/`_memset`/`_memcpy`/`_memmove`/`_bcopy` imports in `libtb376fc_gpu_kmd.a` |
| Kernel link & fileset | `tools/pack.py` | 0 undefined symbols, `__DATA < 0x1e8000`, `__TEXT_EXEC+__KLD <= 0xb90000`, prelink `1/11` |
| Boot image & FAT32 | `tools/pack.py` | Exact `110,071,808 B`, FAT32 free `>= 2.00 MiB`, post-pack binary scan PASS |
| Determinism | `--verify-determinism` / 2x pack | Bit-exact identical SHA-256 across isolated runs |
