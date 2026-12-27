# UniXNU-tb376fc System Architecture

This document describes the boot chain, XNU fileset integration, `arm64e` PAC
ABI bridging, kernel freestanding safety invariants, and runtime subsystem
boundaries of `UniXNU-tb376fc` on the **Lenovo Xiaoxin Pad Pro 13 (TB376FC /
Qualcomm SM8735P)**.

## 1. End-to-End Boot & Packaging Chain

`tools/pack.py` builds a deterministic 110,071,808-byte Android v4 `boot.img`
from open-source code in `UniXNU-tb376fc` and `uefi-tb376fc`, an external
UniXNU checkout, and user-supplied stock/device binary assets:

```text
Android Bootloader (ABL / Fastboot)
  └─ Android v4 boot.img (110,071,808 B, 4 KiB page-aligned)
       ├─ DynamicBoot Trampoline (tools/boot_stub/, freestanding AArch64 ELF->flat)
       │    ├─ Parses ABL FDT (DRAM map, framebuffer, reserved memory)
       │    ├─ Relocates minimal UEFI SEC + DXE firmware volume (uefi-tb376fc)
       │    └─ Transfers control with intact framebuffer & trailing FAT32 descriptor
       └─ 48 MiB Embedded FAT32 ESP (EFI/UniXNU/)
            ├─ unixnu.toml                 (kernel boot-args: <= 900 B prod gate / 1023 B XNU limit)
            ├─ Payloads/kernel.macho.z     (ZBoot LZMA1-compressed XNU + retained fileset)
            ├─ Payloads/kernel.macho.adt   (patched Apple Device Tree: GpuAddon, acoustic-id, storage)
            ├─ Payloads/kernel.macho.gpuaddon   (NGPUADD2 compressed userspace addon bundle)
            ├─ Payloads/kernel.macho.trustcache (3-module v2 TrustCache for all 4K-signed binaries)
            ├─ Payloads/owner-data-1g.packed    (initial owner Data volume seed)
            └─ Payloads/shngext1.bin            (UFS verified extent manifest, VFAT LFN)
```

During early XNU bring-up:

1. **XNU + Retained Apple Fileset (`tools/retained_emit.py`)**:
   - The native `arm64e` kernel links 1,035 upstream XNU objects, 32 patched
     XNU overlays (`patches/xnu/0001..0023` + `KernelConfigTables.cpp`),
     patched `ArmCpu`, 5-family ABI bindings (`libtb376fc_abi_bindings.a`),
     upstream support adapters (`GeniSpi`, `xnu_crypto`,
     `IOBlockStorageDevice`, `NativeRamBlock`, `NativeAES`,
     `NativeKeyStoreEvents`, `NativeGOPPresenter`), 14 TB376FC kernel driver
     archives, and external firmware/manifest blobs.
   - `fileset_match.py` and `tools/retained_emit.py` merge the native kernel
     into the `24A446` Apple fileset kernelcache while retaining required Apple
     kexts (`apfs`, `lifs`, `sandbox`, `AMFI`, `CoreTrust`, `corecrypto`,
     `IOSurface`, `IOGPUFamily`, `IOMobileGraphicsFamily`, `IOAudio2Family`,
     `IOHIDFamily`, `IOHIDEventDriver`, `IOStorageFamily`, and
     `IOCryptoAcceleratorFamily`).
   - Prelink regression gates
     (`tools/policies/ipados-27.0.1-24A446/prelink-regression.json`) enforce
     exact unresolved/stubbed counts (1 missing / 11 stubbed) and zero new
     missing symbols.

2. **Mach-O Segment Budgeting**:
   - External firmware and manifest blobs are partitioned across read-only
     Mach-O sections in `tools/pack.py` to stay within the `24A446` fileset
     layout limits:
     - GPU and Touch firmware (`gpu_gmu`, `gpu_sqe`, `gpu_aqe`, `gpu_zap`,
       `touch_novatek`) -> `__TEXT,__const` (inside the `__PRELINK_TEXT` hole).
     - Bluetooth firmware (`bt_tlv`, `bt_nvm`, `bt_ver`) ->
       `__TEXT_EXEC,__const`.
     - Storage extent manifests (`shngext1`, `shngdat1`, `shngfw01`) ->
       `__DATA_CONST,__const`.
   - Hard link-time gates enforce 0 undefined symbols, `__DATA < 0x1e8000`, and
     `__TEXT_EXEC + __KLD <= 0xb90000`.

3. **Late `OSMetaClass` Registration (`drivers/common/Tb376fcLateRegistration.cpp`)**:
   - All TB376FC C++ kernel drivers have `__DATA,__mod_init_func` stripped at
     compile time by `tools/build.py`, with local `__GLOBAL__sub_I_*`
     initializers promoted to global symbols.
   - After retained Apple kexts initialize their base `OSMetaClass` instances
     (`IOHIDDevice`, `IOAudio2Device`, `IOAcceleratorES`,
     `IOBlockStorageDevice`, `IOMobileFramebufferLegacy`),
     `Tb376fcLateRegistration.cpp` invokes each driver's metaclass initializer
     in deterministic dependency order.

4. **Userspace Addon Publishing (`NGPUADD2` & TrustCache v2)**:
   - Early `kern_exec.c` (`patches/xnu/0010`) extracts the `NGPUADD2` archive
     into `/private/var/ngpu/` before `launchd` starts system daemons,
     publishing:
     - `NativeAdrenoMetal.bundle` (`NativeAdrenoMetal` +
       `libvulkan_freedreno.dylib`)
     - `UVCAssistant` and `H6ISP.mediacapture` (`camera-ext`)
     - `videodecoders/H8.videodecoder` (`vpu-vt`)
     - `sbin/BlueTool` (`bt-userspace`, compiled from
       `drivers/connectivity/bt/userspace/BlueTool.c`)
     - `usr/local/share/vpu30_2v.mbn` (Iris 3.3 VPU firmware)
     - Optional App Cryptex and wallpaper overlays
       (`tools/prepare_app_cryptex_addon.py`)
   - When all extracted files already match on disk (`wr=0`), the installer
     refreshes the stamp while keeping `ngpu_mm=0` so existing `.csstore`
     LaunchServices caches remain warm across reboots.
   - Every Mach-O binary carries a deterministic 4 KiB-page ad-hoc signature
     (`tools/codesign4k.py`) whose 20-byte truncated SHA-256 CDHash
     (`hash_type = 2`) is merged into module 0 of the 3-module v2 TrustCache.

## 2. 24A446 arm64e PAC ABI Bridge (`tools/abi_gen.py`)

Retained Apple kexts in `24A446` use `arm64e` Pointer Authentication (`PAC`)
with type- and address-diversified C++ vtable slots and BTI (`bti c`) landing
pads. `tools/abi_gen.py` generates C++ headers and assembly binding objects
from five JSON descriptors under `tools/abi/ipados-27.0.1-24A446/`:

| Family | Retained Apple Bundle | Data Bindings | Text Bindings | Purpose |
|---|---|---:|---:|---|
| `hid-device` | `com.apple.iokit.IOHIDFamily` | 2 | 56 | `IOHIDDevice` base class (`0xd0`, 207 slots) and `IOHIDEventDriver` diversities |
| `legacy-display` | `com.apple.iokit.IOMobileGraphicsFamily` | 2 | 215 | `IOMobileFramebufferLegacy` base class and promoted control slots |
| `ioaudio2` | `com.apple.iokit.IOAudio2Family` | 2 | 34 | `IOAudio2Device` base class (`0xe8`, 197 slots) for speakers, mic, and DP audio |
| `iogpu` | `com.apple.iokit.IOGPUFamily` | 2 | 2 | `IOAcceleratorES` constructor/destructor and metaclass |
| `software-aes` | `com.apple.iokit.IOCryptoAcceleratorFamily` | 2 | 10 | Hardware/software AES accelerator base class |

Every text binding emits a native `bti c; b <sym>.original` stub paired with an
`N_ABS` `<sym>.original` symbol at the retained kext's fixed collection VA.
`XnuPrelink/fileset_layout.py` validates every target against retained
executable ranges and recomputes final branch displacements after native text
placement.

## 3. Kernel Safety & Determinism Invariants

Enforced automatically by `tools/build.py` and `tools/pack.py` on every build:

- **Freestanding kernel compilation**: `-Os -mgeneral-regs-only -fno-builtin
  -fno-stack-protector -g0 -Wall -Wextra -Werror` across all 14 kernel
  archives.
- **Zero FP/SIMD and zero `dc zva` audit**: `llvm-objdump -d` scans every
  compiled kernel object to ensure 0 floating-point/NEON instructions and 0
  `dc zva` instructions, preventing kernel FP state corruption and Device/NC
  alignment faults.
- **Zero stack-protector imports**: Verifies 0 undefined references to
  `___chkstk_darwin`, `___stack_chk_fail`, or `___stack_chk_guard`.
- **Zero `__mod_init_func` / `__mod_term_func`**: Stripped via `llvm-objcopy`
  so driver registration routes exclusively through
  `Tb376fcLateRegistration.cpp`.
- **GPU Write-Combining (WC) builtin gate**: `libtb376fc_gpu_kmd.a` imports
  zero `_bzero`, `_memset`, `_memcpy`, `_memmove`, or `_bcopy` builtins so WC
  and Normal-NC GPU buffers are never accessed by unguarded `dc zva` or SIMD
  routines.
- **Cross-PID GPU pool isolation (`NativeAdrenoPool`)**: All page grants are
  zero-initialized and scrubbed on a utility-priority (`pri=20`) touch-deferred
  worker before cross-PID reuse, with 64 disjoint SMMU VA windows and `iova0`
  rejection.
- **Bit-exact reproducibility**: Prefix remapping (`-ffile-prefix-map`,
  `-fdebug-prefix-map`, `--remap-path-prefix`), `GenFw --zero`,
  `ZERO_AR_DATE=1`, `LC_ALL=C`, `TZ=UTC`, sorted archive members, and
  normalized timestamps produce identical SHA-256 outputs across isolated
  builds.

## 4. Runtime Subsystem Coordination

### Graphics & Display Pipeline

- **Adreno 825 KMD (`drivers/gpu/kmd/`)**: Schedules submissions through a
  dependency-preserving single-RB0 software priority scheduler
  (`Tb376fcAdreno825Scheduler`, avoiding Gen8.6.0 multi-RB preemption context
  overhead), stair-steps GPU clocks smoothly across warm thermal bands (79 C
  daily `OPP 3` cap), and tracks DPU scanout buffers
  (`tb376fc_a825_mark_dpu_scanout_pa`) so coherent Normal-NC/OSH scanout
  surfaces skip redundant `0x7102` CPU cache-clean flushes.
- **Userspace Metal -> Vulkan translation**:
  - `NativeAdrenoMetal` (`patches/adreno-metal/0001..0022`): RB0-ordered sync,
    lock-free device/caller/texture caches, inline owner and surface tables,
    16-slot TLS encoder magazine, lock-free per-CB `TbMetalPendingBatch`
    handoff, direct commit-done wakeup, and `tb376fc-disp-sync=1` 2-quanta
    `DisplayTimings` + `SpringBoard` `CAPresentationModifierGroup` Phase-1 /
    shared-memory flip synchronization (`quartzcore_linked=False`).
  - `metal2vulkan-runtime` (`patches/metal2vulkan/0001..0004`): WC
    shared-memory fallback, full-overwrite heap-alias CB folding, adjacent
    inter-pass barrier coalescing, and compact `NmbEncoder` layout.
  - Mesa Freedreno Turnip (`patches/turnip/0001..0011`): `tum=n` NoBin GMEM
    policy, Adreno 825 Color CCU `EIGHTH` (1,440 KiB usable GMEM), exact-height
    linear render-target GMEM with 3520x96 wide horizontal-stripe tiling and
    2-scanline bottom split, lock-free framebuffer/tiling caches, and
    `TILE6_3` + UBWC 5.0 support.
- **Internal and external DPU scanout (`drivers/display/`)**:
  - Internal Dual-DSI panel (3504x2190) runs 60/120 Hz adaptive ProMotion with
    finger-down boost wakeup, per-surface pacing (`tb376fc-dpu-early=1`) paired
    with the `shown_surf`-IOVA-aware KMD VBlank latch guard
    (`tb376fc_a825_set_dpu_latch_pending`), `IOMobileFramebuffer`
    `doSwapInfoNotify` VBlank feedback, hardware-scanline latch timing, linear
    color (`UCSC_IGC + PCC + GC_HPM`), optional QSEED4 render scaling
    (`tb376fc-dpu-scale`), and Dual-DSI ULPS. `MaxNumLayers=1` remains a hard
    `24A446` invariant until an `IOSurfaceAccelerator` detachment service
    exists.
  - External USB-C DisplayPort Alt-Mode (`dispext0`) handles EDID/DisplayID
    parsing, HBR3..RBR link training, dual-LM clock scaling, deduplicated
    hot-unplug signaling, and 3840x2160 at 60 Hz SDR output with DP Audio.

### S2Idle Standby & CPU Thermal Governance

- **Coordinated S2Idle (`tb376fc-standby-tier` / `tb376fc-a1-tier=4`)**:
  Coordinates PSCI `CPU_SUSPEND` deep idle, GMU HFI Mode 2 CX slumber, Dual-DSI
  ULPS, 0 Hz worker parking across idle display/audio/storage/sensor/OTG
  threads, 500 ms tethered USB S2Idle polling with CDC-NCM traffic gating,
  Novatek LPWG tap-to-wake, Hall smart-cover wake, UFS AHIT, and SmartBattery
  update coalescing (5 s plugged / 15 s unplugged S2Idle poll backoff when
  `tb376fc-standby-log` is omitted).
- **Symmetric 5-Big EPSS governor (`Tb376fcEpssSmooth.cpp`)**: Coordinates
  efficiency, thermal-cap (`>= 78.0 C`), cold-turbo, and hard CPU thermal
  relief (`>= 82.5 C` engagement / `80.5 C` release hysteresis, keeping peak
  die `< 85 C`) alongside warm-band efficiency-core avoidance (`0x7C` 5-Big
  placement for compositor threads).

### Media, Audio, Connectivity & Diagnostics

- **Iris 3.3 VPU & `VideoToolbox`**: Locks `VIDEO_CC_PLL0` at 576 MHz, sizes
  Iris 3.3 scratch buffers dynamically, reuses 4-to-20 DPB slots, quarantines
  orphaned client DMA across deferred multi-session `force_reset()` recovery
  (`Tb376fcVpuOrphanDmaPool`), and exposes hardware 8-bit 4:2:0 H.264/HEVC
  decode to userspace through `H8.videodecoder`.
- **Camera**: `CAMSS`, `UVCAssistant` (Adreno 825 Metal GPU ISP demosaic for
  `420v`/`420f` with BT.709 metadata and OOM-safe format-switch rollback), and
  `H6ISP.mediacapture` support rear 4K with GT9772 VCM continuous autofocus,
  front 1632x1224 capture, and S2Idle sleep abort (`kIOReturnAborted`).
- **Audio**: Multiplexes three AudioReach SPF/GPR ports over the ADSP
  `"adsp_apps"` GLINK channel: quad-speaker RX (`0x2001`), dual-microphone TX
  (`0x2002` with dedicated Audio RPMh stream hold), and DisplayPort Audio
  (`0x2005`).
- **Wireless & USB isolation**:
  - WCN7750 2.4/5 GHz Wi-Fi station mode uses a 180 s unassociated background
    scan TTL (bypassed on unexpected disconnect) with a 5 s active-touch
    deferral gate; Bluetooth HID/SCO/SMP and USB-C dock UCSI/xHCI/DP role
    switches support hotplug and S2Idle recovery.
  - Production (`--mode prod`) and verification (`--mode verify`) images share
    a single kernel binary while isolating USB debugging across four layers:
    1. **Boot-arg filtering**: `tools/pack.py --mode prod` strips and rejects
       `tb376fc-usb-dbg` and related diagnostic parameters.
    2. **Runtime service disablement**: `Tb376fcUsbDebugLog` stays inactive and
       allocates 0 B of bounce DMA.
    3. **USB descriptor omission**: `Tb376fcDwc3Usb` exposes a 3-interface
       CDC-NCM configuration (`IF 0..2`) without the debug interface or Bulk
       endpoint `0x02`/`0x82` descriptors.
    4. **Hardware endpoint isolation**: DWC3 leaves the debug physical
       endpoints unconfigured and unenabled in `DALEPENA`.
    See [drivers/connectivity/README.md](../drivers/connectivity/README.md) for
    full descriptor, endpoint, and OTG coexistence details.
- **Verification-only PerfTrace (`PRF1`)**:
  `drivers/common/Tb376fcPerfTrace.{h,c}` allocates its 8 MiB (`262,144 x 32 B`)
  lock-free trace ring lazily only when `tb376fc-perf-trace=1` is passed in
  `--mode verify` (0 B allocated otherwise; rejected in `--mode prod`). Traces
  are pulled over the verification-only USB Debug Bulk endpoints (`0x02` OUT /
  `0x82` IN) via `TDBG` commands `0x8E` (`CMD_PERF_CTRL`) and `0x8F`
  (`CMD_PERF_PULL`) and analyzed offline with `tools/perf/`.
