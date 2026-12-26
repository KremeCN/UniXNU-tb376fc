# UniXNU-tb376fc System Architecture

This document describes the boot chain, XNU fileset integration, arm64e PAC ABI
bridging, kernel freestanding safety invariants, and runtime subsystem
architecture of `UniXNU-tb376fc` on the **Lenovo Xiaoxin Pad Pro 13 (TB376FC /
Qualcomm SM8735P)**.

## 1. End-to-End Boot & Packaging Chain

`tools/pack.py` builds a deterministic **110,071,808-byte Android v4 `boot.img`**
strictly from open-source code in this repository, an external UniXNU checkout,
and user-supplied stock/device binary assets:

```text
Android Bootloader (ABL / Fastboot)
  └─ Android v4 boot.img (110,071,808 B, 4K page-aligned)
       ├─ DynamicBoot Trampoline (tools/boot_stub/, freestanding AArch64 ELF->flat)
       │    ├─ Parses ABL FDT (DRAM map, framebuffer, reserved memory)
       │    ├─ Relocates minimal UEFI SEC + DXE firmware volume
       │    └─ Transfers control with intact framebuffer & trailing FAT32 descriptor
       └─ 48 MiB Embedded FAT32 ESP (EFI/UniXNU/)
            ├─ unixnu.toml                 (kernel boot-args, UEFI timeout/console)
            ├─ Payloads/kernel.macho.z     (ZBoot LZMA1-compressed XNU + retained fileset)
            ├─ Payloads/kernel.macho.adt   (patched Apple Device Tree: GpuAddon, acoustic-id, storage)
            ├─ Payloads/kernel.macho.gpuaddon   (NGPUADD2 compressed userspace addon bundle)
            ├─ Payloads/kernel.macho.trustcache (3-module v2 TrustCache for all 4K-signed binaries)
            ├─ Payloads/owner-data-1g.packed    (initial owner Data volume seed)
            └─ Payloads/shngext1.bin            (UFS verified extent manifest, VFAT LFN)
```

During early XNU bring-up:

1. **XNU + Retained Apple Fileset (`tools/retained_emit.py`)**:
   - The native arm64e kernel links 1,035 direct upstream XNU objects + 32
     patched XNU overlays (`patches/xnu/0001..0022` + `KernelConfigTables.cpp`),
     patched `ArmCpu`, 5-family ABI bindings (`libtb376fc_abi_bindings.a`),
     upstream support adapters (`GeniSpi`, `xnu_crypto`, `IOBlockStorageDevice`,
     `NativeRamBlock`, `NativeAES`, `NativeKeyStoreEvents`, `NativeGOPPresenter`),
     14 TB376FC kernel driver archives, and external firmware/manifest blobs.
   - `fileset_match.py` + `tools/retained_emit.py` merge the native kernel into
     the `24A446` Apple fileset kernelcache, retaining required Apple kexts
     (including `apfs`, `lifs`, `sandbox`, `AMFI`, `CoreTrust`, `corecrypto`,
     `IOSurface`, `IOGPUFamily`, `IOMobileGraphicsFamily`, `IOAudio2Family`,
     `IOHIDFamily`, `IOHIDEventDriver`, `IOStorageFamily`, `IOCryptoAcceleratorFamily`).
   - Prelink regression checks (`tools/policies/ipados-27.0.1-24A446/prelink-regression.json`)
     enforce exact unresolved/stubbed counts (`1` missing / `11` stubbed) and
     zero new missing symbols.

2. **Mach-O Segment Budgeting**:
   - External firmware and manifest blobs are partitioned across read-only
     Mach-O sections in `tools/pack.py` to satisfy the `24A446` fileset layout
     ceilings with generous headroom:
     - GPU + Touch firmware (`gpu_gmu`, `gpu_sqe`, `gpu_aqe`, `gpu_zap`,
       `touch_novatek`) -> `__TEXT,__const` (fits inside `__PRELINK_TEXT` hole).
     - Bluetooth firmware (`bt_tlv`, `bt_nvm`, `bt_ver`) -> `__TEXT_EXEC,__const`.
     - Storage extent manifests (`shngext1`, `shngdat1`, `shngfw01`) ->
       `__DATA_CONST,__const`.
   - Hard link-time gates verify `0` undefined symbols, `__DATA < 0x1e8000`
     (actual `0x1dc000`, `48 KiB` headroom), and `__TEXT_EXEC + __KLD <= 0xb90000`
     (actual `0xb58000`, `0x38000` / `224 KiB` headroom below the `24A446`
     fileset ceiling).

3. **Late `OSMetaClass` Registration (`drivers/common/Tb376fcLateRegistration.cpp`)**:
   - All TB376FC C++ kernel drivers are stripped of `__DATA,__mod_init_func`
     at compile time by `tools/build.py` (with local `__GLOBAL__sub_I_*`
     initializers promoted to global symbols).
   - After retained Apple kexts initialize their base `OSMetaClass` instances
     (`IOHIDDevice`, `IOAudio2Device`, `IOAcceleratorES`, `IOBlockStorageDevice`,
     `IOMobileFramebufferLegacy`), `Tb376fcLateRegistration.cpp` invokes each
     driver's C++ metaclass initializer in deterministic dependency order.
   - This eliminates static-constructor ordering crashes and keeps every
     driver's metaclass chain cleanly bound to Apple's retained base classes.

4. **Userspace Addon Publishing (`NGPUADD2` & TrustCache v2)**:
   - Early `kern_exec.c` (`patches/xnu/0010`) extracts the `NGPUADD2` archive
     into `/private/var/ngpu/` before `launchd` starts system daemons, publishing
     `NativeAdrenoMetal.bundle` (`NativeAdrenoMetal` + `libvulkan_freedreno.dylib`),
     `UVCAssistant` + `H6ISP.mediacapture`, `H8.videodecoder` VideoToolbox
     hardware plug-in, Bluetooth userspace helper, and app cryptex overlays.
     When all extracted files are already byte-identical (`wr=0`), the installer
     refreshes the stamp while keeping `ngpu_mm=0` so valid `.csstore`
     LaunchServices caches remain warm across reboots.
   - Every Mach-O binary carries a deterministic 4 KiB-page ad-hoc signature
     (`tools/codesign4k.py`) whose 20-byte truncated SHA-256 CDHash
     (`hash_type = 2`) is sorted and merged into module 0 of the 3-module v2
     TrustCache (`own` + stock `static` + stock `system`).

## 2. 24A446 arm64e PAC ABI Bridge (`tools/abi_gen.py`)

Retained Apple kexts in `24A446` use arm64e Pointer Authentication (`PAC`) with
type- and address-diversified C++ vtable slots plus BTI (`bti c`) landing pads.
`tools/abi_gen.py` generates both C++ headers and assembly binding objects from
five pure JSON descriptors under `tools/abi/ipados-27.0.1-24A446/`:

| Family | Retained Apple Bundle | Data Bindings | Text Bindings | Purpose |
|---|---|---:|---:|---|
| `hid-device` | `com.apple.iokit.IOHIDFamily` | 2 | 56 | `IOHIDDevice` base class (`0xd0`, 207 slots) + 220-slot `IOHIDEventDriver` diversities |
| `legacy-display` | `com.apple.iokit.IOMobileGraphicsFamily` | 2 | 215 | `IOMobileFramebufferLegacy` base class + promoted control slots |
| `ioaudio2` | `com.apple.iokit.IOAudio2Family` | 2 | 34 | `IOAudio2Device` base class (`0xe8`, 197 slots) for speakers, mic, and DP audio |
| `iogpu` | `com.apple.iokit.IOGPUFamily` | 2 | 2 | `IOAcceleratorES` constructor/destructor & metaclass |
| `software-aes` | `com.apple.iokit.IOCryptoAcceleratorFamily` | 2 | 10 | Hardware/software AES accelerator base class |

Every text binding emits a native `bti c; b <sym>.original` stub paired with an
`N_ABS` `<sym>.original` symbol at the retained kext's fixed collection VA.
`XnuPrelink/fileset_layout.py` validates every target against retained
executable ranges and recomputes final branch displacements after native text
placement.

## 3. Kernel Safety & Determinism Invariants

Enforced automatically by `tools/build.py` and `tools/pack.py` on every build:

- **Strict freestanding compilation**: `-Os -mgeneral-regs-only -fno-builtin
  -fno-stack-protector -g0 -Wall -Wextra -Werror` across all 14 kernel archives.
- **Zero FP/SIMD & zero `dc zva` audit**: `llvm-objdump -d` scans every
  compiled kernel object to guarantee 0 floating-point/NEON instructions and 0
  `dc zva` instructions (preventing kernel FP state corruption and Device/NC
  alignment faults).
- **Zero stack-protector imports**: Verifies 0 undefined references to
  `___chkstk_darwin`, `___stack_chk_fail`, or `___stack_chk_guard`.
- **Zero `__mod_init_func` / `__mod_term_func`**: Stripped automatically via
  `llvm-objcopy` so all driver registration routes exclusively through
  `Tb376fcLateRegistration.cpp`.
- **GPU Write-Combining (WC) Builtin Gate**: `libtb376fc_gpu_kmd.a` must import
  zero `_bzero`, `_memset`, `_memcpy`, `_memmove`, or `_bcopy` builtins so WC /
  Normal-NC GPU buffers are never touched by unguarded `dc zva` or SIMD routines.
- **Cross-PID GPU Pool Security (`NativeAdrenoPool`)**: 100% zero-initialized
  grants with background scrubbing before cross-PID reuse, strict 64-window
  disjoint SMMU VA isolation, `iova0` rejection, and `MemoryPressure` /
  `RequireUncached` coordination with Turnip.
- **2x Bit-Exact Reproducibility**: `-ffile-prefix-map`, `-fdebug-prefix-map`,
  `ZERO_AR_DATE=1`, `LC_ALL=C`, `TZ=UTC`, sorted archive members, and normalized
  timestamps guarantee bit-exact SHA-256 outputs across isolated builds for
  kernel archives, GPU addons, and the complete `110,071,808 B` `boot.img`.

## 4. Runtime Power, Display, Graphics & Peripheral Coordination

- **120 Hz Smoothness, Display & Graphics Pipeline**:
  - Adreno 825 KMD (Gen8.6.0, GMU HFI + TZ PAS Zap `PAS_ID=13` + SMMU `ptPool`)
    schedules client submissions through a dependency-preserving software
    priority scheduler (`Tb376fcAdreno825Scheduler`, single-RB default avoiding
    Gen8.6.0 multi-RB preemption's `24.6–49.2 MiB` context-record overhead),
    stair-steps warm GPU thermal caps smoothly across `OPP 8 (937 MHz)` ->
    `OPP 7 (873 MHz)` -> `OPP 6 (763 MHz)` -> `OPP 5 (688 MHz)` while keeping
    the `>= 79 C` `OPP 3` daily thermal cap intact, and marks DPU-scanned
    buffers via `tb376fc_a825_mark_dpu_scanout_llcc_pa` so LLCC-coherent
    scanout surfaces bypass redundant `0x7102` CPU cache-clean flushes (`-98.2%`
    flush traffic: `289.4 GiB -> 5.2 GiB` / 3 runs).
  - `NativeAdrenoPool` scrubs freed GPU pages on a utility-priority (`pri=20`)
    touch-deferred worker (`500 ms` post-touch grace, `128 MiB` emergency
    watermark) so background zeroing never preempts `backboardd` during active
    gestures.
  - Userspace rendering routes through `NativeAdrenoMetal`
    (`patches/adreno-metal/0001..0022`: RB0-ordered sync policy, prod Mach-trap
    scrub, `128`-slot / `288 MiB` RenderServer held-import hit fast path,
    deferred `nmb_buffer_imported_alias` FFI in `flushSurfacesTb()`, zero-ARC
    `@package _commandBuffer` + 512-slot inline `TbMetalOwnerTable`,
    `_tbPurgeFixed`, 16-slot TLS encoder magazine, busy-coalescing
    `encodeFlush()`, encoder hot-path dedup, Rust dependency batching, async
    RenderServer encoding default, explicit MSAA resolve guard,
    `KERN_DENIED` fallback, and `tb376fc-disp-sync` 2-quanta client-server
    `DisplayTimings` & `SpringBoard` `CAPresentationModifierGroup` Phase-1 /
    shared-memory flip synchronization [`quartzcore_linked=False`]) and Mesa Freedreno Turnip
    (`patches/turnip/0001..0011`: `tum=n` NoBin GMEM policy, exact-height
    linear RT GMEM + predicated A8xx hybrid interior-row `BLIT_EVENT` + 1.5x
    linear SYSMEM RMW bandwidth weighting, fragment-hash autotune prior table,
    A825 `AVOID_CCU` Depth-CCU overlap clamp [`992 KiB`] + 8-entry tiling
    cache, lazy `patchpoints_ctx` & dynamic input-attachment draw states,
    `StoreDontCare`, `TILE6_3+UBWC 5.0`, FP16 + vector fragment-output
    lowering, single-reap monotonic FIFO fence pruning, and mode-aware BO
    cache).
  - Internal Dual-DSI panel (`3504x2190`) runs adaptive 60/120 Hz ProMotion
    with post-latch `60/30 -> 120 Hz` boost stepping and lock-free finger-down
    touch/stylus wakeup (preventing continuous `tb376fc-dpu-early=1` 60 Hz ramp
    starvation), blur-safe per-surface pacing (`tb376fc-dpu-early=1` default)
    paired with the fail-closed `shown_surf`-IOVA-aware KMD DPU VBlank latch
    guard (`tb376fc_a825_set_dpu_latch_pending`: zero-wait 120 Hz pipelining
    for 3rd-buffer/offscreen submits while holding submits that reference the
    actively scanning front buffer until hardware VBlank latch), `IOMobileFramebuffer`
    `doSwapInfoNotify` VBlank presentation feedback (`tb376fc-disp-sync=1` default), XNU
    `>>3` timer-slop pre-compensation + `INTF1_FRAME_COUNT` rollover guard in
    `armLatchTimer` (`0.00%` `>= 80`-line latch overshoots), linear color
    calibration (`UCSC_IGC + PCC + GC_HPM`), coherent NC/OSH direct-scanout
    marking (`tb376fc-dpu-llcc=0` default, preserving one-time KMD cache-clean
    elision without DPU-to-CPU-cache snooping; `1|2` opt-in), and
    Dual-DSI ULPS sleep/wake sequencing. `MaxNumLayers=1` remains a hard 24A446
    runtime invariant until an `IOSurfaceAccelerator` detachment service is
    implemented.
  - External DisplayPort Alt-Mode (`dispext0`) supports CTA-861 EDID + DisplayID
    parsing, dual-LM clock scaling, external DP LLCC scanout parity when
    opt-in `tb376fc-dpu-llcc=1` is enabled (`tb376fc_a825_mark_dpu_scanout_llcc_pa`), deduplicated
    hot-unplug disconnect signaling, live-verified `3840x2160@60 Hz` scanout +
    DP Audio, and an offline-verified gated high-refresh override
    (`tb376fc-dp-max-hz`, defaulting to `60 Hz` until live-verified).
- **S2Idle Standby, Asymmetric EPSS & Decoupled Thermal Management**:
  - Coordinated standby tier (`tb376fc-standby-tier` with fallback to
    `tb376fc-a1-tier=4`) governs PSCI `CPU_SUSPEND` deep idle (unclamped CPU
    timer deadlines + S2Idle `timer_set_user_idle_level(128)`), GMU HFI Mode 2
    (`opp=0 / bw=0`) CX slumber + 0 Hz parked GPU DCVS/addonWatch/autoloop,
    Dual-DSI ULPS, 0 Hz parked DP PM/microSD/MicTx/idle BT/IMU/Sensors/Audio/
    Touch `DEEP_SLEEP`/idle USB-OTG workers, 500 ms tethered USB S2Idle poll,
    Novatek LPWG tap-to-wake, Hall smart-cover wake (`QSH` on-change + GPIO),
    UFS AHIT, VPU idle, SmartBattery `IOPMPowerSource::updateStatus()`
    coalescing (`30 s` awake / `60 s` S2Idle heartbeat with immediate
    state/SoC/`|Δtemp| >= 1 C` publish) and S2Idle poll backoff (`5 s` plugged /
    `15 s` unplugged with instant USB-edge wake), throttled IMU/HID2 diagnostic
    `setProperty()` (`20 Hz -> 1 Hz`) and QSH-live GPIO136 polling (`50 Hz ->
    1 Hz`), quiet Wi-Fi S2Idle `M_SCAN_DONE` event-pipe logging, SPMI keys sleep
    intervals, and ADSP/RPMh stream release.
  - Calibrated cool asymmetric EPSS LUT (`Tb376fcEpssSmooth.cpp`: A720-Big
    `1824 MHz` / Prime `1478 MHz` efficiency tier, `1401/1228 MHz` thermal-cap
    tier, `2323 MHz` cold turbo tier) with warm-band `0x83` `migrationMask`
    Eff-core avoidance (`93.2%` compositor A720-Big residency, `2.2–3.0%` Eff
    leakage), touch-to-EPSS/GPU fast-path ramp, and decoupled GPU thermal
    stair-step (`OPP 8 -> 7 -> 6 -> 5`, daily `OPP 3` cap at `>= 79 C`) holds
    steady-state thermals around `74–76 C` across sustained 15-minute 120 Hz
    operation.
- **Video Decode, Camera, Audio, Connectivity & Diagnostic Telemetry**:
  - **Iris 3.3 VPU & `VideoToolbox`**: `VIDEO_CC_PLL0` Lucid Evo `576 MHz`
    clock lock, dynamic Iris 3.3 scratch sizing (`10–96 MiB`), `HFI_PROP_CROP_OFFSETS`
    display cropping (`1920x1080`), 16-slot multi-frame DPB reuse,
    non-contiguous SG SMMU CB12 buffers, clocked `MVS0` collapse/re-wake
    hygiene, and the `H8.videodecoder` userspace plug-in (`drivers/video/vt/`,
    with synchronous `pluginInvalidate` session teardown) provide live-verified
    hardware H.264/HEVC decode (`direct`, `vt`, 10-frame sequential `multi` at
    `~155 FPS`, `1080p` Main CABAC `23.45 ms`, and 8-bit Main `hevc` `9.81 ms`;
    `0` leaks, `0` SMMU faults).
  - **Camera 4K + CAF**: `CAMSS` + `UVCAssistant` (12x faster Adreno 825 Metal
    GPU ISP demosaic for `420v` and `420f`, BT.709 color metadata, safe DMA
    snapshot, OOM-safe live format-switch pool rollback) + `H6ISP.mediacapture`
    deliver live rear OV13B10 4K (`3840x2160`) with GT9772 VCM continuous
    autofocus, front `1632x1224`, photo/H.264 `.mov` recording, and clean
    `0 mW` S2Idle sleep abort (`kIOReturnAborted`).
  - **Audio**: Single ADSP remoteproc (`dtb_pas=36` -> `adsp_pas=1`) and
    SMEM/GLINK `"adsp_apps"` link multiplexes 3 concurrent AudioReach SPF/GPR
    ports: Speaker RX (`0x2001`, with partial Phase-1 AW88461 `PWDN` rollback
    and idle safety-net SPF quiesce), Microphone TX (`0x2002`, with dedicated
    Audio RPMh stream hold preventing screen-off wake storms and S2Idle drops),
    and DisplayPort Audio (`0x2005`).
  - **Connectivity**: WCN7750 Wi-Fi 7 extends unassociated periodic background
    RF rescan TTL to `180 s` with a `5 s` active-touch deferral gate while
    keeping interactive/Settings scans immediate (`30 s` TTL); Bluetooth
    SCO/SMP/ACL/HID and USB-C dock xHCI/UCSI/DP transitions are hardened for
    clean hotplug and S2Idle recovery.
  - **Opt-In Diagnostic PerfTrace (`PRF1`)**: `drivers/common/Tb376fcPerfTrace.{h,c}`
    provides a lock-free 8 MiB (`262,144 x 32 B`) binary trace ring allocated
    lazily only when diagnostic `tb376fc-perf-trace=1` is passed (0 RAM and a
    single relaxed atomic load when disabled, explicitly rejected by
    `tools/pack.py --mode prod`), pulled over USB debug commands `0x8E`/`0x8F`
    and analyzed offline via `tools/perf/`.
