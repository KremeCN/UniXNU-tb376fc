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
     (actual `0x1e0000`), and `__TEXT_EXEC + __KLD <= 0xb90000` (with >300 KiB
     headroom below the `24A446` fileset ceiling).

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
     `UVCAssistant` + `H6ISP.mediacapture`, VPU VideoToolbox bridge, Bluetooth
     userspace helper, and app cryptex overlays.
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

- **Display & Graphics Pipeline**:
  - Adreno 825 KMD (Gen8.6.0, GMU HFI + TZ PAS Zap `PAS_ID=13` + SMMU `ptPool`)
    renders via `NativeAdrenoMetal` (Metal -> Metal2Vulkan -> Mesa Turnip) into
    shared `IOSurface` buffers with direct DPU 12.0.3 scanout.
  - Imported alias-VA tracking (`backingBuffer` + `nmb_buffer_imported_alias` +
    post-GPU cache-seed refresh) achieves 100% cache-clean fast-path hits without
    transient `IOMemoryDescriptor` allocations, while explicit MSAA resolve
    usage guards and `KERN_DENIED` host-copy fallbacks keep MapKit and
    `cameracaptured` fault-free.
  - Internal Dual-DSI panel runs adaptive 60/120 Hz ProMotion with stylus-active
    boost, linear color calibration (`UCSC_IGC + PCC + GC_HPM`), DPU LLCC
    stage-1 caching, and Dual-DSI ULPS sleep/wake sequencing.
- **S2Idle Standby & Decoupled Thermal Management**:
  - Coordinated standby tier (`tb376fc-standby-tier` with fallback to
    `tb376fc-a1-tier=4`) governs PSCI `CPU_SUSPEND` deep idle (unclamped CPU
    timer deadlines + S2Idle `timer_set_user_idle_level(128)`), GMU HFI Mode 2
    (`opp=0 / bw=0`) CX slumber + 0 Hz parked GPU DCVS/addonWatch/autoloop,
    Dual-DSI ULPS, 0 Hz parked DP PM/microSD/MicTx/idle BT/IMU/Sensors/Audio/
    Touch `DEEP_SLEEP`/idle USB-OTG workers, 500 ms tethered USB S2Idle poll,
    Novatek LPWG tap-to-wake, Hall smart-cover wake (`QSH` on-change + GPIO),
    UFS AHIT, VPU idle, SmartBattery S2Idle poll backoff (`5 s` plugged / `15 s`
    unplugged with instant USB-edge wake), quiet Wi-Fi S2Idle `M_SCAN_DONE`
    event-pipe logging, SPMI keys sleep intervals, and ADSP/RPMh stream release.
  - Decoupled CPU/GPU thermal ladder (`Tb376fcAdreno825GmuHfi.cpp` +
    `Tb376fcEpssSmooth.cpp`) keeps steady-state thermals strictly below 85 C
    while sustaining full 120 Hz UI responsiveness (`OPP 5`, `688 MHz` steady
    compositor).
- **Audio & Connectivity Isolation**:
  - Single ADSP remoteproc (`dtb_pas=36` -> `adsp_pas=1`) and SMEM/GLINK
    `"adsp_apps"` link multiplexes 3 concurrent AudioReach SPF/GPR ports:
    Speaker RX (`0x2001`), Microphone TX (`0x2002`), and DisplayPort Audio
    (`0x2005`).
  - WCN7750 Wi-Fi uses a progressive unassociated background scan pacer
    (`45 ms -> 1000 ms -> 3000 ms -> 8000 ms` with `90 s` background OTA TTL
    and instant `45 ms` reset on interactive UI/display-wake triggers) to avoid
    standby scan churn without sacrificing Settings responsiveness.
  - Camera subsystem (`CAMSS` + `UVCAssistant` Metal GPU ISP for both `420v`
    and `420f` + `H6ISP.mediacapture` photo/H.264 `.mov` recording) exposes
    `Camera.app`, supports front/rear sensor switching, and defers sleep-aborted
    starts cleanly across S2Idle cycles.
