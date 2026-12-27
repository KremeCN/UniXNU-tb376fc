# TB376FC Common Kernel Infrastructure & Shared ABIs

This directory provides the shared kernel-mode transport, late-registration,
platform bootstrap, standby coordination, and verified-root primitives used
across all TB376FC XNU drivers (`libtb376fc_common.a`).

## Components

- **Qualcomm SoC IPC, SMMU & Remoteproc (`Tb376fcQcomIpcSmmu.{h,cpp}`)**:
  - SMEM, GLINK, SMP2P, QMI, RPMh TCS, TZ PAS ELF loader/authenticator, and
    `apps_smmu` / `lpass_smmu` DMA mapping helpers shared by Audio (ADSP),
    Wi-Fi (WPSS), Sensors (QSH), Camera (CAMSS), and VPU (Venus).
- **Shared Cross-Subsystem ABI (`Tb376fcSharedAbi.h`, `Tb376fcUfsFwApi.h`, `Tb376fcIoAudio2Abi.h`)**:
  - Strict ISO C11/C++17 shared structures for display/GPU/audio/touch/camera
    coordination, UFS firmware partition lookup API, and the verified `24A446`
    `IOAudio2Device` (`0xe8`, 197 PAC vtable slots) base-class header.
- **Unified Late `OSMetaClass` Registration (`Tb376fcLateRegistration.cpp`)**:
  - Invokes driver C++ metaclass initializers (whose `__mod_init_func` entries
    are stripped by `tools/build.py`) in dependency order after Apple's
    retained kexts have initialized their base metaclasses (`IOHIDDevice`,
    `IOAudio2Device`, `IOAcceleratorES`, `IOBlockStorageDevice`,
    `IOMobileFramebufferLegacy`).
- **Platform Peripherals Bootstrap & KeyStore (`Tb376fcPeripheralsGlue.cpp`, `Tb376fcKeyStoreProbe.cpp`)**:
  - Dispatches boot-argument-gated peripheral workers (`tb376fc-audio`,
    `tb376fc-wifi`, `tb376fc-nvram`, `tb376fc-rtc`, `tb376fc-battery`, etc.),
    provides fail-closed weak stubs for disabled probes, and initializes
    `AppleKeyStore` state tracking.
- **Standby & Persistence Coordination (`Tb376fcStandbyTier1.h`, `Tb376fcStandbyAudioPower.h`, `Tb376fcStandbyRing.h`, `Tb376fcPersistBackoff.h`)**:
  - Standby tier boot-argument resolver (`tb376fc-standby-tier` with fallback
    to `tb376fc-a1-tier`), shared standby audio/power state machine, diagnostic
    standby ring buffer, and persistence retry backoff.
- **Binary Performance Trace Ring (`Tb376fcPerfTrace.{h,c}`)**:
  - Freestanding ISO C11 lock-free `PRF1` binary trace ring (64 B header + 262,144 x 32 B events = 8 MiB) spanning Touch, Metal/KMD, DPU, and CPU EPSS events, pulled over the USB debug channel (`CMD_PERF_CTRL 0x8E` / `CMD_PERF_PULL 0x8F`) in `--mode verify` engineering builds.
  - Strictly opt-in via `tb376fc-perf-trace=1` (and forbidden in `tools/pack.py --mode prod`): allocates **0 bytes** of kernel memory and reduces to a single relaxed atomic load when disabled; exports strong `tb376fcPerfTraceEnabled()` / `tb376fcPerfTraceRecord()` overrides for subsystem weak hooks.
- **Warm LaunchServices Preservation (`patches/xnu/0010-bsd-kern-exec-boot-runtime-hooks.patch`, `tests/test_warm_ls_stamp.c`)**:
  - `tb376fc_ngpu_install_changed()` in `native_gpu_addon_install()` distinguishes real addon changes (`wr > 0`, extraction/stamp error, or `tb376fc-ngpu-force=1`) from unchanged files (`wr == 0 && failed == 0 && same == count`), updating `.ngpuadd2.stamp` while returning `0` so `tb376fc_sysapps_refresh_caches()` preserves valid `.csstore` LaunchServices caches without a redundant cold rebuild.
- **Verified Root Envelope (`verified_root.{h,c}`)**:
  - Freestanding C11 verified root envelope parser shared with storage bring-up.

## Verification

The common ASan+UBSan and ISO C11 `-pedantic` suites (`drivers/common/tests/test_perf_trace.cpp` — 8 tests, `drivers/common/tests/test_qcom_ipc_smmu.cpp` — 23 tests, `tests/test_warm_ls_stamp.c`, `tests/test_ui_identity_and_ext_disp.c`, `tests/test_psci_deep_idle.c`, `tests/test_native_swap_guard.c`, and `tools/perf/analyze_perf_trace.py --self-test`), strict ISO C11/C++17 header syntax checks, and kernel archive safety gates are tested automatically via:

```bash
python3 -B tools/test.py --suite common --suite headers --suite power --suite audio --suite storage
python3 -B tools/build.py --unixnu-root /path/to/UniXNU --only common --out-dir /tmp/tb376fc-common
```
