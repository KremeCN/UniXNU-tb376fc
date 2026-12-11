# Third-Party Notices & License Attributions

Original board drivers, packaging scripts, tests, and documentation in
`UniXNU-tb376fc` are licensed under **BSD-2-Clause-Patent** (see
[LICENSE](LICENSE)). The components, upstream patch series, and hardware
interoperability tables listed below retain the copyrights and licenses of
their respective upstream authors.

## 1. MIT-Licensed GPU Components (`LICENSES/MIT.txt`)

- **`drivers/gpu/kmd/NativeAdrenoPool.{h,cpp}`**
  - Derived from and extended over upstream UniXNU `drivers/Adreno740`
    (`Copyright (c) 2026 NativeAdreno contributors`, MIT License).
  - Modifications and background zero-scrub extensions:
    `Copyright (c) 2026 KremeCN and UniXNU-tb376fc Contributors` (MIT License).
- **`drivers/gpu/kmd/{GeneratedIoGpuAbi24A446.h,OriginalAcceleratorABI24A446.h,Tb376fcIoGpuProvider.{h,cpp},Tb376fcIoGpuRegistration.cpp}`**
  and **`drivers/gpu/metal/*`**
  - Interoperate with and extend upstream UniXNU `drivers/AdrenoMetal`
    (`Copyright (c) 2026 NativeMetal contributors`, MIT License).
  - Licensed under the MIT License (`Copyright (c) 2026 KremeCN and UniXNU-tb376fc Contributors`);
    see [LICENSES/MIT.txt](LICENSES/MIT.txt).

## 2. Upstream Patch Series (`patches/`)

Unified diff files under `patches/` modify external checkouts fetched by the
user at build time:

| Path | Upstream Project | License | Upstream Attribution |
|---|---|---|---|
| `patches/xnu/*` | Apple Darwin XNU (`xnu-12377.121.6`) | `APSL-2.0` (modifications to existing XNU files; see [LICENSES/APSL-2.0.txt](LICENSES/APSL-2.0.txt)); explicit file-header `SPDX-License-Identifier` (`BSD-2-Clause-Patent`) for newly added standalone files | Copyright (c) Apple Inc. |
| `patches/unixnu/*` | UniXNU & submodules (`ArmCpu`, `DarwinBoot`, `GopFramebuffer`, `VerifiedRoot`, `XnuPrelink`) | `BSD-2-Clause-Patent` | Copyright (c) UniXNU Contributors |
| `patches/adreno-metal/*` | UniXNU `drivers/AdrenoMetal` | `MIT` | Copyright (c) 2026 NativeMetal contributors |
| `patches/turnip/*` | Mesa 3D Freedreno Turnip (`src/freedreno/vulkan/`) | `MIT` | Copyright (c) The Mesa 3D Graphics Library Contributors / Google LLC / Valve Corporation / Collabora Ltd. |
| `patches/metal2vulkan/*` | `metal2vulkan` Rust translation layer | `MIT` | Copyright (c) metal2vulkan Contributors |

Full texts of **BSD-2-Clause-Patent**, the **MIT License**, and the **Apple
Public Source License Version 2.0 (`APSL-2.0`)** are provided in
[LICENSE](LICENSE), [LICENSES/MIT.txt](LICENSES/MIT.txt), and
[LICENSES/APSL-2.0.txt](LICENSES/APSL-2.0.txt).

## 3. Hardware Interoperability Register & Command Tables

This repository contains zero proprietary executable firmware binaries and zero
per-device factory calibration dumps (all 11 external firmware and
sensor-registry inputs are listed in
[proprietary-files.txt](proprietary-files.txt) and supplied by the user at
build time). For silicon bring-up and hardware interoperability — following
standard Linux kernel driver practice — source files include non-executable
register-address/value tables and bus initialization sequences observed from
the TB376FC (`SM8735P`) hardware platform:

- **CSI camera sensor register initialization tables** (`GC08A8` and `OV13B10`
  PLL/timing/mode `{reg, val}` pairs) in
  `drivers/camera/kernel/Tb376fcCameraCore.cpp`, decoded from TB376FC camera
  module tables (`com.qti.sensormodule.*.bin`).
- **MIPI-DSI panel power-on DCS command sequence** (`NT36536`
  `qcom,mdss-dsi-on-command`, 417 bytes) in
  `drivers/display/dpu/Tb376fcDispUlps.h`, taken from the TB376FC runtime FDT.
- **SoC peripheral register offsets, bitfields, and initialization sequences**
  interoperable with Qualcomm SM8735P hardware blocks.
