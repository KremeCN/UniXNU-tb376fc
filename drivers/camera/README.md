# TB376FC Camera Drivers (CAMSS Kernel, UVC Extension & H6ISP Shim)

This directory contains the end-to-end freestanding kernel and userspace camera stack for the **Lenovo Xiaoxin Pad Pro 13 (TB376FC / Qualcomm SM8735P)**:

- **CAMSS Kernel Driver (`kernel/`)**:
  - Qualcomm CAMSS IFE, CSIPHY, CCI I2C, Rear OV13B10 (`2104x1560` binned + full-resolution 4K `3840x2160` mode) and Front GC08A8 sensor bring-up, GT9772 10-bit VCM autofocus actuator with bounded slew-damped stepping (`Tb376fcCamera.{h,Core.cpp,Xnu.cpp}`), 4-buffer lock-free RDI capture ring, TSENS thermal guard, S2Idle 0 mW sleep-park / wake-resume (including in-flight capture abort, mid-open sleep/thermal classification to `kIOReturnAborted` via `tb376fc_cam_open_error_class()`, and post-open standby/sleep-epoch rollback before worker launch via `tb376fc_cam_open_should_abort_for_sleep()`), and shared kernel/userspace IPC ABI (`Tb376fcCameraIpc.h`).

- **CMIO UVC Camera Extension (`extension/`)**:
  - `CMIOExtensionProvider` (`UVCAssistant`, `Tb376fcCameraExtension.mm`, `Tb376fcCameraIpcClient.{h,cpp}`, `Tb376fcCMIOExtensionShim.h`, `Info.plist`, `com.apple.cmio.uvcassistantextension.plist`, `Tb376fcCameraExtension.entitlements.plist`).
  - Dual-path MIPI RAW10 -> BT.709 NV12 (`'420v'`/`'420f'`) ISP: 12× optimized Adreno 825 Metal compute demosaic (`Tb376fcCameraIsp.metal`, `Tb376fcCameraMetalIsp.{h,mm}`, `Tb376fcCameraIspMetallibData.h`) with 0-LSB parity against the NEON/portable integer fallback (`Tb376fcCameraIsp.{h,cpp}`), BT.709 color-attachment metadata propagated on both `CVPixelBuffer` and `IOSurface`, AWB, center-weighted AE, Rear GT9772 VCM Contrast-AF (CAF), safe 4-stripe P-core parallel anti-tear DMA ring snapshot copy, atomic live format-switch OOM rollback (`tb376fc_cam_fmt_switch_resolve()`, allocating replacement format/pool before releasing retained buffers and reverting + notifying CMIO on failure without a 30 Hz retry storm), and downstream backpressure / 4K buffer-pool sizing.

- **H6ISP Userspace Shim (`h6isp-shim/`)**:
  - `Tb376fcH6IspShim.{m,Logic.h}`: zero-ANE VideoEffects disable policy, `BWPixelTransferNode` stale-frame drop guard (preserving >= 10 fps floor and metadata safety), and format/DeviceType remapping.

## Live-Silicon Verification

Verified on TB376FC (`SM8735P`, iPadOS 27.0.1 `24A446`) across `PROBE_CMIO`, Rear OV13B10 4K (`3840x2160`) `'420v'` (`20/20` frames) and `'420f'` (`12/12` frames) capture with Metal ISP demosaic and GT9772 VCM CAF, plus clean 0 mW S2Idle sleep abort and wake recovery.

## Boot Arguments

- `tb376fc-cam=0..7` — Select camera kernel mode (`0`=off, `6`=ring self-test, `7`=service mode with 0 mW idle).
- `tb376fc-cam-vfx=0|1` — Control zero-ANE VideoEffects disable override in H6ISP shim.
- `tb376fc-cam-drop-stale=0|1` — Control `BWPixelTransferNode` stale-frame drop guard.

## Host ASan + UBSan Unit Tests

From the repository root (all suites compile with `-Wall -Wextra -Werror -fsanitize=address,undefined`, or run `python3 -B tools/test.py --suite camera`, which also verifies `Tb376fcCameraIspMetallibData.h` via `gen_camera_isp_metallib.py --check`):

```bash
# 1. CAMSS kernel driver suite (11 suites)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -Idrivers/camera/kernel \
  drivers/camera/kernel/Tb376fcCameraCore.cpp \
  drivers/camera/tests/test_camera_kernel.cpp \
  -o /tmp/test_camera_kernel && /tmp/test_camera_kernel

# 2. UVC camera extension, ISP, IPC & H6ISP shim suite (28 suites)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -Idrivers/camera/kernel -Idrivers/camera/extension -Idrivers/camera/h6isp-shim \
  drivers/camera/extension/Tb376fcCameraIsp.cpp \
  drivers/camera/extension/Tb376fcCameraIpcClient.cpp \
  drivers/camera/extension/Tb376fcCameraDiagCore.cpp \
  drivers/camera/tests/test_camera_ext.cpp \
  -o /tmp/test_camera_ext && /tmp/test_camera_ext
```
