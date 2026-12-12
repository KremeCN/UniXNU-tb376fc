# TB376FC Camera Drivers (CAMSS Kernel, UVC Extension & H6ISP Shim)

This directory contains the end-to-end freestanding kernel and userspace camera stack for the **Lenovo Xiaoxin Pad Pro 13 (TB376FC / Qualcomm SM8735P)**:

- **CAMSS Kernel Driver (`kernel/`)**:
  - Qualcomm CAMSS IFE, CSIPHY, CCI I2C, VCM autofocus actuator, and Rear/Front sensor bring-up (`Tb376fcCamera.{h,Core.cpp,Xnu.cpp}`), 4-buffer lock-free RDI capture ring, TSENS thermal guard, S2Idle 0 mW sleep-park / wake-resume, and shared kernel/userspace IPC ABI (`Tb376fcCameraIpc.h`).

- **CMIO UVC Camera Extension (`extension/`)**:
  - `CMIOExtensionProvider` (`UVCAssistant`, `Tb376fcCameraExtension.mm`, `Tb376fcCameraIpcClient.{h,cpp}`, `Tb376fcCMIOExtensionShim.h`, `Info.plist`, `com.apple.cmio.uvcassistantextension.plist`, `Tb376fcCameraExtension.entitlements.plist`).
  - Dual-path MIPI RAW10 -> BT.709 NV12 ISP: zero-diff Metal compute shader (`Tb376fcCameraIsp.metal`, `Tb376fcCameraMetalIsp.{h,mm}`, `Tb376fcCameraIspMetallibData.h`) and NEON/portable integer fallback (`Tb376fcCameraIsp.{h,cpp}`) with AWB, center-weighted AE, Rear Contrast-AF, parallel 4-stripe anti-tear snapshot copy, and downstream backpressure control.

- **H6ISP Userspace Shim (`h6isp-shim/`)**:
  - `Tb376fcH6IspShim.{m,Logic.h}`: zero-ANE VideoEffects disable policy, `BWPixelTransferNode` stale-frame drop guard (preserving >= 10 fps floor and metadata safety), and format/DeviceType remapping.

## Boot Arguments

- `tb376fc-cam=0..7` — Select camera kernel mode (`0`=off, `6`=ring self-test, `7`=service mode with 0 mW idle).
- `tb376fc-cam-vfx=0|1` — Control zero-ANE VideoEffects disable override in H6ISP shim.
- `tb376fc-cam-drop-stale=0|1` — Control `BWPixelTransferNode` stale-frame drop guard.

## Host ASan + UBSan Unit Tests

From the repository root (all suites compile with `-Wall -Wextra -Werror -fsanitize=address,undefined`):

```bash
# 1. CAMSS kernel driver suite (9 suites, 1,196 assertions)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -Idrivers/camera/kernel \
  drivers/camera/kernel/Tb376fcCameraCore.cpp \
  drivers/camera/tests/test_camera_kernel.cpp \
  -o /tmp/test_camera_kernel && /tmp/test_camera_kernel

# 2. UVC camera extension, ISP, IPC & H6ISP shim suite (21 suites, 754,002 checks)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -Idrivers/camera/kernel -Idrivers/camera/extension -Idrivers/camera/h6isp-shim \
  drivers/camera/extension/Tb376fcCameraIsp.cpp \
  drivers/camera/extension/Tb376fcCameraIpcClient.cpp \
  drivers/camera/extension/Tb376fcCameraDiagCore.cpp \
  drivers/camera/tests/test_camera_ext.cpp \
  -o /tmp/test_camera_ext && /tmp/test_camera_ext
```
