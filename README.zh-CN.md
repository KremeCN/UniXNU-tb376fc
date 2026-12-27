# TB376FC UniXNU 板级支持包

[English](README.md) | 中文

本项目让 **联想小新 Pad Pro 13（TB376FC）** 通过 **UniXNU** 运行 iPadOS，提供高通骁龙 8s Gen 4（`SM8735P`）平台的板级支持包、内核驱动、上游补丁及确定性镜像构建工具。当前适配系统版本为 **iPadOS 27.0.1（`24A446`，`arm64e`）**。

本仓库仅包含源代码、构建脚本、ABI 描述符与补丁，不分发 Apple 系统镜像、专有固件二进制或逐台设备的出厂校准数据（许可证归属及硬件互操作寄存器表说明见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)）。构建完整的启动镜像与用户态图形附加组件（Addon）除需配合以下两个配套仓库外，还需准备 `UniXNU` 源码工作树、Mesa 与 `metal2vulkan` 源码、iOS SDK，以及用户自行合法获取的 Apple 系统载荷、设备原厂启动镜像和板级固件：

- [`uefi-tb376fc`](https://github.com/KremeCN/uefi-tb376fc)：TB376FC 专用 Project Mu UEFI 固件与两遍（two-pass）构建工具。
- [`UniXNU-sm8735-common`](https://github.com/KremeCN/UniXNU-sm8735-common)：`SM8735` / `SM8735P` 系列共享 Format 2 SoC 配置。

> [!WARNING]
> **实验性项目，请勿直接刷入启动分区**
> - **测试前请先备份：** 请完整备份设备数据，并确保具备可用的 Fastboot 或设备恢复流程。
> - **仅限内存启动（`fastboot boot`）：** 打包生成的 `boot.img` 约为 `105.0 MiB`（`110,071,808 B`，内嵌 48 MiB FAT32 ESP），超过设备 `boot_a` / `boot_b` 物理分区容量（`96 MiB`），严禁执行 `fastboot flash boot`。
> - **内存启动仍会写入存储：** `fastboot boot` 不会改写 Android 启动分区，但系统运行期间会向已配置的 UFS Data 区间（`SHNGDAT1`、NVRAM、COW 与 swap）写入持久化数据。
> - **已验证硬件规格：** 目前仅在联想小新 Pad Pro 13（`TB376FC`，**12 GiB LPDDR5X + 256 GB UFS 4.0** Wi-Fi 版）上完成实机验证。UFS 驱动会校验磁盘 `userdata` 分区的实际 GPT 布局（见 `board.toml` 与 `drivers/storage/Sm8735UfsRoProbe.h`），不匹配时拒绝挂载；其他存储容量或其他 `SM8735` 系列设备尚未验证。

## 架构概览

- **14 个 freestanding（不依赖标准库）`arm64e` 内核驱动组件**：
  - **图形与显示**：Adreno 825 GPU KMD（软件优先级调度、一致性直接扫描输出（direct scanout）追踪、VBlank 锁存保护、温度阶梯降频及 GMU HFI/IFPC 电源管理）；60/120 Hz ProMotion Dual-DSI DPU 内屏驱动（`3504 × 2190`，支持逐表面帧步进、`IOMobileFramebuffer` VBlank 反馈与可选 QSEED4 渲染缩放）；USB-C DisplayPort Alt-Mode 外接显示输出（最高 `3840 × 2160` @ 60 Hz SDR，支持 DP 音频）。
  - **多媒体与音频**：高通 Spectra CAMSS 双摄驱动（后置 OV13B10 `3840 × 2160` + GT9772 VCM 连续自动对焦，前置 GC08A8 `1632 × 1224`）；Iris 3.3 / Venus VPU 硬件 8-bit 4:2:0 H.264 与 HEVC 视频解码驱动；基于 ADSP AudioReach SPF、由四颗 AW88461 智能功放驱动并支持方向感知的四扬声器系统，以及 WCD939x 双麦克风采集。
  - **无线连接、存储、输入与电源**：WCN7750 2.4/5 GHz 单链路 Wi-Fi STA 与蓝牙/BLE HID/SCO；DWC3 USB 从机 CDC-NCM 网络、USB-OTG 主机 HID/大容量存储及扩展坞角色切换；VerifiedRoot UFS 4.0 只读/读写分区存储（支持持久化 NVRAM/COW）与 microSD 卡；PMK8550 智能电池遥测、背光、RTC、电源/音量键、EPSS CPU 温控调频与 S2Idle 待机；Novatek SPI 多点触控、主动式手写笔、LPWG 双击唤醒及 QSH IMU/环境光/霍尔皮套传感器。
- **用户态图形、多媒体与连接组件**：
  - `NativeAdrenoMetal`、`metal2vulkan-runtime`（通过 `tools/build_rust_bridge.py` 与 `tools/policies/Cargo.bridge.lock` 确定性构建）与 Mesa Freedreno Turnip，由 `tools/build_gpu_addon.py` 打包为图形 Addon 并进行 4 KiB 页签名。
  - `UVCAssistant`（采用 Adreno 825 Metal GPU ISP 去马赛克的 `CMIOExtensionProvider`）与 `H6ISP.mediacapture`（位于 `drivers/camera/`）。
  - `H8.videodecoder`（`drivers/video/vt/`），适配 iPadOS 27 `VideoToolbox` 的硬件 8-bit 4:2:0 H.264/HEVC 解码插件。
  - `sbin/BlueTool`（`drivers/connectivity/bt/userspace/BlueTool.c`），由 `tools/build.py` 编译的蓝牙守护进程与命令行辅助工具。
- **生产构建与验证构建**：
  - 生产镜像（`--mode prod`）保留 CDC-NCM 网络与 USB-OTG 功能，不暴露 USB 调试接口；验证镜像（`--mode verify`）额外启用 USB 调试控制台与自动化测试能力，并支持按需开启 `PRF1` 性能追踪（`tb376fc-perf-trace=1`）。两种模式共用同一内核二进制。
  - 构建配置详见 [docs/build-guide.md](docs/build-guide.md)，各子系统支持等级、验证覆盖范围与已知限制详见 [docs/hardware-matrix.md](docs/hardware-matrix.md)。
- **主机端测试与 CI 检查**：
  - `tools/test.py` 包含 88 项主机端测试目标（65 组 ASan+UBSan C/C++ 驱动与 XNU 辅助单测、11 项 C11/C++17 头文件检查，以及 12 项仓库卫生、打包、签名、锁文件与追踪工具检查）；GitHub Actions 工作流配置见 [.github/workflows/ci.yml](.github/workflows/ci.yml)，也可直接在本地运行。
  - `tools/build.py` 交叉编译全部 18 个内核与用户态组件，并检查确认所有内核目标文件不含 FP/SIMD 指令、`dc zva` 指令、栈保护符号引用及 `__mod_init_func` 静态初始化段。

## UniXNU Format 2 支持

本仓库已接入上游 `UniXNU` Format 2 规范：

- 板级元数据（[board.toml](board.toml)）、共享 `sm8735` SoC 源（[feeds.toml](feeds.toml)、[unixnu.lock](unixnu.lock)）与板级设备树（[dts/tb376fc.dts](dts/tb376fc.dts)）。
- 四层 XNU 补丁继承与内核配置（[configs/tb376fc_defconfig](configs/tb376fc_defconfig)）。
- 原生 `arm64e` 内核与 14 个驱动组件归档编译，以及保留 `corecrypto` 的 `MH_FILESET` 内核预链接（`./unixnu build kernel` / `./unixnu build prelink`）。
- 上游打包入口预检（[scripts/package.sh](scripts/package.sh) `--check`）、含 16 个子系统条目的结构化移植记录（[porting.toml](porting.toml)）与外部固件清单（[proprietary-files.txt](proprietary-files.txt)）。

完整的 Android Boot Image v4 先通过配套仓库 [`uefi-tb376fc`](https://github.com/KremeCN/uefi-tb376fc) 中的 `tools/build_uefi.py` 构建两遍（two-pass）SEC + High-DRAM DXE 固件，再由本仓库的 [tools/pack.py](tools/pack.py) 与 `DynamicBoot` 跳板组装生成。详见 [docs/build-guide.md](docs/build-guide.md)。

## 快速开始

> [!NOTE]
> 运行前两步**主机端测试与仓库卫生检查**无需 iOS SDK、外部设备固件或 Apple 系统镜像，仅需主机安装常规编译与检查工具（`python3`、`clang`/`lld`/`llvm`、`g++`、`device-tree-compiler`、`patch` 与 `libssl-dev`）。执行第 3–6 步交叉编译与打包前，请先按 [docs/build-guide.md](docs/build-guide.md) 准备好 `UniXNU` 构建树、iOS SDK、UEFI 产物及外部资产。

```bash
# 1. 运行全部 88 项主机端测试
python3 -B tools/test.py

# 2. 运行独立仓库卫生与二进制文件（blob）检查
python3 -B tools/check_hygiene.py

# 3. 交叉编译全部 18 个内核与用户态组件
python3 -B tools/build.py \
  --unixnu-root /path/to/UniXNU \
  --sdk-root /path/to/sdks/iphoneos-26.2 \
  --out-dir /tmp/tb376fc-build

# 4. 构建确定性 arm64e Rust Metal2Vulkan 桥接归档
python3 -B tools/build_rust_bridge.py \
  --unixnu-root /path/to/UniXNU \
  --metal2vulkan-src /path/to/metal2vulkan \
  --sdk-root /path/to/sdks/iphoneos-26.2 \
  --out /tmp/tb376fc-bridge/libNativeMetalBridge_pac.a

# 5. 构建 Metal + Turnip 用户态 GPU Addon（含独立双目录确定性校验）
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

# 6. 打包生产态启动镜像（配合 uefi-tb376fc 产出的 SEC + DXE）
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

外部资产提取、`tools/prepare_app_cryptex_addon.py`、`tools/extract_sensor_registry.py`、`--ufs-trust-anchors` 及 `--mode verify` 用法详见 [docs/build-guide.md](docs/build-guide.md)。

## 文档索引

- [docs/architecture.md](docs/architecture.md) —— 引导链、XNU fileset 预链接、`24A446` `arm64e` PAC ABI 桥接、内核安全不变量与子系统协同机制。
- [docs/hardware-matrix.md](docs/hardware-matrix.md) —— 各子系统支持状态、验证证据分级、已知限制与实测基线数据。
- [docs/build-guide.md](docs/build-guide.md) —— 工具链配置、外部输入准备、可复现构建/打包流程与校验说明。
- [patches/README.md](patches/README.md) —— 上游补丁序列索引（`xnu`、`unixnu`、`adreno-metal`、`turnip`、`metal2vulkan`）。
- [CONTRIBUTING.md](CONTRIBUTING.md) —— 贡献指南、内核安全规范与本地 CI 命令。
- [SECURITY.md](SECURITY.md) —— 安全边界说明与私密漏洞报告策略。

## 仓库目录结构

| 目录 / 文件 | 内容说明 |
|---|---|
| `drivers/audio/` | 四声道 AW88461 扬声器功放、ADSP/SPF/GPR 音频路由、WCD939x 双麦克风采集（[README](drivers/audio/README.md)） |
| `drivers/camera/` | 高通 Spectra CAMSS 内核驱动、`UVCAssistant` CMIO 扩展、`H6ISP` 适配层（[README](drivers/camera/README.md)） |
| `drivers/common/` | 共享 QCOM IPC/SMMU/PAS 桥接、延迟 `OSMetaClass` 注册、`IOAudio2Device` ABI、`PRF1` PerfTrace 环形缓冲、待机协同（[README](drivers/common/README.md)） |
| `drivers/connectivity/` | WCN7750 2.4/5 GHz Wi-Fi STA、蓝牙/BLE HID/SCO + `BlueTool`、DWC3 USB 从机/OTG/扩展坞/CDC-NCM、microSD（[README](drivers/connectivity/README.md)） |
| `drivers/display/` | DPU 120 Hz ProMotion 内屏显示、帧步进、ULPS、色彩管线、DP Alt-Mode 与 DP 音频（[README](drivers/display/README.md)） |
| `drivers/gpu/` | Adreno 825 KMD、优先级调度器、GMU HFI/IFPC、`NativeAdrenoPool`、iPadOS 27 Metal 适配层与测试（[README](drivers/gpu/README.md)） |
| `drivers/input/` | Novatek SPI 触控、主动式手写笔、LPWG 双击唤醒、SPMI 电源/音量键（[README](drivers/input/README.md)） |
| `drivers/power/` | PMK8550 智能电池、双路 DSI 背光、RTC、EPSS 调频温控、Iris 3.3 / Venus VPU 解码器（[README](drivers/power/README.md)） |
| `drivers/sensors/` | QSH IMU（加速度计/陀螺仪）、ALS 环境光/色温传感器、霍尔皮套唤醒及外设辅助模块（[README](drivers/sensors/README.md)） |
| `drivers/storage/` | UFS 4.0 只读/读写存储、持久化 NVRAM 与 COW 存储、验签块设备与内存辅助库（[README](drivers/storage/README.md)） |
| `drivers/video/vt/` | iPadOS 27 `H8.videodecoder` `VideoToolbox` 硬件 8-bit H.264/HEVC 解码插件与测试工具（[README](drivers/video/vt/README.md)） |
| `patches/` | 针对 XNU、UniXNU、AdrenoMetal、Turnip 与 Metal2Vulkan 的上游补丁集（[README](patches/README.md)） |
| `tools/` | `test.py`、`check_hygiene.py`、`build.py`、`build_rust_bridge.py`、`build_gpu_addon.py`、`prepare_app_cryptex_addon.py`、`extract_sensor_registry.py`、`pack.py`、`abi_gen.py`、`codesign4k.py`、`retained_emit.py`、`perf/`、`boot_stub/`、`abi/`、`policies/` |
| `tests/` | 仓库卫生测试（`test_check_hygiene.py`）、打包与签名测试（`test_pack_and_codesign.py`）及 C11 XNU 辅助单测 |
| `reports/` | 脱敏归档的主机端测试、打包确定性及实机硬件验收 JSON 报告（由 `porting.toml` 引用） |
| `configs/`, `dts/`, `scripts/` | Format 2 内核配置（`tb376fc_defconfig`）、板级设备树（`tb376fc.dts`）、上游 `package.sh` 入口及预链接回归策略 |
| `board.toml`, `feeds.toml`, `unixnu.lock`, `local.toml.example`, `porting.toml`, `proprietary-files.txt`, `AGENTS.md` | UniXNU Format 2 板级元数据、`sm8735` SoC 源与锁文件、本地覆盖模板、含 16 个子系统条目的结构化移植记录、外部固件 SHA-256 清单及贡献者/Agent 规范 |

## 外部资产与法律声明

本项目为独立的开源硬件适配项目，与 Apple Inc.、Qualcomm Technologies, Inc. 及联想集团（Lenovo Group Ltd.）无任何关联。用户须自行在仓库外提供合法获取的 Apple OS 镜像载荷、设备原厂启动镜像及板级固件文件，并按 [docs/build-guide.md](docs/build-guide.md) 所述参数传入构建工具。

## 许可证

除以下明确标注的部分外，本仓库所有原创源代码、脚本与文档均按 **BSD-2-Clause-Patent** 许可证授权（详见 [LICENSE](LICENSE)）：

- `drivers/gpu/` 下明确标注 `SPDX-License-Identifier: MIT` 的文件（衍生自或对接上游 MIT 许可的 `UniXNU` `Adreno740` / `AdrenoMetal` 组件）保留 **MIT** 许可证（见 [LICENSES/MIT.txt](LICENSES/MIT.txt) 与 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)）。
- `patches/` 下的上游补丁序列遵循对应上游项目的许可证（对既有 XNU 文件的修改遵循 `APSL-2.0`，见 [LICENSES/APSL-2.0.txt](LICENSES/APSL-2.0.txt)；AdrenoMetal / Turnip / Metal2Vulkan 补丁遵循 `MIT`；UniXNU 补丁遵循 `BSD-2-Clause-Patent`；详见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)）。
