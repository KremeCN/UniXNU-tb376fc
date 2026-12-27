# TB376FC Hardware Support Matrix

Target device: **Lenovo Xiaoxin Pad Pro 13 (TB376FC)** — Qualcomm SM8735P SoC,
13.0-inch 3504x2190 Dual-DSI LCD (144 Hz panel driven at 60/120 Hz ProMotion),
12 GiB LPDDR5X, 256 GB UFS 4.0 storage (GPT `userdata` LBA `6419880..59293690`), running **UniXNU** with iPadOS 27.0.1
(`24A446`, `arm64e`).

## Status & Evidence Definitions

### Support Status Tiers

- **Working**: Primary hardware path operates reliably in regular use within
  the documented scope.
- **Partial**: Core path operates on hardware, while specific protocol tiers,
  media profiles, accessory bridges, or Apple Silicon-only features remain
  unimplemented or pending validation.

### Validation Evidence Levels

- **Device-verified**: Observed and verified on physical TB376FC hardware.
- **Host-tested**: Verified by host ASan+UBSan unit tests or register-level
  simulation, without full physical validation of that specific path.
- **Implemented**: Present in driver or tooling code, pending dedicated
  validation.
- **Unsupported**: Not implemented in software or absent in hardware.

## Subsystem Support Matrix

| Subsystem | Hardware Block | Driver Path | Supported Functionality | Primary Boot-Args | Host Test Suites | Status |
|---|---|---|---|---|---|---|
| GPU (KMD) | Adreno 825 (Gen8.6.0), GMU CM3, TZ Zap, SMMU | `drivers/gpu/kmd/` | 3D acceleration, single-RB0 software priority scheduler, coherent scanout tracking, DPU VBlank front-buffer latch guard, 120 Hz DCVS with 79 C daily thermal cap, GMU HFI/IFPC and S2Idle park, `NativeAdrenoPool` cross-PID zeroed grants | `tb376fc-gpu-ifpc=2`, `tb376fc-gpu-cam-pace=1` | 7 suites (`test_gpu_*`) | Partial |
| GPU (Userspace) | Metal -> Metal2Vulkan -> Mesa Turnip | `drivers/gpu/metal/`, `patches/{adreno-metal,turnip,metal2vulkan}/` | `NativeAdrenoMetal` shim, `metal2vulkan-runtime` translation, Mesa Turnip A8xx Vulkan driver (`tum=n` NoBin GMEM, exact-height linear RT tiling, `TILE6_3` + UBWC 5.0), 2-quanta `DisplayTimings` and `SpringBoard` presentation modifier sync | `tum=n` | 8 suites (`test_gpu_metal_addon`, `test_turnip_*`, `test_metal_*`) | Partial |
| Internal Display | DPU 12.0.3, Dual-DSI NT36536 (3504x2190) | `drivers/display/dpu/` | 60/120 Hz adaptive ProMotion SDR, touch/stylus boost wakeup, per-surface pacing, `IOMobileFramebuffer` VBlank feedback, scanline latch timer, optional QSEED4 render scaling (`tb376fc-dpu-scale`), Dual-DSI ULPS, linear color pipeline, backlight soft-ramp | `vsync=120`, `fb-bgra=1`, `tb376fc-dfps=120`, `tb376fc-promotion=1` | 7 suites (`test_dpu_*`, `test_disp_ulps`, `test_promotion`, `test_bl_wake_ramp`) | Working |
| External Display & DP Audio | QMP v420 Combo PHY, DP PLL, DPU `INTF_0`, ADSP SPF | `drivers/display/dp/` | USB-C DisplayPort Alt-Mode (EDID/DisplayID parsing, HBR3..RBR link training, external `dispext0` SDR scanout up to 3840x2160 at 60 Hz, DP Audio SDP with volume control, S2Idle park, native Displays Settings integration) | `tb376fc-dp=3`, `tb376fc-dp-pm=1`, `tb376fc-dp-audio=2`, `tb376fc-dp-aud-ladder=1` | 3 suites (`test_dp_ext`, `test_usb_dp`, `test_ui_identity_and_ext_disp`) | Partial |
| Camera (Rear & Front) | Spectra CAMSS, OV13B10 + GT9772 VCM, front GC08A8 | `drivers/camera/` | Rear 4K (3840x2160) and 1080p capture with continuous autofocus, front 1632x1224 capture, Adreno 825 Metal GPU ISP demosaic (`420v`/`420f`, BT.709), `UVCAssistant` CMIO extension and `H6ISP.mediacapture`, JPEG photo and H.264 `.mov` recording, S2Idle sleep abort | `tb376fc-cam=7` | 3 targets (`test_camera_kernel`, `test_camera_ext`, `check_camera_metallib`) | Partial |
| Speakers & Microphones | ADSP AudioReach SPF/GPR, 4x AW88461, WCD939x | `drivers/audio/` | Quad-speaker IMU orientation routing, factory calibration, integer DSP limiter, silent-default boot, idle SPF quiesce, dual-microphone TX capture with dedicated Audio RPMh hold | `tb376fc-audio=1`, `tb376fc-mic=1`, `tb376fc-audio-delay-ms=8500` | 2 suites (`test_audio`, `test_mic_tx`) | Working |
| Wi-Fi (2.4 / 5 GHz) | Qualcomm WCN7750 (WPSS, QMI/CE/HTC/WMI) | `drivers/connectivity/wifi/` | 2.4 and 5 GHz single-link `802.11a/b/g/n/ac/ax` station mode, WPA2/WPA3-Personal association, Settings integration, active-touch scan deferral, S2Idle power save | `tb376fc-wifi=2`, `tb376fc-wifi-settings=1`, `tb376fc-wifi-ps=3` | 6 suites (`test_wifi_*`) | Partial |
| Bluetooth & BLE | Qualcomm WCN7750 BT UART / NVM / TLV | `drivers/connectivity/bt/` | HCI UART bridge, Skywalk transport, `sbin/BlueTool`, Settings integration, BLE HOGP HID, Classic/LE pairing, wideband SCO/mSBC audio, active-stylus BLE button snoop | `tb376fc-bt=1`, `tb376fc-bt-settings=1`, `tb376fc-bt-pen-snoop=1` | 5 suites (`test_bt_*`) | Partial |
| USB Device, OTG & CDC-NCM | Qualcomm DWC3 USB3/USB2 + QMP PHY | `drivers/connectivity/usb/` | USB peripheral CDC-NCM networking (`en0`), VBUS tracking, USB-C dock role transitions, USB-OTG host HID and Mass Storage; verification-only `TDBG` debug/trace interface omitted in `--mode prod` (see [USB Validation Breakdown](#usb-device-cdc-ncm-and-otg-validation-breakdown)) | `tb376fc-usb-ncm=1`, `tb376fc-usb-vbus-track=1`, `tb376fc-otg-host=2` | 4 suites (`test_usb_vbus_c11`, `test_usb_vbus`, `test_usb_otg`, `test_usb_net_dbg`) | Partial |
| Internal Storage & Swap | Qualcomm UFS 4.0 host + VerifiedRoot | `drivers/storage/` | QD=8 UFS 4.0 VerifiedRoot read-only SystemOS/Cache (`--ufs-trust-anchors` configurable), LBA-firewalled read/write Data volume, AHIT link power management, persistent NVRAM/COW, VM swap compressor | `tb376fc-ufs-data=1`, `tb376fc-ufs-ahit=1`, `tb376fc-swap=1`, `-apfs_shared_datavolume` | 2 suites (`test_ufs_storage`, `test_nvram_cow_persist`) | Working |
| microSD Card | Qualcomm SDCC2 SDHCI (`lifs` kext) | `drivers/connectivity/sdcard/` | Hot-plug detection, SDHC/SDXC block I/O, `Files.app` mounting via `lifs`, S2Idle suspend/resume | `tb376fc-sdcard=2` | 1 suite (`test_sdcard`) | Working |
| Video Decode (VPU) | Qualcomm Iris 3.3 / Venus VPU30 (`vpu30_2v.mbn`) | `drivers/power/Tb376fcVpu*.cpp`, `drivers/video/vt/` | Hardware 8-bit 4:2:0 H.264 and HEVC decode up to 4K, 4-to-20-slot dynamic DPB reuse, multi-session deferred reset with orphaned DMA quarantine, `H8.videodecoder` `VideoToolbox` plug-in | `tb376fc-vpu=2`, `tb376fc-vpu-idle=1` | 3 targets (`test_vpu`, `test_vpu_vt`, `test_vpu_vt_pack`) | Partial |
| Touch & Active Stylus | Novatek NT36536 SPI TDDI + AP501U pen | `drivers/input/touch/` | 10-finger multi-touch `IOHIDDevice`, concurrent stylus/palm rejection, lock-free touch-to-120 Hz boost, stylus tilt/pressure/hover/buttons, LPWG tap-to-wake, smart-cover interlock | `tb376fc-touch=1`, `tb376fc-touch-lpwg=1`, `tb376fc-stylus=1` | 4 suites (`test_multitouch`, `test_tap_wake`, `test_stylus`, `test_tddi_lpwg`) | Working |
| Keys, Battery, RTC & Power | PMK8550 SPMI, EPSS, PSCI | `drivers/input/keys/`, `drivers/power/`, `patches/xnu/0002` | Power/Volume `IOHIDDevice`, read-only `IOBattery` telemetry with S2Idle poll backoff, RTC, symmetric 5-Big EPSS CPU frequency/thermal governor (< 85 C hard rail), PSCI deep idle and coordinated S2Idle | `tb376fc-epss=1`, `tb376fc-chg-ctrl=0`, `tb376fc-a1-tier=4`, `tb376fc-psci-idle=4` | 4 suites (`test_smart_battery`, `test_backlight`, `test_epss_smooth`, `test_spmi_keys`) | Partial |
| Sensors (IMU, ALS, Hall) | Qualcomm Sensor Hub (QSH) + GPIO 135 Hall | `drivers/sensors/` | Accelerometer and gyroscope orientation, ambient light/color sensor bridge, Hall magnetic smart-cover sleep/wake | *(platform bootstrap)* | 3 suites (`test_imu`, `test_als_color`, `test_sensors_peripherals`) | Partial |
| Common IPC, SMMU & Helpers | SMEM/GLINK/SMP2P/QMI, TZ PAS, SMMU, PerfTrace | `drivers/common/`, `patches/xnu/`, `tools/perf/` | Shared QCOM IPC/SMMU mapping and TLB quarantine, late `OSMetaClass` registration, warm LaunchServices stamp preservation, PSCI/swap helpers, verification-only lazy 8 MiB `PRF1` trace ring | *(shared core; verify: `tb376fc-perf-trace=1`)* | 8 targets (`test_perf_*`, `test_qcom_ipc_smmu`, `test_warm_ls_stamp`, `test_psci_deep_idle`, `test_native_swap_guard`) | Working |

## Validation Coverage & Known Limitations

### USB Device, CDC-NCM, and OTG Validation Breakdown

Low-level DWC3 interface layouts, endpoint numbers, and register states are
documented in [drivers/connectivity/README.md](../drivers/connectivity/README.md).

- **Supported functionality**:
  - USB peripheral CDC-NCM Ethernet (`en0`, `tb376fc-usb-ncm=1`) yielding the
    default route to Wi-Fi (`en1`) when wireless networking is active.
  - Dual-role USB-OTG host mode (`tb376fc-otg-host=2`) for USB HID keyboards,
    mice, Mass Storage devices, and USB-C dock transitions.
  - Verification-only `TDBG` console, command, and `PRF1` trace transport
    (`tb376fc-usb-dbg=1`), sharing a unified kernel binary with `--mode prod`
    while omitted from production USB descriptors and left unconfigured in DWC3
    hardware when disabled.
- **Validation coverage**:
  - **Device-verified**:
    - USB 2.0 High-Speed (480 Mbps) peripheral enumeration and physical USB-C
      cable unplug/replug re-enumeration on Linux hosts.
    - Production (`--mode prod`) 3-interface enumeration (`IF 0..2`, 103 B
      configuration descriptor) with zero debug interface (`0xFF/0xDB`) and
      zero debug Bulk endpoints (`0x02`/`0x82`) exposed in sysfs or raw
      descriptors across initial boot and cable replug, with all five Android
      `_b` boot partitions verified SHA-256 unchanged after returning to
      Android.
    - Production-mode CDC-NCM bidirectional IPv4 connectivity on Linux while
      awake, display-off traffic suspension during S2Idle, and automatic
      connectivity recovery after screen wake and after USB-C cable replug.
    - Verification (`--mode verify`) 4-interface enumeration (`IF 0..3`, 126 B
      configuration descriptor, `DALEPENA` `0xBF`), concurrent `TDBG` commands,
      complete `PRF1` trace pulls, and CDC-NCM traffic over separate Bulk
      endpoints on the same DWC3 controller (no packet loss observed during
      testing), plus kernel-logged S2Idle `ncm_gate=1` sleep gating and
      automatic NCM recovery on wake.
    - USB-OTG HID and Mass Storage operation, and USB-C DisplayPort Alt-Mode
      output at 3840x2160 at 60 Hz SDR with DP Audio.
  - **Host-tested**:
    - USB 3.x SuperSpeed configuration descriptor generation (121 B production,
      156 B verification).
    - Production DWC3 `DALEPENA` (`0x8F`) endpoint-enable bitmask, physical
      endpoint 4/5 TRB and transfer-resource suppression, and EP0 STALL
      responses for String `#5` and out-of-range interfaces.
    - Same-tick USB bus reset `configGeneration` re-arming and VBUS
      disconnect/re-enumeration transitions (`test_usb_net_dbg`,
      `test_usb_vbus`, `test_usb_vbus_c11`, `test_usb_otg`).
- **Known limitations & pending checks**:
  - Pending live-device validation: physical USB 3.x SuperSpeed peripheral
    enumeration and Windows host CDC-NCM interoperability.
  - **Unsupported**: USB Audio Class DACs, external UVC webcams, USB Ethernet
    host adapters, and USB4 / Thunderbolt.

### Other Subsystems: Unsupported Features & Validation Boundaries

- **Absent Apple Silicon and optional hardware blocks** (**Unsupported**):
  TB376FC has no Apple Neural Engine (`ANE`), Secure Enclave Processor (`SEP` —
  Face ID, Touch ID, Apple Pay, and hardware SEP keybags are unavailable;
  keystore state uses `AppleKeyStoreState` + `SoftwareAES`), ProRes hardware
  codec, GPS/GNSS, cellular modem, NFC, UWB, or rear camera LED flash.
- **Wi-Fi and Apple Continuity**:
  - **Device-verified**: 2.4 and 5 GHz single-link `802.11a/b/g/n/ac/ax`
    station association with WPA2/WPA3-Personal.
  - **Unsupported**: 6 GHz operation, Wi-Fi 7 (`802.11be`) Multi-Link Operation
    (MLO) and 320 MHz channels, 802.1X WPA-Enterprise, Personal Hotspot
    soft-AP, and AWDL-based Continuity features (AirDrop, Handoff, Sidecar,
    Universal Control, Continuity Camera, AirPlay P2P).
- **Video codecs and graphics translation**:
  - **Device-verified**: `H8.videodecoder` + Iris 3.3 VPU 8-bit 4:2:0 H.264 and
    HEVC hardware decode up to 4K (4096x2304); Metal translation through
    `NativeAdrenoMetal` -> `metal2vulkan-runtime` -> Mesa Turnip on single-RB0
    scheduling.
  - **Unsupported**: 10-bit / HDR10 / Dolby Vision hardware decode, VP9, AV1,
    hardware video encoding (`VTCompressionSession`), hardware ray tracing,
    mesh shaders, Metal 3 sparse resources, and hardware multi-RB preemption.
- **Internal and external display**:
  - **Device-verified**: Internal 3504x2190 60/120 Hz SDR scanout
    (`MaxNumLayers=1` single composited plane) and external USB-C DP Alt-Mode up
    to 3840x2160 at 60 Hz SDR with DP Audio.
  - **Host-tested**: External DP refresh rates above 60 Hz
    (`tb376fc-dp-max-hz`; capped at 60 Hz by default).
  - **Unsupported**: Internal 144 Hz panel mode, HDR/EDR, HDCP, and DisplayPort
    MST daisy-chaining. Switching external displays from mirroring to Stage
    Manager extended desktop in iPadOS 27 requires an attached mouse/trackpad
    and keyboard.
- **Camera and accessory bridges**:
  - **Implemented** (not device-verified): Pogo-pin keyboard/trackpad bridge in
    `drivers/sensors/` (no physical pogo accessory tested).
  - **Unsupported**: ANE-dependent camera effects (Portrait, Studio Light,
    Center Stage) and RAW DNG capture.
- **Power management and charging**:
  - **Device-verified**: Coordinated S2Idle sleep (`PSCI CPU_SUSPEND`, GMU CX
    slumber, Dual-DSI ULPS, peripheral worker parking) and autonomous PMIC
    charging with read-only OS battery telemetry (`tb376fc-chg-ctrl=0`).
  - **Unsupported**: S3 suspend-to-RAM and host-controlled charge thresholds.

## Measured Hardware Baseline

Measured on TB376FC hardware booted via RAM-only `fastboot boot` (without
flashing Android boot partitions) running iPadOS 27.0.1 (`24A446`) built from
`UniXNU-tb376fc` and `uefi-tb376fc`:

- **120 Hz native 3504x2190 graphics and thermal behavior**:
  - Counterbalanced 3x `AB/BA/AB` profile (6 cold-matched 33.3 C boots per arm,
    `frame_source=DPU_LATCH`, 0 dropped frames, peak CPU 80.0–84.4 C < 85.0 C):
    4-scene pooled 80.31 AG FPS (85.5 Raw FPS, P99 58.35 ms, 13.82% frames
    > 16.67 ms), with `HOME_SWIPE` 99.17 AG FPS, `CONTROL_CENTER` 66.12 AG FPS,
    `TODAY_VIEW` 65.41 AG FPS, `MULTITASK_SWITCH` 78.38 AG FPS, and
    `VERTICAL_SCROLL` (`Preferences.app`) 111.09 AG FPS (P99 16.75 ms).
  - Sustained 15-cycle (> 17.5-minute) thermal soak (33.3 C -> 38.7 C battery,
    0 GPU hangs, 0 SMMU faults, peak CPU 84.4 C): hot steady-state (`r4..r13`)
    84.5 Raw FPS, 4-scene pooled 79.20 AG FPS, `CONTROL_CENTER` 66.72 AG FPS,
    and `VERTICAL_SCROLL` 111.8 FPS.
  - Optional 2880x1800 QSEED4 scaling (`tb376fc-dpu-scale=2`): 91.16 Raw FPS,
    4-scene pooled 86.18 AG FPS, `CONTROL_CENTER` 73.96 AG FPS. Native
    3504x2190 (`tb376fc-dpu-scale=0`) remains the default.
  - Scanout integrity: lossless `FBCAP001` framebuffer captures (`blk16=0`,
    `hrow=0`, 0 stripe seams, 0 SMMU faults) across Home, Control Center, Today
    View, App Switcher, and `Preferences.app`, with `tb376fc-disp-sync=1`
    eliminating Home <-> App Switcher pre-commit flashes (0/110 across 3 cold
    boots).
- **Video decode, camera, boot time, and standby**:
  - **Iris 3.3 VPU (576 MHz, 0 SMMU faults)**: 8-bit 4:2:0 H.264 10-frame
    IDR+9P at 6.44 ms/frame (~155 FPS), 1920x1080 Main CABAC with exact display
    crop (23.45 ms), 8-bit Main HEVC (9.81 ms), and multi-session concurrent
    decode with zero orphaned DMA leaks.
  - **Camera**: Rear OV13B10 3840x2160 (`420v` and `420f`) with GT9772 VCM CAF
    and front 1632x1224 capture via Adreno 825 Metal GPU ISP demosaic, JPEG and
    H.264 `.mov` capture in `Camera.app`, and clean S2Idle sleep abort/resume.
  - **Warm boot**: Unchanged-addon stamp preservation (`wr=0 -> ngpu_mm=0`)
    reaches `SpringBoard` in 43.1–49.3 s (-38.7 s vs cold LaunchServices
    rebuild).
  - **S2Idle standby and Android boot-partition integrity**: 5 consecutive
    S2Idle sleep/wake cycles resume directly to 120 Hz UI with 0 SMMU faults;
    5-minute Lock-Screen S2Idle holds 27.1 C battery / 32.2 C SoC floor; all 5
    Android `_b` boot partitions (`boot_b`, `init_boot_b`, `vendor_boot_b`,
    `dtbo_b`, `vbmeta_b`) remain SHA-256 identical across verification runs
    (persistent UniXNU Data/NVRAM writes remain confined to the LBA-firewalled
    Data container).
- **Image and link budgets**:
  - Deterministic 110,071,808 B Android v4 `boot.img` with 12.79 MiB free in
    the 48 MiB FAT32 ESP, 0 unresolved kernel symbols, `__DATA = 0x1e0000`
    (32 KiB below `0x1e8000`), and `__TEXT_EXEC + __KLD = 0xb58000` (224 KiB
    below `0xb90000`). See [docs/build-guide.md](build-guide.md) for
    `boot-args` size gates and packaging options.
  - Host test suite (`python3 -B tools/test.py`): 88/88 targets PASS (65
    ASan+UBSan suites, 11 header checks, 12 hygiene and packaging checks).
