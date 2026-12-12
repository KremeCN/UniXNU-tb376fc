# TB376FC Hardware Support Matrix

Target device: **Lenovo Xiaoxin Pad Pro 13 (TB376FC)** — Qualcomm **SM8735P**
SoC, 13.0-inch 3504x2190 Dual-DSI LCD (144 Hz panel, 120 Hz ProMotion), 12 GiB
LPDDR5X, UFS 4.0 storage, running **UniXNU** + iPadOS 27.0.1 (`24A446`, `arm64e`).

## Subsystem Support Matrix

| Subsystem | SoC / Hardware Block | Driver Path | Key Capabilities | Primary Boot-Args | Host ASan+UBSan Suites | Status |
|---|---|---|---|---|---|---|
| **GPU (KMD)** | Adreno 825 (Gen8.6.0), GMU CM3, TZ Zap (`PAS 13`), SMMU | `drivers/gpu/kmd/` | Full 3D acceleration, GMU HFI/IFPC + Mode 2 CX slumber, `NativeAdrenoPool` zero-init cross-PID grants, decoupled CPU/GPU thermal ladder (`< 85 C`), DPU scanout bridge | `tb376fc-gpu-ifpc=2`, `tb376fc-gpu-cam-pace=1` | 6 suites (`test_gpu_{ifpc,ptpool,pool,thermal_gov,coherence,guard}`) | **Verified** |
| **GPU (Userspace)** | Metal -> Metal2Vulkan -> Mesa Turnip (A8xx) | `drivers/gpu/metal/`, `patches/{adreno-metal,turnip,metal2vulkan}/` | `NativeAdrenoMetal` bundle, alias-VA import fast path, rotated IOSurface support, commit-time YCbCr queue/cache sync & GPU-write seed sync, MSAA resolve guard, undeclared RenderTarget usage & dependency tracking, binary-archive miss filter, chunked `KERN_DENIED` host-copy fallback, Lock Screen & `PosterBoard` clock normalization, KMD memory-pressure BO-cache drain, GMEM/UBWC/scissor culling, `raw_blr=0`, 4K signed | *(loaded via NGPUADD2 + TrustCache)* | 20-suite addon test (`test_gpu_metal_addon`) | **Verified** |
| **Internal Display** | Qualcomm DPU 12.0.3, Dual-DSI NT36536 (3504x2190) | `drivers/display/dpu/` | 60/120 Hz adaptive ProMotion + stylus boost, hardware-scanline 2-stage latch timer, VBlank underrun guard, Dual-DSI ULPS sleep/wake, linear color (`UCSC_IGC+PCC+GC_HPM`), DPU LLCC, backlight soft-ramp | `vsync=120`, `fb-bgra=1`, `tb376fc-dfps=120`, `tb376fc-promotion=1`, `tb376fc-dpu-llcc=1` | 5 suites (`test_{dpu_pcc,disp_ulps,promotion,bl_wake_ramp,dpu_llcc}`) | **Verified** |
| **External Display & DP Audio** | QMP v420 Combo PHY, 4 nm DP PLL, DPU `INTF_0`, ADSP SPF `0x2005` | `drivers/display/dp/` | USB-C DP Alt-Mode (AUX/EDID CTA-861, HBR3..RBR link training, up to 2560x1440@60+), `sde_dp` Audio SDP + `IOAudio2Device` (`'thun'`) volume control | `tb376fc-dp=3`, `tb376fc-dp-pm=1`, `tb376fc-dp-audio=2`, `tb376fc-dp-aud-ladder=1` | 2 suites (`test_dp_ext`, `test_usb_dp`) | **Verified** |
| **Camera (Rear & Front)** | Spectra CAMSS (CSIPHY/CSI/IFE/CCI), dual sensors | `drivers/camera/{kernel,extension,h6isp-shim}/` | Live dual-sensor capture (rear 1080p, front 1632x1224), FaceTime/Camera switching, Metal ISP, `UVCAssistant` CMIO extension + `H6ISP.mediacapture`, S2Idle sleep-park | `tb376fc-cam=7` | 2 suites (`test_camera_kernel`, `test_camera_ext`) | **Verified** |
| **Speakers & Microphones** | ADSP (`PAS 36`/`1`), AudioReach SPF/GPR, 4x AW88461 SmartPA, WCD939x (`swr2`) | `drivers/audio/` | Quad-speaker 4-channel IMU orientation matrix, ACF factory calibration, pure-integer DSP limiter & PLL, silent-default boot, hardware mute gate, dual-mic TX capture | `tb376fc-audio=1`, `tb376fc-mic=1`, `tb376fc-audio-delay-ms=8500` | 2 suites (`test_audio`, `test_mic_tx`) | **Verified** |
| **Wi-Fi 7** | Qualcomm WCN7750 (WPSS `PAS`, QMI/CE/HTC/WMI) | `drivers/connectivity/wifi/` | 2.4/5/6 GHz scan, WPA2/WPA3 association, Settings integration, progressive background scan pacer, S2Idle WoW/sleep defer | `tb376fc-wifi=2`, `tb376fc-wifi-settings=1`, `tb376fc-wifi-ps=3` | 6 suites (`test_wifi_{ps,ps_c11,apple80211,c11,core,connect}`) | **Verified** |
| **Bluetooth & BLE** | Qualcomm WCN7750 BT UART/QCA NVM/TLV | `drivers/connectivity/bt/` | HCI bridge, Skywalk transport, BT Settings, BLE HOGP HID, audio SCO/mSBC, active-pen BLE button/gesture snoop | `tb376fc-bt=1`, `tb376fc-bt-settings=1`, `tb376fc-bt-pen-snoop=1` | 5 suites (`test_bt_{audio_sco,hci_bridge,uart_nvm,prodid_gate,hid}`) | **Verified** |
| **USB Device, OTG Host & CDC-NCM** | Qualcomm DWC3 USB3/USB2 + QMP PHY | `drivers/connectivity/usb/` | USB device CDC-NCM networking, debug telemetry ring, VBUS role tracking, USB-OTG host HID + Mass Storage (`Tb376fcUsbMscBlockDevice`) | `tb376fc-usb-dbg=1`, `tb376fc-usb-ncm=1`, `tb376fc-usb-vbus-track=1`, `tb376fc-otg-host=2` | 4 suites (`test_usb_{vbus_c11,vbus,otg,net_dbg}`) | **Verified** |
| **Internal Storage & Swap** | Qualcomm UFS 4.0 host + verified block layer | `drivers/storage/` | QD=8 UFS 4.0 RO SystemOS/Cache + persistent RW Data volume, AHIT link power management, persistent NVRAM & COW, native VM swap compressor | `tb376fc-ufs-data=1`, `tb376fc-ufs-ahit=1`, `tb376fc-swap=1`, `-apfs_shared_datavolume` | 2 suites (`test_ufs_storage`, `test_nvram_cow_persist`) | **Verified** |
| **microSD Card** | Qualcomm SDHC controller (`lifs` retained kext) | `drivers/connectivity/sdcard/` | Hot-plug detect, SDHC/SDXC block I/O, Files.app mounting via `lifs`, S2Idle suspend/resume | `tb376fc-sdcard=2` | 1 suite (`test_sdcard`) | **Verified** |
| **Video Decode (VPU)** | Qualcomm Venus VPU30 (`vpu30_2v.mbn` PAS, SMMU) | `drivers/power/Tb376fcVpu*.cpp` | Hardware H.264/HEVC decode via `libTb376fcVpuVTBridge.dylib`, unclocked-access barrier, S2Idle power collapse | `tb376fc-vpu=2`, `tb376fc-vpu-idle=1` | 1 suite (`test_vpu`) | **Verified** |
| **Touch & Active Stylus** | Novatek NT36536 SPI TDDI + AP501U active pen | `drivers/input/touch/` | Multi-touch `IOHIDDevice`, 120 Hz ProMotion boost, active stylus tilt/pressure/hover/barrel buttons, LPWG tap-to-wake, smart-cover interlock | `tb376fc-touch=1`, `tb376fc-touch-lpwg=1`, `tb376fc-stylus=1` | 3 suites (`test_tap_wake`, `test_stylus`, `test_tddi_lpwg`) | **Verified** |
| **Physical Keys, Battery, RTC & Power** | PMK8550 SPMI (PON/keys, QBG battery, RTC), EPSS, PSCI | `drivers/input/keys/`, `drivers/power/`, `patches/xnu/0002` | Power/Volume `IOHIDDevice`, read-only smart battery telemetry (`IOBattery`), ripple-safe RTC, EPSS smooth frequency governor, PSCI deep idle + OSI memory timer | `tb376fc-epss=1`, `tb376fc-chg-ctrl=0`, `tb376fc-a1-tier=4`, `tb376fc-psci-idle=4` | 3 suites (`test_smart_battery`, `test_backlight`, `test_spmi_keys`) | **Verified** |
| **Sensors (IMU, ALS, Hall)** | Qualcomm Sensor Hub (QSH) + GPIO 135 Hall | `drivers/sensors/` | Accelerometer & gyroscope (1g gravity orientation + speaker matrix), ALS/color ambient light, Hall magnetic smart-cover sleep/wake (`QSH` on-change + GPIO) | *(enabled via platform bootstrap)* | 3 suites (`test_imu`, `test_als_color`, `test_sensors_peripherals`) | **Verified** |
| **Common IPC & SMMU** | SMEM/GLINK/SMP2P/QMI, TZ PAS, `apps_smmu`/`lpass_smmu`, late `OSMetaClass` | `drivers/common/` | Shared SoC IPC/SMMU page-table mapping & TLB-flush invalidation, fail-closed `sync` / rollback, verified-root envelope, standby coordination | *(shared platform core)* | 1 suite (`test_qcom_ipc_smmu`) | **Verified** |

## Verified Standalone Runtime Metrics

Measured on real TB376FC hardware booting a 100% standalone image built
exclusively from this repository (`tools/build_gpu_addon.py` + `tools/pack.py`):

- **Graphics & Compositor**:
  - 9,540+ GPU command submissions with **0 GPU faults**, **0 pool fallbacks**,
    and **0 unexpected process exits**.
  - Import cache-maintenance fast-path hit rate: **100.000%** (12,168 / 12,168
    checks, 0 transient `IOMemoryDescriptor` allocations).
  - 0 MapKit MSAA attachment refusals; 0 `cameracaptured` `VM status 53` errors.
  - Steady `backboardd` frame time **2.23–2.40 ms** at GPU OPP 5 (`688 MHz`);
    hardware-scanline 2-stage DPU latch timer cuts display `IOWorkLoop` timer
    wakeups by **~96%** (`2.56–2.93` ticks/flip vs `~65`/flip) with **0 late
    direct flips** across 5,055 flips at 120 Hz, plus verified 2560x1440@60 Hz
    external DP mirror portrait/landscape rotation (`0` flicker, `0` faults).
- **Camera**:
  - Rear 1920x1080 and front 1632x1224 live real-sensor capture (**354/354
    frames, 0 drops, 0 tears** with pre-faulted copy buffer), clean front/rear
    switching, and safe S2Idle sleep-park resume.
- **Power, Wi-Fi & Standby**:
  - Full standby tier 4 active across SmartBattery, VPU, SPMI Keys, EPSS,
    Audio, Mic, and UFS; GMU IFPC CX slumber (`64.9 s` total sleep residency),
    Dual-DSI ULPS, touch LPWG, Hall on-change wake with 0 spurious wakes, and
    Wi-Fi `90 s` unassociated wake TTL with **0 sleep-aborted scans**.
- **Image & Link Margins**:
  - Boot image: **110,071,808 B** (2x bit-exact SHA-256 deterministic),
    **13.05 MiB** (`13,682,176 B`) free space in the 48 MiB FAT32 ESP (`--mode prod`),
    **127.03 MiB** (`133,201,920 B`) trailing Android boot margin.
  - Kernel: **0** unresolved symbols, `__DATA = 0x1e0000` (`< 0x1e8000` limit),
    `__TEXT_EXEC = 0xb2c000` + `__KLD = 0x4000` (`0xb30000` total,
    **384 KiB** / `0x60000` headroom below `0xb90000` limit),
    prelink `1` missing / `11` stubbed (0 regressions).
- **Host Verification**:
  - `python3 -B tools/test.py`: **56/56 targets PASS** (47/47 ASan+UBSan suites,
    7/7 header syntax checks, 2/2 hygiene checks).
