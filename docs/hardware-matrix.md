# TB376FC Hardware Support Matrix

Target device: **Lenovo Xiaoxin Pad Pro 13 (TB376FC)** — Qualcomm **SM8735P**
SoC, 13.0-inch 3504x2190 Dual-DSI LCD (144 Hz panel, 120 Hz ProMotion), 12 GiB
LPDDR5X, UFS 4.0 storage, running **UniXNU** + iPadOS 27.0.1 (`24A446`, `arm64e`).

## Subsystem Support Matrix

| Subsystem | SoC / Hardware Block | Driver Path | Key Capabilities | Primary Boot-Args | Host ASan+UBSan Suites | Status |
|---|---|---|---|---|---|---|
| **GPU (KMD)** | Adreno 825 (Gen8.6.0), GMU CM3, TZ Zap (`PAS 13`), SMMU | `drivers/gpu/kmd/` | Full 3D acceleration, 120 Hz Metal DCVS + Launch-Turbo, GMU HFI/IFPC + Mode 2 CX slumber + 0 Hz S2Idle park, `NativeAdrenoPool` zero-init cross-PID grants, decoupled CPU/GPU thermal ladder (`< 85 C`), DPU scanout bridge | `tb376fc-gpu-ifpc=2`, `tb376fc-gpu-cam-pace=1` | 6 suites (`test_gpu_{ifpc,ptpool,pool,thermal_gov,coherence,guard}`) | **Verified** |
| **GPU (Userspace)** | Metal -> Metal2Vulkan -> Mesa Turnip (A8xx) | `drivers/gpu/metal/`, `patches/{adreno-metal,turnip,metal2vulkan}/` | `NativeAdrenoMetal` bundle, alias-VA import fast path, rotated IOSurface support, commit-time YCbCr queue/cache sync, YCbCr RenderTarget attachment (`0016`) & GPU-write seed sync, MSAA resolve guard, undeclared RenderTarget usage & dependency tracking, binary-archive miss filter, chunked `KERN_DENIED` host-copy fallback, Lock Screen & `PosterBoard` clock normalization, KMD memory-pressure BO-cache drain, GMEM/UBWC/scissor culling, `raw_blr=0`, 4K signed | *(loaded via NGPUADD2 + TrustCache)* | 21-suite addon test (`test_gpu_metal_addon`) | **Verified** |
| **Internal Display** | Qualcomm DPU 12.0.3, Dual-DSI NT36536 (3504x2190) | `drivers/display/dpu/` | 60/120 Hz adaptive ProMotion + stylus boost, hardware-scanline 2-stage latch timer, VBlank underrun guard, Dual-DSI ULPS sleep/wake, linear color (`UCSC_IGC+PCC+GC_HPM`), DPU LLCC, backlight soft-ramp | `vsync=120`, `fb-bgra=1`, `tb376fc-dfps=120`, `tb376fc-promotion=1`, `tb376fc-dpu-llcc=1` | 5 suites (`test_{dpu_pcc,disp_ulps,promotion,bl_wake_ramp,dpu_llcc}`) | **Verified** |
| **External Display & DP Audio** | QMP v420 Combo PHY, 4 nm DP PLL, DPU `INTF_0`, ADSP SPF `0x2005` | `drivers/display/dp/` | USB-C DP Alt-Mode (AUX/EDID CTA-861, HBR3..RBR link training, up to 3840x2160@60 external `dispext0` scanout, `Transport="DP"` + EDID `LegacyManufacturerID`, safe mode-switch/hotplug quiesce & 0 Hz S2Idle PM park; native iPadOS 27 Settings `Displays` card (`Screen Mirroring` vs `Extended Display`) unlocked via default `tb376fc-ui-identity=0x01` `/product` DT caps — note iPadOS 27 requires an attached hardware mouse/trackpad + keyboard to switch active scanout from mirror to extended), `sde_dp` Audio SDP + `IOAudio2Device` (`'thun'`) volume control | `tb376fc-dp=3`, `tb376fc-dp-pm=1`, `tb376fc-dp-audio=2`, `tb376fc-dp-aud-ladder=1` | 3 suites (`test_dp_ext`, `test_usb_dp`, `test_ui_identity_and_ext_disp`) | **Verified** |
| **Camera (Rear & Front)** | Spectra CAMSS (CSIPHY/CSI/IFE/CCI), dual sensors | `drivers/camera/{kernel,extension,h6isp-shim}/` | Live dual-sensor capture (rear 1080p, front 1632x1224), `Camera.app` + FaceTime + Code Scanner switching, Adreno 825 Metal GPU ISP for both `420v` & `420f`, JPEG photo + H.264 `.mov` recording, `UVCAssistant` CMIO extension + `H6ISP.mediacapture`, S2Idle sleep-park | `tb376fc-cam=7` | 3 targets (`test_camera_kernel`, `test_camera_ext`, `check_camera_metallib`) | **Verified** |
| **Speakers & Microphones** | ADSP (`PAS 36`/`1`), AudioReach SPF/GPR, 4x AW88461 SmartPA, WCD939x (`swr2`) | `drivers/audio/` | Quad-speaker 4-channel IMU orientation matrix, ACF factory calibration, pure-integer DSP limiter & PLL, silent-default boot, hardware mute gate, dual-mic TX capture | `tb376fc-audio=1`, `tb376fc-mic=1`, `tb376fc-audio-delay-ms=8500` | 2 suites (`test_audio`, `test_mic_tx`) | **Verified** |
| **Wi-Fi 7** | Qualcomm WCN7750 (WPSS `PAS`, QMI/CE/HTC/WMI) | `drivers/connectivity/wifi/` | 2.4/5/6 GHz scan, WPA2/WPA3 association, Settings integration, progressive background scan pacer, S2Idle WoW/sleep defer | `tb376fc-wifi=2`, `tb376fc-wifi-settings=1`, `tb376fc-wifi-ps=3` | 6 suites (`test_wifi_{ps,ps_c11,apple80211,c11,core,connect}`) | **Verified** |
| **Bluetooth & BLE** | Qualcomm WCN7750 BT UART/QCA NVM/TLV | `drivers/connectivity/bt/` | HCI bridge, Skywalk transport, BT Settings, BLE HOGP HID, audio SCO/mSBC, active-pen BLE button/gesture snoop | `tb376fc-bt=1`, `tb376fc-bt-settings=1`, `tb376fc-bt-pen-snoop=1` | 5 suites (`test_bt_{audio_sco,hci_bridge,uart_nvm,prodid_gate,hid}`) | **Verified** |
| **USB Device, OTG Host & CDC-NCM** | Qualcomm DWC3 USB3/USB2 + QMP PHY | `drivers/connectivity/usb/` | USB device CDC-NCM networking, debug telemetry ring, VBUS role tracking, USB-OTG host HID + Mass Storage (`Tb376fcUsbMscBlockDevice`) | `tb376fc-usb-dbg=1`, `tb376fc-usb-ncm=1`, `tb376fc-usb-vbus-track=1`, `tb376fc-otg-host=2` | 4 suites (`test_usb_{vbus_c11,vbus,otg,net_dbg}`) | **Verified** |
| **Internal Storage & Swap** | Qualcomm UFS 4.0 host + verified block layer | `drivers/storage/` | QD=8 UFS 4.0 RO SystemOS/Cache + persistent RW Data volume, AHIT link power management, persistent NVRAM & COW, native VM swap compressor | `tb376fc-ufs-data=1`, `tb376fc-ufs-ahit=1`, `tb376fc-swap=1`, `-apfs_shared_datavolume` | 2 suites (`test_ufs_storage`, `test_nvram_cow_persist`) | **Verified** |
| **microSD Card** | Qualcomm SDHC controller (`lifs` retained kext) | `drivers/connectivity/sdcard/` | Hot-plug detect, SDHC/SDXC block I/O, Files.app mounting via `lifs`, S2Idle suspend/resume | `tb376fc-sdcard=2` | 1 suite (`test_sdcard`) | **Verified** |
| **Video Decode (VPU)** | Qualcomm Iris 3.3 / Venus VPU30 (`vpu30_2v.mbn` PAS, SMMU CB12) | `drivers/power/Tb376fcVpu*.cpp`, `drivers/video/vt/` | Hardware H.264/HEVC/VP9/AV1 decode kernel driver (up to 4 concurrent sessions with per-session scratch, ≤2 MiB OOB input, read-only mapped output + `NativeSandboxGrant`, unclocked-access barrier, S2Idle power collapse) + Stage-2 userspace `Tb376fcVpuVT` VideoToolbox decoder bridge & `vpu_vt_probe` CLI | `tb376fc-vpu=2`, `tb376fc-vpu-idle=1` | 2 suites (`test_vpu`, `test_vpu_vt`) | **Verified** |
| **Touch & Active Stylus** | Novatek NT36536 SPI TDDI + AP501U active pen | `drivers/input/touch/` | True 10-finger multi-touch `IOHIDDevice` + per-contact stylus/palm-rejection concurrency, 120 Hz ProMotion boost, active stylus tilt/pressure/hover/barrel buttons, LPWG tap-to-wake, smart-cover interlock | `tb376fc-touch=1`, `tb376fc-touch-lpwg=1`, `tb376fc-stylus=1` | 4 suites (`test_multitouch`, `test_tap_wake`, `test_stylus`, `test_tddi_lpwg`) | **Verified** |
| **Physical Keys, Battery, RTC & Power** | PMK8550 SPMI (PON/keys, QBG battery, RTC), EPSS, PSCI | `drivers/input/keys/`, `drivers/power/`, `patches/xnu/0002` | Power/Volume `IOHIDDevice`, read-only smart battery telemetry (`IOBattery`), ripple-safe RTC, EPSS smooth frequency governor, PSCI deep idle + OSI memory timer + S2Idle user-idle timer slop | `tb376fc-epss=1`, `tb376fc-chg-ctrl=0`, `tb376fc-a1-tier=4`, `tb376fc-psci-idle=4` | 3 suites (`test_smart_battery`, `test_backlight`, `test_spmi_keys`) | **Verified** |
| **Sensors (IMU, ALS, Hall)** | Qualcomm Sensor Hub (QSH) + GPIO 135 Hall | `drivers/sensors/` | Accelerometer & gyroscope (1g gravity orientation + speaker matrix), ALS/color ambient light, Hall magnetic smart-cover sleep/wake (`QSH` on-change + GPIO) | *(enabled via platform bootstrap)* | 3 suites (`test_imu`, `test_als_color`, `test_sensors_peripherals`) | **Verified** |
| **Common IPC, SMMU & XNU Helpers** | SMEM/GLINK/SMP2P/QMI, TZ PAS, `apps_smmu`/`lpass_smmu`, late `OSMetaClass` | `drivers/common/`, `patches/xnu/` | Shared SoC IPC/SMMU bottom-up page-table mapping & quarantine TLB-sync, fail-closed `sync` / rollback, verified-root envelope, standby coordination, PSCI/swap/LaunchServices helpers | *(shared platform core)* | 4 suites (`test_qcom_ipc_smmu`, `test_warm_ls_stamp`, `test_psci_deep_idle`, `test_native_swap_guard`) | **Verified** |

## Verified Standalone Runtime Metrics

Measured on real TB376FC hardware booting a 100% standalone image built
exclusively from this repository (`tools/build_gpu_addon.py` + `tools/pack.py`):

- **Graphics & Compositor**:
  - 11,495+ GPU command submissions with **0 GPU faults**, **0 SMMU faults**,
    **0 pool fallbacks**, and **0 unexpected process exits**.
  - Import cache-maintenance fast-path hit rate: **100.000%** (0 transient
    `IOMemoryDescriptor` allocations); 0 MapKit MSAA attachment refusals;
    0 `cameracaptured` `VM status 53` or YCbCr RenderTarget refusals.
  - Steady `backboardd` frame time **2.26–2.43 ms** (`0.0% >8 ms` settled,
    `0.3% >8 ms` during Control Center blur, `3.3% >8 ms` Settings/Safari,
    `5.7% >8 ms` Home/Today) at 120 Hz with **0 late direct flips** across
    8,448 flips (`uf_cnt=(0,0)`), `7.7x` fewer `>8 ms` drops under combined
    Camera + Maps stress (`21.7% -> 2.8%`), `-27.8%` faster `Settings` cold
    launch via pre-AGX Launch-Turbo, verified 3840x2160@60 Hz external DP
    `dispext0` scanout (`0` flicker, `0` faults), and native iPadOS 27
    `Settings -> Display & Brightness -> Displays` (`Screen Mirroring` vs
    `Extended Display`) UI unlocked cleanly with 0 crashes (active extended
    output follows native iPadOS mouse/trackpad + keyboard requirement).
- **Cold Boot & LaunchServices**:
  - Unified `/Applications` root-volume `bindfs` (`va_name="Applications"`,
    native 64-bit `struct direntry` `VNODE_READDIR_EXTENDED`, `ATTR_DIR_MOUNTSTATUS`
    filter, `ATTR_VOL_UUID`-keyed guarded warm `.csstore`) cuts cold boot to
    `SpringBoard` by **-38.7 s** (`88.00 s -> 49.27 s` `sb_clk6b`,
    `81.87 s -> 43.09 s` `sb_metal`) with 100% Home Screen icons, widgets, and
    Dock preserved across warm boots (`0` crashes).
- **Camera**:
  - Rear `1920x1080` and front `1632x1224` live real-sensor capture with
    Adreno 825 Metal GPU ISP across both `420v` and `420f` full-range streams
    (`UVCAssistant` CPU `-58%`, `72% -> 28–31%`, `6–8 ms` ISP, `0` drops/tears),
    `Camera.app` exposed with JPEG photo and H.264 (`avc1`) `.mov` recording on
    both rear (`1920x1080@30`) and front (`1632x1224@30`) cameras, clean
    front/rear switching, and safe S2Idle sleep-park resume.
- **Input, Power, Wi-Fi & Standby**:
  - True 10-finger multi-touch HID reporting with per-contact stylus/palm
    rejection (`mt_selftest` PASS, 22/22 lossless 3504x2190 UI frames clean).
  - Full standby tier 4 active across PSCI `CPU_SUSPEND` (unclamped CPU timer
    deadlines + S2Idle `timer_set_user_idle_level(128)`), GMU IFPC CX slumber
    with **0 Hz** parked GPU DCVS/addonWatch/autoloop, DP PM, microSD, MicTx,
    idle BT, IMU, Sensors/HID2, Audio, Touch `DEEP_SLEEP`, and idle USB-OTG
    workers, `500 ms` tethered USB S2Idle poll, SmartBattery `5 s` plugged /
    `15 s` unplugged S2Idle backoff with instant USB-edge wake, Dual-DSI ULPS,
    touch LPWG, Hall on-change wake, Wi-Fi `60 s` quiet S2Idle heartbeat with
    suppressed sleep `M_SCAN_DONE` event-pipe chatter and `0` sleep-aborted
    scans, and Audio/Wi-Fi boot stagger (`-7.16 s` audio ready, `cs4k par=8`).
  - Settled 5-minute Lock-Screen S2Idle benchmark: `100.7/s` clean-window
    `pc/s` (`-10.1%` full-sleep), `16.5/s` `mt_irq/s` (`-10.3%`), `12.16/s`
    Cluster L3-off (`maxc=8`, `+8.2%`), and `-2.2 C` / `-2.4 C` cooler
    battery/SoC floor (`27.1 C / 32.2 C`).
- **Image & Link Margins**:
  - Boot image: **110,071,808 B** (2x bit-exact SHA-256 deterministic),
    **~13.0 MiB** free space in the 48 MiB FAT32 ESP (`--mode prod`),
    **127.03 MiB** (`133,201,920 B`) trailing Android boot margin.
  - Kernel: **0** unresolved symbols, `__DATA = 0x1e0000` (`< 0x1e8000` limit),
    `__TEXT_EXEC + __KLD <= 0xb90000` (with >300 KiB headroom),
    prelink `1` missing / `11` stubbed (0 regressions).
- **Host Verification**:
  - `python3 -B tools/test.py`: **66/66 targets PASS** (53/53 ASan+UBSan suites,
    8/8 header syntax checks, 2/2 hygiene checks, `test_pack_and_codesign`,
    `test_ext_disp_pack_guard`, and `check_camera_metallib`).
