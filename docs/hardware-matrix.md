# TB376FC Hardware Support Matrix

Target device: **Lenovo Xiaoxin Pad Pro 13 (TB376FC)** — Qualcomm **SM8735P**
SoC, 13.0-inch 3504x2190 Dual-DSI LCD (144 Hz panel, 120 Hz ProMotion), 12 GiB
LPDDR5X, UFS 4.0 storage, running **UniXNU** + iPadOS 27.0.1 (`24A446`, `arm64e`).

## Subsystem Support Matrix

| Subsystem | SoC / Hardware Block | Driver Path | Key Capabilities | Primary Boot-Args | Host ASan+UBSan Suites | Status |
|---|---|---|---|---|---|---|
| **GPU (KMD)** | Adreno 825 (Gen8.6.0), GMU CM3, TZ Zap (`PAS 13`), SMMU | `drivers/gpu/kmd/` | Full 3D acceleration, dependency-preserving SW priority scheduler (`Tb376fcAdreno825Scheduler`: strict FIFO/dep/surface ordering across timeout & 128-slot backpressure), batched `0x7104` userspace `PRF1` ingestion (incl. `METAL_CPU_DETAIL`, `RENDER_PASS_GPU_SPAN`, `METAL_CB_FENCE_BIND` & `SHADER_META`), continuous diag thermal watch + `EVT_THERMAL_SAMPLE` emission, LLCC scanout marker (`~98.2%` `0x7102` flush reduction), cool 120 Hz Metal DCVS + Launch-Turbo, daily `79 C` GPU thermal stair-step (`OPP 11 <= 69 C`, `OPP 10 <= 73 C`, `OPP 7..5` `74.5..77.5 C`, `OPP 3 >= 79 C`), utility-priority (`pri=20`) touch-deferred pool scrubber, GMU HFI/IFPC + Mode 2 CX slumber + 0 Hz S2Idle park, `NativeAdrenoPool` zero-init cross-PID grants, DPU scanout bridge | `tb376fc-gpu-ifpc=2`, `tb376fc-gpu-cam-pace=1` | 7 suites (`test_gpu_{ifpc,ptpool,pool,thermal_gov,coherence,guard,scheduler}`) | **Verified** |
| **GPU (Userspace)** | Metal -> Metal2Vulkan -> Mesa Turnip (A8xx) | `drivers/gpu/metal/`, `patches/{adreno-metal,turnip,metal2vulkan}/` | `NativeAdrenoMetal` (`0001..0020`: RB0-ordered sync policy, prod Mach-trap scrub, `128`-slot/`288 MiB` RS held-import hit fast path, deferred alias-VA FFI, `@package _commandBuffer` + 2-way Fibonacci `TbMetalOwnMemo`, compositor offscreen CB encode pipelining, burst `EncodeThread` drain, lock-free cleaned-seed fast-skip, encoder hot-path dedup, Rust dependency batching, async RenderServer encoding default, rotated IOSurface, commit-time YCbCr sync & RT attachment, MSAA resolve guard, undeclared RT & dependency tracking, binary-archive miss filter, chunked `KERN_DENIED` fallback, Lock Screen & `PosterBoard` clock normalization, zero-overhead prod / opt-in `0x7104` `PRF1` trace with `THREAD_EXTENDED_INFO` per-thread CPU + `CLOCK_UPTIME_RAW` wall/preemption split, TLS CB-ID propagation to Turnip, & opt-in `tb376fc-backdrop-opt` default `0`), Mesa Turnip (`0001..0008`: `tum=n` NoBin GMEM policy, A825 `AVOID_CCU` `992 KiB` Depth-CCU clamp + O(1) tiling reuse, `StoreDontCare`, `TILE6_3+UBWC 5.0`, fragment FP16 `sam.f16`/promoted `Fma` + vector fragment-output lowering, ABI-locked UCHE dirty tracking, A8xx WFI/CCU-clean elision, 64-entry autotune prior + steady-state `ZPASS_DONE` throttle, GMEM-NoBin clear-only tile fast path, single-reap monotonic FIFO fence pruning, mode-aware BO cache, per-CB `RENDER_PASS_STATS` + opt-in 19.2 MHz HW `RENDER_PASS_GPU_SPAN` via `CP_EVENT_WRITE7` + post-submit causal `EVT_METAL_CB_FENCE_BIND` & one-time IR3 `EVT_SHADER_META`), `raw_blr=0`, 4K signed | *(loaded via NGPUADD2 + TrustCache; `tum=n`)* | 5 suites (`test_gpu_metal_addon` [25 suites], `test_gpu_gmem_policy` [11 suites], `test_metal_perf_trace`, `test_backdrop_opt`, `test_turnip_cc_opt`) | **Verified** |
| **Internal Display** | Qualcomm DPU 12.0.3, Dual-DSI NT36536 (3504x2190) | `drivers/display/dpu/` | 60/120 Hz adaptive ProMotion with post-latch ramp step + lock-free finger-down touch/stylus boost wakeup, blur-safe per-surface pacing (`tb376fc-dpu-early=1` default), hardware-scanline 2-stage latch timer with XNU `>>3` timer-slop pre-compensation & `INTF1_FRAME_COUNT` rollover guard (`0.00%` `>= 80`-line overshoots), VBlank underrun guard, opt-in hardware QSEED4 (`rev 0x3004`) split-LM internal render scaling (`tb376fc-dpu-scale=0/1/2`: `0` native `3504x2190` default, `1` `2560x1600`, `2` `2880x1800`, 0 steady-state MMIO writes + ULPS wake recovery), Dual-DSI ULPS sleep/wake, linear color (`UCSC_IGC+PCC+GC_HPM`), DPU LLCC scanout notification, backlight soft-ramp | `vsync=120`, `fb-bgra=1`, `tb376fc-dfps=120`, `tb376fc-promotion=1`, `tb376fc-dpu-llcc=1` *(opt: `tb376fc-dpu-scale=0/1/2`)* | 7 suites (`test_{dpu_pacing,dpu_pcc,disp_ulps,promotion,bl_wake_ramp,dpu_llcc,dpu_scaler}`) | **Verified** |
| **External Display & DP Audio** | QMP v420 Combo PHY, 4 nm DP PLL, DPU `INTF_0`, ADSP SPF `0x2005` | `drivers/display/dp/` | USB-C DP Alt-Mode (AUX/EDID CTA-861 + DisplayID parsing, HBR3..RBR link training, dual-LM clock scaling, external DP LLCC scanout parity under `tb376fc-dpu-llcc=1`, deduplicated hot-unplug disconnect signaling, up to 3840x2160@60 live-verified external `dispext0` scanout + offline-verified gated high-refresh override `tb376fc-dp-max-hz` defaulting to 60 Hz until live-verified, `Transport="DP"` + EDID `LegacyManufacturerID`, safe mode-switch/hotplug quiesce & 0 Hz S2Idle PM park; native iPadOS 27 Settings `Displays` card unlocked via default `tb376fc-ui-identity=0x01` `/product` DT caps — note iPadOS 27 requires an attached hardware mouse/trackpad + keyboard to switch active scanout from mirror to extended), `sde_dp` Audio SDP + `IOAudio2Device` (`'thun'`) volume control | `tb376fc-dp=3`, `tb376fc-dp-pm=1`, `tb376fc-dp-audio=2`, `tb376fc-dp-aud-ladder=1` *(opt: `tb376fc-dp-max-hz`)* | 3 suites (`test_dp_ext`, `test_usb_dp`, `test_ui_identity_and_ext_disp`) | **Verified** *(high-Hz offline)* |
| **Camera (Rear & Front)** | Spectra CAMSS (CSIPHY/CSI/IFE/CCI), OV13B10 + GT9772 VCM & front sensor | `drivers/camera/{kernel,extension,h6isp-shim}/` | Live dual-sensor capture (rear **4K `3840x2160`** + 1080p, front `1632x1224`), GT9772 VCM continuous autofocus (CAF), **12x faster** Adreno 825 Metal GPU ISP demosaic for both `420v` & `420f` (0-LSB parity + BT.709 color metadata + safe DMA snapshot), OOM-safe live format-switch pool rollback, `Camera.app` + FaceTime + Code Scanner switching, JPEG photo + H.264 `.mov` recording, `UVCAssistant` CMIO extension + `H6ISP.mediacapture`, clean `0 mW` S2Idle sleep-park (`kIOReturnAborted`) | `tb376fc-cam=7` | 3 targets (`test_camera_kernel` [11 suites], `test_camera_ext` [28 suites], `check_camera_metallib`) | **Verified** |
| **Speakers & Microphones** | ADSP (`PAS 36`/`1`), AudioReach SPF/GPR, 4x AW88461 SmartPA, WCD939x (`swr2`) | `drivers/audio/` | Quad-speaker 4-channel IMU orientation matrix, ACF factory calibration, pure-integer DSP limiter & PLL, silent-default boot, hardware mute gate, partial Phase-1 AW88461 `PWDN` rollback, idle safety-net SPF quiesce, dual-mic TX capture with dedicated Audio RPMh stream hold | `tb376fc-audio=1`, `tb376fc-mic=1`, `tb376fc-audio-delay-ms=8500` | 2 suites (`test_audio` [19 suites], `test_mic_tx` [9 suites]) | **Verified** |
| **Wi-Fi 7** | Qualcomm WCN7750 (WPSS `PAS`, QMI/CE/HTC/WMI) | `drivers/connectivity/wifi/` | 2.4/5/6 GHz scan, WPA2/WPA3 association, Settings integration, progressive background scan pacer, unassociated periodic BG RF rescan `180 s` TTL + `5 s` active-touch deferral (interactive scans immediate), S2Idle WoW/sleep defer | `tb376fc-wifi=2`, `tb376fc-wifi-settings=1`, `tb376fc-wifi-ps=3` | 6 suites (`test_wifi_{ps,ps_c11,apple80211,c11,core,connect}`) | **Verified** |
| **Bluetooth & BLE** | Qualcomm WCN7750 BT UART/QCA NVM/TLV | `drivers/connectivity/bt/` | HCI bridge, Skywalk transport, BT Settings, hardened BLE HOGP HID, SMP/ACL & audio SCO/mSBC, active-pen BLE button/gesture snoop | `tb376fc-bt=1`, `tb376fc-bt-settings=1`, `tb376fc-bt-pen-snoop=1` | 5 suites (`test_bt_{audio_sco,hci_bridge,uart_nvm,prodid_gate,hid}`) | **Verified** |
| **USB Device, OTG Host & CDC-NCM** | Qualcomm DWC3 USB3/USB2 + QMP PHY | `drivers/connectivity/usb/` | USB device CDC-NCM networking, debug telemetry ring + `0x8E`/`0x8F` `PRF1` PerfTrace pull, VBUS role tracking, hardened USB-C dock xHCI/UCSI/DP transitions, USB-OTG host HID + Mass Storage (`Tb376fcUsbMscBlockDevice`) | `tb376fc-usb-dbg=1`, `tb376fc-usb-ncm=1`, `tb376fc-usb-vbus-track=1`, `tb376fc-otg-host=2` | 4 suites (`test_usb_{vbus_c11,vbus,otg,net_dbg}`) | **Verified** |
| **Internal Storage & Swap** | Qualcomm UFS 4.0 host + verified block layer | `drivers/storage/` | QD=8 UFS 4.0 RO SystemOS/Cache + persistent RW Data volume, AHIT link power management, persistent NVRAM & COW, native VM swap compressor | `tb376fc-ufs-data=1`, `tb376fc-ufs-ahit=1`, `tb376fc-swap=1`, `-apfs_shared_datavolume` | 2 suites (`test_ufs_storage`, `test_nvram_cow_persist`) | **Verified** |
| **microSD Card** | Qualcomm SDHC controller (`lifs` retained kext) | `drivers/connectivity/sdcard/` | Hot-plug detect, SDHC/SDXC block I/O, Files.app mounting via `lifs`, S2Idle suspend/resume | `tb376fc-sdcard=2` | 1 suite (`test_sdcard`) | **Verified** |
| **Video Decode (VPU)** | Qualcomm Iris 3.3 / Venus VPU30 (`vpu30_2v.mbn` PAS, SMMU CB12) | `drivers/power/Tb376fcVpu*.cpp`, `drivers/video/vt/` | Live-verified `576 MHz` (`VIDEO_CC_PLL0` Lucid Evo) hardware H.264/HEVC/VP9/AV1 decode kernel driver (dynamic Iris 3.3 scratch sizing, `HFI_PROP_DECODE_ORDER_OUTPUT`, `HFI_PROP_CROP_OFFSETS` `1920x1080` display crop, 20-slot multi-frame DPB reuse, 1 MiB CB12 SMMU PT pool, non-contiguous SG DMA, clocked `MVS0` collapse hygiene, 0 SMMU faults) + live-verified `H8.videodecoder` `VideoToolbox` HW plug-in (1-for-1 decode-order emission, ABR/reconfigure session reset, synchronous `pluginInvalidate` close, `direct`/`vt`/`multi`/`1080p`/`hevc` PASS, `leak=0`) | `tb376fc-vpu=2`, `tb376fc-vpu-idle=1` | 3 targets (`test_vpu` [16 suites], `test_vpu_vt` [16 suites], `test_vpu_vt_pack`) | **Verified** |
| **Touch & Active Stylus** | Novatek NT36536 SPI TDDI + AP501U active pen | `drivers/input/touch/` | True 10-finger multi-touch `IOHIDDevice` + per-contact stylus/palm-rejection concurrency, lock-free finger-down `60 -> 120 Hz` ProMotion wakeup + touch-to-EPSS/GPU fast-path boost, 120.00 Hz (`8333 us`) `clock_delay_until` benchmark gesture suite, active stylus tilt/pressure/hover/barrel buttons, LPWG tap-to-wake, smart-cover interlock | `tb376fc-touch=1`, `tb376fc-touch-lpwg=1`, `tb376fc-stylus=1` | 4 suites (`test_multitouch`, `test_tap_wake`, `test_stylus`, `test_tddi_lpwg`) | **Verified** |
| **Physical Keys, Battery, RTC & Power** | PMK8550 SPMI (PON/keys, QBG battery, RTC), EPSS, PSCI | `drivers/input/keys/`, `drivers/power/`, `patches/xnu/0002` | Power/Volume `IOHIDDevice`, read-only smart battery telemetry (`IOBattery`, coalesced `updateStatus()` `30 s` awake / `60 s` S2Idle heartbeat), ripple-safe RTC, calibrated cool asymmetric EPSS governor (`1824/1478 MHz` eff, `1401/1228 MHz` cap, `2323 MHz` cold turbo) + warm-band `0x83` Eff-core avoidance (`93.2%` Big residency) + CPU-busy floor + touch fast-path ramp, PSCI deep idle + OSI memory timer + S2Idle user-idle timer slop | `tb376fc-epss=1`, `tb376fc-chg-ctrl=0`, `tb376fc-a1-tier=4`, `tb376fc-psci-idle=4` | 4 suites (`test_smart_battery` [14 suites], `test_backlight`, `test_epss_smooth`, `test_spmi_keys`) | **Verified** |
| **Sensors (IMU, ALS, Hall)** | Qualcomm Sensor Hub (QSH) + GPIO 135 Hall | `drivers/sensors/` | Accelerometer & gyroscope (1g gravity orientation + speaker matrix, diagnostic `setProperty()` throttled `20 Hz -> 1 Hz`, QSH-live GPIO136 throttled `50 Hz -> 1 Hz`), ALS/color ambient light, Hall magnetic smart-cover sleep/wake (`QSH` on-change + GPIO) | *(enabled via platform bootstrap)* | 3 suites (`test_imu` [13 suites], `test_als_color`, `test_sensors_peripherals` [12 suites]) | **Verified** |
| **Common IPC, SMMU, PerfTrace & XNU Helpers** | SMEM/GLINK/SMP2P/QMI, TZ PAS, `apps_smmu`/`lpass_smmu`, late `OSMetaClass` | `drivers/common/`, `patches/xnu/`, `tools/perf/` | Shared SoC IPC/SMMU bottom-up page-table mapping & quarantine TLB-sync, fail-closed `sync`/rollback, verified-root envelope, standby coordination, lazy 8 MiB (`262,144`-slot) binary `PRF1` PerfTrace ring (opt-in diagnostic only, 0 B / forbidden in `--mode prod`), post-submit causal CB/fence validation (`EVT_METAL_CB_FENCE_BIND`), `THREAD_EXTENDED_INFO` vs wall/preemption CPU split, async critical-path aggregation (`max(enc, caller)`), IR3 shader-meta join (`EVT_SHADER_META`), fair stall attribution & strict `DPU_LATCH` A/B gate (`test_perf_tools`), unchanged-file warm LaunchServices preservation (`wr=0 -> ngpu_mm=0`), PSCI/swap helpers | *(shared platform core; diag: `tb376fc-perf-trace=1`)* | 8 targets (`test_perf_trace`, `test_analyze_perf_trace`, `test_perf_tools`, `test_qcom_ipc_smmu`, `test_warm_ls_stamp`, `test_ui_identity_and_ext_disp`, `test_psci_deep_idle`, `test_native_swap_guard`) | **Verified** |

## Verified Standalone Runtime Metrics

Measured on real TB376FC hardware booting a 100% standalone image built
exclusively from this repository (`tools/build_gpu_addon.py` + `tools/pack.py`):

- **120 Hz Smoothness, Causal GPU/CPU Telemetry, IR3 Shader Profiling & Temperature-Matched QSEED4 A/B**:
  - **Causal Telemetry & True Per-Thread CPU Verification** (across all 18 live `PRF1` runs, identical kernel + GPU addon, `79 C` daily thermal ladder, `tb376fc-backdrop-opt=0`, `frame_source=DPU_LATCH`, `wrapped=False`):
    - Post-submit Turnip `EVT_METAL_CB_FENCE_BIND` (`20`) achieves **`109,856/109,856` (`100.0000%`)** causal `rb_write_ts >= cb_created_ts - 0.05 ms` across all 18 live runs (**`0`** violations at both `-1.0 ms` and `-10 us`).
    - Kernel-accounted per-thread CPU timing (`thread_info(THREAD_EXTENDED_INFO)` on `100%` of `backboardd` CBs with Seatbelt-safe wall-clock fallback on tightly sandboxed extensions) paired with `CLOCK_UPTIME_RAW` wall active & preemption/wait (`callerWall - callerCpu`) and async critical-path aggregation (`max(enc, caller)`) separates true compositor CPU work from scheduler preemption:
      - Native `3504x2190` compositor P95 (3-run median): `EncodeThread CPU 7.25 ms`, `Caller CPU 11.61 ms`, `Async Critical CPU 11.61 ms`, `Caller Preempt/Wait 2.18 ms`, `Queue Wait 0.82 ms`, `Commit Wall 1.11 ms`, `CB Lifetime 14.29 ms` (`WUS P95 <= 0.72 ms`).
      - QSEED4 `2880x1800` compositor P95 (3-run median): `EncodeThread CPU 5.51 ms`, `Caller CPU 8.72 ms`, `Async Critical CPU 8.72 ms`, `Caller Preempt/Wait 1.44 ms`, `Queue Wait 0.65 ms`, `Commit Wall 0.83 ms`, `CB Lifetime 10.94 ms`.
  - **Strict Temperature-Matched `NATIVE_3504` vs `SCALE_2880` Controlled A/B** (both suites cold-matched at `32.7 C` / `77%` battery pre-boot, tracking within `+-0.2 C` across all 3 runs, `3/3 VALID` each, `100.00%` causal OK, `~800` `EVT_THERMAL_SAMPLE` records/run):
    - **Native `3504x2190` (`tb376fc-dpu-scale=0`, production default)**:
      Overall Raw **`49.47 FPS`** (`P50 16.63 ms`, `P99 91.66 ms`, `>16.67 ms` `42.12%`) / AG **`59.99 FPS`** (`AG P99 83.31 ms`).
      Scale-invariant scenarios (AG FPS / AG P99 / GPU Total P95 / M2V True CPU P95):
      `HOME_SWIPE` **`97.03 FPS`** (`66.34 ms`, `GPU 10.96 ms`, `M2V 7.27 ms`),
      `MULTITASK_SWITCH` **`56.96 FPS`** (`62.01 ms`, Raw P99 `77.66 ms`, `GPU 19.05 ms`, `M2V 11.61 ms`),
      `CONTROL_CENTER` **`42.02 FPS`** (`58.35 ms`, `GPU 22.07 ms`, `M2V 14.28 ms`, `Preempt 2.54 ms`),
      `TODAY_VIEW` **`41.87 FPS`** (`108.31 ms`, `GPU 5.96 ms`, `M2V 8.02 ms`).
      `VERTICAL_SCROLL` (Settings): **`46.28 FPS`** (`83.31 ms`, `GPU 13.39 ms`, `M2V 11.35 ms`).
      Thermal median: `CPU 71.8 C (max 84.0 C)`, `GPU 71.8 C (max 80.4 C)`, `68.9%` thermal-capped samples, `avg GPU OPP 7.77`, `GPU_EXEC_BOUND` #1 stall cause (`32.6%`).
    - **Opt-In QSEED4 `2880x1800` (`tb376fc-dpu-scale=2`, `-32.4%` px)**:
      Overall Raw **`61.95 FPS`** (`+25.2%`, `P50 8.38 ms`, `P99 83.35 ms` [`-9.1%`], `>16.67 ms` `29.56%` [`-29.8%`]) / AG **`74.50 FPS`** (`+24.2%`, `AG P99 62.06 ms` [`-25.5%`]); GPU P99 **`-51.3%`** (`17.19 -> 8.37 ms`), KMD Queue P99 **`-59.4%`**, M2V True CPU P99 **`-24.8%`**.
      Scale-invariant scenarios (strictly apples-to-apples):
      `HOME_SWIPE` **`101.02 FPS`** (`49.99 ms`, `GPU 5.96 ms` [`-45.6%`], `M2V 5.57 ms`),
      `MULTITASK_SWITCH` **`62.70 FPS`** (`65.18 ms`, Raw P99 `58.33 ms` [`-24.9%`], `GPU 7.90 ms` [`-58.5%`], `M2V 8.57 ms`),
      `TODAY_VIEW` **`53.85 FPS`** (`+28.6%`, `91.58 ms`, `GPU 2.28 ms` [`-61.7%`], `M2V 7.11 ms`),
      `CONTROL_CENTER` **`44.80 FPS`** (`41.68 ms` [`-28.6%`], `GPU 7.13 ms` [`-67.7%`], `M2V 11.39 ms`, `Preempt 2.29 ms`; note `compare_ab_runs` flags one single `+0.21 pp` `>100 ms` freeze frame from the initial bezel edge-gesture recognition delay).
      Thermal median: `CPU 69.1 C (max 82.8 C)`, `GPU 68.8 C (max 77.2 C)`, `43.8%` thermal-capped samples (`-25.1 pp`), `avg GPU OPP 8.84`, `GPU_EXEC_BOUND` cut from `32.6%` to **`4.8%`** (shifting the remaining ceiling to true CPU `M2V_ENCODE_CPU` `35.0%` + `CPU_ENCODE_OR_APP_BOUND` `31.7%`).
      *Benchmark caveat*: `VERTICAL_SCROLL` (`82.32 FPS`, `P99 25.10 ms`) is confounded across resolutions because fixed-point iPadOS Dock icons occupy a wider horizontal fraction at `1440 pt` (`2880/2`) than `1752 pt` (`3504/2`), causing `3504`-calibrated `Dock[0]` (`x=34.4%`) to open Safari (`Dock[1]`) on `2880` instead of Settings (`Dock[0]` at `~28.0%`).
  - **IR3 Hardware Shader Dissection (`EVT_SHADER_META`, `81` unique pipelines, `20,573` 19.2 MHz HW spans / `14,050.8 ms` on native `3504x2190`) & Control Center Stall Root Cause**:
    - Native top GPU pass `sig=0xaec` (`33.6%` of measured native pass GPU time, `4,718/14,050 ms`, `1.63–2.43 ms`/pass, `33` GMEM tiles, `3504x2190 BGRA8_UNORM`) is **not ALU/register/spill bound**: IR3 metadata shows `44` instrs, `1` cat5 tex, `5/0` reg/hreg, `16` waves (max occupancy), `0` spill, `ss/sy=6/38`, `BLEND,LOAD,STORE,UBWC` — purely pixel-fill & memory-bandwidth bound (same class as `sig=0xbf0`: `89` instrs, `2` tex, `11/0` reg, `16` waves, `0` spill; `sig=0xc83`: `93` instrs, `2` tex, `11/0` reg, `16` waves, `0` spill).
    - Heavy SYSMEM UI/blur passes are texture-fetch & instruction heavy with `0` spills: `sig=0xb2d` (`659` instrs, `5` tex, `12/0` reg, `16` waves, `ss/sy=96/31`), `sig=0xd7c` (`1,444` instrs, `12` tex, `12/0` reg, `16` waves, `ss/sy=338/1599`), and `sig=0xbd7` (`3,469` instrs, `39` tex, `16/0` reg, `12` waves, `ss/sy=529/2473`).
    - Control Center hitch dissection: cold Run-1 `508–625 ms` stalls consist of `~454–616 ms` lazy `SpringBoard` module instantiation (`0` Metal CBs / `0` KMD submits) plus `41–309 ms` synchronous on-CPU Metal pipeline compilation (`backboardd` true CPU `85–88%`, preemption `9–12%`); warm-run single `191–225 ms` gaps occur with `0` Metal CBs / `0` KMD submits at top-right bezel drag start (`UIScreenEdgePanGestureRecognizer` `Possible -> Began`), after which active Control Center drag settles to `<= 41.7 ms` max gap at `2880x1800`.
  - **Sustained ~15-Minute `79 C` Thermal Soaks (`10/10` consecutive suites each, `dropped=0`, `wrapped=False`, 0 GPU hangs, 0 SMMU faults, 0 panics)**:
    - **Opt-In QSEED4 `2880x1800` 15-min soak (`884.4 s` trace, `51,646` frames / `34,010` AG, `8,020` continuous `EVT_THERMAL_SAMPLE`, `65,249/65,249` `100.00%` causal OK)**:
      Thermals stayed strictly below the `79 C` OPP3 cliff — `GPU avg 69.8 C (max 77.6 C)`, `CPU avg 70.6 C (max 80.0 C)`, `Peak max 82.8 C`, battery `35.3 -> 38.5 C`, `avg GPU OPP 8.21` (`63.2%` cap; Runs 4–10 `65.8%`, `OPP 8.11`).
      All-10 median: Raw **`59.32 FPS`** / AG **`72.03 FPS`** (`AG P99 66.64 ms`). Runs 4–10 steady-state median: Raw **`58.86 FPS`** / AG **`71.66 FPS`** (`AG P99 66.64 ms`; `HOME_SWIPE 98.94`, `MULTITASK_SWITCH 61.77`, `TODAY_VIEW 53.07`, `CONTROL_CENTER 42.63 / P99 41.82 ms / GPU P95 7.23 ms`; `VERTICAL_SCROLL 77.07` [Safari-confounded as noted above]).
    - **Native `3504x2190` 15-min soak (`885.9 s` trace, `48,196` frames / `30,485` AG)**:
      Thermals stabilized at `CPU avg 71.7 C (max 80.0 C)`, `GPU avg 69.8 C (max 78.0 C)`, `Peak max 83.0 C`, battery `34.3 -> 38.5 C`, steady-state GPU OPP `6.53–6.87`. All-10 median: Raw **`56.12 FPS`** / AG **`66.91 FPS`** (`AG P99 74.93 ms`); Runs 4–10 steady-state median: `HOME_SWIPE 84.67`, `MULTITASK_SWITCH 78.29`, `VERTICAL_SCROLL 47.22`, `TODAY_VIEW 46.72`, `CONTROL_CENTER 41.77`.
  - **Structural Wins**: `backboardd` A720-Big core residency **`86.6–92.0%`**, `0x7102` CPU cache-flush traffic cut **`-98.2%`** (`289.4 GiB -> 5.2 GiB` / 3 runs, `8,694 -> 318 ms`), ProMotion first-touch `60 -> 120 Hz` ramp instantaneous (`rsn=1 sk=0 uf=(0,0)`), DPU `>= 80`-line latch overshoots cut from `17.5%` to **`0.048%`**, and synthetic touch pacing locked to **`119.89 Hz`** (`8.33 ms` P50, `resync=0`).
  - **Lossless Visual Correctness**:
    - **Native `3504x2190` (production default)**: **`13/13`** lossless `FBCAP001` frames (`mismatch=0`, `blk16=0`, `blk=0`, `hrow=0`, full-res PNG inspection clean across Lock Screen, Home, Today View, Liquid Glass Control Center, and S2Idle sleep/wake backlight restore).
    - **Opt-In QSEED4 `2880x1800` (`tb376fc-dpu-scale=2`)**: **`24/24`** lossless `FBCAP001` frames (`24/24` FNV-1a checksum PASS, `23/23` post-boot direct-scanout IOSurfaces at exact `2880x1800` across Lock Screen, Home, Safari, Files, Multitask, and Liquid Glass Control Center, interior split-line `x=1439|1440` ratio `1.00–1.05`, clean ULPS sleep/wake restore `[tb376fc-disp-pwr] wake (0->1) stg=32 dcs=0 ulps=0 rpmh=3 hz=120 rc=0` across 6 wake cycles; note `FBCAP001` captures the pre-DPU `2880x1800` render surface — final post-QSEED4 physical panel sharpness/phase remains subject to physical display inspection, and production default stays native `tb376fc-dpu-scale=0`).
    - **Android `_b` Safety**: **`5/5`** pre/post SHA-256 identical (`boot_b`, `init_boot_b`, `vendor_boot_b`, `dtbo_b`, `vbmeta_b`).
  - External display: verified `3840x2160@60 Hz` `dispext0` scanout (`0`
    flicker, `0` faults) with native iPadOS 27 `Displays` UI unlocked;
    DisplayID parsing, dual-LM clock scaling, external DP LLCC scanout parity,
    deduplicated hot-unplug, and gated `tb376fc-dp-max-hz` (default `60 Hz`
    until live-verified) verified offline in host suites.
- **Video Decode (Iris 3.3 VPU + VideoToolbox)**:
  - Live-verified `576 MHz` (`VIDEO_CC_PLL0` Lucid Evo, `pll=(e0000005,7,101)`
    across all 6 sessions & 6 idle collapses, **0 SMMU faults**) hardware decode
    via `H8.videodecoder` & `vpu_vt_probe`: **`direct` PASS**, **`vt` PASS**,
    **`multi` 10-frame IDR+9P PASS** (`10/10`, `total=64.43 ms`, `avg=6.44 ms`
    [`~155 FPS`], `max=10.28 ms`, `y=[40..220]`, `leak=0`), **`1080p` Main
    CABAC** (`1920x1080` exact `HFI_PROP_CROP_OFFSETS` display crop,
    `y=(148,148,148) uv=(96,176)`, `23.45 ms`, `idle_collapse n=5`), and
    **`hevc` 8-bit Main PASS** (`128x128 y=(142,142) uv=(180,76)`, `9.81 ms`,
    `leak=0`).
- **Cold Boot & LaunchServices**:
  - Unified `/Applications` root-volume `bindfs` (`va_name="Applications"`,
    native 64-bit `struct direntry` `VNODE_READDIR_EXTENDED`, `ATTR_DIR_MOUNTSTATUS`
    filter, `ATTR_VOL_UUID`-keyed guarded warm `.csstore`, plus unchanged-addon
    `wr=0 -> ngpu_mm=0` preservation) cuts cold boot to `SpringBoard` by
    **-38.7 s** (`88.00 s -> 49.27 s` `sb_clk6b`, `81.87 s -> 43.09 s`
    `sb_metal`) with 100% Home Screen icons, widgets, and Dock preserved across
    warm boots (`0` crashes).
- **Camera**:
  - Live-verified rear OV13B10 **4K (`3840x2160`)** + 1080p and front
    `1632x1224` real-sensor capture with **12x faster** Adreno 825 Metal GPU ISP
    demosaic across both `420v` and `420f` full-range streams (0-LSB parity,
    BT.709 color metadata), GT9772 VCM continuous autofocus (CAF), `rear-4k`
    **`20/20`** + `rear-4k --420f` **`12/12`** PASS, `Camera.app` JPEG photo and
    H.264 (`avc1`) `.mov` recording, clean front/rear switching, and clean
    `0 mW` S2Idle sleep abort/resume.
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
  - `python3 -B tools/test.py`: **83/83 targets PASS** (62/62 driver ASan+UBSan
    suites, 11/11 strict C11/C++17 header syntax checks, and 10/10 hygiene,
    pack/codesign/guard, camera metallib, VPU VideoToolbox pack, and
    `analyze_perf_trace` / `usb_perf_client` / `compare_ab_runs` /
    `test_perf_tools` checks).
