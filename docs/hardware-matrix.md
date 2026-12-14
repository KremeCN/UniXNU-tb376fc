# TB376FC Hardware Support Matrix

Target device: **Lenovo Xiaoxin Pad Pro 13 (TB376FC)** — Qualcomm **SM8735P**
SoC, 13.0-inch 3504x2190 Dual-DSI LCD (144 Hz panel, 120 Hz ProMotion), 12 GiB
LPDDR5X, UFS 4.0 storage, running **UniXNU** + iPadOS 27.0.1 (`24A446`, `arm64e`).

## Subsystem Support Matrix

| Subsystem | SoC / Hardware Block | Driver Path | Key Capabilities | Primary Boot-Args | Host ASan+UBSan Suites | Status |
|---|---|---|---|---|---|---|
| **GPU (KMD)** | Adreno 825 (Gen8.6.0), GMU CM3, TZ Zap (`PAS 13`), SMMU | `drivers/gpu/kmd/` | Full 3D acceleration, dependency-preserving SW priority scheduler (`Tb376fcAdreno825Scheduler`: strict FIFO/dep/surface ordering across timeout & 128-slot backpressure), batched `0x7104` userspace `PRF1` ingestion (incl. `METAL_CPU_DETAIL` & `RENDER_PASS_GPU_SPAN`), continuous diag thermal watch + `EVT_THERMAL_SAMPLE` emission, LLCC scanout marker (`~98.2%` `0x7102` flush reduction), cool 120 Hz Metal DCVS + Launch-Turbo, daily `79 C` GPU thermal stair-step (`OPP 11 <= 69 C`, `OPP 10 <= 73 C`, `OPP 7..5` `74.5..77.5 C`, `OPP 3 >= 79 C`), utility-priority (`pri=20`) touch-deferred pool scrubber, GMU HFI/IFPC + Mode 2 CX slumber + 0 Hz S2Idle park, `NativeAdrenoPool` zero-init cross-PID grants, DPU scanout bridge | `tb376fc-gpu-ifpc=2`, `tb376fc-gpu-cam-pace=1` | 7 suites (`test_gpu_{ifpc,ptpool,pool,thermal_gov,coherence,guard,scheduler}`) | **Verified** |
| **GPU (Userspace)** | Metal -> Metal2Vulkan -> Mesa Turnip (A8xx) | `drivers/gpu/metal/`, `patches/{adreno-metal,turnip,metal2vulkan}/` | `NativeAdrenoMetal` (`0001..0020`: RB0-ordered sync policy, prod Mach-trap scrub, `128`-slot/`288 MiB` RS held-import hit fast path, deferred alias-VA FFI, `@package _commandBuffer` + 2-way Fibonacci `TbMetalOwnMemo`, compositor offscreen CB encode pipelining, burst `EncodeThread` drain, lock-free cleaned-seed fast-skip, encoder hot-path dedup, Rust dependency batching, async RenderServer encoding default, rotated IOSurface, commit-time YCbCr sync & RT attachment, MSAA resolve guard, undeclared RT & dependency tracking, binary-archive miss filter, chunked `KERN_DENIED` fallback, Lock Screen & `PosterBoard` clock normalization, zero-overhead prod / opt-in `0x7104` split `PRF1` trace with `kmdFenceId` binding & opt-in `tb376fc-backdrop-opt` default `0`), Mesa Turnip (`0001..0008`: `tum=n` NoBin GMEM policy, A825 `AVOID_CCU` `992 KiB` Depth-CCU clamp + O(1) tiling reuse, `StoreDontCare`, `TILE6_3+UBWC 5.0`, fragment FP16 `sam.f16`/promoted `Fma` + vector fragment-output lowering, ABI-locked UCHE dirty tracking, A8xx WFI/CCU-clean elision, 64-entry autotune prior + steady-state `ZPASS_DONE` throttle, GMEM-NoBin clear-only tile fast path, single-reap monotonic FIFO fence pruning, mode-aware BO cache, per-CB `RENDER_PASS_STATS` + opt-in 19.2 MHz HW `RENDER_PASS_GPU_SPAN` via `CP_EVENT_WRITE7`), `raw_blr=0`, 4K signed | *(loaded via NGPUADD2 + TrustCache; `tum=n`)* | 5 suites (`test_gpu_metal_addon` [25 suites], `test_gpu_gmem_policy` [11 suites], `test_metal_perf_trace`, `test_backdrop_opt`, `test_turnip_cc_opt`) | **Verified** |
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
| **Common IPC, SMMU, PerfTrace & XNU Helpers** | SMEM/GLINK/SMP2P/QMI, TZ PAS, `apps_smmu`/`lpass_smmu`, late `OSMetaClass` | `drivers/common/`, `patches/xnu/`, `tools/perf/` | Shared SoC IPC/SMMU bottom-up page-table mapping & quarantine TLB-sync, fail-closed `sync`/rollback, verified-root envelope, standby coordination, lazy 8 MiB (`262,144`-slot) binary `PRF1` PerfTrace ring (opt-in diagnostic only, 0 B / forbidden in `--mode prod`), exact CB/fence correlation + fair stall attribution + strict `DPU_LATCH` A/B gate (`test_perf_tools`), unchanged-file warm LaunchServices preservation (`wr=0 -> ngpu_mm=0`), PSCI/swap helpers | *(shared platform core; diag: `tb376fc-perf-trace=1`)* | 8 targets (`test_perf_trace`, `test_analyze_perf_trace`, `test_perf_tools`, `test_qcom_ipc_smmu`, `test_warm_ls_stamp`, `test_ui_identity_and_ext_disp`, `test_psci_deep_idle`, `test_native_swap_guard`) | **Verified** |

## Verified Standalone Runtime Metrics

Measured on real TB376FC hardware booting a 100% standalone image built
exclusively from this repository (`tools/build_gpu_addon.py` + `tools/pack.py`):

- **120 Hz Smoothness, Graphics, 19.2 MHz Render-Pass Profiling & Controlled QSEED4 Resolution A/B**:
  - Matched single-variable `PRF1` benchmark suite (`HOME_SWIPE`,
    `CONTROL_CENTER`, `TODAY_VIEW`, `MULTITASK_SWITCH`, `VERTICAL_SCROLL`) on
    the current **`79 C` daily thermal ladder** (`backdrop-opt=0`, identical
    kernel + GPU addon across all 3 modes, `3/3 VALID` each, `dropped=0`,
    `wrapped=False`, `frame_source=DPU_LATCH`, `99.99%` exact `kmdFenceId`
    binding on `METAL_COMMIT`/`M2V_ENCODE_DONE`, `100%` on `RENDER_PASS_GPU_SPAN`,
    `~800` `EVT_THERMAL_SAMPLE` records/run):
    - **Controlled 3-Resolution 3-Run Medians (Active-Gesture FPS / AG P99 / GPU Total P95)**:
      - **Native `3504x2190` (`tb376fc-dpu-scale=0`, production default)**:
        Overall Raw **`56.33 FPS`** (`P99 83.37 ms`) / AG **`66.82 FPS`** (`AG P99 75.07 ms`);
        `HOME_SWIPE` AG **`98.55 FPS`** (`P99 33.39 ms`, `GPU P95 10.80 ms`),
        `MULTITASK_SWITCH` AG **`80.58 FPS`** (`P99 41.66 ms`, `GPU P95 16.41 ms`),
        `VERTICAL_SCROLL` AG **`48.98 FPS`** (`P99 83.30 ms`, `GPU P95 22.73 ms`),
        `TODAY_VIEW` AG **`46.36 FPS`** (`P99 114.62 ms`, `GPU P95 6.58 ms`),
        `CONTROL_CENTER` AG **`42.73 FPS`** (`P99 50.04 ms`, `GPU P95 21.47 ms`).
        Thermal median: `CPU 73.2 C`, `GPU 72.7 C (max 80.0 C)`, `Peak 83.2 C`,
        `75.9%` thermal-capped samples, `avg GPU OPP 7.38`.
      - **Opt-In QSEED4 `2880x1800` (`tb376fc-dpu-scale=2`, `-32.4%` px)**:
        Overall Raw **`70.54 FPS`** (`P99 75.05 ms`, `+25.2%`) / AG **`85.23 FPS`** (`AG P99 49.93 ms`, `+27.6%`, `>16.67 ms` jank `-37.1%`);
        `HOME_SWIPE` AG **`109.58 FPS`** (`P99 25.00 ms`, `GPU P95 5.67 ms`),
        `VERTICAL_SCROLL` AG **`92.59 FPS`** (`P99 24.98 ms`, `GPU P95 5.30 ms`),
        `MULTITASK_SWITCH` AG **`87.97 FPS`** (`P99 41.64 ms`, `GPU P95 7.46 ms`),
        `TODAY_VIEW` AG **`63.08 FPS`** (`P99 100.00 ms`, `GPU P95 2.26 ms`),
        `CONTROL_CENTER` AG **`52.24 FPS`** (`P99 41.71 ms`, `GPU P95 7.56 ms`).
        Thermal median: `CPU 67.6 C`, `GPU 67.7 C (max 76.4 C)`, `Peak 78.8 C`,
        `31.5%` thermal-capped samples, `avg GPU OPP 9.07`.
      - **Opt-In QSEED4 `2560x1600` (`tb376fc-dpu-scale=1`, `-46.6%` px)**:
        Overall Raw **`70.13 FPS`** (`P99 75.01 ms`) / AG **`84.83 FPS`** (`AG P99 49.99 ms`);
        `HOME_SWIPE` AG **`109.63 FPS`** (`P99 24.95 ms`, `GPU P95 5.14 ms`),
        `VERTICAL_SCROLL` AG **`91.60 FPS`** (`P99 16.81 ms`, `GPU P95 4.49 ms`),
        `MULTITASK_SWITCH` AG **`86.52 FPS`** (`P99 58.29 ms`, `GPU P95 6.31 ms`),
        `TODAY_VIEW` AG **`65.96 FPS`** (`P99 69.32 ms`, `GPU P95 2.00 ms`),
        `CONTROL_CENTER` AG **`50.98 FPS`** (`P99 33.38 ms`, `GPU P95 6.59 ms`).
    - **Split Metal/M2V Timing (`split_v2`), 19.2 MHz HW Render-Pass Profiling & Two-Tier Bottleneck Proof**:
      - Exact per-PID/CB/fence correlation separates compositor (`backboardd`,
        100% async) P95 timings at native `3504x2190`: `EncodeThread CPU 6.31 ms`,
        `Caller CPU 11.38 ms`, `Queue Wait 0.31 ms`, `Commit Wall 0.51 ms`,
        `CB Lifetime 12.20 ms` (`WUS P95 <= 0.72 ms`; non-compositor apps
        `Enc 0.31 ms`, `Caller 4.02 ms`, `Lifetime 8.08 ms`).
      - At native `3504x2190` under the `79 C` thermal ladder, **`GPU_EXEC_BOUND`
        is the #1 stall cause (`36.0%` of `>16.67 ms` frames)**, ahead of
        `CPU_ENCODE_OR_APP_BOUND` (`29.6%`) and `M2V_ENCODE_CPU` (`17.4%`).
        19.2 MHz hardware GPU timestamps (`~22,400` spans/run) show full-screen
        `3504x2190 BGRA8_UNORM` passes dominate measured GPU pass time — led by
        `backboardd`'s 33-tile GMEM composite `sig=0xaec` (`1.94–2.72 ms`/pass,
        `~30%` of all measured pass GPU time across scenarios) and SYSMEM passes
        `sig=0x7ab`, `0x39b`, `0xb2d`, `0xc83`.
      - Scaling to `2880x1800` drops tiles/pass (`33 -> 23`), cuts GPU P99 by
        **`-58.3%`** (`20.09 -> 8.37 ms`), cools GPU by `-5.0 C` (`75.9% -> 31.5%`
        thermal-cap rate), and slashes `GPU_EXEC_BOUND` stalls to **`7.1%`**
        (`1.8%` at `2560x1600`). Scaling further to `2560x1600` yields flat
        overall FPS (`85.23 -> 84.83 AG FPS`, `CONTROL_CENTER` flat at `52.2 ->
        51.0 FPS`), proving that below `2880x1800` the remaining ceiling in
        Control Center (`M2V P95 18.1–18.4 ms` across `~1.7 CBs/frame`) and
        Today View (`GPU P95 2.0–2.3 ms`, `HID_TO_METAL_CPU` / SpringBoard CPU
        gaps `78–174 ms`) is CPU-bound rather than GPU fill-rate-bound.
    - Structural wins: `backboardd` A720-Big core residency **`86.6–92.0%`**,
      `0x7102` CPU cache-flush traffic cut **`-98.2%`** (`289.4 GiB -> 5.2 GiB`
      / 3 runs, `8,694 -> 318 ms`), ProMotion first-touch `60 -> 120 Hz` ramp
      instantaneous (`rsn=1 sk=0 uf=(0,0)`), DPU `>= 80`-line latch overshoots
      cut from `17.5%` to **`0.048%`** (`23/48,297` across 15-min soak), and
      synthetic touch pacing locked to **`119.89 Hz`** (`8.33 ms` P50,
      `resync=0`).
  - **Sustained ~15-Minute `79 C` Thermal Soak (`10/10` consecutive suites,
    `885.9 s` trace / `868.5 s` active)**:
    **`48,196` frames** (`30,485` Active-Gesture), **`dropped=0`**,
    **`wrapped=False`**, **0 GPU hangs**, **0 GPU SMMU faults**, **0 panics**;
    thermals stabilized at `cpu avg 71.7 C (max 80.0 C)`, `gpu avg 69.8 C (max
    78.0 C)`, `peak max 83.0 C` (`20` smooth cap cycles, battery `34.3 -> 38.5
    C`), steady-state GPU OPP `6.53–6.87`. All-10 median: Raw **`56.12 FPS`**
    / AG **`66.91 FPS`** (`AG P99 74.93 ms`); Runs 4–10 steady-state median:
    `HOME_SWIPE` AG **`84.67 FPS`** (`P99 41.65 ms`), `CONTROL_CENTER` AG
    **`41.77 FPS`** (`P99 41.75 ms`), `MULTITASK_SWITCH` AG **`78.29 FPS`**
    (`P99 41.58 ms`), `TODAY_VIEW` AG **`46.72 FPS`**, `VERTICAL_SCROLL` AG
    **`47.22 FPS`**.
  - **Lossless Visual Correctness**: **`13/13`** lossless `3504x2190`
    `FBCAP001` frames (`mismatch=0`, `blk16=0`, `blk=0`, `hrow=0`, `5/5` `_b`
    SHA-256 match, full-res PNG inspection clean across Lock Screen, Home,
    Today View, Liquid Glass Control Center, and S2Idle sleep/wake backlight
    restore).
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
