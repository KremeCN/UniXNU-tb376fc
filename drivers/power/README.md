# TB376FC Power, Backlight, RTC & Video Decoder Drivers

This directory contains the freestanding XNU power management, display backlight/RTC/S2Idle, and hardware video decode drivers for the **Lenovo Xiaoxin Pad Pro 13 (TB376FC / Qualcomm SM8735P)**:

- **Smart Battery & USB-PD Charging Telemetry (`Tb376fcSmartBattery.{h,cpp}`)**:
  - Read-only SPMI observer telemetry for PM7550BA QBG/BCL/VADC and dual SMB1500 chargers, plus TSENS die-temperature monitoring.
  - Structural ADSP GLINK `"PMIC_RTR_ADSP_APPS"` firewall (default strictly read-only with opt-in thermal/limit guardrails), 4.50 V HV cell OCV + IR-compensated SoC filtering, 45 W USB-PD adapter reporting, S2Idle poll backoff (`5000 ms` plugged / `15000 ms` unplugged with instant USB-edge wake), and coalesced `IOPMPowerSource::updateStatus()` publication (immediate on boot, state/SoC/USB/adapter/health/charge-limit change, or `>= 1.0 C` temperature step; `30 s` awake / `60 s` S2Idle heartbeat on unchanged noisy polls while updating lifetime stats and lock-free globals on every poll).
  - 24 KiB lazy-allocated (`IOMallocData`) CRC-32 standby telemetry ring (`"PWR1"`, `drivers/common/Tb376fcStandbyRing.h`).

- **PMK8550 RTC, Dual-DSI Backlight & S2Idle Coordinator (`Tb376fcBacklight.{h,cpp}`)**:
  - Ripple-safe PMK8550 SPMI RTC reader with UFS wall-clock offset persistence (`tb376fc-utc`).
  - Dual-DSI NT36536 12-bit DCS `0x51` backlight ramp controller and S2Idle/folio Hall coordinator.

- **EPSS CPU Frequency Smooth Governor & Heterogeneous Placement (`Tb376fcEpssSmooth.{h,cpp}`)**:
  - SM8735P 4-domain EPSS LUT scaling (1× Cortex-X4 Prime + 5× Cortex-A720 Big + 2× Cortex-A720 Efficiency) with calibrated cool asymmetric frequency tiers:
    - `t2` ActiveEff (120 Hz interactive UI): 5× Cortex-A720 Big at `1824 MHz` while clamping Cortex-X4 Prime to `1478 MHz` and Efficiency to `~1075–1190 MHz` to preserve shared-die GPU OPP headroom.
    - `t1` ThermalCap (`75..81.9 C` soft cap & `>= 78.0 C` peak-die guard): Cortex-A720 Big at `1401 MHz` / avoided Cortex-X4 Prime pinned to its `480 MHz` LUT floor / Efficiency at `979 MHz`, plus a `>= 82.5 C` hard CPU thermal relief rail (`t1 -> t0` `614/787/480/787 MHz`, `80.5 C` hysteresis) keeping peak die `< 85 C`.
    - `t3` LaunchTurbo (cold die `< 68 C` / bounded `<= 1500 ms` warm `appExecBoost` grace): Cortex-A720 Big at `2323 MHz` / Cortex-X4 Prime up to `~2169–2284 MHz`.
  - Symmetric 5-Big heterogeneous core placement via dynamic XNU `choose_processor()` steering (routing `backboardd`/UI/foreground threads onto CPU 2..6 A720-Big cores with Prime X4 overflow when cool, and keeping both Efficiency `0x03` and Prime X4 `0x80` in `migrationMask = 0x83` across the warm/soft-cap band for `~94.5–95.0%` Big residency), sub-ms touch fast-path ramp straight to `t2` with `200 ms` touch-tail hold, XNU run-bucket CPU-busy-with-GPU-idle floor (`160 ms` hold), latched OPP 11/10 thermal hysteresis (`1.5 C` clear margin), weak `CPU_FREQ_CHANGE` PerfTrace hooks, and S2Idle row-0 sleep lock.

- **Qualcomm Iris 3.3 Hardware Video Decoder (`Tb376fcVpu*.{h,cpp}`)**:
  - `VIDEO_CC` unclocked-access barrier, Lucid Evo `VIDEO_CC_PLL0` `576 MHz` clock lock/disable sequence (`MVS0_CFG_RCGR = 0x101`, fail-closed `19.2 MHz` XO fallback), TZ PAS (`PAS_ID=9`) ELF32/ELF64 firmware loader for `vpu30_2v.mbn` (with full carveout inter-segment and 3 MiB UC region scrubbing on every boot), `apps_smmu` CB12 non-contiguous 4 KiB scatter-gather DMA mapping, HFI v4 3-queue lock-free ring transport, NV12 (`420v`/`420f`) + UBWC 4.0 layout helpers, and S2Idle `SYS_PC_PREP` power-collapse / transparent re-wake FSM.
  - 8-bit 4:2:0 H.264 (`avc1`) & HEVC (`hvc1`) decode protocol and memory sizing: codec-aware HFI v4 profile/level wire enums and `SUBSCRIBE_MODE` (`BIT_DEPTH`/`TIER` for HEVC), dynamic per-session internal scratch layout (`BIN`/`COMV`/`NON_COMV`/`LINE`/`PERSIST`, `10 MiB..96 MiB` for 1080p/4K), initial `4` / up to `20` dynamic DPB slots (`TB376FC_VPU_DPB_SLOT_COUNT=4`, `TB376FC_VPU_DPB_MAX_SLOTS=20`) with PSC `min_out_bufs` delta top-up, automatic multi-session deferred `force_reset()` cleanup with `Tb376fcVpuOrphanDmaPool` (`TB376FC_VPU_MAX_SESSIONS * 4` slots) quarantining unquiesced closing-client `IOMemoryDescriptor` buffers until hardware quiesce/reset completes, heap-allocated HFI runtime buffers (`~20.9 KiB` static BSS reclaimed), `HFI_PROP_CROP_OFFSETS` (`0x03000105`) display-crop decoding (`1920x1088` coded -> `1920x1080` display with exact coded `uv_offset`), multi-packet `RAW`+`BITSTREAM` `BUFFER_DONE` parsing with bounded `BITSTREAM` drain, userspace `memcpy` NV12 row copy, and 8-byte aligned kernel `vpuZero`/`vpuCopy`.
  - Hardware reset and retention hygiene matching Qualcomm Iris 3.3 silicon requirements: clocked `VIDEO_CC_MVS0_BCR` (`0x8088`) + `MVS0_CBCR.ARES` (`450 us` settle after `MVS0_CBCR` clock enable), `MVS0C_BCR` (`0x8030`) reset, `GDSCR.RETAIN_FF_ENABLE` (`BIT(11)`) + `CBCR.RETAIN_MEM | RETAIN_PERIPH` clearing prior to reset/collapse, Tuna NoC sideband idle polling, AON MVP NoC LPI deassertion, `HFI_SFR_ADDR` (`0x000a005c`) / `HFI_MMAP_BUF_ADDR` (`0x000a0060`) register programming, and pre-/post-PSC empty `RAW` buffer re-queueing (`HFI_BUF_FW_FLAG_PSC_LAST` `0x10000000` and `HFI_BUF_FW_FLAG_LAST` `0x20000000`).
  - Live-silicon verified at `576 MHz` across cold boot (`sid=1` selftest) and repeated post-collapse re-wakes (direct UserClient, single-frame & 10-frame sequential H.264, `1920x1080` H.264 Main CABAC with exact display crop, and `128x128` 8-bit Main HEVC via `H8.videodecoder`) with zero `apps_smmu` CB12 faults.

## Host ASan + UBSan Unit Tests

From the repository root (or run `python3 -B tools/test.py --suite power`):

```bash
# Smart Battery, GLINK firewall, IOPMPowerSource coalescing & PWR1 standby ring suite (14 suites)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DTB376FC_PWR_HOST_TEST=1 \
  -Idrivers/power -Idrivers/common \
  drivers/power/test_smart_battery.cpp \
  drivers/power/Tb376fcSmartBattery.cpp \
  -o /tmp/test_smart_battery && /tmp/test_smart_battery

# RTC, NT36536 backlight ramp & S2Idle coordinator suite (5 suites)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DTB376FC_RTC_HOST_TEST=1 \
  -Idrivers/power -Idrivers/common \
  drivers/power/test_backlight.cpp \
  drivers/power/Tb376fcBacklight.cpp \
  -o /tmp/test_backlight && /tmp/test_backlight

# EPSS smooth governor, sub-ms touch boost, CPU-busy floor, thermal rail & placement suite (9 suites)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DTB376FC_RTC_HOST_TEST=1 \
  -Idrivers/power -Idrivers/common \
  drivers/power/test_epss_smooth.cpp \
  drivers/power/Tb376fcEpssSmooth.cpp \
  -o /tmp/test_epss_smooth && /tmp/test_epss_smooth

# Iris 3.3 VPU unclocked barrier, PAS ELF, HFI v4, 576 MHz PLL0, 20-slot DPB, deferred reset & DMA quarantine suite (19 suites)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DTB376FC_VPU_HOST_TEST=1 \
  -Idrivers/power -Idrivers/common \
  drivers/power/test_vpu.cpp \
  drivers/power/Tb376fcVpuHw.cpp \
  drivers/power/Tb376fcVpuCtrl.cpp \
  drivers/power/Tb376fcVpuHfi.cpp \
  drivers/power/Tb376fcVpuPas.cpp \
  drivers/power/Tb376fcVpuFmt.cpp \
  -o /tmp/test_vpu && /tmp/test_vpu
```
