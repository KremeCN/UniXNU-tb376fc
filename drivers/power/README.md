# TB376FC Power, Backlight, RTC & Video Decoder Drivers

This directory contains the freestanding XNU power management, display backlight/RTC/S2Idle, and hardware video decode drivers for the **Lenovo Xiaoxin Pad Pro 13 (TB376FC / Qualcomm SM8735P)**:

- **Smart Battery & USB-PD Charging Telemetry (`Tb376fcSmartBattery.{h,cpp}`)**:
  - Read-only SPMI observer telemetry for PM7550BA QBG/BCL/VADC and dual SMB1500 chargers, plus TSENS die-temperature monitoring.
  - Structural ADSP GLINK `"PMIC_RTR_ADSP_APPS"` firewall (default strictly read-only with opt-in thermal/limit guardrails), 4.50 V HV cell OCV + IR-compensated SoC filtering, 45 W USB-PD adapter reporting, S2Idle poll backoff (`5000 ms` plugged / `15000 ms` unplugged with instant USB-edge wake), and `IOPMPowerSource` publication.
  - 24 KiB lazy-allocated (`IOMallocData`) CRC-32 standby telemetry ring (`"PWR1"`, `drivers/common/Tb376fcStandbyRing.h`).

- **PMK8550 RTC, Dual-DSI Backlight & S2Idle Coordinator (`Tb376fcBacklight.{h,cpp}`)**:
  - Ripple-safe PMK8550 SPMI RTC reader with UFS wall-clock offset persistence (`tb376fc-utc`).
  - Dual-DSI NT36536 12-bit DCS `0x51` backlight ramp controller and S2Idle/folio Hall coordinator.

- **EPSS CPU Frequency Smooth Governor (`Tb376fcEpssSmooth.{h,cpp}`)**:
  - SM8735P Oryon cluster EPSS LUT scaling with boot-lift hysteresis, decoupled CPU/GPU thermal coordination (`< 85 C`), and S2Idle sleep lock.

- **Qualcomm Iris 3.3 Hardware Video Decoder (`Tb376fcVpu*.{h,cpp}`)**:
  - `VIDEO_CC` unclocked-access barrier, TZ PAS (`PAS_ID=9`) ELF32/ELF64 firmware loader for `vpu30_2v.mbn`, `apps_smmu` CB12 DMA mapping, HFI v4 3-queue lock-free ring transport, NV12 (`420v`/`420f`) + UBWC 4.0 layout helpers, and S2Idle `SYS_PC_PREP` power-collapse / transparent re-wake FSM.

## Host ASan + UBSan Unit Tests

From the repository root:

```bash
# Smart Battery, GLINK firewall & PWR1 standby ring suite (13 suites)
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

# Iris 3.3 VPU unclocked barrier, PAS ELF, HFI v4, multi-session & VideoToolbox bridge suite (10 suites)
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
