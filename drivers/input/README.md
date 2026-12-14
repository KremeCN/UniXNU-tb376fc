# TB376FC Input Drivers (Novatek Touch, Active Stylus & SPMI Keys)

This directory contains the freestanding XNU touchscreen, active stylus, and physical button drivers for the **Lenovo Xiaoxin Pad Pro 13 (TB376FC / Qualcomm SM8735P)**:

- **Novatek NT36536 TDDI Touch, LPWG & Active Stylus (`touch/`)**:
  - `Tb376fcNovatekTouch.{h,cpp}`, `Tb376fcNt36536Protocol.h`, `Tb376fcQupGpiSpi.h`, `Tb376fcRpmhTcs.h`: QUP GPI SPI controller transport, NT36536 multi-touch frame parser, `IOHIDDevice` digitizer service, and hold/coordinate filter (`Tb376fcTouchFilter.h`).
  - **Touch-to-EPSS / ProMotion Fast-Path Wakeup**: Active finger/stylus contact publishes the lock-free `native_touch_{seq,count,ids}` seqlock snapshot, signals `tb376fc_promo_boost_req`, and invokes the weak-linked `tb376fc_epss_notify_touch_boost()` fast-path hook so CPU EPSS and GPU DCVS ramp immediately on touch without waiting for a periodic governor poll.
  - **Deterministic Multi-Scenario Touch Benchmark & 120.00 Hz Pacing (`Tb376fcBenchGestures.h`)**: Freestanding zero-FP trajectory generator (`profile=5` full 5-scenario suite, `profile=6` pure-surface suite, `profile=10..15` individual scenarios `HOME_SWIPE`, `CONTROL_CENTER`, `TODAY_VIEW`, `MULTITASK_SWITCH`, `VERTICAL_SCROLL`, `PINCH_PAN`) invoked via USB debug `CMD_SWIPE (0x86)`, with exact 120.00 Hz (`8333 us` for 8 ms steps) `clock_delay_until` deadline pacing (`Tb376fcBenchPacer`, preventing timer-coalescing drift against 120 Hz VSync) and optional `PRF1` `TOUCH_REPORT` / `SCENARIO_MARKER` emission via weak `tb376fcPerfTraceRecord()`.
  - `Tb376fcTddiLpwg.h`, `Tb376fcTapWake.h`: Low-Power Wakeup Gesture (LPWG) sleep/wake controller with SmartCover closed-lid interlock, GPIO 176 wake latch, and display sleep-teardown guard.
  - `Tb376fcStylus.h`: Active stylus (AP501U) tilt/azimuth/pressure/button decoder, palm rejection, and 120 Hz ProMotion boost integration.

- **SPMI v7.0.2 Physical Power/Volume Keys & PSCI Halt/Restart (`keys/`)**:
  - `Tb376fcSpmiKeys.{h,cpp}`: Strictly read-only SPMI observer polling for PMK8550/PM8550 physical Power/Vol+/Vol- keys (`0x0C/0x30`, `0xE9`, `0xEA`), debounce, synthetic Power-key injection with cooldown guard, standby Hall-poll piggyback, emergency reboot chord, and PSCI SMC shutdown/restart handler.

## Boot Arguments

- `tb376fc-touch-lpwg=0|1` — Disable (`0`) or enable (`1`) NT36536 TDDI LPWG sleep/wake.
- `tb376fc-tap-wake=0|1|2` — Disable (`0`), single-tap (`1`), or double-tap (`2`) wake.

## Host ASan + UBSan Unit Tests

From the repository root, run all 5 input ASan+UBSan suites via the unified runner (recommended):

```bash
python3 -B tools/test.py --suite input --suite headers
```

Or invoke individual standalone suites manually (all compile with `-Wall -Wextra -Werror -fsanitize=address,undefined`):

```bash
TCH=drivers/input/touch
KEY=drivers/input/keys

# 1. 10-finger Multi-Touch HID, Palm Rejection, Stylus, Benchmark Profiles & 120 Hz Deadline Pacing (10 suites)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -I$TCH $TCH/test_multitouch.cpp -o /tmp/test_multitouch && /tmp/test_multitouch

# 2. Tap-to-Wake & SmartCover interlock (9 assertions)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -I$TCH $TCH/test_tap_wake.cpp -o /tmp/test_tap_wake && /tmp/test_tap_wake

# 3. Active Stylus tilt/pressure/palm rejection & dock SPI guard (15 suites)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -I$TCH $TCH/test_stylus.cpp -o /tmp/test_stylus && /tmp/test_stylus

# 4. NT36536 TDDI LPWG & sleep-teardown guard (11 suites)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -I$TCH $TCH/test_tddi_lpwg.cpp -o /tmp/test_tddi_lpwg && /tmp/test_tddi_lpwg

# 5. SPMI v7.0.2 Physical Keys & PSCI Shutdown/Restart (8 tests)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DTB376FC_KEYS_HOST_TEST=1 -I$KEY -Idrivers/common \
  $KEY/Tb376fcSpmiKeys.cpp $KEY/test_spmi_keys.cpp -o /tmp/test_spmi_keys && /tmp/test_spmi_keys
```
