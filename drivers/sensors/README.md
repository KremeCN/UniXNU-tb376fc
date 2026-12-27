# TB376FC Sensors & QSH IMU Drivers

This directory contains the freestanding XNU sensor hub, IMU, Hall folio, ambient-light color, and orientation synchronization drivers for the **Lenovo Xiaoxin Pad Pro 13 (TB376FC / Qualcomm SM8735P)**:

- **ADSP QSH IMU & Sensor Hub (`imu/`)**:
  - Pure-integer (`-mgeneral-regs-only`, 0 FP/SIMD) Qualcomm Sensor Hub (QSH) client over QRTR/QMI (`SNS_CLIENT_SVC 0x190`), FastRPC `sensorspd` SMQ/Meta codec + `apps_std` virtual sensor registry FS (backed by external `TBQSHRG1` `qsh_sensor_registry.bin` extracted via `tools/extract_sensor_registry.py`, with weak 0 B in-repo defaults), ST LSM6DSV accelerometer/gyroscope (`-x,-y,+z` TB376FC axes), STK6B9x ambient-light sensor, BU52053NVX Hall sensor, 4-way orientation hysteresis filter, throttled diagnostic IORegistry (`20 Hz -> 1 Hz` steady-state, immediate on orientation change/initial samples/`SW_INJECT`) & live-QSH DRI GPIO 136 (`50 Hz -> 1 Hz`) polling, and S2Idle `0 Hz` indefinite park with GLINK pause/resume (`Tb376fcImu.{h,cpp}`, `Tb376fcImu*.h`).

- **IOHID Sensors, Hall Folio, ALS Color & Orientation Sync (`sensors/`)**:
  - `Tb376fcSensorsAndPeripherals.{h,cpp}`: Read-only GPIO 135 Hall folio state machine with cover-open wake reliability, `0 Hz` indefinite S2Idle park, boot-flat orientation resolution, post-SpringBoard `0x69 -> targetOrient` orientation sync, gated QSH HID2 IORegistry telemetry writes (ALS, orientation change, or initial live publish), Apple vendor accelerometer (`0xFF0C`), and pogo keyboard/trackpad bridge.
  - `Tb376fcAlsColor.h`: Pure-integer CIE XYZ (`mLux -> f64` bit encoding) ambient-light color bridge for True Tone / auto-brightness.
  - `Tb376fcNetworkStackUserClient.cpp`: Companion network-stack user client bridge.

## Boot Arguments

- `tb376fc-periph=0|1` / `tb376fc-periph-gate=...` — Control secondary peripheral bring-up.
- `tb376fc-imu=0|1` — Enable/disable ADSP QSH IMU transport.

## Host ASan + UBSan Unit Tests

From the repository root (all 3 standalone suites compile with `-Wall -Wextra -Werror -fsanitize=address,undefined`):

```bash
IMU=drivers/sensors/imu
SEN=drivers/sensors/sensors

# 1. QSH IMU, FastRPC sensorspd, orientation hysteresis, ALS, Hall QSH & IORegistry throttling (13 suites)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DTB376FC_IMU_HOST_TEST=1 -I$IMU -I$SEN \
  $IMU/Tb376fcImu.cpp $IMU/test_imu.cpp -o /tmp/test_imu && /tmp/test_imu

# 2. Pure-integer ALS mLux -> CIE XYZ color bridge
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -I$SEN $SEN/test_als_color.cpp -o /tmp/test_als_color && /tmp/test_als_color

# 3. Hall RO, Cover-Open Wake, Boot-Flat, Orientation Sync & QSH Telemetry Gate (12 suites)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DTB376FC_HID2_HOST_TEST=1 -I$SEN \
  $SEN/Tb376fcSensorsAndPeripherals.cpp $SEN/test_sensors_peripherals.cpp \
  -o /tmp/test_sensors_peripherals && /tmp/test_sensors_peripherals
```
