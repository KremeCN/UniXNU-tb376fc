# TB376FC Connectivity Drivers (Wi-Fi, Bluetooth, USB/OTG/NCM, microSD)

This directory contains the freestanding XNU connectivity drivers for the
**Lenovo Xiaoxin Pad Pro 13 (TB376FC / Qualcomm SM8735P)**.

## Subsystems

### Qualcomm WCN7750 2.4/5 GHz Wi-Fi (`wifi/`)

- Implements WPSS/WLFW QMI + QRTR remoteproc bring-up, CE/HTC/WMI control,
  2.4 GHz (Ch 1..13) and 5 GHz (UNII-1/2A/2C/3) single-link station scanning,
  WPA2-PSK/WPA3-SAE association and 4-way handshake (`Tb376fcWcn7750*.{h,cpp}`,
  `Tb376fcWifiProto.{h,cpp}`), SRNG ring datapath
  (`Tb376fcWcn7750Datapath.{h,cpp}`), Apple80211 / `en1` IOKit integration
  (`Tb376fcWifiApple80211.{h,c}`, `Tb376fcWifiIoKit.cpp`), and S2Idle
  power-save state tracking (`Tb376fcWifiPs.h`). 6 GHz, 802.11be MLO/EHT,
  802.1X enterprise, Personal Hotspot, and AWDL are not implemented.
- Unassociated periodic background RF rescans use a 180 s TTL
  (`TB376FC_A11_HW_SCAN_TTL_UNASSOC_BG_MS`, bypassed immediately after an
  unexpected AP disconnect) and defer by 5 s (`Tb376fcWifiPsTouchGate`) after
  recent touch input, while associated roaming scans (30 s TTL), empty-cache
  foreground scans, and interactive Settings scans execute immediately.
- Loads the station MAC from persistent calibration data when available,
  falling back to a locally administered placeholder address (`02:00:00:...`).

### Qualcomm WCN7750 Bluetooth (`bt/`)

- Implements GENI UART HCI + NVM/TLV patch loading (`Tb376fcBt.{h,cpp}`,
  `bt_bridge.inc`), Skywalk userspace HCI transport
  (`Tb376fcBtSkywalkTransport.{h,c}`, `Tb376fcBtHciBridge.{h,c}`), wideband
  speech mSBC coding (`Tb376fcBtMsbc.{h,c}`), BLE/Classic HID and `IOHIDDevice`
  registration (`Tb376fcBtEngine.{h,cpp}`, `Tb376fcBtHidService.{h,cpp}`,
  `Tb376fcBtHidRegistration.cpp`), and 2.4 GHz coexistence / S2Idle scan pacing
  (`Tb376fcBtTiming.h`).
- Includes SCO credit-gate resynchronization, multi-link `SYNC_CONN_COMPLETE`
  preservation, `SYNC_CONN_CHANGED` mSBC accumulator reset, LE `PB=0/2` SMP
  filtering, SC-stripped RPA fallback, parallel-array `0x13` credit parsing,
  peer ATT MTU negotiation, and Classic L2CAP disconnect cleanup.
- Userspace `BlueTool` (`bt/userspace/BlueTool.c`, built as `bt-userspace` by
  `tools/build.py` and 4K-signed as `sbin/BlueTool` by `tools/pack.py`) serves
  the `com.apple.BlueTool` MachService dictionary protocol for `bluetoothd` and
  synchronizes startup against `kern.qbt_power_on` when
  `tb376fc-bt-settings=1`.

### DWC3 USB Peripheral, CDC-NCM, DebugLog & USB-OTG (`usb/`)

#### Shared DWC3 Controller & Re-Enumeration Sync

- CDC-NCM wired networking (`Tb376fcUsbNcm*.{h,cpp}`, Bulk OUT `0x01`, Bulk IN
  `0x81`, Interrupt IN `0x83`) and verification-only framed `TDBG` DebugLog
  (`Tb376fcUsbDebugLog.{h,cpp}`, Bulk OUT `0x02`, Bulk IN `0x82`) share the
  single Synopsys DWC3 peripheral engine (`Tb376fcDwc3Usb.{h,cpp}`) through
  `Tb376fcUsbBulkRouter`.
- Both `Tb376fcUsbNcmEngine` and `Tb376fcUsbDbgSession` track
  `Tb376fcDwc3Engine::configGeneration` (`boundConfigGen`) so bus resets,
  same-tick `SET_CONFIGURATION(1)` / `SET_INTERFACE` re-enumerations, and
  QSCRATCH VBUS suspend/resume edges (`Tb376fcDwc3VbusTrack.h`) cleanly re-arm
  Bulk RX/TX transfers.
- `en0` (`Tb376fcUsbNcmNetV4.cpp`) assigns local IPv4 `10.77.0.2/24` and yields
  the default route and `configd` primary service to Wi-Fi (`en1`) when Wi-Fi
  is enabled. During S2Idle display sleep (`st=3`), the 500 ms tethered USB
  poll loop asserts `ncm_gate=1` to gate host broadcast traffic until wake.

#### Production vs Verification USB Isolation

`Tb376fcDwc3Config::enableDebugInterface` defaults fail-closed to `false` and
is enabled only when `tb376fc-usb-dbg=1` and `tb376fc-usb-dbg-probe!=1`
(`tb376fcDwc3ResolveDebugInterfaceEnable()`), allowing `--mode prod` and
`--mode verify` to share one unified kernel binary:

| Property | Production (`enableDebugInterface = false`) | Verification (`enableDebugInterface = true`) |
|---|---|---|
| `Tb376fcUsbDebugLog` runtime state | Disabled (`TB376FC_USBDBG_ERR_DISABLED`, 0 B bounce DMA) | Active (`TDBG` console mirror, commands, optional `PRF1` pull) |
| Configuration `bNumInterfaces` | 3 (`IF 0..2`) | 4 (`IF 0..3`) |
| Configuration `wTotalLength` | 103 B (High-Speed) / 121 B (SuperSpeed) | 126 B (High-Speed) / 156 B (SuperSpeed) |
| `IF 0` | Vendor placeholder (`0xFF/0xFE/0x02`, 0 EPs) | Vendor placeholder (`0xFF/0xFE/0x02`, 0 EPs) |
| `IF 1` | CDC-NCM Control (`0x02/0x0D/0x00`, Interrupt IN `0x83`) | USB Debug (`0xFF/0xDB/0x01`, Bulk OUT `0x02` / IN `0x82`) |
| `IF 2` | CDC-NCM Data (`0x0A/0x00/0x01`, Alt 0: 0 EPs, Alt 1: Bulk `0x01`/`0x81`) | CDC-NCM Control (`0x02/0x0D/0x00`, Interrupt IN `0x83`) |
| `IF 3` | Not present (EP0 requests to `wIndex >= 3` STALL) | CDC-NCM Data (`0x0A/0x00/0x01`, Alt 0: 0 EPs, Alt 1: Bulk `0x01`/`0x81`) |
| IAD / CDC Union / Notification `wIndex` | IAD `[1, 2]`, Union `1 -> 2`, `wIndex = 1` | IAD `[2, 2]`, Union `2 -> 3`, `wIndex = 2` |
| String descriptor `#5` | Unassigned (STALL on EP0 `GET_DESCRIPTOR`) | `"TB376FC Bulk Debug"` |
| DWC3 `phyEp 4/5` (`0x02` / `0x82`) | Zero `SETEPCONFIG`, `SETTRANSFRESOURCE`, or TRB init | Configured and TRB-initialized |
| DWC3 `DALEPENA` bitmask | `0x8F` (bits 4 and 5 cleared) | `0xBF` (bits 0..5 and 7 enabled) |

#### Dual-Role USB-OTG & USB-C Dock Coexistence (`Tb376fcUsbOtg.{h,cpp}`)

- Shares the DWC3 core between peripheral mode and xHCI host mode through
  `tb376fc_dwc3_usb_host_enter_quiesce()` and
  `tb376fc_dwc3_usb_host_exit_recover()`, driven by an SPMI Type-C CC/Rp/Rd
  observer and UCSI v2 GLINK mux for USB HID keyboards/mice and Mass Storage
  (BOT).
- Boot-time tethered PC-cable latching (`pcCableBootLatched = usbDbgActive ||
  usbNcmActive`) remains active in `--mode prod` via `tb376fc-usb-ncm=1`,
  preventing unintended host-mode role switches on a connected PC cable while
  preserving `tb376fc-otg-host=2` role transitions for OTG peripherals and
  USB-C docks.
- Dock error recovery handles halted-endpoint `RESET_EP` + `SET_TR_DEQ` on
  `CC_SPLIT_XACT_ERR (36)` and `CC_TRB_ERR (5)`, mouse-burst DMA ring bounds,
  64-TRB Event Ring draining, ADSP UCSI PPM `SET_UOR`/`SET_PDR` + `ACK_CC_CI`
  handshakes, MSC BOT Reset Recovery, and ordered DP Alt-Mode teardown across
  Pin Assignment C <-> D QMP Combo PHY switches.

### SDHCI microSD Card Reader (`sdcard/`)

- Qualcomm SDCC2 SDHCI controller driver (`Tb376fcSdcard.{h,Core.cpp,Xnu.cpp}`)
  with hot-plug card detection, SDHC/SDXC block I/O, and S2Idle suspend/resume.

## Boot Arguments

- `tb376fc-wifi=0|1|2|3`, `tb376fc-wifi-probe=1`, `tb376fc-wifi-ro-probe=1`,
  `tb376fc-wifi-ps=0..3` — WCN7750 Wi-Fi bring-up stage and power-save mode.
- `tb376fc-bt=0|1`, `tb376fc-bt-sco=0|1`, `tb376fc-bt-settings=0|1` — WCN7750
  Bluetooth bring-up, SCO audio routing, and `BlueTool` Settings integration.
- `tb376fc-usb-ncm=0|1`, `tb376fc-usb-vbus-track=0|1`, `tb376fc-otg-host=0|1|2`,
  `tb376fc-usb-otg=0|1` — CDC-NCM peripheral networking, VBUS session tracking,
  and USB-OTG xHCI host support (`tb376fc-otg-host=2` enables HID + Mass
  Storage).
- `tb376fc-usb-dbg=0|1`, `tb376fc-usb-dbg-probe=0|1` — Verification-only `TDBG`
  debug interface and console/trace session (`tb376fc-usb-dbg=1` in
  `--mode verify`; stripped and rejected in `--mode prod`).
- `tb376fc-sdcard=0|1|2` — Disable (`0`), read-only (`1`), or read/write (`2`)
  microSD storage.

## Host ASan + UBSan Unit Tests

From the repository root, run all 16 connectivity ASan+UBSan suites via the
unified runner:

```bash
python3 -B tools/test.py --suite connectivity --suite headers
```

Or compile and run individual standalone suites manually:

```bash
# 1. Wi-Fi (6 suites)
W=drivers/connectivity/wifi
clang -std=c11 -pedantic -Wall -Wextra -Werror -fsanitize=address,undefined \
  -I$W $W/test_wifi_ps_c11.c -o /tmp/test_wifi_ps_c11 && /tmp/test_wifi_ps_c11
clang -std=c11 -pedantic -Wall -Wextra -Werror -fsanitize=address,undefined \
  -I$W $W/Tb376fcWifiApple80211.c $W/test_wifi_apple80211.c -o /tmp/test_wifi_apple80211 && /tmp/test_wifi_apple80211
for s in Tb376fcWcn7750WlfwQmi Tb376fcWcn7750Scan Tb376fcWcn7750Assoc Tb376fcWifiProto Tb376fcWcn7750Datapath Tb376fcWifiProbe Tb376fcWcn7750; do
  clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined -DTB376FC_WIFI_HOST_TEST=1 -I$W -Idrivers/common -c $W/$s.cpp -o /tmp/$s.o
done
clang -std=c11 -pedantic -Wall -Wextra -Werror -fsanitize=address,undefined -I$W -c $W/Tb376fcWifiApple80211.c -o /tmp/a11.o
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined -DTB376FC_IPC2_HOST_TEST=1 -Idrivers/common -c drivers/common/Tb376fcQcomIpcSmmu.cpp -o /tmp/ipc.o
WOBJS="/tmp/Tb376fcWcn7750WlfwQmi.o /tmp/Tb376fcWcn7750Scan.o /tmp/Tb376fcWcn7750Assoc.o /tmp/Tb376fcWifiProto.o /tmp/Tb376fcWcn7750Datapath.o /tmp/Tb376fcWifiProbe.o /tmp/Tb376fcWcn7750.o /tmp/ipc.o"
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined -DTB376FC_WIFI_HOST_TEST=1 -I$W -Idrivers/common $W/test_wifi_ps.cpp /tmp/a11.o $WOBJS -o /tmp/test_wifi_ps && /tmp/test_wifi_ps
clang -std=c11 -pedantic -Wall -Wextra -Werror -fsanitize=address,undefined -I$W -Idrivers/common -c $W/test_wifi_c11.c -o /tmp/test_wifi_c11.o
clang++ -std=c++17 -fsanitize=address,undefined /tmp/test_wifi_c11.o $WOBJS -o /tmp/test_wifi_c11 && /tmp/test_wifi_c11
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined -DTB376FC_WIFI_HOST_TEST=1 -I$W -Idrivers/common $W/test_wifi_core.cpp $WOBJS -o /tmp/test_wifi_core && /tmp/test_wifi_core
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined -DTB376FC_WIFI_HOST_TEST=1 -I$W -Idrivers/common $W/test_wifi_connect.cpp /tmp/a11.o $WOBJS -o /tmp/test_wifi_connect && /tmp/test_wifi_connect

# 2. Bluetooth (5 suites)
B=drivers/connectivity/bt
clang -std=c11 -pedantic -Wall -Wextra -Werror -fsanitize=address,undefined -I$B $B/Tb376fcBtMsbc.c $B/Tb376fcBtHciBridge.c $B/test_bt_audio_sco.c -o /tmp/test_bt_audio_sco && /tmp/test_bt_audio_sco
clang -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -I$B $B/Tb376fcBtMsbc.c $B/Tb376fcBtHciBridge.c $B/test_bt_hci_bridge.c -o /tmp/test_bt_hci_bridge && /tmp/test_bt_hci_bridge
clang++ -std=c++20 -Wall -Wextra -Werror -fsanitize=address,undefined -DTB376FC_BT_HOST_TEST=1 -I$B $B/Tb376fcBt.cpp $B/test_bt_uart_nvm.cpp -o /tmp/test_bt_uart_nvm && /tmp/test_bt_uart_nvm
clang -std=c11 -pedantic -Wall -Wextra -Werror -fsanitize=address,undefined $B/test_bt_prodid_gate.c -o /tmp/test_bt_prodid_gate && /tmp/test_bt_prodid_gate
clang++ -std=c++20 -Wall -Wextra -Werror -fsanitize=address,undefined -I$B $B/Tb376fcBtEngine.cpp $B/test_bt_hid.cpp -o /tmp/test_bt_hid && /tmp/test_bt_hid

# 3. USB / OTG / NCM (4 suites)
U=drivers/connectivity/usb
clang -std=c11 -pedantic -Wall -Wextra -Werror -fsanitize=address,undefined -I$U $U/test_usb_vbus_c11.c -o /tmp/test_usb_vbus_c11 && /tmp/test_usb_vbus_c11
clang++ -std=c++17 -Wall -Wextra -Werror -Wno-unused-parameter -fsanitize=address,undefined -DTB376FC_USB_HOST_TEST=1 -I$U $U/test_usb_vbus.cpp $U/Tb376fcDwc3Usb.cpp -o /tmp/test_usb_vbus && /tmp/test_usb_vbus
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined -DTB376FC_OTG_HOST_TEST=1 -I$U $U/Tb376fcUsbOtg.cpp $U/test_usb_otg.cpp -o /tmp/test_usb_otg && /tmp/test_usb_otg
clang -std=c11 -pedantic -Wall -Wextra -Werror -fsanitize=address,undefined -DTB376FC_PERF_HOST_TEST=1 -Idrivers/common -c drivers/common/Tb376fcPerfTrace.c -o /tmp/perf_trace.o
clang++ -std=c++17 -Wall -Wextra -Werror -Wno-unused-parameter -fsanitize=address,undefined -DTB376FC_USB_HOST_TEST=1 -DTB376FC_PERF_HOST_TEST=1 -I$U -Idrivers/audio -Idrivers/common $U/test_usb_net_dbg.cpp $U/Tb376fcUsbDebugLog.cpp $U/Tb376fcUsbNcm.cpp $U/Tb376fcDwc3Usb.cpp /tmp/perf_trace.o -o /tmp/test_usb_net_dbg && TB376FC_DBG_CAPTURE_OUT=/tmp/dbg_cap.bin /tmp/test_usb_net_dbg

# 4. microSD (1 suite, 9 sub-suites)
S=drivers/connectivity/sdcard
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined -I$S $S/Tb376fcSdcardCore.cpp $S/test_sdcard.cpp -o /tmp/test_sdcard && /tmp/test_sdcard
```
