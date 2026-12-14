# TB376FC Connectivity Drivers (Wi-Fi, Bluetooth, USB/OTG/NCM, microSD)

This directory contains the freestanding XNU connectivity drivers for the **Lenovo Xiaoxin Pad Pro 13 (TB376FC / Qualcomm SM8735P)**:

- **Qualcomm WCN7750 ("Orne") Wi-Fi (`wifi/`)**:
  - WPSS/WLFW QMI + QRTR remoteproc bring-up, CE/HTC/WMI control path, 802.11 passive/active scan, WPA2-PSK/WPA3-SAE association & 4-way handshake (`Tb376fcWcn7750*.{h,cpp}`, `Tb376fcWifiProto.{h,cpp}`), SRNG ring datapath (`Tb376fcWcn7750Datapath.{h,cpp}`), Apple80211 / `en1` IOKit bridge (`Tb376fcWifiApple80211.{h,c}`, `Tb376fcWifiIoKit.cpp`), and S2Idle power-save FSM + WFR1 forensic ring (`Tb376fcWifiPs.h`).
  - Unassociated periodic background RF rescans use a 180 s TTL (`TB376FC_A11_HW_SCAN_TTL_UNASSOC_BG_MS`) and are deferred by 5 s (`Tb376fcWifiPsTouchGate`) whenever active touch occurred within the last 2 s, while keeping associated roaming/beacon scans (30 s TTL), empty-cache foreground scans, and explicit user/Settings scans (`TB376FC_A11_ACT_HW_SCAN_INTERACTIVE`) immediate.
  - Loads device MAC from persistent calibration data when present, falling back to a locally-administered placeholder address (`02:00:00:...`).

- **Qualcomm WCN7750 Bluetooth (`bt/`)**:
  - GENI UART HCI + NVM/TLV patch loader (`Tb376fcBt.{h,cpp}`, `bt_bridge.inc`), Skywalk userspace HCI bridge (`Tb376fcBtSkywalkTransport.{h,c}`, `Tb376fcBtHciBridge.{h,c}`), wideband speech mSBC codec (`Tb376fcBtMsbc.{h,c}`), BLE/Classic HID engine & `IOHIDDevice` registration (`Tb376fcBtEngine.{h,cpp}`, `Tb376fcBtHidService.{h,cpp}`, `Tb376fcBtHidRegistration.cpp`), and Wi-Fi/BT 2.4 GHz coexistence & S2Idle scan pacing (`Tb376fcBtTiming.h`).
  - Hardened SCO/SMP/ACL/HID handling: delayed SCO `NUM_COMPLETED_PKTS` credit-gate resync after auto-bypass, multi-link `SYNC_CONN_COMPLETE` runtime preservation, `SYNC_CONN_CHANGED` mSBC RX accumulator reset, atomic pending SCO codec flags on TX queue overflow, synthetic LE Connection Complete error on rejected deferred `0x2043`, strict LE `PB=0/2` SMP gating (isolating Classic A2DP/gamepad ACL and LE `PB=1` continuation fragments), expanded SC-stripped RPA fallback (`0x05`/`0x0D`), and spec-exact parallel-array `0x13` credit parsing, peer ATT MTU negotiation, and Classic L2CAP disconnect cleanup in `Tb376fcBtEngine`.
  - Loads factory BD_ADDR from calibration/boot-arg when present, falling back to a locally-administered placeholder address.

- **DWC3 USB Device, USB-OTG Host/DRD, DebugLog & CDC-NCM (`usb/`)**:
  - Synopsys DWC3 USB device controller (`Tb376fcDwc3Usb.{h,cpp}`) with QSCRATCH VBUS tracking and S2Idle PHY suspend (`Tb376fcDwc3VbusTrack.h`).
  - Dual-Role USB-OTG / xHCI host driver (`Tb376fcUsbOtg.{h,cpp}`) with SPMI Type-C CC/Rp/Rd observer, UCSI v2 GLINK mux, PC-cable hard-latch safety, HID keyboard/mouse, and USB Mass Storage (BOT) support.
  - Hardened USB-C dock concurrency & recovery: Halted-endpoint `RESET_EP` + `SET_TR_DEQ` recovery on `CC_SPLIT_XACT_ERR (36)` and `CC_TRB_ERR (5)` across control/bulk/HID/mouse-burst paths, mouse-burst unread DMA slot overwrite guard, 64-TRB Event Ring non-match drain, full ADSP UCSI PPM `SET_UOR`/`SET_PDR` handshake with mandatory `ACK_CC_CI`, MSC BOT Reset Recovery on invalid CSW / reserved status (fast-failing on timeout), and ordered DP Alt-Mode teardown before live Pin Assignment C <-> D QMP Combo PHY transitions (in `drivers/display/dp/Tb376fcDpAltMode.cpp`).
  - Lock-free framed USB DebugLog (`Tb376fcUsbDebugLog.{h,cpp}`) supporting `CMD_SWIPE (0x86)` profiles `1..15` and the opt-in `PRF1` binary PerfTrace channel (`CMD_PERF_CTRL 0x8E`: `PRF0`/`PRFR`/`PRFE`/`PRFD`; `CMD_PERF_PULL 0x8F`: `PRFP` streaming `PKT_PERF_DATA 0x0B` chunks with offset resume), alongside CDC-NCM (`en0`, Wi-Fi yield aware) networking (`Tb376fcUsbNcm*.{h,cpp}`).

- **SDHCI microSD Card Reader (`sdcard/`)**:
  - Qualcomm SDCC2 SDHCI controller driver (`Tb376fcSdcard.{h,Core.cpp,Xnu.cpp}`) with hotplug card-detect, SDHC/SDXC block I/O, and S2Idle quiesce/resume.

## Boot Arguments

- `tb376fc-wifi=0|1|2|3`, `tb376fc-wifi-probe=1`, `tb376fc-wifi-ro-probe=1`, `tb376fc-wifi-ps=0..3` — Control WCN7750 bring-up stage and power-save mode.
- `tb376fc-bt=0|1`, `tb376fc-bt-sco=0|1` — Control WCN7750 Bluetooth and HCI SCO routing.
- `tb376fc-otg-host=0|1|2`, `tb376fc-usb-otg=0|1`, `tb376fc-usb-dbg=0|1`, `tb376fc-usb-ncm=0|1` — Control DWC3 USB-OTG host mode (`tb376fc-otg-host=2` enables HID + Mass Storage), framed DebugLog, and CDC-NCM networking.
- `tb376fc-sdcard=0|1|2` — Disable (`0`), read-only (`1`), or read/write (`2`) microSD storage.

## Host ASan + UBSan Unit Tests

From the repository root, run all 16 connectivity ASan+UBSan suites via the unified runner (recommended):

```bash
python3 -B tools/test.py --suite connectivity --suite headers
```

Or invoke individual standalone suites manually (all compile with `-Wall -Wextra -Werror -fsanitize=address,undefined`):

```bash
# 1. Wi-Fi (6 suites)
W=drivers/connectivity/wifi
clang -std=c11 -pedantic -Wall -Wextra -Werror -fsanitize=address,undefined \
  -I$W $W/test_wifi_ps_c11.c -o /tmp/test_wifi_ps_c11 && /tmp/test_wifi_ps_c11
clang -std=c11 -pedantic -Wall -Wextra -Werror -fsanitize=address,undefined \
  -I$W $W/Tb376fcWifiApple80211.c $W/test_wifi_apple80211.c -o /tmp/test_wifi_apple80211 && /tmp/test_wifi_apple80211
# Compile shared Wi-Fi host objects + run test_wifi_ps (18 suites), test_wifi_c11, test_wifi_core, test_wifi_connect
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

# 4. microSD (9 suites)
S=drivers/connectivity/sdcard
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined -I$S $S/Tb376fcSdcardCore.cpp $S/test_sdcard.cpp -o /tmp/test_sdcard && /tmp/test_sdcard
```
