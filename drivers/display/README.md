# TB376FC Display Drivers (120 Hz ProMotion DPU & DisplayPort Alt-Mode)

This directory contains the freestanding XNU display, backlight service, and USB-C DisplayPort Alt-Mode / DP Audio drivers for the **Lenovo Xiaoxin Pad Pro 13 (TB376FC / Qualcomm SM8735P / DPU 12.0.3)**:

- **Internal 120 Hz ProMotion DPU Display (`dpu/`)**:
  - Direct-scanout framebuffer & `IOMobileFramebuffer` bridge (`NativeLegacyDisplay.cpp`, `Tb376fcDpuDisplay.{h,cpp}`, `OriginalLegacyFramebufferABI.h`, `surface_addresses.S`, `surface_bindings.S`).
  - Adaptive 60/120 Hz ProMotion refresh scheduler with stylus boost, PLL tracking, and VBlank underrun guard (`Tb376fcProMotion.h`).
  - Dual-DSI ULPS sleep/wake power sequencing (`Tb376fcDispUlps.h`), linear color pipeline (`UCSC_IGC + PCC + GC_HPM`, `Tb376fcDpuPcc.h`), DPU LLCC/VBIF stage-1 caching (`Tb376fcDpuLlcc.h`), backlight service + soft wake ramp (`Tb376fcBacklightService.cpp`, `Tb376fcDisplayCore.h`), and optional framebuffer capture codec (`fbcap_codec.h`).

- **USB-C DisplayPort Alt-Mode & DP Audio (`dp/`)**:
  - QMP v420 Combo PHY + 4 nm DP PLL + AUX retry/EDID CTA-861 parser + HBR3->HBR2->HBR->RBR link training + DPU11 external display pipeline (`CTL_1` / `DMA_0..1` / `LM_2..3` / `INTF_0`, `Tb376fcDpAltMode.{h,cpp}`).
  - DP Audio (`Tb376fcDpAudio.cpp`): ADSP SPF DP playback graph (`0x2005` / `0x434d`) multiplexed over `Tb376fcAudio`'s GPR/SMMU bridge, `sde_dp` Audio SDP packetizer, and `IOAudio2Device` Thunderbolt/DisplayPort output ladder (`'thun'` default with real `HardwareVolumeControl` + Control Center slider).

## Boot Arguments

- `tb376fc-dfps=60|120` — Select internal display refresh rate / ProMotion policy.
- `tb376fc-dp=0|1|2|3` — Control DisplayPort Alt-Mode bring-up and external display activation.
- `tb376fc-dp-audio=0|1|2` — Control DisplayPort audio (`0`=off, `2`=active `IOAudio2Device` output).
- `tb376fc-fbcap=0|1` — Optional read-only framebuffer diagnostic capture.

## Host ASan + UBSan Unit Tests

From the repository root (all 7 standalone suites compile with `-Wall -Wextra -Werror -fsanitize=address,undefined`):

```bash
DPU=drivers/display/dpu
DP=drivers/display/dp
USB=drivers/connectivity/usb

# 1. DPU linear color pipeline (UCSC_IGC + PCC + GC_HPM)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -I$DPU $DPU/test_dpu_pcc.cpp -o /tmp/test_dpu_pcc && /tmp/test_dpu_pcc

# 2. Dual-DSI ULPS sleep/wake (6 suites)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -I$DPU $DPU/test_disp_ulps.cpp -o /tmp/test_disp_ulps && /tmp/test_disp_ulps

# 3. Adaptive 120 Hz ProMotion, VBlank guard & 2-stage latch timer (17 tests)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -I$DPU $DPU/test_promotion.cpp -o /tmp/test_promotion && /tmp/test_promotion

# 4. Backlight wake soft-ramp (4 suites)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -I$DPU $DPU/test_bl_wake_ramp.cpp -o /tmp/test_bl_wake_ramp && /tmp/test_bl_wake_ramp

# 5. DPU LLCC & VBIF Stage-1 cache policy (4 suites)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -I$DPU $DPU/test_dpu_llcc.cpp -o /tmp/test_dpu_llcc && /tmp/test_dpu_llcc

# 6. DP Alt-Mode external display & DP Audio (11 suites)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DTB376FC_DP_HOST_TEST=1 -I$DP -I$USB -Idrivers/common \
  $DP/Tb376fcDpAltMode.cpp $DP/Tb376fcDpAudio.cpp $DP/test_dp_ext.cpp \
  -o /tmp/test_dp_ext && /tmp/test_dp_ext

# 7. USB-OTG + DP Alt-Mode integrated suite (10 suites)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DTB376FC_OTG_HOST_TEST=1 -DTB376FC_DP_HOST_TEST=1 -I$DP -I$USB -Idrivers/common \
  $USB/Tb376fcUsbOtg.cpp $DP/Tb376fcDpAltMode.cpp $DP/test_usb_dp.cpp \
  -o /tmp/test_usb_dp && /tmp/test_usb_dp
```
