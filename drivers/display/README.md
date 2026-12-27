# TB376FC Display Drivers (120 Hz ProMotion DPU & DisplayPort Alt-Mode)

This directory contains the freestanding XNU internal display, frame-pacing, backlight service, and USB-C DisplayPort Alt-Mode / DP Audio drivers for the **Lenovo Xiaoxin Pad Pro 13 (TB376FC / Qualcomm SM8735P / DPU 12.0.3)**.

## Internal 120 Hz ProMotion DPU Display (`dpu/`)

- **Direct-Scanout Framebuffer & `IOMobileFramebuffer` Bridge (`NativeLegacyDisplay.cpp`, `Tb376fcDpuDisplay.{h,cpp}`, `OriginalLegacyFramebufferABI.h`, `surface_addresses.S`, `surface_bindings.S`)**:
  - Single-layer direct-scanout bridge with early-retire scanout pin (`tb376fc-dpu-early=1` default, self-checked at start with automatic fallback on failure) paired with the fail-closed `shown_surf`-IOVA-aware KMD DPU VBlank latch guard (`tb376fc_a825_set_dpu_latch_pending`, preventing mid-scanout front-buffer overwrites under zero-copy in-place linear RT rendering while preserving zero-wait 120 Hz pipelining on 3rd-buffer/offscreen submits) and `IOMobileFramebuffer` `doSwapInfoNotify` VBlank presentation feedback (`tb376fc-disp-sync=1` default, paired with userspace `AppleInternalDisplay` 2-quanta `DisplayTimings` alignment and `SpringBoard` `CAPresentationModifierGroup` Phase-1 / shared-memory flip synchronization in `drivers/gpu/metal/`).
  - **Coherent Scanout Notification & Optional LLCC Mode**: By default (`tb376fc-dpu-llcc=0`), `NativeLegacyDisplay.cpp` maps scanout pages NC/OSH (`0x6c7`) and notifies the Adreno KMD via `tb376fc_a825_mark_dpu_scanout_pa(pa0)` so direct-scanout surfaces downgrade once to NC/OSH with `hasCacheable=false` (eliminating redundant `0x7102` host D-cache cleans while preventing DPU snoops of stale CPU cache lines on LLCC-only GPU writes). Opt-in `tb376fc-dpu-llcc=1|2` switches to `tb376fc_a825_mark_dpu_scanout_llcc_pa(pa0)` and Stage-1 WBWA/ISH mapping.
  - **`IOMFBNumLayers` (`MaxNumLayers = 1`) / `IOSurfaceAccelerator` Architecture**: The display advertises `MaxNumLayers = 1` because iPadOS CoreAnimation routes detached full-screen/overlay layers through `IOSurfaceAccelerator` (which does not exist on SM8735P DPU, causing `backboardd` to abort on creation failure). All multi-layer composition therefore executes on the GPU in `backboardd` and scans out as a single direct-scanout surface.
- **Blur-Safe Per-Surface Pacing & Slop-Safe Latch Scheduling (`Tb376fcDispPacing.h`)**:
  - Multi-pass blur-safe per-surface write-fence selection (`NativeAdrenoSurfaceFenceInfo` / `Tb376fcDispSwapFenceState`) with late-pass promotion and fail-closed global fallback on GPU recovery.
  - **XNU `>>3` Timer-Slop Pre-Compensation & Rollover Guard in `armLatchTimer`**: XNU `thread_call_enter_delayed` adds `min(delay >> 3, 1000 us)` (+12.5%, capped at 1 ms) coalescing slop. `tb376fcDispCompensateTimerSlopUs()` pre-compensates coarse sleep deadlines (`(budget * 8) / 9` below 9 ms; `budget - 1000 us` at or above 9 ms) and `armLatchTimer()` requires `f == latchPreFrame` before coarse sleep so latch wakeups land cleanly before VBlank without frame-boundary rollover or line `>= 80` overshoots.
- **ProMotion, Power, Color & Diagnostics**:
  - Adaptive 60/120 Hz ProMotion refresh scheduler with immediate first-touch `60/30 -> 120 Hz` ramp inside `latchTick()` before `kickSwapQueue()` (triggered via an `IOInterruptEventSource` wakeup from `tb376fc_promo_request_boost()` on `Tb376fcNovatekTouch.cpp` finger-down when `tb376fc_dfps_active_hz < 120`), stylus boost, PLL tracking, and VBlank underrun guard (`Tb376fcProMotion.h`).
  - Dual-DSI ULPS sleep/wake power sequencing (`Tb376fcDispUlps.h`), linear color pipeline (`UCSC_IGC + PCC + GC_HPM`, `Tb376fcDpuPcc.h`), DPU LLCC/VBIF stage-1 caching (`Tb376fcDpuLlcc.h`), opt-in hardware QSEED4 (`rev 0x3004`) split-LM internal render scaling (`Tb376fcDpuScaler.h`, `tb376fc-dpu-scale=0|1|2`: `0` native `3504x2190` default, `1` `2560x1600`, `2` `2880x1800`), backlight service + soft wake ramp (`Tb376fcBacklightService.cpp`, `Tb376fcDisplayCore.h`), and optional lossless `FBCAP001` capture codec (`fbcap_codec.h`).

## USB-C DisplayPort Alt-Mode & DP Audio (`dp/`)

- **External Display Controller (`Tb376fcDpAltMode.{h,cpp}`)**:
  - QMP v420 Combo PHY + 4 nm DP PLL + AUX retry + **EDID 1.4 / CEA-861 / DisplayID** parser (including DisplayID high-refresh timing blocks and distinct RFC 4122 v5 UUID generation).
  - HBR3 -> HBR2 -> HBR -> RBR link training accounting for VESA DP 1.4 `-0.5%` SSC downspread margin.
  - **DPU Dual-LM Clock Scaling**: External pipeline (`CTL_1` / `DMA_0..1` / `LM_2..3` / `MERGE_3D_1` / `INTF_0`) automatically selects dual Layer Mixers whenever width `> 2560` or pixel clock `> 450 MHz` (75% of 600 MHz `NOM_L1` `MDP_CLK`), cleanly disabling `MERGE_3D_1` on dual-to-single transitions.
  - **Gated High-Refresh Policy (`tb376fc-dp-max-hz`)**: Defaults to `0` (60 Hz ceiling until live-verified on external high-refresh monitors); opt-in `60..240` raises the refresh ceiling within link and DPU clock budgets.
  - **External LLCC Scanout Parity & Disconnect Guard**: Calls weak `tb376fc_a825_mark_dpu_scanout_llcc_pa(firstPa)` on external scanout buffers when `tb376fc-dpu-llcc=1` and guards `onHotplugDisconnect()` / `hotPlug_notify(0)` with `preDisconnected` to prevent duplicate disconnect notifications.
- **DP Audio (`Tb376fcDpAudio.cpp`)**:
  - ADSP SPF DP playback graph (`0x2005` / `0x434d`) multiplexed over `Tb376fcAudio`'s GPR/SMMU bridge, `sde_dp` Audio SDP packetizer, and `IOAudio2Device` Thunderbolt/DisplayPort output ladder (`'thun'` default with real `HardwareVolumeControl` + Control Center slider).

## Boot Arguments

- `tb376fc-dfps=60|120` — Select internal display refresh rate / ProMotion policy.
- `tb376fc-dpu-early=0|1|2|3` — Select swap-retirement policy (`1` = default post-GPU early-retire paired with KMD `shown_surf` VBlank latch guard; `0` = strict post-latch; `2|3` = opt-in pre-GPU early modes).
- `tb376fc-dpu-latch-guard=0|1` — Enable/disable KMD `shown_surf`-IOVA-aware VBlank latch guard (default `1`).
- `tb376fc-disp-sync=0|1|2|3` — Client-server `DisplayTimings` 2-quanta frame-target alignment, `SpringBoard` `CAPresentationModifierGroup` Phase-1 / shared-memory flip synchronization, and `IOMobileFramebuffer` `doSwapInfoNotify` presentation feedback (`1` = default synchronizer; `0` = off; `2|3` = optional FrameInfo feedback modes).
- `tb376fc-dpu-llcc=0|1|2` — Select DPU scanout cache policy (`0` = coherent NC/OSH default with one-time KMD NC downgrade; `1|2` = opt-in DPU Stage-1 WBWA/ISH + LLCC scanout marking).
- `tb376fc-dpu-scale=0|1|2` — Select internal render resolution / QSEED4 hardware scaling (`0` = native `3504x2190` default; `1` = `2560x1600`; `2` = `2880x1800`).
- `tb376fc-dp=0|1|2|3` — Control DisplayPort Alt-Mode bring-up and external display activation (`0` = inert default).
- `tb376fc-dp-max-hz=0|60..240` — Gated external DP refresh-rate ceiling (`0` = 60 Hz default).
- `tb376fc-dp-audio=0|1|2` — Control DisplayPort audio (`0` = off, `2` = active `IOAudio2Device` output).
- `tb376fc-fbcap=0|1` — Optional read-only lossless framebuffer diagnostic capture.

## Host ASan + UBSan Unit Tests

Run all 9 display suites via the unified test runner:

```bash
python3 -B tools/test.py --suite display
```

Or compile and execute individual suites standalone (all compile with `-Wall -Wextra -Werror -fsanitize=address,undefined`):

```bash
DPU=drivers/display/dpu
DP=drivers/display/dp
USB=drivers/connectivity/usb

# 1. DPU per-surface fence pacing, LLCC notify & slop-safe latch scheduling (11 suites)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -I$DPU $DPU/test_dpu_pacing.cpp -o /tmp/test_dpu_pacing && /tmp/test_dpu_pacing

# 2. DPU QSEED4 split-LM hardware scaler (4 suites)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -I$DPU $DPU/test_dpu_scaler.cpp -o /tmp/test_dpu_scaler && /tmp/test_dpu_scaler

# 3. DPU linear color pipeline (UCSC_IGC + PCC + GC_HPM)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -I$DPU $DPU/test_dpu_pcc.cpp -o /tmp/test_dpu_pcc && /tmp/test_dpu_pcc

# 4. Dual-DSI ULPS sleep/wake (6 suites)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -I$DPU $DPU/test_disp_ulps.cpp -o /tmp/test_disp_ulps && /tmp/test_disp_ulps

# 5. Adaptive 120 Hz ProMotion, VBlank guard, touch boost & 2-stage latch timer (20 tests)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -I$DPU $DPU/test_promotion.cpp -o /tmp/test_promotion && /tmp/test_promotion

# 6. Backlight wake soft-ramp (4 suites)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -I$DPU $DPU/test_bl_wake_ramp.cpp -o /tmp/test_bl_wake_ramp && /tmp/test_bl_wake_ramp

# 7. DPU LLCC & VBIF Stage-1 cache policy (4 suites)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -I$DPU $DPU/test_dpu_llcc.cpp -o /tmp/test_dpu_llcc && /tmp/test_dpu_llcc

# 8. DP Alt-Mode external display, DisplayID, dual-LM clock scaling & DP Audio (15 suites)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DTB376FC_DP_HOST_TEST=1 -I$DP -I$USB -Idrivers/common \
  $DP/Tb376fcDpAltMode.cpp $DP/Tb376fcDpAudio.cpp $DP/test_dp_ext.cpp \
  -o /tmp/test_dp_ext && /tmp/test_dp_ext

# 9. USB-OTG + DP Alt-Mode integrated suite (12 suites)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DTB376FC_OTG_HOST_TEST=1 -DTB376FC_DP_HOST_TEST=1 -I$DP -I$USB -Idrivers/common \
  $USB/Tb376fcUsbOtg.cpp $DP/Tb376fcDpAltMode.cpp $DP/test_usb_dp.cpp \
  -o /tmp/test_usb_dp && /tmp/test_usb_dp
```
