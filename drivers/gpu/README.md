# TB376FC Adreno 825 GPU Kernel Mode Driver (KMD)

This directory contains the freestanding XNU kernel mode driver (`AGXAccelerator` / `IOAcceleratorES` provider), GMU HFI/IFPC power manager, and thermal governor for the **Qualcomm Adreno 825 (Gen8.6.0 / SM8735P)** on the **Lenovo Xiaoxin Pad Pro 13 (TB376FC)**:

- **Kernel Mode Driver (`kmd/`)**:
  - `Tb376fcAdreno825Core.cpp`, `Tb376fcAdreno825Ops.cpp`, `Tb376fcAdreno825Service.cpp`, `Tb376fcAdreno825Internal.h`, `Tb376fcAdreno825Runtime.h`: 3D slice initialization, TZ PAS Zap shader (`PAS_ID=13`), SMMU page-table pool (`ptPool`), LLCC coherence + `VM_WIMG_WCOMB` mapping validation, BoMap overlap/`iova0` guard, and GPU fault recovery.
  - `Tb376fcAdreno825GmuHfi.cpp`, `Tb376fcAdreno825Ifpc.h`: GMU HFI transport, staged GX IFPC, guarded OOB_GPU release (`0x1f994`), Gen8.6.0 `pwrup_reglist`, Mode 2 HFI `opp=0 / bwIdx=0` S2Idle CX slumber & warm-wake restore, camera-active compositor pacing, and multi-tier decoupled CPU/GPU thermal ladder:
    - CPU turbo block: `72.0 C` CPU / `76.0 C` pkg (`78.0 C` during boot turbo), clear `66.0 C` / `70.0 C`.
    - CPU soft cap (`<= t1`): `80.0 C` / clear `75.0 C`; decoupled `cpuSevere` at `83.0 C` / clear `78.0 C`.
    - GPU OPP 11 (`1150 MHz`, `BW 11`) `< 74.0 C` GPU & `< 80.0 C` pkg; OPP 10 (`1100 MHz`, `BW 11`) `< 78.0 C` GPU & `< 82.0 C` pkg.
    - GPU Tier 1 (`<= OPP 8`, `937 MHz`, `BW 11`): `78.0 C` / clear `75.0 C`.
    - GPU Tier 2 (`<= OPP 5`, `688 MHz`, `BW 11` heavy / `BW 7` light): `81.0 C` / clear `78.0 C`.
    - Hard `< 85 C` severe safety cap (`gpuSevere`: `<= OPP 3`, CPU `<= t1`): `83.0 C` / clear `78.0 C`.
  - `Tb376fcAdreno825ScanoutBridge.cpp`, `Tb376fcAdreno825ZapScanout.cpp`, `NativeAdrenoPool.{h,cpp}`: DPU direct-scanout fence/surface bridge and zero-initialized cross-PID-safe GPU memory pool.
- **Userspace Metal Adaptation & Lock Screen Clock Fix (`metal/`)**:
  - `Tb376fcIos27MetalShim.mm`: iPadOS 27 `NativeAdrenoMetal` ObjC++ compatibility shim linked into `NativeAdrenoMetal.bundle` by `tools/build_gpu_addon.py` (also built standalone by `tools/build.py --only gpu-metal-shim`).
  - `Tb376fcLockScreenClockFix.h`: Landscape/portrait adaptive Lock Screen clock normalization across `SpringBoard`, `PosterKit` editor extensions, and `PosterBoard` collections/gallery views.
  - `Tb376fcExternalWallpaperFix.h`: `PaperBoardUI` external display faux-scene snapshot retry fix for `SpringBoard` (`_isSnapshotting` scheduling deadlock recovery).
  - `test_gpu_addon.cpp`: 23-suite host ASan+UBSan verifier covering AdrenoMetal patches (`0001..0016`), Turnip patches (`0001..0004`), `metal2vulkan` coherent fallback, Lock Screen / `PosterBoard` clock math, WindowServer assembly scaling, and external display wallpaper snapshot retries.

## Boot Arguments

- `tb376fc-gpu-ifpc=0|1|2` — Select GMU IFPC & S2Idle CX slumber mode (`2` = full IFPC + HFI `opp=0/bw=0` slumber).
- `tb376fc-gpu-cam-pace=0|1` — Enable/disable camera-active compositor GPU pacing (default `1`).

## Host ASan + UBSan Unit Tests

From the repository root (all 7 standalone suites compile with `-Wall -Wextra -Werror -fsanitize=address,undefined`):

```bash
KMD=drivers/gpu/kmd
TST=drivers/gpu/tests
export ASAN_OPTIONS=detect_leaks=0

# 1. GMU IFPC, CX Slumber, Multi-Tier Thermal Ladder, Tier-2 BW11 & CamPace (100x+50x soak)
clang++ -std=c++17 -O2 -pthread -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DTB376FC_A825_HOST_TEST=1 -I$KMD $TST/test_gpu_ifpc.cpp -o /tmp/test_gpu_ifpc && /tmp/test_gpu_ifpc

# 2. SMMU Page-Table Pool (50,000 cycles)
clang++ -std=c++17 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DTB376FC_A825_HOST_TEST=1 -I$KMD $TST/test_gpu_ptpool.cpp $KMD/Tb376fcAdreno825Core.cpp -o /tmp/test_gpu_ptpool && /tmp/test_gpu_ptpool

# 3. NativeAdrenoPool 100% Zero-Init & Cross-PID Security
clang++ -std=c++17 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -I$TST/host_inc -I$KMD $TST/test_gpu_pool.cpp $KMD/NativeAdrenoPool.cpp -o /tmp/test_gpu_pool && /tmp/test_gpu_pool

# 4. Governor + EPSS LUT + TSENS v2.8.0
clang++ -std=c++17 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DTB376FC_A825_HOST_TEST=1 -I$KMD $TST/test_gpu_thermal_gov.cpp $KMD/Tb376fcAdreno825Core.cpp -o /tmp/test_gpu_thermal_gov && /tmp/test_gpu_thermal_gov

# 5. LLCC Coherence, RangeAlign & PMAP WIMG
clang++ -std=c++17 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DTB376FC_A825_HOST_TEST=1 -I$KMD $TST/test_gpu_coherence.cpp $KMD/Tb376fcAdreno825Core.cpp -o /tmp/test_gpu_coherence && /tmp/test_gpu_coherence

# 6. BoMap Overlap, iova0 Reject & Fault-Recovery Guard
clang++ -std=c++17 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DTB376FC_A825_HOST_TEST=1 -I$KMD $TST/test_gpu_guard.cpp $KMD/Tb376fcAdreno825ZapScanout.cpp -o /tmp/test_gpu_guard && /tmp/test_gpu_guard

# 7. AdrenoMetal, Turnip, metal2vulkan & Lock Screen / External Wallpaper Addon Verifier (23 suites)
clang++ -std=c++17 -O2 -pthread -Wall -Wextra -Werror -fsanitize=address,undefined \
  -Idrivers/gpu/metal drivers/gpu/metal/test_gpu_addon.cpp -o /tmp/test_gpu_addon && /tmp/test_gpu_addon
```
