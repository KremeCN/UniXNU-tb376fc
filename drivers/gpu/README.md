# TB376FC Adreno 825 GPU Kernel Mode Driver (KMD) & Userspace Stack

This directory contains the freestanding XNU kernel mode driver (`AGXAccelerator` / `IOAcceleratorES` provider), dependency-preserving software priority scheduler, GMU HFI/IFPC power manager, 120 Hz DCVS thermal governor, zero-initialized GPU memory pool, and userspace Metal adaptation layer for the **Qualcomm Adreno 825 (Gen8.6.0 / SM8735P)** on the **Lenovo Xiaoxin Pad Pro 13 (TB376FC)**.

## Kernel Mode Driver (`kmd/`)

- **Core Device, SMMU & Memory Safety (`Tb376fcAdreno825Core.cpp`, `Tb376fcAdreno825Ops.cpp`, `Tb376fcAdreno825Service.cpp`, `Tb376fcAdreno825Internal.h`, `Tb376fcAdreno825Runtime.h`)**:
  - 3D slice initialization, TrustZone PAS Zap shader (`PAS_ID=13`), SMMU page-table pool (`ptPool`), LLCC coherence + `VM_WIMG_WCOMB` mapping validation, `BoMap` overlap/`iova0` guard, and bounded GPU fault recovery.
  - **Coherent NC/OSH Scanout Marker & Optional LLCC Mode (`tb376fc_a825_mark_dpu_scanout_pa`, `tb376fc_a825_mark_dpu_scanout_llcc_pa`)**: By default (`tb376fc-dpu-llcc=0`), `NativeLegacyDisplay.cpp` calls `tb376fc_a825_mark_dpu_scanout_pa(pa0)` so direct-scanout surfaces downgrade once to Normal-NC/OSH (`hasCacheable=false`), eliminating redundant `0x7102` host `dc civac` flushes without DPU snoops of stale CPU cache lines. Opt-in `tb376fc-dpu-llcc=1|2` uses `tb376fc_a825_mark_dpu_scanout_llcc_pa(pa0)` with Stage-1 WBWA-LLCC (`attrIdx=2`) dominance.
  - **Front-Buffer VBlank Latch Guard (`tb376fc_a825_set_dpu_latch_pending`)**: Zero-allocation fail-closed Gen8 PM4 IB1/IB2 streaming scanner (`Tb376fcA825Pm4ScanCtx`, default `tb376fc-dpu-latch-guard=1`) that holds only GPU submits referencing the actively scanning `shown_surf` IOVA range until hardware DPU VBlank latch completes (with `12 ms` timeout safety release), preventing mid-scanout in-place linear RT overwrites while preserving zero-wait 120 Hz pipelining on 3rd-buffer and offscreen work.
- **Dependency-Preserving Software Priority Scheduler (`Tb376fcAdreno825Scheduler.h`)**:
  - Always-on balanced mode (`kA825SchedModeBalanced`) on single ringbuffer RB0 with 5 priority tiers (`Compositor` > `InteractiveFg` > `RealtimeMedia` > `Normal` > `Background`).
  - Preserves strict per-`(clientId, queueId)` FIFO ordering, applies transitive priority inheritance on fence/surface waits (preventing priority inversion and deadlock), bounds non-compositor RB0 inflight depth (`maxTotalInflight=6`, `maxCompInflight=4`, `maxFgInflight=2`, `maxNormalInflight=2`, `maxBgInflight=1`), enforces anti-starvation aging (`4 ms`/tier, `16 ms` hard promotion), and uses wrap-safe 32-bit modular fence arithmetic.
  - Emits zero-overhead opt-in `PerfTrace` submit, lock-wait, RB-write, GPU-exec, and fence-IRQ hooks when `tb376fc-perf-trace=1` is enabled in diagnostic builds.
- **120 Hz GPU DCVS, GMU HFI/IFPC & Multi-Tier Thermal Ladder (`Tb376fcAdreno825GmuHfi.cpp`, `Tb376fcAdreno825Ifpc.h`)**:
  - GMU HFI transport, staged GX IFPC, guarded `OOB_GPU` release (`0x1f994`), Gen8.6.0 `pwrup_reglist`, Mode 2 HFI `opp=0 / bwIdx=0` S2Idle CX slumber & warm-wake restore, and camera-active compositor pacing.
  - Always-on 120 Hz (`8333 us` budget) interactive DCVS responsiveness policy: `2200 / 3200 / 5400 us` OPP `8 / 10 / 11` thresholds, multi-submit rolling frame-busy accumulation (`recentGpuSumUs`), immediate cool active-touch OPP 10 (`1100 MHz`, `BW 11`) floor with `250 ms` post-lift inertia (and OPP 8 floor in fallback governor), `1000 ms` active anti-oscillation hold, steady warm `BW 11` hold (preventing `BW 11 <-> BW 7` HFI vote storms), exact thermal OPP ceiling packing in `gA825.thermalCapped[31:24]` (`+0 B __DATA`) for zero-spam submit/IRQ wake gating, and unconditional `>= 500 ms` idle cool-down + S2Idle park.
  - Multi-tier decoupled CPU/GPU thermal ladder using shared `kA825OppTable[12]` hardware OPP entries (daily `79 C` cap, `>= 2.5 C` hysteresis on every step):
    - CPU turbo block: `66.0 C` CPU / `70.0 C` pkg (`74.0 C` during boot turbo), clear `61.0 C` / `65.0 C`.
    - CPU soft cap (`<= t1`): `75.0 C` / clear `70.0 C`; decoupled `cpuSevere` at `79.0 C` / clear `74.0 C`.
    - GPU OPP 11 (`1150 MHz`, `vlvl 0x1b0`, `BW 11`) `< 69.0 C` GPU & `< 75.0 C` pkg; OPP 10 (`1100 MHz`, `vlvl 0x1a0`, `BW 11`) `< 73.0 C` GPU & `< 77.0 C` pkg.
    - GPU Tier 1 (`<= OPP 8`, `937 MHz`, `vlvl 0x180`, `BW 11`): `73.0 C` / clear `70.0 C`.
    - GPU Tier 1b (`<= OPP 7`, `873 MHz`, `vlvl 0x140`, `BW 11`): `74.5 C` / clear `72.0 C` (`74.0 C` under `cpuSevere`).
    - GPU Tier 2 (`<= OPP 6`, `763 MHz`, `vlvl 0x100`, `BW 11` heavy / `BW 7` sustained light): `76.0 C` / clear `73.5 C` (`75.5 C` under `cpuSevere`).
    - GPU Tier 2b (`<= OPP 5`, `688 MHz`, `vlvl 0x0e0`, `BW 11` pre-severe cushion): `77.5 C` / clear `75.0 C` (`77.0 C` under `cpuSevere`).
    - Daily severe safety cap (`gpuSevere`: `<= OPP 3`, `510 MHz`, `vlvl 0x080`, `BW 6`, CPU `<= t1`): `79.0 C` / clear `74.0 C`.
- **Scanout Bridge & Utility-Priority Touch-Deferred GPU Pool (`Tb376fcAdreno825ScanoutBridge.cpp`, `Tb376fcAdreno825ZapScanout.cpp`, `NativeAdrenoPool.{h,cpp}`)**:
  - Direct-scanout fence/surface bridge and zero-initialized cross-PID-safe GPU memory pool (`NativeAdrenoPoolAllocateForOwner` unconditionally zeroes any un-scrubbed page on demand).
  - Background pool scrubber (`a825PoolScrubberEntry`) runs at XNU `BASEPRI_UTILITY` (`pri=20`, `TH_BUCKET_SHARE_UT`) via `kernel_thread_start_priority` so it never preempts foreground UI (`46-47`) or default user threads (`31`).
  - Pure-core `tb376fcA825PlanScrubAction()` pauses cold-DRAM pre-zeroing and non-emergency scrubbing while touch is active or within `500 ms` post-touch-up whenever clean free pool `>= 128 MiB` (using a dedicated deferral sleep event to avoid BO-free wakeup storms), runs emergency Pass 1 scrubbing strictly up to `128 MiB` with `2 ms` batch yields if clean free drops below watermark (preserving `0 MiB` alloc-time sync zeroing), yields `2 ms` and defers cold pre-zero while GPU is busy outside touch, and skips `gA825.lock` overflow checks when `ovfCount == 0`.

## Userspace Metal Adaptation & Vulkan/Turnip Stack (`metal/`, `patches/`)

- **ObjC++ Shim & Sync/UI Helpers (`metal/`)**:
  - `Tb376fcIos27MetalShim.mm`: iPadOS 27 `NativeAdrenoMetal` ObjC++ compatibility shim linked into `NativeAdrenoMetal.bundle` by `tools/build_gpu_addon.py` (also built standalone by `tools/build.py --only gpu-metal-shim`).
  - `Tb376fcMetalSyncPolicy.h`: Pure-C++ RB0-ordered `waitUntilScheduled` sync classifier used by Metal patch `0017`.
  - `Tb376fcLockScreenClockFix.h`: Landscape/portrait adaptive Lock Screen clock normalization across `SpringBoard`, `PosterKit`, and `PosterBoard`.
  - `Tb376fcExternalWallpaperFix.h`: `PaperBoardUI` external display faux-scene snapshot retry fix for `SpringBoard` (`_isSnapshotting` scheduling deadlock recovery).
  - `Tb376fcBackdropOpt.h`: Client-server display timing & presentation modifier synchronizer (`tb376fc-disp-sync=1` default, `quartzcore_linked=False`): reconciles `AppleInternalDisplay` `DisplayTimings` to a 2-quanta horizon in `backboardd` and aligns `SpringBoard` `CAPresentationModifierGroup` flushes with `CATransaction` Phase-1 commits and cross-process `CARenderServer` `CA::Render::Shmem` slot flips, plus opt-in `tb376fc-backdrop-opt` helpers (default `0`).
  - `Tb376fcMetalHotPath.h`, `Tb376fcMetalPerfTrace.h`, `Tb376fcTurnipCcOptPolicy.h`: Lock-free device/caller/texture caches, inline `TbMetalOwnerTable` / `TbMetalSurfaceList`, opt-in `0x7104` `PRF1` userspace trace packing, and Turnip autotune policy helpers.
  - `test_gpu_addon.cpp`: 25-suite host ASan+UBSan verifier covering AdrenoMetal patches (`0001..0022`), Turnip patches (`0001..0011`), `metal2vulkan` patches (`0001..0004`), Lock Screen / `PosterBoard` clock math, WindowServer assembly scaling, external wallpaper retries, Metal sync policy, and encoder bind-cache dedup (paired with `test_metal_perf_trace`, `test_metal_hot_path`, `test_backdrop_opt`, `test_turnip_cc_opt`, `test_turnip_exact_height`, and `test_tu_tiling_cache`).
- **Metal Bridge & Frontend Tuning (`patches/adreno-metal/0017..0022`)**:
  - `0017`: RB0-ordered `waitUntilScheduled` sync policy (`Tb376fcMetalSyncPolicy.h`), RenderServer scanout seed-bump skip, cacheable-surface seed-skip & post-GPU seed advance, `didModifyRange:` sub-range D-cache cleaning, and atomic `NBBuffer` cache-kind tracking.
  - `0018`: Per-encoder `TbMetalEncoderBindCache` resource/state dedup, trivially-destructible `encodeLaterPinned` closures, `skipDraw`/`endEncoding` fast paths, 48-entry pass-level `EncodeBatch` flush with async RenderServer encoding enabled by default (`m2v-inline-encode=1` rollback), bounded Mach RT adoption retry, Rust `EncoderDepCache` + `FastU64Hasher` + single-lock dependency batching, and frontend hot-path Mach-trap / ARC scrub (journal/trace/diag gating on `NBCost::now()`/`threadCpuUs()`/`traceNote()`, `128`-entry / `288 MiB` RenderServer `gHeldImports` cap with fast cache hits and 75% watermark trim throttling via `tbMetalShouldTrimHeldImports()`, deferred `nmb_buffer_imported_alias()` FFI in `flushSurfacesTb()`, `@package NBEncoder->_commandBuffer`, `256`-slot `OwnMemo`, and pre-`isKindOfClass:` state dedup).
  - `0019..0022`: Zero-prod-overhead opt-in `0x7104` userspace `PRF1` trace with sticky Lean (`PRFL`) pause, CB-level `THREAD_EXTENDED_INFO` vs wall/preemption split, and 2-trap batch accounting (`0019`); compositor offscreen CB pipelining and burst `EncodeThread` drain (`0020`); default `TU_AUTOTUNE_ALGO=bandwidth` + coupled exact-height linear RT GMEM enablement (`0021`); lock-free per-CB `TbMetalPendingBatch`, lock-free device/caller/texture caches, inline `TbMetalSurfaceList` + batched 16-entry `TbMetalDeferredKeepBatch`, zero-ARC single-color fast encoder creation + direct `@package` ivars, direct commit-done wakeup (`encodeWaitSubmitDone`), lifetime-immutable `_tbPurgeFixed`, 512-slot inline `TbMetalOwnerTable`, 16-slot TLS encoder magazine, 2-slot MRU `EncodeBatch::pin()`, and busy-coalescing `encodeFlush()` (`0022`).
- **Metal2Vulkan Runtime (`patches/metal2vulkan/0001..0004`)**:
  - `0001`: Coherent WC `HOST_VISIBLE | HOST_COHERENT` shared-memory fallback.
  - `0002..0004`: Full-overwrite linked-heap no-split CB folding (`vkCmdBufs` P95 `9 -> 3`), boxed queue-recycled `PendingBackBarriers` in-place inter-pass barrier merging, and queue-recycled `RenderScratch` + boxed `DeferredRendering`/`RenderScratch` (keeping `NmbEncoder` at `6,736 B` below the `8 KiB` allocator cliff) with hoisted pass-fusion body-safety checks.
- **Turnip A825 Policy, CCU/Reap, Exact-Height GMEM & CPU Hot-Path (`patches/turnip/0002, 0005..0011`)**:
  - `0002`: Adreno 825 hardware parameters (Color CCU `EIGHTH` yielding `1,440 KiB` zero-overlap usable GMEM), SMMU alignment hardening, single-reap `darwin_bo_finish()`, and wrap-safe 32-bit monotonic FIFO fence pruning in `darwin_reap_locked()`.
  - `0005`: Deferred `StoreDontCare` demotion (`tu_darwin_set_renderpass_store_dontcare`), NoBin tile-reexecution GMEM/SYSMEM autotune policy (`tu_gmem_policy.h`), O(1) single-attachment GMEM config, Adreno 825 `TU_GMEM_LAYOUT_AVOID_CCU` Depth-CCU clamp, O(1) `FULL` -> `AVOID_CCU` tiling reuse, NoBin 32-pipe VSC setup skip, and always-on lock-free render-pass telemetry (`tu_render_pass_cost_stats`).
  - `0006`: Mode-aware `backboardd` BO cache (`256 MiB / 5s` GMEM, `192 MiB / 3s` SYSMEM, `24 MiB / 1s` clients) and cache-UUID-isolated Adreno 825 FP16 FTZ relaxation + vector fragment-output `mediump` lowering (`tu_nir_lower_mediump_vec_frag_outputs`, `tu_darwin_shader_tuning_mask`).
  - `0007..0011`: Batched per-CB `RENDER_PASS_STATS`, 19.2 MHz `RENDER_PASS_GPU_SPAN` V2, causal `EVT_METAL_CB_FENCE_BIND` & static IR3 `EVT_SHADER_META` (`0007`); fragment-hash + draw-BW 256-slot autotune prior table with refined draw buckets, small-scissor flag, symmetric `stride=4` + large-linear regime-shift fast-adapt breakout, UCHE dirty tracking, A8xx WFI/CCU-clean elision & clear-only tile fast path (`0008`); exact-height linear RT GMEM with `3520x96` `1x23` wide horizontal-stripe tiling, 2-scanline bottom-strip split, Color CCU invalidation after GMEM stores, A8xx `load_3d_blit` WFI & native `tu7_generic_clear_attachment` GMEM clears (`0009`); 1.5x linear SYSMEM RMW bandwidth weighting (`0010`); lazy `patchpoints_ctx`, 16-entry per-CB `tb_tiling_cache`, deferred `tu_choose_gmem_layout()`, ABI-preserving lock-free 16-slot `tu_framebuffer` recycle pool, dirty-MRT & color-only LRZ/ZS elision, lazy dynamic/legacy input-attachment draw states & redundant-bind fast path (`0011`).

## Gen8.6.0 Architecture Defaults (`tum=n` & Single-RB SW Scheduling)

- **Why single-RB0 software scheduling remains default (no multi-RB HW preemption)**: Adreno 825 (Gen8.6.0) hardware preemption requires full `CP_SET_PSEUDO_REGISTER` / `CP_CONTEXT_SWITCH_CNTL` save/restore buffers, GMU preemption context records, and per-ring SMMU TTBR0 / `VSC` state isolation. Unvalidated multi-RB HW preemption on Gen8.6.0 hangs the command processor and corrupts context state, whereas single-RB0 software priority scheduling (`Tb376fcAdreno825Scheduler.h`) bounds non-compositor inflight depth with strict per-queue FIFO and priority inheritance at zero hang/fault risk.
- **Why GMEM-NoBin (`tum=n`) remains default (no HW visibility binning)**: In this Mesa Turnip baseline, Gen8.6.0 hardware visibility binning fails due to globally disabled concurrent binning (`TU_DEBUG_NO_CONCURRENT_BINNING`), broken BR readback of `VSC_CHANNEL_VISIBILITY(0)` (`0x0c38` returning `0`, causing `CP_COND_REG_EXEC` to drop valid UI tiles/icons), and A6xx-only VSC overflow registers (`0x0c58`/`0x0c78`) emitted in the binning pass. Pairing `tum=n` with `0004` scissor-tile culling and `0005` NoBin GMEM/SYSMEM autotuning routes 1–4 draw fullscreen blur/composite passes straight to SYSMEM while preserving full UBWC 5.0 compression.

## Boot Arguments

- `tum=n` — Keep Turnip GMEM-NoBin mode active (required default on Gen8.6.0).
- `tb376fc-gpu-ifpc=0|1|2` — Select GMU IFPC & S2Idle CX slumber mode (`2` = full IFPC + HFI `opp=0/bw=0` slumber).
- `tb376fc-dpu-latch-guard=0|1` — Enable/disable `shown_surf`-IOVA-aware KMD DPU VBlank latch guard (default `1`).
- `tb376fc-disp-sync=0|1|2|3` — Enable/disable 2-quanta `DisplayTimings` & `SpringBoard` presentation-modifier synchronization (default `1`).
- `tb376fc-gpu-cam-pace=0|1` — Enable/disable camera-active compositor GPU pacing (default `1`).
- `tb376fc-pool-defer=0|1` — Defer cold-DRAM background pool pre-zeroing until post-SpringBoard (default `1`).
- `m2v-inline-encode=1` — Optional rollback override to force synchronous RenderServer Metal encoding (default is async).

## Host ASan + UBSan Unit Tests

Run all 15 GPU suites directly via the unified test runner:

```bash
python3 -B tools/test.py --suite gpu
```

Or compile and execute individual suites standalone (all compile with `-Wall -Wextra -Werror -fsanitize=address,undefined`):

```bash
KMD=drivers/gpu/kmd
TST=drivers/gpu/tests
export ASAN_OPTIONS=detect_leaks=0

# 1. GMU IFPC, CX Slumber, 120 Hz DCVS, Thermal Ladder & Touch-Deferred Pool Scrubber
clang++ -std=c++17 -O2 -pthread -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DTB376FC_A825_HOST_TEST=1 -I$KMD $TST/test_gpu_ifpc.cpp -o /tmp/test_gpu_ifpc && /tmp/test_gpu_ifpc

# 2. SMMU Page-Table Pool (50,000 cycles)
clang++ -std=c++17 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DTB376FC_A825_HOST_TEST=1 -I$KMD $TST/test_gpu_ptpool.cpp $KMD/Tb376fcAdreno825Core.cpp -o /tmp/test_gpu_ptpool && /tmp/test_gpu_ptpool

# 3. NativeAdrenoPool 100% Zero-Init & Cross-PID Security
clang++ -std=c++17 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -I$TST/host_inc -I$KMD $TST/test_gpu_pool.cpp $KMD/NativeAdrenoPool.cpp -o /tmp/test_gpu_pool && /tmp/test_gpu_pool

# 4. Fallback Governor + EPSS LUT + TSENS v2.8.0 + GPU OPP 8->7->6->5->3 Thermal Stair-Step
clang++ -std=c++17 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DTB376FC_A825_HOST_TEST=1 -I$KMD $TST/test_gpu_thermal_gov.cpp $KMD/Tb376fcAdreno825Core.cpp -o /tmp/test_gpu_thermal_gov && /tmp/test_gpu_thermal_gov

# 5. LLCC Coherence, DPU Scanout LLCC Marker, RangeAlign & PMAP WIMG
clang++ -std=c++17 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DTB376FC_A825_HOST_TEST=1 -I$KMD $TST/test_gpu_coherence.cpp $KMD/Tb376fcAdreno825Core.cpp -o /tmp/test_gpu_coherence && /tmp/test_gpu_coherence

# 6. BoMap Overlap, iova0 Reject & Fault-Recovery Guard
clang++ -std=c++17 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DTB376FC_A825_HOST_TEST=1 -I$KMD $TST/test_gpu_guard.cpp $KMD/Tb376fcAdreno825ZapScanout.cpp -o /tmp/test_gpu_guard && /tmp/test_gpu_guard

# 7. Dependency-Preserving SW Priority Scheduler, PI, Aging & PerfTrace Packing
clang++ -std=c++17 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DTB376FC_A825_HOST_TEST=1 -I$KMD $KMD/test_gpu_scheduler.cpp -o /tmp/test_gpu_scheduler && /tmp/test_gpu_scheduler

# 8. AdrenoMetal, Turnip, metal2vulkan & Metal Shim Addon Verifier (25 suites)
clang++ -std=c++17 -O2 -pthread -Wall -Wextra -Werror -fsanitize=address,undefined \
  -Idrivers/gpu/metal drivers/gpu/metal/test_gpu_addon.cpp -o /tmp/test_gpu_addon && /tmp/test_gpu_addon

# 9. Turnip GMEM NoBin Policy, CCU/Reap, Shader Tuning, BO Cache & StoreDontCare (11 suites)
python3 -B tools/test.py --suite test_gpu_gmem_policy

# 10..15. Metal PerfTrace (13 suites), Display Sync / BackdropOpt (8 suites), Metal Hot-Path (21 suites),
#         Turnip CC Autotune (16 suites), Exact-Height Linear RT (11 suites) & Tiling/FB Pool Cache (6 suites)
python3 -B tools/test.py \
  --suite test_metal_perf_trace \
  --suite test_backdrop_opt \
  --suite test_metal_hot_path \
  --suite test_turnip_cc_opt \
  --suite test_turnip_exact_height \
  --suite test_tu_tiling_cache
```
