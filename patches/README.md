# TB376FC Unified Open-Source Patch Series

Clean, `--fuzz=0` unified patch series for Lenovo Xiaoxin Pad Pro 13 (`TB376FC`, Qualcomm SM8735P / Adreno 825) on iPadOS 27.0.1 (`24A446`, `xnu-12377`, `arm64e`).

## Upstream Base Commits
- **`UniXNU`**: `7b12379`
  - `drivers/ArmCpu`: `7620b65`
  - `drivers/DarwinBoot`: `59fcf5d`
  - `drivers/GopFramebuffer`: `2bb3503`
  - `kits/VerifiedRoot`: `974f043`
  - `kits/XnuPrelink`: `34c8064`
- **`xnu-12377`**: `UniXNU@7b12379` kernel baseline
- **`AdrenoMetal`**: `UniXNU@7b12379` M5.0 Metal bridge frontend/plugin
- **`Mesa / Turnip`**: `85fda3b36405` (with upstream `UniXNU` Darwin Turnip patch stack in `scripts/data/adreno-compiler-inputs.json`)
- **`metal2vulkan`**: `87a869f7fc4b` (with upstream `UniXNU` bridge patch stack)

---

## `patches/unixnu/` (8 patches)
Apply top-level patches in `patches/unixnu/series` order (`git apply --check` / `git apply`) to `UniXNU@7b12379`, and apply each submodule patch under `patches/unixnu/submodules/` to its corresponding pinned submodule checkout.

| Patch | Target | Description |
|---|---|---|
| `patches/unixnu/0001-uefi-zboot-lz1-decompression.patch` | `UniXNU@7b12379` | UEFI `ZBootLz1` streaming LZMA1 decompression library, `UniXNULib` loader support, and unit test |
| `patches/unixnu/0002-xnu-4k-arm64e-arch-patches.patch` | `UniXNU@7b12379` | `arm64e` 4K XNU architecture patches (TTBR0 VA47, stack shift, kext assertions, LVA sanitize, lockdown sysctl) and iPadOS 27.0.1 profile |
| `patches/unixnu/0003-linux-toolchain-and-build-scripts.patch` | `UniXNU@7b12379` | Linux cross-build toolchain, `iig` member PAC patch/test, DeviceTree helpers/tests, and 4K baseline build scripts |
| `patches/unixnu/submodules/drivers-ArmCpu.patch` | `drivers/ArmCpu@7620b65` | Multi-range GICv3 redistributor scan, Oryon secondary-core PoC cache flush before PSCI `CPU_ON`, and monotonic `armcpu_smp_step` guards |
| `patches/unixnu/submodules/drivers-DarwinBoot.patch` | `drivers/DarwinBoot@59fcf5d` | BootVideo handoff extensions and TrustCache v1/v2 validation tests |
| `patches/unixnu/submodules/drivers-GopFramebuffer.patch` | `drivers/GopFramebuffer@2bb3503` | `NativeLegacyDisplay` / `NativeLegacyRequest` TB376FC scanout extensions |
| `patches/unixnu/submodules/kits-VerifiedRoot.patch` | `kits/VerifiedRoot@974f043` | `VerifiedRoot` host test harness compatibility updates |
| `patches/unixnu/submodules/kits-XnuPrelink.patch` | `kits/XnuPrelink@34c8064` | iPadOS 27.0.1 (`24A446`) class-vtable matcher, symbol bindings, and fileset safety tests |

---

## `patches/xnu/` (23 patches)
Apply cumulatively in `patches/xnu/series` order (`patch -p1 --fuzz=0`) on top of `xnu-12377@7b12379`. Every cumulative prefix compiles cleanly. (`iokit/KernelConfigTables.cpp` compiles verbatim from upstream `xnu-12377@7b12379` with `-UXNU_NATIVE_VIRTIO_BLOCK -DXNU_NATIVE_RAM_BLOCK=1`.)

| Patch | Files | +/- | Description |
|---|---|---|---|
| `patches/xnu/0001-pmap-adreno-gpu-pool-wc-and-dcache-flush.patch` | `osfmk/arm/pmap/pmap.c` | `+52/-5` | Map Adreno GPU DRAM pool intervals as `VM_WIMG_WCOMB` and clean+invalidate cacheable-to-NC transitions (`dc civac`) |
| `patches/xnu/0002-arm64-psci-deep-idle-and-osi-memtimer.patch` | `osfmk/arm64/tb376fc_{standby_core,psci_stage4b,psci_deep_idle}.h`, `osfmk/arm64/machine_routines.c` | `+5185/-10` | Staged PSCI `CPU_SUSPEND` idle states with lock-free awake fast-path, OSI memory-timer with unclamped per-CPU deadline resolution, opt-in S2Idle deferred-IPI coalescing (`tb376fc-psci-def-ipi-us`, default 0), serialized S2Idle `timer_set_user_idle_level(128/0)` slop, and ABI-safe heterogeneous-core scheduling bridge (`tb376fc_sched_set_cpu_preference` / `tb376fc_sched_sample_run_buckets`) in `machine_routines.c` |
| `patches/xnu/0003-bsd-ubc-parallel-4k-codesign.patch` | `bsd/kern/tb376fc_cs4k_par.h`, `bsd/kern/ubc_subr.c` | `+458/-47` | Parallel 4K uncached code-signature page hashing (`tb376fc-cs4k-par`) |
| `patches/xnu/0004-osfmk-host-vm-info64-ext-abi.patch` | `osfmk/kern/tb376fc_host_abi.h`, `osfmk/kern/host.c` | `+113/-5` | `HOST_VM_INFO64_EXT_COUNT` ABI compatibility in `host_statistics64` |
| `patches/xnu/0005-vfs-apfs-unencrypted-cprot-and-root-union.patch` | `bsd/vfs/tb376fc_apps_onevol.h`, `bsd/vfs/kpi_vfs.c`, `bsd/kern/proc_info.c`, `bsd/vfs/vfs_{attrlist,subr,syscalls,vnops}.c` | `+2739/-48` | Unified SystemOS root-union `fsid` identity, unencrypted APFS content-protection handling, native `VT_BINDFS` 64-bit `vnode_readdir64`, `/Applications` root-volume unification (`tb376fc-apps-onevol`, default 1), and pre-`copyinstr()` lazy-cached `MobileGestalt.plist` hide bit (`0x04`) |
| `patches/xnu/0006-oskext-retained-storage-family-hook.patch` | `libkern/c++/OSKext.cpp` | `+8/-0` | Invoke storage post-load hook after retained `IOStorageFamily` kext starts |
| `patches/xnu/0007-prng-retained-corecrypto-guard.patch` | `osfmk/prng/prng_random.c` | `+4/-0` | Fail closed in `prng_random` when retained boot-collection `corecrypto` module is absent |
| `patches/xnu/0008-bsd-init-owner-root-trust-and-weak-defaults.patch` | `bsd/kern/bsd_init.c`, `osfmk/arm64/tb376fc_weak_defaults.c` | `+9/-0` | Enable owner-verified APFS root authentication defaults and writable weak `_arm64_platform_sleep_hook` for static `ld64` |
| `patches/xnu/0009-bsd-memorystatus-jetsam-relax.patch` | `bsd/kern/tb376fc_jetsam_policy.h`, `bsd/kern/kern_memorystatus.c` | `+370/-0` | Active Jetsam memory-limit relaxation table for UI/camera/icon daemons |
| `patches/xnu/0010-bsd-kern-exec-boot-runtime-hooks.patch` | `bsd/kern/tb376fc_ngpu_stamp.h`, `bsd/kern/kern_exec.c` | `+5806/-82` | Boot/runtime hooks in `kern_exec` (`NGPUADD2` stamp, `videodecoders/` sentinel tracking, warm LaunchServices `.csstore` preservation when addon files are unchanged, `/Applications` root-volume registration & self-check, fine-grained `tb376fc-ui-identity` bitmask default `0x01`, verify-only `ext-disp-test`, exec-redirect, cache-cleaner guard, `launchd` policy) |
| `patches/xnu/0011-bsd-hvg-sysctl-vmm-mask.patch` | `bsd/kern/hvg_sysctl.c` | `+80/-0` | Mask `kern.hv_vmm_present=0` for `backboardd`, `bluetoothd`, `cameracaptured`, and `audiomxd` (with opt-in `0x08` bit for `SpringBoard`/`Preferences`) |
| `patches/xnu/0012-bsd-kern-exit-corpse-cap-and-crash-diag.patch` | `bsd/kern/tb376fc_crash_diag.h`, `bsd/kern/kern_exit.c` | `+164/-0` | VM corpse creation cap (`tb376fc-corpse-cap`) and rate-limited crash backtrace telemetry |
| `patches/xnu/0013-iokit-bsd-init-tb376fc-platform-bootstrap.patch` | `iokit/bsddev/IOKitBSDInit.cpp` | `+512/-0` | TB376FC platform driver bootstrap sequence in `IOKitBSDInit` |
| `patches/xnu/0014-iokit-userclient-bt-prodid-and-sandbox-grant.patch` | `iokit/Kernel/IOUserClient.cpp`, `osfmk/kern/ipc_kobject.c` | `+208/-5` | Bluetooth product-ID isolation, opt-in `J820AP` `/product/product-id` identity bits (`0x02`/`0x10`), and `NativeSandboxGrant` UserClient kobject authorization (`2819`, `2863..2866`, including VPU VideoToolbox UserClient calls) |
| `patches/xnu/0015-libclosure-arm64e-pac-block-descriptor.patch` | `libkern/libclosure/runtime.cpp` | `+82/-20` | `arm64e` pointer-authenticated block descriptor handling in `libclosure` |
| `patches/xnu/0016-bsd-bindfs-applications-self-merge.patch` | `bsd/miscfs/bindfs/bind_vnops.c` | `+703/-42` | Applications directory self-merge union in `bindfs` with native 64-bit `struct direntry` `VNODE_READDIR_EXTENDED`, `VA_64BITOBJIDS`, and covered `OS.raw:/Applications` root-attribute delegation (`va_name="Applications"`, 64-bit inode/parent parity) |
| `patches/xnu/0017-vm-native-swap-compressor-and-backing-store.patch` | `osfmk/vm/tb376fc_swap_guard.h`, `osfmk/vm/vm_compressor{,_backing_store}.c`, `bsd/vm/vm_compressor_backing_file.c`, `osfmk/vm/vm_pageout.c` | `+806/-97` | Native APFS swap backing store, failed-creation Jetsam/spin guard (`tb376fc_swap_guard.h`), and VM compressor responsiveness tuning |
| `patches/xnu/0018-pexpert-bootargs-default-fallback.patch` | `pexpert/gen/bootargs.c` | `+86/-2` | Default TB376FC boot-arg fallback when omitted (with `tb376fc-defaults=0` kill-switch) |
| `patches/xnu/0019-pexpert-arm-virtual-timebase-24mhz.patch` | `pexpert/arm/pe_identify_machine.c` | `+44/-0` | 24 MHz ARM virtual timebase reporting for SM8735P |
| `patches/xnu/0020-osfmk-serial-console-usb-debug-tap.patch` | `osfmk/console/serial_console.c` | `+12/-0` | Non-blocking USB debug ring mirror hook in kernel console output |
| `patches/xnu/0021-bsd-kern-proc-kqworkloop-limits-sentinel.patch` | `bsd/kern/kern_proc.c` | `+4/-2` | `kqworkloop` process limits sentinel guard |
| `patches/xnu/0022-iokit-ioservice-storage-epoch-barrier.patch` | `iokit/Kernel/IOService.cpp` | `+42/-12` | Storage matching epoch barrier in `IOService` |
| `patches/xnu/0023-config-newvers-deterministic-stamp.patch` | `config/newvers.pl` | `+7/-0` | Opt-in deterministic `newvers.pl` timestamp, builder, and `OBJROOT` stamping under `XNU_DETERMINISTIC_BUILD=1` (`KERNEL_BUILDER` override support) |

---

## `patches/adreno-metal/` (22 patches)
Apply in `patches/adreno-metal/series` order (`patch -p1 --fuzz=0`) on top of `UniXNU` `drivers/AdrenoMetal`, paired with `drivers/gpu/metal/{Tb376fcIos27MetalShim.mm,Tb376fcLockScreenClockFix.h,Tb376fcExternalWallpaperFix.h,Tb376fcMetalSyncPolicy.h,Tb376fcMetalPerfTrace.h,Tb376fcMetalHotPath.h,Tb376fcBackdropOpt.h,Tb376fcTurnipCcOptPolicy.h}`. (Patches `0007`, `0009`, `0010`, `0011`, `0013`, `0015`, `0016`, and `0018` modify `drivers/AdrenoMetal/bridge/` and `shaders/scanout_convert.ll` and must also be applied when rebuilding `libNativeMetalBridge_pac.a`.)

| Patch | Description |
|---|---|
| `patches/adreno-metal/0001-ios27-metal-compat-and-spi.patch` | iPadOS 27 Metal SPI compatibility, `MTLResourceOptions` sanitization, and Lock Screen clock normalization hook |
| `patches/adreno-metal/0002-camera-rb0-sync-and-import-lru.patch` | Camera RB0 synchronization and bounded `gHeldImports` LRU eviction cap |
| `patches/adreno-metal/0003-freeform-atomic-present-and-sync.patch` | Dual-layer atomic `CATransaction` present batching and `waitUntilScheduled` external sync ordering |
| `patches/adreno-metal/0004-rotated-iosurface-unrotated-twin.patch` | Rotated `IOSurface` unrotated-twin classifier, deferred queue ordering, and `syncSurfaceSeed` twin seed synchronization |
| `patches/adreno-metal/0005-barcode-scanner-preview-rotation-fix.patch` | BarcodeScanner preview pre-swizzle and orientation convergence state machine |
| `patches/adreno-metal/0006-precision-import-flush-and-telemetry.patch` | Precision `0x7102` surface/wrapped-buffer import alias VA routing (`backingBuffer` + `nmb_buffer_imported_alias`), seed tracking, post-GPU seed refresh, and submit-manifest telemetry |
| `patches/adreno-metal/0007-bridge-imported-alias-getter.patch` | Store `HostMapping::alias()` `(addr, len)` on imported Rust bridge `Buffer` and export `nmb_buffer_imported_alias()` for O(1) KMD import cache matching |
| `patches/adreno-metal/0008-msaa-resolve-usage-guard.patch` | Gate single-sample MSAA direct-draw resolve shortcut on `RenderTarget` (or `Unknown`) resolve texture usage, falling back to blit copy otherwise |
| `patches/adreno-metal/0009-host-copy-chunked-and-seatbelt-fallback.patch` | Chunk `NativeMetalHostMapping::copy_readable()` `mach_vm_read_overwrite` to 16 KiB (`<= XNU msg_ool_size_small`) for `phys_contiguous` GPU pool destinations, with 4 KiB stack-bounce fallback on `KERN_MEMORY_ERROR (10)` and direct-copy fallback only on Seatbelt `KERN_DENIED (53)` |
| `patches/adreno-metal/0010-bridge-rotated-iosurface-support.patch` | Bridge-level rotated `IOSurface` texture support (`rotation` 1..4, 1/2/4/8/16 B uncompressed color formats) via atomic same-command-buffer pre-pass load and post-pass store/resolve compute kernels (`rotate_texels_words` / `rotate_texels_bytes`), deferred `StoreAction::Unknown`, pixel-format views, and unturned shader sampling / reach-checked CPU & blit plane access |
| `patches/adreno-metal/0011-bridge-ycbcr-queue-and-cache-sync.patch` | Defer two-plane YCbCr compute conversion (`NativeMetalYCbCr.rs`) out of texture creation and encoder bind to `nmb_command_buffer_commit` (strictly after frontend `0x7102` D-cache clean), batch dirty surfaces onto the caller's `CommandQueue` ahead of `cb.commit()` for zero-wait FIFO ordering, guard enqueued / single-slot queues and cross-queue reuse, and wait synchronously on `nmb_texture_get_bytes` |
| `patches/adreno-metal/0012-frontend-getbytes-surface-clean.patch` | Clean `IOSurface`-backed `NBTexture` host cache lines via `flushSurfacesTb` (`0x7102`) before synchronous `nmb_texture_get_bytes` readback |
| `patches/adreno-metal/0013-bridge-undeclared-usage-and-dep-tracking.patch` | Promote undeclared `RenderTarget` & `BlockWritesOnly` (`0x10000`) texture usages (Tier 1 direct promotion + Tier 2 render-target scratch load/store blit fallback) and track command-buffer resource/heap dependencies without false negatives |
| `patches/adreno-metal/0014-frontend-archive-miss-filter.patch` | Suppress expected `MTLPipelineOptionFailOnBinaryArchiveMiss` (`bit 2`) probe misses from frontend problem journals and redundant zero-rest fallback retries |
| `patches/adreno-metal/0015-bridge-gpu-write-surface-seed-sync.patch` | Bump kernel `IOSurfaceGetSeed()` once per unique GPU-written `IOSurface` (releasing `_writtenSeedLock` before `IOSurfaceLock` IPC, synchronously in `tbCamGpuSyncOn` commit wait and in `finish` completion), reject `seed == 0` in `flushSurfacesTb` seed-skip, and treat `seed == 0` as unseeded in `NativeMetalYCbCr.rs` `decide_commit_refresh` to prevent recycled `CAImageQueue` ring freezing |
| `patches/adreno-metal/0016-bridge-ycbcr-render-target-attachment.patch` | Allow render-pass color attachment on YCbCr RGBA backing textures in `NativeMetalBridge`, eliminating `cameracaptured` Metal render-pass refusals during live capture |
| `patches/adreno-metal/0017-metal-sync-policy-and-telemetry.patch` | Pure-C++ `Tb376fcMetalSyncPolicy.h` `waitUntilScheduled` sync classifier, RenderServer scanout seed-bump skip, cacheable-surface seed-skip & post-GPU seed advance, `didModifyRange:` sub-range D-cache cleaning, `NBBuffer` atomic cache-kind tracking, and `diagOn()`-gated WUS diagnostic counters |
| `patches/adreno-metal/0018-encoder-hot-path-dedup-and-dep-batching.patch` | Per-encoder `TbMetalEncoderBindCache` resource/state dedup, `encodeLaterPinned` trivially-destructible compute/render closures, `skipDraw`/`endEncoding` fast paths, pass-level `endEncoding` + 48-entry `EncodeBatch` flush with default RenderServer async encoding (`m2v-inline-encode=1` rollback), bounded Mach RT adoption retry, Rust `EncoderDepCache` + `FastU64Hasher` + single-lock `live()` dependency batching, and frontend hot-path Mach-trap/ARC scrub (gated `NBCost::now()`/`threadCpuUs()`/`traceNote()`, `128`-entry / `288 MiB` RenderServer `gHeldImports` cap with fast hits and 75% watermark throttle, deferred `nmb_buffer_imported_alias()` in `flushSurfacesTb()`, `@package _commandBuffer`, `256`-slot `OwnMemo`, and pre-`isKindOfClass:` state dedup) |
| `patches/adreno-metal/0019-perf-trace-userspace-events.patch` | Opt-in zero-prod-overhead `0x7104` userspace `PRF1` tracing with sticky Lean (`PRFL`) pause, CB-level `THREAD_EXTENDED_INFO` vs `CLOCK_UPTIME_RAW` split (2 traps/CB caller + 2 traps/batch `EncodeThread`), and TLS CommandBuffer ID handoff to Turnip |
| `patches/adreno-metal/0020-compositor-encode-pipelining-and-hot-path.patch` | Compositor offscreen CB encode pipelining, burst `EncodeThread` drain, lock-free cleaned-seed fast-skip, and opt-in `tb376fc-backdrop-opt` hook (default `0`) |
| `patches/adreno-metal/0021-autotune-bandwidth-and-exact-height-gmem.patch` | Default `TU_AUTOTUNE_ALGO=bandwidth` (`tu-autotune=1` legacy rollback) and coupled `TU_EXPLICIT_LINEAR_EXACT_HEIGHT_RT_GMEM=1` enablement alongside `TU_EXPLICIT_LINEAR_EXACT_HEIGHT_RT=1` with zero new boot-args |
| `patches/adreno-metal/0022-cpu-hotpath-own-defer-and-flush-coalesce.patch` | Lock-free per-CB `TbMetalPendingBatch` cross-thread handoff, lock-free device/caller/texture caches (`TbMetalCallerClassifyCache`, `TbMetalDeviceAnswerCache`, `TbMetalTexDescCapCache`, `TbMetalSeenFormatSet`), lifetime-immutable `_tbPurgeFixed` purge-hold skip, 512-slot inline `TbMetalOwnerTable` + inline `TbMetalSurfaceList` + batched 16-entry `TbMetalDeferredKeepBatch`, zero-ARC single-color fast encoder creation + direct `@package` ivars, `unordered_map` `gHeldImports`, 16-slot TLS encoder magazine + bitmask `_bindCache` reset, 2-slot MRU `EncodeBatch::pin()`, busy-coalescing `encodeFlush()`, and direct commit-done wakeup (`encodeWaitSubmitDone`) |

---

## `patches/turnip/` (11 patches)
Apply in `patches/turnip/series` order (`patch -p1 --fuzz=0`) on top of Mesa A8xx Turnip (`src/freedreno/vulkan/`).

| Patch | Description |
|---|---|
| `patches/turnip/0001-upstream-darwin-sync-and-opt-b1-reset.patch` | Upstream Darwin sync, `tu_darwin_bo_cache_trim` export, rate-limited `NativeAdrenoParamsMemoryPressure` BO-cache drain, and post-present BO cache hygiene |
| `patches/turnip/0002-a825-hardware-and-smmu-hardening.patch` | Adreno 825 (`Gen8.6.0`) hardware parameters (Color CCU `EIGHTH` yielding `1,440 KiB` zero-overlap usable GMEM), SMMU alignment/mapping hardening, and monotonic FIFO fence pruning + single-reap `darwin_bo_finish` |
| `patches/turnip/0003-a825-nv12-and-hic-rt-ubwc-rescue.patch` | NV12 camera plane handling and HIC-RT UBWC usage filter on Adreno 825 |
| `patches/turnip/0004-gmem-nobin-and-scissor-tile-culling.patch` | GMEM-NoBin fallback and scissor-tile culling geometry |
| `patches/turnip/0005-gmem-store-dontcare-and-nobin-policy.patch` | Deferred `StoreDontCare` demotion (`tu_darwin_set_renderpass_store_dontcare`), NoBin tile-reexecution GMEM/SYSMEM autotune policy, O(1) single-attachment GMEM config, Adreno 825 `AVOID_CCU` Depth-CCU clamp + O(1) tiling reuse + NoBin VSC pipe skip, and always-on lock-free render-pass cost telemetry (`tu_render_pass_cost_stats`) |
| `patches/turnip/0006-a825-fp16-and-bo-cache-tuning.patch` | Mode-aware `backboardd` BO cache (`256 MiB / 5s` GMEM, `192 MiB / 3s` SYSMEM, `24 MiB / 1s` clients) and cache-UUID-isolated Adreno 825 FP16 FTZ relaxation + vector fragment-output `mediump` lowering (`tu_nir_lower_mediump_vec_frag_outputs`, `tu_darwin_shader_tuning_mask`) |
| `patches/turnip/0007-perf-trace-render-pass-stats.patch` | Batched per-CB `RENDER_PASS_STATS`, opt-in 19.2 MHz hardware `RENDER_PASS_GPU_SPAN` V2 with per-pass flags, post-submit causal `EVT_METAL_CB_FENCE_BIND`, static IR3 `EVT_SHADER_META` V2, and sticky Lean (`PRFL`) pause |
| `patches/turnip/0008-a825-cc-multitask-execution-opt.patch` | Fragment-shader-hash + draw-bandwidth keyed 256-slot autotune prior table with refined draw bucketing, small-scissor flag, symmetric `stride=4` + large-linear regime-shift fast-adapt breakout (`>40%` / `>500 ms` -> `alpha=0.5`), ABI-locked UCHE dirty tracking, A8xx WFI/CCU-clean elision, and GMEM-NoBin clear-only tile fast path |
| `patches/turnip/0009-explicit-linear-exact-height.patch` | Exact-height linear RT GMEM (`2190 % 4 == 2` `Form::InPlace` zero-`OverCopy`) with `3520x96` `1x23` wide horizontal-stripe tiling, predicated 2-scanline bottom-strip split (`y=0..2187` HW `BLIT_EVENT` + `y=2188..2189` exact strip), Color CCU invalidation after GMEM stores, A8xx `load_3d_blit` WFI, and native `tu7_generic_clear_attachment` GMEM clears |
| `patches/turnip/0010-autotune-bandwidth-and-small-rp.patch` | 1.5x linear non-UBWC SYSMEM RMW bandwidth weighting and large linear/no-load small-render-pass autotune relaxation |
| `patches/turnip/0011-cpu-hotpath-lazy-ralloc-and-tiling-cache.patch` | Lazy `patchpoints_ctx` ralloc, 16-entry per-CB `tb_tiling_cache`, deferred `tu_choose_gmem_layout()`, ABI-preserving lock-free 16-slot `tu_framebuffer` recycle pool, dirty-MRT (`tb_mrt_nonzero_mask`) & color-only LRZ/ZS elision, lazy dynamic/legacy input-attachment draw states, redundant-bind fast path with dynamic-state restore, and per-CB render-pass stats batching |

---

## `patches/metal2vulkan/` (4 patches)
Apply in `patches/metal2vulkan/series` order (`patch -p1 --fuzz=0`) on top of pinned `metal2vulkan@87a869f7` (after upstream `UniXNU` bridge patches).

| Patch | Description |
|---|---|
| `patches/metal2vulkan/0001-shared-memory-coherent-fallback.patch` | Allow coherent WC `HOST_VISIBLE \| HOST_COHERENT` `SHARED_MEMORY` fallback when hardware IO-coherent `HOST_CACHED` is absent on SM8735P |
| `patches/metal2vulkan/0002-heap-alias-overwrite-no-split.patch` | Fold full-texture overwrite (`Clear`/`DontCare`) linked-heap render/resolve target `UNDEFINED -> layout` transitions into `begin_inner()` without splitting `VkCommandBuffer` segments or spawning submit-thread `lead` CBs (collapsing compositor `vkCmdBufs` P95 `9 -> 3`) |
| `patches/metal2vulkan/0003-merge-interpass-back-barriers.patch` | Boxed, queue-recycled `PendingBackBarriers` merging adjacent inter-pass `vkCmdPipelineBarrier2` calls in-place (`0 B` copy), canceling round-trip attachment/shader-read moves while preserving `Reach::Commands` memory ordering |
| `patches/metal2vulkan/0004-render-scratch-and-pf-fastpath.patch` | Queue-recycled `RenderScratch` with O(dirty) bitmask `Tables` reset, boxed `DeferredRendering`/`RenderScratch` (keeping `NmbEncoder` at `6,736 B` below the `8 KiB` `xzone_malloc` bucket cliff), slot-0-only viewport/scissor init, and hoisted pass-fusion body-safety checks in `Facts::find()` |
