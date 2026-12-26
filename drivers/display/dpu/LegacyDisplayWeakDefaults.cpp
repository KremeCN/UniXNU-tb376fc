// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * Hidden weak defaults for optional GPU fence/trace hooks referenced by
 * NativeLegacyDisplay and NativeGOPPresenter when linked without optional
 * diagnostics. Overridden by strong symbols when present.
 */
#include <stdint.h>

struct NativeAdrenoSurfaceFenceInfo;

extern "C" {
__attribute__((weak, visibility("hidden"))) bool native_adreno_fences(uint32_t *, uint32_t *) { return false; }
__attribute__((weak, visibility("hidden"))) bool native_adreno_fences_detail(uint32_t *, uint32_t *, uint32_t *) { return false; }
__attribute__((weak, visibility("hidden"))) bool native_adreno_surface_fence(uint64_t, uint64_t, uint64_t, NativeAdrenoSurfaceFenceInfo *) { return false; }
__attribute__((weak, visibility("hidden"))) void native_adreno_register_display_wake(void (*)(void *), void *) {}
__attribute__((weak, visibility("hidden"))) void native_adreno_arm_display_watch(uint32_t, uint32_t, uint32_t, bool) {}
__attribute__((weak, visibility("hidden"))) void native_adreno_disarm_display_watch(void) {}
__attribute__((weak, visibility("hidden"))) uint32_t native_ufs_dpu_map(unsigned, const uint64_t *, unsigned) { return 0u; }
__attribute__((weak, visibility("hidden"))) volatile uint32_t native_ufs_dpu_state = 0u;
__attribute__((weak, visibility("hidden"))) int native_gpu_trace_enabled(void) { return 0; }
__attribute__((weak, visibility("hidden"))) void native_gpu_trace_record(uint32_t, uint32_t, const uint64_t *, uint32_t) {}
__attribute__((weak)) uint32_t tb376fcPerfTraceEnabled(void) { return 0u; }
__attribute__((weak)) void tb376fcPerfTraceRecord(uint16_t, uint32_t, uint16_t, uint32_t, uint32_t, uint64_t) {}
__attribute__((weak)) bool tb376fc_a825_mark_dpu_scanout_llcc_pa(uint64_t) { return false; }
__attribute__((weak)) void tb376fc_a825_set_dpu_latch_pending(bool, uint64_t) {}
}
