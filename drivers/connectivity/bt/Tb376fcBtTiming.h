/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Boot-Time Fix: Pure policy helper for batch4HwVerifyThreadEntry waits.
 * Eliminates the legacy 25s+5s unplugged boot stall blocking NativeAES,
 * IOAudio2Family, and Adreno 825 GPU KMD (AGXAccelerator) while preserving
 * early USB-DBG 64 KiB ring capture on PC-attached debug boots (+0 B __DATA). */
#ifndef TB376FC_BATCH4_TIMING_H
#define TB376FC_BATCH4_TIMING_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TB376FC_BATCH4_USB_WAIT_DBG_DEFAULT_MS 3000u
#define TB376FC_BATCH4_USB_WAIT_MAX_CAP_MS     25000u
#define TB376FC_BATCH4_USB_POLL_STEP_MS        100u
#define TB376FC_BATCH4_POST_USB_SETTLE_MS      250u
#define TB376FC_BATCH4_POST_AES_SKIP_A_MS      50u
#define TB376FC_BATCH4_POST_AES_RUN_A_MS       200u
#define TB376FC_BATCH4_PRE_AUDIO2_MS           50u
#define TB376FC_BATCH4_PRE_GPU_MS              50u

typedef struct {
    uint32_t usb_wait_max_ms;
    uint32_t usb_poll_step_ms;
    uint32_t post_usb_settle_ms;
    uint32_t post_aes_ms;
    uint32_t pre_audio2_ms;
    uint32_t pre_gpu_ms;
} Tb376fcBatch4BootWaits;

static inline Tb376fcBatch4BootWaits tb376fc_batch4_compute_boot_waits(
    uint32_t usb_dbg_arg,
    uint32_t usb_dbg_probe_arg,
    uint32_t has_wait_override,
    uint32_t wait_override_ms,
    uint32_t run_phase_a) {
    Tb376fcBatch4BootWaits w;
    const uint32_t usb_dbg_active = (usb_dbg_arg != 0u && usb_dbg_probe_arg == 0u) ? 1u : 0u;
    if (has_wait_override != 0u) {
        w.usb_wait_max_ms = (wait_override_ms <= TB376FC_BATCH4_USB_WAIT_MAX_CAP_MS)
                                ? wait_override_ms
                                : TB376FC_BATCH4_USB_WAIT_MAX_CAP_MS;
    } else {
        w.usb_wait_max_ms = (usb_dbg_active != 0u) ? TB376FC_BATCH4_USB_WAIT_DBG_DEFAULT_MS : 0u;
    }
    w.usb_poll_step_ms = TB376FC_BATCH4_USB_POLL_STEP_MS;
    w.post_usb_settle_ms = TB376FC_BATCH4_POST_USB_SETTLE_MS;
    w.post_aes_ms = (run_phase_a != 0u) ? TB376FC_BATCH4_POST_AES_RUN_A_MS
                                        : TB376FC_BATCH4_POST_AES_SKIP_A_MS;
    w.pre_audio2_ms = TB376FC_BATCH4_PRE_AUDIO2_MS;
    w.pre_gpu_ms = TB376FC_BATCH4_PRE_GPU_MS;
    return w;
}

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_BATCH4_TIMING_H */
