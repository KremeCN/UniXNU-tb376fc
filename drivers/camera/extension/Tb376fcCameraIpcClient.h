// SPDX-License-Identifier: BSD-2-Clause-Patent
// Userspace IOKit IPC Client for Tb376fcCameraService (<-> )
// Strictly uses shared $/camera-abi/Tb376fcCameraIpc.h.
// Enforces zero idle power: connects ONLY on openStream() and ALWAYS calls
// TB376FC_CAM_SEL_CLOSE_POWER_OFF on closeStream() / error / destruction.
#ifndef TB376FC_CAMERA_IPC_CLIENT_H
#define TB376FC_CAMERA_IPC_CLIENT_H

#include "Tb376fcCameraIpc.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Pluggable transport ops: real IOKit on iPadOS (__APPLE__), mockable on Linux host tests.
typedef struct Tb376fcCamIpcOps {
    void *ctx;
    int (*service_open)(void *ctx, const char *service_name, uintptr_t *out_conn);
    void (*service_close)(void *ctx, uintptr_t conn);
    int (*call_struct)(void *ctx,
                       uintptr_t conn,
                       uint32_t selector,
                       const void *in_buf,
                       size_t in_bytes,
                       void *out_buf,
                       size_t *inout_out_bytes);
    int (*map_memory)(void *ctx,
                      uintptr_t conn,
                      uint32_t mem_type,
                      void **out_va,
                      size_t *out_bytes);
    void (*unmap_memory)(void *ctx,
                         uintptr_t conn,
                         uint32_t mem_type,
                         void *va,
                         size_t bytes);
} Tb376fcCamIpcOps;

typedef struct Tb376fcCamIpcClient {
    Tb376fcCamIpcOps ops;
    uintptr_t conn;
    bool service_opened;
    bool powered_on;
    bool ring_mapped;
    uint32_t mem_type;
    void *ring_va;
    size_t ring_bytes;
    Tb376fcCamIpcOpenResp open_resp;
    Tb376fcCamIpcRingInfo ring_info;
    uint64_t last_seq;
} Tb376fcCamIpcClient;

// Initialize client struct. If `ops` is NULL, uses native Apple IOKit ops on __APPLE__.
void tb376fc_cam_ipc_init(Tb376fcCamIpcClient *client, const Tb376fcCamIpcOps *ops);

// Open Tb376fcCameraService, power on requested sensor slot & mode, and map the 4-slot RAW10 ring.
// On any partial failure, immediately executes Close/PowerOff + unmap + IOServiceClose (0 mW guarantee).
int tb376fc_cam_ipc_open_stream(Tb376fcCamIpcClient *client,
                                Tb376fcCamIpcSensorSlot slot,
                                Tb376fcCamIpcModeId mode_id,
                                uint32_t fps_num,
                                uint32_t flags,
                                Tb376fcCamIpcOpenResp *out_open_resp);

// Immediately unmap ring, call TB376FC_CAM_SEL_CLOSE_POWER_OFF, and close IOKit connection.
// Safe to call multiple times or on an already-closed client.
int tb376fc_cam_ipc_close_stream(Tb376fcCamIpcClient *client,
                                 Tb376fcCamIpcCloseResp *out_close_resp);

// Wait/poll for the next completed RAW10 frame and return validated pointer into mapped ring slot
// together with the slot generation snapshot for seqlock tear detection.
int tb376fc_cam_ipc_dequeue_frame(Tb376fcCamIpcClient *client,
                                  uint32_t timeout_ms,
                                  uint32_t flags,
                                  Tb376fcCamIpcFrameMeta *out_meta,
                                  const uint8_t **out_slot_ptr,
                                  size_t *out_slot_bytes,
                                  uint32_t *out_gen_before);

// Verify ring slot generation did not change (no concurrent DMA overwrite) while userspace read it.
bool tb376fc_cam_ipc_verify_slot_gen(const Tb376fcCamIpcClient *client,
                                     uint32_t slot_index,
                                     uint32_t gen_before);

// Lock-free acquire check on mapped ring header active_state == TB376FC_CAM_RING_STATE_STREAMING.
// Returns false once kernel transitions ring to CLOSED/ERROR (e.g. S2Idle/watchdog/thermal abort).
bool tb376fc_cam_ipc_is_ring_streaming(const Tb376fcCamIpcClient *client);

// Map XNU IOKit kern_return_t / IOReturn codes to exact negative POSIX errno values.
int tb376fc_cam_ipc_map_ioreturn(int32_t kr);

// Returns true iff a dequeue error is permanently terminal (kernel stream closed/aborted;
// retrying cannot recover and caller must immediately unmap ring + tear down to 0 mW).
// Preserves resilience on transient -ETIMEDOUT, -EAGAIN, and -ECANCELED (THREAD_INTERRUPTED
// while hdr->active_state is still STREAMING).
bool tb376fc_cam_ipc_is_terminal_dequeue_error(int rc);

// Sleep-park state machine for S2Idle standby -> 0 mW park -> wake resume.
#define TB376FC_CAM_IPC_ERR_SLEEP_ABORT           (-20)
#define TB376FC_CAM_SLEEP_PARK_SLICE_MS           100u
#define TB376FC_CAM_SLEEP_PARK_SLICES_PER_PROBE   5u   // 500 ms between steady 0-MMIO standby probes
#define TB376FC_CAM_SLEEP_PARK_MAX_POSTWAKE_ERRS  6u   // 3 s max persistent post-wake errors
// Progressive probe backoff: fast initial probes (4 x 50 ms = 200 ms) catch brief sleep/wake
// transitions and rapid camera switches before settling to steady 500 ms standby polling.
#define TB376FC_CAM_SLEEP_PARK_FAST_PROBES        4u
#define TB376FC_CAM_SLEEP_PARK_FAST_SLICE_MS      50u
#define TB376FC_CAM_SLEEP_PARK_FAST_SLICES        1u

typedef enum Tb376fcCamSleepParkAction {
    TB376FC_CAM_SLEEP_PARK_STAY_PARKED = 0, // Still in S2Idle standby (-ECANCELED / -20)
    TB376FC_CAM_SLEEP_PARK_RESUME      = 1, // Wake cleared standby & open_stream succeeded (rc == 0)
    TB376FC_CAM_SLEEP_PARK_RETRY_ERR   = 2, // Transient post-wake error; retry next probe tick
    TB376FC_CAM_SLEEP_PARK_ABORT       = 3  // Persistent post-wake error limit reached; abort 0 mW
} Tb376fcCamSleepParkAction;

// Lock-free acquire read of mapped ring header last_error (returns 0 if unmapped).
static inline int tb376fc_cam_ipc_ring_last_error(const Tb376fcCamIpcClient *client) {
    if (!client || !client->ring_mapped || !client->ring_va) {
        return 0;
    }
    const Tb376fcCamIpcRingHeader *hdr = (const Tb376fcCamIpcRingHeader *)client->ring_va;
    return __atomic_load_n(&hdr->last_error, __ATOMIC_ACQUIRE);
}

// True iff a dequeue failure was caused by kernel S2Idle sleep abort (hdr->last_error == -20).
// Preserves transient -ECANCELED resilience when hdr->last_error == 0 while awake.
static inline bool tb376fc_cam_ipc_is_sleep_abort_dequeue(int dequeue_rc, int kern_last_error) {
    return (kern_last_error == TB376FC_CAM_IPC_ERR_SLEEP_ABORT) ||
           (dequeue_rc == TB376FC_CAM_IPC_ERR_SLEEP_ABORT);
}

// True iff an open_stream() failure was rejected due to active S2Idle standby (-ECANCELED / -20).
static inline bool tb376fc_cam_ipc_is_sleep_abort_open(int open_rc) {
    return (open_rc == -89 /* Darwin ECANCELED */) ||
           (open_rc == -125 /* Linux ECANCELED */) ||
           (open_rc == TB376FC_CAM_IPC_ERR_SLEEP_ABORT);
}

// True iff startStream() encountering open_stream() rc should defer into 0 mW sleep-park
// instead of failing startup (e.g. front/rear switch during an S2Idle sleep/wake window).
static inline bool tb376fc_cam_start_should_park_for_sleep(int open_rc) {
    return tb376fc_cam_ipc_is_sleep_abort_open(open_rc);
}

// Per-slice sleep duration (ms) for sleep-park probe `completed_probes`.
static inline uint32_t tb376fc_cam_sleep_park_probe_slice_ms(uint32_t completed_probes) {
    return (completed_probes < TB376FC_CAM_SLEEP_PARK_FAST_PROBES)
        ? TB376FC_CAM_SLEEP_PARK_FAST_SLICE_MS
        : TB376FC_CAM_SLEEP_PARK_SLICE_MS;
}

// Number of interruptible slices before sleep-park probe `completed_probes`.
static inline uint32_t tb376fc_cam_sleep_park_probe_slices(uint32_t completed_probes) {
    return (completed_probes < TB376FC_CAM_SLEEP_PARK_FAST_PROBES)
        ? TB376FC_CAM_SLEEP_PARK_FAST_SLICES
        : TB376FC_CAM_SLEEP_PARK_SLICES_PER_PROBE;
}

// Classify open_stream() return code during sleep-park; resets *inout_postwake_errs on standby/resume.
static inline Tb376fcCamSleepParkAction tb376fc_cam_sleep_park_step(int open_rc, uint32_t *inout_postwake_errs) {
    if (open_rc == 0) {
        if (inout_postwake_errs) *inout_postwake_errs = 0u;
        return TB376FC_CAM_SLEEP_PARK_RESUME;
    }
    if (tb376fc_cam_ipc_is_sleep_abort_open(open_rc)) {
        if (inout_postwake_errs) *inout_postwake_errs = 0u;
        return TB376FC_CAM_SLEEP_PARK_STAY_PARKED;
    }
    {
        uint32_t errs = inout_postwake_errs ? (*inout_postwake_errs + 1u) : 1u;
        if (inout_postwake_errs) *inout_postwake_errs = errs;
        if (errs >= TB376FC_CAM_SLEEP_PARK_MAX_POSTWAKE_ERRS) {
            return TB376FC_CAM_SLEEP_PARK_ABORT;
        }
    }
    return TB376FC_CAM_SLEEP_PARK_RETRY_ERR;
}

// Stream recovery retry state machine (progressive 150..750 ms backoff, up to 5 attempts).
#define TB376FC_CAM_RECOVERY_MAX_ATTEMPTS   5u
#define TB376FC_CAM_RECOVERY_BASE_DELAY_MS  150u

typedef enum Tb376fcCamRecoveryAction {
    TB376FC_CAM_RECOVERY_OK         = 0, // open_stream succeeded
    TB376FC_CAM_RECOVERY_SLEEP_PARK = 1, // open_stream hit S2Idle sleep abort
    TB376FC_CAM_RECOVERY_RETRY      = 2, // transient failure; continue retrying up to max_attempts
    TB376FC_CAM_RECOVERY_ABORT      = 3  // exhausted max_attempts; tear down to 0 mW
} Tb376fcCamRecoveryAction;

static inline uint32_t tb376fc_cam_recovery_backoff_ms(uint32_t attempt_1based) {
    return TB376FC_CAM_RECOVERY_BASE_DELAY_MS * (attempt_1based > 0u ? attempt_1based : 1u);
}

static inline Tb376fcCamRecoveryAction tb376fc_cam_recovery_step(
    int open_rc, uint32_t completed_attempts, uint32_t max_attempts) {
    if (open_rc == 0) {
        return TB376FC_CAM_RECOVERY_OK;
    }
    if (tb376fc_cam_ipc_is_sleep_abort_open(open_rc)) {
        return TB376FC_CAM_RECOVERY_SLEEP_PARK;
    }
    return (completed_attempts < max_attempts)
        ? TB376FC_CAM_RECOVERY_RETRY
        : TB376FC_CAM_RECOVERY_ABORT;
}

// Live format-switch transition policy: retain active buffers untouched until replacement
// format description & IOSurface pool allocate cleanly; on allocation failure, revert
// activeFormatIndex back to runningFormatIndex (unless a concurrent setter already changed it)
// and notify CMIO so streaming continues smoothly without a per-frame retry storm.
typedef struct Tb376fcCamFmtSwitchResult {
    uint32_t next_running_idx;
    uint32_t next_active_idx;
    bool     commit_new_pool;
    bool     clear_retained;
    bool     reverted_active;
    bool     notify_cmio;
} Tb376fcCamFmtSwitchResult;

static inline Tb376fcCamFmtSwitchResult tb376fc_cam_fmt_switch_resolve(
    uint32_t running_idx,
    uint32_t want_idx,
    uint32_t current_active_idx,
    bool alloc_ok) {
    Tb376fcCamFmtSwitchResult r;
    r.next_running_idx = running_idx;
    r.next_active_idx = current_active_idx;
    r.commit_new_pool = false;
    r.clear_retained = false;
    r.reverted_active = false;
    r.notify_cmio = false;
    if (alloc_ok) {
        r.next_running_idx = want_idx;
        r.commit_new_pool = true;
        r.clear_retained = true;
    } else if (current_active_idx == want_idx && current_active_idx != running_idx) {
        r.next_active_idx = running_idx;
        r.reverted_active = true;
        r.notify_cmio = true;
    }
    return r;
}

// One-shot kernel AE_UPDATED / FOCUS_UPDATED flag latch across pre-ISP frame skips/drops.
typedef struct Tb376fcCamAppliedLatch {
    bool ae_applied;
    bool focus_applied;
} Tb376fcCamAppliedLatch;

static inline void tb376fc_cam_applied_latch_reset(Tb376fcCamAppliedLatch *latch) {
    if (!latch) return;
    latch->ae_applied = false;
    latch->focus_applied = false;
}

static inline void tb376fc_cam_applied_latch_observe(Tb376fcCamAppliedLatch *latch, uint32_t meta_flags) {
    if (!latch) return;
    if ((meta_flags & TB376FC_CAM_IPC_FLAG_AE_UPDATED) != 0u) {
        latch->ae_applied = true;
    }
    if ((meta_flags & TB376FC_CAM_IPC_FLAG_FOCUS_UPDATED) != 0u) {
        latch->focus_applied = true;
    }
}

static inline bool tb376fc_cam_applied_latch_take_ae(Tb376fcCamAppliedLatch *latch, uint32_t meta_flags) {
    const bool applied = (latch && latch->ae_applied) || ((meta_flags & TB376FC_CAM_IPC_FLAG_AE_UPDATED) != 0u);
    if (latch) latch->ae_applied = false;
    return applied;
}

static inline bool tb376fc_cam_applied_latch_take_focus(Tb376fcCamAppliedLatch *latch, uint32_t meta_flags) {
    const bool applied = (latch && latch->focus_applied) || ((meta_flags & TB376FC_CAM_IPC_FLAG_FOCUS_UPDATED) != 0u);
    if (latch) latch->focus_applied = false;
    return applied;
}

// Push updated AE exposure lines and analog gain (Q8.8) to kernel driver over CCI0.
int tb376fc_cam_ipc_set_ae_gain(Tb376fcCamIpcClient *client,
                                uint32_t exposure_lines,
                                uint32_t gain_x256,
                                Tb376fcCamIpcAeGainResp *out_resp);

// Query or update Rear OV13B10 GT9772 VCM focus DAC via TB376FC_CAM_SEL_SET_FOCUS (selector 7).
int tb376fc_cam_ipc_set_focus(Tb376fcCamIpcClient *client,
                              uint32_t dac,
                              uint32_t flags,
                              Tb376fcCamIpcFocusResp *out_resp);

// Reconfigure active mode on an open connection (calls TB376FC_CAM_SEL_SET_MODE).
int tb376fc_cam_ipc_set_mode(Tb376fcCamIpcClient *client,
                             Tb376fcCamIpcSensorSlot slot,
                             Tb376fcCamIpcModeId mode_id,
                             uint32_t fps_num,
                             uint32_t flags,
                             Tb376fcCamIpcModeResp *out_resp);

// Zero-power one-shot startup probe: opens Tb376fcCameraService, invokes TB376FC_CAM_SEL_SET_MODE
// (0 MMIO, 0 DMA, 0 sensor power-on), checks ABI version, and unconditionally calls service_close.
int tb376fc_cam_ipc_probe_zero_power(const Tb376fcCamIpcOps *ops,
                                     Tb376fcCamIpcModeResp *out_resp);

// Strict 0 mW E2E diagnostic log relay via TB376FC_CAM_SEL_E2E_LOG (selector 6).
// Opens Tb376fcCameraService, sends sanitized ASCII text (<= 151 B), and unconditionally closes.
// Kernel returns kIOReturnSuccess silently when tb376fc-e2e-probe=0.
int tb376fc_cam_ipc_e2e_log(const Tb376fcCamIpcOps *ops, const char *line);

// Reuses an already-open Tb376fcCamIpcClient connection for TB376FC_CAM_SEL_E2E_LOG (zero
// IOServiceOpen/Close & zero kernel `uc attach` spam during streaming); falls back to
// tb376fc_cam_ipc_e2e_log() if `client` is NULL or not currently open.
int tb376fc_cam_ipc_e2e_log_on_client(Tb376fcCamIpcClient *client, const char *line);

// Downstream Backpressure Cap (pre-ISP pacing when all retained frames remain pinned downstream).
// Keeps RetainQueueDepth=4 & PoolMax=14 untouched (0 flash / 0 tear) and guarantees >=10 FPS floor.
#define TB376FC_CAM_BP_DEFAULT_PIN_MAX    4u
#define TB376FC_CAM_BP_MAX_PIN_LIMIT      14u
#define TB376FC_CAM_BP_MAX_CONSEC_SKIPS   2u

typedef struct Tb376fcCamBpConfig {
    uint32_t pin_threshold;
    uint32_t max_consec_skips;
} Tb376fcCamBpConfig;

typedef struct Tb376fcCamBpState {
    uint32_t consec_skips;
    uint32_t total_skips;
} Tb376fcCamBpState;

// Parse optional TB376FC_CAM_BP_PIN_MAX env string ("0"=disabled, "1".."14"=threshold, else default_val).
uint32_t tb376fc_cam_bp_parse_pin_max(const char *env_val, uint32_t default_val);

// Reset backpressure counters.
void tb376fc_cam_bp_init(Tb376fcCamBpState *st);

// Decide whether to skip the current raw frame pre-ISP given `retained_pinned` (count of
// _retainedBuffers with IOSurfaceGetUseCount > 1). Enforces anti-deadlock `max_consec_skips`.
bool tb376fc_cam_bp_should_skip(const Tb376fcCamBpConfig *cfg,
                                Tb376fcCamBpState *st,
                                uint32_t retained_pinned);

// Clear consecutive-skip counter once a frame is sent downstream.
void tb376fc_cam_bp_on_send(Tb376fcCamBpState *st);

// 5-second live stream heartbeat window (`uvc hb`, same mach_absolute_time ns domain as kernel).
#define TB376FC_CAM_HB_INTERVAL_NS  UINT64_C(5000000000)

typedef struct Tb376fcCamHbWindow {
    uint64_t win_start_ns;
    uint64_t e2s_sum_us;
    uint32_t e2s_max_us;
    uint64_t copy_sum_us;
    uint64_t isp_sum_us;
    uint32_t frames_sent;
    uint32_t ret_pin_max;
    uint32_t busy_hold_max;
    uint32_t bp_skips;
    uint32_t busy_drops;
    uint32_t seq_skips;
} Tb376fcCamHbWindow;

// Monotonic microsecond delta clamped to [0, UINT32_MAX].
uint32_t tb376fc_cam_hb_delta_us(uint64_t start_ns, uint64_t end_ns);

// Reset heartbeat window accumulators and anchor window start to `now_ns`.
void tb376fc_cam_hb_reset(Tb376fcCamHbWindow *w, uint64_t now_ns);

// Record observed downstream-pinned counts (safe to call on skipped/busy frames too).
void tb376fc_cam_hb_record_pin(Tb376fcCamHbWindow *w,
                               uint32_t ret_pin,
                               uint32_t busy_hold);

// Record metrics for one sent frame.
void tb376fc_cam_hb_record_send(Tb376fcCamHbWindow *w,
                                uint32_t e2s_us,
                                uint32_t copy_us,
                                uint32_t isp_us,
                                uint32_t ret_pin,
                                uint32_t busy_hold);

// True iff >= TB376FC_CAM_HB_INTERVAL_NS has elapsed since `w->win_start_ns`.
bool tb376fc_cam_hb_should_emit(const Tb376fcCamHbWindow *w, uint64_t now_ns);

// Format compact `uvc hb` line (<= 151 B printable ASCII). Returns length excluding NUL.
size_t tb376fc_cam_hb_format(const Tb376fcCamHbWindow *w,
                             uint32_t slot,
                             char *out,
                             size_t out_cap);

#ifdef __cplusplus
}
#endif

#endif // TB376FC_CAMERA_IPC_CLIENT_H
