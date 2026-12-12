/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (TB376FC / SM8735P)
 * UFS Persist Worker S2Idle Backoff (100 ms -> 5000 ms)
 */
#ifndef TB376FC_PERSIST_BACKOFF_H
#define TB376FC_PERSIST_BACKOFF_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TB376FC_UFS_PERSIST_AWAKE_TICKS         UINT32_C(50)  /* 5000 ms awake cadence (0.2 Hz; reboot wakes immediately) */
#define TB376FC_UFS_PERSIST_S2IDLE_TICKS        UINT32_C(50)  /* 5000 ms dirty S2Idle cadence */
#define TB376FC_UFS_PERSIST_SYNC_PERIOD_TICKS   UINT32_C(50)  /* 5000 ms dirty-epoch flush period */
#define TB376FC_UFS_PERSIST_WAIT_INDEFINITE     UINT32_C(0xFFFFFFFF)

static inline uint32_t tb376fc_ufs_persist_step_ticks(
    uint32_t s2idle_state,
    uint32_t reboot_req) {
    if (s2idle_state >= UINT32_C(2) && reboot_req == 0U) {
        return TB376FC_UFS_PERSIST_S2IDLE_TICKS;
    }
    return TB376FC_UFS_PERSIST_AWAKE_TICKS;
}

/*
 * Unified wait decision (ms) for the APFS+UFS persist worker:
 *   - Pending reboot not yet synced -> 0 ms (flush immediately).
 *   - Already synced for reboot     -> 5000 ms (never busy-spin while reboot drains!).
 *   - Clean S2Idle (s2 >= 2, dirty == 0) -> TB376FC_UFS_PERSIST_WAIT_INDEFINITE
 *     (0 Hz indefinite wait; woken on first dirty write or reboot via tb376fc_ufs_persist_wake).
 *   - Awake or dirty S2Idle         -> 5000 ms dirty-epoch batching period.
 */
static inline uint32_t tb376fc_ufs_persist_wait_ms(
    uint32_t s2idle_state,
    uint32_t reboot_req,
    uint32_t reboot_synced,
    uint64_t dirty_epoch) {
    if (reboot_req != 0U && reboot_synced == 0U) {
        return 0U;
    }
    if (reboot_synced != 0U) {
        return TB376FC_UFS_PERSIST_SYNC_PERIOD_TICKS * UINT32_C(100);
    }
    if (s2idle_state >= UINT32_C(2) && dirty_epoch == 0ULL) {
        return TB376FC_UFS_PERSIST_WAIT_INDEFINITE;
    }
    return TB376FC_UFS_PERSIST_SYNC_PERIOD_TICKS * UINT32_C(100);
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* TB376FC_PERSIST_BACKOFF_H */
