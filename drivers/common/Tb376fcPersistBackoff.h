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

#define TB376FC_UFS_PERSIST_AWAKE_TICKS         UINT32_C(1)   /* 100 ms awake cadence */
#define TB376FC_UFS_PERSIST_S2IDLE_TICKS        UINT32_C(50)  /* 5000 ms S2Idle cadence (50x fewer wakeups) */
#define TB376FC_UFS_PERSIST_SYNC_PERIOD_TICKS   UINT32_C(50)  /* 5000 ms dirty-epoch flush period */

static inline uint32_t tb376fc_ufs_persist_step_ticks(
    uint32_t s2idle_state,
    uint32_t reboot_req) {
    if (s2idle_state >= UINT32_C(2) && reboot_req == 0U) {
        return TB376FC_UFS_PERSIST_S2IDLE_TICKS;
    }
    return TB376FC_UFS_PERSIST_AWAKE_TICKS;
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* TB376FC_PERSIST_BACKOFF_H */
