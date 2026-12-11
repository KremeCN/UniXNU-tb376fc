/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (TB376FC / SM8735P)
 * Public Header for Unified UFS 4.0 Storage Driver (Tb376fcUfsStorage.cpp)
 */
#ifndef TB376FC_UFS_STORAGE_H
#define TB376FC_UFS_STORAGE_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#include "Tb376fcUfsFwApi.h"
#include "Tb376fcUfsRoBlock.h"
#include "Tb376fcUfsFormats.h"
#include "Tb376fcUfsFastRead.h"

#ifdef __cplusplus
extern "C" {
#endif

extern volatile uint32_t tb376fc_ufs_ro_windows_published;
extern volatile int      tb376fc_ufs_ro_status;
extern volatile uint64_t tb376fc_ufs_ro_verified_blocks;
extern volatile uint32_t tb376fc_ufs_ro_integrity_failures;

extern volatile uint32_t tb376fc_ufs_data_online;
extern volatile int      tb376fc_ufs_data_status;
extern volatile int32_t  tb376fc_ufs_data_decision;
extern volatile uint64_t tb376fc_ufs_data_reads;
extern volatile uint64_t tb376fc_ufs_data_writes;
extern volatile uint64_t tb376fc_ufs_data_syncs;
extern volatile uint64_t tb376fc_ufs_data_firewall_rejects;
extern volatile uint64_t tb376fc_ufs_data_dirty_epoch;

extern volatile uint32_t tb376fc_ufs_fw_online;
extern volatile int      tb376fc_ufs_fw_status;
extern volatile uint64_t tb376fc_ufs_fw_reads;

extern volatile uint32_t tb376fc_ufs_ahit_configured;
extern volatile uint32_t tb376fc_ufs_ahit_val;

int      tb376fc_ufs_data_force_sync(void);
uint64_t tb376fc_ufs_consume_dirty_epoch(void);
bool     tb376fc_ufs_data_boot_arg_enabled(void);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* TB376FC_UFS_STORAGE_H */
