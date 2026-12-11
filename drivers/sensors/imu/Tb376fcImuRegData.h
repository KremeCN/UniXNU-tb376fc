// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * Lenovo TB376FC (SM8735P) IMU — External QSH Sensor Registry Binary Contract (TBQSHRG1).
 *
 * The repository ships zero device-extracted persist/vendor sensor calibration bytes.
 * Users extract their own qsh_sensor_registry.bin via tools/extract_sensor_registry.py
 * and supply it in --firmware-dir (linked into __TEXT,__const via libtb376fc_external_blobs.a).
 *
 * TBQSHRG1 little-endian layout:
 *   Header (24 B):
 *     +0x00: char     magic[8]      = "TBQSHRG1"
 *     +0x08: uint32_t version       = 1
 *     +0x0C: uint32_t file_count    (<= TB376FC_IMU_REG_MAX_FILES)
 *     +0x10: uint32_t total_bytes   (exact image byte size)
 *     +0x14: uint32_t mtime_sec_lo  (default 1230768000)
 *   Entry table (file_count * 16 B at offset 24):
 *     +0x00: uint32_t name_off      (offset of NUL-terminated basename, 1..127 B)
 *     +0x04: uint16_t name_len      (strlen(name), excluding trailing NUL)
 *     +0x06: uint16_t dir_id        (0 .. TB376FC_IMU_REG_DIR_COUNT - 1)
 *     +0x08: uint32_t data_off      (offset of payload bytes)
 *     +0x0C: uint32_t data_len      (payload byte length, <= 65535)
 *   String and payload pool (offsets >= 24 + file_count * 16).
 */
#ifndef TB376FC_IMU_REG_DATA_H
#define TB376FC_IMU_REG_DATA_H

#include <stddef.h>
#include <stdint.h>

#define TB376FC_IMU_REG_MTIME_SEC       UINT64_C(1230768000)
#define TB376FC_IMU_REG_DIR_COUNT       UINT32_C(5)
#define TB376FC_IMU_REG_MAX_FILES       UINT32_C(256)
#define TB376FC_QSH_REG_VERSION         UINT32_C(1)
#define TB376FC_QSH_REG_HEADER_BYTES    UINT32_C(24)
#define TB376FC_QSH_REG_ENTRY_BYTES     UINT32_C(16)
#define TB376FC_QSH_REG_MAX_BLOB_BYTES  UINT32_C(0x400000)

typedef struct Tb376fcImuRegFileView {
    const char    *name;
    const uint8_t *data;
    uint32_t       size;
    uint8_t        dir_id;
} Tb376fcImuRegFileView;

static const char *const kTb376fcImuRegDirs[TB376FC_IMU_REG_DIR_COUNT] = {
    "/mnt/vendor/persist/sensors/registry/registry",
    "/mnt/vendor/persist/sensors/registry",
    "/vendor/etc/sensors",
    "/vendor/etc/sensors/config",
    "/mnt/vendor/persist/sensors",
};

#ifdef __cplusplus
extern "C" {
#endif
extern const uint8_t  tb376fc_qsh_reg_blob[];
extern const uint64_t tb376fc_qsh_reg_bytes;
#ifdef __cplusplus
}
#endif

#endif /* TB376FC_IMU_REG_DATA_H */
