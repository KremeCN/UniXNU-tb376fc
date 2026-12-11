/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (TB376FC / SM8735P)
 * Shared Read-Only UFS Firmware Container API (SHNGFW01 / unixnu-fw.bin)
 *
 * Exported by Tb376fcUfsStorage (drivers/storage/Tb376fcUfsStorage.cpp).
 * Compiler hygiene: strictly C11 / C++17 compatible, -mgeneral-regs-only, 0 FP/SIMD.
 */
#ifndef TB376FC_UFS_FW_API_H
#define TB376FC_UFS_FW_API_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    TB376FC_UFS_FW_OK         =  0,
    TB376FC_UFS_FW_ERR_INVAL  = -22, /* -EINVAL: null relpath or dst==NULL with dst_cap>0 */
    TB376FC_UFS_FW_ERR_NOENT  = -2,  /* -ENOENT: relpath not in SHNGFW01 index */
    TB376FC_UFS_FW_ERR_NODEV  = -19, /* -ENODEV: SHNGFW01 not provisioned / not online */
    TB376FC_UFS_FW_ERR_NOSPC  = -28, /* -ENOSPC: dst_cap < file size (*out_size still set) */
    TB376FC_UFS_FW_ERR_IO     = -5   /* -EIO: UFS READ(10) or per-file SHA-256 mismatch */
};

/*
 * Read or query a firmware file from /data/unencrypted/unixnu/unixnu-fw.bin (SHNGFW01).
 *
 * Examples of relpath (leading '/' is stripped if present; firmware entries in SHNGFW01
 * are indexed and content-deduplicated inside the 64 MiB SHNGFW01 image):
 *   - "adsp/adsp.mdt", "adsp/adsp.b00" .. "adsp/adsp.b51"
 *   - "adsp/adsp_dtb.mdt", "adsp/adsp_dtb.b00" .. "adsp/adsp_dtb.b02"
 *   - "adsp/aw882xx_acf.bin", "adsp/smart_pa_f0.json", "adsp/smart_pa_re.json"
 *   - "wcn7750/wpss.mdt", "wcn7750/wpss.b00" .. "wcn7750/wpss.b12"
 *   - "wcn7750/Data.msc", "wcn7750/phy_ucode.elf", "wcn7750/aux_ucode.elf", "wcn7750/regdb.bin"
 *   - "wcn7750/bdwlan.eXX" / "wcn7750/bdwlan.bXX", "wcn7750/mnt/vendor/persist/wcn7750/wlan_mac.bin"
 *
 * Usage:
 *   1) Query exact byte size:
 *        size_t sz = 0;
 *        int rc = tb376fc_ufs_fw_read("adsp/adsp.mdt", NULL, 0, &sz);
 *   2) Read & SHA-256-verify full file into caller buffer:
 *        int rc = tb376fc_ufs_fw_read("adsp/adsp.mdt", buf, buf_cap, &sz);
 *
 * Thread-safe: serialized under the UFS controller gate lock alongside OS/SystemOS/Data I/O.
 * Hardware safety: SHNGFW01 extents are 100% hardware write-blocked (READ(10) only).
 */
int tb376fc_ufs_fw_read(const char *relpath, void *dst, size_t dst_cap, size_t *out_size);

/* Returns 1 if SHNGFW01 is verified and online, 0 otherwise. */
int tb376fc_ufs_fw_ready(void);

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_UFS_FW_API_H */
