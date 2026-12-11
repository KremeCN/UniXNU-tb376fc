/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Hidden weak defaults for optional external UFS metadata blobs and reboot hook.
 * Overridden by strong symbols when firmware/manifest blobs are linked at pack time.
 */
#include <stdint.h>

__attribute__((weak, visibility("hidden"))) const uint8_t tb376fc_shngdat1_blob[8] = { 0 };
__attribute__((weak, visibility("hidden"))) const uint64_t tb376fc_shngdat1_bytes = 0;
__attribute__((weak, visibility("hidden"))) const uint8_t tb376fc_shngfw01_blob[8] = { 0 };
__attribute__((weak, visibility("hidden"))) const uint64_t tb376fc_shngfw01_bytes = 0;
__attribute__((weak, visibility("hidden"))) volatile uint32_t tb376fc_usb_reboot_req = 0;
