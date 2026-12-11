/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Hidden weak defaults for the external Awinic SmartPA profile (aw882xx_acf.bin).
 * At runtime on TB376FC hardware, Tb376fcAudioAw882xx loads "adsp/aw882xx_acf.bin"
 * from the authenticated SHNGFW01 UFS container first; when packing a kernel with
 * --firmware-dir, libtb376fc_external_blobs.a supplies strong _tb376fc_audio_acf_bin
 * and _tb376fc_audio_acf_bin_len symbols from <firmware-dir>/aw882xx_acf.bin.
 */
#include <stdint.h>

__attribute__((weak, visibility("hidden"))) const uint32_t tb376fc_audio_acf_bin_len = 0u;
__attribute__((weak, visibility("hidden"))) const uint8_t tb376fc_audio_acf_bin[8] = { 0u };
