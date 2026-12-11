// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * Fail-closed compatibility bridge for the legacy BT verification ACF hook.
 * Production quad AW882xx SmartPA ownership resides in drivers/audio/Tb376fcAudio*.
 */
#include "Tb376fcAw882xx.h"

extern "C" {

#if defined(__APPLE__)
__attribute__((section("__DATA_CONST,__const")))
#endif
extern const uint32_t tb376fc_aw882xx_acf_bin_len = 0u;

#if defined(__APPLE__)
__attribute__((section("__DATA_CONST,__const")))
#endif
extern const uint8_t tb376fc_aw882xx_acf_bin[1] = { 0u };

int tb376fcAw882xxParseAcf(
    const void *blob,
    size_t blobLen,
    uint16_t expectedChipId,
    Tb376fcAw882xxAcfParsed *out) {
    (void)blob;
    (void)blobLen;
    (void)expectedChipId;
    if (out != nullptr) {
        out->valid = false;
    }
    return TB376FC_AUDIO_ERR_DISABLED;
}

}  // extern "C"
