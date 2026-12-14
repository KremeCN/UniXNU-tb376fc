/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Public plugin registration and discovery entrypoints for the Qualcomm
 * Iris 3.3 VideoToolbox hardware decoder plugin (`H8.videodecoder` /
 * `Tb376fcVpuVT`).
 */
#ifndef TB376FC_VPU_VT_PLUGIN_H
#define TB376FC_VPU_VT_PLUGIN_H

#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Automatic VideoToolbox.framework discovery entrypoint invoked via
 * dlopen("/System/Library/VideoDecoders/H8.videodecoder") -> dlsym("H8Register").
 * Idempotent and fail-closed: silently skips registration when the kernel
 * Iris 3.3 VPU service is unavailable or disabled. */
void H8Register(void);

/* Registers Qualcomm Iris 3.3 hardware decoders ('avc1' and 'hvc1') with
 * VideoToolbox in the current process via VTRegisterVideoDecoderWithInfo().
 * Returns 0 on success (both codecs registered) or a negative errno / OSStatus. */
int32_t tb376fc_vpu_vt_register_decoders(void);

/* Probes Tb376fcIrisVpuService via IOKit and returns true iff the kernel VPU
 * driver is reachable and advertises MAPPED_OUTPUT + OOB_INPUT + linear NV12. */
bool tb376fc_vpu_vt_is_hw_ready(void);

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_VPU_VT_PLUGIN_H */
