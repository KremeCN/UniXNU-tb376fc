/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Userspace IOKit IPC client for Qualcomm Iris 3.3 VPU
 * (`Tb376fcIrisVpuService` <-> `Tb376fcIrisVpuUserClient`).
 *
 * Dual-mode C11 (-pedantic) / C++17 public header with mockable transport ops
 * for host ASan+UBSan testing and native Apple IOKit support on iPadOS 27.
 */
#ifndef TB376FC_VPU_IPC_CLIENT_H
#define TB376FC_VPU_IPC_CLIENT_H

#include "Tb376fcVpu.h"

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct Tb376fcVpuIpcOps {
    void *ctx;
    int (*service_open)(void *ctx, const char *service_name, uintptr_t *out_conn);
    void (*service_close)(void *ctx, uintptr_t conn);
    int (*call_method)(
        void *ctx,
        uintptr_t conn,
        uint32_t selector,
        const uint64_t *scalar_in,
        uint32_t scalar_in_cnt,
        const void *struct_in,
        size_t struct_in_bytes,
        uint64_t *scalar_out,
        uint32_t *inout_scalar_out_cnt,
        void *struct_out,
        size_t *inout_struct_out_bytes);
    int (*map_memory)(
        void *ctx,
        uintptr_t conn,
        uint32_t mem_type,
        void **out_va,
        size_t *out_bytes);
    void (*unmap_memory)(
        void *ctx,
        uintptr_t conn,
        uint32_t mem_type,
        void *va,
        size_t bytes);
} Tb376fcVpuIpcOps;

typedef struct Tb376fcVpuIpcClient {
    Tb376fcVpuIpcOps ops;
    bool has_custom_ops;
    uintptr_t conn;
    uint32_t session_id;
    uint32_t mapped_gen;
    void *mapped_va;
    size_t mapped_bytes;
    uint32_t remap_count;
    Tb376fcVpuSessionInfo session_info;
    Tb376fcVpuOutputInfo last_output_info;
} Tb376fcVpuIpcClient;

int tb376fc_vpu_ipc_map_ioreturn(int32_t kr);
void tb376fc_vpu_ipc_init(Tb376fcVpuIpcClient *c, const Tb376fcVpuIpcOps *ops);
int tb376fc_vpu_ipc_open(Tb376fcVpuIpcClient *c);
void tb376fc_vpu_ipc_close(Tb376fcVpuIpcClient *c);
int tb376fc_vpu_ipc_get_caps(Tb376fcVpuIpcClient *c, Tb376fcVpuCapsStatus *out_caps);
int tb376fc_vpu_ipc_boot_firmware(Tb376fcVpuIpcClient *c);
int tb376fc_vpu_ipc_create_session(
    Tb376fcVpuIpcClient *c,
    const Tb376fcVpuSessionConfig *cfg,
    Tb376fcVpuSessionInfo *out_info);
int tb376fc_vpu_ipc_get_output_info(
    Tb376fcVpuIpcClient *c,
    Tb376fcVpuOutputInfo *out_info);
int tb376fc_vpu_ipc_sync_output_map(
    Tb376fcVpuIpcClient *c,
    uint32_t want_gen,
    uint32_t want_bytes);
int tb376fc_vpu_ipc_decode_frame(
    Tb376fcVpuIpcClient *c,
    const uint8_t *annexb_buf,
    size_t annexb_bytes,
    uint64_t pts_ns,
    uint32_t flags,
    Tb376fcVpuDecodeResult *out_res,
    Tb376fcVpuOutputInfo *out_info);
int tb376fc_vpu_ipc_drain_frame(
    Tb376fcVpuIpcClient *c,
    Tb376fcVpuDecodeResult *out_res,
    Tb376fcVpuOutputInfo *out_info);
int tb376fc_vpu_ipc_destroy_session(Tb376fcVpuIpcClient *c);

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_VPU_IPC_CLIENT_H */
