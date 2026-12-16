/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Userspace IOKit IPC client implementation for `Tb376fcIrisVpuService`.
 */
#include "Tb376fcVpuIpcClient.h"

#include <errno.h>
#include <string.h>

#if defined(__APPLE__)
#include <CoreFoundation/CoreFoundation.h>
#include <mach/mach.h>

extern "C" {
typedef mach_port_t io_object_t;
typedef io_object_t io_service_t;
typedef io_object_t io_connect_t;
CFMutableDictionaryRef IOServiceMatching(const char *name);
io_service_t IOServiceGetMatchingService(mach_port_t mainPort, CFDictionaryRef matching);
kern_return_t IOObjectRelease(io_object_t object);
kern_return_t IOServiceOpen(io_service_t service, task_port_t owningTask, uint32_t type, io_connect_t *connect);
kern_return_t IOServiceClose(io_connect_t connect);
kern_return_t IOConnectCallMethod(
    io_connect_t connection,
    uint32_t selector,
    const uint64_t *input,
    uint32_t inputCnt,
    const void *inputStruct,
    size_t inputStructCnt,
    uint64_t *output,
    uint32_t *outputCnt,
    void *outputStruct,
    size_t *outputStructCnt);
kern_return_t IOConnectMapMemory64(
    io_connect_t connect,
    uint32_t memoryType,
    task_port_t intoTask,
    mach_vm_address_t *atAddress,
    mach_vm_size_t *ofSize,
    uint32_t options);
kern_return_t IOConnectUnmapMemory64(
    io_connect_t connect,
    uint32_t memoryType,
    task_port_t fromTask,
    mach_vm_address_t atAddress);
}

static constexpr uint32_t kTb376fcVpuIOMapAnywhere = 0x00000001u;
static constexpr uint32_t kTb376fcVpuIOMapReadOnly = 0x00001000u;

namespace {

static int apple_vpu_service_open(void * /*ctx*/, const char *service_name, uintptr_t *out_conn) {
    if (!service_name || !out_conn) return -EINVAL;
    *out_conn = 0u;
    CFMutableDictionaryRef match = IOServiceMatching(service_name);
    if (!match) return -ENOMEM;
    io_service_t svc = IOServiceGetMatchingService(0u, match);
    if (!svc) return -ENODEV;
    io_connect_t conn = 0u;
    kern_return_t kr = IOServiceOpen(svc, mach_task_self(), 0u, &conn);
    IOObjectRelease(svc);
    if (kr != KERN_SUCCESS || conn == 0u) {
        return tb376fc_vpu_ipc_map_ioreturn(static_cast<int32_t>(kr));
    }
    *out_conn = static_cast<uintptr_t>(conn);
    return 0;
}

static void apple_vpu_service_close(void * /*ctx*/, uintptr_t conn) {
    if (conn != 0u) {
        IOServiceClose(static_cast<io_connect_t>(conn));
    }
}

static int apple_vpu_call_method(
    void * /*ctx*/,
    uintptr_t conn,
    uint32_t selector,
    const uint64_t *scalar_in,
    uint32_t scalar_in_cnt,
    const void *struct_in,
    size_t struct_in_bytes,
    uint64_t *scalar_out,
    uint32_t *inout_scalar_out_cnt,
    void *struct_out,
    size_t *inout_struct_out_bytes) {
    if (conn == 0u) return -EBADF;
    kern_return_t kr = IOConnectCallMethod(
        static_cast<io_connect_t>(conn),
        selector,
        scalar_in,
        scalar_in_cnt,
        struct_in,
        struct_in_bytes,
        scalar_out,
        inout_scalar_out_cnt,
        struct_out,
        inout_struct_out_bytes);
    return tb376fc_vpu_ipc_map_ioreturn(static_cast<int32_t>(kr));
}

static int apple_vpu_map_memory(
    void * /*ctx*/,
    uintptr_t conn,
    uint32_t mem_type,
    void **out_va,
    size_t *out_bytes) {
    if (conn == 0u || !out_va || !out_bytes) return -EINVAL;
    mach_vm_address_t addr = 0u;
    mach_vm_size_t sz = 0u;
    kern_return_t kr = IOConnectMapMemory64(
        static_cast<io_connect_t>(conn),
        mem_type,
        mach_task_self(),
        &addr,
        &sz,
        kTb376fcVpuIOMapAnywhere | kTb376fcVpuIOMapReadOnly);
    if (kr != KERN_SUCCESS || addr == 0u || sz == 0u) {
        const int rc = tb376fc_vpu_ipc_map_ioreturn(static_cast<int32_t>(kr));
        return (rc != 0) ? rc : -ENOMEM;
    }
    *out_va = reinterpret_cast<void *>(static_cast<uintptr_t>(addr));
    *out_bytes = static_cast<size_t>(sz);
    return 0;
}

static void apple_vpu_unmap_memory(
    void * /*ctx*/,
    uintptr_t conn,
    uint32_t mem_type,
    void *va,
    size_t /*bytes*/) {
    if (conn != 0u && va != nullptr) {
        IOConnectUnmapMemory64(
            static_cast<io_connect_t>(conn),
            mem_type,
            mach_task_self(),
            static_cast<mach_vm_address_t>(reinterpret_cast<uintptr_t>(va)));
    }
}

static Tb376fcVpuIpcOps default_apple_vpu_ops() {
    Tb376fcVpuIpcOps o{};
    o.ctx = nullptr;
    o.service_open = apple_vpu_service_open;
    o.service_close = apple_vpu_service_close;
    o.call_method = apple_vpu_call_method;
    o.map_memory = apple_vpu_map_memory;
    o.unmap_memory = apple_vpu_unmap_memory;
    return o;
}

}  // namespace
#endif

namespace {

static void unmap_output_locked(Tb376fcVpuIpcClient *c) {
    if (!c) return;
    if (c->mapped_va != nullptr && c->conn != 0u && c->ops.unmap_memory != nullptr) {
        c->ops.unmap_memory(
            c->ops.ctx, c->conn, TB376FC_VPU_UC_MEM_TYPE_OUTPUT, c->mapped_va, c->mapped_bytes);
    }
    c->mapped_va = nullptr;
    c->mapped_bytes = 0u;
    c->mapped_gen = 0u;
}

static bool ops_valid(const Tb376fcVpuIpcOps *ops) {
    return ops != nullptr &&
           ops->service_open != nullptr &&
           ops->service_close != nullptr &&
           ops->call_method != nullptr &&
           ops->map_memory != nullptr &&
           ops->unmap_memory != nullptr;
}

}  // namespace

extern "C" {

int tb376fc_vpu_ipc_map_ioreturn(int32_t kr) {
    if (kr == 0) {
        return 0;
    }
    switch (static_cast<uint32_t>(kr)) {
        case 0xe00002bdu: /* kIOReturnNoMemory */
            return -ENOMEM;
        case 0xe00002c1u: /* kIOReturnNotPrivileged */
            return -EACCES;
        case 0xe00002c2u: /* kIOReturnBadArgument */
            return -EINVAL;
        case 0xe00002c7u: /* kIOReturnUnsupported */
            return -ENOTSUP;
        case 0xe00002cdu: /* kIOReturnNotOpen */
            return -ENOTCONN;
        case 0xe00002d5u: /* kIOReturnBusy */
            return -EBUSY;
        case 0xe00002d6u: /* kIOReturnTimeout */
            return -ETIMEDOUT;
        case 0xe00002d8u: /* kIOReturnNotReady */
            return -EAGAIN;
        case 0xe00002e2u: /* kIOReturnNotPermitted */
            return -EPERM;
        case 0xe00002ebu: /* kIOReturnAborted */
            return -ECANCELED;
        default:
            return -EIO;
    }
}

void tb376fc_vpu_ipc_init(Tb376fcVpuIpcClient *c, const Tb376fcVpuIpcOps *ops) {
    if (!c) return;
    memset(c, 0, sizeof(*c));
    if (ops != nullptr) {
        c->ops = *ops;
        c->has_custom_ops = true;
    } else {
#if defined(__APPLE__)
        c->ops = default_apple_vpu_ops();
#endif
        c->has_custom_ops = false;
    }
}

int tb376fc_vpu_ipc_open(Tb376fcVpuIpcClient *c) {
    if (!c || !ops_valid(&c->ops)) return -EINVAL;
    if (c->conn != 0u) return 0;
    uintptr_t conn = 0u;
    const int rc = c->ops.service_open(c->ops.ctx, TB376FC_VPU_SERVICE_NAME, &conn);
    if (rc != 0 || conn == 0u) {
        return (rc != 0) ? rc : -EIO;
    }
    c->conn = conn;
    return 0;
}

void tb376fc_vpu_ipc_close(Tb376fcVpuIpcClient *c) {
    if (!c) return;
    if (c->session_id != 0u) {
        (void)tb376fc_vpu_ipc_destroy_session(c);
    } else {
        unmap_output_locked(c);
    }
    if (c->conn != 0u && c->ops.service_close != nullptr) {
        c->ops.service_close(c->ops.ctx, c->conn);
    }
    c->conn = 0u;
    c->session_id = 0u;
    memset(&c->session_info, 0, sizeof(c->session_info));
    memset(&c->last_output_info, 0, sizeof(c->last_output_info));
}

int tb376fc_vpu_ipc_get_caps(Tb376fcVpuIpcClient *c, Tb376fcVpuCapsStatus *out_caps) {
    if (!c || !out_caps) return -EINVAL;
    if (c->conn == 0u || !ops_valid(&c->ops)) return -ENOTCONN;
    memset(out_caps, 0, sizeof(*out_caps));
    size_t outSize = sizeof(*out_caps);
    const int rc = c->ops.call_method(
        c->ops.ctx, c->conn, TB376FC_VPU_UC_GET_CAPS_AND_STATUS,
        nullptr, 0u, nullptr, 0u, nullptr, nullptr, out_caps, &outSize);
    if (rc != 0) return rc;
    return (outSize >= sizeof(*out_caps)) ? 0 : -EPROTO;
}

int tb376fc_vpu_ipc_boot_firmware(Tb376fcVpuIpcClient *c) {
    if (!c) return -EINVAL;
    if (c->conn == 0u || !ops_valid(&c->ops)) return -ENOTCONN;
    return c->ops.call_method(
        c->ops.ctx, c->conn, TB376FC_VPU_UC_BOOT_FIRMWARE,
        nullptr, 0u, nullptr, 0u, nullptr, nullptr, nullptr, nullptr);
}

int tb376fc_vpu_ipc_get_output_info(Tb376fcVpuIpcClient *c, Tb376fcVpuOutputInfo *out_info) {
    if (!c || !out_info) return -EINVAL;
    if (c->conn == 0u || c->session_id == 0u || !ops_valid(&c->ops)) return -ENOTCONN;
    memset(out_info, 0, sizeof(*out_info));
    const uint64_t sidScalar = static_cast<uint64_t>(c->session_id);
    size_t outSize = sizeof(*out_info);
    const int rc = c->ops.call_method(
        c->ops.ctx, c->conn, TB376FC_VPU_UC_GET_OUTPUT_INFO,
        &sidScalar, 1u, nullptr, 0u, nullptr, nullptr, out_info, &outSize);
    if (rc != 0) return rc;
    if (outSize < sizeof(*out_info) || out_info->session_id != c->session_id) {
        return -EPROTO;
    }
    c->last_output_info = *out_info;
    return 0;
}

int tb376fc_vpu_ipc_sync_output_map(
    Tb376fcVpuIpcClient *c,
    uint32_t want_gen,
    uint32_t want_bytes) {
    if (!c) return -EINVAL;
    if (c->conn == 0u || c->session_id == 0u || !ops_valid(&c->ops)) return -ENOTCONN;
    if (c->mapped_va != nullptr &&
        c->mapped_gen == want_gen &&
        want_gen != 0u &&
        c->mapped_bytes >= static_cast<size_t>(want_bytes)) {
        return 0;
    }
    const bool wasMapped = (c->mapped_va != nullptr);
    unmap_output_locked(c);
    void *va = nullptr;
    size_t bytes = 0u;
    const int rc = c->ops.map_memory(
        c->ops.ctx, c->conn, TB376FC_VPU_UC_MEM_TYPE_OUTPUT, &va, &bytes);
    if (rc != 0 || va == nullptr || bytes < static_cast<size_t>(want_bytes) || bytes == 0u) {
        if (va != nullptr) {
            c->ops.unmap_memory(c->ops.ctx, c->conn, TB376FC_VPU_UC_MEM_TYPE_OUTPUT, va, bytes);
        }
        return (rc != 0) ? rc : -ENOMEM;
    }
    c->mapped_va = va;
    c->mapped_bytes = bytes;
    c->mapped_gen = want_gen;
    if (wasMapped) {
        c->remap_count += 1u;
    }
    return 0;
}

int tb376fc_vpu_ipc_create_session(
    Tb376fcVpuIpcClient *c,
    const Tb376fcVpuSessionConfig *cfg,
    Tb376fcVpuSessionInfo *out_info) {
    if (!c || !cfg) return -EINVAL;
    if (c->conn == 0u || !ops_valid(&c->ops)) return -ENOTCONN;
    if (c->session_id != 0u) return -EBUSY;

    Tb376fcVpuSessionInfo info;
    memset(&info, 0, sizeof(info));
    size_t outSize = sizeof(info);
    int rc = c->ops.call_method(
        c->ops.ctx, c->conn, TB376FC_VPU_UC_CREATE_SESSION,
        nullptr, 0u, cfg, sizeof(*cfg), nullptr, nullptr, &info, &outSize);
    if (rc != 0) return rc;
    if (outSize < sizeof(info) || info.session_id == 0u) {
        return -EPROTO;
    }

    c->session_id = info.session_id;
    c->session_info = info;

    Tb376fcVpuOutputInfo outMeta;
    rc = tb376fc_vpu_ipc_get_output_info(c, &outMeta);
    if (rc != 0 || outMeta.map_generation == 0u || outMeta.map_bytes == 0u) {
        (void)tb376fc_vpu_ipc_destroy_session(c);
        return (rc != 0) ? rc : -EPROTO;
    }
    rc = tb376fc_vpu_ipc_sync_output_map(c, outMeta.map_generation, outMeta.map_bytes);
    if (rc != 0) {
        (void)tb376fc_vpu_ipc_destroy_session(c);
        return rc;
    }
    if (out_info != nullptr) {
        *out_info = info;
    }
    return 0;
}

int tb376fc_vpu_ipc_decode_frame(
    Tb376fcVpuIpcClient *c,
    const uint8_t *annexb_buf,
    size_t annexb_bytes,
    uint64_t pts_ns,
    uint32_t flags,
    Tb376fcVpuDecodeResult *out_res,
    Tb376fcVpuOutputInfo *out_info) {
    if (!c || !annexb_buf || annexb_bytes == 0u || annexb_bytes > TB376FC_VPU_MAX_NAL_BYTES) {
        return -EINVAL;
    }
    if (c->conn == 0u || c->session_id == 0u || !ops_valid(&c->ops)) {
        return -ENOTCONN;
    }

    const uint64_t scalars[3] = {
        static_cast<uint64_t>(c->session_id),
        pts_ns,
        static_cast<uint64_t>(flags)
    };
    Tb376fcVpuDecodeResult res;
    memset(&res, 0, sizeof(res));
    size_t outSize = sizeof(res);
    int rc = c->ops.call_method(
        c->ops.ctx, c->conn, TB376FC_VPU_UC_DECODE_FRAME,
        scalars, 3u, annexb_buf, annexb_bytes, nullptr, nullptr, &res, &outSize);
    if (out_res != nullptr && outSize >= sizeof(res)) {
        *out_res = res;
    }
    if (rc != 0) {
        return rc;
    }
    if (outSize < sizeof(res) || res.status != TB376FC_VPU_OK) {
        return -EIO;
    }
    if (res.bytes_written == 0ull && res.psc_changed == 0u) {
        if (out_info != nullptr) {
            memset(out_info, 0, sizeof(*out_info));
            out_info->session_id = c->session_id;
            out_info->width = res.width;
            out_info->height = res.height;
            out_info->bytes_written = 0ull;
            out_info->flags = res.flags;
        }
        return 0;
    }

    Tb376fcVpuOutputInfo meta;
    rc = tb376fc_vpu_ipc_get_output_info(c, &meta);
    if (rc != 0) {
        return rc;
    }
    rc = tb376fc_vpu_ipc_sync_output_map(c, meta.map_generation, meta.map_bytes);
    if (rc != 0) {
        return rc;
    }
    if (meta.y_offset > static_cast<uint64_t>(c->mapped_bytes) ||
        meta.uv_offset > static_cast<uint64_t>(c->mapped_bytes)) {
        return -ERANGE;
    }
    if (out_info != nullptr) {
        *out_info = meta;
    }
    return 0;
}

int tb376fc_vpu_ipc_drain_frame(
    Tb376fcVpuIpcClient *c,
    Tb376fcVpuDecodeResult *out_res,
    Tb376fcVpuOutputInfo *out_info) {
    if (!c) return -EINVAL;
    if (c->conn == 0u || c->session_id == 0u || !ops_valid(&c->ops)) {
        return -ENOTCONN;
    }

    const uint64_t scalars[3] = {
        static_cast<uint64_t>(c->session_id),
        0ull,
        static_cast<uint64_t>(TB376FC_VPU_HFI_BUF_FLAG_EOS)
    };
    Tb376fcVpuDecodeResult res;
    memset(&res, 0, sizeof(res));
    size_t outSize = sizeof(res);
    int rc = c->ops.call_method(
        c->ops.ctx, c->conn, TB376FC_VPU_UC_DECODE_FRAME,
        scalars, 3u, nullptr, 0u, nullptr, nullptr, &res, &outSize);
    if (out_res != nullptr && outSize >= sizeof(res)) {
        *out_res = res;
    }
    if (rc != 0) {
        return rc;
    }
    if (outSize < sizeof(res) || res.status != TB376FC_VPU_OK) {
        return -EIO;
    }
    if (res.bytes_written == 0ull) {
        if (out_info != nullptr) {
            memset(out_info, 0, sizeof(*out_info));
            out_info->session_id = c->session_id;
            out_info->width = res.width;
            out_info->height = res.height;
            out_info->bytes_written = 0ull;
            out_info->flags = res.flags;
        }
        return 0;
    }

    Tb376fcVpuOutputInfo meta;
    rc = tb376fc_vpu_ipc_get_output_info(c, &meta);
    if (rc != 0) {
        return rc;
    }
    rc = tb376fc_vpu_ipc_sync_output_map(c, meta.map_generation, meta.map_bytes);
    if (rc != 0) {
        return rc;
    }
    if (meta.y_offset > static_cast<uint64_t>(c->mapped_bytes) ||
        meta.uv_offset > static_cast<uint64_t>(c->mapped_bytes)) {
        return -ERANGE;
    }
    if (out_info != nullptr) {
        *out_info = meta;
    }
    return 0;
}

int tb376fc_vpu_ipc_destroy_session(Tb376fcVpuIpcClient *c) {
    if (!c) return -EINVAL;
    unmap_output_locked(c);
    if (c->session_id == 0u) {
        return 0;
    }
    int rc = 0;
    if (c->conn != 0u && ops_valid(&c->ops)) {
        const uint64_t sidScalar = static_cast<uint64_t>(c->session_id);
        rc = c->ops.call_method(
            c->ops.ctx, c->conn, TB376FC_VPU_UC_DRAIN_AND_DESTROY_SESSION,
            &sidScalar, 1u, nullptr, 0u, nullptr, nullptr, nullptr, nullptr);
        if (rc != 0 && c->ops.service_close != nullptr) {
            /* Failed destroy may leave the kernel UserClient holding a stuck
             * session slot (causing subsequent CREATE_SESSION to fail with -EBUSY).
             * Close the stale connection so clientClose() tears down any orphaned
             * session and recovery opens a clean UserClient connection. */
            c->ops.service_close(c->ops.ctx, c->conn);
            c->conn = 0u;
        }
    }
    c->session_id = 0u;
    memset(&c->session_info, 0, sizeof(c->session_info));
    memset(&c->last_output_info, 0, sizeof(c->last_output_info));
    return rc;
}

}  // extern "C"
