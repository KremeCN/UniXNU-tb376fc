// SPDX-License-Identifier: BSD-2-Clause-Patent
// Userspace IOKit IPC Client for Tb376fcCameraService (<-> )
#include "Tb376fcCameraIpcClient.h"

#include <cstdio>
#include <cstring>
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
kern_return_t IOConnectCallStructMethod(io_connect_t connection,
                                        uint32_t selector,
                                        const void *inputStruct,
                                        size_t inputStructCnt,
                                        void *outputStruct,
                                        size_t *outputStructCnt);
kern_return_t IOConnectMapMemory64(io_connect_t connect,
                                   uint32_t memoryType,
                                   task_port_t intoTask,
                                   mach_vm_address_t *atAddress,
                                   mach_vm_size_t *ofSize,
                                   uint32_t options);
kern_return_t IOConnectUnmapMemory64(io_connect_t connect,
                                     uint32_t memoryType,
                                     task_port_t fromTask,
                                     mach_vm_address_t atAddress);
}

static constexpr uint32_t kTb376fcIOMapAnywhere = 0x00000001u;
static constexpr uint32_t kTb376fcIOMapReadOnly = 0x00001000u;

namespace {

static int apple_iokit_service_open(void * /*ctx*/, const char *service_name, uintptr_t *out_conn) {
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
        return -EIO;
    }
    *out_conn = static_cast<uintptr_t>(conn);
    return 0;
}

static void apple_iokit_service_close(void * /*ctx*/, uintptr_t conn) {
    if (conn != 0u) {
        IOServiceClose(static_cast<io_connect_t>(conn));
    }
}

static int apple_iokit_call_struct(void * /*ctx*/,
                                   uintptr_t conn,
                                   uint32_t selector,
                                   const void *in_buf,
                                   size_t in_bytes,
                                   void *out_buf,
                                   size_t *inout_out_bytes) {
    if (conn == 0u) return -EBADF;
    kern_return_t kr = IOConnectCallStructMethod(
        static_cast<io_connect_t>(conn),
        selector,
        in_buf,
        in_bytes,
        out_buf,
        inout_out_bytes);
    return tb376fc_cam_ipc_map_ioreturn(static_cast<int32_t>(kr));
}

static int apple_iokit_map_memory(void * /*ctx*/,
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
        kTb376fcIOMapAnywhere | kTb376fcIOMapReadOnly);
    if (kr != KERN_SUCCESS || addr == 0u || sz == 0u) {
        return -ENOMEM;
    }
    *out_va = reinterpret_cast<void *>(static_cast<uintptr_t>(addr));
    *out_bytes = static_cast<size_t>(sz);
    return 0;
}

static void apple_iokit_unmap_memory(void * /*ctx*/,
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

static Tb376fcCamIpcOps default_iokit_ops() {
    Tb376fcCamIpcOps o{};
    o.ctx = nullptr;
    o.service_open = apple_iokit_service_open;
    o.service_close = apple_iokit_service_close;
    o.call_struct = apple_iokit_call_struct;
    o.map_memory = apple_iokit_map_memory;
    o.unmap_memory = apple_iokit_unmap_memory;
    return o;
}

} // namespace
#endif

extern "C" {

int tb376fc_cam_ipc_map_ioreturn(int32_t kr) {
    if (kr == 0) {
        return 0;
    }
    switch (static_cast<uint32_t>(kr)) {
        case 0xe00002bdu: /* kIOReturnNoMemory */
            return -ENOMEM;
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
        case 0xe00002ebu: /* kIOReturnAborted */
            return -ECANCELED;
        default:
            return -EIO;
    }
}

bool tb376fc_cam_ipc_is_ring_streaming(const Tb376fcCamIpcClient *client) {
    if (!client || !client->powered_on || !client->ring_mapped || !client->ring_va) {
        return false;
    }
    const auto *hdr = reinterpret_cast<const Tb376fcCamIpcRingHeader *>(client->ring_va);
    const uint32_t st = __atomic_load_n(&hdr->active_state, __ATOMIC_ACQUIRE);
    return st == TB376FC_CAM_RING_STATE_STREAMING;
}

bool tb376fc_cam_ipc_is_terminal_dequeue_error(int rc) {
    return (rc == -ESHUTDOWN) || (rc == -ENOTCONN);
}

void tb376fc_cam_ipc_init(Tb376fcCamIpcClient *client, const Tb376fcCamIpcOps *ops) {
    if (!client) return;
    memset(client, 0, sizeof(*client));
    if (ops) {
        client->ops = *ops;
    }
#if defined(__APPLE__)
    else {
        client->ops = default_iokit_ops();
    }
#endif
}

int tb376fc_cam_ipc_open_stream(Tb376fcCamIpcClient *client,
                                Tb376fcCamIpcSensorSlot slot,
                                Tb376fcCamIpcModeId mode_id,
                                uint32_t fps_num,
                                uint32_t flags,
                                Tb376fcCamIpcOpenResp *out_open_resp) {
    if (!client || !client->ops.service_open || !client->ops.call_struct ||
        !client->ops.map_memory || !client->ops.service_close) {
        return -EINVAL;
    }

    // Ensure clean closed state first
    if (client->service_opened || client->powered_on || client->ring_mapped) {
        tb376fc_cam_ipc_close_stream(client, NULL);
    }

    uintptr_t conn = 0u;
    int rc = client->ops.service_open(client->ops.ctx, TB376FC_CAM_IPC_SERVICE_NAME, &conn);
    if (rc != 0 || conn == 0u) {
        return (rc != 0) ? rc : -ENODEV;
    }
    client->conn = conn;
    client->service_opened = true;

    Tb376fcCamIpcOpenReq req{};
    req.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
    req.sensor_slot = static_cast<uint32_t>(slot);
    req.mode_id = static_cast<uint32_t>(mode_id);
    req.fps_num = (fps_num > 0u) ? fps_num : 30u;
    req.flags = flags;

    Tb376fcCamIpcOpenResp resp{};
    size_t resp_sz = sizeof(resp);
    rc = client->ops.call_struct(
        client->ops.ctx, conn, TB376FC_CAM_SEL_OPEN_POWER_ON,
        &req, sizeof(req), &resp, &resp_sz);
    if (rc != 0 || resp_sz < sizeof(resp) || resp.status != 0 ||
        resp.abi_version != TB376FC_CAM_IPC_ABI_VERSION ||
        resp.slot_count != TB376FC_CAM_IPC_RING_SLOTS ||
        resp.ring_total_bytes < TB376FC_CAM_IPC_RING_HEADER_BYTES) {
        tb376fc_cam_ipc_close_stream(client, NULL);
        return (resp.status < 0) ? resp.status : ((rc != 0) ? rc : -EPROTO);
    }
    client->powered_on = true;
    client->open_resp = resp;
    client->mem_type = resp.mem_type;

    Tb376fcCamIpcRingInfo rinfo{};
    size_t rinfo_sz = sizeof(rinfo);
    rc = client->ops.call_struct(
        client->ops.ctx, conn, TB376FC_CAM_SEL_MAP_RING,
        NULL, 0u, &rinfo, &rinfo_sz);
    if (rc != 0 || rinfo_sz < sizeof(rinfo) ||
        rinfo.magic != TB376FC_CAM_IPC_RING_MAGIC ||
        rinfo.abi_version != TB376FC_CAM_IPC_ABI_VERSION ||
        rinfo.slot_count != TB376FC_CAM_IPC_RING_SLOTS ||
        rinfo.ring_total_bytes < TB376FC_CAM_IPC_RING_HEADER_BYTES) {
        tb376fc_cam_ipc_close_stream(client, NULL);
        return (rc != 0) ? rc : -EPROTO;
    }
    client->ring_info = rinfo;

    void *va = NULL;
    size_t mapped_bytes = 0u;
    rc = client->ops.map_memory(client->ops.ctx, conn, rinfo.mem_type, &va, &mapped_bytes);
    if (rc != 0 || !va || mapped_bytes < rinfo.ring_total_bytes) {
        if (va && client->ops.unmap_memory) {
            client->ops.unmap_memory(client->ops.ctx, conn, rinfo.mem_type, va, mapped_bytes);
        }
        tb376fc_cam_ipc_close_stream(client, NULL);
        return (rc != 0) ? rc : -ENOMEM;
    }

    // Validate ring header magic in mapped memory
    const auto *hdr = reinterpret_cast<const Tb376fcCamIpcRingHeader *>(va);
    if (hdr->magic != TB376FC_CAM_IPC_RING_MAGIC ||
        hdr->abi_version != TB376FC_CAM_IPC_ABI_VERSION) {
        if (client->ops.unmap_memory) {
            client->ops.unmap_memory(client->ops.ctx, conn, rinfo.mem_type, va, mapped_bytes);
        }
        tb376fc_cam_ipc_close_stream(client, NULL);
        return -EPROTO;
    }

    client->ring_va = va;
    client->ring_bytes = mapped_bytes;
    client->ring_mapped = true;
    client->last_seq = 0u;

    if (out_open_resp) {
        *out_open_resp = resp;
    }
    return 0;
}

int tb376fc_cam_ipc_close_stream(Tb376fcCamIpcClient *client,
                                 Tb376fcCamIpcCloseResp *out_close_resp) {
    if (!client) return -EINVAL;
    int rc = 0;

    if (client->ring_mapped && client->ring_va && client->ops.unmap_memory) {
        client->ops.unmap_memory(client->ops.ctx, client->conn, client->mem_type, client->ring_va, client->ring_bytes);
    }
    client->ring_va = NULL;
    client->ring_bytes = 0u;
    client->ring_mapped = false;

    if (client->service_opened && client->conn != 0u && client->ops.call_struct) {
        Tb376fcCamIpcCloseReq req{};
        req.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        Tb376fcCamIpcCloseResp resp{};
        size_t resp_sz = sizeof(resp);
        int crc = client->ops.call_struct(
            client->ops.ctx, client->conn, TB376FC_CAM_SEL_CLOSE_POWER_OFF,
            &req, sizeof(req), &resp, &resp_sz);
        if (crc != 0) {
            rc = crc;
        } else if (out_close_resp && resp_sz >= sizeof(resp)) {
            *out_close_resp = resp;
        }
    }
    client->powered_on = false;

    if (client->service_opened && client->conn != 0u && client->ops.service_close) {
        client->ops.service_close(client->ops.ctx, client->conn);
    }
    client->conn = 0u;
    client->service_opened = false;
    client->last_seq = 0u;
    return rc;
}

int tb376fc_cam_ipc_dequeue_frame(Tb376fcCamIpcClient *client,
                                  uint32_t timeout_ms,
                                  uint32_t flags,
                                  Tb376fcCamIpcFrameMeta *out_meta,
                                  const uint8_t **out_slot_ptr,
                                  size_t *out_slot_bytes,
                                  uint32_t *out_gen_before) {
    if (!client || !client->powered_on || !client->ring_mapped || !client->ring_va || !client->ops.call_struct) {
        return -EINVAL;
    }
    if (!tb376fc_cam_ipc_is_ring_streaming(client)) {
        return -ESHUTDOWN;
    }

    Tb376fcCamIpcDequeueReq req{};
    req.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
    req.timeout_ms = (timeout_ms > 1500u) ? 1500u : timeout_ms;
    req.last_seq = client->last_seq;
    req.flags = flags;

    Tb376fcCamIpcFrameMeta meta{};
    size_t meta_sz = sizeof(meta);
    int rc = client->ops.call_struct(
        client->ops.ctx, client->conn, TB376FC_CAM_SEL_DEQUEUE_FRAME,
        &req, sizeof(req), &meta, &meta_sz);
    if (rc != 0) {
        if (!tb376fc_cam_ipc_is_ring_streaming(client)) {
            return -ESHUTDOWN;
        }
        return rc;
    }
    if (meta_sz < sizeof(meta) || meta.magic != TB376FC_CAM_IPC_FRAME_MAGIC ||
        meta.abi_version != TB376FC_CAM_IPC_ABI_VERSION) {
        return -EPROTO;
    }
    if (meta.seq == 0u || meta.slot_index >= TB376FC_CAM_IPC_RING_SLOTS) {
        return -EAGAIN;
    }

    // Strict bounds check against mapped ring size (prevent OOB from malformed metadata)
    const uint64_t end_off = static_cast<uint64_t>(meta.slot_offset) + static_cast<uint64_t>(meta.payload_bytes);
    if (meta.slot_offset < TB376FC_CAM_IPC_RING_HEADER_BYTES ||
        meta.payload_bytes == 0u ||
        end_off > static_cast<uint64_t>(client->ring_bytes)) {
        return -ERANGE;
    }

    const auto *hdr = reinterpret_cast<const Tb376fcCamIpcRingHeader *>(client->ring_va);
    const uint32_t gen = __atomic_load_n(&hdr->slot_gen[meta.slot_index], __ATOMIC_ACQUIRE);
    if ((gen & 1u) != 0u) {
        // Odd generation means DMA/header update is currently in progress
        return -EAGAIN;
    }
    // Guard against >= 6-frame ring wraparound during userspace preemption: verify the slot's
    // published sequence still matches `meta.seq` and `slot_gen` did not change around the read.
    const uint64_t slot_seq = __atomic_load_n(&hdr->slots[meta.slot_index].seq, __ATOMIC_ACQUIRE);
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    const uint32_t gen_check = __atomic_load_n(&hdr->slot_gen[meta.slot_index], __ATOMIC_ACQUIRE);
    if (gen_check != gen || slot_seq != meta.seq) {
        return -EAGAIN;
    }

    client->last_seq = meta.seq;
    if (out_meta) *out_meta = meta;
    if (out_slot_ptr) {
        *out_slot_ptr = reinterpret_cast<const uint8_t *>(client->ring_va) + meta.slot_offset;
    }
    if (out_slot_bytes) {
        *out_slot_bytes = meta.payload_bytes;
    }
    if (out_gen_before) {
        *out_gen_before = gen;
    }
    return 0;
}

bool tb376fc_cam_ipc_verify_slot_gen(const Tb376fcCamIpcClient *client,
                                     uint32_t slot_index,
                                     uint32_t gen_before) {
    if (!client || !client->ring_mapped || !client->ring_va || slot_index >= TB376FC_CAM_IPC_RING_SLOTS) {
        return false;
    }
    if ((gen_before & 1u) != 0u) return false;
    const auto *hdr = reinterpret_cast<const Tb376fcCamIpcRingHeader *>(client->ring_va);
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    const uint32_t gen_after = __atomic_load_n(&hdr->slot_gen[slot_index], __ATOMIC_ACQUIRE);
    return gen_after == gen_before;
}

int tb376fc_cam_ipc_set_ae_gain(Tb376fcCamIpcClient *client,
                                uint32_t exposure_lines,
                                uint32_t gain_x256,
                                Tb376fcCamIpcAeGainResp *out_resp) {
    if (!client || !client->powered_on || !client->ops.call_struct) {
        return -EINVAL;
    }
    Tb376fcCamIpcAeGainReq req{};
    req.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
    req.exposure_lines = exposure_lines;
    req.gain_x256 = gain_x256;

    Tb376fcCamIpcAeGainResp resp{};
    size_t resp_sz = sizeof(resp);
    int rc = client->ops.call_struct(
        client->ops.ctx, client->conn, TB376FC_CAM_SEL_SET_AE_GAIN,
        &req, sizeof(req), &resp, &resp_sz);
    if (rc != 0) return rc;
    if (resp_sz < sizeof(resp) || resp.status != 0) {
        return (resp.status < 0) ? resp.status : -EPROTO;
    }
    if (out_resp) *out_resp = resp;
    return 0;
}

int tb376fc_cam_ipc_set_focus(Tb376fcCamIpcClient *client,
                              uint32_t dac,
                              uint32_t flags,
                              Tb376fcCamIpcFocusResp *out_resp) {
    if (!client || !client->powered_on || !client->ops.call_struct) {
        return -EINVAL;
    }
    Tb376fcCamIpcFocusReq req{};
    req.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
    req.dac = dac;
    req.flags = flags;

    Tb376fcCamIpcFocusResp resp{};
    size_t resp_sz = sizeof(resp);
    int rc = client->ops.call_struct(
        client->ops.ctx, client->conn, TB376FC_CAM_SEL_SET_FOCUS,
        &req, sizeof(req), &resp, &resp_sz);
    if (rc != 0) return rc;
    if (resp_sz < sizeof(resp)) {
        return -EPROTO;
    }
    if (out_resp) *out_resp = resp;
    if (resp.status != 0) {
        return (resp.status < 0) ? resp.status : -EPROTO;
    }
    return 0;
}

int tb376fc_cam_ipc_set_mode(Tb376fcCamIpcClient *client,
                             Tb376fcCamIpcSensorSlot slot,
                             Tb376fcCamIpcModeId mode_id,
                             uint32_t fps_num,
                             uint32_t flags,
                             Tb376fcCamIpcModeResp *out_resp) {
    if (!client || !client->service_opened || !client->ops.call_struct) {
        return -EINVAL;
    }
    Tb376fcCamIpcModeReq req{};
    req.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
    req.sensor_slot = static_cast<uint32_t>(slot);
    req.mode_id = static_cast<uint32_t>(mode_id);
    req.fps_num = (fps_num > 0u) ? fps_num : 30u;
    req.flags = flags;

    Tb376fcCamIpcModeResp resp{};
    size_t resp_sz = sizeof(resp);
    int rc = client->ops.call_struct(
        client->ops.ctx, client->conn, TB376FC_CAM_SEL_SET_MODE,
        &req, sizeof(req), &resp, &resp_sz);
    if (rc != 0) return rc;
    if (resp_sz < sizeof(resp) || resp.status != 0) {
        return (resp.status < 0) ? resp.status : -EPROTO;
    }
    if (out_resp) *out_resp = resp;
    return 0;
}

int tb376fc_cam_ipc_probe_zero_power(const Tb376fcCamIpcOps *ops,
                                     Tb376fcCamIpcModeResp *out_resp) {
    Tb376fcCamIpcClient probe{};
    tb376fc_cam_ipc_init(&probe, ops);
    if (!probe.ops.service_open || !probe.ops.call_struct || !probe.ops.service_close) {
        return -EINVAL;
    }

    uintptr_t conn = 0u;
    int rc = probe.ops.service_open(probe.ops.ctx, TB376FC_CAM_IPC_SERVICE_NAME, &conn);
    if (rc != 0 || conn == 0u) {
        return (rc != 0) ? rc : -ENODEV;
    }
    probe.conn = conn;
    probe.service_opened = true;

    Tb376fcCamIpcModeResp resp{};
    rc = tb376fc_cam_ipc_set_mode(
        &probe, TB376FC_CAM_SLOT_FRONT, TB376FC_CAM_MODE_FULL_4X3, 30u, 0u, &resp);
    if (rc == 0 && resp.abi_version != TB376FC_CAM_IPC_ABI_VERSION) {
        rc = -EPROTO;
    }

    probe.ops.service_close(probe.ops.ctx, probe.conn);
    probe.conn = 0u;
    probe.service_opened = false;

    if (rc == 0 && out_resp) {
        *out_resp = resp;
    }
    return rc;
}

static size_t sanitize_e2e_log_req(const char *line, Tb376fcCamIpcE2eLogReq *req) {
    if (!line || !req || line[0] == '\0') {
        return 0u;
    }
    std::memset(req, 0, sizeof(*req));
    size_t w = 0u;
    for (size_t i = 0u; line[i] != '\0' && w < TB376FC_CAM_IPC_E2E_LOG_MAX_TEXT; ++i) {
        unsigned char c = static_cast<unsigned char>(line[i]);
        if (c == '\r' || c == '\n' || c == '\t') {
            if (w > 0u && req->text[w - 1u] != ' ') {
                req->text[w++] = ' ';
            }
        } else if (c >= 0x20u && c <= 0x7eu) {
            req->text[w++] = static_cast<char>(c);
        } else {
            req->text[w++] = '?';
        }
    }
    while (w > 0u && req->text[w - 1u] == ' ') {
        --w;
    }
    req->text[w] = '\0';
    req->length = static_cast<uint32_t>(w);
    req->flags = 0u;
    return w;
}

int tb376fc_cam_ipc_e2e_log(const Tb376fcCamIpcOps *ops, const char *line) {
    Tb376fcCamIpcE2eLogReq req{};
    if (sanitize_e2e_log_req(line, &req) == 0u) {
        return 0;
    }

    Tb376fcCamIpcClient cli{};
    tb376fc_cam_ipc_init(&cli, ops);
    if (!cli.ops.service_open || !cli.ops.call_struct || !cli.ops.service_close) {
        return -EINVAL;
    }

    uintptr_t conn = 0u;
    int rc = cli.ops.service_open(cli.ops.ctx, TB376FC_CAM_IPC_SERVICE_NAME, &conn);
    if (rc != 0 || conn == 0u) {
        return (rc != 0) ? rc : -ENODEV;
    }

    rc = cli.ops.call_struct(
        cli.ops.ctx, conn, TB376FC_CAM_SEL_E2E_LOG,
        &req, sizeof(req), NULL, NULL);

    cli.ops.service_close(cli.ops.ctx, conn);
    return rc;
}

int tb376fc_cam_ipc_e2e_log_on_client(Tb376fcCamIpcClient *client, const char *line) {
    Tb376fcCamIpcE2eLogReq req{};
    if (sanitize_e2e_log_req(line, &req) == 0u) {
        return 0;
    }
    if (client && client->service_opened && client->conn != 0u && client->ops.call_struct) {
        return client->ops.call_struct(
            client->ops.ctx, client->conn, TB376FC_CAM_SEL_E2E_LOG,
            &req, sizeof(req), NULL, NULL);
    }
    return tb376fc_cam_ipc_e2e_log(client ? &client->ops : nullptr, line);
}

uint32_t tb376fc_cam_bp_parse_pin_max(const char *env_val, uint32_t default_val) {
    if (!env_val || env_val[0] == '\0') {
        return default_val;
    }
    uint32_t acc = 0u;
    for (size_t i = 0u; env_val[i] != '\0'; ++i) {
        const unsigned char ch = static_cast<unsigned char>(env_val[i]);
        if (ch < '0' || ch > '9') {
            return default_val;
        }
        const uint32_t digit = static_cast<uint32_t>(ch - '0');
        if (acc > TB376FC_CAM_BP_MAX_PIN_LIMIT) {
            acc = TB376FC_CAM_BP_MAX_PIN_LIMIT + 1u;
        } else {
            acc = acc * 10u + digit;
        }
    }
    if (acc > TB376FC_CAM_BP_MAX_PIN_LIMIT) {
        return TB376FC_CAM_BP_MAX_PIN_LIMIT;
    }
    return acc;
}

void tb376fc_cam_bp_init(Tb376fcCamBpState *st) {
    if (!st) return;
    st->consec_skips = 0u;
    st->total_skips = 0u;
}

bool tb376fc_cam_bp_should_skip(const Tb376fcCamBpConfig *cfg,
                                Tb376fcCamBpState *st,
                                uint32_t retained_pinned) {
    if (!cfg || !st || cfg->pin_threshold == 0u) {
        return false;
    }
    if (retained_pinned < cfg->pin_threshold) {
        st->consec_skips = 0u;
        return false;
    }
    if (st->consec_skips < cfg->max_consec_skips) {
        st->consec_skips += 1u;
        st->total_skips += 1u;
        return true;
    }
    return false;
}

void tb376fc_cam_bp_on_send(Tb376fcCamBpState *st) {
    if (!st) return;
    st->consec_skips = 0u;
}

uint32_t tb376fc_cam_hb_delta_us(uint64_t start_ns, uint64_t end_ns) {
    if (end_ns <= start_ns) {
        return 0u;
    }
    const uint64_t us = (end_ns - start_ns) / UINT64_C(1000);
    return (us > static_cast<uint64_t>(UINT32_MAX)) ? UINT32_MAX : static_cast<uint32_t>(us);
}

void tb376fc_cam_hb_reset(Tb376fcCamHbWindow *w, uint64_t now_ns) {
    if (!w) return;
    std::memset(w, 0, sizeof(*w));
    w->win_start_ns = now_ns;
}

void tb376fc_cam_hb_record_pin(Tb376fcCamHbWindow *w,
                               uint32_t ret_pin,
                               uint32_t busy_hold) {
    if (!w) return;
    if (ret_pin > w->ret_pin_max) w->ret_pin_max = ret_pin;
    if (busy_hold > w->busy_hold_max) w->busy_hold_max = busy_hold;
}

void tb376fc_cam_hb_record_send(Tb376fcCamHbWindow *w,
                                uint32_t e2s_us,
                                uint32_t copy_us,
                                uint32_t isp_us,
                                uint32_t ret_pin,
                                uint32_t busy_hold) {
    if (!w) return;
    w->e2s_sum_us += e2s_us;
    if (e2s_us > w->e2s_max_us) w->e2s_max_us = e2s_us;
    w->copy_sum_us += copy_us;
    w->isp_sum_us += isp_us;
    w->frames_sent += 1u;
    tb376fc_cam_hb_record_pin(w, ret_pin, busy_hold);
}

bool tb376fc_cam_hb_should_emit(const Tb376fcCamHbWindow *w, uint64_t now_ns) {
    if (!w || w->win_start_ns == 0u || now_ns < w->win_start_ns) {
        return false;
    }
    return (now_ns - w->win_start_ns) >= TB376FC_CAM_HB_INTERVAL_NS;
}

size_t tb376fc_cam_hb_format(const Tb376fcCamHbWindow *w,
                             uint32_t slot,
                             char *out,
                             size_t out_cap) {
    if (!w || !out || out_cap == 0u) {
        return 0u;
    }
    const uint32_t f = w->frames_sent;
    const uint32_t e2sAvgMs = (f > 0u) ? static_cast<uint32_t>(((w->e2s_sum_us / f) + 500ULL) / 1000ULL) : 0u;
    const uint32_t e2sMaxMs = static_cast<uint32_t>((static_cast<uint64_t>(w->e2s_max_us) + 500ULL) / 1000ULL);
    const uint32_t cpAvgUs  = (f > 0u) ? static_cast<uint32_t>(w->copy_sum_us / f) : 0u;
    const uint32_t ispAvgMs = (f > 0u) ? static_cast<uint32_t>(((w->isp_sum_us / f) + 500ULL) / 1000ULL) : 0u;
    const int n = std::snprintf(
        out, out_cap,
        "uvc hb slot=%u f=%u e2s=%u/%u cp=%uus isp=%u pin=%u/%u bp=%u bsy=%u skp=%u",
        static_cast<unsigned>(slot),
        static_cast<unsigned>(f),
        static_cast<unsigned>(e2sAvgMs),
        static_cast<unsigned>(e2sMaxMs),
        static_cast<unsigned>(cpAvgUs),
        static_cast<unsigned>(ispAvgMs),
        static_cast<unsigned>(w->ret_pin_max),
        static_cast<unsigned>(w->busy_hold_max),
        static_cast<unsigned>(w->bp_skips),
        static_cast<unsigned>(w->busy_drops),
        static_cast<unsigned>(w->seq_skips));
    if (n <= 0) {
        out[0] = '\0';
        return 0u;
    }
    const size_t len = static_cast<size_t>(n);
    return (len >= out_cap) ? (out_cap - 1u) : len;
}

} // extern "C"
