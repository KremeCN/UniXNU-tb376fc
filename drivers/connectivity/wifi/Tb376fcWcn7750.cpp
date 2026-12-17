/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
 * WCN7750 Wi-Fi — Live Hardware XNU 24A446 Runtime:
 *   - Fail-closed boot-arg gated tb376fc_wifi_probe() & tb376fc_wifi_start()
 *   - WLFW/PAS Bringup: UFS SHNGFW01 firmware load + CB10 SMMU + RPMh/QMP + WPSS PAS (pas_id=6)
 *               + SMP2P (in=617,out=616) + GLINK "IPCRTR" + QMI WLFW (0x45) -> MISSION_MODE
 *   - CE/HTC/WMI Datapath: SMP2P wlan_soc_wake + 0x41e00000 CE0..CE7 SRNG + HTC + WMI 2.4G/5G AP Scan
 *               -> deduplicated RSSI-sorted [tb376fc-wifi-scan] table in boot.log + kern.ctl
 *   - Association & Interface: IOService("wlan") + BSD en1 + WPA2-PSK/WPA3-SAE association readiness
 *
 * Strictly general-regs-only: 0 FP/SIMD, 0 __mod_init_func, 0 ';' in inline asm.
 */

#include "Tb376fcWcn7750Internal.h"
#include "Tb376fcUfsFwApi.h"
#include "Tb376fcWifiApple80211.h"
#include "Tb376fcWifiProto.h"
#include "Tb376fcWcn7750Datapath.h"
#include "Tb376fcWifiProbe.h"
#include "Tb376fcWifiPs.h"

#if !defined(TB376FC_WIFI_HOST_TEST) || !TB376FC_WIFI_HOST_TEST
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IORegistryEntry.h>
#include <IOKit/IOService.h>
#include <pexpert/pexpert.h>

extern "C" {
#include <string.h>
#include <sys/errno.h>
#include <sys/kern_control_private.h>
#include <sys/kern_event.h>
#include <sys/kpi_mbuf.h>
#include <sys/socket.h>
#include <sys/sockio.h>
#include <sys/random.h>
#include <sys/systm.h>
#include <net/bpf.h>
#include <net/ethernet.h>
#include <net/if.h>
#include <net/if_ether.h>
#include <net/if_media.h>
#include <net/if_types.h>
#include <net/kpi_interface.h>
#include <net/route.h>
#include <net/route_private.h>
#include <netinet/in.h>

extern "C" int rtrequest_scoped(
    int req, struct sockaddr *dst, struct sockaddr *gateway,
    struct sockaddr *netmask, int flags, struct rtentry **ret_nrt,
    unsigned int ifscope);

extern int  tb376fc_wifi_iokit_publish(const uint8_t mac[6]);
extern void tb376fc_wifi_iokit_update_mac(const uint8_t mac[6]);
extern void tb376fc_wifi_iokit_update_state(uint32_t power_on, uint32_t associated);
extern uint32_t tb376fc_wifi_iouc_broadcast_event(
    uint32_t event_code, const void *payload, uint32_t payload_len);
extern volatile uint32_t tb376fc_display_panel_powered __attribute__((weak_import));
extern volatile uint32_t tb376fc_s2idle_current_state __attribute__((weak_import));
extern volatile uint32_t native_touch_seq __attribute__((weak_import));
extern volatile uint32_t native_touch_count __attribute__((weak_import));
extern volatile int native_touch_ids[10] __attribute__((weak_import));

extern kern_return_t kernel_thread_start(
    void (*continuation)(void *, int),
    void *parameter,
    thread_t *new_thread);
extern void thread_deallocate(thread_t thread);
extern errno_t ether_attach_inet(ifnet_t ifp, protocol_family_t protocol_family);
extern errno_t ether_attach_inet6(ifnet_t ifp, protocol_family_t protocol_family);
/* Internal XNU KPI (bsd/sys/kern_event_private.h, T _kev_post_msg in kern_event.o):
 * public kev_msg_post() rejects vendor_code == KEV_VENDOR_APPLE (1) < min_vendor (1000) with EINVAL! */
extern int kev_post_msg(struct kev_msg *event);
struct net_event_data;
extern int dlil_post_msg(
    ifnet_t ifp,
    u_int32_t event_subclass,
    u_int32_t event_code,
    struct net_event_data *event_data,
    u_int32_t event_datalen,
    boolean_t raw);

/* Weak fallbacks so Wi-Fi links cleanly even if the UFS data driver is omitted */
__attribute__((weak)) int tb376fc_ufs_fw_ready(void) {
    return 0;
}
__attribute__((weak)) int tb376fc_ufs_fw_read(
    const char *relpath,
    void *dst,
    size_t dst_cap,
    size_t *out_size) {
    (void)relpath;
    (void)dst;
    (void)dst_cap;
    if (out_size) *out_size = 0u;
    return TB376FC_UFS_FW_ERR_NODEV;
}
}
#endif

using namespace tb376fc_wifi_priv;

/* Exported POD globals (BSS / zero-init -> 0 __mod_init_func) */
extern "C" {
volatile uint32_t tb376fc_wifi_boot_mode = 0u;
volatile int32_t tb376fc_wifi_last_rc = TB376FC_WIFI_ERR_DISABLED;
volatile uint32_t tb376fc_wifi_wlfw_state = 0u;
volatile uint32_t tb376fc_wifi_scan_ap_count = 0u;
volatile uint32_t tb376fc_wifi_smmu_cb10_fsr = 0u;
volatile uint32_t tb376fc_wifi_smmu_sgfsr = 0u;
volatile uint32_t tb376fc_wifi_stage1_done = 0u;
}

namespace {

static Tb376fcWifiWlfwSession gWlfw;
static Tb376fcWifiWmiCtx gWmi;
static Tb376fcWifiScanTable gScanTbl;
static Tb376fcWifiAssocCtx gAssoc;
static char gFormattedScanBuf[8192];
static size_t gFormattedScanLen = 0u;
static uint32_t gStateSpin = 0u;

static void lockStateSpin(void) {
    while (__atomic_exchange_n(&gStateSpin, 1u, __ATOMIC_ACQUIRE) != 0u) {
#if !defined(TB376FC_WIFI_HOST_TEST) || !TB376FC_WIFI_HOST_TEST
        IODelay(1u);
#endif
    }
}

static void unlockStateSpin(void) {
    __atomic_store_n(&gStateSpin, 0u, __ATOMIC_RELEASE);
}

#if !defined(TB376FC_WIFI_HOST_TEST) || !TB376FC_WIFI_HOST_TEST
static const uint8_t kDefaultStaMac[6] = { 0x02u, 0x00u, 0x00u, 0x37u, 0x6fu, 0xc1u };
static Tb376fcWifiRoProbeReport gRoProbe;

static bool smp2pStrEq16(const volatile char *a, const char *b) {
    for (size_t i = 0u; i < 16u; ++i) {
        const char ca = a[i];
        if (ca != b[i]) return false;
        if (ca == '\0') return true;
    }
    return b[16] == '\0';
}

/* Exact smp2p.ko struct smp2p_smem_item layout: 20B (0x14) header (flags @ +0x10), 16 * 20B entries = 340B */
static constexpr size_t kSmp2pHdrBytes = 20u;
static constexpr size_t kSmp2pItemAllocBytes = 340u;

static bool smp2pReadEntry(const void *smem_item, size_t bytes, const char *name, uint32_t *out_val) {
    if (!smem_item || !name || !out_val || bytes < kSmp2pHdrBytes) return false;
    const volatile uint8_t *p = static_cast<const volatile uint8_t *>(smem_item);
    if (rdLe32(p + 0u) != 0x504d5324u || p[4] != 1u) return false; /* "$SMP" v1 */
    const uint16_t cnt = rdLe16(p + 14u);
    if (cnt > 16u || kSmp2pHdrBytes + static_cast<size_t>(cnt) * 20u > bytes) return false;
    for (uint16_t i = 0u; i < cnt; ++i) {
        const volatile uint8_t *ent = p + kSmp2pHdrBytes + static_cast<size_t>(i) * 20u;
        if (smp2pStrEq16(reinterpret_cast<const volatile char *>(ent), name)) {
            *out_val = rdLe32(ent + 16u);
            return true;
        }
    }
    return false;
}

static bool smp2pWriteOrAllocEntry(
    void *smem_item,
    size_t bytes,
    const char *name,
    uint32_t val,
    const Tb376fcIpc2MmioOps *ipcc_ops) {
    if (!smem_item || !name || bytes < kSmp2pHdrBytes + 20u) return false;
    volatile uint8_t *p = static_cast<volatile uint8_t *>(smem_item);
    if (rdLe32(p + 0u) != 0x504d5324u) {
        /* Initialize outbound APPS->WPSS "$SMP" v1 header (20B) via volatile stores (0 _bzero / 0 dc zva!) */
        wcnZero(p, bytes);
        wrLe32(p + 0u, 0x504d5324u);
        p[4] = 1u;
        p[5] = 1u; /* SMP2P_FEATURE_SSR_ACK */
        wrLe16(p + 8u, TB376FC_IPC2_SMEM_HOST_APPS);
        wrLe16(p + 10u, TB376FC_IPC2_SMEM_HOST_WPSS);
        wrLe16(p + 12u, 16u); /* max entries */
        wrLe16(p + 14u, 0u);  /* valid entries */
        wrLe32(p + 16u, 0u);  /* flags */
    }
    uint16_t cnt = rdLe16(p + 14u);
    if (cnt > 16u || kSmp2pHdrBytes + static_cast<size_t>(cnt) * 20u > bytes) return false;
    for (uint16_t i = 0u; i < cnt; ++i) {
        volatile uint8_t *ent = p + kSmp2pHdrBytes + static_cast<size_t>(i) * 20u;
        if (smp2pStrEq16(reinterpret_cast<const volatile char *>(ent), name)) {
            wrLe32(ent + 16u, val);
            __atomic_thread_fence(__ATOMIC_SEQ_CST);
            if (ipcc_ops) {
                (void)tb376fc_ipc2_ipcc_trigger_tx(
                    ipcc_ops, TB376FC_IPC2_IPCC_CLIENT_WPSS, TB376FC_IPC2_IPCC_SIG_SMP2P);
            }
            return true;
        }
    }
    if (cnt < 16u && kSmp2pHdrBytes + static_cast<size_t>(cnt + 1u) * 20u <= bytes) {
        volatile uint8_t *ent = p + kSmp2pHdrBytes + static_cast<size_t>(cnt) * 20u;
        wcnZero(ent, 20u);
        const size_t nlen = wcnStrLen(name);
        wcnCopy(ent, name, (nlen < 15u) ? nlen : 15u);
        wrLe32(ent + 16u, val);
        __atomic_thread_fence(__ATOMIC_RELEASE);
        wrLe16(p + 14u, static_cast<uint16_t>(cnt + 1u));
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        if (ipcc_ops) {
            (void)tb376fc_ipc2_ipcc_trigger_tx(
                ipcc_ops, TB376FC_IPC2_IPCC_CLIENT_WPSS, TB376FC_IPC2_IPCC_SIG_SMP2P);
        }
        return true;
    }
    return false;
}
#endif

}  // namespace

/* ========================================================================== */
/* 1. Public Status & Scan Query APIs (Host + XNU Shared)                     */
/* ========================================================================== */

extern "C" uint32_t tb376fc_wifi_get_scan_count(void) {
    return __atomic_load_n(&tb376fc_wifi_scan_ap_count, __ATOMIC_ACQUIRE);
}

extern "C" int tb376fc_wifi_get_status(Tb376fcWifiStatusSnapshot *out_status) {
    if (!out_status) {
        return TB376FC_WIFI_ERR_ARG;
    }
    lockStateSpin();
    wcnZero(out_status, sizeof(*out_status));
    out_status->magic = 0x57373735u; /* 'W775' */
    out_status->boot_mode = tb376fc_wifi_boot_mode;
    out_status->last_rc = tb376fc_wifi_last_rc;
    out_status->wlfw_state = static_cast<uint32_t>(gWlfw.state);
    out_status->assoc_state = static_cast<uint32_t>(gAssoc.state);
    out_status->scan_ap_count = gScanTbl.count;
    out_status->mgmt_rx_frames = gScanTbl.mgmt_rx_frames;
    out_status->smmu_cb10_fsr = tb376fc_wifi_smmu_cb10_fsr;
    out_status->smmu_sgfsr = tb376fc_wifi_smmu_sgfsr;
    wcnCopy(out_status->sta_mac, gWmi.sta_mac, 6u);
    wcnCopy(out_status->assoc_bssid, gAssoc.bssid, 6u);
    const size_t bidLen = wcnStrLen(gWlfw.dev_info.fw_build_id);
    const size_t copyN = (bidLen < sizeof(out_status->fw_build_id) - 1u)
                             ? bidLen
                             : (sizeof(out_status->fw_build_id) - 1u);
    if (copyN > 0u) {
        wcnCopy(out_status->fw_build_id, gWlfw.dev_info.fw_build_id, copyN);
    }
    unlockStateSpin();
    return TB376FC_WIFI_OK;
}

extern "C" size_t tb376fc_wifi_copy_scan_text(char *dst, size_t dst_cap) {
    if (!dst || dst_cap == 0u) {
        return 0u;
    }
    lockStateSpin();
    if (gFormattedScanLen == 0u) {
        gFormattedScanLen = tb376fc_wifi_scan_table_format(
            &gScanTbl, gFormattedScanBuf, sizeof(gFormattedScanBuf));
    }
    const size_t copyN = (gFormattedScanLen < dst_cap - 1u) ? gFormattedScanLen : (dst_cap - 1u);
    if (copyN > 0u) {
        wcnCopy(dst, gFormattedScanBuf, copyN);
    }
    dst[copyN] = '\0';
    unlockStateSpin();
    return copyN;
}

#if defined(TB376FC_WIFI_HOST_TEST) && TB376FC_WIFI_HOST_TEST

extern "C" int tb376fc_wifi_probe(void) {
    tb376fc_wifi_boot_mode = TB376FC_WIFI_MODE_OFF;
    tb376fc_wifi_last_rc = TB376FC_WIFI_ERR_DISABLED;
    return TB376FC_WIFI_ERR_DISABLED;
}

extern "C" int tb376fc_wifi_start(void) {
    tb376fc_wifi_boot_mode = TB376FC_WIFI_MODE_OFF;
    tb376fc_wifi_last_rc = TB376FC_WIFI_ERR_DISABLED;
    return TB376FC_WIFI_ERR_DISABLED;
}

#else /* Live XNU 24A446 Kernel Build */

namespace {

struct WcnMmioWin {
    IODeviceMemory *mem;
    IOMemoryMap *map;
    uintptr_t va;
    uint64_t pa;
    uint64_t bytes;
};

struct WcnDmaBuf {
    IOBufferMemoryDescriptor *desc;
    uint8_t *va;
    uint64_t pa;
    uint64_t iova;
    size_t bytes;
};

static inline void wcnDsbSy(void) {
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy\n\tisb" ::: "memory");
#endif
}

static void wcnCacheCleanInv(const void *va, size_t bytes) {
    if (!va || bytes == 0u) return;
#if defined(__arm64__) || defined(__aarch64__)
    const uintptr_t start = reinterpret_cast<uintptr_t>(va) & ~static_cast<uintptr_t>(63u);
    const uintptr_t end = (reinterpret_cast<uintptr_t>(va) + bytes + 63u) & ~static_cast<uintptr_t>(63u);
    for (uintptr_t cur = start; cur < end; cur += 64u) {
        __asm__ volatile("dc civac, %0" :: "r"(cur) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

static bool mapMmio(uint64_t pa, uint64_t bytes, IOOptionBits cache_mode, WcnMmioWin *out) {
    wcnZero(out, sizeof(*out));
    if (bytes == 0ull || tb376fc_wifi_is_forbidden_pa(pa, bytes)) {
        return false;
    }
    out->mem = IODeviceMemory::withRange(
        static_cast<IOPhysicalAddress>(pa), static_cast<IOPhysicalLength>(bytes));
    if (!out->mem) return false;
    out->map = out->mem->map(kIOMapAnywhere | cache_mode);
    if (!out->map) {
        OSSafeReleaseNULL(out->mem);
        return false;
    }
    out->va = static_cast<uintptr_t>(out->map->getVirtualAddress());
    if (!out->va || out->map->getLength() < bytes) {
        OSSafeReleaseNULL(out->map);
        OSSafeReleaseNULL(out->mem);
        out->va = 0u;
        return false;
    }
    out->pa = pa;
    out->bytes = bytes;
    return true;
}

static void unmapMmio(WcnMmioWin *w) {
    if (!w) return;
    w->va = 0u;
    OSSafeReleaseNULL(w->map);
    OSSafeReleaseNULL(w->mem);
}

static bool allocDma36(size_t bytes, WcnDmaBuf *out) {
    wcnZero(out, sizeof(*out));
    const size_t aligned = (bytes + 0xfffu) & ~static_cast<size_t>(0xfffu);
    const mach_vm_address_t mask36 = (UINT64_C(1) << 36) - UINT64_C(0x1000);
    const IOOptionBits opts = static_cast<IOOptionBits>(kIODirectionInOut) |
                              static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous);
    IOBufferMemoryDescriptor *d =
        IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task, opts, aligned, mask36);
    if (!d) return false;
    if (d->prepare() != kIOReturnSuccess) {
        d->release();
        return false;
    }
    IOByteCount segLen = 0u;
    const addr64_t pa = d->getPhysicalSegment(0u, &segLen, kIOMemoryMapperNone);
    uint8_t *va = static_cast<uint8_t *>(d->getBytesNoCopy());
    if (!va || segLen < aligned ||
        tb376fc_wifi_is_forbidden_pa(static_cast<uint64_t>(pa), aligned) ||
        !tb376fc_ipc2_is_valid_dma36_pa(static_cast<uint64_t>(pa), aligned)) {
        (void)d->complete();
        d->release();
        return false;
    }
    wcnZero(va, aligned);
    wcnCacheCleanInv(va, aligned);
    out->desc = d;
    out->va = va;
    out->pa = static_cast<uint64_t>(pa);
    out->bytes = aligned;
    return true;
}

static void freeDma36(WcnDmaBuf *b) {
    if (b && b->desc) {
        (void)b->desc->complete();
        b->desc->release();
        wcnZero(b, sizeof(*b));
    }
}

/* Apps RSC v3.0 / v2.7 Active TCS helper (@ 0x17a20000) */
struct WcnRscCmd {
    uint32_t addr;
    uint32_t data;
    bool wait;
};

static uint32_t wifiRscRdCb(void *ctx, uint32_t off) {
    return *reinterpret_cast<volatile uint32_t *>(reinterpret_cast<uintptr_t>(ctx) + off);
}

static void wifiRscWrCb(void *ctx, uint32_t off, uint32_t val) {
    *reinterpret_cast<volatile uint32_t *>(reinterpret_cast<uintptr_t>(ctx) + off) = val;
    wcnDsbSy();
}

static void wifiRscDelayCb(void *, uint32_t us) {
    IODelay(us);
}

static bool rscSendActive(uintptr_t rsc_va, const WcnRscCmd *cmds, uint32_t count) {
    if (!rsc_va || !cmds || count == 0u || count > 6u) return false;
    Tb376fcIpc2RpmhIoOps io{};
    io.ctx = reinterpret_cast<void *>(rsc_va);
    io.rd32 = wifiRscRdCb;
    io.wr32 = wifiRscWrCb;
    io.udelay = wifiRscDelayCb;
    Tb376fcIpc2RpmhCmd raw[6];
    for (uint32_t i = 0u; i < count; ++i) {
        raw[i].addr = cmds[i].addr;
        raw[i].data = cmds[i].data;
        raw[i].wait = cmds[i].wait;
    }
    static const uint32_t kCandTcs[3] = { 0u, 1u, 2u };
    return tb376fc_ipc2_rpmh_send_active_tcs(&io, kCandTcs, 3u, raw, count, 5000u, nullptr);
}

static uint32_t queryMaxStepGate(void) {
    uint32_t ms = 0u;
    if (PE_parse_boot_argn("tb376fc-wifi-max-step", &ms, sizeof(ms))) {
        return ms;
    }
    return 0u;
}

static bool wcnStepGateAndFlush(uint32_t step, uint32_t max_step, const char *desc) {
    if (max_step != 0u && step > max_step) {
        IOLog("[tb376fc-wifi] max-step=%u reached before step=%u (%s) — clean stop\n",
              max_step, step, desc ? desc : "");
        IOSleep(80);
        return false;
    }
    IOLog("[tb376fc-wifi] step=%u %s\n", step, desc ? desc : "");
    if (max_step != 0u) {
        IOSleep(80);
    }
    return true;
}

/* Exact qcom_aoss.ko qmp_probe/qmp_send over MSGRAM 0x0c300000 (size=0x400, IPCC AOP=0 sig=0 MBOX) */
static bool aossQmpSend(uintptr_t qmp_va, const Tb376fcIpc2MmioOps *ipcc_ops, const char *json_msg) {
    if (!qmp_va || !ipcc_ops || !json_msg) return false;
    const size_t jlen = wcnStrLen(json_msg);
    if (jlen == 0u || jlen >= 96u) return false;

    const uint32_t magic = *reinterpret_cast<volatile uint32_t *>(qmp_va + 0x00u);
    const uint32_t ver   = *reinterpret_cast<volatile uint32_t *>(qmp_va + 0x04u);
    const uint32_t mbSz  = *reinterpret_cast<volatile uint32_t *>(qmp_va + 0x34u);
    const uint32_t mbOff = *reinterpret_cast<volatile uint32_t *>(qmp_va + 0x38u);
    if (magic != 0x4d41494cu || ver != 1u || mbSz < 0x64u || mbOff < 0x3cu || mbOff + 0x68u > 0x400u) {
        IOLog("[tb376fc-wifi] AOSS QMP skip magic=0x%x ver=%u sz=0x%x off=0x%x\n", magic, ver, mbSz, mbOff);
        return false;
    }

    /* Ensure MCORE link (+0x24/+0x28) and channel (+0x2c/+0x30) states are 0xffff */
    if ((*reinterpret_cast<volatile uint32_t *>(qmp_va + 0x28u) & 0xffffu) != 0xffffu) {
        const uint32_t feat = *reinterpret_cast<volatile uint32_t *>(qmp_va + 0x0cu);
        *reinterpret_cast<volatile uint32_t *>(qmp_va + 0x10u) = feat;
        *reinterpret_cast<volatile uint32_t *>(qmp_va + 0x24u) = 0xffffu;
        wcnDsbSy();
        (void)tb376fc_ipc2_ipcc_trigger_tx(ipcc_ops, TB376FC_IPC2_IPCC_CLIENT_AOP, 0u);
        for (uint32_t i = 0u; i < 1000u; ++i) {
            if ((*reinterpret_cast<volatile uint32_t *>(qmp_va + 0x28u) & 0xffffu) == 0xffffu) break;
            IODelay(5u);
        }
    }
    if ((*reinterpret_cast<volatile uint32_t *>(qmp_va + 0x30u) & 0xffffu) != 0xffffu) {
        *reinterpret_cast<volatile uint32_t *>(qmp_va + 0x2cu) = 0xffffu;
        wcnDsbSy();
        (void)tb376fc_ipc2_ipcc_trigger_tx(ipcc_ops, TB376FC_IPC2_IPCC_CLIENT_AOP, 0u);
        for (uint32_t i = 0u; i < 1000u; ++i) {
            if ((*reinterpret_cast<volatile uint32_t *>(qmp_va + 0x30u) & 0xffffu) == 0xffffu) break;
            IODelay(5u);
        }
    }

    for (uint32_t i = 0u; i < 400u && *reinterpret_cast<volatile uint32_t *>(qmp_va + mbOff) != 0u; ++i) {
        IODelay(5u);
    }

    uint8_t msgBuf[100];
    wcnZero(msgBuf, sizeof(msgBuf));
    wcnCopy(msgBuf, json_msg, jlen);
    for (uint32_t off = 0u; off < 100u; off += 4u) {
        *reinterpret_cast<volatile uint32_t *>(qmp_va + mbOff + 4u + off) = rdLe32(msgBuf + off);
    }
    wcnDsbSy();
    *reinterpret_cast<volatile uint32_t *>(qmp_va + mbOff) = 0x64u;
    wcnDsbSy();
    (void)tb376fc_ipc2_ipcc_trigger_tx(ipcc_ops, TB376FC_IPC2_IPCC_CLIENT_AOP, 0u);

    for (uint32_t i = 0u; i < 4000u; ++i) {
        if (*reinterpret_cast<volatile uint32_t *>(qmp_va + mbOff) == 0u) {
            return true;
        }
        IODelay(5u);
    }
    *reinterpret_cast<volatile uint32_t *>(qmp_va + mbOff) = 0u;
    wcnDsbSy();
    return false;
}

static void voteWcnRpmhPowerAndBus(uintptr_t rsc_va) {
    if (!rsc_va) return;
    /* 1) CX + MX TURBO (hlvl=9) */
    const WcnRscCmd rails[2] = { { 0x00030000u, 9u, true }, { 0x00030010u, 9u, true } };
    (void)rscSendActive(rsc_va, rails, 2u);

    /* 2) 5 WCN7750 VRM regulators: smpb3, smpb1, smpb2, ldog3, ldog2 (exact running.dts init values!) */
    static const struct { uint32_t addr; uint32_t mv; uint32_t mode; } kVrm[5] = {
        { 0x00040200u,  952u, 7u }, /* smpb3 vdd-cx-mx  (running.dts pmxr2230_s3 init-voltage=952mV, NPM) */
        { 0x00040000u, 1840u, 7u }, /* smpb1 vdd-1.8-xo (running.dts 1840..2104 mV) */
        { 0x00040100u, 1304u, 7u }, /* smpb2 vdd-1.3-rfa(running.dts 1240..1408 mV) */
        { 0x00041f00u, 1800u, 6u }, /* ldog3 vdd-1.8-io (running.dts 1800 mV) */
        { 0x00041300u, 1200u, 6u }  /* ldog2 vdd-1.2-io (running.dts 1200 mV) */
    };
    for (size_t i = 0u; i < 5u; ++i) {
        const WcnRscCmd vcmds[3] = {
            { kVrm[i].addr + 0x00u, kVrm[i].mv,   false },
            { kVrm[i].addr + 0x08u, kVrm[i].mode, false },
            { kVrm[i].addr + 0x04u, 1u,           true  }
        };
        (void)rscSendActive(rsc_va, vcmds, 3u);
    }

    /* 3) SNOC/CNOC/MEMNOC/DDR BCM bandwidth vote (level 5: 800 MB/s SNOC, 6.2 GB/s DDR) */
    const uint32_t snBcm = (1u << 30) | (1u << 29) | (20u << 14) | 5u;
    const uint32_t mcBcm = (1u << 30) | (1u << 29) | (156u << 14) | 5u;
    const WcnRscCmd bcmds[4] = {
        { 0x00050010u, snBcm, false }, /* SN0 */
        { 0x00050030u, snBcm, false }, /* CN0 */
        { 0x00050004u, mcBcm, false }, /* SH0 */
        { 0x00050000u, mcBcm, true  }  /* MC0 */
    };
    (void)rscSendActive(rsc_va, bcmds, 4u);
}

/* Read Lenovo board_id GPIOs {6, 5, 4} inside safe TLMM [0x0f100000, 0x0f200000) */
static const char *selectLenovoBdfPath(uintptr_t tlmm_va, uint32_t qmi_board_id, char *custom_buf, size_t custom_cap) {
    if (PE_parse_boot_argn("tb376fc-wifi-bdf", custom_buf, static_cast<int>(custom_cap)) &&
        custom_buf[0] != '\0') {
        return custom_buf;
    }
    if (qmi_board_id <= 0xfeu) {
        static const char kHex[16] = {'0','1','2','3','4','5','6','7','8','9','a','b','c','d','e','f'};
        static const char kPfx[] = "wcn7750/bdwlan.e";
        const size_t plen = sizeof(kPfx) - 1u;
        if (plen + 3u <= custom_cap) {
            wcnCopy(custom_buf, kPfx, plen);
            custom_buf[plen + 0u] = kHex[(qmi_board_id >> 4) & 0x0fu];
            custom_buf[plen + 1u] = kHex[qmi_board_id & 0x0fu];
            custom_buf[plen + 2u] = '\0';
            size_t dummy = 0u;
            if (tb376fc_ufs_fw_read(custom_buf, nullptr, 0u, &dummy) == TB376FC_UFS_FW_OK && dummy > 0u) {
                return custom_buf;
            }
        }
    }
    if (tlmm_va) {
        /* Exact icnss2.ko get_board_id: (GPIO6 << 2) | (GPIO5 << 1) | GPIO4; <= 2 -> bdwlanp.elf else bdwlan.elf */
        const uint32_t g6 = (*reinterpret_cast<volatile uint32_t *>(tlmm_va + 6u * 0x1000u + 0x04u)) & 1u;
        const uint32_t g5 = (*reinterpret_cast<volatile uint32_t *>(tlmm_va + 5u * 0x1000u + 0x04u)) & 1u;
        const uint32_t g4 = (*reinterpret_cast<volatile uint32_t *>(tlmm_va + 4u * 0x1000u + 0x04u)) & 1u;
        const uint32_t hwId = (g6 << 2) | (g5 << 1) | g4;
        IOLog("[tb376fc-wifi] Lenovo GPIO board_id={g6=%u,g5=%u,g4=%u}->%u\n", g6, g5, g4, hwId);
        if (hwId <= 2u) {
            size_t sz = 0u;
            if (tb376fc_ufs_fw_read("wcn7750/bdwlanp.elf", nullptr, 0u, &sz) == TB376FC_UFS_FW_OK && sz > 0u) {
                return "wcn7750/bdwlanp.elf";
            }
        }
    }
    return "wcn7750/bdwlan.elf";
}

/* Ensure TLMM GPIO 80 (wcn_sw_ctrl func1 PD) + GPIO 35 (wlan-en high) match stock running.dts / gpio-debug.txt */
static void assertTlmmWlanEn(uintptr_t tlmm_va) {
    if (!tlmm_va) return;
    const uintptr_t g32  = tlmm_va + static_cast<uintptr_t>(TB376FC_WIFI_GPIO_DEV_SOL) * 0x1000u;
    const uintptr_t g35  = tlmm_va + static_cast<uintptr_t>(TB376FC_WIFI_GPIO_WLAN_EN) * 0x1000u;
    const uintptr_t g80  = tlmm_va + static_cast<uintptr_t>(TB376FC_WIFI_GPIO_SW_CTRL) * 0x1000u;
    const uintptr_t g132 = tlmm_va + static_cast<uintptr_t>(TB376FC_WIFI_GPIO_HOST_SOL) * 0x1000u;
    const uint32_t g32Cfg = *reinterpret_cast<volatile uint32_t *>(g32 + 0x00u);
    const uint32_t g32Io  = *reinterpret_cast<volatile uint32_t *>(g32 + 0x04u);
    const uint32_t g35Cfg = *reinterpret_cast<volatile uint32_t *>(g35 + 0x00u);
    const uint32_t g35Io  = *reinterpret_cast<volatile uint32_t *>(g35 + 0x04u);
    const uint32_t g80Cfg = *reinterpret_cast<volatile uint32_t *>(g80 + 0x00u);
    const uint32_t g80Io  = *reinterpret_cast<volatile uint32_t *>(g80 + 0x04u);
    const uint32_t g132Cfg = *reinterpret_cast<volatile uint32_t *>(g132 + 0x00u);
    const uint32_t g132Io  = *reinterpret_cast<volatile uint32_t *>(g132 + 0x04u);
    bool touched = false;
    /* Stock running.dts + gpio-debug.txt: gpio80 = wcn_sw_ctrl (func=1, pull-down=1, 2mA=0, input OE=0 -> 0x5). */
    if (((g80Cfg >> 2) & 0xfu) != 1u || (g80Cfg & (1u << 9)) != 0u) {
        *reinterpret_cast<volatile uint32_t *>(g80 + 0x00u) = (1u << 2) | 1u;
        touched = true;
    }
    /* Stock running.dts icnss_wlan_en_active: gpio35 = func0, pull-up=3, drv=16mA (7<<6), OE=bit9, out=HIGH. */
    if ((g35Cfg & (1u << 9)) == 0u || (g35Io & (1u << 1)) == 0u) {
        *reinterpret_cast<volatile uint32_t *>(g35 + 0x00u) = (1u << 9) | (7u << 6) | 3u;
        *reinterpret_cast<volatile uint32_t *>(g35 + 0x04u) = 0x02u;
        touched = true;
    }
    if (touched) {
        wcnDsbSy();
        IOSleep(20);
    }
    IOLog("[tb376fc-wifi] TLMM pre g32=(0x%x,0x%x) g35=(0x%x,0x%x) g80=(0x%x,0x%x->0x%x) g132=(0x%x,0x%x)\n",
          g32Cfg, g32Io, g35Cfg, g35Io, g80Cfg, g80Io,
          *reinterpret_cast<volatile uint32_t *>(g80 + 0x00u), g132Cfg, g132Io);
}

/* Volatile WC copy/zero helpers: touch ONLY exact PT_LOAD [filesz] and [filesz..memsz], 0 dc cvac on holes! */
static void volatileCopyToWc(uintptr_t dst_va, const uint8_t *src, size_t len) {
    size_t i = 0u;
    while (i < len && ((dst_va + i) & 3u) != 0u) {
        *reinterpret_cast<volatile uint8_t *>(dst_va + i) = src[i];
        ++i;
    }
    while (i + 4u <= len) {
        *reinterpret_cast<volatile uint32_t *>(dst_va + i) = rdLe32(src + i);
        i += 4u;
    }
    while (i < len) {
        *reinterpret_cast<volatile uint8_t *>(dst_va + i) = src[i];
        ++i;
    }
}

static void volatileZeroWc(uintptr_t dst_va, size_t len) {
    size_t i = 0u;
    while (i < len && ((dst_va + i) & 3u) != 0u) {
        *reinterpret_cast<volatile uint8_t *>(dst_va + i) = 0u;
        ++i;
    }
    while (i + 4u <= len) {
        *reinterpret_cast<volatile uint32_t *>(dst_va + i) = 0u;
        i += 4u;
    }
    while (i < len) {
        *reinterpret_cast<volatile uint8_t *>(dst_va + i) = 0u;
        ++i;
    }
}

/* Optional TZ SHM Bridge (svc=0x0c MP, cmd=0x1e create / 0x1d delete) if UEFI enabled qtee_shmbridge */
static bool createTzShmBridge(const Tb376fcIpc2SmcOps *smc, uint64_t pa, size_t bytes_4k, uint64_t *out_handle) {
    if (!smc || !smc->call || !out_handle || (pa & 0xfffull) != 0ull || (bytes_4k & 0xfffu) != 0u) return false;
    Tb376fcIpc2SmcReq req;
    Tb376fcIpc2SmcResp resp;
    wcnZero(&req, sizeof(req));
    wcnZero(&resp, sizeof(resp));
    req.fid = 0x42000c1eull; /* QCOM_SCM_SVC_MP(0x0c), SHM_BRIDGE_CREATE(0x1e), SMC64 yielding */
    req.arginfo = 4ull;      /* 4 VAL args: pfn|perm, ipfn|perm, size|(1<<9), vmid=3(HLOS) */
    req.args[0] = pa | 6ull; /* PERM_READ(4) | PERM_WRITE(2) */
    req.args[1] = pa | 6ull;
    req.args[2] = static_cast<uint64_t>(bytes_4k) | (1ull << 9);
    req.args[3] = 3ull;      /* VMID_HLOS = 3 */
    for (uint32_t r = 0u; r < 32u; ++r) {
        if (smc->call(smc->ctx, &req, &resp) != TB376FC_IPC2_OK) return false;
        if (resp.status == TB376FC_IPC2_SCM_RET_INTERRUPTED) { req.session_id = resp.session_id; continue; }
        if (resp.status == TB376FC_IPC2_SCM_RET_EBUSY || resp.status == TB376FC_IPC2_SCM_RET_V2_EBUSY) {
            IODelay(200u);
            continue;
        }
        break;
    }
    if (resp.status != 0) return false;
    *out_handle = resp.ret[0];
    return true;
}

static void deleteTzShmBridge(const Tb376fcIpc2SmcOps *smc, uint64_t handle) {
    if (!smc || !smc->call) return;
    Tb376fcIpc2SmcReq req;
    Tb376fcIpc2SmcResp resp;
    wcnZero(&req, sizeof(req));
    wcnZero(&resp, sizeof(resp));
    req.fid = 0x42000c1dull; /* SHM_BRIDGE_DELETE(0x1d) */
    req.arginfo = 1ull;
    req.args[0] = handle;
    for (uint32_t r = 0u; r < 16u; ++r) {
        if (smc->call(smc->ctx, &req, &resp) != TB376FC_IPC2_OK) break;
        if (resp.status == TB376FC_IPC2_SCM_RET_INTERRUPTED) { req.session_id = resp.session_id; continue; }
        break;
    }
}

/* UFS SHNGFW01 split .bXX reader callback (used only if hash segment is external to wpss.mdt) */
static int readWpssSegFromUfs(
    void * /*ctx*/,
    uint32_t seg_index,
    void *dst_buf,
    size_t expected_bytes,
    size_t *out_bytes_read) {
    if (!dst_buf || !out_bytes_read || seg_index > 99u) return TB376FC_IPC2_ERR_ARG;
    char path[32];
    static const char kPfx[] = "wcn7750/wpss.b";
    const size_t plen = sizeof(kPfx) - 1u;
    wcnCopy(path, kPfx, plen);
    path[plen + 0u] = static_cast<char>('0' + ((seg_index / 10u) % 10u));
    path[plen + 1u] = static_cast<char>('0' + (seg_index % 10u));
    path[plen + 2u] = '\0';
    size_t got = 0u;
    const int rc = tb376fc_ufs_fw_read(path, dst_buf, expected_bytes, &got);
    if (rc != TB376FC_UFS_FW_OK || got != expected_bytes) {
        IOLog("[tb376fc-wifi] UFS read %s failed rc=%d got=%lu exp=%lu\n",
              path, rc, static_cast<unsigned long>(got), static_cast<unsigned long>(expected_bytes));
        return TB376FC_IPC2_ERR_NOT_FOUND;
    }
    *out_bytes_read = got;
    return TB376FC_IPC2_OK;
}

/* Gunyah/TZ Stage-2 safe WPSS PAS (pas_id=6) loader: maps ONLY 4K-aligned PT_LOAD windows (0 sparse holes!) */
static int bootWpssPasPerSegment(
    const Tb376fcIpc2SmcOps *ipcSmc,
    WcnDmaBuf *metaDma,
    size_t mdtSz,
    uint32_t *ioStep,
    uint32_t maxStep,
    bool *outBridgeActive,
    uint64_t *outBridgeHandle,
    uint32_t *outLoadedSegs) {
    if (outBridgeActive) *outBridgeActive = false;
    if (outBridgeHandle) *outBridgeHandle = 0ull;
    if (outLoadedSegs) *outLoadedSegs = 0u;

    uint8_t *mdtBuf = static_cast<uint8_t *>(IOMalloc(mdtSz));
    if (!mdtBuf) return TB376FC_WIFI_ERR_NO_SPACE;
    size_t got = 0u;
    if (tb376fc_ufs_fw_read("wcn7750/wpss.mdt", mdtBuf, mdtSz, &got) != TB376FC_UFS_FW_OK || got != mdtSz) {
        IOFree(mdtBuf, mdtSz);
        return TB376FC_WIFI_ERR_FW_MISSING;
    }

    Tb376fcIpc2PasImage img;
    size_t metaLen = 0u;
    const int prc = tb376fc_ipc2_pas_parse_elf(mdtBuf, mdtSz, &img);
    const int mrc = (prc == TB376FC_IPC2_OK)
                        ? tb376fc_ipc2_pas_extract_metadata(
                              &img, mdtBuf, mdtSz, readWpssSegFromUfs, nullptr,
                              metaDma->va, metaDma->bytes, &metaLen)
                        : prc;
    IOFree(mdtBuf, mdtSz);
    if (prc != TB376FC_IPC2_OK || mrc != TB376FC_IPC2_OK || metaLen == 0u) {
        IOLog("[tb376fc-wifi] wpss.mdt parse/meta failed prc=%d mrc=%d\n", prc, mrc);
        return TB376FC_WIFI_ERR_PAS;
    }
    wcnCacheCleanInv(metaDma->va, metaDma->bytes);

    uint32_t forceReset = 0u;
    if (PE_parse_boot_argn("tb376fc-wifi-pas-reset", &forceReset, sizeof(forceReset)) && forceReset != 0u) {
        if (!wcnStepGateAndFlush(++(*ioStep), maxStep, "SMC pas_shutdown(pas=6) pre-reset")) {
            return TB376FC_WIFI_OK;
        }
        (void)tb376fc_ipc2_pas_shutdown(ipcSmc, TB376FC_WIFI_WPSS_PAS_ID);
        IOSleep(25);
    }

    if (!wcnStepGateAndFlush(++(*ioStep), maxStep, "SMC pas_init_image(pas=6)")) {
        return TB376FC_WIFI_OK;
    }
    int irc = tb376fc_ipc2_pas_init_image(ipcSmc, TB376FC_WIFI_WPSS_PAS_ID, metaDma->pa, metaLen);
    if (irc != TB376FC_IPC2_OK && outBridgeActive && outBridgeHandle) {
        if (!wcnStepGateAndFlush(++(*ioStep), maxStep, "SMC create_shm_bridge + retry pas_init_image(pas=6)")) {
            return TB376FC_WIFI_OK;
        }
        if (createTzShmBridge(ipcSmc, metaDma->pa, metaDma->bytes, outBridgeHandle)) {
            *outBridgeActive = true;
            irc = tb376fc_ipc2_pas_init_image(ipcSmc, TB376FC_WIFI_WPSS_PAS_ID, metaDma->pa, metaLen);
        }
    }
    if (irc != TB376FC_IPC2_OK) {
        if (!wcnStepGateAndFlush(++(*ioStep), maxStep, "SMC pas_shutdown(pas=6) warm-retry + pas_init_image")) {
            return TB376FC_WIFI_OK;
        }
        (void)tb376fc_ipc2_pas_shutdown(ipcSmc, TB376FC_WIFI_WPSS_PAS_ID);
        IOSleep(25);
        irc = tb376fc_ipc2_pas_init_image(ipcSmc, TB376FC_WIFI_WPSS_PAS_ID, metaDma->pa, metaLen);
    }
    if (irc != TB376FC_IPC2_OK) {
        IOLog("[tb376fc-wifi] pas_init_image(6) failed rc=%d\n", irc);
        return TB376FC_WIFI_ERR_PAS;
    }

    if (!wcnStepGateAndFlush(++(*ioStep), maxStep, "SMC pas_mem_setup(pas=6, pa=0x97000000)")) {
        return TB376FC_WIFI_OK;
    }
    const uint64_t setupSz = (img.mem_span_aligned > 0ull && img.mem_span_aligned <= TB376FC_WIFI_WPSS_CARVEOUT_SIZE)
                                 ? img.mem_span_aligned
                                 : TB376FC_WIFI_WPSS_CARVEOUT_SIZE;
    int sRc = tb376fc_ipc2_pas_mem_setup(ipcSmc, TB376FC_WIFI_WPSS_PAS_ID, TB376FC_WIFI_WPSS_CARVEOUT_PA, setupSz);
    if (sRc != TB376FC_IPC2_OK && setupSz != TB376FC_WIFI_WPSS_CARVEOUT_SIZE) {
        sRc = tb376fc_ipc2_pas_mem_setup(
            ipcSmc, TB376FC_WIFI_WPSS_PAS_ID, TB376FC_WIFI_WPSS_CARVEOUT_PA, TB376FC_WIFI_WPSS_CARVEOUT_SIZE);
    }
    if (sRc != TB376FC_IPC2_OK) {
        IOLog("[tb376fc-wifi] pas_mem_setup(6) failed rc=%d sz=0x%llx\n", sRc, static_cast<unsigned long long>(setupSz));
        return TB376FC_WIFI_ERR_PAS;
    }

    if (!wcnStepGateAndFlush(++(*ioStep), maxStep, "WPSS per-segment PT_LOAD WC load (0 sparse holes, 0 dc cvac)")) {
        return TB376FC_WIFI_OK;
    }
    uint64_t maxFileSz = 4096ull;
    for (uint32_t s = 0u; s < img.phdr_count; ++s) {
        if (img.segments[s].loadable && img.segments[s].p_filesz > maxFileSz) {
            maxFileSz = img.segments[s].p_filesz;
        }
    }
    const size_t bounceCap = static_cast<size_t>((maxFileSz + 4095ull) & ~4095ull);
    IOBufferMemoryDescriptor *bounceDesc = IOBufferMemoryDescriptor::withCapacity(bounceCap, kIODirectionInOut);
    if (!bounceDesc || bounceDesc->prepare(kIODirectionInOut) != kIOReturnSuccess) {
        if (bounceDesc) bounceDesc->release();
        return TB376FC_WIFI_ERR_NO_SPACE;
    }
    uint8_t *bounceVa = static_cast<uint8_t *>(bounceDesc->getBytesNoCopy());

    uint32_t loadedSegs = 0u;
    for (uint32_t s = 0u; s < img.phdr_count; ++s) {
        const Tb376fcIpc2PasSegment &seg = img.segments[s];
        if (!seg.loadable || seg.p_memsz == 0ull) continue;
        if (seg.p_paddr < img.min_paddr || seg.p_filesz > seg.p_memsz) {
            bounceDesc->complete(kIODirectionInOut);
            bounceDesc->release();
            return TB376FC_WIFI_ERR_PAS;
        }
        const uint64_t relOff = seg.p_paddr - img.min_paddr;
        const uint64_t segPa = TB376FC_WIFI_WPSS_CARVEOUT_PA + relOff;
        if (relOff + seg.p_memsz > TB376FC_WIFI_WPSS_CARVEOUT_SIZE) {
            bounceDesc->complete(kIODirectionInOut);
            bounceDesc->release();
            return TB376FC_WIFI_ERR_PAS;
        }
        if (seg.p_filesz > 0ull) {
            size_t segGot = 0u;
            if (readWpssSegFromUfs(nullptr, seg.index, bounceVa, static_cast<size_t>(seg.p_filesz), &segGot) != TB376FC_IPC2_OK) {
                bounceDesc->complete(kIODirectionInOut);
                bounceDesc->release();
                return TB376FC_WIFI_ERR_FW_MISSING;
            }
        }
        const uint64_t winPa = segPa & ~0xfffull;
        const uint64_t winEnd = (segPa + seg.p_memsz + 0xfffull) & ~0xfffull;
        const size_t segOff = static_cast<size_t>(segPa - winPa);
        WcnMmioWin segWin;
        if (!mapMmio(winPa, winEnd - winPa, kIOMapWriteCombineCache, &segWin)) {
            bounceDesc->complete(kIODirectionInOut);
            bounceDesc->release();
            return TB376FC_WIFI_ERR_PAS;
        }
        if (seg.p_filesz > 0ull) {
            volatileCopyToWc(segWin.va + segOff, bounceVa, static_cast<size_t>(seg.p_filesz));
        }
        if (seg.p_memsz > seg.p_filesz) {
            volatileZeroWc(segWin.va + segOff + static_cast<size_t>(seg.p_filesz),
                           static_cast<size_t>(seg.p_memsz - seg.p_filesz));
        }
        wcnDsbSy();
        unmapMmio(&segWin);
        ++loadedSegs;
    }
    bounceDesc->complete(kIODirectionInOut);
    bounceDesc->release();

    if (!wcnStepGateAndFlush(++(*ioStep), maxStep, "SMC pas_auth_and_reset(pas=6)")) {
        return TB376FC_WIFI_OK;
    }
    const int arc = tb376fc_ipc2_pas_auth_and_reset(ipcSmc, TB376FC_WIFI_WPSS_PAS_ID);
    if (arc != TB376FC_IPC2_OK) {
        IOLog("[tb376fc-wifi] pas_auth_and_reset(6) failed rc=%d\n", arc);
        return TB376FC_WIFI_ERR_PAS;
    }
    if (outLoadedSegs) *outLoadedSegs = loadedSegs;
    return TB376FC_WIFI_OK;
}

/* ========================================================================== */
/* 2. WLFW Control: GLINK "IPCRTR" + QRTR + QMI WLFW (0x45) Synchronous Engine */
/* ========================================================================== */

struct WcnGlinkQrtrCtx {
    Tb376fcIpc2GlinkTransport xprt;
    uint16_t ipcrtr_lcid;
    uint16_t ipcrtr_rcid;
    bool rx_bound_logged;
    bool version_peer_seen;
    bool ipcrtr_open_sent;
    bool ipcrtr_ready;
    bool hello_sent;
    uint32_t qmi_ind_cnt;
    uint16_t last_qmi_ind_msg;
    uint8_t rx_scratch[18432];
    uint8_t tx_qmi[6400];
    uint8_t tx_qrtr[6528];
};

/* Bind WPSS GLINK RX FIFO (item 480) STRICTLY from APPS<->WPSS private $PRT (never HOST_GLOBAL <512!) */
static bool bindPrivateWpssRxFifo(WcnGlinkQrtrCtx *gq) {
    Tb376fcIpc2GlinkTransport *xprt = &gq->xprt;
    if (xprt->rx_fifo.buf != nullptr) return true;
    if (!xprt->smem_virt || !xprt->smem_desc) return false;

    Tb376fcIpc2SmemSlice rxSlice;
    wcnZero(&rxSlice, sizeof(rxSlice));
    bool ok = (tb376fc_ipc2_smem_get_item(
                   xprt->smem_virt, xprt->smem_bytes, TB376FC_IPC2_SMEM_HOST_WPSS,
                   TB376FC_IPC2_SMEM_ITEM_GLINK_FIFO_1, &rxSlice) == TB376FC_IPC2_OK &&
               rxSlice.from_private_part && rxSlice.size >= 64u);

    /* Fallback cached walk using Linux smem.c phdr_to_next_cached_entry (subtracts padding_hdr too) */
    if (!ok) {
        Tb376fcIpc2SmemPart wp;
        wcnZero(&wp, sizeof(wp));
        if (tb376fc_ipc2_smem_find_partition(
                xprt->smem_virt, xprt->smem_bytes,
                TB376FC_IPC2_SMEM_HOST_APPS, TB376FC_IPC2_SMEM_HOST_WPSS, &wp) == TB376FC_IPC2_OK &&
            wp.valid) {
            const uint32_t stride = (wp.cacheline <= 16u) ? 16u : ((16u + wp.cacheline - 1u) & ~(wp.cacheline - 1u));
            uint8_t *base = static_cast<uint8_t *>(xprt->smem_virt);
            if (wp.size >= wp.offset_free_cached + stride) {
                uint64_t hdrPos = static_cast<uint64_t>(wp.size) - stride;
                while (hdrPos >= wp.offset_free_cached) {
                    const volatile uint8_t *hdr = base + wp.offset + hdrPos;
                    if (rdLe16(hdr + 0u) != TB376FC_IPC2_SMEM_ITEM_CANARY) break;
                    const uint16_t id = rdLe16(hdr + 2u);
                    const uint32_t sz = rdLe32(hdr + 4u);
                    const uint16_t padData = rdLe16(hdr + 8u);
                    const uint16_t padHdr = rdLe16(hdr + 10u);
                    if (sz > hdrPos || (hdrPos - sz) < wp.offset_free_cached || padData > sz) break;
                    const uint64_t dataOff = hdrPos - sz;
                    if (id == TB376FC_IPC2_SMEM_ITEM_GLINK_FIFO_1 && (sz - padData) >= 64u) {
                        rxSlice.offset_in_smem = wp.offset + static_cast<uint32_t>(dataOff);
                        rxSlice.virt = base + rxSlice.offset_in_smem;
                        rxSlice.size = sz - padData;
                        rxSlice.cached = true;
                        rxSlice.from_private_part = true;
                        ok = true;
                        break;
                    }
                    const uint64_t stepBack = static_cast<uint64_t>(padHdr) + stride;
                    if (dataOff < wp.offset_free_cached + stepBack) break;
                    hdrPos = dataOff - stepBack;
                }
            }
        }
    }
    if (!ok) return false;

    const uint32_t alignedRx = rxSlice.size & ~(TB376FC_IPC2_GLINK_ALIGN - 1u);
    if (tb376fc_ipc2_glink_fifo_init(
            &xprt->rx_fifo, static_cast<uint8_t *>(rxSlice.virt), alignedRx,
            &xprt->smem_desc->rx_tail, &xprt->smem_desc->rx_head) != TB376FC_IPC2_OK) {
        return false;
    }
    if (!gq->rx_bound_logged) {
        gq->rx_bound_logged = true;
        IOLog("[tb376fc-wifi] GLINK RX 480 bound off=0x%x sz=%u cached=%u desc={tx=%u/%u rx=%u/%u}\n",
              rxSlice.offset_in_smem, alignedRx, rxSlice.cached ? 1u : 0u,
              xprt->smem_desc->tx_tail, xprt->smem_desc->tx_head,
              xprt->smem_desc->rx_tail, xprt->smem_desc->rx_head);
    }
    return true;
}

static void sendQrtrHello(WcnGlinkQrtrCtx *gq, Tb376fcWifiWlfwSession *sess) {
    uint8_t ctrl[20];
    wcnZero(ctrl, sizeof(ctrl));
    wrLe32(ctrl + 0u, TB376FC_WIFI_QRTR_CMD_HELLO);
    const size_t flen = tb376fc_wifi_qrtr_pack_dual(
        sess->qrtr_hdr_ver,
        sess->qrtr_local_node,
        TB376FC_WIFI_QRTR_PORT_CTRL,
        0xffffffffu,
        TB376FC_WIFI_QRTR_PORT_CTRL,
        TB376FC_WIFI_QRTR_CMD_HELLO,
        ctrl,
        sizeof(ctrl),
        gq->tx_qrtr,
        sizeof(gq->tx_qrtr));
    if (flen > 0u) {
        if (tb376fc_ipc2_glink_send_tx_data(
                &gq->xprt, gq->ipcrtr_lcid, gq->tx_qrtr, static_cast<uint32_t>(flen), 2048u) == TB376FC_IPC2_OK) {
            gq->hello_sent = true;
        } else {
            (void)tb376fc_ipc2_glink_send_rx_intent_req(&gq->xprt, gq->ipcrtr_lcid, static_cast<uint32_t>(flen));
        }
    }
}

/* Exact Linux net/qrtr/af_qrtr.c:qrtr_resume_tx() — unblock peer TX flow control after confirm_rx=1 */
static void sendQrtrResumeTx(
    WcnGlinkQrtrCtx *gq,
    uint8_t ver,
    uint32_t remote_node,
    uint32_t remote_port,
    uint32_t local_node,
    uint32_t local_port) {
    uint8_t ctrl[20];
    uint8_t frame[64];
    wcnZero(ctrl, sizeof(ctrl));
    wrLe32(ctrl + 0u, TB376FC_WIFI_QRTR_CMD_RESUME_TX);
    wrLe32(ctrl + 4u, local_node);
    wrLe32(ctrl + 8u, local_port);
    const size_t flen = tb376fc_wifi_qrtr_pack_dual(
        ver,
        local_node,
        local_port,
        remote_node,
        remote_port,
        TB376FC_WIFI_QRTR_CMD_RESUME_TX,
        ctrl,
        sizeof(ctrl),
        frame,
        sizeof(frame));
    if (flen == 0u) return;
    int rc = TB376FC_IPC2_ERR_NOT_READY;
    for (uint32_t tries = 0u; tries < 20u; ++tries) {
        rc = tb376fc_ipc2_glink_send_tx_data(
            &gq->xprt, gq->ipcrtr_lcid, frame, static_cast<uint32_t>(flen), 2048u);
        if (rc == TB376FC_IPC2_OK) break;
        IODelay(100u);
    }
    IOLog("[tb376fc-wifi] QRTR RESUME_TX client=(%u,0x%x) -> peer=(%u,%u) rc=%d\n",
          local_node, local_port, remote_node, remote_port, rc);
}

/* Poll GLINK RX FIFO once, handling VERSION, OPEN, RX_INTENT_REQ, QRTR HELLO/NEW_SERVER/RESUME_TX, and QMI WLFW */
static int pumpGlinkQrtrOnce(
    WcnGlinkQrtrCtx *gq,
    Tb376fcWifiWlfwSession *sess,
    uint16_t *out_saw_resp_msg_id) {
    if (out_saw_resp_msg_id) *out_saw_resp_msg_id = 0u;
    if (!bindPrivateWpssRxFifo(gq)) {
        return TB376FC_WIFI_OK;
    }
    for (uint32_t budget = 0u; budget < 32u; ++budget) {
        Tb376fcIpc2GlinkEvent ev;
        wcnZero(&ev, sizeof(ev));
        const int prc = tb376fc_ipc2_glink_poll_rx(
            &gq->xprt, gq->rx_scratch, sizeof(gq->rx_scratch), &ev);
        if (prc != TB376FC_IPC2_OK || ev.cmd == 0xffffu) {
            break;
        }
        if (ev.cmd == TB376FC_IPC2_GLINK_CMD_VERSION || ev.cmd == TB376FC_IPC2_GLINK_CMD_VERSION_ACK) {
            if (!gq->version_peer_seen || ev.cmd == TB376FC_IPC2_GLINK_CMD_VERSION_ACK) {
                IOLog("[tb376fc-wifi] GLINK RX cmd=%u ver=%u feat=0x%x kicks=%u\n",
                      ev.cmd, ev.cid, ev.param2, gq->xprt.doorbell_kicks);
            }
            gq->version_peer_seen = true;
        }
        /* Check if IPCRTR channel is now open in both directions */
        for (uint32_t c = 0u; c < TB376FC_IPC2_GLINK_MAX_CHANNELS; ++c) {
            const Tb376fcIpc2GlinkChannel *ch = &gq->xprt.channels[c];
            if (ch->allocated && smp2pStrEq16(ch->name, TB376FC_IPC2_GLINK_CH_IPCRTR) &&
                ch->local_open && ch->local_open_acked && ch->remote_open) {
                gq->ipcrtr_lcid = ch->lcid;
                gq->ipcrtr_rcid = ch->rcid;
                if (!gq->ipcrtr_ready) {
                    gq->ipcrtr_ready = true;
                    /* Exact DT qcom,intents = <2048 5 8192 3 17408 2> (fits rx_scratch[18432]) */
                    static const uint32_t kInitIntents[10] = {
                        2048u, 2048u, 2048u, 2048u, 2048u, 8192u, 8192u, 8192u, 17408u, 17408u
                    };
                    for (uint32_t k = 0u; k < 10u; ++k) {
                        uint32_t iid = 0u;
                        (void)tb376fc_ipc2_glink_post_rx_intent(&gq->xprt, ch->lcid, kInitIntents[k], &iid);
                    }
                    IOLog("[tb376fc-wifi] GLINK IPCRTR ready lcid=%u rcid=%u neg_feat=0x%x\n",
                          ch->lcid, ch->rcid, gq->xprt.negotiated_features);
                }
            }
        }
        if (!ev.message_complete || ev.payload_copied == 0u) {
            if (tb376fc_ipc2_glink_fifo_avail_read(&gq->xprt.rx_fifo) == 0u) break;
            continue;
        }
        /* Complete RX intent using CMD_RX_DONE_W_REUSE (14) when BIT(0) INTENT_REUSE is negotiated */
        uint16_t doneLcid = gq->ipcrtr_lcid;
        bool isIpcrtrMsg = (gq->ipcrtr_ready && (ev.cid == gq->ipcrtr_rcid || ev.cid == gq->ipcrtr_lcid));
        if (!isIpcrtrMsg) {
            for (uint32_t c = 0u; c < TB376FC_IPC2_GLINK_MAX_CHANNELS; ++c) {
                const Tb376fcIpc2GlinkChannel *ch = &gq->xprt.channels[c];
                if (ch->allocated && (ch->rcid == ev.cid || ch->lcid == ev.cid)) {
                    doneLcid = ch->lcid;
                    break;
                }
            }
        }
        if (doneLcid != 0u) {
            const bool reuse = ((gq->xprt.negotiated_features & 1u) != 0u);
            (void)tb376fc_ipc2_glink_send_rx_done(&gq->xprt, doneLcid, ev.param2, reuse);
            if (!reuse) {
                uint32_t newIid = 0u;
                (void)tb376fc_ipc2_glink_post_rx_intent(&gq->xprt, doneLcid, 4096u, &newIid);
            }
        }
        if (!isIpcrtrMsg) {
            if (tb376fc_ipc2_glink_fifo_avail_read(&gq->xprt.rx_fifo) == 0u) break;
            continue;
        }

        uint8_t ver = 0u;
        uint32_t pktType = 0u, sNode = 0u, sPort = 0u, dNode = 0u, dPort = 0u;
        bool confirmRx = false;
        const uint8_t *pay = nullptr;
        size_t payLen = 0u;
        if (tb376fc_wifi_qrtr_unpack_ex(
                gq->rx_scratch, ev.payload_copied,
                &ver, &pktType, &sNode, &sPort, &dNode, &dPort, &confirmRx, &pay, &payLen) != TB376FC_WIFI_OK) {
            continue;
        }
        sess->qrtr_hdr_ver = ver;
        if (confirmRx && gq->ipcrtr_ready) {
            const uint32_t locNode = (dNode != 0u) ? dNode : sess->qrtr_local_node;
            const uint32_t locPort = (dPort != 0u) ? dPort : sess->qrtr_local_port;
            sendQrtrResumeTx(gq, ver, sNode, sPort, locNode, locPort);
        }
        if (pktType == TB376FC_WIFI_QRTR_CMD_HELLO) {
            if (!gq->hello_sent && gq->ipcrtr_ready) {
                sendQrtrHello(gq, sess);
            }
        } else if (pktType == TB376FC_WIFI_QRTR_CMD_NEW_SERVER && payLen >= 20u) {
            const uint32_t cmd = rdLe32(pay + 0u);
            const uint32_t svc = rdLe32(pay + 4u);
            const uint32_t verInst = rdLe32(pay + 8u);
            const uint32_t node = rdLe32(pay + 12u);
            const uint32_t port = rdLe32(pay + 16u);
            if (cmd == TB376FC_WIFI_QRTR_CMD_NEW_SERVER &&
                svc == TB376FC_WIFI_QMI_SVC_WLFW) {
                sess->qrtr_fw_node = node;
                sess->qrtr_fw_port = port;
                sess->fw_server_seen = true;
                if (sess->state == TB376FC_WIFI_WLFW_IDLE) {
                    sess->state = TB376FC_WIFI_WLFW_SERVER_UP;
                }
                IOLog("[tb376fc-wifi] QRTR NEW_SERVER svc=0x%x ver_inst=0x%x node=%u port=%u (v%u)\n",
                      svc, verInst, node, port, ver);
            }
        } else if (pktType == 1u && payLen >= 7u) { /* QRTR_TYPE_DATA */
            const uint8_t qType = pay[0];
            const uint16_t qMsgId = rdLe16(pay + 3u);
            const int qrc = tb376fc_wifi_wlfw_handle_rx_qmi(sess, pay, payLen);
            tb376fc_wifi_wlfw_state = static_cast<uint32_t>(sess->state);
            if (qrc != TB376FC_WIFI_OK) {
                IOLog("[tb376fc-wifi] QMI WLFW msg=0x%04x type=%u error res=%u err=%u\n",
                      qMsgId, qType, sess->last_qmi_result, sess->last_qmi_error);
                return qrc;
            }
            if (qType == TB376FC_WIFI_QMI_TYPE_IND) {
                ++gq->qmi_ind_cnt;
                gq->last_qmi_ind_msg = qMsgId;
                const bool keyInd = (qMsgId == TB376FC_WIFI_WLFW_FW_READY_IND ||
                                     qMsgId == TB376FC_WIFI_WLFW_MSA_READY_IND ||
                                     qMsgId == TB376FC_WIFI_WLFW_FW_INIT_DONE_IND ||
                                     qMsgId == TB376FC_WIFI_WLFW_PIN_CONNECT_RESULT_IND ||
                                     qMsgId == TB376FC_WIFI_WLFW_CAL_DONE_IND);
                if (keyInd || gq->qmi_ind_cnt <= 6u) {
                    IOLog("[tb376fc-wifi] QMI WLFW IND#%u msg=0x%04x state=%u\n",
                          gq->qmi_ind_cnt, qMsgId, static_cast<uint32_t>(sess->state));
                }
            }
            if (qType == TB376FC_WIFI_QMI_TYPE_RESP && out_saw_resp_msg_id) {
                *out_saw_resp_msg_id = qMsgId;
                return TB376FC_WIFI_OK;
            }
        }
        if (tb376fc_ipc2_glink_fifo_avail_read(&gq->xprt.rx_fifo) == 0u) {
            break;
        }
    }
    return TB376FC_WIFI_OK;
}

static int sendQmiReqWaitResp(
    WcnGlinkQrtrCtx *gq,
    Tb376fcWifiWlfwSession *sess,
    uint16_t expected_msg_id,
    size_t qmi_len,
    uint32_t timeout_ms) {
    const size_t flen = tb376fc_wifi_qrtr_pack_dual(
        sess->qrtr_hdr_ver,
        sess->qrtr_local_node,
        sess->qrtr_local_port,
        sess->qrtr_fw_node,
        sess->qrtr_fw_port,
        1u, /* QRTR_TYPE_DATA */
        gq->tx_qmi,
        qmi_len,
        gq->tx_qrtr,
        sizeof(gq->tx_qrtr));
    if (flen == 0u) {
        return TB376FC_WIFI_ERR_NO_SPACE;
    }
    sess->last_req_msg_id = expected_msg_id;
    /* Retry TX if remote GLINK intents are still arriving or TX FIFO is draining */
    bool sent = false;
    int lastSRc = TB376FC_IPC2_OK;
    for (uint32_t waitIntent = 0u; waitIntent < 1200u; ++waitIntent) {
        lastSRc = tb376fc_ipc2_glink_send_tx_data(
            &gq->xprt, gq->ipcrtr_lcid, gq->tx_qrtr, static_cast<uint32_t>(flen), 8192u);
        if (lastSRc == TB376FC_IPC2_OK) {
            sent = true;
            break;
        }
        if (lastSRc == TB376FC_IPC2_ERR_NOT_READY && (waitIntent % 250u) == 0u) {
            const uint32_t reqSz = (flen < 2048u) ? 2048u : static_cast<uint32_t>(flen);
            (void)tb376fc_ipc2_glink_send_rx_intent_req(&gq->xprt, gq->ipcrtr_lcid, reqSz);
        }
        (void)pumpGlinkQrtrOnce(gq, sess, nullptr);
        IODelay(1000u);
    }
    if (!sent) {
        uint32_t remInUse = 0u, remMaxSz = 0u;
        for (uint32_t c = 0u; c < TB376FC_IPC2_GLINK_MAX_CHANNELS; ++c) {
            const Tb376fcIpc2GlinkChannel *ch = &gq->xprt.channels[c];
            if (ch->allocated && ch->lcid == gq->ipcrtr_lcid) {
                for (uint32_t s = 0u; s < TB376FC_IPC2_GLINK_MAX_INTENTS; ++s) {
                    if (ch->remote_intents[s].in_use) {
                        remInUse += 1u;
                        if (ch->remote_intents[s].size > remMaxSz) remMaxSz = ch->remote_intents[s].size;
                    }
                }
                break;
            }
        }
        const Tb376fcIpc2GlinkDesc *gd = gq->xprt.smem_desc;
        IOLog("[tb376fc-wifi] GLINK TX timeout msg=0x%04x sRc=%d flen=%lu neg_feat=0x%x "
              "rem=(%u,max=%u) desc={tx=%u/%u rx=%u/%u} rx_pkts=%u\n",
              expected_msg_id, lastSRc, static_cast<unsigned long>(flen),
              gq->xprt.negotiated_features, remInUse, remMaxSz,
              gd ? gd->tx_tail : 0u, gd ? gd->tx_head : 0u,
              gd ? gd->rx_tail : 0u, gd ? gd->rx_head : 0u,
              gq->xprt.rx_packets);
        return TB376FC_WIFI_ERR_GLINK;
    }
    /* Fast sub-ms path (20 * 50us = 1ms) then low-CPU IOSleep(1) up to timeout_ms */
    for (uint32_t f = 0u; f < 20u; ++f) {
        uint16_t gotMsg = 0u;
        const int prc = pumpGlinkQrtrOnce(gq, sess, &gotMsg);
        if (prc != TB376FC_WIFI_OK) {
            return prc;
        }
        if (gotMsg == expected_msg_id) {
            return TB376FC_WIFI_OK;
        }
        IODelay(50u);
    }
    for (uint32_t ms = 0u; ms < timeout_ms; ++ms) {
        uint16_t gotMsg = 0u;
        const int prc = pumpGlinkQrtrOnce(gq, sess, &gotMsg);
        if (prc != TB376FC_WIFI_OK) {
            return prc;
        }
        if (gotMsg == expected_msg_id) {
            return TB376FC_WIFI_OK;
        }
        IOSleep(1);
    }
    const Tb376fcIpc2GlinkDesc *gd = gq->xprt.smem_desc;
    IOLog("[tb376fc-wifi] QMI WLFW resp timeout msg=0x%04x flen=%lu desc={tx=%u/%u rx=%u/%u} tx_pkts=%u rx_pkts=%u kicks=%u\n",
          expected_msg_id, static_cast<unsigned long>(flen),
          gd ? gd->tx_tail : 0u, gd ? gd->tx_head : 0u,
          gd ? gd->rx_tail : 0u, gd ? gd->rx_head : 0u,
          gq->xprt.tx_packets, gq->xprt.rx_packets, gq->xprt.doorbell_kicks);
    return TB376FC_WIFI_ERR_TIMEOUT;
}

static int uploadUfsFileQmiChunks(
    WcnGlinkQrtrCtx *gq,
    Tb376fcWifiWlfwSession *sess,
    const char *ufs_relpath,
    bool is_qdss_cfg,
    uint8_t bdf_type) {
    size_t fsz = 0u;
    int urc = tb376fc_ufs_fw_read(ufs_relpath, nullptr, 0u, &fsz);
    if (urc != TB376FC_UFS_FW_OK || fsz == 0u || fsz > 262144u) {
        IOLog("[tb376fc-wifi] missing/bad firmware %s rc=%d sz=%lu\n",
              ufs_relpath, urc, static_cast<unsigned long>(fsz));
        return TB376FC_WIFI_ERR_FW_MISSING;
    }
    uint8_t *fbuf = static_cast<uint8_t *>(IOMalloc(fsz));
    if (!fbuf) {
        return TB376FC_WIFI_ERR_NO_SPACE;
    }
    size_t got = 0u;
    urc = tb376fc_ufs_fw_read(ufs_relpath, fbuf, fsz, &got);
    if (urc != TB376FC_UFS_FW_OK || got != fsz) {
        IOFree(fbuf, fsz);
        return TB376FC_WIFI_ERR_FW_MISSING;
    }

    const size_t kChunkMax = 6144u; /* Exact icnss2.ko:0x12c7c MAX_BDF_SIZE=0x1800 stride */
    uint32_t segId = 0u;
    size_t off = 0u;
    int rc = TB376FC_WIFI_OK;
    while (off < fsz) {
        const size_t rem = fsz - off;
        const uint16_t clen = static_cast<uint16_t>((rem > kChunkMax) ? kChunkMax : rem);
        const uint8_t isEnd = (off + clen >= fsz) ? 1u : 0u;
        size_t qlen = 0u;
        const uint16_t txn = sess->next_txn_id++;
        const uint16_t msgId = is_qdss_cfg
                                   ? TB376FC_WIFI_WLFW_QDSS_TRACE_CONFIG_DNLD_REQ
                                   : TB376FC_WIFI_WLFW_BDF_DOWNLOAD_REQ;
        if (is_qdss_cfg) {
            rc = tb376fc_wifi_wlfw_encode_qdss_cfg_chunk(
                txn, static_cast<uint32_t>(rem), segId, fbuf + off, clen, isEnd,
                gq->tx_qmi, sizeof(gq->tx_qmi), &qlen);
        } else {
            rc = tb376fc_wifi_wlfw_encode_bdf_chunk_ex(
                txn, sess->dev_info.board_id, bdf_type, static_cast<uint32_t>(fsz), segId, fbuf + off, clen, isEnd,
                gq->tx_qmi, sizeof(gq->tx_qmi), &qlen);
        }
        if (rc != TB376FC_WIFI_OK) break;
        rc = sendQmiReqWaitResp(gq, sess, msgId, qlen, 3000u);
        if (rc != TB376FC_WIFI_OK) {
            IOLog("[tb376fc-wifi] upload %s failed seg=%u off=%lu/%lu bdf_type=%u file_id=0x%x rc=%d\n",
                  ufs_relpath, segId, static_cast<unsigned long>(off), static_cast<unsigned long>(fsz),
                  bdf_type, sess->dev_info.board_id, rc);
            break;
        }
        off += clen;
        segId += 1u;
    }
    IOFree(fbuf, fsz);
    if (rc == TB376FC_WIFI_OK) {
        if (is_qdss_cfg) {
            sess->qdss_chunks_sent = segId;
            sess->state = TB376FC_WIFI_WLFW_QDSS_CFG_DONE;
        } else if (bdf_type == TB376FC_WIFI_BDF_TYPE_REGDB) {
            sess->regdb_chunks_sent = segId;
            sess->state = TB376FC_WIFI_WLFW_REGDB_DONE;
        } else {
            sess->bdf_chunks_sent = segId;
            sess->state = TB376FC_WIFI_WLFW_BDF_DONE;
        }
        tb376fc_wifi_wlfw_state = static_cast<uint32_t>(sess->state);
        IOLog("[tb376fc-wifi] uploaded %s (%lu B, %u segs)\n",
              ufs_relpath, static_cast<unsigned long>(fsz), segId);
    }
    return rc;
}

static void applyWcnCprVoltage(
    uintptr_t qmp_va,
    uintptr_t rsc_va,
    const Tb376fcIpc2MmioOps *ipc_mmio,
    uint32_t raw_mv) {
    /* Exact icnss2.ko icnss_update_cpr_info @ 0x10144..0x101dc: clamp >= 900 mV, send s3b.v QMP */
    if (raw_mv < 750u || raw_mv > 1040u) return;
    const uint32_t mv = (raw_mv < 900u) ? 900u : raw_mv;
    bool qmpOk = false;
    if (qmp_va && ipc_mmio) {
        static const char kPfx[] = "{class: wlan_pdc, res: s3b.v, upval: ";
        char msg[64];
        wcnZero(msg, sizeof(msg));
        size_t p = sizeof(kPfx) - 1u;
        wcnCopy(msg, kPfx, p);
        char digs[12];
        size_t nd = 0u;
        uint32_t v = mv;
        while (v > 0u && nd < sizeof(digs)) {
            digs[nd++] = static_cast<char>('0' + (v % 10u));
            v /= 10u;
        }
        while (nd > 0u && p + 2u < sizeof(msg)) {
            msg[p++] = digs[--nd];
        }
        msg[p++] = '}';
        msg[p] = '\0';
        qmpOk = aossQmpSend(qmp_va, ipc_mmio, msg);
    }
    if (rsc_va && mv > 952u) {
        const WcnRscCmd vcmds[3] = {
            { 0x00040200u, mv, false },
            { 0x00040208u, 7u, false },
            { 0x00040204u, 1u, true  }
        };
        (void)rscSendActive(rsc_va, vcmds, 3u);
    }
    IOLog("[tb376fc-wifi] CAP_RESP OL-CPR raw=%umV eff=%umV qmp=%u\n",
          raw_mv, mv, qmpOk ? 1u : 0u);
}

static int runStageW1WlfwSequence(
    WcnGlinkQrtrCtx *gq,
    Tb376fcWifiWlfwSession *sess,
    uintptr_t tlmm_va,
    uintptr_t qmp_va,
    uintptr_t rsc_va,
    const Tb376fcIpc2MmioOps *ipc_mmio,
    size_t phy_ucode_bytes,
    size_t aux_ucode_bytes) {
    size_t qlen = 0u;
    int rc = TB376FC_WIFI_OK;

    /* 1) IND_REGISTER_REQ (0x0020) */
    if ((rc = tb376fc_wifi_wlfw_encode_ind_register(
             sess->next_txn_id++, gq->tx_qmi, sizeof(gq->tx_qmi), &qlen)) != TB376FC_WIFI_OK ||
        (rc = sendQmiReqWaitResp(gq, sess, TB376FC_WIFI_WLFW_IND_REGISTER_REQ, qlen, 3000u)) != TB376FC_WIFI_OK) {
        return rc;
    }
    IOLog("[tb376fc-wifi] WLFW IND_REGISTER OK\n");
    IOSleep(25);

    /* 2) HOST_CAP_REQ (0x0034) */
    if ((rc = tb376fc_wifi_wlfw_encode_host_cap(
             sess->next_txn_id++,
             TB376FC_WIFI_IOVA_START,
             TB376FC_WIFI_IOVA_ADVERTISED_SPAN,
             TB376FC_WIFI_WLAN_MSA_PA,
             TB376FC_WIFI_WLAN_MSA_SIZE,
             gq->tx_qmi, sizeof(gq->tx_qmi), &qlen)) != TB376FC_WIFI_OK ||
        (rc = sendQmiReqWaitResp(gq, sess, TB376FC_WIFI_WLFW_HOST_CAP_REQ, qlen, 3000u)) != TB376FC_WIFI_OK) {
        return rc;
    }
    IOLog("[tb376fc-wifi] WLFW HOST_CAP OK\n");
    IOSleep(25);

    /* 3) Skip MSA_INFO (0x002d) & MSA_READY (0x002e) on WCN7750 (icnss2.ko:0x8eac..0x8eb4: 0xabcd WCN3990 ONLY!) */

    /* 4) CAP_REQ (0x0024) + DEVICE_INFO_REQ (0x004c) */
    if ((rc = tb376fc_wifi_wlfw_encode_empty_req(
             TB376FC_WIFI_WLFW_CAP_REQ, sess->next_txn_id++,
             gq->tx_qmi, sizeof(gq->tx_qmi), &qlen)) != TB376FC_WIFI_OK ||
        (rc = sendQmiReqWaitResp(gq, sess, TB376FC_WIFI_WLFW_CAP_REQ, qlen, 3000u)) != TB376FC_WIFI_OK) {
        return rc;
    }
    const uint32_t capCprMv = tb376fc_wifi_wlfw_last_cpr_mv();
    const uint32_t capTlvs = tb376fc_wifi_wlfw_last_cap_tlvs();
    IOLog("[tb376fc-wifi] CAP_RESP chip=0x%x fam=0x%x board=0x%x soc=0x%x cpr=%umV tlvs=0x%x fw=\"%s\"\n",
          sess->dev_info.chip_id, sess->dev_info.chip_family,
          sess->dev_info.board_id, sess->dev_info.soc_info,
          capCprMv, capTlvs, sess->dev_info.fw_build_id);
    if (capCprMv != 0u) {
        applyWcnCprVoltage(qmp_va, rsc_va, ipc_mmio, capCprMv);
    }
    IOSleep(25);

    if ((rc = tb376fc_wifi_wlfw_encode_empty_req(
             TB376FC_WIFI_WLFW_DEVICE_INFO_REQ, sess->next_txn_id++,
             gq->tx_qmi, sizeof(gq->tx_qmi), &qlen)) == TB376FC_WIFI_OK) {
        (void)sendQmiReqWaitResp(gq, sess, TB376FC_WIFI_WLFW_DEVICE_INFO_REQ, qlen, 2000u);
        IOLog("[tb376fc-wifi] DEV_INFO bar_pa=0x%llx bar_sz=0x%x\n",
              static_cast<unsigned long long>(sess->dev_info.bar_pa), sess->dev_info.bar_size);
    }

    /* 5) SUBSYS_RESTART_LEVEL_REQ (0x0055, val=1) + WLAN_HW_INIT_CFG_REQ (0x0058, val=0) (best-effort) */
    if (tb376fc_wifi_wlfw_encode_u8_opt10(
            TB376FC_WIFI_WLFW_SUBSYS_RESTART_LEVEL_REQ, sess->next_txn_id++, 1u,
            gq->tx_qmi, sizeof(gq->tx_qmi), &qlen) == TB376FC_WIFI_OK) {
        (void)sendQmiReqWaitResp(gq, sess, TB376FC_WIFI_WLFW_SUBSYS_RESTART_LEVEL_REQ, qlen, 1000u);
    }

    /* 6) Download regdb.bin (type=4) + Lenovo board-selected bdwlan[p].elf (type=1) */
    if ((rc = uploadUfsFileQmiChunks(gq, sess, "wcn7750/regdb.bin", false, TB376FC_WIFI_BDF_TYPE_REGDB)) != TB376FC_WIFI_OK) {
        return rc;
    }
    char bdfCustom[64];
    wcnZero(bdfCustom, sizeof(bdfCustom));
    const char *bdfPath = selectLenovoBdfPath(tlmm_va, sess->dev_info.board_id, bdfCustom, sizeof(bdfCustom));
    if ((rc = uploadUfsFileQmiChunks(gq, sess, bdfPath, false, TB376FC_WIFI_BDF_TYPE_ELF)) != TB376FC_WIFI_OK) {
        return rc;
    }

    /* 7) M3_INFO_REQ (0x003c: phy_ucode.elf @ 0xb0080000) + AUX_UC_INFO_REQ (0x005a: aux_ucode.elf @ 0xb00d0000) */
    if ((rc = tb376fc_wifi_wlfw_encode_ucode_info(
             TB376FC_WIFI_WLFW_M3_INFO_REQ, sess->next_txn_id++,
             TB376FC_WIFI_IOVA_PHY_UCODE, static_cast<uint32_t>(phy_ucode_bytes),
             gq->tx_qmi, sizeof(gq->tx_qmi), &qlen)) != TB376FC_WIFI_OK ||
        (rc = sendQmiReqWaitResp(gq, sess, TB376FC_WIFI_WLFW_M3_INFO_REQ, qlen, 3000u)) != TB376FC_WIFI_OK) {
        return rc;
    }
    if ((rc = tb376fc_wifi_wlfw_encode_ucode_info(
             TB376FC_WIFI_WLFW_AUX_UC_INFO_REQ, sess->next_txn_id++,
             TB376FC_WIFI_IOVA_AUX_UCODE, static_cast<uint32_t>(aux_ucode_bytes),
             gq->tx_qmi, sizeof(gq->tx_qmi), &qlen)) != TB376FC_WIFI_OK ||
        (rc = sendQmiReqWaitResp(gq, sess, TB376FC_WIFI_WLFW_AUX_UC_INFO_REQ, qlen, 3000u)) != TB376FC_WIFI_OK) {
        return rc;
    }

    /* 8) QDSS trace config (best-effort) + wait for FW_INIT_DONE_IND (0x0038) */
    (void)uploadUfsFileQmiChunks(gq, sess, "wcn7750/qdss_trace_config_perf_v1.cfg", true, 0u);
    IOLog("[tb376fc-wifi] WLFW M3+AUX+QDSS done, waiting FW_INIT_DONE...\n");
    IOSleep(25);
    for (uint32_t ms = 0u; ms < 4000u && !sess->fw_init_done_seen && !sess->fw_ready_seen; ++ms) {
        (void)pumpGlinkQrtrOnce(gq, sess, nullptr);
        IOSleep(1);
    }
    IOLog("[tb376fc-wifi] WLFW post-init fw_init_done=%u fw_ready=%u\n",
          sess->fw_init_done_seen ? 1u : 0u, sess->fw_ready_seen ? 1u : 0u);
    IOSleep(25);

    /* 9) Optional cold-boot calibration (gated by boot-arg tb376fc-wifi-cal=1):
     *    MODE(CALIBRATION=7) -> wait CAL_DONE_IND (0x003e) up to 25s -> MODE(OFF=4).
     *    Default (cold_boot_support=0): FW_INIT_DONE_IND transitions straight to WLAN_CFG -> MISSION. */
    uint32_t doColdCal = 0u;
    if (PE_parse_boot_argn("tb376fc-wifi-cal", &doColdCal, sizeof(doColdCal)) && doColdCal != 0u &&
        sess->fw_init_done_seen && !sess->cal_done_seen) {
        if (tb376fc_wifi_wlfw_encode_wlan_mode(
                sess->next_txn_id++, TB376FC_WIFI_WLFW_MODE_CALIBRATION, false,
                gq->tx_qmi, sizeof(gq->tx_qmi), &qlen) == TB376FC_WIFI_OK &&
            sendQmiReqWaitResp(gq, sess, TB376FC_WIFI_WLFW_WLAN_MODE_REQ, qlen, 5000u) == TB376FC_WIFI_OK) {
            IOLog("[tb376fc-wifi] WLFW MODE(CALIBRATION=7) sent, waiting CAL_DONE_IND...\n");
            for (uint32_t ms = 0u; ms < 25000u && !sess->cal_done_seen; ++ms) {
                (void)pumpGlinkQrtrOnce(gq, sess, nullptr);
                IOSleep(2);
            }
            IOLog("[tb376fc-wifi] WLFW cold-cal cal_done=%u fw_ready=%u\n",
                  sess->cal_done_seen ? 1u : 0u, sess->fw_ready_seen ? 1u : 0u);
            if (tb376fc_wifi_wlfw_encode_wlan_mode(
                    sess->next_txn_id++, TB376FC_WIFI_WLFW_MODE_OFF, false,
                    gq->tx_qmi, sizeof(gq->tx_qmi), &qlen) == TB376FC_WIFI_OK) {
                (void)sendQmiReqWaitResp(gq, sess, TB376FC_WIFI_WLFW_WLAN_MODE_REQ, qlen, 5000u);
            }
        }
    }
    if (sess->fw_init_done_seen && !sess->fw_ready_seen) {
        sess->fw_ready_seen = true;
    }

    /* 10) WLAN_CFG_REQ (0x0023) + INI_REQ (0x002f) + WLAN_MODE_REQ(MISSION=0, hw_debug=0) */
    if ((rc = tb376fc_wifi_wlfw_encode_wlan_cfg_7750(
             sess->next_txn_id++, gq->tx_qmi, sizeof(gq->tx_qmi), &qlen)) != TB376FC_WIFI_OK ||
        (rc = sendQmiReqWaitResp(gq, sess, TB376FC_WIFI_WLFW_WLAN_CFG_REQ, qlen, 5000u)) != TB376FC_WIFI_OK) {
        return rc;
    }
    IOLog("[tb376fc-wifi] WLFW WLAN_CFG OK\n");
    IOSleep(25);
    if (tb376fc_wifi_wlfw_encode_u8_opt10(
            TB376FC_WIFI_WLFW_INI_REQ, sess->next_txn_id++, 0u,
            gq->tx_qmi, sizeof(gq->tx_qmi), &qlen) == TB376FC_WIFI_OK) {
        (void)sendQmiReqWaitResp(gq, sess, TB376FC_WIFI_WLFW_INI_REQ, qlen, 3000u);
    }
    if ((rc = tb376fc_wifi_wlfw_encode_wlan_mode(
             sess->next_txn_id++, TB376FC_WIFI_WLFW_MODE_MISSION, false,
             gq->tx_qmi, sizeof(gq->tx_qmi), &qlen)) != TB376FC_WIFI_OK ||
        (rc = sendQmiReqWaitResp(gq, sess, TB376FC_WIFI_WLFW_WLAN_MODE_REQ, qlen, 10000u)) != TB376FC_WIFI_OK) {
        return rc;
    }
    sess->state = TB376FC_WIFI_WLFW_MISSION_MODE;
    tb376fc_wifi_wlfw_state = static_cast<uint32_t>(sess->state);
    IOLog("[tb376fc-wifi] WLFW MISSION_MODE active! fw_ready=%u cal_done=%u\n",
          sess->fw_ready_seen ? 1u : 0u, sess->cal_done_seen ? 1u : 0u);
    return TB376FC_WIFI_OK;
}

/* ========================================================================== */
/* 3. Datapath Bringup: SMP2P SOC Wake + 0x41e00000 CE SRNG + HTC + WMI Scan  */
/* ========================================================================== */

/* Tier-2B: Guarded SMP2P + QMI 0x0050 + Mandatory ensureSocAwake() State
 * Tiny static POD struct (~176 B, well within <= +512 B __DATA delta budget; 0 __mod_init_func). */
struct WifiPsRuntimeCtx {
    bool armed;
    uint32_t last_wake_ack;
    void *smp2p_in;
    size_t smp2p_in_sz;
    void *smp2p_out;
    size_t smp2p_out_sz;
    const Tb376fcIpc2MmioOps *ipcc_ops;
    WcnGlinkQrtrCtx *gq;
    Tb376fcWifiWlfwSession *wlfw_sess;
    uintptr_t bar_va;
    uint32_t blocked_log_budget;
    Tb376fcWifiPsState ps;
};

static WifiPsRuntimeCtx gWifiPsRt;
static Tb376fcWifiDiagRing *gWifiDiagRing = nullptr;

/* Strong PWR1 telemetry hook (overrides weak stub in Tb376fcSmartBattery.cpp; +0 B __DATA).
 * 100% lock-free & BAR-free: returns 1 when Wi-Fi PS is actively sleeping (WMI/IMPS/QMI/SMP2P). */
extern "C" uint32_t tb376fc_wifi_get_ps_active(void) {
    const uint32_t armed =
        __atomic_load_n(&gWifiPsRt.armed, __ATOMIC_ACQUIRE) ? 1u : 0u;
    if (armed == 0u) {
        return 0u;
    }
    const uint32_t fsm = __atomic_load_n(&gWifiPsRt.ps.fsm_state, __ATOMIC_RELAXED);
    const uint8_t wmi = __atomic_load_n(&gWifiPsRt.ps.wmi_ps_active, __ATOMIC_RELAXED);
    const uint8_t imps = __atomic_load_n(&gWifiPsRt.ps.imps_sleep_active, __ATOMIC_RELAXED);
    const uint8_t qmi = __atomic_load_n(&gWifiPsRt.ps.qmi_ps_active, __ATOMIC_RELAXED);
    const uint8_t awk = __atomic_load_n(&gWifiPsRt.ps.soc_awake, __ATOMIC_RELAXED);
    return tb376fc_wifi_ps_is_active_state(armed, fsm, wmi, imps, qmi, awk);
}

static bool wifiPsSmp2pHandshake(bool is_wake, uint16_t seq) {
    if (!gWifiPsRt.smp2p_in || !gWifiPsRt.smp2p_out || !gWifiPsRt.ipcc_ops) {
        return false;
    }
    uint32_t prevAck = gWifiPsRt.last_wake_ack;
    uint32_t curAck = 0u;
    (void)smp2pReadEntry(gWifiPsRt.smp2p_in, gWifiPsRt.smp2p_in_sz, "wlan_soc_wake", &prevAck);
    const uint16_t cmd = is_wake ? TB376FC_WIFI_PS_SMP2P_CMD_WAKE : TB376FC_WIFI_PS_SMP2P_CMD_REL;
    const uint32_t word = tb376fc_wifi_ps_encode_smp2p_word(seq, cmd);
    if (!smp2pWriteOrAllocEntry(
            gWifiPsRt.smp2p_out, gWifiPsRt.smp2p_out_sz, "wlan_soc_wake", word, gWifiPsRt.ipcc_ops)) {
        return false;
    }
    for (uint32_t i = 0u; i < 416u; ++i) {
        if (smp2pReadEntry(gWifiPsRt.smp2p_in, gWifiPsRt.smp2p_in_sz, "wlan_soc_wake", &curAck) &&
            curAck != prevAck) {
            gWifiPsRt.last_wake_ack = curAck;
            return true;
        }
        IODelay((i < 20u) ? 50u : 250u);
    }
    return false;
}

static bool wifiPsQmiSocWakeFallback(void) {
    if (!gWifiPsRt.gq || !gWifiPsRt.wlfw_sess) {
        return false;
    }
    size_t qlen = 0u;
    if (tb376fc_wifi_wlfw_encode_s32_opt10(
            TB376FC_WIFI_WLFW_SOC_WAKE_REQ, gWifiPsRt.wlfw_sess->next_txn_id++, 0,
            gWifiPsRt.gq->tx_qmi, sizeof(gWifiPsRt.gq->tx_qmi), &qlen) != TB376FC_WIFI_OK) {
        return false;
    }
    return sendQmiReqWaitResp(
               gWifiPsRt.gq, gWifiPsRt.wlfw_sess,
               TB376FC_WIFI_WLFW_SOC_WAKE_REQ, qlen, 300u) == TB376FC_WIFI_OK;
}

static int32_t wifiPsSendQmiPowerSave(int32_t ps_mode) {
    WcnGlinkQrtrCtx *gq = gWifiPsRt.gq;
    Tb376fcWifiWlfwSession *sess = gWifiPsRt.wlfw_sess;
    if (!gq || !sess) {
        return TB376FC_WIFI_PS_QMI_RC_ERR;
    }
    size_t qlen = 0u;
    if (tb376fc_wifi_ps_encode_qmi_power_save(
            sess->next_txn_id++, ps_mode, gq->tx_qmi, sizeof(gq->tx_qmi), &qlen) != 0) {
        return TB376FC_WIFI_PS_QMI_RC_ERR;
    }
    const size_t flen = tb376fc_wifi_qrtr_pack_dual(
        sess->qrtr_hdr_ver, sess->qrtr_local_node, sess->qrtr_local_port,
        sess->qrtr_fw_node, sess->qrtr_fw_port, 1u,
        gq->tx_qmi, qlen, gq->tx_qrtr, sizeof(gq->tx_qrtr));
    if (flen == 0u) {
        return TB376FC_WIFI_PS_QMI_RC_ERR;
    }
    sess->last_req_msg_id = TB376FC_WIFI_WLFW_POWER_SAVE_REQ;
    bool sent = false;
    for (uint32_t waitIntent = 0u; waitIntent < 100u; ++waitIntent) {
        const int sRc = tb376fc_ipc2_glink_send_tx_data(
            &gq->xprt, gq->ipcrtr_lcid, gq->tx_qrtr, static_cast<uint32_t>(flen), 8192u);
        if (sRc == TB376FC_IPC2_OK) {
            sent = true;
            break;
        }
        if (sRc == TB376FC_IPC2_ERR_NOT_READY && (waitIntent % 25u) == 0u) {
            (void)tb376fc_ipc2_glink_send_rx_intent_req(&gq->xprt, gq->ipcrtr_lcid, 2048u);
        }
        (void)pumpGlinkQrtrOnce(gq, sess, nullptr);
        IODelay(1000u);
    }
    if (!sent) {
        return TB376FC_WIFI_PS_QMI_RC_ERR;
    }
    /* Stock icnss2.ko wlfw_power_save_send_msg @ 0x1136c sends 0x0050 fire-and-forget;
     * pump briefly (0.5 ms fast + <= 10 ms async harvest; late RESP 0x0050 is safely
     * harvested by pollCtrlAndWmi without clobbering MISSION_MODE). */
    for (uint32_t f = 0u; f < 10u; ++f) {
        uint16_t gotMsg = 0u;
        const int prc = pumpGlinkQrtrOnce(gq, sess, &gotMsg);
        if (prc != TB376FC_WIFI_OK) return TB376FC_WIFI_PS_QMI_RC_ERR;
        if (gotMsg == TB376FC_WIFI_WLFW_POWER_SAVE_REQ) return TB376FC_WIFI_PS_QMI_RC_OK;
        IODelay(50u);
    }
    for (uint32_t ms = 0u; ms < 10u; ++ms) {
        uint16_t gotMsg = 0u;
        const int prc = pumpGlinkQrtrOnce(gq, sess, &gotMsg);
        if (prc != TB376FC_WIFI_OK) return TB376FC_WIFI_PS_QMI_RC_ERR;
        if (gotMsg == TB376FC_WIFI_WLFW_POWER_SAVE_REQ) return TB376FC_WIFI_PS_QMI_RC_OK;
        IOSleep(1);
    }
    return TB376FC_WIFI_PS_QMI_RC_ASYNC_SENT;
}

static bool wifiPsTrampolineSmp2pWake(void * /*ctx*/, uint16_t seq) {
    return wifiPsSmp2pHandshake(true, seq);
}

static bool wifiPsTrampolineSmp2pRelease(void * /*ctx*/, uint16_t seq) {
    return wifiPsSmp2pHandshake(false, seq);
}

static bool wifiPsTrampolineQmiWakeFb(void * /*ctx*/) {
    return wifiPsQmiSocWakeFallback();
}

static int32_t wifiPsTrampolineQmiPs(void * /*ctx*/, int32_t ps_mode) {
    return wifiPsSendQmiPowerSave(ps_mode);
}

static bool ensureSocAwake(void) {
    if (!gWifiPsRt.armed) {
        return true;
    }
    if (gWifiPsRt.ps.soc_awake != 0u) {
        gWifiPsRt.ps.bar_guard_fast_hits += 1u;
        return true;
    }
    Tb376fcWifiPsOps wakeOps;
    wcnZero(&wakeOps, sizeof(wakeOps));
    wakeOps.smp2p_soc_wake = wifiPsTrampolineSmp2pWake;
    wakeOps.qmi_soc_wake_fallback = wifiPsTrampolineQmiWakeFb;
    const bool ok = tb376fc_wifi_ps_ensure_soc_awake(&gWifiPsRt.ps, &wakeOps);
    if (!ok && gWifiPsRt.blocked_log_budget > 0u) {
        gWifiPsRt.blocked_log_budget -= 1u;
        IOLog("[tb376fc-wifi-ps] ensureSocAwake BLOCKED BAR touch fatal=%u blk=%u\n",
              static_cast<unsigned>(gWifiPsRt.ps.wpss_fatal),
              gWifiPsRt.ps.bar_guard_blocked);
    }
    return ok;
}

static void assertWcnSocWake(
    void *smp2p_in, size_t smp2p_in_sz,
    void *smp2p_out, size_t smp2p_out_sz,
    const Tb376fcIpc2MmioOps *ipcc_ops,
    WcnGlinkQrtrCtx *gq,
    Tb376fcWifiWlfwSession *sess) {
    /* 1) SMP2P outbound "wlan_soc_wake" = (seq=1 << 16) | 4 (CMD_WAKE):
     *    wpss.b06:0xc059cffc(1) -> 0xc02db210(0,1) [pcie_force_wake ON] + 0xc02e7904(0xb) [soc_wake_acquire refcnt++]. */
    uint32_t prevAck = 0u, curAck = 0u;
    bool wakeAcked = false;
    (void)smp2pReadEntry(smp2p_in, smp2p_in_sz, "wlan_soc_wake", &prevAck);
    if (smp2pWriteOrAllocEntry(smp2p_out, smp2p_out_sz, "wlan_soc_wake", (1u << 16) | 4u, ipcc_ops)) {
        for (uint32_t i = 0u; i < 400u; ++i) {
            if (smp2pReadEntry(smp2p_in, smp2p_in_sz, "wlan_soc_wake", &curAck) &&
                ((curAck & 1u) != 0u || curAck != prevAck)) {
                wakeAcked = true;
                break;
            }
            IODelay(250u);
        }
    }
    /* 2) CRITICAL (wpss.b06:0xc059d048..0xc059d0bc): QMI WLFW_SOC_WAKE_REQ (0x004f) uses
     *    val=0 for WAKE/ACQUIRE (0xc059cfec + 0xc02e7904) and val=1 for RELEASE/SLEEP (0xc02e7568 + 0xc059cff4)!
     *    Sending val=1 here previously CANCELLED our SMP2P wake 25ms after acquiring it (refcnt 1->0, force_wake OFF)!
     *    Match stock icnss2.ko: hold SMP2P CMD_WAKE=4 alone when ACKed; only send QMI 0x004f val=0 as fallback or if requested. */
    uint32_t forceQmiWake = 0u;
    (void)PE_parse_boot_argn("tb376fc-wifi-qmi-wake", &forceQmiWake, sizeof(forceQmiWake));
    int qmiWakeRc = 1; /* 1 = skipped (SMP2P ACKed cleanly) */
    if ((!wakeAcked || forceQmiWake != 0u) && gq && sess) {
        size_t qlen = 0u;
        if (tb376fc_wifi_wlfw_encode_s32_opt10(
                TB376FC_WIFI_WLFW_SOC_WAKE_REQ, sess->next_txn_id++, 0,
                gq->tx_qmi, sizeof(gq->tx_qmi), &qlen) == TB376FC_WIFI_OK) {
            qmiWakeRc = sendQmiReqWaitResp(gq, sess, TB376FC_WIFI_WLFW_SOC_WAKE_REQ, qlen, 500u);
        }
    }
    /* Arm Standby Tier-2B power-save guard state before any 0x41e00000 BAR access */
    uint32_t explicitPs = 0u;
    uint32_t a1Tier = 0u;
    const int hasExplicitPs =
        PE_parse_boot_argn("tb376fc-wifi-ps", &explicitPs, sizeof(explicitPs)) ? 1 : 0;
    (void)PE_parse_boot_argn("tb376fc-a1-tier", &a1Tier, sizeof(a1Tier));
    const uint32_t psMode = tb376fc_wifi_ps_resolve_mode(hasExplicitPs, explicitPs, a1Tier);
    wcnZero(&gWifiPsRt, sizeof(gWifiPsRt));
    tb376fc_wifi_ps_init(&gWifiPsRt.ps, psMode, 1u);
    __atomic_store_n(&gWifiPsRt.ps.mode, psMode, __ATOMIC_RELEASE);
    gWifiPsRt.smp2p_in = smp2p_in;
    gWifiPsRt.smp2p_in_sz = smp2p_in_sz;
    gWifiPsRt.smp2p_out = smp2p_out;
    gWifiPsRt.smp2p_out_sz = smp2p_out_sz;
    gWifiPsRt.ipcc_ops = ipcc_ops;
    gWifiPsRt.gq = gq;
    gWifiPsRt.wlfw_sess = sess;
    gWifiPsRt.last_wake_ack = curAck;
    gWifiPsRt.blocked_log_budget = 8u;
    if (!wakeAcked) {
        /* Never attempt SMP2P release in Mode 2/3 if initial SMP2P wake ACK was not seen */
        gWifiPsRt.ps.smp2p_fallback = 1u;
    }
    __atomic_store_n(&gWifiPsRt.armed, true, __ATOMIC_RELEASE);
    IOLog("[tb376fc-wifi] SMP2P wlan_soc_wake ack=%u prev=0x%x cur=0x%x qmi0_rc=%d ps_mode=%u\n",
          wakeAcked ? 1u : 0u, prevAck, curAck, qmiWakeRc, psMode);
    IOSleep(25);
}

struct WcnCeTxPipe {
    uint32_t ce_id;
    uint32_t nentries;
    uint32_t buf_stride;
    uint32_t hp_idx;
    uint8_t *ring_va;
    uint64_t ring_iova;
    uint8_t *buf_pool_va;
    uint64_t buf_pool_iova;
    uint64_t shadow_tp_iova;
    volatile uint32_t *shadow_tp_va;
};

struct WcnCeRxPipe {
    uint32_t ce_id;
    uint32_t nentries;
    uint32_t buf_stride;
    uint32_t dst_hp_idx;
    uint32_t dst_tp_idx;
    uint32_t status_tp_idx;
    uint32_t poll_cnt;
    uint32_t zero_len_retries;
    uint32_t rx_drops;
    uint32_t rx_gathers;
    uint8_t *dst_ring_va;
    uint64_t dst_ring_iova;
    uint8_t *status_ring_va;
    uint64_t status_ring_iova;
    uint8_t *buf_pool_va;
    uint64_t buf_pool_iova;
    uint64_t shadow_dst_tp_iova;
    volatile uint32_t *shadow_dst_tp_va;
    uint64_t shadow_stat_hp_iova;
    volatile uint32_t *shadow_stat_hp_va;
    uint16_t posted_buf_idx[128];
};

static bool gBarUseDynWin37 = false;

static inline void barRawWr32(uintptr_t bar_va, uint32_t off, uint32_t v) {
    if (bar_va == 0u || (off & 3u) != 0u || off > (TB376FC_WIFI_PS_BAR_SIZE - 4u)) {
        return;
    }
    if (!ensureSocAwake()) {
        return;
    }
    *reinterpret_cast<volatile uint32_t *>(bar_va + off) = v;
    if (gWifiPsRt.armed) {
        gWifiPsRt.ps.bar_access_count += 1u;
    }
}

static inline uint32_t barRawRd32(uintptr_t bar_va, uint32_t off) {
    if (bar_va == 0u || (off & 3u) != 0u || off > (TB376FC_WIFI_PS_BAR_SIZE - 4u)) {
        return TB376FC_WIFI_PS_BAR_BAD_READ;
    }
    if (!ensureSocAwake()) {
        return TB376FC_WIFI_PS_BAR_BAD_READ;
    }
    if (gWifiPsRt.armed) {
        gWifiPsRt.ps.bar_access_count += 1u;
    }
    return *reinterpret_cast<volatile uint32_t *>(bar_va + off);
}

static inline uint32_t barMapOff(uint32_t target_off) {
    if (gBarUseDynWin37 && target_off >= 0x80000u && (((target_off >> 19) & 0x3fu) == 0x37u)) {
        return TB376FC_WIFI_BAR_WIN_UMAC_OFF | (target_off & 0x7ffffu);
    }
    return tb376fc_wifi_bar_window_off(target_off);
}

static inline void barWr32(uintptr_t bar_va, uint32_t off, uint32_t v) {
    barRawWr32(bar_va, barMapOff(off), v);
}

static inline uint32_t barRd32(uintptr_t bar_va, uint32_t off) {
    return barRawRd32(bar_va, barMapOff(off));
}

static void hwInitCeSrc(uintptr_t bar_va, WcnCeTxPipe *p) {
    /* Exact qca_cld3_wcn7750.ko: hal_srng_src_hw_init_generic @ 0x40316c..0x403674 */
    const uint32_t base = TB376FC_WIFI_CE0_SRC_BASE_OFF + p->ce_id * TB376FC_WIFI_CE_REG_STRIDE;
    const uint32_t hpBase = TB376FC_WIFI_CE0_SRC_HP_OFF + p->ce_id * TB376FC_WIFI_CE_REG_STRIDE;
    const uint32_t ringDwords = p->nentries * 4u;

    barWr32(bar_va, base + TB376FC_WIFI_SRNG_REG_MISC,
            barRd32(bar_va, base + TB376FC_WIFI_SRNG_REG_MISC) & ~0x40u);
    barWr32(bar_va, base + TB376FC_WIFI_SRNG_REG_BASE_LSB, static_cast<uint32_t>(p->ring_iova));
    barWr32(bar_va, base + TB376FC_WIFI_SRNG_REG_BASE_MSB,
            static_cast<uint32_t>((p->ring_iova >> 32) & 0xffu) | (ringDwords << 8));
    barWr32(bar_va, base + TB376FC_WIFI_SRNG_REG_ID, 4u);
    barWr32(bar_va, base + TB376FC_WIFI_SRNG_SRC_CONS_INT_IX0, 0u);
    barWr32(bar_va, base + TB376FC_WIFI_SRNG_SRC_CONS_INT_IX1, 0u);
    barWr32(bar_va, base + TB376FC_WIFI_SRNG_SRC_TP_ADDR_LSB, static_cast<uint32_t>(p->shadow_tp_iova));
    barWr32(bar_va, base + TB376FC_WIFI_SRNG_SRC_TP_ADDR_MSB, static_cast<uint32_t>(p->shadow_tp_iova >> 32));
    barWr32(bar_va, base + TB376FC_WIFI_SRNG_REG_MSI1_BASE_LSB, static_cast<uint32_t>(TB376FC_WIFI_MSI_DOORBELL_IOVA));
    barWr32(bar_va, base + TB376FC_WIFI_SRNG_REG_MSI1_BASE_MSB, 0x00000100u);
    barWr32(bar_va, base + TB376FC_WIFI_SRNG_REG_MSI1_DATA, TB376FC_WIFI_MSI_BASE_DATA + p->ce_id);
    barWr32(bar_va, hpBase + TB376FC_WIFI_SRNG_PTR_HP, 0u);
    barWr32(bar_va, hpBase + TB376FC_WIFI_SRNG_PTR_TP, 0u);
    barWr32(bar_va, base + TB376FC_WIFI_SRNG_REG_MISC, 0x42u);
    wcnDsbSy();
}

static void hwInitCeRx(uintptr_t bar_va, WcnCeRxPipe *p) {
    const uint32_t dBase = TB376FC_WIFI_CE0_DST_BASE_OFF + p->ce_id * TB376FC_WIFI_CE_REG_STRIDE;
    const uint32_t dHp   = TB376FC_WIFI_CE0_DST_HP_OFF + p->ce_id * TB376FC_WIFI_CE_REG_STRIDE;
    const uint32_t sBase = TB376FC_WIFI_CE0_DST_STATUS_BASE_OFF + p->ce_id * TB376FC_WIFI_CE_REG_STRIDE;
    const uint32_t sHp   = TB376FC_WIFI_CE0_DST_STATUS_HP_OFF + p->ce_id * TB376FC_WIFI_CE_REG_STRIDE;

    /* 1) DST buffer posting ring (SRC-type ring, entry = 2 dwords = 8B; hal_srng_src_hw_init_generic) */
    barWr32(bar_va, dBase + TB376FC_WIFI_SRNG_REG_MISC,
            barRd32(bar_va, dBase + TB376FC_WIFI_SRNG_REG_MISC) & ~0x40u);
    barWr32(bar_va, dBase + TB376FC_WIFI_SRNG_REG_BASE_LSB, static_cast<uint32_t>(p->dst_ring_iova));
    barWr32(bar_va, dBase + TB376FC_WIFI_SRNG_REG_BASE_MSB,
            static_cast<uint32_t>((p->dst_ring_iova >> 32) & 0xffu) | ((p->nentries * 2u) << 8));
    barWr32(bar_va, dBase + TB376FC_WIFI_SRNG_REG_ID, 2u);
    barWr32(bar_va, dBase + TB376FC_WIFI_SRNG_SRC_CONS_INT_IX0, 0u);
    barWr32(bar_va, dBase + TB376FC_WIFI_SRNG_SRC_CONS_INT_IX1, 0u);
    barWr32(bar_va, dBase + TB376FC_WIFI_SRNG_SRC_TP_ADDR_LSB, static_cast<uint32_t>(p->shadow_dst_tp_iova));
    barWr32(bar_va, dBase + TB376FC_WIFI_SRNG_SRC_TP_ADDR_MSB, static_cast<uint32_t>(p->shadow_dst_tp_iova >> 32));
    barWr32(bar_va, dHp + TB376FC_WIFI_SRNG_PTR_HP, 0u);
    barWr32(bar_va, dHp + TB376FC_WIFI_SRNG_PTR_TP, 0u);
    barWr32(bar_va, dBase + TB376FC_WIFI_SRNG_REG_MISC, 0x42u);

    /* Exact qca_cld3_wcn7750.ko hal_srng_setup_idx @ 0x3fb040..0x3fb094:
     * Program CE_DST DEST_MAX_LENGTH (dBase + 0xB0 bits [15:0]) to buf_stride!
     * Without this, HW reset max length truncates/stalls any RX packet > ~256B (e.g. 352B WMI_SERVICE_READY)! */
    const uint32_t maxLenOff = dBase + TB376FC_WIFI_CE_DST_MAX_LEN_OFF;
    const uint32_t oldMaxLen = barRd32(bar_va, maxLenOff);
    const uint32_t newMaxLen = (oldMaxLen & 0xffff0000u) | (p->buf_stride & 0xffffu);
    barWr32(bar_va, maxLenOff, newMaxLen);
    if (p->ce_id == TB376FC_WIFI_CE_WMI_EVT_RX) {
        IOLog("[tb376fc-wifi] CE2 dst_max_len 0x%x -> 0x%x (rb=%u)\n", oldMaxLen, newMaxLen, p->buf_stride);
    }

    /* 2) DST_STATUS completion ring (DST-type ring, entry = 4 dwords = 16B; hal_srng_dst_hw_init_7750) */
    const uint32_t statRingId = ((TB376FC_WIFI_CE_DST_STATUS_RING_ID0 + p->ce_id) << 8) | 4u;
    barWr32(bar_va, sBase + TB376FC_WIFI_SRNG_REG_MISC,
            barRd32(bar_va, sBase + TB376FC_WIFI_SRNG_REG_MISC) & ~0x40u);
    barWr32(bar_va, sBase + TB376FC_WIFI_SRNG_REG_BASE_LSB, static_cast<uint32_t>(p->status_ring_iova));
    barWr32(bar_va, sBase + TB376FC_WIFI_SRNG_REG_BASE_MSB,
            static_cast<uint32_t>((p->status_ring_iova >> 32) & 0xffu) | ((p->nentries * 4u) << 8));
    barWr32(bar_va, sBase + TB376FC_WIFI_SRNG_REG_ID, statRingId);
    barWr32(bar_va, sBase + TB376FC_WIFI_SRNG_DST_PROD_INT_SETUP, 0u);
    barWr32(bar_va, sBase + TB376FC_WIFI_SRNG_DST_HP_ADDR_LSB, static_cast<uint32_t>(p->shadow_stat_hp_iova));
    barWr32(bar_va, sBase + TB376FC_WIFI_SRNG_DST_HP_ADDR_MSB, static_cast<uint32_t>(p->shadow_stat_hp_iova >> 32));
    barWr32(bar_va, sBase + TB376FC_WIFI_SRNG_REG_MSI1_BASE_LSB, static_cast<uint32_t>(TB376FC_WIFI_MSI_DOORBELL_IOVA));
    barWr32(bar_va, sBase + TB376FC_WIFI_SRNG_REG_MSI1_BASE_MSB, 0x00000100u);
    barWr32(bar_va, sBase + TB376FC_WIFI_SRNG_REG_MSI1_DATA, TB376FC_WIFI_MSI_BASE_DATA + p->ce_id);
    barWr32(bar_va, sHp + TB376FC_WIFI_SRNG_PTR_HP, 0u);
    barWr32(bar_va, sHp + TB376FC_WIFI_SRNG_PTR_TP, 0u);
    barWr32(bar_va, sBase + TB376FC_WIFI_SRNG_REG_MISC, 0x40u);
    wcnDsbSy();

    /* Post nentries - 1 RX buffers into NC DST ring and track exact FIFO buffer mapping */
    p->dst_tp_idx = 0u;
    p->poll_cnt = 0u;
    for (uint32_t i = 0u; i + 1u < p->nentries; ++i) {
        const uint64_t biova = p->buf_pool_iova + static_cast<uint64_t>(i) * p->buf_stride;
        tb376fc_wifi_ce_pack_dst_desc(biova, p->dst_ring_va + static_cast<size_t>(i) * 8u);
        if (i < 128u) {
            p->posted_buf_idx[i] = static_cast<uint16_t>(i);
        }
    }
    wcnDsbSy();
    p->dst_hp_idx = p->nentries - 1u;
    barWr32(bar_va, dHp + TB376FC_WIFI_SRNG_PTR_HP, p->dst_hp_idx * 2u);
    wcnDsbSy();
}

static bool ceSendFrame(uintptr_t bar_va, WcnCeTxPipe *p, const uint8_t *pkt, size_t len) {
    if (!p || !pkt || len == 0u || len > p->buf_stride) return false;
    const uint32_t slot = p->hp_idx;
    uint8_t *dstBuf = p->buf_pool_va + static_cast<size_t>(slot) * p->buf_stride;
    const uint64_t biova = p->buf_pool_iova + static_cast<uint64_t>(slot) * p->buf_stride;
    wcnCopy(dstBuf, pkt, len);
    wcnCacheCleanInv(dstBuf, len);

    /* ring_va is Normal Non-Cacheable (dma_alloc_coherent): write 16B desc + dsb sy */
    uint8_t *desc = p->ring_va + static_cast<size_t>(slot) * 16u;
    tb376fc_wifi_ce_pack_src_desc(biova, static_cast<uint16_t>(len), static_cast<uint16_t>(slot), desc);
    wcnDsbSy();

    p->hp_idx = (slot + 1u) % p->nentries;
    const uint32_t hpBase = TB376FC_WIFI_CE0_SRC_HP_OFF + p->ce_id * TB376FC_WIFI_CE_REG_STRIDE;
    barWr32(bar_va, hpBase + TB376FC_WIFI_SRNG_PTR_HP, p->hp_idx * 4u);
    wcnDsbSy();
    return true;
}

static Tb376fcWifiCeSegStatus ceReapRxSeg(
    uintptr_t bar_va,
    WcnCeRxPipe *p,
    uint8_t *out_buf,
    size_t out_cap,
    size_t *out_len,
    bool *out_gather) {
    if (out_len) *out_len = 0u;
    if (out_gather) *out_gather = false;
    const uint32_t sHp = TB376FC_WIFI_CE0_DST_STATUS_HP_OFF + p->ce_id * TB376FC_WIFI_CE_REG_STRIDE;
    const uint32_t dHp = TB376FC_WIFI_CE0_DST_HP_OFF + p->ce_id * TB376FC_WIFI_CE_REG_STRIDE;
    const uint32_t curTpDwords = p->status_tp_idx * 4u;
    const uint32_t ringDwords = p->nentries * 4u;
    wcnDsbSy();
    uint32_t hwHpDwords = curTpDwords;
    const uint32_t shHp = p->shadow_stat_hp_va ? *p->shadow_stat_hp_va : curTpDwords;
    if (shHp < ringDwords && shHp != curTpDwords) {
        hwHpDwords = shHp;
    } else if ((!p->shadow_stat_hp_va || ((p->poll_cnt++ & 31u) == 0u)) &&
               (!gWifiPsRt.armed || gWifiPsRt.ps.soc_awake != 0u)) {
        hwHpDwords = barRd32(bar_va, sHp + TB376FC_WIFI_SRNG_PTR_HP);
    }
    if (hwHpDwords == 0xffffffffu || hwHpDwords >= ringDwords || hwHpDwords == curTpDwords) {
        return TB376FC_WIFI_CE_SEG_EMPTY;
    }
    const uint32_t slot = p->status_tp_idx;
    uint8_t *sdesc = p->status_ring_va + static_cast<size_t>(slot) * 16u;
    uint16_t nbytes = 0u, meta = 0u;
    bool gather = false;
    if (!tb376fc_wifi_ce_unpack_dst_status_ex(sdesc, &nbytes, &meta, &gather)) {
        /* Exact qca_cld3_wcn7750.ko ce_completed_recv_next_nolock_srng @ 0x3fcac8:
         * NEVER advance TP when nbytes==0 (DMA descriptor still in flight); retry next poll! */
        p->zero_len_retries += 1u;
        return TB376FC_WIFI_CE_SEG_EMPTY;
    }
    /* Clear ONLY w0[31:16] nbytes in NC status descriptor (exact @ 0x3fcbe4: and x8, #0xffffffff0000ffff) */
    wrLe32(sdesc, rdLe32(sdesc) & 0x0000ffffu);
    wcnDsbSy();

    p->status_tp_idx = (slot + 1u) % p->nentries;
    barWr32(bar_va, sHp + TB376FC_WIFI_SRNG_PTR_TP, p->status_tp_idx * 4u);

    /* Copy payload from exact FIFO-tracked WB RX buffer (fixes off-by-1 wrap at packet #nentries-1!) */
    const uint32_t dstSlot = p->dst_tp_idx;
    const uint32_t bufIdx = (dstSlot < 128u) ? static_cast<uint32_t>(p->posted_buf_idx[dstSlot]) : slot;
    p->dst_tp_idx = (dstSlot + 1u) % p->nentries;
    uint8_t *rxBuf = p->buf_pool_va + static_cast<size_t>(bufIdx) * p->buf_stride;
    size_t copied = 0u;
    if (out_buf != nullptr && nbytes <= p->buf_stride && nbytes <= out_cap) {
        wcnCacheCleanInv(rxBuf, nbytes);
        wcnCopy(out_buf, rxBuf, nbytes);
        copied = nbytes;
    } else {
        p->rx_drops += 1u;
    }
    if (out_len) {
        *out_len = copied;
    }
    if (out_gather) {
        *out_gather = gather;
    }
    if (gather) {
        p->rx_gathers += 1u;
    }
    /* Clean/invalidate buffer before returning it to hardware DMA */
    wcnCacheCleanInv(rxBuf, p->buf_stride);
    const uint64_t biova = p->buf_pool_iova + static_cast<uint64_t>(bufIdx) * p->buf_stride;
    uint8_t *ddesc = p->dst_ring_va + static_cast<size_t>(p->dst_hp_idx) * 8u;
    tb376fc_wifi_ce_pack_dst_desc(biova, ddesc);
    if (p->dst_hp_idx < 128u) {
        p->posted_buf_idx[p->dst_hp_idx] = static_cast<uint16_t>(bufIdx);
    }
    wcnDsbSy();
    p->dst_hp_idx = (p->dst_hp_idx + 1u) % p->nentries;
    barWr32(bar_va, dHp + TB376FC_WIFI_SRNG_PTR_HP, p->dst_hp_idx * 2u);
    wcnDsbSy();
    return (copied > 0u) ? TB376FC_WIFI_CE_SEG_OK : TB376FC_WIFI_CE_SEG_DROPPED;
}

struct WcnCeReapCtx {
    uintptr_t    bar_va;
    WcnCeRxPipe *pipe;
};

static Tb376fcWifiCeSegStatus ceReapRxSegTrampoline(
    void *ctx, uint8_t *out_buf, size_t out_cap, size_t *out_len, bool *out_gather) {
    WcnCeReapCtx *c = static_cast<WcnCeReapCtx *>(ctx);
    return ceReapRxSeg(c->bar_va, c->pipe, out_buf, out_cap, out_len, out_gather);
}

static void ceReapRxDelay10Us(void * /*ctx*/) {
    IODelay(10u);
}

static bool ceReapRxOne(uintptr_t bar_va, WcnCeRxPipe *p, uint8_t *out_buf, size_t out_cap, size_t *out_len) {
    WcnCeReapCtx ctx = { bar_va, p };
    return tb376fc_wifi_ce_reassemble_one(
        ceReapRxSegTrampoline, ceReapRxDelay10Us, &ctx, out_buf, out_cap, out_len, 200u);
}

static uint32_t getWifiSettingsEnabled(void);
static ifnet_t getWifiEn1Ifp(void);
static void attachWifiEn1Interface(const uint8_t mac[6]);
static void syncScanTblToA11(const uint8_t *live_mac, bool from_hw_scan);
static void clearA11ScanStateOnFatal(void);
static void postWifiKevEvent(uint32_t event_code, const void *payload, uint32_t payload_len);
static void servicePendingWifiEventsNoHw(bool hw_live);
static uint32_t consumePendingHwScanReq(void);
static bool sampleWifiTouchRecent(uint64_t nowMs);
static bool consumePendingAssocReq(
    uint8_t out_ssid[32], uint8_t *out_ssid_len, uint8_t out_bssid[6],
    uint8_t out_pmk[32], uint32_t *out_pmk_len,
    char out_pass[65], uint32_t *out_pass_len);
static bool consumePendingDisassocReq(void);
static bool hasPendingWifiCtrlCmd(bool allow_hw_scan);
static void commitAssocSuccessToA11(
    const uint8_t bssid[6], const uint8_t *ssid, uint8_t ssid_len,
    uint8_t channel, uint8_t band_5ghz, int16_t rssi_dbm,
    const uint8_t *rsn_ie, uint8_t rsn_ie_len, uint32_t cipher);
static void commitAssocFailToA11(uint32_t a11_result, uint32_t ieee_status);
static void markDisconnectedToA11(bool ap_initiated, uint32_t reason, const uint8_t bssid[6]);
static uint32_t isA11PowerOn(void);
static void maybeLogWifiA11Stats(bool force_first);
static uint64_t wifiNowMs(void);
static void noteLiveScanDoneToPacer(uint64_t now_ms);
static void noteInteractiveScanWake(uint64_t now_ms);
static void noteHwScanAborted(uint64_t now_ms);
static void deferSleepHwScanDone(uint64_t now_ms);
static void getScanPacerDiagCounts(uint32_t *out_sleep_sup, uint32_t *out_coalesced);
static bool isWifiSleepScanSuppressedNow(void);
static bool hasUrgentWifiCtrlCmd(void);
static void dropStaleBgHwScanReq(void);
static void setHwScanInFlight(bool active);
static bool isA11ReadyForE2eUnassocDisconnProbe(uint64_t now_ms, uint64_t *out_ttl_age_ms);
static void wifiSvcWakeLoop(void);
static void wifiSvcSleepMs(uint32_t sleepMs);

/* ========================================================================== */
/* WCN7750 UMAC SRNG Hardware Data Plane & Live Association State      */
/* ========================================================================== */

static constexpr uint64_t kWifiIovaDpPool      = UINT64_C(0x00000000b0500000);
static constexpr uint32_t kWifiRx0Entries      = 256u;
static constexpr uint32_t kWifiRx1Entries      = 128u;
static constexpr uint32_t kWifiTxBufCount      = 128u;
static constexpr uint32_t kWifiMgmtTxBufCount  = 16u;
static constexpr uint32_t kWifiBufStride       = 2048u;
static constexpr uint32_t kWifiEn1TxQSize      = 64u;
static constexpr uint32_t kWifiEn1MaxFrame     = 1536u;

struct UmacSrng {
    uint32_t reg0_chip;
    uint32_t reg1_chip;
    uint32_t ring_id;
    uint32_t nentries;
    uint32_t entry_words;
    uint32_t misc_val;
    uint32_t hp_idx;
    uint32_t tp_idx;
    uint32_t poll_cnt;
    uint8_t *ring_va;
    uint64_t ring_iova;
    uint64_t shadow_iova;
    volatile uint32_t *shadow_va;
};

struct WifiRxdmaRefillRing {
    uint32_t nentries;
    uint32_t hp_idx;
    uint32_t cookie_base;
    uint8_t  rbm;
    uint8_t *ring_va;
    volatile uint32_t *hp_va;
    volatile uint32_t *tp_va;
    uint8_t *pool_va;
    uint64_t pool_iova;
};

struct WifiDpCtx {
    bool initialized;
    UmacSrng wbm_idle_link;
    UmacSrng sw2wbm_rel;
    UmacSrng sw2tcl1;
    UmacSrng wbm2sw0;
    UmacSrng wbm2sw3;
    UmacSrng reo2sw1;
    UmacSrng reo_exc;
    UmacSrng reo_reinject;
    UmacSrng reo_cmd;
    UmacSrng reo_status;
    WifiRxdmaRefillRing rxdma0;
    WifiRxdmaRefillRing rxdma1;
    WifiRxdmaRefillRing rxdma_aux;
    volatile uint32_t *htt_hp_va;
    volatile uint32_t *htt_tp_va;
    uint8_t *ce_pool_va;
    uint64_t ce_pool_iova;
    size_t   ce_pool_bytes;
    uint8_t *link_descs_va;
    uint64_t link_descs_iova;
    size_t   link_descs_bytes;
    uint8_t *tx_pool_va;
    uint64_t tx_pool_iova;
    uint8_t  tx_in_flight[kWifiTxBufCount];
    uint32_t tx_next_slot;
    uint8_t *mgmt_tx_va;
    uint64_t mgmt_tx_iova;
    uint32_t mgmt_next_slot;
    volatile uint64_t tx_submitted;
    volatile uint64_t tx_completed;
    volatile uint64_t tx_acked;
    volatile uint64_t tx_err;
    volatile uint64_t rx_reo_pkts;
    volatile uint64_t rx_wbm_pkts;
    volatile uint64_t rx_frames;
    volatile uint64_t rx_eapol;
    volatile uint64_t rx_en1_delivered;
    volatile uint64_t rx_drops;
    volatile uint32_t link_recycled;
    volatile uint32_t link_rel_full;
    volatile uint32_t link_chained;
};

struct WifiLiveAssocCtx {
    bool     vdev_started;
    bool     peer_created;
    bool     connected;
    volatile uint32_t authorized;
    bool     is_wpa2;
    bool     pmf_en;
    bool     vdev_start_resp_seen;
    uint32_t vdev_start_status;
    bool     vdev_stopped_seen;
    bool     peer_delete_resp_seen;
    uint32_t mgmt_comp_desc;
    uint32_t mgmt_comp_status;
    bool     auth_resp_seen;
    uint16_t auth_resp_status;
    bool     assoc_resp_seen;
    uint16_t assoc_resp_status;
    uint16_t assoc_aid;
    bool     deauth_rx_seen;
    bool     bmiss_disconnect_seen;
    uint16_t deauth_rx_reason;
    uint8_t  bssid[6];
    uint8_t  ssid[32];
    uint8_t  ssid_len;
    uint16_t freq_mhz;
    uint8_t  channel;
    uint8_t  band_5ghz;
    int16_t  rssi_dbm;
    uint16_t ap_capab;
    uint8_t  rsn_ie[128];
    uint8_t  rsn_ie_len;
    uint16_t seq_num;
    uint32_t mgmt_desc_seq;
    uint16_t bss_ast_idx;
    uint8_t  bss_ast_hash;
    bool     dhcp_ip_logged;
    uint8_t  en1_ip[4];
    Tb376fcWifi4WayCtx fourway;
};

static WifiDpCtx gDp;
static WifiLiveAssocCtx gWifiAssoc;
static WcnDmaBuf gDpPoolDma;

static uint8_t  gEn1TxSlots[kWifiEn1TxQSize][kWifiEn1MaxFrame];
static uint16_t gEn1TxLens[kWifiEn1TxQSize];
static uint32_t gEn1TxHead = 0u;
static uint32_t gEn1TxTail = 0u;
static uint32_t gEn1TxSpin = 0u;
static volatile uint32_t gPendingKctlConnect = 0u;
static volatile uint32_t gPendingKctlDisassoc = 0u;
static uint8_t  gKctlSsid[33];
static uint8_t  gKctlSsidLen = 0u;
static uint8_t  gKctlPsk[65];
static uint8_t  gKctlPskLen = 0u;

static bool en1TxQueueHasPending(void) {
    return __atomic_load_n(&gEn1TxHead, __ATOMIC_ACQUIRE) !=
           __atomic_load_n(&gEn1TxTail, __ATOMIC_ACQUIRE);
}

static uint32_t en1TxQueueDepth(void) {
    const uint32_t h = __atomic_load_n(&gEn1TxHead, __ATOMIC_ACQUIRE);
    const uint32_t t = __atomic_load_n(&gEn1TxTail, __ATOMIC_ACQUIRE);
    return (h + kWifiEn1TxQSize - t) % kWifiEn1TxQSize;
}

static bool en1TxQueuePush(const uint8_t *frame, size_t len) {
    if (!frame || len < ETHER_HDR_LEN || len > kWifiEn1MaxFrame) return false;
    while (__atomic_exchange_n(&gEn1TxSpin, 1u, __ATOMIC_ACQUIRE) != 0u) {
        IODelay(1u);
    }
    const uint32_t next = (gEn1TxHead + 1u) % kWifiEn1TxQSize;
    bool ok = false;
    if (next != gEn1TxTail) {
        wcnCopy(gEn1TxSlots[gEn1TxHead], frame, len);
        gEn1TxLens[gEn1TxHead] = static_cast<uint16_t>(len);
        __atomic_store_n(&gEn1TxHead, next, __ATOMIC_RELEASE);
        ok = true;
    }
    __atomic_store_n(&gEn1TxSpin, 0u, __ATOMIC_RELEASE);
    if (ok) {
        wifiSvcWakeLoop();
    }
    return ok;
}

static bool en1TxQueuePop(uint8_t *out_frame, size_t out_cap, size_t *out_len) {
    while (__atomic_exchange_n(&gEn1TxSpin, 1u, __ATOMIC_ACQUIRE) != 0u) {
        IODelay(1u);
    }
    bool ok = false;
    if (gEn1TxTail != gEn1TxHead) {
        const uint16_t len = gEn1TxLens[gEn1TxTail];
        if (len <= out_cap) {
            wcnCopy(out_frame, gEn1TxSlots[gEn1TxTail], len);
            *out_len = len;
            ok = true;
        }
        __atomic_store_n(&gEn1TxTail, (gEn1TxTail + 1u) % kWifiEn1TxQSize, __ATOMIC_RELEASE);
    }
    __atomic_store_n(&gEn1TxSpin, 0u, __ATOMIC_RELEASE);
    return ok;
}

static void en1TxQueueFlush(void) {
    while (__atomic_exchange_n(&gEn1TxSpin, 1u, __ATOMIC_ACQUIRE) != 0u) {
        IODelay(1u);
    }
    __atomic_store_n(&gEn1TxHead, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gEn1TxTail, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gEn1TxSpin, 0u, __ATOMIC_RELEASE);
}

static void deliverRxEthToEn1(const uint8_t *frame, size_t frame_len) {
    ifnet_t ifp = getWifiEn1Ifp();
    if (!ifp || !frame || frame_len < ETHER_HDR_LEN || frame_len > kWifiEn1MaxFrame) {
        return;
    }
    unsigned int maxChunks = 1u;
    mbuf_t m = nullptr;
    if (mbuf_allocpacket(MBUF_DONTWAIT, frame_len, &maxChunks, &m) != 0 || !m) {
        ifnet_stat_increment_in(ifp, 0, 0, 1);
        return;
    }
    if (mbuf_copyback(m, 0, frame_len, frame, MBUF_DONTWAIT) != 0) {
        mbuf_freem(m);
        ifnet_stat_increment_in(ifp, 0, 0, 1);
        return;
    }
    bpf_tap_in(ifp, DLT_EN10MB, m, nullptr, 0);
    void *hdr = mbuf_data(m);
    mbuf_pkthdr_setheader(m, hdr);
    mbuf_adj(m, ETHER_HDR_LEN);
    mbuf_pkthdr_setrcvif(m, ifp);

    struct ifnet_stat_increment_param inc;
    wcnZero(&inc, sizeof(inc));
    inc.packets_in = 1;
    inc.bytes_in = static_cast<uint32_t>(frame_len);
    if (ifnet_input(ifp, m, &inc) != 0) {
        mbuf_freem(m);
        ifnet_stat_increment_in(ifp, 0, 0, 1);
    } else {
        __atomic_fetch_add(&gDp.rx_en1_delivered, 1ull, __ATOMIC_RELAXED);
    }
}

static void hwInitUmacSrc(uintptr_t bar_va, UmacSrng *r, uint32_t prefill_hp_entries) {
    const uint32_t b = r->reg0_chip;
    const uint32_t h = r->reg1_chip;
    const uint32_t ringDwords = r->nentries * r->entry_words;
    barWr32(bar_va, b + TB376FC_WIFI_SRNG_REG_MISC,
            barRd32(bar_va, b + TB376FC_WIFI_SRNG_REG_MISC) & ~0x40u);
    barWr32(bar_va, b + TB376FC_WIFI_SRNG_REG_BASE_LSB, static_cast<uint32_t>(r->ring_iova));
    barWr32(bar_va, b + TB376FC_WIFI_SRNG_REG_BASE_MSB,
            static_cast<uint32_t>((r->ring_iova >> 32) & 0xffu) | (ringDwords << 8));
    barWr32(bar_va, b + TB376FC_WIFI_SRNG_REG_ID, r->entry_words);
    barWr32(bar_va, b + TB376FC_WIFI_SRNG_SRC_CONS_INT_IX0, 0u);
    barWr32(bar_va, b + TB376FC_WIFI_SRNG_SRC_CONS_INT_IX1, 0u);
    barWr32(bar_va, b + TB376FC_WIFI_SRNG_SRC_TP_ADDR_LSB, static_cast<uint32_t>(r->shadow_iova));
    barWr32(bar_va, b + TB376FC_WIFI_SRNG_SRC_TP_ADDR_MSB, static_cast<uint32_t>(r->shadow_iova >> 32));
    /* Exact hal_srng_src_hw_init_generic (0x403580..0x403664): init HP=0,TP=0 -> enable MISC -> advance HP */
    barWr32(bar_va, h + TB376FC_WIFI_SRNG_PTR_HP, 0u);
    barWr32(bar_va, h + TB376FC_WIFI_SRNG_PTR_TP, 0u);
    barWr32(bar_va, b + TB376FC_WIFI_SRNG_REG_MISC, r->misc_val);
    wcnDsbSy();
    r->hp_idx = prefill_hp_entries;
    r->tp_idx = 0u;
    if (prefill_hp_entries > 0u) {
        barWr32(bar_va, h + TB376FC_WIFI_SRNG_PTR_HP, prefill_hp_entries * r->entry_words);
        wcnDsbSy();
    }
}

static void hwInitUmacDst(uintptr_t bar_va, UmacSrng *r) {
    const uint32_t b = r->reg0_chip;
    const uint32_t h = r->reg1_chip;
    const uint32_t ringDwords = r->nentries * r->entry_words;
    barWr32(bar_va, b + TB376FC_WIFI_SRNG_REG_MISC,
            barRd32(bar_va, b + TB376FC_WIFI_SRNG_REG_MISC) & ~0x40u);
    barWr32(bar_va, b + TB376FC_WIFI_SRNG_REG_BASE_LSB, static_cast<uint32_t>(r->ring_iova));
    barWr32(bar_va, b + TB376FC_WIFI_SRNG_REG_BASE_MSB,
            static_cast<uint32_t>((r->ring_iova >> 32) & 0xffu) | (ringDwords << 8));
    barWr32(bar_va, b + TB376FC_WIFI_SRNG_REG_ID, (r->ring_id << 8) | r->entry_words);
    barWr32(bar_va, b + TB376FC_WIFI_SRNG_DST_PROD_INT_SETUP, 0u);
    barWr32(bar_va, b + TB376FC_WIFI_SRNG_DST_HP_ADDR_LSB, static_cast<uint32_t>(r->shadow_iova));
    barWr32(bar_va, b + TB376FC_WIFI_SRNG_DST_HP_ADDR_MSB, static_cast<uint32_t>(r->shadow_iova >> 32));
    barWr32(bar_va, h + TB376FC_WIFI_SRNG_PTR_HP, 0u);
    barWr32(bar_va, h + TB376FC_WIFI_SRNG_PTR_TP, 0u);
    r->hp_idx = 0u;
    r->tp_idx = 0u;
    r->poll_cnt = 0u;
    barWr32(bar_va, b + TB376FC_WIFI_SRNG_REG_MISC, r->misc_val);
    wcnDsbSy();
}

static uint32_t gDpTxDiagBudget = 12u;
static uint32_t gDpTxcDiagBudget = 12u;

static void dpReplenishRxCookie(uint32_t cookie) {
    WifiRxdmaRefillRing *rr = nullptr;
    uint32_t idx = 0u;
    if (cookie >= 1u && cookie <= kWifiRx0Entries) {
        rr = &gDp.rxdma0;
        idx = cookie - 1u;
    } else if (cookie >= 257u && cookie < 257u + kWifiRx1Entries) {
        rr = &gDp.rxdma1;
        idx = cookie - 257u;
    } else if (cookie >= 513u && cookie < 513u + 128u) {
        rr = &gDp.rxdma_aux;
        idx = cookie - 513u;
    } else {
        return;
    }
    if (!rr->ring_va || !rr->hp_va || !rr->pool_va || rr->nentries < 2u) return;
    if (rr->tp_va && !tb376fc_wifi_rxdma_can_replenish(rr->hp_idx, *rr->tp_va, rr->nentries)) {
        return;
    }
    uint8_t *buf = rr->pool_va + static_cast<size_t>(idx) * kWifiBufStride;
    wcnZero(buf, TB376FC_WCN_HAL_RX_DESC_BYTES);
    wcnCacheCleanInv(buf, TB376FC_WCN_RX_BUF_ADVERTISED_SIZE);
    const uint64_t biova = rr->pool_iova + static_cast<uint64_t>(idx) * kWifiBufStride;
    const uint32_t wireCookie = rr->cookie_base + idx;
    tb376fc_wifi_rxdma_pack_buf_desc(
        biova, wireCookie, rr->rbm,
        rr->ring_va + static_cast<size_t>(rr->hp_idx) * 8u);
    wcnDsbSy();
    rr->hp_idx = (rr->hp_idx + 1u) % rr->nentries;
    *rr->hp_va = rr->hp_idx * 2u;
    wcnDsbSy();
}

static uint8_t *dpResolveRxBuf(uint64_t paddr, uint32_t cookie, uint32_t *out_rep_cookie) {
    if (out_rep_cookie) *out_rep_cookie = 0u;
    if (paddr != 0ull) {
        const uint64_t rx0Span = static_cast<uint64_t>(kWifiRx0Entries) * kWifiBufStride;
        const uint64_t rx1Span = static_cast<uint64_t>(kWifiRx1Entries) * kWifiBufStride;
        const uint64_t auxSpan = 128ull * kWifiBufStride;
        uint64_t off = 0ull;
        if (gDp.rxdma0.pool_va && tb376fc_wifi_dp_validate_rx_paddr(
                paddr, gDp.rxdma0.pool_iova, rx0Span, kWifiBufStride,
                TB376FC_WCN_RX_BUF_ADVERTISED_SIZE, &off)) {
            if (out_rep_cookie) *out_rep_cookie = 1u + static_cast<uint32_t>(off / kWifiBufStride);
            return gDp.rxdma0.pool_va + static_cast<size_t>(off);
        }
        if (gDp.rxdma1.pool_va && tb376fc_wifi_dp_validate_rx_paddr(
                paddr, gDp.rxdma1.pool_iova, rx1Span, kWifiBufStride,
                TB376FC_WCN_RX_BUF_ADVERTISED_SIZE, &off)) {
            if (out_rep_cookie) *out_rep_cookie = 257u + static_cast<uint32_t>(off / kWifiBufStride);
            return gDp.rxdma1.pool_va + static_cast<size_t>(off);
        }
        if (gDp.rxdma_aux.pool_va && tb376fc_wifi_dp_validate_rx_paddr(
                paddr, gDp.rxdma_aux.pool_iova, auxSpan, kWifiBufStride,
                TB376FC_WCN_RX_BUF_ADVERTISED_SIZE, &off)) {
            if (out_rep_cookie) *out_rep_cookie = 513u + static_cast<uint32_t>(off / kWifiBufStride);
            return gDp.rxdma_aux.pool_va + static_cast<size_t>(off);
        }
        if (gDp.ce_pool_va && tb376fc_wifi_dp_validate_rx_paddr(
                paddr, gDp.ce_pool_iova, gDp.ce_pool_bytes, 0u,
                TB376FC_WCN_RX_BUF_ADVERTISED_SIZE, &off)) {
            return gDp.ce_pool_va + static_cast<size_t>(off);
        }
    }
    if (cookie >= 1u && cookie <= kWifiRx0Entries && gDp.rxdma0.pool_va) {
        if (out_rep_cookie) *out_rep_cookie = cookie;
        return gDp.rxdma0.pool_va + static_cast<size_t>(cookie - 1u) * kWifiBufStride;
    }
    if (cookie >= 257u && cookie < 257u + kWifiRx1Entries && gDp.rxdma1.pool_va) {
        if (out_rep_cookie) *out_rep_cookie = cookie;
        return gDp.rxdma1.pool_va + static_cast<size_t>(cookie - 257u) * kWifiBufStride;
    }
    if (cookie >= 513u && cookie < 513u + 128u && gDp.rxdma_aux.pool_va) {
        if (out_rep_cookie) *out_rep_cookie = cookie;
        return gDp.rxdma_aux.pool_va + static_cast<size_t>(cookie - 513u) * kWifiBufStride;
    }
    return nullptr;
}

static void dpRecycleLinkDesc(uintptr_t bar_va, uint64_t link_iova) {
    /* Exact stock qca_cld3_wcn7750.ko dp_rx_link_desc_return_by_addr (0x3ec1ac) ->
     * hal_rx_msdu_link_desc_set_be (0x3f763c): return link descriptors EXCLUSIVELY via
     * SW2WBM_RELEASE (0x79, w2=0x00000044). NEVER write WBM_IDLE_LINK (0x78) after boot init! */
    if (!gDp.initialized || !gDp.sw2wbm_rel.ring_va || link_iova == 0ull) return;
    if (link_iova < gDp.link_descs_iova ||
        (link_iova - gDp.link_descs_iova) + TB376FC_WIFI_DP_LINK_DESC_BYTES > gDp.link_descs_bytes ||
        ((link_iova - gDp.link_descs_iova) % TB376FC_WIFI_DP_LINK_DESC_BYTES) != 0ull) {
        return;
    }
    UmacSrng *rel = &gDp.sw2wbm_rel;
    const uint32_t ringDwords = rel->nentries * rel->entry_words;
    wcnDsbSy();
    uint32_t tpDw = rel->shadow_va ? *rel->shadow_va : 0u;
    if (tpDw >= ringDwords ||
        !tb376fc_wifi_dp_src_ring_has_space(rel->hp_idx, tpDw, rel->nentries, rel->entry_words)) {
        if (!gWifiPsRt.armed || gWifiPsRt.ps.soc_awake != 0u) {
            tpDw = barRd32(bar_va, rel->reg1_chip + TB376FC_WIFI_SRNG_PTR_TP);
        }
        if (tpDw >= ringDwords ||
            !tb376fc_wifi_dp_src_ring_has_space(rel->hp_idx, tpDw, rel->nentries, rel->entry_words)) {
            __atomic_fetch_add(&gDp.link_rel_full, 1u, __ATOMIC_RELAXED);
            return;
        }
    }
    const uint32_t lck = 1u + static_cast<uint32_t>(
        (link_iova - gDp.link_descs_iova) / TB376FC_WIFI_DP_LINK_DESC_BYTES);
    uint8_t *slot = rel->ring_va + static_cast<size_t>(rel->hp_idx) * 32u;
    if (!tb376fc_wifi_dp_pack_sw2wbm_link_rel(link_iova, lck, slot)) return;
    wcnDsbSy();
    rel->hp_idx = (rel->hp_idx + 1u) % rel->nentries;
    barWr32(bar_va, rel->reg1_chip + TB376FC_WIFI_SRNG_PTR_HP, rel->hp_idx * rel->entry_words);
    wcnDsbSy();
    __atomic_fetch_add(&gDp.link_recycled, 1u, __ATOMIC_RELAXED);
}

static uint32_t dpCountTxInFlight(void) {
    if (!gDp.initialized) return 0u;
    uint32_t cnt = 0u;
    for (uint32_t i = 0u; i < kWifiTxBufCount; ++i) {
        if (gDp.tx_in_flight[i] != 0u) {
            ++cnt;
        }
    }
    return cnt;
}

static bool dpHasFreeTxSlot(void) {
    if (!gDp.initialized) return false;
    if (!tb376fc_wifi_ps_tx_ring_has_slot(dpCountTxInFlight(), kWifiTxBufCount, gDp.sw2tcl1.nentries)) {
        return false;
    }
    for (uint32_t i = 0u; i < kWifiTxBufCount; ++i) {
        const uint32_t cand = (gDp.tx_next_slot + i) % kWifiTxBufCount;
        if (gDp.tx_in_flight[cand] == 0u) return true;
    }
    return false;
}

static uint32_t dpSendEthFrame(uintptr_t bar_va, const uint8_t *eth, size_t len, uint8_t tid) {
    if (!gDp.initialized || !eth || len < ETHER_HDR_LEN || len > kWifiBufStride) return 0u;
    if (!tb376fc_wifi_ps_tx_ring_has_slot(dpCountTxInFlight(), kWifiTxBufCount, gDp.sw2tcl1.nentries)) {
        return 0u;
    }
    uint32_t slot = kWifiTxBufCount;
    for (uint32_t i = 0u; i < kWifiTxBufCount; ++i) {
        const uint32_t cand = (gDp.tx_next_slot + i) % kWifiTxBufCount;
        if (gDp.tx_in_flight[cand] == 0u) {
            slot = cand;
            gDp.tx_next_slot = (cand + 1u) % kWifiTxBufCount;
            break;
        }
    }
    if (slot >= kWifiTxBufCount) return 0u;

    uint8_t *dstBuf = gDp.tx_pool_va + static_cast<size_t>(slot) * kWifiBufStride;
    const uint64_t biova = gDp.tx_pool_iova + static_cast<uint64_t>(slot) * kWifiBufStride;
    wcnCopy(dstBuf, eth, len);
    /* Belt-and-suspenders: guarantee Ethernet SA (802.11 Addr2 TA) matches hardware STA MAC! */
    const bool staMacOk = (gWmi.sta_mac[0] | gWmi.sta_mac[1] | gWmi.sta_mac[2] |
                           gWmi.sta_mac[3] | gWmi.sta_mac[4] | gWmi.sta_mac[5]) != 0u;
    if (staMacOk && wcnCmp(dstBuf + 6u, gWmi.sta_mac, 6u) != 0) {
        if (gDpTxDiagBudget > 0u) {
            IOLog("[tb376fc-wifi-dp] TX rewrite SA %02x:%02x:%02x:%02x:%02x:%02x -> %02x:%02x:%02x:%02x:%02x:%02x\n",
                  dstBuf[6], dstBuf[7], dstBuf[8], dstBuf[9], dstBuf[10], dstBuf[11],
                  gWmi.sta_mac[0], gWmi.sta_mac[1], gWmi.sta_mac[2],
                  gWmi.sta_mac[3], gWmi.sta_mac[4], gWmi.sta_mac[5]);
        }
        wcnCopy(dstBuf + 6u, gWmi.sta_mac, 6u);
    }
    wcnCacheCleanInv(dstBuf, len);

    const uint32_t cookie = slot + 1u;
    gDp.tx_in_flight[slot] = 1u;
    UmacSrng *tcl = &gDp.sw2tcl1;
    uint8_t *desc = tcl->ring_va + static_cast<size_t>(tcl->hp_idx) * 32u;
    const uint32_t hlmMeta = static_cast<uint32_t>(gWifiAssoc.bss_ast_idx) |
                             (static_cast<uint32_t>(gWifiAssoc.bss_ast_hash & 0x0fu) << 20);
    tb376fc_wcn_pack_tcl_data_cmd_ex(
        biova, static_cast<uint16_t>(len), cookie, 0u, tid, 0u, hlmMeta, desc);
    wcnDsbSy();

    tcl->hp_idx = (tcl->hp_idx + 1u) % tcl->nentries;
    barWr32(bar_va, tcl->reg1_chip + TB376FC_WIFI_SRNG_PTR_HP, tcl->hp_idx * 8u);
    wcnDsbSy();
    __atomic_fetch_add(&gDp.tx_submitted, 1ull, __ATOMIC_RELEASE);
    if (gDpTxDiagBudget > 0u) {
        --gDpTxDiagBudget;
        IOLog("[tb376fc-wifi-dp] TX ck=%u len=%lu tid=%u etype=0x%04x da=%02x:%02x sa=%02x:%02x ast=0x%x\n",
              cookie, static_cast<unsigned long>(len), static_cast<uint32_t>(tid),
              rdBe16(dstBuf + 12u), dstBuf[4], dstBuf[5], dstBuf[10], dstBuf[11], hlmMeta);
    }
    return cookie;
}

static uint32_t dpReapTxComp(uintptr_t bar_va) {
    if (!gDp.initialized) return 0u;
    UmacSrng *wbm = &gDp.wbm2sw0;
    const uint32_t ringDwords = wbm->nentries * 8u;
    uint32_t reaped = 0u;
    for (uint32_t budget = 0u; budget < 64u; ++budget) {
        const uint32_t curTpDwords = wbm->tp_idx * 8u;
        const bool hasShadow = (wbm->shadow_va != nullptr);
        wcnDsbSy();
        const uint32_t shHp = hasShadow ? *wbm->shadow_va : curTpDwords;
        const uint32_t mmioHp = (!hasShadow && (!gWifiPsRt.armed || gWifiPsRt.ps.soc_awake != 0u))
                                    ? barRd32(bar_va, wbm->reg1_chip + TB376FC_WIFI_SRNG_PTR_HP)
                                    : curTpDwords;
        const uint32_t hwHp = tb376fc_wifi_dp_dst_srng_select_hp(
            hasShadow ? 1 : 0, shHp, mmioHp, curTpDwords, ringDwords);
        if (hwHp == curTpDwords) break;
        /* Explicit ARM64 load barrier AFTER *shadow_va and BEFORE desc[0..31] */
        wcnDsbSy();

        uint8_t *desc = wbm->ring_va + static_cast<size_t>(wbm->tp_idx) * 32u;
        Tb376fcWcnWbmTxComp comp;
        const bool ok = tb376fc_wcn_unpack_wbm_tx_comp(desc, &comp);
        const uint32_t act = tb376fc_wifi_dp_txc_decide(
            ok ? 1 : 0, &wbm->poll_cnt, TB376FC_WIFI_DP_TXC_INVALID_RETRY_MAX);
        if (act == static_cast<uint32_t>(TB376FC_WIFI_DP_TXC_RETRY_HOLD)) {
            break;
        }
        const uint64_t txSubNow = __atomic_load_n(&gDp.tx_submitted, __ATOMIC_ACQUIRE);
        uint64_t txCompNow = __atomic_load_n(&gDp.tx_completed, __ATOMIC_RELAXED);
        uint64_t txAckNow  = __atomic_load_n(&gDp.tx_acked, __ATOMIC_RELAXED);
        uint64_t txErrNow  = __atomic_load_n(&gDp.tx_err, __ATOMIC_RELAXED);
        tb376fc_wifi_dp_txc_account(
            act, comp.cookie, comp.tqm_release_reason, comp.wbm_internal_err,
            gDp.tx_in_flight, kWifiTxBufCount, txSubNow,
            &txCompNow, &txAckNow, &txErrNow);
        __atomic_store_n(&gDp.tx_completed, txCompNow, __ATOMIC_RELEASE);
        __atomic_store_n(&gDp.tx_acked, txAckNow, __ATOMIC_RELAXED);
        __atomic_store_n(&gDp.tx_err, txErrNow, __ATOMIC_RELAXED);
        if (act == static_cast<uint32_t>(TB376FC_WIFI_DP_TXC_CONSUME_OK)) {
            if (gDpTxcDiagBudget > 0u) {
                --gDpTxcDiagBudget;
                IOLog("[tb376fc-wifi-dp] TXC ck=%u src=%u rsn=%u ierr=%u peer=%u txc=%u\n",
                      comp.cookie, static_cast<uint32_t>(comp.release_src),
                      static_cast<uint32_t>(comp.tqm_release_reason),
                      static_cast<uint32_t>(comp.wbm_internal_err),
                      static_cast<uint32_t>(comp.peer_id),
                      static_cast<uint32_t>(comp.transmit_cnt));
            }
        } else if (gDpTxcDiagBudget > 0u) {
            --gDpTxcDiagBudget;
            IOLog("[tb376fc-wifi-dp] TXC-SKIP tp=%u hp=%u ck=%u w0=0x%x w1=0x%x w2=0x%x\n",
                  curTpDwords, hwHp, comp.cookie,
                  rdLe32(desc + 0x00u), rdLe32(desc + 0x04u), rdLe32(desc + 0x08u));
        }
        wcnZero(desc, 32u);
        wcnDsbSy();
        wbm->tp_idx = (wbm->tp_idx + 1u) % wbm->nentries;
        barWr32(bar_va, wbm->reg1_chip + TB376FC_WIFI_SRNG_PTR_TP, wbm->tp_idx * 8u);
        wcnDsbSy();
        ++reaped;
    }
    return reaped;
}

static uint32_t gDpRxDiagBudget = 12u;

static uint32_t evictBssidFromScanTbl(const uint8_t bssid[6]) {
    lockStateSpin();
    const uint32_t evicted = tb376fc_wifi_ps_scan_evict_bssid(
        gScanTbl.aps, &gScanTbl.count, TB376FC_WIFI_MAX_SCAN_APS,
        sizeof(Tb376fcWifiApEntry), offsetof(Tb376fcWifiApEntry, bssid), bssid);
    if (evicted > 0u) {
        gFormattedScanLen = 0u;
        __atomic_store_n(&tb376fc_wifi_scan_ap_count, gScanTbl.count, __ATOMIC_RELEASE);
    }
    unlockStateSpin();
    return evicted;
}

static void handleWifiWmiEvent(
    const uint8_t *htc_pkt,
    size_t htc_len,
    Tb376fcWifiBmissState *bmiss_st) {
    Tb376fcWcnVdevStartResp sresp;
    if (tb376fc_wcn_parse_vdev_start_resp(htc_pkt, htc_len, &sresp)) {
        gWifiAssoc.vdev_start_resp_seen = true;
        gWifiAssoc.vdev_start_status = sresp.status;
        IOLog("[tb376fc-wifi] WMI_VDEV_START_RESP vdev=%u type=%u status=%u mac_id=%u\n",
              sresp.vdev_id, sresp.resp_type, sresp.status, sresp.mac_id);
        return;
    }
    uint32_t stoppedVdev = 0u;
    if (tb376fc_wcn_parse_vdev_stopped(htc_pkt, htc_len, &stoppedVdev)) {
        gWifiAssoc.vdev_stopped_seen = true;
        return;
    }
    Tb376fcWifiPsWmiPeerDeleteResp pdelResp;
    if (tb376fc_wifi_ps_parse_wmi_peer_delete_resp(htc_pkt, htc_len, &pdelResp)) {
        if (pdelResp.vdev_id == 0u) {
            gWifiAssoc.peer_delete_resp_seen = true;
        }
        IOLog("[tb376fc-wifi] WMI_PEER_DELETE_RESP vdev=%u st=%u mac=%02x:%02x:%02x:%02x:%02x:%02x\n",
              pdelResp.vdev_id, pdelResp.status,
              pdelResp.peer_mac[0], pdelResp.peer_mac[1], pdelResp.peer_mac[2],
              pdelResp.peer_mac[3], pdelResp.peer_mac[4], pdelResp.peer_mac[5]);
        return;
    }
    uint32_t roamVdev = 0u;
    uint32_t roamReason = 0u;
    int32_t roamRssi = 0;
    uint32_t roamNotif = 0u;
    if (tb376fc_wifi_ps_parse_wmi_roam_event(
            htc_pkt, htc_len, &roamVdev, &roamReason, &roamRssi, &roamNotif)) {
        if (gWifiAssoc.connected && !gWifiAssoc.bmiss_disconnect_seen && roamVdev == 0u) {
            const uint64_t rxNow = __atomic_load_n(&gDp.rx_frames, __ATOMIC_RELAXED);
            const bool disc = tb376fc_wifi_ps_bmiss_should_disconnect(
                bmiss_st, roamReason, roamNotif, wifiNowMs(), rxNow);
            if (disc ||
                roamReason == TB376FC_WMI_ROAM_REASON_BMISS ||
                roamReason == TB376FC_WMI_ROAM_REASON_DEAUTH ||
                roamNotif == TB376FC_WMI_ROAM_NOTIF_DISCONNECT) {
                const uint32_t streak = bmiss_st ? static_cast<uint32_t>(bmiss_st->streak) : 0u;
                IOLog("[tb376fc-wifi-dp] roam ev=0xb001 rsn=%u notif=%u rssi=%d streak=%u -> disc=%u\n",
                      roamReason, roamNotif, roamRssi, streak, disc ? 1u : 0u);
            }
            if (disc) {
                gWifiAssoc.bmiss_disconnect_seen = true;
            }
        }
        return;
    }
    Tb376fcWcnInstallKeyComp kcomp;
    if (tb376fc_wcn_parse_install_key_comp(htc_pkt, htc_len, &kcomp)) {
        IOLog("[tb376fc-wifi] WMI_INSTALL_KEY_COMP vdev=%u ix=%u fl=0x%x st=%u\n",
              kcomp.vdev_id, kcomp.key_ix, kcomp.key_flags, kcomp.status);
        return;
    }
    Tb376fcWcnMgmtTxComp comps[8];
    const uint32_t nComp = tb376fc_wcn_parse_mgmt_tx_comp(htc_pkt, htc_len, comps, 8u);
    if (nComp > 0u) {
        for (uint32_t i = 0u; i < nComp; ++i) {
            gWifiAssoc.mgmt_comp_desc = comps[i].desc_id;
            gWifiAssoc.mgmt_comp_status = comps[i].status;
            IOLog("[tb376fc-wifi] WMI_MGMT_TX_COMP desc=%u status=%u ppdu=%u\n",
                  comps[i].desc_id, comps[i].status, comps[i].ppdu_id);
        }
        return;
    }
    Tb376fcWcnMgmtRxFrame mrx;
    if (!tb376fc_wcn_parse_mgmt_rx(htc_pkt, htc_len, &mrx) || !mrx.frame || mrx.frame_len < 24u) {
        return;
    }
    const uint16_t fc = rdLe16(mrx.frame);
    const uint8_t ftype = static_cast<uint8_t>((fc >> 2) & 0x03u);
    const uint8_t fsub = static_cast<uint8_t>((fc >> 4) & 0x0fu);
    if (ftype != 0u) return;
    if (fsub == 11u) { /* Auth */
        uint16_t st = 0xffffu;
        if (tb376fc_wifi_parse_auth_resp(mrx.frame, mrx.frame_len, gWifiAssoc.bssid, gWmi.sta_mac, &st)) {
            gWifiAssoc.auth_resp_seen = true;
            gWifiAssoc.auth_resp_status = st;
            IOLog("[tb376fc-wifi] 802.11 AuthResp status=%u rssi=%d\n", st, mrx.rssi_dbm);
        }
    } else if (fsub == 1u || fsub == 3u) { /* AssocResp / ReassocResp */
        uint16_t st = 0xffffu, aid = 0u;
        if (tb376fc_wifi_parse_assoc_resp(mrx.frame, mrx.frame_len, gWifiAssoc.bssid, gWmi.sta_mac, &st, &aid)) {
            gWifiAssoc.assoc_resp_seen = true;
            gWifiAssoc.assoc_resp_status = st;
            gWifiAssoc.assoc_aid = aid;
            IOLog("[tb376fc-wifi] 802.11 AssocResp status=%u aid=%u rssi=%d\n", st, aid, mrx.rssi_dbm);
        }
    } else if ((fsub == 12u || fsub == 10u) && mrx.frame_len >= 26u &&
               tb376fc_wifi_mgmt_deauth_rx_active(gWifiAssoc.connected, gWifiAssoc.vdev_started)) {
        if (wcnCmp(mrx.frame + 16u, gWifiAssoc.bssid, 6u) == 0 &&
            (wcnCmp(mrx.frame + 4u, gWmi.sta_mac, 6u) == 0 || mrx.frame[4] == 0xffu)) {
            const bool isAuth = (__atomic_load_n(&gWifiAssoc.authorized, __ATOMIC_ACQUIRE) != 0u);
            if (!tb376fc_wcn_pmf_mgmt_deauth_allowed(
                    mrx.frame, mrx.frame_len, mrx.rx_status, gWifiAssoc.pmf_en, isAuth)) {
                IOLog("[tb376fc-wifi] PMF DROP unprotected/bcast Deauth/Disassoc sub=%u fc1=0x%02x st=0x%x\n",
                      fsub, mrx.frame[1], mrx.rx_status);
            } else {
                gWifiAssoc.deauth_rx_seen = true;
                gWifiAssoc.deauth_rx_reason = rdLe16(mrx.frame + 24u);
                IOLog("[tb376fc-wifi] 802.11 Deauth/Disassoc RX sub=%u reason=%u\n",
                      fsub, gWifiAssoc.deauth_rx_reason);
            }
        }
    }
}

template <typename SendWmiFn, typename DrainWmiFn>
static void handleRxEapolFrame(
    uintptr_t bar_va,
    const uint8_t *eth,
    size_t eth_len,
    SendWmiFn &&send_wmi,
    DrainWmiFn &&drain_wmi,
    uint32_t *out_actions) {
    static uint8_t eapolTxBuf[512];
    /* Snapshot key-install state before parsing so a ring-full EAPOL TX failure
     * cleanly rolls back install flags (keeping last_replay monotonic) for AP retry. */
    const Tb376fcWifi4WayState prevState = gWifiAssoc.fourway.state;
    const bool prevPtkInstalled = gWifiAssoc.fourway.ptk_installed;
    const bool prevGtkInstalled = gWifiAssoc.fourway.gtk_installed;
    const bool prevGtkValid = gWifiAssoc.fourway.gtk_valid;
    const uint8_t prevGtkIdx = gWifiAssoc.fourway.gtk_key_idx;
    const uint8_t prevGtkLen = gWifiAssoc.fourway.gtk_len;
    uint8_t prevGtk[32];
    uint8_t prevGtkRsc[8];
    wcnCopy(prevGtk, gWifiAssoc.fourway.gtk, sizeof(prevGtk));
    wcnCopy(prevGtkRsc, gWifiAssoc.fourway.gtk_rsc, sizeof(prevGtkRsc));

    size_t txLen = 0u;
    const uint32_t act = tb376fc_wifi_eapol_handle_rx(
        &gWifiAssoc.fourway, eth, eth_len, eapolTxBuf, sizeof(eapolTxBuf), &txLen);
    IOLog("[tb376fc-wifi] EAPOL RX len=%lu act=0x%x st=%u m1=%u m3=%u grp=%u tx=%lu\n",
          static_cast<unsigned long>(eth_len), act, static_cast<uint32_t>(gWifiAssoc.fourway.state),
          gWifiAssoc.fourway.m1_count, gWifiAssoc.fourway.m3_count,
          gWifiAssoc.fourway.group_rekey_count, static_cast<unsigned long>(txLen));

    const bool sendRequired = ((act & TB376FC_EAPOL_ACT_SEND_FRAME) != 0u && txLen > 0u);
    uint32_t eapolCookie = 0u;
    if (sendRequired) {
        eapolCookie = dpSendEthFrame(bar_va, eapolTxBuf, txLen, 6u);
        for (uint32_t retry = 0u; eapolCookie == 0u && retry < 25u; ++retry) {
            (void)dpReapTxComp(bar_va);
            eapolCookie = dpSendEthFrame(bar_va, eapolTxBuf, txLen, 6u);
            if (eapolCookie != 0u) break;
            IOSleep(1);
        }
        if (!tb376fc_wifi_eapol_tx_should_install_keys(sendRequired, eapolCookie)) {
            IOLog("[tb376fc-wifi] EAPOL TX FAIL ring full act=0x%x tx=%lu — aborting key install\n",
                  act, static_cast<unsigned long>(txLen));
            gWifiAssoc.fourway.state = prevState;
            gWifiAssoc.fourway.ptk_installed = prevPtkInstalled;
            gWifiAssoc.fourway.gtk_installed = prevGtkInstalled;
            gWifiAssoc.fourway.gtk_valid = prevGtkValid;
            gWifiAssoc.fourway.gtk_key_idx = prevGtkIdx;
            gWifiAssoc.fourway.gtk_len = prevGtkLen;
            wcnCopy(gWifiAssoc.fourway.gtk, prevGtk, sizeof(prevGtk));
            wcnCopy(gWifiAssoc.fourway.gtk_rsc, prevGtkRsc, sizeof(prevGtkRsc));
            wcnZero(prevGtk, sizeof(prevGtk));
            wcnZero(prevGtkRsc, sizeof(prevGtkRsc));
            wcnZero(eapolTxBuf, sizeof(eapolTxBuf));
            if (out_actions) {
                *out_actions |= (act & ~(TB376FC_EAPOL_ACT_COMPLETE |
                                         TB376FC_EAPOL_ACT_INSTALL_PTK |
                                         TB376FC_EAPOL_ACT_INSTALL_GTK));
            }
            return;
        }
        /* Wait specifically for THIS EAPOL M4 / Group M2 cookie completion BEFORE installing hardware keys! */
        if ((act & (TB376FC_EAPOL_ACT_INSTALL_PTK | TB376FC_EAPOL_ACT_INSTALL_GTK)) != 0u) {
            bool cookieDone = false;
            for (uint32_t ms = 0u; ms < 60u; ++ms) {
                (void)dpReapTxComp(bar_va);
                if (tb376fc_wifi_dp_tx_cookie_completed(
                        gDp.tx_in_flight, kWifiTxBufCount, eapolCookie)) {
                    cookieDone = true;
                    break;
                }
                IOSleep(1);
            }
            if (!cookieDone) {
                IOLog("[tb376fc-wifi] EAPOL TX ck=%u completion wait timeout (60ms)\n", eapolCookie);
            }
            IOSleep(15);
        }
    }
    wcnZero(prevGtk, sizeof(prevGtk));
    wcnZero(prevGtkRsc, sizeof(prevGtkRsc));
    if (out_actions) *out_actions |= act;

    static uint8_t wmiKeyBuf[256];
    if ((act & TB376FC_EAPOL_ACT_INSTALL_PTK) != 0u && gWifiAssoc.fourway.ptk_valid) {
        const size_t klen = tb376fc_wcn_wmi_vdev_install_key(
            gWmi.htc_wmi_ep, 0u, gWifiAssoc.bssid, 0u,
            TB376FC_WCN_KEY_FLAG_PAIRWISE, TB376FC_WCN_KEY_CIPHER_AES_CCM,
            gWifiAssoc.fourway.tk, 16u, nullptr, wmiKeyBuf, sizeof(wmiKeyBuf));
        if (klen > 0u && send_wmi(wmiKeyBuf, klen)) {
            drain_wmi(20u);
        }
        wcnZero(wmiKeyBuf, sizeof(wmiKeyBuf));
        IOLog("[tb376fc-wifi] WMI_VDEV_INSTALL_KEY PTK ix=0 CCMP-128 ptk installed\n");
    }
    if ((act & TB376FC_EAPOL_ACT_INSTALL_GTK) != 0u && gWifiAssoc.fourway.gtk_valid) {
        const uint32_t gtkCipher = (gWifiAssoc.fourway.gtk_len == 32u)
                                       ? TB376FC_WCN_KEY_CIPHER_TKIP
                                       : TB376FC_WCN_KEY_CIPHER_AES_CCM;
        const size_t klen = tb376fc_wcn_wmi_vdev_install_key(
            gWmi.htc_wmi_ep, 0u, gWifiAssoc.bssid, gWifiAssoc.fourway.gtk_key_idx,
            TB376FC_WCN_KEY_FLAG_GROUP, gtkCipher,
            gWifiAssoc.fourway.gtk, gWifiAssoc.fourway.gtk_len,
            gWifiAssoc.fourway.gtk_rsc, wmiKeyBuf, sizeof(wmiKeyBuf));
        if (klen > 0u && send_wmi(wmiKeyBuf, klen)) {
            drain_wmi(20u);
        }
        wcnZero(wmiKeyBuf, sizeof(wmiKeyBuf));
        IOLog("[tb376fc-wifi] WMI_VDEV_INSTALL_KEY GTK ix=%u len=%u cipher=%u\n",
              gWifiAssoc.fourway.gtk_key_idx, gWifiAssoc.fourway.gtk_len, gtkCipher);
    }
}

template <typename SendWmiFn, typename DrainWmiFn>
static void dpProcessOneRxBuf(
    uintptr_t bar_va,
    uint8_t *rxBuf,
    uint32_t desc_msdu_len,
    bool is_wbm_err,
    const Tb376fcWcnRxRingDesc *rd,
    uint8_t *ethNormBuf,
    size_t ethNormCap,
    SendWmiFn &&send_wmi,
    DrainWmiFn &&drain_wmi,
    uint32_t *out_eapol_actions) {
    wcnCacheCleanInv(rxBuf, TB376FC_WCN_RX_BUF_ADVERTISED_SIZE);
    Tb376fcWcnHalRxMeta meta;
    bool okMeta = tb376fc_wcn_parse_hal_rx_desc(rxBuf, TB376FC_WCN_RX_BUF_ADVERTISED_SIZE, &meta);
    if (!okMeta) {
        IODelay(5u);
        wcnCacheCleanInv(rxBuf, TB376FC_WCN_RX_BUF_ADVERTISED_SIZE);
        okMeta = tb376fc_wcn_parse_hal_rx_desc(rxBuf, TB376FC_WCN_RX_BUF_ADVERTISED_SIZE, &meta);
    }
    const bool isAuth = (__atomic_load_n(&gWifiAssoc.authorized, __ATOMIC_ACQUIRE) != 0u);
    const bool fourwayDone = (gWifiAssoc.fourway.state == TB376FC_4WAY_COMPLETE);
    size_t ethLen = 0u;
    if (okMeta && !meta.fcs_err && !meta.null_data) {
        ethLen = tb376fc_wcn_normalize_rx_to_eth2(
            rxBuf + meta.payload_offset, meta.msdu_length, meta.decap_format,
            ethNormBuf, ethNormCap);
    } else if (!okMeta && !isAuth && !fourwayDone && desc_msdu_len >= ETHER_HDR_LEN &&
               TB376FC_WCN_HAL_RX_DESC_BYTES + desc_msdu_len <= TB376FC_WCN_RX_BUF_ADVERTISED_SIZE) {
        /* Pre-auth 4-way fallback using REO desc.w4[16:3] msdu_length if HAL_RX_DESC msdu_done not set */
        ethLen = tb376fc_wcn_normalize_rx_to_eth2(
            rxBuf + TB376FC_WCN_HAL_RX_DESC_BYTES, desc_msdu_len, TB376FC_WCN_PKT_TYPE_ETHERNET,
            ethNormBuf, ethNormCap);
    }
    if (ethLen >= ETHER_HDR_LEN) {
        const uint16_t ethType = rdBe16(ethNormBuf + 12u);
        if (!tb376fc_wcn_rx_frame_allowed(
                okMeta, &meta, ethType, isAuth, gWifiAssoc.is_wpa2, fourwayDone)) {
            ethLen = 0u;
        } else {
            __atomic_fetch_add(&gDp.rx_frames, 1ull, __ATOMIC_RELAXED);
            if (gDpRxDiagBudget > 0u) {
                --gDpRxDiagBudget;
                IOLog("[tb376fc-wifi-dp] RX %s ck=%u dec=%u len=%lu etype=0x%04x err=(%u,%u)\n",
                      is_wbm_err ? "wbm3" : "reo1", rd->cookie, meta.decap_format,
                      static_cast<unsigned long>(ethLen), ethType, rd->err_src, rd->reo_err_code);
            }
            if (ethType == 0x888eu && (out_eapol_actions != nullptr || gWifiAssoc.connected)) {
                __atomic_fetch_add(&gDp.rx_eapol, 1ull, __ATOMIC_RELAXED);
                handleRxEapolFrame(bar_va, ethNormBuf, ethLen, send_wmi, drain_wmi, out_eapol_actions);
            } else if (isAuth) {
                deliverRxEthToEn1(ethNormBuf, ethLen);
            }
            return;
        }
    }
    __atomic_fetch_add(&gDp.rx_drops, 1ull, __ATOMIC_RELAXED);
    if (gDpRxDiagBudget > 0u) {
        --gDpRxDiagBudget;
        const uint8_t *pay = rxBuf + TB376FC_WCN_HAL_RX_DESC_BYTES;
        IOLog("[tb376fc-wifi-dp] DROP %s ok=%u ml=%u/%u dec=%u pad=%u fl=(%u,%u,%u) w14=0x%x w15=0x%x p=(0x%x,0x%x,0x%x,0x%x)\n",
              is_wbm_err ? "wbm3" : "reo1", okMeta ? 1u : 0u, meta.msdu_length, desc_msdu_len,
              meta.decap_format, meta.l3_header_padding,
              meta.fcs_err ? 1u : 0u, meta.decrypt_err ? 1u : 0u, meta.null_data ? 1u : 0u,
              rdLe32(rxBuf + 0x38u), rdLe32(rxBuf + 0x3cu),
              rdLe32(pay + 0u), rdLe32(pay + 4u), rdLe32(pay + 8u), rdLe32(pay + 12u));
    }
}

template <typename SendWmiFn, typename DrainWmiFn>
static uint32_t dpReapRxRing(
    uintptr_t bar_va,
    UmacSrng *ring,
    bool is_wbm_err,
    SendWmiFn &&send_wmi,
    DrainWmiFn &&drain_wmi,
    uint32_t *out_eapol_actions) {
    if (!gDp.initialized || !ring || !ring->ring_va) return 0u;
    const uint32_t ringDwords = ring->nentries * 8u;
    uint32_t reaped = 0u;
    static uint8_t ethNormBuf[1600];

    for (uint32_t budget = 0u; budget < 64u; ++budget) {
        const uint32_t curTpDwords = ring->tp_idx * 8u;
        const bool hasShadow = (ring->shadow_va != nullptr);
        wcnDsbSy();
        const uint32_t shHp = hasShadow ? *ring->shadow_va : curTpDwords;
        const uint32_t mmioHp = (!hasShadow && (!gWifiPsRt.armed || gWifiPsRt.ps.soc_awake != 0u))
                                    ? barRd32(bar_va, ring->reg1_chip + TB376FC_WIFI_SRNG_PTR_HP)
                                    : curTpDwords;
        const uint32_t hwHp = tb376fc_wifi_dp_dst_srng_select_hp(
            hasShadow ? 1 : 0, shHp, mmioHp, curTpDwords, ringDwords);
        if (hwHp == curTpDwords) break;
        /* Explicit ARM64 load barrier AFTER *shadow_va and BEFORE desc[0..31] */
        wcnDsbSy();

        uint8_t *desc = ring->ring_va + static_cast<size_t>(ring->tp_idx) * 32u;
        const uint32_t rawW0 = rdLe32(desc + 0x00u);
        const uint32_t rawW1 = rdLe32(desc + 0x04u);
        const uint32_t rawW2 = rdLe32(desc + 0x08u);
        const uint32_t rawW4 = rdLe32(desc + 0x10u);
        const uint32_t rawW7 = rdLe32(desc + 0x1cu);
        const uint32_t rxAct = tb376fc_wifi_dp_txc_decide(
            ((rawW0 | rawW1 | rawW2 | rawW7) != 0u) ? 1 : 0,
            &ring->poll_cnt, TB376FC_WIFI_DP_TXC_INVALID_RETRY_MAX);
        if (rxAct == static_cast<uint32_t>(TB376FC_WIFI_DP_TXC_RETRY_HOLD)) {
            break;
        }
        const uint32_t descMsduLen = (rawW4 >> 3) & 0x3fffu;
        Tb376fcWcnRxRingDesc rd;
        const bool unpacked = is_wbm_err
                                  ? tb376fc_wcn_unpack_wbm_rx_err_desc(desc, &rd)
                                  : tb376fc_wcn_unpack_reo_rx_desc(desc, &rd);
        wcnZero(desc, 32u);
        wcnDsbSy();
        ring->tp_idx = (ring->tp_idx + 1u) % ring->nentries;
        barWr32(bar_va, ring->reg1_chip + TB376FC_WIFI_SRNG_PTR_TP, ring->tp_idx * 8u);
        wcnDsbSy();
        ++reaped;
        if (rxAct == static_cast<uint32_t>(TB376FC_WIFI_DP_TXC_SKIP_INVALID)) {
            if (gDpRxDiagBudget > 0u) {
                --gDpRxDiagBudget;
                IOLog("[tb376fc-wifi-dp] RX-SKIP %s tp=%u hp=%u\n",
                      is_wbm_err ? "wbm3" : "reo1", curTpDwords, hwHp);
            }
            continue;
        }
        if (is_wbm_err) __atomic_fetch_add(&gDp.rx_wbm_pkts, 1ull, __ATOMIC_RELAXED);
        else __atomic_fetch_add(&gDp.rx_reo_pkts, 1ull, __ATOMIC_RELAXED);

        /* Handle REO (buf_type==1) AND WBM2SW3 (((rawW2>>6)&7)==1) MPDU link descriptors,
         * walking chained next_msdu_link_desc (dp_rx_msdus_drop @ 0x3efd14: ld+0x04..0x0b)
         * and up to 6 embedded MSDUs (hal_rx_link_desc_msdu0_ptr_7750 @ 0x4046a4: ld+0x20). */
        const bool isLinkDesc = (!is_wbm_err && rd.buf_type == 1u) ||
                                (is_wbm_err && (((rawW2 >> 6) & 0x7u) == 1u));
        if (isLinkDesc && gDp.link_descs_va &&
            rd.paddr >= gDp.link_descs_iova &&
            (rd.paddr - gDp.link_descs_iova) + TB376FC_WIFI_DP_LINK_DESC_BYTES <= gDp.link_descs_bytes &&
            ((rd.paddr - gDp.link_descs_iova) % TB376FC_WIFI_DP_LINK_DESC_BYTES) == 0ull) {
            uint64_t visited[TB376FC_WIFI_DP_LINK_CHAIN_MAX_DEPTH];
            uint32_t visitedCnt = 0u;
            uint64_t curLinkIova = rd.paddr;
            uint32_t walked = 0u;
            uint32_t firstM0W0 = 0u;
            uint32_t firstM0W1 = 0u;
            for (uint32_t hop = 0u; hop < TB376FC_WIFI_DP_LINK_CHAIN_MAX_DEPTH; ++hop) {
                if (curLinkIova < gDp.link_descs_iova ||
                    (curLinkIova - gDp.link_descs_iova) + TB376FC_WIFI_DP_LINK_DESC_BYTES > gDp.link_descs_bytes ||
                    ((curLinkIova - gDp.link_descs_iova) % TB376FC_WIFI_DP_LINK_DESC_BYTES) != 0ull) {
                    break;
                }
                visited[visitedCnt++] = curLinkIova;
                uint8_t *ld = gDp.link_descs_va + static_cast<size_t>(curLinkIova - gDp.link_descs_iova);
                wcnDsbSy();
                if (hop == 0u) {
                    firstM0W0 = rdLe32(ld + TB376FC_WIFI_DP_LINK_DESC_MSDU0_OFF);
                    firstM0W1 = rdLe32(ld + TB376FC_WIFI_DP_LINK_DESC_MSDU0_OFF + 4u);
                }
                const uint64_t nextLinkIova = tb376fc_wifi_dp_read_next_link_iova(
                    ld, gDp.link_descs_iova, gDp.link_descs_bytes);
                for (uint32_t m = 0u; m < 6u; ++m) {
                    const uint32_t mw0 = rdLe32(ld + TB376FC_WIFI_DP_LINK_DESC_MSDU0_OFF + m * 16u);
                    const uint32_t mw1 = rdLe32(ld + TB376FC_WIFI_DP_LINK_DESC_MSDU0_OFF + 4u + m * 16u);
                    const uint32_t mw2 = rdLe32(ld + TB376FC_WIFI_DP_LINK_DESC_MSDU0_OFF + 8u + m * 16u);
                    const uint64_t mpaddr = static_cast<uint64_t>(mw0) | (static_cast<uint64_t>(mw1 & 0xffu) << 32);
                    const uint32_t mck = (mw1 >> 12) & 0x000fffffu;
                    if (mpaddr == 0ull && mck == 0u) continue;
                    uint32_t repCk = 0u;
                    uint8_t *mbuf = dpResolveRxBuf(mpaddr, mck, &repCk);
                    if (mbuf && (!is_wbm_err || rd.valid_data)) {
                        Tb376fcWcnRxRingDesc mrd = rd;
                        mrd.paddr = mpaddr; mrd.cookie = mck; mrd.buf_type = 0u; mrd.valid_data = true;
                        dpProcessOneRxBuf(bar_va, mbuf, (mw2 >> 3) & 0x3fffu, is_wbm_err, &mrd,
                                          ethNormBuf, sizeof(ethNormBuf), send_wmi, drain_wmi, out_eapol_actions);
                        ++walked;
                    }
                    if (repCk != 0u) dpReplenishRxCookie(repCk);
                }
                /* Zero next_msdu_link_desc (ld+0x04, 8B) per stock dp_rx_msdus_drop @ 0x3efd20 before return */
                wcnZero(ld + TB376FC_WIFI_DP_LINK_DESC_NEXT_OFF, 8u);
                wcnDsbSy();
                dpRecycleLinkDesc(bar_va, curLinkIova);
                if (nextLinkIova == 0ull) break;
                bool seen = false;
                for (uint32_t v = 0u; v < visitedCnt; ++v) {
                    if (visited[v] == nextLinkIova) {
                        seen = true;
                        break;
                    }
                }
                if (seen) break;
                __atomic_fetch_add(&gDp.link_chained, 1u, __ATOMIC_RELAXED);
                curLinkIova = nextLinkIova;
            }
            if (walked == 0u && gDpRxDiagBudget > 0u) {
                --gDpRxDiagBudget;
                IOLog("[tb376fc-wifi-dp] LINK %s w0=0x%x w1=0x%x w2=0x%x w4=0x%x m0=(0x%x,0x%x)\n",
                      is_wbm_err ? "wbm3" : "reo", rawW0, rawW1, rawW2, rawW4, firstM0W0, firstM0W1);
            }
            continue;
        }

        uint32_t repCk = 0u;
        uint8_t *rxBuf = dpResolveRxBuf(rd.paddr, rd.cookie, &repCk);
        if (!unpacked || !rxBuf || !rd.valid_data) {
            if (gDpRxDiagBudget > 0u) {
                --gDpRxDiagBudget;
                IOLog("[tb376fc-wifi-dp] REAP %s w0=0x%x w1=0x%x w4=0x%x w7=0x%x ck=%u rbm=%u bt=%u pr=%u buf=%u\n",
                      is_wbm_err ? "wbm3" : "reo1", rawW0, rawW1, rawW4, rawW7,
                      rd.cookie, rd.rbm, rd.buf_type, rd.push_reason, rxBuf ? 1u : 0u);
            }
            if (repCk != 0u) dpReplenishRxCookie(repCk);
            continue;
        }

        dpProcessOneRxBuf(bar_va, rxBuf, descMsduLen, is_wbm_err, &rd,
                          ethNormBuf, sizeof(ethNormBuf), send_wmi, drain_wmi, out_eapol_actions);
        if (repCk != 0u) dpReplenishRxCookie(repCk);
    }
    return reaped;
}

static int runStageW2ScanOnBar(
    uintptr_t bar_va,
    uintptr_t tlmm_va,
    const Tb376fcIpc2MmioOps *smmu_ops,
    Tb376fcIpc2SmmuDomain *cb10_dom,
    void *smem_virt,
    size_t smem_bytes,
    WcnGlinkQrtrCtx *gq,
    Tb376fcWifiWlfwSession *wlfw_sess,
    uint8_t *ring_nc_va,
    uint64_t ring_nc_iova,
    size_t ring_nc_bytes,
    WcnDmaBuf *ce_dma,
    WcnDmaBuf *host_chunks_out,
    uint32_t *host_chunks_cnt_out) {
    /* Probe static BAR window 0x37 (+0x100000); fallback to dynamic 0x3278=0x40000037 (+0x80000) only if 0xffffffff */
    gBarUseDynWin37 = false;
    const uint32_t rawBar0 = barRawRd32(bar_va, 0x0u);
    const uint32_t rawRemap = barRawRd32(bar_va, TB376FC_WIFI_BAR_REMAP_REG);
    uint32_t winCe0M = barRawRd32(bar_va, TB376FC_WIFI_BAR_WIN_CE_OFF + 0x10u);
    uint32_t winCe2Sm = barRawRd32(bar_va, TB376FC_WIFI_BAR_WIN_CE_OFF + 0x5068u);
    if (winCe0M == 0xffffffffu && winCe2Sm == 0xffffffffu) {
        barRawWr32(bar_va, TB376FC_WIFI_BAR_REMAP_REG, 0x40000037u);
        wcnDsbSy();
        (void)barRawRd32(bar_va, TB376FC_WIFI_BAR_REMAP_REG);
        const uint32_t dynCe0M = barRawRd32(bar_va, TB376FC_WIFI_BAR_WIN_UMAC_OFF + 0x10u);
        const uint32_t dynCe2Sm = barRawRd32(bar_va, TB376FC_WIFI_BAR_WIN_UMAC_OFF + 0x5068u);
        if (dynCe0M != 0xffffffffu || dynCe2Sm != 0xffffffffu) {
            gBarUseDynWin37 = true;
            winCe0M = dynCe0M;
            winCe2Sm = dynCe2Sm;
        }
    }
    IOLog("[tb376fc-wifi] CE/HTC BAR probe bar0=0x%x remap=0x%x ce0m=0x%x ce2sm=0x%x dyn=%u\n",
          rawBar0, rawRemap, winCe0M, winCe2Sm, gBarUseDynWin37 ? 1u : 0u);
    IOSleep(25);

    /* Sub-allocate SRNG descriptor rings & shadow ptrs in NC ring_nc_va (dma_alloc_coherent),
     * and packet payload buffers in WB ce_dma (CE0 16x2K, CE1 32x2K, CE2 128x3584, CE3 32x3584, CE4 256x256, CE7 32x2K). */
    size_t ringCur = 0u;
    auto subAllocRing = [&](size_t sz, uint8_t **out_v, uint64_t *out_iova) {
        ringCur = (ringCur + 255u) & ~static_cast<size_t>(255u);
        *out_v = ring_nc_va + ringCur;
        *out_iova = ring_nc_iova + ringCur;
        ringCur += sz;
    };
    uint8_t *baseVa = ce_dma->va;
    const uint64_t baseIova = ce_dma->iova;
    size_t bufCur = 0u;
    auto subAllocBuf = [&](size_t sz, uint8_t **out_v, uint64_t *out_iova) {
        bufCur = (bufCur + 255u) & ~static_cast<size_t>(255u);
        *out_v = baseVa + bufCur;
        *out_iova = baseIova + bufCur;
        bufCur += sz;
    };

    wcnZero(ring_nc_va, ring_nc_bytes);
    wcnDsbSy();
    wcnZero(ce_dma->va, ce_dma->bytes);
    wcnCacheCleanInv(ce_dma->va, ce_dma->bytes);

    uint8_t *shadowVa = nullptr;
    uint64_t shadowIova = 0ull;
    subAllocRing(4096u, &shadowVa, &shadowIova);

    WcnCeTxPipe ce0, ce3, ce4;
    WcnCeRxPipe ce1, ce2, ce7;
    wcnZero(&ce0, sizeof(ce0)); wcnZero(&ce3, sizeof(ce3)); wcnZero(&ce4, sizeof(ce4));
    wcnZero(&ce1, sizeof(ce1)); wcnZero(&ce2, sizeof(ce2)); wcnZero(&ce7, sizeof(ce7));

    auto setupTx = [&](WcnCeTxPipe *p, uint32_t id, uint32_t nent, uint32_t stride, uint32_t shOff) {
        p->ce_id = id; p->nentries = nent; p->buf_stride = stride;
        subAllocRing(static_cast<size_t>(nent) * 16u, &p->ring_va, &p->ring_iova);
        subAllocBuf(static_cast<size_t>(nent) * stride, &p->buf_pool_va, &p->buf_pool_iova);
        p->shadow_tp_iova = shadowIova + shOff;
        p->shadow_tp_va = reinterpret_cast<volatile uint32_t *>(shadowVa + shOff);
        hwInitCeSrc(bar_va, p);
    };
    auto setupRx = [&](WcnCeRxPipe *p, uint32_t id, uint32_t nent, uint32_t stride, uint32_t shOff) {
        p->ce_id = id; p->nentries = nent; p->buf_stride = stride;
        subAllocRing(static_cast<size_t>(nent) * 8u, &p->dst_ring_va, &p->dst_ring_iova);
        subAllocRing(static_cast<size_t>(nent) * 16u, &p->status_ring_va, &p->status_ring_iova);
        subAllocBuf(static_cast<size_t>(nent) * stride, &p->buf_pool_va, &p->buf_pool_iova);
        p->shadow_dst_tp_iova = shadowIova + shOff;
        p->shadow_dst_tp_va = reinterpret_cast<volatile uint32_t *>(shadowVa + shOff);
        p->shadow_stat_hp_iova = shadowIova + shOff + 16u;
        p->shadow_stat_hp_va = reinterpret_cast<volatile uint32_t *>(shadowVa + shOff + 16u);
        hwInitCeRx(bar_va, p);
    };

    setupTx(&ce0, 0u, 32u,  2048u, 0x000u);
    setupRx(&ce1, 1u, 32u,  2048u, 0x040u);
    setupRx(&ce2, 2u, 128u, 3584u, 0x080u);
    setupTx(&ce3, 3u, 32u,  3584u, 0x0c0u);
    setupTx(&ce4, 4u, 256u,  256u, 0x100u);
    setupRx(&ce7, 7u, 32u,  2048u, 0x140u);

    static uint8_t rxPkt[4096];
    static uint8_t txPkt[2048];
    uint32_t rxLogged = 0u;
    uint32_t credLogged = 0u;
    uint32_t mgmtLogged = 0u;
    uint32_t chanInfoLogged = 0u;
    bool httVerSeen = false;
    uint32_t wmiTxCredits = 0u;
    uint32_t wmiCredMax = 2u;
    bool assocVerbose = false;
    uint32_t assocRxDiagBudget = 0u;
    uint32_t stallCe2DiagBudget = 0u;
    auto logFirstRx = [&](uint32_t ceId, const uint8_t *buf, size_t len) {
        const uint32_t w2 = (len >= 12u) ? rdLe32(buf + 8u) : 0u;
        const bool isCredOnly = (len == 16u && buf[0] == TB376FC_WIFI_HTC_EP_CTRL && (buf[1] & 0x02u) != 0u);
        const bool isMgmt = (len >= 12u && buf[0] != TB376FC_WIFI_HTC_EP_CTRL &&
                             (w2 & 0x00ffffffu) == TB376FC_WIFI_WMI_MGMT_RX_EVENTID);
        const bool isChanInfo = (ceId == 2u && len >= 40u && buf[0] == gWmi.htc_wmi_ep &&
                                 (w2 & 0x00ffffffu) == 0x00004002u);
        if (ceId == 2u && stallCe2DiagBudget > 0u && !isCredOnly && !isMgmt) {
            --stallCe2DiagBudget;
            const uint32_t w0 = (len >= 4u) ? rdLe32(buf + 0u) : 0u;
            const uint32_t w3 = (len >= 16u) ? rdLe32(buf + 12u) : 0u;
            const uint32_t w4 = (len >= 20u) ? rdLe32(buf + 16u) : 0u;
            const uint32_t w5 = (len >= 24u) ? rdLe32(buf + 20u) : 0u;
            IOLog("[tb376fc-wifi-dp] stall-ce2 rem=%u len=%lu ev=0x%x w0=0x%x w3=0x%x w4=0x%x w5=0x%x\n",
                  stallCe2DiagBudget, static_cast<unsigned long>(len),
                  w2 & 0x00ffffffu, w0, w3, w4, w5);
        }
        if (isChanInfo && chanInfoLogged < 3u) {
            ++chanInfoLogged;
            const uint32_t ciFreq = rdLe32(buf + 20u);
            const uint32_t ciFlags = rdLe32(buf + 24u);
            const int32_t ciNf = static_cast<int32_t>(rdLe32(buf + 28u));
            const uint32_t ciRxClr = rdLe32(buf + 32u);
            const uint32_t ciCycle = rdLe32(buf + 36u);
            IOLog("[tb376fc-wifi] CHAN_INFO#%u freq=%u fl=0x%x nf=%d rx_clr=%u cyc=%u\n",
                  chanInfoLogged, ciFreq, ciFlags, ciNf, ciRxClr, ciCycle);
        }
        bool doLog = false;
        if (assocVerbose && assocRxDiagBudget > 0u && !isCredOnly && !isMgmt) {
            --assocRxDiagBudget;
            doLog = true;
        } else if (isCredOnly) {
            if (credLogged < 4u) { ++credLogged; doLog = true; }
        } else if (isMgmt) {
            if (mgmtLogged < 8u) { ++mgmtLogged; doLog = true; }
        } else if (rxLogged < 40u) {
            doLog = true;
        }
        if (doLog) {
            ++rxLogged;
            const uint32_t w0 = (len >= 4u) ? rdLe32(buf + 0u) : 0u;
            const uint32_t w1 = (len >= 8u) ? rdLe32(buf + 4u) : 0u;
            const uint32_t w3 = (len >= 16u) ? rdLe32(buf + 12u) : 0u;
            const uint32_t w4 = (len >= 20u) ? rdLe32(buf + 16u) : 0u;
            IOLog("[tb376fc-wifi] CE%u RX#%u len=%lu w0=0x%x w1=0x%x w2=0x%x w3=0x%x w4=0x%x\n",
                  ceId, rxLogged, static_cast<unsigned long>(len), w0, w1, w2, w3, w4);
        }
    };
    uint8_t htcTxSeq[16];
    wcnZero(htcTxSeq, sizeof(htcTxSeq));
    auto htcSendFrame = [&](WcnCeTxPipe *pipe, uint8_t *pkt, size_t len) -> bool {
        if (len >= 8u) {
            const uint8_t ep = pkt[0];
            if (ep < sizeof(htcTxSeq)) {
                /* Exact qca_cld3_wcn7750.ko htc_send_pkt @ 0x6ff6c..0x6ff88: w1 = seq_no << 8 (byte 5) */
                pkt[5] = htcTxSeq[ep]++;
            }
        }
        return ceSendFrame(bar_va, pipe, pkt, len);
    };
    auto dumpCeState = [&](const char *tag) {
        const uint32_t ce1Hp = barRd32(bar_va, TB376FC_WIFI_CE0_DST_STATUS_HP_OFF + 1u * TB376FC_WIFI_CE_REG_STRIDE);
        const uint32_t ce2Hp = barRd32(bar_va, TB376FC_WIFI_CE0_DST_STATUS_HP_OFF + 2u * TB376FC_WIFI_CE_REG_STRIDE);
        const uint32_t ce2Tp = barRd32(bar_va, TB376FC_WIFI_CE0_DST_STATUS_HP_OFF + 2u * TB376FC_WIFI_CE_REG_STRIDE + TB376FC_WIFI_SRNG_PTR_TP);
        const uint32_t ce7Hp = barRd32(bar_va, TB376FC_WIFI_CE0_DST_STATUS_HP_OFF + 7u * TB376FC_WIFI_CE_REG_STRIDE);
        const uint32_t ce2DHp = barRd32(bar_va, TB376FC_WIFI_CE0_DST_HP_OFF + 2u * TB376FC_WIFI_CE_REG_STRIDE);
        const uint32_t ce2DTp = barRd32(bar_va, TB376FC_WIFI_CE0_DST_HP_OFF + 2u * TB376FC_WIFI_CE_REG_STRIDE + TB376FC_WIFI_SRNG_PTR_TP);
        const uint32_t ce0Tp = barRd32(bar_va, TB376FC_WIFI_CE0_SRC_HP_OFF + 0u * TB376FC_WIFI_CE_REG_STRIDE + TB376FC_WIFI_SRNG_PTR_TP);
        const uint32_t ce3Tp = barRd32(bar_va, TB376FC_WIFI_CE0_SRC_HP_OFF + 3u * TB376FC_WIFI_CE_REG_STRIDE + TB376FC_WIFI_SRNG_PTR_TP);
        const uint32_t ce2ShHp = *ce2.shadow_stat_hp_va;
        IOLog("[tb376fc-wifi] %s ce2=(hp=0x%x,sh=0x%x,tp=0x%x,dhp=0x%x,dtp=0x%x,zr=%u,dr=%u,ga=%u)\n",
              tag, ce2Hp, ce2ShHp, ce2Tp, ce2DHp, ce2DTp,
              ce2.zero_len_retries, ce2.rx_drops, ce2.rx_gathers);
        IOLog("[tb376fc-wifi] %s ce1=0x%x ce7=0x%x tx_tp=(%u,%u) wmi=(av=%u,sr=%u,ex=%u,ex2=%u)\n",
              tag, ce1Hp, ce7Hp, ce0Tp, ce3Tp,
              gWmi.wmi_service_avail ? 1u : 0u, gWmi.wmi_service_ready ? 1u : 0u,
              gWmi.wmi_service_ext_ready ? 1u : 0u, gWmi.wmi_service_ext2_ready ? 1u : 0u);
        /* Decisive X-ray: SMP2P in=617 (SLAVE_FATAL?), SMEM 626 crash string, next CE2 sdesc/buf, CE2 MISC */
        uint32_t sKern = 0u, sWlan = 0u, sWake = 0u;
        char crStr[96]; wcnZero(crStr, sizeof(crStr));
        if (smem_virt && smem_bytes > 0u) {
            Tb376fcIpc2SmemSlice sIn, sCr;
            wcnZero(&sIn, sizeof(sIn)); wcnZero(&sCr, sizeof(sCr));
            if (tb376fc_ipc2_smem_get_item(smem_virt, smem_bytes, TB376FC_IPC2_SMEM_HOST_WPSS,
                                           TB376FC_WIFI_SMP2P_WPSS_IN_ITEM, &sIn) == TB376FC_IPC2_OK) {
                (void)smp2pReadEntry(sIn.virt, sIn.size, "slave-kernel", &sKern);
                (void)smp2pReadEntry(sIn.virt, sIn.size, "wlan", &sWlan);
                (void)smp2pReadEntry(sIn.virt, sIn.size, "wlan_soc_wake", &sWake);
            }
            if (tb376fc_ipc2_smem_get_item(smem_virt, smem_bytes, TB376FC_IPC2_SMEM_HOST_WPSS, 626u, &sCr) == TB376FC_IPC2_OK ||
                tb376fc_ipc2_smem_get_item(smem_virt, smem_bytes, 0xfffeu, 626u, &sCr) == TB376FC_IPC2_OK) {
                const size_t clen = (sCr.size < sizeof(crStr) - 1u) ? sCr.size : (sizeof(crStr) - 1u);
                wcnCopy(crStr, sCr.virt, clen);
            }
        }
        const uint32_t slot = ce2.status_tp_idx;
        const uint32_t dbgBufIdx = (ce2.dst_tp_idx < 128u) ? static_cast<uint32_t>(ce2.posted_buf_idx[ce2.dst_tp_idx]) : slot;
        const uint8_t *sd = ce2.status_ring_va + static_cast<size_t>(slot) * 16u;
        uint8_t *rb = ce2.buf_pool_va + static_cast<size_t>(dbgBufIdx) * ce2.buf_stride;
        wcnCacheCleanInv(rb, 64u);
        const uint32_t dMisc = barRd32(bar_va, TB376FC_WIFI_CE0_DST_BASE_OFF + 2u * TB376FC_WIFI_CE_REG_STRIDE + TB376FC_WIFI_SRNG_REG_MISC);
        const uint32_t sMisc = barRd32(bar_va, TB376FC_WIFI_CE0_DST_STATUS_BASE_OFF + 2u * TB376FC_WIFI_CE_REG_STRIDE + TB376FC_WIFI_SRNG_REG_MISC);
        IOLog("[tb376fc-wifi] xray smp2p=(sk=0x%x,wl=0x%x,wk=0x%x) ce2_misc=(0x%x,0x%x) smem626=\"%s\"\n",
              sKern, sWlan, sWake, dMisc, sMisc, crStr);
        IOLog("[tb376fc-wifi] xray sd[%u]=(0x%x,0x%x,0x%x,0x%x) rb=(0x%x,0x%x,0x%x,0x%x)\n",
              slot,
              rdLe32(sd + 0u), rdLe32(sd + 4u), rdLe32(sd + 8u), rdLe32(sd + 12u),
              rdLe32(rb + 0u), rdLe32(rb + 4u), rdLe32(rb + 8u), rdLe32(rb + 12u));
    };
    auto readMhiStateRo = [&]() -> uint32_t {
        if (!wlfw_sess) return 0u;
        const uint64_t mpa = wlfw_sess->dev_info.mhi_state_pa;
        if (mpa < TB376FC_WIFI_WLAN_MSA_PA ||
            mpa + 4ull > TB376FC_WIFI_WLAN_MSA_PA + TB376FC_WIFI_WLAN_MSA_SIZE) {
            return 0u;
        }
        const uint64_t pagePa = mpa & ~UINT64_C(0xfff);
        const uint64_t pageOff = mpa & UINT64_C(0xfff);
        WcnMmioWin mw;
        wcnZero(&mw, sizeof(mw));
        if (!mapMmio(pagePa, 0x1000ull, kIOMapInhibitCache, &mw)) return 0u;
        const uint32_t v = *reinterpret_cast<volatile uint32_t *>(mw.va + static_cast<uintptr_t>(pageOff));
        unmapMmio(&mw);
        return v;
    };
    auto logTlmmAndSmp2pXray = [&](const char *pfx) {
        uint32_t g0c = 0u, g0i = 0u, g32c = 0u, g32i = 0u, g35c = 0u, g35i = 0u, g80c = 0u, g80i = 0u, g132c = 0u, g132i = 0u;
        if (tlmm_va) {
            g0c   = *reinterpret_cast<volatile uint32_t *>(tlmm_va + 0u * 0x1000u + 0x00u);
            g0i   = *reinterpret_cast<volatile uint32_t *>(tlmm_va + 0u * 0x1000u + 0x04u);
            g32c  = *reinterpret_cast<volatile uint32_t *>(tlmm_va + 32u * 0x1000u + 0x00u);
            g32i  = *reinterpret_cast<volatile uint32_t *>(tlmm_va + 32u * 0x1000u + 0x04u);
            g35c  = *reinterpret_cast<volatile uint32_t *>(tlmm_va + 35u * 0x1000u + 0x00u);
            g35i  = *reinterpret_cast<volatile uint32_t *>(tlmm_va + 35u * 0x1000u + 0x04u);
            g80c  = *reinterpret_cast<volatile uint32_t *>(tlmm_va + 80u * 0x1000u + 0x00u);
            g80i  = *reinterpret_cast<volatile uint32_t *>(tlmm_va + 80u * 0x1000u + 0x04u);
            g132c = *reinterpret_cast<volatile uint32_t *>(tlmm_va + 132u * 0x1000u + 0x00u);
            g132i = *reinterpret_cast<volatile uint32_t *>(tlmm_va + 132u * 0x1000u + 0x04u);
        }
        uint32_t sWk = 0u, sPs = 0u;
        if (smem_virt && smem_bytes > 0u) {
            Tb376fcIpc2SmemSlice sOut;
            wcnZero(&sOut, sizeof(sOut));
            if (tb376fc_ipc2_smem_get_item(smem_virt, smem_bytes, TB376FC_IPC2_SMEM_HOST_WPSS,
                                           TB376FC_WIFI_SMP2P_WPSS_OUT_ITEM, &sOut) == TB376FC_IPC2_OK) {
                (void)smp2pReadEntry(sOut.virt, sOut.size, "wlan_soc_wake", &sWk);
                (void)smp2pReadEntry(sOut.virt, sOut.size, "wlan_ep_power_save", &sPs);
            }
        }
        const uint32_t mhiSt = readMhiStateRo();
        IOLog("[tb376fc-wifi] %s up=%llums g0=(0x%x,0x%x) g32=(0x%x,0x%x) g35=(0x%x,0x%x) g80=(0x%x,0x%x) g132=(0x%x,0x%x)\n",
              pfx, static_cast<unsigned long long>(wifiNowMs()),
              g0c, g0i, g32c, g32i, g35c, g35i, g80c, g80i, g132c, g132i);
        IOLog("[tb376fc-wifi] %s-ipc wk=0x%x ps=0x%x gl=(%u,%u,0x%x) mhi=0x%x\n",
              pfx, sWk, sPs,
              gq ? gq->xprt.rx_packets : 0u,
              gq ? gq->qmi_ind_cnt : 0u,
              gq ? static_cast<unsigned>(gq->last_qmi_ind_msg) : 0u,
              mhiSt);
    };
    bool wpssFatalSeen = false;
    bool idlePsDisabled = false;
    uint64_t lastProbeLaunchMs = 0ull;
    uint64_t lastFatalAssocLogMs = 0ull;
    Tb376fcWifiBmissState bmissSt;
    tb376fc_wifi_ps_bmiss_init(&bmissSt);
    const uint64_t stageW2T0Ms = wifiNowMs();
    if (!gWifiDiagRing) {
        void *rmem = IOMalloc(sizeof(Tb376fcWifiDiagRing));
        if (rmem) {
            Tb376fcWifiDiagRing *r = static_cast<Tb376fcWifiDiagRing *>(rmem);
            tb376fc_wifi_diag_ring_init(r);
            __atomic_store_n(&gWifiDiagRing, r, __ATOMIC_RELEASE);
        }
    } else {
        lockStateSpin();
        tb376fc_wifi_diag_ring_init(gWifiDiagRing);
        unlockStateSpin();
    }
    auto readSlaveKernelRo = [&]() -> uint32_t {
        if (!smem_virt || smem_bytes == 0u) return 0u;
        Tb376fcIpc2SmemSlice sIn;
        wcnZero(&sIn, sizeof(sIn));
        uint32_t sKern = 0u;
        if (tb376fc_ipc2_smem_get_item(smem_virt, smem_bytes, TB376FC_IPC2_SMEM_HOST_WPSS,
                                       TB376FC_WIFI_SMP2P_WPSS_IN_ITEM, &sIn) == TB376FC_IPC2_OK) {
            (void)smp2pReadEntry(sIn.virt, sIn.size, "slave-kernel", &sKern);
        }
        return sKern;
    };
    auto readSmem626Sanitized = [&](char *dst, size_t cap) {
        if (!dst || cap == 0u) return;
        dst[0] = '\0';
        if (!smem_virt || smem_bytes == 0u) return;
        char raw[96];
        wcnZero(raw, sizeof(raw));
        Tb376fcIpc2SmemSlice sCr;
        wcnZero(&sCr, sizeof(sCr));
        if (tb376fc_ipc2_smem_get_item(smem_virt, smem_bytes, TB376FC_IPC2_SMEM_HOST_WPSS, 626u, &sCr) == TB376FC_IPC2_OK ||
            tb376fc_ipc2_smem_get_item(smem_virt, smem_bytes, 0xfffeu, 626u, &sCr) == TB376FC_IPC2_OK) {
            const size_t clen = (sCr.size < sizeof(raw) - 1u) ? sCr.size : (sizeof(raw) - 1u);
            wcnCopy(raw, sCr.virt, clen);
            (void)tb376fc_wifi_diag_sanitize_str(raw, dst, cap);
        }
    };
    auto buildDiagRec = [&](uint8_t evt, uint8_t prevSt, uint8_t newSt, uint32_t skBits,
                            uint32_t aux0, uint32_t aux1, Tb376fcWifiDiagRec *outRec) {
        wcnZero(outRec, sizeof(*outRec));
        outRec->now_ms = wifiNowMs();
        outRec->evt = evt;
        outRec->prev_st = prevSt;
        outRec->new_st = newSt;
        uint8_t fl = 0u;
        if (gWifiAssoc.connected) fl |= TB376FC_WIFI_DIAG_FLAG_CONN;
        if (__atomic_load_n(&gWifiAssoc.authorized, __ATOMIC_ACQUIRE) != 0u) fl |= TB376FC_WIFI_DIAG_FLAG_AUTH;
        if (gWifiPsRt.ps.soc_awake != 0u) fl |= TB376FC_WIFI_DIAG_FLAG_SOC_AWAKE;
        if (gWifiPsRt.ps.wmi_ps_active != 0u) fl |= TB376FC_WIFI_DIAG_FLAG_WMI_PS;
        if (gWifiPsRt.ps.qmi_ps_active != 0u) fl |= TB376FC_WIFI_DIAG_FLAG_QMI_PS;
        if (gDp.initialized) fl |= TB376FC_WIFI_DIAG_FLAG_DP_INIT;
        if (wpssFatalSeen) fl |= TB376FC_WIFI_DIAG_FLAG_FATAL;
        outRec->flags = fl;
        outRec->sk_bits = skBits;
        outRec->tx_sub = static_cast<uint32_t>(__atomic_load_n(&gDp.tx_submitted, __ATOMIC_RELAXED));
        outRec->tx_comp = static_cast<uint32_t>(__atomic_load_n(&gDp.tx_completed, __ATOMIC_RELAXED));
        outRec->rx_frames = static_cast<uint32_t>(__atomic_load_n(&gDp.rx_frames, __ATOMIC_RELAXED));
        outRec->aux0 = aux0;
        outRec->aux1 = aux1;
        outRec->ce2_sh = ce2.shadow_stat_hp_va ? *ce2.shadow_stat_hp_va : 0u;
    };
    auto recordWifiDiag = [&](uint8_t evt, uint8_t prevSt, uint8_t newSt, uint32_t aux0, uint32_t aux1) {
        Tb376fcWifiDiagRing *r = __atomic_load_n(&gWifiDiagRing, __ATOMIC_ACQUIRE);
        if (!r) return;
        Tb376fcWifiDiagRec rec;
        buildDiagRec(evt, prevSt, newSt, readSlaveKernelRo(), aux0, aux1, &rec);
        lockStateSpin();
        (void)tb376fc_wifi_diag_ring_push(r, &rec);
        unlockStateSpin();
    };
    auto dumpWifiDiagRingTail = [&](const char *reason, uint32_t maxLines) {
        Tb376fcWifiDiagRing *r = __atomic_load_n(&gWifiDiagRing, __ATOMIC_ACQUIRE);
        if (!r) return;
        uint32_t vCnt = 0u, bCnt = 0u;
        const bool crcOk = tb376fc_wifi_diag_ring_verify(r, &vCnt, &bCnt);
        Tb376fcWifiDiagRec tail[8];
        const uint32_t cap = (maxLines <= 8u) ? maxLines : 8u;
        const uint32_t got = tb376fc_wifi_diag_ring_copy_tail(r, tail, cap);
        IOLog("[tb376fc-wifi-ring] %s n=%u wr=%u crc=%u/%u fat=%u sk=0x%x sm=\"%s\"\n",
              reason ? reason : "?", got, r->total_written,
              crcOk ? vCnt : 0u, bCnt, r->fatal_seen, r->fatal_sk, r->fatal_smem626);
        for (uint32_t i = 0u; i < got; ++i) {
            IOLog("[tb376fc-wifi-ring] #%u t=%llums ev=%u st=%u->%u fl=0x%x sk=0x%x tx=%u/%u rx=%u a=(0x%x,0x%x) ce2=%x\n",
                  tail[i].seq, static_cast<unsigned long long>(tail[i].now_ms),
                  static_cast<unsigned>(tail[i].evt),
                  static_cast<unsigned>(tail[i].prev_st),
                  static_cast<unsigned>(tail[i].new_st),
                  static_cast<unsigned>(tail[i].flags),
                  tail[i].sk_bits, tail[i].tx_sub, tail[i].tx_comp, tail[i].rx_frames,
                  tail[i].aux0, tail[i].aux1, tail[i].ce2_sh);
        }
    };
    logTlmmAndSmp2pXray("W2-xray");
    auto checkWpssFatal = [&](const char *tag) -> bool {
        if (wpssFatalSeen) return true;
        if (!smem_virt || smem_bytes == 0u) return false;
        const uint32_t sKern = readSlaveKernelRo();
        if ((sKern & (1u << TB376FC_WIFI_SMP2P_SLAVE_FATAL_BIT)) != 0u) {
            wpssFatalSeen = true;
            __atomic_store_n(&gWifiPsRt.ps.wpss_fatal, 1u, __ATOMIC_RELEASE);
            lockStateSpin();
            gScanTbl.count = 0u;
            gFormattedScanLen = 0u;
            __atomic_store_n(&tb376fc_wifi_scan_ap_count, 0u, __ATOMIC_RELEASE);
            unlockStateSpin();
            tb376fc_wifi_4way_zero(&gWifiAssoc.fourway);
            clearA11ScanStateOnFatal();
            char crStr[TB376FC_WIFI_DIAG_SMEM_CAP];
            readSmem626Sanitized(crStr, sizeof(crStr));
            const uint32_t ce2Sh = ce2.shadow_stat_hp_va ? *ce2.shadow_stat_hp_va : 0u;
            if (Tb376fcWifiDiagRing *r = __atomic_load_n(&gWifiDiagRing, __ATOMIC_ACQUIRE)) {
                Tb376fcWifiDiagRec frec;
                buildDiagRec(TB376FC_WIFI_DIAG_EVT_WPSS_FATAL,
                             static_cast<uint8_t>(gWifiPsRt.ps.fsm_state),
                             static_cast<uint8_t>(gWifiPsRt.ps.fsm_state),
                             sKern, gScanTbl.scan_events_seen, gScanTbl.count, &frec);
                lockStateSpin();
                (void)tb376fc_wifi_diag_ring_record_fatal(r, &frec, crStr);
                unlockStateSpin();
            }
            IOLog("[tb376fc-wifi] WPSS FATAL @%s dt=%llums sk=0x%x sh=0x%x ev=%u aps=%u smem626=\"%s\"\n",
                  tag, static_cast<unsigned long long>(wifiNowMs() - stageW2T0Ms),
                  sKern, ce2Sh, gScanTbl.scan_events_seen, gScanTbl.count, crStr);
            /* Pure APPS SMMU + host shadow RAM telemetry (100% safe after WPSS BAR dies) */
            uint32_t fSgfsr = 0u, fCbFsr = 0u;
            uint64_t fCbFar = 0ull;
            if (smmu_ops && cb10_dom) {
                (void)tb376fc_ipc2_smmu_check_faults_ro(
                    smmu_ops, cb10_dom->bank, cb10_dom->global_pages_cached,
                    cb10_dom->hw_page_size_cached, &fSgfsr, &fCbFsr, &fCbFar);
            }
            const uint32_t shR1 = gDp.reo2sw1.shadow_va ? *gDp.reo2sw1.shadow_va : 0u;
            const uint32_t shW3 = gDp.wbm2sw3.shadow_va ? *gDp.wbm2sw3.shadow_va : 0u;
            const uint32_t shW0 = gDp.wbm2sw0.shadow_va ? *gDp.wbm2sw0.shadow_va : 0u;
            const uint32_t shIl = gDp.wbm_idle_link.shadow_va ? *gDp.wbm_idle_link.shadow_va : 0u;
            const volatile uint32_t *htp = gDp.htt_tp_va;
            const volatile uint32_t *hhp = gDp.htt_hp_va;
            IOLog("[tb376fc-wifi] FATAL xray sgfsr=0x%x cb10=(0x%x,0x%llx) sh=(0x%x,0x%x,0x%x,0x%x) htt=(0x%x,0x%x,0x%x,0x%x,0x%x,0x%x)\n",
                  fSgfsr, fCbFsr, static_cast<unsigned long long>(fCbFar),
                  shR1, shW3, shW0, shIl,
                  htp ? htp[0] : 0u, htp ? htp[1] : 0u, htp ? htp[2] : 0u,
                  hhp ? hhp[3] : 0u, htp ? htp[4] : 0u, htp ? htp[5] : 0u);
            logTlmmAndSmp2pXray("FATAL-xray2");
            dumpWifiDiagRingTail("FATAL", 6u);
            /* Honest UI on WPSS fatal: clear connected/authorized and post KEV_DL_LINK_OFF (0 WMI/BAR) */
            if (gWifiAssoc.connected || __atomic_load_n(&gWifiAssoc.authorized, __ATOMIC_ACQUIRE) != 0u) {
                uint8_t prevBssid[6];
                wcnCopy(prevBssid, gWifiAssoc.bssid, 6u);
                __atomic_store_n(&gWifiAssoc.authorized, 0u, __ATOMIC_RELEASE);
                gWifiAssoc.connected = false;
                gWifiAssoc.deauth_rx_seen = false;
                gWifiAssoc.bmiss_disconnect_seen = false;
                gWifiAssoc.deauth_rx_reason = 0u;
                tb376fc_wifi_ps_bmiss_init(&bmissSt);
                gWifiAssoc.dhcp_ip_logged = false;
                gWifiAssoc.vdev_started = false;
                gWifiAssoc.peer_created = false;
                gWifiAssoc.bss_ast_idx = 0u;
                gWifiAssoc.bss_ast_hash = 0u;
                lastProbeLaunchMs = 0ull;
                tb376fc_wifi_reset_probe_state();
                en1TxQueueFlush();
                tb376fc_wifi_ps_on_disconnect(&gWifiPsRt.ps);
                gAssoc.state = TB376FC_WIFI_ASSOC_IDLE;
                markDisconnectedToA11(true, 1u, prevBssid);
                if (getWifiSettingsEnabled() != 0u) {
                    tb376fc_wifi_iokit_update_state(isA11PowerOn(), 0u);
                    uint8_t linkDown[TB376FC_A11_LINK_CHANGED_BYTES];
                    tb376fc_wifi_a11_encode_link_changed(1u, -90, -95, 1u, linkDown);
                    postWifiKevEvent(TB376FC_A11_M_LINK_CHANGED, linkDown, sizeof(linkDown));
                    postWifiKevEvent(TB376FC_A11_M_SSID_CHANGED, nullptr, 0u);
                    postWifiKevEvent(TB376FC_A11_M_BSSID_CHANGED, nullptr, 0u);
                }
                if (ifnet_t en1 = getWifiEn1Ifp()) {
                    (void)dlil_post_msg(en1, KEV_DL_SUBCLASS, KEV_DL_LINK_OFF, nullptr, 0u, FALSE);
                }
                IOLog("[tb376fc-wifi] WPSS FATAL link-down posted (en1 KEV_DL_LINK_OFF)\n");
            }
            return true;
        }
        return false;
    };
    auto applyHtcCredits = [&](const uint8_t *pkt, size_t len) {
        if (!gWmi.htc_wmi_connected) return;
        const uint32_t c = tb376fc_wcn_htc_parse_credit_trailer(pkt, len, gWmi.htc_wmi_ep);
        if (c > 0u) {
            wmiTxCredits += c;
            if (wmiTxCredits > wmiCredMax) wmiTxCredits = wmiCredMax;
        }
    };
    auto pollCtrlAndWmi = [&](uint16_t exp_svc) {
        if (gq && wlfw_sess) {
            (void)pumpGlinkQrtrOnce(gq, wlfw_sess, nullptr);
        }
        size_t rlen = 0u;
        while (ceReapRxOne(bar_va, &ce2, rxPkt, sizeof(rxPkt), &rlen)) {
            logFirstRx(2u, rxPkt, rlen);
            applyHtcCredits(rxPkt, rlen);
            if (rlen >= 8u && rxPkt[0] == TB376FC_WIFI_HTC_EP_CTRL) {
                (void)tb376fc_wifi_htc_handle_ctrl_rx(&gWmi, rxPkt, rlen, exp_svc);
            } else if (rlen >= 12u && (!gWmi.htc_wmi_connected || rxPkt[0] == gWmi.htc_wmi_ep)) {
                handleWifiWmiEvent(rxPkt, rlen, &bmissSt);
                lockStateSpin();
                (void)tb376fc_wifi_wmi_handle_rx_pkt(&gWmi, &gScanTbl, rxPkt, rlen);
                unlockStateSpin();
            }
        }
        while (ceReapRxOne(bar_va, &ce1, rxPkt, sizeof(rxPkt), &rlen)) {
            logFirstRx(1u, rxPkt, rlen);
            applyHtcCredits(rxPkt, rlen);
            if (rlen >= 8u && rxPkt[0] == TB376FC_WIFI_HTC_EP_CTRL) {
                (void)tb376fc_wifi_htc_handle_ctrl_rx(&gWmi, rxPkt, rlen, exp_svc);
            } else if (rlen >= 12u && gWmi.htc_htt_connected && rxPkt[0] == gWmi.htc_htt_ep) {
                const uint8_t httMsgType = static_cast<uint8_t>(rdLe32(rxPkt + 8u) & 0xffu);
                if (httMsgType == 0x00u) {
                    httVerSeen = true;
                } else {
                    Tb376fcWcnHttPeerMap pmap;
                    if (tb376fc_wcn_parse_htt_peer_map(rxPkt, rlen, &pmap) && pmap.vdev_id == 0u) {
                        if (pmap.peer_id != 0u &&
                            ((gWifiAssoc.bssid[0] | gWifiAssoc.bssid[1] | gWifiAssoc.bssid[2] |
                              gWifiAssoc.bssid[3] | gWifiAssoc.bssid[4] | gWifiAssoc.bssid[5]) == 0u ||
                             wcnCmp(pmap.mac, gWifiAssoc.bssid, 6u) == 0)) {
                            gWifiAssoc.bss_ast_idx = pmap.hw_peer_id;
                            gWifiAssoc.bss_ast_hash = pmap.ast_hash;
                            IOLog("[tb376fc-wifi-dp] HTT PEER_MAP peer=%u ast=0x%x hash=%u\n",
                                  static_cast<uint32_t>(pmap.peer_id),
                                  static_cast<uint32_t>(pmap.hw_peer_id),
                                  static_cast<uint32_t>(pmap.ast_hash));
                        }
                    }
                }
            } else if (rlen >= 12u && (!gWmi.htc_wmi_connected || rxPkt[0] == gWmi.htc_wmi_ep)) {
                handleWifiWmiEvent(rxPkt, rlen, &bmissSt);
                lockStateSpin();
                (void)tb376fc_wifi_wmi_handle_rx_pkt(&gWmi, &gScanTbl, rxPkt, rlen);
                unlockStateSpin();
            }
        }
        while (ceReapRxOne(bar_va, &ce7, rxPkt, sizeof(rxPkt), &rlen)) {
            logFirstRx(7u, rxPkt, rlen);
        }
    };
    auto htcSendWmi = [&](uint8_t *pkt, size_t len) -> bool {
        if (!pkt || len < 12u || wpssFatalSeen) return false;
        const uint32_t cmdId = rdLe32(pkt + 8u) & 0x00ffffffu;
        if (wmiTxCredits == 0u) {
            for (uint32_t f = 0u; f < 40u && wmiTxCredits == 0u; ++f) {
                pollCtrlAndWmi(0u);
                IODelay(50u);
            }
            for (uint32_t ms = 0u; ms < 600u && wmiTxCredits == 0u; ++ms) {
                if ((ms & 31u) == 0u && checkWpssFatal("wmi_cred")) return false;
                pollCtrlAndWmi(0u);
                IOSleep(1);
            }
        }
        if (wmiTxCredits == 0u) {
            if (checkWpssFatal("wmi_starve")) return false;
            IOLog("[tb376fc-wifi] WMI credit starve cmd=0x%x len=%lu\n",
                  cmdId, static_cast<unsigned long>(len));
            dumpCeState("WMI credit starve");
            return false;
        }
        const uint32_t credBefore = wmiTxCredits;
        --wmiTxCredits;
        if (assocVerbose) {
            IOLog("[tb376fc-wifi] WMI TX cmd=0x%x len=%lu cred=%u->%u\n",
                  cmdId, static_cast<unsigned long>(len), credBefore, wmiTxCredits);
        }
        return htcSendFrame(&ce3, pkt, len);
    };
    auto waitCondMs = [&](uint32_t maxMs, uint16_t expSvc, auto condFn) {
        for (uint32_t f = 0u; f < 20u && !condFn(); ++f) {
            pollCtrlAndWmi(expSvc);
            IODelay(50u);
        }
        for (uint32_t ms = 0u; ms < maxMs && !condFn(); ++ms) {
            pollCtrlAndWmi(expSvc);
            IOSleep(1);
        }
    };

    /* 1) Wait for HTC_MSG_READY (0x0001) on CE2/CE1 */
    waitCondMs(4000u, 0u, [&]() { return gWmi.htc_ready; });
    if (!gWmi.htc_ready) {
        dumpCeState("HTC_MSG_READY timeout");
        return TB376FC_WIFI_ERR_HTC;
    }
    IOLog("[tb376fc-wifi] HTC_MSG_READY OK credits=%u credit_sz=%u\n", gWmi.htc_credit_count, gWmi.htc_credit_size);
    IOSleep(25);

    /* 2) Exact Android 16 cold_trace.txt L158-164 HTC connect order:
     *    HTT_DATA (0x0300, NO_CRED_FC) -> WMI_CONTROL (0x0100) -> WMI_DIAG (0x0107) -> SETUP_COMPLETE_EX */
    size_t tlen = tb376fc_wifi_htc_build_connect_service(
        TB376FC_WIFI_HTC_SVC_HTT_DATA, txPkt, sizeof(txPkt));
    (void)htcSendFrame(&ce0, txPkt, tlen);
    waitCondMs(1500u, TB376FC_WIFI_HTC_SVC_HTT_DATA, [&]() { return gWmi.htc_htt_connected; });
    IOLog("[tb376fc-wifi] HTC HTT_DATA connected=%u ep=%u\n",
          gWmi.htc_htt_connected ? 1u : 0u, gWmi.htc_htt_ep);

    const uint8_t wmiCredAlloc = (gWmi.htc_credit_count > 0u && gWmi.htc_credit_count <= 255u)
                                     ? static_cast<uint8_t>(gWmi.htc_credit_count)
                                     : 2u;
    tlen = tb376fc_wifi_htc_build_connect_service_ex(
        TB376FC_WIFI_HTC_SVC_WMI_CONTROL, 0u, wmiCredAlloc, txPkt, sizeof(txPkt));
    (void)htcSendFrame(&ce0, txPkt, tlen);
    waitCondMs(3000u, TB376FC_WIFI_HTC_SVC_WMI_CONTROL, [&]() { return gWmi.htc_wmi_connected; });
    if (!gWmi.htc_wmi_connected) {
        dumpCeState("HTC connect WMI_CONTROL failed");
        return TB376FC_WIFI_ERR_HTC;
    }
    wmiCredMax = wmiCredAlloc;
    wmiTxCredits = wmiCredAlloc;
    IOLog("[tb376fc-wifi] HTC WMI_CONTROL connected ep=%u cred=%u\n", gWmi.htc_wmi_ep, wmiCredAlloc);

    tlen = tb376fc_wifi_htc_build_connect_service_ex(
        TB376FC_WIFI_HTC_SVC_WMI_DIAG, 0u, 0u, txPkt, sizeof(txPkt));
    (void)htcSendFrame(&ce0, txPkt, tlen);
    waitCondMs(1500u, TB376FC_WIFI_HTC_SVC_WMI_DIAG, [&]() { return gWmi.htc_diag_connected; });
    IOLog("[tb376fc-wifi] HTC WMI_DIAG connected=%u ep=%u\n",
          gWmi.htc_diag_connected ? 1u : 0u, gWmi.htc_diag_ep);

    tlen = tb376fc_wifi_htc_build_setup_complete_ex(txPkt, sizeof(txPkt));
    (void)htcSendFrame(&ce0, txPkt, tlen);
    gWmi.htc_setup_done = true;

    /* 3) Wait up to 12s for WMI_SERVICE_READY_EVENTID (0x0001) + SERVICE_READY_EXT/EXT2 (0x4009/0x4022) */
    waitCondMs(12000u, 0u, [&]() { return gWmi.wmi_service_ready; });
    if (!gWmi.wmi_service_ready) {
        dumpCeState("WMI_SERVICE_READY timeout");
        return TB376FC_WIFI_ERR_WMI;
    }
    /* Give SERVICE_READY_EXT (0x4009) & SERVICE_READY_EXT2 (0x4022) up to 1s to arrive */
    waitCondMs(1000u, 0u, [&]() { return gWmi.wmi_service_ext2_ready; });
    IOLog("[tb376fc-wifi] WMI_SERVICE_READY OK avail=%u ext=%u ext2=%u mem_reqs=%u\n",
          gWmi.wmi_service_avail ? 1u : 0u, gWmi.wmi_service_ext_ready ? 1u : 0u,
          gWmi.wmi_service_ext2_ready ? 1u : 0u, gWmi.num_mem_reqs);
    IOSleep(25);

    *host_chunks_cnt_out = 0u;
    for (uint32_t m = 0u; m < gWmi.num_mem_reqs && m < TB376FC_WIFI_MAX_HOST_MEM_CHUNKS; ++m) {
        Tb376fcWifiHostMemReq *req = &gWmi.mem_reqs[m];
        uint32_t effUnits = req->num_units;
        if (effUnits == 0u) {
            if ((req->mem_caps & 0x04u) != 0u || (req->mem_caps & 0x02u) != 0u) {
                effUnits = 17u; /* num_peers (16) + 1 */
            } else if ((req->mem_caps & 0x01u) != 0u) {
                effUnits = 5u;  /* num_vdevs (5, exact cold_trace L166 w9=5) */
            } else {
                effUnits = 1u;
            }
        }
        size_t need = static_cast<size_t>(req->unit_size) * static_cast<size_t>(effUnits);
        if (need == 0u || need > (4u << 20)) need = 65536u;
        WcnDmaBuf *hb = &host_chunks_out[*host_chunks_cnt_out];
        if (!allocDma36(need, hb)) {
            return TB376FC_WIFI_ERR_NO_SPACE;
        }
        uint64_t mappedIova = 0ull;
        if (tb376fc_ipc2_smmu_alloc_and_map(
                cb10_dom, smmu_ops, hb->pa, hb->bytes, 4096u,
                TB376FC_IPC2_SMMU_PERM_RW, TB376FC_IPC2_SMMU_ATTR_WB, &mappedIova) != TB376FC_IPC2_OK) {
            freeDma36(hb);
            return TB376FC_WIFI_ERR_SMMU;
        }
        hb->iova = mappedIova;
        req->mapped_iova = mappedIova;
        req->mapped_bytes = static_cast<uint32_t>(hb->bytes);
        IOLog("[tb376fc-wifi] host_mem[%u] id=%u usz=%u caps=0x%x u=%u->%u bytes=%lu iova=0x%llx\n",
              m, req->req_id, req->unit_size, req->mem_caps, req->num_units, effUnits,
              static_cast<unsigned long>(hb->bytes), static_cast<unsigned long long>(mappedIova));
        *host_chunks_cnt_out += 1u;
    }
    (void)tb376fc_ipc2_smmu_tlb_sync(smmu_ops, cb10_dom);

    /* (v6): Initialize WCN7750 UMAC Data Plane SRNGs (WBM/TCL/REO) BEFORE WMI_INIT_CMDID!
     * Exact qca_cld3_wcn7750.ko order (cds_open -> wlan_dp_txrx_soc_attach -> dp_soc_srng_init BEFORE
     * cds_enable -> WMI_INIT_CMDID): during WMI_INIT_CMDID, wpss.b06 @ 0xc0137d9c scans WBM BASE_MSB
     * RING_SIZE and writes active ring enable bitmasks to 0x00a34014 (SW2WBM_REL), 0x00a34020, and
     * 0x00a34030 (WBM2SW0 bit 1, WBM2SW3 bit 4). Optional A/B toggle: tb376fc-wifi-dp=0 skips (default=1). */
    wcnZero(&gDp, sizeof(gDp));
    wcnZero(&gWifiAssoc, sizeof(gWifiAssoc));
    uint32_t dpEnableArg = 1u;
    (void)PE_parse_boot_argn("tb376fc-wifi-dp", &dpEnableArg, sizeof(dpEnableArg));
    if (dpEnableArg != 0u && gDpPoolDma.va && gDpPoolDma.bytes >= (1088u * 1024u) && ring_nc_bytes >= (224u * 1024u)) {
        auto subAllocDpNc = [&](size_t sz, uint8_t **out_v, uint64_t *out_iova) {
            ringCur = (ringCur + 255u) & ~static_cast<size_t>(255u);
            *out_v = ring_nc_va + ringCur;
            *out_iova = ring_nc_iova + ringCur;
            ringCur += sz;
        };
        uint8_t *dpShadowVa = nullptr;
        uint64_t dpShadowIova = 0ull;
        subAllocDpNc(4096u, &dpShadowVa, &dpShadowIova);
        uint32_t shIdx = 0u;
        auto initDpSrc = [&](UmacSrng *r, uint32_t r0, uint32_t r1, uint32_t rid,
                             uint32_t nent, uint32_t ew, uint32_t misc, uint32_t prefillHp) {
            r->reg0_chip = r0; r->reg1_chip = r1; r->ring_id = rid;
            r->nentries = nent; r->entry_words = ew; r->misc_val = misc;
            subAllocDpNc(static_cast<size_t>(nent) * ew * 4u, &r->ring_va, &r->ring_iova);
            r->shadow_va = reinterpret_cast<volatile uint32_t *>(dpShadowVa + shIdx * 16u);
            r->shadow_iova = dpShadowIova + shIdx * 16u;
            ++shIdx;
            if (prefillHp == 0u) hwInitUmacSrc(bar_va, r, 0u);
        };
        auto initDpDst = [&](UmacSrng *r, uint32_t r0, uint32_t r1, uint32_t rid,
                             uint32_t nent, uint32_t ew, uint32_t misc) {
            r->reg0_chip = r0; r->reg1_chip = r1; r->ring_id = rid;
            r->nentries = nent; r->entry_words = ew; r->misc_val = misc;
            subAllocDpNc(static_cast<size_t>(nent) * ew * 4u, &r->ring_va, &r->ring_iova);
            r->shadow_va = reinterpret_cast<volatile uint32_t *>(dpShadowVa + shIdx * 16u);
            r->shadow_iova = dpShadowIova + shIdx * 16u;
            ++shIdx;
            hwInitUmacDst(bar_va, r);
        };

        /* 1) WBM_IDLE_LINK (512 x 8B, misc=0x42 SRNG mode — bit 0 SCATTER_BUFFER_MODE MUST be 0!)
         *    + 511 x 128B link descriptors (bm_id=1, non-zero cookies 1..511 per hal_set_link_desc_addr_be).
         *    WBM HW owns WBM_IDLE_LINK after boot; runtime link returns go EXCLUSIVELY via SW2WBM_RELEASE (0x79). */
        initDpSrc(&gDp.wbm_idle_link, TB376FC_WCN_SRNG_WBM_IDLE_LINK_R0, TB376FC_WCN_SRNG_WBM_IDLE_LINK_R1,
                  0x78u, 512u, 2u, 0x42u, 511u);
        uint8_t *linkDescsVa = nullptr;
        uint64_t linkDescsIova = 0ull;
        subAllocDpNc(512u * 128u, &linkDescsVa, &linkDescsIova);
        gDp.link_descs_va    = linkDescsVa;
        gDp.link_descs_iova  = linkDescsIova;
        gDp.link_descs_bytes = 512u * 128u;
        gDp.ce_pool_va       = ce_dma->va;
        gDp.ce_pool_iova     = ce_dma->iova;
        gDp.ce_pool_bytes    = ce_dma->bytes;
        for (uint32_t i = 0u; i < 511u; ++i) {
            tb376fc_wcn_pack_wbm_idle_link_ex(
                linkDescsIova + static_cast<uint64_t>(i) * 128u, i + 1u,
                gDp.wbm_idle_link.ring_va + static_cast<size_t>(i) * 8u);
        }
        wcnDsbSy();
        hwInitUmacSrc(bar_va, &gDp.wbm_idle_link, 511u);

        /* 2) SW2WBM_RELEASE (256x32B), SW2TCL1 (128x32B TX), WBM2SW0 (256x32B TX Comp), WBM2SW3 (RX Err/NullQ), REO2SW1/EXC/REINJ/CMD/STATUS */
        initDpSrc(&gDp.sw2wbm_rel,   TB376FC_WCN_SRNG_SW2WBM_REL_R0,   TB376FC_WCN_SRNG_SW2WBM_REL_R1,   0x79u, 256u,  8u, 0x42u, 0u);
        initDpSrc(&gDp.sw2tcl1,      TB376FC_WCN_SRNG_SW2TCL1_R0,      TB376FC_WCN_SRNG_SW2TCL1_R1,      0x18u, 128u,  8u, 0x42u, 0u);
        initDpDst(&gDp.wbm2sw0,      TB376FC_WCN_SRNG_WBM2SW0_R0,      TB376FC_WCN_SRNG_WBM2SW0_R1,      0x80u, 256u,  8u, 0x40u);
        initDpDst(&gDp.wbm2sw3,      TB376FC_WCN_SRNG_WBM2SW3_R0,      TB376FC_WCN_SRNG_WBM2SW3_R1,      0x83u, 256u,  8u, 0x40u);
        initDpDst(&gDp.reo2sw1,      TB376FC_WCN_SRNG_REO2SW1_R0,      TB376FC_WCN_SRNG_REO2SW1_R1,      0x01u, 256u,  8u, 0x40u);
        initDpDst(&gDp.reo_exc,      TB376FC_WCN_SRNG_REO_EXC_R0,      TB376FC_WCN_SRNG_REO_EXC_R1,      0x00u,  64u,  8u, 0x40u);
        initDpSrc(&gDp.reo_reinject, TB376FC_WCN_SRNG_REO_REINJECT_R0, TB376FC_WCN_SRNG_REO_REINJECT_R1, 0x10u,  32u,  8u, 0x42u, 0u);
        initDpSrc(&gDp.reo_cmd,      TB376FC_WCN_SRNG_REO_CMD_R0,      TB376FC_WCN_SRNG_REO_CMD_R1,      0x14u,  32u, 10u, 0x42u, 0u);
        for (uint32_t c = 0u; c < 32u; ++c) {
            /* hal_reo_init_cmd_ring (0x3f94d0): pre-populate sequential cmd numbers 1..N */
            wrLe32(gDp.reo_cmd.ring_va + static_cast<size_t>(c) * 40u, c + 1u);
        }
        initDpDst(&gDp.reo_status,   TB376FC_WCN_SRNG_REO_STATUS_R0,   TB376FC_WCN_SRNG_REO_STATUS_R1,   0x15u,  32u, 28u, 0x40u);

        /* 3) TCL Bank 0 (STA Eth-II: addry_en=1, addrx_en=0 -> 0x804) + DSCP_TID_MAP0 (all BE=0) */
        barWr32(bar_va, TB376FC_WCN_TCL_BANK_CONFIG_0_REG, TB376FC_WCN_TCL_BANK0_STA_ETH2_VAL);
        const uint32_t dscpCtrl = barRd32(bar_va, TB376FC_WCN_TCL_DSCP_TID_CTRL_REG);
        barWr32(bar_va, TB376FC_WCN_TCL_DSCP_TID_CTRL_REG, dscpCtrl | 0x00800000u);
        for (uint32_t w = 0u; w < 6u; ++w) {
            barWr32(bar_va, TB376FC_WCN_TCL_DSCP_TID_MAP0_REG + w * 4u, 0u);
        }
        barWr32(bar_va, TB376FC_WCN_TCL_DSCP_TID_CTRL_REG, dscpCtrl & ~0x00800000u);

        /* 4) REO general config, frag dest->REO2SW1, aging thresholds, hash->REO2SW1
         *    Exact qca_cld3_wcn7750.ko hal_reo_setup_generic_be (0x3f6070) + hal_reo_config_7750 (0x406e88) */
        barWr32(bar_va, TB376FC_WCN_REO_GENERAL_CFG_REG, barRd32(bar_va, TB376FC_WCN_REO_GENERAL_CFG_REG) | 0x0cu);
        const uint32_t reoMisc = barRd32(bar_va, TB376FC_WCN_REO_R0_MISC_CTL_REG);
        barWr32(bar_va, TB376FC_WCN_REO_R0_MISC_CTL_REG, (reoMisc & 0xfe01ffffu) | (1u << 17));
        barWr32(bar_va, TB376FC_WCN_REO_AGING_TH_IX0_REG + 0x0u, 0x000186a0u);
        barWr32(bar_va, TB376FC_WCN_REO_AGING_TH_IX0_REG + 0x4u, 0x000186a0u);
        barWr32(bar_va, TB376FC_WCN_REO_AGING_TH_IX0_REG + 0x8u, 0x000186a0u);
        barWr32(bar_va, TB376FC_WCN_REO_AGING_TH_IX0_REG + 0xcu, 0x00009c40u);
        barWr32(bar_va, TB376FC_WCN_REO_DST_RING_IX0_REG, 0x11111111u);
        barWr32(bar_va, TB376FC_WCN_REO_DST_RING_IX1_REG, 0x11111111u);
        wcnDsbSy();

        /* 5) Partition gDpPoolDma (1.5 MiB WB @ 0xb0500000): rx0(512K), rx1(256K), tx(256K), mgmt_tx(32K) */
        wcnZero(gDpPoolDma.va, gDpPoolDma.bytes);
        wcnCacheCleanInv(gDpPoolDma.va, gDpPoolDma.bytes);
        gDp.rxdma0.pool_va   = gDpPoolDma.va + 0x000000u;
        gDp.rxdma0.pool_iova = gDpPoolDma.iova + 0x000000u;
        gDp.rxdma0.rbm       = TB376FC_WCN_RBM_SW1_RX_DATA;
        gDp.rxdma1.pool_va   = gDpPoolDma.va + 0x080000u;
        gDp.rxdma1.pool_iova = gDpPoolDma.iova + 0x080000u;
        gDp.rxdma1.rbm       = TB376FC_WCN_RBM_SW1_RX_DATA;
        gDp.tx_pool_va       = gDpPoolDma.va + 0x0c0000u;
        gDp.tx_pool_iova     = gDpPoolDma.iova + 0x0c0000u;
        gDp.mgmt_tx_va       = gDpPoolDma.va + 0x100000u;
        gDp.mgmt_tx_iova     = gDpPoolDma.iova + 0x100000u;
        gDp.initialized      = (ringCur <= ring_nc_bytes);

        IOLog("[tb376fc-wifi-dp] UMAC SRNG pre-INIT ok=%u bank0=0x%x reo=0x%x cc=(0x%x,0x%x,0x%x) nc=%lu/%lu\n",
              gDp.initialized ? 1u : 0u,
              barRd32(bar_va, TB376FC_WCN_TCL_BANK_CONFIG_0_REG),
              barRd32(bar_va, TB376FC_WCN_REO_GENERAL_CFG_REG),
              barRd32(bar_va, TB376FC_WCN_REO_SW_COOKIE_CFG1_REG),
              barRd32(bar_va, TB376FC_WCN_WBM_SW_COOKIE_CFG1_REG),
              barRd32(bar_va, TB376FC_WCN_WBM_SW_COOKIE_CONV_CFG_REG),
              static_cast<unsigned long>(ringCur), static_cast<unsigned long>(ring_nc_bytes));
    }

    /* 4) Send WMI_INIT_CMDID -> wait WMI_READY_EVENTID -> verify WBM active masks -> HTT RXDMA -> VDEV_CREATE */
    tlen = tb376fc_wifi_wmi_build_init_cmd(&gWmi, txPkt, sizeof(txPkt));
    if (tlen == 0u || !htcSendWmi(txPkt, tlen)) {
        return TB376FC_WIFI_ERR_WMI;
    }
    IOLog("[tb376fc-wifi] WMI_INIT_CMDID sent len=%lu chunks=%u\n",
          static_cast<unsigned long>(tlen), *host_chunks_cnt_out);
    waitCondMs(8000u, 0u, [&]() { return gWmi.wmi_ready; });
    if (!gWmi.wmi_ready) {
        dumpCeState("WMI_READY timeout");
        return TB376FC_WIFI_ERR_WMI;
    }
    bool macAny = false;
    for (size_t i = 0u; i < 6u; ++i) {
        if (gWmi.sta_mac[i] != 0u) macAny = true;
    }
    if (!macAny) {
        static const uint8_t kFallbackMac[6] = {0x02u, 0x77u, 0x50u, 0x37u, 0x6fu, 0xc1u};
        wcnCopy(gWmi.sta_mac, kFallbackMac, 6u);
    }
    IOLog("[tb376fc-wifi] WMI_READY OK mac=%02x:%02x:%02x:%02x:%02x:%02x\n",
          gWmi.sta_mac[0], gWmi.sta_mac[1], gWmi.sta_mac[2],
          gWmi.sta_mac[3], gWmi.sta_mac[4], gWmi.sta_mac[5]);
    if (getWifiSettingsEnabled() != 0u) {
        tb376fc_wifi_iokit_update_mac(gWmi.sta_mac);
        syncScanTblToA11(gWmi.sta_mac, false);
    }
    if (ifnet_t en1 = getWifiEn1Ifp()) {
        const errno_t llRc = ifnet_set_lladdr(en1, gWmi.sta_mac, ETHER_ADDR_LEN);
        IOLog("[tb376fc-wifi] en1 lladdr=%02x:%02x:%02x:%02x:%02x:%02x rc=%d alen=%u\n",
              gWmi.sta_mac[0], gWmi.sta_mac[1], gWmi.sta_mac[2],
              gWmi.sta_mac[3], gWmi.sta_mac[4], gWmi.sta_mac[5],
              static_cast<int>(llRc), static_cast<unsigned>(ifnet_addrlen(en1)));
    }

    if (gDp.initialized) {
        const uint32_t wbmEn0 = barRd32(bar_va, 0x00a34014u);
        const uint32_t wbmEn1 = barRd32(bar_va, 0x00a34020u);
        const uint32_t wbmEn2 = barRd32(bar_va, 0x00a34030u);
        const uint32_t w0Msb = barRd32(bar_va, TB376FC_WCN_SRNG_WBM2SW0_R0 + TB376FC_WIFI_SRNG_REG_BASE_MSB);
        const uint32_t bank0Post = barRd32(bar_va, TB376FC_WCN_TCL_BANK_CONFIG_0_REG);
        const uint32_t reoPost = barRd32(bar_va, TB376FC_WCN_REO_GENERAL_CFG_REG);
        if (bank0Post != TB376FC_WCN_TCL_BANK0_STA_ETH2_VAL) {
            barWr32(bar_va, TB376FC_WCN_TCL_BANK_CONFIG_0_REG, TB376FC_WCN_TCL_BANK0_STA_ETH2_VAL);
        }
        if ((reoPost & 0x0cu) != 0x0cu ||
            barRd32(bar_va, TB376FC_WCN_REO_DST_RING_IX0_REG) != 0x11111111u) {
            barWr32(bar_va, TB376FC_WCN_REO_GENERAL_CFG_REG, reoPost | 0x0cu);
            const uint32_t rm = barRd32(bar_va, TB376FC_WCN_REO_R0_MISC_CTL_REG);
            barWr32(bar_va, TB376FC_WCN_REO_R0_MISC_CTL_REG, (rm & 0xfe01ffffu) | (1u << 17));
            barWr32(bar_va, TB376FC_WCN_REO_AGING_TH_IX0_REG + 0x0u, 0x000186a0u);
            barWr32(bar_va, TB376FC_WCN_REO_AGING_TH_IX0_REG + 0x4u, 0x000186a0u);
            barWr32(bar_va, TB376FC_WCN_REO_AGING_TH_IX0_REG + 0x8u, 0x000186a0u);
            barWr32(bar_va, TB376FC_WCN_REO_AGING_TH_IX0_REG + 0xcu, 0x00009c40u);
            barWr32(bar_va, TB376FC_WCN_REO_DST_RING_IX0_REG, 0x11111111u);
            barWr32(bar_va, TB376FC_WCN_REO_DST_RING_IX1_REG, 0x11111111u);
        }
        wcnDsbSy();
        IOLog("[tb376fc-wifi-dp] post-INIT wbm_en=(0x%x,0x%x,0x%x) w0msb=0x%x bank0=0x%x reo=0x%x\n",
              wbmEn0, wbmEn1, wbmEn2, w0Msb, bank0Post, reoPost);
    }

    /* (exact Android 16 _b cold_trace.txt L171..448 + L1844 + wpss.b06 @ 0xc02e91e4..0xc02e9a14):
     *   1) WMI_SET_COUNTRY (0x3a001, "CN", pdev=0)
     *   2) WMI_PDEV_SET_PARAM (0x4003, pdev=0): 0xf6=5, 0xca=1, 0xcf=0, 0x2c=1 (IDLE_PS=1!),
     *      0x9a=5, 0x9b=1, 0x97=0, 0x34=1 (NO 0x35=0 lock — lets wal_pm run 0xc02e9a14!)
     *   3) WMI_SCAN_CHAN_LIST (0x3003, flags=2, pdev=0, exact channel info=0x221801/0x221800)
     *   4) WMI_VDEV_CREATE (0x5001, vdev=0, type=2 WMI_VDEV_TYPE_STA!, pdev=0!)
     *   5) WMI_VDEV_SET_PARAM (0x5008, vdev=0): 0x30=1, 0x81=1, 0x2c=0x21, 0xbe=4
     *   6) WMI_START_SCAN (0x3001, scan_id=0xa001, req_id=0xa000, ev=0x1ff, flags=0x00800c3e) */
    auto drainWmiMs = [&](uint32_t msMax) {
        for (uint32_t ms = 0u; ms < msMax; ++ms) {
            pollCtrlAndWmi(0u);
            IOSleep(1);
        }
    };
    static const char kCountryCn[2] = {'C', 'N'};
    tlen = tb376fc_wifi_wmi_build_set_country_cmd(
        gWmi.htc_wmi_ep, 0u, kCountryCn, txPkt, sizeof(txPkt));
    if (tlen > 0u && htcSendWmi(txPkt, tlen)) {
        IOLog("[tb376fc-wifi] WMI_SET_COUNTRY sent cc=CN len=%lu\n", static_cast<unsigned long>(tlen));
        drainWmiMs(20u);
    }

    /* Send first PDEV param (0xf6=5, cold_trace L177) before HTT RXDMA setup */
    tlen = tb376fc_wifi_wmi_build_pdev_set_param_cmd(gWmi.htc_wmi_ep, 0u, 0x00f6u, 5u, txPkt, sizeof(txPkt));
    if (tlen > 0u && htcSendWmi(txPkt, tlen)) {
        drainWmiMs(15u);
    }

    /* Exact Android 16 _b htt_trace.txt L26-69 HTT_H2T RXDMA SRNG + RX_RING_CFG over CE4 (ep=1)!
     * fix: RXDMA_HOST_BUF rings 0x00 & 0x01 use rbm=6 + managed gDpPoolDma;
     * SW_TO_SW rings 0x0f/0x05/0x0d keep exact 8-bit wire cookies (1..63, 64..191, 192..255)
     * per qca_cld3_wcn7750.ko wlan_mgmt_rx_srng_attach_buffers (0x59167c: ldrb w2, [x8, #0x10])! */
    if (gWmi.htc_htt_connected) {
        auto subAllocRing4k = [&](size_t sz, uint8_t **out_v, uint64_t *out_iova) {
            ringCur = (ringCur + 4095u) & ~static_cast<size_t>(4095u);
            *out_v = ring_nc_va + ringCur;
            *out_iova = ring_nc_iova + ringCur;
            ringCur += sz;
        };
        uint8_t *httHpVa = nullptr, *httTpVa = nullptr;
        uint64_t httHpIova = 0ull, httTpIova = 0ull;
        subAllocRing4k(4096u, &httHpVa, &httHpIova);
        subAllocRing4k(4096u, &httTpVa, &httTpIova);
        gDp.htt_hp_va = reinterpret_cast<volatile uint32_t *>(httHpVa);
        gDp.htt_tp_va = reinterpret_cast<volatile uint32_t *>(httTpVa);

        bufCur = (bufCur + 4095u) & ~static_cast<size_t>(4095u);
        const uint64_t rxBufPoolIova = baseIova + bufCur;
        uint32_t nextRxBufIdx = 0u;
        uint32_t httRingsSent = 0u;

        auto setupAndSendHttRing = [&](uint32_t slotIdx, uint32_t hdrW0, uint32_t nEntries, uint32_t entWords,
                                       uint32_t w3Flags, uint32_t prefillCnt, bool isDstRing,
                                       uint64_t msiIova, uint32_t msiData, uint32_t intrW11, uint32_t lowThW12,
                                       WifiRxdmaRefillRing *managedRx, uint32_t cookieBase) {
            uint8_t *rVa = nullptr;
            uint64_t rIova = 0ull;
            const size_t ringBytes = static_cast<size_t>(nEntries) * static_cast<size_t>(entWords) * 4u;
            subAllocRing4k(ringBytes, &rVa, &rIova);
            volatile uint32_t *hpPtr = reinterpret_cast<volatile uint32_t *>(httHpVa + slotIdx * 4u);
            volatile uint32_t *tpPtr = reinterpret_cast<volatile uint32_t *>(httTpVa + slotIdx * 4u);
            const uint64_t hpSlotIova = httHpIova + slotIdx * 4u;
            const uint64_t tpSlotIova = httTpIova + slotIdx * 4u;
            *hpPtr = 0u;
            *tpPtr = 0u;
            if (!isDstRing && prefillCnt > 0u && entWords == 2u) {
                if (managedRx && managedRx->pool_va) {
                    managedRx->nentries = nEntries;
                    managedRx->cookie_base = cookieBase;
                    managedRx->ring_va = rVa;
                    managedRx->hp_va = hpPtr;
                    managedRx->tp_va = tpPtr;
                    const uint32_t fillN = (prefillCnt < nEntries) ? prefillCnt : (nEntries - 1u);
                    for (uint32_t k = 0u; k < fillN; ++k) {
                        const uint64_t bIova = managedRx->pool_iova + static_cast<uint64_t>(k) * kWifiBufStride;
                        tb376fc_wifi_rxdma_pack_buf_desc(
                            bIova, cookieBase + k, managedRx->rbm,
                            rVa + static_cast<size_t>(k) * 8u);
                    }
                    wcnDsbSy();
                    managedRx->hp_idx = fillN;
                    *hpPtr = fillN * 2u;
                    wcnDsbSy();
                } else {
                    for (uint32_t k = 0u; k < prefillCnt && nextRxBufIdx < 384u; ++k) {
                        const uint64_t bIova = rxBufPoolIova + static_cast<uint64_t>(nextRxBufIdx) * 2048u;
                        ++nextRxBufIdx;
                        /* Keep exact 8-bit wire cookies (1..63 for 0x0f, 192..255 for 0x0d) */
                        tb376fc_wifi_rxdma_pack_buf_desc(bIova, nextRxBufIdx, 0u, rVa + static_cast<size_t>(k) * 8u);
                    }
                    wcnDsbSy();
                    *hpPtr = prefillCnt * 2u;
                    wcnDsbSy();
                }
            }
            const uint32_t w3 = (nEntries * entWords) | (entWords << 16) | w3Flags;
            const size_t fl = tb376fc_wifi_htt_build_sring_setup(
                gWmi.htc_htt_ep, hdrW0, rIova, w3,
                isDstRing ? tpSlotIova : hpSlotIova,
                isDstRing ? hpSlotIova : tpSlotIova,
                msiIova, msiData, intrW11, lowThW12, txPkt, sizeof(txPkt));
            if (fl > 0u && htcSendFrame(&ce4, txPkt, fl)) {
                ++httRingsSent;
                drainWmiMs(10u);
            }
        };

        /* 1) Ring 0x0f (htt_trace L29: SW2RXDMA_BUF3 / mgmt rx refill, 64x8B, prefill 63, cookies 1..63) */
        setupAndSendHttRing(0u, 0x020f000bu, 64u, 2u, 0x00000000u, 63u, false, 0ull, 0u, 0u, 0u, nullptr, 0u);

        /* 2) HTT_H2T_VERSION_REQ (htt_trace L32) -> wait HTT_T2H_VERSION_CONF on CE1 */
        tlen = tb376fc_wifi_htt_build_ver_req(gWmi.htc_htt_ep, txPkt, sizeof(txPkt));
        if (tlen > 0u && htcSendFrame(&ce4, txPkt, tlen)) {
            waitCondMs(500u, 0u, [&]() { return httVerSeen; });
        }

        /* 3..6) Rings 0x05 (managed aux wire cookies 64..191), 0x00 (rbm=6 1..255), 0x07 (DST), 0x01 (rbm=6 257..383) */
        gDp.rxdma_aux.pool_va   = baseVa + bufCur + static_cast<size_t>(nextRxBufIdx) * 2048u;
        gDp.rxdma_aux.pool_iova = rxBufPoolIova + static_cast<uint64_t>(nextRxBufIdx) * 2048u;
        gDp.rxdma_aux.rbm       = 0u;
        const uint32_t auxCookieBase = nextRxBufIdx + 1u; /* 64 */
        nextRxBufIdx += 128u;
        setupAndSendHttRing(1u, 0x0205000bu, 256u, 2u, 0x00000000u, 128u, false, 0ull, 0u, 0x00400000u, 0x40u,
                            gDp.initialized ? &gDp.rxdma_aux : nullptr, auxCookieBase);
        setupAndSendHttRing(2u, 0x0100010bu, kWifiRx0Entries, 2u, 0x02000000u, kWifiRx0Entries - 1u, false,
                            0ull, 0u, 0x00400000u, 0x40u, gDp.initialized ? &gDp.rxdma0 : nullptr, 1u);
        setupAndSendHttRing(3u, 0x0007010bu, 256u, 8u, 0x00000000u, 0u, true,
                            TB376FC_WIFI_MSI_DOORBELL_IOVA, 0x33bu, 0x00010008u, 0u, nullptr, 0u);
        setupAndSendHttRing(4u, 0x0101010bu, kWifiRx1Entries, 2u, 0x02000000u, kWifiRx1Entries - 1u, false,
                            0ull, 0u, 0x00400002u, 0x20u, gDp.initialized ? &gDp.rxdma1 : nullptr, 257u);

        /* 7..8) HTT_H2T_RX_RING_SELECTION_CFG MAC 0 & MAC 1 (htt_trace L51-58: 1664B, exact filter words!) */
        uint32_t rxCfgSent = 0u;
        for (uint8_t macPdev = 1u; macPdev <= 2u; ++macPdev) {
            tlen = tb376fc_wifi_htt_build_rx_ring_cfg(gWmi.htc_htt_ep, macPdev, 0u, 1664u, txPkt, sizeof(txPkt));
            if (tlen > 0u && htcSendFrame(&ce4, txPkt, tlen)) {
                ++rxCfgSent;
                drainWmiMs(10u);
            }
        }

        /* 9) Ring 0x0d (htt_trace L69: SW2RXDMA_BUF2, 128x8B, prefill 64) */
        setupAndSendHttRing(5u, 0x020d000bu, 128u, 2u, 0x00000000u, 64u, false, 0ull, 0u, 0x00400000u, 0x20u, nullptr, 0u);

        const uint32_t ce4Tp = barRd32(bar_va, TB376FC_WIFI_CE0_SRC_HP_OFF + 4u * TB376FC_WIFI_CE_REG_STRIDE + TB376FC_WIFI_SRNG_PTR_TP);
        const uint32_t ce1HpNow = barRd32(bar_va, TB376FC_WIFI_CE0_DST_STATUS_HP_OFF + 1u * TB376FC_WIFI_CE_REG_STRIDE);
        IOLog("[tb376fc-wifi] HTT_H2T RXDMA setup rings=%u rxcfg=%u rx0=%u rx1=%u ver_ack=%u ce4_tp=%u ce1_hp=0x%x\n",
              httRingsSent, rxCfgSent, gDp.rxdma0.hp_idx, gDp.rxdma1.hp_idx, httVerSeen ? 1u : 0u, ce4Tp, ce1HpNow);
    }

    static const struct { uint32_t id; uint32_t val; } kPdevParams[] = {
        { 0x00cau, 1u },
        { 0x00cfu, 0u },
        { TB376FC_WIFI_WMI_PDEV_PARAM_IDLE_PS, 1u }, /* 0x2c=1 (cold_trace L269!) */
        { 0x009au, 5u },
        { 0x009bu, 1u },
        { 0x0097u, 0u },
        { 0x0034u, 1u }
    };
    uint32_t pdevSent = 1u; /* 0xf6=5 already sent */
    for (size_t i = 0u; i < sizeof(kPdevParams) / sizeof(kPdevParams[0]); ++i) {
        tlen = tb376fc_wifi_wmi_build_pdev_set_param_cmd(
            gWmi.htc_wmi_ep, 0u, kPdevParams[i].id, kPdevParams[i].val, txPkt, sizeof(txPkt));
        if (tlen > 0u && htcSendWmi(txPkt, tlen)) {
            ++pdevSent;
            drainWmiMs(15u);
        }
    }
    IOLog("[tb376fc-wifi] WMI_PDEV_SET_PARAM batch sent n=%u (0x2c=1, cred=%u)\n", pdevSent, wmiTxCredits);

    uint32_t freqs[48];
    /* Exact 26 CN regulatory channels (13x 2.4G + 13x 5G UNII-1/2A/3, exact cold_trace L271 0x1a=26!) */
    const uint32_t nFreqs = tb376fc_wifi_default_24g_5g_freqs(freqs, 26u);
    tlen = tb376fc_wifi_wmi_build_scan_chan_list_cmd(gWmi.htc_wmi_ep, freqs, nFreqs, txPkt, sizeof(txPkt));
    if (tlen > 0u && htcSendWmi(txPkt, tlen)) {
        IOLog("[tb376fc-wifi] WMI_SCAN_CHAN_LIST_CMDID sent chans=%u len=%lu\n",
              nFreqs, static_cast<unsigned long>(tlen));
        drainWmiMs(25u);
    }

    tlen = tb376fc_wifi_wmi_build_vdev_create_cmd(gWmi.htc_wmi_ep, 0u, gWmi.sta_mac, txPkt, sizeof(txPkt));
    if (tlen == 0u || !htcSendWmi(txPkt, tlen)) {
        return TB376FC_WIFI_ERR_WMI;
    }
    gWmi.vdev0_created = true;
    IOLog("[tb376fc-wifi] WMI_VDEV_CREATE_CMDID sent vdev=0 type=STA(2) pdev=0 len=%lu\n",
          static_cast<unsigned long>(tlen));
    drainWmiMs(40u);

    /* Stock qca_cld3_wcn7750.ko hdd_set_fw_params -> hdd_send_coex_config_params (0x25095c):
     * push 8 stock WCN7750 BT-Coex params via WMI_COEX_MULTI_CONFIG_CMDID (0x0002900b).
     * Boot-arg tb376fc-wifi-coex=0|1|2|3 (default 2 = +0x5021 2G=1x1/5G=2x2 + type=0x30 BLE_SCAN_POLICY=1;
     * explicit 0 = opt-out) and tb376fc-wifi-band=0|2|5 (default 0 = prefer 5 GHz within 10 dB when rssi_5g >= -70 dBm). */
    uint32_t explicitCoex = 0u;
    const int hasExplicitCoex =
        PE_parse_boot_argn("tb376fc-wifi-coex", &explicitCoex, sizeof(explicitCoex)) ? 1 : 0;
    const uint32_t wifiCoexMode = tb376fc_wifi_coex_resolve_mode(hasExplicitCoex, explicitCoex);

    uint32_t explicitBand = 0u;
    const int hasExplicitBand =
        PE_parse_boot_argn("tb376fc-wifi-band", &explicitBand, sizeof(explicitBand)) ? 1 : 0;
    const uint32_t wifiBandMode = tb376fc_wifi_band_resolve_mode(hasExplicitBand, explicitBand);

    tlen = tb376fc_wifi_build_wmi_coex_multi_config_default(gWmi.htc_wmi_ep, 0u, txPkt, sizeof(txPkt));
    if (tlen > 0u && htcSendWmi(txPkt, tlen)) {
        IOLog("[tb376fc-wifi] WMI_COEX_MULTI_CONFIG sent vdev=0 n=%u btc=0(TDD) coex=%u band=%u len=%lu\n",
              TB376FC_WIFI_WMI_COEX_DEFAULT_COUNT, wifiCoexMode, wifiBandMode,
              static_cast<unsigned long>(tlen));
        drainWmiMs(20u);
    } else {
        IOLog("[tb376fc-wifi] WMI_COEX_MULTI_CONFIG send FAIL coex=%u band=%u len=%lu cred=%u\n",
              wifiCoexMode, wifiBandMode, static_cast<unsigned long>(tlen), wmiTxCredits);
    }

    if (wifiCoexMode >= TB376FC_WIFI_COEX_MODE_BLE_NSS) {
        /* coex=2|3: WMI_COEX_CONFIG type=0x30 (BLE_SCAN_POLICY=1, wpss 0xc01ce8f4 -> 0xc01d95b0) */
        tlen = tb376fc_wifi_build_wmi_coex_config_cmd(
            gWmi.htc_wmi_ep, 0u, TB376FC_WIFI_WMI_COEX_TYPE_BLE_SCAN_POLICY,
            TB376FC_WIFI_WMI_COEX_BLE_SCAN_POLICY_WLAN_PRIO, 0u, txPkt, sizeof(txPkt));
        const bool ok = (tlen > 0u && htcSendWmi(txPkt, tlen));
        IOLog("[tb376fc-wifi] WMI_COEX_CONFIG coex=%u type=0x30 val=1 ok=%u len=%lu\n",
              wifiCoexMode, ok ? 1u : 0u, static_cast<unsigned long>(tlen));
        if (ok) drainWmiMs(20u);
    }
    if (wifiCoexMode == TB376FC_WIFI_COEX_MODE_DUTY_BLE_NSS) {
        /* coex=3: type=0x0e BTC_DUTY_CYCLE (100000us/20000us) + type=0x17 TIME_SHARE (80ms/20ms) */
        tlen = tb376fc_wifi_build_wmi_coex_config_cmd(
            gWmi.htc_wmi_ep, 0u, TB376FC_WIFI_WMI_COEX_TYPE_BTC_DUTY_CYCLE,
            TB376FC_WIFI_WMI_COEX_DUTY_PERIOD_US, TB376FC_WIFI_WMI_COEX_DUTY_BT_US,
            txPkt, sizeof(txPkt));
        const bool ok1 = (tlen > 0u && htcSendWmi(txPkt, tlen));
        if (ok1) drainWmiMs(20u);
        tlen = tb376fc_wifi_build_wmi_coex_config_cmd(
            gWmi.htc_wmi_ep, 0u, TB376FC_WIFI_WMI_COEX_TYPE_TIME_SHARE,
            TB376FC_WIFI_WMI_COEX_TIME_SHARE_WLAN_MS, TB376FC_WIFI_WMI_COEX_TIME_SHARE_BT_MS,
            txPkt, sizeof(txPkt));
        const bool ok2 = (tlen > 0u && htcSendWmi(txPkt, tlen));
        if (ok2) drainWmiMs(20u);
        IOLog("[tb376fc-wifi] WMI_COEX_CONFIG coex=3 t0e=%u/%u ok1=%u t17=%u/%u ok2=%u\n",
              TB376FC_WIFI_WMI_COEX_DUTY_PERIOD_US, TB376FC_WIFI_WMI_COEX_DUTY_BT_US,
              ok1 ? 1u : 0u, TB376FC_WIFI_WMI_COEX_TIME_SHARE_WLAN_MS,
              TB376FC_WIFI_WMI_COEX_TIME_SHARE_BT_MS, ok2 ? 1u : 0u);
    }

    static const struct { uint32_t id; uint32_t val; } kVdevParams[] = {
        { 0x0030u, 1u },
        { 0x0081u, 1u },
        { 0x002cu, 0x21u },
        { 0x00beu, 4u }
    };
    for (size_t i = 0u; i < sizeof(kVdevParams) / sizeof(kVdevParams[0]); ++i) {
        tlen = tb376fc_wifi_wmi_build_vdev_set_param_cmd(
            gWmi.htc_wmi_ep, 0u, kVdevParams[i].id, kVdevParams[i].val, txPkt, sizeof(txPkt));
        if (tlen > 0u && htcSendWmi(txPkt, tlen)) {
            drainWmiMs(15u);
        }
    }
    /* Brief 60ms settle so wal_pm_arbiter completes idle STA transition before START_SCAN */
    drainWmiMs(60u);

    /* Always run initial 26-ch sweep as pure passive Beacon scan (IDLE_PS=1 safe, 0 ProbeReq TX) */
    tlen = tb376fc_wifi_wmi_build_start_scan_cmd(
        gWmi.htc_wmi_ep, 0u, 0xa001u, gWmi.sta_mac, freqs, nFreqs, nullptr, 0u,
        txPkt, sizeof(txPkt));
    if (tlen == 0u || !htcSendWmi(txPkt, tlen)) {
        return TB376FC_WIFI_ERR_WMI;
    }
    IOLog("[tb376fc-wifi] WMI_START_SCAN_CMDID sent (%u 2.4G/5G channels, passive=1, len=%lu) — listening for Beacons...\n",
          nFreqs, static_cast<unsigned long>(tlen));

    /* Harvest WMI_MGMT_RX_EVENTID up to natural scan completion (12.0s budget so dn=1 before assoc) */
    for (uint32_t ms = 0u; ms < 12000u; ++ms) {
        pollCtrlAndWmi(0u);
        if ((ms & 31u) == 0u && checkWpssFatal("scan")) {
            break;
        }
        if (gScanTbl.scan_completed && ms >= 400u) {
            /* Drain any trailing queued MGMT_RX events */
            for (uint32_t d = 0u; d < 25u; ++d) {
                pollCtrlAndWmi(0u);
                IODelay(250u);
            }
            break;
        }
        IOSleep(1);
    }
    (void)checkWpssFatal("scan_done");
    IOLog("[tb376fc-wifi] scan_done ev=%u st=%u dn=%u mgmt=%u bcn=%u prb=%u drop=%u aps=%u cred=%u\n",
          gScanTbl.scan_events_seen, gScanTbl.scan_started ? 1u : 0u, gScanTbl.scan_completed ? 1u : 0u,
          gScanTbl.mgmt_rx_frames, gScanTbl.beacons_parsed, gScanTbl.probe_resps_parsed,
          gScanTbl.malformed_dropped, gScanTbl.count, wmiTxCredits);
    if (gScanTbl.count == 0u) {
        dumpCeState("scan 0 APs");
    }
    /* Disable IMPS right after initial scan completes when staying live so WCN7750 stays awake */
    if (!wpssFatalSeen && (getWifiSettingsEnabled() != 0u || gAssoc.target_ssid_len > 0u)) {
        const size_t ipsLen = tb376fc_wifi_wmi_build_pdev_set_param_cmd(
            gWmi.htc_wmi_ep, 0u, TB376FC_WCN_PDEV_PARAM_IDLE_PS_CONFIG, 0u, txPkt, sizeof(txPkt));
        if (ipsLen > 0u && htcSendWmi(txPkt, ipsLen)) {
            drainWmiMs(40u);
            idlePsDisabled = true;
        }
        const size_t psLen = tb376fc_wcn_wmi_sta_ps_mode(gWmi.htc_wmi_ep, 0u, 0u, txPkt, sizeof(txPkt));
        if (psLen > 0u && htcSendWmi(txPkt, psLen)) {
            drainWmiMs(20u);
        }
    }

    lockStateSpin();
    tb376fc_wifi_scan_table_sort(&gScanTbl);
    __atomic_store_n(&tb376fc_wifi_scan_ap_count, gScanTbl.count, __ATOMIC_RELEASE);
    gFormattedScanLen = tb376fc_wifi_scan_table_format(
        &gScanTbl, gFormattedScanBuf, sizeof(gFormattedScanBuf));
    unlockStateSpin();

    /* Emit every [tb376fc-wifi-scan] line cleanly to boot.log via IOLog */
    size_t ls = 0u;
    while (ls < gFormattedScanLen) {
        char lineBuf[256];
        size_t le = ls;
        while (le < gFormattedScanLen && gFormattedScanBuf[le] != '\n') ++le;
        const size_t llen = (le - ls < sizeof(lineBuf) - 2u) ? (le - ls) : (sizeof(lineBuf) - 2u);
        wcnCopy(lineBuf, gFormattedScanBuf + ls, llen);
        lineBuf[llen] = '\n';
        lineBuf[llen + 1u] = '\0';
        IOLog("%s", lineBuf);
        ls = (le < gFormattedScanLen) ? (le + 1u) : le;
    }

    /* Live Hardware Association, WPA2-PSK 4-Way Handshake & Data Plane Helpers */
    auto sendWmiBuf = [&](const uint8_t *pkt, size_t len) -> bool {
        if (!pkt || len == 0u || len > sizeof(txPkt)) return false;
        wcnCopy(txPkt, pkt, len);
        return htcSendWmi(txPkt, len);
    };
    auto sendMgmtFrame = [&](const uint8_t *frame, size_t len, uint32_t freq_mhz) -> uint32_t {
        if (!gDp.initialized || !frame || len == 0u || len > kWifiBufStride) return 0u;
        const uint32_t slot = (gDp.mgmt_next_slot++) % kWifiMgmtTxBufCount;
        uint8_t *dstVa = gDp.mgmt_tx_va + static_cast<size_t>(slot) * kWifiBufStride;
        const uint64_t dstIova = gDp.mgmt_tx_iova + static_cast<uint64_t>(slot) * kWifiBufStride;
        wcnCopy(dstVa, frame, len);
        wcnCacheCleanInv(dstVa, len);
        const uint32_t descId = ++gWifiAssoc.mgmt_desc_seq;
        const size_t ml = tb376fc_wcn_wmi_mgmt_tx_send(
            gWmi.htc_wmi_ep, 0u, descId, freq_mhz, dstIova, frame, len, txPkt, sizeof(txPkt));
        if (ml == 0u || !htcSendWmi(txPkt, ml)) return 0u;
        return descId;
    };
    auto dpPumpOnce = [&](uint32_t *out_eapol_act) -> uint32_t {
        uint32_t work = 0u;
        work += dpReapTxComp(bar_va);
        work += dpReapRxRing(bar_va, &gDp.reo2sw1, false, sendWmiBuf, drainWmiMs, out_eapol_act);
        work += dpReapRxRing(bar_va, &gDp.reo_exc, false, sendWmiBuf, drainWmiMs, out_eapol_act);
        work += dpReapRxRing(bar_va, &gDp.wbm2sw3, true, sendWmiBuf, drainWmiMs, out_eapol_act);
        if (__atomic_load_n(&gWifiAssoc.authorized, __ATOMIC_ACQUIRE) != 0u) {
            static uint8_t en1TxTmp[kWifiEn1MaxFrame];
            size_t flen = 0u;
            for (uint32_t b = 0u; b < 32u && dpHasFreeTxSlot() &&
                                  en1TxQueuePop(en1TxTmp, sizeof(en1TxTmp), &flen); ++b) {
                if (dpSendEthFrame(bar_va, en1TxTmp, flen, 0u) != 0u) ++work;
            }
        }
        return work;
    };
    auto teardownLiveAssoc = [&](bool post_events) {
        /* Exact stock qca_cld3_wcn7750.ko STA disconnect sequence
         * (wma_delete_bss @ 0x3ac268 -> __wma_handle_vdev_stop_rsp @ 0x3a5660 ->
         *  wma_remove_peer @ 0x3a3894 -> wma_peer_delete_handler @ 0x3a7904):
         *   1) Gate host TX & force FW out of STA PS (WMI 0x9001=0)
         *   2) Drain in-flight data TX completions
         *   3) Send Deauth & await WMI_MGMT_TX_COMP (drains num_of_local_frames_pending)
         *   4) WMI_VDEV_STOP (0x5006) -> await WMI_VDEV_STOPPED (0x5002)
         *   5) WMI_PEER_FLUSH_TIDS (0x6003, 0xfffdffff) -> WMI_PEER_DELETE (0x6002)
         *      -> await WMI_PEER_DELETE_RESP (0x6007) [prevents wal_monitor.c:1234 assert!]
         *   6) WMI_VDEV_DOWN (0x5007) LAST */
        __atomic_store_n(&gWifiAssoc.authorized, 0u, __ATOMIC_RELEASE);
        tb376fc_wifi_4way_zero(&gWifiAssoc.fourway);
        const bool wasConnected = gWifiAssoc.connected;
        const bool vdevWasStarted = gWifiAssoc.vdev_started;
        const bool apInitiatedDeauth = gWifiAssoc.deauth_rx_seen;
        const bool bmissTriggered = gWifiAssoc.bmiss_disconnect_seen;
        const uint16_t rxDeauthReason = gWifiAssoc.deauth_rx_reason;
        const bool psWasActive = (gWifiPsRt.ps.wmi_ps_active != 0u);
        uint8_t prevBssid[6];
        wcnCopy(prevBssid, gWifiAssoc.bssid, 6u);
        gWifiAssoc.connected = false;
        gWifiAssoc.deauth_rx_seen = false;
        gWifiAssoc.bmiss_disconnect_seen = false;
        gWifiAssoc.deauth_rx_reason = 0u;
        tb376fc_wifi_ps_bmiss_init(&bmissSt);
        gWifiAssoc.dhcp_ip_logged = false;
        gWifiAssoc.bss_ast_idx = 0u;
        gWifiAssoc.bss_ast_hash = 0u;
        lastProbeLaunchMs = 0ull;
        tb376fc_wifi_reset_probe_state();
        en1TxQueueFlush();
        recordWifiDiag(
            TB376FC_WIFI_DIAG_EVT_TEARDOWN,
            static_cast<uint8_t>(gWifiPsRt.ps.fsm_state),
            static_cast<uint8_t>(gWifiPsRt.ps.fsm_state),
            (wasConnected ? 1u : 0u) | (vdevWasStarted ? 2u : 0u) | (bmissTriggered ? 4u : 0u),
            (apInitiatedDeauth ? 0x10000u : 0u) | (bmissTriggered ? 0x20000u : 0u) | rxDeauthReason);

        (void)checkWpssFatal("teardown");
        Tb376fcWifiTeardownPlan tdPlan;
        tb376fc_wifi_ps_plan_teardown(
            wasConnected, gWifiAssoc.peer_created, wpssFatalSeen,
            apInitiatedDeauth, rxDeauthReason, bmissTriggered, &tdPlan);
        if (!wpssFatalSeen && ensureSocAwake()) {
            if (wasConnected || psWasActive) {
                const size_t psl = tb376fc_wifi_ps_build_wmi_mode(
                    gWmi.htc_wmi_ep, 0u, TB376FC_WIFI_PS_WMI_MODE_DISABLED, txPkt, sizeof(txPkt));
                if (psl > 0u && htcSendWmi(txPkt, psl)) {
                    drainWmiMs(15u);
                }
            }
        }
        tb376fc_wifi_ps_on_disconnect(&gWifiPsRt.ps);

        if (!wpssFatalSeen && gDp.initialized) {
            for (uint32_t ms = 0u; ms < 80u; ++ms) {
                pollCtrlAndWmi(0u);
                (void)dpPumpOnce(nullptr);
                if (__atomic_load_n(&gDp.tx_submitted, __ATOMIC_RELAXED) <=
                    __atomic_load_n(&gDp.tx_completed, __ATOMIC_RELAXED)) {
                    break;
                }
                if ((ms & 15u) == 15u && checkWpssFatal("td_tx")) break;
                IOSleep(1);
            }
        }

        if (tdPlan.send_ota_deauth && !wpssFatalSeen) {
            uint8_t deauth[32];
            const size_t dl = tb376fc_wifi_build_deauth(
                gWmi.sta_mac, prevBssid, 3u, ++gWifiAssoc.seq_num, deauth, sizeof(deauth));
            if (dl > 0u) {
                const uint32_t deauthDesc = sendMgmtFrame(deauth, dl, gWifiAssoc.freq_mhz);
                if (deauthDesc != 0u) {
                    for (uint32_t ms = 0u; ms < 150u; ++ms) {
                        pollCtrlAndWmi(0u);
                        (void)dpPumpOnce(nullptr);
                        if (gWifiAssoc.mgmt_comp_desc == deauthDesc || wpssFatalSeen) break;
                        if ((ms & 31u) == 31u && checkWpssFatal("td_deauth")) break;
                        IOSleep(1);
                    }
                }
            }
        }

        if (gWifiAssoc.vdev_started) {
            if (!wpssFatalSeen) {
                gWifiAssoc.vdev_stopped_seen = false;
                const size_t sl = tb376fc_wcn_wmi_vdev_stop(gWmi.htc_wmi_ep, 0u, txPkt, sizeof(txPkt));
                if (sl > 0u && htcSendWmi(txPkt, sl)) {
                    for (uint32_t ms = 0u; ms < 1000u; ++ms) {
                        pollCtrlAndWmi(0u);
                        (void)dpPumpOnce(nullptr);
                        if (gWifiAssoc.vdev_stopped_seen || wpssFatalSeen) break;
                        if ((ms & 31u) == 31u && checkWpssFatal("td_vstop")) break;
                        IOSleep(1);
                    }
                }
            }
            gWifiAssoc.vdev_started = false;
        }

        if (gWifiAssoc.peer_created) {
            if (!wpssFatalSeen) {
                const size_t fl = tb376fc_wifi_ps_build_wmi_peer_flush_tids(
                    gWmi.htc_wmi_ep, 0u, prevBssid, TB376FC_WIFI_PS_WMI_PEER_FLUSH_ALL_TIDS,
                    txPkt, sizeof(txPkt));
                if (fl > 0u && htcSendWmi(txPkt, fl)) {
                    for (uint32_t ms = 0u; ms < 25u; ++ms) {
                        pollCtrlAndWmi(0u);
                        (void)dpPumpOnce(nullptr);
                        IOSleep(1);
                    }
                }
                gWifiAssoc.peer_delete_resp_seen = false;
                const size_t pl = tb376fc_wcn_wmi_peer_delete(gWmi.htc_wmi_ep, 0u, prevBssid, txPkt, sizeof(txPkt));
                if (pl > 0u && htcSendWmi(txPkt, pl)) {
                    for (uint32_t ms = 0u; ms < 2000u; ++ms) {
                        pollCtrlAndWmi(0u);
                        (void)dpPumpOnce(nullptr);
                        if (gWifiAssoc.peer_delete_resp_seen || wpssFatalSeen) break;
                        if ((ms & 31u) == 31u && checkWpssFatal("td_pdel")) break;
                        IOSleep(1);
                    }
                }
                if (!gWifiAssoc.peer_delete_resp_seen && !wpssFatalSeen) {
                    IOLog("[tb376fc-wifi] PEER_DELETE_RESP timeout vstop=%u cred=%u\n",
                          gWifiAssoc.vdev_stopped_seen ? 1u : 0u, wmiTxCredits);
                }
            }
            gWifiAssoc.peer_created = false;
        }

        if ((wasConnected || vdevWasStarted) && !wpssFatalSeen) {
            const size_t wl = tb376fc_wcn_wmi_vdev_down(gWmi.htc_wmi_ep, 0u, txPkt, sizeof(txPkt));
            if (wl > 0u && htcSendWmi(txPkt, wl)) {
                drainWmiMs(20u);
            }
        }
        if (gDp.initialized) {
            if (!wpssFatalSeen) {
                for (uint32_t ms = 0u; ms < 20u; ++ms) {
                    const uint32_t reaped = dpReapTxComp(bar_va);
                    if (__atomic_load_n(&gDp.tx_completed, __ATOMIC_ACQUIRE) >=
                        __atomic_load_n(&gDp.tx_submitted, __ATOMIC_ACQUIRE) &&
                        reaped == 0u) {
                        break;
                    }
                    IOSleep(1);
                }
            }
            const uint64_t txSubNow = __atomic_load_n(&gDp.tx_submitted, __ATOMIC_ACQUIRE);
            const uint64_t txCompBefore = __atomic_load_n(&gDp.tx_completed, __ATOMIC_ACQUIRE);
            uint64_t txCompNow = txCompBefore;
            const uint32_t clearedSlots = tb376fc_wifi_dp_tx_reconcile_teardown(
                gDp.tx_in_flight, kWifiTxBufCount, txSubNow, &txCompNow);
            __atomic_store_n(&gDp.tx_completed, txCompNow, __ATOMIC_RELEASE);
            if (clearedSlots > 0u || txCompNow > txCompBefore) {
                IOLog("[tb376fc-wifi-dp] teardown reconciled slots=%u comp=%llu->%llu sub=%llu\n",
                      clearedSlots,
                      static_cast<unsigned long long>(txCompBefore),
                      static_cast<unsigned long long>(txCompNow),
                      static_cast<unsigned long long>(txSubNow));
            }
        }
        gAssoc.state = TB376FC_WIFI_ASSOC_IDLE;
        if (tdPlan.evict_scan_bssid) {
            const uint32_t evicted = evictBssidFromScanTbl(prevBssid);
            syncScanTblToA11(nullptr, false);
            IOLog("[tb376fc-wifi-dp] bmiss teardown evict=%u aps=%u rsn=%u\n",
                  evicted, gScanTbl.count, tdPlan.link_down_reason);
        }
        if (post_events) {
            const uint32_t effReason = tdPlan.link_down_reason;
            markDisconnectedToA11(tdPlan.post_deauth_event, effReason, prevBssid);
            if (getWifiSettingsEnabled() != 0u) {
                tb376fc_wifi_iokit_update_state(isA11PowerOn(), 0u);
                if (tdPlan.post_deauth_event) {
                    /* Verified 24A446 IO80211.framework 0x28633ce48: 8 B {s32 status, s32 reason} */
                    uint8_t deauthEv[TB376FC_A11_DEAUTH_EVENT_BYTES];
                    wrLe32(deauthEv + 0u, 0u);
                    wrLe32(deauthEv + 4u, effReason);
                    postWifiKevEvent(TB376FC_A11_M_DEAUTH_RECEIVED, deauthEv, sizeof(deauthEv));
                }
                uint8_t linkDown[TB376FC_A11_LINK_CHANGED_BYTES];
                tb376fc_wifi_a11_encode_link_changed(1u, -90, -95, effReason, linkDown);
                postWifiKevEvent(TB376FC_A11_M_LINK_CHANGED, linkDown, sizeof(linkDown));
                postWifiKevEvent(TB376FC_A11_M_SSID_CHANGED, nullptr, 0u);
                postWifiKevEvent(TB376FC_A11_M_BSSID_CHANGED, nullptr, 0u);
            }
            if (ifnet_t en1 = getWifiEn1Ifp()) {
                (void)dlil_post_msg(en1, KEV_DL_SUBCLASS, KEV_DL_LINK_OFF, nullptr, 0u, FALSE);
            }
        }
    };

    uint32_t nextScanId = 0xa002u;
    auto runLivePassiveScan = [&](uint32_t max_ms, bool abort_on_sleep) -> bool {
        setHwScanInFlight(true);
        gScanTbl.scan_started = false;
        gScanTbl.scan_completed = false;
        bool aborted = false;
        const uint32_t scanIdUsed = nextScanId++;
        recordWifiDiag(
            TB376FC_WIFI_DIAG_EVT_SCAN_START,
            static_cast<uint8_t>(gWifiPsRt.ps.fsm_state),
            static_cast<uint8_t>(gWifiPsRt.ps.fsm_state),
            scanIdUsed, gWifiAssoc.connected ? 1u : 0u);
        const size_t sl = tb376fc_wifi_wmi_build_start_scan_cmd(
            gWmi.htc_wmi_ep, 0u, scanIdUsed, gWmi.sta_mac,
            freqs, nFreqs, nullptr, 0u, txPkt, sizeof(txPkt));
        if (sl > 0u && htcSendWmi(txPkt, sl)) {
            for (uint32_t ms = 0u; ms < max_ms; ++ms) {
                if ((ms & 31u) == 0u && checkWpssFatal("bg_scan")) {
                    aborted = true;
                    break;
                }
                pollCtrlAndWmi(0u);
                (void)dpPumpOnce(nullptr);
                servicePendingWifiEventsNoHw(true);
                if (gScanTbl.scan_completed && ms >= 300u) {
                    for (uint32_t d = 0u; d < 16u; ++d) {
                        pollCtrlAndWmi(0u);
                        IODelay(200u);
                    }
                    break;
                }
                if (abort_on_sleep) {
                    const uint32_t pOn = (&tb376fc_display_panel_powered != nullptr)
                        ? ((__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0u) ? 1u : 0u)
                        : 1u;
                    const uint32_t s2 = (&tb376fc_s2idle_current_state != nullptr)
                        ? __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE)
                        : 0u;
                    if (tb376fc_wifi_ps_should_abort_bg_scan(
                            gWifiPsRt.ps.mode, pOn, s2, isA11PowerOn() != 0u, hasUrgentWifiCtrlCmd())) {
                        aborted = true;
                        recordWifiDiag(
                            TB376FC_WIFI_DIAG_EVT_SCAN_ABORT,
                            static_cast<uint8_t>(gWifiPsRt.ps.fsm_state),
                            static_cast<uint8_t>(gWifiPsRt.ps.fsm_state),
                            scanIdUsed, (pOn << 8) | (s2 & 0xffu));
                        const size_t stopLen = tb376fc_wcn_wmi_stop_scan(
                            gWmi.htc_wmi_ep, 0u, 2u, txPkt, sizeof(txPkt));
                        if (stopLen > 0u && htcSendWmi(txPkt, stopLen)) {
                            waitCondMs(800u, 0u, [&]() { return gScanTbl.scan_completed || checkWpssFatal("stop_scan"); });
                        }
                        gScanTbl.scan_completed = true;
                        break;
                    }
                }
                IOSleep(1);
            }
            if (!aborted) {
                gScanTbl.scan_completed = true;
                lockStateSpin();
                tb376fc_wifi_scan_table_sort(&gScanTbl);
                gFormattedScanLen = 0u;
                __atomic_store_n(&tb376fc_wifi_scan_ap_count, gScanTbl.count, __ATOMIC_RELEASE);
                unlockStateSpin();
                syncScanTblToA11(nullptr, true);
                dropStaleBgHwScanReq();
            }
        } else {
            gScanTbl.scan_completed = true;
        }
        setHwScanInFlight(false);
        return aborted;
    };

    auto executeLiveAssoc = [&](const uint8_t *req_ssid, uint8_t req_ssid_len, const uint8_t req_bssid[6],
                                const uint8_t *req_pmk, uint32_t req_pmk_len,
                                const char *req_pass, uint32_t req_pass_len) -> bool {
        char ssidLog[36];
        wcnZero(ssidLog, sizeof(ssidLog));
        const uint8_t logLen = (req_ssid_len <= 32u) ? req_ssid_len : 32u;
        if (req_ssid && logLen > 0u) wcnCopy(ssidLog, req_ssid, logLen);
        const bool fatalNow = checkWpssFatal("assoc_start");
        if (!fatalNow || tb376fc_wifi_ps_allow_fatal_log(wifiNowMs(), &lastFatalAssocLogMs)) {
            IOLog("[tb376fc-wifi] ASSOCIATE start ssid=\"%s\" pmk_len=%u pass_len=%u dp=%u\n",
                  ssidLog, req_pmk_len, req_pass_len, gDp.initialized ? 1u : 0u);
        }
        if (!gDp.initialized || (!req_ssid && !req_bssid) || fatalNow) {
            commitAssocFailToA11(TB376FC_A11_ASSOC_RES_UNSPEC_FAIL, 1u);
            return false;
        }
        /* 0) Stop active scan only if still running + tear down any old association */
        assocVerbose = true;
        assocRxDiagBudget = 32u;
        if (!gScanTbl.scan_completed) {
            const size_t stopLen = tb376fc_wcn_wmi_stop_scan(gWmi.htc_wmi_ep, 0u, 2u, txPkt, sizeof(txPkt));
            if (stopLen > 0u && htcSendWmi(txPkt, stopLen)) {
                waitCondMs(800u, 0u, [&]() { return gScanTbl.scan_completed || checkWpssFatal("assoc_stop_scan"); });
            }
        }
        teardownLiveAssoc(false);

        /* 1) Lookup target AP in scan cache (rescan once if missing):
         *    - Explicit BSSID always matches exact BSSID first.
         *    - SSID-only join uses dual-band preference (default: prefer 5 GHz within +10 dB when
         *      rssi_5g >= -70 dBm; override via tb376fc-wifi-band=2|5). */
        const bool hasReqBssid = req_bssid && ((req_bssid[0] | req_bssid[1] | req_bssid[2] |
                                                req_bssid[3] | req_bssid[4] | req_bssid[5]) != 0u);
        Tb376fcWifiApEntry ap;
        bool foundAp = false;
        for (uint32_t attempt = 0u; attempt < 2u && !foundAp; ++attempt) {
            if (attempt == 1u) (void)runLivePassiveScan(4500u, false);
            lockStateSpin();
            if (hasReqBssid) {
                for (uint32_t i = 0u; i < gScanTbl.count; ++i) {
                    const Tb376fcWifiApEntry *c = &gScanTbl.aps[i];
                    if (wcnCmp(c->bssid, req_bssid, 6u) == 0) {
                        wcnCopy(&ap, c, sizeof(ap));
                        foundAp = true;
                        break;
                    }
                }
            }
            if (!foundAp && (!hasReqBssid || attempt == 1u) && req_ssid_len > 0u) {
                Tb376fcWifiBandPicker picker;
                tb376fc_wifi_band_picker_init(&picker);
                for (uint32_t i = 0u; i < gScanTbl.count; ++i) {
                    const Tb376fcWifiApEntry *c = &gScanTbl.aps[i];
                    if (c->ssid_len == req_ssid_len &&
                        wcnCmp(c->ssid_raw, req_ssid, req_ssid_len) == 0) {
                        tb376fc_wifi_band_picker_consider(&picker, i, c->freq_mhz, c->rssi_dbm);
                    }
                }
                const bool deferForBandLock =
                    (attempt == 0u) && !hasReqBssid &&
                    tb376fc_wifi_band_picker_needs_rescan(&picker, wifiBandMode);
                if (!deferForBandLock) {
                    const uint32_t bestIdx = tb376fc_wifi_band_picker_finish(&picker, wifiBandMode);
                    if (bestIdx < gScanTbl.count) {
                        wcnCopy(&ap, &gScanTbl.aps[bestIdx], sizeof(ap));
                        foundAp = true;
                    }
                }
            }
            unlockStateSpin();
        }
        if (!foundAp) {
            assocVerbose = false;
            IOLog("[tb376fc-wifi] ASSOCIATE AP \"%s\" not found in %u scan entries\n", ssidLog, gScanTbl.count);
            commitAssocFailToA11(TB376FC_A11_ASSOC_RES_TIMEOUT, 1u);
            return false;
        }
        IOLog("[tb376fc-wifi] AP pick band=%u ch=%u freq=%u rssi=%d bssid=%02x:%02x:%02x:%02x:%02x:%02x\n",
              wifiBandMode, ap.channel, ap.freq_mhz, static_cast<int>(ap.rssi_dbm),
              ap.bssid[0], ap.bssid[1], ap.bssid[2], ap.bssid[3], ap.bssid[4], ap.bssid[5]);

        /* 2) Ensure IMPS disabled + set Eth-II encap/decap */
        size_t cl = 0u;
        if (!idlePsDisabled) {
            cl = tb376fc_wifi_wmi_build_pdev_set_param_cmd(
                gWmi.htc_wmi_ep, 0u, TB376FC_WCN_PDEV_PARAM_IDLE_PS_CONFIG, 0u, txPkt, sizeof(txPkt));
            if (cl > 0u) { (void)htcSendWmi(txPkt, cl); drainWmiMs(60u); idlePsDisabled = true; }
            cl = tb376fc_wcn_wmi_sta_ps_mode(gWmi.htc_wmi_ep, 0u, 0u, txPkt, sizeof(txPkt));
            if (cl > 0u) { (void)htcSendWmi(txPkt, cl); drainWmiMs(25u); }
        }
        cl = tb376fc_wifi_wmi_build_vdev_set_param_cmd(
            gWmi.htc_wmi_ep, 0u, TB376FC_WCN_VDEV_PARAM_TX_ENCAP_TYPE, TB376FC_WCN_PKT_TYPE_ETHERNET, txPkt, sizeof(txPkt));
        if (cl > 0u) { (void)htcSendWmi(txPkt, cl); drainWmiMs(15u); }
        cl = tb376fc_wifi_wmi_build_vdev_set_param_cmd(
            gWmi.htc_wmi_ep, 0u, TB376FC_WCN_VDEV_PARAM_RX_DECAP_TYPE, TB376FC_WCN_PKT_TYPE_ETHERNET, txPkt, sizeof(txPkt));
        if (cl > 0u) { (void)htcSendWmi(txPkt, cl); drainWmiMs(15u); }
        cl = tb376fc_wifi_wmi_build_vdev_set_param_cmd(
            gWmi.htc_wmi_ep, 0u, TB376FC_WCN_VDEV_PARAM_DROP_UNENCRY, 0u, txPkt, sizeof(txPkt));
        if (cl > 0u) { (void)htcSendWmi(txPkt, cl); drainWmiMs(15u); }

        const bool isWpa2 = (ap.security == TB376FC_WIFI_SEC_WPA2_PSK ||
                             ap.security == TB376FC_WIFI_SEC_WPA2_WPA3 ||
                             ap.rsn_ie_len >= 20u);
        uint8_t pmk[32];
        wcnZero(pmk, sizeof(pmk));
        if (isWpa2) {
            if (req_pmk && req_pmk_len == 32u) {
                wcnCopy(pmk, req_pmk, 32u);
            } else if (req_pass && req_pass_len >= 8u && req_pass_len <= 63u) {
                (void)tb376fc_wifi_wpa2_derive_pmk(
                    req_pass, req_pass_len, ap.ssid_raw, ap.ssid_len, pmk);
            } else {
                assocVerbose = false;
                IOLog("[tb376fc-wifi] ASSOCIATE missing PMK/passphrase for WPA2 \"%s\"\n", ssidLog);
                commitAssocFailToA11(TB376FC_A11_ASSOC_RES_UNSPEC_FAIL, 1u);
                return false;
            }
        }
        uint8_t staRsnIe[128];
        uint8_t staRsnLen = 0u;
        if (isWpa2) {
            staRsnLen = static_cast<uint8_t>(
                tb376fc_wifi_build_wpa2_rsn_ie(ap.rsn_ie, ap.rsn_ie_len, staRsnIe));
        }

        wcnCopy(gWifiAssoc.bssid, ap.bssid, 6u);
        wcnZero(gWifiAssoc.ssid, sizeof(gWifiAssoc.ssid));
        if (ap.ssid_len > 0u) wcnCopy(gWifiAssoc.ssid, ap.ssid_raw, ap.ssid_len);
        gWifiAssoc.ssid_len = ap.ssid_len;
        gWifiAssoc.freq_mhz = ap.freq_mhz;
        gWifiAssoc.channel = ap.channel;
        gWifiAssoc.band_5ghz = ap.band_5ghz;
        gWifiAssoc.rssi_dbm = ap.rssi_dbm;
        gWifiAssoc.ap_capab = ap.capab_info;
        gWifiAssoc.is_wpa2 = isWpa2;
        gWifiAssoc.pmf_en = ap.pmf_required;
        wcnCopy(gWifiAssoc.rsn_ie, staRsnIe, staRsnLen);
        gWifiAssoc.rsn_ie_len = staRsnLen;
        gDpRxDiagBudget = 16u;
        gDpTxDiagBudget = 12u;
        gDpTxcDiagBudget = 12u;

        /* 3) WMI_PEER_CREATE BEFORE WMI_VDEV_START (exact qca_cld3_wcn7750.ko wma_add_bss_peer_sta /
         *    wma_pre_vdev_start_setup STA sequence!) */
        cl = tb376fc_wcn_wmi_peer_create(gWmi.htc_wmi_ep, 0u, ap.bssid, 0u, txPkt, sizeof(txPkt));
        if (cl == 0u || !htcSendWmi(txPkt, cl)) {
            wcnZero(pmk, sizeof(pmk));
            assocVerbose = false;
            commitAssocFailToA11(TB376FC_A11_ASSOC_RES_UNSPEC_FAIL, 1u);
            return false;
        }
        gWifiAssoc.peer_created = true;
        drainWmiMs(30u);

        /* 3b) Optional coex=1|2|3 pre-VDEV_START WMI_VDEV_SET_NSS_CHAIN_PARAMS (0x00005021: 2G 1x1 / 5G 2x2)
         *     matching stock qca_cld3_wcn7750.ko wma_vdev_pre_start @ 0x3a6f34. */
        if (wifiCoexMode >= TB376FC_WIFI_COEX_MODE_NSS_1X1) {
            cl = tb376fc_wifi_build_wmi_vdev_nss_chain_params_2g1x1(
                gWmi.htc_wmi_ep, 0u, txPkt, sizeof(txPkt));
            const bool nssOk = (cl > 0u && htcSendWmi(txPkt, cl));
            IOLog("[tb376fc-wifi] WMI_VDEV_NSS_CHAIN coex=%u post=0 2g=1x1 5g=2x2 ok=%u len=%lu\n",
                  wifiCoexMode, nssOk ? 1u : 0u, static_cast<unsigned long>(cl));
            if (nssOk) drainWmiMs(20u);
        }
        if (wifiCoexMode == TB376FC_WIFI_COEX_MODE_DUTY_BLE_NSS) {
            cl = tb376fc_wifi_build_wmi_coex_config_cmd(
                gWmi.htc_wmi_ep, 0u, TB376FC_WIFI_WMI_COEX_TYPE_BTC_DUTY_CYCLE,
                TB376FC_WIFI_WMI_COEX_DUTY_PERIOD_US, TB376FC_WIFI_WMI_COEX_DUTY_BT_US,
                txPkt, sizeof(txPkt));
            if (cl > 0u && htcSendWmi(txPkt, cl)) drainWmiMs(15u);
            cl = tb376fc_wifi_build_wmi_coex_config_cmd(
                gWmi.htc_wmi_ep, 0u, TB376FC_WIFI_WMI_COEX_TYPE_TIME_SHARE,
                TB376FC_WIFI_WMI_COEX_TIME_SHARE_WLAN_MS, TB376FC_WIFI_WMI_COEX_TIME_SHARE_BT_MS,
                txPkt, sizeof(txPkt));
            if (cl > 0u && htcSendWmi(txPkt, cl)) drainWmiMs(15u);
        }

        /* 4) WMI_VDEV_START -> wait VDEV_START_RESP */
        gWifiAssoc.vdev_start_resp_seen = false;
        gWifiAssoc.vdev_start_status = 0xffffffffu;
        cl = tb376fc_wcn_wmi_vdev_start(
            gWmi.htc_wmi_ep, 0u, ap.freq_mhz, ap.beacon_int_tu, 1u, gWifiAssoc.pmf_en,
            ap.ssid_raw, ap.ssid_len, txPkt, sizeof(txPkt));
        if (cl == 0u || !htcSendWmi(txPkt, cl)) {
            wcnZero(pmk, sizeof(pmk));
            teardownLiveAssoc(false);
            assocVerbose = false;
            commitAssocFailToA11(TB376FC_A11_ASSOC_RES_UNSPEC_FAIL, 1u);
            return false;
        }
        waitCondMs(2500u, 0u, [&]() { return gWifiAssoc.vdev_start_resp_seen; });
        if (!gWifiAssoc.vdev_start_resp_seen || gWifiAssoc.vdev_start_status != 0u) {
            IOLog("[tb376fc-wifi] VDEV_START failed seen=%u st=%u cred=%u freq=%u\n",
                  gWifiAssoc.vdev_start_resp_seen ? 1u : 0u, gWifiAssoc.vdev_start_status,
                  wmiTxCredits, ap.freq_mhz);
            dumpCeState("VDEV_START timeout");
            wcnZero(pmk, sizeof(pmk));
            teardownLiveAssoc(false);
            assocVerbose = false;
            commitAssocFailToA11(TB376FC_A11_ASSOC_RES_TIMEOUT, 1u);
            return false;
        }
        gWifiAssoc.vdev_started = true;

        /* 4b) Post-VDEV_START WMI_VDEV_SET_NSS_CHAIN_PARAMS (0x00005021):
         *     WPSS @ 0xc03ea920 checks bit 1 of vdev+0x1a (set by VDEV_START) before applying
         *     live HW chainmask via 0xc03f8000 + 0xc03ffc74 (overrides VDEV_START 2x2). */
        if (wifiCoexMode >= TB376FC_WIFI_COEX_MODE_NSS_1X1) {
            cl = tb376fc_wifi_build_wmi_vdev_nss_chain_params_2g1x1(
                gWmi.htc_wmi_ep, 0u, txPkt, sizeof(txPkt));
            const bool nssPostOk = (cl > 0u && htcSendWmi(txPkt, cl));
            IOLog("[tb376fc-wifi] WMI_VDEV_NSS_CHAIN coex=%u post=1 2g=1x1 5g=2x2 ok=%u freq=%u\n",
                  wifiCoexMode, nssPostOk ? 1u : 0u, ap.freq_mhz);
            if (nssPostOk) drainWmiMs(20u);
        }

        /* 5) IEEE 802.11 Open System AuthReq -> AuthResp */
        uint8_t mgmtBuf[256];
        gWifiAssoc.auth_resp_seen = false;
        gWifiAssoc.auth_resp_status = 0xffffu;
        for (uint32_t tries = 0u; tries < 3u && !gWifiAssoc.auth_resp_seen; ++tries) {
            const size_t al = tb376fc_wifi_build_auth_req(
                gWmi.sta_mac, ap.bssid, ++gWifiAssoc.seq_num, mgmtBuf, sizeof(mgmtBuf));
            (void)sendMgmtFrame(mgmtBuf, al, ap.freq_mhz);
            waitCondMs(600u, 0u, [&]() { return gWifiAssoc.auth_resp_seen; });
        }
        if (!gWifiAssoc.auth_resp_seen || gWifiAssoc.auth_resp_status != 0u) {
            IOLog("[tb376fc-wifi] 802.11 Auth failed seen=%u st=%u cred=%u\n",
                  gWifiAssoc.auth_resp_seen ? 1u : 0u, gWifiAssoc.auth_resp_status, wmiTxCredits);
            dumpCeState("Auth timeout");
            wcnZero(pmk, sizeof(pmk));
            teardownLiveAssoc(false);
            assocVerbose = false;
            commitAssocFailToA11(TB376FC_A11_ASSOC_RES_TIMEOUT, gWifiAssoc.auth_resp_status);
            return false;
        }

        /* 6) IEEE 802.11 AssocReq -> AssocResp */
        gWifiAssoc.assoc_resp_seen = false;
        gWifiAssoc.assoc_resp_status = 0xffffu;
        gWifiAssoc.assoc_aid = 0u;
        for (uint32_t tries = 0u; tries < 3u && !gWifiAssoc.assoc_resp_seen; ++tries) {
            const size_t asl = tb376fc_wifi_build_assoc_req(
                gWmi.sta_mac, ap.bssid, ap.ssid_raw, ap.ssid_len, ap.capab_info,
                ap.band_5ghz != 0u, isWpa2 ? staRsnIe : nullptr, isWpa2 ? staRsnLen : 0u,
                ++gWifiAssoc.seq_num, mgmtBuf, sizeof(mgmtBuf));
            (void)sendMgmtFrame(mgmtBuf, asl, ap.freq_mhz);
            waitCondMs(600u, 0u, [&]() { return gWifiAssoc.assoc_resp_seen; });
        }
        if (!gWifiAssoc.assoc_resp_seen || gWifiAssoc.assoc_resp_status != 0u) {
            IOLog("[tb376fc-wifi] 802.11 Assoc failed seen=%u st=%u cred=%u\n",
                  gWifiAssoc.assoc_resp_seen ? 1u : 0u, gWifiAssoc.assoc_resp_status, wmiTxCredits);
            dumpCeState("Assoc timeout");
            wcnZero(pmk, sizeof(pmk));
            teardownLiveAssoc(false);
            assocVerbose = false;
            commitAssocFailToA11(TB376FC_A11_ASSOC_RES_UNSPEC_FAIL, gWifiAssoc.assoc_resp_status);
            return false;
        }

        /* 7) WMI_PEER_ASSOC + WMI_VDEV_UP + DEFAULT_ROUTING(REO2SW1) */
        cl = tb376fc_wcn_wmi_peer_assoc(
            gWmi.htc_wmi_ep, 0u, ap.bssid, gWifiAssoc.assoc_aid, ap.capab_info,
            ap.band_5ghz != 0u, isWpa2, gWifiAssoc.pmf_en, txPkt, sizeof(txPkt));
        if (cl > 0u) { (void)htcSendWmi(txPkt, cl); drainWmiMs(30u); }
        cl = tb376fc_wcn_wmi_vdev_up(gWmi.htc_wmi_ep, 0u, gWifiAssoc.assoc_aid, ap.bssid, txPkt, sizeof(txPkt));
        if (cl > 0u) { (void)htcSendWmi(txPkt, cl); drainWmiMs(30u); }
        cl = tb376fc_wcn_wmi_peer_set_param(
            gWmi.htc_wmi_ep, 0u, ap.bssid, TB376FC_WCN_PEER_PARAM_DEFAULT_ROUTING, 3u, txPkt, sizeof(txPkt));
        if (cl > 0u) { (void)htcSendWmi(txPkt, cl); drainWmiMs(15u); }
        IOLog("[tb376fc-wifi] PEER_ASSOC ok VDEV_UP ok aid=%u ch=%u (%uMHz) wpa2=%u cred=%u\n",
              gWifiAssoc.assoc_aid, ap.channel, ap.freq_mhz, isWpa2 ? 1u : 0u, wmiTxCredits);

        /* 8) WPA2-PSK 4-Way Handshake over hardware Data Plane (SW2TCL1 / REO2SW1 + WBM2SW3) */
        if (isWpa2) {
            uint8_t snonceRand[32];
            uint64_t seedRand = wifiNowMs() ^ UINT64_C(0x7750a5a51337c0de);
            read_random(snonceRand, static_cast<u_int>(sizeof(snonceRand)));
            read_random(&seedRand, static_cast<u_int>(sizeof(seedRand)));
            tb376fc_wifi_4way_init(
                &gWifiAssoc.fourway, gWmi.sta_mac, ap.bssid, pmk, staRsnIe, staRsnLen, seedRand);
            tb376fc_wifi_4way_set_snonce(&gWifiAssoc.fourway, snonceRand);
            wcnZero(snonceRand, sizeof(snonceRand));
            wcnZero(pmk, sizeof(pmk));
            uint32_t eapolAct = 0u;
            gWifiAssoc.deauth_rx_seen = false;
            gWifiAssoc.bmiss_disconnect_seen = false;
            tb376fc_wifi_ps_bmiss_init(&bmissSt);
            for (uint32_t ms = 0u; ms < 6000u; ++ms) {
                pollCtrlAndWmi(0u);
                (void)dpPumpOnce(&eapolAct);
                if ((ms & 31u) == 0u && checkWpssFatal("4way")) break;
                if ((eapolAct & (TB376FC_EAPOL_ACT_COMPLETE | TB376FC_EAPOL_ACT_MIC_FAIL)) != 0u) break;
                if (gWifiAssoc.deauth_rx_seen) break;
                IOSleep(1);
            }
            if ((eapolAct & TB376FC_EAPOL_ACT_COMPLETE) == 0u) {
                const bool deauthSeen = gWifiAssoc.deauth_rx_seen;
                const uint16_t deauthReason = gWifiAssoc.deauth_rx_reason;
                IOLog("[tb376fc-wifi] WPA2 4-way failed act=0x%x st=%u m1=%u m3=%u deauth=%u rsn=%u reo=%llu wbm=%llu tx=%llu ack=%llu\n",
                      eapolAct, static_cast<uint32_t>(gWifiAssoc.fourway.state),
                      gWifiAssoc.fourway.m1_count, gWifiAssoc.fourway.m3_count,
                      deauthSeen ? 1u : 0u, static_cast<uint32_t>(deauthReason),
                      static_cast<unsigned long long>(gDp.rx_reo_pkts),
                      static_cast<unsigned long long>(gDp.rx_wbm_pkts),
                      static_cast<unsigned long long>(gDp.tx_submitted),
                      static_cast<unsigned long long>(gDp.tx_acked));
                dumpCeState("4-way timeout");
                teardownLiveAssoc(false);
                assocVerbose = false;
                const uint32_t a11FailRes =
                    ((eapolAct & TB376FC_EAPOL_ACT_MIC_FAIL) != 0u || deauthSeen)
                        ? TB376FC_A11_ASSOC_RES_UNSPEC_FAIL
                        : TB376FC_A11_ASSOC_RES_TIMEOUT;
                const uint32_t ieeeFailSt = (deauthSeen && deauthReason != 0u)
                                                ? static_cast<uint32_t>(deauthReason)
                                                : 1u;
                commitAssocFailToA11(a11FailRes, ieeeFailSt);
                return false;
            }
            cl = tb376fc_wifi_wmi_build_vdev_set_param_cmd(
                gWmi.htc_wmi_ep, 0u, TB376FC_WCN_VDEV_PARAM_DROP_UNENCRY, 1u, txPkt, sizeof(txPkt));
            if (cl > 0u) { (void)htcSendWmi(txPkt, cl); drainWmiMs(15u); }
            IOLog("[tb376fc-wifi] WPA2 4-way ok eapol 4/4 INSTALL_KEY ptk installed gtk_ix=%u\n",
                  gWifiAssoc.fourway.gtk_key_idx);
        }

        /* 9) Authorize peer & unlock en1 data plane + trigger configd/IPConfiguration DHCP! */
        cl = tb376fc_wcn_wmi_peer_set_param(
            gWmi.htc_wmi_ep, 0u, ap.bssid, TB376FC_WCN_PEER_PARAM_AUTHORIZE, 1u, txPkt, sizeof(txPkt));
        if (cl > 0u) { (void)htcSendWmi(txPkt, cl); drainWmiMs(20u); }
        assocVerbose = false;

        if (!getWifiEn1Ifp()) attachWifiEn1Interface(gWmi.sta_mac);
        if (ifnet_t en1 = getWifiEn1Ifp()) {
            const errno_t llRc = ifnet_set_lladdr(en1, gWmi.sta_mac, ETHER_ADDR_LEN);
            if (llRc != 0) {
                IOLog("[tb376fc-wifi] en1 set_lladdr rc=%d alen=%u\n",
                      static_cast<int>(llRc), static_cast<unsigned>(ifnet_addrlen(en1)));
            }
            (void)ifnet_set_flags(en1, IFF_UP | IFF_RUNNING, IFF_UP | IFF_RUNNING);
        }
        gWifiAssoc.bmiss_disconnect_seen = false;
        tb376fc_wifi_ps_bmiss_init(&bmissSt);
        gWifiAssoc.connected = true;
        __atomic_store_n(&gWifiAssoc.authorized, 1u, __ATOMIC_RELEASE);
        lastProbeLaunchMs = 0ull;
        tb376fc_wifi_reset_probe_state();
        recordWifiDiag(
            TB376FC_WIFI_DIAG_EVT_ASSOC,
            static_cast<uint8_t>(gWifiPsRt.ps.fsm_state),
            static_cast<uint8_t>(gWifiPsRt.ps.fsm_state),
            ap.channel, gWifiAssoc.assoc_aid);
        gDpRxDiagBudget = 16u;
        gDpTxDiagBudget = 12u;
        gDpTxcDiagBudget = 12u;
        gAssoc.state = TB376FC_WIFI_ASSOC_LINK_UP;
        wcnCopy(gAssoc.bssid, ap.bssid, 6u);
        gAssoc.freq_mhz = ap.freq_mhz;
        gAssoc.channel = ap.channel;

        commitAssocSuccessToA11(
            ap.bssid, ap.ssid_raw, ap.ssid_len, ap.channel, ap.band_5ghz, ap.rssi_dbm,
            isWpa2 ? staRsnIe : nullptr, isWpa2 ? staRsnLen : 0u, isWpa2 ? 4u : 0u);
        if (ifnet_t en1 = getWifiEn1Ifp()) {
            (void)dlil_post_msg(en1, KEV_DL_SUBCLASS, KEV_DL_LINK_ON, nullptr, 0u, FALSE);
        }
        IOLog("[tb376fc-wifi] ASSOC_DONE ssid=\"%s\" bssid=%02x:%02x:%02x:%02x:%02x:%02x ch=%u state=CONNECTED link=UP\n",
              ssidLog, ap.bssid[0], ap.bssid[1], ap.bssid[2], ap.bssid[3], ap.bssid[4], ap.bssid[5], ap.channel);

        /* Immediate post-key CCMP TX self-check (42B RFC 5227 ARP Probe with real STA MAC) */
        {
            uint8_t arpProbe[42];
            wcnZero(arpProbe, sizeof(arpProbe));
            for (size_t i = 0u; i < 6u; ++i) arpProbe[i] = 0xffu;
            wcnCopy(arpProbe + 6u, gWmi.sta_mac, 6u);
            arpProbe[12] = 0x08u; arpProbe[13] = 0x06u; /* EtherType ARP */
            arpProbe[15] = 0x01u;                       /* HTYPE Ethernet */
            arpProbe[16] = 0x08u; arpProbe[17] = 0x00u; /* PTYPE IPv4 */
            arpProbe[18] = 0x06u; arpProbe[19] = 0x04u; /* HLEN=6, PLEN=4 */
            arpProbe[21] = 0x01u;                       /* OPER Request */
            wcnCopy(arpProbe + 22u, gWmi.sta_mac, 6u);   /* SHA = STA MAC */
            (void)dpSendEthFrame(bar_va, arpProbe, sizeof(arpProbe), 0u);
        }
        return true;
    };

    /* Native Settings -> Wi-Fi + Hardware Data Plane Live Service Loop.
     * Runs whenever tb376fc-wifi-settings=1 OR tb376fc-wifi-ssid=... is configured. */
    if (getWifiSettingsEnabled() != 0u || gAssoc.target_ssid_len > 0u) {
        const bool macValid = (gWmi.sta_mac[0] | gWmi.sta_mac[1] | gWmi.sta_mac[2] |
                               gWmi.sta_mac[3] | gWmi.sta_mac[4] | gWmi.sta_mac[5]) != 0u;
        if (!getWifiEn1Ifp()) {
            attachWifiEn1Interface(macValid ? gWmi.sta_mac : kDefaultStaMac);
        }
        if (macValid) {
            if (getWifiSettingsEnabled() != 0u) tb376fc_wifi_iokit_update_mac(gWmi.sta_mac);
            if (ifnet_t en1 = getWifiEn1Ifp()) {
                (void)ifnet_set_lladdr(en1, gWmi.sta_mac, 6u);
            }
        }
        if (getWifiSettingsEnabled() != 0u) {
            syncScanTblToA11(macValid ? gWmi.sta_mac : nullptr, true);
            const uint32_t initScanSt = 0u;
            postWifiKevEvent(TB376FC_A11_M_POWER_CHANGED, nullptr, 0u);
            postWifiKevEvent(TB376FC_A11_M_SCAN_DONE, &initScanSt, sizeof(initScanSt));
            postWifiKevEvent(TB376FC_A11_M_SCAN_CACHE_UPDATED, nullptr, 0u);
        }
        /* Note: libTb376fcUsbNetDbgWifi.a yields en0 (local-only 10.77.0.2/24, NO 0.0.0.0/0 gw)
         * whenever Wi-Fi is enabled, so NEVER call RTM_DELETE on 0.0.0.0/0 here (XNU RTM_DELETE
         * ignores the gateway sockaddr and would delete en1's own newly-installed DHCP gateway!). */
        IOLog("[tb376fc-wifi-a11] LIVE service loop active (aps=%u dp=%u ps_mode=%u mac=%02x:%02x:%02x:%02x:%02x:%02x)\n",
              gScanTbl.count, gDp.initialized ? 1u : 0u, gWifiPsRt.ps.mode,
              gWmi.sta_mac[0], gWmi.sta_mac[1], gWmi.sta_mac[2],
              gWmi.sta_mac[3], gWmi.sta_mac[4], gWmi.sta_mac[5]);

        /* Standby Tier-2B power-save callbacks bound to this service loop's WMI/HTC context */
        struct WifiPsLoopGlue {
            decltype(&htcSendWmi) send_wmi_fn;
            decltype(&drainWmiMs) drain_wmi_fn;
            decltype(&recordWifiDiag) record_diag_fn;
            bool *idle_ps_disabled;
            uint8_t *tx_pkt;
            size_t tx_pkt_cap;
        } psGlue = { &htcSendWmi, &drainWmiMs, &recordWifiDiag, &idlePsDisabled, txPkt, sizeof(txPkt) };

        Tb376fcWifiPsOps psOps;
        wcnZero(&psOps, sizeof(psOps));
        psOps.ctx = &psGlue;
        psOps.send_wmi_ps_param = [](void *ctx, uint32_t vdev_id, uint32_t param_id, uint32_t param_val) -> bool {
            WifiPsLoopGlue *gl = static_cast<WifiPsLoopGlue *>(ctx);
            const size_t pl = tb376fc_wifi_ps_build_wmi_param(
                gWmi.htc_wmi_ep, vdev_id, param_id, param_val, gl->tx_pkt, gl->tx_pkt_cap);
            if (pl == 0u || !(*gl->send_wmi_fn)(gl->tx_pkt, pl)) return false;
            (*gl->drain_wmi_fn)(10u);
            return true;
        };
        psOps.send_wmi_ps_mode = [](void *ctx, uint32_t vdev_id, uint32_t ps_mode) -> bool {
            WifiPsLoopGlue *gl = static_cast<WifiPsLoopGlue *>(ctx);
            const size_t ml = tb376fc_wifi_ps_build_wmi_mode(
                gWmi.htc_wmi_ep, vdev_id, ps_mode, gl->tx_pkt, gl->tx_pkt_cap);
            const bool ok = (ml > 0u && (*gl->send_wmi_fn)(gl->tx_pkt, ml));
            (*gl->record_diag_fn)(
                TB376FC_WIFI_DIAG_EVT_WMI_PS,
                static_cast<uint8_t>(gWifiPsRt.ps.fsm_state),
                static_cast<uint8_t>(gWifiPsRt.ps.fsm_state),
                TB376FC_WIFI_PS_WMI_MODE_CMDID, (ps_mode << 1) | (ok ? 1u : 0u));
            if (!ok) return false;
            (*gl->drain_wmi_fn)(15u);
            return true;
        };
        psOps.send_wmi_idle_ps = [](void *ctx, uint32_t enable) -> bool {
            WifiPsLoopGlue *gl = static_cast<WifiPsLoopGlue *>(ctx);
            const size_t il = tb376fc_wifi_wmi_build_pdev_set_param_cmd(
                gWmi.htc_wmi_ep, 0u, TB376FC_WCN_PDEV_PARAM_IDLE_PS_CONFIG, enable, gl->tx_pkt, gl->tx_pkt_cap);
            const bool ok = (il > 0u && (*gl->send_wmi_fn)(gl->tx_pkt, il));
            (*gl->record_diag_fn)(
                TB376FC_WIFI_DIAG_EVT_WMI_PS,
                static_cast<uint8_t>(gWifiPsRt.ps.fsm_state),
                static_cast<uint8_t>(gWifiPsRt.ps.fsm_state),
                TB376FC_WCN_PDEV_PARAM_IDLE_PS_CONFIG, (enable << 1) | (ok ? 1u : 0u));
            if (!ok) return false;
            (*gl->drain_wmi_fn)(20u);
            *gl->idle_ps_disabled = (enable == 0u);
            return true;
        };
        psOps.send_qmi_power_save = wifiPsTrampolineQmiPs;
        psOps.smp2p_soc_wake = wifiPsTrampolineSmp2pWake;
        psOps.smp2p_soc_release = wifiPsTrampolineSmp2pRelease;
        psOps.qmi_soc_wake_fallback = wifiPsTrampolineQmiWakeFb;

        /* Pure-RAM ring idleness check (ZERO 0x41e00000 BAR touches!) */
        auto areRingsIdleNoBar = [&]() -> bool {
            if (!gScanTbl.scan_completed) return false;
            if (en1TxQueueHasPending()) return false;
            if (__atomic_load_n(&gDp.tx_submitted, __ATOMIC_RELAXED) >
                __atomic_load_n(&gDp.tx_completed, __ATOMIC_RELAXED)) {
                return false;
            }
            wcnDsbSy();
            auto ceRxHasWork = [](const WcnCeRxPipe *p) -> bool {
                if (!p || !p->shadow_stat_hp_va) return false;
                const uint32_t sh = *p->shadow_stat_hp_va;
                const uint32_t rd = p->nentries * 4u;
                return (sh < rd && sh != p->status_tp_idx * 4u);
            };
            if (ceRxHasWork(&ce1) || ceRxHasWork(&ce2) || ceRxHasWork(&ce7)) {
                return false;
            }
            if (gDp.initialized) {
                auto umacHasWork = [](const UmacSrng *r) -> bool {
                    if (!r || !r->shadow_va) return false;
                    const uint32_t sh = *r->shadow_va;
                    const uint32_t rd = r->nentries * 8u;
                    return (sh < rd && sh != r->tp_idx * 8u);
                };
                if (umacHasWork(&gDp.wbm2sw0) || umacHasWork(&gDp.reo2sw1) ||
                    umacHasWork(&gDp.reo_exc) || umacHasWork(&gDp.wbm2sw3)) {
                    return false;
                }
            }
            return true;
        };

        /* Optional unattended boot-arg auto-connect (tb376fc-wifi-ssid + tb376fc-wifi-psk) */
        bool autoConnectPending = (gAssoc.target_ssid_len > 0u);
        uint32_t autoConnectTries = 0u;
        uint64_t nextAutoConnectMs = 0ull;
        uint64_t lastLinkOnPokeMs = 0ull;
        uint32_t linkOnPokes = 0u;
        uint32_t psLogBudget = 64u;

        uint64_t lastHealthMs = wifiNowMs();
        uint64_t lastFatalChkMs = 0ull;
        uint64_t lastDhcpPollMs = 0ull;
        uint64_t lastDpStatMs = 0ull;
        uint64_t lastDpSum = 0ull;
        uint32_t diagHbSeq = 0u;
        uint32_t stallXrayLogged = 0u;
        bool prevSleepScanSuppressed = false;
        uint32_t standbyLogArg = 0u;
        const bool wifiStandbyLog =
            (PE_parse_boot_argn("tb376fc-standby-log", &standbyLogArg, sizeof(standbyLogArg)) && standbyLogArg != 0u) ||
            (PE_parse_boot_argn("standby-log", &standbyLogArg, sizeof(standbyLogArg)) && standbyLogArg != 0u);
        uint32_t e2eProbeArg = 0u;
        const bool wifiE2eProbe =
            (PE_parse_boot_argn("tb376fc-e2e-probe", &e2eProbeArg, sizeof(e2eProbeArg)) && e2eProbeArg != 0u);
        bool e2eDisconnProbeDone = false;
        uint64_t e2eConnSinceMs = 0ull;
        Tb376fcWifiHbFilter hbFilter;
        tb376fc_wifi_hb_filter_init(&hbFilter);
        Tb376fcWifiPsDataTracker psDataTr;
        tb376fc_wifi_ps_data_tracker_init(&psDataTr);
        for (;;) {
            const uint64_t loopNowMs = wifiNowMs();
            if (loopNowMs >= lastFatalChkMs + 25ull) {
                lastFatalChkMs = loopNowMs;
                (void)checkWpssFatal("loop");
            }

            const uint32_t panelOn = (&tb376fc_display_panel_powered != nullptr)
                ? ((__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0u) ? 1u : 0u)
                : 1u;
            const uint32_t s2State = (&tb376fc_s2idle_current_state != nullptr)
                ? __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE)
                : 0u;
            const bool suppressSleepScan = tb376fc_wifi_ps_should_suppress_hw_scan(
                gWifiPsRt.ps.mode, panelOn, s2State);
            if (prevSleepScanSuppressed && !suppressSleepScan) {
                noteInteractiveScanWake(loopNowMs);
            }
            prevSleepScanSuppressed = suppressSleepScan;
            if (!suppressSleepScan) {
                (void)sampleWifiTouchRecent(loopNowMs);
            }

            const bool ringsIdlePre = areRingsIdleNoBar();
            bool wbm2sw0PendingPre = false;
            if (gDp.initialized && gDp.wbm2sw0.shadow_va) {
                const uint32_t sh = *gDp.wbm2sw0.shadow_va;
                const uint32_t rd = gDp.wbm2sw0.nentries * 8u;
                wbm2sw0PendingPre = (sh < rd && sh != gDp.wbm2sw0.tp_idx * 8u);
            }
            const bool dataIdlePre = tb376fc_wifi_ps_data_tracker_step(
                &psDataTr, loopNowMs, gScanTbl.scan_completed, en1TxQueueHasPending(),
                __atomic_load_n(&gDp.tx_submitted, __ATOMIC_RELAXED),
                __atomic_load_n(&gDp.tx_completed, __ATOMIC_RELAXED),
                wbm2sw0PendingPre,
                __atomic_load_n(&gDp.rx_frames, __ATOMIC_RELAXED));
            const bool pendingCmdPre =
                gWifiAssoc.deauth_rx_seen ||
                gWifiAssoc.bmiss_disconnect_seen ||
                hasPendingWifiCtrlCmd(!suppressSleepScan) ||
                (autoConnectPending && !gWifiAssoc.connected && loopNowMs >= nextAutoConnectMs);

            if (gWifiPsRt.ps.mode != TB376FC_WIFI_PS_MODE_OFF) {
                const uint32_t prevPsState = gWifiPsRt.ps.fsm_state;
                Tb376fcWifiPsInput psIn;
                wcnZero(&psIn, sizeof(psIn));
                psIn.now_ms = loopNowMs;
                psIn.panel_powered = panelOn;
                psIn.s2idle_state = s2State;
                psIn.connected = gWifiAssoc.connected;
                psIn.authorized = (__atomic_load_n(&gWifiAssoc.authorized, __ATOMIC_ACQUIRE) != 0u);
                psIn.dhcp_logged = gWifiAssoc.dhcp_ip_logged;
                psIn.rings_idle = ringsIdlePre;
                psIn.data_idle = dataIdlePre;
                psIn.pending_cmd = pendingCmdPre;
                psIn.wpss_fatal = wpssFatalSeen;
                if (tb376fc_wifi_ps_step(&gWifiPsRt.ps, &psOps, &psIn)) {
                    recordWifiDiag(
                        TB376FC_WIFI_DIAG_EVT_PS_TRANS,
                        static_cast<uint8_t>(prevPsState),
                        static_cast<uint8_t>(gWifiPsRt.ps.fsm_state),
                        (panelOn << 8) | (s2State & 0xffu),
                        (gWifiPsRt.ps.sleep_enter_count << 16) | (gWifiPsRt.ps.wake_count & 0xffffu));
                    if (psLogBudget > 0u) {
                        --psLogBudget;
                        uint32_t pacerSleepSup = 0u, pacerCoal = 0u;
                        getScanPacerDiagCounts(&pacerSleepSup, &pacerCoal);
                        IOLog("[tb376fc-wifi-ps] st=%u->%u m=%u conn=%u awk=%u wmi=%u qmi=%u slp=%u wk=%u blk=%u ssup=%u scol=%u\n",
                              prevPsState, gWifiPsRt.ps.fsm_state, gWifiPsRt.ps.mode,
                              gWifiAssoc.connected ? 1u : 0u,
                              static_cast<unsigned>(gWifiPsRt.ps.soc_awake),
                              static_cast<unsigned>(gWifiPsRt.ps.wmi_ps_active),
                              static_cast<unsigned>(gWifiPsRt.ps.qmi_ps_active),
                              gWifiPsRt.ps.sleep_enter_count,
                              gWifiPsRt.ps.wake_count,
                              gWifiPsRt.ps.bar_guard_blocked,
                              gWifiPsRt.ps.sleep_scan_suppressed + pacerSleepSup,
                              pacerCoal);
                    }
                }
            }

            uint32_t dpWork = 0u;
            if (gWifiPsRt.ps.soc_awake != 0u && !wpssFatalSeen) {
                for (uint32_t burst = 0u; burst < 4u; ++burst) {
                    pollCtrlAndWmi(0u);
                    const uint32_t passWork = dpPumpOnce(nullptr);
                    dpWork += passWork;
                    if (passWork == 0u || (!en1TxQueueHasPending() && areRingsIdleNoBar())) {
                        break;
                    }
                }
            }
            servicePendingWifiEventsNoHw(true);
            if (autoConnectPending && !wpssFatalSeen && !gWifiAssoc.connected && loopNowMs >= nextAutoConnectMs) {
                (void)tb376fc_wifi_ps_exit_sleep(&gWifiPsRt.ps, &psOps);
                ++autoConnectTries;
                if (executeLiveAssoc(
                        reinterpret_cast<const uint8_t *>(gAssoc.target_ssid), gAssoc.target_ssid_len,
                        nullptr, nullptr, 0u, gAssoc.passphrase, gAssoc.passphrase_len)) {
                    autoConnectPending = false;
                    lastLinkOnPokeMs = wifiNowMs();
                    linkOnPokes = 0u;
                } else if (autoConnectTries >= 2u) {
                    autoConnectPending = false;
                } else {
                    nextAutoConnectMs = wifiNowMs() + 6000ull;
                }
            }

            if (wifiE2eProbe && !e2eDisconnProbeDone && !wpssFatalSeen && !suppressSleepScan) {
                if (gWifiAssoc.connected) {
                    if (e2eConnSinceMs == 0ull) {
                        e2eConnSinceMs = loopNowMs;
                    } else if (loopNowMs >= e2eConnSinceMs + 10000ull) {
                        e2eDisconnProbeDone = true;
                        gWifiAssoc.bmiss_disconnect_seen = true;
                        IOLog("[tb376fc-wifi-e2e] inject bmiss_disconnect conn=1 up=%llums\n",
                              static_cast<unsigned long long>(loopNowMs));
                    }
                } else if (!autoConnectPending && getWifiSettingsEnabled() != 0u) {
                    uint64_t ttlAgeMs = 0ull;
                    if (isA11ReadyForE2eUnassocDisconnProbe(loopNowMs, &ttlAgeMs)) {
                        e2eDisconnProbeDone = true;
                        uint8_t evictBssid[6];
                        wcnZero(evictBssid, sizeof(evictBssid));
                        lockStateSpin();
                        if (gScanTbl.count > 0u) {
                            wcnCopy(evictBssid, gScanTbl.aps[0].bssid, 6u);
                        }
                        unlockStateSpin();
                        const uint32_t evicted = evictBssidFromScanTbl(evictBssid);
                        syncScanTblToA11(nullptr, false);
                        markDisconnectedToA11(false, 4u, evictBssid);
                        uint8_t linkDown[TB376FC_A11_LINK_CHANGED_BYTES];
                        tb376fc_wifi_a11_encode_link_changed(1u, -90, -95, 4u, linkDown);
                        postWifiKevEvent(TB376FC_A11_M_LINK_CHANGED, linkDown, sizeof(linkDown));
                        IOLog("[tb376fc-wifi-e2e] inject unassoc_evict_disconn evict=%u aps=%u ttl_age_ms=%llu\n",
                              evicted, gScanTbl.count, static_cast<unsigned long long>(ttlAgeMs));
                    }
                }
            }

            if (gWifiAssoc.deauth_rx_seen || gWifiAssoc.bmiss_disconnect_seen || consumePendingDisassocReq()) {
                if (!wpssFatalSeen) {
                    (void)tb376fc_wifi_ps_exit_sleep(&gWifiPsRt.ps, &psOps);
                }
                teardownLiveAssoc(true);
            }

            uint8_t reqSsid[32], reqBssid[6], reqPmk[32];
            char reqPass[65];
            uint8_t reqSsidLen = 0u;
            uint32_t reqPmkLen = 0u, reqPassLen = 0u;
            if (consumePendingAssocReq(reqSsid, &reqSsidLen, reqBssid, reqPmk, &reqPmkLen, reqPass, &reqPassLen)) {
                if (!wpssFatalSeen) {
                    (void)tb376fc_wifi_ps_exit_sleep(&gWifiPsRt.ps, &psOps);
                }
                autoConnectPending = false;
                if (executeLiveAssoc(reqSsid, reqSsidLen, reqBssid, reqPmk, reqPmkLen, reqPass, reqPassLen)) {
                    lastLinkOnPokeMs = wifiNowMs();
                    linkOnPokes = 0u;
                }
                wcnZero(reqPmk, sizeof(reqPmk));
                wcnZero(reqPass, sizeof(reqPass));
            } else if (__atomic_load_n(&gPendingKctlConnect, __ATOMIC_ACQUIRE) != 0u) {
                uint8_t kctlSsidLocal[33];
                uint8_t kctlPskLocal[65];
                uint8_t kctlSsidLenLocal = 0u;
                uint8_t kctlPskLenLocal = 0u;
                bool hasKctlConnect = false;
                wcnZero(kctlSsidLocal, sizeof(kctlSsidLocal));
                wcnZero(kctlPskLocal, sizeof(kctlPskLocal));
                lockStateSpin();
                if (__atomic_load_n(&gPendingKctlConnect, __ATOMIC_RELAXED) != 0u) {
                    hasKctlConnect = true;
                    kctlSsidLenLocal = gKctlSsidLen;
                    kctlPskLenLocal = gKctlPskLen;
                    if (kctlSsidLenLocal > 0u && kctlSsidLenLocal <= 32u) {
                        wcnCopy(kctlSsidLocal, gKctlSsid, kctlSsidLenLocal);
                    }
                    if (kctlPskLenLocal > 0u && kctlPskLenLocal <= 64u) {
                        wcnCopy(kctlPskLocal, gKctlPsk, kctlPskLenLocal);
                    }
                    wcnZero(gKctlPsk, sizeof(gKctlPsk));
                    gKctlPskLen = 0u;
                    __atomic_store_n(&gPendingKctlConnect, 0u, __ATOMIC_RELEASE);
                }
                unlockStateSpin();
                if (hasKctlConnect) {
                    if (!wpssFatalSeen) {
                        (void)tb376fc_wifi_ps_exit_sleep(&gWifiPsRt.ps, &psOps);
                    }
                    autoConnectPending = false;
                    if (executeLiveAssoc(
                            kctlSsidLocal, kctlSsidLenLocal, nullptr, nullptr, 0u,
                            reinterpret_cast<const char *>(kctlPskLocal), kctlPskLenLocal)) {
                        lastLinkOnPokeMs = wifiNowMs();
                        linkOnPokes = 0u;
                    }
                    wcnZero(kctlPskLocal, sizeof(kctlPskLocal));
                }
            }

            const uint32_t hwScanMode = consumePendingHwScanReq();
            if (hwScanMode != 0u) {
                if (wpssFatalSeen) {
                    /* Post-fatal short-circuit: immediate empty SCAN_DONE (0 APs, 0 IOLog, 0 HW/QMI/SMP2P) */
                    if ((hwScanMode & 2u) != 0u) {
                        const uint32_t scanSt = 0u;
                        postWifiKevEvent(TB376FC_A11_M_SCAN_DONE, &scanSt, sizeof(scanSt));
                    }
                } else if (suppressSleepScan || isWifiSleepScanSuppressedNow()) {
                    gWifiPsRt.ps.sleep_scan_suppressed += 1u;
                    const uint32_t supN = gWifiPsRt.ps.sleep_scan_suppressed;
                    if (supN <= 8u || (supN & 15u) == 0u) {
                        IOLog("[tb376fc-wifi-ps] sleep-scan-suppressed n=%u st=%u awk=%u\n",
                              supN, gWifiPsRt.ps.fsm_state,
                              static_cast<unsigned>(gWifiPsRt.ps.soc_awake));
                    }
                    if ((hwScanMode & 2u) != 0u) {
                        deferSleepHwScanDone(wifiNowMs());
                    }
                } else {
                    (void)tb376fc_wifi_ps_exit_sleep(&gWifiPsRt.ps, &psOps);
                    bool scanAborted = false;
                    if (isA11PowerOn() != 0u) {
                        const uint32_t prevAps = gScanTbl.count;
                        scanAborted = runLivePassiveScan(4500u, true);
                        if (!scanAborted) {
                            IOLog("[tb376fc-wifi-a11] live rescan done id=0x%x aps=%u (prev=%u)\n",
                                  nextScanId - 1u, gScanTbl.count, prevAps);
                        }
                    }
                    const bool asleepPost = isWifiSleepScanSuppressedNow();
                    if (scanAborted && !hasUrgentWifiCtrlCmd()) {
                        noteHwScanAborted(wifiNowMs());
                    }
                    if (scanAborted && asleepPost) {
                        gWifiPsRt.ps.sleep_scan_suppressed += 1u;
                        const uint32_t supN = gWifiPsRt.ps.sleep_scan_suppressed;
                        if (supN <= 8u || (supN & 15u) == 0u) {
                            IOLog("[tb376fc-wifi-ps] sleep-scan-aborted id=0x%x n=%u aps=%u\n",
                                  nextScanId - 1u, supN, gScanTbl.count);
                        }
                        if ((hwScanMode & 2u) != 0u) {
                            deferSleepHwScanDone(wifiNowMs());
                        }
                    } else {
                        if ((hwScanMode & 2u) != 0u) {
                            if (asleepPost) {
                                deferSleepHwScanDone(wifiNowMs());
                            } else {
                                const uint32_t scanSt = 0u;
                                noteLiveScanDoneToPacer(wifiNowMs());
                                postWifiKevEvent(TB376FC_A11_M_SCAN_DONE, &scanSt, sizeof(scanSt));
                            }
                        }
                        if (!scanAborted && !asleepPost) {
                            postWifiKevEvent(TB376FC_A11_M_SCAN_CACHE_UPDATED, nullptr, 0u);
                        }
                    }
                }
            }

            const uint64_t nowMs = wifiNowMs();
            const bool dhcpAuth = (__atomic_load_n(&gWifiAssoc.authorized, __ATOMIC_ACQUIRE) != 0u);
            const bool asleepForDhcp = tb376fc_wifi_ps_is_asleep(panelOn, s2State);
            if (tb376fc_wifi_ps_should_poll_dhcp(
                    gWifiAssoc.connected, dhcpAuth, gWifiAssoc.dhcp_ip_logged,
                    asleepForDhcp, nowMs, lastDhcpPollMs)) {
                {
                    lastDhcpPollMs = nowMs;
                    uint8_t curIp[4] = { 0u, 0u, 0u, 0u };
                    if (tb376fc_wifi_get_en1_ipv4(getWifiEn1Ifp(), curIp)) {
                        if (!gWifiAssoc.dhcp_ip_logged || wcnCmp(curIp, gWifiAssoc.en1_ip, 4u) != 0) {
                            wcnCopy(gWifiAssoc.en1_ip, curIp, 4u);
                            gWifiAssoc.dhcp_ip_logged = true;
                            const uint32_t ipPacked =
                                (static_cast<uint32_t>(curIp[0]) << 24) |
                                (static_cast<uint32_t>(curIp[1]) << 16) |
                                (static_cast<uint32_t>(curIp[2]) << 8) |
                                static_cast<uint32_t>(curIp[3]);
                            recordWifiDiag(
                                TB376FC_WIFI_DIAG_EVT_DHCP,
                                static_cast<uint8_t>(gWifiPsRt.ps.fsm_state),
                                static_cast<uint8_t>(gWifiPsRt.ps.fsm_state),
                                ipPacked, 0u);
                            IOLog("[tb376fc-wifi] en1 dhcp=%u.%u.%u.%u ip=%u.%u.%u.%u en1_gw_preserve=1 tx=%llu rx=%llu\n",
                                  curIp[0], curIp[1], curIp[2], curIp[3],
                                  curIp[0], curIp[1], curIp[2], curIp[3],
                                  static_cast<unsigned long long>(gDp.tx_submitted),
                                  static_cast<unsigned long long>(gDp.rx_frames));
                        }
                        const bool asleepForProbe = tb376fc_wifi_ps_is_asleep(panelOn, s2State);
                        if (tb376fc_wifi_ps_should_launch_probe(
                                gWifiAssoc.connected, true, asleepForProbe, wpssFatalSeen,
                                nowMs, lastProbeLaunchMs)) {
                            if (lastProbeLaunchMs != 0ull) {
                                tb376fc_wifi_reset_probe_state();
                            }
                            lastProbeLaunchMs = (nowMs == 0ull) ? 1ull : nowMs;
                            tb376fc_wifi_launch_en1_probe(getWifiEn1Ifp(), curIp, &gDp.tx_submitted, &gDp.rx_frames);
                        }
                    } else if (!gWifiAssoc.dhcp_ip_logged && linkOnPokes < 16u && nowMs >= lastLinkOnPokeMs + 5000ull) {
                        /* Re-post KEV_DL_LINK_ON in case auto-connect finished before configd/IPConfiguration booted */
                        lastLinkOnPokeMs = nowMs;
                        ++linkOnPokes;
                        if (ifnet_t en1 = getWifiEn1Ifp()) {
                            (void)dlil_post_msg(en1, KEV_DL_SUBCLASS, KEV_DL_LINK_ON, nullptr, 0u, FALSE);
                        }
                    }
                }
                if (nowMs >= lastDpStatMs + 5000ull) {
                    lastDpStatMs = nowMs;
                    const uint64_t sum = gDp.tx_submitted + gDp.rx_frames;
                    if (sum != lastDpSum) {
                        lastDpSum = sum;
                        IOLog("[tb376fc-wifi-dp] tx=%llu ack=%llu err=%llu rx=%llu reo=%llu wbm=%llu en1=%llu lr=%u/%u/%u\n",
                              static_cast<unsigned long long>(gDp.tx_submitted),
                              static_cast<unsigned long long>(gDp.tx_acked),
                              static_cast<unsigned long long>(gDp.tx_err),
                              static_cast<unsigned long long>(gDp.rx_frames),
                              static_cast<unsigned long long>(gDp.rx_reo_pkts),
                              static_cast<unsigned long long>(gDp.rx_wbm_pkts),
                              static_cast<unsigned long long>(gDp.rx_en1_delivered),
                              __atomic_load_n(&gDp.link_recycled, __ATOMIC_RELAXED),
                              __atomic_load_n(&gDp.link_rel_full, __ATOMIC_RELAXED),
                              __atomic_load_n(&gDp.link_chained, __ATOMIC_RELAXED));
                    }
                }
            }

            if (nowMs >= lastHealthMs + 10000ull) {
                lastHealthMs = nowMs;
                static uint32_t aliveHb = 0u;
                (void)checkWpssFatal("hb");
                if (gWifiPsRt.ps.soc_awake != 0u && !wpssFatalSeen) {
                    uint32_t curSgfsr = 0u, curCbFsr = 0u;
                    uint64_t curCbFar = 0ull;
                    (void)tb376fc_ipc2_smmu_check_faults_ro(
                        smmu_ops, cb10_dom->bank, cb10_dom->global_pages_cached,
                        cb10_dom->hw_page_size_cached, &curSgfsr, &curCbFsr, &curCbFar);
                    tb376fc_wifi_smmu_sgfsr = curSgfsr;
                    tb376fc_wifi_smmu_cb10_fsr = curCbFsr;
                }
                /* Forensic heartbeat: always log awake / on fault / on state change; during clean
                 * steady S2Idle (ps=2 fat=0), throttle to 60 s when standby-log=1 and stay silent
                 * in production (0 USB-DBG TX wakeups), while still checking WPSS fatal every 10 s. */
                ++diagHbSeq;
                const uint32_t hbSk = readSlaveKernelRo();
                const uint32_t hbCe2Sh = ce2.shadow_stat_hp_va ? *ce2.shadow_stat_hp_va : 0u;
                const uint32_t hbInFlight = dpCountTxInFlight();
                const uint32_t hbAuth = (__atomic_load_n(&gWifiAssoc.authorized, __ATOMIC_ACQUIRE) != 0u) ? 1u : 0u;
                const uint64_t hbTxSub = __atomic_load_n(&gDp.tx_submitted, __ATOMIC_RELAXED);
                const uint64_t hbTxCmp = __atomic_load_n(&gDp.tx_completed, __ATOMIC_RELAXED);
                const uint64_t hbTxErr = __atomic_load_n(&gDp.tx_err, __ATOMIC_RELAXED);
                const uint64_t hbRxFrm = __atomic_load_n(&gDp.rx_frames, __ATOMIC_RELAXED);
                const bool hbFault = wpssFatalSeen ||
                    ((hbSk & (1u << TB376FC_WIFI_SMP2P_SLAVE_FATAL_BIT)) != 0u) ||
                    (hbInFlight >= 64u);
                const bool asleepForHb = tb376fc_wifi_ps_is_asleep(panelOn, s2State);
                Tb376fcWifiHbSnapshot hbSnap;
                hbSnap.sk_bits       = hbSk;
                hbSnap.fatal_seen    = wpssFatalSeen ? 1u : 0u;
                hbSnap.fsm_state     = gWifiPsRt.ps.fsm_state;
                hbSnap.soc_awake     = gWifiPsRt.ps.soc_awake;
                hbSnap.wmi_ps_active = gWifiPsRt.ps.wmi_ps_active;
                hbSnap.qmi_ps_active = gWifiPsRt.ps.qmi_ps_active;
                hbSnap.connected     = gWifiAssoc.connected ? 1u : 0u;
                hbSnap.authorized    = hbAuth;
                hbSnap.in_flight     = hbInFlight;
                hbSnap.tx_err        = hbTxErr;
                if (tb376fc_wifi_hb_should_log(&hbFilter, &hbSnap, asleepForHb, hbFault, wifiStandbyLog, nowMs)) {
                    char hbSm[73];
                    hbSm[0] = '\0';
                    if (wpssFatalSeen || (hbSk & (1u << TB376FC_WIFI_SMP2P_SLAVE_FATAL_BIT)) != 0u) {
                        Tb376fcWifiDiagRing *r = __atomic_load_n(&gWifiDiagRing, __ATOMIC_ACQUIRE);
                        if (r && r->fatal_seen != 0u && r->fatal_smem_len > 0u) {
                            (void)tb376fc_wifi_diag_sanitize_str(r->fatal_smem626, hbSm, sizeof(hbSm));
                        } else {
                            readSmem626Sanitized(hbSm, sizeof(hbSm));
                        }
                    }
                    IOLog("[tb376fc-wifi-hb] sk=0x%x fat=%u dp=%u ps=%u/%u/%u/%u c=%u/%u tx=%llu/%llu/%llu rx=%llu q=%u f=%u ce2=%x sm=\"%s\"\n",
                          hbSk, wpssFatalSeen ? 1u : 0u, gDp.initialized ? 1u : 0u,
                          gWifiPsRt.ps.fsm_state,
                          static_cast<unsigned>(gWifiPsRt.ps.soc_awake),
                          static_cast<unsigned>(gWifiPsRt.ps.wmi_ps_active),
                          static_cast<unsigned>(gWifiPsRt.ps.qmi_ps_active),
                          gWifiAssoc.connected ? 1u : 0u,
                          hbAuth,
                          static_cast<unsigned long long>(hbTxSub),
                          static_cast<unsigned long long>(hbTxCmp),
                          static_cast<unsigned long long>(hbTxErr),
                          static_cast<unsigned long long>(hbRxFrm),
                          en1TxQueueDepth(), hbInFlight, hbCe2Sh, hbSm);
                }
                if (gDp.initialized && !wpssFatalSeen && gWifiPsRt.ps.soc_awake != 0u &&
                    hbInFlight >= 64u && stallXrayLogged < 2u) {
                    ++stallXrayLogged;
                    const uint32_t wiHp  = barRd32(bar_va, gDp.wbm_idle_link.reg1_chip + TB376FC_WIFI_SRNG_PTR_HP);
                    const uint32_t wiTp  = barRd32(bar_va, gDp.wbm_idle_link.reg1_chip + TB376FC_WIFI_SRNG_PTR_TP);
                    const uint32_t relHp = barRd32(bar_va, gDp.sw2wbm_rel.reg1_chip + TB376FC_WIFI_SRNG_PTR_HP);
                    const uint32_t relTp = barRd32(bar_va, gDp.sw2wbm_rel.reg1_chip + TB376FC_WIFI_SRNG_PTR_TP);
                    const uint32_t tclHp = barRd32(bar_va, gDp.sw2tcl1.reg1_chip + TB376FC_WIFI_SRNG_PTR_HP);
                    const uint32_t tclTp = barRd32(bar_va, gDp.sw2tcl1.reg1_chip + TB376FC_WIFI_SRNG_PTR_TP);
                    const uint32_t w0Hp  = barRd32(bar_va, gDp.wbm2sw0.reg1_chip + TB376FC_WIFI_SRNG_PTR_HP);
                    const uint32_t w0Tp  = barRd32(bar_va, gDp.wbm2sw0.reg1_chip + TB376FC_WIFI_SRNG_PTR_TP);
                    const uint32_t r1Hp  = barRd32(bar_va, gDp.reo2sw1.reg1_chip + TB376FC_WIFI_SRNG_PTR_HP);
                    const uint32_t r1Tp  = barRd32(bar_va, gDp.reo2sw1.reg1_chip + TB376FC_WIFI_SRNG_PTR_TP);
                    if (stallXrayLogged == 1u) {
                        stallCe2DiagBudget = 8u;
                    }
                    const uint32_t g80c = tlmm_va ? *reinterpret_cast<volatile uint32_t *>(tlmm_va + 80u * 0x1000u + 0x00u) : 0u;
                    const uint32_t g80i = tlmm_va ? *reinterpret_cast<volatile uint32_t *>(tlmm_va + 80u * 0x1000u + 0x04u) : 0u;
                    const uint32_t g32c = tlmm_va ? *reinterpret_cast<volatile uint32_t *>(tlmm_va + 32u * 0x1000u + 0x00u) : 0u;
                    const uint32_t g32i = tlmm_va ? *reinterpret_cast<volatile uint32_t *>(tlmm_va + 32u * 0x1000u + 0x04u) : 0u;
                    IOLog("[tb376fc-wifi-dp] stall-xray wi=(%u,%u) rel=(%u,%u) tcl=(%u,%u) w0=(%u,%u) r1=(%u,%u) lr=%u/%u/%u cb10=0x%x\n",
                          wiHp, wiTp, relHp, relTp, tclHp, tclTp, w0Hp, w0Tp, r1Hp, r1Tp,
                          __atomic_load_n(&gDp.link_recycled, __ATOMIC_RELAXED),
                          __atomic_load_n(&gDp.link_rel_full, __ATOMIC_RELAXED),
                          __atomic_load_n(&gDp.link_chained, __ATOMIC_RELAXED),
                          tb376fc_wifi_smmu_cb10_fsr);
                    IOLog("[tb376fc-wifi-dp] stall-xray2 g80=(0x%x,0x%x) g32=(0x%x,0x%x) ce2_arm=%u\n",
                          g80c, g80i, g32c, g32i, stallCe2DiagBudget);
                }
                if (wpssFatalSeen && (diagHbSeq % 6u) == 0u) {
                    dumpWifiDiagRingTail("FATAL-REPLAY", 4u);
                }
                if (!wpssFatalSeen && aliveHb < 10u && !suppressSleepScan) {
                    ++aliveHb;
                    const uint32_t g32i = tlmm_va ? *reinterpret_cast<volatile uint32_t *>(tlmm_va + 32u * 0x1000u + 0x04u) : 0u;
                    IOLog("[tb376fc-wifi] alive #%u up=%llums dt=%llums g32=0x%x gl=(%u,%u) mhi=0x%x conn=%u ip=%u ps=%u\n",
                          aliveHb, static_cast<unsigned long long>(nowMs),
                          static_cast<unsigned long long>(nowMs - stageW2T0Ms),
                          g32i, gq ? gq->xprt.rx_packets : 0u, gq ? gq->qmi_ind_cnt : 0u,
                          readMhiStateRo(), gWifiAssoc.connected ? 1u : 0u,
                          gWifiAssoc.dhcp_ip_logged ? 1u : 0u, gWifiPsRt.ps.fsm_state);
                }
                if (!suppressSleepScan && !wpssFatalSeen) {
                    maybeLogWifiA11Stats(false);
                }
            }

            const uint32_t sleepMs = tb376fc_wifi_ps_poll_interval_ms(
                &gWifiPsRt.ps, gWifiAssoc.connected, gWifiAssoc.dhcp_ip_logged, dpWork);
            wifiSvcSleepMs(sleepMs);
        }
    }
    return TB376FC_WIFI_OK;
}

/* ========================================================================== */
/* 4. kern.ctl ("com.tb376fc.wcn7750.ctrl") + BSD en1 + XNU Worker Thread     */
/* ========================================================================== */

static kern_ctl_ref gWifiKctlRef = nullptr;
static ifnet_t gWifiEn1Ifp = nullptr;
static uint32_t gStartOnce = 0u;

static errno_t wcnKctlConnect(kern_ctl_ref, struct sockaddr_ctl *, void **unitinfo) {
    if (unitinfo) *unitinfo = nullptr;
    return 0;
}

static errno_t wcnKctlDisconnect(kern_ctl_ref, u_int32_t, void *) {
    return 0;
}

static errno_t wcnKctlSend(kern_ctl_ref, u_int32_t, void *, mbuf_t m, int) {
    if (m) mbuf_freem(m);
    return 0;
}

static errno_t wcnKctlGetOpt(kern_ctl_ref, u_int32_t, void *, int opt, void *data, size_t *len) {
    if (!len) return EINVAL;
    if (opt == TB376FC_WIFI_KCTL_OPT_STATUS) {
        const size_t need = sizeof(Tb376fcWifiStatusSnapshot);
        if (!data) { *len = need; return 0; }
        if (*len < need) return EMSGSIZE;
        Tb376fcWifiStatusSnapshot snap;
        (void)tb376fc_wifi_get_status(&snap);
        wcnCopy(data, &snap, need);
        *len = need;
        return 0;
    }
    if (opt == TB376FC_WIFI_KCTL_OPT_SCANTEXT) {
        if (!data) { *len = sizeof(gFormattedScanBuf); return 0; }
        const size_t cap = *len;
        if (cap == 0u) { *len = 0u; return EMSGSIZE; }
        const size_t copied = tb376fc_wifi_copy_scan_text(static_cast<char *>(data), cap);
        *len = (copied < cap) ? (copied + 1u) : cap;
        return 0;
    }
    if (opt == TB376FC_WIFI_KCTL_OPT_SCANTBL) {
        lockStateSpin();
        const size_t need = static_cast<size_t>(gScanTbl.count) * sizeof(Tb376fcWifiApEntry);
        if (!data) { unlockStateSpin(); *len = need; return 0; }
        if (*len < need) { unlockStateSpin(); return EMSGSIZE; }
        if (need > 0u) wcnCopy(data, gScanTbl.aps, need);
        unlockStateSpin();
        *len = need;
        return 0;
    }
    if (opt == 6) { /* TB376FC_WIFI_KCTL_OPT_DIAGRING: raw CRC-32 "WFR1" forensic ring snapshot */
        Tb376fcWifiDiagRing *r = __atomic_load_n(&gWifiDiagRing, __ATOMIC_ACQUIRE);
        if (!r) return ENOENT;
        const size_t need = sizeof(Tb376fcWifiDiagRing);
        if (!data) { *len = need; return 0; }
        if (*len < need) return EMSGSIZE;
        lockStateSpin();
        wcnCopy(data, r, need);
        unlockStateSpin();
        *len = need;
        return 0;
    }
    return ENOPROTOOPT;
}

static errno_t wcnKctlSetOpt(kern_ctl_ref, u_int32_t, void *, int opt, void *data, size_t len) {
    if (opt == 4) { /* TB376FC_WIFI_KCTL_OPT_CONNECT: [0]=ssid_len [1]=psk_len [2..33]=ssid [34..97]=psk */
        if (!data || len < 98u) return EINVAL;
        const uint8_t *b = static_cast<const uint8_t *>(data);
        const uint8_t sl = b[0];
        const uint8_t pl = b[1];
        if (sl == 0u || sl > 32u || pl > 64u) return EINVAL;
        lockStateSpin();
        wcnZero(gKctlSsid, sizeof(gKctlSsid));
        wcnZero(gKctlPsk, sizeof(gKctlPsk));
        wcnCopy(gKctlSsid, b + 2u, sl);
        gKctlSsidLen = sl;
        if (pl > 0u) wcnCopy(gKctlPsk, b + 34u, pl);
        gKctlPskLen = pl;
        __atomic_store_n(&gPendingKctlConnect, 1u, __ATOMIC_RELEASE);
        unlockStateSpin();
        wifiSvcWakeLoop();
        return 0;
    }
    if (opt == 5) { /* TB376FC_WIFI_KCTL_OPT_DISCONNECT */
        __atomic_store_n(&gPendingKctlDisassoc, 1u, __ATOMIC_RELEASE);
        wifiSvcWakeLoop();
        return 0;
    }
    return ENOPROTOOPT;
}

static void registerWifiKctl(void) {
    if (gWifiKctlRef != nullptr) return;
    struct kern_ctl_reg reg;
    wcnZero(&reg, sizeof(reg));
    strlcpy(reg.ctl_name, TB376FC_WIFI_KCTL_NAME, sizeof(reg.ctl_name));
    reg.ctl_flags = CTL_FLAG_PRIVILEGED;
    reg.ctl_sendsize = 65536u;
    reg.ctl_recvsize = 65536u;
    reg.ctl_connect = wcnKctlConnect;
    reg.ctl_disconnect = wcnKctlDisconnect;
    reg.ctl_send = wcnKctlSend;
    reg.ctl_getopt = wcnKctlGetOpt;
    reg.ctl_setopt = wcnKctlSetOpt;
    (void)ctl_register(&reg, &gWifiKctlRef);
}

/* ========================================================================== */
/* Native Settings -> Wi-Fi (Apple80211 + KEV_IEEE80211 + en1) State   */
/* Gated strictly on tb376fc-wifi-settings=1 (default 0 = legacy behavior)    */
/* ========================================================================== */
static uint32_t gWifiSettingsEnabled = 0u;
static Tb376fcWifiA11State *gA11 = nullptr;
static uint8_t *gA11IoBuf = nullptr;
static constexpr uint32_t kA11IoBufCap = 16384u;
static IOLock *gA11StateLock = nullptr;
static IOLock *gA11IoLock = nullptr;
static volatile bpf_packet_func gA80211BpfTapFn = nullptr;
static volatile bpf_tap_mode gA80211BpfTapMode = BPF_MODE_DISABLED;
static volatile uint32_t gPendingHwScanReq = 0u;
static volatile uint32_t gPendingScanDoneNow = 0u;
static volatile uint64_t gPendingScanDoneAtMs = 0ull;
static volatile uint64_t gBgRescanAfterMs = 0ull;
static volatile uint32_t gPendingPowerEv = 0u;
static volatile uint32_t gPendingAssocEv = 0u;
static volatile uint32_t gPendingDisassocEv = 0u;
static volatile uint32_t gPendingCountryEv = 0u;
static volatile uint64_t gA11KevCount = 0ull;
static volatile uint32_t gA11KevLogBudget = 12u;
static volatile uint64_t gA11MediaIoctlCount = 0ull;
static volatile uint64_t gA11IoucCallCount = 0ull;
static volatile uint32_t gA11FirstLogged = 0u;
static uint64_t gA11LastLoggedSum = 0ull;
static Tb376fcWifiPsScanPacer gWifiScanPacer;
static Tb376fcWifiPsTouchGate gWifiTouchGate;
static volatile uint32_t gWifiPsBootMode = 0u;
static IOLock *gWifiSvcWakeLock = nullptr;
static volatile uint32_t gWifiSvcWakePending = 0u;
static volatile uint32_t gWifiSvcSleeping = 0u;
static volatile uint32_t gHwScanInFlight = 0u;

static uint64_t wifiNowMs(void);

static uint32_t readWifiTouchSnapshot(uint32_t *outSeq) {
    if (outSeq) *outSeq = 0u;
    if (&native_touch_seq == nullptr || &native_touch_count == nullptr) {
        return 0u;
    }
    const bool haveIds = (&native_touch_ids[0] != nullptr);
    uint32_t seq = 0u;
    uint32_t active = 0u;
    for (uint32_t tries = 0u; tries < 4u; ++tries) {
        const uint32_t s0 = __atomic_load_n(&native_touch_seq, __ATOMIC_ACQUIRE);
        if ((s0 & 1u) != 0u) {
            seq = s0;
            continue;
        }
        const uint32_t rawCnt = __atomic_load_n(&native_touch_count, __ATOMIC_ACQUIRE);
        const uint32_t lim = (rawCnt < 10u) ? rawCnt : 10u;
        uint32_t act = 0u;
        if (haveIds) {
            for (uint32_t i = 0u; i < lim; ++i) {
                if (__atomic_load_n(&native_touch_ids[i], __ATOMIC_RELAXED) > 0) {
                    act += 1u;
                }
            }
        } else {
            act = lim;
        }
        const uint32_t s1 = __atomic_load_n(&native_touch_seq, __ATOMIC_ACQUIRE);
        seq = s1;
        if (s0 == s1) {
            active = act;
            break;
        }
    }
    if (outSeq) *outSeq = seq;
    return active;
}

static bool sampleWifiTouchRecent(uint64_t nowMs) {
    uint32_t curSeq = 0u;
    const uint32_t activeFingers = readWifiTouchSnapshot(&curSeq);
    return tb376fc_wifi_ps_touch_gate_sample(&gWifiTouchGate, curSeq, activeFingers, nowMs);
}

static void dropStaleBgHwScanReq(void) {
    /* Clear background rescan bits ONLY; never drop foreground scan bit (2u). */
    uint32_t cur = __atomic_load_n(&gPendingHwScanReq, __ATOMIC_ACQUIRE);
    while (cur != 0u && (cur & 2u) == 0u) {
        if (__atomic_compare_exchange_n(
                &gPendingHwScanReq, &cur, 0u, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
            break;
        }
    }
}

static void setHwScanInFlight(bool active) {
    __atomic_store_n(&gHwScanInFlight, active ? 1u : 0u, __ATOMIC_RELEASE);
}

static bool hasUrgentWifiCtrlCmd(void) {
    return gWifiAssoc.deauth_rx_seen ||
           gWifiAssoc.bmiss_disconnect_seen ||
           __atomic_load_n(&gPendingAssocEv, __ATOMIC_ACQUIRE) != 0u ||
           __atomic_load_n(&gPendingDisassocEv, __ATOMIC_ACQUIRE) != 0u ||
           __atomic_load_n(&gPendingKctlConnect, __ATOMIC_ACQUIRE) != 0u ||
           __atomic_load_n(&gPendingKctlDisassoc, __ATOMIC_ACQUIRE) != 0u ||
           __atomic_load_n(&gPendingPowerEv, __ATOMIC_ACQUIRE) != 0u;
}

static void wifiSvcWakeLoop(void) {
    __atomic_store_n(&gWifiSvcWakePending, 1u, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&gWifiSvcSleeping, __ATOMIC_SEQ_CST) == 0u) {
        return;
    }
    IOLock *wk = __atomic_load_n(&gWifiSvcWakeLock, __ATOMIC_ACQUIRE);
    if (wk != nullptr) {
        IOLockLock(wk);
        IOLockWakeup(wk, const_cast<uint32_t *>(&gWifiSvcWakePending), false);
        IOLockUnlock(wk);
    }
}

static void wifiSvcSleepMs(uint32_t sleepMs) {
    if (sleepMs == 0u) {
        return;
    }
    IOLock *wk = __atomic_load_n(&gWifiSvcWakeLock, __ATOMIC_ACQUIRE);
    if (sleepMs <= 1u || wk == nullptr) {
        IOSleep(sleepMs);
        return;
    }
    uint64_t dl = 0ull;
    clock_interval_to_deadline(sleepMs, kMillisecondScale, &dl);
    IOLockLock(wk);
    __atomic_store_n(&gWifiSvcSleeping, 1u, __ATOMIC_SEQ_CST);
    const bool hadWake = (__atomic_exchange_n(&gWifiSvcWakePending, 0u, __ATOMIC_SEQ_CST) != 0u);
    const bool panelWokeWhileParked =
        (__atomic_load_n(&gWifiPsRt.ps.fsm_state, __ATOMIC_ACQUIRE) != TB376FC_WIFI_PS_STATE_ACTIVE) &&
        !isWifiSleepScanSuppressedNow();
    if (!hadWake && !en1TxQueueHasPending() && !hasUrgentWifiCtrlCmd() && !panelWokeWhileParked) {
        (void)IOLockSleepDeadline(wk, const_cast<uint32_t *>(&gWifiSvcWakePending), dl, THREAD_UNINT);
    }
    __atomic_store_n(&gWifiSvcSleeping, 0u, __ATOMIC_RELEASE);
    IOLockUnlock(wk);
}

static uint32_t queryEffectiveWifiPsMode(void) {
    const uint32_t rtMode = __atomic_load_n(&gWifiPsRt.ps.mode, __ATOMIC_ACQUIRE);
    if (rtMode != 0u) {
        return rtMode;
    }
    return __atomic_load_n(&gWifiPsBootMode, __ATOMIC_ACQUIRE);
}

static bool isWifiSleepScanSuppressedNow(void) {
    const uint32_t psMode = queryEffectiveWifiPsMode();
    if (psMode == TB376FC_WIFI_PS_MODE_OFF) {
        return false;
    }
    const uint32_t panelOn = (&tb376fc_display_panel_powered != nullptr)
        ? ((__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0u) ? 1u : 0u)
        : 1u;
    const uint32_t s2State = (&tb376fc_s2idle_current_state != nullptr)
        ? __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE)
        : 0u;
    return tb376fc_wifi_ps_should_suppress_hw_scan(psMode, panelOn, s2State);
}

static void noteLiveScanDoneToPacer(uint64_t now_ms) {
    if (!gA11StateLock) return;
    IOLockLock(gA11StateLock);
    tb376fc_wifi_ps_scan_pacer_note_done(&gWifiScanPacer, now_ms);
    IOLockUnlock(gA11StateLock);
}

static void clampBgRescanAfterMsLocked(uint64_t now_ms) {
    const uint64_t cur = __atomic_load_n(&gBgRescanAfterMs, __ATOMIC_ACQUIRE);
    const uint64_t clamped = tb376fc_wifi_ps_clamp_bg_rescan_after_ms(cur, now_ms);
    if (clamped != cur) {
        __atomic_store_n(&gBgRescanAfterMs, clamped, __ATOMIC_RELEASE);
    }
}

static void noteInteractiveScanWake(uint64_t now_ms) {
    if (!gA11StateLock) return;
    IOLockLock(gA11StateLock);
    /* Reset scan pacer on panel/S2Idle wake for instant 45 ms cached AP delivery while
     * leaving the unassociated background OTA RF TTL at 180 s unless an explicit UI/control
     * ioctl calls tb376fc_wifi_a11_note_interactive_scan(). */
    tb376fc_wifi_ps_scan_pacer_reset_interactive(&gWifiScanPacer, now_ms);
    if (gWifiScanPacer.pending != 0u && gWifiScanPacer.deferred_in_sleep == 0u) {
        __atomic_store_n(&gPendingScanDoneAtMs, gWifiScanPacer.ready_at_ms, __ATOMIC_RELEASE);
        __atomic_store_n(&gBgRescanAfterMs,
                         gWifiScanPacer.ready_at_ms + TB376FC_WIFI_PS_BG_RESCAN_DELAY_MS,
                         __ATOMIC_RELEASE);
    } else {
        clampBgRescanAfterMsLocked(now_ms);
    }
    IOLockUnlock(gA11StateLock);
}

static void noteHwScanAborted(uint64_t now_ms) {
    if (!gA11StateLock || !gA11) return;
    IOLockLock(gA11StateLock);
    tb376fc_wifi_a11_note_hw_scan_aborted(gA11, now_ms);
    IOLockUnlock(gA11StateLock);
}

static void deferSleepHwScanDone(uint64_t now_ms) {
    if (!gA11StateLock) return;
    const uint32_t psMode = queryEffectiveWifiPsMode();
    uint64_t readyAtMs = now_ms + TB376FC_WIFI_PS_SCAN_DONE_SLEEP_DEFER_MS;
    IOLockLock(gA11StateLock);
    (void)tb376fc_wifi_ps_scan_pacer_on_req(&gWifiScanPacer, psMode, true, now_ms, &readyAtMs);
    __atomic_store_n(&gPendingScanDoneAtMs, readyAtMs, __ATOMIC_RELEASE);
    __atomic_store_n(&gPendingScanDoneNow, 1u, __ATOMIC_RELEASE);
    IOLockUnlock(gA11StateLock);
}

static void getScanPacerDiagCounts(uint32_t *out_sleep_sup, uint32_t *out_coalesced) {
    if (out_sleep_sup) *out_sleep_sup = 0u;
    if (out_coalesced) *out_coalesced = 0u;
    if (!gA11StateLock) return;
    IOLockLock(gA11StateLock);
    if (out_sleep_sup) {
        *out_sleep_sup = gWifiScanPacer.sleep_deferred_count + gWifiScanPacer.sleep_hw_suppressed_count;
    }
    if (out_coalesced) {
        *out_coalesced = gWifiScanPacer.coalesced_count;
    }
    IOLockUnlock(gA11StateLock);
}

/* Schedule scan actions under gA11StateLock (SLEEP-02 pacing + S2Idle suppression/coalescing) */
static void scheduleScanActionsLocked(uint32_t actions, uint64_t nowMs) {
    if (__atomic_load_n(&gWifiPsRt.ps.wpss_fatal, __ATOMIC_ACQUIRE) != 0u) {
        /* Post-fatal: never queue HW scan; arm immediate empty M_SCAN_DONE (0 APs, 0 IOLog) */
        __atomic_store_n(&gPendingHwScanReq, 0u, __ATOMIC_RELEASE);
        if ((actions & (TB376FC_A11_ACT_POST_SCAN_DONE_NOW | TB376FC_A11_ACT_START_HW_SCAN)) != 0u) {
            if (gA11) {
                gA11->ap_count = 0u;
                gA11->scan_in_progress = 0u;
            }
            gWifiScanPacer.pending = 1u;
            gWifiScanPacer.deferred_in_sleep = 0u;
            gWifiScanPacer.ready_at_ms = nowMs;
            __atomic_store_n(&gPendingScanDoneAtMs, nowMs, __ATOMIC_RELEASE);
            __atomic_store_n(&gPendingScanDoneNow, 1u, __ATOMIC_RELEASE);
        }
        return;
    }
    const uint32_t psMode = queryEffectiveWifiPsMode();
    const bool asleep = isWifiSleepScanSuppressedNow();
    if ((actions & TB376FC_A11_ACT_SCAN_INTERACTIVE) != 0u && !asleep) {
        tb376fc_wifi_ps_scan_pacer_reset_interactive(&gWifiScanPacer, nowMs);
        if (gWifiScanPacer.pending != 0u && gWifiScanPacer.deferred_in_sleep == 0u) {
            __atomic_store_n(&gPendingScanDoneAtMs, gWifiScanPacer.ready_at_ms, __ATOMIC_RELEASE);
            __atomic_store_n(&gBgRescanAfterMs,
                             gWifiScanPacer.ready_at_ms + TB376FC_WIFI_PS_BG_RESCAN_DELAY_MS,
                             __ATOMIC_RELEASE);
        } else {
            clampBgRescanAfterMsLocked(nowMs);
        }
    }
    if ((actions & TB376FC_A11_ACT_POST_SCAN_DONE_NOW) != 0u) {
        const bool assocNow = (gA11 != nullptr && gA11->associated != 0u);
        const uint32_t apCountNow = (gA11 != nullptr) ? gA11->ap_count : 0u;
        uint64_t readyAtMs = nowMs + TB376FC_WIFI_PS_SCAN_DONE_FAST_MS;
        (void)tb376fc_wifi_ps_scan_pacer_on_req_ex(
            &gWifiScanPacer, psMode, asleep, assocNow, apCountNow, nowMs, &readyAtMs);
        __atomic_store_n(&gPendingScanDoneAtMs, readyAtMs, __ATOMIC_RELEASE);
        if (!asleep && gWifiScanPacer.deferred_in_sleep == 0u) {
            __atomic_store_n(&gBgRescanAfterMs, readyAtMs + TB376FC_WIFI_PS_BG_RESCAN_DELAY_MS, __ATOMIC_RELEASE);
        }
        __atomic_store_n(&gPendingScanDoneNow, 1u, __ATOMIC_RELEASE);
    }
    if ((actions & TB376FC_A11_ACT_START_HW_SCAN) != 0u) {
        const bool isForeground = ((actions & TB376FC_A11_ACT_POST_SCAN_DONE_NOW) == 0u);
        const bool isInteractive = ((actions & TB376FC_A11_ACT_HW_SCAN_INTERACTIVE) != 0u) ||
                                   (gA11 != nullptr && gA11->associated != 0u);
        const bool inFlight = (__atomic_load_n(&gHwScanInFlight, __ATOMIC_ACQUIRE) != 0u);
        if (asleep) {
            gWifiScanPacer.sleep_hw_suppressed_count += 1u;
            dropStaleBgHwScanReq();
            if (isForeground) {
                uint64_t readyAtMs = nowMs + TB376FC_WIFI_PS_SCAN_DONE_SLEEP_DEFER_MS;
                (void)tb376fc_wifi_ps_scan_pacer_on_req(&gWifiScanPacer, psMode, true, nowMs, &readyAtMs);
                __atomic_store_n(&gPendingScanDoneAtMs, readyAtMs, __ATOMIC_RELEASE);
                __atomic_store_n(&gPendingScanDoneNow, 1u, __ATOMIC_RELEASE);
            }
        } else if (tb376fc_wifi_ps_should_queue_hw_scan(false, isForeground, inFlight)) {
            const uint32_t modeBit = isForeground ? 3u : (isInteractive ? 5u : 1u);
            __atomic_fetch_or(&gPendingHwScanReq, modeBit, __ATOMIC_ACQ_REL);
        }
    }
}

static uint32_t getWifiSettingsEnabled(void) { return gWifiSettingsEnabled; }
static ifnet_t getWifiEn1Ifp(void) { return gWifiEn1Ifp; }
static uint32_t consumePendingHwScanReq(void) {
    if (__atomic_load_n(&gPendingScanDoneNow, __ATOMIC_ACQUIRE) != 0u) {
        return 0u;
    }
    const uint32_t req = __atomic_load_n(&gPendingHwScanReq, __ATOMIC_ACQUIRE);
    if (req == 0u) {
        return 0u;
    }
    const uint64_t nowMs = wifiNowMs();
    uint64_t afterMs = __atomic_load_n(&gBgRescanAfterMs, __ATOMIC_ACQUIRE);
    if (afterMs != 0ull && nowMs < afterMs) {
        return 0u;
    }
    const bool isForeground = ((req & 2u) != 0u);
    const bool isInteractive = ((req & 4u) != 0u);
    const bool associated = gWifiAssoc.connected || (gA11 != nullptr && gA11->associated != 0u);
    const bool touchRecent = sampleWifiTouchRecent(nowMs);
    if (tb376fc_wifi_ps_should_defer_bg_scan_for_touch(
            &gWifiTouchGate, associated, isForeground, isInteractive, touchRecent, nowMs, &afterMs)) {
        __atomic_store_n(&gBgRescanAfterMs, afterMs, __ATOMIC_RELEASE);
        return 0u;
    }
    return __atomic_exchange_n(&gPendingHwScanReq, 0u, __ATOMIC_ACQ_REL);
}

static bool consumePendingAssocReq(
    uint8_t out_ssid[32], uint8_t *out_ssid_len, uint8_t out_bssid[6],
    uint8_t out_pmk[32], uint32_t *out_pmk_len,
    char out_pass[65], uint32_t *out_pass_len) {
    if (__atomic_exchange_n(&gPendingAssocEv, 0u, __ATOMIC_ACQ_REL) == 0u) {
        return false;
    }
    wcnZero(out_ssid, 32u);
    wcnZero(out_bssid, 6u);
    wcnZero(out_pmk, 32u);
    wcnZero(out_pass, 65u);
    *out_ssid_len = 0u;
    *out_pmk_len = 0u;
    *out_pass_len = 0u;
    if (!gA11 || !gA11StateLock) return false;
    IOLockLock(gA11StateLock);
    const uint8_t sl = (gA11->pending_assoc.ssid_len <= 32u) ? gA11->pending_assoc.ssid_len : 32u;
    if (sl > 0u) wcnCopy(out_ssid, gA11->pending_assoc.ssid, sl);
    *out_ssid_len = sl;
    if (gA11->pending_assoc.has_bssid) {
        wcnCopy(out_bssid, gA11->pending_assoc.bssid, 6u);
    }
    if (gA11->pending_assoc.has_pmk) {
        wcnCopy(out_pmk, gA11->pending_assoc.pmk, 32u);
        *out_pmk_len = 32u;
    }
    const uint32_t pl = (gA11->pending_assoc.passphrase_len <= 64u) ? gA11->pending_assoc.passphrase_len : 64u;
    if (pl > 0u) wcnCopy(out_pass, gA11->pending_assoc.passphrase, pl);
    *out_pass_len = pl;
    IOLockUnlock(gA11StateLock);
    return (sl > 0u || (out_bssid[0] | out_bssid[1] | out_bssid[2] | out_bssid[3] | out_bssid[4] | out_bssid[5]) != 0u);
}

static bool consumePendingDisassocReq(void) {
    const uint32_t a = __atomic_exchange_n(&gPendingDisassocEv, 0u, __ATOMIC_ACQ_REL);
    const uint32_t k = __atomic_exchange_n(&gPendingKctlDisassoc, 0u, __ATOMIC_ACQ_REL);
    return (a != 0u || k != 0u);
}

static bool hasPendingWifiCtrlCmd(bool allow_hw_scan) {
    if (__atomic_load_n(&gPendingAssocEv, __ATOMIC_ACQUIRE) != 0u ||
        __atomic_load_n(&gPendingDisassocEv, __ATOMIC_ACQUIRE) != 0u ||
        __atomic_load_n(&gPendingKctlConnect, __ATOMIC_ACQUIRE) != 0u ||
        __atomic_load_n(&gPendingKctlDisassoc, __ATOMIC_ACQUIRE) != 0u ||
        __atomic_load_n(&gPendingPowerEv, __ATOMIC_ACQUIRE) != 0u) {
        return true;
    }
    if (allow_hw_scan &&
        __atomic_load_n(&gPendingScanDoneNow, __ATOMIC_ACQUIRE) == 0u &&
        __atomic_load_n(&gPendingHwScanReq, __ATOMIC_ACQUIRE) != 0u) {
        const uint64_t afterMs = __atomic_load_n(&gBgRescanAfterMs, __ATOMIC_ACQUIRE);
        if (afterMs == 0ull || wifiNowMs() >= afterMs) {
            return true;
        }
    }
    return false;
}

static void commitAssocSuccessToA11(
    const uint8_t bssid[6], const uint8_t *ssid, uint8_t ssid_len,
    uint8_t channel, uint8_t band_5ghz, int16_t rssi_dbm,
    const uint8_t *rsn_ie, uint8_t rsn_ie_len, uint32_t cipher) {
    if (!gWifiSettingsEnabled || !gA11 || !gA11StateLock) return;
    Tb376fcWifiA11Ap a11Ap;
    wcnZero(&a11Ap, sizeof(a11Ap));
    if (bssid) wcnCopy(a11Ap.bssid, bssid, 6u);
    a11Ap.ssid_len = (ssid_len <= 32u) ? ssid_len : 32u;
    if (ssid && a11Ap.ssid_len > 0u) wcnCopy(a11Ap.ssid, ssid, a11Ap.ssid_len);
    a11Ap.channel = channel;
    a11Ap.band_5ghz = band_5ghz;
    a11Ap.security = (cipher != 0u) ? 3u : 0u; /* WPA2-PSK or OPEN */
    a11Ap.rssi_dbm = rssi_dbm;
    a11Ap.beacon_int_tu = 100u;
    a11Ap.capab_info = (cipher != 0u) ? 0x0431u : 0x0421u;
    a11Ap.rsn_ie_len = (rsn_ie && rsn_ie_len <= sizeof(a11Ap.rsn_ie)) ? rsn_ie_len : 0u;
    if (a11Ap.rsn_ie_len > 0u) wcnCopy(a11Ap.rsn_ie, rsn_ie, a11Ap.rsn_ie_len);

    uint8_t linkUp[TB376FC_A11_LINK_CHANGED_BYTES];
    uint8_t suppEv[TB376FC_A11_SUPPLICANT_BYTES];
    uint8_t assocRes[TB376FC_A11_ASSOC_RESULT_BYTES];
    IOLockLock(gA11StateLock);
    tb376fc_wifi_a11_complete_assoc(
        gA11, TB376FC_A11_ASSOC_RES_SUCCESS, 0u, &a11Ap,
        TB376FC_A11_AUTH_LOWER_OPEN,
        (cipher != 0u) ? TB376FC_A11_AUTH_UPPER_WPA2_PSK : TB376FC_A11_AUTH_UPPER_NONE,
        band_5ghz ? 144u : 72u);
    tb376fc_wifi_a11_encode_link_changed(0u, rssi_dbm, -95, 0u, linkUp);
    tb376fc_wifi_a11_encode_supplicant_event(0, 0, 1u, 50u, suppEv);
    tb376fc_wifi_a11_encode_assoc_result_ex(
        TB376FC_A11_ASSOC_RES_SUCCESS, bssid, rssi_dbm, 0u, 0u, 0u, assocRes);
    IOLockUnlock(gA11StateLock);

    tb376fc_wifi_iokit_update_state(1u, 1u);
    postWifiKevEvent(TB376FC_A11_M_LINK_CHANGED, linkUp, sizeof(linkUp));
    postWifiKevEvent(TB376FC_A11_M_BSSID_CHANGED, bssid, 6u);
    postWifiKevEvent(TB376FC_A11_M_SSID_CHANGED, nullptr, 0u);
    postWifiKevEvent(TB376FC_A11_M_SUPPLICANT_EVENT, suppEv, sizeof(suppEv));
    /* Deliver full 540B M_ASSOC_DONE via IOUC Event Pipe (required by 24A446
     * Apple80211AssociateAsync -> __dispatchAsyncAssocEvent @ 0x286339b90). */
    postWifiKevEvent(TB376FC_A11_M_ASSOC_DONE, assocRes, sizeof(assocRes));
}

static void commitAssocFailToA11(uint32_t a11_result, uint32_t ieee_status) {
    if (!gWifiSettingsEnabled || !gA11 || !gA11StateLock) return;
    uint8_t assocRes[TB376FC_A11_ASSOC_RESULT_BYTES];
    IOLockLock(gA11StateLock);
    tb376fc_wifi_a11_complete_assoc(
        gA11, a11_result, ieee_status, nullptr,
        TB376FC_A11_AUTH_LOWER_OPEN, TB376FC_A11_AUTH_UPPER_NONE, 0u);
    tb376fc_wifi_a11_encode_assoc_result_ex(
        a11_result, gWifiAssoc.bssid, -70, ieee_status, ieee_status, 0u, assocRes);
    IOLockUnlock(gA11StateLock);
    tb376fc_wifi_iokit_update_state(isA11PowerOn(), 0u);
    postWifiKevEvent(TB376FC_A11_M_ASSOC_DONE, assocRes, sizeof(assocRes));
}

static void clearA11ScanStateOnFatal(void) {
    __atomic_store_n(&gPendingHwScanReq, 0u, __ATOMIC_RELEASE);
    if (!gA11 || !gA11StateLock) return;
    IOLockLock(gA11StateLock);
    tb376fc_wifi_a11_set_aps(gA11, nullptr, 0u, wifiNowMs());
    IOLockUnlock(gA11StateLock);
}

static void markDisconnectedToA11(bool ap_initiated, uint32_t reason, const uint8_t bssid[6]) {
    if (!gA11 || !gA11StateLock) return;
    const bool asleep = isWifiSleepScanSuppressedNow();
    const bool fatalNow = (__atomic_load_n(&gWifiPsRt.ps.wpss_fatal, __ATOMIC_ACQUIRE) != 0u);
    const uint64_t nowMs = wifiNowMs();
    IOLockLock(gA11StateLock);
    if (ap_initiated || gA11->last_deauth_valid == 0u) {
        gA11->last_deauth_reason = static_cast<int32_t>(reason);
        if (bssid) {
            wcnCopy(gA11->last_deauth_bssid, bssid, 6u);
        } else {
            wcnZero(gA11->last_deauth_bssid, 6u);
        }
        gA11->last_deauth_valid = 1u;
    }
    tb376fc_wifi_a11_mark_disconnected(gA11);
    if (!asleep && !fatalNow) {
        tb376fc_wifi_a11_note_interactive_scan(gA11, 1u);
        tb376fc_wifi_ps_scan_pacer_reset_interactive(&gWifiScanPacer, nowMs);
        if (gWifiScanPacer.pending != 0u && gWifiScanPacer.deferred_in_sleep == 0u) {
            __atomic_store_n(&gPendingScanDoneAtMs, gWifiScanPacer.ready_at_ms, __ATOMIC_RELEASE);
            __atomic_store_n(&gBgRescanAfterMs,
                             gWifiScanPacer.ready_at_ms + TB376FC_WIFI_PS_BG_RESCAN_DELAY_MS,
                             __ATOMIC_RELEASE);
        } else {
            clampBgRescanAfterMsLocked(nowMs);
        }
    }
    IOLockUnlock(gA11StateLock);
}
static uint32_t isA11PowerOn(void) {
    if (!gA11 || !gA11StateLock) return 0u;
    IOLockLock(gA11StateLock);
    const uint32_t p = gA11->power_on;
    IOLockUnlock(gA11StateLock);
    return p;
}
static bool isA11ReadyForE2eUnassocDisconnProbe(uint64_t now_ms, uint64_t *out_ttl_age_ms) {
    if (out_ttl_age_ms) *out_ttl_age_ms = 0ull;
    if (!gA11 || !gA11StateLock) return false;
    if (__atomic_load_n(&gHwScanInFlight, __ATOMIC_ACQUIRE) != 0u ||
        __atomic_load_n(&gPendingHwScanReq, __ATOMIC_ACQUIRE) != 0u) {
        return false;
    }
    bool ready = false;
    IOLockLock(gA11StateLock);
    if (gA11->power_on != 0u && gA11->hw_ready != 0u && gA11->ap_count > 1u &&
        gA11->associated == 0u && gA11->interactive_scan_hint == 0u &&
        gA11->unassoc_scan_streak >= TB376FC_A11_UNASSOC_INTERACTIVE_STREAK &&
        gA11->last_hw_scan_ms != 0ull && now_ms >= gA11->last_hw_scan_ms + 5000ull &&
        (now_ms - gA11->last_hw_scan_ms) < 120000ull) {
        ready = true;
        if (out_ttl_age_ms) *out_ttl_age_ms = now_ms - gA11->last_hw_scan_ms;
    }
    IOLockUnlock(gA11StateLock);
    return ready;
}

static uint64_t wifiNowMs(void) {
    uint64_t abstime = 0ull, nsec = 0ull;
    clock_get_uptime(&abstime);
    absolutetime_to_nanoseconds(abstime, &nsec);
    return nsec / 1000000ull;
}

static void wifiA11LogCb(void * /*ctx*/, const char *line) {
    if (line) {
        IOLog("%s\n", line);
    }
}

static void postWifiKevEvent(uint32_t event_code, const void *payload, uint32_t payload_len) {
    /* 1) Broadcast full event payload (up to 4080B, incl. 540B M_ASSOC_DONE) over
     *    native 24A446 IO80211APIUserClient Event Pipe shared memory ring. */
    const uint32_t pipeDelivered = tb376fc_wifi_iouc_broadcast_event(event_code, payload, payload_len);

    /* 2) Also deliver via BSD KEV_IEEE80211 for any legacy AF_SYSTEM listener.
     *    XNU kev_post_msg caps total_size <= MLEN (224B), and IO80211:__eventRead
     *    treats 4-byte M_ASSOC_DONE payload as raw errno (1=EPERM!), whereas 0-byte
     *    M_ASSOC_DONE triggers clean GET IOC_21 lookup -> convert_ioc21_result(1)=0. */
    struct kev_msg msg;
    wcnZero(&msg, sizeof(msg));
    char ifname[16];
    wcnZero(ifname, sizeof(ifname));
    ifname[0] = 'e';
    ifname[1] = 'n';
    ifname[2] = '1';

    msg.vendor_code = TB376FC_KEV_VENDOR_APPLE;
    msg.kev_class = TB376FC_KEV_IEEE80211_CLASS;
    msg.kev_subclass = TB376FC_KEV_IEEE80211_SUBCLASS;
    msg.event_code = event_code;
    msg.dv[0].data_ptr = ifname;
    msg.dv[0].data_length = sizeof(ifname);
    const uint32_t bsdLen =
        (event_code == TB376FC_A11_M_ASSOC_DONE || payload_len > 160u) ? 0u : payload_len;
    if (payload && bsdLen > 0u) {
        msg.dv[1].data_ptr = const_cast<void *>(payload);
        msg.dv[1].data_length = bsdLen;
        msg.dv[2].data_length = 0u;
    } else {
        msg.dv[1].data_length = 0u;
    }
    /* MUST call kev_post_msg() (NOT kev_msg_post(), which rejects KEV_VENDOR_APPLE=1 with EINVAL!) */
    const int krc = kev_post_msg(&msg);
    if (krc == 0 || pipeDelivered > 0u) {
        __atomic_fetch_add(&gA11KevCount, 1ull, __ATOMIC_RELAXED);
    }
    const bool fatalKev = (__atomic_load_n(&gWifiPsRt.ps.wpss_fatal, __ATOMIC_ACQUIRE) != 0u);
    const bool quietSleepScanKev =
        (krc == 0) &&
        (event_code == TB376FC_A11_M_SCAN_DONE) &&
        isWifiSleepScanSuppressedNow();
    if (krc != 0 || (!fatalKev && !quietSleepScanKev &&
                     __atomic_load_n(&gA11KevLogBudget, __ATOMIC_RELAXED) > 0u)) {
        if (krc == 0) {
            __atomic_fetch_sub(&gA11KevLogBudget, 1u, __ATOMIC_RELAXED);
        }
        IOLog("[tb376fc-wifi-a11] kev_post_msg ev=%u len=%u pipe=%u rc=%d\n",
              event_code, payload_len, pipeDelivered, krc);
    }
}

static void maybeLogWifiA11Stats(bool force_first) {
    if (!gWifiSettingsEnabled || !gA11 || !gA11StateLock) return;
    if (force_first && __atomic_exchange_n(&gA11FirstLogged, 1u, __ATOMIC_ACQ_REL) != 0u) {
        return;
    }
    IOLockLock(gA11StateLock);
    const uint64_t g = gA11->ioctl_get_count;
    const uint64_t s = gA11->ioctl_set_count;
    const uint64_t sc = gA11->scan_req_count;
    const uint64_t sr = gA11->scan_res_served;
    const uint32_t pwr = gA11->power_on;
    const uint32_t aps = gA11->ap_count;
    IOLockUnlock(gA11StateLock);
    const uint64_t kev = __atomic_load_n(&gA11KevCount, __ATOMIC_RELAXED);
    const uint64_t med = __atomic_load_n(&gA11MediaIoctlCount, __ATOMIC_RELAXED);
    const uint64_t iouc = __atomic_load_n(&gA11IoucCallCount, __ATOMIC_RELAXED);
    const uint64_t sum = g + s + sc + sr + med + iouc;
    if (!force_first && sum == gA11LastLoggedSum) {
        return;
    }
    gA11LastLoggedSum = sum;
    IOLog("[tb376fc-wifi-a11] stats get=%llu set=%llu iouc=%llu scan=%llu res=%llu kev=%llu med=%llu pwr=%u aps=%u\n",
          static_cast<unsigned long long>(g),
          static_cast<unsigned long long>(s),
          static_cast<unsigned long long>(iouc),
          static_cast<unsigned long long>(sc),
          static_cast<unsigned long long>(sr),
          static_cast<unsigned long long>(kev),
          static_cast<unsigned long long>(med),
          pwr, aps);
}

static void syncScanTblToA11(const uint8_t *live_mac, bool from_hw_scan) {
    if (!gA11 || !gA11StateLock) return;
    Tb376fcWifiA11Ap *tmpAps = static_cast<Tb376fcWifiA11Ap *>(
        IOMallocData(sizeof(Tb376fcWifiA11Ap) * TB376FC_A11_MAX_APS));
    if (!tmpAps) return;
    wcnZero(tmpAps, sizeof(Tb376fcWifiA11Ap) * TB376FC_A11_MAX_APS);

    uint32_t cnt = 0u;
    lockStateSpin();
    const uint32_t n = (gScanTbl.count <= TB376FC_A11_MAX_APS) ? gScanTbl.count : TB376FC_A11_MAX_APS;
    for (uint32_t i = 0u; i < n; ++i) {
        const Tb376fcWifiApEntry *s = &gScanTbl.aps[i];
        Tb376fcWifiA11Ap *d = &tmpAps[cnt];
        wcnCopy(d->bssid, s->bssid, 6u);
        d->ssid_len = (s->ssid_len <= 32u) ? s->ssid_len : 32u;
        if (d->ssid_len > 0u) wcnCopy(d->ssid, s->ssid_raw, d->ssid_len);
        d->channel = s->channel;
        d->band_5ghz = s->band_5ghz;
        d->security = static_cast<uint8_t>(s->security);
        d->rssi_dbm = s->rssi_dbm;
        d->beacon_int_tu = s->beacon_int_tu;
        d->capab_info = s->capab_info;
        d->rsn_ie_len = (s->rsn_ie_len <= sizeof(d->rsn_ie)) ? s->rsn_ie_len : static_cast<uint8_t>(sizeof(d->rsn_ie));
        if (d->rsn_ie_len > 0u) wcnCopy(d->rsn_ie, s->rsn_ie, d->rsn_ie_len);
        ++cnt;
    }
    unlockStateSpin();

    IOLockLock(gA11StateLock);
    if (live_mac && (live_mac[0] | live_mac[1] | live_mac[2] | live_mac[3] | live_mac[4] | live_mac[5]) != 0u) {
        tb376fc_wifi_a11_set_mac(gA11, live_mac);
    }
    tb376fc_wifi_a11_set_aps_ex(
        gA11, tmpAps, cnt, from_hw_scan ? wifiNowMs() : 0ull, from_hw_scan ? 1u : 0u);
    IOLockUnlock(gA11StateLock);
    IOFreeData(tmpAps, sizeof(Tb376fcWifiA11Ap) * TB376FC_A11_MAX_APS);
}

static void initWifiSettingsSubsystem(const uint8_t init_mac[6]) {
    if (gA11 != nullptr) return;
    gA11StateLock = IOLockAlloc();
    gA11IoLock = IOLockAlloc();
    gA11 = static_cast<Tb376fcWifiA11State *>(IOMallocData(sizeof(Tb376fcWifiA11State)));
    gA11IoBuf = static_cast<uint8_t *>(IOMallocData(kA11IoBufCap));
    if (!gA11StateLock || !gA11IoLock || !gA11 || !gA11IoBuf) {
        IOLog("[tb376fc-wifi-a11] ERROR: failed to allocate Apple80211 state\n");
        return;
    }
    tb376fc_wifi_a11_init(gA11, init_mac, wifiA11LogCb, nullptr);
    tb376fc_wifi_ps_scan_pacer_init(&gWifiScanPacer);
    {
        uint32_t explicitPs = 0u;
        uint32_t a1Tier = 0u;
        const int hasExplicitPs =
            PE_parse_boot_argn("tb376fc-wifi-ps", &explicitPs, sizeof(explicitPs)) ? 1 : 0;
        (void)PE_parse_boot_argn("tb376fc-a1-tier", &a1Tier, sizeof(a1Tier));
        const uint32_t bootPsMode = tb376fc_wifi_ps_resolve_mode(hasExplicitPs, explicitPs, a1Tier);
        __atomic_store_n(&gWifiPsBootMode, bootPsMode, __ATOMIC_RELEASE);
    }
    IOLog("[tb376fc-wifi-a11] READY Apple80211 state engine (SIOCGA80211/SIOCSA80211 + KEV_IEEE80211)\n");
}

static void servicePendingWifiEventsNoHw(bool hw_live) {
    if (__atomic_exchange_n(&gPendingPowerEv, 0u, __ATOMIC_ACQ_REL) != 0u) {
        uint32_t pwr = 0u, assoc = 0u;
        if (gA11 && gA11StateLock) {
            IOLockLock(gA11StateLock);
            pwr = gA11->power_on;
            assoc = gA11->associated;
            IOLockUnlock(gA11StateLock);
        }
        tb376fc_wifi_iokit_update_state(pwr, assoc);
        if (gWifiEn1Ifp) {
            ifnet_set_flags(gWifiEn1Ifp, pwr ? (IFF_UP | IFF_RUNNING) : 0u, IFF_UP | IFF_RUNNING);
        }
        postWifiKevEvent(TB376FC_A11_M_POWER_CHANGED, nullptr, 0u);
        if (!pwr) {
            uint8_t linkEv[TB376FC_A11_LINK_CHANGED_BYTES];
            tb376fc_wifi_a11_encode_link_changed(1u, -90, -95, 0u, linkEv);
            postWifiKevEvent(TB376FC_A11_M_LINK_CHANGED, linkEv, sizeof(linkEv));
        }
    }
    if (__atomic_exchange_n(&gPendingCountryEv, 0u, __ATOMIC_ACQ_REL) != 0u) {
        postWifiKevEvent(TB376FC_A11_M_COUNTRY_CODE_CHANGED, nullptr, 0u);
    }
    if (!hw_live && __atomic_exchange_n(&gPendingDisassocEv, 0u, __ATOMIC_ACQ_REL) != 0u) {
        tb376fc_wifi_iokit_update_state(gA11 ? gA11->power_on : 1u, 0u);
        uint8_t linkEv[TB376FC_A11_LINK_CHANGED_BYTES];
        tb376fc_wifi_a11_encode_link_changed(1u, -90, -95, 3u, linkEv);
        postWifiKevEvent(TB376FC_A11_M_LINK_CHANGED, linkEv, sizeof(linkEv));
        postWifiKevEvent(TB376FC_A11_M_SSID_CHANGED, nullptr, 0u);
        postWifiKevEvent(TB376FC_A11_M_BSSID_CHANGED, nullptr, 0u);
    }
    if (__atomic_load_n(&gPendingScanDoneNow, __ATOMIC_ACQUIRE) != 0u && gA11StateLock != nullptr) {
        if (__atomic_load_n(&gWifiPsRt.ps.wpss_fatal, __ATOMIC_ACQUIRE) != 0u) {
            IOLockLock(gA11StateLock);
            gWifiScanPacer.pending = 0u;
            gWifiScanPacer.deferred_in_sleep = 0u;
            __atomic_store_n(&gPendingScanDoneNow, 0u, __ATOMIC_RELEASE);
            IOLockUnlock(gA11StateLock);
            const uint32_t scanSt = 0u;
            postWifiKevEvent(TB376FC_A11_M_SCAN_DONE, &scanSt, sizeof(scanSt));
        } else {
            const uint32_t psMode = queryEffectiveWifiPsMode();
            const bool asleep = isWifiSleepScanSuppressedNow();
            if (asleep) {
                dropStaleBgHwScanReq();
            }
            const uint64_t nowMs = wifiNowMs();
            IOLockLock(gA11StateLock);
            const bool fireNow = tb376fc_wifi_ps_scan_pacer_poll(&gWifiScanPacer, psMode, asleep, nowMs);
            if (fireNow) {
                clampBgRescanAfterMsLocked(nowMs);
                __atomic_store_n(&gPendingScanDoneNow, 0u, __ATOMIC_RELEASE);
            } else {
                __atomic_store_n(&gPendingScanDoneAtMs, gWifiScanPacer.ready_at_ms, __ATOMIC_RELEASE);
            }
            IOLockUnlock(gA11StateLock);
            if (fireNow) {
                const uint32_t scanSt = 0u;
                postWifiKevEvent(TB376FC_A11_M_SCAN_DONE, &scanSt, sizeof(scanSt));
            }
        }
    }
    if (!hw_live && __atomic_exchange_n(&gPendingAssocEv, 0u, __ATOMIC_ACQ_REL) != 0u) {
        IOLog("[tb376fc-wifi-a11] fallback ASSOC req (no live HW) -> posting ASSOC_DONE(fail=2)\n");
        IOSleep(100);
        commitAssocFailToA11(TB376FC_A11_ASSOC_RES_UNSPEC_FAIL, 1u);
    }
}

static errno_t wifiSetBpfTap(ifnet_t /*ifp*/, bpf_tap_mode mode, bpf_packet_func callback) {
    gA80211BpfTapMode = mode;
    gA80211BpfTapFn = (mode != BPF_MODE_DISABLED) ? callback : nullptr;
    return 0;
}

static errno_t wcnEn1Output(ifnet_t ifp, mbuf_t m) {
    if (m) {
        const size_t n = mbuf_pkthdr_len(m);
        bpf_packet_func tap = gA80211BpfTapFn;
        if (tap && (gA80211BpfTapMode == BPF_MODE_OUTPUT || gA80211BpfTapMode == BPF_MODE_INPUT_OUTPUT)) {
            (void)tap(ifp, m);
        } else {
            bpf_tap_out(ifp, DLT_EN10MB, m, nullptr, 0);
        }
        bool enqueued = false;
        const bool authNow = (__atomic_load_n(&gWifiAssoc.authorized, __ATOMIC_ACQUIRE) != 0u);
        if (authNow && n >= ETHER_HDR_LEN && n <= kWifiEn1MaxFrame) {
            uint8_t tmp[kWifiEn1MaxFrame];
            if (mbuf_copydata(m, 0, n, tmp) == 0) {
                enqueued = en1TxQueuePush(tmp, n);
            }
        }
        mbuf_freem(m);
        ifnet_stat_increment_out(
            ifp,
            enqueued ? 1 : 0,
            enqueued ? static_cast<uint32_t>(n) : 0u,
            (authNow && !enqueued) ? 1 : 0);
    }
    return 0;
}

static bool suppressBootArgDisassocIoctl(bool is_set, int32_t req_type) {
    if (!tb376fc_wifi_ps_should_ignore_bootarg_disassoc(is_set, req_type, gAssoc.target_ssid_len)) {
        return false;
    }
    static volatile uint32_t gBootArgDisassocLogBudget = 4u;
    if (__atomic_load_n(&gBootArgDisassocLogBudget, __ATOMIC_RELAXED) > 0u) {
        __atomic_fetch_sub(&gBootArgDisassocLogBudget, 1u, __ATOMIC_RELAXED);
        IOLog("[tb376fc-wifi-a11] boot-arg ssid active: ignored BFU disassoc ioc=%d\n", req_type);
    }
    return true;
}

static errno_t handleApple80211Ioctl(bool is_set, void *data) {
    if (!gWifiSettingsEnabled || !gA11 || !gA11IoBuf || !gA11StateLock || !gA11IoLock || !data) {
        return EOPNOTSUPP;
    }
    Tb376fcApple80211Req64 *req = static_cast<Tb376fcApple80211Req64 *>(data);
    const int32_t req_type = req->req_type;
    int32_t req_val = req->req_val;
    uint32_t req_len = req->req_len;
    const user_addr_t uptr = static_cast<user_addr_t>(req->req_data);

    IOLockLock(gA11IoLock);
    uint8_t *kbuf = nullptr;
    uint32_t copy_in_len = 0u;
    uint32_t cap = 0u;

    if (uptr != 0ull && req_len > 0u) {
        if (req_len <= kA11IoBufCap) {
            kbuf = gA11IoBuf;
            cap = req_len;
            /* Copy in for SET requests AND for GET SCAN_RESULT (carries 64B scan UUID at +2188) */
            if (is_set || req_type == TB376FC_A11_IOC_SCAN_RESULT) {
                copy_in_len = req_len;
                const int crc = copyin(uptr, kbuf, copy_in_len);
                if (crc != 0) {
                    IOLockUnlock(gA11IoLock);
                    return crc;
                }
            } else {
                wcnZero(kbuf, req_len);
            }
        } else if (is_set && req_type == TB376FC_A11_IOC_SET_PROPERTY) {
            /* Binary property plists > 6 KiB accepted without copyin */
            kbuf = nullptr;
            cap = 0u;
        } else {
            IOLockUnlock(gA11IoLock);
            return EINVAL;
        }
    }

    uint32_t actions = 0u;
    const uint64_t nowMs = wifiNowMs();
    IOLockLock(gA11StateLock);
    int rc = TB376FC_A11_ERR_OK;
    if (!suppressBootArgDisassocIoctl(is_set, req_type)) {
        rc = tb376fc_wifi_a11_handle_ioctl(
            gA11, is_set ? 1 : 0, req_type, &req_val, kbuf, &req_len, cap, nowMs, &actions);
        if ((actions & (TB376FC_A11_ACT_POST_SCAN_DONE_NOW | TB376FC_A11_ACT_START_HW_SCAN |
                        TB376FC_A11_ACT_SCAN_INTERACTIVE)) != 0u) {
            scheduleScanActionsLocked(actions, nowMs);
        }
    }
    IOLockUnlock(gA11StateLock);

    int out_rc = rc;
    if (out_rc == 0 && !is_set) {
        req->req_val = req_val;
        req->req_len = req_len;
        if (kbuf != nullptr && uptr != 0ull && req_len > 0u && req_len <= cap) {
            const int corc = copyout(kbuf, uptr, req_len);
            if (corc != 0) out_rc = corc;
        }
    }
    IOLockUnlock(gA11IoLock);

    /* Signal worker / post immediate events outside all locks */
    const bool hasUrgent =
        (actions & (TB376FC_A11_ACT_POWER_CHANGED | TB376FC_A11_ACT_COUNTRY_CHANGED |
                    TB376FC_A11_ACT_DISASSOC_REQ | TB376FC_A11_ACT_ASSOC_REQ)) != 0u;
    const bool hasScanAct =
        (actions & (TB376FC_A11_ACT_POST_SCAN_DONE_NOW | TB376FC_A11_ACT_START_HW_SCAN)) != 0u ||
        ((actions & TB376FC_A11_ACT_SCAN_INTERACTIVE) != 0u &&
         __atomic_load_n(&gPendingScanDoneNow, __ATOMIC_ACQUIRE) != 0u);
    if ((actions & TB376FC_A11_ACT_POWER_CHANGED) != 0u) {
        __atomic_store_n(&gPendingPowerEv, 1u, __ATOMIC_RELEASE);
    }
    if ((actions & TB376FC_A11_ACT_COUNTRY_CHANGED) != 0u) {
        __atomic_store_n(&gPendingCountryEv, 1u, __ATOMIC_RELEASE);
    }
    if ((actions & TB376FC_A11_ACT_DISASSOC_REQ) != 0u) {
        __atomic_store_n(&gPendingDisassocEv, 1u, __ATOMIC_RELEASE);
    }
    if ((actions & TB376FC_A11_ACT_ASSOC_REQ) != 0u) {
        __atomic_store_n(&gPendingAssocEv, 1u, __ATOMIC_RELEASE);
    }
    const bool asleepNow = isWifiSleepScanSuppressedNow();
    if (tb376fc_wifi_ps_should_wake_svc_on_ioctl(
            __atomic_load_n(&gWifiPsRt.ps.fsm_state, __ATOMIC_ACQUIRE),
            asleepNow, hasUrgent, hasScanAct)) {
        wifiSvcWakeLoop();
    }
    const bool bsdCrit =
        req_type == TB376FC_A11_IOC_ASSOCIATE ||
        req_type == TB376FC_A11_IOC_DISASSOCIATE ||
        req_type == TB376FC_A11_IOC_DEAUTH ||
        (is_set && req_type == TB376FC_A11_IOC_POWER);
    const bool expectedUnassocEio =
        (!is_set && out_rc == TB376FC_A11_ERR_EIO &&
         (req_type == TB376FC_A11_IOC_SCAN_RESULT ||
          req_type == TB376FC_A11_IOC_CURRENT_NETWORK ||
          req_type == TB376FC_A11_IOC_BSSID));
    const bool expectedUnsupBgscan =
        ((req_type == TB376FC_A11_IOC_BACKGROUND_SCAN ||
          req_type == TB376FC_A11_IOC_P2P_DISCOVERY_450) &&
         out_rc == TB376FC_A11_ERR_EOPNOTSUPP);
    const bool bsdErr = (out_rc != 0 && !expectedUnassocEio && !expectedUnsupBgscan);
    if (bsdCrit || bsdErr) {
        static volatile uint32_t gBsdDiagBudget = 48u;
        static volatile uint64_t gFatalIocDiagLastMs = 0ull;
        bool allowDiagLog = true;
        if (__atomic_load_n(&gWifiPsRt.ps.wpss_fatal, __ATOMIC_ACQUIRE) != 0u) {
            uint64_t prev = __atomic_load_n(&gFatalIocDiagLastMs, __ATOMIC_ACQUIRE);
            uint64_t next = prev;
            if (!tb376fc_wifi_ps_allow_fatal_log(nowMs, &next) ||
                !__atomic_compare_exchange_n(
                    &gFatalIocDiagLastMs, &prev, next, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
                allowDiagLog = false;
            }
        }
        if (allowDiagLog && tb376fc_wifi_consume_log_budget(&gBsdDiagBudget)) {
            IOLog("[tb376fc-wifi-a11] ioc-diag %s(bsd) ioc=%d len=%u val=%d rc=%d\n",
                  is_set ? "SET" : "GET", req_type, req_len, req_val, out_rc);
        }
    }
    maybeLogWifiA11Stats(true);
    return out_rc;
}

extern "C" int tb376fc_wifi_iouc_ioctl(
    int is_set,
    int32_t req_type,
    int32_t *io_val,
    uint8_t *io_buf,
    uint32_t *io_len,
    uint32_t buf_cap,
    uint32_t *out_is_scalar) {
    if (out_is_scalar) *out_is_scalar = 0u;
    if (!gWifiSettingsEnabled || !gA11 || !gA11StateLock) {
        return EOPNOTSUPP;
    }
    __atomic_fetch_add(&gA11IoucCallCount, 1ull, __ATOMIC_RELAXED);

    uint32_t actions = 0u;
    const uint64_t nowMs = wifiNowMs();
    IOLockLock(gA11StateLock);
    int rc = TB376FC_A11_ERR_OK;
    if (!suppressBootArgDisassocIoctl(is_set != 0, req_type)) {
        rc = tb376fc_wifi_a11_handle_ioctl(
            gA11, is_set ? 1 : 0, req_type, io_val, io_buf, io_len, buf_cap, nowMs, &actions);
        if ((actions & (TB376FC_A11_ACT_POST_SCAN_DONE_NOW | TB376FC_A11_ACT_START_HW_SCAN |
                        TB376FC_A11_ACT_SCAN_INTERACTIVE)) != 0u) {
            scheduleScanActionsLocked(actions, nowMs);
        }
    }
    IOLockUnlock(gA11StateLock);

    if (out_is_scalar && (actions & TB376FC_A11_ACT_SCALAR_OUT) != 0u) {
        *out_is_scalar = 1u;
    }

    const bool hasUrgent =
        (actions & (TB376FC_A11_ACT_POWER_CHANGED | TB376FC_A11_ACT_COUNTRY_CHANGED |
                    TB376FC_A11_ACT_DISASSOC_REQ | TB376FC_A11_ACT_ASSOC_REQ)) != 0u;
    const bool hasScanAct =
        (actions & (TB376FC_A11_ACT_POST_SCAN_DONE_NOW | TB376FC_A11_ACT_START_HW_SCAN)) != 0u ||
        ((actions & TB376FC_A11_ACT_SCAN_INTERACTIVE) != 0u &&
         __atomic_load_n(&gPendingScanDoneNow, __ATOMIC_ACQUIRE) != 0u);
    if ((actions & TB376FC_A11_ACT_POWER_CHANGED) != 0u) {
        __atomic_store_n(&gPendingPowerEv, 1u, __ATOMIC_RELEASE);
    }
    if ((actions & TB376FC_A11_ACT_COUNTRY_CHANGED) != 0u) {
        __atomic_store_n(&gPendingCountryEv, 1u, __ATOMIC_RELEASE);
    }
    if ((actions & TB376FC_A11_ACT_DISASSOC_REQ) != 0u) {
        __atomic_store_n(&gPendingDisassocEv, 1u, __ATOMIC_RELEASE);
    }
    if ((actions & TB376FC_A11_ACT_ASSOC_REQ) != 0u) {
        __atomic_store_n(&gPendingAssocEv, 1u, __ATOMIC_RELEASE);
    }
    if (tb376fc_wifi_ps_should_wake_svc_on_ioctl(
            __atomic_load_n(&gWifiPsRt.ps.fsm_state, __ATOMIC_ACQUIRE),
            isWifiSleepScanSuppressedNow(), hasUrgent, hasScanAct)) {
        wifiSvcWakeLoop();
    }
    maybeLogWifiA11Stats(true);
    return rc;
}

#ifndef IFM_IEEE80211
#define IFM_IEEE80211 0x00000080
#endif

static errno_t wcnEn1Ioctl(ifnet_t ifp, unsigned long cmd, void *data) {
    if (cmd == TB376FC_SIOCGA80211) {
        return handleApple80211Ioctl(false, data);
    }
    if (cmd == TB376FC_SIOCSA80211) {
        return handleApple80211Ioctl(true, data);
    }
    if (cmd == SIOCGIFMEDIA || cmd == SIOCGIFXMEDIA
#if defined(SIOCGIFMEDIA64)
        || cmd == SIOCGIFMEDIA64
#endif
#if defined(SIOCGIFXMEDIA64)
        || cmd == SIOCGIFXMEDIA64
#endif
    ) {
        struct ifmediareq *ifmr = static_cast<struct ifmediareq *>(data);
        if (!ifmr) return EINVAL;
        const bool up = (__atomic_load_n(&gWifiAssoc.authorized, __ATOMIC_ACQUIRE) != 0u);
        const int mediaWord = gWifiSettingsEnabled ? (IFM_IEEE80211 | IFM_AUTO)
                                                   : (IFM_ETHER | IFM_AUTO);
        if (gWifiSettingsEnabled) {
            __atomic_fetch_add(&gA11MediaIoctlCount, 1ull, __ATOMIC_RELAXED);
            ifmr->ifm_current = IFM_IEEE80211 | IFM_AUTO;
            ifmr->ifm_active = up ? (IFM_IEEE80211 | IFM_AUTO) : IFM_IEEE80211;
        } else {
            ifmr->ifm_current = IFM_ETHER | IFM_AUTO;
            ifmr->ifm_active = up ? (IFM_ETHER | IFM_1000_T | IFM_FDX) : IFM_ETHER;
        }
        /* configd KernelEventMonitor REQUIRES rc==0, ifm_count>=1, and (AVALID|ACTIVE) to launch DHCP! */
        ifmr->ifm_status = up ? (IFM_AVALID | IFM_ACTIVE) : IFM_AVALID;
        const int callerCap = ifmr->ifm_count;
        ifmr->ifm_count = 1;
        if (ifmr->ifm_ulist != nullptr && callerCap > 0) {
            const int cerr = copyout(&mediaWord, reinterpret_cast<user_addr_t>(ifmr->ifm_ulist), sizeof(mediaWord));
            if (cerr != 0) return cerr;
        }
        return 0;
    }
    struct ifreq *ifr = static_cast<struct ifreq *>(data);
    switch (cmd) {
    case SIOCSIFADDR:
        ifnet_set_flags(ifp, IFF_UP | IFF_RUNNING, IFF_UP | IFF_RUNNING);
        return 0;
    case SIOCSIFFLAGS:
    case SIOCADDMULTI:
    case SIOCDELMULTI:
        return 0;
    case SIOCSIFMTU:
        if (!ifr || ifr->ifr_mtu < 68 || ifr->ifr_mtu > 1500) return EINVAL;
        return ifnet_set_mtu(ifp, static_cast<u_int32_t>(ifr->ifr_mtu));
    case SIOCSIFLLADDR: {
        if (!ifr || ifr->ifr_addr.sa_len != 6u) return EINVAL;
        const bool hwMacValid = (gWmi.sta_mac[0] | gWmi.sta_mac[1] | gWmi.sta_mac[2] |
                                 gWmi.sta_mac[3] | gWmi.sta_mac[4] | gWmi.sta_mac[5]) != 0u;
        if (hwMacValid && wcnCmp(ifr->ifr_addr.sa_data, gWmi.sta_mac, 6u) != 0) {
            static volatile uint32_t gLladdrRejLog = 4u;
            if (tb376fc_wifi_consume_log_budget(&gLladdrRejLog)) {
                const uint8_t *m = reinterpret_cast<const uint8_t *>(ifr->ifr_addr.sa_data);
                IOLog("[tb376fc-wifi] SIOCSIFLLADDR reject %02x:%02x:%02x:%02x:%02x:%02x (keep hw STA MAC)\n",
                      m[0], m[1], m[2], m[3], m[4], m[5]);
            }
            return EOPNOTSUPP;
        }
        return ifnet_set_lladdr(ifp, ifr->ifr_addr.sa_data, 6u);
    }
    default:
        return EOPNOTSUPP;
    }
}

static void attachWifiEn1Interface(const uint8_t mac[6]) {
    if (gWifiEn1Ifp != nullptr) return;
    if (gWifiSettingsEnabled) {
        initWifiSettingsSubsystem(mac);
        (void)tb376fc_wifi_iokit_publish(mac);
    } else {
        if (IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane)) {
            (void)chosen->setProperty("mac-address-wifi0", const_cast<uint8_t *>(mac), 6u);
            chosen->release();
        }
        if (IOService *provider = IOService::getResourceService()) {
            IOService *svc = OSTypeAlloc(IOService);
            if (svc) {
                if (svc->init()) {
                    svc->setName("wlan");
                    svc->setProperty("compatible", "qcom,wcn7750");
                    svc->setProperty("BSD Name", "en1");
                    svc->setProperty("IOMACAddress", const_cast<uint8_t *>(mac), 6u);
                    if (svc->attach(provider)) svc->registerService();
                }
                svc->release();
            }
        }
    }
    struct ifnet_init_eparams ep;
    wcnZero(&ep, sizeof(ep));
    ep.ver = IFNET_INIT_CURRENT_VERSION;
    ep.len = sizeof(ep);
    ep.flags = gWifiSettingsEnabled ? (IFNET_INIT_LEGACY | IFNET_INIT_NX_NOAUTO) : IFNET_INIT_LEGACY;
    ep.name = "en";
    ep.unit = 1;
    ep.type = IFT_ETHER;
    ep.family = IFNET_FAMILY_ETHERNET;
    if (gWifiSettingsEnabled) {
        ep.subfamily = IFNET_SUBFAMILY_WIFI;
    }
    ep.output = wcnEn1Output;
    ep.ioctl = wcnEn1Ioctl;
    ep.demux = ether_demux;
    ep.add_proto = ether_add_proto;
    ep.del_proto = ether_del_proto;
    ep.check_multi = ether_check_multi;
    ep.framer_extended = ether_frameout_extended;
    if (gWifiSettingsEnabled) {
        ep.set_bpf_tap = wifiSetBpfTap;
    }
    static const uint8_t kBcast[6] = {0xffu,0xffu,0xffu,0xffu,0xffu,0xffu};
    ep.broadcast_addr = kBcast;
    ep.broadcast_len = 6u;
    if (ifnet_allocate_extended(&ep, &gWifiEn1Ifp) == 0 && gWifiEn1Ifp) {
        (void)ifnet_set_mtu(gWifiEn1Ifp, 1500u);
        (void)ifnet_set_hdrlen(gWifiEn1Ifp, ETHER_HDR_LEN);
        (void)ifnet_set_addrlen(gWifiEn1Ifp, ETHER_ADDR_LEN);
        (void)ifnet_set_baudrate(gWifiEn1Ifp, UINT64_C(144000000));
        const uint32_t initFlags = gWifiSettingsEnabled
            ? (IFF_UP | IFF_RUNNING | IFF_BROADCAST | IFF_SIMPLEX | IFF_MULTICAST)
            : (IFF_BROADCAST | IFF_SIMPLEX | IFF_MULTICAST);
        (void)ifnet_set_flags(gWifiEn1Ifp, initFlags, 0xffffu);
        if (ifnet_attach(gWifiEn1Ifp, nullptr) == 0) {
            /* MUST set lladdr AFTER ifnet_attach (kpi_interface.c:2406 rejects IFRF_EMBRYONIC
             * with ENXIO, and kpi_interface.c:2399 requires if_addrlen == 6!) */
            const errno_t llRc = ifnet_set_lladdr(gWifiEn1Ifp, mac, ETHER_ADDR_LEN);
            (void)bpfattach(gWifiEn1Ifp, DLT_EN10MB, ETHER_HDR_LEN);
            (void)ether_attach_inet(gWifiEn1Ifp, PF_INET);
            (void)ether_attach_inet6(gWifiEn1Ifp, PF_INET6);
            IOLog("[tb376fc-wifi] BSD en1 attached (settings=%u alen=%u llrc=%d MAC %02x:%02x:%02x:%02x:%02x:%02x)\n",
                  gWifiSettingsEnabled, static_cast<unsigned>(ifnet_addrlen(gWifiEn1Ifp)), static_cast<int>(llRc),
                  mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
        }
    }
}

static uint32_t queryWifiSettingsBootArg(void) {
    uint32_t v = 0u;
    if (PE_parse_boot_argn("tb376fc-wifi-settings", &v, sizeof(v)) && v != 0u) {
        return 1u;
    }
    return 0u;
}

static Tb376fcWifiBootMode queryLiveBootMode(void) {
    const char *cmdline = PE_boot_args();
    if (!cmdline) {
        return TB376FC_WIFI_MODE_OFF;
    }
    gWifiSettingsEnabled = queryWifiSettingsBootArg();
    (void)tb376fc_wifi_extract_boot_arg_str(
        cmdline, "tb376fc-wifi-ssid", gAssoc.target_ssid, sizeof(gAssoc.target_ssid));
    /* Decode %20 / '+' spaces in boot-arg SSID (e.g. tb376fc-wifi-ssid=TestAP%205G -> "TestAP 5G") */
    {
        size_t r = 0u, w = 0u;
        while (gAssoc.target_ssid[r] != '\0' && w + 1u < sizeof(gAssoc.target_ssid)) {
            if (gAssoc.target_ssid[r] == '%' && gAssoc.target_ssid[r + 1u] == '2' && gAssoc.target_ssid[r + 2u] == '0') {
                gAssoc.target_ssid[w++] = ' ';
                r += 3u;
            } else if (gAssoc.target_ssid[r] == '+') {
                gAssoc.target_ssid[w++] = ' ';
                ++r;
            } else {
                gAssoc.target_ssid[w++] = gAssoc.target_ssid[r++];
            }
        }
        gAssoc.target_ssid[w] = '\0';
        gAssoc.target_ssid_len = static_cast<uint8_t>(w);
    }
    (void)tb376fc_wifi_extract_boot_arg_str(
        cmdline, "tb376fc-wifi-psk", gAssoc.passphrase, sizeof(gAssoc.passphrase));
    gAssoc.passphrase_len = static_cast<uint8_t>(wcnStrLen(gAssoc.passphrase));
    Tb376fcWifiBootMode mode = tb376fc_wifi_resolve_boot_mode(cmdline);
    if (gWifiSettingsEnabled && mode < TB376FC_WIFI_MODE_STAGE3) {
        mode = TB376FC_WIFI_MODE_STAGE3;
    }
    return mode;
}

static WcnDmaBuf gPtPoolDma;
static WcnDmaBuf gPhyUcodeDma;
static WcnDmaBuf gAuxUcodeDma;
static WcnDmaBuf gMetaDma;
static WcnDmaBuf gCePoolDma;
static WcnDmaBuf gHostMemDmas[TB376FC_WIFI_MAX_HOST_MEM_CHUNKS];
static uint32_t gHostMemDmaCnt = 0u;
static WcnDmaBuf gCeRingDma;
static WcnMmioWin gCeRingNcWin;
static Tb376fcIpc2SmmuDomain gCb10Dom;
static WcnGlinkQrtrCtx gGlinkQrtr;
static WcnMmioWin gBarWin;

/* Strip Gunyah EL2-trapped TCSR_MUTEX [0x01f40000, 0x01f60000) while forwarding IPCC/SMMU MMIO cleanly */
static int safeMmioRead32(void *ctx, uint64_t pa, uint32_t *out_val) {
    if (pa >= 0x01f40000ull && pa < 0x01f60000ull) {
        if (out_val) *out_val = TB376FC_IPC2_TCSR_MUTEX_APPS_PID;
        return TB376FC_IPC2_OK;
    }
    const Tb376fcIpc2MmioOps *raw = static_cast<const Tb376fcIpc2MmioOps *>(ctx);
    return (raw && raw->read32) ? raw->read32(raw->ctx, pa, out_val) : TB376FC_IPC2_ERR_ARG;
}

static int safeMmioWrite32(void *ctx, uint64_t pa, uint32_t val) {
    if (pa >= 0x01f40000ull && pa < 0x01f60000ull) {
        return TB376FC_IPC2_OK;
    }
    const Tb376fcIpc2MmioOps *raw = static_cast<const Tb376fcIpc2MmioOps *>(ctx);
    return (raw && raw->write32) ? raw->write32(raw->ctx, pa, val) : TB376FC_IPC2_ERR_ARG;
}

static void safeMmioDsb(void *ctx) {
    const Tb376fcIpc2MmioOps *raw = static_cast<const Tb376fcIpc2MmioOps *>(ctx);
    if (raw && raw->dsb) raw->dsb(raw->ctx);
}

static void safeMmioUdelay(void *ctx, uint32_t usec) {
    const Tb376fcIpc2MmioOps *raw = static_cast<const Tb376fcIpc2MmioOps *>(ctx);
    if (raw && raw->udelay) raw->udelay(raw->ctx, usec);
}

static void safeMmioCacheClean(void *ctx, void *va, uint64_t pa, size_t bytes) {
    const Tb376fcIpc2MmioOps *raw = static_cast<const Tb376fcIpc2MmioOps *>(ctx);
    if (raw && raw->cache_clean) raw->cache_clean(raw->ctx, va, pa, bytes);
}

static void safeMmioCacheInval(void *ctx, void *va, uint64_t pa, size_t bytes) {
    const Tb376fcIpc2MmioOps *raw = static_cast<const Tb376fcIpc2MmioOps *>(ctx);
    if (raw && raw->cache_invalidate) raw->cache_invalidate(raw->ctx, va, pa, bytes);
}

static void wrapNoTcsrMmioOps(const Tb376fcIpc2MmioOps *raw, Tb376fcIpc2MmioOps *out) {
    wcnZero(out, sizeof(*out));
    out->ctx = const_cast<Tb376fcIpc2MmioOps *>(raw);
    out->read32 = safeMmioRead32;
    out->write32 = safeMmioWrite32;
    out->dsb = safeMmioDsb;
    out->udelay = safeMmioUdelay;
    out->cache_clean = safeMmioCacheClean;
    out->cache_invalidate = safeMmioCacheInval;
}

static void wifiDrvWorkerBody(void) {
    /* Signal tb376fc_wifi_stage1_done once WLFW RPMh/QMP/PAS bringup completes (or on any
     * early exit) so Audio's event-driven stagger never waits beyond Wi-Fi WLFW init. */
    struct WifiStage1DoneGuard {
        bool signaled;
        WifiStage1DoneGuard() : signaled(false) {}
        void signal() {
            if (!signaled) {
                signaled = true;
                __atomic_store_n(&tb376fc_wifi_stage1_done, 1u, __ATOMIC_RELEASE);
            }
        }
        ~WifiStage1DoneGuard() { signal(); }
    } stage1DoneGuard;

    /* Wait 2.5s for 05ac:12a8 USB console, then ALWAYS start Wi-Fi first (overridable via
     * tb376fc-wifi-delay-ms=N). Silicon bringup proved clean WPSS PAS + WLFW/CE init before
     * Audio touches APPS_RSC/AOP_QMP/CB11; Audio staggers behind Wi-Fi when both are active. */
    uint32_t delayMs = 2500u;
    uint32_t overrideDelay = 0u;
    if (PE_parse_boot_argn("tb376fc-wifi-delay-ms", &overrideDelay, sizeof(overrideDelay))) {
        delayMs = (overrideDelay <= 60000u) ? overrideDelay : 60000u;
    }
    IOSleep(delayMs);
    const Tb376fcWifiBootMode mode = static_cast<Tb376fcWifiBootMode>(tb376fc_wifi_boot_mode);
    const uint32_t maxStep = queryMaxStepGate();
    uint32_t step = 0u;
    IOLog("[tb376fc-wifi] worker starting mode=%u max_step=%u delay_ms=%u\n",
          static_cast<uint32_t>(mode), maxStep, delayMs);
    if (maxStep != 0u) {
        IOSleep(80);
    }

    /* 1) Wait up to 8s for UFS SHNGFW01 container + QCOM IPC2 foundation */
    for (uint32_t i = 0u; i < 160u && tb376fc_ufs_fw_ready() == 0; ++i) {
        IOSleep(50);
    }
    if (tb376fc_ufs_fw_ready() == 0) {
        IOLog("[tb376fc-wifi] SHNGFW01 UFS container not ready — aborting fail-closed\n");
        IOSleep(80);
        tb376fc_wifi_last_rc = TB376FC_WIFI_ERR_FW_MISSING;
        return;
    }
    if (!wcnStepGateAndFlush(++step, maxStep, "tb376fc_ipc2_start + SHNGFW01 fw check")) {
        tb376fc_wifi_last_rc = TB376FC_WIFI_OK;
        return;
    }
    (void)tb376fc_ipc2_start();
    const Tb376fcIpc2MmioOps *rawIpcMmio = tb376fc_ipc2_get_mmio_ops();
    const Tb376fcIpc2SmcOps *ipcSmc = tb376fc_ipc2_get_smc_ops();
    void *smemVirt = nullptr;
    size_t smemBytes = 0u;
    if (!rawIpcMmio || !ipcSmc || tb376fc_ipc2_get_smem_region(&smemVirt, &smemBytes) != TB376FC_IPC2_OK) {
        IOLog("[tb376fc-wifi] tb376fc_ipc2 not active (ensure boot-arg tb376fc-ipc2=1)\n");
        IOSleep(80);
        tb376fc_wifi_last_rc = TB376FC_WIFI_ERR_NOT_READY;
        return;
    }
    Tb376fcIpc2MmioOps safeMmioBuf;
    wrapNoTcsrMmioOps(rawIpcMmio, &safeMmioBuf);
    const Tb376fcIpc2MmioOps *ipcMmio = &safeMmioBuf;

    /* 2) Load persist Wi-Fi MAC if present, else LAA fallback MAC */
    wcnCopy(gWmi.sta_mac, kDefaultStaMac, 6u);
    uint8_t macTmp[256];
    size_t macSz = 0u;
    if (tb376fc_ufs_fw_read("wcn7750/mnt/vendor/persist/wcn7750/wlan_mac.bin", macTmp, sizeof(macTmp), &macSz) == TB376FC_UFS_FW_OK ||
        tb376fc_ufs_fw_read("wcn7750/wlan_mac.bin", macTmp, sizeof(macTmp), &macSz) == TB376FC_UFS_FW_OK) {
        (void)tb376fc_wifi_parse_persist_mac(macTmp, macSz, gWmi.sta_mac);
    }
    wcnCopy(gAssoc.sta_mac, gWmi.sta_mac, 6u);

    /* 3) Stage raw phy_ucode.elf & aux_ucode.elf into 36-bit DMA buffers + program CB10 SMMU */
    size_t phySz = 0u, auxSz = 0u, mdtSz = 0u;
    if (tb376fc_ufs_fw_read("wcn7750/phy_ucode.elf", nullptr, 0u, &phySz) != TB376FC_UFS_FW_OK ||
        tb376fc_ufs_fw_read("wcn7750/aux_ucode.elf", nullptr, 0u, &auxSz) != TB376FC_UFS_FW_OK ||
        tb376fc_ufs_fw_read("wcn7750/wpss.mdt", nullptr, 0u, &mdtSz) != TB376FC_UFS_FW_OK ||
        phySz == 0u || auxSz == 0u || mdtSz == 0u) {
        tb376fc_wifi_last_rc = TB376FC_WIFI_ERR_FW_MISSING;
        return;
    }
    if (!allocDma36(256u * 4096u, &gPtPoolDma) ||
        !allocDma36(phySz, &gPhyUcodeDma) ||
        !allocDma36(auxSz, &gAuxUcodeDma) ||
        !allocDma36(65536u, &gMetaDma) ||
        !allocDma36(262144u, &gCeRingDma) ||
        !allocDma36(2048u * 1024u, &gCePoolDma) ||
        !allocDma36(1536u * 1024u, &gDpPoolDma) ||
        !mapMmio(gCeRingDma.pa, gCeRingDma.bytes, kIOMapWriteCombineCache, &gCeRingNcWin)) {
        tb376fc_wifi_last_rc = TB376FC_WIFI_ERR_NO_SPACE;
        return;
    }
    size_t got = 0u;
    (void)tb376fc_ufs_fw_read("wcn7750/phy_ucode.elf", gPhyUcodeDma.va, gPhyUcodeDma.bytes, &got);
    wcnCacheCleanInv(gPhyUcodeDma.va, got);
    (void)tb376fc_ufs_fw_read("wcn7750/aux_ucode.elf", gAuxUcodeDma.va, gAuxUcodeDma.bytes, &got);
    wcnCacheCleanInv(gAuxUcodeDma.va, got);

    if (!wcnStepGateAndFlush(++step, maxStep, "APPS_SMMU CB10 Stage-1 map + program_bank")) {
        tb376fc_wifi_last_rc = TB376FC_WIFI_OK;
        return;
    }

    Tb376fcIpc2SmmuBankInfo b10Info, b10Direct;
    (void)tb376fc_ipc2_smmu_probe_bank_ro(ipcMmio, TB376FC_WIFI_SMMU_BANK_CB10, TB376FC_WIFI_SMMU_SID_WCN7750, &b10Info);
    (void)tb376fc_ipc2_smmu_probe_bank_ro(ipcMmio, TB376FC_WIFI_SMMU_BANK_CB10, TB376FC_WIFI_SMMU_SID_DIRECT_LINK, &b10Direct);
    const int32_t slotWcn = (b10Info.matched_smr_slot >= 0) ? b10Info.matched_smr_slot : 60;
    const int32_t slotDir = (b10Direct.matched_smr_slot >= 0) ? b10Direct.matched_smr_slot : 61;

    if (tb376fc_ipc2_smmu_domain_init_pcie_qtb(
            &gCb10Dom, gPtPoolDma.va, gPtPoolDma.pa, gPtPoolDma.bytes, slotWcn, slotDir) != TB376FC_IPC2_OK ||
        tb376fc_ipc2_smmu_map_range(
            &gCb10Dom, TB376FC_WIFI_MSI_IOVA_IPA, TB376FC_WIFI_MSI_PAGE_PA, TB376FC_WIFI_MSI_IOVA_IPA_SIZE,
            TB376FC_IPC2_SMMU_PERM_RW, TB376FC_IPC2_SMMU_ATTR_DEVICE, false) != TB376FC_IPC2_OK ||
        tb376fc_ipc2_smmu_map_range(
            &gCb10Dom, TB376FC_WIFI_IOVA_PHY_UCODE, gPhyUcodeDma.pa, gPhyUcodeDma.bytes,
            TB376FC_IPC2_SMMU_PERM_RW, TB376FC_IPC2_SMMU_ATTR_WB, false) != TB376FC_IPC2_OK ||
        tb376fc_ipc2_smmu_map_range(
            &gCb10Dom, TB376FC_WIFI_IOVA_AUX_UCODE, gAuxUcodeDma.pa, gAuxUcodeDma.bytes,
            TB376FC_IPC2_SMMU_PERM_RW, TB376FC_IPC2_SMMU_ATTR_WB, false) != TB376FC_IPC2_OK ||
        tb376fc_ipc2_smmu_map_range(
            &gCb10Dom, TB376FC_WIFI_IOVA_CE_RING_NC, gCeRingDma.pa, gCeRingDma.bytes,
            TB376FC_IPC2_SMMU_PERM_RW, TB376FC_IPC2_SMMU_ATTR_NC, false) != TB376FC_IPC2_OK ||
        tb376fc_ipc2_smmu_map_range(
            &gCb10Dom, TB376FC_WIFI_IOVA_CE_POOL, gCePoolDma.pa, gCePoolDma.bytes,
            TB376FC_IPC2_SMMU_PERM_RW, TB376FC_IPC2_SMMU_ATTR_WB, false) != TB376FC_IPC2_OK ||
        tb376fc_ipc2_smmu_map_range(
            &gCb10Dom, kWifiIovaDpPool, gDpPoolDma.pa, gDpPoolDma.bytes,
            TB376FC_IPC2_SMMU_PERM_RW, TB376FC_IPC2_SMMU_ATTR_WB, false) != TB376FC_IPC2_OK) {
        tb376fc_wifi_last_rc = TB376FC_WIFI_ERR_SMMU;
        return;
    }
    gCeRingDma.iova = TB376FC_WIFI_IOVA_CE_RING_NC;
    gCePoolDma.iova = TB376FC_WIFI_IOVA_CE_POOL;
    gDpPoolDma.iova = kWifiIovaDpPool;
    gCb10Dom.alloc_cursor = TB376FC_WIFI_IOVA_HOST_MEM_POOL;
    if (tb376fc_ipc2_smmu_program_bank(ipcMmio, &gCb10Dom) != TB376FC_IPC2_OK) {
        tb376fc_wifi_last_rc = TB376FC_WIFI_ERR_SMMU;
        return;
    }
    uint32_t sgfsr = 0u, cbFsr = 0u;
    uint64_t cbFar = 0ull;
    (void)tb376fc_ipc2_smmu_check_faults_ro(
        ipcMmio, gCb10Dom.bank, gCb10Dom.global_pages_cached, gCb10Dom.hw_page_size_cached, &sgfsr, &cbFsr, &cbFar);
    tb376fc_wifi_smmu_sgfsr = sgfsr;
    tb376fc_wifi_smmu_cb10_fsr = cbFsr;

    /* 4) Vote RPMh CX/MX + 5 VRM rails + BCM + AOP QMP CPR/load_state + assert TLMM GPIO 35 (wlan-en) */
    WcnMmioWin rscWin, qmpWin, tlmmWin;
    wcnZero(&rscWin, sizeof(rscWin)); wcnZero(&qmpWin, sizeof(qmpWin)); wcnZero(&tlmmWin, sizeof(tlmmWin));
    auto cleanupWins = [&]() {
        unmapMmio(&tlmmWin);
        unmapMmio(&qmpWin);
        unmapMmio(&rscWin);
    };

    if (!wcnStepGateAndFlush(++step, maxStep, "APPS_RSC 0x17a20000 CX/MX + 5 VRM rails + BCM")) {
        tb376fc_wifi_last_rc = TB376FC_WIFI_OK; return;
    }
    if (mapMmio(0x17a20000ull, 0x10000ull, kIOMapInhibitCache, &rscWin)) {
        voteWcnRpmhPowerAndBus(rscWin.va);
    }

    if (!wcnStepGateAndFlush(++step, maxStep, "AOP_QMP 0x0c300000 wlan_pdc s3b.v=952 + load_state wpss=on")) {
        cleanupWins(); tb376fc_wifi_last_rc = TB376FC_WIFI_OK; return;
    }
    if (mapMmio(TB376FC_WIFI_AOP_QMP_PA, 0x1000ull, kIOMapInhibitCache, &qmpWin)) {
        /* TB376FC device-tree has qcom,vreg_ol_cpr = "s3b" + pmxr2230_s3 init-voltage = 952mV. */
        const bool cprOk = aossQmpSend(qmpWin.va, ipcMmio, "{class: wlan_pdc, res: s3b.v, upval: 952}");
        const bool lsOk  = aossQmpSend(qmpWin.va, ipcMmio, "{class: image, res: load_state, name: wpss, val: on}");
        IOLog("[tb376fc-wifi] AOP_QMP cpr=%u load_state_wpss=%u\n", cprOk ? 1u : 0u, lsOk ? 1u : 0u);
    }

    if (!wcnStepGateAndFlush(++step, maxStep, "TLMM 0x0f123000 GPIO 35 (wlan-en) assert")) {
        cleanupWins(); tb376fc_wifi_last_rc = TB376FC_WIFI_OK; return;
    }
    if (mapMmio(TB376FC_WIFI_TLMM_GPIO_BASE, TB376FC_WIFI_TLMM_GPIO_SIZE, kIOMapInhibitCache, &tlmmWin)) {
        assertTlmmWlanEn(tlmmWin.va);
    }

    /* 5) Inspect APPS<->WPSS private SMEM partition + pre-allocate SMP2P 616 (340B) + GLINK 478/479 */
    Tb376fcIpc2SmemPart wpssPart;
    wcnZero(&wpssPart, sizeof(wpssPart));
    const int wpPartRc = tb376fc_ipc2_smem_find_partition(
        smemVirt, smemBytes, TB376FC_IPC2_SMEM_HOST_APPS, TB376FC_IPC2_SMEM_HOST_WPSS, &wpssPart);
    IOLog("[tb376fc-wifi] smem_wpss_part rc=%d valid=%u off=0x%x sz=0x%x unc=0x%x cac=0x%x\n",
          wpPartRc, wpssPart.valid ? 1u : 0u, wpssPart.offset, wpssPart.size,
          wpssPart.offset_free_uncached, wpssPart.offset_free_cached);
    if (maxStep != 0u) {
        IOSleep(80);
    }
    if (wpPartRc != TB376FC_IPC2_OK || !wpssPart.valid) {
        IOLog("[tb376fc-wifi] WPSS private SMEM partition missing — refusing global heap write\n");
        IOSleep(80);
        cleanupWins(); tb376fc_wifi_last_rc = TB376FC_WIFI_ERR_SMP2P; return;
    }

    if (!wcnStepGateAndFlush(++step, maxStep, "SMEM alloc/init SMP2P 616 (340B, no TCSR)")) {
        cleanupWins(); tb376fc_wifi_last_rc = TB376FC_WIFI_OK; return;
    }
    Tb376fcIpc2SmemSlice smpIn, smpOut;
    wcnZero(&smpIn, sizeof(smpIn)); wcnZero(&smpOut, sizeof(smpOut));
    if (tb376fc_ipc2_smem_alloc_item(
            smemVirt, smemBytes, ipcMmio, TB376FC_IPC2_SMEM_HOST_WPSS,
            TB376FC_WIFI_SMP2P_WPSS_OUT_ITEM, kSmp2pItemAllocBytes, false, &smpOut) != TB376FC_IPC2_OK) {
        IOLog("[tb376fc-wifi] SMEM alloc SMP2P 616 failed\n");
        IOSleep(80);
        cleanupWins(); tb376fc_wifi_last_rc = TB376FC_WIFI_ERR_SMP2P; return;
    }
    /* CRITICAL (qcom_q6v5.ko:0x1ec): master-kernel BIT 0 is STOP (shutdown WPSS)! Init ALL outbound entries to 0! */
    (void)smp2pWriteOrAllocEntry(smpOut.virt, smpOut.size, "master-kernel", 0u, nullptr);
    (void)smp2pWriteOrAllocEntry(smpOut.virt, smpOut.size, "wlan", 0u, nullptr);
    (void)smp2pWriteOrAllocEntry(smpOut.virt, smpOut.size, "wlan_soc_wake", 0u, nullptr);
    (void)smp2pWriteOrAllocEntry(smpOut.virt, smpOut.size, "wlan_ep_power_save", 0u, nullptr);
    if (tb376fc_ipc2_smem_get_item(
            smemVirt, smemBytes, TB376FC_IPC2_SMEM_HOST_WPSS,
            TB376FC_WIFI_SMP2P_WPSS_IN_ITEM, &smpIn) == TB376FC_IPC2_OK) {
        (void)smp2pWriteOrAllocEntry(smpIn.virt, smpIn.size, "slave-kernel", 0u, nullptr);
    }

    if (!wcnStepGateAndFlush(++step, maxStep, "SMEM pre-alloc GLINK 478/479 (16416B, no TCSR)")) {
        cleanupWins(); tb376fc_wifi_last_rc = TB376FC_WIFI_OK; return;
    }
    wcnZero(&gGlinkQrtr, sizeof(gGlinkQrtr));
    tb376fc_wifi_wlfw_init(&gWlfw);
    if (tb376fc_ipc2_glink_init_from_smem(
            &gGlinkQrtr.xprt, smemVirt, smemBytes, ipcMmio,
            TB376FC_IPC2_SMEM_HOST_WPSS, TB376FC_IPC2_IPCC_CLIENT_WPSS,
            TB376FC_IPC2_IPCC_SIG_GLINK, TB376FC_IPC2_GLINK_DEFAULT_FIFO_SIZE, true) != TB376FC_IPC2_OK) {
        IOLog("[tb376fc-wifi] GLINK 478/479 SMEM pre-alloc failed\n");
        IOSleep(80);
        cleanupWins(); tb376fc_wifi_last_rc = TB376FC_WIFI_ERR_GLINK; return;
    }
    /* Ensure rx_fifo stays unbound until WPSS boots and allocates private item 480 */
    gGlinkQrtr.xprt.rx_fifo.buf = nullptr;
    gGlinkQrtr.xprt.rx_fifo.size = 0u;

    /* 6) Boot WPSS PAS (pas_id=6) per PT_LOAD segment (0 sparse holes mapped/written/cleaned!) */
    bool shmBridgeActive = false;
    uint64_t shmBridgeHandle = 0ull;
    uint32_t loadedSegs = 0u;
    const int pasRc = bootWpssPasPerSegment(
        ipcSmc, &gMetaDma, mdtSz, &step, maxStep, &shmBridgeActive, &shmBridgeHandle, &loadedSegs);
    if (maxStep != 0u && step > maxStep) {
        if (shmBridgeActive) deleteTzShmBridge(ipcSmc, shmBridgeHandle);
        cleanupWins(); tb376fc_wifi_last_rc = TB376FC_WIFI_OK; return;
    }
    if (pasRc != TB376FC_WIFI_OK) {
        if (shmBridgeActive) deleteTzShmBridge(ipcSmc, shmBridgeHandle);
        cleanupWins(); tb376fc_wifi_last_rc = pasRc; return;
    }
    IOLog("[tb376fc-wifi] WPSS PAS (pas_id=6) auth_and_reset OK! loaded_segs=%u bridge=%u up=%llums\n",
          loadedSegs, shmBridgeActive ? 1u : 0u, static_cast<unsigned long long>(wifiNowMs()));
    if (maxStep != 0u) {
        IOSleep(80);
    }

    /* 7) Poll inbound (617) "slave-kernel" ready (bit 1) — NEVER set master-kernel bit 0 (STOP)! */
    if (!wcnStepGateAndFlush(++step, maxStep, "SMP2P wait WPSS slave-kernel READY (in=617)")) {
        if (shmBridgeActive) deleteTzShmBridge(ipcSmc, shmBridgeHandle);
        cleanupWins(); tb376fc_wifi_last_rc = TB376FC_WIFI_OK; return;
    }
    bool slaveReady = false;
    uint32_t lastSlaveBits = 0u;
    for (uint32_t ms = 0u; ms < 5000u; ++ms) {
        if (tb376fc_ipc2_smem_get_item(
                smemVirt, smemBytes, TB376FC_IPC2_SMEM_HOST_WPSS,
                TB376FC_WIFI_SMP2P_WPSS_IN_ITEM, &smpIn) == TB376FC_IPC2_OK) {
            uint32_t sBits = 0u;
            if (smp2pReadEntry(smpIn.virt, smpIn.size, "slave-kernel", &sBits)) {
                lastSlaveBits = sBits;
                if ((sBits & (1u << TB376FC_WIFI_SMP2P_SLAVE_FATAL_BIT)) != 0u) {
                    Tb376fcIpc2SmemSlice crSlice;
                    char crStr[128]; wcnZero(crStr, sizeof(crStr));
                    if (tb376fc_ipc2_smem_get_item(smemVirt, smemBytes, TB376FC_IPC2_SMEM_HOST_WPSS, 626u, &crSlice) == TB376FC_IPC2_OK ||
                        tb376fc_ipc2_smem_get_item(smemVirt, smemBytes, 0xfffeu, 626u, &crSlice) == TB376FC_IPC2_OK) {
                        const size_t clen = (crSlice.size < sizeof(crStr) - 1u) ? crSlice.size : (sizeof(crStr) - 1u);
                        wcnCopy(crStr, crSlice.virt, clen);
                    }
                    IOLog("[tb376fc-wifi] WPSS SMP2P slave-kernel FATAL (0x%x) smem626=\"%s\"\n", sBits, crStr);
                    IOSleep(80);
                    if (shmBridgeActive) deleteTzShmBridge(ipcSmc, shmBridgeHandle);
                    cleanupWins(); tb376fc_wifi_last_rc = TB376FC_WIFI_ERR_SMP2P; return;
                }
                if ((sBits & (1u << TB376FC_WIFI_SMP2P_SLAVE_READY_BIT)) != 0u) {
                    slaveReady = true;
                    break;
                }
            }
        }
        IOSleep(1);
    }
    if (shmBridgeActive) {
        deleteTzShmBridge(ipcSmc, shmBridgeHandle);
        shmBridgeActive = false;
    }
    IOLog("[tb376fc-wifi] WPSS SMP2P slave_ready=%u bits=0x%x\n", slaveReady ? 1u : 0u, lastSlaveBits);
    if (maxStep != 0u) {
        IOSleep(80);
    }

    /* 8) Open GLINK "IPCRTR" (remote=13, ipcc_client=0x18) + run QMI WLFW -> MISSION */
    if (!wcnStepGateAndFlush(++step, maxStep, "GLINK IPCRTR + QRTR + QMI WLFW (0x45) -> MISSION")) {
        cleanupWins(); tb376fc_wifi_last_rc = TB376FC_WIFI_OK; return;
    }
    /* Negotiate BIT(0) = GLINK_FEATURE_INTENT_REUSE (qcom_glink_smem.ko:0x27c) so WPSS recycles IPCRTR intents */
    (void)tb376fc_ipc2_glink_send_version(&gGlinkQrtr.xprt, 1u);

    for (uint32_t ms = 0u; ms < 6000u && !gWlfw.fw_server_seen; ++ms) {
        (void)pumpGlinkQrtrOnce(&gGlinkQrtr, &gWlfw, nullptr);
        if (!gGlinkQrtr.ipcrtr_open_sent &&
            (gGlinkQrtr.version_peer_seen || gGlinkQrtr.xprt.version_acked || ms == 150u)) {
            if (tb376fc_ipc2_glink_open_channel(
                    &gGlinkQrtr.xprt, TB376FC_IPC2_GLINK_CH_IPCRTR, &gGlinkQrtr.ipcrtr_lcid) == TB376FC_IPC2_OK) {
                gGlinkQrtr.ipcrtr_open_sent = true;
            }
        }
        if (gGlinkQrtr.ipcrtr_ready && !gGlinkQrtr.hello_sent) {
            sendQrtrHello(&gGlinkQrtr, &gWlfw);
        }
        IOSleep(1);
    }
    if (!gWlfw.fw_server_seen) {
        Tb376fcIpc2SmemPart wpPost;
        wcnZero(&wpPost, sizeof(wpPost));
        (void)tb376fc_ipc2_smem_find_partition(
            smemVirt, smemBytes, TB376FC_IPC2_SMEM_HOST_APPS, TB376FC_IPC2_SMEM_HOST_WPSS, &wpPost);
        const Tb376fcIpc2GlinkDesc *gd = gGlinkQrtr.xprt.smem_desc;
        IOLog("[tb376fc-wifi] QRTR WLFW (0x45) timeout: rx480=%u ver_peer=%u ver_ack=%u ipcrtr_rdy=%u rx_pkts=%u "
              "part=(unc=0x%x,cac=0x%x) desc={tx=%u/%u rx=%u/%u}\n",
              gGlinkQrtr.xprt.rx_fifo.buf ? 1u : 0u,
              gGlinkQrtr.version_peer_seen ? 1u : 0u,
              gGlinkQrtr.xprt.version_acked ? 1u : 0u,
              gGlinkQrtr.ipcrtr_ready ? 1u : 0u,
              gGlinkQrtr.xprt.rx_packets,
              wpPost.offset_free_uncached, wpPost.offset_free_cached,
              gd ? gd->tx_tail : 0u, gd ? gd->tx_head : 0u,
              gd ? gd->rx_tail : 0u, gd ? gd->rx_head : 0u);
        IOSleep(80);
        cleanupWins(); tb376fc_wifi_last_rc = TB376FC_WIFI_ERR_QMI; return;
    }

    int rc = runStageW1WlfwSequence(&gGlinkQrtr, &gWlfw, tlmmWin.va, qmpWin.va, rscWin.va, ipcMmio, phySz, auxSz);
    if (rc != TB376FC_WIFI_OK) {
        IOSleep(80);
        cleanupWins(); tb376fc_wifi_last_rc = rc; return;
    }

    /* 9) Datapath init: SMP2P SOC wake + map 0x41e00000 (2 MiB+) + CE/HTC/WMI 2.4G & 5G AP Scan */
    if (mode >= TB376FC_WIFI_MODE_STAGE2) {
        if (!wcnStepGateAndFlush(++step, maxStep, "SMP2P wlan_soc_wake")) {
            cleanupWins(); tb376fc_wifi_last_rc = TB376FC_WIFI_OK; return;
        }
        assertWcnSocWake(smpIn.virt, smpIn.size, smpOut.virt, smpOut.size, ipcMmio, &gGlinkQrtr, &gWlfw);
        /* WLFW RPMh/AOP_QMP/PAS/QMI bringup + wlan_soc_wake complete: safe for Audio ADSP bringup! */
        stage1DoneGuard.signal();
        const uint64_t barPa = (gWlfw.dev_info.bar_pa != 0ull) ? gWlfw.dev_info.bar_pa : TB376FC_WIFI_NON_SEC_BAR_PA;
        const uint64_t barSz = (gWlfw.dev_info.bar_size >= TB376FC_WIFI_NON_SEC_BAR_SIZE)
                                   ? gWlfw.dev_info.bar_size
                                   : TB376FC_WIFI_NON_SEC_BAR_SIZE;
        if (!wcnStepGateAndFlush(++step, maxStep, "map BAR 0x41e00000 + CE/HTC/WMI 2.4G/5G scan")) {
            cleanupWins(); tb376fc_wifi_last_rc = TB376FC_WIFI_OK; return;
        }
        if (!mapMmio(barPa, barSz, kIOMapInhibitCache, &gBarWin)) {
            IOLog("[tb376fc-wifi] CE/HTC mapMmio failed pa=0x%llx sz=0x%llx\n",
                  static_cast<unsigned long long>(barPa), static_cast<unsigned long long>(barSz));
            gWifiPsRt.armed = false;
            cleanupWins(); tb376fc_wifi_last_rc = TB376FC_WIFI_ERR_CE; return;
        }
        gWifiPsRt.bar_va = gBarWin.va;
        IOLog("[tb376fc-wifi] CE/HTC BAR mapped pa=0x%llx sz=0x%llx — init CE0..7 + HTC + WMI\n",
              static_cast<unsigned long long>(barPa), static_cast<unsigned long long>(barSz));
        IOSleep(25);
        tb376fc_wifi_scan_table_init(&gScanTbl);
        rc = runStageW2ScanOnBar(
            gBarWin.va, tlmmWin.va, ipcMmio, &gCb10Dom,
            smemVirt, smemBytes, &gGlinkQrtr, &gWlfw,
            reinterpret_cast<uint8_t *>(gCeRingNcWin.va), gCeRingDma.iova, gCeRingDma.bytes,
            &gCePoolDma, gHostMemDmas, &gHostMemDmaCnt);
        (void)tb376fc_ipc2_smmu_check_faults_ro(
            ipcMmio, gCb10Dom.bank, gCb10Dom.global_pages_cached, gCb10Dom.hw_page_size_cached, &sgfsr, &cbFsr, &cbFar);
        tb376fc_wifi_smmu_sgfsr = sgfsr;
        tb376fc_wifi_smmu_cb10_fsr = cbFsr;
    }

    stage1DoneGuard.signal();
    if (mode >= TB376FC_WIFI_MODE_STAGE3) {
        attachWifiEn1Interface(gWmi.sta_mac);
    }

    gWifiPsRt.armed = false;
    gWifiPsRt.bar_va = 0u;
    cleanupWins();
    tb376fc_wifi_last_rc = rc;
    IOLog("[tb376fc-wifi] complete rc=%d scan_aps=%u cb10_fsr=0x%x sgfsr=0x%x\n",
          rc, gScanTbl.count, cbFsr, sgfsr);
    if (maxStep != 0u) {
        IOSleep(80);
    }
}

static void wifiDrvWorkerThread(void * /*arg*/, int /*wait_res*/) {
    wifiDrvWorkerBody();
    if (gWifiSettingsEnabled) {
        /* Fail-closed event pump if hardware bringup exited early so wifid never stalls */
        IOLog("[tb376fc-wifi-a11] entering fallback event pump (rc=%d)\n",
              static_cast<int>(tb376fc_wifi_last_rc));
        uint32_t fbTick = 0u;
        for (;;) {
            servicePendingWifiEventsNoHw(false);
            if ((consumePendingHwScanReq() & 2u) != 0u) {
                const uint32_t fbScanSt = 0u;
                postWifiKevEvent(TB376FC_A11_M_SCAN_DONE, &fbScanSt, sizeof(fbScanSt));
            }
            if ((++fbTick % 200u) == 0u) {
                maybeLogWifiA11Stats(false);
            }
            IOSleep(50);
        }
    }
}

}  // namespace

extern "C" int tb376fc_wifi_probe(void) {
    const Tb376fcWifiBootMode mode = queryLiveBootMode();
    tb376fc_wifi_boot_mode = static_cast<uint32_t>(mode);
    if (mode == TB376FC_WIFI_MODE_OFF) {
        tb376fc_wifi_last_rc = TB376FC_WIFI_ERR_DISABLED;
        return TB376FC_WIFI_ERR_DISABLED;
    }
    wcnZero(&gRoProbe, sizeof(gRoProbe));
    (void)tb376fc_ipc2_probe();
    Tb376fcIpc2ProbeReport ipcRep;
    if (tb376fc_ipc2_get_last_probe(&ipcRep) == TB376FC_IPC2_OK) {
        gRoProbe.apps_rsc_id = ipcRep.apps_rsc_id;
        gRoProbe.ipcc_version = ipcRep.ipcc.version;
        gRoProbe.smmu_cb10_sctlr = ipcRep.smmu_pcie_b10.sctlr;
        gRoProbe.smmu_cb10_fsr = ipcRep.smmu_pcie_b10.cb_fsr;
        gRoProbe.smmu_sgfsr = ipcRep.smmu_pcie_b10.sgfsr;
        gRoProbe.smmu_matched_smr_wcn = ipcRep.smmu_pcie_b10.matched_smr_slot;
        gRoProbe.smmu_clean = ipcRep.smmu_pcie_b10.fsr_fault_clean && ipcRep.smmu_pcie_b10.sgfsr_clean;
        gRoProbe.smem_wpss_part_ok = ipcRep.smem.has_wpss_part;
    }
    WcnMmioWin tlmm;
    if (mapMmio(TB376FC_WIFI_TLMM_GPIO_BASE, TB376FC_WIFI_TLMM_GPIO_SIZE, kIOMapInhibitCache, &tlmm)) {
        gRoProbe.tlmm_wlan_en_cfg = *reinterpret_cast<volatile uint32_t *>(tlmm.va + 35u * 0x1000u + 0x00u);
        gRoProbe.tlmm_wlan_en_io  = *reinterpret_cast<volatile uint32_t *>(tlmm.va + 35u * 0x1000u + 0x04u);
        gRoProbe.tlmm_sw_ctrl_io  = *reinterpret_cast<volatile uint32_t *>(tlmm.va + 80u * 0x1000u + 0x04u);
        unmapMmio(&tlmm);
    }
    gRoProbe.ufs_fw_ready = (tb376fc_ufs_fw_ready() != 0);
    gRoProbe.status = gRoProbe.smmu_clean ? TB376FC_WIFI_OK : TB376FC_WIFI_ERR_SMMU;
    IOLog("[tb376fc-wifi] RO probe mode=%u wlan_en=(cfg=0x%x,io=0x%x) cb10_fsr=0x%x sgfsr=0x%x smem_wpss=%u ufs_fw=%u\n",
          static_cast<uint32_t>(mode), gRoProbe.tlmm_wlan_en_cfg, gRoProbe.tlmm_wlan_en_io,
          gRoProbe.smmu_cb10_fsr, gRoProbe.smmu_sgfsr,
          gRoProbe.smem_wpss_part_ok ? 1u : 0u, gRoProbe.ufs_fw_ready ? 1u : 0u);
    tb376fc_wifi_last_rc = gRoProbe.status;
    return gRoProbe.status;
}

extern "C" int tb376fc_wifi_start(void) {
    const Tb376fcWifiBootMode mode = queryLiveBootMode();
    tb376fc_wifi_boot_mode = static_cast<uint32_t>(mode);
    if (mode == TB376FC_WIFI_MODE_OFF) {
        __atomic_store_n(&tb376fc_wifi_stage1_done, 1u, __ATOMIC_RELEASE);
        tb376fc_wifi_last_rc = TB376FC_WIFI_ERR_DISABLED;
        return TB376FC_WIFI_ERR_DISABLED;
    }
    if (mode == TB376FC_WIFI_MODE_PROBE) {
        __atomic_store_n(&tb376fc_wifi_stage1_done, 1u, __ATOMIC_RELEASE);
        return tb376fc_wifi_probe();
    }
    if (__atomic_exchange_n(&gStartOnce, 1u, __ATOMIC_ACQ_REL) != 0u) {
        return TB376FC_WIFI_OK;
    }
    if (!gWifiSvcWakeLock) {
        __atomic_store_n(&gWifiSvcWakeLock, IOLockAlloc(), __ATOMIC_RELEASE);
    }
    registerWifiKctl();
    if (gWifiSettingsEnabled) {
        /* Publish /arm-io/wlan + /chosen/mac-address-wifi0 + IO80211Interface(en1) + BSD en1
         * synchronously BEFORE launchd starts com.apple.wifid and MobileGestalt probes /chosen! */
        static const uint8_t kInitMac[6] = {0x02u, 0x37u, 0x6fu, 0xc7u, 0x75u, 0x01u};
        attachWifiEn1Interface(kInitMac);
    }
    thread_t thr = nullptr;
    if (kernel_thread_start(wifiDrvWorkerThread, nullptr, &thr) != KERN_SUCCESS) {
        __atomic_store_n(&tb376fc_wifi_stage1_done, 1u, __ATOMIC_RELEASE);
        tb376fc_wifi_last_rc = TB376FC_WIFI_ERR_NOT_READY;
        return TB376FC_WIFI_ERR_NOT_READY;
    }
    if (thr) {
        thread_deallocate(thr);
    }
    tb376fc_wifi_last_rc = TB376FC_WIFI_OK;
    return TB376FC_WIFI_OK;
}

#endif /* !TB376FC_WIFI_HOST_TEST */
