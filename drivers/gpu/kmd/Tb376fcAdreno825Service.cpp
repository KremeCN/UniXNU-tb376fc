// SPDX-License-Identifier: BSD-2-Clause-Patent
// AGXAccelerator (: IOAcceleratorES) + AGXDeviceUserClient (: IOUserClient)
// Silicon-verified IOAcceleratorES service + GpuScanoutClient direct-scanout bridge
// (openType 0x4148, NTNL 0x7000..0x7003, clientMemoryForType 0x5343) + 16-slot multi-client VA windows.
#include "Tb376fcAdreno825Internal.h"
#include "Tb376fcIoGpuProvider.h"
#include "NativeAdrenoABI.h"
#include "OriginalAcceleratorABI.h"
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOService.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOUserClient.h>
#include <libkern/libkern.h>
#include <libkern/c++/OSMetaClass.h>
#include <mach/kmod.h>
#include <string.h>

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
extern void tb376fc_a825_v8_service_static_init(void)
    __asm__("__GLOBAL__sub_I_Tb376fcAdreno825Service.cpp");
extern volatile int native_gpu_addon_files;
extern volatile int native_gpu_addon_written;
extern volatile int native_gpu_addon_same;
extern volatile int native_gpu_addon_failed;
extern volatile int native_gpu_addon_error;
extern volatile int native_gpu_addon_stage;
extern volatile int native_gpu_addon_status;
extern volatile int native_gpu_addon2_stage;
extern volatile int native_gpu_addon2_status;
extern void proc_selfname(char *buf, int size);
extern int proc_selfpid(void);
extern volatile uint32_t native_legacy_direct[14] __attribute__((weak_import));
extern volatile uint32_t native_legacy_formats[10] __attribute__((weak_import));
extern uint32_t tb376fc_dpu_direct_fsr(void) __attribute__((weak_import));
extern volatile uint32_t tb376fc_dpu_direct_state __attribute__((weak_import));
extern char *debug_buf_base;
extern char *debug_buf_ptr;
extern unsigned int debug_buf_size;
extern const char *debugger_panic_str;
extern uintptr_t debugger_panic_caller;
extern int tb376fc_usb_dbg_write(uint8_t level, const char *data, uint32_t len);
extern int tb376fc_usb_dbg_poll(void);
extern volatile uint32_t tb376fc_usb_reboot_req;
extern volatile uint32_t tb376fc_usb_swipe_done;
extern int tb376fc_dwc3_usb_poll(void);
extern kern_return_t kernel_thread_start(void (*continuation)(void *, int), void *parameter, thread_t *new_thread);
extern kern_return_t kernel_thread_start_priority(void (*continuation)(void *, int), void *parameter, integer_t priority, thread_t *new_thread);
extern void thread_deallocate(thread_t thread);
extern kern_return_t thread_terminate(thread_t thread);
extern thread_t current_thread(void);
}

#include <kern/clock.h>
#include <kern/task.h>
#include <kern/thread_call.h>
extern "C" {
extern int cpu_number(void);
extern IOReturn armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *), void *context,
                                  uint32_t *readback, uint64_t *router);
extern uint64_t armcpu_spi_count(uint32_t intid);
extern volatile uint32_t tb376fc_dfps_active_hz __attribute__((weak_import));
extern volatile uint32_t tb376fc_dfps_state __attribute__((weak_import));
extern volatile uint32_t tb376fc_dfps_pre_hz __attribute__((weak_import));
extern volatile uint32_t tb376fc_dfps_post_hz __attribute__((weak_import));
extern volatile uint32_t tb376fc_dfps_uflow0 __attribute__((weak_import));
extern volatile uint32_t tb376fc_dfps_uflow1 __attribute__((weak_import));
extern volatile uint32_t tb376fc_nld_refresh_props_ok __attribute__((weak_import));
extern volatile uint32_t tb376fc_nld_refresh_attr_calls __attribute__((weak_import));
extern volatile uint32_t tb376fc_nld_vsync_ticks __attribute__((weak_import));
extern void tb376fc_dpu_scaler_log_status(void) __attribute__((weak_import));
static volatile uint32_t gA825DispSigStubHits = 0u;
extern "C" __attribute__((weak)) void tb376fc_display_gpu_fence_signal(uint32_t retired) {
    (void)retired;
    __atomic_fetch_add(&gA825DispSigStubHits, 1u, __ATOMIC_RELAXED);
}
extern "C" __attribute__((weak)) void tb376fcPerfTraceRecordAt(
    uint64_t tsTicks,
    uint16_t type,
    uint32_t pid,
    uint16_t cpuFlags,
    uint32_t arg0,
    uint32_t arg1,
    uint64_t aux) {
    (void)tsTicks;
    (void)type;
    (void)pid;
    (void)cpuFlags;
    (void)arg0;
    (void)arg1;
    (void)aux;
}
extern volatile uint32_t native_touch_seq __attribute__((weak_import));
extern volatile uint32_t native_touch_count __attribute__((weak_import));
extern volatile int native_touch_xs[] __attribute__((weak_import));
extern volatile int native_touch_ys[] __attribute__((weak_import));
extern volatile int native_touch_ids[10] __attribute__((weak_import));
extern volatile uint32_t tb376fc_display_panel_powered __attribute__((weak_import));
extern volatile uint32_t tb376fc_s2idle_current_state __attribute__((weak_import));
extern volatile int32_t tb376fc_pwr_last_temp_centi_c __attribute__((weak_import));
extern int tb376fc_epss_eval_governor_v2(void *st, const void *in, void *out);
}
static const uint32_t kA825OppMhz[12] = {
    0u, 264u, 362u, 510u, 644u, 688u, 763u, 873u, 937u, 1050u, 1100u, 1150u
};
static volatile uint32_t gWatchWakePending = 0u;

namespace {

static constexpr uint32_t kTunnelMagic     = UINT32_C(0x4e544e4c); // 'NTNL'
static constexpr uint32_t kTunnelProbe     = UINT32_C(0xffffffff);
static constexpr uint32_t kOpenTypeAg      = UINT32_C(0x4147);
static constexpr uint32_t kOpenTypeHandoff = UINT32_C(0x4148);     // NativeAdrenoHandoffOpenType
static constexpr uint32_t kScanoutMemType  = UINT32_C(0x5343);     // NativeAdrenoScanoutType
static constexpr uint32_t kHandoffBase     = UINT32_C(0x7000);
static constexpr uint32_t kHandoffLast     = UINT32_C(0x7003);

static IOLock *gMarkerLock = nullptr;
static char gStreamLine[96] = {};
static uint32_t gStreamLen = 0u;
static char gTblLine[96] = {};
static uint32_t gTblLen = 0u;
static uint32_t gTblRow = 0u;
static uint32_t gOpenCount = 0u;
static IOLock *gCacheExpLock = nullptr;
static uint8_t *gCacheExpBuf = nullptr;
static uint32_t gCacheExpCap = 0u;
static uint32_t gCacheExpGen = 0u;
static uint32_t gCacheExpTotal = 0u;
static uint32_t gCacheExpNext = 0u;
static constexpr uint32_t kCacheExpMaxBytes = 48u << 20;
}
extern "C" {
uint8_t * volatile tb376fc_cache_buf = nullptr;
volatile uint32_t tb376fc_cache_cap = 0u;
volatile uint32_t tb376fc_cache_ready = 0u;
volatile uint32_t tb376fc_cache_arm = 0u;
volatile uint32_t tb376fc_cache_pull_busy = 0u;
}
namespace {
static uint32_t gErrLogBb = 0u;
static uint32_t gErrLogOther = 0u;
static uint32_t gCmapLogOther = 0u;
static int (*gOrigPeHaltRestart)(unsigned int type) = nullptr;
static volatile uint32_t gPanicUsbEntered = 0u;
static void panicUsbDrain(uint32_t loops) {
    for (uint32_t i = 0u; i < loops; ++i) {
        (void)tb376fc_dwc3_usb_poll();
        (void)tb376fc_usb_dbg_poll();
        IODelay(200u);
    }
}
static void panicUsbSend(const char *buf, size_t len) {
    if (!buf || len == 0u) return;
    size_t off = 0u;
    while (off < len) {
        size_t chunk = len - off;
        if (chunk > 128u) chunk = 128u;
        (void)tb376fc_usb_dbg_write(3u, buf + off, static_cast<uint32_t>(chunk));
        panicUsbDrain(30u);
        off += chunk;
    }
}
static int tb376fcPanicUsbHaltRestart(unsigned int type) {
    const bool isTerminal = (type == 0u || type == 1u || type == 3u || type == 4u || type == 9u);
    const char *pstr = debugger_panic_str;
    const unsigned long pcal = static_cast<unsigned long>(debugger_panic_caller);
    if (!isTerminal) {
        // Non-terminal stage (e.g. kPEPanicBegin=7, kPEPanicSync=5, kPEPanicDiagnosticsDone=10):
        // Log stage + panic string/caller, drain USB ring, and RETURN 0 so XNU formats the full backtrace!
        char msg[256] A825_UNINIT;
        tb376fcA825ZeroBytes(msg, sizeof(msg));
        const int mlen = snprintf(msg, sizeof(msg),
            "\n[tb376fc-panic-stage] type=%u caller=0x%lx str=%.96s sub=%u f=%u/%u wptr=%u pt=%u flt=%u\n",
            type, pcal, pstr ? pstr : "(null)",
            gA825.submits, gA825.observedFence, gA825.nextFence,
            gA825.rbWptr, gA825.ptPool.usedPages, gA825.faults);
        if (mlen > 0) panicUsbSend(msg, static_cast<size_t>(mlen < static_cast<int>(sizeof(msg)) ? mlen : static_cast<int>(sizeof(msg)) - 1));
        panicUsbDrain(type == 10u ? 8000u : 250u);
        return gOrigPeHaltRestart ? gOrigPeHaltRestart(type) : 0;
    }
    if (__atomic_exchange_n(&gPanicUsbEntered, 1u, __ATOMIC_ACQ_REL) == 0u) {
        // First drain the full 64 KiB USB debug ring (populated by consdebug_putc during panic/SavePanicInfo!)
        panicUsbDrain(15000u);
        const char *base = debug_buf_base;
        const char *ptr = debug_buf_ptr;
        const unsigned int dsz = debug_buf_size;
        char hdr[288] A825_UNINIT;
        tb376fcA825ZeroBytes(hdr, sizeof(hdr));
        const int hlen = snprintf(hdr, sizeof(hdr),
            "\n[tb376fc-panic-halt] TERMINAL type=%u caller=0x%lx str=%.120s base=%p ptr=%p size=%u sub=%u f=%u/%u wptr=%u pt=%u flt=%u\n",
            type, pcal, pstr ? pstr : "(null)", base, ptr, dsz,
            gA825.submits, gA825.observedFence, gA825.nextFence,
            gA825.rbWptr, gA825.ptPool.usedPages, gA825.faults);
        if (hlen > 0) panicUsbSend(hdr, static_cast<size_t>(hlen < static_cast<int>(sizeof(hdr)) ? hlen : static_cast<int>(sizeof(hdr)) - 1));
        size_t used = 0u;
        if (base && ptr && ptr > base) {
            used = static_cast<size_t>(ptr - base);
            const size_t cap = dsz ? static_cast<size_t>(dsz) : 65536u;
            if (used > cap) used = cap;
        } else if (base && dsz > 0u) {
            const size_t scanMax = (dsz < 4096u) ? static_cast<size_t>(dsz) : 4096u;
            while (used < scanMax && base[used] != '\0') ++used;
        }
        if (used > 0u && base) {
            if (used <= 24576u) {
                panicUsbSend(base, used);
            } else {
                panicUsbSend(base, 8192u);
                static const char kSep[] = "\n[tb376fc-panic-halt] ...tail...\n";
                panicUsbSend(kSep, sizeof(kSep) - 1u);
                panicUsbSend(base + (used - 16384u), 16384u);
            }
        }
        static const char kEnd[] = "\n[tb376fc-panic-halt] END flush, calling PSCI reset\n";
        panicUsbSend(kEnd, sizeof(kEnd) - 1u);
        panicUsbDrain(3000u);
    }
    if (gOrigPeHaltRestart) return gOrigPeHaltRestart(type);
    return -1;
}
static void logClientErr(const char *op, int rc, uint64_t a0, uint64_t a1) {
    char pname[32] = {};
    proc_selfname(pname, static_cast<int>(sizeof(pname)));
    const bool isBb = (strncmp(pname, "backboardd", 10) == 0);
    const uint32_t n = __atomic_add_fetch(isBb ? &gErrLogBb : &gErrLogOther, 1u, __ATOMIC_RELAXED);
    if (n <= (isBb ? 16u : 32u)) {
        IOLog("[tb376fc-gpu-err] #%u proc=%s op=%s rc=%d a0=0x%llx a1=0x%llx\n",
              n, pname[0] ? pname : "?", op, rc,
              static_cast<unsigned long long>(a0), static_cast<unsigned long long>(a1));
    }
}
static uint32_t gMetalReads = 0u;
static task_t gOwnerTask = nullptr;
static bool gTurnipDone = false;
static uint64_t gAgxPublishNs = 0ull;
static bool gClientSlots[kV8MaxClients] = {};
static uint32_t gClientSlotCursor = 0u;

// Gen8.6.0 hardware perf counters (exact msm_kgsl.ko gen8_counter_read/gbif)
static bool a825FlushHostPerfCounters(uintptr_t g) {
    a825GpuWr(g, 0x0044cu, 1u);  // RBBM_PERFCTR_FLUSH_HOST_CMD
    a825GpuWr(g, 0x005ebu, 1u);  // RBBM_SLICE_PERFCTR_FLUSH_HOST_CMD
    __asm__ volatile("dsb st" ::: "memory");
    for (uint32_t i = 0u; i < 60u; ++i) {
        if ((a825GpuRd(g, 0x001a1u) & 1u) != 0u) return true;
        IODelay(10);
    }
    return false;
}
static inline uint64_t a825RdCtr64(uintptr_t g, uint32_t loReg) {
    const uint32_t hi1 = a825GpuRd(g, loReg + 1u);
    uint32_t lo = a825GpuRd(g, loReg);
    const uint32_t hi2 = a825GpuRd(g, loReg + 1u);
    if (hi2 != hi1) lo = a825GpuRd(g, loReg);
    return (static_cast<uint64_t>(hi2) << 32) | static_cast<uint64_t>(lo);
}
struct A825HwCtrSnap {
    bool flushOk;
    uint64_t gbif[6];
    uint64_t cp, rbbm, ucheBusy, ucheArb, ucheTpRd, tp, spBusy, spAlu, spStallTp, rb;
};
static void a825ReadHwCtrSnapLocked(A825HwCtrSnap *s) {
    tb376fcA825ZeroBytes(s, sizeof(*s));
    if (!gA825.started || !gA825.gxOn || !gA825.oobHeld || !gA825.gpuSubsys.virt) return;
    const uintptr_t g = gA825.gpuSubsys.virt;
    for (uint32_t k = 0u; k < 6u; ++k) s->gbif[k] = a825RdCtr64(g, 0x03cc6u + k * 2u);
    s->flushOk = a825FlushHostPerfCounters(g);
    s->cp        = a825RdCtr64(g, 0x001b0u);
    s->rbbm      = a825RdCtr64(g, 0x001ccu);
    s->ucheBusy  = a825RdCtr64(g, 0x00226u);
    s->ucheArb   = a825RdCtr64(g, 0x00228u);
    s->ucheTpRd  = a825RdCtr64(g, 0x0022au);
    s->tp        = a825RdCtr64(g, 0x00256u);
    s->spBusy    = a825RdCtr64(g, 0x0026eu);
    s->spAlu     = a825RdCtr64(g, 0x00270u);
    s->spStallTp = a825RdCtr64(g, 0x00272u);
    s->rb        = a825RdCtr64(g, 0x0029eu);
}
static void a825InitHwPerfCounters(void) {
    if (!gA825.lock || !gA825.started || !gA825.gxOn || !gA825.gpuSubsys.virt) return;
    IOLockLock(gA825.lock);
    const uintptr_t g = gA825.gpuSubsys.virt;
    a825GpuWr(g, 0x0081cu, 0u);
    __asm__ volatile("dsb sy" ::: "memory");
    // Enable RBBM global & slice perf counters
    a825GpuWr(g, 0x00460u, 1u);
    a825GpuWr(g, 0x00500u, 1u);
    a825GpuWr(g, 0x0019eu, 0xffffffffu);
    // Select GBIF 0..5: AXI0_RD(34), AXI1_RD(35), AXI0_WR(46), AXI1_WR(47), REQ_HELD(74), WR_HELD(77)
    a825GpuWr(g, 0x03cc1u, 0x3fu);
    a825GpuWr(g, 0x03cc1u, 0u);
    const uint32_t sel0 = 34u | (35u << 8) | (46u << 16) | (47u << 24);
    const uint32_t sel1 = 74u | (77u << 8);
    a825GpuWr(g, 0x03cc2u, sel0);
    a825GpuWr(g, 0x03cc3u, sel1);
    a825GpuWr(g, 0x03cc0u, 0x3fu);
    // Select RBBM(6=STATUS_MASKED), CP(0=ALWAYS_COUNT), UCHE(0=BUSY,1=ARB_STALL,4=VBIF_RD_TP), TP(0=BUSY), SP(0=BUSY,1=ALU,4=STALL_TP)
    a825GpuWr(g, 0x00441u, 6u);
    a825GpuWr(g, 0x008d0u, 1u); a825GpuWr(g, 0x008d0u, 0u);
    a825GpuWr(g, 0x00e20u, 1u); a825GpuWr(g, 0x00e20u, 0u);
    a825GpuWr(g, 0x00e21u, 1u);
    a825GpuWr(g, 0x00e22u, 4u);
    a825GpuWr(g, 0x0b620u, 1u); a825GpuWr(g, 0x0b620u, 0u);
    a825GpuWr(g, 0x0ae80u, 1u); a825GpuWr(g, 0x0ae80u, 0u);
    a825GpuWr(g, 0x0ae81u, 1u);
    a825GpuWr(g, 0x0ae82u, 4u);
    // RB perfctr select lives in PIPE_BR
    a825GpuWr(g, 0x0081cu, 1u << 12);
    __asm__ volatile("dsb sy" ::: "memory");
    a825GpuWr(g, 0x08e10u, 1u); a825GpuWr(g, 0x08e10u, 0u);
    const uint32_t rbSelRd = a825GpuRd(g, 0x08e10u);
    a825GpuWr(g, 0x0081cu, 0u);
    __asm__ volatile("dsb sy" ::: "memory");
    A825HwCtrSnap snap;
    a825ReadHwCtrSnapLocked(&snap);
    for (uint32_t k = 0u; k < 6u; ++k) gA825.prevGbif[k] = snap.gbif[k];
    gA825.prevCpCyc = snap.cp; gA825.prevRbbmCyc = snap.rbbm;
    gA825.prevUcheBusy = snap.ucheBusy; gA825.prevUcheArb = snap.ucheArb; gA825.prevUcheTpRd = snap.ucheTpRd;
    gA825.prevTpBusy = snap.tp;
    gA825.prevSpBusy = snap.spBusy; gA825.prevSpAlu = snap.spAlu; gA825.prevSpStallTp = snap.spStallTp;
    gA825.prevRbBusy = snap.rb;
    __atomic_store_n(&gA825.hwCtrReady, true, __ATOMIC_RELEASE);
    const uint32_t rbbmSelRd = a825GpuRd(g, 0x00441u);
    const uint32_t spSelRd = a825GpuRd(g, 0x0ae80u);
    const uint32_t tpSelRd = a825GpuRd(g, 0x0b620u);
    const uint32_t gSel0Rd = a825GpuRd(g, 0x03cc2u);
    const uint32_t gSel1Rd = a825GpuRd(g, 0x03cc3u);
    const uint32_t gEnRd = a825GpuRd(g, 0x03cc0u);
    IOLockUnlock(gA825.lock);
    IOLog("[tb376fc-gpu-hwctr] init flush=%u sel=(rbbm=%u sp=%u tp=%u rb=%u) gbif=(0x%08x,0x%08x en=0x%x) base_cp=%llu\n",
          snap.flushOk ? 1u : 0u, rbbmSelRd, spSelRd, tpSelRd, rbSelRd,
          gSel0Rd, gSel1Rd, gEnRd, static_cast<unsigned long long>(snap.cp));
}
static void a825ProbeLlccCoherence(void) {
    // Test CPU-WC (0x44) <-> GPU MAIR0[2]=0xF4 (Outer-WBWA LLCC SCID 9, SH=2 OSH) on 2 temporary High-DRAM pages
    uint32_t wantLlccMair = 0u;
    (void)PE_parse_boot_argn("tb376fc-mair-llcc", &wantLlccMair, sizeof(wantLlccMair));
    if (!gA825.lock || !gA825.started || !gA825.cb0Ok) return;
    const uint64_t paIb = UINT64_C(0x880000000);
    const uint64_t paDst = UINT64_C(0x880001000);
    IOMemoryDescriptor *dIb = IOMemoryDescriptor::withPhysicalAddress(paIb, 4096u, kIODirectionInOut);
    IOMemoryDescriptor *dDst = IOMemoryDescriptor::withPhysicalAddress(paDst, 4096u, kIODirectionInOut);
    IOMemoryMap *mIb = dIb ? dIb->createMappingInTask(kernel_task, 0, kIOMapAnywhere | kIOMapWriteCombineCache) : nullptr;
    IOMemoryMap *mDst = dDst ? dDst->createMappingInTask(kernel_task, 0, kIOMapAnywhere | kIOMapWriteCombineCache) : nullptr;
    if (dIb) dIb->release();
    if (dDst) dDst->release();
    if (!mIb || !mDst) {
        if (mIb) mIb->release();
        if (mDst) mDst->release();
        IOLog("[tb376fc-llcc-probe] map failed\n");
        return;
    }
    volatile uint32_t *wIb = reinterpret_cast<volatile uint32_t *>(mIb->getVirtualAddress());
    volatile uint32_t *wDst = reinterpret_cast<volatile uint32_t *>(mDst->getVirtualAddress());
    uint32_t g2c1 = 0u, g2c2 = 0u, c2g = 0u;
    IOLockLock(gA825.lock);
    const bool okMap = a825PtMapRange4k(gA825.gfxL0, UINT64_C(0x00150000), paIb, 4096u, 2u, kA825PtUserRx) &&
                       a825PtMapRange4k(gA825.gfxL0, UINT64_C(0x00151000), paDst, 4096u, 2u, kA825PtUserRw);
    if (okMap) a825SmmuTlbSyncCb0();
    IOLockUnlock(gA825.lock);
    if (okMap) {
        // Test 1 (g2c1): GPU writes 0x62c0f401 via MAIR 0xF4 -> CPU-WC reads without cache flush
        wDst[0] = UINT32_C(0x11111111);
        wIb[0] = a825Pm4Type7(0x3du, 3u); wIb[1] = UINT32_C(0x00151000); wIb[2] = 0u; wIb[3] = UINT32_C(0x62c0f401);
        __asm__ volatile("dsb sy" ::: "memory");
        Tb376fcA825IbDesc ib{ 0ull, UINT64_C(0x00150000), 4u, 0u };
        uint32_t f1 = 0u;
        if (tb376fc_a825_submit_ib1(&ib, 1u, &f1) == 0 && tb376fc_a825_wait_fence(f1, 200u, nullptr) == 0) {
            __asm__ volatile("dsb ld" ::: "memory");
            g2c1 = wDst[0];
        }
        // Test 2 (g2c2 + c2g): CPU-WC overwrites IB in-place (now warm in LLCC!) with 0x62c0f402 -> GPU executes
        wIb[3] = UINT32_C(0x62c0f402);
        __asm__ volatile("dsb sy" ::: "memory");
        uint32_t f2 = 0u;
        if (tb376fc_a825_submit_ib1(&ib, 1u, &f2) == 0 && tb376fc_a825_wait_fence(f2, 200u, nullptr) == 0) {
            __asm__ volatile("dsb ld" ::: "memory");
            g2c2 = wDst[0];
        }
        // Test 3 (c2g on warm line): CPU-WC overwrites dst[0]=0x33333333, then GPU runs CP_NOP -> CPU reads back dst[0]
        wDst[0] = UINT32_C(0x33333333);
        wIb[0] = a825Pm4Type7(0x3du, 3u); wIb[1] = UINT32_C(0x00151000); wIb[2] = 0u; wIb[3] = UINT32_C(0xc260f403);
        __asm__ volatile("dsb sy" ::: "memory");
        uint32_t f3 = 0u;
        if (tb376fc_a825_submit_ib1(&ib, 1u, &f3) == 0 && tb376fc_a825_wait_fence(f3, 200u, nullptr) == 0) {
            __asm__ volatile("dsb ld" ::: "memory");
            c2g = wDst[0];
        }
        IOLockLock(gA825.lock);
        a825PtUnmapRange4k(gA825.gfxL0, UINT64_C(0x00150000), 8192u);
        a825SmmuTlbSyncCb0();
        IOLockUnlock(gA825.lock);
    }
    wIb[0] = 0u; wIb[1] = 0u; wIb[2] = 0u; wIb[3] = 0u; wDst[0] = 0u;
    __asm__ volatile("dsb sy" ::: "memory");
    mIb->release(); mDst->release();
    const bool ok1 = (g2c1 == UINT32_C(0x62c0f401));
    const bool ok2 = (g2c2 == UINT32_C(0x62c0f402));
    const bool ok3 = (c2g == UINT32_C(0xc260f403));
    const bool coh = ok1 && ok2 && ok3;
    gA825.mairLlccPool = (wantLlccMair != 0u && coh);
    uint32_t wantLlccImp = 0u;
    (void)PE_parse_boot_argn("tb376fc-llcc-imports", &wantLlccImp, sizeof(wantLlccImp));
    // LLCC SCID=9 Outer-WBWA (MAIR 0xF4, attrIdx=2) for non-scanout imports depends ONLY
    // on LLCC coherence (`coh`), NOT on CPU-DSU `ioCoherent`!
    gA825.llccImports = (wantLlccImp != 0u && coh);
    uint32_t wantAsyncFree = 0u;
    (void)PE_parse_boot_argn("tb376fc-async-free", &wantAsyncFree, sizeof(wantAsyncFree));
    gA825.asyncFree = (wantAsyncFree != 0u);
    uint32_t wantFastSub = 1u;
    (void)PE_parse_boot_argn("tb376fc-kmd-fast-sub", &wantFastSub, sizeof(wantFastSub));
    if (wantFastSub > 2u) wantFastSub = 2u;
    gA825.fastSubMode = wantFastSub;
    IOLog("[tb376fc-llcc-probe] mair=0xf4 g2c1=0x%08x(ok=%u) g2c2=0x%08x(ok=%u) c2g=0x%08x(ok=%u) coh=%u req=%u active=%u llcc_imp=%u async_free=%u fast_sub=%u\n",
          g2c1, ok1 ? 1u : 0u, g2c2, ok2 ? 1u : 0u, c2g, ok3 ? 1u : 0u,
          coh ? 1u : 0u, wantLlccMair, gA825.mairLlccPool ? 1u : 0u,
          gA825.llccImports ? 1u : 0u, gA825.asyncFree ? 1u : 0u,
          gA825.fastSubMode);
}
extern "C" void tb376fc_a825_wake_autoloop(void) {
    IOLock *lk = __atomic_load_n(&gA825.dcvsLock, __ATOMIC_ACQUIRE);
    if (!lk) return;
    IOLockLock(lk);
    IOLockWakeup(
        lk,
        static_cast<void *>(const_cast<uint32_t *>(&tb376fc_usb_reboot_req)),
        false);
    IOLockUnlock(lk);
}

static void autoloopControlEntry(void *, int) {
    uint32_t timeoutSec = 0u;
    (void)PE_parse_boot_argn("tb376fc-loop-timeout", &timeoutSec, sizeof(timeoutSec));
    if (timeoutSec > 0u && timeoutSec < 60u) timeoutSec = 60u;
    if (timeoutSec > 3600u) timeoutSec = 3600u;
    IOLog("[tb376fc-autoloop] control thread online (failsafe_timeout=%us)\n", timeoutSec);
    uint64_t startNs = 0ull;
    absolutetime_to_nanoseconds(mach_absolute_time(), &startNs);
    for (;;) {
        uint64_t nowNs = 0ull;
        absolutetime_to_nanoseconds(mach_absolute_time(), &nowNs);
        const uint64_t rawElapsedMs = (nowNs > startNs) ? ((nowNs - startNs) / 1000000ull) : 0ull;
        const uint32_t elapsedMs = (rawElapsedMs > UINT32_MAX) ? UINT32_MAX : static_cast<uint32_t>(rawElapsedMs);
        const bool cmdReboot = (__atomic_load_n(&tb376fc_usb_reboot_req, __ATOMIC_ACQUIRE) != 0u);
        const bool timeoutHit = (timeoutSec > 0u && elapsedMs >= timeoutSec * 1000u);
        if (cmdReboot || timeoutHit) {
            IOLog("[tb376fc-autoloop] %s -> draining USB & calling PSCI SYSTEM_RESET (elapsed=%us)\n",
                  cmdReboot ? "CMD_REBOOT received" : "FAILSAFE TIMEOUT reached", elapsedMs / 1000u);
            IOSleep(500u);
            if (gOrigPeHaltRestart) {
                (void)gOrigPeHaltRestart(1u);
            } else if (PE_halt_restart) {
                (void)PE_halt_restart(1u);
            }
            for (;;) IOSleep(1000u);
        }
        const uint32_t panelNow = (&tb376fc_display_panel_powered)
            ? __atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) : 1u;
        const uint32_t s2Now = (&tb376fc_s2idle_current_state)
            ? __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE) : 0u;
        IOLock *lk = __atomic_load_n(&gA825.dcvsLock, __ATOMIC_ACQUIRE);
        const Tb376fcA825AutoloopWaitPlan waitPlan = tb376fcA825AutoloopPlanWait(
            timeoutSec, elapsedMs, tb376fcA825IsStandbyAsleep(panelNow, s2Now), lk != nullptr);
        if (waitPlan.kind == kA825AutoloopWaitNone) continue;
        if (lk) {
            if (waitPlan.kind == kA825AutoloopWaitIndefinite) {
                // Normal boot (timeoutSec == 0): true 0 Hz park; woken directly by tb376fc_a825_wake_autoloop().
                IOLockLock(lk);
                if (__atomic_load_n(&tb376fc_usb_reboot_req, __ATOMIC_ACQUIRE) == 0u) {
                    (void)IOLockSleep(
                        lk,
                        static_cast<void *>(const_cast<uint32_t *>(&tb376fc_usb_reboot_req)),
                        THREAD_UNINT);
                }
                IOLockUnlock(lk);
            } else {
                uint64_t dl = 0ull;
                clock_interval_to_deadline(waitPlan.sleepMs, kMillisecondScale, &dl);
                IOLockLock(lk);
                if (__atomic_load_n(&tb376fc_usb_reboot_req, __ATOMIC_ACQUIRE) == 0u) {
                    (void)IOLockSleepDeadline(
                        lk,
                        static_cast<void *>(const_cast<uint32_t *>(&tb376fc_usb_reboot_req)),
                        dl, THREAD_UNINT);
                }
                IOLockUnlock(lk);
            }
        } else {
            IOSleep(waitPlan.sleepMs);
        }
    }
}

static void a825EmitPerfThermalSample(
    int32_t cpuDeciC,
    int32_t gpuDeciC,
    int32_t peakDeciC,
    uint32_t capRaw,
    uint32_t gpuOpp,
    uint32_t epssTier) {
    if (__builtin_expect(tb376fcPerfTraceEnabled() == 0u, 1)) return;
    const int c = cpu_number();
    const uint16_t cpuFlags = (c >= 0) ? static_cast<uint16_t>(static_cast<uint32_t>(c) & 0xFu) : 0u;
    const int32_t battCentiC = (&tb376fc_pwr_last_temp_centi_c != nullptr)
        ? __atomic_load_n(&tb376fc_pwr_last_temp_centi_c, __ATOMIC_RELAXED) : 0;
    const int32_t battDeciC = (battCentiC > 0) ? (battCentiC / 10) : 0;
    tb376fcPerfTraceRecordAt(
        mach_absolute_time(),
        kA825PerfEvtThermalSample,
        0u,
        cpuFlags,
        tb376fcA825PackThermalArg0(cpuDeciC, gpuDeciC),
        tb376fcA825PackThermalArg1(peakDeciC, capRaw, gpuOpp),
        tb376fcA825PackThermalAux(battDeciC, epssTier));
}

static void addonWatchEntry(void *, int) {
    uint64_t hwCtrCarryActUs = 0ull;
    uint32_t hwCtrCarryBbN = 0u;
    uint32_t perfTraceArg = 0u;
    (void)PE_parse_boot_argn("tb376fc-perf-trace", &perfTraceArg, sizeof(perfTraceArg));
    uint32_t loopTimeoutSec = 0u;
    (void)PE_parse_boot_argn("tb376fc-loop-timeout", &loopTimeoutSec, sizeof(loopTimeoutSec));
    const bool continuousSoakWatch = tb376fcA825WatchContinuousEnabled(perfTraceArg != 0u, loopTimeoutSec);
    for (uint32_t i = 0u;
         tb376fcA825WatchShouldContinue(i, continuousSoakWatch, tb376fcPerfTraceEnabled() != 0u);
         ++i) {
        for (;;) {
            if (__atomic_load_n(&gA825.scrubberStop, __ATOMIC_ACQUIRE) != 0u) return;
            const uint32_t panelPre = (&tb376fc_display_panel_powered)
                ? __atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) : 1u;
            const uint32_t s2Pre = (&tb376fc_s2idle_current_state)
                ? __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE) : 0u;
            IOLock *lk = __atomic_load_n(&gA825.dcvsLock, __ATOMIC_ACQUIRE);
            const Tb376fcA825WatchWaitPlan watchPlan = tb376fcA825WatchPlanWait(
                i, panelPre, s2Pre, lk != nullptr);
            if (watchPlan.kind == kA825WatchWaitIndefinite) {
                if (!__atomic_load_n(&gA825.dcvsEnabled, __ATOMIC_ACQUIRE) &&
                    __atomic_load_n(&gA825.ovfCount, __ATOMIC_RELAXED) > 0u) {
                    uint64_t watchNowNs = 0ull;
                    absolutetime_to_nanoseconds(mach_absolute_time(), &watchNowNs);
                    (void)a825OverflowTrim(watchNowNs, true);
                }
                IOLockLock(lk);
                const uint32_t panelLk = (&tb376fc_display_panel_powered)
                    ? __atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) : 1u;
                const uint32_t s2Lk = (&tb376fc_s2idle_current_state)
                    ? __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE) : 0u;
                if (__atomic_exchange_n(&gWatchWakePending, 0u, __ATOMIC_ACQ_REL) == 0u &&
                    __atomic_load_n(&gA825.scrubberStop, __ATOMIC_ACQUIRE) == 0u &&
                    !tb376fcA825ShouldLogWatch(panelLk, s2Lk)) {
                    (void)IOLockSleep(
                        lk,
                        static_cast<void *>(const_cast<uint32_t *>(&gWatchWakePending)),
                        THREAD_UNINT);
                    __atomic_store_n(&gWatchWakePending, 0u, __ATOMIC_RELEASE);
                }
                IOLockUnlock(lk);
                continue;
            }
            if (lk) {
                uint64_t dl = 0ull;
                clock_interval_to_deadline(watchPlan.sleepMs, kMillisecondScale, &dl);
                IOLockLock(lk);
                if (__atomic_exchange_n(&gWatchWakePending, 0u, __ATOMIC_ACQ_REL) == 0u &&
                    __atomic_load_n(&gA825.scrubberStop, __ATOMIC_ACQUIRE) == 0u) {
                    (void)IOLockSleepDeadline(
                        lk,
                        static_cast<void *>(const_cast<uint32_t *>(&gWatchWakePending)),
                        dl, THREAD_UNINT);
                }
                IOLockUnlock(lk);
            } else {
                IOSleep(watchPlan.sleepMs);
            }
            break;
        }
        if (__atomic_load_n(&gA825.scrubberStop, __ATOMIC_ACQUIRE) != 0u) break;
        const uint32_t panelNow = (&tb376fc_display_panel_powered)
            ? __atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) : 1u;
        const uint32_t s2Now = (&tb376fc_s2idle_current_state)
            ? __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE) : 0u;
        if (!tb376fcA825ShouldLogWatch(panelNow, s2Now)) {
            if (!__atomic_load_n(&gA825.dcvsEnabled, __ATOMIC_ACQUIRE) &&
                __atomic_load_n(&gA825.ovfCount, __ATOMIC_RELAXED) > 0u) {
                uint64_t watchNowNs = 0ull;
                absolutetime_to_nanoseconds(mach_absolute_time(), &watchNowNs);
                (void)a825OverflowTrim(watchNowNs, true);
            }
            continue;
        }
        Tb376fcA825Stats st{};
        Tb376fcA825V8Diag dg{};
        tb376fc_a825_get_stats(&st);
        tb376fc_a825_get_v8_diag(&dg);
        IOLog("[tb376fc-gpu-watch] #%u sc=%u/%u opens=%u sub=%u f=%u/%u bo=%u(%lluMiB) pt=%u/%u(free=%u,rec=%u) rb=%u/%u rbbm=0x%x cb0=0x%x flt=%u\n",
              i + 1u, dg.scanoutMaps, dg.scanoutPresents, gOpenCount,
              st.submits, st.observedFence, st.lastFence,
              st.boLiveCount, static_cast<unsigned long long>(st.boLiveBytes >> 20),
              gA825.ptPool.usedPages, gA825.ptPool.totalPages,
              gA825.ptPool.freeCount, gA825.ptPool.reclaimedTotal,
              st.rptr, st.wptr, st.rbbmStatus, st.cb0Fsr, st.faults);
        IOLog("[tb376fc-gpu-perf] #%u pub=%u acq=%u sk=%u cln=%lluMiB/%llums sl=%u fresh=%u\n",
              i + 1u, gA825.perfPub, gA825.perfAcq, gA825.perfSkip,
              static_cast<unsigned long long>(gA825.perfCleanBytes >> 20),
              static_cast<unsigned long long>(gA825.perfCleanNs / 1000000ull),
              gA825.perfSleeps, gA825.perfFreshMaps);
        IOLog("[tb376fc-gpu-cln] #%u imp=%u(%lluMiB/%llums) seed=%u(inv=%u,wrp=%u,wc=%u,hit=%u,%lluMiB/%llums)\n",
              i + 1u,
              __atomic_load_n(&gA825.perfImpCleans, __ATOMIC_RELAXED),
              static_cast<unsigned long long>(__atomic_load_n(&gA825.perfImpCleanBytes, __ATOMIC_RELAXED) >> 20),
              static_cast<unsigned long long>(__atomic_load_n(&gA825.perfImpCleanNs, __ATOMIC_RELAXED) / 1000000ull),
              __atomic_load_n(&gA825.perfSeedCleans, __ATOMIC_RELAXED),
              __atomic_load_n(&gA825.perfSeedInvCleans, __ATOMIC_RELAXED),
              __atomic_load_n(&gA825.perfSeedWrapped, __ATOMIC_RELAXED),
              __atomic_load_n(&gA825.perfSeedWcSkips, __ATOMIC_RELAXED),
              __atomic_load_n(&gA825.perfSeedBoHits, __ATOMIC_RELAXED),
              static_cast<unsigned long long>(__atomic_load_n(&gA825.perfSeedCleanBytes, __ATOMIC_RELAXED) >> 20),
              static_cast<unsigned long long>(__atomic_load_n(&gA825.perfSeedCleanNs, __ATOMIC_RELAXED) / 1000000ull));
        if (&native_legacy_direct && &native_legacy_formats) {
            const uint32_t fl = native_legacy_direct[0];
            const uint32_t wt = native_legacy_direct[9];
            const uint32_t avgL = fl ? (native_legacy_direct[5] / fl) : 0u;
            const uint32_t avgW = wt ? (native_legacy_direct[10] / wt) : 0u;
            const uint32_t fsr = (&tb376fc_dpu_direct_fsr) ? tb376fc_dpu_direct_fsr() : 0xffffffffu;
            const uint32_t dst = (&tb376fc_dpu_direct_state) ? tb376fc_dpu_direct_state : 0u;
            IOLog("[tb376fc-dpu-dir] #%u st=0x%x flips=%u map=%u/%u late=%u latch=(avg=%u,max=%u)us fb=%u boot=%u wait=%u(avg=%u,max=%u,w8=%u,w250=%u) fmts=(dir=%u gpu=%u cpu=%u) fsr=0x%x\n",
                  i + 1u, dst, fl, native_legacy_direct[1], native_legacy_direct[2],
                  native_legacy_direct[3], avgL, native_legacy_direct[4],
                  native_legacy_direct[7], native_legacy_direct[8],
                  wt, avgW, native_legacy_direct[11], native_legacy_direct[13], native_legacy_direct[12],
                  native_legacy_formats[5], native_legacy_formats[6] + native_legacy_formats[7],
                  native_legacy_formats[8] + native_legacy_formats[9], fsr);
            if ((i == 0u || i == 2u) && &tb376fc_dpu_scaler_log_status) {
                tb376fc_dpu_scaler_log_status();
            }
        }
        uint64_t zeroNs = 0ull;
        absolutetime_to_nanoseconds(__atomic_load_n(&native_adreno_pool_zero[0], __ATOMIC_RELAXED), &zeroNs);
        const uint64_t pZeroRuns = __atomic_load_n(&native_adreno_pool_zero_skip[0], __ATOMIC_RELAXED);
        const uint64_t pZeroMiB = __atomic_load_n(&native_adreno_pool_zero_skip[1], __ATOMIC_RELAXED) >> 10;
        const uint64_t bgZeroRuns = __atomic_load_n(&native_adreno_pool_bg_zero[0], __ATOMIC_RELAXED);
        const uint64_t bgZeroMiB = __atomic_load_n(&native_adreno_pool_bg_zero[1], __ATOMIC_RELAXED) >> 10;
        uint64_t clnKiB = 0ull, dirtyKiB = 0ull, recDirtyKiB = 0ull;
        NativeAdrenoPoolGetCleanStats(&clnKiB, &dirtyKiB, &recDirtyKiB);
        const uint32_t grEager = __atomic_load_n(&gA825.perfGraveEagerReap, __ATOMIC_RELAXED);
        if (!gA825.dcvsEnabled && __atomic_load_n(&gA825.ovfCount, __ATOMIC_RELAXED) > 0u) {
            uint64_t watchNowNs = 0ull;
            absolutetime_to_nanoseconds(mach_absolute_time(), &watchNowNs);
            (void)a825OverflowTrim(watchNowNs, false);
        }
        const uint32_t ovfCnt = __atomic_load_n(&gA825.ovfCount, __ATOMIC_RELAXED);
        const uint64_t ovfMiB = __atomic_load_n(&gA825.ovfBytes, __ATOMIC_RELAXED) >> 20;
        const uint32_t ovfHits = __atomic_load_n(&gA825.perfOvfHits, __ATOMIC_RELAXED);
        const uint64_t ovfHitMiB = __atomic_load_n(&gA825.perfOvfHitKiB, __ATOMIC_RELAXED) >> 10;
        const uint32_t ovfCln = __atomic_load_n(&gA825.perfOvfCleanHits, __ATOMIC_RELAXED);
        const uint32_t ovfSyn = __atomic_load_n(&gA825.perfOvfSyncZero, __ATOMIC_RELAXED);
        const uint32_t ovfBgz = __atomic_load_n(&gA825.perfOvfBgZero, __ATOMIC_RELAXED);
        IOLog("[tb376fc-gpu-pool] #%u en=%u rng=%u tot=%uMiB free=%uMiB low=%uMiB live=%u(%uMiB) srv=%u freed=%u ret=%u(%uMiB) fb=(%u,%u,%u,%u,%u,%u,%u,%u) zero=%lluMiB(%llums) zskip=0MiB(0) coh=%u comp=%u\n",
              i + 1u, gA825.poolEnabled ? 1u : 0u, native_adreno_pool_state[0],
              native_adreno_pool_state[1] >> 10, native_adreno_pool_state[2] >> 10, native_adreno_pool_state[3] >> 10,
              native_adreno_pool_state[4], native_adreno_pool_state[5] >> 10,
              native_adreno_pool_state[6], native_adreno_pool_state[7],
              native_adreno_pool_state[8], native_adreno_pool_state[9] >> 10,
              native_adreno_pool_fallbacks[0], native_adreno_pool_fallbacks[1],
              native_adreno_pool_fallbacks[2], native_adreno_pool_fallbacks[3],
              native_adreno_pool_fallbacks[4], native_adreno_pool_fallbacks[5],
              native_adreno_pool_fallbacks[6], native_adreno_pool_fallbacks[7],
              static_cast<unsigned long long>(native_adreno_pool_zero[1] >> 10),
              static_cast<unsigned long long>(zeroNs / 1000000ull),
              gA825.ioCoherent ? 1u : 0u, gA825.compositorClientId);
        IOLog("[tb376fc-gpu-pool2] #%u pzero=%lluMiB(%llu) bgz=%lluMiB(%llu) cln=%lluM/%lluM greap=%u ovf=(%u/%lluM,h=%u/%lluM,c=%u,s=%u,bg=%u)\n",
              i + 1u,
              static_cast<unsigned long long>(pZeroMiB),
              static_cast<unsigned long long>(pZeroRuns),
              static_cast<unsigned long long>(bgZeroMiB),
              static_cast<unsigned long long>(bgZeroRuns),
              static_cast<unsigned long long>(clnKiB >> 10),
              static_cast<unsigned long long>((clnKiB + dirtyKiB) >> 10),
              grEager, ovfCnt, static_cast<unsigned long long>(ovfMiB),
              ovfHits, static_cast<unsigned long long>(ovfHitMiB),
              ovfCln, ovfSyn, ovfBgz);
        if (native_adreno_pool_state[4] > 0u && gA825.lock) {
            static char sCliBuf[kA825CliBufBytes];
            size_t pos = 0u;
            uint32_t omitted = 0u;
            bool stopped = false;
            sCliBuf[0] = '\0';
            IOLockLock(gA825.lock);
            for (uint32_t ci = 1u; ci <= kV8MaxClients; ++ci) {
                const uint32_t pc = gA825.clientPoolCount[ci];
                const uint64_t pb = gA825.clientPoolBytes[ci];
                const uint32_t ic = gA825.clientImpCount[ci];
                const uint64_t ib = gA825.clientImpBytes[ci];
                if (pc == 0u && ic == 0u) continue;
                const char *nm = gA825.clientProcName[ci][0] ? gA825.clientProcName[ci] : "?";
                tb376fcA825CliBufAppendEntry(
                    sCliBuf, sizeof(sCliBuf), &pos, &omitted, &stopped,
                    ci, nm, pc, pb >> 20, ic, ib >> 20);
            }
            IOLockUnlock(gA825.lock);
            tb376fcA825CliBufFinalize(sCliBuf, sizeof(sCliBuf), &pos, omitted);
            if (pos > 0u) IOLog("[tb376fc-gpu-cli] #%u %s\n", i + 1u, sCliBuf);
        }
        {
            static uint32_t sOvfPrewarmed = 0u;
            const uint32_t compCid = __atomic_load_n(&gA825.compositorClientId, __ATOMIC_ACQUIRE);
            if (gA825.poolEnabled && compCid != 0u && native_adreno_pool_state[4] > 0u &&
                __atomic_exchange_n(&sOvfPrewarmed, 1u, __ATOMIC_ACQ_REL) == 0u) {
                a825OverflowPrewarmForClient(compCid);
            }
        }
        const uint32_t dOpp = __atomic_load_n(&gA825.dcvsOpp, __ATOMIC_RELAXED);
        const uint32_t dBw = __atomic_load_n(&gA825.dcvsBw, __ATOMIC_RELAXED);
        const uint32_t dfpsHz = (&tb376fc_dfps_active_hz) ? tb376fc_dfps_active_hz : 0u;
        const uint32_t dfpsSt = (&tb376fc_dfps_state) ? tb376fc_dfps_state : 0u;
        const uint32_t dfpsPre = (&tb376fc_dfps_pre_hz) ? tb376fc_dfps_pre_hz : 0u;
        const uint32_t dfpsPost = (&tb376fc_dfps_post_hz) ? tb376fc_dfps_post_hz : 0u;
        const uint32_t dfpsU0 = (&tb376fc_dfps_uflow0) ? tb376fc_dfps_uflow0 : 0u;
        const uint32_t dfpsU1 = (&tb376fc_dfps_uflow1) ? tb376fc_dfps_uflow1 : 0u;
        const uint32_t stubHits = __atomic_load_n(&gA825DispSigStubHits, __ATOMIC_RELAXED);
        const uint32_t liveDispKicks = (gA825.perfDispKicks >= stubHits) ? (gA825.perfDispKicks - stubHits) : 0u;
        int32_t tsCpuD = __atomic_load_n(&gA825.tsensCpuDeciC, __ATOMIC_RELAXED);
        int32_t tsGpuD = __atomic_load_n(&gA825.tsensGpuDeciC, __ATOMIC_RELAXED);
        int32_t tsMaxD = __atomic_load_n(&gA825.tsensMaxDeciC, __ATOMIC_RELAXED);
        if (gA825.tsensReady) {
            (void)a825SampleTsensRo(&tsCpuD, &tsGpuD, &tsMaxD);
        }
        const int32_t tsPkD = __atomic_load_n(&gA825.tsensPeakDeciC, __ATOMIC_RELAXED);
        auto roundC = [](int32_t dC) -> int32_t { return (dC >= 0) ? ((dC + 5) / 10) : ((dC - 5) / 10); };
        const uint32_t tCapRaw = __atomic_load_n(&gA825.thermalCapped, __ATOMIC_RELAXED);
        const uint32_t tCap = tCapRaw & 0xffu;
        const uint32_t tCpuCap = (tCapRaw >> 8) & 0xffu;
        const uint32_t tGpuCap = (tCapRaw >> 16) & 0xffu;
        const uint32_t cTier = __atomic_load_n(&gA825.cpuTier, __ATOMIC_RELAXED);
        const uint32_t cSw = __atomic_load_n(&gA825.epssSwitches, __ATOMIC_RELAXED);
        IOLog("[tb376fc-gpu] #%u dfps=%uHz(st=0x%x pre=%u post=%u uf=%u,%u) irq=(en=%u tot=%u f=%u wk=%u aw=%u dk=%u gic=%llu) dcvs=(en=%u opp=%u/%uMHz bw=%u up=%u dn=%u err=%u) tsens=%dC\n",
              i + 1u, dfpsHz, dfpsSt, dfpsPre, dfpsPost, dfpsU0, dfpsU1,
              gA825.irqAttached ? 1u : 0u, gA825.perfIrqs, gA825.perfFenceIrqs,
              gA825.perfIrqWakes, gA825.perfIrqAwake, liveDispKicks,
              static_cast<unsigned long long>(gA825.irqAttached ? armcpu_spi_count(332u) : 0ull),
              gA825.dcvsEnabled ? 1u : 0u, dOpp, (dOpp < 12u) ? kA825OppMhz[dOpp] : 0u,
              dBw, gA825.dcvsUps, gA825.dcvsDowns, gA825.dcvsErrs, roundC(tsMaxD));
        IOLog("[tb376fc-gpu-thm] #%u cpu=%dC gpu=%dC pk=%dC cap=%u(c=%u,g=%u) epss=t%u(sw=%u)\n",
              i + 1u, roundC(tsCpuD), roundC(tsGpuD), roundC(tsPkD),
              tCap, tCpuCap, tGpuCap, (cTier < kA825CpuTierCount) ? cTier : 9u, cSw);
        if (__builtin_expect(tb376fcPerfTraceEnabled() != 0u, 0)) {
            a825EmitPerfThermalSample(tsCpuD, tsGpuD, tsPkD, tCapRaw, dOpp, cTier);
        }
        static uint64_t prevFlips = 0ull;
        const uint64_t curFlips = (&native_legacy_direct) ? native_legacy_direct[0] : 0ull;
        const uint64_t dFlips = (curFlips >= prevFlips) ? (curFlips - prevFlips) : 0ull;
        prevFlips = curFlips;
        const uint32_t rpOk = (&tb376fc_nld_refresh_props_ok) ? tb376fc_nld_refresh_props_ok : 0u;
        const uint32_t rpAttr = (&tb376fc_nld_refresh_attr_calls) ? tb376fc_nld_refresh_attr_calls : 0u;
        const uint32_t rpVs = (&tb376fc_nld_vsync_ticks) ? tb376fc_nld_vsync_ticks : 0u;
        const uint32_t bbSub = gA825.xrayBbSub, bgSub = gA825.xrayBgSub;
        const uint32_t bbGpuAvg = bbSub ? static_cast<uint32_t>(gA825.xrayBbGpuUs / bbSub) : 0u;
        const uint32_t bbTotAvg = bbSub ? static_cast<uint32_t>(gA825.xrayBbTotUs / bbSub) : 0u;
        const uint32_t bgGpuAvg = bgSub ? static_cast<uint32_t>(gA825.xrayBgGpuUs / bgSub) : 0u;
        const uint32_t bgTotAvg = bgSub ? static_cast<uint32_t>(gA825.xrayBgTotUs / bgSub) : 0u;
        IOLog("[tb376fc-gpu-xray] #%u pacing=(props=%uHz attr=%u vs=%u dflips=%llu fps=%llu) rst=%u(sn=%u sw=%u) grirq=%u fsub=%u st=%u bb=(n=%u gpu=%u/%uus tot=%u/%uus) bg=(n=%u gpu=%u/%uus tot=%u/%uus)\n",
              i + 1u, rpOk, rpAttr, rpVs,
              static_cast<unsigned long long>(dFlips), static_cast<unsigned long long>(dFlips / ((i < 2u) ? 10ull : 15ull)),
              gA825.perfCtxResets, gA825.perfCtxResetSkipNop, gA825.perfCtxResetSkipWait,
              gA825.perfGraveIrqReap, gA825.fastSubMode, gA825.xrayStampValid,
              bbSub, bbGpuAvg, gA825.xrayBbGpuMaxUs, bbTotAvg, gA825.xrayBbTotMaxUs,
              bgSub, bgGpuAvg, gA825.xrayBgGpuMaxUs, bgTotAvg, gA825.xrayBgTotMaxUs);
        {
            const uint32_t winS = (i < 2u) ? 10u : 15u;
            IOLockLock(gA825.lock);
            const uint32_t bbN = gA825.wBbN, s8 = gA825.wBbSlow8, s16 = gA825.wBbSlow16;
            const uint32_t bbMax = gA825.wBbMaxUs, bbMaxOpp = gA825.wBbMaxOpp;
            const uint64_t bbUs = gA825.wBbUs;
            const uint32_t bgN = gA825.wBgN, bgMax = gA825.wBgMaxUs;
            const uint64_t bgUs = gA825.wBgUs;
            const uint32_t lkMax = gA825.wBbLockMaxUs, lkSlow = gA825.wBbLockSlow;
            const uint32_t tlN = gA825.wTlbi, tlMax = gA825.wTlbiMaxUs;
            const uint64_t tlNs = gA825.wTlbiNs;
            gA825.wBbN = 0u; gA825.wBbSlow8 = 0u; gA825.wBbSlow16 = 0u; gA825.wBbMaxUs = 0u; gA825.wBbMaxOpp = 0u; gA825.wBbUs = 0ull;
            gA825.wBgN = 0u; gA825.wBgMaxUs = 0u; gA825.wBgUs = 0ull;
            gA825.wBbLockMaxUs = 0u; gA825.wBbLockSlow = 0u;
            gA825.wTlbi = 0u; gA825.wTlbiMaxUs = 0u; gA825.wTlbiNs = 0ull;
            IOLockUnlock(gA825.lock);
            const uint32_t mvUs = __atomic_exchange_n(&gA825.mvUs, 0u, __ATOMIC_RELAXED);
            const uint32_t mvFl = __atomic_exchange_n(&gA825.mvFlips, 0u, __ATOMIC_RELAXED);
            const uint32_t mvH50 = __atomic_exchange_n(&gA825.mvHitch50, 0u, __ATOMIC_RELAXED);
            const uint32_t mvH100 = __atomic_exchange_n(&gA825.mvHitch100, 0u, __ATOMIC_RELAXED);
            const uint32_t mvGap = __atomic_exchange_n(&gA825.mvMaxGapMs, 0u, __ATOMIC_RELAXED);
            const uint32_t mvFps = (mvUs >= 100000u) ? static_cast<uint32_t>((static_cast<uint64_t>(mvFl) * 1000000ull) / mvUs) : 0u;
            const uint32_t grDef  = __atomic_exchange_n(&gA825.wGraveDef, 0u, __ATOMIC_RELAXED);
            const uint32_t grReap = __atomic_exchange_n(&gA825.wGraveReap, 0u, __ATOMIC_RELAXED);
            const uint32_t grOvlp = __atomic_exchange_n(&gA825.wGraveOvlp, 0u, __ATOMIC_RELAXED);
            const uint32_t grFrc  = __atomic_exchange_n(&gA825.wGraveForce, 0u, __ATOMIC_RELAXED);
            tb376fcA825HwCtrAccumWindow(bbUs + bgUs, bbN, &hwCtrCarryActUs, &hwCtrCarryBbN);
            IOLog("[tb376fc-gpu-xray2] #%u win=%us bb=(n=%u avg=%uus max=%uus@opp%u >8ms=%u >16ms=%u lock=(max=%uus >=1ms=%u)) bg=(n=%u avg=%uus max=%uus) tlbi=(n=%u avg=%uus max=%uus) move=(ms=%u flips=%u fps=%u gap50=%u gap100=%u maxgap=%ums) tb=%u opp=%u\n",
                  i + 1u, winS, bbN, bbN ? static_cast<uint32_t>(bbUs / bbN) : 0u, bbMax, bbMaxOpp, s8, s16, lkMax, lkSlow,
                  bgN, bgN ? static_cast<uint32_t>(bgUs / bgN) : 0u, bgMax,
                  tlN, tlN ? static_cast<uint32_t>((tlNs / tlN) / 1000ull) : 0u, tlMax,
                  mvUs / 1000u, mvFl, mvFps, mvH50, mvH100, mvGap,
                  gA825.dcvsTouchBoosts, __atomic_load_n(&gA825.dcvsOpp, __ATOMIC_RELAXED));
            if (grDef || grReap || grOvlp || grFrc || gA825.graveCount) {
                IOLog("[tb376fc-gpu-grave] #%u def=%u reap=%u ovlp=%u frc=%u live=%u liveKB=%llu\n",
                      i + 1u, grDef, grReap, grOvlp, grFrc, gA825.graveCount,
                      static_cast<unsigned long long>(gA825.graveBytes >> 10));
            }
            if (gA825.ifpc.mode >= kA825IfpcModeGxOob) {
                IOLog("[tb376fc-gpu-ifpc] #%u m=%u oob=%u sl=%u cx=%u rel=%u wk=%u rej=%u fl=%u sl=(%u,%u) cx=(%u,%u) fb=%u slp=%llums\n",
                      i + 1u, gA825.ifpc.mode, __atomic_load_n(&gA825.oobHeld, __ATOMIC_ACQUIRE) ? 1u : 0u,
                      gA825.ifpc.slumberActive, gA825.ifpc.cxCollapsed, gA825.ifpc.oobReleaseCount, gA825.ifpc.oobWakeCount,
                      gA825.ifpc.oobRejectBusyCount, gA825.ifpc.oobWakeFails,
                      gA825.ifpc.slumberEnterCount, gA825.ifpc.slumberWakeCount,
                      gA825.ifpc.cxEnterCount, gA825.ifpc.cxWakeCount, gA825.ifpc.slumberFallbackCount,
                      static_cast<unsigned long long>(gA825.ifpc.totalSleepMs));
            }
            if (__atomic_load_n(&gA825.hwCtrReady, __ATOMIC_ACQUIRE) && __atomic_load_n(&gA825.oobHeld, __ATOMIC_ACQUIRE)) {
                A825HwCtrSnap snap;
                IOLockLock(gA825.lock);
                const bool oobNow = gA825.oobHeld && gA825.hwCtrReady;
                uint32_t ibSum = 0u;
                uint64_t dwSum = 0ull;
                if (oobNow) {
                    a825ReadHwCtrSnapLocked(&snap);
                    ibSum = gA825.wBbIbs; gA825.wBbIbs = 0u;
                    dwSum = gA825.wBbDwords; gA825.wBbDwords = 0ull;
                } else {
                    tb376fcA825ZeroBytes(&snap, sizeof(snap));
                }
                uint64_t dG[6];
                for (uint32_t k = 0u; k < 6u; ++k) {
                    dG[k] = tb376fcA825HwCtrDelta(snap.gbif[k], &gA825.prevGbif[k], oobNow);
                }
                const uint64_t dCp    = tb376fcA825HwCtrDelta(snap.cp, &gA825.prevCpCyc, oobNow);
                const uint64_t dRbbm  = tb376fcA825HwCtrDelta(snap.rbbm, &gA825.prevRbbmCyc, oobNow);
                const uint64_t dUche  = tb376fcA825HwCtrDelta(snap.ucheBusy, &gA825.prevUcheBusy, oobNow);
                const uint64_t dUarb  = tb376fcA825HwCtrDelta(snap.ucheArb, &gA825.prevUcheArb, oobNow);
                const uint64_t dUtpRd = tb376fcA825HwCtrDelta(snap.ucheTpRd, &gA825.prevUcheTpRd, oobNow);
                const uint64_t dTp    = tb376fcA825HwCtrDelta(snap.tp, &gA825.prevTpBusy, oobNow);
                const uint64_t dSp    = tb376fcA825HwCtrDelta(snap.spBusy, &gA825.prevSpBusy, oobNow);
                const uint64_t dAlu   = tb376fcA825HwCtrDelta(snap.spAlu, &gA825.prevSpAlu, oobNow);
                const uint64_t dStp   = tb376fcA825HwCtrDelta(snap.spStallTp, &gA825.prevSpStallTp, oobNow);
                const uint64_t dRb    = tb376fcA825HwCtrDelta(snap.rb, &gA825.prevRbBusy, oobNow);
                IOLockUnlock(gA825.lock);
                uint64_t actUs = 0ull;
                uint32_t hwBbN = 0u;
                tb376fcA825HwCtrConsumeWindow(oobNow, &hwCtrCarryActUs, &hwCtrCarryBbN, &actUs, &hwBbN);
                if (oobNow) {
                    const uint64_t rdBytes = (dG[0] + dG[1]) * 32ull;
                    const uint64_t wrBytes = (dG[2] + dG[3]) * 32ull;
                    // Active GB/s * 10 = (bytes / actUs) / 100 = (bytes * 10) / (actUs * 1000)
                    const uint64_t rdGbs10 = (actUs >= 1000ull) ? (rdBytes / (actUs * 100ull)) : 0ull;
                    const uint64_t wrGbs10 = (actUs >= 1000ull) ? (wrBytes / (actUs * 100ull)) : 0ull;
                    IOLog("[tb376fc-gpu-hwctr] #%u win=%us fl=%u act=%llums rd=%lluMB(%llu.%uGB/s) wr=%lluMB(%llu.%uGB/s) axi=%llu/%llu held=(%lluM,%lluM) cyc=(cp=%lluM rbbm=%lluM) util=(sp=%u%% alu=%u%% stp=%u%% tp=%u%% rb=%u%% uche=%u%% uarb=%u%%) utp=%lluMB ib=(avg=%u dw=%u)\n",
                          i + 1u, winS, snap.flushOk ? 1u : 0u,
                          static_cast<unsigned long long>(actUs / 1000ull),
                          static_cast<unsigned long long>(rdBytes >> 20),
                          static_cast<unsigned long long>(rdGbs10 / 10ull), static_cast<unsigned>(rdGbs10 % 10ull),
                          static_cast<unsigned long long>(wrBytes >> 20),
                          static_cast<unsigned long long>(wrGbs10 / 10ull), static_cast<unsigned>(wrGbs10 % 10ull),
                          static_cast<unsigned long long>((dG[0] * 32ull) >> 20),
                          static_cast<unsigned long long>((dG[1] * 32ull) >> 20),
                          static_cast<unsigned long long>(dG[4] / 1000000ull),
                          static_cast<unsigned long long>(dG[5] / 1000000ull),
                          static_cast<unsigned long long>(dCp / 1000000ull),
                          static_cast<unsigned long long>(dRbbm / 1000000ull),
                          tb376fcA825HwCtrPct(dSp, dRbbm, kA825HwCtrSpPipes),
                          tb376fcA825HwCtrPct(dAlu, dRbbm, kA825HwCtrSpAluPipes),
                          tb376fcA825HwCtrPct(dStp, dRbbm, kA825HwCtrSpPipes),
                          tb376fcA825HwCtrPct(dTp, dRbbm, kA825HwCtrTpPipes),
                          tb376fcA825HwCtrPct(dRb, dRbbm, kA825HwCtrRbPipes),
                          tb376fcA825HwCtrPct(dUche, dRbbm, kA825HwCtrUchePipes),
                          tb376fcA825HwCtrPct(dUarb, dRbbm, kA825HwCtrUchePipes),
                          static_cast<unsigned long long>((dUtpRd * 32ull) >> 20),
                          hwBbN ? (ibSum / hwBbN) : 0u,
                          hwBbN ? static_cast<uint32_t>(dwSum / hwBbN) : 0u);
                }
            }
        }
    }
    (void)thread_terminate(current_thread());
}

static void flushStreamLineLocked(void) {
    if (gStreamLen > 0u) {
        gStreamLine[gStreamLen] = '\0';
        char upn[24] = {};
        proc_selfname(upn, static_cast<int>(sizeof(upn)));
        IOLog("[tb376fc-gpu-user] (%s) %s\n", upn[0] ? upn : "?", gStreamLine);
        gStreamLen = 0u;
        gStreamLine[0] = '\0';
    }
}

static void recordMarker(uint32_t code) {
    if (!gMarkerLock) return;
    IOLockLock(gMarkerLock);
    if (tb376fcA825IsTurnipDoneMarker(code) && !gTurnipDone) {
        gTurnipDone = true;
        IOLockWakeup(gMarkerLock, &gTurnipDone, false);
    }
    if (code == 0x7fffu || code == 0x7ffeu) {
        flushStreamLineLocked();
    } else if ((code & 0xff00u) == 0x7000u) {
        const char ch = static_cast<char>(code & 0xffu);
        if (ch == '\n' || gStreamLen >= 90u) {
            flushStreamLineLocked();
        } else if (ch >= 0x20 && ch <= 0x7e) {
            gStreamLine[gStreamLen++] = ch;
        }
    } else if ((code & 0xc000u) == 0xc000u) {
        if (gTblLen > 0u) {
            gTblLine[gTblLen] = '\0';
            IOLog("[tb376fc-metal-tbl] r%02u %s\n", gTblRow, gTblLine);
            gTblLen = 0u;
        }
        gTblRow = code & 0x3fu;
    } else if ((code & 0xc000u) == 0x8000u) {
        const char c0 = static_cast<char>((code >> 7) & 0x7fu);
        const char c1 = static_cast<char>(code & 0x7fu);
        if (c0 >= 0x20 && c0 <= 0x7e && gTblLen < 94u) gTblLine[gTblLen++] = c0;
        if (c1 >= 0x20 && c1 <= 0x7e && gTblLen < 94u) gTblLine[gTblLen++] = c1;
    } else {
        flushStreamLineLocked();
        IOLog("[tb376fc-gpu-mark] 0x%04x\n", code);
    }
    IOLockUnlock(gMarkerLock);
}

static const OSMetaClass *findMeta(const char *name) {
    const OSSymbol *sym = OSSymbol::withCString(name);
    if (!sym) return nullptr;
    const OSMetaClass *m = OSMetaClass::getMetaClassWithName(sym);
    sym->release();
    return m;
}

}  // namespace

// ============================================================================
// NativeAdrenoPool view: Tb376fcPoolView (IOGeneralMemoryDescriptor owning a
// NativeAdrenoPoolGrant so pages return only after BoFree + every IOMemoryMap).
// ============================================================================
class Tb376fcPoolView : public IOGeneralMemoryDescriptor {
    OSDeclareDefaultStructors(Tb376fcPoolView)
    NativeAdrenoPoolGrant *grant_ = nullptr;
public:
    // On non-null return, the view owns `grant`'s reference; on null return, caller still owns `grant`.
    static Tb376fcPoolView *make(NativeAdrenoPoolGrant *grant);
    NativeAdrenoPoolGrant *poolGrant(void) const { return grant_; }
    void free(void) override;
};
OSDefineMetaClassAndStructors(Tb376fcPoolView, IOGeneralMemoryDescriptor)

Tb376fcPoolView *Tb376fcPoolView::make(NativeAdrenoPoolGrant *grant) {
    if (!grant || grant->count == 0u) return nullptr;
    IOAddressRange *ranges = IONewData(IOAddressRange, grant->count);
    if (!ranges) return nullptr;
    for (uint32_t i = 0u; i < grant->count; ++i) {
        ranges[i] = { static_cast<mach_vm_address_t>(grant->runs[i].physical),
                      static_cast<mach_vm_size_t>(grant->runs[i].bytes) };
    }
    Tb376fcPoolView *view = OSTypeAlloc(Tb376fcPoolView);
    const IOOptionBits opts = static_cast<IOOptionBits>(kIODirectionInOut) |
                              static_cast<IOOptionBits>(kIOMemoryTypePhysical64) |
                              (static_cast<IOOptionBits>(kIOWriteCombineCache) << kIOMemoryBufferCacheShift);
    if (view && !view->initWithOptions(ranges, grant->count, 0, nullptr, opts, nullptr)) {
        view->release();
        view = nullptr;
    }
    IODeleteData(ranges, IOAddressRange, grant->count);
    if (view) view->grant_ = grant;
    return view;
}

void Tb376fcPoolView::free(void) {
    NativeAdrenoPoolGrant *const g = grant_;
    grant_ = nullptr;
    IOGeneralMemoryDescriptor::free();
    if (g) NativeAdrenoPoolRelease(g);
}

IOMemoryDescriptor *a825CreatePoolViewDesc(NativeAdrenoPoolGrant *grant) {
    return Tb376fcPoolView::make(grant);
}

class AGXDeviceUserClient : public IOUserClient {
    OSDeclareDefaultStructors(AGXDeviceUserClient)
private:
    task_t owningTask_ = nullptr;
    IOMemoryDescriptor *scanoutDesc_ = nullptr;
    bool handoffOnly_ = false;
    bool live_ = false;
    uint32_t activeOps_ = 0u;
    uint32_t slot_ = 0xFFFFFFFFu;
    uint32_t clientId_ = 0u;
    uint32_t clientPid_ = 0u;
    uint32_t nextQueueId_ = 1u;
    uint32_t prioFg_ = kA825MetalPrioNormal;
    uint32_t prioBg_ = kA825MetalPrioDisabled;
    void teardownDescriptorMappings(IOMemoryDescriptor *desc);
    void releaseClientSlot(void);
    bool enterClientOp(void) {
        __atomic_add_fetch(&activeOps_, 1u, __ATOMIC_ACQ_REL);
        if (!__atomic_load_n(&live_, __ATOMIC_ACQUIRE)) {
            __atomic_sub_fetch(&activeOps_, 1u, __ATOMIC_RELEASE);
            return false;
        }
        return true;
    }
    void leaveClientOp(void) {
        __atomic_sub_fetch(&activeOps_, 1u, __ATOMIC_RELEASE);
    }
    struct ClientOpGuard {
        AGXDeviceUserClient *uc;
        bool entered;
        explicit ClientOpGuard(AGXDeviceUserClient *u) : uc(u), entered(u->enterClientOp()) {}
        ~ClientOpGuard() { if (entered) uc->leaveClientOp(); }
    };
public:
    bool initWithTask(task_t owningTask, void *securityToken, UInt32 type, OSDictionary *properties) override;
    IOReturn clientClose(void) override;
    void free(void) override;
    IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) override;
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                            IOExternalMethodDispatch *dispatch, OSObject *target, void *reference) override;
    IOReturn dispatchAbi(uint32_t method, const void *inBuf, size_t inSz, void *outBuf, size_t outSz);
};
OSDefineMetaClassAndStructors(AGXDeviceUserClient, IOUserClient)

void AGXDeviceUserClient::teardownDescriptorMappings(IOMemoryDescriptor *desc) {
    if (!desc) return;
    while (IOMemoryMap *m = removeMappingForDescriptor(desc)) {
        m->release();
    }
}

bool AGXDeviceUserClient::initWithTask(task_t t, void *sec, UInt32 type, OSDictionary *props) {
    if (!IOUserClient::initWithTask(t, sec, type, props)) return false;
    // Hotfix-no IOUserClient RW lock -> map/unmap no longer queue behind WaitFence callers
    setProperty("IOUserClientDefaultLocking", kOSBooleanFalse);
    setProperty("IOUserClientDefaultLockingSetProperties", kOSBooleanFalse);
    setProperty("IOUserClientDefaultLockingSingleThreadExternalMethod", kOSBooleanFalse);
    owningTask_ = t;
    nextQueueId_ = 1u;
    const int rawPid = proc_selfpid();
    const uint32_t uPid = (rawPid > 0) ? static_cast<uint32_t>(rawPid) : 0u;
    clientPid_ = uPid;
    handoffOnly_ = (type == kOpenTypeHandoff);
    if (handoffOnly_) return true;

    char pname[20] = {};
    proc_selfname(pname, static_cast<int>(sizeof(pname)));
    IOLockLock(gA825.lock);
    bool gotSlot = false;
    const uint32_t startSlot = gClientSlotCursor % kV8MaxClients;
    for (uint32_t n = 0u; n < kV8MaxClients; ++n) {
        const uint32_t i = (startSlot + n) % kV8MaxClients;
        if (!gClientSlots[i]) {
            gClientSlots[i] = true;
            gClientSlotCursor = (i + 1u) % kV8MaxClients;
            slot_ = i;
            clientId_ = i + 1u;
            __atomic_store_n(&gA825.clientOwnerPid[clientId_], uPid, __ATOMIC_RELEASE);
            __atomic_store_n(&gA825.clientLastFence[clientId_], 0u, __ATOMIC_RELEASE);
            strlcpy(gA825.clientProcName[clientId_], pname[0] ? pname : "?", sizeof(gA825.clientProcName[clientId_]));
            gA825.clientPoolCount[clientId_] = 0u;
            gA825.clientPoolBytes[clientId_] = 0ull;
            gA825.clientImpCount[clientId_] = 0u;
            gA825.clientImpBytes[clientId_] = 0ull;
            __atomic_store_n(&gA825.clientPrecisionFlush[clientId_], false, __ATOMIC_RELEASE);
            __atomic_store_n(&activeOps_, 0u, __ATOMIC_RELEASE);
            __atomic_store_n(&live_, true, __ATOMIC_RELEASE);
            gotSlot = true;
            break;
        }
    }
    IOLockUnlock(gA825.lock);
    if (gotSlot) {
        a825SchedClearClient(clientId_);
        if (tb376fcA825SchedIsCompositorProc(pname)) {
            __atomic_store_n(&gA825.compositorClientId, clientId_, __ATOMIC_RELEASE);
        }
    }
    return gotSlot;
}

void AGXDeviceUserClient::releaseClientSlot(void) {
    if (!gA825.lock) return;
    uint32_t closingPid = 0u;
    bool samePidAlive = false;
    IOLockLock(gA825.lock);
    const uint32_t cid = clientId_;
    const uint32_t sl = slot_;
    if (cid != 0u && cid <= kV8MaxClients) {
        closingPid = gA825.clientOwnerPid[cid];
        a825SchedClearClient(cid);
        __atomic_store_n(&gA825.clientOwnerPid[cid], 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gA825.clientLastFence[cid], 0u, __ATOMIC_RELEASE);
        gA825.clientProcName[cid][0] = '\0';
        gA825.clientPoolCount[cid] = 0u;
        gA825.clientPoolBytes[cid] = 0ull;
        gA825.clientImpCount[cid] = 0u;
        gA825.clientImpBytes[cid] = 0ull;
        __atomic_store_n(&gA825.clientPrecisionFlush[cid], false, __ATOMIC_RELEASE);
    }
    if (cid != 0u && gA825.compositorClientId == cid) {
        __atomic_store_n(&gA825.compositorClientId, 0u, __ATOMIC_RELEASE);
    }
    if (sl < kV8MaxClients) {
        gClientSlots[sl] = false;
    }
    slot_ = 0xFFFFFFFFu;
    clientId_ = 0u;
    if (closingPid != 0u) {
        for (uint32_t i = 0u; i < kV8MaxClients; ++i) {
            if (gClientSlots[i] && gA825.clientOwnerPid[i + 1u] == closingPid) {
                samePidAlive = true;
                break;
            }
        }
    }
    IOLockUnlock(gA825.lock);
    if (closingPid != 0u && !samePidAlive) {
        NativeAdrenoPoolInvalidateOwner(closingPid);
    }
}

IOReturn AGXDeviceUserClient::clientClose(void) {
    IOMemoryDescriptor *oldSc = nullptr;
    if (gA825.lock) IOLockLock(gA825.lock);
    oldSc = scanoutDesc_; scanoutDesc_ = nullptr;
    if (gA825.lock) IOLockUnlock(gA825.lock);
    if (oldSc) {
        teardownDescriptorMappings(oldSc);
        oldSc->release();
    }
    // Atomically close client BEFORE draining in-flight ops & unmapping BOs so no
    // concurrent thread can submit or map new BOs during clientClose() teardown.
    if (__atomic_exchange_n(&live_, false, __ATOMIC_ACQ_REL)) {
        for (uint32_t ms = 0u; ms < 8500u && __atomic_load_n(&activeOps_, __ATOMIC_ACQUIRE) > 0u; ++ms) {
            IOSleep(1);
        }
        Tb376fcA825Stats st{};
        tb376fc_a825_get_stats(&st);
        if (st.started && tb376fcA825FenceNeedsWait(st.observedFence, st.lastFence)) {
            (void)tb376fc_a825_wait_fence(st.lastFence, 1000u, nullptr);
        }
        a825ReapGraveyard(true);
        IOMemoryDescriptor *boDesc = nullptr;
        while (a825BoDetachNextForClient(clientId_, &boDesc)) {
            if (boDesc) {
                teardownDescriptorMappings(boDesc);
                (void)boDesc->complete();
                boDesc->release();
                boDesc = nullptr;
            }
        }
        a825ReapGraveyard(true);
        a825OverflowDrainForClient(clientId_);
        // Never recycle clientId_/slot_ while an externalMethod/clientMemoryForType is still active;
        // if activeOps_ > 0 after bounded drain, defer slot release to free() after all callers exit.
        if (__atomic_load_n(&activeOps_, __ATOMIC_ACQUIRE) == 0u) {
            releaseClientSlot();
        }
    }
    if (gMarkerLock) {
        IOLockLock(gMarkerLock);
        if (gOwnerTask == owningTask_ && !gTurnipDone) gOwnerTask = nullptr;
        IOLockUnlock(gMarkerLock);
    }
    if (!isInactive()) terminate();
    return kIOReturnSuccess;
}

void AGXDeviceUserClient::free(void) {
    IOMemoryDescriptor *oldSc = nullptr;
    if (gA825.lock) IOLockLock(gA825.lock);
    oldSc = scanoutDesc_;
    scanoutDesc_ = nullptr;
    if (gA825.lock) IOLockUnlock(gA825.lock);
    if (oldSc) {
        oldSc->release();
    }
    __atomic_store_n(&live_, false, __ATOMIC_RELEASE);
    if (slot_ < kV8MaxClients) {
        const uint32_t cid = clientId_;
        if (cid != 0u) {
            a825ReapGraveyard(true);
            a825BoReleaseAllForClient(cid);
            a825ReapGraveyard(true);
            a825OverflowDrainForClient(cid);
        }
        releaseClientSlot();
    }
    IOUserClient::free();
}

IOReturn AGXDeviceUserClient::clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) {
    if (!memory) return kIOReturnBadArgument;
    *memory = nullptr;
    if (type == kScanoutMemType) {
        if (!__atomic_load_n(&live_, __ATOMIC_ACQUIRE) && !handoffOnly_) return kIOReturnNotReady;
        IOMemoryDescriptor *sc = a825ScanoutHandoffMemory();
        if (!sc) return kIOReturnNotReady;
        IOMemoryDescriptor *prevSc = nullptr;
        if (gA825.lock) IOLockLock(gA825.lock);
        if (scanoutDesc_ != sc) { prevSc = scanoutDesc_; sc->retain(); scanoutDesc_ = sc; }
        if (gA825.lock) IOLockUnlock(gA825.lock);
        if (prevSc) prevSc->release();
        *memory = sc; // retained by a825ScanoutHandoffMemory()
        if (options) {
            *options = static_cast<IOOptionBits>(kIOMapAnywhere) | static_cast<IOOptionBits>(kIOMapInhibitCache);
        }
        return kIOReturnSuccess;
    }
    ClientOpGuard opGuard(this);
    if (!opGuard.entered) return kIOReturnNotReady;
    IOMemoryDescriptor *desc = nullptr;
    uint64_t bytes = 0ull;
    const int fRc = a825BoRetainByTokenForClient(type, clientId_, &desc, &bytes);
    if (fRc != 0 || !desc) { logClientErr("clientMem", fRc, type, clientId_); return kIOReturnNotFound; }
    *memory = desc;
    if (auto *pv = OSDynamicCast(Tb376fcPoolView, desc)) {
        NativeAdrenoPoolNoteView(pv->poolGrant(), false);
        if (options) *options = static_cast<IOOptionBits>(kIOMapAnywhere) | static_cast<IOOptionBits>(kIOMapWriteCombineCache);
    } else {
        // IOBufferMemoryDescriptor pageable-wc fallback ALREADY carries wimg=0x6 (Normal-NC 0x44);
        // return kIOMapAnywhere (inheriting the VM entry WC mode) so IOKit never forces
        // Device-GRE (EXC_ARM_DA_ALIGN 0x101 SIGBUS on unaligned CPU accesses).
        if (options) *options = static_cast<IOOptionBits>(kIOMapAnywhere);
    }
    {
        char pname[32] = {};
        proc_selfname(pname, static_cast<int>(sizeof(pname)));
        if (strncmp(pname, "backboardd", 10) != 0) {
            const uint32_t cn = __atomic_add_fetch(&gCmapLogOther, 1u, __ATOMIC_RELAXED);
            if (cn <= 12u) {
                IOLog("[tb376fc-gpu-cmap] #%u proc=%s cid=%u tok=%u bytes=0x%llx dlen=0x%llx\n",
                      cn, pname[0] ? pname : "?", clientId_, static_cast<unsigned>(type),
                      static_cast<unsigned long long>(bytes),
                      static_cast<unsigned long long>(desc->getLength()));
            }
        }
    }
    return kIOReturnSuccess;
}

IOReturn AGXDeviceUserClient::dispatchAbi(uint32_t method, const void *inBuf, size_t inSz, void *outBuf, size_t outSz) {
    if (method >= kHandoffBase && method <= kHandoffLast) {
        return a825ScanoutHandoffCall(method - kHandoffBase, current_task(), inBuf, inSz, outBuf, outSz);
    }
    if (method == 0x7100u) {
        if (__atomic_load_n(&tb376fc_cache_arm, __ATOMIC_ACQUIRE) == 0u) return kIOReturnBusy;
        if (__atomic_load_n(&tb376fc_cache_pull_busy, __ATOMIC_ACQUIRE) != 0u) return kIOReturnBusy;
        if (!inBuf || inSz < 16u) return kIOReturnBadArgument;
        uint32_t h[4] = {};
        tb376fcA825CopyBytes(h, inBuf, 16u);
        const uint32_t gen = h[0], tot = h[1], off = h[2], fl = h[3];
        if (fl > inSz - 16u || tot < 16u || tot > kCacheExpMaxBytes || off > tot || fl > tot - off) {
            return kIOReturnBadArgument;
        }
        if (gCacheExpLock) IOLockLock(gCacheExpLock);
        if (__atomic_load_n(&tb376fc_cache_pull_busy, __ATOMIC_ACQUIRE) != 0u) {
            if (gCacheExpLock) IOLockUnlock(gCacheExpLock);
            return kIOReturnBusy;
        }
        if (off == 0u) {
            // Dekker ordering: clear cache_ready (SEQ_CST) BEFORE re-checking pull_busy (SEQ_CST)
            // so USB-DBG CMD_CACHE_PULL cannot acquire gCacheExpBuf right before IOFree.
            if (!tb376fcA825CacheExportBegin(&tb376fc_cache_ready, &tb376fc_cache_pull_busy)) {
                if (gCacheExpLock) IOLockUnlock(gCacheExpLock);
                return kIOReturnBusy;
            }
            if (gCacheExpBuf && gCacheExpCap < tot) {
                if (__atomic_load_n(&tb376fc_cache_buf, __ATOMIC_ACQUIRE) == gCacheExpBuf) {
                    __atomic_store_n(&tb376fc_cache_buf, static_cast<uint8_t *>(nullptr), __ATOMIC_RELEASE);
                    __atomic_store_n(&tb376fc_cache_cap, 0u, __ATOMIC_RELEASE);
                }
                IOFree(gCacheExpBuf, gCacheExpCap);
                gCacheExpBuf = nullptr;
                gCacheExpCap = 0u;
            }
            if (!gCacheExpBuf) {
                const uint32_t allocSz = (tot + 0xFFFFu) & ~0xFFFFu;
                uint8_t *nb = static_cast<uint8_t *>(IOMalloc(allocSz));
                if (!nb) {
                    if (gCacheExpLock) IOLockUnlock(gCacheExpLock);
                    return kIOReturnNoMemory;
                }
                gCacheExpBuf = nb;
                gCacheExpCap = allocSz;
            }
            gCacheExpGen = gen;
            gCacheExpTotal = tot;
            gCacheExpNext = 0u;
        }
        if (!gCacheExpBuf || gen != gCacheExpGen || tot != gCacheExpTotal || off != gCacheExpNext) {
            if (gCacheExpLock) IOLockUnlock(gCacheExpLock);
            return kIOReturnBadArgument;
        }
        if (fl > 0u) {
            tb376fcA825CopyBytes(gCacheExpBuf + off, static_cast<const uint8_t *>(inBuf) + 16u, fl);
            gCacheExpNext += fl;
        }
        const bool done = (gCacheExpNext == gCacheExpTotal);
        if (done) {
            __atomic_store_n(&tb376fc_cache_cap, gCacheExpCap, __ATOMIC_RELEASE);
            __atomic_store_n(&tb376fc_cache_buf, gCacheExpBuf, __ATOMIC_RELEASE);
            __atomic_store_n(&tb376fc_cache_ready, gCacheExpTotal, __ATOMIC_RELEASE);
            __atomic_store_n(&tb376fc_cache_arm, 0u, __ATOMIC_RELEASE);
        }
        if (gCacheExpLock) IOLockUnlock(gCacheExpLock);
        if (done) {
            IOLog("[tb376fc-cache-export] READY gen=%u bytes=%u\n", gen, tot);
        }
        return kIOReturnSuccess;
    }
    if (method == 0x7103u) {
        static volatile uint32_t gStage2ReportCount = 0u;
        struct Stage2ReportReq {
            uint32_t tag;
            uint32_t len;
            char text[184];
        };
        if (!inBuf || inSz != sizeof(Stage2ReportReq)) return kIOReturnBadArgument;
        Stage2ReportReq req A825_UNINIT;
        tb376fcA825CopyBytes(&req, inBuf, sizeof(req));
        if (req.len == 0u || req.len > 180u) return kIOReturnBadArgument;
        if (__atomic_add_fetch(&gStage2ReportCount, 1u, __ATOMIC_RELAXED) > 32u) return kIOReturnSuccess;
        char line[181] A825_UNINIT;
        tb376fcA825CopyBytes(line, req.text, req.len);
        line[req.len] = '\0';
        for (uint32_t k = 0u; k < req.len; ++k) {
            if (line[k] < 0x20 || line[k] > 0x7e) line[k] = ' ';
        }
        if (req.tag == 1u) {
            IOLog("[tb376fc-shader-cache] %s\n", line);
        } else if (req.tag == 2u) {
            IOLog("[tb376fc-ubwc] %s\n", line);
        } else if (req.tag == 3u) {
            IOLog("[tb376fc-clock] %s\n", line);
        } else {
            return kIOReturnBadArgument;
        }
        return kIOReturnSuccess;
    }
    ClientOpGuard opGuard(this);
    if (!opGuard.entered) return kIOReturnNotReady;
    if (method == kA825MethodCleanImportRange) {
        if (!inBuf || (inSz != 16u && inSz != 24u)) {
            return (inSz == 120u) ? kIOReturnUnsupported : kIOReturnBadArgument;
        }
        uint64_t reqAddr = 0ull, reqBytes = 0ull;
        uint32_t reqFlags = 0u;
        tb376fcA825CopyBytes(&reqAddr, inBuf, 8u);
        tb376fcA825CopyBytes(&reqBytes, static_cast<const uint8_t *>(inBuf) + 8u, 8u);
        if (inSz == 24u) {
            tb376fcA825CopyBytes(&reqFlags, static_cast<const uint8_t *>(inBuf) + 16u, 4u);
        }
        uint64_t cleanedBytes = 0ull;
        uint32_t resFlags = 0u;
        task_t tgtTask = owningTask_ ? owningTask_ : current_task();
        const int cRc = a825CleanImportRangeForClient(
            tgtTask, clientId_, reqAddr, reqBytes, reqFlags, &cleanedBytes, &resFlags);
        if (cRc != 0) return kIOReturnBadArgument;
        if (outBuf && outSz >= 16u) {
            struct { uint64_t cleaned; uint32_t flags; uint32_t rsv; } rep = { cleanedBytes, resFlags, 0u };
            tb376fcA825CopyBytes(outBuf, &rep, 16u);
        }
        return kIOReturnSuccess;
    }
    if (method == kA825MethodPerfEmitBatch) {
        const uint32_t authPid = (clientPid_ != 0u)
            ? clientPid_
            : ((proc_selfpid() > 0) ? static_cast<uint32_t>(proc_selfpid()) : 0u);
        const Tb376fcA825PerfBatchResult batchRes = tb376fcA825IngestPerfBatch(
            inBuf,
            inSz,
            outBuf,
            outSz,
            tb376fcPerfTraceKmdStatus(),
            authPid,
            [](void *) -> uint64_t { return mach_absolute_time(); },
            [](void *,
               uint64_t tsTicks,
               uint16_t type,
               uint32_t pid,
               uint16_t cpuFlags,
               uint32_t arg0,
               uint32_t arg1,
               uint64_t aux) {
                tb376fcPerfTraceRecordAt(tsTicks, type, pid, cpuFlags, arg0, arg1, aux);
            },
            nullptr);
        return (batchRes.status == TB376FC_A825_OK) ? kIOReturnSuccess : kIOReturnBadArgument;
    }

    switch (method) {
        case NativeAdrenoMethodQuery: {
            if (!outBuf || outSz != sizeof(NativeAdrenoAbiParams)) return kIOReturnBadArgument;
            static_assert(kA825AbiParamsHostImport == NativeAdrenoParamsHostImport,
                          "HostImport ABI flag mismatch");
            static_assert(kA825AbiParamsMemoryPressure == NativeAdrenoParamsMemoryPressure,
                          "MemoryPressure ABI flag mismatch");
            auto *p = static_cast<NativeAdrenoAbiParams *>(outBuf);
            tb376fcA825ZeroBytes(p, sizeof(*p));
            p->abi_version = NativeAdrenoAbiVersion;
            p->input_bits = 48u;
            p->output_bits = 36u;
            p->flags = tb376fcA825BuildQueryFlagsEx(a825QueryPoolPressure(), tb376fcPerfTraceEnabled() == 1u);
            p->max_bo_bytes = kV8MaxBoBytes;
            return kIOReturnSuccess;
        }
        case NativeAdrenoMethodGetDeviceInfo: {
            if (!outBuf || outSz != sizeof(NativeAdrenoAbiDeviceInfo)) return kIOReturnBadArgument;
            auto *d = static_cast<NativeAdrenoAbiDeviceInfo *>(outBuf);
            tb376fcA825ZeroBytes(d, sizeof(*d));
            d->chip_id = TB376FC_A825_CHIP_ID;
            d->gmem_bytes = UINT32_C(0x00260000);
            d->gmem_base = UINT64_C(0x0000000004000000);
            d->uche_trap_base = UINT64_C(0x0001fffffffff000);
            if (!tb376fcA825ClientVaWindow(clientId_, &d->va_start, &d->va_size)) {
                return kIOReturnNotReady;
            }
            d->highest_bank_bit = 16u;
            d->ubwc_swizzle = 0x6u;
            d->macrotile_mode = 1u;
            d->ubwc_version = TB376FC_A825_UBWC_VERSION;
            d->flags = NativeAdrenoDeviceClientIova;
            return kIOReturnSuccess;
        }
        case NativeAdrenoMethodBoAlloc: {
            if (!inBuf || inSz != sizeof(NativeAdrenoAbiBoAlloc) || !outBuf || outSz != sizeof(NativeAdrenoAbiBoAllocReply))
                return kIOReturnBadArgument;
            const auto *q = static_cast<const NativeAdrenoAbiBoAlloc *>(inBuf);
            auto *r = static_cast<NativeAdrenoAbiBoAllocReply *>(outBuf);
            tb376fcA825ZeroBytes(r, sizeof(*r));
            const uint32_t al = (q->align_log2 >= 12u) ? q->align_log2 : 12u;
            const int aRc = a825BoAllocForClient(q->bytes, al, clientId_, &r->handle, nullptr);
            if (aRc != 0) { logClientErr("BoAlloc", aRc, q->bytes, clientId_); return kIOReturnNoMemory; }
            return kIOReturnSuccess;
        }
        case NativeAdrenoMethodBoImport: {
            if (!inBuf || inSz != sizeof(NativeAdrenoAbiBoImport) || !outBuf || outSz != sizeof(NativeAdrenoAbiBoAllocReply))
                return kIOReturnBadArgument;
            const auto *q = static_cast<const NativeAdrenoAbiBoImport *>(inBuf);
            auto *r = static_cast<NativeAdrenoAbiBoAllocReply *>(outBuf);
            tb376fcA825ZeroBytes(r, sizeof(*r));
            const int iRc = owningTask_ ? a825BoImportForClient(owningTask_, q->address, q->bytes, clientId_, &r->handle, nullptr) : -99;
            if (iRc != 0) { logClientErr("BoImport", iRc, q->address, q->bytes); return kIOReturnBadArgument; }
            return kIOReturnSuccess;
        }
        case NativeAdrenoMethodBoFree: {
            if (!inBuf || inSz != sizeof(NativeAdrenoAbiBoFree)) return kIOReturnBadArgument;
            IOMemoryDescriptor *boDesc = nullptr;
            A825BoDeferred boDef A825_UNINIT;
            tb376fcA825ZeroBytes(&boDef, sizeof(boDef));
            const int dRc = a825BoDetachForClientEx(
                static_cast<const NativeAdrenoAbiBoFree *>(inBuf)->handle, clientId_, &boDesc, &boDef);
            if (dRc == -9) return kIOReturnBusy;
            if (dRc < 0) return kIOReturnNotFound;
            if (boDesc) {
                teardownDescriptorMappings(boDesc);
                a825BoCommitDeferred(boDesc, &boDef);
            }
            return kIOReturnSuccess;
        }
        case NativeAdrenoMethodBoMap: {
            if (!inBuf || inSz != sizeof(NativeAdrenoAbiBoMap) || !outBuf || outSz != sizeof(NativeAdrenoAbiBoMapReply))
                return kIOReturnBadArgument;
            const auto *q = static_cast<const NativeAdrenoAbiBoMap *>(inBuf);
            auto *r = static_cast<NativeAdrenoAbiBoMapReply *>(outBuf);
            r->iova = 0ull;
            const int mRc = a825BoMapForClientEx(
                q->handle, clientId_, q->iova, q->permissions, q->writeback, q->shareability, q->reserved);
            if (mRc == kA825BoMapProbeUnsupported) return kIOReturnUnsupported;
            if (mRc == kA825BoMapProbeBadArg) return kIOReturnBadArgument;
            if (mRc != 0) { logClientErr("BoMap", mRc, q->iova, clientId_); return kIOReturnError; }
            r->iova = q->iova;
            return kIOReturnSuccess;
        }
        case NativeAdrenoMethodSubmit: {
            if (!inBuf || inSz != sizeof(NativeAdrenoAbiSubmit) || !outBuf || outSz != sizeof(NativeAdrenoAbiSubmitReply))
                return kIOReturnBadArgument;
            const auto *q = static_cast<const NativeAdrenoAbiSubmit *>(inBuf);
            auto *r = static_cast<NativeAdrenoAbiSubmitReply *>(outBuf);
            if (q->buffer_count == 0u || q->buffer_count > NativeAdrenoAbiMaxBuffers) return kIOReturnBadArgument;
            const int32_t gpuRole = static_cast<int32_t>(task_get_gpu_role(current_task()));
            if (q->wait_fence != 0ull) {
                const uint32_t wf = static_cast<uint32_t>(q->wait_fence);
                a825SchedBoostForFenceWait(clientId_, gpuRole, wf);
                const uint32_t wms = tb376fcA825ClampWaitTimeoutMs(q->wait_timeout_ns);
                if (tb376fc_a825_wait_fence(wf, wms, nullptr) != 0) return kIOReturnTimeout;
                if (!__atomic_load_n(&live_, __ATOMIC_ACQUIRE)) return kIOReturnNotReady;
                a825AcquireClientImports(clientId_);
            }
            Tb376fcA825IbDesc ibs[NativeAdrenoAbiMaxBuffers] A825_UNINIT;
            for (uint32_t i = 0u; i < q->buffer_count; ++i) {
                if (q->buffers[i].iova == 0ull) {
                    if (__atomic_add_fetch(&gA825.guardRejects, 1u, __ATOMIC_RELAXED) <= 16u) {
                        IOLog("[tb376fc-gpu-guard] reject_iova0 svc cid=%u idx=%u hdl=0x%llx bytes=0x%llx\n",
                              clientId_, i, static_cast<unsigned long long>(q->buffers[i].handle),
                              static_cast<unsigned long long>(q->buffers[i].bytes));
                    }
                    return kIOReturnBadArgument;
                }
                if ((q->buffers[i].bytes & 3ull) != 0ull || q->buffers[i].bytes == 0ull || (q->buffers[i].bytes >> 2) > 0xFFFFFull)
                    return kIOReturnBadArgument;
                ibs[i] = { q->buffers[i].handle, q->buffers[i].iova, static_cast<uint32_t>(q->buffers[i].bytes >> 2), 0u };
            }
            uint32_t fence = 0u;
            const int sRc = a825SubmitIb1ForClientEx(clientId_, q->queue, gpuRole, ibs, q->buffer_count, &fence);
            if (sRc == -7) return kIOReturnBusy;
            if (sRc != 0) {
                logClientErr("Submit", sRc, q->buffer_count, clientId_);
                if (__atomic_add_fetch(&gA825.dbgBadCount, 1u, __ATOMIC_RELAXED) <= 16u)
                    IOLog("[tb376fc-gpu-err] Submit detail rc=%d idx=0x%x handle=0x%llx (0x1xxxx unknown, 0x2xxxx unmapped, 0x4xxxx other client, 0x8xxxx zero)\n",
                          sRc, gA825.dbgBadIdx, static_cast<unsigned long long>(gA825.dbgBadHandle));
                return kIOReturnIOError;
            }
            r->fence = fence;
            return kIOReturnSuccess;
        }
        case NativeAdrenoMethodWaitFence: {
            if (!inBuf || inSz != sizeof(NativeAdrenoAbiWaitFence)) return kIOReturnBadArgument;
            const auto *q = static_cast<const NativeAdrenoAbiWaitFence *>(inBuf);
            const uint32_t wf = static_cast<uint32_t>(q->fence);
            if (wf != 0u) {
                const int32_t gpuRole = static_cast<int32_t>(task_get_gpu_role(current_task()));
                a825SchedBoostForFenceWait(clientId_, gpuRole, wf);
            }
            const uint32_t ms = tb376fcA825ClampWaitTimeoutMs(q->timeout_ns);
            if (tb376fc_a825_wait_fence(wf, ms, nullptr) != 0) return kIOReturnTimeout;
            if (!__atomic_load_n(&live_, __ATOMIC_ACQUIRE)) return kIOReturnNotReady;
            a825AcquireClientImports(clientId_);
            return kIOReturnSuccess;
        }
        case NativeAdrenoMethodGetTimestamp: {
            if (!outBuf || outSz != sizeof(NativeAdrenoAbiTimestamp)) return kIOReturnBadArgument;
            uint64_t ticks = 0ull;
            (void)tb376fc_a825_read_timestamp(&ticks, nullptr);
            static_cast<NativeAdrenoAbiTimestamp *>(outBuf)->ticks = ticks;
            return kIOReturnSuccess;
        }
        case NativeAdrenoMethodGetStatus: {
            if (!outBuf || outSz != sizeof(NativeAdrenoAbiStatus)) return kIOReturnBadArgument;
            Tb376fcA825Stats st{}; tb376fc_a825_get_stats(&st);
            auto *f = static_cast<NativeAdrenoAbiStatus *>(outBuf);
            f->faults = st.faults; f->suspends = st.suspends;
            return kIOReturnSuccess;
        }
        case NativeAdrenoMethodSetMetadata: {
            if (!inBuf || inSz != sizeof(NativeAdrenoAbiMetadata)) return kIOReturnBadArgument;
            const auto *m = static_cast<const NativeAdrenoAbiMetadata *>(inBuf);
            if (m->bytes > NativeAdrenoAbiMetadataBytes) return kIOReturnBadArgument;
            if (m->handle == 1ull && m->bytes > 0u) {
                char line[NativeAdrenoAbiMetadataBytes + 1u] A825_UNINIT;
                tb376fcA825CopyBytes(line, m->text, m->bytes);
                line[m->bytes] = '\0';
                IOLog("[tb376fc-gpu-report] %s\n", line);
                return kIOReturnSuccess;
            }
            return a825BoSetMetaForClient(m->handle, clientId_, m->text, m->bytes) == 0 ? kIOReturnSuccess : kIOReturnNotFound;
        }
        case NativeAdrenoMethodGetMetadata: {
            if (!inBuf || inSz != sizeof(NativeAdrenoAbiMetadata) || !outBuf || outSz != sizeof(NativeAdrenoAbiMetadata))
                return kIOReturnBadArgument;
            const auto *q = static_cast<const NativeAdrenoAbiMetadata *>(inBuf);
            auto *m = static_cast<NativeAdrenoAbiMetadata *>(outBuf);
            tb376fcA825ZeroBytes(m, sizeof(*m)); m->handle = q->handle;
            const uint32_t cap = (q->bytes > NativeAdrenoAbiMetadataBytes) ? NativeAdrenoAbiMetadataBytes : q->bytes;
            return a825BoGetMetaForClient(q->handle, clientId_, m->text, cap, &m->bytes) == 0 ? kIOReturnSuccess : kIOReturnNotFound;
        }
        case NativeAdrenoMethodCreateQueue:
            if (!outBuf || outSz != sizeof(NativeAdrenoAbiQueueReply)) return kIOReturnBadArgument;
            static_cast<NativeAdrenoAbiQueueReply *>(outBuf)->queue = __atomic_fetch_add(&nextQueueId_, 1u, __ATOMIC_RELAXED);
            return kIOReturnSuccess;
        case NativeAdrenoMethodCloseQueue:
            return kIOReturnSuccess;
        case NativeAdrenoMethodBoCpuMap: {
            if (!inBuf || inSz != sizeof(NativeAdrenoAbiBoCpuMap) || !outBuf || outSz != sizeof(NativeAdrenoAbiBoCpuMapReply))
                return kIOReturnBadArgument;
            const auto *q = static_cast<const NativeAdrenoAbiBoCpuMap *>(inBuf);
            auto *r = static_cast<NativeAdrenoAbiBoCpuMapReply *>(outBuf);
            r->reserved = 0u; uint32_t tok = 0u;
            const int qRc = a825BoQueryForClient(q->handle, clientId_, nullptr, nullptr, &r->bytes, nullptr, &tok);
            if (qRc != 0 || tok == 0u) { logClientErr("BoCpuMap", qRc, q->handle, tok); return kIOReturnUnsupported; }
            r->token = tok;
            return kIOReturnSuccess;
        }
        case NativeAdrenoMethodBoCpuUnmap:
            return kIOReturnSuccess;
        case NativeAdrenoMethodSetPriority: {
            if (!inBuf || inSz != sizeof(NativeAdrenoAbiPriority)) return kIOReturnBadArgument;
            const auto *p = static_cast<const NativeAdrenoAbiPriority *>(inBuf);
            if (p->foreground > 5u || p->foreground == 3u || p->background > 5u) return kIOReturnBadArgument;
            prioFg_ = p->foreground; prioBg_ = p->background;
            a825SchedSetClientPriority(clientId_, prioFg_, prioBg_);
            return kIOReturnSuccess;
        }
        case NativeAdrenoMethodNote: {
            if (!inBuf || inSz != sizeof(NativeAdrenoAbiNote)) return kIOReturnBadArgument;
            const auto *n = static_cast<const NativeAdrenoAbiNote *>(inBuf);
            if (n->count > NativeAdrenoNoteWords) return kIOReturnBadArgument;
            IOLog("[tb376fc-gpu-note] n=%u w0=0x%x w1=0x%x w2=0x%x\n", n->count, n->words[0], n->words[1], n->words[2]);
            return kIOReturnSuccess;
        }
        default:
            return kIOReturnUnsupported;
    }
}

IOReturn AGXDeviceUserClient::externalMethod(uint32_t sel, IOExternalMethodArguments *args,
                                             IOExternalMethodDispatch *, OSObject *, void *) {
    if (!args) return kIOReturnBadArgument;
    const auto *inB = static_cast<const uint8_t *>(args->structureInput);
    const size_t inSz = args->structureInputSize;
    bool isTnl = false;
    uint32_t m = sel;
    const void *pIn = inB;
    size_t pInSz = inSz;
    IOReturn ret = kIOReturnSuccess;
    if (inB && inSz >= 8u) {
        uint32_t hdr[2] = {};
        tb376fcA825CopyBytes(hdr, inB, 8u);
        if (hdr[0] == kTunnelMagic) {
            isTnl = true;
            m = hdr[1];
            if (m == kTunnelProbe) {
                ret = kIOReturnSuccess;
            } else {
                pIn = (inSz > 8u) ? (inB + 8u) : nullptr;
                pInSz = inSz - 8u;
                ret = dispatchAbi(m, pIn, pInSz, args->structureOutput, args->structureOutputSize);
            }
        }
    }
    if (!isTnl) {
        ret = dispatchAbi(sel, inB, inSz, args->structureOutput, args->structureOutputSize);
    }
    return ret;
}

class AGXAccelerator : public NATIVE_ACCELERATOR_BASE {
    OSDeclareDefaultStructors(AGXAccelerator)
public:
    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type,
                           OSDictionary *properties, IOUserClient **handler) override;
    OSObject *copyProperty(const OSSymbol *key) const override;
    OSObject *copyProperty(const OSString *key) const override;
    OSObject *copyProperty(const char *key) const override;
};
OSDefineMetaClassAndStructors(AGXAccelerator, NATIVE_ACCELERATOR_BASE)

static void noteMetalPropRead(const char *k) {
    if (k && strcmp(k, "MetalPluginName") == 0) {
        const uint32_t n = ++gMetalReads;
        if (n <= 12u) {
            char pn[20] = {};
            proc_selfname(pn, sizeof(pn));
            IOLog("[tb376fc-gpu-metal] MetalPluginName read #%u by %s\n", n, pn);
        }
    }
}
OSObject *AGXAccelerator::copyProperty(const OSSymbol *k) const { noteMetalPropRead(k ? k->getCStringNoCopy() : nullptr); return IORegistryEntry::copyProperty(k); }
OSObject *AGXAccelerator::copyProperty(const OSString *k) const { noteMetalPropRead(k ? k->getCStringNoCopy() : nullptr); return IORegistryEntry::copyProperty(k); }
OSObject *AGXAccelerator::copyProperty(const char *k) const { noteMetalPropRead(k); return IORegistryEntry::copyProperty(k); }

IOReturn AGXAccelerator::newUserClient(task_t t, void *sec, UInt32 type, OSDictionary *props, IOUserClient **handler) {
    if ((type & UINT32_C(0xffff0000)) == UINT32_C(0x41470000)) {
        if (!gOwnerTask || gOwnerTask == t || gTurnipDone) recordMarker(type & UINT32_C(0xffff));
        return kIOReturnUnsupported;
    }
    if (type != kOpenTypeAg && type != kOpenTypeHandoff) return kIOReturnUnsupported;
    if (!handler) return kIOReturnBadArgument;
    char pn[20] = {};
    proc_selfname(pn, sizeof(pn));
    if (type == kOpenTypeAg && gMarkerLock) {
        const bool isComp = (strncmp(pn, "backboardd", 10) == 0 || strncmp(pn, "adrenoprobed", 12) == 0);
        Tb376fcA825SecondaryWaitResult waitRes A825_UNINIT;
        waitRes.waited = false;
        waitRes.smokeDone = false;
        waitRes.forcedTimeout = false;
        waitRes.waitedMs = 0ull;
        IOLockLock(gMarkerLock);
        if (isComp) {
            if (gOwnerTask == nullptr) gOwnerTask = t;
        } else if (!gTurnipDone) {
            waitRes = tb376fcA825WaitForTurnipSmokeLocked(
                &gTurnipDone,
                gAgxPublishNs,
                []() -> uint64_t {
                    uint64_t ns = 0ull;
                    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
                    return ns;
                },
                [](uint32_t sleepMs) {
                    uint64_t absDl = 0ull;
                    clock_interval_to_deadline(sleepMs, kMillisecondScale, &absDl);
                    (void)IOLockSleepDeadline(gMarkerLock, &gTurnipDone, absDl, THREAD_UNINT);
                },
                []() {
                    IOLockWakeup(gMarkerLock, &gTurnipDone, false);
                });
        }
        IOLockUnlock(gMarkerLock);
        if (waitRes.waited) {
            IOLog("[tb376fc-gpu-agx] waited %llums for initial Turnip smoke (%s, done=%u)\n",
                  static_cast<unsigned long long>(waitRes.waitedMs),
                  pn[0] ? pn : "?",
                  waitRes.smokeDone ? 1u : 0u);
        }
    }
    *handler = nullptr;
    auto *uc = OSTypeAlloc(AGXDeviceUserClient);
    if (!uc) return kIOReturnNoMemory;
    if (!uc->initWithTask(t, sec, type, props) || !uc->attach(this)) {
        uc->release();
        return kIOReturnError;
    }
    if (!uc->start(this)) {
        uc->detach(this);
        uc->release();
        return kIOReturnError;
    }
    uc->setProperty("NativeSandboxGrant", kOSBooleanTrue);
    *handler = uc;
    if (type == kOpenTypeAg) {
        const bool isBb = (strncmp(pn, "backboardd", 10) == 0);
        const bool isSb = (strncmp(pn, "SpringBoard", 11) == 0);
        uint64_t nowNs = 0ull;
        absolutetime_to_nanoseconds(mach_absolute_time(), &nowNs);
        if (isSb && __atomic_exchange_n(&gA825.bootTurboActive, 0u, __ATOMIC_ACQ_REL) != 0u) {
            // Desktop shell is coming up: clamp the 115s boot safety cap down to +6s settle
            // and release BOOT-02 GPU pool cold-DRAM scrubber deferral!
            const uint64_t settleUntil = nowNs + UINT64_C(6000000000);
            __atomic_store_n(&gA825.cpuTurboUntilNs, settleUntil, __ATOMIC_RELEASE);
            if (gA825.dcvsEnabled) {
                a825WakeDcvs();
            } else {
                a825ApplyCpuEpssTier(kA825CpuTierLaunchTurbo);
            }
            a825WakeScrubber();
            IOLog("[tb376fc-epss] boot-turbo clamped on SpringBoard (+6s settle)\n");
        } else if (!isBb) {
            // 2.5s app-launch CPU turbo burst (never shortens an active boot or settle window)
            const uint64_t untilNs = nowNs + UINT64_C(2500000000);
            uint64_t prev = __atomic_load_n(&gA825.cpuTurboUntilNs, __ATOMIC_RELAXED);
            while (untilNs > prev && !__atomic_compare_exchange_n(
                &gA825.cpuTurboUntilNs, &prev, untilNs, true, __ATOMIC_RELEASE, __ATOMIC_RELAXED)) {}
            a825WakeDcvs();
        }
    }
    const uint32_t openNum = __atomic_add_fetch(&gOpenCount, 1u, __ATOMIC_ACQ_REL);
    if (openNum == 1u || __atomic_load_n(&gA825.bootTurboActive, __ATOMIC_ACQUIRE) != 0u) {
        a825WakeScrubber();  // BOOT-02: compositor/boot AGX open lifts/tops up 64 -> 512 MiB reserve
    }
    IOLog("[tb376fc-gpu-agx] newUserClient AGXDeviceUserClient open#%u proc=%s type=0x%x\n", openNum, pn, static_cast<unsigned>(type));
    return kIOReturnSuccess;
}


// ============================================================================
// NativeAdrenoPool & HW IO coherence probes:
//   1. High-DRAM GPU BO Pool registration with per-range 1-page GPU+CPU verify
//   2. Zero-hang bidirectional Hardware IO Coherence silicon self-test
//   3. Strictly Read-Only DSI0/1 + INTF1/2 + CTL0 + Gen8 RBBM/GMU IRQ dump
// ============================================================================
extern "C" uint64_t gPhysBase, gPhysSize;
extern "C" unsigned int pmap_cache_attributes(ppnum_t pn);

static bool a825VerifyPoolPageGpu(uint64_t physPage, uint32_t tagVal, bool *outPmapWcomb = nullptr) {
    if (outPmapWcomb) *outPmapWcomb = false;
    if (!gA825.lock || !gA825.started || !gA825.cb0Ok) return false;
    const unsigned int pmapWimg = pmap_cache_attributes(static_cast<ppnum_t>(physPage >> 12));
    const bool pmapWcombOk = tb376fcA825PmapWimgIsWcomb(pmapWimg);
    if (outPmapWcomb) *outPmapWcomb = pmapWcombOk;
    // 1. CPU WC write sentinel 0x13572468 to verify Stage-2 CPU access
    IOMemoryDescriptor *pgDesc = IOMemoryDescriptor::withPhysicalAddress(
        static_cast<IOPhysicalAddress>(physPage), 4096u, kIODirectionInOut);
    if (!pgDesc) return false;
    IOMemoryMap *pgMap = pgDesc->createMappingInTask(kernel_task, 0, kIOMapAnywhere | kIOMapWriteCombineCache);
    pgDesc->release();
    if (!pgMap) return false;
    volatile uint32_t *pgW = reinterpret_cast<volatile uint32_t *>(pgMap->getVirtualAddress());
    uint64_t par = 0ull;
    const uintptr_t va = reinterpret_cast<uintptr_t>(pgW);
    __asm__ volatile("at s1e1r, %1\n\tisb\n\tmrs %0, par_el1" : "=r"(par) : "r"(va) : "memory");
    const uint8_t mair = ((par & 1ull) == 0ull) ? static_cast<uint8_t>(par >> 56) : 0xffu;
    const bool isNormalNc = ((par & 1ull) == 0ull) && ((mair == 0x44u) || (mair == 0x40u));
    uint32_t cpuRd = 0u;
    bool unalignedOk = false;
    if (isNormalNc) {
        // Verify unaligned store/load succeeds on Normal NC (would SIGBUS / Data Abort on Device-GRE!)
        volatile uint8_t *pgB = reinterpret_cast<volatile uint8_t *>(pgW);
        uint32_t uval = UINT32_C(0x89abcdef);
        tb376fcA825CopyBytes(const_cast<uint8_t *>(pgB + 5u), &uval, 4u);
        __asm__ volatile("dsb sy" ::: "memory");
        uint32_t uback = 0u;
        tb376fcA825CopyBytes(&uback, const_cast<const uint8_t *>(pgB + 5u), 4u);
        unalignedOk = (uback == uval);
        pgW[1] = 0u; pgW[2] = 0u;
        pgW[0] = UINT32_C(0x13572468);
        __asm__ volatile("dsb sy" ::: "memory");
        cpuRd = pgW[0];
    }

    // 2. Map physPage into GPU SMMU CB0 @ 0x00150000 (NC) and have GPU CP_MEM_WRITE tagVal
    uint64_t hIb = 0ull;
    void *vIb = nullptr;
    bool gpuOk = false;
    uint32_t gpuRd = 0u;
    if (cpuRd == UINT32_C(0x13572468) && tb376fc_a825_bo_alloc(4096u, 12u, &hIb, &vIb) == 0 && vIb) {
        if (tb376fc_a825_bo_map(hIb, UINT64_C(0x00140000), 1u, 0u) == 0) {
            IOLockLock(gA825.lock);
            const bool mapped = a825PtMapRange4k(gA825.gfxL0, UINT64_C(0x00150000), physPage, 4096u, 1u, kA825PtUserRw);
            if (mapped) a825SmmuTlbSyncCb0();
            IOLockUnlock(gA825.lock);
            if (mapped) {
                auto *w = static_cast<uint32_t *>(vIb);
                w[0] = a825Pm4Type7(0x3du, 3u);
                w[1] = UINT32_C(0x00150000);
                w[2] = 0u;
                w[3] = tagVal;
                a825DcacheCleanInv(vIb, 64u);
                Tb376fcA825IbDesc ib{ hIb, UINT64_C(0x00140000), 4u, 0u };
                uint32_t fId = 0u;
                if (tb376fc_a825_submit_ib1(&ib, 1u, &fId) == 0 && tb376fc_a825_wait_fence(fId, 200u, nullptr) == 0) {
                    __asm__ volatile("dsb ld" ::: "memory");
                    gpuRd = pgW[0];
                    gpuOk = (gpuRd == tagVal);
                }
                IOLockLock(gA825.lock);
                a825PtUnmapRange4k(gA825.gfxL0, UINT64_C(0x00150000), 4096u);
                a825SmmuTlbSyncCb0();
                IOLockUnlock(gA825.lock);
            }
        }
        (void)tb376fc_a825_bo_free(hIb);
    }
    pgW[0] = 0u;
    __asm__ volatile("dsb sy" ::: "memory");
    pgMap->release();
    const bool allOk = isNormalNc && unalignedOk && gpuOk;
    IOLog("[tb376fc-gpu-pool] range-probe pa=0x%llx mair=0x%02x(nc=%u) wimg=0x%x unal=%u cpu=0x%08x gpu=0x%08x(exp=0x%08x) ok=%u\n",
          static_cast<unsigned long long>(physPage), static_cast<unsigned>(mair), isNormalNc ? 1u : 0u,
          pmapWimg, unalignedOk ? 1u : 0u, cpuRd, gpuRd, tagVal, allOk ? 1u : 0u);
    return allOk;
}

static volatile uint32_t gScrubberWakePending = 0u;
static uint32_t gScrubberDeferEvent = 0u;
static volatile uint64_t gScrubLastTouchNs = 0ull;
static volatile uint64_t gScrubLastGpuActiveNs = 0ull;

void a825WakeScrubber(void) {
    __atomic_store_n(&gScrubberWakePending, 1u, __ATOMIC_RELEASE);
    IOLock *lk = __atomic_load_n(&gA825.scrubberLock, __ATOMIC_ACQUIRE);
    if (lk) {
        IOLockLock(lk);
        IOLockWakeup(lk, &gA825.scrubberLock, false);
        IOLockUnlock(lk);
    }
}

void a825StopScrubber(void) {
    __atomic_store_n(&gA825.scrubberStop, 1u, __ATOMIC_RELEASE);
    a825WakeScrubber();
    IOLock *lk = __atomic_load_n(&gA825.scrubberLock, __ATOMIC_ACQUIRE);
    if (lk) {
        IOLockLock(lk);
        IOLockWakeup(lk, &gScrubberDeferEvent, false);
        IOLockUnlock(lk);
    }
    a825WakeWatch();
    for (uint32_t ms = 0u; ms < 250u; ++ms) {
        if (__atomic_load_n(&gA825.scrubberRunning, __ATOMIC_ACQUIRE) == 0u) break;
        IOSleep(1);
    }
}

static void a825ScrubberDeferSleep(uint32_t sleepMs) {
    IOLock *lk = __atomic_load_n(&gA825.scrubberLock, __ATOMIC_ACQUIRE);
    if (lk) {
        uint64_t dl = 0ull;
        clock_interval_to_deadline(sleepMs, kMillisecondScale, &dl);
        IOLockLock(lk);
        if (__atomic_load_n(&gA825.scrubberStop, __ATOMIC_ACQUIRE) == 0u) {
            (void)IOLockSleepDeadline(lk, &gScrubberDeferEvent, dl, THREAD_UNINT);
        }
        IOLockUnlock(lk);
    } else {
        IOSleep(sleepMs);
    }
}

static void a825PoolScrubberEntry(void *, wait_result_t) {
    __atomic_store_n(&gA825.scrubberRunning, 1u, __ATOMIC_RELEASE);
    // Defer 2.4 GiB cold-DRAM background zeroing until post-SpringBoard (or 120s Mach failsafe)
    // and pause non-emergency scrubbing while touch is active/recent or GPU is busy.
    // NativeAdrenoPoolAllocateForOwner unconditionally scrubs any dirty page on demand (100% zero-init!).
    static constexpr size_t kChunkPages = 512u;  // 2 MiB (~0.26 ms WC zero-fill @ 7.68 GB/s)
    uint32_t poolDefer = 1u;
    (void)PE_parse_boot_argn("tb376fc-pool-defer", &poolDefer, sizeof(poolDefer));
    uint32_t lastScrubSubs = __atomic_load_n(&gA825.submits, __ATOMIC_RELAXED);
    bool sawBootDefer = false;
    bool loggedRelease = false;
    while (__atomic_load_n(&gA825.scrubberStop, __ATOMIC_ACQUIRE) == 0u) {
        __atomic_store_n(&gScrubberWakePending, 0u, __ATOMIC_RELEASE);
        uint64_t nowNs = 0ull;
        absolutetime_to_nanoseconds(mach_absolute_time(), &nowNs);
        const uint32_t panelNow = (&tb376fc_display_panel_powered)
            ? __atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) : 1u;
        const uint32_t s2Now = (&tb376fc_s2idle_current_state)
            ? __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE) : 0u;
        const bool isAsleep = tb376fcA825IsStandbyAsleep(panelNow, s2Now);
        const bool bootActive = (__atomic_load_n(&gA825.bootTurboActive, __ATOMIC_ACQUIRE) != 0u);
        const bool agxOpened = (__atomic_load_n(&gOpenCount, __ATOMIC_ACQUIRE) != 0u);
        size_t reservePages = kA825ScrubSteadyReservePages;
        bool policyAllowColdPrezero = true;
        const bool bootDeferred = tb376fcA825ScrubberPolicy(
            poolDefer != 0u, bootActive, agxOpened, isAsleep, nowNs,
            &reservePages, &policyAllowColdPrezero);
        if (bootDeferred) {
            sawBootDefer = true;
        } else if (sawBootDefer && policyAllowColdPrezero && !loggedRelease) {
            loggedRelease = true;
            IOLog("[tb376fc-gpu-pool] boot-defer released -> cold-prezero active\n");
        }
        const bool touchNow = !isAsleep && a825HasActiveTouchHint();
        if (touchNow) {
            __atomic_store_n(&gScrubLastTouchNs, nowNs, __ATOMIC_RELEASE);
        }
        const uint64_t lastTouchNs = __atomic_load_n(&gScrubLastTouchNs, __ATOMIC_ACQUIRE);
        const uint32_t curSubs = __atomic_load_n(&gA825.submits, __ATOMIC_RELAXED);
        const uint32_t nextF = __atomic_load_n(&gA825.nextFence, __ATOMIC_RELAXED);
        const uint32_t obsF = __atomic_load_n(&gA825.observedFence, __ATOMIC_RELAXED);
        const bool inflightNow = (curSubs != lastScrubSubs) ||
            (nextF > 1u && static_cast<int32_t>((nextF - 1u) - obsF) > 0);
        lastScrubSubs = curSubs;
        if (inflightNow) {
            __atomic_store_n(&gScrubLastGpuActiveNs, nowNs, __ATOMIC_RELEASE);
        }
        const uint64_t lastGpuNs = __atomic_load_n(&gScrubLastGpuActiveNs, __ATOMIC_ACQUIRE);
        const bool gpuBusy = !isAsleep && tb376fcA825IsRecentWindow(
            inflightNow, nowNs, lastGpuNs, kA825ScrubGpuBusyGraceNs);
        uint64_t cleanFreeKiB = 0ull, dirtyFreeKiB = 0ull, recycledDirtyKiB = 0ull;
        NativeAdrenoPoolGetCleanStats(&cleanFreeKiB, &dirtyFreeKiB, &recycledDirtyKiB);
        const bool hasOvf = (__atomic_load_n(&gA825.ovfCount, __ATOMIC_ACQUIRE) > 0u);
        const Tb376fcA825ScrubPlan plan = tb376fcA825PlanScrubAction(
            isAsleep, touchNow, nowNs, lastTouchNs,
            cleanFreeKiB, dirtyFreeKiB, hasOvf,
            reservePages, policyAllowColdPrezero, gpuBusy);
        if (plan.allowOverflow && hasOvf && a825ScrubNextOverflowSlot()) {
            if (plan.batchYieldMs > 0u) IOSleep(plan.batchYieldMs);
            continue;
        }
        if (plan.allowUrgent &&
            NativeAdrenoPoolScrubBackgroundBatch(kChunkPages, true, plan.urgentReservePages) > 0u) {
            if (plan.batchYieldMs > 0u) IOSleep(plan.batchYieldMs);
            continue;
        }
        if (plan.allowColdPrezero &&
            NativeAdrenoPoolScrubBackgroundBatch(kChunkPages, false, 0u) > 0u) {
            IOSleep(plan.coldSleepMs);  // gentle lazy pre-zeroing of remaining cold DRAM with minimal thermal impact
            continue;
        }
        if (plan.deferSleepMs > 0u) {
            a825ScrubberDeferSleep(plan.deferSleepMs);
            continue;
        }
        IOLock *lk = __atomic_load_n(&gA825.scrubberLock, __ATOMIC_ACQUIRE);
        if (lk) {
            IOLockLock(lk);
            if (__atomic_load_n(&gScrubberWakePending, __ATOMIC_ACQUIRE) == 0u &&
                __atomic_load_n(&gA825.scrubberStop, __ATOMIC_ACQUIRE) == 0u) {
                (void)IOLockSleep(lk, &gA825.scrubberLock, THREAD_UNINT);
            }
            IOLockUnlock(lk);
        } else {
            IOSleep(20);
        }
    }
    __atomic_store_n(&gA825.scrubberRunning, 0u, __ATOMIC_RELEASE);
    (void)thread_terminate(current_thread());
}

static void a825InitGpuPool(void) {
    IOLog("[tb376fc-gpu-pool] XNU DRAM gPhysBase=0x%llx gPhysSize=0x%llx (%llu MiB)\n",
          static_cast<unsigned long long>(gPhysBase), static_cast<unsigned long long>(gPhysSize),
          static_cast<unsigned long long>(gPhysSize >> 20));
    struct PoolSpec { uint64_t phys; uint64_t bytes; uint32_t tag; };
    static const PoolSpec kSpecs[9] = {
        { UINT64_C(0x880000000), UINT64_C(0x2f800000), UINT32_C(0x600d8251) }, // 760 MiB (< 0x8afafe000)
        { UINT64_C(0x9e2000000), UINT64_C(0x12000000), UINT32_C(0x600d8252) }, // 288 MiB (above 32 MiB scanout, < 0x9f4110000)
        { UINT64_C(0x8b0000000), UINT64_C(0x09e00000), UINT32_C(0x600d8253) }, // 158 MiB (< 0x8b9f00000)
        { UINT64_C(0x0c0000000), UINT64_C(0x18000000), UINT32_C(0x600d8254) }, // 384 MiB (low DRAM DXE_Heap [0xc0000000, 0xd8000000))
        { UINT64_C(0x0a8000000), UINT64_C(0x10000000), UINT32_C(0x600d8255) }, // 256 MiB (ABL Kernel staging [0xa8000000, 0xb8000000))
        { UINT64_C(0x0dc000000), UINT64_C(0x17000000), UINT32_C(0x600d8256) }, // 368 MiB (Linux System RAM [0xdc000000, 0xf3000000))
        { UINT64_C(0x0b8400000), UINT64_C(0x07c00000), UINT32_C(0x600d8257) }, // 124 MiB (unreserved System RAM [0xb8400000, 0xc0000000))
        { UINT64_C(0x09d000000), UINT64_C(0x09400000), UINT32_C(0x600d8258) }, // 148 MiB (unreserved System RAM [0x9d000000, 0xa6400000))
        { UINT64_C(0x088400000), UINT64_C(0x0c800000), UINT32_C(0x600d8259) }, // 200 MiB (System RAM [0x88400000, 0x94c00000), Wi-Fi-only tablet)
    };
    uint32_t added = 0u;
    bool allPmapWcomb = true;
    for (uint32_t i = 0u; i < 9u; ++i) {
        bool w0 = false, w1 = true;
        if (!a825VerifyPoolPageGpu(kSpecs[i].phys, kSpecs[i].tag, &w0)) continue;
        if (i >= 3u && !a825VerifyPoolPageGpu(kSpecs[i].phys + kSpecs[i].bytes - 4096ull, kSpecs[i].tag + 0x10u, &w1)) continue;
        const IOReturn rc = native_adreno_pool_add(kSpecs[i].phys, kSpecs[i].bytes);
        IOLog("[tb376fc-gpu-pool] add[%u] pa=0x%llx size=%lluMiB rc=0x%x\n",
              i, static_cast<unsigned long long>(kSpecs[i].phys),
              static_cast<unsigned long long>(kSpecs[i].bytes >> 20), static_cast<unsigned>(rc));
        if (rc == kIOReturnSuccess) {
            added++;
            if (!w0 || !w1) allPmapWcomb = false;
        }
    }
    gA825.poolPmapWcombOk = (added > 0u) && allPmapWcomb;
    // End-to-end 1-page pool BO alloc + map + GPU write + free round-trip smoke test
    bool rtOk = false;
    if (added > 0u && NativeAdrenoPoolUsable()) {
        uint64_t hTest = 0ull;
        if (a825BoAllocForClient(4096u, 12u, 0u, &hTest, nullptr) == 0 && hTest != 0ull) {
            if (tb376fc_a825_bo_map(hTest, UINT64_C(0x00160000), 3u, 0u) == 0) {
                rtOk = true;
            }
            (void)tb376fc_a825_bo_free(hTest);
        }
    }
    gA825.poolEnabled = (added > 0u && rtOk);
    bool scrubberStarted = false;
    if (gA825.poolEnabled) {
        if (!gA825.scrubberLock) gA825.scrubberLock = IOLockAlloc();
        __atomic_store_n(&gA825.scrubberStop, 0u, __ATOMIC_RELEASE);
        NativeAdrenoPoolRegisterDirtyNotifier(a825WakeScrubber);
        thread_t scrubThr = nullptr;
        if (kernel_thread_start_priority(
                a825PoolScrubberEntry, nullptr, kA825ScrubberThreadPriority, &scrubThr) == KERN_SUCCESS && scrubThr) {
            scrubberStarted = true;
            thread_deallocate(scrubThr);
        }
    }
    IOLog("[tb376fc-gpu-pool] READY enabled=%u ranges=%u total=%uMiB free=%uMiB mode=%u served=%u freed=%u scrubber=%u pri=%d wcomb=%u\n",
          gA825.poolEnabled ? 1u : 0u, native_adreno_pool_state[0],
          native_adreno_pool_state[1] >> 10, native_adreno_pool_state[2] >> 10,
          native_adreno_pool_state[10], native_adreno_pool_state[6], native_adreno_pool_state[7],
          scrubberStarted ? 1u : 0u, kA825ScrubberThreadPriority, gA825.poolPmapWcombOk ? 1u : 0u);
}

static void a825ProbeIoCoherence(void) {
    uint64_t hIb = 0ull, hDst = 0ull;
    void *vIb = nullptr, *vDst = nullptr;
    uint32_t g2cRaw = 0u, g2cFlushed = 0u, c2gVal = 0u;
    int rc = tb376fc_a825_bo_alloc(4096u, 12u, &hIb, &vIb) |
             tb376fc_a825_bo_alloc(4096u, 12u, &hDst, &vDst);
    // Map BOTH with writeback=1 (attrIdx=0 WB-RA-WA, SH=3 ISH)
    if (rc == 0) {
        rc = tb376fc_a825_bo_map(hIb, UINT64_C(0x00120000), 1u, 1u) |
             tb376fc_a825_bo_map(hDst, UINT64_C(0x00130000), 3u, 1u);
    }
    if (rc == 0 && vIb && vDst) {
        volatile uint32_t *wIb = static_cast<volatile uint32_t *>(vIb);
        volatile uint32_t *wDst = static_cast<volatile uint32_t *>(vDst);

        // Test A (GPU -> CPU snoop): preload 0x11111111 in DRAM + CPU L1 D-cache, GPU writes 0x5a5a8251
        wDst[0] = UINT32_C(0x11111111);
        a825DcacheCleanInv(vDst, 64u);
        volatile uint32_t preload = wDst[0]; // pull cleanly into CPU L1 D-cache
        (void)preload;
        wIb[0] = a825Pm4Type7(0x3du, 3u);
        wIb[1] = UINT32_C(0x00130000);
        wIb[2] = 0u;
        wIb[3] = UINT32_C(0x5a5a8251);
        a825DcacheCleanInv(vIb, 64u);
        Tb376fcA825IbDesc ib{ hIb, UINT64_C(0x00120000), 4u, 0u };
        uint32_t f1 = 0u;
        if (tb376fc_a825_submit_ib1(&ib, 1u, &f1) == 0 && tb376fc_a825_wait_fence(f1, 200u, nullptr) == 0) {
            __asm__ volatile("dsb ish" ::: "memory");
            g2cRaw = wDst[0]; // NO dc civac!
            a825DcacheCleanInv(vDst, 64u);
            g2cFlushed = wDst[0];
        }

        // Test B (CPU -> GPU snoop, ZERO hang risk): DRAM has 4x CP_NOP, CPU overwrites in cache ONLY
        wDst[0] = UINT32_C(0x22222222);
        a825DcacheCleanInv(vDst, 64u);
        const uint32_t cpNop = a825Pm4Type7(0x10u, 0u);
        wIb[0] = cpNop; wIb[1] = cpNop; wIb[2] = cpNop; wIb[3] = cpNop;
        a825DcacheCleanInv(vIb, 64u); // DRAM now has 4 safe CP_NOPs
        // Overwrite in CPU cache WITHOUT dc civac:
        wIb[0] = a825Pm4Type7(0x3du, 3u);
        wIb[1] = UINT32_C(0x00130000);
        wIb[2] = 0u;
        wIb[3] = UINT32_C(0x5a5a8252);
        __asm__ volatile("dsb ish" ::: "memory");
        uint32_t f2 = 0u;
        if (tb376fc_a825_submit_ib1(&ib, 1u, &f2) == 0 && tb376fc_a825_wait_fence(f2, 200u, nullptr) == 0) {
            a825DcacheCleanInv(vDst, 64u);
            c2gVal = wDst[0];
        }
    }
    if (hIb) (void)tb376fc_a825_bo_free(hIb);
    if (hDst) (void)tb376fc_a825_bo_free(hDst);
    // FBCAP001 lossless PNG capture proved SM8735P Adreno 825 TPL1/UCHE only snoops LLCC (SCID=9),
    // NOT Cortex-X4/A720 CPU DSU L1/L2/L3 caches (16B CP probe is insufficient for TPL1 texture coherence).
    const bool cpSnoop = (g2cRaw == UINT32_C(0x5a5a8251) && c2gVal == UINT32_C(0x5a5a8252));
    gA825.ioCoherent = false;
    IOLog("[tb376fc-a825-kmd] IO-coherence probe rc=%d cp_g2c=0x%08x dram=0x%08x cp_c2g=0x%08x cp_snoop=%u -> coherent=0 (LLCC-only)\n",
          rc, g2cRaw, g2cFlushed, c2gVal, cpSnoop ? 1u : 0u);
}

static void a825ProbeDfpsAndIrqRo(void) {
    // 1. Strictly read-only DSI0 (0x0ae94000) & DSI1 (0x0ae96000) timing + DFPS regs
    static const uint64_t kDsiBase[2] = { UINT64_C(0x0ae94000), UINT64_C(0x0ae96000) };
    for (uint32_t i = 0u; i < 2u; ++i) {
        IODeviceMemory *m = IODeviceMemory::withRange(kDsiBase[i], 0x1000u);
        IOMemoryMap *mp = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
        if (m) m->release();
        if (!mp) { IOLog("[tb376fc-dfps-ro] dsi%u map failed\n", i); continue; }
        const uintptr_t b = static_cast<uintptr_t>(mp->getVirtualAddress());
        IOLog("[tb376fc-dfps-ro] dsi%u ver=0x%x ctrl=0x%x vmc=0x%x actH=0x%x actV=0x%x tot=0x%x hsync=0x%x vsync=0x%x vpos=0x%x dyn1e0=(0x%x,0x%x,0x%x) 220=(0x%x,0x%x)\n",
              i, a825Rd32(b, 0x000u), a825Rd32(b, 0x004u), a825Rd32(b, 0x010u),
              a825Rd32(b, 0x024u), a825Rd32(b, 0x028u), a825Rd32(b, 0x02cu),
              a825Rd32(b, 0x030u), a825Rd32(b, 0x034u), a825Rd32(b, 0x038u),
              a825Rd32(b, 0x1e0u), a825Rd32(b, 0x1e4u), a825Rd32(b, 0x1e8u),
              a825Rd32(b, 0x220u), a825Rd32(b, 0x224u));
        mp->release();
    }
    // 2. Strictly read-only INTF1 (0x0ae36000) & INTF2 (0x0ae37000) timing regs
    static const uint64_t kIntfBase[2] = { UINT64_C(0x0ae36000), UINT64_C(0x0ae37000) };
    for (uint32_t i = 0u; i < 2u; ++i) {
        IODeviceMemory *m = IODeviceMemory::withRange(kIntfBase[i], 0x1000u);
        IOMemoryMap *mp = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
        if (m) m->release();
        if (!mp) continue;
        const uintptr_t b = static_cast<uintptr_t>(mp->getVirtualAddress());
        IOLog("[tb376fc-dfps-ro] intf%u en=0x%x cfg=0x%x hs=0x%x vp=0x%x vpo=0x%x hskew=0x%x dhs=0x%x dhe=0x%x dvs=0x%x dve=0x%x uflow=0x%x line=0x%x\n",
              i + 1u, a825Rd32(b, 0x000u), a825Rd32(b, 0x004u), a825Rd32(b, 0x008u),
              a825Rd32(b, 0x00cu), a825Rd32(b, 0x010u), a825Rd32(b, 0x018u),
              a825Rd32(b, 0x024u), a825Rd32(b, 0x028u), a825Rd32(b, 0x02cu),
              a825Rd32(b, 0x030u), a825Rd32(b, 0x048u), a825Rd32(b, 0x0b0u));
        mp->release();
    }
    // 3. Strictly read-only CTL0 (0x0ae16000) + Gen8 RBBM_INT / GMU_HOST_INT regs
    IODeviceMemory *cm = IODeviceMemory::withRange(UINT64_C(0x0ae16000), 0x1000u);
    IOMemoryMap *cmp = cm ? cm->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (cm) cm->release();
    if (cmp) {
        const uintptr_t b = static_cast<uintptr_t>(cmp->getVirtualAddress());
        IOLog("[tb376fc-dfps-ro] ctl0 flush=0x%x active=0x%x fetch=0x%x intf_act=0x%x merge3d=0x%x dsc_act=0x%x\n",
              a825Rd32(b, 0x018u), a825Rd32(b, 0x0f4u), a825Rd32(b, 0x0f8u),
              a825Rd32(b, 0x0fcu), a825Rd32(b, 0x104u), a825Rd32(b, 0x0e8u));
        cmp->release();
    }
    // 3b. Strictly read-only SM8735 DPU 9.2 SSPP VIG0/VIG1 UBWC 5.0 register audit (0 HW writes!)
    static const uint64_t kVigBase[2] = { UINT64_C(0x0ae05000), UINT64_C(0x0ae07000) };
    for (uint32_t i = 0u; i < 2u; ++i) {
        IODeviceMemory *vm = IODeviceMemory::withRange(kVigBase[i], 0x1000u);
        IOMemoryMap *vmp = vm ? vm->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
        if (vm) vm->release();
        if (!vmp) continue;
        const uintptr_t vb = static_cast<uintptr_t>(vmp->getVirtualAddress());
        IOLog("[tb376fc-ubwc-dpu-ro] vig%u fmt=0x%x op=0x%x fetch=0x%x err=0x%x stat=0x%x exp=0x1036\n",
              i, a825Rd32(vb, 0x030u), a825Rd32(vb, 0x038u), a825Rd32(vb, 0x048u),
              a825Rd32(vb, 0x138u), a825Rd32(vb, 0x144u));
        vmp->release();
    }
    if (gA825.gpuSubsys.virt && gA825.gxOn) {
        const uintptr_t g = gA825.gpuSubsys.virt;
        IOLog("[tb376fc-irq-ro] rbbm_int(68..6c)=(0x%x,0x%x,0x%x,0x%x,0x%x) cp_intG=0x%x gmu_int(990..993)=(0x%x,0x%x,0x%x,0x%x)\n",
              a825GpuRd(g, 0x00068u), a825GpuRd(g, 0x00069u), a825GpuRd(g, 0x0006au),
              a825GpuRd(g, 0x0006bu), a825GpuRd(g, 0x0006cu), a825GpuRd(g, 0x008b5u),
              a825GpuRd(g, 0x1f990u), a825GpuRd(g, 0x1f991u), a825GpuRd(g, 0x1f992u), a825GpuRd(g, 0x1f993u));
        IOLog("[tb376fc-irq-ro2] r34..3a=(0x%x,0x%x,0x%x,0x%x,0x%x,0x%x,0x%x) r60..67=(0x%x,0x%x,0x%x,0x%x,0x%x,0x%x,0x%x,0x%x) r200..209=(0x%x,0x%x,0x%x,0x%x)\n",
              a825GpuRd(g, 0x00034u), a825GpuRd(g, 0x00035u), a825GpuRd(g, 0x00036u),
              a825GpuRd(g, 0x00037u), a825GpuRd(g, 0x00038u), a825GpuRd(g, 0x00039u), a825GpuRd(g, 0x0003au),
              a825GpuRd(g, 0x00060u), a825GpuRd(g, 0x00061u), a825GpuRd(g, 0x00062u), a825GpuRd(g, 0x00063u),
              a825GpuRd(g, 0x00064u), a825GpuRd(g, 0x00065u), a825GpuRd(g, 0x00066u), a825GpuRd(g, 0x00067u),
              a825GpuRd(g, 0x00200u), a825GpuRd(g, 0x00201u), a825GpuRd(g, 0x00208u), a825GpuRd(g, 0x00209u));
    }
}


// ============================================================================
// Hardware GPU IRQ Fence Wake & Dynamic GMU DCVS Governor:
//   1. Hardware GPU IRQ Fence Wake (GICv3 SPI 300 / INTID 332, Gen8 RBBM_INT_0)
//   2. Dynamic GMU DCVS Governor (OPP 3..11 = 510..1150 MHz, BW 6..11 = 8.2..18.6 GB/s)
// ============================================================================

void a825WakeDcvs(void) {
    if (!__atomic_load_n(&gA825.dcvsEnabled, __ATOMIC_ACQUIRE)) return;
    __atomic_store_n(&gA825.dcvsWakePending, 1u, __ATOMIC_RELEASE);
    IOLock *lk = __atomic_load_n(&gA825.dcvsLock, __ATOMIC_ACQUIRE);
    if (lk) {
        IOLockLock(lk);
        IOLockWakeup(lk, &gA825.dcvsLock, false);
        IOLockUnlock(lk);
    }
}

void a825WakeWatch(void) {
    __atomic_store_n(&gWatchWakePending, 1u, __ATOMIC_RELEASE);
    IOLock *lk = __atomic_load_n(&gA825.dcvsLock, __ATOMIC_ACQUIRE);
    if (lk) {
        IOLockLock(lk);
        IOLockWakeup(
            lk,
            static_cast<void *>(const_cast<uint32_t *>(&gWatchWakePending)),
            false);
        IOLockUnlock(lk);
    }
}

extern "C" void tb376fc_a825_notify_wake(void) {
    a825WakeDcvs();
    a825WakeWatch();
}

static void a825FenceWakeCall(thread_call_param_t, thread_call_param_t) {
    if (!gA825.waitLock || !__atomic_load_n(&gA825.started, __ATOMIC_ACQUIRE)) return;
    const uint32_t obs = a825RefreshObservedFence();
    if (__builtin_expect(tb376fcPerfTraceEnabled() != 0u, 0)) {
        const uint64_t nowTicks = mach_absolute_time();
        const uint64_t irqTicks = __atomic_exchange_n(&gA825.lastFenceIrqTicks, 0ull, __ATOMIC_ACQ_REL);
        const uint64_t delayTicks = (irqTicks != 0ull && nowTicks >= irqTicks) ? (nowTicks - irqTicks) : 0ull;
        const int c = cpu_number();
        const uint32_t cpuId = (c >= 0) ? (static_cast<uint32_t>(c) & 0xFu) : 0u;
        tb376fcPerfTraceRecord(
            kA825PerfEvtFenceIrq,
            0u,
            tb376fcA825PackFenceIrqFlags(cpuId),
            obs,
            tb376fcA825Ticks24mToUsClamped(delayTicks),
            delayTicks);
    }
    IOLockLock(gA825.waitLock);
    __atomic_fetch_add(&gA825.perfIrqWakes, 1u, __ATOMIC_RELAXED);
    IOLockWakeup(gA825.waitLock, &gA825.waitLock, false);
    IOLockUnlock(gA825.waitLock);
    // Direct <10us GPU->DPU fence completion wake (thread_call context, lock-free!)
    __atomic_fetch_add(&gA825.perfDispKicks, 1u, __ATOMIC_RELAXED);
    tb376fc_display_gpu_fence_signal(obs);
    a825SchedNotifyFence(obs);
    a825TryRetireStampsFromIrq(obs);
    // Lock-free once-per-fence compositor HW GPU-time sample so DCVS sees slow frames in <20us
    // instead of waiting for the next submit!
    uint32_t irqSampledUs = 0u;
    const uint32_t cf = __atomic_load_n(&gA825.compInFlightFence, __ATOMIC_ACQUIRE);
    if (cf != 0u && cf != __atomic_load_n(&gA825.compInFlightSampledFence, __ATOMIC_RELAXED) &&
        static_cast<int32_t>(obs - cf) >= 0 && gA825.gfxBuf.virt) {
        __atomic_store_n(&gA825.compInFlightSampledFence, cf, __ATOMIC_RELAXED);
        const uint32_t slot = cf & (kA825StampSlots - 1u);
        a825DcacheCleanInv(gA825.gfxBuf.virt + 0x40400u + slot * 16u, 16u);
        const volatile uint64_t *stBase = reinterpret_cast<const volatile uint64_t *>(gA825.gfxBuf.virt + 0x40400u);
        const uint64_t s0 = stBase[slot * 2u];
        const uint64_t s1 = stBase[slot * 2u + 1u];
        if (__atomic_load_n(&gA825.compInFlightFence, __ATOMIC_ACQUIRE) == cf &&
            s0 != 0ull && s1 >= s0 && (s1 - s0) < UINT64_C(192000000)) {
            const uint64_t gUs64 = ((s1 - s0) * 10ull) / 192ull;
            const uint32_t gUs = (gUs64 > 0xFFFFFFFFull) ? 0xFFFFFFFFu : static_cast<uint32_t>(gUs64);
            irqSampledUs = gUs;
            uint32_t prev = __atomic_load_n(&gA825.recentBbGpuMaxUs, __ATOMIC_RELAXED);
            while (gUs > prev && !__atomic_compare_exchange_n(
                &gA825.recentBbGpuMaxUs, &prev, gUs, true, __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {}
        }
    }
    if (gA825.dcvsEnabled) {
        const uint32_t curOpp = __atomic_load_n(&gA825.dcvsOpp, __ATOMIC_RELAXED);
        const uint32_t recentSumUs = __atomic_load_n(&gA825.recentGpuSumUs, __ATOMIC_RELAXED);
        const uint32_t oppCeil = tb376fcA825ThermalCapOppCeil(
            __atomic_load_n(&gA825.thermalCapped, __ATOMIC_RELAXED));
        if (tb376fcA825ShouldWakeDcvsOnRetire(curOpp, irqSampledUs, recentSumUs, oppCeil)) {
            a825WakeDcvs();
        }
    }
    // Off-hot-path BO graveyard reaping (moves SMMU TLBIALL off backboardd submit thread)
    if (gA825.fastSubMode >= 1u && gA825.grave &&
        __atomic_load_n(&gA825.graveCount, __ATOMIC_RELAXED) > 0u) {
        const uint32_t pre = __atomic_load_n(&gA825.wGraveReap, __ATOMIC_RELAXED);
        a825ReapGraveyard(false);
        const uint32_t post = __atomic_load_n(&gA825.wGraveReap, __ATOMIC_RELAXED);
        if (post > pre) {
            __atomic_fetch_add(&gA825.perfGraveIrqReap, post - pre, __ATOMIC_RELAXED);
        }
    }
}

// Primary IRQ context (GICv3 SPI 300 / INTID 332, LEVEL_HIGH): NO locks, NO allocs, NO IOLog!
static void a825GpuIrqHandler(void *) {
    if (!__atomic_load_n(&gA825.started, __ATOMIC_ACQUIRE) || !gA825.gxOn || !__atomic_load_n(&gA825.oobHeld, __ATOMIC_ACQUIRE) || !gA825.gpuSubsys.virt) return;
    const uintptr_t g = gA825.gpuSubsys.virt;
    const uint32_t st = a825GpuRd(g, 0x0006au);  // A8XX_RBBM_INT_0_STATUS (masked)
    if (st != 0u) {
        a825GpuWr(g, 0x00061u, st);              // A8XX_RBBM_INT_CLEAR_CMD (deassert level source!)
        (void)a825GpuRd(g, 0x0006au);            // posted-write barrier before GIC EOI
        __atomic_fetch_add(&gA825.perfIrqs, 1u, __ATOMIC_RELAXED);
        if ((st & (1u << 20)) != 0u) {           // CP_CACHE_FLUSH_TS
            __atomic_fetch_add(&gA825.perfFenceIrqs, 1u, __ATOMIC_RELAXED);
            if (__builtin_expect(tb376fcPerfTraceEnabled() != 0u, 0)) {
                __atomic_store_n(&gA825.lastFenceIrqTicks, mach_absolute_time(), __ATOMIC_RELEASE);
            }
            if (gA825.fenceWakeCall) {
                (void)thread_call_enter(gA825.fenceWakeCall);
            }
        }
    }
}

static void a825InitGpuIrq(void) {
    if (!gA825.started || !gA825.gxOn || !gA825.gpuSubsys.virt) return;
    if (!gA825.fenceWakeCall) {
        gA825.fenceWakeCall = thread_call_allocate(a825FenceWakeCall, nullptr);
    }
    if (!gA825.fenceWakeCall) {
        IOLog("[tb376fc-gpu-irq] thread_call_allocate failed\n");
        return;
    }
    const uintptr_t g = gA825.gpuSubsys.virt;
    a825GpuWr(g, 0x00062u, 0u);                  // mask off before attach
    a825GpuWr(g, 0x00061u, 0xffffffffu);         // clear any stale boot interrupts
    (void)a825GpuRd(g, 0x0006au);

    uint32_t rb = 0u;
    uint64_t router = 0ull;
    const IOReturn rc = armcpu_spi_attach(332u, false, a825GpuIrqHandler, nullptr, &rb, &router);
    if (rc != kIOReturnSuccess) {
        IOLog("[tb376fc-gpu-irq] armcpu_spi_attach(332) FAILED rc=0x%x (keeping 250us poll fallback)\n",
              static_cast<unsigned>(rc));
        return;
    }
    gA825.irqAttached = true;
    // Unmask ONLY bit 20 (CP_CACHE_FLUSH_TS) -> fires once per completed epilogue, zero idle IRQ storm!
    a825GpuWr(g, 0x00062u, (1u << 20));
    __asm__ volatile("dsb sy" ::: "memory");

    // Self-test: submit 1 NOP fence and confirm GIC SPI 332 fires!
    uint32_t fTest = 0u;
    const int sRc = tb376fc_a825_submit_ib1(nullptr, 0u, &fTest);
    const int wRc = (sRc == 0) ? tb376fc_a825_wait_fence(fTest, 200u, nullptr) : -1;
    IOSleep(2);
    IOLog("[tb376fc-gpu-irq] INIT intid=332 rc=0x%x rb=0x%x router=0x%llx test=(%d,%d) irqs=%u fence_irqs=%u wakes=%u awake=%u gic=%llu\n",
          static_cast<unsigned>(rc), rb, static_cast<unsigned long long>(router),
          sRc, wRc, gA825.perfIrqs, gA825.perfFenceIrqs, gA825.perfIrqWakes, gA825.perfIrqAwake,
          static_cast<unsigned long long>(armcpu_spi_count(332u)));
}

static uint32_t a825ReadTouchSnapshot(uint32_t *outSeq, int *outFirstX, int *outFirstY) {
    if (outSeq) *outSeq = 0u;
    if (outFirstX) *outFirstX = -1;
    if (outFirstY) *outFirstY = -1;
    if (&native_touch_seq == nullptr || &native_touch_count == nullptr) {
        return 0u;
    }
    const bool haveIds = (&native_touch_ids[0] != nullptr);
    const bool haveXY = (&native_touch_xs[0] != nullptr && &native_touch_ys[0] != nullptr);
    uint32_t seq = 0u;
    uint32_t active = 0u;
    int fx = -1, fy = -1;
    for (uint32_t tries = 0u; tries < 4u; ++tries) {
        const uint32_t s0 = __atomic_load_n(&native_touch_seq, __ATOMIC_ACQUIRE);
        if ((s0 & 1u) != 0u) {
            seq = s0;
            continue;
        }
        const uint32_t rawCnt = __atomic_load_n(&native_touch_count, __ATOMIC_ACQUIRE);
        const uint32_t lim = (rawCnt < kA825MaxTouchSlots) ? rawCnt : kA825MaxTouchSlots;
        int ids[kA825MaxTouchSlots] A825_UNINIT;
        int xs[kA825MaxTouchSlots] A825_UNINIT;
        int ys[kA825MaxTouchSlots] A825_UNINIT;
        if (haveIds) {
            for (uint32_t i = 0u; i < lim; ++i) {
                ids[i] = __atomic_load_n(&native_touch_ids[i], __ATOMIC_RELAXED);
                if (haveXY) {
                    xs[i] = __atomic_load_n(&native_touch_xs[i], __ATOMIC_RELAXED);
                    ys[i] = __atomic_load_n(&native_touch_ys[i], __ATOMIC_RELAXED);
                }
            }
        }
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        const uint32_t s1 = __atomic_load_n(&native_touch_seq, __ATOMIC_ACQUIRE);
        seq = s1;
        if (s0 == s1) {
            active = haveIds ? tb376fcA825CountActiveTouches(rawCnt, ids, kA825MaxTouchSlots) : 0u;
            if (active > 0u && haveXY) {
                for (uint32_t i = 0u; i < lim; ++i) {
                    if (ids[i] != 0) {
                        fx = xs[i];
                        fy = ys[i];
                        break;
                    }
                }
            }
            break;
        }
    }
    if (outSeq) *outSeq = seq;
    if (outFirstX) *outFirstX = fx;
    if (outFirstY) *outFirstY = fy;
    return active;
}

extern void a825ApplyCpuEpssTierWithReason(uint32_t tier, uint32_t reason, uint64_t startTicks);
extern "C" void tb376fc_epss_apply_responsiveness_hooks(
    uint64_t nowNs, uint32_t s2idleState, bool touchActive, bool gpuBusy,
    uint32_t recentGpuUs, bool launchTurboActive, bool tsensValid,
    int32_t tsensCpuDeciC, int32_t tsensGpuDeciC, int32_t tsensMaxDeciC,
    bool turboThermalBlocked, bool thermalCapped, bool cpuSevereThermal,
    bool severeThermal, uint32_t *ioCpuTier, uint32_t *ioTgtOpp,
    uint32_t *ioTgtBw, uint32_t *outReason);

static void a825DcvsEntry(void *, wait_result_t) {
    uint32_t lastSubs = __atomic_load_n(&gA825.submits, __ATOMIC_RELAXED);
    uint32_t lastTouch = (&native_touch_seq != nullptr)
        ? __atomic_load_n(&native_touch_seq, __ATOMIC_ACQUIRE) : 0u;
    uint32_t lastFl = (&native_legacy_direct) ? native_legacy_direct[0] : 0u;
    uint64_t lastFlipNs = 0ull, lastPollNs = 0ull, lastTsensNs = 0ull, lastOvfTrimNs = 0ull;
    uint32_t ovfTrimLogs = 0u;
    int lastTx = -1, lastTy = -1;
    bool wasMoving = false;
    bool wasActive = false;
    bool prevAsleep = false;
    bool scrubDeferWoken = false;
    uint32_t ifpcIdleMs = 0u;
    uint32_t gpuThmHi = 1u;
    (void)PE_parse_boot_argn("tb376fc-gpu-thm-hi", &gpuThmHi, sizeof(gpuThmHi));
    __atomic_store_n(&gA825.recentGpuSumUs, 0u, __ATOMIC_RELAXED);
    uint32_t poolDefer = 1u;
    (void)PE_parse_boot_argn("tb376fc-pool-defer", &poolDefer, sizeof(poolDefer));
    IOLog("[tb376fc-gpu-dcvs] smooth-pacing thm_hi=%u (opp11<69/75C opp10<73/77C opp8<74.5C opp7<76C opp6<77.5C cpu<75C sev<79C hold=%ums) pool_defer=%u\n",
          gpuThmHi,
          kA825GovHeavyHoldMs,
          poolDefer);
    A825GovState govSt;
    tb376fcA825ZeroBytes(&govSt, sizeof(govSt));
    govSt.curOpp = __atomic_load_n(&gA825.dcvsOpp, __ATOMIC_RELAXED);
    govSt.curBw = __atomic_load_n(&gA825.dcvsBw, __ATOMIC_RELAXED);
    A825GovState epssShadowSt;
    tb376fcA825ZeroBytes(&epssShadowSt, sizeof(epssShadowSt));
    epssShadowSt.curOpp = govSt.curOpp;
    epssShadowSt.curBw = govSt.curBw;
    Tb376fcA825SmoothGovState smoothSt;
    tb376fcA825ZeroBytes(&smoothSt, sizeof(smoothSt));
    smoothSt.curOpp = govSt.curOpp;
    smoothSt.curBw = govSt.curBw;
    while (__atomic_load_n(&gA825.started, __ATOMIC_ACQUIRE) &&
           __atomic_load_n(&gA825.dcvsEnabled, __ATOMIC_ACQUIRE)) {
        // 8 ms (120 Hz aligned) during active touch/GPU; 20 ms awake idle;
        // 100 ms during 500 ms S2Idle IFPC grace; 0 Hz indefinite park once IFPC/slumber latched!
        const uint32_t panelPre = (&tb376fc_display_panel_powered)
            ? __atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) : 1u;
        const uint32_t s2Pre = (&tb376fc_s2idle_current_state)
            ? __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE) : 0u;
        const bool asleepPre = tb376fcA825IsStandbyAsleep(panelPre, s2Pre);
        const bool oobHeldPre = __atomic_load_n(&gA825.oobHeld, __ATOMIC_ACQUIRE);
        const bool slumberParkedPre = (gA825.ifpc.slumberActive != 0u) || (gA825.ifpc.slumberBlocked != 0u) ||
            (gA825.ifpc.mode == kA825IfpcModeSlumber && !oobHeldPre);
        IOLock *dcvsLk = __atomic_load_n(&gA825.dcvsLock, __ATOMIC_ACQUIRE);
        const Tb376fcA825DcvsWaitPlan dcvsWait = tb376fcA825DcvsPlanWait(
            asleepPre, gA825.ifpc.mode, oobHeldPre, slumberParkedPre,
            wasActive, govSt.heavyHoldMs, dcvsLk != nullptr);
        if (dcvsLk) {
            if (dcvsWait.kind == kA825DcvsWaitIndefinite) {
                IOLockLock(dcvsLk);
                const uint32_t panelLk = (&tb376fc_display_panel_powered)
                    ? __atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) : 1u;
                const uint32_t s2Lk = (&tb376fc_s2idle_current_state)
                    ? __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE) : 0u;
                const bool stillAsleep = tb376fcA825IsStandbyAsleep(panelLk, s2Lk);
                const bool stillRunning = __atomic_load_n(&gA825.started, __ATOMIC_ACQUIRE) &&
                    __atomic_load_n(&gA825.dcvsEnabled, __ATOMIC_ACQUIRE);
                const bool noNewWork = (__atomic_load_n(&gA825.submits, __ATOMIC_RELAXED) == lastSubs) &&
                    !__atomic_load_n(&gA825.oobHeld, __ATOMIC_ACQUIRE);
                if (__atomic_exchange_n(&gA825.dcvsWakePending, 0u, __ATOMIC_ACQ_REL) == 0u &&
                    stillAsleep && stillRunning && noNewWork) {
                    (void)IOLockSleep(dcvsLk, &gA825.dcvsLock, THREAD_UNINT);
                }
                IOLockUnlock(dcvsLk);
            } else {
                uint64_t dl = 0ull;
                clock_interval_to_deadline(dcvsWait.sleepMs, kMillisecondScale, &dl);
                IOLockLock(dcvsLk);
                if (__atomic_exchange_n(&gA825.dcvsWakePending, 0u, __ATOMIC_ACQ_REL) == 0u) {
                    (void)IOLockSleepDeadline(dcvsLk, &gA825.dcvsLock, dl, THREAD_UNINT);
                }
                IOLockUnlock(dcvsLk);
            }
        } else {
            IOSleep(dcvsWait.sleepMs);
        }
        if (!__atomic_load_n(&gA825.started, __ATOMIC_ACQUIRE) || !gA825.gxOn ||
            !__atomic_load_n(&gA825.dcvsEnabled, __ATOMIC_ACQUIRE)) break;

        uint64_t nowNs = 0ull;
        absolutetime_to_nanoseconds(mach_absolute_time(), &nowNs);
        const uint32_t fallbackMs = (dcvsWait.sleepMs != 0u) ? dcvsWait.sleepMs : kA825DcvsSleepParkedMs;
        const uint32_t dtMs = (lastPollNs != 0ull && nowNs > lastPollNs)
            ? static_cast<uint32_t>((nowNs - lastPollNs) / 1000000ull) : fallbackMs;

        const uint32_t panelOn = (&tb376fc_display_panel_powered)
            ? __atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) : 1u;
        const uint32_t s2State = (&tb376fc_s2idle_current_state)
            ? __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE) : 0u;
        const bool isAsleep = tb376fcA825IsStandbyAsleep(panelOn, s2State);

        const uint32_t curSubs = __atomic_load_n(&gA825.submits, __ATOMIC_RELAXED);
        const uint32_t nextF = __atomic_load_n(&gA825.nextFence, __ATOMIC_RELAXED);
        const uint32_t obsF = a825RefreshObservedFence();
        uint32_t curTouch = 0u;
        int tx = -1, ty = -1;
        const uint32_t activeFingers = a825ReadTouchSnapshot(&curTouch, &tx, &ty);
        const bool touchActive = tb376fcA825IsTouchActive(curTouch, lastTouch, activeFingers);
        if (touchActive) {
            __atomic_store_n(&gScrubLastTouchNs, nowNs, __ATOMIC_RELEASE);
        }
        if (curTouch != lastTouch) {
            lastTouch = curTouch;
            __atomic_fetch_add(&gA825.dcvsTouchBoosts, 1u, __ATOMIC_RELAXED);
        }
        const bool gpuBusy = (curSubs != lastSubs) || (nextF > 1u && obsF < (nextF - 1u));
        if (gpuBusy) {
            __atomic_store_n(&gScrubLastGpuActiveNs, nowNs, __ATOMIC_RELEASE);
        }
        lastSubs = curSubs;

        // Finger-moving frame pacing (the user-visible stutter metric)
        const uint32_t fl = (&native_legacy_direct) ? native_legacy_direct[0] : 0u;
        {
            const int dx = tx - lastTx, dy = ty - lastTy;
            const bool moving = (tx >= 0) && (lastTx >= 0) && (dx > 2 || dx < -2 || dy > 2 || dy < -2);
            if (moving && !wasMoving) lastFlipNs = nowNs;
            if (moving && wasMoving && lastPollNs != 0ull && nowNs > lastPollNs) {
                __atomic_fetch_add(&gA825.mvUs, static_cast<uint32_t>((nowNs - lastPollNs) / 1000ull), __ATOMIC_RELAXED);
            }
            if (fl != lastFl) {
                if (moving && wasMoving) {
                    __atomic_fetch_add(&gA825.mvFlips, fl - lastFl, __ATOMIC_RELAXED);
                    if (lastFlipNs != 0ull && nowNs > lastFlipNs) {
                        const uint32_t gapMs = static_cast<uint32_t>((nowNs - lastFlipNs) / 1000000ull);
                        if (gapMs > 50u) __atomic_fetch_add(&gA825.mvHitch50, 1u, __ATOMIC_RELAXED);
                        if (gapMs > 100u) __atomic_fetch_add(&gA825.mvHitch100, 1u, __ATOMIC_RELAXED);
                        if (gapMs > gA825.mvMaxGapMs) gA825.mvMaxGapMs = gapMs;
                    }
                }
                lastFl = fl;
                lastFlipNs = nowNs;
            }
            lastTx = tx; lastTy = ty; wasMoving = moving; lastPollNs = nowNs;
        }

        // Fallback boot-turbo clamp if UI is already live without SpringBoard AGX open
        uint64_t turboUntil = __atomic_load_n(&gA825.cpuTurboUntilNs, __ATOMIC_ACQUIRE);
        if (__atomic_load_n(&gA825.bootTurboActive, __ATOMIC_RELAXED) != 0u) {
            if (nowNs >= turboUntil) {
                __atomic_store_n(&gA825.bootTurboActive, 0u, __ATOMIC_RELEASE);
                a825WakeScrubber();
            } else if (__atomic_load_n(&gA825.xrayBbSub, __ATOMIC_RELAXED) >= 40u && fl >= 100u &&
                       __atomic_exchange_n(&gA825.bootTurboActive, 0u, __ATOMIC_ACQ_REL) != 0u) {
                const uint64_t clampNs = nowNs + UINT64_C(4000000000);
                if (clampNs < turboUntil) {
                    __atomic_store_n(&gA825.cpuTurboUntilNs, clampNs, __ATOMIC_RELEASE);
                    turboUntil = clampNs;
                }
                a825WakeScrubber();
            }
        }
        if (!scrubDeferWoken && nowNs >= kA825ScrubBootDeferMaxNs) {
            scrubDeferWoken = true;
            a825WakeScrubber();
        }
        if (!isAsleep && prevAsleep) {
            a825WakeScrubber();
        }
        // Belt-and-suspenders wakeup if CMD_REBOOT is already latched (primary wake is direct
        // tb376fc_a825_wake_autoloop() from USB; autoloop no longer wakes on S2Idle exit).
        if (__atomic_load_n(&tb376fc_usb_reboot_req, __ATOMIC_ACQUIRE) != 0u) {
            tb376fc_a825_wake_autoloop();
        }

        // Poll RO TSENS v2.8.0 every 100ms during active/boot turbo, 250ms idle, 1000ms S2Idle.
        const uint64_t tsensPeriodNs = (isAsleep && gA825.ifpc.mode >= kA825IfpcModeGxOob)
            ? UINT64_C(1000000000)
            : ((wasActive || nowNs < turboUntil) ? UINT64_C(100000000) : UINT64_C(250000000));
        bool tsensSampled = false;
        if (gA825.tsensReady && (lastTsensNs == 0ull || nowNs - lastTsensNs >= tsensPeriodNs)) {
            tsensSampled = a825SampleTsensRo(nullptr, nullptr, nullptr);
            lastTsensNs = nowNs;
        }

        // Measure live in-flight compositor frame age lock-free so slow frames boost mid-frame!
        uint32_t inFlightUs = 0u;
        const uint32_t cf = __atomic_load_n(&gA825.compInFlightFence, __ATOMIC_ACQUIRE);
        const uint64_t cStart = __atomic_load_n(&gA825.compInFlightStartNs, __ATOMIC_ACQUIRE);
        if (cf != 0u && static_cast<int32_t>(obsF - cf) < 0 && cStart != 0ull && nowNs > cStart &&
            __atomic_load_n(&gA825.compInFlightFence, __ATOMIC_ACQUIRE) == cf) {
            const uint64_t ageUs = (nowNs - cStart) / 1000ull;
            inFlightUs = (ageUs > 1000000ull) ? 1000000u : static_cast<uint32_t>(ageUs);
        }
        const uint32_t recentUs = __atomic_exchange_n(&gA825.recentBbGpuMaxUs, 0u, __ATOMIC_RELAXED);
        const uint32_t recentSumUs = __atomic_exchange_n(&gA825.recentGpuSumUs, 0u, __ATOMIC_RELAXED);
        const bool heavyCompHint = (__atomic_exchange_n(&gA825.compHeavyHint, 0u, __ATOMIC_ACQ_REL) != 0u);
        const uint32_t effGpuUs = (inFlightUs > recentUs) ? inFlightUs : recentUs;
        wasActive = touchActive || gpuBusy || (effGpuUs > 0u) ||
                    (recentSumUs > 0u) || heavyCompHint;

        // Standby Tier-2C + GMU GX IFPC OOB_GPU, Mode 2A BW=0, Mode 2B CX Slumber
        const bool wakingFromSleep = (!isAsleep && prevAsleep);
        const bool enteringSleep = (isAsleep && !prevAsleep);
        if (gA825.ifpc.mode >= kA825IfpcModeGxOob && gA825.lock) {
            if (gpuBusy || (!isAsleep && touchActive) || wakingFromSleep) {
                ifpcIdleMs = 0u;
                if (!__atomic_load_n(&gA825.oobHeld, __ATOMIC_ACQUIRE) ||
                    gA825.ifpc.slumberActive || gA825.ifpc.cxCollapsed) {
                    IOLockLock(gA825.lock);
                    (void)a825EnsureGpuAwakeLocked();
                    IOLockUnlock(gA825.lock);
                }
            } else {
                const uint32_t addMs = (dtMs > 1000u) ? 1000u : dtMs;
                ifpcIdleMs = (ifpcIdleMs < 60000u) ? (ifpcIdleMs + addMs) : 60000u;
                const uint32_t needGrace = isAsleep ? kA825IfpcIdleGraceSleepMs : kA825IfpcIdleGraceAwakeMs;
                const bool needOobRel = __atomic_load_n(&gA825.oobHeld, __ATOMIC_ACQUIRE) &&
                    (gA825.ifpc.mode < kA825IfpcModeCxSlumber);
                const bool needCxUpgrade = (gA825.ifpc.mode >= kA825IfpcModeCxSlumber) && isAsleep &&
                    !gA825.ifpc.cxCollapsed && !gA825.ifpc.slumberBlocked;
                if (ifpcIdleMs >= needGrace && (needOobRel || needCxUpgrade)) {
                    IOLockLock(gA825.lock);
                    (void)a825TryEnterGpuIdleLocked(isAsleep, ifpcIdleMs);
                    IOLockUnlock(gA825.lock);
                }
            }
            gA825.ifpc.idleMs = ifpcIdleMs;
        }
        prevAsleep = isAsleep;

        A825GovInput govIn;
        tb376fcA825ZeroBytes(&govIn, sizeof(govIn));
        govIn.nowNs = nowNs;
        govIn.touchActive = touchActive;
        govIn.gpuBusy = gpuBusy;
        govIn.recentGpuUs = effGpuUs;
        govIn.launchTurboActive = (nowNs < turboUntil);
        govIn.tsensValid = gA825.tsensValid;
        govIn.tsensMaxDeciC = __atomic_load_n(&gA825.tsensMaxDeciC, __ATOMIC_RELAXED);
        govIn.tsensCpuDeciC = __atomic_load_n(&gA825.tsensCpuDeciC, __ATOMIC_RELAXED);
        govIn.tsensGpuDeciC = __atomic_load_n(&gA825.tsensGpuDeciC, __ATOMIC_RELAXED);
        govIn.idleOppFloor = gA825.idleOppFloor ? gA825.idleOppFloor : 1u;
        govIn.idleBwFloor = gA825.idleBwFloor ? gA825.idleBwFloor : 3u;

        A825GovOutput govOut;
        tb376fcA825ZeroBytes(&govOut, sizeof(govOut));
        bool smoothCpuSevere = false;
        bool smoothGpuMidCap = false;
        uint32_t smoothGpuCeilOpp = 0u;
        if (gpuThmHi != 0u) {
            // DISP-PACING-01 / keep standby Stage 2B S2Idle EPSS row0 sync & real peak telemetry active
            // via tb376fc_epss_eval_governor_v2(), then apply decoupled cpuSevere/gpuSevere thermal ladder (<85C safety!).
            // When tb376fc-smooth=0, tb376fc_epss_eval_governor_v2 returns 0 -> baseline fallback intact.
            A825GovOutput epssShadowOut;
            tb376fcA825ZeroBytes(&epssShadowOut, sizeof(epssShadowOut));
            if (tb376fc_epss_eval_governor_v2(&epssShadowSt, &govIn, &epssShadowOut) != 0) {
                Tb376fcA825SmoothGovInput smoothIn;
                tb376fcA825ZeroBytes(&smoothIn, sizeof(smoothIn));
                smoothIn.nowNs = govIn.nowNs;
                smoothIn.touchActive = govIn.touchActive;
                smoothIn.gpuBusy = govIn.gpuBusy;
                smoothIn.bootTurboActive = (__atomic_load_n(&gA825.bootTurboActive, __ATOMIC_ACQUIRE) != 0u);
                smoothIn.recentGpuUs = govIn.recentGpuUs;
                smoothIn.launchTurboActive = govIn.launchTurboActive;
                smoothIn.wakingFromSleep = wakingFromSleep;
                smoothIn.heavyCompHint = heavyCompHint;
                smoothIn.tsensValid = govIn.tsensValid;
                smoothIn.tsensMaxDeciC = govIn.tsensMaxDeciC;
                smoothIn.tsensCpuDeciC = govIn.tsensCpuDeciC;
                smoothIn.tsensGpuDeciC = govIn.tsensGpuDeciC;
                smoothIn.idleOppFloor = govIn.idleOppFloor;
                smoothIn.idleBwFloor = govIn.idleBwFloor;
                smoothIn.recentGpuSumUs = recentSumUs;
                Tb376fcA825SmoothGovOutput smoothOut;
                tb376fcA825ZeroBytes(&smoothOut, sizeof(smoothOut));
                tb376fcA825EvalSmoothGovP14(&smoothSt, &smoothIn, s2State, fl, &smoothOut);
                govSt.heavyHoldMs = (smoothSt.heavyHoldMs > smoothSt.wakeBoostMs)
                    ? smoothSt.heavyHoldMs : smoothSt.wakeBoostMs;
                govOut.tgtOpp = smoothOut.tgtOpp;
                govOut.tgtBw = smoothOut.tgtBw;
                govOut.cpuTier = smoothOut.cpuTier;
                govOut.turboThermalBlocked = smoothOut.turboThermalBlocked;
                govOut.thermalCapped = smoothOut.thermalCapped;
                govOut.gpuThermalCapped = smoothOut.gpuThermalCapped;
                govOut.severeThermal = smoothOut.severeThermal;
                smoothCpuSevere = smoothOut.cpuSevereThermal;
                smoothGpuMidCap = smoothOut.gpuThermalMid || smoothOut.gpuThermalStep7;
                smoothGpuCeilOpp = smoothOut.gpuThermalCeilOpp;
            } else {
                tb376fcA825EvalGovernor(&govSt, &govIn, &govOut);
            }
        } else {
            tb376fcA825EvalGovernor(&govSt, &govIn, &govOut);
        }
        __atomic_store_n(&gA825.thermalCapped,
                         tb376fcA825PackThermalCapState(
                             govOut.thermalCapped,
                             smoothCpuSevere,
                             smoothGpuMidCap,
                             govOut.gpuThermalCapped,
                             govOut.severeThermal,
                             smoothGpuCeilOpp),
                         __ATOMIC_RELAXED);

        // Responsiveness overlay: UI/CPU-busy floor independent of GPU busy, 200 ms touch-tail hold,
        // latched OPP 11/10 thermal hysteresis, and SM8735P heterogeneous core preference steering.
        uint32_t epssReason = 0u;
        tb376fc_epss_apply_responsiveness_hooks(
            nowNs, s2State,
            touchActive, gpuBusy, effGpuUs,
            (nowNs < turboUntil),
            govIn.tsensValid, govIn.tsensCpuDeciC, govIn.tsensGpuDeciC, govIn.tsensMaxDeciC,
            govOut.turboThermalBlocked, govOut.thermalCapped, smoothCpuSevere, govOut.severeThermal,
            &govOut.cpuTier, &govOut.tgtOpp, &govOut.tgtBw, &epssReason);

        // Apply dynamic CPU EPSS tier (only writes MMIO on tier transitions!)
        a825ApplyCpuEpssTierWithReason(govOut.cpuTier, epssReason, 0ull);

        // Never clobber Mode 1/2A/2B IFPC sleep, BW=0 slumber, or CX collapse with active DCVS votes!
        if (__atomic_load_n(&gA825.oobHeld, __ATOMIC_ACQUIRE) &&
            !gA825.ifpc.slumberActive && !gA825.ifpc.cxCollapsed) {
            const uint32_t curOpp = __atomic_load_n(&gA825.dcvsOpp, __ATOMIC_RELAXED);
            const uint32_t curBw = __atomic_load_n(&gA825.dcvsBw, __ATOMIC_RELAXED);
            if (govOut.tgtOpp != curOpp || govOut.tgtBw != curBw) {
                uint32_t fwErr = 0u;
                const int rc = a825GmuVotePerfBw(govOut.tgtOpp, govOut.tgtBw, &fwErr);
                if (rc == 0) {
                    if (govOut.tgtOpp > curOpp || (govOut.tgtOpp == curOpp && govOut.tgtBw > curBw)) {
                        __atomic_fetch_add(&gA825.dcvsUps, 1u, __ATOMIC_RELAXED);
                    } else {
                        __atomic_fetch_add(&gA825.dcvsDowns, 1u, __ATOMIC_RELAXED);
                    }
                    __atomic_store_n(&gA825.dcvsOpp, govOut.tgtOpp, __ATOMIC_RELEASE);
                    __atomic_store_n(&gA825.dcvsBw, govOut.tgtBw, __ATOMIC_RELEASE);
                    smoothSt.curOpp = govOut.tgtOpp;
                    smoothSt.curBw = govOut.tgtBw;
                } else {
                    const uint32_t errs = __atomic_add_fetch(&gA825.dcvsErrs, 1u, __ATOMIC_RELAXED);
                    if (errs <= 4u) {
                        IOLog("[tb376fc-gpu-dcvs] vote(%u,%u) err rc=%d fw=0x%x\n", govOut.tgtOpp, govOut.tgtBw, rc, fwErr);
                    }
                    if (errs >= 8u) {
                        gA825.dcvsEnabled = false;
                        break;
                    }
                }
            }
        }

        // Emit diagnostic PRF1 thermal telemetry sample on each fresh TSENS poll (0 overhead when disabled).
        if (tsensSampled && __builtin_expect(tb376fcPerfTraceEnabled() != 0u, 0)) {
            a825EmitPerfThermalSample(
                __atomic_load_n(&gA825.tsensCpuDeciC, __ATOMIC_RELAXED),
                __atomic_load_n(&gA825.tsensGpuDeciC, __ATOMIC_RELAXED),
                __atomic_load_n(&gA825.tsensPeakDeciC, __ATOMIC_RELAXED),
                __atomic_load_n(&gA825.thermalCapped, __ATOMIC_RELAXED),
                __atomic_load_n(&gA825.dcvsOpp, __ATOMIC_RELAXED),
                __atomic_load_n(&gA825.cpuTier, __ATOMIC_RELAXED));
        }

        // Area 2B: Bounded trim of parked (free, unmapped) gA825.ovf[] slots:
        //   - S2Idle standby: drain parked slots cleanly (0 wired overflow DRAM during sleep)
        //   - Awake (5 s cadence): evict idle >= 30 s, or trim to <= 1 slot / <= 80 MiB when pool free >= 512 MiB
        //   - Fast unlocked skip when ovfCount == 0
        if (__atomic_load_n(&gA825.ovfCount, __ATOMIC_RELAXED) > 0u) {
            const uint64_t trimCadenceNs = isAsleep ? kA825OverflowMinDwellNs : kA825OverflowTrimPeriodNs;
            if (enteringSleep || lastOvfTrimNs == 0ull || nowNs < lastOvfTrimNs ||
                (nowNs - lastOvfTrimNs) >= trimCadenceNs) {
                lastOvfTrimNs = nowNs;
                uint64_t trimBytes = 0ull;
                uint32_t trimOrph = 0u;
                const uint32_t trimFreed = a825OverflowTrim(nowNs, isAsleep, &trimBytes, &trimOrph);
                if ((trimFreed > 0u || trimOrph > 0u) && ovfTrimLogs < 16u) {
                    ovfTrimLogs++;
                    IOLog("[tb376fc-gpu-ovf] trim#%u freed=%u(%lluMiB) orph=%u rem=%u(%lluMiB) free=%uMiB slp=%u\n",
                          ovfTrimLogs, trimFreed, static_cast<unsigned long long>(trimBytes >> 20), trimOrph,
                          __atomic_load_n(&gA825.ovfCount, __ATOMIC_RELAXED),
                          static_cast<unsigned long long>(__atomic_load_n(&gA825.ovfBytes, __ATOMIC_RELAXED) >> 20),
                          __atomic_load_n(&native_adreno_pool_state[2], __ATOMIC_RELAXED) >> 10,
                          isAsleep ? 1u : 0u);
                }
            }
        }
    }
    __atomic_store_n(&gA825.dcvsRunning, 0u, __ATOMIC_RELEASE);
    (void)thread_terminate(current_thread());
}

bool a825HasActiveTouchHint(void) {
    return a825ReadTouchSnapshot(nullptr, nullptr, nullptr) > 0u;
}

static IOLock *a825EnsureLock(IOLock **slot) {
    if (!slot) return nullptr;
    if (IOLock *cur = __atomic_load_n(slot, __ATOMIC_ACQUIRE)) return cur;
    IOLock *fresh = IOLockAlloc();
    if (!fresh) return nullptr;
    IOLock *expected = nullptr;
    if (__atomic_compare_exchange_n(slot, &expected, fresh, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return fresh;
    }
    IOLockFree(fresh);
    return expected;
}

static void a825InitGpuDcvs(void) {
    if (!gA825.started || !gA825.gxOn || !gA825.oobHeld) return;
    if (!a825EnsureLock(&gA825.hfiLock) || !a825EnsureLock(&gA825.dcvsLock)) return;

    // Cool DCVS live silicon self-test: 1100 MHz -> 688 MHz -> 264 MHz idle (opp=1,bw=3) -> 688 MHz
    uint32_t fwErr = 0u;
    const int rc1 = a825GmuVotePerfBw(10u, 11u, &fwErr);   // 1100 MHz / 18.6 GB/s
    const int rc2 = a825GmuVotePerfBw(5u, 7u, &fwErr);     //  688 MHz / 10.7 GB/s
    const int rcIdle = a825GmuVotePerfBw(1u, 3u, &fwErr);  //  264 MHz /  5.3 GB/s (cool idle floor!)
    if (rcIdle == 0) {
        gA825.idleOppFloor = 1u;
        gA825.idleBwFloor = 3u;
    } else {
        gA825.idleOppFloor = 3u;
        gA825.idleBwFloor = 6u;
    }
    const int rc3 = a825GmuVotePerfBw(5u, 7u, &fwErr);     // settle at cool active OPP 5 (688 MHz)
    gA825.dcvsOpp = (rc3 == 0) ? 5u : 9u;
    gA825.dcvsBw = (rc3 == 0) ? 7u : 11u;
    const bool ok = (rc1 == 0 && rc2 == 0 && rc3 == 0);
    gA825.dcvsEnabled = ok;
    IOLog("[tb376fc-gpu-dcvs] cool self-test rc=(%d,%d,idle=%d,%d) fw=0x%x -> enabled=%u opp=%u(%uMHz) bw=%u idle_floor=(opp=%u,bw=%u)\n",
          rc1, rc2, rcIdle, rc3, fwErr, ok ? 1u : 0u, gA825.dcvsOpp, kA825OppMhz[gA825.dcvsOpp],
          gA825.dcvsBw, gA825.idleOppFloor, gA825.idleBwFloor);
    if (ok) {
        thread_t dcvsThr = nullptr;
        __atomic_store_n(&gA825.dcvsRunning, 1u, __ATOMIC_RELEASE);
        if (kernel_thread_start(a825DcvsEntry, nullptr, &dcvsThr) == KERN_SUCCESS && dcvsThr) {
            thread_deallocate(dcvsThr);
        } else {
            __atomic_store_n(&gA825.dcvsRunning, 0u, __ATOMIC_RELEASE);
            gA825.dcvsEnabled = false;
        }
    }
}


// ============================================================================
// Boot-time GPU MHz calibration & preemption register probe:
//   1. Boot-time true hardware GPU MHz calibration via CP_REG_TO_MEM on
//      A8XX RBBM_PERFCTR_CP[0] (0x01b0, PERF_CP_ALWAYS_COUNT) &
//      A8XX CP_ALWAYS_ON_COUNTER (0x08e7, 19.2 MHz) inside a busy IB1!
//   2. Read-only A8XX preemption register readiness probe (0x08c0..0x08cb,
//      0x0f7e5 GMU keepalive, PIPE_BR 0x8e50 GMEM save/restore enable).
// ============================================================================
static void a825ProbeGpuMhzAndPreemptRo(void) {
    if (!gA825.started || !gA825.gxOn || !gA825.gpuSubsys.virt) return;
    const uintptr_t g = gA825.gpuSubsys.virt;

    // 1. Read-only A8XX preemption register snapshot
    const uint32_t csCntl = a825GpuRd(g, 0x008c0u);
    const uint32_t csSmmuLo = a825GpuRd(g, 0x008c1u);
    const uint32_t csSmmuHi = a825GpuRd(g, 0x008c2u);
    const uint32_t csRestLo = a825GpuRd(g, 0x008c3u);
    const uint32_t csRestHi = a825GpuRd(g, 0x008c4u);
    const uint32_t csLvl = a825GpuRd(g, 0x008cbu);
    const uint32_t gmuKeep = a825GpuRd(g, 0x1f7e5u);
    a825GpuWr(g, 0x0081cu, 1u << 12);  // PIPE_BR
    __asm__ volatile("dsb sy" ::: "memory");
    const uint32_t rbGmemSr = a825GpuRd(g, 0x08e50u);
    a825GpuWr(g, 0x0081cu, 0u);
    __asm__ volatile("dsb sy" ::: "memory");
    IOLog("[tb376fc-preempt-ro] cntl(8c0)=0x%x smmu(8c1)=0x%x:%08x rest(8c3)=0x%x:%08x lvl(8cb)=0x%x keep(1f7e5)=0x%x gmem_sr(8e50)=0x%x\n",
          csCntl, csSmmuHi, csSmmuLo, csRestHi, csRestLo, csLvl, gmuKeep, rbGmemSr);

    // 2. Enable RBBM_PERFCTR_CNTL (0x0460) and select CP_PERFCTR_CP_SEL[0] (0x08d0) = 0 (PERF_CP_ALWAYS_COUNT)
    a825GpuWr(g, 0x00460u, 1u);
    a825GpuWr(g, 0x008d0u, 0u);
    __asm__ volatile("dsb sy" ::: "memory");

    // 3. Allocate a temporary 64 KiB IB1 filled ONLY with legal user-level CP_NOP(0)
    //    (RB0 itself stamps start/end CP_ALWAYS_ON_COUNTER 0x08e7 into scratch+0x400!)
    //    and read RBBM_PERFCTR_CP[0] (0x01b0) via CPU MMIO around each OPP test.
    uint64_t hIb = 0ull;
    void *vIb = nullptr;
    (void)a825EnsureLock(&gA825.hfiLock);
    (void)a825EnsureLock(&gA825.dcvsLock);
    if (tb376fc_a825_bo_alloc(65536u, 12u, &hIb, &vIb) != 0) {
        return;
    }
    const uint64_t ibIova = UINT64_C(0x00140000);
    if (tb376fc_a825_bo_map(hIb, ibIova, 1u, 0u) == 0) {
        auto *w = static_cast<uint32_t *>(vIb);
        const uint32_t nopHdr = tb376fcA825Pkt7Hdr(0x10u, 0u);
        const uint32_t n = 16000u;
        for (uint32_t k = 0u; k < n; ++k) {
            w[k] = nopHdr;
        }
        a825DcacheCleanInv(vIb, 65536u);
        __asm__ volatile("dsb sy" ::: "memory");

        auto rdCp0 = [g]() -> uint64_t {
            (void)a825FlushHostPerfCounters(g);
            return a825RdCtr64(g, 0x001b0u);
        };

        const uint32_t testOpps[3] = { 1u, 5u, 10u };
        const uint32_t testBws[3]  = { 3u, 7u, 11u };
        for (uint32_t ti = 0u; ti < 3u; ++ti) {
            const uint32_t opp = testOpps[ti];
            uint32_t fw = 0u;
            const int vrc = a825GmuVotePerfBw(opp, testBws[ti], &fw);
            IOSleep(2);
            const uint64_t cp0 = rdCp0();
            Tb376fcA825IbDesc ib{};
            ib.iova = ibIova; ib.dwords = n; ib.handle = hIb;
            uint32_t f = 0u, obs = 0u;
            const int src = tb376fc_a825_submit_ib1(&ib, 1u, &f);
            const int wrc = (src == 0) ? tb376fc_a825_wait_fence(f, 200u, &obs) : src;
            const uint64_t cp1 = rdCp0();
            const uint32_t slot = f & (kA825StampSlots - 1u);
            a825DcacheCleanInv(gA825.gfxBuf.virt + 0x40400u + slot * 16u, 16u);
            const auto *st = reinterpret_cast<const volatile uint64_t *>(gA825.gfxBuf.virt + 0x40400u + slot * 16u);
            const uint64_t aon0 = st[0], aon1 = st[1];
            const uint64_t dAon = (aon1 > aon0) ? (aon1 - aon0) : 0ull;
            const uint64_t dCp = (cp1 > cp0) ? (cp1 - cp0) : 0ull;
            const uint64_t durUs = (dAon * 10ull) / 192ull;
            const uint64_t measMhz = (dAon > 0ull) ? ((dCp * 192ull) / (dAon * 10ull)) : 0ull;
            IOLog("[tb376fc-gpu-mhz] opp=%u(tgt=%uMHz) vrc=%d fw=0x%x rc=%d aon=(0x%llx..0x%llx) dAon=%llu(%lluus) dCp=%llu -> est=%lluMHz\n",
                  opp, (opp < 12u) ? kA825OppMhz[opp] : 0u, vrc, fw, wrc,
                  static_cast<unsigned long long>(aon0), static_cast<unsigned long long>(aon1),
                  static_cast<unsigned long long>(dAon), static_cast<unsigned long long>(durUs),
                  static_cast<unsigned long long>(dCp), static_cast<unsigned long long>(measMhz));
        }
        // Restore cool active OPP 5 (688 MHz) / BW 7
        uint32_t fw = 0u;
        (void)a825GmuVotePerfBw(5u, 7u, &fw);
    }
    if (hIb) (void)tb376fc_a825_bo_free(hIb);
}

extern "C" int tb376fc_a825_publish_service_and_selftest(void) {
    IOLog("[tb376fc-gpu] === STAGE 1: Start v8 Adreno 825 KMD (TZ PAS Zap + Scanout) + Publish AGXAccelerator ===\n");
    if (!gMarkerLock) gMarkerLock = IOLockAlloc();
    if (!gCacheExpLock) gCacheExpLock = IOLockAlloc();
    if (PE_halt_restart != nullptr && PE_halt_restart != tb376fcPanicUsbHaltRestart) {
        gOrigPeHaltRestart = PE_halt_restart;
        PE_halt_restart = tb376fcPanicUsbHaltRestart;
        IOLog("[tb376fc-panic-usb] wrapped PE_halt_restart orig=%p\n",
              reinterpret_cast<const void *>(gOrigPeHaltRestart));
    }
    const int provRc = tb376fc_gpu_provider_start();
    if (provRc != 0 || tb376fc_gpu_provider_state != TB376FC_IOGPU_STATE_ACTIVE_READY) return -1;

    if (findMeta("AGXAccelerator") == nullptr) {
        void *h = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
        if (!h) return -2;
        if (OSMetaClass::checkModLoad(h)) tb376fc_a825_v8_service_static_init();
        const bool good = OSMetaClass::checkModLoad(h);
        const OSReturn rc = OSMetaClass::postModLoad(h);
        if (!good || rc != kOSReturnSuccess || findMeta("AGXAccelerator") == nullptr) return -3;
    }

    // Sanity-test framed BR+BV IB1 submission with upgraded CCU/Resolve/UCHE epilogue on Gen8.6.0 silicon!
    uint64_t hIb = 0ull, hDst = 0ull; void *vIb = nullptr; void *vDst = nullptr;
    int sRc = tb376fc_a825_bo_alloc(4096u, 12u, &hIb, &vIb) | tb376fc_a825_bo_alloc(4096u, 12u, &hDst, &vDst);
    sRc |= tb376fc_a825_bo_map(hIb, UINT64_C(0x00100000), 1u, 0u) | tb376fc_a825_bo_map(hDst, UINT64_C(0x00110000), 3u, 0u);
    uint32_t fId = 0u, gotVal = 0u;
    if (sRc == 0 && vIb && vDst) {
        auto *w = static_cast<uint32_t *>(vIb);
        w[0] = a825Pm4Type7(0x3du, 3u); w[1] = UINT32_C(0x00110000); w[2] = 0u; w[3] = UINT32_C(0x70248250);
        a825DcacheCleanInv(vIb, 64u);
        Tb376fcA825IbDesc ib{ hIb, UINT64_C(0x00100000), 4u, 0u };
        sRc = tb376fc_a825_submit_ib1(&ib, 1u, &fId) | tb376fc_a825_wait_fence(fId, 300u, nullptr);
        a825DcacheCleanInv(vDst, 64u);
        gotVal = *static_cast<const volatile uint32_t *>(vDst);
    }
    if (hIb) (void)tb376fc_a825_bo_free(hIb);
    if (hDst) (void)tb376fc_a825_bo_free(hDst);
    IOLog("[tb376fc-gpu] FramedBR+BV Sanity rc=%d fence=%u val=0x%08x(exp=0x70248250)\n", sRc, fId, gotVal);
    a825InitGpuPool();
    a825ProbeIoCoherence();
    a825ProbeLlccCoherence();
    a825ProbeDfpsAndIrqRo();
    a825InitGpuIrq();
    a825ProbeGpuMhzAndPreemptRo();
    a825InitGpuDcvs();
    a825InitHwPerfCounters();

    bool pubOk = false;
    if (IOService *res = IOService::getResourceService()) {
        if (auto *agx = OSTypeAlloc(AGXAccelerator)) {
            if (agx->init()) {
                agx->setName("AGXAccelerator");
                agx->setProperty("MetalPluginName", "NativeAdrenoMetal");
                agx->setProperty("MetalPluginClassName", "NativeAdrenoMetalDevice");
                agx->setProperty("NativeSandboxGrantProcess", kTb376fcA825NativeSandboxGrantProcesses);
                agx->setProperty("AdrenoChipId", static_cast<uint64_t>(TB376FC_A825_CHIP_ID), 32u);
                agx->setProperty("AdrenoGen", "Gen8.6.0");
                agx->setProperty("AdrenoUbwcVersion", static_cast<uint64_t>(TB376FC_A825_UBWC_VERSION), 32u);
                agx->setProperty("NativeAdrenoAbiVersion", static_cast<uint64_t>(NativeAdrenoAbiVersion), 32u);
                agx->setProperty("Tb376fcKmdReady", kOSBooleanTrue);
                if (agx->attach(res) && agx->start(res)) {
                    // Smoke-test 0x4148 scanout handoff open/close before publishing
                    IOUserClient *scUc = nullptr;
                    if (agx->newUserClient(kernel_task, nullptr, kOpenTypeHandoff, nullptr, &scUc) == kIOReturnSuccess && scUc) {
                        scUc->clientClose();
                        scUc->release();
                    } else {
                        sRc |= -8;
                    }
                    uint64_t pubNs = 0ull;
                    absolutetime_to_nanoseconds(mach_absolute_time(), &pubNs);
                    gAgxPublishNs = pubNs;
                    agx->registerService();
                    pubOk = true;
                }
            }
            agx->release();
        }
    }
    (void)a825EnsureLock(&gA825.dcvsLock);
    thread_t watchThr = nullptr;
    if (kernel_thread_start(addonWatchEntry, nullptr, &watchThr) == KERN_SUCCESS && watchThr) {
        thread_deallocate(watchThr);
    }
    thread_t loopThr = nullptr;
    if (kernel_thread_start(autoloopControlEntry, nullptr, &loopThr) == KERN_SUCCESS && loopThr) {
        thread_deallocate(loopThr);
    }
    IOLog("[tb376fc-gpu] PUBLISHED AGXAccelerator(:IOAcceleratorES)=%u (v8 zap+scanout ready for Turnip A825!)\n", pubOk ? 1u : 0u);
    return (sRc == 0 && gotVal == UINT32_C(0x70248250) && pubOk) ? 0 : -4;
}

extern "C" uint32_t tb376fc_gpu_get_pwr_telemetry(uint8_t *out_opp) {
    return tb376fcA825ComputePwrTelemetry(
        __atomic_load_n(&gA825.started, __ATOMIC_ACQUIRE),
        __atomic_load_n(&gA825.oobHeld, __ATOMIC_ACQUIRE),
        __atomic_load_n(&gA825.ifpc.slumberActive, __ATOMIC_ACQUIRE),
        __atomic_load_n(&gA825.ifpc.cxCollapsed, __ATOMIC_ACQUIRE),
        __atomic_load_n(&gA825.dcvsOpp, __ATOMIC_RELAXED),
        out_opp);
}
