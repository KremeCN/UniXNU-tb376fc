// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP, Titan 975)
// iPadOS 27.0.1 (24A446, xnu-12377.121.6, arm64e)
//
// (Phase 1 + Phase 2A) — XNU Kernel Entrypoints & MMIO/DMA Wrapper.
//
// Strong exported hooks (Coordinated with @):
//   - extern "C" int  tb376fc_camera_start(void)
//   - extern "C" void tb376fc_camera_will_sleep(void)
//
// Invariants:
//   - tb376fc-cam=0 (default): 100% INERT (0 MMIO, 0 rails, 0 clocks, 0 SMMU, 0 allocs).
//   - NEVER disables shared rails ldob2 or ldob4.
//   - Flash LED pmxr2230_flash@ee00 permanently locked OFF (0 mA; 0 SPMI write maps).
//   - ALL structs / DMA buffers > 2 KiB allocated dynamically via IOMallocData /
//     IOBufferMemoryDescriptor; static __DATA <= +512 B.
//   - 0 FP/SIMD, 0 dc zva, 0 __mod_init_func, 0 WC-unsafe builtins, IOLog <= 220 B.

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <kern/clock.h>
#include <kern/task.h>
#include <kern/thread.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSMetaClass.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>

#include "Tb376fcCamera.h"

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
extern uint32_t tb376fc_cam_last_fail_step(void);
extern uint32_t tb376fc_cam_last_fail_reg(void);
extern kern_return_t kernel_thread_start(void (*continuation)(void *, wait_result_t), void *parameter, thread_t *new_thread);
extern void thread_deallocate(thread_t thread);
void tb376fc_camera_static_init(void) __asm__("__GLOBAL__sub_I_Tb376fcCameraXnu.cpp");
extern volatile uint32_t tb376fc_pwr_standby_active __attribute__((weak_import));
int tb376fc_e2e_emit_line(const char *buf, size_t len);
__attribute__((weak))
int tb376fc_e2e_emit_line(const char *buf, size_t len) {
    (void)buf;
    (void)len;
    return 0;
}
}

extern "C" {
volatile int      tb376fc_cam_status    = TB376FC_CAM_ERR_DISABLED;
volatile uint32_t tb376fc_cam_mode      = 0U;
volatile uint32_t tb376fc_cam_rear_id   = 0U;
volatile uint32_t tb376fc_cam_front_id  = 0U;
volatile uint32_t tb376fc_cam_front_src = 0U;
volatile int32_t  tb376fc_cam_smmu_cb   = -1;
volatile uint32_t tb376fc_cam_tpg_crc32 = 0U;
volatile uint32_t tb376fc_cam_audit_off = 0U;
volatile uint32_t tb376fc_cam_p2b_crc32 = 0U;
volatile uint32_t tb376fc_cam_p2b_nzpx  = 0U;
volatile uint32_t tb376fc_cam_p2b_luma  = 0U;
}

namespace {

uint32_t gCamStartOnce      = 0U;
uint32_t gCamEverActivated  = 0U;
uint32_t gCamInFlight       = 0U;
uint32_t gCamWorkerRunning  = 0U;
uint32_t gCamSleepRequested = 0U;
uint32_t gCamSleepCleaned   = 0U;
uint32_t gCamMetaInitDone   = 0U;
uint32_t gCamSleepEpoch     = 0U;

struct XnuCamServiceRt;
XnuCamServiceRt *gCamRt = nullptr;

void camXnuCopy(void *dst, const void *src, size_t len) {
    if (!dst || !src || len == 0U) {
        return;
    }
    volatile uint8_t *d = static_cast<volatile uint8_t *>(dst);
    const volatile uint8_t *s = static_cast<const volatile uint8_t *>(src);
    for (size_t i = 0U; i < len; ++i) {
        d[i] = s[i];
    }
}

constexpr uint64_t kCamTlmmSafeMapSize = UINT64_C(0x0004c000); /* 0x0f100000..0x0f14c000 (GPIOs 0..75) */
constexpr uint64_t kCamTsensBankBytes  = UINT64_C(0x00004000); /* 4 controllers x 4 KiB */
constexpr uint64_t kCamDmaPhysMask     = UINT64_C(0x0000000ffffff000); /* 36-bit PA, 4K aligned */
constexpr uint32_t kCamMaxMmioWindows  = 16U;

struct XnuMmioWin {
    IODeviceMemory *mem;
    IOMemoryMap    *map;
    uint64_t        phys;
    uint64_t        bytes;
    uintptr_t       virt;
};

struct XnuCamCtx {
    XnuMmioWin          wins[kCamMaxMmioWindows];
    uint32_t            winCount;
    Tb376fcCamRailState rails;
};

struct XnuDmaBuf {
    IOBufferMemoryDescriptor *desc;
    uint8_t                  *virt;
    uint64_t                  phys;
    size_t                    bytes;
};

bool mapMmioWin(XnuCamCtx *ctx, uint64_t phys, uint64_t bytes) {
    if (!ctx || ctx->winCount >= kCamMaxMmioWindows || bytes == 0ULL) {
        return false;
    }
    if (tb376fc_cam_is_forbidden_pa(phys, bytes)) {
        return false;
    }
    XnuMmioWin *w = &ctx->wins[ctx->winCount];
    tb376fc_cam_zero_volatile(w, sizeof(*w));
    w->mem = IODeviceMemory::withRange(
        static_cast<IOPhysicalAddress>(phys),
        static_cast<IOPhysicalLength>(bytes));
    if (!w->mem) {
        return false;
    }
    w->map = w->mem->map(kIOMapAnywhere | kIOMapInhibitCache);
    if (!w->map || !w->map->getVirtualAddress() || w->map->getLength() < bytes) {
        OSSafeReleaseNULL(w->map);
        OSSafeReleaseNULL(w->mem);
        return false;
    }
    w->phys  = phys;
    w->bytes = bytes;
    w->virt  = static_cast<uintptr_t>(w->map->getVirtualAddress());
    ctx->winCount += 1U;
    return true;
}

void unmapAllWins(XnuCamCtx *ctx) {
    if (!ctx) {
        return;
    }
    for (uint32_t i = 0U; i < ctx->winCount; ++i) {
        ctx->wins[i].virt  = 0U;
        ctx->wins[i].phys  = 0ULL;
        ctx->wins[i].bytes = 0ULL;
        OSSafeReleaseNULL(ctx->wins[i].map);
        OSSafeReleaseNULL(ctx->wins[i].mem);
    }
    ctx->winCount = 0U;
}

bool findMmioAddr(const XnuCamCtx *ctx, uint64_t pa, uintptr_t *outVa) {
    if (!ctx || !outVa || (pa & 3ULL) != 0ULL || tb376fc_cam_is_forbidden_pa(pa, 4ULL)) {
        return false;
    }
    for (uint32_t i = 0U; i < ctx->winCount; ++i) {
        const XnuMmioWin *w = &ctx->wins[i];
        if (w->virt != 0U && pa >= w->phys && (pa - w->phys) <= (w->bytes - 4ULL)) {
            *outVa = w->virt + static_cast<uintptr_t>(pa - w->phys);
            return true;
        }
    }
    return false;
}

int xnuRead32(void *raw, uint64_t pa, uint32_t *outVal) {
    const XnuCamCtx *ctx = static_cast<const XnuCamCtx *>(raw);
    uintptr_t va = 0U;
    if (!outVal || !findMmioAddr(ctx, pa, &va)) {
        return -1;
    }
    *outVal = *reinterpret_cast<volatile const uint32_t *>(va);
    return 0;
}

int xnuWrite32(void *raw, uint64_t pa, uint32_t val) {
    const XnuCamCtx *ctx = static_cast<const XnuCamCtx *>(raw);
    uintptr_t va = 0U;
    if (!findMmioAddr(ctx, pa, &va)) {
        return -1;
    }
    *reinterpret_cast<volatile uint32_t *>(va) = val;
    return 0;
}

void xnuBarrier(void *) {
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

void xnuUdelay(void *, uint32_t us) {
    if (us > 0U) {
        IODelay(us);
    }
}

void xnuMsleep(void *, uint32_t ms) {
    if (ms > 0U) {
        IOSleep(ms);
    }
}

uint64_t xnuNowNs(void *) {
    uint64_t ns = 0ULL;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}

void xnuCacheCleanInval(void *, void *va, size_t len) {
    if (!va || len == 0U) {
        return;
    }
#if defined(__arm64__) || defined(__aarch64__)
    uint64_t ctr = 0ULL;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    uintptr_t line = static_cast<uintptr_t>(4U) << ((ctr >> 16) & 15U);
    if (line < 4U || line > 4096U) {
        line = 64U;
    }
    uintptr_t addr = reinterpret_cast<uintptr_t>(va) & ~(line - 1U);
    const uintptr_t end = reinterpret_cast<uintptr_t>(va) + len;
    __asm__ volatile("dsb sy" ::: "memory");
    for (; addr < end; addr += line) {
        __asm__ volatile("dc civac, %0" :: "r"(addr) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

/* Pure invalidate (dc ivac) for DMA-completed RX buffers: NEVER writes back stale dirty CPU lines
 * over freshly DMA'd RAW10 frames! Caller ensures ring was PoC-cleaned once at stream_open and
 * address/length are cacheline-aligned (16 KiB base, 256 B frame multiple). */
void xnuCacheInvalOnly(void *, void *va, size_t len) {
    if (!va || len == 0U) {
        return;
    }
#if defined(__arm64__) || defined(__aarch64__)
    uint64_t ctr = 0ULL;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    uintptr_t line = static_cast<uintptr_t>(4U) << ((ctr >> 16) & 15U);
    if (line < 4U || line > 4096U) {
        line = 64U;
    }
    uintptr_t addr = reinterpret_cast<uintptr_t>(va) & ~(line - 1U);
    const uintptr_t end = reinterpret_cast<uintptr_t>(va) + len;
    __asm__ volatile("dsb sy" ::: "memory");
    for (; addr < end; addr += line) {
        __asm__ volatile("dc ivac, %0" :: "r"(addr) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

bool xnuSleepRequested(void *) {
    return __atomic_load_n(&gCamSleepRequested, __ATOMIC_ACQUIRE) != 0U;
}

void xnuCheckpointP1A(void *, uint32_t step, uint32_t val) {
    IOLog("[tb376fc-cam] P1A step=%u v=0x%x\n",
          static_cast<unsigned>(step),
          static_cast<unsigned>(val));
    IOSleep(TB376FC_CAM_P1A_CHECKPOINT_FLUSH_MS);
}

void xnuCheckpointP2A(void *, uint32_t step, uint32_t val) {
    IOLog("[tb376fc-cam] P2A step=%u v=0x%x\n",
          static_cast<unsigned>(step),
          static_cast<unsigned>(val));
    IOSleep(TB376FC_CAM_CHECKPOINT_FLUSH_MS);
}

void xnuCheckpointP2B(void *, uint32_t step, uint32_t val) {
    IOLog("[tb376fc-cam] P2B step=%u v=0x%x\n",
          static_cast<unsigned>(step),
          static_cast<unsigned>(val));
    IOSleep(TB376FC_CAM_P2B_CHECKPOINT_FLUSH_MS);
}

void xnuCheckpointP2BR(void *, uint32_t step, uint32_t val) {
    IOLog("[tb376fc-cam] P2BR step=%u v=0x%x\n",
          static_cast<unsigned>(step),
          static_cast<unsigned>(val));
    IOSleep(TB376FC_CAM_P2B_CHECKPOINT_FLUSH_MS);
}

void buildHwOps(
    XnuCamCtx *ctx,
    void (*checkpointFn)(void *, uint32_t, uint32_t),
    Tb376fcCamHwOps *ops) {
    tb376fc_cam_zero_volatile(ops, sizeof(*ops));
    ops->ctx             = ctx;
    ops->read32          = xnuRead32;
    ops->write32         = xnuWrite32;
    ops->barrier         = xnuBarrier;
    ops->udelay          = xnuUdelay;
    ops->msleep          = xnuMsleep;
    ops->now_ns          = xnuNowNs;
    ops->cache_clean     = xnuCacheCleanInval;
    ops->cache_inval     = xnuCacheInvalOnly;
    ops->sleep_requested = xnuSleepRequested;
    ops->checkpoint      = checkpointFn;
}

bool allocContiguousDma(size_t bytes, XnuDmaBuf *out) {
    if (!out || bytes == 0U) {
        return false;
    }
    tb376fc_cam_zero_volatile(out, sizeof(*out));
    const IOOptionBits opts =
        static_cast<IOOptionBits>(kIODirectionInOut) |
        static_cast<IOOptionBits>(kIOMemoryMapperNone) |
        static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous);
    IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, opts, static_cast<mach_vm_size_t>(bytes), kCamDmaPhysMask);
    if (!desc) {
        return false;
    }
    if (desc->prepare() != kIOReturnSuccess) {
        desc->release();
        return false;
    }
    IOByteCount segLen = 0;
    const addr64_t phys = desc->getPhysicalSegment(0, &segLen, kIOMemoryMapperNone);
    uint8_t *virt = static_cast<uint8_t *>(desc->getBytesNoCopy());
    if (!phys || (phys & 0xfffULL) != 0ULL || segLen < bytes || !virt ||
        tb376fc_cam_is_forbidden_pa(static_cast<uint64_t>(phys), static_cast<uint64_t>(bytes))) {
        (void)desc->complete();
        desc->release();
        return false;
    }
    tb376fc_cam_zero_volatile(virt, bytes);
    xnuCacheCleanInval(nullptr, virt, bytes);
    out->desc  = desc;
    out->virt  = virt;
    out->phys  = static_cast<uint64_t>(phys);
    out->bytes = bytes;
    return true;
}

void freeContiguousDma(XnuDmaBuf *buf) {
    if (!buf) {
        return;
    }
    if (buf->desc) {
        (void)buf->desc->complete();
        buf->desc->release();
        buf->desc = nullptr;
    }
    buf->virt  = nullptr;
    buf->phys  = 0ULL;
    buf->bytes = 0U;
}

bool allocScatterGatherDma(
    size_t bytes,
    XnuDmaBuf *outBuf,
    uint64_t **outPagePas,
    size_t *outNumPages) {
    if (!outBuf || !outPagePas || !outNumPages || bytes == 0U || (bytes & 0xfffU) != 0U) {
        return false;
    }
    tb376fc_cam_zero_volatile(outBuf, sizeof(*outBuf));
    *outPagePas  = nullptr;
    *outNumPages = 0U;

    const size_t numPages = bytes >> 12;
    uint64_t *pagePas = static_cast<uint64_t *>(IOMallocData(numPages * sizeof(uint64_t)));
    if (!pagePas) {
        return false;
    }
    tb376fc_cam_zero_volatile(pagePas, numPages * sizeof(uint64_t));

    const IOOptionBits opts =
        static_cast<IOOptionBits>(kIODirectionInOut) |
        static_cast<IOOptionBits>(kIOMemoryKernelUserShared) |
        static_cast<IOOptionBits>(kIOMemoryMapperNone);
    IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, opts, static_cast<mach_vm_size_t>(bytes), kCamDmaPhysMask);
    if (!desc) {
        IOFreeData(pagePas, numPages * sizeof(uint64_t));
        return false;
    }
    if (desc->prepare() != kIOReturnSuccess) {
        desc->release();
        IOFreeData(pagePas, numPages * sizeof(uint64_t));
        return false;
    }
    uint8_t *virt = static_cast<uint8_t *>(desc->getBytesNoCopy());
    if (!virt) {
        (void)desc->complete();
        desc->release();
        IOFreeData(pagePas, numPages * sizeof(uint64_t));
        return false;
    }

    size_t pageIdx = 0U;
    IOByteCount offset = 0;
    while (offset < static_cast<IOByteCount>(bytes) && pageIdx < numPages) {
        IOByteCount segLen = 0;
        const addr64_t segPhys = desc->getPhysicalSegment(offset, &segLen, kIOMemoryMapperNone);
        if (!segPhys || segLen < 4096U || (segPhys & 0xfffULL) != 0ULL || (segLen & 0xfffU) != 0U) {
            (void)desc->complete();
            desc->release();
            IOFreeData(pagePas, numPages * sizeof(uint64_t));
            return false;
        }
        const size_t segPages = static_cast<size_t>(segLen >> 12);
        for (size_t k = 0U; k < segPages && pageIdx < numPages; ++k) {
            const uint64_t pa = static_cast<uint64_t>(segPhys) + (static_cast<uint64_t>(k) * 4096ULL);
            if (tb376fc_cam_is_forbidden_pa(pa, 4096ULL)) {
                (void)desc->complete();
                desc->release();
                IOFreeData(pagePas, numPages * sizeof(uint64_t));
                return false;
            }
            pagePas[pageIdx++] = pa;
        }
        offset += segLen;
    }
    if (pageIdx != numPages) {
        (void)desc->complete();
        desc->release();
        IOFreeData(pagePas, numPages * sizeof(uint64_t));
        return false;
    }

    /* Core Phase 2B zeros & PoC-cleans the active frame window before SMMU/DMA; skip duplicate 9.5 MiB pass here */
    outBuf->desc  = desc;
    outBuf->virt  = virt;
    outBuf->phys  = pagePas[0];
    outBuf->bytes = bytes;
    *outPagePas   = pagePas;
    *outNumPages  = numPages;
    return true;
}

bool mapCommonWindows(XnuCamCtx *ctx) {
    return mapMmioWin(ctx, TB376FC_CAM_RPMH_RSC_BASE,    TB376FC_CAM_RPMH_RSC_SIZE) &&
           mapMmioWin(ctx, TB376FC_CAM_TSENS0_SROT_BASE, kCamTsensBankBytes) &&
           mapMmioWin(ctx, TB376FC_CAM_TSENS0_TM_BASE,   kCamTsensBankBytes) &&
           mapMmioWin(ctx, TB376FC_CAM_GCC_CAM_WIN_BASE, TB376FC_CAM_GCC_CAM_WIN_SIZE) &&
           mapMmioWin(ctx, TB376FC_CAM_GCC_MCLK_WIN_BASE, TB376FC_CAM_GCC_MCLK_WIN_SIZE) &&
           mapMmioWin(ctx, TB376FC_CAM_MCLKCC_BASE,      TB376FC_CAM_MCLKCC_SIZE) &&
           mapMmioWin(ctx, TB376FC_CAM_CAMCC_BASE,       TB376FC_CAM_CAMCC_SIZE) &&
           mapMmioWin(ctx, TB376FC_CAM_TLMM_SAFE_BASE,   kCamTlmmSafeMapSize);
}

int runPhase1AsyncWork(XnuCamCtx *ctx, const Tb376fcCamHwOps *ops) {
    int rc = TB376FC_CAM_ERR_MMIO;
    Tb376fcCamPhase1Result *res = static_cast<Tb376fcCamPhase1Result *>(
        IOMallocData(sizeof(Tb376fcCamPhase1Result)));
    xnuCheckpointP1A(nullptr, 0U, 0U);
    if (!res) {
        rc = TB376FC_CAM_ERR_NOMEM;
    } else if (mapCommonWindows(ctx) &&
               mapMmioWin(ctx, TB376FC_CAM_CCI0_BASE, TB376FC_CAM_CCI0_SIZE)) {
        tb376fc_cam_zero_volatile(res, sizeof(*res));
        rc = tb376fc_cam_run_phase1_probe(ops, &ctx->rails, res);
        tb376fc_cam_rear_id   = res->rear_chip_id;
        tb376fc_cam_front_id  = res->front_chip_id;
        tb376fc_cam_front_src = static_cast<uint32_t>(res->front_source);
        tb376fc_cam_audit_off = res->shutdown.all_off ? 1U : 0U;
        IOLog("[tb376fc-cam] P1A rc=%d rear=0x%04x(%u) front=0x%04x(%u,src=%u) "
              "t=%d off=%u gdsc=0x%x\n",
              rc,
              static_cast<unsigned>(res->rear_chip_id),
              res->rear_found ? 1U : 0U,
              static_cast<unsigned>(res->front_chip_id),
              res->front_found ? 1U : 0U,
              static_cast<unsigned>(res->front_source),
              static_cast<int>(res->peak_temp_dc),
              res->shutdown.all_off ? 1U : 0U,
              static_cast<unsigned>(res->shutdown.gdscr_rb));
        IOLog("[tb376fc-cam] P1A-aud g=%u%u%u%u m=(0x%x,0x%x) c=%u r=%u cfg=0x%x rpmh=0x%x stp=%u reg=0x%x\n",
              res->shutdown.gpio74_low ? 1U : 0U,
              res->shutdown.gpio59_low ? 1U : 0U,
              res->shutdown.gpio28_low ? 1U : 0U,
              res->shutdown.gpio3_low ? 1U : 0U,
              static_cast<unsigned>(res->shutdown.mclk0_cbcr_rb),
              static_cast<unsigned>(res->shutdown.mclk1_cbcr_rb),
              res->shutdown.gdsc_collapsed ? 1U : 0U,
              res->shutdown.dedicated_rails_off ? 1U : 0U,
              static_cast<unsigned>(res->shutdown.cfg_gdscr_rb),
              static_cast<unsigned>(tb376fc_cam_last_rpmh_diag()),
              static_cast<unsigned>(tb376fc_cam_last_fail_step()),
              static_cast<unsigned>(tb376fc_cam_last_fail_reg()));
    } else {
        IOLog("[tb376fc-cam] P1A mmio map failed\n");
    }
    if (res) {
        IOFreeData(res, sizeof(Tb376fcCamPhase1Result));
    }
    return rc;
}

int runPhase2AWork(XnuCamCtx *ctx, const Tb376fcCamHwOps *ops) {
    int rc = TB376FC_CAM_ERR_MMIO;
    Tb376fcCamPhase2AResult *res = static_cast<Tb376fcCamPhase2AResult *>(
        IOMallocData(sizeof(Tb376fcCamPhase2AResult)));
    XnuDmaBuf ptPool;
    XnuDmaBuf dmaBuf;
    tb376fc_cam_zero_volatile(&ptPool, sizeof(ptPool));
    tb376fc_cam_zero_volatile(&dmaBuf, sizeof(dmaBuf));
    xnuCheckpointP2A(nullptr, 0U, TB376FC_CAM_TPG_ALLOC_BYTES);
    if (!res) {
        rc = TB376FC_CAM_ERR_NOMEM;
    } else if (!allocContiguousDma(TB376FC_CAM_SMMU_PT_POOL_BYTES, &ptPool) ||
               !allocContiguousDma(TB376FC_CAM_TPG_ALLOC_BYTES, &dmaBuf)) {
        rc = TB376FC_CAM_ERR_NOMEM;
        IOLog("[tb376fc-cam] P2A dma alloc failed\n");
    } else if (mapCommonWindows(ctx) &&
               mapMmioWin(ctx, TB376FC_CAM_CRM_BASE,       TB376FC_CAM_CRM_SIZE) &&
               mapMmioWin(ctx, TB376FC_CAM_CPAS_TOP_BASE,  TB376FC_CAM_CPAS_TOP_SIZE) &&
               mapMmioWin(ctx, TB376FC_CAM_TPG13_BASE,     TB376FC_CAM_TPG13_SIZE) &&
               mapMmioWin(ctx, TB376FC_CAM_IFELITE0_BASE,  TB376FC_CAM_IFELITE0_SIZE) &&
               mapMmioWin(ctx, TB376FC_CAM_APPS_SMMU_BASE, TB376FC_CAM_APPS_SMMU_SIZE)) {
        tb376fc_cam_zero_volatile(res, sizeof(*res));
        rc = tb376fc_cam_run_phase2a_tpg(
            ops, &ctx->rails,
            ptPool.virt, ptPool.phys, ptPool.bytes,
            dmaBuf.virt, dmaBuf.phys, dmaBuf.bytes,
            res);
        tb376fc_cam_smmu_cb   = res->smmu.cb_index;
        tb376fc_cam_tpg_crc32 = res->frame.crc32;
        tb376fc_cam_audit_off = res->shutdown.all_off ? 1U : 0U;
        IOLog("[tb376fc-cam] P2A rc=%d cb=%d smr=%d fsr=0x%x crc=0x%08x "
              "nz=%u t=%d off=%u\n",
              rc,
              static_cast<int>(res->smmu.cb_index),
              static_cast<int>(res->smmu.smr_slot),
              static_cast<unsigned>(res->smmu.cb_fsr),
              static_cast<unsigned>(res->frame.crc32),
              static_cast<unsigned>(res->frame.nonzero_bytes),
              static_cast<int>(res->peak_temp_dc),
              res->shutdown.all_off ? 1U : 0U);
        IOLog("[tb376fc-cam] P2A-ver tpg=0x%x csid=0x%x vfe=0x%x wm0=0x%x stp=%u reg=0x%x\n",
              static_cast<unsigned>(res->tpg_hw_ver),
              static_cast<unsigned>(res->csid_hw_ver),
              static_cast<unsigned>(res->vfe_hw_ver),
              static_cast<unsigned>(res->wm0_addr_status),
              static_cast<unsigned>(tb376fc_cam_last_fail_step()),
              static_cast<unsigned>(tb376fc_cam_last_fail_reg()));
        IOLog("[tb376fc-cam] P2A-clk crm=(0x%x,0x%x) rcgr=(0x%x,0x%x)\n",
              static_cast<unsigned>(res->crm_en_rb),
              static_cast<unsigned>(res->crm_ol_rb),
              static_cast<unsigned>(res->cphy_rcgr_rb),
              static_cast<unsigned>(res->camnoc_rcgr_rb));
        if (rc != TB376FC_CAM_OK) {
            IOLog("[tb376fc-cam] P2A-dbg tpg=0x%x rx=0x%x rdi=0x%x bd=0x%x bus=0x%x "
                  "cfg=0x%x adr=0x%x st0=0x%x cur=0x%x ff=0x%x\n",
                  static_cast<unsigned>(res->tpg_irq_status),
                  static_cast<unsigned>(res->csid_rx_irq),
                  static_cast<unsigned>(res->csid_rdi0_irq),
                  static_cast<unsigned>(res->csid_buf_done_irq),
                  static_cast<unsigned>(res->vfe_bus_irq0),
                  static_cast<unsigned>(res->wm0_cfg_rb),
                  static_cast<unsigned>(res->wm0_addr_rb),
                  static_cast<unsigned>(res->wm0_addr_status),
                  static_cast<unsigned>(res->wm0_cur_addr),
                  static_cast<unsigned>(res->wm0_fifo_cnt));
        }
    } else {
        IOLog("[tb376fc-cam] P2A mmio map failed\n");
    }
    freeContiguousDma(&dmaBuf);
    freeContiguousDma(&ptPool);
    if (res) {
        IOFreeData(res, sizeof(Tb376fcCamPhase2AResult));
    }
    return rc;
}

int runPhase2BWork(XnuCamCtx *ctx, const Tb376fcCamHwOps *ops, bool enableColorBar) {
    int rc = TB376FC_CAM_ERR_MMIO;
    Tb376fcCamPhase2BResult *res = static_cast<Tb376fcCamPhase2BResult *>(
        IOMallocData(sizeof(Tb376fcCamPhase2BResult)));
    XnuDmaBuf ptPool;
    XnuDmaBuf dmaBuf;
    uint64_t *dmaPagePas = nullptr;
    size_t dmaNumPages = 0U;
    tb376fc_cam_zero_volatile(&ptPool, sizeof(ptPool));
    tb376fc_cam_zero_volatile(&dmaBuf, sizeof(dmaBuf));
    xnuCheckpointP2B(nullptr, 0U, enableColorBar ? 1U : 0U);
    if (!res) {
        rc = TB376FC_CAM_ERR_NOMEM;
    } else if (!allocContiguousDma(TB376FC_CAM_SMMU_PT_POOL_BYTES, &ptPool) ||
               !allocScatterGatherDma(TB376FC_CAM_GC08A8_ALLOC_BYTES, &dmaBuf, &dmaPagePas, &dmaNumPages)) {
        rc = TB376FC_CAM_ERR_NOMEM;
        IOLog("[tb376fc-cam] P2B dma alloc failed\n");
    } else if (mapCommonWindows(ctx) &&
               mapMmioWin(ctx, TB376FC_CAM_CCI0_BASE,      TB376FC_CAM_CCI0_SIZE) &&
               mapMmioWin(ctx, TB376FC_CAM_CRM_BASE,       TB376FC_CAM_CRM_SIZE) &&
               mapMmioWin(ctx, TB376FC_CAM_CPAS_TOP_BASE,  TB376FC_CAM_CPAS_TOP_SIZE) &&
               mapMmioWin(ctx, TB376FC_CAM_CSIPHY0_BASE,   TB376FC_CAM_CSIPHY0_SIZE) &&
               mapMmioWin(ctx, TB376FC_CAM_IFELITE0_BASE,  TB376FC_CAM_IFELITE0_SIZE) &&
               mapMmioWin(ctx, TB376FC_CAM_APPS_SMMU_BASE, TB376FC_CAM_APPS_SMMU_SIZE)) {
        tb376fc_cam_zero_volatile(res, sizeof(*res));
        rc = tb376fc_cam_run_phase2b_gc08a8(
            ops, &ctx->rails,
            ptPool.virt, ptPool.phys, ptPool.bytes,
            dmaBuf.virt, dmaBuf.phys, dmaPagePas, dmaBuf.bytes,
            enableColorBar, res);
        tb376fc_cam_front_id  = res->sensor_chip_id;
        tb376fc_cam_front_src = (res->sensor_chip_id == TB376FC_CAM_FRONT_GC08A8_ID_EXP)
                                        ? static_cast<uint32_t>(TB376FC_CAM_FRONT_GC08A8)
                                        : 0U;
        tb376fc_cam_smmu_cb   = res->smmu.cb_index;
        tb376fc_cam_p2b_crc32 = res->frame.crc32;
        tb376fc_cam_p2b_nzpx  = res->frame.nonzero_pixels;
        tb376fc_cam_p2b_luma  = (static_cast<uint32_t>(res->frame.min_luma) << 20) |
                                    (static_cast<uint32_t>(res->frame.mean_luma) << 10) |
                                    static_cast<uint32_t>(res->frame.max_luma);
        tb376fc_cam_audit_off = res->shutdown.all_off ? 1U : 0U;
        IOLog("[tb376fc-cam] P2B rc=%d id=0x%04x cbar=%u cb=%d fsr=0x%x crc=0x%08x nzpx=%u off=%u\n",
              rc,
              static_cast<unsigned>(res->sensor_chip_id),
              enableColorBar ? 1U : 0U,
              static_cast<int>(res->smmu.cb_index),
              static_cast<unsigned>(res->smmu.cb_fsr),
              static_cast<unsigned>(res->frame.crc32),
              static_cast<unsigned>(res->frame.nonzero_pixels),
              res->shutdown.all_off ? 1U : 0U);
        IOLog("[tb376fc-cam] P2B-px luma=(%u/%u/%u) phy=(0x%x,0x%x,0x%x) irq=(0x%x,0x%x,0x%x,0x%x) wm0=0x%x stp=%u reg=0x%x i2c=%u\n",
              static_cast<unsigned>(res->frame.min_luma),
              static_cast<unsigned>(res->frame.mean_luma),
              static_cast<unsigned>(res->frame.max_luma),
              static_cast<unsigned>(res->csiphy_status[0]),
              static_cast<unsigned>(res->csiphy_status[1]),
              static_cast<unsigned>(res->csiphy_status[2]),
              static_cast<unsigned>(res->csid_rx_irq),
              static_cast<unsigned>(res->csid_rdi0_irq),
              static_cast<unsigned>(res->csid_buf_done_irq),
              static_cast<unsigned>(res->vfe_irq0),
              static_cast<unsigned>(res->wm0_addr_status),
              static_cast<unsigned>(tb376fc_cam_last_fail_step()),
              static_cast<unsigned>(tb376fc_cam_last_fail_reg()),
              static_cast<unsigned>(res->i2c_writes_sent));
        IOLog("[tb376fc-cam] P2B-clk crm=(0x%x,0x%x) rcgr=(0x%x,0x%x) csid=0x%x vfe=0x%x\n",
              static_cast<unsigned>(res->crm_en_rb),
              static_cast<unsigned>(res->crm_ol_rb),
              static_cast<unsigned>(res->cphy_rcgr_rb),
              static_cast<unsigned>(res->camnoc_rcgr_rb),
              static_cast<unsigned>(res->csid_hw_ver),
              static_cast<unsigned>(res->vfe_hw_ver));
    } else {
        IOLog("[tb376fc-cam] P2B mmio map failed\n");
    }
    if (dmaPagePas) {
        IOFreeData(dmaPagePas, dmaNumPages * sizeof(uint64_t));
    }
    freeContiguousDma(&dmaBuf);
    freeContiguousDma(&ptPool);
    if (res) {
        IOFreeData(res, sizeof(Tb376fcCamPhase2BResult));
    }
    return rc;
}

int runPhase2BRearWork(XnuCamCtx *ctx, const Tb376fcCamHwOps *ops, bool enableColorBar) {
    int rc = TB376FC_CAM_ERR_MMIO;
    Tb376fcCamPhase2BResult *res = static_cast<Tb376fcCamPhase2BResult *>(
        IOMallocData(sizeof(Tb376fcCamPhase2BResult)));
    XnuDmaBuf ptPool;
    XnuDmaBuf dmaBuf;
    uint64_t *dmaPagePas = nullptr;
    size_t dmaNumPages = 0U;
    tb376fc_cam_zero_volatile(&ptPool, sizeof(ptPool));
    tb376fc_cam_zero_volatile(&dmaBuf, sizeof(dmaBuf));
    xnuCheckpointP2BR(nullptr, 0U, enableColorBar ? 1U : 0U);
    if (!res) {
        rc = TB376FC_CAM_ERR_NOMEM;
    } else if (!allocContiguousDma(TB376FC_CAM_SMMU_PT_POOL_BYTES, &ptPool) ||
               !allocScatterGatherDma(TB376FC_CAM_OV13B10_ALLOC_BYTES, &dmaBuf, &dmaPagePas, &dmaNumPages)) {
        rc = TB376FC_CAM_ERR_NOMEM;
        IOLog("[tb376fc-cam] P2BR dma alloc failed\n");
    } else if (mapCommonWindows(ctx) &&
               mapMmioWin(ctx, TB376FC_CAM_CCI0_BASE,      TB376FC_CAM_CCI0_SIZE) &&
               mapMmioWin(ctx, TB376FC_CAM_CRM_BASE,       TB376FC_CAM_CRM_SIZE) &&
               mapMmioWin(ctx, TB376FC_CAM_CPAS_TOP_BASE,  TB376FC_CAM_CPAS_TOP_SIZE) &&
               mapMmioWin(ctx, TB376FC_CAM_CSIPHY3_BASE,   TB376FC_CAM_CSIPHY3_SIZE) &&
               mapMmioWin(ctx, TB376FC_CAM_IFELITE0_BASE,  TB376FC_CAM_IFELITE0_SIZE) &&
               mapMmioWin(ctx, TB376FC_CAM_APPS_SMMU_BASE, TB376FC_CAM_APPS_SMMU_SIZE)) {
        tb376fc_cam_zero_volatile(res, sizeof(*res));
        rc = tb376fc_cam_run_phase2b_ov13b10(
            ops, &ctx->rails,
            ptPool.virt, ptPool.phys, ptPool.bytes,
            dmaBuf.virt, dmaBuf.phys, dmaPagePas, dmaBuf.bytes,
            enableColorBar, res);
        tb376fc_cam_rear_id   = res->sensor_chip_id;
        tb376fc_cam_smmu_cb   = res->smmu.cb_index;
        tb376fc_cam_p2b_crc32 = res->frame.crc32;
        tb376fc_cam_p2b_nzpx  = res->frame.nonzero_pixels;
        tb376fc_cam_p2b_luma  = (static_cast<uint32_t>(res->frame.min_luma) << 20) |
                                    (static_cast<uint32_t>(res->frame.mean_luma) << 10) |
                                    static_cast<uint32_t>(res->frame.max_luma);
        tb376fc_cam_audit_off = res->shutdown.all_off ? 1U : 0U;
        IOLog("[tb376fc-cam] P2BR rc=%d id=0x%04x cbar=%u cb=%d fsr=0x%x crc=0x%08x nzpx=%u off=%u\n",
              rc,
              static_cast<unsigned>(res->sensor_chip_id),
              enableColorBar ? 1U : 0U,
              static_cast<int>(res->smmu.cb_index),
              static_cast<unsigned>(res->smmu.cb_fsr),
              static_cast<unsigned>(res->frame.crc32),
              static_cast<unsigned>(res->frame.nonzero_pixels),
              res->shutdown.all_off ? 1U : 0U);
        IOLog("[tb376fc-cam] P2BR-px luma=(%u/%u/%u) phy=(0x%x,0x%x,0x%x) irq=(0x%x,0x%x,0x%x,0x%x) wm0=0x%x stp=%u reg=0x%x i2c=%u\n",
              static_cast<unsigned>(res->frame.min_luma),
              static_cast<unsigned>(res->frame.mean_luma),
              static_cast<unsigned>(res->frame.max_luma),
              static_cast<unsigned>(res->csiphy_status[0]),
              static_cast<unsigned>(res->csiphy_status[1]),
              static_cast<unsigned>(res->csiphy_status[2]),
              static_cast<unsigned>(res->csid_rx_irq),
              static_cast<unsigned>(res->csid_rdi0_irq),
              static_cast<unsigned>(res->csid_buf_done_irq),
              static_cast<unsigned>(res->vfe_irq0),
              static_cast<unsigned>(res->wm0_addr_status),
              static_cast<unsigned>(tb376fc_cam_last_fail_step()),
              static_cast<unsigned>(tb376fc_cam_last_fail_reg()),
              static_cast<unsigned>(res->i2c_writes_sent));
        IOLog("[tb376fc-cam] P2BR-clk crm=(0x%x,0x%x) rcgr=(0x%x,0x%x) csid=0x%x vfe=0x%x fm=(0x%x,0x%x) wma=(0x%x,0x%x) sr=0x%x ms=%u\n",
              static_cast<unsigned>(res->crm_en_rb),
              static_cast<unsigned>(res->crm_ol_rb),
              static_cast<unsigned>(res->cphy_rcgr_rb),
              static_cast<unsigned>(res->camnoc_rcgr_rb),
              static_cast<unsigned>(res->csid_hw_ver),
              static_cast<unsigned>(res->vfe_hw_ver),
              static_cast<unsigned>(res->rdi0_fmt_meas1),
              static_cast<unsigned>(res->rdi0_fmt_meas2),
              static_cast<unsigned>(res->vfe_bus_viol),
              static_cast<unsigned>(res->wm0_cur_addr),
              static_cast<unsigned>(res->sensor_ctrl_rb),
              static_cast<unsigned>(res->dma_poll_ms));
    } else {
        IOLog("[tb376fc-cam] P2BR mmio map failed\n");
    }
    if (dmaPagePas) {
        IOFreeData(dmaPagePas, dmaNumPages * sizeof(uint64_t));
    }
    freeContiguousDma(&dmaBuf);
    freeContiguousDma(&ptPool);
    if (res) {
        IOFreeData(res, sizeof(Tb376fcCamPhase2BResult));
    }
    return rc;
}

const char *asyncModeTag(Tb376fcCamBootMode mode) {
    if (mode == TB376FC_CAM_MODE_PHASE1_ASYNC) {
        return "P1A";
    }
    if (mode == TB376FC_CAM_MODE_PHASE2B) {
        return "P2B";
    }
    if (mode == TB376FC_CAM_MODE_PHASE2B_REAR) {
        return "P2BR";
    }
    if (mode == TB376FC_CAM_MODE_RING_SELFTEST) {
        return "RING";
    }
    return "P2A";
}

bool mapStreamWindowsForSlot(XnuCamCtx *ctx, uint32_t sensorSlot) {
    if (!mapCommonWindows(ctx) ||
        !mapMmioWin(ctx, TB376FC_CAM_CRM_BASE,       TB376FC_CAM_CRM_SIZE) ||
        !mapMmioWin(ctx, TB376FC_CAM_CPAS_TOP_BASE,  TB376FC_CAM_CPAS_TOP_SIZE) ||
        !mapMmioWin(ctx, TB376FC_CAM_IFELITE0_BASE,  TB376FC_CAM_IFELITE0_SIZE) ||
        !mapMmioWin(ctx, TB376FC_CAM_APPS_SMMU_BASE, TB376FC_CAM_APPS_SMMU_SIZE)) {
        return false;
    }
    if (sensorSlot == TB376FC_CAM_SLOT_TPG) {
        return mapMmioWin(ctx, TB376FC_CAM_TPG13_BASE, TB376FC_CAM_TPG13_SIZE);
    }
    if (!mapMmioWin(ctx, TB376FC_CAM_CCI0_BASE, TB376FC_CAM_CCI0_SIZE)) {
        return false;
    }
    if (sensorSlot == TB376FC_CAM_SLOT_REAR) {
        return mapMmioWin(ctx, TB376FC_CAM_CSIPHY3_BASE, TB376FC_CAM_CSIPHY3_SIZE);
    }
    return mapMmioWin(ctx, TB376FC_CAM_CSIPHY0_BASE, TB376FC_CAM_CSIPHY0_SIZE);
}

int runRingSelftestWork(XnuCamCtx *ctx, const Tb376fcCamHwOps *ops, uint32_t slot, uint32_t modeId, bool enableColorBar) {
    int rc = TB376FC_CAM_ERR_MMIO;
    Tb376fcCamRingSelftestResult *res = static_cast<Tb376fcCamRingSelftestResult *>(
        IOMallocData(sizeof(Tb376fcCamRingSelftestResult)));
    XnuDmaBuf ptPool;
    XnuDmaBuf ringBuf;
    uint64_t *ringPagePas = nullptr;
    size_t ringNumPages = 0U;
    tb376fc_cam_zero_volatile(&ptPool, sizeof(ptPool));
    tb376fc_cam_zero_volatile(&ringBuf, sizeof(ringBuf));

    Tb376fcCamIpcModeReq mreq;
    tb376fc_cam_zero_volatile(&mreq, sizeof(mreq));
    mreq.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
    mreq.sensor_slot = (slot <= TB376FC_CAM_SLOT_TPG) ? slot : TB376FC_CAM_SLOT_FRONT;
    mreq.mode_id     = (modeId <= TB376FC_CAM_MODE_CROP_16X9) ? modeId : TB376FC_CAM_MODE_FULL_4X3;
    mreq.fps_num     = 30U;
    mreq.flags       = enableColorBar ? TB376FC_CAM_IPC_FLAG_COLOR_BAR : 0U;

    Tb376fcCamIpcModeResp mresp;
    uint32_t ptPoolBytes = 0U;
    const int rrc = tb376fc_cam_ipc_resolve_mode(&mreq, &mresp, &ptPoolBytes);

    if (!res || rrc != TB376FC_CAM_OK) {
        rc = (!res) ? TB376FC_CAM_ERR_NOMEM : rrc;
    } else if (!allocContiguousDma(ptPoolBytes, &ptPool) ||
               !allocScatterGatherDma(mresp.ring_total_bytes, &ringBuf, &ringPagePas, &ringNumPages)) {
        rc = TB376FC_CAM_ERR_NOMEM;
        IOLog("[tb376fc-cam] RING dma alloc failed ring=%u pt=%u\n",
              static_cast<unsigned>(mresp.ring_total_bytes),
              static_cast<unsigned>(ptPoolBytes));
    } else if (mapStreamWindowsForSlot(ctx, mreq.sensor_slot)) {
        Tb376fcCamIpcOpenReq oreq;
        tb376fc_cam_zero_volatile(&oreq, sizeof(oreq));
        oreq.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        oreq.sensor_slot = mreq.sensor_slot;
        oreq.mode_id     = mreq.mode_id;
        oreq.fps_num     = mreq.fps_num;
        oreq.flags       = mreq.flags;
        rc = tb376fc_cam_run_ring_selftest(
            ops, &ctx->rails, &oreq, TB376FC_CAM_RING_SELFTEST_FRAMES,
            ptPool.virt, ptPool.phys, ptPool.bytes,
            ringBuf.virt, ringBuf.phys, ringPagePas, ringBuf.bytes,
            res);
        if (mreq.sensor_slot == TB376FC_CAM_SLOT_REAR) {
            tb376fc_cam_rear_id = res->sensor_chip_id;
        } else if (mreq.sensor_slot == TB376FC_CAM_SLOT_FRONT) {
            tb376fc_cam_front_id = res->sensor_chip_id;
            tb376fc_cam_front_src = (res->sensor_chip_id == TB376FC_CAM_FRONT_GC08A8_ID_EXP)
                ? static_cast<uint32_t>(TB376FC_CAM_FRONT_GC08A8)
                : 0U;
        }
        tb376fc_cam_smmu_cb   = res->smmu_cb;
        tb376fc_cam_p2b_crc32 = res->last_frame_crc32;
        tb376fc_cam_p2b_nzpx  = res->last_frame_nzpx;
        tb376fc_cam_p2b_luma  = (static_cast<uint32_t>(res->last_min_luma) << 20) |
                                    (static_cast<uint32_t>(res->last_mean_luma) << 10) |
                                    static_cast<uint32_t>(res->last_max_luma);
        tb376fc_cam_audit_off = res->shutdown.all_off ? 1U : 0U;
        IOLog("[tb376fc-cam] RING rc=%d slot=%u id=0x%04x f=%u/%u m=0x%x cb=%d fsr=0x%x off=%u ms=%u\n",
              rc,
              static_cast<unsigned>(res->sensor_slot),
              static_cast<unsigned>(res->sensor_chip_id),
              static_cast<unsigned>(res->frames_captured),
              static_cast<unsigned>(res->target_frames),
              static_cast<unsigned>(res->slots_written_mask),
              static_cast<int>(res->smmu_cb),
              static_cast<unsigned>(res->smmu_fsr),
              res->shutdown.all_off ? 1U : 0U,
              static_cast<unsigned>(res->elapsed_ms));
        IOLog("[tb376fc-cam] RING-px crc=(0x%08x,0x%08x) nzpx=%u luma=(%u/%u/%u) t=%d\n",
              static_cast<unsigned>(res->first_frame_crc32),
              static_cast<unsigned>(res->last_frame_crc32),
              static_cast<unsigned>(res->last_frame_nzpx),
              static_cast<unsigned>(res->last_min_luma),
              static_cast<unsigned>(res->last_mean_luma),
              static_cast<unsigned>(res->last_max_luma),
              static_cast<int>(res->peak_temp_dc));
    } else {
        IOLog("[tb376fc-cam] RING mmio map failed\n");
    }

    if (ringPagePas) {
        IOFreeData(ringPagePas, ringNumPages * sizeof(uint64_t));
    }
    freeContiguousDma(&ringBuf);
    freeContiguousDma(&ptPool);
    if (res) {
        IOFreeData(res, sizeof(Tb376fcCamRingSelftestResult));
    }
    return rc;
}

int ensureCameraServiceRegistered(void);

void camAsyncWorkerEntry(void *param, wait_result_t /*wr*/) {
    const uintptr_t packed = reinterpret_cast<uintptr_t>(param);
    const Tb376fcCamBootMode mode = tb376fc_cam_parse_boot_mode(static_cast<uint32_t>(packed & 0xffU));
    const bool enableColorBar = ((packed & 0x100U) != 0U);
    const char *tag = asyncModeTag(mode);

    /* Wait ~16 s in 100 ms interruptible slices so USB-DBG (05ac:12a8 @ t~9.5s) is connected
     * and early-boot BT/Audio/Wi-Fi Apps RSC & APPS_SMMU traffic has settled before touching HW! */
    const uint32_t slices = TB376FC_CAM_ASYNC_DELAY_MS / TB376FC_CAM_ASYNC_SLICE_MS;
    for (uint32_t s = 0U; s < slices; ++s) {
        if (__atomic_load_n(&gCamSleepRequested, __ATOMIC_ACQUIRE) != 0U) {
            tb376fc_cam_status = TB376FC_CAM_ERR_SLEEP_ABORT;
            IOLog("[tb376fc-cam] %s async sleep-abort before hw\n", tag);
            __atomic_store_n(&gCamWorkerRunning, 0U, __ATOMIC_RELEASE);
            thread_terminate(current_thread());
            return;
        }
        IOSleep(TB376FC_CAM_ASYNC_SLICE_MS);
    }
    if (__atomic_load_n(&gCamSleepRequested, __ATOMIC_ACQUIRE) != 0U) {
        tb376fc_cam_status = TB376FC_CAM_ERR_SLEEP_ABORT;
        IOLog("[tb376fc-cam] %s async sleep-abort before hw\n", tag);
        __atomic_store_n(&gCamWorkerRunning, 0U, __ATOMIC_RELEASE);
        thread_terminate(current_thread());
        return;
    }

    __atomic_store_n(&gCamEverActivated, 1U, __ATOMIC_RELEASE);
    __atomic_store_n(&gCamSleepCleaned, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&gCamInFlight, 1U, __ATOMIC_RELEASE);

    XnuCamCtx *ctx = static_cast<XnuCamCtx *>(IOMallocData(sizeof(XnuCamCtx)));
    int rc = TB376FC_CAM_ERR_NOMEM;
    if (!ctx) {
        IOLog("[tb376fc-cam] %s async nomem\n", tag);
    } else {
        tb376fc_cam_zero_volatile(ctx, sizeof(*ctx));
        void (*cpFn)(void *, uint32_t, uint32_t) = xnuCheckpointP2A;
        if (mode == TB376FC_CAM_MODE_PHASE1_ASYNC) {
            cpFn = xnuCheckpointP1A;
        } else if (mode == TB376FC_CAM_MODE_PHASE2B) {
            cpFn = xnuCheckpointP2B;
        } else if (mode == TB376FC_CAM_MODE_PHASE2B_REAR) {
            cpFn = xnuCheckpointP2BR;
        } else if (mode == TB376FC_CAM_MODE_RING_SELFTEST) {
            cpFn = nullptr;
        }
        Tb376fcCamHwOps ops;
        buildHwOps(ctx, cpFn, &ops);
        if (mode == TB376FC_CAM_MODE_PHASE1_ASYNC) {
            rc = runPhase1AsyncWork(ctx, &ops);
        } else if (mode == TB376FC_CAM_MODE_PHASE2A) {
            rc = runPhase2AWork(ctx, &ops);
        } else if (mode == TB376FC_CAM_MODE_PHASE2B) {
            rc = runPhase2BWork(ctx, &ops, enableColorBar);
        } else if (mode == TB376FC_CAM_MODE_PHASE2B_REAR) {
            rc = runPhase2BRearWork(ctx, &ops, enableColorBar);
        } else if (mode == TB376FC_CAM_MODE_RING_SELFTEST) {
            const uint32_t selSlot = static_cast<uint32_t>((packed >> 9) & 0x3U);
            const uint32_t selMode = static_cast<uint32_t>((packed >> 11) & 0x3U);
            rc = runRingSelftestWork(ctx, &ops, selSlot, selMode, enableColorBar);
        } else {
            rc = TB376FC_CAM_ERR_DISABLED;
        }
        unmapAllWins(ctx);
        IOFreeData(ctx, sizeof(XnuCamCtx));
    }

    tb376fc_cam_status = rc;
    __atomic_store_n(&gCamInFlight, 0U, __ATOMIC_RELEASE);
    if (mode == TB376FC_CAM_MODE_RING_SELFTEST &&
        __atomic_load_n(&gCamSleepRequested, __ATOMIC_ACQUIRE) == 0U) {
        (void)ensureCameraServiceRegistered();
    }
    __atomic_store_n(&gCamWorkerRunning, 0U, __ATOMIC_RELEASE);
    thread_terminate(current_thread());
}

}  // namespace

/* ============================================================================
 * Tb376fcCameraService (: IOService) + Tb376fcCameraUserClient
 * ============================================================================ */
class Tb376fcCameraUserClient : public IOUserClient {
    OSDeclareDefaultStructors(Tb376fcCameraUserClient)
private:
    uint32_t clientId_;
    uint32_t closed_;
public:
    bool initWithTask(task_t owningTask, void *securityToken, UInt32 type, OSDictionary *properties) override;
    IOReturn clientClose(void) override;
    IOReturn clientDied(void) override;
    void free(void) override;
    IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) override;
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                            IOExternalMethodDispatch *dispatch, OSObject *target, void *reference) override;
    void teardownRingMapping(IOMemoryDescriptor *desc);
    uint32_t clientId(void) const { return clientId_; }
};

class Tb376fcCameraService : public IOService {
    OSDeclareDefaultStructors(Tb376fcCameraService)
public:
    bool start(IOService *provider) override;
    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type,
                           OSDictionary *properties, IOUserClient **handler) override;
};

class AppleH6CamIn : public IOService {
    OSDeclareDefaultStructors(AppleH6CamIn)
public:
    bool start(IOService *provider) override;
    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type,
                           OSDictionary *properties, IOUserClient **handler) override;
};

OSDefineMetaClassAndStructors(Tb376fcCameraUserClient, IOUserClient)
OSDefineMetaClassAndStructors(Tb376fcCameraService, IOService)
OSDefineMetaClassAndStructors(AppleH6CamIn, IOService)

namespace {

struct XnuCamServiceRt {
    IOLock                  *lock;
    Tb376fcCameraService    *service;
    AppleH6CamIn            *h6Marker;
    Tb376fcCameraUserClient *ownerClient;
    uint32_t                 nextClientId;
    uint32_t                 ownerClientId;
    uint32_t                 powerRefcount;
    uint32_t                 openSleepEpoch;
    bool                     registered;
    bool                     streamActive;
    bool                     streamOpenCalled;
    bool                     captureRunning;
    bool                     stopRequested;
    bool                     pendingAeValid;
    bool                     pendingFocusValid;
    uint16_t                 pendingFocusDac;
    Tb376fcCamIpcModeReq     stagedMode;
    Tb376fcCamIpcAeGainReq   pendingAe;
    XnuCamCtx                mmioCtx;
    Tb376fcCamHwOps          hwOps;
    XnuDmaBuf                ptPool;
    XnuDmaBuf                ringBuf;
    uint64_t                *ringPagePas;
    size_t                   ringNumPages;
    Tb376fcCamStreamCtx      stream;
    Tb376fcCamIpcFrameMeta   latestMeta;
    uint64_t                 latestSeq;
    uint32_t                 frameEventGen;
    int                      streamError;
    uint64_t                 lastFramesCaptured;
    uint64_t                 lastFramesDropped;
    uint32_t                 lastAuditAllOff;
    uint32_t                 aeOkCount;
    uint32_t                 aeErrCount;
    uint32_t                 aeErrLogged;
    uint32_t                 focusOkCount;
    uint32_t                 focusErrCount;
    Tb376fcCamTeardownOrigin teardownOrigin;
};

struct DetachedRingCleanup {
    Tb376fcCameraUserClient  *uc;
    IOBufferMemoryDescriptor *ringDesc;
    Tb376fcCamTeardownOrigin  origin;
};

bool camStandbyActive(void) {
    return (&tb376fc_pwr_standby_active != nullptr) &&
           (__atomic_load_n(&tb376fc_pwr_standby_active, __ATOMIC_ACQUIRE) != 0U);
}

bool xnuStreamSleepRequested(void *raw) {
    const XnuCamServiceRt *rt = static_cast<const XnuCamServiceRt *>(raw);
    if (!rt) {
        return true;
    }
    return (__atomic_load_n(&gCamSleepEpoch, __ATOMIC_ACQUIRE) != rt->openSleepEpoch) ||
           __atomic_load_n(&rt->stopRequested, __ATOMIC_ACQUIRE);
}

int xnuRtRead32(void *raw, uint64_t pa, uint32_t *outVal) {
    const XnuCamServiceRt *rt = static_cast<const XnuCamServiceRt *>(raw);
    return rt ? xnuRead32(const_cast<XnuCamCtx *>(&rt->mmioCtx), pa, outVal) : -1;
}

int xnuRtWrite32(void *raw, uint64_t pa, uint32_t val) {
    XnuCamServiceRt *rt = static_cast<XnuCamServiceRt *>(raw);
    return rt ? xnuWrite32(&rt->mmioCtx, pa, val) : -1;
}

void buildRtHwOps(XnuCamServiceRt *rt) {
    tb376fc_cam_zero_volatile(&rt->hwOps, sizeof(rt->hwOps));
    rt->hwOps.ctx             = rt;
    rt->hwOps.read32          = xnuRtRead32;
    rt->hwOps.write32         = xnuRtWrite32;
    rt->hwOps.barrier         = xnuBarrier;
    rt->hwOps.udelay          = xnuUdelay;
    rt->hwOps.msleep          = xnuMsleep;
    rt->hwOps.now_ns          = xnuNowNs;
    rt->hwOps.cache_clean     = xnuCacheCleanInval;
    rt->hwOps.cache_inval     = xnuCacheInvalOnly;
    rt->hwOps.sleep_requested = xnuStreamSleepRequested;
    rt->hwOps.checkpoint      = nullptr;
}

XnuCamServiceRt *ensureCamRt(void) {
    XnuCamServiceRt *rt = __atomic_load_n(&gCamRt, __ATOMIC_ACQUIRE);
    if (rt) {
        return rt;
    }
    XnuCamServiceRt *fresh = static_cast<XnuCamServiceRt *>(IOMallocData(sizeof(XnuCamServiceRt)));
    if (!fresh) {
        return nullptr;
    }
    tb376fc_cam_zero_volatile(fresh, sizeof(*fresh));
    fresh->lock = IOLockAlloc();
    if (!fresh->lock) {
        IOFreeData(fresh, sizeof(XnuCamServiceRt));
        return nullptr;
    }
    fresh->stagedMode.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
    fresh->stagedMode.sensor_slot = TB376FC_CAM_SLOT_FRONT;
    fresh->stagedMode.mode_id     = TB376FC_CAM_MODE_FULL_4X3;
    fresh->stagedMode.fps_num     = 30U;
    fresh->lastAuditAllOff        = 1U;
    XnuCamServiceRt *expected = nullptr;
    if (!__atomic_compare_exchange_n(&gCamRt, &expected, fresh, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        IOLockFree(fresh->lock);
        IOFreeData(fresh, sizeof(XnuCamServiceRt));
        return expected;
    }
    return fresh;
}

void finishDetachedRingCleanup(DetachedRingCleanup *cln) {
    if (!cln) {
        return;
    }
    if (cln->uc && cln->ringDesc && tb376fc_cam_should_unmap_user_ring(cln->origin)) {
        cln->uc->teardownRingMapping(cln->ringDesc);
    }
    if (cln->ringDesc) {
        (void)cln->ringDesc->complete();
        cln->ringDesc->release();
        cln->ringDesc = nullptr;
    }
    if (cln->uc) {
        cln->uc->release();
        cln->uc = nullptr;
    }
}

void teardownStreamLocked(XnuCamServiceRt *rt, DetachedRingCleanup *outCln, Tb376fcCamTeardownOrigin origin) {
    if (!rt) {
        return;
    }
    if (outCln) {
        outCln->uc       = nullptr;
        outCln->ringDesc = nullptr;
        outCln->origin   = origin;
    }
    tb376fc_cam_stream_mark_teardown_origin(
        &rt->stream, rt->ringBuf.virt, origin, &rt->streamError);
    if (rt->streamActive || rt->streamOpenCalled) {
        const uint64_t closeNowNs = xnuNowNs(nullptr);
        const uint64_t stallMs = (rt->stream.last_frame_ns != 0ULL && closeNowNs >= rt->stream.last_frame_ns)
            ? ((closeNowNs - rt->stream.last_frame_ns) / UINT64_C(1000000))
            : 0ULL;
        Tb376fcCamShutdownAudit audit;
        tb376fc_cam_zero_volatile(&audit, sizeof(audit));
        const int closeRc = tb376fc_cam_stream_close(&rt->hwOps, &rt->mmioCtx.rails, &rt->stream, &audit);
        rt->lastFramesCaptured = rt->stream.frames_captured;
        rt->lastFramesDropped  = rt->stream.frames_dropped;
        rt->lastAuditAllOff    = audit.all_off ? 1U : 0U;
        tb376fc_cam_audit_off = rt->lastAuditAllOff;
        if (audit.all_off) {
            __atomic_store_n(&gCamSleepCleaned, 1U, __ATOMIC_RELEASE);
        }
        IOLog("[tb376fc-cam] uc hw-off rc=%d off=%u frames=%u drop=%u err=%d exp=%u g=%u ae=%u/%u af=%u/%u\n",
              closeRc,
              static_cast<unsigned>(rt->lastAuditAllOff),
              static_cast<unsigned>(rt->lastFramesCaptured),
              static_cast<unsigned>(rt->lastFramesDropped),
              rt->streamError,
              static_cast<unsigned>(rt->stream.cur_exposure_lines),
              static_cast<unsigned>(rt->stream.cur_gain_x256),
              static_cast<unsigned>(rt->aeOkCount),
              static_cast<unsigned>(rt->aeErrCount),
              static_cast<unsigned>(rt->focusOkCount),
              static_cast<unsigned>(rt->focusErrCount));
        if ((rt->streamError != TB376FC_CAM_OK &&
             rt->streamError != TB376FC_CAM_ERR_SLEEP_ABORT) ||
            stallMs >= 500ULL) {
            IOLog("[tb376fc-cam] uc err-hw rdi0=0x%x rx=0x%x bd=0x%x bus0=0x%x wma3=0x%x viol=0x%x t=%d/%d st=%ums sr=%u\n",
                  static_cast<unsigned>(rt->stream.last_rdi0_st),
                  static_cast<unsigned>(rt->stream.last_rx_st),
                  static_cast<unsigned>(rt->stream.last_bd_st),
                  static_cast<unsigned>(rt->stream.last_bus_st0),
                  static_cast<unsigned>(rt->stream.last_wma3),
                  static_cast<unsigned>(rt->stream.last_bus_viol),
                  static_cast<int>(rt->stream.cur_temp_dc),
                  static_cast<int>(rt->stream.peak_temp_dc),
                  static_cast<unsigned>(stallMs > 999999ULL ? 999999ULL : stallMs),
                  static_cast<unsigned>(rt->stream.soft_rec_total));
        }
        unmapAllWins(&rt->mmioCtx);
    } else if (rt->mmioCtx.winCount > 0U) {
        /* Partial mapStreamWindowsForSlot failure before stream_open: unmap only. */
        unmapAllWins(&rt->mmioCtx);
    }
    if (rt->ringPagePas) {
        IOFreeData(rt->ringPagePas, rt->ringNumPages * sizeof(uint64_t));
        rt->ringPagePas  = nullptr;
        rt->ringNumPages = 0U;
    }
    /* Keep rt->ptPool (256 KiB physically contiguous SMMU page-table pool) resident & reusable across
     * Front/Rear sessions so Rear 160-208 KiB open never fails with -ENOMEM under uptime fragmentation! */
    if (rt->ringBuf.desc) {
        if (outCln) {
            outCln->ringDesc = rt->ringBuf.desc;
        } else {
            (void)rt->ringBuf.desc->complete();
            rt->ringBuf.desc->release();
        }
        rt->ringBuf.desc  = nullptr;
        rt->ringBuf.virt  = nullptr;
        rt->ringBuf.phys  = 0ULL;
        rt->ringBuf.bytes = 0U;
    }
    if (rt->ownerClient) {
        if (outCln) {
            /* Transfer the +1 retain held by rt->ownerClient to outCln->uc for unlocked cleanup */
            outCln->uc = rt->ownerClient;
        } else {
            rt->ownerClient->release();
        }
        rt->ownerClient = nullptr;
    }
    rt->streamActive      = false;
    rt->streamOpenCalled  = false;
    rt->stopRequested     = false;
    rt->pendingAeValid    = false;
    rt->pendingFocusValid = false;
    rt->powerRefcount     = 0U;
    rt->ownerClientId  = 0U;
    rt->frameEventGen += 1U;
    IOLockWakeup(rt->lock, &rt->frameEventGen, false);
}

void camStreamWorkerEntry(void *param, wait_result_t /*wr*/) {
    XnuCamServiceRt *rt = static_cast<XnuCamServiceRt *>(param);
    if (!rt || !rt->lock) {
        thread_terminate(current_thread());
        return;
    }
    while (true) {
        IOLockLock(rt->lock);
        const bool keepRunning = rt->streamActive && !rt->stopRequested &&
            (__atomic_load_n(&gCamSleepEpoch, __ATOMIC_ACQUIRE) == rt->openSleepEpoch);
        IOLockUnlock(rt->lock);
        if (!keepRunning) {
            break;
        }

        /* Run HW poll + dc ivac UNLOCKED so SEL_DEQUEUE_FRAME / SEL_SET_AE_GAIN never block
         * behind 10-16 MiB cache invalidations or TSENS reads (only worker touches mmioCtx/stream). */
        bool ready = false;
        Tb376fcCamIpcFrameMeta meta;
        tb376fc_cam_zero_volatile(&meta, sizeof(meta));
        const int prc = tb376fc_cam_stream_poll_step(&rt->hwOps, &rt->stream, &ready, &meta);
        if (prc != TB376FC_CAM_OK) {
            IOLockLock(rt->lock);
            rt->streamError    = prc;
            rt->stopRequested  = true;
            rt->teardownOrigin = TB376FC_CAM_TEARDOWN_ASYNC_WORKER;
            rt->frameEventGen += 1U;
            IOLockWakeup(rt->lock, &rt->frameEventGen, false);
            IOLockUnlock(rt->lock);
            break;
        }
        if (rt->stream.soft_rec_pending_log != 0U) {
            rt->stream.soft_rec_pending_log = 0U;
            IOLog("[tb376fc-cam] uc soft-rec slot=%u n=%u rsn=%u rdi0=0x%x viol=0x%x wma3=0x%x wma0=0x%x f=%u\n",
                  static_cast<unsigned>(rt->stream.mode.sensor_slot),
                  static_cast<unsigned>(rt->stream.soft_rec_total),
                  static_cast<unsigned>(rt->stream.soft_rec_last_reason),
                  static_cast<unsigned>(rt->stream.soft_rec_last_rdi0),
                  static_cast<unsigned>(rt->stream.soft_rec_last_viol),
                  static_cast<unsigned>(rt->stream.soft_rec_last_wma3),
                  static_cast<unsigned>(rt->stream.last_wma0),
                  static_cast<unsigned>(rt->stream.frames_captured));
        }
        if (ready) {
            IOLockLock(rt->lock);
            camXnuCopy(&rt->latestMeta, &meta, sizeof(meta));
            rt->latestSeq = meta.seq;
            rt->frameEventGen += 1U;
            IOLockWakeup(rt->lock, &rt->frameEventGen, false);
            IOLockUnlock(rt->lock);
        }
        /* Apply pending CCI0 AE I2C ONLY right after CAMIF_SOF (first <= 10 ms of ~32 ms active
         * frame, with next WM0 slot already pre-armed) and UNLOCKED so I2C never crosses VBI
         * and never stalls userspace dequeue! */
        const uint64_t nowNs = xnuNowNs(nullptr);
        const bool inSafeSofWindow =
            (rt->stream.mode.sensor_slot == TB376FC_CAM_SLOT_TPG) ||
            ((rt->stream.next_armed_slot != rt->stream.write_slot) &&
             (rt->stream.last_sof_ns != 0ULL) &&
             (nowNs >= rt->stream.last_sof_ns) &&
             ((nowNs - rt->stream.last_sof_ns) <= UINT64_C(10000000)));
        if (inSafeSofWindow) {
            bool haveAe = false;
            bool haveFocus = false;
            uint16_t focusDac = 0U;
            Tb376fcCamIpcAeGainReq aeReq;
            tb376fc_cam_zero_volatile(&aeReq, sizeof(aeReq));
            IOLockLock(rt->lock);
            if (rt->pendingAeValid && rt->streamActive && !rt->stopRequested) {
                camXnuCopy(&aeReq, &rt->pendingAe, sizeof(aeReq));
                rt->pendingAeValid = false;
                haveAe = true;
            }
            if (rt->pendingFocusValid && rt->streamActive && !rt->stopRequested) {
                focusDac = rt->pendingFocusDac;
                rt->pendingFocusValid = false;
                haveFocus = true;
            }
            IOLockUnlock(rt->lock);
            if (haveAe) {
                Tb376fcCamIpcAeGainResp aeResp;
                const int aerc = tb376fc_cam_stream_apply_ae_gain(&rt->hwOps, &rt->stream, &aeReq, &aeResp);
                if (aerc == TB376FC_CAM_OK) {
                    rt->aeOkCount += 1U;
                } else {
                    rt->aeErrCount += 1U;
                    if (rt->aeErrLogged < 4U) {
                        rt->aeErrLogged += 1U;
                        IOLog("[tb376fc-cam] uc ae-fail slot=%u rc=%d exp=%u g=%u\n",
                              static_cast<unsigned>(rt->stream.mode.sensor_slot),
                              aerc,
                              static_cast<unsigned>(aeReq.exposure_lines),
                              static_cast<unsigned>(aeReq.gain_x256));
                    }
                }
            }
            if (haveFocus) {
                const int frc = tb376fc_cam_stream_set_focus_dac_slew(
                    &rt->hwOps, &rt->stream, focusDac,
                    TB376FC_CAM_VCM_GT9772_SLEW_MAX_STEP,
                    TB376FC_CAM_VCM_GT9772_SLEW_DELAY_US);
                if (frc == TB376FC_CAM_OK) {
                    rt->focusOkCount += 1U;
                } else {
                    rt->focusErrCount += 1U;
                }
            }
        }
        if (!ready) {
            IOSleep(1U);
        }
    }

    DetachedRingCleanup cln = { nullptr, nullptr, TB376FC_CAM_TEARDOWN_ASYNC_WORKER };
    IOLockLock(rt->lock);
    if (rt->streamActive || rt->ringBuf.desc != nullptr || rt->ownerClient != nullptr) {
        const Tb376fcCamTeardownOrigin origin =
            (__atomic_load_n(&gCamSleepEpoch, __ATOMIC_ACQUIRE) != rt->openSleepEpoch)
                ? TB376FC_CAM_TEARDOWN_ASYNC_SLEEP
                : rt->teardownOrigin;
        teardownStreamLocked(rt, &cln, origin);
    }
    rt->captureRunning = false;
    IOLockWakeup(rt->lock, &rt->captureRunning, false);
    IOLockUnlock(rt->lock);

    finishDetachedRingCleanup(&cln);
    thread_terminate(current_thread());
}

bool stopOwnerStreamLocked(XnuCamServiceRt *rt, DetachedRingCleanup *outCln, Tb376fcCamTeardownOrigin origin) {
    if (!rt) {
        return true;
    }
    rt->teardownOrigin = origin;
    __atomic_store_n(&rt->stopRequested, true, __ATOMIC_RELEASE);
    tb376fc_cam_stream_mark_teardown_origin(
        &rt->stream, rt->ringBuf.virt, origin, &rt->streamError);
    rt->frameEventGen += 1U;
    IOLockWakeup(rt->lock, &rt->frameEventGen, false);
    if (rt->captureRunning) {
        uint64_t dl = 0ULL;
        clock_interval_to_deadline(4000U, kMillisecondScale, &dl);
        while (rt->captureRunning) {
            const wait_result_t wr = IOLockSleepDeadline(rt->lock, &rt->captureRunning, dl, THREAD_UNINT);
            if (wr == THREAD_TIMED_OUT) {
                break;
            }
        }
    }
    /* Never unmap MMIO or free ring while worker thread is still live (prevents UAF). */
    if (!rt->captureRunning &&
        (rt->streamActive || rt->streamOpenCalled || rt->ringBuf.desc != nullptr ||
         rt->mmioCtx.winCount > 0U || rt->ownerClient != nullptr)) {
        teardownStreamLocked(rt, outCln, origin);
    }
    return !rt->captureRunning;
}

int ensureCameraServiceRegistered(void) {
    XnuCamServiceRt *rt = ensureCamRt();
    if (!rt) {
        return TB376FC_CAM_ERR_NOMEM;
    }
    if (rt->registered && rt->service) {
        return TB376FC_CAM_OK;
    }
    bool metaOk = false;
    if (__atomic_exchange_n(&gCamMetaInitDone, 1U, __ATOMIC_ACQ_REL) == 0U) {
        void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
        if (handle) {
            if (OSMetaClass::checkModLoad(handle)) {
                tb376fc_camera_static_init();
            }
            const bool good = OSMetaClass::checkModLoad(handle);
            const OSReturn prc = OSMetaClass::postModLoad(handle);
            metaOk = (good && prc == kOSReturnSuccess);
            if (!metaOk) {
                IOLog("[tb376fc-cam] postModLoad failed good=%d rc=0x%x\n",
                      good ? 1 : 0, static_cast<unsigned>(prc));
            }
        }
    } else {
        metaOk = true;
    }
    if (!metaOk) {
        return TB376FC_CAM_ERR_STATE;
    }
    IOService *root = IOService::getResourceService();
    if (!root) {
        return TB376FC_CAM_ERR_STATE;
    }
    Tb376fcCameraService *svc = OSTypeAlloc(Tb376fcCameraService);
    if (!svc) {
        return TB376FC_CAM_ERR_NOMEM;
    }
    if (!svc->init()) {
        svc->release();
        return TB376FC_CAM_ERR_STATE;
    }
    svc->setName(TB376FC_CAM_IPC_SERVICE_NAME);
    if (!svc->attach(root) || !svc->start(root)) {
        svc->detach(root);
        svc->release();
        return TB376FC_CAM_ERR_STATE;
    }
    rt->service    = svc;
    rt->registered = true;
    IOLog("[tb376fc-cam] service registered %s (0mW idle)\n", TB376FC_CAM_IPC_SERVICE_NAME);

    /* -2: Publish minimal AppleH6CamIn IOService marker matching CMCapture's
     * IOServiceMatching("AppleH6CamIn") probe (0 mW, newUserClient -> kIOReturnUnsupported,
     * zero flash properties) so cameracaptured loads H6ISP.mediacapture with hv_vmm_present=0. */
    if (!rt->h6Marker) {
        AppleH6CamIn *h6 = OSTypeAlloc(AppleH6CamIn);
        if (h6) {
            if (h6->init()) {
                h6->setName("AppleH6CamIn");
                if (h6->attach(root) && h6->start(root)) {
                    rt->h6Marker = h6;
                    IOLog("[tb376fc-cam] marker registered AppleH6CamIn (0mW, no-flash)\n");
                } else {
                    h6->detach(root);
                    h6->release();
                }
            } else {
                h6->release();
            }
        }
    }
    return TB376FC_CAM_OK;
}

}  // namespace

void Tb376fcCameraUserClient::teardownRingMapping(IOMemoryDescriptor *desc) {
    if (!desc) {
        return;
    }
    while (IOMemoryMap *m = removeMappingForDescriptor(desc)) {
        m->release();
    }
}

bool Tb376fcCameraUserClient::initWithTask(
    task_t owningTask, void *securityToken, UInt32 type, OSDictionary *properties) {
    if (!IOUserClient::initWithTask(owningTask, securityToken, type, properties)) {
        return false;
    }
    setProperty("IOUserClientDefaultLocking", kOSBooleanFalse);
    setProperty("NativeSandboxGrant", kOSBooleanTrue);
    XnuCamServiceRt *rt = __atomic_load_n(&gCamRt, __ATOMIC_ACQUIRE);
    clientId_ = rt ? __atomic_add_fetch(&rt->nextClientId, 1U, __ATOMIC_RELAXED) : 1U;
    closed_   = 0U;
    return true;
}

IOReturn Tb376fcCameraUserClient::clientDied(void) {
    IOLog("[tb376fc-cam] uc clientDied id=%u\n", static_cast<unsigned>(clientId_));
    return clientClose();
}

IOReturn Tb376fcCameraUserClient::clientClose(void) {
    if (__atomic_exchange_n(&closed_, 1U, __ATOMIC_ACQ_REL) == 0U) {
        XnuCamServiceRt *rt = __atomic_load_n(&gCamRt, __ATOMIC_ACQUIRE);
        DetachedRingCleanup cln = { nullptr, nullptr, TB376FC_CAM_TEARDOWN_CLIENT_CLOSE };
        if (rt && rt->lock) {
            IOLockLock(rt->lock);
            if (rt->ownerClientId == clientId_ &&
                (rt->streamActive || rt->captureRunning || rt->ringBuf.desc != nullptr || rt->ownerClient != nullptr)) {
                stopOwnerStreamLocked(rt, &cln, TB376FC_CAM_TEARDOWN_CLIENT_CLOSE);
            }
            IOLockUnlock(rt->lock);
        }
        finishDetachedRingCleanup(&cln);
    }
    if (!isInactive()) {
        terminate();
    }
    return kIOReturnSuccess;
}

void Tb376fcCameraUserClient::free(void) {
    IOUserClient::free();
}

IOReturn Tb376fcCameraUserClient::clientMemoryForType(
    UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) {
    if (!memory || type != TB376FC_CAM_IPC_MEM_TYPE_RING) {
        return kIOReturnBadArgument;
    }
    *memory = nullptr;
    XnuCamServiceRt *rt = __atomic_load_n(&gCamRt, __ATOMIC_ACQUIRE);
    if (!rt || !rt->lock) {
        return kIOReturnNotReady;
    }
    IOLockLock(rt->lock);
    if (!rt->streamActive || rt->ownerClientId != clientId_ || !rt->ringBuf.desc) {
        IOLockUnlock(rt->lock);
        return kIOReturnNotOpen;
    }
    rt->ringBuf.desc->retain();
    *memory = rt->ringBuf.desc;
    if (options) {
        *options = static_cast<IOOptionBits>(kIOMapAnywhere) | static_cast<IOOptionBits>(kIOMapReadOnly);
    }
    IOLockUnlock(rt->lock);
    return kIOReturnSuccess;
}

IOReturn Tb376fcCameraUserClient::externalMethod(
    uint32_t selector, IOExternalMethodArguments *args,
    IOExternalMethodDispatch *, OSObject *, void *) {
    if (!args || selector >= TB376FC_CAM_SEL_COUNT) {
        return kIOReturnUnsupported;
    }

    if (selector == TB376FC_CAM_SEL_E2E_LOG) {
        if (!args->structureInput || args->structureInputSize < sizeof(Tb376fcCamIpcE2eLogReq)) {
            return kIOReturnBadArgument;
        }
        Tb376fcCamIpcE2eLogReq req;
        camXnuCopy(&req, args->structureInput, sizeof(req));
        size_t n = static_cast<size_t>(req.length);
        if (n == 0U) {
            while (n < sizeof(req.text) && req.text[n] != '\0') {
                n += 1U;
            }
        } else if (n > sizeof(req.text)) {
            n = sizeof(req.text);
        }
        if (n == 0U) {
            return kIOReturnBadArgument;
        }
        const int erc = tb376fc_e2e_emit_line(req.text, n);
        if (erc == 0) {
            return kIOReturnSuccess;
        }
        return (erc == 35 /* EAGAIN */) ? kIOReturnBusy : kIOReturnBadArgument;
    }

    XnuCamServiceRt *rt = __atomic_load_n(&gCamRt, __ATOMIC_ACQUIRE);
    if (!rt || !rt->lock) {
        return kIOReturnNotReady;
    }

    if (selector == TB376FC_CAM_SEL_SET_MODE) {
        if (!args->structureInput || args->structureInputSize < sizeof(Tb376fcCamIpcModeReq) ||
            !args->structureOutput || args->structureOutputSize < sizeof(Tb376fcCamIpcModeResp)) {
            return kIOReturnBadArgument;
        }
        Tb376fcCamIpcModeReq req;
        camXnuCopy(&req, args->structureInput, sizeof(req));
        Tb376fcCamIpcModeResp resp;
        uint32_t ptBytes = 0U;
        const int rc = tb376fc_cam_ipc_resolve_mode(&req, &resp, &ptBytes);
        if (rc != TB376FC_CAM_OK) {
            camXnuCopy(args->structureOutput, &resp, sizeof(resp));
            args->structureOutputSize = sizeof(resp);
            return kIOReturnBadArgument;
        }
        IOLockLock(rt->lock);
        if (rt->streamActive && rt->ownerClientId == clientId_) {
            if (req.sensor_slot != rt->stream.mode.sensor_slot ||
                resp.mode.mode_id != rt->stream.mode.mode_id) {
                IOLockUnlock(rt->lock);
                return kIOReturnBusy;
            }
            tb376fc_cam_stream_touch_activity(&rt->hwOps, &rt->stream);
            resp.sensor_id = rt->stream.sensor_chip_id;
        } else if (!rt->streamActive) {
            camXnuCopy(&rt->stagedMode, &req, sizeof(req));
        } else {
            IOLockUnlock(rt->lock);
            return kIOReturnBusy;
        }
        IOLockUnlock(rt->lock);
        IOLog("[tb376fc-cam] uc setmode id=%u slot=%u mode=%u fps=%u\n",
              static_cast<unsigned>(clientId_),
              static_cast<unsigned>(resp.mode.sensor_slot),
              static_cast<unsigned>(resp.mode.mode_id),
              static_cast<unsigned>(resp.mode.fps_num));
        camXnuCopy(args->structureOutput, &resp, sizeof(resp));
        args->structureOutputSize = sizeof(resp);
        return kIOReturnSuccess;
    }

    if (selector == TB376FC_CAM_SEL_OPEN_POWER_ON) {
        if (!args->structureInput || args->structureInputSize < sizeof(Tb376fcCamIpcOpenReq) ||
            !args->structureOutput || args->structureOutputSize < sizeof(Tb376fcCamIpcOpenResp)) {
            return kIOReturnBadArgument;
        }
        Tb376fcCamIpcOpenReq req;
        camXnuCopy(&req, args->structureInput, sizeof(req));
        Tb376fcCamIpcOpenResp resp;
        tb376fc_cam_zero_volatile(&resp, sizeof(resp));
        resp.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        resp.smmu_cb     = -1;

        IOLockLock(rt->lock);
        /* Block camera power-on while display/system standby is active (0 MMIO, 0 power, 0 allocs) */
        if (camStandbyActive()) {
            IOLockUnlock(rt->lock);
            resp.status = TB376FC_CAM_ERR_SLEEP_ABORT;
            camXnuCopy(args->structureOutput, &resp, sizeof(resp));
            args->structureOutputSize = sizeof(resp);
            return kIOReturnAborted;
        }
        /* Wait up to 1500 ms (matching stopOwnerStreamLocked) if previous stream worker is still exiting */
        if (!rt->streamActive && rt->captureRunning) {
            uint64_t waitDl = 0ULL;
            clock_interval_to_deadline(1500U, kMillisecondScale, &waitDl);
            while (!rt->streamActive && rt->captureRunning) {
                if (IOLockSleepDeadline(rt->lock, &rt->captureRunning, waitDl, THREAD_ABORTSAFE) != THREAD_AWAKENED) {
                    break;
                }
            }
            if (!rt->streamActive && rt->captureRunning) {
                IOLockUnlock(rt->lock);
                resp.status = TB376FC_CAM_ERR_BUSY;
                camXnuCopy(args->structureOutput, &resp, sizeof(resp));
                args->structureOutputSize = sizeof(resp);
                return kIOReturnBusy;
            }
        }
        if (rt->streamActive) {
            const bool slotMismatch =
                (req.abi_version != 0U) &&
                (req.sensor_slot != rt->stream.mode.sensor_slot ||
                 (req.sensor_slot == TB376FC_CAM_SLOT_REAR && req.mode_id != rt->stream.mode.mode_id));
            if (rt->ownerClientId != clientId_ || slotMismatch) {
                IOLockUnlock(rt->lock);
                resp.status = TB376FC_CAM_ERR_BUSY;
                camXnuCopy(args->structureOutput, &resp, sizeof(resp));
                args->structureOutputSize = sizeof(resp);
                return kIOReturnBusy;
            }
            if (rt->powerRefcount < 64U) {
                rt->powerRefcount += 1U;
            }
            tb376fc_cam_stream_touch_activity(&rt->hwOps, &rt->stream);
            resp.status            = TB376FC_CAM_OK;
            resp.sensor_id         = rt->stream.sensor_chip_id;
            resp.smmu_cb           = static_cast<int16_t>(rt->stream.smmu.cb_index);
            resp.power_refcount    = rt->powerRefcount;
            resp.temp_deci_c       = rt->stream.peak_temp_dc;
            resp.slot_count        = TB376FC_CAM_IPC_RING_SLOTS;
            resp.header_bytes      = TB376FC_CAM_IPC_RING_HEADER_BYTES;
            resp.slot_stride_bytes = rt->stream.slot_stride_bytes;
            resp.ring_total_bytes  = rt->stream.ring_total_bytes;
            resp.mem_type          = TB376FC_CAM_IPC_MEM_TYPE_RING;
            camXnuCopy(&resp.mode, &rt->stream.mode, sizeof(resp.mode));
            IOLockUnlock(rt->lock);
            camXnuCopy(args->structureOutput, &resp, sizeof(resp));
            args->structureOutputSize = sizeof(resp);
            return kIOReturnSuccess;
        }

        if (req.abi_version == 0U && req.sensor_slot == 0U && req.mode_id == 0U &&
            req.fps_num == 0U && req.flags == 0U) {
            req.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
            req.sensor_slot = rt->stagedMode.sensor_slot;
            req.mode_id     = rt->stagedMode.mode_id;
            req.fps_num     = rt->stagedMode.fps_num;
            req.flags       = rt->stagedMode.flags;
        }

        /* Bench visual verification hook: tb376fc-cam-cbar=1 forces hardware sensor 8-bar
         * color-bars on live uc open streams (+0 B __DATA; 100% inert when boot-arg omitted). */
        uint32_t cbarBootArg = 0U;
        if (PE_parse_boot_argn("tb376fc-cam-cbar", &cbarBootArg, sizeof(cbarBootArg)) && cbarBootArg != 0U) {
            req.flags |= TB376FC_CAM_IPC_FLAG_COLOR_BAR;
        }

        Tb376fcCamIpcModeReq mreq;
        tb376fc_cam_zero_volatile(&mreq, sizeof(mreq));
        mreq.abi_version = req.abi_version;
        mreq.sensor_slot = req.sensor_slot;
        mreq.mode_id     = req.mode_id;
        mreq.fps_num     = req.fps_num;
        mreq.flags       = req.flags;
        Tb376fcCamIpcModeResp mresp;
        uint32_t ptPoolBytes = 0U;
        int rc = tb376fc_cam_ipc_resolve_mode(&mreq, &mresp, &ptPoolBytes);
        if (rc != TB376FC_CAM_OK) {
            IOLockUnlock(rt->lock);
            resp.status = rc;
            camXnuCopy(args->structureOutput, &resp, sizeof(resp));
            args->structureOutputSize = sizeof(resp);
            return kIOReturnBadArgument;
        }

        __atomic_store_n(&gCamEverActivated, 1U, __ATOMIC_RELEASE);
        __atomic_store_n(&gCamSleepCleaned, 0U, __ATOMIC_RELEASE);
        rt->openSleepEpoch = __atomic_load_n(&gCamSleepEpoch, __ATOMIC_ACQUIRE);
        rt->stopRequested     = false;
        rt->pendingAeValid    = false;
        rt->pendingFocusValid = false;
        rt->streamError       = TB376FC_CAM_OK;
        rt->latestSeq         = 0ULL;
        rt->aeOkCount         = 0U;
        rt->aeErrCount        = 0U;
        rt->aeErrLogged       = 0U;
        rt->focusOkCount      = 0U;
        rt->focusErrCount     = 0U;
        rt->teardownOrigin = TB376FC_CAM_TEARDOWN_ASYNC_WORKER;
        tb376fc_cam_zero_volatile(&rt->latestMeta, sizeof(rt->latestMeta));
        tb376fc_cam_zero_volatile(&rt->mmioCtx, sizeof(rt->mmioCtx));
        tb376fc_cam_zero_volatile(&rt->stream, sizeof(rt->stream));
        rt->stream.smmu.smr_slot = -1;
        rt->stream.smmu.cb_index = -1;
        buildRtHwOps(rt);

        /* Reuse persistent 256 KiB physically contiguous ptPool across sessions so Rear 160-208 KiB
         * SMMU page-table allocs never fail with -ENOMEM under uptime memory fragmentation. */
        const size_t ptAllocSize = (ptPoolBytes < TB376FC_CAM_RING_PT_POOL_MAX_BYTES)
            ? TB376FC_CAM_RING_PT_POOL_MAX_BYTES : ptPoolBytes;
        bool ptPoolOk = (rt->ptPool.desc != nullptr && rt->ptPool.bytes >= ptPoolBytes);
        if (!ptPoolOk) {
            freeContiguousDma(&rt->ptPool);
            ptPoolOk = allocContiguousDma(ptAllocSize, &rt->ptPool);
        } else {
            tb376fc_cam_zero_volatile(rt->ptPool.virt, ptPoolBytes);
            xnuCacheCleanInval(nullptr, rt->ptPool.virt, ptPoolBytes);
        }
        rt->streamOpenCalled = false;
        if (!ptPoolOk ||
            !allocScatterGatherDma(mresp.ring_total_bytes, &rt->ringBuf, &rt->ringPagePas, &rt->ringNumPages)) {
            rc = TB376FC_CAM_ERR_NOMEM;
        } else if (!mapStreamWindowsForSlot(&rt->mmioCtx, mreq.sensor_slot)) {
            rc = TB376FC_CAM_ERR_MMIO;
        } else {
            rt->streamOpenCalled = true;
            rc = tb376fc_cam_stream_open(
                &rt->hwOps, &rt->mmioCtx.rails, &req,
                rt->ptPool.virt, rt->ptPool.phys, rt->ptPool.bytes,
                rt->ringBuf.virt, rt->ringBuf.phys, rt->ringPagePas, rt->ringBuf.bytes,
                &rt->stream);
        }

        if (rc == TB376FC_CAM_OK &&
            tb376fc_cam_open_should_abort_for_sleep(
                camStandbyActive(),
                __atomic_load_n(&gCamSleepEpoch, __ATOMIC_ACQUIRE),
                rt->openSleepEpoch,
                __atomic_load_n(&rt->stopRequested, __ATOMIC_ACQUIRE))) {
            rc = TB376FC_CAM_ERR_SLEEP_ABORT;
        }

        if (rc != TB376FC_CAM_OK) {
            IOLog("[tb376fc-cam] uc open-fail slot=%u mode=%u rc=%d temp=%ddC stp=%u reg=0x%x\n",
                  static_cast<unsigned>(req.sensor_slot),
                  static_cast<unsigned>(req.mode_id),
                  rc,
                  static_cast<int>(rt->stream.peak_temp_dc),
                  static_cast<unsigned>(tb376fc_cam_last_fail_step()),
                  static_cast<unsigned>(tb376fc_cam_last_fail_reg()));
            DetachedRingCleanup failCln = { nullptr, nullptr, TB376FC_CAM_TEARDOWN_OPEN_ROLLBACK };
            teardownStreamLocked(rt, &failCln, TB376FC_CAM_TEARDOWN_OPEN_ROLLBACK);
            IOLockUnlock(rt->lock);
            finishDetachedRingCleanup(&failCln);
            resp.status = rc;
            camXnuCopy(args->structureOutput, &resp, sizeof(resp));
            args->structureOutputSize = sizeof(resp);
            const Tb376fcCamOpenIoClass ioCls = tb376fc_cam_open_error_class(rc);
            return (ioCls == TB376FC_CAM_OPEN_IO_NOMEM)   ? kIOReturnNoMemory
                 : (ioCls == TB376FC_CAM_OPEN_IO_ABORTED) ? kIOReturnAborted
                 : kIOReturnIOError;
        }

        this->retain(); /* Owned by rt->ownerClient until teardownStreamLocked/finishDetachedRingCleanup */
        rt->ownerClient    = this;
        rt->ownerClientId  = clientId_;
        rt->streamActive   = true;
        rt->powerRefcount  = 1U;
        rt->captureRunning = true;

        thread_t th = nullptr;
        if (kernel_thread_start(camStreamWorkerEntry, rt, &th) != KERN_SUCCESS || !th) {
            rt->captureRunning = false;
            DetachedRingCleanup failCln = { nullptr, nullptr, TB376FC_CAM_TEARDOWN_OPEN_ROLLBACK };
            teardownStreamLocked(rt, &failCln, TB376FC_CAM_TEARDOWN_OPEN_ROLLBACK);
            IOLockUnlock(rt->lock);
            finishDetachedRingCleanup(&failCln);
            resp.status = TB376FC_CAM_ERR_NOMEM;
            camXnuCopy(args->structureOutput, &resp, sizeof(resp));
            args->structureOutputSize = sizeof(resp);
            return kIOReturnNoMemory;
        }
        thread_deallocate(th);

        resp.status            = TB376FC_CAM_OK;
        resp.sensor_id         = rt->stream.sensor_chip_id;
        resp.smmu_cb           = static_cast<int16_t>(rt->stream.smmu.cb_index);
        resp.power_refcount    = rt->powerRefcount;
        resp.temp_deci_c       = rt->stream.peak_temp_dc;
        resp.slot_count        = TB376FC_CAM_IPC_RING_SLOTS;
        resp.header_bytes      = TB376FC_CAM_IPC_RING_HEADER_BYTES;
        resp.slot_stride_bytes = rt->stream.slot_stride_bytes;
        resp.ring_total_bytes  = rt->stream.ring_total_bytes;
        resp.mem_type          = TB376FC_CAM_IPC_MEM_TYPE_RING;
        camXnuCopy(&resp.mode, &rt->stream.mode, sizeof(resp.mode));
        const unsigned vcmReady = rt->stream.vcm_ready ? 1U : 0U;
        const unsigned vcmDac   = static_cast<unsigned>(rt->stream.vcm_dac);
        IOLockUnlock(rt->lock);

        IOLog("[tb376fc-cam] uc open slot=%u mode=%u id=0x%04x b=%u cb=%d vcm=%u(%u) ring=%u cbar=%u\n",
              static_cast<unsigned>(resp.mode.sensor_slot),
              static_cast<unsigned>(resp.mode.mode_id),
              static_cast<unsigned>(resp.sensor_id),
              static_cast<unsigned>(resp.mode.bayer_order),
              static_cast<int>(resp.smmu_cb),
              vcmReady,
              vcmDac,
              static_cast<unsigned>(resp.ring_total_bytes),
              (resp.mode.flags & TB376FC_CAM_IPC_FLAG_COLOR_BAR) ? 1U : 0U);
        camXnuCopy(args->structureOutput, &resp, sizeof(resp));
        args->structureOutputSize = sizeof(resp);
        return kIOReturnSuccess;
    }

    if (selector == TB376FC_CAM_SEL_CLOSE_POWER_OFF) {
        if (args->structureOutput && args->structureOutputSize < sizeof(Tb376fcCamIpcCloseResp)) {
            return kIOReturnBadArgument;
        }
        DetachedRingCleanup cln = { nullptr, nullptr, TB376FC_CAM_TEARDOWN_SEL_CLOSE };
        Tb376fcCamIpcCloseResp resp;
        tb376fc_cam_zero_volatile(&resp, sizeof(resp));
        resp.abi_version = TB376FC_CAM_IPC_ABI_VERSION;

        IOLockLock(rt->lock);
        if (rt->ownerClientId == clientId_ &&
            (rt->streamActive || rt->captureRunning || rt->ringBuf.desc != nullptr || rt->ownerClient != nullptr)) {
            if (rt->powerRefcount > 1U) {
                rt->powerRefcount -= 1U;
            } else {
                stopOwnerStreamLocked(rt, &cln, TB376FC_CAM_TEARDOWN_SEL_CLOSE);
            }
        }
        resp.status          = TB376FC_CAM_OK;
        resp.audit_all_off   = (rt->powerRefcount == 0U) ? rt->lastAuditAllOff : 0U;
        resp.power_refcount  = rt->powerRefcount;
        resp.frames_captured = (rt->powerRefcount == 0U)
            ? rt->lastFramesCaptured : __atomic_load_n(&rt->stream.frames_captured, __ATOMIC_ACQUIRE);
        resp.frames_dropped  = (rt->powerRefcount == 0U)
            ? rt->lastFramesDropped : __atomic_load_n(&rt->stream.frames_dropped, __ATOMIC_ACQUIRE);
        IOLockUnlock(rt->lock);

        finishDetachedRingCleanup(&cln);
        if (args->structureOutput) {
            camXnuCopy(args->structureOutput, &resp, sizeof(resp));
            args->structureOutputSize = sizeof(resp);
        }
        return kIOReturnSuccess;
    }

    if (selector == TB376FC_CAM_SEL_MAP_RING) {
        if (!args->structureOutput || args->structureOutputSize < sizeof(Tb376fcCamIpcRingInfo)) {
            return kIOReturnBadArgument;
        }
        Tb376fcCamIpcRingInfo info;
        tb376fc_cam_zero_volatile(&info, sizeof(info));
        IOLockLock(rt->lock);
        if (!rt->streamActive || rt->ownerClientId != clientId_ || !rt->ringBuf.desc) {
            IOLockUnlock(rt->lock);
            return kIOReturnNotOpen;
        }
        tb376fc_cam_stream_touch_activity(&rt->hwOps, &rt->stream);
        info.magic             = TB376FC_CAM_IPC_RING_MAGIC;
        info.abi_version       = TB376FC_CAM_IPC_ABI_VERSION;
        info.mem_type          = TB376FC_CAM_IPC_MEM_TYPE_RING;
        info.slot_count        = TB376FC_CAM_IPC_RING_SLOTS;
        info.header_bytes      = TB376FC_CAM_IPC_RING_HEADER_BYTES;
        info.slot_stride_bytes = rt->stream.slot_stride_bytes;
        info.ring_total_bytes  = rt->stream.ring_total_bytes;
        info.active_state      = TB376FC_CAM_RING_STATE_STREAMING;
        for (uint32_t s = 0U; s < TB376FC_CAM_IPC_RING_SLOTS; ++s) {
            info.slot_offsets[s] = rt->stream.slot_offsets[s];
        }
        info.sensor_id = rt->stream.sensor_chip_id;
        info.smmu_cb   = static_cast<int16_t>(rt->stream.smmu.cb_index);
        camXnuCopy(&info.mode, &rt->stream.mode, sizeof(info.mode));
        IOLockUnlock(rt->lock);

        camXnuCopy(args->structureOutput, &info, sizeof(info));
        args->structureOutputSize = sizeof(info);
        return kIOReturnSuccess;
    }

    if (selector == TB376FC_CAM_SEL_DEQUEUE_FRAME) {
        if (!args->structureInput || args->structureInputSize < sizeof(Tb376fcCamIpcDequeueReq) ||
            !args->structureOutput || args->structureOutputSize < sizeof(Tb376fcCamIpcFrameMeta)) {
            return kIOReturnBadArgument;
        }
        Tb376fcCamIpcDequeueReq req;
        camXnuCopy(&req, args->structureInput, sizeof(req));
        const bool nonblock = ((req.flags & TB376FC_CAM_IPC_FLAG_NONBLOCK) != 0U);
        uint32_t timeoutMs = nonblock ? 0U : ((req.timeout_ms == 0U) ? 100U : req.timeout_ms);
        if (timeoutMs > 1500U) {
            timeoutMs = 1500U;
        }

        IOLockLock(rt->lock);
        if (!rt->streamActive || rt->ownerClientId != clientId_) {
            const int err = rt->streamError;
            IOLockUnlock(rt->lock);
            return (err != TB376FC_CAM_OK) ? kIOReturnAborted : kIOReturnNotOpen;
        }
        tb376fc_cam_stream_touch_activity(&rt->hwOps, &rt->stream);

        if (rt->latestSeq <= req.last_seq) {
            if (timeoutMs == 0U) {
                IOLockUnlock(rt->lock);
                return kIOReturnTimeout;
            }
            uint64_t deadline = 0ULL;
            clock_interval_to_deadline(timeoutMs, kMillisecondScale, &deadline);
            while (rt->streamActive && !rt->stopRequested && rt->latestSeq <= req.last_seq) {
                const wait_result_t wr = IOLockSleepDeadline(
                    rt->lock, &rt->frameEventGen, deadline, THREAD_ABORTSAFE);
                if (wr == THREAD_TIMED_OUT) {
                    IOLockUnlock(rt->lock);
                    return kIOReturnTimeout;
                }
                if (wr == THREAD_INTERRUPTED) {
                    IOLockUnlock(rt->lock);
                    return kIOReturnAborted;
                }
            }
        }

        if (!rt->streamActive || rt->latestSeq <= req.last_seq) {
            IOLockUnlock(rt->lock);
            return kIOReturnAborted;
        }
        tb376fc_cam_stream_touch_activity(&rt->hwOps, &rt->stream);
        Tb376fcCamIpcFrameMeta outMeta;
        camXnuCopy(&outMeta, &rt->latestMeta, sizeof(outMeta));
        IOLockUnlock(rt->lock);

        camXnuCopy(args->structureOutput, &outMeta, sizeof(outMeta));
        args->structureOutputSize = sizeof(outMeta);
        return kIOReturnSuccess;
    }

    if (selector == TB376FC_CAM_SEL_SET_AE_GAIN) {
        if (!args->structureInput || args->structureInputSize < sizeof(Tb376fcCamIpcAeGainReq) ||
            !args->structureOutput || args->structureOutputSize < sizeof(Tb376fcCamIpcAeGainResp)) {
            return kIOReturnBadArgument;
        }
        Tb376fcCamIpcAeGainReq req;
        camXnuCopy(&req, args->structureInput, sizeof(req));
        Tb376fcCamIpcAeGainResp resp;

        IOLockLock(rt->lock);
        if (rt->streamActive && rt->ownerClientId != clientId_) {
            IOLockUnlock(rt->lock);
            return kIOReturnBusy;
        }
        const uint32_t slot = rt->streamActive ? rt->stream.mode.sensor_slot : rt->stagedMode.sensor_slot;
        uint32_t curExp = 0U;
        uint32_t curGain = 0U;
        if (rt->streamActive) {
            curExp = rt->pendingAeValid
                ? rt->pendingAe.exposure_lines
                : __atomic_load_n(&rt->stream.cur_exposure_lines, __ATOMIC_ACQUIRE);
            curGain = rt->pendingAeValid
                ? rt->pendingAe.gain_x256
                : __atomic_load_n(&rt->stream.cur_gain_x256, __ATOMIC_ACQUIRE);
        } else {
            tb376fc_cam_ipc_default_ae_for_slot(slot, &curExp, &curGain);
        }
        const uint32_t vts = rt->streamActive ? rt->stream.vts_lines : 0U;
        const int crc = tb376fc_cam_ipc_clamp_ae_gain(slot, curExp, curGain, vts, &req, &resp);
        if (crc == TB376FC_CAM_OK && rt->streamActive && rt->ownerClientId == clientId_) {
            tb376fc_cam_ipc_stage_pending_ae(&resp, req.flags, &rt->pendingAe);
            rt->pendingAeValid = true;
            tb376fc_cam_stream_touch_activity(&rt->hwOps, &rt->stream);
        }
        IOLockUnlock(rt->lock);

        camXnuCopy(args->structureOutput, &resp, sizeof(resp));
        args->structureOutputSize = sizeof(resp);
        return (crc == TB376FC_CAM_OK) ? kIOReturnSuccess : kIOReturnBadArgument;
    }

    if (selector == TB376FC_CAM_SEL_SET_FOCUS) {
        if (!args->structureInput || args->structureInputSize < sizeof(Tb376fcCamIpcFocusReq) ||
            !args->structureOutput || args->structureOutputSize < sizeof(Tb376fcCamIpcFocusResp)) {
            return kIOReturnBadArgument;
        }
        Tb376fcCamIpcFocusReq req;
        camXnuCopy(&req, args->structureInput, sizeof(req));
        Tb376fcCamIpcFocusResp resp;
        tb376fc_cam_zero_volatile(&resp, sizeof(resp));
        resp.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        resp.min_dac     = TB376FC_CAM_VCM_GT9772_DAC_INF;
        resp.max_dac     = TB376FC_CAM_VCM_GT9772_DAC_MACRO;

        if (req.abi_version != 0U && req.abi_version != TB376FC_CAM_IPC_ABI_VERSION) {
            resp.status = TB376FC_CAM_ERR_ARG;
            camXnuCopy(args->structureOutput, &resp, sizeof(resp));
            args->structureOutputSize = sizeof(resp);
            return kIOReturnBadArgument;
        }

        IOLockLock(rt->lock);
        if (!rt->streamActive || rt->ownerClientId != clientId_) {
            const bool busy = rt->streamActive && (rt->ownerClientId != clientId_);
            IOLockUnlock(rt->lock);
            resp.status = busy ? TB376FC_CAM_ERR_BUSY : TB376FC_CAM_ERR_STATE;
            camXnuCopy(args->structureOutput, &resp, sizeof(resp));
            args->structureOutputSize = sizeof(resp);
            return busy ? kIOReturnBusy : kIOReturnNotOpen;
        }
        if (rt->stream.mode.sensor_slot != TB376FC_CAM_SLOT_REAR || !rt->stream.vcm_ready) {
            IOLockUnlock(rt->lock);
            resp.status    = TB376FC_CAM_ERR_STATE;
            resp.vcm_ready = 0U;
            camXnuCopy(args->structureOutput, &resp, sizeof(resp));
            args->structureOutputSize = sizeof(resp);
            return kIOReturnSuccess;
        }
        resp.vcm_ready = 1U;
        if ((req.flags & TB376FC_CAM_IPC_FOCUS_FLAG_QUERY_ONLY) != 0U) {
            resp.applied_dac = rt->pendingFocusValid
                ? static_cast<uint32_t>(rt->pendingFocusDac)
                : static_cast<uint32_t>(__atomic_load_n(&rt->stream.vcm_dac, __ATOMIC_ACQUIRE));
            resp.status = TB376FC_CAM_OK;
        } else {
            const uint32_t lo = ((req.flags & TB376FC_CAM_IPC_FOCUS_FLAG_RAW_RANGE) != 0U)
                ? 0U : TB376FC_CAM_VCM_GT9772_DAC_INF;
            const uint32_t hi = ((req.flags & TB376FC_CAM_IPC_FOCUS_FLAG_RAW_RANGE) != 0U)
                ? TB376FC_CAM_VCM_GT9772_DAC_MAX : TB376FC_CAM_VCM_GT9772_DAC_MACRO;
            uint32_t clamped = req.dac;
            if (clamped < lo) clamped = lo;
            if (clamped > hi) clamped = hi;
            rt->pendingFocusDac   = static_cast<uint16_t>(clamped);
            rt->pendingFocusValid = true;
            resp.applied_dac      = clamped;
            resp.status           = TB376FC_CAM_OK;
            tb376fc_cam_stream_touch_activity(&rt->hwOps, &rt->stream);
        }
        IOLockUnlock(rt->lock);

        camXnuCopy(args->structureOutput, &resp, sizeof(resp));
        args->structureOutputSize = sizeof(resp);
        return kIOReturnSuccess;
    }

    return kIOReturnUnsupported;
}

bool Tb376fcCameraService::start(IOService *provider) {
    if (!IOService::start(provider)) {
        return false;
    }
    setProperty("IOUserClientClass", TB376FC_CAM_IPC_USERCLIENT_NAME);
    setProperty("NativeSandboxGrant", kOSBooleanTrue);
    setProperty("NativeSandboxGrantProcess",
                "Tb376fcCameraExtension,Tb376fcCameraEx,cameracaptured,UVCAssistant");
    setProperty("Tb376fcCamHw", "qcom,tuna-titan975-ifelite");
    setProperty("Tb376fcCamAbiVersion", static_cast<uint64_t>(TB376FC_CAM_IPC_ABI_VERSION), 32U);
    registerService();
    return true;
}

IOReturn Tb376fcCameraService::newUserClient(
    task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties, IOUserClient **handler) {
    if (!handler) {
        return kIOReturnBadArgument;
    }
    *handler = nullptr;
    Tb376fcCameraUserClient *uc = OSTypeAlloc(Tb376fcCameraUserClient);
    if (!uc) {
        return kIOReturnNoMemory;
    }
    if (!uc->initWithTask(owningTask, securityID, type, properties)) {
        uc->release();
        return kIOReturnNotPrivileged;
    }
    if (!uc->attach(this) || !uc->start(this)) {
        uc->detach(this);
        uc->release();
        return kIOReturnError;
    }
    if (tb376fc_cam_should_log_uc_attach(uc->clientId()) != 0) {
        IOLog("[tb376fc-cam] uc attach id=%u\n", static_cast<unsigned>(uc->clientId()));
    }
    *handler = uc;
    return kIOReturnSuccess;
}

bool AppleH6CamIn::start(IOService *provider) {
    if (!IOService::start(provider)) {
        return false;
    }
    /* Intentionally zero flash/torch properties so iPadOS never exposes a fake torch UI. */
    registerService();
    return true;
}

IOReturn AppleH6CamIn::newUserClient(
    task_t /*owningTask*/, void * /*securityID*/, UInt32 /*type*/,
    OSDictionary * /*properties*/, IOUserClient **handler) {
    if (handler) {
        *handler = nullptr;
    }
    return kIOReturnUnsupported;
}

extern "C" int tb376fc_camera_start(void) {
    uint32_t rawArg = 0U;
    if (!PE_parse_boot_argn("tb376fc-cam", &rawArg, sizeof(rawArg))) {
        rawArg = 0U;
    }
    const Tb376fcCamBootMode mode = tb376fc_cam_parse_boot_mode(rawArg);
    if (mode == TB376FC_CAM_MODE_OFF) {
        /* Default 0 = 100% INERT: ZERO threads/MMIO/rails/clocks/SMMU/allocations */
        return 0;
    }
    if (__atomic_exchange_n(&gCamStartOnce, 1U, __ATOMIC_ACQ_REL) != 0U) {
        return tb376fc_cam_status;
    }
    if (__atomic_load_n(&gCamSleepRequested, __ATOMIC_ACQUIRE) != 0U) {
        tb376fc_cam_status = TB376FC_CAM_ERR_SLEEP_ABORT;
        return TB376FC_CAM_ERR_SLEEP_ABORT;
    }

    tb376fc_cam_mode = static_cast<uint32_t>(mode);

    /* Mode 7 (cam=7): On-demand Tb376fcCameraService ONLY (0 MMIO, 0 power, 0 DMA allocs until Open!) */
    if (mode == TB376FC_CAM_MODE_SERVICE) {
        const int src = ensureCameraServiceRegistered();
        tb376fc_cam_status = src;
        return src;
    }

    /* Async post-USB-DBG modes (cam=2 P2A, cam=3 P1A, cam=4 P2B Front, cam=5 P2BR Rear, cam=6 60-frame ring):
     * offload to dedicated worker (~16s delay) so early boot + USB-DBG 05ac:12a8 enumerate cleanly! */
    if (mode == TB376FC_CAM_MODE_PHASE2A ||
        mode == TB376FC_CAM_MODE_PHASE1_ASYNC ||
        mode == TB376FC_CAM_MODE_PHASE2B ||
        mode == TB376FC_CAM_MODE_PHASE2B_REAR ||
        mode == TB376FC_CAM_MODE_RING_SELFTEST) {
        uint32_t cbarArg = 0U;
        uint32_t selArg  = 0U;
        uint32_t modeArg = 0U;
        if (mode == TB376FC_CAM_MODE_PHASE2B ||
            mode == TB376FC_CAM_MODE_PHASE2B_REAR ||
            mode == TB376FC_CAM_MODE_RING_SELFTEST) {
            if (!PE_parse_boot_argn("tb376fc-cam-cbar", &cbarArg, sizeof(cbarArg))) {
                cbarArg = 0U;
            }
        }
        if (mode == TB376FC_CAM_MODE_RING_SELFTEST) {
            if (!PE_parse_boot_argn("tb376fc-cam-sel", &selArg, sizeof(selArg))) {
                selArg = 0U;
            }
            if (!PE_parse_boot_argn("tb376fc-cam-mode", &modeArg, sizeof(modeArg))) {
                modeArg = 0U;
            }
        }
        const bool enableColorBar = (cbarArg != 0U);
        const uintptr_t packed =
            static_cast<uintptr_t>(mode) |
            (enableColorBar ? 0x100U : 0U) |
            ((static_cast<uintptr_t>(selArg) & 0x3U) << 9) |
            ((static_cast<uintptr_t>(modeArg) & 0x3U) << 11);
        const char *tag = asyncModeTag(mode);
        __atomic_store_n(&gCamWorkerRunning, 1U, __ATOMIC_RELEASE);
        thread_t th = nullptr;
        if (kernel_thread_start(camAsyncWorkerEntry, reinterpret_cast<void *>(packed), &th) == KERN_SUCCESS && th) {
            thread_deallocate(th);
            IOLog("[tb376fc-cam] %s async scheduled delay=%ums cbar=%u\n",
                  tag,
                  static_cast<unsigned>(TB376FC_CAM_ASYNC_DELAY_MS),
                  enableColorBar ? 1U : 0U);
            return 0;
        }
        __atomic_store_n(&gCamWorkerRunning, 0U, __ATOMIC_RELEASE);
        tb376fc_cam_status = TB376FC_CAM_ERR_NOMEM;
        IOLog("[tb376fc-cam] %s async thread spawn failed\n", tag);
        return TB376FC_CAM_ERR_NOMEM;
    }

    /* Phase 1 (cam=1): synchronous CCI0 sensor chip-ID probe + force-OFF audit */
    __atomic_store_n(&gCamEverActivated, 1U, __ATOMIC_RELEASE);
    __atomic_store_n(&gCamSleepCleaned, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&gCamInFlight, 1U, __ATOMIC_RELEASE);

    XnuCamCtx *ctx = static_cast<XnuCamCtx *>(IOMallocData(sizeof(XnuCamCtx)));
    if (!ctx) {
        __atomic_store_n(&gCamInFlight, 0U, __ATOMIC_RELEASE);
        tb376fc_cam_status = TB376FC_CAM_ERR_NOMEM;
        IOLog("[tb376fc-cam] start nomem mode=%u\n", static_cast<unsigned>(mode));
        return TB376FC_CAM_ERR_NOMEM;
    }
    tb376fc_cam_zero_volatile(ctx, sizeof(*ctx));

    Tb376fcCamHwOps ops;
    buildHwOps(ctx, nullptr, &ops);
    int rc = TB376FC_CAM_ERR_MMIO;

    if (mode == TB376FC_CAM_MODE_PHASE1) {
        Tb376fcCamPhase1Result *res = static_cast<Tb376fcCamPhase1Result *>(
            IOMallocData(sizeof(Tb376fcCamPhase1Result)));
        if (!res) {
            rc = TB376FC_CAM_ERR_NOMEM;
        } else {
            tb376fc_cam_zero_volatile(res, sizeof(*res));
            if (mapCommonWindows(ctx) &&
                mapMmioWin(ctx, TB376FC_CAM_CCI0_BASE, TB376FC_CAM_CCI0_SIZE)) {
                rc = tb376fc_cam_run_phase1_probe(&ops, &ctx->rails, res);
                tb376fc_cam_rear_id   = res->rear_chip_id;
                tb376fc_cam_front_id  = res->front_chip_id;
                tb376fc_cam_front_src = static_cast<uint32_t>(res->front_source);
                tb376fc_cam_audit_off = res->shutdown.all_off ? 1U : 0U;
                IOLog("[tb376fc-cam] P1 rc=%d rear=0x%04x(%u) front=0x%04x(%u,src=%u) "
                      "t=%d off=%u gdsc=0x%x\n",
                      rc,
                      static_cast<unsigned>(res->rear_chip_id),
                      res->rear_found ? 1U : 0U,
                      static_cast<unsigned>(res->front_chip_id),
                      res->front_found ? 1U : 0U,
                      static_cast<unsigned>(res->front_source),
                      static_cast<int>(res->peak_temp_dc),
                      res->shutdown.all_off ? 1U : 0U,
                      static_cast<unsigned>(res->shutdown.gdscr_rb));
                IOLog("[tb376fc-cam] P1-aud g=%u%u%u%u m=(0x%x,0x%x) c=%u r=%u cfg=0x%x stp=%u reg=0x%x\n",
                      res->shutdown.gpio74_low ? 1U : 0U,
                      res->shutdown.gpio59_low ? 1U : 0U,
                      res->shutdown.gpio28_low ? 1U : 0U,
                      res->shutdown.gpio3_low ? 1U : 0U,
                      static_cast<unsigned>(res->shutdown.mclk0_cbcr_rb),
                      static_cast<unsigned>(res->shutdown.mclk1_cbcr_rb),
                      res->shutdown.gdsc_collapsed ? 1U : 0U,
                      res->shutdown.dedicated_rails_off ? 1U : 0U,
                      static_cast<unsigned>(res->shutdown.cfg_gdscr_rb),
                      static_cast<unsigned>(tb376fc_cam_last_fail_step()),
                      static_cast<unsigned>(tb376fc_cam_last_fail_reg()));
            } else {
                IOLog("[tb376fc-cam] P1 mmio map failed\n");
            }
            IOFreeData(res, sizeof(Tb376fcCamPhase1Result));
        }
    }

    unmapAllWins(ctx);
    IOFreeData(ctx, sizeof(XnuCamCtx));
    tb376fc_cam_status = rc;
    __atomic_store_n(&gCamInFlight, 0U, __ATOMIC_RELEASE);
    return rc;
}

extern "C" void tb376fc_camera_will_sleep(void) {
    __atomic_add_fetch(&gCamSleepEpoch, 1U, __ATOMIC_ACQ_REL);
    __atomic_store_n(&gCamSleepRequested, 1U, __ATOMIC_RELEASE);
    /* Abort any active IOUserClient continuous stream immediately before S2Idle! */
    XnuCamServiceRt *rt = __atomic_load_n(&gCamRt, __ATOMIC_ACQUIRE);
    bool workerStopped = true;
    if (rt && rt->lock) {
        DetachedRingCleanup cln = { nullptr, nullptr, TB376FC_CAM_TEARDOWN_ASYNC_SLEEP };
        IOLockLock(rt->lock);
        if (rt->streamActive || rt->captureRunning || rt->ringBuf.desc != nullptr || rt->ownerClient != nullptr) {
            workerStopped = stopOwnerStreamLocked(rt, &cln, TB376FC_CAM_TEARDOWN_ASYNC_SLEEP);
        }
        IOLockUnlock(rt->lock);
        finishDetachedRingCleanup(&cln);
    }
    if (!workerStopped) {
        /* Fail-closed: never collapse GDSC/clocks/rails underneath a still-running worker thread! */
        IOLog("[tb376fc-cam] sleep shutdown skipped: capture worker active after timeout\n");
        return;
    }
    /* When tb376fc-cam=0 (default) or no hardware was ever powered on, stay 100% INERT! */
    if (__atomic_load_n(&gCamEverActivated, __ATOMIC_ACQUIRE) == 0U) {
        return;
    }
    /* Wait briefly for any in-flight probe to observe sleep_requested and abort */
    for (uint32_t i = 0U; i < 40U; ++i) {
        if (__atomic_load_n(&gCamInFlight, __ATOMIC_ACQUIRE) == 0U) {
            break;
        }
        IOSleep(5U);
    }
    /* Idempotent force-OFF pass (NEVER touches shared ldob2 or ldob4!) */
    if (__atomic_exchange_n(&gCamSleepCleaned, 1U, __ATOMIC_ACQ_REL) != 0U) {
        return;
    }
    XnuCamCtx *ctx = static_cast<XnuCamCtx *>(IOMallocData(sizeof(XnuCamCtx)));
    if (!ctx) {
        return;
    }
    tb376fc_cam_zero_volatile(ctx, sizeof(*ctx));
    if (mapMmioWin(ctx, TB376FC_CAM_RPMH_RSC_BASE,     TB376FC_CAM_RPMH_RSC_SIZE) &&
        mapMmioWin(ctx, TB376FC_CAM_GCC_CAM_WIN_BASE,  TB376FC_CAM_GCC_CAM_WIN_SIZE) &&
        mapMmioWin(ctx, TB376FC_CAM_GCC_MCLK_WIN_BASE, TB376FC_CAM_GCC_MCLK_WIN_SIZE) &&
        mapMmioWin(ctx, TB376FC_CAM_MCLKCC_BASE,       TB376FC_CAM_MCLKCC_SIZE) &&
        mapMmioWin(ctx, TB376FC_CAM_CAMCC_BASE,        TB376FC_CAM_CAMCC_SIZE) &&
        mapMmioWin(ctx, TB376FC_CAM_TLMM_SAFE_BASE,    kCamTlmmSafeMapSize)) {
        Tb376fcCamHwOps ops;
        buildHwOps(ctx, nullptr, &ops);
        Tb376fcCamShutdownAudit audit;
        tb376fc_cam_zero_volatile(&audit, sizeof(audit));
        const int rc = tb376fc_cam_force_shutdown_and_audit(&ops, &ctx->rails, &audit);
        tb376fc_cam_audit_off = audit.all_off ? 1U : 0U;
        IOLog("[tb376fc-cam] sleep shutdown rc=%d off=%u gdsc=0x%x\n",
              rc,
              audit.all_off ? 1U : 0U,
              static_cast<unsigned>(audit.gdscr_rb));
    }
    unmapAllWins(ctx);
    IOFreeData(ctx, sizeof(XnuCamCtx));
}
