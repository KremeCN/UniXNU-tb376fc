/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
 * iPadOS 27.0.1 (24A446, xnu-12377.121.6, arm64e)
 *
 * — microSD (`sdhc_2@0x08804000`, `qcom,sdhci-msm-v5`) XNU Driver:
 *   - IOBlockStorageDevice subclass (`Tb376fcSdcardBlockDevice`) compatible with
 *     iPadOS Files app (FAT32/exFAT/APFS), late OSMetaClass registration (0 __mod_init_func),
 *     24A446 arm64e PAC vtable ABI matching `IOStorageFamily-a4f5240a`.
 *   - Staged boot-arg modes `tb376fc-sdcard=`:
 *       0 (default): 100% INERT (0 MMIO, 0 threads, 0 allocs).
 *       1: 100% RO probe (`ops.write32 == nullptr`), exact Phase 1 behavior.
 *       2: Active init + Read-Only IOBlockStorageDevice (`kIOReturnNotWritable` on writes).
 *       3: Active init + Full RW IOBlockStorageDevice (honors `tb376fc-sdcard-ro=1` override).
 *   - Debounced GPIO 39 hotplug worker (250ms awake, 2000ms/parked during screen-off via weak
 *     `tb376fc_a1_screen_is_off()` hook) firing `kIOMessageMediaStateHasChanged`.
 *   - S2Idle sleep/wake persistence via `tb376fc_sdcard_notify_sleep(bool sleeping)`.
 */
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMessage.h>
#include <IOKit/IORegistryEntry.h>
#include <IOKit/IOService.h>
#include <IOKit/storage/IOBlockStorageDevice.h>
#include <IOKit/storage/IOBlockStorageDriver.h>
#include <IOKit/storage/IOStorageDeviceCharacteristics.h>
#include <IOKit/storage/IOStorageProtocolCharacteristics.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/OSReturn.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <sys/mount.h>
#include <sys/vnode.h>

#include "Tb376fcSdcard.h"

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
extern kern_return_t OSKextLoadKextWithIdentifier(const char *identifier);
extern kern_return_t kernel_thread_start(thread_continue_t continuation, void *parameter, thread_t *new_thread);
extern void thread_deallocate(thread_t thread);
extern void tb376fc_sdcard_static_init(void) __asm__("__GLOBAL__sub_I_Tb376fcSdcardXnu.cpp");
extern volatile uint32_t tb376fc_s2idle_current_state __attribute__((weak_import));
extern volatile uint32_t tb376fc_display_dcs_asleep __attribute__((weak_import));
extern volatile uint32_t tb376fc_fp_setup_seen __attribute__((weak_import));

__attribute__((weak)) uint32_t tb376fc_a1_screen_is_off(void) {
    if (&tb376fc_display_dcs_asleep != nullptr &&
        __atomic_load_n(&tb376fc_display_dcs_asleep, __ATOMIC_ACQUIRE) != 0U) {
        return 1U;
    }
    if (&tb376fc_s2idle_current_state != nullptr) {
        const uint32_t st = __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE);
        return (st == 2U || st == 3U) ? 1U : 0U;
    }
    return 0U;
}

volatile int      tb376fc_sd_status       = TB376FC_SD_ERR_DISABLED;
volatile uint32_t tb376fc_sd_mode         = 0U;
volatile uint32_t tb376fc_sd_card_present = 0U;
volatile uint32_t tb376fc_sd_ahb_on       = 0U;
volatile uint32_t tb376fc_sd_sdhc_probed  = 0U;
volatile uint32_t tb376fc_sd_online       = 0U;
volatile uint32_t tb376fc_sd_ro_enforced  = 1U;
volatile uint32_t tb376fc_sd_sleep_cycles = 0U;
}

class Tb376fcSdcardBlockDevice;

namespace {

constexpr uint32_t kSdMaxMmioWins  = 11U;
constexpr uint32_t kSdBounceBlocks = 64U;
constexpr size_t   kSdBounceBytes  = static_cast<size_t>(kSdBounceBlocks) * TB376FC_SD_SECTOR_BYTES;

struct SdMmioWin {
    IODeviceMemory *mem;
    IOMemoryMap    *map;
    uint64_t        phys;
    uint64_t        bytes;
    uintptr_t       virt;
};

struct SdXnuRt {
    IOLock                   *hwLock;
    IOLock                   *wakeLock;
    SdMmioWin                 wins[kSdMaxMmioWins];
    uint32_t                  winCount;
    Tb376fcSdHwOps            ops;
    Tb376fcSdBlockDev         bdev;
    Tb376fcSdHotplugState     hp;
    Tb376fcSdActiveResult     lastAct;
    Tb376fcSdcardBlockDevice *blockDev;
    Tb376fcSdBootMode         mode;
    bool                      mmioReadOnly;
    bool                      configReadOnly;
    bool                      mediaOnline;
    bool                      mediaChanged;
    uint32_t                  mediaGen;
    uint32_t                  diagMediaStateLogs;
    uint32_t                  diagIoLogs;
    uint32_t                  diagPartIoLogs;
    uint32_t                  diagIoErrLogs;
    uint32_t                  diagIoErrCount;
    uint32_t                  diagSumLogs;
    uint64_t                  diagTotalReads;
    uint64_t                  diagTotalBlocks;
    uint64_t                  diagMaxLba;
    uint64_t                  diagLastSumReads;
    uint64_t                  diagLastIoNs;
    uint64_t                  diagFirstIoBurstNs;
    uint64_t                  diagFpSetupNs;
    uint64_t                  remountOnlineNs;
    uint64_t                  diagLastRemountCheckNs;
    bool                      diagLifsLogged;
    bool                      remountEnabled;
    bool                      remountAttempted;
    bool                      diagPostRemountSnapLogged;
    uint32_t                  activeIoCount;
    uint32_t                  diagDemandResumes;
    volatile uint32_t         sleepingFlag;
    volatile uint32_t         stopWorker;
    volatile uint32_t         wakePending;
    uint32_t                  wakeToken;
    uint8_t                   bounceBuf[kSdBounceBytes];
};

uint32_t gSdStartOnce = 0U;
uint32_t gSdMetaState = 0U; /* 0=uninit, 1=in-progress, 2=ready, 3=failed */
SdXnuRt *gSdRt        = nullptr;

static bool mapWin(SdXnuRt *rt, uint64_t phys, uint64_t bytes) {
    if (!rt || rt->winCount >= kSdMaxMmioWins || bytes == 0ULL) return false;
    if (tb376fc_sd_is_forbidden_pa(phys, bytes)) return false;
    SdMmioWin *w = &rt->wins[rt->winCount];
    tb376fc_sd_zero_volatile(w, sizeof(*w));
    w->mem = IODeviceMemory::withRange(
        static_cast<IOPhysicalAddress>(phys),
        static_cast<IOPhysicalLength>(bytes));
    if (!w->mem) return false;
    w->map = w->mem->map(kIOMapAnywhere | kIOMapInhibitCache);
    if (!w->map || !w->map->getVirtualAddress() || w->map->getLength() < bytes) {
        OSSafeReleaseNULL(w->map);
        OSSafeReleaseNULL(w->mem);
        return false;
    }
    w->phys  = phys;
    w->bytes = bytes;
    w->virt  = static_cast<uintptr_t>(w->map->getVirtualAddress());
    rt->winCount += 1U;
    return true;
}

static void unmapWins(SdXnuRt *rt) {
    if (!rt) return;
    for (uint32_t i = 0U; i < rt->winCount; ++i) {
        rt->wins[i].virt  = 0U;
        rt->wins[i].phys  = 0ULL;
        rt->wins[i].bytes = 0ULL;
        OSSafeReleaseNULL(rt->wins[i].map);
        OSSafeReleaseNULL(rt->wins[i].mem);
    }
    rt->winCount = 0U;
}

static bool findVa(const SdXnuRt *rt, uint64_t pa, uint64_t width, uintptr_t *outVa) {
    if (!rt || !outVa || (width != 1ULL && width != 2ULL && width != 4ULL)) return false;
    if ((pa & (width - 1ULL)) != 0ULL || tb376fc_sd_is_forbidden_pa(pa, width)) return false;
    for (uint32_t i = 0U; i < rt->winCount; ++i) {
        const SdMmioWin *w = &rt->wins[i];
        if (w->virt != 0U && w->bytes >= width && pa >= w->phys && (pa - w->phys) <= (w->bytes - width)) {
            *outVa = w->virt + static_cast<uintptr_t>(pa - w->phys);
            return true;
        }
    }
    return false;
}

static int xnuRead32(void *raw, uint64_t pa, uint32_t *outVal) {
    const SdXnuRt *rt = static_cast<const SdXnuRt *>(raw);
    uintptr_t va = 0U;
    if (!outVal || !findVa(rt, pa, 4ULL, &va)) return TB376FC_SD_ERR_MMIO;
    if (rt->mmioReadOnly && !tb376fc_sd_is_allowed_ro_pa(pa, 4ULL)) return TB376FC_SD_ERR_FORBIDDEN_PA;
    *outVal = *reinterpret_cast<volatile const uint32_t *>(va);
    return TB376FC_SD_OK;
}

static int xnuWrite32(void *raw, uint64_t pa, uint32_t val) {
    const SdXnuRt *rt = static_cast<const SdXnuRt *>(raw);
    uintptr_t va = 0U;
    if (!rt || rt->mmioReadOnly || !findVa(rt, pa, 4ULL, &va)) return TB376FC_SD_ERR_MMIO;
    *reinterpret_cast<volatile uint32_t *>(va) = val;
    return TB376FC_SD_OK;
}

static int xnuWrite16(void *raw, uint64_t pa, uint16_t val) {
    const SdXnuRt *rt = static_cast<const SdXnuRt *>(raw);
    uintptr_t va = 0U;
    if (!rt || rt->mmioReadOnly || !findVa(rt, pa, 2ULL, &va)) return TB376FC_SD_ERR_MMIO;
    *reinterpret_cast<volatile uint16_t *>(va) = val;
    return TB376FC_SD_OK;
}

static int xnuWrite8(void *raw, uint64_t pa, uint8_t val) {
    const SdXnuRt *rt = static_cast<const SdXnuRt *>(raw);
    uintptr_t va = 0U;
    if (!rt || rt->mmioReadOnly || !findVa(rt, pa, 1ULL, &va)) return TB376FC_SD_ERR_MMIO;
    *reinterpret_cast<volatile uint8_t *>(va) = val;
    return TB376FC_SD_OK;
}

static int xnuReadFifo32(void *raw, uint64_t pa, uint8_t *dst, uint32_t wordCount) {
    const SdXnuRt *rt = static_cast<const SdXnuRt *>(raw);
    uintptr_t va = 0U;
    if (!dst || wordCount == 0U || !findVa(rt, pa, 4ULL, &va)) return TB376FC_SD_ERR_MMIO;
    if (rt->mmioReadOnly && !tb376fc_sd_is_allowed_ro_pa(pa, 4ULL)) return TB376FC_SD_ERR_FORBIDDEN_PA;
    volatile const uint32_t *reg = reinterpret_cast<volatile const uint32_t *>(va);
    for (uint32_t w = 0U; w < wordCount; ++w) {
        const uint32_t word = *reg;
        const size_t off = static_cast<size_t>(w) * 4U;
        dst[off + 0U] = static_cast<uint8_t>(word & 0xffU);
        dst[off + 1U] = static_cast<uint8_t>((word >> 8U) & 0xffU);
        dst[off + 2U] = static_cast<uint8_t>((word >> 16U) & 0xffU);
        dst[off + 3U] = static_cast<uint8_t>((word >> 24U) & 0xffU);
    }
    return TB376FC_SD_OK;
}

static void logInitFailureLocked(const char *ctx, int rc, const Tb376fcSdActiveResult *act) {
    if (rc == TB376FC_SD_OK || !act) return;
    const Tb376fcSdFailDiag *f = &act->fail;
    IOLog("[tb376fc-sdcard] %s-fail rc=%d stg=%u cmd=%d c8=%d ps=0x%x ist=0x%x clk=0x%x pwr=0x%x vs=0x%x dll=0x%x ien=0x%x a41i=%u inh=%u\n",
          ctx, rc, act->stage, static_cast<int>(f->cmd), static_cast<int>(f->cmd8_rc),
          f->pstate, f->ist, f->clk, f->pwr, f->vspec, f->dll_cfg,
          f->ist_en, f->acmd41_iter, f->cmd_inh_seen);
    IOLog("[tb376fc-sdcard] %s-hw apps=0x%x rcg=%x/%x mnd=%x/%x/%x pin=%x/%x rpmh=%d(%u,%x,%x) pc=0x%x\n",
          ctx, f->gcc_apps, f->gcc_cmd_rcgr, f->gcc_cfg_rcgr,
          f->gcc_m, f->gcc_n, f->gcc_d, f->tlmm_clk, f->tlmm_cmd,
          static_cast<int>(f->rpmh_rc), f->rpmh_tcs, f->rpmh_irq_st, f->rpmh_cmd_st, f->pwrctl_st);
}

static void xnuBarrier(void *) {
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

static void xnuUdelay(void *, uint32_t us) {
    if (us > 0U) IODelay(us);
}

static void xnuMsleep(void *, uint32_t ms) {
    if (ms > 0U) IOSleep(ms);
}

static void sdWakeWorker(SdXnuRt *rt) {
    if (!rt) return;
    __atomic_store_n(&rt->wakePending, 1U, __ATOMIC_RELEASE);
    IOLock *wk = rt->wakeLock;
    if (wk) {
        IOLockLock(wk);
        IOLockWakeup(wk, &rt->wakeToken, false);
        IOLockUnlock(wk);
    }
}

static void sdSleepWorkerInterruptible(SdXnuRt *rt, uint32_t waitMs) {
    if (!rt || waitMs == 0U) return;
    IOLock *wk = rt->wakeLock;
    if (!wk) {
        IOSleep((waitMs == TB376FC_SD_HOTPLUG_WAIT_INDEFINITE) ? TB376FC_SD_HOTPLUG_POLL_SLEEP_MS : waitMs);
        return;
    }
    const bool indefinite = (waitMs == TB376FC_SD_HOTPLUG_WAIT_INDEFINITE);
    uint64_t deadline = 0ULL;
    if (!indefinite) {
        clock_interval_to_deadline(waitMs, kMillisecondScale, &deadline);
    }
    IOLockLock(wk);
    const uint32_t curSleeping = __atomic_load_n(&rt->sleepingFlag, __ATOMIC_ACQUIRE);
    const uint32_t curSusp = __atomic_load_n(&rt->bdev.suspended, __ATOMIC_ACQUIRE);
    const bool stillParked = !indefinite || (curSleeping != 0U && curSusp != 0U);
    if (__atomic_load_n(&rt->stopWorker, __ATOMIC_ACQUIRE) == 0U &&
        __atomic_exchange_n(&rt->wakePending, 0U, __ATOMIC_ACQ_REL) == 0U &&
        stillParked) {
        if (indefinite) {
            (void)IOLockSleep(wk, &rt->wakeToken, THREAD_UNINT);
        } else {
            (void)IOLockSleepDeadline(wk, &rt->wakeToken, deadline, THREAD_UNINT);
        }
        __atomic_store_n(&rt->wakePending, 0U, __ATOMIC_RELEASE);
    }
    IOLockUnlock(wk);
}

static uint64_t xnuNowNs(void *) {
    uint64_t ns = 0ULL;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}

static IOReturn mapSdError(int rc) {
    switch (rc) {
        case TB376FC_SD_OK:               return kIOReturnSuccess;
        case TB376FC_SD_ERR_READ_ONLY:    return kIOReturnNotWritable;
        case TB376FC_SD_ERR_NO_CARD:      return kIOReturnNoMedia;
        case TB376FC_SD_ERR_SUSPENDED:    return kIOReturnNotReady;
        case TB376FC_SD_ERR_ARG:
        case TB376FC_SD_ERR_RANGE:        return kIOReturnBadArgument;
        case TB376FC_SD_ERR_CMD_TIMEOUT:
        case TB376FC_SD_ERR_DATA_TIMEOUT:
        case TB376FC_SD_ERR_BUSY_TIMEOUT: return kIOReturnTimeout;
        default:                          return kIOReturnIOError;
    }
}

static const OSMetaClass *lookupMeta(const char *name) {
    const OSSymbol *sym = OSSymbol::withCString(name);
    if (!sym) return nullptr;
    const OSMetaClass *meta = OSMetaClass::getMetaClassWithName(sym);
    sym->release();
    return meta;
}

static bool ensureSdMetaRegistered(void) {
    const uint32_t st = __atomic_load_n(&gSdMetaState, __ATOMIC_ACQUIRE);
    if (st == 2U) return true;
    if (st == 3U) return false;
    if (lookupMeta("Tb376fcSdcardBlockDevice") != nullptr) {
        __atomic_store_n(&gSdMetaState, 2U, __ATOMIC_RELEASE);
        return true;
    }
    uint32_t expected = 0U;
    if (!__atomic_compare_exchange_n(&gSdMetaState, &expected, 1U, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        while (__atomic_load_n(&gSdMetaState, __ATOMIC_ACQUIRE) == 1U) {
            IOSleep(5U);
        }
        return (__atomic_load_n(&gSdMetaState, __ATOMIC_ACQUIRE) == 2U);
    }

    if (lookupMeta("IOBlockStorageDevice") == nullptr) {
        (void)OSKextLoadKextWithIdentifier("com.apple.iokit.IOStorageFamily");
    }
    uint64_t deadline = 0ULL;
    clock_interval_to_deadline(12000U, kMillisecondScale, &deadline);
    while ((lookupMeta("UniXNUBlockStorageDevice") == nullptr ||
            lookupMeta("IOBlockStorageDevice") == nullptr) &&
           mach_absolute_time() < deadline) {
        IOSleep(25U);
    }

    const OSMetaClass *uniBase   = lookupMeta("UniXNUBlockStorageDevice");
    const OSMetaClass *appleBase = lookupMeta("IOBlockStorageDevice");
    if (!uniBase || !appleBase || uniBase != &IOBlockStorageDevice::gMetaClass ||
        uniBase->getSuperClass() != appleBase) {
        IOLog("[tb376fc-sdcard] meta err: base=%p apple=%p exp=%p\n",
              uniBase, appleBase, &IOBlockStorageDevice::gMetaClass);
        __atomic_store_n(&gSdMetaState, 3U, __ATOMIC_RELEASE);
        return false;
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        __atomic_store_n(&gSdMetaState, 3U, __ATOMIC_RELEASE);
        return false;
    }
    if (OSMetaClass::checkModLoad(handle)) {
        tb376fc_sdcard_static_init();
    }
    const bool modOk      = OSMetaClass::checkModLoad(handle);
    const OSReturn postRc = OSMetaClass::postModLoad(handle);
    const OSMetaClass *ourMeta = lookupMeta("Tb376fcSdcardBlockDevice");
    if (!modOk || postRc != kOSReturnSuccess || !ourMeta || ourMeta->getSuperClass() != uniBase) {
        IOLog("[tb376fc-sdcard] meta postModLoad err ok=%d rc=0x%x\n",
              modOk ? 1 : 0, static_cast<unsigned>(postRc));
        __atomic_store_n(&gSdMetaState, 3U, __ATOMIC_RELEASE);
        return false;
    }
    __atomic_store_n(&gSdMetaState, 2U, __ATOMIC_RELEASE);
    return true;
}

static void formatProductLabel(char dst[32], const Tb376fcSdCid *cid) {
    static const char kBase[] = "TB376FC microSD";
    size_t pos = 0U;
    for (size_t i = 0U; kBase[i] != '\0' && pos < 31U; ++i) {
        dst[pos++] = kBase[i];
    }
    if (cid && cid->pnm[0] >= 0x20 && cid->pnm[0] <= 0x7e && pos + 8U < 31U) {
        dst[pos++] = ' ';
        dst[pos++] = '(';
        for (size_t i = 0U; i < 5U && cid->pnm[i] != '\0' && pos < 30U; ++i) {
            const char c = cid->pnm[i];
            if (c >= 0x20 && c <= 0x7e) {
                dst[pos++] = c;
            }
        }
        dst[pos++] = ')';
    }
    dst[pos] = '\0';
}

static bool isEffectiveReadOnlyLocked(const SdXnuRt *rt) {
    if (!rt) return true;
    return rt->configReadOnly ||
           (rt->bdev.read_only != 0U) ||
           (rt->bdev.card.csd.perm_write_protect != 0U) ||
           (rt->bdev.card.csd.tmp_write_protect != 0U);
}

static bool strEq(const char *a, const char *b) {
    if (!a || !b) return false;
    while (*a != '\0' && *a == *b) {
        ++a;
        ++b;
    }
    return (*a == *b);
}

static void copyCStr(char *dst, size_t dstCap, const char *src) {
    if (!dst || dstCap == 0U) return;
    size_t i = 0U;
    if (src) {
        while (i + 1U < dstCap && src[i] != '\0') {
            dst[i] = src[i];
            ++i;
        }
    }
    dst[i] = '\0';
}

static void logChildStack(IOService *rootDev) {
    if (!rootDev) return;
    uint32_t drvCnt = 0U;
    uint32_t schCnt = 0U;
    uint32_t medCnt = 0U;
    bool partWr = false;
    char wholeBsd[20];
    char partBsd[20];
    char partHint[24];
    copyCStr(wholeBsd, sizeof(wholeBsd), "none");
    copyCStr(partBsd, sizeof(partBsd), "none");
    copyCStr(partHint, sizeof(partHint), "none");

    IORegistryIterator *it = IORegistryIterator::iterateOver(
        rootDev, gIOServicePlane, kIORegistryIterateRecursively);
    if (it) {
        IORegistryEntry *e = nullptr;
        while ((e = it->getNextObject()) != nullptr) {
            const OSMetaClass *mc = e->getMetaClass();
            const char *cls = mc ? mc->getClassName() : nullptr;
            if (strEq(cls, "IOBlockStorageDriver")) {
                drvCnt++;
            } else if (strEq(cls, "IOFDiskPartitionScheme") || strEq(cls, "IOGUIDPartitionScheme")) {
                schCnt++;
            } else if (strEq(cls, "IOMedia")) {
                medCnt++;
                OSObject *wholeObj = e->copyProperty("Whole");
                OSObject *leafObj  = e->copyProperty("Leaf");
                OSObject *bsdObj   = e->copyProperty("BSD Name");
                OSObject *hintObj  = e->copyProperty("Content Hint");
                OSObject *wrObj    = e->copyProperty("Writable");
                OSString *bsdStr   = OSDynamicCast(OSString, bsdObj);
                OSString *hintStr  = OSDynamicCast(OSString, hintObj);
                const bool isWhole = (wholeObj == kOSBooleanTrue);
                const bool isLeaf  = (leafObj == kOSBooleanTrue);
                if (isWhole && bsdStr) {
                    copyCStr(wholeBsd, sizeof(wholeBsd), bsdStr->getCStringNoCopy());
                }
                if (isLeaf && strEq(partBsd, "none")) {
                    if (bsdStr) {
                        copyCStr(partBsd, sizeof(partBsd), bsdStr->getCStringNoCopy());
                    }
                    if (hintStr) {
                        copyCStr(partHint, sizeof(partHint), hintStr->getCStringNoCopy());
                    }
                    partWr = (wrObj == kOSBooleanTrue);
                }
                OSSafeReleaseNULL(wrObj);
                OSSafeReleaseNULL(hintObj);
                OSSafeReleaseNULL(bsdObj);
                OSSafeReleaseNULL(leafObj);
                OSSafeReleaseNULL(wholeObj);
            }
        }
        it->release();
    }
    IOLog("[tb376fc-sdcard] stack drv=%u sch=%u med=%u whole=%s part=%s hint=%s wr=%u\n",
          drvCnt, schCnt, medCnt, wholeBsd, partBsd, partHint, partWr ? 1U : 0U);
}

static void copyTailCStr(char *dst, size_t dstCap, const char *src) {
    if (!dst || dstCap == 0U) return;
    if (!src || src[0] == '\0') {
        copyCStr(dst, dstCap, "none");
        return;
    }
    size_t len = 0U;
    while (src[len] != '\0') {
        ++len;
    }
    const size_t maxChars = dstCap - 1U;
    const char *p = (len > maxChars) ? (src + (len - maxChars)) : src;
    copyCStr(dst, dstCap, p);
}

struct SdLifsSnapState {
    uint32_t lifsCount;
    char     m0[40];
    char     m1[40];
};

static int probeVnodePath(const char *path, vfs_context_t ctx) {
    if (!path || !ctx) return -1;
    vnode_t vp = nullptr;
    const int rc = vnode_lookup(path, 0, &vp, ctx);
    if (rc == 0 && vp != nullptr) {
        vnode_put(vp);
    }
    return rc;
}

}  // namespace

extern "C" {
static int tb376fc_sd_lifs_iter_cb(mount_t mp, void *arg) {
    SdLifsSnapState *st = static_cast<SdLifsSnapState *>(arg);
    if (!mp || !st) return VFS_RETURNED;
    struct vfsstatfs *sfs = vfs_statfs(mp);
    if (sfs && strEq(sfs->f_fstypename, "lifs")) {
        if (st->lifsCount == 0U) {
            copyTailCStr(st->m0, sizeof(st->m0), sfs->f_mntonname);
        } else if (st->lifsCount == 1U) {
            copyTailCStr(st->m1, sizeof(st->m1), sfs->f_mntonname);
        }
        st->lifsCount += 1U;
    }
    return VFS_RETURNED;
}
}

namespace {

static uint32_t readFpSetupSeen(void) {
    if (&tb376fc_fp_setup_seen != nullptr) {
        return __atomic_load_n(&tb376fc_fp_setup_seen, __ATOMIC_ACQUIRE);
    }
    return 0U;
}

static uint32_t countLifsMounts(void) {
    SdLifsSnapState st;
    tb376fc_sd_zero_volatile(&st, sizeof(st));
    (void)vfs_iterate(0, tb376fc_sd_lifs_iter_cb, &st);
    return st.lifsCount;
}

static uint32_t logLiveFilesSnapshot(const char *tag) {
    SdLifsSnapState st;
    tb376fc_sd_zero_volatile(&st, sizeof(st));
    copyCStr(st.m0, sizeof(st.m0), "none");
    copyCStr(st.m1, sizeof(st.m1), "none");
    (void)vfs_iterate(0, tb376fc_sd_lifs_iter_cb, &st);

    vfs_context_t kctx = vfs_context_kernel();
    const int lfRc = probeVnodePath("/private/var/mobile/Library/LiveFiles", kctx);
    const int ldRc = probeVnodePath("/private/var/mobile/Library/Application Support/livefsd", kctx);
    const int stRc = probeVnodePath("/private/var/mobile/Library/Application Support/livefsd/settings.plist", kctx);
    const int upRc = probeVnodePath(
        "/System/Library/PrivateFrameworks/UserFS.framework/PlugIns/userfs_provider.appex", kctx);
    const int fpRc = probeVnodePath("/private/var/mobile/Library/Application Support/FileProvider", kctx);
    const int fuRc = probeVnodePath(
        "/private/var/mobile/Library/Application Support/FileProvider/com.apple.filesystems.UserFS.FileProvider",
        kctx);
    const uint32_t fpUp = readFpSetupSeen();
    IOLog("[tb376fc-sdcard] lifs-%s n=%u m0=%s m1=%s rc(lf=%d ld=%d st=%d up=%d fp=%d fu=%d) fpu=%u\n",
          tag ? tag : "snap", st.lifsCount, st.m0, st.m1, lfRc, ldRc, stRc, upRc, fpRc, fuRc, fpUp);
    return st.lifsCount;
}

}  // namespace

class Tb376fcSdcardBlockDevice : public IOBlockStorageDevice {
    OSDeclareDefaultStructors(Tb376fcSdcardBlockDevice)

    SdXnuRt *rt = nullptr;
    char productStr[32];

public:
    bool initWithRt(SdXnuRt *runtime);
    void updateProductFromCid(const Tb376fcSdCid *cid);
    void publishDeviceCharacteristics();
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    void free() override;

    IOReturn doEjectMedia() override;
    IOReturn doFormatMedia(UInt64) override { return kIOReturnUnsupported; }
    UInt32 doGetFormatCapacities(UInt64 *, UInt32) const override { return 0U; }
    char *getVendorString() override { return const_cast<char *>("Lenovo"); }
    char *getProductString() override { return productStr; }
    char *getRevisionString() override { return const_cast<char *>("1.0"); }
    char *getAdditionalDeviceInfoString() override {
        return const_cast<char *>("SM8735P SDHC2 microSD");
    }
    IOReturn reportBlockSize(UInt64 *value) override {
        if (!value) return kIOReturnBadArgument;
        *value = TB376FC_SD_SECTOR_BYTES;
        return kIOReturnSuccess;
    }
    IOReturn reportEjectability(bool *value) override {
        if (!value) return kIOReturnBadArgument;
        *value = true;
        return kIOReturnSuccess;
    }
    IOReturn reportMaxValidBlock(UInt64 *value) override;
    IOReturn reportMediaState(bool *present, bool *changed) override;
    IOReturn reportRemovability(bool *value) override {
        if (!value) return kIOReturnBadArgument;
        *value = true;
        return kIOReturnSuccess;
    }
    IOReturn reportWriteProtection(bool *value) override;
    IOReturn doSynchronizeCache() override;
    IOReturn doSynchronize(UInt64, UInt64, IOOptionBits) override { return doSynchronizeCache(); }
    IOReturn getWriteCacheState(bool *value) override {
        if (!value) return kIOReturnBadArgument;
        *value = false;
        return kIOReturnSuccess;
    }
    IOReturn setWriteCacheState(bool) override { return kIOReturnUnsupported; }
    IOReturn doAsyncReadWrite(
        IOMemoryDescriptor *buffer, UInt64 block, UInt64 count,
        IOStorageAttributes *attributes, IOStorageCompletion *completion) override;
};

OSDefineMetaClassAndStructors(Tb376fcSdcardBlockDevice, IOBlockStorageDevice)

bool Tb376fcSdcardBlockDevice::initWithRt(SdXnuRt *runtime) {
    if (!IOBlockStorageDevice::init(nullptr) || !runtime) return false;
    rt = runtime;
    formatProductLabel(productStr, nullptr);
    return true;
}

void Tb376fcSdcardBlockDevice::updateProductFromCid(const Tb376fcSdCid *cid) {
    formatProductLabel(productStr, cid);
}

void Tb376fcSdcardBlockDevice::publishDeviceCharacteristics() {
    OSDictionary *devChar = OSDictionary::withCapacity(6);
    OSString *vendor = OSString::withCString("Lenovo");
    OSString *prod   = OSString::withCString(productStr);
    OSString *rev    = OSString::withCString("1.0");
    OSString *medium = OSString::withCString(kIOPropertyMediumTypeSolidStateKey);
    OSNumber *blkSz  = OSNumber::withNumber(TB376FC_SD_SECTOR_BYTES, 32U);
    if (devChar && vendor && prod && rev && medium && blkSz) {
        (void)devChar->setObject(kIOPropertyVendorNameKey, vendor);
        (void)devChar->setObject(kIOPropertyProductNameKey, prod);
        (void)devChar->setObject(kIOPropertyProductRevisionLevelKey, rev);
        (void)devChar->setObject(kIOPropertyMediumTypeKey, medium);
        (void)devChar->setObject(kIOPropertyPhysicalBlockSizeKey, blkSz);
        (void)devChar->setObject(kIOPropertyLogicalBlockSizeKey, blkSz);
        setProperty(kIOPropertyDeviceCharacteristicsKey, devChar);
    }
    OSSafeReleaseNULL(blkSz);
    OSSafeReleaseNULL(medium);
    OSSafeReleaseNULL(rev);
    OSSafeReleaseNULL(prod);
    OSSafeReleaseNULL(vendor);
    OSSafeReleaseNULL(devChar);
}

bool Tb376fcSdcardBlockDevice::start(IOService *provider) {
    if (!IOBlockStorageDevice::start(provider) || !rt) return false;

    /*
     * 24A446 LaunchDaemons (`com.apple.diskarbitrationd.plist`, `com.apple.filesystems.userfsd.plist`)
     * have ONLY 3 on-demand `com.apple.iokit.matching` triggers: USB (`IOUSBHostDevice`),
     * External PCI-Express, and External SATA (`Secure Digital` matches NONE!).
     * XNU `IOService::matchPassive` -> `OSDictionary::isEqualTo` requires `Protocol Characteristics`
     * to have EXACTLY these 2 keys (`Physical Interconnect`="PCI-Express", Location="External").
     */
    OSDictionary *proto = OSDictionary::withCapacity(2);
    OSString *icType = OSString::withCString(kIOPropertyPhysicalInterconnectTypePCIExpress);
    OSString *icLoc  = OSString::withCString(kIOPropertyExternalKey);
    if (proto && icType && icLoc &&
        proto->setObject(kIOPropertyPhysicalInterconnectTypeKey, icType) &&
        proto->setObject(kIOPropertyPhysicalInterconnectLocationKey, icLoc)) {
        setProperty(kIOPropertyProtocolCharacteristicsKey, proto);
    }
    OSSafeReleaseNULL(icLoc);
    OSSafeReleaseNULL(icType);
    OSSafeReleaseNULL(proto);

    publishDeviceCharacteristics();

    OSNumber *maxBlk = OSNumber::withNumber(static_cast<unsigned long long>(kSdBounceBlocks), 64U);
    if (maxBlk) {
        setProperty("IOMaximumBlockCountRead", maxBlk);
        setProperty("IOMaximumBlockCountWrite", maxBlk);
        OSSafeReleaseNULL(maxBlk);
    }
    return true;
}

void Tb376fcSdcardBlockDevice::stop(IOService *provider) {
    if (rt && rt->hwLock) {
        IOLockLock(rt->hwLock);
        rt->mediaOnline = false;
        if (rt->blockDev == this) {
            rt->blockDev = nullptr;
        }
        IOLockUnlock(rt->hwLock);
    }
    IOBlockStorageDevice::stop(provider);
}

void Tb376fcSdcardBlockDevice::free() {
    rt = nullptr;
    IOBlockStorageDevice::free();
}

IOReturn Tb376fcSdcardBlockDevice::reportMaxValidBlock(UInt64 *value) {
    if (!value) return kIOReturnBadArgument;
    if (!rt || !rt->hwLock) return kIOReturnNotReady;
    IOLockLock(rt->hwLock);
    const bool ok = rt->mediaOnline && rt->bdev.initialized != 0U && rt->bdev.card.csd.sector_count > 0ULL;
    const uint64_t maxBlk = ok ? (rt->bdev.card.csd.sector_count - 1ULL) : 0ULL;
    IOLockUnlock(rt->hwLock);
    if (!ok) return kIOReturnNoMedia;
    *value = maxBlk;
    return kIOReturnSuccess;
}

IOReturn Tb376fcSdcardBlockDevice::reportMediaState(bool *present, bool *changed) {
    if (!present) return kIOReturnBadArgument;
    if (!rt || !rt->hwLock) {
        *present = false;
        if (changed) *changed = false;
        return kIOReturnSuccess;
    }
    IOLockLock(rt->hwLock);
    const bool presentNow = rt->mediaOnline && (rt->bdev.initialized != 0U);
    *present = presentNow;
    bool changedNow = false;
    if (changed) {
        changedNow = rt->mediaChanged;
        *changed = changedNow;
        rt->mediaChanged = false;
    }
    const bool roNow = isEffectiveReadOnlyLocked(rt);
    const bool logFirst = (rt->diagMediaStateLogs == 0U);
    if (logFirst) {
        rt->diagMediaStateLogs = 1U;
    }
    IOLockUnlock(rt->hwLock);
    if (logFirst) {
        IOLog("[tb376fc-sdcard] reportMediaState present=%u chg=%u ro=%u\n",
              presentNow ? 1U : 0U, changedNow ? 1U : 0U, roNow ? 1U : 0U);
    }
    return kIOReturnSuccess;
}

IOReturn Tb376fcSdcardBlockDevice::reportWriteProtection(bool *value) {
    if (!value) return kIOReturnBadArgument;
    if (!rt || !rt->hwLock) {
        *value = true;
        return kIOReturnSuccess;
    }
    IOLockLock(rt->hwLock);
    *value = isEffectiveReadOnlyLocked(rt);
    IOLockUnlock(rt->hwLock);
    return kIOReturnSuccess;
}

IOReturn Tb376fcSdcardBlockDevice::doSynchronizeCache() {
    if (!rt || !rt->hwLock) return kIOReturnNotReady;
    IOLockLock(rt->hwLock);
    IOReturn ret = kIOReturnSuccess;
    if (!rt->mediaOnline || rt->bdev.initialized == 0U) {
        ret = kIOReturnNoMedia;
    } else if (rt->bdev.suspended != 0U && !isEffectiveReadOnlyLocked(rt)) {
        ret = kIOReturnNotReady;
    }
    IOLockUnlock(rt->hwLock);
    return ret;
}

IOReturn Tb376fcSdcardBlockDevice::doEjectMedia() {
    if (!rt || !rt->hwLock) return kIOReturnNotReady;
    IOLockLock(rt->hwLock);
    tb376fc_sd_hotplug_mark_ejected(&rt->hp);
    if (rt->bdev.rails_on != 0U) {
        (void)tb376fc_sd_power_down(&rt->ops);
        rt->bdev.rails_on = 0U;
    }
    rt->bdev.initialized = 0U;
    rt->mediaOnline = false;
    rt->mediaChanged = true;
    rt->mediaGen += 1U;
    __atomic_store_n(&tb376fc_sd_online, 0U, __ATOMIC_RELEASE);
    IOLockUnlock(rt->hwLock);
    /* IOBlockStorageDriver::ejectMedia() already decommissioned IOMedia before calling us. */
    return kIOReturnSuccess;
}

IOReturn Tb376fcSdcardBlockDevice::doAsyncReadWrite(
    IOMemoryDescriptor *buffer, UInt64 block, UInt64 count,
    IOStorageAttributes *, IOStorageCompletion *completion) {
    if (!buffer || !completion || !completion->action || count == 0ULL ||
        count > (UINT64_MAX / TB376FC_SD_SECTOR_BYTES) ||
        buffer->getLength() < (count * TB376FC_SD_SECTOR_BYTES)) {
        return kIOReturnBadArgument;
    }
    const IODirection dir = buffer->getDirection();
    const bool isWrite = (dir == kIODirectionOut);
    if (!isWrite && dir != kIODirectionIn) {
        return kIOReturnBadArgument;
    }
    if (!rt || !rt->hwLock) return kIOReturnNotReady;
    if (isWrite && rt->configReadOnly) {
        return kIOReturnNotWritable;
    }

    retain();
    IOLockLock(rt->hwLock);
    if (isWrite && isEffectiveReadOnlyLocked(rt)) {
        IOLockUnlock(rt->hwLock);
        release();
        return kIOReturnNotWritable;
    }
    if (!rt->mediaOnline || rt->bdev.initialized == 0U) {
        IOLockUnlock(rt->hwLock);
        release();
        return kIOReturnNoMedia;
    }
    uint32_t demandResumeLogN = 0U;
    bool didDemandResume = false;
    if (rt->bdev.suspended != 0U) {
        didDemandResume = true;
        /* Transparent demand-resume so background LiveFiles/FAT32 reads during S2Idle never EIO. */
        Tb376fcSdWakeAction wakeAct = TB376FC_SD_WAKE_NOOP;
        const int wakeRc = tb376fc_sd_resume_dev(&rt->bdev, rt->configReadOnly, &wakeAct, &rt->lastAct);
        if (wakeRc == TB376FC_SD_OK && wakeAct == TB376FC_SD_WAKE_PERSISTED) {
            tb376fc_sd_hotplug_init(&rt->hp, 1U);
            tb376fc_sd_card_present = 1U;
            __atomic_store_n(&tb376fc_sd_online, 1U, __ATOMIC_RELEASE);
            __atomic_store_n(&tb376fc_sd_ro_enforced, isEffectiveReadOnlyLocked(rt) ? 1U : 0U, __ATOMIC_RELEASE);
            rt->diagDemandResumes += 1U;
            rt->diagLastIoNs = xnuNowNs(nullptr);
            if (rt->diagDemandResumes <= 8U) {
                demandResumeLogN = rt->diagDemandResumes;
            }
        } else if (wakeAct == TB376FC_SD_WAKE_EJECTED || wakeAct == TB376FC_SD_WAKE_CARD_SWAPPED) {
            const bool swapped = (wakeAct == TB376FC_SD_WAKE_CARD_SWAPPED);
            /* Keep mediaOnline=false across Offline notification so no concurrent Card 1 I/O can hit Card 2! */
            rt->mediaOnline = false;
            rt->mediaChanged = true;
            rt->mediaGen += 1U;
            tb376fc_sd_hotplug_init(&rt->hp, swapped ? 1U : 0U);
            if (swapped) {
                updateProductFromCid(&rt->bdev.card.cid);
            }
            tb376fc_sd_card_present = swapped ? 1U : 0U;
            __atomic_store_n(&tb376fc_sd_online, 0U, __ATOMIC_RELEASE);
            __atomic_store_n(&tb376fc_sd_ro_enforced, isEffectiveReadOnlyLocked(rt) ? 1U : 0U, __ATOMIC_RELEASE);
            if (wakeRc != TB376FC_SD_OK && wakeRc != TB376FC_SD_ERR_NO_CARD) {
                logInitFailureLocked("demand-wake", wakeRc, &rt->lastAct);
            }
            IOLockUnlock(rt->hwLock);
            sdWakeWorker(rt);
            messageClients(kIOMessageMediaStateHasChanged,
                           reinterpret_cast<void *>(static_cast<uintptr_t>(kIOMediaStateOffline)));
            if (swapped) {
                bool bringNewOnline = false;
                IOLockLock(rt->hwLock);
                if (rt->bdev.initialized != 0U && rt->bdev.suspended == 0U &&
                    rt->hp.software_ejected == 0U && rt->blockDev == this) {
                    rt->mediaOnline = true;
                    rt->mediaChanged = true;
                    rt->mediaGen += 1U;
                    __atomic_store_n(&tb376fc_sd_online, 1U, __ATOMIC_RELEASE);
                    __atomic_store_n(&tb376fc_sd_ro_enforced, isEffectiveReadOnlyLocked(rt) ? 1U : 0U, __ATOMIC_RELEASE);
                    bringNewOnline = true;
                }
                IOLockUnlock(rt->hwLock);
                if (bringNewOnline) {
                    publishDeviceCharacteristics();
                    messageClients(kIOMessageMediaStateHasChanged,
                                   reinterpret_cast<void *>(static_cast<uintptr_t>(kIOMediaStateOnline)));
                }
            }
            release();
            return kIOReturnNoMedia;
        } else {
            if (wakeRc != TB376FC_SD_OK) {
                logInitFailureLocked("demand-wake", wakeRc, &rt->lastAct);
            }
            IOLockUnlock(rt->hwLock);
            sdWakeWorker(rt);
            release();
            return kIOReturnNotReady;
        }
        if (isWrite && isEffectiveReadOnlyLocked(rt)) {
            IOLockUnlock(rt->hwLock);
            sdWakeWorker(rt);
            release();
            return kIOReturnNotWritable;
        }
    }
    const uint64_t totalSec = rt->bdev.card.csd.sector_count;
    if (totalSec == 0ULL || block >= totalSec || count > (totalSec - block)) {
        IOLockUnlock(rt->hwLock);
        if (didDemandResume) sdWakeWorker(rt);
        release();
        return kIOReturnBadArgument;
    }

    rt->activeIoCount += 1U;
    const uint32_t startGen = rt->mediaGen;
    uint64_t curLba = block;
    uint64_t rem = count;
    uint64_t bufOff = 0ULL;
    uint32_t head0 = 0U;
    uint32_t head1 = 0U;
    uint32_t headSig = 0U;
    int rc = TB376FC_SD_OK;

    while (rem > 0ULL) {
        const uint32_t chunk = (rem > kSdBounceBlocks) ? kSdBounceBlocks : static_cast<uint32_t>(rem);
        const size_t chunkBytes = static_cast<size_t>(chunk) * TB376FC_SD_SECTOR_BYTES;
        if (isWrite) {
            if (buffer->readBytes(bufOff, rt->bounceBuf, chunkBytes) != chunkBytes) {
                rc = TB376FC_SD_ERR_MMIO;
                break;
            }
            rc = tb376fc_sd_write_blocks(&rt->bdev, curLba, chunk, rt->bounceBuf, chunkBytes);
            if (rc != TB376FC_SD_OK) break;
        } else {
            rc = tb376fc_sd_read_blocks(&rt->bdev, curLba, chunk, rt->bounceBuf, chunkBytes);
            if (rc != TB376FC_SD_OK) break;
            if (bufOff == 0ULL && block >= 16ULL && rt->diagPartIoLogs < 4U) {
                head0 = static_cast<uint32_t>(rt->bounceBuf[0]) |
                        (static_cast<uint32_t>(rt->bounceBuf[1]) << 8U) |
                        (static_cast<uint32_t>(rt->bounceBuf[2]) << 16U) |
                        (static_cast<uint32_t>(rt->bounceBuf[3]) << 24U);
                head1 = static_cast<uint32_t>(rt->bounceBuf[4]) |
                        (static_cast<uint32_t>(rt->bounceBuf[5]) << 8U) |
                        (static_cast<uint32_t>(rt->bounceBuf[6]) << 16U) |
                        (static_cast<uint32_t>(rt->bounceBuf[7]) << 24U);
                headSig = static_cast<uint32_t>(rt->bounceBuf[510]) |
                          (static_cast<uint32_t>(rt->bounceBuf[511]) << 8U);
            }
            if (buffer->writeBytes(bufOff, rt->bounceBuf, chunkBytes) != chunkBytes) {
                rc = TB376FC_SD_ERR_MMIO;
                break;
            }
        }
        curLba += chunk;
        rem -= chunk;
        bufOff += chunkBytes;

        /*
         * SD-SPEED-01: Bound hwLock hold time to <=1 chunk (64 blocks, ~1.4 ms @ 50 MHz)
         * and yield to pending preemption (CoreAudio RT / UI / sleep) between chunks!
         */
        if (rem > 0ULL) {
            IOLockUnlock(rt->hwLock);
            thread_yield_to_preemption();
            IOLockLock(rt->hwLock);
            if (rt->bdev.suspended != 0U) {
                rc = TB376FC_SD_ERR_SUSPENDED;
                break;
            }
            if (!rt->mediaOnline || rt->bdev.initialized == 0U || rt->mediaGen != startGen) {
                rc = TB376FC_SD_ERR_NO_CARD;
                break;
            }
            if (isWrite && isEffectiveReadOnlyLocked(rt)) {
                rc = TB376FC_SD_ERR_READ_ONLY;
                break;
            }
            const uint64_t curTotalSec = rt->bdev.card.csd.sector_count;
            if (curTotalSec == 0ULL || curLba >= curTotalSec || rem > (curTotalSec - curLba)) {
                rc = TB376FC_SD_ERR_RANGE;
                break;
            }
        }
    }

    const uint64_t ioNowNs = xnuNowNs(nullptr);
    rt->diagLastIoNs = ioNowNs;
    if (!isWrite) {
        rt->diagTotalReads += 1ULL;
        if (rc == TB376FC_SD_OK) {
            rt->diagTotalBlocks += count;
            const uint64_t endLba = block + count - 1ULL;
            if (endLba > rt->diagMaxLba) rt->diagMaxLba = endLba;
        } else {
            rt->diagIoErrCount += 1U;
        }
        if (rt->diagFirstIoBurstNs == 0ULL && rt->diagTotalReads >= TB376FC_SD_REMOUNT_MIN_READS) {
            rt->diagFirstIoBurstNs = ioNowNs;
        }
    } else if (rc != TB376FC_SD_OK) {
        rt->diagIoErrCount += 1U;
    }

    uint32_t logIdx = 0U;
    uint32_t logKind = 0U; /* 1=io#, 2=pio#, 3=io-err# */
    if (rc != TB376FC_SD_OK && rt->diagIoErrLogs < 8U) {
        logIdx = ++rt->diagIoErrLogs;
        logKind = 3U;
    } else if (!isWrite && block >= 16ULL && rt->diagPartIoLogs < 4U) {
        logIdx = ++rt->diagPartIoLogs;
        logKind = 2U;
    } else if (rt->diagIoLogs < 4U) {
        logIdx = ++rt->diagIoLogs;
        logKind = 1U;
    }

    if (rt->activeIoCount > 0U) {
        rt->activeIoCount -= 1U;
    }
    IOLockUnlock(rt->hwLock);
    if (didDemandResume) {
        sdWakeWorker(rt);
    }
    if (demandResumeLogN != 0U) {
        IOLog("[tb376fc-sdcard] S2Idle demand-resume rc=0 n=%u\n", demandResumeLogN);
    }
    if (!isWrite && count >= 32ULL) {
        thread_yield_to_preemption();
    }
    if (logKind == 1U) {
        IOLog("[tb376fc-sdcard] io#%u wr=%u lba=%llu cnt=%llu rc=%d bytes=%llu\n",
              logIdx, isWrite ? 1U : 0U,
              static_cast<unsigned long long>(block),
              static_cast<unsigned long long>(count),
              rc, static_cast<unsigned long long>(bufOff));
    } else if (logKind == 2U) {
        IOLog("[tb376fc-sdcard] pio#%u lba=%llu cnt=%llu rc=%d b0=0x%08x b1=0x%08x sig=0x%04x\n",
              logIdx,
              static_cast<unsigned long long>(block),
              static_cast<unsigned long long>(count),
              rc, head0, head1, headSig);
    } else if (logKind == 3U) {
        IOLog("[tb376fc-sdcard] io-err#%u wr=%u lba=%llu cnt=%llu rc=%d bytes=%llu\n",
              logIdx, isWrite ? 1U : 0U,
              static_cast<unsigned long long>(block),
              static_cast<unsigned long long>(count),
              rc, static_cast<unsigned long long>(bufOff));
    }
    completion->action(completion->target, completion->parameter, mapSdError(rc), bufOff);
    release();
    return kIOReturnSuccess;
}

namespace {

static void sdHotplugWorkerThread(void *arg, wait_result_t) {
    SdXnuRt *rt = static_cast<SdXnuRt *>(arg);
    if (!rt || !rt->hwLock) {
        thread_terminate(current_thread());
        return;
    }

    if (!ensureSdMetaRegistered()) {
        tb376fc_sd_status = TB376FC_SD_ERR_NOMEM;
        thread_terminate(current_thread());
        return;
    }

    IOService *root = IOService::getResourceService();
    Tb376fcSdcardBlockDevice *dev = root ? OSTypeAlloc(Tb376fcSdcardBlockDevice) : nullptr;
    if (!dev || !dev->initWithRt(rt) || !dev->attach(root) || !dev->start(root)) {
        if (dev) {
            if (root && dev->getProvider() == root) dev->detach(root);
            dev->release();
        }
        tb376fc_sd_status = TB376FC_SD_ERR_NOMEM;
        IOLog("[tb376fc-sdcard] blockdev attach failed\n");
        thread_terminate(current_thread());
        return;
    }

    /* Initial cold-boot probe (fail-closed: 0 rail/clock writes if no card present!) */
    uint32_t initCd = 0U;
    uint32_t g39Ctl = 0U;
    uint32_t g39Io = 0U;
    IOLockLock(rt->hwLock);
    rt->blockDev = dev;
    (void)xnuRead32(rt, TB376FC_SD_GPIO39_CTL_PA, &g39Ctl);
    (void)xnuRead32(rt, TB376FC_SD_GPIO39_IO_PA, &g39Io);
    (void)tb376fc_sd_check_card_present(&rt->ops, &initCd);
    tb376fc_sd_hotplug_init(&rt->hp, initCd);
    tb376fc_sd_card_present = initCd;
    if (initCd != 0U && rt->bdev.suspended == 0U &&
        __atomic_load_n(&rt->sleepingFlag, __ATOMIC_ACQUIRE) == 0U) {
        const int rc = tb376fc_sd_reinit_card(&rt->ops, rt->configReadOnly, &rt->bdev, &rt->lastAct);
        tb376fc_sd_status = rc;
        tb376fc_sd_ahb_on = rt->lastAct.ro.ahb_clk_on;
        tb376fc_sd_sdhc_probed = rt->lastAct.ro.sdhc_probed;
        if (rc == TB376FC_SD_OK) {
            rt->mediaOnline = true;
            rt->mediaChanged = true;
            rt->mediaGen += 1U;
            dev->updateProductFromCid(&rt->bdev.card.cid);
            __atomic_store_n(&tb376fc_sd_online, 1U, __ATOMIC_RELEASE);
            __atomic_store_n(&tb376fc_sd_ro_enforced, isEffectiveReadOnlyLocked(rt) ? 1U : 0U, __ATOMIC_RELEASE);
        }
        IOLog("[tb376fc-sdcard] mode=%u init rc=%d mb=%u bw=%u clk=%u hs=%u ro=%u mbr=%u p0=0x%x@%u gpt=%u g39=%x/%x\n",
              static_cast<unsigned>(rt->mode), rc, rt->bdev.card.csd.capacity_mb,
              static_cast<unsigned>(rt->bdev.card.bus_width),
              rt->bdev.card.clock_hz / 1000000U,
              static_cast<unsigned>(rt->bdev.card.high_speed),
              isEffectiveReadOnlyLocked(rt) ? 1U : 0U,
              static_cast<unsigned>(rt->lastAct.mbr.valid),
              static_cast<unsigned>(rt->lastAct.mbr.entries[0].part_type),
              rt->lastAct.mbr.entries[0].lba_start,
              rt->lastAct.gpt_read_ok,
              g39Ctl, g39Io);
        if (rc != TB376FC_SD_OK) {
            logInitFailureLocked("init", rc, &rt->lastAct);
        }
    } else {
        if (initCd != 0U) {
            /* Boot entered S2Idle before cold-boot init: keep hp=0 so wake hotplug detects card cleanly */
            tb376fc_sd_hotplug_init(&rt->hp, 0U);
        }
        tb376fc_sd_status = TB376FC_SD_OK;
        IOLog("[tb376fc-sdcard] mode=%u ready (no card, ro=%u, hotplug active) g39_ctl=0x%x g39_io=0x%x\n",
              static_cast<unsigned>(rt->mode), rt->configReadOnly ? 1U : 0U, g39Ctl, g39Io);
    }
    const bool initOnline = (initCd != 0U) && rt->mediaOnline;
    IOLockUnlock(rt->hwLock);

    if (initOnline) {
        dev->publishDeviceCharacteristics();
    }
    dev->registerService();
    IOSleep(2000U);
    logChildStack(dev);

    /* Lightweight debounced GPIO 39 hotplug loop (250ms awake, 2000ms screen-off/re-sleep,
     * 0 Hz indefinite park once S2Idle-suspended with instant IOLockWakeup on wake/demand-I/O) */
    while (__atomic_load_n(&rt->stopWorker, __ATOMIC_ACQUIRE) == 0U) {
        const uint32_t sleeping = __atomic_load_n(&rt->sleepingFlag, __ATOMIC_ACQUIRE);
        const uint32_t suspended = __atomic_load_n(&rt->bdev.suspended, __ATOMIC_ACQUIRE);
        const uint32_t screenOff = (sleeping != 0U || tb376fc_a1_screen_is_off() != 0U) ? 1U : 0U;
        const uint32_t waitMs = tb376fc_sd_hotplug_worker_wait_ms(sleeping, suspended, screenOff);
        sdSleepWorkerInterruptible(rt, waitMs);

        if (__atomic_load_n(&rt->stopWorker, __ATOMIC_ACQUIRE) != 0U) break;
        if (__atomic_load_n(&rt->sleepingFlag, __ATOMIC_ACQUIRE) != 0U) {
            /* Fast path: when already suspended in S2Idle, touch 0 MMIO and 0 locks. */
            if (__atomic_load_n(&rt->bdev.suspended, __ATOMIC_ACQUIRE) != 0U) {
                continue;
            }
            /* If demand-resumed (or deferred/ejected) during S2Idle, re-suspend cleanly:
             * - initialized == 0 (card gone/failed): re-arm suspended=1 immediately for 0 Hz park.
             * - initialized != 0: re-suspend once activeIoCount == 0 and I/O is quiet >= 2s. */
            bool reSuspLogged = false;
            int reSuspRc = TB376FC_SD_OK;
            IOLockLock(rt->hwLock);
            const uint64_t nowNs = xnuNowNs(nullptr);
            if (tb376fc_sd_should_resuspend_in_sleep(
                    __atomic_load_n(&rt->sleepingFlag, __ATOMIC_ACQUIRE),
                    rt->bdev.suspended,
                    rt->bdev.initialized,
                    rt->activeIoCount,
                    nowNs,
                    rt->diagLastIoNs)) {
                reSuspRc = tb376fc_sd_suspend_dev(&rt->bdev);
                reSuspLogged = true;
            }
            IOLockUnlock(rt->hwLock);
            if (reSuspLogged) {
                IOLog("[tb376fc-sdcard] S2Idle re-sleep rc=%d\n", reSuspRc);
            }
            continue;
        }

        uint32_t rawCd = 0U;
        if (tb376fc_sd_check_card_present(&rt->ops, &rawCd) != TB376FC_SD_OK) continue;

        IOLockLock(rt->hwLock);
        if (rt->bdev.suspended != 0U ||
            __atomic_load_n(&rt->sleepingFlag, __ATOMIC_ACQUIRE) != 0U) {
            IOLockUnlock(rt->hwLock);
            continue;
        }
        const Tb376fcSdHotplugEvent ev = tb376fc_sd_hotplug_step(&rt->hp, rawCd);
        if (ev == TB376FC_SD_HP_INSERTED) {
            IOLockUnlock(rt->hwLock);
            IOSleep(150U); /* Contact bounce settle before powering ldob13/ldob23 */
            IOLockLock(rt->hwLock);
            if (rt->bdev.suspended != 0U ||
                __atomic_load_n(&rt->sleepingFlag, __ATOMIC_ACQUIRE) != 0U ||
                __atomic_load_n(&rt->stopWorker, __ATOMIC_ACQUIRE) != 0U) {
                /* Roll back stable_present=0 so card insert is re-detected after S2Idle wake */
                tb376fc_sd_hotplug_init(&rt->hp, 0U);
                IOLockUnlock(rt->hwLock);
                continue;
            }
            const int rc = tb376fc_sd_reinit_card(&rt->ops, rt->configReadOnly, &rt->bdev, &rt->lastAct);
            tb376fc_sd_card_present = (rc == TB376FC_SD_OK || rt->lastAct.ro.card_present != 0U) ? 1U : 0U;
            tb376fc_sd_status = rc;
            tb376fc_sd_ahb_on = rt->lastAct.ro.ahb_clk_on;
            tb376fc_sd_sdhc_probed = rt->lastAct.ro.sdhc_probed;
            const bool nowOnline = (rc == TB376FC_SD_OK);
            if (nowOnline) {
                rt->mediaOnline = true;
                rt->mediaChanged = true;
                rt->mediaGen += 1U;
                dev->updateProductFromCid(&rt->bdev.card.cid);
                __atomic_store_n(&tb376fc_sd_online, 1U, __ATOMIC_RELEASE);
                __atomic_store_n(&tb376fc_sd_ro_enforced, isEffectiveReadOnlyLocked(rt) ? 1U : 0U, __ATOMIC_RELEASE);
            }
            IOLog("[tb376fc-sdcard] hotplug INSERT rc=%d mb=%u bw=%u clk=%u hs=%u ro=%u\n",
                  rc, rt->bdev.card.csd.capacity_mb,
                  static_cast<unsigned>(rt->bdev.card.bus_width),
                  rt->bdev.card.clock_hz / 1000000U,
                  static_cast<unsigned>(rt->bdev.card.high_speed),
                  isEffectiveReadOnlyLocked(rt) ? 1U : 0U);
            if (rc != TB376FC_SD_OK) {
                logInitFailureLocked("insert", rc, &rt->lastAct);
            }
            IOLockUnlock(rt->hwLock);
            if (nowOnline) {
                dev->publishDeviceCharacteristics();
                dev->messageClients(kIOMessageMediaStateHasChanged,
                                    reinterpret_cast<void *>(static_cast<uintptr_t>(kIOMediaStateOnline)));
                IOSleep(1500U);
                logChildStack(dev);
            }
        } else if (ev == TB376FC_SD_HP_REMOVED) {
            const bool wasOnline = rt->mediaOnline;
            if (rt->bdev.rails_on != 0U) {
                (void)tb376fc_sd_power_down(&rt->ops);
                rt->bdev.rails_on = 0U;
            }
            rt->bdev.initialized = 0U;
            rt->mediaOnline = false;
            rt->mediaChanged = true;
            rt->mediaGen += 1U;
            tb376fc_sd_card_present = 0U;
            __atomic_store_n(&tb376fc_sd_online, 0U, __ATOMIC_RELEASE);
            IOLog("[tb376fc-sdcard] hotplug EJECT was_online=%u\n", wasOnline ? 1U : 0U);
            IOLockUnlock(rt->hwLock);
            if (wasOnline) {
                dev->messageClients(kIOMessageMediaStateHasChanged,
                                    reinterpret_cast<void *>(static_cast<uintptr_t>(kIOMediaStateOffline)));
            }
        } else {
            uint32_t sumIdx = 0U;
            uint64_t sumRd = 0ULL;
            uint64_t sumBlk = 0ULL;
            uint64_t sumMax = 0ULL;
            uint32_t sumErr = 0U;
            bool runLifsSnap = false;
            bool runPostRemountSnap = false;
            bool probeRemountLifs = false;
            const uint64_t nowNs = xnuNowNs(nullptr);
            const uint32_t fpSeenNow = readFpSetupSeen();
            if (fpSeenNow != 0U && rt->diagFpSetupNs == 0ULL) {
                rt->diagFpSetupNs = nowNs;
            }
            if (rt->diagSumLogs < 8U && rt->diagTotalReads > rt->diagLastSumReads) {
                if (nowNs >= rt->diagLastIoNs && (nowNs - rt->diagLastIoNs) >= 2000000000ULL) {
                    sumIdx = ++rt->diagSumLogs;
                    sumRd = rt->diagTotalReads;
                    sumBlk = rt->diagTotalBlocks;
                    sumMax = rt->diagMaxLba;
                    sumErr = rt->diagIoErrCount;
                    rt->diagLastSumReads = sumRd;
                    if (!rt->diagLifsLogged && (sumRd >= 100ULL || sumIdx >= 3U)) {
                        rt->diagLifsLogged = true;
                        runLifsSnap = true;
                    }
                }
            }
            if (rt->remountOnlineNs != 0ULL && !rt->diagPostRemountSnapLogged && nowNs >= rt->remountOnlineNs) {
                const uint64_t sinceRemount = nowNs - rt->remountOnlineNs;
                const bool ioQuiet2s = (nowNs >= rt->diagLastIoNs && (nowNs - rt->diagLastIoNs) >= 2000000000ULL);
                if ((sinceRemount >= 6000000000ULL && ioQuiet2s) || sinceRemount >= 15000000000ULL) {
                    rt->diagPostRemountSnapLogged = true;
                    runPostRemountSnap = true;
                }
            }
            if (rt->remountEnabled && !rt->remountAttempted &&
                (rt->diagLastRemountCheckNs == 0ULL ||
                 (nowNs >= rt->diagLastRemountCheckNs && (nowNs - rt->diagLastRemountCheckNs) >= 2000000000ULL))) {
                Tb376fcSdRemountInputs preIn;
                preIn.remount_enabled   = rt->remountEnabled ? 1U : 0U;
                preIn.already_attempted = rt->remountAttempted ? 1U : 0U;
                preIn.media_online      = (rt->mediaOnline && rt->bdev.initialized != 0U) ? 1U : 0U;
                preIn.sleeping          = (__atomic_load_n(&rt->sleepingFlag, __ATOMIC_ACQUIRE) != 0U ||
                                           rt->bdev.suspended != 0U) ? 1U : 0U;
                preIn.screen_off        = screenOff;
                preIn.software_ejected  = rt->hp.software_ejected;
                preIn.lifs_count        = 1U;
                preIn.fp_setup_seen     = fpSeenNow;
                preIn.total_reads       = rt->diagTotalReads;
                preIn.now_ns            = nowNs;
                preIn.last_io_ns        = rt->diagLastIoNs;
                preIn.first_io_burst_ns = rt->diagFirstIoBurstNs;
                preIn.fp_setup_ns       = rt->diagFpSetupNs;
                preIn.active_io_count   = rt->activeIoCount;
                if (tb376fc_sd_should_post_boot_remount(&preIn)) {
                    rt->diagLastRemountCheckNs = nowNs;
                    probeRemountLifs = true;
                }
            }
            IOLockUnlock(rt->hwLock);
            if (sumIdx != 0U) {
                IOLog("[tb376fc-sdcard] io-sum#%u rd=%llu blk=%llu max_lba=%llu err=%u\n",
                      sumIdx,
                      static_cast<unsigned long long>(sumRd),
                      static_cast<unsigned long long>(sumBlk),
                      static_cast<unsigned long long>(sumMax),
                      sumErr);
            }
            if (runLifsSnap) {
                if (logLiveFilesSnapshot("snap") >= 2U) {
                    IOLockLock(rt->hwLock);
                    rt->remountAttempted = true;
                    IOLockUnlock(rt->hwLock);
                }
            }
            if (runPostRemountSnap) {
                (void)logLiveFilesSnapshot("post");
            }
            if (probeRemountLifs) {
                const uint32_t lifsCnt = countLifsMounts();
                bool doRemount = false;
                uint64_t remRd = 0ULL;
                uint32_t quietMs = 0U;
                IOLockLock(rt->hwLock);
                if (lifsCnt >= 2U) {
                    rt->remountAttempted = true;
                } else if (lifsCnt == 1U) {
                    const uint64_t chkNs = xnuNowNs(nullptr);
                    Tb376fcSdRemountInputs realIn;
                    realIn.remount_enabled   = rt->remountEnabled ? 1U : 0U;
                    realIn.already_attempted = rt->remountAttempted ? 1U : 0U;
                    realIn.media_online      = (rt->mediaOnline && rt->bdev.initialized != 0U) ? 1U : 0U;
                    realIn.sleeping          = (__atomic_load_n(&rt->sleepingFlag, __ATOMIC_ACQUIRE) != 0U ||
                                                rt->bdev.suspended != 0U) ? 1U : 0U;
                    realIn.screen_off        = (tb376fc_a1_screen_is_off() != 0U) ? 1U : 0U;
                    realIn.software_ejected  = rt->hp.software_ejected;
                    realIn.lifs_count        = lifsCnt;
                    realIn.fp_setup_seen     = fpSeenNow;
                    realIn.total_reads       = rt->diagTotalReads;
                    realIn.now_ns            = chkNs;
                    realIn.last_io_ns        = rt->diagLastIoNs;
                    realIn.first_io_burst_ns = rt->diagFirstIoBurstNs;
                    realIn.fp_setup_ns       = rt->diagFpSetupNs;
                    realIn.active_io_count   = rt->activeIoCount;
                    if (tb376fc_sd_should_post_boot_remount(&realIn)) {
                        rt->remountAttempted = true;
                        rt->mediaOnline = false;
                        rt->mediaChanged = true;
                        rt->mediaGen += 1U;
                        __atomic_store_n(&tb376fc_sd_online, 0U, __ATOMIC_RELEASE);
                        remRd = rt->diagTotalReads;
                        const uint64_t qMs64 = (chkNs >= rt->diagLastIoNs)
                                                   ? ((chkNs - rt->diagLastIoNs) / 1000000ULL)
                                                   : 0ULL;
                        quietMs = (qMs64 > UINT32_MAX) ? UINT32_MAX : static_cast<uint32_t>(qMs64);
                        doRemount = true;
                    }
                }
                IOLockUnlock(rt->hwLock);
                if (doRemount) {
                    IOLog("[tb376fc-sdcard] post-boot remount lifs=%u fp=%u rd=%llu quiet_ms=%u\n",
                          lifsCnt, fpSeenNow, static_cast<unsigned long long>(remRd), quietMs);
                    dev->messageClients(kIOMessageMediaStateHasChanged,
                                        reinterpret_cast<void *>(static_cast<uintptr_t>(kIOMediaStateOffline)));
                    IOSleep(1500U);
                    bool bringOnline = false;
                    if (__atomic_load_n(&rt->stopWorker, __ATOMIC_ACQUIRE) == 0U &&
                        __atomic_load_n(&rt->sleepingFlag, __ATOMIC_ACQUIRE) == 0U) {
                        uint32_t cdNow = 0U;
                        const bool cdOk = (tb376fc_sd_check_card_present(&rt->ops, &cdNow) == TB376FC_SD_OK &&
                                           cdNow != 0U);
                        IOLockLock(rt->hwLock);
                        if (cdOk && rt->bdev.suspended == 0U && rt->bdev.initialized != 0U &&
                            rt->hp.software_ejected == 0U) {
                            rt->mediaOnline = true;
                            rt->mediaChanged = true;
                            rt->mediaGen += 1U;
                            rt->remountOnlineNs = xnuNowNs(nullptr);
                            __atomic_store_n(&tb376fc_sd_online, 1U, __ATOMIC_RELEASE);
                            bringOnline = true;
                        }
                        IOLockUnlock(rt->hwLock);
                    }
                    if (bringOnline) {
                        dev->publishDeviceCharacteristics();
                        dev->messageClients(kIOMessageMediaStateHasChanged,
                                            reinterpret_cast<void *>(static_cast<uintptr_t>(kIOMediaStateOnline)));
                        IOSleep(1500U);
                        logChildStack(dev);
                    }
                }
            }
        }
    }
    thread_terminate(current_thread());
}

}  // namespace

extern "C" int tb376fc_sdcard_notify_sleep(bool sleeping) {
    SdXnuRt *rt = __atomic_load_n(&gSdRt, __ATOMIC_ACQUIRE);
    if (!rt || !rt->hwLock) {
        return TB376FC_SD_OK;
    }
    if (sleeping) {
        __atomic_store_n(&rt->sleepingFlag, 1U, __ATOMIC_RELEASE);
        IOLockLock(rt->hwLock);
        for (uint32_t wait = 0U; wait < 40U && rt->activeIoCount != 0U; ++wait) {
            if (__atomic_load_n(&rt->sleepingFlag, __ATOMIC_ACQUIRE) == 0U) {
                IOLockUnlock(rt->hwLock);
                return TB376FC_SD_OK;
            }
            IOLockUnlock(rt->hwLock);
            IOSleep(5U);
            IOLockLock(rt->hwLock);
        }
        if (__atomic_load_n(&rt->sleepingFlag, __ATOMIC_ACQUIRE) == 0U) {
            IOLockUnlock(rt->hwLock);
            return TB376FC_SD_OK;
        }
        if (rt->activeIoCount != 0U) {
            const uint32_t pendingIo = rt->activeIoCount;
            IOLockUnlock(rt->hwLock);
            sdWakeWorker(rt);
            IOLog("[tb376fc-sdcard] S2Idle sleep deferred active_io=%u\n", pendingIo);
            return TB376FC_SD_OK;
        }
        const int rc = tb376fc_sd_suspend_dev(&rt->bdev);
        const uint32_t wasInit = rt->bdev.initialized;
        IOLockUnlock(rt->hwLock);
        sdWakeWorker(rt);
        __atomic_fetch_add(&tb376fc_sd_sleep_cycles, 1U, __ATOMIC_RELAXED);
        IOLog("[tb376fc-sdcard] S2Idle sleep rc=%d mounted=%u\n", rc, wasInit);
        return rc;
    }

    IOLockLock(rt->hwLock);
    Tb376fcSdWakeAction action = TB376FC_SD_WAKE_NOOP;
    const int rc = tb376fc_sd_resume_dev(&rt->bdev, rt->configReadOnly, &action, &rt->lastAct);
    Tb376fcSdcardBlockDevice *dev = rt->blockDev;
    if (dev) dev->retain();
    bool reOnlineAfterWake = false;
    if (action == TB376FC_SD_WAKE_PERSISTED) {
        tb376fc_sd_hotplug_init(&rt->hp, 1U);
        tb376fc_sd_card_present = 1U;
        if (!rt->mediaOnline) {
            rt->mediaOnline = true;
            rt->mediaChanged = true;
            rt->mediaGen += 1U;
            reOnlineAfterWake = true;
        }
        __atomic_store_n(&tb376fc_sd_online, 1U, __ATOMIC_RELEASE);
        __atomic_store_n(&tb376fc_sd_ro_enforced, isEffectiveReadOnlyLocked(rt) ? 1U : 0U, __ATOMIC_RELEASE);
    } else if (action == TB376FC_SD_WAKE_EJECTED) {
        rt->mediaOnline = false;
        rt->mediaChanged = true;
        rt->mediaGen += 1U;
        tb376fc_sd_hotplug_init(&rt->hp, 0U);
        tb376fc_sd_card_present = 0U;
        __atomic_store_n(&tb376fc_sd_online, 0U, __ATOMIC_RELEASE);
    } else if (action == TB376FC_SD_WAKE_CARD_SWAPPED) {
        /* Keep mediaOnline=false across Offline notification so stale Card 1 I/O cannot hit Card 2! */
        rt->mediaOnline = false;
        rt->mediaChanged = true;
        rt->mediaGen += 1U;
        tb376fc_sd_hotplug_init(&rt->hp, 1U);
        if (dev) dev->updateProductFromCid(&rt->bdev.card.cid);
        tb376fc_sd_card_present = 1U;
        __atomic_store_n(&tb376fc_sd_online, 0U, __ATOMIC_RELEASE);
        __atomic_store_n(&tb376fc_sd_ro_enforced, isEffectiveReadOnlyLocked(rt) ? 1U : 0U, __ATOMIC_RELEASE);
    }
    if (rc != TB376FC_SD_OK && rc != TB376FC_SD_ERR_NO_CARD) {
        logInitFailureLocked("wake", rc, &rt->lastAct);
    }
    __atomic_store_n(&rt->sleepingFlag, 0U, __ATOMIC_RELEASE);
    IOLockUnlock(rt->hwLock);
    sdWakeWorker(rt);

    if (dev) {
        if (action == TB376FC_SD_WAKE_EJECTED) {
            dev->messageClients(kIOMessageMediaStateHasChanged,
                                reinterpret_cast<void *>(static_cast<uintptr_t>(kIOMediaStateOffline)));
        } else if (action == TB376FC_SD_WAKE_CARD_SWAPPED) {
            dev->messageClients(kIOMessageMediaStateHasChanged,
                                reinterpret_cast<void *>(static_cast<uintptr_t>(kIOMediaStateOffline)));
            bool bringNewOnline = false;
            IOLockLock(rt->hwLock);
            if (rt->bdev.initialized != 0U && rt->bdev.suspended == 0U &&
                rt->hp.software_ejected == 0U && rt->blockDev == dev) {
                rt->mediaOnline = true;
                rt->mediaChanged = true;
                rt->mediaGen += 1U;
                __atomic_store_n(&tb376fc_sd_online, 1U, __ATOMIC_RELEASE);
                __atomic_store_n(&tb376fc_sd_ro_enforced, isEffectiveReadOnlyLocked(rt) ? 1U : 0U, __ATOMIC_RELEASE);
                bringNewOnline = true;
            }
            IOLockUnlock(rt->hwLock);
            if (bringNewOnline) {
                dev->publishDeviceCharacteristics();
                dev->messageClients(kIOMessageMediaStateHasChanged,
                                    reinterpret_cast<void *>(static_cast<uintptr_t>(kIOMediaStateOnline)));
            }
        } else if (reOnlineAfterWake) {
            dev->publishDeviceCharacteristics();
            dev->messageClients(kIOMessageMediaStateHasChanged,
                                reinterpret_cast<void *>(static_cast<uintptr_t>(kIOMediaStateOnline)));
        }
        dev->release();
    }
    IOLog("[tb376fc-sdcard] S2Idle wake rc=%d act=%u\n", rc, static_cast<unsigned>(action));
    return rc;
}

extern "C" int tb376fc_sdcard_start(void) {
    if (__atomic_exchange_n(&gSdStartOnce, 1U, __ATOMIC_ACQ_REL) != 0U) {
        return tb376fc_sd_status;
    }

    uint32_t rawMode = 0U;
    (void)PE_parse_boot_argn("tb376fc-sdcard", &rawMode, sizeof(rawMode));
    const Tb376fcSdBootMode mode = tb376fc_sd_parse_boot_mode(rawMode);
    tb376fc_sd_mode = static_cast<uint32_t>(mode);
    if (mode == TB376FC_SD_MODE_OFF) {
        tb376fc_sd_status = TB376FC_SD_ERR_DISABLED;
        return TB376FC_SD_OK;
    }

    SdXnuRt *rt = static_cast<SdXnuRt *>(IOMallocData(sizeof(SdXnuRt)));
    if (!rt) {
        tb376fc_sd_status = TB376FC_SD_ERR_NOMEM;
        IOLog("[tb376fc-sdcard] alloc failed\n");
        return TB376FC_SD_ERR_NOMEM;
    }
    tb376fc_sd_zero_volatile(rt, sizeof(*rt));
    rt->mode = mode;
    rt->mmioReadOnly = (mode == TB376FC_SD_MODE_RO_PROBE);

    uint32_t roOverride = 0U;
    (void)PE_parse_boot_argn("tb376fc-sdcard-ro", &roOverride, sizeof(roOverride));
    rt->configReadOnly = tb376fc_sd_resolve_effective_ro(mode, roOverride);
    tb376fc_sd_ro_enforced = rt->configReadOnly ? 1U : 0U;

    uint32_t remountArg = 1U;
    (void)PE_parse_boot_argn("tb376fc-sdcard-remount", &remountArg, sizeof(remountArg));
    rt->remountEnabled = (remountArg != 0U);

    uint32_t hsArg = 1U;
    (void)PE_parse_boot_argn("tb376fc-sdcard-hs", &hsArg, sizeof(hsArg));

    bool mapped =
        mapWin(rt, TB376FC_SD_GPIO39_PAGE_PA, TB376FC_SD_PAGE_SIZE) &&
        mapWin(rt, TB376FC_SD_GCC_SDCC2_WIN_PA, TB376FC_SD_GCC_SDCC2_WIN_SIZE) &&
        mapWin(rt, TB376FC_SD_SDHC2_BASE, TB376FC_SD_SDHC2_SIZE);
    if (mapped && mode != TB376FC_SD_MODE_RO_PROBE) {
        mapped =
            mapWin(rt, TB376FC_SD_RPMH_RSC_BASE, TB376FC_SD_RPMH_RSC_SIZE) &&
            mapWin(rt, TB376FC_SD_GPIO_PAGE_PA(TB376FC_SD_GPIO_DATA2), TB376FC_SD_PAGE_SIZE) &&
            mapWin(rt, TB376FC_SD_GPIO_PAGE_PA(TB376FC_SD_GPIO_DATA3), TB376FC_SD_PAGE_SIZE) &&
            mapWin(rt, TB376FC_SD_GPIO_PAGE_PA(TB376FC_SD_GPIO_CMD),   TB376FC_SD_PAGE_SIZE) &&
            mapWin(rt, TB376FC_SD_GPIO_PAGE_PA(TB376FC_SD_GPIO_CLK),   TB376FC_SD_PAGE_SIZE) &&
            mapWin(rt, TB376FC_SD_GPIO_PAGE_PA(TB376FC_SD_GPIO_DATA0), TB376FC_SD_PAGE_SIZE) &&
            mapWin(rt, TB376FC_SD_GPIO_PAGE_PA(TB376FC_SD_GPIO_DATA1), TB376FC_SD_PAGE_SIZE);
    }
    if (!mapped) {
        unmapWins(rt);
        IOFreeData(rt, sizeof(SdXnuRt));
        tb376fc_sd_status = TB376FC_SD_ERR_MMIO;
        IOLog("[tb376fc-sdcard] mode=%u map failed\n", static_cast<unsigned>(mode));
        return TB376FC_SD_ERR_MMIO;
    }

    rt->ops.ctx         = rt;
    rt->ops.read32      = xnuRead32;
    rt->ops.write32     = rt->mmioReadOnly ? nullptr : xnuWrite32;
    rt->ops.barrier     = xnuBarrier;
    rt->ops.udelay      = xnuUdelay;
    rt->ops.msleep      = xnuMsleep;
    rt->ops.now_ns      = xnuNowNs;
    rt->ops.write16     = rt->mmioReadOnly ? nullptr : xnuWrite16;
    rt->ops.write8      = rt->mmioReadOnly ? nullptr : xnuWrite8;
    rt->ops.read_fifo32 = xnuReadFifo32;
    rt->ops.disable_hs  = (hsArg == 0U) ? 1U : 0U;
    rt->bdev.ops        = &rt->ops;
    rt->bdev.read_only  = rt->configReadOnly ? 1U : 0U;

    /* Mode 1: exact 100% RO one-shot probe (0 writes, 0 threads, clean unmap/free) */
    if (mode == TB376FC_SD_MODE_RO_PROBE) {
        Tb376fcSdRoProbeResult ro;
        const int rc = tb376fc_sd_run_ro_probe(&rt->ops, &ro);
        tb376fc_sd_card_present = ro.card_present;
        tb376fc_sd_ahb_on = ro.ahb_clk_on;
        tb376fc_sd_sdhc_probed = ro.sdhc_probed;
        tb376fc_sd_status = rc;
        IOLog("[tb376fc-sdcard] RO rc=%d cd=%u(in=%u ctl=0x%x) gcc(bcr=0x%x ahb=0x%x apps=0x%x) sdhc=%u(ver=0x%x mci=0x%x)\n",
              rc, ro.card_present, ro.gpio39_in, ro.gpio39_ctl,
              ro.gcc_bcr, ro.gcc_ahb_cbcr, ro.gcc_apps_cbcr,
              ro.sdhc_probed, ro.sdhci_host_ver, ro.msm_mci_ver);
        unmapWins(rt);
        IOFreeData(rt, sizeof(SdXnuRt));
        return rc;
    }

    /* Modes 2 (RO Files) and 3 (RW Files, honoring -ro=1): persistent IOBlockStorageDevice + hotplug */
    rt->hwLock = IOLockAlloc();
    rt->wakeLock = IOLockAlloc();
    if (!rt->hwLock || !rt->wakeLock) {
        if (rt->wakeLock) IOLockFree(rt->wakeLock);
        if (rt->hwLock) IOLockFree(rt->hwLock);
        unmapWins(rt);
        IOFreeData(rt, sizeof(SdXnuRt));
        tb376fc_sd_status = TB376FC_SD_ERR_NOMEM;
        return TB376FC_SD_ERR_NOMEM;
    }

    thread_t th = THREAD_NULL;
    if (kernel_thread_start(sdHotplugWorkerThread, rt, &th) != KERN_SUCCESS || th == THREAD_NULL) {
        IOLockFree(rt->wakeLock);
        IOLockFree(rt->hwLock);
        unmapWins(rt);
        IOFreeData(rt, sizeof(SdXnuRt));
        tb376fc_sd_status = TB376FC_SD_ERR_NOMEM;
        IOLog("[tb376fc-sdcard] worker spawn failed\n");
        return TB376FC_SD_ERR_NOMEM;
    }
    __atomic_store_n(&gSdRt, rt, __ATOMIC_RELEASE);
    thread_deallocate(th);
    return TB376FC_SD_OK;
}
