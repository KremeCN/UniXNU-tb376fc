// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * Lenovo Xiaoxin Pad Pro 13 (TB376FC / SM8735P)
 * Unified UFS 4.0 Storage Driver (Tb376fcUfsStorage)
 * Compiler hygiene: -mgeneral-regs-only, 0 FP/SIMD, 0 __mod_init_func.
 */
#ifndef TB376FC_UFS_HOST_TEST
#include <IOKit/IOBSD.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/storage/IOBlockStorageDevice.h>
#include <IOKit/storage/IOStorageDeviceCharacteristics.h>
#include <kern/clock.h>
#include <kern/task.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSIterator.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/crypto/sha2.h>
#include <pexpert/pexpert.h>
#include <sys/param.h>
#include <sys/types.h>
#include <vm/vm_kern.h>
#include <vm/vm_map.h>
#if defined(XNU_KERNEL_PRIVATE) && XNU_KERNEL_PRIVATE
#include <vm/vm_kern_xnu.h>
#endif

extern "C" {
extern unsigned long gPhysBase, gPhysSize;
extern const struct vr_crypto vr_xnu_crypto;
kern_return_t vm_map_protect(
    vm_map_t map, vm_map_offset_t start, vm_map_offset_t end,
    boolean_t set_max, vm_prot_t new_prot);
extern const uint8_t tb376fc_shngext1_blob[] __attribute__((weak_import));
extern const uint64_t tb376fc_shngext1_bytes __attribute__((weak_import));
extern const uint8_t tb376fc_shngdat1_blob[];
extern const uint64_t tb376fc_shngdat1_bytes;
extern const uint8_t tb376fc_shngfw01_blob[];
extern const uint64_t tb376fc_shngfw01_bytes;
extern void tb376fc_native_ram_block_activate_fallback(void);
extern void tb376fc_native_ram_block_discard_deferred(void);
extern void tb376fc_ufs_persist_worker_start(void);
extern void tb376fc_ufs_persist_wake(void);
}
#else
#include "Tb376fcUfsHostShim.h"
#endif

#include "Tb376fcUfsRoBlock.h"
#include "Tb376fcUfsFormats.h"
#include "Tb376fcStandbyTier1.h"
#include "Tb376fcUfsFastRead.h"

extern "C" {
volatile uint32_t tb376fc_ufs_ro_windows_published = 0;
volatile int tb376fc_ufs_ro_status = -1;
volatile uint64_t tb376fc_ufs_ro_verified_blocks = 0;
volatile uint32_t tb376fc_ufs_ro_integrity_failures = 0;

volatile uint32_t tb376fc_ufs_data_online = 0;
volatile int tb376fc_ufs_data_status = -1;
volatile int32_t tb376fc_ufs_data_decision = 0; /* 0=pending, 1=UFS Data online, -1=RAM fallback */
volatile uint64_t tb376fc_ufs_data_reads = 0;
volatile uint64_t tb376fc_ufs_data_writes = 0;
volatile uint64_t tb376fc_ufs_data_syncs = 0;
volatile uint64_t tb376fc_ufs_data_firewall_rejects = 0;
volatile uint64_t tb376fc_ufs_data_dirty_epoch = 0;

volatile uint32_t tb376fc_ufs_fw_online = 0;
volatile int tb376fc_ufs_fw_status = -1;
volatile uint64_t tb376fc_ufs_fw_reads = 0;
volatile uint32_t tb376fc_ufs_ahit_configured = 0;
volatile uint32_t tb376fc_ufs_ahit_val = 0;
}

class Tb376fcUfsWindowDevice;
class Tb376fcUfsDataWindowDevice;

namespace {

#if defined(TB376FC_UFS_TRUST_ANCHORS_OVERRIDE)
#include <Tb376fcUfsTrustAnchorsOverride.inc>
#else
#include "Tb376fcUfsTrustAnchors.inc"
#endif

struct MappedWindow {
    uint64_t physBase;
    uint64_t bytes;
    IODeviceMemory *mem;
    IOMemoryMap *map;
    uintptr_t virt;
};

struct UfsSlot {
    uint32_t hwSlot;
    uint8_t *ucdVirt;
    uint64_t ucdPhys;
    uint8_t *bufVirt;
    uint64_t bufPhys;
    void *bufHandle;
    size_t bufBytes;
    bool bufNeedsPreFlush;
    bool inUse;
    bool hwSubmitted;
};

struct ControllerOwner {
    IOLock *gate;
    Tb376fcUfsController ctrl;
    uint32_t refCount;
    bool ownsMmio;
    MappedWindow gcc;
    MappedWindow smmu;
    MappedWindow hc;
    MappedWindow phy;
    bool ahitSetupActive;
    Tb376fcUfsH8Diag h8Diag;
    int h8Rc;
    uint32_t ahitLiveLogs;
    uint64_t ahitLastLogNs;

    /* Multi-slot UFSHCI Legacy SDB engine (up to 8 cache-line-isolated slots out of 32) */
    UfsSlot slots[TB376FC_UFS_MAX_HW_SLOTS];
    uint32_t slotCount;
    uint32_t utrdStride;
    uint32_t configuredQd;
    uint32_t syncOptLevel;
    uint8_t *ufsExtraUcdVirt;
    uint64_t ufsExtraUcdPhys;
    void *ufsExtraUcdHandle;
    size_t ufsExtraUcdBytes;
    uint8_t *ufsWriteVirt;
    uint64_t ufsWritePhys;
    void *ufsWriteHandle;
    size_t ufsWriteBytes;

    /* Backward-compatible aliases pointing to slots[0] and slots[1] */
    uint8_t *ufsXferVirt;
    uint64_t ufsXferPhys;
    void *ufsXferHandle;
    size_t ufsXferBytes;
    uint8_t *ufsXfer2Virt;
    uint64_t ufsXfer2Phys;
    void *ufsXfer2Handle;
    size_t ufsXfer2Bytes;
    uint32_t ufsMaxReadBlocks;
    uint8_t rmwBuf[TB376FC_UFS_BLOCK_BYTES];
    void (*cacheClean)(void *ctx, void *va, uint64_t pa, size_t bytes);

    /* Concurrency, strict write/sync/AHIT barrier state, and flush coalescing */
    uint32_t leasedMask;
    uint32_t hwInFlightMask;
    uint32_t activeHwDbrMask;
    uint32_t barrierWaiters;
    volatile uint32_t barrierWaitersAtomic;
    volatile uint32_t quiescingAtomic;
    volatile uint32_t syncHwDbrBitAtomic;
    bool exclusiveActive;
    bool syncInFlight;
    bool quiescing;
    uint32_t syncSlotIdx;
    uint64_t writeSeq;
    uint64_t syncedWriteSeq;
    uint64_t syncInFlightTargetSeq;
    int lastSyncRc;
    uint32_t slotWaitEvent;
    uint32_t barrierWaitEvent;
    uint32_t syncWaitEvent;
    uint32_t syncDoneEvent;
    uint32_t errLogsEmitted;

    /* Compact bounded boot/perf counters (heap-resident: 0 __DATA growth) */
    uint32_t perfPeakHwQd;
    uint32_t perfPeakLeasedQd;
    uint64_t perfReadCmds;
    uint64_t perfReadTotalUs;
    uint64_t perfWriteCmds;
    uint64_t perfSyncHwCmds;
    uint64_t perfSyncCoalesced;
    uint64_t perfSyncTotalUs;
    uint64_t perfReadsDuringSync;
    uint64_t perfSyncSleepSteps;
    uint64_t perfBusyRetries;

    /* P0 SHNGDAT1 Read-Write APFS Data state */
    Tb376fcShngdat1Table dataTbl;
    bool dataWriteEnabled;
    bool dataDirtySinceSync;
    bool dataFua;

    /* P0 SHNGFW01 Read-Only Firmware state */
    Tb376fcShngfw01State fwState;
    Tb376fcShngfw01Entry *fwEntries;
    size_t fwEntriesAllocBytes;
};

ControllerOwner *gGlobalUfsOwner = nullptr;

#ifndef TB376FC_UFS_HOST_TEST
void ufsLockSleep(IOLock *lock, void *event) {
    (void)IOLockSleep(lock, event, THREAD_UNINT);
}

void ufsLockSleepDeadlineUs(IOLock *lock, void *event, uint32_t usec) {
    uint64_t dl = 0ULL;
    clock_interval_to_deadline(usec, kMicrosecondScale, &dl);
    (void)IOLockSleepDeadline(lock, event, dl, THREAD_UNINT);
}

void ufsLockWakeupAll(IOLock *lock, void *event) {
    IOLockWakeup(lock, event, false);
}

uint64_t ufsNowUs() {
    uint64_t ns = 0ULL;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000ULL;
}

uint32_t ufsDetectDcacheLineBytes() {
#if defined(__arm64__) || defined(__aarch64__)
    uint64_t ctr = 0ULL;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uint32_t line = static_cast<uint32_t>(4u) << ((ctr >> 16) & 15u);
    if (line >= 32u && line <= 256u) {
        return line;
    }
#endif
    return 64u;
}
#elif defined(TB376FC_MULTI_SLOT_HOST_SHIM)
void ufsLockSleep(IOLock *lock, void *event) {
    hostIOLockSleep(lock, event);
}

void ufsLockSleepDeadlineUs(IOLock *lock, void *event, uint32_t usec) {
    hostIOLockSleepDeadlineUs(lock, event, usec);
}

void ufsLockWakeupAll(IOLock *lock, void *event) {
    hostIOLockWakeupAll(lock, event);
}

uint64_t ufsNowUs() {
    return hostNowUs();
}

uint32_t ufsDetectDcacheLineBytes() {
    return hostDcacheLineBytes();
}
#else
void ufsLockSleep(IOLock *lock, void *) {
    IOLockUnlock(lock);
    IOLockLock(lock);
}

void ufsLockSleepDeadlineUs(IOLock *lock, void *, uint32_t) {
    IOLockUnlock(lock);
    IOLockLock(lock);
}

void ufsLockWakeupAll(IOLock *, void *) {}

uint64_t ufsNowUs() {
    return 0ULL;
}

uint32_t ufsDetectDcacheLineBytes() {
    return 64u;
}
#endif

constexpr int TB376FC_UFS_ERR_RETRY_BUSY = -99;

void ufsLogSlotError(
    ControllerOwner *owner,
    uint32_t op,
    uint32_t slotIdx,
    uint32_t hwSlot,
    int rc,
    uint32_t ocs,
    uint8_t r0,
    uint8_t r1,
    uint8_t r6,
    uint8_t r7,
    uint8_t sk,
    uint8_t asc,
    uint32_t dbr,
    uint32_t isVal,
    uint32_t sgfsr,
    uint32_t cbfsr) {
#ifndef TB376FC_UFS_HOST_TEST
    if (!owner) return;
    const uint32_t prev = __atomic_fetch_add(&owner->errLogsEmitted, 1u, __ATOMIC_RELAXED);
    if (prev < 8u) {
        IOLog("[tb376fc-ufs-err] op=%u sl=%u hw=%u rc=%d ocs=0x%x r=%02x/%02x/%02x/%02x sk=0x%x/%02x dbr=0x%x is=0x%x sf=0x%x/%x\n",
              static_cast<unsigned>(op), static_cast<unsigned>(slotIdx), static_cast<unsigned>(hwSlot),
              rc, static_cast<unsigned>(ocs),
              static_cast<unsigned>(r0), static_cast<unsigned>(r1),
              static_cast<unsigned>(r6), static_cast<unsigned>(r7),
              static_cast<unsigned>(sk), static_cast<unsigned>(asc),
              static_cast<unsigned>(dbr), static_cast<unsigned>(isVal),
              static_cast<unsigned>(sgfsr), static_cast<unsigned>(cbfsr));
    }
#else
    (void)owner; (void)op; (void)slotIdx; (void)hwSlot; (void)rc; (void)ocs;
    (void)r0; (void)r1; (void)r6; (void)r7; (void)sk; (void)asc;
    (void)dbr; (void)isVal; (void)sgfsr; (void)cbfsr;
#endif
}

void ufsRetryBackoffWait(ControllerOwner *owner, uint32_t delayUs, bool lockGate) {
    if (!owner) return;
    if (lockGate && owner->gate) {
        IOLockLock(owner->gate);
        if (!owner->quiescing) {
            ufsLockSleepDeadlineUs(owner->gate, &owner->slotWaitEvent, delayUs);
        }
        IOLockUnlock(owner->gate);
    } else {
        sm8735UfsUdelay(&owner->ctrl.ops.mmio, delayUs);
    }
}

int writeToIoMemoryDescriptor(void *callerCtx, uint64_t dstOffset, const void *src, size_t bytes) {
    IOMemoryDescriptor *buffer = static_cast<IOMemoryDescriptor *>(callerCtx);
    if (!buffer || bytes > UINT32_MAX) {
        return -1;
    }
    return (buffer->writeBytes(dstOffset, src, bytes) == bytes) ? 0 : -1;
}

IOReturn mapControllerError(int rc) {
    switch (rc) {
        case TB376FC_UFS_OK:
            return kIOReturnSuccess;
        case TB376FC_UFS_ERR_BLOCK_INTEGRITY:
            return kIOReturnNotPrivileged;
        case TB376FC_UFS_ERR_TIMEOUT:
            return kIOReturnTimeout;
        case TB376FC_UFS_ERR_OFFLINE:
            return kIOReturnNotReady;
        case TB376FC_UFS_ERR_ARG:
            return kIOReturnBadArgument;
        case TB376FC_UFS_ERR_RO_REJECTED:
        case TB376FC_UFS_ERR_FIREWALL_DENIED:
            return kIOReturnNotWritable;
        default:
            return kIOReturnIOError;
    }
}

#ifndef TB376FC_UFS_HOST_TEST
bool mapMmioWindow(uint64_t physBase, uint64_t bytes, MappedWindow *out) {
    out->physBase = physBase;
    out->bytes = bytes;
    out->mem = IODeviceMemory::withRange(
        static_cast<IOPhysicalAddress>(physBase),
        static_cast<IOPhysicalLength>(bytes));
    if (!out->mem) return false;
    out->map = out->mem->map(kIOMapAnywhere | kIOMapInhibitCache);
    if (!out->map) {
        OSSafeReleaseNULL(out->mem);
        return false;
    }
    out->virt = static_cast<uintptr_t>(out->map->getVirtualAddress());
    if (!out->virt || out->map->getLength() < bytes) {
        OSSafeReleaseNULL(out->map);
        OSSafeReleaseNULL(out->mem);
        out->virt = 0;
        return false;
    }
    return true;
}

void unmapMmioWindow(MappedWindow *w) {
    w->virt = 0;
    OSSafeReleaseNULL(w->map);
    OSSafeReleaseNULL(w->mem);
}

bool resolveReadAddr(const ControllerOwner *owner, uint64_t physAddr, uintptr_t *outVa) {
    const MappedWindow *wins[4] = { &owner->gcc, &owner->smmu, &owner->hc, &owner->phy };
    for (unsigned i = 0; i < 4u; ++i) {
        const MappedWindow *w = wins[i];
        if (!w->virt || physAddr < w->physBase) continue;
        const uint64_t off = physAddr - w->physBase;
        if (off <= w->bytes - 4ULL && (off & 3ULL) == 0ULL) {
            *outVa = w->virt + static_cast<uintptr_t>(off);
            return true;
        }
    }
    return false;
}

bool isPermittedWriteAddr(const ControllerOwner *owner, uint64_t physAddr, uint32_t value) {
    if (physAddr >= SM8735_UFS_HC_BASE &&
        physAddr <= SM8735_UFS_HC_BASE + SM8735_UFS_HC_WINDOW - 4ULL) {
        const uint64_t off = physAddr - SM8735_UFS_HC_BASE;
        if (off == SM8735_UFS_REG_HCE) return value == 0u;
        if (off == TB376FC_UFS_REG_AHIT) return tb376fc_ufs_ahit_is_valid_value(value) != 0;
        if (owner && owner->ahitSetupActive &&
            (off == TB376FC_UFS_REG_CFG0_OFF ||
             off == TB376FC_UFS_REG_CGC_EN_OFF ||
             off == TB376FC_UFS_REG_AH8_CFG_OFF)) {
            return true;
        }
        return off == SM8735_UFS_REG_UTRLBA ||
               off == SM8735_UFS_REG_UTRLBAU ||
               off == SM8735_UFS_REG_UTRLDBR ||
               off == TB376FC_UFS_REG_UTRLCLR ||
               off == SM8735_UFS_REG_UTRLRSR ||
               off == SM8735_UFS_REG_IS ||
               off == SM8735_UFS_REG_UICCMD ||
               off == SM8735_UFS_REG_UICCMDARG1 ||
               off == SM8735_UFS_REG_UICCMDARG2 ||
               off == SM8735_UFS_REG_UICCMDARG3;
    }
    if (owner && owner->ahitSetupActive &&
        physAddr == TB376FC_UFS_PHY_BASE_PA + TB376FC_UFS_PHY_REG_RX_LINECFG_DIS) {
        return true;
    }
    if (physAddr >= SM8735_APPS_SMMU_BASE &&
        physAddr <= SM8735_APPS_SMMU_BASE + SM8735_APPS_SMMU_WINDOW - 4ULL) {
        if (!owner->ctrl.u0.smmu.planValid || owner->ctrl.u0.smmu.targetSmrSlot < 0 ||
            owner->ctrl.u0.smmu.targetBank < 0) return false;
        const uint32_t slot = static_cast<uint32_t>(owner->ctrl.u0.smmu.targetSmrSlot);
        const uint32_t bank = static_cast<uint32_t>(owner->ctrl.u0.smmu.targetBank);
        const uint64_t gr1Base = owner->ctrl.u0.smmu.pageSize;
        const uint64_t cbBase = (static_cast<uint64_t>(owner->ctrl.u0.smmu.globalPages) + bank) *
                                owner->ctrl.u0.smmu.pageSize;
        const uint64_t off = physAddr - SM8735_APPS_SMMU_BASE;
        return off == SM8735_SMMU_GR0_SMR_BASE + 4ULL * slot ||
               off == SM8735_SMMU_GR0_S2CR_BASE + 4ULL * slot ||
               off == gr1Base + 4ULL * bank ||
               off == gr1Base + SM8735_SMMU_GR1_CBA2R_OFF + 4ULL * bank ||
               off == cbBase + SM8735_SMMU_CB_SCTLR_OFF ||
               off == cbBase + SM8735_SMMU_CB_FSR_OFF;
    }
    return false;
}

int xnuRead32(void *rawCtx, uint64_t physAddr, uint32_t *outVal) {
    const ControllerOwner *owner = static_cast<const ControllerOwner *>(rawCtx);
    uintptr_t va = 0;
    if (!owner || !outVal || !resolveReadAddr(owner, physAddr, &va)) return -1;
    *outVal = *reinterpret_cast<volatile uint32_t *>(va);
    return 0;
}

int xnuWrite32(void *rawCtx, uint64_t physAddr, uint32_t value) {
    const ControllerOwner *owner = static_cast<const ControllerOwner *>(rawCtx);
    uintptr_t va = 0;
    if (!owner || !isPermittedWriteAddr(owner, physAddr, value) || !resolveReadAddr(owner, physAddr, &va)) return -1;
    *reinterpret_cast<volatile uint32_t *>(va) = value;
    return 0;
}

void xnuDsb(void *rawCtx) {
    (void)rawCtx;
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

void xnuUdelay(void *rawCtx, uint32_t usec) {
    (void)rawCtx;
    IODelay(usec);
}

void xnuCacheCleanInvalidate(void *rawCtx, void *va, uint64_t pa, size_t bytes) {
    (void)rawCtx;
    (void)pa;
    if (!va || !bytes) return;
#if defined(__arm64__) || defined(__aarch64__)
    uint64_t ctr = 0;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    uintptr_t line = static_cast<uintptr_t>(4u) << ((ctr >> 16) & 15u);
    if (line < 4u || line > 4096u) line = 64u;
    uintptr_t addr = reinterpret_cast<uintptr_t>(va) & ~(line - 1u);
    const uintptr_t end = reinterpret_cast<uintptr_t>(va) + bytes;
    __asm__ volatile("dsb sy" ::: "memory");
    for (; addr < end; addr += line) {
        __asm__ volatile("dc civac, %0" :: "r"(addr) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

void xnuCacheCleanOnly(void *rawCtx, void *va, uint64_t pa, size_t bytes) {
    (void)rawCtx;
    (void)pa;
    if (!va || !bytes) return;
#if defined(__arm64__) || defined(__aarch64__)
    uint64_t ctr = 0;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    uintptr_t line = static_cast<uintptr_t>(4u) << ((ctr >> 16) & 15u);
    if (line < 4u || line > 4096u) line = 64u;
    uintptr_t addr = reinterpret_cast<uintptr_t>(va) & ~(line - 1u);
    const uintptr_t end = reinterpret_cast<uintptr_t>(va) + bytes;
    __asm__ volatile("dsb sy" ::: "memory");
    for (; addr < end; addr += line) {
        __asm__ volatile("dc cvac, %0" :: "r"(addr) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

int xnuAllocDma(void *rawCtx, size_t bytes, uint64_t physicalMask, uint8_t **outVirt, uint64_t *outPhys, void **outHandle) {
    (void)rawCtx;
    if (!bytes || bytes > UINT32_MAX || !outVirt || !outPhys || !outHandle) return -1;
    const IOOptionBits opts =
        static_cast<IOOptionBits>(kIODirectionInOut) |
        static_cast<IOOptionBits>(kIOMemoryMapperNone) |
        static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous);
    IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, opts, static_cast<mach_vm_size_t>(bytes), physicalMask);
    if (!desc) return -1;
    if (desc->prepare() != kIOReturnSuccess) { desc->release(); return -1; }
    IOByteCount segLen = 0;
    const addr64_t phys = desc->getPhysicalSegment(0, &segLen, kIOMemoryMapperNone);
    uint8_t *virt = static_cast<uint8_t *>(desc->getBytesNoCopy());
    if (!phys || (phys & 0xfffULL) != 0ULL || segLen < bytes || !virt) {
        (void)desc->complete();
        desc->release();
        return -1;
    }
    *outHandle = desc;
    *outVirt = virt;
    *outPhys = static_cast<uint64_t>(phys);
    return 0;
}

void xnuFreeDma(void *rawCtx, void *handle, uint8_t *virt, size_t bytes) {
    (void)rawCtx; (void)virt; (void)bytes;
    IOBufferMemoryDescriptor *desc = static_cast<IOBufferMemoryDescriptor *>(handle);
    if (desc) { (void)desc->complete(); desc->release(); }
}

int xnuAllocSealedRo(void *rawCtx, size_t bytes, uint8_t **outVirt, void **outHandle) {
    (void)rawCtx;
    if (!bytes || !outVirt || !outHandle) return -1;
    vm_offset_t addr = 0;
    const vm_size_t rounded = round_page(static_cast<vm_size_t>(bytes));
    if (rounded < bytes) return -1;
#if defined(XNU_KERNEL_PRIVATE) && XNU_KERNEL_PRIVATE
    if (kmem_alloc(kernel_map, &addr, rounded,
                   static_cast<kma_flags_t>(KMA_KOBJECT | KMA_DATA),
                   VM_KERN_MEMORY_SECURITY) != KERN_SUCCESS) return -1;
#else
    if (kmem_alloc(kernel_map, &addr, rounded) != KERN_SUCCESS) return -1;
#endif
    *outVirt = reinterpret_cast<uint8_t *>(addr);
    *outHandle = reinterpret_cast<void *>(static_cast<uintptr_t>(rounded));
    return 0;
}

int xnuSealRo(void *rawCtx, void *handle, uint8_t *virt, size_t bytes) {
    (void)rawCtx;
    const vm_size_t rounded = static_cast<vm_size_t>(reinterpret_cast<uintptr_t>(handle));
    if (!virt || !bytes || rounded < bytes) return -1;
    const vm_offset_t addr = reinterpret_cast<vm_offset_t>(virt);
    return (vm_map_protect(kernel_map, addr, addr + rounded, TRUE, VM_PROT_READ) == KERN_SUCCESS) ? 0 : -1;
}

void xnuFreeSealedRo(void *rawCtx, void *handle, uint8_t *virt, size_t bytes) {
    (void)rawCtx; (void)bytes;
    const vm_size_t rounded = static_cast<vm_size_t>(reinterpret_cast<uintptr_t>(handle));
    if (virt && rounded) kmem_free(kernel_map, reinterpret_cast<vm_offset_t>(virt), rounded);
}

void *xnuAllocZero(void *rawCtx, size_t bytes) { (void)rawCtx; return bytes ? IOMallocZero(bytes) : nullptr; }
void xnuFreeMem(void *rawCtx, void *ptr, size_t bytes) { (void)rawCtx; if (ptr && bytes) IOFree(ptr, bytes); }
void xnuPanic(void *rawCtx, const char *msg) { (void)rawCtx; panic("%s", msg ? msg : TB376FC_UFS_PANIC_QUIESCE_MSG); }

bool loadBlobFromChosen(const char *prop1, const char *prop2, uint8_t **outCopy, size_t *outLen) {
    *outCopy = nullptr;
    *outLen = 0;
    IORegistryEntry *mm = IORegistryEntry::fromPath("/chosen/memory-map", gIODTPlane);
    if (!mm) return false;
    OSData *range = prop1 ? OSDynamicCast(OSData, mm->getProperty(prop1)) : nullptr;
    if (!range && prop2) range = OSDynamicCast(OSData, mm->getProperty(prop2));
    uint64_t phys = 0, bytes = 0;
    if (range && range->getLength() == 16) {
        const uint8_t *raw = static_cast<const uint8_t *>(range->getBytesNoCopy());
        if (raw) {
            phys = sm8735UfsReadLe64(raw);
            bytes = sm8735UfsReadLe64(raw + 8u);
        }
    }
    mm->release();
    if (!bytes || bytes > (1024ULL * 1024ULL) || phys < gPhysBase || bytes > gPhysSize ||
        phys - gPhysBase > gPhysSize - bytes) return false;
    const uint8_t *src = reinterpret_cast<const uint8_t *>(ml_static_ptovirt(phys));
    if (!src) return false;
    uint8_t *copy = static_cast<uint8_t *>(IOMallocZero(static_cast<size_t>(bytes)));
    if (!copy) return false;
    tb376fc_ufs_fast_copy(copy, src, static_cast<size_t>(bytes));
    *outCopy = copy;
    *outLen = static_cast<size_t>(bytes);
    return true;
}
#endif

bool ufsDmaRangeValid(
    const Tb376fcUfsController *ctrl,
    const uint8_t *virt,
    uint64_t phys,
    size_t bytes,
    uint64_t dmaLimit) {
    if (!virt || phys == 0ULL || (phys & 0xfffULL) != 0ULL || bytes == 0u ||
        phys > UINT64_MAX - bytes || (phys + bytes - 1ULL) > dmaLimit) {
        return false;
    }
    if (!(ctrl->ctrlPhys + ctrl->ctrlBytes <= phys || phys + bytes <= ctrl->ctrlPhys)) {
        return false;
    }
    return true;
}

bool ufsRangesDisjoint(uint64_t aBase, size_t aBytes, uint64_t bBase, size_t bBytes) {
    if (aBytes == 0u || bBytes == 0u) return true;
    return (aBase + aBytes <= bBase) || (bBase + bBytes <= aBase);
}

bool ufsDmaDisjointFromOwner(const ControllerOwner *owner, uint64_t phys, size_t bytes, uint32_t allocatedSlots) {
    if (owner->ufsExtraUcdVirt && !ufsRangesDisjoint(owner->ufsExtraUcdPhys, owner->ufsExtraUcdBytes, phys, bytes)) {
        return false;
    }
    if (owner->ufsWriteVirt && !ufsRangesDisjoint(owner->ufsWritePhys, owner->ufsWriteBytes, phys, bytes)) {
        return false;
    }
    for (uint32_t i = 0u; i < allocatedSlots; ++i) {
        if (owner->slots[i].bufVirt && !ufsRangesDisjoint(owner->slots[i].bufPhys, owner->slots[i].bufBytes, phys, bytes)) {
            return false;
        }
    }
    return true;
}

int ufsAllocOwnerDma(ControllerOwner *owner) {
    Tb376fcUfsController *ctrl = &owner->ctrl;
    const Sm8735UfsRoOps *mmio = &ctrl->ops.mmio;
    uint32_t minAddrBits = sm8735UfsMin3U32(ctrl->u0.smmu.oasBits, ctrl->u0.smmu.iasBits, ctrl->u0.smmu.ubsBits);
    if (!ctrl->u0.hc.cap64 && minAddrBits > 32u) minAddrBits = 32u;
    if (minAddrBits < 32u) return TB376FC_UFS_ERR_SMMU;
    uint64_t dmaLimit = (minAddrBits >= 64u) ? UINT64_MAX : ((UINT64_C(1) << minAddrBits) - 1ULL);
    uint32_t maskBits = (minAddrBits > 36u) ? 36u : minAddrBits;
    uint64_t physMask = ((UINT64_C(1) << maskBits) - 1ULL) & ~UINT64_C(0xfff);

    if (owner->configuredQd == 0u) {
        owner->configuredQd = TB376FC_UFS_MAX_HW_SLOTS;
    } else {
        owner->configuredQd = tb376fc_ufs_clamp_qd(owner->configuredQd);
    }
    owner->syncOptLevel = tb376fc_ufs_clamp_sync_opt(owner->syncOptLevel);

    uint32_t stride = 1u;
    uint32_t targetSlots = 1u;
    tb376fc_ufs_calc_slot_geometry(
        ctrl->u0.hc.nutrs, ufsDetectDcacheLineBytes(), owner->configuredQd, &stride, &targetSlots);

    /* Slot 0 DMA buffer: try 256 KiB (64 x 4K, max single UFSHCI PRDT), fallback 128 KiB (32 x 4K). */
    size_t wantBytes = TB376FC_UFS_FAST_READ_MAX_BYTES;
    uint8_t *v0 = nullptr;
    uint64_t p0 = 0ULL;
    void *h0 = nullptr;
    if (ctrl->ops.allocDma(ctrl->ops.ctx, wantBytes, physMask, &v0, &p0, &h0) != 0) {
        wantBytes = TB376FC_UFS_DATA_MAX_XFER_BYTES;
        if (ctrl->ops.allocDma(ctrl->ops.ctx, wantBytes, physMask, &v0, &p0, &h0) != 0) {
            return TB376FC_UFS_ERR_NOMEM;
        }
    }
    if (!ufsDmaRangeValid(ctrl, v0, p0, wantBytes, dmaLimit)) {
        ctrl->ops.freeDma(ctrl->ops.ctx, h0, v0, wantBytes);
        return TB376FC_UFS_ERR_DMA;
    }

    /* One-time initial dc civac purges any dirty zero-init lines from page allocator;
     * dedicated READ buffers are never CPU-written afterwards -> 0 pre-DMA dc civac needed! */
    sm8735UfsCacheFlush(mmio, v0, p0, wantBytes);
    sm8735UfsDsb(mmio);

    owner->slots[0].hwSlot = 0u;
    owner->slots[0].ucdVirt = ctrl->ctrlVirt + SM8735_UFS_UCD_OFFSET;
    owner->slots[0].ucdPhys = ctrl->ctrlPhys + SM8735_UFS_UCD_OFFSET;
    owner->slots[0].bufVirt = v0;
    owner->slots[0].bufPhys = p0;
    owner->slots[0].bufHandle = h0;
    owner->slots[0].bufBytes = wantBytes;
    owner->slots[0].bufNeedsPreFlush = false;
    owner->slots[0].inUse = false;
    owner->slots[0].hwSubmitted = false;

    owner->ufsXferVirt = v0;
    owner->ufsXferPhys = p0;
    owner->ufsXferHandle = h0;
    owner->ufsXferBytes = wantBytes;
    owner->ufsMaxReadBlocks = static_cast<uint32_t>(wantBytes / TB376FC_UFS_BLOCK_BYTES);
    if (owner->ufsMaxReadBlocks > TB376FC_UFS_FAST_READ_MAX_BLOCKS) {
        owner->ufsMaxReadBlocks = TB376FC_UFS_FAST_READ_MAX_BLOCKS;
    }
    owner->slotCount = 1u;
    owner->utrdStride = 1u;

    /* Slot 1 buffer (preserves allocation order for low-memory fallback tests!). */
    uint8_t *v1 = nullptr;
    uint64_t p1 = 0ULL;
    void *h1 = nullptr;
    if (ctrl->ops.allocDma(ctrl->ops.ctx, wantBytes, physMask, &v1, &p1, &h1) == 0) {
        if (ufsDmaRangeValid(ctrl, v1, p1, wantBytes, dmaLimit) &&
            ufsDmaDisjointFromOwner(owner, p1, wantBytes, 1u)) {
            sm8735UfsCacheFlush(mmio, v1, p1, wantBytes);
            sm8735UfsDsb(mmio);
            owner->slots[1].bufVirt = v1;
            owner->slots[1].bufPhys = p1;
            owner->slots[1].bufHandle = h1;
            owner->slots[1].bufBytes = wantBytes;
            owner->slots[1].bufNeedsPreFlush = false;
            owner->ufsXfer2Virt = v1;
            owner->ufsXfer2Phys = p1;
            owner->ufsXfer2Handle = h1;
            owner->ufsXfer2Bytes = wantBytes;
        } else {
            ctrl->ops.freeDma(ctrl->ops.ctx, h1, v1, wantBytes);
        }
    }

    /* Multi-slot UCD pool (8 KiB for slots 1..7, each 1024B aligned) + Slots 2..(targetSlots-1). */
    if (targetSlots >= 2u && owner->slots[1].bufVirt != nullptr) {
        uint8_t *ucdV = nullptr;
        uint64_t ucdP = 0ULL;
        void *ucdH = nullptr;
        if (ctrl->ops.allocDma(ctrl->ops.ctx, TB376FC_UFS_EXTRA_UCD_POOL_BYTES, physMask, &ucdV, &ucdP, &ucdH) == 0) {
            if (ufsDmaRangeValid(ctrl, ucdV, ucdP, TB376FC_UFS_EXTRA_UCD_POOL_BYTES, dmaLimit) &&
                ufsDmaDisjointFromOwner(owner, ucdP, TB376FC_UFS_EXTRA_UCD_POOL_BYTES, 2u)) {
                tb376fc_ufs_fast_zero(ucdV, TB376FC_UFS_EXTRA_UCD_POOL_BYTES);
                sm8735UfsCacheFlush(mmio, ucdV, ucdP, TB376FC_UFS_EXTRA_UCD_POOL_BYTES);
                sm8735UfsDsb(mmio);
                owner->ufsExtraUcdVirt = ucdV;
                owner->ufsExtraUcdPhys = ucdP;
                owner->ufsExtraUcdHandle = ucdH;
                owner->ufsExtraUcdBytes = TB376FC_UFS_EXTRA_UCD_POOL_BYTES;
                owner->utrdStride = stride;

                owner->slots[1].hwSlot = tb376fc_ufs_slot_hw_index(1u, stride);
                owner->slots[1].ucdVirt = ucdV;
                owner->slots[1].ucdPhys = ucdP;
                owner->slotCount = 2u;

                for (uint32_t s = 2u; s < targetSlots; ++s) {
                    uint8_t *vs = nullptr;
                    uint64_t ps = 0ULL;
                    void *hs = nullptr;
                    if (ctrl->ops.allocDma(ctrl->ops.ctx, wantBytes, physMask, &vs, &ps, &hs) != 0) {
                        break;
                    }
                    if (!ufsDmaRangeValid(ctrl, vs, ps, wantBytes, dmaLimit) ||
                        !ufsDmaDisjointFromOwner(owner, ps, wantBytes, s)) {
                        ctrl->ops.freeDma(ctrl->ops.ctx, hs, vs, wantBytes);
                        break;
                    }
                    sm8735UfsCacheFlush(mmio, vs, ps, wantBytes);
                    sm8735UfsDsb(mmio);
                    owner->slots[s].hwSlot = tb376fc_ufs_slot_hw_index(s, stride);
                    owner->slots[s].ucdVirt = ucdV + static_cast<size_t>(s - 1u) * TB376FC_UFS_UCD_SLOT_STRIDE_BYTES;
                    owner->slots[s].ucdPhys = ucdP + static_cast<uint64_t>(s - 1u) * TB376FC_UFS_UCD_SLOT_STRIDE_BYTES;
                    owner->slots[s].bufVirt = vs;
                    owner->slots[s].bufPhys = ps;
                    owner->slots[s].bufHandle = hs;
                    owner->slots[s].bufBytes = wantBytes;
                    owner->slots[s].bufNeedsPreFlush = false;
                    owner->slotCount = s + 1u;
                }
            } else {
                ctrl->ops.freeDma(ctrl->ops.ctx, ucdH, ucdV, TB376FC_UFS_EXTRA_UCD_POOL_BYTES);
            }
        }
    }

    /* Optional dedicated 128 KiB WRITE(10) DMA buffer so READ slot buffers stay strictly CPU read-only! */
    if (owner->slots[1].bufVirt != nullptr) {
        uint8_t *wv = nullptr;
        uint64_t wp = 0ULL;
        void *wh = nullptr;
        if (ctrl->ops.allocDma(ctrl->ops.ctx, TB376FC_UFS_DATA_MAX_XFER_BYTES, physMask, &wv, &wp, &wh) == 0) {
            if (ufsDmaRangeValid(ctrl, wv, wp, TB376FC_UFS_DATA_MAX_XFER_BYTES, dmaLimit) &&
                ufsDmaDisjointFromOwner(owner, wp, TB376FC_UFS_DATA_MAX_XFER_BYTES, owner->slotCount)) {
                owner->ufsWriteVirt = wv;
                owner->ufsWritePhys = wp;
                owner->ufsWriteHandle = wh;
                owner->ufsWriteBytes = TB376FC_UFS_DATA_MAX_XFER_BYTES;
            } else {
                ctrl->ops.freeDma(ctrl->ops.ctx, wh, wv, TB376FC_UFS_DATA_MAX_XFER_BYTES);
            }
        }
    }

    return TB376FC_UFS_OK;
}

void ufsFreeOwnerResources(ControllerOwner *owner) {
    if (!owner) return;
    owner->dataWriteEnabled = false;
    __atomic_store_n(&tb376fc_ufs_data_online, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_ufs_fw_online, 0u, __ATOMIC_RELEASE);
    if (gGlobalUfsOwner == owner) {
        gGlobalUfsOwner = nullptr;
    }
    if (owner->fwEntries && owner->ctrl.ops.freeMem) {
        owner->ctrl.ops.freeMem(owner->ctrl.ops.ctx, owner->fwEntries, owner->fwEntriesAllocBytes);
        owner->fwEntries = nullptr;
        owner->fwEntriesAllocBytes = 0u;
    }
    owner->fwState.ready = false;
    if (owner->ctrl.ops.freeDma) {
        if (owner->ufsWriteVirt) {
            owner->ctrl.ops.freeDma(owner->ctrl.ops.ctx, owner->ufsWriteHandle, owner->ufsWriteVirt, owner->ufsWriteBytes);
            owner->ufsWriteVirt = nullptr;
            owner->ufsWriteHandle = nullptr;
            owner->ufsWritePhys = 0ULL;
            owner->ufsWriteBytes = 0u;
        }
        if (owner->ufsExtraUcdVirt) {
            owner->ctrl.ops.freeDma(owner->ctrl.ops.ctx, owner->ufsExtraUcdHandle, owner->ufsExtraUcdVirt, owner->ufsExtraUcdBytes);
            owner->ufsExtraUcdVirt = nullptr;
            owner->ufsExtraUcdHandle = nullptr;
            owner->ufsExtraUcdPhys = 0ULL;
            owner->ufsExtraUcdBytes = 0u;
        }
        for (uint32_t s = TB376FC_UFS_MAX_HW_SLOTS; s > 0u; --s) {
            UfsSlot &sl = owner->slots[s - 1u];
            if (sl.bufVirt) {
                owner->ctrl.ops.freeDma(owner->ctrl.ops.ctx, sl.bufHandle, sl.bufVirt, sl.bufBytes);
                sl.bufVirt = nullptr;
                sl.bufHandle = nullptr;
                sl.bufPhys = 0ULL;
                sl.bufBytes = 0u;
            }
            sl.ucdVirt = nullptr;
            sl.ucdPhys = 0ULL;
            sl.inUse = false;
            sl.hwSubmitted = false;
        }
    }
    owner->ufsXfer2Virt = nullptr;
    owner->ufsXfer2Handle = nullptr;
    owner->ufsXfer2Phys = 0ULL;
    owner->ufsXfer2Bytes = 0u;
    owner->ufsXferVirt = nullptr;
    owner->ufsXferHandle = nullptr;
    owner->ufsXferPhys = 0ULL;
    owner->ufsXferBytes = 0u;
    owner->ufsMaxReadBlocks = 0u;
    owner->slotCount = 0u;
}

uint32_t ufsEffectiveMaxReadBlocks(const ControllerOwner *owner) {
    if (!owner || owner->ufsMaxReadBlocks == 0u) {
        return TB376FC_UFS_DATA_MAX_XFER_BLOCKS;
    }
    return (owner->ufsMaxReadBlocks > TB376FC_UFS_FAST_READ_MAX_BLOCKS)
               ? TB376FC_UFS_FAST_READ_MAX_BLOCKS
               : owner->ufsMaxReadBlocks;
}

void ufsZeroUcdSlot(uint8_t *ucd) {
    tb376fc_ufs_fast_zero(ucd, TB376FC_UFS_SLOT0_CMD_BYTES);
    tb376fc_ufs_fast_zero(ucd + SM8735_UFS_RSP_OFFSET, TB376FC_UFS_SLOT0_RSP_FLUSH_LEN);
    tb376fc_ufs_fast_zero(ucd + SM8735_UFS_PRDT_OFFSET, TB376FC_UFS_SLOT0_PRDT_BYTES);
}

void ufsWakeAllWaitersLocked(ControllerOwner *owner) {
    ufsLockWakeupAll(owner->gate, &owner->slotWaitEvent);
    ufsLockWakeupAll(owner->gate, &owner->barrierWaitEvent);
    ufsLockWakeupAll(owner->gate, &owner->syncWaitEvent);
    ufsLockWakeupAll(owner->gate, &owner->syncDoneEvent);
}

bool ufsQuiesceAllSlotsLocked(ControllerOwner *owner) {
    if (!owner) return true;
    owner->quiescing = true;
    __atomic_store_n(&owner->quiescingAtomic, 1u, __ATOMIC_RELEASE);
    owner->ctrl.online = false;
    owner->dataWriteEnabled = false;
    __atomic_store_n(&tb376fc_ufs_data_online, 0u, __ATOMIC_RELEASE);

    /* Clear any non-slot-0 active UTRLDBR bits via UTRLCLR BEFORE calling sealed tb376fcControllerQuiesce
     * (which handles Slot 0 UTRLCLR, UTRLRSR=0, and HCE=0 fallback). */
    const Sm8735UfsRoOps *mmio = &owner->ctrl.ops.mmio;
    uint32_t dbr = 0u;
    if (owner->ctrl.hcTouched && mmio->read32 && mmio->write32 &&
        mmio->read32(mmio->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLDBR, &dbr) == 0 &&
        (dbr & ~UINT32_C(1)) != 0u) {
        owner->ctrl.quiesceClrIssued = true;
        (void)mmio->write32(mmio->ctx, SM8735_UFS_HC_BASE + TB376FC_UFS_REG_UTRLCLR, ~dbr);
        sm8735UfsDsb(mmio);
        const uint32_t timeoutUs = owner->ctrl.ops.quiesceTimeoutUsec
                                       ? owner->ctrl.ops.quiesceTimeoutUsec
                                       : TB376FC_UFS_QUIESCE_POLL_US;
        uint32_t polls = (timeoutUs + 9u) / 10u;
        if (polls == 0u) polls = 1u;
        for (uint32_t i = 0u; i < polls; ++i) {
            if (mmio->read32(mmio->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLDBR, &dbr) != 0) break;
            if ((dbr & ~UINT32_C(1)) == 0u) break;
            sm8735UfsUdelay(mmio, 10u);
        }
    }

    const bool ok = tb376fcControllerQuiesce(&owner->ctrl);
    owner->hwInFlightMask = 0u;
    owner->activeHwDbrMask = 0u;
    owner->syncInFlight = false;
    __atomic_store_n(&owner->syncHwDbrBitAtomic, 0u, __ATOMIC_RELEASE);
    for (uint32_t s = 0u; s < TB376FC_UFS_MAX_HW_SLOTS; ++s) {
        owner->slots[s].hwSubmitted = false;
    }
    ufsWakeAllWaitersLocked(owner);
    return ok;
}

int ufsAcquireReadSlot(ControllerOwner *owner, bool requireDataWrite, uint32_t *outSlot) {
    if (!owner || !owner->gate || !outSlot) return TB376FC_UFS_ERR_ARG;
    IOLockLock(owner->gate);
    for (;;) {
        if (!owner->ctrl.online || owner->quiescing) {
            IOLockUnlock(owner->gate);
            return TB376FC_UFS_ERR_OFFLINE;
        }
        if (requireDataWrite && !owner->dataWriteEnabled) {
            IOLockUnlock(owner->gate);
            return TB376FC_UFS_ERR_OFFLINE;
        }
        const bool syncBlocksRead =
            owner->syncInFlight && (owner->syncOptLevel < TB376FC_UFS_SYNC_OPT_COALESCE_CONC);
        if (!owner->exclusiveActive && !syncBlocksRead && owner->barrierWaiters == 0u) {
            const int32_t freeIdx = tb376fc_ufs_find_free_slot(owner->leasedMask, owner->slotCount);
            if (freeIdx >= 0) {
                const uint32_t idx = static_cast<uint32_t>(freeIdx);
                owner->leasedMask |= (UINT32_C(1) << idx);
                owner->slots[idx].inUse = true;
                const uint32_t curLeased = tb376fc_ufs_popcount32(owner->leasedMask);
                if (curLeased > owner->perfPeakLeasedQd) {
                    owner->perfPeakLeasedQd = curLeased;
                }
                *outSlot = idx;
                IOLockUnlock(owner->gate);
                return TB376FC_UFS_OK;
            }
        }
        ufsLockSleep(owner->gate, &owner->slotWaitEvent);
    }
}

bool ufsTryAcquireReadSlot(ControllerOwner *owner, uint32_t *outSlot) {
    if (!owner || !owner->gate || !outSlot || owner->slotCount < 2u) return false;
    IOLockLock(owner->gate);
    const bool syncBlocksRead =
        owner->syncInFlight && (owner->syncOptLevel < TB376FC_UFS_SYNC_OPT_COALESCE_CONC);
    bool got = false;
    if (owner->ctrl.online && !owner->quiescing && !owner->exclusiveActive &&
        !syncBlocksRead && owner->barrierWaiters == 0u) {
        const int32_t freeIdx = tb376fc_ufs_find_free_slot(owner->leasedMask, owner->slotCount);
        if (freeIdx >= 0) {
            const uint32_t idx = static_cast<uint32_t>(freeIdx);
            owner->leasedMask |= (UINT32_C(1) << idx);
            owner->slots[idx].inUse = true;
            const uint32_t curLeased = tb376fc_ufs_popcount32(owner->leasedMask);
            if (curLeased > owner->perfPeakLeasedQd) {
                owner->perfPeakLeasedQd = curLeased;
            }
            *outSlot = idx;
            got = true;
        }
    }
    IOLockUnlock(owner->gate);
    return got;
}

void ufsReleaseReadSlot(ControllerOwner *owner, uint32_t slotIdx) {
    if (!owner || !owner->gate || slotIdx >= TB376FC_UFS_MAX_HW_SLOTS) return;
    IOLockLock(owner->gate);
    owner->leasedMask &= ~(UINT32_C(1) << slotIdx);
    owner->slots[slotIdx].inUse = false;
    ufsLockWakeupAll(owner->gate, &owner->slotWaitEvent);
    if (owner->barrierWaiters > 0u && owner->hwInFlightMask == 0u) {
        ufsLockWakeupAll(owner->gate, &owner->barrierWaitEvent);
    }
    IOLockUnlock(owner->gate);
}

/*
 * Strict barrier drain before WRITE(10), AHIT setup, init container load, or stop():
 *   - If outSlot != nullptr: drains hwInFlightMask == 0 & !syncInFlight & !exclusiveActive
 *     and leases a free slot (Slot 0 if dedicated ufsWriteVirt is absent, else lowest free).
 *   - If outSlot == nullptr: drains BOTH hwInFlightMask == 0 AND leasedMask == 0 (total quiesce!).
 */
int ufsAcquireExclusiveBarrier(ControllerOwner *owner, bool requireDataWrite, uint32_t *outSlot) {
    if (!owner || !owner->gate) return TB376FC_UFS_ERR_ARG;
    IOLockLock(owner->gate);
    owner->barrierWaiters++;
    __atomic_fetch_add(&owner->barrierWaitersAtomic, 1u, __ATOMIC_RELEASE);
    for (;;) {
        if (!owner->ctrl.online || owner->quiescing || (requireDataWrite && !owner->dataWriteEnabled)) {
            owner->barrierWaiters--;
            __atomic_fetch_sub(&owner->barrierWaitersAtomic, 1u, __ATOMIC_RELEASE);
            ufsWakeAllWaitersLocked(owner);
            IOLockUnlock(owner->gate);
            return TB376FC_UFS_ERR_OFFLINE;
        }
        if (!owner->exclusiveActive && !owner->syncInFlight && owner->hwInFlightMask == 0u) {
            if (outSlot == nullptr) {
                if (owner->leasedMask == 0u) {
                    owner->barrierWaiters--;
                    __atomic_fetch_sub(&owner->barrierWaitersAtomic, 1u, __ATOMIC_RELEASE);
                    owner->exclusiveActive = true;
                    IOLockUnlock(owner->gate);
                    return TB376FC_UFS_OK;
                }
            } else {
                const int32_t s = (owner->ufsWriteVirt != nullptr)
                                      ? tb376fc_ufs_find_free_slot(owner->leasedMask, owner->slotCount)
                                      : (((owner->leasedMask & UINT32_C(1)) == 0u) ? 0 : -1);
                if (s >= 0) {
                    const uint32_t idx = static_cast<uint32_t>(s);
                    owner->barrierWaiters--;
                    __atomic_fetch_sub(&owner->barrierWaitersAtomic, 1u, __ATOMIC_RELEASE);
                    owner->exclusiveActive = true;
                    owner->leasedMask |= (UINT32_C(1) << idx);
                    owner->slots[idx].inUse = true;
                    *outSlot = idx;
                    IOLockUnlock(owner->gate);
                    return TB376FC_UFS_OK;
                }
            }
        }
        ufsLockSleep(owner->gate, &owner->barrierWaitEvent);
    }
}

void ufsReleaseExclusiveBarrier(ControllerOwner *owner, bool hasSlot, uint32_t slotIdx) {
    if (!owner || !owner->gate) return;
    IOLockLock(owner->gate);
    if (hasSlot && slotIdx < TB376FC_UFS_MAX_HW_SLOTS) {
        owner->leasedMask &= ~(UINT32_C(1) << slotIdx);
        owner->slots[slotIdx].inUse = false;
    }
    owner->exclusiveActive = false;
    ufsWakeAllWaitersLocked(owner);
    IOLockUnlock(owner->gate);
}

bool ufsValidateReadCommand(const ControllerOwner *owner, const uint32_t utrdWords[8], const uint8_t *upiu32) {
    const uint32_t dw0 = utrdWords[0];
    const uint32_t ct = (dw0 >> 28) & 0xfu;
    const uint32_t dd = (dw0 >> 25) & 0x3u;
    const uint32_t prdtL = utrdWords[7] & 0xffffu;
    if (ct != 1u || dd != 2u || prdtL != 1u) return false;
    if ((upiu32[0] & 0xc0u) != 0u || (upiu32[0] & 0x3fu) != 0x01u) return false;
    if (upiu32[1] != 0x40u || upiu32[2] != 0x00u || (upiu32[4] & 0x0fu) != 0u) return false;
    if (sm8735UfsReadBe16(upiu32 + 10u) != 0u) return false;
    const uint32_t expDataLen = sm8735UfsReadBe32(upiu32 + 12u);
    const uint8_t *cdb = upiu32 + 16u;
    if (cdb[0] != 0x28u) return false;
    const uint64_t lba = (uint64_t)sm8735UfsReadBe32(cdb + 2u);
    const uint16_t blocks = sm8735UfsReadBe16(cdb + 7u);
    const uint32_t maxReadBlocks = ufsEffectiveMaxReadBlocks(owner);
    if (blocks == 0u || blocks > maxReadBlocks ||
        expDataLen != (uint32_t)blocks * TB376FC_UFS_BLOCK_BYTES) return false;

    if (owner->ctrl.extents.verified &&
        tb376fc_ufs_range_in_sorted_extents_bsearch(&owner->ctrl.extents, lba, blocks, maxReadBlocks)) {
        return true;
    }
    if (owner->fwState.extents.verified &&
        tb376fcP0RangeContainedInSingleExtent(
            owner->fwState.extents.extents, owner->fwState.extents.extentCount,
            SM8735_USERDATA_FIRST_LBA, SM8735_USERDATA_LAST_LBA,
            lba, blocks, maxReadBlocks)) return true;
    if (owner->dataTbl.descriptorVerified &&
        tb376fcP0RangeContainedInSingleExtent(
            owner->dataTbl.extents, owner->dataTbl.extentCount,
            SM8735_USERDATA_FIRST_LBA, SM8735_USERDATA_LAST_LBA,
            lba, blocks, maxReadBlocks)) return true;
    return false;
}

int ufsStartSlot(
    ControllerOwner *owner,
    uint32_t slotIdx,
    uint32_t dataDir,
    uint32_t dataBytes,
    uint8_t *xferVirt,
    uint64_t xferPhys,
    size_t xferCapBytes,
    bool lockGate,
    bool isExclusiveCaller = false) {
    if (!owner || !owner->ctrl.ctrlVirt || !owner->ctrl.extentsSealed || slotIdx >= owner->slotCount) {
        return TB376FC_UFS_ERR_ARG;
    }
    Tb376fcUfsController *ctrl = &owner->ctrl;
    const Sm8735UfsRoOps *mmio = &ctrl->ops.mmio;
    UfsSlot &sl = owner->slots[slotIdx];
    const uint32_t utrdOff = tb376fc_ufs_slot_utrd_offset(sl.hwSlot);
    uint8_t *utrd = ctrl->ctrlVirt + utrdOff;
    const uint64_t utrdPhys = ctrl->ctrlPhys + utrdOff;
    uint8_t *ucd = sl.ucdVirt;
    const uint64_t ucdPhys = sl.ucdPhys;

    if (dataDir == 1u || dataDir == 2u) {
        const uint32_t maxAllowedBytes =
            (dataDir == 2u) ? TB376FC_UFS_FAST_READ_MAX_BYTES : TB376FC_UFS_DATA_MAX_XFER_BYTES;
        if (!xferVirt || xferPhys == 0ULL || dataBytes == 0u ||
            dataBytes > xferCapBytes || (dataBytes & 0xfffu) != 0u ||
            dataBytes > maxAllowedBytes) {
            return TB376FC_UFS_ERR_DMA;
        }
        uint8_t *prdt = ucd + SM8735_UFS_PRDT_OFFSET;
        sm8735UfsWriteLe32(prdt + 0u, (uint32_t)(xferPhys & 0xfffffffcULL));
        sm8735UfsWriteLe32(prdt + 4u, (uint32_t)(xferPhys >> 32));
        sm8735UfsWriteLe32(prdt + 8u, 0u);
        sm8735UfsWriteLe32(prdt + 12u, dataBytes - 1u);
    } else if (dataDir != 0u || dataBytes != 0u) {
        return TB376FC_UFS_ERR_FIREWALL_DENIED;
    }

    uint32_t utrdWords[8];
    utrdWords[0] = (1u << 28) | ((dataDir & 0x3u) << 25);
    utrdWords[1] = 0u;
    utrdWords[2] = 0x0fu;
    utrdWords[3] = 0u;
    utrdWords[4] = (uint32_t)(ucdPhys & 0xffffff80ULL);
    utrdWords[5] = (uint32_t)(ucdPhys >> 32);
    utrdWords[6] = ((SM8735_UFS_RSP_OFFSET / 4u) << 16) | (SM8735_UFS_RSP_MAX_BYTES / 4u);
    utrdWords[7] = ((SM8735_UFS_PRDT_OFFSET / 4u) << 16) | ((dataDir != 0u) ? 1u : 0u);

    /* HARD PER-REQUEST LBA & CDB FIREWALL BEFORE ANY UTRD WRITE OR UTRLDBR RING */
    int fwRc = TB376FC_UFS_ERR_FIREWALL_DENIED;
    if (dataDir == 2u) {
        fwRc = ufsValidateReadCommand(owner, utrdWords, ucd)
                   ? static_cast<int>(TB376FC_UFS_OK)
                   : static_cast<int>(TB376FC_UFS_ERR_FIREWALL_DENIED);
    } else {
        fwRc = tb376fcP0ValidateWriteOrSyncCommand(
            owner->dataWriteEnabled,
            &ctrl->extents,
            &owner->dataTbl,
            owner->fwState.extents.verified ? &owner->fwState.extents : nullptr,
            utrdWords,
            ucd);
    }
    if (fwRc != TB376FC_UFS_OK) {
        if (lockGate) IOLockLock(owner->gate);
        ctrl->cdbRejections++;
        if (lockGate) IOLockUnlock(owner->gate);
        __atomic_fetch_add(&tb376fc_ufs_data_firewall_rejects, 1ULL, __ATOMIC_RELAXED);
        sm8735UfsZero(utrd, 32u);
        sm8735UfsZero(ucd, 1024u);
        return TB376FC_UFS_ERR_FIREWALL_DENIED;
    }

    for (uint32_t i = 0u; i < 8u; ++i) {
        sm8735UfsWriteLe32(utrd + 4u * i, utrdWords[i]);
    }

    if (dataDir == 2u) {
        /* Dedicated READ DMA buffers were clean-invalidated once at allocation and are never
         * CPU-written -> ZERO pre-DMA dc civac needed (single post-DMA dc civac handles invalidation)!
         * If bufNeedsPreFlush was set (e.g. shared-buffer write fallback), clean-invalidate the ENTIRE
         * slot buffer (sl.bufBytes) so no dirty tail lines remain beyond a smaller read's dataBytes! */
        if (sl.bufNeedsPreFlush) {
            if (sl.bufVirt && sl.bufBytes > 0u) {
                sm8735UfsCacheFlush(mmio, sl.bufVirt, sl.bufPhys, sl.bufBytes);
            } else {
                sm8735UfsCacheFlush(mmio, xferVirt, xferPhys, dataBytes);
            }
            sl.bufNeedsPreFlush = false;
        }
    } else if (dataDir == 1u) {
        if (owner->cacheClean) {
            owner->cacheClean(mmio->ctx, xferVirt, xferPhys, dataBytes);
        } else {
            sm8735UfsCacheFlush(mmio, xferVirt, xferPhys, dataBytes);
        }
    }
    /* Scoped per-slot control-buffer flush: 32 B UTRD + 656 B active UCD (cache-line isolated!). */
    sm8735UfsCacheFlush(mmio, utrd, utrdPhys, TB376FC_UFS_SLOT0_UTRD_BYTES);
    sm8735UfsCacheFlush(mmio, ucd, ucdPhys, TB376FC_UFS_SLOT0_UCD_ACTIVE_LEN);
    sm8735UfsDsb(mmio);

    const uint32_t dbrBit = UINT32_C(1) << sl.hwSlot;
    if (lockGate) IOLockLock(owner->gate);
    if (lockGate && dataDir == 2u && !isExclusiveCaller) {
        /* Never submit a concurrent READ while an exclusive barrier (WRITE/pre-SYNC/AHIT/stop)
         * or exclusive-mode SYNC is active! Guaranteed deadlock-free because exclusiveActive is
         * only acquired when hwInFlightMask == 0 and releases without waiting on leased slots. */
        while (ctrl->online && !owner->quiescing &&
               (owner->exclusiveActive ||
                (owner->syncInFlight && owner->syncOptLevel < TB376FC_UFS_SYNC_OPT_COALESCE_CONC))) {
            ufsLockSleep(owner->gate, &owner->slotWaitEvent);
        }
    }
    if (!ctrl->online || owner->quiescing) {
        if (lockGate) IOLockUnlock(owner->gate);
        return TB376FC_UFS_ERR_OFFLINE;
    }
    int rc = tb376fcCheckSmmuFaultFree(ctrl);
    if (rc != TB376FC_UFS_OK) {
        const uint32_t sg = ctrl->lastQuiesceSgfsr;
        const uint32_t cb = ctrl->lastQuiesceCbFsr;
        if (lockGate) IOLockUnlock(owner->gate);
        ufsLogSlotError(owner, dataDir, slotIdx, sl.hwSlot, rc, 0x0fu, 0u, 0u, 0u, 0u, 0u, 0u, dbrBit, 0u, sg, cb);
        return rc;
    }
    if (mmio->write32(mmio->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLDBR, dbrBit) != 0) {
        if (lockGate) IOLockUnlock(owner->gate);
        ufsLogSlotError(owner, dataDir, slotIdx, sl.hwSlot, TB376FC_UFS_ERR_MMIO, 0x0fu, 0u, 0u, 0u, 0u, 0u, 0u, dbrBit, 0u, 0u, 0u);
        return TB376FC_UFS_ERR_MMIO;
    }
    sm8735UfsDsb(mmio);
    sl.hwSubmitted = true;
    owner->hwInFlightMask |= (UINT32_C(1) << slotIdx);
    owner->activeHwDbrMask |= dbrBit;
    const uint32_t curHwQd = tb376fc_ufs_popcount32(owner->hwInFlightMask);
    if (curHwQd > owner->perfPeakHwQd) {
        owner->perfPeakHwQd = curHwQd;
    }
    if (dataDir == 2u && owner->syncInFlight) {
        owner->perfReadsDuringSync++;
    }
    if (lockGate) IOLockUnlock(owner->gate);
    return TB376FC_UFS_OK;
}

void ufsNudgeSyncWaiter(ControllerOwner *owner) {
    if (!owner || !owner->gate) return;
    IOLockLock(owner->gate);
    if (owner->syncInFlight) {
        ufsLockWakeupAll(owner->gate, &owner->syncDoneEvent);
    }
    IOLockUnlock(owner->gate);
}

int ufsWaitSlot(
    ControllerOwner *owner,
    uint32_t slotIdx,
    uint32_t dataDir,
    uint32_t dataBytes,
    uint8_t *xferVirt,
    uint64_t xferPhys,
    bool isSync,
    bool lockGate) {
    if (!owner || !owner->ctrl.ctrlVirt || slotIdx >= owner->slotCount) {
        return TB376FC_UFS_ERR_ARG;
    }
    Tb376fcUfsController *ctrl = &owner->ctrl;
    const Sm8735UfsRoOps *mmio = &ctrl->ops.mmio;
    UfsSlot &sl = owner->slots[slotIdx];
    const uint32_t utrdOff = tb376fc_ufs_slot_utrd_offset(sl.hwSlot);
    uint8_t *utrd = ctrl->ctrlVirt + utrdOff;
    const uint64_t utrdPhys = ctrl->ctrlPhys + utrdOff;
    uint8_t *ucd = sl.ucdVirt;
    const uint64_t ucdPhys = sl.ucdPhys;
    const uint32_t dbrBit = UINT32_C(1) << sl.hwSlot;

    const bool hasCustomPolls = (ctrl->ops.slotTimeoutPolls != 0u);
    const uint32_t maxPolls = hasCustomPolls ? ctrl->ops.slotTimeoutPolls : 500000u;
    const bool useSyncSleep = isSync && (owner->syncOptLevel >= TB376FC_UFS_SYNC_OPT_COALESCE_EXCL);
    uint32_t dbr = dbrBit;
    uint64_t elapsedUs = 0ULL;
    bool abortedByQuiesce = false;

    for (uint32_t i = 0u; i < maxPolls; ++i) {
        if (mmio->read32(mmio->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLDBR, &dbr) != 0) {
            int errRc = TB376FC_UFS_ERR_MMIO;
            if (lockGate) IOLockLock(owner->gate);
            if (!owner->quiescing) {
                if (dataDir == 2u) {
                    ctrl->readFailures++;
                }
                if (!ufsQuiesceAllSlotsLocked(owner)) {
                    tb376fcInvokeQuiescePanic(ctrl);
                    errRc = TB376FC_UFS_ERR_QUIESCE_FAILED;
                }
            } else {
                sl.hwSubmitted = false;
                owner->hwInFlightMask &= ~(UINT32_C(1) << slotIdx);
                owner->activeHwDbrMask &= ~dbrBit;
                if (owner->barrierWaiters > 0u && owner->hwInFlightMask == 0u) {
                    ufsLockWakeupAll(owner->gate, &owner->barrierWaitEvent);
                }
            }
            if (lockGate) IOLockUnlock(owner->gate);
            return errRc;
        }
        /* Cooperative wakeup: if a concurrent reader sees the in-flight SYNC finished, nudge it immediately! */
        if (!isSync && lockGate) {
            const uint32_t syncBit = __atomic_load_n(&owner->syncHwDbrBitAtomic, __ATOMIC_RELAXED);
            if (syncBit != 0u && (dbr & syncBit) == 0u) {
                ufsNudgeSyncWaiter(owner);
            }
        }
        if (__atomic_load_n(&owner->quiescingAtomic, __ATOMIC_ACQUIRE) != 0u) {
            abortedByQuiesce = true;
            break;
        }
        if ((dbr & dbrBit) == 0u) break;
        if (!hasCustomPolls && elapsedUs >= TB376FC_UFS_TIMEOUT_TOTAL_US) {
            break;
        }

        uint32_t shouldSleep = 0u;
        const uint32_t delayUs = useSyncSleep
                                     ? tb376fc_ufs_sync_wait_schedule(i, &shouldSleep)
                                     : tb376fc_ufs_io_wait_schedule(i, &shouldSleep);
        if (shouldSleep != 0u && lockGate) {
            IOLockLock(owner->gate);
            if (owner->quiescing) {
                abortedByQuiesce = true;
                IOLockUnlock(owner->gate);
                break;
            }
            if (mmio->read32(mmio->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLDBR, &dbr) == 0 &&
                (dbr & dbrBit) != 0u && !owner->quiescing) {
                if (isSync) {
                    owner->perfSyncSleepSteps++;
                }
                ufsLockSleepDeadlineUs(owner->gate, isSync ? &owner->syncDoneEvent : &owner->slotWaitEvent, delayUs);
                if (owner->quiescing) {
                    abortedByQuiesce = true;
                    IOLockUnlock(owner->gate);
                    break;
                }
            }
            IOLockUnlock(owner->gate);
            if ((dbr & dbrBit) == 0u) break;
        } else {
            sm8735UfsUdelay(mmio, delayUs);
        }
        elapsedUs += delayUs;
    }

    if (abortedByQuiesce) {
        if (lockGate) IOLockLock(owner->gate);
        sl.hwSubmitted = false;
        owner->hwInFlightMask &= ~(UINT32_C(1) << slotIdx);
        owner->activeHwDbrMask &= ~dbrBit;
        if (owner->barrierWaiters > 0u && owner->hwInFlightMask == 0u) {
            ufsLockWakeupAll(owner->gate, &owner->barrierWaitEvent);
        }
        if (lockGate) IOLockUnlock(owner->gate);
        return TB376FC_UFS_ERR_OFFLINE;
    }

    if ((dbr & dbrBit) != 0u) {
        uint32_t isVal = 0u;
        (void)mmio->read32(mmio->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_IS, &isVal);
        int errRc = TB376FC_UFS_ERR_TIMEOUT;
        if (lockGate) IOLockLock(owner->gate);
        if (tb376fc_ufs_ahit_configured != 0u && (isVal & TB376FC_UFS_IS_UE_BIT) != 0u) {
            (void)mmio->write32(mmio->ctx, SM8735_UFS_HC_BASE + TB376FC_UFS_REG_AHIT, 0u);
            sm8735UfsDsb(mmio);
            tb376fc_ufs_ahit_val = 0u;
            tb376fc_ufs_ahit_configured = 0u;
        }
        /* Quiesce hardware BEFORE clearing hwInFlightMask or waking barrier waiters so no new
         * command can ring UTRLDBR while the timed-out slot is still active in UFSHCI! */
        if (!owner->quiescing) {
            if (dataDir == 2u) {
                ctrl->readFailures++;
            }
            if (!ufsQuiesceAllSlotsLocked(owner)) {
                tb376fcInvokeQuiescePanic(ctrl);
                errRc = TB376FC_UFS_ERR_QUIESCE_FAILED;
            }
        } else {
            sl.hwSubmitted = false;
            owner->hwInFlightMask &= ~(UINT32_C(1) << slotIdx);
            owner->activeHwDbrMask &= ~dbrBit;
            if (owner->barrierWaiters > 0u && owner->hwInFlightMask == 0u) {
                ufsLockWakeupAll(owner->gate, &owner->barrierWaitEvent);
            }
        }
        const uint32_t sg = ctrl->lastQuiesceSgfsr;
        const uint32_t cb = ctrl->lastQuiesceCbFsr;
        if (lockGate) IOLockUnlock(owner->gate);
        ufsLogSlotError(owner, dataDir, slotIdx, sl.hwSlot, errRc, 0x0fu,
                       0u, 0u, 0u, 0u, 0u, 0u, dbr, isVal, sg, cb);
        return errRc;
    }

    sm8735UfsDsb(mmio);
    /* Scoped post-DMA invalidate: UTRD (32 B) + RSP header (64 B) + single dc civac on read dataBytes. */
    sm8735UfsCacheFlush(mmio, utrd, utrdPhys, TB376FC_UFS_SLOT0_UTRD_BYTES);
    sm8735UfsCacheFlush(mmio, ucd + SM8735_UFS_RSP_OFFSET, ucdPhys + SM8735_UFS_RSP_OFFSET,
                        TB376FC_UFS_SLOT0_RSP_FLUSH_LEN);
    if (dataDir == 2u) {
        sm8735UfsCacheFlush(mmio, xferVirt, xferPhys, dataBytes);
    }

    const uint32_t ocs = sm8735UfsReadLe32(utrd + 8u) & 0xffu;
    const uint8_t *rsp = ucd + SM8735_UFS_RSP_OFFSET;
    const bool rspBad = (ocs != 0u) ||
                        ((rsp[0] & 0x3fu) != 0x21u) ||
                        ((rsp[1] & TB376FC_UFS_RSP_FLAG_RESIDUAL_MASK) != 0u) ||
                        (rsp[6] != 0x00u) ||
                        (rsp[7] != 0x00u);

    if (lockGate) IOLockLock(owner->gate);
    sl.hwSubmitted = false;
    owner->hwInFlightMask &= ~(UINT32_C(1) << slotIdx);
    owner->activeHwDbrMask &= ~dbrBit;
    if (owner->barrierWaiters > 0u && owner->hwInFlightMask == 0u) {
        ufsLockWakeupAll(owner->gate, &owner->barrierWaitEvent);
    }
    int rc = TB376FC_UFS_OK;
    uint32_t sg = ctrl->lastQuiesceSgfsr;
    uint32_t cb = ctrl->lastQuiesceCbFsr;
    if (owner->quiescing) {
        rc = TB376FC_UFS_ERR_OFFLINE;
    } else {
        rc = tb376fcCheckSmmuFaultFree(ctrl);
        sg = ctrl->lastQuiesceSgfsr;
        cb = ctrl->lastQuiesceCbFsr;
        if (rc == TB376FC_UFS_OK && rspBad) {
            if (lockGate && tb376fc_ufs_scsi_status_retryable(ocs, rsp[0], rsp[1], rsp[6], rsp[7]) != 0u) {
                rc = TB376FC_UFS_ERR_RETRY_BUSY;
            } else {
                rc = TB376FC_UFS_ERR_HW;
            }
        }
    }
    if (lockGate) IOLockUnlock(owner->gate);
    if (rc != TB376FC_UFS_OK && rc != TB376FC_UFS_ERR_OFFLINE) {
        uint32_t isVal = 0u;
        (void)mmio->read32(mmio->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_IS, &isVal);
        const uint8_t sk = (rsp[7] == 0x02u) ? static_cast<uint8_t>(rsp[36] & 0x0fu) : 0u;
        const uint8_t asc = (rsp[7] == 0x02u) ? rsp[46] : 0u;
        ufsLogSlotError(owner, dataDir, slotIdx, sl.hwSlot, rc, ocs,
                       rsp[0], rsp[1], rsp[6], rsp[7], sk, asc, dbr, isVal, sg, cb);
    }
    return rc;
}

#ifdef TB376FC_UFS_HOST_TEST
int ufsSubmitSlot0Locked(ControllerOwner *owner, uint32_t dataDir, uint32_t dataBytes) {
    if (!owner) return TB376FC_UFS_ERR_ARG;
    uint8_t *bufV = owner->slots[0].bufVirt;
    const uint64_t bufP = owner->slots[0].bufPhys;
    const size_t bufC = owner->slots[0].bufBytes;
    const int rc = ufsStartSlot(owner, 0u, dataDir, dataBytes, bufV, bufP, bufC, /*lockGate=*/false);
    if (rc != TB376FC_UFS_OK) return rc;
    return ufsWaitSlot(owner, 0u, dataDir, dataBytes, bufV, bufP, /*isSync=*/(dataDir == 0u), /*lockGate=*/false);
}
#endif

int ufsHandleReadFailure(ControllerOwner *owner, int rc, bool lockGate) {
    if (rc != TB376FC_UFS_OK && rc != TB376FC_UFS_ERR_FIREWALL_DENIED) {
        if (lockGate) IOLockLock(owner->gate);
        if (!owner->quiescing) {
            owner->ctrl.readFailures++;
            if (!ufsQuiesceAllSlotsLocked(owner)) {
                tb376fcInvokeQuiescePanic(&owner->ctrl);
                if (lockGate) IOLockUnlock(owner->gate);
                return TB376FC_UFS_ERR_QUIESCE_FAILED;
            }
        }
        if (lockGate) IOLockUnlock(owner->gate);
    }
    return rc;
}

void ufsCopyChunkPlan(Tb376fcUfsWindowChunkPlan *dst, const Tb376fcUfsWindowChunkPlan *src) {
    dst->physLba = src->physLba;
    dst->physBlocks = src->physBlocks;
    dst->alignedBegin = src->alignedBegin;
    dst->headPad = src->headPad;
    dst->chunkBytes = src->chunkBytes;
    dst->span = src->span;
}

int ufsStartRead10OnSlot(
    ControllerOwner *owner,
    uint32_t slotIdx,
    uint64_t physLba,
    uint32_t blocks,
    bool lockGate,
    bool isExclusiveCaller = false) {
    const uint32_t maxReadBlocks = ufsEffectiveMaxReadBlocks(owner);
    if (!owner || slotIdx >= owner->slotCount || blocks == 0u || blocks > maxReadBlocks || physLba > UINT32_MAX) {
        return TB376FC_UFS_ERR_ARG;
    }
    UfsSlot &sl = owner->slots[slotIdx];
    uint8_t *ucd = sl.ucdVirt;
    const uint32_t byteLen = blocks * TB376FC_UFS_BLOCK_BYTES;
    ufsZeroUcdSlot(ucd);
    ucd[0] = 0x01u;
    ucd[1] = 0x40u;
    ucd[2] = 0x00u;
    /* UFSHCI Legacy SDB spec & Linux ufshcd: Task Tag == hwSlot (0..31), strictly unique across all active slots! */
    ucd[3] = static_cast<uint8_t>(sl.hwSlot);
    sm8735UfsWriteBe32(ucd + 12u, byteLen);
    ucd[16] = 0x28u;
    sm8735UfsWriteBe32(ucd + 18u, static_cast<uint32_t>(physLba));
    sm8735UfsWriteBe16(ucd + 23u, static_cast<uint16_t>(blocks));

    const int rc = ufsStartSlot(owner, slotIdx, 2u, byteLen, sl.bufVirt, sl.bufPhys, sl.bufBytes, lockGate, isExclusiveCaller);
    return ufsHandleReadFailure(owner, rc, lockGate);
}

int ufsWaitRead10OnSlot(
    ControllerOwner *owner,
    uint32_t slotIdx,
    uint64_t physLba,
    uint32_t blocks,
    uint64_t startUs,
    bool lockGate,
    bool isExclusiveCaller = false) {
    if (!owner || slotIdx >= owner->slotCount) return TB376FC_UFS_ERR_ARG;
    UfsSlot &sl = owner->slots[slotIdx];
    const uint32_t byteLen = blocks * TB376FC_UFS_BLOCK_BYTES;
    int rc = ufsWaitSlot(owner, slotIdx, 2u, byteLen, sl.bufVirt, sl.bufPhys, /*isSync=*/false, lockGate);
    for (uint32_t retry = 0u; rc == TB376FC_UFS_ERR_RETRY_BUSY && retry < TB376FC_UFS_BUSY_RETRY_MAX; ++retry) {
        if (lockGate) {
            IOLockLock(owner->gate);
            owner->perfBusyRetries++;
            IOLockUnlock(owner->gate);
        } else {
            owner->perfBusyRetries++;
        }
        ufsRetryBackoffWait(owner, tb376fc_ufs_busy_retry_delay_us(retry), lockGate);
        rc = ufsStartRead10OnSlot(owner, slotIdx, physLba, blocks, lockGate, isExclusiveCaller);
        if (rc != TB376FC_UFS_OK) {
            return rc;
        }
        rc = ufsWaitSlot(owner, slotIdx, 2u, byteLen, sl.bufVirt, sl.bufPhys, /*isSync=*/false, lockGate);
    }
    if (rc == TB376FC_UFS_ERR_RETRY_BUSY) {
        rc = TB376FC_UFS_ERR_HW;
    }
    if (rc != TB376FC_UFS_OK) {
        return ufsHandleReadFailure(owner, rc, lockGate);
    }
    const uint64_t nowUs = ufsNowUs();
    const uint64_t durUs = (nowUs >= startUs) ? (nowUs - startUs) : 0ULL;
    if (lockGate) IOLockLock(owner->gate);
    owner->ctrl.rawBlockReads += blocks;
    owner->perfReadCmds++;
    owner->perfReadTotalUs += durUs;
    if (lockGate) IOLockUnlock(owner->gate);
    return TB376FC_UFS_OK;
}

int ufsExecRead10OnSlot(
    ControllerOwner *owner,
    uint32_t slotIdx,
    uint64_t physLba,
    uint32_t blocks,
    bool lockGate,
    bool isExclusiveCaller = false) {
    if (!owner) return TB376FC_UFS_ERR_ARG;
    const uint64_t t0 = ufsNowUs();
    const int rc = ufsStartRead10OnSlot(owner, slotIdx, physLba, blocks, lockGate, isExclusiveCaller);
    if (rc != TB376FC_UFS_OK) return rc;
    return ufsWaitRead10OnSlot(owner, slotIdx, physLba, blocks, t0, lockGate, isExclusiveCaller);
}

int ufsExecWrite10OnSlot(
    ControllerOwner *owner,
    uint32_t slotIdx,
    uint64_t physLba,
    uint32_t blocks,
    bool fua,
    uint8_t *wVirt,
    uint64_t wPhys,
    size_t wCapBytes) {
    if (!owner || slotIdx >= owner->slotCount || blocks == 0u ||
        blocks > TB376FC_UFS_DATA_MAX_XFER_BLOCKS || physLba > UINT32_MAX) {
        return TB376FC_UFS_ERR_ARG;
    }
    UfsSlot &sl = owner->slots[slotIdx];
    uint8_t *ucd = sl.ucdVirt;
    const uint32_t byteLen = blocks * TB376FC_UFS_BLOCK_BYTES;
    int rc = TB376FC_UFS_ERR_HW;
    for (uint32_t attempt = 0u; attempt <= TB376FC_UFS_BUSY_RETRY_MAX; ++attempt) {
        if (attempt > 0u) {
            IOLockLock(owner->gate);
            owner->perfBusyRetries++;
            IOLockUnlock(owner->gate);
            ufsRetryBackoffWait(owner, tb376fc_ufs_busy_retry_delay_us(attempt - 1u), /*lockGate=*/true);
        }
        ufsZeroUcdSlot(ucd);
        ucd[0] = 0x01u;
        ucd[1] = 0x20u;
        ucd[2] = 0x00u;
        ucd[3] = static_cast<uint8_t>(sl.hwSlot);
        sm8735UfsWriteBe32(ucd + 12u, byteLen);
        ucd[16] = 0x2au;
        ucd[17] = fua ? 0x08u : 0x00u;
        sm8735UfsWriteBe32(ucd + 18u, static_cast<uint32_t>(physLba));
        sm8735UfsWriteBe16(ucd + 23u, static_cast<uint16_t>(blocks));

        rc = ufsStartSlot(owner, slotIdx, 1u, byteLen, wVirt, wPhys, wCapBytes, /*lockGate=*/true);
        if (rc == TB376FC_UFS_OK) {
            rc = ufsWaitSlot(owner, slotIdx, 1u, byteLen, wVirt, wPhys, /*isSync=*/false, /*lockGate=*/true);
        }
        if (rc != TB376FC_UFS_ERR_RETRY_BUSY) {
            break;
        }
    }
    if (rc == TB376FC_UFS_ERR_RETRY_BUSY) {
        rc = TB376FC_UFS_ERR_HW;
    }
    if (rc == TB376FC_UFS_OK) {
        IOLockLock(owner->gate);
        owner->perfWriteCmds++;
        IOLockUnlock(owner->gate);
    } else if (rc != TB376FC_UFS_ERR_FIREWALL_DENIED) {
        IOLockLock(owner->gate);
        if (!owner->quiescing && !ufsQuiesceAllSlotsLocked(owner)) {
            tb376fcInvokeQuiescePanic(&owner->ctrl);
            IOLockUnlock(owner->gate);
            return TB376FC_UFS_ERR_QUIESCE_FAILED;
        }
        IOLockUnlock(owner->gate);
    }
    return rc;
}

/*
 * Optimized APFS SYNCHRONIZE CACHE(10):
 *   1. Coalesces redundant back-to-back flushes when writeSeq <= syncedWriteSeq (0 writes since last flush)
 *      or when an in-flight hardware sync already covers writeSeq (unless forceHw == true).
 *   2. Enforces strict pre-sync barrier drain (hwInFlightMask == 0 & !exclusiveActive & !syncInFlight).
 *   3. Releases owner->gate & wakes READ slots during the 11-43 ms NAND flush (syncOptLevel == 2)
 *      and waits non-spinning via IOLockSleepDeadline + cooperative reader completion nudge!
 */
int ufsExecSyncCache10Opt(ControllerOwner *owner, bool forceHw) {
    if (!owner || !owner->gate) return TB376FC_UFS_ERR_ARG;

    IOLockLock(owner->gate);
    if (!owner->ctrl.online || !owner->dataWriteEnabled || owner->quiescing) {
        IOLockUnlock(owner->gate);
        return TB376FC_UFS_ERR_OFFLINE;
    }
    uint64_t wantSeq = owner->writeSeq;

    for (;;) {
        if (!owner->ctrl.online || !owner->dataWriteEnabled || owner->quiescing) {
            IOLockUnlock(owner->gate);
            return TB376FC_UFS_ERR_OFFLINE;
        }
        /* Never coalesce while an exclusive writer is actively executing WRITE(10), because
         * writeSeq is incremented on write completion! Wait for exclusiveActive to drain first. */
        if (owner->exclusiveActive && !owner->syncInFlight) {
            ufsLockSleep(owner->gate, &owner->barrierWaitEvent);
            continue;
        }
        wantSeq = owner->writeSeq;
        const uint32_t act = tb376fc_ufs_sync_decide(
            forceHw ? 1u : 0u, owner->syncOptLevel,
            wantSeq, owner->syncedWriteSeq,
            owner->syncInFlight ? 1u : 0u, owner->syncInFlightTargetSeq);
        if (act == TB376FC_UFS_SYNC_ACT_COALESCE_DONE) {
            owner->perfSyncCoalesced++;
            IOLockUnlock(owner->gate);
            return TB376FC_UFS_OK;
        }
        if (act == TB376FC_UFS_SYNC_ACT_WAIT_INFLIGHT) {
            while (owner->syncInFlight && owner->ctrl.online && !owner->quiescing) {
                ufsLockSleep(owner->gate, &owner->syncWaitEvent);
            }
            if (!owner->ctrl.online || owner->quiescing) {
                const int failRc = (owner->lastSyncRc != TB376FC_UFS_OK)
                                       ? owner->lastSyncRc
                                       : static_cast<int>(TB376FC_UFS_ERR_OFFLINE);
                IOLockUnlock(owner->gate);
                return failRc;
            }
            if (wantSeq <= owner->syncedWriteSeq && owner->lastSyncRc == TB376FC_UFS_OK) {
                owner->perfSyncCoalesced++;
                IOLockUnlock(owner->gate);
                return TB376FC_UFS_OK;
            }
            continue;
        }
        break;
    }

    /* Pre-sync strict barrier drain: wait for exclusiveActive==0, syncInFlight==0, hwInFlightMask==0, + free slot! */
    owner->barrierWaiters++;
    __atomic_fetch_add(&owner->barrierWaitersAtomic, 1u, __ATOMIC_RELEASE);
    int32_t chosenSlot = -1;
    for (;;) {
        if (!owner->ctrl.online || !owner->dataWriteEnabled || owner->quiescing) {
            owner->barrierWaiters--;
            __atomic_fetch_sub(&owner->barrierWaitersAtomic, 1u, __ATOMIC_RELEASE);
            ufsWakeAllWaitersLocked(owner);
            IOLockUnlock(owner->gate);
            return TB376FC_UFS_ERR_OFFLINE;
        }
        if (!forceHw && owner->syncOptLevel >= TB376FC_UFS_SYNC_OPT_COALESCE_EXCL &&
            !owner->exclusiveActive && wantSeq <= owner->syncedWriteSeq) {
            owner->barrierWaiters--;
            __atomic_fetch_sub(&owner->barrierWaitersAtomic, 1u, __ATOMIC_RELEASE);
            owner->perfSyncCoalesced++;
            ufsWakeAllWaitersLocked(owner);
            IOLockUnlock(owner->gate);
            return TB376FC_UFS_OK;
        }
        if (!owner->exclusiveActive && !owner->syncInFlight && owner->hwInFlightMask == 0u) {
            chosenSlot = tb376fc_ufs_find_free_slot(owner->leasedMask, owner->slotCount);
            if (chosenSlot >= 0) {
                break;
            }
        }
        ufsLockSleep(owner->gate, &owner->barrierWaitEvent);
    }

    owner->barrierWaiters--;
    __atomic_fetch_sub(&owner->barrierWaitersAtomic, 1u, __ATOMIC_RELEASE);

    const uint32_t syncSlot = static_cast<uint32_t>(chosenSlot);
    const bool keepExclusive = (owner->syncOptLevel < TB376FC_UFS_SYNC_OPT_COALESCE_CONC);
    const uint64_t targetSeq = owner->writeSeq;
    owner->leasedMask |= (UINT32_C(1) << syncSlot);
    owner->slots[syncSlot].inUse = true;
    owner->syncInFlight = true;
    owner->syncSlotIdx = syncSlot;
    owner->syncInFlightTargetSeq = targetSeq;
    /* Hold exclusiveActive across UTRLDBR submission so SYNCHRONIZE CACHE(10) is strictly
     * guaranteed to ring doorbell with hwInFlightMask == 0 before readers are released! */
    owner->exclusiveActive = true;
    bool holdsExclusive = true;
    IOLockUnlock(owner->gate);

    UfsSlot &sl = owner->slots[syncSlot];
    uint8_t *ucd = sl.ucdVirt;
    const uint64_t t0 = ufsNowUs();
    int rc = TB376FC_UFS_ERR_HW;
    for (uint32_t attempt = 0u; attempt <= TB376FC_UFS_BUSY_RETRY_MAX; ++attempt) {
        if (attempt > 0u) {
            IOLockLock(owner->gate);
            owner->perfBusyRetries++;
            IOLockUnlock(owner->gate);
            ufsRetryBackoffWait(owner, tb376fc_ufs_busy_retry_delay_us(attempt - 1u), /*lockGate=*/true);
            if (!holdsExclusive) {
                /* Re-drain any concurrent readers spawned during attempt 0 before re-ringing SYNC! */
                IOLockLock(owner->gate);
                owner->barrierWaiters++;
                __atomic_fetch_add(&owner->barrierWaitersAtomic, 1u, __ATOMIC_RELEASE);
                while (owner->ctrl.online && !owner->quiescing &&
                       (owner->exclusiveActive || owner->hwInFlightMask != 0u)) {
                    ufsLockSleep(owner->gate, &owner->barrierWaitEvent);
                }
                owner->barrierWaiters--;
                __atomic_fetch_sub(&owner->barrierWaitersAtomic, 1u, __ATOMIC_RELEASE);
                if (!owner->ctrl.online || owner->quiescing) {
                    ufsWakeAllWaitersLocked(owner);
                    IOLockUnlock(owner->gate);
                    rc = TB376FC_UFS_ERR_OFFLINE;
                    break;
                }
                owner->exclusiveActive = true;
                holdsExclusive = true;
                IOLockUnlock(owner->gate);
            }
        }
        ufsZeroUcdSlot(ucd);
        ucd[0] = 0x01u;
        ucd[1] = 0x00u;
        ucd[2] = 0x00u;
        ucd[3] = static_cast<uint8_t>(sl.hwSlot);
        ucd[16] = 0x35u;

        rc = ufsStartSlot(owner, syncSlot, 0u, 0u, nullptr, 0ULL, 0u, /*lockGate=*/true);
        if (rc == TB376FC_UFS_OK) {
            const uint32_t syncDbrBit = UINT32_C(1) << sl.hwSlot;
            __atomic_store_n(&owner->syncHwDbrBitAtomic, syncDbrBit, __ATOMIC_RELEASE);
            if (!keepExclusive && holdsExclusive) {
                /* Release exclusive lock & wake waiting readers immediately so reads run on slots != syncSlot
                 * concurrently during the NAND cache flush (opt-in syncOptLevel == 2)! */
                IOLockLock(owner->gate);
                owner->exclusiveActive = false;
                holdsExclusive = false;
                ufsLockWakeupAll(owner->gate, &owner->slotWaitEvent);
                IOLockUnlock(owner->gate);
            }
            rc = ufsWaitSlot(owner, syncSlot, 0u, 0u, nullptr, 0ULL, /*isSync=*/true, /*lockGate=*/true);
            __atomic_store_n(&owner->syncHwDbrBitAtomic, 0u, __ATOMIC_RELEASE);
        }
        if (rc != TB376FC_UFS_ERR_RETRY_BUSY) {
            break;
        }
    }
    if (rc == TB376FC_UFS_ERR_RETRY_BUSY) {
        rc = TB376FC_UFS_ERR_HW;
    }
    const uint64_t nowUs = ufsNowUs();
    const uint64_t durUs = (nowUs >= t0) ? (nowUs - t0) : 0ULL;

    IOLockLock(owner->gate);
    __atomic_store_n(&owner->syncHwDbrBitAtomic, 0u, __ATOMIC_RELEASE);
    owner->leasedMask &= ~(UINT32_C(1) << syncSlot);
    sl.inUse = false;
    owner->syncInFlight = false;
    if (holdsExclusive) {
        owner->exclusiveActive = false;
    }
    owner->lastSyncRc = rc;
    if (rc == TB376FC_UFS_OK) {
        if (targetSeq > owner->syncedWriteSeq) {
            owner->syncedWriteSeq = targetSeq;
        }
        owner->dataDirtySinceSync = (owner->writeSeq > owner->syncedWriteSeq);
        owner->perfSyncHwCmds++;
        owner->perfSyncTotalUs += durUs;
        __atomic_fetch_add(&tb376fc_ufs_data_syncs, 1ULL, __ATOMIC_RELAXED);
    } else if (rc != TB376FC_UFS_ERR_FIREWALL_DENIED) {
        if (!owner->quiescing && !ufsQuiesceAllSlotsLocked(owner)) {
            tb376fcInvokeQuiescePanic(&owner->ctrl);
            rc = TB376FC_UFS_ERR_QUIESCE_FAILED;
        }
    }
    ufsWakeAllWaitersLocked(owner);
    IOLockUnlock(owner->gate);
    return rc;
}

/*
 * Multi-Slot Fast VerifiedRoot RO window read path:
 *   - Runs COMPLETELY OUTSIDE owner->gate during DMA wait, post-DMA dc civac,
 *     vr_verify_block() SHA-256 verification, and writeCaller() copy!
 *   - Up to 8 concurrent threads run simultaneously across cache-line-isolated UTRL slots!
 *   - Multi-chunk reads (> 256 KiB or cross-extent) overlap 2 hardware slots (true HW QD=2
 *     pipelining even for a single thread!) using non-blocking secondary slot lease (0 deadlock!).
 *   - Preserves 100% per-4K SHA-256 verification, 0 unverified bytes leaked, and fail-closed quiesce!
 */
int ufsWindowReadSectorsFast(
    ControllerOwner *owner,
    uint32_t windowIndex,
    uint64_t startSector,
    uint64_t sectorCount,
    Tb376fcWriteCallerFn writeCaller,
    void *callerCtx,
    uint64_t *outBytesDelivered) {
    if (outBytesDelivered) {
        *outBytesDelivered = 0ULL;
    }
    if (!owner || windowIndex >= owner->ctrl.windowCount || !writeCaller) {
        return TB376FC_UFS_ERR_ARG;
    }
    Tb376fcUfsController *ctrl = &owner->ctrl;
    Tb376fcUfsWindowState *win = &ctrl->windows[windowIndex];
    if (!win->vrView.hashes || !owner->slots[0].bufVirt) {
        return TB376FC_UFS_ERR_OFFLINE;
    }
    if (sectorCount == 0ULL || startSector >= win->sectorCount ||
        sectorCount > win->sectorCount - startSector ||
        sectorCount > UINT64_MAX / TB376FC_UFS_SECTOR_BYTES) {
        return TB376FC_UFS_ERR_ARG;
    }

    const uint64_t totalBytes = sectorCount * TB376FC_UFS_SECTOR_BYTES;
    const uint64_t baseOff = startSector * TB376FC_UFS_SECTOR_BYTES;
    const uint32_t maxBlocks = ufsEffectiveMaxReadBlocks(owner);

    uint32_t sCur = 0u;
    int rc = ufsAcquireReadSlot(owner, /*requireDataWrite=*/false, &sCur);
    if (rc != TB376FC_UFS_OK) {
        return rc;
    }
    if (!win->online) {
        ufsReleaseReadSlot(owner, sCur);
        return TB376FC_UFS_ERR_OFFLINE;
    }

    uint64_t delivered = 0ULL;
    uint64_t localVerified = 0ULL;
    uint32_t extHint = 0u;
    Tb376fcUfsWindowChunkPlan cur;
    tb376fc_ufs_fast_zero(&cur, sizeof(cur));
    Tb376fcUfsWindowChunkPlan next;
    tb376fc_ufs_fast_zero(&next, sizeof(next));

    rc = tb376fc_ufs_plan_window_chunk(
        win->offset, win->size, baseOff, totalBytes, maxBlocks,
        ctrl->extents.extents, ctrl->extents.extentCount, ctrl->extents.totalBlocks,
        &extHint, &cur);
    if (rc != TB376FC_UFS_OK) {
        ufsReleaseReadSlot(owner, sCur);
        return rc;
    }

    uint64_t tCurStart = ufsNowUs();
    rc = ufsStartRead10OnSlot(owner, sCur, cur.physLba, cur.physBlocks, /*lockGate=*/true);
    if (rc != TB376FC_UFS_OK) {
        ufsReleaseReadSlot(owner, sCur);
        return rc;
    }

    uint32_t sNext = 0u;
    bool hasNextSlot = false;
    bool nextInFlight = false;
    uint64_t tNextStart = 0ULL;

    /* Immediately pipeline Chunk 1 into a 2nd HW slot before Chunk 0 even finishes (true HW QD=2)! */
    if (cur.chunkBytes < totalBytes && ufsTryAcquireReadSlot(owner, &sNext)) {
        hasNextSlot = true;
        rc = tb376fc_ufs_plan_window_chunk(
            win->offset, win->size, baseOff + cur.chunkBytes, totalBytes - cur.chunkBytes, maxBlocks,
            ctrl->extents.extents, ctrl->extents.extentCount, ctrl->extents.totalBlocks,
            &extHint, &next);
        if (rc != TB376FC_UFS_OK) {
            (void)ufsWaitRead10OnSlot(owner, sCur, cur.physLba, cur.physBlocks, tCurStart, /*lockGate=*/true);
            ufsReleaseReadSlot(owner, sNext);
            ufsReleaseReadSlot(owner, sCur);
            return rc;
        }
        tNextStart = ufsNowUs();
        rc = ufsStartRead10OnSlot(owner, sNext, next.physLba, next.physBlocks, /*lockGate=*/true);
        if (rc != TB376FC_UFS_OK) {
            if (owner->ctrl.online && !owner->quiescing) {
                (void)ufsWaitRead10OnSlot(owner, sCur, cur.physLba, cur.physBlocks, tCurStart, /*lockGate=*/true);
            }
            ufsReleaseReadSlot(owner, sNext);
            ufsReleaseReadSlot(owner, sCur);
            return rc;
        }
        nextInFlight = true;
    }

    for (;;) {
        rc = ufsWaitRead10OnSlot(owner, sCur, cur.physLba, cur.physBlocks, tCurStart, /*lockGate=*/true);
        if (rc != TB376FC_UFS_OK) {
            if (nextInFlight) {
                IOLockLock(owner->gate);
                const bool needDrainNext = owner->ctrl.online && !owner->quiescing;
                IOLockUnlock(owner->gate);
                if (needDrainNext) {
                    (void)ufsWaitRead10OnSlot(owner, sNext, next.physLba, next.physBlocks, tNextStart, /*lockGate=*/true);
                }
            }
            if (hasNextSlot) ufsReleaseReadSlot(owner, sNext);
            ufsReleaseReadSlot(owner, sCur);
            if (localVerified > 0ULL) {
                IOLockLock(owner->gate);
                ctrl->verifiedBlocks += localVerified;
                IOLockUnlock(owner->gate);
                __atomic_fetch_add(&tb376fc_ufs_ro_verified_blocks, localVerified, __ATOMIC_RELAXED);
            }
            if (outBytesDelivered) *outBytesDelivered = delivered;
            return rc;
        }

        const uint64_t nextDelivered = delivered + cur.chunkBytes;
        const bool hasMore = (nextDelivered < totalBytes);

        /* If more chunks remain and we don't have nextInFlight yet, try non-blocking 2nd slot now! */
        if (hasMore && !nextInFlight &&
            __atomic_load_n(&owner->barrierWaitersAtomic, __ATOMIC_ACQUIRE) == 0u) {
            if (!hasNextSlot && ufsTryAcquireReadSlot(owner, &sNext)) {
                hasNextSlot = true;
            }
            if (hasNextSlot) {
                rc = tb376fc_ufs_plan_window_chunk(
                    win->offset, win->size, baseOff + nextDelivered, totalBytes - nextDelivered, maxBlocks,
                    ctrl->extents.extents, ctrl->extents.extentCount, ctrl->extents.totalBlocks,
                    &extHint, &next);
                if (rc != TB376FC_UFS_OK) {
                    ufsReleaseReadSlot(owner, sNext);
                    ufsReleaseReadSlot(owner, sCur);
                    if (localVerified > 0ULL) {
                        IOLockLock(owner->gate);
                        ctrl->verifiedBlocks += localVerified;
                        IOLockUnlock(owner->gate);
                        __atomic_fetch_add(&tb376fc_ufs_ro_verified_blocks, localVerified, __ATOMIC_RELAXED);
                    }
                    if (outBytesDelivered) *outBytesDelivered = delivered;
                    return rc;
                }
                tNextStart = ufsNowUs();
                rc = ufsStartRead10OnSlot(owner, sNext, next.physLba, next.physBlocks, /*lockGate=*/true);
                if (rc != TB376FC_UFS_OK) {
                    ufsReleaseReadSlot(owner, sNext);
                    ufsReleaseReadSlot(owner, sCur);
                    if (localVerified > 0ULL) {
                        IOLockLock(owner->gate);
                        ctrl->verifiedBlocks += localVerified;
                        IOLockUnlock(owner->gate);
                        __atomic_fetch_add(&tb376fc_ufs_ro_verified_blocks, localVerified, __ATOMIC_RELAXED);
                    }
                    if (outBytesDelivered) *outBytesDelivered = delivered;
                    return rc;
                }
                nextInFlight = true;
            }
        }

        /* SHA-256 verification of every 4 KiB block COMPLETELY OUTSIDE owner->gate! */
        uint8_t *const curBuf = owner->slots[sCur].bufVirt;
        for (uint32_t off = 0u; off < cur.span; off += TB376FC_UFS_BLOCK_BYTES) {
            const uint32_t blockLen = (cur.span - off < TB376FC_UFS_BLOCK_BYTES)
                                          ? (cur.span - off)
                                          : TB376FC_UFS_BLOCK_BYTES;
            const uint64_t blockIdx = (cur.alignedBegin / TB376FC_UFS_BLOCK_BYTES) +
                                      (off / TB376FC_UFS_BLOCK_BYTES);
            if (vr_verify_block(&win->vrView, blockIdx, curBuf + off, blockLen, ctrl->ops.crypto) != VR_OK) {
                ufsLogSlotError(owner, 9u, sCur, owner->slots[sCur].hwSlot, TB376FC_UFS_ERR_BLOCK_INTEGRITY,
                               0u, 0u, 0u, 0u, 0u, 0u, 0u, static_cast<uint32_t>(blockIdx), windowIndex, 0u, 0u);
                IOLockLock(owner->gate);
                ctrl->integrityFailures++;
                ctrl->verifiedBlocks += localVerified;
                win->online = false;
                if (!ufsQuiesceAllSlotsLocked(owner)) {
                    tb376fcInvokeQuiescePanic(ctrl);
                }
                IOLockUnlock(owner->gate);
                if (localVerified > 0ULL) {
                    __atomic_fetch_add(&tb376fc_ufs_ro_verified_blocks, localVerified, __ATOMIC_RELAXED);
                }
                __atomic_fetch_add(&tb376fc_ufs_ro_integrity_failures, 1u, __ATOMIC_RELAXED);
                if (hasNextSlot) ufsReleaseReadSlot(owner, sNext);
                ufsReleaseReadSlot(owner, sCur);
                if (outBytesDelivered) *outBytesDelivered = delivered;
                return TB376FC_UFS_ERR_BLOCK_INTEGRITY;
            }
            localVerified++;
        }

        /* Copy verified bytes into caller's IOMemoryDescriptor COMPLETELY OUTSIDE owner->gate! */
        if (writeCaller(callerCtx, delivered, curBuf + cur.headPad, cur.chunkBytes) != 0) {
            if (nextInFlight) {
                /* Always drain in-flight secondary slot DMA before releasing or returning! */
                (void)ufsWaitRead10OnSlot(owner, sNext, next.physLba, next.physBlocks, tNextStart, /*lockGate=*/true);
            }
            if (hasNextSlot) ufsReleaseReadSlot(owner, sNext);
            ufsReleaseReadSlot(owner, sCur);
            if (localVerified > 0ULL) {
                IOLockLock(owner->gate);
                ctrl->verifiedBlocks += localVerified;
                IOLockUnlock(owner->gate);
                __atomic_fetch_add(&tb376fc_ufs_ro_verified_blocks, localVerified, __ATOMIC_RELAXED);
            }
            if (outBytesDelivered) *outBytesDelivered = delivered;
            return TB376FC_UFS_ERR_IO;
        }
        delivered = nextDelivered;

        if (!hasMore) {
            if (hasNextSlot) ufsReleaseReadSlot(owner, sNext);
            ufsReleaseReadSlot(owner, sCur);
            break;
        }

        if (nextInFlight) {
            const uint64_t afterNextDelivered = delivered + next.chunkBytes;
            const bool hasAfterNext = (afterNextDelivered < totalBytes);
            if (hasAfterNext &&
                __atomic_load_n(&owner->barrierWaitersAtomic, __ATOMIC_ACQUIRE) == 0u) {
                /* Launch Chunk N+2 on sCur RIGHT NOW while sNext is still in flight (continuous HW QD=2)! */
                Tb376fcUfsWindowChunkPlan afterNext;
                tb376fc_ufs_fast_zero(&afterNext, sizeof(afterNext));
                rc = tb376fc_ufs_plan_window_chunk(
                    win->offset, win->size, baseOff + afterNextDelivered, totalBytes - afterNextDelivered, maxBlocks,
                    ctrl->extents.extents, ctrl->extents.extentCount, ctrl->extents.totalBlocks,
                    &extHint, &afterNext);
                if (rc != TB376FC_UFS_OK) {
                    (void)ufsWaitRead10OnSlot(owner, sNext, next.physLba, next.physBlocks, tNextStart, /*lockGate=*/true);
                    ufsReleaseReadSlot(owner, sNext);
                    ufsReleaseReadSlot(owner, sCur);
                    if (localVerified > 0ULL) {
                        IOLockLock(owner->gate);
                        ctrl->verifiedBlocks += localVerified;
                        IOLockUnlock(owner->gate);
                        __atomic_fetch_add(&tb376fc_ufs_ro_verified_blocks, localVerified, __ATOMIC_RELAXED);
                    }
                    if (outBytesDelivered) *outBytesDelivered = delivered;
                    return rc;
                }
                const uint64_t tAfterStart = ufsNowUs();
                rc = ufsStartRead10OnSlot(owner, sCur, afterNext.physLba, afterNext.physBlocks, /*lockGate=*/true);
                if (rc != TB376FC_UFS_OK) {
                    if (owner->ctrl.online && !owner->quiescing) {
                        (void)ufsWaitRead10OnSlot(owner, sNext, next.physLba, next.physBlocks, tNextStart, /*lockGate=*/true);
                    }
                    ufsReleaseReadSlot(owner, sNext);
                    ufsReleaseReadSlot(owner, sCur);
                    if (localVerified > 0ULL) {
                        IOLockLock(owner->gate);
                        ctrl->verifiedBlocks += localVerified;
                        IOLockUnlock(owner->gate);
                        __atomic_fetch_add(&tb376fc_ufs_ro_verified_blocks, localVerified, __ATOMIC_RELAXED);
                    }
                    if (outBytesDelivered) *outBytesDelivered = delivered;
                    return rc;
                }
                const uint32_t oldCurSlot = sCur;
                sCur = sNext;
                ufsCopyChunkPlan(&cur, &next);
                tCurStart = tNextStart;
                sNext = oldCurSlot;
                ufsCopyChunkPlan(&next, &afterNext);
                tNextStart = tAfterStart;
                hasNextSlot = true;
                nextInFlight = true;
            } else {
                ufsReleaseReadSlot(owner, sCur);
                sCur = sNext;
                ufsCopyChunkPlan(&cur, &next);
                tCurStart = tNextStart;
                hasNextSlot = false;
                nextInFlight = false;
            }
        } else {
            if (hasNextSlot) {
                ufsReleaseReadSlot(owner, sNext);
                hasNextSlot = false;
            }
            if (__atomic_load_n(&owner->barrierWaitersAtomic, __ATOMIC_ACQUIRE) != 0u) {
                ufsReleaseReadSlot(owner, sCur);
                rc = ufsAcquireReadSlot(owner, /*requireDataWrite=*/false, &sCur);
                if (rc != TB376FC_UFS_OK) {
                    if (localVerified > 0ULL) {
                        IOLockLock(owner->gate);
                        ctrl->verifiedBlocks += localVerified;
                        IOLockUnlock(owner->gate);
                        __atomic_fetch_add(&tb376fc_ufs_ro_verified_blocks, localVerified, __ATOMIC_RELAXED);
                    }
                    if (outBytesDelivered) *outBytesDelivered = delivered;
                    return rc;
                }
            }
            rc = tb376fc_ufs_plan_window_chunk(
                win->offset, win->size, baseOff + delivered, totalBytes - delivered, maxBlocks,
                ctrl->extents.extents, ctrl->extents.extentCount, ctrl->extents.totalBlocks,
                &extHint, &cur);
            if (rc != TB376FC_UFS_OK) {
                ufsReleaseReadSlot(owner, sCur);
                if (localVerified > 0ULL) {
                    IOLockLock(owner->gate);
                    ctrl->verifiedBlocks += localVerified;
                    IOLockUnlock(owner->gate);
                    __atomic_fetch_add(&tb376fc_ufs_ro_verified_blocks, localVerified, __ATOMIC_RELAXED);
                }
                if (outBytesDelivered) *outBytesDelivered = delivered;
                return rc;
            }
            tCurStart = ufsNowUs();
            rc = ufsStartRead10OnSlot(owner, sCur, cur.physLba, cur.physBlocks, /*lockGate=*/true);
            if (rc != TB376FC_UFS_OK) {
                ufsReleaseReadSlot(owner, sCur);
                if (localVerified > 0ULL) {
                    IOLockLock(owner->gate);
                    ctrl->verifiedBlocks += localVerified;
                    IOLockUnlock(owner->gate);
                    __atomic_fetch_add(&tb376fc_ufs_ro_verified_blocks, localVerified, __ATOMIC_RELAXED);
                }
                if (outBytesDelivered) *outBytesDelivered = delivered;
                return rc;
            }
        }
    }

    if (localVerified > 0ULL) {
        IOLockLock(owner->gate);
        ctrl->verifiedBlocks += localVerified;
        IOLockUnlock(owner->gate);
        __atomic_fetch_add(&tb376fc_ufs_ro_verified_blocks, localVerified, __ATOMIC_RELAXED);
    }
    if (outBytesDelivered) {
        *outBytesDelivered = delivered;
    }
    return TB376FC_UFS_OK;
}

int ufsReadLogicalFromExtentsOnSlot(
    ControllerOwner *owner,
    uint32_t slotIdx,
    bool lockGate,
    const Tb376fcShngextExtent *exts,
    uint32_t extCount,
    uint64_t totalBlocks,
    uint64_t logicalStart,
    uint32_t blockCount,
    uint8_t *dst,
    bool isExclusiveCaller = false) {
    if (!owner || slotIdx >= owner->slotCount || !exts || extCount == 0u || !dst || blockCount == 0u) {
        return TB376FC_UFS_ERR_ARG;
    }
    if (logicalStart >= totalBlocks || blockCount > totalBlocks - logicalStart) {
        return TB376FC_UFS_ERR_SHNGEXT_BOUNDS;
    }
    const uint32_t maxReadBlocks = ufsEffectiveMaxReadBlocks(owner);
    uint64_t rem = blockCount;
    uint64_t cur = logicalStart;
    size_t dstOff = 0u;
    uint32_t idx = 0u;
    while (rem > 0ULL) {
        const Tb376fcShngextExtent *ext = tb376fc_ufs_find_extent_bsearch(exts, extCount, cur, &idx);
        if (!ext) return TB376FC_UFS_ERR_SHNGEXT_BOUNDS;
        const uint64_t offInExt = cur - ext->logicalBlockStart;
        const uint64_t avail = ext->blockCount - offInExt;
        uint32_t chunk = static_cast<uint32_t>((rem < avail) ? rem : avail);
        if (chunk > maxReadBlocks) chunk = maxReadBlocks;
        const int rc = ufsExecRead10OnSlot(owner, slotIdx, ext->lbaStart + offInExt, chunk, lockGate, isExclusiveCaller);
        if (rc != TB376FC_UFS_OK) return rc;
        const size_t chunkBytes = static_cast<size_t>(chunk) * TB376FC_UFS_BLOCK_BYTES;
        tb376fc_ufs_fast_copy(dst + dstOff, owner->slots[slotIdx].bufVirt, chunkBytes);
        dstOff += chunkBytes;
        cur += chunk;
        rem -= chunk;
    }
    return TB376FC_UFS_OK;
}

int ufsReadLogicalFromExtents(
    ControllerOwner *owner,
    const Tb376fcShngextExtent *exts,
    uint32_t extCount,
    uint64_t totalBlocks,
    uint64_t logicalStart,
    uint32_t blockCount,
    uint8_t *dst) {
    return ufsReadLogicalFromExtentsOnSlot(
        owner, 0u, /*lockGate=*/true, exts, extCount, totalBlocks, logicalStart, blockCount, dst, /*isExclusiveCaller=*/true);
}

int ufsInitFirmwareContainer(ControllerOwner *owner, const uint8_t *fwBlob, size_t fwLen, const uint8_t *trustedKey) {
    if (!owner || !fwBlob || fwLen == 0u) return TB376FC_UFS_ERR_SHNGFW_FORMAT;
    int rc = tb376fcP0ParseAndVerifyShngfw01(fwBlob, fwLen, trustedKey, owner->ctrl.ops.crypto, &owner->fwState.extents);
    if (rc != TB376FC_UFS_OK) return rc;
    if (!tb376fcP0ExtentArrayDisjoint(owner->ctrl.extents.extents, owner->ctrl.extents.extentCount,
                                      owner->fwState.extents.extents, owner->fwState.extents.extentCount)) {
        sm8735UfsZero(&owner->fwState, sizeof(owner->fwState));
        return TB376FC_UFS_ERR_SHNGFW_OVERLAP;
    }

    uint8_t *superBuf = static_cast<uint8_t *>(owner->ctrl.ops.allocZero(owner->ctrl.ops.ctx, TB376FC_SHNGFW01_SUPER_BYTES));
    uint8_t *indexBuf = static_cast<uint8_t *>(owner->ctrl.ops.allocZero(owner->ctrl.ops.ctx, TB376FC_SHNGFW01_INDEX_BYTES));
    const size_t maxEntBytes = static_cast<size_t>(TB376FC_SHNGFW01_MAX_FILES) * sizeof(Tb376fcShngfw01Entry);
    Tb376fcShngfw01Entry *tmpEnts = static_cast<Tb376fcShngfw01Entry *>(owner->ctrl.ops.allocZero(owner->ctrl.ops.ctx, maxEntBytes));
    if (!superBuf || !indexBuf || !tmpEnts) {
        if (tmpEnts) owner->ctrl.ops.freeMem(owner->ctrl.ops.ctx, tmpEnts, maxEntBytes);
        if (indexBuf) owner->ctrl.ops.freeMem(owner->ctrl.ops.ctx, indexBuf, TB376FC_SHNGFW01_INDEX_BYTES);
        if (superBuf) owner->ctrl.ops.freeMem(owner->ctrl.ops.ctx, superBuf, TB376FC_SHNGFW01_SUPER_BYTES);
        sm8735UfsZero(&owner->fwState, sizeof(owner->fwState));
        return TB376FC_UFS_ERR_NOMEM;
    }

    rc = ufsReadLogicalFromExtents(owner, owner->fwState.extents.extents, owner->fwState.extents.extentCount,
                                  owner->fwState.extents.totalBlocks, 0ULL, 1u, superBuf);
    if (rc == TB376FC_UFS_OK) {
        rc = ufsReadLogicalFromExtents(owner, owner->fwState.extents.extents, owner->fwState.extents.extentCount,
                                      owner->fwState.extents.totalBlocks, 1ULL, TB376FC_SHNGFW01_INDEX_BLOCKS, indexBuf);
    }
    uint32_t count = 0u;
    if (rc == TB376FC_UFS_OK) {
        rc = tb376fcP0VerifyShngfw01SuperAndIndex(superBuf, TB376FC_SHNGFW01_SUPER_BYTES,
                                                  indexBuf, TB376FC_SHNGFW01_INDEX_BYTES,
                                                  &owner->fwState.extents, owner->ctrl.ops.crypto,
                                                  tmpEnts, &count);
    }
    owner->ctrl.ops.freeMem(owner->ctrl.ops.ctx, indexBuf, TB376FC_SHNGFW01_INDEX_BYTES);
    owner->ctrl.ops.freeMem(owner->ctrl.ops.ctx, superBuf, TB376FC_SHNGFW01_SUPER_BYTES);
    if (rc != TB376FC_UFS_OK || count == 0u) {
        owner->ctrl.ops.freeMem(owner->ctrl.ops.ctx, tmpEnts, maxEntBytes);
        sm8735UfsZero(&owner->fwState, sizeof(owner->fwState));
        return (rc != TB376FC_UFS_OK) ? rc : TB376FC_UFS_ERR_SHNGFW_FORMAT;
    }

    const size_t compactBytes = static_cast<size_t>(count) * sizeof(Tb376fcShngfw01Entry);
    Tb376fcShngfw01Entry *compact = static_cast<Tb376fcShngfw01Entry *>(owner->ctrl.ops.allocZero(owner->ctrl.ops.ctx, compactBytes));
    if (!compact) {
        owner->ctrl.ops.freeMem(owner->ctrl.ops.ctx, tmpEnts, maxEntBytes);
        sm8735UfsZero(&owner->fwState, sizeof(owner->fwState));
        return TB376FC_UFS_ERR_NOMEM;
    }
    sm8735UfsCopy(compact, tmpEnts, compactBytes);
    owner->ctrl.ops.freeMem(owner->ctrl.ops.ctx, tmpEnts, maxEntBytes);

    owner->fwEntries = compact;
    owner->fwEntriesAllocBytes = compactBytes;
    owner->fwState.entryCount = count;
    owner->fwState.containerBytes = owner->fwState.extents.containerBytes;
    owner->fwState.ready = true;
    return TB376FC_UFS_OK;
}

int ufsValidateDataContainer(ControllerOwner *owner, const uint8_t *datBlob, size_t datLen, const uint8_t *trustedKey) {
    if (!owner || !datBlob || datLen == 0u) return TB376FC_UFS_ERR_SHNGDAT_FORMAT;
    owner->dataWriteEnabled = false;
    int rc = tb376fcP0ParseAndVerifyShngdat1(datBlob, datLen, trustedKey, owner->ctrl.ops.crypto, &owner->dataTbl);
    if (rc != TB376FC_UFS_OK) return rc;

    if (!tb376fcP0ExtentArrayDisjoint(owner->ctrl.extents.extents, owner->ctrl.extents.extentCount,
                                      owner->dataTbl.extents, owner->dataTbl.extentCount)) {
        sm8735UfsZero(&owner->dataTbl, sizeof(owner->dataTbl));
        return TB376FC_UFS_ERR_SHNGDAT_OVERLAP;
    }
    if (owner->fwState.extents.verified &&
        !tb376fcP0ExtentArrayDisjoint(owner->fwState.extents.extents, owner->fwState.extents.extentCount,
                                      owner->dataTbl.extents, owner->dataTbl.extentCount)) {
        sm8735UfsZero(&owner->dataTbl, sizeof(owner->dataTbl));
        return TB376FC_UFS_ERR_SHNGDAT_OVERLAP;
    }

    uint8_t blockBuf[TB376FC_UFS_BLOCK_BYTES];
    rc = ufsReadLogicalFromExtents(owner, owner->dataTbl.extents, owner->dataTbl.extentCount,
                                  owner->dataTbl.totalBlocks, 0ULL, 1u, blockBuf);
    if (rc != TB376FC_UFS_OK) {
        sm8735UfsZero(&owner->dataTbl, sizeof(owner->dataTbl));
        return rc;
    }
    rc = tb376fcP0VerifyShngdat1CanaryBlock0(blockBuf, sizeof(blockBuf), owner->ctrl.ops.crypto, &owner->dataTbl);
    if (rc != TB376FC_UFS_OK) {
        sm8735UfsZero(&owner->dataTbl, sizeof(owner->dataTbl));
        return rc;
    }

    rc = ufsReadLogicalFromExtents(owner, owner->dataTbl.extents, owner->dataTbl.extentCount,
                                  owner->dataTbl.totalBlocks, 1ULL, 1u, blockBuf);
    if (rc != TB376FC_UFS_OK) {
        sm8735UfsZero(&owner->dataTbl, sizeof(owner->dataTbl));
        return rc;
    }
    rc = tb376fcP0VerifyApfsNxsbBlock(blockBuf, sizeof(blockBuf), &owner->dataTbl);
    if (rc != TB376FC_UFS_OK) {
        sm8735UfsZero(&owner->dataTbl, sizeof(owner->dataTbl));
        return rc;
    }
    return TB376FC_UFS_OK;
}

void releaseOwnerRef(ControllerOwner *cur) {
    const bool lastRef = (cur->refCount > 0u) && (--cur->refCount == 0u);
    if (lastRef) {
        const bool quiesced = ufsQuiesceAllSlotsLocked(cur);
        if (!quiesced) {
            tb376fcInvokeQuiescePanic(&cur->ctrl);
            IOLockUnlock(cur->gate);
            return;
        }
#ifdef TB376FC_UFS_HOST_TEST
        void (*freeMemFn)(void *, void *, size_t) = cur->ctrl.ops.freeMem;
        void *opsCtx = cur->ctrl.ops.ctx;
#endif
        ufsFreeOwnerResources(cur);
        tb376fcControllerDestroy(&cur->ctrl);
        IOLockUnlock(cur->gate);
        IOLockFree(cur->gate);
        cur->gate = nullptr;
#ifndef TB376FC_UFS_HOST_TEST
        if (cur->ownsMmio) {
            unmapMmioWindow(&cur->hc);
            unmapMmioWindow(&cur->smmu);
            unmapMmioWindow(&cur->gcc);
        }
        delete cur;
#else
        if (freeMemFn) freeMemFn(opsCtx, cur, sizeof(ControllerOwner));
#endif
    } else {
        IOLockUnlock(cur->gate);
    }
}

void dropOwnerSetupRef(ControllerOwner *owner) {
    if (!owner || !owner->gate) return;
    IOLockLock(owner->gate);
    releaseOwnerRef(owner);
}

}  // namespace

class Tb376fcUfsWindowDevice : public IOBlockStorageDevice {
    OSDeclareDefaultStructors(Tb376fcUfsWindowDevice)

    ControllerOwner *owner = nullptr;
    uint32_t windowIndex = 0;
    uint64_t sectorCount = 0;
    uint32_t windowId = 0;
    char productString[48];

public:
    bool initWithOwner(ControllerOwner *ctrlOwner, uint32_t idx);
    bool authenticatesVolume(const char *uuid, uint8_t *manifestDigest) const;
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    void free() override;

    IOReturn doEjectMedia() override { return kIOReturnUnsupported; }
    IOReturn doFormatMedia(UInt64) override { return kIOReturnNotWritable; }
    UInt32 doGetFormatCapacities(UInt64 *, UInt32) const override { return 0; }
    char *getVendorString() override { return const_cast<char *>("TB376FC"); }
    char *getProductString() override { return productString; }
    char *getRevisionString() override { return const_cast<char *>("1.0"); }
    char *getAdditionalDeviceInfoString() override {
        return const_cast<char *>("SHNGEXT1 extent-locked VerifiedRoot");
    }
    IOReturn reportBlockSize(UInt64 *value) override {
        if (!value) return kIOReturnBadArgument;
        *value = TB376FC_UFS_SECTOR_BYTES;
        return kIOReturnSuccess;
    }
    IOReturn reportEjectability(bool *value) override {
        if (!value) return kIOReturnBadArgument;
        *value = false;
        return kIOReturnSuccess;
    }
    IOReturn reportMaxValidBlock(UInt64 *value) override {
        if (!value || !sectorCount) return kIOReturnBadArgument;
        *value = sectorCount - 1ULL;
        return kIOReturnSuccess;
    }
    IOReturn reportMediaState(bool *present, bool *changed) override {
        if (!present) return kIOReturnBadArgument;
        const bool ready = owner && owner->ctrl.online &&
                           windowIndex < owner->ctrl.windowCount &&
                           owner->ctrl.windows[windowIndex].online;
        *present = ready;
        if (changed) *changed = false;
        return kIOReturnSuccess;
    }
    IOReturn reportRemovability(bool *value) override {
        if (!value) return kIOReturnBadArgument;
        *value = false;
        return kIOReturnSuccess;
    }
    IOReturn reportWriteProtection(bool *value) override {
        if (!value) return kIOReturnBadArgument;
        *value = true;
        return kIOReturnSuccess;
    }
    IOReturn doSynchronizeCache() override {
        const bool ready = owner && owner->ctrl.online &&
                           windowIndex < owner->ctrl.windowCount &&
                           owner->ctrl.windows[windowIndex].online;
        return ready ? kIOReturnSuccess : kIOReturnNotReady;
    }
    IOReturn doSynchronize(UInt64, UInt64, IOOptionBits) override { return doSynchronizeCache(); }
    IOReturn getWriteCacheState(bool *value) override {
        if (!value) return kIOReturnBadArgument;
        *value = false;
        return kIOReturnSuccess;
    }
    IOReturn setWriteCacheState(bool) override { return kIOReturnUnsupported; }
    IOReturn doAsyncReadWrite(IOMemoryDescriptor *buffer, UInt64 block, UInt64 count,
                              IOStorageAttributes *attributes, IOStorageCompletion *completion) override;

    const Tb376fcUfsController *controllerState() const {
        return owner ? &owner->ctrl : nullptr;
    }
};

OSDefineMetaClassAndStructors(Tb376fcUfsWindowDevice, IOBlockStorageDevice)

bool Tb376fcUfsWindowDevice::initWithOwner(ControllerOwner *ctrlOwner, uint32_t idx) {
    if (!IOBlockStorageDevice::init(nullptr) || !ctrlOwner || idx >= ctrlOwner->ctrl.windowCount) {
        return false;
    }
    const Tb376fcUfsWindowState &win = ctrlOwner->ctrl.windows[idx];
    if (!win.online || !win.sectorCount) return false;
    owner = ctrlOwner;
    windowIndex = idx;
    sectorCount = win.sectorCount;
    windowId = win.windowId;
    tb376fc_ufs_fast_zero(productString, sizeof(productString));
    snprintf(productString, sizeof(productString), "Verified UFS %.24s", win.name);
    if (owner->gate) {
        IOLockLock(owner->gate);
        owner->refCount++;
        IOLockUnlock(owner->gate);
    } else {
        owner->refCount++;
    }
    return true;
}

bool Tb376fcUfsWindowDevice::start(IOService *provider) {
    if (!IOBlockStorageDevice::start(provider) || !owner) return false;
#ifndef TB376FC_UFS_HOST_TEST
    OSDictionary *characteristics = OSDictionary::withCapacity(1);
    OSString *medium = OSString::withCString(kIOPropertyMediumTypeSolidStateKey);
    if (characteristics && medium && characteristics->setObject(kIOPropertyMediumTypeKey, medium)) {
        setProperty(kIOPropertyDeviceCharacteristicsKey, characteristics);
    }
    OSSafeReleaseNULL(medium);
    OSSafeReleaseNULL(characteristics);
#endif
    return true;
}

bool Tb376fcUfsWindowDevice::authenticatesVolume(const char *uuid, uint8_t *manifestDigest) const {
    if (!uuid || !owner || !owner->ctrl.online || windowIndex >= owner->ctrl.windowCount) return false;
    const Tb376fcUfsWindowState &win = owner->ctrl.windows[windowIndex];
    if (!win.online || !win.sealedStorage || !win.vrView.hashes) return false;
    char expected[37];
    tb376fc_ufs_fast_zero(expected, sizeof(expected));
    tb376fcFormatUuid(win.vrView.volume_uuid, expected);
    if (strcmp(uuid, expected) != 0) return false;
    if (manifestDigest) {
        SHA384_CTX context;
        SHA384_Init(&context);
        SHA384_Update(&context, win.sealedStorage, win.envelopeBytes);
        SHA384_Final(manifestDigest, &context);
    }
    return true;
}

IOReturn Tb376fcUfsWindowDevice::doAsyncReadWrite(
    IOMemoryDescriptor *buffer, UInt64 block, UInt64 count,
    IOStorageAttributes *, IOStorageCompletion *completion) {
    if (!buffer || !completion || !completion->action || !count || block >= sectorCount ||
        count > sectorCount - block || count > UINT64_MAX / TB376FC_UFS_SECTOR_BYTES ||
        buffer->getLength() < count * TB376FC_UFS_SECTOR_BYTES) {
        return kIOReturnBadArgument;
    }
    if (buffer->getDirection() != kIODirectionIn) {
        return kIOReturnNotWritable;
    }
    if (!owner || !owner->gate) return kIOReturnNotReady;

    retain();
    uint64_t actual = 0;
    /* Runs multi-slot hardware I/O + vr_verify_block() SHA-256 + writeBytes() OUTSIDE owner->gate! */
    const int rc = ufsWindowReadSectorsFast(
        owner, windowIndex, block, count, writeToIoMemoryDescriptor, buffer, &actual);

    completion->action(completion->target, completion->parameter, mapControllerError(rc), actual);
    release();
    return kIOReturnSuccess;
}

void Tb376fcUfsWindowDevice::stop(IOService *provider) {
    if (owner && owner->gate) {
        IOLockLock(owner->gate);
        if (windowIndex < TB376FC_UFS_MAX_WINDOWS) {
            owner->ctrl.windows[windowIndex].online = false;
        }
        IOLockUnlock(owner->gate);
    }
    IOBlockStorageDevice::stop(provider);
}

void Tb376fcUfsWindowDevice::free() {
    if (owner) {
        ControllerOwner *cur = owner;
        owner = nullptr;
        if (cur->gate) {
            IOLockLock(cur->gate);
            if (windowIndex < TB376FC_UFS_MAX_WINDOWS) {
                cur->ctrl.windows[windowIndex].online = false;
            }
            releaseOwnerRef(cur);
        }
    }
    IOBlockStorageDevice::free();
}

class Tb376fcUfsDataWindowDevice : public IOBlockStorageDevice {
    OSDeclareDefaultStructors(Tb376fcUfsDataWindowDevice)

    ControllerOwner *owner = nullptr;
    uint64_t sectorCount = 0;
    uint64_t dataBlockCount = 0;
    bool online = false;
    bool writeCacheEnabled = true;

public:
    bool initWithOwner(ControllerOwner *ctrlOwner);
    bool seedInfo(uint64_t *outBase, uint64_t *outBytes, uint8_t outHash[32]) const;
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    void free() override;

    IOReturn doEjectMedia() override { return kIOReturnUnsupported; }
    IOReturn doFormatMedia(UInt64) override { return kIOReturnUnsupported; }
    UInt32 doGetFormatCapacities(UInt64 *, UInt32) const override { return 0; }
    char *getVendorString() override { return const_cast<char *>("TB376FC"); }
    char *getProductString() override { return const_cast<char *>("Pinned UFS 4.0 APFS Data"); }
    char *getRevisionString() override { return const_cast<char *>("1.0"); }
    char *getAdditionalDeviceInfoString() override {
        return const_cast<char *>("SHNGDAT1 LBA-0 canary + per-request LBA write-firewall");
    }
    IOReturn reportBlockSize(UInt64 *value) override {
        if (!value) return kIOReturnBadArgument;
        *value = TB376FC_UFS_SECTOR_BYTES;
        return kIOReturnSuccess;
    }
    IOReturn reportEjectability(bool *value) override {
        if (!value) return kIOReturnBadArgument;
        *value = false;
        return kIOReturnSuccess;
    }
    IOReturn reportMaxValidBlock(UInt64 *value) override {
        if (!value || !sectorCount) return kIOReturnBadArgument;
        *value = sectorCount - 1ULL;
        return kIOReturnSuccess;
    }
    IOReturn reportMediaState(bool *present, bool *changed) override {
        if (!present) return kIOReturnBadArgument;
        *present = __atomic_load_n(&online, __ATOMIC_ACQUIRE) && owner && owner->ctrl.online && owner->dataWriteEnabled;
        if (changed) *changed = false;
        return kIOReturnSuccess;
    }
    IOReturn reportRemovability(bool *value) override {
        if (!value) return kIOReturnBadArgument;
        *value = false;
        return kIOReturnSuccess;
    }
    IOReturn reportWriteProtection(bool *value) override {
        if (!value) return kIOReturnBadArgument;
        *value = false;
        return kIOReturnSuccess;
    }
    IOReturn doSynchronizeCache() override;
    IOReturn doSynchronize(UInt64, UInt64, IOOptionBits) override { return doSynchronizeCache(); }
    IOReturn getWriteCacheState(bool *value) override {
        if (!value) return kIOReturnBadArgument;
        *value = writeCacheEnabled;
        return kIOReturnSuccess;
    }
    IOReturn setWriteCacheState(bool enabled) override {
        if (!enabled) {
            const IOReturn flushRc = doSynchronizeCache();
            if (flushRc != kIOReturnSuccess) return flushRc;
        }
        writeCacheEnabled = enabled;
        return kIOReturnSuccess;
    }
    IOReturn doAsyncReadWrite(IOMemoryDescriptor *buffer, UInt64 block, UInt64 count,
                              IOStorageAttributes *attributes, IOStorageCompletion *completion) override;
};

OSDefineMetaClassAndStructors(Tb376fcUfsDataWindowDevice, IOBlockStorageDevice)

bool Tb376fcUfsDataWindowDevice::initWithOwner(ControllerOwner *ctrlOwner) {
    if (!IOBlockStorageDevice::init(nullptr) || !ctrlOwner ||
        !ctrlOwner->dataTbl.descriptorVerified || !ctrlOwner->dataTbl.canaryVerified ||
        !ctrlOwner->dataTbl.apfsVerified || ctrlOwner->dataTbl.dataBlocks == 0ULL) {
        return false;
    }
    owner = ctrlOwner;
    dataBlockCount = ctrlOwner->dataTbl.dataBlocks;
    sectorCount = dataBlockCount * (TB376FC_UFS_BLOCK_BYTES / TB376FC_UFS_SECTOR_BYTES);
    writeCacheEnabled = !ctrlOwner->dataFua;
    online = true;
    if (owner->gate) {
        IOLockLock(owner->gate);
        owner->refCount++;
        IOLockUnlock(owner->gate);
    } else {
        owner->refCount++;
    }
    return true;
}

bool Tb376fcUfsDataWindowDevice::seedInfo(uint64_t *outBase, uint64_t *outBytes, uint8_t outHash[32]) const {
    if (!outBase || !outBytes || !outHash || !__atomic_load_n(&online, __ATOMIC_ACQUIRE) || !owner || !owner->gate) return false;
    IOLockLock(owner->gate);
    const bool ready = __atomic_load_n(&online, __ATOMIC_ACQUIRE) && owner->ctrl.online && owner->dataWriteEnabled && dataBlockCount > 0ULL;
    if (ready) {
        *outBase = 0ULL;
        *outBytes = dataBlockCount * TB376FC_UFS_BLOCK_BYTES;
        sm8735UfsCopy(outHash, owner->dataTbl.seedIdentitySha256, 32u);
    }
    IOLockUnlock(owner->gate);
    return ready;
}

bool Tb376fcUfsDataWindowDevice::start(IOService *provider) {
    if (!IOBlockStorageDevice::start(provider) || !owner) return false;
#ifndef TB376FC_UFS_HOST_TEST
    OSDictionary *characteristics = OSDictionary::withCapacity(1);
    OSString *medium = OSString::withCString(kIOPropertyMediumTypeSolidStateKey);
    if (characteristics && medium && characteristics->setObject(kIOPropertyMediumTypeKey, medium)) {
        setProperty(kIOPropertyDeviceCharacteristicsKey, characteristics);
    }
    OSSafeReleaseNULL(medium);
    OSSafeReleaseNULL(characteristics);
#endif
    return true;
}

IOReturn Tb376fcUfsDataWindowDevice::doSynchronizeCache() {
    if (!__atomic_load_n(&online, __ATOMIC_ACQUIRE) || !owner || !owner->gate) return kIOReturnNotReady;
    const int rc = ufsExecSyncCache10Opt(owner, /*forceHw=*/false);
    return mapControllerError(rc);
}

IOReturn Tb376fcUfsDataWindowDevice::doAsyncReadWrite(
    IOMemoryDescriptor *buffer, UInt64 block, UInt64 count,
    IOStorageAttributes *, IOStorageCompletion *completion) {
    if (!buffer || !completion || !completion->action || !count || block >= sectorCount ||
        count > sectorCount - block || count > UINT64_MAX / TB376FC_UFS_SECTOR_BYTES ||
        buffer->getLength() < count * TB376FC_UFS_SECTOR_BYTES) {
        return kIOReturnBadArgument;
    }
    const bool isWrite = (buffer->getDirection() == kIODirectionOut);
    if (!isWrite && buffer->getDirection() != kIODirectionIn) {
        return kIOReturnBadArgument;
    }
    if (!__atomic_load_n(&online, __ATOMIC_ACQUIRE) || !owner || !owner->gate) return kIOReturnNotReady;

    retain();

    uint64_t curSector = block;
    uint64_t remSectors = count;
    uint64_t bufOffset = 0ULL;
    int rc = TB376FC_UFS_OK;

    if (!isWrite) {
        /* Multi-slot concurrent READ path on APFS Data (unlocked DMA wait + copy, runs concurrently with SYNC!). */
        uint32_t slotIdx = 0u;
        rc = ufsAcquireReadSlot(owner, /*requireDataWrite=*/true, &slotIdx);
        if (rc != TB376FC_UFS_OK) {
            release();
            return mapControllerError(rc);
        }
        if (!__atomic_load_n(&online, __ATOMIC_ACQUIRE)) {
            ufsReleaseReadSlot(owner, slotIdx);
            release();
            return kIOReturnNotReady;
        }
        const uint32_t maxChunkBlocks = ufsEffectiveMaxReadBlocks(owner);
        while (remSectors > 0ULL) {
            if ((curSector & 7ULL) == 0ULL && remSectors >= 8ULL) {
                const uint64_t apfsBlock = curSector >> 3;
                const uint64_t maxReqBlocks64 = remSectors >> 3;
                const uint32_t reqBlocks = (maxReqBlocks64 > maxChunkBlocks)
                                               ? maxChunkBlocks
                                               : static_cast<uint32_t>(maxReqBlocks64);
                uint64_t physLba = 0ULL;
                uint32_t chunkBlocks = 0u;
                rc = tb376fcP0MapDataLogicalToPhysRun(
                    &owner->dataTbl, apfsBlock, reqBlocks, maxChunkBlocks,
                    &physLba, &chunkBlocks);
                if (rc != TB376FC_UFS_OK) break;

                const size_t chunkBytes = static_cast<size_t>(chunkBlocks) * TB376FC_UFS_BLOCK_BYTES;
                rc = ufsExecRead10OnSlot(owner, slotIdx, physLba, chunkBlocks, /*lockGate=*/true);
                if (rc != TB376FC_UFS_OK) break;
                if (buffer->writeBytes(bufOffset, owner->slots[slotIdx].bufVirt, chunkBytes) != chunkBytes) {
                    rc = TB376FC_UFS_ERR_IO;
                    break;
                }
                __atomic_fetch_add(&tb376fc_ufs_data_reads, chunkBlocks, __ATOMIC_RELAXED);
                const uint64_t doneSectors = static_cast<uint64_t>(chunkBlocks) * 8ULL;
                curSector += doneSectors;
                remSectors -= doneSectors;
                bufOffset += chunkBytes;
            } else {
                const uint64_t apfsBlock = curSector >> 3;
                const uint32_t secInBlock = static_cast<uint32_t>(curSector & 7ULL);
                const uint32_t availSec = 8u - secInBlock;
                const uint32_t takeSec = (remSectors < availSec) ? static_cast<uint32_t>(remSectors) : availSec;
                const size_t sliceOff = static_cast<size_t>(secInBlock) * TB376FC_UFS_SECTOR_BYTES;
                const size_t sliceBytes = static_cast<size_t>(takeSec) * TB376FC_UFS_SECTOR_BYTES;

                uint64_t physLba = 0ULL;
                uint32_t chunkBlocks = 0u;
                rc = tb376fcP0MapDataLogicalToPhysRun(&owner->dataTbl, apfsBlock, 1u, 1u, &physLba, &chunkBlocks);
                if (rc != TB376FC_UFS_OK) break;

                rc = ufsExecRead10OnSlot(owner, slotIdx, physLba, 1u, /*lockGate=*/true);
                if (rc != TB376FC_UFS_OK) break;
                if (buffer->writeBytes(bufOffset, owner->slots[slotIdx].bufVirt + sliceOff, sliceBytes) != sliceBytes) {
                    rc = TB376FC_UFS_ERR_IO;
                    break;
                }
                __atomic_fetch_add(&tb376fc_ufs_data_reads, 1ULL, __ATOMIC_RELAXED);
                curSector += takeSec;
                remSectors -= takeSec;
                bufOffset += sliceBytes;
            }
            if (remSectors > 0ULL &&
                __atomic_load_n(&owner->barrierWaitersAtomic, __ATOMIC_ACQUIRE) != 0u) {
                ufsReleaseReadSlot(owner, slotIdx);
                rc = ufsAcquireReadSlot(owner, /*requireDataWrite=*/true, &slotIdx);
                if (rc != TB376FC_UFS_OK) {
                    completion->action(completion->target, completion->parameter, mapControllerError(rc), bufOffset);
                    release();
                    return kIOReturnSuccess;
                }
            }
        }
        ufsReleaseReadSlot(owner, slotIdx);
    } else {
        /* Strict barrier WRITE path: drains all active slots & waits for any in-flight SYNC first! */
        uint32_t wSlot = 0u;
        rc = ufsAcquireExclusiveBarrier(owner, /*requireDataWrite=*/true, &wSlot);
        if (rc != TB376FC_UFS_OK) {
            release();
            return mapControllerError(rc);
        }
        if (!__atomic_load_n(&online, __ATOMIC_ACQUIRE)) {
            ufsReleaseExclusiveBarrier(owner, /*hasSlot=*/true, wSlot);
            release();
            return kIOReturnNotReady;
        }
        const bool fua = owner->dataFua || !writeCacheEnabled;
        const bool useDedicatedWriteBuf = (owner->ufsWriteVirt != nullptr);
        uint8_t *wVirt = useDedicatedWriteBuf ? owner->ufsWriteVirt : owner->slots[wSlot].bufVirt;
        const uint64_t wPhys = useDedicatedWriteBuf ? owner->ufsWritePhys : owner->slots[wSlot].bufPhys;
        const size_t wCap = useDedicatedWriteBuf ? owner->ufsWriteBytes : owner->slots[wSlot].bufBytes;
        const uint32_t maxChunkBlocks = TB376FC_UFS_DATA_MAX_XFER_BLOCKS;

        while (remSectors > 0ULL) {
            if ((curSector & 7ULL) == 0ULL && remSectors >= 8ULL) {
                const uint64_t apfsBlock = curSector >> 3;
                const uint64_t maxReqBlocks64 = remSectors >> 3;
                const uint32_t reqBlocks = (maxReqBlocks64 > maxChunkBlocks)
                                               ? maxChunkBlocks
                                               : static_cast<uint32_t>(maxReqBlocks64);
                uint64_t physLba = 0ULL;
                uint32_t chunkBlocks = 0u;
                rc = tb376fcP0MapDataLogicalToPhysRun(
                    &owner->dataTbl, apfsBlock, reqBlocks, maxChunkBlocks,
                    &physLba, &chunkBlocks);
                if (rc != TB376FC_UFS_OK) break;

                const size_t chunkBytes = static_cast<size_t>(chunkBlocks) * TB376FC_UFS_BLOCK_BYTES;
                if (!useDedicatedWriteBuf) {
                    owner->slots[wSlot].bufNeedsPreFlush = true;
                }
                if (buffer->readBytes(bufOffset, wVirt, chunkBytes) != chunkBytes) {
                    rc = TB376FC_UFS_ERR_IO;
                    break;
                }
                rc = ufsExecWrite10OnSlot(owner, wSlot, physLba, chunkBlocks, fua, wVirt, wPhys, wCap);
                if (rc != TB376FC_UFS_OK) break;
                IOLockLock(owner->gate);
                owner->writeSeq++;
                owner->dataDirtySinceSync = true;
                IOLockUnlock(owner->gate);
                __atomic_fetch_add(&tb376fc_ufs_data_writes, chunkBlocks, __ATOMIC_RELAXED);
                if (__atomic_fetch_add(&tb376fc_ufs_data_dirty_epoch, 1ULL, __ATOMIC_RELEASE) == 0ULL) {
#ifndef TB376FC_UFS_HOST_TEST
                    tb376fc_ufs_persist_wake();
#endif
                }

                const uint64_t doneSectors = static_cast<uint64_t>(chunkBlocks) * 8ULL;
                curSector += doneSectors;
                remSectors -= doneSectors;
                bufOffset += chunkBytes;
            } else {
                /* Sub-4K 512B unaligned RMW under exclusive write barrier */
                const uint64_t apfsBlock = curSector >> 3;
                const uint32_t secInBlock = static_cast<uint32_t>(curSector & 7ULL);
                const uint32_t availSec = 8u - secInBlock;
                const uint32_t takeSec = (remSectors < availSec) ? static_cast<uint32_t>(remSectors) : availSec;
                const size_t sliceOff = static_cast<size_t>(secInBlock) * TB376FC_UFS_SECTOR_BYTES;
                const size_t sliceBytes = static_cast<size_t>(takeSec) * TB376FC_UFS_SECTOR_BYTES;

                uint64_t physLba = 0ULL;
                uint32_t chunkBlocks = 0u;
                rc = tb376fcP0MapDataLogicalToPhysRun(&owner->dataTbl, apfsBlock, 1u, 1u, &physLba, &chunkBlocks);
                if (rc != TB376FC_UFS_OK) break;

                rc = ufsExecRead10OnSlot(owner, wSlot, physLba, 1u, /*lockGate=*/true, /*isExclusiveCaller=*/true);
                if (rc != TB376FC_UFS_OK) break;
                tb376fc_ufs_fast_copy(owner->rmwBuf, owner->slots[wSlot].bufVirt, TB376FC_UFS_BLOCK_BYTES);

                if (buffer->readBytes(bufOffset, owner->rmwBuf + sliceOff, sliceBytes) != sliceBytes) {
                    rc = TB376FC_UFS_ERR_IO;
                    break;
                }
                if (!useDedicatedWriteBuf) {
                    owner->slots[wSlot].bufNeedsPreFlush = true;
                }
                tb376fc_ufs_fast_copy(wVirt, owner->rmwBuf, TB376FC_UFS_BLOCK_BYTES);
                rc = ufsExecWrite10OnSlot(owner, wSlot, physLba, 1u, fua, wVirt, wPhys, wCap);
                if (rc != TB376FC_UFS_OK) break;
                IOLockLock(owner->gate);
                owner->writeSeq++;
                owner->dataDirtySinceSync = true;
                IOLockUnlock(owner->gate);
                __atomic_fetch_add(&tb376fc_ufs_data_writes, 1ULL, __ATOMIC_RELAXED);
                if (__atomic_fetch_add(&tb376fc_ufs_data_dirty_epoch, 1ULL, __ATOMIC_RELEASE) == 0ULL) {
#ifndef TB376FC_UFS_HOST_TEST
                    tb376fc_ufs_persist_wake();
#endif
                }

                curSector += takeSec;
                remSectors -= takeSec;
                bufOffset += sliceBytes;
            }
        }
        ufsReleaseExclusiveBarrier(owner, /*hasSlot=*/true, wSlot);
    }

    completion->action(completion->target, completion->parameter, mapControllerError(rc), bufOffset);
    release();
    return kIOReturnSuccess;
}

void Tb376fcUfsDataWindowDevice::stop(IOService *provider) {
    if (owner && owner->gate) {
        /* 1. Reject all new data reads/writes immediately BEFORE draining in-flight writers! */
        IOLockLock(owner->gate);
        __atomic_store_n(&online, false, __ATOMIC_RELEASE);
        IOLockUnlock(owner->gate);

        /* 2. Drain ALL in-flight reads, writes, and syncs to completion. */
        int barRc = ufsAcquireExclusiveBarrier(owner, /*requireDataWrite=*/false, nullptr);

        /* 3. Now that no writer can start or be in flight, force-flush if any dirty write remains. */
        bool needSync = false;
        IOLockLock(owner->gate);
        needSync = (barRc == TB376FC_UFS_OK) && owner->ctrl.online && owner->dataWriteEnabled &&
                   (owner->dataDirtySinceSync || owner->writeSeq > owner->syncedWriteSeq);
        if (needSync) {
            owner->exclusiveActive = false;
            ufsWakeAllWaitersLocked(owner);
        }
        IOLockUnlock(owner->gate);

        if (needSync) {
            (void)ufsExecSyncCache10Opt(owner, /*forceHw=*/true);
            barRc = ufsAcquireExclusiveBarrier(owner, /*requireDataWrite=*/false, nullptr);
        }

        IOLockLock(owner->gate);
        owner->dataWriteEnabled = false;
        __atomic_store_n(&tb376fc_ufs_data_online, 0u, __ATOMIC_RELEASE);
        if (barRc == TB376FC_UFS_OK) {
            owner->exclusiveActive = false;
        }
        ufsWakeAllWaitersLocked(owner);
        IOLockUnlock(owner->gate);
#ifndef TB376FC_UFS_HOST_TEST
        tb376fc_ufs_persist_wake();
#endif
    }
    IOBlockStorageDevice::stop(provider);
}

void Tb376fcUfsDataWindowDevice::free() {
    if (owner) {
        ControllerOwner *cur = owner;
        owner = nullptr;
        if (cur->gate) {
            IOLockLock(cur->gate);
            __atomic_store_n(&online, false, __ATOMIC_RELEASE);
            cur->dataWriteEnabled = false;
            __atomic_store_n(&tb376fc_ufs_data_online, 0u, __ATOMIC_RELEASE);
            releaseOwnerRef(cur);
        }
    }
    IOBlockStorageDevice::free();
}

extern "C" int native_ufs_block_authenticates(IOService *provider, const char *uuid, uint8_t *manifestDigest) {
    Tb376fcUfsWindowDevice *win = OSDynamicCast(Tb376fcUfsWindowDevice, provider);
    if (!win) return -1;
    return win->authenticatesVolume(uuid, manifestDigest) ? 1 : 0;
}

extern "C" int tb376fc_ufs_data_seed_info(IOService *provider, uint64_t *outBase, uint64_t *outBytes, uint8_t outHash[32]) {
    Tb376fcUfsDataWindowDevice *dataWin = OSDynamicCast(Tb376fcUfsDataWindowDevice, provider);
    if (!dataWin) return -1;
    return dataWin->seedInfo(outBase, outBytes, outHash) ? 1 : 0;
}

extern "C" int tb376fc_ufs_data_force_sync(void) {
    ControllerOwner *owner = gGlobalUfsOwner;
    if (!owner || !owner->gate) return TB376FC_UFS_ERR_OFFLINE;
    /* Forced hardware SYNCHRONIZE CACHE(10) — never coalesced so pre-reboot APFS+UFS sync is 100% atomic! */
    const int rc = ufsExecSyncCache10Opt(owner, /*forceHw=*/true);

    /* Post-boot / pre-reboot live UFS Auto-Hibern8 & perf observability (pure RO reads, <=220 B, max 6x/boot). */
#ifndef TB376FC_UFS_HOST_TEST
    IOLockLock(owner->gate);
    bool emitAhitLive = false;
    uint32_t liveAhit = owner->h8Diag.post_ahit;
    uint32_t liveEnter = owner->h8Diag.h8_enter_cnt;
    uint32_t liveExit = owner->h8Diag.h8_exit_cnt;
    uint32_t savedPre = owner->h8Diag.pre_ahit;
    uint32_t savedStep = owner->h8Diag.fail_step;
    uint32_t savedP57c = owner->h8Diag.phy_rx_linecfg;
    uint32_t savedFc = owner->h8Diag.ah8_cfg_post;
    int savedH8Rc = owner->h8Rc;
    uint32_t snapPeakQd = owner->perfPeakHwQd;
    uint32_t snapSlots = owner->slotCount;
    uint64_t snapRd = owner->perfReadCmds;
    uint32_t snapAvgRd = tb376fc_ufs_avg_us(owner->perfReadTotalUs, owner->perfReadCmds);
    uint64_t snapWr = owner->perfWriteCmds;
    uint64_t snapSy = owner->perfSyncHwCmds;
    uint64_t snapCoal = owner->perfSyncCoalesced;
    uint32_t snapAvgSy = tb376fc_ufs_avg_us(owner->perfSyncTotalUs, owner->perfSyncHwCmds);
    uint64_t snapConc = owner->perfReadsDuringSync;
    uint64_t snapRet = owner->perfBusyRetries;
    uint64_t nowNs = 0ULL;
    absolutetime_to_nanoseconds(mach_absolute_time(), &nowNs);
    if (owner->ahitLiveLogs == 0u ||
        (owner->ahitLiveLogs < 6u && nowNs >= owner->ahitLastLogNs + 30000000000ULL)) {
        (void)xnuRead32(owner, SM8735_UFS_HC_BASE + TB376FC_UFS_REG_AHIT, &liveAhit);
        (void)xnuRead32(owner, SM8735_UFS_HC_BASE + TB376FC_UFS_REG_HW_H8_ENTER_CNT, &liveEnter);
        (void)xnuRead32(owner, SM8735_UFS_HC_BASE + TB376FC_UFS_REG_HW_H8_EXIT_CNT, &liveExit);
        owner->ahitLiveLogs += 1u;
        owner->ahitLastLogNs = nowNs;
        emitAhitLive = true;
    }
    IOLockUnlock(owner->gate);
    if (emitAhitLive) {
        IOLog("[tb376fc-ufs-ahit] live ok=%u pre=0x%x post=0x%x rc=%d st=%u p57c=0x%x fc=0x%x h8=%u/%u\n",
              static_cast<unsigned>(tb376fc_ufs_ahit_configured),
              static_cast<unsigned>(savedPre), static_cast<unsigned>(liveAhit),
              savedH8Rc, static_cast<unsigned>(savedStep),
              static_cast<unsigned>(savedP57c), static_cast<unsigned>(savedFc),
              static_cast<unsigned>(liveEnter), static_cast<unsigned>(liveExit));
        IOLog("[tb376fc-ufs-perf] qd=%u/%u rd=%llu avg_r=%uus wr=%llu sy=%llu coal=%llu avg_s=%uus conc=%llu ret=%llu\n",
              static_cast<unsigned>(snapPeakQd), static_cast<unsigned>(snapSlots),
              static_cast<unsigned long long>(snapRd), static_cast<unsigned>(snapAvgRd),
              static_cast<unsigned long long>(snapWr),
              static_cast<unsigned long long>(snapSy), static_cast<unsigned long long>(snapCoal),
              static_cast<unsigned>(snapAvgSy), static_cast<unsigned long long>(snapConc),
              static_cast<unsigned long long>(snapRet));
    }
#endif
    return rc;
}

extern "C" uint64_t tb376fc_ufs_consume_dirty_epoch(void) {
    return __atomic_exchange_n(&tb376fc_ufs_data_dirty_epoch, 0ULL, __ATOMIC_ACQ_REL);
}

#ifndef TB376FC_UFS_HOST_TEST
extern "C" bool tb376fc_ufs_data_boot_arg_enabled(void) {
    uint32_t enable = 0u;
    return PE_parse_boot_argn("tb376fc-ufs-data", &enable, sizeof(enable)) && (enable == 1u);
}
#endif

extern "C" int tb376fc_ufs_fw_ready(void) {
    return (__atomic_load_n(&tb376fc_ufs_fw_online, __ATOMIC_ACQUIRE) != 0u) ? 1 : 0;
}

extern "C" int tb376fc_ufs_fw_read(const char *relpath, void *dst, size_t dst_cap, size_t *out_size) {
    if (out_size) *out_size = 0u;
    if (!relpath || (!dst && dst_cap > 0u)) {
        return TB376FC_UFS_FW_ERR_INVAL;
    }
    ControllerOwner *owner = gGlobalUfsOwner;
    if (!owner || !owner->gate || __atomic_load_n(&tb376fc_ufs_fw_online, __ATOMIC_ACQUIRE) == 0u ||
        !owner->fwState.ready || !owner->fwEntries) {
        return TB376FC_UFS_FW_ERR_NODEV;
    }

    const Tb376fcShngfw01Entry *ent = tb376fcP0LookupFwEntry(owner->fwEntries, owner->fwState.entryCount, relpath);
    if (!ent) {
        return TB376FC_UFS_FW_ERR_NOENT;
    }
    if (ent->dataSize > SIZE_MAX) {
        return TB376FC_UFS_FW_ERR_IO;
    }
    const size_t fileSize = static_cast<size_t>(ent->dataSize);
    if (out_size) *out_size = fileSize;
    if (!dst && dst_cap == 0u) {
        return TB376FC_UFS_FW_OK;
    }
    if (dst_cap < fileSize) {
        return TB376FC_UFS_FW_ERR_NOSPC;
    }
    if (fileSize == 0u) {
        uint8_t zeroHash[32];
        if (!owner->ctrl.ops.crypto->sha256(reinterpret_cast<const uint8_t *>(""), 0u, zeroHash) ||
            !tb376fcConstTimeEq(zeroHash, ent->sha256, 32u)) {
            return TB376FC_UFS_FW_ERR_IO;
        }
        __atomic_fetch_add(&tb376fc_ufs_fw_reads, 1ULL, __ATOMIC_RELAXED);
        return TB376FC_UFS_FW_OK;
    }

    uint32_t slotIdx = 0u;
    int rc = ufsAcquireReadSlot(owner, /*requireDataWrite=*/false, &slotIdx);
    if (rc != TB376FC_UFS_OK) {
        return TB376FC_UFS_FW_ERR_NODEV;
    }
    if (!owner->fwState.ready) {
        ufsReleaseReadSlot(owner, slotIdx);
        return TB376FC_UFS_FW_ERR_NODEV;
    }

    uint8_t *outBytes = static_cast<uint8_t *>(dst);
    const uint64_t startBlock = ent->dataOffset / TB376FC_UFS_BLOCK_BYTES;
    const uint64_t fullBlocks = ent->dataSize / TB376FC_UFS_BLOCK_BYTES;
    const size_t tailBytes = static_cast<size_t>(ent->dataSize % TB376FC_UFS_BLOCK_BYTES);

    if (fullBlocks > 0ULL) {
        rc = ufsReadLogicalFromExtentsOnSlot(
            owner, slotIdx, /*lockGate=*/true,
            owner->fwState.extents.extents, owner->fwState.extents.extentCount,
            owner->fwState.extents.totalBlocks, startBlock, static_cast<uint32_t>(fullBlocks), outBytes);
    }
    if (rc == TB376FC_UFS_OK && tailBytes > 0u) {
        uint8_t tailBlock[TB376FC_UFS_BLOCK_BYTES];
        rc = ufsReadLogicalFromExtentsOnSlot(
            owner, slotIdx, /*lockGate=*/true,
            owner->fwState.extents.extents, owner->fwState.extents.extentCount,
            owner->fwState.extents.totalBlocks, startBlock + fullBlocks, 1u, tailBlock);
        if (rc == TB376FC_UFS_OK) {
            tb376fc_ufs_fast_copy(outBytes + static_cast<size_t>(fullBlocks) * TB376FC_UFS_BLOCK_BYTES,
                                  tailBlock, tailBytes);
        }
    }
    ufsReleaseReadSlot(owner, slotIdx);

    if (rc != TB376FC_UFS_OK) {
        tb376fc_ufs_fast_zero(outBytes, fileSize);
        return TB376FC_UFS_FW_ERR_IO;
    }

    uint8_t digest[32];
    if (!owner->ctrl.ops.crypto->sha256(outBytes, fileSize, digest) ||
        !tb376fcConstTimeEq(digest, ent->sha256, 32u)) {
        tb376fc_ufs_fast_zero(outBytes, fileSize);
        return TB376FC_UFS_FW_ERR_IO;
    }

    __atomic_fetch_add(&tb376fc_ufs_fw_reads, 1ULL, __ATOMIC_RELAXED);
    return TB376FC_UFS_FW_OK;
}

#ifdef TB376FC_UFS_HOST_TEST
extern "C" int tb376fc_ufs_create_host(
    IOService *parent,
    const Tb376fcUfsRoPlatformOps *ops,
    void (*cacheCleanFn)(void *ctx, void *va, uint64_t pa, size_t bytes),
    const Tb376fcUfsRoConfig *cfg,
    bool enableUfsData,
    const uint8_t *shngdat1Blob,
    size_t shngdat1Bytes,
    const uint8_t *shngfw01Blob,
    size_t shngfw01Bytes,
    Tb376fcUfsWindowDevice **outWindows,
    uint32_t *outCount,
    Tb376fcUfsDataWindowDevice **outDataWindow,
    int *outDataRc,
    int *outFwRc) {
    if (!parent || !ops || !ops->allocZero || !ops->freeMem || !cfg || !outWindows || !outCount || !outDataWindow) {
        return TB376FC_UFS_ERR_ARG;
    }
    *outCount = 0;
    *outDataWindow = nullptr;
    if (outDataRc) *outDataRc = -1;
    if (outFwRc) *outFwRc = -1;
    __atomic_store_n(&tb376fc_ufs_data_online, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_ufs_fw_online, 0u, __ATOMIC_RELEASE);

    ControllerOwner *owner = static_cast<ControllerOwner *>(ops->allocZero(ops->ctx, sizeof(ControllerOwner)));
    if (!owner) return TB376FC_UFS_ERR_NOMEM;
    owner->gate = IOLockAlloc();
    owner->cacheClean = cacheCleanFn;
    owner->configuredQd = TB376FC_UFS_MAX_HW_SLOTS;
    owner->syncOptLevel = TB376FC_UFS_SYNC_OPT_COALESCE_EXCL;
    if (!owner->gate) {
        ops->freeMem(ops->ctx, owner, sizeof(ControllerOwner));
        return TB376FC_UFS_ERR_NOMEM;
    }

    Tb376fcUfsRoConfig resolved = *cfg;
    if (!resolved.trustedKey) resolved.trustedKey = kBuiltinTrustedKey;
    if (!resolved.osManifestHeader) resolved.osManifestHeader = kBuiltinOsManifestHeader;
    if (!resolved.systemOsManifestHeader) resolved.systemOsManifestHeader = kBuiltinSystemOsManifestHeader;

    int rc = tb376fcControllerInit(&owner->ctrl, ops, &resolved);
    if (rc == TB376FC_UFS_OK) {
        rc = ufsAllocOwnerDma(owner);
    }
    if (rc != TB376FC_UFS_OK) {
        ufsFreeOwnerResources(owner);
        tb376fcControllerDestroy(&owner->ctrl);
        IOLockFree(owner->gate);
        ops->freeMem(ops->ctx, owner, sizeof(ControllerOwner));
        return rc;
    }

    gGlobalUfsOwner = owner;
    /* Hold a setup reference across window publish so partial teardown cannot free owner mid-cleanup. */
    owner->refCount = 1u;

    if (owner->ctrl.windowCount == 0u) {
        dropOwnerSetupRef(owner);
        return TB376FC_UFS_ERR_NOMEM;
    }

    for (uint32_t i = 0; i < owner->ctrl.windowCount; ++i) {
        Tb376fcUfsWindowDevice *dev = new Tb376fcUfsWindowDevice();
        if (!dev || !dev->initWithOwner(owner, i) || !dev->attach(parent) || !dev->start(parent)) {
            if (dev) dev->release();
            for (uint32_t j = 0; j < *outCount; ++j) {
                outWindows[j]->stop(parent);
                outWindows[j]->detach(parent);
                outWindows[j]->release();
                outWindows[j] = nullptr;
            }
            *outCount = 0;
            dropOwnerSetupRef(owner);
            return TB376FC_UFS_ERR_NOMEM;
        }
        dev->registerService();
        outWindows[(*outCount)++] = dev;
    }

    if (shngfw01Blob && shngfw01Bytes > 0u) {
        const int fwRc = ufsInitFirmwareContainer(owner, shngfw01Blob, shngfw01Bytes, resolved.trustedKey);
        if (outFwRc) *outFwRc = fwRc;
        tb376fc_ufs_fw_status = fwRc;
        if (fwRc == TB376FC_UFS_OK) {
            __atomic_store_n(&tb376fc_ufs_fw_online, 1u, __ATOMIC_RELEASE);
        }
    }

    if (!enableUfsData) {
        if (outDataRc) *outDataRc = TB376FC_UFS_ERR_OFFLINE;
        __atomic_store_n(&tb376fc_ufs_data_decision, -1, __ATOMIC_RELEASE);
    } else {
        const int datRc = ufsValidateDataContainer(owner, shngdat1Blob, shngdat1Bytes, resolved.trustedKey);
        if (outDataRc) *outDataRc = datRc;
        tb376fc_ufs_data_status = datRc;
        if (datRc == TB376FC_UFS_OK) {
            Tb376fcUfsDataWindowDevice *ddev = new Tb376fcUfsDataWindowDevice();
            if (ddev && ddev->initWithOwner(owner) && ddev->attach(parent) && ddev->start(parent)) {
                owner->dataWriteEnabled = true;
                __atomic_store_n(&tb376fc_ufs_data_online, 1u, __ATOMIC_RELEASE);
                __atomic_store_n(&tb376fc_ufs_data_decision, 1, __ATOMIC_RELEASE);
                ddev->registerService();
                *outDataWindow = ddev;
            } else {
                if (ddev) ddev->release();
                if (outDataRc) *outDataRc = TB376FC_UFS_ERR_NOMEM;
                __atomic_store_n(&tb376fc_ufs_data_decision, -1, __ATOMIC_RELEASE);
            }
        } else {
            __atomic_store_n(&tb376fc_ufs_data_decision, -1, __ATOMIC_RELEASE);
        }
    }
    dropOwnerSetupRef(owner);
    return TB376FC_UFS_OK;
}

extern "C" int tb376fc_ufs_submit_raw_command_host(
    uint32_t dataDir,
    uint32_t dataBytes,
    const uint8_t upiu32[32],
    const void *writePayloadOrNull) {
    ControllerOwner *owner = gGlobalUfsOwner;
    if (!owner || !owner->gate || !upiu32) return TB376FC_UFS_ERR_ARG;
    const int barRc = ufsAcquireExclusiveBarrier(owner, /*requireDataWrite=*/false, nullptr);
    if (barRc != TB376FC_UFS_OK) return barRc;
    IOLockLock(owner->gate);
    uint8_t *ucd = owner->slots[0].ucdVirt;
    sm8735UfsZero(ucd, 1024u);
    sm8735UfsCopy(ucd, upiu32, 32u);
    if (writePayloadOrNull && dataBytes > 0u && dataBytes <= owner->slots[0].bufBytes) {
        sm8735UfsCopy(owner->slots[0].bufVirt, writePayloadOrNull, dataBytes);
        owner->slots[0].bufNeedsPreFlush = true;
    }
    const int rc = ufsSubmitSlot0Locked(owner, dataDir, dataBytes);
    IOLockUnlock(owner->gate);
    ufsReleaseExclusiveBarrier(owner, /*hasSlot=*/false, 0u);
    return rc;
}
#else
#ifndef TB376FC_UFS_DEFAULT_WINDOW_MASK
#define TB376FC_UFS_DEFAULT_WINDOW_MASK TB376FC_UFS_WINDOW_ALL
#endif

static void ufsFailClosedToRamBlock(const char *reason, int rc) {
    tb376fc_ufs_data_status = rc;
    __atomic_store_n(&tb376fc_ufs_data_online, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_ufs_data_decision, -1, __ATOMIC_RELEASE);
    IOLog("[tb376fc-ufs-data] FAIL-CLOSED (%s rc=%d): 0 UFS writes; activating NativeRamBlock DBRDISK1 fallback\n",
          reason ? reason : "disabled", rc);
    tb376fc_native_ram_block_activate_fallback();
}

extern "C" int tb376fc_ufs_ro_block_start(IOService *parent) {
    if (!parent) parent = IOService::getResourceService();
    if (!parent) {
        tb376fc_ufs_ro_status = TB376FC_UFS_ERR_ARG;
        ufsFailClosedToRamBlock("no-parent", TB376FC_UFS_ERR_ARG);
        return TB376FC_UFS_ERR_ARG;
    }

    uint32_t windowMask = (TB376FC_UFS_DEFAULT_WINDOW_MASK) & TB376FC_UFS_WINDOW_ALL;
    uint32_t bootArgMask = 0;
    if (PE_parse_boot_argn("tb376fc-ufs-windows", &bootArgMask, sizeof(bootArgMask))) {
        windowMask = bootArgMask & TB376FC_UFS_WINDOW_ALL;
    }
    if (windowMask == 0u) {
        tb376fc_ufs_ro_status = TB376FC_UFS_ERR_ARG;
        ufsFailClosedToRamBlock("no-windows", TB376FC_UFS_ERR_ARG);
        return TB376FC_UFS_ERR_ARG;
    }

    uint8_t *chosenExt = nullptr;
    size_t chosenExtLen = 0;
    const uint8_t *extBlob = nullptr;
    size_t extLen = 0;
    if (loadBlobFromChosen("ShngExt", "UfsExtents", &chosenExt, &chosenExtLen)) {
        extBlob = chosenExt;
        extLen = chosenExtLen;
    } else if (tb376fc_shngext1_blob && &tb376fc_shngext1_bytes && tb376fc_shngext1_bytes > 0 &&
               tb376fc_shngext1_bytes <= SIZE_MAX) {
        extBlob = tb376fc_shngext1_blob;
        extLen = static_cast<size_t>(tb376fc_shngext1_bytes);
    } else {
        tb376fc_ufs_ro_status = TB376FC_UFS_ERR_SHNGEXT_FORMAT;
        ufsFailClosedToRamBlock("no-shngext1", TB376FC_UFS_ERR_SHNGEXT_FORMAT);
        return TB376FC_UFS_ERR_SHNGEXT_FORMAT;
    }

    ControllerOwner *owner = new ControllerOwner;
    if (!owner) {
        if (chosenExt) IOFree(chosenExt, chosenExtLen);
        tb376fc_ufs_ro_status = TB376FC_UFS_ERR_NOMEM;
        ufsFailClosedToRamBlock("nomem-owner", TB376FC_UFS_ERR_NOMEM);
        return TB376FC_UFS_ERR_NOMEM;
    }
    tb376fc_ufs_fast_zero(owner, sizeof(*owner));
    owner->gate = IOLockAlloc();
    owner->ownsMmio = true;
    owner->cacheClean = xnuCacheCleanOnly;
    uint32_t fuaArg = 0u;
    owner->dataFua = PE_parse_boot_argn("tb376fc-ufs-data-fua", &fuaArg, sizeof(fuaArg)) && (fuaArg == 1u);
    uint32_t qdArg = TB376FC_UFS_MAX_HW_SLOTS;
    if (PE_parse_boot_argn("tb376fc-ufs-qd", &qdArg, sizeof(qdArg))) {
        owner->configuredQd = tb376fc_ufs_clamp_qd(qdArg);
    } else {
        owner->configuredQd = TB376FC_UFS_MAX_HW_SLOTS;
    }
    uint32_t syncOptArg = TB376FC_UFS_SYNC_OPT_COALESCE_EXCL;
    if (PE_parse_boot_argn("tb376fc-ufs-sync-opt", &syncOptArg, sizeof(syncOptArg))) {
        owner->syncOptLevel = tb376fc_ufs_clamp_sync_opt(syncOptArg);
    } else {
        owner->syncOptLevel = TB376FC_UFS_SYNC_OPT_COALESCE_EXCL;
    }

    if (!owner->gate ||
        !mapMmioWindow(SM8735_GCC_BASE, SM8735_GCC_WINDOW, &owner->gcc) ||
        !mapMmioWindow(SM8735_APPS_SMMU_BASE, SM8735_APPS_SMMU_WINDOW, &owner->smmu) ||
        !mapMmioWindow(SM8735_UFS_HC_BASE, SM8735_UFS_HC_WINDOW, &owner->hc)) {
        unmapMmioWindow(&owner->hc);
        unmapMmioWindow(&owner->smmu);
        unmapMmioWindow(&owner->gcc);
        if (owner->gate) IOLockFree(owner->gate);
        delete owner;
        if (chosenExt) IOFree(chosenExt, chosenExtLen);
        tb376fc_ufs_ro_status = TB376FC_UFS_ERR_MMIO;
        ufsFailClosedToRamBlock("mmio-map", TB376FC_UFS_ERR_MMIO);
        return TB376FC_UFS_ERR_MMIO;
    }

    Tb376fcUfsRoPlatformOps ops;
    tb376fc_ufs_fast_zero(&ops, sizeof(ops));
    ops.ctx = owner;
    ops.mmio.ctx = owner;
    ops.mmio.read32 = xnuRead32;
    ops.mmio.write32 = xnuWrite32;
    ops.mmio.dsb = xnuDsb;
    ops.mmio.udelay = xnuUdelay;
    ops.mmio.cacheCleanInvalidate = xnuCacheCleanInvalidate;
    ops.crypto = &vr_xnu_crypto;
    ops.allocDma = xnuAllocDma;
    ops.freeDma = xnuFreeDma;
    ops.allocSealedRo = xnuAllocSealedRo;
    ops.sealRo = xnuSealRo;
    ops.freeSealedRo = xnuFreeSealedRo;
    ops.allocZero = xnuAllocZero;
    ops.freeMem = xnuFreeMem;
    ops.panicFn = xnuPanic;

    Tb376fcUfsRoConfig cfg;
    tb376fc_ufs_fast_zero(&cfg, sizeof(cfg));
    cfg.trustedKey = kBuiltinTrustedKey;
    cfg.osManifestHeader = kBuiltinOsManifestHeader;
    cfg.systemOsManifestHeader = kBuiltinSystemOsManifestHeader;
    cfg.shngext1Blob = extBlob;
    cfg.shngext1Bytes = extLen;
    cfg.windowMask = windowMask;
    cfg.minimumGeneration = 1;

    int rc = tb376fcControllerInit(&owner->ctrl, &ops, &cfg);
    if (chosenExt) IOFree(chosenExt, chosenExtLen);
    if (rc == TB376FC_UFS_OK) {
        rc = ufsAllocOwnerDma(owner);
    }
    if (rc != TB376FC_UFS_OK) {
        IOLog("[tb376fc-ufs-ro] init failed: rc=%d step=%u u0=%d slot=%d bank=%d sgfsr=0x%x cbfsr=0x%x\n",
              rc, owner->ctrl.initFailStep, owner->ctrl.u0.status,
              owner->ctrl.u0.smmu.targetSmrSlot, owner->ctrl.u0.smmu.targetBank,
              owner->ctrl.lastQuiesceSgfsr, owner->ctrl.lastQuiesceCbFsr);
        ufsFreeOwnerResources(owner);
        tb376fcControllerDestroy(&owner->ctrl);
        unmapMmioWindow(&owner->hc);
        unmapMmioWindow(&owner->smmu);
        unmapMmioWindow(&owner->gcc);
        IOLockFree(owner->gate);
        delete owner;
        tb376fc_ufs_ro_status = rc;
        ufsFailClosedToRamBlock("ctrl-init", rc);
        return rc;
    }

    gGlobalUfsOwner = owner;
    /* Hold a setup reference across window publish and optional container bringup. */
    owner->refCount = 1u;

    if (owner->ctrl.windowCount == 0u) {
        dropOwnerSetupRef(owner);
        tb376fc_ufs_ro_status = TB376FC_UFS_ERR_NOMEM;
        ufsFailClosedToRamBlock("ro-publish", TB376FC_UFS_ERR_NOMEM);
        return TB376FC_UFS_ERR_NOMEM;
    }

    Tb376fcUfsWindowDevice *published[TB376FC_UFS_MAX_WINDOWS];
    tb376fc_ufs_fast_zero(published, sizeof(published));
    uint32_t pubCount = 0;
    for (uint32_t i = 0; i < owner->ctrl.windowCount; ++i) {
        Tb376fcUfsWindowDevice *dev = new Tb376fcUfsWindowDevice();
        if (!dev || !dev->initWithOwner(owner, i) || !dev->attach(parent) || !dev->start(parent)) {
            if (dev) dev->release();
            for (uint32_t j = 0; j < pubCount; ++j) {
                published[j]->stop(parent);
                published[j]->detach(parent);
                published[j]->release();
            }
            dropOwnerSetupRef(owner);
            tb376fc_ufs_ro_status = TB376FC_UFS_ERR_NOMEM;
            ufsFailClosedToRamBlock("ro-publish", TB376FC_UFS_ERR_NOMEM);
            return TB376FC_UFS_ERR_NOMEM;
        }
        dev->registerService();
        published[pubCount++] = dev;
    }

    tb376fc_ufs_ro_windows_published = pubCount;
    tb376fc_ufs_ro_status = TB376FC_UFS_OK;
    IOLog("[tb376fc-ufs-ro] published %u verified RO win(s) (ext=%u slot=%d bank=%d icbfsr=0x%x xfer=%uK qd=%u st=%u so=%u)\n",
          pubCount, owner->ctrl.extents.extentCount,
          owner->ctrl.u0.smmu.targetSmrSlot, owner->ctrl.u0.smmu.targetBank,
          owner->ctrl.initialCbFsr,
          static_cast<unsigned>(owner->ufsXferBytes >> 10),
          static_cast<unsigned>(owner->slotCount),
          static_cast<unsigned>(owner->utrdStride),
          static_cast<unsigned>(owner->syncOptLevel));

    /* Opt-in ufs-qcom + QMP UFS PHY v4 (niobe) Auto-Hibern8.
     * Strict exclusive barrier drains ALL in-flight multi-slot reads before PHY/DME/AHIT programming! */
    {
        const char *ba = PE_boot_args();
        const uint32_t a1Tier = tb376fc_a1_parse_tier_from_bootargs(ba);
        const uint32_t ahitEn = tb376fc_a1_parse_ufs_ahit_from_bootargs(ba, a1Tier);
        Tb376fcUfsH8Ops h8Ops;
        h8Ops.ctx = owner;
        h8Ops.read32 = xnuRead32;
        h8Ops.write32 = xnuWrite32;
        h8Ops.dsb = xnuDsb;
        h8Ops.udelay = xnuUdelay;
        Tb376fcUfsH8Diag h8Diag;
        sm8735UfsZero(&h8Diag, sizeof(h8Diag));
        int h8Rc = 0;
        const uint32_t targetAhit = tb376fc_ufs_ahit_target_value(1u, TB376FC_UFS_AHIT_DEFAULT_MS);
        const int barRc = ufsAcquireExclusiveBarrier(owner, /*requireDataWrite=*/false, nullptr);
        if (barRc == TB376FC_UFS_OK) {
            IOLockLock(owner->gate);
            if (ahitEn != 0u) {
                if (mapMmioWindow(TB376FC_UFS_PHY_BASE_PA, TB376FC_UFS_PHY_WINDOW, &owner->phy)) {
                    owner->ahitSetupActive = true;
                    h8Rc = tb376fc_ufs_h8_setup_and_enable(&h8Ops, 1u, targetAhit, &h8Diag);
                    owner->ahitSetupActive = false;
                    unmapMmioWindow(&owner->phy);
                } else {
                    h8Rc = -100;
                }
            } else {
                h8Rc = tb376fc_ufs_h8_setup_and_enable(&h8Ops, 0u, 0u, &h8Diag);
            }
            tb376fc_ufs_h8_copy_diag(&owner->h8Diag, &h8Diag);
            owner->h8Rc = h8Rc;
            IOLockUnlock(owner->gate);
            ufsReleaseExclusiveBarrier(owner, /*hasSlot=*/false, 0u);
        } else {
            h8Rc = barRc;
        }
        tb376fc_ufs_ahit_val = h8Diag.post_ahit;
        tb376fc_ufs_ahit_configured = (ahitEn != 0u && h8Rc == 0 && h8Diag.enabled != 0u &&
                                       h8Diag.post_ahit == TB376FC_UFS_AHIT_10MS_VAL) ? 1u : 0u;
        IOLog("[tb376fc-ufs-ahit] a1=%u en=%u cap_ah8=%u pre=0x%x post=0x%x ok=%u rc=%d st=%u v=0x%x p57c=0x%x fc=0x%x h8=%u/%u\n",
              static_cast<unsigned>(a1Tier), static_cast<unsigned>(ahitEn),
              (h8Diag.cap & TB376FC_UFS_CAP_AUTOH8_BIT) ? 1u : 0u,
              static_cast<unsigned>(h8Diag.pre_ahit), static_cast<unsigned>(h8Diag.post_ahit),
              static_cast<unsigned>(tb376fc_ufs_ahit_configured),
              h8Rc, static_cast<unsigned>(h8Diag.fail_step),
              static_cast<unsigned>(h8Diag.hw_ver),
              static_cast<unsigned>(h8Diag.phy_rx_linecfg),
              static_cast<unsigned>(h8Diag.ah8_cfg_post),
              static_cast<unsigned>(h8Diag.h8_enter_cnt),
              static_cast<unsigned>(h8Diag.h8_exit_cnt));
    }

    /* Optional P0 SHNGFW01 Read-Only Firmware Container */
    uint8_t *chosenFw = nullptr;
    size_t chosenFwLen = 0;
    const uint8_t *fwBlob = nullptr;
    size_t fwLen = 0;
    if (loadBlobFromChosen("ShngFw", "UfsFwExtents", &chosenFw, &chosenFwLen)) {
        fwBlob = chosenFw;
        fwLen = chosenFwLen;
    } else if (tb376fc_shngfw01_bytes > 0ULL && tb376fc_shngfw01_bytes <= SIZE_MAX) {
        fwBlob = tb376fc_shngfw01_blob;
        fwLen = static_cast<size_t>(tb376fc_shngfw01_bytes);
    }
    if (fwBlob && fwLen > 0u) {
        int fwRc = ufsAcquireExclusiveBarrier(owner, /*requireDataWrite=*/false, nullptr);
        if (fwRc == TB376FC_UFS_OK) {
            fwRc = ufsInitFirmwareContainer(owner, fwBlob, fwLen, kBuiltinTrustedKey);
            ufsReleaseExclusiveBarrier(owner, /*hasSlot=*/false, 0u);
        }
        tb376fc_ufs_fw_status = fwRc;
        if (fwRc == TB376FC_UFS_OK) {
            __atomic_store_n(&tb376fc_ufs_fw_online, 1u, __ATOMIC_RELEASE);
            IOLog("[tb376fc-ufs-fw] ONLINE: SHNGFW01 verified (%u files, %llu MiB, extents=%u)\n",
                  owner->fwState.entryCount,
                  static_cast<unsigned long long>(owner->fwState.containerBytes >> 20),
                  owner->fwState.extents.extentCount);
        } else {
            IOLog("[tb376fc-ufs-fw] OFFLINE: SHNGFW01 verify failed (rc=%d)\n", fwRc);
        }
    }
    if (chosenFw) IOFree(chosenFw, chosenFwLen);

    /* Optional P0 SHNGDAT1 32 GiB Persistent APFS Data RW Window (Fail-Closed!) */
    if (!tb376fc_ufs_data_boot_arg_enabled()) {
        ufsFailClosedToRamBlock("boot-arg-off", TB376FC_UFS_ERR_OFFLINE);
        dropOwnerSetupRef(owner);
        return TB376FC_UFS_OK;
    }

    uint8_t *chosenDat = nullptr;
    size_t chosenDatLen = 0;
    const uint8_t *datBlob = nullptr;
    size_t datLen = 0;
    if (loadBlobFromChosen("ShngDat", "UfsDataExtents", &chosenDat, &chosenDatLen)) {
        datBlob = chosenDat;
        datLen = chosenDatLen;
    } else if (tb376fc_shngdat1_bytes > 0ULL && tb376fc_shngdat1_bytes <= SIZE_MAX) {
        datBlob = tb376fc_shngdat1_blob;
        datLen = static_cast<size_t>(tb376fc_shngdat1_bytes);
    }
    if (!datBlob || datLen == 0u) {
        if (chosenDat) IOFree(chosenDat, chosenDatLen);
        ufsFailClosedToRamBlock("missing-shngdat1", TB376FC_UFS_ERR_SHNGDAT_FORMAT);
        dropOwnerSetupRef(owner);
        return TB376FC_UFS_OK;
    }

    int datRc = ufsAcquireExclusiveBarrier(owner, /*requireDataWrite=*/false, nullptr);
    if (datRc == TB376FC_UFS_OK) {
        datRc = ufsValidateDataContainer(owner, datBlob, datLen, kBuiltinTrustedKey);
        ufsReleaseExclusiveBarrier(owner, /*hasSlot=*/false, 0u);
    }
    if (chosenDat) IOFree(chosenDat, chosenDatLen);

    if (datRc != TB376FC_UFS_OK) {
        ufsFailClosedToRamBlock("shngdat1-canary-or-nxsb", datRc);
        dropOwnerSetupRef(owner);
        return TB376FC_UFS_OK;
    }

    Tb376fcUfsDataWindowDevice *dataDev = new Tb376fcUfsDataWindowDevice();
    if (!dataDev || !dataDev->initWithOwner(owner) || !dataDev->attach(parent) || !dataDev->start(parent)) {
        if (dataDev) dataDev->release();
        ufsFailClosedToRamBlock("iokit-attach", TB376FC_UFS_ERR_NOMEM);
        dropOwnerSetupRef(owner);
        return TB376FC_UFS_OK;
    }

    IOLockLock(owner->gate);
    owner->dataWriteEnabled = true;
    IOLockUnlock(owner->gate);
    tb376fc_ufs_data_status = TB376FC_UFS_OK;
    __atomic_store_n(&tb376fc_ufs_data_online, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_ufs_data_decision, 1, __ATOMIC_RELEASE);
    tb376fc_native_ram_block_discard_deferred();
    dataDev->registerService();

    IOLog("[tb376fc-ufs-data] ONLINE: %llu MiB persistent APFS Data (extents=%u canary_lba0=%llu write_cache=%u)\n",
          static_cast<unsigned long long>((owner->dataTbl.dataBlocks * TB376FC_UFS_BLOCK_BYTES) >> 20),
          owner->dataTbl.extentCount,
          static_cast<unsigned long long>(owner->dataTbl.canaryPhysLba0),
          owner->dataFua ? 0u : 1u);

    tb376fc_ufs_persist_worker_start();
    dropOwnerSetupRef(owner);
    return TB376FC_UFS_OK;
}
#endif
