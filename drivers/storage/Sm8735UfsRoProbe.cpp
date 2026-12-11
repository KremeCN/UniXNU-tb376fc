// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <kern/task.h>
#include <pexpert/pexpert.h>

#include "Sm8735UfsRoProbe.h"

namespace {

struct MappedWindow {
    uint64_t physBase;
    uint64_t bytes;
    IODeviceMemory *mem;
    IOMemoryMap *map;
    uintptr_t virt;
};

struct ProbeContext {
    MappedWindow gcc;
    MappedWindow smmu;
    MappedWindow hc;
    bool allowWrites;
    uint32_t targetSlot;
    uint32_t targetBank;
    uint64_t gr1Base;
    uint64_t cbBase;
};

bool mapMmioWindow(uint64_t physBase, uint64_t bytes, MappedWindow *out) {
    out->physBase = physBase;
    out->bytes = bytes;
    out->mem = IODeviceMemory::withRange(
        static_cast<IOPhysicalAddress>(physBase),
        static_cast<IOPhysicalLength>(bytes));
    if (!out->mem) {
        return false;
    }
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

bool resolveReadAddr(const ProbeContext *ctx, uint64_t physAddr, uintptr_t *outVa) {
    const MappedWindow *wins[3] = { &ctx->gcc, &ctx->smmu, &ctx->hc };
    for (unsigned i = 0; i < 3u; ++i) {
        const MappedWindow *w = wins[i];
        if (!w->virt || physAddr < w->physBase) {
            continue;
        }
        const uint64_t off = physAddr - w->physBase;
        if (off <= w->bytes - 4ULL && (off & 3ULL) == 0ULL) {
            *outVa = w->virt + static_cast<uintptr_t>(off);
            return true;
        }
    }
    return false;
}

bool isPermittedWriteAddr(const ProbeContext *ctx, uint64_t physAddr) {
    if (!ctx->allowWrites) {
        return false;
    }
    if (physAddr >= SM8735_UFS_HC_BASE &&
        physAddr <= SM8735_UFS_HC_BASE + SM8735_UFS_HC_WINDOW - 4ULL) {
        const uint64_t off = physAddr - SM8735_UFS_HC_BASE;
        return off == SM8735_UFS_REG_UTRLBA ||
               off == SM8735_UFS_REG_UTRLBAU ||
               off == SM8735_UFS_REG_UTRLDBR ||
               off == SM8735_UFS_REG_UTRLRSR ||
               off == SM8735_UFS_REG_IS ||
               off == SM8735_UFS_REG_UICCMD ||
               off == SM8735_UFS_REG_UICCMDARG1 ||
               off == SM8735_UFS_REG_UICCMDARG2 ||
               off == SM8735_UFS_REG_UICCMDARG3;
    }
    if (physAddr >= SM8735_APPS_SMMU_BASE &&
        physAddr <= SM8735_APPS_SMMU_BASE + SM8735_APPS_SMMU_WINDOW - 4ULL) {
        const uint64_t off = physAddr - SM8735_APPS_SMMU_BASE;
        const uint64_t smrOff = SM8735_SMMU_GR0_SMR_BASE + 4ULL * ctx->targetSlot;
        const uint64_t s2crOff = SM8735_SMMU_GR0_S2CR_BASE + 4ULL * ctx->targetSlot;
        const uint64_t cbarOff = ctx->gr1Base + 4ULL * ctx->targetBank;
        const uint64_t cba2rOff = ctx->gr1Base + SM8735_SMMU_GR1_CBA2R_OFF + 4ULL * ctx->targetBank;
        const uint64_t sctlrOff = ctx->cbBase + SM8735_SMMU_CB_SCTLR_OFF;
        return off == smrOff || off == s2crOff || off == cbarOff ||
               off == cba2rOff || off == sctlrOff;
    }
    return false;
}

int probeRead32(void *rawCtx, uint64_t physAddr, uint32_t *outVal) {
    const ProbeContext *ctx = static_cast<const ProbeContext *>(rawCtx);
    uintptr_t va = 0;
    if (!ctx || !outVal || !resolveReadAddr(ctx, physAddr, &va)) {
        return -1;
    }
    *outVal = *reinterpret_cast<volatile uint32_t *>(va);
    return 0;
}

int probeWrite32(void *rawCtx, uint64_t physAddr, uint32_t value) {
    const ProbeContext *ctx = static_cast<const ProbeContext *>(rawCtx);
    uintptr_t va = 0;
    if (!ctx || !isPermittedWriteAddr(ctx, physAddr) || !resolveReadAddr(ctx, physAddr, &va)) {
        return -1;
    }
    *reinterpret_cast<volatile uint32_t *>(va) = value;
    return 0;
}

void probeDsb(void *rawCtx) {
    (void)rawCtx;
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

void probeUdelay(void *rawCtx, uint32_t usec) {
    (void)rawCtx;
    IODelay(usec);
}

void probeCacheCleanInvalidate(void *rawCtx, void *va, uint64_t pa, size_t bytes) {
    (void)rawCtx;
    (void)pa;
    if (!va || !bytes) {
        return;
    }
#if defined(__arm64__) || defined(__aarch64__)
    uint64_t ctr = 0;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    uintptr_t line = static_cast<uintptr_t>(4u) << ((ctr >> 16) & 15u);
    if (line < 4u || line > 4096u) {
        line = 64u;
    }
    uintptr_t addr = reinterpret_cast<uintptr_t>(va) & ~(line - 1u);
    const uintptr_t end = reinterpret_cast<uintptr_t>(va) + bytes;
    __asm__ volatile("dsb sy" ::: "memory");
    for (; addr < end; addr += line) {
        __asm__ volatile("dc civac, %0" :: "r"(addr) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

bool hasChosenRamdisk(void) {
    bool found = false;
    if (IORegistryEntry *mm = IORegistryEntry::fromPath("/chosen/memory-map", gIODTPlane)) {
        if (mm->getProperty("RAMDisk") || mm->getProperty("PackedRAMDisk")) {
            found = true;
        }
        mm->release();
    }
    if (!found) {
        if (IORegistryEntry *rd = IORegistryEntry::fromPath("/chosen/memory-map/RAMDisk", gIODTPlane)) {
            found = true;
            rd->release();
        }
    }
    return found;
}

bool allocDmaPage(uint64_t physicalMask, IOBufferMemoryDescriptor **outDesc, uint8_t **outVirt, uint64_t *outPhys) {
    const IOOptionBits opts =
        static_cast<IOOptionBits>(kIODirectionInOut) |
        static_cast<IOOptionBits>(kIOMemoryMapperNone) |
        static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous);
    IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, opts, 4096, physicalMask);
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
    if (!phys || (phys & 0xfffULL) != 0ULL || segLen < 4096u || !virt) {
        (void)desc->complete();
        desc->release();
        return false;
    }
    *outDesc = desc;
    *outVirt = virt;
    *outPhys = static_cast<uint64_t>(phys);
    return true;
}

void logU0(const Sm8735UfsStageU0Result &u0) {
    printf("[tb376fc-ufs] u0 status=%d clocks=%u bcr=0x%08x gdsc=(0x%08x,0x%08x) axi=0x%08x ahb=0x%08x tx0=0x%08x rx0=0x%08x unipro=0x%08x ice=0x%08x aux=0x%08x rx1=0x%08x aggre=0x%08x\n",
          u0.status,
          u0.gcc.clocksReady ? 1u : 0u,
          static_cast<unsigned>(u0.gcc.bcr),
          static_cast<unsigned>(u0.gcc.phyGdscr),
          static_cast<unsigned>(u0.gcc.memPhyGdscr),
          static_cast<unsigned>(u0.gcc.axi),
          static_cast<unsigned>(u0.gcc.ahb),
          static_cast<unsigned>(u0.gcc.txSym0),
          static_cast<unsigned>(u0.gcc.rxSym0),
          static_cast<unsigned>(u0.gcc.uniproCore),
          static_cast<unsigned>(u0.gcc.iceCore),
          static_cast<unsigned>(u0.gcc.phyAux),
          static_cast<unsigned>(u0.gcc.rxSym1),
          static_cast<unsigned>(u0.gcc.aggreAxi));

    printf("[tb376fc-ufs] smmu scr0=0x%08x idr=(0x%08x,0x%08x,0x%08x) sgfsr=0x%08x cb=%u smrg=%u shift=%u global=%u total=0x%llx widths=(%u,%u,%u) bounds=%u hidram=%u slot=%d bank=%d reuse=%u plan=%u\n",
          static_cast<unsigned>(u0.smmu.scr0),
          static_cast<unsigned>(u0.smmu.idr0),
          static_cast<unsigned>(u0.smmu.idr1),
          static_cast<unsigned>(u0.smmu.idr2),
          static_cast<unsigned>(u0.smmu.sgfsr),
          static_cast<unsigned>(u0.smmu.numCb),
          static_cast<unsigned>(u0.smmu.numSmrg),
          static_cast<unsigned>(u0.smmu.pageShift),
          static_cast<unsigned>(u0.smmu.globalPages),
          static_cast<unsigned long long>(u0.smmu.totalBytes),
          static_cast<unsigned>(u0.smmu.iasBits),
          static_cast<unsigned>(u0.smmu.oasBits),
          static_cast<unsigned>(u0.smmu.ubsBits),
          u0.smmu.boundsOk ? 1u : 0u,
          u0.smmu.highDramCovered ? 1u : 0u,
          static_cast<int>(u0.smmu.targetSmrSlot),
          static_cast<int>(u0.smmu.targetBank),
          u0.smmu.reusedExistingSmr ? 1u : 0u,
          u0.smmu.planValid ? 1u : 0u);

    if (u0.hc.probed) {
        printf("[tb376fc-ufs] hc cap=0x%08x mcqcap=0x%08x ver=0x%08x is=0x%08x hcs=0x%08x hce=0x%08x utrl=0x%08x_%08x dbr=0x%08x rsr=0x%08x tmrsr=0x%08x memcfg=0x%08x mcqcfg=0x%08x mcq=%u ready=%u\n",
              static_cast<unsigned>(u0.hc.cap),
              static_cast<unsigned>(u0.hc.mcqcap),
              static_cast<unsigned>(u0.hc.ver),
              static_cast<unsigned>(u0.hc.is),
              static_cast<unsigned>(u0.hc.hcs),
              static_cast<unsigned>(u0.hc.hce),
              static_cast<unsigned>(u0.hc.utrlbau),
              static_cast<unsigned>(u0.hc.utrlba),
              static_cast<unsigned>(u0.hc.utrldbr),
              static_cast<unsigned>(u0.hc.utrlrsr),
              static_cast<unsigned>(u0.hc.utmrlrsr),
              static_cast<unsigned>(u0.hc.memCfg),
              static_cast<unsigned>(u0.hc.mcqCfg),
              u0.hc.mcqActive ? 1u : 0u,
              u0.hc.u0TakeoverReady ? 1u : 0u);
    } else {
        printf("[tb376fc-ufs] hc not probed (clocksReady=%u)\n", u0.gcc.clocksReady ? 1u : 0u);
    }
}

void logU1(const Sm8735UfsStageU1Result &u1) {
    printf("[tb376fc-ufs] u1 status=%d step=%u h8=%u smmu_prog=%u slot=%d bank=%d post_sgfsr=0x%08x exec_diag=(0x%08x,0x%08x,0x%08x,0x%08x,0x%08x,0x%02x) nop=%u init=%u pwr=(0x%02x->0x%02x) wake=%u/%u tur=%u inq=%u vendor=\"%s\" prod=\"%s\" rev=\"%s\" blk=%u last_lba=%llu gpt=(%u,%u) crc=(0x%08x,0x%08x) userdata=[%llu,%llu] ok=%u\n",
          u1.status,
          static_cast<unsigned>(u1.failStep),
          static_cast<unsigned>(u1.h8ExitRc),
          u1.smmuProgrammed ? 1u : 0u,
          static_cast<int>(u1.programmedSlot),
          static_cast<int>(u1.programmedBank),
          static_cast<unsigned>(u1.postProgramSgfsr),
          static_cast<unsigned>(u1.postExecSgfsr),
          static_cast<unsigned>(u1.postExecIs),
          static_cast<unsigned>(u1.postExecHcs),
          static_cast<unsigned>(u1.postExecRsr),
          static_cast<unsigned>(u1.postExecDbr),
          static_cast<unsigned>(u1.postExecOcs),
          u1.nopOk ? 1u : 0u,
          static_cast<unsigned>(u1.fDeviceInit),
          static_cast<unsigned>(u1.bCurrentPowerModeInitial),
          static_cast<unsigned>(u1.bCurrentPowerModeAfter),
          u1.wakeIssued ? 1u : 0u,
          u1.wakeOk ? 1u : 0u,
          u1.turOk ? 1u : 0u,
          u1.inquiryOk ? 1u : 0u,
          u1.vendor,
          u1.product,
          u1.rev,
          static_cast<unsigned>(u1.blockSize),
          static_cast<unsigned long long>(u1.lastLba),
          u1.gptHeaderOk ? 1u : 0u,
          u1.gptEntriesOk ? 1u : 0u,
          static_cast<unsigned>(u1.gptHeaderCrc),
          static_cast<unsigned>(u1.gptEntriesCrc),
          static_cast<unsigned long long>(u1.userdataFirstLba),
          static_cast<unsigned long long>(u1.userdataLastLba),
          u1.userdataMatchOk ? 1u : 0u);
}

}  // namespace

extern "C" {
volatile uint32_t tb376fc_ufs_probe_mode;
volatile uint32_t tb376fc_ufs_refused_ramdisk;
volatile int tb376fc_ufs_u0_status = -1;
volatile uint32_t tb376fc_ufs_u0_mcq_active;
volatile uint32_t tb376fc_ufs_u0_takeover_ready;
volatile int tb376fc_ufs_u1_status = -1;
}

extern "C" void tb376fc_ufs_ro_probe(void) {
    uint32_t mode = 0;
    if (!PE_parse_boot_argn("native-ufs-probe", &mode, sizeof(mode)) ||
        (mode != 2u && mode != 3u)) {
        return;
    }
    tb376fc_ufs_probe_mode = mode;

    uint32_t allowRamdisk = 0;
    (void)PE_parse_boot_argn("ufs-allow-ramdisk-ro", &allowRamdisk, sizeof(allowRamdisk));
    if (hasChosenRamdisk() && allowRamdisk != 1u) {
        tb376fc_ufs_refused_ramdisk = 1u;
        IOLog("[tb376fc-ufs] REFUSED: RAMDisk present without ufs-allow-ramdisk-ro=1\n");
        return;
    }

    ProbeContext ctx = {};
    if (!mapMmioWindow(SM8735_GCC_BASE, SM8735_GCC_WINDOW, &ctx.gcc) ||
        !mapMmioWindow(SM8735_APPS_SMMU_BASE, SM8735_APPS_SMMU_WINDOW, &ctx.smmu) ||
        !mapMmioWindow(SM8735_UFS_HC_BASE, SM8735_UFS_HC_WINDOW, &ctx.hc)) {
        IOLog("[tb376fc-ufs] ERROR: failed to map MMIO windows\n");
        unmapMmioWindow(&ctx.hc);
        unmapMmioWindow(&ctx.smmu);
        unmapMmioWindow(&ctx.gcc);
        return;
    }

    Sm8735UfsRoOps ops = {};
    ops.ctx = &ctx;
    ops.read32 = probeRead32;
    ops.write32 = probeWrite32;
    ops.dsb = probeDsb;
    ops.udelay = probeUdelay;
    ops.cacheCleanInvalidate = probeCacheCleanInvalidate;

    if (mode == 2u) {
        ctx.allowWrites = false;
        Sm8735UfsStageU0Result u0 = {};
        tb376fc_ufs_u0_status = sm8735UfsRunStageU0(&ops, &u0);
        tb376fc_ufs_u0_mcq_active = u0.hc.mcqActive ? 1u : 0u;
        tb376fc_ufs_u0_takeover_ready = u0.hc.u0TakeoverReady ? 1u : 0u;
        logU0(u0);
    } else {
        ctx.allowWrites = false;
        Sm8735UfsStageU0Result u0 = {};
        const int u0Rc = sm8735UfsRunStageU0(&ops, &u0);
        tb376fc_ufs_u0_status = u0Rc;
        tb376fc_ufs_u0_mcq_active = u0.hc.mcqActive ? 1u : 0u;
        tb376fc_ufs_u0_takeover_ready = u0.hc.u0TakeoverReady ? 1u : 0u;
        logU0(u0);

        if (u0Rc == SM8735_UFS_OK && u0.hc.u0TakeoverReady && u0.smmu.planValid) {
            uint32_t width = sm8735UfsMin3U32(u0.smmu.oasBits, u0.smmu.iasBits, u0.smmu.ubsBits);
            if (!u0.hc.cap64 && width > 32u) {
                width = 32u;
            }
            if (width > 36u) {
                width = 36u;
            }
            const uint64_t physMask =
                (width >= 32u) ? (((UINT64_C(1) << width) - 1ULL) & ~UINT64_C(0xfff)) : 0ULL;

            IOBufferMemoryDescriptor *ctrlDesc = nullptr;
            IOBufferMemoryDescriptor *dataDesc = nullptr;
            uint8_t *ctrlVirt = nullptr;
            uint8_t *dataVirt = nullptr;
            uint64_t ctrlPhys = 0;
            uint64_t dataPhys = 0;

            if (physMask != 0ULL &&
                u0.smmu.targetSmrSlot >= 0 && u0.smmu.targetBank >= 0 &&
                allocDmaPage(physMask, &ctrlDesc, &ctrlVirt, &ctrlPhys) &&
                allocDmaPage(physMask, &dataDesc, &dataVirt, &dataPhys)) {
                ctx.targetSlot = static_cast<uint32_t>(u0.smmu.targetSmrSlot);
                ctx.targetBank = static_cast<uint32_t>(u0.smmu.targetBank);
                ctx.gr1Base = u0.smmu.pageSize;
                ctx.cbBase = (static_cast<uint64_t>(u0.smmu.globalPages) + ctx.targetBank) * u0.smmu.pageSize;
                ctx.allowWrites = true;
                Sm8735UfsDmaBufs dma = {};
                dma.ctrlVirt = ctrlVirt;
                dma.ctrlPhys = ctrlPhys;
                dma.ctrlBytes = 4096u;
                dma.dataVirt = dataVirt;
                dma.dataPhys = dataPhys;
                dma.dataBytes = 4096u;

                Sm8735UfsStageU1Result u1 = {};
                tb376fc_ufs_u1_status = sm8735UfsRunStageU1(&ops, &dma, &u1);
                logU1(u1);
            } else {
                IOLog("[tb376fc-ufs] u1 aborted: DMA page allocation failed (mask=0x%llx)\n",
                      static_cast<unsigned long long>(physMask));
            }

            if (dataDesc) {
                (void)dataDesc->complete();
                dataDesc->release();
            }
            if (ctrlDesc) {
                (void)ctrlDesc->complete();
                ctrlDesc->release();
            }
        } else {
            IOLog("[tb376fc-ufs] u1 refused cleanly by u0 gate (status=%d ready=%u plan=%u)\n",
                  u0Rc,
                  u0.hc.u0TakeoverReady ? 1u : 0u,
                  u0.smmu.planValid ? 1u : 0u);
        }
    }

    unmapMmioWindow(&ctx.hc);
    unmapMmioWindow(&ctx.smmu);
    unmapMmioWindow(&ctx.gcc);
}
