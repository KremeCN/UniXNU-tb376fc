/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Qualcomm Iris 3.3 VPU: XNU Kernel Runtime, IOService & IOUserClient
 * for Qualcomm Iris 3.3 (qcom,tuna-vidc@0x0aa00000).
 * Strictly -mgeneral-regs-only, 0 FP/SIMD, 0 dc zva, 0 WC-unsafe builtins.
 */
#include "Tb376fcVpuInternal.h"
#include "Tb376fcStandbyTier1.h"

using namespace tb376fc_vpu_detail;

#ifndef TB376FC_VPU_HOST_TEST

#include "Tb376fcQcomIpcSmmu.h"
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
typedef void (*thread_continue_t)(void *param, wait_result_t wres);
kern_return_t kernel_thread_start(thread_continue_t continuation, void *parameter, thread_t *new_thread);
void thread_deallocate(thread_t thread);
kern_return_t thread_terminate(thread_t thread);
thread_t current_thread(void);
vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
void flush_dcache64(addr64_t addr, unsigned count, int phys);

/* XNU VFS kernel primitives for /private/var/ngpu/usr/local/share/vpu30_2v.mbn */
struct vnode;
struct vfs_context;
struct ucred;
struct proc;
typedef struct vnode *vnode_t;
typedef struct vfs_context *vfs_context_t;
typedef struct ucred *kauth_cred_t;
typedef struct proc *proc_t;
vfs_context_t vfs_context_kernel(void);
kauth_cred_t vfs_context_ucred(vfs_context_t ctx);
int vnode_open(const char *path, int fmode, int cmode, int flags, vnode_t *vpp, vfs_context_t ctx);
int vn_rdwr(int rw, vnode_t vp, char *base, int len, int64_t offset,
            int segflg, int ioflg, kauth_cred_t cred, int *aresid, proc_t p);
int vnode_close(vnode_t vp, int flags, vfs_context_t ctx);

__attribute__((weak)) int tb376fc_ufs_fw_ready(void) { return 0; }
__attribute__((weak)) int tb376fc_ufs_fw_read(const char *, void *, size_t, size_t *) { return -1; }
#if defined(__APPLE__)
extern void tb376fc_rpmh_drv2_lock(void) __attribute__((weak_import));
extern void tb376fc_rpmh_drv2_unlock(void) __attribute__((weak_import));
#else
extern void tb376fc_rpmh_drv2_lock(void) __attribute__((weak));
extern void tb376fc_rpmh_drv2_unlock(void) __attribute__((weak));
#endif
extern volatile uint32_t tb376fc_s2idle_current_state __attribute__((weak_import));
extern int tb376fc_iris_vpu_ctrl_shutdown_diag(Tb376fcVpuController *ctrl, Tb376fcVpuPcDiag *out_diag);
extern void tb376fc_iris_vpu_ctrl_set_dpb_ops(const Tb376fcVpuDpbOps *ops);
extern void tb376fc_iris_vpu_ctrl_unmap_scratch(Tb376fcVpuController *ctrl);
void tb376fc_vpu_notify_s2idle(uint32_t s2idle_state);
volatile uint32_t tb376fc_vpu_idle_collapses = 0u;
volatile uint32_t tb376fc_vpu_rewakes = 0u;
}  // extern "C"

namespace {

static constexpr uint32_t kVpuSmmuPoolBytes = TB376FC_VPU_SMMU_PT_POOL_BYTES; /* 1 MiB contiguous LPAE pool */
static constexpr int kVfsFread = 0x0001;
static constexpr int kVfsONofollow = 0x0100;
static constexpr int kVfsUioRead = 0;
static constexpr int kVfsUioSysspace = 2;
static constexpr int kVfsIoNoauth = 0x8000;

/* Valid ffmpeg-generated & verified 128x128 Baseline Profile H.264 Annex-B SPS + PPS + IDR
 * (decodes cleanly to NV12 24576 B with solid Y=135, U=170, V=81) */
static const uint8_t kVpuSelfTestH264Idr[] = {
    0x00, 0x00, 0x00, 0x01, 0x67, 0x42, 0xc0, 0x1e, 0xda, 0x08, 0x11, 0xb0, 0x11, 0x00, 0x00, 0x03,
    0x00, 0x01, 0x00, 0x00, 0x03, 0x00, 0x3c, 0x0f, 0x16, 0x2e, 0xa0, 0x00, 0x00, 0x00, 0x01, 0x68,
    0xce, 0x0f, 0x2c, 0x80, 0x00, 0x00, 0x00, 0x01, 0x65, 0x88, 0x84, 0x19, 0xc4, 0x62, 0x80, 0x63,
    0x80, 0x00, 0x80, 0x74, 0x70, 0x00, 0x10, 0x15, 0x93, 0x93, 0x93, 0x93, 0x93, 0x93, 0x93, 0xae,
    0xba, 0xeb, 0xae, 0xba, 0xeb, 0xae, 0xba, 0xeb, 0xae, 0xba, 0xeb, 0xae, 0xba, 0xeb, 0xae, 0xba,
    0xeb, 0xae, 0xba, 0xeb, 0xae, 0xba, 0xeb, 0xae, 0xba, 0xeb, 0xae, 0xba, 0xeb, 0xae, 0xba, 0xeb,
    0xae, 0xba, 0xeb, 0xae, 0xba, 0xeb, 0xae, 0xba, 0xeb, 0xc0
};

static constexpr uint32_t kVpuMaxDpbPools = TB376FC_VPU_MAX_SESSIONS * 3u;

struct VpuDpbPool {
    bool inUse;
    uint32_t sessionId;
    uint32_t generation;
    uint32_t slotCount;
    uint32_t slotBytes;
    IOBufferMemoryDescriptor *descs[TB376FC_VPU_DPB_MAX_SLOTS];
    uint64_t iovas[TB376FC_VPU_DPB_MAX_SLOTS];
};

struct VpuScratchPool {
    bool inUse;
    uint32_t sessionId;
    IOBufferMemoryDescriptor *desc;
    uint64_t iova;
    uint32_t bytes;
};

struct VpuXnuRuntime {
    IOLock *lock;
    IOLock *wakeLock;
    uint32_t wakeGen;
    volatile uint32_t watcherActive;
    volatile uint32_t lastNotifiedS2State;
    bool initialized;
    bool registered;
    bool smmuProgrammed;
    vm_offset_t gccVa;
    vm_offset_t rscVa;
    vm_offset_t videoccVa;
    vm_offset_t vcodecVa;
    vm_offset_t smmuVa;
    vm_offset_t carveoutVa;
    IOBufferMemoryDescriptor *fwBufDesc;
    IOBufferMemoryDescriptor *metaBufDesc;
    IOBufferMemoryDescriptor *ucBufDesc;
    IOBufferMemoryDescriptor *cmdqPtDesc;
    IOBufferMemoryDescriptor *pixelPtDesc;
    IOBufferMemoryDescriptor *activeOutDesc;
    uint64_t activeOutPa0;
    uint32_t activeOutBytes;
    IOBufferMemoryDescriptor *activeNalDesc;
    uint64_t activeNalPa0;
    uint32_t activeNalBytes;
    VpuDpbPool dpbPools[kVpuMaxDpbPools];
    VpuScratchPool scratchPools[TB376FC_VPU_MAX_SESSIONS];
    Tb376fcVpuOrphanDmaPool orphanDmas;
    uint32_t nextDpbGen;
    Tb376fcIpc2SmmuDomain cmdqDom;
    Tb376fcIpc2SmmuDomain pixelDom;
    uint32_t stagedFwBytes;
    Tb376fcVpuFwUploadState fwUpload;
    bool ufsFwAvail;
    uint32_t nextClientId;
    uint32_t s2idleSkipCount;
    volatile uint32_t stopping;
    Tb376fcVpuIdleFsm idleFsm;
    uint8_t diagDbgPkt[256];
    Tb376fcVpuController ctrl;
};

static VpuXnuRuntime *gVpuRt = nullptr;

static VpuXnuRuntime *ensureVpuRt(void) {
    if (!gVpuRt) {
        VpuXnuRuntime *rt = static_cast<VpuXnuRuntime *>(IOMalloc(sizeof(VpuXnuRuntime)));
        if (rt) {
            vpuZero(rt, sizeof(VpuXnuRuntime));
            gVpuRt = rt;
        }
    }
    return gVpuRt;
}

static vm_offset_t mapPaToVa(uint64_t pa, size_t len) {
    if (!gVpuRt || tb376fc_iris_vpu_is_forbidden_pa(pa, len)) return 0u;
    if (pa >= TB376FC_VPU_GCC_BASE && (pa + len) <= (TB376FC_VPU_GCC_BASE + TB376FC_VPU_GCC_SIZE)) {
        if (!gVpuRt->gccVa) gVpuRt->gccVa = ml_io_map(TB376FC_VPU_GCC_BASE, TB376FC_VPU_GCC_SIZE);
        return gVpuRt->gccVa ? (gVpuRt->gccVa + static_cast<vm_offset_t>(pa - TB376FC_VPU_GCC_BASE)) : 0u;
    }
    if (pa >= TB376FC_VPU_VIDEO_CC_BASE && (pa + len) <= (TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VIDEO_CC_SIZE)) {
        if (!gVpuRt->videoccVa) gVpuRt->videoccVa = ml_io_map(TB376FC_VPU_VIDEO_CC_BASE, TB376FC_VPU_VIDEO_CC_SIZE);
        return gVpuRt->videoccVa ? (gVpuRt->videoccVa + static_cast<vm_offset_t>(pa - TB376FC_VPU_VIDEO_CC_BASE)) : 0u;
    }
    if (pa >= TB376FC_VPU_VCODEC_BASE && (pa + len) <= (TB376FC_VPU_VCODEC_BASE + TB376FC_VPU_VCODEC_SIZE)) {
        if (!gVpuRt->vcodecVa) gVpuRt->vcodecVa = ml_io_map(TB376FC_VPU_VCODEC_BASE, TB376FC_VPU_VCODEC_SIZE);
        return gVpuRt->vcodecVa ? (gVpuRt->vcodecVa + static_cast<vm_offset_t>(pa - TB376FC_VPU_VCODEC_BASE)) : 0u;
    }
    if (pa >= TB376FC_VPU_SMMU_APPS_BASE && (pa + len) <= (TB376FC_VPU_SMMU_APPS_BASE + TB376FC_VPU_SMMU_APPS_SIZE)) {
        if (!gVpuRt->smmuVa) gVpuRt->smmuVa = ml_io_map(TB376FC_VPU_SMMU_APPS_BASE, TB376FC_VPU_SMMU_APPS_SIZE);
        return gVpuRt->smmuVa ? (gVpuRt->smmuVa + static_cast<vm_offset_t>(pa - TB376FC_VPU_SMMU_APPS_BASE)) : 0u;
    }
    return 0u;
}

static int xnuMmioRead32(void *, uint64_t pa, uint32_t *outVal) {
    if (!outVal || (pa & 3ull) != 0ull) return -1;
    const vm_offset_t va = mapPaToVa(pa, 4u);
    if (!va) return -1;
    *outVal = *reinterpret_cast<const volatile uint32_t *>(va);
    __asm__ volatile("dsb ld" ::: "memory");
    return 0;
}

static int xnuMmioWrite32(void *, uint64_t pa, uint32_t val) {
    if ((pa & 3ull) != 0ull) return -1;
    const vm_offset_t va = mapPaToVa(pa, 4u);
    if (!va) return -1;
    __asm__ volatile("dsb st" ::: "memory");
    *reinterpret_cast<volatile uint32_t *>(va) = val;
    __asm__ volatile("dsb sy" ::: "memory");
    return 0;
}

static void xnuDsb(void *) { __asm__ volatile("dsb sy" ::: "memory"); }
static void xnuUdelay(void *, uint32_t usec) { IODelay(usec); }

static void xnuCacheClean(void *, void *va, uint64_t, size_t bytes) {
    if (va && bytes > 0u) {
        flush_dcache64(reinterpret_cast<addr64_t>(va), static_cast<unsigned>(bytes), 0);
        __asm__ volatile("dsb sy" ::: "memory");
    }
}

static int xnuPasSup(void *, uint32_t pasId, bool *outSup) {
    const Tb376fcIpc2SmcOps *s = tb376fc_ipc2_get_smc_ops();
    return s ? tb376fc_ipc2_pas_is_supported(s, pasId, outSup) : -1;
}
static int xnuPasInit(void *, uint32_t pasId, uint64_t pa, size_t len) {
    const Tb376fcIpc2SmcOps *s = tb376fc_ipc2_get_smc_ops();
    return s ? tb376fc_ipc2_pas_init_image(s, pasId, pa, len) : -1;
}
static int xnuPasMem(void *, uint32_t pasId, uint64_t pa, uint64_t sz) {
    const Tb376fcIpc2SmcOps *s = tb376fc_ipc2_get_smc_ops();
    return s ? tb376fc_ipc2_pas_mem_setup(s, pasId, pa, sz) : -1;
}
static int xnuPasAuth(void *, uint32_t pasId) {
    const Tb376fcIpc2SmcOps *s = tb376fc_ipc2_get_smc_ops();
    return s ? tb376fc_ipc2_pas_auth_and_reset(s, pasId) : -1;
}
static int xnuPasShut(void *, uint32_t pasId) {
    const Tb376fcIpc2SmcOps *s = tb376fc_ipc2_get_smc_ops();
    return s ? tb376fc_ipc2_pas_shutdown(s, pasId) : -1;
}
static int xnuMemProtectVideoVar(
    void *, uint32_t cpStart, uint32_t cpSize, uint32_t cpNonpixelStart, uint32_t cpNonpixelSize) {
    const Tb376fcIpc2SmcOps *s = tb376fc_ipc2_get_smc_ops();
    if (!s || !s->call || !s->allow_mutating) return -1;
    /* QCOM_SCM_SVC_MP(0x0c), QCOM_SCM_MP_VIDEO_VAR(0x08), QCOM_SCM_ARGS(4) = 0x4 */
    const uint32_t baseFid = TB376FC_IPC2_SCM_MAKE_FID(!s->use_yielding_fid, 0x0cu, 0x08u);
    Tb376fcIpc2SmcReq req;
    Tb376fcIpc2SmcResp resp;
    vpuZero(&req, sizeof(req));
    req.fid = baseFid;
    req.arginfo = 4u;
    req.args[0] = cpStart;
    req.args[1] = cpSize;
    req.args[2] = cpNonpixelStart;
    req.args[3] = cpNonpixelSize;
    int finalRc = -1;
    int64_t finalSt = -999;
    for (uint32_t attempt = 0u; attempt < TB376FC_IPC2_SCM_MAX_RETRIES; ++attempt) {
        vpuZero(&resp, sizeof(resp));
        const int rc = s->call(s->ctx, &req, &resp);
        finalSt = resp.status;
        if (rc != 0) { finalRc = -2; break; }
        if (resp.status == TB376FC_IPC2_SCM_RET_OK) { finalRc = 0; break; }
        if (resp.status == TB376FC_IPC2_SCM_RET_INTERRUPTED) {
            req.session_id = resp.session_id;
            continue;
        }
        if (resp.status == TB376FC_IPC2_SCM_RET_WAITQ_SLEEP ||
            resp.status == TB376FC_IPC2_SCM_RET_WAITQ_ACK) {
            const bool isSleep = (resp.status == TB376FC_IPC2_SCM_RET_WAITQ_SLEEP);
            if (s->udelay) s->udelay(s->ctx, 1000u);
            vpuZero(&req, sizeof(req));
            req.fid = isSleep ? TB376FC_IPC2_SCM_FID_WQ_RESUME : TB376FC_IPC2_SCM_FID_WQ_ACK;
            req.arginfo = TB376FC_IPC2_SCM_ARGINFO_1(TB376FC_IPC2_SCM_ARG_VAL);
            req.args[0] = isSleep ? resp.ret[1] : resp.ret[0];
            req.session_id = resp.session_id;
            continue;
        }
        if (resp.status == TB376FC_IPC2_SCM_RET_EBUSY ||
            resp.status == TB376FC_IPC2_SCM_RET_V2_EBUSY) {
            if (s->udelay) s->udelay(s->ctx, 5000u);
            vpuZero(&req, sizeof(req));
            req.fid = baseFid;
            req.arginfo = 4u;
            req.args[0] = cpStart;
            req.args[1] = cpSize;
            req.args[2] = cpNonpixelStart;
            req.args[3] = cpNonpixelSize;
            continue;
        }
        finalRc = -3;
        break;
    }
    IOLog("[tb376fc-vpu] scm_mpv fid=0x%x rc=%d st=%lld r0=0x%llx\n",
          static_cast<unsigned>(baseFid), finalRc, static_cast<long long>(finalSt),
          static_cast<unsigned long long>(resp.ret[0]));
    IOSleep(50u);
    return finalRc;
}

static int32_t findFreeVpuSmrSlot(
    const Tb376fcIpc2MmioOps *ipcMmio, uint32_t numSmrg, uint32_t useExids, int32_t skipSlot) {
    if (!ipcMmio || !ipcMmio->read32 || numSmrg <= 8u) return -1;
    const uint32_t scanTop = (numSmrg > 64u) ? 64u : numSmrg;
    for (uint32_t s = scanTop; s > 8u; ) {
        --s;
        const int32_t si = static_cast<int32_t>(s);
        if (si == skipSlot || s == 60u || s == 61u || tb376fc_ipc2_smmu_is_smr_slot_locked(si)) {
            continue;
        }
        uint32_t smr = 0u, s2cr = 0u;
        if (ipcMmio->read32(ipcMmio->ctx, TB376FC_IPC2_SMMU_APPS_BASE + TB376FC_IPC2_SMMU_GR0_SMR_BASE + 4ull * s, &smr) != 0 ||
            ipcMmio->read32(ipcMmio->ctx, TB376FC_IPC2_SMMU_APPS_BASE + TB376FC_IPC2_SMMU_GR0_S2CR_BASE + 4ull * s, &s2cr) != 0) {
            continue;
        }
        const bool valid = (useExids != 0u) ? ((s2cr & (1u << 10)) != 0u) : ((smr & (1u << 31)) != 0u);
        if (!valid) return si;
    }
    return -1;
}

static int initAndProgramVpuSmmuLocked(uint64_t ucPa, size_t ucBytes) {
    if (!gVpuRt) return TB376FC_VPU_ERR_STATE;
    if (gVpuRt->smmuProgrammed) return TB376FC_VPU_OK;
    const Tb376fcIpc2MmioOps *ipcMmio = tb376fc_ipc2_get_mmio_ops();
    if (!ipcMmio) return TB376FC_VPU_ERR_SMMU;

    /* Use unused IPC2-whitelisted CB12 (Audio uses CB11, Wi-Fi uses CB10, Display CB0..9, GPU CB82)
     * binding BOTH Iris non-secure SIDs (0x1940 CMDQ/BS + 0x1947 PIXEL) across disjoint IOVA ranges. */
    const uint32_t vpuBank = 12u; /* Unused IPC2-whitelisted LPASS secondary bank */
    Tb376fcIpc2SmmuBankInfo info0, info1;
    vpuZero(&info0, sizeof(info0));
    vpuZero(&info1, sizeof(info1));
    const int p0 = tb376fc_ipc2_smmu_probe_bank_ro(ipcMmio, vpuBank, TB376FC_VPU_SID_NS_CMDQ, &info0);
    const int p1 = tb376fc_ipc2_smmu_probe_bank_ro(ipcMmio, vpuBank, TB376FC_VPU_SID_NS_PIXEL, &info1);
    if (p0 != TB376FC_IPC2_OK || p1 != TB376FC_IPC2_OK || !info0.bounds_ok) {
        IOLog("[tb376fc-vpu] smmu cb12 probe fail p0=%d p1=%d\n", p0, p1);
        return TB376FC_VPU_ERR_SMMU;
    }

    int32_t slot0 = (info0.matched_smr_slot >= 0 && !tb376fc_ipc2_smmu_is_smr_slot_locked(info0.matched_smr_slot))
        ? info0.matched_smr_slot
        : findFreeVpuSmrSlot(ipcMmio, info0.num_smrg, info0.use_exids, -1);
    int32_t slot1 = (info1.matched_smr_slot >= 0 && info1.matched_smr_slot != slot0 &&
                     !tb376fc_ipc2_smmu_is_smr_slot_locked(info1.matched_smr_slot))
        ? info1.matched_smr_slot
        : findFreeVpuSmrSlot(ipcMmio, info0.num_smrg, info0.use_exids, slot0);
    if (slot0 < 0 || slot1 < 0 || slot0 == slot1) {
        IOLog("[tb376fc-vpu] smmu no free smr slots=(%d,%d) smrg=%u\n",
              static_cast<int>(slot0), static_cast<int>(slot1), static_cast<unsigned>(info0.num_smrg));
        return TB376FC_VPU_ERR_SMMU;
    }

    const IOOptionBits opts = static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous);
    if (!gVpuRt->cmdqPtDesc) {
        gVpuRt->cmdqPtDesc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task, opts, kVpuSmmuPoolBytes, 0x0000000fffff0000ULL);
    }
    if (!gVpuRt->cmdqPtDesc) return TB376FC_VPU_ERR_NOMEM;
    vpuZero(gVpuRt->cmdqPtDesc->getBytesNoCopy(), kVpuSmmuPoolBytes);

    Tb376fcIpc2SidSpec sids[2];
    sids[0].sid = TB376FC_VPU_SID_NS_CMDQ;
    sids[0].mask = 0u;
    sids[0].smr_slot = slot0;
    sids[1].sid = TB376FC_VPU_SID_NS_PIXEL;
    sids[1].mask = 0u;
    sids[1].smr_slot = slot1;

    int rc12 = tb376fc_ipc2_smmu_domain_init(
        &gVpuRt->cmdqDom, vpuBank, sids, 2u,
        TB376FC_VPU_IOVA_START, UINT64_C(0x100000000),
        gVpuRt->cmdqPtDesc->getBytesNoCopy(), gVpuRt->cmdqPtDesc->getPhysicalAddress(), kVpuSmmuPoolBytes);
    if (rc12 == TB376FC_IPC2_OK) {
        rc12 = tb376fc_ipc2_smmu_map_range(
            &gVpuRt->cmdqDom, TB376FC_VPU_IOVA_START, ucPa, ucBytes,
            TB376FC_IPC2_SMMU_PERM_RW, TB376FC_IPC2_SMMU_ATTR_WB, false);
    }
    /* Map exact msm_video.ko tuna_device_region_table (RPMH_VIDEO, AOSS, VIDEO_AON) as Device RW */
    if (rc12 == TB376FC_IPC2_OK) {
        rc12 = tb376fc_ipc2_smmu_map_range(
            &gVpuRt->cmdqDom, TB376FC_VPU_DEV_REG_RPMH_IOVA, TB376FC_VPU_DEV_REG_RPMH_PA, 0x1000u,
            TB376FC_IPC2_SMMU_PERM_RW, TB376FC_IPC2_SMMU_ATTR_DEVICE, false);
    }
    if (rc12 == TB376FC_IPC2_OK) {
        rc12 = tb376fc_ipc2_smmu_map_range(
            &gVpuRt->cmdqDom, TB376FC_VPU_DEV_REG_AOSS_IOVA, TB376FC_VPU_DEV_REG_AOSS_PA, 0x1000u,
            TB376FC_IPC2_SMMU_PERM_RW, TB376FC_IPC2_SMMU_ATTR_DEVICE, false);
    }
    if (rc12 == TB376FC_IPC2_OK) {
        rc12 = tb376fc_ipc2_smmu_map_range(
            &gVpuRt->cmdqDom, TB376FC_VPU_DEV_REG_AON_IOVA, TB376FC_VPU_DEV_REG_AON_PA, 0x1000u,
            TB376FC_IPC2_SMMU_PERM_RW, TB376FC_IPC2_SMMU_ATTR_DEVICE, false);
    }
    if (rc12 == TB376FC_IPC2_OK) rc12 = tb376fc_ipc2_smmu_program_bank(ipcMmio, &gVpuRt->cmdqDom);

    IOLog("[tb376fc-vpu] smmu cb12=%d slots=(%d,%d) smrg=%u exids=%u\n",
          rc12, static_cast<int>(slot0), static_cast<int>(slot1),
          static_cast<unsigned>(info0.num_smrg), static_cast<unsigned>(info0.use_exids));
    IOSleep(100u);
    if (rc12 != TB376FC_IPC2_OK) return TB376FC_VPU_ERR_SMMU;
    gVpuRt->smmuProgrammed = true;
    return TB376FC_VPU_OK;
}

static int mapDescSgToCmdqDomLocked(
    IOBufferMemoryDescriptor *desc, uint64_t iova, uint32_t bytes, Tb376fcIpc2SmmuPerm perm) {
    if (!gVpuRt || !desc || bytes == 0u || (bytes & 0xfffu) != 0u) return TB376FC_VPU_ERR_ARG;
    const Tb376fcIpc2MmioOps *ipcMmio = tb376fc_ipc2_get_mmio_ops();
    if (!ipcMmio || !gVpuRt->cmdqDom.hw_programmed) return TB376FC_VPU_ERR_SMMU;
    IOByteCount off = 0u;
    while (off < static_cast<IOByteCount>(bytes)) {
        IOByteCount segLen = 0u;
        const addr64_t segPa = desc->getPhysicalSegment(off, &segLen, kIOMemoryMapperNone);
        if (!segPa || segLen < 4096u || (segPa & 0xfffu) != 0ull) {
            if (off > 0u) (void)tb376fc_ipc2_smmu_unmap_range(&gVpuRt->cmdqDom, ipcMmio, iova, off);
            return TB376FC_VPU_ERR_SMMU;
        }
        const IOByteCount rem = static_cast<IOByteCount>(bytes) - off;
        IOByteCount take = (segLen > rem) ? rem : segLen;
        take &= ~static_cast<IOByteCount>(0xfffu);
        if (take == 0u ||
            tb376fc_iris_vpu_is_forbidden_pa(static_cast<uint64_t>(segPa), static_cast<uint64_t>(take))) {
            if (off > 0u) (void)tb376fc_ipc2_smmu_unmap_range(&gVpuRt->cmdqDom, ipcMmio, iova, off);
            return TB376FC_VPU_ERR_SMMU;
        }
        const int rc = tb376fc_ipc2_smmu_map_range(
            &gVpuRt->cmdqDom, iova + static_cast<uint64_t>(off), static_cast<uint64_t>(segPa),
            static_cast<uint64_t>(take), perm, TB376FC_IPC2_SMMU_ATTR_WB, false);
        if (rc != TB376FC_IPC2_OK) {
            if (off > 0u) (void)tb376fc_ipc2_smmu_unmap_range(&gVpuRt->cmdqDom, ipcMmio, iova, off);
            return TB376FC_VPU_ERR_SMMU;
        }
        off += take;
    }
    return TB376FC_VPU_OK;
}

static uint64_t sgSmmuTokenPa(uint64_t seg0Pa, uint32_t bytes) {
    /* Non-contiguous SG buffers validate every real physical segment in mapDescSgToCmdqDomLocked();
     * if seg0Pa itself is valid but the hypothetical contiguous span seg0Pa+bytes grazes a high
     * forbidden window, pass a safe 4K-aligned token to the software IOVA allocator. */
    if (!tb376fc_iris_vpu_is_forbidden_pa(seg0Pa, static_cast<uint64_t>(bytes))) {
        return seg0Pa;
    }
    if (tb376fc_iris_vpu_is_forbidden_pa(seg0Pa, 4096ull)) {
        return seg0Pa;
    }
    return UINT64_C(0x0000000080000000) | (seg0Pa & UINT64_C(0x000000000ffff000));
}

static int xnuSmmuHwMap(void *, uint32_t bank, uint64_t iova, uint64_t pa, uint64_t bytes, uint32_t perm) {
    if (!gVpuRt || !gVpuRt->smmuProgrammed) return 0;
    const Tb376fcIpc2MmioOps *ipcMmio = tb376fc_ipc2_get_mmio_ops();
    if (!ipcMmio || !gVpuRt->cmdqDom.hw_programmed) return -1;
    (void)bank;
    if (iova == TB376FC_VPU_IOVA_START) {
        (void)tb376fc_ipc2_smmu_tlb_sync(ipcMmio, &gVpuRt->cmdqDom);
        return 0;
    }
    const Tb376fcIpc2SmmuPerm p = (perm == 3u) ? TB376FC_IPC2_SMMU_PERM_RO : TB376FC_IPC2_SMMU_PERM_RW;
    int rc = TB376FC_IPC2_OK;
    if (bank == TB376FC_VPU_SMMU_BANK_NS_PIXEL &&
        gVpuRt->activeOutDesc && pa == gVpuRt->activeOutPa0 && bytes <= gVpuRt->activeOutBytes) {
        rc = (mapDescSgToCmdqDomLocked(gVpuRt->activeOutDesc, iova, static_cast<uint32_t>(bytes), p) == TB376FC_VPU_OK)
            ? TB376FC_IPC2_OK : TB376FC_IPC2_ERR_NO_SPACE;
    } else if (bank == TB376FC_VPU_SMMU_BANK_NS_CMDQ &&
               gVpuRt->activeNalDesc && pa == gVpuRt->activeNalPa0 && bytes <= gVpuRt->activeNalBytes) {
        rc = (mapDescSgToCmdqDomLocked(gVpuRt->activeNalDesc, iova, static_cast<uint32_t>(bytes), p) == TB376FC_VPU_OK)
            ? TB376FC_IPC2_OK : TB376FC_IPC2_ERR_NO_SPACE;
    } else {
        rc = tb376fc_ipc2_smmu_map_range(&gVpuRt->cmdqDom, iova, pa, bytes, p, TB376FC_IPC2_SMMU_ATTR_WB, true);
    }
    if (rc == TB376FC_IPC2_OK) {
        xnuCacheClean(nullptr, gVpuRt->cmdqDom.pool_virt, gVpuRt->cmdqDom.pool_phys, gVpuRt->cmdqDom.pool_bytes);
        rc = tb376fc_ipc2_smmu_tlb_sync(ipcMmio, &gVpuRt->cmdqDom);
    }
    if (rc != TB376FC_IPC2_OK) {
        IOLog("[tb376fc-vpu] smmu_map fail rc=%d iova=0x%llx sz=0x%llx\n",
              rc, static_cast<unsigned long long>(iova), static_cast<unsigned long long>(bytes));
    }
    return (rc == TB376FC_IPC2_OK) ? 0 : -1;
}

static int xnuSmmuHwUnmap(void *, uint32_t bank, uint64_t iova, uint64_t bytes) {
    if (!gVpuRt || !gVpuRt->smmuProgrammed) return 0;
    if (iova == TB376FC_VPU_IOVA_START) return 0;
    const Tb376fcIpc2MmioOps *ipcMmio = tb376fc_ipc2_get_mmio_ops();
    if (!ipcMmio || !gVpuRt->cmdqDom.hw_programmed) return 0;
    (void)bank;
    return (tb376fc_ipc2_smmu_unmap_range(&gVpuRt->cmdqDom, ipcMmio, iova, bytes) == TB376FC_IPC2_OK) ? 0 : -1;
}

static void clearVpuSmmuFaultsLocked(void) {
    if (!gVpuRt || !gVpuRt->smmuProgrammed || !gVpuRt->cmdqDom.hw_programmed) return;
    const Tb376fcIpc2MmioOps *ipcMmio = tb376fc_ipc2_get_mmio_ops();
    if (!ipcMmio || gVpuRt->cmdqDom.hw_page_size_cached < TB376FC_IPC2_SMMU_PAGE_SIZE) return;
    const uint64_t cbBase = TB376FC_IPC2_SMMU_APPS_BASE +
        (static_cast<uint64_t>(gVpuRt->cmdqDom.global_pages_cached) + gVpuRt->cmdqDom.bank) *
        gVpuRt->cmdqDom.hw_page_size_cached;
    if (ipcMmio->write32) {
        (void)ipcMmio->write32(ipcMmio->ctx, cbBase + TB376FC_IPC2_SMMU_CB_FSR, UINT32_C(0xffffffff));
    }
    xnuCacheClean(nullptr, gVpuRt->cmdqDom.pool_virt, gVpuRt->cmdqDom.pool_phys, gVpuRt->cmdqDom.pool_bytes);
    (void)tb376fc_ipc2_smmu_tlb_sync(ipcMmio, &gVpuRt->cmdqDom);
}

static void logVpuSmmuFaultsLocked(void) {
    if (!gVpuRt || !gVpuRt->smmuProgrammed) return;
    const Tb376fcIpc2MmioOps *ipcMmio = tb376fc_ipc2_get_mmio_ops();
    if (!ipcMmio) return;
    uint32_t sgfsr = 0u, fsr12 = 0u, fsynr0 = 0u, fsynr1 = 0u, frsynra = 0u;
    uint64_t far12 = 0ull;
    (void)tb376fc_ipc2_smmu_check_faults_ro(ipcMmio, gVpuRt->cmdqDom.bank, gVpuRt->cmdqDom.global_pages_cached,
                                            gVpuRt->cmdqDom.hw_page_size_cached, &sgfsr, &fsr12, &far12);
    if ((fsr12 & TB376FC_VPU_SMMU_CB_FSR_FAULT_MASK) != 0u) {
        gVpuRt->ctrl.smmu_faults += 1u;
        tb376fc_iris_vpu_smmu_faults = gVpuRt->ctrl.smmu_faults;
        if (ipcMmio->read32 && gVpuRt->cmdqDom.hw_page_size_cached >= TB376FC_IPC2_SMMU_PAGE_SIZE) {
            const uint64_t cbBase = TB376FC_IPC2_SMMU_APPS_BASE +
                (static_cast<uint64_t>(gVpuRt->cmdqDom.global_pages_cached) + gVpuRt->cmdqDom.bank) *
                gVpuRt->cmdqDom.hw_page_size_cached;
            (void)ipcMmio->read32(ipcMmio->ctx, cbBase + TB376FC_IPC2_SMMU_CB_FSYNR0, &fsynr0);
            (void)ipcMmio->read32(ipcMmio->ctx, cbBase + UINT64_C(0x06c), &fsynr1);
            const uint64_t gr1Base = TB376FC_IPC2_SMMU_APPS_BASE + gVpuRt->cmdqDom.hw_page_size_cached;
            (void)ipcMmio->read32(ipcMmio->ctx, gr1Base + UINT64_C(0x400) + 4ull * gVpuRt->cmdqDom.bank, &frsynra);
        }
    }
    IOLog("[tb376fc-vpu] smmu_faults sgfsr=0x%x fsr12=0x%x far=0x%llx synr=(0x%x,0x%x) sid=0x%x\n",
          static_cast<unsigned>(sgfsr), static_cast<unsigned>(fsr12),
          static_cast<unsigned long long>(far12),
          static_cast<unsigned>(fsynr0), static_cast<unsigned>(fsynr1),
          static_cast<unsigned>(frsynra & UINT32_C(0xffff)));
}

static void logVpuDbgQueueBoundedLocked(void) {
    if (!gVpuRt || !gVpuRt->ctrl.rings.initialized) return;
    for (uint32_t n = 0u; n < 4u; ++n) {
        uint32_t got = 0u;
        if (tb376fc_iris_vpu_hfi_queue_pop(
                &gVpuRt->ctrl.rings, TB376FC_VPU_HFI_QID_DBGQ,
                gVpuRt->diagDbgPkt, static_cast<uint32_t>(sizeof(gVpuRt->diagDbgPkt)),
                &got, &gVpuRt->ctrl.mmio) != TB376FC_VPU_OK) {
            break;
        }
        char txt[65];
        uint32_t outIdx = 0u;
        const uint32_t start = (got > 64u) ? 64u : 0u;
        for (uint32_t i = start; i < got && outIdx < 64u; ++i) {
            const uint8_t ch = gVpuRt->diagDbgPkt[i];
            if (ch >= 32u && ch <= 126u) {
                txt[outIdx++] = static_cast<char>(ch);
            } else if (outIdx > 0u && txt[outIdx - 1u] != ' ') {
                txt[outIdx++] = ' ';
            }
        }
        while (outIdx > 0u && txt[outIdx - 1u] == ' ') --outIdx;
        txt[outIdx] = '\0';
        if (outIdx > 0u) {
            IOLog("[tb376fc-vpu] dbgq[%u]=\"%s\"\n", static_cast<unsigned>(n), txt);
        }
    }
}

static int ensureFwBufLocked(void) {
    if (!gVpuRt) return TB376FC_VPU_ERR_STATE;
    if (!gVpuRt->fwBufDesc) {
        gVpuRt->fwBufDesc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
            kernel_task, static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous),
            TB376FC_VPU_FW_MAX_BYTES, 0x0000000fffff0000ULL);
    }
    return gVpuRt->fwBufDesc ? TB376FC_VPU_OK : TB376FC_VPU_ERR_NOMEM;
}

static int tryStageFwFromUfs(void) {
    if (!gVpuRt || tb376fc_ufs_fw_ready() == 0) return TB376FC_VPU_ERR_NO_FW;
    const char *cands[3] = {"vpu30_2v.mbn", "firmware/vpu30_2v.mbn", "vendor/firmware/vpu30_2v.mbn"};
    for (uint32_t i = 0u; i < 3u; ++i) {
        size_t sz = 0u;
        if (tb376fc_ufs_fw_read(cands[i], nullptr, 0u, &sz) == 0 && sz > 52u && sz <= TB376FC_VPU_FW_MAX_BYTES) {
            if (ensureFwBufLocked() != TB376FC_VPU_OK) return TB376FC_VPU_ERR_NOMEM;
            size_t got = 0u;
            if (tb376fc_ufs_fw_read(cands[i], gVpuRt->fwBufDesc->getBytesNoCopy(), TB376FC_VPU_FW_MAX_BYTES, &got) == 0 && got == sz) {
                gVpuRt->stagedFwBytes = static_cast<uint32_t>(got);
                gVpuRt->ufsFwAvail = true;
                return TB376FC_VPU_OK;
            }
        }
    }
    return TB376FC_VPU_ERR_NO_FW;
}

static int tryStageFwFromNgpuPath(bool waitForUnpack) {
    if (!gVpuRt) return TB376FC_VPU_ERR_STATE;
    static const char kNgpuFwPath[] = "/private/var/ngpu/usr/local/share/vpu30_2v.mbn";
    vfs_context_t ctx = vfs_context_kernel();
    if (!ctx) return TB376FC_VPU_ERR_NO_FW;
    vnode_t vp = nullptr;
    const uint32_t maxTries = waitForUnpack ? 30u : 1u;
    for (uint32_t t = 0u; t < maxTries; ++t) {
        if (vnode_open(kNgpuFwPath, kVfsFread | kVfsONofollow, 0, 0, &vp, ctx) == 0 && vp) {
            break;
        }
        vp = nullptr;
        if (t + 1u < maxTries) IOSleep(500u);
    }
    if (!vp) return TB376FC_VPU_ERR_NO_FW;
    if (ensureFwBufLocked() != TB376FC_VPU_OK) {
        (void)vnode_close(vp, kVfsFread, ctx);
        return TB376FC_VPU_ERR_NOMEM;
    }
    char *dst = static_cast<char *>(gVpuRt->fwBufDesc->getBytesNoCopy());
    kauth_cred_t cred = vfs_context_ucred(ctx);
    uint32_t total = 0u;
    while (total < TB376FC_VPU_FW_MAX_BYTES) {
        const uint32_t rem = TB376FC_VPU_FW_MAX_BYTES - total;
        const int want = static_cast<int>((rem > 65536u) ? 65536u : rem);
        int resid = want;
        int err = vn_rdwr(kVfsUioRead, vp, dst + total, want, static_cast<int64_t>(total),
                          kVfsUioSysspace, kVfsIoNoauth, cred, &resid, nullptr);
        if (err != 0) { total = 0u; break; }
        const uint32_t got = static_cast<uint32_t>(want - resid);
        total += got;
        if (got < static_cast<uint32_t>(want)) break;
    }
    (void)vnode_close(vp, kVfsFread, ctx);
    if (total <= 52u) return TB376FC_VPU_ERR_NO_FW;
    gVpuRt->stagedFwBytes = total;
    gVpuRt->ufsFwAvail = true;
    return TB376FC_VPU_OK;
}

static inline uint32_t vpuRscRd(vm_offset_t base, uint32_t off) {
    const uint32_t v = *reinterpret_cast<const volatile uint32_t *>(base + off);
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}

static inline void vpuRscWr(vm_offset_t base, uint32_t off, uint32_t v) {
    __asm__ volatile("dsb st" ::: "memory");
    *reinterpret_cast<volatile uint32_t *>(base + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

static bool vpuRscWaitEq(vm_offset_t base, uint32_t off, uint32_t exp, uint32_t tries) {
    for (uint32_t i = 0u; i < tries; ++i) {
        if (vpuRscRd(base, off) == exp) return true;
        IODelay(1u);
    }
    return false;
}

static void vpuRscRestoreIrqBit(vm_offset_t rscVa, uint32_t tcsMask, uint32_t origBit) {
    const uint32_t cur = vpuRscRd(rscVa, 0x0d00u);
    vpuRscWr(rscVa, 0x0d00u, (origBit != 0u) ? (cur | tcsMask) : (cur & ~tcsMask));
}

static bool voteVpuRpmhRailsLocked(void) {
    if (!gVpuRt) return false;
    if (!gVpuRt->rscVa) gVpuRt->rscVa = ml_io_map(0x17a20000ull, 0x10000u);
    const vm_offset_t rscVa = gVpuRt->rscVa;
    if (!rscVa) return false;

    if (tb376fc_rpmh_drv2_lock) tb376fc_rpmh_drv2_lock();

    bool done = false;
    const uint32_t rscId = vpuRscRd(rscVa, 0x000u);
    if (rscId == 0u || rscId == 0xffffffffu) {
        if (tb376fc_rpmh_drv2_unlock) tb376fc_rpmh_drv2_unlock();
        return false;
    }
    const bool v3 = (((rscId >> 16) & 0xffu) > 2u);
    const uint32_t cmdStride  = v3 ? 0x18u : 0x14u;
    const uint32_t waitOff    = v3 ? 0x20u : 0x10u;
    const uint32_t ctrlOff    = v3 ? 0x24u : 0x14u;
    const uint32_t statOff    = v3 ? 0x28u : 0x18u;
    const uint32_t cmdEnOff   = v3 ? 0x2cu : 0x1cu;
    const uint32_t msgIdOff   = v3 ? 0x34u : 0x30u;
    const uint32_t addrOff    = v3 ? 0x38u : 0x34u;
    const uint32_t dataOff    = v3 ? 0x3cu : 0x38u;
    const uint32_t cmdStatOff = v3 ? 0x40u : 0x3cu;
    /* Vote mmcx.lvl=6 (NOM_L1 0x140), mxc.lvl=8 (NOM_L1 0x140), BCM MM0=0x60004001 */
    const uint32_t addrs[3] = { 0x30080u, 0x300a0u, 0x50028u };
    const uint32_t datas[3] = { 6u,       8u,       0x60004001u };
    const uint32_t candTcs[4] = { 4u, 3u, 1u, 0u };
    uint32_t chosen = 0xffffffffu;
    for (uint32_t tries = 0u; tries < 200u && chosen == 0xffffffffu; ++tries) {
        const bool requireTriggerClear = (tries < 100u);
        for (uint32_t k = 0u; k < 4u; ++k) {
            const uint32_t slotOff = 0x0d00u + candTcs[k] * 0x02a0u;
            if ((vpuRscRd(rscVa, slotOff + statOff) & 1u) != 0u) {
                if (!requireTriggerClear || (vpuRscRd(rscVa, slotOff + ctrlOff) & (1u << 24)) == 0u) {
                    chosen = candTcs[k];
                    break;
                }
            }
        }
        if (chosen == 0xffffffffu) IODelay(10u);
    }
    if (chosen == 0xffffffffu) {
        if (tb376fc_rpmh_drv2_unlock) tb376fc_rpmh_drv2_unlock();
        return false;
    }
    const uint32_t tcsOff = 0x0d00u + chosen * 0x02a0u;
    const uint32_t tcsMask = 1u << chosen;
    vpuRscWr(rscVa, tcsOff + cmdEnOff, 0u);
    if (!vpuRscWaitEq(rscVa, tcsOff + cmdEnOff, 0u, 50000u)) {
        if (tb376fc_rpmh_drv2_unlock) tb376fc_rpmh_drv2_unlock();
        return false;
    }
    vpuRscWr(rscVa, tcsOff + waitOff, 0u);
    if (!vpuRscWaitEq(rscVa, tcsOff + waitOff, 0u, 50000u)) {
        if (tb376fc_rpmh_drv2_unlock) tb376fc_rpmh_drv2_unlock();
        return false;
    }
    const uint32_t origIrqBit = vpuRscRd(rscVa, 0x0d00u) & tcsMask;
    vpuRscWr(rscVa, 0x0d00u, vpuRscRd(rscVa, 0x0d00u) & ~tcsMask);
    vpuRscWr(rscVa, 0x0d08u, tcsMask);
    for (uint32_t i = 0u; i < 3u; ++i) {
        const uint32_t cOff = tcsOff + i * cmdStride;
        vpuRscWr(rscVa, cOff + msgIdOff, 0x00010108u);
        vpuRscWr(rscVa, cOff + addrOff, addrs[i]);
        vpuRscWr(rscVa, cOff + dataOff, datas[i]);
    }
    vpuRscWr(rscVa, tcsOff + waitOff, 0x7u);
    vpuRscWr(rscVa, tcsOff + cmdEnOff, 0x7u);
    const uint32_t ctrlOrig = vpuRscRd(rscVa, tcsOff + ctrlOff);
    vpuRscWr(rscVa, tcsOff + ctrlOff, ctrlOrig & ~(1u << 24));
    (void)vpuRscWaitEq(rscVa, tcsOff + ctrlOff, ctrlOrig & ~(1u << 24), 50000u);
    vpuRscWr(rscVa, tcsOff + ctrlOff, ctrlOrig & ~((1u << 24) | (1u << 16)));
    (void)vpuRscWaitEq(rscVa, tcsOff + ctrlOff, ctrlOrig & ~((1u << 24) | (1u << 16)), 50000u);
    vpuRscWr(rscVa, tcsOff + ctrlOff, (1u << 16));
    (void)vpuRscWaitEq(rscVa, tcsOff + ctrlOff, (1u << 16), 50000u);
    vpuRscWr(rscVa, tcsOff + ctrlOff, (1u << 16) | (1u << 24));

    /* Oryon-safe DRV2 sequence: wait 20 us after TRIGGER+DSB before first status poll. */
    IODelay(20u);

    for (uint32_t i = 0u; i < 10000u; ++i) {
        const uint32_t st = vpuRscRd(rscVa, tcsOff + statOff);
        if ((st & 1u) != 0u) {
            const uint32_t irqSt = vpuRscRd(rscVa, 0x0d04u);
            bool anyPending = false;
            uint32_t complCnt = 0u;
            for (uint32_t c = 0u; c < 3u; ++c) {
                const uint32_t cst = vpuRscRd(rscVa, tcsOff + c * cmdStride + cmdStatOff);
                if ((cst & ((1u << 8) | (1u << 16))) == (1u << 8)) {
                    anyPending = true;
                    break;
                }
                if ((cst & (1u << 16)) != 0u) {
                    complCnt += 1u;
                }
            }
            const bool positiveDone = ((irqSt & tcsMask) != 0u) || (complCnt == 3u);
            if (!anyPending && (positiveDone || i >= 50u)) {
                IODelay(5u);
                if ((vpuRscRd(rscVa, tcsOff + statOff) & 1u) != 0u) {
                    done = true;
                    break;
                }
            }
        }
        IODelay(10u);
    }
    if (done) {
        const uint32_t curCtrl = vpuRscRd(rscVa, tcsOff + ctrlOff);
        const uint32_t tdTrig = curCtrl & ~(1u << 24);
        const uint32_t tdBoth = curCtrl & ~((1u << 24) | (1u << 16));
        vpuRscWr(rscVa, tcsOff + ctrlOff, tdTrig);
        (void)vpuRscWaitEq(rscVa, tcsOff + ctrlOff, tdTrig, 2000u);
        vpuRscWr(rscVa, tcsOff + ctrlOff, tdBoth);
        (void)vpuRscWaitEq(rscVa, tcsOff + ctrlOff, tdBoth, 2000u);
        vpuRscWr(rscVa, tcsOff + cmdEnOff, 0u);
        (void)vpuRscWaitEq(rscVa, tcsOff + cmdEnOff, 0u, 2000u);
        vpuRscWr(rscVa, tcsOff + waitOff, 0u);
        (void)vpuRscWaitEq(rscVa, tcsOff + waitOff, 0u, 2000u);
    }
    vpuRscWr(rscVa, 0x0d08u, tcsMask);
    vpuRscRestoreIrqBit(rscVa, tcsMask, origIrqBit);
    if (tb376fc_rpmh_drv2_unlock) tb376fc_rpmh_drv2_unlock();
    return done;
}

static uint32_t countActiveSessionsLocked(void) {
    if (!gVpuRt) return 0u;
    uint32_t n = 0u;
    for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
        if (gVpuRt->ctrl.sessions[i].active) ++n;
    }
    return n;
}

static void releaseDpbPoolEntryLocked(VpuDpbPool *pool) {
    if (!gVpuRt || !pool || !pool->inUse) return;
    const Tb376fcIpc2MmioOps *ipcMmio = tb376fc_ipc2_get_mmio_ops();
    for (uint32_t d = 0u; d < pool->slotCount && d < TB376FC_VPU_DPB_MAX_SLOTS; ++d) {
        if (pool->iovas[d] != 0ull) {
            if (gVpuRt->smmuProgrammed && ipcMmio && gVpuRt->cmdqDom.hw_programmed) {
                (void)tb376fc_ipc2_smmu_unmap_range(&gVpuRt->cmdqDom, ipcMmio, pool->iovas[d], pool->slotBytes);
            }
            (void)tb376fc_iris_vpu_smmu_unmap(&gVpuRt->ctrl.smmu_pixel, pool->iovas[d], pool->slotBytes);
            pool->iovas[d] = 0ull;
        }
        if (pool->descs[d]) {
            (void)pool->descs[d]->complete();
            pool->descs[d]->release();
            pool->descs[d] = nullptr;
        }
    }
    vpuZero(pool, sizeof(*pool));
}

static void releaseAllDpbLocked(void) {
    if (!gVpuRt) return;
    for (uint32_t i = 0u; i < kVpuMaxDpbPools; ++i) {
        releaseDpbPoolEntryLocked(&gVpuRt->dpbPools[i]);
    }
}

static int xnuVpuAcquireDpb(
    void *, uint32_t sessionId, uint32_t slotCount, uint32_t slotBytes, Tb376fcVpuDpbSlot *outSlots) {
    if (!gVpuRt || !gVpuRt->smmuProgrammed || !outSlots || slotCount == 0u ||
        slotCount > TB376FC_VPU_DPB_MAX_SLOTS || slotBytes < TB376FC_VPU_DPB_MIN_SLOT_BYTES ||
        slotBytes > TB376FC_VPU_DPB_MAX_SLOT_BYTES || (slotBytes & 0xfffu) != 0u) {
        return TB376FC_VPU_ERR_ARG;
    }
    const Tb376fcIpc2MmioOps *ipcMmio = tb376fc_ipc2_get_mmio_ops();
    if (!ipcMmio || !gVpuRt->cmdqDom.hw_programmed) return TB376FC_VPU_ERR_SMMU;

    VpuDpbPool *pool = nullptr;
    for (uint32_t i = 0u; i < kVpuMaxDpbPools; ++i) {
        if (!gVpuRt->dpbPools[i].inUse) {
            pool = &gVpuRt->dpbPools[i];
            break;
        }
    }
    if (!pool) return TB376FC_VPU_ERR_NOMEM;
    vpuZero(pool, sizeof(*pool));
    pool->inUse = true;
    pool->sessionId = sessionId;
    gVpuRt->nextDpbGen += 1u;
    if (gVpuRt->nextDpbGen == 0u) gVpuRt->nextDpbGen = 1u;
    pool->generation = gVpuRt->nextDpbGen;
    pool->slotCount = slotCount;
    pool->slotBytes = slotBytes;

    /* Non-contiguous 4 KiB wired SG pages (avoids XNU kmem_alloc_contig on 4 KiB page_size);
     * mapDescSgToCmdqDomLocked() validates every 4 KiB physical segment against forbidden/36-bit bounds. */
    const IOOptionBits sgOpts =
        static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryMapperNone);
    for (uint32_t d = 0u; d < slotCount; ++d) {
        IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::withOptions(
            sgOpts, static_cast<vm_size_t>(slotBytes), 4096u);
        if (!desc) {
            releaseDpbPoolEntryLocked(pool);
            return TB376FC_VPU_ERR_NOMEM;
        }
        if (desc->prepare() != kIOReturnSuccess) {
            desc->release();
            releaseDpbPoolEntryLocked(pool);
            return TB376FC_VPU_ERR_NOMEM;
        }
        pool->descs[d] = desc;
        void *va = desc->getBytesNoCopy();
        IOByteCount segLen = 0u;
        const addr64_t seg0Pa = desc->getPhysicalSegment(0u, &segLen, kIOMemoryMapperNone);
        if (!va || !seg0Pa || (seg0Pa & 0xfffu) != 0ull) {
            releaseDpbPoolEntryLocked(pool);
            return TB376FC_VPU_ERR_NOMEM;
        }
        vpuZero(va, slotBytes);
        xnuCacheClean(nullptr, va, 0ull, slotBytes);

        uint64_t iova = 0ull;
        const uint64_t dpbTokPa = sgSmmuTokenPa(static_cast<uint64_t>(seg0Pa), slotBytes);
        if (tb376fc_iris_vpu_smmu_map(
                &gVpuRt->ctrl.smmu_pixel, dpbTokPa, slotBytes, 1u, &iova) != TB376FC_VPU_OK) {
            releaseDpbPoolEntryLocked(pool);
            return TB376FC_VPU_ERR_SMMU;
        }
        if (mapDescSgToCmdqDomLocked(desc, iova, slotBytes, TB376FC_IPC2_SMMU_PERM_RW) != TB376FC_VPU_OK) {
            (void)tb376fc_iris_vpu_smmu_unmap(&gVpuRt->ctrl.smmu_pixel, iova, slotBytes);
            releaseDpbPoolEntryLocked(pool);
            return TB376FC_VPU_ERR_SMMU;
        }
        pool->iovas[d] = iova;
        outSlots[d].iova = iova;
        outSlots[d].bytes = slotBytes;
        outSlots[d].reserved = 0u;
    }
    xnuCacheClean(nullptr, gVpuRt->cmdqDom.pool_virt, gVpuRt->cmdqDom.pool_phys, gVpuRt->cmdqDom.pool_bytes);
    if (tb376fc_ipc2_smmu_tlb_sync(ipcMmio, &gVpuRt->cmdqDom) != TB376FC_IPC2_OK) {
        releaseDpbPoolEntryLocked(pool);
        return TB376FC_VPU_ERR_SMMU;
    }
    return TB376FC_VPU_OK;
}

static void xnuVpuReleaseDpb(void *, uint32_t sessionId) {
    if (!gVpuRt) return;
    for (uint32_t i = 0u; i < kVpuMaxDpbPools; ++i) {
        if (gVpuRt->dpbPools[i].inUse && gVpuRt->dpbPools[i].sessionId == sessionId) {
            releaseDpbPoolEntryLocked(&gVpuRt->dpbPools[i]);
        }
    }
}

static void xnuVpuReleaseSupersededDpb(void *, uint32_t sessionId) {
    if (!gVpuRt) return;
    uint32_t newestGen = 0u;
    for (uint32_t i = 0u; i < kVpuMaxDpbPools; ++i) {
        if (gVpuRt->dpbPools[i].inUse && gVpuRt->dpbPools[i].sessionId == sessionId &&
            gVpuRt->dpbPools[i].generation > newestGen) {
            newestGen = gVpuRt->dpbPools[i].generation;
        }
    }
    if (newestGen == 0u) return;
    bool releasedAny = false;
    for (uint32_t i = 0u; i < kVpuMaxDpbPools; ++i) {
        if (gVpuRt->dpbPools[i].inUse && gVpuRt->dpbPools[i].sessionId == sessionId &&
            gVpuRt->dpbPools[i].generation < newestGen) {
            releaseDpbPoolEntryLocked(&gVpuRt->dpbPools[i]);
            releasedAny = true;
        }
    }
    if (releasedAny) {
        const Tb376fcIpc2MmioOps *ipcMmio = tb376fc_ipc2_get_mmio_ops();
        if (gVpuRt->smmuProgrammed && ipcMmio && gVpuRt->cmdqDom.hw_programmed) {
            xnuCacheClean(nullptr, gVpuRt->cmdqDom.pool_virt, gVpuRt->cmdqDom.pool_phys, gVpuRt->cmdqDom.pool_bytes);
            (void)tb376fc_ipc2_smmu_tlb_sync(ipcMmio, &gVpuRt->cmdqDom);
        }
    }
}

static void releaseScratchPoolEntryLocked(VpuScratchPool *pool) {
    if (!gVpuRt || !pool || !pool->inUse) return;
    const Tb376fcIpc2MmioOps *ipcMmio = tb376fc_ipc2_get_mmio_ops();
    if (pool->iova != 0ull) {
        if (gVpuRt->smmuProgrammed && ipcMmio && gVpuRt->cmdqDom.hw_programmed) {
            (void)tb376fc_ipc2_smmu_unmap_range(&gVpuRt->cmdqDom, ipcMmio, pool->iova, pool->bytes);
        }
        (void)tb376fc_iris_vpu_smmu_unmap(&gVpuRt->ctrl.smmu_cmdq, pool->iova, pool->bytes);
        pool->iova = 0ull;
    }
    if (pool->desc) {
        (void)pool->desc->complete();
        pool->desc->release();
        pool->desc = nullptr;
    }
    vpuZero(pool, sizeof(*pool));
}

static void releaseAllScratchLocked(void) {
    if (!gVpuRt) return;
    for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
        releaseScratchPoolEntryLocked(&gVpuRt->scratchPools[i]);
    }
    tb376fc_iris_vpu_ctrl_unmap_scratch(&gVpuRt->ctrl);
}

static int xnuVpuAcquireScratch(void *, uint32_t sessionId, uint32_t scratchBytes, uint64_t *outIova) {
    if (!gVpuRt || !gVpuRt->smmuProgrammed || !outIova || scratchBytes == 0u ||
        scratchBytes > TB376FC_VPU_SCRATCH_MAX_BYTES || (scratchBytes & 0xfffu) != 0u) {
        return TB376FC_VPU_ERR_ARG;
    }
    *outIova = 0ull;
    const Tb376fcIpc2MmioOps *ipcMmio = tb376fc_ipc2_get_mmio_ops();
    if (!ipcMmio || !gVpuRt->cmdqDom.hw_programmed) return TB376FC_VPU_ERR_SMMU;

    VpuScratchPool *pool = nullptr;
    for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
        if (!gVpuRt->scratchPools[i].inUse) {
            pool = &gVpuRt->scratchPools[i];
            break;
        }
    }
    if (!pool) return TB376FC_VPU_ERR_NOMEM;

    /* Non-contiguous 4 KiB wired SG pages (avoids XNU kmem_alloc_contig for 10 MiB scratch);
     * mapDescSgToCmdqDomLocked() validates every physical segment against forbidden/36-bit bounds. */
    const IOOptionBits sgOpts =
        static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryMapperNone);
    IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::withOptions(
        sgOpts, static_cast<vm_size_t>(scratchBytes), 4096u);
    if (!desc) {
        IOLog("[tb376fc-vpu] scratch_alloc(%u) sid=%u FAILED\n",
              static_cast<unsigned>(scratchBytes), static_cast<unsigned>(sessionId));
        return TB376FC_VPU_ERR_NOMEM;
    }
    if (desc->prepare() != kIOReturnSuccess) {
        desc->release();
        return TB376FC_VPU_ERR_NOMEM;
    }
    void *va = desc->getBytesNoCopy();
    IOByteCount segLen = 0u;
    const addr64_t seg0Pa = desc->getPhysicalSegment(0u, &segLen, kIOMemoryMapperNone);
    if (!va || !seg0Pa || (seg0Pa & 0xfffu) != 0ull) {
        (void)desc->complete();
        desc->release();
        return TB376FC_VPU_ERR_NOMEM;
    }
    vpuZero(va, scratchBytes);
    xnuCacheClean(nullptr, va, 0ull, scratchBytes);

    uint64_t iova = 0ull;
    const uint64_t scTokPa = sgSmmuTokenPa(static_cast<uint64_t>(seg0Pa), scratchBytes);
    if (tb376fc_iris_vpu_smmu_map(
            &gVpuRt->ctrl.smmu_cmdq, scTokPa, scratchBytes, 1u, &iova) != TB376FC_VPU_OK) {
        (void)desc->complete();
        desc->release();
        return TB376FC_VPU_ERR_SMMU;
    }
    if (mapDescSgToCmdqDomLocked(desc, iova, scratchBytes, TB376FC_IPC2_SMMU_PERM_RW) != TB376FC_VPU_OK) {
        (void)tb376fc_iris_vpu_smmu_unmap(&gVpuRt->ctrl.smmu_cmdq, iova, scratchBytes);
        (void)desc->complete();
        desc->release();
        return TB376FC_VPU_ERR_SMMU;
    }
    xnuCacheClean(nullptr, gVpuRt->cmdqDom.pool_virt, gVpuRt->cmdqDom.pool_phys, gVpuRt->cmdqDom.pool_bytes);
    if (tb376fc_ipc2_smmu_tlb_sync(ipcMmio, &gVpuRt->cmdqDom) != TB376FC_IPC2_OK) {
        (void)tb376fc_ipc2_smmu_unmap_range(&gVpuRt->cmdqDom, ipcMmio, iova, scratchBytes);
        (void)tb376fc_iris_vpu_smmu_unmap(&gVpuRt->ctrl.smmu_cmdq, iova, scratchBytes);
        (void)desc->complete();
        desc->release();
        return TB376FC_VPU_ERR_SMMU;
    }
    pool->inUse = true;
    pool->sessionId = sessionId;
    pool->desc = desc;
    pool->iova = iova;
    pool->bytes = scratchBytes;
    *outIova = iova;
    return TB376FC_VPU_OK;
}

static void xnuVpuReleaseScratch(void *, uint32_t sessionId) {
    if (!gVpuRt) return;
    bool releasedAny = false;
    for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
        if (gVpuRt->scratchPools[i].inUse && gVpuRt->scratchPools[i].sessionId == sessionId) {
            releaseScratchPoolEntryLocked(&gVpuRt->scratchPools[i]);
            releasedAny = true;
        }
    }
    if (releasedAny) {
        const Tb376fcIpc2MmioOps *ipcMmio = tb376fc_ipc2_get_mmio_ops();
        if (gVpuRt->smmuProgrammed && ipcMmio && gVpuRt->cmdqDom.hw_programmed) {
            xnuCacheClean(nullptr, gVpuRt->cmdqDom.pool_virt, gVpuRt->cmdqDom.pool_phys, gVpuRt->cmdqDom.pool_bytes);
            (void)tb376fc_ipc2_smmu_tlb_sync(ipcMmio, &gVpuRt->cmdqDom);
        }
    }
}

__attribute__((noinline))
static void releaseIdleScratchLocked(void) {
    if (!gVpuRt) return;
    if (countActiveSessionsLocked() != 0u) {
        return;
    }
    releaseAllScratchLocked();
}

static void vpuReleaseOrphanDesc(void *, void *rawDesc) {
    auto *desc = static_cast<IOBufferMemoryDescriptor *>(rawDesc);
    if (!desc) return;
    (void)desc->complete();
    desc->release();
}

static void releaseOrphanDmasLocked(void) {
    if (!gVpuRt) return;
    const uint32_t drained = tb376fc_vpu_orphan_dma_drain(
        &gVpuRt->orphanDmas, vpuReleaseOrphanDesc, nullptr);
    if (drained > 0u) {
        IOLog("[tb376fc-vpu] drained %u quarantined client DMA buffer(s) post-quiesce\n",
              static_cast<unsigned>(drained));
    }
}

static void completeForceResetCleanupLocked(void) {
    if (!gVpuRt) return;
    releaseAllDpbLocked();
    releaseAllScratchLocked();
    releaseOrphanDmasLocked();
    gVpuRt->s2idleSkipCount = 0u;
    gVpuRt->idleFsm.active_sessions = 0u;
    tb376fc_vpu_idle_on_collapsed(&gVpuRt->idleFsm);
    __atomic_store_n(&tb376fc_vpu_idle_collapses, gVpuRt->idleFsm.collapse_count, __ATOMIC_RELEASE);
}

static void retryStaleSelftestSessionLocked(void) {
    if (!gVpuRt || !gVpuRt->ctrl.sys_inited) return;
    for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
        if (gVpuRt->ctrl.sessions[i].active && gVpuRt->ctrl.sessions[i].owner_client_id == 0u) {
            bool forceReset = false;
            (void)tb376fc_iris_vpu_ctrl_drain_destroy_session_ex(
                &gVpuRt->ctrl, gVpuRt->ctrl.sessions[i].session_id, &forceReset);
            if (forceReset) {
                completeForceResetCleanupLocked();
                return;
            }
        }
    }
}

/* Strictly opt-in via tb376fc-vpu-idle=1 (default 0 OFF). NEVER drops shared RPMh rails
 * (mxc.lvl 0x300a0 / mmcx.lvl 0x30080 / MM0 0x50028 / cx / mx)!
 * Fail-closed: if SYS_PC_PREP / PC_READY / WFI times out, skip collapse & keep VPU live. */
static void collapseIdleVpuLocked(const char *why) {
    if (!gVpuRt || !gVpuRt->ctrl.powered_on || gVpuRt->idleFsm.tier1_enabled == 0u) return;
    if (countActiveSessionsLocked() != 0u) return;
    Tb376fcVpuPcDiag pcDiag;
    vpuZero(&pcDiag, sizeof(pcDiag));
    const int rc = tb376fc_iris_vpu_ctrl_shutdown_diag(&gVpuRt->ctrl, &pcDiag);
    if (rc != TB376FC_VPU_OK) {
        IOLog("[tb376fc-vpu-a1] idle_collapse skip why=%s rc=%d st=%u cst=0x%x tz=0x%x rx=%u\n",
              why ? why : "idle", rc,
              static_cast<unsigned>(pcDiag.stage),
              static_cast<unsigned>(pcDiag.ctrl_status),
              static_cast<unsigned>(pcDiag.tz_cpu_status),
              static_cast<unsigned>(pcDiag.rx_drained));
        return;
    }
    releaseAllDpbLocked();
    releaseIdleScratchLocked();
    releaseOrphanDmasLocked();
    gVpuRt->s2idleSkipCount = 0u;
    tb376fc_vpu_idle_on_collapsed(&gVpuRt->idleFsm);
    __atomic_store_n(&tb376fc_vpu_idle_collapses, gVpuRt->idleFsm.collapse_count, __ATOMIC_RELEASE);
    IOLog("[tb376fc-vpu-a1] idle_collapse why=%s n=%u rx=%u\n",
          why ? why : "idle",
          static_cast<unsigned>(gVpuRt->idleFsm.collapse_count),
          static_cast<unsigned>(pcDiag.rx_drained));
}

static int bootStagedFwLocked(bool waitNgpu) {
    if (!gVpuRt) return TB376FC_VPU_ERR_STATE;
    if (gVpuRt->ctrl.sys_inited) return TB376FC_VPU_OK;
    if (gVpuRt->stagedFwBytes == 0u || !gVpuRt->fwBufDesc) {
        int urc = tryStageFwFromUfs();
        if (urc != TB376FC_VPU_OK) urc = tryStageFwFromNgpuPath(waitNgpu);
        IOLog("[tb376fc-vpu] fw_stage bytes=%u rc=%d\n", static_cast<unsigned>(gVpuRt->stagedFwBytes), urc);
        IOSleep(100u);
        if (urc != TB376FC_VPU_OK) return urc;
    }
    const IOOptionBits opts = static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous);
    if (!gVpuRt->metaBufDesc) {
        gVpuRt->metaBufDesc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task, opts, 65536u, 0x0000000fffff0000ULL);
    }
    if (!gVpuRt->ucBufDesc) {
        gVpuRt->ucBufDesc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task, opts, TB376FC_VPU_HFI_UC_REGION_BYTES, 0x0000000fffff0000ULL);
    }
    if (!gVpuRt->metaBufDesc || !gVpuRt->ucBufDesc) return TB376FC_VPU_ERR_NOMEM;
    if (!gVpuRt->carveoutVa) {
        gVpuRt->carveoutVa = ml_io_map(TB376FC_VPU_CARVEOUT_BASE, TB376FC_VPU_CARVEOUT_SIZE);
    }
    if (!gVpuRt->carveoutVa) return TB376FC_VPU_ERR_MMIO;

    const uint64_t metaPa = gVpuRt->metaBufDesc->getPhysicalAddress();
    const uint64_t ucPa = gVpuRt->ucBufDesc->getPhysicalAddress();
    int smmuRc = initAndProgramVpuSmmuLocked(ucPa, TB376FC_VPU_HFI_UC_REGION_BYTES);
    if (smmuRc != TB376FC_VPU_OK) return smmuRc;

    /* Release any stale DPB/scratch mappings from a prior boot/collapse before resetting SW IOVA cursors,
     * so re-wake never hits ALREADY_MAPPED in hardware CB12! */
    releaseAllDpbLocked();
    releaseAllScratchLocked();
    (void)tb376fc_iris_vpu_smmu_init(
        &gVpuRt->ctrl.smmu_cmdq, TB376FC_VPU_SID_NS_CMDQ, TB376FC_VPU_SMMU_BANK_NS_CMDQ,
        TB376FC_VPU_IOVA_START, TB376FC_VPU_IOVA_START + 0x20000000ull);
    (void)tb376fc_iris_vpu_smmu_init(
        &gVpuRt->ctrl.smmu_pixel, TB376FC_VPU_SID_NS_PIXEL, TB376FC_VPU_SMMU_BANK_NS_PIXEL,
        TB376FC_VPU_IOVA_START + 0x20000000ull, TB376FC_VPU_IOVA_END);
    gVpuRt->ctrl.scratch_iova = 0ull;
    gVpuRt->ctrl.dpb_iova = 0ull;
    clearVpuSmmuFaultsLocked();

    gVpuRt->ctrl.mmio.allow_writes = true;
    gVpuRt->ctrl.smc.allow_mutating = true;
    const bool rpmhOk = voteVpuRpmhRailsLocked();
    IOLog("[tb376fc-vpu] boot_fw start fw=%u rpmh=%u uc_pa=0x%llx\n",
          static_cast<unsigned>(gVpuRt->stagedFwBytes), rpmhOk ? 1u : 0u,
          static_cast<unsigned long long>(ucPa));
    IOSleep(100u);
    int brc = tb376fc_iris_vpu_ctrl_boot_fw(
        &gVpuRt->ctrl, gVpuRt->fwBufDesc->getBytesNoCopy(), gVpuRt->stagedFwBytes,
        gVpuRt->metaBufDesc->getBytesNoCopy(), metaPa, 65536u,
        reinterpret_cast<void *>(gVpuRt->carveoutVa), TB376FC_VPU_CARVEOUT_BASE, TB376FC_VPU_CARVEOUT_SIZE,
        gVpuRt->ucBufDesc->getBytesNoCopy(), ucPa, TB376FC_VPU_HFI_UC_REGION_BYTES);
    if (brc == TB376FC_VPU_OK && gVpuRt->ctrl.sys_inited) {
        tb376fc_vpu_idle_on_fw_booted(&gVpuRt->idleFsm, 0ull);
        __atomic_store_n(&tb376fc_vpu_rewakes, gVpuRt->idleFsm.rewake_count, __ATOMIC_RELEASE);
    }
    uint32_t g0c = 0u, c0c = 0u, cb0c = 0u, g0 = 0u, c0 = 0u, cb0 = 0u, axi0 = 0u, pllM = 0u, pllU = 0u, rcg = 0u;
    (void)xnuMmioRead32(nullptr, TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0C_GDSCR, &g0c);
    (void)xnuMmioRead32(nullptr, TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0C_CFG_GDSCR, &c0c);
    (void)xnuMmioRead32(nullptr, TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0C_CBCR, &cb0c);
    (void)xnuMmioRead32(nullptr, TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0_GDSCR, &g0);
    (void)xnuMmioRead32(nullptr, TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0_CFG_GDSCR, &c0);
    (void)xnuMmioRead32(nullptr, TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0_CBCR, &cb0);
    (void)xnuMmioRead32(nullptr, TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_PLL0_BASE, &pllM);
    (void)xnuMmioRead32(nullptr, TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_PLL0_USER_CTL, &pllU);
    (void)xnuMmioRead32(nullptr, TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0_CFG_RCGR, &rcg);
    (void)xnuMmioRead32(nullptr, TB376FC_VPU_GCC_BASE + TB376FC_VPU_GCC_VIDEO_AXI0_CBCR, &axi0);
    IOLog("[tb376fc-vpu] boot_fw done rc=%d pwr=%u fw=%u sys=%u hw=0x%x\n",
          brc, gVpuRt->ctrl.powered_on ? 1u : 0u, gVpuRt->ctrl.fw_booted ? 1u : 0u,
          gVpuRt->ctrl.sys_inited ? 1u : 0u, static_cast<unsigned>(gVpuRt->ctrl.hw_version));
    IOLog("[tb376fc-vpu] vcc 0c=(%x,%x,%x) 0=(%x,%x,%x) pll=(%x,%x,%x) axi0=%x\n",
          static_cast<unsigned>(g0c), static_cast<unsigned>(c0c), static_cast<unsigned>(cb0c),
          static_cast<unsigned>(g0), static_cast<unsigned>(c0), static_cast<unsigned>(cb0),
          static_cast<unsigned>(pllM), static_cast<unsigned>(pllU), static_cast<unsigned>(rcg),
          static_cast<unsigned>(axi0));
    if (brc != TB376FC_VPU_OK && gVpuRt->ctrl.powered_on) {
        uint32_t c0 = 0u, c1 = 0u, r58 = 0u, tzc = 0u, intr = 0u;
        (void)xnuMmioRead32(nullptr, TB376FC_VPU_VCODEC_BASE + TB376FC_VPU_REG_CPU_CS_SCIACMDARG0, &c0);
        (void)xnuMmioRead32(nullptr, TB376FC_VPU_VCODEC_BASE + TB376FC_VPU_REG_CPU_CS_SCIACMDARG1, &c1);
        (void)xnuMmioRead32(nullptr, TB376FC_VPU_VCODEC_BASE + 0x000a0058u, &r58);
        (void)xnuMmioRead32(nullptr, TB376FC_VPU_VCODEC_BASE + TB376FC_VPU_REG_WRAPPER_TZ_CPU_STATUS, &tzc);
        (void)xnuMmioRead32(nullptr, TB376FC_VPU_VCODEC_BASE + TB376FC_VPU_REG_WRAPPER_INTR_STATUS, &intr);
        char sfrTxt[49];
        sfrTxt[0] = '\0';
        uint8_t *sfrVa = static_cast<uint8_t *>(gVpuRt->ucBufDesc->getBytesNoCopy()) + (TB376FC_VPU_HFI_UC_REGION_BYTES - 4096u);
        xnuCacheClean(nullptr, sfrVa, ucPa + (TB376FC_VPU_HFI_UC_REGION_BYTES - 4096u), 4096u);
        uint32_t k = 0u;
        for (; k < 48u; ++k) {
            const uint8_t ch = sfrVa[4u + k];
            if (ch == 0u) break;
            sfrTxt[k] = (ch >= 32u && ch <= 126u) ? static_cast<char>(ch) : '.';
        }
        sfrTxt[k] = '\0';
        IOLog("[tb376fc-vpu] err c0=0x%x c1=0x%x r58=0x%x tz=0x%x intr=0x%x sfr=\"%s\"\n",
              static_cast<unsigned>(c0), static_cast<unsigned>(c1), static_cast<unsigned>(r58),
              static_cast<unsigned>(tzc), static_cast<unsigned>(intr), sfrTxt);
        if (gVpuRt->ctrl.rings.initialized && gVpuRt->ctrl.rings.base_va) {
            const uint8_t *qb = gVpuRt->ctrl.rings.base_va + gVpuRt->ctrl.rings.qhdr0_offset;
            xnuCacheClean(nullptr, gVpuRt->ctrl.rings.base_va, ucPa, 4096u);
            const Tb376fcVpuHfiQueueHeader *q0 = reinterpret_cast<const Tb376fcVpuHfiQueueHeader *>(qb);
            const Tb376fcVpuHfiQueueHeader *q1 = reinterpret_cast<const Tb376fcVpuHfiQueueHeader *>(qb + sizeof(Tb376fcVpuHfiQueueHeader));
            IOLog("[tb376fc-vpu] qhdr q0=(%u,%u) q1=(%u,%u)\n",
                  static_cast<unsigned>(q0->read_idx), static_cast<unsigned>(q0->write_idx),
                  static_cast<unsigned>(q1->read_idx), static_cast<unsigned>(q1->write_idx));
        }
    }
    logVpuSmmuFaultsLocked();
    return brc;
}

static void runVerifyMultiSessionDeferSelftestLocked(void) {
    if (!gVpuRt || !gVpuRt->ctrl.sys_inited) return;
    const IOOptionBits opts = static_cast<IOOptionBits>(kIODirectionInOut) |
                              static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous);
    IOBufferMemoryDescriptor *nalDma = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, opts, 65536u, 0x0000000fffff0000ULL);
    IOBufferMemoryDescriptor *outDmaA = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, opts, 131072u, 0x0000000fffff0000ULL);
    IOBufferMemoryDescriptor *outDmaB = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, opts, 131072u, 0x0000000fffff0000ULL);
    if (!nalDma || !outDmaA || !outDmaB) {
        if (nalDma) nalDma->release();
        if (outDmaA) outDmaA->release();
        if (outDmaB) outDmaB->release();
        return;
    }
    vpuZero(nalDma->getBytesNoCopy(), 65536u);
    vpuZero(outDmaA->getBytesNoCopy(), 131072u);
    vpuZero(outDmaB->getBytesNoCopy(), 131072u);
    vpuCopy(nalDma->getBytesNoCopy(), kVpuSelfTestH264Idr, sizeof(kVpuSelfTestH264Idr));

    Tb376fcVpuSessionConfig cfg;
    vpuZero(&cfg, sizeof(cfg));
    cfg.codec = TB376FC_VPU_CODEC_H264;
    cfg.width = 128u;
    cfg.height = 128u;
    cfg.color_format = TB376FC_VPU_COLOR_NV12_LINEAR;
    cfg.work_mode = TB376FC_VPU_WORK_MODE_2STAGE;

    Tb376fcVpuSessionInfo infoA, infoB;
    vpuZero(&infoA, sizeof(infoA));
    vpuZero(&infoB, sizeof(infoB));
    const int rcA = tb376fc_iris_vpu_ctrl_create_session(&gVpuRt->ctrl, 101u, &cfg, &infoA);
    const int rcB = (rcA == TB376FC_VPU_OK)
        ? tb376fc_iris_vpu_ctrl_create_session(&gVpuRt->ctrl, 102u, &cfg, &infoB)
        : TB376FC_VPU_ERR_STATE;
    if (rcA != TB376FC_VPU_OK || rcB != TB376FC_VPU_OK) {
        IOLog("[tb376fc-vpu] selftest defer_reset open_fail rcA=%d rcB=%d\n", rcA, rcB);
        if (rcA == TB376FC_VPU_OK) {
            bool fr = false;
            (void)tb376fc_iris_vpu_ctrl_drain_destroy_session_ex(&gVpuRt->ctrl, infoA.session_id, &fr);
            if (fr) completeForceResetCleanupLocked();
        }
        nalDma->release();
        outDmaA->release();
        outDmaB->release();
        return;
    }

    const uint32_t active2 = countActiveSessionsLocked();
    Tb376fcVpuDecodeResult resA, resB1, resB2;
    vpuZero(&resA, sizeof(resA));
    vpuZero(&resB1, sizeof(resB1));
    vpuZero(&resB2, sizeof(resB2));
    const int decA = tb376fc_iris_vpu_ctrl_decode_frame(
        &gVpuRt->ctrl, infoA.session_id,
        static_cast<const uint8_t *>(nalDma->getBytesNoCopy()), nalDma->getPhysicalAddress(),
        static_cast<uint32_t>(sizeof(kVpuSelfTestH264Idr)),
        static_cast<uint8_t *>(outDmaA->getBytesNoCopy()), outDmaA->getPhysicalAddress(),
        131072u, 1000ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME | TB376FC_VPU_HFI_BUF_FLAG_EOS, &resA);
    const uint32_t offA = (gVpuRt->ctrl.last_raw_offset < 131072u) ? gVpuRt->ctrl.last_raw_offset : 0u;
    const uint8_t yA = static_cast<const uint8_t *>(outDmaA->getBytesNoCopy())[offA];
    const int decB1 = tb376fc_iris_vpu_ctrl_decode_frame(
        &gVpuRt->ctrl, infoB.session_id,
        static_cast<const uint8_t *>(nalDma->getBytesNoCopy()), nalDma->getPhysicalAddress(),
        static_cast<uint32_t>(sizeof(kVpuSelfTestH264Idr)),
        static_cast<uint8_t *>(outDmaB->getBytesNoCopy()), outDmaB->getPhysicalAddress(),
        131072u, 2000ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME, &resB1);
    const uint32_t offB1 = (gVpuRt->ctrl.last_raw_offset < 131072u) ? gVpuRt->ctrl.last_raw_offset : 0u;
    const uint8_t yB1 = static_cast<const uint8_t *>(outDmaB->getBytesNoCopy())[offB1];

    /* Arm sidA as quiesce_dirty + orphaned while sidB is live (without wedging Xtensa),
     * confirm immediate reset is deferred, decode on sidB, then verify destroying sidB
     * automatically executes deferred force_reset() to active=0, fw=0, dma_quiesce_required=0. */
    Tb376fcVpuSession *slotA = nullptr;
    for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
        if (gVpuRt->ctrl.sessions[i].active && gVpuRt->ctrl.sessions[i].session_id == infoA.session_id) {
            slotA = &gVpuRt->ctrl.sessions[i];
            break;
        }
    }
    if (slotA) slotA->quiesce_dirty = true;
    gVpuRt->ctrl.dma_quiesce_required = true;
    const bool deferOk = !tb376fc_iris_vpu_ctrl_should_force_reset_on_quiesce(&gVpuRt->ctrl, 101u);
    if (slotA) {
        slotA->orphaned = true;
        slotA->started = false;
        slotA->owner_client_id = 0u;
    }
    IOLog("[tb376fc-vpu] selftest defer_reset sidA=%u sidB=%u active=%u defer=%u decA=%d decB1=%d y=(%u,%u)\n",
          static_cast<unsigned>(infoA.session_id), static_cast<unsigned>(infoB.session_id),
          static_cast<unsigned>(active2), deferOk ? 1u : 0u, decA, decB1,
          static_cast<unsigned>(yA), static_cast<unsigned>(yB1));

    if (resB1.bytes_written > 0ull) {
        vpuZero(outDmaB->getBytesNoCopy(), 131072u);
    }
    const int decB2 = tb376fc_iris_vpu_ctrl_decode_frame(
        &gVpuRt->ctrl, infoB.session_id,
        static_cast<const uint8_t *>(nalDma->getBytesNoCopy()), nalDma->getPhysicalAddress(),
        static_cast<uint32_t>(sizeof(kVpuSelfTestH264Idr)),
        static_cast<uint8_t *>(outDmaB->getBytesNoCopy()), outDmaB->getPhysicalAddress(),
        131072u, 3000ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME | TB376FC_VPU_HFI_BUF_FLAG_EOS, &resB2);
    const uint32_t offB2 = (gVpuRt->ctrl.last_raw_offset < 131072u) ? gVpuRt->ctrl.last_raw_offset : 0u;
    const uint8_t *pxB2 = static_cast<const uint8_t *>(outDmaB->getBytesNoCopy()) + offB2;
    const uint32_t uvOffB2 = (infoB.uv_offset + 1u < (131072u - offB2)) ? static_cast<uint32_t>(infoB.uv_offset) : 0u;
    const uint8_t yB2 = pxB2[0], uB2 = pxB2[uvOffB2], vB2 = pxB2[uvOffB2 + 1u];

    bool forceReset = false;
    const int escRc = tb376fc_iris_vpu_ctrl_drain_destroy_session_ex(
        &gVpuRt->ctrl, infoB.session_id, &forceReset);
    if (forceReset) {
        completeForceResetCleanupLocked();
    }
    IOLog("[tb376fc-vpu] selftest defer_reset_escalate rc=%d fr=%u active=%u fw=%u dq=%u decB2=%d y=%u uv=(%u,%u)\n",
          escRc, forceReset ? 1u : 0u, static_cast<unsigned>(countActiveSessionsLocked()),
          gVpuRt->ctrl.fw_booted ? 1u : 0u, gVpuRt->ctrl.dma_quiesce_required ? 1u : 0u,
          decB2, static_cast<unsigned>(yB2), static_cast<unsigned>(uB2), static_cast<unsigned>(vB2));

    /* Re-boot after deferred force_reset(), open sidC, decode 1 real IDR, and close cleanly
     * so post-selftest idle_collapse runs normally. */
    const int brc = gVpuRt->ctrl.sys_inited ? TB376FC_VPU_OK : bootStagedFwLocked(false);
    int decC = TB376FC_VPU_ERR_STATE;
    int drcC = TB376FC_VPU_ERR_STATE;
    uint32_t sidC = 0u;
    uint8_t yC = 0u, uC = 0u, vC = 0u;
    if (brc == TB376FC_VPU_OK && gVpuRt->ctrl.sys_inited) {
        Tb376fcVpuSessionInfo infoC;
        vpuZero(&infoC, sizeof(infoC));
        if (tb376fc_iris_vpu_ctrl_create_session(&gVpuRt->ctrl, 0u, &cfg, &infoC) == TB376FC_VPU_OK) {
            sidC = infoC.session_id;
            vpuZero(outDmaA->getBytesNoCopy(), 131072u);
            Tb376fcVpuDecodeResult resC;
            vpuZero(&resC, sizeof(resC));
            decC = tb376fc_iris_vpu_ctrl_decode_frame(
                &gVpuRt->ctrl, sidC,
                static_cast<const uint8_t *>(nalDma->getBytesNoCopy()), nalDma->getPhysicalAddress(),
                static_cast<uint32_t>(sizeof(kVpuSelfTestH264Idr)),
                static_cast<uint8_t *>(outDmaA->getBytesNoCopy()), outDmaA->getPhysicalAddress(),
                131072u, 4000ull, TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME | TB376FC_VPU_HFI_BUF_FLAG_EOS, &resC);
            const uint32_t offC = (gVpuRt->ctrl.last_raw_offset < 131072u) ? gVpuRt->ctrl.last_raw_offset : 0u;
            const uint8_t *pxC = static_cast<const uint8_t *>(outDmaA->getBytesNoCopy()) + offC;
            const uint32_t uvOffC = (infoC.uv_offset + 1u < (131072u - offC)) ? static_cast<uint32_t>(infoC.uv_offset) : 0u;
            yC = pxC[0]; uC = pxC[uvOffC]; vC = pxC[uvOffC + 1u];
            bool frC = false;
            drcC = tb376fc_iris_vpu_ctrl_drain_destroy_session_ex(&gVpuRt->ctrl, sidC, &frC);
            if (frC) completeForceResetCleanupLocked();
        }
    }
    IOLog("[tb376fc-vpu] selftest defer_reset_reboot brc=%d sidC=%u decC=%d drc=%d y=%u uv=(%u,%u) active=%u\n",
          brc, static_cast<unsigned>(sidC), decC, drcC,
          static_cast<unsigned>(yC), static_cast<unsigned>(uC), static_cast<unsigned>(vC),
          static_cast<unsigned>(countActiveSessionsLocked()));
    nalDma->release();
    outDmaA->release();
    outDmaB->release();
}

static void runSelfTestDecodeLocked(void) {
    if (!gVpuRt || !gVpuRt->ctrl.sys_inited) return;
    const IOOptionBits opts = static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous);
    Tb376fcVpuSessionConfig cfg;
    vpuZero(&cfg, sizeof(cfg));
    cfg.codec = TB376FC_VPU_CODEC_H264;
    cfg.width = 128u;
    cfg.height = 128u;
    cfg.color_format = TB376FC_VPU_COLOR_NV12_LINEAR;
    cfg.work_mode = TB376FC_VPU_WORK_MODE_2STAGE;
    Tb376fcVpuSessionInfo info;
    vpuZero(&info, sizeof(info));
    int rc = tb376fc_iris_vpu_ctrl_create_session(&gVpuRt->ctrl, 0u, &cfg, &info);
    if (rc != TB376FC_VPU_OK) {
        IOLog("[tb376fc-vpu] selftest create_session rc=%d st=%u rsp=(%x,%x,%u,%x,%u)\n",
              rc, static_cast<unsigned>(gVpuRt->ctrl.last_fail_step),
              static_cast<unsigned>(gVpuRt->ctrl.last_rsp_type),
              static_cast<unsigned>(gVpuRt->ctrl.last_rsp_flags),
              static_cast<unsigned>(gVpuRt->ctrl.last_rsp_port),
              static_cast<unsigned>(gVpuRt->ctrl.last_rsp_err),
              static_cast<unsigned>(gVpuRt->ctrl.last_rsp_pkts));
        releaseIdleScratchLocked();
        logVpuSmmuFaultsLocked();
        return;
    }
    IOLog("[tb376fc-vpu] selftest sess_ok sid=%u str=%u uv=%llu tot=%llu\n",
          static_cast<unsigned>(info.session_id), static_cast<unsigned>(info.y_stride),
          static_cast<unsigned long long>(info.uv_offset),
          static_cast<unsigned long long>(info.total_bytes));
    IOBufferMemoryDescriptor *nalDma = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task, opts, 65536u, 0x0000000fffff0000ULL);
    IOBufferMemoryDescriptor *outDma = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task, opts, 131072u, 0x0000000fffff0000ULL);
    if (nalDma && outDma) {
        vpuZero(nalDma->getBytesNoCopy(), 65536u);
        vpuZero(outDma->getBytesNoCopy(), 131072u);
        vpuCopy(nalDma->getBytesNoCopy(), kVpuSelfTestH264Idr, sizeof(kVpuSelfTestH264Idr));
        Tb376fcVpuDecodeResult res;
        vpuZero(&res, sizeof(res));
        rc = tb376fc_iris_vpu_ctrl_decode_frame(
            &gVpuRt->ctrl, info.session_id,
            static_cast<const uint8_t *>(nalDma->getBytesNoCopy()), nalDma->getPhysicalAddress(),
            static_cast<uint32_t>(sizeof(kVpuSelfTestH264Idr)),
            static_cast<uint8_t *>(outDma->getBytesNoCopy()), outDma->getPhysicalAddress(),
            131072u, 1000ull,
            TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME | TB376FC_VPU_HFI_BUF_FLAG_EOS, &res);
        const uint32_t rawOff = (gVpuRt->ctrl.last_raw_offset < 131072u) ? gVpuRt->ctrl.last_raw_offset : 0u;
        const uint8_t *px = static_cast<const uint8_t *>(outDma->getBytesNoCopy()) + rawOff;
        const uint32_t avail = 131072u - rawOff;
        uint32_t nz = 0u;
        const uint32_t chkLen = (info.total_bytes <= avail) ? static_cast<uint32_t>(info.total_bytes) : avail;
        for (uint32_t i = 0u; i < chkLen; ++i) {
            if (px[i] != 0u) ++nz;
        }
        const uint32_t uvOff = (info.uv_offset + 1u < avail) ? static_cast<uint32_t>(info.uv_offset) : 0u;
        IOLog("[tb376fc-vpu] selftest decode rc=%d bytes=%u off=%u fl=0x%x nz=%u y0=%u uv=(%u,%u) psc=%u m=%u rsp=(%x,%x,%x)\n",
              rc, static_cast<unsigned>(gVpuRt->ctrl.last_raw_bytes), static_cast<unsigned>(rawOff),
              static_cast<unsigned>(gVpuRt->ctrl.last_raw_flags), static_cast<unsigned>(nz),
              static_cast<unsigned>(px[0]), static_cast<unsigned>(px[uvOff]), static_cast<unsigned>(px[uvOff + 1u]),
              static_cast<unsigned>(res.psc_changed), static_cast<unsigned>(gVpuRt->ctrl.last_decode_msgs),
              static_cast<unsigned>(gVpuRt->ctrl.last_rsp_type),
              static_cast<unsigned>(gVpuRt->ctrl.last_rsp_flags),
              static_cast<unsigned>(gVpuRt->ctrl.last_rsp_err));
    }
    const int destroyRc = tb376fc_iris_vpu_ctrl_drain_destroy_session(&gVpuRt->ctrl, info.session_id);
    if (nalDma) nalDma->release();
    if (outDma) outDma->release();
    if (destroyRc != TB376FC_VPU_OK) {
        IOLog("[tb376fc-vpu] selftest destroy rc=%d rsp=(%x,%x,%u,%x)\n",
              destroyRc,
              static_cast<unsigned>(gVpuRt->ctrl.last_rsp_type),
              static_cast<unsigned>(gVpuRt->ctrl.last_rsp_flags),
              static_cast<unsigned>(gVpuRt->ctrl.last_rsp_port),
              static_cast<unsigned>(gVpuRt->ctrl.last_rsp_err));
    } else if (gVpuRt->idleFsm.tier1_enabled == 0u) {
        /* When vpu-idle=1, keep CB12 scratch mapped until after immediate post-selftest collapse */
        releaseIdleScratchLocked();
    }
    uint32_t e2eProbe = 0u;
    (void)PE_parse_boot_argn("tb376fc-e2e-probe", &e2eProbe, sizeof(e2eProbe));
    if (e2eProbe == 1u && destroyRc == TB376FC_VPU_OK && gVpuRt->ctrl.sys_inited) {
        runVerifyMultiSessionDeferSelftestLocked();
    }
    logVpuSmmuFaultsLocked();
}

static uint32_t vpuInputTotalBytes(const IOExternalMethodArguments *args) {
    if (!args) return 0u;
    if (args->structureInputDescriptor != nullptr) {
        const uint64_t len = args->structureInputDescriptor->getLength();
        return (len > 0xffffffffull) ? 0xffffffffu : static_cast<uint32_t>(len);
    }
    if (args->structureInput != nullptr) {
        return args->structureInputSize;
    }
    return 0u;
}

static IOReturn vpuReadInput(const IOExternalMethodArguments *args, void *dst, uint32_t len) {
    if (len == 0u) return kIOReturnSuccess;
    if (!args || !dst) return kIOReturnBadArgument;
    if (args->structureInputDescriptor != nullptr) {
        IOMemoryDescriptor *md = args->structureInputDescriptor;
        if (static_cast<uint64_t>(len) > md->getLength()) {
            return kIOReturnBadArgument;
        }
        const IOReturn pr = md->prepare();
        if (pr != kIOReturnSuccess) return pr;
        const IOByteCount got = md->readBytes(0u, dst, len);
        (void)md->complete();
        return (got == static_cast<IOByteCount>(len)) ? kIOReturnSuccess : kIOReturnVMError;
    }
    if (args->structureInput != nullptr && len <= args->structureInputSize) {
        vpuCopy(dst, args->structureInput, len);
        return kIOReturnSuccess;
    }
    return kIOReturnBadArgument;
}

}  // namespace

class Tb376fcIrisVpuUserClient : public IOUserClient {
    OSDeclareDefaultStructors(Tb376fcIrisVpuUserClient)
private:
    uint32_t clientId_;
    uint32_t nalDmaBytes_;
    uint32_t outDmaBytes_;
    uint32_t outMapGen_;
    uint32_t lastRawOff_;
    Tb376fcVpuDecodeResult lastRes_;
    IOBufferMemoryDescriptor *nalDma_;
    IOBufferMemoryDescriptor *outDma_;
    bool ensureNalDmaLocked(uint32_t wantBytes);
    bool ensureOutDmaLocked(uint32_t wantBytes, bool forceZero);
public:
    bool initWithTask(task_t owningTask, void *securityToken, UInt32 type, OSDictionary *properties) override;
    IOReturn clientClose(void) override;
    void free(void) override;
    IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) override;
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                            IOExternalMethodDispatch *dispatch, OSObject *target, void *reference) override;
};

OSDefineMetaClassAndStructors(Tb376fcIrisVpuUserClient, IOUserClient)

bool Tb376fcIrisVpuUserClient::ensureNalDmaLocked(uint32_t wantBytes) {
    if (wantBytes == 0u || wantBytes > TB376FC_VPU_MAX_NAL_BYTES) {
        return false;
    }
    uint32_t target = alignUpU32(wantBytes, 65536u);
    if (target < TB376FC_VPU_NAL_DMA_MIN_BYTES) {
        target = TB376FC_VPU_NAL_DMA_MIN_BYTES;
    }
    if (target > TB376FC_VPU_MAX_NAL_BYTES) {
        target = TB376FC_VPU_MAX_NAL_BYTES;
    }
    if (nalDma_ && nalDmaBytes_ >= target) {
        return true;
    }
    const IOOptionBits sgOpts =
        static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryMapperNone);
    IOBufferMemoryDescriptor *newNal = IOBufferMemoryDescriptor::withOptions(
        sgOpts, static_cast<vm_size_t>(target), 4096u);
    if (!newNal) {
        return false;
    }
    if (newNal->prepare() != kIOReturnSuccess) {
        newNal->release();
        return false;
    }
    vpuZero(newNal->getBytesNoCopy(), target);
    if (nalDma_) {
        if (gVpuRt && gVpuRt->ctrl.dma_quiesce_required) {
            if (!tb376fc_vpu_orphan_dma_push(&gVpuRt->orphanDmas, nalDma_)) {
                (void)newNal->complete();
                newNal->release();
                return false;
            }
        } else {
            (void)nalDma_->complete();
            nalDma_->release();
        }
    }
    nalDma_ = newNal;
    nalDmaBytes_ = target;
    return true;
}

bool Tb376fcIrisVpuUserClient::ensureOutDmaLocked(uint32_t wantBytes, bool forceZero) {
    if (wantBytes == 0u || wantBytes > TB376FC_VPU_OUT_DMA_MAX_BYTES) {
        return false;
    }
    if (outDma_ && outDmaBytes_ >= wantBytes) {
        if (forceZero) {
            vpuZero(outDma_->getBytesNoCopy(), outDmaBytes_);
        }
        return true;
    }
    const IOOptionBits sgOpts =
        static_cast<IOOptionBits>(kIODirectionInOut) |
        static_cast<IOOptionBits>(kIOMemoryKernelUserShared) |
        static_cast<IOOptionBits>(kIOMemoryMapperNone);
    IOBufferMemoryDescriptor *newOut = IOBufferMemoryDescriptor::withOptions(
        sgOpts, static_cast<vm_size_t>(wantBytes), 4096u);
    if (!newOut) {
        return false;
    }
    if (newOut->prepare() != kIOReturnSuccess) {
        newOut->release();
        return false;
    }
    vpuZero(newOut->getBytesNoCopy(), wantBytes);
    if (outDma_) {
        if (gVpuRt && gVpuRt->ctrl.dma_quiesce_required) {
            if (!tb376fc_vpu_orphan_dma_push(&gVpuRt->orphanDmas, outDma_)) {
                (void)newOut->complete();
                newOut->release();
                return false;
            }
        } else {
            (void)outDma_->complete();
            outDma_->release();
        }
    }
    outDma_ = newOut;
    outDmaBytes_ = wantBytes;
    outMapGen_ += 1u;
    return true;
}

bool Tb376fcIrisVpuUserClient::initWithTask(task_t owningTask, void *securityToken, UInt32 type, OSDictionary *properties) {
    if (!IOUserClient::initWithTask(owningTask, securityToken, type, properties)) return false;
    setProperty("IOUserClientDefaultLocking", kOSBooleanFalse);
    setProperty("NativeSandboxGrant", kOSBooleanTrue);
    clientId_ = gVpuRt ? __atomic_add_fetch(&gVpuRt->nextClientId, 1u, __ATOMIC_RELAXED) : 1u;
    nalDmaBytes_ = 0u;
    outDmaBytes_ = 0u;
    outMapGen_ = 0u;
    lastRawOff_ = 0u;
    vpuZero(&lastRes_, sizeof(lastRes_));
    nalDma_ = nullptr;
    outDma_ = nullptr;
    return true;
}

IOReturn Tb376fcIrisVpuUserClient::clientClose(void) {
    if (gVpuRt && gVpuRt->lock) {
        IOLockLock(gVpuRt->lock);
        vpuZero(&lastRes_, sizeof(lastRes_));
        lastRawOff_ = 0u;
        uint32_t closedCount = 0u;
        bool forceReset = false;
        const int crc = tb376fc_iris_vpu_ctrl_close_client_sessions(
            &gVpuRt->ctrl, clientId_, &closedCount, &forceReset);
        for (uint32_t c = 0u; c < closedCount; ++c) {
            (void)tb376fc_vpu_idle_on_session_close(&gVpuRt->idleFsm, 0ull);
        }
        if (forceReset) {
            IOLog("[tb376fc-vpu] clientClose client=%u -> force_reset + collapse\n",
                  static_cast<unsigned>(clientId_));
            completeForceResetCleanupLocked();
        } else {
            if (tb376fc_vpu_should_quarantine_client_dma(
                    forceReset, crc, gVpuRt->ctrl.dma_quiesce_required)) {
                uint32_t qCnt = 0u;
                if (nalDma_) {
                    if (tb376fc_vpu_orphan_dma_push(&gVpuRt->orphanDmas, nalDma_)) {
                        qCnt += 1u;
                    } else {
                        IOLog("[tb376fc-vpu] WARN orphan DMA pool full; retaining nalDma pinned\n");
                    }
                    nalDma_ = nullptr;
                    nalDmaBytes_ = 0u;
                }
                if (outDma_) {
                    if (tb376fc_vpu_orphan_dma_push(&gVpuRt->orphanDmas, outDma_)) {
                        qCnt += 1u;
                    } else {
                        IOLog("[tb376fc-vpu] WARN orphan DMA pool full; retaining outDma pinned\n");
                    }
                    outDma_ = nullptr;
                    outDmaBytes_ = 0u;
                }
                if (qCnt > 0u) {
                    IOLog("[tb376fc-vpu] clientClose client=%u quarantined %u DMA buf(s) pending deferred force_reset\n",
                          static_cast<unsigned>(clientId_), static_cast<unsigned>(qCnt));
                }
            }
            if (crc == TB376FC_VPU_OK) {
                if (gVpuRt->idleFsm.tier1_enabled != 0u && countActiveSessionsLocked() == 0u) {
                    collapseIdleVpuLocked("close");
                }
                releaseIdleScratchLocked();
            }
        }
        IOLockUnlock(gVpuRt->lock);
    }
    terminate();
    return kIOReturnSuccess;
}

void Tb376fcIrisVpuUserClient::free(void) {
    if (nalDma_) {
        (void)nalDma_->complete();
        nalDma_->release();
        nalDma_ = nullptr;
        nalDmaBytes_ = 0u;
    }
    if (outDma_) {
        (void)outDma_->complete();
        outDma_->release();
        outDma_ = nullptr;
        outDmaBytes_ = 0u;
    }
    IOUserClient::free();
}

IOReturn Tb376fcIrisVpuUserClient::clientMemoryForType(
    UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) {
    if (!memory || type != TB376FC_VPU_UC_MEM_TYPE_OUTPUT) {
        return kIOReturnBadArgument;
    }
    *memory = nullptr;
    if (!gVpuRt || !gVpuRt->lock) {
        return kIOReturnNotReady;
    }
    IOLockLock(gVpuRt->lock);
    bool ownsSession = false;
    for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
        if (gVpuRt->ctrl.sessions[i].active &&
            !gVpuRt->ctrl.sessions[i].orphaned &&
            gVpuRt->ctrl.sessions[i].owner_client_id == clientId_) {
            ownsSession = true;
            break;
        }
    }
    if (!ownsSession || !outDma_ || outDmaBytes_ == 0u) {
        IOLockUnlock(gVpuRt->lock);
        return kIOReturnNotOpen;
    }
    outDma_->retain();
    *memory = outDma_;
    if (options) {
        *options = static_cast<IOOptionBits>(kIOMapAnywhere) | static_cast<IOOptionBits>(kIOMapReadOnly);
    }
    IOLockUnlock(gVpuRt->lock);
    return kIOReturnSuccess;
}

IOReturn Tb376fcIrisVpuUserClient::externalMethod(
    uint32_t selector, IOExternalMethodArguments *args,
    IOExternalMethodDispatch *, OSObject *, void *) {
    if (!args || !gVpuRt || !gVpuRt->lock) return kIOReturnBadArgument;
    if (selector >= TB376FC_VPU_UC_SELECTOR_COUNT) return kIOReturnUnsupported;

    IOLockLock(gVpuRt->lock);
    IOReturn ret = kIOReturnSuccess;

    if (selector == TB376FC_VPU_UC_GET_CAPS_AND_STATUS) {
        if (!args->structureOutput || args->structureOutputSize < sizeof(Tb376fcVpuCapsStatus)) {
            ret = kIOReturnBadArgument;
        } else {
            Tb376fcVpuCapsStatus caps;
            (void)tb376fc_iris_vpu_ctrl_get_caps(&gVpuRt->ctrl, gVpuRt->stagedFwBytes, gVpuRt->ufsFwAvail, &caps);
            vpuCopy(args->structureOutput, &caps, sizeof(caps));
            args->structureOutputSize = sizeof(caps);
        }
    } else if (selector == TB376FC_VPU_UC_LOAD_FW) {
        const uint32_t offset = (args->scalarInputCount >= 1u) ? static_cast<uint32_t>(args->scalarInput[0]) : 0u;
        const uint32_t total = (args->scalarInputCount >= 2u) ? static_cast<uint32_t>(args->scalarInput[1]) : 0u;
        const uint32_t chunk = vpuInputTotalBytes(args);
        Tb376fcVpuFwUploadState nextUpload = gVpuRt->fwUpload;
        bool uploadComplete = false;
        const int vrc = (chunk == 0u || chunk > TB376FC_VPU_FW_MAX_BYTES)
            ? TB376FC_VPU_ERR_ARG
            : tb376fc_vpu_validate_fw_chunk(
                  &nextUpload, gVpuRt->ctrl.fw_booted, gVpuRt->stagedFwBytes,
                  offset, total, chunk, &uploadComplete);
        if (vrc == TB376FC_VPU_ERR_STATE) {
            ret = kIOReturnBusy;
        } else if (vrc != TB376FC_VPU_OK) {
            ret = kIOReturnBadArgument;
        } else if (ensureFwBufLocked() != TB376FC_VPU_OK) {
            ret = kIOReturnNoMemory;
        } else {
            uint8_t *dst = static_cast<uint8_t *>(gVpuRt->fwBufDesc->getBytesNoCopy());
            const IOReturn rrc = vpuReadInput(args, dst + offset, chunk);
            if (rrc != kIOReturnSuccess) {
                ret = rrc;
            } else {
                gVpuRt->fwUpload = nextUpload;
                if (uploadComplete) {
                    gVpuRt->stagedFwBytes = total;
                }
            }
        }
    } else if (selector == TB376FC_VPU_UC_BOOT_FIRMWARE) {
        int rc = bootStagedFwLocked(false);
        const uint32_t errU = (rc < 0) ? static_cast<uint32_t>(-rc) : 0u;
        IOLog("[tb376fc-vpu] fw_ready=%u decoded=%u err=%u mode=%u hw=0x%x\n",
              gVpuRt->ctrl.fw_booted ? 1u : 0u, gVpuRt->ctrl.frames_decoded_total, errU,
              static_cast<unsigned>(gVpuRt->ctrl.boot_mode), gVpuRt->ctrl.hw_version);
        ret = (rc == TB376FC_VPU_OK) ? kIOReturnSuccess : kIOReturnIOError;
    } else if (selector == TB376FC_VPU_UC_CREATE_SESSION) {
        const uint32_t cfgBytes = vpuInputTotalBytes(args);
        bool clientOwnsSession = false;
        for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
            if (gVpuRt->ctrl.sessions[i].active &&
                !gVpuRt->ctrl.sessions[i].orphaned &&
                gVpuRt->ctrl.sessions[i].owner_client_id == clientId_) {
                clientOwnsSession = true;
                break;
            }
        }
        if (cfgBytes < sizeof(Tb376fcVpuSessionConfig) ||
            !args->structureOutput || args->structureOutputSize < sizeof(Tb376fcVpuSessionInfo)) {
            ret = kIOReturnBadArgument;
        } else if (clientOwnsSession || countActiveSessionsLocked() >= TB376FC_VPU_MAX_SESSIONS) {
            /* Each UserClient connection owns at most one active session (1:1 with outDma_ mapping),
             * while up to TB376FC_VPU_MAX_SESSIONS separate connections may decode concurrently. */
            ret = kIOReturnBusy;
        } else {
            /* Transparent re-wake if VPU was idle-collapsed */
            int bootRc = TB376FC_VPU_OK;
            if (!gVpuRt->ctrl.sys_inited) {
                bootRc = bootStagedFwLocked(false);
            }
            if (bootRc != TB376FC_VPU_OK) {
                ret = kIOReturnIOError;
            } else {
                Tb376fcVpuSessionConfig cfg;
                Tb376fcVpuSessionInfo info;
                const IOReturn crcIn = vpuReadInput(args, &cfg, static_cast<uint32_t>(sizeof(cfg)));
                if (crcIn != kIOReturnSuccess) {
                    releaseIdleScratchLocked();
                    ret = crcIn;
                } else {
                    int rc = tb376fc_iris_vpu_ctrl_create_session(&gVpuRt->ctrl, clientId_, &cfg, &info);
                    if (rc == TB376FC_VPU_OK) {
                        const uint32_t wantOut = tb376fc_vpu_calc_out_dma_bytes(info.total_bytes);
                        if (!ensureOutDmaLocked(wantOut, true)) {
                            bool forceReset = false;
                            (void)tb376fc_iris_vpu_ctrl_drain_destroy_session_ex(
                                &gVpuRt->ctrl, info.session_id, &forceReset);
                            if (forceReset) {
                                completeForceResetCleanupLocked();
                            } else {
                                releaseIdleScratchLocked();
                            }
                            ret = kIOReturnNoMemory;
                        } else {
                            vpuZero(&lastRes_, sizeof(lastRes_));
                            lastRawOff_ = 0u;
                            tb376fc_vpu_idle_on_session_open(&gVpuRt->idleFsm, 0ull);
                            uint32_t openDpbCnt = 0u, openDpbBytes = 0u, openScrBytes = 0u, openComvCnt = 0u;
                            for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
                                if (gVpuRt->ctrl.sessions[i].active &&
                                    gVpuRt->ctrl.sessions[i].session_id == info.session_id) {
                                    openDpbCnt = gVpuRt->ctrl.sessions[i].dpb_slot_count;
                                    openDpbBytes = gVpuRt->ctrl.sessions[i].dpb_slot_bytes;
                                    openScrBytes = gVpuRt->ctrl.sessions[i].scratch_bytes;
                                    openComvCnt = gVpuRt->ctrl.sessions[i].comv_count;
                                    break;
                                }
                            }
                            IOLog("[tb376fc-vpu] open sid=%u c=%u %ux%u dpb=%ux%uK scr=%uK comv=%u out=%uK\n",
                                  static_cast<unsigned>(info.session_id),
                                  static_cast<unsigned>(info.codec),
                                  static_cast<unsigned>(info.width),
                                  static_cast<unsigned>(info.height),
                                  static_cast<unsigned>(openDpbCnt),
                                  static_cast<unsigned>(openDpbBytes >> 10),
                                  static_cast<unsigned>(openScrBytes >> 10),
                                  static_cast<unsigned>(openComvCnt),
                                  static_cast<unsigned>(outDmaBytes_ >> 10));
                            vpuCopy(args->structureOutput, &info, sizeof(info));
                            args->structureOutputSize = sizeof(info);
                        }
                    } else {
                        IOLog("[tb376fc-vpu] create_fail rc=%d st=%u rsp=(%x,%x,%u,%x)\n",
                              rc, static_cast<unsigned>(gVpuRt->ctrl.last_fail_step),
                              static_cast<unsigned>(gVpuRt->ctrl.last_rsp_type),
                              static_cast<unsigned>(gVpuRt->ctrl.last_rsp_flags),
                              static_cast<unsigned>(gVpuRt->ctrl.last_rsp_port),
                              static_cast<unsigned>(gVpuRt->ctrl.last_rsp_err));
                        logVpuSmmuFaultsLocked();
                        releaseIdleScratchLocked();
                        ret = (rc == TB376FC_VPU_ERR_BUSY) ? kIOReturnBusy : kIOReturnIOError;
                    }
                }
            }
        }
    } else if (selector == TB376FC_VPU_UC_DECODE_FRAME) {
        const uint32_t inBytes = vpuInputTotalBytes(args);
        const uint32_t flgArg = (args->scalarInputCount >= 3u) ? static_cast<uint32_t>(args->scalarInput[2]) : 0u;
        const bool isDrainOnly = (inBytes == 0u && (flgArg & TB376FC_VPU_HFI_BUF_FLAG_EOS) != 0u);
        if (args->scalarInputCount < 3u || (!isDrainOnly && inBytes == 0u) ||
            inBytes > TB376FC_VPU_MAX_NAL_BYTES || !args->structureOutput ||
            args->structureOutputSize < sizeof(Tb376fcVpuDecodeResult)) {
            ret = kIOReturnBadArgument;
        } else {
            const uint32_t sid = static_cast<uint32_t>(args->scalarInput[0]);
            const uint64_t pts = args->scalarInput[1];
            const uint32_t flg = flgArg;
            uint64_t sessTotalBytes = TB376FC_VPU_OUT_DMA_MIN_BYTES;
            bool foundSess = false;
            bool ownedSess = false;
            bool sessRawInflight = false;
            for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
                if (gVpuRt->ctrl.sessions[i].active &&
                    !gVpuRt->ctrl.sessions[i].orphaned &&
                    gVpuRt->ctrl.sessions[i].session_id == sid) {
                    foundSess = true;
                    ownedSess = (gVpuRt->ctrl.sessions[i].owner_client_id == clientId_);
                    sessTotalBytes = gVpuRt->ctrl.sessions[i].layout.total_bytes;
                    sessRawInflight = gVpuRt->ctrl.sessions[i].raw_inflight;
                    break;
                }
            }
            if (!foundSess) {
                ret = kIOReturnBadArgument;
            } else if (!ownedSess) {
                ret = kIOReturnNotPrivileged;
            } else {
                const uint32_t wantOutBytes = tb376fc_vpu_calc_out_dma_bytes(sessTotalBytes);
                if (sessRawInflight && wantOutBytes > outDmaBytes_) {
                    ret = kIOReturnBusy;
                } else if ((!isDrainOnly && !ensureNalDmaLocked(inBytes)) ||
                           !ensureOutDmaLocked(wantOutBytes, false)) {
                    ret = kIOReturnNoMemory;
                } else {
                    IOByteCount nalSegLen = 0u;
                    IOByteCount outSegLen = 0u;
                    const addr64_t nalSeg0Pa = isDrainOnly
                        ? 0ull : nalDma_->getPhysicalSegment(0u, &nalSegLen, kIOMemoryMapperNone);
                    const addr64_t outSeg0Pa = outDma_->getPhysicalSegment(0u, &outSegLen, kIOMemoryMapperNone);
                    if ((!isDrainOnly && (!nalSeg0Pa || (nalSeg0Pa & 0xfffu) != 0ull)) ||
                        !outSeg0Pa || (outSeg0Pa & 0xfffu) != 0ull) {
                        ret = kIOReturnNoMemory;
                    } else {
                        uint8_t *nalPtr = isDrainOnly ? nullptr : static_cast<uint8_t *>(nalDma_->getBytesNoCopy());
                        const IOReturn rrc = isDrainOnly ? kIOReturnSuccess : vpuReadInput(args, nalPtr, inBytes);
                        if (rrc != kIOReturnSuccess) {
                            ret = rrc;
                        } else {
                            uint64_t nalTokPa = 0ull;
                            if (!isDrainOnly) {
                                const uint32_t padEnd = alignUpU32(inBytes, 256u);
                                const uint32_t zeroEnd = (padEnd <= nalDmaBytes_) ? padEnd : nalDmaBytes_;
                                if (zeroEnd > inBytes) {
                                    vpuZero(nalPtr + inBytes, zeroEnd - inBytes);
                                }
                                nalTokPa = sgSmmuTokenPa(static_cast<uint64_t>(nalSeg0Pa), nalDmaBytes_);
                                gVpuRt->activeNalDesc = nalDma_;
                                gVpuRt->activeNalPa0 = nalTokPa;
                                gVpuRt->activeNalBytes = nalDmaBytes_;
                            }
                            const uint64_t outTokPa = sgSmmuTokenPa(static_cast<uint64_t>(outSeg0Pa), outDmaBytes_);
                            gVpuRt->activeOutDesc = outDma_;
                            gVpuRt->activeOutPa0 = outTokPa;
                            gVpuRt->activeOutBytes = outDmaBytes_;
                            Tb376fcVpuDecodeResult res;
                            int rc = isDrainOnly
                                ? tb376fc_iris_vpu_ctrl_drain_frame(
                                      &gVpuRt->ctrl, sid,
                                      static_cast<uint8_t *>(outDma_->getBytesNoCopy()), outTokPa,
                                      outDmaBytes_, &res)
                                : tb376fc_iris_vpu_ctrl_decode_frame(
                                      &gVpuRt->ctrl, sid,
                                      nalPtr, nalTokPa, inBytes,
                                      static_cast<uint8_t *>(outDma_->getBytesNoCopy()), outTokPa,
                                      outDmaBytes_, pts, flg, &res);
                            gVpuRt->activeNalDesc = nullptr;
                            gVpuRt->activeNalPa0 = 0ull;
                            gVpuRt->activeNalBytes = 0u;
                            gVpuRt->activeOutDesc = nullptr;
                            gVpuRt->activeOutPa0 = 0ull;
                            gVpuRt->activeOutBytes = 0u;
                            if (rc != TB376FC_VPU_OK) {
                                uint32_t c1 = 0u, tz = 0u, lpiC = 0u, lpiS = 0u, pwrS = 0u;
                                uint32_t idleReq = 0u, idleSt = 0u, cpuLpi = 0u;
                                (void)tb376fc_iris_vpu_vcodec_read32(&gVpuRt->ctrl.mmio, TB376FC_VPU_REG_CPU_CS_SCIACMDARG1, &c1);
                                (void)tb376fc_iris_vpu_vcodec_read32(&gVpuRt->ctrl.mmio, TB376FC_VPU_REG_WRAPPER_TZ_CPU_STATUS, &tz);
                                (void)tb376fc_iris_vpu_vcodec_read32(&gVpuRt->ctrl.mmio, TB376FC_VPU_PC_REG_AON_MVP_LPI_CTRL, &lpiC);
                                (void)tb376fc_iris_vpu_vcodec_read32(&gVpuRt->ctrl.mmio, TB376FC_VPU_PC_REG_AON_MVP_LPI_STAT, &lpiS);
                                (void)tb376fc_iris_vpu_vcodec_read32(&gVpuRt->ctrl.mmio, TB376FC_VPU_REG_WRAPPER_CORE_PWR_STAT, &pwrS);
                                (void)tb376fc_iris_vpu_vcodec_read32(&gVpuRt->ctrl.mmio, TB376FC_VPU_PC_REG_VCODEC_IDLE_REQ, &idleReq);
                                (void)tb376fc_iris_vpu_vcodec_read32(&gVpuRt->ctrl.mmio, TB376FC_VPU_PC_REG_VCODEC_IDLE_STATUS0, &idleSt);
                                (void)tb376fc_iris_vpu_vcodec_read32(&gVpuRt->ctrl.mmio, TB376FC_VPU_PC_REG_CPU_NOC_LPI_CTRL, &cpuLpi);
                                IOLog("[tb376fc-vpu] decode_fail sid=%u rc=%d m=%u psc=%u eos=%u rsp=(%x,%x,%u,%x) raw=(%u,%u,%x) in=%u out=%u\n",
                                      sid, rc, static_cast<unsigned>(gVpuRt->ctrl.last_decode_msgs),
                                      static_cast<unsigned>(res.psc_changed),
                                      static_cast<unsigned>(gVpuRt->ctrl.last_decode_saw_eos),
                                      static_cast<unsigned>(gVpuRt->ctrl.last_rsp_type),
                                      static_cast<unsigned>(gVpuRt->ctrl.last_rsp_flags),
                                      static_cast<unsigned>(gVpuRt->ctrl.last_rsp_port),
                                      static_cast<unsigned>(gVpuRt->ctrl.last_rsp_err),
                                      static_cast<unsigned>(gVpuRt->ctrl.last_raw_bytes),
                                      static_cast<unsigned>(gVpuRt->ctrl.last_raw_offset),
                                      static_cast<unsigned>(gVpuRt->ctrl.last_raw_flags),
                                      static_cast<unsigned>(inBytes),
                                      static_cast<unsigned>(outDmaBytes_));
                                IOLog("[tb376fc-vpu] decode_iova sid=%u nal=0x%llx out=0x%llx scr=0x%llx dpb=0x%llx c1=0x%x tz=0x%x lpi=(%x,%x) pwr=0x%x idle=(%x,%x) clpi=%x\n",
                                      sid,
                                      static_cast<unsigned long long>(gVpuRt->ctrl.last_nal_iova),
                                      static_cast<unsigned long long>(gVpuRt->ctrl.last_out_iova),
                                      static_cast<unsigned long long>(gVpuRt->ctrl.last_scr_iova),
                                      static_cast<unsigned long long>(gVpuRt->ctrl.last_dpb0_iova),
                                      static_cast<unsigned>(c1), static_cast<unsigned>(tz),
                                      static_cast<unsigned>(lpiC), static_cast<unsigned>(lpiS),
                                      static_cast<unsigned>(pwrS),
                                      static_cast<unsigned>(idleReq), static_cast<unsigned>(idleSt),
                                      static_cast<unsigned>(cpuLpi));
                                logVpuDbgQueueBoundedLocked();
                                logVpuSmmuFaultsLocked();
                            }
                            if (rc != TB376FC_VPU_OK && gVpuRt->ctrl.dma_quiesce_required) {
                                if (tb376fc_iris_vpu_ctrl_should_force_reset_on_quiesce(&gVpuRt->ctrl, clientId_)) {
                                    /* FW failed to ACK STOP while holding outIova/nalIova and no other client is live:
                                     * hard-reset VPU (PAS_SHUTDOWN(9) + VideoCC collapse) and unmap before outDma_/nalDma_
                                     * can ever be resized or freed. */
                                    IOLog("[tb376fc-vpu] decode_abort force_reset sid=%u rc=%d\n", sid, rc);
                                    (void)tb376fc_iris_vpu_ctrl_force_reset(&gVpuRt->ctrl);
                                    completeForceResetCleanupLocked();
                                } else {
                                    IOLog("[tb376fc-vpu] decode_abort defer force_reset sid=%u rc=%d (other client live)\n", sid, rc);
                                }
                            }
                            if (rc == TB376FC_VPU_OK) {
                                vpuCopy(&lastRes_, &res, sizeof(res));
                                lastRawOff_ = (res.bytes_written > 0ull && gVpuRt->ctrl.last_raw_offset < outDmaBytes_)
                                    ? gVpuRt->ctrl.last_raw_offset : 0u;
                                if (res.psc_changed != 0u || (res.bytes_written == 0ull && !isDrainOnly)) {
                                    uint32_t sMin = 0u, sDpb = 0u, sBuf0 = 0u;
                                    for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
                                        if (gVpuRt->ctrl.sessions[i].active &&
                                            gVpuRt->ctrl.sessions[i].session_id == sid) {
                                            sMin = gVpuRt->ctrl.sessions[i].min_out_bufs;
                                            sDpb = gVpuRt->ctrl.sessions[i].dpb_slot_count;
                                            sBuf0 = gVpuRt->ctrl.sessions[i].buffered_returns;
                                            break;
                                        }
                                    }
                                    if (res.psc_changed != 0u) {
                                        IOLog("[tb376fc-vpu] psc sid=%u %ux%u min=%u dpb=%u\n",
                                              sid, static_cast<unsigned>(res.width),
                                              static_cast<unsigned>(res.height),
                                              static_cast<unsigned>(sMin),
                                              static_cast<unsigned>(sDpb));
                                    }
                                    if (res.bytes_written == 0ull && !isDrainOnly && sBuf0 <= 3u) {
                                        IOLog("[tb376fc-vpu] buf0 sid=%u n=%u psc=%u m=%u\n",
                                              sid, static_cast<unsigned>(sBuf0),
                                              static_cast<unsigned>(res.psc_changed),
                                              static_cast<unsigned>(gVpuRt->ctrl.last_decode_msgs));
                                    }
                                }
                            } else {
                                vpuZero(&lastRes_, sizeof(lastRes_));
                                lastRes_.status = rc;
                                lastRes_.session_id = sid;
                                lastRawOff_ = 0u;
                            }
                            vpuCopy(args->structureOutput, &res, sizeof(res));
                            args->structureOutputSize = sizeof(res);
                            const uint32_t errU = (rc < 0) ? static_cast<uint32_t>(-rc) : 0u;
                            const uint32_t totDec = gVpuRt->ctrl.frames_decoded_total;
                            if (rc != TB376FC_VPU_OK ||
                                (res.bytes_written > 0ull && (totDec <= 20u || (totDec % 120u) == 0u))) {
                                IOLog("[tb376fc-vpu] fw_ready=%u decoded=%u err=%u sid=%u\n",
                                      gVpuRt->ctrl.fw_booted ? 1u : 0u, totDec, errU, sid);
                            }
                            ret = (rc == TB376FC_VPU_OK) ? kIOReturnSuccess : kIOReturnIOError;
                        }
                    }
                }
            }
        }
    } else if (selector == TB376FC_VPU_UC_DRAIN_AND_DESTROY_SESSION) {
        if (args->scalarInputCount < 1u) {
            ret = kIOReturnBadArgument;
        } else {
            const uint32_t sid = static_cast<uint32_t>(args->scalarInput[0]);
            bool foundSess = false;
            bool ownedSess = false;
            for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
                if (gVpuRt->ctrl.sessions[i].active &&
                    !gVpuRt->ctrl.sessions[i].orphaned &&
                    gVpuRt->ctrl.sessions[i].session_id == sid) {
                    foundSess = true;
                    ownedSess = (gVpuRt->ctrl.sessions[i].owner_client_id == clientId_);
                    break;
                }
            }
            if (!foundSess) {
                ret = kIOReturnBadArgument;
            } else if (!ownedSess) {
                ret = kIOReturnNotPrivileged;
            } else {
                bool forceReset = false;
                int rc = tb376fc_iris_vpu_ctrl_drain_destroy_session_ex(&gVpuRt->ctrl, sid, &forceReset);
                if (forceReset) {
                    IOLog("[tb376fc-vpu] destroy sid=%u -> force_reset + collapse rc=%d\n",
                          static_cast<unsigned>(sid), rc);
                    if (lastRes_.session_id == sid) {
                        vpuZero(&lastRes_, sizeof(lastRes_));
                        lastRawOff_ = 0u;
                    }
                    completeForceResetCleanupLocked();
                    ret = (rc == TB376FC_VPU_OK) ? kIOReturnSuccess : kIOReturnIOError;
                } else if (rc == TB376FC_VPU_OK) {
                    if (lastRes_.session_id == sid) {
                        vpuZero(&lastRes_, sizeof(lastRes_));
                        lastRawOff_ = 0u;
                    }
                    if (tb376fc_vpu_idle_on_session_close(&gVpuRt->idleFsm, 0ull) &&
                        countActiveSessionsLocked() == 0u) {
                        collapseIdleVpuLocked("idle");
                    }
                    releaseIdleScratchLocked();
                    ret = kIOReturnSuccess;
                } else {
                    ret = (rc == TB376FC_VPU_ERR_TIMEOUT) ? kIOReturnTimeout : kIOReturnBadArgument;
                }
            }
        }
    } else if (selector == TB376FC_VPU_UC_SHUTDOWN_VPU) {
        if (countActiveSessionsLocked() != 0u) {
            ret = kIOReturnBusy;
        } else if (gVpuRt->ctrl.powered_on) {
            if (tb376fc_iris_vpu_ctrl_shutdown(&gVpuRt->ctrl) == TB376FC_VPU_OK) {
                releaseAllDpbLocked();
                releaseIdleScratchLocked();
                tb376fc_vpu_idle_on_collapsed(&gVpuRt->idleFsm);
            }
        }
    } else if (selector == TB376FC_VPU_UC_GET_OUTPUT_INFO) {
        if (args->scalarInputCount < 1u || !args->structureOutput ||
            args->structureOutputSize < sizeof(Tb376fcVpuOutputInfo)) {
            ret = kIOReturnBadArgument;
        } else {
            const uint32_t sid = static_cast<uint32_t>(args->scalarInput[0]);
            const Tb376fcVpuSession *sess = nullptr;
            bool ownedSess = false;
            for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
                if (gVpuRt->ctrl.sessions[i].active &&
                    !gVpuRt->ctrl.sessions[i].orphaned &&
                    gVpuRt->ctrl.sessions[i].session_id == sid) {
                    sess = &gVpuRt->ctrl.sessions[i];
                    ownedSess = (sess->owner_client_id == clientId_);
                    break;
                }
            }
            if (!sess) {
                ret = kIOReturnBadArgument;
            } else if (!ownedSess) {
                ret = kIOReturnNotPrivileged;
            } else {
                Tb376fcVpuOutputInfo outInfo;
                vpuZero(&outInfo, sizeof(outInfo));
                const uint32_t dispW =
                    (sess->display_width >= TB376FC_VPU_MIN_DIM && sess->display_width <= sess->width)
                        ? sess->display_width : sess->layout.width;
                const uint32_t dispH =
                    (sess->display_height >= TB376FC_VPU_MIN_DIM && sess->display_height <= sess->height)
                        ? sess->display_height : sess->layout.height;
                const uint64_t yCropOff =
                    static_cast<uint64_t>(sess->crop_top) * static_cast<uint64_t>(sess->layout.y_stride) +
                    static_cast<uint64_t>(sess->crop_left);
                const uint64_t uvCropOff =
                    static_cast<uint64_t>(sess->crop_top >> 1) * static_cast<uint64_t>(sess->layout.uv_stride) +
                    static_cast<uint64_t>(sess->crop_left & ~1u);
                outInfo.session_id = sid;
                outInfo.map_generation = outMapGen_;
                outInfo.map_bytes = outDmaBytes_;
                outInfo.width = dispW;
                outInfo.height = dispH;
                outInfo.color_format = sess->color_format;
                outInfo.y_stride = sess->layout.y_stride;
                outInfo.uv_stride = sess->layout.uv_stride;
                if (lastRes_.session_id == sid && lastRes_.status == TB376FC_VPU_OK &&
                    lastRes_.bytes_written > 0ull) {
                    outInfo.y_offset = sess->layout.y_offset + static_cast<uint64_t>(lastRawOff_) + yCropOff;
                    outInfo.uv_offset = lastRes_.uv_offset;
                    outInfo.bytes_written = lastRes_.bytes_written;
                    outInfo.pts_ns = lastRes_.pts_ns;
                    outInfo.flags = lastRes_.flags;
                    outInfo.psc_changed = lastRes_.psc_changed;
                } else {
                    outInfo.y_offset = sess->layout.y_offset + yCropOff;
                    outInfo.uv_offset = sess->layout.uv_offset + uvCropOff;
                }
                vpuCopy(args->structureOutput, &outInfo, sizeof(outInfo));
                args->structureOutputSize = sizeof(outInfo);
            }
        }
    }

    IOLockUnlock(gVpuRt->lock);
    return ret;
}

class Tb376fcIrisVpuService : public IOService {
    OSDeclareDefaultStructors(Tb376fcIrisVpuService)
public:
    bool start(IOService *provider) override;
    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type,
                           OSDictionary *properties, IOUserClient **handler) override;
};

OSDefineMetaClassAndStructors(Tb376fcIrisVpuService, IOService)

bool Tb376fcIrisVpuService::start(IOService *provider) {
    if (!IOService::start(provider)) return false;
    uint32_t e2eProbe = 0u;
    (void)PE_parse_boot_argn("tb376fc-e2e-probe", &e2eProbe, sizeof(e2eProbe));
    const Tb376fcVpuBootMode bootMode = tb376fc_iris_vpu_resolve_boot_mode(PE_boot_args());
    setProperty("IOUserClientClass", TB376FC_VPU_USERCLIENT_NAME);
    setProperty("NativeSandboxGrant", kOSBooleanTrue);
    setProperty("NativeSandboxGrantProcess", tb376fc_iris_vpu_select_sandbox_grant_list(e2eProbe));
    setProperty("Tb376fcVpuHw", "qcom,tuna-vidc-iris33");
    setProperty("Tb376fcVpuPasId", static_cast<uint64_t>(TB376FC_VPU_PAS_ID), 32u);
    setProperty("Tb376fcVpuCodecs", "avc1,hvc1,vp09,av01");
    setProperty("Tb376fcVpuAbiVersion", static_cast<uint64_t>(TB376FC_VPU_ABI_VERSION), 32u);
    setProperty("Tb376fcVpuMappedOutput", kOSBooleanTrue);
    setProperty("Tb376fcVpuActive", (bootMode == TB376FC_VPU_BOOT_ACTIVE) ? kOSBooleanTrue : kOSBooleanFalse);
    registerService();
    return true;
}

IOReturn Tb376fcIrisVpuService::newUserClient(
    task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties, IOUserClient **handler) {
    if (!handler) return kIOReturnBadArgument;
    Tb376fcIrisVpuUserClient *uc = OSTypeAlloc(Tb376fcIrisVpuUserClient);
    if (!uc) return kIOReturnNoMemory;
    if (!uc->initWithTask(owningTask, securityID, type, properties)) {
        uc->release();
        return kIOReturnNotPrivileged;
    }
    if (!uc->attach(this) || !uc->start(this)) {
        uc->detach(this);
        uc->release();
        return kIOReturnError;
    }
    *handler = uc;
    return kIOReturnSuccess;
}

static Tb376fcIrisVpuService *gVpuService = nullptr;
static volatile uint32_t gVpuMetaInitDone = 0u;
static volatile uint32_t gVpuStartOnce = 0u;
extern "C" void tb376fc_iris_vpu_static_init(void) __asm__("__GLOBAL__sub_I_Tb376fcVpu.cpp");

static void vpuWorkerThread(void *, wait_result_t) {
    VpuXnuRuntime *rt = ensureVpuRt();
    if (!rt || !rt->lock) {
        thread_terminate(current_thread());
        return;
    }
    const char *ba = PE_boot_args();
    const Tb376fcVpuBootMode mode = tb376fc_iris_vpu_resolve_boot_mode(ba);
    const uint32_t a1Tier = tb376fc_a1_parse_tier_from_bootargs(ba);
    const uint32_t vpuIdleEn = tb376fc_a1_parse_vpu_idle_from_bootargs(ba, a1Tier);
    tb376fc_vpu_idle_init(&rt->idleFsm, vpuIdleEn);
    IOLog("[tb376fc-vpu] worker init step=meta mode=%u a1=%u vpu_idle=%u\n",
          static_cast<unsigned>(mode), static_cast<unsigned>(a1Tier),
          static_cast<unsigned>(vpuIdleEn));
    IOSleep(100u);
    (void)tb376fc_iris_vpu_ensure_registered();

    IOLog("[tb376fc-vpu] worker init step=videocc_ro svc=%u\n", gVpuService ? 1u : 0u);
    IOSleep(100u);
    (void)tb376fc_ipc2_start();

    Tb376fcVpuMmioOps mmio;
    vpuZero(&mmio, sizeof(mmio));
    mmio.read32 = xnuMmioRead32;
    mmio.write32 = xnuMmioWrite32;
    mmio.dsb = xnuDsb;
    mmio.udelay = xnuUdelay;
    mmio.cache_clean = xnuCacheClean;
    mmio.cache_invalidate = xnuCacheClean;
    mmio.allow_writes = (mode == TB376FC_VPU_BOOT_ACTIVE);
    mmio.smmu_hw_map = xnuSmmuHwMap;
    mmio.smmu_hw_unmap = xnuSmmuHwUnmap;

    Tb376fcVpuSmcOps smc;
    vpuZero(&smc, sizeof(smc));
    smc.pas_is_supported = xnuPasSup;
    smc.pas_init_image = xnuPasInit;
    smc.pas_mem_setup = xnuPasMem;
    smc.pas_auth_and_reset = xnuPasAuth;
    smc.pas_shutdown = xnuPasShut;
    smc.mem_protect_video_var = xnuMemProtectVideoVar;
    smc.allow_mutating = (mode == TB376FC_VPU_BOOT_ACTIVE);

    IOLockLock(rt->lock);
    Tb376fcVpuDpbOps dpbOps;
    dpbOps.ctx = rt;
    dpbOps.acquire_dpb = xnuVpuAcquireDpb;
    dpbOps.release_dpb = xnuVpuReleaseDpb;
    dpbOps.release_superseded_dpb = xnuVpuReleaseSupersededDpb;
    tb376fc_iris_vpu_ctrl_set_dpb_ops(&dpbOps);
    Tb376fcVpuScratchOps scratchOps;
    scratchOps.ctx = rt;
    scratchOps.acquire_scratch = xnuVpuAcquireScratch;
    scratchOps.release_scratch = xnuVpuReleaseScratch;
    tb376fc_iris_vpu_ctrl_set_scratch_ops(&scratchOps);
    int rc = tb376fc_iris_vpu_ctrl_init(&rt->ctrl, mode, &mmio, &smc);
    if (rc == TB376FC_VPU_OK && mode == TB376FC_VPU_BOOT_ACTIVE) {
        int brc = bootStagedFwLocked(true);
        if (brc == TB376FC_VPU_OK && rt->ctrl.sys_inited) {
            runSelfTestDecodeLocked();
        } else if (brc != TB376FC_VPU_OK) {
            rt->ctrl.last_status = brc;
        }
    }
    rt->initialized = true;
    const uint32_t errU = (rt->ctrl.last_status < 0) ? static_cast<uint32_t>(-rt->ctrl.last_status) : 0u;
    IOLog("[tb376fc-vpu] fw_ready=%u decoded=%u err=%u mode=%u hw=0x%x clk=%u\n",
          rt->ctrl.fw_booted ? 1u : 0u, rt->ctrl.frames_decoded_total, errU,
          static_cast<unsigned>(mode), rt->ctrl.hw_version,
          (rt->ctrl.powered_on || rt->ctrl.last_probe.gate.all_clocked) ? 1u : 0u);
    if (tb376fc_vpu_idle_should_collapse_after_selftest(&rt->idleFsm)) {
        retryStaleSelftestSessionLocked();
        collapseIdleVpuLocked("selftest");
    }
    releaseIdleScratchLocked();
    const bool runS2IdleWatcher = (rt->idleFsm.tier1_enabled != 0u && mode == TB376FC_VPU_BOOT_ACTIVE);
    IOLockUnlock(rt->lock);

    /* VPU-SLEEP-01: Strictly opt-in (tb376fc-vpu-idle=1) true 0 Hz event-driven S2Idle watcher!
     * Parks indefinitely on IOLockSleep(rt->wakeLock, &rt->wakeGen) until tb376fc_vpu_notify_s2idle()
     * or stop() wakes it (0 wakeups/sec while awake OR asleep!). */
    if (runS2IdleWatcher && rt->wakeLock != nullptr) {
        __atomic_store_n(&rt->watcherActive, 1u, __ATOMIC_RELEASE);
        bool attemptedThisSleep = false;
        while (__atomic_load_n(&rt->stopping, __ATOMIC_ACQUIRE) == 0u) {
            IOLockLock(rt->wakeLock);
            const uint32_t seenGen = rt->wakeGen;
            IOLockUnlock(rt->wakeLock);

            const uint32_t s2st = (&tb376fc_s2idle_current_state != nullptr)
                ? __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE)
                : __atomic_load_n(&rt->lastNotifiedS2State, __ATOMIC_ACQUIRE);
            if (s2st == TB376FC_VPU_S2IDLE_STATE_SLEEP || s2st == 2u) {
                if (!attemptedThisSleep) {
                    attemptedThisSleep = true;
                    IOLockLock(rt->lock);
                    retryStaleSelftestSessionLocked();
                    if (rt->ctrl.powered_on && countActiveSessionsLocked() == 0u && rt->s2idleSkipCount < 3u) {
                        collapseIdleVpuLocked("s2idle");
                        if (rt->ctrl.powered_on) {
                            rt->s2idleSkipCount += 1u;
                        }
                    }
                    releaseIdleScratchLocked();
                    IOLockUnlock(rt->lock);
                }
            } else {
                attemptedThisSleep = false;
            }

            IOLockLock(rt->wakeLock);
            if (__atomic_load_n(&rt->stopping, __ATOMIC_ACQUIRE) == 0u &&
                rt->wakeGen == seenGen) {
                (void)IOLockSleep(rt->wakeLock, &rt->wakeGen, THREAD_UNINT);
            }
            IOLockUnlock(rt->wakeLock);
        }
        __atomic_store_n(&rt->watcherActive, 0u, __ATOMIC_RELEASE);
    }
    thread_terminate(current_thread());
}

extern "C" {

int tb376fc_iris_vpu_ensure_registered(void) {
    VpuXnuRuntime *rt = ensureVpuRt();
    if (!rt) return TB376FC_VPU_ERR_NOMEM;
    if (rt->registered && gVpuService) return TB376FC_VPU_OK;
    bool metaOk = false;
    if (__atomic_exchange_n(&gVpuMetaInitDone, 1u, __ATOMIC_ACQ_REL) == 0u) {
        void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
        if (handle) {
            if (OSMetaClass::checkModLoad(handle)) {
                tb376fc_iris_vpu_static_init();
            }
            const bool good = OSMetaClass::checkModLoad(handle);
            const OSReturn prc = OSMetaClass::postModLoad(handle);
            metaOk = (good && prc == kOSReturnSuccess);
            if (!metaOk) {
                IOLog("[tb376fc-vpu] postModLoad failed good=%d rc=0x%x\n",
                      good ? 1 : 0, static_cast<unsigned>(prc));
            }
        }
    } else {
        metaOk = true;
    }
    if (!metaOk) return TB376FC_VPU_ERR_STATE;
    IOService *root = IOService::getResourceService();
    if (!root) return TB376FC_VPU_ERR_STATE;
    Tb376fcIrisVpuService *svc = OSTypeAlloc(Tb376fcIrisVpuService);
    if (!svc) return TB376FC_VPU_ERR_NOMEM;
    if (!svc->init()) { svc->release(); return TB376FC_VPU_ERR_STATE; }
    svc->setName(TB376FC_VPU_SERVICE_NAME);
    if (!svc->attach(root) || !svc->start(root)) {
        svc->detach(root);
        svc->release();
        return TB376FC_VPU_ERR_STATE;
    }
    gVpuService = svc;
    rt->registered = true;
    return TB376FC_VPU_OK;
}

int tb376fc_iris_vpu_probe(void) {
    const char *ba = PE_boot_args();
    const Tb376fcVpuBootMode mode = tb376fc_iris_vpu_resolve_boot_mode(ba);
    if (mode == TB376FC_VPU_BOOT_OFF) {
        tb376fc_iris_vpu_status = TB376FC_VPU_ERR_DISABLED;
        return TB376FC_VPU_ERR_DISABLED;
    }
    if (!ensureVpuRt()) return TB376FC_VPU_ERR_NOMEM;
    Tb376fcVpuMmioOps mmio;
    vpuZero(&mmio, sizeof(mmio));
    mmio.read32 = xnuMmioRead32;
    mmio.write32 = xnuMmioWrite32;
    mmio.dsb = xnuDsb;
    mmio.udelay = xnuUdelay;
    mmio.cache_clean = xnuCacheClean;
    mmio.cache_invalidate = xnuCacheClean;
    mmio.allow_writes = false;
    Tb376fcVpuProbeReport rep;
    return tb376fc_iris_vpu_probe_ro(mode, &mmio, &rep);
}

int tb376fc_iris_vpu_start(void) {
    const char *ba = PE_boot_args();
    const Tb376fcVpuBootMode mode = tb376fc_iris_vpu_resolve_boot_mode(ba);
    if (mode == TB376FC_VPU_BOOT_OFF) {
        tb376fc_iris_vpu_status = TB376FC_VPU_ERR_DISABLED;
        IOLog("[tb376fc-vpu] disabled by boot-arg\n");
        return TB376FC_VPU_ERR_DISABLED;
    }
    if (__atomic_exchange_n(&gVpuStartOnce, 1u, __ATOMIC_ACQ_REL) != 0u) {
        return TB376FC_VPU_OK;
    }
    VpuXnuRuntime *rt = ensureVpuRt();
    if (!rt) return TB376FC_VPU_ERR_NOMEM;
    if (!rt->lock) rt->lock = IOLockAlloc();
    if (!rt->wakeLock) rt->wakeLock = IOLockAlloc();
    if (!rt->lock || !rt->wakeLock) return TB376FC_VPU_ERR_NOMEM;

    /* Strictly asynchronous start: defer ALL VIDEO_CC MMIO / UFS / OSMetaClass to worker thread */
    thread_t th = THREAD_NULL;
    if (kernel_thread_start(vpuWorkerThread, nullptr, &th) != KERN_SUCCESS || th == THREAD_NULL) {
        return TB376FC_VPU_ERR_STATE;
    }
    thread_deallocate(th);
    return TB376FC_VPU_OK;
}

void tb376fc_vpu_notify_s2idle(uint32_t s2idle_state) {
    VpuXnuRuntime *rt = gVpuRt;
    if (!rt) return;
    __atomic_store_n(&rt->lastNotifiedS2State, s2idle_state, __ATOMIC_RELEASE);
    if (__atomic_load_n(&rt->watcherActive, __ATOMIC_ACQUIRE) == 0u) return;
    IOLock *wk = rt->wakeLock;
    if (!wk) return;
    IOLockLock(wk);
    rt->wakeGen += 1u;
    IOLockWakeup(wk, &rt->wakeGen, false);
    IOLockUnlock(wk);
}

int tb376fc_iris_vpu_stop(void) {
    if (!gVpuRt || !gVpuRt->lock || !gVpuRt->initialized) return TB376FC_VPU_OK;
    __atomic_store_n(&gVpuRt->stopping, 1u, __ATOMIC_RELEASE);
    if (gVpuRt->wakeLock) {
        IOLockLock(gVpuRt->wakeLock);
        gVpuRt->wakeGen += 1u;
        IOLockWakeup(gVpuRt->wakeLock, &gVpuRt->wakeGen, false);
        IOLockUnlock(gVpuRt->wakeLock);
    }
    IOLockLock(gVpuRt->lock);
    int rc = tb376fc_iris_vpu_ctrl_shutdown(&gVpuRt->ctrl);
    if (rc == TB376FC_VPU_OK) {
        releaseAllDpbLocked();
        releaseIdleScratchLocked();
        releaseOrphanDmasLocked();
    } else if (gVpuRt->ctrl.dma_quiesce_required || gVpuRt->orphanDmas.count > 0u) {
        rc = tb376fc_iris_vpu_ctrl_force_reset(&gVpuRt->ctrl);
        if (rc == TB376FC_VPU_OK) {
            completeForceResetCleanupLocked();
        }
    }
    IOLockUnlock(gVpuRt->lock);
    return rc;
}

}  // extern "C"

#else /* TB376FC_VPU_HOST_TEST */

extern "C" {
int tb376fc_iris_vpu_probe(void) { return TB376FC_VPU_OK; }
int tb376fc_iris_vpu_start(void) { return TB376FC_VPU_OK; }
int tb376fc_iris_vpu_stop(void) { return TB376FC_VPU_OK; }
int tb376fc_iris_vpu_ensure_registered(void) { return TB376FC_VPU_OK; }
void tb376fc_vpu_notify_s2idle(uint32_t s2idle_state) { (void)s2idle_state; }
}  // extern "C"

#endif /* TB376FC_VPU_HOST_TEST */
