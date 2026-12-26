#define NATIVE_GPU_TRACE_OPTIONAL
#include "NativeGpuTrace.h"
#include "NativeLegacyRequest.h"
// SPDX-License-Identifier: BSD-2-Clause-Patent
// Reuse the unchanged original generic framebuffer implementation. Unknown
// backend leaves stop; this class is not yet a published system display.
#include "OriginalLegacyFramebufferABI.h"
#include "NativeGOPWire.h"
#include "NativeHalfCodes.h"
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOInterruptEventSource.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <kern/clock.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <IOKit/pwr_mgt/IOPMpowerState.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include "Tb376fcDisplayCore.h"
#include "fbcap_codec.h"
#include "Tb376fcPrecleanProbe.h"
#include "Tb376fcDpuPcc.h"
#include "Tb376fcProMotion.h"
#include "Tb376fcDispUlps.h"
#include "Tb376fcDispPacing.h"
#include "Tb376fcDpuScaler.h"
extern "C" {
extern volatile uint32_t tb376fc_s2idle_current_state __attribute__((weak_import));
extern volatile uint32_t native_touch_seq __attribute__((weak_import));
extern volatile uint32_t native_touch_count __attribute__((weak_import));
extern volatile int native_touch_ids[10] __attribute__((weak_import));
__attribute__((weak)) uint32_t tb376fc_touch_stylus_active(void) { return 0u; }
__attribute__((weak)) uint64_t tb376fc_touch_stylus_last_activity_ns(void) { return 0ull; }
__attribute__((weak)) void tb376fc_touch_on_display_sleep(void) {}
__attribute__((weak)) void tb376fc_touch_on_display_wake(void) {}
__attribute__((weak)) void tb376fc_touch_on_display_pre_reset(void) {}
__attribute__((weak)) void tb376fc_touch_on_display_post_reset_fw_load(void) {}
__attribute__((weak)) void tb376fc_audio_notify_wake(void) {}
__attribute__((weak)) void tb376fc_bt_notify_wake(void) {}
__attribute__((weak)) void tb376fc_a825_notify_wake(void) {}
__attribute__((weak)) void tb376fc_vpu_notify_s2idle(uint32_t s2idle_state) { (void)s2idle_state; }
extern void tb376fc_a1_s2idle_sync_power_state(uint32_t s2idle_state, uint32_t wake_reason) __attribute__((weak_import));
__attribute__((weak)) int tb376fc_sdcard_notify_sleep(bool sleeping) { (void)sleeping; return 0; }
__attribute__((weak, noinline)) uint32_t tb376fc_dp_ext_is_active(void) { return 0u; }
__attribute__((weak, noinline)) void tb376fc_dp_pm_notify_display_power(void) {}
__attribute__((weak)) void tb376fc_imu_notify_wake(void) {}
__attribute__((weak)) void tb376fc_hid2_notify_wake(void) {}
__attribute__((weak)) void tb376fc_usb_otg_notify_wake(void) {}
volatile uint32_t tb376fc_display_dsi_ulps = 0u;
volatile uint32_t tb376fc_display_dcs_asleep = 0u;
volatile uint32_t tb376fc_display_a1_stage = 0u;
volatile uint32_t tb376fc_display_dcs_sleeps = 0u;
volatile uint32_t tb376fc_display_dcs_wakes = 0u;
volatile uint32_t tb376fc_display_ulps_entries = 0u;
volatile uint32_t tb376fc_display_ulps_exits = 0u;
volatile uint32_t tb376fc_display_rpmh_releases = 0u;
volatile uint32_t tb376fc_display_rpmh_restores = 0u;
volatile uint32_t tb376fc_display_ulps_errors = 0u;
volatile uint32_t tb376fc_display_forbidden_rejects = 0u;
volatile uint32_t tb376fc_dpu_pcc_enabled = 1u;
volatile uint32_t tb376fc_dpu_pcc_updates = 0u;
volatile uint32_t tb376fc_dpu_pcc_active  = 0u;
volatile uint32_t tb376fc_dpu_standby_dfps_switches = 0u;
volatile uint32_t tb376fc_dpu_s2idle_parks = 0u;
volatile uint32_t tb376fc_promo_mode = 0u;
volatile uint32_t tb376fc_promo_state = 0u;
volatile uint32_t tb376fc_promo_switches_120 = 0u;
volatile uint32_t tb376fc_promo_switches_60 = 0u;
volatile uint32_t tb376fc_promo_switches_30 = 0u;
volatile uint32_t tb376fc_promo_stylus_boosts = 0u;
volatile uint32_t tb376fc_promo_faults = 0u;
volatile uint32_t tb376fc_promo_last_skew = 0u;
void tb376fc_promo_request_boost(void);
}
extern "C" {
extern uint8_t * volatile tb376fc_cache_buf __attribute__((weak_import));
extern volatile uint32_t tb376fc_cache_ready __attribute__((weak_import));
extern volatile uint32_t tb376fc_cache_pull_busy __attribute__((weak_import));
bool tb376fc_fbcap_init(void);
void tb376fc_fbcap_arm_flips(uint32_t tag1, uint32_t dFlips1, uint32_t tag2, uint32_t dFlips2);
bool tb376fc_fbcap_capture_now(uint32_t tag);
uint32_t tb376fc_fbcap_finalize(void);
}
static void tb376fcFbCapSysctlRegisterIfAllowed(void);
namespace {
// FBCAP001 lossless scanout capture state: STRICTLY ZERO memory allocated
// unless tb376fc_fbcap_init() is explicitly invoked during verification!
// Note: XNU ARM64 caps kIOMemoryPageable single-map at kIOPageableMaxAllocSize=96 MiB
// (IOLib.cpp:133/944), so primary 128 MiB uses IOMallocAligned (kernel_map KMA_DATA_SHARED,
// non-contiguous physical pages -> single contiguous 128 MiB VA for Tb376fcUsbDebugLog)
// with automatic fallback to 96 MiB -> 64 MiB pageable.
static constexpr uint32_t kFbCapTargetBytes = 128u << 20;
static constexpr uint32_t kFbCapFallback96Bytes = 96u << 20;
static constexpr uint32_t kFbCapFallback64Bytes = 64u << 20;
static IOBufferMemoryDescriptor *gFbCapDesc = nullptr;
static IOMemoryMap *gFbCapMap = nullptr;
static uint8_t *gFbCapBuf = nullptr;
static uint32_t gFbCapCap = 0u;
static uint32_t gFbCapUsed = 0u;
static uint32_t gFbCapFrames = 0u;
static uint32_t gFbCapArmTag1 = 0u;
static uint32_t gFbCapArmFlip1 = 0u;
static uint32_t gFbCapArmTag2 = 0u;
static uint32_t gFbCapArmFlip2 = 0u;
static volatile uint32_t gFbCapInitBusy = 0u;
static uint32_t gDirectPendingStride = 0u;
static bool gDirectDeferredBootFlip = false;
// DPU QSEED4 scaler state (file-scope POD: 0 impact on NativeLegacyDisplay C2 ABI!)
static Tb376fcDpuScalerState gTb376fcDpuScaler = {};
struct Tb376fcDpuScalerMmioCtx {
    volatile uint32_t *mdp;
};
static uint32_t tb376fcDpuScalerMmioRead32(void *ctx, uint32_t mdpOff) {
    auto *m = static_cast<Tb376fcDpuScalerMmioCtx *>(ctx);
    const uint32_t v = m->mdp[mdpOff / 4u];
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}
static void tb376fcDpuScalerMmioWrite32(void *ctx, uint32_t mdpOff, uint32_t val) {
    auto *m = static_cast<Tb376fcDpuScalerMmioCtx *>(ctx);
    m->mdp[mdpOff / 4u] = val;
}
extern "C" void tb376fc_dpu_scaler_log_status(void) {
    const Tb376fcDpuScalerState &s = gTb376fcDpuScaler;
    if (s.req_mode == 0u && !s.plan.enabled) return;
    IOLog("[tb376fc-dpu-scale] status req=%u en=%u snap=%u st=%u stage=%u fail=(p%u,0x%x) dim=%ux%u->%ux%u prog=(%u,%u) "
          "v0=(ss=0x%x sxy=0x%x os=0x%x oxy=0x%x fmt=0x%x op=0x%x qv=0x%x qop=0x%x) "
          "v1=(ss=0x%x sxy=0x%x os=0x%x oxy=0x%x fmt=0x%x op=0x%x qv=0x%x qop=0x%x)\n",
          static_cast<unsigned>(s.req_mode),
          s.plan.enabled ? 1u : 0u,
          s.snapshot_valid ? 1u : 0u,
          static_cast<unsigned>(s.hw_state),
          static_cast<unsigned>(s.diag_stage),
          static_cast<unsigned>(s.diag_fail_pipe),
          static_cast<unsigned>(s.diag_fail_mask),
          static_cast<unsigned>(s.plan.src_w),
          static_cast<unsigned>(s.plan.src_h),
          static_cast<unsigned>(s.plan.dst_w),
          static_cast<unsigned>(s.plan.dst_h),
          static_cast<unsigned>(s.programs_scaled),
          static_cast<unsigned>(s.programs_native),
          static_cast<unsigned>(s.abl_snap[0].src_size),
          static_cast<unsigned>(s.abl_snap[0].src_xy),
          static_cast<unsigned>(s.abl_snap[0].out_size),
          static_cast<unsigned>(s.abl_snap[0].out_xy),
          static_cast<unsigned>(s.abl_snap[0].src_format),
          static_cast<unsigned>(s.abl_snap[0].src_op_mode),
          static_cast<unsigned>(s.abl_snap[0].qseed_hw_version),
          static_cast<unsigned>(s.abl_snap[0].qseed_op_mode),
          static_cast<unsigned>(s.abl_snap[1].src_size),
          static_cast<unsigned>(s.abl_snap[1].src_xy),
          static_cast<unsigned>(s.abl_snap[1].out_size),
          static_cast<unsigned>(s.abl_snap[1].out_xy),
          static_cast<unsigned>(s.abl_snap[1].src_format),
          static_cast<unsigned>(s.abl_snap[1].src_op_mode),
          static_cast<unsigned>(s.abl_snap[1].qseed_hw_version),
          static_cast<unsigned>(s.abl_snap[1].qseed_op_mode));
}
// Respring / sleep-wake reconciliation state (file-scope: 0 impact on NativeLegacyDisplay C2 size!)
static uint64_t gTb376fcLastPowerOffNs = 0ull;
static uint32_t gTb376fcClientOpenedSinceSleep = 0u;
static uint32_t gTb376fcBootLogoFixMode = 1u;
static uint32_t gTb376fcBootLogoAspectLogged = 0u;
static uint32_t gTb376fcUefiHandoffLogged = 0u;
// read-only pre-clean framebuffer probe state (file-scope: 0 impact on NativeLegacyDisplay C2 size!)
static constexpr uint32_t kPrecleanCapMaxBytes = 12u << 20;
static constexpr uint32_t kPrecleanShrinkMaxBytes = 4u << 20;
static Tb376fcPrecleanMetrics gTb376fcPreclean = {};
static uint32_t gTb376fcPrecleanLoggedOnce = 0u;
static IOBufferMemoryDescriptor *gPrecleanDesc = nullptr;
static IOMemoryMap *gPrecleanMap = nullptr;
static uint8_t *gPrecleanOwnedBuf = nullptr;
static size_t gPrecleanOwnedBytes = 0u;
static uint8_t *gPrecleanFrmPtr = nullptr;
static uint32_t gPrecleanFrmBytes = 0u;
static uint32_t gPrecleanCapW = 0u;
static uint32_t gPrecleanCapH = 0u;
static uint32_t gPrecleanCapUs = 0u;
static uint32_t gPrecleanReady = 0u;
static void tb376fcFreePrecleanCapBuf() {
    gPrecleanFrmPtr = nullptr;
    gPrecleanFrmBytes = 0u;
    if (gPrecleanOwnedBuf) {
        IOFreeData(gPrecleanOwnedBuf, gPrecleanOwnedBytes);
        gPrecleanOwnedBuf = nullptr;
        gPrecleanOwnedBytes = 0u;
    }
    if (gPrecleanMap) {
        OSSafeReleaseNULL(gPrecleanMap);
    }
    if (gPrecleanDesc) {
        (void)gPrecleanDesc->complete();
        OSSafeReleaseNULL(gPrecleanDesc);
    }
}
static void tb376fcLogPrecleanFb(bool onceOnly) {
    if (onceOnly && __atomic_exchange_n(&gTb376fcPrecleanLoggedOnce, 1u, __ATOMIC_ACQ_REL) != 0u) {
        return;
    }
    IOLog("[tb376fc-preclean-fb] top600=%u full=%u green=%u text=%u y=(%d..%d) top_y=%d\n",
          static_cast<unsigned>(gTb376fcPreclean.top600_nonblk),
          static_cast<unsigned>(gTb376fcPreclean.full_nonblk),
          static_cast<unsigned>(gTb376fcPreclean.green_px),
          static_cast<unsigned>(gTb376fcPreclean.text_px),
          static_cast<int>(gTb376fcPreclean.first_y),
          static_cast<int>(gTb376fcPreclean.last_y),
          static_cast<int>(gTb376fcPreclean.top600_last_y));
}
static void tb376fcRunPrecleanProbe(
    const volatile void *fbVa,
    uint64_t fbPa,
    uint64_t fbBytes,
    uint64_t rowBytes,
    uint32_t width,
    uint32_t height) {
    unsigned wantCap = 0u;
    (void)PE_parse_boot_argn("tb376fc-fbcap-preclean", &wantCap, sizeof(wantCap));
    if (wantCap != 1u) {
        // Strictly 0 B allocated when tb376fc-fbcap-preclean!=1!
        (void)tb376fcPrecleanScanAndCapture(
            fbVa, fbPa, fbBytes, rowBytes, width, height,
            &gTb376fcPreclean,
            nullptr, nullptr, nullptr, 0u,
            TB376FC_PRECLEAN_FBCAP_TAG, TB376FC_PRECLEAN_FALLBACK_HEIGHT,
            nullptr, nullptr, nullptr);
        return;
    }

    const uint64_t t0 = mach_absolute_time();
    const size_t twoRowsBytes = static_cast<size_t>(width) * 2u * sizeof(uint32_t);
    uint32_t *rowBuf = (width <= 16384u)
        ? static_cast<uint32_t *>(IOMallocData(twoRowsBytes))
        : nullptr;
    IOBufferMemoryDescriptor *desc = nullptr;
    IOMemoryMap *map = nullptr;
    uint8_t *frmBuf = nullptr;
    if (rowBuf) {
        const IOOptionBits opts = static_cast<IOOptionBits>(kIODirectionInOut) |
                                  static_cast<IOOptionBits>(kIOMemoryPageable) |
                                  static_cast<IOOptionBits>(kIOMapDefaultCache);
        desc = IOBufferMemoryDescriptor::inTaskWithOptions(
            nullptr, opts, static_cast<vm_size_t>(kPrecleanCapMaxBytes), 4096u);
        if (desc && desc->prepare() == kIOReturnSuccess) {
            map = desc->map(kIOMapAnywhere | kIOMapDefaultCache);
            if (map && map->getVirtualAddress() && map->getLength() >= kPrecleanCapMaxBytes) {
                frmBuf = reinterpret_cast<uint8_t *>(map->getVirtualAddress());
            } else {
                OSSafeReleaseNULL(map);
                (void)desc->complete();
                OSSafeReleaseNULL(desc);
            }
        } else {
            OSSafeReleaseNULL(desc);
        }
    }

    uint32_t frmBytes = 0u;
    uint32_t capH = 0u;
    uint64_t fnv64 = 0ull;
    (void)tb376fcPrecleanScanAndCapture(
        fbVa, fbPa, fbBytes, rowBytes, width, height,
        &gTb376fcPreclean,
        frmBuf ? rowBuf : nullptr,
        frmBuf ? (rowBuf + width) : nullptr,
        frmBuf, frmBuf ? kPrecleanCapMaxBytes : 0u,
        TB376FC_PRECLEAN_FBCAP_TAG, TB376FC_PRECLEAN_FALLBACK_HEIGHT,
        &frmBytes, &capH, &fnv64);
    if (rowBuf) {
        IOFreeData(rowBuf, twoRowsBytes);
        rowBuf = nullptr;
    }

    uint64_t ns = 0ull;
    absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
    const uint32_t us = static_cast<uint32_t>(ns / 1000ull);

    if (frmBuf && frmBytes > kFbCapFrameHdrBytes && frmBytes <= kPrecleanCapMaxBytes && capH > 0u) {
        fbcapWriteLe32(frmBuf + 44u, us);
        __atomic_store_n(&gPrecleanReady, 0u, __ATOMIC_RELEASE);
        tb376fcFreePrecleanCapBuf();
        uint8_t *shrunk = nullptr;
        if (frmBytes <= kPrecleanShrinkMaxBytes) {
            shrunk = static_cast<uint8_t *>(IOMallocData(static_cast<size_t>(frmBytes)));
        }
        if (shrunk) {
            for (uint32_t i = 0u; i < frmBytes; ++i) {
                shrunk[i] = frmBuf[i];
            }
            OSSafeReleaseNULL(map);
            (void)desc->complete();
            OSSafeReleaseNULL(desc);
            gPrecleanOwnedBuf = shrunk;
            gPrecleanOwnedBytes = static_cast<size_t>(frmBytes);
            gPrecleanFrmPtr = shrunk;
        } else {
            gPrecleanDesc = desc;
            gPrecleanMap = map;
            gPrecleanFrmPtr = frmBuf;
        }
        gPrecleanFrmBytes = frmBytes;
        gPrecleanCapW = width;
        gPrecleanCapH = capH;
        gPrecleanCapUs = us;
        __atomic_store_n(&gPrecleanReady, 1u, __ATOMIC_RELEASE);
    } else {
        OSSafeReleaseNULL(map);
        if (desc) {
            (void)desc->complete();
            OSSafeReleaseNULL(desc);
        }
    }
}
static inline uint64_t tb376fcNldNowNs() {
    uint64_t ns = 0ull;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}
static uint32_t tb376fcReadChosenDisplayRotation() {
    uint32_t rot = 0u;
    if (IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane)) {
        if (OSObject *obj = chosen->copyProperty("display-rotation")) {
            if (OSData *d = OSDynamicCast(OSData, obj)) {
                if (d->getLength() == 4u && d->getBytesNoCopy() != nullptr) {
                    const uint8_t *b = static_cast<const uint8_t *>(d->getBytesNoCopy());
                    rot = static_cast<uint32_t>(b[0]) |
                          (static_cast<uint32_t>(b[1]) << 8u) |
                          (static_cast<uint32_t>(b[2]) << 16u) |
                          (static_cast<uint32_t>(b[3]) << 24u);
                }
            } else if (OSNumber *n = OSDynamicCast(OSNumber, obj)) {
                rot = n->unsigned32BitValue();
            }
            obj->release();
        }
        chosen->release();
    }
    return rot;
}
}
extern "C" int tb376fc_dpu_display_start(void) __attribute__((weak_import));
extern "C" volatile int tb376fc_dpu_relocate_status __attribute__((weak_import));
extern "C" volatile uint64_t tb376fc_dpu_relocated_pa __attribute__((weak_import));
extern "C" volatile uint64_t tb376fc_uefi_pre_video_base __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_uefi_pre_video_h __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_uefi_pre_live_s1 __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_uefi_pre_src0 __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_uefi_pre_pipes __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_uefi_pre_out_w __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_uefi_pre_out_h __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_uefi_diag_valid __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_uefi_diag_version __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_uefi_diag_reloc __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_uefi_diag_step __attribute__((weak_import));
extern "C" volatile int32_t  tb376fc_uefi_diag_prc __attribute__((weak_import));
extern "C" volatile int32_t  tb376fc_uefi_diag_rrc __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_uefi_diag_h __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_uefi_ebs_fired __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_uefi_pre_ebs_top600 __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_uefi_pre_ebs_full __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_uefi_post_ebs_top600 __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_uefi_conout_drawn __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_uefi_conout_supp __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_uefi_raw_fpa __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_uefi_pre_spipe __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_uefi_post_spipe __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_uefi_flags __attribute__((weak_import));
extern "C" char tb376fc_uefi_conout_first[24] __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_early_fb_valid __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_early_fb_top600 __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_early_fb_full __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_early_fb_green __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_early_fb_text __attribute__((weak_import));
extern "C" volatile int32_t  tb376fc_early_fb_first_y __attribute__((weak_import));
extern "C" volatile int32_t  tb376fc_early_fb_last_y __attribute__((weak_import));
static void tb376fcLogUefiHandoff(const char *tag, bool onceOnly) {
    if (onceOnly && __atomic_exchange_n(&gTb376fcUefiHandoffLogged, 1u, __ATOMIC_ACQ_REL) != 0u) {
        return;
    }
    const char *t = tag ? tag : "?";
    const uint64_t preFb = (&tb376fc_uefi_pre_video_base) ? tb376fc_uefi_pre_video_base : 0ull;
    const uint32_t preH = (&tb376fc_uefi_pre_video_h) ? tb376fc_uefi_pre_video_h : 0u;
    const uint32_t liveS1 = (&tb376fc_uefi_pre_live_s1) ? tb376fc_uefi_pre_live_s1 : 0u;
    const uint32_t preSrc0 = (&tb376fc_uefi_pre_src0) ? tb376fc_uefi_pre_src0 : 0u;
    const uint32_t outW = (&tb376fc_uefi_pre_out_w) ? tb376fc_uefi_pre_out_w : 0u;
    const uint32_t outH = (&tb376fc_uefi_pre_out_h) ? tb376fc_uefi_pre_out_h : 0u;
    const uint32_t dValid = (&tb376fc_uefi_diag_valid) ? tb376fc_uefi_diag_valid : 0u;
    const uint32_t dVer = (&tb376fc_uefi_diag_version) ? tb376fc_uefi_diag_version : 0u;
    const uint32_t dReloc = (&tb376fc_uefi_diag_reloc) ? tb376fc_uefi_diag_reloc : 0u;
    const uint32_t dStep = (&tb376fc_uefi_diag_step) ? tb376fc_uefi_diag_step : 0u;
    const int32_t dPrc = (&tb376fc_uefi_diag_prc) ? tb376fc_uefi_diag_prc : -14;
    const int32_t dRrc = (&tb376fc_uefi_diag_rrc) ? tb376fc_uefi_diag_rrc : -14;
    const int xnuRc = (&tb376fc_dpu_relocate_status) ? tb376fc_dpu_relocate_status : -14;
    const uint32_t ebsFired = (&tb376fc_uefi_ebs_fired) ? tb376fc_uefi_ebs_fired : 0u;
    const uint32_t preEbsTop = (&tb376fc_uefi_pre_ebs_top600) ? tb376fc_uefi_pre_ebs_top600 : 0u;
    const uint32_t preEbsFull = (&tb376fc_uefi_pre_ebs_full) ? tb376fc_uefi_pre_ebs_full : 0u;
    const uint32_t postEbsTop = (&tb376fc_uefi_post_ebs_top600) ? tb376fc_uefi_post_ebs_top600 : 0u;
    const uint32_t conDrawn = (&tb376fc_uefi_conout_drawn) ? tb376fc_uefi_conout_drawn : 0u;
    const uint32_t conSupp = (&tb376fc_uefi_conout_supp) ? tb376fc_uefi_conout_supp : 0u;
    const uint32_t rawFpa = (&tb376fc_uefi_raw_fpa) ? tb376fc_uefi_raw_fpa : 0u;
    const uint32_t preSp = (&tb376fc_uefi_pre_spipe) ? tb376fc_uefi_pre_spipe : 0u;
    const uint32_t postSp = (&tb376fc_uefi_post_spipe) ? tb376fc_uefi_post_spipe : 0u;
    const uint32_t uFlags = (&tb376fc_uefi_flags) ? tb376fc_uefi_flags : 0u;
    const uint32_t eValid = (&tb376fc_early_fb_valid) ? tb376fc_early_fb_valid : 0u;
    const uint32_t eTop = (&tb376fc_early_fb_top600) ? tb376fc_early_fb_top600 : 0u;
    const uint32_t eFull = (&tb376fc_early_fb_full) ? tb376fc_early_fb_full : 0u;
    const uint32_t eGreen = (&tb376fc_early_fb_green) ? tb376fc_early_fb_green : 0u;
    const uint32_t eText = (&tb376fc_early_fb_text) ? tb376fc_early_fb_text : 0u;
    const int32_t eFirstY = (&tb376fc_early_fb_first_y) ? tb376fc_early_fb_first_y : -1;
    const int32_t eLastY = (&tb376fc_early_fb_last_y) ? tb376fc_early_fb_last_y : -1;
    IOLog("[tb376fc-uefi-handoff] tag=%s live_s1=%u pre_fb=0x%llx pre_h=%u src0=0x%x diag=%u reloc=%u step=%u rc=(%d,%d,%d) pre_ebs=(%u,%u) post_ebs=%u conout=(%u,%u)\n",
          t,
          static_cast<unsigned>(liveS1),
          static_cast<unsigned long long>(preFb),
          static_cast<unsigned>(preH),
          static_cast<unsigned>(preSrc0),
          static_cast<unsigned>(dValid),
          static_cast<unsigned>(dReloc),
          static_cast<unsigned>(dStep),
          static_cast<int>(dPrc),
          static_cast<int>(dRrc),
          xnuRc,
          static_cast<unsigned>(preEbsTop),
          static_cast<unsigned>(preEbsFull),
          static_cast<unsigned>(postEbsTop),
          static_cast<unsigned>(conDrawn),
          static_cast<unsigned>(conSupp));
    IOLog("[tb376fc-dpu-early-fb] tag=%s valid=%u top600=%u full=%u green=%u text=%u y=(%d..%d) v=%u ebs=%u out=%ux%u fpa=0x%x sp=(%x->%x) fl=0x%x\n",
          t,
          static_cast<unsigned>(eValid),
          static_cast<unsigned>(eTop),
          static_cast<unsigned>(eFull),
          static_cast<unsigned>(eGreen),
          static_cast<unsigned>(eText),
          static_cast<int>(eFirstY),
          static_cast<int>(eLastY),
          static_cast<unsigned>(dVer),
          static_cast<unsigned>(ebsFired),
          static_cast<unsigned>(outW),
          static_cast<unsigned>(outH),
          static_cast<unsigned>(rawFpa),
          static_cast<unsigned>(preSp),
          static_cast<unsigned>(postSp),
          static_cast<unsigned>(uFlags));
    if (conDrawn > 0u || (tb376fc_uefi_conout_first != nullptr && tb376fc_uefi_conout_first[0] != '\0')) {
        const char *firstStr = (tb376fc_uefi_conout_first != nullptr) ? tb376fc_uefi_conout_first : "";
        IOLog("[tb376fc-uefi-conout] tag=%s drawn=%u supp=%u first=\"%.23s\"\n",
              t,
              static_cast<unsigned>(conDrawn),
              static_cast<unsigned>(conSupp),
              firstStr);
    }
}
extern "C" int tb376fc_display_set_brightness(uint32_t level) __attribute__((weak_import));
extern "C" int tb376fc_bl_set_panel_power(uint32_t active) __attribute__((weak_import));
extern "C" void tb376fc_bl_on_display_client_open(void) __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_bl_ready __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_bl_level __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_bl_svc_requests __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_bl_svc_last_level __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_bl_svc_hw_writes __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_bl_svc_off_suppressed __attribute__((weak_import));
extern "C" volatile uint32_t tb376fc_bl_svc_restore_level __attribute__((weak_import));
static volatile uint32_t gTb376fcDisplayWakeInProgress = 0u;
extern "C" {
volatile uint32_t tb376fc_display_panel_powered = 1u;
volatile uint32_t tb376fc_display_power_sleeps = 0u;
volatile uint32_t tb376fc_display_power_wakes = 0u;
volatile uint32_t tb376fc_nld_iomfb_bl_props = 0u;
volatile uint32_t tb376fc_nld_client_opens = 0u;
volatile uint32_t tb376fc_nld_pwr_auto_heals = 0u;
uint32_t tb376fc_display_wake_in_progress(void) {
    return (__atomic_load_n(&gTb376fcDisplayWakeInProgress, __ATOMIC_ACQUIRE) != 0u) ? 1u : 0u;
}
}
static uint32_t tb376fcSavedBlLevel = 1372u;
static inline void tb376fcApplyPanelPowerBacklight(uint32_t powerState) {
    if (tb376fc_bl_set_panel_power) {
        (void)tb376fc_bl_set_panel_power(powerState ? 1u : 0u);
        return;
    }
    if (!tb376fc_display_set_brightness || !&tb376fc_bl_ready || !tb376fc_bl_ready) return;
    if (powerState == 0u) {
        if (&tb376fc_bl_level && tb376fc_bl_level > TB376FC_DISP_BL_FADE_FLOOR_LEVEL) tb376fcSavedBlLevel = tb376fc_bl_level;
        (void)tb376fc_display_set_brightness(0u);
    } else {
        uint32_t target = (tb376fcSavedBlLevel > TB376FC_DISP_BL_FADE_FLOOR_LEVEL) ? tb376fcSavedBlLevel : 1372u;
        (void)tb376fc_display_set_brightness(target);
    }
}
static inline int tb376fcNldCurrentConsole(PE_Video *out) {
    int rc = PE_current_console(out);
    if (rc == 0 && &tb376fc_dpu_relocate_status && &tb376fc_dpu_relocated_pa &&
        tb376fc_dpu_relocate_status == 0 && tb376fc_dpu_relocated_pa != 0ULL) {
        out->v_baseAddr = static_cast<unsigned long>(tb376fc_dpu_relocated_pa);
        out->v_width = 3504UL;
        out->v_height = 2190UL;
        out->v_rowBytes = 14016UL;
        out->v_depth = 32UL;
        out->v_rotate = 0;
        out->v_offset = 0UL;
        out->v_length = 30695040UL;
    }
    return rc;
}
#if defined(NATIVE_LEGACY_MACOS) && NATIVE_LEGACY_MACOS
#include <IOKit/IODeviceTreeSupport.h>
#include <libkern/OSKextLib.h>
#include <kern/thread.h>
#endif
extern "C" __attribute__((noreturn)) void native_legacy_backend_guard(unsigned,void *,void *);
extern "C" IOService *native_legacy_display_allocate(void);
extern "C" bool native_legacy_gop_mapping_observed(IOService *,IOMemoryMap *,uint32_t,uint32_t);
extern "C" void native_legacy_registration_observed(IOService *);
extern "C" void native_legacy_swap_stage(unsigned);
extern "C" void native_legacy_client_enter(task_t,uint32_t);
extern "C" void native_legacy_client_observed(IOReturn,IOUserClient *);
extern "C" void native_legacy_pm_observed(unsigned,IOReturn,unsigned long);
extern "C" IOMemoryDescriptor *native_legacy_surface_descriptor(OSObject *);
extern "C" uint64_t native_legacy_surface_width(OSObject *),native_legacy_surface_height(OSObject *);
extern "C" uint64_t native_legacy_surface_stride(OSObject *),native_legacy_surface_allocation(OSObject *);
extern "C" uint32_t native_legacy_surface_format(OSObject *),native_legacy_surface_planes(OSObject *);
extern "C" void native_legacy_frame_observed(unsigned kind,uint64_t count,uint64_t minx,uint64_t miny,uint64_t maxx,uint64_t maxy);
extern "C" void native_legacy_frame_colors_observed(const uint32_t *colors,const uint64_t *counts,uint64_t other);
extern "C" void native_legacy_swap_validation_observed(bool,unsigned,const void *,const void *);
// The surface of a rejected swap, as the validator read it: width, height, format, planes, stride, allocation, descriptor length.
extern "C" void native_legacy_surface_rejected(uint64_t,uint64_t,uint32_t,uint32_t,uint64_t,uint64_t,uint64_t);
extern "C" bool native_legacy_prepare_scanout(void);
extern "C" void native_legacy_transfer_observed(IOReturn,const void *,uint64_t);
extern "C" void native_legacy_copy_timing_observed(uint64_t ticks,uint64_t bytes);
extern "C" void native_legacy_retirement_observed(IOService *);
// GPU hand-off (boot-arg fb-gpu=1): the frame is offered to the privileged GPU client instead of being copied; the swap retires when the
// client reports the GPU copy done (native_legacy_gpu_complete). A refused offer or a failed copy uses the CPU copy below and is counted.
// format: NGP_BGRX8888, or for a half-float surface NGP_RGBA16F_LINEAR / NGP_RGBA16F_ENCODED (the client converts it on the GPU).
extern "C" bool native_legacy_gpu_offer(void *display,IOMemoryDescriptor *,uint64_t stride,uint32_t width,uint32_t height,uint32_t format);
// The compositor's swapped surfaces, for a display that fetches them itself: [0] distinct surfaces seen, [1] swaps checked; for the first four, at
// [2 + 3 * k]: allocation bytes, physical segments, largest segment (KiB). The pages are wired for the count and released.
extern "C" {volatile uint32_t native_legacy_surfaces[14];}
// Direct scanout (dpu-scanout=2): the display's two pipes fetch the compositor's surface through the display bank's window
// (NativeUfs native_ufs_dpu_map). [0] flips, [1] surfaces mapped, [2] map failures, [3] latches that took over 50 ms, [4] longest latch (us),
// [5] latch total (us, for the mean), [6] surfaces let go, [7] swaps that fell back to the copy, [8] flips back to the boot memory,
// [9] swaps held back until the GPU had written the frame (the compositor submits the swap when the command buffer is scheduled), [10] total
// and [11] longest wait (us), [12] waits that reached 250 ms, [13] waits of 8 ms or more (longer than a refresh at 120 Hz: the frame missed a flip).
extern "C" {volatile uint32_t native_legacy_direct[14];}
extern "C" bool native_adreno_fences(uint32_t *submitted,uint32_t *retired) __attribute__((weak_import));
extern "C" bool native_adreno_fences_detail(uint32_t *,uint32_t *,uint32_t *) __attribute__((weak_import));
extern "C" bool native_adreno_surface_fence(uint64_t first_pa,uint64_t mid_pa,uint64_t last_pa,NativeAdrenoSurfaceFenceInfo *info) __attribute__((weak_import));
extern "C" uint32_t tb376fcPerfTraceEnabled(void) __attribute__((weak_import));
extern "C" void tb376fcPerfTraceRecord(uint16_t type,uint32_t pid,uint16_t cpuFlags,uint32_t arg0,uint32_t arg1,uint64_t aux) __attribute__((weak_import));
extern "C" int cpu_number(void);
// The swap lifecycle: native_legacy_ring holds the newest native_legacy_ring_cap events (allocated at start: a static array of this size no longer fits the kernel's data segment), {[0] microseconds since boot (64 bit), [1] event << 56 | slot + 1 << 48 |
// swaps validated and not retired << 40 | GPU fences outstanding << 24 | the request's tag (24 bits)}. Events: 1 swap validated, 2 fence wait
// begun, 3 fence passed, 4 flipped to a slot, 5 latched, 6 retired, 7 offered to the GPU copy, 8 blank frame. native_legacy_snap is the 64
// events before the first swap whose validation to flip took over 100 ms (native_legacy_snap_count 1 once taken). native_legacy_swapstat:
// [0] swaps validated, [1] kicks, [2] kicks refused for a swap in flight (transferred), [3] refused while the display is not ready, [4] with no
// validated head, [5] direct flips refused for a latch in flight, [6] fence waits begun, [7] swaps that took the copy path, [8] blank frames,
// [9] flips, [10] latches, [11] retires, [12] validation to flip over 100 ms, [13] the longest (us), [14] their total (us), [15] most swaps
// validated and not yet retired.
extern "C" {volatile uint64_t native_legacy_center_half[2];}
extern "C" {volatile uint64_t (*native_legacy_ring)[2]=nullptr;volatile uint32_t native_legacy_ring_cap=0;volatile uint32_t native_legacy_ring_count;volatile uint64_t native_legacy_snap[64][2];volatile uint32_t native_legacy_snap_count;volatile uint32_t native_legacy_swapstat[16];}
// What the compositor presents and where each frame goes: swaps accepted with [0] plain 'BGRA', [1] one-plane compressed '&BGA', [2] half-float
// 'RGhA'; [3] swaps refused for the surface's format and [4] that format (the last one); frames [5] the display pipes fetch themselves (8-bit
// only), handed to the GPU client as [6] 8-bit and [7] half float, converted by the CPU as [8] 8-bit and [9] half float. A render server
// that takes the device for a virtual machine draws half float (QuartzCore's IOMFBDisplay::framebuffer_pixel_format), which the display pipes
// cannot fetch: every such frame costs one more full-screen pass.
extern "C" {volatile uint32_t native_legacy_formats[10];}
static inline void countFormat(unsigned index) {native_legacy_formats[index]=native_legacy_formats[index]+1;}
extern "C" uint32_t native_ufs_dpu_map(unsigned slot,const uint64_t *pages,unsigned count) __attribute__((weak_import));
extern "C" volatile uint32_t native_ufs_dpu_state __attribute__((weak_import));

// ============================================================================
// TB376FC APPS_SMMU Bank-2 4x32 MiB Direct Scanout Mapper
// Uses silicon-verified CB2 (0x15082000), existing L1[2] L2 table,
// and 64 contiguous 4 KiB L3 pages for slots 0..3 @ [0x82000000..0x89ffffff].
// Strictly preserves L2[0..15] (boot scanout 0x80000000) & L1[3] (splash).
// ============================================================================
#include <IOKit/IOBufferMemoryDescriptor.h>
#include "Tb376fcDpuLlcc.h"
extern "C" {
extern boolean_t pmap_valid_address(uint64_t physical);
extern vm_offset_t phystokv(uint64_t pa);
extern volatile int tb376fc_dpu_relocate_status __attribute__((weak_import));
extern volatile uint32_t tb376fc_dpu_relocated_iova __attribute__((weak_import));
volatile uint32_t tb376fc_dpu_direct_state = 0u;
volatile uint32_t tb376fc_dpu_llcc_active = 0u;
uint32_t tb376fc_dpu_llcc_is_active(void) {
    return __atomic_load_n(&tb376fc_dpu_llcc_active, __ATOMIC_ACQUIRE);
}
}

static IOMemoryMap *gTb376fcDpuCbMap = nullptr;
static volatile uint32_t *gTb376fcDpuCb = nullptr;
static IOMemoryMap *gTb376fcDpuVbifMap = nullptr;
static volatile uint32_t *gTb376fcDpuVbif = nullptr;
static uint32_t gTb376fcDpuLlccReq = 0u;
static bool gTb376fcDpuLlccActive = false;
static IOBufferMemoryDescriptor *gTb376fcDpuL3Desc = nullptr;
static uint64_t *gTb376fcDpuL2 = nullptr;
static uint64_t *gTb376fcDpuL3 = nullptr;
static uint64_t gTb376fcDpuL3Phys = 0ull;
static bool gTb376fcDpuDirectOk = false;
static IOLock *gTb376fcDpuCbLock = nullptr;
static IOBufferMemoryDescriptor *gTb376fcDpuExtL3Desc = nullptr;
static uint64_t *gTb376fcDpuExtL3 = nullptr;
static uint64_t gTb376fcDpuExtL3Phys = 0ull;

static inline void tb376fcDpuCleanDcache(const void *va, size_t len) {
    uintptr_t p = reinterpret_cast<uintptr_t>(va) & ~UINT64_C(63);
    const uintptr_t end = reinterpret_cast<uintptr_t>(va) + len;
    __asm__ volatile("dsb sy" ::: "memory");
    for (; p < end; p += 64u) {
        __asm__ volatile("dc cvac, %0" :: "r"(p) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

static IOLock *tb376fcDpuEnsureLock(IOLock **slot) {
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

static bool tb376fcDpuCbTlbSync(void) {
    if (!gTb376fcDpuCb) return false;
    gTb376fcDpuCb[0x618u / 4u] = 0u;  // S1_TLBIALL
    __asm__ volatile("dsb sy" ::: "memory");
    gTb376fcDpuCb[0x7f0u / 4u] = 0u;  // TLBSYNC
    __asm__ volatile("dsb sy" ::: "memory");
    for (uint32_t i = 0u; i < 4000u; ++i) {
        if ((gTb376fcDpuCb[0x7f4u / 4u] & 1u) == 0u) return true;
        IODelay(1);
    }
    return false;
}

extern "C" uint32_t tb376fc_dpu_direct_fsr(void) {
    if (!gTb376fcDpuCb) return 0xffffffffu;
    const uint32_t v = gTb376fcDpuCb[0x58u / 4u];
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}

// DISP-PACING-02: Log initial CB2_ACTLR/CB2_MAIR0/VBIF AMEMTYPE_CONF0/1 and,
// when opt-in `tb376fc-dpu-llcc=1` (or `=2`) is active, enable DPU Stage-1 WBWA/ISH
// coherency with GPU LLCC (SCID 9) matching stock TB376FC Android `dma-coherent`.
static void tb376fcDpuLlccInitAndConfigure(void) {
    if (!gTb376fcDpuCb) return;
    uint32_t reqArg = 0u;
    (void)PE_parse_boot_argn("tb376fc-dpu-llcc", &reqArg, sizeof(reqArg));
    const uint32_t reqMode = tb376fc_dpu_llcc_normalize_mode(reqArg);
    const uint32_t actlr0 = gTb376fcDpuCb[TB376FC_DPU_SMMU_CB_ACTLR_OFF / 4u];
    const uint32_t mair0  = gTb376fcDpuCb[TB376FC_DPU_SMMU_CB_MAIR0_OFF / 4u];
    __asm__ volatile("dsb ld" ::: "memory");

    if (!gTb376fcDpuVbifMap) {
        IODeviceMemory *vbifMem =
            IODeviceMemory::withRange(TB376FC_DPU_VBIF_BASE_PA, TB376FC_DPU_VBIF_MAP_BYTES);
        gTb376fcDpuVbifMap = vbifMem ? vbifMem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
        if (vbifMem) vbifMem->release();
        if (gTb376fcDpuVbifMap) {
            gTb376fcDpuVbif =
                reinterpret_cast<volatile uint32_t *>(gTb376fcDpuVbifMap->getVirtualAddress());
        }
    }
    const uint32_t c0_0 =
        gTb376fcDpuVbif ? gTb376fcDpuVbif[TB376FC_DPU_VBIF_AMEMTYPE_CONF0_OFF / 4u] : 0u;
    const uint32_t c1_0 =
        gTb376fcDpuVbif ? gTb376fcDpuVbif[TB376FC_DPU_VBIF_AMEMTYPE_CONF1_OFF / 4u] : 0u;
    __asm__ volatile("dsb ld" ::: "memory");

    uint32_t actlr1 = actlr0;
    uint32_t c0_1 = c0_0;
    uint32_t c1_1 = c1_0;
    if (reqMode != TB376FC_DPU_LLCC_MODE_OFF) {
        const uint32_t wantActlr = tb376fc_dpu_llcc_compute_actlr(actlr0);
        if (wantActlr != actlr0) {
            gTb376fcDpuCb[TB376FC_DPU_SMMU_CB_ACTLR_OFF / 4u] = wantActlr;
            __asm__ volatile("dsb sy" ::: "memory");
            (void)tb376fcDpuCbTlbSync();
        }
        actlr1 = gTb376fcDpuCb[TB376FC_DPU_SMMU_CB_ACTLR_OFF / 4u];
        __asm__ volatile("dsb ld" ::: "memory");

        if (gTb376fcDpuVbif) {
            const uint32_t wantC0 = tb376fc_dpu_llcc_compute_vbif_conf(c0_0);
            const uint32_t wantC1 = tb376fc_dpu_llcc_compute_vbif_conf(c1_0);
            if (wantC0 != c0_0) {
                gTb376fcDpuVbif[TB376FC_DPU_VBIF_AMEMTYPE_CONF0_OFF / 4u] = wantC0;
            }
            if (wantC1 != c1_0) {
                gTb376fcDpuVbif[TB376FC_DPU_VBIF_AMEMTYPE_CONF1_OFF / 4u] = wantC1;
            }
            if (wantC0 != c0_0 || wantC1 != c1_0) {
                __asm__ volatile("dsb sy" ::: "memory");
            }
            c0_1 = gTb376fcDpuVbif[TB376FC_DPU_VBIF_AMEMTYPE_CONF0_OFF / 4u];
            c1_1 = gTb376fcDpuVbif[TB376FC_DPU_VBIF_AMEMTYPE_CONF1_OFF / 4u];
            __asm__ volatile("dsb ld" ::: "memory");
        }
    }
    const bool active = tb376fc_dpu_llcc_evaluate_enable(
        reqMode, mair0, actlr1, gTb376fcDpuVbif != nullptr, c0_1, c1_1);
    gTb376fcDpuLlccReq = reqMode;
    gTb376fcDpuLlccActive = active;
    __atomic_store_n(&tb376fc_dpu_llcc_active, active ? 1u : 0u, __ATOMIC_RELEASE);
    IOLog("[tb376fc-dpu-llcc] init req=%u act=%u actlr=0x%x->0x%x mair0=0x%x vbif=(0x%x->0x%x,0x%x->0x%x)\n",
          static_cast<unsigned>(reqMode), active ? 1u : 0u,
          static_cast<unsigned>(actlr0), static_cast<unsigned>(actlr1),
          static_cast<unsigned>(mair0),
          static_cast<unsigned>(c0_0), static_cast<unsigned>(c0_1),
          static_cast<unsigned>(c1_0), static_cast<unsigned>(c1_1));
}

static void tb376fcDpuLlccReassertIfActive(void) {
    if (!gTb376fcDpuLlccActive || !gTb376fcDpuCb || !gTb376fcDpuVbif) return;
    if (gTb376fcDpuCbLock) IOLockLock(gTb376fcDpuCbLock);
    const uint32_t actlr = gTb376fcDpuCb[TB376FC_DPU_SMMU_CB_ACTLR_OFF / 4u];
    const uint32_t wantActlr = tb376fc_dpu_llcc_compute_actlr(actlr);
    if (gTb376fcDpuLlccReq == TB376FC_DPU_LLCC_MODE_STRICT && wantActlr != actlr) {
        gTb376fcDpuCb[TB376FC_DPU_SMMU_CB_ACTLR_OFF / 4u] = wantActlr;
        __asm__ volatile("dsb sy" ::: "memory");
        (void)tb376fcDpuCbTlbSync();
    }
    const uint32_t c0 = gTb376fcDpuVbif[TB376FC_DPU_VBIF_AMEMTYPE_CONF0_OFF / 4u];
    const uint32_t c1 = gTb376fcDpuVbif[TB376FC_DPU_VBIF_AMEMTYPE_CONF1_OFF / 4u];
    const uint32_t wantC0 = tb376fc_dpu_llcc_compute_vbif_conf(c0);
    const uint32_t wantC1 = tb376fc_dpu_llcc_compute_vbif_conf(c1);
    if (wantC0 != c0) {
        gTb376fcDpuVbif[TB376FC_DPU_VBIF_AMEMTYPE_CONF0_OFF / 4u] = wantC0;
    }
    if (wantC1 != c1) {
        gTb376fcDpuVbif[TB376FC_DPU_VBIF_AMEMTYPE_CONF1_OFF / 4u] = wantC1;
    }
    if (wantC0 != c0 || wantC1 != c1) {
        __asm__ volatile("dsb sy" ::: "memory");
    }
    if (gTb376fcDpuCbLock) IOLockUnlock(gTb376fcDpuCbLock);
}

static bool tb376fcDpuDirectInit(void) {
    if (gTb376fcDpuDirectOk) return true;
    if (!&tb376fc_dpu_relocate_status || tb376fc_dpu_relocate_status != 0 ||
        !&tb376fc_dpu_relocated_iova || tb376fc_dpu_relocated_iova != 0x80000000u) {
        tb376fc_dpu_direct_state = 1u;
        return false;
    }

    // 1. Read APPS_SMMU global header (0x15000000) to dynamically locate the display bank (SID 0x800)
    IODeviceMemory *hdrMem = IODeviceMemory::withRange(0x15000000ull, 0x10000ull);
    IOMemoryMap *hdrMap = hdrMem ? hdrMem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (hdrMem) hdrMem->release();
    if (!hdrMap) { tb376fc_dpu_direct_state = 2u; return false; }
    volatile uint32_t *hdr = reinterpret_cast<volatile uint32_t *>(hdrMap->getVirtualAddress());
    const uint32_t scr0 = hdr[0x000u / 4u];
    const uint32_t idr0 = hdr[0x020u / 4u];
    const uint32_t idr1 = hdr[0x024u / 4u];
    const uint32_t numCb = idr1 & 0xffu;
    const uint32_t numSmrg = idr0 & 0xffu;
    const bool exids = (((idr0 >> 8) & 1u) != 0u) && (((scr0 >> 3) & 1u) != 0u);
    const uint64_t pgSz = (idr1 & (1u << 31)) ? 0x10000ull : 0x1000ull;
    const uint64_t gPages = UINT64_C(1) << (((idr1 >> 28) & 7u) + 1u);
    int dispBank = -1;
    for (uint32_t s = 0u; s < numSmrg && s < 128u; ++s) {
        const uint32_t smr = hdr[(0x800u + 4u * s) / 4u];
        const uint32_t s2cr = hdr[(0xc00u + 4u * s) / 4u];
        const bool valid = exids ? ((s2cr & (1u << 10)) != 0u) : ((smr & (1u << 31)) != 0u);
        if (!valid) continue;
        const uint32_t sid = smr & 0x7fffu;
        if ((sid & 0x7fc0u) == 0x0800u && ((s2cr >> 16) & 3u) == 0u) {
            const uint32_t b = s2cr & 0xffu;
            if (b < numCb) { dispBank = static_cast<int>(b); break; }
        }
    }
    hdrMap->release();
    if (dispBank < 0) { tb376fc_dpu_direct_state = 3u; return false; }

    // 2. Map the display context bank (CB2 @ 0x15082000) persistently
    const uint64_t cbPa = 0x15000000ull + (gPages + static_cast<uint64_t>(dispBank)) * pgSz;
    IODeviceMemory *cbMem = IODeviceMemory::withRange(cbPa, pgSz);
    gTb376fcDpuCbMap = cbMem ? cbMem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (cbMem) cbMem->release();
    if (!gTb376fcDpuCbMap) { tb376fc_dpu_direct_state = 4u; return false; }
    gTb376fcDpuCb = reinterpret_cast<volatile uint32_t *>(gTb376fcDpuCbMap->getVirtualAddress());

    const uint32_t sctlr = gTb376fcDpuCb[0x00u / 4u];
    const uint32_t ttLo  = gTb376fcDpuCb[0x20u / 4u];
    const uint32_t ttHi  = gTb376fcDpuCb[0x24u / 4u];
    const uint32_t fsr   = gTb376fcDpuCb[0x58u / 4u];
    const uint64_t ttbr0 = (static_cast<uint64_t>(ttHi & 0xffffu) << 32) | ttLo;
    if ((sctlr & 1u) == 0u || (fsr & 0xc00001feu) != 0u || !ttbr0 || (ttbr0 & 0xfffu) != 0u || !pmap_valid_address(ttbr0)) {
        tb376fc_dpu_direct_state = 5u;
        return false;
    }

    uint64_t *l1 = reinterpret_cast<uint64_t *>(phystokv(ttbr0));
    if (!l1 || (l1[2] & 3ull) != 3ull) { tb376fc_dpu_direct_state = 6u; return false; }
    const uint64_t l2Pa = l1[2] & UINT64_C(0x0000fffffffff000);
    if (!pmap_valid_address(l2Pa)) { tb376fc_dpu_direct_state = 7u; return false; }
    uint64_t *l2 = reinterpret_cast<uint64_t *>(phystokv(l2Pa));
    if (!l2) { tb376fc_dpu_direct_state = 8u; return false; }
    for (uint32_t i = 16u; i < 80u; ++i) {
        if (l2[i] != 0ull) { tb376fc_dpu_direct_state = 9u; return false; }
    }

    // 3. Allocate 64 contiguous 4 KiB L3 pages (256 KiB, 36-bit DMA-safe) for 4x32 MiB direct slots
    const size_t l3Bytes = 64u * 4096u;
    const mach_vm_address_t mask36 = (UINT64_C(1) << 36) - UINT64_C(0x1000);
    const IOOptionBits opts = static_cast<IOOptionBits>(kIODirectionInOut) |
                              static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous);
    gTb376fcDpuL3Desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task, opts, l3Bytes, mask36);
    if (!gTb376fcDpuL3Desc || gTb376fcDpuL3Desc->prepare() != kIOReturnSuccess) {
        OSSafeReleaseNULL(gTb376fcDpuL3Desc);
        tb376fc_dpu_direct_state = 10u;
        return false;
    }
    IOByteCount segLen = 0u;
    const addr64_t l3Pa = gTb376fcDpuL3Desc->getPhysicalSegment(0u, &segLen, kIOMemoryMapperNone);
    void *l3Virt = gTb376fcDpuL3Desc->getBytesNoCopy();
    if (!l3Pa || (l3Pa & 0xfffu) != 0u || segLen < l3Bytes || !l3Virt ||
        l3Pa + l3Bytes > (UINT64_C(1) << 36) || (l3Pa < 0xff400000ull && l3Pa + l3Bytes > 0xfc800000ull)) {
        (void)gTb376fcDpuL3Desc->complete();
        OSSafeReleaseNULL(gTb376fcDpuL3Desc);
        tb376fc_dpu_direct_state = 11u;
        return false;
    }

    memset(l3Virt, 0, l3Bytes);
    tb376fcDpuCleanDcache(l3Virt, l3Bytes);

    // 4. Link L2[16..79] -> the 64 zeroed L3 pages ONCE (never touches L2[0..15] boot FB or L1[3] splash)
    for (uint32_t i = 0u; i < 64u; ++i) {
        l2[16u + i] = (static_cast<uint64_t>(l3Pa) + static_cast<uint64_t>(i) * 4096ull) | UINT64_C(0x3);
    }
    tb376fcDpuCleanDcache(&l2[16u], 64u * sizeof(uint64_t));
    if (!tb376fcDpuCbTlbSync()) {
        tb376fc_dpu_direct_state = 12u;
        return false;
    }

    gTb376fcDpuL2 = l2;
    gTb376fcDpuL3 = reinterpret_cast<uint64_t *>(l3Virt);
    gTb376fcDpuL3Phys = static_cast<uint64_t>(l3Pa);
    (void)tb376fcDpuEnsureLock(&gTb376fcDpuCbLock);
    tb376fcDpuLlccInitAndConfigure();
    gTb376fcDpuDirectOk = true;
    tb376fc_dpu_direct_state = 0x80000000u | static_cast<uint32_t>(dispBank);
    IOLog("[tb376fc-dpu-dir] INIT OK bank=%d cb=0x%llx l2_pa=0x%llx l3_pa=0x%llx window=[0x82000000..0x89ffffff]\n",
          dispBank, static_cast<unsigned long long>(cbPa), static_cast<unsigned long long>(l2Pa),
          static_cast<unsigned long long>(l3Pa));
    return true;
}

extern "C" void tb376fc_a825_mark_dpu_scanout_pa(uint64_t pa0);
extern "C" bool tb376fc_a825_mark_dpu_scanout_llcc_pa(uint64_t pa0);
extern "C" void tb376fc_a825_set_dpu_latch_pending(bool pending, uint64_t shownPa0);
static uint32_t tb376fcDpuDirectMap(unsigned slot, const uint64_t *pages, unsigned count) {
    if (!gTb376fcDpuDirectOk || !gTb376fcDpuL3 || slot >= 4u || !pages || count == 0u || count > 8192u) return 0u;
    for (unsigned i = 0u; i < count; ++i) {
        const uint64_t pa = pages[i];
        if (!pa || (pa & 0xfffu) != 0u || pa >= (UINT64_C(1) << 36) ||
            (pa >= 0xfc800000ull && pa < 0xff400000ull)) {
            return 0u;
        }
    }
    if (gTb376fcDpuCbLock) IOLockLock(gTb376fcDpuCbLock);
    // Exact SM8735 DPU Stage-1 4K leaf PTE: RO+UNPRIV, AF=1, PXN|UXN;
    // NC+OSH (0x6c7) by default, or WBWA+ISH (0x7c3) when `tb376fc-dpu-llcc` is active.
    const uint64_t kLeaf = tb376fc_dpu_llcc_select_leaf_pte(gTb376fcDpuLlccActive);
    uint64_t *slotL3 = gTb376fcDpuL3 + static_cast<size_t>(slot) * 8192u;
    for (unsigned i = 0u; i < count; ++i) {
        slotL3[i] = (pages[i] & UINT64_C(0x0000fffffffff000)) | kLeaf;
    }
    for (unsigned i = count; i < 8192u; ++i) {
        slotL3[i] = 0ull;
    }
    tb376fcDpuCleanDcache(slotL3, 8192u * sizeof(uint64_t));
    const bool tlbOk = tb376fcDpuCbTlbSync();
    const uint32_t fsr = tb376fc_dpu_direct_fsr();
    if (gTb376fcDpuCbLock) IOLockUnlock(gTb376fcDpuCbLock);
    if (!tlbOk || (fsr & 0xc00001feu) != 0u) return 0u;
    const uint32_t iova = 0x82000000u + slot * 0x02000000u;
    IOLog("[tb376fc-dpu-dir] mapped slot=%u iova=0x%08x pages=%u pa0=0x%llx fsr=0x%x llcc=%u\n",
          slot, iova, count, static_cast<unsigned long long>(pages[0]), fsr,
          gTb376fcDpuLlccActive ? 1u : 0u);
    return iova;
}

// ============================================================================
// Strong Disjoint External DP CB2 Mapper
// Maps external DP slots 0..3 into CB2 L1[2] L2[128..191] = [0x90000000..0x97ffffff],
// 100% disjoint from internal L2[0..79] and splash L1[3], lazy-allocated on first call
// (0 allocations during normal internal-only boot, 0 WC-unsafe builtins, c2_idx invariant).
// ============================================================================
extern "C" int tb376fc_dpu_cb2_map_ext(uint32_t slot, const uint64_t *pages, uint32_t count) {
    if (!gTb376fcDpuDirectOk || !gTb376fcDpuL2 || !gTb376fcDpuCb) {
        return -19; // NOT_READY
    }
    if (slot >= 4u || count > 8192u || (count > 0u && !pages)) {
        return -22; // EINVAL
    }
    for (uint32_t i = 0u; i < count; ++i) {
        const uint64_t pa = pages[i];
        if (!pa || (pa & 0xfffu) != 0u || pa >= (UINT64_C(1) << 36) ||
            (pa >= 0xfc800000ull && pa < 0xff400000ull) ||
            (pa >= UINT64_C(0x9f4110000) && pa < UINT64_C(0xa00000000))) {
            return -13; // FORBIDDEN_PA
        }
    }
    if (gTb376fcDpuCbLock) IOLockLock(gTb376fcDpuCbLock);
    if (!gTb376fcDpuExtL3) {
        if (count == 0u) {
            if (gTb376fcDpuCbLock) IOLockUnlock(gTb376fcDpuCbLock);
            return 0;
        }
        // Strictly verify L2[128..191] are untouched before linking external DP L3 tables
        for (uint32_t i = 128u; i < 192u; ++i) {
            if (gTb376fcDpuL2[i] != 0ull) {
                if (gTb376fcDpuCbLock) IOLockUnlock(gTb376fcDpuCbLock);
                return -16; // EBUSY
            }
        }
        const size_t l3Bytes = 64u * 4096u;
        const mach_vm_address_t mask36 = (UINT64_C(1) << 36) - UINT64_C(0x1000);
        const IOOptionBits opts = static_cast<IOOptionBits>(kIODirectionInOut) |
                                  static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous);
        IOBufferMemoryDescriptor *desc =
            IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task, opts, l3Bytes, mask36);
        if (!desc || desc->prepare() != kIOReturnSuccess) {
            OSSafeReleaseNULL(desc);
            if (gTb376fcDpuCbLock) IOLockUnlock(gTb376fcDpuCbLock);
            return -12; // ENOMEM
        }
        IOByteCount segLen = 0u;
        const addr64_t l3Pa = desc->getPhysicalSegment(0u, &segLen, kIOMemoryMapperNone);
        void *l3Virt = desc->getBytesNoCopy();
        if (!l3Pa || (l3Pa & 0xfffu) != 0u || segLen < l3Bytes || !l3Virt ||
            l3Pa + l3Bytes > (UINT64_C(1) << 36) ||
            (l3Pa < 0xff400000ull && l3Pa + l3Bytes > 0xfc800000ull) ||
            (l3Pa < UINT64_C(0xa00000000) && l3Pa + l3Bytes > UINT64_C(0x9f4110000))) {
            (void)desc->complete();
            OSSafeReleaseNULL(desc);
            if (gTb376fcDpuCbLock) IOLockUnlock(gTb376fcDpuCbLock);
            return -13; // FORBIDDEN_PA
        }
        volatile uint64_t *z = reinterpret_cast<volatile uint64_t *>(l3Virt);
        for (size_t i = 0u; i < (l3Bytes / sizeof(uint64_t)); ++i) {
            z[i] = 0ull;
        }
        tb376fcDpuCleanDcache(l3Virt, l3Bytes);
        for (uint32_t i = 0u; i < 64u; ++i) {
            gTb376fcDpuL2[128u + i] =
                (static_cast<uint64_t>(l3Pa) + static_cast<uint64_t>(i) * 4096ull) | UINT64_C(0x3);
        }
        tb376fcDpuCleanDcache(&gTb376fcDpuL2[128u], 64u * sizeof(uint64_t));
        gTb376fcDpuExtL3Desc = desc;
        gTb376fcDpuExtL3 = reinterpret_cast<uint64_t *>(l3Virt);
        gTb376fcDpuExtL3Phys = static_cast<uint64_t>(l3Pa);
    }
    const uint64_t kLeaf = tb376fc_dpu_llcc_select_leaf_pte(gTb376fcDpuLlccActive);
    volatile uint64_t *slotL3 = gTb376fcDpuExtL3 + static_cast<size_t>(slot) * 8192u;
    for (uint32_t i = 0u; i < count; ++i) {
        slotL3[i] = (pages[i] & UINT64_C(0x0000fffffffff000)) | kLeaf;
    }
    for (uint32_t i = count; i < 8192u; ++i) {
        slotL3[i] = 0ull;
    }
    tb376fcDpuCleanDcache(gTb376fcDpuExtL3 + static_cast<size_t>(slot) * 8192u, 8192u * sizeof(uint64_t));
    const bool tlbOk = tb376fcDpuCbTlbSync();
    const uint32_t fsr = tb376fc_dpu_direct_fsr();
    if (gTb376fcDpuCbLock) IOLockUnlock(gTb376fcDpuCbLock);
    if (!tlbOk || (fsr & 0xc00001feu) != 0u) {
        return -5; // EIO
    }
    const uint32_t iova = 0x90000000u + slot * 0x02000000u;
    IOLog("[tb376fc-dpu-dir] ext-map slot=%u iova=0x%08x pages=%u fsr=0x%x llcc=%u\n",
          slot, iova, count, fsr, gTb376fcDpuLlccActive ? 1u : 0u);
    return 0;
}


// ============================================================================
// Display 120 Hz Engine: TB376FC SM8735 Physical 120 Hz Zero-Underrun Parity
// Ground-truth verified on live Stock Android 16 (hw-facts/android16-120hz-dpu.json,
// clk-qcom.ko, dispcc-tuna.ko, msm_drm.ko, cmd-db.txt):
//   1. Active-Only RPMh display floor on apps_rsc-drv-2 (0x17a20000, independent of GPU GMU):
//      ARC mmcx.lvl=6 (NOM_L1 320) + mx.lvl=9 (TURBO 384, preserves Audio vote);
//      BCM MC0=0x50000 + SH0=0x50004 + MM0=0x50028 (6,672,982 kB/s AB, 2,500,000 kB/s IB).
//      Also re-asserted once at flip #1 & #256 so Wi-Fi/Audio early-boot votes never downgrade it.
//   2. DISP_CC_PLL0 (0x0af00000 LUCID_EVO) glitch-free dynamic slew to 1800 MHz (L=0x5d, A=0xc000)
//      + DISP_CC_MDSS_MDP_CLK_SRC (0x0af08150/8154) = src=1, pre_div=5 (div 3.0 => 600 MHz).
//   3. SSPP_VIG0 (0x0ae05000) & SSPP_VIG1 (0x0ae07000) DPU 9.2 QoS LUTs & CDP_CNTL_REC0/1
//      (+0x60=0xffff, +0x64=0xfff0, +0x6c=1, +0x74=0x44556666, +0x78=0x00112233, +0x134/+0x13c=0xf;
//       NEVER writes +0xa4 CURRENT_SRC0_ADDR!).
//   4. Exact Android 16 120 Hz INTF1/INTF2 timing parity: KEEP INTF_CONFIG (+0x004) BIT(31) SET
//      (0x80800000), PROG_FETCH_START (+0x170) = 0x00173911, PROG_DR_START (+0x420) = 0x00000987,
//      VSYNC_PERIOD_F0 (+0x00c) = 0x00173b80, DSI0/1 +0x02c = 0x0987026f.
//   5. Post-120Hz-settle sticky INTF1/2 underrun clear (+0x1c8 W1C & +0x0b0 reset_counter)
//      and live post-clear underrun count + ufln_post tracking across [tb376fc-dfps-diag],
//      [tb376fc-dpu-early], and [tb376fc-stage].
// ============================================================================
extern "C" {
boolean_t ml_set_interrupts_enabled(boolean_t enable);
volatile uint32_t tb376fc_dfps_active_hz = 0u;
volatile uint32_t tb376fc_dfps_state = 0u;
volatile uint32_t tb376fc_dfps_pre_hz = 0u;
volatile uint32_t tb376fc_dfps_post_hz = 0u;
volatile uint32_t tb376fc_dfps_uflow0 = 0u;      // Live post-clear INTF1 underrun count (read by S2Idle diagnostics)
volatile uint32_t tb376fc_dfps_uflow1 = 0u;      // Live post-clear INTF2 underrun count (read by S2Idle diagnostics)
volatile uint32_t tb376fc_dfps_uf_cnt0 = 0u;
volatile uint32_t tb376fc_dfps_uf_cnt1 = 0u;
volatile uint32_t tb376fc_dfps_ufln_post0 = TB376FC_DISP_INTF_UNDERRUN_NONE;
volatile uint32_t tb376fc_dfps_ufln_post1 = TB376FC_DISP_INTF_UNDERRUN_NONE;
volatile uint32_t tb376fc_dfps_ufln_raw0 = TB376FC_DISP_INTF_UNDERRUN_NONE;
volatile uint32_t tb376fc_dfps_ufln_raw1 = TB376FC_DISP_INTF_UNDERRUN_NONE;
volatile uint32_t tb376fc_dfps_rpmh_ok = 0u;
volatile uint32_t tb376fc_dfps_rpmh_reasserts = 0u;
volatile uint32_t tb376fc_dfps_clk_ok = 0u;
volatile uint32_t tb376fc_dfps_qos_ok = 0u;
volatile uint32_t tb376fc_dfps_pre_skew = 0u;
volatile uint32_t tb376fc_dfps_post_skew = 0u;
volatile uint32_t tb376fc_dfps_old_cfg = 0u;
volatile uint32_t tb376fc_dfps_new_cfg = 0u;
volatile uint32_t tb376fc_dfps_old_pfs = 0u;
volatile uint32_t tb376fc_dfps_new_pfs = 0u;
volatile uint32_t tb376fc_dfps_old_ufcolor = 0u;
volatile uint32_t tb376fc_dfps_dsi0_bc = 0u;
volatile uint32_t tb376fc_dfps_dsi0_a4 = 0u;
volatile uint32_t tb376fc_disp_fence_late_caught = 0u;
volatile uint32_t tb376fc_disp_fence_surf_hits = 0u;
volatile uint32_t tb376fc_disp_fence_overshoot_saved = 0u;
volatile uint32_t tb376fc_disp_fence_late_surf_promotes = 0u;
volatile uint32_t tb376fc_disp_llcc_scanout_marks = 0u;
volatile uint32_t tb376fc_disp_vblank_spins = 0u;
volatile uint32_t tb376fc_disp_vblank_timeouts = 0u;
volatile uint32_t tb376fc_boot_clean_ok = 0u;
static bool gTb376fcLatchCoarseUsed = false;
static uint32_t gTb376fcLatchCoarseCount = 0u;
static uint32_t gTb376fcLatchFineCount = 0u;
// Strictly file-scope POD pacing & PerfTrace state (0 bytes added to NativeLegacyDisplay -> c2_idx == 6).
struct Tb376fcDispSlotPacingMeta {
    uint64_t firstPa;
    uint64_t midPa;
    uint64_t lastPa;
    uint32_t lastFlippedFence;
    uint32_t lastFlipSeq;
    uint32_t flipsSinceMap;
    uint8_t  hasLastFlippedFence;
    uint8_t  reserved[3];
};
static Tb376fcDispSlotPacingMeta gDispSlotPacing[4] = {};
static Tb376fcDispSwapFenceState gDispFenceState = {};
static Tb376fcDispSwapFenceState gDispEarlyFenceState = {};
static uint32_t gDispLastLatchPollUs = 0u;
static uint64_t gDispLastVsyncReportedTs = 0ull;
static uint64_t gDispVsyncFrameCount = 0ull;
static uint32_t gDispPendingFlipSwapId = 0u;
static uint32_t gDispPendingFlipSurfId = 0u;
static uint32_t gDispPendingFlipFence = 0u;
static uint32_t gDispEarlyFenceSwapId = 0u;
static uint32_t gDispEarlyFenceSurfId = 0u;
static uint32_t gDispEarlyFenceW = 0u;
static uint32_t gDispEarlyFenceH = 0u;
static uint32_t gDispEarlyFenceFmt = 0u;
static uint32_t gDispLastFlipGpuWaitUs = 0u;
static uint32_t gDispLastFlipExitLine = 0u;
static bool gDispLastFlipUsedSurfFence = false;
static bool gDispLastFlipCaughtLate = false;
static bool gDispLastFlipVblankSpun = false;
static bool gDispLatchCoarseWasUsed = false;

static inline bool tb376fcDispPerfTraceOn(void) {
    return (&tb376fcPerfTraceEnabled != nullptr) &&
           (&tb376fcPerfTraceRecord != nullptr) &&
           (tb376fcPerfTraceEnabled() != 0u);
}
static inline uint32_t tb376fcDispCurCpuId(void) {
    return static_cast<uint32_t>(cpu_number()) & 0x0Fu;
}

static volatile uint64_t gTb376fcDisp0LastSurfKey = 0ull;
static volatile uint32_t gTb376fcDisp0LastWidth   = 0u;
static volatile uint32_t gTb376fcDisp0LastHeight  = 0u;
static volatile uint32_t gTb376fcDisp0LastStride  = 0u;
static volatile uint32_t gTb376fcDisp0LastFormat  = 0u;
static volatile uint32_t gTb376fcDisp0LastCrc     = 0u;
static volatile uint32_t gTb376fcDisp0LastNz      = 0u;

void tb376fc_disp0_rot_diag_snapshot(uint32_t out[8]) {
    if (!out) return;
    out[0] = native_legacy_direct[0];
    out[1] = native_legacy_direct[7];
    out[2] = native_legacy_direct[3];
    out[3] = tb376fc_dpu_direct_fsr();
    out[4] = tb376fc_dfps_active_hz;
    out[5] = (tb376fc_promo_switches_120 & 0xffffu) | ((tb376fc_promo_switches_60 & 0xffffu) << 16u);
    out[6] = (tb376fc_dfps_uflow0 & 0xffffu) | ((tb376fc_dfps_uflow1 & 0xffffu) << 16u);
    out[7] = native_legacy_direct[9];
}

void tb376fc_disp0_surface_snapshot(uint64_t *outSurfKey, uint32_t outMeta[8]) {
    if (outSurfKey) {
        *outSurfKey = __atomic_load_n(&gTb376fcDisp0LastSurfKey, __ATOMIC_ACQUIRE);
    }
    if (outMeta) {
        outMeta[0] = __atomic_load_n(&gTb376fcDisp0LastWidth,  __ATOMIC_RELAXED);
        outMeta[1] = __atomic_load_n(&gTb376fcDisp0LastHeight, __ATOMIC_RELAXED);
        outMeta[2] = __atomic_load_n(&gTb376fcDisp0LastStride, __ATOMIC_RELAXED);
        outMeta[3] = __atomic_load_n(&gTb376fcDisp0LastFormat, __ATOMIC_RELAXED);
        outMeta[4] = __atomic_load_n(&gTb376fcDisp0LastCrc,    __ATOMIC_RELAXED);
        outMeta[5] = __atomic_load_n(&gTb376fcDisp0LastNz,     __ATOMIC_RELAXED);
        outMeta[6] = native_legacy_direct[0];
        outMeta[7] = tb376fc_dpu_direct_fsr();
    }
}

__attribute__((weak)) void tb376fc_otg_ring_log(
    uint8_t src, uint8_t evt, uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3) {
    (void)src; (void)evt; (void)a0; (void)a1; (void)a2; (void)a3;
}
}

static Tb376fcDispUnderrunTracker gTb376fcDispUfTracker = {};
static uint32_t gTb376fcDfpsBootHz = 0u;

static inline uint32_t tb376fcDfpsRd(volatile uint32_t *base, uint32_t off) {
    const uint32_t v = base[off >> 2];
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}

static inline void tb376fcDfpsWr(volatile uint32_t *base, uint32_t off, uint32_t val) {
    base[off >> 2] = val;
    __asm__ volatile("dsb st" ::: "memory");
}

static uint32_t tb376fcDispMmioRd32(void *ctx, uint32_t off) {
    return tb376fcDfpsRd(reinterpret_cast<volatile uint32_t *>(ctx), off);
}

static void tb376fcDispMmioWr32(void *ctx, uint32_t off, uint32_t val) {
    tb376fcDfpsWr(reinterpret_cast<volatile uint32_t *>(ctx), off, val);
}

static void tb376fcDispDelayUs(void *, uint32_t us) {
    IODelay(us);
}

static void tb376fcDispSleepMs(void *, uint32_t ms) {
    IOSleep(ms);
}

static bool tb376fcDispVoteRpmhFloorOnce(const char *tag, bool *outArcOk) {
    if (outArcOk) *outArcOk = false;
    unsigned rpmhArg = 1u;
    PE_parse_boot_argn("tb376fc-dfps-rpmh", &rpmhArg, sizeof(rpmhArg));
    if (rpmhArg == 0u) return false;

    IODeviceMemory *m = IODeviceMemory::withRange(TB376FC_DISP_APPS_RSC_DRV2_PA, TB376FC_DISP_APPS_RSC_DRV2_SIZE);
    IOMemoryMap *mp = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (m) m->release();
    if (!mp) {
        IOLog("[tb376fc-dfps-rpmh] tag=%s map_fail\n", tag ? tag : "?");
        return false;
    }

    Tb376fcDispMmioOps rscIo = {
        reinterpret_cast<void *>(mp->getVirtualAddress()),
        tb376fcDispMmioRd32,
        tb376fcDispMmioWr32,
        tb376fcDispDelayUs,
    };
    Tb376fcDispRpmhFloorResult res = {};
    const bool ok = tb376fcDispVoteDisplayRpmhFloor(&rscIo, 0ULL, 0ULL, 50000U, &res);
    mp->release();
    if (outArcOk) *outArcOk = res.arcOk;
    if (ok) tb376fc_dfps_rpmh_ok = 1u;
    IOLog("[tb376fc-dfps-rpmh] tag=%s ok=%u arc=%u bcm=%u rsc=0x%x(v%u) tcs=(%u,%u) mc0=0x%x sh0=0x%x mm0=0x%x\n",
          tag ? tag : "?", ok ? 1u : 0u, res.arcOk ? 1u : 0u, res.bcmOk ? 1u : 0u,
          res.rscId, res.majorVer, res.chosenTcsArc, res.chosenTcsBcm,
          res.mc0Word, res.sh0Word, res.mm0Word);
    return ok;
}

static void tb376fcDispSyncUnderrunGlobals(void) {
    tb376fc_dfps_uf_cnt0 = gTb376fcDispUfTracker.postCount[0];
    tb376fc_dfps_uf_cnt1 = gTb376fcDispUfTracker.postCount[1];
    tb376fc_dfps_uflow0 = gTb376fcDispUfTracker.postCount[0];
    tb376fc_dfps_uflow1 = gTb376fcDispUfTracker.postCount[1];
    tb376fc_dfps_ufln_post0 = gTb376fcDispUfTracker.postUfln[0];
    tb376fc_dfps_ufln_post1 = gTb376fcDispUfTracker.postUfln[1];
    tb376fc_dfps_ufln_raw0 = gTb376fcDispUfTracker.rawUfln[0];
    tb376fc_dfps_ufln_raw1 = gTb376fcDispUfTracker.rawUfln[1];
}

static void tb376fcDispPollLiveUnderrunsFromMdp(volatile uint32_t *mdp) {
    if (!mdp || !gTb376fcDispUfTracker.initialized) return;
    // Relative to mdp (0x0ae01000): INTF1=+0x35000, INTF2=+0x36000
    Tb376fcDispMmioOps i1Io = {
        const_cast<uint32_t *>(mdp + (0x35000U >> 2)),
        tb376fcDispMmioRd32, tb376fcDispMmioWr32, tb376fcDispDelayUs
    };
    Tb376fcDispMmioOps i2Io = {
        const_cast<uint32_t *>(mdp + (0x36000U >> 2)),
        tb376fcDispMmioRd32, tb376fcDispMmioWr32, tb376fcDispDelayUs
    };
    (void)tb376fcDispUnderrunPollLive(&i1Io, &i2Io, &gTb376fcDispUfTracker);
    tb376fcDispSyncUnderrunGlobals();
}

static uint32_t tb376fcDfpsMeasureHz(volatile uint32_t *intf1, uint32_t sampleMs) {
    const uint32_t f0 = tb376fcDfpsRd(intf1, 0x0acu);
    const uint64_t t0 = mach_absolute_time();
    IOSleep(sampleMs);
    const uint32_t f1 = tb376fcDfpsRd(intf1, 0x0acu);
    const uint64_t t1 = mach_absolute_time();
    uint64_t ns = 0ull;
    absolutetime_to_nanoseconds(t1 - t0, &ns);
    if (ns < 10000000ull || f1 <= f0) return 0u;
    const uint64_t df = static_cast<uint64_t>(f1 - f0);
    return static_cast<uint32_t>((df * UINT64_C(1000000000) + (ns >> 1)) / ns);
}

static uint32_t tb376fcDfpsMeasureSkew(volatile uint32_t *intf1, volatile uint32_t *intf2, uint32_t vtotal) {
    uint32_t maxSkew = 0u;
    for (unsigned s = 0u; s < 3u; ++s) {
        const boolean_t prevIrq = ml_set_interrupts_enabled(FALSE);
        const uint32_t l1 = intf1[0x0b0u >> 2] & 0xffffu;
        const uint32_t l2 = intf2[0x0b0u >> 2] & 0xffffu;
        __asm__ volatile("dsb ld" ::: "memory");
        ml_set_interrupts_enabled(prevIrq);
        uint32_t d = (l1 >= l2) ? (l1 - l2) : (l2 - l1);
        if (vtotal > 0u && d > (vtotal >> 1)) d = vtotal - d;
        if (d > maxSkew) maxSkew = d;
        if (s + 1u < 3u) IODelay(200);
    }
    return maxSkew;
}

static void tb376fcDfpsWaitActiveWindow(volatile uint32_t *intf1) {
    for (uint32_t i = 0u; i < 300u; ++i) {
        const uint32_t line = tb376fcDfpsRd(intf1, 0x0b0u) & 0xffffu;
        if (line >= 400u && line <= 1400u) return;
        IODelay(100);
    }
}

static void tb376fcDfpsProgram(
    volatile uint32_t *dsi0, volatile uint32_t *dsi1,
    volatile uint32_t *intf1, volatile uint32_t *intf2,
    volatile uint32_t *ctl0,
    uint32_t dsiTot, uint32_t intfVp,
    const uint32_t intfCfg[2], const uint32_t pfs[2],
    const uint32_t drStart[2]) {
    uint32_t fcBefore = 0u;
    // Acquire safe mid-active window and execute ALL Dual-DSI + Dual-INTF + CTL0
    // writes back-to-back with IRQs masked (< 5 us) so DSI0/DSI1 and INTF1/INTF2
    // ALWAYS latch on the exact same VSYNC boundary with 0-line phase skew.
    for (unsigned attempt = 0u; attempt < 6u; ++attempt) {
        tb376fcDfpsWaitActiveWindow(intf1);
        const boolean_t prevIrq = ml_set_interrupts_enabled(FALSE);
        const uint32_t line = intf1[0x0b0u >> 2] & 0xffffu;
        if (attempt + 1u < 6u && (line < 350u || line > 1650u)) {
            ml_set_interrupts_enabled(prevIrq);
            IODelay(100);
            continue;
        }
        fcBefore = intf1[0x0acu >> 2];

        // 1. DSI0 (master) + DSI1 (slave): dsi_ctrl_async_timing_update() back-to-back
        dsi0[0x1e8u >> 2] = 1u;          // DSI_TIMING_DB_MODE = 1
        dsi1[0x1e8u >> 2] = 1u;
        dsi0[0x02cu >> 2] = dsiTot;      // DSI_VIDEO_MODE_TOTAL
        dsi1[0x02cu >> 2] = dsiTot;
        __asm__ volatile("dsb st" ::: "memory");
        dsi0[0x1e4u >> 2] = 1u;          // DSI_TIMING_FLUSH = 1 (back-to-back!)
        dsi1[0x1e4u >> 2] = 1u;

        // 2. INTF1 + INTF2: exact Stock Android 16 120 Hz/60 Hz register diff:
        //    +0x00c VSYNC_PERIOD_F0, +0x170 PROG_FETCH_START (when BIT(31) set),
        //    +0x420 PROG_DR_START, and +0x004 INTF_CONFIG (BIT(31) kept SET = 0x80800000).
        intf1[0x00cu >> 2] = intfVp;
        intf2[0x00cu >> 2] = intfVp;
        if ((intfCfg[0] & TB376FC_DISP_INTF_CFG_PROG_FETCH_BIT) != 0u) intf1[0x170u >> 2] = pfs[0];
        if ((intfCfg[1] & TB376FC_DISP_INTF_CFG_PROG_FETCH_BIT) != 0u) intf2[0x170u >> 2] = pfs[1];
        intf1[0x420u >> 2] = drStart[0];
        intf2[0x420u >> 2] = drStart[1];
        intf1[0x004u >> 2] = intfCfg[0];
        intf2[0x004u >> 2] = intfCfg[1];
        __asm__ volatile("dsb st" ::: "memory");

        // 3. CTL0 atomic VIG0+VIG1+INTF1+INTF2 flush (CTL_INTF_FLUSH + CTL_FLUSH 0x3 | BIT(31))
        ctl0[0x110u >> 2] = 0x6u;
        ctl0[0x018u >> 2] = 0x3u | (1u << 31);
        __asm__ volatile("dsb sy" ::: "memory");
        ml_set_interrupts_enabled(prevIrq);
        break;
    }

    // 4. Wait for CTL0_FLUSH (VIG0|VIG1|INTF) to clear + >= 3 frame boundaries, then clear
    //    DSI_TIMING_DB_MODE back to 0 (matching dsi_conn_post_kickoff -> dsi_ctrl_timing_db_update(0)).
    for (uint32_t ms = 0u; ms < 60u; ++ms) {
        const uint32_t fl = tb376fcDfpsRd(ctl0, 0x018u);
        const uint32_t fc = tb376fcDfpsRd(intf1, 0x0acu);
        if ((fl & (0x3u | (1u << 31))) == 0u && (fc - fcBefore) >= 3u) break;
        IOSleep(1);
    }
    IOSleep(3);
    {
        const boolean_t prevIrq = ml_set_interrupts_enabled(FALSE);
        dsi0[0x1e8u >> 2] = 0u;
        dsi1[0x1e8u >> 2] = 0u;
        __asm__ volatile("dsb sy" ::: "memory");
        ml_set_interrupts_enabled(prevIrq);
    }
}

static void tb376fcDpuDfpsSaveTimings(
    const uint32_t oldCfg[2], const uint32_t oldPfs[2], const uint32_t oldDr[2],
    const uint32_t newCfg[2], const uint32_t newPfs[2], const uint32_t newDr[2]);

static void tb376fcDfpsInit(void) {
    static bool sRan = false;
    if (sRan) return;
    sRan = true;

    unsigned reqHz = 0u;
    const bool haveReq = PE_parse_boot_argn("tb376fc-dfps", &reqHz, sizeof(reqHz));

    auto mapWin = [](uint64_t pa, uint64_t bytes) -> IOMemoryMap * {
        if (tb376fcDispDispOverlapsRdump(pa, bytes)) return nullptr;
        IODeviceMemory *m = IODeviceMemory::withRange(pa, bytes);
        IOMemoryMap *mp = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
        if (m) m->release();
        return mp;
    };
    auto mapPg = [&](uint64_t pa) -> IOMemoryMap * { return mapWin(pa, 0x1000ull); };

    if (reqHz != 120u) {
        // Synchronize vsync strictly to real DPU hardware period (0 hardware mutations!)
        uint32_t hwHz = 60u;
        IOMemoryMap *mI1 = mapPg(UINT64_C(0x0ae36000));
        IOMemoryMap *mI2 = mapPg(UINT64_C(0x0ae37000));
        IOMemoryMap *mD0 = mapPg(UINT64_C(0x0ae94000));
        if (mI1) {
            auto *i1 = reinterpret_cast<volatile uint32_t *>(mI1->getVirtualAddress());
            const uint32_t en = tb376fcDfpsRd(i1, 0x000u);
            const uint32_t vp = tb376fcDfpsRd(i1, 0x00cu);
            tb376fc_dfps_old_cfg = tb376fcDfpsRd(i1, 0x004u);
            tb376fc_dfps_new_cfg = tb376fc_dfps_old_cfg;
            tb376fc_dfps_old_pfs = tb376fcDfpsRd(i1, 0x170u);
            tb376fc_dfps_new_pfs = tb376fc_dfps_old_pfs;
            tb376fc_dfps_old_ufcolor = tb376fcDfpsRd(i1, 0x048u);
            tb376fc_dfps_ufln_raw0 = tb376fcDfpsRd(i1, 0x268u);
            tb376fc_dfps_ufln_post0 = tb376fc_dfps_ufln_raw0;
            tb376fc_dfps_uflow0 = (tb376fcDfpsRd(i1, 0x1c4u) & TB376FC_DISP_INTF_INTR_UNDERRUN_BIT) ? 1u : 0u;
            if (en == 1u && vp == TB376FC_DISP_INTF_VP_120HZ) hwHz = 120u;
            else if (en == 1u && vp == TB376FC_DISP_INTF_VP_60HZ) hwHz = 60u;
            else {
                unsigned vHz = 0u;
                PE_parse_boot_argn("vsync", &vHz, sizeof(vHz));
                if (!haveReq && vHz >= 30u && vHz <= 240u) hwHz = vHz;
            }
            if (mI2) {
                auto *i2 = reinterpret_cast<volatile uint32_t *>(mI2->getVirtualAddress());
                tb376fc_dfps_ufln_raw1 = tb376fcDfpsRd(i2, 0x268u);
                tb376fc_dfps_ufln_post1 = tb376fc_dfps_ufln_raw1;
                tb376fc_dfps_uflow1 = (tb376fcDfpsRd(i2, 0x1c4u) & TB376FC_DISP_INTF_INTR_UNDERRUN_BIT) ? 1u : 0u;
                tb376fc_dfps_pre_skew = tb376fcDfpsMeasureSkew(i1, i2, (hwHz == 120u) ? 2440u : 4880u);
                tb376fc_dfps_post_skew = tb376fc_dfps_pre_skew;
            }
        }
        if (mD0) {
            auto *d0 = reinterpret_cast<volatile uint32_t *>(mD0->getVirtualAddress());
            tb376fc_dfps_dsi0_bc = tb376fcDfpsRd(d0, 0x0bcu);
            tb376fc_dfps_dsi0_a4 = tb376fcDfpsRd(d0, 0x0a4u);
        }
        OSSafeReleaseNULL(mI1); OSSafeReleaseNULL(mI2); OSSafeReleaseNULL(mD0);
        tb376fc_dfps_pre_hz = hwHz;
        tb376fc_dfps_post_hz = hwHz;
        tb376fc_dfps_active_hz = hwHz;
        gTb376fcDfpsBootHz = hwHz;
        tb376fc_dfps_state = (haveReq && reqHz == 60u) ? 0x8000003cu : 1u;
        IOLog("[tb376fc-dfps] req=%u -> synced DPU+vsync=%uHz skew=%u ufln_post=(0x%x,0x%x)\n",
              reqHz, hwHz, tb376fc_dfps_pre_skew, tb376fc_dfps_ufln_post0, tb376fc_dfps_ufln_post1);
        return;
    }

    IOMemoryMap *mDsi0 = mapPg(UINT64_C(0x0ae94000));
    IOMemoryMap *mDsi1 = mapPg(UINT64_C(0x0ae96000));
    IOMemoryMap *mIntf1 = mapPg(UINT64_C(0x0ae36000));
    IOMemoryMap *mIntf2 = mapPg(UINT64_C(0x0ae37000));
    IOMemoryMap *mCtl0 = mapPg(UINT64_C(0x0ae16000));

    if (!mDsi0 || !mDsi1 || !mIntf1 || !mIntf2 || !mCtl0) {
        tb376fc_dfps_active_hz = 60u;
        gTb376fcDfpsBootHz = 60u;
        tb376fc_dfps_state = 2u;
        OSSafeReleaseNULL(mDsi0); OSSafeReleaseNULL(mDsi1);
        OSSafeReleaseNULL(mIntf1); OSSafeReleaseNULL(mIntf2); OSSafeReleaseNULL(mCtl0);
        IOLog("[tb376fc-dfps-120] map failed, staying 60 Hz\n");
        return;
    }

    auto *dsi0 = reinterpret_cast<volatile uint32_t *>(mDsi0->getVirtualAddress());
    auto *dsi1 = reinterpret_cast<volatile uint32_t *>(mDsi1->getVirtualAddress());
    auto *intf1 = reinterpret_cast<volatile uint32_t *>(mIntf1->getVirtualAddress());
    auto *intf2 = reinterpret_cast<volatile uint32_t *>(mIntf2->getVirtualAddress());
    auto *ctl0 = reinterpret_cast<volatile uint32_t *>(mCtl0->getVirtualAddress());

    const uint32_t d0Tot = tb376fcDfpsRd(dsi0, 0x02cu);
    const uint32_t d1Tot = tb376fcDfpsRd(dsi1, 0x02cu);
    const uint32_t i1En  = tb376fcDfpsRd(intf1, 0x000u);
    const uint32_t i2En  = tb376fcDfpsRd(intf2, 0x000u);
    const uint32_t i1Hs  = tb376fcDfpsRd(intf1, 0x008u);
    const uint32_t i2Hs  = tb376fcDfpsRd(intf2, 0x008u);
    const uint32_t i1Vp  = tb376fcDfpsRd(intf1, 0x00cu);
    const uint32_t i2Vp  = tb376fcDfpsRd(intf2, 0x00cu);
    const uint32_t ctlAct = tb376fcDfpsRd(ctl0, 0x0f4u);

    const bool sigOk = (d0Tot == TB376FC_DISP_DSI_TOT_60HZ && d1Tot == TB376FC_DISP_DSI_TOT_60HZ &&
                        i1En == 1u && i2En == 1u &&
                        i1Hs == 0x02700010u && i2Hs == 0x02700010u &&
                        i1Vp == TB376FC_DISP_INTF_VP_60HZ && i2Vp == TB376FC_DISP_INTF_VP_60HZ &&
                        ctlAct == 0x6u);

    if (!sigOk) {
        const uint32_t curHz = (i1En == 1u && i1Vp == TB376FC_DISP_INTF_VP_120HZ) ? 120u : 60u;
        tb376fc_dfps_active_hz = curHz;
        gTb376fcDfpsBootHz = curHz;
        tb376fc_dfps_state = 3u;
        IOLog("[tb376fc-dfps-120] unexpected UEFI sig dsi=(0x%x,0x%x) intf_vp=(0x%x,0x%x) ctl_act=0x%x, syncing %u Hz\n",
              d0Tot, d1Tot, i1Vp, i2Vp, ctlAct, curHz);
        OSSafeReleaseNULL(mDsi0); OSSafeReleaseNULL(mDsi1);
        OSSafeReleaseNULL(mIntf1); OSSafeReleaseNULL(mIntf2); OSSafeReleaseNULL(mCtl0);
        return;
    }

    if ((tb376fcDfpsRd(intf1, 0x0a8u) & 3u) != 3u) tb376fcDfpsWr(intf1, 0x0a8u, 3u);
    if ((tb376fcDfpsRd(intf2, 0x0a8u) & 3u) != 3u) tb376fcDfpsWr(intf2, 0x0a8u, 3u);

    // Step 1A: Vote Active-Only RPMh Display Floor (mmcx.lvl=NOM_L1, mx.lvl=TURBO, MC0/SH0/MM0)
    // BEFORE raising MDP_CLK or switching to 120 Hz!
    bool arcVoltageOk = false;
    (void)tb376fcDispVoteRpmhFloorOnce("dfps-init", &arcVoltageOk);

    // Step 1B: Program DISP_CC_PLL0 (1800 MHz LUCID_EVO) & DISP_CC_MDSS_MDP_CLK_SRC (600 MHz)
    unsigned clkArg = 1u;
    PE_parse_boot_argn("tb376fc-dfps-clk", &clkArg, sizeof(clkArg));
    if (clkArg != 0u) {
        IOMemoryMap *mDispCc = mapWin(TB376FC_DISP_DISPCC_BASE_PA, TB376FC_DISP_DISPCC_SIZE);
        if (mDispCc) {
            Tb376fcDispMmioOps ccIo = {
                reinterpret_cast<void *>(mDispCc->getVirtualAddress()),
                tb376fcDispMmioRd32, tb376fcDispMmioWr32, tb376fcDispDelayUs
            };
            Tb376fcDispMdpClkResult clkRes = {};
            const bool clkOk = tb376fcDispConfigureMdpClk600Mhz(&ccIo, arcVoltageOk, 500U, &clkRes);
            tb376fc_dfps_clk_ok = clkOk ? 1u : 0u;
            IOLog("[tb376fc-dfps-clk] ok=%u cbcr=0x%x mode=(0x%x->0x%x) op=0x%x l=(0x%x->0x%x) vco=(%u->%u)MHz cfg=(0x%x->0x%x) sl=%u rcg=%u\n",
                  clkOk ? 1u : 0u, clkRes.cbcr, clkRes.pll0ModePre, clkRes.pll0ModePost, clkRes.pll0Opmode,
                  clkRes.pll0LPre, clkRes.pll0LPost,
                  clkRes.vcoPreKhz / 1000u, clkRes.vcoPostKhz / 1000u, clkRes.cfgPre, clkRes.cfgPost,
                  clkRes.pllSlewed ? 1u : 0u, clkRes.rcgUpdated ? 1u : 0u);
            mDispCc->release();
        }
    }

    // Step 1C: Program SSPP_VIG0 (0x0ae05000) & SSPP_VIG1 (0x0ae07000) DPU 9.2 QoS LUTs + CDP
    unsigned qosArg = 1u;
    PE_parse_boot_argn("tb376fc-dfps-qos", &qosArg, sizeof(qosArg));
    if (qosArg != 0u) {
        IOMemoryMap *mVig0 = mapPg(TB376FC_DISP_SSPP_VIG0_PA);
        IOMemoryMap *mVig1 = mapPg(TB376FC_DISP_SSPP_VIG1_PA);
        if (mVig0 && mVig1) {
            Tb376fcDispMmioOps v0Io = {
                reinterpret_cast<void *>(mVig0->getVirtualAddress()),
                tb376fcDispMmioRd32, tb376fcDispMmioWr32, tb376fcDispDelayUs
            };
            Tb376fcDispMmioOps v1Io = {
                reinterpret_cast<void *>(mVig1->getVirtualAddress()),
                tb376fcDispMmioRd32, tb376fcDispMmioWr32, tb376fcDispDelayUs
            };
            Tb376fcDispSsppQosSnap s0 = {}, s1 = {};
            const bool q0 = tb376fcDispProgramSsppQosAndCdp(&v0Io, &s0);
            const bool q1 = tb376fcDispProgramSsppQosAndCdp(&v1Io, &s1);
            tb376fc_dfps_qos_ok = (q0 && q1) ? 1u : 0u;
            IOLog("[tb376fc-dfps-qos] ok=%u vig0 dng=(0x%x->0x%x) safe=(0x%x->0x%x) creq=(0x%x:0x%x->0x%x:0x%x) cdp=(0x%x->0x%x) vig1_ok=%u\n",
                  tb376fc_dfps_qos_ok, s0.dangerPre, s0.dangerPost, s0.safePre, s0.safePost,
                  s0.creq0Pre, s0.creq1Pre, s0.creq0Post, s0.creq1Post, s0.cdp0Pre, s0.cdp0Post, q1 ? 1u : 0u);
        }
        OSSafeReleaseNULL(mVig0);
        OSSafeReleaseNULL(mVig1);
    }

    const uint32_t oldCfg[2] = { tb376fcDfpsRd(intf1, 0x004u), tb376fcDfpsRd(intf2, 0x004u) };
    const uint32_t oldPfs[2] = { tb376fcDfpsRd(intf1, 0x170u), tb376fcDfpsRd(intf2, 0x170u) };
    const uint32_t oldDr[2]  = { tb376fcDfpsRd(intf1, 0x420u), tb376fcDfpsRd(intf2, 0x420u) };
    tb376fc_dfps_old_cfg = oldCfg[0];
    tb376fc_dfps_old_pfs = oldPfs[0];
    tb376fc_dfps_old_ufcolor = tb376fcDfpsRd(intf1, 0x048u);
    tb376fc_dfps_dsi0_bc = tb376fcDfpsRd(dsi0, 0x0bcu);
    tb376fc_dfps_dsi0_a4 = tb376fcDfpsRd(dsi0, 0x0a4u);

    const uint32_t preHz = tb376fcDfpsMeasureHz(intf1, 150u);
    const uint32_t preSkew = tb376fcDfpsMeasureSkew(intf1, intf2, 4880u);
    tb376fc_dfps_pre_hz = preHz;
    tb376fc_dfps_pre_skew = preSkew;

    // Default pfsMode=1 matches live Stock Android 16 120 Hz ground truth:
    //   KEEP INTF_CONFIG BIT(31) SET (0x80800000), PROG_FETCH_START = 0x00173911, PROG_DR_START = 0x00000987!
    unsigned pfsMode = 1u;
    PE_parse_boot_argn("tb376fc-dfps-pfs", &pfsMode, sizeof(pfsMode));

    uint32_t newCfg[2] = { oldCfg[0], oldCfg[1] };
    uint32_t newPfs[2] = { oldPfs[0], oldPfs[1] };
    const uint32_t newDr[2] = { TB376FC_DISP_INTF_DR_120HZ, TB376FC_DISP_INTF_DR_120HZ };
    for (unsigned i = 0u; i < 2u; ++i) {
        if (pfsMode == 0u) {
            newCfg[i] = oldCfg[i] & 0x7fffffffu;
        } else {
            newCfg[i] = oldCfg[i] | TB376FC_DISP_INTF_CFG_PROG_FETCH_BIT;
            newPfs[i] = TB376FC_DISP_INTF_PFS_120HZ;
        }
    }
    tb376fc_dfps_new_cfg = newCfg[0];
    tb376fc_dfps_new_pfs = newPfs[0];

    // Step 1D: Atomic Dual-DSI + Dual-INTF + CTL0 switch to 120 Hz
    tb376fcDfpsProgram(dsi0, dsi1, intf1, intf2, ctl0,
                       TB376FC_DISP_DSI_TOT_120HZ, TB376FC_DISP_INTF_VP_120HZ, newCfg, newPfs, newDr);

    // Step 1E: Clear sticky INTF1/2 underrun status & counter AFTER 120 Hz switch settles,
    // then verify 200 ms steady-state 120 Hz with live post-clear underrun tracking!
    Tb376fcDispMmioOps i1Io = { const_cast<uint32_t *>(intf1), tb376fcDispMmioRd32, tb376fcDispMmioWr32, tb376fcDispDelayUs };
    Tb376fcDispMmioOps i2Io = { const_cast<uint32_t *>(intf2), tb376fcDispMmioRd32, tb376fcDispMmioWr32, tb376fcDispDelayUs };
    tb376fcDispUnderrunClearAtSettle(&i1Io, &i2Io, tb376fcDispSleepMs, nullptr, &gTb376fcDispUfTracker);
    if ((tb376fcDfpsRd(intf1, 0x0a8u) & 3u) != 3u) tb376fcDfpsWr(intf1, 0x0a8u, 3u);
    if ((tb376fcDfpsRd(intf2, 0x0a8u) & 3u) != 3u) tb376fcDfpsWr(intf2, 0x0a8u, 3u);

    const uint32_t postHz = tb376fcDfpsMeasureHz(intf1, 200u);
    const uint32_t postSkew = tb376fcDfpsMeasureSkew(intf1, intf2, 2440u);
    (void)tb376fcDispUnderrunPollLive(&i1Io, &i2Io, &gTb376fcDispUfTracker);
    tb376fcDispSyncUnderrunGlobals();

    const uint32_t rbDsi0 = tb376fcDfpsRd(dsi0, 0x02cu);
    const uint32_t rbIntf1 = tb376fcDfpsRd(intf1, 0x00cu);
    const uint32_t rbCfg = tb376fcDfpsRd(intf1, 0x004u);
    const uint32_t rbPfs = tb376fcDfpsRd(intf1, 0x170u);
    const uint32_t rbDr  = tb376fcDfpsRd(intf1, 0x420u);
    const uint32_t rbFlush = tb376fcDfpsRd(ctl0, 0x018u);
    tb376fc_dfps_post_hz = postHz;
    tb376fc_dfps_post_skew = postSkew;

    const bool steadyUf = (gTb376fcDispUfTracker.postCount[0] != 0u || gTb376fcDispUfTracker.postCount[1] != 0u);
    const bool ok120 = (postHz >= 105u && postHz <= 135u && postSkew <= 2u && !steadyUf);
    if (ok120) {
        tb376fc_dfps_active_hz = 120u;
        gTb376fcDfpsBootHz = 120u;
        tb376fc_dfps_state = 0x80000078u;
        tb376fcDpuDfpsSaveTimings(oldCfg, oldPfs, oldDr, newCfg, newPfs, newDr);
        IOLog("[tb376fc-dfps-120] PASS pre=%uHz post=%uHz skew=(%u->%u) ufln_post=(0x%x,0x%x) uf_cnt=(%u,%u) rpmh=%u clk=%u qos=%u -> 120Hz ACTIVE\n",
              preHz, postHz, preSkew, postSkew,
              tb376fc_dfps_ufln_post0, tb376fc_dfps_ufln_post1,
              tb376fc_dfps_uf_cnt0, tb376fc_dfps_uf_cnt1,
              tb376fc_dfps_rpmh_ok, tb376fc_dfps_clk_ok, tb376fc_dfps_qos_ok);
        IOLog("[tb376fc-dfps-120-reg] dsi0=0x%x vp=0x%x cfg=(0x%x->0x%x) pfs=(0x%x->0x%x) dr=0x%x ctl=0x%x\n",
              rbDsi0, rbIntf1, oldCfg[0], rbCfg, oldPfs[0], rbPfs, rbDr, rbFlush);
    } else {
        // Fail-safe auto-rollback to exact UEFI 60 Hz registers!
        tb376fcDfpsProgram(dsi0, dsi1, intf1, intf2, ctl0,
                           TB376FC_DISP_DSI_TOT_60HZ, TB376FC_DISP_INTF_VP_60HZ, oldCfg, oldPfs, oldDr);
        const uint32_t revHz = tb376fcDfpsMeasureHz(intf1, 150u);
        const uint32_t revSkew = tb376fcDfpsMeasureSkew(intf1, intf2, 4880u);
        tb376fc_dfps_active_hz = 60u;
        gTb376fcDfpsBootHz = 60u;
        tb376fc_dfps_state = 0xdead003cu;
        IOLog("[tb376fc-dfps-120] ROLLBACK pre=%uHz post=%uHz rev=%uHz skew=(%u->%u->%u) ufln_post=(0x%x,0x%x) uf_cnt=(%u,%u) -> 60Hz\n",
              preHz, postHz, revHz, preSkew, postSkew, revSkew,
              tb376fc_dfps_ufln_post0, tb376fc_dfps_ufln_post1,
              tb376fc_dfps_uf_cnt0, tb376fc_dfps_uf_cnt1);
        IOLog("[tb376fc-dfps-120-reg] dsi0=0x%x vp=0x%x cfg=(0x%x->0x%x) pfs=(0x%x->0x%x) ctl=0x%x\n",
              rbDsi0, rbIntf1, oldCfg[0], rbCfg, oldPfs[0], rbPfs, rbFlush);
    }

    OSSafeReleaseNULL(mDsi0); OSSafeReleaseNULL(mDsi1);
    OSSafeReleaseNULL(mIntf1); OSSafeReleaseNULL(mIntf2); OSSafeReleaseNULL(mCtl0);
}

// ============================================================================
// Stage 1 & 3: Hardware DPU DSPP_0/DSPP_1 PCC Color Matrix + Standby DFPS
// All state is strictly file-scope (0 impact on NativeLegacyDisplay C2 size!).
// ============================================================================
struct Tb376fcDpuDfpsSaved {
    uint32_t valid;
    uint32_t curHz;
    uint32_t cfg60[2], pfs60[2], dr60[2];
    uint32_t cfg120[2], pfs120[2], dr120[2];
};
static Tb376fcDpuDfpsSaved gTb376fcDpuDfps = {};

static void tb376fcDpuDfpsSaveTimings(
    const uint32_t oldCfg[2], const uint32_t oldPfs[2], const uint32_t oldDr[2],
    const uint32_t newCfg[2], const uint32_t newPfs[2], const uint32_t newDr[2]) {
    for (unsigned i = 0u; i < 2u; ++i) {
        gTb376fcDpuDfps.cfg60[i]  = oldCfg[i];
        gTb376fcDpuDfps.pfs60[i]  = oldPfs[i];
        gTb376fcDpuDfps.dr60[i]   = oldDr[i];
        gTb376fcDpuDfps.cfg120[i] = newCfg[i];
        gTb376fcDpuDfps.pfs120[i] = newPfs[i];
        gTb376fcDpuDfps.dr120[i]  = newDr[i];
    }
    gTb376fcDpuDfps.curHz = 120u;
    gTb376fcDpuDfps.valid = 1u;
}

static bool tb376fcDpuStandbyEnabled(void) {
    static uint32_t sInit = 0u;
    static uint32_t sEn = 1u;
    if (sInit == 0u) {
        unsigned v = 1u;
        (void)PE_parse_boot_argn("tb376fc-standby", &v, sizeof(v));
        sEn = (v != 0u) ? 1u : 0u;
        sInit = 1u;
    }
    return sEn != 0u;
}

static void tb376fcDpuDfpsSetStandbyHz(uint32_t targetHz, const char *tag) {
    if (!tb376fcDpuStandbyEnabled() || gTb376fcDpuDfps.valid == 0u) return;
    unsigned dfpsStby = 1u;
    (void)PE_parse_boot_argn("tb376fc-standby-dfps", &dfpsStby, sizeof(dfpsStby));
    if (dfpsStby == 0u) return;
    if (targetHz != 60u && targetHz != 120u) return;
    if (gTb376fcDpuDfps.curHz == targetHz) return;

    auto mapPg = [](uint64_t pa) -> IOMemoryMap * {
        if (tb376fcDispDispOverlapsRdump(pa, 0x1000ull)) return nullptr;
        IODeviceMemory *m = IODeviceMemory::withRange(pa, 0x1000ull);
        IOMemoryMap *mp = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
        if (m) m->release();
        return mp;
    };
    IOMemoryMap *mDsi0 = mapPg(UINT64_C(0x0ae94000));
    IOMemoryMap *mDsi1 = mapPg(UINT64_C(0x0ae96000));
    IOMemoryMap *mIntf1 = mapPg(UINT64_C(0x0ae36000));
    IOMemoryMap *mIntf2 = mapPg(UINT64_C(0x0ae37000));
    IOMemoryMap *mCtl0 = mapPg(UINT64_C(0x0ae16000));
    if (mDsi0 && mDsi1 && mIntf1 && mIntf2 && mCtl0) {
        auto *dsi0  = reinterpret_cast<volatile uint32_t *>(mDsi0->getVirtualAddress());
        auto *dsi1  = reinterpret_cast<volatile uint32_t *>(mDsi1->getVirtualAddress());
        auto *intf1 = reinterpret_cast<volatile uint32_t *>(mIntf1->getVirtualAddress());
        auto *intf2 = reinterpret_cast<volatile uint32_t *>(mIntf2->getVirtualAddress());
        auto *ctl0  = reinterpret_cast<volatile uint32_t *>(mCtl0->getVirtualAddress());
        if (targetHz == 60u) {
            tb376fcDfpsProgram(dsi0, dsi1, intf1, intf2, ctl0,
                               TB376FC_DISP_DSI_TOT_60HZ, TB376FC_DISP_INTF_VP_60HZ,
                               gTb376fcDpuDfps.cfg60, gTb376fcDpuDfps.pfs60, gTb376fcDpuDfps.dr60);
        } else {
            tb376fcDfpsProgram(dsi0, dsi1, intf1, intf2, ctl0,
                               TB376FC_DISP_DSI_TOT_120HZ, TB376FC_DISP_INTF_VP_120HZ,
                               gTb376fcDpuDfps.cfg120, gTb376fcDpuDfps.pfs120, gTb376fcDpuDfps.dr120);
        }
        gTb376fcDpuDfps.curHz = targetHz;
        tb376fc_dfps_active_hz = targetHz;
        const uint32_t sw = __atomic_add_fetch(&tb376fc_dpu_standby_dfps_switches, 1u, __ATOMIC_RELAXED);
        if (sw <= 12u || (sw & 15u) == 0u) {
            IOLog("[tb376fc-standby-dfps] tag=%s hz=%u sw=%u\n", tag ? tag : "?", targetHz, sw);
        }
    }
    OSSafeReleaseNULL(mDsi0); OSSafeReleaseNULL(mDsi1);
    OSSafeReleaseNULL(mIntf1); OSSafeReleaseNULL(mIntf2); OSSafeReleaseNULL(mCtl0);
}

static void tb376fcDpuSetS2IdlePark(bool park) {
    if (!tb376fcDpuStandbyEnabled()) return;
    if (&tb376fc_s2idle_current_state != nullptr) {
        // 3 = TB376FC_S2IDLE_STATE_QUIESCED (parks EPSS CPU->Idle & Adreno GPU->OPP1), 0 = ACTIVE
        const uint32_t nextState = park ? 3u : 0u;
        __atomic_store_n(&tb376fc_s2idle_current_state, nextState, __ATOMIC_RELEASE);
        if (park) {
            __atomic_add_fetch(&tb376fc_dpu_s2idle_parks, 1u, __ATOMIC_RELAXED);
        }
        // Route through EPSS syncLk so SmartBattery/VPU/EPSS observe transitions in strict
        // serialized order and display wake unparks CPU/L3 immediately (0 ms lag).
        if (&tb376fc_a1_s2idle_sync_power_state != nullptr) {
            tb376fc_a1_s2idle_sync_power_state(nextState, 0U);
        } else {
            tb376fc_vpu_notify_s2idle(nextState);
        }
    }
}

// Hardware SM8735P DPU11 Linear Color Pipeline: VIG0/1 UCSC_IGC -> DSPP_0/1 PCC v6.0 -> DSPP_0/1 GC v2.0
struct Tb376fcDpuPccCtx {
    volatile uint32_t *dspp0Pcc;
    volatile uint32_t *dspp1Pcc;
    volatile uint32_t *ctl0;
    volatile uint32_t *dspp0Gc;
    volatile uint32_t *dspp1Gc;
    volatile uint32_t *vig0Ucsc;
    volatile uint32_t *vig1Ucsc;
};
static IOLock      *gDpuPccLock      = nullptr;
static IOMemoryMap *gDpuDspp0Map     = nullptr;
static IOMemoryMap *gDpuDspp1Map     = nullptr;
static IOMemoryMap *gDpuCtl0Map      = nullptr;
static IOMemoryMap *gDpuVig0Map      = nullptr;
static IOMemoryMap *gDpuVig1Map      = nullptr;
static Tb376fcDpuPccCtx gDpuPccCtx   = {};
static uint32_t     gDpuPccInitDone  = 0u;
static uint32_t     gDpuPccEnabled   = 1u;
static uint32_t     gDpuPccLinear    = 1u;
static uint32_t     gDpuGcLutLoaded  = 0u;
static int64_t      gDpuMatSlot[16][9];
static uint32_t     gDpuMatSlotMask  = 0u;
static uint32_t     gDpuColorRemap   = 6u;
static uint32_t     gDpuPccGammaX10  = 10u;
static Tb376fcDpuPccHw gDpuLastHw    = {};
static uint32_t     gDpuHasLastHw    = 0u;

static inline volatile uint32_t *tb376fcDpuPccBlkBase(Tb376fcDpuPccCtx *c, uint32_t blk) {
    switch (blk) {
        case TB376FC_DPU_BLK_DSPP0_PCC: return c->dspp0Pcc;
        case TB376FC_DPU_BLK_DSPP1_PCC: return c->dspp1Pcc;
        case TB376FC_DPU_BLK_CTL0:      return c->ctl0;
        case TB376FC_DPU_BLK_DSPP0_GC:  return c->dspp0Gc;
        case TB376FC_DPU_BLK_DSPP1_GC:  return c->dspp1Gc;
        case TB376FC_DPU_BLK_VIG0_UCSC: return c->vig0Ucsc;
        case TB376FC_DPU_BLK_VIG1_UCSC: return c->vig1Ucsc;
        default:                        return nullptr;
    }
}
static uint32_t tb376fcDpuPccRd32(void *ctx, uint32_t blk, uint32_t off) {
    auto *c = static_cast<Tb376fcDpuPccCtx *>(ctx);
    volatile uint32_t *base = tb376fcDpuPccBlkBase(c, blk);
    if (!base) return 0u;
    const uint32_t v = base[off >> 2];
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}
static void tb376fcDpuPccWr32(void *ctx, uint32_t blk, uint32_t off, uint32_t v) {
    auto *c = static_cast<Tb376fcDpuPccCtx *>(ctx);
    volatile uint32_t *base = tb376fcDpuPccBlkBase(c, blk);
    if (!base) return;
    base[off >> 2] = v;
}
static void tb376fcDpuPccBarrier(void *) {
    __asm__ volatile("dsb sy" ::: "memory");
}

static bool tb376fcDpuPccEnsureInit(void) {
    if (__atomic_load_n(&gDpuPccInitDone, __ATOMIC_ACQUIRE) != 0u) {
        return gDpuPccEnabled != 0u && gDpuPccCtx.dspp0Pcc != nullptr;
    }
    IOLock *pccLk = tb376fcDpuEnsureLock(&gDpuPccLock);
    if (pccLk) IOLockLock(pccLk);
    if (__atomic_load_n(&gDpuPccInitDone, __ATOMIC_ACQUIRE) == 0u) {
        unsigned pccArg = 1u;
        (void)PE_parse_boot_argn("tb376fc-pcc", &pccArg, sizeof(pccArg));
        gDpuPccEnabled = (pccArg != 0u) ? 1u : 0u;
        unsigned linArg = 1u;
        (void)PE_parse_boot_argn("tb376fc-pcc-lin", &linArg, sizeof(linArg));
        gDpuPccLinear = (linArg != 0u) ? 1u : 0u;
        unsigned gArg = 10u;
        (void)PE_parse_boot_argn("tb376fc-pcc-gamma", &gArg, sizeof(gArg));
        gDpuPccGammaX10 = (gDpuPccLinear != 0u) ? 10u
                        : ((tb376fc_pcc_gamma_index(gArg) >= 0 || gArg == 10u) ? gArg : 22u);
        __atomic_store_n(&tb376fc_dpu_pcc_enabled, gDpuPccEnabled, __ATOMIC_RELEASE);
        for (uint32_t s = 0u; s < 16u; ++s) {
            tb376fc_pcc_fill_identity_q32(gDpuMatSlot[s]);
        }
        if (gDpuPccEnabled != 0u &&
            !tb376fcDispDispOverlapsRdump(TB376FC_DPU_DSPP0_PCC_PAGE_PA, 0x1000ull) &&
            !tb376fcDispDispOverlapsRdump(TB376FC_DPU_DSPP1_PCC_PAGE_PA, 0x1000ull) &&
            !tb376fcDispDispOverlapsRdump(TB376FC_DPU_CTL0_PAGE_PA, 0x1000ull) &&
            !tb376fcDispDispOverlapsRdump(TB376FC_DPU_VIG0_PAGE_PA, 0x1000ull) &&
            !tb376fcDispDispOverlapsRdump(TB376FC_DPU_VIG1_PAGE_PA, 0x1000ull)) {
            auto mapPg = [](uint64_t pa) -> IOMemoryMap * {
                IODeviceMemory *m = IODeviceMemory::withRange(pa, 0x1000ull);
                IOMemoryMap *mp = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
                if (m) m->release();
                return mp;
            };
            gDpuDspp0Map = mapPg(TB376FC_DPU_DSPP0_PCC_PAGE_PA);
            gDpuDspp1Map = mapPg(TB376FC_DPU_DSPP1_PCC_PAGE_PA);
            gDpuCtl0Map  = mapPg(TB376FC_DPU_CTL0_PAGE_PA);
            gDpuVig0Map  = mapPg(TB376FC_DPU_VIG0_PAGE_PA);
            gDpuVig1Map  = mapPg(TB376FC_DPU_VIG1_PAGE_PA);
            if (gDpuDspp0Map && gDpuDspp1Map && gDpuCtl0Map && gDpuVig0Map && gDpuVig1Map) {
                gDpuPccCtx.dspp0Pcc = reinterpret_cast<volatile uint32_t *>(
                    gDpuDspp0Map->getVirtualAddress() + TB376FC_DPU_PCC_PAGE_OFF);
                gDpuPccCtx.dspp1Pcc = reinterpret_cast<volatile uint32_t *>(
                    gDpuDspp1Map->getVirtualAddress() + TB376FC_DPU_PCC_PAGE_OFF);
                gDpuPccCtx.ctl0 = reinterpret_cast<volatile uint32_t *>(
                    gDpuCtl0Map->getVirtualAddress());
                gDpuPccCtx.dspp0Gc = reinterpret_cast<volatile uint32_t *>(
                    gDpuDspp0Map->getVirtualAddress() + TB376FC_DPU_GC_PAGE_OFF);
                gDpuPccCtx.dspp1Gc = reinterpret_cast<volatile uint32_t *>(
                    gDpuDspp1Map->getVirtualAddress() + TB376FC_DPU_GC_PAGE_OFF);
                gDpuPccCtx.vig0Ucsc = reinterpret_cast<volatile uint32_t *>(
                    gDpuVig0Map->getVirtualAddress() + TB376FC_DPU_UCSC_PAGE_OFF);
                gDpuPccCtx.vig1Ucsc = reinterpret_cast<volatile uint32_t *>(
                    gDpuVig1Map->getVirtualAddress() + TB376FC_DPU_UCSC_PAGE_OFF);
                IOLog("[tb376fc-pcc] init ok lin=%u g=%u en0=0x%x ucsc0=0x%x gc0=0x%x\n",
                      static_cast<unsigned>(gDpuPccLinear),
                      static_cast<unsigned>(gDpuPccGammaX10),
                      static_cast<unsigned>(tb376fcDpuPccRd32(&gDpuPccCtx, TB376FC_DPU_BLK_DSPP0_PCC, 0u)),
                      static_cast<unsigned>(tb376fcDpuPccRd32(&gDpuPccCtx, TB376FC_DPU_BLK_VIG0_UCSC, 0u)),
                      static_cast<unsigned>(tb376fcDpuPccRd32(&gDpuPccCtx, TB376FC_DPU_BLK_DSPP0_GC, 0u)));
            } else {
                IOLog("[tb376fc-pcc] WARN map failed\n");
            }
        }
        __atomic_store_n(&gDpuPccInitDone, 1u, __ATOMIC_RELEASE);
    }
    if (gDpuPccLock) IOLockUnlock(gDpuPccLock);
    return gDpuPccEnabled != 0u && gDpuPccCtx.dspp0Pcc != nullptr;
}

static IOReturn tb376fcDpuPccSetSlot(uint32_t slot, const void *inMat, const char *tag) {
    if (!inMat) return kIOReturnBadArgument;
    const bool hwReady = tb376fcDpuPccEnsureInit();
    int64_t raw[9];
    for (uint32_t i = 0u; i < 9u; ++i) {
        raw[i] = reinterpret_cast<const int64_t *>(inMat)[i];
    }
    Tb376fcDpuPccHw singleHw = {};
    const int chk = tb376fc_pcc_from_iomfb_matrix(raw, &singleHw);
    if (chk != TB376FC_DPU_PCC_OK) {
        static uint32_t sRejLog = 0u;
        if (++sRejLog <= 8u) {
            IOLog("[tb376fc-pcc] reject tag=%s slot=%u rc=%d d=(0x%llx,0x%llx,0x%llx)\n",
                  tag ? tag : "?", static_cast<unsigned>(slot), chk,
                  static_cast<unsigned long long>(raw[0]),
                  static_cast<unsigned long long>(raw[4]),
                  static_cast<unsigned long long>(raw[8]));
        }
        return kIOReturnSuccess; // Accept cleanly without blacking out display
    }

    const uint32_t idx = slot & 15u;
    int64_t normQ32[9];
    for (uint32_t i = 0u; i < 9u; ++i) {
        normQ32[i] = (singleHw.detectedShift == 16u) ? (raw[i] * INT64_C(65536)) : raw[i];
    }

    Tb376fcDpuPccHw combHw = {};
    Tb376fcPccApplyDiag diag = {};

    if (gDpuPccLock) IOLockLock(gDpuPccLock);
    for (uint32_t i = 0u; i < 9u; ++i) gDpuMatSlot[idx][i] = normQ32[i];
    if (singleHw.enable != 0u) {
        gDpuMatSlotMask |= (1u << idx);
    } else {
        gDpuMatSlotMask &= ~(1u << idx);
    }
    int64_t combined[9];
    tb376fc_pcc_fill_identity_q32(combined);
    for (uint32_t s = 0u; s < 16u; ++s) {
        if ((gDpuMatSlotMask & (1u << s)) != 0u) {
            tb376fc_pcc_mul_q32(combined, gDpuMatSlot[s], combined);
        }
    }
    uint32_t prevEn = 0u;
    if (tb376fc_pcc_from_iomfb_matrix(combined, &combHw) == TB376FC_DPU_PCC_OK) {
        if (gDpuPccLinear == 0u) {
            tb376fc_pcc_apply_gamma_comp(&combHw, gDpuPccGammaX10);
        }
        prevEn = gDpuHasLastHw ? gDpuLastHw.enable : 0u;
        gDpuLastHw = combHw;
        gDpuHasLastHw = 1u;
        __atomic_store_n(&tb376fc_dpu_pcc_active, combHw.enable, __ATOMIC_RELEASE);
        if (hwReady &&
            __atomic_load_n(&tb376fc_display_dcs_asleep, __ATOMIC_ACQUIRE) == 0u &&
            __atomic_load_n(&tb376fc_display_dsi_ulps, __ATOMIC_ACQUIRE) == 0u) {
            Tb376fcPccMmioOps ops = { &gDpuPccCtx, tb376fcDpuPccRd32, tb376fcDpuPccWr32, tb376fcDpuPccBarrier };
            (void)tb376fc_pcc_apply_linear_hw(&ops, &combHw, gDpuPccLinear, &gDpuGcLutLoaded, &diag);
        }
    }
    if (gDpuPccLock) IOLockUnlock(gDpuPccLock);

    const uint32_t upd = __atomic_add_fetch(&tb376fc_dpu_pcc_updates, 1u, __ATOMIC_RELAXED);
    if (upd <= 16u || combHw.enable != prevEn || (upd & 63u) == 0u) {
        IOLog("[tb376fc-pcc] %s t=%u lin=%u en=%u d=(%x,%x,%x) o=(%x,%x,%x) u=%x gc=%x idx=%x pre=%x n=%u\n",
              tag ? tag : "set", static_cast<unsigned>(slot),
              static_cast<unsigned>(gDpuPccLinear),
              static_cast<unsigned>(combHw.enable),
              static_cast<unsigned>(combHw.reg[0]),
              static_cast<unsigned>(combHw.reg[4]),
              static_cast<unsigned>(combHw.reg[8]),
              static_cast<unsigned>(combHw.reg[1]),
              static_cast<unsigned>(combHw.reg[2]),
              static_cast<unsigned>(combHw.reg[3]),
              static_cast<unsigned>(diag.postUcsc0),
              static_cast<unsigned>(diag.postGc0),
              static_cast<unsigned>(diag.postGcIdx0),
              static_cast<unsigned>(diag.dspp0FlushBefore),
              static_cast<unsigned>(upd));
    }
    return kIOReturnSuccess;
}

static IOReturn tb376fcDpuPccGetSlot(uint32_t slot, void *outMat) {
    if (!outMat) return kIOReturnBadArgument;
    (void)tb376fcDpuPccEnsureInit();
    const uint32_t idx = slot & 15u;
    if (gDpuPccLock) IOLockLock(gDpuPccLock);
    for (uint32_t i = 0u; i < 9u; ++i) {
        reinterpret_cast<int64_t *>(outMat)[i] = gDpuMatSlot[idx][i];
    }
    if (gDpuPccLock) IOLockUnlock(gDpuPccLock);
    return kIOReturnSuccess;
}

static void tb376fcDpuPccReapply(const char *tag) {
    if (!tb376fcDpuPccEnsureInit()) return;
    if (gDpuPccLock) IOLockLock(gDpuPccLock);
    gDpuGcLutLoaded = 0u; // Reload GC shadow LUT RAM cleanly after display wake / GDSC cycle
    if (gDpuHasLastHw != 0u) {
        Tb376fcPccMmioOps ops = { &gDpuPccCtx, tb376fcDpuPccRd32, tb376fcDpuPccWr32, tb376fcDpuPccBarrier };
        Tb376fcPccApplyDiag diag = {};
        (void)tb376fc_pcc_apply_linear_hw(&ops, &gDpuLastHw, gDpuPccLinear, &gDpuGcLutLoaded, &diag);
        IOLog("[tb376fc-pcc] reapply tag=%s lin=%u en=%u rgb=(%x,%x,%x) u=%x gc=%x\n",
              tag ? tag : "?", static_cast<unsigned>(gDpuPccLinear),
              static_cast<unsigned>(gDpuLastHw.enable),
              static_cast<unsigned>(diag.postRr0),
              static_cast<unsigned>(diag.postGg0),
              static_cast<unsigned>(diag.postBb0),
              static_cast<unsigned>(diag.postUcsc0),
              static_cast<unsigned>(diag.postGc0));
    }
    if (gDpuPccLock) IOLockUnlock(gDpuPccLock);
}

static void tb376fcDpuPccSelfTestIfRequested(void) {
    unsigned wantTest = 0u;
    (void)PE_parse_boot_argn("tb376fc-pcc-test", &wantTest, sizeof(wantTest));
    if (wantTest == 0u) return;
    if (!tb376fcDpuPccEnsureInit()) return;
    int64_t warm[9] = {
        TB376FC_DPU_IOMFB_Q32_ONE, 0, 0,
        0, (TB376FC_DPU_IOMFB_Q32_ONE * 80) / 100, 0,
        0, 0, (TB376FC_DPU_IOMFB_Q32_ONE * 55) / 100,
    };
    Tb376fcDpuPccHw hw = {};
    if (tb376fc_pcc_from_iomfb_matrix(warm, &hw) == TB376FC_DPU_PCC_OK) {
        if (gDpuPccLock) IOLockLock(gDpuPccLock);
        Tb376fcPccMmioOps ops = { &gDpuPccCtx, tb376fcDpuPccRd32, tb376fcDpuPccWr32, tb376fcDpuPccBarrier };
        Tb376fcPccApplyDiag diag = {};
        (void)tb376fc_pcc_apply_linear_hw(&ops, &hw, gDpuPccLinear, &gDpuGcLutLoaded, &diag);
        if (gDpuPccLock) IOLockUnlock(gDpuPccLock);
        IOSleep(25u); // > 2 frames at 120 Hz so VSYNC latches VIG0/1 UCSC_IGC + DSPP_0/1 PCC + GC
        const uint32_t flDspp0 = tb376fcDpuPccRd32(&gDpuPccCtx, TB376FC_DPU_BLK_CTL0, TB376FC_DPU_CTL_DSPP0_FL_OFF);
        const uint32_t flDspp1 = tb376fcDpuPccRd32(&gDpuPccCtx, TB376FC_DPU_BLK_CTL0, TB376FC_DPU_CTL_DSPP1_FL_OFF);
        const uint32_t flCtl   = tb376fcDpuPccRd32(&gDpuPccCtx, TB376FC_DPU_BLK_CTL0, TB376FC_DPU_CTL_FLUSH_OFF);
        const uint32_t en0 = tb376fcDpuPccRd32(&gDpuPccCtx, TB376FC_DPU_BLK_DSPP0_PCC, TB376FC_DPU_PCC_EN_OFF);
        const uint32_t en1 = tb376fcDpuPccRd32(&gDpuPccCtx, TB376FC_DPU_BLK_DSPP1_PCC, TB376FC_DPU_PCC_EN_OFF);
        const uint32_t u0  = tb376fcDpuPccRd32(&gDpuPccCtx, TB376FC_DPU_BLK_VIG0_UCSC, 0u);
        const uint32_t gc0 = tb376fcDpuPccRd32(&gDpuPccCtx, TB376FC_DPU_BLK_DSPP0_GC, TB376FC_DPU_GC_MODE_OFF);
        IOLog("[tb376fc-pcc-selftest] lin=%u en=(%u,%u) u=%x gc=%x rgb=(%x,%x,%x) fl=(%x,%x,%x)\n",
              static_cast<unsigned>(gDpuPccLinear), en0, en1, u0, gc0,
              diag.postRr0, diag.postGg0, diag.postBb0, flDspp0, flDspp1, flCtl);
        // Restore clean identity bypass (UCSC_IGC=0, PCC_EN=0, GC_MODE=0)
        int64_t id[9];
        tb376fc_pcc_fill_identity_q32(id);
        if (tb376fc_pcc_from_iomfb_matrix(id, &hw) == TB376FC_DPU_PCC_OK) {
            if (gDpuPccLock) IOLockLock(gDpuPccLock);
            (void)tb376fc_pcc_apply_linear_hw(&ops, &hw, gDpuPccLinear, &gDpuGcLutLoaded, &diag);
            if (gDpuPccLock) IOLockUnlock(gDpuPccLock);
        }
    }
}

// ============================================================================
// (W1-A2): Pure-VFP Adaptive ProMotion (60<->120 Hz + Stylus 120 Hz)
// Strictly file-scope POD state: ZERO fields added to NativeLegacyDisplay (c2_idx == 6)!
// ============================================================================
struct Tb376fcDispPromoMmio {
    IOMemoryMap *mDsi0, *mDsi1, *mIntf1, *mIntf2, *mCtl0;
    volatile uint32_t *dsi0, *dsi1, *intf1, *intf2, *ctl0;
    uint32_t mapped;
};
static Tb376fcDispPromoMmio  gDispPromoMmio     = {};
static Tb376fcPromoState    gDispPromo         = {};
static Tb376fcPromoBlFilter gDispPromoBlFilter = {};
static volatile uint32_t    gDispPromoBoostSeq = 0u;
static uint32_t            gDispPromoInitDone = 0u;
static IOTimerEventSource     *gDispPromoTimer      = nullptr;
static IOInterruptEventSource *gDispPromoWakeSource = nullptr;
static volatile uint32_t       gDispPromoWakeArmed  = 0u;
static uint64_t                gDispPromoLastHbMs   = 0ull;

extern "C" void tb376fc_promo_request_boost(void) {
    __atomic_add_fetch(&gDispPromoBoostSeq, 1u, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&gDispPromoWakeArmed, __ATOMIC_SEQ_CST) == 0u) {
        return;
    }
    IOInterruptEventSource *src = __atomic_load_n(&gDispPromoWakeSource, __ATOMIC_ACQUIRE);
    if (!src) {
        return;
    }
    if (__atomic_exchange_n(&gDispPromoWakeArmed, 0u, __ATOMIC_ACQ_REL) == 0u) {
        return;
    }
    src->interruptOccurred(nullptr, nullptr, 0);
}

static uint32_t tb376fcDispPromoRdDsi(void *ctx, uint32_t idx, uint32_t off) {
    auto *m = static_cast<Tb376fcDispPromoMmio *>(ctx);
    volatile uint32_t *b = (idx == 0u) ? m->dsi0 : m->dsi1;
    if (!b) return 0u;
    const uint32_t v = b[off >> 2];
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}
static void tb376fcDispPromoWrDsi(void *ctx, uint32_t idx, uint32_t off, uint32_t val) {
    auto *m = static_cast<Tb376fcDispPromoMmio *>(ctx);
    volatile uint32_t *b = (idx == 0u) ? m->dsi0 : m->dsi1;
    if (b) b[off >> 2] = val;
}
static uint32_t tb376fcDispPromoRdIntf(void *ctx, uint32_t idx, uint32_t off) {
    auto *m = static_cast<Tb376fcDispPromoMmio *>(ctx);
    volatile uint32_t *b = (idx == 0u) ? m->intf1 : m->intf2;
    if (!b) return 0u;
    const uint32_t v = b[off >> 2];
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}
static void tb376fcDispPromoWrIntf(void *ctx, uint32_t idx, uint32_t off, uint32_t val) {
    auto *m = static_cast<Tb376fcDispPromoMmio *>(ctx);
    volatile uint32_t *b = (idx == 0u) ? m->intf1 : m->intf2;
    if (b) b[off >> 2] = val;
}
static uint32_t tb376fcDispPromoRdCtl0(void *ctx, uint32_t off) {
    auto *m = static_cast<Tb376fcDispPromoMmio *>(ctx);
    if (!m->ctl0) return 0u;
    const uint32_t v = m->ctl0[off >> 2];
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}
static void tb376fcDispPromoWrCtl0(void *ctx, uint32_t off, uint32_t val) {
    auto *m = static_cast<Tb376fcDispPromoMmio *>(ctx);
    if (m->ctl0) m->ctl0[off >> 2] = val;
}
static void tb376fcDispPromoDsbSt(void *) { __asm__ volatile("dsb st" ::: "memory"); }
static void tb376fcDispPromoDsbSy(void *) { __asm__ volatile("dsb sy" ::: "memory"); }
static void tb376fcDispPromoDelayUs(void *, uint32_t us) { IODelay(us); }
static uint32_t tb376fcDispPromoIrqDisable(void *) {
    return static_cast<uint32_t>(ml_set_interrupts_enabled(FALSE));
}
static void tb376fcDispPromoIrqRestore(void *, uint32_t tok) {
    (void)ml_set_interrupts_enabled(tok ? TRUE : FALSE);
}

static inline Tb376fcPromoHwOps tb376fcDispPromoMakeHwOps(void) {
    Tb376fcPromoHwOps ops = {
        &gDispPromoMmio,
        tb376fcDispPromoRdDsi,
        tb376fcDispPromoWrDsi,
        tb376fcDispPromoRdIntf,
        tb376fcDispPromoWrIntf,
        tb376fcDispPromoRdCtl0,
        tb376fcDispPromoWrCtl0,
        tb376fcDispPromoDsbSt,
        tb376fcDispPromoDsbSy,
        tb376fcDispPromoDelayUs,
        tb376fcDispPromoIrqDisable,
        tb376fcDispPromoIrqRestore,
    };
    return ops;
}

static void tb376fcDispPromoSyncTelemetry(void) {
    __atomic_store_n(&tb376fc_promo_mode, gDispPromo.mode, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_promo_state, gDispPromo.fsmState, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_promo_switches_120, gDispPromo.switchesTo120, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_promo_switches_60, gDispPromo.switchesTo60, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_promo_switches_30, gDispPromo.switchesTo30, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_promo_stylus_boosts, gDispPromo.stylusBoosts, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_promo_faults, gDispPromo.faults, __ATOMIC_RELEASE);
}

static void tb376fcDispPromoForceDbClear(void) {
    if (gDispPromo.dbClearPending == 0u || gDispPromoMmio.mapped == 0u) return;
    const boolean_t prevIrq = ml_set_interrupts_enabled(FALSE);
    gDispPromoMmio.dsi0[TB376FC_PROMO_DSI_REG_TDB_MODE >> 2] = 0u;
    gDispPromoMmio.dsi1[TB376FC_PROMO_DSI_REG_TDB_MODE >> 2] = 0u;
    __asm__ volatile("dsb sy" ::: "memory");
    ml_set_interrupts_enabled(prevIrq);
    gDispPromo.dbClearPending = 0u;
}

static void tb376fcDispPromoCommit120OnWake(void) {
    if (gTb376fcDfpsBootHz != 120u || gTb376fcDpuDfps.valid == 0u || gTb376fcDpuDfps.curHz == 120u) return;
    if (gDispPromoMmio.mapped == 0u) return;
    tb376fcDfpsProgram(
        gDispPromoMmio.dsi0, gDispPromoMmio.dsi1,
        gDispPromoMmio.intf1, gDispPromoMmio.intf2, gDispPromoMmio.ctl0,
        TB376FC_DISP_DSI_TOT_120HZ, TB376FC_DISP_INTF_VP_120HZ,
        gTb376fcDpuDfps.cfg120, gTb376fcDpuDfps.pfs120, gTb376fcDpuDfps.dr120);
    gTb376fcDpuDfps.curHz = 120u;
    tb376fc_dfps_active_hz = 120u;
}

static uint32_t tb376fcDispReadActiveFingers(uint32_t *outSeq) {
    if (&native_touch_seq == nullptr || &native_touch_count == nullptr) {
        if (outSeq) *outSeq = 0u;
        return 0u;
    }
    uint32_t seq = 0u;
    uint32_t active = 0u;
    for (unsigned tries = 0u; tries < 4u; ++tries) {
        const uint32_t s0 = __atomic_load_n(&native_touch_seq, __ATOMIC_ACQUIRE);
        if ((s0 & 1u) != 0u) {
            seq = s0;
            continue;
        }
        const uint32_t rawCnt = __atomic_load_n(&native_touch_count, __ATOMIC_ACQUIRE);
        int ids[10] = {};
        const bool haveIds = (&native_touch_ids[0] != nullptr);
        if (haveIds) {
            const uint32_t lim = (rawCnt < 10u) ? rawCnt : 10u;
            for (uint32_t i = 0u; i < lim; ++i) {
                ids[i] = __atomic_load_n(&native_touch_ids[i], __ATOMIC_RELAXED);
            }
        }
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        const uint32_t s1 = __atomic_load_n(&native_touch_seq, __ATOMIC_ACQUIRE);
        seq = s1;
        if (s0 == s1) {
            active = haveIds ? tb376fc_promo_count_active_fingers(rawCnt, ids, 10u) : 0u;
            break;
        }
    }
    if (outSeq) *outSeq = seq;
    return active;
}

static void tb376fcDispPromoEnsureInit(void) {
    if (__atomic_exchange_n(&gDispPromoInitDone, 1u, __ATOMIC_ACQ_REL) != 0u) return;
    unsigned promoArg = 1u;
    (void)PE_parse_boot_argn("tb376fc-promotion", &promoArg, sizeof(promoArg));
    const uint32_t mode = (promoArg <= TB376FC_PROMO_MODE_30_60_120) ? promoArg : TB376FC_PROMO_MODE_60_120;
    const uint32_t bootHz = (gTb376fcDfpsBootHz >= 30u) ? gTb376fcDfpsBootHz : 60u;

    if (mode != TB376FC_PROMO_MODE_OFF && bootHz == 120u && gTb376fcDpuDfps.valid != 0u) {
        auto mapPg = [](uint64_t pa) -> IOMemoryMap * {
            if (tb376fcDispDispOverlapsRdump(pa, 0x1000ull)) return nullptr;
            IODeviceMemory *m = IODeviceMemory::withRange(pa, 0x1000ull);
            IOMemoryMap *mp = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
            if (m) m->release();
            return mp;
        };
        gDispPromoMmio.mDsi0  = mapPg(UINT64_C(0x0ae94000));
        gDispPromoMmio.mDsi1  = mapPg(UINT64_C(0x0ae96000));
        gDispPromoMmio.mIntf1 = mapPg(UINT64_C(0x0ae36000));
        gDispPromoMmio.mIntf2 = mapPg(UINT64_C(0x0ae37000));
        gDispPromoMmio.mCtl0  = mapPg(UINT64_C(0x0ae16000));
        if (gDispPromoMmio.mDsi0 && gDispPromoMmio.mDsi1 &&
            gDispPromoMmio.mIntf1 && gDispPromoMmio.mIntf2 && gDispPromoMmio.mCtl0) {
            gDispPromoMmio.dsi0   = reinterpret_cast<volatile uint32_t *>(gDispPromoMmio.mDsi0->getVirtualAddress());
            gDispPromoMmio.dsi1   = reinterpret_cast<volatile uint32_t *>(gDispPromoMmio.mDsi1->getVirtualAddress());
            gDispPromoMmio.intf1  = reinterpret_cast<volatile uint32_t *>(gDispPromoMmio.mIntf1->getVirtualAddress());
            gDispPromoMmio.intf2  = reinterpret_cast<volatile uint32_t *>(gDispPromoMmio.mIntf2->getVirtualAddress());
            gDispPromoMmio.ctl0   = reinterpret_cast<volatile uint32_t *>(gDispPromoMmio.mCtl0->getVirtualAddress());
            gDispPromoMmio.mapped = 1u;
        } else {
            OSSafeReleaseNULL(gDispPromoMmio.mDsi0);
            OSSafeReleaseNULL(gDispPromoMmio.mDsi1);
            OSSafeReleaseNULL(gDispPromoMmio.mIntf1);
            OSSafeReleaseNULL(gDispPromoMmio.mIntf2);
            OSSafeReleaseNULL(gDispPromoMmio.mCtl0);
        }
    }

    tb376fc_promo_init(
        &gDispPromo, mode, bootHz,
        (gDispPromoMmio.mapped != 0u) ? 1u : 0u,
        tb376fcNldNowNs() / 1000000ull,
        nullptr);
    gDispPromo.lastTouchSeq    = (&native_touch_seq != nullptr) ? __atomic_load_n(&native_touch_seq, __ATOMIC_ACQUIRE) : 0u;
    gDispPromo.lastExtBoostSeq = __atomic_load_n(&gDispPromoBoostSeq, __ATOMIC_ACQUIRE);
    gDispPromo.lastFlipCount   = native_legacy_swapstat[0];
    gDispPromo.lastBlReqCount  = (&tb376fc_bl_svc_hw_writes != nullptr) ? __atomic_load_n(&tb376fc_bl_svc_hw_writes, __ATOMIC_ACQUIRE) : 0u;
    tb376fcDispPromoSyncTelemetry();
    IOLog("[tb376fc-promo] init mode=%u ready=%u boot_hz=%u st=%u\n",
          static_cast<unsigned>(gDispPromo.mode),
          static_cast<unsigned>(gDispPromo.hwReady),
          static_cast<unsigned>(bootHz),
          static_cast<unsigned>(gDispPromo.fsmState));
}

// ============================================================================
// Tier-3A: NT36536 DCS 0x28/0x10 + INTF_1/2 Stop +
// Dual-DSI / DSI_PHY0/1 ULPS + Display-Exclusive RPMh Release & Reverse Wake
// Strictly file-scope POD state: ZERO fields added to NativeLegacyDisplay (c2_idx == 6)!
// ============================================================================
static Tb376fcDispUlpsState gDispDispUlps;
static IOLock              *gDispDispUlpsLock     = nullptr;
static uint32_t             gDispDispUlpsInitDone = 0u;

struct Tb376fcDispDispUlpsCtx {
    IOMemoryMap *mDsi0;
    IOMemoryMap *mDsi1;
    IOMemoryMap *mPhy0;
    IOMemoryMap *mPhy1;
    IOMemoryMap *mIntf1;
    IOMemoryMap *mIntf2;
    IOMemoryMap *mCtl0;
    IOMemoryMap *mDispCc;
    IOMemoryMap *mRsc;
    IOMemoryMap *mResetGpio;
    volatile uint32_t *dsi0;
    volatile uint32_t *dsi1;
    volatile uint32_t *phy0;
    volatile uint32_t *phy1;
    volatile uint32_t *intf1;
    volatile uint32_t *intf2;
    volatile uint32_t *ctl0;
    volatile uint32_t *dispCc;
    volatile uint32_t *rsc;
    volatile uint32_t *resetGpio;
    void *dispOwner;
    void (*onRestorePanelState)(void *owner);
    uint32_t wakeArcOk;
};

static void tb376fcDispDispUlpsSyncTelemetry(void) {
    __atomic_store_n(&tb376fc_display_a1_stage, gDispDispUlps.stage, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_display_dcs_sleeps, gDispDispUlps.dcsSleeps, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_display_dcs_wakes, gDispDispUlps.dcsWakes, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_display_ulps_entries, gDispDispUlps.ulpsEntries, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_display_ulps_exits, gDispDispUlps.ulpsExits, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_display_rpmh_releases, gDispDispUlps.rpmhReleases, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_display_rpmh_restores, gDispDispUlps.rpmhRestores, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_display_ulps_errors, gDispDispUlps.errors, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_display_forbidden_rejects, gDispDispUlps.forbiddenRejects, __ATOMIC_RELEASE);
}

static IOMemoryMap *tb376fcDispDispUlpsMapSafe(uint64_t pa, uint64_t bytes) {
    if (tb376fc_disp_ulps_is_forbidden_pa(pa, bytes) || tb376fcDispDispOverlapsRdump(pa, bytes)) {
        gDispDispUlps.forbiddenRejects += 1u;
        return nullptr;
    }
    IODeviceMemory *m = IODeviceMemory::withRange(pa, bytes);
    IOMemoryMap *mp = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (m) m->release();
    return mp;
}

static void tb376fcDispDispUlpsUnmapCtx(Tb376fcDispDispUlpsCtx *c) {
    if (!c) return;
    OSSafeReleaseNULL(c->mDsi0);
    OSSafeReleaseNULL(c->mDsi1);
    OSSafeReleaseNULL(c->mPhy0);
    OSSafeReleaseNULL(c->mPhy1);
    OSSafeReleaseNULL(c->mIntf1);
    OSSafeReleaseNULL(c->mIntf2);
    OSSafeReleaseNULL(c->mCtl0);
    OSSafeReleaseNULL(c->mDispCc);
    OSSafeReleaseNULL(c->mRsc);
    OSSafeReleaseNULL(c->mResetGpio);
    c->dsi0 = nullptr; c->dsi1 = nullptr;
    c->phy0 = nullptr; c->phy1 = nullptr;
    c->intf1 = nullptr; c->intf2 = nullptr;
    c->ctl0 = nullptr; c->dispCc = nullptr; c->rsc = nullptr; c->resetGpio = nullptr;
}

static bool tb376fcDispDispUlpsMapCtx(Tb376fcDispDispUlpsCtx *c, bool needStage3A2, bool mapWakeReset) {
    tb376fc_disp_ulps_zero_bytes(c, sizeof(*c));
    c->mDsi0  = tb376fcDispDispUlpsMapSafe(TB376FC_DISP_PA_DSI0, 0x1000ull);
    c->mDsi1  = tb376fcDispDispUlpsMapSafe(TB376FC_DISP_PA_DSI1, 0x1000ull);
    c->mPhy0  = tb376fcDispDispUlpsMapSafe(TB376FC_DISP_PA_DSI_PHY0, 0x1000ull);
    c->mPhy1  = tb376fcDispDispUlpsMapSafe(TB376FC_DISP_PA_DSI_PHY1, 0x1000ull);
    c->mIntf1 = tb376fcDispDispUlpsMapSafe(TB376FC_DISP_PA_INTF1, 0x1000ull);
    c->mIntf2 = tb376fcDispDispUlpsMapSafe(TB376FC_DISP_PA_INTF2, 0x1000ull);
    c->mCtl0  = tb376fcDispDispUlpsMapSafe(TB376FC_DISP_PA_CTL0, 0x1000ull);
    if (!c->mDsi0 || !c->mDsi1 || !c->mPhy0 || !c->mPhy1 || !c->mIntf1 || !c->mIntf2 || !c->mCtl0) {
        tb376fcDispDispUlpsUnmapCtx(c);
        return false;
    }
    c->dsi0  = reinterpret_cast<volatile uint32_t *>(c->mDsi0->getVirtualAddress());
    c->dsi1  = reinterpret_cast<volatile uint32_t *>(c->mDsi1->getVirtualAddress());
    c->phy0  = reinterpret_cast<volatile uint32_t *>(c->mPhy0->getVirtualAddress());
    c->phy1  = reinterpret_cast<volatile uint32_t *>(c->mPhy1->getVirtualAddress());
    c->intf1 = reinterpret_cast<volatile uint32_t *>(c->mIntf1->getVirtualAddress());
    c->intf2 = reinterpret_cast<volatile uint32_t *>(c->mIntf2->getVirtualAddress());
    c->ctl0  = reinterpret_cast<volatile uint32_t *>(c->mCtl0->getVirtualAddress());
    if (mapWakeReset) {
        c->mResetGpio = tb376fcDispDispUlpsMapSafe(TB376FC_DISP_PA_GPIO14_RESET, 0x1000ull);
        if (c->mResetGpio) {
            c->resetGpio = reinterpret_cast<volatile uint32_t *>(c->mResetGpio->getVirtualAddress());
        }
    }
    if (needStage3A2) {
        c->mDispCc = tb376fcDispDispUlpsMapSafe(TB376FC_DISP_PA_DISP_CC, TB376FC_DISP_DISPCC_SIZE);
        c->mRsc    = tb376fcDispDispUlpsMapSafe(TB376FC_DISP_PA_APPS_RSC_DRV2, TB376FC_DISP_APPS_RSC_DRV2_SIZE);
        if (!c->mDispCc || !c->mRsc) {
            tb376fcDispDispUlpsUnmapCtx(c);
            return false;
        }
        c->dispCc = reinterpret_cast<volatile uint32_t *>(c->mDispCc->getVirtualAddress());
        c->rsc    = reinterpret_cast<volatile uint32_t *>(c->mRsc->getVirtualAddress());
    }
    return true;
}

static uint32_t tb376fcDispDispUlpsRdDsi(void *ctx, uint32_t idx, uint32_t off) {
    auto *c = static_cast<Tb376fcDispDispUlpsCtx *>(ctx);
    volatile uint32_t *b = (idx == 0u) ? c->dsi0 : c->dsi1;
    if (!b) return 0u;
    const uint32_t v = b[off >> 2];
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}
static void tb376fcDispDispUlpsWrDsi(void *ctx, uint32_t idx, uint32_t off, uint32_t val) {
    auto *c = static_cast<Tb376fcDispDispUlpsCtx *>(ctx);
    volatile uint32_t *b = (idx == 0u) ? c->dsi0 : c->dsi1;
    if (b) b[off >> 2] = val;
}
static uint32_t tb376fcDispDispUlpsRdPhy(void *ctx, uint32_t idx, uint32_t off) {
    auto *c = static_cast<Tb376fcDispDispUlpsCtx *>(ctx);
    volatile uint32_t *b = (idx == 0u) ? c->phy0 : c->phy1;
    if (!b) return 0u;
    const uint32_t v = b[off >> 2];
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}
static void tb376fcDispDispUlpsWrPhy(void *ctx, uint32_t idx, uint32_t off, uint32_t val) {
    auto *c = static_cast<Tb376fcDispDispUlpsCtx *>(ctx);
    volatile uint32_t *b = (idx == 0u) ? c->phy0 : c->phy1;
    if (b) b[off >> 2] = val;
}
static uint32_t tb376fcDispDispUlpsRdIntf(void *ctx, uint32_t idx, uint32_t off) {
    auto *c = static_cast<Tb376fcDispDispUlpsCtx *>(ctx);
    volatile uint32_t *b = (idx == 0u) ? c->intf1 : c->intf2;
    if (!b) return 0u;
    const uint32_t v = b[off >> 2];
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}
static void tb376fcDispDispUlpsWrIntf(void *ctx, uint32_t idx, uint32_t off, uint32_t val) {
    auto *c = static_cast<Tb376fcDispDispUlpsCtx *>(ctx);
    volatile uint32_t *b = (idx == 0u) ? c->intf1 : c->intf2;
    if (b) b[off >> 2] = val;
}
static uint32_t tb376fcDispDispUlpsRdCtl0(void *ctx, uint32_t off) {
    auto *c = static_cast<Tb376fcDispDispUlpsCtx *>(ctx);
    if (!c->ctl0) return 0u;
    const uint32_t v = c->ctl0[off >> 2];
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}
static void tb376fcDispDispUlpsWrCtl0(void *ctx, uint32_t off, uint32_t val) {
    auto *c = static_cast<Tb376fcDispDispUlpsCtx *>(ctx);
    if (c->ctl0) c->ctl0[off >> 2] = val;
}
static uint32_t tb376fcDispDispUlpsRdDispCc(void *ctx, uint32_t off) {
    auto *c = static_cast<Tb376fcDispDispUlpsCtx *>(ctx);
    if (!c->dispCc) return 0u;
    const uint32_t v = c->dispCc[off >> 2];
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}
static void tb376fcDispDispUlpsWrDispCc(void *ctx, uint32_t off, uint32_t val) {
    auto *c = static_cast<Tb376fcDispDispUlpsCtx *>(ctx);
    if (c->dispCc) c->dispCc[off >> 2] = val;
}
static int tb376fcDispDispUlpsRpmhSendCmd(void *ctx, uint32_t addr, uint32_t data, bool wait) {
    auto *c = static_cast<Tb376fcDispDispUlpsCtx *>(ctx);
    if (!c || !c->rsc || !tb376fc_disp_ulps_is_allowed_release_rpmh(addr)) {
        return TB376FC_DISP_ULPS_ERR_FORBIDDEN_RAIL;
    }
    Tb376fcDispMmioOps rscIo = {
        const_cast<uint32_t *>(c->rsc),
        tb376fcDispMmioRd32,
        tb376fcDispMmioWr32,
        tb376fcDispDelayUs,
    };
    Tb376fcDispRpmhCmd cmd = { addr, data, wait };
    uint32_t tcs = 0u, rscId = 0u;
    return tb376fcDispRpmhSendActiveTcs(&rscIo, &cmd, 1u, 50000u, &tcs, &rscId) ? 0 : -1;
}
static int tb376fcDispDispUlpsRpmhRestoreFloor(void *ctx) {
    auto *c = static_cast<Tb376fcDispDispUlpsCtx *>(ctx);
    bool arcOk = false;
    const bool ok = tb376fcDispVoteRpmhFloorOnce("wake-3a", &arcOk);
    if (c) c->wakeArcOk = arcOk ? 1u : 0u;
    if (ok) {
        tb376fc_dfps_rpmh_reasserts = tb376fc_dfps_rpmh_reasserts + 1u;
        return 0;
    }
    return -1;
}
static void tb376fcDispDispUlpsSetBacklight(void *, uint32_t on) {
    tb376fcApplyPanelPowerBacklight(on ? 1u : 0u);
}
static uint32_t tb376fcDispDispUlpsRdResetGpio(void *ctx, uint32_t off) {
    auto *c = static_cast<Tb376fcDispDispUlpsCtx *>(ctx);
    if (!c || !c->resetGpio || off > TB376FC_DISP_TLMM_REG_IN_OUT) return 0u;
    const uint32_t v = c->resetGpio[off >> 2];
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}
static void tb376fcDispDispUlpsWrResetGpio(void *ctx, uint32_t off, uint32_t val) {
    auto *c = static_cast<Tb376fcDispDispUlpsCtx *>(ctx);
    if (c && c->resetGpio && off <= TB376FC_DISP_TLMM_REG_IN_OUT) {
        c->resetGpio[off >> 2] = val;
    }
}
static void tb376fcDispDispUlpsTouchSleep(void *) {
    tb376fc_touch_on_display_sleep();
}
static void tb376fcDispDispUlpsTouchPreReset(void *) {
    tb376fc_touch_on_display_pre_reset();
}
static void tb376fcDispDispUlpsTouchPostResetFwLoad(void *) {
    tb376fc_touch_on_display_post_reset_fw_load();
}
static void tb376fcDispDispUlpsTouchWake(void *) {
    tb376fc_touch_on_display_wake();
}
static void tb376fcDispDispUlpsSetDcsAsleep(void *, uint32_t val) {
    __atomic_store_n(&tb376fc_display_dcs_asleep, val ? 1u : 0u, __ATOMIC_RELEASE);
    if (val != 0u && gDpuPccLock) {
        // Drain any in-flight VIG/DSPP/CTL_0 PCC MMIO before INTF_1/2 stop or ULPS/MDP_CLK park
        // (preserves wake lock order gDispDispUlpsLock -> gDpuPccLock).
        IOLockLock(gDpuPccLock);
        IOLockUnlock(gDpuPccLock);
    }
}
static void tb376fcDispDispUlpsSetDsiUlps(void *, uint32_t val) {
    __atomic_store_n(&tb376fc_display_dsi_ulps, val ? 1u : 0u, __ATOMIC_RELEASE);
}
static void tb376fcDispDispUlpsRestoreGcAndPromo(void *ctx) {
    auto *c = static_cast<Tb376fcDispDispUlpsCtx *>(ctx);
    tb376fcDispPromoForceDbClear();
    tb376fcDpuDfpsSetStandbyHz(120u, "wake");
    tb376fcDispPromoCommit120OnWake();
    tb376fc_promo_on_power_change(&gDispPromo, 1u, tb376fcNldNowNs() / 1000000ull);
    tb376fcDispPromoSyncTelemetry();
    tb376fcDpuPccReapply("wake");
    if (c && c->onRestorePanelState && c->dispOwner) {
        c->onRestorePanelState(c->dispOwner);
    }
}
static void tb376fcDispDispUlpsSleepMs(void *, uint32_t ms) {
    IOSleep(ms);
}

static Tb376fcDispUlpsHwOps tb376fcDispDispUlpsMakeOps(Tb376fcDispDispUlpsCtx *c) {
    Tb376fcDispUlpsHwOps ops;
    ops.ctx                   = c;
    ops.rdDsi                 = tb376fcDispDispUlpsRdDsi;
    ops.wrDsi                 = tb376fcDispDispUlpsWrDsi;
    ops.rdPhy                 = tb376fcDispDispUlpsRdPhy;
    ops.wrPhy                 = tb376fcDispDispUlpsWrPhy;
    ops.rdIntf                = tb376fcDispDispUlpsRdIntf;
    ops.wrIntf                = tb376fcDispDispUlpsWrIntf;
    ops.rdCtl0                = tb376fcDispDispUlpsRdCtl0;
    ops.wrCtl0                = tb376fcDispDispUlpsWrCtl0;
    ops.rdDispCc              = tb376fcDispDispUlpsRdDispCc;
    ops.wrDispCc              = tb376fcDispDispUlpsWrDispCc;
    ops.rdResetGpio           = tb376fcDispDispUlpsRdResetGpio;
    ops.wrResetGpio           = tb376fcDispDispUlpsWrResetGpio;
    ops.rpmhSendCmd           = tb376fcDispDispUlpsRpmhSendCmd;
    ops.rpmhRestoreFloor      = tb376fcDispDispUlpsRpmhRestoreFloor;
    ops.setBacklight          = tb376fcDispDispUlpsSetBacklight;
    ops.touchOnSleep          = tb376fcDispDispUlpsTouchSleep;
    ops.touchPreReset         = tb376fcDispDispUlpsTouchPreReset;
    ops.touchPostResetFwLoad  = tb376fcDispDispUlpsTouchPostResetFwLoad;
    ops.touchOnWake           = tb376fcDispDispUlpsTouchWake;
    ops.setDcsAsleep          = tb376fcDispDispUlpsSetDcsAsleep;
    ops.setDsiUlps            = tb376fcDispDispUlpsSetDsiUlps;
    ops.restoreGcAndPromotion = tb376fcDispDispUlpsRestoreGcAndPromo;
    ops.dsbSt                 = tb376fcDispPromoDsbSt;
    ops.dsbSy                 = tb376fcDispPromoDsbSy;
    ops.delayUs               = tb376fcDispPromoDelayUs;
    ops.sleepMs               = tb376fcDispDispUlpsSleepMs;
    ops.irqDisable            = tb376fcDispPromoIrqDisable;
    ops.irqRestore            = tb376fcDispPromoIrqRestore;
    return ops;
}

static void tb376fcDispDispUlpsEnsureInit(void) {
    if (__atomic_exchange_n(&gDispDispUlpsInitDone, 1u, __ATOMIC_ACQ_REL) != 0u) return;
    unsigned tierArg = 0u;
    const bool hasTier = PE_parse_boot_argn("tb376fc-a1-tier", &tierArg, sizeof(tierArg));
    unsigned killArg = 1u;
    const bool hasKill = PE_parse_boot_argn("tb376fc-disp-ulps", &killArg, sizeof(killArg));
    const uint32_t stage = tb376fc_disp_a1_resolve_stage(hasTier, tierArg, hasKill, killArg);
    gDispDispUlpsLock = IOLockAlloc();
    tb376fc_disp_ulps_init(&gDispDispUlps, stage);
    tb376fcDispDispUlpsSyncTelemetry();
    IOLog("[tb376fc-disp-ulps] init tier=%u stage=%u\n",
          static_cast<unsigned>(hasTier ? tierArg : 0u),
          static_cast<unsigned>(stage));
}

static int tb376fcDispDispUlpsRunSleep(void) {
    if (gDispDispUlpsLock) IOLockLock(gDispDispUlpsLock);
    int rc = TB376FC_DISP_ULPS_OK;
    const bool need3A2 = (gDispDispUlps.stage == TB376FC_DISP_A1_STAGE_3A2);
    Tb376fcDispDispUlpsCtx ctx;
    if (tb376fcDispDispUlpsMapCtx(&ctx, need3A2, false)) {
        Tb376fcDispUlpsHwOps ops = tb376fcDispDispUlpsMakeOps(&ctx);
        rc = tb376fc_disp_ulps_enter_sleep(&gDispDispUlps, &ops);
        tb376fcDispDispUlpsUnmapCtx(&ctx);
    } else {
        tb376fcApplyPanelPowerBacklight(0u);
        gDispDispUlps.errors += 1u;
        rc = TB376FC_DISP_ULPS_ERR_FORBIDDEN_PA;
    }
    tb376fcDispDispUlpsSyncTelemetry();
    if (gDispDispUlpsLock) IOLockUnlock(gDispDispUlpsLock);
    return rc;
}

static int tb376fcDispDispUlpsRunWake(void *dispOwner, void (*onRestorePanelState)(void *)) {
    if (gDispDispUlpsLock) IOLockLock(gDispDispUlpsLock);
    int rc = TB376FC_DISP_ULPS_OK;
    const bool need3A2 = (gDispDispUlps.stage == TB376FC_DISP_A1_STAGE_3A2) ||
                         (gDispDispUlps.dsiUlps != 0u) ||
                         (gDispDispUlps.mdpClkParked != 0u) ||
                         (gDispDispUlps.rpmhReleased != 0u);
    Tb376fcDispDispUlpsCtx ctx;
    if (tb376fcDispDispUlpsMapCtx(&ctx, need3A2, true)) {
        ctx.dispOwner = dispOwner;
        ctx.onRestorePanelState = onRestorePanelState;
        Tb376fcDispUlpsHwOps ops = tb376fcDispDispUlpsMakeOps(&ctx);
        rc = tb376fc_disp_ulps_exit_wake(&gDispDispUlps, &ops);
        tb376fcDispDispUlpsUnmapCtx(&ctx);
    } else {
        if (onRestorePanelState && dispOwner) onRestorePanelState(dispOwner);
        tb376fcApplyPanelPowerBacklight(1u);
        __atomic_store_n(&tb376fc_display_dsi_ulps, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&tb376fc_display_dcs_asleep, 0u, __ATOMIC_RELEASE);
        tb376fc_touch_on_display_wake();
        gDispDispUlps.state = TB376FC_DISP_ULPS_STATE_AWAKE;
        gDispDispUlps.errors += 1u;
        rc = TB376FC_DISP_ULPS_ERR_FORBIDDEN_PA;
    }
    tb376fcDispDispUlpsSyncTelemetry();
    if (gDispDispUlpsLock) IOLockUnlock(gDispDispUlpsLock);
    return rc;
}

extern "C" {
volatile uint32_t tb376fc_nld_refresh_props_ok = 0u;
volatile uint32_t tb376fc_nld_refresh_attr_calls = 0u;
volatile uint32_t tb376fc_nld_vsync_ticks = 0u;
volatile uint32_t tb376fc_disp_fence_wakes = 0u;
volatile uint32_t tb376fc_disp_dpu_early_mode = 0u;
volatile uint32_t tb376fc_disp_dpu_early_retires = 0u;
volatile uint32_t tb376fc_disp_dpu_early_fallbacks = 0u;
volatile uint32_t tb376fc_disp_early_throttled = 0u;
volatile uint32_t tb376fc_disp_fence_snap_saved = 0u;
volatile uint32_t tb376fc_vsync_pll_active = 0u;
volatile uint32_t tb376fc_vsync_pll_latch_line = 0u;
volatile uint64_t tb376fc_vsync_pll_period_ticks = 0ull;
volatile int32_t tb376fc_vsync_pll_err_lines = 0;
volatile uint32_t tb376fc_vsync_pll_steps = 0u;
extern void tb376fc_surface_inc_use_count(OSObject *surface);
extern void tb376fc_surface_dec_use_count(OSObject *surface);
extern uint32_t tb376fc_surface_get_use_count(OSObject *surface);
void tb376fc_display_gpu_fence_signal(uint32_t retired);
}
static IOInterruptEventSource *gTb376fcFenceWakeSource = nullptr;
static volatile uint32_t gTb376fcFenceWaitArmed = 0u;
static volatile uint32_t gTb376fcFenceWaitTarget = 0u;

static void noteSurface(OSObject *surface,IOMemoryDescriptor *memory)
{
    static OSObject *seen[4];
    native_legacy_surfaces[1]=native_legacy_surfaces[1]+1;
    for(OSObject *known:seen)if(known==surface)return;
    const unsigned k=native_legacy_surfaces[0];
    native_legacy_surfaces[0]=k+1;
    if(k>=4)return;
    seen[k]=surface;
    if(memory->prepare()!=kIOReturnSuccess)return;
    uint32_t segments=0;uint64_t largest=0;
    for(IOByteCount offset=0,length=0;offset<memory->getLength() && segments<100000;offset+=length,++segments) {
        if(!memory->getPhysicalSegment(offset,&length,kIOMemoryMapperNone) || !length)break;
        if(length>largest)largest=length;
    }
    memory->complete();
    native_legacy_surfaces[2+3*k]=uint32_t(memory->getLength());native_legacy_surfaces[3+3*k]=segments;native_legacy_surfaces[4+3*k]=uint32_t(largest>>10);
}
extern "C" void native_legacy_gpu_fallback_observed(int status);
// Swaps retired when the GPU client took the frame (before its copy finished), and copies that then failed after such a retirement.
extern "C" {volatile uint64_t native_legacy_early_retires,native_legacy_early_failures;}
// Swaps the family gave up on after waiting 5 s for them (cancelSwapsAfterTimeout).
extern "C" {volatile uint64_t native_legacy_swap_timeouts;}
// Display refresh tick (boot-arg vsync=<Hz>, 0 or absent: off). The original family sends the compositor's vsync message (type 5)
// through native_legacy_vsync_notify, the unchanged original sender, but only a platform subclass calls it from the panel's vblank and
// that subclass is not part of this port: without it the render server never saw a vsync. The GOP scanout has no vblank interrupt, so a
// work-loop timer stands in for it while at least one client has vsync notifications enabled. Events: 0 armed, 1 sent, 2 idle (no client),
// 3 late (deadline passed, cadence restarted), 4 started, 5 refresh properties reported at that rate.
extern "C" void native_legacy_vsync_notify(void *display,uint64_t timestamp,uint64_t continuousTime,uint64_t interval);
// The panel's refresh rate in Hz for the tick and the refresh properties below (0: none, the render server's own 1/60 s). By default
// boot-arg vsync; a platform may answer otherwise (its display device's mode).
extern "C" __attribute__((weak)) unsigned native_legacy_refresh_hz(void) {
    if(gTb376fcDfpsBootHz>=30u && gTb376fcDfpsBootHz<=240u)return gTb376fcDfpsBootHz;
    if(tb376fc_dfps_active_hz>=30u && tb376fc_dfps_active_hz<=240u)return tb376fc_dfps_active_hz;
    unsigned hz=0;PE_parse_boot_argn("vsync",&hz,sizeof(hz));return hz;
}
// The unchanged original setDisplayRefreshProperties: publishes IOMFBDisplayRefresh from slot 301 (getRefreshAttributes below).
extern "C" bool native_legacy_set_refresh_properties(void *display);
extern "C" void native_legacy_vsync_observed(unsigned event,unsigned hz);
extern "C" void native_legacy_swap_info_dispatch(void *display,const void *blob);
IOReturn nativeSendAsyncResult64(io_user_reference_t *reference,IOReturn result,io_user_reference_t *args,UInt32 count,IOOptionBits options)
    __asm("__ZN12IOUserClient28sendAsyncResult64WithOptionsEPyiS0_jj");
extern "C" uint64_t mach_continuous_time(void);

namespace {
static constexpr unsigned kLegacyCurrentSwap24A446 = 0x1a40u;
static constexpr unsigned kLegacySwapInfoList24A446 = 0x1a98u;
static constexpr unsigned kLegacySwapInfoHeld24A446 = 0x1db8u;
static constexpr unsigned kNotifyAsyncRef24A446 = 0x18u;
static constexpr unsigned kNotifyMask24A446 = 0x78u;
static constexpr unsigned kNotifyLastTime24A446 = 0x80u;
static constexpr unsigned kReqRequestedPres24A446 = 0x390u;
static constexpr unsigned kReqIssuedTime24A446 = 0x398u;
static constexpr unsigned kReqSwapId24A446 = 0x3d4u;
static constexpr unsigned kReqDropReasons24A446 = 0x3ecu;

static constexpr const char *kTb376fcFrameInfoKeys24A446[27] = {
    "Layer_0_CRC",
    "Layer_1_CRC",
    "Layer_2_CRC",
    "Blend_CRC",
    "ColorManager_CRC",
    "Dither_CRC",
    "Presentation_time",
    "Presentation_delta",
    "Requested_presentation",
    "Issued_time",
    "Performance_headroom",
    "Min_FrameTime",
    "Max_FrameTime",
    "Frame_APCE",
    "Bright_ScalingFactor",
    "BrightOut_NoScale",
    "RTPLC_Bright_Capped",
    "RTPLC_RT_Trig",
    "RTPLC_Nits_Cap",
    "GP0_Max_BW",
    "GP1_Max_BW",
    "GP2_Max_BW",
    "GP0_Obs_BW",
    "GP1_Obs_BW",
    "GP2_Obs_BW",
    "Vbl_FrameTime",
    "Last_Fence_or_Event_Time",
};

struct Tb376fcSwapInfoBlob24A446 {
    uint32_t swapID;
    uint32_t awaitingLatch;
    uint64_t issuedTime;
    uint64_t requestedPres;
    uint64_t presentationTime;
    uint64_t vblFrameTime;
    uint64_t lastFenceTime;
    uint64_t minFrameTime;
    uint64_t maxFrameTime;
};

static constexpr unsigned kTb376fcSwapInfoRingCap = 16u;
static Tb376fcSwapInfoBlob24A446 gDispSwapInfoRing[kTb376fcSwapInfoRingCap] = {};
static uint32_t gDispSwapInfoRead = 0u;
static uint32_t gDispSwapInfoWrite = 0u;
static int32_t gDispSyncModeCached = -1;
static uint32_t gDispPendingIomfbSwapId = 0u;
static uint32_t gDispEarlyIomfbSwapId = 0u;
static uint32_t gDispShownIomfbSwapId = 0u;
static uint32_t gDispLastLatchedIomfbSwapId = 0u;
static uint64_t gDispLastLatchAbs = 0ull;
static uint64_t gDispLastFenceDoneAbs = 0ull;
static uint32_t gDispFinfoSupportedCalls = 0u;
static uint32_t gDispSetTagMaskCalls = 0u;
static uint32_t gDispLastTagMask = 0u;
static uint32_t gDispSwapInfoSent = 0u;
static uint32_t gDispRelbufSent = 0u;

static uint32_t tb376fcDispSyncMode(void) {
    if (gDispSyncModeCached < 0) {
        uint32_t v = TB376FC_DISP_SYNC_MODE_DEFAULT;
        (void)PE_parse_boot_argn("tb376fc-disp-sync", &v, sizeof(v));
        gDispSyncModeCached = static_cast<int32_t>(v);
    }
    return static_cast<uint32_t>(gDispSyncModeCached);
}

static bool tb376fcDispFrameInfoOn(void) {
    return tb376fcDispSyncFrameInfoEnabled(tb376fcDispSyncMode());
}

static void tb376fcResetSwapInfoState(void) {
    gDispSwapInfoRead = 0u;
    gDispSwapInfoWrite = 0u;
    gDispPendingIomfbSwapId = 0u;
    gDispEarlyIomfbSwapId = 0u;
    gDispShownIomfbSwapId = 0u;
    gDispLastLatchedIomfbSwapId = 0u;
    gDispLastFenceDoneAbs = 0ull;
}
} // namespace
extern "C" void flush_dcache64(addr64_t addr,unsigned count,int phys);
// 32-bit BGRA, plain ('BGRA') or in Apple's lossless-compressed spelling ('&BGA', one plane): the GPU that renders the surface here writes plain rows
// either way (no compression is implemented), so the bytes are the same.
static inline bool nativeBgra(uint32_t format,uint32_t planes) {
    return (format==0x42475241 && !planes) || (format==0x26424741 && planes<=1);
}
// 64-bit RGBA half float ('RGhA', one plane): iPadOS 27's render server picks it for this panel's framebuffer once a Metal device renders
// (every Metal frame was refused while only BGRA was taken). The copy converts it to the scanout's BGRA (convertHalfRows below).
static inline bool nativeHalf(uint32_t format,uint32_t planes) {return format==0x52476841 && !planes;}
static inline bool nativeScanoutFormat(uint32_t format,uint32_t planes) {return nativeBgra(format,planes) || nativeHalf(format,planes);}
// One byte per positive half bit pattern (32768); negative values and NaNs give 0, values of 1.0 and above 255.
static uint8_t *halfTable() {
    static uint8_t *table;
    if(table)return table;
    uint8_t *made=static_cast<uint8_t *>(IOMalloc(32768));
    if(!made)return nullptr;
    unsigned mode=1;PE_parse_boot_argn("fb-half",&mode,sizeof(mode));
    const uint16_t *thresholds=mode==2?native_half::kEncoded:native_half::kLinear;
    unsigned code=0;
    for(unsigned bits=0;bits<32768;++bits) {
        while(code<255 && bits>=thresholds[code])++code;
        made[bits]=(bits>=0x7c00)?(bits==0x7c00?255:0):uint8_t(code);
    }
    if(!__sync_bool_compare_and_swap(&table,(uint8_t *)nullptr,made))IOFree(made,32768);
    return table;
}
// Rows of RGBA half floats to the scanout's BGRA rows (alpha opaque). Returns false when the table cannot be made or a row runs past either end.
static bool convertHalfRows(volatile void *dst,uint64_t dstLength,uint64_t dstStride,const void *src,uint64_t srcLength,uint64_t srcStride,
                            uint32_t width,uint32_t height) {
    const uint8_t *table=halfTable();
    if(!table || dstStride<uint64_t(width)*4 || srcStride<uint64_t(width)*8 || !height ||
       dstStride*(height-1)+uint64_t(width)*4>dstLength || srcStride*(height-1)+uint64_t(width)*8>srcLength)return false;
    for(uint32_t y=0;y<height;++y) {
        const uint64_t *in=reinterpret_cast<const uint64_t *>(static_cast<const uint8_t *>(src)+srcStride*y);
        volatile uint32_t *out=reinterpret_cast<volatile uint32_t *>(static_cast<volatile uint8_t *>(dst)+dstStride*y);
        for(uint32_t x=0;x<width;++x) {
            const uint64_t p=in[x];
            const uint32_t r=uint32_t(p)&0xffff,g=uint32_t(p>>16)&0xffff,b=uint32_t(p>>32)&0xffff;
            const uint32_t rv=(r&0x8000)?0:table[r],gv=(g&0x8000)?0:table[g],bv=(b&0x8000)?0:table[b];
            out[x]=0xff000000u|(rv<<16)|(gv<<8)|bv;
        }
    }
    return true;
}
#if defined(NATIVE_LEGACY_MACOS) && NATIVE_LEGACY_MACOS
// macOS: the family's swap-info sender (swap_info_notify_dispatch_gated, bound by the build) and this kernel's own async result
// sender (protected in IOUserClient.h).
extern "C" void native_legacy_swap_info_dispatch(void *display,void *blob);
IOReturn nativeSendAsyncResult(io_user_reference_t *reference,IOReturn result,io_user_reference_t *args,UInt32 count,IOOptionBits options)
    __asm("__ZN12IOUserClient28sendAsyncResult64WithOptionsEPyiS0_jj");
// macOS reads the display's modes from its timing and color elements (CoreDisplay, WindowServer): IOAVFamily's constructors, bound
// by the build (IOAVVideoTimingElement::withData, ::setColorElements, IOAVVideoColorElement::withCapabilities). The enumerations
// are passed as their integer values.
extern "C" OSObject *native_legacy_ioav_timing(const void *data,uint32_t standardType,uint32_t timingStandard);
extern "C" void native_legacy_ioav_timing_colors(OSObject *timing,OSArray *colors);
// IOMobileFramebufferLegacy::hotPlug_notify(unsigned long long) (macOS): the digital out state IOMobileFramebufferGetDigitalOutState answers.
extern "C" void native_legacy_hotplug_notify(void *display,uint64_t state);
// The request fields validateSwap reads (rectangles, layer masks, options, dimensions, surfaces), for the rejection report of the board probe.
extern "C" const unsigned native_legacy_request_layout[6]={kRequestRect0,kRequestRect1,kRequestMasks,kRequestOptions,kRequestDims,kRequestSurfaces};
extern "C" OSObject *native_legacy_ioav_color(uint32_t standardType,uint32_t depth,uint32_t encoding,uint32_t range,uint32_t eotf,
    uint32_t colorimetry,bool,const OSDictionary *,const OSDictionary *,const OSDictionary *,const OSSet *);
// IOAVElement: its ID (u64) and score (u32); the byte after the score marks an invalid score (IOAVElement::init clears the ID,
// copyProperties reads all three, hasValidScore tests the byte, 26C5035r).
static constexpr unsigned kIOAVElementID=16,kIOAVElementScore=24;
static constexpr uint64_t kDisplayColorID=100,kDisplayTimingID=1000;
#endif
class NativeLegacyDisplay;
static NativeLegacyDisplay *gDirectDisplay=nullptr;
extern "C" void native_legacy_direct_snapshot(void);
class NativeLegacyDisplay : public IOMobileFramebufferLegacy {
    OSDeclareDefaultStructors(NativeLegacyDisplay)
    IOMemoryMap *bootMapping=nullptr;
    void *shadow=nullptr;uint64_t shadowBytes=0;bool shadowValid=false;
    bool primary=false;
    bool logicalPM=false;
    bool transferred=false;
    // Every request the validator accepted and the family has not retired yet. A client may submit swap N+1 while swap N is still on the GPU
    // (int-131: swap 3 was validated during swap 2's GPU copy and one remembered pointer lost swap 2, which then never retired and left
    // every wait on it busy), so more than one can be pending.
    const OriginalLegacySwapRequest *validated[8]={};
    bool isValidated(const OriginalLegacySwapRequest *request) const {
        if(!request)return false;
        for(auto entry: validated)if(entry==request)return true;
        return false;
    }
    void removeValidated(const OriginalLegacySwapRequest *request) {for(unsigned i=0;i<8;++i)if(validated[i]==request){validated[i]=nullptr;validatedAt[i]=0;traceRequestIds[i]=0;validatedFence[i]=0;validatedFenceKnown[i]=false;}}
    uint64_t traceRequestIds[8];
    uint64_t traceNextRequest=0;
    uint64_t traceId(const OriginalLegacySwapRequest *r) {for(unsigned i=0;i<8;++i)if(validated[i]==r){if(!traceRequestIds[i])traceRequestIds[i]=++traceNextRequest;return traceRequestIds[i];}return 0;}
    uint64_t validatedAt[8];   // no initializer: IOKit objects are allocated zeroed, and a member memset would push the constructor's call to the original C2 out of the binding check's window
    uint32_t validatedFence[8];
    bool validatedFenceKnown[8];
    uint8_t rotDiagChecked;
    uint8_t rotDiagOn;
    uint16_t rotDiagBurst;
    uint32_t rotDiagLastGeom;
    uint32_t rotDiagRejLogs;
    uint32_t rotDiagFbLogs;
    bool isRotDiagOn() {
        if(!rotDiagChecked) {
            uint32_t v=0u;
            const bool has=PE_parse_boot_argn("tb376fc-rot-diag",&v,sizeof(v));
            rotDiagOn=(has && v==1u)?1u:0u;
            uint32_t sim=0u,dp=0u;
            const bool hasSim=PE_parse_boot_argn("tb376fc-dp-sim",&sim,sizeof(sim));
            const bool hasDp=PE_parse_boot_argn("tb376fc-dp",&dp,sizeof(dp));
            if(hasSim && sim==3u && hasDp && dp==3u)rotDiagOn=static_cast<uint8_t>(rotDiagOn|2u);
            rotDiagChecked=1u;
        }
        return (rotDiagOn&1u)!=0u;
    }
    bool isExtSimCmpOn() {
        (void)isRotDiagOn();
        return (rotDiagOn&2u)!=0u;
    }
    static void recordDisp0SurfaceMeta(OSObject *surface,uint32_t w,uint32_t h,uint32_t stride,uint32_t fmt) {
        __atomic_store_n(&gTb376fcDisp0LastWidth,w,__ATOMIC_RELAXED);
        __atomic_store_n(&gTb376fcDisp0LastHeight,h,__ATOMIC_RELAXED);
        __atomic_store_n(&gTb376fcDisp0LastStride,stride,__ATOMIC_RELAXED);
        __atomic_store_n(&gTb376fcDisp0LastFormat,fmt,__ATOMIC_RELAXED);
        __atomic_store_n(&gTb376fcDisp0LastSurfKey,static_cast<uint64_t>(reinterpret_cast<uintptr_t>(surface)),__ATOMIC_RELEASE);
    }
    static uint32_t rotCrc32Word(uint32_t crc,uint32_t word) {
        uint32_t c=crc^word;
        for(uint32_t bit=0u;bit<32u;++bit) {
            const uint32_t mask=static_cast<uint32_t>(0u-(c&1u));
            c=(c>>1u)^(0xedb88320u&mask);
        }
        return c;
    }
    void logRotDiagDisp0Flip(OSObject *surface,IOMemoryDescriptor *memory,int slot,uint32_t w,uint32_t h,uint32_t stride) {
        const bool rotOn=isRotDiagOn();
        const bool extCmpOn=isExtSimCmpOn();
        if((!rotOn && !extCmpOn) || !memory || w==0u || h==0u || stride<w*4u)return;
        const uint32_t geom=((w&0xffffu)<<16u)|(h&0xffffu);
        const uint32_t fl=native_legacy_direct[0];
        if(geom!=rotDiagLastGeom) {
            rotDiagLastGeom=geom;
            rotDiagBurst=8u;
        }
        if(rotDiagBurst==0u && (fl&(rotOn?63u:15u))>1u)return;
        if(rotDiagBurst>0u)rotDiagBurst=static_cast<uint16_t>(rotDiagBurst-1u);
        const uint64_t memLen=static_cast<uint64_t>(memory->getLength());
        uint32_t crc=0xffffffffu,nz=0u,ctr=0u;
        for(uint32_t i=0u;i<64u;++i) {
            const uint32_t gy=i/8u,gx=i%8u;
            const uint32_t py=static_cast<uint32_t>((static_cast<uint64_t>(gy*2u+1u)*static_cast<uint64_t>(h))/16ull);
            const uint32_t pxX=static_cast<uint32_t>((static_cast<uint64_t>(gx*2u+1u)*static_cast<uint64_t>(w))/16ull);
            if(pxX>=w || py>=h)continue;
            const uint64_t off=static_cast<uint64_t>(py)*static_cast<uint64_t>(stride)+static_cast<uint64_t>(pxX)*4ull;
            if(off+4ull>memLen)continue;
            uint32_t px=0u;
            if(memory->readBytes(static_cast<IOByteCount>(off),&px,4u)!=4u)continue;
            if(i==36u)ctr=px;
            if((px&0x00ffffffu)!=0u)nz=nz+1u;
            crc=rotCrc32Word(crc,px);
        }
        crc=~crc;
        __atomic_store_n(&gTb376fcDisp0LastCrc,crc,__ATOMIC_RELAXED);
        __atomic_store_n(&gTb376fcDisp0LastNz,nz,__ATOMIC_RELAXED);
        if(!rotOn)return;
        const uint32_t hz=tb376fc_dfps_active_hz;
        const uint32_t uf0=tb376fc_dfps_uflow0,uf1=tb376fc_dfps_uflow1;
        const uint32_t fb=native_legacy_direct[7],lt=native_legacy_direct[3];
        const uint32_t fsr=tb376fc_dpu_direct_fsr();
        uint32_t sub=0u,ret=0u,det[3]={0u,0u,4u};
        const uint32_t subF=queryGpuFences(&sub,&ret,det)?sub:0u;
        const uint32_t useCnt=surface?tb376fc_surface_get_use_count(surface):0u;
        IOLog("[tb376fc-rot0] fl=%u s=%d %ux%u st=%u crc=%08x nz=%u ctr=%08x hz=%u sw=%u/%u uf=%u,%u fb=%u lt=%u fsr=%x f=%u u=%u\n",
              fl,slot,w,h,stride,crc,nz,ctr,hz,
              static_cast<unsigned>(tb376fc_promo_switches_120),
              static_cast<unsigned>(tb376fc_promo_switches_60),
              uf0,uf1,fb,lt,fsr,subF,useCnt);
        tb376fc_otg_ring_log(2u,0x0au,15u,crc,
            ((nz&0xffu)<<24u)|((hz&0xffu)<<16u)|((static_cast<uint32_t>(slot&0xf))<<12u)|(fb&0xfffu),
            (fl&0xffffu)|(((uf0+uf1)&0xffffu)<<16u));
    }
    static bool queryGpuFences(uint32_t *submitted,uint32_t *retired,uint32_t detail[3]) {
        return &native_adreno_fences_detail?native_adreno_fences_detail(submitted,retired,detail):
            (&native_adreno_fences && native_adreno_fences(submitted,retired));
    }
    void captureSlotFence(unsigned i) {
        uint32_t sub=0,ret=0,det[3]={0,0,4};
        if(queryGpuFences(&sub,&ret,det)){validatedFence[i]=sub;validatedFenceKnown[i]=true;}
        else{validatedFence[i]=0;validatedFenceKnown[i]=false;}
    }
    void snapshotPendingFence(const OriginalLegacySwapRequest *request) {
        if(!request)return;
        for(unsigned i=0;i<8;++i)if(validated[i]==request){if(!validatedFenceKnown[i])captureSlotFence(i);return;}
    }
    bool lookupValidatedFence(const OriginalLegacySwapRequest *request,uint32_t *outFence) const {
        if(!request || !outFence)return false;
        for(unsigned i=0;i<8;++i)if(validated[i]==request && validatedFenceKnown[i]){*outFence=validatedFence[i];return true;}
        return false;
    }
    static uint64_t nowUs() {uint64_t ns=0;absolutetime_to_nanoseconds(mach_absolute_time(),&ns);return ns/1000;}
    unsigned validatedCount() const {unsigned n=0;for(auto entry: validated)if(entry)++n;return n;}
    void stat(unsigned index) {native_legacy_swapstat[index]=native_legacy_swapstat[index]+1;}
    void note(unsigned event,int slot,const OriginalLegacySwapRequest *request) {
        if(&native_gpu_trace_enabled && native_gpu_trace_enabled()) {
            OSObject *surface=nullptr;
            if(request)memcpy(&surface,reinterpret_cast<const unsigned char *>(request)+kRequestSurfaces,sizeof(surface));
            IOMemoryDescriptor *memory=surface?native_legacy_surface_descriptor(surface):nullptr;
            uint64_t physical=0;
            // Validation precedes prepare(). Only a retained direct slot owns wired pages.
            for(const auto &wired:directSlots)if(wired.surface==surface && wired.memory==memory){physical=wired.physical;break;}
            gpuTraceEvent(GpuTraceDisplay,0,traceId(request),event,uint64_t(uintptr_t(request)),uint64_t(uintptr_t(surface)),physical,
                          slot,shownSlot,pendingSlot,validatedCount());
            if(surface && (event==1 || event==4))gpuTraceEvent(GpuTraceDisplaySurface,0,traceId(request),physical,native_legacy_surface_width(surface),
                native_legacy_surface_height(surface),native_legacy_surface_stride(surface),native_legacy_surface_format(surface),
                native_legacy_surface_allocation(surface),memory?memory->getLength():0);
        }
        uint32_t submitted=0,retired=0;uint32_t outstanding=0;
        if(&native_adreno_fences && native_adreno_fences(&submitted,&retired)){const int32_t d=int32_t(submitted-retired);outstanding=d>0?(d>255?255:uint32_t(d)):0;}
        if(!native_legacy_ring_cap)return;
        const uint32_t n=native_legacy_ring_count;volatile uint64_t *at=native_legacy_ring[n&(native_legacy_ring_cap-1)];
        at[0]=nowUs();
        at[1]=uint64_t(event)<<56|uint64_t(slot+1)<<48|uint64_t(validatedCount()&255)<<40|uint64_t(outstanding)<<24|((uintptr_t(request)>>4)&0xffffff);
        native_legacy_ring_count=n+1;
    }
    // Microseconds since this request was validated, 0 when it is not tracked.
    uint64_t sinceValidated(const OriginalLegacySwapRequest *request) const {
        for(unsigned i=0;i<8;++i)if(validated[i]==request && validatedAt[i])return nowUs()-validatedAt[i];
        return 0;
    }
    void noteFlipDelay(const OriginalLegacySwapRequest *request) {
        const uint64_t us=sinceValidated(request);
        if(!us)return;
        native_legacy_swapstat[14]=native_legacy_swapstat[14]+uint32_t(us);
        if(us>native_legacy_swapstat[13])native_legacy_swapstat[13]=uint32_t(us>0xffffffffull?0xffffffffull:us);
        if(us>100000) {
            stat(12);
            if(!native_legacy_snap_count && native_legacy_ring_cap) {
                const uint32_t n=native_legacy_ring_count;
                for(unsigned i=0;i<64;++i) {
                    const uint32_t from=n>=64?n-64+i:i;
                    const uint32_t mask=native_legacy_ring_cap-1;native_legacy_snap[i][0]=from<n?native_legacy_ring[from&mask][0]:0;native_legacy_snap[i][1]=from<n?native_legacy_ring[from&mask][1]:0;
                }
                native_legacy_snap_count=1;
            }
        }
    }
    void addValidated(const OriginalLegacySwapRequest *request) {
        // Fence monotonicity: record validate-time fence ONLY as a monotonic minimum floor (never a target ceiling).
        if(isValidated(request))return;
        for(unsigned i=0;i<8;++i)if(!validated[i]){validated[i]=request;validatedAt[i]=nowUs();captureSlotFence(i);return;}
        validated[0]=request;validatedAt[0]=nowUs();captureSlotFence(0);
    }
    const OriginalLegacySwapRequest *gpuRequest=nullptr;
    uint64_t gpuTraceRequest=0;
    uint64_t gpuLength=0;
    bool gpuBypass=false;
    // The swap of the frame the GPU client is copying already retired (boot-arg early-retire, default 1). Retiring the offered
    // swap releases the frame shown before it, whose copy has finished (transferred held this one back); the offered frame itself stays
    // in use until the next swap retires, so the compositor never writes a frame the GPU is still reading.
    bool gpuRetired=false;
    // How a half-float surface is encoded (boot-arg fb-half=2: values already sRGB-encoded), as the GPU client converts it.
    static uint32_t halfOfferFormat() {
        unsigned mode=1;PE_parse_boot_argn("fb-half",&mode,sizeof(mode));
        return mode==2?NGP_RGBA16F_ENCODED:NGP_RGBA16F_LINEAR;
    }
    // The refresh tick runs on the family's work loop, the loop of the command gate that registers and removes the vsync clients, so the
    // client queue (kLegacyVsyncClients) never changes while the sender walks it.
    IOTimerEventSource *vsyncTimer=nullptr;
    uint64_t vsyncInterval=0,vsyncNext=0;
    unsigned vsyncHz=0;
    bool vsyncArmed=false;
    bool vsyncPausedByPower=false;
    // Direct scanout state, used on the work loop only. DPU 9.2 inside the MDP block (0xae01000): VIG 0 and 1 at 0x4000 and 0x6000 (source
    // address 0 at +0x14, stride 0 at +0x24; VIG 1 takes the right half through its own source x), CTL 0 at 0x15000 (flush at +0x18, VIG 0
    // and 1 are bits 0 and 1). i562: a flush of the two pipes latched within 5.4 ms with no start (the panel refreshes by itself).
    struct DirectSlot {OSObject *surface;IOMemoryDescriptor *memory;uint32_t iova;uint64_t used,physical;};
    static constexpr unsigned kDirectSlots=4;
    DirectSlot directSlots[kDirectSlots]={};
    IOMemoryMap *mdpMap=nullptr;
    volatile uint32_t *mdp=nullptr;
    uint64_t *directPages=nullptr;
    IOTimerEventSource *latchTimer=nullptr;
    const OriginalLegacySwapRequest *latchRequest=nullptr;
    uint64_t latchStart=0,directClock=0;
    int shownSlot=-1,pendingSlot=-1;
    uint32_t shownStride=0;
    // Keep the first successful fence snapshot for this request across pending and busy polls.
    const OriginalLegacySwapRequest *fenceFor=nullptr;
    uint32_t fenceTarget=0;
    uint64_t fenceSince=0;
    bool fenceCaptured=false,fenceSlow=false;
    IOTimerEventSource *fenceTimer=nullptr;
    bool directOn=false,directBoot=true;
    // Scanout & pacing state (zero-initialized by IOKit IOMallocZero; no in-class initializers to keep C2 binding window intact)
    IOInterruptEventSource *fenceWakeSource;
    uint64_t vsyncTicksPerSec,hwPeriodTicks,hwLastSampleTime;
    uint32_t hwVtotal,hwLatchLine,hwLastFrame,hwLastLine;
    int32_t vsyncPhaseUs;
    bool vsyncLockOn,hwLatchCalibrated,hwHaveLastSample;
    bool latchPending,latchRetired,dpuUseCountVerified,dpuUseCountOk,gpuNeedsBootFlip;
    bool bootLogoCfgChecked,bootLogoDone;
    uint32_t dpuEarlyMode,latchPreFrame,bootLogoCount;
    uint32_t *bootLogoScratch;
    OSObject *bootLogoSurf[4];
    uint64_t bootLogoHash[4];
    OSObject *scanoutShownSurf,*scanoutPendingSurf;
    int scanoutShownSlot,scanoutPendingSlot;
    bool earlyFenceActive;
    int earlyFenceSlot;
    uint32_t earlyFenceTarget,earlyFenceStride;
    uint64_t earlyFenceSince;
    uint32_t lastFrameGpuWaitUs,emaGpuWaitUs,lastFenceOutstanding;
    uint32_t earlyM2Count,earlyM1Count,idleUseBaseline;
    const OriginalLegacySwapRequest *lastThrottledReq;
    uint32_t fencePollUs() const {
        uint32_t f=0u,ln=0u;
        const bool haveHw=(vsyncLockOn && hwVtotal>0u && readHwDpuCounters(&f,&ln));
        const uint64_t period=hwPeriodTicks?hwPeriodTicks:vsyncInterval;
        const uint64_t tps=vsyncTicksPerSec?vsyncTicksPerSec:19200000ull;
        const uint32_t periodUs=(tps>0ull)?static_cast<uint32_t>((period*1000000ull)/tps):0u;
        return tb376fcDispComputeFenceBackupPollUs(
            fenceWakeSource!=nullptr,ln,hwLatchLine,hwVtotal,periodUs,
            haveHw && hwLatchCalibrated,TB376FC_DISP_VBLANK_GUARD_LINES);
    }
    void recordFrameGpuWaitUs(uint32_t us) {
        lastFrameGpuWaitUs=us;
        const uint32_t clamped=(us>20000u)?20000u:us;
        emaGpuWaitUs=(emaGpuWaitUs*3u+clamped+2u)/4u;
    }
    bool isActiveDirectSwapchainSlot(unsigned k) const {
        if(k>=kDirectSlots)return false;
        const uint32_t curFlips=static_cast<uint32_t>(native_legacy_direct[0]);
        return tb376fcDispIsActiveSwapchainSlot(
            directSlots[k].surface!=nullptr,
            curFlips,
            gDispSlotPacing[k].lastFlipSeq,
            gDispSlotPacing[k].flipsSinceMap);
    }
    unsigned activeSwapchainSlotCount() const {
        unsigned n=0u;
        for(unsigned k=0u;k<kDirectSlots;++k) {
            if(isActiveDirectSwapchainSlot(k))++n;
        }
        return n;
    }
    bool hasFreeOtherActiveSwapchainSlot(int slotA,int slotB) const {
        unsigned otherActive=0u,otherFree=0u;
        const uint32_t base=dpuUseCountVerified?idleUseBaseline:2u;
        for(unsigned k=0u;k<kDirectSlots;++k) {
            if(int(k)==slotA || int(k)==slotB)continue;
            if(!isActiveDirectSwapchainSlot(k))continue;
            if(int(k)==pendingSlot || (scanoutPendingSurf && int(k)==scanoutPendingSlot) ||
               (earlyFenceActive && int(k)==earlyFenceSlot))continue;
            OSObject *s=directSlots[k].surface;
            if(!s)continue;
            ++otherActive;
            if(tb376fc_surface_get_use_count(s)<=base)++otherFree;
        }
        return (otherActive>0u) && (otherFree>0u);
    }
    bool hasFreeOtherDirectSlot(int slotA,int slotB) const {
        unsigned otherMapped=0u,otherFree=0u;
        const uint32_t base=dpuUseCountVerified?idleUseBaseline:2u;
        for(unsigned k=0u;k<kDirectSlots;++k) {
            if(int(k)==slotA || int(k)==slotB)continue;
            OSObject *s=directSlots[k].surface;
            if(!s)continue;
            ++otherMapped;
            if(tb376fc_surface_get_use_count(s)<=base)++otherFree;
        }
        return (otherMapped==0u) || (otherFree>0u);
    }
    bool allowSyncEarlyPreFence(int slot) const {
        const bool extOn=(tb376fc_dp_ext_is_active()!=0u);
        const bool hasShown=(shownSlot>=0 && shownSlot<int(kDirectSlots) && directSlots[shownSlot].surface!=nullptr);
        return tb376fcDispAllowSyncEarlyPreFence(
            tb376fcDispSyncMode(),dpuEarlyMode,
            dpuUseCountVerified && dpuUseCountOk,extOn,
            activeSwapchainSlotCount(),shownSlot,slot,hasShown,
            validatedCount(),hasFreeOtherActiveSwapchainSlot(slot,shownSlot));
    }
    bool allowEarlyMode2(int slot,const OriginalLegacySwapRequest *req) {
        const bool extOn=(tb376fc_dp_ext_is_active()!=0u);
        const bool hasShown=(shownSlot>=0 && shownSlot<int(kDirectSlots) && directSlots[shownSlot].surface!=nullptr);
        const bool ok=tb376fcDispAllowEarlyMode2Policy(
            dpuEarlyMode,dpuUseCountOk || !dpuUseCountVerified,extOn,
            shownSlot,slot,hasShown,validatedCount(),
            hasFreeOtherDirectSlot(slot,shownSlot),
            lastFenceOutstanding,lastFrameGpuWaitUs,emaGpuWaitUs);
        if(dpuEarlyMode==3u && !extOn && hasShown && slot>=0 && slot!=shownSlot) {
            if(!ok) {
                if(lastThrottledReq!=req) {
                    lastThrottledReq=req;
                    tb376fc_disp_early_throttled=tb376fc_disp_early_throttled+1u;
                }
            } else {
                lastThrottledReq=nullptr;
            }
        }
        return ok;
    }
    bool allowEarlyMode1(int slot) const {
        const bool hasShown=(shownSlot>=0 && shownSlot<int(kDirectSlots) && directSlots[shownSlot].surface!=nullptr);
        return tb376fcDispAllowEarlyMode1Policy(
            dpuEarlyMode,dpuUseCountOk,(tb376fc_dp_ext_is_active()!=0u),
            true,shownSlot,slot,hasShown);
    }
    static constexpr uint32_t kVig[2]={0x4000,0x6000},kCtlFlush=0x15018,kBootIova=0x80000000U,kBootStride=0x36c0;
    static constexpr uint32_t kIntf1Base=0x35000U,kIntf1FrameCount=0x350acU,kIntf1LineCount=0x350b0U,kIntf1Underrun=0x35268U;
    static constexpr uint32_t kIntf2Base=0x36000U,kIntf2LineCount=0x360b0U,kIntf2Underrun=0x36268U;
    static constexpr uint32_t kLatchPollUs=100U,kFencePollUs=100U;
    static int64_t signedCircularDelta(uint32_t a,uint32_t b,uint32_t mod) {
        int64_t d=static_cast<int64_t>(a)-static_cast<int64_t>(b);
        const int64_t half=static_cast<int64_t>(mod/2u);
        if(d>=half)d-=static_cast<int64_t>(mod);
        if(d<-half)d+=static_cast<int64_t>(mod);
        return d;
    }
    bool readHwDpuCounters(uint32_t *outFrame,uint32_t *outLine) const {
        if(!mdp || !hwVtotal)return false;
        for(unsigned attempt=0;attempt<4u;++attempt) {
            const uint32_t f0=mdp[kIntf1FrameCount/4];
            __asm__ volatile("dsb ld" ::: "memory");
            const uint32_t ln=mdp[kIntf1LineCount/4]&0xffffu;
            __asm__ volatile("dsb ld" ::: "memory");
            const uint32_t f1=mdp[kIntf1FrameCount/4];
            __asm__ volatile("dsb ld" ::: "memory");
            if(f0==f1 && ln<hwVtotal){*outFrame=f0;*outLine=ln;return true;}
        }
        return false;
    }
    void calibrateHwLatch(uint32_t *outFrame=nullptr,uint32_t *outLine=nullptr) {
        uint32_t f=0,ln=0;
        if(!readHwDpuCounters(&f,&ln))return;
        if(outFrame)*outFrame=f;
        if(outLine)*outLine=ln;
        const uint64_t now=mach_absolute_time();
        if(hwHaveLastSample && vsyncInterval>0ull) {
            const uint64_t nextPer=tb376fcDispEstimatePeriodTicks(
                hwLastFrame,hwLastLine,hwLastSampleTime,f,ln,now,
                hwVtotal,vsyncInterval,hwPeriodTicks);
            if(nextPer!=hwPeriodTicks) {
                hwPeriodTicks=nextPer;
                tb376fc_vsync_pll_period_ticks=hwPeriodTicks;
            }
        }
        if(!vsyncWanted()) {
            hwHaveLastSample=true;hwLastFrame=f;hwLastLine=ln;hwLastSampleTime=now;
        }
        if(!tb376fcDispShouldAcceptLatchCalibration(hwLatchCalibrated,gDispLastLatchPollUs,kLatchPollUs)) {
            return;
        }
        const uint64_t period=hwPeriodTicks?hwPeriodTicks:vsyncInterval;
        const uint64_t tps=vsyncTicksPerSec?vsyncTicksPerSec:19200000ull;
        const uint64_t periodUs=(period*1000000ull)/tps;
        const uint32_t halfPollLines=(periodUs>0ull)?static_cast<uint32_t>(((kLatchPollUs/2u)*static_cast<uint64_t>(hwVtotal))/periodUs):0u;
        const uint32_t estLine=(ln+hwVtotal-(halfPollLines%hwVtotal))%hwVtotal;
        if(!hwLatchCalibrated) {hwLatchLine=estLine;hwLatchCalibrated=true;}
        else {
            const int64_t d=tb376fcDispSignedCircularDelta(estLine,hwLatchLine,hwVtotal);
            int64_t next=static_cast<int64_t>(hwLatchLine)+(d/4);
            while(next<0)next+=static_cast<int64_t>(hwVtotal);
            hwLatchLine=static_cast<uint32_t>(next%static_cast<int64_t>(hwVtotal));
        }
        tb376fc_vsync_pll_latch_line=hwLatchLine;
    }
    bool pinPendingScanoutSurface(OSObject *surf,int slot) {
        if(!surf || slot<0)return false;
        releasePendingScanoutSurface();
        if(!dpuUseCountVerified) {
            dpuUseCountVerified=true;
            const uint32_t before=tb376fc_surface_get_use_count(surf);
            tb376fc_surface_inc_use_count(surf);
            const uint32_t after=tb376fc_surface_get_use_count(surf);
            if(after<=before) {
                dpuUseCountOk=false;
                dpuEarlyMode=0u;tb376fc_disp_dpu_early_mode=0u;
                tb376fc_disp_dpu_early_fallbacks=tb376fc_disp_dpu_early_fallbacks+1u;
                IOLog("[tb376fc-dpu-early] self-check FAIL before=%u after=%u -> fallback mode=0\n",before,after);
                return false;
            }
            dpuUseCountOk=true;
            const uint32_t extra=(surf==scanoutShownSurf)?2u:1u;
            idleUseBaseline=(before>extra)?(before-extra):0u;
            surf->retain();scanoutPendingSurf=surf;scanoutPendingSlot=slot;
            IOLog("[tb376fc-dpu-early] self-check PASS before=%u after=%u mode=%u base=%u -> scanout-pin active\n",
                  before,after,dpuEarlyMode,idleUseBaseline);
            tb376fcDispPollLiveUnderrunsFromMdp(mdp);
            IOLog("[tb376fc-dfps-diag] hz=%u st=0x%x pre=%uHz post=%uHz skew=(%u->%u) ufln_post=(0x%x,0x%x) uf_cnt=(%u,%u) rpmh=%u clk=%u qos=%u\n",
                  tb376fc_dfps_active_hz,tb376fc_dfps_state,tb376fc_dfps_pre_hz,tb376fc_dfps_post_hz,
                  tb376fc_dfps_pre_skew,tb376fc_dfps_post_skew,
                  tb376fc_dfps_ufln_post0,tb376fc_dfps_ufln_post1,
                  tb376fc_dfps_uf_cnt0,tb376fc_dfps_uf_cnt1,
                  tb376fc_dfps_rpmh_ok,tb376fc_dfps_clk_ok,tb376fc_dfps_qos_ok);
            IOLog("[tb376fc-promo] diag mode=%u rdy=%u st=%u hz=%u tmr=%u sw=(%u,%u,%u) sty=%u flt=%u\n",
                  static_cast<unsigned>(gDispPromo.mode),
                  static_cast<unsigned>(gDispPromo.hwReady),
                  static_cast<unsigned>(gDispPromo.fsmState),
                  static_cast<unsigned>(tb376fc_dfps_active_hz),
                  gDispPromoTimer?1u:0u,
                  static_cast<unsigned>(gDispPromo.switchesTo120),
                  static_cast<unsigned>(gDispPromo.switchesTo60),
                  static_cast<unsigned>(gDispPromo.switchesTo30),
                  static_cast<unsigned>(gDispPromo.stylusBoosts),
                  static_cast<unsigned>(gDispPromo.faults));
            tb376fcLogUefiHandoff("flip1",true);
            tb376fcLogPrecleanFb(true);
            return true;
        }
        if(!dpuUseCountOk)return false;
        surf->retain();
        tb376fc_surface_inc_use_count(surf);
        scanoutPendingSurf=surf;scanoutPendingSlot=slot;
        return true;
    }
    void releasePendingScanoutSurface() {
        OSObject *surf=scanoutPendingSurf;
        if(!surf)return;
        scanoutPendingSurf=nullptr;scanoutPendingSlot=-1;
        if(dpuUseCountOk)tb376fc_surface_dec_use_count(surf);
        surf->release();
    }
    void releaseShownScanoutSurface() {
        OSObject *surf=scanoutShownSurf;
        if(!surf)return;
        scanoutShownSurf=nullptr;scanoutShownSlot=-1;
        if(dpuUseCountOk)tb376fc_surface_dec_use_count(surf);
        surf->release();
    }
    static constexpr size_t kBootLogoScratchBytes=1536u*768u*sizeof(uint32_t);
    void freeBootLogoScratch() {
        if(bootLogoScratch){IOFreeData(bootLogoScratch,kBootLogoScratchBytes);bootLogoScratch=nullptr;}
    }
    void markBootLogoDone(const char *why) {
        if(bootLogoDone)return;
        bootLogoDone=true;
        freeBootLogoScratch();
        if(bootLogoCount>0u && why)IOLog("[tb376fc-bootlogo] done (%s) after %u frame(s) -> 0-overhead passthrough\n",why,bootLogoCount);
    }
    static uint64_t hashBootLogoBody(const uint8_t *base,uint64_t stride,uint32_t width,uint32_t height) {
        const int32_t cx=int32_t(width/2u),cy=int32_t(height/2u);
        uint64_t h=0xcbf29ce484222325ull;
        for(int32_t dy=-160;dy<=40;dy+=16) {
            const int32_t y=cy+dy;
            if(y<0 || y>=int32_t(height))continue;
            const uint32_t *row=reinterpret_cast<const uint32_t *>(base+uint64_t(y)*stride);
            for(int32_t dx=-280;dx<=280;dx+=8) {
                const int32_t x=cx+dx;
                if(x<0 || x>=int32_t(width))continue;
                h=(h^(row[x]&0x00ffffffu))*0x100000001b3ull;
            }
        }
        return h?h:1ull;
    }
    bool unsquashBootLogoBuffer(uint8_t *base,uint64_t bufLen,uint64_t stride,uint32_t width,uint32_t height,OSObject *key,bool cachedMap) {
        if(bootLogoDone)return false;
        if(!bootLogoCfgChecked) {
            bootLogoCfgChecked=true;
            unsigned fix=1u;PE_parse_boot_argn("tb376fc-bootlogo-fix",&fix,sizeof(fix));
            gTb376fcBootLogoFixMode=fix;
            if(fix==0u){bootLogoDone=true;return false;}
        }
        const uint32_t dtRot=tb376fcReadChosenDisplayRotation();
        if(gTb376fcBootLogoFixMode==1u && tb376fcDispBootLogoShouldSkipForRotation(dtRot)) {
            bootLogoDone=true;
            freeBootLogoScratch();
            IOLog("[tb376fc-bootlogo] skip (dt rot=%u) -> 0-overhead passthrough\n",
                  static_cast<unsigned>(dtRot));
            return false;
        }
        if(!base || width<1280u || height<900u || width<=height || stride<uint64_t(width)*4u ||
           uint64_t(height-1u)*stride+uint64_t(width)*4u>bufLen)return false;
        const uint32_t pts[8][2]={
            {64u,64u},{width-64u,64u},{64u,height-64u},{width-64u,height-64u},
            {width/2u,120u},{width/2u,height-120u},{200u,height/2u},{width-200u,height/2u},
        };
        for(unsigned i=0u;i<8u;++i) {
            const uint64_t off=uint64_t(pts[i][1])*stride+uint64_t(pts[i][0])*4u;
            if(cachedMap)flush_dcache64(addr64_t(uintptr_t(base+(off&~63ull))),64u,false);
            uint32_t px=0u;memcpy(&px,base+off,4u);
            if((px&0x00ffffffu)!=0u){markBootLogoDone("ui");return false;}
        }
        const int32_t cx=int32_t(width/2u),cy=int32_t(height/2u);
        constexpr int32_t kSrcHalfW=768,kSrcHalfH=384,kDstHalfW=448,kClearHalfW=560,kDstHalfH=384;
        const int32_t sxMin=(cx-kSrcHalfW>0)?(cx-kSrcHalfW):0;
        const int32_t sxMax=(cx+kSrcHalfW<int32_t(width))?(cx+kSrcHalfW):int32_t(width);
        const int32_t syMin=(cy-kSrcHalfH>0)?(cy-kSrcHalfH):0;
        const int32_t syMax=(cy+kSrcHalfH<int32_t(height))?(cy+kSrcHalfH):int32_t(height);
        const int32_t srcW=sxMax-sxMin;
        if(srcW<=2 || syMax-syMin<=2)return false;
        if(cachedMap)flush_dcache64(addr64_t(uintptr_t(base+uint64_t(syMin)*stride)),unsigned(uint64_t(syMax-syMin)*stride),false);
        const uint64_t preHash=hashBootLogoBody(base,stride,width,height);
        int keySlot=-1;
        for(unsigned i=0u;i<4u;++i) {
            if(bootLogoSurf[i]==key && bootLogoHash[i]!=0ull) {
                if(bootLogoHash[i]==preHash)return false;
                keySlot=int(i);break;
            }
            if(keySlot<0 && !bootLogoSurf[i] && !bootLogoHash[i])keySlot=int(i);
        }
        if(keySlot<0)keySlot=int(bootLogoCount&3u);
        if(!bootLogoScratch) {
            bootLogoScratch=static_cast<uint32_t *>(IOMallocData(kBootLogoScratchBytes));
            if(!bootLogoScratch)return false;
        }
        bool hasLogo=false;
        for(int32_t y=syMin;y<syMax;++y) {
            const uint32_t *srow=reinterpret_cast<const uint32_t *>(base+uint64_t(y)*stride);
            uint32_t *drow=bootLogoScratch+uint64_t(y-syMin)*uint64_t(srcW);
            for(int32_t x=sxMin;x<sxMax;++x) {
                const uint32_t px=srow[x];
                drow[x-sxMin]=px;
                const uint32_t rgb=px&0x00ffffffu;
                if(rgb!=0u) {
                    hasLogo=true;
                    const int32_t r=int32_t((rgb>>16)&0xffu),g=int32_t((rgb>>8)&0xffu),b=int32_t(rgb&0xffu);
                    const int32_t mx=r>g?(r>b?r:b):(g>b?g:b);
                    const int32_t mn=r<g?(r<b?r:b):(g<b?g:b);
                    if(mx-mn>16){markBootLogoDone("color");return false;}
                }
            }
        }
        if(!hasLogo)return false;
        if(gTb376fcBootLogoFixMode==1u) {
            uint32_t bboxW=0u,bboxH=0u;
            if(!tb376fcDispBootLogoMeasureCoreBbox(bootLogoScratch,srcW,syMax-syMin,syMin,cy,&bboxW,&bboxH) ||
               !tb376fcDispBootLogoBboxNeedsUnsquash(bboxW,bboxH)) {
                if(__atomic_exchange_n(&gTb376fcBootLogoAspectLogged,1u,__ATOMIC_ACQ_REL)==0u) {
                    IOLog("[tb376fc-bootlogo] aspect ok (%ux%u rot=%u) -> passthrough\n",
                          static_cast<unsigned>(bboxW),static_cast<unsigned>(bboxH),
                          static_cast<unsigned>(dtRot));
                }
                return false;
            }
        }
        const int32_t dyMin=(cy-kDstHalfH>0)?(cy-kDstHalfH):0;
        const int32_t dyMax=(cy+kDstHalfH<int32_t(height))?(cy+kDstHalfH):int32_t(height);
        const int32_t dxMin=(cx-kClearHalfW>0)?(cx-kClearHalfW):0;
        const int32_t dxMax=(cx+kClearHalfW<int32_t(width))?(cx+kClearHalfW):int32_t(width);
        for(int32_t dy=dyMin;dy<dyMax;++dy) {
            uint32_t *out=reinterpret_cast<uint32_t *>(base+uint64_t(dy)*stride);
            const int32_t syFp8=(cy<<8)+int32_t((int64_t(dy-cy)*int64_t(height)*256)/int64_t(width));
            const int32_t sy0=syFp8>>8;
            const uint32_t wy=uint32_t(syFp8)&0xffu;
            const bool yIn=(sy0>=syMin && (sy0+1)<syMax);
            const uint32_t *sr0=yIn?(bootLogoScratch+uint64_t(sy0-syMin)*uint64_t(srcW)):nullptr;
            const uint32_t *sr1=yIn?(bootLogoScratch+uint64_t(sy0+1-syMin)*uint64_t(srcW)):nullptr;
            for(int32_t dx=dxMin;dx<dxMax;++dx) {
                if(!yIn || dx<cx-kDstHalfW || dx>=cx+kDstHalfW){out[dx]=0xff000000u;continue;}
                const int32_t sxFp8=(cx<<8)+int32_t((int64_t(dx-cx)*int64_t(width)*256)/int64_t(height));
                const int32_t sx0=sxFp8>>8;
                if(sx0<sxMin || (sx0+1)>=sxMax){out[dx]=0xff000000u;continue;}
                const uint32_t px00=sr0[sx0-sxMin],px10=sr0[sx0+1-sxMin],px01=sr1[sx0-sxMin],px11=sr1[sx0+1-sxMin];
                if(((px00|px10|px01|px11)&0x00ffffffu)==0u){out[dx]=0xff000000u;continue;}
                const uint32_t wx=uint32_t(sxFp8)&0xffu;
                const uint32_t w00=(256u-wx)*(256u-wy),w10=wx*(256u-wy),w01=(256u-wx)*wy,w11=wx*wy;
                const uint32_t b=(((px00&0xffu)*w00+(px10&0xffu)*w10+(px01&0xffu)*w01+(px11&0xffu)*w11+32768u)>>16);
                const uint32_t g=(((((px00>>8)&0xffu)*w00+((px10>>8)&0xffu)*w10+((px01>>8)&0xffu)*w01+((px11>>8)&0xffu)*w11)+32768u)>>16);
                const uint32_t r=(((((px00>>16)&0xffu)*w00+((px10>>16)&0xffu)*w10+((px01>>16)&0xffu)*w01+((px11>>16)&0xffu)*w11)+32768u)>>16);
                out[dx]=0xff000000u|(r<<16)|(g<<8)|b;
            }
        }
        bootLogoSurf[keySlot]=key;
        bootLogoHash[keySlot]=hashBootLogoBody(base,stride,width,height);
        if(cachedMap)flush_dcache64(addr64_t(uintptr_t(base+uint64_t(dyMin)*stride)),unsigned(uint64_t(dyMax-dyMin)*stride),false);
        __asm__ volatile("dsb sy" ::: "memory");
        bootLogoCount=bootLogoCount+1u;
        if(bootLogoCount<=4u)IOLog("[tb376fc-bootlogo] unsquashed frame#%u (%ux%u)\n",bootLogoCount,width,height);
        if(bootLogoCount>=600u)markBootLogoDone("cap");
        return true;
    }
    void maybeUnsquashBootLogoSurface(OSObject *surf,IOMemoryDescriptor *memory,uint64_t stride,uint32_t width,uint32_t height) {
        if(bootLogoDone || !memory || !width || !height)return;
        bool cached=true;
        IOMemoryMap *view=memory->map(kIOMapAnywhere|kIOMapCopybackCache);
        if(!view){cached=false;view=memory->map(kIOMapAnywhere|kIOMapDefaultCache);}
        if(view && view->getVirtualAddress()) {
            unsquashBootLogoBuffer(reinterpret_cast<uint8_t *>(view->getVirtualAddress()),view->getLength(),stride,width,height,surf,cached);
        }
        OSSafeReleaseNULL(view);
    }
    void maybeUnsquashBootLogoMapping() {
        if(bootLogoDone || !bootMapping || !bootMapping->getVirtualAddress())return;
        PE_Video video={};uint32_t w=0,h=0;getDisplayDimensions(&w,&h);
        if(tb376fcNldCurrentConsole(&video) ||
           !tb376fc_dpu_scaler_validate_pe_video(&gTb376fcDpuScaler,w,h,
               static_cast<uint32_t>(video.v_width),static_cast<uint32_t>(video.v_height)))return;
        unsquashBootLogoBuffer(reinterpret_cast<uint8_t *>(bootMapping->getVirtualAddress()),bootMapping->getLength(),video.v_rowBytes,w,h,this,false);
    }
    void promotePendingToShownScanout() {
        releaseShownScanoutSurface();
        scanoutShownSurf=scanoutPendingSurf;
        scanoutShownSlot=scanoutPendingSlot;
        scanoutPendingSurf=nullptr;
        scanoutPendingSlot=-1;
    }
    void failClosedDpuScaler(const char *reason) {
        if(!gTb376fcDpuScaler.plan.enabled)return;
        const uint32_t physW=gTb376fcDpuScaler.plan.dst_w;
        const uint32_t physH=gTb376fcDpuScaler.plan.dst_h;
        gTb376fcDpuScaler.diag_stage=3u;
        tb376fc_dpu_scaler_disable(&gTb376fcDpuScaler);
        if(physW>0u && physH>0u)installBootDimensions(physW,physH);
        IOLog("[tb376fc-dpu-scale] FAIL-CLOSED (%s) -> native %ux%u\n",
              reason?reason:"?",static_cast<unsigned>(physW),static_cast<unsigned>(physH));
    }
    void startDirect() {
        scanoutShownSlot=-1;scanoutPendingSlot=-1;earlyFenceSlot=-1;
        unsigned mode=0;PE_parse_boot_argn("dpu-scanout",&mode,sizeof(mode));
        if(mode<2 || !primary){failClosedDpuScaler("direct-off");return;}
        if(!tb376fcDpuDirectInit()){failClosedDpuScaler("smmu-init");return;}
        IODeviceMemory *memory=IODeviceMemory::withRange(0xae01000,0x8f000);
        mdpMap=memory?memory->map(kIOMapAnywhere|kIOMapInhibitCache):nullptr;
        if(memory)memory->release();
        directPages=static_cast<uint64_t *>(IOMallocData(8192*sizeof(uint64_t)));
        IOWorkLoop *loop=getWorkLoop();
        latchTimer=loop?IOTimerEventSource::timerEventSource(this,&NativeLegacyDisplay::latchFired):nullptr;
        fenceTimer=loop?IOTimerEventSource::timerEventSource(this,&NativeLegacyDisplay::fenceFired):nullptr;
        if(!mdpMap || !directPages || !latchTimer || !fenceTimer || loop->addEventSource(fenceTimer)!=kIOReturnSuccess || loop->addEventSource(latchTimer)!=kIOReturnSuccess) {
            OSSafeReleaseNULL(mdpMap);OSSafeReleaseNULL(latchTimer);OSSafeReleaseNULL(fenceTimer);
            if(directPages){IOFreeData(directPages,8192*sizeof(uint64_t));directPages=nullptr;}
            failClosedDpuScaler("direct-alloc");
            return;
        }
        fenceWakeSource=IOInterruptEventSource::interruptEventSource(this,&NativeLegacyDisplay::fenceWakeFired);
        if(fenceWakeSource) {
            if(loop->addEventSource(fenceWakeSource)==kIOReturnSuccess) {
                fenceWakeSource->enable();
                __atomic_store_n(&gTb376fcFenceWakeSource,fenceWakeSource,__ATOMIC_RELEASE);
            } else {OSSafeReleaseNULL(fenceWakeSource);}
        }
        mdp=reinterpret_cast<volatile uint32_t *>(mdpMap->getVirtualAddress());
        if(gTb376fcDpuScaler.plan.enabled) {
            const uint32_t physW=gTb376fcDpuScaler.plan.dst_w;
            const uint32_t physH=gTb376fcDpuScaler.plan.dst_h;
            Tb376fcDpuScalerMmioCtx mctx={mdp};
            const Tb376fcDpuScalerMmioOps sops={&mctx,tb376fcDpuScalerMmioRead32,tb376fcDpuScalerMmioWrite32};
            if(!tb376fc_dpu_scaler_capture_snapshot(&gTb376fcDpuScaler,&sops)) {
                if(physW>0u && physH>0u)installBootDimensions(physW,physH);
                IOLog("[tb376fc-dpu-scale] FAIL-CLOSED (snapshot) -> native %ux%u\n",
                      static_cast<unsigned>(physW),static_cast<unsigned>(physH));
            } else {
                IOLog("[tb376fc-dpu-scale] READY mode=%u %ux%u->%ux%u step=0x%x op=(0x%x,0x%x) qver=(0x%x,0x%x)\n",
                      static_cast<unsigned>(gTb376fcDpuScaler.plan.mode),
                      static_cast<unsigned>(gTb376fcDpuScaler.plan.src_w),
                      static_cast<unsigned>(gTb376fcDpuScaler.plan.src_h),
                      static_cast<unsigned>(gTb376fcDpuScaler.plan.dst_w),
                      static_cast<unsigned>(gTb376fcDpuScaler.plan.dst_h),
                      static_cast<unsigned>(gTb376fcDpuScaler.plan.phase_step_h),
                      static_cast<unsigned>(gTb376fcDpuScaler.pipe_op_mode_scaled[0]),
                      static_cast<unsigned>(gTb376fcDpuScaler.pipe_op_mode_scaled[1]),
                      static_cast<unsigned>(gTb376fcDpuScaler.abl_snap[0].qseed_hw_version),
                      static_cast<unsigned>(gTb376fcDpuScaler.abl_snap[1].qseed_hw_version));
            }
        }
        unsigned lockArg=1u;PE_parse_boot_argn("tb376fc-vsync-lock",&lockArg,sizeof(lockArg));
        vsyncLockOn=(lockArg!=0u);
        int32_t phaseArg=0;PE_parse_boot_argn("tb376fc-vsync-phase-us",&phaseArg,sizeof(phaseArg));
        if(phaseArg<-4000)phaseArg=-4000;
        if(phaseArg>4000)phaseArg=4000;
        vsyncPhaseUs=phaseArg;
        // Preserve post-GPU Mode 1 swap retirement by default (paired with Adreno KMD
        // per-surface VBlank latch protection and backboardd 2-quanta display sync)
        // unless tb376fc-dpu-early is explicitly overridden in boot-args.
        unsigned earlyArg=TB376FC_DISP_DEFAULT_EARLY_MODE;
        const bool hasExplicitEarly=PE_parse_boot_argn("tb376fc-dpu-early",&earlyArg,sizeof(earlyArg));
        dpuEarlyMode=tb376fcDispResolveEffectiveEarlyMode(tb376fcDispSyncMode(),hasExplicitEarly,earlyArg);
        tb376fc_disp_dpu_early_mode=dpuEarlyMode;
        const uint32_t i1En=mdp[(kIntf1Base+0x000u)/4],i1Hs=mdp[(kIntf1Base+0x008u)/4],i1Vp=mdp[(kIntf1Base+0x00cu)/4];
        const uint32_t hCycle=(i1Hs>>16)&0xffffu;
        if(i1En==1u && hCycle>0u && i1Vp>=hCycle*100u) {
            const uint32_t vt=i1Vp/hCycle;
            if(vt>=500u && vt<=16384u) {
                if((mdp[(kIntf1Base+0x0a8u)/4]&3u)!=3u){mdp[(kIntf1Base+0x0a8u)/4]=3u;__asm__ volatile("dsb st" ::: "memory");}
                hwVtotal=vt;
            }
        }
        tb376fc_vsync_pll_active=(vsyncLockOn && hwVtotal)?1u:0u;
        directOn=true;gDirectDisplay=this;
        IOLog("[tb376fc-disp-direct] INIT direct=1 vtotal=%u vsync_lock=%u phase_us=%d dpu_early=%u fence_wake=%u\n",
              hwVtotal,tb376fc_vsync_pll_active,vsyncPhaseUs,dpuEarlyMode,fenceWakeSource?1u:0u);
    }
    // The diagnostic screenshot reads the boot memory, which the display no longer scans: draw the surface on screen into it (rows of the
    // visible width) so the picture shows what the panel shows.
    friend void native_legacy_direct_snapshot(void);
    friend bool tb376fc_fbcap_capture_now(uint32_t tag);
    friend uint32_t tb376fc_fbcap_finalize(void);
    bool captureShownSurfaceLocked(uint32_t tag) {
        if (!gFbCapBuf || gFbCapCap < kFbCapStreamHdrBytes ||
            gFbCapUsed < kFbCapStreamHdrBytes || gFbCapUsed >= gFbCapCap) return false;
        if (!directOn || directBoot || shownSlot < 0 || shownSlot >= int(kDirectSlots)) return false;
        OSObject *surf = directSlots[shownSlot].surface;
        IOMemoryDescriptor *mem = directSlots[shownSlot].memory;
        uint32_t w = 0u, h = 0u;
        getDisplayDimensions(&w, &h);
        const uint32_t stride = shownStride ? shownStride : (w * 4u);
        if (!surf || !mem || w < 640u || h < 480u || stride < w * 4u) return false;
        const uint64_t needBytes = uint64_t(h - 1u) * stride + uint64_t(w) * 4ull;
        if (mem->getLength() < needBytes) return false;

        const uint64_t t0 = mach_absolute_time();
        bool cached = true;
        IOMemoryMap *view = mem->map(kIOMapAnywhere | kIOMapReadOnly | kIOMapCopybackCache);
        if (!view) {
            cached = false;
            view = mem->map(kIOMapAnywhere | kIOMapReadOnly | kIOMapWriteCombineCache);
        }
        if (!view) {
            cached = false;
            view = mem->map(kIOMapAnywhere | kIOMapReadOnly | kIOMapDefaultCache);
        }
        if (!view || !view->getVirtualAddress() || view->getLength() < needBytes) {
            OSSafeReleaseNULL(view);
            return false;
        }
        if (cached) {
            flush_dcache64(static_cast<addr64_t>(view->getVirtualAddress()), static_cast<unsigned>(needBytes), false);
            __asm__ volatile("dsb sy" ::: "memory");
        }
        const uint32_t fmt = native_legacy_surface_format(surf);
        const uint32_t fl = native_legacy_direct[0];
        uint64_t fnv = 0ull;
        const uint32_t written = fbcapEncodeFrame(
            reinterpret_cast<const uint8_t *>(view->getVirtualAddress()),
            w, h, stride, tag, fmt, fl, static_cast<uint32_t>(shownSlot),
            gFbCapBuf + gFbCapUsed, gFbCapCap - gFbCapUsed, &fnv);
        OSSafeReleaseNULL(view);
        if (written == 0u) {
            IOLog("[tb376fc-fbcap] WARN tag=%u buffer full (used=%u)\n", tag, gFbCapUsed);
            return false;
        }
        uint64_t ns = 0ull;
        absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
        const uint32_t us = static_cast<uint32_t>(ns / 1000ull);
        fbcapWriteLe32(gFbCapBuf + gFbCapUsed + 44u, us);
        const uint32_t idx = gFbCapFrames;
        gFbCapUsed += written;
        gFbCapFrames = idx + 1u;
        IOLog("[tb376fc-fbcap] cap #%u tag=%u slot=%d fl=%u bytes=%u us=%u\n",
              idx, tag, shownSlot, fl, written, us);
        return true;
    }
    void snapshot() {
        if(!directOn || directBoot || shownSlot<0 || !bootMapping || !shownStride)return;
        IOMemoryDescriptor *source=directSlots[shownSlot].memory;
        PE_Video video={};uint32_t width=0,height=0;getDisplayDimensions(&width,&height);
        if(!source || tb376fcNldCurrentConsole(&video) || video.v_baseAddr!=bootMapping->getPhysicalAddress() ||
           !tb376fc_dpu_scaler_validate_pe_video(&gTb376fcDpuScaler,width,height,
               static_cast<uint32_t>(video.v_width),static_cast<uint32_t>(video.v_height)) ||
           video.v_rowBytes<uint64_t(width)*4ull)return;
        uint8_t *out=reinterpret_cast<uint8_t *>(bootMapping->getVirtualAddress());
        for(uint32_t y=0;y<height && uint64_t(y+1)*video.v_rowBytes<=bootMapping->getLength();++y)
            if(source->readBytes(uint64_t(y)*shownStride,out+uint64_t(y)*video.v_rowBytes,uint64_t(width)*4)!=uint64_t(width)*4)return;
    }
    // VBlank pacing guard (curLine >= hwVtotal - 24 = 82 us,
    // strictly inside <= 100 us spin cap with IRQs enabled) + IRQ-masked atomic VIG0/VIG1/CTL_FLUSH.
    struct FlipCtx {
        NativeLegacyDisplay *self;
        bool wantScaled;
    };
    static bool flipReadCounters(void *ctx,uint32_t *outFrame,uint32_t *outLine) {
        return static_cast<FlipCtx *>(ctx)->self->readHwDpuCounters(outFrame,outLine);
    }
    static uint64_t flipNowUs(void *) {return nowUs();}
    static void flipDelayUs(void *,uint32_t us) {IODelay(us);}
    static uint32_t flipIrqMask(void *) {return static_cast<uint32_t>(ml_set_interrupts_enabled(FALSE));}
    static void flipIrqRestore(void *,uint32_t prevIrq) {(void)ml_set_interrupts_enabled(prevIrq?TRUE:FALSE);}
    static uint32_t flipReadFrame(void *ctx) {
        auto *self=static_cast<FlipCtx *>(ctx)->self;
        if(!self->mdp)return 0u;
        const uint32_t v=self->mdp[kIntf1FrameCount/4];
        __asm__ volatile("dsb ld" ::: "memory");
        return v;
    }
    static void flipWriteVig0(void *ctx,uint32_t iova,uint32_t stride) {
        auto *fc=static_cast<FlipCtx *>(ctx);
        auto *self=fc->self;
        self->mdp[(kVig[0]+0x14)/4]=iova;
        self->mdp[(kVig[0]+0x24)/4]=stride&0xffffu;
        if(gTb376fcDpuScaler.plan.enabled) {
            Tb376fcDpuScalerMmioCtx mctx={self->mdp};
            const Tb376fcDpuScalerMmioOps sops={&mctx,tb376fcDpuScalerMmioRead32,tb376fcDpuScalerMmioWrite32};
            (void)tb376fc_dpu_scaler_program_pipe(&gTb376fcDpuScaler,&sops,0u,fc->wantScaled);
        }
    }
    static void flipWriteVig1(void *ctx,uint32_t iova,uint32_t stride) {
        auto *fc=static_cast<FlipCtx *>(ctx);
        auto *self=fc->self;
        self->mdp[(kVig[1]+0x14)/4]=iova;
        self->mdp[(kVig[1]+0x24)/4]=stride&0xffffu;
        if(gTb376fcDpuScaler.plan.enabled) {
            Tb376fcDpuScalerMmioCtx mctx={self->mdp};
            const Tb376fcDpuScalerMmioOps sops={&mctx,tb376fcDpuScalerMmioRead32,tb376fcDpuScalerMmioWrite32};
            (void)tb376fc_dpu_scaler_program_pipe(&gTb376fcDpuScaler,&sops,1u,fc->wantScaled);
        }
    }
    static void flipWriteCtlFlush(void *ctx,uint32_t mask) {
        auto *fc=static_cast<FlipCtx *>(ctx);
        fc->self->mdp[kCtlFlush/4]=mask;
    }
    void flip(uint32_t iova,uint32_t stride,uint32_t *outPreFrame=nullptr,bool wantScaled=false) {
        gDirectPendingStride=stride;
        if(!mdp) {if(outPreFrame)*outPreFrame=0u;return;}
        FlipCtx fctx={this,wantScaled && gTb376fcDpuScaler.plan.enabled};
        const Tb376fcDispFlipOps ops={
            &fctx,
            flipReadCounters,
            flipNowUs,
            flipDelayUs,
            flipIrqMask,
            flipIrqRestore,
            flipReadFrame,
            flipWriteVig0,
            flipWriteVig1,
            flipWriteCtlFlush,
        };
        Tb376fcDispFlipDiag diag={};
        tb376fcDispFlipAtomicWithVblankGuard(
            &ops,iova,stride,hwVtotal,
            TB376FC_DISP_VBLANK_GUARD_LINES,
            TB376FC_DISP_VBLANK_SPIN_MAX_US,
            &diag);
        if(gTb376fcDpuScaler.plan.enabled) {
            tb376fc_dpu_scaler_commit_hw_state(&gTb376fcDpuScaler,fctx.wantScaled);
        }
        if(diag.spun)tb376fc_disp_vblank_spins=tb376fc_disp_vblank_spins+1u;
        if(diag.timedOut)tb376fc_disp_vblank_timeouts=tb376fc_disp_vblank_timeouts+1u;
        gDispLastFlipVblankSpun=diag.spun;
        gDispLastFlipExitLine=diag.exitLine;
        if(outPreFrame)*outPreFrame=diag.postSpinPreFrame;
    }
    int findExistingDirectSlot(OSObject *surface,IOMemoryDescriptor *memory) const {
        if(!surface || !memory)return -1;
        for(unsigned k=0;k<kDirectSlots;++k) {
            if(directSlots[k].surface==surface && directSlots[k].memory==memory)return int(k);
        }
        return -1;
    }
    // The slot that holds this surface, mapping it into a free one (never the one on screen or the one waiting to latch) the first time.
    int directSlot(OSObject *surface,IOMemoryDescriptor *memory) {
        ++directClock;
        int pick=-1;
        for(unsigned k=0;k<kDirectSlots;++k)if(directSlots[k].surface==surface && directSlots[k].memory==memory){directSlots[k].used=directClock;return int(k);}
        for(unsigned k=0;k<kDirectSlots;++k) {
            if(int(k)==shownSlot || int(k)==pendingSlot ||
               (scanoutShownSurf && int(k)==scanoutShownSlot) ||
               (scanoutPendingSurf && int(k)==scanoutPendingSlot) ||
               (earlyFenceActive && int(k)==earlyFenceSlot))continue;
            if(pick<0 || !directSlots[k].surface || (directSlots[pick].surface && directSlots[k].used<directSlots[pick].used))pick=int(k);
        }
        if(pick<0)return -1;
        DirectSlot &slot=directSlots[pick];
        if(slot.surface) {
            slot.memory->complete();OSSafeReleaseNULL(slot.memory);OSSafeReleaseNULL(slot.surface);
            gDispSlotPacing[pick]={};
            native_legacy_direct[6]=native_legacy_direct[6]+1;
        }
        if(memory->getLength()>8192ull*4096 || memory->prepare()!=kIOReturnSuccess){native_legacy_direct[2]=native_legacy_direct[2]+1;return -1;}
        unsigned count=0;bool ok=true;
        for(IOByteCount offset=0;offset<memory->getLength() && ok;) {
            IOByteCount length=0;
            const addr64_t pa=memory->getPhysicalSegment(offset,&length,kIOMemoryMapperNone);
            if(!pa || (pa&0xfff) || !length){ok=false;break;}
            for(IOByteCount at=0;at<length && offset+at<memory->getLength() && count<8192;at+=4096)directPages[count++]=pa+at;
            offset+=length;
        }
        const uint32_t notifyAction=tb376fcDispSelectScanoutKmdNotifyAction(
            ok,count,(count>0u)?directPages[0]:0ull,
            !tb376fc_dpu_llcc_should_downgrade_gpu_scanout(gTb376fcDpuLlccActive));
        if(notifyAction==TB376FC_DISP_SCANOUT_NOTIFY_DOWNGRADE_NC) {
            tb376fc_a825_mark_dpu_scanout_pa(directPages[0]);
        } else if(notifyAction==TB376FC_DISP_SCANOUT_NOTIFY_LLCC_NO_CACHE) {
            if(tb376fc_a825_mark_dpu_scanout_llcc_pa(directPages[0])) {
                tb376fc_disp_llcc_scanout_marks=tb376fc_disp_llcc_scanout_marks+1u;
            }
        }
        const uint32_t iova=ok?tb376fcDpuDirectMap(unsigned(pick),directPages,count):0;
        if(!iova){memory->complete();native_legacy_direct[2]=native_legacy_direct[2]+1;return -1;}
        surface->retain();memory->retain();
        slot={surface,memory,iova,directClock,directPages[0]};
        if(pick>=0 && pick<int(kDirectSlots)) {
            gDispSlotPacing[pick].firstPa=(count>0u)?directPages[0]:0ull;
            gDispSlotPacing[pick].midPa=(count>0u)?directPages[count/2u]:0ull;
            gDispSlotPacing[pick].lastPa=(count>0u)?directPages[count-1u]:0ull;
            gDispSlotPacing[pick].lastFlippedFence=0u;
            gDispSlotPacing[pick].lastFlipSeq=0u;
            gDispSlotPacing[pick].flipsSinceMap=0u;
            gDispSlotPacing[pick].hasLastFlippedFence=0u;
        }
        native_legacy_direct[1]=native_legacy_direct[1]+1;
        return pick;
    }
    bool querySurfaceOrGlobalFence(
        int slot,
        bool *outHasSurfInfo,
        NativeAdrenoSurfaceFenceInfo *outSfi,
        uint32_t *outSubmitted,
        uint32_t *outRetired,
        uint32_t detail[3]) const {
        if(outHasSurfInfo)*outHasSurfInfo=false;
        if(slot>=0 && slot<int(kDirectSlots) && &native_adreno_surface_fence!=nullptr &&
           gDispSlotPacing[slot].firstPa!=0ull && outSfi!=nullptr) {
            *outSfi={};
            if(native_adreno_surface_fence(
                   gDispSlotPacing[slot].firstPa,
                   gDispSlotPacing[slot].midPa,
                   gDispSlotPacing[slot].lastPa,
                   outSfi)) {
                if(outHasSurfInfo)*outHasSurfInfo=true;
                *outSubmitted=outSfi->global_submitted;
                *outRetired=outSfi->global_retired;
                detail[0]=outSfi->ring_done[0];
                detail[1]=outSfi->ring_done[1];
                detail[2]=outSfi->detail_state;
                return true;
            }
        }
        return queryGpuFences(outSubmitted,outRetired,detail);
    }
    bool evalEarlyFenceOnce(bool *outReady) {
        if(outReady)*outReady=false;
        uint32_t sub=0u,ret=0u,det[3]={0u,0u,4u};
        NativeAdrenoSurfaceFenceInfo sfi={};
        bool hasSurf=false;
        const int slot=earlyFenceSlot;
        const bool known=querySurfaceOrGlobalFence(slot,&hasSurf,&sfi,&sub,&ret,det);
        if(!known)return false;
        const bool wasPromoted=(gDispEarlyFenceState.promotedLateSurfaceWrite!=0u);
        bool ready=false;
        uint32_t watchTarget=earlyFenceTarget;
        const bool hasPrev=(slot>=0 && slot<int(kDirectSlots) && gDispSlotPacing[slot].hasLastFlippedFence!=0u);
        const uint32_t prevF=hasPrev?gDispSlotPacing[slot].lastFlippedFence:0u;
        tb376fcDispSwapFenceEvaluate(
            &gDispEarlyFenceState,hasSurf,&sfi,
            hasPrev,prevF,false,0u,sub,ret,&ready,&watchTarget);
        earlyFenceTarget=watchTarget;
        if(!wasPromoted && gDispEarlyFenceState.promotedLateSurfaceWrite!=0u) {
            tb376fc_disp_fence_late_surf_promotes=tb376fc_disp_fence_late_surf_promotes+1u;
        }
        if(outReady)*outReady=ready;
        return true;
    }
    // A provider's failed query is not completion. Poll without blocking the display work loop;
    // a slow GPU leaves the previous frame on screen until completion or family cancellation.
    bool traceGpuComplete=false;
    bool gpuWrote(const OriginalLegacySwapRequest *request,int existingSlot=-1) {
        traceGpuComplete=false;
        if(fenceFor!=request) {
            fenceFor=request;fenceTarget=0;fenceSince=0;fenceCaptured=false;fenceSlow=false;
            tb376fcDispSwapFenceReset(&gDispFenceState);
        }
        uint32_t submitted=0,retired=0,detail[3]={0,0,4};
        // Preserve the CPU-only backend when no GPU fence interface is linked.
        if(!&native_adreno_surface_fence && !&native_adreno_fences_detail && !&native_adreno_fences) {
            gDispLastFlipGpuWaitUs=0u;gDispLastFlipUsedSurfFence=false;gDispLastFlipCaughtLate=false;
            gpuTraceEvent(GpuTraceDisplayFence,0,traceId(request),0,0,0,0,0,0,0,4);return true;
        }
        NativeAdrenoSurfaceFenceInfo sfi={};
        bool hasSurf=false;
        const bool known=querySurfaceOrGlobalFence(existingSlot,&hasSurf,&sfi,&submitted,&retired,detail);
        bool ready=false;
        if(known) {
            const bool wasCaptured=(gDispFenceState.captured!=0u);
            const bool wasPromoted=(gDispFenceState.promotedLateSurfaceWrite!=0u);
            uint32_t valFloor=0u;
            const bool hasFloor=(!wasCaptured) && lookupValidatedFence(request,&valFloor);
            const bool hasPrev=(existingSlot>=0 && existingSlot<int(kDirectSlots) &&
                                gDispSlotPacing[existingSlot].hasLastFlippedFence!=0u);
            const uint32_t prevF=hasPrev?gDispSlotPacing[existingSlot].lastFlippedFence:0u;
            uint32_t watchTarget=0u;
            tb376fcDispSwapFenceEvaluate(
                &gDispFenceState,hasSurf,&sfi,
                hasPrev,prevF,hasFloor,valFloor,submitted,retired,&ready,&watchTarget);
            fenceTarget=watchTarget;
            fenceCaptured=(gDispFenceState.captured!=0u);
            if(!wasCaptured && fenceCaptured) {
                if(gDispFenceState.caughtLatePass!=0u)tb376fc_disp_fence_late_caught=tb376fc_disp_fence_late_caught+1u;
                if(gDispFenceState.usingSurface!=0u)tb376fc_disp_fence_surf_hits=tb376fc_disp_fence_surf_hits+1u;
                if(gDispFenceState.savedOvershoot!=0u)tb376fc_disp_fence_overshoot_saved=tb376fc_disp_fence_overshoot_saved+1u;
            }
            if(!wasPromoted && gDispFenceState.promotedLateSurfaceWrite!=0u) {
                tb376fc_disp_fence_late_surf_promotes=tb376fc_disp_fence_late_surf_promotes+1u;
            }
            const int32_t outF=int32_t(fenceTarget-retired);
            lastFenceOutstanding=(outF>0)?uint32_t(outF):0u;
        }
        if(known && ready) {
            __atomic_store_n(&gTb376fcFenceWaitArmed,0u,__ATOMIC_RELEASE);
            traceGpuComplete=true;
            gDispLastFenceDoneAbs=mach_absolute_time();
            gpuTraceEvent(GpuTraceDisplayFence,0,traceId(request),1,fenceTarget,submitted,retired,0,detail[0],detail[1],detail[2]);
            if(fenceSince)note(3,-1,request);
            uint32_t us=0u;
            if(fenceSince) {
                uint64_t ns=0;absolutetime_to_nanoseconds(mach_absolute_time()-fenceSince,&ns);
                us=uint32_t(ns/1000);
                native_legacy_direct[10]=native_legacy_direct[10]+us;
                if(us>native_legacy_direct[11])native_legacy_direct[11]=us;
                if(us>=8000)native_legacy_direct[13]=native_legacy_direct[13]+1;
            }
            gDispLastFlipGpuWaitUs=us;
            gDispLastFlipUsedSurfFence=(gDispFenceState.usingSurface!=0u);
            gDispLastFlipCaughtLate=(gDispFenceState.caughtLatePass!=0u);
            recordFrameGpuWaitUs(us);
            lastThrottledReq=nullptr;
            fenceFor=nullptr;return true;
        }
        if(!fenceSince) {fenceSince=mach_absolute_time();native_legacy_direct[9]=native_legacy_direct[9]+1;stat(6);note(2,-1,request);}
        uint64_t ns=0;absolutetime_to_nanoseconds(mach_absolute_time()-fenceSince,&ns);
        if(ns>=250000000ull && !fenceSlow) {
            gpuTraceEvent(GpuTraceDisplayFence,0,traceId(request),2,fenceTarget,submitted,retired,ns,detail[0],detail[1],detail[2]);
            native_legacy_direct[12]=native_legacy_direct[12]+1;
            fenceSlow=true;
        }
        gpuTraceEvent(GpuTraceDisplayFence,0,traceId(request),known?3:4,fenceTarget,submitted,retired,ns,detail[0],detail[1],detail[2]);
        if(fenceCaptured) {
            __atomic_store_n(&gTb376fcFenceWaitTarget,fenceTarget,__ATOMIC_RELAXED);
            __atomic_store_n(&gTb376fcFenceWaitArmed,1u,__ATOMIC_SEQ_CST);
            // Re-check once after Dekker seq_cst arm to eliminate missed-wake race between KMD fence retire and arm.
            uint32_t sub2=0,ret2=0,det2[3]={0,0,4};
            NativeAdrenoSurfaceFenceInfo sfi2={};
            bool hasSurf2=false;
            const bool k2=querySurfaceOrGlobalFence(existingSlot,&hasSurf2,&sfi2,&sub2,&ret2,det2);
            bool ready2=false;
            if(k2) {
                uint32_t watch2=fenceTarget;
                const bool hasPrev2=(existingSlot>=0 && existingSlot<int(kDirectSlots) &&
                                     gDispSlotPacing[existingSlot].hasLastFlippedFence!=0u);
                const uint32_t prevF2=hasPrev2?gDispSlotPacing[existingSlot].lastFlippedFence:0u;
                tb376fcDispSwapFenceEvaluate(
                    &gDispFenceState,hasSurf2,&sfi2,
                    hasPrev2,prevF2,false,0u,sub2,ret2,&ready2,&watch2);
                fenceTarget=watch2;
                __atomic_store_n(&gTb376fcFenceWaitTarget,fenceTarget,__ATOMIC_RELAXED);
            }
            if(k2 && ready2) {
                __atomic_store_n(&gTb376fcFenceWaitArmed,0u,__ATOMIC_RELEASE);
                traceGpuComplete=true;
                gDispLastFenceDoneAbs=mach_absolute_time();
                uint32_t us2=0u;
                if(fenceSince) {
                    uint64_t ns2=0;absolutetime_to_nanoseconds(mach_absolute_time()-fenceSince,&ns2);
                    us2=uint32_t(ns2/1000);
                    native_legacy_direct[10]=native_legacy_direct[10]+us2;
                    if(us2>native_legacy_direct[11])native_legacy_direct[11]=us2;
                    if(us2>=8000)native_legacy_direct[13]=native_legacy_direct[13]+1;
                }
                gDispLastFlipGpuWaitUs=us2;
                gDispLastFlipUsedSurfFence=(gDispFenceState.usingSurface!=0u);
                gDispLastFlipCaughtLate=(gDispFenceState.caughtLatePass!=0u);
                recordFrameGpuWaitUs(us2);
                lastThrottledReq=nullptr;
                fenceFor=nullptr;return true;
            }
        }
        if(fenceTimer)fenceTimer->setTimeoutUS(fencePollUs());
        return false;
    }
    bool isPanelHardwareAwake() const {
        return !vsyncPausedByPower &&
               (__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0u) &&
               (__atomic_load_n(&tb376fc_display_dcs_asleep, __ATOMIC_ACQUIRE) == 0u) &&
               (__atomic_load_n(&tb376fc_display_dsi_ulps, __ATOMIC_ACQUIRE) == 0u);
    }
    static void fenceWakeFired(OSObject *owner,IOInterruptEventSource *,int) {
        static_cast<NativeLegacyDisplay *>(owner)->fenceWakeTick();
    }
    void fenceWakeTick() {
        if(fenceTimer)fenceTimer->cancelTimeout();
        if(!isPanelHardwareAwake())return;
        if(earlyFenceActive || fenceFor!=nullptr)fenceTick();
    }
    static void fenceFired(OSObject *owner,IOTimerEventSource *) {static_cast<NativeLegacyDisplay *>(owner)->fenceTick();}
    void fenceTick() {
        if(!isPanelHardwareAwake())return;
        if(earlyFenceActive) {
            bool ready=false;
            const bool known=evalEarlyFenceOnce(&ready);
            if(!known || !ready) {
                if(fenceTimer) {
                    __atomic_store_n(&gTb376fcFenceWaitTarget,earlyFenceTarget,__ATOMIC_RELAXED);
                    __atomic_store_n(&gTb376fcFenceWaitArmed,1u,__ATOMIC_SEQ_CST);
                    // Re-check once after Dekker seq_cst arm so a concurrent GPU IRQ never slips into a backup sleep.
                    bool ready2=false;
                    if(!evalEarlyFenceOnce(&ready2) || !ready2) {
                        fenceTimer->setTimeoutUS(fencePollUs());
                        return;
                    }
                    ready=true;
                } else {
                    const uint32_t abortedIomfbId=gDispEarlyIomfbSwapId;
                    gDispEarlyIomfbSwapId=0u;
                    dropAwaitingSwapInfoLocked(abortedIomfbId);
                    earlyFenceActive=false;earlyFenceSlot=-1;earlyFenceSince=0;
                    tb376fc_a825_set_dpu_latch_pending(false,0ull);
                    tb376fcDispSwapFenceReset(&gDispEarlyFenceState);
                    releasePendingScanoutSurface();
                    transferred=false;kickSwapQueue();
                    return;
                }
            }
            if(ready) {
                __atomic_store_n(&gTb376fcFenceWaitArmed,0u,__ATOMIC_RELEASE);
                const uint64_t fenceDoneAbs=mach_absolute_time();
                gDispLastFenceDoneAbs=fenceDoneAbs;
                noteSwapInfoFenceDoneLocked(gDispEarlyIomfbSwapId,fenceDoneAbs);
                uint32_t us=0u;
                if(earlyFenceSince) {
                    uint64_t ns=0;absolutetime_to_nanoseconds(fenceDoneAbs-earlyFenceSince,&ns);
                    us=uint32_t(ns/1000);
                    native_legacy_direct[10]=native_legacy_direct[10]+us;
                    if(us>native_legacy_direct[11])native_legacy_direct[11]=us;
                    if(us>=8000)native_legacy_direct[13]=native_legacy_direct[13]+1;
                }
                recordFrameGpuWaitUs(us);
                const int slot=earlyFenceSlot;
                const uint32_t stride=earlyFenceStride;
                const uint32_t doneFence=earlyFenceTarget;
                const bool usedSurf=(gDispEarlyFenceState.usingSurface!=0u);
                const bool caughtLate=(gDispEarlyFenceState.caughtLatePass!=0u);
                earlyFenceActive=false;earlyFenceSlot=-1;earlyFenceSince=0;
                tb376fcDispSwapFenceReset(&gDispEarlyFenceState);
                if(directOn && slot>=0 && slot<int(kDirectSlots) && directSlots[slot].surface) {
                    if(!bootLogoDone){uint32_t w=0,h=0;getDisplayDimensions(&w,&h);maybeUnsquashBootLogoSurface(directSlots[slot].surface,directSlots[slot].memory,stride,w,h);}
                    native_legacy_swap_stage(1);
                    flip(directSlots[slot].iova,stride,&latchPreFrame,gTb376fcDpuScaler.plan.enabled);directBoot=false;
                    native_legacy_direct[0]=native_legacy_direct[0]+1;countFormat(5);stat(9);
                    gDispSlotPacing[slot].lastFlippedFence=doneFence;
                    gDispSlotPacing[slot].lastFlipSeq=static_cast<uint32_t>(native_legacy_direct[0]);
                    gDispSlotPacing[slot].flipsSinceMap=gDispSlotPacing[slot].flipsSinceMap+1u;
                    gDispSlotPacing[slot].hasLastFlippedFence=1u;
                    if(native_legacy_direct[0]==1u)tb376fcLogPrecleanFb(true);
                    if(gDispEarlyFenceW>0u && gDispEarlyFenceH>0u) {
                        recordDisp0SurfaceMeta(directSlots[slot].surface,gDispEarlyFenceW,gDispEarlyFenceH,stride,gDispEarlyFenceFmt);
                    }
                    gDispPendingFlipSwapId=gDispEarlyFenceSwapId;
                    gDispPendingIomfbSwapId=gDispEarlyIomfbSwapId;
                    gDispEarlyIomfbSwapId=0u;
                    gDispPendingFlipSurfId=gDispEarlyFenceSurfId;
                    gDispPendingFlipFence=doneFence;
                    if(tb376fcDispPerfTraceOn()) {
                        tb376fcPerfTraceRecord(
                            TB376FC_DISP_PERF_EVT_FLIP_SUBMIT,0u,
                            tb376fcDispPackFlipFlags(tb376fcDispCurCpuId(),slot,dpuEarlyMode,usedSurf,caughtLate,gDispLastFlipVblankSpun),
                            gDispPendingFlipSwapId,doneFence,
                            tb376fcDispPackFlipAux(latchPreFrame,gDispLastFlipExitLine,us));
                    }
                    shadowValid=false;pendingSlot=slot;latchPending=true;latchRetired=true;latchRequest=nullptr;
                    latchStart=mach_absolute_time();armLatchTimer(true);
                } else {
                    const uint32_t abortedIomfbId=gDispEarlyIomfbSwapId;
                    gDispEarlyIomfbSwapId=0u;
                    dropAwaitingSwapInfoLocked(abortedIomfbId);
                    tb376fc_a825_set_dpu_latch_pending(false,0ull);
                    releasePendingScanoutSurface();transferred=false;kickSwapQueue();
                }
                return;
            }
        }
        if(latchPending || latchRequest || earlyFenceActive)return;
        transferred=false;kickSwapQueue();
    }
    void armLatchTimer(bool initial) {
        if(!latchTimer)return;
        if(initial){gTb376fcLatchCoarseUsed=false;gDispLatchCoarseWasUsed=false;}
        uint32_t delayUs=kLatchPollUs;
        if(!gTb376fcLatchCoarseUsed && hwLatchCalibrated && vsyncLockOn && hwVtotal>0u) {
            uint32_t f=0u,ln=0u;
            if(readHwDpuCounters(&f,&ln)) {
                const uint64_t period=hwPeriodTicks?hwPeriodTicks:vsyncInterval;
                const uint64_t tps=vsyncTicksPerSec?vsyncTicksPerSec:19200000ull;
                const uint32_t periodUs=(tps>0ull)?static_cast<uint32_t>((period*1000000ull)/tps):0u;
                delayUs=tb376fcDispComputeSlopSafeLatchDelayForFrameUs(f,latchPreFrame,ln,hwLatchLine,hwVtotal,periodUs,true);
                if(delayUs>kLatchPollUs) {
                    gTb376fcLatchCoarseUsed=true;
                    gDispLatchCoarseWasUsed=true;
                    gTb376fcLatchCoarseCount=gTb376fcLatchCoarseCount+1u;
                }
            }
        }
        if(delayUs<=kLatchPollUs) {
            gTb376fcLatchFineCount=gTb376fcLatchFineCount+1u;
        }
        gDispLastLatchPollUs=delayUs;
        latchTimer->setTimeoutUS(delayUs);
    }
    static void latchFired(OSObject *owner,IOTimerEventSource *) {static_cast<NativeLegacyDisplay *>(owner)->latchTick();}
    void latchTick() {
        if(!latchPending && !latchRequest)return;
        if(!isPanelHardwareAwake())return;
        uint64_t ns=0;absolutetime_to_nanoseconds(mach_absolute_time()-latchStart,&ns);
        if(latchRequest)gpuTraceEvent(GpuTraceDisplayLatch,0,traceId(latchRequest),mdp[kCtlFlush/4],ns,shownSlot,pendingSlot);
        const bool flushBusy=((mdp[kCtlFlush/4]&0x3u)!=0u);
        const uint64_t maxWaitFrameNs=(vsyncHz<=35u && vsyncHz>0u)?40000000ull:((vsyncHz<=70u && vsyncHz>0u)?22000000ull:12000000ull);
        const bool waitFrame=(!flushBusy && hwVtotal>0u && mdp[kIntf1FrameCount/4]==latchPreFrame && ns<maxWaitFrameNs);
        if((flushBusy && ns<50000000ull) || waitFrame){
            if(ns>=1000000ull)gTb376fcLatchCoarseUsed=true;
            armLatchTimer(false);
            return;
        }
        gTb376fcLatchCoarseUsed=false;
        const bool coarseWasUsed=gDispLatchCoarseWasUsed;
        gDispLatchCoarseWasUsed=false;
        const bool timedOut=(ns>=50000000ull);
        uint32_t latchedFrame=0u,latchedLine=0u;
        bool haveLatchHw=false;
        if(timedOut)native_legacy_direct[3]=native_legacy_direct[3]+1;
        else if(vsyncLockOn && hwVtotal){calibrateHwLatch(&latchedFrame,&latchedLine);haveLatchHw=true;}
        const uint32_t us=uint32_t(ns/1000);
        if(us>native_legacy_direct[4])native_legacy_direct[4]=us;
        native_legacy_direct[5]=native_legacy_direct[5]+us;
        shownSlot=pendingSlot;pendingSlot=-1;
        shownStride=gDirectPendingStride;
        promotePendingToShownScanout();
        tb376fc_a825_set_dpu_latch_pending(false,0ull);
        const uint64_t latchAbs=computeAnchoredLatchAbs(haveLatchHw,latchedLine);
        const uint32_t latchedIomfbSwapId=gDispPendingIomfbSwapId;
        gDispLastLatchedIomfbSwapId=latchedIomfbSwapId;
        gDispLastLatchAbs=latchAbs;
        gDispShownIomfbSwapId=latchedIomfbSwapId;
        flushSwapInfoAtLatchLocked(latchedIomfbSwapId,latchAbs);
        if(tb376fcDispPerfTraceOn()) {
            if(!haveLatchHw)haveLatchHw=readHwDpuCounters(&latchedFrame,&latchedLine);
            const int32_t phaseErr=(haveLatchHw && hwLatchCalibrated && hwVtotal>0u)
                ? static_cast<int32_t>(tb376fcDispSignedCircularDelta(latchedLine,hwLatchLine,hwVtotal))
                : 0;
            tb376fcPerfTraceRecord(
                TB376FC_DISP_PERF_EVT_LATCH,0u,
                tb376fcDispPackLatchFlags(tb376fcDispCurCpuId(),shownSlot,latchRetired,timedOut,coarseWasUsed),
                gDispPendingFlipSwapId,latchedFrame,
                tb376fcDispPackLatchAux(latchedLine,phaseErr,us));
        }
        const uint32_t totFlips=native_legacy_direct[0];
        if (gFbCapArmFlip1 != 0u && static_cast<int32_t>(totFlips - gFbCapArmFlip1) >= 0) {
            const uint32_t t1 = gFbCapArmTag1;
            gFbCapArmFlip1 = 0u;
            (void)captureShownSurfaceLocked(t1);
        }
        if (gFbCapArmFlip2 != 0u && static_cast<int32_t>(totFlips - gFbCapArmFlip2) >= 0) {
            const uint32_t t2 = gFbCapArmTag2;
            gFbCapArmFlip2 = 0u;
            (void)captureShownSurfaceLocked(t2);
        }
        if((gTb376fcDfpsBootHz==120u || tb376fc_dfps_active_hz==120u) && (totFlips==1u || totFlips==256u)) {
            // Re-assert Display Active-Only RPMh floor AFTER Wi-Fi / Audio early-boot init
            // so their small SH0/MC0 votes on apps_rsc-drv-2 NEVER downgrade Display!
            if(tb376fcDispVoteRpmhFloorOnce(totFlips==1u?"flip1":"flip256",nullptr)) {
                tb376fc_dfps_rpmh_reasserts=tb376fc_dfps_rpmh_reasserts+1u;
            }
        }
        if((totFlips&0xfu)==0u && totFlips>0u) {
            tb376fcDispPollLiveUnderrunsFromMdp(mdp);
        }
        if((totFlips&0xffu)==0u && totFlips>0u) {
            uint32_t liveSkew=0u,liveCfg=0u;
            if(mdp) {
                const boolean_t prevIrq=ml_set_interrupts_enabled(FALSE);
                const uint32_t l1=mdp[kIntf1LineCount/4]&0xffffu;
                const uint32_t l2=mdp[kIntf2LineCount/4]&0xffffu;
                __asm__ volatile("dsb ld" ::: "memory");
                ml_set_interrupts_enabled(prevIrq);
                liveSkew=(l1>=l2)?(l1-l2):(l2-l1);
                if(hwVtotal>0u && liveSkew>(hwVtotal>>1))liveSkew=hwVtotal-liveSkew;
                liveCfg=mdp[(kIntf1Base+0x004u)/4];
            }
            uint32_t notifyMask=0u;
            const unsigned char *selfBytes=reinterpret_cast<const unsigned char *>(this);
            for(unsigned nt=0u;nt<12u;++nt) {
                const void *nh=nullptr;
                memcpy(&nh,selfBytes+0x1a68u+nt*0x10u,sizeof(nh));
                if(nh)notifyMask|=(1u<<nt);
            }
            const void *finfoTail=nullptr;
            memcpy(&finfoTail,selfBytes+0x1aa0u,sizeof(finfoTail));
            IOLog("[tb376fc-dpu-early] #%u fl=%u m2=%u m1=%u thr=%u late=%u vb=%u/%u ema=%u ufln_post=(0x%x,0x%x) uf_cnt=(%u,%u) skew=%u lt=(%u/%u) nmask=0x%x ft=%u fi=(%u,%u,0x%x,%u,%u) sync=%u\n",
                  totFlips>>8,totFlips,earlyM2Count,earlyM1Count,
                  tb376fc_disp_early_throttled,tb376fc_disp_fence_late_caught,
                  tb376fc_disp_vblank_spins,tb376fc_disp_vblank_timeouts,emaGpuWaitUs,
                  tb376fc_dfps_ufln_post0,tb376fc_dfps_ufln_post1,
                  tb376fc_dfps_uf_cnt0,tb376fc_dfps_uf_cnt1,liveSkew,
                  gTb376fcLatchCoarseCount,gTb376fcLatchFineCount,
                  notifyMask,finfoTail!=nullptr?1u:0u,
                  gDispFinfoSupportedCalls,gDispSetTagMaskCalls,gDispLastTagMask,
                  gDispSwapInfoSent,gDispRelbufSent,
                  tb376fcDispSyncMode());
            (void)liveCfg;
        }
        stat(10);
        if(latchRequest)note(5,shownSlot,latchRequest);
        const OriginalLegacySwapRequest *request=latchRequest;
        const bool wasEarly=latchRetired;
        latchPending=false;latchRetired=false;latchRequest=nullptr;
        const uint8_t extAct=(tb376fc_dp_ext_is_active()!=0u)?1u:0u;
        if((extAct!=0u && gDispPromo.currentHz!=60u) ||
           (extAct==0u && gDispPromo.currentHz!=120u &&
            gDispPromo.mode!=TB376FC_PROMO_MODE_OFF &&
            gDispPromo.hwReady!=0u && gDispPromo.faultLatched==0u)) {
            uint32_t tSeq=0u;
            const uint32_t tCnt=(extAct==0u)?tb376fcDispReadActiveFingers(&tSeq):0u;
            const uint32_t sty=(extAct==0u)?tb376fc_touch_stylus_active():0u;
            const uint32_t bSeq=__atomic_load_n(&gDispPromoBoostSeq,__ATOMIC_ACQUIRE);
            if(tb376fc_promo_should_step_post_latch(
                   &gDispPromo,extAct,tCnt,tSeq,sty,bSeq,native_legacy_swapstat[0])) {
                uint32_t pf=0u,pln=0u;
                (void)readHwDpuCounters(&pf,&pln);
                const uint32_t prevHz=gDispPromo.currentHz;
                const bool deferredWin=stepProMotionLocked(mach_absolute_time(),pln,true);
                if(deferredWin || gDispPromo.currentHz!=prevHz) {
                    rearmProMotionTimerLocked(deferredWin);
                }
            }
        }
        if(wasEarly || !request){transferred=false;kickSwapQueue();return;}
        finishTransfer(request,true);
    }
    // Back to the boot loader's memory synchronously (used only during stop / timeout teardown).
    void directToBoot() {
        gDirectDeferredBootFlip=false;
        const bool needRestoreNative=tb376fc_dpu_scaler_needs_program(&gTb376fcDpuScaler,false);
        if(!directOn || (directBoot && !needRestoreNative))return;
        flip(kBootIova,kBootStride,nullptr,false);directBoot=true;shownSlot=-1;
        native_legacy_direct[8]=native_legacy_direct[8]+1;
        for(unsigned i=0u;i<150u && mdp && (mdp[kCtlFlush/4]&0x3u)!=0u;++i)IODelay(100);
        shownStride=kBootStride;
    }
    // Tear-free transition to off-screen kBootIova AFTER bootMapping pixels have finished rendering:
    // keeps scanoutShownSurf pinned until latchTick() confirms VSYNC latch.
    void scheduleBootLatch(const OriginalLegacySwapRequest *request,bool wantScaled=false) {
        if(!directOn || !latchTimer || !isPanelHardwareAwake()) {
            finishTransfer(request,true);
            return;
        }
        const bool effScaled=wantScaled && gTb376fcDpuScaler.plan.enabled;
        const bool needModeFlip=tb376fc_dpu_scaler_needs_program(&gTb376fcDpuScaler,effScaled);
        if(!directBoot || needModeFlip) {
            flip(kBootIova,kBootStride,&latchPreFrame,effScaled);directBoot=true;
            native_legacy_direct[8]=native_legacy_direct[8]+1;
        } else {
            finishTransfer(request,true);
            return;
        }
        releasePendingScanoutSurface();
        if(request) {
            memcpy(&gDispPendingIomfbSwapId,reinterpret_cast<const unsigned char *>(request)+kReqSwapId24A446,4u);
        }
        pendingSlot=-1;latchPending=true;latchRetired=false;latchRequest=request;
        latchStart=mach_absolute_time();armLatchTimer(true);
    }
    bool vsyncWanted() const {
        const void *head=nullptr;memcpy(&head,reinterpret_cast<const unsigned char *>(this)+kLegacyVsyncClients,sizeof(head));return head;
    }
    // Selector 72's registration of a vsync client ends in kickSwapQueue (slot 290), which arms the tick; the tick stops by itself once
    // the last client is removed.
    void armVsync() {
        if(!vsyncTimer || vsyncArmed || vsyncPausedByPower ||
           __atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE)==0u ||
           !vsyncWanted())return;
        const uint64_t now=mach_absolute_time();
        const uint64_t period=(vsyncLockOn && hwPeriodTicks)?hwPeriodTicks:vsyncInterval;
        uint32_t curFrame=0u,curLine=0u;
        const bool haveHw=(vsyncLockOn && hwVtotal>0u && readHwDpuCounters(&curFrame,&curLine));
        const uint64_t tps=vsyncTicksPerSec?vsyncTicksPerSec:19200000ull;
        const uint32_t periodUs=(tps>0ull)?static_cast<uint32_t>((period*1000000ull)/tps):0u;
        const uint32_t baseLine=hwLatchCalibrated?hwLatchLine:0u;
        const uint32_t targetLine=tb376fcDispComputeTargetVsyncLine(baseLine,vsyncPhaseUs,hwVtotal,periodUs);
        vsyncArmed=true;
        vsyncNext=tb376fcDispComputeInitialVsyncDeadline(now,curLine,targetLine,hwVtotal,period,haveHw);
        vsyncTimer->wakeAtTime(vsyncNext);native_legacy_vsync_observed(0,vsyncHz);
    }
    static void vsyncFired(OSObject *owner,IOTimerEventSource *) {static_cast<NativeLegacyDisplay *>(owner)->vsyncTick();}
    void vsyncTick() {
        vsyncArmed=false;
        if(!vsyncTimer || vsyncPausedByPower ||
           __atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE)==0u)return;
        if(!vsyncWanted()){native_legacy_vsync_observed(2,vsyncHz);return;}
        const uint64_t now=mach_absolute_time();
        const uint64_t contNow=mach_continuous_time();
        uint32_t curFrame=0u,curLine=0u;
        const bool haveHw=(vsyncLockOn && hwVtotal>0u && readHwDpuCounters(&curFrame,&curLine));
        if(haveHw) {
            if(hwHaveLastSample && vsyncInterval>0ull) {
                const uint64_t nextPer=tb376fcDispEstimatePeriodTicks(
                    hwLastFrame,hwLastLine,hwLastSampleTime,curFrame,curLine,now,
                    hwVtotal,vsyncInterval,hwPeriodTicks);
                if(nextPer!=hwPeriodTicks) {
                    hwPeriodTicks=nextPer;
                    tb376fc_vsync_pll_period_ticks=hwPeriodTicks;
                }
            }
            hwHaveLastSample=true;hwLastFrame=curFrame;hwLastLine=curLine;hwLastSampleTime=now;
        }
        const uint64_t effInterval=(vsyncLockOn && hwPeriodTicks)?hwPeriodTicks:vsyncInterval;
        const uint64_t tps=vsyncTicksPerSec?vsyncTicksPerSec:19200000ull;
        const uint32_t periodUs=(tps>0ull)?static_cast<uint32_t>((effInterval*1000000ull)/tps):0u;
        const uint32_t targetLine=(haveHw && hwLatchCalibrated)
            ? tb376fcDispComputeTargetVsyncLine(hwLatchLine,vsyncPhaseUs,hwVtotal,periodUs)
            : 0u;
        uint64_t repMono=now,repCont=contNow;
        int32_t lineErr=0;
        if(haveHw && hwLatchCalibrated) {
            tb376fcDispComputeAnchoredVblankTimestamps(
                now,contNow,curLine,targetLine,hwVtotal,effInterval,
                true,gDispLastVsyncReportedTs,&repMono,&repCont,&lineErr);
            tb376fc_vsync_pll_err_lines=lineErr;
        }
        const uint64_t prevVsyncTs=gDispLastVsyncReportedTs;
        gDispLastVsyncReportedTs=repMono;
        const uint64_t vsyncSeq=++gDispVsyncFrameCount;
        {
            unsigned char *selfBytes=reinterpret_cast<unsigned char *>(this);
            uint32_t cnt32=0u;
            memcpy(&cnt32,selfBytes+0xf8u,sizeof(cnt32));
            cnt32+=1u;
            memcpy(selfBytes+0xf8u,&cnt32,sizeof(cnt32));
            memcpy(selfBytes+0x100u,&vsyncSeq,sizeof(vsyncSeq));
            memcpy(selfBytes+0x108u,&repMono,sizeof(repMono));
            memcpy(selfBytes+0x110u,&effInterval,sizeof(effInterval));
            uint64_t prev128=0ull;
            memcpy(&prev128,selfBytes+0x128u,sizeof(prev128));
            const uint64_t delta120=(prev128!=0ull && repMono>prev128)?(repMono-prev128):effInterval;
            __atomic_store_n(reinterpret_cast<uint64_t *>(selfBytes+0x120u),delta120,__ATOMIC_RELEASE);
            memcpy(selfBytes+0x128u,&repMono,sizeof(repMono));
            const uint64_t uncalFlag=(prevVsyncTs==0ull)?1ull:0ull;
            __atomic_store_n(reinterpret_cast<uint64_t *>(selfBytes+0x1ce8u),uncalFlag,__ATOMIC_RELEASE);
        }
        native_legacy_vsync_notify(this,vsyncSeq,repMono,effInterval);
        tb376fc_nld_vsync_ticks=tb376fc_nld_vsync_ticks+1u;
        native_legacy_vsync_observed(1,vsyncHz);
        if(haveHw) {
            const uint64_t period=effInterval;
            uint64_t nextBase=vsyncNext+period;
            if(nextBase<=now){nextBase=now+period;native_legacy_vsync_observed(3,vsyncHz);}
            int64_t corr=0;
            if(hwLatchCalibrated) {
                const int64_t errTicks=(static_cast<int64_t>(lineErr)*static_cast<int64_t>(period))/static_cast<int64_t>(hwVtotal);
                corr=-(errTicks/2);
                const int64_t maxCorr=static_cast<int64_t>(period/8ull);
                if(corr>maxCorr)corr=maxCorr;
                if(corr<-maxCorr)corr=-maxCorr;
            }
            uint64_t candidate=static_cast<uint64_t>(static_cast<int64_t>(nextBase)+corr);
            if(candidate<now+period/2ull)candidate=now+period/2ull;
            vsyncNext=candidate;
            tb376fc_vsync_pll_steps=tb376fc_vsync_pll_steps+1u;
        } else {
            vsyncNext+=vsyncInterval;
            if(vsyncNext<=now){vsyncNext=now+vsyncInterval;native_legacy_vsync_observed(3,vsyncHz);}
        }
        (void)stepProMotionLocked(now,curLine);
        vsyncArmed=true;vsyncTimer->wakeAtTime(vsyncNext);
    }
    static void promoTimerFired(OSObject *owner,IOTimerEventSource *) {
        static_cast<NativeLegacyDisplay *>(owner)->promoTick();
    }
    static void promoWakeFired(OSObject *owner,IOInterruptEventSource *,int) {
        static_cast<NativeLegacyDisplay *>(owner)->promoTick();
    }
    void rearmProMotionTimerLocked(bool commitDeferredWindow) {
        if(!gDispPromoTimer || vsyncPausedByPower ||
           __atomic_load_n(&tb376fc_display_panel_powered,__ATOMIC_ACQUIRE)==0u) {
            __atomic_store_n(&gDispPromoWakeArmed,0u,__ATOMIC_RELEASE);
            return;
        }
        const uint8_t extAct=(tb376fc_dp_ext_is_active()!=0u)?1u:0u;
        const bool armWake=tb376fc_promo_should_arm_boost_wake(&gDispPromo,extAct);
        __atomic_store_n(&gDispPromoWakeArmed,armWake?1u:0u,__ATOMIC_SEQ_CST);
        const uint32_t delayMs=tb376fc_promo_next_poll_ms(&gDispPromo,commitDeferredWindow);
        if(armWake && __atomic_load_n(&gDispPromoBoostSeq,__ATOMIC_SEQ_CST)!=gDispPromo.lastExtBoostSeq) {
            // Re-check after Dekker seq_cst arm so a concurrent finger-down never sleeps 16 ms.
            gDispPromoTimer->setTimeoutUS(100u);
            return;
        }
        if(delayMs>0u) {
            gDispPromoTimer->setTimeoutUS(delayMs*1000u);
        }
    }
    void promoTick() {
        if(!gDispPromoTimer || vsyncPausedByPower ||
           __atomic_load_n(&tb376fc_display_panel_powered,__ATOMIC_ACQUIRE)==0u)return;
        uint32_t curFrame=0u,curLine=0u;
        if(!readHwDpuCounters(&curFrame,&curLine) && gDispPromoMmio.mapped!=0u && gDispPromoMmio.intf1) {
            curLine=gDispPromoMmio.intf1[TB376FC_PROMO_INTF_REG_LCNT>>2]&0xffffu;
            __asm__ volatile("dsb ld" ::: "memory");
        }
        const bool deferredWin=stepProMotionLocked(mach_absolute_time(),curLine);
        rearmProMotionTimerLocked(deferredWin);
    }
    void startProMotionTimer() {
        if(gDispPromoTimer || !primary || !bootMapping)return;
        if(gDispPromo.mode==TB376FC_PROMO_MODE_OFF || gDispPromo.hwReady==0u || gDispPromoMmio.mapped==0u)return;
        IOWorkLoop *loop=getWorkLoop();
        if(!loop)return;
        IOTimerEventSource *timer=IOTimerEventSource::timerEventSource(this,&NativeLegacyDisplay::promoTimerFired);
        if(!timer)return;
        if(loop->addEventSource(timer)!=kIOReturnSuccess){timer->release();return;}
        gDispPromoTimer=timer;
        IOInterruptEventSource *wakeSrc=IOInterruptEventSource::interruptEventSource(this,&NativeLegacyDisplay::promoWakeFired);
        if(wakeSrc) {
            if(loop->addEventSource(wakeSrc)==kIOReturnSuccess) {
                wakeSrc->enable();
                __atomic_store_n(&gDispPromoWakeSource,wakeSrc,__ATOMIC_RELEASE);
            } else {
                wakeSrc->release();
            }
        }
        gDispPromoLastHbMs=tb376fcNldNowNs()/1000000ull;
        loop->runAction([](OSObject *owner,void *,void *,void *,void *)->IOReturn {
            static_cast<NativeLegacyDisplay *>(owner)->rearmProMotionTimerLocked(false);
            return kIOReturnSuccess;
        },this);
    }
    void stopProMotionTimer() {
        __atomic_store_n(&gDispPromoWakeArmed,0u,__ATOMIC_RELEASE);
        IOInterruptEventSource *wakeSrc=__atomic_exchange_n(
            &gDispPromoWakeSource,static_cast<IOInterruptEventSource *>(nullptr),__ATOMIC_ACQ_REL);
        if(wakeSrc) {
            wakeSrc->disable();
            if(IOWorkLoop *loop=getWorkLoop())loop->removeEventSource(wakeSrc);
            wakeSrc->release();
        }
        if(!gDispPromoTimer)return;
        gDispPromoTimer->cancelTimeout();
        if(IOWorkLoop *loop=getWorkLoop())loop->removeEventSource(gDispPromoTimer);
        OSSafeReleaseNULL(gDispPromoTimer);
    }
    void applyProMotionPllReanchor(uint32_t newHz,uint64_t nowTicks,uint32_t curLine) {
        Tb376fcPromoPllAnchor anc={};
        const uint64_t tps=vsyncTicksPerSec?vsyncTicksPerSec:19200000ull;
        const uint64_t oldPer=hwPeriodTicks?hwPeriodTicks:vsyncInterval;
        if(!tb376fc_promo_reanchor_pll(hwVtotal,oldPer,hwLatchLine,newHz,tps,nowTicks,curLine,&anc))return;
        hwVtotal=anc.hwVtotal;
        vsyncHz=anc.vsyncHz;
        hwLatchLine=anc.hwLatchLine;
        hwHaveLastSample=false;
        vsyncInterval=anc.vsyncInterval;
        hwPeriodTicks=anc.hwPeriodTicks;
        vsyncNext=anc.vsyncNext;
        tb376fc_vsync_pll_period_ticks=anc.hwPeriodTicks;
        tb376fc_vsync_pll_latch_line=anc.hwLatchLine;
        /* DISP-PACING-04: If ProMotion boosted 60/30->120 Hz from promoTick() while vsyncTimer
         * was already armed for the longer 16.67/33.33 ms deadline, reschedule immediately! */
        if(vsyncTimer && vsyncArmed && !vsyncPausedByPower) {
            vsyncTimer->wakeAtTime(vsyncNext);
        }
        if(latchTimer && (latchPending || latchRequest!=nullptr)) {
            gTb376fcLatchCoarseUsed=true;
            latchTimer->setTimeoutUS(kLatchPollUs);
        }
    }
    bool stepProMotionLocked(uint64_t nowTicks,uint32_t curLine,bool postLatchIdle=false) {
        if(gDispPromoMmio.mapped==0u || gDispPromo.hwReady==0u || gDispPromo.mode==TB376FC_PROMO_MODE_OFF)return false;
        const Tb376fcPromoHwOps hwOps=tb376fcDispPromoMakeHwOps();
        const uint32_t curVt=hwVtotal?hwVtotal:((gDispPromo.currentHz==60u)?4880u:((gDispPromo.currentHz==30u)?9760u:2440u));
        // Phase B: finish post-switch DSI_TIMING_DB_MODE=0 clear (>=3 frames) + run underrun/skew watchdog.
        if(gDispPromo.dbClearPending!=0u) {
            uint32_t skew=0u;
            if(tb376fc_promo_hw_try_finish_db_clear(&hwOps,&gDispPromo,curVt,&skew)) {
                tb376fc_promo_last_skew=skew;
                if(gDispPromo.faultLatched==0u) {
                    tb376fcDispPollLiveUnderrunsFromMdp(mdp);
                    if(tb376fc_promo_watchdog_check(&gDispPromo,tb376fc_dfps_uf_cnt0,tb376fc_dfps_uf_cnt1,skew)) {
                        if(gDispPromo.currentHz!=120u) {
                            uint32_t revAnchor=0u;
                            if(tb376fc_promo_hw_commit_vfp(&hwOps,curVt,120u,gTb376fcDpuDfps.cfg120,60u,&revAnchor)) {
                                gDispPromo.dbClearPending=1u;
                                gDispPromo.switchFrameAnchor=revAnchor;
                                gDispPromo.currentHz=120u;
                                gTb376fcDpuDfps.curHz=120u;
                                tb376fc_dfps_active_hz=120u;
                                applyProMotionPllReanchor(120u,nowTicks,curLine);
                            } else {
                                IOLog("[tb376fc-promo] WARN fault rollback 120Hz commit failed; keeping %uHz\n",
                                      static_cast<unsigned>(gDispPromo.currentHz));
                            }
                        }
                        tb376fcDispPromoSyncTelemetry();
                        IOLog("[tb376fc-promo] FAULT latch120 uf=(%u,%u) skew=%u flt=%u\n",
                              static_cast<unsigned>(tb376fc_dfps_uf_cnt0),
                              static_cast<unsigned>(tb376fc_dfps_uf_cnt1),
                              static_cast<unsigned>(skew),
                              static_cast<unsigned>(gDispPromo.faults));
                        return false;
                    }
                }
            }
        }
        if(gDispPromo.faultLatched!=0u)return false;
        const uint64_t nowMs=tb376fcNldNowNs()/1000000ull;
        // Hold 120 Hz until flip #1 latch completes (which re-asserts Display RPMh floor post-WiFi/Audio boot).
        if(native_legacy_swapstat[10]==0u && nowMs<30000ull) {
            return false;
        }
        // Phase A: evaluate hysteresis + stylus 120 Hz boost governor and commit Pure-VFP atomically.
        Tb376fcPromoInputs in={};
        in.nowMs=nowMs;
        uint32_t tSeq=0u;
        in.touchCount=tb376fcDispReadActiveFingers(&tSeq);
        in.touchSeq=tSeq;
        in.stylusActive=tb376fc_touch_stylus_active();
        in.externalBoostSeq=__atomic_load_n(&gDispPromoBoostSeq,__ATOMIC_ACQUIRE);
        in.flipCount=native_legacy_swapstat[0];
        in.panelPowered=(__atomic_load_n(&tb376fc_display_panel_powered,__ATOMIC_ACQUIRE)!=0u)?1u:0u;
        const uint32_t blHwWrites=(&tb376fc_bl_svc_hw_writes!=nullptr)?__atomic_load_n(&tb376fc_bl_svc_hw_writes,__ATOMIC_ACQUIRE):0u;
        const uint32_t blCurLevel=(&tb376fc_bl_svc_last_level!=nullptr)?__atomic_load_n(&tb376fc_bl_svc_last_level,__ATOMIC_ACQUIRE):0u;
        in.blReqCount=tb376fc_promo_filter_bl_bright_seq(&gDispPromoBlFilter,in.panelPowered,blHwWrites,blCurLevel);
        in.swapInFlight=postLatchIdle?0u:((transferred || kicking || latchPending || earlyFenceActive)?1u:0u);
        in.extDisplayActive=(tb376fc_dp_ext_is_active()!=0u)?1u:0u;
        Tb376fcPromoDecision dec={};
        tb376fc_promo_step(&gDispPromo,&in,&dec);
        bool commitDeferredWin=false;
        if(dec.needSwitch!=0u) {
            tb376fcDispPollLiveUnderrunsFromMdp(mdp);
            const uint32_t preUf0=tb376fc_dfps_uf_cnt0;
            const uint32_t preUf1=tb376fc_dfps_uf_cnt1;
            const uint32_t *cfg=(dec.targetHz==60u)?gTb376fcDpuDfps.cfg60:gTb376fcDpuDfps.cfg120;
            uint32_t frameAnchor=0u;
            const uint32_t maxPolls=postLatchIdle?30u:6u;
            if(tb376fc_promo_hw_commit_vfp(&hwOps,curVt,dec.targetHz,cfg,maxPolls,&frameAnchor)) {
                tb376fc_promo_on_switch_committed(&gDispPromo,dec.targetHz,dec.reason,frameAnchor,preUf0,preUf1,in.nowMs);
                gTb376fcDpuDfps.curHz=dec.targetHz;
                tb376fc_dfps_active_hz=dec.targetHz;
                applyProMotionPllReanchor(dec.targetHz,nowTicks,curLine);
                tb376fcDispPromoSyncTelemetry();
                const uint32_t totSw=gDispPromo.switchesTo120+gDispPromo.switchesTo60+gDispPromo.switchesTo30;
                if(totSw<=24u || (totSw&15u)==0u || dec.reason==TB376FC_PROMO_REASON_STYLUS || dec.reason==TB376FC_PROMO_REASON_EXT_MIRROR) {
                    IOLog("[tb376fc-promo] sw#%u ->%uHz rsn=%u sty=%u sw=(%u,%u,%u) uf=(%u,%u) sk=%u\n",
                          static_cast<unsigned>(totSw),
                          static_cast<unsigned>(dec.targetHz),
                          static_cast<unsigned>(dec.reason),
                          static_cast<unsigned>(gDispPromo.stylusBoosts),
                          static_cast<unsigned>(gDispPromo.switchesTo120),
                          static_cast<unsigned>(gDispPromo.switchesTo60),
                          static_cast<unsigned>(gDispPromo.switchesTo30),
                          static_cast<unsigned>(tb376fc_dfps_uf_cnt0),
                          static_cast<unsigned>(tb376fc_dfps_uf_cnt1),
                          static_cast<unsigned>(tb376fc_promo_last_skew));
                }
                if(isRotDiagOn()) {
                    IOLog("[tb376fc-rot0] PROMO ->%uHz rsn=%u uf=%u,%u fl=%u\n",
                          static_cast<unsigned>(dec.targetHz),static_cast<unsigned>(dec.reason),
                          static_cast<unsigned>(tb376fc_dfps_uf_cnt0),static_cast<unsigned>(tb376fc_dfps_uf_cnt1),
                          static_cast<unsigned>(native_legacy_direct[0]));
                    tb376fc_otg_ring_log(2u,0x0au,20u,
                        ((dec.targetHz&0xffffu)<<16u)|(dec.reason&0xffffu),
                        ((tb376fc_dfps_uf_cnt0&0xffffu)<<16u)|(tb376fc_dfps_uf_cnt1&0xffffu),
                        native_legacy_direct[0]);
                }
            } else {
                tb376fc_promo_on_switch_deferred(&gDispPromo,dec.targetHz,dec.reason);
                commitDeferredWin=true;
            }
        }
        // Throttled 30 s awake heartbeat for live-silicon verification
        if(nowMs>=gDispPromoLastHbMs+30000ull) {
            gDispPromoLastHbMs=nowMs;
            tb376fcDispPollLiveUnderrunsFromMdp(mdp);
            IOLog("[tb376fc-promo] hb hz=%u st=%u sw120=%u sw60=%u sw30=%u sty=%u flt=%u sk=%u uf=(%u,%u) tc=%u sa=%u\n",
                  static_cast<unsigned>(tb376fc_dfps_active_hz),
                  static_cast<unsigned>(gDispPromo.fsmState),
                  static_cast<unsigned>(gDispPromo.switchesTo120),
                  static_cast<unsigned>(gDispPromo.switchesTo60),
                  static_cast<unsigned>(gDispPromo.switchesTo30),
                  static_cast<unsigned>(gDispPromo.stylusBoosts),
                  static_cast<unsigned>(gDispPromo.faults),
                  static_cast<unsigned>(tb376fc_promo_last_skew),
                  static_cast<unsigned>(tb376fc_dfps_uf_cnt0),
                  static_cast<unsigned>(tb376fc_dfps_uf_cnt1),
                  static_cast<unsigned>(in.touchCount),
                  static_cast<unsigned>(in.stylusActive));
        }
        return commitDeferredWin;
    }
    void startVsync() {
        unsigned hz=native_legacy_refresh_hz();
        if(!hz || hz>240 || !primary || !bootMapping || vsyncTimer)return;
        IOWorkLoop *loop=getWorkLoop();
        if(!loop)return;
        IOTimerEventSource *timer=IOTimerEventSource::timerEventSource(this,&NativeLegacyDisplay::vsyncFired);
        if(!timer)return;
        if(loop->addEventSource(timer)!=kIOReturnSuccess){timer->release();return;}
        nanoseconds_to_absolutetime(1000000000ull,&vsyncTicksPerSec);
        nanoseconds_to_absolutetime(1000000000ull/hz,&vsyncInterval);
        vsyncHz=hz;vsyncTimer=timer;native_legacy_vsync_observed(4,hz);
        // A client may already have registered: arm under the gate, like the registration does.
        loop->runAction([](OSObject *owner,void *,void *,void *,void *)->IOReturn {
            static_cast<NativeLegacyDisplay *>(owner)->armVsync();return kIOReturnSuccess;
        },this);
    }
    void stopVsync() {
        if(!vsyncTimer)return;
        vsyncTimer->cancelTimeout();
        if(IOWorkLoop *loop=getWorkLoop())loop->removeEventSource(vsyncTimer);
        OSSafeReleaseNULL(vsyncTimer);vsyncArmed=false;vsyncPausedByPower=false;
    }
    void pauseVsyncForPower() {
        auto action=[](OSObject *owner,void *,void *,void *,void *)->IOReturn {
            NativeLegacyDisplay *self=static_cast<NativeLegacyDisplay *>(owner);
            self->vsyncPausedByPower=true;
            self->hwHaveLastSample=false;
            if(self->vsyncTimer)self->vsyncTimer->cancelTimeout();
            __atomic_store_n(&gDispPromoWakeArmed,0u,__ATOMIC_RELEASE);
            if(gDispPromoTimer)gDispPromoTimer->cancelTimeout();
            __atomic_store_n(&gTb376fcFenceWaitArmed,0u,__ATOMIC_RELEASE);
            if(self->fenceTimer)self->fenceTimer->cancelTimeout();
            if(self->latchTimer)self->latchTimer->cancelTimeout();
            tb376fc_a825_set_dpu_latch_pending(false,0ull);
            self->vsyncArmed=false;
            return kIOReturnSuccess;
        };
        if(IOWorkLoop *loop=getWorkLoop())loop->runAction(action,this);
        else action(this,nullptr,nullptr,nullptr,nullptr);
    }
    void resumeVsyncForPower() {
        auto action=[](OSObject *owner,void *,void *,void *,void *)->IOReturn {
            NativeLegacyDisplay *self=static_cast<NativeLegacyDisplay *>(owner);
            self->vsyncPausedByPower=false;
            self->hwHaveLastSample=false;
            tb376fc_dpu_scaler_invalidate_cache(&gTb376fcDpuScaler);
            if(gTb376fcDpuDfps.valid!=0u && gTb376fcDpuDfps.curHz>=30u && self->vsyncHz!=gTb376fcDpuDfps.curHz) {
                uint32_t wf=0u,wln=0u;
                (void)self->readHwDpuCounters(&wf,&wln);
                self->applyProMotionPllReanchor(gTb376fcDpuDfps.curHz,mach_absolute_time(),wln);
            }
            if(gDirectDeferredBootFlip) {
                gDirectDeferredBootFlip=false;
                if(self->directOn && self->isPanelHardwareAwake()) {
                    self->directToBoot();
                }
                self->releasePendingScanoutSurface();
                self->releaseShownScanoutSurface();
                self->shownSlot=-1;
            }
            self->armVsync();
            self->rearmProMotionTimerLocked(false);
            if(self->fenceTimer && (self->earlyFenceActive || self->fenceFor!=nullptr)) {
                self->fenceTimer->setTimeoutUS(self->fencePollUs());
            }
            if(self->latchTimer && (self->latchPending || self->latchRequest!=nullptr)) {
                self->latchStart=mach_absolute_time();
                gTb376fcLatchCoarseUsed=true;
                self->latchTimer->setTimeoutUS(kLatchPollUs);
            }
            if(!self->transferred && !self->earlyFenceActive && !self->latchPending &&
               self->pendingSwapRequest()!=nullptr) {
                self->kickSwapQueue();
            }
            return kIOReturnSuccess;
        };
        if(IOWorkLoop *loop=getWorkLoop())loop->runAction(action,this);
        else action(this,nullptr,nullptr,nullptr,nullptr);
    }
public:
    // Called by the GPU client's completion (any thread): the swap is finished on the framebuffer's work loop.
    void gpuComplete(int status) {
        struct Args {NativeLegacyDisplay *display;int status;} args={this,status};
        IOWorkLoop *loop=getWorkLoop();
        auto action=[](OSObject *,void *a0,void *,void *,void *)->IOReturn {
            Args *a=static_cast<Args *>(a0);a->display->finishGpuSwap(a->status);return kIOReturnSuccess;
        };
        if(loop)loop->runAction(action,this,&args);else finishGpuSwap(status);
    }
    void free() override {freeBootLogoScratch();stopProMotionTimer();stopVsync();if(logicalPM){PMstop();logicalPM=false;}primary=false;OSSafeReleaseNULL(bootMapping);IOMobileFramebufferLegacy::free();}
    void stop(IOService *provider) override {
        stopProMotionTimer();
        stopVsync();
        freeBootLogoScratch();
        __atomic_store_n(&gTb376fcFenceWaitArmed,0u,__ATOMIC_RELEASE);
        __atomic_store_n(&gTb376fcFenceWakeSource,static_cast<IOInterruptEventSource *>(nullptr),__ATOMIC_RELEASE);
        transferred=false;for(unsigned i=0;i<8;++i){validated[i]=nullptr;validatedFence[i]=0;validatedFenceKnown[i]=false;}
        gpuRequest=nullptr;gpuRetired=false;gpuNeedsBootFlip=false;
        earlyFenceActive=false;earlyFenceSlot=-1;lastFrameGpuWaitUs=0;emaGpuWaitUs=0;lastFenceOutstanding=0;lastThrottledReq=nullptr;
        tb376fcDispSwapFenceReset(&gDispFenceState);tb376fcDispSwapFenceReset(&gDispEarlyFenceState);
        gDispPendingFlipSwapId=0u;gDispPendingFlipSurfId=0u;gDispPendingFlipFence=0u;
        gDispEarlyFenceSwapId=0u;gDispEarlyFenceSurfId=0u;gDispLastVsyncReportedTs=0ull;gDispVsyncFrameCount=0ull;
        for(unsigned k=0u;k<kDirectSlots;++k)gDispSlotPacing[k]={};
        directToBoot();releasePendingScanoutSurface();releaseShownScanoutSurface();
        tb376fc_dpu_scaler_disable(&gTb376fcDpuScaler);
        latchPending=false;latchRetired=false;latchRequest=nullptr;pendingSlot=-1;shownSlot=-1;
        tb376fc_a825_set_dpu_latch_pending(false,0ull);
        if(fenceWakeSource){fenceWakeSource->disable();if(IOWorkLoop *loop=getWorkLoop())loop->removeEventSource(fenceWakeSource);OSSafeReleaseNULL(fenceWakeSource);}
        if(fenceTimer){fenceTimer->cancelTimeout();if(IOWorkLoop *loop=getWorkLoop())loop->removeEventSource(fenceTimer);OSSafeReleaseNULL(fenceTimer);}
        if(latchTimer){latchTimer->cancelTimeout();if(IOWorkLoop *loop=getWorkLoop())loop->removeEventSource(latchTimer);OSSafeReleaseNULL(latchTimer);}
        tb376fcResetSwapInfoState();
        directOn=false;
        if(logicalPM){PMstop();logicalPM=false;}
        primary=false;IOMobileFramebufferLegacy::stop(provider);OSSafeReleaseNULL(bootMapping);
    }
    // The panel is already lit by the firmware's GOP framebuffer, which is the one thing the original code's power-state word (the "powered" word
    // of the state pair) is meant to say; the platform subclass that normally writes it is not part of this
    // port, so without it the user client's wait (selector 6) answers kIOReturnBusy forever and the compositor never presents. This is the
    // original state setter (the virtual the original code calls with this same request shape) with only the powered word named.
    void announcePoweredByFirmware() {
        __atomic_store_n(&tb376fc_display_panel_powered,1u,__ATOMIC_RELEASE);
        OriginalLegacyStateRequest request={0,1,0,1,1,{}};
        applyStateRequest(&request,false);
    }
#if defined(NATIVE_LEGACY_POWER_CHANGE) && NATIVE_LEGACY_POWER_CHANGE
    static void restorePanelStateOnWake3A(void *owner) {
        auto *self = static_cast<NativeLegacyDisplay *>(owner);
        tb376fcDpuLlccReassertIfActive();
        tb376fc_dpu_scaler_invalidate_cache(&gTb376fcDpuScaler);
        OriginalLegacyStateRequest request={0,1U,0,1U,1,{}};
        self->applyStateRequest(&request,false);
        __atomic_store_n(&tb376fc_display_panel_powered,1U,__ATOMIC_RELEASE);
    }
    bool isPanelPowered() override {
        return primary && bootMapping!=nullptr &&
               (__atomic_load_n(&tb376fc_display_panel_powered,__ATOMIC_ACQUIRE)!=0u);
    }
    IOReturn requestPowerChange(uint32_t powerState) override {
        if(!bootMapping || !primary)return kIOReturnNotReady;
        const uint32_t active=powerState?1U:0U;
        const uint32_t prev=__atomic_load_n(&tb376fc_display_panel_powered,__ATOMIC_ACQUIRE);
        const uint32_t a1Stage=__atomic_load_n(&tb376fc_display_a1_stage,__ATOMIC_ACQUIRE);
        if(active==0U) {
            __atomic_store_n(&gTb376fcDisplayWakeInProgress,0u,__ATOMIC_RELEASE);
            __atomic_store_n(&gTb376fcLastPowerOffNs,tb376fcNldNowNs(),__ATOMIC_RELEASE);
            __atomic_store_n(&gTb376fcClientOpenedSinceSleep,0u,__ATOMIC_RELEASE);
            tb376fcDpuSetS2IdlePark(true);
            pauseVsyncForPower();
            OriginalLegacyStateRequest request={0,0U,0,0U,1,{}};
            applyStateRequest(&request,false);
            if(a1Stage!=TB376FC_DISP_A1_STAGE_OFF && prev!=0U) {
                tb376fcDispPromoForceDbClear();
                tb376fc_promo_on_power_change(&gDispPromo,0u,tb376fcNldNowNs()/1000000ull);
                tb376fc_promo_bl_filter_on_sleep(&gDispPromoBlFilter);
                tb376fcDispPromoSyncTelemetry();
                const int rc=tb376fcDispDispUlpsRunSleep();
                /* Publish panel_powered=0 strictly after DCS/ULPS sleep teardown
                 * finishes so Hall/SpmiKeys standby wake polling cannot fire mid-teardown. */
                __atomic_store_n(&tb376fc_display_panel_powered,0U,__ATOMIC_RELEASE);
                tb376fc_display_power_sleeps=tb376fc_display_power_sleeps+1u;
                IOLog("[tb376fc-disp-pwr] sleep (1->0) s2park=1 stg=%u dcs=%u ulps=%u rrel=%u rc=%d sleeps=%u\n",
                      static_cast<unsigned>(a1Stage),
                      static_cast<unsigned>(__atomic_load_n(&tb376fc_display_dcs_asleep,__ATOMIC_ACQUIRE)),
                      static_cast<unsigned>(__atomic_load_n(&tb376fc_display_dsi_ulps,__ATOMIC_ACQUIRE)),
                      static_cast<unsigned>(tb376fc_display_rpmh_releases),
                      rc,
                      static_cast<unsigned>(tb376fc_display_power_sleeps));
                if(rc!=0) {
                    IOLog("[tb376fc-disp-pwr] sleep-fail step=%u dm=0x%x st=(0x%x,0x%x) int=(0x%x,0x%x)\n",
                          static_cast<unsigned>(gDispDispUlps.lastFailStep),
                          static_cast<unsigned>(gDispDispUlps.lastFailDoneMask),
                          static_cast<unsigned>(gDispDispUlps.lastFailDsi0St),
                          static_cast<unsigned>(gDispDispUlps.lastFailDsi1St),
                          static_cast<unsigned>(gDispDispUlps.lastFailDsi0Int),
                          static_cast<unsigned>(gDispDispUlps.lastFailDsi1Int));
                }
                (void)tb376fc_sdcard_notify_sleep(true);
                tb376fc_dp_pm_notify_display_power();
            } else {
                tb376fcApplyPanelPowerBacklight(0U);
                if(prev!=0U) {
                    tb376fcDispPromoForceDbClear();
                    tb376fc_promo_on_power_change(&gDispPromo,0u,tb376fcNldNowNs()/1000000ull);
                    tb376fc_promo_bl_filter_on_sleep(&gDispPromoBlFilter);
                    tb376fcDispPromoSyncTelemetry();
                    tb376fcDpuDfpsSetStandbyHz(60u, "sleep");
                    __atomic_store_n(&tb376fc_display_panel_powered,0U,__ATOMIC_RELEASE);
                    tb376fc_display_power_sleeps=tb376fc_display_power_sleeps+1u;
                    IOLog("[tb376fc-disp-pwr] sleep (1->0) s2park=1 hz=%u vsync_paused=1 sleeps=%u\n",
                          static_cast<unsigned>(tb376fc_dfps_active_hz),
                          static_cast<unsigned>(tb376fc_display_power_sleeps));
                    (void)tb376fc_sdcard_notify_sleep(true);
                    tb376fc_dp_pm_notify_display_power();
                } else {
                    __atomic_store_n(&tb376fc_display_panel_powered,0U,__ATOMIC_RELEASE);
                }
            }
        } else {
            if(prev==0U) {
                /* Signal in-flight display wake before exiting S2Idle or starting ULPS/DCS
                 * bringup so smart-cover and touch wake fallbacks hold off cleanly. */
                __atomic_store_n(&gTb376fcDisplayWakeInProgress,1u,__ATOMIC_RELEASE);
            }
            __atomic_store_n(&gTb376fcClientOpenedSinceSleep,0u,__ATOMIC_RELEASE);
            tb376fcDpuSetS2IdlePark(false);
            if(prev==0U && a1Stage!=TB376FC_DISP_A1_STAGE_OFF &&
               gDispDispUlps.state!=TB376FC_DISP_ULPS_STATE_AWAKE) {
                const int rc=tb376fcDispDispUlpsRunWake(this,&NativeLegacyDisplay::restorePanelStateOnWake3A);
                resumeVsyncForPower();
                tb376fc_audio_notify_wake();
                tb376fc_bt_notify_wake();
                tb376fc_a825_notify_wake();
                tb376fc_dp_pm_notify_display_power();
                tb376fc_imu_notify_wake();
                tb376fc_hid2_notify_wake();
                tb376fc_usb_otg_notify_wake();
                tb376fc_display_power_wakes=tb376fc_display_power_wakes+1u;
                IOLog("[tb376fc-disp-pwr] wake (0->1) stg=%u dcs=%u ulps=%u rpmh=%u hz=%u rc=%d wakes=%u\n",
                      static_cast<unsigned>(a1Stage),
                      static_cast<unsigned>(__atomic_load_n(&tb376fc_display_dcs_asleep,__ATOMIC_ACQUIRE)),
                      static_cast<unsigned>(__atomic_load_n(&tb376fc_display_dsi_ulps,__ATOMIC_ACQUIRE)),
                      static_cast<unsigned>(tb376fc_dfps_rpmh_reasserts),
                      static_cast<unsigned>(tb376fc_dfps_active_hz),
                      rc,
                      static_cast<unsigned>(tb376fc_display_power_wakes));
                if(rc!=0) {
                    IOLog("[tb376fc-disp-pwr] wake-fail step=%u dm=0x%x st=(0x%x,0x%x) int=(0x%x,0x%x)\n",
                          static_cast<unsigned>(gDispDispUlps.lastFailStep),
                          static_cast<unsigned>(gDispDispUlps.lastFailDoneMask),
                          static_cast<unsigned>(gDispDispUlps.lastFailDsi0St),
                          static_cast<unsigned>(gDispDispUlps.lastFailDsi1St),
                          static_cast<unsigned>(gDispDispUlps.lastFailDsi0Int),
                          static_cast<unsigned>(gDispDispUlps.lastFailDsi1Int));
                }
                (void)tb376fc_sdcard_notify_sleep(false);
            } else {
                if(prev==0U) {
                    // Re-assert dedicated Active-Only RPMh 120 Hz display interconnect floor BEFORE wake backlight/scanout.
                    bool wakeArcOk=false;
                    if(tb376fcDispVoteRpmhFloorOnce("wake",&wakeArcOk)) {
                        tb376fc_dfps_rpmh_reasserts=tb376fc_dfps_rpmh_reasserts+1u;
                    }
                    tb376fcDispPromoForceDbClear();
                    tb376fcDpuDfpsSetStandbyHz(120u, "wake");
                    tb376fcDispPromoCommit120OnWake();
                    tb376fc_promo_on_power_change(&gDispPromo,1u,tb376fcNldNowNs()/1000000ull);
                    tb376fcDispPromoSyncTelemetry();
                    tb376fcDpuPccReapply("wake");
                }
                OriginalLegacyStateRequest request={0,1U,0,1U,1,{}};
                applyStateRequest(&request,false);
                __atomic_store_n(&tb376fc_display_panel_powered,1U,__ATOMIC_RELEASE);
                resumeVsyncForPower();
                tb376fcApplyPanelPowerBacklight(1U);
                if(prev==0U) {
                    tb376fc_touch_on_display_wake();
                    tb376fc_audio_notify_wake();
                    tb376fc_bt_notify_wake();
                    tb376fc_a825_notify_wake();
                    tb376fc_dp_pm_notify_display_power();
                    tb376fc_imu_notify_wake();
                    tb376fc_hid2_notify_wake();
                    tb376fc_usb_otg_notify_wake();
                    tb376fc_display_power_wakes=tb376fc_display_power_wakes+1u;
                    IOLog("[tb376fc-disp-pwr] wake (0->1) rpmh_reassert=%u hz=%u vsync_resumed=1 wakes=%u\n",
                          static_cast<unsigned>(tb376fc_dfps_rpmh_reasserts),
                          static_cast<unsigned>(tb376fc_dfps_active_hz),
                          static_cast<unsigned>(tb376fc_display_power_wakes));
                    (void)tb376fc_sdcard_notify_sleep(false);
                }
            }
            __atomic_store_n(&gTb376fcDisplayWakeInProgress,0u,__ATOMIC_RELEASE);
        }
        return kIOReturnSuccess;
    }
#endif
    bool start(IOService *provider) override {
        tb376fcDfpsInit();
        tb376fcDispPromoEnsureInit();
        tb376fcDispDispUlpsEnsureInit();
        (void)tb376fcDpuPccEnsureInit();
        tb376fcDpuPccSelfTestIfRequested();
        if(!startDisplay(provider))return false;
        publishOneLayer();
        setProperty("NativeSandboxGrantProcess","backboardd,SpringBoard");
        startVsync();startDirect();startProMotionTimer();
        tb376fcFbCapSysctlRegisterIfAllowed();
        if (!fenceTimer) {
            if (IOWorkLoop *fl = getWorkLoop()) {
                fenceTimer = IOTimerEventSource::timerEventSource(this, &NativeLegacyDisplay::fenceFired);
                if (fenceTimer && fl->addEventSource(fenceTimer) != kIOReturnSuccess) { OSSafeReleaseNULL(fenceTimer); }
            }
        }
        return true;
    }
    IOReturn setProperties(OSObject *properties) override {
        if (OSDictionary *d = OSDynamicCast(OSDictionary, properties)) {
            if (OSObject *blObj = d->getObject("IOMFBBrightnessLevel")) {
                setProperty("IOMFBBrightnessLevel", blObj);
                const uint32_t bc = __atomic_add_fetch(&tb376fc_nld_iomfb_bl_props, 1u, __ATOMIC_RELAXED);
                if (bc <= 12u || (bc & 31u) == 0u) {
                    OSNumber *bn = OSDynamicCast(OSNumber, blObj);
                    IOLog("[tb376fc-iomfb-bl] prop=%u val=0x%x\n",
                          static_cast<unsigned>(bc),
                          bn ? static_cast<unsigned>(bn->unsigned32BitValue()) : 0u);
                }
                if (d->getCount() == 1u) {
                    return kIOReturnSuccess;
                }
            }
        }
        return IOMobileFramebufferLegacy::setProperties(properties);
    }
    // CoreAnimation reads how many layers the display scans out from IOMFBNumLayers (MaxNumLayers). Without the property it may hand a
    // full-screen layer (an app's Metal layer) to the display as a detached layer of its own, copied through the IOSurfaceAccelerator
    // scaler, which does not exist here (backboardd aborts: "Failed to create IOSurfaceAccelerator"). This display scans out one layer.
    void publishOneLayer() {
        OSDictionary *layers=OSDictionary::withCapacity(1);
        OSNumber *count=OSNumber::withNumber(1ULL,32);
        if(layers && count && layers->setObject("MaxNumLayers",count))setProperty("IOMFBNumLayers",layers);
        OSSafeReleaseNULL(count);OSSafeReleaseNULL(layers);
        // Rotation Parity (disp0 == dispext0): DPU VIG0/VIG1 direct scanout cannot
        // apply hardware rotation/flip transforms; advertise false so QuartzCore keeps
        // disp0 and dispext0 symmetric during rotation and mirroring.
        setProperty("IOMFBSupportsRotation",kOSBooleanFalse);
    }
    bool startDisplay(IOService *provider) {
        if(!IOMobileFramebufferLegacy::start(provider))return false;
        if(!native_legacy_ring) {
            const uint32_t cap=65536;
            volatile uint64_t (*memory)[2]=(volatile uint64_t (*)[2])IOMallocZero(sizeof(uint64_t)*2*cap);
            if(memory) {native_legacy_ring=memory;native_legacy_ring_cap=cap;}
        }
        if(primary && bootMapping)announcePoweredByFirmware();
        unsigned enabled=0;PE_parse_boot_argn("offline-legacy-pm",&enabled,sizeof(enabled));
        if(!enabled)return true;
        unsigned phase=0;PE_parse_boot_argn("offline-legacy-phase",&phase,sizeof(phase));
        if(enabled!=1 || phase!=4 || !provider || !bootMapping || !primary) {
            native_legacy_pm_observed(1,kIOReturnNotReady,0);IOMobileFramebufferLegacy::stop(provider);return false;
        }
        // Actual IOKit PM lifecycle for logical scanout scheduling only. GOP
        // provides no panel power switch: neither state advertises physical
        // power output, power control or a hardware power transition.
        static IOPMPowerState states[2]={};
        states[0].version=states[1].version=1;
        states[1].capabilityFlags=kIOPMDeviceUsable;
        PMinit();logicalPM=initialized;
        if(!logicalPM){native_legacy_pm_observed(1,kIOReturnNotReady,0);IOMobileFramebufferLegacy::stop(provider);return false;}
        provider->joinPMtree(this);
        IOReturn status=registerPowerDriver(this,states,2);native_legacy_pm_observed(1,status,0);
        if(status==kIOReturnSuccess){status=changePowerStateToPriv(1);native_legacy_pm_observed(2,status,1);}
        if(status!=kIOReturnSuccess){PMstop();logicalPM=false;IOMobileFramebufferLegacy::stop(provider);return false;}
        return true;
    }
    IOReturn setPowerState(unsigned long ordinal,IOService *device) override {
        if(!logicalPM)return IOMobileFramebufferLegacy::setPowerState(ordinal,device);
        if(ordinal>1 || !bootMapping){native_legacy_pm_observed(3,kIOReturnUnsupported,ordinal);return kIOReturnUnsupported;}
        native_legacy_pm_observed(3,kIOReturnSuccess,ordinal);
        IOReturn status=IOMobileFramebufferLegacy::setPowerState(ordinal,device);
        native_legacy_pm_observed(4,status,ordinal);return status;
    }
    // The explicit offline system-client experiment publishes only the real
    // GOP mode. Unknown backend calls retain their stop-with-caller guards.
    void registerService(IOOptionBits options=0) override {
        unsigned enabled=0;PE_parse_boot_argn("offline-legacy-register",&enabled,sizeof(enabled));
        if(enabled!=1)native_legacy_backend_guard(84,this,__builtin_return_address(0));
        // Nothing in the family publishes IOMFBDisplayRefresh (its platform subclass does), and without it the render server keeps its own
        // 1/60 s heartbeat (int-210: refresh=0). Publish it before any client can find the display, only when vsync asks for more.
        unsigned hz=native_legacy_refresh_hz();
        if(primary && hz>=60 && hz<=240){if(native_legacy_set_refresh_properties(this))tb376fc_nld_refresh_props_ok=hz;}
        IOLog("[tb376fc-dfps-reg] primary=%u hz=%u props_ok=%u sync=%u\n",primary?1u:0u,hz,tb376fc_nld_refresh_props_ok,tb376fcDispSyncMode());
        IOService::registerService(options);native_legacy_registration_observed(this);
    }
    bool isMainDisplay() override {return primary;}
    // The render server reads displayMinRefreshInterval (words[0..1]) and displayRefreshStepMachTime (words[5]) from IOMFBDisplayRefresh.
    // Keep words[4..5] at 0 so AppleInternalDisplay preserves its native 1/240 s quantum base and 2-quantum (1/120 s = 8.333 ms) active cadence.
    bool getRefreshAttributes(uint64_t *words,bool fixed) override {
        if(!IOMobileFramebufferLegacy::getRefreshAttributes(words,fixed) || !words)return false;
        unsigned hz=native_legacy_refresh_hz();
        if(hz<60 || hz>240)return true;
        unsigned locked=0;PE_parse_boot_argn("vsync-fixed",&locked,sizeof(locked));
        const uint64_t interval=(1ull<<32)/hz;
        uint64_t machTime=0;nanoseconds_to_absolutetime((interval*1000000000ull)>>32,&machTime);
        (void)tb376fcDispSyncQuantizeRefreshWords(words,hz,machTime,fixed,locked,tb376fcDispSyncMode());
        tb376fc_nld_refresh_attr_calls=tb376fc_nld_refresh_attr_calls+1u;
        native_legacy_vsync_observed(5,hz);
        return true;
    }
    // A swap the client submitted while the previous one was still on its way (transferred) is not kicked by the family again: without the
    // re-kick after each retirement it waited for the next submission (int-143: every offer came one frame late, a still screen showed the
    // previous frame until the user touched it again). A retirement inside a kick only asks the running kick to loop.
    bool kicking=false,rekick=false;
    void kickSwapQueue() override {
        armVsync();
        if(kicking){rekick=true;return;}
        kicking=true;
        do {
            rekick=false;
            kickOnce();
            gpuBypass=false;
        } while(rekick && !transferred);
        kicking=false;
    }
    void kickOnce() {
        unsigned enabled=0;PE_parse_boot_argn("offline-legacy-transfer",&enabled,sizeof(enabled));
        stat(1);
        if(enabled!=1 || !logicalPM || !bootMapping || !primary){stat(3);return;}
        if(transferred){stat(2);return;}
        const OriginalLegacySwapRequest *request=pendingSwapRequest();
        if(!request || !isValidated(request)){stat(4);return;}
        // This bounded first-frame transfer preserves the original queue's
        // resource ownership. Separately gated retirement follows the copy;
        // neither path signals a hardware fence, announces a vblank or
        // claims general producer synchronization.
        // The owned GPU instrument completes its work before submission.
        // The separate original software-renderer experiment uses completed
        // synchronous CPU surfaces, with no GPU or display fence fabricated.
        OSObject *surfaces[4]={};
        memcpy(surfaces,reinterpret_cast<const unsigned char *>(request)+kRequestSurfaces,sizeof(surfaces));
        OSObject *surface=surfaces[1]?surfaces[1]:surfaces[0];
        if(!surface) {
            if(directOn && (latchPending || latchRequest || earlyFenceActive)){stat(5);return;}
            // Validated blank swap (all layers disabled over black): solid-fill the actual GOP.
            PE_Video blank={};
            uint32_t bw=0,bh=0;getDisplayDimensions(&bw,&bh);
            uint32_t physW=bw,physH=bh;
            tb376fc_dpu_scaler_expected_phys_dims(&gTb376fcDpuScaler,bw,bh,&physW,&physH);
            uint64_t blankLength=(uint64_t)bw*bh*4;
            if(tb376fcNldCurrentConsole(&blank) || blank.v_baseAddr!=bootMapping->getPhysicalAddress() ||
               blank.v_width!=physW || blank.v_height!=physH || blank.v_depth!=32 || blank.v_rotate ||
               !native_legacy_surface_bounds(physW,physH,blank.v_rowBytes,bootMapping->getLength(),bootMapping->getLength())) {
                native_legacy_transfer_observed(kIOReturnNotReady,request,0);return;
            }
            if(!native_legacy_prepare_scanout()) {native_legacy_transfer_observed(kIOReturnNotReady,request,0);return;}
            const bool offscreenBlank=directOn && (!directBoot || tb376fc_dpu_scaler_needs_program(&gTb376fcDpuScaler,false));
            if(!native_legacy_fill_pixels(reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),
                bootMapping->getLength(),blank.v_rowBytes,physW,physH,0xff000000U)) {
                native_legacy_transfer_observed(kIOReturnBadArgument,request,0);return;
            }
            __asm__ volatile("dsb sy" ::: "memory");
            shadowValid=false;
            transferred=true;
            native_legacy_frame_observed(1,0,0,0,0,0);
            stat(8);note(8,-1,request);
            {const uint32_t colors[4]={0xff000000U,0,0,0};const uint64_t counts[4]={(uint64_t)bw*bh,0,0,0};native_legacy_frame_colors_observed(colors,counts,0);}
            native_legacy_transfer_observed(kIOReturnSuccess,request,blankLength);
            if(offscreenBlank)scheduleBootLatch(request,false);
            else finishTransfer(request);
            return;
        }
        if(!surface->metaCast("IOSurface"))return;
#if defined(NATIVE_LEGACY_POWER_CHANGE) && NATIVE_LEGACY_POWER_CHANGE
        if(__atomic_load_n(&tb376fc_display_panel_powered,__ATOMIC_ACQUIRE)==0u) {
            const bool reopened=(__atomic_load_n(&gTb376fcClientOpenedSinceSleep,__ATOMIC_ACQUIRE)!=0u);
            const uint64_t offNs=__atomic_load_n(&gTb376fcLastPowerOffNs,__ATOMIC_ACQUIRE);
            if(tb376fcDispShouldAutoHealPowerOnSwap(true,false,reopened,tb376fcNldNowNs(),offNs)) {
                const uint32_t heals=__atomic_add_fetch(&tb376fc_nld_pwr_auto_heals,1u,__ATOMIC_RELAXED);
                IOLog("[tb376fc-disp-pwr] auto-heal 0->1 on post-respring UI swap (heals=%u)\n",
                      static_cast<unsigned>(heals));
                (void)requestPowerChange(1U);
            }
        }
#endif
        if(!isPanelHardwareAwake()){stat(3);return;}
        IOMemoryDescriptor *memory=native_legacy_surface_descriptor(surface);
        PE_Video video={};
        uint32_t width=0,height=0;getDisplayDimensions(&width,&height);
        uint64_t length=(uint64_t)width*height*4;
        uint64_t sourceStride=native_legacy_surface_stride(surface);
        uint64_t allocation=native_legacy_surface_allocation(surface);
        if(!memory || !memory->metaCast("IOMemoryDescriptor") || !native_legacy_surface_bounds(width,height,sourceStride,allocation,memory->getLength()) ||
           native_legacy_surface_width(surface)<width || native_legacy_surface_height(surface)<height ||
           !nativeScanoutFormat(native_legacy_surface_format(surface),native_legacy_surface_planes(surface)) ||
           tb376fcNldCurrentConsole(&video) || video.v_baseAddr!=bootMapping->getPhysicalAddress() ||
           !tb376fc_dpu_scaler_validate_pe_video(&gTb376fcDpuScaler,width,height,
               static_cast<uint32_t>(video.v_width),static_cast<uint32_t>(video.v_height)) ||
           video.v_depth!=32 || video.v_rotate ||
           !native_legacy_surface_bounds(width,height,video.v_rowBytes,bootMapping->getLength(),bootMapping->getLength())) {
            native_legacy_transfer_observed(kIOReturnNotReady,request,0);return;
        }
        // The diagnostic renderer repaints the page over the scanout until it is told the system owns the display; the GPU path needs that as much
        // as the CPU copy (int-093: accepted swaps were GPU-copied under a page that kept drawing).
        if(!gpuBypass) {
            if(!native_legacy_prepare_scanout()) {native_legacy_transfer_observed(kIOReturnNotReady,request,0);return;}
        }
        noteSurface(surface,memory);
        const bool half=nativeHalf(native_legacy_surface_format(surface),native_legacy_surface_planes(surface));
        if(half) {
            // Every 32nd half-float frame: the centre pixel's four raw components and the sample count, for the boot log. They tell
            // whether a compositor writes linear or encoded values (a mid grey is 0.214 linear and 0.5 encoded).
            static uint32_t tick;
            if((tick++&31)==0) {
                uint16_t pixel[4]={};
                IOMemoryDescriptor *descriptor=OSDynamicCast(IOMemoryDescriptor,memory);
                const uint64_t offset=(uint64_t)(height/2)*sourceStride+(uint64_t)(width/2)*8;
                if(descriptor && offset+8<=descriptor->getLength() && descriptor->readBytes(offset,pixel,8)==8) {
                    native_legacy_center_half[0]=(uint64_t)pixel[0]|(uint64_t)pixel[1]<<16|(uint64_t)pixel[2]<<32|(uint64_t)pixel[3]<<48;
                    native_legacy_center_half[1]=native_legacy_center_half[1]+1;
                }
            }
        }
        // NEVER fall through to directToBoot() when a previous DPU CTL_FLUSH or early-fence is still in flight!
        if(directOn && !gpuBypass && (latchPending || latchRequest || earlyFenceActive)){stat(5);return;}
        if(directOn && !half && !gpuBypass) {
            const int cachedSlot=findExistingDirectSlot(surface,memory);
            if(!gpuWrote(request,cachedSlot)) {
                const bool wantPreFence=(dpuEarlyMode==2u || dpuEarlyMode==3u) ||
                    tb376fcDispSyncPreFenceRetireEnabled(tb376fcDispSyncMode());
                if(wantPreFence && fenceCaptured && cachedSlot>=0 && shownSlot>=0 && directSlots[shownSlot].surface) {
                    const bool allowPreFence=(dpuEarlyMode==2u || dpuEarlyMode==3u)
                        ? allowEarlyMode2(cachedSlot,request)
                        : allowSyncEarlyPreFence(cachedSlot);
                    if(cachedSlot!=shownSlot && allowPreFence) {
                        const int slot=directSlot(surface,memory);
                        if(slot>=0 && slot!=shownSlot && pinPendingScanoutSurface(surface,slot)) {
                            earlyFenceTarget=fenceTarget;
                            earlyFenceSince=fenceSince?fenceSince:mach_absolute_time();
                            earlyFenceSlot=slot;earlyFenceStride=uint32_t(sourceStride);
                            gDispEarlyFenceState=gDispFenceState;
                            gDispEarlyFenceSwapId=static_cast<uint32_t>(traceId(request));
                            memcpy(&gDispEarlyIomfbSwapId,reinterpret_cast<const unsigned char *>(request)+kReqSwapId24A446,4u);
                            gDispEarlyFenceSurfId=tb376fcDispCompactSurfaceId(static_cast<uint64_t>(reinterpret_cast<uintptr_t>(surface)));
                            gDispEarlyFenceW=width;gDispEarlyFenceH=height;
                            gDispEarlyFenceFmt=native_legacy_surface_format(surface);
                            tb376fc_a825_set_dpu_latch_pending(true,directSlots[shownSlot].physical);
                            if(retireSwap(request,true)) {
                                earlyFenceActive=true;fenceFor=nullptr;transferred=true;
                                tb376fcDispSwapFenceReset(&gDispFenceState);
                                earlyM2Count=earlyM2Count+1u;
                                tb376fc_disp_dpu_early_retires=tb376fc_disp_dpu_early_retires+1u;
                                __atomic_store_n(&gTb376fcFenceWaitTarget,earlyFenceTarget,__ATOMIC_RELAXED);
                                __atomic_store_n(&gTb376fcFenceWaitArmed,1u,__ATOMIC_SEQ_CST);
                                bool readyNow=false;
                                if(evalEarlyFenceOnce(&readyNow) && readyNow) {
                                    if(fenceTimer)fenceTimer->cancelTimeout();
                                    fenceTick();
                                    return;
                                }
                                if(fenceTimer)fenceTimer->setTimeoutUS(fencePollUs());
                                return;
                            }
                            gDispEarlyIomfbSwapId=0u;
                            tb376fc_a825_set_dpu_latch_pending(false,0ull);
                            tb376fcDispSwapFenceReset(&gDispEarlyFenceState);
                            releasePendingScanoutSurface();earlyFenceSlot=-1;
                        }
                    }
                }
                transferred=true;return;
            }
            const int slot=directSlot(surface,memory);
            if(slot>=0) {
                if(!bootLogoDone)maybeUnsquashBootLogoSurface(surface,memory,uint64_t(sourceStride),width,height);
                const bool pinned=pinPendingScanoutSurface(surface,slot);
                const uint32_t swapId32=static_cast<uint32_t>(traceId(request));
                const uint32_t surfId32=tb376fcDispCompactSurfaceId(static_cast<uint64_t>(reinterpret_cast<uintptr_t>(surface)));
                const uint32_t flipFence=fenceTarget;
                native_legacy_swap_stage(1);
                flip(directSlots[slot].iova,uint32_t(sourceStride),&latchPreFrame,gTb376fcDpuScaler.plan.enabled);directBoot=false;
                native_legacy_direct[0]=native_legacy_direct[0]+1;countFormat(5);
                gDispSlotPacing[slot].lastFlippedFence=flipFence;
                gDispSlotPacing[slot].lastFlipSeq=static_cast<uint32_t>(native_legacy_direct[0]);
                gDispSlotPacing[slot].flipsSinceMap=gDispSlotPacing[slot].flipsSinceMap+1u;
                gDispSlotPacing[slot].hasLastFlippedFence=1u;
                if(native_legacy_direct[0]==1u)tb376fcLogPrecleanFb(true);
                recordDisp0SurfaceMeta(surface,width,height,uint32_t(sourceStride),native_legacy_surface_format(surface));
                logRotDiagDisp0Flip(surface,memory,slot,width,height,uint32_t(sourceStride));
                stat(9);note(4,slot,request);noteFlipDelay(request);
                gDispPendingFlipSwapId=swapId32;
                memcpy(&gDispPendingIomfbSwapId,reinterpret_cast<const unsigned char *>(request)+kReqSwapId24A446,4u);
                gDispPendingFlipSurfId=surfId32;
                gDispPendingFlipFence=flipFence;
                if(tb376fcDispPerfTraceOn()) {
                    tb376fcPerfTraceRecord(
                        TB376FC_DISP_PERF_EVT_FLIP_SUBMIT,0u,
                        tb376fcDispPackFlipFlags(tb376fcDispCurCpuId(),slot,dpuEarlyMode,gDispLastFlipUsedSurfFence,gDispLastFlipCaughtLate,gDispLastFlipVblankSpun),
                        swapId32,flipFence,
                        tb376fcDispPackFlipAux(latchPreFrame,gDispLastFlipExitLine,gDispLastFlipGpuWaitUs));
                }
                shadowValid=false;pendingSlot=slot;latchPending=true;latchRetired=false;latchRequest=request;transferred=true;
                if(pinned && shownSlot>=0 && shownSlot!=slot && directSlots[shownSlot].surface) {
                    tb376fc_a825_set_dpu_latch_pending(true,directSlots[shownSlot].physical);
                    if(allowEarlyMode1(slot)) {
                        if(retireSwap(request,true)) {
                            latchRetired=true;latchRequest=nullptr;
                            earlyM1Count=earlyM1Count+1u;
                            tb376fc_disp_dpu_early_retires=tb376fc_disp_dpu_early_retires+1u;
                        }
                    }
                }
                latchStart=mach_absolute_time();armLatchTimer(true);
                return;
            }
            native_legacy_direct[7]=native_legacy_direct[7]+1;
        }
        if(isRotDiagOn() && rotDiagFbLogs<32u) {
            rotDiagFbLogs=rotDiagFbLogs+1u;
            IOLog("[tb376fc-rot0] FB#%u half=%u byp=%u fb=%u fl=%u\n",
                  rotDiagFbLogs,half?1u:0u,gpuBypass?1u:0u,
                  static_cast<unsigned>(native_legacy_direct[7]),
                  static_cast<unsigned>(native_legacy_direct[0]));
            tb376fc_otg_ring_log(2u,0x0au,19u,
                ((half?1u:0u)<<16u)|(gpuBypass?1u:0u),
                native_legacy_direct[7],native_legacy_direct[0]);
        }
        recordDisp0SurfaceMeta(surface,width,height,uint32_t(sourceStride),native_legacy_surface_format(surface));
        // Keep current shownSlot on DPU while rendering RGhA/fallback into off-screen bootMapping; flip at VSYNC only after completion!
        const bool wantScaledBoot=gTb376fcDpuScaler.plan.enabled;
        const bool offscreenBoot=directOn && (!directBoot || tb376fc_dpu_scaler_needs_program(&gTb376fcDpuScaler,wantScaledBoot));
        stat(7);note(7,-1,request);
        if(!gpuBypass && native_legacy_gpu_offer(this,memory,sourceStride,width,height,half?halfOfferFormat():NGP_BGRX8888)) {
            native_legacy_swap_stage(1);countFormat(half?7:6);
            shadowValid=false;gpuRequest=request;gpuTraceRequest=traceId(request);gpuLength=length;
            gpuNeedsBootFlip=offscreenBoot;transferred=true;
            unsigned early=1;PE_parse_boot_argn("early-retire",&early,sizeof(early));
            if(!directOn && early==1 && retireSwap(request,true)) {
                gpuRetired=true;native_legacy_early_retires=native_legacy_early_retires+1;
            }
            return;
        }
        // Surfaces may be write-combined (iPadOS 27 display surfaces are): reading them uncached costs seconds per frame. Read through
        // a cacheable view, after cleaning and invalidating it so lines from the previous frame are not reused.
        if (fenceTimer && !gpuWrote(request)) { transferred = true; return; }
        IOMemoryMap *source=memory->map(kIOMapAnywhere|kIOMapReadOnly|kIOMapCopybackCache);
        if(!source || !source->getVirtualAddress() || source->getLength()<allocation) {
            OSSafeReleaseNULL(source);native_legacy_transfer_observed(kIOReturnNoMemory,request,0);return;
        }
        flush_dcache64((addr64_t)source->getVirtualAddress(),(unsigned)source->getLength(),false);
        if(half) {
            if(!native_legacy_prepare_scanout()) {OSSafeReleaseNULL(source);native_legacy_transfer_observed(kIOReturnNotReady,request,0);return;}
            uint64_t copyStart;__asm__ volatile("isb\n\tmrs %0, cntpct_el0":"=r"(copyStart));
            if(!convertHalfRows(reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),bootMapping->getLength(),video.v_rowBytes,
                reinterpret_cast<const void *>(source->getVirtualAddress()),source->getLength(),sourceStride,width,height)) {
                OSSafeReleaseNULL(source);native_legacy_transfer_observed(kIOReturnBadArgument,request,0);return;
            }
            __asm__ volatile("dsb sy" ::: "memory");
            {uint64_t copyEnd;__asm__ volatile("isb\n\tmrs %0, cntpct_el0":"=r"(copyEnd));native_legacy_copy_timing_observed(copyEnd-copyStart,length);}
            shadowValid=false;OSSafeReleaseNULL(source);transferred=true;countFormat(9);
            native_legacy_transfer_observed(kIOReturnSuccess,request,length);
            if(offscreenBoot)scheduleBootLatch(request,wantScaledBoot);
            else finishTransfer(request);
            return;
        }
        if(!native_legacy_copy_layout(reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),
            bootMapping->getLength(),video.v_rowBytes,reinterpret_cast<const void *>(source->getVirtualAddress()),
            source->getLength(),sourceStride,width,height)) {
            OSSafeReleaseNULL(source);native_legacy_transfer_observed(kIOReturnBadArgument,request,0);return;
        }
        if(!native_legacy_prepare_scanout()) {
            OSSafeReleaseNULL(source);native_legacy_transfer_observed(kIOReturnNotReady,request,0);return;
        }
        uint64_t copyStart;__asm__ volatile("isb\n\tmrs %0, cntpct_el0":"=r"(copyStart));
        uint64_t stored=UINT64_MAX;
        {
            // Store only what changed since the previous frame (the scanout memory is slow device memory).
            uint64_t need=(uint64_t)width*height*4;
            // Differential copy is opt-in (fb-diff=1): on hardware it reads the whole source every frame and was not faster
            // than the plain copy (143-285 ms per swap either way), and the first boots with it were followed by an unresponsive
            // lock screen that disappeared with the plain copy (int-005).
            static int diffOff=-1;
            if(diffOff<0){unsigned v=0;PE_parse_boot_argn("fb-diff",&v,sizeof v);diffOff=(v!=1);}
            if(!diffOff && !shadow && need<=(64ull<<20)){shadow=IOMallocAligned((vm_size_t)need,16384);if(shadow){shadowBytes=need;shadowValid=false;}}
            if(!diffOff && shadow && shadowBytes>=need)
                stored=native_legacy_copy_diff(reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),
                    bootMapping->getLength(),video.v_rowBytes,reinterpret_cast<const void *>(source->getVirtualAddress()),
                    source->getLength(),sourceStride,width,height,shadow,shadowValid);
            if(stored!=UINT64_MAX)shadowValid=true;
        }
        if(stored==UINT64_MAX) {
            shadowValid=false;
            if(!native_legacy_copy_pixels(reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),
                bootMapping->getLength(),video.v_rowBytes,reinterpret_cast<const void *>(source->getVirtualAddress()),
                source->getLength(),sourceStride,width,height)) {
                OSSafeReleaseNULL(source);native_legacy_transfer_observed(kIOReturnBadArgument,request,0);return;
            }
            stored=length;
        }
        if(!bootLogoDone)maybeUnsquashBootLogoMapping();
        __asm__ volatile("dsb sy" ::: "memory");
        {uint64_t copyEnd;__asm__ volatile("isb\n\tmrs %0, cntpct_el0":"=r"(copyEnd));native_legacy_copy_timing_observed(copyEnd-copyStart,stored);}
        OSSafeReleaseNULL(source);transferred=true;countFormat(8);
        native_legacy_transfer_observed(kIOReturnSuccess,request,length);
        if(offscreenBoot)scheduleBootLatch(request,wantScaledBoot);
        else finishTransfer(request);
    }
    // The GPU client reported its copy (status 0) or lost it. Success retires the swap like a finished copy; anything else uses the CPU copy.
    void finishGpuSwap(int status) {
        const OriginalLegacySwapRequest *request=gpuRequest;
        if(!request)return;
        gpuRequest=nullptr;
        const bool needBootFlip=gpuNeedsBootFlip;
        gpuNeedsBootFlip=false;
        if(gpuRetired) {
            // The swap retired when the client took it; its copy ending only releases the next frame. A failed copy loses this frame
            // (the next one takes the CPU copy).
            gpuRetired=false;
            if(status==0){if(!bootLogoDone)maybeUnsquashBootLogoMapping();native_legacy_transfer_observed(kIOReturnSuccess,request,gpuLength);}
            else {native_legacy_early_failures=native_legacy_early_failures+1;native_legacy_gpu_fallback_observed(status);gpuBypass=true;}
            transferred=false;kickSwapQueue();return;
        }
        if(status==0) {
            if(!bootLogoDone)maybeUnsquashBootLogoMapping();
            native_legacy_transfer_observed(kIOReturnSuccess,request,gpuLength);
            if(needBootFlip){scheduleBootLatch(request,gTb376fcDpuScaler.plan.enabled);return;}
            finishTransfer(request,true);return;
        }
        native_legacy_gpu_fallback_observed(status);
        transferred=false;gpuBypass=true;kickSwapQueue();
    }
    // Hands the pending head to the unchanged family's completion. Leaves transferred alone: the callers decide when the next frame may go.
    bool retireSwap(const OriginalLegacySwapRequest *request,bool force) {
        unsigned retire=0,cpuPresent=0;
        PE_parse_boot_argn("offline-legacy-retire",&retire,sizeof(retire));
        PE_parse_boot_argn("offline-legacy-cpu-present",&cpuPresent,sizeof(cpuPresent));
        if(!(retire==1 || cpuPresent==1 || force))return false;
        if(!activateOnlyPendingSwap(request))return false;
        stat(11);note(6,-1,request);
        removeValidated(request);
        IOMobileFramebufferLegacy::completeCurrentSwap();
#if !(defined(NATIVE_LEGACY_MACOS) && NATIVE_LEGACY_MACOS)
        drainReadySwapInfoRingLocked();
#endif
        native_legacy_retirement_observed(this);
        return true;
    }
    // Separately gated retirement after a real scanout store, shared by copied and blank frames.
    void finishTransfer(const OriginalLegacySwapRequest *request,bool force=false) {
        // Only after the real copy and store barrier: select the actual pending head and let the unchanged family release it and wake
        // waiters. This reports memory scanout completion, not a panel vblank or hardware fence.
        if(!retireSwap(request,force))return;
        // The unchanged family has retired this generation and released its current reference. Permit the next independently validated
        // single pending frame. Keep the latch set while completion can reenter this method, and whenever retirement remains disabled.
        transferred=false;
        kickSwapQueue();
    }
#if defined(NATIVE_LEGACY_CANCEL_SWAPS) && NATIVE_LEGACY_CANCEL_SWAPS
    // swap_wait_gated gives up on a swap that has not completed in 5 s ("CommandWake didn't happen even after 5 seconds ... cancelling
    // swaps") and calls this first, then cancels its own queue. Forget the swaps this class tracks: a GPU copy that ends later finds no
    // request (finishGpuSwap), a request the family cancelled is no longer its queue's head, so nothing completes twice and the next
    // frame is not held behind the cancelled one. The family only logs the result; the slot used to be a guard that panicked.
    bool cancelSwapsAfterTimeout() override {
        native_legacy_swap_timeouts=native_legacy_swap_timeouts+1;
        __atomic_store_n(&gTb376fcFenceWaitArmed,0u,__ATOMIC_RELEASE);
        if(fenceTimer)fenceTimer->cancelTimeout();
        if(latchTimer)latchTimer->cancelTimeout();
        tb376fcResetSwapInfoState();
        const bool needRestoreNative=tb376fc_dpu_scaler_needs_program(&gTb376fcDpuScaler,false);
        if(directOn && (!directBoot || needRestoreNative)) {
            if(isPanelHardwareAwake()) {
                directToBoot();
                releasePendingScanoutSurface();
                releaseShownScanoutSurface();
                shownSlot=-1;
                gDirectDeferredBootFlip=false;
            } else {
                // Panel/DPU is asleep: keep live-scanning slot & surface refs pinned until wake
                // flips back to kBootIova, preventing directSlot() from unmapping active DMA PTEs.
                gDirectDeferredBootFlip=true;
            }
        } else {
            releasePendingScanoutSurface();
            releaseShownScanoutSurface();
            shownSlot=-1;
            gDirectDeferredBootFlip=false;
        }
        earlyFenceActive=false;earlyFenceSlot=-1;earlyFenceSince=0;lastFrameGpuWaitUs=0;emaGpuWaitUs=0;lastFenceOutstanding=0;lastThrottledReq=nullptr;
        tb376fcDispSwapFenceReset(&gDispFenceState);tb376fcDispSwapFenceReset(&gDispEarlyFenceState);
        gDispPendingFlipSwapId=0u;gDispPendingFlipSurfId=0u;gDispPendingFlipFence=0u;
        gDispEarlyFenceSwapId=0u;gDispEarlyFenceSurfId=0u;
        latchPending=false;latchRetired=false;latchRequest=nullptr;pendingSlot=-1;
        tb376fc_a825_set_dpu_latch_pending(false,0ull);
        fenceFor=nullptr;fenceTarget=0;fenceSince=0;fenceCaptured=false;fenceSlow=false;traceGpuComplete=false;
        for(unsigned i=0;i<8;++i){validated[i]=nullptr;validatedFence[i]=0;validatedFenceKnown[i]=false;}
        gpuRequest=nullptr;gpuRetired=false;gpuNeedsBootFlip=false;transferred=false;
#if defined(NATIVE_LEGACY_MACOS) && NATIVE_LEGACY_MACOS
        // macOS names this slot are_timings_enabled: disp_has_no_clients_gated reprograms the display with a dummy swap when it is
        // true. The virtual-machine display answers false, as a display with no timing generator does.
        return false;
#else
        return true;
#endif
    }
#endif
#if defined(NATIVE_LEGACY_MACOS) && NATIVE_LEGACY_MACOS
    // macOS: the family calls this slot (notify_swap_done_gated) as the current swap completes. Its swap info goes to the clients
    // that asked for it (swap_info_notify_dispatch_gated, which calls doSwapInfoNotify per request) unless notifications are held,
    // then the held ones go first. Layout and words as the virtual-machine display fills them: swap ID, then the family's swap time,
    // 0, and the swap's two completion words.
    struct SwapInfo {uint32_t swapID,pad;uint64_t words[5];};
    static_assert(sizeof(SwapInfo)==48,"IOMobileFramebufferLegacy::SwapInfoBlob");
    static constexpr unsigned kSwapInfoRing=6;
    SwapInfo swapInfo[kSwapInfoRing];   // no initializers: IOKit objects are allocated zeroed (see validatedAt)
    unsigned swapInfoRead,swapInfoWrite;
    IOReturn collectCompletionReports(uint32_t swapID,void *,uint32_t *,uint32_t) override {
        auto self=reinterpret_cast<unsigned char *>(this);
        const unsigned char *swap=nullptr;memcpy(&swap,self+kLegacyCurrentSwap,sizeof(swap));
        uint32_t dropped=0;
        if(swap)memcpy(&dropped,swap+kRequestDropReasons,4);
        if(!swap || dropped)return kIOReturnUnsupported;
        SwapInfo &info=swapInfo[swapInfoWrite];
        info={};info.swapID=swapID;
        memcpy(&info.words[0],self+kLegacySwapInfoTime,8);
        memcpy(&info.words[2],swap+kRequestSwapInfoA,8);
        uint32_t second=0;memcpy(&second,swap+kRequestSwapInfoB,4);info.words[3]=second;
        uint16_t held=0;memcpy(&held,self+kLegacySwapInfoHeld,2);
        if(held){swapInfoWrite=(swapInfoWrite+1)%kSwapInfoRing;return kIOReturnSuccess;}
        for(;swapInfoRead!=swapInfoWrite;swapInfoRead=(swapInfoRead+1)%kSwapInfoRing)native_legacy_swap_info_dispatch(this,&swapInfo[swapInfoRead]);
        native_legacy_swap_info_dispatch(this,&info);
        return kIOReturnSuccess;
    }
    // The client's async result: the mask, the swap ID and each word the mask asks for (word 1 is the time since its previous
    // notification), as 64-bit values or, with mask bit 31, 32-bit halves; at most 12 values.
    IOReturn doSwapInfoNotify(void *request,const void *blob) override {
        auto r=static_cast<unsigned char *>(request);
        auto info=static_cast<const SwapInfo *>(blob);
        uint32_t mask=0;memcpy(&mask,r+kNotifyMask,4);
        uint64_t last=0;memcpy(&last,r+kNotifyLastTime,8);
        io_user_reference_t args[12]={mask,info->swapID};
        unsigned count=2;
        for(unsigned word=0;word<5;++word) {
            if(!(mask>>word&1))continue;
            const uint64_t value=word==1?info->words[0]-last:info->words[word];
            const unsigned need=mask>>31?2:1;
            if(count+need>12){IOLog("IOMFB Packer put: ran out of space\n");continue;}
            if(need==2){args[count++]=uint32_t(value);args[count++]=value>>32;}
            else args[count++]=value;
        }
        memcpy(r+kNotifyLastTime,&info->words[0],8);
        return nativeSendAsyncResult(reinterpret_cast<io_user_reference_t *>(r+kNotifyAsyncReference),kIOReturnSuccess,args,count,
                                     kIOUserNotifyOptionCanDrop);
    }
    // Swap info notifications (type 3) keep their word mask in the request; the display has no other notification type.
    IOReturn setNotifyTagMaskGated(uint32_t type,void *request,uint32_t mask) override {
        if(type!=3)return kIOReturnBadArgument;
        memcpy(static_cast<unsigned char *>(request)+kNotifyMask,&mask,4);return kIOReturnSuccess;
    }
    // No factory calibration, frame-info trace or CRC on a GOP scanout.
    IOReturn factoryPortal(void *,task_t) override {return kIOReturnUnsupported;}
    IOReturn executeFactoryConfigurations() override {return kIOReturnUnsupported;}
    IOReturn setFrameInfoNotificationState(void *,bool) override {return kIOReturnSuccess;}
    IOReturn notifyCrcReady(uint32_t) override {return kIOReturnSuccess;}
#else
    uint64_t effectiveFrameIntervalTicks() const {
        if(vsyncLockOn && hwPeriodTicks>0ull)return hwPeriodTicks;
        if(vsyncInterval>0ull)return vsyncInterval;
        uint64_t fallback=0ull;
        const unsigned hz=native_legacy_refresh_hz();
        nanoseconds_to_absolutetime(1000000000ull/((hz>=30u && hz<=240u)?hz:120u),&fallback);
        return fallback?fallback:160000ull;
    }
    uint64_t minFrameIntervalTicks() const {
        if(vsyncInterval>0ull)return vsyncInterval;
        uint64_t minTicks=0ull;
        nanoseconds_to_absolutetime(1000000000ull/120ull,&minTicks);
        return minTicks?minTicks:160000ull;
    }
    uint64_t computeAnchoredLatchAbs(bool haveHw,uint32_t latchedLine) const {
        return tb376fcDispComputeAnchoredLatchAbs(
            mach_absolute_time(),haveHw,hwLatchCalibrated,
            latchedLine,hwLatchLine,hwVtotal,
            effectiveFrameIntervalTicks(),gDispLastLatchAbs);
    }
    bool isSwapInfoHeldByFamily() const {
        uint32_t held=0u;
        memcpy(&held,reinterpret_cast<const unsigned char *>(this)+kLegacySwapInfoHeld24A446,4u);
        return held!=0u;
    }
    bool hasSwapInfoClients() const {
        const void *head=nullptr;
        memcpy(&head,reinterpret_cast<const unsigned char *>(this)+kLegacySwapInfoList24A446,sizeof(head));
        return head!=nullptr;
    }
    void noteSwapInfoFenceDoneLocked(uint32_t swapId,uint64_t fenceDoneAbs) {
        if(swapId==0u || fenceDoneAbs==0ull)return;
        for(uint32_t idx=gDispSwapInfoRead;idx!=gDispSwapInfoWrite;idx=(idx+1u)%kTb376fcSwapInfoRingCap) {
            Tb376fcSwapInfoBlob24A446 &rec=gDispSwapInfoRing[idx];
            if(rec.swapID==swapId && rec.awaitingLatch!=0u) {
                rec.lastFenceTime=tb376fcDispResolveSwapFenceAbs(rec.issuedTime,fenceDoneAbs,fenceDoneAbs);
            }
        }
    }
    void dropAwaitingSwapInfoLocked(uint32_t swapId) {
        if(swapId==0u)return;
        const uint64_t nowAbs=mach_absolute_time();
        for(uint32_t idx=gDispSwapInfoRead;idx!=gDispSwapInfoWrite;idx=(idx+1u)%kTb376fcSwapInfoRingCap) {
            Tb376fcSwapInfoBlob24A446 &rec=gDispSwapInfoRing[idx];
            if(rec.swapID==swapId && rec.awaitingLatch!=0u) {
                rec.presentationTime=nowAbs;
                rec.vblFrameTime=nowAbs;
                rec.lastFenceTime=tb376fcDispResolveSwapFenceAbs(rec.issuedTime,rec.lastFenceTime,nowAbs);
                rec.awaitingLatch=0u;
            }
        }
        drainReadySwapInfoRingLocked();
    }
    void drainReadySwapInfoRingLocked() {
        if(isSwapInfoHeldByFamily())return;
        while(gDispSwapInfoRead!=gDispSwapInfoWrite) {
            const Tb376fcSwapInfoBlob24A446 &rec=gDispSwapInfoRing[gDispSwapInfoRead];
            if(rec.awaitingLatch!=0u)break;
            if(hasSwapInfoClients()) {
                native_legacy_swap_info_dispatch(this,&rec);
            }
            gDispSwapInfoRead=(gDispSwapInfoRead+1u)%kTb376fcSwapInfoRingCap;
        }
    }
    void flushSwapInfoAtLatchLocked(uint32_t latchedSwapId,uint64_t latchAbs) {
        if(!tb376fcDispFrameInfoOn())return;
        for(uint32_t idx=gDispSwapInfoRead;idx!=gDispSwapInfoWrite;idx=(idx+1u)%kTb376fcSwapInfoRingCap) {
            Tb376fcSwapInfoBlob24A446 &rec=gDispSwapInfoRing[idx];
            if(rec.awaitingLatch!=0u) {
                rec.presentationTime=latchAbs;
                rec.vblFrameTime=latchAbs;
                rec.lastFenceTime=tb376fcDispResolveSwapFenceAbs(
                    rec.issuedTime,
                    rec.lastFenceTime!=0ull?rec.lastFenceTime:gDispLastFenceDoneAbs,
                    latchAbs);
                rec.awaitingLatch=0u;
                if(rec.swapID==latchedSwapId)break;
            }
        }
        drainReadySwapInfoRingLocked();
    }
    bool finfoSupportIOSharedQueue() override {
        return false;
    }
    IOReturn setNotifyTagMaskGated(uint32_t type,void *request,uint32_t mask) override {
        ++gDispSetTagMaskCalls;
        gDispLastTagMask=mask;
        if(type!=3u || !request)return kIOReturnBadArgument;
        memcpy(static_cast<unsigned char *>(request)+kNotifyMask24A446,&mask,4u);
        return kIOReturnSuccess;
    }
    IOReturn setFrameInfoNotificationState(void *,bool) override {
        return kIOReturnSuccess;
    }
    IOReturn notifyCrcReady(uint32_t) override {
        return kIOReturnSuccess;
    }
    IOReturn collectCompletionReports(uint32_t swapID,void *,uint32_t *count,uint32_t) override {
        if(count)*count=0u;
        if(!tb376fcDispFrameInfoOn())return kIOReturnUnsupported;
        const unsigned char *selfBytes=reinterpret_cast<const unsigned char *>(this);
        const unsigned char *swap=nullptr;
        memcpy(&swap,selfBytes+kLegacyCurrentSwap24A446,sizeof(swap));
        uint32_t dropped=0u;
        if(swap)memcpy(&dropped,swap+kReqDropReasons24A446,4u);
        if(!swap || dropped!=0u)return kIOReturnUnsupported;
        const uint64_t nowAbs=mach_absolute_time();
        uint64_t issued=0ull,reqPres=0ull;
        memcpy(&issued,swap+kReqIssuedTime24A446,8u);
        memcpy(&reqPres,swap+kReqRequestedPres24A446,8u);
        if(issued==0ull)issued=nowAbs;
        const bool preFenceRetiring=(gDispEarlyIomfbSwapId==swapID && swapID!=0u);
        const bool inFlightLatch=
            (latchPending && gDispPendingIomfbSwapId==swapID) || preFenceRetiring;
        uint64_t presAbs=nowAbs;
        if(!inFlightLatch) {
            if(gDispLastLatchedIomfbSwapId==swapID && gDispLastLatchAbs!=0ull) {
                presAbs=gDispLastLatchAbs;
            } else if(gDispLastLatchAbs!=0ull && presAbs<=gDispLastLatchAbs) {
                presAbs=gDispLastLatchAbs+1ull;
            }
            if(presAbs>gDispLastLatchAbs)gDispLastLatchAbs=presAbs;
        }
        const uint64_t fenceAbs=preFenceRetiring
            ? 0ull
            : tb376fcDispResolveSwapFenceAbs(issued,gDispLastFenceDoneAbs,inFlightLatch?nowAbs:presAbs);
        const uint32_t nextWrite=(gDispSwapInfoWrite+1u)%kTb376fcSwapInfoRingCap;
        if(nextWrite==gDispSwapInfoRead) {
            // Ring full (e.g. SwapInfo held across >15 frames): drop oldest so ring never wedges.
            gDispSwapInfoRead=(gDispSwapInfoRead+1u)%kTb376fcSwapInfoRingCap;
        }
        Tb376fcSwapInfoBlob24A446 &rec=gDispSwapInfoRing[gDispSwapInfoWrite];
        rec.swapID=swapID;
        rec.awaitingLatch=inFlightLatch?1u:0u;
        rec.issuedTime=issued;
        rec.requestedPres=reqPres;
        rec.presentationTime=presAbs;
        rec.vblFrameTime=presAbs;
        rec.lastFenceTime=fenceAbs;
        rec.minFrameTime=minFrameIntervalTicks();
        rec.maxFrameTime=effectiveFrameIntervalTicks();
        gDispSwapInfoWrite=nextWrite;
        drainReadySwapInfoRingLocked();
        return kIOReturnSuccess;
    }
    IOReturn doSwapInfoNotify(void *request,const void *blob) override {
        if(!request || !blob)return kIOReturnBadArgument;
        auto *r=static_cast<unsigned char *>(request);
        const auto *info=static_cast<const Tb376fcSwapInfoBlob24A446 *>(blob);
        uint32_t rawMask=0u;
        uint64_t lastPres=0ull;
        memcpy(&rawMask,r+kNotifyMask24A446,4u);
        memcpy(&lastPres,r+kNotifyLastTime24A446,8u);
        const bool split32=((rawMask&0x80000000u)!=0u);
        const uint32_t tagBits=(rawMask&0x07ffffffu);
        io_user_reference_t args[16]={0,info->swapID};
        uint32_t sentBits=0u;
        uint32_t argc=2u;
        const unsigned need=split32?2u:1u;
        for(unsigned idx=0u;idx<27u;++idx) {
            if(((tagBits>>idx)&1u)==0u)continue;
            if(argc+need>16u)break;
            uint64_t val=0ull;
            switch(idx) {
                case 6u:  val=info->presentationTime; break;
                case 7u:  val=info->presentationTime-lastPres; break;
                case 8u:  val=info->requestedPres; break;
                case 9u:  val=info->issuedTime; break;
                case 11u: val=info->minFrameTime; break;
                case 12u: val=info->maxFrameTime; break;
                case 25u: val=info->vblFrameTime; break;
                case 26u: val=info->lastFenceTime; break;
                default:  val=0ull; break;
            }
            if(split32) {
                args[argc++]=static_cast<uint32_t>(val);
                args[argc++]=static_cast<uint32_t>(val>>32);
            } else {
                args[argc++]=val;
            }
            sentBits|=(1u<<idx);
        }
        args[0]=split32?(static_cast<uint64_t>(sentBits)|0x80000000ull):static_cast<uint64_t>(sentBits);
        memcpy(r+kNotifyLastTime24A446,&info->presentationTime,8u);
        ++gDispSwapInfoSent;
        return nativeSendAsyncResult64(
            reinterpret_cast<io_user_reference_t *>(r+kNotifyAsyncRef24A446),
            kIOReturnSuccess,args,argc,1u /* kIOUserNotifyOptionCanDrop */);
    }
#endif
#if defined(NATIVE_LEGACY_MACOS) && NATIVE_LEGACY_MACOS
    bool consoleReleased=false;
#endif
    bool validateSwap(const OriginalLegacySwapRequest *request) override {
        // Qualified original request fields are packed; use memcpy for each
        // access. Accept only one full-frame, untransformed, nonplanar BGRA
        // surface with real original backing memory. No generic capability
        // or success is supplied for other layer/format/geometry contracts.
        auto bytes=reinterpret_cast<const unsigned char *>(request);
        auto word=[&](unsigned offset){uint32_t value=0;memcpy(&value,bytes+offset,4);return value;};
        OSObject *surface=nullptr;unsigned reason=1;bool accepted=false;
        uint32_t layerTransform=0u;
        unsigned enabled=0;PE_parse_boot_argn("offline-legacy-validate",&enabled,sizeof(enabled));
        if(enabled==1 && logicalPM && primary && bootMapping && request) {
            reason=2;OSObject *surfaces[4]={};memcpy(surfaces,bytes+kRequestSurfaces,sizeof(surfaces));
            const uint32_t m0=word(kRequestMasks),m1=word(kRequestMasks+4),m2=word(kRequestMasks+8);
            const unsigned layer=native_legacy_single_layer_state(m0,m1,m2)?0U:(native_legacy_opaque_layer1_state(m0,m1,m2)?1U:4U);
            layerTransform=tb376fc_swap_req_decode_transform(
                word(tb376fc_swap_req_layer_transform_off(layer<2U?layer:0U)));
            surface=layer<2U?surfaces[layer]:surfaces[0];
            uint32_t width=0,height=0;getDisplayDimensions(&width,&height);
            const bool lowerOk=layer==0U?!surfaces[1]:(!surfaces[0] || surfaces[0]->metaCast("IOSurface")!=nullptr);
            if(layer<2U && surface && surface->metaCast("IOSurface") && lowerOk && !surfaces[2] && !surfaces[3]) {
                reason=3;bool rectangles=true;
                const unsigned rectOffsets[]={kRequestRect0+16U*layer,kRequestRect1+16U*layer};
                for(unsigned offset: rectOffsets) {
                    uint32_t rect[4]={};memcpy(rect,bytes+offset,sizeof(rect));
                    rectangles=rectangles && rect[0]==0 && rect[1]==0 && rect[2]==width && rect[3]==height;
                }
                bool options=true;for(unsigned offset=kRequestOptions;offset<=kRequestOptions+8;offset+=4)options=options && word(offset)==0;
                const bool transformOk=(tb376fc_swap_req_transform_allowed(layerTransform)!=0u);
                if(width && height && rectangles && options && transformOk && word(kRequestDims)==width && word(kRequestDims+4)==height) {
                    reason=4;
                    IOMemoryDescriptor *memory=native_legacy_surface_descriptor(surface);
                    // A surface larger than the display (rows or lines padded to the GPU's alignment) is accepted: only the visible rectangle,
                    // which the request's rectangles already name as the whole display, is copied.
                    const uint32_t format=native_legacy_surface_format(surface),planes=native_legacy_surface_planes(surface);
                    const uint64_t stride=native_legacy_surface_stride(surface),allocation=native_legacy_surface_allocation(surface);
                    bool layer1Opaque=true;
                    if(layer==1U) {
                        unsigned checkOpaque=0;PE_parse_boot_argn("offline-legacy-check-opaque",&checkOpaque,sizeof(checkOpaque));
                        if(checkOpaque==1) {
                            layer1Opaque=false;
                            if(format==0x42475241 && !planes && memory && memory->metaCast("IOMemoryDescriptor") &&
                               native_legacy_surface_bounds(width,height,stride,allocation,memory->getLength())) {
                                IOMemoryMap *view=memory->map(kIOMapAnywhere|kIOMapReadOnly|kIOMapCopybackCache);
                                if(view && view->getVirtualAddress() && view->getLength()>=allocation) {
                                    flush_dcache64((addr64_t)view->getVirtualAddress(),(unsigned)view->getLength(),false);
                                    layer1Opaque=native_legacy_opaque_bgra(reinterpret_cast<const void *>(view->getVirtualAddress()),
                                        view->getLength(),stride,width,height);
                                }
                                OSSafeReleaseNULL(view);
                            }
                        }
                    }
                    if(layer1Opaque && native_legacy_surface_width(surface)>=width && native_legacy_surface_height(surface)>=height &&
                       nativeScanoutFormat(format,planes) &&
                       memory && memory->metaCast("IOMemoryDescriptor") &&
                       native_legacy_surface_bounds(width,height,stride,allocation,memory->getLength())) {
                        reason=0;accepted=true;
                        countFormat(nativeHalf(format,planes)?2:format==0x26424741?1:0);
                    } else {
                        if(!nativeScanoutFormat(format,planes)) {countFormat(3);native_legacy_formats[4]=format;}
                        native_legacy_surface_rejected(native_legacy_surface_width(surface),native_legacy_surface_height(surface),
                            format,planes,stride,allocation,memory?memory->getLength():0);
                    }
                }
            }
        }
        if(!accepted && reason==2 && !surface && enabled==1) {
            // No surface in any slot and every updated layer disabled over black: present a blank screen.
            OSObject *none[4]={};memcpy(none,bytes+kRequestSurfaces,sizeof(none));
            uint32_t width=0,height=0;getDisplayDimensions(&width,&height);
            bool options=true;for(unsigned offset=kRequestOptions;offset<=kRequestOptions+8;offset+=4)options=options && word(offset)==0;
            if(!none[0] && !none[1] && !none[2] && !none[3] && width && height && options &&
               word(kRequestDims)==width && word(kRequestDims+4)==height && native_legacy_blank_state(word(kRequestMasks),word(kRequestMasks+4),word(kRequestMasks+8))) {
                reason=5;accepted=true;
            }
        }
        if(accepted){
            // The OS's compositor now owns the panel: the kernel console stops drawing into the framebuffer and stays on the serial
            // console, as IOFramebuffer does when the window server takes a Mac's display over. With vc-text=1 (text console on the
            // boot framebuffer), console lines kept landing over the compositor's frames (macOS run35).
#if defined(NATIVE_LEGACY_MACOS) && NATIVE_LEGACY_MACOS
            if(!consoleReleased){consoleReleased=true;PE_initialize_console(nullptr,kPEDisableScreen);}
#endif
            addValidated(request);stat(0);note(1,-1,request);const unsigned depth=validatedCount();if(depth>native_legacy_swapstat[15])native_legacy_swapstat[15]=depth;}
        else {
            removeValidated(request);
            if(isRotDiagOn() && request && rotDiagRejLogs<32u) {
                rotDiagRejLogs=rotDiagRejLogs+1u;
                uint32_t dw=0u,dh=0u;getDisplayDimensions(&dw,&dh);
                IOLog("[tb376fc-rot0] REJ#%u r=%u disp=%ux%u req=%ux%u m=%x/%x/%x tr=%u\n",
                      rotDiagRejLogs,reason,dw,dh,word(kRequestDims),word(kRequestDims+4),
                      word(kRequestMasks),word(kRequestMasks+4),word(kRequestMasks+8),
                      static_cast<unsigned>(layerTransform));
                tb376fc_otg_ring_log(2u,0x0au,18u,
                    ((reason&0xffu)<<24u)|((layerTransform&0xfu)<<20u)|(rotDiagRejLogs&0xfffffu),
                    ((word(kRequestDims)&0xffffu)<<16u)|(word(kRequestDims+4)&0xffffu),
                    word(kRequestMasks));
            }
        }
        if(tb376fcDispPerfTraceOn()) {
            uint32_t vf=0u,vln=0u;
            (void)readHwDpuCounters(&vf,&vln);
            uint32_t valFloor=0u;
            if(accepted)(void)lookupValidatedFence(request,&valFloor);
            const uint32_t swapId32=accepted?static_cast<uint32_t>(traceId(request)):0u;
            const uint32_t surfId32=tb376fcDispCompactSurfaceId(static_cast<uint64_t>(reinterpret_cast<uintptr_t>(surface)));
            tb376fcPerfTraceRecord(
                TB376FC_DISP_PERF_EVT_VALIDATE,0u,
                tb376fcDispPackValidateFlags(tb376fcDispCurCpuId(),accepted,validatedCount(),reason),
                swapId32,valFloor,
                tb376fcDispPackValidateAux(surfId32,vf,vln));
        }
        native_legacy_swap_validation_observed(accepted,reason,request,surface);return accepted;
    }
    // The original slot-188 caller passes a uint32_t output and consumes an
    // IOReturn. Its implementation assumes an AppleARMIODevice provider.
    // Query our actual generic provider instead; GOP supplies no dot pitch.
    IOReturn getDotPitch(uint32_t *pitch) override {
        if(!pitch)return kIOReturnBadArgument;
        *pitch=0;IOService *provider=getProvider();if(!provider)return kIOReturnNotReady;
        OSObject *property=provider->getProperty("dot-pitch");
        if(!property)return kIOReturnNotFound;
        OSData *data=OSDynamicCast(OSData,property);
        if(!data || data->getLength()!=sizeof(*pitch))return kIOReturnBadArgument;
        memcpy(pitch,data->getBytesNoCopy(),sizeof(*pitch));return kIOReturnSuccess;
    }
    // Selector 74 enumerates FrameInfo keys supported by doSwapInfoNotify when
    // tb376fc-disp-sync FrameInfo feedback is enabled.
    IOReturn supportedFrameInfo(uint32_t idx,uint32_t *count,char *key,uint32_t *useSharedQueue) override {
        ++gDispFinfoSupportedCalls;
        if(!count || !key || !useSharedQueue)return kIOReturnBadArgument;
        bzero(key,64);
        *useSharedQueue=0u;
        if(!tb376fcDispFrameInfoOn()){*count=0u;return kIOReturnUnsupported;}
        *count=27u;
        if(idx>=27u)return kIOReturnBadArgument;
        const char *src=kTb376fcFrameInfoKeys24A446[idx];
        for(unsigned i=0u;i<63u && src[i]!='\0';++i)key[i]=src[i];
        return kIOReturnSuccess;
    }
    IOReturn newUserClient(task_t task,void *security,UInt32 type,IOUserClient **client) override {
        native_legacy_client_enter(task,type);
        IOReturn status=IOMobileFramebufferLegacy::newUserClient(task,security,type,client);
        native_legacy_client_observed(status,status==kIOReturnSuccess && client?*client:nullptr);
        if(status==kIOReturnSuccess) {
            __atomic_add_fetch(&tb376fc_nld_client_opens,1u,__ATOMIC_RELAXED);
            __atomic_store_n(&gTb376fcClientOpenedSinceSleep,1u,__ATOMIC_RELEASE);
            if(tb376fc_bl_on_display_client_open) {
                tb376fc_bl_on_display_client_open();
            }
        }
        return status;
    }
    bool startHardware() override {
        unsigned enabled=0;
        PE_parse_boot_argn("offline-legacy-gop",&enabled,sizeof(enabled));
        if(enabled!=1)return false;
        // Early boot handoff: ensure early DPU scanout relocation (0x9e0000000, 3504x2190) has already
        // run before mapping bootMapping when tb376fc-dpu-relocate=1 is set.
        unsigned doReloc=0u;
        if(PE_parse_boot_argn("tb376fc-dpu-relocate",&doReloc,sizeof(doReloc)) && doReloc==1u &&
           tb376fc_dpu_display_start &&
           (!&tb376fc_dpu_relocate_status || tb376fc_dpu_relocate_status!=0)) {
            (void)tb376fc_dpu_display_start();
        }
        PE_Video video={};IOService *provider=getProvider();
        if(!provider || tb376fcNldCurrentConsole(&video) || !video.v_baseAddr ||
           !video.v_width || !video.v_height || video.v_depth!=32 || video.v_rotate ||
           video.v_width>16384 || video.v_height>16384 || video.v_rowBytes<video.v_width*4 ||
           video.v_rowBytes>UINT64_MAX/video.v_height)return false;
        unsigned fbInhibit=0;PE_parse_boot_argn("fb-inhibit",&fbInhibit,sizeof(fbInhibit));
        IOMemoryMap *mapping=provider->mapDeviceMemoryWithIndex(0,fbInhibit?kIOMapInhibitCache:kIOMapWriteCombineCache);
        printf("tb376fc-fb: map mode=%s\n",fbInhibit?"inhibit":"write-combine");
        if(!mapping)return false;
        bool valid=mapping->getVirtualAddress() && mapping->getPhysicalAddress()==video.v_baseAddr &&
                   mapping->getLength()==video.v_rowBytes*video.v_height;
        if(valid) {
            const uint32_t physW=static_cast<uint32_t>(video.v_width);
            const uint32_t physH=static_cast<uint32_t>(video.v_height);
            unsigned forcePrimary=0;
            PE_parse_boot_argn("offline-legacy-force-primary",&forcePrimary,sizeof(forcePrimary));
            const bool isPrimary=(video.v_display==1) || (forcePrimary==1);
            unsigned scaleArg=0u,scanoutArg=0u;
            (void)PE_parse_boot_argn("tb376fc-dpu-scale",&scaleArg,sizeof(scaleArg));
            (void)PE_parse_boot_argn("dpu-scanout",&scanoutArg,sizeof(scanoutArg));
            const bool relocReady=(&tb376fc_dpu_relocate_status && tb376fc_dpu_relocate_status==0 &&
                                   &tb376fc_dpu_relocated_iova && tb376fc_dpu_relocated_iova==0x80000000u);
            const bool scalePlanned=tb376fc_dpu_scaler_state_init(
                &gTb376fcDpuScaler,scaleArg,scanoutArg,isPrimary && relocReady,physW,physH);
            const uint32_t logicalW=scalePlanned?gTb376fcDpuScaler.plan.src_w:physW;
            const uint32_t logicalH=scalePlanned?gTb376fcDpuScaler.plan.src_h:physH;
            if(scaleArg!=0u) {
                IOLog("[tb376fc-dpu-scale] plan req=%u active=%u logical=%ux%u phys=%ux%u scanout=%u pri=%u reloc=%u\n",
                      scaleArg,scalePlanned?1u:0u,logicalW,logicalH,physW,physH,
                      scanoutArg,isPrimary?1u:0u,relocReady?1u:0u);
            }
            installBootDimensions(logicalW,logicalH);
            uint32_t width=0,height=0;getDisplayDimensions(&width,&height);
            valid=(width==logicalW && height==logicalH);
            if(valid) {
                OSSafeReleaseNULL(bootMapping);bootMapping=mapping;mapping=nullptr;primary=isPrimary;
                if(primary) {
                    // Early boot handoff: immediately silence XNU framebuffer text console (preserving
                    // 100% of USB debuglog in tb376fc_usb_dbg_write) and zero relocated 0x9e0000000
                    // (3504x2190) to opaque black 0xff000000 before ProgressUI renders Apple Logo.
                    initialize_screen(nullptr,kPEDisableScreen);
                    initialize_screen(nullptr,kPEReleaseScreen);
                    tb376fcRunPrecleanProbe(
                        reinterpret_cast<const volatile void *>(bootMapping->getVirtualAddress()),
                        static_cast<uint64_t>(bootMapping->getPhysicalAddress()),
                        static_cast<uint64_t>(bootMapping->getLength()),
                        static_cast<uint64_t>(video.v_rowBytes),
                        physW,physH);
                    const bool blackOk=tb376fcDispFillOpaqueBlack(
                        reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),
                        static_cast<uint64_t>(bootMapping->getPhysicalAddress()),
                        static_cast<uint64_t>(bootMapping->getLength()),
                        static_cast<uint64_t>(video.v_rowBytes),
                        physW,physH);
                    tb376fc_boot_clean_ok=blackOk?1u:0u;
                    IOLog("[tb376fc-boot-clean] pa=0x%llx %ux%u black_ok=%u console_disabled=1\n",
                          static_cast<unsigned long long>(bootMapping->getPhysicalAddress()),
                          physW,physH,blackOk?1u:0u);
                }
                valid=native_legacy_gop_mapping_observed(this,bootMapping,physW,physH);
#if defined(NATIVE_LEGACY_DEFAULT_SURFACE) && NATIVE_LEGACY_DEFAULT_SURFACE
                // The family calls its void slot 316 after startHardware. Our backend supplies the client's default surface.
                if(valid)valid=installDefaultSurface(width,height);
#endif
#if defined(NATIVE_LEGACY_MACOS) && NATIVE_LEGACY_MACOS
                if(valid && !publishDisplayAttributes(width,height))IOLog("NativeLegacyDisplay: display attributes not published\n");
                if(valid)publishDisplayContainer(width,height);
                // The panel is always connected: reported plugged in, as Apple's virtual-machine display does in start_hardware. While the
                // state stays unplugged, WindowServer keeps this display disabled and composites a virtual main display (macOS-DroidVM).
                if(valid)native_legacy_hotplug_notify(this,1);
#endif
            }
            if(!valid && scalePlanned) {
                tb376fc_dpu_scaler_disable(&gTb376fcDpuScaler);
            }
        }
        OSSafeReleaseNULL(mapping);return valid;
    }
#if defined(NATIVE_LEGACY_MACOS) && NATIVE_LEGACY_MACOS
    static bool putNumber(OSDictionary *d,const char *key,uint64_t value,unsigned bits=32) {
        OSNumber *n=OSNumber::withNumber(value,bits);bool ok=n && d->setObject(key,n);OSSafeReleaseNULL(n);return ok;
    }
    static bool putString(OSDictionary *d,const char *key,const char *value) {
        OSString *v=OSString::withCString(value);bool ok=v && d->setObject(key,v);OSSafeReleaseNULL(v);return ok;
    }
    static OSDictionary *point(uint32_t x,uint32_t y) {
        OSDictionary *d=OSDictionary::withCapacity(3);
        if(d && (!putNumber(d,"X",x) || !putNumber(d,"Y",y)))OSSafeReleaseNULL(d);
        return d;
    }
    static bool putPoint(OSDictionary *d,const char *key,uint32_t x,uint32_t y) {
        OSDictionary *v=point(x,y);bool ok=v && d->setObject(key,v);OSSafeReleaseNULL(v);return ok;
    }
    // The display as macOS reads it: one timing element and one color element, the display attributes, the transport and the
    // source and scaling limits, as the virtual-machine display (AppleParavirtDisplay) publishes them for its single mode.
    // What is measured: the active size is the GOP mode this backend scans out, the refresh rate is the rate of its own refresh
    // tick (vsync=, 60 by default). What is derived: the blanking, from the CVT reduced-blanking rule for that size (a GOP display
    // has no timing generator), and the pixel clock from it. The color element is 8-bit RGB SDR with sRGB chromaticities. The
    // physical size comes only from the provider's dot pitch; without one it is left out, as no panel size is known here.
    bool publishDisplayAttributes(uint32_t width,uint32_t height) {
        unsigned hz=native_legacy_refresh_hz();if(!hz || hz>240)hz=60;
        uint8_t timingData[80]={};
        uint32_t hTotal=width+160,vTotal=height+23;
        auto word=[&](unsigned offset,uint32_t value){memcpy(timingData+offset,&value,4);};
        word(4,hTotal);word(8,width);word(12,32);word(16,80);word(20,48);word(28,1);
        word(36,vTotal);word(40,height);word(44,6);word(48,14);word(52,3);word(56,hz<<16);
        word(68,(uint32_t)((uint64_t)hTotal*vTotal*hz));
        OSObject *timing=native_legacy_ioav_timing(timingData,2,4);
        OSObject *color=native_legacy_ioav_color(2,8,0,0,0,16,false,nullptr,nullptr,nullptr,nullptr);
        OSDictionary *attributes=OSDictionary::withCapacity(16),*product=OSDictionary::withCapacity(8),*chromaticity=OSDictionary::withCapacity(3);
        OSDictionary *white=point(20493,21561),*transport=OSDictionary::withCapacity(2),*source=OSDictionary::withCapacity(5),*scaling=OSDictionary::withCapacity(2);
        OSArray *colors=OSArray::withCapacity(1),*timings=OSArray::withCapacity(1),*timingColors=OSArray::withCapacity(1);
        bool done=false;
        do {
            if(!timing || !color || !attributes || !product || !chromaticity || !white || !transport || !source || !scaling ||
               !colors || !timings || !timingColors)break;
            auto ident=[](OSObject *element,uint64_t id){
                auto base=reinterpret_cast<uint8_t *>(element);uint32_t score=(uint32_t)id;
                memcpy(base+kIOAVElementID,&id,8);memcpy(base+kIOAVElementScore,&score,4);
            };
            ident(color,kDisplayColorID);ident(timing,kDisplayTimingID);
            if(!colors->setObject(color) || !timingColors->setObject(color) || !timings->setObject(timing))break;
            native_legacy_ioav_timing_colors(timing,timingColors);
            if(!putString(product,"ManufacturerID","UNX") || !putNumber(product,"ProductID",0) || !putNumber(product,"SerialNumber",0) ||
               !putString(product,"ProductName","UniXNU Display"))break;
            if(!putPoint(chromaticity,"Red",41943,21627) || !putPoint(chromaticity,"Green",19661,39322) ||
               !putPoint(chromaticity,"Blue",9830,3932) || !putNumber(white,"Gamma",144179))break;
            if(!attributes->setObject("SupportsPQEOTF",kOSBooleanFalse) || !attributes->setObject("ProductAttributes",product) ||
               !attributes->setObject("Chromaticity",chromaticity) || !attributes->setObject("DefaultColorSpaceIsSRGB",kOSBooleanFalse) ||
               !attributes->setObject("DefaultWhitePoint",white) || !attributes->setObject("SupportsStandby",kOSBooleanTrue) ||
               !putNumber(attributes,"ContinuousFrequencySupport",3) ||
               !putNumber(attributes,"NativeFormatHorizontalPixels",width) || !putNumber(attributes,"NativeFormatVerticalPixels",height) ||
               !putNumber(attributes,"PreciseAspectRatio",((uint64_t)width<<16)/height))break;
            uint32_t pitch=0;
            if(getDotPitch(&pitch)==kIOReturnSuccess && pitch) {
                // Dot pitch in dots per inch; image size in centimetres.
                if(!putNumber(attributes,"MaxHorizontalImageSize",(width*254ULL/pitch+50)/100) ||
                   !putNumber(attributes,"MaxVerticalImageSize",(height*254ULL/pitch+50)/100))break;
            }
            if(!putString(transport,"Upstream","Other") || !putString(transport,"Downstream","Other"))break;
            if(!putNumber(source,"MaxSrcBufferWidth",16384) || !putNumber(source,"MaxSrcBufferHeight",16384) ||
               !putNumber(source,"MaxSrcRectWidth",8192) || !putNumber(source,"MaxSrcRectTotal",0) ||
               !putNumber(source,"IOMFBMaxCompressedSizeInBytes",0))break;
            if(!putNumber(scaling,"RGBLayer_MinScaleFraction",4) || !putNumber(scaling,"RGBLayer_MaxScale",4))break;
            done=setProperty("DisplayAttributes",attributes) && setProperty("Transport",transport) && setProperty("ColorElements",colors) &&
                 setProperty("TimingElements",timings) && setProperty("IOMFBMaxSrcPixels",source) && setProperty("IOMFBScalingLimits",scaling);
        } while(false);
        OSSafeReleaseNULL(attributes);OSSafeReleaseNULL(product);OSSafeReleaseNULL(chromaticity);OSSafeReleaseNULL(white);
        OSSafeReleaseNULL(transport);OSSafeReleaseNULL(source);OSSafeReleaseNULL(scaling);OSSafeReleaseNULL(colors);
        OSSafeReleaseNULL(timings);OSSafeReleaseNULL(timingColors);OSSafeReleaseNULL(color);OSSafeReleaseNULL(timing);
        return done;
    }
    // The display's container identifier, as macOS ties a touch screen to its display: WindowServer (WSHIDDisplayEventListener) takes
    // a digitizer's kUSBContainerID string as a UUID and finds the display whose CoreDisplay container ID equals it
    // (CGXDisplayDeviceWithContainerID). CoreDisplay reads that ID (IODisplayCreateInfoDictionary, "ContainerID") from the IODisplayEDID of
    // the first IODisplay at or below the display's service: the Container ID data block (tag 0x29, revision 0, 16 bytes) of a
    // DisplayID extension (tag 0x70). So a display object of the original IOGraphicsFamily class, never started or registered (no
    // IOGraphics display behavior), sits below this framebuffer with a 256-byte EDID: a base block describing the scanned-out mode
    // (the same derived timing as the timing element) and that extension. The touch screen (ShengHidInput) publishes the same UUID.
    static void containerID(uint8_t uuid[16]) {
        // FNV-1a of /chosen/unique-chip-id, then of the label; name-based (version 5 bits), RFC 4122 variant. The touch device makes it the
        // same way (NativeHidInput.cpp); without a chip id both use the label alone.
        uint64_t seed=0;
        if(IORegistryEntry *chosen=IORegistryEntry::fromPath("/chosen",gIODTPlane)) {
            OSData *id=OSDynamicCast(OSData,chosen->getProperty("unique-chip-id"));
            if(id && id->getLength()>=sizeof(seed))memcpy(&seed,id->getBytesNoCopy(),sizeof(seed));
            chosen->release();
        }
        static const char label[]="builtin-display-container";
        uint64_t h=0xcbf29ce484222325ull;
        for(unsigned i=0;i<8;++i)h=(h^((seed>>(8*i))&0xff))*0x100000001b3ull;
        for(unsigned half=0;half<2;++half) {
            for(const char *c=label;*c;++c)h=(h^(uint8_t)*c)*0x100000001b3ull;
            h=(h^half)*0x100000001b3ull;
            for(unsigned i=0;i<8;++i)uuid[half*8+i]=(uint8_t)(h>>(8*i));
        }
        uuid[6]=(uint8_t)((uuid[6]&0x0f)|0x50);uuid[8]=(uint8_t)((uuid[8]&0x3f)|0x80);
    }
    void publishDisplayContainer(uint32_t width,uint32_t height) {
        uint8_t edid[256]={};
        static const uint8_t header[8]={0x00,0xff,0xff,0xff,0xff,0xff,0xff,0x00};
        memcpy(edid,header,8);
        edid[8]=0x55;edid[9]=0xd8;            // manufacturer "UNX", as the display attributes' ManufacturerID
        edid[10]=0x01;                         // product 1
        edid[17]=2026-1990;edid[18]=1;edid[19]=4;   // EDID 1.4
        edid[20]=0xa0;                         // digital, 8 bits per color
        uint32_t pitch=0;
        uint32_t widthMm=0,heightMm=0;
        if(getDotPitch(&pitch)==kIOReturnSuccess && pitch){widthMm=(uint32_t)(width*254ULL/pitch/10);heightMm=(uint32_t)(height*254ULL/pitch/10);}
        edid[21]=(uint8_t)((widthMm+5)/10>255?255:(widthMm+5)/10);edid[22]=(uint8_t)((heightMm+5)/10>255?255:(heightMm+5)/10);
        edid[23]=120;                          // gamma 2.2
        edid[24]=0x02;                         // RGB 4:4:4; the preferred timing is the native mode
        static const uint8_t srgb[10]={0xee,0x91,0xa3,0x54,0x4c,0x99,0x26,0x0f,0x50,0x54};
        memcpy(edid+25,srgb,10);
        for(unsigned i=38;i<54;++i)edid[i]=0x01;   // no standard timings
        // Detailed timing: the derived reduced-blanking timing of publishDisplayAttributes (blanking 160 x 23, sync 32 x 6, front 48 x 3).
        unsigned hz=native_legacy_refresh_hz();if(!hz || hz>240)hz=60;
        const uint32_t hBlank=160,vBlank=23,hFront=48,hSync=32,vFront=3,vSync=6;
        uint64_t clock=(uint64_t)(width+hBlank)*(height+vBlank)*hz/10000;if(clock>0xffff)clock=0xffff;
        uint8_t *d=edid+54;
        d[0]=(uint8_t)clock;d[1]=(uint8_t)(clock>>8);
        d[2]=(uint8_t)width;d[3]=(uint8_t)hBlank;d[4]=(uint8_t)(((width>>8)&0xf)<<4|((hBlank>>8)&0xf));
        d[5]=(uint8_t)height;d[6]=(uint8_t)vBlank;d[7]=(uint8_t)(((height>>8)&0xf)<<4|((vBlank>>8)&0xf));
        d[8]=(uint8_t)hFront;d[9]=(uint8_t)hSync;d[10]=(uint8_t)((vFront&0xf)<<4|(vSync&0xf));d[11]=0;
        d[12]=(uint8_t)widthMm;d[13]=(uint8_t)heightMm;d[14]=(uint8_t)(((widthMm>>8)&0xf)<<4|((heightMm>>8)&0xf));
        d[17]=0x1a;                            // digital separate sync, h- v+ (CVT reduced blanking)
        static const uint8_t name[18]={0,0,0,0xfc,0,'U','n','i','X','N','U','\n',' ',' ',' ',' ',' ',' '};
        memcpy(edid+72,name,18);
        for(unsigned at=90;at<126;at+=18)edid[at+3]=0x10;   // dummy descriptors
        edid[126]=1;
        uint8_t *x=edid+128;
        x[0]=0x70;x[1]=0x20;x[2]=19;x[3]=0;x[4]=0;   // DisplayID 2.0 section: 19 bytes of data blocks
        x[5]=0x29;x[6]=0;x[7]=16;containerID(x+8);
        unsigned sum=0;for(unsigned i=1;i<24;++i)sum+=x[i];x[24]=(uint8_t)(0x100-(sum&0xff));
        for(unsigned block=0;block<2;++block) {
            unsigned total=0;for(unsigned i=0;i<127;++i)total+=edid[block*128+i];edid[block*128+127]=(uint8_t)(0x100-(total&0xff));
        }
        // The display's UUID, read by QuartzCore's IOMFB display (IOMobileFramebufferCopyProperty "IOMFBUUID", a string) before it makes
        // one up. WindowServer ties a touch screen to the display whose UUID is the digitizer's "displayUUID" property
        // (WSHIDDisplayEventListener::handle_digitizer_added; macOS run41: "no usable displayUUID property; treating as no digitizer
        // added"), so the framebuffer gives the one the touch device publishes: the container UUID.
        {
            uint8_t u[16];containerID(u);char text[37];
            snprintf(text,sizeof(text),"%02X%02X%02X%02X-%02X%02X-%02X%02X-%02X%02X-%02X%02X%02X%02X%02X%02X",u[0],u[1],u[2],u[3],u[4],u[5],u[6],u[7],
                     u[8],u[9],u[10],u[11],u[12],u[13],u[14],u[15]);
            setProperty("IOMFBUUID",text);
        }
        OSData *data=OSData::withBytes(edid,sizeof(edid));
        if(!data)return;
        setProperty("NativeDisplayEDID",data);   // kept for the worker below, which attaches the display object
        data->release();
        retain();
        thread_t thread=nullptr;
        if(kernel_thread_start(attachDisplayObject,this,&thread)==KERN_SUCCESS)thread_deallocate(thread);
        else release();
    }
    // The IODisplay class is IOGraphicsFamily's, loaded here if nothing has loaded it yet (outside the framebuffer's start).
    static void attachDisplayObject(void *context,wait_result_t) {
        NativeLegacyDisplay *self=static_cast<NativeLegacyDisplay *>(context);
        const OSReturn loaded=OSKextLoadKextWithIdentifier("com.apple.iokit.IOGraphicsFamily");
        OSObject *object=(loaded==kOSReturnSuccess || loaded==kOSKextReturnStartStopError)?OSMetaClass::allocClassWithName("IODisplay"):nullptr;
        IOService *display=OSDynamicCast(IOService,object);
        OSData *edid=OSDynamicCast(OSData,self->getProperty("NativeDisplayEDID"));
        bool attached=false;
        if(display && edid && display->init()) {
            const uint8_t *bytes=static_cast<const uint8_t *>(edid->getBytesNoCopy());
            display->setProperty("IODisplayEDID",edid);
            display->setProperty("DisplayVendorID",(unsigned long long)(bytes[8]<<8|bytes[9]),32);
            display->setProperty("DisplayProductID",(unsigned long long)(bytes[10]|bytes[11]<<8),32);
            display->setName("NativeDisplay");
            attached=display->attach(self);
        }
        IOLog("NativeLegacyDisplay: display object %s (kext %d)\n",attached?"attached":"not attached",(int)loaded);
        OSSafeReleaseNULL(object);
        self->release();
        thread_terminate(current_thread());
    }
    // Family slots whose IOMobileFramebufferLegacy code answers kIOReturnUnsupported and that macOS's display clients call to bring
    // the display up, implemented as the virtual-machine display does. The mode is the one color and timing element published
    // above; the active size stays the GOP mode the backend scans out.
    uint32_t colorRemapMode=6;   // what the family's get_color_remap_mode answers before any change
    IOReturn setDigitalOutMode(uint32_t colorID,uint32_t timingID) override {
        if(colorID!=kDisplayColorID || timingID!=kDisplayTimingID)return kIOReturnBadArgument;
        uint32_t width=0,height=0;getDisplayDimensions(&width,&height);
        setProperty("DisplayWidth",width,32);setProperty("DisplayHeight",height,32);setProperty("DPTimingModeId",timingID,32);
        return kIOReturnSuccess;
    }
    IOReturn setDisplayDevice(uint32_t) override {return kIOReturnSuccess;}
    // No gamma hardware: the scanout is the surface as given. The family's get_gamma_table keeps answering unsupported.
    IOReturn setGammaTable(void *) override {return kIOReturnSuccess;}
    IOReturn setColorRemapMode(uint32_t mode) override {colorRemapMode=mode;return kIOReturnSuccess;}
    IOReturn getColorRemapMode(uint32_t *mode) override {if(!mode)return kIOReturnBadArgument;*mode=colorRemapMode;return kIOReturnSuccess;}
    // No color matrix hardware either; the compositor's matrix is accepted, as the virtual-machine display accepts it.
    IOReturn swapSetColorMatrix(void *,uint32_t,uint32_t) override {return kIOReturnSuccess;}
#else
    // Stage 1: Native iPadOS 27 (24A446) PAC-verified color matrix slots -> SM8735 DPU DSPP_0+DSPP_1 PCC v6.0!
    // Slot 204 (div 0x8378), 205 (div 0x8901), 208 (div 0xa9af), 209 (div 0x8273).
    IOReturn getMatrix(uint32_t matrixType, void *outMat) override {
        return tb376fcDpuPccGetSlot(matrixType, outMat);
    }
    IOReturn setMatrix(uint32_t matrixType, const void *inMat) override {
        return tb376fcDpuPccSetSlot(matrixType, inMat, "setMat");
    }
    IOReturn setColorRemapMode(uint32_t mode) override {
        gDpuColorRemap = mode;
        return kIOReturnSuccess;
    }
    IOReturn getColorRemapMode(uint32_t *outMode) override {
        if (!outMode) return kIOReturnBadArgument;
        *outMode = gDpuColorRemap;
        return kIOReturnSuccess;
    }
#endif
#define LEAF(n) __attribute__((noreturn,noinline)) void opaque##n() override { native_legacy_backend_guard(n,this,__builtin_return_address(0)); }
    NATIVE_LEGACY_LEAVES(LEAF)
#undef LEAF
};
OSDefineMetaClassAndStructors(NativeLegacyDisplay,IOMobileFramebufferLegacy)
extern "C" void native_legacy_direct_snapshot(void) {
    NativeLegacyDisplay *disp = gDirectDisplay;
    if (!disp) return;
    if (IOWorkLoop *wl = disp->getWorkLoop()) {
        (void)wl->runAction([](OSObject *owner, void *, void *, void *, void *) -> IOReturn {
            static_cast<NativeLegacyDisplay *>(owner)->snapshot();
            return kIOReturnSuccess;
        }, disp);
    } else {
        disp->snapshot();
    }
}
extern "C" bool tb376fc_fbcap_init(void) {
    while (__atomic_exchange_n(&gFbCapInitBusy, 1u, __ATOMIC_ACQ_REL) != 0u) {
        IOSleep(1u);
    }
    uint8_t *newBuf = nullptr;
    uint32_t newCap = 0u;
    IOBufferMemoryDescriptor *newDesc = nullptr;
    IOMemoryMap *newMap = nullptr;
    if (__atomic_load_n(&gFbCapBuf, __ATOMIC_ACQUIRE) == nullptr) {
        // Tier 1: 128 MiB single contiguous VA via IOMallocAligned (kernel_map KMA_DATA_SHARED,
        // scattered physical pages, bypasses ARM64 kIOPageableMaxAllocSize=96 MiB in IOLib.cpp).
        void *aligned = IOMallocAligned(static_cast<vm_size_t>(kFbCapTargetBytes), 16384u);
        if (aligned) {
            newBuf = static_cast<uint8_t *>(aligned);
            newCap = kFbCapTargetBytes;
        } else {
            IOLog("[tb376fc-fbcap] WARN aligned 128MiB null; trying pageable\n");
            // Tier 2 & 3 fallback: 96 MiB (exact ARM64 kIOPageableMaxAllocSize) -> 64 MiB (7/7 proven).
            const uint32_t fallbackSizes[2] = { kFbCapFallback96Bytes, kFbCapFallback64Bytes };
            const IOOptionBits opts = static_cast<IOOptionBits>(kIODirectionInOut) |
                                      static_cast<IOOptionBits>(kIOMemoryPageable) |
                                      static_cast<IOOptionBits>(kIOMapDefaultCache);
            for (uint32_t fi = 0u; fi < 2u && !newBuf; ++fi) {
                const uint32_t tryBytes = fallbackSizes[fi];
                IOBufferMemoryDescriptor *d = IOBufferMemoryDescriptor::inTaskWithOptions(
                    nullptr, opts, static_cast<vm_size_t>(tryBytes), 4096u);
                if (!d) {
                    IOLog("[tb376fc-fbcap] WARN alloc %uB failed\n", tryBytes);
                    continue;
                }
                if (d->prepare() != kIOReturnSuccess) {
                    d->release();
                    IOLog("[tb376fc-fbcap] WARN prepare %uB failed\n", tryBytes);
                    continue;
                }
                IOMemoryMap *m = d->map(kIOMapAnywhere | kIOMapDefaultCache);
                if (!m || !m->getVirtualAddress()) {
                    OSSafeReleaseNULL(m);
                    (void)d->complete();
                    d->release();
                    IOLog("[tb376fc-fbcap] WARN map %uB failed\n", tryBytes);
                    continue;
                }
                newDesc = d;
                newMap = m;
                newBuf = reinterpret_cast<uint8_t *>(m->getVirtualAddress());
                newCap = tryBytes;
            }
            if (!newBuf) {
                IOLog("[tb376fc-fbcap] ERR alloc 128/96/64MiB failed\n");
                __atomic_store_n(&gFbCapInitBusy, 0u, __ATOMIC_RELEASE);
                return false;
            }
        }
    }
    struct FbCapInitArgs {
        uint8_t *buf;
        uint32_t cap;
        IOBufferMemoryDescriptor *desc;
        IOMemoryMap *map;
        uint32_t installedCap;
        bool precleanCopied;
        bool precleanSkipped;
        uint32_t precleanIdx;
        uint32_t precleanBytes;
        uint32_t precleanUs;
        uint32_t precleanW;
        uint32_t precleanH;
    } args = { newBuf, newCap, newDesc, newMap, 0u, false, false, 0u, 0u, 0u, 0u, 0u };
    auto commitAction = [](OSObject *, void *a0, void *, void *, void *) -> IOReturn {
        FbCapInitArgs *a = static_cast<FbCapInitArgs *>(a0);
        if (!gFbCapBuf && a->buf) {
            gFbCapDesc = a->desc;
            gFbCapMap = a->map;
            gFbCapCap = a->cap;
            __atomic_store_n(&gFbCapBuf, a->buf, __ATOMIC_RELEASE);
        }
        if (!gFbCapBuf) return kIOReturnNoMemory;
        if (&tb376fc_cache_ready != nullptr) {
            __atomic_store_n(&tb376fc_cache_ready, 0u, __ATOMIC_RELEASE);
        }
        gFbCapBuf[0] = 'F'; gFbCapBuf[1] = 'B'; gFbCapBuf[2] = 'C'; gFbCapBuf[3] = 'A';
        gFbCapBuf[4] = 'P'; gFbCapBuf[5] = '0'; gFbCapBuf[6] = '0'; gFbCapBuf[7] = '1';
        fbcapWriteLe32(gFbCapBuf + 8u, kFbCapStreamHdrBytes);
        fbcapWriteLe32(gFbCapBuf + 12u, 0u);
        gFbCapUsed = kFbCapStreamHdrBytes;
        gFbCapFrames = 0u;
        gFbCapArmFlip1 = 0u;
        gFbCapArmFlip2 = 0u;
        a->installedCap = gFbCapCap;
        if (__atomic_exchange_n(&gPrecleanReady, 0u, __ATOMIC_ACQ_REL) == 1u) {
            if (gPrecleanFrmPtr && gPrecleanFrmBytes > kFbCapFrameHdrBytes &&
                gPrecleanFrmBytes <= (gFbCapCap - gFbCapUsed)) {
                uint8_t * const dst = gFbCapBuf + gFbCapUsed;
                const uint8_t * const src = gPrecleanFrmPtr;
                for (uint32_t i = 0u; i < gPrecleanFrmBytes; ++i) {
                    dst[i] = src[i];
                }
                const uint32_t idx = gFbCapFrames;
                gFbCapUsed += gPrecleanFrmBytes;
                gFbCapFrames = idx + 1u;
                fbcapWriteLe32(gFbCapBuf + 8u, gFbCapUsed);
                fbcapWriteLe32(gFbCapBuf + 12u, gFbCapFrames);
                a->precleanCopied = true;
                a->precleanIdx = idx;
                a->precleanBytes = gPrecleanFrmBytes;
                a->precleanUs = gPrecleanCapUs;
                a->precleanW = gPrecleanCapW;
                a->precleanH = gPrecleanCapH;
            } else {
                a->precleanSkipped = true;
                a->precleanBytes = gPrecleanFrmBytes;
            }
            tb376fcFreePrecleanCapBuf();
        }
        return kIOReturnSuccess;
    };
    NativeLegacyDisplay *disp = gDirectDisplay;
    IOWorkLoop *wl = disp ? disp->getWorkLoop() : nullptr;
    IOReturn commitRc = kIOReturnSuccess;
    if (wl) {
        commitRc = wl->runAction(commitAction, disp, &args);
    } else {
        commitRc = commitAction(nullptr, &args, nullptr, nullptr, nullptr);
    }
    __atomic_store_n(&gFbCapInitBusy, 0u, __ATOMIC_RELEASE);
    if (commitRc != kIOReturnSuccess) {
        return false;
    }
    IOLog("[tb376fc-fbcap] INIT ok cap=%u\n", args.installedCap);
    tb376fcLogPrecleanFb(false);
    if (args.precleanCopied) {
        IOLog("[tb376fc-fbcap] cap #%u tag=%u slot=255 fl=0 bytes=%u us=%u (%ux%u)\n",
              args.precleanIdx, TB376FC_PRECLEAN_FBCAP_TAG, args.precleanBytes, args.precleanUs,
              args.precleanW, args.precleanH);
    } else if (args.precleanSkipped) {
        IOLog("[tb376fc-fbcap] WARN tag=%u preclean skipped (bytes=%u)\n",
              TB376FC_PRECLEAN_FBCAP_TAG, args.precleanBytes);
    }
    return true;
}
extern "C" void tb376fc_fbcap_arm_flips(uint32_t tag1, uint32_t dFlips1, uint32_t tag2, uint32_t dFlips2) {
    if (!gDirectDisplay) return;
    IOWorkLoop *wl = gDirectDisplay->getWorkLoop();
    if (!wl) return;
    struct ArmArgs { uint32_t t1, d1, t2, d2; } args = { tag1, dFlips1, tag2, dFlips2 };
    (void)wl->runAction([](OSObject *, void *a0, void *, void *, void *) -> IOReturn {
        const ArmArgs *a = static_cast<const ArmArgs *>(a0);
        const uint32_t base = native_legacy_direct[0];
        gFbCapArmTag1 = a->t1;
        gFbCapArmFlip1 = (a->d1 > 0u) ? (base + a->d1) : 0u;
        gFbCapArmTag2 = a->t2;
        gFbCapArmFlip2 = (a->d2 > 0u) ? (base + a->d2) : 0u;
        return kIOReturnSuccess;
    }, gDirectDisplay, &args);
}
extern "C" bool tb376fc_fbcap_capture_now(uint32_t tag) {
    if (!gDirectDisplay) return false;
    IOWorkLoop *wl = gDirectDisplay->getWorkLoop();
    if (!wl) return false;
    bool ok = false;
    (void)wl->runAction([](OSObject *owner, void *a0, void *a1, void *, void *) -> IOReturn {
        const uint32_t tg = *static_cast<const uint32_t *>(a0);
        *static_cast<bool *>(a1) = static_cast<NativeLegacyDisplay *>(owner)->captureShownSurfaceLocked(tg);
        return kIOReturnSuccess;
    }, gDirectDisplay, &tag, &ok);
    return ok;
}
extern "C" uint32_t tb376fc_fbcap_finalize(void) {
    if (!gDirectDisplay || !gFbCapBuf) return 0u;
    IOWorkLoop *wl = gDirectDisplay->getWorkLoop();
    uint32_t readyBytes = 0u;
    uint32_t readyFrames = 0u;
    if (wl) {
        (void)wl->runAction([](OSObject *, void *a0, void *a1, void *, void *) -> IOReturn {
            gFbCapArmFlip1 = 0u;
            gFbCapArmFlip2 = 0u;
            fbcapWriteLe32(gFbCapBuf + 8u, gFbCapUsed);
            fbcapWriteLe32(gFbCapBuf + 12u, gFbCapFrames);
            __asm__ volatile("dsb sy" ::: "memory");
            if (&tb376fc_cache_buf != nullptr) {
                __atomic_store_n(&tb376fc_cache_buf, gFbCapBuf, __ATOMIC_RELEASE);
            }
            if (&tb376fc_cache_ready != nullptr) {
                __atomic_store_n(&tb376fc_cache_ready, gFbCapUsed, __ATOMIC_RELEASE);
            }
            *static_cast<uint32_t *>(a0) = gFbCapUsed;
            *static_cast<uint32_t *>(a1) = gFbCapFrames;
            return kIOReturnSuccess;
        }, gDirectDisplay, &readyBytes, &readyFrames);
    }
    IOLog("[tb376fc-fbcap] READY frames=%u bytes=%u\n", readyFrames, readyBytes);
    return readyBytes;
}
namespace {
static IOLock *gFbCapSysctlLock = nullptr;
static uint32_t gFbCapSysctlReg = 0u;

static bool tb376fcFbCapSysctlAllowedKernel(void) {
    uint32_t fbcapArg = 0u;
    uint32_t e2eProbeArg = 0u;
    (void)PE_parse_boot_argn("tb376fc-fbcap", &fbcapArg, sizeof(fbcapArg));
    (void)PE_parse_boot_argn("tb376fc-e2e-probe", &e2eProbeArg, sizeof(e2eProbeArg));
    return tb376fcDispFbCapSysctlAllowed(fbcapArg, e2eProbeArg);
}

static int tb376fcFbCapSnapSysctl(
    struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req) {
    (void)oidp;
    (void)arg1;
    (void)arg2;
    if (!tb376fcFbCapSysctlAllowedKernel()) {
        return EPERM;
    }
    const int curFrames = static_cast<int>(__atomic_load_n(&gFbCapFrames, __ATOMIC_ACQUIRE));
    int newVal = curFrames;
    int changed = 0;
    const int err = sysctl_io_number(req, curFrames, sizeof(int), &newVal, &changed);
    if (err != 0 || changed == 0) {
        return err;
    }
    uint32_t tag = 0u;
    const uint32_t cmd = tb376fcDispFbCapSysctlDecodeCmd(static_cast<int32_t>(newVal), &tag);
    if (cmd == TB376FC_DISP_FBCAP_CMD_INVALID) {
        return EINVAL;
    }
    if (gFbCapSysctlLock != nullptr) {
        IOLockLock(gFbCapSysctlLock);
    }
    int rc = 0;
    if (cmd == TB376FC_DISP_FBCAP_CMD_INIT) {
        if (&tb376fc_cache_pull_busy != nullptr &&
            __atomic_load_n(&tb376fc_cache_pull_busy, __ATOMIC_ACQUIRE) != 0u) {
            rc = EBUSY;
        } else if (!tb376fc_fbcap_init()) {
            rc = ENOMEM;
        }
    } else if (cmd == TB376FC_DISP_FBCAP_CMD_CAPTURE) {
        if (!gFbCapBuf) {
            rc = ENODEV;
        } else if (!tb376fc_fbcap_capture_now(tag)) {
            rc = EIO;
        }
    } else if (cmd == TB376FC_DISP_FBCAP_CMD_FINALIZE) {
        if (tb376fc_fbcap_finalize() == 0u) {
            rc = ENODEV;
        }
    }
    if (gFbCapSysctlLock != nullptr) {
        IOLockUnlock(gFbCapSysctlLock);
    }
    return rc;
}

static struct sysctl_oid gOidFbCapSnap = {};
}  // namespace

static void tb376fcFbCapSysctlRegisterIfAllowed(void) {
    if (!tb376fcFbCapSysctlAllowedKernel()) {
        return;
    }
    if (__atomic_exchange_n(&gFbCapSysctlReg, 1u, __ATOMIC_ACQ_REL) != 0u) {
        return;
    }
    gFbCapSysctlLock = IOLockAlloc();
    gOidFbCapSnap.oid_parent  = &sysctl__kern_children;
    gOidFbCapSnap.oid_number  = OID_AUTO;
    gOidFbCapSnap.oid_kind    = CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2;
    gOidFbCapSnap.oid_arg1    = nullptr;
    gOidFbCapSnap.oid_arg2    = 0;
    gOidFbCapSnap.oid_name    = "tb376fc_fbcap_snap";
    gOidFbCapSnap.oid_handler = tb376fcFbCapSnapSysctl;
    gOidFbCapSnap.oid_fmt     = "I";
    gOidFbCapSnap.oid_descr   = "TB376FC verify-only framebuffer capture trigger";
    gOidFbCapSnap.oid_version = SYSCTL_OID_VERSION;
    gOidFbCapSnap.oid_refcnt  = 0;
    sysctl_register_oid(&gOidFbCapSnap);
    IOLog("[tb376fc-fbcap] sysctl kern.tb376fc_fbcap_snap registered (verify-only)\n");
}
IOService *native_legacy_display_allocate(void) {return new NativeLegacyDisplay;}
extern "C" void native_legacy_gpu_complete(void *display,int status) {if(display)static_cast<NativeLegacyDisplay *>(display)->gpuComplete(status);}
extern "C" void tb376fc_display_gpu_fence_signal(uint32_t retired) {
    if(__atomic_load_n(&gTb376fcFenceWaitArmed,__ATOMIC_SEQ_CST)==0u)return;
    const uint32_t tgt=__atomic_load_n(&gTb376fcFenceWaitTarget,__ATOMIC_RELAXED);
    if(static_cast<int32_t>(retired-tgt)<0)return;
    IOInterruptEventSource *src=__atomic_load_n(&gTb376fcFenceWakeSource,__ATOMIC_ACQUIRE);
    if(!src)return;
    if(__atomic_exchange_n(&gTb376fcFenceWaitArmed,0u,__ATOMIC_ACQ_REL)==0u)return;
    __atomic_add_fetch(&tb376fc_disp_fence_wakes,1u,__ATOMIC_RELAXED);
    src->interruptOccurred(nullptr,nullptr,0);
}
extern "C" void tb376fc_display_diag_snapshot(const char *tag) {
    uint32_t ufln0 = tb376fc_dfps_ufln_post0;
    uint32_t ufln1 = tb376fc_dfps_ufln_post1;
    // Live RO read of INTF1/2 INTF_UNDERRUN_LINE_COUNT (+0x268) so post-wake / post-sleep underruns
    // are hardware-verified even if zero direct-scanout flips occurred in the interval.
    IODeviceMemory *mem = IODeviceMemory::withRange(UINT64_C(0x0ae36000), 0x2000u);
    if (mem) {
        IOMemoryMap *mp = mem->map(kIOMapAnywhere | kIOMapInhibitCache | kIOMapReadOnly);
        mem->release();
        if (mp) {
            volatile uint32_t *base = reinterpret_cast<volatile uint32_t *>(mp->getVirtualAddress());
            if (base) {
                ufln0 = base[TB376FC_DISP_INTF_UNDERRUN_LINE_OFF >> 2];
                ufln1 = base[(0x1000u + TB376FC_DISP_INTF_UNDERRUN_LINE_OFF) >> 2];
            }
            mp->release();
        }
    }
    const uint32_t blReq = (&tb376fc_bl_svc_requests) ? static_cast<uint32_t>(tb376fc_bl_svc_requests) : 0u;
    const uint32_t blLvl = (&tb376fc_bl_svc_last_level) ? static_cast<uint32_t>(tb376fc_bl_svc_last_level) : 0u;
    const uint32_t blRst = (&tb376fc_bl_svc_restore_level) ? static_cast<uint32_t>(tb376fc_bl_svc_restore_level) : 0u;
    const uint32_t blWr  = (&tb376fc_bl_svc_hw_writes) ? static_cast<uint32_t>(tb376fc_bl_svc_hw_writes) : 0u;
    const uint32_t blOff = (&tb376fc_bl_svc_off_suppressed) ? static_cast<uint32_t>(tb376fc_bl_svc_off_suppressed) : 0u;
    IOLog("[tb376fc-disp-snap] tag=%s pwr=%u slp=%u wk=%u vs=%u fl=%u rpmh=%u ufln=(0x%x,0x%x) uf=(%u,%u) bl=(%u,%u,%u,%u,%u)\n",
          tag ? tag : "?",
          static_cast<unsigned>(__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE)),
          static_cast<unsigned>(tb376fc_display_power_sleeps),
          static_cast<unsigned>(tb376fc_display_power_wakes),
          static_cast<unsigned>(tb376fc_nld_vsync_ticks),
          static_cast<unsigned>(native_legacy_direct[0]),
          static_cast<unsigned>(tb376fc_dfps_rpmh_reasserts),
          static_cast<unsigned>(ufln0),
          static_cast<unsigned>(ufln1),
          static_cast<unsigned>(tb376fc_dfps_uf_cnt0),
          static_cast<unsigned>(tb376fc_dfps_uf_cnt1),
          static_cast<unsigned>(blReq),
          static_cast<unsigned>(blLvl),
          static_cast<unsigned>(blRst),
          static_cast<unsigned>(blWr),
          static_cast<unsigned>(blOff));
    IOLog("[tb376fc-promo-snap] tag=%s mode=%u st=%u hz=%u sw=(%u,%u,%u) sty=%u flt=%u sk=%u\n",
          tag ? tag : "?",
          static_cast<unsigned>(tb376fc_promo_mode),
          static_cast<unsigned>(tb376fc_promo_state),
          static_cast<unsigned>(tb376fc_dfps_active_hz),
          static_cast<unsigned>(tb376fc_promo_switches_120),
          static_cast<unsigned>(tb376fc_promo_switches_60),
          static_cast<unsigned>(tb376fc_promo_switches_30),
          static_cast<unsigned>(tb376fc_promo_stylus_boosts),
          static_cast<unsigned>(tb376fc_promo_faults),
          static_cast<unsigned>(tb376fc_promo_last_skew));
    tb376fcLogUefiHandoff(tag ? tag : "snap", false);
    tb376fcLogPrecleanFb(false);
}
