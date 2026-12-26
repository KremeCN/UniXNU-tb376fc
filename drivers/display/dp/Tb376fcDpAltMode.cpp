// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP, soc_id 694 rev 1.1)
// — USB-C DisplayPort 1.4 Alt-Mode, DPU11 Secondary Pipeline & DP Audio.
//
// Invariants:
//   - Fail-closed OFF by default (tb376fc-dp=0 -> 100% INERT: 0 MMIO, 0 I2C, 0 RPMh, 0 allocs).
//   - NEVER disturbs USB 2.0 usb-dbg / usb-ncm, eUSB2 clkref, wcd_usbss D+/D- bits [4:3],
//     internal dual-DSI (CTL_0, VIG_0/1, LM_0/1, PP_0/1, MERGE_3D_0, DSPP_0/1, DSC_0/1, INTF_1/2, DSI0/1),
//     or shared RPMh rails ldob2 / ldob4.
//   - DPU11 secondary pipeline mapped strictly from 0x0ae00000 using ONLY CTL_1/DMA_0..1/LM_2..3/PP_2..3/MERGE_3D_1/INTF_0
//     with disjoint SMMU CB2 IOVA window [0x90000000, 0x98000000) (L2[128..191]).
//   - Zero FP/SIMD, zero dc zva, zero __mod_init_func, zero WC-unsafe builtins, __DATA << 2 KiB.
// Target OS: iPadOS 27.0.1 (24A446, xnu-12377.121.6, arm64e, J820AP)

#include "Tb376fcDpAltMode.h"

#if !defined(TB376FC_DP_HOST_TEST)
#include "OriginalLegacyFramebufferABI.h"
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOMessage.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <IOKit/pwr_mgt/IOPMpowerState.h>
#include <kern/clock.h>
#include <kern/task.h>
#include <kern/thread.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <pexpert/pexpert.h>
extern "C" {
#include <sys/fcntl.h>
#include <sys/mount.h>
#include <sys/uio.h>
#include <sys/vnode.h>
#include <sys/vnode_if.h>
}
#endif

// ============================================================================
// Exported Telemetry Globals (Zero Global Constructors -> 0 __mod_init_func, Minimal __DATA)
// ============================================================================
extern "C" {
volatile int      tb376fc_dp_status            = TB376FC_DP_ERR_INERT;
volatile uint32_t tb376fc_dp_stage             = 0U;
volatile uint32_t tb376fc_dp_connected         = 0U;
volatile uint32_t tb376fc_dp_link_rate_khz     = 0U;
volatile uint32_t tb376fc_dp_lane_count        = 0U;
volatile uint32_t tb376fc_dp_active_width      = 0U;
volatile uint32_t tb376fc_dp_active_height     = 0U;
volatile uint32_t tb376fc_dp_active_hz         = 0U;
volatile uint32_t tb376fc_dp_ext_flips         = 0U;
volatile uint32_t tb376fc_dp_audio_active      = 0U;
volatile uint32_t tb376fc_dp_irq_hpd_retrains  = 0U;
volatile uint32_t tb376fc_dp_forbidden_rejects = 0U;
volatile uint32_t tb376fc_dp_pm_state          = 0U;
volatile uint32_t tb376fc_dp_pm_suspends       = 0U;
volatile uint32_t tb376fc_dp_pm_resumes        = 0U;
volatile uint32_t tb376fc_dp_pm_sleep_unplugs  = 0U;

// Weak OTGR persistent ring log fallback (strong implementation in libTb376fcUsbOtgDisp.a
// or host test capture harness). Works cleanly for BOTH standalone and combined links!
__attribute__((weak)) void tb376fc_otg_ring_log(
    uint8_t src,
    uint8_t evt,
    uint32_t a0,
    uint32_t a1,
    uint32_t a2,
    uint32_t a3) {
    (void)src;
    (void)evt;
    (void)a0;
    (void)a1;
    (void)a2;
    (void)a3;
}

#if !defined(TB376FC_DP_HOST_TEST)
// Weak optional hooks so Tb376fcDpAltMode links 100% standalone cleanly
// and automatically binds to strong symbols when NativeLegacyDisplay /
// libTb376fcUsbOtgDisp.a provide them.
__attribute__((weak)) int tb376fc_dpu_cb2_map_ext(
    uint32_t slot,
    const uint64_t *pages,
    uint32_t count) {
    (void)slot;
    (void)pages;
    (void)count;
    return TB376FC_DP_ERR_NOT_READY;
}

__attribute__((weak)) int tb376fc_usb_otg_register_dp_altmode_cb(
    Tb376fcDpAltModeNotifyFn fn,
    void *ctx) {
    (void)fn;
    (void)ctx;
    return TB376FC_OTG_ERR_NOT_READY;
}

__attribute__((weak)) void tb376fc_usb_otg_unregister_dp_altmode_cb(
    Tb376fcDpAltModeNotifyFn fn) {
    (void)fn;
}

__attribute__((weak)) void tb376fc_usb_otg_notify_wake(void) {
}

extern volatile uint32_t tb376fc_display_panel_powered __attribute__((weak_import));
extern volatile uint32_t tb376fc_s2idle_current_state __attribute__((weak_import));

// Exported XNU BSD kernel VFS_SYNC prototype (guarded by BSD_KERNEL_PRIVATE in <sys/mount.h>;
// verified exported as _VFS_SYNC in 24A446 XNU, matching Tb376fcPersistCanary.c).
extern int VFS_SYNC(mount_t, int, vfs_context_t);

// Weak UFS Data uncoalesced SYNCHRONIZE CACHE(10) hook (automatically binds strongly to
// Tb376fcUfsStorage in combined kernel while keeping standalone DP link clean).
__attribute__((weak)) int tb376fc_ufs_data_force_sync(void) {
    return -1;
}

// Kernel-exported IOMobileFramebufferLegacy / IOSurface helper thunks
extern IOMemoryDescriptor *native_legacy_surface_descriptor(OSObject *);
extern uint64_t native_legacy_surface_width(OSObject *);
extern uint64_t native_legacy_surface_height(OSObject *);
extern uint64_t native_legacy_surface_stride(OSObject *);
extern uint64_t native_legacy_surface_allocation(OSObject *);
extern uint32_t native_legacy_surface_format(OSObject *);
extern uint32_t native_legacy_surface_planes(OSObject *);
extern void native_legacy_vsync_notify(void *display, uint64_t timestamp, uint64_t continuousTime, uint64_t interval);
extern bool native_legacy_set_refresh_properties(void *display);
extern void flush_dcache64(addr64_t addr, unsigned count, int phys);
// Binary-verified 24A446 IOMobileFramebufferLegacy::hotPlug_notify(uint64_t) (slot 278, 0xfffffe000a292da8)
// Trampoline __ZN25IOMobileFramebufferLegacy16opaque278_284055Ev branches directly to hotPlug_notify preserving x0,x1!
extern void tb376fc_iomfb_hotplug_notify(void *display, uint64_t state)
    __asm__("__ZN25IOMobileFramebufferLegacy16opaque278_284055Ev");
extern bool tb376fc_dp_altmode_ensure_metaclass(void);

// Weak optional GPU fence / scanout coherency / IOAV hooks (automatically bind to strong GPU/display symbols)
__attribute__((weak)) bool native_adreno_fences_detail(
    uint32_t *submitted,
    uint32_t *retired,
    uint32_t *detail) {
    (void)submitted;
    (void)retired;
    (void)detail;
    return false;
}

__attribute__((weak)) void tb376fc_a825_mark_dpu_scanout_pa(uint64_t pa0) {
    (void)pa0;
}

__attribute__((weak)) bool tb376fc_a825_mark_dpu_scanout_llcc_pa(uint64_t pa0) {
    (void)pa0;
    return false;
}

__attribute__((weak)) uint32_t tb376fc_dpu_llcc_is_active(void) {
    return 0U;
}

__attribute__((weak)) void tb376fc_disp0_rot_diag_snapshot(uint32_t out[8]) {
    if (out) {
        for (uint32_t i = 0U; i < 8U; ++i) {
            out[i] = 0U;
        }
    }
}

__attribute__((weak)) void tb376fc_disp0_surface_snapshot(uint64_t *outSurfKey, uint32_t outMeta[8]) {
    if (outSurfKey) {
        *outSurfKey = 0ULL;
    }
    if (outMeta) {
        for (uint32_t i = 0U; i < 8U; ++i) {
            outMeta[i] = 0U;
        }
    }
}

__attribute__((weak)) int tb376fc_imu_inject_orientation(uint8_t orient) {
    (void)orient;
    return -1;
}

__attribute__((weak)) void tb376fc_imu_clear_injection(void) {
}

__attribute__((weak)) OSObject *native_legacy_ioav_timing(
    const void *data,
    uint32_t standardType,
    uint32_t timingStandard) {
    (void)data;
    (void)standardType;
    (void)timingStandard;
    return nullptr;
}

__attribute__((weak)) void native_legacy_ioav_timing_colors(OSObject *timing, OSArray *colors) {
    (void)timing;
    (void)colors;
}

__attribute__((weak)) OSObject *native_legacy_ioav_color(
    uint32_t standardType,
    uint32_t depth,
    uint32_t encoding,
    uint32_t range,
    uint32_t eotf,
    uint32_t colorimetry,
    bool a6,
    const OSDictionary *a7,
    const OSDictionary *a8,
    const OSDictionary *a9,
    const OSSet *a10) {
    (void)standardType; (void)depth; (void)encoding; (void)range;
    (void)eotf; (void)colorimetry; (void)a6; (void)a7; (void)a8; (void)a9; (void)a10;
    return nullptr;
}
#endif
} // extern "C"

namespace {

// Silicon-verified SM8735P GENI I2C Register Offsets (matches Tb376fcDpuDisplay.cpp / OrneBtP14)
constexpr uint32_t kGeniStatus            = UINT32_C(0x040);
constexpr uint32_t kGeniSerMClkCfg        = UINT32_C(0x048);
constexpr uint32_t kGeniIfDisableRo       = UINT32_C(0x064);
constexpr uint32_t kGeniFwRevisionRo      = UINT32_C(0x068);
constexpr uint32_t kGeniFifoIfDisable     = (UINT32_C(1) << 0);
constexpr uint32_t kGeniFwProtoShift      = UINT32_C(8);
constexpr uint32_t kGeniFwProtoMask       = UINT32_C(0xff);
constexpr uint32_t kGeniFwProtoI2c        = UINT32_C(3);
constexpr uint32_t kGeniDmaModeEn         = UINT32_C(0x258);
constexpr uint32_t kGeniTxPackingCfg0     = UINT32_C(0x260);
constexpr uint32_t kGeniTxPackingCfg1     = UINT32_C(0x264);
constexpr uint32_t kGeniI2cTxTransLen     = UINT32_C(0x26c);
constexpr uint32_t kGeniI2cRxTransLen     = UINT32_C(0x270);
constexpr uint32_t kGeniI2cSclCounters    = UINT32_C(0x278);
constexpr uint32_t kGeniRxPackingCfg0     = UINT32_C(0x284);
constexpr uint32_t kGeniRxPackingCfg1     = UINT32_C(0x288);
// GENI I2C 4x8-bit MSB-first packing (upstream i2c-qcom-geni.c: geni_se_config_packing(se, 8, 4, true, true, true)):
//   v0={start=7, dir=1, len=7, stop=0}=0x0fe, v1={start=15, dir=1, len=7, stop=0}=0x1fe -> 0x0007f8fe
//   v2={start=23,dir=1, len=7, stop=0}=0x2fe, v3={start=31, dir=1, len=7, stop=1}=0x3ff -> 0x000ffefe
constexpr uint32_t kGeniI2cPack4x8MsbCfg0 = UINT32_C(0x0007f8fe);
constexpr uint32_t kGeniI2cPack4x8MsbCfg1 = UINT32_C(0x000ffefe);
// 19.2 MHz bi_tcxo -> 100 kHz I2C standard mode (Linux i2c-qcom-geni.c: div=7, t_high=10, t_low=11, t_cycle=26)
constexpr uint32_t kGeniI2c100kSerClkCfg  = UINT32_C(0x00000071);
constexpr uint32_t kGeniI2c100kSclCnt     = UINT32_C(0x00a02c1a);
constexpr uint32_t kGeniMCmd0             = UINT32_C(0x600);
constexpr uint32_t kGeniMCmdCtrl          = UINT32_C(0x604);
constexpr uint32_t kGeniMIrqStatus        = UINT32_C(0x610);
constexpr uint32_t kGeniMIrqClear         = UINT32_C(0x618);
constexpr uint32_t kGeniTxFifo0           = UINT32_C(0x700);
constexpr uint32_t kGeniRxFifo0           = UINT32_C(0x780);
constexpr uint32_t kGeniRxFifoStatus      = UINT32_C(0x804);

constexpr uint32_t kGeniI2cOpWrite        = UINT32_C(1);
constexpr uint32_t kGeniI2cOpRead         = UINT32_C(2);
constexpr uint32_t kGeniMOpcodeShift      = UINT32_C(27);
constexpr uint32_t kGeniSlvAddrShift      = UINT32_C(9);
constexpr uint32_t kGeniStopStretch       = (UINT32_C(1) << 2);
constexpr uint32_t kGeniMCmdCancel        = (UINT32_C(1) << 2);
constexpr uint32_t kGeniMIrqCmdDone       = (UINT32_C(1) << 0);
constexpr uint32_t kGeniMIrqCmdCancel     = (UINT32_C(1) << 4);
constexpr uint32_t kGeniMIrqI2cNack       = (UINT32_C(1) << 10);
constexpr uint32_t kGeniMIrqBusProtoErr   = (UINT32_C(1) << 12);
constexpr uint32_t kGeniMIrqArbLost       = (UINT32_C(1) << 13);
constexpr uint32_t kGeniMIrqRxWm          = (UINT32_C(1) << 26);
constexpr uint32_t kGeniMIrqRxLast        = (UINT32_C(1) << 27);
constexpr uint32_t kGeniMIrqErrors        = kGeniMIrqI2cNack | kGeniMIrqBusProtoErr | kGeniMIrqArbLost;

// Standard QTI CBCR / RCG2 / GDSC bits
constexpr uint32_t kCbcrClkEnable         = (UINT32_C(1) << 0);
constexpr uint32_t kCbcrClkOff            = (UINT32_C(1) << 31);
constexpr uint32_t kRcgCmdUpdate          = (UINT32_C(1) << 0);
constexpr uint32_t kRcgCfgSrcShift        = UINT32_C(8);
constexpr uint32_t kRcgCfgDualEdge        = (UINT32_C(2) << 12);
constexpr uint32_t kGdscSwCollapse        = (UINT32_C(1) << 0);
constexpr uint32_t kGdscPwrOn             = (UINT32_C(1) << 31);

constexpr uint32_t kPollShort             = UINT32_C(2000);
constexpr uint32_t kAuxMaxRetries         = UINT32_C(7);

// Exact running.dtb qcom,aux-cfg0..9-settings (sde_dp@0af54000)
static const uint8_t kAuxCfgSettings[10] = {
    0x00U, 0x13U, 0xa4U, 0x00U, 0x0aU, 0x26U, 0x0aU, 0x03U, 0xb7U, 0x03U
};

// Exact running.dtb 4x4 Voltage Swing & Pre-Emphasis tables (0xff = invalid)
static const uint8_t kRbrHbrSwing[16] = {
    0x07U, 0x0fU, 0x16U, 0x1fU,
    0x11U, 0x1eU, 0x1fU, 0xffU,
    0x1dU, 0x1fU, 0xffU, 0xffU,
    0x1fU, 0xffU, 0xffU, 0xffU
};
static const uint8_t kRbrHbrPreEmp[16] = {
    0x00U, 0x0dU, 0x14U, 0x1aU,
    0x00U, 0x0eU, 0x15U, 0xffU,
    0x05U, 0x0eU, 0xffU, 0xffU,
    0x02U, 0xffU, 0xffU, 0xffU
};
static const uint8_t kHbr23Swing[16] = {
    0x02U, 0x12U, 0x16U, 0x1aU,
    0x09U, 0x19U, 0x1fU, 0xffU,
    0x10U, 0x1fU, 0xffU, 0xffU,
    0x1fU, 0xffU, 0xffU, 0xffU
};
static const uint8_t kHbr23PreEmp[16] = {
    0x00U, 0x0cU, 0x15U, 0x1bU,
    0x02U, 0x0eU, 0x16U, 0xffU,
    0x02U, 0x11U, 0xffU, 0xffU,
    0x04U, 0xffU, 0xffU, 0xffU
};

// Exact msm_drm.ko 4nm-v1.1 DP PLL table_A (pll_params_v1_1 @ .rodata+0x68234, 4 rates x 22 entries,
// 38.4 MHz refclk, verified 1:1 from dp_config_vco_rate_4nm AND golden Android drm_dp.log L52-113
// on TB376FC SM8735P):
//   [0]=HSCLK_SEL(0x03c) [1]=INTEGLOOP0(0x0a0) [2]=INTEGLOOP1(0x0a4) [3]=LOCK_CMP_EN(0x120)
//   [4]=VCO_DIV(phy+0x70) [5]=DEC_START(0x088) [6..8]=DIV_FRAC1..3(0x090..0x098)
//   [9..10]=LOCK_CMP1..2(0x080..0x084) [11..12]=SSC_STEP1..2(0x060..0x064)
//   [13..14]=SSC_PER1..2(0x0cc..0x0d0) [15..16]=BIN_VCOCAL1..2(0x058..0x05c)
//   [17]=PLL_IVCO(0x0f4) [18]=BG_TIMER(0x0bc) [19]=CORE_CLK_EN(0x170)
//   [20]=TX_RES_CODE_TX(tx+0x3c) [21]=TX_RES_CODE_RX(tx+0x40)
static const uint8_t kPll4nmV11Table[4][22] = {
    // RBR  1.62 Gbps (VCO 8.10 GHz, hsclkDiv=/5, hsclkSel=0x05, vcoDiv=1 -> 810 MHz)
    { 0x05U, 0x3fU, 0x00U, 0x04U, 0x01U, 0x34U, 0x00U, 0xc0U, 0x0bU, 0x37U, 0x04U,
      0x92U, 0x01U, 0x6bU, 0x02U, 0x71U, 0x0cU, 0x0fU, 0x0aU, 0x0fU, 0x0cU, 0x0cU },
    // HBR  2.70 Gbps (VCO 8.10 GHz, hsclkDiv=/3, hsclkSel=0x03, vcoDiv=1 -> 1350 MHz)
    { 0x03U, 0x3fU, 0x00U, 0x08U, 0x01U, 0x34U, 0x00U, 0xc0U, 0x0bU, 0x07U, 0x07U,
      0x92U, 0x01U, 0x6bU, 0x02U, 0x71U, 0x0cU, 0x0fU, 0x0aU, 0x0fU, 0x0cU, 0x0cU },
    // HBR2 5.40 Gbps (VCO 10.8 GHz, hsclkDiv=/2, hsclkSel=0x01, vcoDiv=2 -> 1350 MHz)
    { 0x01U, 0x3fU, 0x00U, 0x08U, 0x02U, 0x46U, 0x00U, 0x00U, 0x05U, 0x0fU, 0x0eU,
      0x18U, 0x02U, 0x6bU, 0x02U, 0x97U, 0x10U, 0x0fU, 0x0aU, 0x0fU, 0x0cU, 0x0cU },
    // HBR3 8.10 Gbps (VCO 8.10 GHz, hsclkDiv=/1, hsclkSel=0x00, vcoDiv=0 -> 1350 MHz)
    { 0x00U, 0x3fU, 0x00U, 0x08U, 0x00U, 0x34U, 0x00U, 0xc0U, 0x0bU, 0x17U, 0x15U,
      0x92U, 0x01U, 0x6bU, 0x02U, 0x71U, 0x0cU, 0x0fU, 0x0aU, 0x0fU, 0x0cU, 0x0cU }
};

inline void dpRingLog(uint8_t evt, uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3) {
    tb376fc_otg_ring_log(static_cast<uint8_t>(TB376FC_OTGR_SRC_DP), evt, a0, a1, a2, a3);
}

#if !defined(TB376FC_DP_HOST_TEST)
void dpPersistStepBreadcrumb(Tb376fcDpStepId step, bool exitPhase, int rc, uint32_t a2, uint32_t a3);
#endif

struct DpStrBuf {
    char  *dst;
    size_t cap;
    size_t len;

    void putCh(char c) {
        if (dst && len + 1U < cap) {
            dst[len++] = c;
            dst[len] = '\0';
        }
    }

    void putStr(const char *s) {
        if (!s) {
            return;
        }
        while (*s != '\0') {
            putCh(*s++);
        }
    }

    void putU32(uint32_t v) {
        char tmp[12];
        uint32_t n = 0U;
        do {
            tmp[n++] = static_cast<char>('0' + (v % 10U));
            v /= 10U;
        } while (v != 0U && n < 12U);
        while (n > 0U) {
            putCh(tmp[--n]);
        }
    }

    void putI32(int v) {
        if (v < 0) {
            putCh('-');
            const uint32_t mag = static_cast<uint32_t>(-(static_cast<int64_t>(v)));
            putU32(mag);
        } else {
            putU32(static_cast<uint32_t>(v));
        }
    }

    void putHex32(uint32_t v) {
        static const char kHex[17] = "0123456789abcdef";
        putStr("0x");
        bool started = false;
        for (int shift = 28; shift >= 0; shift -= 4) {
            const uint32_t nib = (v >> static_cast<unsigned>(shift)) & 0x0fU;
            if (nib != 0U || started || shift == 0) {
                putCh(kHex[nib]);
                started = true;
            }
        }
    }
};

inline void dpStepLog(Tb376fcDpStepId step, bool exitPhase, int rc, uint32_t a2, uint32_t a3) {
    const uint32_t tag = (exitPhase ? (UINT32_C(1) << 16U) : 0U) | (static_cast<uint32_t>(step) & 0xffffU);
    dpRingLog(TB376FC_OTGR_EVT_DP_STEP, tag, static_cast<uint32_t>(rc), a2, a3);
#if !defined(TB376FC_DP_HOST_TEST)
    dpPersistStepBreadcrumb(step, exitPhase, rc, a2, a3);
#endif
}

// Volatile byte memory helpers prevent LoopIdiomRecognize from emitting _memset/_memcpy/dc zva
inline void dpZeroMem(void *dst, size_t bytes) {
    volatile uint8_t *p = static_cast<volatile uint8_t *>(dst);
    for (size_t i = 0U; i < bytes; ++i) {
        p[i] = 0U;
    }
}

inline void dpCopyMem(void *dst, const void *src, size_t bytes) {
    volatile uint8_t *d = static_cast<volatile uint8_t *>(dst);
    const volatile uint8_t *s = static_cast<const volatile uint8_t *>(src);
    for (size_t i = 0U; i < bytes; ++i) {
        d[i] = s[i];
    }
}

inline bool rangesOverlap(uint64_t aBegin, uint64_t aEnd, uint64_t bBegin, uint64_t bEnd) {
    return (aBegin < bEnd) && (bBegin < aEnd);
}

inline bool rangeWithin(uint64_t start, uint64_t end, uint64_t winStart, uint64_t winEnd) {
    return (start >= winStart) && (end <= winEnd);
}

inline void doDsb(const Tb376fcDpMmioOps *mmio) {
    if (mmio && mmio->dsb) {
        mmio->dsb(mmio->ctx);
    }
}

inline void doUdelay(const Tb376fcDpMmioOps *mmio, uint32_t usec) {
    if (mmio && mmio->udelay && usec > 0U) {
        mmio->udelay(mmio->ctx, usec);
    }
}

int dpSafeRead32(const Tb376fcDpMmioOps *mmio, uint64_t pa, uint32_t *outVal, bool usb3Concurrent) {
    if (!mmio || !mmio->read32 || !outVal || (pa & 3ULL) != 0ULL) {
        return TB376FC_DP_ERR_ARG;
    }
    if (tb376fc_dp_is_forbidden_pa(pa, 4ULL, usb3Concurrent)) {
        __atomic_fetch_add(&tb376fc_dp_forbidden_rejects, 1U, __ATOMIC_RELAXED);
        return TB376FC_DP_ERR_FORBIDDEN_PA;
    }
    return (mmio->read32(mmio->ctx, pa, outVal) == 0) ? TB376FC_DP_OK : TB376FC_DP_ERR_MMIO;
}

int dpSafeWrite32(const Tb376fcDpMmioOps *mmio, uint64_t pa, uint32_t val, bool usb3Concurrent) {
    if (!mmio || !mmio->write32 || (pa & 3ULL) != 0ULL) {
        return TB376FC_DP_ERR_ARG;
    }
    if (tb376fc_dp_is_forbidden_pa(pa, 4ULL, usb3Concurrent)) {
        __atomic_fetch_add(&tb376fc_dp_forbidden_rejects, 1U, __ATOMIC_RELAXED);
        return TB376FC_DP_ERR_FORBIDDEN_PA;
    }
    return (mmio->write32(mmio->ctx, pa, val) == 0) ? TB376FC_DP_OK : TB376FC_DP_ERR_MMIO;
}

int dpuSafeWrite32(const Tb376fcDpMmioOps *mmio, uint64_t pa, uint32_t val) {
    if (!mmio || !mmio->write32 || (pa & 3ULL) != 0ULL) {
        return TB376FC_DP_ERR_ARG;
    }
    if (tb376fc_dp_is_forbidden_pa(pa, 4ULL, true) || !tb376fc_dp_is_allowed_dpu_pa(pa, 4ULL)) {
        __atomic_fetch_add(&tb376fc_dp_forbidden_rejects, 1U, __ATOMIC_RELAXED);
        return TB376FC_DP_ERR_FORBIDDEN_PA;
    }
    return (mmio->write32(mmio->ctx, pa, val) == 0) ? TB376FC_DP_OK : TB376FC_DP_ERR_MMIO;
}

int pollMaskEq(
    const Tb376fcDpMmioOps *mmio,
    uint64_t pa,
    uint32_t mask,
    uint32_t expect,
    uint32_t tries,
    uint32_t stepUs) {
    for (uint32_t i = 0U; i < tries; ++i) {
        uint32_t v = 0U;
        const int rc = dpSafeRead32(mmio, pa, &v, true);
        if (rc != TB376FC_DP_OK) {
            return rc;
        }
        if ((v & mask) == expect) {
            return TB376FC_DP_OK;
        }
        doUdelay(mmio, stepUs);
    }
    return TB376FC_DP_ERR_TIMEOUT;
}

int cbcrEnable(const Tb376fcDpMmioOps *mmio, uint64_t pa) {
    uint32_t v = 0U;
    int rc = dpSafeRead32(mmio, pa, &v, true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    rc = dpSafeWrite32(mmio, pa, v | kCbcrClkEnable, true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    doDsb(mmio);
    return pollMaskEq(mmio, pa, kCbcrClkOff, 0U, kPollShort, 2U);
}

int cbcrDisable(const Tb376fcDpMmioOps *mmio, uint64_t pa) {
    uint32_t v = 0U;
    int rc = dpSafeRead32(mmio, pa, &v, true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    if ((v & kCbcrClkEnable) == 0U && (v & kCbcrClkOff) != 0U) {
        return TB376FC_DP_OK;
    }
    rc = dpSafeWrite32(mmio, pa, v & ~kCbcrClkEnable, true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    doDsb(mmio);
    return pollMaskEq(mmio, pa, kCbcrClkOff, kCbcrClkOff, kPollShort, 2U);
}

int rcg2SetCfgAndUpdate(
    const Tb376fcDpMmioOps *mmio,
    uint64_t cmdRcgrPa,
    uint32_t srcSel,
    uint32_t halfDiv2x,
    uint16_t m,
    uint16_t n,
    uint16_t d) {
    // Verified clk-qcom.ko (clk_rcg2_set_force_enable + __clk_rcg2_configure + update_config):
    //   1. Force ROOT_EN (BIT 1) while updating so UPDATE never stalls when child CBCRs are OFF.
    //   2. RMW CFG_RCGR preserving upper bits (e.g., HW_CLK_CTRL BIT(20) on gcc_usb3_prim_phy_aux_clk_src).
    uint32_t cmd = 0U;
    int rc = dpSafeRead32(mmio, cmdRcgrPa, &cmd, true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    const bool forcedRoot = ((cmd & UINT32_C(2)) == 0U);
    if (forcedRoot) {
        cmd |= UINT32_C(2);
        rc = dpSafeWrite32(mmio, cmdRcgrPa, cmd, true);
        if (rc != TB376FC_DP_OK) {
            return rc;
        }
        doDsb(mmio);
    }

    uint32_t curCfg = 0U;
    (void)dpSafeRead32(mmio, cmdRcgrPa + 0x04ULL, &curCfg, true);
    uint32_t cfg = (curCfg & ~UINT32_C(0x0000371f)) |
                   ((srcSel & 0x7U) << kRcgCfgSrcShift) |
                   (halfDiv2x & 0x1fU);
    if (n != 0U && m != 0U && m < n) {
        const uint32_t mReg = static_cast<uint32_t>(m);
        const uint32_t nReg = static_cast<uint32_t>(static_cast<uint16_t>(~(n - m)));
        const uint32_t dReg = static_cast<uint32_t>(static_cast<uint16_t>(~d));
        cfg |= kRcgCfgDualEdge;
        if (dpSafeWrite32(mmio, cmdRcgrPa + 0x08ULL, mReg, true) != TB376FC_DP_OK ||
            dpSafeWrite32(mmio, cmdRcgrPa + 0x0cULL, nReg, true) != TB376FC_DP_OK ||
            dpSafeWrite32(mmio, cmdRcgrPa + 0x10ULL, dReg, true) != TB376FC_DP_OK) {
            if (forcedRoot) {
                (void)dpSafeWrite32(mmio, cmdRcgrPa, cmd & ~UINT32_C(2), true);
            }
            return TB376FC_DP_ERR_MMIO;
        }
    }
    rc = dpSafeWrite32(mmio, cmdRcgrPa + 0x04ULL, cfg, true);
    if (rc != TB376FC_DP_OK) {
        if (forcedRoot) {
            (void)dpSafeWrite32(mmio, cmdRcgrPa, cmd & ~UINT32_C(2), true);
        }
        return rc;
    }
    doDsb(mmio);

    rc = dpSafeWrite32(mmio, cmdRcgrPa, cmd | kRcgCmdUpdate, true);
    if (rc != TB376FC_DP_OK) {
        if (forcedRoot) {
            (void)dpSafeWrite32(mmio, cmdRcgrPa, cmd & ~UINT32_C(2), true);
        }
        return rc;
    }
    doDsb(mmio);
    const int pollRc = pollMaskEq(mmio, cmdRcgrPa, kRcgCmdUpdate, 0U, kPollShort, 2U);
    if (forcedRoot) {
        uint32_t postCmd = 0U;
        if (dpSafeRead32(mmio, cmdRcgrPa, &postCmd, true) == TB376FC_DP_OK) {
            (void)dpSafeWrite32(mmio, cmdRcgrPa, postCmd & ~UINT32_C(2), true);
            doDsb(mmio);
        }
    }
    return pollRc;
}

uint64_t gcdU64(uint64_t a, uint64_t b) {
    while (b != 0ULL) {
        const uint64_t t = a % b;
        a = b;
        b = t;
    }
    return (a == 0ULL) ? 1ULL : a;
}

uint32_t linkRateCodeToKhz(uint8_t code) {
    switch (code) {
    case TB376FC_DP_RATE_RBR_CODE:  return TB376FC_DP_RATE_RBR_KHZ;
    case TB376FC_DP_RATE_HBR_CODE:  return TB376FC_DP_RATE_HBR_KHZ;
    case TB376FC_DP_RATE_HBR2_CODE: return TB376FC_DP_RATE_HBR2_KHZ;
    case TB376FC_DP_RATE_HBR3_CODE: return TB376FC_DP_RATE_HBR3_KHZ;
    default:                        return 0U;
    }
}

uint8_t dpAudioCalculateParity(uint32_t data) {
    // Verified 1:1 against stock msm_drm.ko dp_audio_info_setup@0x2c8cc-0x2c928 (GF(2^8) SDP ECC):
    //   0x01->0x67, 0x02->0xce, 0x09->0x3a, 0x17->0x35, 0x44->0x33, 0x84->0x84, 0x1b->0xd7, 0x0f->0x4b
    const uint32_t nNibbles = (data < UINT32_C(0x100)) ? 2U : 8U;
    uint32_t d0 = 0U;
    uint32_t d1 = 0U;
    for (uint32_t i = 0U; i < nNibbles; ++i) {
        const uint32_t nib = (data >> (i * 4U)) & 0x0fU;
        d0 ^= nib;
        const uint32_t b0 = d0 & 1U;
        const uint32_t b1 = (d0 >> 1U) & 1U;
        const uint32_t b2 = (d0 >> 2U) & 1U;
        const uint32_t b3 = (d0 >> 3U) & 1U;
        const uint32_t p0 = b0 ^ b3;
        const uint32_t p1 = b0 ^ b1 ^ b3;
        const uint32_t p2 = b1 ^ b2;
        const uint32_t p3 = b2 ^ b3;
        const uint32_t c  = (p3 << 3U) | (p2 << 2U) | (p1 << 1U) | p0;
        const uint32_t nextD0 = c ^ d1;
        const uint32_t nextD1 = ((d0 << 1U) & 0x0cU) | (p0 << 1U) | b3;
        d0 = nextD0;
        d1 = nextD1;
    }
    return static_cast<uint8_t>(((d1 << 4U) | d0) & 0xffU);
}

void geniI2cCancel(const Tb376fcDpMmioOps *mmio) {
    const uint64_t base = TB376FC_DP_QUPV3_SE3_I2C_PA;
    (void)dpSafeWrite32(mmio, base + kGeniMCmdCtrl, kGeniMCmdCancel, true);
    doDsb(mmio);
    for (uint32_t i = 0U; i < 200U; ++i) {
        uint32_t irq = 0U;
        if (dpSafeRead32(mmio, base + kGeniMIrqStatus, &irq, true) != TB376FC_DP_OK) {
            break;
        }
        if ((irq & kGeniMIrqCmdCancel) != 0U) {
            break;
        }
        doUdelay(mmio, 10U);
    }
    (void)dpSafeWrite32(mmio, base + kGeniMIrqClear, UINT32_C(0xffffffff), true);
    doDsb(mmio);
}

int geniI2cWriteBytes(
    const Tb376fcDpMmioOps *mmio,
    uint8_t slaveAddr7,
    const uint8_t *bytes,
    uint32_t len,
    bool stopStretch) {
    if (!mmio || !mmio->read32 || !mmio->write32 || !bytes || len == 0U || len > 4U || (slaveAddr7 & 0x80U) != 0U) {
        return TB376FC_DP_ERR_ARG;
    }
    const uint64_t base = TB376FC_DP_QUPV3_SE3_I2C_PA;
    int rc = dpSafeWrite32(mmio, base + kGeniMIrqClear, UINT32_C(0xffffffff), true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    rc = dpSafeWrite32(mmio, base + kGeniI2cTxTransLen, len, true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    const uint32_t cmd = (kGeniI2cOpWrite << kGeniMOpcodeShift) |
                         ((static_cast<uint32_t>(slaveAddr7) & 0x7fU) << kGeniSlvAddrShift) |
                         (stopStretch ? kGeniStopStretch : 0U);
    rc = dpSafeWrite32(mmio, base + kGeniMCmd0, cmd, true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    uint32_t fifoWord = 0U;
    for (uint32_t i = 0U; i < len; ++i) {
        fifoWord |= static_cast<uint32_t>(bytes[i]) << (i * 8U);
    }
    rc = dpSafeWrite32(mmio, base + kGeniTxFifo0, fifoWord, true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    doDsb(mmio);

    for (uint32_t iter = 0U; iter < kPollShort; ++iter) {
        uint32_t irq = 0U;
        rc = dpSafeRead32(mmio, base + kGeniMIrqStatus, &irq, true);
        if (rc != TB376FC_DP_OK) {
            return rc;
        }
        if ((irq & kGeniMIrqErrors) != 0U) {
            geniI2cCancel(mmio);
            return TB376FC_DP_ERR_I2C;
        }
        if ((irq & kGeniMIrqCmdDone) != 0U) {
            (void)dpSafeWrite32(mmio, base + kGeniMIrqClear, irq, true);
            doDsb(mmio);
            return TB376FC_DP_OK;
        }
        doUdelay(mmio, 10U);
    }
    geniI2cCancel(mmio);
    return TB376FC_DP_ERR_TIMEOUT;
}

} // namespace

// ============================================================================
// 1. Boot-Arg Stage Resolver & Structural Hardware Safety Firewalls
// ============================================================================
extern "C" Tb376fcDpStage tb376fc_dp_resolve_stage(bool hasArg, uint32_t rawArg) {
    if (!hasArg) {
        return TB376FC_DP_STAGE_OFF;
    }
    switch (rawArg) {
    case 1U:  return TB376FC_DP_STAGE_AUX_EDID;
    case 2U:  return TB376FC_DP_STAGE_TPG_DPU;
    case 3U:  return TB376FC_DP_STAGE_EXT_DISPLAY;
    default:  return TB376FC_DP_STAGE_OFF; // Fail-closed OFF on 0 or unknown values
    }
}

extern "C" uint32_t tb376fc_dp_resolve_ldob3_mv(bool hasArg, uint32_t rawArg) {
    if (!hasArg) {
        return TB376FC_DP_RPMH_LDOB3_SKIP;
    }
    if (rawArg == TB376FC_DP_RPMH_LDOB3_EN_ONLY) {
        return TB376FC_DP_RPMH_LDOB3_EN_ONLY;
    }
    if (rawArg >= TB376FC_DP_RPMH_LDOB3_MIN_MV && rawArg <= TB376FC_DP_RPMH_LDOB3_MAX_MV) {
        return rawArg;
    }
    return TB376FC_DP_RPMH_LDOB3_SKIP;
}

extern "C" uint32_t tb376fc_dp_resolve_max_refresh_hz(bool hasBootArg, uint32_t bootArgVal) {
    if (!hasBootArg || bootArgVal == TB376FC_DP_MAX_HZ_LEGACY_DEFAULT) {
        return TB376FC_DP_MAX_HZ_LEGACY_DEFAULT;
    }
    if (bootArgVal < TB376FC_DP_MAX_HZ_MIN) {
        return TB376FC_DP_MAX_HZ_MIN;
    }
    if (bootArgVal > TB376FC_DP_MAX_HZ_MAX) {
        return TB376FC_DP_MAX_HZ_MAX;
    }
    return bootArgVal;
}

extern "C" void tb376fc_dp_trace_compute_tail_retain(
    const char *buf,
    size_t totalBytes,
    size_t bootBytesWritten,
    size_t maxRetainBytes,
    size_t *outPrevBytes,
    size_t *outRetainOff,
    size_t *outRetainBytes) {
    size_t prevBytes   = totalBytes;
    size_t retainOff   = totalBytes;
    size_t retainBytes = 0U;

    if (buf && totalBytes > 0U && bootBytesWritten > 0U && maxRetainBytes > 0U) {
        size_t retain = bootBytesWritten;
        if (retain > totalBytes) {
            retain = totalBytes;
        }
        if (retain > maxRetainBytes) {
            retain = maxRetainBytes;
        }
        size_t off = totalBytes - retain;
        if (off > 0U && buf[off - 1U] != '\n') {
            while (off < totalBytes && buf[off] != '\n') {
                off += 1U;
            }
            if (off < totalBytes && buf[off] == '\n') {
                off += 1U;
            }
        }
        prevBytes   = off;
        retainOff   = off;
        retainBytes = totalBytes - off;
    }
    if (outPrevBytes) {
        *outPrevBytes = prevBytes;
    }
    if (outRetainOff) {
        *outRetainOff = retainOff;
    }
    if (outRetainBytes) {
        *outRetainBytes = retainBytes;
    }
}

extern "C" const char *tb376fc_dp_step_name(Tb376fcDpStepId step) {
    switch (step) {
    case TB376FC_DP_STEP_LDOB7:      return "LDOB7";
    case TB376FC_DP_STEP_LDOB3:      return "LDOB3";
    case TB376FC_DP_STEP_AUX_CLKS:   return "AUX_CLKS";
    case TB376FC_DP_STEP_WCD_SBU:    return "WCD_SBU";
    case TB376FC_DP_STEP_QMP_RST:    return "QMP_RST";
    case TB376FC_DP_STEP_QMP_AUX:    return "QMP_AUX";
    case TB376FC_DP_STEP_AUX_INIT:   return "AUX_INIT";
    case TB376FC_DP_STEP_DPCD_RD:    return "DPCD_RD";
    case TB376FC_DP_STEP_EDID_RD:    return "EDID_RD";
    case TB376FC_DP_STEP_EDID_PARSE: return "EDID_PARSE";
    case TB376FC_DP_STEP_LINK_TRAIN: return "LINK_TRAIN";
    case TB376FC_DP_STEP_MODE_SEL:   return "MODE_SEL";
    case TB376FC_DP_STEP_PIXEL_CLKS: return "PIXEL_CLKS";
    case TB376FC_DP_STEP_MSA:        return "MSA";
    case TB376FC_DP_STEP_AUDIO:      return "AUDIO";
    case TB376FC_DP_STEP_TPG_DPU:    return "TPG_DPU";
    case TB376FC_DP_STEP_EXT_DISP:   return "EXT_DISP";
    case TB376FC_DP_STEP_DISCONN:    return "DISCONN";
    case TB376FC_DP_STEP_PLL:        return "PLL";
    case TB376FC_DP_STEP_LINK_CLKS:  return "LINK_CLKS";
    case TB376FC_DP_STEP_LATE_PHY:   return "LATE_PHY";
    case TB376FC_DP_STEP_SEND_VIDEO: return "SEND_VIDEO";
    case TB376FC_DP_STEP_VRM_CMD:    return "VRM_CMD";
    case TB376FC_DP_STEP_PM_SUSPEND: return "PM_SUSPEND";
    case TB376FC_DP_STEP_PM_RESUME:  return "PM_RESUME";
    default:                         return "UNKNOWN";
    }
}

extern "C" size_t tb376fc_dp_format_step_trace(
    char *outBuf,
    size_t outCap,
    Tb376fcDpStepId step,
    bool exitPhase,
    int rc,
    uint32_t a2,
    uint32_t a3) {
    if (!outBuf || outCap < 4U) {
        return 0U;
    }
    const size_t lim = (outCap > static_cast<size_t>(TB376FC_DP_TRACE_LINE_MAX))
        ? static_cast<size_t>(TB376FC_DP_TRACE_LINE_MAX) : outCap;
    outBuf[0] = '\0';
    DpStrBuf sb = { outBuf, lim - 1U, 0U }; // Reserve 1 byte for trailing '\n'
    sb.putStr("STEP ");
    sb.putStr(tb376fc_dp_step_name(step));
    sb.putStr(exitPhase ? " EXIT rc=" : " ENTER rc=");
    sb.putI32(rc);
    sb.putStr(" a2=");
    sb.putHex32(a2);
    sb.putStr(" a3=");
    sb.putHex32(a3);
    outBuf[sb.len++] = '\n';
    outBuf[sb.len]   = '\0';
    return sb.len;
}

extern "C" size_t tb376fc_dp_format_evt_trace(
    char *outBuf,
    size_t outCap,
    const Tb376fcDpAltModeEvent *evt) {
    if (!outBuf || outCap < 4U || !evt) {
        return 0U;
    }
    const size_t lim = (outCap > static_cast<size_t>(TB376FC_DP_TRACE_LINE_MAX))
        ? static_cast<size_t>(TB376FC_DP_TRACE_LINE_MAX) : outCap;
    outBuf[0] = '\0';
    DpStrBuf sb = { outBuf, lim - 1U, 0U };
    sb.putStr("EVT seq=");
    sb.putU32(evt->seq);
    sb.putStr(" hpd=");
    sb.putU32(evt->hpdHigh ? 1U : 0U);
    sb.putStr(" irq=");
    sb.putU32(evt->hpdIrq ? 1U : 0U);
    sb.putStr(" pin=");
    sb.putU32(evt->pinAssignment);
    sb.putStr(" pol=");
    sb.putU32(static_cast<uint32_t>(evt->polarity));
    sb.putStr(" mf=");
    sb.putU32(evt->multiFunc ? 1U : 0U);
    sb.putStr(" lanes=");
    sb.putU32(evt->laneCount);
    outBuf[sb.len++] = '\n';
    outBuf[sb.len]   = '\0';
    return sb.len;
}

extern "C" size_t tb376fc_dp_format_0x16_trace(
    char *outBuf,
    size_t outCap,
    uint32_t rxLen,
    uint32_t rxType,
    uint32_t rxOp,
    uint32_t w12,
    uint32_t w20,
    const Tb376fcDpAltModeEvent *evt) {
    if (!outBuf || outCap < 4U) {
        return 0U;
    }
    const size_t lim = (outCap > static_cast<size_t>(TB376FC_DP_TRACE_LINE_MAX))
        ? static_cast<size_t>(TB376FC_DP_TRACE_LINE_MAX) : outCap;
    outBuf[0] = '\0';
    DpStrBuf sb = { outBuf, lim - 1U, 0U };
    sb.putStr("OTG_ALTMODE_0x16 seq=");
    sb.putU32(evt ? evt->seq : 0U);
    sb.putStr(" len=");
    sb.putU32(rxLen);
    sb.putStr(" ty=");
    sb.putHex32(rxType);
    sb.putStr(" op=");
    sb.putHex32(rxOp);
    sb.putStr(" w12=");
    sb.putHex32(w12);
    sb.putStr(" w20=");
    sb.putHex32(w20);
    if (evt) {
        sb.putStr(" hpd=");
        sb.putU32(evt->hpdHigh ? 1U : 0U);
        sb.putStr(" pin=");
        sb.putU32(evt->pinAssignment);
        sb.putStr(" pol=");
        sb.putU32(static_cast<uint32_t>(evt->polarity));
    }
    outBuf[sb.len++] = '\n';
    outBuf[sb.len]   = '\0';
    return sb.len;
}

extern "C" size_t tb376fc_dp_format_ucsi_chg_trace(
    char *outBuf,
    size_t outCap,
    uint32_t seq,
    bool connected,
    uint32_t role,
    uint32_t polarity,
    bool vbusPresent,
    bool partnerAlt,
    bool panAcked,
    uint32_t sdamMode) {
    if (!outBuf || outCap < 4U) {
        return 0U;
    }
    const size_t lim = (outCap > static_cast<size_t>(TB376FC_DP_TRACE_LINE_MAX))
        ? static_cast<size_t>(TB376FC_DP_TRACE_LINE_MAX) : outCap;
    outBuf[0] = '\0';
    DpStrBuf sb = { outBuf, lim - 1U, 0U };
    sb.putStr("UCSI_CHG seq=");
    sb.putU32(seq);
    sb.putStr(" conn=");
    sb.putU32(connected ? 1U : 0U);
    sb.putStr(" role=");
    sb.putU32(role);
    sb.putStr(" pol=");
    sb.putU32(polarity);
    sb.putStr(" vbus=");
    sb.putU32(vbusPresent ? 1U : 0U);
    sb.putStr(" alt=");
    sb.putU32(partnerAlt ? 1U : 0U);
    sb.putStr(" pan=");
    sb.putU32(panAcked ? 1U : 0U);
    sb.putStr(" sdam=");
    sb.putHex32(sdamMode & 0xffU);
    outBuf[sb.len++] = '\n';
    outBuf[sb.len]   = '\0';
    return sb.len;
}

extern "C" bool tb376fc_dp_is_forbidden_pa(uint64_t physAddr, uint64_t byteLen, bool usb3Concurrent) {
    const uint64_t effLen = (byteLen == 0ULL) ? 1ULL : byteLen;
    if (physAddr > UINT64_MAX - effLen) {
        return true;
    }
    const uint64_t endAddr = physAddr + effLen;
    if (physAddr < UINT64_C(0x00100000) || endAddr > TB376FC_DP_PA_36BIT_LIMIT) {
        return true;
    }

    // 1. Display rdump + continuous splash carveout [0xfc800000, 0xff400000)
    if (rangesOverlap(physAddr, endAddr, TB376FC_DP_FORBID_DISP_RDUMP_PA, TB376FC_DP_FORBID_SPLASH_END)) {
        return true;
    }
    // 2. High DRAM reserved tail [0x9f4110000, 0xa00000000) & anything above valid DRAM ceiling
    if (rangesOverlap(physAddr, endAddr, TB376FC_DP_FORBID_HIGH_DRAM_PA, TB376FC_DP_FORBID_HIGH_DRAM_END) ||
        endAddr > TB376FC_DP_FORBID_HIGH_DRAM_PA) {
        return true;
    }
    // 3. TZ/QTEE/Firmware DRAM carveouts (_MASTER_PLAN §2.1)
    if (rangesOverlap(physAddr, endAddr, UINT64_C(0x80000000), UINT64_C(0x81300000)) ||
        rangesOverlap(physAddr, endAddr, UINT64_C(0x81c00000), UINT64_C(0x82800000)) ||
        rangesOverlap(physAddr, endAddr, UINT64_C(0x94e00000), UINT64_C(0x9cf00000)) ||
        rangesOverlap(physAddr, endAddr, UINT64_C(0xd8000000), UINT64_C(0xd8600000)) ||
        rangesOverlap(physAddr, endAddr, UINT64_C(0xf3800000), UINT64_C(0xfc800000)) ||
        rangesOverlap(physAddr, endAddr, UINT64_C(0xff800000), UINT64_C(0xffe00000))) {
        return true;
    }
    // 4. TLMM [0x0f000000, 0x0f200000): unconditionally block XPU gap [0x0f000000, 0x0f100000)
    //    AND all non-whitelisted GPIOs in [0x0f100000, 0x0f200000) EXCEPT SE3 I2C GPIO 60 & GPIO 61!
    if (rangesOverlap(physAddr, endAddr, TB376FC_DP_FORBID_TLMM_XPU_PA, TB376FC_DP_FORBID_TLMM_ALL_END)) {
        const bool isGpio60 = rangeWithin(physAddr, endAddr, TB376FC_DP_TLMM_GPIO60_PA, TB376FC_DP_TLMM_GPIO60_PA + 0x10ULL);
        const bool isGpio61 = rangeWithin(physAddr, endAddr, TB376FC_DP_TLMM_GPIO61_PA, TB376FC_DP_TLMM_GPIO61_PA + 0x10ULL);
        if (!isGpio60 && !isGpio61) {
            return true;
        }
    }
    // 5. Mutating SPMI apertures (CNFG / INTR / CHNLS)
    if (rangesOverlap(physAddr, endAddr, TB376FC_DP_FORBID_SPMI_CNFG_PA, TB376FC_DP_FORBID_SPMI_CNFG_END) ||
        rangesOverlap(physAddr, endAddr, TB376FC_DP_FORBID_SPMI_INTR_PA, TB376FC_DP_FORBID_SPMI_INTR_END) ||
        rangesOverlap(physAddr, endAddr, TB376FC_DP_FORBID_SPMI_CHNLS_PA, TB376FC_DP_FORBID_SPMI_CHNLS_END)) {
        return true;
    }
    // 6. ABSOLUTE USB 2.0 PROTECTION: NEVER touch USB30_PRIM_BCR, QUSB2PHY_BCR, USB2_CLKREF, or GUSB2PHYCFG0!
    if (rangesOverlap(physAddr, endAddr, TB376FC_DP_FORBID_USB30_BCR_PA, TB376FC_DP_FORBID_USB30_BCR_PA + 4ULL) ||
        rangesOverlap(physAddr, endAddr, TB376FC_DP_FORBID_QUSB2_BCR_PA, TB376FC_DP_FORBID_QUSB2_BCR_PA + 4ULL) ||
        rangesOverlap(physAddr, endAddr, TB376FC_DP_FORBID_USB2_CLKREF_PA, TB376FC_DP_FORBID_USB2_CLKREF_PA + 4ULL) ||
        rangesOverlap(physAddr, endAddr, TB376FC_DP_FORBID_GUSB2PHYCFG0_PA, TB376FC_DP_FORBID_GUSB2PHYCFG0_PA + 4ULL)) {
        return true;
    }
    // 7. NEVER assert global GCC_USB3_DP_PHY_PRIM_BCR while USB3 SuperSpeed is concurrent!
    if (usb3Concurrent &&
        rangesOverlap(physAddr, endAddr, TB376FC_DP_GCC_USB3_DP_BCR_PA, TB376FC_DP_GCC_USB3_DP_BCR_PA + 4ULL)) {
        return true;
    }
    // 8. ABSOLUTE INTERNAL DUAL-DSI PROTECTION: NEVER touch CTL_0, VIG_0/1, LM_0/1, PP_0/1,
    //    MERGE_3D_0, DSPP_0/1, DSC_0/1 (0x0ae81000), INTF_1/2, or DSI0/1 + PHY0/1!
    if (rangesOverlap(physAddr, endAddr, TB376FC_DP_FORBID_VIG0_PA, TB376FC_DP_FORBID_VIG0_PA + 0x2000ULL) ||
        rangesOverlap(physAddr, endAddr, TB376FC_DP_FORBID_VIG1_PA, TB376FC_DP_FORBID_VIG1_PA + 0x2000ULL) ||
        rangesOverlap(physAddr, endAddr, TB376FC_DP_FORBID_CTL0_PA, TB376FC_DP_FORBID_CTL0_PA + 0x1000ULL) ||
        rangesOverlap(physAddr, endAddr, TB376FC_DP_FORBID_INTF1_PA, TB376FC_DP_FORBID_INTF1_PA + 0x1000ULL) ||
        rangesOverlap(physAddr, endAddr, TB376FC_DP_FORBID_INTF2_PA, TB376FC_DP_FORBID_INTF2_PA + 0x1000ULL) ||
        rangesOverlap(physAddr, endAddr, TB376FC_DP_FORBID_LM0_PA, TB376FC_DP_FORBID_LM0_PA + 0x1000ULL) ||
        rangesOverlap(physAddr, endAddr, TB376FC_DP_FORBID_LM1_PA, TB376FC_DP_FORBID_LM1_PA + 0x1000ULL) ||
        rangesOverlap(physAddr, endAddr, TB376FC_DP_FORBID_MERGE3D0_PA, TB376FC_DP_FORBID_MERGE3D0_PA + 0x1000ULL) ||
        rangesOverlap(physAddr, endAddr, TB376FC_DP_FORBID_DSPP0_PA, TB376FC_DP_FORBID_DSPP0_PA + 0x2000ULL) ||
        rangesOverlap(physAddr, endAddr, TB376FC_DP_FORBID_DSPP1_PA, TB376FC_DP_FORBID_DSPP1_PA + 0x2000ULL) ||
        rangesOverlap(physAddr, endAddr, TB376FC_DP_FORBID_PP0_PA, TB376FC_DP_FORBID_PP0_PA + 0x1000ULL) ||
        rangesOverlap(physAddr, endAddr, TB376FC_DP_FORBID_PP1_PA, TB376FC_DP_FORBID_PP1_PA + 0x1000ULL) ||
        rangesOverlap(physAddr, endAddr, TB376FC_DP_FORBID_DSC01_PA, TB376FC_DP_FORBID_DSC01_PA + 0x1000ULL) ||
        rangesOverlap(physAddr, endAddr, TB376FC_DP_FORBID_DSI01_PA, TB376FC_DP_FORBID_DSI01_END)) {
        return true;
    }
    return false;
}

extern "C" bool tb376fc_dp_is_allowed_dpu_pa(uint64_t physAddr, uint64_t byteLen) {
    if (byteLen == 0ULL || physAddr > UINT64_MAX - byteLen) {
        return false;
    }
    const uint64_t endAddr = physAddr + byteLen;
    return rangeWithin(physAddr, endAddr, TB376FC_DP_DPU_CTL1_PA, TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_DPU_CTL1_SIZE) ||
           rangeWithin(physAddr, endAddr, TB376FC_DP_DPU_DMA0_PA, TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_DPU_DMA0_SIZE) ||
           rangeWithin(physAddr, endAddr, TB376FC_DP_DPU_DMA1_PA, TB376FC_DP_DPU_DMA1_PA + TB376FC_DP_DPU_DMA1_SIZE) ||
           rangeWithin(physAddr, endAddr, TB376FC_DP_DPU_INTF0_PA, TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_DPU_INTF0_SIZE) ||
           rangeWithin(physAddr, endAddr, TB376FC_DP_DPU_LM2_PA, TB376FC_DP_DPU_LM2_PA + TB376FC_DP_DPU_LM2_SIZE) ||
           rangeWithin(physAddr, endAddr, TB376FC_DP_DPU_LM3_PA, TB376FC_DP_DPU_LM3_PA + TB376FC_DP_DPU_LM3_SIZE) ||
           rangeWithin(physAddr, endAddr, TB376FC_DP_DPU_MERGE3D1_PA, TB376FC_DP_DPU_MERGE3D1_PA + TB376FC_DP_DPU_MERGE3D1_SIZE) ||
           rangeWithin(physAddr, endAddr, TB376FC_DP_DPU_PP2_PA, TB376FC_DP_DPU_PP2_PA + TB376FC_DP_DPU_PP2_SIZE) ||
           rangeWithin(physAddr, endAddr, TB376FC_DP_DPU_PP3_PA, TB376FC_DP_DPU_PP3_PA + TB376FC_DP_DPU_PP3_SIZE) ||
           rangeWithin(physAddr, endAddr, TB376FC_DP_DPU_DSC2_PA, TB376FC_DP_DPU_DSC2_PA + TB376FC_DP_DPU_DSC2_SIZE);
}

extern "C" bool tb376fc_dp_is_valid_rpmh_vote(uint32_t vrmAddr, uint32_t voltageMv, bool enable) {
    // ABSOLUTE SHARED RAIL PROTECTION:
    //   - NEVER touch or disable ldob2 (0x40500) or ldob4 (0x40e00)!
    //   - LDOB3 (0x40600, pmxr2230_l3) is shared with eusb2_phy0 (880 mV) -> allow enable [912..950 mV] ONLY, NEVER disable!
    //   - LDOB7 (0x41b00, pmxr2230_l7) powers WCD939x USB D+/D- switch -> allow enable 1800 mV ONLY, NEVER disable!
    if (vrmAddr == TB376FC_DP_RPMH_FORBID_LDOB2_ADDR ||
        vrmAddr == TB376FC_DP_RPMH_FORBID_LDOB4_ADDR) {
        return false;
    }
    if (vrmAddr == TB376FC_DP_RPMH_VRM_LDOB3_ADDR) {
        return enable && (voltageMv >= TB376FC_DP_RPMH_LDOB3_MIN_MV && voltageMv <= TB376FC_DP_RPMH_LDOB3_MAX_MV);
    }
    if (vrmAddr == TB376FC_DP_RPMH_VRM_LDOB7_ADDR) {
        return enable && (voltageMv == 1800U);
    }
    return false;
}

extern "C" bool tb376fc_dp_validate_cb2_ext_iova(uint64_t iova, uint64_t byteLen) {
    if (byteLen == 0ULL || (iova & 0xfffULL) != 0ULL || iova > UINT64_MAX - byteLen) {
        return false;
    }
    const uint64_t endIova = iova + byteLen;
    // Strictly inside disjoint L1[2] L2[128..191] window [0x90000000, 0x98000000)
    if (iova < TB376FC_DP_CB2_EXT_IOVA_BASE || endIova > TB376FC_DP_CB2_EXT_IOVA_END) {
        return false;
    }
    if (rangesOverlap(iova, endIova, TB376FC_DP_CB2_INT_IOVA_BASE, TB376FC_DP_CB2_INT_IOVA_END)) {
        return false;
    }
    if (endIova > TB376FC_DP_CB2_L1_3_FORBID_BASE) {
        return false;
    }
    return true;
}

extern "C" int tb376fc_dp_cb2_slot_iova(uint32_t slot, uint64_t *outIova) {
    if (!outIova || slot >= TB376FC_DP_CB2_EXT_SLOTS) {
        return TB376FC_DP_ERR_CB2_BOUNDS;
    }
    *outIova = TB376FC_DP_CB2_EXT_IOVA_BASE + (static_cast<uint64_t>(slot) * TB376FC_DP_CB2_EXT_SLOT_BYTES);
    return TB376FC_DP_OK;
}

// ============================================================================
// 2. WCD939x wcd_usbss Page 0x04 Switch & GENI I2C SE3 (0x00a8c000)
// ============================================================================
extern "C" void tb376fc_dp_wcd_usbss_compute_rmw(
    uint8_t curReg03,
    uint8_t curReg04,
    Tb376fcOtgCcPolarity polarity,
    bool enableSbu,
    uint8_t *outReg03Disable,
    uint8_t *outReg04Select,
    uint8_t *outReg03Final) {
    // STRICT INVARIANT: NEVER touch D+/D- bits [4:3] (0x18)! Only mask SBU bits [6:5] (0x60) & [7:6] (0xc0).
    const uint8_t reg03Dis = static_cast<uint8_t>(curReg03 & static_cast<uint8_t>(~TB376FC_DP_WCD_SBU_EN_MASK));
    uint8_t selBits = TB376FC_DP_WCD_SEL_OFF;
    bool validEn = false;
    if (enableSbu) {
        if (polarity == TB376FC_OTG_CC_CC1) {
            selBits = TB376FC_DP_WCD_SEL_CC1;
            validEn = true;
        } else if (polarity == TB376FC_OTG_CC_CC2) {
            selBits = TB376FC_DP_WCD_SEL_CC2;
            validEn = true;
        }
    }
    const uint8_t reg04Sel = static_cast<uint8_t>(
        (curReg04 & static_cast<uint8_t>(~TB376FC_DP_WCD_SEL_SBU_MASK)) | selBits);
    const uint8_t reg03Fin = validEn
        ? static_cast<uint8_t>(reg03Dis | TB376FC_DP_WCD_SBU_EN_MASK)
        : reg03Dis;

    if (outReg03Disable) {
        *outReg03Disable = reg03Dis;
    }
    if (outReg04Select) {
        *outReg04Select = reg04Sel;
    }
    if (outReg03Final) {
        *outReg03Final = reg03Fin;
    }
}

extern "C" int tb376fc_dp_wcd_usbss_set_orientation(
    const Tb376fcDpI2cOps *i2c,
    Tb376fcOtgCcPolarity polarity,
    bool enableSbu,
    uint8_t *outStatusReg07) {
    if (!i2c || !i2c->readReg8 || !i2c->writeReg8) {
        return TB376FC_DP_ERR_ARG;
    }
    if (enableSbu && polarity != TB376FC_OTG_CC_CC1 && polarity != TB376FC_OTG_CC_CC2) {
        return TB376FC_DP_ERR_ARG;
    }

    const uint8_t addr = TB376FC_DP_WCD_USBSS_I2C_ADDR;
    // 1. Select Page 0x04; on enable, wake WCD939x out of standby (0x419 bit 4 = 0)
    //    and program Page 0x00 DP SBU enables (0x81[2:0]=1, 0x80[7:5]=7), matching
    //    wcd_usbss_i2c.ko wcd_usbss_switch_update (0x12b4..0x1334) while NEVER touching D+/D-!
    if (i2c->writeReg8(i2c->ctx, addr, TB376FC_DP_WCD_REG_PAGE_SEL, TB376FC_DP_WCD_PAGE_SWITCH) != 0) {
        return TB376FC_DP_ERR_I2C;
    }
    if (enableSbu) {
        uint8_t cur19 = 0U;
        if (i2c->readReg8(i2c->ctx, addr, TB376FC_DP_WCD_REG_STANDBY, &cur19) == 0 &&
            (cur19 & TB376FC_DP_WCD_STANDBY_BIT) != 0U) {
            (void)i2c->writeReg8(
                i2c->ctx, addr, TB376FC_DP_WCD_REG_STANDBY,
                static_cast<uint8_t>(cur19 & static_cast<uint8_t>(~TB376FC_DP_WCD_STANDBY_BIT)));
        }
        // Page 0x00: 0x81 mask 0x07 = 0x01, 0x80 mask 0xe0 = 0xe0 (DP SBU bias/path)
        if (i2c->writeReg8(i2c->ctx, addr, TB376FC_DP_WCD_REG_PAGE_SEL, TB376FC_DP_WCD_PAGE_CTRL) == 0) {
            uint8_t cur81 = 0U, cur80 = 0U;
            if (i2c->readReg8(i2c->ctx, addr, TB376FC_DP_WCD_REG_CTRL_81, &cur81) == 0) {
                (void)i2c->writeReg8(
                    i2c->ctx, addr, TB376FC_DP_WCD_REG_CTRL_81,
                    static_cast<uint8_t>((cur81 & static_cast<uint8_t>(~0x07U)) | 0x01U));
            }
            if (i2c->readReg8(i2c->ctx, addr, TB376FC_DP_WCD_REG_CTRL_80, &cur80) == 0) {
                (void)i2c->writeReg8(
                    i2c->ctx, addr, TB376FC_DP_WCD_REG_CTRL_80,
                    static_cast<uint8_t>(cur80 | 0xe0U));
            }
            if (i2c->writeReg8(i2c->ctx, addr, TB376FC_DP_WCD_REG_PAGE_SEL, TB376FC_DP_WCD_PAGE_SWITCH) != 0) {
                return TB376FC_DP_ERR_I2C;
            }
        }
    }
    // 2. Read current 0x403 and 0x404 (preserving D+/D- bits [4:3]!)
    uint8_t cur03 = 0U;
    uint8_t cur04 = 0U;
    if (i2c->readReg8(i2c->ctx, addr, TB376FC_DP_WCD_REG_SW_ENABLE, &cur03) != 0 ||
        i2c->readReg8(i2c->ctx, addr, TB376FC_DP_WCD_REG_SW_SELECT0, &cur04) != 0) {
        return TB376FC_DP_ERR_I2C;
    }

    uint8_t reg03Dis = 0U, reg04Sel = 0U, reg03Fin = 0U;
    tb376fc_dp_wcd_usbss_compute_rmw(cur03, cur04, polarity, enableSbu, &reg03Dis, &reg04Sel, &reg03Fin);

    // 3. Disable SBU1/2 -> Update orientation select -> Re-enable SBU1/2 if requested
    if (i2c->writeReg8(i2c->ctx, addr, TB376FC_DP_WCD_REG_SW_ENABLE, reg03Dis) != 0 ||
        i2c->writeReg8(i2c->ctx, addr, TB376FC_DP_WCD_REG_SW_SELECT0, reg04Sel) != 0 ||
        i2c->writeReg8(i2c->ctx, addr, TB376FC_DP_WCD_REG_SW_ENABLE, reg03Fin) != 0) {
        return TB376FC_DP_ERR_I2C;
    }

    // 4. Read-back verify 0x407 (SWITCH_STATUS1)
    uint8_t st07 = 0U;
    if (i2c->readReg8(i2c->ctx, addr, TB376FC_DP_WCD_REG_SW_STATUS1, &st07) != 0) {
        return TB376FC_DP_ERR_I2C;
    }
    if (outStatusReg07) {
        *outStatusReg07 = st07;
    }
    if (enableSbu) {
        const uint8_t expect = (polarity == TB376FC_OTG_CC_CC1)
            ? TB376FC_DP_WCD_STATUS_CC1
            : TB376FC_DP_WCD_STATUS_CC2;
        if ((st07 & TB376FC_DP_WCD_STATUS_MASK) != expect) {
            return TB376FC_DP_ERR_I2C;
        }
    }
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_geni_se3_enable_clocks_gpio(const Tb376fcDpMmioOps *mmio) {
    if (!mmio || !mmio->read32 || !mmio->write32) {
        return TB376FC_DP_ERR_ARG;
    }

    // 1. Ensure GPLL0 (0x00152020) is enabled before voting QUP1 branch clocks
    uint32_t gpll0 = 0U;
    if (dpSafeRead32(mmio, TB376FC_DP_GCC_GPLL0_ENA_PA, &gpll0, true) == TB376FC_DP_OK &&
        (gpll0 & UINT32_C(1)) == 0U) {
        int gRc = dpSafeWrite32(mmio, TB376FC_DP_GCC_GPLL0_ENA_PA, gpll0 | UINT32_C(1), true);
        if (gRc != TB376FC_DP_OK) {
            return gRc;
        }
        doDsb(mmio);
    }

    // 1b. Only switch GCC QUP1 SE3 RCGR (0x001182a0) to bi_tcxo when hardware DFS
    //     (CMD_DFSR 0x001182b4 bit 0) is NOT enabled! Touching CMD_RCGR[UPDATE] while
    //     DFS_EN==1 times out on SM8735P.
    uint32_t cmdDfsr = 0U;
    uint32_t rcgrCmd = 0U;
    uint32_t rcgrCfg = 0U;
    (void)dpSafeRead32(mmio, TB376FC_DP_GCC_QUP1_S3_DFSR_PA, &cmdDfsr, true);
    if ((cmdDfsr & UINT32_C(1)) == 0U &&
        dpSafeRead32(mmio, TB376FC_DP_GCC_QUP1_S3_RCGR_PA, &rcgrCmd, true) == TB376FC_DP_OK &&
        dpSafeRead32(mmio, TB376FC_DP_GCC_QUP1_S3_RCGR_PA + 0x04ULL, &rcgrCfg, true) == TB376FC_DP_OK &&
        ((rcgrCmd & kCbcrClkOff) != 0U || (rcgrCfg & UINT32_C(0x700)) != 0U)) {
        const int rcgRc = rcg2SetCfgAndUpdate(mmio, TB376FC_DP_GCC_QUP1_S3_RCGR_PA, 0U, 0U, 0U, 0U, 0U);
        if (rcgRc != TB376FC_DP_OK) {
            return rcgRc;
        }
    }

    // 1c. Enable ALL 5 GCC QUP1 wrap + SE3 clocks via APCS_VOTE1 (0x00152008):
    //     CORE_2X (bit 18), CORE (bit 19), M_AHB (bit 20), S_AHB (bit 21), S3 (bit 25)
    uint32_t vote = 0U;
    int rc = dpSafeRead32(mmio, TB376FC_DP_GCC_APCS_VOTE1_PA, &vote, true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    vote |= TB376FC_DP_GCC_VOTE_QUP1_CORE_2X_BIT |
            TB376FC_DP_GCC_VOTE_QUP1_CORE_BIT |
            TB376FC_DP_GCC_VOTE_QUP1_M_AHB_BIT |
            TB376FC_DP_GCC_VOTE_QUP1_S_AHB_BIT |
            TB376FC_DP_GCC_VOTE_QUP1_S3_BIT;
    rc = dpSafeWrite32(mmio, TB376FC_DP_GCC_APCS_VOTE1_PA, vote, true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    doDsb(mmio);

    if (pollMaskEq(mmio, TB376FC_DP_GCC_QUP1_M_AHB_CBCR_PA, kCbcrClkOff, 0U, kPollShort, 2U) != TB376FC_DP_OK ||
        pollMaskEq(mmio, TB376FC_DP_GCC_QUP1_S_AHB_CBCR_PA, kCbcrClkOff, 0U, kPollShort, 2U) != TB376FC_DP_OK ||
        pollMaskEq(mmio, TB376FC_DP_GCC_QUP1_CORE_CBCR_PA, kCbcrClkOff, 0U, kPollShort, 2U) != TB376FC_DP_OK ||
        pollMaskEq(mmio, TB376FC_DP_GCC_QUP1_CORE_2X_CBCR_PA, kCbcrClkOff, 0U, kPollShort, 2U) != TB376FC_DP_OK ||
        pollMaskEq(mmio, TB376FC_DP_GCC_QUP1_S3_CBCR_PA, kCbcrClkOff, 0U, kPollShort, 2U) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_TIMEOUT;
    }

    // 2. Configure whitelisted TLMM GPIO 60 (SDA) & GPIO 61 (SCL) via RMW preserving upper bits [31:14]:
    //    verified pinctrl-tuna.ko mux=1 (qup1_se3_l0/l1) + running.dts bias-pull-up(3) + qcom,i2c_pull(bit 13)
    const uint32_t gpioCfg = (TB376FC_DP_TLMM_QUP1_SE3_FUNC << 2U) | (UINT32_C(1) << 13U) | UINT32_C(0x3);
    uint32_t curG60 = 0U, curG61 = 0U;
    (void)dpSafeRead32(mmio, TB376FC_DP_TLMM_GPIO60_PA, &curG60, true);
    (void)dpSafeRead32(mmio, TB376FC_DP_TLMM_GPIO61_PA, &curG61, true);
    rc = dpSafeWrite32(mmio, TB376FC_DP_TLMM_GPIO60_PA, (curG60 & ~UINT32_C(0x3fff)) | gpioCfg, true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    rc = dpSafeWrite32(mmio, TB376FC_DP_TLMM_GPIO61_PA, (curG61 & ~UINT32_C(0x3fff)) | gpioCfg, true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    doDsb(mmio);

    // 3. CRITICAL XPU/GSI SAFETY GATE: Check GENI_IF_DISABLE_RO (+0x064) & GENI_FW_REVISION_RO (+0x068)
    //    BEFORE touching DMA_MODE_EN / packing / FIFO registers!
    //    On TB376FC SM8735P, QUPv3_1 GPI-DMA SEs have GENI_IF_DISABLE_RO bit 0 == 1 (GSI-only),
    //    and writing FIFO MMIO on a GSI-locked SE causes an immediate SoC XPU/NOC hard-reset!
    const uint64_t seBase = TB376FC_DP_QUPV3_SE3_I2C_PA;
    uint32_t ifDis = 0U;
    uint32_t fwRev = 0U;
    rc = dpSafeRead32(mmio, seBase + kGeniIfDisableRo, &ifDis, true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    if ((ifDis & kGeniFifoIfDisable) != 0U) {
        return TB376FC_DP_ERR_NOT_READY;
    }
    rc = dpSafeRead32(mmio, seBase + kGeniFwRevisionRo, &fwRev, true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    if (fwRev != 0U && ((fwRev >> kGeniFwProtoShift) & kGeniFwProtoMask) != kGeniFwProtoI2c) {
        return TB376FC_DP_ERR_NOT_READY;
    }

    // 4. Configure GENI SE3 (0x00a8c000) FIFO mode, 4x8-bit MSB-first I2C packing & 100 kHz SCL timing
    uint32_t geniSt = 0U;
    if (dpSafeRead32(mmio, seBase + kGeniStatus, &geniSt, true) == TB376FC_DP_OK && (geniSt & 1U) != 0U) {
        geniI2cCancel(mmio);
    }
    (void)dpSafeWrite32(mmio, seBase + kGeniDmaModeEn, 0U, true);
    (void)dpSafeWrite32(mmio, seBase + kGeniTxPackingCfg0, kGeniI2cPack4x8MsbCfg0, true);
    (void)dpSafeWrite32(mmio, seBase + kGeniTxPackingCfg1, kGeniI2cPack4x8MsbCfg1, true);
    (void)dpSafeWrite32(mmio, seBase + kGeniRxPackingCfg0, kGeniI2cPack4x8MsbCfg0, true);
    (void)dpSafeWrite32(mmio, seBase + kGeniRxPackingCfg1, kGeniI2cPack4x8MsbCfg1, true);
    uint32_t serClk = 0U;
    uint32_t sclCnt = 0U;
    (void)dpSafeRead32(mmio, seBase + kGeniSerMClkCfg, &serClk, true);
    (void)dpSafeRead32(mmio, seBase + kGeniI2cSclCounters, &sclCnt, true);
    if ((serClk & 1U) == 0U || sclCnt == 0U) {
        (void)dpSafeWrite32(mmio, seBase + kGeniSerMClkCfg, kGeniI2c100kSerClkCfg, true);
        (void)dpSafeWrite32(mmio, seBase + kGeniI2cSclCounters, kGeniI2c100kSclCnt, true);
    }
    (void)dpSafeWrite32(mmio, seBase + kGeniMIrqClear, UINT32_C(0xffffffff), true);
    doDsb(mmio);
    return TB376FC_DP_OK;
}

// ----------------------------------------------------------------------------
// XPU-Safe Open-Drain TLMM GPIO 60 (SDA) / GPIO 61 (SCL) Bit-Bang I2C Master
//   - Proven 100% XPU-safe on TB376FC SM8735P (same pattern as AW882xx
//     on GPIO 12/13 when QUPv3_1 SE has GENI_IF_DISABLE_RO=1 GSI-only firmware).
//   - ZERO touches to 0x00a8c000 GENI FIFO/GSI MMIO!
//   - Strictly open-drain (OE=1/OUT=0 for LOW; OE=0/PULL-UP+I2C_PULL for HIGH),
//     preserves TLMM upper bits [31:10], supports SCL clock stretching & 9-pulse
//     stuck-SDA bus recovery, and restores original GPIO 60/61 CFG on every exit.
// ----------------------------------------------------------------------------
namespace {

struct DpGpioI2cCtx {
    const Tb376fcDpMmioOps *mmio;
    bool     sdaSaved;
    bool     sclSaved;
    uint32_t origSdaCfg;
    uint32_t origSclCfg;
    uint32_t sdaInCfg;
    uint32_t sclInCfg;
    uint32_t sdaOutCfg;
    uint32_t sclOutCfg;
};

int dpBbSdaLow(const DpGpioI2cCtx *b) {
    int rc = dpSafeWrite32(b->mmio, TB376FC_DP_TLMM_GPIO60_PA + 0x04ULL, 0U, true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    rc = dpSafeWrite32(b->mmio, TB376FC_DP_TLMM_GPIO60_PA, b->sdaOutCfg, true);
    doDsb(b->mmio);
    return rc;
}

int dpBbSdaHigh(const DpGpioI2cCtx *b) {
    const int rc = dpSafeWrite32(b->mmio, TB376FC_DP_TLMM_GPIO60_PA, b->sdaInCfg, true);
    doDsb(b->mmio);
    return rc;
}

bool dpBbSdaRead(const DpGpioI2cCtx *b) {
    uint32_t v = 0U;
    if (dpSafeRead32(b->mmio, TB376FC_DP_TLMM_GPIO60_PA + 0x04ULL, &v, true) != TB376FC_DP_OK) {
        return false;
    }
    return (v & UINT32_C(1)) != 0U;
}

int dpBbSclLow(const DpGpioI2cCtx *b) {
    int rc = dpSafeWrite32(b->mmio, TB376FC_DP_TLMM_GPIO61_PA + 0x04ULL, 0U, true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    rc = dpSafeWrite32(b->mmio, TB376FC_DP_TLMM_GPIO61_PA, b->sclOutCfg, true);
    doDsb(b->mmio);
    return rc;
}

bool dpBbSclHigh(const DpGpioI2cCtx *b) {
    if (dpSafeWrite32(b->mmio, TB376FC_DP_TLMM_GPIO61_PA, b->sclInCfg, true) != TB376FC_DP_OK) {
        return false;
    }
    doDsb(b->mmio);
    for (uint32_t k = 0U; k < 400U; ++k) {
        uint32_t v = 0U;
        if (dpSafeRead32(b->mmio, TB376FC_DP_TLMM_GPIO61_PA + 0x04ULL, &v, true) == TB376FC_DP_OK &&
            (v & UINT32_C(1)) != 0U) {
            return true;
        }
        doUdelay(b->mmio, 5U);
    }
    return false;
}

bool dpBbStart(const DpGpioI2cCtx *b) {
    if (dpBbSdaHigh(b) != TB376FC_DP_OK || !dpBbSclHigh(b)) {
        return false;
    }
    doUdelay(b->mmio, 6U);
    if (dpBbSdaLow(b) != TB376FC_DP_OK) {
        return false;
    }
    doUdelay(b->mmio, 6U);
    if (dpBbSclLow(b) != TB376FC_DP_OK) {
        return false;
    }
    doUdelay(b->mmio, 6U);
    return true;
}

void dpBbStop(const DpGpioI2cCtx *b) {
    (void)dpBbSdaLow(b);
    doUdelay(b->mmio, 6U);
    (void)dpBbSclHigh(b);
    doUdelay(b->mmio, 6U);
    (void)dpBbSdaHigh(b);
    doUdelay(b->mmio, 6U);
}

bool dpBbWriteByte(const DpGpioI2cCtx *b, uint8_t byte) {
    for (int bit = 7; bit >= 0; --bit) {
        if (((byte >> static_cast<unsigned>(bit)) & 1U) != 0U) {
            if (dpBbSdaHigh(b) != TB376FC_DP_OK) {
                return false;
            }
        } else {
            if (dpBbSdaLow(b) != TB376FC_DP_OK) {
                return false;
            }
        }
        doUdelay(b->mmio, 5U);
        if (!dpBbSclHigh(b)) {
            return false;
        }
        doUdelay(b->mmio, 5U);
        if (dpBbSclLow(b) != TB376FC_DP_OK) {
            return false;
        }
        doUdelay(b->mmio, 5U);
    }
    // Release SDA for slave ACK (LOW = ACK, HIGH = NACK)
    if (dpBbSdaHigh(b) != TB376FC_DP_OK) {
        return false;
    }
    doUdelay(b->mmio, 5U);
    if (!dpBbSclHigh(b)) {
        return false;
    }
    doUdelay(b->mmio, 5U);
    const bool ack = !dpBbSdaRead(b);
    (void)dpBbSclLow(b);
    doUdelay(b->mmio, 5U);
    return ack;
}

bool dpBbReadByte(const DpGpioI2cCtx *b, bool sendAck, uint8_t *outByte) {
    uint8_t val = 0U;
    if (dpBbSdaHigh(b) != TB376FC_DP_OK) {
        return false;
    }
    for (int bit = 7; bit >= 0; --bit) {
        doUdelay(b->mmio, 5U);
        if (!dpBbSclHigh(b)) {
            return false;
        }
        doUdelay(b->mmio, 5U);
        if (dpBbSdaRead(b)) {
            val |= static_cast<uint8_t>(1U << static_cast<unsigned>(bit));
        }
        if (dpBbSclLow(b) != TB376FC_DP_OK) {
            return false;
        }
    }
    if (sendAck) {
        (void)dpBbSdaLow(b);
    } else {
        (void)dpBbSdaHigh(b);
    }
    doUdelay(b->mmio, 5U);
    if (!dpBbSclHigh(b)) {
        return false;
    }
    doUdelay(b->mmio, 5U);
    (void)dpBbSclLow(b);
    (void)dpBbSdaHigh(b);
    doUdelay(b->mmio, 5U);
    *outByte = val;
    return true;
}

int dpBbInit(const Tb376fcDpMmioOps *mmio, DpGpioI2cCtx *b) {
    dpZeroMem(b, sizeof(*b));
    b->mmio = mmio;
    int rc = dpSafeRead32(mmio, TB376FC_DP_TLMM_GPIO60_PA, &b->origSdaCfg, true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    b->sdaSaved = true;
    rc = dpSafeRead32(mmio, TB376FC_DP_TLMM_GPIO61_PA, &b->origSclCfg, true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    b->sclSaved = true;
    // Preserve upper TLMM bits [31:10] AND DRV_STRENGTH [8:6] (mask ~0x23f = 0xfffffdc0),
    // matching live-proven Aw882xx::odBegin; keep I2C_PULL (1<<13) on BOTH InCfg & OutCfg
    // and pre-latch +0x04 = 0 before toggling OE for glitch-free open-drain LOW.
    constexpr uint32_t kTlmmKeepMask = ~UINT32_C(0x23f);
    constexpr uint32_t kTlmmI2cPull  = (UINT32_C(1) << 13U);
    constexpr uint32_t kTlmmOe       = (UINT32_C(1) << 9U);
    b->sdaInCfg  = (b->origSdaCfg & kTlmmKeepMask) | kTlmmI2cPull | UINT32_C(0x3);
    b->sclInCfg  = (b->origSclCfg & kTlmmKeepMask) | kTlmmI2cPull | UINT32_C(0x3);
    b->sdaOutCfg = (b->origSdaCfg & kTlmmKeepMask) | kTlmmI2cPull | kTlmmOe;
    b->sclOutCfg = (b->origSclCfg & kTlmmKeepMask) | kTlmmI2cPull | kTlmmOe;
    (void)dpSafeWrite32(mmio, TB376FC_DP_TLMM_GPIO60_PA + 0x04ULL, 0U, true);
    (void)dpSafeWrite32(mmio, TB376FC_DP_TLMM_GPIO61_PA + 0x04ULL, 0U, true);

    // Release bus idle; if SDA is held LOW by a wedged slave, clock up to 9 SCL pulses + STOP
    (void)dpBbSdaHigh(b);
    if (!dpBbSclHigh(b)) {
        return TB376FC_DP_ERR_I2C;
    }
    doUdelay(mmio, 6U);
    if (!dpBbSdaRead(b)) {
        for (uint32_t p = 0U; p < 9U && !dpBbSdaRead(b); ++p) {
            (void)dpBbSclLow(b);
            doUdelay(mmio, 6U);
            (void)dpBbSclHigh(b);
            doUdelay(mmio, 6U);
        }
        dpBbStop(b);
    }
    return TB376FC_DP_OK;
}

void dpBbRestore(const DpGpioI2cCtx *b) {
    if (!b || !b->mmio) {
        return;
    }
    if (b->sdaSaved) {
        (void)dpSafeWrite32(b->mmio, TB376FC_DP_TLMM_GPIO60_PA, b->origSdaCfg, true);
    }
    if (b->sclSaved) {
        (void)dpSafeWrite32(b->mmio, TB376FC_DP_TLMM_GPIO61_PA, b->origSclCfg, true);
    }
    if (b->sdaSaved || b->sclSaved) {
        doDsb(b->mmio);
    }
}

} // namespace

extern "C" int tb376fc_dp_gpio_i2c_write_reg8(
    const Tb376fcDpMmioOps *mmio,
    uint8_t slaveAddr,
    uint8_t reg,
    uint8_t val) {
    if (!mmio || !mmio->read32 || !mmio->write32 || (slaveAddr & 0x80U) != 0U) {
        return TB376FC_DP_ERR_ARG;
    }
    DpGpioI2cCtx b;
    int rc = dpBbInit(mmio, &b);
    if (rc != TB376FC_DP_OK) {
        dpBbRestore(&b);
        return rc;
    }
    const bool ok = dpBbStart(&b) &&
                    dpBbWriteByte(&b, static_cast<uint8_t>(slaveAddr << 1U)) &&
                    dpBbWriteByte(&b, reg) &&
                    dpBbWriteByte(&b, val);
    dpBbStop(&b);
    dpBbRestore(&b);
    return ok ? TB376FC_DP_OK : TB376FC_DP_ERR_I2C;
}

extern "C" int tb376fc_dp_gpio_i2c_read_reg8(
    const Tb376fcDpMmioOps *mmio,
    uint8_t slaveAddr,
    uint8_t reg,
    uint8_t *outVal) {
    if (!mmio || !mmio->read32 || !mmio->write32 || !outVal || (slaveAddr & 0x80U) != 0U) {
        return TB376FC_DP_ERR_ARG;
    }
    *outVal = 0U;
    DpGpioI2cCtx b;
    int rc = dpBbInit(mmio, &b);
    if (rc != TB376FC_DP_OK) {
        dpBbRestore(&b);
        return rc;
    }
    uint8_t got = 0U;
    const bool ok = dpBbStart(&b) &&
                    dpBbWriteByte(&b, static_cast<uint8_t>(slaveAddr << 1U)) &&
                    dpBbWriteByte(&b, reg) &&
                    dpBbStart(&b) &&
                    dpBbWriteByte(&b, static_cast<uint8_t>((slaveAddr << 1U) | 1U)) &&
                    dpBbReadByte(&b, false, &got);
    dpBbStop(&b);
    dpBbRestore(&b);
    if (!ok) {
        return TB376FC_DP_ERR_I2C;
    }
    *outVal = got;
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_geni_i2c_write_reg8(
    const Tb376fcDpMmioOps *mmio,
    uint8_t slaveAddr,
    uint8_t reg,
    uint8_t val) {
    const uint8_t payload[2] = { reg, val };
    return geniI2cWriteBytes(mmio, slaveAddr, payload, 2U, false);
}

extern "C" int tb376fc_dp_geni_i2c_read_reg8(
    const Tb376fcDpMmioOps *mmio,
    uint8_t slaveAddr,
    uint8_t reg,
    uint8_t *outVal) {
    if (!mmio || !mmio->read32 || !mmio->write32 || !outVal || (slaveAddr & 0x80U) != 0U) {
        return TB376FC_DP_ERR_ARG;
    }
    *outVal = 0U;
    int rc = geniI2cWriteBytes(mmio, slaveAddr, &reg, 1U, true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }

    const uint64_t base = TB376FC_DP_QUPV3_SE3_I2C_PA;
    rc = dpSafeWrite32(mmio, base + kGeniMIrqClear, UINT32_C(0xffffffff), true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    rc = dpSafeWrite32(mmio, base + kGeniI2cRxTransLen, 1U, true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    const uint32_t cmd = (kGeniI2cOpRead << kGeniMOpcodeShift) |
                         ((static_cast<uint32_t>(slaveAddr) & 0x7fU) << kGeniSlvAddrShift);
    rc = dpSafeWrite32(mmio, base + kGeniMCmd0, cmd, true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    doDsb(mmio);

    for (uint32_t iter = 0U; iter < kPollShort; ++iter) {
        uint32_t irq = 0U;
        rc = dpSafeRead32(mmio, base + kGeniMIrqStatus, &irq, true);
        if (rc != TB376FC_DP_OK) {
            return rc;
        }
        if ((irq & kGeniMIrqErrors) != 0U) {
            geniI2cCancel(mmio);
            return TB376FC_DP_ERR_I2C;
        }
        if ((irq & (kGeniMIrqCmdDone | kGeniMIrqRxLast | kGeniMIrqRxWm)) != 0U) {
            uint32_t rxStatus = 0U;
            uint32_t rxWord = 0U;
            if (dpSafeRead32(mmio, base + kGeniRxFifoStatus, &rxStatus, true) == TB376FC_DP_OK &&
                ((rxStatus & UINT32_C(0x01ffffff)) != 0U || (irq & kGeniMIrqCmdDone) != 0U)) {
                rc = dpSafeRead32(mmio, base + kGeniRxFifo0, &rxWord, true);
                if (rc != TB376FC_DP_OK) {
                    return rc;
                }
                *outVal = static_cast<uint8_t>(rxWord & 0xffU);
                (void)dpSafeWrite32(mmio, base + kGeniMIrqClear, irq, true);
                doDsb(mmio);
                return TB376FC_DP_OK;
            }
        }
        doUdelay(mmio, 10U);
    }
    geniI2cCancel(mmio);
    return TB376FC_DP_ERR_TIMEOUT;
}

// ============================================================================
// 3. Oryon-Safe Apps RSC DRV2 (0x17a20000) RPMh Active TCS Sender & Clocks / GDSC / TCSRCC
// ============================================================================
#ifndef TB376FC_RPMH_DRV2_LOCK_DECLARED
#define TB376FC_RPMH_DRV2_LOCK_DECLARED 1
extern "C" {
#if defined(__APPLE__)
extern void tb376fc_rpmh_drv2_lock(void) __attribute__((weak_import));
extern void tb376fc_rpmh_drv2_unlock(void) __attribute__((weak_import));
#else
extern void tb376fc_rpmh_drv2_lock(void) __attribute__((weak));
extern void tb376fc_rpmh_drv2_unlock(void) __attribute__((weak));
#endif
}
#endif

namespace {

constexpr uint32_t kDpRpmhTcsOffset        = UINT32_C(0x00000d00);
constexpr uint32_t kDpRpmhTcsDistance      = UINT32_C(0x000002a0);
constexpr uint32_t kDpRpmhActiveTcsCount   = UINT32_C(3); // SM8735P Apps RSC DRV2 has 3 active TCS (0..2)
constexpr uint32_t kDpRpmhIrqEnOff         = UINT32_C(0x00000d00);
constexpr uint32_t kDpRpmhIrqStatOff       = UINT32_C(0x00000d04);
constexpr uint32_t kDpRpmhIrqClrOff        = UINT32_C(0x00000d08);
constexpr uint32_t kDpRpmhMsgWriteWait     = UINT32_C(0x00010108);
constexpr uint32_t kDpRpmhTcsCtrlSync      = (UINT32_C(1) << 16);
constexpr uint32_t kDpRpmhTcsCtrlTrigger   = (UINT32_C(1) << 24);
constexpr uint32_t kDpRpmhCmdStatIssued    = (UINT32_C(1) << 8);
constexpr uint32_t kDpRpmhCmdStatCompl     = (UINT32_C(1) << 16);

bool dpRpmhValidateCmd(uint32_t addr, uint32_t data) {
    // STRICT WHITELIST: ONLY LDOB3 (enable 912..950 mV HPM), LDOB7 (enable 1800 mV HPM),
    // or QUP1/CN0/SN0 BCM active votes. NEVER allow disabling LDOB3/LDOB7 or touching LDOB2/LDOB4!
    if (addr == TB376FC_DP_RPMH_VRM_LDOB3_ADDR + TB376FC_DP_RPMH_VRM_VOLT_OFF) {
        return (data >= TB376FC_DP_RPMH_LDOB3_MIN_MV && data <= TB376FC_DP_RPMH_LDOB3_MAX_MV);
    }
    if (addr == TB376FC_DP_RPMH_VRM_LDOB3_ADDR + TB376FC_DP_RPMH_VRM_ENABLE_OFF) {
        return (data == 1U);
    }
    if (addr == TB376FC_DP_RPMH_VRM_LDOB3_ADDR + TB376FC_DP_RPMH_VRM_MODE_OFF) {
        return (data == TB376FC_DP_RPMH_VRM_MODE_HPM);
    }
    if (addr == TB376FC_DP_RPMH_VRM_LDOB7_ADDR + TB376FC_DP_RPMH_VRM_VOLT_OFF) {
        return (data == 1800U);
    }
    if (addr == TB376FC_DP_RPMH_VRM_LDOB7_ADDR + TB376FC_DP_RPMH_VRM_ENABLE_OFF) {
        return (data == 1U);
    }
    if (addr == TB376FC_DP_RPMH_VRM_LDOB7_ADDR + TB376FC_DP_RPMH_VRM_MODE_OFF) {
        return (data == TB376FC_DP_RPMH_VRM_MODE_HPM);
    }
    if (addr == TB376FC_DP_RPMH_BCM_QUP1_ADDR ||
        addr == TB376FC_DP_RPMH_BCM_CN0_ADDR ||
        addr == TB376FC_DP_RPMH_BCM_SN0_ADDR) {
        return (data != 0U);
    }
    return false;
}

bool dpRpmhWaitEq(const Tb376fcDpMmioOps *mmio, uint64_t pa, uint32_t expected, uint32_t maxTries) {
    for (uint32_t i = 0U; i < maxTries; ++i) {
        uint32_t v = 0U;
        if (dpSafeRead32(mmio, pa, &v, true) == TB376FC_DP_OK && v == expected) {
            return true;
        }
        doUdelay(mmio, 1U);
    }
    return false;
}

static int dpRpmhSendActiveBatchLocked(
    const Tb376fcDpMmioOps *mmio,
    const uint32_t *addrs,
    const uint32_t *datas,
    uint32_t count) {
    uint32_t rscId = 0U;
    if (dpSafeRead32(mmio, TB376FC_DP_RPMH_DRV2_PA, &rscId, true) != TB376FC_DP_OK ||
        rscId == 0U || rscId == UINT32_C(0xffffffff)) {
        return TB376FC_DP_ERR_MMIO;
    }
    const bool v3 = (((rscId >> 16U) & 0xffU) > 2U);
    const uint32_t cmdStride  = v3 ? UINT32_C(0x18) : UINT32_C(0x14);
    const uint32_t waitOff    = v3 ? UINT32_C(0x20) : UINT32_C(0x10);
    const uint32_t ctrlOff    = v3 ? UINT32_C(0x24) : UINT32_C(0x14);
    const uint32_t statOff    = v3 ? UINT32_C(0x28) : UINT32_C(0x18);
    const uint32_t cmdEnOff   = v3 ? UINT32_C(0x2c) : UINT32_C(0x1c);
    const uint32_t msgIdOff   = v3 ? UINT32_C(0x34) : UINT32_C(0x30);
    const uint32_t addrOff    = v3 ? UINT32_C(0x38) : UINT32_C(0x34);
    const uint32_t dataOff    = v3 ? UINT32_C(0x3c) : UINT32_C(0x38);
    const uint32_t cmdStatOff = v3 ? UINT32_C(0x40) : UINT32_C(0x3c);

    // 1. Scan all 3 active TCS slots (0..2) with retry wait:
    //    first 100 tries (1 ms) require IDLE && !TRIGGER; after 1 ms allow reclaiming an IDLE slot
    //    left with stale bootloader TRIGGER=1 (matching live-proven SM8735P Camera DRV2 sender).
    const uint64_t tcsRoot = TB376FC_DP_RPMH_DRV2_PA + kDpRpmhTcsOffset;
    uint32_t chosen = 0U;
    bool found = false;
    for (uint32_t tries = 0U; tries < 200U && !found; ++tries) {
        const bool requireTriggerClear = (tries < 100U);
        for (uint32_t t = 0U; t < kDpRpmhActiveTcsCount; ++t) {
            const uint64_t tb = tcsRoot + (static_cast<uint64_t>(t) * kDpRpmhTcsDistance);
            uint32_t st = 0U;
            uint32_t ct = 0U;
            if (dpSafeRead32(mmio, tb + statOff, &st, true) == TB376FC_DP_OK &&
                (st & UINT32_C(1)) != 0U &&
                dpSafeRead32(mmio, tb + ctrlOff, &ct, true) == TB376FC_DP_OK &&
                (!requireTriggerClear || (ct & kDpRpmhTcsCtrlTrigger) == 0U)) {
                chosen = t;
                found = true;
                break;
            }
        }
        if (!found) {
            doUdelay(mmio, 10U);
        }
    }
    if (!found) {
        return TB376FC_DP_ERR_TIMEOUT;
    }

    const uint64_t tb = tcsRoot + (static_cast<uint64_t>(chosen) * kDpRpmhTcsDistance);
    const uint32_t tmask = UINT32_C(1) << chosen;
    uint32_t origIrq = 0U;
    (void)dpSafeRead32(mmio, TB376FC_DP_RPMH_DRV2_PA + kDpRpmhIrqEnOff, &origIrq, true);
    auto restoreIrqBit = [mmio, tmask, origIrq]() {
        uint32_t curIrq = origIrq;
        (void)dpSafeRead32(mmio, TB376FC_DP_RPMH_DRV2_PA + kDpRpmhIrqEnOff, &curIrq, true);
        const uint32_t restored = (curIrq & ~tmask) | (origIrq & tmask);
        (void)dpSafeWrite32(mmio, TB376FC_DP_RPMH_DRV2_PA + kDpRpmhIrqEnOff, restored, true);
    };

    // If reclaiming an IDLE slot with stale bootloader TRIGGER/SYNC set, clear them cleanly first.
    uint32_t preCtrl = 0U;
    if (dpSafeRead32(mmio, tb + ctrlOff, &preCtrl, true) == TB376FC_DP_OK &&
        (preCtrl & (kDpRpmhTcsCtrlTrigger | kDpRpmhTcsCtrlSync)) != 0U) {
        const uint32_t preClrTrig = preCtrl & ~kDpRpmhTcsCtrlTrigger;
        const uint32_t preClrBoth = preCtrl & ~(kDpRpmhTcsCtrlTrigger | kDpRpmhTcsCtrlSync);
        (void)dpSafeWrite32(mmio, tb + ctrlOff, preClrTrig, true);
        (void)dpRpmhWaitEq(mmio, tb + ctrlOff, preClrTrig, kPollShort);
        (void)dpSafeWrite32(mmio, tb + ctrlOff, preClrBoth, true);
        (void)dpRpmhWaitEq(mmio, tb + ctrlOff, preClrBoth, kPollShort);
    }

    if (dpSafeWrite32(mmio, tb + cmdEnOff, 0U, true) != TB376FC_DP_OK ||
        !dpRpmhWaitEq(mmio, tb + cmdEnOff, 0U, kPollShort) ||
        dpSafeWrite32(mmio, tb + waitOff, 0U, true) != TB376FC_DP_OK ||
        !dpRpmhWaitEq(mmio, tb + waitOff, 0U, kPollShort)) {
        return TB376FC_DP_ERR_TIMEOUT;
    }
    (void)dpSafeWrite32(mmio, TB376FC_DP_RPMH_DRV2_PA + kDpRpmhIrqEnOff, origIrq & ~tmask, true);
    (void)dpSafeWrite32(mmio, TB376FC_DP_RPMH_DRV2_PA + kDpRpmhIrqClrOff, tmask, true);

    uint32_t enMask = 0U;
    for (uint32_t i = 0U; i < count; ++i) {
        const uint64_t cb = tb + (static_cast<uint64_t>(i) * cmdStride);
        if (dpSafeWrite32(mmio, cb + msgIdOff, kDpRpmhMsgWriteWait, true) != TB376FC_DP_OK ||
            dpSafeWrite32(mmio, cb + addrOff, addrs[i], true) != TB376FC_DP_OK ||
            dpSafeWrite32(mmio, cb + dataOff, datas[i], true) != TB376FC_DP_OK) {
            restoreIrqBit();
            return TB376FC_DP_ERR_MMIO;
        }
        enMask |= (UINT32_C(1) << i);
    }
    if (dpSafeWrite32(mmio, tb + waitOff, enMask, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, tb + cmdEnOff, enMask, true) != TB376FC_DP_OK) {
        restoreIrqBit();
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);

    // 2. Verified qcom_rpmh.ko __tcs_set_trigger(true) sequence with readback waits
    uint32_t ctrlOrig = 0U;
    (void)dpSafeRead32(mmio, tb + ctrlOff, &ctrlOrig, true);
    const uint32_t clrTrig = ctrlOrig & ~kDpRpmhTcsCtrlTrigger;
    const uint32_t clrBoth = ctrlOrig & ~(kDpRpmhTcsCtrlTrigger | kDpRpmhTcsCtrlSync);
    (void)dpSafeWrite32(mmio, tb + ctrlOff, clrTrig, true);
    (void)dpRpmhWaitEq(mmio, tb + ctrlOff, clrTrig, kPollShort);
    (void)dpSafeWrite32(mmio, tb + ctrlOff, clrBoth, true);
    (void)dpRpmhWaitEq(mmio, tb + ctrlOff, clrBoth, kPollShort);
    (void)dpSafeWrite32(mmio, tb + ctrlOff, kDpRpmhTcsCtrlSync, true);
    (void)dpRpmhWaitEq(mmio, tb + ctrlOff, kDpRpmhTcsCtrlSync, kPollShort);
    doDsb(mmio);
    if (dpSafeWrite32(mmio, tb + ctrlOff, kDpRpmhTcsCtrlSync | kDpRpmhTcsCtrlTrigger, true) != TB376FC_DP_OK) {
        restoreIrqBit();
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);

    // 3. Mandatory 20 us post-TRIGGER delay (~384 XO cycles) before first TCS_STATUS poll
    //    so fast 3.2 GHz Oryon cores NEVER read stale TCS_STATUS==1 IDLE and corrupt in-flight VRM!
    doUdelay(mmio, 20U);

    bool done = false;
    uint32_t lastIrq = 0U;
    for (uint32_t tries = 0U; tries < kPollShort; ++tries) {
        (void)dpSafeRead32(mmio, TB376FC_DP_RPMH_DRV2_PA + kDpRpmhIrqStatOff, &lastIrq, true);
        uint32_t st = 0U;
        if (dpSafeRead32(mmio, tb + statOff, &st, true) == TB376FC_DP_OK && (st & UINT32_C(1)) != 0U) {
            bool allSettled = true;
            uint32_t complCnt = 0U;
            for (uint32_t i = 0U; i < count; ++i) {
                uint32_t cst = 0U;
                const uint64_t cb = tb + (static_cast<uint64_t>(i) * cmdStride);
                if (dpSafeRead32(mmio, cb + cmdStatOff, &cst, true) == TB376FC_DP_OK) {
                    if ((cst & (kDpRpmhCmdStatIssued | kDpRpmhCmdStatCompl)) == kDpRpmhCmdStatIssued) {
                        allSettled = false;
                        break;
                    }
                    if ((cst & kDpRpmhCmdStatCompl) != 0U) {
                        complCnt += 1U;
                    }
                }
            }
            // Match live-proven sdcard Apps RSC DRV2 sender: require positive completion evidence
            // (DRV_IRQ_STATUS[tcs] != 0 OR all slots COMPL=1, with 500 us fallback) before teardown!
            const bool confirmed = ((lastIrq & tmask) != 0U) || (complCnt == count) || (tries >= 50U);
            if (allSettled && confirmed) {
                doUdelay(mmio, 5U);
                uint32_t st2 = 0U;
                if (dpSafeRead32(mmio, tb + statOff, &st2, true) == TB376FC_DP_OK && (st2 & UINT32_C(1)) != 0U) {
                    done = true;
                    break;
                }
            }
        }
        doUdelay(mmio, 10U);
    }

    // 4. Verified qcom_rpmh.ko tcs_tx_done teardown: clear TRIGGER/SYNC, CMD_EN=0, WAIT=0, IRQ_CLR
    if (done) {
        uint32_t curCtrl = 0U;
        (void)dpSafeRead32(mmio, tb + ctrlOff, &curCtrl, true);
        const uint32_t tdTrig = curCtrl & ~kDpRpmhTcsCtrlTrigger;
        const uint32_t tdBoth = curCtrl & ~(kDpRpmhTcsCtrlTrigger | kDpRpmhTcsCtrlSync);
        (void)dpSafeWrite32(mmio, tb + ctrlOff, tdTrig, true);
        (void)dpRpmhWaitEq(mmio, tb + ctrlOff, tdTrig, kPollShort);
        (void)dpSafeWrite32(mmio, tb + ctrlOff, tdBoth, true);
        (void)dpRpmhWaitEq(mmio, tb + ctrlOff, tdBoth, kPollShort);
        (void)dpSafeWrite32(mmio, tb + cmdEnOff, 0U, true);
        (void)dpRpmhWaitEq(mmio, tb + cmdEnOff, 0U, kPollShort);
        (void)dpSafeWrite32(mmio, tb + waitOff, 0U, true);
        (void)dpRpmhWaitEq(mmio, tb + waitOff, 0U, kPollShort);
    }
    (void)dpSafeWrite32(mmio, TB376FC_DP_RPMH_DRV2_PA + kDpRpmhIrqClrOff, tmask, true);
    restoreIrqBit();
    doDsb(mmio);
    return done ? TB376FC_DP_OK : TB376FC_DP_ERR_TIMEOUT;
}

} // namespace

extern "C" int tb376fc_dp_rpmh_send_active_batch(
    const Tb376fcDpMmioOps *mmio,
    const uint32_t *addrs,
    const uint32_t *datas,
    uint32_t count) {
    if (!mmio || !mmio->read32 || !mmio->write32 || !addrs || !datas || count == 0U || count > 4U) {
        return TB376FC_DP_ERR_ARG;
    }
    for (uint32_t i = 0U; i < count; ++i) {
        if (!dpRpmhValidateCmd(addrs[i], datas[i])) {
            return TB376FC_DP_ERR_FORBIDDEN_RAIL;
        }
    }
    if (&tb376fc_rpmh_drv2_lock != nullptr) {
        tb376fc_rpmh_drv2_lock();
    }
    const int rc = dpRpmhSendActiveBatchLocked(mmio, addrs, datas, count);
    if (&tb376fc_rpmh_drv2_unlock != nullptr) {
        tb376fc_rpmh_drv2_unlock();
    }
    return rc;
}

extern "C" int tb376fc_dp_rpmh_vote_vrm_mmio(
    const Tb376fcDpMmioOps *mmio,
    uint32_t vrmAddr,
    uint32_t voltageMv,
    bool enable,
    uint32_t mode) {
    if (!mmio || !tb376fc_dp_is_valid_rpmh_vote(vrmAddr, voltageMv, enable)) {
        return TB376FC_DP_ERR_FORBIDDEN_RAIL;
    }
    // Stock Android apps_rsc-drv-2.log & qcom-rpmh-regulator proven SM8735P VRM sequence:
    // NEVER pack 2 VRM (0x4xxxx) commands into one Active TCS! Issue VOLT (+0x00), MODE (+0x08),
    // and ENABLE (+0x04 = 1) as 3 separate 1-cmd Active TCS transactions (n=0 only), each with
    // paired STEP VRM_CMD ENTER/EXIT breadcrumbs so any fault pinpoints the exact VRM command.
    const uint32_t addrs[3] = {
        vrmAddr + TB376FC_DP_RPMH_VRM_VOLT_OFF,
        vrmAddr + TB376FC_DP_RPMH_VRM_MODE_OFF,
        vrmAddr + TB376FC_DP_RPMH_VRM_ENABLE_OFF
    };
    const uint32_t datas[3] = {
        voltageMv,
        mode,
        1U
    };
    for (uint32_t i = 0U; i < 3U; ++i) {
        dpStepLog(TB376FC_DP_STEP_VRM_CMD, false, 0, addrs[i], datas[i]);
        const int rc = tb376fc_dp_rpmh_send_active_batch(mmio, &addrs[i], &datas[i], 1U);
        dpStepLog(TB376FC_DP_STEP_VRM_CMD, true, rc, addrs[i], datas[i]);
        if (rc != TB376FC_DP_OK) {
            return rc;
        }
        if (i < 2U) {
            doUdelay(mmio, 200U);
        }
    }
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_rpmh_vote_vrm_enable_only_mmio(
    const Tb376fcDpMmioOps *mmio,
    uint32_t vrmAddr) {
    if (!mmio) {
        return TB376FC_DP_ERR_ARG;
    }
    if (vrmAddr != TB376FC_DP_RPMH_VRM_LDOB3_ADDR &&
        vrmAddr != TB376FC_DP_RPMH_VRM_LDOB7_ADDR) {
        return TB376FC_DP_ERR_FORBIDDEN_RAIL;
    }
    const uint32_t enAddr = vrmAddr + TB376FC_DP_RPMH_VRM_ENABLE_OFF;
    const uint32_t enData = 1U;
    dpStepLog(TB376FC_DP_STEP_VRM_CMD, false, 0, enAddr, enData);
    const int rc = tb376fc_dp_rpmh_send_active_batch(mmio, &enAddr, &enData, 1U);
    dpStepLog(TB376FC_DP_STEP_VRM_CMD, true, rc, enAddr, enData);
    return rc;
}

extern "C" int tb376fc_dp_rpmh_vote_ldob3(
    const Tb376fcDpRpmhOps *rpmh,
    uint32_t voltageMv,
    bool enable) {
    if (!rpmh || !rpmh->voteVrm) {
        return TB376FC_DP_ERR_ARG;
    }
    if (!tb376fc_dp_is_valid_rpmh_vote(TB376FC_DP_RPMH_VRM_LDOB3_ADDR, voltageMv, enable)) {
        return TB376FC_DP_ERR_FORBIDDEN_RAIL;
    }
    return (rpmh->voteVrm(rpmh->ctx, TB376FC_DP_RPMH_VRM_LDOB3_ADDR, voltageMv,
                          enable, TB376FC_DP_RPMH_VRM_MODE_HPM) == 0)
        ? TB376FC_DP_OK
        : TB376FC_DP_ERR_MMIO;
}

extern "C" int tb376fc_dp_enable_aux_clocks(const Tb376fcDpMmioOps *mmio, bool fourLaneParkPipe) {
    if (!mmio || !mmio->read32 || !mmio->write32) {
        return TB376FC_DP_ERR_ARG;
    }

    // Verified gdsc-regulator.ko (poll_gdsc_status@0x14f4) + running.dts (qcom,support-cfg-gdscr):
    // SM8735P GDSCs report PWR_ON in CFG_GDSCR (+0x04) BIT(16) (0x10000) in addition to legacy
    // GDSCR (+0x00) BIT(31) (0x80000000). Check BOTH so neither legacy nor CFG_GDSCR HW false-fails!
    constexpr uint32_t kCfgGdscPwrOn = (UINT32_C(1) << 16);
    auto isGdscPwrOn = [mmio](uint64_t gdscrPa, int *outRc) -> bool {
        uint32_t g = 0U;
        const int r0 = dpSafeRead32(mmio, gdscrPa, &g, true);
        if (r0 != TB376FC_DP_OK) {
            if (outRc) {
                *outRc = r0;
            }
            return false;
        }
        if (outRc) {
            *outRc = TB376FC_DP_OK;
        }
        if ((g & kGdscPwrOn) != 0U) {
            return true;
        }
        uint32_t cfg = 0U;
        if (dpSafeRead32(mmio, gdscrPa + UINT64_C(0x04), &cfg, true) == TB376FC_DP_OK &&
            (cfg & kCfgGdscPwrOn) != 0U) {
            return true;
        }
        return false;
    };

    // 0. Fail-closed MDSS & USB30 NOC/GDSC preconditions BEFORE touching DISPCC DPTX0 or QMP PHY!
    //    Touching DISPCC/sde_dp while MDSS core GDSC is OFF (e.g., ULPS sleep), or QMP PHY while
    //    USB30 GDSC/CFG_NOC is OFF, causes an immediate SoC NOC Bus Error hard-reset!
    int rc = TB376FC_DP_OK;
    if (!isGdscPwrOn(TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_MDSS_GDSC_OFF, &rc)) {
        return (rc != TB376FC_DP_OK) ? rc : TB376FC_DP_ERR_NOT_READY;
    }
    // Ensure disp_cc_mdss_non_gdsc_ahb_clk (0x0af0c004, dispcc-tuna.ko) is ON before DISPCC/DP AHB access
    uint32_t nonGdscAhb = 0U;
    if (dpSafeRead32(mmio, TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_NON_GDSC_AHB_OFF, &nonGdscAhb, true) == TB376FC_DP_OK &&
        (nonGdscAhb & kCbcrClkOff) != 0U) {
        rc = cbcrEnable(mmio, TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_NON_GDSC_AHB_OFF);
        if (rc != TB376FC_DP_OK) {
            return rc;
        }
    }
    rc = cbcrEnable(mmio, TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_AHB_CBCR_OFF);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }

    if (!isGdscPwrOn(TB376FC_DP_GCC_USB30_GDSC_PA, &rc)) {
        return (rc != TB376FC_DP_OK) ? rc : TB376FC_DP_ERR_NOT_READY;
    }
    uint32_t cfgNocUsb3 = 0U;
    rc = dpSafeRead32(mmio, TB376FC_DP_GCC_CFG_NOC_USB3_PA, &cfgNocUsb3, true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    if ((cfgNocUsb3 & kCbcrClkOff) != 0U) {
        return TB376FC_DP_ERR_NOT_READY;
    }

    // 1. Enable gcc_usb3_phy_gdsc (0x00150018) + RETAIN_FF_ENABLE (BIT 11, gdsc-regulator.ko@0x10a4)
    constexpr uint32_t kGdscRetainFfEnable = (UINT32_C(1) << 11);
    uint32_t gdsc = 0U;
    rc = dpSafeRead32(mmio, TB376FC_DP_GCC_USB3_PHY_GDSC_PA, &gdsc, true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    if ((gdsc & kGdscSwCollapse) != 0U) {
        rc = dpSafeWrite32(mmio, TB376FC_DP_GCC_USB3_PHY_GDSC_PA, gdsc & ~kGdscSwCollapse, true);
        if (rc != TB376FC_DP_OK) {
            return rc;
        }
        doDsb(mmio);
    }
    bool phyGdscOn = false;
    for (uint32_t i = 0U; i < kPollShort; ++i) {
        int pollRc = TB376FC_DP_OK;
        if (isGdscPwrOn(TB376FC_DP_GCC_USB3_PHY_GDSC_PA, &pollRc)) {
            phyGdscOn = true;
            break;
        }
        if (pollRc != TB376FC_DP_OK) {
            return pollRc;
        }
        doUdelay(mmio, 2U);
    }
    if (!phyGdscOn) {
        return TB376FC_DP_ERR_TIMEOUT;
    }
    if (dpSafeRead32(mmio, TB376FC_DP_GCC_USB3_PHY_GDSC_PA, &gdsc, true) == TB376FC_DP_OK &&
        (gdsc & kGdscRetainFfEnable) == 0U) {
        (void)dpSafeWrite32(mmio, TB376FC_DP_GCC_USB3_PHY_GDSC_PA, gdsc | kGdscRetainFfEnable, true);
        doDsb(mmio);
    }

    // 1b. Verified phy-msm-ssusb-qmp.ko (msm_ssphy_qmp_init@0xb84..0xb94) + gcc-tuna.ko gcc_tuna_resets:
    //     UEFI runs USB 2.0 HS-only (eusb2_phy0 reset 0x00112000) and leaves QMP Combo PHY BCRs
    //     asserted (BLK_ARES=1): phy_reset (0x00150000) FIRST, then global_phy_reset (0x00150008) SECOND.
    //     Touching 0x088e8000 (USB3_DP_COM) while BLK_ARES==1 triggers an instant SoC NOC SError ->
    //     TZ PS_HOLD HARD_RESET (which hit 2-lane MF Pin Assignment D when previously gated on fourLaneParkPipe!).
    //     Strictly check & clear bit 0 ONLY if stuck asserted (1 -> 0, NEVER write 1!): when a live USB3 SS
    //     link is already running, BLK_ARES is already 0 so ZERO writes touch 0x00150000 or 0x00150008!
    {
        uint32_t phyBcr = 0U;
        if (dpSafeRead32(mmio, TB376FC_DP_GCC_USB3_PHY_BCR_PA, &phyBcr, true) == TB376FC_DP_OK &&
            (phyBcr & UINT32_C(1)) != 0U) {
            rc = dpSafeWrite32(mmio, TB376FC_DP_GCC_USB3_PHY_BCR_PA, phyBcr & ~UINT32_C(1), true);
            if (rc != TB376FC_DP_OK) {
                return rc;
            }
            doDsb(mmio);
            doUdelay(mmio, 20U);
        }
        uint32_t dpBcr = 0U;
        if (dpSafeRead32(mmio, TB376FC_DP_GCC_USB3_DP_BCR_PA, &dpBcr, false) == TB376FC_DP_OK &&
            (dpBcr & UINT32_C(1)) != 0U) {
            rc = dpSafeWrite32(mmio, TB376FC_DP_GCC_USB3_DP_BCR_PA, dpBcr & ~UINT32_C(1), false);
            if (rc != TB376FC_DP_OK) {
                return rc;
            }
            doDsb(mmio);
            doUdelay(mmio, 20U);
        }
    }

    // 2. Enable tcsr_usb3_clkref_en (0x01fbf010) — NEVER touches tcsr_usb2_clkref_en (0x01fbf004)!
    uint32_t refclk = 0U;
    rc = dpSafeRead32(mmio, TB376FC_DP_TCSR_USB3_CLKREF_PA, &refclk, true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    rc = dpSafeWrite32(mmio, TB376FC_DP_TCSR_USB3_CLKREF_PA, refclk | UINT32_C(1), true);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }

    // 3. Ensure gcc_usb3_prim_phy_aux_clk_src (0x00139074) is sourced from bi_tcxo (SRC_SEL=0),
    //    then enable GCC USB3 PHY aux & com_aux branch clocks!
    uint32_t usbAuxCfg = 0U;
    if (dpSafeRead32(mmio, TB376FC_DP_GCC_USB3_PHY_AUX_SRC_PA + 0x04ULL, &usbAuxCfg, true) == TB376FC_DP_OK &&
        (usbAuxCfg & UINT32_C(0x700)) != 0U) {
        rc = rcg2SetCfgAndUpdate(mmio, TB376FC_DP_GCC_USB3_PHY_AUX_SRC_PA, 0U, 1U, 0U, 0U, 0U);
        if (rc != TB376FC_DP_OK) {
            return rc;
        }
    }
    rc = cbcrEnable(mmio, TB376FC_DP_GCC_USB3_PHY_AUX_PA);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    rc = cbcrEnable(mmio, TB376FC_DP_GCC_USB3_COM_AUX_PA);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }

    // 4. gcc_usb3_prim_phy_pipe_clk (0x0013906c, unconditional core_usb_pipe_clk in sde_dp DTS;
    //    gcc-tuna.ko halt_check=BRANCH_HALT_SKIP -> set CLK_ENABLE + 50 us settle, no CLK_OFF poll!).
    //    In 4-lane DP-only mode (Pin C/E), ALWAYS park PIPE_MUX on bi_tcxo (2) + enable PIPE_CBCR.
    //    In 2-lane MF mode (Pin D/F), read PIPE_CBCR first: if a live USB3 SS link already enabled
    //    PIPE_CBCR (BIT 0 == 1), leave PIPE_MUX and PIPE_CBCR 100% untouched; if cold UEFI boot left
    //    PIPE_CBCR OFF (BIT 0 == 0), park on bi_tcxo (2) + enable so QMP/sde_dp never fault on NOC!
    {
        uint32_t pipeCbcr = 0U;
        rc = dpSafeRead32(mmio, TB376FC_DP_GCC_USB3_PIPE_CBCR_PA, &pipeCbcr, true);
        if (rc != TB376FC_DP_OK) {
            return rc;
        }
        const bool needPipeEnable = fourLaneParkPipe || ((pipeCbcr & kCbcrClkEnable) == 0U);
        if (needPipeEnable) {
            rc = dpSafeWrite32(mmio, TB376FC_DP_GCC_USB3_PIPE_MUX_PA, UINT32_C(2), true);
            if (rc != TB376FC_DP_OK) {
                return rc;
            }
            doDsb(mmio);
            rc = dpSafeWrite32(mmio, TB376FC_DP_GCC_USB3_PIPE_CBCR_PA, pipeCbcr | kCbcrClkEnable, true);
            if (rc != TB376FC_DP_OK) {
                return rc;
            }
            doDsb(mmio);
            doUdelay(mmio, 50U);
        }
    }

    // 5. Configure disp_cc_mdss_dptx0_aux_clk_src (bi_tcxo SRC_SEL=0) & enable CBCR
    rc = rcg2SetCfgAndUpdate(mmio, TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_AUX_RCGR_OFF, 0U, 1U, 0U, 0U, 0U);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    return cbcrEnable(mmio, TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_AUX_CBCR_OFF);
}

extern "C" int tb376fc_dp_disable_aux_clocks(const Tb376fcDpMmioOps *mmio) {
    if (!mmio || !mmio->read32 || !mmio->write32) {
        return TB376FC_DP_ERR_ARG;
    }
    // Strictly DP-private DPTX0 AUX CBCR ONLY — NEVER disable shared DISPCC AHB/MDP, USB30, eUSB2, or GDSCs!
    return cbcrDisable(mmio, TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_AUX_CBCR_OFF);
}

extern "C" int tb376fc_dp_pixel_mnd_calc(
    uint32_t srcClkKhz,
    uint32_t targetPixelClkKhz,
    Tb376fcDpPixelMnd *outMnd) {
    if (!outMnd || srcClkKhz == 0U || targetPixelClkKhz == 0U ||
        targetPixelClkKhz > TB376FC_DP_MAX_PCLK_KHZ || targetPixelClkKhz > srcClkKhz) {
        return TB376FC_DP_ERR_ARG;
    }
    dpZeroMem(outMnd, sizeof(*outMnd));
    outMnd->pixelClkKhz = targetPixelClkKhz;
    outMnd->srcClkKhz   = srcClkKhz;

    // 1. Check exact/best half-integer divider first (halfDiv2x in 1..31 -> div = (halfDiv2x + 1)/2)
    const uint64_t src2 = static_cast<uint64_t>(srcClkKhz) * 2ULL;
    const uint64_t tgt64 = static_cast<uint64_t>(targetPixelClkKhz);
    uint64_t bestErrHz = UINT64_MAX;
    uint32_t bestHalfDiv = 1U;
    uint16_t bestM = 0U, bestN = 0U, bestD = 0U;
    uint32_t bestActual = 0U;

    for (uint32_t hd = 1U; hd <= 31U; ++hd) {
        const uint64_t divNum = static_cast<uint64_t>(hd) + 1ULL; // 2 * div
        const uint64_t postDivKhz = src2 / divNum;
        if (postDivKhz == 0ULL) {
            continue;
        }
        if (postDivKhz == tgt64 && (src2 % divNum) == 0ULL) {
            outMnd->halfDiv2x    = hd;
            outMnd->m            = 0U;
            outMnd->n            = 0U;
            outMnd->d            = 0U;
            outMnd->actualClkKhz = targetPixelClkKhz;
            return TB376FC_DP_OK;
        }
        // Check pure half-div approximation (exact error in Hz)
        const uint64_t hdTarget = tgt64 * divNum;
        const uint64_t hdDiff = (src2 >= hdTarget) ? (src2 - hdTarget) : (hdTarget - src2);
        const uint64_t hdErrHz = ((hdDiff * 1000ULL) + (divNum / 2ULL)) / divNum;
        if (hdErrHz < bestErrHz) {
            bestErrHz   = hdErrHz;
            bestHalfDiv = hd;
            bestM       = 0U;
            bestN       = 0U;
            bestD       = 0U;
            bestActual  = static_cast<uint32_t>((src2 + (divNum / 2ULL)) / divNum);
        }
        // Check 16-bit M/N dual-edge fractional divider when target < postDivKhz.
        // Enforce Qualcomm RCG2 dual-edge MND hardware invariant 2*M <= N (M/N <= 0.5).
        if (tgt64 < postDivKhz) {
            uint64_t num = tgt64 * divNum;
            uint64_t den = src2;
            if (num > 0ULL && (num * 2ULL) <= den) {
                const uint64_t g = gcdU64(num, den);
                num /= g;
                den /= g;
                if (den > 65535ULL) {
                    // Pure-integer continued-fraction convergent + semi-convergent bounded by
                    // 16-bit N <= 65535 (avoids coarse bit-shift error on 144 Hz / 1 kHz clocks).
                    uint64_t p0 = 0ULL, q0 = 1ULL;
                    uint64_t p1 = 1ULL, q1 = 0ULL;
                    uint64_t a = num, b = den;
                    uint64_t bestP = 0ULL, bestQ = 1ULL;
                    while (b != 0ULL) {
                        const uint64_t k = a / b;
                        const uint64_t p2 = (k * p1) + p0;
                        const uint64_t q2 = (k * q1) + q0;
                        if (q2 > 65535ULL) {
                            const uint64_t t = (q1 > 0ULL) ? ((65535ULL - q0) / q1) : 0ULL;
                            if (t > 0ULL) {
                                const uint64_t ps = (t * p1) + p0;
                                const uint64_t qs = (t * q1) + q0;
                                if (ps > 0ULL && (ps * 2ULL) <= qs && qs <= 65535ULL) {
                                    if (bestP == 0ULL) {
                                        bestP = ps;
                                        bestQ = qs;
                                    } else {
                                        const uint64_t nsL = num * qs;
                                        const uint64_t dsR = den * ps;
                                        const uint64_t eS = (nsL >= dsR) ? (nsL - dsR) : (dsR - nsL);
                                        const uint64_t nbL = num * bestQ;
                                        const uint64_t dbR = den * bestP;
                                        const uint64_t eB = (nbL >= dbR) ? (nbL - dbR) : (dbR - nbL);
                                        if ((eS * bestQ) < (eB * qs)) {
                                            bestP = ps;
                                            bestQ = qs;
                                        }
                                    }
                                }
                            }
                            break;
                        }
                        if (p2 > 0ULL && (p2 * 2ULL) <= q2) {
                            bestP = p2;
                            bestQ = q2;
                        }
                        p0 = p1; q0 = q1;
                        p1 = p2; q1 = q2;
                        const uint64_t rem = a % b;
                        a = b;
                        b = rem;
                    }
                    num = bestP;
                    den = bestQ;
                }
                if (num > 0ULL && (num * 2ULL) <= den && den <= 65535ULL) {
                    const uint64_t totDen = divNum * den;
                    const uint64_t lhs = src2 * num;
                    const uint64_t rhs = tgt64 * totDen;
                    const uint64_t diffExact = (lhs >= rhs) ? (lhs - rhs) : (rhs - lhs);
                    const uint64_t errHz = ((diffExact * 1000ULL) + (totDen / 2ULL)) / totDen;
                    const uint64_t actual = (lhs + (totDen / 2ULL)) / totDen;
                    if (errHz < bestErrHz) {
                        bestErrHz   = errHz;
                        bestHalfDiv = hd;
                        bestM       = static_cast<uint16_t>(num);
                        bestN       = static_cast<uint16_t>(den);
                        bestD       = static_cast<uint16_t>(den);
                        bestActual  = static_cast<uint32_t>(actual);
                        if (diffExact == 0ULL) {
                            break;
                        }
                    }
                }
            }
        }
    }

    outMnd->halfDiv2x    = bestHalfDiv;
    outMnd->m            = bestM;
    outMnd->n            = bestN;
    outMnd->d            = bestD;
    outMnd->actualClkKhz = bestActual;
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_enable_link_clocks(
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpPll4nmConfig *pllCfg) {
    if (!mmio || !mmio->read32 || !mmio->write32 || !pllCfg || pllCfg->linkRateKhz == 0U) {
        return TB376FC_DP_ERR_ARG;
    }
    // Verified dispcc-tuna.ko disp_cc_parent_map_8: parent 1 = dp0_phy_pll_link_clk, div=1.
    // Note: disp_cc_mdss_dptx0_link_div_clk_src (0x0af08200) is clk_regmap_div_ro_ops (RO) in dispcc-tuna.ko.
    int rc = rcg2SetCfgAndUpdate(mmio, TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_LINK_RCGR_OFF, 1U, 1U, 0U, 0U, 0U);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    rc = cbcrEnable(mmio, TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_LINK_CBCR_OFF);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    return cbcrEnable(mmio, TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_LINK_INTF_OFF);
}

extern "C" int tb376fc_dp_disable_link_clocks(const Tb376fcDpMmioOps *mmio) {
    if (!mmio || !mmio->read32 || !mmio->write32) {
        return TB376FC_DP_ERR_ARG;
    }
    // Verified msm_drm.ko dp_ctrl_off@0x294b4 + dispcc-tuna.ko clk_rcg2_shared_disable + drm_dp.log L212-214:
    // Disable DP-private LINK_INTF & LINK CBCRs and park LINK_RCGR safely on bi_tcxo (src=0)
    // strictly BEFORE DP_PHY_PD_CTL=0x02 so Plug #2 re-attach PLL/link clocks restart cleanly!
    const int rcIntf = cbcrDisable(mmio, TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_LINK_INTF_OFF);
    const int rcLink = cbcrDisable(mmio, TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_LINK_CBCR_OFF);
    (void)rcg2SetCfgAndUpdate(mmio, TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_LINK_RCGR_OFF, 0U, 1U, 0U, 0U, 0U);
    return (rcIntf != TB376FC_DP_OK) ? rcIntf : rcLink;
}

extern "C" int tb376fc_dp_enable_pixel_clocks(
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpPll4nmConfig *pllCfg,
    uint32_t pixelClkKhz,
    Tb376fcDpPixelMnd *outMnd) {
    if (!mmio || !mmio->read32 || !mmio->write32 || !pllCfg || pllCfg->vcoDivClkKhz == 0U ||
        pixelClkKhz == 0U || pixelClkKhz > TB376FC_DP_MAX_PCLK_KHZ) {
        return TB376FC_DP_ERR_ARG;
    }
    // Binary-verified running.dts (qcom,widebus-enable; ppc=2) + msm_drm.ko dp_ctrl_stream_on@0x29c14
    // + golden drm_dp.log L161 (strm0_pixel_clk = 327625 kHz for 655250 kHz): widebus runs at pclk / 2!
    const uint32_t streamClkKhz = (pixelClkKhz + 1U) / 2U;
    Tb376fcDpPixelMnd mnd;
    int rc = tb376fc_dp_pixel_mnd_calc(pllCfg->vcoDivClkKhz, streamClkKhz, &mnd);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    if (outMnd) {
        dpCopyMem(outMnd, &mnd, sizeof(mnd));
    }
    // Verified dispcc-tuna.ko disp_cc_parent_map_5: parent 2 = dp0_phy_pll_vco_div_clk + M/N/D
    rc = rcg2SetCfgAndUpdate(
        mmio,
        TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_PIXEL0_RCGR_OFF,
        2U, mnd.halfDiv2x, mnd.m, mnd.n, mnd.d);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    return cbcrEnable(mmio, TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_PIXEL0_CBCR_OFF);
}

extern "C" int tb376fc_dp_disable_pixel_clocks(const Tb376fcDpMmioOps *mmio) {
    if (!mmio || !mmio->read32 || !mmio->write32) {
        return TB376FC_DP_ERR_ARG;
    }
    // Verified msm_drm.ko dp_ctrl_stream_off@0x2a34c + dispcc-tuna.ko clk_rcg2_shared_disable + drm_dp.log L208:
    // Disable DP-private PIXEL0 CBCR and park PIXEL0_RCGR safely on bi_tcxo (src=0) BEFORE PLL teardown!
    const int rc = cbcrDisable(mmio, TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_PIXEL0_CBCR_OFF);
    (void)rcg2SetCfgAndUpdate(mmio, TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_PIXEL0_RCGR_OFF, 0U, 1U, 0U, 0U, 0U);
    return rc;
}

extern "C" int tb376fc_dp_configure_link_pixel_clocks(
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpPll4nmConfig *pllCfg,
    uint32_t pixelClkKhz,
    Tb376fcDpPixelMnd *outMnd) {
    if (!mmio || !mmio->read32 || !mmio->write32 || !pllCfg || pllCfg->vcoDivClkKhz == 0U ||
        pixelClkKhz == 0U || pixelClkKhz > TB376FC_DP_MAX_PCLK_KHZ) {
        return TB376FC_DP_ERR_ARG;
    }
    int rc = tb376fc_dp_enable_link_clocks(mmio, pllCfg);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    return tb376fc_dp_enable_pixel_clocks(mmio, pllCfg, pixelClkKhz, outMnd);
}

// ============================================================================
// 4. QMP Combo PHY v420 (0x088e8000 / 0x088eaa00) & 4nm-v1.1 DP PLL (0x088ea000)
// ============================================================================
extern "C" int tb376fc_dp_qmp_usb_reset(
    const Tb376fcDpMmioOps *mmio,
    Tb376fcOtgCcPolarity polarity,
    bool multiFunc) {
    if (!mmio || !mmio->write32 ||
        (polarity != TB376FC_OTG_CC_CC1 && polarity != TB376FC_OTG_CC_CC2)) {
        return TB376FC_DP_ERR_ARG;
    }
    const uint64_t ahb = TB376FC_DP_AHB_PA;
    const uint64_t com = TB376FC_DP_QMP_COM_PA;
    const uint32_t phyMode = multiFunc ? UINT32_C(0x03) : UINT32_C(0x02);
    const uint32_t typecCtrl = (polarity == TB376FC_OTG_CC_CC2) ? UINT32_C(0x03) : UINT32_C(0x02);

    // 0. Binary-verified phy-msm-ssusb-qmp.ko msm_ssphy_qmp_init@0xb20..0xb48 (DP-only mode==2):
    //    In 4-lane DP-only mode (!multiFunc), pulse global_phy_reset (0x00150008) & phy_reset (0x00150000)
    //    so Plug #2+ starts with 100% cold-POR QMP Combo PHY silicon parity (matching UEFI cold boot).
    //    Strictly gated on !multiFunc (2-lane USB3+DP MF NEVER pulses BCRs); NEVER touches eUSB2 (0x00112000)
    //    or USB30 (0x00139000)!
    if (!multiFunc) {
        if (dpSafeWrite32(mmio, TB376FC_DP_GCC_USB3_DP_BCR_PA, UINT32_C(1), false) != TB376FC_DP_OK ||
            dpSafeWrite32(mmio, TB376FC_DP_GCC_USB3_PHY_BCR_PA, UINT32_C(1), false) != TB376FC_DP_OK) {
            return TB376FC_DP_ERR_MMIO;
        }
        doDsb(mmio);
        doUdelay(mmio, 20U);
        if (dpSafeWrite32(mmio, TB376FC_DP_GCC_USB3_PHY_BCR_PA, UINT32_C(0), false) != TB376FC_DP_OK) {
            return TB376FC_DP_ERR_MMIO;
        }
        doDsb(mmio);
        doUdelay(mmio, 20U);
        if (dpSafeWrite32(mmio, TB376FC_DP_GCC_USB3_DP_BCR_PA, UINT32_C(0), false) != TB376FC_DP_OK) {
            return TB376FC_DP_ERR_MMIO;
        }
        doDsb(mmio);
        doUdelay(mmio, 20U);
    }

    // 1. Exact stock msm_drm.ko dp_ctrl_host_init@0x28d14..0x28d58 order:
    //    FIRST:  dp_catalog_ctrl_usb_reset@0x12068 (8-step USB3_DP_COM reset, ends with RESET_OVRD_CTRL=0)
    //    SECOND: dp_catalog_ctrl_phy_reset@0x12928 (DP_AHB+0x14 = 0x5 -> 1 ms -> 0x0)
    //    (dp_catalog_ctrl_reset / DP_AHB+0x10 runs AFTER LINK_CLK is enabled inside trainSingleRateLanes!)
    if (dpSafeWrite32(mmio, com + TB376FC_DP_COM_RESET_OVRD_CTRL, UINT32_C(0x0a), multiFunc) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, com + TB376FC_DP_COM_PHY_MODE_CTRL, phyMode, multiFunc) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, com + TB376FC_DP_COM_SW_RESET, UINT32_C(0x01), multiFunc) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);
    if (dpSafeWrite32(mmio, com + TB376FC_DP_COM_TYPEC_CTRL, typecCtrl, multiFunc) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, com + TB376FC_DP_COM_SWI_CTRL, UINT32_C(0x00), multiFunc) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, com + TB376FC_DP_COM_SW_RESET, UINT32_C(0x00), multiFunc) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);
    if (dpSafeWrite32(mmio, com + TB376FC_DP_COM_POWER_DOWN_CTRL, UINT32_C(0x01), multiFunc) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, com + TB376FC_DP_COM_RESET_OVRD_CTRL, UINT32_C(0x00), multiFunc) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);

    // 2. dp_catalog_ctrl_phy_reset@0x12928: DP_AHB_PHY_CTRL (+0x14) = 0x5 -> 1 ms -> 0x0
    if (dpSafeWrite32(mmio, ahb + TB376FC_DP_AHB_PHY_CTRL, UINT32_C(0x5), true) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);
    doUdelay(mmio, 1000U);
    if (dpSafeWrite32(mmio, ahb + TB376FC_DP_AHB_PHY_CTRL, UINT32_C(0x0), true) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_phy_v420_aux_setup(
    const Tb376fcDpMmioOps *mmio,
    Tb376fcOtgCcPolarity polarity,
    uint8_t laneCount,
    bool multiFunc) {
    if (!mmio || !mmio->write32 ||
        (polarity != TB376FC_OTG_CC_CC1 && polarity != TB376FC_OTG_CC_CC2) ||
        (laneCount != 1U && laneCount != 2U && laneCount != 4U)) {
        return TB376FC_DP_ERR_ARG;
    }
    const uint64_t phy = TB376FC_DP_PHY_PA;
    const uint64_t pll = TB376FC_DP_PLL_PA;

    // Reset DP_PHY_CFG=0 before AUX power-up so 2-lane MF Plug #2+ (no BCR pulse) also starts clean,
    // then run dp_catalog_aux_setup_v420 + dp_catalog_ctrl_phy_lane_cfg_v420 (running.dts + msm_drm.ko)
    if (dpSafeWrite32(mmio, phy + TB376FC_DP_PHY_CFG, UINT32_C(0x00), multiFunc) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, phy + TB376FC_DP_PHY_PD_CTL, UINT32_C(0x67), multiFunc) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_BIAS_EN_CLKBUFLR, UINT32_C(0x17), multiFunc) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    for (uint32_t i = 0U; i < 10U; ++i) {
        if (dpSafeWrite32(mmio, phy + TB376FC_DP_PHY_AUX_CFG0 + (static_cast<uint64_t>(i) * 4ULL),
                          kAuxCfgSettings[i], multiFunc) != TB376FC_DP_OK) {
            return TB376FC_DP_ERR_MMIO;
        }
    }
    if (dpSafeWrite32(mmio, phy + TB376FC_DP_PHY_AUX_INTR_MASK, UINT32_C(0x1f), multiFunc) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }

    // dp_catalog_ctrl_phy_lane_cfg_v420: DP_PHY_SPARE0 (+0xc8) = (orientation << 4) | lanes
    //   where orientation=1 (CC1 normal) or 2 (CC2 flipped), lanes=1/2/4;
    //   DP_PHY_MODE (+0x1c) = 0x4c (CC2 flipped) or 0x5c (CC1 normal).
    const uint32_t orientVal = (polarity == TB376FC_OTG_CC_CC2) ? UINT32_C(2) : UINT32_C(1);
    const uint32_t effLanes  = (laneCount == 4U && !multiFunc) ? UINT32_C(4) : static_cast<uint32_t>(laneCount);
    const uint32_t spare0    = (orientVal << 4U) | (effLanes & 0x0fU);
    const uint32_t phyMode   = (orientVal == 2U) ? UINT32_C(0x4c) : UINT32_C(0x5c);
    if (dpSafeWrite32(mmio, phy + TB376FC_DP_PHY_SPARE0, spare0, multiFunc) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, phy + TB376FC_DP_PHY_MODE, phyMode, multiFunc) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);
    return TB376FC_DP_OK;
}

// Verified 1:1 from stock msm_drm.ko dp_catalog_ctrl_late_phy_init@0x1418c:
//   Enables TX0/TX1 transceiver bias & releases High-Z drivers per lane_cnt/orientation,
//   toggles DP_PHY_CFG 0x18 -> udelay(2000) -> 0x19, polls DP_PHY_STATUS bit 1 (PHY_READY),
//   and sets TX0/TX1 LANE_MODE_1=0x0a, DRV_LVL=0x27, EMP_POST1_LVL=0x20.
extern "C" int tb376fc_dp_phy_v420_late_init(
    const Tb376fcDpMmioOps *mmio,
    uint8_t laneCount,
    bool flipped) {
    if (!mmio || !mmio->read32 || !mmio->write32 ||
        (laneCount != 1U && laneCount != 2U && laneCount != 4U)) {
        return TB376FC_DP_ERR_ARG;
    }
    uint32_t tx0Highz = UINT32_C(0x10);
    uint32_t tx0Bias  = UINT32_C(0x3f);
    uint32_t tx1Highz = UINT32_C(0x10);
    uint32_t tx1Bias  = UINT32_C(0x3f);
    if (laneCount == 2U) {
        tx0Bias = flipped ? UINT32_C(0x3f) : UINT32_C(0x15);
        tx1Bias = flipped ? UINT32_C(0x15) : UINT32_C(0x3f);
    } else if (laneCount == 1U) {
        tx0Highz = flipped ? UINT32_C(0x13) : UINT32_C(0x10);
        tx0Bias  = flipped ? UINT32_C(0x3e) : UINT32_C(0x15);
        tx1Highz = flipped ? UINT32_C(0x10) : UINT32_C(0x13);
        tx1Bias  = flipped ? UINT32_C(0x15) : UINT32_C(0x3e);
    }

    const uint64_t tx0 = TB376FC_DP_TX0_PA;
    const uint64_t tx1 = TB376FC_DP_TX1_PA;
    const uint64_t phy = TB376FC_DP_PHY_PA;
    if (dpSafeWrite32(mmio, tx0 + TB376FC_DP_TX_HIGHZ_DRVR_EN, tx0Highz, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, tx0 + TB376FC_DP_TX_TRANSCEIVER_BIAS_EN, tx0Bias, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, tx1 + TB376FC_DP_TX_HIGHZ_DRVR_EN, tx1Highz, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, tx1 + TB376FC_DP_TX_TRANSCEIVER_BIAS_EN, tx1Bias, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, phy + TB376FC_DP_PHY_CFG, UINT32_C(0x18), true) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);
    doUdelay(mmio, 2000U);
    if (dpSafeWrite32(mmio, phy + TB376FC_DP_PHY_CFG, UINT32_C(0x19), true) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);
    if (pollMaskEq(mmio, phy + TB376FC_DP_PHY_STATUS, UINT32_C(0x02), UINT32_C(0x02), kPollShort, 5U) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_PLL_LOCK;
    }
    if (dpSafeWrite32(mmio, tx0 + TB376FC_DP_TX_LANE_MODE_1, UINT32_C(0x0a), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, tx1 + TB376FC_DP_TX_LANE_MODE_1, UINT32_C(0x0a), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, tx0 + TB376FC_DP_TX_DRV_LVL, UINT32_C(0x27), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, tx1 + TB376FC_DP_TX_DRV_LVL, UINT32_C(0x27), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, tx0 + TB376FC_DP_TX_EMP_POST1_LVL, UINT32_C(0x20), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, tx1 + TB376FC_DP_TX_EMP_POST1_LVL, UINT32_C(0x20), true) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_phy_tx_get_swing_pre(
    uint32_t linkRateKhz,
    uint8_t swingLevel,
    uint8_t preEmphLevel,
    uint8_t *outDrvLvl,
    uint8_t *outPreEmp) {
    if (!outDrvLvl || !outPreEmp || swingLevel > 3U || preEmphLevel > 3U) {
        return TB376FC_DP_ERR_ARG;
    }
    const bool isHighRate = (linkRateKhz == TB376FC_DP_RATE_HBR2_KHZ || linkRateKhz == TB376FC_DP_RATE_HBR3_KHZ);
    const bool isLowRate  = (linkRateKhz == TB376FC_DP_RATE_RBR_KHZ || linkRateKhz == TB376FC_DP_RATE_HBR_KHZ);
    if (!isHighRate && !isLowRate) {
        return TB376FC_DP_ERR_ARG;
    }
    const uint32_t idx = (static_cast<uint32_t>(swingLevel) * 4U) + static_cast<uint32_t>(preEmphLevel);
    const uint8_t drv = isHighRate ? kHbr23Swing[idx]  : kRbrHbrSwing[idx];
    const uint8_t pre = isHighRate ? kHbr23PreEmp[idx] : kRbrHbrPreEmp[idx];
    if (drv == 0xffU || pre == 0xffU) {
        return TB376FC_DP_ERR_ARG;
    }
    *outDrvLvl = drv;
    *outPreEmp = pre;
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_phy_apply_tx_swing_pre(
    const Tb376fcDpMmioOps *mmio,
    uint32_t linkRateKhz,
    uint8_t laneCount,
    const uint8_t swing[4],
    const uint8_t preEmph[4]) {
    if (!mmio || !mmio->write32 || !swing || !preEmph ||
        (laneCount != 1U && laneCount != 2U && laneCount != 4U)) {
        return TB376FC_DP_ERR_ARG;
    }

    uint8_t maxSwing = 0U;
    uint8_t maxPre = 0U;
    for (uint8_t i = 0U; i < laneCount; ++i) {
        if (swing[i] > maxSwing) {
            maxSwing = swing[i];
        }
        if (preEmph[i] > maxPre) {
            maxPre = preEmph[i];
        }
    }
    if (maxSwing + maxPre > 3U) {
        maxPre = static_cast<uint8_t>(3U - maxSwing);
    }

    uint8_t drv = 0U, pre = 0U;
    int rc = tb376fc_dp_phy_tx_get_swing_pre(linkRateKhz, maxSwing, maxPre, &drv, &pre);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }

    // Verified against msm_drm.ko dp_catalog_ctrl_update_vx_px_v420:
    //   Write init 0x2a/0x20 to TX_DRV_LVL (+0x14) / TX_EMP_POST1_LVL (+0x0c),
    //   then write (drv | 0x20) and (pre | 0x20) to BOTH TX0 & TX1 (or TX0 for <=2 lanes).
    const uint32_t drvReg = static_cast<uint32_t>(drv | TB376FC_DP_TX_VX_PX_ENABLE_BIT);
    const uint32_t preReg = static_cast<uint32_t>(pre | TB376FC_DP_TX_VX_PX_ENABLE_BIT);
    const uint64_t txBases[2] = { TB376FC_DP_TX0_PA, TB376FC_DP_TX1_PA };
    for (uint32_t t = 0U; t < 2U; ++t) {
        const uint64_t b = txBases[t];
        if (dpSafeWrite32(mmio, b + TB376FC_DP_TX_DRV_LVL, UINT32_C(0x2a), true) != TB376FC_DP_OK ||
            dpSafeWrite32(mmio, b + TB376FC_DP_TX_EMP_POST1_LVL, UINT32_C(0x20), true) != TB376FC_DP_OK ||
            dpSafeWrite32(mmio, b + TB376FC_DP_TX_DRV_LVL, drvReg, true) != TB376FC_DP_OK ||
            dpSafeWrite32(mmio, b + TB376FC_DP_TX_EMP_POST1_LVL, preReg, true) != TB376FC_DP_OK) {
            return TB376FC_DP_ERR_MMIO;
        }
    }
    doDsb(mmio);
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_pll_4nm_calc(uint32_t linkRateKhz, Tb376fcDpPll4nmConfig *outCfg) {
    if (!outCfg) {
        return TB376FC_DP_ERR_ARG;
    }
    dpZeroMem(outCfg, sizeof(*outCfg));

    // Binary-verified SM8735P qcom,dp-pll-4nm-v1.1 (msm_drm.ko pll_params_v1_1 / table_A @ .rodata+0x68234,
    // dp_config_vco_rate_4nm, golden Android drm_dp.log L52-113; refclk=38.4 MHz, 4x=153.6 MHz):
    //   VCO = 153600 kHz * (decStart + divFracStart / 2^20)
    //   8.10 GHz: dec=0x34 (52), frac=0x0bc000 -> RBR (/5, hsclk=0x05), HBR (/3, hsclk=0x03), HBR3 (/1, hsclk=0x00)
    //   10.8 GHz: dec=0x46 (70), frac=0x050000 -> HBR2 (/2, hsclk=0x01)
    uint32_t rowIdx = 0U;
    switch (linkRateKhz) {
    case TB376FC_DP_RATE_RBR_KHZ:
        rowIdx = 0U;
        outCfg->linkRateKhz  = TB376FC_DP_RATE_RBR_KHZ;
        outCfg->linkRateCode = TB376FC_DP_RATE_RBR_CODE;
        outCfg->vcoRateKhz   = UINT32_C(8100000);
        outCfg->hsclkDiv     = 5U;
        outCfg->hsclkSel     = 0x05U;
        outCfg->decStart     = 0x34U;
        outCfg->divFracStart = UINT32_C(0x0bc000);
        outCfg->vcoDivCode   = 1U; // DP_PHY_VCO_DIV[1:0] = 1 -> bit_rate / 2 = 810 MHz
        outCfg->vcoDivClkKhz = UINT32_C(810000);
        break;
    case TB376FC_DP_RATE_HBR_KHZ:
        rowIdx = 1U;
        outCfg->linkRateKhz  = TB376FC_DP_RATE_HBR_KHZ;
        outCfg->linkRateCode = TB376FC_DP_RATE_HBR_CODE;
        outCfg->vcoRateKhz   = UINT32_C(8100000); // Verified table_A[1]: 8.10 GHz / 3 = 2.70 Gbps!
        outCfg->hsclkDiv     = 3U;
        outCfg->hsclkSel     = 0x03U;
        outCfg->decStart     = 0x34U;
        outCfg->divFracStart = UINT32_C(0x0bc000);
        outCfg->vcoDivCode   = 1U; // DP_PHY_VCO_DIV[1:0] = 1 -> bit_rate / 2 = 1350 MHz
        outCfg->vcoDivClkKhz = UINT32_C(1350000);
        break;
    case TB376FC_DP_RATE_HBR2_KHZ:
        rowIdx = 2U;
        outCfg->linkRateKhz  = TB376FC_DP_RATE_HBR2_KHZ;
        outCfg->linkRateCode = TB376FC_DP_RATE_HBR2_CODE;
        outCfg->vcoRateKhz   = UINT32_C(10800000);
        outCfg->hsclkDiv     = 2U;
        outCfg->hsclkSel     = 0x01U;
        outCfg->decStart     = 0x46U;
        outCfg->divFracStart = UINT32_C(0x050000);
        outCfg->vcoDivCode   = 2U; // DP_PHY_VCO_DIV[1:0] = 2 -> bit_rate / 4 = 1350 MHz
        outCfg->vcoDivClkKhz = UINT32_C(1350000);
        break;
    case TB376FC_DP_RATE_HBR3_KHZ:
        rowIdx = 3U;
        outCfg->linkRateKhz  = TB376FC_DP_RATE_HBR3_KHZ;
        outCfg->linkRateCode = TB376FC_DP_RATE_HBR3_CODE;
        outCfg->vcoRateKhz   = UINT32_C(8100000);
        outCfg->hsclkDiv     = 1U;
        outCfg->hsclkSel     = 0x00U;
        outCfg->decStart     = 0x34U;
        outCfg->divFracStart = UINT32_C(0x0bc000);
        outCfg->vcoDivCode   = 0U; // DP_PHY_VCO_DIV[1:0] = 0 -> bit_rate / 6 = 1350 MHz
        outCfg->vcoDivClkKhz = UINT32_C(1350000);
        break;
    default:
        return TB376FC_DP_ERR_ARG;
    }

    dpCopyMem(outCfg->rawRegs, kPll4nmV11Table[rowIdx], 22U);
    return TB376FC_DP_OK;
}

extern "C" uint32_t tb376fc_dp_pll_4nm_recalc_vco_khz(const Tb376fcDpPll4nmConfig *cfg) {
    if (!cfg || cfg->decStart == 0U) {
        return 0U;
    }
    const uint64_t intPart  = UINT64_C(153600) * static_cast<uint64_t>(cfg->decStart);
    const uint64_t fracPart = (UINT64_C(153600) * static_cast<uint64_t>(cfg->divFracStart & UINT32_C(0x000fffff))) >> 20U;
    return static_cast<uint32_t>(intPart + fracPart);
}

extern "C" int tb376fc_dp_pll_4nm_configure(
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpPll4nmConfig *cfg) {
    if (!mmio || !mmio->read32 || !mmio->write32 || !cfg || cfg->decStart == 0U) {
        return TB376FC_DP_ERR_ARG;
    }
    const uint64_t pll = TB376FC_DP_PLL_PA;
    const uint64_t phy = TB376FC_DP_PHY_PA;
    const uint8_t *t   = cfg->rawRegs;

    // 1. Read lane count & orientation from DP_PHY_SPARE0 (+0xc8), matching dp_config_vco_rate_4nm
    uint32_t spare0 = 0U;
    (void)dpSafeRead32(mmio, phy + TB376FC_DP_PHY_SPARE0, &spare0, true);
    const uint32_t lanes  = ((spare0 & 0x0fU) != 0U) ? (spare0 & 0x0fU) : 4U;
    const uint32_t orient = (((spare0 >> 4U) & 0x0fU) != 0U) ? ((spare0 >> 4U) & 0x0fU) : 1U;
    const uint32_t pdCtl  = (lanes == 4U) ? UINT32_C(0x7d) : ((orient == 2U) ? UINT32_C(0x6d) : UINT32_C(0x75));
    const uint32_t phyMode = (orient == 2U) ? UINT32_C(0x4c) : UINT32_C(0x5c);

    // 2. Exact dp_config_vco_rate_4nm sequence (verified 1:1 from msm_drm.ko 0x514c8..0x53f58)
    if (dpSafeWrite32(mmio, phy + TB376FC_DP_PHY_CFG_1, UINT32_C(0x0f), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, phy + TB376FC_DP_PHY_PD_CTL, pdCtl, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_SVS_MODE_CLK_SEL, UINT32_C(0x15), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_SYSCLK_EN_SEL, UINT32_C(0x3b), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_SYS_CLK_CTRL, UINT32_C(0x02), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_CLK_ENABLE1, UINT32_C(0x0c), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_SYSCLK_BUF_ENABLE, UINT32_C(0x06), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_CLK_SELECT, UINT32_C(0x30), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_PLL_IVCO, t[17], true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_PLL_CCTRL, UINT32_C(0x36), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_PLL_RCTRL, UINT32_C(0x16), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_CP_CTRL, UINT32_C(0x06), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_HSCLK_SEL, t[0], true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_DEC_START, t[5], true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_DIV_FRAC_START1, t[6], true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_DIV_FRAC_START2, t[7], true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_DIV_FRAC_START3, t[8], true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_LOCK_CMP1, t[9], true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_LOCK_CMP2, t[10], true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_LOCK_CMP_EN, t[3], true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, phy + TB376FC_DP_PHY_VCO_DIV, t[4], true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_CMN_CONFIG, UINT32_C(0x12), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_INTEGLOOP_GAIN0, t[1], true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_INTEGLOOP_GAIN1, t[2], true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_VCO_TUNE_MAP, UINT32_C(0x00), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_BG_TIMER, t[18], true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_CORECLK_DIV_MODE0, UINT32_C(0x14), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_VCO_TUNE_CTRL, UINT32_C(0x00), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_BIAS_EN_CLKBUFLR, UINT32_C(0x17), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_CORE_CLK_EN, t[19], true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_BIN_VCOCAL_CMP1, t[15], true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_BIN_VCOCAL_CMP2, t[16], true) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    // Gate SSC on sink DPCD 0x0003[0] (verified msm_drm.ko dp_config_vco_rate_4nm@0x529d4)
    if (cfg->sscEnabled) {
        if (dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_SSC_EN_CENTER, UINT32_C(0x01), true) != TB376FC_DP_OK ||
            dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_SSC_ADJ_PER1, UINT32_C(0x00), true) != TB376FC_DP_OK ||
            dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_SSC_PER1, t[13], true) != TB376FC_DP_OK ||
            dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_SSC_PER2, t[14], true) != TB376FC_DP_OK ||
            dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_SSC_STEP_SIZE1, t[11], true) != TB376FC_DP_OK ||
            dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_SSC_STEP_SIZE2, t[12], true) != TB376FC_DP_OK) {
            return TB376FC_DP_ERR_MMIO;
        }
    } else {
        if (dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_SSC_EN_CENTER, UINT32_C(0x00), true) != TB376FC_DP_OK) {
            return TB376FC_DP_ERR_MMIO;
        }
    }
    if (dpSafeWrite32(mmio, phy + TB376FC_DP_PHY_MODE, phyMode, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, phy + TB376FC_DP_PHY_AUX_CFG0 + 4ULL, kAuxCfgSettings[1], true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, phy + TB376FC_DP_PHY_AUX_CFG0 + 8ULL, kAuxCfgSettings[2], true) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }

    // 3. Program TX0 & TX1 lane control and SerDes TX initialization (dp_config_vco_rate_4nm)
    const uint64_t txBases[2]   = { TB376FC_DP_TX0_PA, TB376FC_DP_TX1_PA };
    const uint32_t laneCtlOff[2] = { TB376FC_DP_PHY_TX0_TX1_LANE_CTL, TB376FC_DP_PHY_TX2_TX3_LANE_CTL };
    for (uint32_t i = 0U; i < 2U; ++i) {
        const uint64_t tx = txBases[i];
        if (dpSafeWrite32(mmio, phy + laneCtlOff[i], UINT32_C(0x05), true) != TB376FC_DP_OK ||
            dpSafeWrite32(mmio, tx + TB376FC_DP_TX_VMODE_CTRL1, UINT32_C(0x40), true) != TB376FC_DP_OK ||
            dpSafeWrite32(mmio, tx + TB376FC_DP_TX_PRE_STALL_LDO_BOOST, UINT32_C(0x30), true) != TB376FC_DP_OK ||
            dpSafeWrite32(mmio, tx + TB376FC_DP_TX_INTERFACE_SELECT, UINT32_C(0x3b), true) != TB376FC_DP_OK ||
            dpSafeWrite32(mmio, tx + TB376FC_DP_TX_CLKBUF_ENABLE, UINT32_C(0x0f), true) != TB376FC_DP_OK ||
            dpSafeWrite32(mmio, tx + TB376FC_DP_TX_RESET_TSYNC_EN, UINT32_C(0x03), true) != TB376FC_DP_OK ||
            dpSafeWrite32(mmio, tx + TB376FC_DP_TX_TRAN_DRVR_EMP_EN, UINT32_C(0x0f), true) != TB376FC_DP_OK ||
            dpSafeWrite32(mmio, tx + TB376FC_DP_TX_PARRATE_REC_DETECT, UINT32_C(0x00), true) != TB376FC_DP_OK ||
            dpSafeWrite32(mmio, tx + TB376FC_DP_TX_INTERFACE_MODE, UINT32_C(0x00), true) != TB376FC_DP_OK ||
            dpSafeWrite32(mmio, tx + TB376FC_DP_TX_RES_CODE_LANE_TX, t[20], true) != TB376FC_DP_OK ||
            dpSafeWrite32(mmio, tx + TB376FC_DP_TX_RES_CODE_LANE_RX, t[21], true) != TB376FC_DP_OK ||
            dpSafeWrite32(mmio, tx + TB376FC_DP_TX_BAND, UINT32_C(0x04), true) != TB376FC_DP_OK) {
            return TB376FC_DP_ERR_MMIO;
        }
    }
    doDsb(mmio);

    // 4. RMW DP_PHY_VCO_DIV (+0x70) bits [1:0] = vcoDivCode (preserving upper bits)
    uint32_t vcoDivCur = 0U;
    (void)dpSafeRead32(mmio, phy + TB376FC_DP_PHY_VCO_DIV, &vcoDivCur, true);
    const uint32_t vcoDivNew = (vcoDivCur & ~UINT32_C(0x3)) | (static_cast<uint32_t>(cfg->vcoDivCode) & UINT32_C(0x3));
    if (dpSafeWrite32(mmio, phy + TB376FC_DP_PHY_VCO_DIV, vcoDivNew, true) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);

    // 5. Exact dp_pll_prepare@4c7b8 4nm PLL enable & lock handshake:
    //    DP_PHY_CFG = 0x01 -> 0x05 -> 0x01 -> 0x09 -> RESETSM_CNTRL = 0x20 ->
    //    poll CMN_STATUS[0] & C_READY_STATUS[1:0] -> DP_PHY_CFG = 0x19 -> poll PHY_STATUS[1:0]
    if (dpSafeWrite32(mmio, phy + TB376FC_DP_PHY_CFG, UINT32_C(0x01), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, phy + TB376FC_DP_PHY_CFG, UINT32_C(0x05), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, phy + TB376FC_DP_PHY_CFG, UINT32_C(0x01), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, phy + TB376FC_DP_PHY_CFG, UINT32_C(0x09), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, pll + TB376FC_DP_PLL_RESETSM_CNTRL, UINT32_C(0x20), true) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);

    if (pollMaskEq(mmio, pll + TB376FC_DP_PLL_CMN_STATUS, UINT32_C(0x01), UINT32_C(0x01), kPollShort, 5U) != TB376FC_DP_OK ||
        pollMaskEq(mmio, pll + TB376FC_DP_PLL_C_READY_STATUS, UINT32_C(0x03), UINT32_C(0x03), kPollShort, 5U) != TB376FC_DP_OK) {
        dpRingLog(TB376FC_OTGR_EVT_DP_PLL_LOCK, cfg->linkRateKhz, cfg->vcoRateKhz, cfg->vcoDivClkKhz,
                  static_cast<uint32_t>(TB376FC_DP_ERR_PLL_LOCK));
        return TB376FC_DP_ERR_PLL_LOCK;
    }

    if (dpSafeWrite32(mmio, phy + TB376FC_DP_PHY_CFG, UINT32_C(0x19), true) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);

    if (pollMaskEq(mmio, phy + TB376FC_DP_PHY_STATUS, UINT32_C(0x03), UINT32_C(0x03), kPollShort, 5U) != TB376FC_DP_OK) {
        dpRingLog(TB376FC_OTGR_EVT_DP_PLL_LOCK, cfg->linkRateKhz, cfg->vcoRateKhz, cfg->vcoDivClkKhz,
                  static_cast<uint32_t>(TB376FC_DP_ERR_PLL_LOCK));
        return TB376FC_DP_ERR_PLL_LOCK;
    }

    dpRingLog(TB376FC_OTGR_EVT_DP_PLL_LOCK, cfg->linkRateKhz, cfg->vcoRateKhz, cfg->vcoDivClkKhz, 0U);
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_pll_4nm_disable(const Tb376fcDpMmioOps *mmio) {
    if (!mmio || !mmio->write32) {
        return TB376FC_DP_ERR_ARG;
    }
    // Verified msm_drm.ko dp_pll_unprepare@4d3fc: write 0x02 to DP_PHY_PD_CTL (keeps AUX powered)
    int rc = dpSafeWrite32(mmio, TB376FC_DP_PHY_PA + TB376FC_DP_PHY_PD_CTL, UINT32_C(0x02), true);
    doDsb(mmio);
    return rc;
}

// ============================================================================
// 5. DP AUX Engine (dp_aux@0x0af54200): Native DPCD & I2C-over-AUX EDID
// ============================================================================
extern "C" int tb376fc_dp_aux_init(const Tb376fcDpMmioOps *mmio) {
    if (!mmio || !mmio->write32) {
        return TB376FC_DP_ERR_ARG;
    }
    const uint64_t aux = TB376FC_DP_AUX_PA;
    const uint64_t ahb = TB376FC_DP_AHB_PA;

    if (dpSafeWrite32(mmio, aux + TB376FC_DP_AUX_CTRL, TB376FC_DP_AUX_CTRL_ENABLE | TB376FC_DP_AUX_CTRL_RESET, true) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);
    doUdelay(mmio, 10U);
    // Verified dp_catalog_aux_enable: AUX_CTRL=ENABLE, AUX_TIMEOUT=0xffff, AUX_LIMITS=0xffff,
    // ack all pending 3-bit-stride AUX interrupts at dp_ahb + 0x020 (bit 3k+1 = ack).
    const uint32_t ackAll = TB376FC_DP_AUX_INTR_ALL_MASK << TB376FC_DP_AUX_INTR_ACK_SHIFT;
    if (dpSafeWrite32(mmio, aux + TB376FC_DP_AUX_CTRL, TB376FC_DP_AUX_CTRL_ENABLE, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, aux + TB376FC_DP_AUX_TIMEOUT_COUNT, UINT32_C(0xffff), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, aux + TB376FC_DP_AUX_LIMITS, UINT32_C(0xffff), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, ahb + TB376FC_DP_AHB_INTR_STATUS, ackAll, true) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_aux_transfer(
    const Tb376fcDpMmioOps *mmio,
    uint8_t cmd,
    uint32_t addr,
    uint8_t *buf,
    uint8_t len,
    bool isRead,
    uint8_t *outReply) {
    if (!mmio || !mmio->read32 || !mmio->write32 || len > 16U || (len > 0U && !buf)) {
        return TB376FC_DP_ERR_ARG;
    }
    const uint64_t aux = TB376FC_DP_AUX_PA;
    const uint64_t ahb = TB376FC_DP_AHB_PA;
    const uint64_t phy = TB376FC_DP_PHY_PA;
    const bool isI2c   = ((cmd & 0x08U) == 0U);
    const bool hasMot  = isI2c && ((cmd & TB376FC_DP_AUX_CMD_I2C_MOT) != 0U);

    // Binary-verified msm_drm.ko dp_aux_cmd_fifo_tx@0x1c7b8..0x1c7f8:
    //   FIFO byte 0 carries ONLY bit 4 (isRead ? 0x10 : 0x00) | addr[19:16]; bits [7:5] MUST be 0!
    //   Qualcomm DP AUX HW synthesizes Native/I2C/MOT wire bits [7:5] from DP_AUX_TRANS_CTRL (0x100/0x400).
    uint8_t txBytes[20];
    dpZeroMem(txBytes, sizeof(txBytes));
    txBytes[0] = static_cast<uint8_t>((isRead ? 0x10U : 0x00U) | ((addr >> 16U) & 0x0fU));
    txBytes[1] = static_cast<uint8_t>((addr >> 8U) & 0xffU);
    txBytes[2] = static_cast<uint8_t>(addr & 0xffU);
    uint32_t txLen = 3U;
    if (len > 0U) {
        txBytes[3] = static_cast<uint8_t>(len - 1U);
        txLen = 4U;
        if (!isRead) {
            for (uint32_t i = 0U; i < len; ++i) {
                txBytes[4U + i] = buf[i];
            }
            txLen += len;
        }
    }

    const uint32_t ackAll = TB376FC_DP_AUX_INTR_ALL_MASK << TB376FC_DP_AUX_INTR_ACK_SHIFT;
    int lastErr = TB376FC_DP_ERR_AUX_TIMEOUT;
    for (uint32_t attempt = 0U; attempt < kAuxMaxRetries; ++attempt) {
        // dp_catalog_aux_clear_hw_int_v420 — clear latched QMP PHY AUX interrupts before GO
        uint32_t phyAuxSts = 0U;
        (void)dpSafeRead32(mmio, phy + TB376FC_DP_PHY_AUX_INTR_STATUS, &phyAuxSts, true);
        (void)dpSafeWrite32(mmio, phy + TB376FC_DP_PHY_AUX_INTR_CLEAR, UINT32_C(0x1f), true);
        (void)dpSafeWrite32(mmio, phy + TB376FC_DP_PHY_AUX_INTR_CLEAR, UINT32_C(0x9f), true);
        (void)dpSafeWrite32(mmio, phy + TB376FC_DP_PHY_AUX_INTR_CLEAR, UINT32_C(0x00), true);

        // Clear pending AUX status (ack bits 3k+1) & reset transaction control (0)
        if (dpSafeWrite32(mmio, ahb + TB376FC_DP_AHB_INTR_STATUS, ackAll, true) != TB376FC_DP_OK ||
            dpSafeWrite32(mmio, aux + TB376FC_DP_AUX_TRANS_CTRL, TB376FC_DP_AUX_TRANS_CLEAR, true) != TB376FC_DP_OK) {
            return TB376FC_DP_ERR_MMIO;
        }
        // Write header + optional TX payload into DP_AUX_DATA FIFO
        for (uint32_t i = 0U; i < txLen; ++i) {
            const uint32_t dataReg = (static_cast<uint32_t>(txBytes[i]) << 8U) |
                                     ((i == 0U) ? TB376FC_DP_AUX_DATA_INDEX_WRITE : 0U);
            if (dpSafeWrite32(mmio, aux + TB376FC_DP_AUX_DATA, dataReg, true) != TB376FC_DP_OK) {
                return TB376FC_DP_ERR_MMIO;
            }
        }
        // Verified dp_aux_cmd_fifo_tx: bits [7:0] = NUM_TR = 0 (single transaction!),
        // bit 8 = I2C, bit 9 = GO, bit 10 = NO_SEND_STOP (when I2C MOT=1).
        const uint32_t transCtrl = TB376FC_DP_AUX_TRANS_GO |
                                   (isI2c ? TB376FC_DP_AUX_TRANS_I2C : 0U) |
                                   (hasMot ? TB376FC_DP_AUX_TRANS_NO_SEND_STOP : 0U);
        if (dpSafeWrite32(mmio, aux + TB376FC_DP_AUX_TRANS_CTRL, transCtrl, true) != TB376FC_DP_OK) {
            return TB376FC_DP_ERR_MMIO;
        }
        doDsb(mmio);

        uint32_t status = 0U;
        bool gotStatus = false;
        for (uint32_t p = 0U; p < kPollShort; ++p) {
            if (dpSafeRead32(mmio, ahb + TB376FC_DP_AHB_INTR_STATUS, &status, true) != TB376FC_DP_OK) {
                return TB376FC_DP_ERR_MMIO;
            }
            const uint32_t pending = status & TB376FC_DP_AUX_INTR_ALL_MASK;
            if (pending != 0U) {
                gotStatus = true;
                (void)dpSafeWrite32(mmio, ahb + TB376FC_DP_AHB_INTR_STATUS,
                                    pending << TB376FC_DP_AUX_INTR_ACK_SHIFT, true);
                break;
            }
            doUdelay(mmio, 10U);
        }
        if (!gotStatus) {
            lastErr = TB376FC_DP_ERR_AUX_TIMEOUT;
            // dp_catalog_aux_reset on timeout before retry
            uint32_t auxCtl = TB376FC_DP_AUX_CTRL_ENABLE;
            (void)dpSafeRead32(mmio, aux + TB376FC_DP_AUX_CTRL, &auxCtl, true);
            (void)dpSafeWrite32(mmio, aux + TB376FC_DP_AUX_CTRL, auxCtl | TB376FC_DP_AUX_CTRL_RESET, true);
            doDsb(mmio);
            doUdelay(mmio, 1000U);
            (void)dpSafeWrite32(mmio, aux + TB376FC_DP_AUX_CTRL,
                                (auxCtl & ~TB376FC_DP_AUX_CTRL_RESET) | TB376FC_DP_AUX_CTRL_ENABLE, true);
            doDsb(mmio);
            doUdelay(mmio, 400U);
            continue;
        }
        if ((status & (TB376FC_DP_AUX_INTR_WRONG_ADDR | TB376FC_DP_AUX_INTR_I2C_NACK)) != 0U) {
            (void)dpSafeWrite32(mmio, aux + TB376FC_DP_AUX_TRANS_CTRL, TB376FC_DP_AUX_TRANS_CLEAR, true);
            if (outReply) {
                *outReply = 0x01U; // NACK
            }
            return TB376FC_DP_ERR_AUX_NACK;
        }
        if ((status & (TB376FC_DP_AUX_INTR_NACK_DEFER | TB376FC_DP_AUX_INTR_I2C_DEFER)) != 0U) {
            (void)dpSafeWrite32(mmio, aux + TB376FC_DP_AUX_TRANS_CTRL, TB376FC_DP_AUX_TRANS_CLEAR, true);
            lastErr = TB376FC_DP_ERR_AUX_DEFER;
            if (outReply) {
                *outReply = 0x02U; // DEFER
            }
            doUdelay(mmio, 400U);
            continue;
        }
        if ((status & (TB376FC_DP_AUX_INTR_TIMEOUT | TB376FC_DP_AUX_INTR_PHY_ERR |
                       TB376FC_DP_AUX_INTR_WRONG_DATA_CNT)) != 0U) {
            lastErr = TB376FC_DP_ERR_AUX_TIMEOUT;
            // dp_catalog_aux_reset on PHY/timeout/wrong-data-cnt before retry
            uint32_t auxCtl = TB376FC_DP_AUX_CTRL_ENABLE;
            (void)dpSafeRead32(mmio, aux + TB376FC_DP_AUX_CTRL, &auxCtl, true);
            (void)dpSafeWrite32(mmio, aux + TB376FC_DP_AUX_CTRL, auxCtl | TB376FC_DP_AUX_CTRL_RESET, true);
            doDsb(mmio);
            doUdelay(mmio, 1000U);
            (void)dpSafeWrite32(mmio, aux + TB376FC_DP_AUX_CTRL,
                                (auxCtl & ~TB376FC_DP_AUX_CTRL_RESET) | TB376FC_DP_AUX_CTRL_ENABLE, true);
            doDsb(mmio);
            doUdelay(mmio, 400U);
            continue;
        }
        if ((status & TB376FC_DP_AUX_INTR_DONE) != 0U) {
            // dp_catalog_aux_clear_trans(read=true) — clear GO BEFORE RX FIFO read
            uint32_t curTc = 0U;
            (void)dpSafeRead32(mmio, aux + TB376FC_DP_AUX_TRANS_CTRL, &curTc, true);
            if (dpSafeWrite32(mmio, aux + TB376FC_DP_AUX_TRANS_CTRL,
                              curTc & ~TB376FC_DP_AUX_TRANS_GO, true) != TB376FC_DP_OK) {
                return TB376FC_DP_ERR_MMIO;
            }
            if (isRead && len > 0U) {
                // Verified 1:1 against stock msm_drm.ko dp_aux_transfer@0x1c4b8-0x1c580:
                //   Write DP_AUX_DATA = 0x80000001 (INDEX_WRITE | DATA_READ), perform ONE dummy read
                //   and DISCARD it (Qualcomm DP AUX signals NACK/DEFER strictly via DP_INTR_STATUS!),
                //   then read len payload bytes via (data >> 8) & 0xff and verify FIFO index [23:16].
                if (dpSafeWrite32(mmio, aux + TB376FC_DP_AUX_DATA,
                                  TB376FC_DP_AUX_DATA_INDEX_WRITE | TB376FC_DP_AUX_DATA_READ, true) != TB376FC_DP_OK) {
                    return TB376FC_DP_ERR_MMIO;
                }
                uint32_t dummyWord = 0U;
                if (dpSafeRead32(mmio, aux + TB376FC_DP_AUX_DATA, &dummyWord, true) != TB376FC_DP_OK) {
                    return TB376FC_DP_ERR_MMIO;
                }
                (void)dummyWord;
                bool idxMismatch = false;
                for (uint32_t i = 0U; i < len; ++i) {
                    uint32_t d = 0U;
                    if (dpSafeRead32(mmio, aux + TB376FC_DP_AUX_DATA, &d, true) != TB376FC_DP_OK) {
                        return TB376FC_DP_ERR_MMIO;
                    }
                    const uint32_t fifoIdx = (d >> 16U) & 0xffU;
                    if (fifoIdx != 0U && fifoIdx != i) {
                        idxMismatch = true;
                        break;
                    }
                    buf[i] = static_cast<uint8_t>((d >> 8U) & 0xffU);
                }
                if (idxMismatch) {
                    lastErr = TB376FC_DP_ERR_AUX_TIMEOUT;
                    uint32_t auxCtl = TB376FC_DP_AUX_CTRL_ENABLE;
                    (void)dpSafeRead32(mmio, aux + TB376FC_DP_AUX_CTRL, &auxCtl, true);
                    (void)dpSafeWrite32(mmio, aux + TB376FC_DP_AUX_CTRL, auxCtl | TB376FC_DP_AUX_CTRL_RESET, true);
                    doDsb(mmio);
                    doUdelay(mmio, 1000U);
                    (void)dpSafeWrite32(mmio, aux + TB376FC_DP_AUX_CTRL,
                                        (auxCtl & ~TB376FC_DP_AUX_CTRL_RESET) | TB376FC_DP_AUX_CTRL_ENABLE, true);
                    doDsb(mmio);
                    continue;
                }
            }
            if (outReply) {
                *outReply = 0x00U; // ACK (AUX_INTR_DONE)
            }
            return TB376FC_DP_OK;
        }
    }
    return lastErr;
}

extern "C" int tb376fc_dp_aux_read_dpcd(
    const Tb376fcDpMmioOps *mmio,
    uint32_t dpcdAddr,
    uint8_t *outBuf,
    uint32_t len) {
    if (!mmio || !outBuf || len == 0U) {
        return TB376FC_DP_ERR_ARG;
    }
    uint32_t done = 0U;
    while (done < len) {
        const uint8_t chunk = static_cast<uint8_t>(((len - done) > 16U) ? 16U : (len - done));
        const int rc = tb376fc_dp_aux_transfer(
            mmio, TB376FC_DP_AUX_CMD_NATIVE_READ, dpcdAddr + done, outBuf + done, chunk, true, nullptr);
        if (rc != TB376FC_DP_OK) {
            return rc;
        }
        done += chunk;
    }
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_aux_write_dpcd(
    const Tb376fcDpMmioOps *mmio,
    uint32_t dpcdAddr,
    const uint8_t *buf,
    uint32_t len) {
    if (!mmio || !buf || len == 0U) {
        return TB376FC_DP_ERR_ARG;
    }
    uint8_t tmp[16];
    uint32_t done = 0U;
    while (done < len) {
        const uint8_t chunk = static_cast<uint8_t>(((len - done) > 16U) ? 16U : (len - done));
        dpCopyMem(tmp, buf + done, chunk);
        const int rc = tb376fc_dp_aux_transfer(
            mmio, TB376FC_DP_AUX_CMD_NATIVE_WRITE, dpcdAddr + done, tmp, chunk, false, nullptr);
        if (rc != TB376FC_DP_OK) {
            return rc;
        }
        done += chunk;
    }
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_aux_read_edid(
    const Tb376fcDpMmioOps *mmio,
    uint8_t *outEdid,
    size_t edidCap,
    size_t *outEdidBytes) {
    if (!mmio || !outEdid || !outEdidBytes || edidCap < 128U) {
        return TB376FC_DP_ERR_ARG;
    }
    *outEdidBytes = 0U;

    const uint32_t maxBlocksCap = static_cast<uint32_t>(edidCap / 128U);
    uint32_t totalBlocks = 1U;
    for (uint32_t blk = 0U; blk < totalBlocks; ++blk) {
        const uint8_t seg = static_cast<uint8_t>(blk >> 1U);
        uint8_t off = static_cast<uint8_t>((blk & 1U) * 128U);
        if (seg > 0U) {
            uint8_t segByte = seg;
            (void)tb376fc_dp_aux_transfer(
                mmio, static_cast<uint8_t>(TB376FC_DP_AUX_CMD_I2C_WRITE | TB376FC_DP_AUX_CMD_I2C_MOT),
                UINT32_C(0x30), &segByte, 1U, false, nullptr);
        }
        int rc = tb376fc_dp_aux_transfer(
            mmio, static_cast<uint8_t>(TB376FC_DP_AUX_CMD_I2C_WRITE | TB376FC_DP_AUX_CMD_I2C_MOT),
            UINT32_C(0x50), &off, 1U, false, nullptr);
        if (rc != TB376FC_DP_OK) {
            return rc;
        }
        for (uint32_t pos = 0U; pos < 128U; pos += 16U) {
            const bool isLastChunk = (pos + 16U >= 128U);
            // Final 16-byte chunk sends MOT=0 (NO_SEND_STOP=0), so HW emits I2C STOP automatically.
            const uint8_t rdCmd = isLastChunk
                ? TB376FC_DP_AUX_CMD_I2C_READ
                : static_cast<uint8_t>(TB376FC_DP_AUX_CMD_I2C_READ | TB376FC_DP_AUX_CMD_I2C_MOT);
            rc = tb376fc_dp_aux_transfer(
                mmio, rdCmd, UINT32_C(0x50), outEdid + (static_cast<size_t>(blk) * 128U) + pos, 16U, true, nullptr);
            if (rc != TB376FC_DP_OK) {
                return rc;
            }
        }

        if (!tb376fc_dp_edid_verify_checksum(outEdid + (static_cast<size_t>(blk) * 128U))) {
            return TB376FC_DP_ERR_EDID;
        }
        if (blk == 0U) {
            uint32_t extCnt = outEdid[126];
            if (extCnt > (TB376FC_DP_MAX_EDID_BLOCKS - 1U)) {
                extCnt = TB376FC_DP_MAX_EDID_BLOCKS - 1U;
            }
            totalBlocks = 1U + extCnt;
            if (totalBlocks > maxBlocksCap) {
                totalBlocks = maxBlocksCap;
            }
        }
    }
    *outEdidBytes = static_cast<size_t>(totalBlocks) * 128U;
    return TB376FC_DP_OK;
}

// ============================================================================
// 6. EDID 1.4 / CTA-861 Parser, Mode Filter, Distinct RFC 4122 v5 UUID & DPI
// ============================================================================
namespace {

struct CtaVicMode {
    uint8_t  vic;
    uint16_t hActive;
    uint16_t hFp;
    uint16_t hSync;
    uint16_t hBp;
    uint16_t vActive;
    uint16_t vFp;
    uint16_t vSync;
    uint16_t vBp;
    uint32_t pclkKhz;
    uint8_t  hz;
    bool     hPos;
    bool     vPos;
};

static const CtaVicMode kCtaVicTable[] = {
    {   1U,  640U,  16U,  96U,  48U,  480U, 10U,  2U,  33U,  25175U,  60U, false, false },
    {   4U, 1280U, 110U,  40U, 220U,  720U,  5U,  5U,  20U,  74250U,  60U, true,  true  },
    {  16U, 1920U,  88U,  44U, 148U, 1080U,  4U,  5U,  36U, 148500U,  60U, true,  true  },
    {  31U, 1920U, 528U,  44U, 148U, 1080U,  4U,  5U,  36U, 148500U,  50U, true,  true  },
    {  47U, 1280U, 110U,  40U, 220U,  720U,  5U,  5U,  20U, 148500U, 120U, true,  true  },
    {  63U, 1920U,  88U,  44U, 148U, 1080U,  4U,  5U,  36U, 297000U, 120U, true,  true  },
    {  64U, 1920U, 528U,  44U, 148U, 1080U,  4U,  5U,  36U, 297000U, 100U, true,  true  },
    {  95U, 3840U, 176U,  88U, 296U, 2160U,  8U, 10U,  72U, 297000U,  30U, true,  true  },
    {  96U, 3840U,1056U,  88U, 296U, 2160U,  8U, 10U,  72U, 594000U,  50U, true,  true  },
    {  97U, 3840U, 176U,  88U, 296U, 2160U,  8U, 10U,  72U, 594000U,  60U, true,  true  },
    { 102U, 4096U,  88U,  88U, 128U, 2160U,  8U, 10U,  72U, 594000U,  60U, true,  true  },
};

void appendUniqueMode(Tb376fcDpEdidInfo *info, const Tb376fcDpTimingMode *cand) {
    if (!info || !cand || cand->hActive == 0U || cand->vActive == 0U ||
        cand->pixelClkKhz == 0U || cand->pixelClkKhz > TB376FC_DP_MAX_PCLK_KHZ) {
        return;
    }
    for (uint32_t i = 0U; i < info->modeCount; ++i) {
        if (info->modes[i].hActive == cand->hActive &&
            info->modes[i].vActive == cand->vActive &&
            info->modes[i].refreshHz == cand->refreshHz) {
            if (cand->preferred) {
                info->modes[i].preferred = true;
            }
            return;
        }
    }
    if (info->modeCount >= TB376FC_DP_MAX_MODES) {
        return;
    }
    Tb376fcDpTimingMode *dst = &info->modes[info->modeCount];
    dpCopyMem(dst, cand, sizeof(*dst));
    dst->timingId = TB376FC_DP_EXT_TIMING_ID_BASE + info->modeCount;
    info->modeCount += 1U;
}

bool parseDtd18(const uint8_t d[18], bool preferred, Tb376fcDpTimingMode *out) {
    const uint32_t pclk10 = static_cast<uint32_t>(d[0]) | (static_cast<uint32_t>(d[1]) << 8U);
    if (pclk10 == 0U || (d[17] & 0x80U) != 0U) {
        return false; // Reject non-DTD descriptors and interlaced timings
    }
    const uint32_t hActive = static_cast<uint32_t>(d[2]) | (static_cast<uint32_t>(d[4] & 0xf0U) << 4U);
    const uint32_t hBlank  = static_cast<uint32_t>(d[3]) | (static_cast<uint32_t>(d[4] & 0x0fU) << 8U);
    const uint32_t vActive = static_cast<uint32_t>(d[5]) | (static_cast<uint32_t>(d[7] & 0xf0U) << 4U);
    const uint32_t vBlank  = static_cast<uint32_t>(d[6]) | (static_cast<uint32_t>(d[7] & 0x0fU) << 8U);
    const uint32_t hFp     = static_cast<uint32_t>(d[8]) | (static_cast<uint32_t>(d[11] & 0xc0U) << 2U);
    const uint32_t hSync   = static_cast<uint32_t>(d[9]) | (static_cast<uint32_t>(d[11] & 0x30U) << 4U);
    const uint32_t vFp     = static_cast<uint32_t>((d[10] >> 4U) & 0x0fU) | (static_cast<uint32_t>(d[11] & 0x0cU) << 2U);
    const uint32_t vSync   = static_cast<uint32_t>(d[10] & 0x0fU) | (static_cast<uint32_t>(d[11] & 0x03U) << 4U);

    if (hActive < 320U || vActive < 200U || hBlank < (hFp + hSync) || vBlank < (vFp + vSync)) {
        return false;
    }
    const uint32_t hTotal = hActive + hBlank;
    const uint32_t vTotal = vActive + vBlank;
    const uint32_t pclkKhz = pclk10 * 10U;
    const uint64_t denom = static_cast<uint64_t>(hTotal) * static_cast<uint64_t>(vTotal);
    if (denom == 0ULL) {
        return false;
    }
    const uint32_t hz = static_cast<uint32_t>(((static_cast<uint64_t>(pclkKhz) * 1000ULL) + (denom / 2ULL)) / denom);

    dpZeroMem(out, sizeof(*out));
    out->hActive     = hActive;
    out->hFrontPorch = hFp;
    out->hSyncWidth  = hSync;
    out->hBackPorch  = hBlank - hFp - hSync;
    out->hTotal      = hTotal;
    out->vActive     = vActive;
    out->vFrontPorch = vFp;
    out->vSyncWidth  = vSync;
    out->vBackPorch  = vBlank - vFp - vSync;
    out->vTotal      = vTotal;
    out->pixelClkKhz = pclkKhz;
    out->refreshHz   = (hz > 0U) ? hz : 60U;
    out->hSyncPos    = (d[17] & 0x02U) != 0U;
    out->vSyncPos    = (d[17] & 0x04U) != 0U;
    out->preferred   = preferred;
    return true;
}

void parseCta861Block(const uint8_t blk[128], Tb376fcDpEdidInfo *info) {
    if (blk[0] != 0x02U || blk[1] < 0x01U) {
        return;
    }
    if ((blk[3] & 0x40U) != 0U) {
        info->basicAudioSupported = true;
    }
    uint32_t dtdOff = blk[2];
    if (dtdOff < 4U || dtdOff > 127U) {
        return;
    }

    // Walk CTA-861 Data Block Collection [4 .. dtdOff)
    uint32_t pos = 4U;
    while (pos < dtdOff) {
        const uint8_t hdr = blk[pos];
        const uint8_t tag = static_cast<uint8_t>((hdr >> 5U) & 0x07U);
        const uint8_t len = static_cast<uint8_t>(hdr & 0x1fU);
        pos += 1U;
        if (pos + len > dtdOff) {
            break;
        }
        if (tag == 1U) {
            // Audio Data Block: 3-byte Short Audio Descriptors (SAD)
            for (uint32_t i = 0U; i + 3U <= len; i += 3U) {
                const uint8_t b0 = blk[pos + i + 0U];
                const uint8_t b1 = blk[pos + i + 1U];
                const uint8_t b2 = blk[pos + i + 2U];
                const uint8_t fmtCode = static_cast<uint8_t>((b0 >> 3U) & 0x0fU);
                const uint8_t ch = static_cast<uint8_t>((b0 & 0x07U) + 1U);
                if (fmtCode == 1U) {
                    info->lpcmSupported = true;
                    info->audioSampleRateMask |= static_cast<uint8_t>(b1 & 0x7fU);
                    info->audioBitDepthMask   |= static_cast<uint8_t>(b2 & 0x07U);
                    if (ch > info->audioMaxChannels) {
                        info->audioMaxChannels = ch;
                    }
                } else if (fmtCode == 11U || fmtCode == 12U || fmtCode == 10U) {
                    // DTS-HD (11), Dolby TrueHD/MAT (12), E-AC3 (10) -> HBR capable
                    info->hbrSupported = true;
                    info->audioSampleRateMask |= static_cast<uint8_t>(b1 & 0x7fU);
                    if (ch > info->audioMaxChannels) {
                        info->audioMaxChannels = ch;
                    }
                }
            }
        } else if (tag == 2U) {
            // Video Data Block: CTA-861-G/H Short Video Descriptors
            //   1..64: non-native VIC 1..64; 65..127: non-native VIC 65..127;
            //   129..192: native VIC 1..64 (svd & 0x7f); 193..253: non-native VIC 193..253.
            for (uint32_t i = 0U; i < len; ++i) {
                const uint8_t svd = blk[pos + i];
                if (svd == 0U || svd == 128U || svd >= 254U) {
                    continue;
                }
                const bool nativeVic = (svd >= 129U && svd <= 192U);
                const uint8_t vic = nativeVic ? static_cast<uint8_t>(svd & 0x7fU) : svd;
                for (size_t k = 0U; k < (sizeof(kCtaVicTable) / sizeof(kCtaVicTable[0])); ++k) {
                    if (kCtaVicTable[k].vic == vic) {
                        Tb376fcDpTimingMode m;
                        dpZeroMem(&m, sizeof(m));
                        m.hActive     = kCtaVicTable[k].hActive;
                        m.hFrontPorch = kCtaVicTable[k].hFp;
                        m.hSyncWidth  = kCtaVicTable[k].hSync;
                        m.hBackPorch  = kCtaVicTable[k].hBp;
                        m.hTotal      = m.hActive + m.hFrontPorch + m.hSyncWidth + m.hBackPorch;
                        m.vActive     = kCtaVicTable[k].vActive;
                        m.vFrontPorch = kCtaVicTable[k].vFp;
                        m.vSyncWidth  = kCtaVicTable[k].vSync;
                        m.vBackPorch  = kCtaVicTable[k].vBp;
                        m.vTotal      = m.vActive + m.vFrontPorch + m.vSyncWidth + m.vBackPorch;
                        m.pixelClkKhz = kCtaVicTable[k].pclkKhz;
                        m.refreshHz   = kCtaVicTable[k].hz;
                        m.hSyncPos    = kCtaVicTable[k].hPos;
                        m.vSyncPos    = kCtaVicTable[k].vPos;
                        m.preferred   = nativeVic && (info->modeCount == 0U);
                        appendUniqueMode(info, &m);
                        break;
                    }
                }
            }
        } else if (tag == 4U && len >= 1U) {
            // Speaker Allocation Data Block
            info->speakerAllocMask |= blk[pos];
        }
        pos += len;
    }

    // CTA-861 Detailed Timing Descriptors
    for (uint32_t off = dtdOff; off + 18U <= 127U; off += 18U) {
        Tb376fcDpTimingMode m;
        if (parseDtd18(blk + off, false, &m)) {
            appendUniqueMode(info, &m);
        }
    }
}

void parseDisplayIdBlock(const uint8_t blk[128], Tb376fcDpEdidInfo *info) {
    if (blk[0] != 0x70U) {
        return;
    }
    const uint8_t verMaj = static_cast<uint8_t>(blk[1] >> 4U);
    if (verMaj != 1U && verMaj != 2U) {
        return;
    }
    const uint32_t secLen = blk[2];
    if (secLen < 3U || secLen > 121U) {
        return;
    }
    // Verify DisplayID inner section checksum covering header [1..4], payload [5..4+secLen],
    // and section checksum byte [5+secLen] (strictly inside EDID extension bytes [1..126]).
    uint32_t innerSum = 0U;
    for (uint32_t i = 1U; i <= (5U + secLen); ++i) {
        innerSum += blk[i];
    }
    if ((innerSum & 0xffU) != 0U) {
        return;
    }

    const uint32_t end = 5U + secLen;
    uint32_t pos = 5U;
    while (pos + 3U <= end) {
        const uint8_t dtag = blk[pos];
        const uint8_t dlen = blk[pos + 2U];
        if (dtag == 0U && dlen == 0U) {
            break; // Zero-padding terminator
        }
        if ((pos + 3U + dlen) > end) {
            break; // Truncated DisplayID data block
        }
        const bool isType1 = (verMaj == 1U && dtag == 0x03U);
        const bool isType7 = (verMaj == 2U && dtag == 0x22U);
        if (isType1 || isType7) {
            for (uint32_t off = pos + 3U; (off + 20U) <= (pos + 3U + dlen); off += 20U) {
                const uint8_t *t = blk + off;
                const uint8_t flags = t[3];
                if ((flags & 0x10U) != 0U) {
                    continue; // Skip interlaced timings
                }
                const uint32_t pclkRaw =
                    static_cast<uint32_t>(t[0]) |
                    (static_cast<uint32_t>(t[1]) << 8U) |
                    (static_cast<uint32_t>(t[2]) << 16U);
                // DisplayID 1.x Type I encodes (pclk_10khz - 1); DisplayID 2.0 Type VII encodes (pclk_1khz - 1).
                const uint64_t pclk64 = isType1
                    ? ((static_cast<uint64_t>(pclkRaw) + 1ULL) * 10ULL)
                    : (static_cast<uint64_t>(pclkRaw) + 1ULL);
                if (pclk64 == 0ULL || pclk64 > static_cast<uint64_t>(TB376FC_DP_MAX_PCLK_KHZ)) {
                    continue;
                }
                const uint32_t hActive = (static_cast<uint32_t>(t[4]) | (static_cast<uint32_t>(t[5]) << 8U)) + 1U;
                const uint32_t hBlank  = (static_cast<uint32_t>(t[6]) | (static_cast<uint32_t>(t[7]) << 8U)) + 1U;
                const uint32_t hFpRaw  = static_cast<uint32_t>(t[8]) | (static_cast<uint32_t>(t[9]) << 8U);
                const uint32_t hFp     = (hFpRaw & 0x7fffU) + 1U;
                const bool     hPos    = (hFpRaw & 0x8000U) != 0U;
                const uint32_t hSync   = (static_cast<uint32_t>(t[10]) | (static_cast<uint32_t>(t[11]) << 8U)) + 1U;
                const uint32_t vActive = (static_cast<uint32_t>(t[12]) | (static_cast<uint32_t>(t[13]) << 8U)) + 1U;
                const uint32_t vBlank  = (static_cast<uint32_t>(t[14]) | (static_cast<uint32_t>(t[15]) << 8U)) + 1U;
                const uint32_t vFpRaw  = static_cast<uint32_t>(t[16]) | (static_cast<uint32_t>(t[17]) << 8U);
                const uint32_t vFp     = (vFpRaw & 0x7fffU) + 1U;
                const bool     vPos    = (vFpRaw & 0x8000U) != 0U;
                const uint32_t vSync   = (static_cast<uint32_t>(t[18]) | (static_cast<uint32_t>(t[19]) << 8U)) + 1U;

                if (hActive < 320U || vActive < 200U || hBlank < (hFp + hSync) || vBlank < (vFp + vSync)) {
                    continue;
                }
                const uint32_t hTotal = hActive + hBlank;
                const uint32_t vTotal = vActive + vBlank;
                const uint64_t denom = static_cast<uint64_t>(hTotal) * static_cast<uint64_t>(vTotal);
                if (denom == 0ULL) {
                    continue;
                }
                const uint32_t hz = static_cast<uint32_t>(((pclk64 * 1000ULL) + (denom / 2ULL)) / denom);

                Tb376fcDpTimingMode m;
                dpZeroMem(&m, sizeof(m));
                m.hActive     = hActive;
                m.hFrontPorch = hFp;
                m.hSyncWidth  = hSync;
                m.hBackPorch  = hBlank - hFp - hSync;
                m.hTotal      = hTotal;
                m.vActive     = vActive;
                m.vFrontPorch = vFp;
                m.vSyncWidth  = vSync;
                m.vBackPorch  = vBlank - vFp - vSync;
                m.vTotal      = vTotal;
                m.pixelClkKhz = static_cast<uint32_t>(pclk64);
                m.refreshHz   = (hz > 0U) ? hz : 60U;
                m.hSyncPos    = hPos;
                m.vSyncPos    = vPos;
                // Preserve Base EDID DTD0 as preferred when already present
                m.preferred   = ((flags & 0x80U) != 0U) && (info->modeCount == 0U);
                appendUniqueMode(info, &m);
            }
        }
        pos += 3U + dlen;
    }
}

uint64_t fnv1aMix(uint64_t h, const uint8_t *data, size_t len) {
    for (size_t i = 0U; i < len; ++i) {
        h ^= static_cast<uint64_t>(data[i]);
        h *= UINT64_C(0x100000001b3);
    }
    return h;
}

} // namespace

extern "C" bool tb376fc_dp_edid_verify_checksum(const uint8_t block[128]) {
    if (!block) {
        return false;
    }
    uint32_t sum = 0U;
    for (uint32_t i = 0U; i < 128U; ++i) {
        sum += block[i];
    }
    return (sum & 0xffU) == 0U;
}

extern "C" int tb376fc_dp_edid_parse(
    const uint8_t *edidBytes,
    size_t edidLen,
    Tb376fcDpEdidInfo *outInfo) {
    if (!edidBytes || !outInfo || edidLen < 128U) {
        return TB376FC_DP_ERR_ARG;
    }
    dpZeroMem(outInfo, sizeof(*outInfo));

    // Verify 8-byte EDID 1.x header & base block checksum
    static const uint8_t kEdidHdr[8] = { 0x00U, 0xffU, 0xffU, 0xffU, 0xffU, 0xffU, 0xffU, 0x00U };
    for (uint32_t i = 0U; i < 8U; ++i) {
        if (edidBytes[i] != kEdidHdr[i]) {
            return TB376FC_DP_ERR_EDID;
        }
    }
    if (!tb376fc_dp_edid_verify_checksum(edidBytes)) {
        return TB376FC_DP_ERR_EDID;
    }

    const uint16_t mfgRaw = static_cast<uint16_t>(
        (static_cast<uint16_t>(edidBytes[8]) << 8U) | static_cast<uint16_t>(edidBytes[9]));
    outInfo->manufacturerId[0] = static_cast<char>(((mfgRaw >> 10U) & 0x1fU) + 64U);
    outInfo->manufacturerId[1] = static_cast<char>(((mfgRaw >> 5U) & 0x1fU) + 64U);
    outInfo->manufacturerId[2] = static_cast<char>((mfgRaw & 0x1fU) + 64U);
    outInfo->manufacturerId[3] = '\0';

    outInfo->productId = static_cast<uint16_t>(
        static_cast<uint16_t>(edidBytes[10]) | (static_cast<uint16_t>(edidBytes[11]) << 8U));
    outInfo->serialNumber =
        static_cast<uint32_t>(edidBytes[12]) |
        (static_cast<uint32_t>(edidBytes[13]) << 8U) |
        (static_cast<uint32_t>(edidBytes[14]) << 16U) |
        (static_cast<uint32_t>(edidBytes[15]) << 24U);
    outInfo->edidVersion  = edidBytes[18];
    outInfo->edidRevision = edidBytes[19];
    outInfo->widthCm      = edidBytes[21];
    outInfo->heightCm     = edidBytes[22];

    // Parse 4 base 18-byte descriptor blocks (offsets 54, 72, 90, 108)
    for (uint32_t slot = 0U; slot < 4U; ++slot) {
        const uint8_t *d = edidBytes + 54U + (slot * 18U);
        if (d[0] == 0U && d[1] == 0U && d[2] == 0U && d[3] == 0xfcU) {
            // Monitor Name descriptor (up to 13 ASCII chars, terminated by 0x0a)
            uint32_t outIdx = 0U;
            for (uint32_t c = 0U; c < 13U && outIdx < 15U; ++c) {
                const uint8_t ch = d[5U + c];
                if (ch == 0x0aU || ch == 0x00U) {
                    break;
                }
                if (ch >= 0x20U && ch <= 0x7eU) {
                    outInfo->monitorName[outIdx++] = static_cast<char>(ch);
                }
            }
            while (outIdx > 0U && outInfo->monitorName[outIdx - 1U] == ' ') {
                --outIdx;
            }
            outInfo->monitorName[outIdx] = '\0';
        } else {
            Tb376fcDpTimingMode m;
            if (parseDtd18(d, (outInfo->modeCount == 0U), &m)) {
                appendUniqueMode(outInfo, &m);
            }
        }
    }

    // Parse CTA-861 extension blocks
    uint32_t availBlocks = static_cast<uint32_t>(edidLen / 128U);
    if (availBlocks > TB376FC_DP_MAX_EDID_BLOCKS) {
        availBlocks = TB376FC_DP_MAX_EDID_BLOCKS;
    }
    const uint32_t declBlocks = 1U + static_cast<uint32_t>(edidBytes[126]);
    const uint32_t blocks = (availBlocks < declBlocks) ? availBlocks : declBlocks;
    outInfo->blockCount = static_cast<uint8_t>(blocks);
    const size_t copyBytes = static_cast<size_t>(blocks) * 128U;
    if (copyBytes <= sizeof(outInfo->rawBytes)) {
        dpCopyMem(outInfo->rawBytes, edidBytes, copyBytes);
        outInfo->rawByteCount = static_cast<uint16_t>(copyBytes);
    }

    for (uint32_t blk = 1U; blk < blocks; ++blk) {
        const uint8_t *ext = edidBytes + (static_cast<size_t>(blk) * 128U);
        if (tb376fc_dp_edid_verify_checksum(ext)) {
            if (ext[0] == 0x02U) {
                parseCta861Block(ext, outInfo);
            } else if (ext[0] == 0x70U) {
                parseDisplayIdBlock(ext, outInfo);
            }
        }
    }

    if (outInfo->monitorName[0] == '\0') {
        outInfo->monitorName[0] = 'D';
        outInfo->monitorName[1] = 'P';
        outInfo->monitorName[2] = '\0';
    }
    outInfo->valid = (outInfo->modeCount > 0U);
    return outInfo->valid ? TB376FC_DP_OK : TB376FC_DP_ERR_EDID;
}

extern "C" bool tb376fc_dp_mode_fits_link_ex(
    const Tb376fcDpTimingMode *mode,
    uint32_t linkRateKhz,
    uint8_t laneCount,
    uint8_t bpc,
    bool sscEnabled) {
    if (!mode || mode->pixelClkKhz == 0U || mode->pixelClkKhz > TB376FC_DP_MAX_PCLK_KHZ ||
        linkRateKhz == 0U || (laneCount != 1U && laneCount != 2U && laneCount != 4U) ||
        (bpc != 6U && bpc != 8U && bpc != 10U)) {
        return false;
    }
    // 8b/10b DP payload capacity (kbps) = linkRateKhz * laneCount * 8
    // When SSC is active, reserve VESA DP 1.4 -0.5% worst-case downspread safety margin (995/1000).
    // Video required rate (kbps) = pixelClkKhz * 3 * bpc
    uint64_t availKbps = static_cast<uint64_t>(linkRateKhz) * static_cast<uint64_t>(laneCount) * 8ULL;
    if (sscEnabled) {
        availKbps = (availKbps * TB376FC_DP_SSC_MARGIN_NUM) / TB376FC_DP_SSC_MARGIN_DEN;
    }
    const uint64_t reqKbps = static_cast<uint64_t>(mode->pixelClkKhz) * 3ULL * static_cast<uint64_t>(bpc);
    return reqKbps <= availKbps;
}

extern "C" bool tb376fc_dp_mode_fits_link(
    const Tb376fcDpTimingMode *mode,
    uint32_t linkRateKhz,
    uint8_t laneCount,
    uint8_t bpc) {
    return tb376fc_dp_mode_fits_link_ex(mode, linkRateKhz, laneCount, bpc, false);
}

extern "C" bool tb376fc_dp_mode_is_scanout_capable(
    const Tb376fcDpTimingMode *mode,
    uint32_t maxWidthCap) {
    if (!mode || mode->hActive < 320U || mode->vActive < 200U ||
        mode->vActive > 4320U || mode->pixelClkKhz == 0U ||
        mode->pixelClkKhz > TB376FC_DP_MAX_PCLK_KHZ) {
        return false;
    }
    const uint32_t widthCap = (maxWidthCap > 0U && maxWidthCap <= 5120U) ? maxWidthCap : UINT32_C(5120);
    if (mode->hActive > widthCap) {
        return false;
    }
    Tb376fcDpDpuTopology topo;
    if (tb376fc_dp_dpu_plan_topology_for_mode(mode, &topo) != TB376FC_DP_OK) {
        return false;
    }
    const uint64_t minFrameBytes =
        static_cast<uint64_t>(mode->hActive) * 4ULL * static_cast<uint64_t>(mode->vActive);
    return (minFrameBytes > 0ULL) && (minFrameBytes <= TB376FC_DP_CB2_EXT_SLOT_BYTES);
}

extern "C" int tb376fc_dp_select_best_mode_ex(
    const Tb376fcDpEdidInfo *edid,
    uint32_t linkRateKhz,
    uint8_t laneCount,
    uint32_t maxWidthCap,
    bool sscEnabled,
    uint32_t maxRefreshHz,
    Tb376fcDpTimingMode *outMode) {
    if (!edid || !edid->valid || !outMode) {
        return TB376FC_DP_ERR_ARG;
    }
    const uint32_t widthCap = (maxWidthCap > 0U) ? maxWidthCap : UINT32_C(5120);
    const uint32_t srcCnt = (edid->modeCount <= TB376FC_DP_MAX_MODES) ? edid->modeCount : TB376FC_DP_MAX_MODES;

    // Legacy 60 Hz default policy (maxRefreshHz == 0): bit-identical to original behavior
    if (maxRefreshHz == TB376FC_DP_MAX_HZ_LEGACY_DEFAULT) {
        int bestIdx = -1;
        uint64_t bestScore = 0ULL;
        for (uint32_t i = 0U; i < srcCnt; ++i) {
            const Tb376fcDpTimingMode *m = &edid->modes[i];
            if (!tb376fc_dp_mode_is_scanout_capable(m, widthCap) ||
                !tb376fc_dp_mode_fits_link_ex(m, linkRateKhz, laneCount, 8U, sscEnabled)) {
                continue;
            }
            if (m->preferred) {
                dpCopyMem(outMode, m, sizeof(*outMode));
                return TB376FC_DP_OK;
            }
            const uint64_t score = static_cast<uint64_t>(m->hActive) *
                                   static_cast<uint64_t>(m->vActive) *
                                   static_cast<uint64_t>(m->refreshHz);
            if (score > bestScore) {
                bestScore = score;
                bestIdx = static_cast<int>(i);
            }
        }
        if (bestIdx < 0) {
            return TB376FC_DP_ERR_MODE;
        }
        dpCopyMem(outMode, &edid->modes[bestIdx], sizeof(*outMode));
        return TB376FC_DP_OK;
    }

    // Policy-gated refresh selection (maxRefreshHz in [60..240]):
    // Strictly gated on scanout capability, negotiated laneCount x linkRate (+ SSC), and refreshHz <= maxRefreshHz.
    uint32_t prefW = 0U, prefH = 0U;
    for (uint32_t i = 0U; i < srcCnt; ++i) {
        const Tb376fcDpTimingMode *m = &edid->modes[i];
        if (m->preferred && tb376fc_dp_mode_is_scanout_capable(m, widthCap)) {
            prefW = m->hActive;
            prefH = m->vActive;
            break;
        }
    }

    int bestNatIdx = -1;
    uint32_t bestNatHz = 0U;
    bool bestNatPref = false;
    int bestAnyIdx = -1;
    uint64_t bestAnyScore = 0ULL;

    for (uint32_t i = 0U; i < srcCnt; ++i) {
        const Tb376fcDpTimingMode *m = &edid->modes[i];
        const uint32_t hz = (m->refreshHz > 0U) ? m->refreshHz : 60U;
        if (hz > maxRefreshHz ||
            !tb376fc_dp_mode_is_scanout_capable(m, widthCap) ||
            !tb376fc_dp_mode_fits_link_ex(m, linkRateKhz, laneCount, 8U, sscEnabled)) {
            continue;
        }
        if (prefW > 0U && m->hActive == prefW && m->vActive == prefH) {
            if (bestNatIdx < 0 || hz > bestNatHz || (hz == bestNatHz && m->preferred && !bestNatPref)) {
                bestNatIdx  = static_cast<int>(i);
                bestNatHz   = hz;
                bestNatPref = m->preferred;
            }
        }
        const uint64_t score = static_cast<uint64_t>(m->hActive) *
                               static_cast<uint64_t>(m->vActive) *
                               static_cast<uint64_t>(hz);
        if (score > bestAnyScore) {
            bestAnyScore = score;
            bestAnyIdx = static_cast<int>(i);
        }
    }

    const int chosenIdx = (bestNatIdx >= 0) ? bestNatIdx : bestAnyIdx;
    if (chosenIdx < 0) {
        return TB376FC_DP_ERR_MODE;
    }
    dpCopyMem(outMode, &edid->modes[chosenIdx], sizeof(*outMode));
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_select_best_mode(
    const Tb376fcDpEdidInfo *edid,
    uint32_t linkRateKhz,
    uint8_t laneCount,
    uint32_t maxWidthCap,
    Tb376fcDpTimingMode *outMode) {
    return tb376fc_dp_select_best_mode_ex(
        edid, linkRateKhz, laneCount, maxWidthCap, false, TB376FC_DP_MAX_HZ_LEGACY_DEFAULT, outMode);
}

extern "C" void tb376fc_dp_build_ext_uuid(
    const Tb376fcDpEdidInfo *edid,
    uint64_t chipSeed,
    uint8_t outUuid[16]) {
    if (!outUuid) {
        return;
    }
    // Domain-separated RFC 4122 v5 UUID guaranteed distinct from internal NativeLegacyDisplay UUID
    static const uint8_t kNs[16] = {
        0x54U, 0x42U, 0x33U, 0x37U, 0x36U, 0x46U, 0x43U, 0x2dU,
        0x44U, 0x50U, 0x2dU, 0x45U, 0x58U, 0x54U, 0x50U, 0x31U
    };
    uint64_t h0 = UINT64_C(0xcbf29ce484222325);
    uint64_t h1 = UINT64_C(0x84222325cbf29ce4) ^ chipSeed;
    h0 = fnv1aMix(h0, kNs, sizeof(kNs));
    h1 = fnv1aMix(h1, kNs, sizeof(kNs));
    if (edid) {
        h0 = fnv1aMix(h0, reinterpret_cast<const uint8_t *>(edid->manufacturerId), 3U);
        const uint8_t ids[6] = {
            static_cast<uint8_t>(edid->productId & 0xffU),
            static_cast<uint8_t>((edid->productId >> 8U) & 0xffU),
            static_cast<uint8_t>(edid->serialNumber & 0xffU),
            static_cast<uint8_t>((edid->serialNumber >> 8U) & 0xffU),
            static_cast<uint8_t>((edid->serialNumber >> 16U) & 0xffU),
            static_cast<uint8_t>((edid->serialNumber >> 24U) & 0xffU)
        };
        h0 = fnv1aMix(h0, ids, sizeof(ids));
        h1 = fnv1aMix(h1, ids, sizeof(ids));
        h1 = fnv1aMix(h1, reinterpret_cast<const uint8_t *>(edid->monitorName), 15U);
    }
    h0 ^= (h1 >> 17U) ^ (chipSeed * UINT64_C(0x9e3779b97f4a7c15));
    h1 ^= (h0 << 13U) ^ UINT64_C(0x517cc1b727220a95);

    for (uint32_t i = 0U; i < 8U; ++i) {
        outUuid[i]      = static_cast<uint8_t>((h0 >> (56U - (i * 8U))) & 0xffU);
        outUuid[8U + i] = static_cast<uint8_t>((h1 >> (56U - (i * 8U))) & 0xffU);
    }
    // Stamp RFC 4122 version 5 & variant 0b10
    outUuid[6] = static_cast<uint8_t>((outUuid[6] & 0x0fU) | 0x50U);
    outUuid[8] = static_cast<uint8_t>((outUuid[8] & 0x3fU) | 0x80U);
}

extern "C" uint32_t tb376fc_dp_compute_dpi(
    const Tb376fcDpEdidInfo *edid,
    uint32_t widthPx,
    uint32_t heightPx) {
    (void)heightPx;
    if (!edid || edid->widthCm == 0U || widthPx == 0U) {
        return 96U;
    }
    const uint64_t num = (static_cast<uint64_t>(widthPx) * 254ULL) + (static_cast<uint64_t>(edid->widthCm) * 50ULL);
    const uint64_t den = static_cast<uint64_t>(edid->widthCm) * 100ULL;
    const uint32_t dpi = static_cast<uint32_t>(num / den);
    return (dpi >= 48U && dpi <= 600U) ? dpi : 96U;
}

// ============================================================================
// 7. DP 1.4 Link Training (CR+EQ Fallback HBR3->HBR2->HBR->RBR), MSA & IRQ_HPD
// ============================================================================
namespace {

bool checkCrDone(const uint8_t laneSts[2], uint8_t laneCount) {
    for (uint8_t i = 0U; i < laneCount; ++i) {
        const uint8_t b = laneSts[i >> 1U];
        const uint8_t nib = ((i & 1U) == 0U) ? (b & 0x0fU) : ((b >> 4U) & 0x0fU);
        if ((nib & 0x01U) == 0U) {
            return false;
        }
    }
    return true;
}

bool checkEqDone(const uint8_t laneSts[2], uint8_t alignSts, uint8_t laneCount) {
    if ((alignSts & 0x01U) == 0U) {
        return false;
    }
    for (uint8_t i = 0U; i < laneCount; ++i) {
        const uint8_t b = laneSts[i >> 1U];
        const uint8_t nib = ((i & 1U) == 0U) ? (b & 0x0fU) : ((b >> 4U) & 0x0fU);
        if ((nib & 0x07U) != 0x07U) {
            return false;
        }
    }
    return true;
}

void extractAdjustReq(const uint8_t adj[2], uint8_t laneCount, uint8_t swing[4], uint8_t pre[4]) {
    for (uint8_t i = 0U; i < laneCount; ++i) {
        const uint8_t b = adj[i >> 1U];
        const uint8_t nib = ((i & 1U) == 0U) ? (b & 0x0fU) : ((b >> 4U) & 0x0fU);
        uint8_t sw = static_cast<uint8_t>(nib & 0x03U);
        uint8_t pr = static_cast<uint8_t>((nib >> 2U) & 0x03U);
        if (sw + pr > 3U) {
            pr = static_cast<uint8_t>(3U - sw);
        }
        swing[i] = sw;
        pre[i]   = pr;
    }
}

void buildDpcdLaneSet(uint8_t laneCount, const uint8_t swing[4], const uint8_t pre[4], uint8_t out[4]) {
    for (uint8_t i = 0U; i < 4U; ++i) {
        if (i < laneCount) {
            uint8_t v = static_cast<uint8_t>((swing[i] & 0x03U) | ((pre[i] & 0x03U) << 3U));
            if (swing[i] >= 3U) {
                v |= 0x04U; // MAX_SWING_REACHED
            }
            if (pre[i] >= 3U || (swing[i] + pre[i] >= 3U)) {
                v |= 0x20U; // MAX_PRE_EMPHASIS_REACHED
            }
            out[i] = v;
        } else {
            out[i] = 0U;
        }
    }
}

uint32_t dpcdEqIntervalUs(const uint8_t dpcd[16]) {
    if (!dpcd) {
        return 400U;
    }
    const uint8_t code = static_cast<uint8_t>(dpcd[TB376FC_DPCD_TRAINING_AUX_RD_INT] & 0x7fU);
    switch (code) {
    case 0U: return 400U;
    case 1U: return 4000U;
    case 2U: return 8000U;
    case 3U: return 12000U;
    case 4U: return 16000U;
    default: return 16000U;
    }
}

int trainSingleRateLanes(
    const Tb376fcDpMmioOps *mmio,
    uint8_t rateCode,
    uint8_t lanes,
    const uint8_t dpcdCaps[16],
    Tb376fcDpPll4nmConfig *outPll,
    Tb376fcDpLinkTrainResult *outRes,
    bool *ioLoggedCrDiag) {
    const uint32_t rateKhz = linkRateCodeToKhz(rateCode);
    if (rateKhz == 0U) {
        return TB376FC_DP_ERR_ARG;
    }

    Tb376fcDpPll4nmConfig pllCfg;
    int rc = tb376fc_dp_pll_4nm_calc(rateKhz, &pllCfg);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    // Gate SSC on sink DPCD 0x0003[0] MAX_DOWNSPREAD (default OFF when caps absent)
    pllCfg.sscEnabled = (dpcdCaps != nullptr) && ((dpcdCaps[TB376FC_DPCD_MAX_DOWNSPREAD] & 0x01U) != 0U);
    const bool tps3Supported = (dpcdCaps != nullptr) && ((dpcdCaps[TB376FC_DPCD_MAX_LANE_COUNT] & 0x40U) != 0U);
    const bool tps4Supported = (dpcdCaps != nullptr) && ((dpcdCaps[TB376FC_DPCD_MAX_DOWNSPREAD] & 0x80U) != 0U);
    const bool enhancedFrame = (dpcdCaps == nullptr) || ((dpcdCaps[TB376FC_DPCD_MAX_LANE_COUNT] & 0x80U) != 0U);
    const uint32_t eqDelayUs = dpcdEqIntervalUs(dpcdCaps);

    // Exact stock msm_drm.ko dp_ctrl_on@0x28e98 -> dp_ctrl_configure_source_link_params ->
    // dp_ctrl_setup_main_link@0x2a9a4 sequence:
    //   0. dp_catalog_ctrl_phy_lane_cfg_v420 (update DP_PHY_SPARE0 lanes + DP_PHY_MODE before PLL)
    //   1. Configure & lock 4nm-v1.1 DP PLL
    //   2. Enable DISPCC DPTX0 link clocks (link_clk_src, link_clk, link_intf_clk) BEFORE dp_link MMIO!
    //   3. dp_catalog_ctrl_late_phy_init + dp_catalog_ctrl_lane_pnswap_v420
    //   4. dp_ctrl_configure_source_link_params(1): LANE_MAP, MST(0), CONFIG_CTRL, MAINLINK_LEVELS,
    //      FEC(0), MAINLINK_CTRL RMW reset pulse -> enable
    //   5. dp_catalog_ctrl_reset (DP_AHB+0x10 SW_RESET |=1 -> 1 ms -> &=~1) WITH LINK_CLK ACTIVE!
    //   6. DPCD 0x600/0x100/0x101/0x107/0x108 -> STATE_CTRL=0 -> swing/pre(0,0) -> STATE_CTRL=TP1 +
    //      poll DP_MAINLINK_READY BIT(3) -> DPCD 0x102=0x21
    const uint64_t phy  = TB376FC_DP_PHY_PA;
    const uint64_t ahb  = TB376FC_DP_AHB_PA;
    const uint64_t link = TB376FC_DP_LINK_PA;

    uint32_t spare0 = 0U;
    (void)dpSafeRead32(mmio, phy + TB376FC_DP_PHY_SPARE0, &spare0, true);
    const uint32_t orientVal = (((spare0 >> 4U) & 0x0fU) != 0U) ? ((spare0 >> 4U) & 0x0fU) : UINT32_C(1);
    const bool flipped = (orientVal == 2U);
    const uint32_t newSpare0 = (orientVal << 4U) | (static_cast<uint32_t>(lanes) & 0x0fU);
    const uint32_t newPhyMode = flipped ? UINT32_C(0x4c) : UINT32_C(0x5c);
    if (dpSafeWrite32(mmio, phy + TB376FC_DP_PHY_SPARE0, newSpare0, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, phy + TB376FC_DP_PHY_MODE, newPhyMode, true) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);

    dpStepLog(TB376FC_DP_STEP_PLL, false, 0, rateKhz, lanes);
    rc = tb376fc_dp_pll_4nm_configure(mmio, &pllCfg);
    dpStepLog(TB376FC_DP_STEP_PLL, true, rc, pllCfg.vcoRateKhz, pllCfg.vcoDivClkKhz);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }

    bool linkClksOn = false;
    bool mainlinkOn = false;
    auto cleanupFailedAttempt = [&]() {
        if (mainlinkOn) {
            uint8_t tpOff = 0x00U;
            (void)tb376fc_dp_aux_write_dpcd(mmio, TB376FC_DPCD_TRAINING_PATTERN_SET, &tpOff, 1U);
            uint32_t curMl = 0U;
            (void)dpSafeRead32(mmio, link + TB376FC_DP_LINK_MAINLINK_CTRL, &curMl, true);
            (void)dpSafeWrite32(mmio, link + TB376FC_DP_LINK_MAINLINK_CTRL, curMl & ~UINT32_C(0x3), true);
            (void)dpSafeWrite32(mmio, link + TB376FC_DP_LINK_STATE_CTRL, UINT32_C(0x00), true);
            doDsb(mmio);
        }
        if (linkClksOn) {
            (void)tb376fc_dp_disable_link_clocks(mmio);
        }
        (void)tb376fc_dp_pll_4nm_disable(mmio);
        doUdelay(mmio, 20000U); // Verified msm_drm.ko dp_ctrl_on@0x29038: msleep(20)
    };

    dpStepLog(TB376FC_DP_STEP_LINK_CLKS, false, 0, rateKhz, lanes);
    rc = tb376fc_dp_enable_link_clocks(mmio, &pllCfg);
    dpStepLog(TB376FC_DP_STEP_LINK_CLKS, true, rc, rateKhz, lanes);
    if (rc != TB376FC_DP_OK) {
        cleanupFailedAttempt();
        return rc;
    }
    linkClksOn = true;
    dpStepLog(TB376FC_DP_STEP_LATE_PHY, false, 0, lanes, flipped ? 1U : 0U);
    rc = tb376fc_dp_phy_v420_late_init(mmio, lanes, flipped);
    dpStepLog(TB376FC_DP_STEP_LATE_PHY, true, rc, lanes, flipped ? 1U : 0U);
    if (rc != TB376FC_DP_OK) {
        cleanupFailedAttempt();
        return rc;
    }
    // dp_catalog_ctrl_lane_pnswap_v420: TX0/TX1 +0x5c = 0x0a (before DP_LINK writes)
    if (dpSafeWrite32(mmio, TB376FC_DP_TX0_PA + TB376FC_DP_TX_LANE_MODE_1, UINT32_C(0x0a), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, TB376FC_DP_TX1_PA + TB376FC_DP_TX_LANE_MODE_1, UINT32_C(0x0a), true) != TB376FC_DP_OK) {
        cleanupFailedAttempt();
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);

    // Verified dp_ctrl_configure_source_link_params(1):
    //   LANE_MAP(0x38=0xe4), CONFIG_CTRL(0x08), MAINLINK_LEVELS(0x44),
    //   MAINLINK_CTRL clear MST/FEC + set FB_SEL + RMW reset pulse -> enable
    const uint32_t initCfgCtrl = ((static_cast<uint32_t>(lanes) - 1U) << 4U) | UINT32_C(0x01) | (UINT32_C(1) << 2U);
    const uint32_t safeLevels = (lanes == 4U) ? UINT32_C(5) : ((lanes == 2U) ? UINT32_C(8) : UINT32_C(14));
    uint32_t curLvls = 0U;
    uint32_t mlCtrl = 0U;
    (void)dpSafeRead32(mmio, link + TB376FC_DP_LINK_MAINLINK_LEVELS, &curLvls, true);
    (void)dpSafeRead32(mmio, link + TB376FC_DP_LINK_MAINLINK_CTRL, &mlCtrl, true);
    mlCtrl = (mlCtrl & ~(TB376FC_DP_LINK_MAINLINK_MST_MASK | TB376FC_DP_LINK_MAINLINK_FEC_MASK)) |
             TB376FC_DP_LINK_MAINLINK_FB_SEL;
    const uint32_t mlClr = mlCtrl & ~UINT32_C(0x3);
    if (dpSafeWrite32(mmio, link + TB376FC_DP_LINK_LANE_MAP, UINT32_C(0xe4), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_CONFIG_CTRL, initCfgCtrl, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_MAINLINK_LEVELS, (curLvls & UINT32_C(0xfe0)) | safeLevels, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_MAINLINK_CTRL, mlClr, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_MAINLINK_CTRL, mlClr | TB376FC_DP_LINK_MAINLINK_RST_BIT, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_MAINLINK_CTRL, mlClr, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_MAINLINK_CTRL, mlClr | TB376FC_DP_LINK_MAINLINK_EN_BIT, true) != TB376FC_DP_OK) {
        mainlinkOn = true;
        cleanupFailedAttempt();
        return TB376FC_DP_ERR_MMIO;
    }
    mainlinkOn = true;
    doDsb(mmio);

    // Verified msm_drm.ko dp_ctrl_setup_main_link@0x2a9e4 -> dp_catalog_ctrl_reset():
    //   Pulse DP_AHB_SW_RESET (+0x10 BIT 0) for 1 ms WHILE LINK_CLK IS ACTIVE so the link_clk-domain
    //   mainlink datapath FSM cleanly resets between Plug #1 SEND_VIDEO/PUSH_IDLE and Plug #2+!
    uint32_t swRst = 0U;
    (void)dpSafeRead32(mmio, ahb + TB376FC_DP_AHB_SW_RESET, &swRst, true);
    if (dpSafeWrite32(mmio, ahb + TB376FC_DP_AHB_SW_RESET, swRst | UINT32_C(1), true) != TB376FC_DP_OK) {
        cleanupFailedAttempt();
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);
    doUdelay(mmio, 1000U);
    if (dpSafeWrite32(mmio, ahb + TB376FC_DP_AHB_SW_RESET, swRst & ~UINT32_C(1), true) != TB376FC_DP_OK) {
        cleanupFailedAttempt();
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);

    uint8_t pwrD0 = 0x01U;
    (void)tb376fc_dp_aux_write_dpcd(mmio, TB376FC_DPCD_SET_POWER, &pwrD0, 1U);

    const uint8_t linkSet[2] = { rateCode, static_cast<uint8_t>(lanes | (enhancedFrame ? 0x80U : 0x00U)) };
    rc = tb376fc_dp_aux_write_dpcd(mmio, TB376FC_DPCD_LINK_BW_SET, linkSet, 2U);
    if (rc != TB376FC_DP_OK) {
        cleanupFailedAttempt();
        return rc;
    }
    // Program sink DPCD 0x0107 (DOWNSPREAD_CTRL) matching PLL SSC state +
    // DPCD 0x0108 (MAIN_LINK_CHANNEL_CODING_SET = 0x01 ANSI 8b/10b, matching golden drm_dp_aux.log L46)
    const uint8_t downspread = pllCfg.sscEnabled ? 0x10U : 0x00U;
    (void)tb376fc_dp_aux_write_dpcd(mmio, TB376FC_DPCD_DOWNSPREAD_CTRL, &downspread, 1U);
    const uint8_t coding8b10b = 0x01U;
    (void)tb376fc_dp_aux_write_dpcd(mmio, TB376FC_DPCD_MAIN_LINK_CODING_SET, &coding8b10b, 1U);

    uint8_t swing[4] = { 0U, 0U, 0U, 0U };
    uint8_t pre[4]   = { 0U, 0U, 0U, 0U };
    uint8_t dpcdLane[4];
    uint8_t stsBuf[6];
    dpZeroMem(stsBuf, sizeof(stsBuf));

    auto pollPatternReady = [&](uint32_t stateCtrl) {
        if (!mmio->read32 || stateCtrl == 0U) {
            return;
        }
        const uint32_t rdyBit = (stateCtrl << 3U);
        for (uint32_t p = 0U; p < 10U; ++p) {
            uint32_t rdy = 0U;
            if (dpSafeRead32(mmio, link + TB376FC_DP_LINK_MAINLINK_READY, &rdy, true) == TB376FC_DP_OK &&
                (rdy & rdyBit) != 0U) {
                break;
            }
            doUdelay(mmio, 10U);
        }
    };

    // Verified dp_ctrl_setup_main_link@0x2ac10..0x2acb0:
    //   Clear STATE_CTRL=0 -> program initial TX swing=0/pre=0 -> set STATE_CTRL=TP1 + poll READY BIT(3)
    if (dpSafeWrite32(mmio, link + TB376FC_DP_LINK_STATE_CTRL, UINT32_C(0x00), true) != TB376FC_DP_OK) {
        cleanupFailedAttempt();
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);
    rc = tb376fc_dp_phy_apply_tx_swing_pre(mmio, rateKhz, lanes, swing, pre);
    if (rc != TB376FC_DP_OK) {
        cleanupFailedAttempt();
        return rc;
    }
    if (dpSafeWrite32(mmio, link + TB376FC_DP_LINK_STATE_CTRL, TB376FC_DP_LINK_STATE_TP1, true) != TB376FC_DP_OK) {
        cleanupFailedAttempt();
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);
    pollPatternReady(TB376FC_DP_LINK_STATE_TP1);

    uint8_t tp1 = 0x21U; // Scrambling disable + TP1
    rc = tb376fc_dp_aux_write_dpcd(mmio, TB376FC_DPCD_TRAINING_PATTERN_SET, &tp1, 1U);
    if (rc != TB376FC_DP_OK) {
        cleanupFailedAttempt();
        return rc;
    }

    // Phase 1: Clock Recovery (CR) — DP 1.4 spec 5 retries PER voltage swing level (bounded max 20)
    bool crOk = false;
    uint32_t sameSwingCnt = 0U;
    uint8_t prevSwing0 = 0xffU;
    for (uint32_t iter = 0U; iter < 20U; ++iter) {
        outRes->crAttempts += 1U;
        if (iter > 0U) {
            rc = tb376fc_dp_phy_apply_tx_swing_pre(mmio, rateKhz, lanes, swing, pre);
            if (rc != TB376FC_DP_OK) {
                cleanupFailedAttempt();
                return rc;
            }
        }
        buildDpcdLaneSet(lanes, swing, pre, dpcdLane);
        rc = tb376fc_dp_aux_write_dpcd(mmio, TB376FC_DPCD_TRAINING_LANE0_SET, dpcdLane, lanes);
        if (rc != TB376FC_DP_OK) {
            cleanupFailedAttempt();
            return rc;
        }
        doUdelay(mmio, 100U);

        dpZeroMem(stsBuf, sizeof(stsBuf));
        rc = tb376fc_dp_aux_read_dpcd(mmio, TB376FC_DPCD_LANE0_1_STATUS, stsBuf, 6U);
        if (rc != TB376FC_DP_OK) {
            cleanupFailedAttempt();
            return rc;
        }
        if (checkCrDone(stsBuf, lanes)) {
            crOk = true;
            break;
        }
        if (swing[0] == prevSwing0) {
            sameSwingCnt += 1U;
        } else {
            prevSwing0 = swing[0];
            sameSwingCnt = 1U;
        }
        if (sameSwingCnt >= 5U) {
            break;
        }
        const uint8_t curSwing0 = swing[0];
        extractAdjustReq(stsBuf + 4U, lanes, swing, pre);
        if (curSwing0 >= 3U && swing[0] >= 3U && sameSwingCnt >= 2U) {
            break;
        }
    }

    if (!crOk) {
        // Log exact live DPCD 0x202..0x207 + swing/pre + DP_PHY_STATUS/PD_CTL/CFG + MAINLINK_CTRL/READY
        // into OTGR on first CR failure BEFORE teardown so hardware state is fully visible!
        if (ioLoggedCrDiag && !*ioLoggedCrDiag) {
            *ioLoggedCrDiag = true;
            uint32_t phySts = 0U, phyPd = 0U, phyCfg = 0U, mlLive = 0U, mlRdy = 0U, lkCbcr = 0U;
            (void)dpSafeRead32(mmio, phy + TB376FC_DP_PHY_STATUS, &phySts, true);
            (void)dpSafeRead32(mmio, phy + TB376FC_DP_PHY_PD_CTL, &phyPd, true);
            (void)dpSafeRead32(mmio, phy + TB376FC_DP_PHY_CFG, &phyCfg, true);
            (void)dpSafeRead32(mmio, link + TB376FC_DP_LINK_MAINLINK_CTRL, &mlLive, true);
            (void)dpSafeRead32(mmio, link + TB376FC_DP_LINK_MAINLINK_READY, &mlRdy, true);
            (void)dpSafeRead32(mmio, TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_LINK_CBCR_OFF, &lkCbcr, true);
            const uint32_t dpcd03 = static_cast<uint32_t>(stsBuf[0]) |
                                    (static_cast<uint32_t>(stsBuf[1]) << 8U) |
                                    (static_cast<uint32_t>(stsBuf[2]) << 16U) |
                                    (static_cast<uint32_t>(stsBuf[3]) << 24U);
            const uint32_t dpcd45Sw = static_cast<uint32_t>(stsBuf[4]) |
                                      (static_cast<uint32_t>(stsBuf[5]) << 8U) |
                                      (static_cast<uint32_t>(swing[0]) << 16U) |
                                      (static_cast<uint32_t>(pre[0]) << 24U);
            dpRingLog(TB376FC_OTGR_EVT_DP_ERR,
                      UINT32_C(0x30) | (static_cast<uint32_t>(lanes) << 8U) | (static_cast<uint32_t>(rateCode) << 16U),
                      dpcd03, dpcd45Sw,
                      (phySts & UINT32_C(0xffff)) | ((phyPd & UINT32_C(0xffff)) << 16U));
            dpRingLog(TB376FC_OTGR_EVT_DP_ERR,
                      UINT32_C(0x31),
                      mlLive, mlRdy,
                      (phyCfg & UINT32_C(0xffff)) | (lkCbcr & UINT32_C(0xffff0000)));
        }
        cleanupFailedAttempt();
        return TB376FC_DP_ERR_LINK_TRAIN;
    }

    // Phase 2: Channel Equalization (select TPS4/TPS3/TPS2 strictly from sink DPCD caps + honor 0x000e EQ delay)
    uint32_t eqCtrl = TB376FC_DP_LINK_STATE_TP2;
    uint8_t eqDpcd  = 0x22U; // Scrambling disable + TP2
    if (rateKhz >= TB376FC_DP_RATE_HBR3_KHZ && tps4Supported) {
        eqCtrl = TB376FC_DP_LINK_STATE_TP4;
        eqDpcd = 0x07U; // DP 1.4 TPS4 (scrambling enabled)
    } else if (rateKhz >= TB376FC_DP_RATE_HBR2_KHZ && tps3Supported) {
        eqCtrl = TB376FC_DP_LINK_STATE_TP3;
        eqDpcd = 0x23U; // Scrambling disable + TP3
    }
    if (dpSafeWrite32(mmio, link + TB376FC_DP_LINK_STATE_CTRL, eqCtrl, true) != TB376FC_DP_OK) {
        cleanupFailedAttempt();
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);
    pollPatternReady(eqCtrl);
    rc = tb376fc_dp_aux_write_dpcd(mmio, TB376FC_DPCD_TRAINING_PATTERN_SET, &eqDpcd, 1U);
    if (rc != TB376FC_DP_OK) {
        cleanupFailedAttempt();
        return rc;
    }

    bool eqOk = false;
    for (uint32_t iter = 0U; iter < 6U; ++iter) {
        outRes->eqAttempts += 1U;
        rc = tb376fc_dp_phy_apply_tx_swing_pre(mmio, rateKhz, lanes, swing, pre);
        if (rc != TB376FC_DP_OK) {
            cleanupFailedAttempt();
            return rc;
        }
        buildDpcdLaneSet(lanes, swing, pre, dpcdLane);
        rc = tb376fc_dp_aux_write_dpcd(mmio, TB376FC_DPCD_TRAINING_LANE0_SET, dpcdLane, lanes);
        if (rc != TB376FC_DP_OK) {
            cleanupFailedAttempt();
            return rc;
        }
        doUdelay(mmio, eqDelayUs);

        dpZeroMem(stsBuf, sizeof(stsBuf));
        rc = tb376fc_dp_aux_read_dpcd(mmio, TB376FC_DPCD_LANE0_1_STATUS, stsBuf, 6U);
        if (rc != TB376FC_DP_OK) {
            cleanupFailedAttempt();
            return rc;
        }
        if (!checkCrDone(stsBuf, lanes)) {
            break; // Lost CR during EQ -> drop rate
        }
        if (checkEqDone(stsBuf, stsBuf[2], lanes)) {
            eqOk = true;
            break;
        }
        extractAdjustReq(stsBuf + 4U, lanes, swing, pre);
    }

    uint8_t tpEnd = 0x00U;
    (void)tb376fc_dp_aux_write_dpcd(mmio, TB376FC_DPCD_TRAINING_PATTERN_SET, &tpEnd, 1U);
    // Verified msm_drm.ko dp_ctrl_stream_on@0x29c34..0x29f00:
    //   Clear DP_LINK_STATE_CTRL = 0x00 (idle, TPS off) at end of link training;
    //   SEND_VIDEO (0x80) MUST be written ONLY AFTER pixel clk + MSA + TU + TPG/DPU INTF_0!
    if (dpSafeWrite32(mmio, link + TB376FC_DP_LINK_STATE_CTRL, UINT32_C(0x00), true) != TB376FC_DP_OK) {
        cleanupFailedAttempt();
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);
    if (!eqOk) {
        cleanupFailedAttempt();
        return TB376FC_DP_ERR_LINK_TRAIN;
    }

    dpCopyMem(outPll, &pllCfg, sizeof(pllCfg));
    outRes->crLocked        = true;
    outRes->eqLocked        = true;
    outRes->trainedLanes    = lanes;
    outRes->trainedRateKhz  = rateKhz;
    outRes->trainedRateCode = rateCode;
    dpCopyMem(outRes->swingLevel, swing, 4U);
    dpCopyMem(outRes->preEmphLevel, pre, 4U);
    return TB376FC_DP_OK;
}

} // namespace

extern "C" int tb376fc_dp_send_video(const Tb376fcDpMmioOps *mmio) {
    if (!mmio || !mmio->write32) {
        return TB376FC_DP_ERR_ARG;
    }
    const uint64_t link = TB376FC_DP_LINK_PA;
    if (dpSafeWrite32(mmio, link + TB376FC_DP_LINK_STATE_CTRL, TB376FC_DP_LINK_STATE_SEND_VIDEO, true) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);
    if (mmio->read32) {
        // Verified msm_drm.ko dp_catalog_ctrl_mainlink_ready@0x122b4: poll DP_MAINLINK_READY (+0x40) BIT(0).
        // Report real TB376FC_DP_ERR_TIMEOUT if mainlink never signals READY (no silent OK!).
        for (uint32_t i = 0U; i < kPollShort; ++i) {
            uint32_t rdy = 0U;
            if (dpSafeRead32(mmio, link + TB376FC_DP_LINK_MAINLINK_READY, &rdy, true) == TB376FC_DP_OK &&
                (rdy & TB376FC_DP_LINK_READY_VIDEO_BIT) != 0U) {
                return TB376FC_DP_OK;
            }
            doUdelay(mmio, 10U);
        }
        return TB376FC_DP_ERR_TIMEOUT;
    }
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_link_train_with_dpcd(
    const Tb376fcDpMmioOps *mmio,
    const uint8_t dpcd[16],
    uint8_t maxHostLanes,
    Tb376fcDpPll4nmConfig *outPllCfg,
    Tb376fcDpLinkTrainResult *outRes) {
    if (!mmio || !dpcd || !outPllCfg || !outRes || maxHostLanes == 0U) {
        return TB376FC_DP_ERR_ARG;
    }
    const uint8_t maxSinkRateCode = (dpcd[TB376FC_DPCD_MAX_LINK_RATE] >= TB376FC_DP_RATE_RBR_CODE)
        ? dpcd[TB376FC_DPCD_MAX_LINK_RATE] : TB376FC_DP_RATE_HBR_CODE;
    const uint8_t rawSinkLanes = static_cast<uint8_t>(dpcd[TB376FC_DPCD_MAX_LANE_COUNT] & 0x1fU);
    const uint8_t maxSinkLanes = (rawSinkLanes > 0U) ? rawSinkLanes : 4U;

    dpZeroMem(outPllCfg, sizeof(*outPllCfg));
    dpZeroMem(outRes, sizeof(*outRes));

    static const uint8_t kRateLadder[4] = {
        TB376FC_DP_RATE_HBR3_CODE,
        TB376FC_DP_RATE_HBR2_CODE,
        TB376FC_DP_RATE_HBR_CODE,
        TB376FC_DP_RATE_RBR_CODE
    };
    const uint8_t startLanes = (maxSinkLanes < maxHostLanes) ? maxSinkLanes : maxHostLanes;
    const uint8_t cappedRate = (maxSinkRateCode > TB376FC_DP_RATE_HBR3_CODE) ? TB376FC_DP_RATE_HBR3_CODE : maxSinkRateCode;

    bool loggedCrDiag = false;
    for (uint8_t lanes = (startLanes >= 4U ? 4U : (startLanes >= 2U ? 2U : 1U)); lanes >= 1U; lanes = static_cast<uint8_t>(lanes >> 1U)) {
        for (uint32_t r = 0U; r < 4U; ++r) {
            if (kRateLadder[r] > cappedRate) {
                continue;
            }
            const int rc = trainSingleRateLanes(mmio, kRateLadder[r], lanes, dpcd, outPllCfg, outRes, &loggedCrDiag);
            if (rc == TB376FC_DP_OK) {
                return TB376FC_DP_OK;
            }
        }
        if (lanes == 1U) {
            break;
        }
    }
    return TB376FC_DP_ERR_LINK_TRAIN;
}

extern "C" int tb376fc_dp_link_train(
    const Tb376fcDpMmioOps *mmio,
    uint8_t maxSinkRateCode,
    uint8_t maxSinkLanes,
    uint8_t maxHostLanes,
    Tb376fcDpPll4nmConfig *outPllCfg,
    Tb376fcDpLinkTrainResult *outRes) {
    if (!mmio || !outPllCfg || !outRes || maxSinkLanes == 0U || maxHostLanes == 0U) {
        return TB376FC_DP_ERR_ARG;
    }
    dpZeroMem(outPllCfg, sizeof(*outPllCfg));
    dpZeroMem(outRes, sizeof(*outRes));

    // Probe sink DPCD 0x0000..0x000f if available so standalone callers still honor SSC/TPS3/TPS4/EQ interval
    uint8_t probedDpcd[16];
    dpZeroMem(probedDpcd, sizeof(probedDpcd));
    const uint8_t *capsPtr = nullptr;
    if (tb376fc_dp_aux_read_dpcd(mmio, TB376FC_DPCD_REV, probedDpcd, 16U) == TB376FC_DP_OK &&
        probedDpcd[TB376FC_DPCD_REV] != 0U) {
        capsPtr = probedDpcd;
    }

    static const uint8_t kRateLadder[4] = {
        TB376FC_DP_RATE_HBR3_CODE,
        TB376FC_DP_RATE_HBR2_CODE,
        TB376FC_DP_RATE_HBR_CODE,
        TB376FC_DP_RATE_RBR_CODE
    };
    const uint8_t startLanes = (maxSinkLanes < maxHostLanes) ? maxSinkLanes : maxHostLanes;
    const uint8_t cappedRate = (maxSinkRateCode > TB376FC_DP_RATE_HBR3_CODE) ? TB376FC_DP_RATE_HBR3_CODE : maxSinkRateCode;

    // Fallback order: HBR3 -> HBR2 -> HBR -> RBR at max lanes, then lane count fallback (4 -> 2 -> 1)
    bool loggedCrDiag = false;
    for (uint8_t lanes = (startLanes >= 4U ? 4U : (startLanes >= 2U ? 2U : 1U)); lanes >= 1U; lanes = static_cast<uint8_t>(lanes >> 1U)) {
        for (uint32_t r = 0U; r < 4U; ++r) {
            if (kRateLadder[r] > cappedRate) {
                continue;
            }
            const int rc = trainSingleRateLanes(mmio, kRateLadder[r], lanes, capsPtr, outPllCfg, outRes, &loggedCrDiag);
            if (rc == TB376FC_DP_OK) {
                return TB376FC_DP_OK;
            }
        }
        if (lanes == 1U) {
            break;
        }
    }
    return TB376FC_DP_ERR_LINK_TRAIN;
}

extern "C" int tb376fc_dp_calc_tu(
    const Tb376fcDpTimingMode *mode,
    uint32_t linkRateKhz,
    uint8_t laneCount,
    uint8_t bpc,
    Tb376fcDpTuConfig *outTu) {
    if (!mode || !outTu || mode->hActive == 0U || mode->vActive == 0U ||
        mode->pixelClkKhz == 0U || linkRateKhz == 0U ||
        (laneCount != 1U && laneCount != 2U && laneCount != 4U)) {
        return TB376FC_DP_ERR_ARG;
    }
    dpZeroMem(outTu, sizeof(*outTu));

    // Binary-verified SM8735P msm_drm.ko dp_tu_calculate@0x211ec + dp_panel_hw_cfg@0x1e008:
    // Exact 64-bit integer solver (ZERO FP/SIMD, overflow-safe <= 49-bit intermediates) enforcing:
    //   1. tuSize in [32, 64], DP_TU = tuSize - 1
    //   2. Effective link transfer rate STRICTLY >= pixel arrival rate:
    //        (u * vb + l * vl) * rDen >= (u + l) * tu * rNum   (0 FIFO under-drain / overflow!)
    //   3. Exact Qualcomm delay_start_link = extra_lclk + (tu - vb) + 1 + ceil(4 * lclk / pclk)
    //      where extra_bytes = ceil(n_tus * (avg - tu*ratio)) + ceil(u * lanes * l / (u + l))
    const uint32_t effBpc = (bpc == 6U || bpc == 10U) ? bpc : 8U;
    const uint64_t bpp    = static_cast<uint64_t>(effBpc) * 3ULL;
    const uint64_t pclk   = static_cast<uint64_t>(mode->pixelClkKhz);
    const uint64_t lclk   = static_cast<uint64_t>(linkRateKhz);
    const uint64_t lanes  = static_cast<uint64_t>(laneCount);
    const uint64_t rNum   = pclk * bpp;
    const uint64_t rDen   = lclk * lanes * 8ULL;
    const uint64_t extraBuf = ((4ULL * lclk) + pclk - 1ULL) / pclk;

    if (rNum >= rDen) {
        outTu->tuSize           = 64U;
        outTu->validBoundary    = 64U;
        outTu->delayStart       = static_cast<uint32_t>((extraBuf + 1ULL > 1023ULL) ? 1023ULL : (extraBuf + 1ULL));
        outTu->boundaryModEn    = false;
        outTu->dpTuReg          = 63U;
        outTu->validBoundaryReg = (outTu->validBoundary & 0xffffU) | (outTu->delayStart << 16U);
        outTu->validBoundary2Reg = 0U;
        return TB376FC_DP_OK;
    }

    const uint64_t totalBytes = ((static_cast<uint64_t>(mode->hActive) * bpp) + 7ULL) / 8ULL;
    const uint64_t hBlank     = (mode->hTotal > mode->hActive)
        ? static_cast<uint64_t>(mode->hTotal - mode->hActive)
        : static_cast<uint64_t>(mode->hBackPorch + mode->hFrontPorch + mode->hSyncWidth);
    const uint64_t hBlankLclk = (hBlank * lclk) / pclk;

    // Track best candidate by exact rational ratio_err = diffNum / (tu * (u + l) * rDen)
    // (common factor rDen cancels in cross-multiplication: diffA * denB < diffB * denA!).
    bool     haveBest     = false;
    uint64_t bestDiffNum  = 0ULL;
    uint64_t bestDenScale = 1ULL; // tu * cycleLen (1 when non-BM)
    uint32_t bestDelay    = 1024U;
    uint32_t bestCycle    = 64U;
    Tb376fcDpTuConfig bestCfg;
    dpZeroMem(&bestCfg, sizeof(bestCfg));

    auto considerCandidate = [&](
        uint32_t tu, uint32_t vb, uint32_t vl, bool modEn, uint32_t u, uint32_t l,
        uint64_t diffNum, uint64_t denScale, uint32_t delay, uint32_t cycleLen) {
        if (delay == 0U || delay >= 1024U) {
            return;
        }
        if (hBlankLclk > 8ULL && static_cast<uint64_t>(delay) >= hBlankLclk) {
            return;
        }
        bool better = false;
        if (!haveBest) {
            better = true;
        } else {
            const uint64_t lhs = diffNum * bestDenScale;
            const uint64_t rhs = bestDiffNum * denScale;
            if (lhs < rhs) {
                better = true;
            } else if (lhs == rhs) {
                if (delay < bestDelay || (delay == bestDelay && cycleLen < bestCycle)) {
                    better = true;
                }
            }
        }
        if (better) {
            haveBest               = true;
            bestDiffNum            = diffNum;
            bestDenScale           = denScale;
            bestDelay              = delay;
            bestCycle              = cycleLen;
            bestCfg.tuSize         = tu;
            bestCfg.validBoundary  = vb;
            bestCfg.delayStart     = delay;
            bestCfg.boundaryModEn  = modEn;
            bestCfg.validLower     = modEn ? vl : 0U;
            bestCfg.upperCnt       = modEn ? u : 0U;
            bestCfg.lowerCnt       = modEn ? l : 0U;
        }
    };

    // 1. Non-boundary-moderation candidates (tu in 32..64; picks exact integer ratio with 0 error first!)
    for (uint32_t tu = 32U; tu <= 64U; ++tu) {
        const uint64_t prod = static_cast<uint64_t>(tu) * rNum;
        uint64_t vb64 = (prod + rDen - 1ULL) / rDen;
        if (vb64 == 0ULL) vb64 = 1ULL;
        if (vb64 > static_cast<uint64_t>(tu)) vb64 = static_cast<uint64_t>(tu);
        const uint64_t diffNum = (vb64 * rDen) - prod;
        const uint64_t nTus = totalBytes / vb64;
        uint64_t eb = ((nTus * diffNum) + rDen - 1ULL) / rDen;
        if (eb > UINT64_C(262144)) {
            eb = 0ULL;
        }
        const uint64_t ep = ((eb * 8ULL) + bpp - 1ULL) / bpp;
        const uint64_t el = ((ep * lclk) + pclk - 1ULL) / pclk;
        const uint64_t delay64 = el + (static_cast<uint64_t>(tu) - vb64) + 1ULL + extraBuf;
        if (delay64 < 1024ULL) {
            considerCandidate(tu, static_cast<uint32_t>(vb64), 0U, false, 0U, 0U,
                              diffNum, static_cast<uint64_t>(tu), static_cast<uint32_t>(delay64), 1U);
        }
    }

    // 2. Boundary moderation candidates (tu in 32..64, upper in 1..15, lower in 1..15)
    //    Skip if non-BM already achieved exact 0 ratio error!
    if (!haveBest || bestDiffNum != 0ULL) {
        for (uint32_t tu = 32U; tu <= 64U; ++tu) {
            const uint64_t prod = static_cast<uint64_t>(tu) * rNum;
            const uint64_t vb64 = (prod + rDen - 1ULL) / rDen;
            if (vb64 <= 1ULL || vb64 > static_cast<uint64_t>(tu)) {
                continue;
            }
            const uint64_t vl64 = vb64 - 1ULL;
            for (uint32_t u = 1U; u <= 15U; ++u) {
                for (uint32_t l = 1U; l <= 15U; ++l) {
                    const uint64_t cyc = static_cast<uint64_t>(u + l);
                    const uint64_t sumSym = (static_cast<uint64_t>(u) * vb64) + (static_cast<uint64_t>(l) * vl64);
                    const uint64_t lhs = sumSym * rDen;
                    const uint64_t rhs = cyc * prod;
                    if (lhs < rhs) {
                        continue; // STRICTLY FORBID under-supply (prevents DP TX pixel FIFO overflow!)
                    }
                    const uint64_t diffNum = lhs - rhs; // diff = diffNum / (cyc * rDen)
                    const uint64_t diffDen = cyc * rDen;
                    const uint64_t nTus    = (totalBytes * cyc) / sumSym;
                    const uint64_t eb1     = ((nTus * diffNum) + diffDen - 1ULL) / diffDen;
                    const uint64_t eb2     = ((static_cast<uint64_t>(u) * lanes * static_cast<uint64_t>(l)) + cyc - 1ULL) / cyc;
                    const uint64_t eb      = eb1 + eb2;
                    const uint64_t ep      = ((eb * 8ULL) + bpp - 1ULL) / bpp;
                    const uint64_t el      = ((ep * lclk) + pclk - 1ULL) / pclk;
                    const uint64_t delay64 = el + (static_cast<uint64_t>(tu) - vb64) + 1ULL + extraBuf;
                    if (delay64 < 1024ULL) {
                        considerCandidate(tu, static_cast<uint32_t>(vb64), static_cast<uint32_t>(vl64),
                                          true, u, l, diffNum, static_cast<uint64_t>(tu) * cyc,
                                          static_cast<uint32_t>(delay64), static_cast<uint32_t>(cyc));
                    }
                }
            }
        }
    }

    // Bounded fallback if an artificial tiny-hblank test rejected every candidate
    if (!haveBest) {
        const uint64_t vb64 = ((64ULL * rNum) + rDen - 1ULL) / rDen;
        uint32_t vb = static_cast<uint32_t>((vb64 == 0ULL) ? 1ULL : ((vb64 > 64ULL) ? 64ULL : vb64));
        uint32_t delay = static_cast<uint32_t>((64U - vb) + 1U + static_cast<uint32_t>(extraBuf));
        if (hBlankLclk > 4ULL && static_cast<uint64_t>(delay) > (hBlankLclk - 4ULL)) {
            delay = static_cast<uint32_t>(hBlankLclk - 4ULL);
        }
        if (delay == 0U) delay = 1U;
        if (delay > 1023U) delay = 1023U;
        bestCfg.tuSize        = 64U;
        bestCfg.validBoundary = vb;
        bestCfg.delayStart    = delay;
        bestCfg.boundaryModEn = false;
    }

    bestCfg.dpTuReg           = bestCfg.tuSize - 1U;
    bestCfg.validBoundaryReg  = (bestCfg.validBoundary & 0xffffU) | (bestCfg.delayStart << 16U);
    bestCfg.validBoundary2Reg = bestCfg.boundaryModEn
        ? (UINT32_C(1) |
           ((bestCfg.validLower & 0x3ffU) << 1U) |
           ((bestCfg.upperCnt & 0x0fU) << 16U) |
           ((bestCfg.lowerCnt & 0x0fU) << 20U))
        : 0U;
    dpCopyMem(outTu, &bestCfg, sizeof(bestCfg));
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_program_msa_rate(
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpTimingMode *mode,
    uint32_t linkRateKhz,
    uint8_t laneCount,
    uint8_t bpc,
    bool enhancedFraming) {
    if (!mmio || !mmio->write32 || !mode || mode->hActive == 0U || mode->vActive == 0U ||
        mode->pixelClkKhz == 0U || linkRateKhz == 0U ||
        (laneCount != 1U && laneCount != 2U && laneCount != 4U)) {
        return TB376FC_DP_ERR_ARG;
    }
    const uint64_t link = TB376FC_DP_LINK_PA;
    const uint64_t p0   = TB376FC_DP_P0_PA;
    const uint32_t hStart = mode->hSyncWidth + mode->hBackPorch;
    const uint32_t vStart = mode->vSyncWidth + mode->vBackPorch;
    const uint32_t hPol = mode->hSyncPos ? 0U : (UINT32_C(1) << 15U);
    const uint32_t vPol = mode->vSyncPos ? 0U : (UINT32_C(1) << 31U);
    const uint32_t effBpc  = (bpc == 6U || bpc == 10U) ? bpc : 8U;
    const uint32_t bpcCode = (effBpc == 10U) ? 2U : ((effBpc == 6U) ? 0U : 1U);
    const uint32_t misc0   = (bpcCode << 5U) | UINT32_C(0x01); // Synchronous clock + RGB color depth

    // Verified stock msm_drm.ko dp_panel_hw_cfg@0x1d928-0x1d968:
    //   DP_CONFIGURATION_CTRL (+0x08) = ((lanes-1)<<4) | (bpcCode<<8) | 0x4007 | (enhanced ? 0x40 : 0)
    const uint32_t cfgCtrl =
        ((static_cast<uint32_t>(laneCount) - 1U) << 4U) |
        (bpcCode << 8U) |
        UINT32_C(0x4007) |
        (enhancedFraming ? UINT32_C(0x0040) : 0U);

    // Verified stock msm_drm.ko dp_catalog_panel_config_msa_v420@0x1946c-0x19604:
    //   DP_SOFTWARE_NVID (+0x18) = 0x8000, DP_SOFTWARE_MVID (+0x10) = round(FULL pclk * 0x8000 / link_rate)
    constexpr uint32_t kNvid = UINT32_C(0x8000);
    const uint64_t mvid64 =
        ((static_cast<uint64_t>(mode->pixelClkKhz) * static_cast<uint64_t>(kNvid)) +
         (static_cast<uint64_t>(linkRateKhz) / 2ULL)) /
        static_cast<uint64_t>(linkRateKhz);
    const uint32_t mvid = static_cast<uint32_t>(mvid64 & UINT32_C(0x00ffffff));

    // Exact Qualcomm TU calculation (zero FIFO under-supply / overflow!)
    Tb376fcDpTuConfig tu;
    const int tuRc = tb376fc_dp_calc_tu(mode, linkRateKhz, laneCount, static_cast<uint8_t>(effBpc), &tu);
    if (tuRc != TB376FC_DP_OK) {
        return tuRc;
    }

    // Verified stock msm_drm.ko dp_panel_hw_cfg@0x1d8e4..0x1e30c write sequence:
    //   1. dp_catalog_panel_config_ctrl: DP_LINK+0x08, DP_P0+0x88=(MAINLINK_CTRL>>8)&1, DP_P0+0x10|=0x100
    //   2. dp_catalog_panel_config_misc: DP_LINK+0x2c
    //   3. dp_catalog_panel_config_msa_v420: DP_LINK+0x10, DP_LINK+0x18
    //   4. dp_catalog_panel_dsc_cfg (uncompressed): DP_P0+0x84=0, DP_LINK+0x180=0
    //   5. dp_catalog_panel_update_transfer_unit: DP_LINK+0x30, +0x4c, +0x34
    //   6. dp_catalog_panel_timing_cfg: DP_LINK+0x1c..+0x28, DP_P0+0x14 |= 0x10 (DATABUS_WIDEN!)
    //   7. dp_catalog_panel_config_dto(0): DP_P0+0x7c &= ~0x02
    uint32_t mlCtrl = 0U, p0Ctrl = 0U, p0IntfCfg = 0U, p0DtoCtrl = 0U;
    (void)dpSafeRead32(mmio, link + TB376FC_DP_LINK_MAINLINK_CTRL, &mlCtrl, true);
    (void)dpSafeRead32(mmio, p0 + TB376FC_DP_P0_STREAM_CTRL, &p0Ctrl, true);
    (void)dpSafeRead32(mmio, p0 + TB376FC_DP_P0_INTF_CONFIG, &p0IntfCfg, true);
    (void)dpSafeRead32(mmio, p0 + TB376FC_DP_P0_DSC_DTO_CTRL, &p0DtoCtrl, true);

    if (dpSafeWrite32(mmio, link + TB376FC_DP_LINK_CONFIG_CTRL, cfgCtrl, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_DSC_DTO, (mlCtrl >> 8U) & UINT32_C(1), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_STREAM_CTRL, p0Ctrl | UINT32_C(0x100), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_MISC1_MISC0, misc0, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_SW_MVID, mvid, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_SW_NVID, kNvid, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_DSC_ENC_CFG, 0U, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_COMPRESSION_MODE, 0U, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_VALID_BOUNDARY, tu.validBoundaryReg, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_TU_CFG, tu.dpTuReg, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_VALID_BOUNDARY_2, tu.validBoundary2Reg, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_TOTAL_HOR_VER, (mode->vTotal << 16U) | mode->hTotal, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_START_HOR_VER, (vStart << 16U) | hStart, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_HSYNC_VSYNC_POL,
                      vPol | (mode->vSyncWidth << 16U) | hPol | mode->hSyncWidth, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_ACTIVE_HOR_VER, (mode->vActive << 16U) | mode->hActive, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_INTF_CONFIG, p0IntfCfg | TB376FC_DP_P0_INTF_DATABUS_WIDEN, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_DSC_DTO_CTRL, p0DtoCtrl & ~TB376FC_DP_P0_DSC_DTO_ACK_BIT, true) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_program_msa(
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpTimingMode *mode,
    uint8_t laneCount,
    uint8_t bpc) {
    if (!mmio || !mmio->write32 || !mode || mode->hActive == 0U || mode->vActive == 0U ||
        mode->pixelClkKhz == 0U || (laneCount != 1U && laneCount != 2U && laneCount != 4U)) {
        return TB376FC_DP_ERR_ARG;
    }
    // Pick HBR3 default (or lowest standard rate exceeding mode bandwidth when HBR3 isn't specified)
    const uint32_t effBpc = (bpc == 6U || bpc == 10U) ? bpc : 8U;
    const uint64_t reqBytesKhz = (static_cast<uint64_t>(mode->pixelClkKhz) * static_cast<uint64_t>(effBpc) * 3ULL) / 8ULL;
    const uint32_t rates[4] = {
        TB376FC_DP_RATE_RBR_KHZ, TB376FC_DP_RATE_HBR_KHZ,
        TB376FC_DP_RATE_HBR2_KHZ, TB376FC_DP_RATE_HBR3_KHZ
    };
    uint32_t linkRateKhz = TB376FC_DP_RATE_HBR3_KHZ;
    for (uint32_t i = 0U; i < 4U; ++i) {
        if (static_cast<uint64_t>(rates[i]) * static_cast<uint64_t>(laneCount) >= reqBytesKhz) {
            linkRateKhz = rates[i];
            break;
        }
    }
    return tb376fc_dp_program_msa_rate(mmio, mode, linkRateKhz, laneCount, bpc, true);
}

extern "C" int tb376fc_dp_handle_irq_hpd(
    const Tb376fcDpMmioOps *mmio,
    Tb376fcDpController *ctrl,
    bool *outRetrained) {
    if (outRetrained) {
        *outRetrained = false;
    }
    if (!mmio || !ctrl) {
        return TB376FC_DP_ERR_ARG;
    }
    if (ctrl->stage == TB376FC_DP_STAGE_OFF) {
        return TB376FC_DP_ERR_INERT;
    }
    uint8_t sinkSts[6];
    dpZeroMem(sinkSts, sizeof(sinkSts));
    int rc = tb376fc_dp_aux_read_dpcd(mmio, TB376FC_DPCD_SINK_COUNT, sinkSts, 6U);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    const uint8_t lanes = (ctrl->trainRes.trainedLanes > 0U) ? ctrl->trainRes.trainedLanes : 2U;
    const bool locked = checkCrDone(sinkSts + 2U, lanes) && checkEqDone(sinkSts + 2U, sinkSts[4], lanes);
    if (locked) {
        return TB376FC_DP_OK;
    }

    // Link lost lock on short-pulse IRQ_HPD -> mark untrained before retraining so a failed
    // retrain never leaves ctrl->linkTrained stale-true, then restore pixel clock, MSA/TU,
    // DP_LINK_CONFIG_CTRL, SEND_VIDEO, and DP audio!
    ctrl->linkTrained = false;
    rc = tb376fc_dp_link_train_with_dpcd(
        mmio,
        ctrl->dpcd,
        (ctrl->maxHostLanes > 0U) ? ctrl->maxHostLanes : 4U,
        &ctrl->pllCfg,
        &ctrl->trainRes);
    if (rc == TB376FC_DP_OK) {
        if (ctrl->activeMode.hActive > 0U && ctrl->activeMode.vActive > 0U && ctrl->activeMode.pixelClkKhz > 0U) {
            if (!tb376fc_dp_mode_fits_link_ex(&ctrl->activeMode, ctrl->trainRes.trainedRateKhz,
                                              ctrl->trainRes.trainedLanes, 8U, ctrl->pllCfg.sscEnabled) &&
                ctrl->edid.modeCount > 0U) {
                const uint32_t widthCap =
                    (ctrl->stage == TB376FC_DP_STAGE_TPG_DPU && ctrl->activeIova == 0ULL) ? 1920U : 5120U;
                if (tb376fc_dp_select_best_mode_ex(&ctrl->edid, ctrl->trainRes.trainedRateKhz,
                                                   ctrl->trainRes.trainedLanes, widthCap,
                                                   ctrl->pllCfg.sscEnabled, ctrl->maxRefreshHz,
                                                   &ctrl->activeMode) == TB376FC_DP_OK) {
                    (void)tb376fc_dp_dpu_plan_topology_for_mode(&ctrl->activeMode, &ctrl->dpuTopo);
                }
            }
            Tb376fcDpPixelMnd mnd;
            dpZeroMem(&mnd, sizeof(mnd));
            int cfgRc = tb376fc_dp_enable_pixel_clocks(mmio, &ctrl->pllCfg, ctrl->activeMode.pixelClkKhz, &mnd);
            if (cfgRc == TB376FC_DP_OK) {
                cfgRc = tb376fc_dp_program_msa_rate(
                    mmio,
                    &ctrl->activeMode,
                    ctrl->trainRes.trainedRateKhz,
                    ctrl->trainRes.trainedLanes,
                    8U,
                    (ctrl->dpcd[TB376FC_DPCD_MAX_LANE_COUNT] & 0x80U) != 0U);
            }
            if (cfgRc != TB376FC_DP_OK) {
                rc = cfgRc;
            }
        }
        if (rc == TB376FC_DP_OK) {
            if (ctrl->tpgActive || ctrl->dpuActive || ctrl->stage == TB376FC_DP_STAGE_EXT_DISPLAY) {
                (void)tb376fc_dp_send_video(mmio);
            }
            if (ctrl->audioActive && ctrl->activeAudio.sampleRateHz > 0U &&
                ctrl->activeMode.pixelClkKhz > 0U) {
                (void)tb376fc_dp_audio_configure(
                    mmio,
                    &ctrl->activeAudio,
                    &ctrl->activeMode,
                    ctrl->trainRes.trainedRateKhz,
                    ctrl->trainRes.trainedLanes,
                    &ctrl->audioTiming);
            }
            ctrl->linkTrained = true;
            ctrl->irqHpdRetrains += 1U;
            __atomic_fetch_add(&tb376fc_dp_irq_hpd_retrains, 1U, __ATOMIC_RELAXED);
            if (outRetrained) {
                *outRetrained = true;
            }
        }
    }
    return rc;
}

extern "C" int tb376fc_dp_switch_active_mode(
    Tb376fcDpController *ctrl,
    const Tb376fcDpTimingMode *newMode,
    const Tb376fcDpMmioOps *mmio,
    bool keepIdleForDpu) {
    if (!ctrl || !newMode || !mmio || !mmio->write32 ||
        newMode->hActive < 320U || newMode->vActive < 200U || newMode->pixelClkKhz == 0U) {
        return TB376FC_DP_ERR_ARG;
    }
    if (!ctrl->linkTrained || ctrl->trainRes.trainedRateKhz == 0U || ctrl->trainRes.trainedLanes == 0U) {
        return TB376FC_DP_ERR_STATE;
    }
    if (!tb376fc_dp_mode_fits_link_ex(newMode, ctrl->trainRes.trainedRateKhz,
                                      ctrl->trainRes.trainedLanes, 8U, ctrl->pllCfg.sscEnabled)) {
        return TB376FC_DP_ERR_MODE;
    }
    Tb376fcDpDpuTopology newTopo;
    if (tb376fc_dp_dpu_plan_topology_for_mode(newMode, &newTopo) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MODE;
    }

    const uint64_t link = TB376FC_DP_LINK_PA;
    const uint64_t p0   = TB376FC_DP_P0_PA;
    const uint64_t ahb  = TB376FC_DP_AHB_PA;

    // Push idle cleanly before re-programming PIXEL0 clock M/N/D and DP_LINK MSA/TU.
    (void)dpSafeWrite32(mmio, link + TB376FC_DP_LINK_STATE_CTRL, TB376FC_DP_LINK_STATE_PUSH_IDLE, true);
    doDsb(mmio);
    if (mmio->read32) {
        for (uint32_t w = 0U; w < 100U; ++w) {
            uint32_t intr2 = 0U, rdy = 0U;
            (void)dpSafeRead32(mmio, ahb + TB376FC_DP_AHB_INTR_STATUS2, &intr2, true);
            (void)dpSafeRead32(mmio, link + TB376FC_DP_LINK_MAINLINK_READY, &rdy, true);
            if ((intr2 & TB376FC_DP_AHB_INTR2_IDLE_SENT) != 0U) {
                (void)dpSafeWrite32(mmio, ahb + TB376FC_DP_AHB_INTR_STATUS2,
                                    TB376FC_DP_AHB_INTR2_IDLE_ACK, true);
                break;
            }
            if ((rdy & TB376FC_DP_LINK_READY_VIDEO_BIT) == 0U) {
                break;
            }
            doUdelay(mmio, 100U);
        }
    }
    uint32_t p0IntfCfg = 0U, p0Stream = 0U;
    (void)dpSafeRead32(mmio, p0 + TB376FC_DP_P0_INTF_CONFIG, &p0IntfCfg, true);
    (void)dpSafeRead32(mmio, p0 + TB376FC_DP_P0_STREAM_CTRL, &p0Stream, true);
    (void)dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_DSC_DTO_CTRL, TB376FC_DP_P0_DSC_DTO_ACK_BIT, true);
    (void)dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_INTF_CONFIG,
                        p0IntfCfg & ~TB376FC_DP_P0_INTF_DATABUS_WIDEN, true);
    (void)dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_STREAM_CTRL, p0Stream & ~UINT32_C(0x101), true);
    doDsb(mmio);

    (void)tb376fc_dp_disable_pixel_clocks(mmio);

    Tb376fcDpPixelMnd mnd;
    dpZeroMem(&mnd, sizeof(mnd));
    int rc = tb376fc_dp_enable_pixel_clocks(mmio, &ctrl->pllCfg, newMode->pixelClkKhz, &mnd);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    rc = tb376fc_dp_program_msa_rate(
        mmio,
        newMode,
        ctrl->trainRes.trainedRateKhz,
        ctrl->trainRes.trainedLanes,
        8U,
        (ctrl->dpcd[TB376FC_DPCD_MAX_LANE_COUNT] & 0x80U) != 0U);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }

    dpCopyMem(&ctrl->activeMode, newMode, sizeof(ctrl->activeMode));
    dpCopyMem(&ctrl->dpuTopo, &newTopo, sizeof(ctrl->dpuTopo));

    if (keepIdleForDpu) {
        ctrl->tpgActive = false;
    } else if (ctrl->dpuActive) {
        (void)tb376fc_dp_send_video(mmio);
    } else {
        // Immediate video output requested (!keepIdleForDpu) without an active DPU12 stream
        // (including rollback after failed mode switch): bring up TPG + SEND_VIDEO so sink
        // is never left dark in PUSH_IDLE.
        if (tb376fc_dp_tpg_enable(mmio, &ctrl->activeMode) == TB376FC_DP_OK) {
            ctrl->tpgActive = true;
        }
        (void)tb376fc_dp_send_video(mmio);
    }

    if (ctrl->audioActive && ctrl->activeAudio.sampleRateHz > 0U) {
        (void)tb376fc_dp_audio_configure(
            mmio,
            &ctrl->activeAudio,
            &ctrl->activeMode,
            ctrl->trainRes.trainedRateKhz,
            ctrl->trainRes.trainedLanes,
            &ctrl->audioTiming);
    }
    return TB376FC_DP_OK;
}

// ============================================================================
// 8. DisplayPort 1.4 Audio Engine (LPCM & HBR over dp_link 0x0af55000 SDP)
// ============================================================================
extern "C" int tb376fc_dp_audio_calc_timing(
    const Tb376fcDpAudioConfig *cfg,
    const Tb376fcDpTimingMode *mode,
    uint32_t linkRateKhz,
    uint8_t laneCount,
    Tb376fcDpAudioTiming *outTiming) {
    if (!cfg || !mode || !outTiming || linkRateKhz == 0U || mode->pixelClkKhz == 0U ||
        (laneCount != 1U && laneCount != 2U && laneCount != 4U)) {
        return TB376FC_DP_ERR_ARG;
    }
    if (cfg->format != TB376FC_DP_AUDIO_FMT_LPCM && cfg->format != TB376FC_DP_AUDIO_FMT_HBR) {
        return TB376FC_DP_ERR_ARG;
    }
    const bool validRate = (cfg->sampleRateHz == 32000U || cfg->sampleRateHz == 44100U ||
                            cfg->sampleRateHz == 48000U || cfg->sampleRateHz == 88200U ||
                            cfg->sampleRateHz == 96000U || cfg->sampleRateHz == 176400U ||
                            cfg->sampleRateHz == 192000U);
    if (!validRate || cfg->channels < 2U || cfg->channels > 8U) {
        return TB376FC_DP_ERR_ARG;
    }
    if (cfg->format == TB376FC_DP_AUDIO_FMT_HBR && cfg->channels != 8U) {
        return TB376FC_DP_ERR_ARG;
    }
    if (cfg->bitsPerSample != 16U && cfg->bitsPerSample != 20U && cfg->bitsPerSample != 24U) {
        return TB376FC_DP_ERR_ARG;
    }

    dpZeroMem(outTiming, sizeof(*outTiming));

    // VESA DP 1.4 §2.2.5.3.2 Audio Timestamp:
    //   M_aud / N_aud = (512 * f_s_eff) / f_LS_Clk
    //   HBR carries 4x audio frame packet rate (768 kHz for 192 kHz base clock)
    const uint32_t naud = TB376FC_DP_AUDIO_NAUD_DEFAULT;
    const uint64_t fsEff = (cfg->format == TB376FC_DP_AUDIO_FMT_HBR)
        ? (static_cast<uint64_t>(cfg->sampleRateHz) * 4ULL)
        : static_cast<uint64_t>(cfg->sampleRateHz);
    const uint64_t lsClkHz = static_cast<uint64_t>(linkRateKhz) * 1000ULL;
    const uint64_t maud = ((512ULL * fsEff * static_cast<uint64_t>(naud)) + (lsClkHz / 2ULL)) / lsClkHz;

    // Binary-verified stock msm_drm.ko dp_catalog_ctrl_mainlink_levels@0x1401c:
    //   safe_to_exit_level lives in dp_link + 0x044 (DP_MAINLINK_LEVELS) bits [4:0]:
    //   1 lane -> 14 (0xe), 2 lanes -> 8 (0x8), 4 lanes -> 5 (0x5).
    //   (NEVER write +0x284 which lands inside AUDIO_COPYMANAGEMENT SDP payload!)
    const uint32_t safeExit = (laneCount == 1U) ? UINT32_C(14)
        : ((laneCount == 2U) ? UINT32_C(8) : UINT32_C(5));

    outTiming->maud            = static_cast<uint32_t>(maud & UINT32_C(0x00ffffff));
    outTiming->naud            = naud;
    outTiming->safeToExitLevel = safeExit;
    // Verified stock msm_drm.ko dp_catalog_audio_config_sdp@0x150e4: 0x00100066
    outTiming->sdpCfgReg       = TB376FC_DP_SDP_CFG_AUDIO_MASK;
    outTiming->audioCfgReg     = TB376FC_DP_AUDIO_CFG_ENABLE |
                                 ((cfg->format == TB376FC_DP_AUDIO_FMT_HBR) ? TB376FC_DP_AUDIO_CFG_HBR_EN : 0U);
    outTiming->pktCtrl2Reg     = 0U; // Unused on SM8735P sde_dp (stock msm_drm.ko never writes +0x20c)

    // Verified stock msm_drm.ko dp_audio_info_setup@0x2d124 + dp_catalog_audio_config_acr@0x14f94:
    //   DP_AUDIO_ACR_CTRL (+0x210) = 0x80004100 | (sel << 4) where RBR=0, HBR=1, HBR2=2, HBR3=3
    uint32_t acrSel = 0U;
    if (linkRateKhz >= TB376FC_DP_RATE_HBR3_KHZ) {
        acrSel = 3U;
    } else if (linkRateKhz >= TB376FC_DP_RATE_HBR2_KHZ) {
        acrSel = 2U;
    } else if (linkRateKhz >= TB376FC_DP_RATE_HBR_KHZ) {
        acrSel = 1U;
    }
    outTiming->acrCtrlReg = TB376FC_DP_AUDIO_ACR_CTRL_BASE | (acrSel << 4U);

    // Verified stock msm_drm.ko dp_audio_info_setup@0x2c724-0x2cd80 & sdp_map[0..4] (.data+0x328):
    //   H1 (+_0): [23:16]=HB1, [31:24]=PB1 (lower 16 bits preserved via RMW)
    //   H2/H3 (+_1): [7:0]=HB2, [15:8]=PB2, [23:16]=HB3, [31:24]=PB3
    const uint8_t tsHb1 = 0x01U, tsHb2 = 0x17U, tsHb3 = 0x44U;
    outTiming->tsWords[0] = (static_cast<uint32_t>(dpAudioCalculateParity(tsHb1)) << 24U) |
                            (static_cast<uint32_t>(tsHb1) << 16U);                        // 0x67010000
    outTiming->tsWords[1] = (static_cast<uint32_t>(dpAudioCalculateParity(tsHb3)) << 24U) |
                            (static_cast<uint32_t>(tsHb3) << 16U) |
                            (static_cast<uint32_t>(dpAudioCalculateParity(tsHb2)) << 8U) |
                            static_cast<uint32_t>(tsHb2);                                 // 0x33443517

    const uint8_t ifHb1 = 0x84U, ifHb2 = 0x1bU, ifHb3 = 0x44U;
    outTiming->infoframeWords[0] = (static_cast<uint32_t>(dpAudioCalculateParity(ifHb1)) << 24U) |
                                   (static_cast<uint32_t>(ifHb1) << 16U);                 // 0x84840000
    outTiming->infoframeWords[1] = (static_cast<uint32_t>(dpAudioCalculateParity(ifHb3)) << 24U) |
                                   (static_cast<uint32_t>(ifHb3) << 16U) |
                                   (static_cast<uint32_t>(dpAudioCalculateParity(ifHb2)) << 8U) |
                                   static_cast<uint32_t>(ifHb2);                          // 0x3344d71b
    outTiming->infoframeWords[2] = 0U;

    const uint8_t stHb1 = (cfg->format == TB376FC_DP_AUDIO_FMT_HBR) ? 0x09U : 0x02U;
    const uint8_t chM1  = static_cast<uint8_t>(cfg->channels - 1U);
    outTiming->streamWords[0] = (static_cast<uint32_t>(dpAudioCalculateParity(stHb1)) << 24U) |
                                (static_cast<uint32_t>(stHb1) << 16U);                    // 0xce020000 (LPCM) / 0x3a090000 (HBR)
    outTiming->streamWords[1] = (static_cast<uint32_t>(dpAudioCalculateParity(chM1)) << 24U) |
                                (static_cast<uint32_t>(chM1) << 16U);

    // Bug 2 fix: verified sdp_map[3] AUDIO_COPYMANAGEMENT (+0x278/+0x27c) & sdp_map[4] AUDIO_ISRC (+0x290/+0x294)
    const uint8_t cmHb1 = 0x05U, cmHb2 = 0x0fU;
    outTiming->copyWords[0] = (static_cast<uint32_t>(dpAudioCalculateParity(cmHb1)) << 24U) |
                              (static_cast<uint32_t>(cmHb1) << 16U);                      // 0xd8050000
    outTiming->copyWords[1] = (static_cast<uint32_t>(dpAudioCalculateParity(cmHb2)) << 8U) |
                              static_cast<uint32_t>(cmHb2);                               // 0x00004b0f

    const uint8_t isrcHb1 = 0x06U, isrcHb2 = 0x0fU;
    outTiming->isrcWords[0] = (static_cast<uint32_t>(dpAudioCalculateParity(isrcHb1)) << 24U) |
                              (static_cast<uint32_t>(isrcHb1) << 16U);                    // 0x71060000
    outTiming->isrcWords[1] = (static_cast<uint32_t>(dpAudioCalculateParity(isrcHb2)) << 8U) |
                              static_cast<uint32_t>(isrcHb2);                             // 0x00004b0f
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_audio_configure(
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpAudioConfig *cfg,
    const Tb376fcDpTimingMode *mode,
    uint32_t linkRateKhz,
    uint8_t laneCount,
    Tb376fcDpAudioTiming *outTiming) {
    if (!mmio || !mmio->read32 || !mmio->write32 || !cfg || !mode) {
        return TB376FC_DP_ERR_ARG;
    }
    Tb376fcDpAudioTiming tm;
    int rc = tb376fc_dp_audio_calc_timing(cfg, mode, linkRateKhz, laneCount, &tm);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }

    // Program ONLY dp_link (0x0af55000) SDP & Audio registers — NEVER touches AW88461 speaker codec!
    // Verified 1:1 against stock msm_drm.ko dp_catalog_ctrl_mainlink_levels / audio_config_sdp /
    // audio_config_acr / audio_set_header (all 5 sdp_map[0..4] headers!) / audio_enable:
    const uint64_t link = TB376FC_DP_LINK_PA;
    uint32_t curLevels = 0U, curSdpCfg = 0U, curSdpCfg2 = 0U;
    uint32_t curTs0 = 0U, curSt0 = 0U, curIf0 = 0U, curCm0 = 0U, curIsrc0 = 0U, curAudCfg = 0U;
    (void)dpSafeRead32(mmio, link + TB376FC_DP_LINK_MAINLINK_LEVELS, &curLevels, true);
    (void)dpSafeRead32(mmio, link + TB376FC_DP_LINK_SDP_CFG, &curSdpCfg, true);
    (void)dpSafeRead32(mmio, link + TB376FC_DP_LINK_SDP_CFG2, &curSdpCfg2, true);
    (void)dpSafeRead32(mmio, link + TB376FC_DP_LINK_AUDIO_TS_0, &curTs0, true);
    (void)dpSafeRead32(mmio, link + TB376FC_DP_LINK_AUDIO_STREAM_0, &curSt0, true);
    (void)dpSafeRead32(mmio, link + TB376FC_DP_LINK_AUDIO_INFOFRAME_0, &curIf0, true);
    (void)dpSafeRead32(mmio, link + TB376FC_DP_LINK_AUDIO_COPY_0, &curCm0, true);
    (void)dpSafeRead32(mmio, link + TB376FC_DP_LINK_AUDIO_ISRC_0, &curIsrc0, true);
    (void)dpSafeRead32(mmio, link + TB376FC_DP_LINK_AUDIO_CFG, &curAudCfg, true);

    // Clear DP_AUDIO_CFG[1:0] + DSB BEFORE programming SDP/ACR/InfoFrame headers so every
    // format/stream configure produces a clean 0 -> 1 enable edge (stock hdmi_dlkm.ko ordering).
    if (dpSafeWrite32(mmio, link + TB376FC_DP_LINK_AUDIO_CFG,
                      curAudCfg & ~UINT32_C(0x3), true) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);

    if (dpSafeWrite32(mmio, link + TB376FC_DP_LINK_MAINLINK_LEVELS,
                      (curLevels & ~UINT32_C(0x1f)) | (tm.safeToExitLevel & UINT32_C(0x1f)), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_SDP_CFG, curSdpCfg | tm.sdpCfgReg, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_SDP_CFG2, curSdpCfg2 & ~UINT32_C(0x3), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_AUDIO_ACR_CTRL, tm.acrCtrlReg, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_AUDIO_TS_0, (curTs0 & UINT32_C(0xffff)) | tm.tsWords[0], true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_AUDIO_TS_1, tm.tsWords[1], true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_AUDIO_STREAM_0, (curSt0 & UINT32_C(0xffff)) | tm.streamWords[0], true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_AUDIO_STREAM_1, tm.streamWords[1], true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_AUDIO_COPY_0, (curCm0 & UINT32_C(0xffff)) | tm.copyWords[0], true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_AUDIO_COPY_1, tm.copyWords[1], true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_AUDIO_ISRC_0, (curIsrc0 & UINT32_C(0xffff)) | tm.isrcWords[0], true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_AUDIO_ISRC_1, tm.isrcWords[1], true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_AUDIO_INFOFRAME_0, (curIf0 & UINT32_C(0xffff)) | tm.infoframeWords[0], true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_AUDIO_INFOFRAME_1, tm.infoframeWords[1], true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_AUDIO_CFG, (curAudCfg & ~UINT32_C(0x3)) | tm.audioCfgReg, true) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);
    if (outTiming) {
        dpCopyMem(outTiming, &tm, sizeof(tm));
    }
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_audio_disable(const Tb376fcDpMmioOps *mmio) {
    if (!mmio || !mmio->read32 || !mmio->write32) {
        return TB376FC_DP_ERR_ARG;
    }
    const uint64_t link = TB376FC_DP_LINK_PA;
    uint32_t curAudCfg = 0U, curSdpCfg = 0U;
    (void)dpSafeRead32(mmio, link + TB376FC_DP_LINK_AUDIO_CFG, &curAudCfg, true);
    (void)dpSafeRead32(mmio, link + TB376FC_DP_LINK_SDP_CFG, &curSdpCfg, true);
    if (dpSafeWrite32(mmio, link + TB376FC_DP_LINK_AUDIO_CFG, curAudCfg & ~UINT32_C(0x3), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, link + TB376FC_DP_LINK_SDP_CFG, curSdpCfg & ~TB376FC_DP_SDP_CFG_AUDIO_MASK, true) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);
    return TB376FC_DP_OK;
}

// ============================================================================
// 9. DP Stream-0 TPG (dp_p0@0x0af56000) & DPU11 Secondary Pipeline (0x0ae00000)
// ============================================================================
extern "C" int tb376fc_dp_tpg_enable(
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpTimingMode *mode) {
    if (!mmio || !mmio->write32 || !mode || mode->hActive == 0U || mode->vActive == 0U ||
        mode->hTotal < mode->hActive || mode->vTotal < mode->vActive) {
        return TB376FC_DP_ERR_ARG;
    }
    // Binary-verified msm_drm.ko dp_panel_tpg_config@0x1f438..0x1f4ec + dp_catalog_panel_tpg_cfg@0x165e4:
    //   With widebus_en=1 (ppc=2): ONLY hActive is shifted right by 1 (`lsr w8, w8, w9` @ 0x1f448);
    //   hBackPorch, hFrontPorch, hSyncWidth stay un-shifted!
    //   +0x2c = DISPLAY_V_START_F0, +0x34 = DISPLAY_V_END_F0, +0x4c = DISPLAY_HCTL; zero 0x30/0x38..0x48/0x50!
    const uint64_t p0 = TB376FC_DP_P0_PA;
    const uint32_t hActiveTpg = mode->hActive >> 1U;
    const uint32_t hTotalTpg  = mode->hBackPorch + mode->hFrontPorch + mode->hSyncWidth + hActiveTpg;
    const uint32_t hStart     = mode->hSyncWidth + mode->hBackPorch;
    const uint32_t hEnd       = hTotalTpg - mode->hFrontPorch - 1U;
    const uint32_t vPeriod    = mode->vTotal * hTotalTpg;
    const uint32_t vPulse     = mode->vSyncWidth * hTotalTpg;
    const uint32_t vStart     = ((mode->vSyncWidth + mode->vBackPorch) * hTotalTpg) + hStart;
    const uint32_t vEnd       = ((mode->vTotal - mode->vFrontPorch) * hTotalTpg) - 1U - mode->hFrontPorch;

    if (dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_TPG_HSYNC_CTL, (hTotalTpg << 16U) | mode->hSyncWidth, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_TPG_VSYNC_PERIOD, vPeriod, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_TPG_VSYNC_PERIOD_2, 0U, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_TPG_VSYNC_PULSE, vPulse, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_TPG_VSYNC_PULSE_2, 0U, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_TPG_DISPLAY_HCTL, (hEnd << 16U) | hStart, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_TPG_ACTIVE_HCTL, 0U, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_TPG_DISPLAY_V_START, vStart, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_TPG_DISPLAY_V_START2, 0U, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_TPG_DISPLAY_V_END, vEnd, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_TPG_DISPLAY_V_END2, 0U, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_TPG_ACTIVE_V_START, 0U, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_TPG_ACTIVE_V_START2, 0U, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_TPG_ACTIVE_V_END, 0U, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_TPG_ACTIVE_V_END2, 0U, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_TPG_RGB_MAPPING, 0U, true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_TPG_MAIN_CTRL, UINT32_C(0x00000100), true) != TB376FC_DP_OK ||
        dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_TPG_VIDEO_CFG, UINT32_C(0x00000005), true) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);
    if (dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_TIMING_ENGINE_EN, UINT32_C(0x00000001), true) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    uint32_t stCtrl = 0U;
    (void)dpSafeRead32(mmio, p0 + TB376FC_DP_P0_STREAM_CTRL, &stCtrl, true);
    if (dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_STREAM_CTRL, stCtrl | UINT32_C(0x1), true) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_tpg_disable(const Tb376fcDpMmioOps *mmio) {
    if (!mmio || !mmio->write32) {
        return TB376FC_DP_ERR_ARG;
    }
    const uint64_t p0 = TB376FC_DP_P0_PA;
    int rc = dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_TPG_MAIN_CTRL, 0U, true);
    if (rc == TB376FC_DP_OK) {
        rc = dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_TIMING_ENGINE_EN, 0U, true);
    }
    if (rc == TB376FC_DP_OK) {
        uint32_t stCtrl = 0U;
        (void)dpSafeRead32(mmio, p0 + TB376FC_DP_P0_STREAM_CTRL, &stCtrl, true);
        rc = dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_STREAM_CTRL, stCtrl & ~UINT32_C(0x1), true);
    }
    doDsb(mmio);
    return rc;
}

namespace {

int dpuWriteLmBorderColor(const Tb376fcDpMmioOps *mmio, uint64_t lmPa, uint32_t bgColor) {
    // 24A446 _IOMobileFramebufferSwapSetBackgroundColor packs 0xAABBGGRR (0 or 0xff000000 = black).
    // DPU 11/12 (SM8735P 0xC0030000) sde_hw_lm_setup_border_color_10_bits@0x1074bc writes:
    //   LM + 0x1c = G[9:0] | (B[9:0] << 16)
    //   LM + 0x20 = R[9:0] | (A[9:0] << 16)
    const uint32_t r8 = bgColor & UINT32_C(0xff);
    const uint32_t g8 = (bgColor >> 8U) & UINT32_C(0xff);
    const uint32_t b8 = (bgColor >> 16U) & UINT32_C(0xff);
    const uint32_t a8 = (bgColor == 0U) ? UINT32_C(0xff) : ((bgColor >> 24U) & UINT32_C(0xff));
    const uint32_t r10 = (r8 << 2U) | (r8 >> 6U);
    const uint32_t g10 = (g8 << 2U) | (g8 >> 6U);
    const uint32_t b10 = (b8 << 2U) | (b8 >> 6U);
    const uint32_t a10 = (a8 << 2U) | (a8 >> 6U);
    const uint32_t bc0Leg = (g8 << 4U) | ((b8 << 4U) << 16U);
    const uint32_t bc1Leg = (r8 == 0U && g8 == 0U && b8 == 0U)
        ? 0U : ((r8 << 4U) | ((a8 << 4U) << 16U));
    const uint32_t bc0_10 = (g10 & UINT32_C(0x3ff)) | ((b10 & UINT32_C(0x3ff)) << 16U);
    const uint32_t bc1_10 = (r10 & UINT32_C(0x3ff)) | ((a10 & UINT32_C(0x3ff)) << 16U);
    if (dpuSafeWrite32(mmio, lmPa + TB376FC_DP_LM_BORDER_COLOR_0, bc0Leg) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, lmPa + TB376FC_DP_LM_BORDER_COLOR_1, bc1Leg) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, lmPa + TB376FC_DP_LM_BORDER_COLOR_0_10B, bc0_10) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, lmPa + TB376FC_DP_LM_BORDER_COLOR_1_10B, bc1_10) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    return TB376FC_DP_OK;
}

int dpuClearLmUpperBlendStages(const Tb376fcDpMmioOps *mmio, uint64_t lmPa) {
    // DPU 11/12 sde_hw_lm_clear_all_blendstages@0x1072c0:
    //   LM + 0x14 (LM_BG_SRC_SEL_V1) = 0xc0c0 (NO_PIPE -> border color at base!)
    //   Stages 1..10 (LM + 0x74, 0xa4, ..., 0x224) = 0xc0c0 (NO_PIPE).
    if (dpuSafeWrite32(mmio, lmPa + TB376FC_DP_LM_BG_SRC_SEL_V1, TB376FC_DP_LM_SRC_SEL_NONE) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    for (uint32_t stg = 1U; stg < TB376FC_DP_LM_BLEND_STAGE_COUNT; ++stg) {
        const uint32_t muxOff = TB376FC_DP_LM_BLEND0_FG_SRC_SEL_V1 + (stg * TB376FC_DP_LM_BLEND_STAGE_STRIDE);
        if (dpuSafeWrite32(mmio, lmPa + muxOff, TB376FC_DP_LM_SRC_SEL_NONE) != TB376FC_DP_OK) {
            return TB376FC_DP_ERR_MMIO;
        }
    }
    return TB376FC_DP_OK;
}

int dpuProgramSsppRect(
    const Tb376fcDpMmioOps *mmio,
    uint64_t ssppPa,
    uint64_t fbIova,
    uint32_t strideBytes,
    uint32_t srcX,
    uint32_t srcY,
    uint32_t cropW,
    uint32_t cropH,
    uint32_t outX,
    uint32_t outY,
    uint32_t pixelFormat,
    bool initFull,
    bool updateFormat) {
    if (cropW == 0U || cropH == 0U) {
        return TB376FC_DP_ERR_ARG;
    }
    uint32_t srcFmtReg = 0U;
    uint32_t unpackReg = 0U;
    if (!tb376fc_dp_dpu_format_regs(pixelFormat, &srcFmtReg, &unpackReg)) {
        return TB376FC_DP_ERR_ARG;
    }
    const uint64_t byteOff = (static_cast<uint64_t>(srcY) * static_cast<uint64_t>(strideBytes)) +
                             (static_cast<uint64_t>(srcX) * 4ULL);
    const uint64_t pipeIova = fbIova + byteOff;
    const uint64_t pipeSpan = (static_cast<uint64_t>(cropH - 1U) * static_cast<uint64_t>(strideBytes)) +
                              (static_cast<uint64_t>(cropW) * 4ULL);
    const uint64_t totalSpan = byteOff + pipeSpan;
    if ((pipeIova & 3ULL) != 0ULL ||
        totalSpan < pipeSpan ||
        !tb376fc_dp_validate_cb2_ext_iova(fbIova, totalSpan)) {
        return TB376FC_DP_ERR_CB2_BOUNDS;
    }
    const uint64_t fbSlotBase   = fbIova & ~(TB376FC_DP_CB2_EXT_SLOT_BYTES - 1ULL);
    const uint64_t pipeSlotBase = pipeIova & ~(TB376FC_DP_CB2_EXT_SLOT_BYTES - 1ULL);
    if (pipeSlotBase != fbSlotBase ||
        (pipeIova + pipeSpan) > (fbSlotBase + TB376FC_DP_CB2_EXT_SLOT_BYTES)) {
        return TB376FC_DP_ERR_CB2_BOUNDS;
    }

    const uint32_t sizeReg  = (cropH << 16U) | cropW;
    const uint32_t outXyReg = (outY << 16U) | outX;
    if (dpuSafeWrite32(mmio, ssppPa + TB376FC_DP_SSPP_SRC_SIZE, sizeReg) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ssppPa + TB376FC_DP_SSPP_SRC_IMG_SIZE, sizeReg) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ssppPa + TB376FC_DP_SSPP_SRC_XY, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ssppPa + TB376FC_DP_SSPP_OUT_SIZE, sizeReg) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ssppPa + TB376FC_DP_SSPP_OUT_XY, outXyReg) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ssppPa + TB376FC_DP_SSPP_SRC0_ADDR, static_cast<uint32_t>(pipeIova)) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ssppPa + TB376FC_DP_SSPP_SRC_YSTRIDE0, strideBytes) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    if (initFull || updateFormat) {
        if (dpuSafeWrite32(mmio, ssppPa + TB376FC_DP_SSPP_SRC_FORMAT, srcFmtReg) != TB376FC_DP_OK ||
            dpuSafeWrite32(mmio, ssppPa + TB376FC_DP_SSPP_SRC_UNPACK_PAT, unpackReg) != TB376FC_DP_OK) {
            return TB376FC_DP_ERR_MMIO;
        }
    }
    if (initFull) {
        // DPU 9.2/12 QoS LUTs & CDP on DMA_0/DMA_1 (UEFI only init'd VIG_0/1!)
        if (dpuSafeWrite32(mmio, ssppPa + TB376FC_DP_SSPP_SRC_OP_MODE, 0U) != TB376FC_DP_OK ||
            dpuSafeWrite32(mmio, ssppPa + TB376FC_DP_SSPP_DANGER_LUT, TB376FC_DP_SSPP_DANGER_LUT_VAL) != TB376FC_DP_OK ||
            dpuSafeWrite32(mmio, ssppPa + TB376FC_DP_SSPP_SAFE_LUT, TB376FC_DP_SSPP_SAFE_LUT_VAL) != TB376FC_DP_OK ||
            dpuSafeWrite32(mmio, ssppPa + TB376FC_DP_SSPP_CREQ_LUT_0, TB376FC_DP_SSPP_CREQ_LUT_0_VAL) != TB376FC_DP_OK ||
            dpuSafeWrite32(mmio, ssppPa + TB376FC_DP_SSPP_CREQ_LUT_1, TB376FC_DP_SSPP_CREQ_LUT_1_VAL) != TB376FC_DP_OK ||
            dpuSafeWrite32(mmio, ssppPa + TB376FC_DP_SSPP_QOS_CTRL, TB376FC_DP_SSPP_QOS_CTRL_VAL) != TB376FC_DP_OK ||
            dpuSafeWrite32(mmio, ssppPa + TB376FC_DP_SSPP_CDP_CNTL_REC0, TB376FC_DP_SSPP_CDP_CNTL_VAL) != TB376FC_DP_OK ||
            dpuSafeWrite32(mmio, ssppPa + TB376FC_DP_SSPP_CDP_CNTL_REC1, TB376FC_DP_SSPP_CDP_CNTL_VAL) != TB376FC_DP_OK) {
            return TB376FC_DP_ERR_MMIO;
        }
    }
    return TB376FC_DP_OK;
}

int dpuProgramActiveRect(
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpDpuTopology *topo,
    uint64_t fbIova,
    uint32_t strideBytes,
    const Tb376fcDpDpuRect *rectIn,
    bool initFull,
    uint32_t *outActivePipes,
    uint32_t *outCtlLayer2,
    uint32_t *outCtlLayer3) {
    if (!mmio || !topo || topo->width == 0U || topo->height == 0U || !outActivePipes || !outCtlLayer2 || !outCtlLayer3) {
        return TB376FC_DP_ERR_ARG;
    }
    Tb376fcDpDpuRect r;
    if (rectIn) {
        dpCopyMem(&r, rectIn, sizeof(r));
    } else {
        dpZeroMem(&r, sizeof(r));
        r.srcW = topo->width;
        r.srcH = topo->height;
        r.dstW = topo->width;
        r.dstH = topo->height;
    }
    const bool updateFmt = (r.format != 0U);
    if (r.srcW < 16U || r.srcH < 16U || r.dstW != r.srcW || r.dstH != r.srcH ||
        r.dstX > topo->width || r.dstW > (topo->width - r.dstX) ||
        r.dstY > topo->height || r.dstH > (topo->height - r.dstY) ||
        (strideBytes & 3U) != 0U) {
        return TB376FC_DP_ERR_ARG;
    }
    const uint64_t minRowBytes = (static_cast<uint64_t>(r.srcX) + static_cast<uint64_t>(r.srcW)) * 4ULL;
    if (static_cast<uint64_t>(strideBytes) < minRowBytes) {
        return TB376FC_DP_ERR_ARG;
    }
    if (!tb376fc_dp_validate_cb2_ext_iova(fbIova, static_cast<uint64_t>(strideBytes))) {
        return TB376FC_DP_ERR_CB2_BOUNDS;
    }

    uint32_t activePipes = 0U;
    uint32_t ctlLayer2 = TB376FC_DP_CTL_LAYER_BORDER_OUT;
    uint32_t ctlLayer3 = topo->dualLm ? TB376FC_DP_CTL_LAYER_BORDER_OUT : 0U;

    if (!topo->dualLm) {
        const int rc = dpuProgramSsppRect(
            mmio, TB376FC_DP_DPU_DMA0_PA, fbIova, strideBytes,
            r.srcX, r.srcY, r.dstW, r.dstH, r.dstX, r.dstY, r.format, initFull, updateFmt);
        if (rc != TB376FC_DP_OK) {
            return rc;
        }
        if (dpuWriteLmBorderColor(mmio, TB376FC_DP_DPU_LM2_PA, r.bgColor) != TB376FC_DP_OK ||
            dpuSafeWrite32(mmio, TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_BG_SRC_SEL_V1,
                           TB376FC_DP_LM_SRC_SEL_NONE) != TB376FC_DP_OK ||
            dpuSafeWrite32(mmio, TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_BLEND0_FG_SRC_SEL_V1,
                           TB376FC_DP_LM_SRC_SEL_DMA0_REC0) != TB376FC_DP_OK) {
            return TB376FC_DP_ERR_MMIO;
        }
        activePipes = TB376FC_DP_CTL_FETCH_DMA0_BIT;
        ctlLayer2   = TB376FC_DP_CTL_LAYER2_DMA0_STAGE0;
        ctlLayer3   = 0U;
    } else {
        const uint32_t splitX = topo->lmWidth;
        const uint32_t dstEnd = r.dstX + r.dstW;
        const uint32_t leftX0 = r.dstX;
        const uint32_t leftX1 = (dstEnd < splitX) ? dstEnd : splitX;
        const bool hasLeft = (leftX1 > leftX0);
        const uint32_t rightX0 = (r.dstX > splitX) ? r.dstX : splitX;
        const uint32_t rightX1 = dstEnd;
        const bool hasRight = (rightX1 > rightX0);

        if (hasLeft) {
            const uint32_t leftW = leftX1 - leftX0;
            const int rc = dpuProgramSsppRect(
                mmio, TB376FC_DP_DPU_DMA0_PA, fbIova, strideBytes,
                r.srcX, r.srcY, leftW, r.dstH, leftX0, r.dstY, r.format, initFull, updateFmt);
            if (rc != TB376FC_DP_OK) {
                return rc;
            }
            activePipes |= TB376FC_DP_CTL_FETCH_DMA0_BIT;
            ctlLayer2 = TB376FC_DP_CTL_LAYER2_DMA0_STAGE0;
        } else if (initFull || updateFmt) {
            // Keep DMA_0 QoS/format synchronized when dual-LM starts or switches format on a right-half-only rect
            (void)dpuProgramSsppRect(
                mmio, TB376FC_DP_DPU_DMA0_PA, fbIova, strideBytes,
                r.srcX, r.srcY, 16U, 16U, 0U, 0U, r.format, initFull, updateFmt);
        }

        if (hasRight) {
            const uint32_t rightW    = rightX1 - rightX0;
            const uint32_t rightSrcX = r.srcX + (rightX0 - r.dstX);
            const uint32_t rightOutX = rightX0 - splitX;
            const int rc = dpuProgramSsppRect(
                mmio, TB376FC_DP_DPU_DMA1_PA, fbIova, strideBytes,
                rightSrcX, r.srcY, rightW, r.dstH, rightOutX, r.dstY, r.format, initFull, updateFmt);
            if (rc != TB376FC_DP_OK) {
                return rc;
            }
            activePipes |= TB376FC_DP_CTL_FETCH_DMA1_BIT;
            ctlLayer3 = TB376FC_DP_CTL_LAYER3_DMA1_STAGE0;
        } else if (initFull || updateFmt) {
            (void)dpuProgramSsppRect(
                mmio, TB376FC_DP_DPU_DMA1_PA, fbIova, strideBytes,
                r.srcX, r.srcY, 16U, 16U, 0U, 0U, r.format, initFull, updateFmt);
        }

        if (dpuWriteLmBorderColor(mmio, TB376FC_DP_DPU_LM2_PA, r.bgColor) != TB376FC_DP_OK ||
            dpuWriteLmBorderColor(mmio, TB376FC_DP_DPU_LM3_PA, r.bgColor) != TB376FC_DP_OK ||
            dpuSafeWrite32(mmio, TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_BG_SRC_SEL_V1,
                           TB376FC_DP_LM_SRC_SEL_NONE) != TB376FC_DP_OK ||
            dpuSafeWrite32(mmio, TB376FC_DP_DPU_LM3_PA + TB376FC_DP_LM_BG_SRC_SEL_V1,
                           TB376FC_DP_LM_SRC_SEL_NONE) != TB376FC_DP_OK ||
            dpuSafeWrite32(mmio, TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_BLEND0_FG_SRC_SEL_V1,
                           hasLeft ? TB376FC_DP_LM_SRC_SEL_DMA0_REC0 : TB376FC_DP_LM_SRC_SEL_NONE) != TB376FC_DP_OK ||
            dpuSafeWrite32(mmio, TB376FC_DP_DPU_LM3_PA + TB376FC_DP_LM_BLEND0_FG_SRC_SEL_V1,
                           hasRight ? TB376FC_DP_LM_SRC_SEL_DMA1_REC0 : TB376FC_DP_LM_SRC_SEL_NONE) != TB376FC_DP_OK) {
            return TB376FC_DP_ERR_MMIO;
        }
    }

    *outActivePipes = activePipes;
    *outCtlLayer2   = ctlLayer2;
    *outCtlLayer3   = ctlLayer3;
    return TB376FC_DP_OK;
}

} // namespace

extern "C" bool tb376fc_dp_dpu_format_regs(
    uint32_t fourcc,
    uint32_t *outSrcFormat,
    uint32_t *outUnpackPat) {
    // SM8735P DPU 12.0.3 SSPP SRC_FORMAT (+0x030) & SRC_UNPACK_PAT (+0x034):
    //   C0=G, C1=B, C2=R, C3=A; 8-8-8-8 4 Bpp tight (0x000237ff ALPHA_EN=1, 0x000236ff ALPHA_EN=0)
    uint32_t srcFmt = 0U;
    uint32_t unpack = 0U;
    if (fourcc == 0U || fourcc == TB376FC_DP_EXT_FMT_BGRA8888 || fourcc == TB376FC_DP_EXT_FMT_BGRX8888) {
        srcFmt = UINT32_C(0x000237ff);
        unpack = UINT32_C(0x03020001); // [B, G, R, A]
    } else if (fourcc == TB376FC_DP_EXT_FMT_BGRX_LIN) {
        srcFmt = UINT32_C(0x000236ff); // ALPHA_EN=0
        unpack = UINT32_C(0x03020001); // [B, G, R, X]
    } else if (fourcc == TB376FC_DP_EXT_FMT_RGBA8888 || fourcc == TB376FC_DP_EXT_FMT_RGBA_SHIM) {
        srcFmt = UINT32_C(0x000237ff);
        unpack = UINT32_C(0x03010002); // [R, G, B, A]
    } else if (fourcc == TB376FC_DP_EXT_FMT_RGBX8888) {
        srcFmt = UINT32_C(0x000236ff); // ALPHA_EN=0
        unpack = UINT32_C(0x03010002); // [R, G, B, X]
    } else {
        return false;
    }
    if (outSrcFormat) {
        *outSrcFormat = srcFmt;
    }
    if (outUnpackPat) {
        *outUnpackPat = unpack;
    }
    return true;
}

static int dpuPopulateTopology(
    uint32_t width,
    uint32_t height,
    bool dualLm,
    Tb376fcDpDpuTopology *outTopo) {
    if (!outTopo || width < 320U || height < 200U || width > 5120U || height > 4320U) {
        return TB376FC_DP_ERR_ARG;
    }
    if (dualLm && (width & 1U) != 0U) {
        return TB376FC_DP_ERR_MODE;
    }
    dpZeroMem(outTopo, sizeof(*outTopo));
    outTopo->dualLm            = dualLm;
    outTopo->width             = width;
    outTopo->height            = height;
    outTopo->lmWidth           = dualLm ? (width / 2U) : width;
    outTopo->ctlLayer2         = TB376FC_DP_CTL_LAYER2_DMA0_STAGE0;
    outTopo->ctlLayer3         = dualLm ? TB376FC_DP_CTL_LAYER3_DMA1_STAGE0 : 0U;
    outTopo->ctlMerge3dActive  = dualLm ? TB376FC_DP_CTL_MERGE3D1_BIT : 0U;
    outTopo->ctlIntfActive     = TB376FC_DP_CTL_INTF0_BIT;
    // Verified msm_drm.ko .rodata+0x6db44: DMA0=BIT(0), DMA1=BIT(1) (VIG0/1 are BIT(16..17) — NEVER set!)
    outTopo->ctlFetchPipeActive = dualLm
        ? (TB376FC_DP_CTL_FETCH_DMA0_BIT | TB376FC_DP_CTL_FETCH_DMA1_BIT)
        : TB376FC_DP_CTL_FETCH_DMA0_BIT;
    outTopo->ctlMerge3dFlush   = dualLm ? TB376FC_DP_CTL_MERGE3D1_BIT : 0U;
    outTopo->ctlIntfFlush      = TB376FC_DP_CTL_INTF0_BIT;
    outTopo->ctlFlushMask      = dualLm ? TB376FC_DP_CTL_FLUSH_DUAL_LM : TB376FC_DP_CTL_FLUSH_SINGLE_LM;
    // Verified msm_drm.ko .rodata+0x6db80: LM_2=BIT(2), LM_3=BIT(3) (LM_0/1 bits 0..1 NEVER set!)
    outTopo->ctlLayerActive    = dualLm
        ? (TB376FC_DP_CTL_LM2_ACTIVE_BIT | TB376FC_DP_CTL_LM3_ACTIVE_BIT)
        : TB376FC_DP_CTL_LM2_ACTIVE_BIT;
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_dpu_plan_topology(
    uint32_t width,
    uint32_t height,
    Tb376fcDpDpuTopology *outTopo) {
    const bool dualLm = (width > TB376FC_DP_DPU_LM_MAX_WIDTH);
    return dpuPopulateTopology(width, height, dualLm, outTopo);
}

extern "C" int tb376fc_dp_dpu_plan_topology_for_mode(
    const Tb376fcDpTimingMode *mode,
    Tb376fcDpDpuTopology *outTopo) {
    if (!mode || !outTopo) {
        return TB376FC_DP_ERR_ARG;
    }
    // Promote <=2560-wide high-refresh modes (e.g. 2560x1440@120/144/165Hz, pclk 483..655 MHz)
    // to dual-LM (LM_2 + LM_3 + MERGE_3D_1) so each LM runs at pclk/2 <= 328 MHz under 600 MHz
    // NOM_L1 MDP_CLK, while keeping all 60 Hz modes (1080p@60 148.5 MHz, 1440p@60 241.7 MHz)
    // strictly single-LM bit-identical!
    const bool dualLm = (mode->hActive > TB376FC_DP_DPU_LM_MAX_WIDTH) ||
                        (mode->pixelClkKhz > TB376FC_DP_DPU_SINGLE_LM_MAX_PCLK_KHZ);
    return dpuPopulateTopology(mode->hActive, mode->vActive, dualLm, outTopo);
}

extern "C" int tb376fc_dp_calc_widebus_timing(
    const Tb376fcDpTimingMode *mode,
    Tb376fcDpWidebusTiming *outTiming) {
    if (!mode || !outTiming || mode->hActive < 2U || mode->vActive == 0U ||
        mode->vTotal < mode->vActive || mode->pixelClkKhz == 0U ||
        mode->pixelClkKhz > TB376FC_DP_MAX_PCLK_KHZ) {
        return TB376FC_DP_ERR_ARG;
    }
    dpZeroMem(outTiming, sizeof(*outTiming));
    const uint32_t hBpFolded  = mode->hBackPorch + mode->hFrontPorch;
    const uint32_t vBpFolded  = mode->vBackPorch + mode->vFrontPorch;
    const uint32_t hActiveDpu = mode->hActive >> 1U;
    const uint32_t hBpDpu     = hBpFolded >> 1U;
    const uint32_t hSwDpu     = mode->hSyncWidth >> 1U;
    const uint32_t hTotalDpu  = hActiveDpu + hBpDpu + hSwDpu;
    if (hActiveDpu == 0U || hTotalDpu == 0U) {
        return TB376FC_DP_ERR_MODE;
    }
    const uint32_t hStart      = hSwDpu + hBpDpu;
    const uint32_t hEnd        = hStart + hActiveDpu - 1U;
    const uint32_t vPeriod     = mode->vTotal * hTotalDpu;
    const uint32_t vPulse      = mode->vSyncWidth * hTotalDpu;
    const uint32_t vStart      = ((mode->vSyncWidth + vBpFolded) * hTotalDpu) + hStart;
    const uint32_t displayVEnd = ((mode->vSyncWidth + vBpFolded + mode->vActive) * hTotalDpu) - 1U;
    const uint32_t activeVEnd  = vStart + (mode->vActive * hTotalDpu) - 1U;

    outTiming->streamClkKhz  = (mode->pixelClkKhz + 1U) / 2U;
    outTiming->hActiveDpu    = hActiveDpu;
    outTiming->hBpFoldedDpu  = hBpDpu;
    outTiming->hSyncWidthDpu = hSwDpu;
    outTiming->hTotalDpu     = hTotalDpu;
    outTiming->hStart        = hStart;
    outTiming->hEnd          = hEnd;
    outTiming->vPeriod       = vPeriod;
    outTiming->vPulse        = vPulse;
    outTiming->vStart        = vStart;
    outTiming->displayVEnd   = displayVEnd;
    outTiming->activeVEnd    = activeVEnd;
    outTiming->aligned       = ((mode->hActive & 1U) == 0U) &&
                               ((mode->hSyncWidth & 1U) == 0U) &&
                               ((hBpFolded & 1U) == 0U);
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_dpu_configure_pipeline_rect(
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpTimingMode *mode,
    uint64_t fbIova,
    uint32_t strideBytes,
    const Tb376fcDpDpuRect *rect,
    Tb376fcDpDpuTopology *outTopo) {
    if (!mmio || !mmio->write32 || !mode || !outTopo || strideBytes == 0U || (strideBytes & 3U) != 0U) {
        return TB376FC_DP_ERR_ARG;
    }

    Tb376fcDpDpuTopology topo;
    int rc = tb376fc_dp_dpu_plan_topology_for_mode(mode, &topo);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }

    const uint32_t lmOutSize = (topo.height << 16U) | topo.lmWidth;

    // 1. LM_2 (+ LM_3 & MERGE_3D_1 when dual-LM):
    //    Verified SM8735P DPU 12.0.3 (0xC0030000) msm_drm.ko sde_hw_lm_setup_out@0x106bb8,
    //    sde_hw_lm_setup_blendstage@0x106eec, sde_hw_lm_setup_blend_config_combined_alpha_10_bits@0x106c3c:
    //    - LM_OUT_SIZE = (height << 16) | lmWidth; LM_3 OP_MODE BIT(31) = right_mixer!
    //    - Clear BG_SRC_SEL_V1 (+0x14) & stages 1..10 (+0x74..+0x224) to 0xc0c0 (NO_PIPE -> border color)
    //    - Program BLEND0_CONST_ALPHA (+0x48) = 0x03ff0000 BEFORE BLEND0_OP (+0x40) = 0x00000100!
    if (dpuSafeWrite32(mmio, TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_OUT_SIZE, lmOutSize) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_OP_MODE, 0U) != TB376FC_DP_OK ||
        dpuClearLmUpperBlendStages(mmio, TB376FC_DP_DPU_LM2_PA) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_BLEND0_CONST_ALPHA, TB376FC_DP_LM_CONST_ALPHA_OPAQUE) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_BLEND0_OP, UINT32_C(0x00000100)) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    if (topo.dualLm) {
        if (dpuSafeWrite32(mmio, TB376FC_DP_DPU_LM3_PA + TB376FC_DP_LM_OUT_SIZE, lmOutSize) != TB376FC_DP_OK ||
            dpuSafeWrite32(mmio, TB376FC_DP_DPU_LM3_PA + TB376FC_DP_LM_OP_MODE, TB376FC_DP_LM_OP_MODE_RIGHT_MIXER) != TB376FC_DP_OK ||
            dpuClearLmUpperBlendStages(mmio, TB376FC_DP_DPU_LM3_PA) != TB376FC_DP_OK ||
            dpuSafeWrite32(mmio, TB376FC_DP_DPU_LM3_PA + TB376FC_DP_LM_BLEND0_CONST_ALPHA, TB376FC_DP_LM_CONST_ALPHA_OPAQUE) != TB376FC_DP_OK ||
            dpuSafeWrite32(mmio, TB376FC_DP_DPU_LM3_PA + TB376FC_DP_LM_BLEND0_OP, UINT32_C(0x00000100)) != TB376FC_DP_OK ||
            dpuSafeWrite32(mmio, TB376FC_DP_DPU_MERGE3D1_PA + TB376FC_DP_MERGE3D_MODE, TB376FC_DP_MERGE3D_MODE_H_ROW) != TB376FC_DP_OK) {
            return TB376FC_DP_ERR_MMIO;
        }
    } else {
        // Ensure MERGE_3D_1 is cleanly disabled when transitioning from dual-LM (4K) -> single-LM (QHD/1080p)
        if (dpuSafeWrite32(mmio, TB376FC_DP_DPU_MERGE3D1_PA + TB376FC_DP_MERGE3D_MODE, 0U) != TB376FC_DP_OK) {
            return TB376FC_DP_ERR_MMIO;
        }
    }

    // 2. Program DMA_0 (+ DMA_1 if dual-LM) SSPP rect, QoS/CDP, LM_2/3 STAGE_0 mux & 10-bit border color!
    uint32_t activePipes = 0U;
    uint32_t ctlLayer2   = 0U;
    uint32_t ctlLayer3   = 0U;
    rc = dpuProgramActiveRect(mmio, &topo, fbIova, strideBytes, rect, true,
                              &activePipes, &ctlLayer2, &ctlLayer3);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }

    // 3. INTF_0 (0x0ae35000, strictly DP — NEVER INTF_1/2!)
    //    Keep TIMING_EN = 0 while programming timing engine; assert TIMING_EN = 1 STRICTLY AFTER
    //    CTL_1 active masks, CTL_FLUSH, and CTL_START = 1 (matches sde_encoder_phys_vid_enable)!
    const uint64_t intf0 = TB376FC_DP_DPU_INTF0_PA;
    Tb376fcDpWidebusTiming wb;
    rc = tb376fc_dp_calc_widebus_timing(mode, &wb);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }
    const uint32_t hSwDpu      = wb.hSyncWidthDpu;
    const uint32_t hTotalDpu   = wb.hTotalDpu;
    const uint32_t hCtl        = (wb.hEnd << 16U) | wb.hStart;
    const uint32_t vPeriod     = wb.vPeriod;
    const uint32_t vPulse      = wb.vPulse;
    const uint32_t vStart      = wb.vStart;
    const uint32_t displayVEnd = wb.displayVEnd;
    const uint32_t activeVEnd  = wb.activeVEnd;
    const uint32_t polCtl      = (mode->hSyncPos ? 0U : UINT32_C(0x1)) | (mode->vSyncPos ? 0U : UINT32_C(0x2));
    uint32_t intfCfg = 0U;
    if (mmio->read32) {
        (void)dpSafeRead32(mmio, intf0 + TB376FC_DP_INTF_CONFIG, &intfCfg, true);
    }
    intfCfg |= TB376FC_DP_INTF_CONFIG_ACTIVE_EN;

    if (dpuSafeWrite32(mmio, intf0 + TB376FC_DP_INTF_TIMING_EN, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, intf0 + TB376FC_DP_INTF_MUX, TB376FC_DP_INTF_MUX_PP2) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, intf0 + TB376FC_DP_INTF_FRAME_LINE_EN, UINT32_C(0x3)) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, intf0 + TB376FC_DP_INTF_HSYNC_CTL, (hTotalDpu << 16U) | hSwDpu) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, intf0 + TB376FC_DP_INTF_VSYNC_PERIOD_F0, vPeriod) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, intf0 + TB376FC_DP_INTF_VSYNC_PULSE_F0, vPulse) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, intf0 + TB376FC_DP_INTF_DISPLAY_V_START_F0, vStart) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, intf0 + TB376FC_DP_INTF_DISPLAY_V_END_F0, displayVEnd) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, intf0 + TB376FC_DP_INTF_ACTIVE_V_START_F0, vStart) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, intf0 + TB376FC_DP_INTF_ACTIVE_V_END_F0, activeVEnd) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, intf0 + TB376FC_DP_INTF_DISPLAY_HCTL, hCtl) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, intf0 + TB376FC_DP_INTF_ACTIVE_HCTL, hCtl) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, intf0 + TB376FC_DP_INTF_BORDER_COLOR, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, intf0 + TB376FC_DP_INTF_UNDERFLOW_COLOR, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, intf0 + TB376FC_DP_INTF_HSYNC_SKEW, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, intf0 + TB376FC_DP_INTF_POLARITY_CTL, polCtl) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, intf0 + TB376FC_DP_INTF_FRAME_LINE_CNT_EN, UINT32_C(0x3)) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, intf0 + TB376FC_DP_INTF_CONFIG, intfCfg) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, intf0 + TB376FC_DP_INTF_PANEL_FORMAT, UINT32_C(0x0000213f)) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, intf0 + TB376FC_DP_INTF_DISPLAY_DATA_HCTL, hCtl) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, intf0 + TB376FC_DP_INTF_ACTIVE_DATA_HCTL, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, intf0 + TB376FC_DP_INTF_CONFIG2, TB376FC_DP_INTF_CONFIG2_WIDEBUS) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }

    // 4. CTL_1 (0x0ae17000, DPU 12.0.3 Active-CTL v1 contract — NEVER CTL_0!)
    //    Includes CTL_TOP=0xf0000000, cleared DSC/WB/CWB/CDM/EXT, CTL_FETCH_PIPE_ACTIVE (+0x0fc),
    //    CTL_PIPE_ACTIVE (+0x12c), CTL_LAYER_ACTIVE (+0x130, LM_2=BIT(2) | LM_3=BIT(3)),
    //    CTL_INTF_MASTER (+0x134), CTL_FLUSH (+0x018), and CTL_START (+0x01c) BEFORE INTF_TIMING_EN!
    const uint64_t ctl1 = TB376FC_DP_DPU_CTL1_PA;
    if (dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_TOP, TB376FC_DP_CTL_TOP_ACTIVE_VID) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_2, ctlLayer2) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_3, ctlLayer3) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_2_EXT, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_3_EXT, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_2_EXT2, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_3_EXT2, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_2_EXT3, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_3_EXT3, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_2_EXT4, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_3_EXT4, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_MERGE_3D_ACTIVE, topo.ctlMerge3dActive) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_DSC_ACTIVE, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_WB_ACTIVE, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_CWB_ACTIVE, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_CDM_ACTIVE, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_INTF_ACTIVE, topo.ctlIntfActive) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_INTF_MASTER, topo.ctlIntfActive) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_FETCH_PIPE_ACTIVE, activePipes) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_PIPE_ACTIVE, activePipes) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_ACTIVE, topo.ctlLayerActive) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_MERGE_3D_FLUSH, topo.ctlMerge3dFlush) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_INTF_FLUSH, topo.ctlIntfFlush) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_FLUSH, topo.ctlFlushMask) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_START, UINT32_C(1)) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);

    // 5. Enable INTF_0 timing engine STRICTLY AFTER CTL_1 flush & CTL_START = 1!
    if (dpuSafeWrite32(mmio, intf0 + TB376FC_DP_INTF_TIMING_EN, UINT32_C(1)) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);

    dpCopyMem(outTopo, &topo, sizeof(topo));
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_dpu_configure_pipeline(
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpTimingMode *mode,
    uint64_t fbIova,
    uint32_t strideBytes,
    Tb376fcDpDpuTopology *outTopo) {
    if (!mode || strideBytes < (mode->hActive * 4U)) {
        return TB376FC_DP_ERR_ARG;
    }
    const uint64_t fbBytes = static_cast<uint64_t>(strideBytes) * static_cast<uint64_t>(mode->vActive);
    if (!tb376fc_dp_validate_cb2_ext_iova(fbIova, fbBytes)) {
        return TB376FC_DP_ERR_CB2_BOUNDS;
    }
    return tb376fc_dp_dpu_configure_pipeline_rect(mmio, mode, fbIova, strideBytes, nullptr, outTopo);
}

extern "C" int tb376fc_dp_dpu_flip_rect(
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpDpuTopology *topo,
    uint64_t fbIova,
    uint32_t strideBytes,
    const Tb376fcDpDpuRect *rect) {
    if (!mmio || !mmio->write32 || !topo || topo->width == 0U || topo->height == 0U) {
        return TB376FC_DP_ERR_ARG;
    }
    uint32_t activePipes = 0U;
    uint32_t ctlLayer2   = 0U;
    uint32_t ctlLayer3   = 0U;
    const int rc = dpuProgramActiveRect(mmio, topo, fbIova, strideBytes, rect, false,
                                        &activePipes, &ctlLayer2, &ctlLayer3);
    if (rc != TB376FC_DP_OK) {
        return rc;
    }

    const uint64_t ctl1 = TB376FC_DP_DPU_CTL1_PA;
    const uint32_t lmActive = (topo->ctlLayerActive != 0U)
        ? topo->ctlLayerActive
        : (topo->dualLm ? (TB376FC_DP_CTL_LM2_ACTIVE_BIT | TB376FC_DP_CTL_LM3_ACTIVE_BIT)
                        : TB376FC_DP_CTL_LM2_ACTIVE_BIT);
    if (dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_2, ctlLayer2) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_3, ctlLayer3) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_FETCH_PIPE_ACTIVE, activePipes) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_PIPE_ACTIVE, activePipes) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_ACTIVE, lmActive) != TB376FC_DP_OK ||
        (topo->dualLm && dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_MERGE_3D_FLUSH, topo->ctlMerge3dFlush) != TB376FC_DP_OK) ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_INTF_FLUSH, topo->ctlIntfFlush) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_FLUSH, topo->ctlFlushMask) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);
    __atomic_fetch_add(&tb376fc_dp_ext_flips, 1U, __ATOMIC_RELAXED);
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_dpu_flip_iova(
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpDpuTopology *topo,
    uint64_t fbIova,
    uint32_t strideBytes) {
    if (!topo || topo->width == 0U || topo->height == 0U || strideBytes < (topo->width * 4U)) {
        return TB376FC_DP_ERR_ARG;
    }
    const uint64_t fbBytes = static_cast<uint64_t>(strideBytes) * static_cast<uint64_t>(topo->height);
    if (!tb376fc_dp_validate_cb2_ext_iova(fbIova, fbBytes)) {
        return TB376FC_DP_ERR_CB2_BOUNDS;
    }
    return tb376fc_dp_dpu_flip_rect(mmio, topo, fbIova, strideBytes, nullptr);
}

extern "C" int tb376fc_dp_dpu_blank(
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpDpuTopology *topo,
    uint32_t bgColor) {
    if (!mmio || !mmio->write32 || !topo || topo->width == 0U || topo->height == 0U) {
        return TB376FC_DP_ERR_ARG;
    }
    if (dpuWriteLmBorderColor(mmio, TB376FC_DP_DPU_LM2_PA, bgColor) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_BG_SRC_SEL_V1,
                       TB376FC_DP_LM_SRC_SEL_NONE) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_BLEND0_FG_SRC_SEL_V1,
                       TB376FC_DP_LM_SRC_SEL_NONE) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    if (topo->dualLm) {
        if (dpuWriteLmBorderColor(mmio, TB376FC_DP_DPU_LM3_PA, bgColor) != TB376FC_DP_OK ||
            dpuSafeWrite32(mmio, TB376FC_DP_DPU_LM3_PA + TB376FC_DP_LM_BG_SRC_SEL_V1,
                           TB376FC_DP_LM_SRC_SEL_NONE) != TB376FC_DP_OK ||
            dpuSafeWrite32(mmio, TB376FC_DP_DPU_LM3_PA + TB376FC_DP_LM_BLEND0_FG_SRC_SEL_V1,
                           TB376FC_DP_LM_SRC_SEL_NONE) != TB376FC_DP_OK) {
            return TB376FC_DP_ERR_MMIO;
        }
    }
    const uint64_t ctl1 = TB376FC_DP_DPU_CTL1_PA;
    const uint32_t lmActive = (topo->ctlLayerActive != 0U)
        ? topo->ctlLayerActive
        : (topo->dualLm ? (TB376FC_DP_CTL_LM2_ACTIVE_BIT | TB376FC_DP_CTL_LM3_ACTIVE_BIT)
                        : TB376FC_DP_CTL_LM2_ACTIVE_BIT);
    if (dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_2, TB376FC_DP_CTL_LAYER_BORDER_OUT) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_3,
                       topo->dualLm ? TB376FC_DP_CTL_LAYER_BORDER_OUT : 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_FETCH_PIPE_ACTIVE, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_PIPE_ACTIVE, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_ACTIVE, lmActive) != TB376FC_DP_OK ||
        (topo->dualLm && dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_MERGE_3D_FLUSH, topo->ctlMerge3dFlush) != TB376FC_DP_OK) ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_INTF_FLUSH, topo->ctlIntfFlush) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_FLUSH, topo->ctlFlushMask) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_dpu_quiesce(
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpDpuTopology *topo) {
    if (!mmio || !mmio->write32) {
        return TB376FC_DP_ERR_ARG;
    }
    const uint64_t ctl1 = TB376FC_DP_DPU_CTL1_PA;
    const bool dualLm = (topo && topo->dualLm);
    const uint32_t flushMask = dualLm ? TB376FC_DP_CTL_FLUSH_DUAL_LM : TB376FC_DP_CTL_FLUSH_SINGLE_LM;

    if (dpuSafeWrite32(mmio, TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_TIMING_EN, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_MUX, TB376FC_DP_INTF_MUX_UNBIND) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, TB376FC_DP_DPU_MERGE3D1_PA + TB376FC_DP_MERGE3D_MODE, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_BG_SRC_SEL_V1, TB376FC_DP_LM_SRC_SEL_NONE) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_BLEND0_FG_SRC_SEL_V1, TB376FC_DP_LM_SRC_SEL_NONE) != TB376FC_DP_OK ||
        (dualLm && dpuSafeWrite32(mmio, TB376FC_DP_DPU_LM3_PA + TB376FC_DP_LM_BG_SRC_SEL_V1, TB376FC_DP_LM_SRC_SEL_NONE) != TB376FC_DP_OK) ||
        (dualLm && dpuSafeWrite32(mmio, TB376FC_DP_DPU_LM3_PA + TB376FC_DP_LM_BLEND0_FG_SRC_SEL_V1, TB376FC_DP_LM_SRC_SEL_NONE) != TB376FC_DP_OK) ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_2, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_3, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_2_EXT, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_3_EXT, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_2_EXT2, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_3_EXT2, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_2_EXT3, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_3_EXT3, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_2_EXT4, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_3_EXT4, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_MERGE_3D_ACTIVE, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_DSC_ACTIVE, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_WB_ACTIVE, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_CWB_ACTIVE, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_CDM_ACTIVE, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_INTF_ACTIVE, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_INTF_MASTER, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_FETCH_PIPE_ACTIVE, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_PIPE_ACTIVE, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_LAYER_ACTIVE, 0U) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_MERGE_3D_FLUSH, TB376FC_DP_CTL_MERGE3D1_BIT) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_INTF_FLUSH, TB376FC_DP_CTL_INTF0_BIT) != TB376FC_DP_OK ||
        dpuSafeWrite32(mmio, ctl1 + TB376FC_DP_CTL_FLUSH, flushMask) != TB376FC_DP_OK) {
        return TB376FC_DP_ERR_MMIO;
    }
    doDsb(mmio);
    // Drain active DMA_0/DMA_1 AXI fetches (1+ frame ~25 ms) BEFORE caller unmaps shared SMMU CB2 PTEs!
    if (mmio->read32) {
        for (uint32_t i = 0U; i < 25U; ++i) {
            uint32_t pending = 0U;
            if (dpSafeRead32(mmio, ctl1 + TB376FC_DP_CTL_FLUSH, &pending, true) == TB376FC_DP_OK &&
                pending == 0U) {
                break;
            }
            doUdelay(mmio, 1000U);
        }
    }
    doUdelay(mmio, 25000U);
    doDsb(mmio);
    return TB376FC_DP_OK;
}

extern "C" void tb376fc_dp_fill_colorbar_bgra8888(
    volatile uint32_t *dst,
    uint32_t width,
    uint32_t height,
    uint32_t stridePx) {
    if (!dst || width == 0U || height == 0U || stridePx < width) {
        return;
    }
    // 8 standard SMPTE bars in BGRA8888 (0xAARRGGBB in little-endian memory -> B,G,R,A)
    static const uint32_t kBars[8] = {
        UINT32_C(0xffffffff), // White
        UINT32_C(0xffffff00), // Yellow
        UINT32_C(0xff00ffff), // Cyan
        UINT32_C(0xff00ff00), // Green
        UINT32_C(0xffff00ff), // Magenta
        UINT32_C(0xffff0000), // Red
        UINT32_C(0xff0000ff), // Blue
        UINT32_C(0xff101010)  // Dark Gray
    };
    const uint32_t barW = (width >= 8U) ? (width / 8U) : 1U;
    for (uint32_t y = 0U; y < height; ++y) {
        volatile uint32_t *row = dst + (static_cast<size_t>(y) * static_cast<size_t>(stridePx));
        for (uint32_t x = 0U; x < width; ++x) {
            uint32_t idx = x / barW;
            if (idx > 7U) {
                idx = 7U;
            }
            row[x] = kBars[idx];
        }
    }
}

// ============================================================================
// 10. End-to-End Staged Controller Orchestrator (tb376fc-dp=0 is 100% INERT!)
// ============================================================================
extern "C" void tb376fc_dp_controller_init(Tb376fcDpController *ctrl, Tb376fcDpStage stage) {
    if (!ctrl) {
        return;
    }
    dpZeroMem(ctrl, sizeof(*ctrl));
    ctrl->stage = stage;
    ctrl->audioOptIn = true; // Host tests expect audio cfg; XNU start() overrides from tb376fc-dp-audio (0=OFF default)
}

static void dpTeardownActiveSession(
    Tb376fcDpController *ctrl,
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpI2cOps *i2c,
    bool resetSbu,
    uint8_t *outSt07) {
    if (ctrl->dpuActive) {
        (void)tb376fc_dp_dpu_quiesce(mmio, &ctrl->dpuTopo);
        ctrl->dpuActive = false;
    }
    if (ctrl->audioActive) {
        (void)tb376fc_dp_audio_disable(mmio);
        ctrl->audioActive = false;
    }
    if (ctrl->tpgActive) {
        (void)tb376fc_dp_tpg_disable(mmio);
        ctrl->tpgActive = false;
    }
    if (ctrl->linkTrained || ctrl->active) {
        const uint64_t link = TB376FC_DP_LINK_PA;
        const uint64_t p0   = TB376FC_DP_P0_PA;
        const uint64_t ahb  = TB376FC_DP_AHB_PA;
        if (ctrl->linkTrained) {
            (void)dpSafeWrite32(mmio, link + TB376FC_DP_LINK_STATE_CTRL, TB376FC_DP_LINK_STATE_PUSH_IDLE, true);
            doDsb(mmio);
            if (mmio->read32) {
                for (uint32_t w = 0U; w < 100U; ++w) {
                    uint32_t intr2 = 0U, rdy = 0U;
                    (void)dpSafeRead32(mmio, ahb + TB376FC_DP_AHB_INTR_STATUS2, &intr2, true);
                    (void)dpSafeRead32(mmio, link + TB376FC_DP_LINK_MAINLINK_READY, &rdy, true);
                    if ((intr2 & TB376FC_DP_AHB_INTR2_IDLE_SENT) != 0U) {
                        (void)dpSafeWrite32(mmio, ahb + TB376FC_DP_AHB_INTR_STATUS2,
                                            TB376FC_DP_AHB_INTR2_IDLE_ACK, true);
                        break;
                    }
                    if ((rdy & TB376FC_DP_LINK_READY_VIDEO_BIT) == 0U) {
                        break;
                    }
                    doUdelay(mmio, 100U);
                }
            }
            // dp_panel_hw_cfg(false): dp_catalog_panel_config_dto(1) -> DP_P0+0x7c=0x02, clear widebus & stream enable
            uint32_t p0IntfCfg = 0U, p0Stream = 0U;
            (void)dpSafeRead32(mmio, p0 + TB376FC_DP_P0_INTF_CONFIG, &p0IntfCfg, true);
            (void)dpSafeRead32(mmio, p0 + TB376FC_DP_P0_STREAM_CTRL, &p0Stream, true);
            (void)dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_DSC_DTO_CTRL, TB376FC_DP_P0_DSC_DTO_ACK_BIT, true);
            (void)dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_INTF_CONFIG,
                                p0IntfCfg & ~TB376FC_DP_P0_INTF_DATABUS_WIDEN, true);
            (void)dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_STREAM_CTRL, p0Stream & ~UINT32_C(0x101), true);
            doDsb(mmio);

            // 1) Disable PIXEL0 CBCR BEFORE mainlink off
            (void)tb376fc_dp_disable_pixel_clocks(mmio);

            // 2) Clear MAINLINK_CTRL[1:0] & STATE_CTRL=0 BEFORE disabling LINK CBCRs
            uint32_t mlCtrl = 0U;
            (void)dpSafeRead32(mmio, link + TB376FC_DP_LINK_MAINLINK_CTRL, &mlCtrl, true);
            (void)dpSafeWrite32(mmio, link + TB376FC_DP_LINK_MAINLINK_CTRL, mlCtrl & ~UINT32_C(0x3), true);
            (void)dpSafeWrite32(mmio, link + TB376FC_DP_LINK_STATE_CTRL, UINT32_C(0x00), true);
            doDsb(mmio);

            // 3) Disable LINK_INTF & LINK CBCRs BEFORE DP_PHY_PD_CTL=0x02!
            (void)tb376fc_dp_disable_link_clocks(mmio);

            // 4) Unprepare 4nm DP PLL (DP_PHY_PD_CTL = 0x02) AFTER link clocks are OFF
            (void)tb376fc_dp_pll_4nm_disable(mmio);
            ctrl->linkTrained = false;
        }
        // 5) Disable DP AUX controller (dp_catalog_aux_enable(false)@0x11034) & DP-private AUX CBCR
        //    AFTER PLL unprepare (shared clocks/rails 100% untouched)
        uint32_t auxCtrl = 0U;
        (void)dpSafeRead32(mmio, TB376FC_DP_AUX_PA + TB376FC_DP_AUX_CTRL, &auxCtrl, true);
        (void)dpSafeWrite32(mmio, TB376FC_DP_AUX_PA + TB376FC_DP_AUX_CTRL,
                            auxCtrl & ~TB376FC_DP_AUX_CTRL_ENABLE, true);
        doDsb(mmio);
        (void)tb376fc_dp_disable_aux_clocks(mmio);
    }
    uint8_t st07 = 0U;
    if (resetSbu && (ctrl->active || ctrl->polarity != TB376FC_OTG_CC_NONE)) {
        (void)tb376fc_dp_wcd_usbss_set_orientation(i2c, TB376FC_OTG_CC_NONE, false, &st07);
    }
    if (outSt07) {
        *outSt07 = st07;
    }
    ctrl->active               = false;
    ctrl->extDisplayHotplugged = false;
    ctrl->polarity             = TB376FC_OTG_CC_NONE;
    ctrl->pinAssignment        = 0U;
    ctrl->activeIova           = 0ULL;
    dpZeroMem(&ctrl->trainRes, sizeof(ctrl->trainRes));
    dpZeroMem(&ctrl->activeMode, sizeof(ctrl->activeMode));
}

extern "C" int tb376fc_dp_process_altmode_event(
    Tb376fcDpController *ctrl,
    const Tb376fcDpAltModeEvent *evt,
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpI2cOps *i2c,
    const Tb376fcDpRpmhOps *rpmh,
    uint64_t phase2FbIova,
    uint32_t phase2StrideBytes) {
    if (!ctrl || !evt) {
        return TB376FC_DP_ERR_ARG;
    }
    // FAIL-CLOSED GATE: when tb376fc-dp=0 (OFF), perform ZERO MMIO, ZERO I2C, ZERO RPMh!
    if (ctrl->stage == TB376FC_DP_STAGE_OFF) {
        return TB376FC_DP_ERR_INERT;
    }
    if (!mmio || !i2c || !rpmh) {
        return TB376FC_DP_ERR_ARG;
    }

    const uint32_t metaWord =
        (static_cast<uint32_t>(evt->polarity) & 0xffU) |
        ((static_cast<uint32_t>(evt->pinAssignment) & 0xffU) << 8U) |
        ((static_cast<uint32_t>(evt->laneCount) & 0xffU) << 16U) |
        ((evt->multiFunc ? 1U : 0U) << 24U);
    dpRingLog(TB376FC_OTGR_EVT_DP_UCSI_NOTIFY,
              evt->seq,
              metaWord,
              (evt->hpdHigh ? 1U : 0U) | (evt->hpdIrq ? 2U : 0U),
              static_cast<uint32_t>(ctrl->stage));

    // 1. Disconnect / HPD-low teardown (verified msm_drm.ko dp_ctrl_stream_pre_off@0x2a44c,
    //    dp_ctrl_stream_off@0x2a34c, dp_ctrl_off@0x294b4, dp_pll_unprepare@0x4d3fc, drm_dp.log L201-224).
    //    Strict order: DPU quiesce -> Audio off -> TPG off -> PUSH_IDLE + wait IDLE_PATTERN_SENT ->
    //    DTO off / clear widebus -> PIXEL0_CBCR off -> MAINLINK_CTRL off -> STATE_CTRL=0 ->
    //    LINK_INTF & LINK_CBCR off -> DP_PHY_PD_CTL=0x02 -> AUX_CBCR off -> WCD SBU off!
    //    HARDWARE FIREWALL: NEVER cuts shared ldob2/ldob4/ldob3/ldob7, DISPCC AHB/MDP, USB30/eUSB2, or D+/D-!
    if (!evt->hpdHigh || evt->pinAssignment == 0U || evt->polarity == TB376FC_OTG_CC_NONE) {
        dpStepLog(TB376FC_DP_STEP_DISCONN, false, 0, evt->seq, ctrl->active ? 1U : 0U);
        uint8_t st07 = 0U;
        dpTeardownActiveSession(ctrl, mmio, i2c, true, &st07);
        dpRingLog(TB376FC_OTGR_EVT_DP_DISCONNECT, evt->seq, st07, ctrl->hotplugCount, 0U);
        dpStepLog(TB376FC_DP_STEP_DISCONN, true, TB376FC_DP_OK, st07, ctrl->hotplugCount);
        return TB376FC_DP_OK;
    }

    // 2. Short-pulse IRQ_HPD while link is already trained on the SAME QMP PHY lane / Multi-Function
    //    mode -> check DPCD status & retrain if needed. If Multi-Function mode (Pin C/E 4-lane DP
    //    <-> Pin D/F 2-lane DP + USB3 SS) or host lane count changed concurrently with hpdIrq, fall
    //    through to clean ordered teardown + QMP Combo PHY mode reconfiguration.
    const uint8_t reqHostLanes = (evt->laneCount == 2U || evt->laneCount == 4U) ? evt->laneCount : 2U;
    const bool livePhyModeChange =
        (ctrl->active || ctrl->linkTrained) &&
        ((evt->multiFunc != ctrl->usb3Concurrent) ||
         (ctrl->maxHostLanes != 0U && reqHostLanes != ctrl->maxHostLanes));
    if (evt->hpdIrq && ctrl->linkTrained && ctrl->stage >= TB376FC_DP_STAGE_TPG_DPU && !livePhyModeChange) {
        bool retrained = false;
        const int hpdRc = tb376fc_dp_handle_irq_hpd(mmio, ctrl, &retrained);
        if (hpdRc != TB376FC_DP_OK) {
            dpRingLog(TB376FC_OTGR_EVT_DP_ERR, 0x10U, static_cast<uint32_t>(hpdRc), evt->seq, 0U);
        } else if (retrained) {
            dpRingLog(TB376FC_OTGR_EVT_DP_LINK_TRAIN,
                      ctrl->trainRes.trainedRateKhz,
                      ctrl->trainRes.trainedLanes,
                      ctrl->irqHpdRetrains,
                      1U);
        }
        return hpdRc;
    }

    // 3. Phase 1 Bring-Up (tb376fc-dp >= 1):
    //    LDOB7 (1800 mV vdd-usb-cp, enable-only) -> LDOB3 (912 mV, enable-only) ->
    //    clean teardown of active session on live QMP PHY Multi-Function / lane-count transition ->
    //    AUX Clocks + MDSS/USB30 GDSC preconditions -> WCD939x SBU -> QMP Reset ->
    //    QMP AUX Setup -> DP AUX Init -> DPCD + EDID!
    //    Logs TB376FC_OTGR_EVT_DP_STEP BEFORE (phase=0) and AFTER (phase=1) every single substage,
    //    and fails closed cleanly on ANY error!
    const bool needSessionTeardown =
        livePhyModeChange &&
        (ctrl->active || ctrl->linkTrained || ctrl->dpuActive || ctrl->tpgActive || ctrl->audioActive);

    int rc = TB376FC_DP_OK;
    dpStepLog(TB376FC_DP_STEP_LDOB7, false, 0, TB376FC_DP_RPMH_VRM_LDOB7_ADDR, 1800U);
    if (!rpmh->voteVrm || !tb376fc_dp_is_valid_rpmh_vote(TB376FC_DP_RPMH_VRM_LDOB7_ADDR, 1800U, true)) {
        rc = TB376FC_DP_ERR_FORBIDDEN_RAIL;
    } else if (rpmh->voteVrm(rpmh->ctx, TB376FC_DP_RPMH_VRM_LDOB7_ADDR, 1800U,
                             true, TB376FC_DP_RPMH_VRM_MODE_HPM) != 0) {
        rc = TB376FC_DP_ERR_MMIO;
    }
    dpStepLog(TB376FC_DP_STEP_LDOB7, true, rc, TB376FC_DP_RPMH_VRM_LDOB7_ADDR, 1800U);
    if (rc != TB376FC_DP_OK) {
        dpRingLog(TB376FC_OTGR_EVT_DP_ERR, 0U, static_cast<uint32_t>(rc), TB376FC_DP_RPMH_VRM_LDOB7_ADDR, 1800U);
        return rc;
    }
    doUdelay(mmio, 1000U); // Allow WCD939x charge pump rail LDOB7 to settle

    if (ctrl->ldob3VoteMv == TB376FC_DP_RPMH_LDOB3_SKIP) {
        // UEFI ALREADY powers shared pmxr2230_l3 (L3B, 0x40600) at 880 mV HPM (active for live
        // eusb2_phy0 [880,880] mV + usb_qmp_dp_phy [880,880] mV; running.dts sde_dp accepts
        // 880..950 mV). Live-ramping 880 -> 912 mV via RPMh VRM 0x40600 caused deterministic 3/3
        // instant PS_HOLD HARD_RESET. Keep UEFI's live 880 mV rail untouched (0 RPMh writes to
        // 0x40600, matching Camera's read-only no-op on live shared ldob2/ldob4) unless explicitly
        // opted in via tb376fc-dp-ldob3-mv=<1|912..950>.
        dpStepLog(TB376FC_DP_STEP_LDOB3, false, 0, TB376FC_DP_RPMH_VRM_LDOB3_ADDR, 0U);
        dpStepLog(TB376FC_DP_STEP_LDOB3, true, TB376FC_DP_OK, TB376FC_DP_RPMH_VRM_LDOB3_ADDR, 0U);
    } else if (ctrl->ldob3VoteMv == TB376FC_DP_RPMH_LDOB3_EN_ONLY) {
        dpStepLog(TB376FC_DP_STEP_LDOB3, false, 0, TB376FC_DP_RPMH_VRM_LDOB3_ADDR, 1U);
        rc = tb376fc_dp_rpmh_vote_vrm_enable_only_mmio(mmio, TB376FC_DP_RPMH_VRM_LDOB3_ADDR);
        dpStepLog(TB376FC_DP_STEP_LDOB3, true, rc, TB376FC_DP_RPMH_VRM_LDOB3_ADDR, 1U);
        if (rc != TB376FC_DP_OK) {
            dpRingLog(TB376FC_OTGR_EVT_DP_ERR, 1U, static_cast<uint32_t>(rc), 1U, 0U);
            return rc;
        }
        doUdelay(mmio, 200U);
    } else {
        dpStepLog(TB376FC_DP_STEP_LDOB3, false, 0, TB376FC_DP_RPMH_VRM_LDOB3_ADDR, ctrl->ldob3VoteMv);
        rc = tb376fc_dp_rpmh_vote_ldob3(rpmh, ctrl->ldob3VoteMv, true);
        dpStepLog(TB376FC_DP_STEP_LDOB3, true, rc, TB376FC_DP_RPMH_VRM_LDOB3_ADDR, ctrl->ldob3VoteMv);
        if (rc != TB376FC_DP_OK) {
            dpRingLog(TB376FC_OTGR_EVT_DP_ERR, 1U, static_cast<uint32_t>(rc), ctrl->ldob3VoteMv, 0U);
            return rc;
        }
        doUdelay(mmio, 500U);
    }

    // Live Pin Assignment / Multi-Function transition (e.g. Pin C 4-lane <-> Pin D 2-lane+USB3 SS)
    // or back-to-back trained reconnect without HPD-low: cleanly tear down active DPU/Audio/TPG/
    // Mainlink/Link-clocks/4nm-PLL/AUX BEFORE reconfiguring AUX clocks and QMP Combo PHY!
    if (needSessionTeardown) {
        dpTeardownActiveSession(ctrl, mmio, i2c, false, nullptr);
    }

    ctrl->polarity       = evt->polarity;
    ctrl->pinAssignment  = evt->pinAssignment;
    ctrl->usb3Concurrent = evt->multiFunc;
    ctrl->maxHostLanes   = (evt->laneCount == 2U || evt->laneCount == 4U) ? evt->laneCount : 2U;

    dpStepLog(TB376FC_DP_STEP_AUX_CLKS, false, 0, evt->multiFunc ? 1U : 0U, ctrl->maxHostLanes);
    rc = tb376fc_dp_enable_aux_clocks(mmio, !evt->multiFunc);
    dpStepLog(TB376FC_DP_STEP_AUX_CLKS, true, rc, evt->multiFunc ? 1U : 0U, ctrl->maxHostLanes);
    dpRingLog(TB376FC_OTGR_EVT_DP_CLOCKS, 0U, static_cast<uint32_t>(rc), ctrl->ldob3VoteMv,
              evt->multiFunc ? 1U : 0U);
    if (rc != TB376FC_DP_OK) {
        dpRingLog(TB376FC_OTGR_EVT_DP_ERR, 2U, static_cast<uint32_t>(rc), 0U, 0U);
        return rc;
    }

    uint8_t wcdSt07 = 0U;
    dpStepLog(TB376FC_DP_STEP_WCD_SBU, false, 0, static_cast<uint32_t>(evt->polarity), TB376FC_DP_WCD_USBSS_I2C_ADDR);
    rc = tb376fc_dp_wcd_usbss_set_orientation(i2c, evt->polarity, true, &wcdSt07);
    dpStepLog(TB376FC_DP_STEP_WCD_SBU, true, rc, wcdSt07, static_cast<uint32_t>(evt->polarity));
    dpRingLog(TB376FC_OTGR_EVT_DP_WCD_SBU, static_cast<uint32_t>(evt->polarity), wcdSt07,
              static_cast<uint32_t>(rc), 1U);
    if (rc != TB376FC_DP_OK) {
        dpRingLog(TB376FC_OTGR_EVT_DP_ERR, 3U, static_cast<uint32_t>(rc), wcdSt07, 0U);
        return rc;
    }

    dpStepLog(TB376FC_DP_STEP_QMP_RST, false, 0, static_cast<uint32_t>(evt->polarity), evt->multiFunc ? 1U : 0U);
    rc = tb376fc_dp_qmp_usb_reset(mmio, evt->polarity, evt->multiFunc);
    dpStepLog(TB376FC_DP_STEP_QMP_RST, true, rc, static_cast<uint32_t>(evt->polarity), evt->multiFunc ? 1U : 0U);
    if (rc != TB376FC_DP_OK) {
        dpRingLog(TB376FC_OTGR_EVT_DP_ERR, 4U, static_cast<uint32_t>(rc), 0U, 0U);
        return rc;
    }

    dpStepLog(TB376FC_DP_STEP_QMP_AUX, false, 0, ctrl->maxHostLanes, evt->multiFunc ? 1U : 0U);
    rc = tb376fc_dp_phy_v420_aux_setup(mmio, evt->polarity, ctrl->maxHostLanes, evt->multiFunc);
    dpStepLog(TB376FC_DP_STEP_QMP_AUX, true, rc, ctrl->maxHostLanes, static_cast<uint32_t>(evt->polarity));
    dpRingLog(TB376FC_OTGR_EVT_DP_QMP_PHY, static_cast<uint32_t>(evt->polarity), ctrl->maxHostLanes,
              evt->multiFunc ? 1U : 0U, static_cast<uint32_t>(rc));
    if (rc != TB376FC_DP_OK) {
        dpRingLog(TB376FC_OTGR_EVT_DP_ERR, 5U, static_cast<uint32_t>(rc), ctrl->maxHostLanes, 0U);
        return rc;
    }

    dpStepLog(TB376FC_DP_STEP_AUX_INIT, false, 0, 0U, 0U);
    rc = tb376fc_dp_aux_init(mmio);
    dpStepLog(TB376FC_DP_STEP_AUX_INIT, true, rc, 0U, 0U);
    if (rc != TB376FC_DP_OK) {
        dpRingLog(TB376FC_OTGR_EVT_DP_ERR, 6U, static_cast<uint32_t>(rc), 0U, 0U);
        return rc;
    }

    dpZeroMem(ctrl->dpcd, sizeof(ctrl->dpcd));
    dpStepLog(TB376FC_DP_STEP_DPCD_RD, false, 0, TB376FC_DPCD_REV, 16U);
    // Verified msm_drm.ko dp_panel_read_sink_caps@0x1e3e8 & golden drm_dp_aux.log L2-5:
    // Wake sink to D0 before DPCD read, read base 0x0000 (16 B), and if TRAINING_AUX_RD_INTERVAL
    // (0x000e) BIT(7) is set (DP 1.3/1.4 Extended Receiver Capability Field), read 0x2200 (16 B)
    // and adopt it (unlocks HBR3 0x1e + TPS4 0x81 on DP 1.4 sinks such as HKC G24H2!).
    {
        const uint8_t d0 = 0x01U;
        (void)tb376fc_dp_aux_write_dpcd(mmio, TB376FC_DPCD_SET_POWER, &d0, 1U);
        doUdelay(mmio, 1000U);
    }
    rc = tb376fc_dp_aux_read_dpcd(mmio, TB376FC_DPCD_REV, ctrl->dpcd, 16U);
    uint32_t extAdopted = 0U;
    if (rc == TB376FC_DP_OK && (ctrl->dpcd[TB376FC_DPCD_TRAINING_AUX_RD_INT] & 0x80U) != 0U) {
        uint8_t extDpcd[16];
        dpZeroMem(extDpcd, sizeof(extDpcd));
        if (tb376fc_dp_aux_read_dpcd(mmio, TB376FC_DPCD_EXT_CAP_REV, extDpcd, 16U) == TB376FC_DP_OK &&
            extDpcd[0] >= 0x10U &&
            extDpcd[1] >= TB376FC_DP_RATE_RBR_CODE &&
            (extDpcd[2] & 0x1fU) >= 1U) {
            dpCopyMem(ctrl->dpcd, extDpcd, 16U);
            extAdopted = 1U;
        }
    }
    dpStepLog(TB376FC_DP_STEP_DPCD_RD, true, rc,
              (static_cast<uint32_t>(ctrl->dpcd[0]) << 16U) |
              (static_cast<uint32_t>(ctrl->dpcd[1]) << 8U) |
              static_cast<uint32_t>(ctrl->dpcd[2]),
              (extAdopted << 8U) | static_cast<uint32_t>(ctrl->dpcd[3]));
    dpRingLog(TB376FC_OTGR_EVT_DP_AUX_DPCD, ctrl->dpcd[0], ctrl->dpcd[1], ctrl->dpcd[2],
              static_cast<uint32_t>(rc));
    if (rc != TB376FC_DP_OK) {
        dpRingLog(TB376FC_OTGR_EVT_DP_ERR, 7U, static_cast<uint32_t>(rc), 0U, 0U);
        return rc;
    }

    uint8_t edidRaw[TB376FC_DP_MAX_EDID_BLOCKS * 128U];
    dpZeroMem(edidRaw, sizeof(edidRaw));
    size_t edidBytes = 0U;
    dpStepLog(TB376FC_DP_STEP_EDID_RD, false, 0, 0U, 0U);
    rc = tb376fc_dp_aux_read_edid(mmio, edidRaw, sizeof(edidRaw), &edidBytes);
    dpStepLog(TB376FC_DP_STEP_EDID_RD, true, rc, static_cast<uint32_t>(edidBytes), 0U);
    if (rc != TB376FC_DP_OK) {
        dpRingLog(TB376FC_OTGR_EVT_DP_ERR, 8U, static_cast<uint32_t>(rc), 0U, 0U);
        return rc;
    }
    dpStepLog(TB376FC_DP_STEP_EDID_PARSE, false, 0, static_cast<uint32_t>(edidBytes), 0U);
    rc = tb376fc_dp_edid_parse(edidRaw, edidBytes, &ctrl->edid);
    dpStepLog(TB376FC_DP_STEP_EDID_PARSE, true, rc, ctrl->edid.modeCount, ctrl->edid.blockCount);
    if (rc != TB376FC_DP_OK) {
        dpRingLog(TB376FC_OTGR_EVT_DP_ERR, 9U, static_cast<uint32_t>(rc), static_cast<uint32_t>(edidBytes), 0U);
        return rc;
    }
    dpRingLog(TB376FC_OTGR_EVT_DP_EDID_MODE, 0U, ctrl->edid.modeCount, static_cast<uint32_t>(edidBytes),
              (ctrl->edid.basicAudioSupported ? 1U : 0U) | (ctrl->edid.lpcmSupported ? 2U : 0U));
    tb376fc_dp_build_ext_uuid(&ctrl->edid, UINT64_C(0x376fc00000000a5), ctrl->extUuid);
    ctrl->active = true;

    // STRICT STAGE 1 ISOLATION (tb376fc-dp=1): ZERO PLL, ZERO link clocks, ZERO dp_link, ZERO DPU, ZERO ExtDisp!
    if (ctrl->stage == TB376FC_DP_STAGE_AUX_EDID) {
        return TB376FC_DP_OK;
    }

    // 4. Phase 2 Bring-Up (tb376fc-dp >= 2):
    //    PLL + Link Clocks + Late PHY Init + Link Training -> Mode Select -> Pixel Clocks -> MSA -> Audio -> TPG / DPU11 CTL_1 -> SEND_VIDEO!
    const uint8_t sinkRate  = (ctrl->dpcd[1] >= TB376FC_DP_RATE_RBR_CODE) ? ctrl->dpcd[1] : TB376FC_DP_RATE_HBR_CODE;
    const uint8_t sinkLanes = static_cast<uint8_t>(ctrl->dpcd[2] & 0x1fU);
    dpStepLog(TB376FC_DP_STEP_LINK_TRAIN, false, 0, sinkRate, sinkLanes);
    rc = tb376fc_dp_link_train_with_dpcd(
        mmio,
        ctrl->dpcd,
        ctrl->maxHostLanes,
        &ctrl->pllCfg,
        &ctrl->trainRes);
    dpStepLog(TB376FC_DP_STEP_LINK_TRAIN, true, rc, ctrl->trainRes.trainedRateKhz, ctrl->trainRes.trainedLanes);
    dpRingLog(TB376FC_OTGR_EVT_DP_LINK_TRAIN,
              ctrl->trainRes.trainedRateKhz,
              ctrl->trainRes.trainedLanes,
              (ctrl->trainRes.crAttempts << 16U) | (ctrl->trainRes.eqAttempts & 0xffffU),
              static_cast<uint32_t>(rc));
    if (rc != TB376FC_DP_OK) {
        dpRingLog(TB376FC_OTGR_EVT_DP_ERR, 10U, static_cast<uint32_t>(rc), sinkRate, sinkLanes);
        return rc;
    }
    ctrl->linkTrained = true;

    const uint32_t widthCap = (ctrl->stage == TB376FC_DP_STAGE_TPG_DPU && phase2FbIova == 0ULL) ? 1920U : 5120U;
    dpStepLog(TB376FC_DP_STEP_MODE_SEL, false, 0, widthCap, ctrl->trainRes.trainedRateKhz);
    rc = tb376fc_dp_select_best_mode_ex(
        &ctrl->edid, ctrl->trainRes.trainedRateKhz, ctrl->trainRes.trainedLanes,
        widthCap, ctrl->pllCfg.sscEnabled, ctrl->maxRefreshHz, &ctrl->activeMode);
    dpStepLog(TB376FC_DP_STEP_MODE_SEL, true, rc,
              (ctrl->activeMode.hActive << 16U) | (ctrl->activeMode.vActive & 0xffffU),
              ctrl->activeMode.pixelClkKhz);
    if (rc != TB376FC_DP_OK) {
        dpRingLog(TB376FC_OTGR_EVT_DP_ERR, 11U, static_cast<uint32_t>(rc), widthCap, 0U);
        return rc;
    }
    dpRingLog(TB376FC_OTGR_EVT_DP_EDID_MODE, 1U,
              (ctrl->activeMode.hActive << 16U) | (ctrl->activeMode.vActive & 0xffffU),
              ctrl->activeMode.refreshHz,
              ctrl->activeMode.pixelClkKhz);

    Tb376fcDpPixelMnd mnd;
    dpZeroMem(&mnd, sizeof(mnd));
    dpStepLog(TB376FC_DP_STEP_PIXEL_CLKS, false, 0, ctrl->activeMode.pixelClkKhz, ctrl->pllCfg.vcoDivClkKhz);
    rc = tb376fc_dp_enable_pixel_clocks(mmio, &ctrl->pllCfg, ctrl->activeMode.pixelClkKhz, &mnd);
    dpStepLog(TB376FC_DP_STEP_PIXEL_CLKS, true, rc, mnd.actualClkKhz, ctrl->pllCfg.vcoDivClkKhz);
    dpRingLog(TB376FC_OTGR_EVT_DP_CLOCKS, 1U, static_cast<uint32_t>(rc), mnd.actualClkKhz, ctrl->pllCfg.vcoDivClkKhz);
    if (rc != TB376FC_DP_OK) {
        dpRingLog(TB376FC_OTGR_EVT_DP_ERR, 12U, static_cast<uint32_t>(rc), ctrl->activeMode.pixelClkKhz, 0U);
        return rc;
    }

    dpStepLog(TB376FC_DP_STEP_MSA, false, 0, ctrl->trainRes.trainedLanes, ctrl->trainRes.trainedRateKhz);
    rc = tb376fc_dp_program_msa_rate(
        mmio,
        &ctrl->activeMode,
        ctrl->trainRes.trainedRateKhz,
        ctrl->trainRes.trainedLanes,
        8U,
        (ctrl->dpcd[TB376FC_DPCD_MAX_LANE_COUNT] & 0x80U) != 0U);
    dpStepLog(TB376FC_DP_STEP_MSA, true, rc, ctrl->trainRes.trainedLanes, ctrl->trainRes.trainedRateKhz);
    if (rc != TB376FC_DP_OK) {
        dpRingLog(TB376FC_OTGR_EVT_DP_ERR, 13U, static_cast<uint32_t>(rc), 0U, 0U);
        return rc;
    }

    dpStepLog(TB376FC_DP_STEP_TPG_DPU, false, 0, (phase2FbIova != 0ULL) ? 1U : 0U, static_cast<uint32_t>(phase2FbIova));
    if (phase2FbIova != 0ULL && phase2StrideBytes >= (ctrl->activeMode.hActive * 4U)) {
        rc = tb376fc_dp_dpu_configure_pipeline(
            mmio, &ctrl->activeMode, phase2FbIova, phase2StrideBytes, &ctrl->dpuTopo);
        dpStepLog(TB376FC_DP_STEP_TPG_DPU, true, rc, 1U, ctrl->dpuTopo.ctlFetchPipeActive);
        if (rc != TB376FC_DP_OK) {
            dpRingLog(TB376FC_OTGR_EVT_DP_ERR, 14U, static_cast<uint32_t>(rc), static_cast<uint32_t>(phase2FbIova), 0U);
            return rc;
        }
        ctrl->dpuActive  = true;
        ctrl->activeIova = phase2FbIova;
        dpRingLog(TB376FC_OTGR_EVT_DP_DPU_START, 1U, static_cast<uint32_t>(phase2FbIova),
                  ctrl->dpuTopo.dualLm ? 2U : 1U, ctrl->dpuTopo.ctlFetchPipeActive);
    } else {
        rc = tb376fc_dp_tpg_enable(mmio, &ctrl->activeMode);
        dpStepLog(TB376FC_DP_STEP_TPG_DPU, true, rc, 0U, ctrl->activeMode.refreshHz);
        if (rc != TB376FC_DP_OK) {
            dpRingLog(TB376FC_OTGR_EVT_DP_ERR, 15U, static_cast<uint32_t>(rc), 0U, 0U);
            return rc;
        }
        ctrl->tpgActive = true;
        dpRingLog(TB376FC_OTGR_EVT_DP_DPU_START, 0U,
                  (ctrl->activeMode.hActive << 16U) | (ctrl->activeMode.vActive & 0xffffU),
                  ctrl->activeMode.refreshHz, 0U);
    }

    // Verified msm_drm.ko dp_ctrl_stream_on@0x29ea0 + drm_dp.log L174-187:
    //   1) Assert DP_LINK_STATE_CTRL = SEND_VIDEO (0x80) + poll DP_MAINLINK_READY[0] with real timeout
    //   2) Snapshot (MAINLINK_READY, STATE_CTRL, P0_STREAM_CTRL, DP_TU, P0_INTF_CONFIG, VALID_BOUNDARY) to OTGR
    //   3) Configure DP Audio ONLY AFTER SEND_VIDEO + MAINLINK_READY succeeds!
    dpStepLog(TB376FC_DP_STEP_SEND_VIDEO, false, 0, ctrl->dpuActive ? 1U : 0U, ctrl->activeMode.refreshHz);
    rc = tb376fc_dp_send_video(mmio);
    {
        uint32_t mlRdy = 0U, stCtrl = 0U, p0Strm = 0U, dpTu = 0U, p0Intf = 0U, vb = 0U, vb2 = 0U;
        (void)dpSafeRead32(mmio, TB376FC_DP_LINK_PA + TB376FC_DP_LINK_MAINLINK_READY, &mlRdy, true);
        (void)dpSafeRead32(mmio, TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL, &stCtrl, true);
        (void)dpSafeRead32(mmio, TB376FC_DP_P0_PA + TB376FC_DP_P0_STREAM_CTRL, &p0Strm, true);
        (void)dpSafeRead32(mmio, TB376FC_DP_LINK_PA + TB376FC_DP_LINK_TU_CFG, &dpTu, true);
        (void)dpSafeRead32(mmio, TB376FC_DP_P0_PA + TB376FC_DP_P0_INTF_CONFIG, &p0Intf, true);
        (void)dpSafeRead32(mmio, TB376FC_DP_LINK_PA + TB376FC_DP_LINK_VALID_BOUNDARY, &vb, true);
        (void)dpSafeRead32(mmio, TB376FC_DP_LINK_PA + TB376FC_DP_LINK_VALID_BOUNDARY_2, &vb2, true);
        dpStepLog(TB376FC_DP_STEP_SEND_VIDEO, true, rc,
                  ((mlRdy & 0xffffU) << 16U) | (stCtrl & 0xffffU),
                  ((p0Strm & 0xffffU) << 16U) | ((p0Intf & 0xffU) << 8U) | (dpTu & 0xffU));
        dpRingLog(TB376FC_OTGR_EVT_DP_DPU_START, 2U, vb, vb2,
                  ((mlRdy & 0xffU) << 24U) | ((p0Intf & 0xffU) << 16U) | (dpTu & 0xffffU));
    }
    if (rc != TB376FC_DP_OK) {
        dpRingLog(TB376FC_OTGR_EVT_DP_ERR, 16U, static_cast<uint32_t>(rc), 0U, 0U);
        return rc;
    }

    // Configure DisplayPort Audio STRICTLY AFTER SEND_VIDEO + MAINLINK_READY (matches drm_dp.log L174-187!)
    // Gated by ctrl->audioOptIn (default 0 fail-closed in XNU unless tb376fc-dp-audio >= 1!).
    if (ctrl->audioOptIn &&
        (ctrl->audioForceNoEdid || ctrl->edid.basicAudioSupported || ctrl->edid.lpcmSupported)) {
        dpStepLog(TB376FC_DP_STEP_AUDIO, false, 0, 48000U, 2U);
        dpZeroMem(&ctrl->activeAudio, sizeof(ctrl->activeAudio));
        ctrl->activeAudio.format        = TB376FC_DP_AUDIO_FMT_LPCM;
        ctrl->activeAudio.sampleRateHz  = 48000U;
        ctrl->activeAudio.channels      = 2U;
        ctrl->activeAudio.bitsPerSample =
            (ctrl->edid.audioBitDepthMask != 0U && (ctrl->edid.audioBitDepthMask & 0x04U) == 0U)
                ? 16U
                : 24U;
        ctrl->activeAudio.speakerAlloc  = 0x00U;
        const int audRc = tb376fc_dp_audio_configure(
            mmio, &ctrl->activeAudio, &ctrl->activeMode,
            ctrl->trainRes.trainedRateKhz, ctrl->trainRes.trainedLanes,
            &ctrl->audioTiming);
        if (audRc == TB376FC_DP_OK) {
            ctrl->audioActive = true;
        }
        dpStepLog(TB376FC_DP_STEP_AUDIO, true, audRc, ctrl->audioTiming.maud, ctrl->audioActive ? 1U : 0U);
    }

    // 5. Phase 3 (tb376fc-dp=3 ONLY): External Display hotplug state ready for Tb376fcExternalDisplay
    if (ctrl->stage == TB376FC_DP_STAGE_EXT_DISPLAY) {
        ctrl->extDisplayHotplugged = true;
        ctrl->hotplugCount += 1U;
        dpRingLog(TB376FC_OTGR_EVT_DP_EXT_DISP, 1U, ctrl->hotplugCount,
                  (ctrl->activeMode.hActive << 16U) | (ctrl->activeMode.vActive & 0xffffU),
                  ctrl->activeMode.refreshHz);
    }
    return TB376FC_DP_OK;
}

// ============================================================================
// 10.5. Phase 3 External Display Core (Pure C11 / Host & Kernel Shared)
//       Manages disjoint CB2 [0x90000000, 0x98000000) 4-slot LRU mapping,
//       swap validation, DPU11 CTL_1/DMA_0..1 scanout flips & clean disconnect.
// ============================================================================
namespace {

bool extPagesValid(const uint64_t *pages, uint32_t pageCount, uint64_t allocBytes) {
    if (!pages || pageCount == 0U || pageCount > TB376FC_DP_EXT_MAX_PAGES_PER_SLOT) {
        return false;
    }
    const uint64_t mappedBytes = static_cast<uint64_t>(pageCount) * UINT64_C(4096);
    if (mappedBytes < allocBytes || mappedBytes > TB376FC_DP_CB2_EXT_SLOT_BYTES) {
        return false;
    }
    for (uint32_t i = 0U; i < pageCount; ++i) {
        const uint64_t pa = pages[i];
        if (pa == 0ULL || (pa & UINT64_C(0xfff)) != 0ULL || pa >= (UINT64_C(1) << 36U) ||
            tb376fc_dp_is_forbidden_pa(pa, UINT64_C(4096), true)) {
            return false;
        }
    }
    return true;
}

bool extFormatValid(uint32_t fmt, uint32_t planes) {
    // Uncompressed 32-bit RGB(A/X) formats require planes == 0;
    // Apple linear-shim compressed FourCC spellings ('&BGA', '&RGA') report planes == 0 or 1.
    if (fmt == TB376FC_DP_EXT_FMT_BGRA8888 || fmt == TB376FC_DP_EXT_FMT_BGRX_LIN ||
        fmt == TB376FC_DP_EXT_FMT_RGBA8888 || fmt == TB376FC_DP_EXT_FMT_RGBX8888) {
        return planes == 0U;
    }
    if (fmt == TB376FC_DP_EXT_FMT_BGRX8888 || fmt == TB376FC_DP_EXT_FMT_RGBA_SHIM) {
        return planes <= 1U;
    }
    return false;
}

bool extBoundsValid(uint32_t w, uint32_t h, uint32_t stride, uint64_t allocBytes, uint64_t memLength) {
    if (w < 16U || h < 16U || w > 5120U || h > 4320U) {
        return false;
    }
    const uint64_t minRow = static_cast<uint64_t>(w) * 4ULL;
    if (static_cast<uint64_t>(stride) < minRow || (stride & 3U) != 0U) {
        return false;
    }
    const uint64_t needBytes = static_cast<uint64_t>(stride) * static_cast<uint64_t>(h);
    if (needBytes == 0ULL || needBytes > TB376FC_DP_CB2_EXT_SLOT_BYTES) {
        return false;
    }
    if (allocBytes < needBytes || allocBytes > TB376FC_DP_CB2_EXT_SLOT_BYTES || memLength < allocBytes) {
        return false;
    }
    return true;
}

bool extResolveSwapRect(
    const Tb376fcDpExtDisplayState *st,
    const Tb376fcDpExtSwapReq *req,
    Tb376fcDpDpuRect *outRect,
    uint32_t *outRejectReason) {
    if (outRejectReason) {
        *outRejectReason = TB376FC_DP_EXT_REJECT_NONE;
    }
    if (!st || !req || !outRect) {
        if (outRejectReason) *outRejectReason = TB376FC_DP_EXT_REJECT_STATE;
        return false;
    }
    if (req->transform != 0U) {
        if (outRejectReason) *outRejectReason = TB376FC_DP_EXT_REJECT_TRANSFORM;
        return false;
    }
    dpZeroMem(outRect, sizeof(*outRect));
    const bool hasExplicitRect =
        (req->srcX != 0U || req->srcY != 0U || req->srcW != 0U || req->srcH != 0U ||
         req->dstX != 0U || req->dstY != 0U || req->dstW != 0U || req->dstH != 0U);
    if (!hasExplicitRect) {
        if (req->width < st->width || req->height < st->height) {
            if (outRejectReason) *outRejectReason = TB376FC_DP_EXT_REJECT_RECT;
            return false;
        }
        outRect->srcX    = 0U;
        outRect->srcY    = 0U;
        outRect->srcW    = st->width;
        outRect->srcH    = st->height;
        outRect->dstX    = 0U;
        outRect->dstY    = 0U;
        outRect->dstW    = st->width;
        outRect->dstH    = st->height;
        outRect->bgColor = req->bgColor;
        return true;
    }
    if (req->srcW < 16U || req->srcH < 16U || req->dstW < 16U || req->dstH < 16U) {
        if (outRejectReason) *outRejectReason = TB376FC_DP_EXT_REJECT_RECT;
        return false;
    }
    // DPU DMA_0 / DMA_1 pipes have no QSEED scaler -> enforce 1:1 source-to-dest pixel dimensions!
    if (req->srcW != req->dstW || req->srcH != req->dstH) {
        if (outRejectReason) *outRejectReason = TB376FC_DP_EXT_REJECT_SCALE;
        return false;
    }
    if (req->srcX > req->width || req->srcW > (req->width - req->srcX) ||
        req->srcY > req->height || req->srcH > (req->height - req->srcY) ||
        req->dstX > st->width || req->dstW > (st->width - req->dstX) ||
        req->dstY > st->height || req->dstH > (st->height - req->dstY)) {
        if (outRejectReason) *outRejectReason = TB376FC_DP_EXT_REJECT_RECT;
        return false;
    }
    outRect->srcX    = req->srcX;
    outRect->srcY    = req->srcY;
    outRect->srcW    = req->srcW;
    outRect->srcH    = req->srcH;
    outRect->dstX    = req->dstX;
    outRect->dstY    = req->dstY;
    outRect->dstW    = req->dstW;
    outRect->dstH    = req->dstH;
    outRect->bgColor = req->bgColor;
    return true;
}

} // namespace

extern "C" void tb376fc_dp_ext_disp_format_uuid_str(const uint8_t uuid[16], char outStr[37]) {
    if (!outStr) {
        return;
    }
    static const char kHex[17] = "0123456789ABCDEF";
    uint32_t pos = 0U;
    for (uint32_t i = 0U; i < 16U; ++i) {
        if (i == 4U || i == 6U || i == 8U || i == 10U) {
            outStr[pos++] = '-';
        }
        const uint8_t b = uuid ? uuid[i] : 0U;
        outStr[pos++] = kHex[(b >> 4U) & 0x0fU];
        outStr[pos++] = kHex[b & 0x0fU];
    }
    outStr[pos] = '\0';
}

extern "C" void tb376fc_dp_ext_disp_init(Tb376fcDpExtDisplayState *st) {
    if (!st) {
        return;
    }
    dpZeroMem(st, sizeof(*st));
    st->isExternal     = true;
    st->shownSlot      = -1;
    st->prevShownSlot  = -1;
    st->colorId        = TB376FC_DP_EXT_COLOR_ID;
    st->timingId       = TB376FC_DP_EXT_TIMING_ID_BASE;
    st->colorRemapMode = 6U;
    for (uint32_t s = 0U; s < TB376FC_DP_CB2_EXT_SLOTS; ++s) {
        (void)tb376fc_dp_cb2_slot_iova(s, &st->slots[s].iova);
    }
}

extern "C" int tb376fc_dp_ext_disp_connect(
    Tb376fcDpExtDisplayState *st,
    const Tb376fcDpEdidInfo *edid,
    const Tb376fcDpTimingMode *mode,
    const Tb376fcDpDpuTopology *topo,
    const uint8_t uuid[16]) {
    if (!st || !mode || mode->hActive < 320U || mode->vActive < 200U ||
        mode->hActive > 5120U || mode->vActive > 4320U) {
        return TB376FC_DP_ERR_ARG;
    }
    Tb376fcDpDpuTopology planned;
    if (topo && topo->width == mode->hActive && topo->height == mode->vActive) {
        dpCopyMem(&planned, topo, sizeof(planned));
    } else {
        const int rc = tb376fc_dp_dpu_plan_topology_for_mode(mode, &planned);
        if (rc != TB376FC_DP_OK) {
            return rc;
        }
    }

    st->isExternal       = true;
    st->connected        = true;
    st->powered          = true;
    st->dpuConfigured    = false;
    st->blankActive      = false;
    st->shownSlot        = -1;
    st->prevShownSlot    = -1;
    st->lastRejectReason = TB376FC_DP_EXT_REJECT_NONE;
    st->width            = mode->hActive;
    st->height           = mode->vActive;
    st->refreshHz        = (mode->refreshHz >= 24U && mode->refreshHz <= 240U) ? mode->refreshHz : 60U;
    st->dpi              = tb376fc_dp_compute_dpi(edid, mode->hActive, mode->vActive);
    st->colorId          = TB376FC_DP_EXT_COLOR_ID;
    st->timingId         = (mode->timingId >= TB376FC_DP_EXT_TIMING_ID_BASE) ? mode->timingId : TB376FC_DP_EXT_TIMING_ID_BASE;
    st->modeCount        = (edid && edid->modeCount > 0U) ? edid->modeCount : 1U;
    st->activeSrcX       = 0U;
    st->activeSrcY       = 0U;
    st->activeSrcW       = 0U;
    st->activeSrcH       = 0U;
    st->activeDstX       = 0U;
    st->activeDstY       = 0U;
    st->activeDstW       = 0U;
    st->activeDstH       = 0U;
    st->activeBgColor    = 0U;
    st->activeFormat     = 0U;
    dpCopyMem(&st->activeMode, mode, sizeof(st->activeMode));
    dpCopyMem(&st->dpuTopo, &planned, sizeof(st->dpuTopo));
    if (uuid) {
        dpCopyMem(st->uuid, uuid, 16U);
    } else {
        tb376fc_dp_build_ext_uuid(edid, UINT64_C(0x376fc00000000a5), st->uuid);
    }
    tb376fc_dp_ext_disp_format_uuid_str(st->uuid, st->uuidStr);
    for (uint32_t s = 0U; s < TB376FC_DP_CB2_EXT_SLOTS; ++s) {
        (void)tb376fc_dp_cb2_slot_iova(s, &st->slots[s].iova);
    }
    st->hotplugConnects += 1U;

    dpRingLog(TB376FC_OTGR_EVT_DP_EXT_DISP, 2U, st->hotplugConnects,
              (st->width << 16U) | (st->height & 0xffffU),
              (st->refreshHz << 16U) | (st->dpi & 0xffffU));
    return TB376FC_DP_OK;
}

extern "C" bool tb376fc_dp_ext_resolve_active_layer(
    uint32_t m0,
    uint32_t m1,
    uint32_t m2,
    uint32_t surfNonNullMask,
    bool postStart,
    uint32_t *outLayer,
    bool *outIsBlank,
    bool *outWaitReady,
    uint32_t *outBgColor,
    uint32_t *outRejectReason) {
    if (outLayer)        *outLayer        = 4U;
    if (outIsBlank)      *outIsBlank      = false;
    if (outWaitReady)    *outWaitReady    = false;
    if (outBgColor)      *outBgColor      = UINT32_C(0xff000000);
    if (outRejectReason) *outRejectReason = TB376FC_DP_EXT_REJECT_NONE;

    if ((surfNonNullMask & ~UINT32_C(0x0f)) != 0U) {
        if (outRejectReason) *outRejectReason = TB376FC_DP_EXT_REJECT_MASKS;
        return false;
    }

    constexpr uint32_t kKnown = UINT32_C(0x8000000f);
    if (((m0 | m1) & ~kKnown) != 0U || (m1 & ~m0) != 0U) {
        if (outRejectReason) *outRejectReason = TB376FC_DP_EXT_REJECT_MASKS;
        return false;
    }

    uint32_t bgColor = UINT32_C(0xff000000);
    if ((m0 & UINT32_C(0x80000000)) != 0U) {
        if ((m1 & UINT32_C(0x80000000)) == 0U) {
            if (outRejectReason) *outRejectReason = TB376FC_DP_EXT_REJECT_MASKS;
            return false;
        }
        bgColor = m2;
    } else if (m2 != 0U) {
        if (outRejectReason) *outRejectReason = TB376FC_DP_EXT_REJECT_MASKS;
        return false;
    }
    if (outBgColor) {
        *outBgColor = bgColor;
    }

    // Binary-verified 24A446 IOMobileFramebufferLegacy:
    //   - Pre-swap_start (validateSwap, postStart==false): m0 = updated layers, m1 = NULL/disabled layers
    //     (+ bit 31); active layers = (m0 & ~m1) & 0x0f.
    //   - Post-swap_start (kickSwapQueue, postStart==true): swap_start -> ready callback sets m1 |= (1<<i)
    //     as each layer's IOSurface becomes ready while preserving surfaces[0..3]! is_swap_ready is m1 == m0.
    //     When m0 != m1, wait cleanly (waitReady=true); once m0 == m1, active layers = (m0 & surfNonNullMask) & 0x0f!
    uint32_t activeMask = 0U;
    if (postStart) {
        if (m0 != m1) {
            if (outWaitReady) *outWaitReady = true;
            return false;
        }
        activeMask = (m0 & surfNonNullMask) & UINT32_C(0x0f);
    } else {
        activeMask = (m0 & ~m1) & UINT32_C(0x0f);
    }

    if (activeMask == 0U) {
        if (m0 == 0U || surfNonNullMask != 0U) {
            if (outRejectReason) *outRejectReason = TB376FC_DP_EXT_REJECT_MASKS;
            return false;
        }
        if (outIsBlank) *outIsBlank = true;
        return true;
    }

    uint32_t layer = 4U;
    if (activeMask == UINT32_C(0x1)) {
        layer = 0U;
    } else if (activeMask == UINT32_C(0x2) || activeMask == UINT32_C(0x3)) {
        layer = 1U;
    } else if (activeMask == UINT32_C(0x4)) {
        layer = 2U;
    } else if (activeMask == UINT32_C(0x8)) {
        layer = 3U;
    } else {
        if (outRejectReason) *outRejectReason = TB376FC_DP_EXT_REJECT_MASKS;
        return false;
    }

    if (outLayer) *outLayer = layer;

    const uint32_t aboveMask = UINT32_C(0x0f) & ~((UINT32_C(1) << (layer + 1U)) - 1U);
    if ((surfNonNullMask & aboveMask) != 0U) {
        if (outRejectReason) *outRejectReason = TB376FC_DP_EXT_REJECT_MASKS;
        return false;
    }
    if ((surfNonNullMask & (UINT32_C(1) << layer)) == 0U) {
        if (outRejectReason) *outRejectReason = TB376FC_DP_EXT_REJECT_SURFACE;
        return false;
    }
    return true;
}

extern "C" bool tb376fc_dp_ext_disp_validate_swap(
    Tb376fcDpExtDisplayState *st,
    const Tb376fcDpExtSwapReq *req) {
    if (!st || !req || !st->connected || !st->powered || st->width == 0U || st->height == 0U) {
        if (st) {
            st->lastRejectReason = TB376FC_DP_EXT_REJECT_STATE;
            st->swapsRejected += 1U;
        }
        return false;
    }
    if (req->isBlank) {
        st->lastRejectReason = TB376FC_DP_EXT_REJECT_NONE;
        st->swapsValidated += 1U;
        return true;
    }
    if (req->surfaceKey == 0ULL) {
        st->lastRejectReason = TB376FC_DP_EXT_REJECT_SURFACE;
        st->swapsRejected += 1U;
        return false;
    }
    if (!extFormatValid(req->format, req->planes)) {
        st->lastRejectReason = TB376FC_DP_EXT_REJECT_FORMAT;
        st->swapsRejected += 1U;
        return false;
    }
    if (!extBoundsValid(req->width, req->height, req->strideBytes, req->allocBytes, req->memLength)) {
        st->lastRejectReason = TB376FC_DP_EXT_REJECT_BOUNDS;
        st->swapsRejected += 1U;
        return false;
    }
    Tb376fcDpDpuRect rect;
    uint32_t rectReason = TB376FC_DP_EXT_REJECT_NONE;
    if (!extResolveSwapRect(st, req, &rect, &rectReason)) {
        st->lastRejectReason = rectReason;
        st->swapsRejected += 1U;
        return false;
    }
    if (req->pages != nullptr && !extPagesValid(req->pages, req->pageCount, req->allocBytes)) {
        st->lastRejectReason = TB376FC_DP_EXT_REJECT_PAGES;
        st->swapsRejected += 1U;
        return false;
    }
    st->lastRejectReason = TB376FC_DP_EXT_REJECT_NONE;
    st->swapsValidated += 1U;
    return true;
}

extern "C" int tb376fc_dp_ext_disp_submit_swap(
    Tb376fcDpExtDisplayState *st,
    const Tb376fcDpExtSwapReq *req,
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpExtCb2Ops *cb2,
    uint64_t *outFlipIova) {
    if (outFlipIova) {
        *outFlipIova = 0ULL;
    }
    if (!st || !req || !mmio || !cb2 || !cb2->mapSlot) {
        return TB376FC_DP_ERR_ARG;
    }
    if (!st->connected || !st->powered) {
        return TB376FC_DP_ERR_STATE;
    }
    if (req->isBlank) {
        if (st->dpuConfigured && !st->simMode) {
            const int blankRc = tb376fc_dp_dpu_blank(mmio, &st->dpuTopo, req->bgColor);
            if (blankRc != TB376FC_DP_OK) {
                return blankRc;
            }
            st->blankActive   = true;
            st->activeBgColor = req->bgColor;
        } else if (st->simMode) {
            st->blankActive   = true;
            st->activeBgColor = req->bgColor;
        }
        st->swapsSubmitted += 1U;
        dpRingLog(TB376FC_OTGR_EVT_DP_EXT_DISP, 4U, st->swapsSubmitted, req->bgColor, st->dpuConfigured ? 1U : 0U);
        return TB376FC_DP_OK;
    }
    Tb376fcDpDpuRect rect;
    uint32_t rectReason = TB376FC_DP_EXT_REJECT_NONE;
    if (req->surfaceKey == 0ULL ||
        !extFormatValid(req->format, req->planes) ||
        !extBoundsValid(req->width, req->height, req->strideBytes, req->allocBytes, req->memLength) ||
        !extResolveSwapRect(st, req, &rect, &rectReason)) {
        return TB376FC_DP_ERR_ARG;
    }

    // 1. Check 4-slot external CB2 [0x90000000, 0x98000000) cache hit
    int32_t chosenSlot = -1;
    bool cacheHit = false;
    for (uint32_t s = 0U; s < TB376FC_DP_CB2_EXT_SLOTS; ++s) {
        if (st->slots[s].surfaceKey == req->surfaceKey &&
            st->slots[s].strideBytes == req->strideBytes &&
            st->slots[s].pageCount > 0U &&
            (!req->pages || st->slots[s].pageCount == req->pageCount)) {
            chosenSlot = static_cast<int32_t>(s);
            cacheHit   = true;
            break;
        }
    }

    // 2. Cache miss -> verify 4 KiB pages (strict forbidden-PA / 36-bit / <= 32 MiB check) and pick free or LRU slot != shownSlot/prevShownSlot
    uint64_t slotIova = 0ULL;
    if (!cacheHit) {
        if (!extPagesValid(req->pages, req->pageCount, req->allocBytes)) {
            return TB376FC_DP_ERR_FORBIDDEN_PA;
        }
        uint64_t bestSeq = UINT64_MAX;
        for (uint32_t s = 0U; s < TB376FC_DP_CB2_EXT_SLOTS; ++s) {
            if (static_cast<int32_t>(s) == st->shownSlot ||
                static_cast<int32_t>(s) == st->prevShownSlot) {
                continue; // Never evict actively scanning-out OR unlatched previous CB2 slot!
            }
            if (st->slots[s].surfaceKey == 0ULL) {
                chosenSlot = static_cast<int32_t>(s);
                break;
            }
            if (st->slots[s].lastUsedSeq < bestSeq) {
                bestSeq    = st->slots[s].lastUsedSeq;
                chosenSlot = static_cast<int32_t>(s);
            }
        }
        if (chosenSlot < 0) {
            return TB376FC_DP_ERR_CB2_BOUNDS;
        }
        const uint32_t uSlot = static_cast<uint32_t>(chosenSlot);
        if (tb376fc_dp_cb2_slot_iova(uSlot, &slotIova) != TB376FC_DP_OK ||
            !tb376fc_dp_validate_cb2_ext_iova(slotIova, req->allocBytes)) {
            return TB376FC_DP_ERR_CB2_BOUNDS;
        }
        const int mapRc = cb2->mapSlot(cb2->ctx, uSlot, req->pages, req->pageCount);
        if (mapRc != 0) {
            if (mapRc == -19) return TB376FC_DP_ERR_NOT_READY;
            if (mapRc == -13) return TB376FC_DP_ERR_FORBIDDEN_PA;
            return TB376FC_DP_ERR_CB2_BOUNDS;
        }
    } else {
        slotIova = st->slots[chosenSlot].iova;
        if (!tb376fc_dp_validate_cb2_ext_iova(slotIova, req->allocBytes)) {
            return TB376FC_DP_ERR_CB2_BOUNDS;
        }
    }

    // 3. Program DPU 12.0.3 secondary pipeline (CTL_1 / DMA_0[+DMA_1] / LM_2[+LM_3] / INTF_0 — NEVER CTL_0 / VIG_0..1!)
    //    First frame after hotplug/mode-change switches cleanly from TPG -> DPU12 scanout!
    //    In test-only tb376fc-dp-sim=1..3 (st->simMode == true), skip ALL DPU12/DP-Link MMIO and keep dpuConfigured=false.
    int dpuRc = TB376FC_DP_OK;
    if (st->simMode) {
        st->dpuConfigured = false;
        __atomic_fetch_add(&tb376fc_dp_ext_flips, 1U, __ATOMIC_RELAXED);
    } else if (!st->dpuConfigured) {
        rect.format = req->format;
        (void)tb376fc_dp_tpg_disable(mmio);
        dpuRc = tb376fc_dp_dpu_configure_pipeline_rect(
            mmio, &st->activeMode, slotIova, req->strideBytes, &rect, &st->dpuTopo);
        if (dpuRc == TB376FC_DP_OK) {
            (void)tb376fc_dp_send_video(mmio);
            st->dpuConfigured = true;
            __atomic_fetch_add(&tb376fc_dp_ext_flips, 1U, __ATOMIC_RELAXED);
        }
    } else {
        rect.format = (req->format != st->activeFormat) ? req->format : 0U;
        dpuRc = tb376fc_dp_dpu_flip_rect(mmio, &st->dpuTopo, slotIova, req->strideBytes, &rect);
    }
    if (dpuRc != TB376FC_DP_OK) {
        if (!cacheHit) {
            const uint32_t uSlot = static_cast<uint32_t>(chosenSlot);
            (void)cb2->mapSlot(cb2->ctx, uSlot, nullptr, 0U);
            st->slots[uSlot].surfaceKey  = 0ULL;
            st->slots[uSlot].pageCount   = 0U;
            st->slots[uSlot].strideBytes = 0U;
            st->slots[uSlot].lastUsedSeq = 0ULL;
            st->cb2Unmaps += 1U;
        }
        dpRingLog(TB376FC_OTGR_EVT_DP_ERR, 0x20U, static_cast<uint32_t>(dpuRc),
                  static_cast<uint32_t>(slotIova), static_cast<uint32_t>(chosenSlot));
        return dpuRc;
    }

    if (!cacheHit) {
        const uint32_t uSlot = static_cast<uint32_t>(chosenSlot);
        st->slots[uSlot].surfaceKey  = req->surfaceKey;
        st->slots[uSlot].iova        = slotIova;
        st->slots[uSlot].pageCount   = req->pageCount;
        st->slots[uSlot].strideBytes = req->strideBytes;
        st->cb2Maps += 1U;
    }

    st->lruClock += 1ULL;
    st->slots[chosenSlot].lastUsedSeq = st->lruClock;
    if (st->shownSlot != chosenSlot && st->prevShownSlot < 0) {
        st->prevShownSlot = st->shownSlot;
    }
    st->shownSlot     = chosenSlot;
    st->blankActive   = false;
    st->activeSrcX    = rect.srcX;
    st->activeSrcY    = rect.srcY;
    st->activeSrcW    = rect.srcW;
    st->activeSrcH    = rect.srcH;
    st->activeDstX    = rect.dstX;
    st->activeDstY    = rect.dstY;
    st->activeDstW    = rect.dstW;
    st->activeDstH    = rect.dstH;
    st->activeBgColor = rect.bgColor;
    st->activeFormat  = req->format;
    st->swapsSubmitted += 1U;
    if (outFlipIova) {
        *outFlipIova = slotIova;
    }
    if (st->swapsSubmitted <= 8U || (st->swapsSubmitted & 63U) == 0U) {
        dpRingLog(TB376FC_OTGR_EVT_DP_EXT_DISP, 3U, static_cast<uint32_t>(slotIova),
                  (static_cast<uint32_t>(chosenSlot) << 24U) | (req->pageCount & UINT32_C(0x00ffffff)),
                  st->swapsSubmitted);
    }
    return TB376FC_DP_OK;
}

extern "C" void tb376fc_dp_ext_disp_mark_latched(Tb376fcDpExtDisplayState *st) {
    if (st) {
        st->prevShownSlot = -1;
    }
}

extern "C" int tb376fc_dp_ext_disp_set_power(Tb376fcDpExtDisplayState *st, bool powered) {
    if (!st) {
        return TB376FC_DP_ERR_ARG;
    }
    st->powered = powered && st->connected;
    dpRingLog(TB376FC_OTGR_EVT_DP_EXT_DISP, 5U, st->powered ? 1U : 0U, st->connected ? 1U : 0U, 0U);
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_ext_disp_set_digital_out_mode(
    Tb376fcDpExtDisplayState *st,
    const Tb376fcDpEdidInfo *edid,
    uint32_t colorId,
    uint32_t timingId) {
    if (!st) {
        return TB376FC_DP_ERR_ARG;
    }
    if (colorId != 0U && colorId != TB376FC_DP_EXT_COLOR_ID) {
        return TB376FC_DP_ERR_MODE;
    }
    const Tb376fcDpTimingMode *matched = nullptr;
    if (edid && edid->modeCount > 0U && timingId != 0U) {
        const uint32_t cnt = (edid->modeCount <= TB376FC_DP_MAX_MODES) ? edid->modeCount : TB376FC_DP_MAX_MODES;
        for (uint32_t i = 0U; i < cnt; ++i) {
            const uint32_t candId = (edid->modes[i].timingId >= TB376FC_DP_EXT_TIMING_ID_BASE)
                ? edid->modes[i].timingId : (TB376FC_DP_EXT_TIMING_ID_BASE + i);
            if (candId == timingId) {
                matched = &edid->modes[i];
                break;
            }
        }
    }
    if (!matched && timingId != 0U && timingId != st->timingId) {
        return TB376FC_DP_ERR_MODE;
    }
    if (colorId != 0U) {
        st->colorId = colorId;
    }
    if (matched) {
        Tb376fcDpDpuTopology planned;
        if (!tb376fc_dp_mode_is_scanout_capable(matched, 5120U) ||
            tb376fc_dp_dpu_plan_topology_for_mode(matched, &planned) != TB376FC_DP_OK) {
            return TB376FC_DP_ERR_MODE;
        }
        const uint32_t newHz = (matched->refreshHz >= 24U && matched->refreshHz <= 240U) ? matched->refreshHz : 60U;
        const bool modeChanged = (matched->hActive != st->width) || (matched->vActive != st->height) ||
                                 (newHz != st->refreshHz) || (matched->pixelClkKhz != st->activeMode.pixelClkKhz);
        st->width     = matched->hActive;
        st->height    = matched->vActive;
        st->refreshHz = newHz;
        st->dpi       = tb376fc_dp_compute_dpi(edid, matched->hActive, matched->vActive);
        st->timingId  = timingId;
        dpCopyMem(&st->activeMode, matched, sizeof(st->activeMode));
        dpCopyMem(&st->dpuTopo, &planned, sizeof(st->dpuTopo));
        if (modeChanged) {
            st->dpuConfigured = false;
            st->blankActive   = false;
            st->activeSrcX    = 0U;
            st->activeSrcY    = 0U;
            st->activeSrcW    = 0U;
            st->activeSrcH    = 0U;
            st->activeDstX    = 0U;
            st->activeDstY    = 0U;
            st->activeDstW    = 0U;
            st->activeDstH    = 0U;
            st->activeFormat  = 0U;
        }
    } else if (timingId != 0U) {
        st->timingId = timingId;
    }
    dpRingLog(TB376FC_OTGR_EVT_DP_EXT_DISP, 9U, st->colorId, st->timingId,
              (st->width << 16U) | (st->height & 0xffffU));
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_ext_disp_prepare_mode_switch(
    Tb376fcDpExtDisplayState *st,
    const Tb376fcDpDpuTopology *prevTopo,
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpExtCb2Ops *cb2) {
    if (!st) {
        return TB376FC_DP_ERR_ARG;
    }
    // 1. Quiesce DPU CTL_1 + DMA_0/1 + LM_2/3 + INTF_0 (using prevTopo so dual-LM -> single-LM
    //    drains DMA_1/LM_3/MERGE_3D_1 cleanly) STRICTLY BEFORE unmapping old-resolution CB2 slots!
    if (!st->simMode && mmio && mmio->write32 && (st->dpuConfigured || st->shownSlot >= 0)) {
        (void)tb376fc_dp_dpu_quiesce(mmio, prevTopo ? prevTopo : &st->dpuTopo);
    }
    // 2. Unmap every occupied external CB2 slot so the new mode starts with all 4 slots clean.
    for (uint32_t s = 0U; s < TB376FC_DP_CB2_EXT_SLOTS; ++s) {
        if (st->slots[s].surfaceKey != 0ULL || st->slots[s].pageCount > 0U) {
            if (cb2 && cb2->mapSlot) {
                (void)cb2->mapSlot(cb2->ctx, s, nullptr, 0U);
            }
            st->slots[s].surfaceKey  = 0ULL;
            st->slots[s].pageCount   = 0U;
            st->slots[s].strideBytes = 0U;
            st->slots[s].lastUsedSeq = 0ULL;
            st->cb2Unmaps += 1U;
        }
    }
    st->dpuConfigured = false;
    st->blankActive   = false;
    st->shownSlot     = -1;
    st->prevShownSlot = -1;
    st->activeSrcX    = 0U;
    st->activeSrcY    = 0U;
    st->activeSrcW    = 0U;
    st->activeSrcH    = 0U;
    st->activeDstX    = 0U;
    st->activeDstY    = 0U;
    st->activeDstW    = 0U;
    st->activeDstH    = 0U;
    st->activeFormat  = 0U;
    return TB376FC_DP_OK;
}

extern "C" uint32_t tb376fc_dp_ext_mode_score(const Tb376fcDpTimingMode *mode, uint32_t index) {
    if (!mode || mode->hActive == 0U || mode->vActive == 0U) {
        return 1U;
    }
    const uint64_t area = static_cast<uint64_t>(mode->hActive) * static_cast<uint64_t>(mode->vActive);
    uint32_t areaPts = static_cast<uint32_t>(area / UINT64_C(16384));
    if (areaPts > 800U) {
        areaPts = 800U;
    }
    const uint32_t hz = (mode->refreshHz >= 24U && mode->refreshHz <= 240U) ? mode->refreshHz : 60U;
    const uint32_t hzPts = (hz >= 50U && hz <= 65U) ? 40U : ((hz > 65U) ? 30U : 10U);
    const uint32_t base  = mode->preferred ? 2000U : 100U;
    const uint32_t tie   = (index < 31U) ? index : 31U;
    const uint32_t raw   = base + areaPts + hzPts;
    return (raw > tie) ? (raw - tie) : 1U;
}

extern "C" uint32_t tb376fc_dp_ext_mode_score_for_policy(
    const Tb376fcDpTimingMode *mode,
    uint32_t index,
    uint32_t maxRefreshHz) {
    if (maxRefreshHz <= TB376FC_DP_MAX_HZ_MIN) {
        return tb376fc_dp_ext_mode_score(mode, index);
    }
    if (!mode || mode->hActive == 0U || mode->vActive == 0U) {
        return 1U;
    }
    const uint64_t area = static_cast<uint64_t>(mode->hActive) * static_cast<uint64_t>(mode->vActive);
    uint32_t areaPts = static_cast<uint32_t>(area / UINT64_C(16384));
    if (areaPts > 800U) {
        areaPts = 800U;
    }
    const uint32_t hz = (mode->refreshHz >= 24U && mode->refreshHz <= 240U) ? mode->refreshHz : 60U;
    uint32_t hzPts = 10U;
    if (hz > maxRefreshHz) {
        hzPts = 5U;
    } else if (hz <= 30U) {
        hzPts = 10U;
    } else if (hz <= 60U) {
        hzPts = 10U + (hz - 30U);
    } else {
        // Strictly monotonic up to 240 Hz (60->40, 100->50, 120->55, 144->61, 165->67, 240->85),
        // keeping refresh delta <= 45 pts so higher native resolutions are never inverted by lower-res high-Hz.
        hzPts = 40U + (((hz - 60U) + 3U) / 4U);
    }
    const uint32_t base = mode->preferred ? 2000U : 100U;
    const uint32_t tie  = (index < 31U) ? index : 31U;
    const uint32_t raw  = base + areaPts + hzPts;
    return (raw > tie) ? (raw - tie) : 1U;
}

extern "C" uint32_t tb376fc_dp_ext_filter_publishable_modes_ex(
    const Tb376fcDpEdidInfo *edid,
    uint32_t linkRateKhz,
    uint8_t laneCount,
    bool filterLink,
    bool sscEnabled,
    uint32_t maxRefreshHz,
    Tb376fcDpTimingMode *outModes,
    uint32_t maxOut,
    uint32_t *outNativeW,
    uint32_t *outNativeH) {
    if (outNativeW) *outNativeW = 0U;
    if (outNativeH) *outNativeH = 0U;
    if (!edid || edid->modeCount == 0U || !outModes || maxOut == 0U) {
        return 0U;
    }
    const uint32_t srcCnt = (edid->modeCount <= TB376FC_DP_MAX_MODES) ? edid->modeCount : TB376FC_DP_MAX_MODES;
    uint32_t outCnt = 0U;
    int32_t prefIdx = -1;
    uint32_t bestIdx = 0U;
    uint32_t bestScore = 0U;

    for (uint32_t i = 0U; i < srcCnt && outCnt < maxOut; ++i) {
        const Tb376fcDpTimingMode *m = &edid->modes[i];
        if (!tb376fc_dp_mode_is_scanout_capable(m, 5120U)) {
            continue;
        }
        const uint32_t hz = (m->refreshHz > 0U) ? m->refreshHz : 60U;
        if (maxRefreshHz >= TB376FC_DP_MAX_HZ_MIN && hz > maxRefreshHz) {
            continue;
        }
        if (filterLink && linkRateKhz > 0U && laneCount > 0U &&
            !tb376fc_dp_mode_fits_link_ex(m, linkRateKhz, laneCount, 8U, sscEnabled)) {
            continue;
        }
        dpCopyMem(&outModes[outCnt], m, sizeof(outModes[outCnt]));
        if (outModes[outCnt].timingId < TB376FC_DP_EXT_TIMING_ID_BASE) {
            outModes[outCnt].timingId = TB376FC_DP_EXT_TIMING_ID_BASE + i;
        }
        if (outModes[outCnt].preferred && prefIdx < 0) {
            prefIdx = static_cast<int32_t>(outCnt);
        }
        const uint32_t sc = tb376fc_dp_ext_mode_score_for_policy(&outModes[outCnt], outCnt, maxRefreshHz);
        if (sc > bestScore) {
            bestScore = sc;
            bestIdx = outCnt;
        }
        outCnt += 1U;
    }

    if (outCnt > 0U) {
        if (prefIdx < 0) {
            outModes[bestIdx].preferred = true;
            prefIdx = static_cast<int32_t>(bestIdx);
        } else if (maxRefreshHz > TB376FC_DP_MAX_HZ_MIN) {
            // When opt-in high refresh is enabled, promote the highest-Hz mode matching the
            // monitor's native preferred resolution so QuartzCore ranks it above 60 Hz while
            // keeping 60 Hz published as a selectable fallback.
            const uint32_t natW = outModes[prefIdx].hActive;
            const uint32_t natH = outModes[prefIdx].vActive;
            uint32_t topIdx = static_cast<uint32_t>(prefIdx);
            uint32_t topHz  = outModes[topIdx].refreshHz;
            for (uint32_t j = 0U; j < outCnt; ++j) {
                if (outModes[j].hActive == natW && outModes[j].vActive == natH &&
                    outModes[j].refreshHz > topHz) {
                    topHz  = outModes[j].refreshHz;
                    topIdx = j;
                }
            }
            if (topIdx != static_cast<uint32_t>(prefIdx)) {
                for (uint32_t j = 0U; j < outCnt; ++j) {
                    if (outModes[j].hActive == natW && outModes[j].vActive == natH) {
                        outModes[j].preferred = (j == topIdx);
                    }
                }
                prefIdx = static_cast<int32_t>(topIdx);
            }
        }
        if (outNativeW) *outNativeW = outModes[prefIdx].hActive;
        if (outNativeH) *outNativeH = outModes[prefIdx].vActive;
    }
    return outCnt;
}

extern "C" uint32_t tb376fc_dp_ext_filter_publishable_modes(
    const Tb376fcDpEdidInfo *edid,
    uint32_t linkRateKhz,
    uint8_t laneCount,
    bool filterLink,
    Tb376fcDpTimingMode *outModes,
    uint32_t maxOut,
    uint32_t *outNativeW,
    uint32_t *outNativeH) {
    return tb376fc_dp_ext_filter_publishable_modes_ex(
        edid, linkRateKhz, laneCount, filterLink, false, TB376FC_DP_MAX_HZ_LEGACY_DEFAULT,
        outModes, maxOut, outNativeW, outNativeH);
}

extern "C" int tb376fc_dp_ext_disp_get_digital_out_block(
    const Tb376fcDpExtDisplayState *st,
    uint32_t blockType,
    void *outBuf,
    uint32_t outSize) {
    if (!st || !outBuf || outSize == 0U) {
        return TB376FC_DP_ERR_ARG;
    }
    // Verified 24A446 IOMobileFramebuffer.framework _IOMobileFramebufferGetDigitalOutMode@0x22a964884:
    //   getBlock(blockType=0x41, outSize=0x2c) reads colorMode at +4 and timingMode at +8!
    if (blockType != UINT32_C(0x41)) {
        return TB376FC_DP_ERR_STATE;
    }
    if (outSize < 12U) {
        return TB376FC_DP_ERR_ARG;
    }
    dpZeroMem(outBuf, outSize);
    unsigned char *b = static_cast<unsigned char *>(outBuf);
    const uint32_t cid = st->connected ? st->colorId : 0U;
    const uint32_t tid = st->connected ? st->timingId : 0U;
    dpCopyMem(b + 4U, &cid, 4U);
    dpCopyMem(b + 8U, &tid, 4U);
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_ext_disp_suspend_quiesce(
    Tb376fcDpExtDisplayState *st,
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpExtCb2Ops *cb2) {
    if (!st) {
        return TB376FC_DP_ERR_ARG;
    }
    // 1. Quiesce DPU CTL_1 + DMA_0/1 + LM_2/3 + INTF_0 and drain active AXI fetches
    //    STRICTLY BEFORE unmapping shared SMMU CB2 external slots or releasing IOSurfaces.
    if (!st->simMode && mmio && mmio->write32 && (st->dpuConfigured || st->shownSlot >= 0)) {
        (void)tb376fc_dp_dpu_quiesce(mmio, &st->dpuTopo);
    }
    // 2. Unmap every occupied external CB2 slot in [0x90000000, 0x98000000) while preserving
    //    connected/powered/simMode/activeMode state across S2Idle sleep.
    for (uint32_t s = 0U; s < TB376FC_DP_CB2_EXT_SLOTS; ++s) {
        if (st->slots[s].surfaceKey != 0ULL || st->slots[s].pageCount > 0U) {
            if (cb2 && cb2->mapSlot) {
                (void)cb2->mapSlot(cb2->ctx, s, nullptr, 0U);
            }
            st->slots[s].surfaceKey  = 0ULL;
            st->slots[s].pageCount   = 0U;
            st->slots[s].strideBytes = 0U;
            st->slots[s].lastUsedSeq = 0ULL;
            st->cb2Unmaps += 1U;
        }
    }
    st->dpuConfigured = false;
    st->blankActive   = false;
    st->shownSlot     = -1;
    st->prevShownSlot = -1;
    st->activeFormat  = 0U;
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_ext_disp_disconnect(
    Tb376fcDpExtDisplayState *st,
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpExtCb2Ops *cb2) {
    if (!st) {
        return TB376FC_DP_ERR_ARG;
    }
    // 1. Quiesce DPU 12.0.3 CTL_1 + LM_2/3 + INTF_0 BEFORE clearing SMMU CB2 L3 PTEs (zero SMMU faults, zero CTL_0 touch!)
    if (!st->simMode && mmio && mmio->write32 && (st->dpuConfigured || st->shownSlot >= 0 || st->connected)) {
        (void)tb376fc_dp_dpu_quiesce(mmio, &st->dpuTopo);
    }
    // 2. Unmap every occupied external CB2 slot in [0x90000000, 0x98000000)
    for (uint32_t s = 0U; s < TB376FC_DP_CB2_EXT_SLOTS; ++s) {
        if (st->slots[s].surfaceKey != 0ULL || st->slots[s].pageCount > 0U) {
            if (cb2 && cb2->mapSlot) {
                (void)cb2->mapSlot(cb2->ctx, s, nullptr, 0U);
            }
            st->slots[s].surfaceKey  = 0ULL;
            st->slots[s].pageCount   = 0U;
            st->slots[s].strideBytes = 0U;
            st->slots[s].lastUsedSeq = 0ULL;
            st->cb2Unmaps += 1U;
        }
    }
    st->connected          = false;
    st->powered            = false;
    st->dpuConfigured      = false;
    st->blankActive        = false;
    st->simMode            = false;
    st->shownSlot          = -1;
    st->prevShownSlot      = -1;
    st->activeFormat       = 0U;
    st->hotplugDisconnects += 1U;

    dpRingLog(TB376FC_OTGR_EVT_DP_EXT_DISP, 6U, st->hotplugDisconnects, st->cb2Unmaps, st->swapsSubmitted);
    return TB376FC_DP_OK;
}

extern "C" void tb376fc_dp_ext_validated_add(Tb376fcDpExtValidatedTable *tbl, const void *req) {
    if (!tbl || !req) {
        return;
    }
    for (uint32_t i = 0U; i < TB376FC_DP_EXT_VALIDATED_SLOTS; ++i) {
        if (__atomic_load_n(&tbl->validated[i], __ATOMIC_ACQUIRE) == req) {
            return;
        }
    }
    for (uint32_t i = 0U; i < TB376FC_DP_EXT_VALIDATED_SLOTS; ++i) {
        const void *expected = nullptr;
        if (__atomic_compare_exchange_n(
                &tbl->validated[i], &expected, req, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            return;
        }
        if (expected == req) {
            return;
        }
    }
    const uint32_t slot = __atomic_fetch_add(&tbl->nextEvict, 1U, __ATOMIC_RELAXED) %
                          TB376FC_DP_EXT_VALIDATED_SLOTS;
    __atomic_store_n(&tbl->validated[slot], req, __ATOMIC_RELEASE);
}

extern "C" bool tb376fc_dp_ext_validated_has(const Tb376fcDpExtValidatedTable *tbl, const void *req) {
    if (!tbl || !req) {
        return false;
    }
    for (uint32_t i = 0U; i < TB376FC_DP_EXT_VALIDATED_SLOTS; ++i) {
        if (__atomic_load_n(&tbl->validated[i], __ATOMIC_ACQUIRE) == req) {
            return true;
        }
    }
    return false;
}

extern "C" void tb376fc_dp_ext_validated_remove(Tb376fcDpExtValidatedTable *tbl, const void *req) {
    if (!tbl || !req) {
        return;
    }
    for (uint32_t i = 0U; i < TB376FC_DP_EXT_VALIDATED_SLOTS; ++i) {
        const void *expected = req;
        (void)__atomic_compare_exchange_n(
            &tbl->validated[i], &expected, nullptr, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
    }
}

extern "C" void tb376fc_dp_ext_validated_clear(Tb376fcDpExtValidatedTable *tbl) {
    if (!tbl) {
        return;
    }
    for (uint32_t i = 0U; i < TB376FC_DP_EXT_VALIDATED_SLOTS; ++i) {
        __atomic_store_n(&tbl->validated[i], nullptr, __ATOMIC_RELEASE);
    }
    __atomic_store_n(&tbl->nextEvict, 0U, __ATOMIC_RELEASE);
}

extern "C" uint32_t tb376fc_dp_ext_drain_swap_queue(
    Tb376fcDpExtValidatedTable *tbl,
    const Tb376fcDpExtSwapQueueOps *ops,
    bool *outQueueEmpty) {
    if (outQueueEmpty) {
        *outQueueEmpty = false;
    }
    if (!ops || !ops->getCurrentSwap || !ops->getPendingSwap ||
        !ops->activatePendingSwap || !ops->retireCurrentSwap) {
        return 0U;
    }
    uint32_t drained = 0U;
    const void *cur = ops->getCurrentSwap(ops->ctx);
    if (cur != nullptr) {
        if (tbl) {
            tb376fc_dp_ext_validated_remove(tbl, cur);
        }
        ops->retireCurrentSwap(ops->ctx);
        drained += 1U;
    }
    for (uint32_t iter = 0U; iter < TB376FC_DP_EXT_DRAIN_MAX_ITERS; ++iter) {
        const void *pend = ops->getPendingSwap(ops->ctx);
        if (pend == nullptr) {
            break;
        }
        if (!ops->activatePendingSwap(ops->ctx, pend)) {
            const void *curRetry = ops->getCurrentSwap(ops->ctx);
            if (curRetry != nullptr) {
                if (tbl) {
                    tb376fc_dp_ext_validated_remove(tbl, curRetry);
                }
                ops->retireCurrentSwap(ops->ctx);
                drained += 1U;
                continue;
            }
            break;
        }
        if (tbl) {
            tb376fc_dp_ext_validated_remove(tbl, pend);
        }
        ops->retireCurrentSwap(ops->ctx);
        drained += 1U;
    }
    const bool empty = (ops->getCurrentSwap(ops->ctx) == nullptr) &&
                       (ops->getPendingSwap(ops->ctx) == nullptr);
    if (empty && tbl) {
        tb376fc_dp_ext_validated_clear(tbl);
    }
    if (outQueueEmpty) {
        *outQueueEmpty = empty;
    }
    return drained;
}

extern "C" bool tb376fc_dp_ext_should_mark_scanout_pa(
    bool preparedHere,
    uint64_t firstPa,
    uint32_t dpuLlccActive) {
    // Match disp0: downgrade GPU BO to NC only when mapping a new CB2 slot
    // and DPU CB2 LLCC WBWA/ISH is NOT active.
    return preparedHere && (firstPa != 0ULL) && (dpuLlccActive == 0U);
}

extern "C" bool tb376fc_dp_ext_should_mark_scanout_llcc_pa(
    bool preparedHere,
    uint64_t firstPa,
    uint32_t dpuLlccActive) {
    // Match disp0: when DPU CB2 LLCC WBWA/ISH is active, clear hasCacheable on first map
    // without downgrading GPU PTE attr=2 so external DP avoids per-frame 0x7102 flushes.
    return preparedHere && (firstPa != 0ULL) && (dpuLlccActive != 0U);
}

extern "C" bool tb376fc_dp_ext_should_sync_disconnect(
    bool extDisplayHotplugged,
    bool hasExtDisp,
    bool preDisconnected) {
    return (!extDisplayHotplugged) && hasExtDisp && (!preDisconnected);
}

extern "C" bool tb376fc_dp_ext_disp_is_active(const Tb376fcDpExtDisplayState *st) {
    // Keep disp0 clamped at 60 Hz while DP remains physically connected so backboardd's
    // brief (~200 ms) post-wake dispext0 powerstate 0->1 cycle never bounces disp0 to 120 Hz.
    return (st != nullptr) && st->connected;
}

extern "C" bool tb376fc_dp_ext_latch_is_complete(const Tb376fcDpExtLatchCheck *chk) {
    if (!chk) {
        return true;
    }
    constexpr uint64_t kFlushTimeoutUs = UINT64_C(50000);
    if (chk->elapsedUs >= kFlushTimeoutUs) {
        return true;
    }
    const uint32_t mask = (chk->ctlFlushMask != 0U) ? chk->ctlFlushMask : UINT32_C(0xffffffff);
    if ((chk->ctlFlushReg & mask) != 0U) {
        return false;
    }
    if (chk->haveFrameCount && chk->curFrameCount == chk->preFrameCount) {
        const uint64_t maxWaitFrameUs = (chk->refreshHz > 0U && chk->refreshHz <= 35U)
            ? UINT64_C(40000)
            : ((chk->refreshHz == 0U || chk->refreshHz <= 70U) ? UINT64_C(22000) : UINT64_C(12000));
        if (chk->elapsedUs < maxWaitFrameUs) {
            return false;
        }
    }
    return true;
}

extern "C" uint32_t tb376fc_dp_resolve_rot_diag(bool hasBootArg, uint32_t bootArgVal) {
    return (hasBootArg && bootArgVal == TB376FC_DP_ROT_DIAG_ON)
        ? TB376FC_DP_ROT_DIAG_ON
        : TB376FC_DP_ROT_DIAG_OFF;
}

extern "C" uint32_t tb376fc_dp_resolve_ext_disp_test(bool hasBootArg, uint32_t bootArgVal) {
    return (hasBootArg && bootArgVal == TB376FC_DP_EXT_DISP_TEST_ON)
        ? TB376FC_DP_EXT_DISP_TEST_ON
        : TB376FC_DP_EXT_DISP_TEST_OFF;
}

extern "C" uint32_t tb376fc_dp_resolve_ui_identity_mask(bool hasBootArg, uint32_t bootArgVal) {
    if (!hasBootArg) {
        return TB376FC_DP_UI_IDENTITY_DEFAULT;
    }
    return bootArgVal & TB376FC_DP_UI_ID_VALID_MASK;
}

extern "C" uint32_t tb376fc_dp_ext_legacy_mfg_id(const Tb376fcDpEdidInfo *edid) {
    if (edid && edid->rawByteCount >= 10U) {
        const uint32_t rawId =
            (static_cast<uint32_t>(edid->rawBytes[8]) << 8U) |
            static_cast<uint32_t>(edid->rawBytes[9]);
        if (rawId != 0U) {
            return rawId;
        }
    }
    if (edid &&
        edid->manufacturerId[0] >= 'A' && edid->manufacturerId[0] <= 'Z' &&
        edid->manufacturerId[1] >= 'A' && edid->manufacturerId[1] <= 'Z' &&
        edid->manufacturerId[2] >= 'A' && edid->manufacturerId[2] <= 'Z') {
        const uint32_t c0 = static_cast<uint32_t>(edid->manufacturerId[0] - 'A') + 1U;
        const uint32_t c1 = static_cast<uint32_t>(edid->manufacturerId[1] - 'A') + 1U;
        const uint32_t c2 = static_cast<uint32_t>(edid->manufacturerId[2] - 'A') + 1U;
        return (c0 << 10U) | (c1 << 5U) | c2;
    }
    // Packed PNP ID for fallback "DPX": ('D'-64)<<10 | ('P'-64)<<5 | ('X'-64) = 0x1218
    return UINT32_C(0x1218);
}

extern "C" void tb376fc_dp_ext_resolve_scaling_limits(
    uint32_t uiIdMask,
    uint32_t *outMinFrac,
    uint32_t *outMaxScale) {
    const bool wide = ((uiIdMask & TB376FC_DP_UI_ID_BIT_EXT_SCALE_LIMITS) != 0U);
    if (outMinFrac) {
        *outMinFrac = wide ? UINT32_C(4) : UINT32_C(1);
    }
    if (outMaxScale) {
        *outMaxScale = wide ? UINT32_C(4) : UINT32_C(1);
    }
}

extern "C" uint32_t tb376fc_dp_resolve_sim_mode(
    bool hasBootArg,
    uint32_t bootArgVal,
    Tb376fcDpStage stage) {
    if (!hasBootArg || stage != TB376FC_DP_STAGE_EXT_DISPLAY) {
        return TB376FC_DP_SIM_OFF;
    }
    if (bootArgVal == TB376FC_DP_SIM_ON) {
        return TB376FC_DP_SIM_ON;
    }
    if (bootArgVal == TB376FC_DP_SIM_ROT_AUTO) {
        return TB376FC_DP_SIM_ROT_AUTO;
    }
    if (bootArgVal == TB376FC_DP_SIM_EXT_DESKTOP) {
        return TB376FC_DP_SIM_EXT_DESKTOP;
    }
    return TB376FC_DP_SIM_OFF;
}

extern "C" void tb376fc_dp_fill_sim_2560x1440_mode(
    Tb376fcDpEdidInfo *outEdid,
    Tb376fcDpTimingMode *outMode,
    Tb376fcDpDpuTopology *outTopo) {
    Tb376fcDpTimingMode m;
    dpZeroMem(&m, sizeof(m));
    m.timingId    = TB376FC_DP_EXT_TIMING_ID_BASE;
    m.hActive     = UINT32_C(2560);
    m.hFrontPorch = UINT32_C(48);
    m.hSyncWidth  = UINT32_C(32);
    m.hBackPorch  = UINT32_C(80);
    m.hTotal      = UINT32_C(2720);
    m.vActive     = UINT32_C(1440);
    m.vFrontPorch = UINT32_C(3);
    m.vSyncWidth  = UINT32_C(5);
    m.vBackPorch  = UINT32_C(33);
    m.vTotal      = UINT32_C(1481);
    m.pixelClkKhz = UINT32_C(241500); // CVT-RB 2560x1440@60Hz (2720x1481x59.95Hz)
    m.refreshHz   = UINT32_C(60);
    m.hSyncPos    = true;
    m.vSyncPos    = false;
    m.preferred   = true;
    if (outMode) {
        dpCopyMem(outMode, &m, sizeof(m));
    }
    if (outEdid) {
        dpZeroMem(outEdid, sizeof(*outEdid));
        outEdid->valid             = true;
        outEdid->edidVersion       = 1U;
        outEdid->edidRevision      = 4U;
        outEdid->manufacturerId[0] = 'S';
        outEdid->manufacturerId[1] = 'I';
        outEdid->manufacturerId[2] = 'M';
        outEdid->manufacturerId[3] = '\0';
        outEdid->productId         = UINT16_C(0x2560);
        outEdid->serialNumber      = UINT32_C(0x376fc001);
        outEdid->widthCm           = 60U; // 27" 16:9 QHD
        outEdid->heightCm          = 34U;
        outEdid->modeCount         = UINT32_C(1);
        dpCopyMem(&outEdid->modes[0], &m, sizeof(m));
        static const char kName[10] = "SimDP2560";
        for (uint32_t i = 0U; i < 10U; ++i) {
            outEdid->monitorName[i] = kName[i];
        }
    }
    if (outTopo) {
        (void)tb376fc_dp_dpu_plan_topology(m.hActive, m.vActive, outTopo);
    }
}

extern "C" void tb376fc_dp_fill_sim_ext_desktop_edid(
    Tb376fcDpEdidInfo *outEdid,
    Tb376fcDpTimingMode *outMode,
    Tb376fcDpDpuTopology *outTopo) {
    // Synthesize a genuine checksum-valid 256-byte EDID 1.4 + CTA-861 multi-mode DP monitor
    // (27" 60x34 cm, preferred 2560x1440@60, plus 1920x1080@60, 3840x2160@60, 1280x720@60 + LPCM audio)
    // so test-only tb376fc-dp-sim=3 exercises the real EDID parser, IODisplayEDID, chromaticity,
    // TimingElements scoring, and setDigitalOutMode switching without touching DP PHY/DPU MMIO.
    uint8_t raw[256];
    dpZeroMem(raw, sizeof(raw));
    static const uint8_t kHdr[8] = { 0x00U, 0xffU, 0xffU, 0xffU, 0xffU, 0xffU, 0xffU, 0x00U };
    dpCopyMem(raw, kHdr, 8U);
    raw[8]  = 0x4dU; // PNP ID "SIM" = ('S'-64)<<10 | ('I'-64)<<5 | ('M'-64) = 0x4d2d
    raw[9]  = 0x2dU;
    raw[10] = 0x6fU; // Product ID 0x376f
    raw[11] = 0x37U;
    raw[12] = 0x03U; // Serial 0x376fc003
    raw[13] = 0xc0U;
    raw[14] = 0x6fU;
    raw[15] = 0x37U;
    raw[16] = 12U;   // Week 12
    raw[17] = 36U;   // Year 2026
    raw[18] = 1U;    // EDID 1.4
    raw[19] = 4U;
    raw[20] = 0xa5U; // Digital, 8-bit, DisplayPort
    raw[21] = 60U;   // 60 cm wide (27" 16:9)
    raw[22] = 34U;   // 34 cm tall
    raw[23] = 120U;  // Gamma 2.2
    raw[24] = 0x02U; // RGB 4:4:4 + preferred timing in DTD 0
    static const uint8_t kSrgb[10] = { 0xeeU, 0x91U, 0xa3U, 0x54U, 0x4cU, 0x99U, 0x26U, 0x0fU, 0x50U, 0x54U };
    dpCopyMem(raw + 25U, kSrgb, 10U);
    for (uint32_t i = 38U; i < 54U; ++i) {
        raw[i] = 0x01U;
    }

    auto writeDtd = [](uint8_t *d, uint32_t pclk10, uint32_t ha, uint32_t hb, uint32_t hfp, uint32_t hsw,
                       uint32_t va, uint32_t vb, uint32_t vfp, uint32_t vsw, uint32_t wMm, uint32_t hMm, uint8_t flags) {
        d[0]  = static_cast<uint8_t>(pclk10 & 0xffU);
        d[1]  = static_cast<uint8_t>((pclk10 >> 8U) & 0xffU);
        d[2]  = static_cast<uint8_t>(ha & 0xffU);
        d[3]  = static_cast<uint8_t>(hb & 0xffU);
        d[4]  = static_cast<uint8_t>((((ha >> 8U) & 0x0fU) << 4U) | ((hb >> 8U) & 0x0fU));
        d[5]  = static_cast<uint8_t>(va & 0xffU);
        d[6]  = static_cast<uint8_t>(vb & 0xffU);
        d[7]  = static_cast<uint8_t>((((va >> 8U) & 0x0fU) << 4U) | ((vb >> 8U) & 0x0fU));
        d[8]  = static_cast<uint8_t>(hfp & 0xffU);
        d[9]  = static_cast<uint8_t>(hsw & 0xffU);
        d[10] = static_cast<uint8_t>(((vfp & 0x0fU) << 4U) | (vsw & 0x0fU));
        d[11] = static_cast<uint8_t>((((hfp >> 8U) & 0x03U) << 6U) | (((hsw >> 8U) & 0x03U) << 4U) |
                                     (((vfp >> 4U) & 0x03U) << 2U) | ((vsw >> 4U) & 0x03U));
        d[12] = static_cast<uint8_t>(wMm & 0xffU);
        d[13] = static_cast<uint8_t>(hMm & 0xffU);
        d[14] = static_cast<uint8_t>((((wMm >> 8U) & 0x0fU) << 4U) | ((hMm >> 8U) & 0x0fU));
        d[17] = flags;
    };
    // DTD 0 (preferred): 2560x1440@60Hz CVT-RB (241.50 MHz)
    writeDtd(raw + 54U, 24150U, 2560U, 160U, 48U, 32U, 1440U, 41U, 3U, 5U, 600U, 340U, 0x1aU);
    // DTD 1: 1920x1080@60Hz CEA-861 (148.50 MHz)
    writeDtd(raw + 72U, 14850U, 1920U, 280U, 88U, 44U, 1080U, 45U, 4U, 5U, 600U, 340U, 0x1eU);
    // Descriptor 2: Monitor Name "SimDPExt"
    static const uint8_t kNameDesc[18] = {
        0x00U, 0x00U, 0x00U, 0xfcU, 0x00U,
        'S', 'i', 'm', 'D', 'P', 'E', 'x', 't', 0x0aU, ' ', ' ', ' ', ' '
    };
    dpCopyMem(raw + 90U, kNameDesc, 18U);
    raw[108 + 3] = 0x10U; // Dummy descriptor
    raw[126] = 1U;        // 1 CTA-861 extension block

    // CTA-861 Extension block (Block 1): VIC 97 (3840x2160@60), VIC 16 (1920x1080@60), VIC 4 (1280x720@60), LPCM 48kHz
    uint8_t *ext = raw + 128U;
    ext[0] = 0x02U; // CTA-861 tag
    ext[1] = 0x03U; // Rev 3
    ext[2] = 16U;   // DTD offset
    ext[3] = 0x40U; // Basic audio supported
    // Video Data Block (tag 2, len 3): VIC 97, VIC 16, VIC 4
    ext[4] = static_cast<uint8_t>((2U << 5U) | 3U);
    ext[5] = 97U;
    ext[6] = 16U;
    ext[7] = 4U;
    // Audio Data Block (tag 1, len 3): LPCM 2ch 48kHz 16/24-bit
    ext[8]  = static_cast<uint8_t>((1U << 5U) | 3U);
    ext[9]  = 0x09U; // fmt=1 (LPCM), 2ch (1+1)
    ext[10] = 0x07U; // 32/44.1/48 kHz
    ext[11] = 0x05U; // 16/24-bit
    // Speaker Allocation Data Block (tag 4, len 3): FL/FR
    ext[12] = static_cast<uint8_t>((4U << 5U) | 3U);
    ext[13] = 0x01U;
    ext[14] = 0x00U;
    ext[15] = 0x00U;

    for (uint32_t blk = 0U; blk < 2U; ++blk) {
        uint32_t sum = 0U;
        for (uint32_t i = 0U; i < 127U; ++i) {
            sum += raw[(blk * 128U) + i];
        }
        raw[(blk * 128U) + 127U] = static_cast<uint8_t>((0x100U - (sum & 0xffU)) & 0xffU);
    }

    if (outEdid) {
        if (tb376fc_dp_edid_parse(raw, sizeof(raw), outEdid) != TB376FC_DP_OK || outEdid->modeCount == 0U) {
            tb376fc_dp_fill_sim_2560x1440_mode(outEdid, outMode, outTopo);
            return;
        }
        if (outMode) {
            dpCopyMem(outMode, &outEdid->modes[0], sizeof(outEdid->modes[0]));
        }
        if (outTopo) {
            (void)tb376fc_dp_dpu_plan_topology(outEdid->modes[0].hActive, outEdid->modes[0].vActive, outTopo);
        }
        return;
    }
    tb376fc_dp_fill_sim_2560x1440_mode(nullptr, outMode, outTopo);
}

extern "C" void tb376fc_dp_ext_classify_composition(
    const Tb376fcDpSurfaceSnapshot *extSnap,
    const Tb376fcDpSurfaceSnapshot *fb0Snap,
    Tb376fcDpExtCompVerdict *outVerdict) {
    if (!outVerdict) {
        return;
    }
    dpZeroMem(outVerdict, sizeof(*outVerdict));
    if (!extSnap || extSnap->surfaceKey == 0ULL || extSnap->width == 0U || extSnap->height == 0U) {
        outVerdict->modeKind = TB376FC_DP_EXT_COMP_NONE;
        return;
    }
    const uint64_t fb0Key = fb0Snap ? fb0Snap->surfaceKey : 0ULL;
    const uint32_t fb0W   = fb0Snap ? fb0Snap->width : 0U;
    const uint32_t fb0H   = fb0Snap ? fb0Snap->height : 0U;
    const uint32_t fb0Crc = fb0Snap ? fb0Snap->crc32 : 0U;

    const bool distinctSurf = (extSnap->surfaceKey != fb0Key);
    const bool distinctGeom = (fb0W > 0U && fb0H > 0U) &&
                              ((extSnap->width != fb0W) || (extSnap->height != fb0H));
    const bool fullCanvas   = (extSnap->dispW > 0U && extSnap->dispH > 0U) &&
                              (extSnap->dstX == 0U && extSnap->dstY == 0U &&
                               extSnap->dstW == extSnap->dispW && extSnap->dstH == extSnap->dispH);
    const bool distinctPx   = (extSnap->crc32 != 0U && fb0Crc != 0U && extSnap->crc32 != fb0Crc);

    outVerdict->distinctSurface  = distinctSurf;
    outVerdict->distinctGeometry = distinctGeom;
    outVerdict->fullCanvasExt    = fullCanvas;
    outVerdict->distinctPixels   = distinctPx;
    if (!distinctSurf) {
        outVerdict->modeKind = TB376FC_DP_EXT_COMP_NONE;
    } else if (fullCanvas && (distinctGeom || distinctPx || extSnap->nonBlack > 0U)) {
        outVerdict->modeKind = TB376FC_DP_EXT_COMP_EXTENDED_FULL;
    } else {
        outVerdict->modeKind = TB376FC_DP_EXT_COMP_MIRROR_PILLARBOX;
    }
}

extern "C" uint32_t tb376fc_dp_crc32_update_word(uint32_t crc, uint32_t word) {
    uint32_t c = crc ^ word;
    for (uint32_t bit = 0U; bit < 32U; ++bit) {
        const uint32_t mask = static_cast<uint32_t>(0U - (c & 1U));
        c = (c >> 1U) ^ (UINT32_C(0xedb88320) & mask);
    }
    return c;
}

extern "C" bool tb376fc_dp_sample_grid_offset(
    uint32_t strideBytes,
    uint32_t width,
    uint32_t height,
    uint32_t idx,
    uint64_t *outOff) {
    if (!outOff || idx >= TB376FC_DP_SAMPLE_GRID_N || width == 0U || height == 0U ||
        strideBytes < (width * 4U)) {
        return false;
    }
    const uint32_t gy = idx / TB376FC_DP_SAMPLE_GRID_DIM;
    const uint32_t gx = idx % TB376FC_DP_SAMPLE_GRID_DIM;
    const uint32_t py = static_cast<uint32_t>((static_cast<uint64_t>(gy * 2U + 1U) * static_cast<uint64_t>(height)) /
                                              (TB376FC_DP_SAMPLE_GRID_DIM * 2U));
    const uint32_t px = static_cast<uint32_t>((static_cast<uint64_t>(gx * 2U + 1U) * static_cast<uint64_t>(width)) /
                                              (TB376FC_DP_SAMPLE_GRID_DIM * 2U));
    if (px >= width || py >= height) {
        return false;
    }
    *outOff = static_cast<uint64_t>(py) * static_cast<uint64_t>(strideBytes) + static_cast<uint64_t>(px) * 4ULL;
    return true;
}

extern "C" void tb376fc_dp_sample_bgra_hash(
    const uint8_t *base,
    uint64_t byteLen,
    uint32_t strideBytes,
    uint32_t width,
    uint32_t height,
    Tb376fcDpSampleHash *out) {
    if (!out) {
        return;
    }
    dpZeroMem(out, sizeof(*out));
    if (!base || byteLen < 4ULL || width == 0U || height == 0U || strideBytes < (width * 4U)) {
        return;
    }
    uint32_t crc = UINT32_C(0xffffffff);
    uint32_t nonBlack = 0U;
    for (uint32_t i = 0U; i < TB376FC_DP_SAMPLE_GRID_N; ++i) {
        uint64_t off = 0ULL;
        if (!tb376fc_dp_sample_grid_offset(strideBytes, width, height, i, &off) || (off + 4ULL) > byteLen) {
            continue;
        }
        const uint32_t px = static_cast<uint32_t>(base[off]) |
                            (static_cast<uint32_t>(base[off + 1ULL]) << 8U) |
                            (static_cast<uint32_t>(base[off + 2ULL]) << 16U) |
                            (static_cast<uint32_t>(base[off + 3ULL]) << 24U);
        if (i == 0U) {
            out->firstPixel = px;
        }
        if (i == 36U) {
            out->centerPixel = px;
        }
        if ((px & UINT32_C(0x00ffffff)) != 0U) {
            nonBlack += 1U;
        }
        crc = tb376fc_dp_crc32_update_word(crc, px);
    }
    out->crc32    = ~crc;
    out->nonBlack = nonBlack;
}

// ============================================================================
// 10.6. External DP S2Idle Sleep/Wake Pure Core (Host & Kernel Shared)
//       Handles: (1) sleep with monitor attached, (2) wake with monitor attached
//       gated on panel_powered && MDP_CLK != XO, (3) hot-unplug during sleep
//       (both GLINK hpd=0 & delayed fast DPCD NACK), (4) hot-plug during sleep,
//       and (5) duplicate/out-of-order requestPowerChange(0/1) serialization.
// ============================================================================
extern "C" bool tb376fc_dp_pm_resolve_enabled(bool hasArg, uint32_t rawArg, Tb376fcDpStage stage) {
    if (stage == TB376FC_DP_STAGE_OFF) {
        return false;
    }
    if (hasArg) {
        return rawArg != 0U;
    }
    return stage == TB376FC_DP_STAGE_EXT_DISPLAY;
}

extern "C" void tb376fc_dp_pm_init(Tb376fcDpPmContext *pm, bool enabled) {
    if (!pm) {
        return;
    }
    dpZeroMem(pm, sizeof(*pm));
    pm->state          = TB376FC_DP_PM_DISCONNECTED;
    pm->pmEnabled      = enabled;
    pm->extPowerWanted = true;
}

extern "C" void tb376fc_dp_pm_note_attach(
    Tb376fcDpPmContext *pm,
    const Tb376fcDpAltModeEvent *evt,
    bool panelPowered) {
    if (!pm || !evt) {
        return;
    }
    dpCopyMem(&pm->cachedAttachEvt, evt, sizeof(pm->cachedAttachEvt));
    if (pm->pmEnabled && !panelPowered) {
        pm->deferredPlugPending = true;
        pm->deferredPlugCount += 1U;
        pm->state = TB376FC_DP_PM_DISCONNECTED;
        return;
    }
    pm->deferredPlugPending = false;
    pm->extPowerWanted      = true;
    pm->state               = TB376FC_DP_PM_ACTIVE;
}

extern "C" bool tb376fc_dp_pm_note_disconnect(Tb376fcDpPmContext *pm, bool *outWasSuspended) {
    if (outWasSuspended) {
        *outWasSuspended = false;
    }
    if (!pm) {
        return false;
    }
    const bool wasSusp = (pm->state == TB376FC_DP_PM_SUSPENDED_ATTACHED ||
                          pm->state == TB376FC_DP_PM_SLEEPING ||
                          pm->state == TB376FC_DP_PM_WAKING);
    pm->deferredPlugPending = false;
    dpZeroMem(&pm->cachedAttachEvt, sizeof(pm->cachedAttachEvt));
    if (wasSusp) {
        pm->state = TB376FC_DP_PM_SUSPENDED_UNPLUGGED;
        pm->sleepUnplugCount += 1U;
        if (outWasSuspended) {
            *outWasSuspended = true;
        }
        return true;
    }
    pm->state = TB376FC_DP_PM_DISCONNECTED;
    return false;
}

extern "C" void tb376fc_dp_pm_set_ext_power(Tb376fcDpPmContext *pm, bool wantOn) {
    if (!pm) {
        return;
    }
    pm->extPowerWanted = wantOn;
}

extern "C" bool tb376fc_dp_modes_equal(
    const Tb376fcDpTimingMode *a,
    const Tb376fcDpTimingMode *b) {
    if (!a || !b) {
        return a == b;
    }
    return (a->hActive == b->hActive) &&
           (a->hFrontPorch == b->hFrontPorch) &&
           (a->hSyncWidth == b->hSyncWidth) &&
           (a->hBackPorch == b->hBackPorch) &&
           (a->hTotal == b->hTotal) &&
           (a->vActive == b->vActive) &&
           (a->vFrontPorch == b->vFrontPorch) &&
           (a->vSyncWidth == b->vSyncWidth) &&
           (a->vBackPorch == b->vBackPorch) &&
           (a->vTotal == b->vTotal) &&
           (a->pixelClkKhz == b->pixelClkKhz) &&
           (a->refreshHz == b->refreshHz) &&
           (a->hSyncPos == b->hSyncPos) &&
           (a->vSyncPos == b->vSyncPos);
}

extern "C" Tb376fcDpLinkRecfgDecision tb376fc_dp_plan_link_reconfig(
    bool simModeEnabled,
    bool ctrlActive,
    bool evtBusy,
    bool linkTrained,
    bool pmEnabled,
    Tb376fcDpPmState pmState,
    bool hasLinkLock) {
    if (simModeEnabled) {
        return TB376FC_DP_LINK_RECFG_SIM_OK;
    }
    if (!ctrlActive || evtBusy || !linkTrained || !hasLinkLock) {
        return TB376FC_DP_LINK_RECFG_NOT_READY;
    }
    if (pmEnabled && pmState != TB376FC_DP_PM_ACTIVE) {
        return TB376FC_DP_LINK_RECFG_NOT_READY;
    }
    return TB376FC_DP_LINK_RECFG_RUN_HW;
}

extern "C" void tb376fc_dp_plan_irq_hpd_post(
    int hpdRc,
    bool ctrlActive,
    bool linkTrained,
    bool modeChanged,
    uint32_t dpAudioMode,
    Tb376fcDpIrqHpdPostPlan *outPlan) {
    if (!outPlan) {
        return;
    }
    dpZeroMem(outPlan, sizeof(*outPlan));
    const bool audioEnabled = (dpAudioMode >= TB376FC_DP_AUD_MODE_EDID);
    if (hpdRc == TB376FC_DP_OK && ctrlActive && linkTrained) {
        // Skip disruptive onHotplugConnect() DPU12/CB2 teardown unless activeMode actually changed!
        outPlan->needExtReconnect = modeChanged;
        outPlan->resumeDpAudio    = audioEnabled;
        return;
    }
    // On IRQ_HPD error, NEVER leave DP audio stranded suspended: resume if link remained trained,
    // otherwise disconnect DP audio cleanly.
    if (ctrlActive && linkTrained) {
        outPlan->resumeDpAudio = audioEnabled;
    } else if (audioEnabled) {
        outPlan->disconnectDpAudio = true;
    }
}

extern "C" bool tb376fc_dp_pm_resume_needs_mode_resync(
    const Tb376fcDpTimingMode *preSleepMode,
    const Tb376fcDpTimingMode *postResumeMode) {
    if (!preSleepMode || !postResumeMode) {
        return false;
    }
    if (postResumeMode->hActive == 0U || postResumeMode->vActive == 0U) {
        return false;
    }
    return !tb376fc_dp_modes_equal(preSleepMode, postResumeMode);
}

extern "C" bool tb376fc_dp_pm_should_read_mdp_clk(
    bool panelPowered,
    uint32_t s2idleState) {
    return panelPowered && (s2idleState == 0U);
}

extern "C" bool tb376fc_dp_pm_is_mdp_clk_awake(const Tb376fcDpMmioOps *mmio) {
    if (!mmio || !mmio->read32) {
        return false;
    }
    uint32_t cfg = 0U;
    if (dpSafeRead32(mmio, TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_MDP_CLK_SRC_OFF, &cfg, true) != TB376FC_DP_OK) {
        return false;
    }
    return (cfg != 0U && cfg != UINT32_C(0xffffffff) && cfg != TB376FC_DP_DISPCC_MDP_CLK_SRC_XO);
}

extern "C" Tb376fcDpPmAction tb376fc_dp_pm_plan_next(
    const Tb376fcDpPmContext *pm,
    bool panelPowered,
    uint32_t s2idleState,
    bool mdpClkAwake) {
    if (!pm || !pm->pmEnabled) {
        return TB376FC_DP_PM_ACT_NONE;
    }
    if (pm->state == TB376FC_DP_PM_SUSPENDED_UNPLUGGED) {
        return TB376FC_DP_PM_ACT_DISCONNECT_CLEANUP;
    }
    if (pm->state == TB376FC_DP_PM_DISCONNECTED &&
        pm->deferredPlugPending && panelPowered && s2idleState == 0U && mdpClkAwake) {
        return TB376FC_DP_PM_ACT_DEFERRED_CONNECT;
    }
    if (pm->state == TB376FC_DP_PM_ACTIVE &&
        (!pm->extPowerWanted || !panelPowered || s2idleState >= 2U)) {
        return TB376FC_DP_PM_ACT_SUSPEND;
    }
    if (pm->state == TB376FC_DP_PM_SUSPENDED_ATTACHED &&
        pm->extPowerWanted && panelPowered && s2idleState == 0U && mdpClkAwake) {
        return TB376FC_DP_PM_ACT_RESUME;
    }
    return TB376FC_DP_PM_ACT_NONE;
}

extern "C" uint32_t tb376fc_dp_pm_worker_wait_ms(
    Tb376fcDpPmState state,
    bool panelPowered,
    bool deferredPlugPending) {
    if (state == TB376FC_DP_PM_ACTIVE) {
        return 50U;
    }
    // True 0 Hz S2Idle park whenever internal panel is off in DISCONNECTED or SUSPENDED_ATTACHED
    // (including deferredPlugPending): woken immediately by tb376fc_dp_pm_notify_display_power()
    // or hotplug plug/unplug events via dpWakePmWorker().
    if (!panelPowered &&
        (state == TB376FC_DP_PM_DISCONNECTED ||
         state == TB376FC_DP_PM_SUSPENDED_ATTACHED)) {
        return TB376FC_DP_PM_WAIT_INDEFINITE;
    }
    if (state == TB376FC_DP_PM_SUSPENDED_ATTACHED ||
        state == TB376FC_DP_PM_SUSPENDED_UNPLUGGED) {
        return 500U;
    }
    if (state == TB376FC_DP_PM_DISCONNECTED && deferredPlugPending) {
        return 500U;
    }
    return 2000U;
}

extern "C" int tb376fc_dp_pm_probe_sink_fast(
    const Tb376fcDpMmioOps *mmio,
    uint8_t *outDpcdRev) {
    if (outDpcdRev) {
        *outDpcdRev = 0U;
    }
    if (!mmio || !mmio->read32 || !mmio->write32) {
        return TB376FC_DP_ERR_ARG;
    }
    int lastRc = TB376FC_DP_ERR_AUX_TIMEOUT;
    for (uint32_t attempt = 0U; attempt < 3U; ++attempt) {
        const uint8_t d0 = 0x01U;
        (void)tb376fc_dp_aux_write_dpcd(mmio, TB376FC_DPCD_SET_POWER, &d0, 1U);
        doUdelay(mmio, 500U);
        uint8_t rev = 0U;
        lastRc = tb376fc_dp_aux_read_dpcd(mmio, TB376FC_DPCD_REV, &rev, 1U);
        if (lastRc == TB376FC_DP_OK && rev >= 0x10U && rev != 0xffU) {
            if (outDpcdRev) {
                *outDpcdRev = rev;
            }
            return TB376FC_DP_OK;
        }
        doUdelay(mmio, 1000U);
    }
    return (lastRc == TB376FC_DP_OK) ? TB376FC_DP_ERR_AUX_NACK : lastRc;
}

extern "C" int tb376fc_dp_pm_suspend_hardware(
    Tb376fcDpController *ctrl,
    Tb376fcDpPmContext *pm,
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpI2cOps *i2c) {
    if (!ctrl || !pm || !mmio || !i2c) {
        return TB376FC_DP_ERR_ARG;
    }
    if (pm->state == TB376FC_DP_PM_SUSPENDED_ATTACHED) {
        return TB376FC_DP_OK;
    }
    if (!ctrl->active) {
        pm->state = TB376FC_DP_PM_DISCONNECTED;
        return TB376FC_DP_OK;
    }

    pm->state = TB376FC_DP_PM_SLEEPING;
    dpStepLog(TB376FC_DP_STEP_PM_SUSPEND, false, 0, ctrl->dpuActive ? 1U : 0U, ctrl->linkTrained ? 1U : 0U);

    // Stock msm_drm.ko suspend sequence (strictly disjoint from internal DSI & shared rails!):
    //   1. DPU CTL_1/INTF_0 quiesce
    //   2. DP Audio disable
    //   3. TPG disable
    //   4. PUSH_IDLE + wait IDLE_PATTERN_SENT -> DP_P0 DTO/widebus/stream clear -> PIXEL0 off
    //   5. MAINLINK_CTRL[1:0]=0, STATE_CTRL=0 -> LINK_INTF & LINK clocks off -> 4nm PLL PD (0x02)
    //   6. Best-effort DPCD SET_POWER=D3 (0x02) BEFORE AUX off
    //   7. AUX_CTRL[0]=0 -> AUX clocks off -> WCD939x SBU [6:5]=0 (preserving [4:3] D+/D-!)
    if (ctrl->dpuActive) {
        (void)tb376fc_dp_dpu_quiesce(mmio, &ctrl->dpuTopo);
        ctrl->dpuActive = false;
    }
    if (ctrl->audioActive) {
        (void)tb376fc_dp_audio_disable(mmio);
        ctrl->audioActive = false;
    }
    if (ctrl->tpgActive) {
        (void)tb376fc_dp_tpg_disable(mmio);
        ctrl->tpgActive = false;
    }
    if (ctrl->linkTrained) {
        const uint64_t link = TB376FC_DP_LINK_PA;
        const uint64_t p0   = TB376FC_DP_P0_PA;
        const uint64_t ahb  = TB376FC_DP_AHB_PA;
        (void)dpSafeWrite32(mmio, link + TB376FC_DP_LINK_STATE_CTRL, TB376FC_DP_LINK_STATE_PUSH_IDLE, true);
        doDsb(mmio);
        if (mmio->read32) {
            for (uint32_t w = 0U; w < 100U; ++w) {
                uint32_t intr2 = 0U, rdy = 0U;
                (void)dpSafeRead32(mmio, ahb + TB376FC_DP_AHB_INTR_STATUS2, &intr2, true);
                (void)dpSafeRead32(mmio, link + TB376FC_DP_LINK_MAINLINK_READY, &rdy, true);
                if ((intr2 & TB376FC_DP_AHB_INTR2_IDLE_SENT) != 0U) {
                    (void)dpSafeWrite32(mmio, ahb + TB376FC_DP_AHB_INTR_STATUS2,
                                        TB376FC_DP_AHB_INTR2_IDLE_ACK, true);
                    break;
                }
                if ((rdy & TB376FC_DP_LINK_READY_VIDEO_BIT) == 0U) {
                    break;
                }
                doUdelay(mmio, 100U);
            }
        }
        uint32_t p0IntfCfg = 0U, p0Stream = 0U;
        (void)dpSafeRead32(mmio, p0 + TB376FC_DP_P0_INTF_CONFIG, &p0IntfCfg, true);
        (void)dpSafeRead32(mmio, p0 + TB376FC_DP_P0_STREAM_CTRL, &p0Stream, true);
        (void)dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_DSC_DTO_CTRL, TB376FC_DP_P0_DSC_DTO_ACK_BIT, true);
        (void)dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_INTF_CONFIG,
                            p0IntfCfg & ~TB376FC_DP_P0_INTF_DATABUS_WIDEN, true);
        (void)dpSafeWrite32(mmio, p0 + TB376FC_DP_P0_STREAM_CTRL, p0Stream & ~UINT32_C(0x101), true);
        doDsb(mmio);

        (void)tb376fc_dp_disable_pixel_clocks(mmio);

        uint32_t mlCtrl = 0U;
        (void)dpSafeRead32(mmio, link + TB376FC_DP_LINK_MAINLINK_CTRL, &mlCtrl, true);
        (void)dpSafeWrite32(mmio, link + TB376FC_DP_LINK_MAINLINK_CTRL, mlCtrl & ~UINT32_C(0x3), true);
        (void)dpSafeWrite32(mmio, link + TB376FC_DP_LINK_STATE_CTRL, UINT32_C(0x00), true);
        doDsb(mmio);

        (void)tb376fc_dp_disable_link_clocks(mmio);
        (void)tb376fc_dp_pll_4nm_disable(mmio);
        ctrl->linkTrained = false;
    }

    // Best-effort single DPCD SET_POWER=D3 (0x02) while AUX is still enabled
    {
        const uint8_t d3 = 0x02U;
        (void)tb376fc_dp_aux_write_dpcd(mmio, TB376FC_DPCD_SET_POWER, &d3, 1U);
    }

    uint32_t auxCtrl = 0U;
    (void)dpSafeRead32(mmio, TB376FC_DP_AUX_PA + TB376FC_DP_AUX_CTRL, &auxCtrl, true);
    (void)dpSafeWrite32(mmio, TB376FC_DP_AUX_PA + TB376FC_DP_AUX_CTRL,
                        auxCtrl & ~TB376FC_DP_AUX_CTRL_ENABLE, true);
    doDsb(mmio);
    (void)tb376fc_dp_disable_aux_clocks(mmio);

    uint8_t st07 = 0U;
    (void)tb376fc_dp_wcd_usbss_set_orientation(i2c, TB376FC_OTG_CC_NONE, false, &st07);

    ctrl->active = false;
    pm->state    = TB376FC_DP_PM_SUSPENDED_ATTACHED;
    pm->suspendCount += 1U;
    dpStepLog(TB376FC_DP_STEP_PM_SUSPEND, true, TB376FC_DP_OK, st07, pm->suspendCount);
    return TB376FC_DP_OK;
}

extern "C" int tb376fc_dp_pm_resume_hardware(
    Tb376fcDpController *ctrl,
    Tb376fcDpPmContext *pm,
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpI2cOps *i2c,
    const Tb376fcDpRpmhOps *rpmh,
    uint64_t fbIova,
    uint32_t fbStride,
    bool *outUnpluggedDuringSleep) {
    if (outUnpluggedDuringSleep) {
        *outUnpluggedDuringSleep = false;
    }
    if (!ctrl || !pm || !mmio || !i2c || !rpmh) {
        return TB376FC_DP_ERR_ARG;
    }
    if (pm->state != TB376FC_DP_PM_SUSPENDED_ATTACHED) {
        return TB376FC_DP_ERR_STATE;
    }
    const Tb376fcDpAltModeEvent *evt = &pm->cachedAttachEvt;
    if (!evt->hpdHigh || evt->pinAssignment == 0U || evt->polarity == TB376FC_OTG_CC_NONE) {
        ctrl->active               = false;
        ctrl->extDisplayHotplugged = false;
        ctrl->polarity             = TB376FC_OTG_CC_NONE;
        ctrl->pinAssignment        = 0U;
        pm->state                  = TB376FC_DP_PM_DISCONNECTED;
        pm->sleepUnplugCount += 1U;
        if (outUnpluggedDuringSleep) {
            *outUnpluggedDuringSleep = true;
        }
        return TB376FC_DP_OK;
    }

    pm->state = TB376FC_DP_PM_WAKING;
    dpStepLog(TB376FC_DP_STEP_PM_RESUME, false, 0, static_cast<uint32_t>(evt->polarity), ctrl->maxHostLanes);

    auto cleanupOnAbsentOrFail = [&](bool unplugged) {
        uint32_t auxCtrl = 0U;
        (void)dpSafeRead32(mmio, TB376FC_DP_AUX_PA + TB376FC_DP_AUX_CTRL, &auxCtrl, true);
        (void)dpSafeWrite32(mmio, TB376FC_DP_AUX_PA + TB376FC_DP_AUX_CTRL,
                            auxCtrl & ~TB376FC_DP_AUX_CTRL_ENABLE, true);
        doDsb(mmio);
        (void)tb376fc_dp_disable_aux_clocks(mmio);
        uint8_t st07 = 0U;
        (void)tb376fc_dp_wcd_usbss_set_orientation(i2c, TB376FC_OTG_CC_NONE, false, &st07);
        ctrl->active               = false;
        ctrl->linkTrained          = false;
        ctrl->dpuActive            = false;
        ctrl->tpgActive            = false;
        ctrl->audioActive          = false;
        ctrl->extDisplayHotplugged = false;
        ctrl->polarity             = TB376FC_OTG_CC_NONE;
        ctrl->pinAssignment        = 0U;
        ctrl->activeIova           = 0ULL;
        pm->state                  = TB376FC_DP_PM_DISCONNECTED;
        if (unplugged) {
            pm->sleepUnplugCount += 1U;
        } else {
            pm->resumeFailCount += 1U;
        }
        if (outUnpluggedDuringSleep) {
            *outUnpluggedDuringSleep = true;
        }
    };

    int rc = TB376FC_DP_OK;
    if (!rpmh->voteVrm || !tb376fc_dp_is_valid_rpmh_vote(TB376FC_DP_RPMH_VRM_LDOB7_ADDR, 1800U, true)) {
        rc = TB376FC_DP_ERR_FORBIDDEN_RAIL;
    } else if (rpmh->voteVrm(rpmh->ctx, TB376FC_DP_RPMH_VRM_LDOB7_ADDR, 1800U,
                             true, TB376FC_DP_RPMH_VRM_MODE_HPM) != 0) {
        rc = TB376FC_DP_ERR_MMIO;
    }
    if (rc != TB376FC_DP_OK) {
        cleanupOnAbsentOrFail(false);
        dpStepLog(TB376FC_DP_STEP_PM_RESUME, true, rc, 1U, 0U);
        return rc;
    }
    doUdelay(mmio, 1000U);

    uint8_t wcdSt07 = 0U;
    rc = tb376fc_dp_enable_aux_clocks(mmio, !evt->multiFunc);
    if (rc == TB376FC_DP_OK) {
        rc = tb376fc_dp_wcd_usbss_set_orientation(i2c, evt->polarity, true, &wcdSt07);
    }
    if (rc == TB376FC_DP_OK) {
        rc = tb376fc_dp_qmp_usb_reset(mmio, evt->polarity, evt->multiFunc);
    }
    if (rc == TB376FC_DP_OK) {
        rc = tb376fc_dp_phy_v420_aux_setup(mmio, evt->polarity, ctrl->maxHostLanes, evt->multiFunc);
    }
    if (rc == TB376FC_DP_OK) {
        rc = tb376fc_dp_aux_init(mmio);
    }
    if (rc != TB376FC_DP_OK) {
        cleanupOnAbsentOrFail(false);
        dpStepLog(TB376FC_DP_STEP_PM_RESUME, true, rc, 2U, wcdSt07);
        return rc;
    }

    // Fast bounded sink presence check (catches hot-unplug during sleep even if OTG 10s poll didn't run yet!)
    uint8_t probeRev = 0U;
    rc = tb376fc_dp_pm_probe_sink_fast(mmio, &probeRev);
    if (rc != TB376FC_DP_OK) {
        cleanupOnAbsentOrFail(true);
        dpStepLog(TB376FC_DP_STEP_PM_RESUME, true, TB376FC_DP_OK, 0xdeadU, pm->sleepUnplugCount);
        return TB376FC_DP_OK;
    }

    // Sink is present & awake in D0: refresh DPCD caps, retrain link, restore clocks/MSA/DPU/SEND_VIDEO!
    dpZeroMem(ctrl->dpcd, sizeof(ctrl->dpcd));
    rc = tb376fc_dp_aux_read_dpcd(mmio, TB376FC_DPCD_REV, ctrl->dpcd, 16U);
    if (rc == TB376FC_DP_OK && (ctrl->dpcd[TB376FC_DPCD_TRAINING_AUX_RD_INT] & 0x80U) != 0U) {
        uint8_t extDpcd[16];
        dpZeroMem(extDpcd, sizeof(extDpcd));
        if (tb376fc_dp_aux_read_dpcd(mmio, TB376FC_DPCD_EXT_CAP_REV, extDpcd, 16U) == TB376FC_DP_OK &&
            extDpcd[0] >= 0x10U && extDpcd[1] >= TB376FC_DP_RATE_RBR_CODE && (extDpcd[2] & 0x1fU) >= 1U) {
            dpCopyMem(ctrl->dpcd, extDpcd, 16U);
        }
    }
    if (rc != TB376FC_DP_OK) {
        cleanupOnAbsentOrFail(true);
        dpStepLog(TB376FC_DP_STEP_PM_RESUME, true, TB376FC_DP_OK, 0xdeaeU, pm->sleepUnplugCount);
        return TB376FC_DP_OK;
    }

    if (ctrl->stage == TB376FC_DP_STAGE_AUX_EDID) {
        ctrl->active = true;
        pm->state    = TB376FC_DP_PM_ACTIVE;
        pm->resumeCount += 1U;
        dpStepLog(TB376FC_DP_STEP_PM_RESUME, true, TB376FC_DP_OK, probeRev, pm->resumeCount);
        return TB376FC_DP_OK;
    }

    rc = tb376fc_dp_link_train_with_dpcd(mmio, ctrl->dpcd, ctrl->maxHostLanes, &ctrl->pllCfg, &ctrl->trainRes);
    if (rc != TB376FC_DP_OK) {
        (void)tb376fc_dp_disable_link_clocks(mmio);
        (void)tb376fc_dp_pll_4nm_disable(mmio);
        cleanupOnAbsentOrFail(false);
        dpStepLog(TB376FC_DP_STEP_PM_RESUME, true, rc, 3U, 0U);
        return rc;
    }
    ctrl->linkTrained = true;

    // Preserve active mode if it fits re-trained link, else re-select cleanly from cached EDID
    if (ctrl->activeMode.hActive == 0U ||
        !tb376fc_dp_mode_fits_link_ex(&ctrl->activeMode, ctrl->trainRes.trainedRateKhz,
                                      ctrl->trainRes.trainedLanes, 8U, ctrl->pllCfg.sscEnabled)) {
        const uint32_t widthCap = (ctrl->stage == TB376FC_DP_STAGE_TPG_DPU && fbIova == 0ULL) ? 1920U : 5120U;
        rc = tb376fc_dp_select_best_mode_ex(&ctrl->edid, ctrl->trainRes.trainedRateKhz,
                                            ctrl->trainRes.trainedLanes, widthCap,
                                            ctrl->pllCfg.sscEnabled, ctrl->maxRefreshHz, &ctrl->activeMode);
        if (rc != TB376FC_DP_OK) {
            (void)tb376fc_dp_disable_link_clocks(mmio);
            (void)tb376fc_dp_pll_4nm_disable(mmio);
            cleanupOnAbsentOrFail(false);
            dpStepLog(TB376FC_DP_STEP_PM_RESUME, true, rc, 4U, 0U);
            return rc;
        }
        (void)tb376fc_dp_dpu_plan_topology_for_mode(&ctrl->activeMode, &ctrl->dpuTopo);
    }

    Tb376fcDpPixelMnd mnd;
    dpZeroMem(&mnd, sizeof(mnd));
    rc = tb376fc_dp_enable_pixel_clocks(mmio, &ctrl->pllCfg, ctrl->activeMode.pixelClkKhz, &mnd);
    if (rc == TB376FC_DP_OK) {
        rc = tb376fc_dp_program_msa_rate(
            mmio, &ctrl->activeMode, ctrl->trainRes.trainedRateKhz, ctrl->trainRes.trainedLanes, 8U,
            (ctrl->dpcd[TB376FC_DPCD_MAX_LANE_COUNT] & 0x80U) != 0U);
    }
    if (rc == TB376FC_DP_OK) {
        if (fbIova != 0ULL && fbStride >= (ctrl->activeMode.hActive * 4U)) {
            rc = tb376fc_dp_dpu_configure_pipeline(mmio, &ctrl->activeMode, fbIova, fbStride, &ctrl->dpuTopo);
            if (rc == TB376FC_DP_OK) {
                ctrl->dpuActive  = true;
                ctrl->activeIova = fbIova;
            }
        } else {
            rc = tb376fc_dp_tpg_enable(mmio, &ctrl->activeMode);
            if (rc == TB376FC_DP_OK) {
                ctrl->tpgActive = true;
            }
        }
    }
    if (rc == TB376FC_DP_OK) {
        rc = tb376fc_dp_send_video(mmio);
    }
    if (rc != TB376FC_DP_OK) {
        if (ctrl->dpuActive) {
            (void)tb376fc_dp_dpu_quiesce(mmio, &ctrl->dpuTopo);
            ctrl->dpuActive = false;
        }
        if (ctrl->tpgActive) {
            (void)tb376fc_dp_tpg_disable(mmio);
            ctrl->tpgActive = false;
        }
        (void)tb376fc_dp_disable_pixel_clocks(mmio);
        (void)tb376fc_dp_disable_link_clocks(mmio);
        (void)tb376fc_dp_pll_4nm_disable(mmio);
        cleanupOnAbsentOrFail(false);
        dpStepLog(TB376FC_DP_STEP_PM_RESUME, true, rc, 5U, 0U);
        return rc;
    }

    if (ctrl->audioOptIn &&
        (ctrl->audioForceNoEdid || ctrl->edid.basicAudioSupported || ctrl->edid.lpcmSupported)) {
        dpZeroMem(&ctrl->activeAudio, sizeof(ctrl->activeAudio));
        ctrl->activeAudio.format        = TB376FC_DP_AUDIO_FMT_LPCM;
        ctrl->activeAudio.sampleRateHz  = 48000U;
        ctrl->activeAudio.channels      = 2U;
        ctrl->activeAudio.bitsPerSample =
            (ctrl->edid.audioBitDepthMask != 0U && (ctrl->edid.audioBitDepthMask & 0x04U) == 0U)
                ? 16U
                : 24U;
        ctrl->activeAudio.speakerAlloc  = 0x00U;
        if (tb376fc_dp_audio_configure(mmio, &ctrl->activeAudio, &ctrl->activeMode,
                                       ctrl->trainRes.trainedRateKhz, ctrl->trainRes.trainedLanes,
                                       &ctrl->audioTiming) == TB376FC_DP_OK) {
            ctrl->audioActive = true;
        }
    }

    ctrl->active = true;
    pm->state    = TB376FC_DP_PM_ACTIVE;
    pm->resumeCount += 1U;
    dpStepLog(TB376FC_DP_STEP_PM_RESUME, true, TB376FC_DP_OK,
              ctrl->trainRes.trainedRateKhz, pm->resumeCount);
    return TB376FC_DP_OK;
}

// ============================================================================
// 11. XNU Kernel Runtime (Fail-Closed tb376fc-dp=0 = 100% INERT, __DATA << 2 KiB)
// ============================================================================
#if !defined(TB376FC_DP_HOST_TEST)

class Tb376fcExternalDisplay;

namespace {

constexpr uint32_t kDpMaxMmioWindows      = 28U;
constexpr uint64_t kDpDmaPhysMask         = UINT64_C(0x0000000ffffff000);

struct XnuDpMmioWin {
    IODeviceMemory *mem;
    IOMemoryMap    *map;
    uint64_t        phys;
    uint64_t        bytes;
    uintptr_t       virt;
};

struct XnuDpRuntime {
    XnuDpMmioWin              wins[kDpMaxMmioWindows];
    uint32_t                  winCount;
    bool                      dtAttached;
    bool                      evtBusy;        // Hardware-link MMIO busy (cleared BEFORE extNotifyHotplug!)
    bool                      postNotifyBusy; // Post-notify extSync/DP-audio/VFS serialization & stop fence
    bool                      linkRetraining;
    Tb376fcDpController       ctrl;
    Tb376fcDpPmContext        pm;
    IOLock                   *pmWakeLock;
    IOLock                   *linkMmioLock;
    uint32_t                  pmWakeToken;
    uint32_t                  pmThreadActive;
    uint32_t                  pmThreadExited;
    uint32_t                  dpAudioMode;
    IOService                *extNub;
    IORegistryEntry          *dtParent;
    Tb376fcExternalDisplay   *extDisp;
    IOBufferMemoryDescriptor *fbDesc;
    uint64_t                  fbIova;
    uint32_t                  fbStride;
    bool                      simModeEnabled;
    bool                      simRotAuto;
    uint32_t                  simModeVal;
    bool                      rotDiagEnabled;
    uint32_t                  simThreadActive;
    uint32_t                  simThreadExited;
    uint32_t                  extActive;
};

// Tiny file-scope POD control state only (mutable TU __DATA << 2 KiB!)
IOLock       *gDpLock             = nullptr;
uint32_t      gDpLockState        = 0U;
uint32_t      gDpStarted          = 0U;
XnuDpRuntime *gDpRt               = nullptr;
uint32_t      gDpStopping         = 0U;
uint32_t      gDpTraceWrites      = 0U;
uint32_t      gDpBootTraceBytes   = 0U;
uint32_t      gDpTraceIoBusy      = 0U;
uint32_t      gDpPrevThreadActive = 0U;
uint32_t      gDpPrevThreadExited = 0U;
uint32_t      gDpExtActive        = 0U;

constexpr const char *kDpTraceFilePath = "/private/var/tb376fc_dp_trace.log";

// Leaf serialization for trace file read/truncate/append (STRICTLY UNLOCKED wrt gDpLock / gOtgLock!).
bool dpAcquireTraceIo() {
    for (uint32_t ms = 0U; ms < 2000U; ++ms) {
        uint32_t expected = 0U;
        if (__atomic_compare_exchange_n(&gDpTraceIoBusy, &expected, 1U, false,
                                        __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
            return true;
        }
        IOSleep(1U);
    }
    return false;
}

void dpReleaseTraceIo() {
    __atomic_store_n(&gDpTraceIoBusy, 0U, __ATOMIC_RELEASE);
}

// Reboot-proof persistent step tracer (STRICTLY UNLOCKED — NEVER called under any spinlock or IOLock!).
// Active ONLY when tb376fc-dp >= 1 OR (allowWhenDpOff && tb376fc-otg-host=1), bounded <= 96 lines/boot,
// commits APFS checkpoint superblock (VFS_SYNC) + UFS NAND SYNCHRONIZE CACHE(10) on every breadcrumb so
// instant SoC PS_HOLD HARD_RESET cannot roll APFS back; 100% inert (0 VFS ops) when dp=0 && otg-host=0.
void dpPersistTraceLine(const char *line, size_t len, bool allowWhenDpOff = false) {
    if (!line || len == 0U) {
        return;
    }
    if (!allowWhenDpOff && __atomic_load_n(&tb376fc_dp_stage, __ATOMIC_ACQUIRE) == 0U) {
        return;
    }
    if (__atomic_load_n(&gDpTraceWrites, __ATOMIC_ACQUIRE) >= TB376FC_DP_TRACE_MAX_LINES) {
        return;
    }

    char buf[184];
    size_t copyLen = len;
    if (copyLen > static_cast<size_t>(TB376FC_DP_TRACE_LINE_MAX - 1U)) {
        copyLen = static_cast<size_t>(TB376FC_DP_TRACE_LINE_MAX - 1U);
    }
    dpCopyMem(buf, line, copyLen);
    if (copyLen == 0U || buf[copyLen - 1U] != '\n') {
        buf[copyLen++] = '\n';
    }
    buf[copyLen] = '\0';

    vfs_context_t ctx = vfs_context_kernel();
    if (!ctx) {
        return;
    }
    if (!dpAcquireTraceIo()) {
        return;
    }
    vnode_t vp = nullptr;
    const int openErr = vnode_open(
        kDpTraceFilePath,
        O_CREAT | FWRITE | O_APPEND | O_NOFOLLOW,
        0644,
        0,
        &vp,
        ctx);
    if (openErr != 0 || !vp) {
        dpReleaseTraceIo();
        return;
    }
    mount_t mp = vnode_mount(vp);
    if (!mp || (vfs_flags(mp) & static_cast<uint64_t>(MNT_RDONLY)) != 0ULL) {
        (void)vnode_close(vp, FWRITE, ctx);
        dpReleaseTraceIo();
        return;
    }
    uint32_t cur = __atomic_load_n(&gDpTraceWrites, __ATOMIC_ACQUIRE);
    for (;;) {
        if (cur >= TB376FC_DP_TRACE_MAX_LINES) {
            (void)vnode_close(vp, FWRITE, ctx);
            dpReleaseTraceIo();
            return;
        }
        if (__atomic_compare_exchange_n(&gDpTraceWrites, &cur, cur + 1U, false,
                                        __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            break;
        }
    }
    int resid = static_cast<int>(copyLen);
    const int wrErr = vn_rdwr(
        UIO_WRITE,
        vp,
        reinterpret_cast<caddr_t>(buf),
        static_cast<int>(copyLen),
        0,
        UIO_SYSSPACE,
        IO_NOAUTH | IO_SYNC | IO_APPEND,
        vfs_context_ucred(ctx),
        &resid,
        vfs_context_proc(ctx));
    if (wrErr == 0 && resid >= 0 && static_cast<size_t>(resid) <= copyLen) {
        const uint32_t written = static_cast<uint32_t>(copyLen - static_cast<size_t>(resid));
        __atomic_fetch_add(&gDpBootTraceBytes, written, __ATOMIC_ACQ_REL);
    }
    (void)VNOP_FSYNC(vp, MNT_WAIT, ctx);
    (void)vnode_close(vp, FWRITE, ctx);
    // Match proven Tb376fcP0PersistCanary.c durability barrier:
    // commit APFS checkpoint superblock AND issue uncoalesced UFS SYNCHRONIZE CACHE(10) to NAND!
    (void)VFS_SYNC(mp, MNT_WAIT, ctx);
    (void)tb376fc_ufs_data_force_sync();
    dpReleaseTraceIo();
}

void dpPersistStepBreadcrumb(Tb376fcDpStepId step, bool exitPhase, int rc, uint32_t a2, uint32_t a3) {
    if (__atomic_load_n(&tb376fc_dp_stage, __ATOMIC_ACQUIRE) == 0U) {
        return;
    }
    char line[184];
    const size_t n = tb376fc_dp_format_step_trace(line, sizeof(line), step, exitPhase, rc, a2, a3);
    if (n > 0U) {
        dpPersistTraceLine(line, n);
    }
}

void dpPersistEvtBreadcrumb(const Tb376fcDpAltModeEvent *evt) {
    if (!evt || __atomic_load_n(&tb376fc_dp_stage, __ATOMIC_ACQUIRE) == 0U) {
        return;
    }
    char line[184];
    const size_t n = tb376fc_dp_format_evt_trace(line, sizeof(line), evt);
    if (n > 0U) {
        dpPersistTraceLine(line, n);
    }
}

void dpPersistEvtDoneBreadcrumb(uint32_t seq, int rc, uint32_t rateKhz, uint32_t lanes) {
    if (__atomic_load_n(&tb376fc_dp_stage, __ATOMIC_ACQUIRE) == 0U) {
        return;
    }
    char line[184];
    line[0] = '\0';
    DpStrBuf b = { line, sizeof(line), 0U };
    b.putStr("EVT_END seq=");
    b.putU32(seq);
    b.putStr(" rc=");
    b.putI32(rc);
    b.putStr(" rate=");
    b.putU32(rateKhz);
    b.putStr(" lanes=");
    b.putU32(lanes);
    b.putCh('\n');
    if (b.len > 0U) {
        dpPersistTraceLine(line, b.len);
    }
}

void dpPrevTraceThread(void *, wait_result_t) {
    // Wait at least 20 s (so USB-DBG is streaming) AND until /private/var is mounted RW (up to 90 s),
    // in 50 ms stop-aware slices so tb376fc_dp_altmode_stop() exits promptly.
    vfs_context_t ctx = vfs_context_kernel();
    bool varMountedRw = false;
    for (uint32_t ms = 0U; ms < 90000U; ms += 50U) {
        if (__atomic_load_n(&gDpStopping, __ATOMIC_ACQUIRE) != 0U) {
            __atomic_store_n(&gDpPrevThreadExited, 1U, __ATOMIC_RELEASE);
            thread_terminate(current_thread());
            return;
        }
        if (ms >= 20000U && (ms % 250U) == 0U) {
            if (ctx) {
                vnode_t varVp = nullptr;
                if (vnode_lookup("/private/var", 0, &varVp, ctx) == 0 && varVp) {
                    mount_t varMp = vnode_mount(varVp);
                    if (varMp && (vfs_flags(varMp) & static_cast<uint64_t>(MNT_RDONLY)) == 0ULL) {
                        varMountedRw = true;
                    }
                    (void)vnode_put(varVp);
                }
            }
            if (varMountedRw) {
                break;
            }
        }
        IOSleep(50U);
    }

    if (__atomic_load_n(&gDpStopping, __ATOMIC_ACQUIRE) == 0U) {
        constexpr size_t kReadCap = 8192U;
        int openErr = -1;
        uint64_t fileSize = 0ULL;
        size_t bytesRead = 0U;
        size_t prevBytes = 0U;
        size_t retainOff = 0U;
        size_t retainBytes = 0U;
        char *raw = static_cast<char *>(IOMallocData(kReadCap));

        // Serialize read + rotate/truncate under leaf gDpTraceIoBusy so early-boot breadcrumbs
        // (e.g. UCSI_CHG seq=1/2 written before t=20s) are preserved cleanly while prior-boot
        // traces are ALWAYS rotated out and can never accumulate unbounded across reboots!
        if (ctx && raw && dpAcquireTraceIo()) {
            vnode_t vp = nullptr;
            int openFlags = FREAD | FWRITE;
            openErr = vnode_open(kDpTraceFilePath, openFlags | O_NOFOLLOW, 0, 0, &vp, ctx);
            if (openErr != 0) {
                openFlags = FREAD;
                openErr = vnode_open(kDpTraceFilePath, openFlags | O_NOFOLLOW, 0, 0, &vp, ctx);
            }
            if (openErr == 0 && vp) {
                struct vnode_attr ga;
                dpZeroMem(&ga, sizeof(ga));
                VATTR_INIT(&ga);
                VATTR_WANTED(&ga, va_data_size);
                if (vnode_getattr(vp, &ga, ctx) == 0 && VATTR_IS_SUPPORTED(&ga, va_data_size)) {
                    fileSize = ga.va_data_size;
                }
                const uint64_t readOff = (fileSize > static_cast<uint64_t>(kReadCap))
                    ? (fileSize - static_cast<uint64_t>(kReadCap)) : 0ULL;
                int resid = static_cast<int>(kReadCap);
                const int rdErr = vn_rdwr(
                    UIO_READ,
                    vp,
                    reinterpret_cast<caddr_t>(raw),
                    static_cast<int>(kReadCap),
                    static_cast<off_t>(readOff),
                    UIO_SYSSPACE,
                    IO_NOAUTH,
                    vfs_context_ucred(ctx),
                    &resid,
                    vfs_context_proc(ctx));
                if (rdErr == 0 && resid >= 0 && static_cast<size_t>(resid) <= kReadCap) {
                    bytesRead = kReadCap - static_cast<size_t>(resid);
                }

                const uint32_t bootWritten = __atomic_load_n(&gDpBootTraceBytes, __ATOMIC_ACQUIRE);
                tb376fc_dp_trace_compute_tail_retain(
                    raw, bytesRead, static_cast<size_t>(bootWritten), kReadCap / 2U,
                    &prevBytes, &retainOff, &retainBytes);

                // Always rotate old-boot bytes out once read (truncate to 0 + rewrite ONLY retained
                // current-boot tail + fsync + VFS_SYNC + UFS force sync!).
                mount_t tMp = vnode_mount(vp);
                if ((openFlags & FWRITE) != 0 && bytesRead > 0U && tMp &&
                    (vfs_flags(tMp) & static_cast<uint64_t>(MNT_RDONLY)) == 0ULL) {
                    struct vnode_attr sa;
                    dpZeroMem(&sa, sizeof(sa));
                    VATTR_INIT(&sa);
                    VATTR_SET(&sa, va_data_size, 0);
                    if (vnode_setattr(vp, &sa, ctx) == 0) {
                        if (retainBytes > 0U) {
                            int wrResid = static_cast<int>(retainBytes);
                            (void)vn_rdwr(
                                UIO_WRITE,
                                vp,
                                reinterpret_cast<caddr_t>(raw + retainOff),
                                static_cast<int>(retainBytes),
                                0,
                                UIO_SYSSPACE,
                                IO_NOAUTH | IO_SYNC,
                                vfs_context_ucred(ctx),
                                &wrResid,
                                vfs_context_proc(ctx));
                        }
                        __atomic_store_n(&gDpBootTraceBytes, static_cast<uint32_t>(retainBytes), __ATOMIC_RELEASE);
                        (void)VNOP_FSYNC(vp, MNT_WAIT, ctx);
                        (void)vnode_close(vp, openFlags, ctx);
                        vp = nullptr;
                        (void)VFS_SYNC(tMp, MNT_WAIT, ctx);
                        (void)tb376fc_ufs_data_force_sync();
                    }
                }
                if (vp) {
                    (void)vnode_close(vp, openFlags, ctx);
                }
            }
            dpReleaseTraceIo();
        }

        // ALWAYS emit one compact status line even if file is absent/empty so thread execution is unambiguous!
        IOLog("[tb376fc-dp-prev] stat err=%d total=%u prev=%u kept=%u\n",
              openErr,
              static_cast<unsigned>(fileSize),
              static_cast<unsigned>(prevBytes),
              static_cast<unsigned>(retainBytes));

        if (raw && prevBytes > 0U) {
            char lineBuf[180];
            size_t pos = 0U;
            while (pos < prevBytes) {
                size_t lLen = 0U;
                while (pos < prevBytes && raw[pos] != '\n') {
                    const char ch = raw[pos++];
                    if (ch != '\r' && lLen < 175U) {
                        lineBuf[lLen++] = (ch >= 0x20 && ch <= 0x7e) ? ch : '?';
                    }
                }
                if (pos < prevBytes && raw[pos] == '\n') {
                    pos += 1U;
                }
                if (lLen > 0U) {
                    lineBuf[lLen] = '\0';
                    IOLog("[tb376fc-dp-prev] %s\n", lineBuf);
                }
            }
        }
        if (raw) {
            IOFreeData(raw, kReadCap);
        }
    }

    __atomic_store_n(&gDpPrevThreadExited, 1U, __ATOMIC_RELEASE);
    thread_terminate(current_thread());
}

IOLock *ensureDpLock() {
    for (;;) {
        const uint32_t st = __atomic_load_n(&gDpLockState, __ATOMIC_ACQUIRE);
        if (st == 2U) {
            return gDpLock;
        }
        if (st == 0U) {
            uint32_t expected = 0U;
            if (__atomic_compare_exchange_n(&gDpLockState, &expected, 1U, false,
                                            __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
                IOLock *lk = IOLockAlloc();
                if (!lk) {
                    __atomic_store_n(&gDpLockState, 0U, __ATOMIC_RELEASE);
                    return nullptr;
                }
                gDpLock = lk;
                __atomic_store_n(&gDpLockState, 2U, __ATOMIC_RELEASE);
                return lk;
            }
        }
        IOSleep(1U);
    }
}

bool dpMapWinEx(XnuDpRuntime *rt, uint64_t pa, uint64_t bytes, bool usb3Concurrent) {
    if (!rt || rt->winCount >= kDpMaxMmioWindows || bytes == 0ULL || pa > UINT64_MAX - bytes) {
        return false;
    }
    if (tb376fc_dp_is_forbidden_pa(pa, bytes, usb3Concurrent)) {
        __atomic_fetch_add(&tb376fc_dp_forbidden_rejects, 1U, __ATOMIC_RELAXED);
        return false;
    }
    // Explicitly 4 KiB page-align IODeviceMemory::withRange while keeping w->phys/w->bytes
    // strictly clamped to the exact whitelisted sub-range (so adjacent forbidden registers on
    // the same 4 KiB page, e.g., USB30_PRIM_BCR 0x00139000, remain unfindable by dpFindMmioVa!).
    const uint64_t pageBase = pa & ~UINT64_C(0xfff);
    const uint64_t pageOff  = pa - pageBase;
    const uint64_t pageEnd  = (pa + bytes + UINT64_C(0xfff)) & ~UINT64_C(0xfff);
    const uint64_t pageLen  = pageEnd - pageBase;
    if (pageLen == 0ULL || pageOff + bytes > pageLen) {
        return false;
    }

    XnuDpMmioWin *w = &rt->wins[rt->winCount];
    dpZeroMem(w, sizeof(*w));
    w->mem = IODeviceMemory::withRange(
        static_cast<IOPhysicalAddress>(pageBase),
        static_cast<IOPhysicalLength>(pageLen));
    if (!w->mem) {
        return false;
    }
    w->map = w->mem->map(kIOMapAnywhere | kIOMapInhibitCache);
    if (!w->map || !w->map->getVirtualAddress() || w->map->getLength() < pageLen) {
        OSSafeReleaseNULL(w->map);
        OSSafeReleaseNULL(w->mem);
        return false;
    }
    w->phys  = pa;
    w->bytes = bytes;
    w->virt  = static_cast<uintptr_t>(w->map->getVirtualAddress()) + static_cast<uintptr_t>(pageOff);
    rt->winCount += 1U;
    return true;
}

bool dpMapWin(XnuDpRuntime *rt, uint64_t pa, uint64_t bytes) {
    return dpMapWinEx(rt, pa, bytes, true);
}

void dpUnmapAllWins(XnuDpRuntime *rt) {
    if (!rt) {
        return;
    }
    for (uint32_t i = 0U; i < rt->winCount; ++i) {
        rt->wins[i].virt  = 0U;
        rt->wins[i].phys  = 0ULL;
        rt->wins[i].bytes = 0ULL;
        OSSafeReleaseNULL(rt->wins[i].map);
        OSSafeReleaseNULL(rt->wins[i].mem);
    }
    rt->winCount = 0U;
}

bool dpFindMmioVa(const XnuDpRuntime *rt, uint64_t pa, uintptr_t *outVa) {
    if (!rt || !outVa || (pa & 3ULL) != 0ULL) {
        return false;
    }
    for (uint32_t i = 0U; i < rt->winCount; ++i) {
        const XnuDpMmioWin *w = &rt->wins[i];
        if (w->virt != 0U && pa >= w->phys && (pa - w->phys) <= (w->bytes - 4ULL)) {
            *outVa = w->virt + static_cast<uintptr_t>(pa - w->phys);
            return true;
        }
    }
    return false;
}

int xnuDpRead32(void *raw, uint64_t pa, uint32_t *outVal) {
    const XnuDpRuntime *rt = static_cast<const XnuDpRuntime *>(raw);
    uintptr_t va = 0U;
    if (!outVal || !dpFindMmioVa(rt, pa, &va)) {
        return -1;
    }
    const uint32_t v = *reinterpret_cast<volatile const uint32_t *>(va);
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb ld" ::: "memory");
#endif
    *outVal = v;
    return 0;
}

int xnuDpWrite32(void *raw, uint64_t pa, uint32_t val) {
    const XnuDpRuntime *rt = static_cast<const XnuDpRuntime *>(raw);
    uintptr_t va = 0U;
    if (!dpFindMmioVa(rt, pa, &va)) {
        return -1;
    }
    *reinterpret_cast<volatile uint32_t *>(va) = val;
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
    return 0;
}

void xnuDpDsb(void *) {
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

void xnuDpUdelay(void *, uint32_t usec) {
    if (usec > 0U) {
        IODelay(usec);
    }
}

// XPU-safe Open-Drain TLMM GPIO 60 (SDA) / GPIO 61 (SCL) bit-bang I2C backend for WCD939x (0x0e).
// Avoids 0x00a8c000 GENI SE3 FIFO MMIO completely (SE3 is GSI/GPI-locked on TB376FC SM8735P!).
int xnuDpGpioI2cReadReg8(void *raw, uint8_t slaveAddr, uint8_t reg, uint8_t *outVal) {
    const Tb376fcDpMmioOps *mmio = static_cast<const Tb376fcDpMmioOps *>(raw);
    return (tb376fc_dp_gpio_i2c_read_reg8(mmio, slaveAddr, reg, outVal) == TB376FC_DP_OK) ? 0 : -1;
}

int xnuDpGpioI2cWriteReg8(void *raw, uint8_t slaveAddr, uint8_t reg, uint8_t val) {
    const Tb376fcDpMmioOps *mmio = static_cast<const Tb376fcDpMmioOps *>(raw);
    return (tb376fc_dp_gpio_i2c_write_reg8(mmio, slaveAddr, reg, val) == TB376FC_DP_OK) ? 0 : -1;
}

// Oryon-safe SM8735P Apps RSC DRV2 (0x17a20000) Active TCS VRM sender (delegates to tested pure-C core!)
int xnuDpRpmhVoteVrm(void *raw, uint32_t vrmAddr, uint32_t voltageMv, bool enable, uint32_t mode) {
    const Tb376fcDpMmioOps *mmio = static_cast<const Tb376fcDpMmioOps *>(raw);
    return (tb376fc_dp_rpmh_vote_vrm_mmio(mmio, vrmAddr, voltageMv, enable, mode) == TB376FC_DP_OK) ? 0 : -1;
}

bool dpMapRequiredWindowsLocked(XnuDpRuntime *rt, Tb376fcDpStage stage) {
    // Map ONLY DP-owned & disjoint windows (strictly excluding USB30_BCR 0x139000,
    // QUSB2_BCR 0x112000, USB2_CLKREF 0x1fbf004, CTL_0, VIG_0/1, INTF_1/2, DSC_0/1, TLMM XPU gap!).
    // GCC_USB3_DP_BCR (0x00150008) is mapped with usb3Concurrent=false strictly for cold-boot
    // 1 -> 0 deassert when UEFI left BLK_ARES=1 (0 writes when already 0; NEVER writes 1!).
    // TCSR_USB3_CLKREF (0x01fbf010) is clamped to 0x04 B matching running.dts tcsrcc@1fbf000 <0x1fbf000 0x14>.
    bool ok = dpMapWin(rt, TB376FC_DP_AHB_PA, TB376FC_DP_CTRL_SPAN_SIZE) &&
              dpMapWin(rt, TB376FC_DP_QMP_COM_PA, TB376FC_DP_QMP_WRAPPER_SIZE) &&
              dpMapWin(rt, TB376FC_DP_DISPCC_BASE_PA, TB376FC_DP_DISPCC_SIZE) &&
              dpMapWin(rt, TB376FC_DP_GCC_USB30_GDSC_PA, UINT64_C(0x08)) &&
              dpMapWin(rt, TB376FC_DP_GCC_CFG_NOC_USB3_PA, UINT64_C(0x04)) &&
              dpMapWin(rt, TB376FC_DP_GCC_USB3_PHY_BCR_PA, UINT64_C(0x04)) &&
              dpMapWinEx(rt, TB376FC_DP_GCC_USB3_DP_BCR_PA, UINT64_C(0x04), false) &&
              dpMapWin(rt, TB376FC_DP_GCC_USB3_PHY_GDSC_PA, UINT64_C(0x10)) &&
              dpMapWin(rt, TB376FC_DP_GCC_APCS_VOTE1_PA, UINT64_C(0x1c)) &&
              dpMapWin(rt, TB376FC_DP_GCC_QUP1_S3_CBCR_PA, UINT64_C(0x40)) &&
              dpMapWin(rt, TB376FC_DP_GCC_QUP1_M_AHB_CBCR_PA, UINT64_C(0x20)) &&
              dpMapWin(rt, TB376FC_DP_GCC_USB3_PHY_AUX_PA, UINT64_C(0x20)) &&
              dpMapWin(rt, TB376FC_DP_TCSR_USB3_CLKREF_PA, UINT64_C(0x04)) &&
              dpMapWin(rt, TB376FC_DP_RPMH_DRV2_PA, TB376FC_DP_RPMH_DRV2_SIZE) &&
              dpMapWin(rt, TB376FC_DP_TLMM_GPIO60_PA, UINT64_C(0x10)) &&
              dpMapWin(rt, TB376FC_DP_TLMM_GPIO61_PA, UINT64_C(0x10));
    if (!ok) {
        return false;
    }
    if (stage >= TB376FC_DP_STAGE_TPG_DPU) {
        // Strictly disjoint DPU11 secondary pipeline blocks mapped from 0x0ae00000
        ok = dpMapWin(rt, TB376FC_DP_DPU_CTL1_PA, TB376FC_DP_DPU_CTL1_SIZE) &&
             dpMapWin(rt, TB376FC_DP_DPU_DMA0_PA, TB376FC_DP_DPU_DMA0_SIZE + TB376FC_DP_DPU_DMA1_SIZE) &&
             dpMapWin(rt, TB376FC_DP_DPU_INTF0_PA, TB376FC_DP_DPU_INTF0_SIZE) &&
             dpMapWin(rt, TB376FC_DP_DPU_LM2_PA, TB376FC_DP_DPU_LM2_SIZE + TB376FC_DP_DPU_LM3_SIZE) &&
             dpMapWin(rt, TB376FC_DP_DPU_MERGE3D1_PA, TB376FC_DP_DPU_MERGE3D1_SIZE) &&
             dpMapWin(rt, TB376FC_DP_DPU_PP2_PA, TB376FC_DP_DPU_PP2_SIZE + TB376FC_DP_DPU_PP3_SIZE);
    }
    return ok;
}

void dpTryMapOptionalPhase2FbLocked(XnuDpRuntime *rt) {
    if (!rt || rt->fbDesc || rt->ctrl.stage < TB376FC_DP_STAGE_TPG_DPU) {
        return;
    }
    // Try allocating a 1920x1080 BGRA8888 test framebuffer and mapping into CB2 slot 0 via weak tb376fc_dpu_cb2_map_ext!
    constexpr uint32_t kW = 1920U;
    constexpr uint32_t kH = 1080U;
    constexpr uint32_t kStride = kW * 4U;
    constexpr size_t   kBytes  = static_cast<size_t>(kStride) * static_cast<size_t>(kH);
    constexpr uint32_t kPages  = static_cast<uint32_t>((kBytes + 4095U) / 4096U);

    // Probe weak hook first with 0 pages? No, allocate page table list dynamically via IOMallocData!
    uint64_t *pageList = static_cast<uint64_t *>(IOMallocData(static_cast<size_t>(kPages) * sizeof(uint64_t)));
    if (!pageList) {
        return;
    }
    const IOOptionBits opts =
        static_cast<IOOptionBits>(kIODirectionInOut) |
        static_cast<IOOptionBits>(kIOMemoryMapperNone) |
        static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous);
    IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, opts, static_cast<mach_vm_size_t>(kBytes), kDpDmaPhysMask);
    if (!desc) {
        IOFreeData(pageList, static_cast<size_t>(kPages) * sizeof(uint64_t));
        return;
    }
    if (desc->prepare() != kIOReturnSuccess) {
        desc->release();
        IOFreeData(pageList, static_cast<size_t>(kPages) * sizeof(uint64_t));
        return;
    }
    IOByteCount segLen = 0U;
    const addr64_t phys = desc->getPhysicalSegment(0U, &segLen, kIOMemoryMapperNone);
    volatile uint32_t *virt = static_cast<volatile uint32_t *>(desc->getBytesNoCopy());
    if (!virt || segLen < kBytes || tb376fc_dp_is_forbidden_pa(static_cast<uint64_t>(phys), kBytes, true)) {
        (void)desc->complete();
        desc->release();
        IOFreeData(pageList, static_cast<size_t>(kPages) * sizeof(uint64_t));
        return;
    }
    for (uint32_t i = 0U; i < kPages; ++i) {
        pageList[i] = static_cast<uint64_t>(phys) + (static_cast<uint64_t>(i) * 4096ULL);
    }
    uint64_t slot0Iova = 0ULL;
    const int mapRc = (tb376fc_dp_cb2_slot_iova(0U, &slot0Iova) == TB376FC_DP_OK)
        ? tb376fc_dpu_cb2_map_ext(0U, pageList, kPages)
        : TB376FC_DP_ERR_CB2_BOUNDS;
    IOFreeData(pageList, static_cast<size_t>(kPages) * sizeof(uint64_t));

    if (mapRc != 0) {
        // Weak hook absent (standalone build) or CB2 busy -> release cleanly & fall back to DP TPG
        (void)desc->complete();
        desc->release();
        return;
    }
    tb376fc_dp_fill_colorbar_bgra8888(virt, kW, kH, kW);
    rt->fbDesc   = desc;
    rt->fbIova   = slot0Iova;
    rt->fbStride = kStride;
}

void dpFillMmioOps(void *rtRaw, Tb376fcDpMmioOps *out) {
    if (!out) {
        return;
    }
    dpZeroMem(out, sizeof(*out));
    out->ctx     = rtRaw;
    out->read32  = xnuDpRead32;
    out->write32 = xnuDpWrite32;
    out->dsb     = xnuDpDsb;
    out->udelay  = xnuDpUdelay;
}

int xnuDpExtCb2MapSlot(void *, uint32_t slot, const uint64_t *pages, uint32_t pageCount) {
    return tb376fc_dpu_cb2_map_ext(slot, pages, pageCount);
}

bool dpReadPanelPowered() {
    if (&tb376fc_display_panel_powered == nullptr) {
        return true;
    }
    return __atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0U;
}

uint32_t dpReadS2IdleState() {
    if (&tb376fc_s2idle_current_state == nullptr) {
        return 0U;
    }
    return __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE);
}

void dpSyncPmGlobalsLocked(const Tb376fcDpPmContext *pm) {
    if (!pm) {
        return;
    }
    __atomic_store_n(&tb376fc_dp_pm_state, static_cast<uint32_t>(pm->state), __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_dp_pm_suspends, pm->suspendCount, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_dp_pm_resumes, pm->resumeCount, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_dp_pm_sleep_unplugs, pm->sleepUnplugCount, __ATOMIC_RELEASE);
}

// Leaf wakeup helper: pmWakeLock is strictly below gDpLock in lock hierarchy.
void dpWakePmWorker(XnuDpRuntime *rt) {
    if (!rt || !rt->pmWakeLock) {
        return;
    }
    IOLockLock(rt->pmWakeLock);
    rt->pmWakeToken += 1U;
    IOLockWakeup(rt->pmWakeLock, &rt->pmWakeToken, false);
    IOLockUnlock(rt->pmWakeLock);
}

// Non-blocking power-change notification from Tb376fcExternalDisplay::requestPowerChange() (IOWorkLoop).
// Returns true iff wantOn && PM is enabled and DP hardware is not yet ACTIVE (caller keeps vsync paused
// until dpPmWorkerThread finishes link retrain and calls onPmResumeReady()).
bool dpNotifyExtPowerAsync(void *rtRaw, bool wantOn) {
    XnuDpRuntime *rt = static_cast<XnuDpRuntime *>(rtRaw);
    IOLock *lk = gDpLock;
    if (!rt || !lk) {
        return false;
    }
    bool deferVsync = false;
    bool wakeOtg = false;
    IOLockLock(lk);
    if (gDpRt == rt && !rt->simModeEnabled) {
        tb376fc_dp_pm_set_ext_power(&rt->pm, wantOn);
        if (rt->pm.pmEnabled) {
            if (wantOn && rt->pm.state != TB376FC_DP_PM_ACTIVE) {
                deferVsync = true;
                wakeOtg    = true;
            }
            dpWakePmWorker(rt);
        }
    }
    IOLockUnlock(lk);
    if (wakeOtg) {
        tb376fc_usb_otg_notify_wake();
    }
    return deferVsync;
}

// Non-blocking link bandwidth check for external display mode switches (IOWorkLoop -> gDpLock).
bool dpCanFitModeOnLink(void *rtRaw, const Tb376fcDpTimingMode *mode) {
    if (!mode) {
        return false;
    }
    XnuDpRuntime *rt = static_cast<XnuDpRuntime *>(rtRaw);
    IOLock *lk = gDpLock;
    if (!rt || !lk) {
        return true;
    }
    bool fits = true;
    IOLockLock(lk);
    if (gDpRt == rt && !rt->simModeEnabled && rt->ctrl.linkTrained &&
        rt->ctrl.trainRes.trainedRateKhz > 0U && rt->ctrl.trainRes.trainedLanes > 0U) {
        fits = tb376fc_dp_mode_fits_link_ex(
            mode, rt->ctrl.trainRes.trainedRateKhz, rt->ctrl.trainRes.trainedLanes,
            8U, rt->ctrl.pllCfg.sscEnabled);
        if (fits && rt->ctrl.maxRefreshHz >= TB376FC_DP_MAX_HZ_MIN &&
            mode->refreshHz > rt->ctrl.maxRefreshHz) {
            fits = false;
        }
    }
    IOLockUnlock(lk);
    return fits;
}

void dpReadLinkCaps(
    void *rtRaw,
    uint32_t *outRateKhz,
    uint8_t *outLanes,
    bool *outFilterLink,
    bool *outSscEnabled,
    uint32_t *outMaxRefreshHz) {
    if (outRateKhz)      *outRateKhz      = 0U;
    if (outLanes)        *outLanes        = 0U;
    if (outFilterLink)   *outFilterLink   = false;
    if (outSscEnabled)   *outSscEnabled   = false;
    if (outMaxRefreshHz) *outMaxRefreshHz = TB376FC_DP_MAX_HZ_LEGACY_DEFAULT;
    XnuDpRuntime *rt = static_cast<XnuDpRuntime *>(rtRaw);
    IOLock *lk = gDpLock;
    if (!rt || !lk) {
        return;
    }
    IOLockLock(lk);
    if (gDpRt == rt) {
        if (outMaxRefreshHz) *outMaxRefreshHz = rt->ctrl.maxRefreshHz;
        if (!rt->simModeEnabled && rt->ctrl.linkTrained &&
            rt->ctrl.trainRes.trainedRateKhz > 0U && rt->ctrl.trainRes.trainedLanes > 0U) {
            if (outRateKhz)    *outRateKhz    = rt->ctrl.trainRes.trainedRateKhz;
            if (outLanes)      *outLanes      = rt->ctrl.trainRes.trainedLanes;
            if (outFilterLink) *outFilterLink = true;
            if (outSscEnabled) *outSscEnabled = rt->ctrl.pllCfg.sscEnabled;
        }
    }
    IOLockUnlock(lk);
}

void dpUpdateExtNubMode(void *rtRaw, uint32_t w, uint32_t h, uint32_t hz, uint32_t dpi) {
    XnuDpRuntime *rt = static_cast<XnuDpRuntime *>(rtRaw);
    IOLock *lk = gDpLock;
    if (!rt || !lk) {
        return;
    }
    IOLockLock(lk);
    if (gDpRt == rt && rt->extNub) {
        if (dpi > 0U) {
            OSData *dpiData = OSData::withBytes(&dpi, sizeof(dpi));
            if (dpiData) {
                rt->extNub->setProperty("dot-pitch", dpiData);
                dpiData->release();
            }
        }
        rt->extNub->setProperty("DPActiveWidth", static_cast<uint64_t>(w), 32U);
        rt->extNub->setProperty("DPActiveHeight", static_cast<uint64_t>(h), 32U);
        rt->extNub->setProperty("DPActiveHz", static_cast<uint64_t>(hz), 32U);
    }
    IOLockUnlock(lk);
}

// Synchronize DP pixel clocks, DP_LINK MSA/TU, DP audio, and cached ctrl.activeMode on mode switch.
// Strict lock hierarchy: IOWorkLoop -> gDpLock -> linkMmioLock (never waits on evtBusy!).
// Never returns OK or overwrites activeMode when hardware link reconfig is skipped!
int dpReconfigureLinkForMode(void *rtRaw, const Tb376fcDpTimingMode *newMode, bool keepIdleForDpu) {
    if (!newMode) {
        return TB376FC_DP_ERR_ARG;
    }
    XnuDpRuntime *rt = static_cast<XnuDpRuntime *>(rtRaw);
    IOLock *lk = gDpLock;
    if (!rt || !lk) {
        return TB376FC_DP_ERR_NOT_READY;
    }
    int rc = TB376FC_DP_ERR_NOT_READY;
    IOLockLock(lk);
    if (gDpRt == rt) {
        const Tb376fcDpLinkRecfgDecision dec = tb376fc_dp_plan_link_reconfig(
            rt->simModeEnabled,
            rt->ctrl.active,
            rt->evtBusy,
            rt->ctrl.linkTrained,
            rt->pm.pmEnabled,
            rt->pm.state,
            rt->linkMmioLock != nullptr);
        if (dec == TB376FC_DP_LINK_RECFG_SIM_OK) {
            rc = TB376FC_DP_OK;
        } else if (dec == TB376FC_DP_LINK_RECFG_RUN_HW) {
            IOLockLock(rt->linkMmioLock);
            Tb376fcDpMmioOps mmio;
            dpFillMmioOps(rt, &mmio);
            rc = tb376fc_dp_switch_active_mode(&rt->ctrl, newMode, &mmio, keepIdleForDpu);
            IOLockUnlock(rt->linkMmioLock);
            if (rc == TB376FC_DP_OK) {
                __atomic_store_n(&tb376fc_dp_active_width, rt->ctrl.activeMode.hActive, __ATOMIC_RELEASE);
                __atomic_store_n(&tb376fc_dp_active_height, rt->ctrl.activeMode.vActive, __ATOMIC_RELEASE);
                __atomic_store_n(&tb376fc_dp_active_hz, rt->ctrl.activeMode.refreshHz, __ATOMIC_RELEASE);
                if (rt->extNub) {
                    rt->extNub->setProperty("DPActiveWidth", static_cast<uint64_t>(rt->ctrl.activeMode.hActive), 32U);
                    rt->extNub->setProperty("DPActiveHeight", static_cast<uint64_t>(rt->ctrl.activeMode.vActive), 32U);
                    rt->extNub->setProperty("DPActiveHz", static_cast<uint64_t>(rt->ctrl.activeMode.refreshHz), 32U);
                }
            }
        }
    }
    IOLockUnlock(lk);
    return rc;
}

// Synchronized sde_dp link audio callback invoked by Tb376fcDpAudioP15 right before ADSP GRAPH_START
// and right after ADSP GRAPH_STOP. Serialized via leaf linkMmioLock; 0 MMIO when suspended/disconnected.
int xnuDpLinkAudioCallback(void *ctx, bool enable, uint8_t bps) {
    XnuDpRuntime *rt = static_cast<XnuDpRuntime *>(ctx);
    if (!rt || !rt->linkMmioLock) {
        return TB376FC_DP_ERR_NOT_READY;
    }
    IOLockLock(rt->linkMmioLock);
    const bool linkLive = rt->ctrl.active && !rt->linkRetraining &&
                          (!rt->pm.pmEnabled || rt->pm.state == TB376FC_DP_PM_ACTIVE);
    if (!linkLive) {
        IOLockUnlock(rt->linkMmioLock);
        return enable ? TB376FC_DP_ERR_NOT_READY : TB376FC_DP_OK;
    }
    Tb376fcDpMmioOps mmio;
    dpFillMmioOps(rt, &mmio);
    int rc = TB376FC_DP_OK;
    if (enable) {
        Tb376fcDpAudioConfig cfg;
        dpZeroMem(&cfg, sizeof(cfg));
        cfg.format        = TB376FC_DP_AUDIO_FMT_LPCM;
        cfg.sampleRateHz  = 48000U;
        cfg.channels      = 2U;
        cfg.bitsPerSample = (bps == 24U) ? 24U : 16U;
        cfg.speakerAlloc  = 0x00U;
        rc = tb376fc_dp_audio_configure(
            &mmio,
            &cfg,
            &rt->ctrl.activeMode,
            rt->ctrl.trainRes.trainedRateKhz,
            rt->ctrl.trainRes.trainedLanes,
            &rt->ctrl.audioTiming);
        if (rc == TB376FC_DP_OK) {
            rt->ctrl.activeAudio = cfg;
            rt->ctrl.audioActive = true;
            __atomic_store_n(&tb376fc_dp_audio_active, 1U, __ATOMIC_RELEASE);
        }
    } else {
        rc = tb376fc_dp_audio_disable(&mmio);
        rt->ctrl.audioActive = false;
        __atomic_store_n(&tb376fc_dp_audio_active, 0U, __ATOMIC_RELEASE);
    }
    IOLockUnlock(rt->linkMmioLock);
    return rc;
}

bool extPutNumber(OSDictionary *d, const char *key, uint64_t val, unsigned bits) {
    OSNumber *n = OSNumber::withNumber(val, bits);
    const bool ok = (n != nullptr) && d->setObject(key, n);
    OSSafeReleaseNULL(n);
    return ok;
}

bool extPutString(OSDictionary *d, const char *key, const char *val) {
    OSString *s = OSString::withCString(val ? val : "");
    const bool ok = (s != nullptr) && d->setObject(key, s);
    OSSafeReleaseNULL(s);
    return ok;
}

struct ExtDecodedSwap {
    bool      isBlank;
    uint32_t  layer;
    uint32_t  surfNonNullMask;
    OSObject *surface;
    uint32_t  m0;
    uint32_t  m1;
    uint32_t  m2;
    uint32_t  o0;
    uint32_t  o1;
    uint32_t  o2;
    uint32_t  srcX;
    uint32_t  srcY;
    uint32_t  srcW;
    uint32_t  srcH;
    uint32_t  dstX;
    uint32_t  dstY;
    uint32_t  dstW;
    uint32_t  dstH;
    uint32_t  bgColor;
    uint32_t  transform;
};

constexpr unsigned kRequestTransform = 616U; // 24A446 swap_submit@0xfffffe000a28e970: req+616+4*layer = transform[0..7]

bool extDecodeSwapRequest(
    const OriginalLegacySwapRequest *request,
    uint32_t dispW,
    uint32_t dispH,
    bool postStart,
    ExtDecodedSwap *out,
    uint32_t *outRejectReason,
    bool *outWaitReady) {
    if (out) {
        dpZeroMem(out, sizeof(*out));
    }
    if (outRejectReason) {
        *outRejectReason = TB376FC_DP_EXT_REJECT_NONE;
    }
    if (outWaitReady) {
        *outWaitReady = false;
    }
    if (!request || !out || dispW == 0U || dispH == 0U) {
        if (outRejectReason) *outRejectReason = TB376FC_DP_EXT_REJECT_STATE;
        return false;
    }
    const unsigned char *bytes = reinterpret_cast<const unsigned char *>(request);
    auto rd32 = [&](unsigned off) -> uint32_t {
        uint32_t v = 0U;
        dpCopyMem(&v, bytes + off, 4U);
        return v;
    };

    OSObject *surfaces[4];
    dpCopyMem(surfaces, bytes + kRequestSurfaces, sizeof(surfaces));
    uint32_t surfNonNullMask = 0U;
    for (uint32_t i = 0U; i < 4U; ++i) {
        if (surfaces[i] != nullptr) {
            surfNonNullMask |= (UINT32_C(1) << i);
        }
    }
    const uint32_t m0 = rd32(kRequestMasks);
    const uint32_t m1 = rd32(kRequestMasks + 4U);
    const uint32_t m2 = rd32(kRequestMasks + 8U);
    const uint32_t o0 = rd32(kRequestOptions);
    const uint32_t o1 = rd32(kRequestOptions + 4U);
    const uint32_t o2 = rd32(kRequestOptions + 8U);
    out->surfNonNullMask = surfNonNullMask;
    out->m0 = m0;
    out->m1 = m1;
    out->m2 = m2;
    out->o0 = o0;
    out->o1 = o1;
    out->o2 = o2;

    if (rd32(kRequestDims) != dispW || rd32(kRequestDims + 4U) != dispH) {
        if (outRejectReason) *outRejectReason = TB376FC_DP_EXT_REJECT_DIMS;
        return false;
    }
    // Binary-verified 24A446 IOMobileFramebuffer.framework:
    //   o0 (req+996) = _IOMobileFramebufferSwapSetGammaTable selector (0..2);
    //   o1 (req+1000) = 0; o2 (req+1004) = 0 (zeroed by _kern_SwapBegin).
    if (o0 > 2U || o1 != 0U || o2 != 0U) {
        if (outRejectReason) *outRejectReason = TB376FC_DP_EXT_REJECT_OPTIONS;
        return false;
    }

    uint32_t layer = 4U;
    bool isBlank = false;
    bool waitReady = false;
    uint32_t bgColor = UINT32_C(0xff000000);
    uint32_t maskReason = TB376FC_DP_EXT_REJECT_NONE;
    if (!tb376fc_dp_ext_resolve_active_layer(
            m0, m1, m2, surfNonNullMask, postStart,
            &layer, &isBlank, &waitReady, &bgColor, &maskReason)) {
        out->layer   = layer;
        out->bgColor = bgColor;
        if (outWaitReady)    *outWaitReady    = waitReady;
        if (outRejectReason) *outRejectReason = maskReason;
        return false;
    }

    out->bgColor = bgColor;
    if (isBlank) {
        out->isBlank = true;
        return true;
    }

    out->layer   = layer;
    out->surface = surfaces[layer];
    if (layer == 1U && surfaces[0] != nullptr && !surfaces[0]->metaCast("IOSurface")) {
        if (outRejectReason) *outRejectReason = TB376FC_DP_EXT_REJECT_SURFACE;
        return false;
    }
    if (!out->surface || !out->surface->metaCast("IOSurface")) {
        if (outRejectReason) *outRejectReason = TB376FC_DP_EXT_REJECT_SURFACE;
        return false;
    }

    int32_t sRect[4];
    int32_t dRect[4];
    dpCopyMem(sRect, bytes + kRequestRect0 + (16U * layer), sizeof(sRect));
    dpCopyMem(dRect, bytes + kRequestRect1 + (16U * layer), sizeof(dRect));
    if (sRect[0] < 0 || sRect[1] < 0 || sRect[2] <= 0 || sRect[3] <= 0 ||
        dRect[0] < 0 || dRect[1] < 0 || dRect[2] <= 0 || dRect[3] <= 0) {
        if (outRejectReason) *outRejectReason = TB376FC_DP_EXT_REJECT_RECT;
        return false;
    }
    out->srcX      = static_cast<uint32_t>(sRect[0]);
    out->srcY      = static_cast<uint32_t>(sRect[1]);
    out->srcW      = static_cast<uint32_t>(sRect[2]);
    out->srcH      = static_cast<uint32_t>(sRect[3]);
    out->dstX      = static_cast<uint32_t>(dRect[0]);
    out->dstY      = static_cast<uint32_t>(dRect[1]);
    out->dstW      = static_cast<uint32_t>(dRect[2]);
    out->dstH      = static_cast<uint32_t>(dRect[3]);
    out->transform = rd32(kRequestTransform + (4U * layer)) & UINT32_C(0x7);
    return true;
}

} // namespace

// ============================================================================
// Phase 3 Real External Display Service (Tb376fcExternalDisplay : IOMobileFramebufferLegacy)
// Mounted at /arm-io/dispext0; 100% isolated from internal dual-DSI 120 Hz display:
//   - isMainDisplay() == false; NEVER touches CTL_0, VIG_0..1, LM_0..1, PP_0..1,
//     DSC_0..1, INTF_1..2, DSPP_0..1, c2_idx == 6, or shared rails ldob2/ldob4/mxc.lvl!
//   - Direct scanout via DPU 12.0.3 CTL_1 + DMA_0(+DMA_1) + LM_2(+LM_3) + INTF_0 using
//     disjoint SMMU CB2 IOVA window [0x90000000, 0x98000000) (L2[128..191]).
//   - Zero WC-unsafe builtins (uses dpCopyMem/dpZeroMem, NEVER OriginalLegacyFramebufferABI's
//     memcpy inline helpers!), zero in-class initializers, late OSMetaClass registration.
// ============================================================================
class Tb376fcExternalDisplay : public IOMobileFramebufferLegacy {
    OSDeclareDefaultStructors(Tb376fcExternalDisplay)

private:
    void                             *dpRtCtx;
    Tb376fcDpExtDisplayState         *extState;
    Tb376fcDpEdidInfo                *extEdid;
    uint64_t                         *extPages;
    IOTimerEventSource               *extVsyncTimer;
    IOTimerEventSource               *extFenceTimer;
    IOTimerEventSource               *extLatchTimer;
    IOService                        *extChildDisplay;
    uint64_t                          extVsyncInterval;
    uint64_t                          extVsyncNext;
    uint64_t                          extLatchStart;
    uint32_t                          extVsyncHz;
    uint32_t                          extLatchPreFrame;
    bool                              extVsyncArmed;
    bool                              extVsyncPaused;
    uint32_t                          extPmSuspended;
    bool                              extLogicalPm;
    bool                              extKicking;
    bool                              extRekick;
    bool                              extTransferred;
    bool                              extLatchPending;
    bool                              extLatchHaveFrame;
    bool                              extFenceCaptured;
    const OriginalLegacySwapRequest  *extPendingRetireReq;
    const OriginalLegacySwapRequest  *extFenceFor;
    uint32_t                          extFenceTarget;
    uint64_t                          extFenceSince;
    Tb376fcDpExtValidatedTable        extValTbl;
    OSObject                         *extSlotSurf[TB376FC_DP_CB2_EXT_SLOTS];
    IOMemoryDescriptor               *extSlotMem[TB376FC_DP_CB2_EXT_SLOTS];
    uint64_t                          extSlotFirstPa[TB376FC_DP_CB2_EXT_SLOTS];
    uint32_t                          extDiagAcceptCount;
    uint32_t                          extDiagBlankCount;
    uint32_t                          extDiagRejectCount;
    uint32_t                          extDiagErrCount;
    uint32_t                          extDiagPlug2Count;
    uint32_t                          extDiagValLogged;
    uint32_t                          extDiagKickLogged;
    uint32_t                          extDiagDrainCount;
    uint8_t                           extRotDiagChecked;
    uint8_t                           extRotDiagOn;
    uint16_t                          extRotBurstLeft;
    uint32_t                          extRotLastGeom;
    uint32_t                          extRotLastDst;
    uint32_t                          extRotLastTr;
    uint32_t                          extRotLastLatchUs;
    uint32_t                          extRotLatchTimeouts;
    uint32_t                          extRotFenceWaits;
    uint32_t                          extRotLastCtlFlush;
    uint32_t                          extSimModeVal;
    uint32_t                          extCompLastKind;
    uint32_t                          extCompBurstLeft;

    // Zero-memcpy ABI helpers (strict replacement for OriginalLegacyFramebufferABI inline memcpy helpers)
    void extInstallBootDimensions(uint32_t w, uint32_t h) {
        unsigned char *self = reinterpret_cast<unsigned char *>(this);
        uint8_t pwrChg = 1U;
        dpCopyMem(self + 7152U, &w, 4U);
        dpCopyMem(self + 7156U, &h, 4U);
        dpCopyMem(self + 140U, &pwrChg, 1U);
    }

    bool extInstallDefaultSurface(uint32_t w, uint32_t h) {
        unsigned char *self = reinterpret_cast<unsigned char *>(this);
        OSObject *surface = nullptr;
        dpCopyMem(&surface, self + kLegacyDefaultSurface, sizeof(surface));
        if (surface) {
            return true;
        }
        OSObject *root = nullptr;
        dpCopyMem(&root, self + 6976U, sizeof(root));
        if (!root) {
            return false;
        }
        surface = native_legacy_default_surface_create(root, w, h);
        if (!surface) {
            return false;
        }
        dpCopyMem(self + kLegacyDefaultSurface, &surface, sizeof(surface));
        return true;
    }

    const OriginalLegacySwapRequest *extCurrentSwapRequest() const {
        const OriginalLegacySwapRequest *req = nullptr;
        dpCopyMem(&req, reinterpret_cast<const unsigned char *>(this) + 6720U, sizeof(req));
        return req;
    }

    const OriginalLegacySwapRequest *extPendingSwapRequest() const {
        const OriginalLegacySwapRequest *req = nullptr;
        dpCopyMem(&req, reinterpret_cast<const unsigned char *>(this) + 6728U, sizeof(req));
        return req;
    }

    bool extActivateOnlyPendingSwap(const OriginalLegacySwapRequest *req) {
        unsigned char *self = reinterpret_cast<unsigned char *>(this);
        const unsigned char *bytes = reinterpret_cast<const unsigned char *>(req);
        const void *current = nullptr;
        const void *head = nullptr;
        const void *tail = nullptr;
        const void *next = nullptr;
        const void *prev = nullptr;
        dpCopyMem(&current, self + 6720U, 8U);
        dpCopyMem(&head, self + 6728U, 8U);
        dpCopyMem(&tail, self + 6736U, 8U);
        if (!req || current != nullptr || head != req) {
            return false;
        }
        dpCopyMem(&next, bytes + 3384U, 8U);
        dpCopyMem(&prev, bytes + 3392U, 8U);
        if (prev != (self + 6728U)) {
            return false;
        }
        if (next != nullptr) {
            const void *link = self + 6728U;
            dpCopyMem(const_cast<unsigned char *>(reinterpret_cast<const unsigned char *>(next)) + 3392U, &link, 8U);
        } else if (tail != (bytes + 3384U)) {
            return false;
        }
        dpCopyMem(self + 6720U, &req, 8U);
        if (next != nullptr) {
            dpCopyMem(self + 6728U, &next, 8U);
        } else {
            const void *empty = nullptr;
            const void *emptyTail = self + 6728U;
            dpCopyMem(self + 6728U, &empty, 8U);
            dpCopyMem(self + 6736U, &emptyTail, 8U);
        }
        return true;
    }

    bool extVsyncWanted() const {
        const void *head = nullptr;
        dpCopyMem(&head, reinterpret_cast<const unsigned char *>(this) + kLegacyVsyncClients, sizeof(head));
        return head != nullptr;
    }

    void syncExtActiveFlagLocked(bool forceInactive = false) const {
        const uint32_t active = (!forceInactive && tb376fc_dp_ext_disp_is_active(extState)) ? 1U : 0U;
        XnuDpRuntime *rt = static_cast<XnuDpRuntime *>(dpRtCtx);
        if (rt) {
            __atomic_store_n(&rt->extActive, active, __ATOMIC_RELEASE);
        }
        __atomic_store_n(&gDpExtActive, active, __ATOMIC_RELEASE);
    }

    void addExtValidated(const OriginalLegacySwapRequest *req) {
        tb376fc_dp_ext_validated_add(&extValTbl, req);
    }

    bool isExtValidated(const OriginalLegacySwapRequest *req) const {
        return tb376fc_dp_ext_validated_has(&extValTbl, req);
    }

    void removeExtValidated(const OriginalLegacySwapRequest *req) {
        tb376fc_dp_ext_validated_remove(&extValTbl, req);
    }

    static const void *extQueueGetCurCb(void *ctx) {
        return static_cast<const Tb376fcExternalDisplay *>(ctx)->extCurrentSwapRequest();
    }

    static const void *extQueueGetPendCb(void *ctx) {
        return static_cast<const Tb376fcExternalDisplay *>(ctx)->extPendingSwapRequest();
    }

    static bool extQueueActivateCb(void *ctx, const void *req) {
        return static_cast<Tb376fcExternalDisplay *>(ctx)->extActivateOnlyPendingSwap(
            static_cast<const OriginalLegacySwapRequest *>(req));
    }

    static void extQueueCompleteCb(void *ctx) {
        static_cast<Tb376fcExternalDisplay *>(ctx)->IOMobileFramebufferLegacy::completeCurrentSwap();
    }

    uint32_t drainAllExtSwapsLocked(uint32_t stageTag) {
        if (extFenceTimer) {
            extFenceTimer->cancelTimeout();
        }
        if (extLatchTimer) {
            extLatchTimer->cancelTimeout();
        }
        extPendingRetireReq = nullptr;
        extLatchPending     = false;
        extLatchHaveFrame   = false;
        extFenceFor         = nullptr;
        extFenceCaptured    = false;

        Tb376fcDpExtSwapQueueOps qOps;
        qOps.ctx                 = this;
        qOps.getCurrentSwap      = extQueueGetCurCb;
        qOps.getPendingSwap      = extQueueGetPendCb;
        qOps.activatePendingSwap = extQueueActivateCb;
        qOps.retireCurrentSwap   = extQueueCompleteCb;

        const bool prevXfer = extTransferred;
        extTransferred = true;
        bool queueEmpty = false;
        const uint32_t drained = tb376fc_dp_ext_drain_swap_queue(&extValTbl, &qOps, &queueEmpty);
        extTransferred = prevXfer;
        if (queueEmpty) {
            extTransferred = false;
        }
        if (drained > 0U) {
            dpRingLog(TB376FC_OTGR_EVT_DP_EXT_DISP, 13U, stageTag, drained, queueEmpty ? 1U : 0U);
            if (extDiagDrainCount < 4U) {
                extDiagDrainCount += 1U;
                IOLog("[tb376fc-dp-ext] drain#%u st=%u n=%u empty=%u c=%u p=%u\n",
                      extDiagDrainCount, stageTag, drained, queueEmpty ? 1U : 0U,
                      (extState && extState->connected) ? 1U : 0U,
                      (extState && extState->powered) ? 1U : 0U);
            }
        }
        return drained;
    }

    void logExtPlug2Diag(const char *tag, const OriginalLegacySwapRequest *reqHint, uint32_t extra) {
        if (!extState || extState->hotplugConnects < 2U) {
            return;
        }
        const uint32_t seq = __atomic_fetch_add(&extDiagPlug2Count, 1U, __ATOMIC_RELAXED) + 1U;
        if (seq > 4U) {
            return;
        }
        const OriginalLegacySwapRequest *cur  = extCurrentSwapRequest();
        const OriginalLegacySwapRequest *pend = extPendingSwapRequest();
        const OriginalLegacySwapRequest *chk  = reqHint ? reqHint : pend;
        const uint32_t valMatch = (chk && isExtValidated(chk)) ? 1U : 0U;
        IOLog("[tb376fc-dp-ext] d#%u %s c=%u p=%u x=%u va=%u vw=%u cur=%p pnd=%p vm=%u ex=%u\n",
              seq, tag,
              extState->connected ? 1U : 0U,
              extState->powered ? 1U : 0U,
              extTransferred ? 1U : 0U,
              extVsyncArmed ? 1U : 0U,
              extVsyncWanted() ? 1U : 0U,
              cur, pend, valMatch, extra);
    }

    void releaseAllSlotSurfacesLocked() {
        for (uint32_t s = 0U; s < TB376FC_DP_CB2_EXT_SLOTS; ++s) {
            if (extSlotMem[s]) {
                (void)extSlotMem[s]->complete();
                OSSafeReleaseNULL(extSlotMem[s]);
            }
            OSSafeReleaseNULL(extSlotSurf[s]);
            extSlotFirstPa[s] = 0ULL;
        }
    }

    void updateVsyncRateLocked(uint32_t hz) {
        if (hz < 24U || hz > 240U) {
            hz = 60U;
        }
        extVsyncHz = hz;
        nanoseconds_to_absolutetime(UINT64_C(1000000000) / static_cast<uint64_t>(hz), &extVsyncInterval);
    }

    // Binary-verified 24A446 IOMobileFramebufferLegacy::hotPlug_notify(uint64_t) (slot 278)
    void extNotifyHotplug(uint64_t state) {
        unsigned char *self = reinterpret_cast<unsigned char *>(this);
        void *gate = nullptr;
        dpCopyMem(&gate, self + 6984U, sizeof(gate));
        if (gate) {
            tb376fc_iomfb_hotplug_notify(this, state);
        } else {
            const uint32_t s32 = static_cast<uint32_t>(state);
            dpCopyMem(self + 0x1db8U, &s32, sizeof(s32));
        }
    }

    static OSDictionary *extMakePoint(uint32_t x, uint32_t y) {
        OSDictionary *d = OSDictionary::withCapacity(3U);
        if (d && (!extPutNumber(d, "X", x, 32U) || !extPutNumber(d, "Y", y, 32U))) {
            d->release();
            return nullptr;
        }
        return d;
    }

    static bool extPutPoint(OSDictionary *d, const char *key, uint32_t x, uint32_t y) {
        OSDictionary *v = extMakePoint(x, y);
        const bool ok = (v != nullptr) && d->setObject(key, v);
        OSSafeReleaseNULL(v);
        return ok;
    }

    void extAttachChildDisplayLocked(OSData *edidData) {
        if (!edidData) {
            return;
        }
        if (extChildDisplay) {
            extChildDisplay->setProperty("IODisplayEDID", edidData);
            if (extEdid) {
                extChildDisplay->setProperty("DisplayProductID", static_cast<uint64_t>(extEdid->productId), 32U);
            }
            return;
        }
        // Optional child IODisplay when IOGraphicsFamily is registered; harmless no-op on stock iPadOS
        OSObject *obj = OSMetaClass::allocClassWithName("IODisplay");
        IOService *disp = OSDynamicCast(IOService, obj);
        if (disp && disp->init()) {
            disp->setProperty("IODisplayEDID", edidData);
            if (extEdid && extEdid->rawByteCount >= 12U) {
                const uint32_t vid = (static_cast<uint32_t>(extEdid->rawBytes[8]) << 8U) | extEdid->rawBytes[9];
                const uint32_t pid = static_cast<uint32_t>(extEdid->rawBytes[10]) | (static_cast<uint32_t>(extEdid->rawBytes[11]) << 8U);
                disp->setProperty("DisplayVendorID", static_cast<uint64_t>(vid), 32U);
                disp->setProperty("DisplayProductID", static_cast<uint64_t>(pid), 32U);
            }
            disp->setName("ExternalDisplay");
            if (disp->attach(this)) {
                extChildDisplay = disp;
                obj = nullptr; // Ownership transferred to extChildDisplay
            }
        }
        OSSafeReleaseNULL(obj);
    }

    bool useVsyncRetireLocked() const {
        return (extLatchTimer == nullptr) || (extState != nullptr && extState->simMode);
    }

    void ensureExtDiagBootArgsChecked() {
        if (!extRotDiagChecked) {
            uint32_t v = 0U;
            const bool hasRot = PE_parse_boot_argn("tb376fc-rot-diag", &v, sizeof(v));
            uint8_t flags = (tb376fc_dp_resolve_rot_diag(hasRot, v) == TB376FC_DP_ROT_DIAG_ON) ? 1U : 0U;
            uint32_t ev = 0U;
            const bool hasExt = PE_parse_boot_argn("tb376fc-ext-disp-test", &ev, sizeof(ev));
            if (tb376fc_dp_resolve_ext_disp_test(hasExt, ev) == TB376FC_DP_EXT_DISP_TEST_ON) {
                flags |= 2U;
            }
            extRotDiagOn      = flags;
            extRotDiagChecked = 1U;
        }
    }

    bool isExtRotDiagOn() {
        ensureExtDiagBootArgsChecked();
        return (extRotDiagOn & 1U) != 0U;
    }

    static void sampleExtMemHash(
        IOMemoryDescriptor *memory,
        uint32_t strideBytes,
        uint32_t width,
        uint32_t height,
        Tb376fcDpSampleHash *out) {
        if (!out) {
            return;
        }
        dpZeroMem(out, sizeof(*out));
        if (!memory || width == 0U || height == 0U || strideBytes < (width * 4U)) {
            return;
        }
        const uint64_t memLen = static_cast<uint64_t>(memory->getLength());
        uint32_t crc = UINT32_C(0xffffffff);
        uint32_t nonBlack = 0U;
        for (uint32_t i = 0U; i < TB376FC_DP_SAMPLE_GRID_N; ++i) {
            uint64_t off = 0ULL;
            if (!tb376fc_dp_sample_grid_offset(strideBytes, width, height, i, &off) || (off + 4ULL) > memLen) {
                continue;
            }
            uint32_t px = 0U;
            if (memory->readBytes(static_cast<IOByteCount>(off), &px, 4U) != 4U) {
                continue;
            }
            if (i == 0U) {
                out->firstPixel = px;
            }
            if (i == 36U) {
                out->centerPixel = px;
            }
            if ((px & UINT32_C(0x00ffffff)) != 0U) {
                nonBlack += 1U;
            }
            crc = tb376fc_dp_crc32_update_word(crc, px);
        }
        out->crc32    = ~crc;
        out->nonBlack = nonBlack;
    }

    bool isExtCompDiagOn() {
        ensureExtDiagBootArgsChecked();
        return (extRotDiagOn != 0U) || (extSimModeVal == TB376FC_DP_SIM_EXT_DESKTOP);
    }

    void logExtCompDiagLocked(
        IOMemoryDescriptor *memory,
        const Tb376fcDpExtSwapReq *swapReq,
        bool preparedHere) {
        if (!isExtCompDiagOn() || !extState || !swapReq) {
            return;
        }
        const bool periodic = (extState->swapsSubmitted <= 8U) || ((extState->swapsSubmitted & 63U) == 0U);
        if (!preparedHere && extCompBurstLeft == 0U && !periodic) {
            return;
        }
        Tb376fcDpSampleHash extH;
        sampleExtMemHash(memory, swapReq->strideBytes, swapReq->width, swapReq->height, &extH);

        uint64_t fb0Key = 0ULL;
        uint32_t fb0Meta[8];
        dpZeroMem(fb0Meta, sizeof(fb0Meta));
        tb376fc_disp0_surface_snapshot(&fb0Key, fb0Meta);

        Tb376fcDpSurfaceSnapshot extSnap;
        dpZeroMem(&extSnap, sizeof(extSnap));
        extSnap.surfaceKey  = swapReq->surfaceKey;
        extSnap.width       = swapReq->width;
        extSnap.height      = swapReq->height;
        extSnap.strideBytes = swapReq->strideBytes;
        extSnap.format      = swapReq->format;
        extSnap.dispW       = extState->width;
        extSnap.dispH       = extState->height;
        extSnap.dstX        = extState->activeDstX;
        extSnap.dstY        = extState->activeDstY;
        extSnap.dstW        = extState->activeDstW;
        extSnap.dstH        = extState->activeDstH;
        extSnap.crc32       = extH.crc32;
        extSnap.nonBlack    = extH.nonBlack;
        extSnap.flips       = extState->swapsSubmitted;

        Tb376fcDpSurfaceSnapshot fb0Snap;
        dpZeroMem(&fb0Snap, sizeof(fb0Snap));
        fb0Snap.surfaceKey  = fb0Key;
        fb0Snap.width       = fb0Meta[0];
        fb0Snap.height      = fb0Meta[1];
        fb0Snap.strideBytes = fb0Meta[2];
        fb0Snap.format      = fb0Meta[3];
        fb0Snap.crc32       = fb0Meta[4];
        fb0Snap.nonBlack    = fb0Meta[5];
        fb0Snap.flips       = fb0Meta[6];

        Tb376fcDpExtCompVerdict verdict;
        tb376fc_dp_ext_classify_composition(&extSnap, &fb0Snap, &verdict);
        if (verdict.modeKind != extCompLastKind) {
            extCompLastKind  = verdict.modeKind;
            extCompBurstLeft = 4U;
        }
        if (extCompBurstLeft > 0U) {
            extCompBurstLeft -= 1U;
        }
        IOLog("[tb376fc-ext-cmp] kind=%u ext=(id=%llx %ux%u f=%08x st=%u dst=%u,%u+%ux%u/%ux%u crc=%08x nz=%u fl=%u) fb0=(id=%llx %ux%u f=%08x st=%u crc=%08x fl=%u fsr=%x) diff=(s=%u g=%u full=%u px=%u)\n",
              verdict.modeKind,
              static_cast<unsigned long long>(extSnap.surfaceKey),
              extSnap.width, extSnap.height, extSnap.format, extSnap.strideBytes,
              extSnap.dstX, extSnap.dstY, extSnap.dstW, extSnap.dstH, extSnap.dispW, extSnap.dispH,
              extSnap.crc32, extSnap.nonBlack, extSnap.flips,
              static_cast<unsigned long long>(fb0Snap.surfaceKey),
              fb0Snap.width, fb0Snap.height, fb0Snap.format, fb0Snap.strideBytes,
              fb0Snap.crc32, fb0Snap.flips, fb0Meta[7],
              verdict.distinctSurface ? 1U : 0U,
              verdict.distinctGeometry ? 1U : 0U,
              verdict.fullCanvasExt ? 1U : 0U,
              verdict.distinctPixels ? 1U : 0U);
        dpRingLog(TB376FC_OTGR_EVT_DP_EXT_DISP, 18U,
                  (verdict.modeKind << 24U) |
                      ((verdict.distinctSurface ? 1U : 0U) << 16U) |
                      ((verdict.distinctGeometry ? 1U : 0U) << 12U) |
                      ((verdict.fullCanvasExt ? 1U : 0U) << 8U) |
                      (verdict.distinctPixels ? 1U : 0U),
                  extSnap.crc32,
                  fb0Snap.crc32);
    }

    void logRotDiagExtLocked(
        IOMemoryDescriptor *memory,
        const Tb376fcDpExtSwapReq *swapReq,
        const Tb376fcDpMmioOps *mmio,
        bool preparedHere) {
        if (!isExtRotDiagOn() || !extState || !swapReq) {
            return;
        }
        const uint32_t geom = ((swapReq->width & UINT32_C(0xffff)) << 16U) | (swapReq->height & UINT32_C(0xffff));
        const uint32_t dst  = ((extState->activeDstX & UINT32_C(0xffff)) << 16U) | (extState->activeDstW & UINT32_C(0xffff));
        const bool changed  = preparedHere || (geom != extRotLastGeom) || (dst != extRotLastDst) || (swapReq->transform != extRotLastTr);
        if (changed) {
            extRotLastGeom  = geom;
            extRotLastDst   = dst;
            extRotLastTr    = swapReq->transform;
            extRotBurstLeft = 8U;
        }
        const bool periodic = ((extState->swapsSubmitted & 63U) <= 1U);
        if (extRotBurstLeft == 0U && !periodic) {
            return;
        }
        if (extRotBurstLeft > 0U) {
            extRotBurstLeft = static_cast<uint16_t>(extRotBurstLeft - 1U);
        }
        Tb376fcDpSampleHash h;
        sampleExtMemHash(memory, swapReq->strideBytes, swapReq->width, swapReq->height, &h);
        uint32_t i0Uf = 0U;
        uint32_t cfl  = extRotLastCtlFlush;
        if (extState->dpuConfigured && !extState->simMode && mmio && mmio->read32) {
            (void)dpSafeRead32(mmio, TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_UNDERFLOW_CNT, &i0Uf, true);
            (void)dpSafeRead32(mmio, TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_FLUSH, &cfl, true);
        }
        uint32_t d0[8];
        tb376fc_disp0_rot_diag_snapshot(d0);
        const uint32_t d0Uf0 = d0[6] & UINT32_C(0xffff);
        const uint32_t d0Uf1 = (d0[6] >> 16U) & UINT32_C(0xffff);
        IOLog("[tb376fc-rotx] fl=%u s=%d sim=%u %ux%u st=%u d=%u+%u tr=%u crc=%08x nz=%u ctr=%08x\n",
              extState->swapsSubmitted, extState->shownSlot, extState->simMode ? 1U : 0U,
              swapReq->width, swapReq->height, swapReq->strideBytes,
              extState->activeDstX, extState->activeDstW, swapReq->transform,
              h.crc32, h.nonBlack, h.centerPixel);
        IOLog("[tb376fc-rotx2] lt=%u to=%u fw=%u cfl=%x i0u=%u rej=%u m=%u d0=(fl=%u fb=%u lt=%u hz=%u uf=%u,%u fsr=%x)\n",
              extRotLastLatchUs, extRotLatchTimeouts, extRotFenceWaits, cfl, i0Uf,
              extState->swapsRejected, extState->cb2Maps,
              d0[0], d0[1], d0[2], d0[4], d0Uf0, d0Uf1, d0[3]);
        dpRingLog(TB376FC_OTGR_EVT_DP_EXT_DISP, 16U, h.crc32,
                  ((h.nonBlack & UINT32_C(0xff)) << 24U) | ((static_cast<uint32_t>(extState->shownSlot & 0xf)) << 20U) |
                      ((swapReq->transform & UINT32_C(0xf)) << 16U) | (extState->activeDstW & UINT32_C(0xffff)),
                  ((swapReq->width & UINT32_C(0xffff)) << 16U) | (swapReq->height & UINT32_C(0xffff)));
        dpRingLog(TB376FC_OTGR_EVT_DP_EXT_DISP, 17U,
                  ((extRotLastLatchUs & UINT32_C(0xffff)) << 16U) | ((i0Uf & UINT32_C(0xff)) << 8U) | (extRotLatchTimeouts & UINT32_C(0xff)),
                  ((d0[4] & UINT32_C(0xff)) << 24U) | (((d0Uf0 + d0Uf1) & UINT32_C(0xff)) << 16U) | (d0[1] & UINT32_C(0xffff)),
                  ((extState->swapsSubmitted & UINT32_C(0xffff)) << 16U) | (d0[0] & UINT32_C(0xffff)));
    }

    void armExtVsyncLocked() {
        const bool needVsyncForLatch = extLatchPending && useVsyncRetireLocked();
        if (!extVsyncTimer || extVsyncArmed || extVsyncPaused ||
            __atomic_load_n(&extPmSuspended, __ATOMIC_ACQUIRE) != 0U ||
            !extState || !extState->connected || !extState->powered ||
            (!extVsyncWanted() && !needVsyncForLatch)) {
            return;
        }
        if (extVsyncInterval == 0ULL) {
            updateVsyncRateLocked(extState->refreshHz);
        }
        extVsyncArmed = true;
        extVsyncNext  = mach_absolute_time() + extVsyncInterval;
        extVsyncTimer->wakeAtTime(extVsyncNext);
    }

    static void extVsyncFired(OSObject *owner, IOTimerEventSource *) {
        static_cast<Tb376fcExternalDisplay *>(owner)->extVsyncTick();
    }

    static void extFenceFired(OSObject *owner, IOTimerEventSource *) {
        static_cast<Tb376fcExternalDisplay *>(owner)->kickSwapQueue();
    }

    static void extLatchFired(OSObject *owner, IOTimerEventSource *) {
        static_cast<Tb376fcExternalDisplay *>(owner)->extLatchTick();
    }

    void extLatchTick() {
        if (!extLatchPending || !extPendingRetireReq) {
            return;
        }
        if (!extState || !extState->connected || !extState->powered ||
            __atomic_load_n(&extPmSuspended, __ATOMIC_ACQUIRE) != 0U) {
            return;
        }
        if (extState->dpuConfigured && !extState->simMode) {
            Tb376fcDpMmioOps mmio;
            dpFillMmioOps(dpRtCtx, &mmio);
            uint32_t ctlFlush = 0U;
            uint32_t curFrame = extLatchPreFrame;
            bool haveCurFrame = false;
            if (mmio.read32) {
                if (dpSafeRead32(&mmio, TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_FLUSH, &ctlFlush, true) != TB376FC_DP_OK) {
                    ctlFlush = 0U;
                }
                if (extLatchHaveFrame &&
                    dpSafeRead32(&mmio, TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_FRAME_COUNT, &curFrame, true) == TB376FC_DP_OK) {
                    haveCurFrame = true;
                }
            }
            uint64_t elapsedNs = 0ULL;
            absolutetime_to_nanoseconds(mach_absolute_time() - extLatchStart, &elapsedNs);
            const uint64_t elapsedUs = elapsedNs / UINT64_C(1000);
            Tb376fcDpExtLatchCheck chk;
            dpZeroMem(&chk, sizeof(chk));
            chk.ctlFlushReg    = ctlFlush;
            chk.ctlFlushMask   = extState->dpuTopo.ctlFlushMask;
            chk.preFrameCount  = extLatchPreFrame;
            chk.curFrameCount  = curFrame;
            chk.haveFrameCount = extLatchHaveFrame && haveCurFrame;
            chk.refreshHz      = extVsyncHz ? extVsyncHz : extState->refreshHz;
            chk.elapsedUs      = elapsedUs;
            if (!tb376fc_dp_ext_latch_is_complete(&chk)) {
                if (extLatchTimer) {
                    (void)extLatchTimer->setTimeoutUS(500U);
                }
                return;
            }
            extRotLastLatchUs  = static_cast<uint32_t>(elapsedUs > UINT64_C(0xffffffff) ? UINT64_C(0xffffffff) : elapsedUs);
            extRotLastCtlFlush = ctlFlush;
            if (elapsedUs >= UINT64_C(22000)) {
                extRotLatchTimeouts += 1U;
            }
        }
        const OriginalLegacySwapRequest *doneReq = extPendingRetireReq;
        extPendingRetireReq = nullptr;
        extLatchPending     = false;
        extLatchHaveFrame   = false;
        tb376fc_dp_ext_disp_mark_latched(extState);
        (void)retireExtSwapLocked(doneReq);
        extTransferred = false;
        kickSwapQueue();
    }

    void extVsyncTick() {
        extVsyncArmed = false;
        if (!extVsyncTimer || extVsyncPaused ||
            __atomic_load_n(&extPmSuspended, __ATOMIC_ACQUIRE) != 0U ||
            !extState || !extState->connected || !extState->powered) {
            return;
        }
        const uint64_t now = mach_absolute_time();
        if (extVsyncWanted()) {
            native_legacy_vsync_notify(this, now, mach_continuous_time(), extVsyncInterval);
        }
        // Fallback when extLatchTimer is absent OR in simMode: retire cleanly on 60 Hz software VSync edge
        if (useVsyncRetireLocked() && extLatchPending && extPendingRetireReq) {
            const OriginalLegacySwapRequest *doneReq = extPendingRetireReq;
            extPendingRetireReq = nullptr;
            extLatchPending     = false;
            extLatchHaveFrame   = false;
            tb376fc_dp_ext_disp_mark_latched(extState);
            (void)retireExtSwapLocked(doneReq);
            extTransferred = false;
            kickSwapQueue();
        }
        const bool needVsyncForLatch = extLatchPending && useVsyncRetireLocked();
        if (extVsyncArmed || (!extVsyncWanted() && !needVsyncForLatch)) {
            return;
        }
        extVsyncNext += extVsyncInterval;
        if (extVsyncNext <= now) {
            extVsyncNext = now + extVsyncInterval;
        }
        extVsyncArmed = true;
        extVsyncTimer->wakeAtTime(extVsyncNext);
    }

    void stopExtVsync() {
        if (extLatchTimer) {
            extLatchTimer->cancelTimeout();
            if (IOWorkLoop *wl = getWorkLoop()) {
                wl->removeEventSource(extLatchTimer);
            }
            OSSafeReleaseNULL(extLatchTimer);
        }
        if (extFenceTimer) {
            extFenceTimer->cancelTimeout();
            if (IOWorkLoop *wl = getWorkLoop()) {
                wl->removeEventSource(extFenceTimer);
            }
            OSSafeReleaseNULL(extFenceTimer);
        }
        if (!extVsyncTimer) {
            return;
        }
        extVsyncTimer->cancelTimeout();
        if (IOWorkLoop *wl = getWorkLoop()) {
            wl->removeEventSource(extVsyncTimer);
        }
        OSSafeReleaseNULL(extVsyncTimer);
        extVsyncArmed  = false;
        extVsyncPaused = false;
    }

    void publishExternalPropertiesLocked() {
        const uint32_t w   = (extState && extState->width > 0U) ? extState->width : 1920U;
        const uint32_t h   = (extState && extState->height > 0U) ? extState->height : 1080U;
        const uint32_t hz  = (extState && extState->refreshHz > 0U) ? extState->refreshHz : 60U;
        const uint32_t dpi = (extState && extState->dpi > 0U) ? extState->dpi : 96U;
        const uint32_t tid = (extState && extState->timingId >= TB376FC_DP_EXT_TIMING_ID_BASE)
            ? extState->timingId : TB376FC_DP_EXT_TIMING_ID_BASE;

        // Must be set BEFORE IOMobileFramebufferLegacy::start() calls registerService(0)
        // so backboardd/SpringBoard IOServiceOpen never races MACF native_sandbox_grant()!
        setProperty("NativeSandboxGrantProcess", "backboardd,SpringBoard");
        setProperty("display-type", "external");
        setProperty("isExternal", kOSBooleanTrue);
        setProperty("external", kOSBooleanTrue);
        setProperty("external-index", static_cast<uint64_t>(1U), 32U);
        setProperty("DPConnected", (extState && extState->connected) ? kOSBooleanTrue : kOSBooleanFalse);
        setProperty("DisplayWidth", static_cast<uint64_t>(w), 32U);
        setProperty("DisplayHeight", static_cast<uint64_t>(h), 32U);
        setProperty("DisplayRefreshHz", static_cast<uint64_t>(hz), 32U);
        setProperty("DPTimingModeId", static_cast<uint64_t>(tid), 32U);

        if (extState && extState->uuidStr[0] != '\0') {
            setProperty("IOMFBUUID", extState->uuidStr);
            OSData *uuidBin = OSData::withBytes(extState->uuid, sizeof(extState->uuid));
            if (uuidBin) {
                setProperty("IOMFBUUIDData", uuidBin);
                uuidBin->release();
            }
        }

        // Publish raw EDID bytes ("IODisplayEDID" / "EDID") + optional IODisplay child
        if (extEdid && extEdid->rawByteCount >= 128U && extEdid->rawByteCount <= TB376FC_DP_MAX_EDID_BYTES) {
            OSData *edidData = OSData::withBytes(extEdid->rawBytes, extEdid->rawByteCount);
            if (edidData) {
                setProperty("IODisplayEDID", edidData);
                setProperty("EDID", edidData);
                extAttachChildDisplayLocked(edidData);
                edidData->release();
            }
        }

        // Binary-verified 24A446 QuartzCore:
        //   - MaxNumLayers=1 clears supports_detaching (AppleDisplay::reset_supports_detaching@0x1845fee08),
        //     preventing scaled client layers from bypassing the compositor onto DPU DMA_0/1.
        //   - FullFrameRequired=1 sets [x28] bit 11 (0x800, 0x1845fc028..0x1845fc058), unlocking
        //     IOMFBDisplay::vt[+0x58] (0x1844371a0) so IOMFBDisplay::use_assembly_surface()@0x184456f2c
        //     can allocate a logical assembly_surface and GPU-blit it 1:1 into the physical scanout_surface
        //     when CA_DISABLE_DISPLAY_SCALING is enabled (0 TB376FC_DP_EXT_REJECT_SCALE on scaled Extended Display).
        OSDictionary *layers = OSDictionary::withCapacity(2U);
        if (layers) {
            (void)extPutNumber(layers, "MaxNumLayers", 1ULL, 32U);
            (void)extPutNumber(layers, "FullFrameRequired", 1ULL, 32U);
            setProperty("IOMFBNumLayers", layers);
            layers->release();
        }

        // IOMFBMaxSrcPixels & IOMFBScalingLimits (binary-verified 24A446 QuartzCore):
        //   - QuartzCore initializes max_src_rect_height[0] = 1200 (0x1845fb9a8) and updates it via
        //     max_src_rect_height[0] = MaxSrcRectTotal / MaxSrcRectWidth ONLY when MaxSrcRectTotal >= 1
        //     (0x1845fbd90..0x1845fbdd8, signed 32-bit check).
        //   - Server::get_display_info (0x1844ee280..0x1844ee354) clamps CADisplay.maximumLogicalScale to
        //     min(maxW/curW, maxH/curH). With MaxSrcRectTotal=67108864 (8192*8192, <= INT32_MAX),
        //     maxH = 67108864 / 8192 = 8192 so 1080p/1440p/4K all reach SBDDisplayScaleMapping's
        //     6016x3384 ("More Space") canvas cleanly before Adreno GPU downscaling into scanout_surface.
        OSDictionary *maxSrc = OSDictionary::withCapacity(5U);
        if (maxSrc) {
            (void)extPutNumber(maxSrc, "MaxSrcBufferWidth", static_cast<uint64_t>(TB376FC_DP_EXT_MAX_SRC_DIM), 32U);
            (void)extPutNumber(maxSrc, "MaxSrcBufferHeight", static_cast<uint64_t>(TB376FC_DP_EXT_MAX_SRC_DIM), 32U);
            (void)extPutNumber(maxSrc, "MaxSrcRectWidth", static_cast<uint64_t>(TB376FC_DP_EXT_MAX_SRC_DIM), 32U);
            (void)extPutNumber(maxSrc, "MaxSrcRectTotal", static_cast<uint64_t>(TB376FC_DP_EXT_MAX_SRC_RECT_TOTAL), 32U);
            (void)extPutNumber(maxSrc, "IOMFBMaxCompressedSizeInBytes", 0ULL, 32U);
            setProperty("IOMFBMaxSrcPixels", maxSrc);
            maxSrc->release();
        }
        // Binary-verified 24A446 QuartzCore:
        //   - MaxNumLayers=1 clears supports_detaching (AppleDisplay::reset_supports_detaching@0x1845fee08),
        //     preventing scaled client layers from bypassing the compositor onto DPU DMA_0/1.
        //   - When logicalScale != 1.0 (e.g. 1440p/1080p/4K scaled Extended Display), Display::update_actual_bounds
        //     sets flags_952 |= 0x10 -> IOMFBDisplay::use_assembly_surface()@0x184456f2c returns true ->
        //     IOMFBDisplay::finish_update()@0x1844733c0 runs an Adreno Metal GPU scaled blit from the logical
        //     assembly_surface into the 1:1 physical scanout_surface (src==dst -> zero TB376FC_DP_EXT_REJECT_SCALE).
        // Default tb376fc-ui-identity (0x21) sets bit 5 (0x20) -> {4,4} (CADisplay logicalScale=[0.25,4.0])
        // so SBDDisplayScaleMapping accepts 1440p/1080p/4K presets; tb376fc-ui-identity=1 or =0 narrows to {1,1}.
        uint32_t rawUiMask = 0U;
        const bool hasUiMask = PE_parse_boot_argn("tb376fc-ui-identity", &rawUiMask, sizeof(rawUiMask));
        const uint32_t uiMask = tb376fc_dp_resolve_ui_identity_mask(hasUiMask, rawUiMask);
        uint32_t minScaleFrac = 1U;
        uint32_t maxScale = 1U;
        tb376fc_dp_ext_resolve_scaling_limits(uiMask, &minScaleFrac, &maxScale);
        OSDictionary *scaling = OSDictionary::withCapacity(2U);
        if (scaling) {
            (void)extPutNumber(scaling, "RGBLayer_MinScaleFraction", static_cast<uint64_t>(minScaleFrac), 32U);
            (void)extPutNumber(scaling, "RGBLayer_MaxScale", static_cast<uint64_t>(maxScale), 32U);
            setProperty("IOMFBScalingLimits", scaling);
            scaling->release();
        }
        IOLog("[tb376fc-dp-ext] publish %ux%u@%uHz scale=%u/%u ui_mask=0x%x\n",
              static_cast<unsigned>(w), static_cast<unsigned>(h), static_cast<unsigned>(hz),
              static_cast<unsigned>(minScaleFrac), static_cast<unsigned>(maxScale),
              static_cast<unsigned>(uiMask));
        setProperty("IOMFBYUVSupportKey", kOSBooleanFalse);
        setProperty("IOMFBYUVPackedUnSupported", kOSBooleanTrue);
        setProperty("IOMFBYUV420UnSupported", kOSBooleanTrue);
        setProperty("IOMFBSupportsRotation", kOSBooleanFalse);

        // Binary-verified 24A446 QuartzCore IOMFBDisplay::update_framebuffer_locked@0x1847b5498:
        // Transport["Downstream"] is strictly CFEqual-matched against "DP" (1), "DVI" (2),
        // "HDMI" (3), "MIPI" (4), "VGA" (5); "DisplayPort" previously fell through to 0 (unknown).
        OSDictionary *transport = OSDictionary::withCapacity(2U);
        if (transport) {
            (void)extPutString(transport, "Upstream", "DP");
            (void)extPutString(transport, "Downstream", "DP");
            setProperty("Transport", transport);
            transport->release();
        }

        // Filter publishable EDID modes by DPU/CB2 scanout capability & trained DP link bandwidth
        // BEFORE building DisplayAttributes / TimingElements so NativeFormat* and TimingElements
        // stay 100% consistent and QuartzCore never selects an impossible mode!
        uint32_t linkRateKhz  = 0U;
        uint8_t  linkLanes    = 0U;
        bool     filterLink   = false;
        bool     sscEnabled   = false;
        uint32_t maxRefreshHz = TB376FC_DP_MAX_HZ_LEGACY_DEFAULT;
        dpReadLinkCaps(dpRtCtx, &linkRateKhz, &linkLanes, &filterLink, &sscEnabled, &maxRefreshHz);
        if (extState && extState->simMode) {
            filterLink = false;
        }
        Tb376fcDpTimingMode *pubModes = static_cast<Tb376fcDpTimingMode *>(
            IOMallocData(sizeof(Tb376fcDpTimingMode) * TB376FC_DP_MAX_MODES));
        uint32_t pubModeCnt = 0U;
        uint32_t natW = w;
        uint32_t natH = h;
        if (pubModes && extEdid && extEdid->modeCount > 0U) {
            uint32_t filtNatW = 0U, filtNatH = 0U;
            pubModeCnt = tb376fc_dp_ext_filter_publishable_modes_ex(
                extEdid, linkRateKhz, linkLanes, filterLink, sscEnabled, maxRefreshHz,
                pubModes, TB376FC_DP_MAX_MODES, &filtNatW, &filtNatH);
            if (filtNatW > 0U && filtNatH > 0U) {
                natW = filtNatW;
                natH = filtNatH;
            }
        }

        // Complete DisplayAttributes matching 24A446 CoreDisplay / NativeLegacyDisplay.cpp
        uint32_t rx = 41943U, ry = 21627U, gx = 19661U, gy = 39322U, bx = 9830U, by = 3932U, wx = 20493U, wy = 21561U;
        if (extEdid && extEdid->rawByteCount >= 35U) {
            const uint8_t *eb = extEdid->rawBytes;
            const uint32_t r10x = (static_cast<uint32_t>(eb[27]) << 2U) | ((eb[25] >> 6U) & 3U);
            const uint32_t r10y = (static_cast<uint32_t>(eb[28]) << 2U) | ((eb[25] >> 4U) & 3U);
            const uint32_t g10x = (static_cast<uint32_t>(eb[29]) << 2U) | ((eb[25] >> 2U) & 3U);
            const uint32_t g10y = (static_cast<uint32_t>(eb[30]) << 2U) | (eb[25] & 3U);
            const uint32_t b10x = (static_cast<uint32_t>(eb[31]) << 2U) | ((eb[26] >> 6U) & 3U);
            const uint32_t b10y = (static_cast<uint32_t>(eb[32]) << 2U) | ((eb[26] >> 4U) & 3U);
            const uint32_t w10x = (static_cast<uint32_t>(eb[33]) << 2U) | ((eb[26] >> 2U) & 3U);
            const uint32_t w10y = (static_cast<uint32_t>(eb[34]) << 2U) | (eb[26] & 3U);
            if (r10x > 0U && g10y > 0U && w10x > 0U && w10y > 0U) {
                rx = r10x << 6U; ry = r10y << 6U;
                gx = g10x << 6U; gy = g10y << 6U;
                bx = b10x << 6U; by = b10y << 6U;
                wx = w10x << 6U; wy = w10y << 6U;
            }
        }
        OSDictionary *attrs  = OSDictionary::withCapacity(16U);
        OSDictionary *prod   = OSDictionary::withCapacity(7U);
        OSDictionary *chroma = OSDictionary::withCapacity(3U);
        OSDictionary *white  = extMakePoint(wx, wy);
        if (attrs && prod && chroma && white) {
            const char *mfg  = (extEdid && extEdid->manufacturerId[0] != '\0') ? extEdid->manufacturerId : "DPX";
            const char *name = (extEdid && extEdid->monitorName[0] != '\0') ? extEdid->monitorName : "DP External";
            (void)extPutString(prod, "ManufacturerID", mfg);
            // Binary-verified 24A446 QuartzCore@0x1847b5298 reads LegacyManufacturerID as a CFNumber (16-bit EDID PNP ID).
            (void)extPutNumber(prod, "LegacyManufacturerID",
                               static_cast<uint64_t>(tb376fc_dp_ext_legacy_mfg_id(extEdid)), 32U);
            (void)extPutNumber(prod, "ProductID", extEdid ? extEdid->productId : 1ULL, 32U);
            (void)extPutNumber(prod, "SerialNumber", extEdid ? extEdid->serialNumber : 0ULL, 32U);
            (void)extPutString(prod, "ProductName", name);
            if (extEdid && extEdid->rawByteCount >= 18U) {
                (void)extPutNumber(prod, "WeekOfManufacture", static_cast<uint64_t>(extEdid->rawBytes[16]), 32U);
                (void)extPutNumber(prod, "YearOfManufacture",
                                   static_cast<uint64_t>(1990U + static_cast<uint32_t>(extEdid->rawBytes[17])), 32U);
            }
            (void)extPutPoint(chroma, "Red", rx, ry);
            (void)extPutPoint(chroma, "Green", gx, gy);
            (void)extPutPoint(chroma, "Blue", bx, by);
            (void)extPutNumber(white, "Gamma", 144179ULL, 32U);
            attrs->setObject("ProductAttributes", prod);
            attrs->setObject("Chromaticity", chroma);
            attrs->setObject("DefaultWhitePoint", white);
            attrs->setObject("DefaultColorSpaceIsSRGB", kOSBooleanFalse);
            attrs->setObject("SupportsPQEOTF", kOSBooleanFalse);
            attrs->setObject("External", kOSBooleanTrue);
            attrs->setObject("SupportsStandby", kOSBooleanTrue);
            // Fixed-rate external DP monitor (not VRR/ProMotion): report ContinuousFrequencySupport=0.
            (void)extPutNumber(attrs, "ContinuousFrequencySupport",
                               static_cast<uint64_t>(TB376FC_DP_EXT_CONT_FREQ_SUPPORT), 32U);
            (void)extPutNumber(attrs, "NativeFormatHorizontalPixels", natW, 32U);
            (void)extPutNumber(attrs, "NativeFormatVerticalPixels", natH, 32U);
            if (natH > 0U) {
                (void)extPutNumber(attrs, "PreciseAspectRatio", (static_cast<uint64_t>(natW) << 16U) / natH, 64U);
            }
            const uint32_t wCm = (extEdid && extEdid->widthCm > 0U)
                ? extEdid->widthCm : static_cast<uint32_t>(((static_cast<uint64_t>(natW) * 254ULL) / dpi + 50ULL) / 100ULL);
            const uint32_t hCm = (extEdid && extEdid->heightCm > 0U)
                ? extEdid->heightCm : static_cast<uint32_t>(((static_cast<uint64_t>(natH) * 254ULL) / dpi + 50ULL) / 100ULL);
            (void)extPutNumber(attrs, "MaxHorizontalImageSize", wCm, 32U);
            (void)extPutNumber(attrs, "MaxVerticalImageSize", hCm, 32U);
            setProperty("DisplayAttributes", attrs);
        }
        OSSafeReleaseNULL(white);
        OSSafeReleaseNULL(chroma);
        OSSafeReleaseNULL(prod);
        OSSafeReleaseNULL(attrs);

        // Binary-verified 24A446 QuartzCore IOMFBDisplay::update_digital_modes@0x1847b7dac..0x1847b92d0:
        //   ColorElements[j] & TimingElements[i]["ColorModes"][j] MUST have:
        //     ID (u64), PixelEncoding (0=RGB, u32), Depth (8, u32 — NOT "BitDepth"!),
        //     Colorimetry (16=sRGB, u32), EOTF (0=SDR, u32), DynamicRange (0=SDR, u32), IsVirtual (false).
        //   TimingElements[i] MUST have:
        //     ID (u64), Score (non-zero u32, preferred native mode highest!), IsVirtual (false), IsOverscanned (false),
        //     HorizontalAttributes { Active (u32), PixelRepetition (0, u32), Total (u32) },
        //     VerticalAttributes   { Active (u32), PixelRepetition (0, u32), Total (u32),
        //                            PreciseSyncRate (hz<<16, u32), SyncRate (hz, u32) },
        //     ColorModes (non-empty OSArray of color dicts matching top-level ColorElements IDs).
        constexpr unsigned kIoavElemId = 16U;
        constexpr unsigned kIoavElemScore = 24U;
        OSArray *colorElems = OSArray::withCapacity(1U);
        OSDictionary *fallbackColor = nullptr;
        OSObject *ioavColor = native_legacy_ioav_color(2U, 8U, 0U, 0U, 0U, 16U, false, nullptr, nullptr, nullptr, nullptr);
        if (colorElems) {
            if (ioavColor) {
                uint64_t cid = TB376FC_DP_EXT_COLOR_ID;
                uint32_t cscore = static_cast<uint32_t>(cid);
                unsigned char *cb = reinterpret_cast<unsigned char *>(ioavColor);
                dpCopyMem(cb + kIoavElemId, &cid, 8U);
                dpCopyMem(cb + kIoavElemScore, &cscore, 4U);
                colorElems->setObject(ioavColor);
            } else {
                fallbackColor = OSDictionary::withCapacity(8U);
                if (fallbackColor) {
                    (void)extPutNumber(fallbackColor, "ID", TB376FC_DP_EXT_COLOR_ID, 64U);
                    (void)extPutNumber(fallbackColor, "PixelEncoding", 0ULL, 32U);
                    (void)extPutNumber(fallbackColor, "Depth", 8ULL, 32U);
                    (void)extPutNumber(fallbackColor, "Colorimetry", 16ULL, 32U);
                    (void)extPutNumber(fallbackColor, "EOTF", 0ULL, 32U);
                    (void)extPutNumber(fallbackColor, "DynamicRange", 0ULL, 32U);
                    fallbackColor->setObject("IsVirtual", kOSBooleanFalse);
                    colorElems->setObject(fallbackColor);
                }
            }
            setProperty("ColorElements", colorElems);
        }

        const uint32_t modeCnt = (pubModeCnt > 0U) ? pubModeCnt : 1U;
        OSArray *timingElems = OSArray::withCapacity(modeCnt);
        OSArray *modesArr    = OSArray::withCapacity(modeCnt);
        if (timingElems && modesArr) {
            for (uint32_t i = 0U; i < modeCnt; ++i) {
                Tb376fcDpTimingMode m;
                if (pubModes && i < pubModeCnt) {
                    dpCopyMem(&m, &pubModes[i], sizeof(m));
                } else if (extState && extState->activeMode.hActive > 0U) {
                    dpCopyMem(&m, &extState->activeMode, sizeof(m));
                    m.preferred = true;
                } else {
                    dpZeroMem(&m, sizeof(m));
                    m.timingId = TB376FC_DP_EXT_TIMING_ID_BASE;
                    m.hActive = w; m.hFrontPorch = 48U; m.hSyncWidth = 32U; m.hBackPorch = 80U; m.hTotal = w + 160U;
                    m.vActive = h; m.vFrontPorch = 3U;  m.vSyncWidth = 6U;  m.vBackPorch = 14U; m.vTotal = h + 23U;
                    m.refreshHz = hz;
                    m.pixelClkKhz = static_cast<uint32_t>((static_cast<uint64_t>(m.hTotal) * m.vTotal * hz) / 1000ULL);
                    m.preferred = true;
                }
                const uint32_t mTid   = (m.timingId >= TB376FC_DP_EXT_TIMING_ID_BASE)
                    ? m.timingId : (TB376FC_DP_EXT_TIMING_ID_BASE + i);
                const uint32_t mScore = tb376fc_dp_ext_mode_score_for_policy(&m, i, maxRefreshHz);
                uint8_t tData[80];
                dpZeroMem(tData, sizeof(tData));
                auto putW = [&](unsigned off, uint32_t val) { dpCopyMem(tData + off, &val, 4U); };
                putW(4U, m.hTotal);
                putW(8U, m.hActive);
                putW(12U, m.hSyncWidth);
                putW(16U, m.hBackPorch);
                putW(20U, m.hFrontPorch);
                putW(28U, m.hSyncPos ? 1U : 0U);
                putW(36U, m.vTotal);
                putW(40U, m.vActive);
                putW(44U, m.vSyncWidth);
                putW(48U, m.vBackPorch);
                putW(52U, m.vFrontPorch);
                putW(56U, m.refreshHz << 16U);
                putW(68U, static_cast<uint32_t>(static_cast<uint64_t>(m.pixelClkKhz) * 1000ULL));
                OSObject *ioavTiming = native_legacy_ioav_timing(tData, 2U, 4U);
                if (ioavTiming) {
                    uint64_t tid64 = mTid;
                    uint32_t tscore = mScore;
                    unsigned char *tb = reinterpret_cast<unsigned char *>(ioavTiming);
                    dpCopyMem(tb + kIoavElemId, &tid64, 8U);
                    dpCopyMem(tb + kIoavElemScore, &tscore, 4U);
                    if (colorElems && ioavColor) {
                        native_legacy_ioav_timing_colors(ioavTiming, colorElems);
                    }
                    timingElems->setObject(ioavTiming);
                    ioavTiming->release();
                } else {
                    OSDictionary *td    = OSDictionary::withCapacity(10U);
                    OSDictionary *hAttr = OSDictionary::withCapacity(4U);
                    OSDictionary *vAttr = OSDictionary::withCapacity(6U);
                    OSArray *cModes     = OSArray::withCapacity(1U);
                    if (td && hAttr && vAttr && cModes) {
                        (void)extPutNumber(td, "ID", mTid, 64U);
                        (void)extPutNumber(td, "Score", mScore, 32U);
                        td->setObject("IsVirtual", kOSBooleanFalse);
                        td->setObject("IsOverscanned", kOSBooleanFalse);
                        (void)extPutNumber(hAttr, "Active", m.hActive, 32U);
                        (void)extPutNumber(hAttr, "PixelRepetition", 0ULL, 32U);
                        (void)extPutNumber(hAttr, "Total", m.hTotal, 32U);
                        (void)extPutNumber(vAttr, "Active", m.vActive, 32U);
                        (void)extPutNumber(vAttr, "PixelRepetition", 0ULL, 32U);
                        (void)extPutNumber(vAttr, "Total", m.vTotal, 32U);
                        (void)extPutNumber(vAttr, "PreciseSyncRate", static_cast<uint64_t>(m.refreshHz) << 16U, 32U);
                        (void)extPutNumber(vAttr, "SyncRate", m.refreshHz, 32U);
                        td->setObject("HorizontalAttributes", hAttr);
                        td->setObject("VerticalAttributes", vAttr);
                        if (fallbackColor) {
                            cModes->setObject(fallbackColor);
                        }
                        td->setObject("ColorModes", cModes);
                        (void)extPutNumber(td, "PixelClock", static_cast<uint64_t>(m.pixelClkKhz) * 1000ULL, 64U);
                        td->setObject("Preferred", m.preferred ? kOSBooleanTrue : kOSBooleanFalse);
                        timingElems->setObject(td);
                    }
                    OSSafeReleaseNULL(cModes);
                    OSSafeReleaseNULL(vAttr);
                    OSSafeReleaseNULL(hAttr);
                    OSSafeReleaseNULL(td);
                }
                OSDictionary *md = OSDictionary::withCapacity(6U);
                if (md) {
                    (void)extPutNumber(md, "TimingID", mTid, 32U);
                    (void)extPutNumber(md, "Width", m.hActive, 32U);
                    (void)extPutNumber(md, "Height", m.vActive, 32U);
                    (void)extPutNumber(md, "RefreshHz", m.refreshHz, 32U);
                    (void)extPutNumber(md, "PixelClockKhz", m.pixelClkKhz, 32U);
                    md->setObject("Preferred", m.preferred ? kOSBooleanTrue : kOSBooleanFalse);
                    modesArr->setObject(md);
                    md->release();
                }
            }
            setProperty("TimingElements", timingElems);
            setProperty("TimingModes", modesArr);
        }
        if (pubModes) {
            IOFreeData(pubModes, sizeof(Tb376fcDpTimingMode) * TB376FC_DP_MAX_MODES);
        }
        OSSafeReleaseNULL(modesArr);
        OSSafeReleaseNULL(timingElems);
        OSSafeReleaseNULL(fallbackColor);
        OSSafeReleaseNULL(ioavColor);
        OSSafeReleaseNULL(colorElems);
    }

    bool extGpuFenceReadyLocked(const OriginalLegacySwapRequest *req, bool *outGpuKnown) {
        if (outGpuKnown) {
            *outGpuKnown = false;
        }
        uint32_t sub = 0U, ret = 0U;
        uint32_t detail[3] = { 0U, 0U, 4U };
        const bool known = native_adreno_fences_detail(&sub, &ret, detail);
        if (!known) {
            extFenceFor = nullptr;
            extFenceCaptured = false;
            return true;
        }
        if (outGpuKnown) {
            *outGpuKnown = true;
        }
        if (extFenceFor != req) {
            extFenceFor      = req;
            extFenceTarget   = sub;
            extFenceSince    = mach_absolute_time();
            extFenceCaptured = true;
        }
        if (static_cast<int32_t>(ret - extFenceTarget) >= 0) {
            extFenceFor      = nullptr;
            extFenceCaptured = false;
            return true;
        }
        uint64_t ns = 0ULL;
        absolutetime_to_nanoseconds(mach_absolute_time() - extFenceSince, &ns);
        if (ns >= TB376FC_DP_EXT_FENCE_TIMEOUT_NS) {
            extFenceFor      = nullptr;
            extFenceCaptured = false;
            return true; // Bounded 500 ms fallback so external swaps never deadlock
        }
        if (extFenceTimer) {
            extRotFenceWaits += 1U;
            (void)extFenceTimer->setTimeoutUS(TB376FC_DP_EXT_FENCE_POLL_US);
        }
        return false;
    }

    bool retireExtSwapLocked(const OriginalLegacySwapRequest *req) {
        if (!extActivateOnlyPendingSwap(req)) {
            return false;
        }
        removeExtValidated(req);
        IOMobileFramebufferLegacy::completeCurrentSwap();
        return true;
    }

    void retireFailedExtSwapLocked(const OriginalLegacySwapRequest *req) {
        extTransferred = true;
        const bool retired = retireExtSwapLocked(req);
        extTransferred = false;
        if (retired) {
            extRekick = true;
        }
    }

    bool validateSwapInternal(
        const OriginalLegacySwapRequest *request,
        bool postStart,
        bool *outWaitReady) {
        if (outWaitReady) {
            *outWaitReady = false;
        }
        ExtDecodedSwap decoded;
        dpZeroMem(&decoded, sizeof(decoded));
        uint32_t rejectReason = TB376FC_DP_EXT_REJECT_NONE;
        uint32_t surfW = 0U, surfH = 0U, surfFmt = 0U, surfPlanes = 0U;

        auto logReject = [&](uint32_t reason) {
            removeExtValidated(request);
            extDiagRejectCount += 1U;
            const uint32_t cap = isExtRotDiagOn() ? 32U : 3U;
            if (extDiagRejectCount <= cap || (extDiagRejectCount & 255U) == 0U) {
                dpRingLog(TB376FC_OTGR_EVT_DP_EXT_DISP, 10U,
                          (reason << 24U) | (decoded.layer << 16U) | (extDiagRejectCount & UINT32_C(0xffff)),
                          (surfW << 16U) | (surfH & UINT32_C(0xffff)),
                          surfFmt != 0U ? surfFmt : decoded.m0);
                IOLog("[tb376fc-dp-ext] rej#%u r=%u m=%x/%x/%x o=%u/%u/%u L=%u s=%ux%u f=%08x/%u src=%u,%u,%u,%u dst=%u,%u,%u,%u t=%u\n",
                      extDiagRejectCount, reason, decoded.m0, decoded.m1, decoded.m2,
                      decoded.o0, decoded.o1, decoded.o2, decoded.layer,
                      surfW, surfH, surfFmt, surfPlanes,
                      decoded.srcX, decoded.srcY, decoded.srcW, decoded.srcH,
                      decoded.dstX, decoded.dstY, decoded.dstW, decoded.dstH,
                      decoded.transform);
            }
        };

        if (!request || !extState || !extState->connected || !extState->powered ||
            __atomic_load_n(&extPmSuspended, __ATOMIC_ACQUIRE) != 0U) {
            logReject(TB376FC_DP_EXT_REJECT_STATE);
            return false;
        }
        uint32_t width = 0U, height = 0U;
        getDisplayDimensions(&width, &height);
        bool waitReady = false;
        if (!extDecodeSwapRequest(request, width, height, postStart, &decoded, &rejectReason, &waitReady)) {
            if (waitReady) {
                if (outWaitReady) {
                    *outWaitReady = true;
                }
                return false;
            }
            if (decoded.surface && decoded.surface->metaCast("IOSurface")) {
                surfW      = static_cast<uint32_t>(native_legacy_surface_width(decoded.surface));
                surfH      = static_cast<uint32_t>(native_legacy_surface_height(decoded.surface));
                surfFmt    = native_legacy_surface_format(decoded.surface);
                surfPlanes = native_legacy_surface_planes(decoded.surface);
            }
            logReject(rejectReason);
            return false;
        }

        // Blank swap path (all layers disabled over background color)
        if (decoded.isBlank) {
            Tb376fcDpExtSwapReq blankReq;
            dpZeroMem(&blankReq, sizeof(blankReq));
            blankReq.isBlank = true;
            blankReq.bgColor = decoded.bgColor;
            if (!tb376fc_dp_ext_disp_validate_swap(extState, &blankReq)) {
                logReject(extState->lastRejectReason);
                return false;
            }
            addExtValidated(request);
            return true;
        }

        OSObject *surface = decoded.surface;
        surfW      = static_cast<uint32_t>(native_legacy_surface_width(surface));
        surfH      = static_cast<uint32_t>(native_legacy_surface_height(surface));
        surfFmt    = native_legacy_surface_format(surface);
        surfPlanes = native_legacy_surface_planes(surface);

        IOMemoryDescriptor *memory = native_legacy_surface_descriptor(surface);
        if (!memory || !memory->metaCast("IOMemoryDescriptor")) {
            logReject(TB376FC_DP_EXT_REJECT_MEMORY);
            return false;
        }

        Tb376fcDpExtSwapReq swapReq;
        dpZeroMem(&swapReq, sizeof(swapReq));
        swapReq.surfaceKey  = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(surface));
        swapReq.width       = surfW;
        swapReq.height      = surfH;
        swapReq.strideBytes = static_cast<uint32_t>(native_legacy_surface_stride(surface));
        swapReq.format      = surfFmt;
        swapReq.planes      = surfPlanes;
        swapReq.allocBytes  = native_legacy_surface_allocation(surface);
        swapReq.memLength   = static_cast<uint64_t>(memory->getLength());
        swapReq.isBlank     = false;
        swapReq.srcX        = decoded.srcX;
        swapReq.srcY        = decoded.srcY;
        swapReq.srcW        = decoded.srcW;
        swapReq.srcH        = decoded.srcH;
        swapReq.dstX        = decoded.dstX;
        swapReq.dstY        = decoded.dstY;
        swapReq.dstW        = decoded.dstW;
        swapReq.dstH        = decoded.dstH;
        swapReq.bgColor     = decoded.bgColor;
        swapReq.transform   = decoded.transform;
        swapReq.layerIndex  = decoded.layer;

        if (!tb376fc_dp_ext_disp_validate_swap(extState, &swapReq)) {
            logReject(extState->lastRejectReason);
            return false;
        }
        addExtValidated(request);
        return true;
    }

    void kickExtOnceLocked() {
        if (!extState || !extState->connected || !extState->powered ||
            __atomic_load_n(&extPmSuspended, __ATOMIC_ACQUIRE) != 0U) {
            // Drain any racing swap that passed unlocked validateSwap() just before unplug/power-off/suspend
            // and arrived in fPendingSwaps via swap_submit_gated AFTER onHotplugDisconnect()/onPmQuiesceBeforeSuspend().
            if (!extTransferred &&
                (extCurrentSwapRequest() != nullptr || extPendingSwapRequest() != nullptr)) {
                const uint32_t drained = drainAllExtSwapsLocked(3U);
                logExtPlug2Diag("kick-off", nullptr, drained);
            }
            return;
        }
        if (extTransferred) {
            return;
        }
        const OriginalLegacySwapRequest *req = extPendingSwapRequest();
        if (extDiagKickLogged == 0U && extState->hotplugConnects >= 2U) {
            extDiagKickLogged = 1U;
            logExtPlug2Diag("kick", req, extState->hotplugConnects);
        }
        if (!req) {
            return;
        }
        if (!isExtValidated(req)) {
            // Never wedge fPendingSwaps on an unvalidated head (e.g. table eviction or post-timeout):
            // re-validate post-start; defer cleanly if m0!=m1 (waitReady), otherwise retire if invalid.
            logExtPlug2Diag("kick-unval", req, 0U);
            bool waitReady = false;
            if (!validateSwapInternal(req, true, &waitReady)) {
                if (!waitReady) {
                    retireFailedExtSwapLocked(req);
                }
                return;
            }
        }

        // Wait for Adreno GPU fence completion before flipping DMA_0/DMA_1!
        bool gpuKnown = false;
        if (!extGpuFenceReadyLocked(req, &gpuKnown)) {
            return;
        }

        uint32_t dispW = 0U, dispH = 0U;
        getDisplayDimensions(&dispW, &dispH);
        ExtDecodedSwap decoded;
        uint32_t decReason = TB376FC_DP_EXT_REJECT_NONE;
        bool waitReady = false;
        if (!extDecodeSwapRequest(req, dispW, dispH, true, &decoded, &decReason, &waitReady)) {
            if (waitReady) {
                return; // IOSurface not yet signaled ready by IOMFB (m0 != m1); do NOT retire!
            }
            if (extDiagErrCount < 4U) {
                extDiagErrCount += 1U;
                dpRingLog(TB376FC_OTGR_EVT_DP_EXT_DISP, 12U,
                          (UINT32_C(1) << 24U) | ((decReason & 0xffU) << 16U) |
                              ((decoded.layer & 0xffU) << 8U) | (decoded.surfNonNullMask & 0xffU),
                          decoded.m0, decoded.m1);
                IOLog("[tb376fc-dp-ext] swp-err#%u s=1 r=%u L=%u sn=%x m=%x/%x/%x o=%u/%u/%u d=%ux%u\n",
                      extDiagErrCount, decReason, decoded.layer, decoded.surfNonNullMask,
                      decoded.m0, decoded.m1, decoded.m2,
                      decoded.o0, decoded.o1, decoded.o2, dispW, dispH);
            }
            retireFailedExtSwapLocked(req);
            return;
        }

        Tb376fcDpMmioOps mmio;
        dpFillMmioOps(dpRtCtx, &mmio);
        Tb376fcDpExtCb2Ops cb2;
        cb2.ctx     = nullptr;
        cb2.mapSlot = xnuDpExtCb2MapSlot;

        if (decoded.isBlank) {
            uint32_t preFrame = 0U;
            const bool havePreFrame = extState->dpuConfigured && !extState->simMode && (mmio.read32 != nullptr) &&
                (dpSafeRead32(&mmio, TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_FRAME_COUNT, &preFrame, true) == TB376FC_DP_OK);
            Tb376fcDpExtSwapReq blankReq;
            dpZeroMem(&blankReq, sizeof(blankReq));
            blankReq.isBlank = true;
            blankReq.bgColor = decoded.bgColor;
            uint64_t flipIova = 0ULL;
            const int bRc = tb376fc_dp_ext_disp_submit_swap(extState, &blankReq, &mmio, &cb2, &flipIova);
            if (extDiagBlankCount < 3U) {
                extDiagBlankCount += 1U;
                dpRingLog(TB376FC_OTGR_EVT_DP_EXT_DISP, 11U, extDiagBlankCount, decoded.bgColor,
                          static_cast<uint32_t>(bRc));
                IOLog("[tb376fc-dp-ext] blank#%u bg=%08x rc=%d dpu=%u\n",
                      extDiagBlankCount, decoded.bgColor, bRc, extState->dpuConfigured ? 1U : 0U);
            }
            if (!useVsyncRetireLocked()) {
                extLatchPreFrame    = preFrame;
                extLatchHaveFrame   = havePreFrame;
                extLatchStart       = mach_absolute_time();
                extPendingRetireReq = req;
                extTransferred      = true;
                extLatchPending     = true;
                (void)extLatchTimer->setTimeoutUS(500U);
                armExtVsyncLocked();
            } else if (extVsyncTimer) {
                extPendingRetireReq = req;
                extTransferred      = true;
                extLatchPending     = true;
                extLatchHaveFrame   = false;
                armExtVsyncLocked();
            } else {
                retireFailedExtSwapLocked(req);
            }
            return;
        }
        OSObject *surface = decoded.surface;
        if (!surface || !surface->metaCast("IOSurface") || !extPages) {
            if (extDiagErrCount < 4U) {
                extDiagErrCount += 1U;
                dpRingLog(TB376FC_OTGR_EVT_DP_EXT_DISP, 12U, (UINT32_C(2) << 24U) | 1U,
                          decoded.layer, extPages ? 1U : 0U);
                IOLog("[tb376fc-dp-ext] swp-err#%u s=2 r=surf L=%u pg=%u\n",
                      extDiagErrCount, decoded.layer, extPages ? 1U : 0U);
            }
            retireFailedExtSwapLocked(req);
            return;
        }

        IOMemoryDescriptor *memory = native_legacy_surface_descriptor(surface);
        if (!memory || !memory->metaCast("IOMemoryDescriptor")) {
            if (extDiagErrCount < 4U) {
                extDiagErrCount += 1U;
                dpRingLog(TB376FC_OTGR_EVT_DP_EXT_DISP, 12U, (UINT32_C(2) << 24U) | 2U, decoded.layer, 0U);
                IOLog("[tb376fc-dp-ext] swp-err#%u s=2 r=mem L=%u\n", extDiagErrCount, decoded.layer);
            }
            retireFailedExtSwapLocked(req);
            return;
        }

        const uint64_t surfKey = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(surface));
        const uint64_t stride  = native_legacy_surface_stride(surface);
        const uint64_t alloc   = native_legacy_surface_allocation(surface);
        const uint64_t memLen  = static_cast<uint64_t>(memory->getLength());

        Tb376fcDpExtSwapReq swapReq;
        dpZeroMem(&swapReq, sizeof(swapReq));
        swapReq.surfaceKey  = surfKey;
        swapReq.width       = static_cast<uint32_t>(native_legacy_surface_width(surface));
        swapReq.height      = static_cast<uint32_t>(native_legacy_surface_height(surface));
        swapReq.strideBytes = static_cast<uint32_t>(stride);
        swapReq.format      = native_legacy_surface_format(surface);
        swapReq.planes      = native_legacy_surface_planes(surface);
        swapReq.allocBytes  = alloc;
        swapReq.memLength   = memLen;
        swapReq.isBlank     = false;
        swapReq.srcX        = decoded.srcX;
        swapReq.srcY        = decoded.srcY;
        swapReq.srcW        = decoded.srcW;
        swapReq.srcH        = decoded.srcH;
        swapReq.dstX        = decoded.dstX;
        swapReq.dstY        = decoded.dstY;
        swapReq.dstW        = decoded.dstW;
        swapReq.dstH        = decoded.dstH;
        swapReq.bgColor     = decoded.bgColor;
        swapReq.transform   = decoded.transform;
        swapReq.layerIndex  = decoded.layer;

        // Check if already pinned & mapped in one of our 4 disjoint external CB2 slots
        bool isCached = false;
        int32_t cachedSlotIdx = -1;
        for (uint32_t s = 0U; s < TB376FC_DP_CB2_EXT_SLOTS; ++s) {
            if (extSlotSurf[s] == surface && extSlotMem[s] == memory &&
                extState->slots[s].surfaceKey == surfKey &&
                extState->slots[s].strideBytes == swapReq.strideBytes &&
                extState->slots[s].pageCount > 0U) {
                isCached = true;
                cachedSlotIdx = static_cast<int32_t>(s);
                break;
            }
        }

        bool preparedHere = false;
        uint64_t firstPa = (cachedSlotIdx >= 0) ? extSlotFirstPa[cachedSlotIdx] : 0ULL;
        if (!isCached) {
            if (memLen > TB376FC_DP_CB2_EXT_SLOT_BYTES || memory->prepare() != kIOReturnSuccess) {
                if (extDiagErrCount < 4U) {
                    extDiagErrCount += 1U;
                    dpRingLog(TB376FC_OTGR_EVT_DP_EXT_DISP, 12U, 2U, static_cast<uint32_t>(memLen), swapReq.strideBytes);
                    IOLog("[tb376fc-dp-ext] swp-err#%u stage=2 rc=-1 L=%u s=%ux%u st=%u mem=%llu\n",
                          extDiagErrCount, decoded.layer, swapReq.width, swapReq.height, swapReq.strideBytes,
                          static_cast<unsigned long long>(memLen));
                }
                retireFailedExtSwapLocked(req);
                return;
            }
            preparedHere = true;
            uint32_t pageCnt = 0U;
            bool walkOk = true;
            for (IOByteCount off = 0U; off < static_cast<IOByteCount>(memLen) && walkOk; ) {
                IOByteCount segLen = 0U;
                const addr64_t pa = memory->getPhysicalSegment(off, &segLen, kIOMemoryMapperNone);
                if (pa == 0U || (pa & UINT64_C(0xfff)) != 0U || segLen == 0U) {
                    walkOk = false;
                    break;
                }
                for (IOByteCount at = 0U;
                     at < segLen && (off + at) < static_cast<IOByteCount>(memLen) &&
                     pageCnt < TB376FC_DP_EXT_MAX_PAGES_PER_SLOT;
                     at += 4096U) {
                    extPages[pageCnt++] = static_cast<uint64_t>(pa) + static_cast<uint64_t>(at);
                }
                off += segLen;
            }
            if (!walkOk || pageCnt == 0U) {
                (void)memory->complete();
                if (extDiagErrCount < 4U) {
                    extDiagErrCount += 1U;
                    dpRingLog(TB376FC_OTGR_EVT_DP_EXT_DISP, 12U, 3U, pageCnt, static_cast<uint32_t>(memLen));
                    IOLog("[tb376fc-dp-ext] swp-err#%u stage=3 rc=-1 L=%u s=%ux%u pg=%u mem=%llu\n",
                          extDiagErrCount, decoded.layer, swapReq.width, swapReq.height, pageCnt,
                          static_cast<unsigned long long>(memLen));
                }
                retireFailedExtSwapLocked(req);
                return;
            }
            firstPa           = extPages[0];
            swapReq.pages     = extPages;
            swapReq.pageCount = pageCnt;
        }

        // Match disp0: downgrade GPU BO to NC when DPU CB2 LLCC is inactive, or clear
        // hasCacheable without NC downgrade when DPU CB2 LLCC WBWA/ISH is active.
        const uint32_t dpuLlccActive = tb376fc_dpu_llcc_is_active();
        if (tb376fc_dp_ext_should_mark_scanout_pa(preparedHere, firstPa, dpuLlccActive)) {
            tb376fc_a825_mark_dpu_scanout_pa(firstPa);
        } else if (tb376fc_dp_ext_should_mark_scanout_llcc_pa(preparedHere, firstPa, dpuLlccActive)) {
            (void)tb376fc_a825_mark_dpu_scanout_llcc_pa(firstPa);
        }
        if (!gpuKnown) {
            IOMemoryMap *view = memory->map();
            if (view) {
                flush_dcache64(static_cast<addr64_t>(view->getVirtualAddress()),
                               static_cast<unsigned>(view->getLength()), 0);
                view->release();
            }
        }

        const bool wasDpuConfigured = extState->dpuConfigured;
        uint32_t preFrame = 0U;
        const bool havePreFrame = wasDpuConfigured && !extState->simMode && (mmio.read32 != nullptr) &&
            (dpSafeRead32(&mmio, TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_FRAME_COUNT, &preFrame, true) == TB376FC_DP_OK);
        uint64_t flipIova = 0ULL;
        const int rc = tb376fc_dp_ext_disp_submit_swap(extState, &swapReq, &mmio, &cb2, &flipIova);
        if (rc != TB376FC_DP_OK) {
            if (preparedHere) {
                (void)memory->complete();
            }
            for (uint32_t s = 0U; s < TB376FC_DP_CB2_EXT_SLOTS; ++s) {
                if (extState->slots[s].surfaceKey == 0ULL && (extSlotSurf[s] || extSlotMem[s])) {
                    if (extSlotMem[s]) {
                        (void)extSlotMem[s]->complete();
                        OSSafeReleaseNULL(extSlotMem[s]);
                    }
                    OSSafeReleaseNULL(extSlotSurf[s]);
                    extSlotFirstPa[s] = 0ULL;
                }
            }
            if (extDiagErrCount < 4U) {
                extDiagErrCount += 1U;
                dpRingLog(TB376FC_OTGR_EVT_DP_EXT_DISP, 12U, 4U, static_cast<uint32_t>(rc), swapReq.format);
                IOLog("[tb376fc-dp-ext] swp-err#%u stage=4 rc=%d L=%u s=%ux%u st=%u mem=%llu\n",
                      extDiagErrCount, rc, decoded.layer, swapReq.width, swapReq.height, swapReq.strideBytes,
                      static_cast<unsigned long long>(memLen));
            }
            retireFailedExtSwapLocked(req);
            return;
        }

        if (extDiagAcceptCount < 3U) {
            extDiagAcceptCount += 1U;
            const uint32_t tpgToDpu = (!wasDpuConfigured && extState->dpuConfigured) ? 1U : 0U;
            dpRingLog(TB376FC_OTGR_EVT_DP_EXT_DISP, 11U,
                      (swapReq.width << 16U) | (swapReq.height & UINT32_C(0xffff)),
                      static_cast<uint32_t>(flipIova),
                      (tpgToDpu << 24U) | (decoded.layer << 16U) | (swapReq.strideBytes & UINT32_C(0xffff)));
            IOLog("[tb376fc-dp-ext] swp#%u L=%u s=%ux%u f=%08x/%u st=%u src=%u,%u,%u,%u dst=%u,%u,%u,%u io=%08x rc=%d t2d=%u\n",
                  extDiagAcceptCount, decoded.layer, swapReq.width, swapReq.height,
                  swapReq.format, swapReq.planes, swapReq.strideBytes,
                  swapReq.srcX, swapReq.srcY, swapReq.srcW, swapReq.srcH,
                  swapReq.dstX, swapReq.dstY, swapReq.dstW, swapReq.dstH,
                  static_cast<uint32_t>(flipIova), rc, tpgToDpu);
        }

        if (preparedHere) {
            const int32_t slot = extState->shownSlot;
            if (slot >= 0 && slot < static_cast<int32_t>(TB376FC_DP_CB2_EXT_SLOTS)) {
                if (extSlotMem[slot]) {
                    (void)extSlotMem[slot]->complete();
                    OSSafeReleaseNULL(extSlotMem[slot]);
                }
                OSSafeReleaseNULL(extSlotSurf[slot]);
                surface->retain();
                memory->retain();
                extSlotSurf[slot]    = surface;
                extSlotMem[slot]     = memory;
                extSlotFirstPa[slot] = firstPa;
            } else {
                (void)memory->complete();
            }
        }

        logRotDiagExtLocked(memory, &swapReq, &mmio, preparedHere);
        logExtCompDiagLocked(memory, &swapReq, preparedHere);

        // Defer completeCurrentSwap() until HW CTL_1_FLUSH clears + INTF_0 VSync latches!
        // In test-only simMode (dpuConfigured=false), retire cleanly on 60 Hz extVsyncTimer with 0 MMIO.
        if (!useVsyncRetireLocked()) {
            extLatchPreFrame    = preFrame;
            extLatchHaveFrame   = havePreFrame;
            extLatchStart       = mach_absolute_time();
            extPendingRetireReq = req;
            extTransferred      = true;
            extLatchPending     = true;
            (void)extLatchTimer->setTimeoutUS(500U);
            armExtVsyncLocked();
        } else if (extVsyncTimer) {
            extPendingRetireReq = req;
            extTransferred      = true;
            extLatchPending     = true;
            extLatchHaveFrame   = false;
            armExtVsyncLocked();
        } else {
            tb376fc_dp_ext_disp_mark_latched(extState);
            extTransferred = true;
            if (retireExtSwapLocked(req)) {
                extTransferred = false;
                extRekick      = true;
            }
        }
    }

public:
    bool init(OSDictionary *properties = nullptr) override {
        return IOMobileFramebufferLegacy::init(properties);
    }

    bool bindRuntime(
        void *rtCtx,
        const Tb376fcDpEdidInfo *edid,
        const Tb376fcDpTimingMode *mode,
        const Tb376fcDpDpuTopology *topo,
        const uint8_t uuid[16]) {
        dpRtCtx = rtCtx;
        if (!extState) {
            extState = static_cast<Tb376fcDpExtDisplayState *>(IOMallocData(sizeof(Tb376fcDpExtDisplayState)));
            if (!extState) {
                return false;
            }
            tb376fc_dp_ext_disp_init(extState);
        }
        if (!extEdid) {
            extEdid = static_cast<Tb376fcDpEdidInfo *>(IOMallocData(sizeof(Tb376fcDpEdidInfo)));
            if (!extEdid) {
                return false;
            }
            dpZeroMem(extEdid, sizeof(*extEdid));
        }
        if (edid) {
            dpCopyMem(extEdid, edid, sizeof(*extEdid));
        }
        if (mode && mode->hActive >= 320U && mode->vActive >= 200U) {
            (void)tb376fc_dp_ext_disp_connect(extState, extEdid, mode, topo, uuid);
        } else if (uuid) {
            dpCopyMem(extState->uuid, uuid, 16U);
            tb376fc_dp_ext_disp_format_uuid_str(extState->uuid, extState->uuidStr);
        }
        return true;
    }

    bool isMainDisplay() override {
        return false;
    }

    // Verified 24A446 IOMobileFramebufferUserClient sel 22 (0xfffffe000a280a98, slot 185, PAC 0xa299)
    IOReturn setDisplayDevice(uint32_t device) override {
        if (extState) {
            extState->displayDevice = device;
        }
        dpRingLog(TB376FC_OTGR_EVT_DP_EXT_DISP, 8U, device,
                  (extState && extState->connected) ? 1U : 0U,
                  extState ? extState->timingId : 0U);
        return kIOReturnSuccess;
    }

    // Verified 24A446 IOMobileFramebufferUserClient sel 23 (0xfffffe000a280ad8, slot 187, PAC 0x6110)
    // Returning kIOReturnUnsupported wipes all PerModeInfo in QuartzCore update_framebuffer_locked!
    IOReturn setDigitalOutMode(uint32_t colorID, uint32_t timingID) override {
        struct ModeArgs {
            uint32_t colorID;
            uint32_t timingID;
        };
        ModeArgs args = { colorID, timingID };
        auto action = [](OSObject *owner, void *a0, void *, void *, void *) -> IOReturn {
            Tb376fcExternalDisplay *self = static_cast<Tb376fcExternalDisplay *>(owner);
            const ModeArgs *a = static_cast<const ModeArgs *>(a0);
            if (!self->extState || !a) {
                return kIOReturnNotReady;
            }
            const bool wasDpuCfg = self->extState->dpuConfigured;
            const int32_t prevShownSlot = self->extState->shownSlot;
            Tb376fcDpDpuTopology prevTopo;
            dpCopyMem(&prevTopo, &self->extState->dpuTopo, sizeof(prevTopo));
            Tb376fcDpTimingMode prevMode;
            dpCopyMem(&prevMode, &self->extState->activeMode, sizeof(prevMode));
            const uint32_t prevW = self->extState->width;
            const uint32_t prevH = self->extState->height;
            const uint32_t prevHz = self->extState->refreshHz;
            const uint32_t prevDpi = self->extState->dpi;
            const uint32_t prevTid = self->extState->timingId;
            const uint32_t prevCid = self->extState->colorId;
            const uint32_t prevPclk = self->extState->activeMode.pixelClkKhz;

            // Validate candidate timing is scanout-capable & fits trained DP link BEFORE mutating state or quiescing DPU.
            const Tb376fcDpTimingMode *candMode = nullptr;
            if (self->extEdid && self->extEdid->modeCount > 0U && a->timingID != 0U) {
                const uint32_t cnt = (self->extEdid->modeCount <= TB376FC_DP_MAX_MODES)
                    ? self->extEdid->modeCount : TB376FC_DP_MAX_MODES;
                for (uint32_t i = 0U; i < cnt; ++i) {
                    const uint32_t candId = (self->extEdid->modes[i].timingId >= TB376FC_DP_EXT_TIMING_ID_BASE)
                        ? self->extEdid->modes[i].timingId : (TB376FC_DP_EXT_TIMING_ID_BASE + i);
                    if (candId == a->timingID) {
                        candMode = &self->extEdid->modes[i];
                        break;
                    }
                }
            }
            if (candMode) {
                if (!tb376fc_dp_mode_is_scanout_capable(candMode, 5120U)) {
                    return kIOReturnBadArgument;
                }
                if (!self->extState->simMode) {
                    const uint32_t candHz = (candMode->refreshHz >= 24U && candMode->refreshHz <= 240U)
                        ? candMode->refreshHz : 60U;
                    const bool willChange = (candMode->hActive != prevW) || (candMode->vActive != prevH) ||
                                            (candHz != prevHz) || (candMode->pixelClkKhz != prevPclk);
                    if (willChange && !dpCanFitModeOnLink(self->dpRtCtx, candMode)) {
                        return kIOReturnBadArgument;
                    }
                }
            }

            const int rc = tb376fc_dp_ext_disp_set_digital_out_mode(
                self->extState, self->extEdid, a->colorID, a->timingID);
            if (rc != TB376FC_DP_OK) {
                return kIOReturnBadArgument;
            }
            const bool modeChanged = (self->extState->width != prevW) ||
                                     (self->extState->height != prevH) ||
                                     (self->extState->refreshHz != prevHz) ||
                                     (self->extState->activeMode.pixelClkKhz != prevPclk);
            if (modeChanged) {
                // 1. Restore pre-switch dpuConfigured/shownSlot transiently so prepare_mode_switch
                //    quiesces DPU with prevTopo + 25 ms AXI drain BEFORE unmapping old CB2 slots!
                self->extState->dpuConfigured = wasDpuCfg;
                self->extState->shownSlot     = prevShownSlot;
                Tb376fcDpMmioOps mmio;
                dpFillMmioOps(self->dpRtCtx, &mmio);
                Tb376fcDpExtCb2Ops cb2;
                cb2.ctx     = nullptr;
                cb2.mapSlot = xnuDpExtCb2MapSlot;
                (void)tb376fc_dp_ext_disp_prepare_mode_switch(self->extState, &prevTopo, &mmio, &cb2);
                self->releaseAllSlotSurfacesLocked();

                // 2. Drain pending latch AND any stale pre-mode-switch swaps in fPendingSwaps cleanly
                //    AFTER DPU quiesce + CB2 unmap so WindowServer immediately submits new-mode frames!
                (void)self->drainAllExtSwapsLocked(5U);
                self->extTransferred = false;
                self->extCompBurstLeft = 8U;

                if (!self->extState->simMode) {
                    const int linkRc = dpReconfigureLinkForMode(
                        self->dpRtCtx, &self->extState->activeMode, wasDpuCfg);
                    if (linkRc != TB376FC_DP_OK) {
                        IOLog("[tb376fc-dp-ext] mode switch %ux%u@%u link reconfig failed rc=%d; rolling back to %ux%u@%u\n",
                              self->extState->width, self->extState->height, self->extState->refreshHz,
                              linkRc, prevW, prevH, prevHz);
                        self->extState->width     = prevW;
                        self->extState->height    = prevH;
                        self->extState->refreshHz = prevHz;
                        self->extState->dpi       = prevDpi;
                        self->extState->timingId  = prevTid;
                        self->extState->colorId   = prevCid;
                        dpCopyMem(&self->extState->activeMode, &prevMode, sizeof(self->extState->activeMode));
                        dpCopyMem(&self->extState->dpuTopo, &prevTopo, sizeof(self->extState->dpuTopo));
                        if (prevMode.hActive > 0U && prevMode.pixelClkKhz > 0U) {
                            (void)dpReconfigureLinkForMode(self->dpRtCtx, &prevMode, false);
                        }
                        if (prevW > 0U && prevH > 0U) {
                            self->extInstallBootDimensions(prevW, prevH);
                            dpUpdateExtNubMode(self->dpRtCtx, prevW, prevH, prevHz, prevDpi);
                        }
                        self->updateVsyncRateLocked(prevHz > 0U ? prevHz : 60U);
                        self->publishExternalPropertiesLocked();
                        (void)native_legacy_set_refresh_properties(self);
                        if (self->extState->connected && self->extState->powered &&
                            __atomic_load_n(&self->extPmSuspended, __ATOMIC_ACQUIRE) == 0U) {
                            self->extVsyncPaused = false;
                            self->armExtVsyncLocked();
                            self->kickSwapQueue();
                        }
                        return kIOReturnIOError;
                    }
                }
            }
            if (self->extState->width > 0U && self->extState->height > 0U) {
                self->extInstallBootDimensions(self->extState->width, self->extState->height);
                dpUpdateExtNubMode(self->dpRtCtx, self->extState->width, self->extState->height,
                                   self->extState->refreshHz, self->extState->dpi);
            }
            self->updateVsyncRateLocked(self->extState->refreshHz > 0U ? self->extState->refreshHz : 60U);
            self->publishExternalPropertiesLocked();
            (void)native_legacy_set_refresh_properties(self);
            if (self->extState->connected && self->extState->powered &&
                __atomic_load_n(&self->extPmSuspended, __ATOMIC_ACQUIRE) == 0U) {
                self->extVsyncPaused = false;
                self->armExtVsyncLocked();
                self->kickSwapQueue();
            }
            return kIOReturnSuccess;
        };
        if (IOWorkLoop *wl = getWorkLoop()) {
            return wl->runAction(action, this, &args);
        }
        return action(this, &args, nullptr, nullptr, nullptr);
    }

    // Verified 24A446 IOMobileFramebufferUserClient sel 17 (0xfffffe000a280878, slot 203, PAC 0xa6af)
    IOReturn setGammaTable(const void *) override {
        return kIOReturnSuccess;
    }

    // Verified 24A446 IOMobileFramebufferUserClient sel 79 (0xfffffe000a28009c, slot 229, PAC 0x09f0):
    //   _IOMobileFramebufferGetDigitalOutMode requests blockType=0x41, outSize=0x2c (colorId@+4, timingId@+8)
    IOReturn getBlock(
        task_t,
        uint32_t blockType,
        uint32_t,
        const uint64_t *,
        uint32_t,
        void *outBuf,
        uint32_t outSize) override {
        if (!extState) {
            return kIOReturnNotReady;
        }
        const int rc = tb376fc_dp_ext_disp_get_digital_out_block(extState, blockType, outBuf, outSize);
        if (rc == TB376FC_DP_OK) {
            return kIOReturnSuccess;
        }
        if (rc == TB376FC_DP_ERR_ARG) {
            return kIOReturnBadArgument;
        }
        return kIOReturnUnsupported;
    }

    void getDisplayDimensions(uint32_t *w, uint32_t *h) override {
        const uint32_t width  = (extState && extState->width > 0U) ? extState->width : 1920U;
        const uint32_t height = (extState && extState->height > 0U) ? extState->height : 1080U;
        if (w) *w = width;
        if (h) *h = height;
    }

    IOReturn getDotPitch(uint32_t *pitch) override {
        if (!pitch) {
            return kIOReturnBadArgument;
        }
        *pitch = (extState && extState->dpi > 0U) ? extState->dpi : 96U;
        return kIOReturnSuccess;
    }

    IOReturn getMatrix(uint32_t, void *) override {
        return kIOReturnUnsupported;
    }

    IOReturn setMatrix(uint32_t, const void *) override {
        return kIOReturnUnsupported;
    }

    IOReturn setColorRemapMode(uint32_t mode) override {
        if (extState) {
            extState->colorRemapMode = mode;
        }
        return kIOReturnSuccess;
    }

    IOReturn getColorRemapMode(uint32_t *outMode) override {
        if (!outMode) {
            return kIOReturnBadArgument;
        }
        *outMode = extState ? extState->colorRemapMode : 6U;
        return kIOReturnSuccess;
    }

    IOReturn supportedFrameInfo(uint32_t, uint32_t *count, char *key, uint32_t *mask) override {
        if (!count || !key || !mask) {
            return kIOReturnBadArgument;
        }
        *count = 0U;
        *mask  = 0U;
        dpZeroMem(key, 64U);
        return kIOReturnUnsupported;
    }

    IOReturn collectCompletionReports(uint32_t, void *, uint32_t *count, uint32_t) override {
        if (count) {
            *count = 0U;
        }
        return kIOReturnUnsupported;
    }

    bool getRefreshAttributes(uint64_t *words, bool fixed) override {
        if (!IOMobileFramebufferLegacy::getRefreshAttributes(words, fixed) || !words) {
            return false;
        }
        const uint32_t hz = (extState && extState->refreshHz >= 24U && extState->refreshHz <= 240U)
            ? extState->refreshHz : 60U;
        const uint64_t interval = (UINT64_C(1) << 32U) / static_cast<uint64_t>(hz);
        uint64_t machTime = 0ULL;
        nanoseconds_to_absolutetime((interval * UINT64_C(1000000000)) >> 32U, &machTime);
        words[0] = interval;
        words[1] = machTime;
        // Fixed-rate external DP monitor (not VRR/ProMotion): always clamp max interval == min interval.
        words[2] = interval;
        words[3] = machTime;
        return true;
    }

    bool isPanelPowered() override {
        return (extState != nullptr) && extState->connected && extState->powered;
    }

    IOReturn requestPowerChange(uint32_t powerState) override {
        if (!extState) {
            return kIOReturnNotReady;
        }
        const bool wantOn = (powerState != 0U) && extState->connected;
        (void)tb376fc_dp_ext_disp_set_power(extState, wantOn);
        syncExtActiveFlagLocked();
        const bool deferVsyncForPm = dpNotifyExtPowerAsync(dpRtCtx, wantOn);
        extVsyncPaused = (!wantOn) || deferVsyncForPm;
        if (!wantOn) {
            if (extVsyncTimer) {
                extVsyncTimer->cancelTimeout();
                extVsyncArmed = false;
            }
            (void)drainAllExtSwapsLocked(2U);
        }
        OriginalLegacyStateRequest req;
        dpZeroMem(&req, sizeof(req));
        req.requested = wantOn ? 1U : 0U;
        req.powered   = wantOn ? 1U : 0U;
        req.changed   = 1U;
        applyStateRequest(&req, false);
        if (wantOn && !deferVsyncForPm) {
            armExtVsyncLocked();
            logExtPlug2Diag("pwr1", nullptr, extState->hotplugConnects);
            kickSwapQueue();
        }
        return kIOReturnSuccess;
    }

    bool startHardware() override {
        const uint32_t w = (extState && extState->width > 0U) ? extState->width : 1920U;
        const uint32_t h = (extState && extState->height > 0U) ? extState->height : 1080U;
        extInstallBootDimensions(w, h);
        if (!extInstallDefaultSurface(w, h)) {
            IOLog("[tb376fc-dp-ext] warn: default surface unavailable %ux%u\n", w, h);
        }
        publishExternalPropertiesLocked();
        return true;
    }

    void registerService(IOOptionBits options = 0) override {
        (void)native_legacy_set_refresh_properties(this);
        IOService::registerService(options);
    }

    bool start(IOService *provider) override {
        if (!IOMobileFramebufferLegacy::start(provider)) {
            return false;
        }
        if (!extPages) {
            extPages = static_cast<uint64_t *>(
                IOMallocData(static_cast<size_t>(TB376FC_DP_EXT_MAX_PAGES_PER_SLOT) * sizeof(uint64_t)));
        }
        if (IOWorkLoop *wl = getWorkLoop()) {
            if (!extVsyncTimer) {
                IOTimerEventSource *tm = IOTimerEventSource::timerEventSource(this, &Tb376fcExternalDisplay::extVsyncFired);
                if (tm) {
                    if (wl->addEventSource(tm) == kIOReturnSuccess) {
                        extVsyncTimer = tm;
                        updateVsyncRateLocked(extState ? extState->refreshHz : 60U);
                    } else {
                        tm->release();
                    }
                }
            }
            if (!extFenceTimer) {
                IOTimerEventSource *ft = IOTimerEventSource::timerEventSource(this, &Tb376fcExternalDisplay::extFenceFired);
                if (ft) {
                    if (wl->addEventSource(ft) == kIOReturnSuccess) {
                        extFenceTimer = ft;
                    } else {
                        ft->release();
                    }
                }
            }
            if (!extLatchTimer) {
                IOTimerEventSource *lt = IOTimerEventSource::timerEventSource(this, &Tb376fcExternalDisplay::extLatchFired);
                if (lt) {
                    if (wl->addEventSource(lt) == kIOReturnSuccess) {
                        extLatchTimer = lt;
                    } else {
                        lt->release();
                    }
                }
            }
        }
        // Match live-proven NativeLegacyDisplay.cpp: do NOT call PMinit()/joinPMtree()/
        // registerPowerDriver()/changePowerStateToPriv() against non-PM dispext0 nub!
        extLogicalPm = false;
        if (extState && extState->connected) {
            OriginalLegacyStateRequest req;
            dpZeroMem(&req, sizeof(req));
            req.requested = 1U;
            req.powered   = 1U;
            req.changed   = 1U;
            applyStateRequest(&req, false);
            // Report digital-out connected via slot 278 hotPlug_notify(1) once fCommandGate is live!
            extNotifyHotplug(1ULL);
        } else {
            // Boot-time standby registration (connected=false): publish hotPlug_notify(0) so
            // getDigitalOutState() returns 0 ("not active") while backboardd opens external-0 and
            // registers its IOMFBServer::hotplug_callback waiting for DP plug!
            extVsyncPaused = true;
            extNotifyHotplug(0ULL);
            setProperty("DPConnected", kOSBooleanFalse);
        }
        syncExtActiveFlagLocked();
        IOLog("[tb376fc-dp-ext] started dispext0 %ux%u@%u uuid=%s\n",
              extState ? extState->width : 0U,
              extState ? extState->height : 0U,
              extState ? extState->refreshHz : 0U,
              (extState && extState->uuidStr[0] != '\0') ? extState->uuidStr : "none");
        return true;
    }

    IOReturn newUserClient(task_t task, void *security, UInt32 type, IOUserClient **client) override {
        const IOReturn st = IOMobileFramebufferLegacy::newUserClient(task, security, type, client);
        dpRingLog(TB376FC_OTGR_EVT_DP_EXT_DISP, 7U, type, static_cast<uint32_t>(st),
                  (st == kIOReturnSuccess && client && *client) ? 1U : 0U);
        return st;
    }

    IOReturn setPowerState(unsigned long ordinal, IOService *device) override {
        if (!extLogicalPm) {
            return IOMobileFramebufferLegacy::setPowerState(ordinal, device);
        }
        if (ordinal > 1UL) {
            return kIOReturnUnsupported;
        }
        return IOMobileFramebufferLegacy::setPowerState(ordinal, device);
    }

    bool validateSwap(const OriginalLegacySwapRequest *request) override {
        const bool ok = validateSwapInternal(request, false, nullptr);
        if (extState && extState->hotplugConnects >= 2U &&
            __atomic_exchange_n(&extDiagValLogged, 1U, __ATOMIC_ACQ_REL) == 0U) {
            logExtPlug2Diag("val", request, ok ? 1U : 0U);
        }
        return ok;
    }

    void kickSwapQueue() override {
        armExtVsyncLocked();
        if (extKicking) {
            extRekick = true;
            return;
        }
        extKicking = true;
        do {
            extRekick = false;
            kickExtOnceLocked();
        } while (extRekick && !extTransferred);
        extKicking = false;
    }

    bool cancelSwapsAfterTimeout() override {
        if (extFenceTimer) {
            extFenceTimer->cancelTimeout();
        }
        if (extLatchTimer) {
            extLatchTimer->cancelTimeout();
        }
        if (extLatchPending && extState && extState->dpuConfigured && !extState->simMode &&
            __atomic_load_n(&extPmSuspended, __ATOMIC_ACQUIRE) == 0U) {
            Tb376fcDpMmioOps mmio;
            dpFillMmioOps(dpRtCtx, &mmio);
            if (mmio.read32 && extState->dpuTopo.ctlFlushMask != 0U) {
                bool flushCleared = false;
                for (uint32_t i = 0U; i < 200U; ++i) {
                    uint32_t fl = 0U;
                    if (dpSafeRead32(&mmio, TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_FLUSH, &fl, true) == TB376FC_DP_OK &&
                        (fl & extState->dpuTopo.ctlFlushMask) == 0U) {
                        flushCleared = true;
                        break;
                    }
                    IODelay(100U);
                }
                if (flushCleared) {
                    tb376fc_dp_ext_disp_mark_latched(extState);
                }
            }
        } else if (extState && (!extState->dpuConfigured || extState->simMode)) {
            tb376fc_dp_ext_disp_mark_latched(extState);
        }
        tb376fc_dp_ext_validated_clear(&extValTbl);
        extPendingRetireReq = nullptr;
        extLatchPending     = false;
        extLatchHaveFrame   = false;
        extFenceFor         = nullptr;
        extFenceCaptured    = false;
        extTransferred      = false;
        return true;
    }

    void onHotplugConnect(
        const Tb376fcDpEdidInfo *edid,
        const Tb376fcDpTimingMode *mode,
        const Tb376fcDpDpuTopology *topo,
        const uint8_t uuid[16],
        bool simMode = false,
        uint32_t simModeVal = TB376FC_DP_SIM_OFF) {
        struct ConnectArgs {
            const Tb376fcDpEdidInfo *edid;
            const Tb376fcDpTimingMode *mode;
            const Tb376fcDpDpuTopology *topo;
            const uint8_t *uuid;
            bool simMode;
            uint32_t simModeVal;
        };
        ConnectArgs args;
        args.edid = edid;
        args.mode = mode;
        args.topo = topo;
        args.uuid = uuid;
        args.simMode = simMode;
        args.simModeVal = simModeVal;

        auto action = [](OSObject *owner, void *a0, void *, void *, void *) -> IOReturn {
            Tb376fcExternalDisplay *self = static_cast<Tb376fcExternalDisplay *>(owner);
            const ConnectArgs *a = static_cast<const ConnectArgs *>(a0);
            if (!self->extState || !a || !a->mode) {
                return kIOReturnBadArgument;
            }
            // If a rapid reconnect arrives while any previous DPU/CB2 slots are still occupied,
            // quiesce DPU + unmap CB2 + release IOSurfaces cleanly BEFORE installing the new mode!
            bool hadSlots = self->extState->dpuConfigured || (self->extState->shownSlot >= 0);
            for (uint32_t s = 0U; !hadSlots && s < TB376FC_DP_CB2_EXT_SLOTS; ++s) {
                if (self->extSlotSurf[s] != nullptr || self->extSlotMem[s] != nullptr ||
                    self->extState->slots[s].surfaceKey != 0ULL || self->extState->slots[s].pageCount > 0U) {
                    hadSlots = true;
                }
            }
            if (hadSlots) {
                Tb376fcDpMmioOps mmio;
                dpFillMmioOps(self->dpRtCtx, &mmio);
                Tb376fcDpExtCb2Ops cb2;
                cb2.ctx     = nullptr;
                cb2.mapSlot = xnuDpExtCb2MapSlot;
                (void)tb376fc_dp_ext_disp_prepare_mode_switch(self->extState, &self->extState->dpuTopo, &mmio, &cb2);
                self->releaseAllSlotSurfacesLocked();
            }
            // Drain any stale/racing swap left in fCurrentSwap/fPendingSwaps BEFORE re-enabling
            // connected/powered so Plug #2/#3+ always starts with a 100% empty swap queue!
            self->extDiagDrainCount = 0U;
            (void)self->drainAllExtSwapsLocked(4U);
            if (self->extEdid && a->edid) {
                dpCopyMem(self->extEdid, a->edid, sizeof(*self->extEdid));
            }
            if (tb376fc_dp_ext_disp_connect(self->extState, self->extEdid, a->mode, a->topo, a->uuid) == TB376FC_DP_OK) {
                self->extState->simMode  = a->simMode;
                self->extSimModeVal      = a->simMode ? a->simModeVal : TB376FC_DP_SIM_OFF;
                self->extCompLastKind    = TB376FC_DP_EXT_COMP_NONE;
                self->extCompBurstLeft   = 8U;
                __atomic_store_n(&self->extPmSuspended, 0U, __ATOMIC_RELEASE);
                self->syncExtActiveFlagLocked();
                self->extDiagAcceptCount = 0U;
                self->extDiagBlankCount  = 0U;
                self->extDiagRejectCount = 0U;
                self->extDiagErrCount    = 0U;
                __atomic_store_n(&self->extDiagPlug2Count, 0U, __ATOMIC_RELEASE);
                __atomic_store_n(&self->extDiagValLogged, 0U, __ATOMIC_RELEASE);
                self->extDiagKickLogged  = 0U;
                self->extInstallBootDimensions(self->extState->width, self->extState->height);
                self->updateVsyncRateLocked(self->extState->refreshHz);
                self->extVsyncPaused = false;
                self->publishExternalPropertiesLocked();
                (void)native_legacy_set_refresh_properties(self);
                OriginalLegacyStateRequest req;
                dpZeroMem(&req, sizeof(req));
                req.requested = 1U;
                req.powered   = 1U;
                req.changed   = 1U;
                self->applyStateRequest(&req, false);
                self->extNotifyHotplug(1ULL);
                self->messageClients(kIOMessageServicePropertyChange);
                self->armExtVsyncLocked();
            }
            return kIOReturnSuccess;
        };
        if (IOWorkLoop *wl = getWorkLoop()) {
            (void)wl->runAction(action, this, &args);
        } else {
            (void)action(this, &args, nullptr, nullptr, nullptr);
        }
    }

    void onPmQuiesceBeforeSuspend() {
        auto action = [](OSObject *owner, void *, void *, void *, void *) -> IOReturn {
            Tb376fcExternalDisplay *self = static_cast<Tb376fcExternalDisplay *>(owner);
            // Block any late swap submission or kickSwapQueue() BEFORE quiescing DPU/CB2.
            __atomic_store_n(&self->extPmSuspended, 1U, __ATOMIC_RELEASE);
            self->syncExtActiveFlagLocked(true);
            self->extVsyncPaused = true;
            if (self->extVsyncTimer) {
                self->extVsyncTimer->cancelTimeout();
                self->extVsyncArmed = false;
            }
            if (self->extFenceTimer) {
                self->extFenceTimer->cancelTimeout();
            }
            if (self->extLatchTimer) {
                self->extLatchTimer->cancelTimeout();
            }
            self->extPendingRetireReq = nullptr;
            self->extLatchPending     = false;
            self->extLatchHaveFrame   = false;
            self->extFenceFor         = nullptr;
            self->extFenceCaptured    = false;
            self->extCompLastKind     = TB376FC_DP_EXT_COMP_NONE;
            if (self->extState) {
                // Quiesce DPU CTL_1/DMA_0/1/INTF_0 + 25 ms AXI drain STRICTLY BEFORE unmapping
                // CB2 PTEs, completing IOMemoryDescriptors, or retiring swaps to WindowServer!
                Tb376fcDpMmioOps mmio;
                dpFillMmioOps(self->dpRtCtx, &mmio);
                Tb376fcDpExtCb2Ops cb2;
                cb2.ctx     = nullptr;
                cb2.mapSlot = xnuDpExtCb2MapSlot;
                (void)tb376fc_dp_ext_disp_suspend_quiesce(self->extState, &mmio, &cb2);
            }
            self->releaseAllSlotSurfacesLocked();
            (void)self->drainAllExtSwapsLocked(3U);
            self->extTransferred = false;
            return kIOReturnSuccess;
        };
        if (IOWorkLoop *wl = getWorkLoop()) {
            (void)wl->runAction(action, this);
        } else {
            (void)action(this, nullptr, nullptr, nullptr, nullptr);
        }
    }

    void onPmResumeReady() {
        auto action = [](OSObject *owner, void *, void *, void *, void *) -> IOReturn {
            Tb376fcExternalDisplay *self = static_cast<Tb376fcExternalDisplay *>(owner);
            __atomic_store_n(&self->extPmSuspended, 0U, __ATOMIC_RELEASE);
            if (!self->extState || !self->extState->connected) {
                return kIOReturnSuccess;
            }
            self->extState->dpuConfigured = false;
            self->extState->blankActive   = false;
            self->syncExtActiveFlagLocked();
            if (self->extState->powered) {
                self->extVsyncPaused = false;
                self->armExtVsyncLocked();
                self->kickSwapQueue();
            }
            return kIOReturnSuccess;
        };
        if (IOWorkLoop *wl = getWorkLoop()) {
            (void)wl->runAction(action, this);
        } else {
            (void)action(this, nullptr, nullptr, nullptr, nullptr);
        }
    }

    void onHotplugDisconnect(bool skipMmio = false) {
        struct DiscArgs {
            bool skipMmio;
        };
        DiscArgs args;
        args.skipMmio = skipMmio;
        auto action = [](OSObject *owner, void *a0, void *, void *, void *) -> IOReturn {
            Tb376fcExternalDisplay *self = static_cast<Tb376fcExternalDisplay *>(owner);
            const DiscArgs *a = static_cast<const DiscArgs *>(a0);
            const bool noMmio = (a != nullptr) && a->skipMmio;
            __atomic_store_n(&self->extPmSuspended, 0U, __ATOMIC_RELEASE);
            self->extVsyncPaused = true;
            if (self->extVsyncTimer) {
                self->extVsyncTimer->cancelTimeout();
                self->extVsyncArmed = false;
            }
            if (self->extFenceTimer) {
                self->extFenceTimer->cancelTimeout();
            }
            if (self->extLatchTimer) {
                self->extLatchTimer->cancelTimeout();
            }
            self->extPendingRetireReq = nullptr;
            self->extLatchPending     = false;
            self->extLatchHaveFrame   = false;
            self->extFenceFor         = nullptr;
            self->extFenceCaptured    = false;
            self->extSimModeVal       = TB376FC_DP_SIM_OFF;
            self->extCompLastKind     = TB376FC_DP_EXT_COMP_NONE;

            if (self->extState) {
                Tb376fcDpMmioOps mmio;
                dpFillMmioOps(self->dpRtCtx, &mmio);
                Tb376fcDpExtCb2Ops cb2;
                cb2.ctx     = nullptr;
                cb2.mapSlot = xnuDpExtCb2MapSlot;
                (void)tb376fc_dp_ext_disp_disconnect(self->extState, noMmio ? nullptr : &mmio, &cb2);
            }
            self->syncExtActiveFlagLocked(true);
            self->releaseAllSlotSurfacesLocked();

            // Retire fCurrentSwap + EVERY swap in fPendingSwaps (in-flight, queued behind
            // in-flight, GPU-fence waiting, or m0!=m1) AFTER DPU quiesce + CB2 unmap and
            // ONLY wipe extValTbl once the queue is completely empty!
            (void)self->drainAllExtSwapsLocked(1U);
            self->extTransferred = false;

            OriginalLegacyStateRequest reqOff;
            dpZeroMem(&reqOff, sizeof(reqOff));
            reqOff.requested = 0U;
            reqOff.powered   = 0U;
            reqOff.changed   = 1U;
            self->applyStateRequest(&reqOff, false);
            self->extNotifyHotplug(0ULL);
            self->setProperty("DPConnected", kOSBooleanFalse);
            self->messageClients(kIOMessageServicePropertyChange);
            return kIOReturnSuccess;
        };
        if (IOWorkLoop *wl = getWorkLoop()) {
            (void)wl->runAction(action, this, &args);
        } else {
            (void)action(this, &args, nullptr, nullptr, nullptr);
        }
    }

    void stop(IOService *provider) override {
        onHotplugDisconnect();
        stopExtVsync();
        if (extLogicalPm) {
            PMstop();
            extLogicalPm = false;
        }
        IOMobileFramebufferLegacy::stop(provider);
    }

    void free() override {
        stopExtVsync();
        if (extChildDisplay) {
            extChildDisplay->detach(this);
            OSSafeReleaseNULL(extChildDisplay);
        }
        releaseAllSlotSurfacesLocked();
        if (extPages) {
            IOFreeData(extPages, static_cast<size_t>(TB376FC_DP_EXT_MAX_PAGES_PER_SLOT) * sizeof(uint64_t));
            extPages = nullptr;
        }
        if (extEdid) {
            IOFreeData(extEdid, sizeof(Tb376fcDpEdidInfo));
            extEdid = nullptr;
        }
        if (extState) {
            IOFreeData(extState, sizeof(Tb376fcDpExtDisplayState));
            extState = nullptr;
        }
        if (extLogicalPm) {
            PMstop();
            extLogicalPm = false;
        }
        IOMobileFramebufferLegacy::free();
    }

    bool finfoSupportIOSharedQueue() override { return false; }
    IOReturn setNotifyTagMaskGated(uint32_t, void *, uint32_t) override { return kIOReturnUnsupported; }
    IOReturn setFrameInfoNotificationState(void *, bool) override { return kIOReturnSuccess; }
    IOReturn doSwapInfoNotify(void *, const void *) override { return kIOReturnUnsupported; }
    IOReturn notifyCrcReady(uint32_t) override { return kIOReturnSuccess; }

#define LEAF(n) __attribute__((noreturn, noinline)) void opaque##n() override { panic("[tb376fc-dp-ext] unimpl leaf %u", n##U); }
    NATIVE_LEGACY_LEAVES(LEAF)
#undef LEAF
};

OSDefineMetaClassAndStructors(Tb376fcExternalDisplay, IOMobileFramebufferLegacy)

namespace {

void dpEnsureExtNubLocked(XnuDpRuntime *rt) {
    if (!rt) {
        return;
    }
    if (!rt->extNub) {
        IOService *nub = OSTypeAlloc(IOService);
        if (nub) {
            IOService *parent = IOService::getResourceService();
            if (!parent) parent = IOService::getPlatform();
            if (!parent) parent = IOService::getServiceRoot();
            bool attached = false;
            bool started  = false;
            if (nub->init() && parent) {
                attached = nub->attach(parent);
                if (attached) {
                    started = nub->start(parent);
                }
            }
            if (started) {
                nub->setName("dispext0");
                // Binary-verified 24A446 IOMobileFramebuffer.framework ___iomfb_populate_all_display_infos_block_invoke:
                //   ONLY set device_type="ext-display-subsystem" and attach under /arm-io when Stage 3
                //   (Tb376fcExternalDisplay) will actually start at boot; otherwise backboardd counts 2 pipes
                //   with 1 IOMFB instance and hangs 30s in pthread_dependency_wait_np!
                const bool isStage3 = (rt->ctrl.stage == TB376FC_DP_STAGE_EXT_DISPLAY);
                if (isStage3) {
                    static const char kDevType[] = "ext-display-subsystem";
                    OSData *dtData = OSData::withBytes(kDevType, sizeof(kDevType));
                    if (dtData) {
                        nub->setProperty("device_type", dtData);
                        dtData->release();
                    }
                    // Binary-verified 24A446 IOMobileFramebufferLegacy@0xfffffe000a2903a8..0x3e0:
                    //   Reads 4-byte LE "framebuffer-width" / "framebuffer-height" from dispext0 nub
                    //   (defaulting to 1920x1080 when absent). Publish 3840x2160 matching our 32 MiB CB2 ceiling!
                    const uint32_t fbMaxW = UINT32_C(3840);
                    const uint32_t fbMaxH = UINT32_C(2160);
                    OSData *fbWData = OSData::withBytes(&fbMaxW, sizeof(fbMaxW));
                    OSData *fbHData = OSData::withBytes(&fbMaxH, sizeof(fbMaxH));
                    if (fbWData) {
                        nub->setProperty("framebuffer-width", fbWData);
                        fbWData->release();
                    }
                    if (fbHData) {
                        nub->setProperty("framebuffer-height", fbHData);
                        fbHData->release();
                    }
                } else {
                    static const char kDiagType[] = "dp-bringup-diag";
                    OSData *dtData = OSData::withBytes(kDiagType, sizeof(kDiagType));
                    if (dtData) {
                        nub->setProperty("device_type", dtData);
                        dtData->release();
                    }
                }
                nub->setProperty("display-type", "external");
                nub->setProperty("isExternal", kOSBooleanTrue);
                // Binary-verified 24A446 _iomfb_match_callback@0x22a96349c..0x22a9634d4:
                //   On the parent dispext0 nub, "external" MUST be a 4-byte OSData (<01 00 00 00>) because
                //   _iomfb_match_callback unconditionally calls CFDataGetBytes(prop, {0,4}, &val)!
                //   (On the Tb376fcExternalDisplay service itself, "external" remains kOSBooleanTrue.)
                const uint32_t extNubFlag = 1U;
                OSData *extNubData = OSData::withBytes(&extNubFlag, sizeof(extNubFlag));
                if (extNubData) {
                    nub->setProperty("external", extNubData);
                    extNubData->release();
                }
                nub->setProperty("external-index", static_cast<uint64_t>(1U), 32U);
                OSDictionary *transport = OSDictionary::withCapacity(2U);
                if (transport) {
                    (void)extPutString(transport, "Upstream", "DP");
                    (void)extPutString(transport, "Downstream", "DP");
                    nub->setProperty("Transport", transport);
                    transport->release();
                }
                if (isStage3) {
                    if (IORegistryEntry *armIo = IORegistryEntry::fromPath("/arm-io", gIODTPlane)) {
                        nub->setName("dispext0", gIODTPlane);
                        if (nub->attachToParent(armIo, gIODTPlane)) {
                            rt->dtParent   = armIo;
                            rt->dtAttached = true;
                        } else {
                            armIo->release();
                        }
                    }
                }
                rt->extNub = nub;
                if (!isStage3) {
                    nub->registerService();
                }
            } else {
                if (attached && parent) {
                    nub->detach(parent);
                }
                nub->release();
            }
        }
    }
    if (rt->extNub) {
        const uint32_t dpi = tb376fc_dp_compute_dpi(
            &rt->ctrl.edid, rt->ctrl.activeMode.hActive, rt->ctrl.activeMode.vActive);
        OSData *dpiData = OSData::withBytes(&dpi, sizeof(dpi));
        if (dpiData) {
            rt->extNub->setProperty("dot-pitch", dpiData);
            dpiData->release();
        }
        rt->extNub->setProperty("DPStage", static_cast<uint64_t>(rt->ctrl.stage), 32U);
        rt->extNub->setProperty("DPConnected", rt->ctrl.active);
        rt->extNub->setProperty("DPLinkRateKhz", static_cast<uint64_t>(rt->ctrl.trainRes.trainedRateKhz), 32U);
        rt->extNub->setProperty("DPLaneCount", static_cast<uint64_t>(rt->ctrl.trainRes.trainedLanes), 32U);
        rt->extNub->setProperty("DPActiveWidth", static_cast<uint64_t>(rt->ctrl.activeMode.hActive), 32U);
        rt->extNub->setProperty("DPActiveHeight", static_cast<uint64_t>(rt->ctrl.activeMode.vActive), 32U);
        rt->extNub->setProperty("DPActiveHz", static_cast<uint64_t>(rt->ctrl.activeMode.refreshHz), 32U);
        rt->extNub->setProperty("DPAudioActive", rt->ctrl.audioActive);
        rt->extNub->setProperty("DPMonitorName", rt->ctrl.edid.monitorName[0] ? rt->ctrl.edid.monitorName : "DP");
        char uuidStr[37];
        tb376fc_dp_ext_disp_format_uuid_str(rt->ctrl.extUuid, uuidStr);
        rt->extNub->setProperty("IOMFBUUID", uuidStr);
    }
}

// Lock-safe External Display hotplug plan (populated under gDpLock, executed UNLOCKED to
// prevent reentrancy/deadlock with IOMobileFramebufferLegacy::start / IOWorkLoop / WindowServer!).
struct DpExtSyncPlan {
    bool                    wantDisconnect;
    bool                    wantConnect;
    XnuDpRuntime           *rt;
    IOService              *extNub;
    Tb376fcExternalDisplay *extDisp;
    Tb376fcDpEdidInfo       edid;
    Tb376fcDpTimingMode     mode;
    Tb376fcDpDpuTopology    topo;
    uint8_t                 uuid[16];
};

void dpPrepareExtSyncLocked(
    XnuDpRuntime *rt,
    bool allowConnect,
    DpExtSyncPlan *plan,
    bool preDisconnected = false) {
    dpZeroMem(plan, sizeof(*plan));
    if (!rt) {
        return;
    }
    dpEnsureExtNubLocked(rt);
    if (rt->ctrl.stage != TB376FC_DP_STAGE_EXT_DISPLAY) {
        return;
    }
    plan->rt = rt;
    if (!rt->ctrl.extDisplayHotplugged) {
        if (tb376fc_dp_ext_should_sync_disconnect(false, rt->extDisp != nullptr, preDisconnected)) {
            plan->wantDisconnect = true;
            plan->extDisp = rt->extDisp;
            plan->extDisp->retain();
        }
        return;
    }
    if (!allowConnect) {
        return;
    }
    plan->wantConnect = true;
    plan->extNub = rt->extNub;
    if (plan->extNub) {
        plan->extNub->retain();
    }
    plan->extDisp = rt->extDisp;
    if (plan->extDisp) {
        plan->extDisp->retain();
    }
    dpCopyMem(&plan->edid, &rt->ctrl.edid, sizeof(plan->edid));
    dpCopyMem(&plan->mode, &rt->ctrl.activeMode, sizeof(plan->mode));
    dpCopyMem(&plan->topo, &rt->ctrl.dpuTopo, sizeof(plan->topo));
    dpCopyMem(plan->uuid, rt->ctrl.extUuid, sizeof(plan->uuid));
}

void dpExecuteExtSyncUnlocked(IOLock *lk, DpExtSyncPlan *plan) {
    if (!plan) {
        return;
    }
    if (plan->wantDisconnect && plan->extDisp) {
        dpStepLog(TB376FC_DP_STEP_EXT_DISP, false, 0, 0U, 0U);
        plan->extDisp->onHotplugDisconnect();
        dpStepLog(TB376FC_DP_STEP_EXT_DISP, true, TB376FC_DP_OK, 0U, 0U);
    } else if (plan->wantConnect) {
        dpStepLog(TB376FC_DP_STEP_EXT_DISP, false, 0, 1U, (plan->mode.hActive << 16U) | (plan->mode.vActive & 0xffffU));
        int extRc = TB376FC_DP_OK;
        if (!plan->extDisp) {
            if (!plan->extNub || !tb376fc_dp_altmode_ensure_metaclass()) {
                IOLog("[tb376fc-dp-ext] metaclass or dispext0 nub unavailable\n");
                extRc = TB376FC_DP_ERR_NOT_READY;
            } else {
                Tb376fcExternalDisplay *disp = new Tb376fcExternalDisplay;
                if (!disp) {
                    extRc = TB376FC_DP_ERR_NOMEM;
                } else if (!disp->init() ||
                           !disp->bindRuntime(plan->rt, &plan->edid, &plan->mode, &plan->topo, plan->uuid) ||
                           !disp->attach(plan->extNub)) {
                    disp->release();
                    extRc = TB376FC_DP_ERR_STATE;
                } else {
                    disp->setName("Tb376fcExternalDisplay");
                    if (!disp->start(plan->extNub)) {
                        disp->detach(plan->extNub);
                        disp->release();
                        extRc = TB376FC_DP_ERR_STATE;
                    } else {
                        bool installed = false;
                        if (lk) {
                            IOLockLock(lk);
                            if (gDpRt == plan->rt && gDpRt->ctrl.extDisplayHotplugged && !gDpRt->extDisp) {
                                gDpRt->extDisp = disp;
                                installed = true;
                            }
                            IOLockUnlock(lk);
                        }
                        if (!installed) {
                            disp->stop(plan->extNub);
                            disp->detach(plan->extNub);
                            disp->release();
                        }
                    }
                }
            }
        } else {
            plan->extDisp->onHotplugConnect(&plan->edid, &plan->mode, &plan->topo, plan->uuid);
        }
        dpStepLog(TB376FC_DP_STEP_EXT_DISP, true, extRc, 1U, plan->mode.refreshHz);
    }
    OSSafeReleaseNULL(plan->extDisp);
    OSSafeReleaseNULL(plan->extNub);
}

void syncDpGlobalsLocked(const Tb376fcDpController *c, int rc) {
    tb376fc_dp_status = rc;
    __atomic_store_n(&tb376fc_dp_connected, c->active ? 1U : 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_dp_link_rate_khz, c->trainRes.trainedRateKhz, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_dp_lane_count, c->trainRes.trainedLanes, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_dp_active_width, c->activeMode.hActive, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_dp_active_height, c->activeMode.vActive, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_dp_active_hz, c->activeMode.refreshHz, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_dp_audio_active, c->audioActive ? 1U : 0U, __ATOMIC_RELEASE);
}

void xnuDpAltModeCallback(void *, const Tb376fcDpAltModeEvent *evt);

void dpPmWorkerThread(void *arg, wait_result_t) {
    XnuDpRuntime *rt = static_cast<XnuDpRuntime *>(arg);
    IOLock *lk = gDpLock;
    if (!rt || !lk || !rt->pmWakeLock) {
        if (rt) {
            __atomic_store_n(&rt->pmThreadExited, 1U, __ATOMIC_RELEASE);
        }
        thread_terminate(current_thread());
        return;
    }

    while (__atomic_load_n(&gDpStopping, __ATOMIC_ACQUIRE) == 0U) {
        const bool panelOn = dpReadPanelPowered();
        const uint32_t s2State = dpReadS2IdleState();

        Tb376fcDpMmioOps mmio;
        dpFillMmioOps(rt, &mmio);
        const bool mdpAwake = tb376fc_dp_pm_should_read_mdp_clk(panelOn, s2State)
            ? tb376fc_dp_pm_is_mdp_clk_awake(&mmio)
            : false;

        Tb376fcDpPmAction act = TB376FC_DP_PM_ACT_NONE;
        Tb376fcDpPmState stSnap = TB376FC_DP_PM_DISCONNECTED;
        bool deferredSnap = false;
        Tb376fcDpAltModeEvent deferredEvt;
        dpZeroMem(&deferredEvt, sizeof(deferredEvt));
        Tb376fcExternalDisplay *dispRef = nullptr;
        uint32_t tokSnap = 0U;

        IOLockLock(lk);
        if (gDpRt != rt || __atomic_load_n(&gDpStopping, __ATOMIC_ACQUIRE) != 0U) {
            IOLockUnlock(lk);
            break;
        }
        stSnap = rt->pm.state;
        deferredSnap = rt->pm.deferredPlugPending;
        if (!rt->evtBusy && !rt->postNotifyBusy) {
            act = tb376fc_dp_pm_plan_next(&rt->pm, panelOn, s2State, mdpAwake);
            if (act != TB376FC_DP_PM_ACT_NONE) {
                if (act == TB376FC_DP_PM_ACT_DEFERRED_CONNECT) {
                    deferredEvt = rt->pm.cachedAttachEvt;
                    rt->pm.deferredPlugPending = false;
                } else {
                    rt->evtBusy = true;
                    rt->postNotifyBusy = true;
                    if (rt->extDisp) {
                        dispRef = rt->extDisp;
                        dispRef->retain();
                    }
                }
            }
        }
        if (rt->pmWakeLock) {
            IOLockLock(rt->pmWakeLock);
            tokSnap = rt->pmWakeToken;
            IOLockUnlock(rt->pmWakeLock);
        }
        IOLockUnlock(lk);

        if (act == TB376FC_DP_PM_ACT_DEFERRED_CONNECT) {
            IOLog("[tb376fc-dp-pm] replay deferred attach seq=%u pin=%u\n",
                  static_cast<unsigned>(deferredEvt.seq),
                  static_cast<unsigned>(deferredEvt.pinAssignment));
            xnuDpAltModeCallback(nullptr, &deferredEvt);
            continue;
        }

        if (act == TB376FC_DP_PM_ACT_SUSPEND) {
            // 1. Stop DP audio SPF graph & clear DP_AUDIO_CFG[0] while DP link/clocks are still UP!
            tb376fc_dp_audio_on_dp_suspend();

            // 2. Mark SLEEPING under linkMmioLock so any late audio callback does 0 MMIO.
            if (rt->linkMmioLock) {
                IOLockLock(rt->linkMmioLock);
                rt->pm.state = TB376FC_DP_PM_SLEEPING;
                IOLockUnlock(rt->linkMmioLock);
            }

            // 3. Quiesce external display swap queue + unmap CB2 slots UNLOCKED (keeps connected=true).
            if (dispRef) {
                dispRef->onPmQuiesceBeforeSuspend();
            }

            // 4. Quiesce DPU CTL_1/INTF_0, DP PUSH_IDLE, pixel/link/aux clocks, 4nm PLL PD, WCD SBU=0.
            Tb376fcDpI2cOps i2c;
            dpZeroMem(&i2c, sizeof(i2c));
            i2c.ctx       = &mmio;
            i2c.readReg8  = xnuDpGpioI2cReadReg8;
            i2c.writeReg8 = xnuDpGpioI2cWriteReg8;

            const int sRc = tb376fc_dp_pm_suspend_hardware(&rt->ctrl, &rt->pm, &mmio, &i2c);
            uint32_t sCnt = 0U;
            IOLockLock(lk);
            syncDpGlobalsLocked(&rt->ctrl, sRc);
            dpSyncPmGlobalsLocked(&rt->pm);
            sCnt = rt->pm.suspendCount;
            rt->evtBusy = false;
            rt->postNotifyBusy = false;
            IOLockUnlock(lk);
            OSSafeReleaseNULL(dispRef);

            IOLog("[tb376fc-dp-pm] suspend rc=%d count=%u state=%u\n",
                  sRc, static_cast<unsigned>(sCnt), static_cast<unsigned>(rt->pm.state));
            continue;
        }

        if (act == TB376FC_DP_PM_ACT_RESUME) {
            // Release evtBusy/postNotifyBusy briefly while prodding OTG worker out of 10s sleep backoff so any
            // queued hpd=0 callback can run immediately without blocking behind our wait!
            IOLockLock(lk);
            rt->evtBusy = false;
            rt->postNotifyBusy = false;
            IOLockUnlock(lk);

            tb376fc_usb_otg_notify_wake();

            for (uint32_t w = 0U; w < 15U; ++w) {
                if (__atomic_load_n(&gDpStopping, __ATOMIC_ACQUIRE) != 0U) {
                    break;
                }
                IOLockLock(lk);
                const bool stateChanged = (gDpRt != rt) || (rt->pm.state != TB376FC_DP_PM_SUSPENDED_ATTACHED);
                IOLockUnlock(lk);
                if (stateChanged) {
                    break;
                }
                IOSleep(10U);
            }

            bool proceedResume = false;
            bool needSleepUnplugCleanup = false;
            Tb376fcDpTimingMode preResumeMode;
            dpZeroMem(&preResumeMode, sizeof(preResumeMode));
            IOLockLock(lk);
            while (gDpRt == rt && (rt->evtBusy || rt->postNotifyBusy) &&
                   __atomic_load_n(&gDpStopping, __ATOMIC_ACQUIRE) == 0U) {
                IOLockUnlock(lk);
                IOSleep(2U);
                IOLockLock(lk);
            }
            if (gDpRt == rt && __atomic_load_n(&gDpStopping, __ATOMIC_ACQUIRE) == 0U) {
                const bool resumePanelOn = dpReadPanelPowered();
                const uint32_t resumeS2  = dpReadS2IdleState();
                if (rt->pm.state == TB376FC_DP_PM_SUSPENDED_UNPLUGGED) {
                    rt->evtBusy = true;
                    rt->postNotifyBusy = true;
                    needSleepUnplugCleanup = true;
                } else if (rt->pm.state == TB376FC_DP_PM_SUSPENDED_ATTACHED &&
                           tb376fc_dp_pm_should_read_mdp_clk(resumePanelOn, resumeS2) &&
                           tb376fc_dp_pm_is_mdp_clk_awake(&mmio)) {
                    rt->evtBusy = true;
                    rt->postNotifyBusy = true;
                    dpCopyMem(&preResumeMode, &rt->ctrl.activeMode, sizeof(preResumeMode));
                    proceedResume = true;
                }
            }
            IOLockUnlock(lk);

            if (needSleepUnplugCleanup) {
                tb376fc_dp_audio_on_dp_disconnect();
                if (dispRef) {
                    dispRef->onHotplugDisconnect(true);
                }
                IOLockLock(lk);
                rt->ctrl.active               = false;
                rt->ctrl.extDisplayHotplugged = false;
                rt->ctrl.polarity             = TB376FC_OTG_CC_NONE;
                rt->ctrl.pinAssignment        = 0U;
                rt->pm.state                  = TB376FC_DP_PM_DISCONNECTED;
                syncDpGlobalsLocked(&rt->ctrl, TB376FC_DP_OK);
                dpSyncPmGlobalsLocked(&rt->pm);
                rt->evtBusy = false;
                rt->postNotifyBusy = false;
                IOLockUnlock(lk);
                OSSafeReleaseNULL(dispRef);
                IOLog("[tb376fc-dp-pm] wake early-unplug cleanup done\n");
                continue;
            }

            if (!proceedResume) {
                OSSafeReleaseNULL(dispRef);
                continue;
            }

            Tb376fcDpI2cOps i2c;
            dpZeroMem(&i2c, sizeof(i2c));
            i2c.ctx       = &mmio;
            i2c.readReg8  = xnuDpGpioI2cReadReg8;
            i2c.writeReg8 = xnuDpGpioI2cWriteReg8;

            Tb376fcDpRpmhOps rpmh;
            dpZeroMem(&rpmh, sizeof(rpmh));
            rpmh.ctx     = &mmio;
            rpmh.voteVrm = xnuDpRpmhVoteVrm;

            bool unpluggedDuringSleep = false;
            const int rRc = tb376fc_dp_pm_resume_hardware(
                &rt->ctrl, &rt->pm, &mmio, &i2c, &rpmh, rt->fbIova, rt->fbStride, &unpluggedDuringSleep);

            if (unpluggedDuringSleep || rRc != TB376FC_DP_OK) {
                tb376fc_dp_audio_on_dp_disconnect();
                if (dispRef) {
                    dispRef->onHotplugDisconnect(true);
                }
                IOLockLock(lk);
                rt->ctrl.active               = false;
                rt->ctrl.extDisplayHotplugged = false;
                rt->ctrl.polarity             = TB376FC_OTG_CC_NONE;
                rt->ctrl.pinAssignment        = 0U;
                rt->pm.state                  = TB376FC_DP_PM_DISCONNECTED;
                syncDpGlobalsLocked(&rt->ctrl, rRc);
                dpSyncPmGlobalsLocked(&rt->pm);
                rt->evtBusy = false;
                rt->postNotifyBusy = false;
                IOLockUnlock(lk);
                OSSafeReleaseNULL(dispRef);
                IOLog("[tb376fc-dp-pm] resume rc=%d sleep_unplug=%u -> disconnected\n",
                      rRc, unpluggedDuringSleep ? 1U : 0U);
                continue;
            }

            const bool resumeModeChanged =
                tb376fc_dp_pm_resume_needs_mode_resync(&preResumeMode, &rt->ctrl.activeMode);
            DpExtSyncPlan *resumePlan = nullptr;
            if (resumeModeChanged && dispRef) {
                resumePlan = static_cast<DpExtSyncPlan *>(IOMallocData(sizeof(DpExtSyncPlan)));
                if (resumePlan) {
                    dpZeroMem(resumePlan, sizeof(*resumePlan));
                }
            }

            uint32_t rCnt = 0U;
            IOLockLock(lk);
            syncDpGlobalsLocked(&rt->ctrl, TB376FC_DP_OK);
            dpSyncPmGlobalsLocked(&rt->pm);
            dpEnsureExtNubLocked(rt);
            if (resumePlan) {
                dpCopyMem(&resumePlan->edid, &rt->ctrl.edid, sizeof(resumePlan->edid));
                dpCopyMem(&resumePlan->mode, &rt->ctrl.activeMode, sizeof(resumePlan->mode));
                dpCopyMem(&resumePlan->topo, &rt->ctrl.dpuTopo, sizeof(resumePlan->topo));
                dpCopyMem(resumePlan->uuid, rt->ctrl.extUuid, sizeof(resumePlan->uuid));
            }
            rCnt = rt->pm.resumeCount;
            // Clear hardware-link evtBusy BEFORE notifying ExternalDisplay / backboardd so an
            // immediate setDigitalOutMode() after wake mode-resync never races with evtBusy!
            rt->evtBusy = false;
            IOLockUnlock(lk);

            if (dispRef) {
                if (resumePlan) {
                    IOLog("[tb376fc-dp-pm] resume mode downgrade %ux%u@%u -> %ux%u@%u; resyncing ext display\n",
                          static_cast<unsigned>(preResumeMode.hActive),
                          static_cast<unsigned>(preResumeMode.vActive),
                          static_cast<unsigned>(preResumeMode.refreshHz),
                          static_cast<unsigned>(resumePlan->mode.hActive),
                          static_cast<unsigned>(resumePlan->mode.vActive),
                          static_cast<unsigned>(resumePlan->mode.refreshHz));
                    dispRef->onHotplugConnect(
                        &resumePlan->edid, &resumePlan->mode, &resumePlan->topo, resumePlan->uuid);
                } else {
                    dispRef->onPmResumeReady();
                }
                OSSafeReleaseNULL(dispRef);
            }
            if (resumePlan) {
                IOFreeData(resumePlan, sizeof(DpExtSyncPlan));
            }
            if (__atomic_load_n(&gDpStopping, __ATOMIC_ACQUIRE) == 0U) {
                tb376fc_dp_audio_on_dp_resume(xnuDpLinkAudioCallback, rt);
            }
            IOLockLock(lk);
            rt->postNotifyBusy = false;
            IOLockUnlock(lk);
            IOLog("[tb376fc-dp-pm] resume OK count=%u rate=%u lanes=%u\n",
                  static_cast<unsigned>(rCnt),
                  static_cast<unsigned>(rt->ctrl.trainRes.trainedRateKhz),
                  static_cast<unsigned>(rt->ctrl.trainRes.trainedLanes));
            continue;
        }

        if (act == TB376FC_DP_PM_ACT_DISCONNECT_CLEANUP) {
            tb376fc_dp_audio_on_dp_disconnect();
            if (dispRef) {
                dispRef->onHotplugDisconnect(true);
            }
            IOLockLock(lk);
            rt->ctrl.active               = false;
            rt->ctrl.extDisplayHotplugged = false;
            rt->ctrl.polarity             = TB376FC_OTG_CC_NONE;
            rt->ctrl.pinAssignment        = 0U;
            rt->pm.state                  = TB376FC_DP_PM_DISCONNECTED;
            syncDpGlobalsLocked(&rt->ctrl, TB376FC_DP_OK);
            dpSyncPmGlobalsLocked(&rt->pm);
            rt->evtBusy = false;
            rt->postNotifyBusy = false;
            IOLockUnlock(lk);
            OSSafeReleaseNULL(dispRef);
            IOLog("[tb376fc-dp-pm] sleep-unplug cleanup complete\n");
            continue;
        }

        // Idle wait on pmWakeLock (event-driven wake on display power / requestPowerChange /
        // altmode / stop, parking at 0 Hz during disconnected S2Idle with 0 timer wakeups).
        const uint32_t sleepMs = tb376fc_dp_pm_worker_wait_ms(stSnap, panelOn, deferredSnap);
        if (sleepMs == TB376FC_DP_PM_WAIT_INDEFINITE) {
            IOLockLock(rt->pmWakeLock);
            if (rt->pmWakeToken == tokSnap &&
                __atomic_load_n(&gDpStopping, __ATOMIC_ACQUIRE) == 0U &&
                !dpReadPanelPowered()) {
                (void)IOLockSleep(rt->pmWakeLock, &rt->pmWakeToken, THREAD_UNINT);
            }
            IOLockUnlock(rt->pmWakeLock);
        } else {
            AbsoluteTime deadline = 0ULL;
            clock_interval_to_deadline(sleepMs, kMillisecondScale, &deadline);
            IOLockLock(rt->pmWakeLock);
            if (rt->pmWakeToken == tokSnap && __atomic_load_n(&gDpStopping, __ATOMIC_ACQUIRE) == 0U) {
                (void)IOLockSleepDeadline(rt->pmWakeLock, &rt->pmWakeToken, deadline, THREAD_UNINT);
            }
            IOLockUnlock(rt->pmWakeLock);
        }
    }

    __atomic_store_n(&rt->pmThreadExited, 1U, __ATOMIC_RELEASE);
    thread_terminate(current_thread());
}

void xnuDpAltModeCallback(void *, const Tb376fcDpAltModeEvent *evt) {
    if (!evt) {
        return;
    }
    IOLock *lk = gDpLock;
    if (!lk) {
        return;
    }

    // Persist incoming Alt-Mode event strictly UNLOCKED before touching any lock or MMIO!
    dpPersistEvtBreadcrumb(evt);

    const bool isDisconnect = (!evt->hpdHigh || evt->pinAssignment == 0U || evt->polarity == TB376FC_OTG_CC_NONE);
    const bool panelOnNow   = dpReadPanelPowered();

    // Serialize DP controller access via rt->evtBusy while keeping gDpLock UNLOCKED across
    // ALL hardware sequences, IOWorkLoop/ExtDisp calls, and persistent VFS trace writes!
    XnuDpRuntime *rt = nullptr;
    Tb376fcExternalDisplay *preDiscDisp = nullptr;
    bool wasSuspendedDisconnect = false;
    bool deferredWhileSleeping  = false;
    Tb376fcDpTimingMode preIrqMode;
    dpZeroMem(&preIrqMode, sizeof(preIrqMode));
    IOLockLock(lk);
    while (gDpRt && (gDpRt->evtBusy || gDpRt->postNotifyBusy)) {
        IOLockUnlock(lk);
        IOSleep(2U);
        IOLockLock(lk);
    }
    if (!gDpRt || gDpRt->ctrl.stage == TB376FC_DP_STAGE_OFF ||
        __atomic_load_n(&gDpStopping, __ATOMIC_ACQUIRE) != 0U) {
        IOLockUnlock(lk);
        return;
    }
    rt = gDpRt;
    if (isDisconnect) {
        (void)tb376fc_dp_pm_note_disconnect(&rt->pm, &wasSuspendedDisconnect);
        dpSyncPmGlobalsLocked(&rt->pm);
        if (rt->pm.pmEnabled) {
            dpWakePmWorker(rt);
        }
    } else if (rt->pm.pmEnabled && !panelOnNow) {
        // Hot-plug while tablet is in S2Idle sleep: cache event and defer until panel & MDP_CLK wake!
        tb376fc_dp_pm_note_attach(&rt->pm, evt, false);
        dpSyncPmGlobalsLocked(&rt->pm);
        dpWakePmWorker(rt);
        deferredWhileSleeping = true;
    }
    if (deferredWhileSleeping) {
        IOLockUnlock(lk);
        IOLog("[tb376fc-dp-pm] defer attach seq=%u while panel asleep\n",
              static_cast<unsigned>(evt->seq));
        return;
    }
    rt->evtBusy = true;
    rt->postNotifyBusy = true;
    const bool isIrqHpd = !isDisconnect && evt->hpdIrq && rt->ctrl.linkTrained &&
                          (rt->ctrl.stage >= TB376FC_DP_STAGE_TPG_DPU);
    if (isIrqHpd) {
        dpCopyMem(&preIrqMode, &rt->ctrl.activeMode, sizeof(preIrqMode));
    }
    if (isDisconnect && rt->extDisp) {
        preDiscDisp = rt->extDisp;
        preDiscDisp->retain();
    }
    IOLockUnlock(lk);

    if (isDisconnect && wasSuspendedDisconnect) {
        // Monitor unplugged while ALREADY suspended: 0 active DP/DPU MMIO!
        tb376fc_dp_audio_on_dp_disconnect();
        if (preDiscDisp) {
            preDiscDisp->onHotplugDisconnect(true);
            preDiscDisp->release();
        }
        IOLockLock(lk);
        rt->ctrl.active               = false;
        rt->ctrl.extDisplayHotplugged = false;
        rt->ctrl.polarity             = TB376FC_OTG_CC_NONE;
        rt->ctrl.pinAssignment        = 0U;
        rt->pm.state                  = TB376FC_DP_PM_DISCONNECTED;
        syncDpGlobalsLocked(&rt->ctrl, TB376FC_DP_OK);
        dpSyncPmGlobalsLocked(&rt->pm);
        if (rt->pm.pmEnabled) {
            dpWakePmWorker(rt);
        }
        rt->evtBusy = false;
        rt->postNotifyBusy = false;
        IOLockUnlock(lk);
        dpPersistEvtDoneBreadcrumb(evt->seq, TB376FC_DP_OK, 0U, 0U);
        IOLog("[tb376fc-dp-pm] disconnect while suspended seq=%u (0 MMIO)\n",
              static_cast<unsigned>(evt->seq));
        return;
    }

    // On normal disconnect, stop DP audio SPF graph + terminate Tb376fcDpAudio2Device FIRST
    // while DP link is still up, then quiesce Tb376fcExternalDisplay + unmap CB2 slots UNLOCKED!
    if (isDisconnect) {
        tb376fc_dp_audio_on_dp_disconnect();
    }
    bool preDisconnected = false;
    if (preDiscDisp) {
        preDiscDisp->onHotplugDisconnect(false);
        preDiscDisp->release();
        preDisconnected = true;
    }

    DpExtSyncPlan *syncPlan = static_cast<DpExtSyncPlan *>(IOMallocData(sizeof(DpExtSyncPlan)));
    if (syncPlan) {
        dpZeroMem(syncPlan, sizeof(*syncPlan));
    }

    Tb376fcDpMmioOps mmio;
    dpFillMmioOps(rt, &mmio);

    // XPU-safe Open-Drain TLMM GPIO 60/61 Bit-Bang I2C for WCD939x (0x0e):
    // NEVER touches 0x00a8c000 GENI SE3 FIFO MMIO (GSI/GPI-locked on TB376FC)!
    Tb376fcDpI2cOps i2c;
    dpZeroMem(&i2c, sizeof(i2c));
    i2c.ctx       = &mmio;
    i2c.readReg8  = xnuDpGpioI2cReadReg8;
    i2c.writeReg8 = xnuDpGpioI2cWriteReg8;

    Tb376fcDpRpmhOps rpmh;
    dpZeroMem(&rpmh, sizeof(rpmh));
    rpmh.ctx     = &mmio;
    rpmh.voteVrm = xnuDpRpmhVoteVrm;

    // On short-pulse IRQ_HPD retrain, suspend DP audio & block xnuDpLinkAudioCallback MMIO
    // BEFORE link/pixel clocks toggle during retrain, then resume cleanly once retrained.
    if (isIrqHpd) {
        tb376fc_dp_audio_on_dp_suspend();
        if (rt->linkMmioLock) {
            IOLockLock(rt->linkMmioLock);
            rt->linkRetraining = true;
            IOLockUnlock(rt->linkMmioLock);
        }
    }

    // Strictly UNLOCKED (neither gDpLock nor gOtgLock nor any spinlock held):
    // all hardware MMIO steps and VNOP_FSYNC'd DP_STEP VFS traces run deadlock-free!
    const int rc = tb376fc_dp_process_altmode_event(
        &rt->ctrl, evt, &mmio, &i2c, &rpmh, rt->fbIova, rt->fbStride);

    if (isIrqHpd && rt->linkMmioLock) {
        IOLockLock(rt->linkMmioLock);
        rt->linkRetraining = false;
        IOLockUnlock(rt->linkMmioLock);
    }

    uint32_t rateKhz = 0U, lanes = 0U, w = 0U, h = 0U, hz = 0U, aud = 0U;
    IOService *audNubRef = nullptr;
    Tb376fcDpEdidInfo audEdidCopy;
    dpZeroMem(&audEdidCopy, sizeof(audEdidCopy));
    bool notifyDpAudioConnect     = false;
    bool resumeDpAudioAfterIrq    = false;
    bool disconnectDpAudioAfterIrq = false;
    bool allowExtConnect          = false;
    IOLockLock(lk);
    if (isIrqHpd) {
        const bool irqModeChanged = !tb376fc_dp_modes_equal(&preIrqMode, &rt->ctrl.activeMode);
        Tb376fcDpIrqHpdPostPlan irqPost;
        tb376fc_dp_plan_irq_hpd_post(
            rc, rt->ctrl.active, rt->ctrl.linkTrained, irqModeChanged, rt->dpAudioMode, &irqPost);
        allowExtConnect           = irqPost.needExtReconnect;
        resumeDpAudioAfterIrq     = irqPost.resumeDpAudio;
        disconnectDpAudioAfterIrq = irqPost.disconnectDpAudio;
    } else if (!isDisconnect && rc == TB376FC_DP_OK && rt->ctrl.active) {
        allowExtConnect = true;
        tb376fc_dp_pm_note_attach(&rt->pm, evt, true);
        dpSyncPmGlobalsLocked(&rt->pm);
        dpWakePmWorker(rt);
        if (rt->dpAudioMode >= TB376FC_DP_AUD_MODE_EDID) {
            if (rt->extNub) {
                audNubRef = rt->extNub;
                audNubRef->retain();
            }
            dpCopyMem(&audEdidCopy, &rt->ctrl.edid, sizeof(audEdidCopy));
            notifyDpAudioConnect = true;
        }
    } else if (isDisconnect) {
        rt->pm.state = TB376FC_DP_PM_DISCONNECTED;
        dpSyncPmGlobalsLocked(&rt->pm);
        if (rt->pm.pmEnabled) {
            dpWakePmWorker(rt);
        }
    }
    syncDpGlobalsLocked(&rt->ctrl, rc);
    if (syncPlan) {
        dpPrepareExtSyncLocked(rt, allowExtConnect, syncPlan, preDisconnected);
    } else {
        dpEnsureExtNubLocked(rt);
    }
    rateKhz = rt->ctrl.trainRes.trainedRateKhz;
    lanes   = rt->ctrl.trainRes.trainedLanes;
    w       = rt->ctrl.activeMode.hActive;
    h       = rt->ctrl.activeMode.vActive;
    hz      = rt->ctrl.activeMode.refreshHz;
    aud     = rt->ctrl.audioActive ? 1U : 0U;
    // Clear hardware-link evtBusy BEFORE firing extNotifyHotplug(1ULL) / DP audio / VFS sync
    // so backboardd's immediate setDigitalOutMode() NEVER races with evtBusy!
    // postNotifyBusy stays true to serialize concurrent Alt-Mode events & tb376fc_dp_altmode_stop().
    rt->evtBusy = false;
    IOLockUnlock(lk);

    if (syncPlan) {
        dpExecuteExtSyncUnlocked(lk, syncPlan);
        IOFreeData(syncPlan, sizeof(DpExtSyncPlan));
    }

    if (notifyDpAudioConnect && __atomic_load_n(&gDpStopping, __ATOMIC_ACQUIRE) == 0U) {
        tb376fc_dp_audio_on_dp_connect(audNubRef, &audEdidCopy, xnuDpLinkAudioCallback, rt);
    } else if (resumeDpAudioAfterIrq && __atomic_load_n(&gDpStopping, __ATOMIC_ACQUIRE) == 0U) {
        tb376fc_dp_audio_on_dp_resume(xnuDpLinkAudioCallback, rt);
    } else if (disconnectDpAudioAfterIrq) {
        tb376fc_dp_audio_on_dp_disconnect();
    }
    OSSafeReleaseNULL(audNubRef);

    dpPersistEvtDoneBreadcrumb(evt->seq, rc, rateKhz, lanes);

    IOLockLock(lk);
    rt->postNotifyBusy = false;
    IOLockUnlock(lk);

    IOLog("[tb376fc-dp] evt seq=%u hpd=%u pin=%u rc=%d rate=%u lanes=%u mode=%ux%u@%u aud=%u\n",
          static_cast<unsigned>(evt->seq),
          evt->hpdHigh ? 1U : 0U,
          static_cast<unsigned>(evt->pinAssignment),
          rc,
          static_cast<unsigned>(rateKhz),
          static_cast<unsigned>(lanes),
          static_cast<unsigned>(w),
          static_cast<unsigned>(h),
          static_cast<unsigned>(hz),
          static_cast<unsigned>(aud));
}

bool dpResolveOtgHostTraceOptIn() {
    uint32_t otgHostVal = 0U, usbOtgHostVal = 0U;
    const bool hasOtgHost    = PE_parse_boot_argn("tb376fc-otg-host", &otgHostVal, sizeof(otgHostVal));
    const bool hasUsbOtgHost = PE_parse_boot_argn("tb376fc-usb-otg-host", &usbOtgHostVal, sizeof(usbOtgHostVal));
    return tb376fc_dp_altmode_resolve_otg_host_trace_opt_in(
        hasOtgHost, otgHostVal, hasUsbOtgHost, usbOtgHostVal);
}

} // namespace

extern "C" void tb376fc_dp_altmode_trace_dp_audio(
    uint32_t subStep,
    int rc,
    uint32_t a2,
    uint32_t a3,
    bool persistVfs) {
    const uint32_t tag = (UINT32_C(1) << 16U) | UINT32_C(0x0100) | (subStep & 0xffU);
    dpRingLog(TB376FC_OTGR_EVT_DP_STEP, tag, static_cast<uint32_t>(rc), a2, a3);
    if (!persistVfs || __atomic_load_n(&tb376fc_dp_stage, __ATOMIC_ACQUIRE) == 0U) {
        return;
    }
    char line[184];
    line[0] = '\0';
    DpStrBuf sb = { line, TB376FC_DP_TRACE_LINE_MAX - 1U, 0U };
    sb.putStr("DP_AUD step=");
    sb.putU32(subStep);
    sb.putStr(" rc=");
    sb.putI32(rc);
    sb.putStr(" a2=");
    sb.putHex32(a2);
    sb.putStr(" a3=");
    sb.putHex32(a3);
    sb.putCh('\n');
    if (sb.len > 0U) {
        dpPersistTraceLine(line, sb.len, true);
    }
}

extern "C" void tb376fc_dp_altmode_trace_0x16(
    uint32_t rxLen,
    uint32_t rxType,
    uint32_t rxOp,
    uint32_t w12,
    uint32_t w20,
    const Tb376fcDpAltModeEvent *evt) {
    if (__atomic_load_n(&tb376fc_dp_stage, __ATOMIC_ACQUIRE) == 0U) {
        return;
    }
    char line[184];
    const size_t n = tb376fc_dp_format_0x16_trace(line, sizeof(line), rxLen, rxType, rxOp, w12, w20, evt);
    if (n > 0U) {
        dpPersistTraceLine(line, n);
    }
}

extern "C" void tb376fc_dp_altmode_trace_ucsi_chg(
    uint32_t seq,
    bool connected,
    uint32_t role,
    uint32_t polarity,
    bool vbusPresent,
    bool partnerAlt,
    bool panAcked,
    uint32_t sdamMode) {
    if (__atomic_load_n(&tb376fc_dp_stage, __ATOMIC_ACQUIRE) == 0U) {
        return;
    }
    char line[184];
    const size_t n = tb376fc_dp_format_ucsi_chg_trace(
        line, sizeof(line), seq, connected, role, polarity, vbusPresent, partnerAlt, panAcked, sdamMode);
    if (n > 0U) {
        dpPersistTraceLine(line, n);
    }
}

extern "C" void tb376fc_dp_altmode_trace_otg_host(
    const char *tag,
    uint32_t a0,
    uint32_t a1,
    uint32_t a2) {
    if (!tag) {
        return;
    }
    const bool allow = (__atomic_load_n(&tb376fc_dp_stage, __ATOMIC_ACQUIRE) != 0U) ||
                       dpResolveOtgHostTraceOptIn();
    if (!allow) {
        return;
    }
    char line[184];
    DpStrBuf sb = { line, TB376FC_DP_TRACE_LINE_MAX - 1U, 0U };
    sb.putStr("OTG_HOST ");
    sb.putStr(tag);
    sb.putStr(" a0=");
    sb.putHex32(a0);
    sb.putStr(" a1=");
    sb.putHex32(a1);
    sb.putStr(" a2=");
    sb.putHex32(a2);
    line[sb.len++] = '\n';
    line[sb.len]   = '\0';
    dpPersistTraceLine(line, sb.len, true);
}

extern "C" bool tb376fc_dp_altmode_ensure_registered(void) {
    IOLock *lk = gDpLock;
    if (!lk || !gDpRt) {
        return false;
    }
    DpExtSyncPlan *syncPlan = static_cast<DpExtSyncPlan *>(IOMallocData(sizeof(DpExtSyncPlan)));
    if (syncPlan) {
        dpZeroMem(syncPlan, sizeof(*syncPlan));
    }
    IOLockLock(lk);
    if (gDpRt && !gDpRt->evtBusy && !gDpRt->postNotifyBusy) {
        if (syncPlan) {
            dpPrepareExtSyncLocked(gDpRt, gDpRt->ctrl.extDisplayHotplugged, syncPlan);
        } else {
            dpEnsureExtNubLocked(gDpRt);
        }
    }
    IOLockUnlock(lk);

    if (syncPlan) {
        dpExecuteExtSyncUnlocked(lk, syncPlan);
        IOFreeData(syncPlan, sizeof(DpExtSyncPlan));
    }

    IOLockLock(lk);
    const bool ok = (gDpRt != nullptr) &&
        ((gDpRt->ctrl.stage == TB376FC_DP_STAGE_EXT_DISPLAY)
            ? (gDpRt->extDisp != nullptr || gDpRt->extNub != nullptr)
            : (gDpRt->extNub != nullptr));
    IOLockUnlock(lk);
    return ok;
}

// Test-only one-shot virtual 2560x1440@60Hz dispext0 hotplug (tb376fc-dp-sim=1, NEVER in prod!).
// Publishes the real dispext0 mirroring endpoint at ~T+25s with ZERO PHY/UCSI/QMP/DP-Link/DPU12 MMIO
// so USB-DBG stays 100% live while exercising the real QuartzCore + IOSurface + CB2 mirroring pipeline.
void dpSimHotplugThread(void *arg, wait_result_t) {
    XnuDpRuntime *rt = static_cast<XnuDpRuntime *>(arg);
    auto sleepInterruptible = [](uint32_t totalMs) -> bool {
        for (uint32_t ms = 0U; ms < totalMs; ms += 100U) {
            if (__atomic_load_n(&gDpStopping, __ATOMIC_ACQUIRE) != 0U) {
                return false;
            }
            IOSleep(100U);
        }
        return __atomic_load_n(&gDpStopping, __ATOMIC_ACQUIRE) == 0U;
    };

    bool attached = false;
    bool wantRotAuto = false;
    uint32_t simModeVal = TB376FC_DP_SIM_OFF;
    IOLock *lk = gDpLock;
    if (sleepInterruptible(TB376FC_DP_SIM_DELAY_MS) && rt && lk) {
        DpExtSyncPlan *plan = static_cast<DpExtSyncPlan *>(IOMallocData(sizeof(DpExtSyncPlan)));
        if (plan) {
            dpZeroMem(plan, sizeof(*plan));
            Tb376fcExternalDisplay *disp = nullptr;
            IOLockLock(lk);
            if (gDpRt == rt && rt->simModeEnabled && rt->extDisp && !rt->ctrl.active &&
                !rt->evtBusy && !rt->postNotifyBusy) {
                disp = rt->extDisp;
                disp->retain();
                wantRotAuto = rt->simRotAuto;
                simModeVal  = rt->simModeVal;
            }
            IOLockUnlock(lk);
            if (disp) {
                if (simModeVal == TB376FC_DP_SIM_EXT_DESKTOP) {
                    tb376fc_dp_fill_sim_ext_desktop_edid(&plan->edid, &plan->mode, &plan->topo);
                } else {
                    tb376fc_dp_fill_sim_2560x1440_mode(&plan->edid, &plan->mode, &plan->topo);
                }
                tb376fc_dp_build_ext_uuid(&plan->edid, UINT64_C(0x376fc00000000a5), plan->uuid);
                IOLockLock(lk);
                if (gDpRt == rt && rt->simModeEnabled && !rt->ctrl.active &&
                    !rt->evtBusy && !rt->postNotifyBusy) {
                    __atomic_store_n(&tb376fc_dp_connected, 1U, __ATOMIC_RELEASE);
                    __atomic_store_n(&tb376fc_dp_active_width, plan->mode.hActive, __ATOMIC_RELEASE);
                    __atomic_store_n(&tb376fc_dp_active_height, plan->mode.vActive, __ATOMIC_RELEASE);
                    __atomic_store_n(&tb376fc_dp_active_hz, plan->mode.refreshHz, __ATOMIC_RELEASE);
                } else {
                    OSSafeReleaseNULL(disp);
                }
                IOLockUnlock(lk);
            }
            if (disp) {
                disp->onHotplugConnect(&plan->edid, &plan->mode, &plan->topo, plan->uuid, true, simModeVal);
                dpRingLog(TB376FC_OTGR_EVT_DP_EXT_DISP, 14U, plan->mode.hActive, plan->mode.vActive,
                          (simModeVal << 16U) | (plan->mode.refreshHz & 0xffffU));
                IOLog("[tb376fc-dp-sim] attached virtual dispext0 %ux%u@%u modes=%u sim=%u rot_auto=%u (no PHY/DPU MMIO)\n",
                      plan->mode.hActive, plan->mode.vActive, plan->mode.refreshHz,
                      plan->edid.modeCount, simModeVal, wantRotAuto ? 1U : 0U);
                disp->release();
                attached = true;
            }
            IOFreeData(plan, sizeof(DpExtSyncPlan));
        }
    }

    // Test-only tb376fc-dp-sim=2: automated L -> P (6s) -> L (8s) rotation after mirroring is live!
    if (attached && wantRotAuto) {
        bool ready = false;
        for (uint32_t ms = 0U; ms < 90000U; ms += 100U) {
            if (__atomic_load_n(&gDpStopping, __ATOMIC_ACQUIRE) != 0U) {
                break;
            }
            if (__atomic_load_n(&tb376fc_dp_ext_flips, __ATOMIC_ACQUIRE) >= TB376FC_DP_SIM_ROT_MIN_FLIPS) {
                ready = true;
                break;
            }
            IOSleep(100U);
        }
        if (ready && sleepInterruptible(4000U)) {
            const uint32_t flP = __atomic_load_n(&tb376fc_dp_ext_flips, __ATOMIC_ACQUIRE);
            const int rcP = tb376fc_imu_inject_orientation(2U); // TB376FC_IMU_ORIENT_PORTRAIT
            dpRingLog(TB376FC_OTGR_EVT_DP_EXT_DISP, 14U, 2U, static_cast<uint32_t>(rcP), flP);
            IOLog("[tb376fc-dp-sim] rot->PORTRAIT(2) rc=%d ext_fl=%u\n", rcP, flP);
            if (sleepInterruptible(6000U)) {
                const uint32_t flL = __atomic_load_n(&tb376fc_dp_ext_flips, __ATOMIC_ACQUIRE);
                const int rcL = tb376fc_imu_inject_orientation(4U); // TB376FC_IMU_ORIENT_LANDSCAPE_LEFT
                dpRingLog(TB376FC_OTGR_EVT_DP_EXT_DISP, 14U, 4U, static_cast<uint32_t>(rcL), flL);
                IOLog("[tb376fc-dp-sim] rot->LANDSCAPE(4) rc=%d ext_fl=%u\n", rcL, flL);
                (void)sleepInterruptible(8000U);
            }
            tb376fc_imu_clear_injection();
            const uint32_t flC = __atomic_load_n(&tb376fc_dp_ext_flips, __ATOMIC_ACQUIRE);
            dpRingLog(TB376FC_OTGR_EVT_DP_EXT_DISP, 14U, 0U, 0U, flC);
            IOLog("[tb376fc-dp-sim] rot-clear ext_fl=%u\n", flC);
        }
    }

    if (rt) {
        __atomic_store_n(&rt->simThreadExited, 1U, __ATOMIC_RELEASE);
    }
    thread_terminate(current_thread());
}

extern "C" int tb376fc_dp_altmode_start(void) {
    uint32_t rawArg = 0U;
    const bool hasArg = PE_parse_boot_argn("tb376fc-dp", &rawArg, sizeof(rawArg));
    const Tb376fcDpStage stage = tb376fc_dp_resolve_stage(hasArg, rawArg);
    __atomic_store_n(&tb376fc_dp_stage, static_cast<uint32_t>(stage), __ATOMIC_RELEASE);

    // STRICT FAIL-CLOSED INVARIANT: tb376fc-dp=0 (default) -> 100% INERT for DP HW!
    // ZERO MMIO, ZERO I2C, ZERO RPMh, ZERO heap allocations, ZERO OSMetaClass reg!
    // If OTG-host opt-in is explicitly enabled (tb376fc-otg-host=1), spawn ONLY the 20s previous-boot
    // trace replay thread so headless OTG_HOST breadcrumbs dump on next USB-DBG boot (still 0 VFS/threads when both 0).
    if (stage == TB376FC_DP_STAGE_OFF) {
        tb376fc_dp_status = TB376FC_DP_ERR_INERT;
        if (dpResolveOtgHostTraceOptIn() &&
            __atomic_exchange_n(&gDpPrevThreadActive, 1U, __ATOMIC_ACQ_REL) == 0U) {
            __atomic_store_n(&gDpStopping, 0U, __ATOMIC_RELEASE);
            __atomic_store_n(&gDpPrevThreadExited, 0U, __ATOMIC_RELEASE);
            thread_t prevThr = THREAD_NULL;
            if (kernel_thread_start(dpPrevTraceThread, nullptr, &prevThr) == KERN_SUCCESS && prevThr != THREAD_NULL) {
                thread_deallocate(prevThr);
            } else {
                __atomic_store_n(&gDpPrevThreadActive, 0U, __ATOMIC_RELEASE);
            }
        }
        return TB376FC_DP_OK;
    }

    if (__atomic_exchange_n(&gDpStarted, 1U, __ATOMIC_ACQ_REL) != 0U) {
        return tb376fc_dp_status;
    }

    __atomic_store_n(&gDpStopping, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&gDpPrevThreadActive, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&gDpPrevThreadExited, 0U, __ATOMIC_RELEASE);

    uint32_t rawLdob3Arg = 0U;
    const bool hasLdob3Arg = PE_parse_boot_argn("tb376fc-dp-ldob3-mv", &rawLdob3Arg, sizeof(rawLdob3Arg));
    const uint32_t ldob3VoteMv = tb376fc_dp_resolve_ldob3_mv(hasLdob3Arg, rawLdob3Arg);

    uint32_t rawMaxHzArg = 0U;
    const bool hasMaxHzArg = PE_parse_boot_argn("tb376fc-dp-max-hz", &rawMaxHzArg, sizeof(rawMaxHzArg));
    const uint32_t maxRefreshHz = tb376fc_dp_resolve_max_refresh_hz(hasMaxHzArg, rawMaxHzArg);

    uint32_t rawPmArg = 0U;
    const bool hasPmArg = PE_parse_boot_argn("tb376fc-dp-pm", &rawPmArg, sizeof(rawPmArg));
    const bool pmEnabled = tb376fc_dp_pm_resolve_enabled(hasPmArg, rawPmArg, stage);

    uint32_t rawAudArg = 0U;
    const bool hasAudArg = PE_parse_boot_argn("tb376fc-dp-audio", &rawAudArg, sizeof(rawAudArg));
    const uint32_t dpAudioMode = tb376fc_dp_audio_resolve_mode(hasAudArg, rawAudArg);
    __atomic_store_n(&tb376fc_dp_audio_mode, dpAudioMode, __ATOMIC_RELEASE);

    uint32_t rawSimArg = 0U;
    const bool hasSimArg = PE_parse_boot_argn("tb376fc-dp-sim", &rawSimArg, sizeof(rawSimArg));
    const uint32_t simMode = tb376fc_dp_resolve_sim_mode(hasSimArg, rawSimArg, stage);
    const bool simEnabled  = (simMode != TB376FC_DP_SIM_OFF);
    const bool simRotAuto  = (simMode == TB376FC_DP_SIM_ROT_AUTO);

    uint32_t rawRotDiagArg = 0U;
    const bool hasRotDiagArg = PE_parse_boot_argn("tb376fc-rot-diag", &rawRotDiagArg, sizeof(rawRotDiagArg));
    const bool rotDiagEnabled = (tb376fc_dp_resolve_rot_diag(hasRotDiagArg, rawRotDiagArg) == TB376FC_DP_ROT_DIAG_ON);

    uint32_t rawUiIdArg = 0U;
    const bool hasUiIdArg = PE_parse_boot_argn("tb376fc-ui-identity", &rawUiIdArg, sizeof(rawUiIdArg));
    const uint32_t uiIdMask = tb376fc_dp_resolve_ui_identity_mask(hasUiIdArg, rawUiIdArg);
    if (stage == TB376FC_DP_STAGE_EXT_DISPLAY && (uiIdMask & TB376FC_DP_UI_ID_BIT_DT_CAPS) != 0U) {
        // Default-ON bit 0 (0x01; instant kill-switch tb376fc-ui-identity=0): publish native 24A446
        // DeviceTree.j820ap.im4p /product display & multitasking capabilities before launchd starts
        // (omits product-id & device-perf-memory-class).
        if (IORegistryEntry *product = IORegistryEntry::fromPath("/product", gIODTPlane)) {
            static const char *const kU32Keys[2] = {
                "display-mirroring",
                "medusa-overlay-app-capability",
            };
            static const char *const kEmptyKeys[4] = {
                "ui-pip",
                "ui-overlay-app",
                "ui-floating-live-app",
                "ui-pinned-app",
            };
            static const uint8_t kOneLe[4] = { 1U, 0U, 0U, 0U };
            uint32_t addedMask = 0U;
            for (uint32_t i = 0U; i < 2U; ++i) {
                OSObject *existing = product->copyProperty(kU32Keys[i]);
                if (existing) {
                    existing->release();
                } else if (OSData *val = OSData::withBytes(kOneLe, 4U)) {
                    if (product->setProperty(kU32Keys[i], val)) {
                        addedMask |= (1U << i);
                    }
                    val->release();
                }
            }
            for (uint32_t i = 0U; i < 4U; ++i) {
                OSObject *existing = product->copyProperty(kEmptyKeys[i]);
                if (existing) {
                    existing->release();
                } else if (OSData *empty = OSData::withBytes(nullptr, 0U)) {
                    if (product->setProperty(kEmptyKeys[i], empty)) {
                        addedMask |= (1U << (i + 2U));
                    }
                    empty->release();
                }
            }
            product->release();
            IOLog("[tb376fc-dp] /product display caps added=0x%x ui_mask=0x%x\n",
                  static_cast<unsigned>(addedMask), static_cast<unsigned>(uiIdMask));
        }
    }
    if (stage == TB376FC_DP_STAGE_EXT_DISPLAY && (uiIdMask & TB376FC_DP_UI_ID_BIT_SOC_GEN) != 0U) {
        // Opt-in bit 6 (0x40): publish native J820AP /arm-io/soc-generation="H17" before launchd
        // (for A/B testing alongside bit 3 vmm-mask in libMobileGestalt DeviceSupportsEnhancedMultitasking).
        if (IORegistryEntry *armIo = IORegistryEntry::fromPath("/arm-io", gIODTPlane)) {
            OSObject *existing = armIo->copyProperty("soc-generation");
            if (existing) {
                existing->release();
            } else {
                static const char kSocGen[] = "H17";
                if (OSData *socVal = OSData::withBytes(kSocGen, sizeof(kSocGen))) {
                    const bool ok = armIo->setProperty("soc-generation", socVal);
                    socVal->release();
                    IOLog("[tb376fc-dp] /arm-io/soc-generation=H17 set=%u ui_mask=0x%x\n",
                          ok ? 1U : 0U, static_cast<unsigned>(uiIdMask));
                }
            }
            armIo->release();
        }
    }

    IOLock *lk = ensureDpLock();
    if (!lk) {
        __atomic_store_n(&gDpStarted, 0U, __ATOMIC_RELEASE);
        tb376fc_dp_status = TB376FC_DP_ERR_NOMEM;
        return TB376FC_DP_ERR_NOMEM;
    }

    IOLockLock(lk);
    XnuDpRuntime *rt = static_cast<XnuDpRuntime *>(IOMallocData(sizeof(XnuDpRuntime)));
    if (!rt) {
        IOLockUnlock(lk);
        __atomic_store_n(&gDpStarted, 0U, __ATOMIC_RELEASE);
        tb376fc_dp_status = TB376FC_DP_ERR_NOMEM;
        return TB376FC_DP_ERR_NOMEM;
    }
    dpZeroMem(rt, sizeof(*rt));
    tb376fc_dp_controller_init(&rt->ctrl, stage);
    rt->ctrl.ldob3VoteMv      = ldob3VoteMv;
    rt->ctrl.maxRefreshHz     = maxRefreshHz;
    rt->ctrl.audioOptIn       = (dpAudioMode >= TB376FC_DP_AUD_MODE_EDID);
    rt->ctrl.audioForceNoEdid = (dpAudioMode == TB376FC_DP_AUD_MODE_FORCE);
    rt->dpAudioMode           = dpAudioMode;
    rt->simModeEnabled        = simEnabled;
    rt->simRotAuto            = simRotAuto;
    rt->simModeVal            = simMode;
    rt->rotDiagEnabled        = rotDiagEnabled;
    tb376fc_dp_pm_init(&rt->pm, pmEnabled && !simEnabled);
    dpSyncPmGlobalsLocked(&rt->pm);
    rt->pmWakeLock   = IOLockAlloc();
    rt->linkMmioLock = IOLockAlloc();
    if (!rt->pmWakeLock || !rt->linkMmioLock) {
        if (rt->pmWakeLock) IOLockFree(rt->pmWakeLock);
        if (rt->linkMmioLock) IOLockFree(rt->linkMmioLock);
        IOFreeData(rt, sizeof(XnuDpRuntime));
        IOLockUnlock(lk);
        __atomic_store_n(&gDpStarted, 0U, __ATOMIC_RELEASE);
        tb376fc_dp_status = TB376FC_DP_ERR_NOMEM;
        return TB376FC_DP_ERR_NOMEM;
    }

    if (!dpMapRequiredWindowsLocked(rt, stage)) {
        dpUnmapAllWins(rt);
        IOLockFree(rt->pmWakeLock);
        IOLockFree(rt->linkMmioLock);
        IOFreeData(rt, sizeof(XnuDpRuntime));
        IOLockUnlock(lk);
        __atomic_store_n(&gDpStarted, 0U, __ATOMIC_RELEASE);
        tb376fc_dp_status = TB376FC_DP_ERR_MMIO;
        IOLog("[tb376fc-dp] start mmio map failed stage=%u\n", static_cast<unsigned>(stage));
        return TB376FC_DP_ERR_MMIO;
    }

    if (stage == TB376FC_DP_STAGE_TPG_DPU) {
        dpTryMapOptionalPhase2FbLocked(rt);
    }
    if (stage == TB376FC_DP_STAGE_EXT_DISPLAY) {
        tb376fc_dp_build_ext_uuid(nullptr, UINT64_C(0x376fc00000000a5), rt->ctrl.extUuid);
    }
    __atomic_store_n(&gDpRt, rt, __ATOMIC_RELEASE);
    dpEnsureExtNubLocked(rt);
    IOService *bootExtNub = nullptr;
    uint8_t bootUuid[16];
    dpCopyMem(bootUuid, rt->ctrl.extUuid, sizeof(bootUuid));
    if (stage == TB376FC_DP_STAGE_EXT_DISPLAY && rt->extNub) {
        bootExtNub = rt->extNub;
        bootExtNub->retain();
    }
    tb376fc_dp_status = TB376FC_DP_OK;
    IOLockUnlock(lk);

    // Binary-verified 24A446 IOMobileFramebuffer.framework _iomfb_populate_all_display_infos (dispatch_once):
    //   backboardd enumerates /arm-io/* display-subsystem/ext-display-subsystem pipes ONCE at boot!
    //   Start Tb376fcExternalDisplay (connected=false, hotPlug_notify(0)) synchronously right here BEFORE
    //   launchd/backboardd starts so _s_number_display_pipes == 2 == _s_number_display_instances at boot!
    bool bootExtStarted = false;
    if (bootExtNub) {
        if (tb376fc_dp_altmode_ensure_metaclass()) {
            Tb376fcExternalDisplay *disp = new Tb376fcExternalDisplay;
            if (disp) {
                if (disp->init() &&
                    disp->bindRuntime(rt, nullptr, nullptr, nullptr, bootUuid) &&
                    disp->attach(bootExtNub)) {
                    disp->setName("Tb376fcExternalDisplay");
                    if (disp->start(bootExtNub)) {
                        IOLockLock(lk);
                        if (gDpRt == rt && !gDpRt->extDisp) {
                            gDpRt->extDisp = disp;
                            bootExtStarted = true;
                        }
                        IOLockUnlock(lk);
                        if (!bootExtStarted) {
                            disp->stop(bootExtNub);
                            disp->detach(bootExtNub);
                            disp->release();
                        }
                    } else {
                        disp->detach(bootExtNub);
                        disp->release();
                    }
                } else {
                    disp->release();
                }
            }
        }
        if (!bootExtStarted) {
            // Never leave an orphan /arm-io/dispext0 ext-display-subsystem node without an active IOMFB
            // (would cause a 30s boot hang in backboardd pthread_dependency_wait_np)!
            IOLockLock(lk);
            if (gDpRt == rt && rt->extNub == bootExtNub && rt->dtAttached && rt->dtParent) {
                rt->extNub->detachFromParent(rt->dtParent, gIODTPlane);
                rt->dtAttached = false;
                OSSafeReleaseNULL(rt->dtParent);
            }
            IOLockUnlock(lk);
            IOLog("[tb376fc-dp-ext] warn: boot-time dispext0 start failed; detached DT node\n");
        }
        bootExtNub->release();
    }

    const int cbRc = tb376fc_usb_otg_register_dp_altmode_cb(xnuDpAltModeCallback, nullptr);

    // Spawn DP S2Idle PM worker thread when tb376fc-dp-pm=1 (default on stage >= 1; skipped in simMode).
    if (pmEnabled && !simEnabled) {
        __atomic_store_n(&rt->pmThreadExited, 0U, __ATOMIC_RELEASE);
        __atomic_store_n(&rt->pmThreadActive, 1U, __ATOMIC_RELEASE);
        thread_t pmThr = THREAD_NULL;
        if (kernel_thread_start(dpPmWorkerThread, rt, &pmThr) == KERN_SUCCESS && pmThr != THREAD_NULL) {
            thread_deallocate(pmThr);
        } else {
            __atomic_store_n(&rt->pmThreadActive, 0U, __ATOMIC_RELEASE);
        }
    }

    // Spawn test-only virtual 2560x1440@60Hz dispext0 hotplug thread ONLY when tb376fc-dp-sim=1 (fail-closed default 0).
    if (simEnabled && bootExtStarted) {
        __atomic_store_n(&rt->simThreadExited, 0U, __ATOMIC_RELEASE);
        __atomic_store_n(&rt->simThreadActive, 1U, __ATOMIC_RELEASE);
        thread_t simThr = THREAD_NULL;
        if (kernel_thread_start(dpSimHotplugThread, rt, &simThr) == KERN_SUCCESS && simThr != THREAD_NULL) {
            thread_deallocate(simThr);
        } else {
            __atomic_store_n(&rt->simThreadActive, 0U, __ATOMIC_RELEASE);
        }
    }

    // Spawn 20s async previous-boot trace reader (ONLY when tb376fc-dp >= 1!)
    thread_t prevThr = THREAD_NULL;
    __atomic_store_n(&gDpPrevThreadActive, 1U, __ATOMIC_RELEASE);
    if (kernel_thread_start(dpPrevTraceThread, nullptr, &prevThr) == KERN_SUCCESS && prevThr != THREAD_NULL) {
        thread_deallocate(prevThr);
    } else {
        __atomic_store_n(&gDpPrevThreadActive, 0U, __ATOMIC_RELEASE);
    }

    dpRingLog(TB376FC_OTGR_EVT_DP_ARMED,
              static_cast<uint32_t>(stage),
              rt->winCount,
              (cbRc == TB376FC_OTG_OK) ? 1U : 0U,
              static_cast<uint32_t>(tb376fc_dp_status));
    IOLog("[tb376fc-dp] armed stage=%u pm=%u aud=%u wins=%u cb=%u l3=%u\n",
          static_cast<unsigned>(stage),
          pmEnabled ? 1U : 0U,
          static_cast<unsigned>(dpAudioMode),
          static_cast<unsigned>(rt->winCount),
          (cbRc == TB376FC_OTG_OK) ? 1U : 0U,
          static_cast<unsigned>(ldob3VoteMv));
    return TB376FC_DP_OK;
}

extern "C" void tb376fc_dp_altmode_stop(void) {
    const uint32_t wasStarted = __atomic_exchange_n(&gDpStarted, 0U, __ATOMIC_ACQ_REL);
    __atomic_store_n(&gDpStopping, 1U, __ATOMIC_RELEASE);
    if (__atomic_load_n(&gDpPrevThreadActive, __ATOMIC_ACQUIRE) != 0U) {
        for (uint32_t ms = 0U; ms < 5000U; ms += 10U) {
            if (__atomic_load_n(&gDpPrevThreadExited, __ATOMIC_ACQUIRE) != 0U) {
                break;
            }
            IOSleep(10U);
        }
        __atomic_store_n(&gDpPrevThreadActive, 0U, __ATOMIC_RELEASE);
    }
    __atomic_store_n(&gDpTraceWrites, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&gDpBootTraceBytes, 0U, __ATOMIC_RELEASE);
    for (uint32_t ms = 0U; ms < 2000U && __atomic_load_n(&gDpTraceIoBusy, __ATOMIC_ACQUIRE) != 0U; ms += 10U) {
        IOSleep(10U);
    }
    if (wasStarted == 0U) {
        return;
    }
    tb376fc_usb_otg_unregister_dp_altmode_cb(xnuDpAltModeCallback);

    IOLock *lk = gDpLock;
    if (!lk) {
        return;
    }
    IOLockLock(lk);
    XnuDpRuntime *wakeRt = gDpRt;
    if (wakeRt) {
        dpWakePmWorker(wakeRt);
    }
    IOLockUnlock(lk);
    if (wakeRt && __atomic_load_n(&wakeRt->pmThreadActive, __ATOMIC_ACQUIRE) != 0U) {
        for (uint32_t ms = 0U; ms < 5000U; ms += 10U) {
            if (__atomic_load_n(&wakeRt->pmThreadExited, __ATOMIC_ACQUIRE) != 0U) {
                break;
            }
            dpWakePmWorker(wakeRt);
            IOSleep(10U);
        }
        __atomic_store_n(&wakeRt->pmThreadActive, 0U, __ATOMIC_RELEASE);
    }
    if (wakeRt && __atomic_load_n(&wakeRt->simThreadActive, __ATOMIC_ACQUIRE) != 0U) {
        for (uint32_t ms = 0U; ms < 5000U; ms += 10U) {
            if (__atomic_load_n(&wakeRt->simThreadExited, __ATOMIC_ACQUIRE) != 0U) {
                break;
            }
            IOSleep(10U);
        }
        __atomic_store_n(&wakeRt->simThreadActive, 0U, __ATOMIC_RELEASE);
    }

    IOLockLock(lk);
    while (gDpRt && (gDpRt->evtBusy || gDpRt->postNotifyBusy)) {
        IOLockUnlock(lk);
        IOSleep(5U);
        IOLockLock(lk);
    }
    XnuDpRuntime *rt = gDpRt;
    __atomic_store_n(&gDpRt, nullptr, __ATOMIC_RELEASE);
    __atomic_store_n(&gDpExtActive, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_dp_connected, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_dp_audio_active, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_dp_pm_state, static_cast<uint32_t>(TB376FC_DP_PM_DISCONNECTED), __ATOMIC_RELEASE);
    tb376fc_dp_status = TB376FC_DP_ERR_INERT;
    IOLockUnlock(lk);

    // Tear down DP audio AFTER evtBusy==false and gDpRt==nullptr (so no racing attach/resume can
    // re-bind rt), and strictly BEFORE disconnecting DP hardware or freeing rt!
    tb376fc_dp_audio_on_dp_disconnect();

    if (rt) {
        if (rt->extDisp) {
            IOService *nub = rt->extDisp->getProvider();
            rt->extDisp->stop(nub);
            if (nub) {
                rt->extDisp->detach(nub);
            }
            OSSafeReleaseNULL(rt->extDisp);
        }
        if (rt->ctrl.active) {
            Tb376fcDpMmioOps mmio;
            dpFillMmioOps(rt, &mmio);

            Tb376fcDpI2cOps i2c;
            dpZeroMem(&i2c, sizeof(i2c));
            i2c.ctx       = &mmio;
            i2c.readReg8  = xnuDpGpioI2cReadReg8;
            i2c.writeReg8 = xnuDpGpioI2cWriteReg8;

            Tb376fcDpRpmhOps rpmh;
            dpZeroMem(&rpmh, sizeof(rpmh));
            rpmh.ctx     = &mmio;
            rpmh.voteVrm = xnuDpRpmhVoteVrm;

            Tb376fcDpAltModeEvent discEvt;
            dpZeroMem(&discEvt, sizeof(discEvt));
            (void)tb376fc_dp_process_altmode_event(&rt->ctrl, &discEvt, &mmio, &i2c, &rpmh, 0ULL, 0U);
        }
        if (rt->extNub) {
            if (rt->dtAttached && rt->dtParent) {
                rt->extNub->detachFromParent(rt->dtParent, gIODTPlane);
                rt->dtAttached = false;
            }
            OSSafeReleaseNULL(rt->dtParent);
            IOService *parent = rt->extNub->getProvider();
            rt->extNub->stop(parent);
            if (parent) {
                rt->extNub->detach(parent);
            }
            OSSafeReleaseNULL(rt->extNub);
        }
        if (rt->fbDesc) {
            (void)tb376fc_dpu_cb2_map_ext(0U, nullptr, 0U);
            (void)rt->fbDesc->complete();
            OSSafeReleaseNULL(rt->fbDesc);
        }
        dpUnmapAllWins(rt);
        if (rt->pmWakeLock) {
            IOLockFree(rt->pmWakeLock);
            rt->pmWakeLock = nullptr;
        }
        if (rt->linkMmioLock) {
            IOLockFree(rt->linkMmioLock);
            rt->linkMmioLock = nullptr;
        }
        IOFreeData(rt, sizeof(XnuDpRuntime));
    }
}

extern "C" uint32_t tb376fc_dp_ext_is_active(void) {
    if (__atomic_load_n(&gDpStopping, __ATOMIC_ACQUIRE) != 0U) {
        return 0U;
    }
    if (__atomic_load_n(&tb376fc_dp_connected, __ATOMIC_ACQUIRE) == 0U) {
        return 0U;
    }
    return (__atomic_load_n(&gDpExtActive, __ATOMIC_ACQUIRE) != 0U) ? 1U : 0U;
}

extern "C" void tb376fc_dp_pm_notify_display_power(void) {
    IOLock *lk = gDpLock;
    if (!lk) {
        return;
    }
    IOLockLock(lk);
    XnuDpRuntime *rt = gDpRt;
    if (rt && rt->pm.pmEnabled) {
        dpWakePmWorker(rt);
    }
    IOLockUnlock(lk);
}

#else // TB376FC_DP_HOST_TEST

extern "C" void tb376fc_dp_altmode_trace_0x16(
    uint32_t,
    uint32_t,
    uint32_t,
    uint32_t,
    uint32_t,
    const Tb376fcDpAltModeEvent *) {
}

extern "C" void tb376fc_dp_altmode_trace_ucsi_chg(
    uint32_t,
    bool,
    uint32_t,
    uint32_t,
    bool,
    bool,
    bool,
    uint32_t) {
}

extern "C" void tb376fc_dp_altmode_trace_otg_host(
    const char *,
    uint32_t,
    uint32_t,
    uint32_t) {
}

extern "C" void tb376fc_dp_altmode_trace_dp_audio(
    uint32_t subStep,
    int rc,
    uint32_t a2,
    uint32_t a3,
    bool) {
    const uint32_t tag = (UINT32_C(1) << 16U) | UINT32_C(0x0100) | (subStep & 0xffU);
    dpRingLog(TB376FC_OTGR_EVT_DP_STEP, tag, static_cast<uint32_t>(rc), a2, a3);
}

extern "C" int tb376fc_dp_altmode_start(void) {
    return TB376FC_DP_ERR_INERT;
}

extern "C" void tb376fc_dp_altmode_stop(void) {
}

extern "C" bool tb376fc_dp_altmode_ensure_registered(void) {
    return false;
}

extern "C" uint32_t tb376fc_dp_ext_is_active(void) {
    return 0U;
}

extern "C" void tb376fc_dp_pm_notify_display_power(void) {
}

#endif // !TB376FC_DP_HOST_TEST

extern "C" bool tb376fc_dp_altmode_resolve_otg_host_trace_opt_in(
    bool hasOtgHost,
    uint32_t otgHostVal,
    bool hasUsbOtgHost,
    uint32_t usbOtgHostVal) {
    // Match tb376fc_usb_otg_resolve_host_opt_in() precedence: explicit tb376fc-otg-host=0 wins,
    // while both tb376fc-otg-host=1 and tb376fc-otg-host=2 persist OTG_HOST trace breadcrumbs!
    if (hasOtgHost) {
        return otgHostVal >= 1U;
    }
    if (hasUsbOtgHost) {
        return usbOtgHostVal >= 1U;
    }
    return false;
}
