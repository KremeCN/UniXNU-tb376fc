// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735):
// Hardened AppleARMBacklight-compatible IOService exposing dual-I2C AW99706 (0x76)
// backlight control to iPadOS 27 (24A446) CoreBrightness / Control Center / Settings.
//
// Backlight Resilience & Auto-Dim Root-Cause Fixes:
//   1. Non-zero IODisplayParameters["brightness"]["value"] invariant across sleep,
//      minimum brightness, and respring — prevents CoreBrightness
//      _DisplayCreateWithCapabilitiesAndID from latching displayOn=0/backlightPowered=0
//      when backboardd respawns.
//   2. DisplayBrightnessSliderPosition tracking + sudden-jump ramp break — eliminates
//      the inBootAutoDimRamp downward-drag deadlock while preserving untouched boot/wake
//      201-nit protection.
//   3. kIOMessageDeviceHasPoweredOn (0xe0000230) broadcast on wake and display client
//      reopen (respring) so CoreBrightness _BacklightGeneralInterestNotificationCallback
//      always latches backlightPowered=1 and never stalls factor fades.
//   4. Self-healing panelPowered reconciliation + tb376fc_bl_on_display_client_open()
//      hook invoked by NativeLegacyDisplay::newUserClient().
//   5. Dual-I2C AW99706 GENI SE2/SE9 error recovery (M_CMD_CANCEL -> M_CMD_ABORT +
//      M_IRQ_CLEAR + up to 3x retry + RO TLMM GPIO2 BL_EN diagnostics) + i2cDirty retry.
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMessage.h>
#include <IOKit/IOService.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSCollectionIterator.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <string.h>

#include "Tb376fcDpuDisplay.h"
#include "Tb376fcDisplayCore.h"

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
extern void tb376fc_backlight_service_static_init(void) __asm__("__GLOBAL__sub_I_Tb376fcBacklightService.cpp");
extern volatile uint32_t tb376fc_display_panel_powered;
extern volatile uint32_t tb376fc_display_dcs_asleep;
extern volatile uint32_t tb376fc_s2idle_current_state __attribute__((weak_import));
extern volatile uint32_t tb376fc_touch_hid_reports_sent;
extern kern_return_t kernel_thread_start(void (*continuation)(void *, wait_result_t), void *parameter, thread_t *new_thread);
extern void thread_deallocate(thread_t thread);

volatile uint32_t tb376fc_bl_svc_registered = 0u;
volatile uint32_t tb376fc_bl_svc_meta_spoofed = 0u;
volatile uint32_t tb376fc_bl_svc_requests = 0u;
volatile int32_t  tb376fc_bl_svc_last_nits1616 = 0;
volatile uint32_t tb376fc_bl_svc_last_level = 0u;
volatile uint32_t tb376fc_bl_svc_hw_writes = 0u;
volatile uint32_t tb376fc_bl_svc_hw_skipped = 0u;
volatile uint32_t tb376fc_bl_svc_off_suppressed = 0u;
volatile uint32_t tb376fc_bl_svc_pub_coalesced = 0u;
volatile uint32_t tb376fc_bl_svc_restore_level = TB376FC_DISP_BL_DEFAULT_LEVEL;
volatile uint32_t tb376fc_bl_svc_boot_clamped = 0u;
volatile uint32_t tb376fc_bl_svc_user_ctrl = 0u;
volatile uint32_t tb376fc_bl_svc_boot_floor = TB376FC_DISP_BL_DEFAULT_LEVEL;

// Backlight resilience telemetry counters
volatile uint32_t tb376fc_bl_svc_slider_changes = 0u;
volatile uint32_t tb376fc_bl_svc_client_reopens = 0u;
volatile uint32_t tb376fc_bl_svc_pwr_heals = 0u;
volatile uint32_t tb376fc_bl_svc_i2c_recoveries = 0u;
volatile uint32_t tb376fc_bl_svc_i2c_errors = 0u;
volatile uint32_t tb376fc_bl_svc_notify_on = 0u;
volatile int32_t  tb376fc_bl_svc_nits_cap1616 = static_cast<int32_t>(TB376FC_BL_MAX_NITS << 16);
extern volatile uint32_t tb376fc_als_live_samples __attribute__((weak_import));
}

namespace {

static constexpr uint32_t kMinNits = TB376FC_BL_MIN_NITS;   // 2 nits
static constexpr uint32_t kMidNits = 160u;                  // 160 nits
static constexpr uint32_t kMaxNits = TB376FC_BL_MAX_NITS;   // 600 nits
static constexpr uint32_t kBlI2cMaxRetries = 3u;

// 21-point perceptual gamma curve (2 .. 600 nits) encoded as signed 16.16 fixed-point nits.
static const int32_t kMarketingTable1616[21] = {
    (int32_t)(2u << 16),      // 0.00 ->   2.0 nits
    (int32_t)(3u << 16),      // 0.05 ->   3.0 nits
    (int32_t)(6u << 16),      // 0.10 ->   6.0 nits
    (int32_t)(11u << 16),     // 0.15 ->  11.0 nits
    (int32_t)(19u << 16),     // 0.20 ->  19.0 nits
    (int32_t)(30u << 16),     // 0.25 ->  30.0 nits
    (int32_t)(44u << 16),     // 0.30 ->  44.0 nits
    (int32_t)(62u << 16),     // 0.35 ->  62.0 nits
    (int32_t)(82u << 16),     // 0.40 ->  82.0 nits
    (int32_t)(106u << 16),    // 0.45 -> 106.0 nits
    (int32_t)(134u << 16),    // 0.50 -> 134.0 nits
    (int32_t)(165u << 16),    // 0.55 -> 165.0 nits
    (int32_t)(200u << 16),    // 0.60 -> 200.0 nits
    (int32_t)(238u << 16),    // 0.65 -> 238.0 nits
    (int32_t)(280u << 16),    // 0.70 -> 280.0 nits
    (int32_t)(326u << 16),    // 0.75 -> 326.0 nits
    (int32_t)(375u << 16),    // 0.80 -> 375.0 nits
    (int32_t)(428u << 16),    // 0.85 -> 428.0 nits
    (int32_t)(484u << 16),    // 0.90 -> 484.0 nits
    (int32_t)(541u << 16),    // 0.95 -> 541.0 nits
    (int32_t)(600u << 16),    // 1.00 -> 600.0 nits
};

static IOLock *gBlHwLock = nullptr;
static uint32_t gBlHwLockInit = 0u;
static Tb376fcDispBacklightCoord gBlCoord{};

// Lazily mapped ONLY if an AW99706 I2C error occurs (zero mappings on happy path).
struct GeniRecoveryMmioCtx {
    IOMemoryMap *se2Map;
    IOMemoryMap *se9Map;
    IOMemoryMap *gpio2Map;
    volatile uint32_t *se2Base;
    volatile uint32_t *se9Base;
    volatile uint32_t *gpio2Base;
    Tb376fcDispGeniBusDiag lastSe2Diag;
    Tb376fcDispGeniBusDiag lastSe9Diag;
    uint32_t lastGpio2InOut;
};

static GeniRecoveryMmioCtx gGeniRecCtx{};

static inline uint64_t blNowNs() {
    uint64_t ns = 0ULL;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}

static IOLock *ensureBlHwLock() {
    if (__atomic_load_n(&gBlHwLockInit, __ATOMIC_ACQUIRE) == 2u) {
        return gBlHwLock;
    }
    uint32_t expected = 0u;
    if (__atomic_compare_exchange_n(&gBlHwLockInit, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        gBlHwLock = IOLockAlloc();
        __atomic_store_n(&gBlHwLockInit, gBlHwLock ? 2u : 0u, __ATOMIC_RELEASE);
        return gBlHwLock;
    }
    while (__atomic_load_n(&gBlHwLockInit, __ATOMIC_ACQUIRE) == 1u) {
        IOSleep(1u);
    }
    return gBlHwLock;
}

static inline uint32_t curTouchReportSeq() {
    return __atomic_load_n(&tb376fc_touch_hid_reports_sent, __ATOMIC_ACQUIRE);
}

static void ensureGeniRecoveryMappedLocked() {
    if (!gGeniRecCtx.se2Base && !tb376fcDispIsForbiddenPhysRange(TB376FC_BL_LEFT_I2C_BASE, TB376FC_BL_I2C_SIZE)) {
        if (IODeviceMemory *m = IODeviceMemory::withRange(TB376FC_BL_LEFT_I2C_BASE, TB376FC_BL_I2C_SIZE)) {
            gGeniRecCtx.se2Map = m->map(kIOMapAnywhere | kIOMapInhibitCache);
            m->release();
            if (gGeniRecCtx.se2Map) {
                gGeniRecCtx.se2Base = reinterpret_cast<volatile uint32_t *>(gGeniRecCtx.se2Map->getVirtualAddress());
            }
        }
    }
    if (!gGeniRecCtx.se9Base && !tb376fcDispIsForbiddenPhysRange(TB376FC_BL_RIGHT_I2C_BASE, TB376FC_BL_I2C_SIZE)) {
        if (IODeviceMemory *m = IODeviceMemory::withRange(TB376FC_BL_RIGHT_I2C_BASE, TB376FC_BL_I2C_SIZE)) {
            gGeniRecCtx.se9Map = m->map(kIOMapAnywhere | kIOMapInhibitCache);
            m->release();
            if (gGeniRecCtx.se9Map) {
                gGeniRecCtx.se9Base = reinterpret_cast<volatile uint32_t *>(gGeniRecCtx.se9Map->getVirtualAddress());
            }
        }
    }
    if (!gGeniRecCtx.gpio2Base && !tb376fcDispIsForbiddenPhysRange(TB376FC_BL_EN_GPIO_PA, 0x1000ULL)) {
        if (IODeviceMemory *m = IODeviceMemory::withRange(TB376FC_BL_EN_GPIO_PA, 0x1000ULL)) {
            gGeniRecCtx.gpio2Map = m->map(kIOMapAnywhere | kIOMapInhibitCache | kIOMapReadOnly);
            m->release();
            if (gGeniRecCtx.gpio2Map) {
                gGeniRecCtx.gpio2Base = reinterpret_cast<volatile uint32_t *>(gGeniRecCtx.gpio2Map->getVirtualAddress());
            }
        }
    }
}

static volatile uint32_t *resolveGeniRegPtr(GeniRecoveryMmioCtx *ctx, uint64_t pa) {
    if (!ctx || (pa & 3ULL) != 0ULL || tb376fcDispIsForbiddenPhysRange(pa, 4ULL)) {
        return nullptr;
    }
    if (pa >= TB376FC_BL_LEFT_I2C_BASE && pa + 4ULL <= TB376FC_BL_LEFT_I2C_BASE + TB376FC_BL_I2C_SIZE && ctx->se2Base) {
        return ctx->se2Base + ((pa - TB376FC_BL_LEFT_I2C_BASE) >> 2);
    }
    if (pa >= TB376FC_BL_RIGHT_I2C_BASE && pa + 4ULL <= TB376FC_BL_RIGHT_I2C_BASE + TB376FC_BL_I2C_SIZE && ctx->se9Base) {
        return ctx->se9Base + ((pa - TB376FC_BL_RIGHT_I2C_BASE) >> 2);
    }
    return nullptr;
}

static int geniRecRead32(void *vctx, uint64_t pa, uint32_t *outVal) {
    volatile uint32_t *p = resolveGeniRegPtr(static_cast<GeniRecoveryMmioCtx *>(vctx), pa);
    if (!p || !outVal) {
        return -2;
    }
    *outVal = *p;
    __asm__ volatile("dsb ld" ::: "memory");
    return 0;
}

static int geniRecWrite32(void *vctx, uint64_t pa, uint32_t val) {
    volatile uint32_t *p = resolveGeniRegPtr(static_cast<GeniRecoveryMmioCtx *>(vctx), pa);
    if (!p) {
        return -2;
    }
    *p = val;
    __asm__ volatile("dsb sy" ::: "memory");
    return 0;
}

static void geniRecUdelay(void *, uint32_t us) {
    IODelay(us);
}

static void geniRecDsb(void *) {
    __asm__ volatile("dsb sy" ::: "memory");
}

static int geniWriteTrampoline(void *, uint32_t lvl) {
    return tb376fc_display_set_brightness(lvl);
}

static void geniRecoverBothBusesLocked(void *) {
    ensureGeniRecoveryMappedLocked();
    Tb376fcDispGeniRecoveryOps ops{};
    ops.ctx = &gGeniRecCtx;
    ops.read32 = geniRecRead32;
    ops.write32 = geniRecWrite32;
    ops.udelay = geniRecUdelay;
    ops.dsb = geniRecDsb;
    if (gGeniRecCtx.se2Base) {
        (void)tb376fcDispGeniI2cRecoverBus(&ops, TB376FC_BL_LEFT_I2C_BASE, &gGeniRecCtx.lastSe2Diag);
    }
    if (gGeniRecCtx.se9Base) {
        (void)tb376fcDispGeniI2cRecoverBus(&ops, TB376FC_BL_RIGHT_I2C_BASE, &gGeniRecCtx.lastSe9Diag);
    }
    if (gGeniRecCtx.gpio2Base) {
        gGeniRecCtx.lastGpio2InOut = gGeniRecCtx.gpio2Base[TB376FC_TLMM_REG_IN_OUT >> 2];
        __asm__ volatile("dsb ld" ::: "memory");
    }
}

struct BlWriteRecoveryInfo {
    uint32_t attempts;
    uint32_t recoveries;
    uint32_t se2Before;
    uint32_t se2After;
    uint32_t se9Before;
    uint32_t se9After;
    uint32_t gpio2InOut;
};

static int tb376fcDispHwWriteWithRecoveryLocked(uint32_t level, BlWriteRecoveryInfo *outInfo) {
    uint32_t attempts = 0u;
    uint32_t recoveries = 0u;
    const int rc = tb376fcDispBacklightWriteWithRetry(
        level,
        nullptr,
        geniWriteTrampoline,
        geniRecoverBothBusesLocked,
        geniRecUdelay,
        kBlI2cMaxRetries,
        &attempts,
        &recoveries);
    if (recoveries > 0u) {
        tb376fc_bl_svc_i2c_recoveries = tb376fc_bl_svc_i2c_recoveries + recoveries;
    }
    if (rc != TB376FC_DISP_OK) {
        tb376fc_bl_svc_i2c_errors = tb376fc_bl_svc_i2c_errors + 1u;
    }
    if (outInfo) {
        outInfo->attempts = attempts;
        outInfo->recoveries = recoveries;
        outInfo->se2Before = gGeniRecCtx.lastSe2Diag.geniStatusBefore;
        outInfo->se2After = gGeniRecCtx.lastSe2Diag.geniStatusAfter;
        outInfo->se9Before = gGeniRecCtx.lastSe9Diag.geniStatusBefore;
        outInfo->se9After = gGeniRecCtx.lastSe9Diag.geniStatusAfter;
        outInfo->gpio2InOut = gGeniRecCtx.lastGpio2InOut;
    }
    return rc;
}

static void ensureBlCoordInitializedLocked(uint64_t nowNs) {
    if (!gBlCoord.initialized) {
        const uint32_t initLvl = tb376fc_bl_level ? static_cast<uint32_t>(tb376fc_bl_level) : TB376FC_DISP_BL_DEFAULT_LEVEL;
        tb376fcDispBlInit(&gBlCoord, initLvl, nowNs);
        uint32_t bootFloor = tb376fcDispBlDefaultBootFloor(gBlCoord.hwLevel);
        uint32_t floorArg = 0u;
        if (PE_parse_boot_argn("tb376fc-bl-floor", &floorArg, sizeof(floorArg))) {
            bootFloor = (floorArg > TB376FC_DISP_BL_MAX_LEVEL) ? TB376FC_DISP_BL_MAX_LEVEL : floorArg;
        }
        tb376fcDispBlEnableBootAutoDimGuard(&gBlCoord, bootFloor, curTouchReportSeq());
        uint32_t wakeRampArg = 1u;
        if (PE_parse_boot_argn("tb376fc-bl-wake-ramp", &wakeRampArg, sizeof(wakeRampArg))) {
            tb376fcDispBlSetWakeSoftRamp(&gBlCoord, wakeRampArg != 0u);
        }
        tb376fc_bl_svc_boot_floor = gBlCoord.bootFloorLevel;
    }
}

static void syncBlTelemetryLocked() {
    tb376fc_bl_svc_hw_writes = gBlCoord.hwWrites;
    tb376fc_bl_svc_hw_skipped = gBlCoord.hwSkippedNoop;
    tb376fc_bl_svc_off_suppressed = gBlCoord.hwSuppressedOff;
    tb376fc_bl_svc_pub_coalesced = gBlCoord.pubCoalesced;
    tb376fc_bl_svc_restore_level = gBlCoord.savedRestoreLevel;
    tb376fc_bl_svc_boot_clamped = gBlCoord.bootFloorClamped;
    tb376fc_bl_svc_user_ctrl = gBlCoord.userControlTaken ? 1u : 0u;
    tb376fc_bl_svc_boot_floor = gBlCoord.bootFloorLevel;
    tb376fc_bl_svc_slider_changes = gBlCoord.sliderPosChanges;
    tb376fc_bl_svc_client_reopens = gBlCoord.clientReopens;
    tb376fc_bl_svc_pwr_heals = gBlCoord.powerDesyncHeals;
}

static bool setDictNumber32(OSDictionary *dict, const char *key, uint32_t val) {
    if (!dict || !key) {
        return false;
    }
    OSNumber *num = OSNumber::withNumber(static_cast<uint64_t>(val), 32u);
    if (!num) {
        return false;
    }
    const bool ok = dict->setObject(key, num);
    num->release();
    return ok;
}

static OSDictionary *makeMinMaxValueDict(uint32_t minVal, uint32_t maxVal, uint32_t curVal) {
    OSDictionary *d = OSDictionary::withCapacity(3u);
    if (!d) {
        return nullptr;
    }
    if (!setDictNumber32(d, "min", minVal) ||
        !setDictNumber32(d, "max", maxVal) ||
        !setDictNumber32(d, "value", curVal)) {
        d->release();
        return nullptr;
    }
    return d;
}

}  // namespace

class Tb376fcBacklightBase : public IOService {
    OSDeclareDefaultStructors(Tb376fcBacklightBase)

public:
    bool init(OSDictionary *properties = nullptr) override;
    bool start(IOService *provider) override;
    IOReturn setProperties(OSObject *properties) override;
    OSPtr<IONotifier> registerInterest(
        const OSSymbol *typeOfInterest,
        IOServiceInterestHandler handler,
        void *target,
        void *ref = nullptr) override;
    void publishDisplayParameters(uint32_t publishLevel, uint32_t hwLevel);
    void notifyPoweredOn();
    void resetLogBudget() {
        __atomic_store_n(&logCount_, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&unkKeyLogs_, 0u, __ATOMIC_RELEASE);
    }
    void setCachedLevel(uint32_t level) {
        __atomic_store_n(&curLevel_, level, __ATOMIC_RELEASE);
    }

protected:
    const OSMetaClass *appleBlMeta_;
    bool spoofMeta_;
    uint32_t curLevel_;
    uint32_t logCount_;
    uint32_t unkKeyLogs_;
    uint32_t regIntCount_;
    uint32_t lastLoggedLevel_;
    uint64_t lastLogNs_;
    int32_t nitsCap1616_;
};

OSDefineMetaClassAndStructors(Tb376fcBacklightBase, IOService)

class Tb376fcBacklightService : public Tb376fcBacklightBase {
public:
    const OSMetaClass *getMetaClass() const override {
        if (spoofMeta_ && appleBlMeta_) {
            return appleBlMeta_;
        }
        return Tb376fcBacklightBase::getMetaClass();
    }

    void enableAppleMetaSpoof(const OSMetaClass *meta) {
        appleBlMeta_ = meta;
        spoofMeta_ = (meta != nullptr);
    }
};

static uint32_t gBlSvcInitOnce = 0u;
static Tb376fcBacklightService *gBlSvc = nullptr;
static volatile uint32_t gBlInterestPokeActive = 0u;
static uint32_t gBlWakeFbActive = 0u;
static uint32_t gBlWakeFbGen = 0u;
static uint64_t gBlWakeFbDeadlineNs = 0ULL;

static inline bool blIsPanelLivePowered() {
    if (__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) == 0u) {
        return false;
    }
    if (__atomic_load_n(&tb376fc_display_dcs_asleep, __ATOMIC_ACQUIRE) != 0u) {
        return false;
    }
    if (&tb376fc_s2idle_current_state != nullptr &&
        __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE) >= 2u) {
        return false;
    }
    return true;
}

static void blWakeFallbackThread(void * /*param*/, wait_result_t /*wr*/) {
    IOLock *lk = ensureBlHwLock();
    if (!lk) {
        __atomic_store_n(&gBlWakeFbActive, 0u, __ATOMIC_RELEASE);
        thread_terminate(current_thread());
        return;
    }
    for (;;) {
        const uint64_t nowNs = blNowNs();
        const uint64_t dlNs = __atomic_load_n(&gBlWakeFbDeadlineNs, __ATOMIC_ACQUIRE);
        if (nowNs < dlNs) {
            uint64_t remMs = (dlNs - nowNs + UINT64_C(999999)) / UINT64_C(1000000);
            if (remMs > TB376FC_DISP_BL_WAKE_FALLBACK_MS) {
                remMs = TB376FC_DISP_BL_WAKE_FALLBACK_MS;
            }
            if (remMs == 0ULL) {
                remMs = 1ULL;
            }
            IOSleep(static_cast<unsigned>(remMs));
            continue;
        }

        const uint64_t fireNs = blNowNs();
        Tb376fcDispBlAction act;
        act.doHwWrite = false;
        act.doPublishParams = false;
        act.clampedByBootFloor = false;
        act.notifyPoweredOn = false;
        act.armWakeFallback = false;
        act.hwTargetLevel = 0u;
        act.publishLevel = 0u;
        act.wakeFallbackGen = 0u;
        act.wakeFallbackTarget = 0u;
        BlWriteRecoveryInfo recInfo;
        recInfo.attempts = 0u;
        recInfo.recoveries = 0u;
        recInfo.se2Before = 0u;
        recInfo.se2After = 0u;
        recInfo.se9Before = 0u;
        recInfo.se9After = 0u;
        recInfo.gpio2InOut = 0u;
        int rc = TB376FC_DISP_OK;
        uint32_t gen = 0u;
        uint32_t hwAfter = 0u;
        uint32_t fbCnt = 0u;
        bool fired = false;
        Tb376fcBacklightService *svc = nullptr;

        IOLockLock(lk);
        if (fireNs < gBlWakeFbDeadlineNs) {
            IOLockUnlock(lk);
            continue;
        }
        gen = gBlWakeFbGen;
        const bool livePowered = blIsPanelLivePowered();
        if (livePowered && gBlCoord.initialized) {
            tb376fcDispBlOnWakeFallback(&gBlCoord, gen, fireNs, &act);
            if (act.doHwWrite) {
                fired = true;
                rc = tb376fcDispHwWriteWithRecoveryLocked(act.hwTargetLevel, &recInfo);
                tb376fcDispBlCommit(&gBlCoord, &act, (rc == TB376FC_DISP_OK), fireNs);
                hwAfter = gBlCoord.hwLevel;
                fbCnt = gBlCoord.wakeFallbacksApplied;
                tb376fc_bl_svc_last_level = hwAfter;
                syncBlTelemetryLocked();
                svc = __atomic_load_n(&gBlSvc, __ATOMIC_ACQUIRE);
                if (svc && rc == TB376FC_DISP_OK) {
                    svc->setCachedLevel(hwAfter);
                }
            }
        }
        gBlWakeFbActive = 0u;
        IOLockUnlock(lk);

        if (svc && act.doPublishParams && rc == TB376FC_DISP_OK) {
            svc->publishDisplayParameters(act.publishLevel, hwAfter);
        }
        if (fired) {
            IOLog("[tb376fc-bl-svc] wake-fb hw=%u gen=%u cnt=%u rc=%d\n",
                  static_cast<unsigned>(hwAfter),
                  static_cast<unsigned>(gen),
                  static_cast<unsigned>(fbCnt),
                  rc);
        }
        break;
    }
    thread_terminate(current_thread());
}

static void blDelayedPoweredOnThread(void * /*param*/, wait_result_t /*wr*/) {
    IOSleep(80u);
    if (blIsPanelLivePowered()) {
        if (Tb376fcBacklightService *svc = __atomic_load_n(&gBlSvc, __ATOMIC_ACQUIRE)) {
            svc->notifyPoweredOn();
        }
    }
    IOSleep(270u);
    if (blIsPanelLivePowered()) {
        if (Tb376fcBacklightService *svc = __atomic_load_n(&gBlSvc, __ATOMIC_ACQUIRE)) {
            svc->notifyPoweredOn();
        }
    }
    __atomic_store_n(&gBlInterestPokeActive, 0u, __ATOMIC_RELEASE);
    thread_terminate(current_thread());
}

static void scheduleDelayedPoweredOnPoke() {
    if (__atomic_exchange_n(&gBlInterestPokeActive, 1u, __ATOMIC_ACQ_REL) != 0u) {
        return;
    }
    thread_t thr = nullptr;
    if (kernel_thread_start(blDelayedPoweredOnThread, nullptr, &thr) == KERN_SUCCESS && thr) {
        thread_deallocate(thr);
    } else {
        __atomic_store_n(&gBlInterestPokeActive, 0u, __ATOMIC_RELEASE);
    }
}

bool Tb376fcBacklightBase::init(OSDictionary *properties) {
    if (!IOService::init(properties)) {
        return false;
    }
    appleBlMeta_ = nullptr;
    spoofMeta_ = false;
    curLevel_ = tb376fc_bl_level ? static_cast<uint32_t>(tb376fc_bl_level) : TB376FC_DISP_BL_DEFAULT_LEVEL;
    logCount_ = 0u;
    unkKeyLogs_ = 0u;
    regIntCount_ = 0u;
    lastLoggedLevel_ = curLevel_;
    lastLogNs_ = 0ULL;
    nitsCap1616_ = static_cast<int32_t>(kMaxNits << 16);
    tb376fc_bl_svc_nits_cap1616 = nitsCap1616_;
    return ensureBlHwLock() != nullptr;
}

void Tb376fcBacklightBase::publishDisplayParameters(uint32_t publishLevel, uint32_t hwLevel) {
    // Brightness invariant: NEVER publish 0 into IODisplayParameters["brightness"]["value"]!
    const uint32_t safeLevel = (publishLevel >= TB376FC_DISP_BL_MIN_PUBLISH_LEVEL)
        ? publishLevel
        : ((publishLevel == 0u) ? TB376FC_DISP_BL_DEFAULT_LEVEL : TB376FC_DISP_BL_MIN_PUBLISH_LEVEL);
    const uint32_t sliderVal = tb376fcDispBlLevelToSafeSlider(safeLevel);
    const uint32_t rawMilliNits = tb376fcBacklightLevelToMilliNits(safeLevel);
    const uint32_t milliNits = (rawMilliNits < kMinNits * 1000u) ? (kMinNits * 1000u) : rawMilliNits;

    OSDictionary *params = OSDictionary::withCapacity(2u);
    OSDictionary *brt = makeMinMaxValueDict(0u, TB376FC_BL_MAX_LEVEL, sliderVal);
    OSDictionary *mn = makeMinMaxValueDict(kMinNits * 1000u, kMaxNits * 1000u, milliNits);
    if (params && brt && mn) {
        params->setObject("brightness", brt);
        params->setObject("BrightnessMilliNits", mn);
        setProperty("IODisplayParameters", params);
    }
    OSSafeReleaseNULL(mn);
    OSSafeReleaseNULL(brt);
    OSSafeReleaseNULL(params);

    // Expose live hardware level separately so sleep=0 stays observable without breaking CoreBrightness.
    setProperty("TB376FC,BacklightHardwareLevel", static_cast<unsigned long long>(hwLevel), 32u);
}

void Tb376fcBacklightBase::notifyPoweredOn() {
    (void)messageClients(kIOMessageDeviceHasPoweredOn);
    __atomic_add_fetch(&tb376fc_bl_svc_notify_on, 1u, __ATOMIC_RELAXED);
}

OSPtr<IONotifier> Tb376fcBacklightBase::registerInterest(
    const OSSymbol *typeOfInterest,
    IOServiceInterestHandler handler,
    void *target,
    void *ref) {
    OSPtr<IONotifier> notifier = IOService::registerInterest(typeOfInterest, handler, target, ref);
    if (notifier && typeOfInterest == gIOGeneralInterest) {
        const uint32_t cnt = __atomic_add_fetch(&regIntCount_, 1u, __ATOMIC_RELAXED);
        const uint32_t livePwr = blIsPanelLivePowered() ? 1u : 0u;
        const uint32_t cur = __atomic_load_n(&curLevel_, __ATOMIC_ACQUIRE);
        publishDisplayParameters(cur ? cur : TB376FC_DISP_BL_DEFAULT_LEVEL, cur);
        resetLogBudget();
        if (livePwr != 0u) {
            scheduleDelayedPoweredOnPoke();
        }
        IOLog("[tb376fc-bl-svc] reg-int pwr=%u hw=%u cnt=%u\n",
              static_cast<unsigned>(livePwr), static_cast<unsigned>(cur), static_cast<unsigned>(cnt));
    }
    return notifier;
}

bool Tb376fcBacklightBase::start(IOService *provider) {
    if (!IOService::start(provider)) {
        return false;
    }

    setName("backlight");

    // Grant backboardd/SpringBoard setProperties bypass (matches zzwb-native-sandbox-grant-set-properties.patch).
    setProperty("NativeSandboxGrantProcess", "backboardd,SpringBoard");
    setProperty("backlight-control", kOSBooleanTrue);

    // Enable CoreBrightness AABC native Auto-Brightness by default (Goodix GS6155 ALS active).
    // Escape hatch: explicit boot-arg `tb376fc-aab-nodim=1` restores AABNoDimming={1}.
    uint32_t aabNoDimArg = 0u;
    if (PE_parse_boot_argn("tb376fc-aab-nodim", &aabNoDimArg, sizeof(aabNoDimArg)) && aabNoDimArg != 0u) {
        const uint8_t aabNoDim = 1u;
        OSData *aabNoDimData = OSData::withBytes(&aabNoDim, sizeof(aabNoDim));
        if (aabNoDimData) {
            setProperty("AABNoDimming", aabNoDimData);
            aabNoDimData->release();
        }
    }

    IOLock *lk = ensureBlHwLock();
    const uint64_t nowNs = blNowNs();
    if (lk) {
        IOLockLock(lk);
        ensureBlCoordInitializedLocked(nowNs);
        curLevel_ = gBlCoord.hwLevel;
        gBlCoord.lastPublishedLevel = tb376fcDispBlSafePublishLevel(&gBlCoord, curLevel_);
        gBlCoord.lastPublishNs = nowNs;
        gBlCoord.hasPublished = true;
        IOLockUnlock(lk);
    }

    publishDisplayParameters(curLevel_, curLevel_);

    // LmaxProduct / LmidProduct / LminProduct: 4-byte 16.16 fixed-point nits OSData.
    const uint32_t lmax1616 = kMaxNits << 16;
    const uint32_t lmid1616 = kMidNits << 16;
    const uint32_t lmin1616 = kMinNits << 16;
    if (OSData *lmaxData = OSData::withBytes(&lmax1616, sizeof(lmax1616))) {
        setProperty("LmaxProduct", lmaxData);
        lmaxData->release();
    }
    if (OSData *lmidData = OSData::withBytes(&lmid1616, sizeof(lmid1616))) {
        setProperty("LmidProduct", lmidData);
        lmidData->release();
    }
    if (OSData *lminData = OSData::withBytes(&lmin1616, sizeof(lmin1616))) {
        setProperty("LminProduct", lminData);
        lminData->release();
    }

    // Marketing table (signed 16.16 nits across slider positions).
    OSData *tableData = OSData::withBytes(kMarketingTable1616, sizeof(kMarketingTable1616));
    if (tableData) {
        setProperty("backlight-marketing-table", tableData);
        tableData->release();
    }

    // Calibration parameters (16.16 fixed-point nits).
    OSDictionary *cal = OSDictionary::withCapacity(6u);
    if (cal) {
        setDictNumber32(cal, "lMinProduct", kMinNits << 16);
        setDictNumber32(cal, "lMidProduct", kMidNits << 16);
        setDictNumber32(cal, "lMaxProduct", kMaxNits << 16);
        setDictNumber32(cal, "lMinPanel", kMinNits << 16);
        setDictNumber32(cal, "lMidPanel", kMidNits << 16);
        setDictNumber32(cal, "lMaxPanel", kMaxNits << 16);
        setProperty("backlight-calibration-parameters", cal);
        cal->release();
    }

    return true;
}

IOReturn Tb376fcBacklightBase::setProperties(OSObject *properties) {
    OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
    if (!dict) {
        return kIOReturnBadArgument;
    }

    bool hasSliderPos = false;
    uint32_t sliderPos = 0u;
    if (OSNumber *sldNum = OSDynamicCast(OSNumber, dict->getObject("DisplayBrightnessSliderPosition"))) {
        sliderPos = static_cast<uint32_t>(sldNum->unsigned32BitValue());
        hasSliderPos = true;
    }

    bool hasCapUpdate = false;
    if (OSNumber *capNum = OSDynamicCast(OSNumber, dict->getObject("brightness-nits-cap"))) {
        int32_t cap1616 = static_cast<int32_t>(capNum->unsigned32BitValue());
        const int32_t minCap1616 = static_cast<int32_t>(kMinNits << 16);
        const int32_t maxCap1616 = static_cast<int32_t>(kMaxNits << 16);
        if (cap1616 > maxCap1616) {
            cap1616 = maxCap1616;
        }
        if (cap1616 < minCap1616) {
            cap1616 = minCap1616;
        }
        const int32_t prevCap = __atomic_exchange_n(&nitsCap1616_, cap1616, __ATOMIC_ACQ_REL);
        tb376fc_bl_svc_nits_cap1616 = cap1616;
        hasCapUpdate = true;
        if (cap1616 != prevCap) {
            IOLog("[tb376fc-bl-svc] nits-cap=0x%x (%u nits)\n",
                  static_cast<unsigned>(cap1616),
                  static_cast<unsigned>(cap1616 >> 16));
        }
    }

    bool hasUpdate = false;
    uint32_t targetLevel = __atomic_load_n(&curLevel_, __ATOMIC_ACQUIRE);

    if (OSNumber *nitsNum = OSDynamicCast(OSNumber, dict->getObject("brightness-nits"))) {
        int32_t nits1616 = static_cast<int32_t>(nitsNum->unsigned32BitValue());
        const int32_t cap1616 = __atomic_load_n(&nitsCap1616_, __ATOMIC_ACQUIRE);
        if (nits1616 > cap1616) {
            nits1616 = cap1616;
        }
        tb376fc_bl_svc_last_nits1616 = nits1616;
        targetLevel = tb376fcBacklightNits1616ToLevel(nits1616);
        hasUpdate = true;
    } else if (OSNumber *brtNum = OSDynamicCast(OSNumber, dict->getObject("brightness"))) {
        targetLevel = static_cast<uint32_t>(brtNum->unsigned32BitValue());
        hasUpdate = true;
    }

    if (!hasUpdate && !hasSliderPos) {
        if (hasCapUpdate) {
            return kIOReturnSuccess;
        }
        if (__atomic_fetch_add(&unkKeyLogs_, 1u, __ATOMIC_RELAXED) < 8u) {
            const char *k0 = "?";
            if (OSCollectionIterator *it = OSCollectionIterator::withCollection(dict)) {
                if (const OSSymbol *sym = OSDynamicCast(OSSymbol, it->getNextObject())) {
                    if (sym->getCStringNoCopy()) k0 = sym->getCStringNoCopy();
                }
                it->release();
            }
            IOLog("[tb376fc-bl-svc] set-other cnt=%u k0=%s\n",
                  static_cast<unsigned>(dict->getCount()), k0);
        }
        return kIOReturnSuccess;
    }

    IOLock *lk = ensureBlHwLock();
    if (!lk) {
        return kIOReturnNoMemory;
    }

    const uint64_t nowNs = blNowNs();
    const uint32_t touchSeq = curTouchReportSeq();

    // Standalone DisplayBrightnessSliderPosition update (without brightness-nits).
    if (!hasUpdate && hasSliderPos) {
        bool unlocked = false;
        uint32_t sldChg = 0u;
        IOLockLock(lk);
        ensureBlCoordInitializedLocked(nowNs);
        unlocked = tb376fcDispBlOnSliderPosition(&gBlCoord, sliderPos, nowNs, touchSeq);
        syncBlTelemetryLocked();
        sldChg = gBlCoord.sliderPosChanges;
        IOLockUnlock(lk);
        if (unlocked) {
            IOLog("[tb376fc-bl-svc] slider-unlock pos=0x%x chg=%u usr=1\n",
                  static_cast<unsigned>(sliderPos), static_cast<unsigned>(sldChg));
        }
        return kIOReturnSuccess;
    }

    const uint32_t clamped = tb376fcBacklightClampLevel(targetLevel, true);
    const bool livePowered = blIsPanelLivePowered();

    Tb376fcDispBlAction act{};
    BlWriteRecoveryInfo recInfo{};
    int rc = TB376FC_DISP_OK;
    uint32_t reqNum = 0u;
    uint32_t hwW = 0u, hwSkip = 0u, offDrop = 0u, bootClmp = 0u, usrCtrl = 0u, sldChg = 0u, hwEffective = 0u;
    bool shouldLog = false;

    IOLockLock(lk);
    ensureBlCoordInitializedLocked(nowNs);
    const bool prevUsrCtrl = gBlCoord.userControlTaken;
    const uint32_t alsLive =
        (&tb376fc_als_live_samples != nullptr)
            ? __atomic_load_n(&tb376fc_als_live_samples, __ATOMIC_ACQUIRE)
            : 0u;
    bool alsUnlockedNow = false;
    if (gBlCoord.bootAutoDimGuard && !gBlCoord.userControlTaken && livePowered &&
        alsLive > 0u && nowNs >= gBlCoord.initNs + UINT64_C(10000000000)) {
        gBlCoord.userControlTaken = true;
        gBlCoord.inBootAutoDimRamp = false;
        alsUnlockedNow = true;
    }
    reqNum = static_cast<uint32_t>(tb376fc_bl_svc_requests) + 1u;
    tb376fc_bl_svc_requests = reqNum;

    tb376fcDispBlOnSetRequestEx(
        &gBlCoord, clamped, livePowered, nowNs, touchSeq, hasSliderPos, sliderPos, &act);
    if (act.doHwWrite) {
        rc = tb376fcDispHwWriteWithRecoveryLocked(act.hwTargetLevel, &recInfo);
    }
    tb376fcDispBlCommit(&gBlCoord, &act, (rc == TB376FC_DISP_OK), nowNs);
    hwEffective = gBlCoord.hwLevel;
    if (rc == TB376FC_DISP_OK) {
        __atomic_store_n(&curLevel_, hwEffective, __ATOMIC_RELEASE);
        tb376fc_bl_svc_last_level = hwEffective;
    }
    syncBlTelemetryLocked();
    hwW = gBlCoord.hwWrites;
    hwSkip = gBlCoord.hwSkippedNoop;
    offDrop = gBlCoord.hwSuppressedOff;
    bootClmp = gBlCoord.bootFloorClamped;
    usrCtrl = gBlCoord.userControlTaken ? 1u : 0u;
    sldChg = gBlCoord.sliderPosChanges;
    const bool usrUnlockedNow = (!prevUsrCtrl && gBlCoord.userControlTaken);
    const bool bigSliderMove = (tb376fcDispBlAbsDiff(clamped, lastLoggedLevel_) >= 24u) &&
                               (nowNs >= lastLogNs_ + UINT64_C(200000000));
    if (logCount_ < 16u || (reqNum & 31u) == 0u || bigSliderMove || usrUnlockedNow ||
        alsUnlockedNow || recInfo.recoveries > 0u || rc != TB376FC_DISP_OK) {
        logCount_++;
        lastLoggedLevel_ = clamped;
        lastLogNs_ = nowNs;
        shouldLog = true;
    }
    IOLockUnlock(lk);

    if (alsUnlockedNow) {
        IOLog("[tb376fc-bl-svc] als-unlock live=%u req=%u lvl=%u hw=%u\n",
              static_cast<unsigned>(alsLive),
              static_cast<unsigned>(reqNum),
              static_cast<unsigned>(clamped),
              static_cast<unsigned>(hwEffective));
    }

    // Publish coalesced non-zero IODisplayParameters OUTSIDE gBlHwLock so I2C stays lock-clean.
    if (act.doPublishParams && rc == TB376FC_DISP_OK) {
        publishDisplayParameters(act.publishLevel, hwEffective);
    }
    if (recInfo.recoveries > 0u || rc != TB376FC_DISP_OK) {
        IOLog("[tb376fc-bl-svc] i2c-rec lvl=%u att=%u rec=%u rc=%d se2=0x%x/0x%x se9=0x%x/0x%x gpio2=0x%x\n",
              static_cast<unsigned>(act.hwTargetLevel),
              static_cast<unsigned>(recInfo.attempts),
              static_cast<unsigned>(recInfo.recoveries),
              rc,
              static_cast<unsigned>(recInfo.se2Before),
              static_cast<unsigned>(recInfo.se2After),
              static_cast<unsigned>(recInfo.se9Before),
              static_cast<unsigned>(recInfo.se9After),
              static_cast<unsigned>(recInfo.gpio2InOut));
    }
    if (shouldLog) {
        IOLog("[tb376fc-bl-svc] set lvl=%u hw=%u rc=%d req=%u wr=%u sk=%u off=%u clmp=%u usr=%u sl=%u\n",
              static_cast<unsigned>(clamped),
              static_cast<unsigned>(hwEffective),
              rc,
              static_cast<unsigned>(reqNum),
              static_cast<unsigned>(hwW),
              static_cast<unsigned>(hwSkip),
              static_cast<unsigned>(offDrop),
              static_cast<unsigned>(bootClmp),
              static_cast<unsigned>(usrCtrl),
              static_cast<unsigned>(sldChg));
    }
    return kIOReturnSuccess;
}

extern "C" int tb376fc_bl_set_panel_power(uint32_t active) {
    if (tb376fc_bl_ready == 0u) {
        return TB376FC_DISP_ERR_NOT_PROBED;
    }
    IOLock *lk = ensureBlHwLock();
    if (!lk) {
        return TB376FC_DISP_ERR_ARG;
    }

    const uint64_t nowNs = blNowNs();
    const uint32_t touchSeq = curTouchReportSeq();
    Tb376fcDispBlAction act{};
    BlWriteRecoveryInfo recInfo{};
    int rc = TB376FC_DISP_OK;
    uint32_t restoreLvl = 0u, hwAfter = 0u, hwW = 0u, offDrop = 0u, bootClmp = 0u, usrCtrl = 0u;
    bool needSpawnWakeFb = false;
    uint32_t fbGen = 0u;
    Tb376fcBacklightService *svc = nullptr;

    IOLockLock(lk);
    ensureBlCoordInitializedLocked(nowNs);
    tb376fcDispBlOnPowerChangeWithTouch(&gBlCoord, active ? 1u : 0u, nowNs, touchSeq, &act);
    if (act.doHwWrite) {
        rc = tb376fcDispHwWriteWithRecoveryLocked(act.hwTargetLevel, &recInfo);
    }
    tb376fcDispBlCommit(&gBlCoord, &act, (rc == TB376FC_DISP_OK), nowNs);
    hwAfter = gBlCoord.hwLevel;
    restoreLvl = gBlCoord.savedRestoreLevel;
    tb376fc_bl_svc_last_level = hwAfter;
    syncBlTelemetryLocked();
    hwW = gBlCoord.hwWrites;
    offDrop = gBlCoord.hwSuppressedOff;
    bootClmp = gBlCoord.bootFloorClamped;
    usrCtrl = gBlCoord.userControlTaken ? 1u : 0u;
    svc = __atomic_load_n(&gBlSvc, __ATOMIC_ACQUIRE);
    if (svc && rc == TB376FC_DISP_OK) {
        svc->setCachedLevel(hwAfter);
    }
    if (act.armWakeFallback && rc == TB376FC_DISP_OK) {
        fbGen = act.wakeFallbackGen;
        gBlWakeFbGen = fbGen;
        __atomic_store_n(
            &gBlWakeFbDeadlineNs,
            nowNs + static_cast<uint64_t>(TB376FC_DISP_BL_WAKE_FALLBACK_MS) * UINT64_C(1000000),
            __ATOMIC_RELEASE);
        if (gBlWakeFbActive == 0u) {
            gBlWakeFbActive = 1u;
            needSpawnWakeFb = true;
        }
    }
    IOLockUnlock(lk);

    if (needSpawnWakeFb) {
        thread_t fbThr = nullptr;
        if (kernel_thread_start(blWakeFallbackThread, nullptr, &fbThr) == KERN_SUCCESS && fbThr) {
            thread_deallocate(fbThr);
        } else {
            // Fail-safe: if thread spawn fails, restore savedRestoreLevel immediately so screen never sticks dim.
            IOLockLock(lk);
            gBlWakeFbActive = 0u;
            Tb376fcDispBlAction fbAct;
            tb376fcDispBlOnWakeFallback(&gBlCoord, fbGen, blNowNs(), &fbAct);
            if (fbAct.doHwWrite) {
                BlWriteRecoveryInfo fbRec{};
                const int fbRc = tb376fcDispHwWriteWithRecoveryLocked(fbAct.hwTargetLevel, &fbRec);
                tb376fcDispBlCommit(&gBlCoord, &fbAct, (fbRc == TB376FC_DISP_OK), blNowNs());
                hwAfter = gBlCoord.hwLevel;
                tb376fc_bl_svc_last_level = hwAfter;
                if (svc && fbRc == TB376FC_DISP_OK) {
                    svc->setCachedLevel(hwAfter);
                }
            }
            IOLockUnlock(lk);
        }
    }

    if (svc && act.doPublishParams && rc == TB376FC_DISP_OK) {
        svc->publishDisplayParameters(act.publishLevel, hwAfter);
    }
    if (svc && act.notifyPoweredOn && rc == TB376FC_DISP_OK) {
        svc->notifyPoweredOn();
    }
    if (recInfo.recoveries > 0u || rc != TB376FC_DISP_OK) {
        IOLog("[tb376fc-bl-svc] i2c-rec lvl=%u att=%u rec=%u rc=%d se2=0x%x/0x%x se9=0x%x/0x%x gpio2=0x%x\n",
              static_cast<unsigned>(act.hwTargetLevel),
              static_cast<unsigned>(recInfo.attempts),
              static_cast<unsigned>(recInfo.recoveries),
              rc,
              static_cast<unsigned>(recInfo.se2Before),
              static_cast<unsigned>(recInfo.se2After),
              static_cast<unsigned>(recInfo.se9Before),
              static_cast<unsigned>(recInfo.se9After),
              static_cast<unsigned>(recInfo.gpio2InOut));
    }
    IOLog("[tb376fc-bl-svc] pwr=%u wr=%u hw=%u rst=%u rc=%d tot=%u off=%u clmp=%u usr=%u msg=%u fb=%u\n",
          static_cast<unsigned>(active ? 1u : 0u),
          static_cast<unsigned>(act.doHwWrite ? 1u : 0u),
          static_cast<unsigned>(hwAfter),
          static_cast<unsigned>(restoreLvl),
          rc,
          static_cast<unsigned>(hwW),
          static_cast<unsigned>(offDrop),
          static_cast<unsigned>(bootClmp),
          static_cast<unsigned>(usrCtrl),
          static_cast<unsigned>(act.notifyPoweredOn ? 1u : 0u),
          static_cast<unsigned>(act.armWakeFallback ? 1u : 0u));
    return rc;
}

extern "C" void tb376fc_bl_on_display_client_open(void) {
    if (tb376fc_bl_ready == 0u) {
        return;
    }
    Tb376fcBacklightService *svc = __atomic_load_n(&gBlSvc, __ATOMIC_ACQUIRE);
    if (!svc) {
        return;
    }
    IOLock *lk = ensureBlHwLock();
    if (!lk) {
        return;
    }

    const uint64_t nowNs = blNowNs();
    const bool livePowered = blIsPanelLivePowered();
    const uint32_t touchSeq = curTouchReportSeq();
    Tb376fcDispBlAction act{};
    BlWriteRecoveryInfo recInfo{};
    int rc = TB376FC_DISP_OK;
    uint32_t hwAfter = 0u, reopens = 0u, heals = 0u;

    IOLockLock(lk);
    ensureBlCoordInitializedLocked(nowNs);
    tb376fcDispBlOnClientReopen(&gBlCoord, livePowered, nowNs, touchSeq, &act);
    if (act.doHwWrite) {
        rc = tb376fcDispHwWriteWithRecoveryLocked(act.hwTargetLevel, &recInfo);
    }
    tb376fcDispBlCommit(&gBlCoord, &act, (rc == TB376FC_DISP_OK), nowNs);
    hwAfter = gBlCoord.hwLevel;
    reopens = gBlCoord.clientReopens;
    heals = gBlCoord.powerDesyncHeals;
    if (rc == TB376FC_DISP_OK) {
        tb376fc_bl_svc_last_level = hwAfter;
        svc->setCachedLevel(hwAfter);
    }
    syncBlTelemetryLocked();
    IOLockUnlock(lk);

    svc->resetLogBudget();
    if (act.doPublishParams) {
        svc->publishDisplayParameters(act.publishLevel, hwAfter);
    }
    if (act.notifyPoweredOn && rc == TB376FC_DISP_OK) {
        svc->notifyPoweredOn();
        scheduleDelayedPoweredOnPoke();
    }
    IOLog("[tb376fc-bl-svc] reopen pwr=%u hw=%u pub=%u msg=%u cnt=%u heal=%u rc=%d\n",
          livePowered ? 1u : 0u,
          static_cast<unsigned>(hwAfter),
          static_cast<unsigned>(act.publishLevel),
          act.notifyPoweredOn ? 1u : 0u,
          static_cast<unsigned>(reopens),
          static_cast<unsigned>(heals),
          rc);
}

extern "C" int tb376fc_bl_set_brightness_locked(uint32_t level) {
    if (tb376fc_bl_ready == 0u) {
        return TB376FC_DISP_ERR_NOT_PROBED;
    }
    IOLock *lk = ensureBlHwLock();
    if (!lk) {
        return TB376FC_DISP_ERR_ARG;
    }
    const uint32_t clamped = tb376fcBacklightClampLevel(level, true);
    const uint64_t nowNs = blNowNs();
    IOLockLock(lk);
    ensureBlCoordInitializedLocked(nowNs);
    BlWriteRecoveryInfo recInfo{};
    const int rc = tb376fcDispHwWriteWithRecoveryLocked(clamped, &recInfo);
    if (rc == TB376FC_DISP_OK) {
        gBlCoord.hwLevel = clamped;
        gBlCoord.hwWrites += 1u;
        gBlCoord.i2cDirty = false;
        gBlCoord.wakeHoldPending = false;
        gBlCoord.wakeHoldGen += 1u;
        tb376fc_bl_svc_last_level = clamped;
        syncBlTelemetryLocked();
    } else {
        gBlCoord.i2cDirty = true;
        gBlCoord.i2cErrors += 1u;
        syncBlTelemetryLocked();
    }
    IOLockUnlock(lk);
    return rc;
}

extern "C" int tb376fc_backlight_service_start(void) {
    uint32_t blEnable = 0u;
    (void)PE_parse_boot_argn("tb376fc-backlight", &blEnable, sizeof(blEnable));
    if (blEnable != 1u || tb376fc_bl_ready == 0u) {
        return -1;
    }
    if (__atomic_exchange_n(&gBlSvcInitOnce, 1u, __ATOMIC_ACQ_REL) != 0u) {
        return gBlSvc ? 0 : -1;
    }
    if (!ensureBlHwLock()) {
        IOLog("[tb376fc-bl-svc] ERROR: gBlHwLock alloc failed\n");
        return -2;
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        IOLog("[tb376fc-bl-svc] ERROR: preModLoad failed\n");
        return -2;
    }
    tb376fc_backlight_service_static_init();
    const kern_return_t pmRc = OSMetaClass::postModLoad(handle);
    if (pmRc != KERN_SUCCESS) {
        IOLog("[tb376fc-bl-svc] ERROR: postModLoad rc=0x%x\n", static_cast<unsigned>(pmRc));
        return -3;
    }

    IOService *root = IOService::getResourceService();
    if (!root) {
        IOLog("[tb376fc-bl-svc] ERROR: IOResources unavailable\n");
        return -4;
    }

    Tb376fcBacklightService *svc = new Tb376fcBacklightService;
    if (!svc || !svc->init(nullptr)) {
        IOLog("[tb376fc-bl-svc] ERROR: alloc/init failed\n");
        return -5;
    }
    if (!svc->attach(root) || !svc->start(root)) {
        IOLog("[tb376fc-bl-svc] ERROR: attach/start failed\n");
        return -6;
    }

    const OSSymbol *sym = OSSymbol::withCStringNoCopy("AppleARMBacklight");
    const OSMetaClass *appleMeta = sym ? OSMetaClass::getMetaClassWithName(sym) : nullptr;
    if (sym) {
        sym->release();
    }
    if (appleMeta) {
        svc->enableAppleMetaSpoof(appleMeta);
        tb376fc_bl_svc_meta_spoofed = 1u;
    }
    svc->registerService();
    __atomic_store_n(&gBlSvc, svc, __ATOMIC_RELEASE);
    tb376fc_bl_svc_registered = 1u;
    const uint32_t regLvl = tb376fc_bl_level ? static_cast<uint32_t>(tb376fc_bl_level) : TB376FC_DISP_BL_DEFAULT_LEVEL;
    IOLog("[tb376fc-bl-svc] registered AppleARMBacklight (spoof=%u meta=%p lvl=%u sld=%u flr=%u)\n",
          static_cast<unsigned>(tb376fc_bl_svc_meta_spoofed),
          reinterpret_cast<const void *>(appleMeta),
          static_cast<unsigned>(regLvl),
          static_cast<unsigned>(tb376fcDispBlLevelToSafeSlider(regLvl)),
          static_cast<unsigned>(tb376fc_bl_svc_boot_floor));
    return 0;
}
