// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
// Read-Only USB-PD/45W Charging & IOPMPowerSource +
// 24 KiB Static BSS CRC-32 Standby Telemetry Ring ("PWR1")
// for iPadOS 27.0.1 (24A446, xnu-12377.121.6, arm64e).

#ifndef TB376FC_PWR_HOST_TEST
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOService.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <IOKit/pwr_mgt/IOPMpowerState.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#else
#include <string.h>
#endif

#include "Tb376fcSmartBattery.h"

extern "C" {
volatile int tb376fc_pwr_probe_status = TB376FC_PWR_ERR_HW_ABSENT;
volatile uint32_t tb376fc_pwr_spmi_hw_version = 0U;
volatile uint32_t tb376fc_pwr_last_source = 0U;
volatile uint32_t tb376fc_pwr_last_soc_pct = 0U;
volatile uint32_t tb376fc_pwr_last_vbat_mv = 0U;
volatile int32_t tb376fc_pwr_last_curr_ma = 0;
volatile int32_t tb376fc_pwr_last_temp_centi_c = 0;
volatile uint32_t tb376fc_pwr_last_usb_online = 0U;
volatile uint32_t tb376fc_pwr_poll_count = 0U;
volatile uint32_t tb376fc_pwr_update_count = 0U;
volatile uint32_t tb376fc_pwr_ro_violations = 0U;
volatile uint32_t tb376fc_pwr_firewall_blocks = 0U;
volatile uint32_t tb376fc_pwr_notify_count = 0U;
volatile uint32_t tb376fc_pwr_ring_samples = 0U;
volatile uint32_t tb376fc_pwr_adapter_watts = 0U;
volatile uint32_t tb376fc_pwr_standby_active = 0U;
volatile uint32_t tb376fc_pwr_chg_ctrl_enabled = 0U;
volatile uint32_t tb376fc_pwr_chg_ctrl_tx_count = 0U;
volatile uint32_t tb376fc_pwr_chg_ctrl_last_fcc_ua = 0U;
}

namespace {

void tb376fcPwrNotifyPollWake();
void tb376fcPwrNotifyUsbEdgeWake();

inline void zeroBytes(void *ptr, size_t n) {
    volatile uint8_t *p = static_cast<volatile uint8_t *>(ptr);
    for (size_t i = 0; i < n; ++i) {
        p[i] = 0U;
    }
}

inline void copyBytes(void *dst, const void *src, size_t n) {
    volatile uint8_t *d = static_cast<volatile uint8_t *>(dst);
    const uint8_t *s = static_cast<const uint8_t *>(src);
    for (size_t i = 0; i < n; ++i) {
        d[i] = s[i];
    }
}

inline void copyCString(char *dst, size_t dstCap, const char *src) {
    if (!dst || dstCap == 0U) {
        return;
    }
    volatile char *d = static_cast<volatile char *>(dst);
    size_t i = 0U;
    if (src) {
        for (; i + 1U < dstCap && src[i] != '\0'; ++i) {
            d[i] = src[i];
        }
    }
    d[i] = '\0';
}

#ifndef TB376FC_PWR_HOST_TEST
inline uint64_t readCntvctTicks() {
#if defined(__arm64__) || defined(__aarch64__)
    uint64_t ticks = 0ULL;
    __asm__ volatile("mrs %0, cntvct_el0" : "=r"(ticks));
    return ticks;
#else
    return 0ULL;
#endif
}
#endif

#ifndef TB376FC_PWR_HOST_TEST
extern "C" {
void *tb376fc_pwr_iomalloc_data(size_t size) __asm__("_IOMallocData");
void tb376fc_pwr_iofree_data(void *address, size_t size) __asm__("_IOFreeData");
}
#endif

// 24 KiB Standby Telemetry Ring ("PWR1") — single lazy heap alloc (IOMallocData in XNU)
// keeps static __DATA/__bss delta <= 512 B inside 24A446 fileset's fixed __DATA hole!
Tb376fcStandbyRing *gStandbyRing = nullptr;
#ifdef TB376FC_PWR_HOST_TEST
Tb376fcStandbyRing gHostStandbyRingStorage;
bool gHostStandbyRingInited = false;
#endif
#ifndef TB376FC_PWR_HOST_TEST
IOLock *gStandbyRingLock = nullptr;
#else
uint32_t gStandbyRingSpin = 0U;
#endif
uint32_t gPendingWakeEdge = 0U;
uint32_t gPendingWakeReason = TB376FC_WAKE_REASON_NONE;
uint32_t gRingShadowActive = 0U;
uint32_t gRingShadowLogEnabled = 0U;
uint32_t gRingShadowLastWake = TB376FC_WAKE_REASON_NONE;
uint32_t gRingShadowWakeEvents = 0U;

#ifndef TB376FC_PWR_HOST_TEST
IOLock *ensureStandbyRingLock() {
    IOLock *lk = __atomic_load_n(&gStandbyRingLock, __ATOMIC_ACQUIRE);
    if (lk != nullptr) {
        return lk;
    }
    IOLock *cand = IOLockAlloc();
    if (!cand) {
        return nullptr;
    }
    IOLock *expected = nullptr;
    if (__atomic_compare_exchange_n(
            &gStandbyRingLock, &expected, cand, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return cand;
    }
    IOLockFree(cand);
    return expected;
}

inline IOLock *standbyRingLock() {
    IOLock *lk = ensureStandbyRingLock();
    if (lk != nullptr) {
        IOLockLock(lk);
    }
    return lk;
}

inline void standbyRingUnlock(IOLock *lk) {
    if (lk != nullptr) {
        IOLockUnlock(lk);
    }
}
#else
inline uint32_t standbyRingLock() {
    while (__atomic_exchange_n(&gStandbyRingSpin, 1U, __ATOMIC_ACQUIRE) != 0U) {
    }
    return 1U;
}

inline void standbyRingUnlock(uint32_t) {
    __atomic_store_n(&gStandbyRingSpin, 0U, __ATOMIC_RELEASE);
}
#endif

Tb376fcStandbyRing *ensureStandbyRingAlloc() {
    Tb376fcStandbyRing *cur = __atomic_load_n(&gStandbyRing, __ATOMIC_ACQUIRE);
    if (cur != nullptr) {
        return cur;
    }
#ifdef TB376FC_PWR_HOST_TEST
    const uint32_t lk = standbyRingLock();
    if (!gHostStandbyRingInited) {
        tb376fc_standby_ring_init(&gHostStandbyRingStorage);
        gHostStandbyRingStorage.active = gRingShadowActive;
        gHostStandbyRingStorage.log_enabled = gRingShadowLogEnabled;
        gHostStandbyRingStorage.last_wake_reason = gRingShadowLastWake;
        gHostStandbyRingStorage.wake_events = gRingShadowWakeEvents;
        gHostStandbyRingInited = true;
    }
    __atomic_store_n(&gStandbyRing, &gHostStandbyRingStorage, __ATOMIC_RELEASE);
    cur = &gHostStandbyRingStorage;
    standbyRingUnlock(lk);
    return cur;
#else
    // Allocate OUTSIDE lock (IOMallocData may block); zero via volatile byte loop (0 WC-unsafe builtins)
    void *raw = tb376fc_pwr_iomalloc_data(sizeof(Tb376fcStandbyRing));
    if (!raw) {
        return nullptr;
    }
    Tb376fcStandbyRing *cand = static_cast<Tb376fcStandbyRing *>(raw);
    tb376fc_standby_ring_init(cand);
    Tb376fcStandbyRing *dup = nullptr;
    IOLock *lk = standbyRingLock();
    if (!lk) {
        tb376fc_pwr_iofree_data(cand, sizeof(Tb376fcStandbyRing));
        return nullptr;
    }
    if (gStandbyRing == nullptr) {
        cand->active = gRingShadowActive;
        cand->log_enabled = gRingShadowLogEnabled;
        cand->last_wake_reason = gRingShadowLastWake;
        cand->wake_events = gRingShadowWakeEvents;
        __atomic_store_n(&gStandbyRing, cand, __ATOMIC_RELEASE);
        cur = cand;
    } else {
        dup = cand;
        cur = gStandbyRing;
    }
    standbyRingUnlock(lk);
    if (dup != nullptr) {
        tb376fc_pwr_iofree_data(dup, sizeof(Tb376fcStandbyRing));
    }
    return cur;
#endif
}

#ifndef TB376FC_PWR_HOST_TEST
inline void standbyRingSetLogEnabled(bool enabled) {
    const uint32_t norm = enabled ? 1U : 0U;
    IOLock *lk = standbyRingLock();
    if (!lk) {
        return;
    }
    gRingShadowLogEnabled = norm;
    if (gStandbyRing != nullptr) {
        gStandbyRing->log_enabled = norm;
    }
    standbyRingUnlock(lk);
}

inline uint32_t standbyRingIsActive() {
    return __atomic_load_n(&tb376fc_pwr_standby_active, __ATOMIC_ACQUIRE);
}
#endif

inline uint32_t readLe32(const uint8_t *p) {
    return (static_cast<uint32_t>(p[0])) |
           (static_cast<uint32_t>(p[1]) << 8U) |
           (static_cast<uint32_t>(p[2]) << 16U) |
           (static_cast<uint32_t>(p[3]) << 24U);
}

inline void writeLe32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xffU);
    p[1] = static_cast<uint8_t>((v >> 8U) & 0xffU);
    p[2] = static_cast<uint8_t>((v >> 16U) & 0xffU);
    p[3] = static_cast<uint8_t>((v >> 24U) & 0xffU);
}

inline bool rangesOverlap(uint64_t aLo, uint64_t aHi, uint64_t bLo, uint64_t bHi) {
    return (aLo < bHi) && (bLo < aHi);
}

constexpr uint32_t kTsensSensorCounts[TB376FC_PWR_TSENS_COUNT] = {8U, 11U, 15U, 5U};

struct OcvCurvePoint {
    uint32_t uv;
    uint32_t socCentiPct; // 0..10000
};

// Piecewise-linear 1S2P Li-ion OCV table calibrated to TB376FC PAKALASKU2 4.50V HV pack:
// - 3100 mV = 0% (adsp_dtb.b01 gauge_cfg vbat-cut-off-mv = 0x0c1c)
// - 3946.54 mV = 55% (live silicon capture POWER_SUPPLY_VOLTAGE_OCV=3946540 @ CAPACITY=55)
// - 3980.89 mV = 58% (live Android 16 capture android16-thermal-battery.json VOLTAGE_OCV=3980894 @ CAPACITY=58)
// - 4010..4475 mV = 61%..100% (calibrated from n=1,213 live ADSP QBG low-current samples:
//   4008 mV=61%, 4122 mV=72%, 4206 mV=79%, 4340 mV=90%, 4475 mV=100% -> <= +/-1% src=1->2 handoff)
constexpr OcvCurvePoint kTb376fcOcvTable[] = {
    {3100000U,     0U},
    {3400000U,   500U},
    {3600000U,  1200U},
    {3700000U,  2200U},
    {3780000U,  3300U},
    {3850000U,  4300U},
    {3946540U,  5500U},
    {3980894U,  5800U},
    {4010000U,  6100U},
    {4122000U,  7200U},
    {4206000U,  7900U},
    {4340000U,  9000U},
    {4475000U, 10000U},
};

int readQbgMainRo(
    const Tb376fcPwrSpmiOps *ops,
    Tb376fcPwrSpmiArbiter *arb,
    int32_t apid,
    uint32_t *outVbatUv,
    uint32_t *outVbatOcvUv,
    bool *outIbatValid,
    int32_t *outIbatMa) {
    if (apid < 0 || !outVbatUv) {
        return TB376FC_PWR_ERR_MISSING_APID;
    }
    *outVbatUv = 0U;
    if (outVbatOcvUv) *outVbatOcvUv = 0U;
    if (outIbatValid) *outIbatValid = false;
    if (outIbatMa) *outIbatMa = 0;

    uint8_t ptype = 0U;
    int rc = tb376fc_pwr_spmi_observer_read_byte(
        ops, arb, static_cast<uint32_t>(apid), TB376FC_PWR_REG_PERPH_TYPE, &ptype);
    if (rc != TB376FC_PWR_OK) {
        return rc;
    }
    if (ptype != TB376FC_PWR_QBG_PERPH_TYPE) {
        return TB376FC_PWR_ERR_HW_ABSENT;
    }

    // Read 16-bit LE averaged VBAT (+0xb0..+0xb1), falling back to LAST_VBAT (+0x80..+0x81)
    uint8_t lo = 0U, hi = 0U;
    uint32_t vbatUv = 0U;
    bool gotVbat = false;
    if (tb376fc_pwr_spmi_observer_read_byte(
            ops, arb, static_cast<uint32_t>(apid), TB376FC_PWR_QBG_REG_VBAT_AVG_LO, &lo) == TB376FC_PWR_OK &&
        tb376fc_pwr_spmi_observer_read_byte(
            ops, arb, static_cast<uint32_t>(apid), static_cast<uint8_t>(TB376FC_PWR_QBG_REG_VBAT_AVG_LO + 1U), &hi) == TB376FC_PWR_OK &&
        tb376fc_pwr_decode_qbg_vbat_uv(lo, hi, &vbatUv) == TB376FC_PWR_OK) {
        gotVbat = true;
    } else if (tb376fc_pwr_spmi_observer_read_byte(
                   ops, arb, static_cast<uint32_t>(apid), TB376FC_PWR_QBG_REG_LAST_VBAT_LO, &lo) == TB376FC_PWR_OK &&
               tb376fc_pwr_spmi_observer_read_byte(
                   ops, arb, static_cast<uint32_t>(apid), static_cast<uint8_t>(TB376FC_PWR_QBG_REG_LAST_VBAT_LO + 1U), &hi) == TB376FC_PWR_OK &&
               tb376fc_pwr_decode_qbg_vbat_uv(lo, hi, &vbatUv) == TB376FC_PWR_OK) {
        gotVbat = true;
    }
    if (!gotVbat) {
        return TB376FC_PWR_ERR_HW_ABSENT;
    }
    *outVbatUv = vbatUv;

    // Optional OCV-like register (+0xc0..+0xc1)
    if (outVbatOcvUv) {
        uint8_t olo = 0U, ohi = 0U;
        uint32_t ocvUv = 0U;
        if (tb376fc_pwr_spmi_observer_read_byte(
                ops, arb, static_cast<uint32_t>(apid), TB376FC_PWR_QBG_REG_VBAT_OCV_LO, &olo) == TB376FC_PWR_OK &&
            tb376fc_pwr_spmi_observer_read_byte(
                ops, arb, static_cast<uint32_t>(apid), static_cast<uint8_t>(TB376FC_PWR_QBG_REG_VBAT_OCV_LO + 1U), &ohi) == TB376FC_PWR_OK &&
            tb376fc_pwr_decode_qbg_vbat_uv(olo, ohi, &ocvUv) == TB376FC_PWR_OK) {
            *outVbatOcvUv = ocvUv;
        }
    }

    // Live signed 16-bit LE IBAT1 (+0x94..+0x95) for early-boot IR-drop compensation
    if (outIbatValid && outIbatMa) {
        uint8_t ilo = 0U, ihi = 0U;
        int32_t ibatMa = 0;
        if (tb376fc_pwr_spmi_observer_read_byte(
                ops, arb, static_cast<uint32_t>(apid), TB376FC_PWR_QBG_REG_IBAT1_LO, &ilo) == TB376FC_PWR_OK &&
            tb376fc_pwr_spmi_observer_read_byte(
                ops, arb, static_cast<uint32_t>(apid), static_cast<uint8_t>(TB376FC_PWR_QBG_REG_IBAT1_LO + 1U), &ihi) == TB376FC_PWR_OK &&
            tb376fc_pwr_decode_qbg_ibat_ma(ilo, ihi, &ibatMa) == TB376FC_PWR_OK) {
            *outIbatValid = true;
            *outIbatMa = ibatMa;
        }
    }
    return TB376FC_PWR_OK;
}

int readBclChannelVbatUv(
    const Tb376fcPwrSpmiOps *ops,
    Tb376fcPwrSpmiArbiter *arb,
    int32_t apid,
    uint8_t *outBclSts,
    uint32_t *outUv) {
    if (apid < 0) {
        return TB376FC_PWR_ERR_MISSING_APID;
    }
    uint8_t enCtl = 0U;
    int rc = tb376fc_pwr_spmi_observer_read_byte(
        ops, arb, static_cast<uint32_t>(apid), TB376FC_PWR_REG_EN_CTL1, &enCtl);
    if (rc != TB376FC_PWR_OK) {
        return rc;
    }
    if ((enCtl & TB376FC_PWR_BCL_EN_MASK) == 0U) {
        return TB376FC_PWR_ERR_HW_ABSENT;
    }
    uint8_t digMajor = 0U;
    rc = tb376fc_pwr_spmi_observer_read_byte(
        ops, arb, static_cast<uint32_t>(apid), TB376FC_PWR_REG_DIG_MAJOR, &digMajor);
    if (rc != TB376FC_PWR_OK) {
        return rc;
    }
    uint8_t sts = 0U;
    rc = tb376fc_pwr_spmi_observer_read_byte(
        ops, arb, static_cast<uint32_t>(apid), TB376FC_PWR_REG_STATUS1, &sts);
    if (rc == TB376FC_PWR_OK && outBclSts) {
        *outBclSts = sts;
    }
    uint8_t lo = 0U;
    uint8_t hi = 0U;
    rc = tb376fc_pwr_spmi_observer_read_byte(
        ops, arb, static_cast<uint32_t>(apid), TB376FC_PWR_BCL_REG_VBAT_ADC_LO, &lo);
    if (rc != TB376FC_PWR_OK) {
        return rc;
    }
    if (digMajor >= 5U) {
        rc = tb376fc_pwr_spmi_observer_read_byte(
            ops, arb, static_cast<uint32_t>(apid), TB376FC_PWR_BCL_REG_VBAT_ADC_HI, &hi);
        if (rc != TB376FC_PWR_OK) {
            return rc;
        }
    }
    return tb376fc_pwr_decode_bcl_vbat_uv(digMajor, lo, hi, outUv);
}

int readAdc5SdamSlotUv(
    const Tb376fcPwrSpmiOps *ops,
    Tb376fcPwrSpmiArbiter *arb,
    int32_t apid,
    uint32_t slotIdx,
    uint32_t prescaleNum,
    uint32_t prescaleDen,
    uint32_t *outUv) {
    if (apid < 0 || slotIdx >= 8U) {
        return TB376FC_PWR_ERR_MISSING_APID;
    }
    const uint8_t baseOff = static_cast<uint8_t>(TB376FC_PWR_ADC5_GEN3_DATA0_BASE + (2U * slotIdx));
    uint8_t lo = 0U;
    uint8_t hi = 0U;
    int rc = tb376fc_pwr_spmi_observer_read_byte(ops, arb, static_cast<uint32_t>(apid), baseOff, &lo);
    if (rc != TB376FC_PWR_OK) {
        return rc;
    }
    rc = tb376fc_pwr_spmi_observer_read_byte(
        ops, arb, static_cast<uint32_t>(apid), static_cast<uint8_t>(baseOff + 1U), &hi);
    if (rc != TB376FC_PWR_OK) {
        return rc;
    }
    return tb376fc_pwr_decode_adc5_volt_uv(lo, hi, prescaleNum, prescaleDen, outUv);
}

}  // namespace

extern "C" uint32_t tb376fc_pwr_ring_pull(uint8_t *outBuf, uint32_t outCap) {
    if (!outBuf || outCap == 0U) {
        return 0U;
    }
    Tb376fcStandbyRing *ring = __atomic_load_n(&gStandbyRing, __ATOMIC_ACQUIRE);
    if (!ring) {
        return 0U;
    }
    const auto lk = standbyRingLock();
    if (!lk) {
        return 0U;
    }
    const uint32_t written = tb376fc_standby_ring_serialize(ring, outBuf, outCap);
    standbyRingUnlock(lk);
    return written;
}

#if !defined(TB376FC_PWR_HOST_TEST)
extern "C" void tb376fc_camera_will_sleep(void);
#endif

extern "C" void tb376fc_pwr_ring_set_active(uint32_t active) {
    const uint32_t norm = (active != 0U) ? 1U : 0U;
    const auto lk = standbyRingLock();
    if (lk) {
        gRingShadowActive = norm;
        if (gStandbyRing != nullptr) {
            gStandbyRing->active = norm;
        }
        standbyRingUnlock(lk);
    }
    __atomic_store_n(&tb376fc_pwr_standby_active, norm, __ATOMIC_RELEASE);
    tb376fcPwrNotifyPollWake();
#if !defined(TB376FC_PWR_HOST_TEST)
    if (norm != 0U) {
        tb376fc_camera_will_sleep();
    }
#endif
}

extern "C" void tb376fc_pwr_ring_note_wake(uint32_t wakeReason) {
    const auto lk = standbyRingLock();
    if (lk) {
        gRingShadowLastWake = wakeReason;
        gRingShadowWakeEvents++;
        if (gStandbyRing != nullptr) {
            gStandbyRing->last_wake_reason = wakeReason;
            gStandbyRing->wake_events++;
        }
        gPendingWakeEdge = 1U;
        gPendingWakeReason = wakeReason;
        standbyRingUnlock(lk);
    }
    if (wakeReason == TB376FC_WAKE_REASON_USB_PLUGIN) {
        tb376fcPwrNotifyUsbEdgeWake();
    } else {
        tb376fcPwrNotifyPollWake();
    }
}

extern "C" void tb376fc_pwr_ring_reset(void) {
    const auto lk = standbyRingLock();
    if (lk) {
        gRingShadowActive = 0U;
        gRingShadowLogEnabled = 0U;
        gRingShadowLastWake = TB376FC_WAKE_REASON_NONE;
        gRingShadowWakeEvents = 0U;
        if (gStandbyRing != nullptr) {
            tb376fc_standby_ring_init(gStandbyRing);
        }
        gPendingWakeEdge = 0U;
        gPendingWakeReason = TB376FC_WAKE_REASON_NONE;
        standbyRingUnlock(lk);
    }
    __atomic_store_n(&tb376fc_pwr_ring_samples, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_pwr_standby_active, 0U, __ATOMIC_RELEASE);
}

extern "C" void tb376fc_pwr_ring_push_sample(const Tb376fcStandbySample *sample) {
    if (!sample) {
        return;
    }
    Tb376fcStandbyRing *ring = ensureStandbyRingAlloc();
    if (!ring) {
        return;
    }
    Tb376fcStandbySample tmp;
    tb376fc_ring_copy_volatile(&tmp, sample, sizeof(tmp));
    const auto lk = standbyRingLock();
    if (!lk) {
        return;
    }
    if (ring->active != 0U) {
        tmp.flags = static_cast<uint16_t>(tmp.flags | TB376FC_RING_FLAG_RING_ACTIVE);
    }
    if (gPendingWakeEdge != 0U) {
        tmp.flags = static_cast<uint16_t>(tmp.flags | TB376FC_RING_FLAG_WAKE_EDGE);
        if (tmp.wake_reason == 0U) {
            tmp.wake_reason = static_cast<uint16_t>(gPendingWakeReason & 0xffffU);
        }
        if (tmp.irq_delta_wakes == 0U) {
            tmp.irq_delta_wakes = 1U;
        }
        gPendingWakeEdge = 0U;
    }
    tb376fc_standby_ring_push(ring, &tmp);
    const uint32_t total = ring->total_written;
    standbyRingUnlock(lk);
    __atomic_store_n(&tb376fc_pwr_ring_samples, total, __ATOMIC_RELEASE);
}

extern "C" bool tb376fc_pwr_is_forbidden_phys_range(uint64_t physAddr, uint64_t byteLen) {
    // Treat byteLen == 0 as a 1-byte point probe so callers passing 0 cannot bypass forbidden-PA checks.
    const uint64_t effLen = (byteLen == 0ULL) ? 1ULL : byteLen;
    if (physAddr > UINT64_MAX - effLen) {
        return true;
    }
    const uint64_t end = physAddr + effLen;
    // Hard architectural exclusions (TLMM gap, disp_rdump_region, high DRAM reserved tail)
    if (rangesOverlap(physAddr, end, TB376FC_PWR_FORBIDDEN_TLMM_GAP_LO, TB376FC_PWR_FORBIDDEN_TLMM_GAP_HI)) {
        return true;
    }
    if (rangesOverlap(physAddr, end, TB376FC_PWR_FORBIDDEN_DISP_RDUMP_LO, TB376FC_PWR_FORBIDDEN_DISP_RDUMP_HI)) {
        return true;
    }
    if (rangesOverlap(physAddr, end, TB376FC_PWR_FORBIDDEN_HIGH_DRAM_LO, TB376FC_PWR_FORBIDDEN_HIGH_DRAM_HI)) {
        return true;
    }
    // Positive allowlist inside SPMI PMIC Arbiter bus window [0x0c400000, 0x0c900000):
    // ONLY Core RO [0x0c400000, 0x0c403000) and Observer RO [0x0c440000, 0x0c4c0000) are permitted.
    // All other SPMI apertures (CNFG, INTR, and write channels) are structurally forbidden.
    if (rangesOverlap(physAddr, end, TB376FC_PWR_SPMI_BUS_WINDOW_LO, TB376FC_PWR_SPMI_BUS_WINDOW_HI)) {
        const bool inCore = (physAddr >= TB376FC_PWR_SPMI_CORE_PHYS) &&
                            (end <= TB376FC_PWR_SPMI_CORE_PHYS + TB376FC_PWR_SPMI_CORE_SIZE);
        const bool inObsrvr = (physAddr >= TB376FC_PWR_SPMI_OBSRVR_PHYS) &&
                              (end <= TB376FC_PWR_SPMI_OBSRVR_PHYS + TB376FC_PWR_SPMI_OBSRVR_SIZE);
        if (!inCore && !inObsrvr) {
            return true;
        }
    }
    return false;
}

extern "C" int tb376fc_pwr_spmi_configure_layout(uint32_t hwVersion, Tb376fcPwrSpmiArbiter *arb) {
    if (!arb) {
        return TB376FC_PWR_ERR_ARG;
    }
    arb->hwVersion = hwVersion;
    arb->apidMapOff = 0U;
    arb->maxApids = 0U;
    arb->obsEeStride = 0U;
    arb->obsStride = 0U;
    arb->valid = false;

    if (hwVersion >= TB376FC_PWR_PMIC_ARB_V7_MIN && hwVersion < TB376FC_PWR_PMIC_ARB_V7_MAX_EXCL) {
        arb->apidMapOff = TB376FC_PWR_PMIC_ARB_V7_APID_MAP;
        arb->maxApids = TB376FC_PWR_PMIC_ARB_V7_MAX_APIDS;
        arb->obsEeStride = TB376FC_PWR_PMIC_ARB_V7_OBS_EE;
        arb->obsStride = TB376FC_PWR_PMIC_ARB_V7_OBS_STRIDE;
        arb->valid = true;
        return TB376FC_PWR_OK;
    }
    if (hwVersion >= TB376FC_PWR_PMIC_ARB_V5_MIN && hwVersion < TB376FC_PWR_PMIC_ARB_V7_MIN) {
        arb->apidMapOff = TB376FC_PWR_PMIC_ARB_V5_APID_MAP;
        arb->maxApids = TB376FC_PWR_PMIC_ARB_V5_MAX_APIDS;
        arb->obsEeStride = TB376FC_PWR_PMIC_ARB_V5_OBS_EE;
        arb->obsStride = TB376FC_PWR_PMIC_ARB_V5_OBS_STRIDE;
        arb->valid = true;
        return TB376FC_PWR_OK;
    }
    return TB376FC_PWR_ERR_BAD_VERSION;
}

extern "C" int tb376fc_pwr_spmi_find_apid(
    const Tb376fcPwrSpmiOps *ops,
    const Tb376fcPwrSpmiArbiter *arb,
    uint16_t targetPpid,
    int32_t *outApid) {
    if (!ops || !ops->coreRead32 || !arb || !outApid) {
        return TB376FC_PWR_ERR_ARG;
    }
    *outApid = -1;
    if (!arb->valid) {
        return TB376FC_PWR_ERR_BAD_VERSION;
    }
    for (uint32_t apid = 0U; apid < arb->maxApids; ++apid) {
        const uint64_t off = static_cast<uint64_t>(arb->apidMapOff) + (4ULL * static_cast<uint64_t>(apid));
        if (off + 4ULL > TB376FC_PWR_SPMI_CORE_SIZE) {
            break;
        }
        uint32_t regVal = 0U;
        if (ops->coreRead32(ops->ctx, static_cast<uint32_t>(off), &regVal) != 0) {
            return TB376FC_PWR_ERR_IO;
        }
        if (regVal == 0U) {
            continue;
        }
        const uint16_t ppid = static_cast<uint16_t>((regVal >> 8U) & 0x0fffU);
        if (ppid == targetPpid) {
            *outApid = static_cast<int32_t>(apid);
            return TB376FC_PWR_OK;
        }
    }
    return TB376FC_PWR_ERR_MISSING_APID;
}

extern "C" uint32_t tb376fc_pwr_spmi_build_observer_cmd(uint8_t regOff) {
    return (TB376FC_PWR_PMIC_ARB_OP_EXT_READL << 27U) | (static_cast<uint32_t>(regOff) << 4U);
}

extern "C" int tb376fc_pwr_spmi_validate_observer_cmd(uint32_t cmdVal) {
    const uint32_t opcode = (cmdVal >> 27U) & 0x1fU;
    if (opcode != TB376FC_PWR_PMIC_ARB_OP_EXT_READL) {
        return TB376FC_PWR_ERR_READONLY_VIOLATION;
    }
    if ((cmdVal & 0x07fff00fU) != 0U) {
        return TB376FC_PWR_ERR_READONLY_VIOLATION;
    }
    return TB376FC_PWR_OK;
}

extern "C" int tb376fc_pwr_spmi_observer_read_byte(
    const Tb376fcPwrSpmiOps *ops,
    Tb376fcPwrSpmiArbiter *arb,
    uint32_t apid,
    uint8_t regOff,
    uint8_t *outByte) {
    if (!ops || !ops->obsrvrRead32 || !ops->obsrvrWriteCmd32 || !arb || !outByte) {
        return TB376FC_PWR_ERR_ARG;
    }
    *outByte = 0U;
    if (!arb->valid || arb->obsStride < 0x20U || apid >= arb->maxApids) {
        return TB376FC_PWR_ERR_ARG;
    }
    const uint64_t chOff = (static_cast<uint64_t>(arb->obsEeStride) * TB376FC_PWR_SPMI_EE) +
                           (static_cast<uint64_t>(arb->obsStride) * static_cast<uint64_t>(apid));
    if (chOff + 0x20ULL > TB376FC_PWR_SPMI_OBSRVR_SIZE || (chOff & 3ULL) != 0ULL) {
        return TB376FC_PWR_ERR_ARG;
    }
    const uint32_t cmd = tb376fc_pwr_spmi_build_observer_cmd(regOff);
    if (tb376fc_pwr_spmi_validate_observer_cmd(cmd) != TB376FC_PWR_OK) {
        arb->readonlyViolationCount++;
        return TB376FC_PWR_ERR_READONLY_VIOLATION;
    }
    const uint32_t cmdOff = static_cast<uint32_t>(chOff + TB376FC_PWR_PMIC_ARB_CMD_OFF);
    const uint32_t stsOff = static_cast<uint32_t>(chOff + TB376FC_PWR_PMIC_ARB_STATUS_OFF);
    const uint32_t rdataOff = static_cast<uint32_t>(chOff + TB376FC_PWR_PMIC_ARB_RDATA0_OFF);

    const uint32_t maxIter = arb->pollMaxIter ? arb->pollMaxIter : TB376FC_PWR_SPMI_POLL_MAX_ITER;
    int lastRc = TB376FC_PWR_ERR_IO;
    for (uint32_t attempt = 0U; attempt < 8U; ++attempt) {
#if !defined(TB376FC_PWR_HOST_TEST) || !TB376FC_PWR_HOST_TEST
        if (attempt > 0U) {
            IODelay(200U * attempt);
        }
#endif
        if (ops->obsrvrWriteCmd32(ops->ctx, cmdOff, cmd) != 0) {
            lastRc = TB376FC_PWR_ERR_IO;
            continue;
        }
        if (ops->barrier) {
            ops->barrier(ops->ctx);
        }
        uint32_t sts = 0U;
        bool readErr = false;
        for (uint32_t iter = 0U; iter < maxIter; ++iter) {
            if (ops->obsrvrRead32(ops->ctx, stsOff, &sts) != 0) {
                readErr = true;
                break;
            }
            if (sts != 0U) {
                break;
            }
        }
        if (readErr) {
            lastRc = TB376FC_PWR_ERR_IO;
            continue;
        }
        if (sts == 0U) {
            lastRc = TB376FC_PWR_ERR_TIMEOUT;
            continue;
        }
        if ((sts & TB376FC_PWR_PMIC_ARB_STATUS_DONE) == 0U ||
            (sts & TB376FC_PWR_PMIC_ARB_STATUS_ERR_MASK) != 0U) {
            lastRc = TB376FC_PWR_ERR_IO;
            continue;
        }
        uint32_t rdata = 0U;
        if (ops->obsrvrRead32(ops->ctx, rdataOff, &rdata) != 0) {
            lastRc = TB376FC_PWR_ERR_IO;
            continue;
        }
        *outByte = static_cast<uint8_t>(rdata & 0xffU);
        arb->readSuccessCount++;
        return TB376FC_PWR_OK;
    }
    if (lastRc == TB376FC_PWR_ERR_TIMEOUT) {
        arb->timeoutCount++;
    }
    arb->readErrorCount++;
    return lastRc;
}

extern "C" int tb376fc_pwr_decode_bcl_vbat_uv(
    uint8_t digMajor,
    uint8_t loByte,
    uint8_t hiByte,
    uint32_t *outUv) {
    if (!outUv) {
        return TB376FC_PWR_ERR_ARG;
    }
    *outUv = 0U;
    uint64_t uv = 0ULL;
    if (digMajor >= 5U) {
        const uint16_t u16 = static_cast<uint16_t>(loByte) | (static_cast<uint16_t>(hiByte) << 8U);
        const int16_t raw16 = static_cast<int16_t>(u16);
        if (raw16 <= 0 || raw16 == TB376FC_PWR_BCL_V5_INVALID_CODE) {
            return TB376FC_PWR_ERR_HW_ABSENT;
        }
        // bcl_pmic5.ko (dig_major >= 5): 194,637 nV/LSB -> uV = (raw16 * 194637) / 1000
        uv = (static_cast<uint64_t>(static_cast<uint16_t>(raw16)) * 194637ULL + 500ULL) / 1000ULL;
    } else {
        if (loByte == 0U || loByte >= TB376FC_PWR_BCL_V4_INVALID_CODE) {
            return TB376FC_PWR_ERR_HW_ABSENT;
        }
        uv = static_cast<uint64_t>(loByte) * 49827ULL;
    }
    if (uv < TB376FC_PWR_VBAT_VALID_MIN_UV || uv > TB376FC_PWR_VBAT_VALID_MAX_UV) {
        return TB376FC_PWR_ERR_HW_ABSENT;
    }
    *outUv = static_cast<uint32_t>(uv);
    return TB376FC_PWR_OK;
}

extern "C" int tb376fc_pwr_decode_qbg_vbat_uv(uint8_t loByte, uint8_t hiByte, uint32_t *outUv) {
    if (!outUv) {
        return TB376FC_PWR_ERR_ARG;
    }
    *outUv = 0U;
    const uint16_t u16 = static_cast<uint16_t>(loByte) | (static_cast<uint16_t>(hiByte) << 8U);
    const int16_t raw16 = static_cast<int16_t>(u16);
    if (raw16 <= 0 || raw16 == TB376FC_PWR_BCL_V5_INVALID_CODE) {
        return TB376FC_PWR_ERR_HW_ABSENT;
    }
    const uint64_t uv = (static_cast<uint64_t>(static_cast<uint16_t>(raw16)) * TB376FC_PWR_QBG_VBAT_LSB_NV + 500ULL) / 1000ULL;
    if (uv < TB376FC_PWR_VBAT_VALID_MIN_UV || uv > TB376FC_PWR_VBAT_VALID_MAX_UV) {
        return TB376FC_PWR_ERR_HW_ABSENT;
    }
    *outUv = static_cast<uint32_t>(uv);
    return TB376FC_PWR_OK;
}

extern "C" int tb376fc_pwr_decode_qbg_ibat_ma(uint8_t loByte, uint8_t hiByte, int32_t *outMa) {
    if (!outMa) {
        return TB376FC_PWR_ERR_ARG;
    }
    *outMa = 0;
    const uint16_t u16 = static_cast<uint16_t>(loByte) | (static_cast<uint16_t>(hiByte) << 8U);
    if (u16 == 0x7fffU || u16 == 0x8000U) {
        return TB376FC_PWR_ERR_HW_ABSENT;
    }
    // Live silicon verified (SM8735P + qpnp-qbg.c hardware sense polarity):
    // PM7550BA QBG_MAIN 0x4f94..0x4f95 reports NEGATIVE signed 16-bit codes while CHARGING
    // (e.g. -812 at 4019 mV charge lift, -775 at 4014 mV charge lift, -47 at 3986 mV trickle)
    // and POSITIVE codes while DISCHARGING. Negate to normalize to Apple/ADSP convention:
    // +mA = charging, -mA = discharging!
    const int32_t rawSigned = static_cast<int32_t>(static_cast<int16_t>(u16));
    const int32_t signedMa = -rawSigned;
    if (signedMa < -TB376FC_PWR_QBG_IBAT_MAX_ABS_MA || signedMa > TB376FC_PWR_QBG_IBAT_MAX_ABS_MA) {
        return TB376FC_PWR_ERR_HW_ABSENT;
    }
    *outMa = signedMa;
    return TB376FC_PWR_OK;
}

extern "C" int tb376fc_pwr_decode_adc5_volt_uv(
    uint8_t loByte,
    uint8_t hiByte,
    uint32_t prescaleNum,
    uint32_t prescaleDen,
    uint32_t *outUv) {
    if (!outUv || prescaleNum == 0U || prescaleDen == 0U) {
        return TB376FC_PWR_ERR_ARG;
    }
    *outUv = 0U;
    const uint16_t raw = static_cast<uint16_t>(loByte) | (static_cast<uint16_t>(hiByte) << 8U);
    if (raw == 0U || raw == TB376FC_PWR_ADC5_GEN3_INVALID_CODE || raw == 0xffffU) {
        return TB376FC_PWR_ERR_HW_ABSENT;
    }
    const int16_t signedCode = static_cast<int16_t>(raw);
    if (signedCode <= 0) {
        return TB376FC_PWR_ERR_HW_ABSENT;
    }
    // qcom_vadc_scale_hw_calib_volt: uV = ((code * 1,875,000) / 0x7fff) * den / num
    const uint64_t baseUv = (static_cast<uint64_t>(signedCode) * TB376FC_PWR_ADC5_VREF_UV) /
                            static_cast<uint64_t>(TB376FC_PWR_ADC5_FULL_SCALE_CODE);
    const uint64_t scaledUv = (baseUv * static_cast<uint64_t>(prescaleDen)) /
                              static_cast<uint64_t>(prescaleNum);
    if (scaledUv > UINT32_MAX) {
        return TB376FC_PWR_ERR_PROTO;
    }
    *outUv = static_cast<uint32_t>(scaledUv);
    return TB376FC_PWR_OK;
}

extern "C" int tb376fc_pwr_spmi_init(const Tb376fcPwrSpmiOps *ops, Tb376fcPwrSpmiArbiter *arb) {
    if (!ops || !ops->coreRead32 || !ops->obsrvrRead32 || !ops->obsrvrWriteCmd32 || !arb) {
        return TB376FC_PWR_ERR_ARG;
    }
    zeroBytes(arb, sizeof(*arb));
    arb->pollMaxIter = TB376FC_PWR_SPMI_POLL_MAX_ITER;
    arb->ponApid = -1;
    arb->qbgPm7550Apid = -1;
    arb->bclPm7550Apid = -1;
    arb->bclPmxrApid = -1;
    arb->vadcAdspApid = -1;
    arb->vadcSdam0Apid = -1;
    arb->usbModeSdamApid = -1;
    arb->tempAlarmPm7550Apid = -1;
    arb->tempAlarmPmxrApid = -1;

    uint32_t hwVer = 0U;
    if (ops->coreRead32(ops->ctx, TB376FC_PWR_PMIC_ARB_VER_OFF, &hwVer) != 0) {
        return TB376FC_PWR_ERR_IO;
    }
    const int rc = tb376fc_pwr_spmi_configure_layout(hwVer, arb);
    if (rc != TB376FC_PWR_OK) {
        return rc;
    }
    (void)tb376fc_pwr_spmi_find_apid(ops, arb, TB376FC_PWR_PPID_PMK8550_PON, &arb->ponApid);
    (void)tb376fc_pwr_spmi_find_apid(ops, arb, TB376FC_PWR_PPID_PM7550BA_QBG_MAIN, &arb->qbgPm7550Apid);
    (void)tb376fc_pwr_spmi_find_apid(ops, arb, TB376FC_PWR_PPID_PM7550BA_BCL, &arb->bclPm7550Apid);
    (void)tb376fc_pwr_spmi_find_apid(ops, arb, TB376FC_PWR_PPID_PMXR2230_BCL, &arb->bclPmxrApid);
    (void)tb376fc_pwr_spmi_find_apid(ops, arb, TB376FC_PWR_PPID_PMK8550_VADC_ADSP, &arb->vadcAdspApid);
    (void)tb376fc_pwr_spmi_find_apid(ops, arb, TB376FC_PWR_PPID_PMK8550_VADC_SDAM0, &arb->vadcSdam0Apid);
    (void)tb376fc_pwr_spmi_find_apid(ops, arb, TB376FC_PWR_PPID_PMK8550_SDAM71, &arb->usbModeSdamApid);
    (void)tb376fc_pwr_spmi_find_apid(ops, arb, TB376FC_PWR_PPID_PM7550BA_TEMP_ALARM, &arb->tempAlarmPm7550Apid);
    (void)tb376fc_pwr_spmi_find_apid(ops, arb, TB376FC_PWR_PPID_PMXR2230_TEMP_ALARM, &arb->tempAlarmPmxrApid);
    return TB376FC_PWR_OK;
}

extern "C" int tb376fc_pwr_spmi_sample_ro(
    const Tb376fcPwrSpmiOps *ops,
    Tb376fcPwrSpmiArbiter *arb,
    Tb376fcPwrSpmiSample *outSample) {
    if (!ops || !arb || !outSample) {
        return TB376FC_PWR_ERR_ARG;
    }
    zeroBytes(outSample, sizeof(*outSample));
    if (!arb->valid) {
        return TB376FC_PWR_ERR_BAD_VERSION;
    }
    outSample->arbiterValid = true;

    if (arb->ponApid >= 0) {
        uint8_t pon = 0U;
        if (tb376fc_pwr_spmi_observer_read_byte(
                ops, arb, static_cast<uint32_t>(arb->ponApid), TB376FC_PWR_REG_RT_STS, &pon) == TB376FC_PWR_OK) {
            outSample->ponValid = true;
            outSample->ponRtSts = pon;
        }
    }

    // Priority 0: PM7550BA QBG_MAIN @ 0x074f (16-bit LE 0.195 mV VBAT + live signed IBAT1, RO!)
    uint32_t vbatUv = 0U;
    uint32_t vbatOcvUv = 0U;
    bool ibatValid = false;
    int32_t ibatMa = 0;
    if (readQbgMainRo(ops, arb, arb->qbgPm7550Apid, &vbatUv, &vbatOcvUv, &ibatValid, &ibatMa) == TB376FC_PWR_OK) {
        outSample->vbatValid = true;
        outSample->vbatUv = vbatUv;
        outSample->vbatOcvUv = vbatOcvUv;
        outSample->ibatValid = ibatValid;
        outSample->ibatMa = ibatMa;
        outSample->vbatSourcePpid = TB376FC_PWR_PPID_PM7550BA_QBG_MAIN;
    }

    // Priority 1: PM7550BA BCL @ 0x0747 (direct battery/charger rail; also read bclStatus if QBG succeeded)
    uint8_t bclSts = 0U;
    if (!outSample->vbatValid) {
        if (readBclChannelVbatUv(ops, arb, arb->bclPm7550Apid, &bclSts, &vbatUv) == TB376FC_PWR_OK) {
            outSample->vbatValid = true;
            outSample->vbatUv = vbatUv;
            outSample->bclStatus = bclSts;
            outSample->vbatSourcePpid = TB376FC_PWR_PPID_PM7550BA_BCL;
        }
    } else if (arb->bclPm7550Apid >= 0) {
        if (tb376fc_pwr_spmi_observer_read_byte(
                ops, arb, static_cast<uint32_t>(arb->bclPm7550Apid), TB376FC_PWR_REG_STATUS1, &bclSts) == TB376FC_PWR_OK) {
            outSample->bclStatus = bclSts;
        }
    }
    // Priority 2: ADSP periodic vadctm SDAM @ 0x0092 slot 1 (VBATT 1:3) or slot 0 (VPH_PWR 1:3)
    if (!outSample->vbatValid && arb->vadcAdspApid >= 0) {
        for (uint32_t slot = 1U;; --slot) {
            uint32_t candUv = 0U;
            if (readAdc5SdamSlotUv(ops, arb, arb->vadcAdspApid, slot, 1U, 3U, &candUv) == TB376FC_PWR_OK &&
                candUv >= TB376FC_PWR_VBAT_VALID_MIN_UV && candUv <= TB376FC_PWR_VBAT_VALID_MAX_UV) {
                outSample->vbatValid = true;
                outSample->vbatUv = candUv;
                outSample->vbatSourcePpid = TB376FC_PWR_PPID_PMK8550_VADC_ADSP;
                break;
            }
            if (slot == 0U) {
                break;
            }
        }
    }
    // Priority 3: PMXR2230 BCL v5 @ 0x0147 (VPH_PWR)
    if (!outSample->vbatValid &&
        readBclChannelVbatUv(ops, arb, arb->bclPmxrApid, &bclSts, &vbatUv) == TB376FC_PWR_OK) {
        outSample->vbatValid = true;
        outSample->vbatUv = vbatUv;
        outSample->bclStatus = bclSts;
        outSample->vbatSourcePpid = TB376FC_PWR_PPID_PMXR2230_BCL;
    }

    // Read-only USB-IN / VBUS presence via PMK8550 SDAM71 usb_mode@0x50 and optional VADC slot 2 (1:16)
    if (arb->usbModeSdamApid >= 0) {
        uint8_t usbMode = 0U;
        if (tb376fc_pwr_spmi_observer_read_byte(
                ops, arb, static_cast<uint32_t>(arb->usbModeSdamApid),
                TB376FC_PWR_SDAM71_REG_USB_MODE, &usbMode) == TB376FC_PWR_OK) {
            outSample->usbModeByte = usbMode;
            outSample->usbOnlineValid = true;
            outSample->usbOnline = (usbMode != 0U && usbMode != 0xffU);
        }
    }
    if (arb->vadcAdspApid >= 0) {
        uint32_t vbusUv = 0U;
        if (readAdc5SdamSlotUv(ops, arb, arb->vadcAdspApid, 2U, 1U, 16U, &vbusUv) == TB376FC_PWR_OK &&
            vbusUv <= 22000000U) {
            outSample->vbusUv = vbusUv;
            outSample->usbOnlineValid = true;
            if (vbusUv >= TB376FC_PWR_VBUS_ONLINE_MIN_UV) {
                outSample->usbOnline = true;
            }
        }
    }

    // Optional PMIC Temp-Alarm STATUS1 (bits [2:0] / [6:4])
    const int32_t taApid = (arb->tempAlarmPm7550Apid >= 0) ? arb->tempAlarmPm7550Apid : arb->tempAlarmPmxrApid;
    if (taApid >= 0) {
        uint8_t taSts = 0U;
        if (tb376fc_pwr_spmi_observer_read_byte(
                ops, arb, static_cast<uint32_t>(taApid), TB376FC_PWR_REG_STATUS1, &taSts) == TB376FC_PWR_OK) {
            outSample->tempAlarmStage = static_cast<uint8_t>(taSts & 0x07U);
        }
    }

    return outSample->vbatValid ? TB376FC_PWR_OK : TB376FC_PWR_ERR_HW_ABSENT;
}

extern "C" int tb376fc_pwr_tsens_decode_sn_status(uint32_t rawReg, int32_t *outDeciDegC) {
    if (!outDeciDegC) {
        return TB376FC_PWR_ERR_ARG;
    }
    *outDeciDegC = 0;
    if ((rawReg & TB376FC_PWR_TSENS_SN_VALID_MASK) == 0U) {
        return TB376FC_PWR_ERR_HW_ABSENT;
    }
    // Sign-extend 12-bit two's complement deci-degC (qcom_tsens.ko tsens_hw_to_mC)
    const uint32_t u12 = rawReg & TB376FC_PWR_TSENS_SN_TEMP_MASK;
    const int32_t deciC = static_cast<int32_t>((u12 ^ 0x800U) - 0x800U);
    if (deciC < TB376FC_PWR_TSENS_MIN_DECI_DEGC || deciC > TB376FC_PWR_TSENS_MAX_DECI_DEGC) {
        return TB376FC_PWR_ERR_PROTO;
    }
    *outDeciDegC = deciC;
    return TB376FC_PWR_OK;
}

extern "C" int tb376fc_pwr_tsens_sample_ro(
    const Tb376fcPwrTsensOps *ops,
    Tb376fcPwrTsensSample *outSample) {
    if (!ops || !ops->srotRead32 || !ops->tmRead32 || !outSample) {
        return TB376FC_PWR_ERR_ARG;
    }
    zeroBytes(outSample, sizeof(*outSample));
    int64_t sumDeci = 0;
    int32_t minDeci = 32767;
    int32_t maxDeci = -32768;

    for (uint32_t c = 0U; c < TB376FC_PWR_TSENS_COUNT; ++c) {
        uint32_t ctrlReg = 0U;
        if (ops->srotRead32(ops->ctx, c, TB376FC_PWR_TSENS_SROT_CTRL_OFF, &ctrlReg) != 0) {
            continue;
        }
        if ((ctrlReg & TB376FC_PWR_TSENS_SROT_EN_BIT) == 0U) {
            continue;
        }
        if (c == 0U) {
            uint32_t ver = 0U;
            if (ops->srotRead32(ops->ctx, 0U, TB376FC_PWR_TSENS_SROT_HW_VER_OFF, &ver) == 0) {
                outSample->hwVersion0 = ver;
            }
        }
        outSample->controllersEnabled++;
        uint32_t trdy = 0U;
        (void)ops->tmRead32(ops->ctx, c, TB376FC_PWR_TSENS_TM_TRDY_OFF, &trdy);
        (void)trdy;

        const uint32_t nSens = kTsensSensorCounts[c];
        for (uint32_t s = 0U; s < nSens; ++s) {
            const uint32_t off = TB376FC_PWR_TSENS_TM_SN_STATUS_OFF + (4U * s);
            int32_t deciC = 0;
            bool ok = false;
            for (uint32_t attempt = 0U; attempt < 3U; ++attempt) {
                uint32_t raw = 0U;
                if (ops->tmRead32(ops->ctx, c, off, &raw) != 0) {
                    break;
                }
                if (tb376fc_pwr_tsens_decode_sn_status(raw, &deciC) == TB376FC_PWR_OK) {
                    ok = true;
                    break;
                }
            }
            if (ok && deciC >= TB376FC_PWR_TSENS_MIN_DECI_DEGC && deciC <= TB376FC_PWR_TSENS_MAX_DECI_DEGC) {
                outSample->sensorsValid++;
                sumDeci = static_cast<int64_t>(
                    static_cast<uint64_t>(sumDeci) + static_cast<uint64_t>(static_cast<int64_t>(deciC)));
                if (deciC < minDeci) minDeci = deciC;
                if (deciC > maxDeci) maxDeci = deciC;
            }
        }
    }

    if (outSample->sensorsValid == 0U) {
        return TB376FC_PWR_ERR_HW_ABSENT;
    }
    outSample->valid = true;
    outSample->minDeciDegC = minDeci;
    outSample->maxDeciDegC = maxDeci;
    outSample->avgDeciDegC = static_cast<int32_t>(sumDeci / static_cast<int64_t>(outSample->sensorsValid));
    return TB376FC_PWR_OK;
}

extern "C" void tb376fc_pwr_firewall_policy_init_ro(Tb376fcPwrFirewallPolicy *policy) {
    if (!policy) {
        return;
    }
    zeroBytes(policy, sizeof(*policy));
    policy->chgCtrlEnabled = false;
}

extern "C" int tb376fc_pwr_firewall_validate_tx(
    const Tb376fcPwrFirewallPolicy *policy,
    uint32_t opcode,
    uint32_t propertyId,
    uint32_t value) {
    // Layer 1: Structural unconditional hard-block (NEVER permitted under ANY boot-arg or mode)
    if (TB376FC_PWR_IS_HARD_FORBIDDEN_TX(opcode, propertyId)) {
        __atomic_fetch_add(&tb376fc_pwr_ro_violations, 1U, __ATOMIC_RELAXED);
        __atomic_fetch_add(&tb376fc_pwr_firewall_blocks, 1U, __ATOMIC_RELAXED);
        return TB376FC_PWR_ERR_FORBIDDEN_WRITE;
    }

    // Layer 2: Pure Read-Only GET opcodes are always allowed
    if (TB376FC_PWR_IS_RO_GET_OP(opcode)) {
        return TB376FC_PWR_OK;
    }

    // Layer 3: Strictly bounded opt-in SET allowlist (ONLY when tb376fc-chg-ctrl=1)
    if (opcode == TB376FC_PWR_OP_BC_BATT_STATUS_SET ||
        opcode == TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT ||
        opcode == TB376FC_PWR_OP_TN_OEM_STATUS_SET) {
        if (!policy || !policy->chgCtrlEnabled) {
            __atomic_fetch_add(&tb376fc_pwr_ro_violations, 1U, __ATOMIC_RELAXED);
            __atomic_fetch_add(&tb376fc_pwr_firewall_blocks, 1U, __ATOMIC_RELAXED);
            return TB376FC_PWR_ERR_FORBIDDEN_WRITE;
        }
        if (opcode == TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT) {
            // 0x0048: propertyId = target_soc (end_thr in [55..100]), value = delta_soc (in [5..50])
            if (propertyId >= TB376FC_PWR_CHG_END_THR_MIN &&
                propertyId <= TB376FC_PWR_CHG_END_THR_MAX &&
                value >= TB376FC_PWR_CHG_THR_MIN_DELTA &&
                value <= TB376FC_PWR_CHG_THR_MAX_DELTA) {
                return TB376FC_PWR_OK;
            }
            __atomic_fetch_add(&tb376fc_pwr_ro_violations, 1U, __ATOMIC_RELAXED);
            __atomic_fetch_add(&tb376fc_pwr_firewall_blocks, 1U, __ATOMIC_RELAXED);
            return TB376FC_PWR_ERR_FORBIDDEN_WRITE;
        }
        if (opcode == TB376FC_PWR_OP_TN_OEM_STATUS_SET) {
            if (propertyId == TB376FC_PWR_TN_OEM_MONITOR_CMD && (value == 0U || value == 1U)) {
                return TB376FC_PWR_OK;
            }
            __atomic_fetch_add(&tb376fc_pwr_ro_violations, 1U, __ATOMIC_RELAXED);
            __atomic_fetch_add(&tb376fc_pwr_firewall_blocks, 1U, __ATOMIC_RELAXED);
            return TB376FC_PWR_ERR_FORBIDDEN_WRITE;
        }
        // opcode == TB376FC_PWR_OP_BC_BATT_STATUS_SET (only props 10 LIM and 24 EN)
        switch (propertyId) {
            case TB376FC_PWR_BC_BATT_CHG_CTRL_LIM: {
                const uint32_t effMax = (policy->adspLimMaxUa > 0U && policy->adspLimMaxUa < TB376FC_PWR_THERM_FCC_MAX_UA)
                                            ? policy->adspLimMaxUa
                                            : TB376FC_PWR_THERM_FCC_MAX_UA;
                if (value >= TB376FC_PWR_THERM_FCC_MIN_UA &&
                    value <= effMax &&
                    ((value - TB376FC_PWR_THERM_FCC_MIN_UA) % TB376FC_PWR_THERM_FCC_STEP_UA) == 0U) {
                    return TB376FC_PWR_OK;
                }
                break;
            }
            case TB376FC_PWR_BC_BATT_CHG_CTRL_EN:
                if (value == 0U || value == 1U) {
                    return TB376FC_PWR_OK;
                }
                break;
            default:
                break;
        }
        __atomic_fetch_add(&tb376fc_pwr_ro_violations, 1U, __ATOMIC_RELAXED);
        __atomic_fetch_add(&tb376fc_pwr_firewall_blocks, 1U, __ATOMIC_RELAXED);
        return TB376FC_PWR_ERR_FORBIDDEN_WRITE;
    }

    // Layer 4: Default-deny any unknown/unrecognized TX opcode
    __atomic_fetch_add(&tb376fc_pwr_ro_violations, 1U, __ATOMIC_RELAXED);
    __atomic_fetch_add(&tb376fc_pwr_firewall_blocks, 1U, __ATOMIC_RELAXED);
    return TB376FC_PWR_ERR_FORBIDDEN_WRITE;
}

extern "C" int tb376fc_pwr_firewall_validate_packet(
    const Tb376fcPwrFirewallPolicy *policy,
    const void *pkt,
    size_t pktBytes) {
    if (!pkt || pktBytes < TB376FC_PWR_GLINK_HDR_BYTES) {
        return TB376FC_PWR_ERR_PROTO;
    }
    const uint8_t *raw = static_cast<const uint8_t *>(pkt);
    const uint32_t owner = readLe32(raw + 0U);
    const uint32_t msgType = readLe32(raw + 4U);
    const uint32_t opcode = readLe32(raw + 8U);
    if (owner != TB376FC_PWR_GLINK_OWNER_BATTMGR || msgType != TB376FC_PWR_GLINK_TYPE_REQ_RESP) {
        return TB376FC_PWR_ERR_PROTO;
    }
    if (opcode == TB376FC_PWR_OP_BC_SHIP_MODE || opcode == TB376FC_PWR_OP_USB_SET_ICL) {
        return tb376fc_pwr_firewall_validate_tx(policy, opcode, 0U, 0U);
    }
    if (opcode == TB376FC_PWR_OP_BATTMGR_BAT_INFO || opcode == TB376FC_PWR_OP_BATTMGR_BAT_STATUS) {
        if (pktBytes < 16U) {
            return TB376FC_PWR_ERR_PROTO;
        }
        return tb376fc_pwr_firewall_validate_tx(policy, opcode, 0U, 0U);
    }
    if (pktBytes < 24U) {
        if (TB376FC_PWR_IS_HARD_FORBIDDEN_TX(opcode, 0U)) {
            return tb376fc_pwr_firewall_validate_tx(policy, opcode, 0U, 0U);
        }
        return TB376FC_PWR_ERR_PROTO;
    }
    const uint32_t propId = readLe32(raw + 16U);
    const uint32_t value = readLe32(raw + 20U);
    return tb376fc_pwr_firewall_validate_tx(policy, opcode, propId, value);
}

extern "C" int tb376fc_pwr_battmgr_build_set_guarded(
    const Tb376fcPwrFirewallPolicy *policy,
    uint32_t opcode,
    uint32_t batteryOrPortId,
    uint32_t propertyId,
    uint32_t value,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outBytes) {
    if (!outBuf || !outBytes) {
        return TB376FC_PWR_ERR_ARG;
    }
    *outBytes = 0U;
    if (opcode != TB376FC_PWR_OP_BC_BATT_STATUS_SET &&
        opcode != TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT &&
        opcode != TB376FC_PWR_OP_TN_OEM_STATUS_SET) {
        __atomic_fetch_add(&tb376fc_pwr_ro_violations, 1U, __ATOMIC_RELAXED);
        __atomic_fetch_add(&tb376fc_pwr_firewall_blocks, 1U, __ATOMIC_RELAXED);
        return TB376FC_PWR_ERR_FORBIDDEN_WRITE;
    }
    const int fwRc = tb376fc_pwr_firewall_validate_tx(policy, opcode, propertyId, value);
    if (fwRc != TB376FC_PWR_OK) {
        return fwRc;
    }
    if (outCap < 24U) {
        return TB376FC_PWR_ERR_NO_SPACE;
    }
    writeLe32(outBuf + 0U, TB376FC_PWR_GLINK_OWNER_BATTMGR);
    writeLe32(outBuf + 4U, TB376FC_PWR_GLINK_TYPE_REQ_RESP);
    writeLe32(outBuf + 8U, opcode);
    writeLe32(outBuf + 12U, batteryOrPortId);
    writeLe32(outBuf + 16U, propertyId);
    writeLe32(outBuf + 20U, value);
    const int pktRc = tb376fc_pwr_firewall_validate_packet(policy, outBuf, 24U);
    if (pktRc != TB376FC_PWR_OK) {
        zeroBytes(outBuf, 24U);
        return pktRc;
    }
    *outBytes = 24U;
    return TB376FC_PWR_OK;
}

extern "C" uint32_t tb376fc_pwr_thermal_limit_ua_for_temp(int32_t maxTempDeciDegC, uint32_t adspLimMaxUa) {
    uint32_t effMax = (adspLimMaxUa > 0U && adspLimMaxUa < TB376FC_PWR_THERM_FCC_MAX_UA)
                          ? adspLimMaxUa
                          : TB376FC_PWR_THERM_FCC_MAX_UA;
    // Snap down to 500 mA thermal-mitigation step and floor at 1 A
    effMax = (effMax / TB376FC_PWR_THERM_FCC_STEP_UA) * TB376FC_PWR_THERM_FCC_STEP_UA;
    if (effMax < TB376FC_PWR_THERM_FCC_MIN_UA) {
        effMax = TB376FC_PWR_THERM_FCC_MIN_UA;
    }

    uint32_t targetUa = effMax;
    if (maxTempDeciDegC >= 480) {
        targetUa = UINT32_C(1000000); // >= 48.0 C -> 1 A
    } else if (maxTempDeciDegC >= 450) {
        targetUa = UINT32_C(2000000); // >= 45.0 C -> 2 A
    } else if (maxTempDeciDegC >= 420) {
        targetUa = UINT32_C(3000000); // >= 42.0 C -> 3 A
    } else if (maxTempDeciDegC >= 390) {
        targetUa = UINT32_C(5000000); // >= 39.0 C -> 5 A
    }
    return (targetUa < effMax) ? targetUa : effMax;
}

extern "C" void tb376fc_pwr_poll_policy_init(
    Tb376fcPwrPollPolicyState *st,
    uint32_t basePollMs,
    bool standbyLogEnabled) {
    if (!st) {
        return;
    }
    zeroBytes(st, sizeof(*st));
    const uint32_t effBase =
        (basePollMs >= TB376FC_PWR_POLL_MIN_MS && basePollMs <= TB376FC_PWR_POLL_MAX_MS)
            ? basePollMs
            : TB376FC_PWR_POLL_DEFAULT_MS;
    st->basePollMs = effBase;
    st->standbyLogEnabled = standbyLogEnabled;
    st->lastIntervalMs = effBase;
}

extern "C" bool tb376fc_pwr_poll_policy_set_s2idle(
    Tb376fcPwrPollPolicyState *st,
    bool s2idleSleep) {
    if (!st) {
        return false;
    }
    if (st->s2idleSleep == s2idleSleep) {
        return false;
    }
    st->s2idleSleep = s2idleSleep;
    if (!s2idleSleep) {
        // SLEEP -> AWAKE: instant wake & reset back to normal awake cadence
        st->usbEdgePending = false;
        st->lastIntervalMs = st->basePollMs;
        st->wakeResetCount++;
    }
    return true;
}

extern "C" bool tb376fc_pwr_poll_policy_note_usb(
    Tb376fcPwrPollPolicyState *st,
    bool usbOnline) {
    if (!st) {
        return false;
    }
    if (!st->hasUsbSample) {
        st->usbOnline = usbOnline;
        st->hasUsbSample = true;
        return false;
    }
    if (st->usbOnline != usbOnline) {
        // USB plug or unplug edge: instant wake & reset to normal cadence
        st->usbOnline = usbOnline;
        st->usbEdgePending = true;
        st->lastIntervalMs = st->basePollMs;
        st->wakeResetCount++;
        return true;
    }
    return false;
}

extern "C" void tb376fc_pwr_poll_policy_note_usb_edge(
    Tb376fcPwrPollPolicyState *st) {
    if (!st) {
        return;
    }
    st->usbEdgePending = true;
    st->lastIntervalMs = st->basePollMs;
    st->wakeResetCount++;
}

extern "C" uint32_t tb376fc_pwr_poll_policy_next_interval_ms(
    Tb376fcPwrPollPolicyState *st) {
    if (!st) {
        return TB376FC_PWR_POLL_DEFAULT_MS;
    }
    const uint32_t base =
        (st->basePollMs >= TB376FC_PWR_POLL_MIN_MS && st->basePollMs <= TB376FC_PWR_POLL_MAX_MS)
            ? st->basePollMs
            : TB376FC_PWR_POLL_DEFAULT_MS;
    if (!st->s2idleSleep) {
        st->usbEdgePending = false;
        st->lastIntervalMs = base;
        return base;
    }
    if (st->usbEdgePending) {
        // Post-USB-edge confirmation runs at normal cadence before re-entering sleep backoff
        st->usbEdgePending = false;
        st->lastIntervalMs = base;
        return base;
    }
    if (st->standbyLogEnabled) {
        // PWR1 standby ring telemetry active: keep 5000 ms sleep cadence
        const uint32_t ms = (base > TB376FC_PWR_POLL_SLEEP_LOG_MS) ? base : TB376FC_PWR_POLL_SLEEP_LOG_MS;
        st->lastIntervalMs = ms;
        return ms;
    }
    if (!st->usbOnline) {
        // Unplugged S2Idle with standby-log=0: back off GLINK polling to >= 15000 ms
        // (exact 2x margin under BATTMGR_STALE_MS=30s; instant wake on screen-on / USB edge)
        const uint32_t ms = (base > TB376FC_PWR_POLL_SLEEP_UNPLUGGED_MS)
                                ? base
                                : TB376FC_PWR_POLL_SLEEP_UNPLUGGED_MS;
        st->lastIntervalMs = ms;
        st->backoffCount++;
        return ms;
    }
    // Plugged-in S2Idle with standby-log=0: back off to >= 5000 ms (0.2 Hz, matching
    // standby-log=1; instant wake via notifyUsbEdgeWake() / wakePollThread() on unplug or wake)
    const uint32_t ms = (base > TB376FC_PWR_POLL_SLEEP_PLUGGED_MS)
                            ? base
                            : TB376FC_PWR_POLL_SLEEP_PLUGGED_MS;
    st->lastIntervalMs = ms;
    st->backoffCount++;
    return ms;
}

extern "C" void tb376fc_pwr_chg_ctrl_init_ro(Tb376fcPwrChgCtrlState *ctrl) {
    if (!ctrl) {
        return;
    }
    zeroBytes(ctrl, sizeof(*ctrl));
    ctrl->cfg.enabled = false;
    ctrl->cfg.limit80Enabled = false;
    ctrl->cfg.limitStartThr = TB376FC_PWR_CHG_LIMIT_DEFAULT_START;
    ctrl->cfg.limitEndThr = TB376FC_PWR_CHG_LIMIT_DEFAULT_END;
}

extern "C" int tb376fc_pwr_chg_ctrl_configure(
    Tb376fcPwrChgCtrlState *ctrl,
    bool enabled,
    uint32_t limitEndPct) {
    if (!ctrl) {
        return TB376FC_PWR_ERR_ARG;
    }
    if (!enabled) {
        ctrl->cfg.enabled = false;
        ctrl->cfg.limit80Enabled = false;
        return TB376FC_PWR_OK;
    }
    if (limitEndPct == 0U) {
        ctrl->cfg.enabled = true;
        ctrl->cfg.limit80Enabled = true;
        ctrl->cfg.limitStartThr = TB376FC_PWR_CHG_LIMIT_DEFAULT_START;
        ctrl->cfg.limitEndThr = TB376FC_PWR_CHG_LIMIT_DEFAULT_END;
        return TB376FC_PWR_OK;
    }
    if (limitEndPct == TB376FC_PWR_CHG_END_THR_MAX) {
        ctrl->cfg.enabled = true;
        ctrl->cfg.limit80Enabled = false;
        ctrl->cfg.limitStartThr = TB376FC_PWR_CHG_START_THR_MAX;
        ctrl->cfg.limitEndThr = TB376FC_PWR_CHG_END_THR_MAX;
        return TB376FC_PWR_OK;
    }
    if (limitEndPct >= TB376FC_PWR_CHG_END_THR_MIN && limitEndPct < TB376FC_PWR_CHG_END_THR_MAX) {
        ctrl->cfg.enabled = true;
        ctrl->cfg.limit80Enabled = true;
        ctrl->cfg.limitEndThr = limitEndPct;
        ctrl->cfg.limitStartThr = limitEndPct - TB376FC_PWR_CHG_THR_MIN_HYST;
        return TB376FC_PWR_OK;
    }
    // Fail-closed on invalid threshold request
    ctrl->cfg.enabled = false;
    ctrl->cfg.limit80Enabled = false;
    return TB376FC_PWR_ERR_ARG;
}

extern "C" void tb376fc_pwr_chg_ctrl_reset_applied(Tb376fcPwrChgCtrlState *ctrl) {
    if (!ctrl) {
        return;
    }
    ctrl->hasAppliedFcc = false;
    ctrl->lastAppliedFccUa = 0U;
    ctrl->lastAppliedTempDeciC = 0;
    ctrl->hasAppliedLimit = false;
    ctrl->appliedStartThr = 0U;
    ctrl->appliedEndThr = 0U;
    ctrl->appliedLimitEn = 0U;
    ctrl->hasAppliedMonitor = false;
    ctrl->appliedMonitorCmd = 0U;
}

extern "C" bool tb376fc_pwr_chg_ctrl_is_vote_applied(
    const Tb376fcPwrChgCtrlState *ctrl,
    uint32_t opcode,
    uint32_t propertyId,
    uint32_t value) {
    if (!ctrl) {
        return false;
    }
    if (opcode == TB376FC_PWR_OP_BC_BATT_STATUS_SET) {
        if (propertyId == TB376FC_PWR_BC_BATT_CHG_CTRL_LIM) {
            return ctrl->hasAppliedFcc && (ctrl->lastAppliedFccUa == value);
        }
        if (propertyId == TB376FC_PWR_BC_BATT_CHG_CTRL_EN) {
            if (!ctrl->hasAppliedLimit || ctrl->appliedLimitEn != value) {
                return false;
            }
            if (value == 0U) {
                return true;
            }
            return (ctrl->appliedStartThr == ctrl->cfg.limitStartThr) &&
                   (ctrl->appliedEndThr == ctrl->cfg.limitEndThr);
        }
        return false;
    }
    if (opcode == TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT) {
        if (!ctrl->hasAppliedLimit || ctrl->appliedLimitEn != 1U) {
            return false;
        }
        if (ctrl->appliedEndThr != propertyId || ctrl->appliedEndThr < ctrl->appliedStartThr) {
            return false;
        }
        return (ctrl->appliedEndThr - ctrl->appliedStartThr) == value;
    }
    if (opcode == TB376FC_PWR_OP_TN_OEM_STATUS_SET &&
        propertyId == TB376FC_PWR_TN_OEM_MONITOR_CMD) {
        return ctrl->hasAppliedMonitor && (ctrl->appliedMonitorCmd == value);
    }
    return false;
}

extern "C" uint32_t tb376fc_pwr_chg_ctrl_plan_steps(
    const Tb376fcPwrChgCtrlState *ctrl,
    const Tb376fcPwrFirewallPolicy *policy,
    const Tb376fcPwrBattmgrState *battmgr,
    const Tb376fcPwrTsensSample *tsens,
    bool parked,
    Tb376fcPwrChgCtrlStep *outSteps,
    uint32_t maxSteps) {
    // Structural compile-time check on every Phase 2 allowlisted TX target
    TB376FC_PWR_STATIC_CHECK_TX(TB376FC_PWR_OP_BC_BATT_STATUS_SET, TB376FC_PWR_BC_BATT_CHG_CTRL_LIM);
    TB376FC_PWR_STATIC_CHECK_TX(TB376FC_PWR_OP_BC_BATT_STATUS_SET, TB376FC_PWR_BC_BATT_CHG_CTRL_EN);
    TB376FC_PWR_STATIC_CHECK_TX(TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT, TB376FC_PWR_CHG_LIMIT_DEFAULT_END);
    TB376FC_PWR_STATIC_CHECK_TX(TB376FC_PWR_OP_TN_OEM_STATUS_SET, TB376FC_PWR_TN_OEM_MONITOR_CMD);

    // Hard zero-TX guarantee when tb376fc-chg-ctrl=0 (default RO mode) or GLINK offline
    if (!ctrl || !ctrl->cfg.enabled || !policy || !policy->chgCtrlEnabled ||
        !battmgr || !battmgr->online || !battmgr->valid || !outSteps || maxSteps == 0U) {
        return 0U;
    }

    uint32_t n = 0U;
    auto pushStep = [&](uint32_t op, uint32_t prop, uint32_t val) {
        if (n < maxSteps) {
            outSteps[n].opcode = op;
            outSteps[n].propertyId = prop;
            outSteps[n].value = val;
            n++;
        }
    };

    // 1. Bounded 80% (or configured 55..99%) charge limit: stock qti_battery_charger.ko enables
    //    prop 24 (CHG_CTRL_EN=1) then sends 24B opcode 0x0048 {hdr, 0, end_thr, end_thr - start_thr}.
    const uint32_t wantEn = ctrl->cfg.limit80Enabled ? 1U : 0U;
    const uint32_t wantStart = ctrl->cfg.limitStartThr;
    const uint32_t wantEnd = ctrl->cfg.limitEndThr;
    const bool limitNeedsApply =
        !ctrl->hasAppliedLimit ||
        (ctrl->appliedLimitEn != wantEn) ||
        (wantEn != 0U && (ctrl->appliedStartThr != wantStart || ctrl->appliedEndThr != wantEnd));
    if (limitNeedsApply) {
        if (wantEn == 0U) {
            pushStep(TB376FC_PWR_OP_BC_BATT_STATUS_SET, TB376FC_PWR_BC_BATT_CHG_CTRL_EN, 0U);
        } else {
            const uint32_t deltaSoc = (wantEnd > wantStart) ? (wantEnd - wantStart) : TB376FC_PWR_CHG_THR_MIN_DELTA;
            pushStep(TB376FC_PWR_OP_BC_BATT_STATUS_SET, TB376FC_PWR_BC_BATT_CHG_CTRL_EN, 1U);
            pushStep(TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT, wantEnd, deltaSoc);
        }
    }

    // 2. Bounded monotonic thermal FCC mitigation via 0x0031 prop 10 (only after ADSP LIM_MAX readback)
    const bool hasBattTemp = battmgr->hasTemp;
    const bool hasTsensTemp = (tsens != nullptr) && tsens->valid;
    if (battmgr->chgCtrlLimMaxUa >= TB376FC_PWR_THERM_FCC_MIN_UA && (hasBattTemp || hasTsensTemp)) {
        int32_t maxTempDeciC = 0;
        if (hasBattTemp && hasTsensTemp) {
            maxTempDeciC = (battmgr->tempDeciDegC >= tsens->maxDeciDegC) ? battmgr->tempDeciDegC : tsens->maxDeciDegC;
        } else if (hasBattTemp) {
            maxTempDeciC = battmgr->tempDeciDegC;
        } else {
            maxTempDeciC = tsens->maxDeciDegC;
        }
        const uint32_t targetUa = tb376fc_pwr_thermal_limit_ua_for_temp(maxTempDeciC, battmgr->chgCtrlLimMaxUa);
        bool emitFcc = false;
        if (!ctrl->hasAppliedFcc || targetUa < ctrl->lastAppliedFccUa) {
            emitFcc = true; // Initial apply or immediate thermal throttle down
        } else if (targetUa > ctrl->lastAppliedFccUa) {
            // Relax upward only after 2.0 C cooling hysteresis below threshold (overflow-safe)
            const int32_t hystTempDeciC =
                (maxTempDeciC > (INT32_MAX - TB376FC_PWR_THERM_COOL_HYST_DECI_C))
                    ? INT32_MAX
                    : static_cast<int32_t>(static_cast<uint32_t>(maxTempDeciC) +
                                           static_cast<uint32_t>(TB376FC_PWR_THERM_COOL_HYST_DECI_C));
            const uint32_t hystUa = tb376fc_pwr_thermal_limit_ua_for_temp(
                hystTempDeciC, battmgr->chgCtrlLimMaxUa);
            if (hystUa >= targetUa) {
                emitFcc = true;
            }
        }
        if (emitFcc) {
            pushStep(TB376FC_PWR_OP_BC_BATT_STATUS_SET, TB376FC_PWR_BC_BATT_CHG_CTRL_LIM, targetUa);
        }
    }

    // 3. Bounded OEM monitor command via 0x0061 prop 11 (0=suspend, 1=resume) strictly on edge
    const uint32_t wantMon = parked ? 0U : 1U;
    if (!ctrl->hasAppliedMonitor || ctrl->appliedMonitorCmd != wantMon) {
        pushStep(TB376FC_PWR_OP_TN_OEM_STATUS_SET, TB376FC_PWR_TN_OEM_MONITOR_CMD, wantMon);
    }

    return n;
}

extern "C" int tb376fc_pwr_chg_ctrl_send_one(
    const Tb376fcPwrFirewallPolicy *policy,
    uint32_t opcode,
    uint32_t propertyId,
    uint32_t value,
    Tb376fcPwrGlinkSendFn sendFn,
    void *sendCtx) {
    if (!policy || !sendFn) {
        return TB376FC_PWR_ERR_ARG;
    }
    uint8_t pkt[24];
    uint32_t pktLen = 0U;
    const int brc = tb376fc_pwr_battmgr_build_set_guarded(
        policy, opcode, 0U, propertyId, value, pkt, sizeof(pkt), &pktLen);
    if (brc != TB376FC_PWR_OK) {
        return brc;
    }
    return (sendFn(sendCtx, pkt, pktLen) == 0) ? TB376FC_PWR_OK : TB376FC_PWR_ERR_IO;
}

extern "C" int tb376fc_pwr_chg_ctrl_execute(
    Tb376fcPwrChgCtrlState *ctrl,
    Tb376fcPwrFirewallPolicy *policy,
    const Tb376fcPwrBattmgrState *battmgr,
    const Tb376fcPwrTsensSample *tsens,
    bool parked,
    Tb376fcPwrGlinkSendFn sendFn,
    void *sendCtx,
    uint32_t *outSentCount) {
    if (outSentCount) {
        *outSentCount = 0U;
    }
    if (!ctrl || !policy) {
        return TB376FC_PWR_ERR_ARG;
    }
    // Hard zero-TX guarantee when tb376fc-chg-ctrl=0 (default RO mode)
    if (!ctrl->cfg.enabled || !policy->chgCtrlEnabled) {
        return TB376FC_PWR_OK;
    }
    if (!battmgr || !sendFn) {
        return TB376FC_PWR_ERR_ARG;
    }

    // Sync upper bound & initial threshold window from ADSP telemetry before validating
    if (battmgr->chgCtrlLimMaxUa > 0U) {
        policy->adspLimMaxUa = battmgr->chgCtrlLimMaxUa;
    }
    if (!ctrl->hasAppliedLimit) {
        if (policy->currentStartThr == 0U &&
            battmgr->chgCtrlStartThr >= TB376FC_PWR_CHG_START_THR_MIN &&
            battmgr->chgCtrlStartThr <= TB376FC_PWR_CHG_START_THR_MAX) {
            policy->currentStartThr = battmgr->chgCtrlStartThr;
        }
        if (policy->currentEndThr == 0U &&
            battmgr->chgCtrlEndThr >= TB376FC_PWR_CHG_END_THR_MIN &&
            battmgr->chgCtrlEndThr <= TB376FC_PWR_CHG_END_THR_MAX) {
            policy->currentEndThr = battmgr->chgCtrlEndThr;
        }
    }

    // Track deduplicated (fcc, lim, mon) GLINK votes when battmgr is online & valid
    if (battmgr->online && battmgr->valid) {
        const uint32_t wantEn = ctrl->cfg.limit80Enabled ? 1U : 0U;
        if (ctrl->hasAppliedLimit &&
            (ctrl->appliedLimitEn == wantEn) &&
            (wantEn == 0U ||
             (ctrl->appliedStartThr == ctrl->cfg.limitStartThr &&
              ctrl->appliedEndThr == ctrl->cfg.limitEndThr))) {
            ctrl->txDedupCount++;
        }
        const bool hasBattTemp = battmgr->hasTemp;
        const bool hasTsensTemp = (tsens != nullptr) && tsens->valid;
        if (ctrl->hasAppliedFcc &&
            battmgr->chgCtrlLimMaxUa >= TB376FC_PWR_THERM_FCC_MIN_UA &&
            (hasBattTemp || hasTsensTemp)) {
            int32_t maxTempDeciC = 0;
            if (hasBattTemp && hasTsensTemp) {
                maxTempDeciC = (battmgr->tempDeciDegC >= tsens->maxDeciDegC) ? battmgr->tempDeciDegC : tsens->maxDeciDegC;
            } else if (hasBattTemp) {
                maxTempDeciC = battmgr->tempDeciDegC;
            } else {
                maxTempDeciC = tsens->maxDeciDegC;
            }
            const uint32_t targetUa = tb376fc_pwr_thermal_limit_ua_for_temp(maxTempDeciC, battmgr->chgCtrlLimMaxUa);
            if (targetUa == ctrl->lastAppliedFccUa) {
                ctrl->txDedupCount++;
            }
        }
        const uint32_t wantMon = parked ? 0U : 1U;
        if (ctrl->hasAppliedMonitor && ctrl->appliedMonitorCmd == wantMon) {
            ctrl->txDedupCount++;
        }
    }

    Tb376fcPwrChgCtrlStep steps[TB376FC_PWR_CHG_CTRL_MAX_STEPS];
    const uint32_t count = tb376fc_pwr_chg_ctrl_plan_steps(
        ctrl, policy, battmgr, tsens, parked, steps, TB376FC_PWR_CHG_CTRL_MAX_STEPS);
    if (count == 0U) {
        return TB376FC_PWR_OK;
    }

    uint32_t sent = 0U;
    bool sawLimitStep = false;
    bool limitAllOk = true;
    int firstErr = TB376FC_PWR_OK;
    for (uint32_t i = 0U; i < count; ++i) {
        const Tb376fcPwrChgCtrlStep &st = steps[i];
        if (tb376fc_pwr_chg_ctrl_is_vote_applied(ctrl, st.opcode, st.propertyId, st.value)) {
            ctrl->txDedupCount++;
            continue;
        }
        const bool isLimitStep =
            ((st.opcode == TB376FC_PWR_OP_BC_BATT_STATUS_SET) &&
             (st.propertyId == TB376FC_PWR_BC_BATT_CHG_CTRL_EN)) ||
            (st.opcode == TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT);
        if (isLimitStep) {
            sawLimitStep = true;
        }
        const int rc = tb376fc_pwr_chg_ctrl_send_one(policy, st.opcode, st.propertyId, st.value, sendFn, sendCtx);
        if (rc == TB376FC_PWR_OK) {
            sent++;
            ctrl->txSentCount++;
            if (st.opcode == TB376FC_PWR_OP_BC_BATT_STATUS_SET) {
                switch (st.propertyId) {
                    case TB376FC_PWR_BC_BATT_CHG_CTRL_LIM:
                        ctrl->hasAppliedFcc = true;
                        ctrl->lastAppliedFccUa = st.value;
                        if (battmgr->hasTemp && tsens && tsens->valid) {
                            ctrl->lastAppliedTempDeciC =
                                (battmgr->tempDeciDegC >= tsens->maxDeciDegC) ? battmgr->tempDeciDegC : tsens->maxDeciDegC;
                        } else if (battmgr->hasTemp) {
                            ctrl->lastAppliedTempDeciC = battmgr->tempDeciDegC;
                        } else if (tsens && tsens->valid) {
                            ctrl->lastAppliedTempDeciC = tsens->maxDeciDegC;
                        }
                        break;
                    case TB376FC_PWR_BC_BATT_CHG_CTRL_EN:
                        ctrl->appliedLimitEn = st.value;
                        break;
                    default:
                        break;
                }
            } else if (st.opcode == TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT) {
                policy->currentEndThr = st.propertyId;
                policy->currentStartThr = (st.propertyId >= st.value) ? (st.propertyId - st.value) : 0U;
                ctrl->appliedEndThr = policy->currentEndThr;
                ctrl->appliedStartThr = policy->currentStartThr;
            } else if (st.opcode == TB376FC_PWR_OP_TN_OEM_STATUS_SET &&
                       st.propertyId == TB376FC_PWR_TN_OEM_MONITOR_CMD) {
                ctrl->hasAppliedMonitor = true;
                ctrl->appliedMonitorCmd = st.value;
            }
        } else {
            if (rc == TB376FC_PWR_ERR_FORBIDDEN_WRITE) {
                ctrl->txRejectedCount++;
            } else {
                ctrl->txErrorCount++;
            }
            if (isLimitStep) {
                limitAllOk = false;
            }
            if (firstErr == TB376FC_PWR_OK) {
                firstErr = rc;
            }
        }
    }
    if (sawLimitStep) {
        ctrl->hasAppliedLimit = limitAllOk;
    }
    if (outSentCount) {
        *outSentCount = sent;
    }
    return firstErr;
}

extern "C" void tb376fc_pwr_battmgr_init(Tb376fcPwrBattmgrState *state) {
    if (!state) {
        return;
    }
    zeroBytes(state, sizeof(*state));
    state->chargeFullDesignUah = TB376FC_PWR_PACK_DESIGN_UAH;
    state->chargeFullUah = TB376FC_PWR_PACK_FULL_UAH;
    state->voltageMaxUv = TB376FC_PWR_PACK_MAX_UV;
    state->timeToFullMin = TB376FC_PWR_TIME_UNKNOWN_MIN;
    state->timeToEmptyMin = TB376FC_PWR_TIME_UNKNOWN_MIN;
}

extern "C" bool tb376fc_pwr_battmgr_is_boot_sentinel(
    const Tb376fcPwrBattmgrState *battmgr,
    const Tb376fcPwrSpmiSample *spmi) {
    if (!battmgr || !battmgr->hasVoltage) {
        return false;
    }
    // ADSP qbg_first_calc uninitialized struct sentinel:
    // soc=50%, vbat=3200 mV, ibat=+3000 mA, temp=25.00 C before first QBG FIFO tick.
    if (battmgr->voltageNowUv <= TB376FC_PWR_ADSP_SENTINEL_VBAT_MAX_UV &&
        battmgr->hasCurrent &&
        battmgr->currentNowUa >= TB376FC_PWR_ADSP_SENTINEL_IBAT_MIN_UA) {
        return true;
    }
    if (battmgr->hasCapacity &&
        battmgr->capacityPercent == TB376FC_PWR_ADSP_SENTINEL_SOC_PCT &&
        battmgr->voltageNowUv == TB376FC_PWR_ADSP_SENTINEL_VBAT_EXACT_UV) {
        return true;
    }
    // Cross-check against live hardware SPMI VBAT: reject <=3250mV dummy ADSP reading when pack is >=3500mV!
    if (spmi && spmi->vbatValid &&
        spmi->vbatUv >= 3500000U &&
        battmgr->voltageNowUv <= 3250000U) {
        return true;
    }
    return false;
}

extern "C" bool tb376fc_pwr_battmgr_notify_needs_refresh(uint32_t notifyCode) {
    return (notifyCode == TB376FC_PWR_NOTIFY_BATT) ||
           (notifyCode == TB376FC_PWR_NOTIFY_USB_PLUGIN) ||
           (notifyCode == TB376FC_PWR_NOTIFY_TN_OEM) ||
           (notifyCode == TB376FC_PWR_NOTIFY_GENERIC);
}

extern "C" int tb376fc_pwr_battmgr_build_query(
    uint32_t opcode,
    uint32_t batteryOrPortId,
    uint32_t propertyId,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outBytes) {
    if (!outBuf || !outBytes) {
        return TB376FC_PWR_ERR_ARG;
    }
    *outBytes = 0U;
    // Strictly refuse all mutating/set/ship-mode opcodes (0 charger config writes!)
    if (opcode == TB376FC_PWR_OP_BC_BATT_STATUS_SET ||
        opcode == TB376FC_PWR_OP_BC_USB_STATUS_SET ||
        opcode == TB376FC_PWR_OP_BC_WLS_STATUS_SET ||
        opcode == TB376FC_PWR_OP_BC_SHIP_MODE ||
        opcode == TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT ||
        opcode == TB376FC_PWR_OP_USB_SET_ICL ||
        opcode == TB376FC_PWR_OP_TN_OEM_STATUS_SET) {
        __atomic_fetch_add(&tb376fc_pwr_ro_violations, 1U, __ATOMIC_RELAXED);
        __atomic_fetch_add(&tb376fc_pwr_firewall_blocks, 1U, __ATOMIC_RELAXED);
        return TB376FC_PWR_ERR_READONLY_VIOLATION;
    }
    if (opcode == TB376FC_PWR_OP_BATTMGR_BAT_INFO || opcode == TB376FC_PWR_OP_BATTMGR_BAT_STATUS) {
        if (outCap < 16U) {
            return TB376FC_PWR_ERR_NO_SPACE;
        }
        writeLe32(outBuf + 0U, TB376FC_PWR_GLINK_OWNER_BATTMGR);
        writeLe32(outBuf + 4U, TB376FC_PWR_GLINK_TYPE_REQ_RESP);
        writeLe32(outBuf + 8U, opcode);
        writeLe32(outBuf + 12U, batteryOrPortId);
        *outBytes = 16U;
        return TB376FC_PWR_OK;
    }
    if (opcode == TB376FC_PWR_OP_BC_BATT_STATUS_GET ||
        opcode == TB376FC_PWR_OP_BC_USB_STATUS_GET ||
        opcode == TB376FC_PWR_OP_BC_WLS_STATUS_GET ||
        opcode == TB376FC_PWR_OP_TN_OEM_STATUS_GET) {
        if (outCap < 24U) {
            return TB376FC_PWR_ERR_NO_SPACE;
        }
        writeLe32(outBuf + 0U, TB376FC_PWR_GLINK_OWNER_BATTMGR);
        writeLe32(outBuf + 4U, TB376FC_PWR_GLINK_TYPE_REQ_RESP);
        writeLe32(outBuf + 8U, opcode);
        writeLe32(outBuf + 12U, batteryOrPortId);
        writeLe32(outBuf + 16U, propertyId);
        writeLe32(outBuf + 20U, 0U);
        *outBytes = 24U;
        return TB376FC_PWR_OK;
    }
    return TB376FC_PWR_ERR_PROTO;
}

extern "C" int tb376fc_pwr_battmgr_decode_packet(
    Tb376fcPwrBattmgrState *state,
    const void *pkt,
    size_t pktBytes) {
    if (!state || !pkt) {
        return TB376FC_PWR_ERR_ARG;
    }
    if (pktBytes < TB376FC_PWR_GLINK_HDR_BYTES) {
        state->rxErrorCount++;
        return TB376FC_PWR_ERR_PROTO;
    }
    const uint8_t *raw = static_cast<const uint8_t *>(pkt);
    const uint32_t owner = readLe32(raw + 0U);
    const uint32_t msgType = readLe32(raw + 4U);
    const uint32_t opcode = readLe32(raw + 8U);
    if (owner != TB376FC_PWR_GLINK_OWNER_BATTMGR ||
        (msgType != TB376FC_PWR_GLINK_TYPE_REQ_RESP && msgType != TB376FC_PWR_GLINK_TYPE_NOTIFY)) {
        state->rxErrorCount++;
        return TB376FC_PWR_ERR_PROTO;
    }

    // Notifications (0x0004 BATTMGR_NOTIFICATION, 0x0007 BC_NOTIFY_IND, 0x0080 BC_GENERIC_NOTIFY)
    if (opcode == TB376FC_PWR_OP_BATTMGR_NOTIFICATION ||
        opcode == TB376FC_PWR_OP_BC_NOTIFY_IND ||
        opcode == TB376FC_PWR_OP_BC_GENERIC_NOTIFY) {
        if (pktBytes < 16U) {
            state->rxErrorCount++;
            return TB376FC_PWR_ERR_PROTO;
        }
        state->lastNotifyCode = readLe32(raw + 12U);
        state->notifyCount++;
        state->online = true;
        state->rxPacketCount++;
        return TB376FC_PWR_OK;
    }

    // BATTMGR opcode 0x0001: charge state (hdr 12B + battery_state u32 + capacity_pct u32)
    if (opcode == TB376FC_PWR_OP_BATTMGR_CHG_STATE) {
        if (pktBytes < 20U) {
            state->rxErrorCount++;
            return TB376FC_PWR_ERR_PROTO;
        }
        const uint32_t bState = readLe32(raw + 12U);
        const uint32_t cap = readLe32(raw + 16U);
        state->chargeStatus = bState;
        state->capacityCentiPct = (cap > 100U && cap <= 10000U) ? cap : ((cap <= 100U) ? (cap * 100U) : 10000U);
        state->capacityPercent = (cap > 100U && cap <= 10000U) ? (cap / 100U) : ((cap <= 100U) ? cap : 100U);
        state->hasCapacity = true;
        state->batteryPresent = true;
        state->online = true;
        state->valid = true;
        state->rxPacketCount++;
        return TB376FC_PWR_OK;
    }

    // BATTMGR opcode 0x0009: BAT_INFO (hdr 12B + design_uah + full_uah + max_mv + cycle_count [+ model])
    if (opcode == TB376FC_PWR_OP_BATTMGR_BAT_INFO) {
        if (pktBytes < 28U) {
            state->rxErrorCount++;
            return TB376FC_PWR_ERR_PROTO;
        }
        const uint32_t designUah = readLe32(raw + 12U);
        const uint32_t fullUah = readLe32(raw + 16U);
        const uint32_t maxMv = readLe32(raw + 20U);
        const uint32_t cycles = readLe32(raw + 24U);
        if (designUah > 0U) state->chargeFullDesignUah = designUah;
        if (fullUah > 0U) state->chargeFullUah = fullUah;
        if (maxMv >= 3500U && maxMv <= 5000U) state->voltageMaxUv = maxMv * 1000U;
        state->cycleCount = cycles;
        state->batteryPresent = true;
        state->online = true;
        state->rxPacketCount++;
        return TB376FC_PWR_OK;
    }

    // BATTMGR opcode 0x000a: BAT_STATUS (40B: hdr + state_bits + cap + rate_ma + mv + pwr_state + src + temp)
    if (opcode == TB376FC_PWR_OP_BATTMGR_BAT_STATUS) {
        if (pktBytes < 40U) {
            state->rxErrorCount++;
            return TB376FC_PWR_ERR_PROTO;
        }
        const uint32_t stateBits = readLe32(raw + 12U); // bit0=discharging, bit1=charging
        const uint32_t cap = readLe32(raw + 16U);
        const int32_t rateMa = static_cast<int32_t>(readLe32(raw + 20U));
        const uint32_t voltMv = readLe32(raw + 24U);
        const uint32_t pwrState = readLe32(raw + 28U);  // bit0=ac_online
        const int32_t rawTemp = static_cast<int32_t>(readLe32(raw + 36U));

        if ((stateBits & 0x02U) != 0U) {
            state->chargeStatus = 1U;
        } else if ((stateBits & 0x01U) != 0U) {
            state->chargeStatus = 2U;
        } else {
            state->chargeStatus = (cap >= 100U && (pwrState & 0x01U) != 0U) ? 4U : 3U;
        }
        state->capacityCentiPct = (cap > 100U && cap <= 10000U) ? cap : ((cap <= 100U) ? (cap * 100U) : 10000U);
        state->capacityPercent = (cap > 100U && cap <= 10000U) ? (cap / 100U) : ((cap <= 100U) ? cap : 100U);
        state->hasCapacity = true;
        if (voltMv >= 2500U && voltMv <= 4650U) {
            state->voltageNowUv = voltMv * 1000U;
            state->hasVoltage = true;
        }
        uint32_t absRateMa = (rateMa < 0) ? (0U - static_cast<uint32_t>(rateMa)) : static_cast<uint32_t>(rateMa);
        if (absRateMa > 200000U) {
            absRateMa = 200000U;
        }
        const uint32_t absRateUa = absRateMa * 1000U;
        if (state->chargeStatus == 1U) {
            state->currentNowUa = static_cast<int32_t>(absRateUa);
        } else if (state->chargeStatus == 2U) {
            state->currentNowUa = static_cast<int32_t>(0U - absRateUa);
        } else {
            state->currentNowUa = (rateMa < 0) ? static_cast<int32_t>(0U - absRateUa)
                                               : static_cast<int32_t>(absRateUa);
        }
        state->hasCurrent = true;
        state->usbOnline = (pwrState & 0x01U) != 0U;
        state->hasUsbOnline = true;
        // Upstream BATTMGR reports deci-Kelvin (~2981 = 24.9 C) or deci-C (~287 = 28.7 C)
        state->tempDeciDegC = (rawTemp >= 2200 && rawTemp <= 4000)
                                  ? static_cast<int32_t>(static_cast<uint32_t>(rawTemp) - 2731U)
                                  : rawTemp;
        state->tempCentiDegC = static_cast<int32_t>(static_cast<uint32_t>(state->tempDeciDegC) * 10U);
        state->hasTemp = true;
        state->batteryPresent = true;
        state->online = true;
        state->valid = state->hasVoltage;
        state->rxPacketCount++;
        return TB376FC_PWR_OK;
    }

    // SM8735P BC_BATTERY_STATUS_GET (0x0030): 144B string resp (prop 18) or 24B scalar resp
    if (opcode == TB376FC_PWR_OP_BC_BATT_STATUS_GET) {
        if (pktBytes == 144U) {
            const uint32_t propId = readLe32(raw + 12U);
            if (propId == TB376FC_PWR_BC_BATT_MODEL_NAME) {
                size_t i = 0U;
                for (; i < sizeof(state->modelName) - 1U && raw[16U + i] != 0U; ++i) {
                    state->modelName[i] = static_cast<char>(raw[16U + i]);
                }
                state->modelName[i] = '\0';
                state->online = true;
                state->rxPacketCount++;
                return TB376FC_PWR_OK;
            }
        }
        if (pktBytes < 24U) {
            state->rxErrorCount++;
            return TB376FC_PWR_ERR_PROTO;
        }
        const uint32_t propId = readLe32(raw + 12U);
        const uint32_t uval = readLe32(raw + 16U);
        const int32_t retCode = static_cast<int32_t>(readLe32(raw + 20U));
        if (retCode != 0) {
            state->rxErrorCount++;
            return TB376FC_PWR_ERR_IO;
        }
        switch (propId) {
            case TB376FC_PWR_BC_BATT_STATUS:
                state->chargeStatus = uval;
                break;
            case TB376FC_PWR_BC_BATT_HEALTH:
                state->health = uval;
                state->hasHealth = true;
                break;
            case TB376FC_PWR_BC_BATT_PRESENT:
                state->batteryPresent = (uval != 0U);
                break;
            case TB376FC_PWR_BC_BATT_CHG_TYPE:
                state->chargeType = uval;
                break;
            case TB376FC_PWR_BC_BATT_CAPACITY:
                state->capacityCentiPct = (uval > 100U && uval <= 10000U)
                                              ? uval
                                              : ((uval <= 100U) ? (uval * 100U) : 10000U);
                state->capacityPercent = (uval > 100U && uval <= 10000U)
                                             ? ((uval + 50U) / 100U)
                                             : ((uval <= 100U) ? uval : 100U);
                state->hasCapacity = true;
                break;
            case TB376FC_PWR_BC_BATT_SOH:
                state->sohPercent = (uval <= 100U) ? uval : 100U;
                break;
            case TB376FC_PWR_BC_BATT_VOLT_OCV:
                state->voltageOcvUv = uval;
                break;
            case TB376FC_PWR_BC_BATT_VOLT_NOW:
                if (uval >= TB376FC_PWR_VBAT_VALID_MIN_UV && uval <= TB376FC_PWR_VBAT_VALID_MAX_UV) {
                    state->voltageNowUv = uval;
                    state->hasVoltage = true;
                    state->batteryPresent = true;
                }
                break;
            case TB376FC_PWR_BC_BATT_VOLT_MAX:
                if (uval > 0U) state->voltageMaxUv = uval;
                break;
            case TB376FC_PWR_BC_BATT_CURR_NOW:
                // Live Android 16 SM8735P qti_battery_charger.ko verified:
                // BATT_CURR_NOW is signed uA (+ charging, - discharging), matching Apple IOPMPowerSource!
                state->currentNowUa = static_cast<int32_t>(uval);
                state->hasCurrent = true;
                break;
            case TB376FC_PWR_BC_BATT_CHG_CTRL_LIM:
                state->chgCtrlLimUa = uval;
                break;
            case TB376FC_PWR_BC_BATT_CHG_CTRL_LIM_MAX:
                state->chgCtrlLimMaxUa = uval;
                break;
            case TB376FC_PWR_BC_BATT_CURR_AVG:
                if (!state->hasCurrent) {
                    state->currentNowUa = static_cast<int32_t>(uval);
                    state->hasCurrent = true;
                }
                break;
            case TB376FC_PWR_BC_BATT_RESISTANCE:
                state->resistanceUohm = uval;
                break;
            case TB376FC_PWR_BC_BATT_POWER_NOW:
                state->powerNowUw = static_cast<int32_t>(uval);
                break;
            case TB376FC_PWR_BC_BATT_TEMP: {
                // Normalize both centi-degC (SM8735P ADSP wire) and deci-degC (legacy) to unified 0.01 C
                const int32_t rawT = static_cast<int32_t>(uval);
                if (rawT >= 1000 || rawT <= -1000) {
                    state->tempCentiDegC = rawT;
                    state->tempDeciDegC = rawT / 10;
                } else {
                    state->tempDeciDegC = rawT;
                    state->tempCentiDegC = static_cast<int32_t>(static_cast<uint32_t>(rawT) * 10U);
                }
                state->hasTemp = true;
                break;
            }
            case TB376FC_PWR_BC_BATT_CHG_COUNTER:
                state->chargeCounterUah = uval;
                break;
            case TB376FC_PWR_BC_BATT_CYCLE_COUNT:
                state->cycleCount = uval;
                break;
            case TB376FC_PWR_BC_BATT_CHG_FULL_DESIGN:
                if (uval > 0U) state->chargeFullDesignUah = uval;
                break;
            case TB376FC_PWR_BC_BATT_CHG_FULL:
                if (uval > 0U) state->chargeFullUah = uval;
                break;
            case TB376FC_PWR_BC_BATT_TTF_AVG: {
                // qti_battery_charger.ko reports seconds (-1 / 0xFFFFFFFF / 0xFFFF = unknown)
                const int32_t sVal = static_cast<int32_t>(uval);
                if (sVal < 0 || uval == TB376FC_PWR_TIME_UNKNOWN_MIN) {
                    state->timeToFullMin = TB376FC_PWR_TIME_UNKNOWN_MIN;
                    state->hasTtf = false;
                } else {
                    const uint32_t mins = uval / 60U;
                    state->timeToFullMin = (mins >= TB376FC_PWR_TIME_UNKNOWN_MIN)
                                               ? (TB376FC_PWR_TIME_UNKNOWN_MIN - 1U)
                                               : mins;
                    state->hasTtf = true;
                }
                break;
            }
            case TB376FC_PWR_BC_BATT_TTE_AVG: {
                const int32_t sVal = static_cast<int32_t>(uval);
                if (sVal < 0 || uval == TB376FC_PWR_TIME_UNKNOWN_MIN) {
                    state->timeToEmptyMin = TB376FC_PWR_TIME_UNKNOWN_MIN;
                    state->hasTte = false;
                } else {
                    const uint32_t mins = uval / 60U;
                    state->timeToEmptyMin = (mins >= TB376FC_PWR_TIME_UNKNOWN_MIN)
                                                ? (TB376FC_PWR_TIME_UNKNOWN_MIN - 1U)
                                                : mins;
                    state->hasTte = true;
                }
                break;
            }
            case TB376FC_PWR_BC_BATT_CHG_CTRL_EN:
                state->chgCtrlEn = (uval != 0U) ? 1U : 0U;
                state->hasChgCtrlEn = true;
                break;
            case TB376FC_PWR_BC_BATT_CHG_CTRL_START_THR:
                state->chgCtrlStartThr = uval;
                state->hasChgCtrlStartThr = true;
                break;
            case TB376FC_PWR_BC_BATT_CHG_CTRL_END_THR:
                state->chgCtrlEndThr = uval;
                state->hasChgCtrlEndThr = true;
                break;
            default:
                break;
        }
        state->online = true;
        if (state->hasCapacity && state->hasVoltage) {
            state->valid = true;
        }
        state->rxPacketCount++;
        return TB376FC_PWR_OK;
    }

    // SM8735P BC_USB_STATUS_GET (0x0032): 24B scalar resp (all 16 USB-PD/PPS/ICL props)
    if (opcode == TB376FC_PWR_OP_BC_USB_STATUS_GET) {
        if (pktBytes < 24U) {
            state->rxErrorCount++;
            return TB376FC_PWR_ERR_PROTO;
        }
        const uint32_t propId = readLe32(raw + 12U);
        const uint32_t uval = readLe32(raw + 16U);
        const int32_t retCode = static_cast<int32_t>(readLe32(raw + 20U));
        if (retCode != 0) {
            state->rxErrorCount++;
            return TB376FC_PWR_ERR_IO;
        }
        switch (propId) {
            case TB376FC_PWR_BC_USB_ONLINE:
                state->usbOnline = (uval != 0U);
                state->hasUsbOnline = true;
                if (!state->usbOnline) {
                    // Clear negotiated adapter contract on unplug so a subsequent
                    // lower-power charger never ghosts stale 45W PD/PPS values.
                    state->hasUsbVoltMax = false;
                    state->hasUsbCurrNow = false;
                    state->hasUsbCurrMax = false;
                    state->hasUsbIcl = false;
                    state->hasUsbType = false;
                    state->hasUsbAdapType = false;
                    state->usbVoltageMaxUv = 0U;
                    state->usbCurrentNowUa = 0U;
                    state->usbCurrentMaxUa = 0U;
                    state->usbInputCurrLimitUa = 0U;
                    state->usbType = TB376FC_PWR_USB_TYPE_UNKNOWN;
                    state->usbAdapType = TB376FC_PWR_USB_TYPE_UNKNOWN;
                }
                break;
            case TB376FC_PWR_BC_USB_VOLT_NOW:
                state->usbVoltageNowUv = uval;
                state->hasUsbVoltNow = true;
                break;
            case TB376FC_PWR_BC_USB_VOLT_MAX:
                state->usbVoltageMaxUv = uval;
                state->hasUsbVoltMax = true;
                break;
            case TB376FC_PWR_BC_USB_CURR_NOW:
                state->usbCurrentNowUa = uval;
                state->hasUsbCurrNow = true;
                break;
            case TB376FC_PWR_BC_USB_CURR_MAX:
                state->usbCurrentMaxUa = uval;
                state->hasUsbCurrMax = true;
                break;
            case TB376FC_PWR_BC_USB_INPUT_CURR_LIMIT:
                state->usbInputCurrLimitUa = uval;
                state->hasUsbIcl = true;
                break;
            case TB376FC_PWR_BC_USB_TYPE:
            case TB376FC_PWR_BC_USB_REAL_TYPE:
                state->usbType = uval;
                state->hasUsbType = true;
                break;
            case TB376FC_PWR_BC_USB_ADAP_TYPE:
                state->usbAdapType = uval;
                state->hasUsbAdapType = true;
                break;
            case TB376FC_PWR_BC_USB_TEMP: {
                const int32_t rawT = static_cast<int32_t>(uval);
                state->usbTempCentiDegC = (rawT >= 1000 || rawT <= -1000)
                                              ? rawT
                                              : static_cast<int32_t>(static_cast<uint32_t>(rawT) * 10U);
                state->hasUsbTemp = true;
                break;
            }
            default:
                break;
        }
        state->online = true;
        state->rxPacketCount++;
        return TB376FC_PWR_OK;
    }

    // Tinno/Lenovo OEM Telemetry TN_OEM_STATUS_GET (0x0060): 24B scalar resp (43 OEM props)
    if (opcode == TB376FC_PWR_OP_TN_OEM_STATUS_GET) {
        if (pktBytes < 24U) {
            state->rxErrorCount++;
            return TB376FC_PWR_ERR_PROTO;
        }
        const uint32_t propId = readLe32(raw + 12U);
        const uint32_t uval = readLe32(raw + 16U);
        const int32_t retCode = static_cast<int32_t>(readLe32(raw + 20U));
        if (retCode != 0) {
            state->rxErrorCount++;
            return TB376FC_PWR_ERR_IO;
        }
        switch (propId) {
            case TB376FC_PWR_TN_OEM_CC_ORIENTATION:
                state->oemCcOrientation = uval;
                break;
            case TB376FC_PWR_TN_OEM_MAIN_CHARGE:
                state->oemMainCharge = uval;
                break;
            case TB376FC_PWR_TN_OEM_FG_EXIST:
                state->oemFgExist = uval;
                break;
            case TB376FC_PWR_TN_OEM_CP_EXIST:
                state->oemCpExist = uval;
                state->hasOemCpExist = true;
                break;
            case TB376FC_PWR_TN_OEM_IBUS:
                state->oemIbusUa = (uval > 0U && uval <= 20000U) ? (uval * 1000U) : uval;
                break;
            case TB376FC_PWR_TN_OEM_CYCLE_COUNT:
                if (state->cycleCount == 0U) {
                    state->cycleCount = uval;
                }
                break;
            case TB376FC_PWR_TN_OEM_SOH:
                state->oemSohPercent = (uval <= 100U) ? uval : 100U;
                break;
            case TB376FC_PWR_TN_OEM_CHG_FV:
                state->oemChgFvMv = (uval > 100000U) ? (uval / 1000U) : uval;
                break;
            case TB376FC_PWR_TN_OEM_ABNORMAL_STATE:
                state->oemAbnormalState = uval;
                break;
            default:
                break;
        }
        state->online = true;
        state->rxPacketCount++;
        return TB376FC_PWR_OK;
    }

    // Opt-in SET response ACK (0x0031, 0x0048, 0x0061: 16B or 24B)
    if (opcode == TB376FC_PWR_OP_BC_BATT_STATUS_SET ||
        opcode == TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT ||
        opcode == TB376FC_PWR_OP_TN_OEM_STATUS_SET) {
        if (pktBytes < 16U) {
            state->rxErrorCount++;
            return TB376FC_PWR_ERR_PROTO;
        }
        const int32_t retCode = (pktBytes >= 24U)
                                    ? static_cast<int32_t>(readLe32(raw + 20U))
                                    : static_cast<int32_t>(readLe32(raw + 12U));
        if (retCode != 0) {
            state->setErrCount++;
            state->rxErrorCount++;
            return TB376FC_PWR_ERR_IO;
        }
        state->setAckCount++;
        state->online = true;
        state->rxPacketCount++;
        return TB376FC_PWR_OK;
    }

    state->rxErrorCount++;
    return TB376FC_PWR_ERR_PROTO;
}

extern "C" uint32_t tb376fc_pwr_ocv_uv_to_soc_pct(uint32_t vbatUv) {
    const size_t n = sizeof(kTb376fcOcvTable) / sizeof(kTb376fcOcvTable[0]);
    if (vbatUv <= kTb376fcOcvTable[0].uv) {
        return 0U;
    }
    if (vbatUv >= kTb376fcOcvTable[n - 1U].uv) {
        return 100U;
    }
    for (size_t i = 0U; i + 1U < n; ++i) {
        const uint32_t v0 = kTb376fcOcvTable[i].uv;
        const uint32_t v1 = kTb376fcOcvTable[i + 1U].uv;
        if (vbatUv >= v0 && vbatUv <= v1) {
            const uint32_t s0 = kTb376fcOcvTable[i].socCentiPct;
            const uint32_t s1 = kTb376fcOcvTable[i + 1U].socCentiPct;
            const uint64_t dv = static_cast<uint64_t>(v1 - v0);
            const uint64_t num = static_cast<uint64_t>(vbatUv - v0) * static_cast<uint64_t>(s1 - s0);
            const uint32_t centi = s0 + static_cast<uint32_t>((num + (dv / 2ULL)) / dv);
            const uint32_t pct = (centi + 50U) / 100U;
            return (pct > 100U) ? 100U : pct;
        }
    }
    return 100U;
}

extern "C" uint32_t tb376fc_pwr_ir_compensate_vbat_uv(uint32_t vbatUv, int32_t ibatMa, uint32_t rIntMohm) {
    if (vbatUv == 0U) {
        return 0U;
    }
    const uint32_t effR = (rIntMohm > 500U) ? 500U : rIntMohm;
    int32_t clampedMa = ibatMa;
    if (clampedMa < -TB376FC_PWR_QBG_IBAT_MAX_ABS_MA) clampedMa = -TB376FC_PWR_QBG_IBAT_MAX_ABS_MA;
    if (clampedMa > TB376FC_PWR_QBG_IBAT_MAX_ABS_MA) clampedMa = TB376FC_PWR_QBG_IBAT_MAX_ABS_MA;
    // V_ocv = V_bat - I_bat * R_int  (note: ibatMa < 0 discharging => -I*R > 0 restores IR sag!)
    // Units: mA * mOhm = uV!
    const int64_t irDropUv = static_cast<int64_t>(clampedMa) * static_cast<int64_t>(effR);
    int64_t compUv = static_cast<int64_t>(vbatUv) - irDropUv;
    if (compUv < static_cast<int64_t>(TB376FC_PWR_VBAT_VALID_MIN_UV)) {
        compUv = static_cast<int64_t>(TB376FC_PWR_VBAT_VALID_MIN_UV);
    } else if (compUv > static_cast<int64_t>(TB376FC_PWR_VBAT_VALID_MAX_UV)) {
        compUv = static_cast<int64_t>(TB376FC_PWR_VBAT_VALID_MAX_UV);
    }
    return static_cast<uint32_t>(compUv);
}

extern "C" void tb376fc_pwr_soc_filter_init(Tb376fcPwrSocFilter *filter, uint32_t rIntMohm) {
    if (!filter) {
        return;
    }
    zeroBytes(filter, sizeof(*filter));
    filter->rIntMohm = (rIntMohm > 0U && rIntMohm <= 500U) ? rIntMohm : TB376FC_PWR_DEFAULT_RINT_MOHM;
}

extern "C" uint32_t tb376fc_pwr_soc_filter_update(
    Tb376fcPwrSocFilter *filter,
    Tb376fcPwrTelemetrySource source,
    uint32_t rawVbatUv,
    bool ibatValid,
    int32_t ibatMa,
    bool externalConnected,
    bool adspSocValid,
    uint32_t adspSocPct,
    uint32_t elapsedMs) {
    const uint32_t rawOcvPct = tb376fc_pwr_ocv_uv_to_soc_pct(rawVbatUv);
    if (!filter) {
        return (source == TB376FC_PWR_SRC_ADSP_BATTMGR && adspSocValid)
                   ? ((adspSocPct <= 100U) ? adspSocPct : 100U)
                   : rawOcvPct;
    }
    if (filter->rIntMohm == 0U) {
        filter->rIntMohm = TB376FC_PWR_DEFAULT_RINT_MOHM;
    }
    filter->lastRawOcvPct = rawOcvPct;
    const uint32_t compVbatUv = ibatValid
                                    ? tb376fc_pwr_ir_compensate_vbat_uv(rawVbatUv, ibatMa, filter->rIntMohm)
                                    : rawVbatUv;
    const uint32_t compOcvPct = tb376fc_pwr_ocv_uv_to_soc_pct(compVbatUv);
    filter->lastCompOcvPct = compOcvPct;

    // Source 2: Live ADSP BATTMGR hardware-backed QBG R1 fuel gauge — trust directly & resync anchor!
    if (source == TB376FC_PWR_SRC_ADSP_BATTMGR && adspSocValid) {
        const uint32_t clamped = (adspSocPct <= 100U) ? adspSocPct : 100U;
        if (!filter->initialized) {
            filter->bootSoc0Pct = clamped;
            filter->initialized = true;
        }
        filter->filteredSocPct = clamped;
        filter->downAccumMs = 0U;
        filter->upAccumMs = 0U;
        filter->lastSource = static_cast<uint32_t>(TB376FC_PWR_SRC_ADSP_BATTMGR);
        return filter->filteredSocPct;
    }

    // Source 1: SPMI_RO early-boot & fallback
    if (!filter->initialized) {
        // Capture initial unloaded boot soc0 at t~0.5s (e.g. 3986 mV -> 60%, matching Android 58-59%)
        filter->bootSoc0Pct = compOcvPct;
        filter->filteredSocPct = compOcvPct;
        filter->downAccumMs = 0U;
        filter->upAccumMs = 0U;
        filter->initialized = true;
        filter->lastSource = static_cast<uint32_t>(TB376FC_PWR_SRC_SPMI_RO);
        return filter->filteredSocPct;
    }

    // Bound elapsedMs defensively against bogus clock steps
    const uint32_t dtMs = (elapsedMs > 600000U) ? 600000U : elapsedMs;
    const uint32_t target = compOcvPct;

    if (target < filter->filteredSocPct) {
        // Physical coulomb-plausible discharge slew clamp: NEVER drop > 1% per 60s (ZERO voltage-sag drops!)
        filter->upAccumMs = 0U;
        if (dtMs > UINT32_MAX - filter->downAccumMs) {
            filter->downAccumMs = UINT32_MAX;
        } else {
            filter->downAccumMs += dtMs;
        }
        while (filter->downAccumMs >= TB376FC_PWR_SLEW_DISCHARGE_MS_PER_PCT &&
               filter->filteredSocPct > target) {
            filter->downAccumMs -= TB376FC_PWR_SLEW_DISCHARGE_MS_PER_PCT;
            filter->filteredSocPct -= 1U;
        }
        if (filter->filteredSocPct <= target) {
            filter->downAccumMs = 0U;
        }
    } else if (target > filter->filteredSocPct) {
        filter->downAccumMs = 0U;
        // Allow upward slew ONLY when charging (external connected or positive IBAT); <= 1% per 30s!
        const bool canCharge = externalConnected || (ibatValid && ibatMa > 0);
        if (canCharge) {
            if (dtMs > UINT32_MAX - filter->upAccumMs) {
                filter->upAccumMs = UINT32_MAX;
            } else {
                filter->upAccumMs += dtMs;
            }
            while (filter->upAccumMs >= TB376FC_PWR_SLEW_CHARGE_MS_PER_PCT &&
                   filter->filteredSocPct < target) {
                filter->upAccumMs -= TB376FC_PWR_SLEW_CHARGE_MS_PER_PCT;
                filter->filteredSocPct += 1U;
            }
            if (filter->filteredSocPct >= target) {
                filter->upAccumMs = 0U;
            }
        } else {
            filter->upAccumMs = 0U;
        }
    } else {
        filter->downAccumMs = 0U;
        filter->upAccumMs = 0U;
    }

    filter->lastSource = static_cast<uint32_t>(TB376FC_PWR_SRC_SPMI_RO);
    return filter->filteredSocPct;
}

extern "C" const char *tb376fc_pwr_health_to_string(uint32_t healthCode) {
    switch (healthCode) {
        case TB376FC_PWR_BATT_HEALTH_GOOD:
            return "Good";
        case TB376FC_PWR_BATT_HEALTH_OVERHEAT:
            return "Overheat";
        case TB376FC_PWR_BATT_HEALTH_COLD:
            return "Cold";
        default:
            return "Check Battery";
    }
}

namespace {

uint32_t clampMicroToMilli(uint32_t rawMicro, uint32_t minMilli, uint32_t maxMilli) {
    const uint64_t milli = (static_cast<uint64_t>(rawMicro) + 500ULL) / 1000ULL;
    if (milli < static_cast<uint64_t>(minMilli)) {
        return minMilli;
    }
    if (milli > static_cast<uint64_t>(maxMilli)) {
        return maxMilli;
    }
    return static_cast<uint32_t>(milli);
}

bool isUsbTypePd(uint32_t usbType, uint32_t adapType) {
    return (usbType == TB376FC_PWR_USB_TYPE_PD) ||
           (usbType == TB376FC_PWR_USB_TYPE_PD_DRP) ||
           (usbType == TB376FC_PWR_USB_TYPE_PD_PPS) ||
           (adapType == TB376FC_PWR_USB_TYPE_PD) ||
           (adapType == TB376FC_PWR_USB_TYPE_PD_DRP) ||
           (adapType == TB376FC_PWR_USB_TYPE_PD_PPS);
}

bool isUsbTypeHvdcp(uint32_t usbType, uint32_t adapType) {
    return (usbType == TB376FC_PWR_ADAP_HVDCP) ||
           (usbType == TB376FC_PWR_ADAP_HVDCP_3) ||
           (usbType == TB376FC_PWR_ADAP_HVDCP_3P5) ||
           (adapType == TB376FC_PWR_ADAP_HVDCP) ||
           (adapType == TB376FC_PWR_ADAP_HVDCP_3) ||
           (adapType == TB376FC_PWR_ADAP_HVDCP_3P5);
}

bool isUsbTypeBrick(uint32_t usbType, uint32_t adapType) {
    return (usbType == TB376FC_PWR_USB_TYPE_DCP) ||
           (usbType == TB376FC_PWR_USB_TYPE_ACA) ||
           (usbType == TB376FC_PWR_USB_TYPE_C) ||
           (usbType == TB376FC_PWR_USB_TYPE_BRICK_ID) ||
           (usbType == TB376FC_PWR_ADAP_HVDCP) ||
           (usbType == TB376FC_PWR_ADAP_HVDCP_3) ||
           (usbType == TB376FC_PWR_ADAP_HVDCP_3P5) ||
           (adapType == TB376FC_PWR_USB_TYPE_DCP) ||
           (adapType == TB376FC_PWR_USB_TYPE_BRICK_ID) ||
           (adapType == TB376FC_PWR_ADAP_HVDCP) ||
           (adapType == TB376FC_PWR_ADAP_HVDCP_3) ||
           (adapType == TB376FC_PWR_ADAP_HVDCP_3P5);
}

bool isUsbTypeHost(uint32_t usbType, uint32_t adapType) {
    return (usbType == TB376FC_PWR_USB_TYPE_SDP) ||
           (usbType == TB376FC_PWR_USB_TYPE_CDP) ||
           (adapType == TB376FC_PWR_USB_TYPE_SDP) ||
           (adapType == TB376FC_PWR_USB_TYPE_CDP);
}

void classifyConnectedAdapter(
    bool hasTypeInfo,
    uint32_t usbType,
    uint32_t adapType,
    uint32_t voltMv,
    uint32_t currMa,
    bool cpExist,
    Tb376fcPwrResolvedStatus *outResolved) {
    const bool hasKnownType = hasTypeInfo &&
                              ((usbType != TB376FC_PWR_USB_TYPE_UNKNOWN) ||
                               (adapType != TB376FC_PWR_USB_TYPE_UNKNOWN));
    const bool pd = isUsbTypePd(usbType, adapType);
    const bool brick = !pd && isUsbTypeBrick(usbType, adapType);
    const bool host = !pd && !brick && isUsbTypeHost(usbType, adapType);
    bool effectivePd = pd;

    if (pd) {
        outResolved->adapterFamilyCode = TB376FC_PWR_IOPS_FAMILY_USBC_PD;
        copyCString(outResolved->adapterDescription, sizeof(outResolved->adapterDescription), "pd charger");
    } else if (brick) {
        outResolved->adapterFamilyCode = TB376FC_PWR_IOPS_FAMILY_USB_BRICK;
        copyCString(outResolved->adapterDescription, sizeof(outResolved->adapterDescription), "usb charger");
    } else if (host) {
        outResolved->adapterFamilyCode = TB376FC_PWR_IOPS_FAMILY_USB_HOST;
        copyCString(outResolved->adapterDescription, sizeof(outResolved->adapterDescription), "usb host");
    } else if (!hasKnownType && voltMv >= 7000U) {
        effectivePd = true;
        outResolved->adapterFamilyCode = TB376FC_PWR_IOPS_FAMILY_USBC_PD;
        copyCString(outResolved->adapterDescription, sizeof(outResolved->adapterDescription), "pd charger");
    } else if (!hasKnownType && currMa <= 900U) {
        outResolved->adapterFamilyCode = TB376FC_PWR_IOPS_FAMILY_USB_HOST;
        copyCString(outResolved->adapterDescription, sizeof(outResolved->adapterDescription), "usb host");
    } else {
        outResolved->adapterFamilyCode = TB376FC_PWR_IOPS_FAMILY_USB_BRICK;
        copyCString(outResolved->adapterDescription, sizeof(outResolved->adapterDescription), "usb charger");
    }

    outResolved->adapterId = TB376FC_PWR_ADAPTER_ID_TB376FC;
    outResolved->adapterVoltageMv = voltMv;
    outResolved->adapterCurrentMa = currMa;
    uint64_t watts = (static_cast<uint64_t>(voltMv) * static_cast<uint64_t>(currMa) + 500000ULL) / 1000000ULL;
    if (watts > static_cast<uint64_t>(TB376FC_PWR_MAX_ADAPTER_WATTS)) {
        watts = static_cast<uint64_t>(TB376FC_PWR_MAX_ADAPTER_WATTS);
    }
    const bool hvdcp = isUsbTypeHvdcp(usbType, adapType);
    outResolved->adapterWatts = static_cast<uint32_t>(watts);
    outResolved->fastCharge = (outResolved->adapterWatts >= TB376FC_PWR_FAST_CHARGE_MIN_WATTS) &&
                              (effectivePd || hvdcp || cpExist);
    outResolved->slowChargingReason = (outResolved->adapterWatts <= TB376FC_PWR_SLOW_CHARGE_MAX_WATTS) ? 1U : 0U;
}

}  // namespace

extern "C" int tb376fc_pwr_resolve_snapshot(
    const Tb376fcPwrSpmiSample *spmi,
    const Tb376fcPwrTsensSample *tsens,
    const Tb376fcPwrBattmgrState *battmgr,
    uint32_t bootVoltageMv,
    Tb376fcPwrResolvedStatus *outResolved) {
    if (!outResolved) {
        return TB376FC_PWR_ERR_ARG;
    }
    zeroBytes(outResolved, sizeof(*outResolved));
    outResolved->maxCapacityPct = TB376FC_PWR_UI_MAX_CAPACITY;
    outResolved->designCapacityMah = TB376FC_PWR_PACK_DESIGN_MAH;
    outResolved->appleRawMaxMah = TB376FC_PWR_PACK_FULL_MAH;
    outResolved->avgTimeToEmptyMin = TB376FC_PWR_TIME_UNKNOWN_MIN;
    outResolved->avgTimeToFullMin = TB376FC_PWR_TIME_UNKNOWN_MIN;
    outResolved->timeRemainingMin = static_cast<int32_t>(TB376FC_PWR_TIME_UNKNOWN_MIN);
    outResolved->batteryHealthCode = TB376FC_PWR_BATT_HEALTH_GOOD;

    const bool isSentinel = tb376fc_pwr_battmgr_is_boot_sentinel(battmgr, spmi);
    const bool useBattmgr = (battmgr != nullptr) && battmgr->online && battmgr->valid &&
                            battmgr->batteryPresent && battmgr->hasVoltage && !isSentinel;
    const bool useSpmi = (!useBattmgr) && (spmi != nullptr) && spmi->vbatValid &&
                         (spmi->vbatUv >= TB376FC_PWR_VBAT_VALID_MIN_UV) &&
                         (spmi->vbatUv <= TB376FC_PWR_VBAT_VALID_MAX_UV);

    if (!useBattmgr && !useSpmi) {
        // Strict fail-closed: NEVER fabricate fake battery constants when hardware is absent!
        return TB376FC_PWR_ERR_HW_ABSENT;
    }

    outResolved->hardwarePresent = true;
    outResolved->batteryInstalled = true;

    if (useBattmgr) {
        outResolved->source = TB376FC_PWR_SRC_ADSP_BATTMGR;
        const uint32_t rawDesignMah = battmgr->chargeFullDesignUah / 1000U;
        const uint32_t designMah = (battmgr->chargeFullDesignUah >= 1000000U)
                                       ? ((rawDesignMah > 50000U) ? 50000U : rawDesignMah)
                                       : TB376FC_PWR_PACK_DESIGN_MAH;
        const uint32_t rawFullMah = battmgr->chargeFullUah / 1000U;
        const uint32_t fullMah = (battmgr->chargeFullUah >= 1000000U)
                                     ? ((rawFullMah > 50000U) ? 50000U : rawFullMah)
                                     : TB376FC_PWR_PACK_FULL_MAH;
        outResolved->designCapacityMah = designMah;
        outResolved->appleRawMaxMah = fullMah;

        const uint32_t soc = battmgr->hasCapacity
                                 ? ((battmgr->capacityPercent <= 100U) ? battmgr->capacityPercent : 100U)
                                 : tb376fc_pwr_ocv_uv_to_soc_pct(battmgr->voltageNowUv);
        outResolved->currentCapacityPct = soc;
        outResolved->currentCapacityCentiPct = (battmgr->hasCapacity && battmgr->capacityCentiPct <= 10000U &&
                                                (battmgr->capacityCentiPct > 0U || soc == 0U))
                                                   ? battmgr->capacityCentiPct
                                                   : (soc * 100U);
        outResolved->appleRawCurrentMah = (battmgr->chargeCounterUah > 0U)
                                              ? (battmgr->chargeCounterUah / 1000U)
                                              : static_cast<uint32_t>(
                                                    (static_cast<uint64_t>(soc) * static_cast<uint64_t>(fullMah) + 50ULL) / 100ULL);
        if (outResolved->appleRawCurrentMah > fullMah) {
            outResolved->appleRawCurrentMah = fullMah;
        }

        outResolved->voltageMv = clampMicroToMilli(battmgr->voltageNowUv, 2000U, 20000U);
        outResolved->bootVoltageMv = (bootVoltageMv > 0U) ? bootVoltageMv : outResolved->voltageMv;
        outResolved->amperageMa = battmgr->hasCurrent ? (battmgr->currentNowUa / 1000) : 0;

        // Battery Health (prop 1)
        if (battmgr->hasHealth) {
            outResolved->batteryHealthCode = battmgr->health;
        } else if (spmi != nullptr && spmi->tempAlarmStage >= 2U) {
            outResolved->batteryHealthCode = TB376FC_PWR_BATT_HEALTH_OVERHEAT;
        } else {
            outResolved->batteryHealthCode = TB376FC_PWR_BATT_HEALTH_GOOD;
        }

        // Real USB VBUS (mV) for standby ring unplug proof (< 1000 mV)
        if (battmgr->hasUsbVoltNow) {
            outResolved->usbVbusMv = (battmgr->usbVoltageNowUv == 0U)
                                         ? 0U
                                         : clampMicroToMilli(battmgr->usbVoltageNowUv, 0U, 48000U);
        } else if (battmgr->usbVoltageNowUv > 0U) {
            outResolved->usbVbusMv = clampMicroToMilli(battmgr->usbVoltageNowUv, 0U, 48000U);
        } else if (spmi != nullptr && spmi->vbusUv > 0U) {
            outResolved->usbVbusMv = clampMicroToMilli(spmi->vbusUv, 0U, 48000U);
        }

        // Exact unplug determination: explicit USB_ONLINE=0 or VBUS < 3.5V immediately disconnects!
        bool extConn = false;
        if (battmgr->hasUsbOnline) {
            extConn = battmgr->usbOnline;
            if (extConn && battmgr->hasUsbVoltNow &&
                battmgr->usbVoltageNowUv < TB376FC_PWR_VBUS_CONNECTED_MIN_UV) {
                extConn = false;
            }
        } else {
            extConn = battmgr->usbOnline || (battmgr->chargeStatus == 1U) || (battmgr->chargeStatus == 4U);
        }

        outResolved->usbType = battmgr->usbType;
        outResolved->usbAdapType = battmgr->usbAdapType;
        outResolved->chargePumpPresent = battmgr->hasOemCpExist && (battmgr->oemCpExist != 0U);
        outResolved->chargeLimitValid = battmgr->hasChgCtrlEn &&
                                        battmgr->hasChgCtrlStartThr &&
                                        battmgr->hasChgCtrlEndThr;
        outResolved->chargeLimitEn = battmgr->chgCtrlEn;
        outResolved->chargeLimitStartPct = battmgr->chgCtrlStartThr;
        outResolved->chargeLimitEndPct = battmgr->chgCtrlEndThr;

        uint32_t negotiatedCurrMa = 0U;
        if (extConn) {
            uint32_t voltNowMv = (battmgr->usbVoltageNowUv > 0U)
                                     ? clampMicroToMilli(battmgr->usbVoltageNowUv, 3000U, 48000U)
                                     : 0U;
            uint32_t voltMaxMv = (battmgr->hasUsbVoltMax && battmgr->usbVoltageMaxUv > 0U)
                                     ? clampMicroToMilli(battmgr->usbVoltageMaxUv, 3000U, 48000U)
                                     : 0U;
            uint32_t negotiatedMv = (voltMaxMv > voltNowMv) ? voltMaxMv : voltNowMv;
            if (negotiatedMv == 0U) {
                negotiatedMv = 5000U;
            }

            const bool isPdType = isUsbTypePd(battmgr->usbType, battmgr->usbAdapType);
            const bool isHvdcpType = isUsbTypeHvdcp(battmgr->usbType, battmgr->usbAdapType);
            const bool hasMaxI = (battmgr->usbCurrentMaxUa > 0U);
            const bool hasIclI = battmgr->hasUsbIcl && (battmgr->usbInputCurrLimitUa > 0U);
            if (isPdType || (isHvdcpType && outResolved->chargePumpPresent)) {
                // USB-PD / PD-PPS / charge-pump fast-charge contract current is USB_CURR_MAX (prop 4).
                // PM7550BA main-buck USB_INPUT_CURR_LIMIT (prop 5) drops to 100..500 mA whenever dual
                // SMB1500 charge pumps carry the 45W load or when 80%-limit / thermal FCC pauses main
                // buck draw; never collapse AdapterDetails.Current/Watts to main-buck ICL.
                if (hasMaxI) {
                    negotiatedCurrMa = clampMicroToMilli(battmgr->usbCurrentMaxUa, 100U, 10000U);
                } else if (hasIclI) {
                    negotiatedCurrMa = clampMicroToMilli(battmgr->usbInputCurrLimitUa, 100U, 10000U);
                } else {
                    negotiatedCurrMa = 1500U;
                }
            } else if (hasMaxI && hasIclI) {
                const uint32_t maxMa = clampMicroToMilli(battmgr->usbCurrentMaxUa, 100U, 10000U);
                const uint32_t iclMa = clampMicroToMilli(battmgr->usbInputCurrLimitUa, 100U, 10000U);
                negotiatedCurrMa = (maxMa < iclMa) ? maxMa : iclMa;
            } else if (hasMaxI) {
                negotiatedCurrMa = clampMicroToMilli(battmgr->usbCurrentMaxUa, 100U, 10000U);
            } else if (hasIclI) {
                negotiatedCurrMa = clampMicroToMilli(battmgr->usbInputCurrLimitUa, 100U, 10000U);
            } else if (battmgr->hasUsbType && battmgr->usbType == TB376FC_PWR_USB_TYPE_SDP) {
                negotiatedCurrMa = 500U;
            } else {
                negotiatedCurrMa = 1500U;
            }

            const bool hasTypeInfo = battmgr->hasUsbType || battmgr->hasUsbAdapType;
            classifyConnectedAdapter(
                hasTypeInfo,
                battmgr->usbType,
                battmgr->usbAdapType,
                negotiatedMv,
                negotiatedCurrMa,
                outResolved->chargePumpPresent,
                outResolved);
        }

        const bool healthBlocksCharge =
            (outResolved->batteryHealthCode == TB376FC_PWR_BATT_HEALTH_OVERHEAT) ||
            (outResolved->batteryHealthCode == TB376FC_PWR_BATT_HEALTH_COLD) ||
            (outResolved->batteryHealthCode == TB376FC_PWR_BATT_HEALTH_DEAD) ||
            (outResolved->batteryHealthCode == TB376FC_PWR_BATT_HEALTH_OVERVOLTAGE);
        const bool isChg = extConn && (battmgr->chargeStatus == 1U) && (soc < 100U || outResolved->amperageMa > 0);
        const bool isFull = extConn && ((battmgr->chargeStatus == 4U) || (soc >= 100U && !isChg && outResolved->amperageMa >= 0));

        outResolved->externalConnected = extConn;
        outResolved->externalChargeCapable = extConn && (negotiatedCurrMa >= 100U) && !healthBlocksCharge;
        outResolved->isCharging = isChg;
        outResolved->fullyCharged = isFull;
        outResolved->cycleCount = (battmgr->cycleCount > 10000U) ? 10000U : battmgr->cycleCount;

        const uint32_t ttfClamped = (battmgr->timeToFullMin > TB376FC_PWR_TIME_UNKNOWN_MIN)
                                        ? TB376FC_PWR_TIME_UNKNOWN_MIN
                                        : battmgr->timeToFullMin;
        const uint32_t tteClamped = (battmgr->timeToEmptyMin > TB376FC_PWR_TIME_UNKNOWN_MIN)
                                        ? TB376FC_PWR_TIME_UNKNOWN_MIN
                                        : battmgr->timeToEmptyMin;
        outResolved->avgTimeToFullMin = ttfClamped;
        outResolved->avgTimeToEmptyMin = tteClamped;
        outResolved->timeRemainingMin = static_cast<int32_t>(isChg ? ttfClamped : tteClamped);

        outResolved->chargingCurrentMa = (outResolved->amperageMa > 0)
                                             ? static_cast<uint32_t>(outResolved->amperageMa)
                                             : 0U;
        outResolved->chargingVoltageMv = outResolved->voltageMv;
        if (extConn && !isChg) {
            uint32_t ncr = TB376FC_PWR_NOTCHG_NONE;
            if (isFull) ncr |= TB376FC_PWR_NOTCHG_FULL;
            if (outResolved->batteryHealthCode == TB376FC_PWR_BATT_HEALTH_OVERHEAT) ncr |= TB376FC_PWR_NOTCHG_OVERHEAT;
            if (outResolved->batteryHealthCode == TB376FC_PWR_BATT_HEALTH_COLD) ncr |= TB376FC_PWR_NOTCHG_COLD;
            if (outResolved->batteryHealthCode == TB376FC_PWR_BATT_HEALTH_DEAD ||
                outResolved->batteryHealthCode == TB376FC_PWR_BATT_HEALTH_OVERVOLTAGE) {
                ncr |= TB376FC_PWR_NOTCHG_HEALTH_FAULT;
            }
            if (battmgr->chgCtrlEn != 0U && battmgr->chgCtrlEndThr > 0U &&
                (soc >= battmgr->chgCtrlEndThr ||
                 (battmgr->chgCtrlStartThr > 0U &&
                  battmgr->chgCtrlStartThr <= battmgr->chgCtrlEndThr &&
                  soc >= battmgr->chgCtrlStartThr))) {
                ncr |= TB376FC_PWR_NOTCHG_CHARGE_LIMIT;
            }
            if (ncr == TB376FC_PWR_NOTCHG_NONE) {
                ncr |= TB376FC_PWR_NOTCHG_ADSP_PAUSED;
            }
            outResolved->notChargingReason = ncr;
        }

        if (battmgr->hasTemp) {
            int32_t centiT = battmgr->tempCentiDegC;
            if (centiT == 0 && battmgr->tempDeciDegC != 0) {
                centiT = static_cast<int32_t>(static_cast<uint32_t>(battmgr->tempDeciDegC) * 10U);
            }
            const int32_t clamped = (centiT < -10000) ? -10000
                                    : ((centiT > 15000) ? 15000 : centiT);
            outResolved->temperatureValid = true;
            outResolved->temperatureCentiDegC = clamped;
        } else if (tsens != nullptr && tsens->valid) {
            const int32_t clamped = (tsens->avgDeciDegC < -1000) ? -1000
                                    : ((tsens->avgDeciDegC > 1500) ? 1500 : tsens->avgDeciDegC);
            outResolved->temperatureValid = true;
            outResolved->temperatureCentiDegC = static_cast<int32_t>(static_cast<uint32_t>(clamped) * 10U);
        }
    } else {
        // Live Read-Only SPMI VBAT (+ QBG_MAIN 0x074f IBAT when present) + USB VBUS + TSENS fallback
        outResolved->source = TB376FC_PWR_SRC_SPMI_RO;
        const uint32_t effVbatUv = spmi->ibatValid
                                       ? tb376fc_pwr_ir_compensate_vbat_uv(spmi->vbatUv, spmi->ibatMa, TB376FC_PWR_DEFAULT_RINT_MOHM)
                                       : spmi->vbatUv;
        const uint32_t soc = tb376fc_pwr_ocv_uv_to_soc_pct(effVbatUv);
        outResolved->currentCapacityPct = soc;
        outResolved->currentCapacityCentiPct = soc * 100U;
        outResolved->appleRawCurrentMah = static_cast<uint32_t>(
            (static_cast<uint64_t>(soc) * static_cast<uint64_t>(TB376FC_PWR_PACK_FULL_MAH) + 50ULL) / 100ULL);
        outResolved->voltageMv = static_cast<uint32_t>((static_cast<uint64_t>(spmi->vbatUv) + 500ULL) / 1000ULL);
        outResolved->bootVoltageMv = (bootVoltageMv > 0U) ? bootVoltageMv : outResolved->voltageMv;
        outResolved->amperageMa = spmi->ibatValid ? spmi->ibatMa : 0;
        outResolved->usbVbusMv = (spmi->vbusUv > 0U) ? clampMicroToMilli(spmi->vbusUv, 0U, 48000U) : 0U;
        outResolved->chargingCurrentMa = (outResolved->amperageMa > 0)
                                             ? static_cast<uint32_t>(outResolved->amperageMa)
                                             : 0U;
        outResolved->chargingVoltageMv = outResolved->voltageMv;
        outResolved->batteryHealthCode = (spmi->tempAlarmStage >= 2U)
                                             ? TB376FC_PWR_BATT_HEALTH_OVERHEAT
                                             : TB376FC_PWR_BATT_HEALTH_GOOD;

        const bool extConn = spmi->usbOnlineValid && spmi->usbOnline;
        outResolved->externalConnected = extConn;
        outResolved->externalChargeCapable = extConn && (outResolved->batteryHealthCode == TB376FC_PWR_BATT_HEALTH_GOOD);
        outResolved->isCharging = extConn && (soc < 100U);
        outResolved->fullyCharged = extConn && (soc >= 100U);
        if (extConn && !outResolved->isCharging && outResolved->fullyCharged) {
            outResolved->notChargingReason = TB376FC_PWR_NOTCHG_FULL;
        }

        if (tsens != nullptr && tsens->valid) {
            const int32_t clamped = (tsens->avgDeciDegC < -1000) ? -1000
                                    : ((tsens->avgDeciDegC > 3000) ? 3000 : tsens->avgDeciDegC);
            outResolved->temperatureValid = true;
            outResolved->temperatureCentiDegC = static_cast<int32_t>(static_cast<uint32_t>(clamped) * 10U);
        }
        if (extConn) {
            const uint32_t clampedVbusMv = (spmi->vbusUv >= TB376FC_PWR_VBUS_ONLINE_MIN_UV)
                                               ? clampMicroToMilli(spmi->vbusUv, 3000U, 48000U)
                                               : 5000U;
            classifyConnectedAdapter(false, TB376FC_PWR_USB_TYPE_UNKNOWN, 0U, clampedVbusMv, 1500U, false, outResolved);
        }
    }

    const bool draining = !outResolved->externalConnected && !outResolved->isCharging;
    outResolved->atWarnLevel = draining && (outResolved->currentCapacityPct <= TB376FC_PWR_WARN_SOC_PCT);
    outResolved->atCriticalLevel = draining &&
                                   ((outResolved->currentCapacityPct <= TB376FC_PWR_CRIT_SOC_PCT) ||
                                    (spmi != nullptr && (spmi->bclStatus & 0x04U) != 0U));

    uint32_t flags = 0x04U; // kIOPMBatteryInstalled (1 << 2)
    if (outResolved->externalConnected) flags |= 0x01U; // kIOPMACInstalled (1 << 0)
    if (outResolved->isCharging) flags |= 0x02U;        // kIOPMBatteryCharging (1 << 1)
    if (outResolved->atWarnLevel) flags |= 0x10U;       // kIOPMBatteryAtWarn (1 << 4)
    if (outResolved->atCriticalLevel) flags |= 0x20U;   // kIOPMBatteryDepleted (1 << 5)
    outResolved->legacyFlags = flags;
    return TB376FC_PWR_OK;
}

extern "C" int tb376fc_pwr_resolve_snapshot_filtered(
    const Tb376fcPwrSpmiSample *spmi,
    const Tb376fcPwrTsensSample *tsens,
    const Tb376fcPwrBattmgrState *battmgr,
    uint32_t bootVoltageMv,
    uint32_t elapsedMs,
    Tb376fcPwrSocFilter *filter,
    Tb376fcPwrResolvedStatus *outResolved) {
    const int rc = tb376fc_pwr_resolve_snapshot(spmi, tsens, battmgr, bootVoltageMv, outResolved);
    if (rc != TB376FC_PWR_OK || !filter || !outResolved->hardwarePresent) {
        return rc;
    }

    const uint32_t rawVbatUv = (outResolved->source == TB376FC_PWR_SRC_ADSP_BATTMGR && battmgr && battmgr->hasVoltage)
                                   ? battmgr->voltageNowUv
                                   : ((spmi && spmi->vbatValid) ? spmi->vbatUv : (outResolved->voltageMv * 1000U));
    const bool ibatValid = (outResolved->source == TB376FC_PWR_SRC_ADSP_BATTMGR)
                               ? (battmgr && battmgr->hasCurrent)
                               : (spmi && spmi->ibatValid);
    const int32_t ibatMa = outResolved->amperageMa;
    const bool adspSocValid = (outResolved->source == TB376FC_PWR_SRC_ADSP_BATTMGR) &&
                              (battmgr != nullptr) && battmgr->hasCapacity;
    const uint32_t filteredSoc = tb376fc_pwr_soc_filter_update(
        filter,
        outResolved->source,
        rawVbatUv,
        ibatValid,
        ibatMa,
        outResolved->externalConnected,
        adspSocValid,
        outResolved->currentCapacityPct,
        elapsedMs);

    if (outResolved->source == TB376FC_PWR_SRC_SPMI_RO && filteredSoc != outResolved->currentCapacityPct) {
        outResolved->currentCapacityPct = filteredSoc;
        outResolved->currentCapacityCentiPct = filteredSoc * 100U;
        outResolved->appleRawCurrentMah = static_cast<uint32_t>(
            (static_cast<uint64_t>(filteredSoc) * static_cast<uint64_t>(outResolved->appleRawMaxMah) + 50ULL) / 100ULL);
        outResolved->isCharging = outResolved->externalConnected && (filteredSoc < 100U);
        outResolved->fullyCharged = outResolved->externalConnected && (filteredSoc >= 100U);

        const bool draining = !outResolved->externalConnected && !outResolved->isCharging;
        outResolved->atWarnLevel = draining && (filteredSoc <= TB376FC_PWR_WARN_SOC_PCT);
        outResolved->atCriticalLevel = draining &&
                                       ((filteredSoc <= TB376FC_PWR_CRIT_SOC_PCT) ||
                                        (spmi != nullptr && (spmi->bclStatus & 0x04U) != 0U));
        uint32_t flags = 0x04U;
        if (outResolved->externalConnected) flags |= 0x01U;
        if (outResolved->isCharging) flags |= 0x02U;
        if (outResolved->atWarnLevel) flags |= 0x10U;
        if (outResolved->atCriticalLevel) flags |= 0x20U;
        outResolved->legacyFlags = flags;
    }
    return TB376FC_PWR_OK;
}

extern "C" void tb376fc_pwr_lifetime_init(Tb376fcPwrLifetimeState *lt) {
    if (!lt) {
        return;
    }
    zeroBytes(lt, sizeof(*lt));
}

extern "C" void tb376fc_pwr_lifetime_update(
    Tb376fcPwrLifetimeState *lt,
    const Tb376fcPwrResolvedStatus *st,
    uint32_t elapsedMs) {
    if (!lt || !st || !st->hardwarePresent) {
        return;
    }
    const uint32_t vmv = st->voltageMv;
    const uint32_t fcc = (st->appleRawMaxMah > 0U) ? st->appleRawMaxMah : TB376FC_PWR_PACK_FULL_MAH;
    const uint32_t chgMa = (st->amperageMa > 0) ? static_cast<uint32_t>(st->amperageMa) : 0U;
    const int32_t disMa = (st->amperageMa < 0) ? st->amperageMa : 0;

    if (!lt->initialized) {
        lt->initialized = true;
        lt->cycleCountLastQmax = st->cycleCount;
        lt->maxPackVoltageMv = vmv;
        lt->minPackVoltageMv = vmv;
        lt->maxChargeCurrentMa = chgMa;
        lt->maxDischargeCurrentMa = disMa;
        lt->maxFccMah = fcc;
        lt->minFccMah = fcc;
    } else {
        if (st->cycleCount > lt->cycleCountLastQmax) {
            lt->cycleCountLastQmax = st->cycleCount;
        }
        if (vmv > lt->maxPackVoltageMv) {
            lt->maxPackVoltageMv = vmv;
        }
        if (vmv > 0U && (lt->minPackVoltageMv == 0U || vmv < lt->minPackVoltageMv)) {
            lt->minPackVoltageMv = vmv;
        }
        if (chgMa > lt->maxChargeCurrentMa) {
            lt->maxChargeCurrentMa = chgMa;
        }
        if (disMa < lt->maxDischargeCurrentMa) {
            lt->maxDischargeCurrentMa = disMa;
        }
        if (fcc > lt->maxFccMah) {
            lt->maxFccMah = fcc;
        }
        if (fcc > 0U && (lt->minFccMah == 0U || fcc < lt->minFccMah)) {
            lt->minFccMah = fcc;
        }
    }

    if (st->temperatureValid) {
        const int32_t deciC = st->temperatureCentiDegC / 10;
        if (!lt->hasTemp) {
            lt->hasTemp = true;
            lt->maxTempDeciDegC = deciC;
            lt->minTempDeciDegC = deciC;
            lt->avgTempDeciDegC = deciC;
            lt->tempSamples = 1U;
            lt->tempSumDeciDegC = static_cast<int64_t>(deciC);
        } else {
            if (deciC > lt->maxTempDeciDegC) {
                lt->maxTempDeciDegC = deciC;
            }
            if (deciC < lt->minTempDeciDegC) {
                lt->minTempDeciDegC = deciC;
            }
            if (lt->tempSamples < UINT32_MAX) {
                lt->tempSamples += 1U;
                lt->tempSumDeciDegC = static_cast<int64_t>(
                    static_cast<uint64_t>(lt->tempSumDeciDegC) +
                    static_cast<uint64_t>(static_cast<int64_t>(deciC)));
            }
            lt->avgTempDeciDegC = static_cast<int32_t>(
                lt->tempSumDeciDegC / static_cast<int64_t>(lt->tempSamples));
        }
    }

    if (elapsedMs > 0U) {
        const uint64_t addMs = static_cast<uint64_t>(elapsedMs);
        if (lt->operatingMsAccum <= UINT64_MAX - addMs) {
            lt->operatingMsAccum += addMs;
        }
        const uint64_t mins = lt->operatingMsAccum / 60000ULL;
        lt->totalOperatingTimeMin = (mins > static_cast<uint64_t>(UINT32_MAX))
                                        ? UINT32_MAX
                                        : static_cast<uint32_t>(mins);
    }
}

extern "C" uint32_t tb376fc_pwr_adapter_power_tier(uint32_t adapterWatts, bool externalConnected) {
    if (!externalConnected || adapterWatts == 0U) {
        return 0U;
    }
    if (adapterWatts <= TB376FC_PWR_SLOW_CHARGE_MAX_WATTS) {
        return 1U;
    }
    if (adapterWatts < TB376FC_PWR_FAST_CHARGE_MIN_WATTS) {
        return 2U;
    }
    if (adapterWatts < 30U) {
        return 3U;
    }
    return 4U;
}

extern "C" int tb376fc_pwr_build_iopm_model_ex(
    const Tb376fcPwrResolvedStatus *resolved,
    const Tb376fcPwrLifetimeState *lifetime,
    Tb376fcPwrIopmPropertyModel *outModel) {
    if (!resolved || !outModel) {
        return TB376FC_PWR_ERR_ARG;
    }
    zeroBytes(outModel, sizeof(*outModel));
    outModel->externalConnected = resolved->externalConnected;
    outModel->externalChargeCapable = resolved->externalChargeCapable;
    outModel->isCharging = resolved->isCharging;
    outModel->fullyCharged = resolved->fullyCharged;
    outModel->stateOfChargePct = resolved->currentCapacityPct;
    outModel->avgTimeToEmptyMin = resolved->avgTimeToEmptyMin;
    outModel->avgTimeToFullMin = resolved->avgTimeToFullMin;
    outModel->chargerChargingCurrentMa = resolved->chargingCurrentMa;
    outModel->chargerChargingVoltageMv = resolved->chargingVoltageMv;
    outModel->chargerNotChargingReason = resolved->notChargingReason;
    outModel->chargerSlowChargingReason = resolved->slowChargingReason;
    outModel->chargerLimitEn = resolved->chargeLimitEn;
    outModel->chargerLimitStartPct = resolved->chargeLimitStartPct;
    outModel->chargerLimitEndPct = resolved->chargeLimitEndPct;
    outModel->chargerPumpPresent = resolved->chargePumpPresent ? 1U : 0U;
    copyCString(
        outModel->batteryHealth,
        sizeof(outModel->batteryHealth),
        tb376fc_pwr_health_to_string(resolved->batteryHealthCode));

    // Read-only BatteryData / DesignCycleCount9C / BatteryHealthData / LifetimeData (24A446 BatteryUI)
    const uint32_t designMah = (resolved->designCapacityMah > 0U)
                                   ? resolved->designCapacityMah
                                   : TB376FC_PWR_PACK_DESIGN_MAH;
    const uint32_t fullMah = (resolved->appleRawMaxMah > 0U)
                                 ? resolved->appleRawMaxMah
                                 : TB376FC_PWR_PACK_FULL_MAH;
    uint32_t maxCapPct = static_cast<uint32_t>(
        (static_cast<uint64_t>(fullMah) * 100ULL + static_cast<uint64_t>(designMah / 2U)) /
        static_cast<uint64_t>(designMah));
    if (maxCapPct > 100U) {
        maxCapPct = 100U;
    }
    outModel->designCycleCount9C = TB376FC_PWR_DESIGN_CYCLE_COUNT;
    outModel->batteryDataDesignCapacityMah = designMah;
    outModel->batteryDataCycleCount = resolved->cycleCount;
    outModel->batteryDataManufactureDate = TB376FC_PWR_PACK_MFG_DATE_SBS;
    outModel->batteryDataDateOfFirstUse = 0U;
    outModel->batteryDataChemId = TB376FC_PWR_PACK_CHEM_ID;
    outModel->batteryDataCellVoltageMv = resolved->voltageMv;
    outModel->batteryDataQmaxMah = fullMah;
    outModel->batteryHealthMaxCapacityPct = maxCapPct;
    outModel->batteryHealthServiceOption = (resolved->batteryHealthCode == TB376FC_PWR_BATT_HEALTH_DEAD) ? 1U : 0U;
    outModel->batteryHealthServiceFlags = 0U;
    copyCString(outModel->batterySerial, sizeof(outModel->batterySerial), "TB376FC-BAT0");

    if (lifetime != nullptr && lifetime->initialized) {
        copyBytes(&outModel->lifetime, lifetime, sizeof(outModel->lifetime));
    } else if (resolved->hardwarePresent) {
        tb376fc_pwr_lifetime_init(&outModel->lifetime);
        tb376fc_pwr_lifetime_update(&outModel->lifetime, resolved, 0U);
    }

    if (resolved->externalConnected) {
        outModel->hasAdapterDetails = true;
        outModel->hasRawAdapterDetails = true;
        outModel->hasBestAdapterIndex = true;
        outModel->bestAdapterIndex = 0;
        outModel->adapterInfo = resolved->adapterFamilyCode;
        outModel->adapterFamilyCode = resolved->adapterFamilyCode;
        outModel->adapterId = resolved->adapterId;
        outModel->adapterWatts = resolved->adapterWatts;
        outModel->adapterVoltageMv = resolved->adapterVoltageMv;
        outModel->adapterCurrentMa = resolved->adapterCurrentMa;
        outModel->adapterPowerTier = tb376fc_pwr_adapter_power_tier(resolved->adapterWatts, true);
        outModel->adapterIsWireless = false;
        outModel->adapterSharedSource = false;
        outModel->adapterFastCharge = resolved->fastCharge;
        copyCString(outModel->adapterDescription, sizeof(outModel->adapterDescription), resolved->adapterDescription);
        copyCString(outModel->adapterSerial, sizeof(outModel->adapterSerial), "TB376FC-USB");

        if (resolved->adapterFamilyCode == TB376FC_PWR_IOPS_FAMILY_USBC_PD) {
            copyCString(outModel->adapterManufacturer, sizeof(outModel->adapterManufacturer), "USB-C PD");
            if (resolved->adapterWatts >= 40U) {
                copyCString(outModel->adapterName, sizeof(outModel->adapterName), "USB-C PD 45W Adapter");
            } else if (resolved->adapterWatts >= 27U) {
                copyCString(outModel->adapterName, sizeof(outModel->adapterName), "USB-C PD 30W Adapter");
            } else if (resolved->adapterWatts >= TB376FC_PWR_FAST_CHARGE_MIN_WATTS) {
                copyCString(outModel->adapterName, sizeof(outModel->adapterName), "USB-C PD 20W Adapter");
            } else {
                copyCString(outModel->adapterName, sizeof(outModel->adapterName), "USB-C PD Adapter");
            }
        } else if (resolved->adapterFamilyCode == TB376FC_PWR_IOPS_FAMILY_USB_HOST) {
            copyCString(outModel->adapterManufacturer, sizeof(outModel->adapterManufacturer), "USB Host");
            copyCString(outModel->adapterName, sizeof(outModel->adapterName), "USB Host Port");
        } else {
            copyCString(outModel->adapterManufacturer, sizeof(outModel->adapterManufacturer), "USB");
            copyCString(outModel->adapterName, sizeof(outModel->adapterName),
                        resolved->fastCharge ? "USB Fast Charger" : "USB Power Adapter");
        }

        // Populate verified 24A446 UsbHvcMenu [{Index, MaxVoltage, MaxCurrent}] + UsbHvcHvcIndex
        const uint32_t vmv = resolved->adapterVoltageMv;
        const uint32_t cma = resolved->adapterCurrentMa;
        if (vmv > 0U && cma > 0U) {
            uint32_t cnt = 0U;
            if (resolved->adapterFamilyCode == TB376FC_PWR_IOPS_FAMILY_USBC_PD && vmv >= 8500U) {
                const uint32_t v5Ma = (cma < 1500U) ? 1500U : ((cma > 3000U) ? 3000U : cma);
                outModel->usbHvcMenu[cnt] = {cnt, 5000U, v5Ma};
                cnt++;
                if (vmv >= 17500U) {
                    outModel->usbHvcMenu[cnt] = {cnt, 9000U, 3000U};
                    cnt++;
                    outModel->usbHvcMenu[cnt] = {cnt, 15000U, 3000U};
                    cnt++;
                    outModel->usbHvcMenu[cnt] = {cnt, vmv, cma};
                    cnt++;
                } else if (vmv >= 11500U) {
                    const uint32_t v9Ma = (cma > 3000U) ? 3000U : cma;
                    outModel->usbHvcMenu[cnt] = {cnt, 9000U, v9Ma};
                    cnt++;
                    outModel->usbHvcMenu[cnt] = {cnt, vmv, cma};
                    cnt++;
                } else {
                    outModel->usbHvcMenu[cnt] = {cnt, vmv, cma};
                    cnt++;
                }
            } else {
                outModel->usbHvcMenu[cnt] = {0U, vmv, cma};
                cnt++;
            }
            outModel->usbHvcCount = cnt;
            outModel->usbHvcIndex = static_cast<int32_t>(cnt - 1U);
        } else {
            outModel->usbHvcCount = 0U;
            outModel->usbHvcIndex = -1;
        }
    } else {
        outModel->hasAdapterDetails = false;
        outModel->hasRawAdapterDetails = false;
        outModel->hasBestAdapterIndex = false;
        outModel->bestAdapterIndex = -1;
        outModel->adapterInfo = TB376FC_PWR_IOPS_FAMILY_DISCONNECTED;
        outModel->adapterFamilyCode = TB376FC_PWR_IOPS_FAMILY_DISCONNECTED;
        outModel->adapterPowerTier = 0U;
        outModel->usbHvcCount = 0U;
        outModel->usbHvcIndex = -1;
    }
    return TB376FC_PWR_OK;
}

extern "C" int tb376fc_pwr_build_iopm_model(
    const Tb376fcPwrResolvedStatus *resolved,
    Tb376fcPwrIopmPropertyModel *outModel) {
    return tb376fc_pwr_build_iopm_model_ex(resolved, nullptr, outModel);
}

extern "C" int tb376fc_pwr_run_probe_ro(
    const Tb376fcPwrSpmiOps *spmiOps,
    const Tb376fcPwrTsensOps *tsensOps,
    Tb376fcPwrProbeReport *outReport) {
    if (!spmiOps || !outReport) {
        return TB376FC_PWR_ERR_ARG;
    }
    zeroBytes(outReport, sizeof(*outReport));

    Tb376fcPwrSpmiArbiter arb;
    zeroBytes(&arb, sizeof(arb));
    int spmiRc = tb376fc_pwr_spmi_init(spmiOps, &arb);
    if (spmiRc == TB376FC_PWR_OK) {
        spmiRc = tb376fc_pwr_spmi_sample_ro(spmiOps, &arb, &outReport->spmi);
    }
    outReport->readonlyViolationCount = arb.readonlyViolationCount;

    if (tsensOps != nullptr) {
        (void)tb376fc_pwr_tsens_sample_ro(tsensOps, &outReport->tsens);
    }

    const int resRc = tb376fc_pwr_resolve_snapshot(
        &outReport->spmi,
        outReport->tsens.valid ? &outReport->tsens : nullptr,
        nullptr,
        0U,
        &outReport->resolved);
    outReport->status = (spmiRc != TB376FC_PWR_OK) ? spmiRc : resRc;
    return outReport->status;
}

#ifndef TB376FC_PWR_HOST_TEST

extern "C" {
bool tb376fc_pwr_ensure_registered(void);

// Weak fallback hooks for shared ADSP GLINK bridge (strong definitions live in Tb376fcAudio).
// Allows Tb376fcSmartBattery to link cleanly both WITH and WITHOUT Tb376fcAudio.
__attribute__((weak)) bool tb376fc_audio_glink_is_ready(void) {
    return false;
}
__attribute__((weak)) int tb376fc_audio_glink_open_channel(const char *channel_name, uint16_t *out_lcid) {
    (void)channel_name;
    if (out_lcid) *out_lcid = 0U;
    return -22;
}
__attribute__((weak)) int tb376fc_audio_glink_send(uint16_t lcid, const void *payload, uint32_t payload_len) {
    (void)lcid;
    (void)payload;
    (void)payload_len;
    return -22;
}
__attribute__((weak)) int tb376fc_audio_glink_recv(
    uint16_t lcid,
    void *out_buf,
    uint32_t out_cap,
    uint32_t *out_len) {
    (void)lcid;
    (void)out_buf;
    (void)out_cap;
    if (out_len) *out_len = 0U;
    return -2;
}

// Weak hook for haptics RO SPMI probe (strong export lives in Tb376fcHaptics).
__attribute__((weak)) int tb376fc_vib_probe_run(void) {
    return -19;
}
// Weak hooks for Camera & microSD subsystems (strong exports in companion drivers).
__attribute__((weak)) int tb376fc_camera_start(void) {
    return -19;
}
__attribute__((weak)) void tb376fc_camera_will_sleep(void) {}
__attribute__((weak)) int tb376fc_sdcard_start(void) {
    return -19;
}
__attribute__((weak, noinline)) void tb376fc_audio_notify_wake(void) {}
__attribute__((weak, noinline)) void tb376fc_usb_otg_notify_wake(void) {}

// Weak-imported subsystem telemetry globals (strong exports across sibling drivers;
// guarded by (&sym != nullptr) so standalone links resolve cleanly with +0 B __DATA).
extern volatile uint32_t tb376fc_display_panel_powered __attribute__((weak_import));
extern volatile uint32_t tb376fc_display_dcs_asleep __attribute__((weak_import));
extern volatile uint32_t tb376fc_display_dsi_ulps __attribute__((weak_import));
extern volatile uint32_t tb376fc_dfps_active_hz __attribute__((weak_import));
extern volatile uint32_t tb376fc_s2idle_current_state __attribute__((weak_import));
extern volatile uint32_t tb376fc_epss_row0_active __attribute__((weak_import));
extern volatile uint32_t tb376fc_iris_vpu_fw_booted __attribute__((weak_import));
extern volatile uint64_t tb376fc_psci_pc_ok __attribute__((weak_import));
extern volatile uint64_t tb376fc_psci_pc_wake[8] __attribute__((weak_import));
extern volatile uint32_t tb376fc_usb_mode __attribute__((weak_import));
extern volatile uint32_t tb376fc_usb_connected __attribute__((weak_import));
extern volatile uint32_t tb376fc_usb_otg_host_active __attribute__((weak_import));

// Optional weak getter hooks for sibling archives without scalar telemetry exports yet (+0 B __DATA).
__attribute__((weak)) uint32_t tb376fc_gpu_get_pwr_telemetry(uint8_t *out_opp) {
    if (out_opp) *out_opp = 0U;
    return 0U;
}
__attribute__((weak)) uint32_t tb376fc_wifi_get_ps_active(void) {
    return 0U;
}
__attribute__((weak)) uint32_t tb376fc_usb_is_suspended(void) {
    return 2U;  // 2 = unhooked -> fallback to DWC3 connected/mode + OTG + VBUS
}
}  // extern "C"

namespace {

constexpr uint32_t kDefaultPollMs = 2000U;

constexpr uint64_t kTsensTmPhys[TB376FC_PWR_TSENS_COUNT] = {
    TB376FC_PWR_TSENS0_TM_PHYS,
    TB376FC_PWR_TSENS1_TM_PHYS,
    TB376FC_PWR_TSENS2_TM_PHYS,
    TB376FC_PWR_TSENS3_TM_PHYS,
};

constexpr uint64_t kTsensSrotPhys[TB376FC_PWR_TSENS_COUNT] = {
    TB376FC_PWR_TSENS0_SROT_PHYS,
    TB376FC_PWR_TSENS1_SROT_PHYS,
    TB376FC_PWR_TSENS2_SROT_PHYS,
    TB376FC_PWR_TSENS3_SROT_PHYS,
};

struct MappedWindow {
    uint64_t phys;
    uint64_t bytes;
    IODeviceMemory *mem;
    IOMemoryMap *map;
    uintptr_t virt;
};

struct XnuPwrHwContext {
    MappedWindow spmiCore;
    MappedWindow spmiObsrvr;
    MappedWindow tsensSrot[TB376FC_PWR_TSENS_COUNT];
    MappedWindow tsensTm[TB376FC_PWR_TSENS_COUNT];
};

bool mapRoWindow(uint64_t phys, uint64_t bytes, MappedWindow *out) {
    if (!out || bytes == 0ULL || tb376fc_pwr_is_forbidden_phys_range(phys, bytes)) {
        return false;
    }
    zeroBytes(out, sizeof(*out));
    out->phys = phys;
    out->bytes = bytes;
    out->mem = IODeviceMemory::withRange(
        static_cast<IOPhysicalAddress>(phys),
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
        out->virt = 0;
        OSSafeReleaseNULL(out->map);
        OSSafeReleaseNULL(out->mem);
        return false;
    }
    return true;
}

void unmapRoWindow(MappedWindow *w) {
    if (!w) {
        return;
    }
    w->virt = 0;
    OSSafeReleaseNULL(w->map);
    OSSafeReleaseNULL(w->mem);
}

int xnuSpmiCoreRead32(void *rawCtx, uint32_t offset, uint32_t *outVal) {
    const XnuPwrHwContext *hw = static_cast<const XnuPwrHwContext *>(rawCtx);
    if (!hw || !outVal || !hw->spmiCore.virt || (offset & 3U) != 0U || offset > hw->spmiCore.bytes - 4U) {
        return -1;
    }
    *outVal = *reinterpret_cast<volatile const uint32_t *>(hw->spmiCore.virt + offset);
    return 0;
}

int xnuSpmiObsrvrRead32(void *rawCtx, uint32_t offset, uint32_t *outVal) {
    const XnuPwrHwContext *hw = static_cast<const XnuPwrHwContext *>(rawCtx);
    if (!hw || !outVal || !hw->spmiObsrvr.virt || (offset & 3U) != 0U || offset > hw->spmiObsrvr.bytes - 4U) {
        return -1;
    }
    *outVal = *reinterpret_cast<volatile const uint32_t *>(hw->spmiObsrvr.virt + offset);
    return 0;
}

int xnuSpmiObsrvrWriteCmd32(void *rawCtx, uint32_t offset, uint32_t cmdVal) {
    const XnuPwrHwContext *hw = static_cast<const XnuPwrHwContext *>(rawCtx);
    if (!hw || !hw->spmiObsrvr.virt ||
        (offset & 0x1fU) != TB376FC_PWR_PMIC_ARB_CMD_OFF ||
        offset + 0x20U > hw->spmiObsrvr.bytes) {
        return -1;
    }
    if (tb376fc_pwr_spmi_validate_observer_cmd(cmdVal) != TB376FC_PWR_OK) {
        __atomic_fetch_add(&tb376fc_pwr_ro_violations, 1U, __ATOMIC_RELAXED);
        return -1;
    }
    *reinterpret_cast<volatile uint32_t *>(hw->spmiObsrvr.virt + offset) = cmdVal;
    return 0;
}

void xnuHwBarrier(void *rawCtx) {
    (void)rawCtx;
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

int xnuTsensSrotRead32(void *rawCtx, uint32_t ctrlIdx, uint32_t offset, uint32_t *outVal) {
    const XnuPwrHwContext *hw = static_cast<const XnuPwrHwContext *>(rawCtx);
    if (!hw || !outVal || ctrlIdx >= TB376FC_PWR_TSENS_COUNT || !hw->tsensSrot[ctrlIdx].virt ||
        (offset & 3U) != 0U || offset > 0x1fcU) {
        return -1;
    }
    *outVal = *reinterpret_cast<volatile const uint32_t *>(hw->tsensSrot[ctrlIdx].virt + offset);
    return 0;
}

int xnuTsensTmRead32(void *rawCtx, uint32_t ctrlIdx, uint32_t offset, uint32_t *outVal) {
    const XnuPwrHwContext *hw = static_cast<const XnuPwrHwContext *>(rawCtx);
    if (!hw || !outVal || ctrlIdx >= TB376FC_PWR_TSENS_COUNT || !hw->tsensTm[ctrlIdx].virt ||
        (offset & 3U) != 0U || offset > 0x1fcU) {
        return -1;
    }
    *outVal = *reinterpret_cast<volatile const uint32_t *>(hw->tsensTm[ctrlIdx].virt + offset);
    return 0;
}

IOPMPowerState sBatteryPowerStates[2] = {
    {kIOPMPowerStateVersion1, 0UL, 0UL, 0UL, 0UL, 0UL, 0UL, 0UL, 0UL, 0UL, 0UL, 0UL},
    {kIOPMPowerStateVersion1, kIOPMPowerOn, kIOPMPowerOn, kIOPMPowerOn, 0UL, 0UL, 0UL, 0UL, 0UL, 0UL, 0UL, 0UL},
};

}  // namespace

class Tb376fcSmartBattery;

namespace {
Tb376fcSmartBattery *gSmartBattery = nullptr;
uint32_t gSmartBatteryStartOnce = 0U;
uint32_t gSmartBatteryActiveUsers = 0U;
}  // namespace

class Tb376fcSmartBattery : public IOPMPowerSource {
    OSDeclareDefaultStructors(Tb376fcSmartBattery)

    XnuPwrHwContext hw_;
    Tb376fcPwrSpmiOps spmiOps_;
    Tb376fcPwrTsensOps tsensOps_;
    Tb376fcPwrSpmiArbiter arb_;
    Tb376fcPwrBattmgrState battmgr_;
    Tb376fcPwrSocFilter socFilter_;
    Tb376fcPwrTsensSample lastTsensSnap_;
    Tb376fcPwrFirewallPolicy fwPolicy_;
    Tb376fcPwrChgCtrlState chgCtrl_;
    Tb376fcPwrPollPolicyState pollPolicy_;
    Tb376fcPwrLifetimeState lifetime_;
    Tb376fcPwrPublishState publishState_;
    Tb376fcPwrGlinkSendFn glinkSend_{nullptr};
    void *glinkSendCtx_{nullptr};
    IOLock *lock_{nullptr};
    IOLock *publishLock_{nullptr};
    IOLock *wakeLock_{nullptr};
    thread_t pollThread_{nullptr};
    uint64_t snapshotSeq_{0ULL};
    uint64_t appliedSeq_{0ULL};
    uint32_t pollPeriodMs_{kDefaultPollMs};
    uint32_t bootVoltageMv_{0U};
    uint32_t stopping_{0U};
    uint32_t pollThreadExited_{1U};
    uint32_t wakeToken_{0U};
    uint32_t pendingUsbEdge_{0U};
    uint32_t pendingChgCtrlReset_{0U};
    uint16_t pmicGlinkLcid_{0U};
    uint16_t pmicGlinkOpenFailures_{0U};
    uint32_t battmgrSilentMs_{0U};
    uint32_t glinkPollCycles_{0U};
    uint32_t hbPollCounter_{0U};
    uint32_t lastHbSrc_{0U};
    uint32_t lastHbSoc_{255U};
    uint32_t lastChgLimLogPacked_{0xffffffffU};
    uint32_t standbyLogEnabled_{0U};
    uint32_t a1Tier_{0U};
    uint32_t unpluggedSessionSamples_{0U};
    uint32_t prevUsbConnected_{0U};
    uint32_t pendingLifetimeElapsedMs_{0U};
    uint64_t lastPsciPcOk_{0ULL};
    uint64_t lastPsciWakeTotal_{0ULL};
    uint8_t psciSnapValid_{0U};
    uint32_t forceSlowRefresh_{0U};

    const OSSymbol *fullyChargedKey_{nullptr};
    const OSSymbol *rawExtConnKey_{nullptr};
    const OSSymbol *rawCurrCapKey_{nullptr};
    const OSSymbol *rawMaxCapKey_{nullptr};
    const OSSymbol *nominalCapKey_{nullptr};
    const OSSymbol *designCapKey_{nullptr};
    const OSSymbol *rawVoltKey_{nullptr};
    const OSSymbol *bootVoltKey_{nullptr};
    const OSSymbol *instAmpKey_{nullptr};
    const OSSymbol *tempKey_{nullptr};
    const OSSymbol *virtTempKey_{nullptr};
    const OSSymbol *adapterDetailsKey_{nullptr};
    const OSSymbol *rawAdapterDetailsKey_{nullptr};
    const OSSymbol *bestAdapterIdxKey_{nullptr};
    const OSSymbol *chargerDataKey_{nullptr};
    const OSSymbol *batteryHealthKey_{nullptr};
    const OSSymbol *avgTteKey_{nullptr};
    const OSSymbol *avgTtfKey_{nullptr};
    const OSSymbol *socKey_{nullptr};
    const OSSymbol *deviceNameKey_{nullptr};
    const OSSymbol *batteryDataKey_{nullptr};
    const OSSymbol *lifetimeDataKey_{nullptr};
    const OSSymbol *designCycleCountKey_{nullptr};
    const OSSymbol *mfgDateKey_{nullptr};
    const OSSymbol *batteryHealthDataKey_{nullptr};
    OSSymbol *mfgSym_{nullptr};
    OSSymbol *modelSym_{nullptr};
    OSSymbol *serialSym_{nullptr};

    bool mapHardwareRo();
    void unmapHardwareRo();
    void setNumberProperty32(const OSSymbol *key, uint32_t val);
    void setSignedProperty32(const OSSymbol *key, int32_t val);
    void removePSProperty(const OSSymbol *key);
    void requestBattmgrRefreshUnlocked(Tb376fcPwrGlinkSendFn sendFn, void *sendCtx);
    bool drainAsyncGlinkNotify();
    void pollAdspBattmgrGlink(uint32_t elapsedMs);
    void applyChargeControlStep(bool parked);
    void recordStandbyTelemetry(const Tb376fcPwrResolvedStatus &st, const Tb376fcPwrTsensSample &tsens);
    void emitStandbyReconnectReport();
    void logHeartbeat(const Tb376fcPwrResolvedStatus &st, uint32_t rawOcvPct);
    void applyResolvedStatus(const Tb376fcPwrResolvedStatus &st, uint64_t seq);
    static void pollThreadEntry(void *arg, wait_result_t waitRes);
    void pollLoop();

public:
    bool init(void) override;
    void free(void) override;
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    IOReturn setPowerState(unsigned long powerStateOrdinal, IOService *whatDevice) override;
    void updateStatus(void) override;

    void setTemperature(int32_t centiDegC);
    int feedGlinkPacket(const void *pkt, size_t pktBytes);
    void setGlinkOnline(bool online, Tb376fcPwrGlinkSendFn sendFn, void *sendCtx);
    void wakePollThread();
    void notifyUsbEdgeWake();
};

OSDefineMetaClassAndStructors(Tb376fcSmartBattery, IOPMPowerSource)

bool Tb376fcSmartBattery::init(void) {
    if (!IOPMPowerSource::init()) {
        return false;
    }
    zeroBytes(&hw_, sizeof(hw_));
    zeroBytes(&spmiOps_, sizeof(spmiOps_));
    zeroBytes(&tsensOps_, sizeof(tsensOps_));
    zeroBytes(&arb_, sizeof(arb_));
    zeroBytes(&lastTsensSnap_, sizeof(lastTsensSnap_));
    tb376fc_pwr_firewall_policy_init_ro(&fwPolicy_);
    tb376fc_pwr_chg_ctrl_init_ro(&chgCtrl_);
    tb376fc_pwr_poll_policy_init(&pollPolicy_, kDefaultPollMs, false);
    tb376fc_pwr_lifetime_init(&lifetime_);
    tb376fc_pwr_publish_state_init(&publishState_);
    tb376fc_pwr_battmgr_init(&battmgr_);
    tb376fc_pwr_soc_filter_init(&socFilter_, TB376FC_PWR_DEFAULT_RINT_MOHM);
    glinkSend_ = nullptr;
    glinkSendCtx_ = nullptr;
    lock_ = nullptr;
    publishLock_ = nullptr;
    wakeLock_ = nullptr;
    pollThread_ = nullptr;
    snapshotSeq_ = 0ULL;
    appliedSeq_ = 0ULL;
    pollPeriodMs_ = kDefaultPollMs;
    bootVoltageMv_ = 0U;
    stopping_ = 0U;
    pollThreadExited_ = 1U;
    wakeToken_ = 0U;
    pendingUsbEdge_ = 0U;
    pendingChgCtrlReset_ = 0U;
    pmicGlinkLcid_ = 0U;
    pmicGlinkOpenFailures_ = 0U;
    battmgrSilentMs_ = 0U;
    glinkPollCycles_ = 0U;
    hbPollCounter_ = 0U;
    lastHbSrc_ = 0U;
    lastHbSoc_ = 255U;
    lastChgLimLogPacked_ = 0xffffffffU;
    standbyLogEnabled_ = 0U;
    a1Tier_ = 0U;
    unpluggedSessionSamples_ = 0U;
    prevUsbConnected_ = 0U;
    pendingLifetimeElapsedMs_ = 0U;
    lastPsciPcOk_ = 0ULL;
    lastPsciWakeTotal_ = 0ULL;
    psciSnapValid_ = 0U;
    forceSlowRefresh_ = 0U;

    fullyChargedKey_ = OSSymbol::withCString(kIOPMFullyChargedKey);
    rawExtConnKey_ = OSSymbol::withCString("AppleRawExternalConnected");
    rawCurrCapKey_ = OSSymbol::withCString("AppleRawCurrentCapacity");
    rawMaxCapKey_ = OSSymbol::withCString("AppleRawMaxCapacity");
    nominalCapKey_ = OSSymbol::withCString("NominalChargeCapacity");
    designCapKey_ = OSSymbol::withCString(kIOPMPSDesignCapacityKey);
    rawVoltKey_ = OSSymbol::withCString("AppleRawBatteryVoltage");
    bootVoltKey_ = OSSymbol::withCString("BootVoltage");
    instAmpKey_ = OSSymbol::withCString("InstantAmperage");
    tempKey_ = OSSymbol::withCString(kIOPMPSBatteryTemperatureKey);
    virtTempKey_ = OSSymbol::withCString("VirtualTemperature");
    adapterDetailsKey_ = OSSymbol::withCString(kIOPMPSAdapterDetailsKey);
    rawAdapterDetailsKey_ = OSSymbol::withCString("AppleRawAdapterDetails");
    bestAdapterIdxKey_ = OSSymbol::withCString("BestAdapterIndex");
    chargerDataKey_ = OSSymbol::withCString("ChargerData");
    batteryHealthKey_ = OSSymbol::withCString(kIOPMPSBatteryHealthKey);
    avgTteKey_ = OSSymbol::withCString("AvgTimeToEmpty");
    avgTtfKey_ = OSSymbol::withCString("AvgTimeToFull");
    socKey_ = OSSymbol::withCString("StateOfCharge");
    deviceNameKey_ = OSSymbol::withCString(kIOPMDeviceNameKey);
    batteryDataKey_ = OSSymbol::withCString("BatteryData");
    lifetimeDataKey_ = OSSymbol::withCString("LifetimeData");
    designCycleCountKey_ = OSSymbol::withCString("DesignCycleCount9C");
    mfgDateKey_ = OSSymbol::withCString(kIOPMPSManufactureDateKey);
    batteryHealthDataKey_ = OSSymbol::withCString("BatteryHealthData");
    mfgSym_ = const_cast<OSSymbol *>(OSSymbol::withCString("Lenovo"));
    modelSym_ = const_cast<OSSymbol *>(OSSymbol::withCString("TB376FC-PAKALASKU2-10200mAh"));
    serialSym_ = const_cast<OSSymbol *>(OSSymbol::withCString("TB376FC-BAT0"));
    return true;
}

void Tb376fcSmartBattery::free(void) {
    unmapHardwareRo();
    if (wakeLock_) {
        IOLockFree(wakeLock_);
        wakeLock_ = nullptr;
    }
    if (publishLock_) {
        IOLockFree(publishLock_);
        publishLock_ = nullptr;
    }
    if (lock_) {
        IOLockFree(lock_);
        lock_ = nullptr;
    }
    OSSafeReleaseNULL(fullyChargedKey_);
    OSSafeReleaseNULL(rawExtConnKey_);
    OSSafeReleaseNULL(rawCurrCapKey_);
    OSSafeReleaseNULL(rawMaxCapKey_);
    OSSafeReleaseNULL(nominalCapKey_);
    OSSafeReleaseNULL(designCapKey_);
    OSSafeReleaseNULL(rawVoltKey_);
    OSSafeReleaseNULL(bootVoltKey_);
    OSSafeReleaseNULL(instAmpKey_);
    OSSafeReleaseNULL(tempKey_);
    OSSafeReleaseNULL(virtTempKey_);
    OSSafeReleaseNULL(adapterDetailsKey_);
    OSSafeReleaseNULL(rawAdapterDetailsKey_);
    OSSafeReleaseNULL(bestAdapterIdxKey_);
    OSSafeReleaseNULL(chargerDataKey_);
    OSSafeReleaseNULL(batteryHealthKey_);
    OSSafeReleaseNULL(avgTteKey_);
    OSSafeReleaseNULL(avgTtfKey_);
    OSSafeReleaseNULL(socKey_);
    OSSafeReleaseNULL(deviceNameKey_);
    OSSafeReleaseNULL(batteryDataKey_);
    OSSafeReleaseNULL(lifetimeDataKey_);
    OSSafeReleaseNULL(designCycleCountKey_);
    OSSafeReleaseNULL(mfgDateKey_);
    OSSafeReleaseNULL(batteryHealthDataKey_);
    OSSafeReleaseNULL(mfgSym_);
    OSSafeReleaseNULL(modelSym_);
    OSSafeReleaseNULL(serialSym_);
    IOPMPowerSource::free();
}

bool Tb376fcSmartBattery::mapHardwareRo() {
    if (!mapRoWindow(TB376FC_PWR_SPMI_CORE_PHYS, TB376FC_PWR_SPMI_CORE_SIZE, &hw_.spmiCore) ||
        !mapRoWindow(TB376FC_PWR_SPMI_OBSRVR_PHYS, TB376FC_PWR_SPMI_OBSRVR_SIZE, &hw_.spmiObsrvr)) {
        unmapHardwareRo();
        return false;
    }
    for (uint32_t i = 0U; i < TB376FC_PWR_TSENS_COUNT; ++i) {
        (void)mapRoWindow(kTsensSrotPhys[i], TB376FC_PWR_TSENS_MAP_BYTES, &hw_.tsensSrot[i]);
        (void)mapRoWindow(kTsensTmPhys[i], TB376FC_PWR_TSENS_MAP_BYTES, &hw_.tsensTm[i]);
    }
    spmiOps_.ctx = &hw_;
    spmiOps_.coreRead32 = xnuSpmiCoreRead32;
    spmiOps_.obsrvrRead32 = xnuSpmiObsrvrRead32;
    spmiOps_.obsrvrWriteCmd32 = xnuSpmiObsrvrWriteCmd32;
    spmiOps_.barrier = xnuHwBarrier;

    tsensOps_.ctx = &hw_;
    tsensOps_.srotRead32 = xnuTsensSrotRead32;
    tsensOps_.tmRead32 = xnuTsensTmRead32;
    return true;
}

void Tb376fcSmartBattery::unmapHardwareRo() {
    for (uint32_t i = 0U; i < TB376FC_PWR_TSENS_COUNT; ++i) {
        unmapRoWindow(&hw_.tsensTm[i]);
        unmapRoWindow(&hw_.tsensSrot[i]);
    }
    unmapRoWindow(&hw_.spmiObsrvr);
    unmapRoWindow(&hw_.spmiCore);
}

void Tb376fcSmartBattery::setNumberProperty32(const OSSymbol *key, uint32_t val) {
    if (!key) return;
    OSNumber *n = OSNumber::withNumber(static_cast<uint64_t>(val), 32U);
    if (n) {
        setPSProperty(key, n);
        n->release();
    }
}

void Tb376fcSmartBattery::setSignedProperty32(const OSSymbol *key, int32_t val) {
    if (!key) return;
    OSNumber *n = OSNumber::withNumber(static_cast<uint64_t>(static_cast<uint32_t>(val)), 32U);
    if (n) {
        setPSProperty(key, n);
        n->release();
    }
}

void Tb376fcSmartBattery::removePSProperty(const OSSymbol *key) {
    if (!key) return;
    if (properties && properties->getObject(key) != nullptr) {
        properties->removeObject(key);
        settingsChangedSinceUpdate = true;
    }
    removeProperty(key);
}

void Tb376fcSmartBattery::setTemperature(int32_t centiDegC) {
    setSignedProperty32(tempKey_, centiDegC);
    setSignedProperty32(virtTempKey_, centiDegC);
}

void Tb376fcSmartBattery::wakePollThread() {
    if (!wakeLock_) {
        return;
    }
    IOLockLock(wakeLock_);
    __atomic_store_n(&wakeToken_, 1U, __ATOMIC_RELEASE);
    IOLockWakeup(wakeLock_, &wakeToken_, false);
    IOLockUnlock(wakeLock_);
}

void Tb376fcSmartBattery::notifyUsbEdgeWake() {
    __atomic_store_n(&pendingUsbEdge_, 1U, __ATOMIC_RELEASE);
    wakePollThread();
}

void Tb376fcSmartBattery::requestBattmgrRefreshUnlocked(Tb376fcPwrGlinkSendFn sendFn, void *sendCtx) {
    if (!sendFn) {
        return;
    }
    static_assert(Tb376fcPwrCompileTimeFirewall<TB376FC_PWR_OP_BC_BATT_STATUS_GET, 0U>::kReadOnlyGet,
                  "BC_BATT_STATUS_GET must be RO");
    static_assert(Tb376fcPwrCompileTimeFirewall<TB376FC_PWR_OP_BC_USB_STATUS_GET, 0U>::kReadOnlyGet,
                  "BC_USB_STATUS_GET must be RO");
    static const uint32_t kBattProps[] = {
        TB376FC_PWR_BC_BATT_STATUS,
        TB376FC_PWR_BC_BATT_HEALTH,
        TB376FC_PWR_BC_BATT_CAPACITY,
        TB376FC_PWR_BC_BATT_VOLT_OCV,
        TB376FC_PWR_BC_BATT_VOLT_NOW,
        TB376FC_PWR_BC_BATT_CURR_NOW,
        TB376FC_PWR_BC_BATT_TEMP,
        TB376FC_PWR_BC_BATT_CHG_COUNTER,
        TB376FC_PWR_BC_BATT_CYCLE_COUNT,
        TB376FC_PWR_BC_BATT_CHG_FULL,
        TB376FC_PWR_BC_BATT_CHG_FULL_DESIGN,
    };
    uint8_t req[24];
    uint32_t reqLen = 0U;
    for (size_t i = 0U; i < sizeof(kBattProps) / sizeof(kBattProps[0]); ++i) {
        if (tb376fc_pwr_battmgr_build_query(
                TB376FC_PWR_OP_BC_BATT_STATUS_GET, 0U, kBattProps[i], req, sizeof(req), &reqLen) == TB376FC_PWR_OK &&
            tb376fc_pwr_firewall_validate_packet(&fwPolicy_, req, reqLen) == TB376FC_PWR_OK) {
            (void)sendFn(sendCtx, req, reqLen);
        }
    }
    static const uint32_t kUsbProps[] = {
        TB376FC_PWR_BC_USB_ONLINE,
        TB376FC_PWR_BC_USB_VOLT_NOW,
        TB376FC_PWR_BC_USB_VOLT_MAX,
        TB376FC_PWR_BC_USB_CURR_MAX,
        TB376FC_PWR_BC_USB_REAL_TYPE,
        TB376FC_PWR_BC_USB_ADAP_TYPE,
    };
    for (size_t i = 0U; i < sizeof(kUsbProps) / sizeof(kUsbProps[0]); ++i) {
        if (tb376fc_pwr_battmgr_build_query(
                TB376FC_PWR_OP_BC_USB_STATUS_GET, 0U, kUsbProps[i], req, sizeof(req), &reqLen) == TB376FC_PWR_OK &&
            tb376fc_pwr_firewall_validate_packet(&fwPolicy_, req, reqLen) == TB376FC_PWR_OK) {
            (void)sendFn(sendCtx, req, reqLen);
        }
    }
}

bool Tb376fcSmartBattery::drainAsyncGlinkNotify() {
    // Non-blocking side-channel RX peek for instant (<250 ms) 0x0007 BC_NOTIFY_IND plug/unplug handling
    if (pmicGlinkLcid_ == 0U || !tb376fc_audio_glink_is_ready()) {
        return false;
    }
    uint8_t rxBuf[256];
    bool needRefresh = false;
    for (uint32_t p = 0U; p < 16U; ++p) {
        uint32_t rxLen = 0U;
        if (tb376fc_audio_glink_recv(pmicGlinkLcid_, rxBuf, sizeof(rxBuf), &rxLen) != 0 || rxLen == 0U) {
            break;
        }
        IOLockLock(lock_);
        const uint32_t prevNotif = battmgr_.notifyCount;
        const int rc = tb376fc_pwr_battmgr_decode_packet(&battmgr_, rxBuf, rxLen);
        const bool isNewNotif = (rc == TB376FC_PWR_OK) && (battmgr_.notifyCount != prevNotif);
        const uint32_t code = battmgr_.lastNotifyCode;
        IOLockUnlock(lock_);
        if (isNewNotif) {
            __atomic_fetch_add(&tb376fc_pwr_notify_count, 1U, __ATOMIC_RELAXED);
            if (code == TB376FC_PWR_NOTIFY_USB_PLUGIN) {
                __atomic_store_n(&pendingUsbEdge_, 1U, __ATOMIC_RELEASE);
            }
            if (tb376fc_pwr_battmgr_notify_needs_refresh(code)) {
                needRefresh = true;
                __atomic_store_n(&forceSlowRefresh_, 1U, __ATOMIC_RELEASE);
            }
        }
    }
    return needRefresh;
}

void Tb376fcSmartBattery::pollAdspBattmgrGlink(uint32_t elapsedMs) {
    // STRICT LOCK HIERARCHY: NEVER hold lock_ while calling tb376fc_audio_glink_*!
    static_assert(Tb376fcPwrCompileTimeFirewall<TB376FC_PWR_OP_BC_BATT_STATUS_GET, 0U>::kReadOnlyGet,
                  "0x0030 GET must be RO");
    static_assert(Tb376fcPwrCompileTimeFirewall<TB376FC_PWR_OP_BC_USB_STATUS_GET, 0U>::kReadOnlyGet,
                  "0x0032 GET must be RO");
    static_assert(Tb376fcPwrCompileTimeFirewall<TB376FC_PWR_OP_TN_OEM_STATUS_GET, 0U>::kReadOnlyGet,
                  "0x0060 GET must be RO");

    if (!tb376fc_audio_glink_is_ready()) {
        if (pmicGlinkLcid_ != 0U) {
            pmicGlinkLcid_ = 0U;
            tb376fc_pwr_chg_ctrl_reset_applied(&chgCtrl_);
            fwPolicy_.currentStartThr = 0U;
            fwPolicy_.currentEndThr = 0U;
            IOLockLock(lock_);
            battmgr_.online = false;
            IOLockUnlock(lock_);
        }
        return;
    }

    if (pmicGlinkLcid_ == 0U) {
        uint16_t lcid = 0U;
        const int orc = tb376fc_audio_glink_open_channel(TB376FC_PWR_GLINK_CH_PMIC_RTR, &lcid);
        if (orc == 0 && lcid != 0U) {
            pmicGlinkLcid_ = lcid;
            pmicGlinkOpenFailures_ = 0U;
            battmgrSilentMs_ = 0U;
            glinkPollCycles_ = 0U;
            tb376fc_pwr_chg_ctrl_reset_applied(&chgCtrl_);
            fwPolicy_.currentStartThr = 0U;
            fwPolicy_.currentEndThr = 0U;
            IOLog("[tb376fc-pwr] ADSP GLINK '%s' open lcid=%u (RO 0x0030/32/60 + 0x0007)\n",
                  TB376FC_PWR_GLINK_CH_PMIC_RTR, static_cast<unsigned>(lcid));
        } else {
            pmicGlinkOpenFailures_++;
            if (pmicGlinkOpenFailures_ == 1U || (pmicGlinkOpenFailures_ % 10U) == 0U) {
                IOLog("[tb376fc-pwr] waiting for ADSP GLINK '%s' (rc=%d tries=%u)\n",
                      TB376FC_PWR_GLINK_CH_PMIC_RTR, orc, static_cast<unsigned>(pmicGlinkOpenFailures_));
            }
            return;
        }
    }

    // Strictly Read-Only 0x0030 (BATT), 0x0032 (USB-PD/PPS), and 0x0060 (Tinno/Lenovo OEM) queries
    static const uint32_t kFastBattProps[] = {
        TB376FC_PWR_BC_BATT_CAPACITY,
        TB376FC_PWR_BC_BATT_STATUS,
        TB376FC_PWR_BC_BATT_HEALTH,
        TB376FC_PWR_BC_BATT_CHG_TYPE,
        TB376FC_PWR_BC_BATT_VOLT_NOW,
        TB376FC_PWR_BC_BATT_VOLT_OCV,
        TB376FC_PWR_BC_BATT_CURR_NOW,
        TB376FC_PWR_BC_BATT_TEMP,
        TB376FC_PWR_BC_BATT_CHG_COUNTER,
        TB376FC_PWR_BC_BATT_POWER_NOW,
    };
    static const uint32_t kSlowBattProps[] = {
        TB376FC_PWR_BC_BATT_SOH,
        TB376FC_PWR_BC_BATT_VOLT_MAX,
        TB376FC_PWR_BC_BATT_CHG_CTRL_LIM,
        TB376FC_PWR_BC_BATT_CHG_CTRL_LIM_MAX,
        TB376FC_PWR_BC_BATT_CYCLE_COUNT,
        TB376FC_PWR_BC_BATT_CHG_FULL,
        TB376FC_PWR_BC_BATT_CHG_FULL_DESIGN,
        TB376FC_PWR_BC_BATT_TTE_AVG,
        TB376FC_PWR_BC_BATT_TTF_AVG,
        TB376FC_PWR_BC_BATT_CHG_CTRL_EN,
        TB376FC_PWR_BC_BATT_CHG_CTRL_START_THR,
        TB376FC_PWR_BC_BATT_CHG_CTRL_END_THR,
    };
    static const uint32_t kFastUsbProps[] = {
        TB376FC_PWR_BC_USB_ONLINE,
        TB376FC_PWR_BC_USB_VOLT_NOW,
        TB376FC_PWR_BC_USB_VOLT_MAX,
        TB376FC_PWR_BC_USB_CURR_NOW,
        TB376FC_PWR_BC_USB_CURR_MAX,
        TB376FC_PWR_BC_USB_INPUT_CURR_LIMIT,
        TB376FC_PWR_BC_USB_REAL_TYPE,
        TB376FC_PWR_BC_USB_ADAP_TYPE,
    };
    static const uint32_t kFastOemProps[] = {
        TB376FC_PWR_TN_OEM_CP_EXIST,
        TB376FC_PWR_TN_OEM_IBUS,
    };
    static const uint32_t kSlowOemProps[] = {
        TB376FC_PWR_TN_OEM_SOH,
        TB376FC_PWR_TN_OEM_CHG_FV,
        TB376FC_PWR_TN_OEM_ABNORMAL_STATE,
    };

    uint8_t req[24];
    uint32_t reqLen = 0U;
    uint32_t sentCnt = 0U;
    const bool querySlow =
        (__atomic_exchange_n(&forceSlowRefresh_, 0U, __ATOMIC_ACQ_REL) != 0U) ||
        (glinkPollCycles_ == 0U) || ((glinkPollCycles_ % 15U) == 0U);
    glinkPollCycles_++;

    auto sendGuardedRoGet = [&](uint32_t op, uint32_t prop) {
        if (tb376fc_pwr_battmgr_build_query(op, 0U, prop, req, sizeof(req), &reqLen) == TB376FC_PWR_OK &&
            tb376fc_pwr_firewall_validate_packet(&fwPolicy_, req, reqLen) == TB376FC_PWR_OK) {
            if (tb376fc_audio_glink_send(pmicGlinkLcid_, req, reqLen) == 0) {
                sentCnt++;
            }
        }
    };

    for (size_t i = 0U; i < sizeof(kFastBattProps) / sizeof(kFastBattProps[0]); ++i) {
        sendGuardedRoGet(TB376FC_PWR_OP_BC_BATT_STATUS_GET, kFastBattProps[i]);
    }
    for (size_t i = 0U; i < sizeof(kFastUsbProps) / sizeof(kFastUsbProps[0]); ++i) {
        sendGuardedRoGet(TB376FC_PWR_OP_BC_USB_STATUS_GET, kFastUsbProps[i]);
    }
    for (size_t i = 0U; i < sizeof(kFastOemProps) / sizeof(kFastOemProps[0]); ++i) {
        sendGuardedRoGet(TB376FC_PWR_OP_TN_OEM_STATUS_GET, kFastOemProps[i]);
    }
    if (querySlow) {
        for (size_t i = 0U; i < sizeof(kSlowBattProps) / sizeof(kSlowBattProps[0]); ++i) {
            sendGuardedRoGet(TB376FC_PWR_OP_BC_BATT_STATUS_GET, kSlowBattProps[i]);
        }
        sendGuardedRoGet(TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_TEMP);
        for (size_t i = 0U; i < sizeof(kSlowOemProps) / sizeof(kSlowOemProps[0]); ++i) {
            sendGuardedRoGet(TB376FC_PWR_OP_TN_OEM_STATUS_GET, kSlowOemProps[i]);
        }
    }

    // Drain replies from shared side-channel ring across bounded short slices (<= 40 ms total).
    // GLINK drain early-stop policy: on the initial burst (glinkPollCycles_ == 1) or while USB is online before
    // kFastUsbProps (USB_VOLT_NOW + USB_CURR_MAX/ICL) arrive, drain the full 40 ms window
    // instead of breaking early at gotOk >= 8 (eliminates transient 0W/1W initial publish).
    uint8_t rxBuf[256];
    uint32_t gotOk = 0U;
    for (uint32_t slice = 0U; slice < 8U && __atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) == 0U; ++slice) {
        uint32_t sliceGot = 0U;
        for (uint32_t p = 0U; p < 64U; ++p) {
            uint32_t rxLen = 0U;
            if (tb376fc_audio_glink_recv(pmicGlinkLcid_, rxBuf, sizeof(rxBuf), &rxLen) != 0 || rxLen == 0U) {
                break;
            }
            IOLockLock(lock_);
            const uint32_t prevNotif = battmgr_.notifyCount;
            if (tb376fc_pwr_battmgr_decode_packet(&battmgr_, rxBuf, rxLen) == TB376FC_PWR_OK) {
                gotOk++;
                if (battmgr_.notifyCount != prevNotif) {
                    __atomic_fetch_add(&tb376fc_pwr_notify_count, 1U, __ATOMIC_RELAXED);
                }
            }
            IOLockUnlock(lock_);
            sliceGot++;
        }
        IOLockLock(lock_);
        const bool bmUsbOnline = battmgr_.hasUsbOnline
            ? battmgr_.usbOnline
            : (__atomic_load_n(&tb376fc_pwr_last_usb_online, __ATOMIC_ACQUIRE) != 0U);
        const bool bmHasUsbVolt = battmgr_.hasUsbVoltNow;
        const bool bmHasUsbCurr = (battmgr_.usbCurrentMaxUa > 0U) ||
                                  (battmgr_.hasUsbIcl && battmgr_.usbInputCurrLimitUa > 0U);
        IOLockUnlock(lock_);
        if (tb376fc_pwr_glink_drain_can_stop_early(
                glinkPollCycles_, sentCnt, gotOk, sliceGot,
                bmUsbOnline, bmHasUsbVolt, bmHasUsbCurr)) {
            break;
        }
        IOSleep(5U);
    }

    if (gotOk > 0U) {
        battmgrSilentMs_ = 0U;
    } else {
        if (elapsedMs > UINT32_MAX - battmgrSilentMs_) {
            battmgrSilentMs_ = UINT32_MAX;
        } else {
            battmgrSilentMs_ += elapsedMs;
        }
        if (battmgrSilentMs_ >= TB376FC_PWR_BATTMGR_STALE_MS) {
            tb376fc_pwr_chg_ctrl_reset_applied(&chgCtrl_);
            fwPolicy_.currentStartThr = 0U;
            fwPolicy_.currentEndThr = 0U;
            IOLockLock(lock_);
            battmgr_.online = false;
            IOLockUnlock(lock_);
        }
    }
}

void Tb376fcSmartBattery::applyChargeControlStep(bool parked) {
    // STRICT ZERO-TX GATE: default tb376fc-chg-ctrl=0 is 100% RO (never runs this path!)
    if (!fwPolicy_.chgCtrlEnabled || !chgCtrl_.cfg.enabled ||
        pmicGlinkLcid_ == 0U || !tb376fc_audio_glink_is_ready()) {
        return;
    }

    Tb376fcPwrBattmgrState bmSnap;
    Tb376fcPwrTsensSample tsensSnap;
    zeroBytes(&bmSnap, sizeof(bmSnap));
    zeroBytes(&tsensSnap, sizeof(tsensSnap));
    IOLockLock(lock_);
    copyBytes(&bmSnap, &battmgr_, sizeof(bmSnap));
    if (lastTsensSnap_.valid) {
        copyBytes(&tsensSnap, &lastTsensSnap_, sizeof(tsensSnap));
    }
    IOLockUnlock(lock_);

    struct LcidSendCtx {
        uint16_t lcid;
    };
    LcidSendCtx sctx{pmicGlinkLcid_};
    auto sendViaPmicGlink = [](void *raw, const void *msg, uint32_t msgBytes) -> int {
        const LcidSendCtx *c = static_cast<const LcidSendCtx *>(raw);
        if (!c || c->lcid == 0U || !msg || msgBytes == 0U) {
            return -22;
        }
        return tb376fc_audio_glink_send(c->lcid, msg, msgBytes);
    };

    uint32_t txSent = 0U;
    (void)tb376fc_pwr_chg_ctrl_execute(
        &chgCtrl_,
        &fwPolicy_,
        &bmSnap,
        tsensSnap.valid ? &tsensSnap : nullptr,
        parked,
        sendViaPmicGlink,
        &sctx,
        &txSent);

    if (txSent > 0U) {
        __atomic_store_n(&tb376fc_pwr_chg_ctrl_tx_count, chgCtrl_.txSentCount, __ATOMIC_RELAXED);
        if (chgCtrl_.hasAppliedFcc) {
            __atomic_store_n(&tb376fc_pwr_chg_ctrl_last_fcc_ua, chgCtrl_.lastAppliedFccUa, __ATOMIC_RELAXED);
        }
        __atomic_store_n(&forceSlowRefresh_, 1U, __ATOMIC_RELEASE);
        // Drain 16B SET ACK replies cleanly in bounded short window (<= 20 ms)
        uint8_t rxBuf[256];
        for (uint32_t slice = 0U; slice < 4U && __atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) == 0U; ++slice) {
            IOSleep(5U);
            for (uint32_t p = 0U; p < 16U; ++p) {
                uint32_t rxLen = 0U;
                if (tb376fc_audio_glink_recv(pmicGlinkLcid_, rxBuf, sizeof(rxBuf), &rxLen) != 0 || rxLen == 0U) {
                    break;
                }
                IOLockLock(lock_);
                (void)tb376fc_pwr_battmgr_decode_packet(&battmgr_, rxBuf, rxLen);
                IOLockUnlock(lock_);
            }
        }
        IOLog("[tb376fc-pwr] chg-ctrl tx=%u tot=%u fcc=%umA lim=%u(%u-%u%%) mon=%u\n",
              static_cast<unsigned>(txSent),
              static_cast<unsigned>(chgCtrl_.txSentCount),
              static_cast<unsigned>(chgCtrl_.lastAppliedFccUa / 1000U),
              static_cast<unsigned>(chgCtrl_.appliedLimitEn),
              static_cast<unsigned>(chgCtrl_.appliedStartThr),
              static_cast<unsigned>(chgCtrl_.appliedEndThr),
              static_cast<unsigned>(chgCtrl_.appliedMonitorCmd));
    }
}

void Tb376fcSmartBattery::emitStandbyReconnectReport() {
    // Zero-stack-bloat integer summary directly over heap-backed ring slots (never allocates 24 KiB on kernel stack!)
    Tb376fcStandbyRing *ring = __atomic_load_n(&gStandbyRing, __ATOMIC_ACQUIRE);
    if (!ring) {
        return;
    }
    IOLock *lk = standbyRingLock();
    if (!lk) {
        return;
    }
    const uint32_t stored = tb376fc_standby_ring_count(ring);
    uint32_t startSeq = ring->total_written - stored;
    uint32_t cnt = 0U;
    uint64_t tFirst = 0ULL;
    uint64_t tLast = 0ULL;
    int64_t sumMa = 0;
    int32_t minMa = INT32_MAX;
    int32_t maxMa = INT32_MIN;
    uint32_t vStart = 0U;
    uint32_t vEnd = 0U;
    uint32_t sStart = 0U;
    uint32_t sEnd = 0U;
    for (uint32_t i = 0U; i < stored; ++i) {
        const Tb376fcStandbySample &s = ring->slots[(startSeq + i) & (TB376FC_PWR_RING_CAPACITY - 1U)];
        if ((s.flags & TB376FC_RING_FLAG_USB_ONLINE) != 0U || s.usb_vbus_mv >= TB376FC_PWR_RING_UNPLUG_VBUS_MV) {
            continue;
        }
        if (cnt == 0U) {
            tFirst = s.cntvct_ticks;
            vStart = s.vbat_mv;
            sStart = s.soc_centipct;
        }
        tLast = s.cntvct_ticks;
        vEnd = s.vbat_mv;
        sEnd = s.soc_centipct;
        sumMa = static_cast<int64_t>(
            static_cast<uint64_t>(sumMa) + static_cast<uint64_t>(static_cast<int64_t>(s.ibat_ma)));
        if (s.ibat_ma < minMa) minMa = s.ibat_ma;
        if (s.ibat_ma > maxMa) maxMa = s.ibat_ma;
        cnt++;
    }
    standbyRingUnlock(lk);

    if (cnt >= 2U) {
        const uint32_t durS = (tLast >= tFirst)
                                  ? static_cast<uint32_t>((tLast - tFirst) / TB376FC_PWR_RING_DEFAULT_TICK_HZ)
                                  : 0U;
        const int32_t avgMa = static_cast<int32_t>(sumMa / static_cast<int64_t>(cnt));
        IOLog("[tb376fc-standby-rpt] n=%u dur=%us avg=%dmA min=%d max=%d vbat=%u->%u soc=%u->%u\n",
              static_cast<unsigned>(cnt),
              static_cast<unsigned>(durS),
              static_cast<int>(avgMa),
              static_cast<int>(minMa),
              static_cast<int>(maxMa),
              static_cast<unsigned>(vStart),
              static_cast<unsigned>(vEnd),
              static_cast<unsigned>(sStart),
              static_cast<unsigned>(sEnd));
    }
}

void Tb376fcSmartBattery::recordStandbyTelemetry(
    const Tb376fcPwrResolvedStatus &st,
    const Tb376fcPwrTsensSample &tsens) {
    const uint32_t ringActive = standbyRingIsActive();
    if (standbyLogEnabled_ == 0U && ringActive == 0U) {
        return;
    }

    Tb376fcStandbySample sample;
    zeroBytes(&sample, sizeof(sample));
    sample.cntvct_ticks = readCntvctTicks();
    sample.ibat_ma = st.amperageMa;
    sample.vbat_mv = st.voltageMv;
    sample.soc_centipct = st.currentCapacityCentiPct;
    sample.batt_temp_dc = st.temperatureValid ? st.temperatureCentiDegC : 0;
    sample.tsens_max_dc = tsens.valid ? tsens.maxDeciDegC : 0;
    sample.usb_vbus_mv = st.usbVbusMv;

    Tb376fcStandbySubsysSnap subsys;
    zeroBytes(&subsys, sizeof(subsys));
    if (&tb376fc_display_panel_powered != nullptr) {
        subsys.has_panel_powered = 1U;
        subsys.panel_powered =
            (__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0U) ? 1U : 0U;
    }
    if (&tb376fc_display_dcs_asleep != nullptr) {
        subsys.has_dcs_asleep = 1U;
        subsys.dcs_asleep =
            (__atomic_load_n(&tb376fc_display_dcs_asleep, __ATOMIC_ACQUIRE) != 0U) ? 1U : 0U;
    }
    if (&tb376fc_display_dsi_ulps != nullptr) {
        subsys.dsi_ulps =
            (__atomic_load_n(&tb376fc_display_dsi_ulps, __ATOMIC_ACQUIRE) != 0U) ? 1U : 0U;
    }
    if (&tb376fc_dfps_active_hz != nullptr) {
        const uint32_t hz = __atomic_load_n(&tb376fc_dfps_active_hz, __ATOMIC_ACQUIRE);
        subsys.has_dfps_hz = 1U;
        subsys.dfps_hz = (hz <= 240U) ? static_cast<uint8_t>(hz) : 240U;
    }
    {
        uint8_t gpuOpp = 0U;
        const uint32_t gpuSlumber = tb376fc_gpu_get_pwr_telemetry(&gpuOpp);
        subsys.gpu_slumber = (gpuSlumber != 0U) ? 1U : 0U;
        subsys.gpu_opp = gpuOpp;
    }
    subsys.wifi_ps = (tb376fc_wifi_get_ps_active() != 0U) ? 1U : 0U;
    if (&tb376fc_iris_vpu_fw_booted != nullptr) {
        subsys.has_vpu_state = 1U;
        subsys.vpu_fw_booted =
            (__atomic_load_n(&tb376fc_iris_vpu_fw_booted, __ATOMIC_ACQUIRE) != 0U) ? 1U : 0U;
    }
    if (&tb376fc_psci_pc_ok != nullptr) {
        const uint64_t curPcOk = __atomic_load_n(&tb376fc_psci_pc_ok, __ATOMIC_RELAXED);
        uint64_t curWakeTotal = curPcOk;
        if (&tb376fc_psci_pc_wake[0] != nullptr) {
            curWakeTotal = 0ULL;
            for (uint32_t cpu = 0U; cpu < 8U; ++cpu) {
                curWakeTotal += __atomic_load_n(&tb376fc_psci_pc_wake[cpu], __ATOMIC_RELAXED);
            }
        }
        subsys.has_psci_idle = 1U;
        if (psciSnapValid_ != 0U) {
            const uint64_t dPc = (curPcOk >= lastPsciPcOk_) ? (curPcOk - lastPsciPcOk_) : 0ULL;
            const uint64_t dWake =
                (curWakeTotal >= lastPsciWakeTotal_) ? (curWakeTotal - lastPsciWakeTotal_) : 0ULL;
            subsys.psci_idle_active = (dPc > 0ULL) ? 1U : 0U;
            subsys.psci_wake_delta =
                (dWake > 0xffffULL) ? UINT16_C(0xffff) : static_cast<uint16_t>(dWake);
        } else {
            subsys.psci_idle_active = (curPcOk > 0ULL) ? 1U : 0U;
            subsys.psci_wake_delta = 0U;
            psciSnapValid_ = 1U;
        }
        lastPsciPcOk_ = curPcOk;
        lastPsciWakeTotal_ = curWakeTotal;
    }
    {
        const uint32_t usbHook = tb376fc_usb_is_suspended();
        if (usbHook <= 1U) {
            subsys.usb_suspended = static_cast<uint8_t>(usbHook);
        } else if (&tb376fc_usb_mode != nullptr && &tb376fc_usb_connected != nullptr) {
            const uint32_t uMode = __atomic_load_n(&tb376fc_usb_mode, __ATOMIC_ACQUIRE);
            const uint32_t uConn = __atomic_load_n(&tb376fc_usb_connected, __ATOMIC_ACQUIRE);
            const uint32_t otgHost =
                (&tb376fc_usb_otg_host_active != nullptr)
                    ? __atomic_load_n(&tb376fc_usb_otg_host_active, __ATOMIC_ACQUIRE)
                    : 0U;
            if (uMode != 0U && uConn == 0U && otgHost == 0U &&
                !st.externalConnected && st.usbVbusMv < TB376FC_PWR_RING_UNPLUG_VBUS_MV) {
                subsys.usb_suspended = 1U;
            }
        }
    }
    if (&tb376fc_s2idle_current_state != nullptr) {
        const uint32_t s2 = __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE);
        subsys.has_s2idle_state = 1U;
        subsys.s2idle_state = static_cast<uint8_t>(s2 & 0xffU);
    }
    if (&tb376fc_epss_row0_active != nullptr) {
        subsys.has_epss_row0 = 1U;
        subsys.epss_row0_active =
            (__atomic_load_n(&tb376fc_epss_row0_active, __ATOMIC_ACQUIRE) != 0U) ? 1U : 0U;
    }
    tb376fc_standby_apply_subsys(
        &sample,
        &subsys,
        st.externalConnected ? 1U : 0U,
        (ringActive != 0U) ? 1U : 0U,
        static_cast<uint8_t>(a1Tier_ & 0xffU));
    tb376fc_pwr_ring_push_sample(&sample);

    const bool isUnplugged = !st.externalConnected && (st.usbVbusMv < TB376FC_PWR_RING_UNPLUG_VBUS_MV);
    if (isUnplugged) {
        unpluggedSessionSamples_++;
        prevUsbConnected_ = 0U;
    } else {
        if (prevUsbConnected_ == 0U && unpluggedSessionSamples_ >= 2U && standbyLogEnabled_ != 0U) {
            emitStandbyReconnectReport();
            unpluggedSessionSamples_ = 0U;
        }
        prevUsbConnected_ = 1U;
    }
}

void Tb376fcSmartBattery::logHeartbeat(const Tb376fcPwrResolvedStatus &st, uint32_t rawOcvPct) {
    IOLog("[tb376fc-pwr] hb src=%u soc=%u%% raw=%u%% vbat=%u ibat=%d T=%d usb=%u %uW fc=%u\n",
          static_cast<unsigned>(st.source),
          static_cast<unsigned>(st.currentCapacityPct),
          static_cast<unsigned>(rawOcvPct),
          static_cast<unsigned>(st.voltageMv),
          static_cast<int>(st.amperageMa),
          static_cast<int>(st.temperatureCentiDegC),
          st.externalConnected ? 1U : 0U,
          static_cast<unsigned>(st.adapterWatts),
          st.fastCharge ? 1U : 0U);
}

void Tb376fcSmartBattery::applyResolvedStatus(const Tb376fcPwrResolvedStatus &st, uint64_t seq) {
    if (!publishLock_) {
        return;
    }
    IOLockLock(publishLock_);
    if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U || seq <= appliedSeq_) {
        IOLockUnlock(publishLock_);
        return;
    }
    appliedSeq_ = seq;

    const uint32_t elapsedMs = __atomic_exchange_n(&pendingLifetimeElapsedMs_, 0U, __ATOMIC_ACQ_REL);
    tb376fc_pwr_lifetime_update(&lifetime_, &st, elapsedMs);

    // Coalesce IOPMPowerSource dictionary rebuilds & kIOPMMessageBatteryStatusHasChanged broadcasts
    // when only noisy mV/mA/sub-1C telemetry changed, while always publishing lock-free atomic
    // globals + monotonic tb376fc_pwr_update_count for DWC3 VBUS-track and Audio.
    const uint64_t nowMs = readCntvctTicks() / (TB376FC_PWR_RING_DEFAULT_TICK_HZ / 1000ULL);
    const bool parked = (standbyRingIsActive() != 0U);
    if (!tb376fc_pwr_should_publish_iopm(&publishState_, &st, nowMs, parked)) {
        publishState_.coalescedCount++;
        __atomic_store_n(&tb376fc_pwr_last_source, static_cast<uint32_t>(st.source), __ATOMIC_RELEASE);
        __atomic_store_n(&tb376fc_pwr_last_soc_pct, st.currentCapacityPct, __ATOMIC_RELEASE);
        __atomic_store_n(&tb376fc_pwr_last_vbat_mv, st.voltageMv, __ATOMIC_RELEASE);
        __atomic_store_n(&tb376fc_pwr_last_curr_ma, st.amperageMa, __ATOMIC_RELEASE);
        if (st.temperatureValid) {
            __atomic_store_n(&tb376fc_pwr_last_temp_centi_c, st.temperatureCentiDegC, __ATOMIC_RELEASE);
        }
        __atomic_store_n(&tb376fc_pwr_last_usb_online, st.externalConnected ? 1U : 0U, __ATOMIC_RELEASE);
        __atomic_store_n(&tb376fc_pwr_adapter_watts, st.adapterWatts, __ATOMIC_RELEASE);
        __atomic_fetch_add(&tb376fc_pwr_update_count, 1U, __ATOMIC_RELEASE);
        IOLockUnlock(publishLock_);
        return;
    }
    tb376fc_pwr_publish_state_commit(&publishState_, &st, nowMs);

    Tb376fcPwrIopmPropertyModel model;
    zeroBytes(&model, sizeof(model));
    (void)tb376fc_pwr_build_iopm_model_ex(&st, &lifetime_, &model);

    setBatteryInstalled(st.batteryInstalled);
    setExternalConnected(model.externalConnected);
    setExternalChargeCapable(model.externalChargeCapable);
    setIsCharging(model.isCharging);
    setAtWarnLevel(st.atWarnLevel);
    setAtCriticalLevel(st.atCriticalLevel);
    setCurrentCapacity(st.currentCapacityPct);
    setMaxCapacity(st.maxCapacityPct);
    setVoltage(st.voltageMv);
    setAmperage(st.amperageMa);
    setCycleCount(st.cycleCount);
    setTimeRemaining(st.timeRemainingMin);
    setAdapterInfo(model.adapterInfo);

    if (mfgSym_) setManufacturer(mfgSym_);
    if (modelSym_) setModel(modelSym_);
    if (serialSym_) setSerial(serialSym_);
    if (deviceNameKey_ && modelSym_) setPSProperty(deviceNameKey_, modelSym_);
    if (fullyChargedKey_) setPSProperty(fullyChargedKey_, model.fullyCharged ? kOSBooleanTrue : kOSBooleanFalse);
    if (rawExtConnKey_) setPSProperty(rawExtConnKey_, model.externalConnected ? kOSBooleanTrue : kOSBooleanFalse);

    setNumberProperty32(rawCurrCapKey_, st.appleRawCurrentMah);
    setNumberProperty32(rawMaxCapKey_, st.appleRawMaxMah);
    setNumberProperty32(nominalCapKey_, st.appleRawMaxMah);
    setNumberProperty32(designCapKey_, st.designCapacityMah);
    setNumberProperty32(designCycleCountKey_, model.designCycleCount9C);
    setNumberProperty32(mfgDateKey_, model.batteryDataManufactureDate);
    setNumberProperty32(rawVoltKey_, st.voltageMv);
    setNumberProperty32(bootVoltKey_, st.bootVoltageMv);
    setSignedProperty32(instAmpKey_, st.amperageMa);
    setNumberProperty32(avgTteKey_, model.avgTimeToEmptyMin);
    setNumberProperty32(avgTtfKey_, model.avgTimeToFullMin);
    setNumberProperty32(socKey_, model.stateOfChargePct);
    if (st.temperatureValid) {
        setTemperature(st.temperatureCentiDegC);
    }

    if (batteryHealthKey_) {
        OSString *hStr = OSString::withCString(model.batteryHealth);
        if (hStr) {
            setPSProperty(batteryHealthKey_, hStr);
            hStr->release();
        }
    }

    // Read-only LifetimeData + BatteryData + BatteryHealthData (iPadOS 27 24A446 Settings -> Battery -> Battery Health)
    OSDictionary *ltDict = nullptr;
    if (lifetimeDataKey_ || batteryDataKey_) {
        ltDict = OSDictionary::withCapacity(14U);
        if (ltDict) {
            auto putU32 = [](OSDictionary *d, const char *k, uint32_t v) {
                OSNumber *n = OSNumber::withNumber(static_cast<uint64_t>(v), 32U);
                if (n) {
                    d->setObject(k, n);
                    n->release();
                }
            };
            auto putS32 = [](OSDictionary *d, const char *k, int32_t v) {
                OSNumber *n = OSNumber::withNumber(static_cast<uint64_t>(static_cast<uint32_t>(v)), 32U);
                if (n) {
                    d->setObject(k, n);
                    n->release();
                }
            };
            putU32(ltDict, "CycleCountLastQmax", model.lifetime.cycleCountLastQmax);
            putS32(ltDict, "MaximumTemperature", model.lifetime.maxTempDeciDegC);
            putS32(ltDict, "MinimumTemperature", model.lifetime.minTempDeciDegC);
            putS32(ltDict, "AverageTemperature", model.lifetime.avgTempDeciDegC);
            putU32(ltDict, "TemperatureSamples", model.lifetime.tempSamples);
            putU32(ltDict, "MaximumPackVoltage", model.lifetime.maxPackVoltageMv);
            putU32(ltDict, "MinimumPackVoltage", model.lifetime.minPackVoltageMv);
            putU32(ltDict, "MaximumChargeCurrent", model.lifetime.maxChargeCurrentMa);
            putS32(ltDict, "MaximumDischargeCurrent", model.lifetime.maxDischargeCurrentMa);
            putU32(ltDict, "MaximumFCC", model.lifetime.maxFccMah);
            putU32(ltDict, "MinimumFCC", model.lifetime.minFccMah);
            putU32(ltDict, "MaximumQmax", model.lifetime.maxFccMah);
            putU32(ltDict, "MinimumQmax", model.lifetime.minFccMah);
            putU32(ltDict, "TotalOperatingTime", model.lifetime.totalOperatingTimeMin);
            if (lifetimeDataKey_) {
                setPSProperty(lifetimeDataKey_, ltDict);
            }
        }
    }
    if (batteryDataKey_) {
        OSDictionary *bd = OSDictionary::withCapacity(18U);
        if (bd) {
            auto putU32 = [](OSDictionary *d, const char *k, uint32_t v) {
                OSNumber *n = OSNumber::withNumber(static_cast<uint64_t>(v), 32U);
                if (n) {
                    d->setObject(k, n);
                    n->release();
                }
            };
            putU32(bd, "DesignCapacity", model.batteryDataDesignCapacityMah);
            putU32(bd, "CycleCount", model.batteryDataCycleCount);
            putU32(bd, "StateOfCharge", model.stateOfChargePct);
            putU32(bd, "Voltage", model.batteryDataCellVoltageMv);
            putU32(bd, "AppleRawBatteryVoltage", model.batteryDataCellVoltageMv);
            putU32(bd, "NominalChargeCapacity", model.batteryDataQmaxMah);
            putU32(bd, "AppleRawMaxCapacity", model.batteryDataQmaxMah);
            putU32(bd, "AppleRawCurrentCapacity", st.appleRawCurrentMah);
            putU32(bd, "FccComp1", model.batteryDataQmaxMah);
            putU32(bd, "FccComp2", model.batteryDataQmaxMah);
            putU32(bd, "ManufactureDate", model.batteryDataManufactureDate);
            putU32(bd, "DateOfFirstUse", model.batteryDataDateOfFirstUse);
            putU32(bd, "ChemID", model.batteryDataChemId);
            if (OSString *sStr = OSString::withCString(model.batterySerial)) {
                bd->setObject("Serial", sStr);
                sStr->release();
            }
            if (OSArray *cvArr = OSArray::withCapacity(1U)) {
                if (OSNumber *cv = OSNumber::withNumber(static_cast<uint64_t>(model.batteryDataCellVoltageMv), 32U)) {
                    cvArr->setObject(cv);
                    cv->release();
                }
                bd->setObject("CellVoltage", cvArr);
                cvArr->release();
            }
            if (OSArray *qmArr = OSArray::withCapacity(1U)) {
                if (OSNumber *qm = OSNumber::withNumber(static_cast<uint64_t>(model.batteryDataQmaxMah), 32U)) {
                    qmArr->setObject(qm);
                    qm->release();
                }
                bd->setObject("Qmax", qmArr);
                qmArr->release();
            }
            if (ltDict) {
                bd->setObject("LifetimeData", ltDict);
            }
            setPSProperty(batteryDataKey_, bd);
            bd->release();
        }
    }
    OSSafeReleaseNULL(ltDict);

    if (batteryHealthDataKey_) {
        OSDictionary *bhd = OSDictionary::withCapacity(3U);
        if (bhd) {
            if (OSNumber *mc = OSNumber::withNumber(static_cast<uint64_t>(model.batteryHealthMaxCapacityPct), 32U)) {
                bhd->setObject("BatteryHealthMaxCapacity", mc);
                mc->release();
            }
            if (OSNumber *opt = OSNumber::withNumber(static_cast<uint64_t>(model.batteryHealthServiceOption), 32U)) {
                bhd->setObject("BatteryHealthServiceOption", opt);
                opt->release();
            }
            if (OSNumber *flg = OSNumber::withNumber(static_cast<uint64_t>(model.batteryHealthServiceFlags), 32U)) {
                bhd->setObject("BatteryHealthServiceFlags", flg);
                flg->release();
            }
            setPSProperty(batteryHealthDataKey_, bhd);
            bhd->release();
        }
    }

    if (model.hasAdapterDetails) {
        if (bestAdapterIdxKey_) {
            setSignedProperty32(bestAdapterIdxKey_, model.bestAdapterIndex);
        }
        OSDictionary *ad = OSDictionary::withCapacity(18U);
        OSNumber *fc = OSNumber::withNumber(static_cast<uint64_t>(static_cast<uint32_t>(model.adapterFamilyCode)), 32U);
        OSNumber *aid = OSNumber::withNumber(static_cast<uint64_t>(model.adapterId), 32U);
        OSNumber *w = OSNumber::withNumber(static_cast<uint64_t>(model.adapterWatts), 32U);
        OSNumber *av = OSNumber::withNumber(static_cast<uint64_t>(model.adapterVoltageMv), 32U);
        OSNumber *ac = OSNumber::withNumber(static_cast<uint64_t>(model.adapterCurrentMa), 32U);
        OSNumber *tier = OSNumber::withNumber(static_cast<uint64_t>(model.adapterPowerTier), 32U);
        OSNumber *zeroNum = OSNumber::withNumber(0ULL, 32U);
        OSString *desc = OSString::withCString(model.adapterDescription);
        OSString *aName = OSString::withCString(model.adapterName);
        OSString *aMfg = OSString::withCString(model.adapterManufacturer);
        OSString *aSer = OSString::withCString(model.adapterSerial);
        if (ad && fc && aid && w && av && ac && tier && zeroNum && desc && aName && aMfg && aSer) {
            ad->setObject(kIOPMPSAdapterDetailsFamilyKey, fc);
            ad->setObject(kIOPMPSAdapterDetailsIDKey, aid);
            ad->setObject(kIOPMPSAdapterDetailsWattsKey, w);
            ad->setObject(kIOPMPSAdapterDetailsVoltage, av);
            ad->setObject("Voltage", av);
            ad->setObject(kIOPMPSAdapterDetailsAmperageKey, ac);
            ad->setObject(kIOPMPSAdapterDetailsDescriptionKey, desc);
            ad->setObject("Name", aName);
            ad->setObject("Manufacturer", aMfg);
            ad->setObject("SerialString", aSer);
            ad->setObject("AdapterPowerTier", tier);
            ad->setObject(kIOPMPSAdapterDetailsErrorFlagsKey, zeroNum);
            ad->setObject(kIOPMPSAdapterDetailsSourceIDKey, zeroNum);
            ad->setObject("IsWireless", kOSBooleanFalse);
            ad->setObject(kIOPMPSAdapterDetailsSharedSourceKey, kOSBooleanFalse);
            ad->setObject("FastCharge", model.adapterFastCharge ? kOSBooleanTrue : kOSBooleanFalse);
            if (model.usbHvcCount > 0U && model.usbHvcIndex >= 0) {
                if (OSNumber *hIdx = OSNumber::withNumber(static_cast<uint64_t>(model.usbHvcIndex), 32U)) {
                    ad->setObject("UsbHvcHvcIndex", hIdx);
                    hIdx->release();
                }
                if (OSArray *menu = OSArray::withCapacity(model.usbHvcCount)) {
                    for (uint32_t i = 0U; i < model.usbHvcCount && i < TB376FC_PWR_USB_HVC_MAX_ENTRIES; ++i) {
                        OSDictionary *ent = OSDictionary::withCapacity(3U);
                        OSNumber *eIdx = OSNumber::withNumber(static_cast<uint64_t>(model.usbHvcMenu[i].index), 32U);
                        OSNumber *eMv = OSNumber::withNumber(static_cast<uint64_t>(model.usbHvcMenu[i].maxVoltageMv), 32U);
                        OSNumber *eMa = OSNumber::withNumber(static_cast<uint64_t>(model.usbHvcMenu[i].maxCurrentMa), 32U);
                        if (ent && eIdx && eMv && eMa) {
                            ent->setObject("Index", eIdx);
                            ent->setObject("MaxVoltage", eMv);
                            ent->setObject("MaxCurrent", eMa);
                            menu->setObject(ent);
                        }
                        OSSafeReleaseNULL(eMa);
                        OSSafeReleaseNULL(eMv);
                        OSSafeReleaseNULL(eIdx);
                        OSSafeReleaseNULL(ent);
                    }
                    ad->setObject("UsbHvcMenu", menu);
                    menu->release();
                }
            }
            if (adapterDetailsKey_) {
                setPSProperty(adapterDetailsKey_, ad);
            }
            if (rawAdapterDetailsKey_) {
                OSArray *rawArr = OSArray::withCapacity(1U);
                if (rawArr) {
                    rawArr->setObject(ad);
                    setPSProperty(rawAdapterDetailsKey_, rawArr);
                    rawArr->release();
                }
            }
        }
        OSSafeReleaseNULL(aSer);
        OSSafeReleaseNULL(aMfg);
        OSSafeReleaseNULL(aName);
        OSSafeReleaseNULL(desc);
        OSSafeReleaseNULL(zeroNum);
        OSSafeReleaseNULL(tier);
        OSSafeReleaseNULL(ac);
        OSSafeReleaseNULL(av);
        OSSafeReleaseNULL(w);
        OSSafeReleaseNULL(aid);
        OSSafeReleaseNULL(fc);
        OSSafeReleaseNULL(ad);
    } else {
        // Clean unplug removal of AdapterDetails, AppleRawAdapterDetails, and BestAdapterIndex
        removePSProperty(adapterDetailsKey_);
        removePSProperty(rawAdapterDetailsKey_);
        removePSProperty(bestAdapterIdxKey_);
    }

    if (chargerDataKey_) {
        OSDictionary *cd = OSDictionary::withCapacity(8U);
        OSNumber *cc = OSNumber::withNumber(static_cast<uint64_t>(model.chargerChargingCurrentMa), 32U);
        OSNumber *cv = OSNumber::withNumber(static_cast<uint64_t>(model.chargerChargingVoltageMv), 32U);
        OSNumber *ncr = OSNumber::withNumber(static_cast<uint64_t>(model.chargerNotChargingReason), 32U);
        OSNumber *scr = OSNumber::withNumber(static_cast<uint64_t>(model.chargerSlowChargingReason), 32U);
        OSNumber *len = OSNumber::withNumber(static_cast<uint64_t>(model.chargerLimitEn), 32U);
        OSNumber *lstart = OSNumber::withNumber(static_cast<uint64_t>(model.chargerLimitStartPct), 32U);
        OSNumber *lend = OSNumber::withNumber(static_cast<uint64_t>(model.chargerLimitEndPct), 32U);
        OSNumber *cp = OSNumber::withNumber(static_cast<uint64_t>(model.chargerPumpPresent), 32U);
        if (cd && cc && cv && ncr && scr && len && lstart && lend && cp) {
            cd->setObject("ChargingCurrent", cc);
            cd->setObject("ChargingVoltage", cv);
            cd->setObject("NotChargingReason", ncr);
            cd->setObject("SlowChargingReason", scr);
            cd->setObject("ChargeLimitEn", len);
            cd->setObject("ChargeLimitStartPct", lstart);
            cd->setObject("ChargeLimitEndPct", lend);
            cd->setObject("ChargePumpPresent", cp);
            setPSProperty(chargerDataKey_, cd);
        }
        OSSafeReleaseNULL(cp);
        OSSafeReleaseNULL(lend);
        OSSafeReleaseNULL(lstart);
        OSSafeReleaseNULL(len);
        OSSafeReleaseNULL(scr);
        OSSafeReleaseNULL(ncr);
        OSSafeReleaseNULL(cv);
        OSSafeReleaseNULL(cc);
        OSSafeReleaseNULL(cd);
    }

    OSDictionary *leg = OSDictionary::withCapacity(6U);
    OSNumber *lAmp = OSNumber::withNumber(static_cast<uint64_t>(static_cast<uint32_t>(st.amperageMa)), 32U);
    OSNumber *lCap = OSNumber::withNumber(static_cast<uint64_t>(st.maxCapacityPct), 32U);
    OSNumber *lCur = OSNumber::withNumber(static_cast<uint64_t>(st.currentCapacityPct), 32U);
    OSNumber *lFlg = OSNumber::withNumber(static_cast<uint64_t>(st.legacyFlags), 32U);
    OSNumber *lVlt = OSNumber::withNumber(static_cast<uint64_t>(st.voltageMv), 32U);
    OSNumber *lCyc = OSNumber::withNumber(static_cast<uint64_t>(st.cycleCount), 32U);
    if (leg && lAmp && lCap && lCur && lFlg && lVlt && lCyc) {
        leg->setObject(kIOBatteryAmperageKey, lAmp);
        leg->setObject(kIOBatteryCapacityKey, lCap);
        leg->setObject(kIOBatteryCurrentChargeKey, lCur);
        leg->setObject(kIOBatteryFlagsKey, lFlg);
        leg->setObject(kIOBatteryVoltageKey, lVlt);
        leg->setObject(kIOBatteryCycleCountKey, lCyc);
        setLegacyIOBatteryInfo(leg);
    }
    OSSafeReleaseNULL(lCyc);
    OSSafeReleaseNULL(lVlt);
    OSSafeReleaseNULL(lFlg);
    OSSafeReleaseNULL(lCur);
    OSSafeReleaseNULL(lCap);
    OSSafeReleaseNULL(lAmp);
    OSSafeReleaseNULL(leg);

    // Publish telemetry globals with release semantics BEFORE updateStatus() increments
    // tb376fc_pwr_update_count so DWC3 VBUS-track never pairs a new sample_seq with stale usb_online!
    __atomic_store_n(&tb376fc_pwr_last_source, static_cast<uint32_t>(st.source), __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_pwr_last_soc_pct, st.currentCapacityPct, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_pwr_last_vbat_mv, st.voltageMv, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_pwr_last_curr_ma, st.amperageMa, __ATOMIC_RELEASE);
    if (st.temperatureValid) {
        __atomic_store_n(&tb376fc_pwr_last_temp_centi_c, st.temperatureCentiDegC, __ATOMIC_RELEASE);
    }
    __atomic_store_n(&tb376fc_pwr_last_usb_online, st.externalConnected ? 1U : 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_pwr_adapter_watts, st.adapterWatts, __ATOMIC_RELEASE);

    updateStatus();
    IOLockUnlock(publishLock_);
}

IOReturn Tb376fcSmartBattery::setPowerState(unsigned long powerStateOrdinal, IOService *whatDevice) {
    (void)powerStateOrdinal;
    (void)whatDevice;
    return kIOPMAckImplied;
}

void Tb376fcSmartBattery::updateStatus(void) {
    IOPMPowerSource::updateStatus();
    __atomic_fetch_add(&tb376fc_pwr_update_count, 1U, __ATOMIC_RELEASE);
}

bool Tb376fcSmartBattery::start(IOService *provider) {
    lock_ = IOLockAlloc();
    publishLock_ = IOLockAlloc();
    wakeLock_ = IOLockAlloc();
    if (!lock_ || !publishLock_ || !wakeLock_) {
        if (wakeLock_) {
            IOLockFree(wakeLock_);
            wakeLock_ = nullptr;
        }
        if (publishLock_) {
            IOLockFree(publishLock_);
            publishLock_ = nullptr;
        }
        if (lock_) {
            IOLockFree(lock_);
            lock_ = nullptr;
        }
        return false;
    }
    if (!mapHardwareRo()) {
        IOLog("[tb376fc-pwr] ERROR: failed to map read-only SPMI/TSENS MMIO\n");
        return false;
    }
    const int initRc = tb376fc_pwr_spmi_init(&spmiOps_, &arb_);
    tb376fc_pwr_spmi_hw_version = arb_.hwVersion;
    if (initRc != TB376FC_PWR_OK) {
        IOLog("[tb376fc-pwr] ERROR: SPMI RO init failed rc=%d ver=0x%08x\n",
              initRc, static_cast<unsigned>(arb_.hwVersion));
        unmapHardwareRo();
        return false;
    }

    Tb376fcPwrSpmiSample spmiSnap;
    Tb376fcPwrTsensSample tsensSnap;
    zeroBytes(&spmiSnap, sizeof(spmiSnap));
    zeroBytes(&tsensSnap, sizeof(tsensSnap));
    (void)tb376fc_pwr_spmi_sample_ro(&spmiOps_, &arb_, &spmiSnap);
    (void)tb376fc_pwr_tsens_sample_ro(&tsensOps_, &tsensSnap);

    Tb376fcPwrResolvedStatus resolved;
    zeroBytes(&resolved, sizeof(resolved));
    uint64_t initSeq = 0ULL;
    uint32_t rawOcvPct = 0U;
    IOLockLock(lock_);
    if (tsensSnap.valid) {
        copyBytes(&lastTsensSnap_, &tsensSnap, sizeof(tsensSnap));
    }
    const int resRc = tb376fc_pwr_resolve_snapshot_filtered(
        &spmiSnap, lastTsensSnap_.valid ? &lastTsensSnap_ : nullptr, &battmgr_, 0U, 0U, &socFilter_, &resolved);
    rawOcvPct = socFilter_.lastRawOcvPct;
    if (resRc == TB376FC_PWR_OK && resolved.hardwarePresent) {
        bootVoltageMv_ = resolved.voltageMv;
        resolved.bootVoltageMv = bootVoltageMv_;
        initSeq = ++snapshotSeq_;
    }
    IOLockUnlock(lock_);
    if (resRc != TB376FC_PWR_OK || !resolved.hardwarePresent) {
        IOLog("[tb376fc-pwr] FAIL-CLOSED: no live battery telemetry present (rc=%d)\n", resRc);
        unmapHardwareRo();
        return false;
    }

    uint32_t pollArg = 0U;
    if (PE_parse_boot_argn("tb376fc-battery-poll-ms", &pollArg, sizeof(pollArg)) &&
        pollArg >= 250U && pollArg <= 30000U) {
        pollPeriodMs_ = pollArg;
    }
    uint32_t standbyLogArg = 0U;
    if (PE_parse_boot_argn("tb376fc-standby-log", &standbyLogArg, sizeof(standbyLogArg))) {
        standbyLogEnabled_ = (standbyLogArg != 0U) ? 1U : 0U;
    }
    uint32_t standbyTierArg = 0U;
    uint32_t a1TierArg = 0U;
    const bool hasStandbyTier =
        PE_parse_boot_argn("tb376fc-standby-tier", &standbyTierArg, sizeof(standbyTierArg)) != 0;
    const bool hasA1Tier =
        PE_parse_boot_argn("tb376fc-a1-tier", &a1TierArg, sizeof(a1TierArg)) != 0;
    a1Tier_ = tb376fc_pwr_resolve_standby_tier(hasStandbyTier, standbyTierArg, hasA1Tier, a1TierArg);
    // Strict 100% RO default (tb376fc-chg-ctrl=0): opt-in bounded 0x0031/0x0061 ONLY when tb376fc-chg-ctrl=1
    tb376fc_pwr_firewall_policy_init_ro(&fwPolicy_);
    tb376fc_pwr_chg_ctrl_init_ro(&chgCtrl_);
    uint32_t chgCtrlArg = 0U;
    if (PE_parse_boot_argn("tb376fc-chg-ctrl", &chgCtrlArg, sizeof(chgCtrlArg)) && chgCtrlArg != 0U) {
        uint32_t chgLimitArg = 0U;
        (void)PE_parse_boot_argn("tb376fc-chg-limit", &chgLimitArg, sizeof(chgLimitArg));
        if (tb376fc_pwr_chg_ctrl_configure(&chgCtrl_, true, chgLimitArg) == TB376FC_PWR_OK) {
            fwPolicy_.chgCtrlEnabled = true;
        } else {
            tb376fc_pwr_chg_ctrl_init_ro(&chgCtrl_);
            tb376fc_pwr_firewall_policy_init_ro(&fwPolicy_);
        }
    }
    __atomic_store_n(&tb376fc_pwr_chg_ctrl_enabled, fwPolicy_.chgCtrlEnabled ? 1U : 0U, __ATOMIC_RELEASE);
    (void)ensureStandbyRingLock();
    standbyRingSetLogEnabled(standbyLogEnabled_ != 0U);
    if (standbyLogEnabled_ != 0U) {
        (void)ensureStandbyRingAlloc();
    }
    prevUsbConnected_ = resolved.externalConnected ? 1U : 0U;
    tb376fc_pwr_poll_policy_init(&pollPolicy_, pollPeriodMs_, standbyLogEnabled_ != 0U);
    (void)tb376fc_pwr_poll_policy_note_usb(&pollPolicy_, resolved.externalConnected);

    if (!IOPMPowerSource::start(provider)) {
        unmapHardwareRo();
        return false;
    }
    __atomic_store_n(&stopping_, 0U, __ATOMIC_RELEASE);
    PMinit();
    if (provider) {
        provider->joinPMtree(this);
    }
    (void)registerPowerDriver(this, sBatteryPowerStates, 2UL);

    setProperty("Built-In", kOSBooleanTrue);
    setProperty("IOClass", "AppleSmartBattery");
    applyResolvedStatus(resolved, initSeq);
    recordStandbyTelemetry(resolved, tsensSnap);

    __atomic_store_n(&pollThreadExited_, 0U, __ATOMIC_RELEASE);
    retain();
    if (kernel_thread_start(pollThreadEntry, this, &pollThread_) != KERN_SUCCESS) {
        __atomic_store_n(&stopping_, 1U, __ATOMIC_RELEASE);
        __atomic_store_n(&pollThreadExited_, 1U, __ATOMIC_RELEASE);
        release();
        PMstop();
        unmapHardwareRo();
        IOPMPowerSource::stop(provider);
        return false;
    }

    registerService();
    lastHbSrc_ = static_cast<uint32_t>(resolved.source);
    lastHbSoc_ = resolved.currentCapacityPct;
    IOLog("[tb376fc-pwr] %s online src=%u soc=%u%% vbat=%u(0x%x) usb=%u chg_ctrl=%u lim=%u log=%u tier=%u\n",
          fwPolicy_.chgCtrlEnabled ? "CTRL" : "RO",
          static_cast<unsigned>(resolved.source),
          static_cast<unsigned>(resolved.currentCapacityPct),
          static_cast<unsigned>(resolved.voltageMv),
          static_cast<unsigned>(spmiSnap.vbatSourcePpid),
          resolved.externalConnected ? 1U : 0U,
          fwPolicy_.chgCtrlEnabled ? 1U : 0U,
          fwPolicy_.chgCtrlEnabled ? static_cast<unsigned>(chgCtrl_.cfg.limitEndThr) : 0U,
          static_cast<unsigned>(standbyLogEnabled_),
          static_cast<unsigned>(a1Tier_));
    logHeartbeat(resolved, rawOcvPct);
    return true;
}

void Tb376fcSmartBattery::stop(IOService *provider) {
    Tb376fcSmartBattery *expected = this;
    (void)__atomic_compare_exchange_n(&gSmartBattery, &expected, nullptr, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
    __atomic_store_n(&stopping_, 1U, __ATOMIC_RELEASE);
    wakePollThread();

    // Wait for any in-flight external C API calls (feedGlinkPacket / setGlinkOnline / ring hooks) to drain.
    while (__atomic_load_n(&gSmartBatteryActiveUsers, __ATOMIC_SEQ_CST) != 0U) {
        IOSleep(1U);
    }

    if (pollThread_) {
        while (__atomic_load_n(&pollThreadExited_, __ATOMIC_ACQUIRE) == 0U) {
            wakePollThread();
            IOSleep(1U);
        }
        thread_deallocate(pollThread_);
        pollThread_ = nullptr;
    }

    if (publishLock_) {
        IOLockLock(publishLock_);
        IOLockUnlock(publishLock_);
    }
    PMstop();
    unmapHardwareRo();
    IOPMPowerSource::stop(provider);
}

void Tb376fcSmartBattery::pollLoop() {
    while (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) == 0U) {
        if (__atomic_exchange_n(&pendingUsbEdge_, 0U, __ATOMIC_ACQ_REL) != 0U) {
            tb376fc_pwr_poll_policy_note_usb_edge(&pollPolicy_);
            __atomic_store_n(&forceSlowRefresh_, 1U, __ATOMIC_RELEASE);
        }
        const bool parked = (standbyRingIsActive() != 0U);
        (void)tb376fc_pwr_poll_policy_set_s2idle(&pollPolicy_, parked);
        const uint32_t targetMs = tb376fc_pwr_poll_policy_next_interval_ms(&pollPolicy_);
        uint32_t sleptMs = 0U;
        if (parked && wakeLock_ != nullptr) {
            // Single-shot sleep while parked (0.1 Hz unplugged backoff / 0.2 Hz PWR1 log;
            // instant wake via IOLockWakeup on s2idle->AWAKE or USB plug/unplug edge!)
            uint64_t dl = 0ULL;
            clock_interval_to_deadline(targetMs, kMillisecondScale, &dl);
            IOLockLock(wakeLock_);
            if (__atomic_exchange_n(&wakeToken_, 0U, __ATOMIC_ACQ_REL) == 0U &&
                __atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) == 0U &&
                standbyRingIsActive() != 0U) {
                const wait_result_t wr = IOLockSleepDeadline(wakeLock_, &wakeToken_, dl, THREAD_UNINT);
                __atomic_store_n(&wakeToken_, 0U, __ATOMIC_RELEASE);
                sleptMs = (wr == THREAD_TIMED_OUT) ? targetMs : 50U;
            }
            IOLockUnlock(wakeLock_);
        } else {
            // Awake loop: 100 ms interruptible slices peeking 0x0007 BC_NOTIFY_IND for <250 ms unplug!
            while (sleptMs < targetMs && __atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) == 0U) {
                if (standbyRingIsActive() != 0U) {
                    if (wakeLock_ != nullptr) {
                        IOLockLock(wakeLock_);
                        if (standbyRingIsActive() != 0U &&
                            __atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) == 0U) {
                            __atomic_store_n(&wakeToken_, 0U, __ATOMIC_RELEASE);
                        }
                        IOLockUnlock(wakeLock_);
                    }
                    break;
                }
                const uint32_t remMs = targetMs - sleptMs;
                const uint32_t sliceMs = (remMs > 100U) ? 100U : remMs;
                if (wakeLock_ != nullptr) {
                    uint64_t dl = 0ULL;
                    clock_interval_to_deadline(sliceMs, kMillisecondScale, &dl);
                    IOLockLock(wakeLock_);
                    if (__atomic_exchange_n(&wakeToken_, 0U, __ATOMIC_ACQ_REL) == 0U &&
                        __atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) == 0U &&
                        standbyRingIsActive() == 0U) {
                        (void)IOLockSleepDeadline(wakeLock_, &wakeToken_, dl, THREAD_UNINT);
                        __atomic_store_n(&wakeToken_, 0U, __ATOMIC_RELEASE);
                    }
                    IOLockUnlock(wakeLock_);
                } else {
                    IOSleep(sliceMs);
                }
                sleptMs += sliceMs;
                if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) {
                    break;
                }
                if (drainAsyncGlinkNotify()) {
                    break;
                }
            }
        }
        if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
        __atomic_fetch_add(&tb376fc_pwr_poll_count, 1U, __ATOMIC_RELAXED);

        // Re-sample S2Idle state AFTER waking from sleep so rapid sleep->wake cycles never
        // emit stale mon=0 GLINK votes, and consume any async USB-edge / GLINK-reset flags.
        const bool parkedNow = (standbyRingIsActive() != 0U);
        (void)tb376fc_pwr_poll_policy_set_s2idle(&pollPolicy_, parkedNow);
        if (__atomic_exchange_n(&pendingUsbEdge_, 0U, __ATOMIC_ACQ_REL) != 0U) {
            tb376fc_pwr_poll_policy_note_usb_edge(&pollPolicy_);
            __atomic_store_n(&forceSlowRefresh_, 1U, __ATOMIC_RELEASE);
        }
        if (__atomic_exchange_n(&pendingChgCtrlReset_, 0U, __ATOMIC_ACQ_REL) != 0U) {
            tb376fc_pwr_chg_ctrl_reset_applied(&chgCtrl_);
            fwPolicy_.currentStartThr = 0U;
            fwPolicy_.currentEndThr = 0U;
        }

        // 1. Poll live ADSP "PMIC_RTR_ADSP_APPS" over shared GLINK (WITHOUT holding lock_!)
        pollAdspBattmgrGlink(sleptMs);

        // 2. Sample RO SPMI (PM7550BA QBG_MAIN 0x074f + BCL 0x0747 + VADC) & TSENS v2
        Tb376fcPwrSpmiSample spmiSnap;
        Tb376fcPwrTsensSample tsensSnap;
        zeroBytes(&spmiSnap, sizeof(spmiSnap));
        zeroBytes(&tsensSnap, sizeof(tsensSnap));
        (void)tb376fc_pwr_spmi_sample_ro(&spmiOps_, &arb_, &spmiSnap);
        (void)tb376fc_pwr_tsens_sample_ro(&tsensOps_, &tsensSnap);

        Tb376fcPwrResolvedStatus resolved;
        zeroBytes(&resolved, sizeof(resolved));
        int resRc = TB376FC_PWR_ERR_HW_ABSENT;
        uint64_t seq = 0ULL;
        uint32_t rawOcvPct = 0U;
        Tb376fcPwrGlinkSendFn extSend = nullptr;
        void *extSendCtx = nullptr;
        IOLockLock(lock_);
        if (tsensSnap.valid) {
            copyBytes(&lastTsensSnap_, &tsensSnap, sizeof(tsensSnap));
        }
        if (battmgr_.online && glinkSend_) {
            extSend = glinkSend_;
            extSendCtx = glinkSendCtx_;
        }
        resRc = tb376fc_pwr_resolve_snapshot_filtered(
            &spmiSnap,
            lastTsensSnap_.valid ? &lastTsensSnap_ : nullptr,
            &battmgr_,
            bootVoltageMv_,
            sleptMs,
            &socFilter_,
            &resolved);
        rawOcvPct = socFilter_.lastRawOcvPct;
        if (resRc == TB376FC_PWR_OK && resolved.hardwarePresent) {
            seq = ++snapshotSeq_;
        }
        IOLockUnlock(lock_);
        if (extSend) {
            requestBattmgrRefreshUnlocked(extSend, extSendCtx);
        }

        if (resRc == TB376FC_PWR_OK && resolved.hardwarePresent) {
            const bool usbChanged =
                tb376fc_pwr_poll_policy_note_usb(&pollPolicy_, resolved.externalConnected);
            if (usbChanged) {
                __atomic_store_n(&forceSlowRefresh_, 1U, __ATOMIC_RELEASE);
            }
            __atomic_fetch_add(&pendingLifetimeElapsedMs_, sleptMs, __ATOMIC_RELAXED);
            applyResolvedStatus(resolved, seq);
            if (usbChanged) {
                // Notify 0 Hz S2Idle workers (Audio Tier-4 & USB OTG) AFTER publishing
                // tb376fc_pwr_last_usb_online + update_count with release semantics.
                tb376fc_audio_notify_wake();
                tb376fc_usb_otg_notify_wake();
            }
            recordStandbyTelemetry(resolved, tsensSnap);
            if (fwPolicy_.chgCtrlEnabled) {
                applyChargeControlStep(standbyRingIsActive() != 0U);
            }
            if (resolved.chargeLimitValid) {
                const uint32_t limPacked =
                    ((resolved.chargeLimitEn != 0U ? 1U : 0U) << 16) |
                    ((resolved.chargeLimitStartPct & 0xffU) << 8) |
                    (resolved.chargeLimitEndPct & 0xffU);
                if (limPacked != lastChgLimLogPacked_) {
                    lastChgLimLogPacked_ = limPacked;
                    IOLog("[tb376fc-pwr] chg-limit ro=%u en=%u thr=%u-%u%% ncr=0x%x\n",
                          fwPolicy_.chgCtrlEnabled ? 0U : 1U,
                          static_cast<unsigned>(resolved.chargeLimitEn),
                          static_cast<unsigned>(resolved.chargeLimitStartPct),
                          static_cast<unsigned>(resolved.chargeLimitEndPct),
                          static_cast<unsigned>(resolved.notChargingReason));
                }
            }
            hbPollCounter_++;
            const uint32_t curSrc = static_cast<uint32_t>(resolved.source);
            const uint32_t curSoc = resolved.currentCapacityPct;
            if (curSrc != lastHbSrc_ || curSoc != lastHbSoc_ || (hbPollCounter_ % 5U) == 0U) {
                lastHbSrc_ = curSrc;
                lastHbSoc_ = curSoc;
                logHeartbeat(resolved, rawOcvPct);
            }
        }
    }
}

void Tb376fcSmartBattery::pollThreadEntry(void *arg, wait_result_t waitRes) {
    (void)waitRes;
    Tb376fcSmartBattery *self = static_cast<Tb376fcSmartBattery *>(arg);
    if (self) {
        self->pollLoop();
        __atomic_store_n(&self->pollThreadExited_, 1U, __ATOMIC_RELEASE);
        self->release();
    }
    thread_terminate(current_thread());
}

int Tb376fcSmartBattery::feedGlinkPacket(const void *pkt, size_t pktBytes) {
    if (!lock_ || __atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) {
        return TB376FC_PWR_ERR_HW_ABSENT;
    }
    Tb376fcPwrResolvedStatus resolved;
    zeroBytes(&resolved, sizeof(resolved));
    bool doApply = false;
    bool wakeNow = false;
    bool usbEdgeNow = false;
    uint64_t seq = 0ULL;
    IOLockLock(lock_);
    const uint32_t prevNotif = battmgr_.notifyCount;
    const int rc = tb376fc_pwr_battmgr_decode_packet(&battmgr_, pkt, pktBytes);
    if (rc == TB376FC_PWR_OK && battmgr_.notifyCount != prevNotif) {
        __atomic_fetch_add(&tb376fc_pwr_notify_count, 1U, __ATOMIC_RELAXED);
        if (battmgr_.lastNotifyCode == TB376FC_PWR_NOTIFY_USB_PLUGIN) {
            usbEdgeNow = true;
        }
        if (tb376fc_pwr_battmgr_notify_needs_refresh(battmgr_.lastNotifyCode)) {
            __atomic_store_n(&forceSlowRefresh_, 1U, __ATOMIC_RELEASE);
            wakeNow = true;
        }
    }
    if (rc == TB376FC_PWR_OK && battmgr_.valid) {
        doApply = (tb376fc_pwr_resolve_snapshot_filtered(
                       nullptr,
                       lastTsensSnap_.valid ? &lastTsensSnap_ : nullptr,
                       &battmgr_,
                       bootVoltageMv_,
                       0U,
                       &socFilter_,
                       &resolved) == TB376FC_PWR_OK) &&
                  resolved.hardwarePresent;
        if (doApply) {
            seq = ++snapshotSeq_;
        }
    }
    IOLockUnlock(lock_);
    if (doApply) {
        applyResolvedStatus(resolved, seq);
    }
    if (usbEdgeNow) {
        tb376fc_audio_notify_wake();
        tb376fc_usb_otg_notify_wake();
        notifyUsbEdgeWake();
    } else if (wakeNow) {
        wakePollThread();
    }
    return rc;
}

void Tb376fcSmartBattery::setGlinkOnline(bool online, Tb376fcPwrGlinkSendFn sendFn, void *sendCtx) {
    if (!lock_ || __atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) return;
    IOLockLock(lock_);
    battmgr_.online = online;
    glinkSend_ = online ? sendFn : nullptr;
    glinkSendCtx_ = online ? sendCtx : nullptr;
    IOLockUnlock(lock_);
    if (online && sendFn) {
        requestBattmgrRefreshUnlocked(sendFn, sendCtx);
    }
    __atomic_store_n(&pendingChgCtrlReset_, 1U, __ATOMIC_RELEASE);
    if (online) {
        wakePollThread();
    }
}

namespace {

void tb376fcPwrNotifyPollWake() {
    __atomic_fetch_add(&gSmartBatteryActiveUsers, 1U, __ATOMIC_SEQ_CST);
    Tb376fcSmartBattery *svc = __atomic_load_n(&gSmartBattery, __ATOMIC_SEQ_CST);
    if (svc) {
        svc->wakePollThread();
    }
    __atomic_fetch_sub(&gSmartBatteryActiveUsers, 1U, __ATOMIC_RELEASE);
}

void tb376fcPwrNotifyUsbEdgeWake() {
    __atomic_fetch_add(&gSmartBatteryActiveUsers, 1U, __ATOMIC_SEQ_CST);
    Tb376fcSmartBattery *svc = __atomic_load_n(&gSmartBattery, __ATOMIC_SEQ_CST);
    if (svc) {
        svc->notifyUsbEdgeWake();
    }
    __atomic_fetch_sub(&gSmartBatteryActiveUsers, 1U, __ATOMIC_RELEASE);
}

}  // namespace

extern "C" void tb376fc_pwr_probe(void) {
    uint32_t probeArg = 0U;
    (void)PE_parse_boot_argn("tb376fc-battery-probe", &probeArg, sizeof(probeArg));
    if (probeArg == 0U) {
        return;
    }
    XnuPwrHwContext hw;
    zeroBytes(&hw, sizeof(hw));
    if (!mapRoWindow(TB376FC_PWR_SPMI_CORE_PHYS, TB376FC_PWR_SPMI_CORE_SIZE, &hw.spmiCore) ||
        !mapRoWindow(TB376FC_PWR_SPMI_OBSRVR_PHYS, TB376FC_PWR_SPMI_OBSRVR_SIZE, &hw.spmiObsrvr)) {
        tb376fc_pwr_probe_status = TB376FC_PWR_ERR_IO;
        unmapRoWindow(&hw.spmiObsrvr);
        unmapRoWindow(&hw.spmiCore);
        return;
    }
    for (uint32_t i = 0U; i < TB376FC_PWR_TSENS_COUNT; ++i) {
        (void)mapRoWindow(kTsensSrotPhys[i], TB376FC_PWR_TSENS_MAP_BYTES, &hw.tsensSrot[i]);
        (void)mapRoWindow(kTsensTmPhys[i], TB376FC_PWR_TSENS_MAP_BYTES, &hw.tsensTm[i]);
    }
    Tb376fcPwrSpmiOps spmiOps{&hw, xnuSpmiCoreRead32, xnuSpmiObsrvrRead32, xnuSpmiObsrvrWriteCmd32, xnuHwBarrier};
    Tb376fcPwrTsensOps tsensOps{&hw, xnuTsensSrotRead32, xnuTsensTmRead32};
    Tb376fcPwrProbeReport rep;
    zeroBytes(&rep, sizeof(rep));
    const int rc = tb376fc_pwr_run_probe_ro(&spmiOps, &tsensOps, &rep);
    tb376fc_pwr_probe_status = rc;
    tb376fc_pwr_last_soc_pct = rep.resolved.currentCapacityPct;
    tb376fc_pwr_last_vbat_mv = rep.resolved.voltageMv;
    tb376fc_pwr_last_temp_centi_c = rep.resolved.temperatureCentiDegC;
    tb376fc_pwr_last_usb_online = rep.resolved.externalConnected ? 1U : 0U;

    const uint32_t absDeci = (rep.tsens.avgDeciDegC < 0)
                                 ? (0U - static_cast<uint32_t>(rep.tsens.avgDeciDegC))
                                 : static_cast<uint32_t>(rep.tsens.avgDeciDegC);
    IOLog("[tb376fc-pwr] READ-ONLY PROBE rc=%d vbat=%uuV(ppid=0x%x) soc=%u%% usb=%u "
          "tsens_ok=%u(%u sens, avg=%d.%uC) ro_viol=%u\n",
          rc,
          static_cast<unsigned>(rep.spmi.vbatUv),
          static_cast<unsigned>(rep.spmi.vbatSourcePpid),
          static_cast<unsigned>(rep.resolved.currentCapacityPct),
          rep.resolved.externalConnected ? 1U : 0U,
          rep.tsens.valid ? 1U : 0U,
          static_cast<unsigned>(rep.tsens.sensorsValid),
          static_cast<int>(rep.tsens.avgDeciDegC / 10),
          static_cast<unsigned>(absDeci % 10U),
          static_cast<unsigned>(rep.readonlyViolationCount));

    for (uint32_t i = 0U; i < TB376FC_PWR_TSENS_COUNT; ++i) {
        unmapRoWindow(&hw.tsensTm[i]);
        unmapRoWindow(&hw.tsensSrot[i]);
    }
    unmapRoWindow(&hw.spmiObsrvr);
    unmapRoWindow(&hw.spmiCore);
    (void)tb376fc_vib_probe_run();
}

extern "C" void tb376fc_pwr_start(void) {
    uint32_t enableArg = 0U;
    uint32_t aliasArg = 0U;
    (void)PE_parse_boot_argn("tb376fc-battery", &enableArg, sizeof(enableArg));
    (void)PE_parse_boot_argn("tb376fc-smart-battery", &aliasArg, sizeof(aliasArg));
    if (enableArg == 0U && aliasArg == 0U) {
        return; // Strictly fail-closed OFF by default
    }
    uint32_t probeArg = 0U;
    (void)PE_parse_boot_argn("tb376fc-battery-probe", &probeArg, sizeof(probeArg));
    if (probeArg != 0U) {
        IOLog("[tb376fc-pwr] skipping active start: tb376fc-battery-probe=%u active\n",
              static_cast<unsigned>(probeArg));
        return;
    }
    if (__atomic_exchange_n(&gSmartBatteryStartOnce, 1U, __ATOMIC_ACQ_REL) != 0U ||
        __atomic_load_n(&gSmartBattery, __ATOMIC_ACQUIRE) != nullptr) {
        return;
    }
    if (!tb376fc_pwr_ensure_registered()) {
        IOLog("[tb376fc-pwr] ERROR: failed to register Tb376fcSmartBattery metaclass\n");
        return;
    }
    IOService *root = IOService::getResourceService();
    if (!root) {
        return;
    }
    Tb376fcSmartBattery *svc = OSTypeAlloc(Tb376fcSmartBattery);
    if (!svc || !svc->init()) {
        OSSafeReleaseNULL(svc);
        return;
    }
    if (!svc->attach(root) || !svc->start(root)) {
        if (svc->getProvider() == root) {
            svc->detach(root);
        }
        OSSafeReleaseNULL(svc);
        return;
    }
    __atomic_store_n(&gSmartBattery, svc, __ATOMIC_SEQ_CST);
    // Provider root retains svc after attach(); release OSTypeAlloc reference cleanly.
    svc->release();
    (void)tb376fc_vib_probe_run();
    (void)tb376fc_camera_start();
    (void)tb376fc_sdcard_start();
}

extern "C" int tb376fc_pwr_feed_glink_rx(const void *pkt, size_t pktBytes) {
    __atomic_fetch_add(&gSmartBatteryActiveUsers, 1U, __ATOMIC_SEQ_CST);
    Tb376fcSmartBattery *svc = __atomic_load_n(&gSmartBattery, __ATOMIC_SEQ_CST);
    const int rc = svc ? svc->feedGlinkPacket(pkt, pktBytes) : TB376FC_PWR_ERR_HW_ABSENT;
    __atomic_fetch_sub(&gSmartBatteryActiveUsers, 1U, __ATOMIC_RELEASE);
    return rc;
}

extern "C" void tb376fc_pwr_set_glink_online(bool online, Tb376fcPwrGlinkSendFn sendFn, void *sendCtx) {
    __atomic_fetch_add(&gSmartBatteryActiveUsers, 1U, __ATOMIC_SEQ_CST);
    Tb376fcSmartBattery *svc = __atomic_load_n(&gSmartBattery, __ATOMIC_SEQ_CST);
    if (svc) {
        svc->setGlinkOnline(online, sendFn, sendCtx);
    }
    __atomic_fetch_sub(&gSmartBatteryActiveUsers, 1U, __ATOMIC_RELEASE);
}

extern "C" bool tb376fc_pwr_is_active(void) {
    return __atomic_load_n(&gSmartBattery, __ATOMIC_ACQUIRE) != nullptr;
}

#else  // TB376FC_PWR_HOST_TEST

namespace {
Tb376fcPwrBattmgrState gHostBattmgr{};
bool gHostBattmgrInited = false;
Tb376fcPwrGlinkSendFn gHostSendFn = nullptr;
void *gHostSendCtx = nullptr;

void tb376fcPwrNotifyPollWake() {}
void tb376fcPwrNotifyUsbEdgeWake() {}
}  // namespace

extern "C" void tb376fc_pwr_probe(void) {}
extern "C" void tb376fc_pwr_start(void) {}

extern "C" int tb376fc_pwr_feed_glink_rx(const void *pkt, size_t pktBytes) {
    if (!gHostBattmgrInited) {
        tb376fc_pwr_battmgr_init(&gHostBattmgr);
        gHostBattmgrInited = true;
    }
    return tb376fc_pwr_battmgr_decode_packet(&gHostBattmgr, pkt, pktBytes);
}

extern "C" void tb376fc_pwr_set_glink_online(bool online, Tb376fcPwrGlinkSendFn sendFn, void *sendCtx) {
    if (!gHostBattmgrInited) {
        tb376fc_pwr_battmgr_init(&gHostBattmgr);
        gHostBattmgrInited = true;
    }
    gHostBattmgr.online = online;
    gHostSendFn = online ? sendFn : nullptr;
    gHostSendCtx = online ? sendCtx : nullptr;
    (void)gHostSendFn;
    (void)gHostSendCtx;
}

extern "C" bool tb376fc_pwr_is_active(void) {
    return false;
}

#endif  // !TB376FC_PWR_HOST_TEST
