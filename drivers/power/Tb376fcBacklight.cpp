// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735 / TUNAP)
// Lenovo Xiaoxin Pad Pro 13 (TB376FC / SM8735P) — RTC, Backlight & S2Idle Driver:
//   1. Non-Destructive PMK8550 SPMI RTC + 24A446 IORTC Subclass (0 SPMI HW writes)
//   2. CSOT NT36536 Dual-DSI 12-Bit MIPI DCS 0x51 Backlight & Smooth Ramp
//   3. Safe S2Idle & Hall-Folio Quiesce Coordinator

#include "Tb376fcBacklight.h"
#include "Tb376fcStandbyTier1.h"

#ifndef TB376FC_RTC_HOST_TEST
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/rtc/IORTCController.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSNumber.h>
#include <pexpert/pexpert.h>
extern "C" {
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/mount.h>
#include <sys/uio.h>
#include <sys/vnode.h>
#include <sys/vnode_if.h>
}
#endif

extern "C" {

volatile uint32_t tb376fc_rtc_bl_boot_mode     = TB376FC_RTC_BL_MODE_OFF;
volatile int      tb376fc_rtc_last_probe_rc    = TB376FC_RTC_ERR_DISABLED;
volatile uint64_t tb376fc_rtc_last_utc_sec     = 0ULL;
volatile int64_t  tb376fc_rtc_sw_offset_sec    = 0LL;
volatile uint32_t tb376fc_rtc_spmi_writes      = 0U; // Strictly 0 forever
volatile uint64_t tb376fc_rtc_utc_bootarg_sec  = 0ULL;
volatile uint32_t tb376fc_rtc_persist_loaded   = 0U;
volatile uint32_t tb376fc_rtc_persist_writes   = 0U;
volatile int      tb376fc_rtc_persist_last_err = 0;
volatile uint32_t tb376fc_bl_dcs_dbv              = 0U;
volatile uint32_t tb376fc_bl_dcs_tx_count         = 0U;
volatile uint32_t tb376fc_s2idle_current_state    = TB376FC_S2IDLE_STATE_ACTIVE;
volatile uint32_t tb376fc_s2idle_cycles_completed = 0U;
volatile uint32_t tb376fc_s2idle_last_dur_ms      = 0U;
volatile uint32_t tb376fc_s2idle_last_wake_src    = TB376FC_S2IDLE_WAKE_NONE;
volatile uint32_t tb376fc_s2idle_last_err         = 0U;

/* Weak fallback stubs for 24 KiB standby telemetry ring (strongly overridden by
 * libTb376fcSmartBattery.a when linked; guarantees clean standalone archive links). */
__attribute__((weak)) void tb376fc_pwr_ring_set_active(uint32_t active) {
    (void)active;
}
__attribute__((weak)) void tb376fc_pwr_ring_note_wake(uint32_t wakeReason) {
    (void)wakeReason;
}
__attribute__((weak)) void tb376fc_vpu_notify_s2idle(uint32_t s2idleState) {
    (void)s2idleState;
}
__attribute__((weak)) void tb376fc_a825_notify_wake(void) {}

extern void tb376fc_a1_s2idle_sync_power_state(uint32_t s2idleState, uint32_t wakeReason);

} // extern "C"

namespace {

inline void zeroBytes(void *dst, size_t len) {
    volatile uint8_t *p = static_cast<volatile uint8_t *>(dst);
    for (size_t i = 0U; i < len; ++i) {
        p[i] = 0U;
    }
}

[[maybe_unused]] inline void copyBytes(void *dst, const void *src, size_t len) {
    uint8_t *d = static_cast<uint8_t *>(dst);
    const uint8_t *s = static_cast<const uint8_t *>(src);
    for (size_t i = 0U; i < len; ++i) {
        d[i] = s[i];
    }
}

inline uint32_t popcount32(uint32_t x) {
    uint32_t c = 0U;
    while (x != 0U) {
        c += (x & 1U);
        x >>= 1U;
    }
    return c;
}

inline bool rangesOverlap(uint64_t aStart, uint64_t aLen, uint64_t bStart, uint64_t bEnd) {
    if (aLen == 0ULL) {
        return (aStart >= bStart && aStart < bEnd);
    }
    const uint64_t aEndMinus1 = aStart + (aLen - 1ULL);
    return (aStart < bEnd) && (aEndMinus1 >= bStart);
}

int findSpmiApidForPpid(const Tb376fcRtcSpmiRoOps *ops, uint16_t targetPpid, int32_t *outApid) {
    if (!ops || !ops->coreRead32 || !outApid) return TB376FC_RTC_ERR_BAD_ARG;
    *outApid = -1;
    uint32_t hwVer = 0U;
    if (ops->coreRead32(ops->ctx, 0U, &hwVer) != 0) {
        return TB376FC_RTC_ERR_IO;
    }
    if (hwVer < TB376FC_RTC_SPMI_V7_MIN || hwVer >= TB376FC_RTC_SPMI_V7_MAX_EXCL) {
        return TB376FC_RTC_ERR_HW_ABSENT;
    }
    for (uint32_t apid = 0U; apid < TB376FC_RTC_SPMI_V7_MAX_APIDS; ++apid) {
        const uint32_t off = TB376FC_RTC_SPMI_V7_APID_MAP + (4U * apid);
        if (off + 4U > TB376FC_RTC_SPMI_CORE_SIZE) break;
        uint32_t entry = 0U;
        if (ops->coreRead32(ops->ctx, off, &entry) != 0) {
            return TB376FC_RTC_ERR_IO;
        }
        if (entry == 0U) continue;
        const uint16_t ppid = static_cast<uint16_t>((entry >> 8U) & 0x0FFFU);
        if (ppid == targetPpid) {
            *outApid = static_cast<int32_t>(apid);
            return TB376FC_RTC_OK;
        }
    }
    return TB376FC_RTC_ERR_HW_ABSENT;
}

int readRtc32Once(const Tb376fcRtcSpmiRoOps *ops, uint32_t apid, uint32_t *outSec, uint32_t *ioReadCount) {
    uint8_t b[4] = {0U, 0U, 0U, 0U};
    for (uint8_t i = 0U; i < 4U; ++i) {
        const int rc = tb376fc_rtc_spmi_read_byte_ro(
            ops, apid, static_cast<uint8_t>(TB376FC_RTC_REG_RDATA0 + i), &b[i]);
        if (rc != TB376FC_RTC_OK) return rc;
        if (ioReadCount) *ioReadCount += 1U;
    }
    *outSec = static_cast<uint32_t>(b[0]) |
              (static_cast<uint32_t>(b[1]) << 8U) |
              (static_cast<uint32_t>(b[2]) << 16U) |
              (static_cast<uint32_t>(b[3]) << 24U);
    return TB376FC_RTC_OK;
}

} // namespace

extern "C" {

void tb376fc_rtc_bl_resolve_boot_config(int hasProbe, uint32_t probeVal,
                                        int hasRtc, uint32_t rtcVal,
                                        int hasBl, uint32_t blVal,
                                        int hasS2Idle, uint32_t s2idleVal,
                                        Tb376fcRtcBlBootConfig *outCfg) {
    if (!outCfg) return;
    zeroBytes(outCfg, sizeof(*outCfg));
    if (hasProbe && probeVal != 0U) {
        outCfg->topMode = TB376FC_RTC_BL_MODE_PROBE_RO;
        outCfg->probeReadOnly = 1U;
        return;
    }
    const uint8_t r = (hasRtc && rtcVal != 0U) ? 1U : 0U;
    const uint8_t b = (hasBl && blVal != 0U) ? 1U : 0U;
    const uint8_t s = (hasS2Idle && s2idleVal != 0U) ? 1U : 0U;
    if (r || b || s) {
        outCfg->topMode = TB376FC_RTC_BL_MODE_ACTIVE;
        outCfg->rtcEnabled = r;
        outCfg->backlightEnabled = b;
        outCfg->s2idleEnabled = s;
    } else {
        outCfg->topMode = TB376FC_RTC_BL_MODE_OFF;
    }
}

int tb376fc_rtc_is_forbidden_phys_range(uint64_t physAddr, uint64_t byteLen) {
    if (byteLen > 0ULL && (byteLen - 1ULL) > (0xFFFFFFFFFFFFFFFFULL - physAddr)) {
        return 1; // Reject u64 wraparound
    }
    // Unbacked TLMM tile gap [0x0f000000, 0x0f100000)
    if (rangesOverlap(physAddr, byteLen,
                      TB376FC_RTC_FORBIDDEN_TLMM_GAP_BASE,
                      TB376FC_RTC_FORBIDDEN_TLMM_GAP_BASE + TB376FC_RTC_FORBIDDEN_TLMM_GAP_SIZE)) {
        return 1;
    }
    // Display rdump + cont_splash carveouts [0xfc800000, 0xff400000)
    if (rangesOverlap(physAddr, byteLen,
                      TB376FC_RTC_FORBIDDEN_RDUMP_BASE,
                      TB376FC_RTC_FORBIDDEN_SPLASH_END)) {
        return 1;
    }
    // Upper High DRAM TZ/hypervisor carveout [0x9f4110000, 0xa00000000)
    if (rangesOverlap(physAddr, byteLen,
                      TB376FC_RTC_FORBIDDEN_HIGH_BASE,
                      TB376FC_RTC_FORBIDDEN_HIGH_END)) {
        return 1;
    }
    // Mutating SPMI Arbiter apertures (CNFG, INTR, CHNLS) are strictly forbidden!
    if (rangesOverlap(physAddr, byteLen, TB376FC_RTC_SPMI_CNFG_PHYS, TB376FC_RTC_SPMI_CNFG_PHYS + TB376FC_RTC_SPMI_CNFG_SIZE) ||
        rangesOverlap(physAddr, byteLen, TB376FC_RTC_SPMI_INTR_PHYS, TB376FC_RTC_SPMI_INTR_PHYS + TB376FC_RTC_SPMI_INTR_SIZE) ||
        rangesOverlap(physAddr, byteLen, TB376FC_RTC_SPMI_CHNLS_PHYS, TB376FC_RTC_SPMI_CHNLS_PHYS + TB376FC_RTC_SPMI_CHNLS_SIZE)) {
        return 1;
    }
    return 0;
}

uint32_t tb376fc_rtc_spmi_build_read_cmd(uint8_t regOff) {
    return (TB376FC_RTC_SPMI_OP_EXT_READL << 27U) | (static_cast<uint32_t>(regOff) << 4U);
}

int tb376fc_rtc_spmi_validate_read_cmd(uint32_t cmdVal) {
    const uint32_t op = (cmdVal >> 27U) & 0x1FU;
    if (op != TB376FC_RTC_SPMI_OP_EXT_READL || (cmdVal & 0x07FFF00FU) != 0U) {
        return TB376FC_RTC_ERR_READ_ONLY;
    }
    return TB376FC_RTC_OK;
}

int tb376fc_rtc_spmi_read_byte_ro(const Tb376fcRtcSpmiRoOps *ops, uint32_t apid,
                                  uint8_t regOff, uint8_t *outByte) {
    if (!ops || !ops->obsRead32 || !ops->obsTriggerReadCmd32 || !outByte ||
        apid >= TB376FC_RTC_SPMI_V7_MAX_APIDS) {
        return TB376FC_RTC_ERR_BAD_ARG;
    }
    *outByte = 0U;
    const uint32_t baseOff = apid * TB376FC_RTC_SPMI_V7_OBS_STRIDE;
    if (baseOff + 0x20U > TB376FC_RTC_SPMI_OBSRVR_SIZE) {
        return TB376FC_RTC_ERR_OUT_OF_RANGE;
    }
    const uint32_t cmd = tb376fc_rtc_spmi_build_read_cmd(regOff);
    if (tb376fc_rtc_spmi_validate_read_cmd(cmd) != TB376FC_RTC_OK) {
        return TB376FC_RTC_ERR_READ_ONLY;
    }
    int lastRc = TB376FC_RTC_ERR_IO;
    for (uint32_t attempt = 0U; attempt < 8U; ++attempt) {
#ifndef TB376FC_RTC_HOST_TEST
        if (attempt > 0U) {
            IODelay(200U * attempt);
        }
#endif
        if (ops->obsTriggerReadCmd32(ops->ctx, baseOff + TB376FC_RTC_SPMI_CMD_OFF, cmd) != 0) {
            lastRc = TB376FC_RTC_ERR_IO;
            continue;
        }
        uint32_t sts = 0U;
        bool readErr = false;
        for (uint32_t iter = 0U; iter < 2000U; ++iter) {
            if (ops->obsRead32(ops->ctx, baseOff + TB376FC_RTC_SPMI_STATUS_OFF, &sts) != 0) {
                readErr = true;
                break;
            }
            if (sts != 0U) break;
        }
        if (readErr) {
            lastRc = TB376FC_RTC_ERR_IO;
            continue;
        }
        if (sts == 0U) {
            lastRc = TB376FC_RTC_ERR_TIMEOUT;
            continue;
        }
        if ((sts & 0x01U) == 0U || (sts & 0x0EU) != 0U) {
            lastRc = TB376FC_RTC_ERR_IO;
            continue;
        }
        uint32_t rdata = 0U;
        if (ops->obsRead32(ops->ctx, baseOff + TB376FC_RTC_SPMI_RDATA0_OFF, &rdata) != 0) {
            lastRc = TB376FC_RTC_ERR_IO;
            continue;
        }
        *outByte = static_cast<uint8_t>(rdata & 0xFFU);
        return TB376FC_RTC_OK;
    }
    return lastRc;
}

int tb376fc_rtc_probe_and_anchor_ro(Tb376fcRtcState *st,
                                    const Tb376fcRtcSpmiRoOps *ops,
                                    uint64_t floorUtcSec) {
    if (!st || !ops || !ops->readCntvct) return TB376FC_RTC_ERR_BAD_ARG;
    zeroBytes(st, sizeof(*st));
    st->resolvedApid = -1;
    st->floorUtcSeconds = (floorUtcSec != 0ULL) ? floorUtcSec : TB376FC_RTC_DEFAULT_FLOOR_SEC;

    // Resolve SID=0 PMK8550 RTC PPID: prefer 0x0061 (running.dts rtc@6100), fallback 0x0060 (rtc@6000)
    int32_t apid = -1;
    uint16_t chosenPpid = TB376FC_RTC_PPID_PMK8550_DTS;
    if (findSpmiApidForPpid(ops, TB376FC_RTC_PPID_PMK8550_DTS, &apid) != TB376FC_RTC_OK) {
        chosenPpid = TB376FC_RTC_PPID_PMK8550_LEGACY;
        const int frc = findSpmiApidForPpid(ops, TB376FC_RTC_PPID_PMK8550_LEGACY, &apid);
        if (frc != TB376FC_RTC_OK) return frc;
    }

    uint8_t ptype = 0U, psub = 0U, enCtl = 0U;
    int rc = tb376fc_rtc_spmi_read_byte_ro(ops, static_cast<uint32_t>(apid), TB376FC_RTC_REG_PERPH_TYPE, &ptype);
    if (rc != TB376FC_RTC_OK) return rc;
    rc = tb376fc_rtc_spmi_read_byte_ro(ops, static_cast<uint32_t>(apid), TB376FC_RTC_REG_PERPH_SUBTYPE, &psub);
    if (rc != TB376FC_RTC_OK) return rc;
    rc = tb376fc_rtc_spmi_read_byte_ro(ops, static_cast<uint32_t>(apid), TB376FC_RTC_REG_EN_CTL1, &enCtl);
    if (rc != TB376FC_RTC_OK) return rc;
    st->spmiReadCount += 3U;

    st->resolvedPpid = chosenPpid;
    st->resolvedApid = apid;
    st->perphType = ptype;
    st->perphSubtype = psub;
    st->rtcEnCtl = enCtl;
    const bool validRtcType = (ptype == 0x02U || ptype == 0x07U || ptype == TB376FC_RTC_PERPH_TYPE_EXPECTED);
    if (!validRtcType || psub == 0U || (enCtl & TB376FC_RTC_EN_BIT) == 0U) {
        return TB376FC_RTC_ERR_HW_ABSENT;
    }

    // Atomic double-read of RTC_RDATA0..3 (0x48..0x4B) to defeat byte-ripple rollover!
    uint32_t secA = 0U, secB = 0U;
    bool stable = false;
    for (uint32_t attempt = 0U; attempt < TB376FC_RTC_MAX_RIPPLE_RETRIES; ++attempt) {
        rc = readRtc32Once(ops, static_cast<uint32_t>(apid), &secA, &st->spmiReadCount);
        if (rc != TB376FC_RTC_OK) return rc;
        rc = readRtc32Once(ops, static_cast<uint32_t>(apid), &secB, &st->spmiReadCount);
        if (rc != TB376FC_RTC_OK) return rc;
        if (secA == secB) {
            stable = true;
            break;
        }
        st->rippleRetryCount += 1U;
    }
    if (!stable) {
        return TB376FC_RTC_ERR_UNSTABLE;
    }

    st->initialized = 1U;
    st->hwAnchored = 1U;
    st->resolvedPpid = chosenPpid;
    st->resolvedApid = apid;
    st->perphType = ptype;
    st->perphSubtype = psub;
    st->rtcEnCtl = enCtl;
    st->anchorHwSeconds = secA;
    st->anchorCntvct = ops->readCntvct(ops->ctx);
    if (static_cast<uint64_t>(secA) < st->floorUtcSeconds) {
        st->swOffsetSeconds = static_cast<int64_t>(st->floorUtcSeconds - static_cast<uint64_t>(secA));
    }
    __atomic_store_n(&tb376fc_rtc_sw_offset_sec, st->swOffsetSeconds, __ATOMIC_RELEASE);
    return TB376FC_RTC_OK;
}

int tb376fc_rtc_read_utc(const Tb376fcRtcState *st, uint64_t nowCntvct,
                         uint64_t *outSec, uint32_t *outNsec) {
    if (!st || !st->initialized || !outSec) return TB376FC_RTC_ERR_BAD_ARG;
    const uint64_t deltaTicks = (nowCntvct >= st->anchorCntvct) ? (nowCntvct - st->anchorCntvct) : 0ULL;
    const uint64_t monoSec = deltaTicks / TB376FC_RTC_CNTFRQ_HZ;
    const uint64_t remTicks = deltaTicks % TB376FC_RTC_CNTFRQ_HZ;
    const uint32_t nsec = static_cast<uint32_t>((remTicks * 100000ULL) / 1920ULL); // 1e9 / 19.2e6 = 100000 / 1920

    const uint64_t rawSec = static_cast<uint64_t>(st->anchorHwSeconds) + monoSec;
    uint64_t effSec = rawSec;
    if (st->swOffsetSeconds >= 0) {
        const uint64_t add = static_cast<uint64_t>(st->swOffsetSeconds);
        effSec = (rawSec <= 0x7FFFFFFFFFFFFFFFULL - add) ? (rawSec + add) : 0x7FFFFFFFFFFFFFFFULL;
    } else {
        const uint64_t sub = static_cast<uint64_t>(-(st->swOffsetSeconds + 1LL)) + 1ULL;
        effSec = (rawSec > sub) ? (rawSec - sub) : 0ULL;
    }
    if (effSec < st->floorUtcSeconds) {
        effSec = st->floorUtcSeconds;
    }

    *outSec = effSec;
    if (outNsec) *outNsec = nsec;
    __atomic_store_n(&tb376fc_rtc_last_utc_sec, effSec, __ATOMIC_RELEASE);
    return TB376FC_RTC_OK;
}

int tb376fc_rtc_set_utc_soft(Tb376fcRtcState *st, uint64_t nowCntvct, uint64_t newUtcSec) {
    if (!st || !st->initialized) return TB376FC_RTC_ERR_BAD_ARG;
    if (newUtcSec > 0x7FFFFFFFFFFFFFFFULL) return TB376FC_RTC_ERR_OUT_OF_RANGE;
    const uint64_t clampedTarget = (newUtcSec >= st->floorUtcSeconds) ? newUtcSec : st->floorUtcSeconds;
    const uint64_t deltaTicks = (nowCntvct >= st->anchorCntvct) ? (nowCntvct - st->anchorCntvct) : 0ULL;
    const uint64_t rawSec = static_cast<uint64_t>(st->anchorHwSeconds) + (deltaTicks / TB376FC_RTC_CNTFRQ_HZ);
    if (rawSec > 0x7FFFFFFFFFFFFFFFULL) return TB376FC_RTC_ERR_OUT_OF_RANGE;

    // Store signed software delta ONLY — strictly ZERO SPMI hardware writes!
    st->swOffsetSeconds = static_cast<int64_t>(clampedTarget - rawSec);
    __atomic_store_n(&tb376fc_rtc_sw_offset_sec, st->swOffsetSeconds, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_rtc_last_utc_sec, clampedTarget, __ATOMIC_RELEASE);
    return TB376FC_RTC_OK;
}

int tb376fc_rtc_format_nvram_offset(int64_t swOffsetSec, char *outBuf, size_t outCap) {
    if (!outBuf || outCap < 2U) return TB376FC_RTC_ERR_BAD_ARG;
    const bool neg = (swOffsetSec < 0);
    uint64_t mag = neg ? (static_cast<uint64_t>(-(swOffsetSec + 1LL)) + 1ULL)
                       : static_cast<uint64_t>(swOffsetSec);
    char rev[24];
    size_t n = 0U;
    do {
        rev[n++] = static_cast<char>('0' + (mag % 10ULL));
        mag /= 10ULL;
    } while (mag != 0ULL);
    const size_t need = (neg ? 1U : 0U) + n + 1U;
    if (outCap < need) return TB376FC_RTC_ERR_OUT_OF_RANGE;
    size_t pos = 0U;
    if (neg) outBuf[pos++] = '-';
    while (n > 0U) {
        outBuf[pos++] = rev[--n];
    }
    outBuf[pos] = '\0';
    return TB376FC_RTC_OK;
}

int tb376fc_rtc_parse_nvram_offset(const char *str, int64_t *outOffsetSec) {
    if (!str || !outOffsetSec || str[0] == '\0') return TB376FC_RTC_ERR_BAD_ARG;
    size_t i = 0U;
    bool neg = false;
    if (str[0] == '-') {
        neg = true;
        i = 1U;
    } else if (str[0] == '+') {
        i = 1U;
    }
    if (str[i] == '\0') return TB376FC_RTC_ERR_BAD_ARG;
    const uint64_t maxMag = neg ? 0x8000000000000000ULL : 0x7FFFFFFFFFFFFFFFULL;
    uint64_t acc = 0ULL;
    for (; str[i] != '\0'; ++i) {
        if (str[i] < '0' || str[i] > '9') return TB376FC_RTC_ERR_BAD_ARG;
        const uint64_t d = static_cast<uint64_t>(str[i] - '0');
        if (acc > (maxMag - d) / 10ULL) return TB376FC_RTC_ERR_OUT_OF_RANGE;
        acc = acc * 10ULL + d;
    }
    if (neg) {
        *outOffsetSec = (acc == 0x8000000000000000ULL)
                            ? (-0x7FFFFFFFFFFFFFFFLL - 1LL)
                            : -static_cast<int64_t>(acc);
    } else {
        *outOffsetSec = static_cast<int64_t>(acc);
    }
    return TB376FC_RTC_OK;
}

uint32_t tb376fc_rtc_crc32(const uint8_t *data, size_t len) {
    if (!data && len != 0U) return 0U;
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0U; i < len; ++i) {
        crc ^= static_cast<uint32_t>(data[i]);
        for (unsigned bit = 0U; bit < 8U; ++bit) {
            const uint32_t mask = static_cast<uint32_t>(-(static_cast<int32_t>(crc & 1U)));
            crc = (crc >> 1U) ^ (0xEDB88320U & mask);
        }
    }
    return ~crc;
}

int tb376fc_rtc_parse_utc_bootarg(const char *str, uint64_t *outUtcSec) {
    if (!str || !outUtcSec) return TB376FC_RTC_ERR_BAD_ARG;
    size_t i = 0U;
    while (str[i] == ' ' || str[i] == '\t') {
        ++i;
    }
    if (str[i] == '\0') return TB376FC_RTC_ERR_BAD_ARG;
    uint64_t acc = 0ULL;
    size_t digits = 0U;
    while (str[i] >= '0' && str[i] <= '9') {
        const uint64_t d = static_cast<uint64_t>(str[i] - '0');
        if (acc > (TB376FC_RTC_MAX_VALID_UTC_SEC - d) / 10ULL) {
            return TB376FC_RTC_ERR_OUT_OF_RANGE;
        }
        acc = acc * 10ULL + d;
        ++digits;
        ++i;
    }
    while (str[i] == ' ' || str[i] == '\t') {
        ++i;
    }
    if (digits == 0U || str[i] != '\0') {
        return TB376FC_RTC_ERR_BAD_ARG;
    }
    if (acc < TB376FC_RTC_DEFAULT_FLOOR_SEC || acc > TB376FC_RTC_MAX_VALID_UTC_SEC) {
        return TB376FC_RTC_ERR_OUT_OF_RANGE;
    }
    *outUtcSec = acc;
    return TB376FC_RTC_OK;
}

uint64_t tb376fc_rtc_resolve_effective_floor(uint64_t platformFloor, uint64_t bootArgUtcSec) {
    uint64_t eff = TB376FC_RTC_DEFAULT_FLOOR_SEC;
    if (platformFloor > eff && platformFloor <= TB376FC_RTC_MAX_VALID_UTC_SEC) {
        eff = platformFloor;
    }
    if (bootArgUtcSec > eff && bootArgUtcSec <= TB376FC_RTC_MAX_VALID_UTC_SEC) {
        eff = bootArgUtcSec;
    }
    return eff;
}

int tb376fc_rtc_encode_offset_record(const Tb376fcRtcState *st, uint64_t nowCntvct,
                                     uint32_t flags, uint8_t outBuf[TB376FC_RTC_OFFSET_RECORD_BYTES]) {
    if (!st || !st->initialized || !outBuf) return TB376FC_RTC_ERR_BAD_ARG;
    uint64_t utcSec = 0ULL;
    const int rrc = tb376fc_rtc_read_utc(st, nowCntvct, &utcSec, nullptr);
    if (rrc != TB376FC_RTC_OK) return rrc;
    if (utcSec < TB376FC_RTC_DEFAULT_FLOOR_SEC || utcSec > TB376FC_RTC_MAX_VALID_UTC_SEC) {
        return TB376FC_RTC_ERR_OUT_OF_RANGE;
    }

    const uint64_t deltaTicks = (nowCntvct >= st->anchorCntvct) ? (nowCntvct - st->anchorCntvct) : 0ULL;
    const uint64_t rawSec64 = static_cast<uint64_t>(st->anchorHwSeconds) + (deltaTicks / TB376FC_RTC_CNTFRQ_HZ);
    const uint32_t rawSec32 = (rawSec64 > 0xFFFFFFFFULL) ? 0xFFFFFFFFU : static_cast<uint32_t>(rawSec64);

    static const uint8_t kMagic[8] = {'T', 'B', 'R', 'T', 'C', '8', 'P', '1'};
    zeroBytes(outBuf, TB376FC_RTC_OFFSET_RECORD_BYTES);
    copyBytes(outBuf, kMagic, 8U);

    auto putLe32 = [](uint8_t *dst, uint32_t v) {
        dst[0] = static_cast<uint8_t>(v & 0xFFU);
        dst[1] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
        dst[2] = static_cast<uint8_t>((v >> 16U) & 0xFFU);
        dst[3] = static_cast<uint8_t>((v >> 24U) & 0xFFU);
    };
    auto putLe64 = [&](uint8_t *dst, uint64_t v) {
        putLe32(dst, static_cast<uint32_t>(v & 0xFFFFFFFFULL));
        putLe32(dst + 4U, static_cast<uint32_t>((v >> 32U) & 0xFFFFFFFFULL));
    };

    putLe32(outBuf + 8U,  TB376FC_RTC_OFFSET_VERSION);
    putLe32(outBuf + 12U, flags);
    putLe64(outBuf + 16U, static_cast<uint64_t>(st->swOffsetSeconds));
    putLe64(outBuf + 24U, utcSec);
    putLe32(outBuf + 32U, rawSec32);
    putLe32(outBuf + 36U, 0U);
    const uint32_t crc = tb376fc_rtc_crc32(outBuf, 40U);
    putLe32(outBuf + 40U, crc);
    putLe32(outBuf + 44U, ~crc);
    return TB376FC_RTC_OK;
}

int tb376fc_rtc_decode_offset_record(const uint8_t *buf, size_t len,
                                     Tb376fcRtcOffsetRecord *outRec) {
    if (!buf || !outRec || len < TB376FC_RTC_OFFSET_RECORD_BYTES) {
        return TB376FC_RTC_ERR_BAD_ARG;
    }
    static const uint8_t kMagic[8] = {'T', 'B', 'R', 'T', 'C', '8', 'P', '1'};
    for (size_t i = 0U; i < 8U; ++i) {
        if (buf[i] != kMagic[i]) return TB376FC_RTC_ERR_BAD_ARG;
    }
    auto getLe32 = [](const uint8_t *src) -> uint32_t {
        return static_cast<uint32_t>(src[0]) |
               (static_cast<uint32_t>(src[1]) << 8U) |
               (static_cast<uint32_t>(src[2]) << 16U) |
               (static_cast<uint32_t>(src[3]) << 24U);
    };
    auto getLe64 = [&](const uint8_t *src) -> uint64_t {
        return static_cast<uint64_t>(getLe32(src)) |
               (static_cast<uint64_t>(getLe32(src + 4U)) << 32U);
    };

    const uint32_t ver = getLe32(buf + 8U);
    if (ver != TB376FC_RTC_OFFSET_VERSION) return TB376FC_RTC_ERR_BAD_ARG;
    const uint32_t storedCrc = getLe32(buf + 40U);
    const uint32_t storedInv = getLe32(buf + 44U);
    const uint32_t calcCrc = tb376fc_rtc_crc32(buf, 40U);
    if (storedCrc != calcCrc || storedInv != ~calcCrc) {
        return TB376FC_RTC_ERR_BAD_ARG;
    }

    const uint32_t flags = getLe32(buf + 12U);
    const int64_t swOff = static_cast<int64_t>(getLe64(buf + 16U));
    const uint64_t savedUtc = getLe64(buf + 24U);
    const uint32_t savedHw = getLe32(buf + 32U);
    if (savedUtc < TB376FC_RTC_DEFAULT_FLOOR_SEC || savedUtc > TB376FC_RTC_MAX_VALID_UTC_SEC) {
        return TB376FC_RTC_ERR_OUT_OF_RANGE;
    }

    outRec->swOffsetSeconds = swOff;
    outRec->savedUtcSeconds = savedUtc;
    outRec->savedHwSeconds = savedHw;
    outRec->flags = flags;
    return TB376FC_RTC_OK;
}

int tb376fc_rtc_apply_persisted_record(Tb376fcRtcState *st,
                                       const Tb376fcRtcOffsetRecord *rec,
                                       uint64_t nowCntvct,
                                       uint64_t bootArgUtcSec,
                                       int *outDidUpdate,
                                       uint64_t *outAppliedUtc) {
    if (outDidUpdate) *outDidUpdate = 0;
    if (outAppliedUtc) *outAppliedUtc = 0ULL;
    if (!st || !st->initialized || !rec) return TB376FC_RTC_ERR_BAD_ARG;

    uint64_t curUtc = 0ULL;
    const int rrc = tb376fc_rtc_read_utc(st, nowCntvct, &curUtc, nullptr);
    if (rrc != TB376FC_RTC_OK) return rrc;
    if (outAppliedUtc) *outAppliedUtc = curUtc;

    const uint64_t deltaTicks = (nowCntvct >= st->anchorCntvct) ? (nowCntvct - st->anchorCntvct) : 0ULL;
    const uint64_t rawSec = static_cast<uint64_t>(st->anchorHwSeconds) + (deltaTicks / TB376FC_RTC_CNTFRQ_HZ);
    if (rawSec > 0x7FFFFFFFFFFFFFFFULL) return TB376FC_RTC_ERR_OUT_OF_RANGE;

    uint64_t candUtc = 0ULL;
    if (rawSec + 60ULL >= static_cast<uint64_t>(rec->savedHwSeconds)) {
        // PMK8550 hardware RTC stayed continuous across reboot -> preserve exact elapsed wall-clock time!
        if (rec->swOffsetSeconds >= 0) {
            const uint64_t add = static_cast<uint64_t>(rec->swOffsetSeconds);
            if (rawSec > TB376FC_RTC_MAX_VALID_UTC_SEC - add) {
                return TB376FC_RTC_ERR_OUT_OF_RANGE;
            }
            candUtc = rawSec + add;
        } else {
            const uint64_t sub = static_cast<uint64_t>(-(rec->swOffsetSeconds + 1LL)) + 1ULL;
            if (rawSec <= sub) return TB376FC_RTC_ERR_OUT_OF_RANGE;
            candUtc = rawSec - sub;
        }
    } else {
        // PMIC power-loss reset detected (hw_sec rolled back): avoid jumping backward/wildly; anchor to savedUtc.
        candUtc = rec->savedUtcSeconds;
    }

    if (candUtc < TB376FC_RTC_DEFAULT_FLOOR_SEC || candUtc > TB376FC_RTC_MAX_VALID_UTC_SEC) {
        return TB376FC_RTC_ERR_OUT_OF_RANGE;
    }

    // If host explicitly injected a newer tb376fc-utc boot-arg (> 120s ahead of persisted), keep boot-arg!
    if (bootArgUtcSec >= TB376FC_RTC_DEFAULT_FLOOR_SEC &&
        bootArgUtcSec <= TB376FC_RTC_MAX_VALID_UTC_SEC &&
        bootArgUtcSec > candUtc + 120ULL) {
        if (outDidUpdate) *outDidUpdate = 0;
        if (outAppliedUtc) *outAppliedUtc = curUtc;
        return TB376FC_RTC_OK;
    }

    if (candUtc < st->floorUtcSeconds) {
        if (outDidUpdate) *outDidUpdate = 0;
        if (outAppliedUtc) *outAppliedUtc = curUtc;
        return TB376FC_RTC_OK;
    }

    st->swOffsetSeconds = static_cast<int64_t>(candUtc - rawSec);
    __atomic_store_n(&tb376fc_rtc_sw_offset_sec, st->swOffsetSeconds, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_rtc_last_utc_sec, candUtc, __ATOMIC_RELEASE);
    if (outDidUpdate) *outDidUpdate = (candUtc != curUtc) ? 1 : 0;
    if (outAppliedUtc) *outAppliedUtc = candUtc;
    return TB376FC_RTC_OK;
}

} // extern "C"

namespace {

// 21-point perceptual millinits table (slider 0%..100% in 5% steps -> 2,000 .. 600,000 millinits)
constexpr uint32_t kPerceptualMillinits21[21] = {
      2000U,   3000U,   6000U,  11000U,  19000U,
     30000U,  44000U,  62000U,  82000U, 106000U,
    134000U, 165000U, 200000U, 238000U, 280000U,
    326000U, 375000U, 428000U, 484000U, 541000U,
    600000U
};

bool checkMdssGdscAndAhbOn(const Tb376fcBlDsiHwOps *ops, uint32_t *outGdscr) {
    uint32_t gdscr = 0U, ahb = 0U;
    if (ops->read32(ops->ctx, TB376FC_BL_DISPCC_PHYS + TB376FC_BL_DISPCC_CORE_GDSCR, &gdscr) != 0) {
        return false;
    }
    if (ops->read32(ops->ctx, TB376FC_BL_DISPCC_PHYS + TB376FC_BL_DISPCC_AHB_CBCR, &ahb) != 0) {
        return false;
    }
    if (outGdscr) *outGdscr = gdscr;
    return ((gdscr & TB376FC_BL_GDSCR_PWR_ON) != 0U) && ((ahb & TB376FC_BL_CBCR_CLK_OFF) == 0U);
}

int txSingleDsiController(const Tb376fcBlDsiHwOps *ops, uint32_t ctrlIdx, uint64_t dsiBase,
                          const Tb376fcBlDcsPacket *pkt, Tb376fcBacklightRamp *rampOpt) {
    uint32_t ctrlReg = 0U;
    if (ops->read32(ops->ctx, dsiBase + TB376FC_BL_DSI_CTRL, &ctrlReg) != 0) {
        return TB376FC_RTC_ERR_IO;
    }
    if ((ctrlReg & TB376FC_BL_DSI_CTRL_EN) == 0U) {
        return TB376FC_RTC_ERR_HW_ABSENT;
    }

    uint32_t sts = 0U;
    bool idle = false;
    for (uint32_t iter = 0U; iter < 500U; ++iter) {
        if (ops->read32(ops->ctx, dsiBase + TB376FC_BL_DSI_STATUS, &sts) != 0) {
            return TB376FC_RTC_ERR_IO;
        }
        if ((sts & TB376FC_BL_DSI_STATUS_CMD_BUSY_MASK) == 0U) {
            idle = true;
            break;
        }
    }
    if (!idle) {
        if (rampOpt) rampOpt->busyAbortCount += 1U;
        return TB376FC_RTC_ERR_BUSY;
    }

    uint32_t dmaIova = 0U;
    if (ops->stageCmdDmaBuf) {
        if (ops->stageCmdDmaBuf(ops->ctx, ctrlIdx, pkt->qcomDmaBytes, &dmaIova) != 0) {
            return TB376FC_RTC_ERR_IO;
        }
    }

    if ((ctrlReg & TB376FC_BL_DSI_CTRL_CMD_EN) == 0U) {
        if (ops->write32(ops->ctx, dsiBase + TB376FC_BL_DSI_CTRL, ctrlReg | TB376FC_BL_DSI_CTRL_CMD_EN) != 0) {
            return TB376FC_RTC_ERR_IO;
        }
    }
    if (ops->write32(ops->ctx, dsiBase + TB376FC_BL_DSI_INT_CTRL, TB376FC_BL_DSI_INT_CMD_DMA_DONE) != 0) {
        return TB376FC_RTC_ERR_IO;
    }
    if (ops->write32(ops->ctx, dsiBase + TB376FC_BL_DSI_CMD_DMA_CTRL, TB376FC_BL_DSI_DMA_LP_MODE_BIT) != 0) {
        return TB376FC_RTC_ERR_IO;
    }
    if (ops->write32(ops->ctx, dsiBase + TB376FC_BL_DSI_DMA_BASE, dmaIova) != 0) {
        return TB376FC_RTC_ERR_IO;
    }
    if (ops->write32(ops->ctx, dsiBase + TB376FC_BL_DSI_DMA_LEN, 8U) != 0) {
        return TB376FC_RTC_ERR_IO;
    }
    if (ops->write32(ops->ctx, dsiBase + TB376FC_BL_DSI_CMD_DMA_SW_TRIGGER, 1U) != 0) {
        return TB376FC_RTC_ERR_IO;
    }

    for (uint32_t iter = 0U; iter < 500U; ++iter) {
        if (ops->read32(ops->ctx, dsiBase + TB376FC_BL_DSI_STATUS, &sts) != 0) {
            return TB376FC_RTC_ERR_IO;
        }
        if ((sts & TB376FC_BL_DSI_STATUS_CMD_BUSY_MASK) == 0U) {
            return TB376FC_RTC_OK;
        }
    }
    return TB376FC_RTC_ERR_TIMEOUT;
}

void fillS2IdlePolicy(const Tb376fcS2IdleCoordinator *coord, uint8_t changed, Tb376fcS2IdlePolicyOut *outPol) {
    if (!outPol) return;
    zeroBytes(outPol, sizeof(*outPol));
    outPol->state = coord->state;
    outPol->usbDebugKeepAlive = 1U;    // Hard invariant: USB debug/NCM stays alive!
    outPol->psciSystemOffAllowed = 0U; // Hard invariant: NEVER invoke PSCI SYSTEM_OFF!
    outPol->cxCollapseAllowed = 0U;    // Hard invariant: NEVER deep-collapse CX!
    outPol->targetDbv = coord->ramp.targetDbv;
    outPol->currentDbv = coord->ramp.currentDbv;
    outPol->stateChanged = changed;

    switch (coord->state) {
        case TB376FC_S2IDLE_STATE_ACTIVE:
            outPol->displayBlanked = 0U;
            outPol->targetRefreshHz = coord->cfg.activeRefreshHz;
            outPol->gpuOppHint = coord->cfg.activeGpuOpp;
            break;
        case TB376FC_S2IDLE_STATE_DIMMED:
            outPol->displayBlanked = 0U;
            outPol->targetRefreshHz = coord->cfg.idleRefreshHz;
            outPol->gpuOppHint = coord->cfg.activeGpuOpp;
            break;
        case TB376FC_S2IDLE_STATE_DISPLAY_BLANKED:
        case TB376FC_S2IDLE_STATE_QUIESCED:
            outPol->displayBlanked = 1U;
            outPol->targetRefreshHz = coord->cfg.idleRefreshHz;
            outPol->gpuOppHint = coord->cfg.quiescedGpuOpp;
            break;
        case TB376FC_S2IDLE_STATE_WAKING:
        default:
            outPol->displayBlanked = 0U;
            outPol->targetRefreshHz = coord->cfg.activeRefreshHz;
            outPol->gpuOppHint = coord->cfg.activeGpuOpp;
            break;
    }
}

} // namespace

extern "C" {

uint8_t tb376fc_bl_mipi_hamming24_ecc(uint32_t hdr24) {
    const uint32_t d = hdr24 & 0x00FFFFFFU;
    uint8_t ecc = 0U;
    if ((popcount32(d & 0xF12CB7U) & 1U) != 0U) ecc |= (1U << 0);
    if ((popcount32(d & 0xF2555BU) & 1U) != 0U) ecc |= (1U << 1);
    if ((popcount32(d & 0x749A6DU) & 1U) != 0U) ecc |= (1U << 2);
    if ((popcount32(d & 0xB8E38EU) & 1U) != 0U) ecc |= (1U << 3);
    if ((popcount32(d & 0xDF03F0U) & 1U) != 0U) ecc |= (1U << 4);
    if ((popcount32(d & 0xEFFC00U) & 1U) != 0U) ecc |= (1U << 5);
    return ecc;
}

uint16_t tb376fc_bl_mipi_crc16_ccitt(const uint8_t *payload, size_t len) {
    uint16_t crc = 0xFFFFU;
    if (!payload) return crc;
    for (size_t i = 0U; i < len; ++i) {
        crc ^= static_cast<uint16_t>(payload[i]);
        for (unsigned b = 0U; b < 8U; ++b) {
            crc = (crc & 1U) ? static_cast<uint16_t>((crc >> 1U) ^ 0x8408U)
                             : static_cast<uint16_t>(crc >> 1U);
        }
    }
    return crc;
}

uint16_t tb376fc_bl_clamp_dbv(uint32_t rawDbv, int blanked) {
    if (blanked != 0) {
        return TB376FC_BL_DBV_BLANKED;
    }
    if (rawDbv < TB376FC_BL_DBV_MIN_UNBLANKED) {
        return TB376FC_BL_DBV_MIN_UNBLANKED;
    }
    if (rawDbv > TB376FC_BL_DBV_MAX) {
        return TB376FC_BL_DBV_MAX;
    }
    return static_cast<uint16_t>(rawDbv);
}

uint16_t tb376fc_bl_map_millinits_to_dbv(uint32_t millinits, int blanked) {
    if (blanked != 0) {
        return TB376FC_BL_DBV_BLANKED;
    }
    if (millinits <= TB376FC_BL_MIN_MILLINITS) {
        return TB376FC_BL_DBV_MIN_UNBLANKED;
    }
    if (millinits >= TB376FC_BL_PEAK_HDR_MILLINITS) {
        return TB376FC_BL_DBV_MAX;
    }
    // SDR [2,000 .. 600,000] millinits -> [0x0020 .. 0x0D80] (32 .. 3456)
    if (millinits <= TB376FC_BL_MAX_SDR_MILLINITS) {
        const uint64_t num = static_cast<uint64_t>(millinits - TB376FC_BL_MIN_MILLINITS) * (0x0D80ULL - 0x0020ULL);
        const uint32_t dbv = 0x0020U + static_cast<uint32_t>(
            (num + ((TB376FC_BL_MAX_SDR_MILLINITS - TB376FC_BL_MIN_MILLINITS) / 2ULL)) /
            (TB376FC_BL_MAX_SDR_MILLINITS - TB376FC_BL_MIN_MILLINITS));
        return tb376fc_bl_clamp_dbv(dbv, 0);
    }
    // HBM / HDR [600,000 .. 800,000] millinits -> [0x0D80 .. 0x0FFF] (3456 .. 4095)
    const uint64_t hdrNum = static_cast<uint64_t>(millinits - TB376FC_BL_MAX_SDR_MILLINITS) * (0x0FFFULL - 0x0D80ULL);
    const uint32_t hdrDbv = 0x0D80U + static_cast<uint32_t>(
        (hdrNum + 100000ULL) / (TB376FC_BL_PEAK_HDR_MILLINITS - TB376FC_BL_MAX_SDR_MILLINITS));
    return tb376fc_bl_clamp_dbv(hdrDbv, 0);
}

uint16_t tb376fc_bl_map_u16_to_dbv(uint32_t level65535, int blanked) {
    if (blanked != 0) {
        return TB376FC_BL_DBV_BLANKED;
    }
    const uint32_t clamped = (level65535 > 65535U) ? 65535U : level65535;
    // Interpolate across 20 intervals of kPerceptualMillinits21 (slider -> perceptual millinits -> DBV)
    const uint64_t scaled = static_cast<uint64_t>(clamped) * 20ULL;
    const uint32_t seg = static_cast<uint32_t>(scaled / 65535ULL);
    if (seg >= 20U) {
        return tb376fc_bl_map_millinits_to_dbv(kPerceptualMillinits21[20], 0);
    }
    const uint64_t rem = scaled % 65535ULL;
    const uint32_t loMn = kPerceptualMillinits21[seg];
    const uint32_t hiMn = kPerceptualMillinits21[seg + 1U];
    const uint32_t mn = loMn + static_cast<uint32_t>(((hiMn - loMn) * rem + 32767ULL) / 65535ULL);
    return tb376fc_bl_map_millinits_to_dbv(mn, 0);
}

uint16_t tb376fc_bl_map_u10_to_dbv(uint32_t level1024, int blanked) {
    if (blanked != 0) {
        return TB376FC_BL_DBV_BLANKED;
    }
    const uint32_t clamped = (level1024 > 1024U) ? 1024U : level1024;
    const uint32_t u16 = static_cast<uint32_t>((static_cast<uint64_t>(clamped) * 65535ULL + 512ULL) / 1024ULL);
    return tb376fc_bl_map_u16_to_dbv(u16, 0);
}

int tb376fc_bl_encode_dcs_0x51_long(uint16_t rawDbv, int blanked, Tb376fcBlDcsPacket *outPkt) {
    if (!outPkt) return TB376FC_RTC_ERR_BAD_ARG;
    zeroBytes(outPkt, sizeof(*outPkt));
    const uint16_t dbv = tb376fc_bl_clamp_dbv(rawDbv, blanked);
    const uint8_t msb = static_cast<uint8_t>((dbv >> 8U) & 0x0FU);
    const uint8_t lsb = static_cast<uint8_t>(dbv & 0xFFU);

    const uint32_t hdr24 = static_cast<uint32_t>(TB376FC_MIPI_DT_DCS_LONG_WRITE) | (3U << 8U);
    const uint8_t ecc = tb376fc_bl_mipi_hamming24_ecc(hdr24);

    outPkt->wireHeader[0] = TB376FC_MIPI_DT_DCS_LONG_WRITE;
    outPkt->wireHeader[1] = 0x03U;
    outPkt->wireHeader[2] = 0x00U;
    outPkt->wireHeader[3] = ecc;
    outPkt->wirePayload[0] = TB376FC_MIPI_DCS_SET_BRIGHTNESS;
    outPkt->wirePayload[1] = msb; // MSB-first per qcom,mdss-dsi-bl-inverted-dbv
    outPkt->wirePayload[2] = lsb;
    outPkt->payloadLen = 3U;
    outPkt->wireCrc16 = tb376fc_bl_mipi_crc16_ccitt(outPkt->wirePayload, 3U);
    outPkt->dbv12 = dbv;

    // Qualcomm dsi_6g 8-byte aligned CMD_MODE_DMA descriptor
    outPkt->qcomDmaBytes[0] = 0x03U;
    outPkt->qcomDmaBytes[1] = 0x00U;
    outPkt->qcomDmaBytes[2] = TB376FC_MIPI_DT_DCS_LONG_WRITE;
    outPkt->qcomDmaBytes[3] = ecc;
    outPkt->qcomDmaBytes[4] = TB376FC_MIPI_DCS_SET_BRIGHTNESS;
    outPkt->qcomDmaBytes[5] = msb;
    outPkt->qcomDmaBytes[6] = lsb;
    outPkt->qcomDmaBytes[7] = 0xFFU;
    return TB376FC_RTC_OK;
}

int tb376fc_bl_encode_dcs_0x51_short(uint16_t rawDbv, int blanked, Tb376fcBlDcsPacket *outPkt) {
    if (!outPkt) return TB376FC_RTC_ERR_BAD_ARG;
    zeroBytes(outPkt, sizeof(*outPkt));
    const uint16_t dbv = tb376fc_bl_clamp_dbv(rawDbv, blanked);
    const uint8_t dbv8 = static_cast<uint8_t>((static_cast<uint32_t>(dbv) * 255U + 2047U) / 4095U);
    const uint32_t hdr24 = static_cast<uint32_t>(TB376FC_MIPI_DT_DCS_SHORT_WRITE_1) |
                           (static_cast<uint32_t>(TB376FC_MIPI_DCS_SET_BRIGHTNESS) << 8U) |
                           (static_cast<uint32_t>(dbv8) << 16U);
    const uint8_t ecc = tb376fc_bl_mipi_hamming24_ecc(hdr24);

    outPkt->wireHeader[0] = TB376FC_MIPI_DT_DCS_SHORT_WRITE_1;
    outPkt->wireHeader[1] = TB376FC_MIPI_DCS_SET_BRIGHTNESS;
    outPkt->wireHeader[2] = dbv8;
    outPkt->wireHeader[3] = ecc;
    outPkt->payloadLen = 0U;
    outPkt->wireCrc16 = 0U;
    outPkt->dbv12 = dbv;

    outPkt->qcomDmaBytes[0] = TB376FC_MIPI_DCS_SET_BRIGHTNESS;
    outPkt->qcomDmaBytes[1] = dbv8;
    outPkt->qcomDmaBytes[2] = TB376FC_MIPI_DT_DCS_SHORT_WRITE_1;
    outPkt->qcomDmaBytes[3] = ecc;
    return TB376FC_RTC_OK;
}

int tb376fc_bl_check_apps_smmu_bypass_ro(const Tb376fcBlDsiHwOps *ops, int *outStage1Active) {
    if (outStage1Active) *outStage1Active = 0;
    if (!ops || !ops->read32) return TB376FC_RTC_ERR_BAD_ARG;

    uint32_t scr0 = 0U, idr0 = 0U, idr1 = 0U;
    if (ops->read32(ops->ctx, TB376FC_BL_APPS_SMMU_PHYS + TB376FC_BL_SMMU_GR0_SCR0, &scr0) != 0 ||
        ops->read32(ops->ctx, TB376FC_BL_APPS_SMMU_PHYS + TB376FC_BL_SMMU_GR0_IDR0, &idr0) != 0 ||
        ops->read32(ops->ctx, TB376FC_BL_APPS_SMMU_PHYS + TB376FC_BL_SMMU_GR0_IDR1, &idr1) != 0) {
        return TB376FC_RTC_ERR_IO;
    }

    const uint32_t numCb = idr1 & 0xFFU;
    const uint32_t numSmrg = idr0 & 0xFFU;
    const bool useExids = (((idr0 >> 8U) & 1U) != 0U) && ((scr0 & (1U << 3U)) != 0U);
    const uint32_t pageShift = ((idr1 & (1U << 31U)) != 0U) ? 16U : 12U;
    const uint64_t pageSize = 1ULL << pageShift;
    const uint32_t globalPages = 1U << (((idr1 >> 28U) & 0x7U) + 1U);
    const uint64_t totalBytes = (static_cast<uint64_t>(globalPages) + static_cast<uint64_t>(numCb)) * pageSize;
    if (numCb == 0U || numSmrg == 0U ||
        totalBytes > TB376FC_BL_APPS_SMMU_SIZE ||
        (static_cast<uint64_t>(TB376FC_BL_SMMU_GR0_S2CR_BASE) + 4ULL * numSmrg > TB376FC_BL_APPS_SMMU_SIZE)) {
        return TB376FC_RTC_ERR_IO;
    }

    // Global SMMU client-port bypass (sCR0.CLIENTPD bit 0 == 1) leaves all streams in physical bypass
    if ((scr0 & 1U) != 0U) {
        return TB376FC_RTC_OK;
    }

    // 1. Check canonical SM8735 Display Context Bank 2 (smmu_sde_unsec, SID 0x800 / mask 0x02)
    if (TB376FC_BL_SMMU_DEFAULT_DISP_BANK < numCb) {
        uint32_t cb2Sctlr = 0U;
        const uint64_t cb2Base = TB376FC_BL_APPS_SMMU_PHYS +
                                 (static_cast<uint64_t>(globalPages) + TB376FC_BL_SMMU_DEFAULT_DISP_BANK) * pageSize;
        if (ops->read32(ops->ctx, cb2Base + TB376FC_BL_SMMU_CB_SCTLR_OFF, &cb2Sctlr) != 0) {
            return TB376FC_RTC_ERR_IO;
        }
        if ((cb2Sctlr & TB376FC_BL_SMMU_CB_SCTLR_M) != 0U) {
            if (outStage1Active) *outStage1Active = 1;
            return TB376FC_RTC_ERR_SMMU_STAGE1;
        }
    }

    // 2. Also scan SMR/S2CR slots for Display SID 0x800 in case firmware assigned another bank
    for (uint32_t slot = 0U; slot < numSmrg; ++slot) {
        uint32_t smr = 0U, s2cr = 0U;
        if (ops->read32(ops->ctx, TB376FC_BL_APPS_SMMU_PHYS + TB376FC_BL_SMMU_GR0_SMR_BASE + 4ULL * slot, &smr) != 0 ||
            ops->read32(ops->ctx, TB376FC_BL_APPS_SMMU_PHYS + TB376FC_BL_SMMU_GR0_S2CR_BASE + 4ULL * slot, &s2cr) != 0) {
            return TB376FC_RTC_ERR_IO;
        }
        const bool valid = useExids ? ((s2cr & (1U << 10U)) != 0U) : ((smr & (1U << 31U)) != 0U);
        if (!valid) continue;
        const uint32_t mask = useExids ? ((smr >> 16U) & 0xFFFFU) : ((smr >> 16U) & 0x7FFFU);
        const uint32_t id   = useExids ? (smr & 0xFFFFU) : (smr & 0x7FFFU);
        if (((TB376FC_BL_DISP_SMMU_UNSEC_SID ^ id) & ~mask) != 0U) continue;

        const uint32_t s2crType = (s2cr >> 16U) & 0x3U;
        const uint32_t cbndx = s2cr & 0xFFU;
        if (s2crType == 0U && cbndx < numCb) {
            uint32_t cbSctlr = 0U;
            const uint64_t cbBase = TB376FC_BL_APPS_SMMU_PHYS +
                                    (static_cast<uint64_t>(globalPages) + cbndx) * pageSize;
            if (ops->read32(ops->ctx, cbBase + TB376FC_BL_SMMU_CB_SCTLR_OFF, &cbSctlr) != 0) {
                return TB376FC_RTC_ERR_IO;
            }
            if ((cbSctlr & TB376FC_BL_SMMU_CB_SCTLR_M) != 0U) {
                if (outStage1Active) *outStage1Active = 1;
                return TB376FC_RTC_ERR_SMMU_STAGE1;
            }
        }
    }
    return TB376FC_RTC_OK;
}

int tb376fc_bl_probe_dual_dsi_ro(const Tb376fcBlDsiHwOps *ops,
                                 uint32_t *outGdscr, uint32_t *outDsi0Status, uint32_t *outDsi1Status) {
    if (!ops || !ops->read32) return TB376FC_RTC_ERR_BAD_ARG;
    if (!checkMdssGdscAndAhbOn(ops, outGdscr)) {
        return TB376FC_RTC_ERR_CLOCKS_OFF;
    }
    uint32_t s0 = 0U, s1 = 0U;
    if (ops->read32(ops->ctx, TB376FC_BL_DSI0_PHYS + TB376FC_BL_DSI_STATUS, &s0) != 0) {
        return TB376FC_RTC_ERR_IO;
    }
    if (ops->read32(ops->ctx, TB376FC_BL_DSI1_PHYS + TB376FC_BL_DSI_STATUS, &s1) != 0) {
        return TB376FC_RTC_ERR_IO;
    }
    if (outDsi0Status) *outDsi0Status = s0;
    if (outDsi1Status) *outDsi1Status = s1;
    return TB376FC_RTC_OK;
}

int tb376fc_bl_tx_dual_dsi_dbv(const Tb376fcBlDsiHwOps *ops,
                               Tb376fcBacklightRamp *rampOpt,
                               uint16_t rawDbv, int blanked) {
    if (!ops || !ops->read32) return TB376FC_RTC_ERR_BAD_ARG;
    if (!ops->write32) return TB376FC_RTC_ERR_READ_ONLY;
    if (!checkMdssGdscAndAhbOn(ops, nullptr)) {
        if (rampOpt) rampOpt->gdscAbortCount += 1U;
        return TB376FC_RTC_ERR_CLOCKS_OFF;
    }
    const int smmuRc = tb376fc_bl_check_apps_smmu_bypass_ro(ops, nullptr);
    if (smmuRc != TB376FC_RTC_OK) {
        if (rampOpt) rampOpt->smmuAbortCount += 1U;
        return smmuRc;
    }

    Tb376fcBlDcsPacket pkt{};
    (void)tb376fc_bl_encode_dcs_0x51_long(rawDbv, blanked, &pkt);

    int rc = txSingleDsiController(ops, 0U, TB376FC_BL_DSI0_PHYS, &pkt, rampOpt);
    if (rc != TB376FC_RTC_OK) return rc;
    rc = txSingleDsiController(ops, 1U, TB376FC_BL_DSI1_PHYS, &pkt, rampOpt);
    if (rc != TB376FC_RTC_OK) return rc;

    if (rampOpt) {
        rampOpt->dsiTxCount += 1U;
        rampOpt->currentDbv = pkt.dbv12;
    }
    __atomic_store_n(&tb376fc_bl_dcs_dbv, pkt.dbv12, __ATOMIC_RELEASE);
    __atomic_fetch_add(&tb376fc_bl_dcs_tx_count, 1U, __ATOMIC_RELAXED);
    return TB376FC_RTC_OK;
}

void tb376fc_bl_ramp_init(Tb376fcBacklightRamp *ramp, uint16_t initialDbv, uint16_t maxStepPerTick) {
    if (!ramp) return;
    zeroBytes(ramp, sizeof(*ramp));
    const uint16_t clamped = tb376fc_bl_clamp_dbv(initialDbv, 0);
    ramp->initialized = 1U;
    ramp->blanked = 0U;
    ramp->currentDbv = clamped;
    ramp->targetDbv = clamped;
    ramp->savedUserDbv = clamped;
    ramp->maxStepPerTick = (maxStepPerTick != 0U) ? maxStepPerTick : 128U;
}

void tb376fc_bl_ramp_set_target(Tb376fcBacklightRamp *ramp, uint16_t userDbv, int blanked) {
    if (!ramp || !ramp->initialized) return;
    if (blanked != 0) {
        ramp->blanked = 1U;
        ramp->targetDbv = TB376FC_BL_DBV_BLANKED;
    } else {
        const uint16_t clamped = tb376fc_bl_clamp_dbv(userDbv, 0);
        ramp->blanked = 0U;
        ramp->savedUserDbv = clamped;
        ramp->targetDbv = clamped;
    }
}

uint16_t tb376fc_bl_ramp_step(Tb376fcBacklightRamp *ramp, int *outChanged) {
    if (!ramp || !ramp->initialized) {
        if (outChanged) *outChanged = 0;
        return 0U;
    }
    const uint16_t cur = ramp->currentDbv;
    const uint16_t tgt = ramp->targetDbv;
    if (cur == tgt) {
        if (outChanged) *outChanged = 0;
        return cur;
    }
    const uint16_t step = (ramp->maxStepPerTick != 0U) ? ramp->maxStepPerTick : 128U;
    if (cur < tgt) {
        const uint32_t next = static_cast<uint32_t>(cur) + step;
        ramp->currentDbv = (next >= tgt) ? tgt : static_cast<uint16_t>(next);
        if (ramp->blanked == 0U && ramp->currentDbv < TB376FC_BL_DBV_MIN_UNBLANKED) {
            ramp->currentDbv = TB376FC_BL_DBV_MIN_UNBLANKED;
        }
    } else {
        const uint16_t diff = static_cast<uint16_t>(cur - tgt);
        ramp->currentDbv = (diff <= step) ? tgt : static_cast<uint16_t>(cur - step);
    }
    if (outChanged) *outChanged = 1;
    return ramp->currentDbv;
}

Tb376fcS2IdleConfig tb376fc_s2idle_default_config(void) {
    Tb376fcS2IdleConfig cfg{};
    cfg.dimTimeoutMs = 30000U;
    cfg.blankTimeoutMs = 60000U;
    cfg.quiesceSettleMs = 5000U;
    cfg.dimDbv = TB376FC_BL_DBV_DIM_DEFAULT;
    cfg.activeRefreshHz = 144U;
    cfg.idleRefreshHz = 60U;
    cfg.activeGpuOpp = TB376FC_S2IDLE_GPU_OPP_ACTIVE;
    cfg.quiescedGpuOpp = TB376FC_S2IDLE_GPU_OPP_QUIESCED;
    return cfg;
}

int tb376fc_s2idle_init(Tb376fcS2IdleCoordinator *coord,
                        const Tb376fcS2IdleConfig *cfgOpt,
                        uint16_t initialUserDbv, uint64_t nowMs) {
    if (!coord) return TB376FC_RTC_ERR_BAD_ARG;
    zeroBytes(coord, sizeof(*coord));
    if (cfgOpt) {
        copyBytes(&coord->cfg, cfgOpt, sizeof(coord->cfg));
    } else {
        const Tb376fcS2IdleConfig defCfg = tb376fc_s2idle_default_config();
        copyBytes(&coord->cfg, &defCfg, sizeof(coord->cfg));
    }
    if (coord->cfg.blankTimeoutMs <= coord->cfg.dimTimeoutMs) {
        coord->cfg.blankTimeoutMs = coord->cfg.dimTimeoutMs + 1000U;
    }
    coord->cfg.dimDbv = tb376fc_bl_clamp_dbv(coord->cfg.dimDbv, 0);
    tb376fc_bl_ramp_init(&coord->ramp, initialUserDbv, 256U);
    coord->initialized = 1U;
    coord->state = TB376FC_S2IDLE_STATE_ACTIVE;
    coord->lastActivityMs = nowMs;
    __atomic_store_n(&tb376fc_s2idle_current_state, static_cast<uint32_t>(coord->state), __ATOMIC_RELEASE);
    return TB376FC_RTC_OK;
}

int tb376fc_s2idle_on_user_activity(Tb376fcS2IdleCoordinator *coord,
                                    uint64_t nowMs, Tb376fcS2IdlePolicyOut *outPol) {
    if (!coord || !coord->initialized) return TB376FC_RTC_ERR_BAD_ARG;
    coord->lastActivityMs = nowMs;
    if (coord->hallClosed != 0U) {
        // Ignore stray touch/activity while physical magnetic folio cover is closed
        fillS2IdlePolicy(coord, 0U, outPol);
        return TB376FC_RTC_OK;
    }
    const int prev = coord->state;
    if (prev == TB376FC_S2IDLE_STATE_DISPLAY_BLANKED || prev == TB376FC_S2IDLE_STATE_QUIESCED) {
        coord->state = TB376FC_S2IDLE_STATE_WAKING;
        coord->wakeCount += 1U;
        tb376fc_bl_ramp_set_target(&coord->ramp, coord->ramp.savedUserDbv, 0);
        (void)tb376fc_bl_ramp_step(&coord->ramp, nullptr);
        if (coord->ramp.currentDbv == coord->ramp.targetDbv) {
            coord->state = TB376FC_S2IDLE_STATE_ACTIVE;
        }
    } else {
        coord->state = TB376FC_S2IDLE_STATE_ACTIVE;
        tb376fc_bl_ramp_set_target(&coord->ramp, coord->ramp.savedUserDbv, 0);
        (void)tb376fc_bl_ramp_step(&coord->ramp, nullptr);
    }
    __atomic_store_n(&tb376fc_s2idle_current_state, static_cast<uint32_t>(coord->state), __ATOMIC_RELEASE);
    fillS2IdlePolicy(coord, (coord->state != prev) ? 1U : 0U, outPol);
    return TB376FC_RTC_OK;
}

int tb376fc_s2idle_on_hall_lid(Tb376fcS2IdleCoordinator *coord,
                               int hallClosed, uint64_t nowMs,
                               Tb376fcS2IdlePolicyOut *outPol) {
    if (!coord || !coord->initialized) return TB376FC_RTC_ERR_BAD_ARG;
    const uint8_t closed = hallClosed ? 1U : 0U;
    const int prev = coord->state;
    coord->hallClosed = closed;

    if (closed != 0U) {
        if (prev != TB376FC_S2IDLE_STATE_DISPLAY_BLANKED && prev != TB376FC_S2IDLE_STATE_QUIESCED) {
            coord->state = TB376FC_S2IDLE_STATE_DISPLAY_BLANKED;
            coord->blankedSinceMs = nowMs;
            tb376fc_bl_ramp_set_target(&coord->ramp, 0U, 1);
            coord->ramp.currentDbv = TB376FC_BL_DBV_BLANKED; // Immediate blank on folio close
        }
    } else {
        coord->lastActivityMs = nowMs;
        if (prev != TB376FC_S2IDLE_STATE_ACTIVE) {
            coord->state = TB376FC_S2IDLE_STATE_WAKING;
            coord->wakeCount += 1U;
            tb376fc_bl_ramp_set_target(&coord->ramp, coord->ramp.savedUserDbv, 0);
            (void)tb376fc_bl_ramp_step(&coord->ramp, nullptr);
            if (coord->ramp.currentDbv == coord->ramp.targetDbv) {
                coord->state = TB376FC_S2IDLE_STATE_ACTIVE;
            }
        }
    }
    __atomic_store_n(&tb376fc_s2idle_current_state, static_cast<uint32_t>(coord->state), __ATOMIC_RELEASE);
    fillS2IdlePolicy(coord, (coord->state != prev) ? 1U : 0U, outPol);
    return TB376FC_RTC_OK;
}

int tb376fc_s2idle_set_user_brightness(Tb376fcS2IdleCoordinator *coord,
                                       uint16_t userDbv, uint64_t nowMs,
                                       Tb376fcS2IdlePolicyOut *outPol) {
    if (!coord || !coord->initialized) return TB376FC_RTC_ERR_BAD_ARG;
    const uint16_t clamped = tb376fc_bl_clamp_dbv(userDbv, 0);
    coord->ramp.savedUserDbv = clamped;
    if (coord->state == TB376FC_S2IDLE_STATE_ACTIVE || coord->state == TB376FC_S2IDLE_STATE_WAKING) {
        coord->lastActivityMs = nowMs;
        tb376fc_bl_ramp_set_target(&coord->ramp, clamped, 0);
    }
    fillS2IdlePolicy(coord, 0U, outPol);
    return TB376FC_RTC_OK;
}

int tb376fc_s2idle_step(Tb376fcS2IdleCoordinator *coord,
                        uint64_t nowMs, Tb376fcS2IdlePolicyOut *outPol) {
    if (!coord || !coord->initialized) return TB376FC_RTC_ERR_BAD_ARG;
    const int prev = coord->state;
    const uint64_t idleMs = (nowMs >= coord->lastActivityMs) ? (nowMs - coord->lastActivityMs) : 0ULL;

    if (coord->state == TB376FC_S2IDLE_STATE_ACTIVE) {
        if (idleMs >= coord->cfg.blankTimeoutMs) {
            coord->state = TB376FC_S2IDLE_STATE_DISPLAY_BLANKED;
            coord->blankedSinceMs = nowMs;
            tb376fc_bl_ramp_set_target(&coord->ramp, 0U, 1);
        } else if (idleMs >= coord->cfg.dimTimeoutMs) {
            coord->state = TB376FC_S2IDLE_STATE_DIMMED;
            const uint16_t dimTgt = (coord->cfg.dimDbv < coord->ramp.savedUserDbv)
                                        ? coord->cfg.dimDbv
                                        : coord->ramp.savedUserDbv;
            coord->ramp.blanked = 0U;
            coord->ramp.targetDbv = dimTgt;
        }
    } else if (coord->state == TB376FC_S2IDLE_STATE_DIMMED) {
        if (idleMs >= coord->cfg.blankTimeoutMs) {
            coord->state = TB376FC_S2IDLE_STATE_DISPLAY_BLANKED;
            coord->blankedSinceMs = nowMs;
            tb376fc_bl_ramp_set_target(&coord->ramp, 0U, 1);
        }
    } else if (coord->state == TB376FC_S2IDLE_STATE_DISPLAY_BLANKED) {
        const uint64_t blankDur = (nowMs >= coord->blankedSinceMs) ? (nowMs - coord->blankedSinceMs) : 0ULL;
        if (coord->ramp.currentDbv == 0U && blankDur >= coord->cfg.quiesceSettleMs) {
            coord->state = TB376FC_S2IDLE_STATE_QUIESCED;
            coord->quiesceCount += 1U;
        }
    }

    (void)tb376fc_bl_ramp_step(&coord->ramp, nullptr);
    if (coord->state == TB376FC_S2IDLE_STATE_WAKING && coord->ramp.currentDbv == coord->ramp.targetDbv) {
        coord->state = TB376FC_S2IDLE_STATE_ACTIVE;
    }

    __atomic_store_n(&tb376fc_s2idle_current_state, static_cast<uint32_t>(coord->state), __ATOMIC_RELEASE);
    fillS2IdlePolicy(coord, (coord->state != prev) ? 1U : 0U, outPol);
    return TB376FC_RTC_OK;
}

uint32_t tb376fc_s2idle_clamp_sleep_ms(uint32_t rawMs) {
    if (rawMs == 0U) {
        return TB376FC_S2IDLE_DEFAULT_SLEEP_MS;
    }
    if (rawMs < TB376FC_S2IDLE_MIN_SLEEP_MS) {
        return TB376FC_S2IDLE_MIN_SLEEP_MS;
    }
    if (rawMs > TB376FC_S2IDLE_MAX_SLEEP_MS) {
        return TB376FC_S2IDLE_MAX_SLEEP_MS;
    }
    return rawMs;
}

const char *tb376fc_s2idle_wake_src_name(uint32_t wakeSrc) {
    switch (wakeSrc) {
        case TB376FC_S2IDLE_WAKE_SPMI_PWRKEY: return "spmi_pwrkey";
        case TB376FC_S2IDLE_WAKE_HALL_OPEN:   return "hall_open";
        case TB376FC_S2IDLE_WAKE_RTC_ALARM:   return "rtc_alarm";
        case TB376FC_S2IDLE_WAKE_CNTVCT_WDG:  return "cntvct_wdg";
        case TB376FC_S2IDLE_WAKE_STOPPING:    return "stopping";
        case TB376FC_S2IDLE_WAKE_NONE:
        default:                              return "none";
    }
}

int tb376fc_s2idle_cycle_plan_init(Tb376fcS2IdleCyclePlan *plan,
                                   uint32_t reqSleepMs,
                                   uint64_t enterMonoMs,
                                   int rtcValid,
                                   uint64_t enterUtcMs,
                                   uint32_t startKeyReports,
                                   uint32_t startTouchSeq) {
    if (!plan) return TB376FC_RTC_ERR_BAD_ARG;
    zeroBytes(plan, sizeof(*plan));
    const uint32_t clampedMs = tb376fc_s2idle_clamp_sleep_ms(reqSleepMs);
    plan->targetSleepMs = clampedMs;
    plan->rtcValid = rtcValid ? 1U : 0U;
    plan->enterMonoMs = enterMonoMs;
    // ARM CNTVCT monotonic watchdog fires at targetSleepMs + 250ms (when RTC alarm active)
    // or at exact targetSleepMs (when RTC unavailable) so the Pad can NEVER sleep dead!
    const uint64_t wdgDelta = static_cast<uint64_t>(clampedMs) +
                              (rtcValid ? static_cast<uint64_t>(TB376FC_S2IDLE_WDG_GRACE_MS) : 0ULL);
    plan->wdgDeadlineMonoMs = (enterMonoMs <= 0xFFFFFFFFFFFFFFFFULL - wdgDelta)
        ? (enterMonoMs + wdgDelta)
        : 0xFFFFFFFFFFFFFFFFULL;
    plan->enterUtcMs = enterUtcMs;
    plan->alarmUtcMs = (enterUtcMs <= 0xFFFFFFFFFFFFFFFFULL - static_cast<uint64_t>(clampedMs))
        ? (enterUtcMs + static_cast<uint64_t>(clampedMs))
        : 0xFFFFFFFFFFFFFFFFULL;
    plan->startKeyReports = startKeyReports;
    plan->startTouchSeq = startTouchSeq;
    return TB376FC_RTC_OK;
}

uint32_t tb376fc_s2idle_cycle_poll(const Tb376fcS2IdleCyclePlan *plan,
                                   const Tb376fcS2IdleCycleSample *sample,
                                   uint32_t *outElapsedMs) {
    if (outElapsedMs) *outElapsedMs = 0U;
    if (!plan || !sample) return TB376FC_S2IDLE_WAKE_CNTVCT_WDG;

    const uint64_t elapsed64 = (sample->nowMonoMs >= plan->enterMonoMs)
        ? (sample->nowMonoMs - plan->enterMonoMs)
        : 0ULL;
    const uint32_t elapsedMs = (elapsed64 > 0xFFFFFFFFULL) ? 0xFFFFFFFFU : static_cast<uint32_t>(elapsed64);
    if (outElapsedMs) *outElapsedMs = elapsedMs;

    // 1. Driver teardown / stop always aborts cleanly
    if (sample->stopping != 0U) {
        return TB376FC_S2IDLE_WAKE_STOPPING;
    }
    // 2. SPMI Power key press (bit 0 = Power key OR new HID report delta) wakes immediately!
    if ((sample->keysPressedMask & 0x01U) != 0U ||
        sample->keysHidReports != plan->startKeyReports) {
        return TB376FC_S2IDLE_WAKE_SPMI_PWRKEY;
    }
    // 3. Explicit Hall lid open / kernel activity notification wakes immediately!
    if (sample->activityWake != 0U) {
        return TB376FC_S2IDLE_WAKE_HALL_OPEN;
    }
    // 4. PMK8550 RO RTC wall-clock soft alarm (checked once monotonic elapsed >= targetSleepMs
    //    to guarantee true >= targetSleepMs sleep even if NTP stepped UTC forward!)
    if (plan->rtcValid != 0U && sample->rtcValid != 0U &&
        sample->nowUtcMs >= plan->alarmUtcMs &&
        elapsedMs >= plan->targetSleepMs) {
        return TB376FC_S2IDLE_WAKE_RTC_ALARM;
    }
    // 5. ARM CNTVCT_EL0 hardware monotonic watchdog fallback (Pad can NEVER sleep dead!)
    if (sample->nowMonoMs >= plan->wdgDeadlineMonoMs) {
        return TB376FC_S2IDLE_WAKE_CNTVCT_WDG;
    }
    return TB376FC_S2IDLE_WAKE_NONE;
}

uint32_t tb376fc_s2idle_cycle_validate(const Tb376fcS2IdleCycleResult *res, int blReady) {
    if (!res) return 0x01U;
    uint32_t errMask = 0U;
    if (res->enterOk == 0U || res->wakeOk == 0U) errMask |= (1U << 0);
    if (res->usbKeepAlive == 0U)                 errMask |= (1U << 1);
    if (res->spmiWrites != 0U)                   errMask |= (1U << 2);
    if (res->blOffRc != 0 || res->blOnRc != 0)   errMask |= (1U << 3);
    if (res->dpuUfDelta != 0U)                   errMask |= (1U << 4);
    if (blReady != 0 && res->blBefore > 0U && res->blAfter == 0U) {
        errMask |= (1U << 5); // Backlight failed to restore after wake!
    }
    if ((res->wakeSource == TB376FC_S2IDLE_WAKE_RTC_ALARM ||
         res->wakeSource == TB376FC_S2IDLE_WAKE_CNTVCT_WDG) &&
        res->durMs < TB376FC_S2IDLE_MIN_SLEEP_MS) {
        errMask |= (1U << 6); // Premature timer/watchdog wake
    }
    return errMask;
}

} // extern "C"

#ifdef TB376FC_RTC_HOST_TEST

namespace {
Tb376fcRtcState          gHostRtc{};
Tb376fcS2IdleCoordinator gHostS2Idle{};
uint64_t                 gHostMockCntvct = 192000000ULL;
bool                     gHostStarted = false;
} // namespace

extern "C" {

int tb376fc_rtc_ensure_registered(void) { return 1; }

int tb376fc_rtc_bl_probe(void) {
    const uint32_t mode = __atomic_load_n(&tb376fc_rtc_bl_boot_mode, __ATOMIC_ACQUIRE);
    if (mode == TB376FC_RTC_BL_MODE_OFF) {
        __atomic_store_n(&tb376fc_rtc_last_probe_rc, TB376FC_RTC_ERR_DISABLED, __ATOMIC_RELEASE);
        return TB376FC_RTC_ERR_DISABLED;
    }
    __atomic_store_n(&tb376fc_rtc_last_probe_rc, TB376FC_RTC_OK, __ATOMIC_RELEASE);
    return TB376FC_RTC_OK;
}

int tb376fc_rtc_bl_start(void) {
    const uint32_t mode = __atomic_load_n(&tb376fc_rtc_bl_boot_mode, __ATOMIC_ACQUIRE);
    if (mode == TB376FC_RTC_BL_MODE_OFF) return TB376FC_RTC_ERR_DISABLED;
    if (mode == TB376FC_RTC_BL_MODE_PROBE_RO) return tb376fc_rtc_bl_probe();

    zeroBytes(&gHostRtc, sizeof(gHostRtc));
    gHostRtc.initialized = 1U;
    gHostRtc.anchorHwSeconds = 1795400000U;
    gHostRtc.anchorCntvct = gHostMockCntvct;
    gHostRtc.floorUtcSeconds = TB376FC_RTC_DEFAULT_FLOOR_SEC;
    (void)tb376fc_s2idle_init(&gHostS2Idle, nullptr, TB376FC_BL_DBV_DEFAULT_DESKTOP, 0ULL);
    gHostStarted = true;
    return TB376FC_RTC_OK;
}

void tb376fc_rtc_bl_stop(void) {
    gHostStarted = false;
}

int tb376fc_rtc_kernel_get_utc(uint64_t *outSec, uint32_t *outNsec) {
    if (!gHostStarted) return TB376FC_RTC_ERR_DISABLED;
    return tb376fc_rtc_read_utc(&gHostRtc, gHostMockCntvct, outSec, outNsec);
}

int tb376fc_rtc_kernel_set_utc_soft(uint64_t newUtcSec) {
    if (!gHostStarted) return TB376FC_RTC_ERR_DISABLED;
    return tb376fc_rtc_set_utc_soft(&gHostRtc, gHostMockCntvct, newUtcSec);
}

int tb376fc_bl_kernel_set_dbv(uint16_t dbv, int blanked) {
    if (!gHostStarted) return TB376FC_RTC_ERR_DISABLED;
    const uint16_t c = tb376fc_bl_clamp_dbv(dbv, blanked);
    __atomic_store_n(&tb376fc_bl_dcs_dbv, c, __ATOMIC_RELEASE);
    return TB376FC_RTC_OK;
}

int tb376fc_s2idle_kernel_notify_hall(int hallClosed) {
    if (!gHostStarted) return TB376FC_RTC_ERR_DISABLED;
    Tb376fcS2IdlePolicyOut pol{};
    return tb376fc_s2idle_on_hall_lid(&gHostS2Idle, hallClosed, 100ULL, &pol);
}

int tb376fc_s2idle_kernel_notify_activity(void) {
    if (!gHostStarted) return TB376FC_RTC_ERR_DISABLED;
    Tb376fcS2IdlePolicyOut pol{};
    return tb376fc_s2idle_on_user_activity(&gHostS2Idle, 200ULL, &pol);
}

int tb376fc_s2idle_run_short_cycle(uint32_t sleepMs, Tb376fcS2IdleCycleResult *outRes) {
    if (!gHostStarted) return TB376FC_RTC_ERR_DISABLED;
    const uint32_t clamped = tb376fc_s2idle_clamp_sleep_ms(sleepMs);
    Tb376fcS2IdleCycleResult res{};
    zeroBytes(&res, sizeof(res));
    res.enterOk = 1U;
    res.wakeOk = 1U;
    res.durMs = clamped;
    res.wakeSource = TB376FC_S2IDLE_WAKE_RTC_ALARM;
    res.blBefore = 1372U;
    res.blDuring = 0U;
    res.blAfter = 1372U;
    res.usbKeepAlive = 1U;
    res.spmiWrites = 0U;
    res.rtcDeltaMs = clamped;
    res.errCode = tb376fc_s2idle_cycle_validate(&res, 1);
    __atomic_add_fetch(&tb376fc_s2idle_cycles_completed, 1U, __ATOMIC_RELAXED);
    __atomic_store_n(&tb376fc_s2idle_last_dur_ms, res.durMs, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_s2idle_last_wake_src, res.wakeSource, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_s2idle_last_err, res.errCode, __ATOMIC_RELEASE);
    if (outRes) copyBytes(outRes, &res, sizeof(res));
    return (res.errCode == 0U) ? TB376FC_RTC_OK : TB376FC_RTC_ERR_IO;
}

} // extern "C"

#else // !TB376FC_RTC_HOST_TEST — XNU 24A446 arm64e kernel implementation

extern "C" {
extern void armdt_platform_clock_register(int (*read)(uint64_t *seconds), void (*set)(uint64_t seconds));
extern volatile uint64_t armdt_platform_clock_floor;
extern int tb376fc_bl_set_panel_power(uint32_t active) __attribute__((weak_import));
extern volatile uint32_t tb376fc_bl_ready __attribute__((weak_import));
extern volatile uint32_t tb376fc_bl_level __attribute__((weak_import));
extern volatile uint32_t tb376fc_bl_svc_registered __attribute__((weak_import));
extern volatile uint32_t tb376fc_keys_pressed_mask __attribute__((weak_import));
extern volatile uint32_t tb376fc_keys_hid_reports_sent __attribute__((weak_import));
extern volatile uint32_t native_touch_seq __attribute__((weak_import));
extern volatile uint32_t tb376fc_dfps_uflow0 __attribute__((weak_import));
extern volatile uint32_t tb376fc_dfps_uflow1 __attribute__((weak_import));
extern vnode_t rootvnode;
}

namespace {

inline uint64_t readArmCntvctEl0() {
    uint64_t val = 0ULL;
    __asm__ volatile("isb" ::: "memory");
    __asm__ volatile("mrs %0, cntvct_el0" : "=r"(val));
    return val;
}

inline uint64_t monotonicNowMsKernel() {
    return readArmCntvctEl0() / (TB376FC_RTC_CNTFRQ_HZ / 1000ULL);
}

struct MmioWin {
    uint64_t        physBase;
    uint64_t        bytes;
    IODeviceMemory *mem;
    IOMemoryMap    *map;
    uintptr_t       virt;
    bool            readOnly;
};

bool mapMmioWin(uint64_t physBase, uint64_t bytes, bool readOnly, MmioWin *out) {
    if (!out || bytes == 0ULL || tb376fc_rtc_is_forbidden_phys_range(physBase, bytes) != 0) {
        return false;
    }
    zeroBytes(out, sizeof(*out));
    out->physBase = physBase;
    out->bytes = bytes;
    out->readOnly = readOnly;
    out->mem = IODeviceMemory::withRange(
        static_cast<IOPhysicalAddress>(physBase), static_cast<IOPhysicalLength>(bytes));
    if (!out->mem) return false;

    IOOptionBits opts = static_cast<IOOptionBits>(kIOMapAnywhere) |
                        static_cast<IOOptionBits>(kIOMapInhibitCache);
    if (readOnly) {
        opts |= static_cast<IOOptionBits>(kIOMapReadOnly);
    }
    out->map = out->mem->map(opts);
    if (!out->map) {
        OSSafeReleaseNULL(out->mem);
        return false;
    }
    out->virt = static_cast<uintptr_t>(out->map->getVirtualAddress());
    if (!out->virt || out->map->getLength() < bytes) {
        OSSafeReleaseNULL(out->map);
        OSSafeReleaseNULL(out->mem);
        out->virt = 0U;
        return false;
    }
    return true;
}

void unmapMmioWin(MmioWin *w) {
    if (!w) return;
    w->virt = 0U;
    OSSafeReleaseNULL(w->map);
    OSSafeReleaseNULL(w->mem);
}

uint32_t volatileRead32(const MmioWin *w, uint32_t off) {
    return *reinterpret_cast<const volatile uint32_t *>(w->virt + off);
}

void volatileWrite32(const MmioWin *w, uint32_t off, uint32_t val) {
    *reinterpret_cast<volatile uint32_t *>(w->virt + off) = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

struct SpmiKernelCtx {
    MmioWin spmiCore{};
    MmioWin spmiObs{};
};

int kSpmiCoreRead32(void *raw, uint32_t off, uint32_t *outVal) {
    const SpmiKernelCtx *c = static_cast<const SpmiKernelCtx *>(raw);
    if (!c || !outVal || !c->spmiCore.virt || off + 4U > c->spmiCore.bytes || (off & 3U) != 0U) return -1;
    *outVal = volatileRead32(&c->spmiCore, off);
    return 0;
}

int kSpmiObsRead32(void *raw, uint32_t off, uint32_t *outVal) {
    const SpmiKernelCtx *c = static_cast<const SpmiKernelCtx *>(raw);
    if (!c || !outVal || !c->spmiObs.virt || off + 4U > c->spmiObs.bytes || (off & 3U) != 0U) return -1;
    *outVal = volatileRead32(&c->spmiObs, off);
    return 0;
}

int kSpmiObsTriggerCmd32(void *raw, uint32_t off, uint32_t cmdVal) {
    const SpmiKernelCtx *c = static_cast<const SpmiKernelCtx *>(raw);
    if (!c || !c->spmiObs.virt || off + 4U > c->spmiObs.bytes || (off & 3U) != 0U) return -1;
    if (tb376fc_rtc_spmi_validate_read_cmd(cmdVal) != TB376FC_RTC_OK) return -1;
    volatileWrite32(&c->spmiObs, off, cmdVal);
    return 0;
}

uint64_t kReadCntvct(void *) {
    return readArmCntvctEl0();
}

struct DsiKernelCtx {
    MmioWin                   appsSmmu{};
    MmioWin                   dispcc{};
    MmioWin                   dsi0{};
    MmioWin                   dsi1{};
    IOBufferMemoryDescriptor *dmaDesc{nullptr};
    uint8_t                  *dmaVa{nullptr};
    uint32_t                  dmaPaBase{0U};
    bool                      dmaPrepared{false};
    bool                      allowWrites{false};
};

int kDsiRead32(void *raw, uint64_t pa, uint32_t *outVal) {
    const DsiKernelCtx *c = static_cast<const DsiKernelCtx *>(raw);
    if (!c || !outVal || (pa & 3ULL) != 0ULL || tb376fc_rtc_is_forbidden_phys_range(pa, 4ULL) != 0) return -1;
    const MmioWin *wins[4] = {&c->appsSmmu, &c->dispcc, &c->dsi0, &c->dsi1};
    for (unsigned i = 0U; i < 4U; ++i) {
        const MmioWin *w = wins[i];
        if (w->virt && pa >= w->physBase && (pa - w->physBase) <= (w->bytes - 4ULL)) {
            *outVal = volatileRead32(w, static_cast<uint32_t>(pa - w->physBase));
            return 0;
        }
    }
    return -1;
}

int kDsiWrite32(void *raw, uint64_t pa, uint32_t val) {
    const DsiKernelCtx *c = static_cast<const DsiKernelCtx *>(raw);
    if (!c || !c->allowWrites || (pa & 3ULL) != 0ULL || tb376fc_rtc_is_forbidden_phys_range(pa, 4ULL) != 0) return -1;
    const MmioWin *wins[2] = {&c->dsi0, &c->dsi1};
    for (unsigned i = 0U; i < 2U; ++i) {
        const MmioWin *w = wins[i];
        if (w->virt && !w->readOnly && pa >= w->physBase && (pa - w->physBase) <= (w->bytes - 4ULL)) {
            volatileWrite32(w, static_cast<uint32_t>(pa - w->physBase), val);
            return 0;
        }
    }
    return -1;
}

int kDsiStageDmaBuf(void *raw, uint32_t ctrlIdx, const uint8_t pkt8[8], uint32_t *outIova) {
    DsiKernelCtx *c = static_cast<DsiKernelCtx *>(raw);
    if (!c || !c->dmaVa || !outIova || ctrlIdx >= 2U) return -1;
    const uint32_t slotOff = ctrlIdx * 32U;
    volatile uint8_t *dst = c->dmaVa + slotOff;
    for (unsigned i = 0U; i < 8U; ++i) {
        dst[i] = pkt8[i];
    }
    __asm__ volatile("dc cvac, %0\n\tdsb sy" :: "r"(c->dmaVa + slotOff) : "memory");
    *outIova = c->dmaPaBase + slotOff;
    return 0;
}

} // namespace

typedef void (*Tb376fcRtcPersistNotifyFn)(
    void *ctx,
    const uint8_t recBuf[TB376FC_RTC_OFFSET_RECORD_BYTES],
    uint64_t utcSec,
    int64_t swOffSec);

class Tb376fcPmk8550Rtc : public IORTC {
    OSDeclareDefaultStructors(Tb376fcPmk8550Rtc)

    IOLock                   *lock_{nullptr};
    Tb376fcRtcState           state_{};
    Tb376fcRtcPersistNotifyFn persistCb_{nullptr};
    void                     *persistCtx_{nullptr};

    void updateTelemetryPropsLocked();

public:
    bool init(OSDictionary *properties = nullptr) override;
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    void free() override;

    bool configureFromAnchoredState(const Tb376fcRtcState *anchored);
    void setPersistCallback(Tb376fcRtcPersistNotifyFn cb, void *ctx);
    int  readUtcSafe(uint64_t *outSec, uint32_t *outNsec);
    int  setUtcSoftSafe(uint64_t newUtcSec);
    int  snapshotOffsetRecordSafe(uint32_t flags,
                                  uint8_t outBuf[TB376FC_RTC_OFFSET_RECORD_BYTES],
                                  uint64_t *outUtcSec,
                                  int64_t *outSwOffSec);
    int  applyPersistedRecordSafe(const Tb376fcRtcOffsetRecord *rec,
                                  uint64_t bootArgUtcSec,
                                  int *outDidUpdate,
                                  uint64_t *outAppliedUtc,
                                  int64_t *outSwOffSec);

    long     getGMTTimeOfDay(void) override;
    void     setGMTTimeOfDay(long secs) override;
    void     getUTCTimeOfDay(clock_sec_t *secs, clock_nsec_t *nsecs) override;
    void     setUTCTimeOfDay(clock_sec_t secs, clock_nsec_t nsecs) override;
    void     setAlarmEnable(IOOptionBits message) override;
    IOReturn getMonotonicClockOffset(int64_t *usecs) override;
    IOReturn setMonotonicClockOffset(int64_t usecs) override;
    IOReturn getMonotonicClockAndTimestamp(uint64_t *usecs, uint64_t *mach_abs_time) override;
};

OSDefineMetaClassAndStructors(Tb376fcPmk8550Rtc, IORTC)

bool Tb376fcPmk8550Rtc::init(OSDictionary *properties) {
    if (!IORTC::init(properties)) return false;
    zeroBytes(&state_, sizeof(state_));
    persistCb_ = nullptr;
    persistCtx_ = nullptr;
    lock_ = IOLockAlloc();
    if (!lock_) return false;
    setName("PMK8550SPMIRTC");
    return true;
}

bool Tb376fcPmk8550Rtc::configureFromAnchoredState(const Tb376fcRtcState *anchored) {
    if (!anchored || !anchored->initialized || !lock_) return false;
    IOLockLock(lock_);
    copyBytes(&state_, anchored, sizeof(state_));
    IOLockUnlock(lock_);
    return true;
}

void Tb376fcPmk8550Rtc::setPersistCallback(Tb376fcRtcPersistNotifyFn cb, void *ctx) {
    if (!lock_) return;
    IOLockLock(lock_);
    persistCb_ = cb;
    persistCtx_ = ctx;
    IOLockUnlock(lock_);
}

void Tb376fcPmk8550Rtc::updateTelemetryPropsLocked() {
    setProperty("TB376FC,SPMIRTCPPID", static_cast<uint64_t>(state_.resolvedPpid), 32U);
    setProperty("TB376FC,SPMIHardwareWrites", 0ULL, 32U);
    setProperty("TB376FC,RippleRetryCount", static_cast<uint64_t>(state_.rippleRetryCount), 32U);
    setProperty("TB376FC,SoftwareOffsetSeconds", static_cast<uint64_t>(state_.swOffsetSeconds), 64U);
    setProperty("TB376FC,NonDestructiveRO", kOSBooleanTrue);
}

bool Tb376fcPmk8550Rtc::start(IOService *provider) {
    if (!provider || !lock_ || !state_.initialized || !IORTC::start(provider)) {
        return false;
    }
    IOLockLock(lock_);
    updateTelemetryPropsLocked();
    IOLockUnlock(lock_);
    publishResource("IORTC", this);
    registerService();
    return true;
}

void Tb376fcPmk8550Rtc::stop(IOService *provider) {
    setPersistCallback(nullptr, nullptr);
    IORTC::stop(provider);
}

void Tb376fcPmk8550Rtc::free() {
    if (lock_) {
        IOLockFree(lock_);
        lock_ = nullptr;
    }
    IORTC::free();
}

int Tb376fcPmk8550Rtc::readUtcSafe(uint64_t *outSec, uint32_t *outNsec) {
    if (!lock_) return TB376FC_RTC_ERR_IO;
    IOLockLock(lock_);
    const int rc = tb376fc_rtc_read_utc(&state_, readArmCntvctEl0(), outSec, outNsec);
    IOLockUnlock(lock_);
    return rc;
}

int Tb376fcPmk8550Rtc::setUtcSoftSafe(uint64_t newUtcSec) {
    if (!lock_) return TB376FC_RTC_ERR_IO;
    uint8_t recBuf[TB376FC_RTC_OFFSET_RECORD_BYTES];
    zeroBytes(recBuf, sizeof(recBuf));
    bool haveRec = false;
    uint64_t savedUtc = 0ULL;
    int64_t savedOff = 0LL;
    Tb376fcRtcPersistNotifyFn cb = nullptr;
    void *ctx = nullptr;

    IOLockLock(lock_);
    const uint64_t nowTicks = readArmCntvctEl0();
    const int rc = tb376fc_rtc_set_utc_soft(&state_, nowTicks, newUtcSec);
    if (rc == TB376FC_RTC_OK) {
        updateTelemetryPropsLocked();
        if (persistCb_ != nullptr &&
            tb376fc_rtc_encode_offset_record(&state_, nowTicks, 1U, recBuf) == TB376FC_RTC_OK) {
            haveRec = true;
            savedOff = state_.swOffsetSeconds;
            (void)tb376fc_rtc_read_utc(&state_, nowTicks, &savedUtc, nullptr);
            cb = persistCb_;
            ctx = persistCtx_;
        }
    }
    IOLockUnlock(lock_);

    // Stage async UFS write OUTSIDE lock_ — never blocks setUTCTimeOfDay/settimeofday!
    if (haveRec && cb != nullptr) {
        cb(ctx, recBuf, savedUtc, savedOff);
    }
    return rc;
}

int Tb376fcPmk8550Rtc::snapshotOffsetRecordSafe(uint32_t flags,
                                                uint8_t outBuf[TB376FC_RTC_OFFSET_RECORD_BYTES],
                                                uint64_t *outUtcSec,
                                                int64_t *outSwOffSec) {
    if (!lock_ || !outBuf) return TB376FC_RTC_ERR_BAD_ARG;
    IOLockLock(lock_);
    const uint64_t nowTicks = readArmCntvctEl0();
    const int rc = tb376fc_rtc_encode_offset_record(&state_, nowTicks, flags, outBuf);
    if (rc == TB376FC_RTC_OK) {
        if (outUtcSec) (void)tb376fc_rtc_read_utc(&state_, nowTicks, outUtcSec, nullptr);
        if (outSwOffSec) *outSwOffSec = state_.swOffsetSeconds;
    }
    IOLockUnlock(lock_);
    return rc;
}

int Tb376fcPmk8550Rtc::applyPersistedRecordSafe(const Tb376fcRtcOffsetRecord *rec,
                                                uint64_t bootArgUtcSec,
                                                int *outDidUpdate,
                                                uint64_t *outAppliedUtc,
                                                int64_t *outSwOffSec) {
    if (!lock_ || !rec) return TB376FC_RTC_ERR_BAD_ARG;
    IOLockLock(lock_);
    const int rc = tb376fc_rtc_apply_persisted_record(
        &state_, rec, readArmCntvctEl0(), bootArgUtcSec, outDidUpdate, outAppliedUtc);
    if (rc == TB376FC_RTC_OK) {
        if (outDidUpdate && *outDidUpdate) {
            updateTelemetryPropsLocked();
        }
        if (outSwOffSec) *outSwOffSec = state_.swOffsetSeconds;
    }
    IOLockUnlock(lock_);
    return rc;
}

long Tb376fcPmk8550Rtc::getGMTTimeOfDay(void) {
    uint64_t sec = 0ULL;
    if (readUtcSafe(&sec, nullptr) != TB376FC_RTC_OK) {
        return static_cast<long>(TB376FC_RTC_DEFAULT_FLOOR_SEC);
    }
    return static_cast<long>(sec);
}

void Tb376fcPmk8550Rtc::setGMTTimeOfDay(long secs) {
    if (secs > 0) {
        (void)setUtcSoftSafe(static_cast<uint64_t>(secs));
    }
}

void Tb376fcPmk8550Rtc::getUTCTimeOfDay(clock_sec_t *secs, clock_nsec_t *nsecs) {
    uint64_t s = 0ULL;
    uint32_t ns = 0U;
    (void)readUtcSafe(&s, &ns);
    if (secs) *secs = static_cast<clock_sec_t>(s);
    if (nsecs) *nsecs = static_cast<clock_nsec_t>(ns);
}

void Tb376fcPmk8550Rtc::setUTCTimeOfDay(clock_sec_t secs, clock_nsec_t) {
    (void)setUtcSoftSafe(static_cast<uint64_t>(secs));
}

void Tb376fcPmk8550Rtc::setAlarmEnable(IOOptionBits) {
    // Strictly non-destructive: Android PMK8550 RTC alarm @ 0x6200 is NEVER written!
}

IOReturn Tb376fcPmk8550Rtc::getMonotonicClockOffset(int64_t *usecs) {
    if (!usecs || !lock_) return kIOReturnBadArgument;
    IOLockLock(lock_);
    *usecs = state_.monotonicOffsetUsec;
    IOLockUnlock(lock_);
    return kIOReturnSuccess;
}

IOReturn Tb376fcPmk8550Rtc::setMonotonicClockOffset(int64_t usecs) {
    if (!lock_) return kIOReturnNotReady;
    IOLockLock(lock_);
    state_.monotonicOffsetUsec = usecs;
    IOLockUnlock(lock_);
    return kIOReturnSuccess;
}

IOReturn Tb376fcPmk8550Rtc::getMonotonicClockAndTimestamp(uint64_t *usecs, uint64_t *mach_abs_time) {
    if (!usecs || !mach_abs_time) return kIOReturnBadArgument;
    const uint64_t ticks = readArmCntvctEl0();
    *mach_abs_time = ticks;
    *usecs = (ticks * 10ULL) / 192ULL; // 19.2 MHz ticks -> microseconds
    return kIOReturnSuccess;
}

namespace {

struct RtcBlKernelRuntime {
    IOLock                  *ioLock{nullptr};
    IOLock                  *persistLock{nullptr};
    IOService               *providerRoot{nullptr};
    Tb376fcPmk8550Rtc       *rtcService{nullptr};
    DsiKernelCtx             dsiCtx{};
    Tb376fcRtcBlBootConfig   bootCfg{};
    Tb376fcRtcState          fallbackRtc{};
    Tb376fcS2IdleCoordinator s2idle{};
    uint64_t                 utcBootArg{0ULL};
    thread_t                 persistThread{nullptr};
    uint32_t                 persistWaitToken{0U};
    uint32_t                 persistStagedGen{0U};
    uint32_t                 persistFlushedGen{0U};
    uint8_t                  persistStagedBuf[TB376FC_RTC_OFFSET_RECORD_BYTES];
    uint64_t                 persistStagedUtc{0ULL};
    int64_t                  persistStagedOff{0LL};
    volatile uint32_t        persistThreadExited{1U};
    thread_t                 s2idleTestThread{nullptr};
    volatile uint32_t        s2idleTestExited{1U};
    volatile uint32_t        s2idleCycleBusy{0U};
    volatile uint32_t        s2idleWakeRequested{0U};
    uint8_t                  s2idleTestArmed{0U};
    uint32_t                 s2idleTestSleepMs{TB376FC_S2IDLE_DEFAULT_SLEEP_MS};
    uint32_t                 s2idleTestDelaySec{25U};
    volatile uint32_t        stopping{0U};
    volatile uint32_t        activeCallers{0U};
};

IOLock             *gRtcLifeLock = nullptr;
uint32_t            gRtcLifeInit = 0U;
IOLock             *gRtcMgrLock  = nullptr;
uint32_t            gRtcMgrInit  = 0U;
RtcBlKernelRuntime *gRtcRuntime  = nullptr;

uint64_t parseBootArgUtcKernel() {
    char buf[32];
    zeroBytes(buf, sizeof(buf));
    if (PE_parse_boot_arg_str("tb376fc-utc", buf, static_cast<int>(sizeof(buf)))) {
        uint64_t parsed = 0ULL;
        if (tb376fc_rtc_parse_utc_bootarg(buf, &parsed) == TB376FC_RTC_OK) {
            return parsed;
        }
    }
    return 0ULL;
}

void stageRtcPersistRecord(RtcBlKernelRuntime *rt,
                           const uint8_t recBuf[TB376FC_RTC_OFFSET_RECORD_BYTES],
                           uint64_t utcSec,
                           int64_t swOffSec) {
    if (!rt || !rt->persistLock || !recBuf) return;
    if (__atomic_load_n(&rt->stopping, __ATOMIC_ACQUIRE) != 0U) return;
    IOLockLock(rt->persistLock);
    copyBytes(rt->persistStagedBuf, recBuf, TB376FC_RTC_OFFSET_RECORD_BYTES);
    rt->persistStagedUtc = utcSec;
    rt->persistStagedOff = swOffSec;
    rt->persistStagedGen += 1U;
    IOLockWakeup(rt->persistLock, &rt->persistWaitToken, false);
    IOLockUnlock(rt->persistLock);
}

RtcBlKernelRuntime *acquireRtcBlRuntime();
void releaseRtcBlRuntime(RtcBlKernelRuntime *rt);

void onRtcSoftSetPersist(void * /*ctx*/,
                         const uint8_t recBuf[TB376FC_RTC_OFFSET_RECORD_BYTES],
                         uint64_t utcSec,
                         int64_t swOffSec) {
    // Re-acquire runtime safely via activeCallers so external IORTC::setUTCTimeOfDay()
    // callbacks executing outside Tb376fcPmk8550Rtc::lock_ can never UAF a stopping runtime.
    RtcBlKernelRuntime *rt = acquireRtcBlRuntime();
    if (!rt) return;
    stageRtcPersistRecord(rt, recBuf, utcSec, swOffSec);
    releaseRtcBlRuntime(rt);
}

bool sleepInterruptibleMs(const RtcBlKernelRuntime *rt, uint32_t totalMs) {
    uint32_t waited = 0U;
    while (waited < totalMs) {
        if (__atomic_load_n(&rt->stopping, __ATOMIC_ACQUIRE) != 0U) return false;
        const uint32_t step = (totalMs - waited > 100U) ? 100U : (totalMs - waited);
        IOSleep(step);
        waited += step;
    }
    return (__atomic_load_n(&rt->stopping, __ATOMIC_ACQUIRE) == 0U);
}

int readRtcOffsetFileKernel(uint8_t outBuf[TB376FC_RTC_OFFSET_RECORD_BYTES]) {
    if (!outBuf) return EINVAL;
    if (__atomic_load_n(&rootvnode, __ATOMIC_ACQUIRE) == nullptr) return ENOENT;
    vfs_context_t ctx = vfs_context_kernel();
    if (!ctx) return ENOENT;

    vnode_t vp = NULLVP;
    int err = vnode_open(TB376FC_RTC_OFFSET_FILE_PATH, FREAD | O_NOFOLLOW, 0, 0, &vp, ctx);
    if (err != 0) return err;

    int resid = 0;
    err = vn_rdwr(UIO_READ, vp, reinterpret_cast<caddr_t>(outBuf),
                  static_cast<int>(TB376FC_RTC_OFFSET_RECORD_BYTES), 0,
                  UIO_SYSSPACE, IO_NOAUTH, vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx));
    (void)vnode_close(vp, FREAD, ctx);
    if (err != 0) return err;
    if (resid != 0) return EIO;
    return 0;
}

int writeRtcOffsetFileKernel(const uint8_t buf[TB376FC_RTC_OFFSET_RECORD_BYTES]) {
    if (!buf) return EINVAL;
    if (__atomic_load_n(&rootvnode, __ATOMIC_ACQUIRE) == nullptr) return ENOENT;
    vfs_context_t ctx = vfs_context_kernel();
    if (!ctx) return ENOENT;

    vnode_t vp = NULLVP;
    int err = vnode_open(TB376FC_RTC_OFFSET_FILE_PATH,
                         O_CREAT | O_TRUNC | FWRITE | O_NOFOLLOW, 0644, 0, &vp, ctx);
    if (err != 0) return err;

    __attribute__((uninitialized)) struct vnode_attr vaTrunc;
    zeroBytes(&vaTrunc, sizeof(vaTrunc));
    VATTR_INIT(&vaTrunc);
    VATTR_SET(&vaTrunc, va_data_size, 0ULL);
    (void)vnode_setattr(vp, &vaTrunc, ctx);

    int resid = 0;
    err = vn_rdwr(UIO_WRITE, vp,
                  reinterpret_cast<caddr_t>(const_cast<uint8_t *>(buf)),
                  static_cast<int>(TB376FC_RTC_OFFSET_RECORD_BYTES), 0,
                  UIO_SYSSPACE, IO_NOAUTH | IO_UNIT,
                  vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx));
    if (err == 0 && resid != 0) err = EIO;

    if (err == 0) {
        __attribute__((uninitialized)) struct vnode_attr va;
        zeroBytes(&va, sizeof(va));
        VATTR_INIT(&va);
        VATTR_SET(&va, va_mode, 0644);
        VATTR_SET(&va, va_uid, 0);
        VATTR_SET(&va, va_gid, 0);
        VATTR_SET(&va, va_data_size, static_cast<uint64_t>(TB376FC_RTC_OFFSET_RECORD_BYTES));
        err = vnode_setattr(vp, &va, ctx);
    }
    if (err == 0) {
        err = VNOP_FSYNC(vp, MNT_WAIT, ctx);
    }
    const int closeErr = vnode_close(vp, FWRITE, ctx);
    return (err != 0) ? err : closeErr;
}

void rtcPersistWorkerLoop(RtcBlKernelRuntime *rt) {
    if (!rt || !rt->persistLock || !rt->rtcService) return;

    // Phase A: Wait safely until rootvnode + /private/var/ngpu are mounted (up to 60s).
    bool ngpuMounted = false;
    for (uint32_t tries = 0U; tries < 120U; ++tries) {
        if (__atomic_load_n(&rt->stopping, __ATOMIC_ACQUIRE) != 0U) return;
        if (__atomic_load_n(&rootvnode, __ATOMIC_ACQUIRE) != nullptr) {
            vfs_context_t ctx = vfs_context_kernel();
            if (ctx != nullptr) {
                vnode_t dirVp = NULLVP;
                if (vnode_open(TB376FC_RTC_OFFSET_DIR_PATH, FREAD | O_NOFOLLOW, 0, 0, &dirVp, ctx) == 0) {
                    (void)vnode_close(dirVp, FREAD, ctx);
                    ngpuMounted = true;
                    break;
                }
            }
        }
        if (!sleepInterruptibleMs(rt, 500U)) return;
    }

    if (ngpuMounted && __atomic_load_n(&rt->stopping, __ATOMIC_ACQUIRE) == 0U) {
        uint8_t fileBuf[TB376FC_RTC_OFFSET_RECORD_BYTES];
        zeroBytes(fileBuf, sizeof(fileBuf));
        bool needSeedWrite = false;
        const int rerr = readRtcOffsetFileKernel(fileBuf);
        if (rerr == 0) {
            Tb376fcRtcOffsetRecord rec{};
            if (tb376fc_rtc_decode_offset_record(fileBuf, sizeof(fileBuf), &rec) == TB376FC_RTC_OK) {
                int didUpdate = 0;
                uint64_t appliedUtc = 0ULL;
                int64_t appliedOff = 0LL;
                const int arc = rt->rtcService->applyPersistedRecordSafe(
                    &rec, rt->utcBootArg, &didUpdate, &appliedUtc, &appliedOff);
                if (arc == TB376FC_RTC_OK) {
                    __atomic_store_n(&tb376fc_rtc_persist_loaded, 1U, __ATOMIC_RELEASE);
                    if (didUpdate) {
                        clock_initialize_calendar();
                        IOLog("[tb376fc-rtc] restored %s utc=%llu saved_hw=%u off=%lld\n",
                              TB376FC_RTC_OFFSET_FILE_PATH,
                              static_cast<unsigned long long>(appliedUtc),
                              static_cast<unsigned>(rec.savedHwSeconds),
                              static_cast<long long>(appliedOff));
                    } else if (rt->utcBootArg != 0ULL) {
                        // Host boot-arg tb376fc-utc was newer than persisted record -> refresh UFS file!
                        needSeedWrite = true;
                    }
                } else if (rt->utcBootArg != 0ULL) {
                    needSeedWrite = true;
                }
            } else if (rt->utcBootArg != 0ULL) {
                needSeedWrite = true;
            }
        } else if (rt->utcBootArg != 0ULL) {
            needSeedWrite = true;
        }

        if (needSeedWrite) {
            uint8_t seedBuf[TB376FC_RTC_OFFSET_RECORD_BYTES];
            zeroBytes(seedBuf, sizeof(seedBuf));
            uint64_t seedUtc = 0ULL;
            int64_t seedOff = 0LL;
            if (rt->rtcService->snapshotOffsetRecordSafe(0U, seedBuf, &seedUtc, &seedOff) == TB376FC_RTC_OK) {
                stageRtcPersistRecord(rt, seedBuf, seedUtc, seedOff);
            }
        }
    }

    // Phase B: Event-driven UFS persistence loop (0 polling CPU while idle).
    uint32_t failRetries = 0U;
    uint32_t errLogs = 0U;
    while (__atomic_load_n(&rt->stopping, __ATOMIC_ACQUIRE) == 0U) {
        uint8_t workBuf[TB376FC_RTC_OFFSET_RECORD_BYTES];
        uint32_t workGen = 0U;
        uint64_t workUtc = 0ULL;
        int64_t workOff = 0LL;
        bool hasWork = false;

        IOLockLock(rt->persistLock);
        while (__atomic_load_n(&rt->stopping, __ATOMIC_ACQUIRE) == 0U &&
               rt->persistStagedGen == rt->persistFlushedGen) {
            IOLockSleep(rt->persistLock, &rt->persistWaitToken, THREAD_UNINT);
        }
        if (__atomic_load_n(&rt->stopping, __ATOMIC_ACQUIRE) == 0U &&
            rt->persistStagedGen != rt->persistFlushedGen) {
            copyBytes(workBuf, rt->persistStagedBuf, TB376FC_RTC_OFFSET_RECORD_BYTES);
            workGen = rt->persistStagedGen;
            workUtc = rt->persistStagedUtc;
            workOff = rt->persistStagedOff;
            hasWork = true;
        }
        IOLockUnlock(rt->persistLock);

        if (!hasWork) break;

        const int werr = writeRtcOffsetFileKernel(workBuf);
        __atomic_store_n(&tb376fc_rtc_persist_last_err, werr, __ATOMIC_RELEASE);
        if (werr == 0) {
            failRetries = 0U;
            IOLockLock(rt->persistLock);
            rt->persistFlushedGen = workGen;
            IOLockUnlock(rt->persistLock);
            const uint32_t wc = __atomic_add_fetch(&tb376fc_rtc_persist_writes, 1U, __ATOMIC_RELAXED);
            IOLog("[tb376fc-rtc] persisted %s writes=%u utc=%llu off=%lld\n",
                  TB376FC_RTC_OFFSET_FILE_PATH,
                  static_cast<unsigned>(wc),
                  static_cast<unsigned long long>(workUtc),
                  static_cast<long long>(workOff));
        } else {
            ++failRetries;
            if (errLogs < 4U) {
                ++errLogs;
                IOLog("[tb376fc-rtc] persist retry=%u err=%d path=%s\n",
                      static_cast<unsigned>(failRetries), werr, TB376FC_RTC_OFFSET_FILE_PATH);
            }
            if (failRetries >= 20U) {
                // Give up on this generation to avoid spinning forever on a read-only filesystem.
                failRetries = 0U;
                IOLockLock(rt->persistLock);
                rt->persistFlushedGen = workGen;
                IOLockUnlock(rt->persistLock);
            } else {
                if (!sleepInterruptibleMs(rt, 2000U)) break;
            }
        }
    }
}

void rtcPersistThreadEntry(void *arg, wait_result_t) {
    RtcBlKernelRuntime *rt = static_cast<RtcBlKernelRuntime *>(arg);
    if (rt) {
        rtcPersistWorkerLoop(rt);
        __atomic_store_n(&rt->persistThreadExited, 1U, __ATOMIC_RELEASE);
    }
    thread_terminate(current_thread());
}

IOLock *ensureSpinFreeLock(IOLock **slot, uint32_t *initState) {
    if (__atomic_load_n(initState, __ATOMIC_ACQUIRE) == 2U) return *slot;
    uint32_t exp = 0U;
    if (__atomic_compare_exchange_n(initState, &exp, 1U, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        *slot = IOLockAlloc();
        __atomic_store_n(initState, (*slot != nullptr) ? 2U : 0U, __ATOMIC_RELEASE);
        return *slot;
    }
    while (__atomic_load_n(initState, __ATOMIC_ACQUIRE) == 1U) {
        IOSleep(1U);
    }
    return *slot;
}

RtcBlKernelRuntime *acquireRtcBlRuntime() {
    IOLock *lk = ensureSpinFreeLock(&gRtcMgrLock, &gRtcMgrInit);
    if (!lk) return nullptr;
    IOLockLock(lk);
    RtcBlKernelRuntime *rt = __atomic_load_n(&gRtcRuntime, __ATOMIC_ACQUIRE);
    if (rt && __atomic_load_n(&rt->stopping, __ATOMIC_ACQUIRE) == 0U) {
        __atomic_fetch_add(&rt->activeCallers, 1U, __ATOMIC_ACQ_REL);
    } else {
        rt = nullptr;
    }
    IOLockUnlock(lk);
    return rt;
}

void releaseRtcBlRuntime(RtcBlKernelRuntime *rt) {
    if (!rt) return;
    IOLock *lk = ensureSpinFreeLock(&gRtcMgrLock, &gRtcMgrInit);
    if (lk) IOLockLock(lk);
    __atomic_fetch_sub(&rt->activeCallers, 1U, __ATOMIC_ACQ_REL);
    if (lk) IOLockUnlock(lk);
}

int platformClockReadBridge(uint64_t *seconds) {
    if (!seconds) return -1;
    uint32_t ns = 0U;
    return (tb376fc_rtc_kernel_get_utc(seconds, &ns) == TB376FC_RTC_OK) ? 0 : -1;
}

void platformClockSetBridge(uint64_t seconds) {
    (void)tb376fc_rtc_kernel_set_utc_soft(seconds);
}

void queryS2IdleTestArgs(uint8_t *outTestArmed, uint32_t *outSleepMs, uint32_t *outDelaySec) {
    uint32_t s2Test = 0U, periphGate = 0U, sleepMs = TB376FC_S2IDLE_DEFAULT_SLEEP_MS, delaySec = 25U;
    (void)PE_parse_boot_argn("tb376fc-s2idle-test", &s2Test, sizeof(s2Test));
    (void)PE_parse_boot_argn("tb376fc-periph-gate", &periphGate, sizeof(periphGate));
    (void)PE_parse_boot_argn("tb376fc-s2idle-ms", &sleepMs, sizeof(sleepMs));
    (void)PE_parse_boot_argn("tb376fc-s2idle-delay", &delaySec, sizeof(delaySec));
    if (delaySec < 5U) delaySec = 5U;
    if (delaySec > 120U) delaySec = 120U;
    if (outTestArmed) *outTestArmed = (s2Test != 0U || periphGate == 3U) ? 1U : 0U;
    if (outSleepMs)   *outSleepMs   = tb376fc_s2idle_clamp_sleep_ms(sleepMs);
    if (outDelaySec)  *outDelaySec  = delaySec;
}

void queryBootConfigFromPe(Tb376fcRtcBlBootConfig *outCfg) {
    uint32_t probeVal = 0U, rtcVal = 0U, dsiBlVal = 0U, genBlVal = 0U, s2Val = 0U;
    const int hasProbe = PE_parse_boot_argn("tb376fc-rtc-bl-probe", &probeVal, sizeof(probeVal)) ? 1 : 0;
    const int hasRtc   = PE_parse_boot_argn("tb376fc-rtc", &rtcVal, sizeof(rtcVal)) ? 1 : 0;
    const int hasDsiBl = PE_parse_boot_argn("tb376fc-dsi-backlight", &dsiBlVal, sizeof(dsiBlVal)) ? 1 : 0;
    const int hasGenBl = PE_parse_boot_argn("tb376fc-backlight", &genBlVal, sizeof(genBlVal)) ? 1 : 0;
    const int hasBl    = (hasDsiBl || hasGenBl) ? 1 : 0;
    const uint32_t blVal = hasDsiBl ? dsiBlVal : genBlVal;
    int hasS2          = PE_parse_boot_argn("tb376fc-s2idle", &s2Val, sizeof(s2Val)) ? 1 : 0;
    if (!hasS2) {
        uint8_t testArmed = 0U;
        queryS2IdleTestArgs(&testArmed, nullptr, nullptr);
        if (testArmed != 0U) {
            hasS2 = 1;
            s2Val = 1U;
        }
    }
    tb376fc_rtc_bl_resolve_boot_config(hasProbe, probeVal, hasRtc, rtcVal, hasBl, blVal, hasS2, s2Val, outCfg);
    __atomic_store_n(&tb376fc_rtc_bl_boot_mode, static_cast<uint32_t>(outCfg->topMode), __ATOMIC_RELEASE);
}

void cleanupDsiKernelCtx(DsiKernelCtx *c) {
    if (!c) return;
    c->allowWrites = false;
    c->dmaVa = nullptr;
    c->dmaPaBase = 0U;
    if (c->dmaDesc) {
        if (c->dmaPrepared) {
            (void)c->dmaDesc->complete();
            c->dmaPrepared = false;
        }
        OSSafeReleaseNULL(c->dmaDesc);
    }
    unmapMmioWin(&c->dsi1);
    unmapMmioWin(&c->dsi0);
    unmapMmioWin(&c->dispcc);
    unmapMmioWin(&c->appsSmmu);
}

void stopAndDestroyRtcService(IOService *root, Tb376fcPmk8550Rtc **slot) {
    if (!slot || !*slot) return;
    Tb376fcPmk8550Rtc *dev = *slot;
    *slot = nullptr;
    dev->terminate(kIOServiceRequired | kIOServiceSynchronous);
    if (root && dev->getProvider() == root) {
        dev->stop(root);
        dev->detach(root);
    }
    dev->release();
}

void stopRtcPersistThread(RtcBlKernelRuntime *rt) {
    if (!rt) return;
    __atomic_store_n(&rt->stopping, 1U, __ATOMIC_RELEASE);
    if (rt->persistThread) {
        while (__atomic_load_n(&rt->persistThreadExited, __ATOMIC_ACQUIRE) == 0U) {
            if (rt->persistLock) {
                IOLockLock(rt->persistLock);
                IOLockWakeup(rt->persistLock, &rt->persistWaitToken, false);
                IOLockUnlock(rt->persistLock);
            }
            IOSleep(2U);
        }
        thread_deallocate(rt->persistThread);
        rt->persistThread = nullptr;
    }
}

void stopS2IdleTestThread(RtcBlKernelRuntime *rt) {
    if (!rt) return;
    __atomic_store_n(&rt->stopping, 1U, __ATOMIC_RELEASE);
    __atomic_store_n(&rt->s2idleWakeRequested, 1U, __ATOMIC_RELEASE);
    if (rt->s2idleTestThread) {
        while (__atomic_load_n(&rt->s2idleTestExited, __ATOMIC_ACQUIRE) == 0U) {
            IOSleep(2U);
        }
        thread_deallocate(rt->s2idleTestThread);
        rt->s2idleTestThread = nullptr;
    }
}

void s2idleSelftestThreadEntry(void *arg, wait_result_t) {
    RtcBlKernelRuntime *rt = static_cast<RtcBlKernelRuntime *>(arg);
    if (rt) {
        if (__atomic_load_n(&rt->stopping, __ATOMIC_ACQUIRE) == 0U) {
            const uint32_t delayMs = rt->s2idleTestDelaySec * 1000U;
            if (sleepInterruptibleMs(rt, delayMs) &&
                __atomic_load_n(&rt->stopping, __ATOMIC_ACQUIRE) == 0U) {
                (void)tb376fc_s2idle_run_short_cycle(rt->s2idleTestSleepMs, nullptr);
            }
        }
        __atomic_store_n(&rt->s2idleTestExited, 1U, __ATOMIC_RELEASE);
    }
    thread_terminate(current_thread());
}

void destroyRtcBlRuntimeObject(RtcBlKernelRuntime *rt) {
    if (!rt) return;
    if (rt->rtcService) {
        rt->rtcService->setPersistCallback(nullptr, nullptr);
    }
    stopS2IdleTestThread(rt);
    stopRtcPersistThread(rt);
    stopAndDestroyRtcService(rt->providerRoot, &rt->rtcService);
    cleanupDsiKernelCtx(&rt->dsiCtx);
    if (rt->persistLock) {
        IOLockFree(rt->persistLock);
        rt->persistLock = nullptr;
    }
    if (rt->ioLock) IOLockFree(rt->ioLock);
    if (rt->providerRoot) rt->providerRoot->release();
    IODelete(rt, RtcBlKernelRuntime, 1);
}

} // namespace

extern "C" {

int tb376fc_rtc_bl_probe(void) {
    Tb376fcRtcBlBootConfig cfg{};
    queryBootConfigFromPe(&cfg);
    if (cfg.topMode == TB376FC_RTC_BL_MODE_OFF) {
        __atomic_store_n(&tb376fc_rtc_last_probe_rc, TB376FC_RTC_ERR_DISABLED, __ATOMIC_RELEASE);
        return TB376FC_RTC_ERR_DISABLED;
    }

    SpmiKernelCtx spmi{};
    int rtcRc = TB376FC_RTC_ERR_IO;
    Tb376fcRtcState rtcSt{};
    if (mapMmioWin(TB376FC_RTC_SPMI_CORE_PHYS, TB376FC_RTC_SPMI_CORE_SIZE, true, &spmi.spmiCore) &&
        mapMmioWin(TB376FC_RTC_SPMI_OBSRVR_PHYS, TB376FC_RTC_SPMI_OBSRVR_SIZE, false, &spmi.spmiObs)) {
        Tb376fcRtcSpmiRoOps roOps{&spmi, kSpmiCoreRead32, kSpmiObsRead32, kSpmiObsTriggerCmd32, kReadCntvct};
        const uint64_t utcArg = parseBootArgUtcKernel();
        const uint64_t floor = tb376fc_rtc_resolve_effective_floor(armdt_platform_clock_floor, utcArg);
        rtcRc = tb376fc_rtc_probe_and_anchor_ro(&rtcSt, &roOps, floor);
    }
    unmapMmioWin(&spmi.spmiObs);
    unmapMmioWin(&spmi.spmiCore);

    DsiKernelCtx dsi{};
    int dsiRc = TB376FC_RTC_ERR_CLOCKS_OFF;
    uint32_t gdscr = 0U, dsi0Sts = 0U, dsi1Sts = 0U;
    if (mapMmioWin(TB376FC_BL_DISPCC_PHYS, TB376FC_BL_DISPCC_SIZE, true, &dsi.dispcc) &&
        mapMmioWin(TB376FC_BL_DSI0_PHYS, TB376FC_BL_DSI_SIZE, true, &dsi.dsi0) &&
        mapMmioWin(TB376FC_BL_DSI1_PHYS, TB376FC_BL_DSI_SIZE, true, &dsi.dsi1)) {
        Tb376fcBlDsiHwOps dsiOps{&dsi, kDsiRead32, nullptr, nullptr};
        dsiRc = tb376fc_bl_probe_dual_dsi_ro(&dsiOps, &gdscr, &dsi0Sts, &dsi1Sts);
    }
    unmapMmioWin(&dsi.dsi1);
    unmapMmioWin(&dsi.dsi0);
    unmapMmioWin(&dsi.dispcc);

    IOLog("[tb376fc-rtc-bl] RO probe rtc_rc=%d ppid=0x%04x hw_sec=%u dsi_rc=%d gdscr=0x%08x spmi_writes=0\n",
          rtcRc, static_cast<unsigned>(rtcSt.resolvedPpid), rtcSt.anchorHwSeconds, dsiRc, gdscr);
    __atomic_store_n(&tb376fc_rtc_last_probe_rc, rtcRc, __ATOMIC_RELEASE);
    return rtcRc;
}

int tb376fc_rtc_bl_start(void) {
    Tb376fcRtcBlBootConfig cfg{};
    queryBootConfigFromPe(&cfg);
    if (cfg.topMode == TB376FC_RTC_BL_MODE_OFF) {
        return TB376FC_RTC_ERR_DISABLED;
    }
    if (cfg.probeReadOnly) {
        return tb376fc_rtc_bl_probe();
    }

    IOLock *lifeLk = ensureSpinFreeLock(&gRtcLifeLock, &gRtcLifeInit);
    IOLock *mgrLk  = ensureSpinFreeLock(&gRtcMgrLock, &gRtcMgrInit);
    if (!lifeLk || !mgrLk) return TB376FC_RTC_ERR_IO;

    IOLockLock(lifeLk);
    IOLockLock(mgrLk);
    if (gRtcRuntime != nullptr) {
        IOLockUnlock(mgrLk);
        IOLockUnlock(lifeLk);
        return TB376FC_RTC_OK;
    }
    IOLockUnlock(mgrLk);

    IOService *root = IOService::getPlatform();
    if (!root) root = IOService::getResourceService();
    if (!root) {
        IOLockUnlock(lifeLk);
        return TB376FC_RTC_ERR_IO;
    }

    RtcBlKernelRuntime *rt = IONew(RtcBlKernelRuntime, 1);
    if (!rt) {
        IOLockUnlock(lifeLk);
        return TB376FC_RTC_ERR_IO;
    }
    zeroBytes(rt, sizeof(*rt));
    rt->persistThreadExited = 1U;
    rt->s2idleTestExited = 1U;
    rt->bootCfg = cfg;
    rt->providerRoot = root;
    root->retain();
    rt->ioLock = IOLockAlloc();
    rt->persistLock = IOLockAlloc();
    if (!rt->ioLock || !rt->persistLock) {
        destroyRtcBlRuntimeObject(rt);
        IOLockUnlock(lifeLk);
        return TB376FC_RTC_ERR_IO;
    }
    (void)tb376fc_s2idle_init(&rt->s2idle, nullptr, TB376FC_BL_DBV_DEFAULT_DESKTOP, monotonicNowMsKernel());

    if (cfg.rtcEnabled) {
        if (!tb376fc_rtc_ensure_registered()) {
            destroyRtcBlRuntimeObject(rt);
            IOLockUnlock(lifeLk);
            return TB376FC_RTC_ERR_IO;
        }
        const uint64_t utcBootArg = parseBootArgUtcKernel();
        rt->utcBootArg = utcBootArg;
        __atomic_store_n(&tb376fc_rtc_utc_bootarg_sec, utcBootArg, __ATOMIC_RELEASE);
        const uint64_t effFloor = tb376fc_rtc_resolve_effective_floor(armdt_platform_clock_floor, utcBootArg);
        if (effFloor > armdt_platform_clock_floor) {
            armdt_platform_clock_floor = effFloor;
        }

        SpmiKernelCtx spmi{};
        Tb376fcRtcState anchored{};
        int rrc = TB376FC_RTC_ERR_IO;
        if (mapMmioWin(TB376FC_RTC_SPMI_CORE_PHYS, TB376FC_RTC_SPMI_CORE_SIZE, true, &spmi.spmiCore) &&
            mapMmioWin(TB376FC_RTC_SPMI_OBSRVR_PHYS, TB376FC_RTC_SPMI_OBSRVR_SIZE, false, &spmi.spmiObs)) {
            Tb376fcRtcSpmiRoOps roOps{&spmi, kSpmiCoreRead32, kSpmiObsRead32, kSpmiObsTriggerCmd32, kReadCntvct};
            rrc = tb376fc_rtc_probe_and_anchor_ro(&anchored, &roOps, effFloor);
        }
        unmapMmioWin(&spmi.spmiObs);
        unmapMmioWin(&spmi.spmiCore);
        IOLog("[tb376fc-rtc] anchor rc=%d ppid=0x%04x apid=%d type=0x%02x sub=0x%02x en=0x%02x hw_sec=%u utc_arg=%llu eff_floor=%llu off=%lld\n",
              rrc, static_cast<unsigned>(anchored.resolvedPpid), static_cast<int>(anchored.resolvedApid),
              static_cast<unsigned>(anchored.perphType), static_cast<unsigned>(anchored.perphSubtype),
              static_cast<unsigned>(anchored.rtcEnCtl), static_cast<unsigned>(anchored.anchorHwSeconds),
              static_cast<unsigned long long>(utcBootArg),
              static_cast<unsigned long long>(effFloor),
              static_cast<long long>(anchored.swOffsetSeconds));
        if (rrc != TB376FC_RTC_OK) {
            destroyRtcBlRuntimeObject(rt);
            IOLockUnlock(lifeLk);
            return rrc;
        }
        copyBytes(&rt->fallbackRtc, &anchored, sizeof(anchored));

        Tb376fcPmk8550Rtc *svc = OSTypeAlloc(Tb376fcPmk8550Rtc);
        if (!svc || !svc->init(nullptr) || !svc->configureFromAnchoredState(&anchored) || !svc->attach(root)) {
            if (svc) svc->release();
            destroyRtcBlRuntimeObject(rt);
            IOLockUnlock(lifeLk);
            return TB376FC_RTC_ERR_IO;
        }
        if (!svc->start(root)) {
            svc->detach(root);
            svc->release();
            destroyRtcBlRuntimeObject(rt);
            IOLockUnlock(lifeLk);
            return TB376FC_RTC_ERR_IO;
        }
        rt->rtcService = svc;
    }

    if (cfg.backlightEnabled) {
        int dsiPreflightRc = TB376FC_RTC_ERR_IO;
        int stage1Active = 0;
        if (mapMmioWin(TB376FC_BL_APPS_SMMU_PHYS, TB376FC_BL_APPS_SMMU_SIZE, true, &rt->dsiCtx.appsSmmu)) {
            Tb376fcBlDsiHwOps smmuRoOps{&rt->dsiCtx, kDsiRead32, nullptr, nullptr};
            dsiPreflightRc = tb376fc_bl_check_apps_smmu_bypass_ro(&smmuRoOps, &stage1Active);
        }
        bool dsiArmed = false;
        if (dsiPreflightRc == TB376FC_RTC_OK) {
            const IOOptionBits mdOpts = static_cast<IOOptionBits>(kIODirectionInOut) |
                                        static_cast<IOOptionBits>(kIOMemoryMapperNone);
            rt->dsiCtx.dmaDesc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
                kernel_task, mdOpts, 64U, 0x00000000FFFFF000ULL);
            if (rt->dsiCtx.dmaDesc && rt->dsiCtx.dmaDesc->prepare() == kIOReturnSuccess) {
                rt->dsiCtx.dmaPrepared = true;
                IOByteCount segLen = 0U;
                const addr64_t segPa = rt->dsiCtx.dmaDesc->getPhysicalSegment(0U, &segLen, kIOMemoryMapperNone);
                if (rt->dsiCtx.dmaDesc->getBytesNoCopy() != nullptr &&
                    segPa >= 0x80000000ULL && segPa <= 0xFBFFFFFFULL && segLen >= 64U &&
                    tb376fc_rtc_is_forbidden_phys_range(segPa, 64ULL) == 0 &&
                    mapMmioWin(TB376FC_BL_DISPCC_PHYS, TB376FC_BL_DISPCC_SIZE, true, &rt->dsiCtx.dispcc) &&
                    mapMmioWin(TB376FC_BL_DSI0_PHYS, TB376FC_BL_DSI_SIZE, false, &rt->dsiCtx.dsi0) &&
                    mapMmioWin(TB376FC_BL_DSI1_PHYS, TB376FC_BL_DSI_SIZE, false, &rt->dsiCtx.dsi1)) {
                    rt->dsiCtx.dmaVa = static_cast<uint8_t *>(rt->dsiCtx.dmaDesc->getBytesNoCopy());
                    rt->dsiCtx.dmaPaBase = static_cast<uint32_t>(segPa);
                    rt->dsiCtx.allowWrites = true;
                    dsiArmed = true;
                }
            }
        }
        if (!dsiArmed) {
            cleanupDsiKernelCtx(&rt->dsiCtx);
            rt->bootCfg.backlightEnabled = 0U;
            IOLog("[tb376fc-rtc-bl] DSI CMD_MODE_DMA preflight declined (rc=%d, smmu_stage1=%d); "
                  "allowWrites=false while preserving IORTC/S2Idle\n",
                  dsiPreflightRc, stage1Active);
            if (!cfg.rtcEnabled && !cfg.s2idleEnabled) {
                destroyRtcBlRuntimeObject(rt);
                IOLockUnlock(lifeLk);
                return (dsiPreflightRc != TB376FC_RTC_OK) ? dsiPreflightRc : TB376FC_RTC_ERR_IO;
            }
        }
    }

    IOLockLock(mgrLk);
    __atomic_store_n(&gRtcRuntime, rt, __ATOMIC_RELEASE);
    IOLockUnlock(mgrLk);

    if (cfg.rtcEnabled) {
        if (rt->rtcService) {
            rt->rtcService->setPersistCallback(onRtcSoftSetPersist, nullptr);
        }
        armdt_platform_clock_register(platformClockReadBridge, platformClockSetBridge);
        // Re-sync XNU live calendar immediately from our newly anchored PMK8550 + tb376fc-utc clock
        // so launchd starts on real UTC (not kernel build date 2026-11-19)!
        clock_initialize_calendar();

        __atomic_store_n(&rt->persistThreadExited, 0U, __ATOMIC_RELEASE);
        if (kernel_thread_start(rtcPersistThreadEntry, rt, &rt->persistThread) != KERN_SUCCESS) {
            __atomic_store_n(&rt->persistThreadExited, 1U, __ATOMIC_RELEASE);
            rt->persistThread = nullptr;
            IOLog("[tb376fc-rtc] WARN: persist worker thread start failed\n");
        }
    }
    if (cfg.s2idleEnabled) {
        queryS2IdleTestArgs(&rt->s2idleTestArmed, &rt->s2idleTestSleepMs, &rt->s2idleTestDelaySec);
        IOLog("[tb376fc-s2idle] armed test=%u sleep_ms=%u delay_s=%u usb=1 psci_off=0 spmi_wr=0\n",
              static_cast<unsigned>(rt->s2idleTestArmed),
              static_cast<unsigned>(rt->s2idleTestSleepMs),
              static_cast<unsigned>(rt->s2idleTestDelaySec));
        if (rt->s2idleTestArmed != 0U) {
            __atomic_store_n(&rt->s2idleTestExited, 0U, __ATOMIC_RELEASE);
            if (kernel_thread_start(s2idleSelftestThreadEntry, rt, &rt->s2idleTestThread) != KERN_SUCCESS) {
                __atomic_store_n(&rt->s2idleTestExited, 1U, __ATOMIC_RELEASE);
                rt->s2idleTestThread = nullptr;
                IOLog("[tb376fc-s2idle] WARN: selftest worker thread start failed\n");
            }
        }
    }
    __atomic_store_n(&tb376fc_rtc_last_probe_rc, TB376FC_RTC_OK, __ATOMIC_RELEASE);
    IOLockUnlock(lifeLk);
    return TB376FC_RTC_OK;
}

void tb376fc_rtc_bl_stop(void) {
    IOLock *lifeLk = ensureSpinFreeLock(&gRtcLifeLock, &gRtcLifeInit);
    IOLock *mgrLk  = ensureSpinFreeLock(&gRtcMgrLock, &gRtcMgrInit);
    if (!lifeLk || !mgrLk) return;

    IOLockLock(lifeLk);
    armdt_platform_clock_register(nullptr, nullptr);

    IOLockLock(mgrLk);
    RtcBlKernelRuntime *rt = __atomic_load_n(&gRtcRuntime, __ATOMIC_ACQUIRE);
    if (!rt) {
        IOLockUnlock(mgrLk);
        IOLockUnlock(lifeLk);
        return;
    }
    __atomic_store_n(&rt->stopping, 1U, __ATOMIC_RELEASE);
    __atomic_store_n(&gRtcRuntime, nullptr, __ATOMIC_RELEASE);
    IOLockUnlock(mgrLk);

    while (__atomic_load_n(&rt->activeCallers, __ATOMIC_ACQUIRE) != 0U) {
        IOSleep(1U);
    }
    destroyRtcBlRuntimeObject(rt);
    IOLockUnlock(lifeLk);
}

int tb376fc_rtc_kernel_get_utc(uint64_t *outSec, uint32_t *outNsec) {
    RtcBlKernelRuntime *rt = acquireRtcBlRuntime();
    if (!rt) return TB376FC_RTC_ERR_DISABLED;
    int rc = TB376FC_RTC_ERR_DISABLED;
    if (rt->rtcService) {
        rc = rt->rtcService->readUtcSafe(outSec, outNsec);
    }
    releaseRtcBlRuntime(rt);
    return rc;
}

int tb376fc_rtc_kernel_set_utc_soft(uint64_t newUtcSec) {
    RtcBlKernelRuntime *rt = acquireRtcBlRuntime();
    if (!rt) return TB376FC_RTC_ERR_DISABLED;
    int rc = TB376FC_RTC_ERR_DISABLED;
    if (rt->rtcService) {
        rc = rt->rtcService->setUtcSoftSafe(newUtcSec);
    }
    releaseRtcBlRuntime(rt);
    return rc;
}

int tb376fc_bl_kernel_set_dbv(uint16_t dbv, int blanked) {
    RtcBlKernelRuntime *rt = acquireRtcBlRuntime();
    if (!rt) return TB376FC_RTC_ERR_DISABLED;
    int rc = TB376FC_RTC_ERR_DISABLED;
    if (rt->bootCfg.backlightEnabled) {
        IOLockLock(rt->ioLock);
        Tb376fcBlDsiHwOps ops{&rt->dsiCtx, kDsiRead32, kDsiWrite32, kDsiStageDmaBuf};
        rc = tb376fc_bl_tx_dual_dsi_dbv(&ops, &rt->s2idle.ramp, dbv, blanked);
        IOLockUnlock(rt->ioLock);
    }
    releaseRtcBlRuntime(rt);
    return rc;
}

int tb376fc_s2idle_kernel_notify_hall(int hallClosed) {
    RtcBlKernelRuntime *rt = acquireRtcBlRuntime();
    if (!rt) return TB376FC_RTC_ERR_DISABLED;
    int rc = TB376FC_RTC_ERR_DISABLED;
    if (rt->bootCfg.s2idleEnabled) {
        if (hallClosed == 0) {
            __atomic_store_n(&rt->s2idleWakeRequested, 1U, __ATOMIC_RELEASE);
        }
        IOLockLock(rt->ioLock);
        Tb376fcS2IdlePolicyOut pol{};
        rc = tb376fc_s2idle_on_hall_lid(&rt->s2idle, hallClosed, monotonicNowMsKernel(), &pol);
        if (rc == TB376FC_RTC_OK && rt->bootCfg.backlightEnabled) {
            Tb376fcBlDsiHwOps ops{&rt->dsiCtx, kDsiRead32, kDsiWrite32, kDsiStageDmaBuf};
            (void)tb376fc_bl_tx_dual_dsi_dbv(&ops, &rt->s2idle.ramp, pol.targetDbv, pol.displayBlanked);
        }
        IOLockUnlock(rt->ioLock);
        if (rc == TB376FC_RTC_OK) {
            tb376fc_a1_s2idle_sync_power_state(
                static_cast<uint32_t>(pol.state),
                hallClosed ? TB376FC_A1_WAKE_REASON_NONE : TB376FC_A1_WAKE_REASON_HALL_COVER);
        }
    }
    releaseRtcBlRuntime(rt);
    return rc;
}

int tb376fc_s2idle_kernel_notify_activity(void) {
    RtcBlKernelRuntime *rt = acquireRtcBlRuntime();
    if (!rt) return TB376FC_RTC_ERR_DISABLED;
    int rc = TB376FC_RTC_ERR_DISABLED;
    if (rt->bootCfg.s2idleEnabled) {
        __atomic_store_n(&rt->s2idleWakeRequested, 1U, __ATOMIC_RELEASE);
        IOLockLock(rt->ioLock);
        Tb376fcS2IdlePolicyOut pol{};
        rc = tb376fc_s2idle_on_user_activity(&rt->s2idle, monotonicNowMsKernel(), &pol);
        if (rc == TB376FC_RTC_OK && rt->bootCfg.backlightEnabled) {
            Tb376fcBlDsiHwOps ops{&rt->dsiCtx, kDsiRead32, kDsiWrite32, kDsiStageDmaBuf};
            (void)tb376fc_bl_tx_dual_dsi_dbv(&ops, &rt->s2idle.ramp, pol.targetDbv, pol.displayBlanked);
        }
        IOLockUnlock(rt->ioLock);
        if (rc == TB376FC_RTC_OK) {
            tb376fc_a1_s2idle_sync_power_state(
                static_cast<uint32_t>(pol.state), TB376FC_A1_WAKE_REASON_HID_INPUT);
        }
    }
    releaseRtcBlRuntime(rt);
    return rc;
}

int tb376fc_s2idle_run_short_cycle(uint32_t sleepMs, Tb376fcS2IdleCycleResult *outRes) {
    RtcBlKernelRuntime *rt = acquireRtcBlRuntime();
    if (!rt) return TB376FC_RTC_ERR_DISABLED;
    if (!rt->bootCfg.s2idleEnabled) {
        releaseRtcBlRuntime(rt);
        return TB376FC_RTC_ERR_DISABLED;
    }

    uint32_t expectedBusy = 0U;
    if (!__atomic_compare_exchange_n(&rt->s2idleCycleBusy, &expectedBusy, 1U, false,
                                     __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        releaseRtcBlRuntime(rt);
        return TB376FC_RTC_ERR_BUSY;
    }
    __atomic_store_n(&rt->s2idleWakeRequested, 0U, __ATOMIC_RELEASE);

    // 1. Capture baseline telemetry across RTC, Backlight, DPU, Keys, Touch
    const uint64_t enterMonoMs = monotonicNowMsKernel();
    uint64_t enterUtcMs = 0ULL;
    int rtcValid = 0;
    if (rt->rtcService) {
        uint64_t uSec = 0ULL;
        uint32_t uNsec = 0U;
        if (rt->rtcService->readUtcSafe(&uSec, &uNsec) == TB376FC_RTC_OK) {
            enterUtcMs = (uSec * 1000ULL) + static_cast<uint64_t>(uNsec / 1000000U);
            rtcValid = 1;
        }
    }
    const uint32_t startKeys = (&tb376fc_keys_hid_reports_sent != nullptr)
        ? __atomic_load_n(&tb376fc_keys_hid_reports_sent, __ATOMIC_RELAXED)
        : 0U;
    const uint32_t startTouch = (&native_touch_seq != nullptr)
        ? __atomic_load_n(&native_touch_seq, __ATOMIC_RELAXED)
        : 0U;
    const uint32_t ufBefore =
        ((&tb376fc_dfps_uflow0 != nullptr) ? __atomic_load_n(&tb376fc_dfps_uflow0, __ATOMIC_RELAXED) : 0U) +
        ((&tb376fc_dfps_uflow1 != nullptr) ? __atomic_load_n(&tb376fc_dfps_uflow1, __ATOMIC_RELAXED) : 0U);
    const int blReady = (&tb376fc_bl_set_panel_power != nullptr &&
                         &tb376fc_bl_ready != nullptr &&
                         __atomic_load_n(&tb376fc_bl_ready, __ATOMIC_ACQUIRE) != 0U) ? 1 : 0;
    const uint32_t blBefore = (&tb376fc_bl_level != nullptr)
        ? __atomic_load_n(&tb376fc_bl_level, __ATOMIC_ACQUIRE)
        : 0U;

    Tb376fcS2IdleCyclePlan plan{};
    (void)tb376fc_s2idle_cycle_plan_init(&plan, sleepMs, enterMonoMs, rtcValid,
                                         enterUtcMs, startKeys, startTouch);

    // 2. Suspend phase: transition coordinator -> DISPLAY_BLANKED -> QUIESCED
    //    (tb376fc_s2idle_current_state=3 immediately parks Stage 2B GPU->OPP1 & CPU->Idle!)
    Tb376fcS2IdlePolicyOut polEnter{};
    Tb376fcS2IdlePolicyOut polQuiesce{};
    IOLockLock(rt->ioLock);
    const int rcEnter = tb376fc_s2idle_on_hall_lid(&rt->s2idle, 1, enterMonoMs, &polEnter);
    const int rcQuiesce = tb376fc_s2idle_step(
        &rt->s2idle, enterMonoMs + static_cast<uint64_t>(rt->s2idle.cfg.quiesceSettleMs) + 1ULL, &polQuiesce);
    IOLockUnlock(rt->ioLock);

    const bool enterOk = (rcEnter == TB376FC_RTC_OK && rcQuiesce == TB376FC_RTC_OK &&
                          polQuiesce.state == TB376FC_S2IDLE_STATE_QUIESCED &&
                          polQuiesce.usbDebugKeepAlive == 1U &&
                          polQuiesce.psciSystemOffAllowed == 0U &&
                          polQuiesce.cxCollapseAllowed == 0U);
    if (enterOk) {
        tb376fc_a1_s2idle_sync_power_state(TB376FC_S2IDLE_STATE_QUIESCED, TB376FC_A1_WAKE_REASON_NONE);
    }

    int blOffRc = 0;
    int blOnRc = 0;
    uint32_t blDuring = blBefore;
    uint32_t blAfter = blBefore;
    bool didBlankPanel = false;
    if (blReady != 0 && blBefore > 0U) {
        blOffRc = tb376fc_bl_set_panel_power(0U);
        didBlankPanel = true;
        IOSleep(20U);
        blDuring = (&tb376fc_bl_level != nullptr)
            ? __atomic_load_n(&tb376fc_bl_level, __ATOMIC_ACQUIRE)
            : 0U;
    }

    // 3. Triple-guarded wait loop (SPMI Power Key | Hall/Activity | RO RTC Alarm | ARM CNTVCT Watchdog)
    uint32_t wakeSrc = TB376FC_S2IDLE_WAKE_NONE;
    uint32_t elapsedMs = 0U;
    while (wakeSrc == TB376FC_S2IDLE_WAKE_NONE) {
        IOSleep(50U);
        Tb376fcS2IdleCycleSample samp{};
        zeroBytes(&samp, sizeof(samp));
        samp.nowMonoMs = monotonicNowMsKernel();
        if (rt->rtcService) {
            uint64_t sSec = 0ULL;
            uint32_t sNsec = 0U;
            if (rt->rtcService->readUtcSafe(&sSec, &sNsec) == TB376FC_RTC_OK) {
                samp.nowUtcMs = (sSec * 1000ULL) + static_cast<uint64_t>(sNsec / 1000000U);
                samp.rtcValid = 1U;
            }
        }
        samp.stopping = (__atomic_load_n(&rt->stopping, __ATOMIC_ACQUIRE) != 0U) ? 1U : 0U;
        samp.activityWake = (__atomic_load_n(&rt->s2idleWakeRequested, __ATOMIC_ACQUIRE) != 0U) ? 1U : 0U;
        samp.keysPressedMask = (&tb376fc_keys_pressed_mask != nullptr)
            ? __atomic_load_n(&tb376fc_keys_pressed_mask, __ATOMIC_RELAXED)
            : 0U;
        samp.keysHidReports = (&tb376fc_keys_hid_reports_sent != nullptr)
            ? __atomic_load_n(&tb376fc_keys_hid_reports_sent, __ATOMIC_RELAXED)
            : 0U;
        samp.touchSeq = (&native_touch_seq != nullptr)
            ? __atomic_load_n(&native_touch_seq, __ATOMIC_RELAXED)
            : 0U;
        wakeSrc = tb376fc_s2idle_cycle_poll(&plan, &samp, &elapsedMs);
    }

    // 4. Unconditional resume phase: restore coordinator ACTIVE + panel backlight
    const uint64_t exitMonoMs = monotonicNowMsKernel();
    Tb376fcS2IdlePolicyOut polWake{};
    IOLockLock(rt->ioLock);
    (void)tb376fc_s2idle_on_hall_lid(&rt->s2idle, 0, exitMonoMs, &polWake);
    const int rcWake = tb376fc_s2idle_on_user_activity(&rt->s2idle, exitMonoMs, &polWake);
    rt->s2idle.state = TB376FC_S2IDLE_STATE_ACTIVE;
    __atomic_store_n(&tb376fc_s2idle_current_state, TB376FC_S2IDLE_STATE_ACTIVE, __ATOMIC_RELEASE);
    IOLockUnlock(rt->ioLock);
    tb376fc_a1_s2idle_sync_power_state(
        TB376FC_S2IDLE_STATE_ACTIVE, tb376fc_a1_map_s2idle_wake_reason(wakeSrc));
    tb376fc_a825_notify_wake();

    if (didBlankPanel) {
        blOnRc = tb376fc_bl_set_panel_power(1U);
        IOSleep(20U);
        blAfter = (&tb376fc_bl_level != nullptr)
            ? __atomic_load_n(&tb376fc_bl_level, __ATOMIC_ACQUIRE)
            : 0U;
    }

    // 5. Post-wake verification & compact Gate 2D telemetry
    uint64_t rtcDeltaMs = 0ULL;
    if (rtcValid != 0 && rt->rtcService) {
        uint64_t eSec = 0ULL;
        uint32_t eNsec = 0U;
        if (rt->rtcService->readUtcSafe(&eSec, &eNsec) == TB376FC_RTC_OK) {
            const uint64_t exitUtcMs = (eSec * 1000ULL) + static_cast<uint64_t>(eNsec / 1000000U);
            if (exitUtcMs >= enterUtcMs) {
                rtcDeltaMs = exitUtcMs - enterUtcMs;
            }
        }
    }
    const uint32_t ufAfter =
        ((&tb376fc_dfps_uflow0 != nullptr) ? __atomic_load_n(&tb376fc_dfps_uflow0, __ATOMIC_RELAXED) : 0U) +
        ((&tb376fc_dfps_uflow1 != nullptr) ? __atomic_load_n(&tb376fc_dfps_uflow1, __ATOMIC_RELAXED) : 0U);
    const uint32_t spmiWr = __atomic_load_n(&tb376fc_rtc_spmi_writes, __ATOMIC_ACQUIRE);

    Tb376fcS2IdleCycleResult res{};
    zeroBytes(&res, sizeof(res));
    res.enterOk = enterOk ? 1U : 0U;
    res.wakeOk = (rcWake == TB376FC_RTC_OK && wakeSrc != TB376FC_S2IDLE_WAKE_NONE) ? 1U : 0U;
    const uint64_t rawDur = (exitMonoMs >= enterMonoMs) ? (exitMonoMs - enterMonoMs) : 0ULL;
    res.durMs = (rawDur > 0xFFFFFFFFULL) ? 0xFFFFFFFFU : static_cast<uint32_t>(rawDur);
    res.wakeSource = wakeSrc;
    res.blBefore = blBefore;
    res.blDuring = blDuring;
    res.blAfter = blAfter;
    res.dpuUfDelta = (ufAfter >= ufBefore) ? (ufAfter - ufBefore) : 0U;
    res.spmiWrites = spmiWr;
    res.usbKeepAlive = polQuiesce.usbDebugKeepAlive;
    res.blOffRc = blOffRc;
    res.blOnRc = blOnRc;
    res.rtcDeltaMs = rtcDeltaMs;
    res.errCode = tb376fc_s2idle_cycle_validate(&res, blReady);

    __atomic_add_fetch(&tb376fc_s2idle_cycles_completed, 1U, __ATOMIC_RELAXED);
    __atomic_store_n(&tb376fc_s2idle_last_dur_ms, res.durMs, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_s2idle_last_wake_src, res.wakeSource, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_s2idle_last_err, res.errCode, __ATOMIC_RELEASE);

    IOLog("[tb376fc-s2idle] enter=%u wake=%u dur_ms=%u src=%s bl=%u->%u->%u rtc_dt=%llu uf_d=%u usb=%u spmi_wr=%u err=%u\n",
          static_cast<unsigned>(res.enterOk),
          static_cast<unsigned>(res.wakeOk),
          static_cast<unsigned>(res.durMs),
          tb376fc_s2idle_wake_src_name(res.wakeSource),
          static_cast<unsigned>(res.blBefore),
          static_cast<unsigned>(res.blDuring),
          static_cast<unsigned>(res.blAfter),
          static_cast<unsigned long long>(res.rtcDeltaMs),
          static_cast<unsigned>(res.dpuUfDelta),
          static_cast<unsigned>(res.usbKeepAlive),
          static_cast<unsigned>(res.spmiWrites),
          static_cast<unsigned>(res.errCode));

    __atomic_store_n(&rt->s2idleCycleBusy, 0U, __ATOMIC_RELEASE);
    releaseRtcBlRuntime(rt);
    if (outRes) {
        copyBytes(outRes, &res, sizeof(res));
    }
    return (res.errCode == 0U) ? TB376FC_RTC_OK : TB376FC_RTC_ERR_IO;
}

} // extern "C"

#endif // !TB376FC_RTC_HOST_TEST
