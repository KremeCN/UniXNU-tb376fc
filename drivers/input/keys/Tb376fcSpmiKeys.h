// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735) SPMI v7.0.2 physical keys
// core and PSCI SMC shutdown/restart dispatch:
// - 100% read-only SPMI Observer MMIO access (core 0x0c400000 RO + obsrvr 0x0c440000 OP_EXT_READL only)
// - Hardware-verified SM8735 PMIC Arbiter v7.0.2 (0x70020000) & v5 fallback:
//     * PMK8550 PON_HLOS (PPID 0x0013 -> APID 0x0003): KPDPWR_N bit 7 (Power), RESIN_N bit 6 (VolDown)
//     * PMXR2230 GPIO6   (PPID 0x018D -> APID 0x0023): PIN_LVL bit 0 active-low (VolUp)
// - Per-key debounce state machine + boot-arg-gated Power+VolDown emergency PSCI SYSTEM_RESET chord
// - HID Consumer Control (0x0C/0x01) descriptor with ONLY Power (0x30), VolUp (0xE9), VolDown (0xEA)
//   CRITICAL 24A446 CONSTRAINT: Consumer Menu (0x0C/0x40) MUST NEVER appear in the HID descriptor
//   (triggers infinite stall in iPadOS 27 backboardd BKButtonHapticsController::applyDefinitions).
#ifndef TB376FC_SPMI_KEYS_H
#define TB376FC_SPMI_KEYS_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// SM8735 SPMI PMIC Arbiter v7.0.2 MMIO regions (running.dts /soc/qcom,spmi@c42d000).
// Only CORE (read-only) and OBSRVR (OP_EXT_READL read-only observer commands) are ever mapped.
// CNFG, CHNLS, and INTR are documented for reference and MUST NEVER be mapped or written.
#define TB376FC_SPMI_CNFG_PHYS_BASE          0x0c42d000ULL
#define TB376FC_SPMI_CNFG_SIZE               0x00004000ULL
#define TB376FC_SPMI_CORE_PHYS_BASE          0x0c400000ULL
#define TB376FC_SPMI_CORE_SIZE               0x00003000ULL
#define TB376FC_SPMI_CHNLS_PHYS_BASE         0x0c500000ULL
#define TB376FC_SPMI_CHNLS_SIZE              0x00400000ULL
#define TB376FC_SPMI_OBSRVR_PHYS_BASE        0x0c440000ULL
#define TB376FC_SPMI_OBSRVR_SIZE             0x00080000ULL
#define TB376FC_SPMI_INTR_PHYS_BASE          0x0c4c0000ULL
#define TB376FC_SPMI_INTR_SIZE               0x00010000ULL

// PMIC Arbiter layout constants (matching verified UEFI SpmiKeypadDxe.c)
#define TB376FC_SPMI_EE                      0U
#define TB376FC_PMIC_ARB_VERSION_OFF         0x0000U
#define TB376FC_PMIC_ARB_V5_MIN              0x20010000U
#define TB376FC_PMIC_ARB_V7_MIN              0x70000000U
#define TB376FC_PMIC_ARB_V7_MAX_EXCL         0x80000000U

#define TB376FC_PMIC_ARB_V5_APID_MAP         0x0900U
#define TB376FC_PMIC_ARB_V5_MAX_APIDS        512U
#define TB376FC_PMIC_ARB_V5_OBS_EE           0x10000U
#define TB376FC_PMIC_ARB_V5_OBS_STRIDE       0x80U

#define TB376FC_PMIC_ARB_V7_APID_MAP         0x2000U
#define TB376FC_PMIC_ARB_V7_MAX_APIDS        1024U
#define TB376FC_PMIC_ARB_V7_OBS_EE           0x8000U
#define TB376FC_PMIC_ARB_V7_OBS_STRIDE       0x20U

// Observer channel register offsets & command encoding
#define TB376FC_PMIC_ARB_CMD                 0x00U
#define TB376FC_PMIC_ARB_STATUS              0x08U
#define TB376FC_PMIC_ARB_RDATA0              0x18U
#define TB376FC_PMIC_ARB_CMD_OP_SHIFT        27U
#define TB376FC_PMIC_ARB_CMD_OP_MASK         0x1fU
#define TB376FC_PMIC_ARB_OP_EXT_READL        1U
#define TB376FC_PMIC_ARB_STATUS_DONE         0x01U
#define TB376FC_PMIC_ARB_STATUS_ERR_MASK     0x0eU  // FAILURE(0x02) | DENIED(0x04) | DROPPED(0x08)
#define TB376FC_SPMI_POLL_MAX_ITER           2000U

// Hardware-verified TB376FC SPMI PPIDs & status bits (running.dts + hardware bringup report)
#define TB376FC_SPMI_PPID_PON                0x0013U  // PMK8550 SID 0, pon_hlos@1300 -> APID 0x0003
#define TB376FC_SPMI_PPID_VOL_UP             0x018dU  // PMXR2230 SID 1, GPIO6 @8D00  -> APID 0x0023
#define TB376FC_SPMI_REG_RT_STS              0x10U

#define TB376FC_PON_RT_STS_KPDPWR_N          0x80U    // bit 7: Power key (active-high in RT_STS)
#define TB376FC_PON_RT_STS_RESIN_N           0x40U    // bit 6: Volume Down (active-high in RT_STS)
#define TB376FC_GPIO_RT_STS_PIN_LVL          0x01U    // bit 0: PMXR2230 GPIO6 (active-low in RT_STS)

// HID Consumer Control (0x0C/0x01) usages & report layout.
// STRICT 24A446 INVARIANT: Usage 0x40 (Consumer Menu) MUST NEVER be declared.
#define TB376FC_KEYS_HID_USAGE_PAGE_CONSUMER    0x0cU
#define TB376FC_KEYS_HID_USAGE_CONSUMER_CONTROL 0x01U
#define TB376FC_KEYS_HID_USAGE_POWER            0x30U
#define TB376FC_KEYS_HID_USAGE_VOL_UP           0xe9U
#define TB376FC_KEYS_HID_USAGE_VOL_DOWN         0xeaU
#define TB376FC_KEYS_HID_FORBIDDEN_USAGE_MENU   0x40U

#define TB376FC_KEYS_HID_REPORT_ID              1U
#define TB376FC_KEYS_HID_REPORT_BYTES           2U
#define TB376FC_KEYS_HID_DESC_BYTES             31U
#define TB376FC_KEYS_HID_DESC_MAX_BYTES         64U

// Button bitmasks (match HID Consumer Control Report ID 1 bit positions 0..2)
#define TB376FC_KEYS_MASK_POWER                 (1U << 0)  // 0x01 -> Consumer Power (0x30)
#define TB376FC_KEYS_BIT_POWER                  TB376FC_KEYS_MASK_POWER
#define TB376FC_KEYS_MASK_VOL_UP                (1U << 1)  // 0x02 -> Consumer Volume Increment (0xE9)
#define TB376FC_KEYS_MASK_VOL_DOWN              (1U << 2)  // 0x04 -> Consumer Volume Decrement (0xEA)
#define TB376FC_KEYS_MASK_ALL                   0x07U
#define TB376FC_KEYS_CHORD_EMERGENCY_REBOOT     (TB376FC_KEYS_MASK_POWER | TB376FC_KEYS_MASK_VOL_DOWN)

// Safe bounds for synthetic key injection (always passes 20ms debounce, never approaches 5000ms reboot chord)
#define TB376FC_KEYS_INJECT_MIN_HOLD_MS         30U
#define TB376FC_KEYS_INJECT_MAX_HOLD_MS         1500U

// Polling, debounce, and emergency reboot chord timing defaults
#define TB376FC_KEYS_POLL_PERIOD_MS             10U
#define TB376FC_KEYS_DEFAULT_DEBOUNCE_MS        20U   // >= DTS 15 ms (0x0f) debounce-interval
#define TB376FC_KEYS_DEFAULT_REBOOT_CHORD_MS    5000U // Hold Power + VolDown >= 5.0 s -> PSCI SYSTEM_RESET

// ARM PSCI 1.0 SMC32 function IDs (verified in UEFI PsciResetDxe.c & running.dts /psci)
#define TB376FC_PSCI_SYSTEM_OFF                 0x84000008ULL
#define TB376FC_PSCI_SYSTEM_RESET               0x84000009ULL

// XNU IOPlatformExpert haltRestart enum constants (IOKit/IOPlatformExpert.h)
#define TB376FC_PE_HALT_CPU                     0U
#define TB376FC_PE_RESTART_CPU                  1U
#define TB376FC_PE_HANG_CPU                     2U
#define TB376FC_PE_UPS_DELAY_HALT_CPU           3U
#define TB376FC_PE_PANIC_RESTART_CPU            4U
#define TB376FC_PE_PANIC_SYNC                   5U
#define TB376FC_PE_PANIC_RESTART_NO_CALLOUTS    9U

// Error / status codes
#define TB376FC_KEYS_OK                         0
#define TB376FC_KEYS_ERR_PARAM                  (-1)
#define TB376FC_KEYS_ERR_READONLY_VIOLATION     (-2)
#define TB376FC_KEYS_ERR_BAD_VERSION            (-3)
#define TB376FC_KEYS_ERR_MISSING_APID           (-4)
#define TB376FC_KEYS_ERR_TIMEOUT                (-5)
#define TB376FC_KEYS_ERR_SPMI_IO                (-6)
#define TB376FC_KEYS_ERR_OVERFLOW               (-7)
#define TB376FC_KEYS_ERR_FORBIDDEN_HID_USAGE    (-8)
#define TB376FC_KEYS_ERR_BAD_HID_DESC           (-9)
#define TB376FC_KEYS_ERR_NOT_READY              (-10)

// Read-only SPMI MMIO abstraction: intentionally omits any core/config/channel/PMIC write hook.
// Only Observer CMD (strictly OP_EXT_READL) writes are structurally representable.
struct Tb376fcSpmiMmioOps {
    void *ctx;
    int (*coreRead32)(void *ctx, uint32_t offset, uint32_t *outVal);
    int (*obsrvrRead32)(void *ctx, uint32_t offset, uint32_t *outVal);
    int (*obsrvrWriteCmd32)(void *ctx, uint32_t offset, uint32_t cmdVal);
    void (*barrier)(void *ctx);
};

struct Tb376fcSpmiArbiter {
    uint32_t hwVersion;
    uint32_t apidMapOff;
    uint32_t maxApids;
    uint32_t obsEeStride;
    uint32_t obsStride;
    int32_t ponApid;
    int32_t volUpApid;
    uint8_t valid;
    uint8_t volUpReadable;
    uint8_t lastPonRtSts;
    uint8_t lastVolUpRtSts;
    uint32_t pollMaxIter;
    uint32_t readSuccessCount;
    uint32_t readErrorCount;
    uint32_t timeoutCount;
    uint32_t readonlyViolationCount;
};

struct Tb376fcKeysDebounceConfig {
    uint32_t debounceMs;
    uint32_t rebootChordHoldMs;
    uint8_t rebootChordEnabled;
};

struct Tb376fcKeysStateMachine {
    struct Tb376fcKeysDebounceConfig cfg;
    uint8_t stableMask;
    uint8_t emittedMask;
    uint8_t chordTriggered;
    uint8_t reserved;
    uint32_t pendingMs[3];
    uint32_t chordHoldMs;
    uint32_t reportsGenerated;
    uint32_t consecutiveErrors;
};

struct Tb376fcKeysTickEvent {
    uint8_t emitHidReport;
    uint8_t hidReportMask;
    uint8_t pressedEdges;
    uint8_t releasedEdges;
    uint8_t triggerEmergencyReboot;
    uint8_t reserved[3];
};

struct Tb376fcKeysProbeResult {
    int status;
    uint32_t hwVersion;
    int32_t ponApid;
    int32_t volUpApid;
    uint8_t volUpReadable;
    uint8_t ponRtSts;
    uint8_t volUpRtSts;
    uint8_t pressedMask;
    uint32_t readonlyViolationCount;
};

struct Tb376fcPsciOps {
    void *ctx;
    uint64_t (*smc)(void *ctx, uint64_t fnId, uint64_t a1, uint64_t a2, uint64_t a3);
};

static inline struct Tb376fcKeysDebounceConfig tb376fcKeysDefaultDebounceConfig(void) {
    struct Tb376fcKeysDebounceConfig cfg;
    cfg.debounceMs = TB376FC_KEYS_DEFAULT_DEBOUNCE_MS;
    cfg.rebootChordHoldMs = TB376FC_KEYS_DEFAULT_REBOOT_CHORD_MS;
    cfg.rebootChordEnabled = 0U;  // Explicitly gated by boot-arg tb376fc-keys-reboot-chord=1
    return cfg;
}

static inline int tb376fcSpmiConfigureLayout(
    uint32_t hwVersion,
    struct Tb376fcSpmiArbiter *arb) {
    if (!arb) {
        return TB376FC_KEYS_ERR_PARAM;
    }
    arb->hwVersion = hwVersion;
    arb->apidMapOff = 0U;
    arb->maxApids = 0U;
    arb->obsEeStride = 0U;
    arb->obsStride = 0U;
    arb->valid = 0U;

    if (hwVersion >= TB376FC_PMIC_ARB_V7_MIN && hwVersion < TB376FC_PMIC_ARB_V7_MAX_EXCL) {
        arb->apidMapOff = TB376FC_PMIC_ARB_V7_APID_MAP;
        arb->maxApids = TB376FC_PMIC_ARB_V7_MAX_APIDS;
        arb->obsEeStride = TB376FC_PMIC_ARB_V7_OBS_EE;
        arb->obsStride = TB376FC_PMIC_ARB_V7_OBS_STRIDE;
        arb->valid = 1U;
        return TB376FC_KEYS_OK;
    }
    if (hwVersion >= TB376FC_PMIC_ARB_V5_MIN && hwVersion < TB376FC_PMIC_ARB_V7_MIN) {
        arb->apidMapOff = TB376FC_PMIC_ARB_V5_APID_MAP;
        arb->maxApids = TB376FC_PMIC_ARB_V5_MAX_APIDS;
        arb->obsEeStride = TB376FC_PMIC_ARB_V5_OBS_EE;
        arb->obsStride = TB376FC_PMIC_ARB_V5_OBS_STRIDE;
        arb->valid = 1U;
        return TB376FC_KEYS_OK;
    }
    return TB376FC_KEYS_ERR_BAD_VERSION;
}

static inline int tb376fcSpmiFindApidByPpid(
    const struct Tb376fcSpmiMmioOps *ops,
    const struct Tb376fcSpmiArbiter *arb,
    uint16_t targetPpid,
    int32_t *outApid) {
    if (!ops || !ops->coreRead32 || !arb || !outApid) {
        return TB376FC_KEYS_ERR_PARAM;
    }
    *outApid = -1;
    if (!arb->valid) {
        return TB376FC_KEYS_ERR_NOT_READY;
    }
    for (uint32_t apid = 0U; apid < arb->maxApids; ++apid) {
        const uint64_t off = (uint64_t)arb->apidMapOff + (4ULL * (uint64_t)apid);
        if (off + 4ULL > TB376FC_SPMI_CORE_SIZE) {
            break;
        }
        uint32_t regVal = 0U;
        if (ops->coreRead32(ops->ctx, (uint32_t)off, &regVal) != 0) {
            return TB376FC_KEYS_ERR_SPMI_IO;
        }
        if (regVal == 0U) {
            continue;
        }
        const uint16_t ppid = (uint16_t)((regVal >> 8) & 0x0fffU);
        if (ppid == targetPpid) {
            *outApid = (int32_t)apid;
            return TB376FC_KEYS_OK;
        }
    }
    return TB376FC_KEYS_ERR_MISSING_APID;
}

static inline uint32_t tb376fcSpmiBuildObserverReadCmd(uint8_t regOff) {
    // OP_EXT_READL (1) | (RegOff << 4) | (ByteCount - 1 = 0)
    return ((uint32_t)TB376FC_PMIC_ARB_OP_EXT_READL << TB376FC_PMIC_ARB_CMD_OP_SHIFT) |
           (((uint32_t)regOff & 0xffU) << 4);
}

static inline int tb376fcSpmiValidateObserverReadCmd(uint32_t cmdVal) {
    const uint32_t opcode = (cmdVal >> TB376FC_PMIC_ARB_CMD_OP_SHIFT) & TB376FC_PMIC_ARB_CMD_OP_MASK;
    if (opcode != TB376FC_PMIC_ARB_OP_EXT_READL) {
        return TB376FC_KEYS_ERR_READONLY_VIOLATION;
    }
    // Single-byte read only (byte count field bits [3:0] == 0) and reserved bits [26:12] == 0.
    if ((cmdVal & 0x07fff00fU) != 0U) {
        return TB376FC_KEYS_ERR_READONLY_VIOLATION;
    }
    return TB376FC_KEYS_OK;
}

static inline int tb376fcSpmiObserverReadByte(
    const struct Tb376fcSpmiMmioOps *ops,
    struct Tb376fcSpmiArbiter *arb,
    uint32_t apid,
    uint8_t regOff,
    uint8_t *outByte) {
    if (!ops || !ops->obsrvrRead32 || !ops->obsrvrWriteCmd32 || !arb || !outByte) {
        return TB376FC_KEYS_ERR_PARAM;
    }
    *outByte = 0U;
    if (!arb->valid || arb->obsStride < 0x20U || apid >= arb->maxApids) {
        return TB376FC_KEYS_ERR_PARAM;
    }

    const uint64_t chOff = ((uint64_t)arb->obsEeStride * (uint64_t)TB376FC_SPMI_EE) +
                           ((uint64_t)arb->obsStride * (uint64_t)apid);
    if (chOff + 0x20ULL > TB376FC_SPMI_OBSRVR_SIZE || (chOff & 3ULL) != 0ULL) {
        return TB376FC_KEYS_ERR_PARAM;
    }

    const uint32_t cmd = tb376fcSpmiBuildObserverReadCmd(regOff);
    if (tb376fcSpmiValidateObserverReadCmd(cmd) != TB376FC_KEYS_OK) {
        arb->readonlyViolationCount++;
        return TB376FC_KEYS_ERR_READONLY_VIOLATION;
    }

    const uint32_t cmdOff = (uint32_t)(chOff + TB376FC_PMIC_ARB_CMD);
    const uint32_t stsOff = (uint32_t)(chOff + TB376FC_PMIC_ARB_STATUS);
    const uint32_t rdataOff = (uint32_t)(chOff + TB376FC_PMIC_ARB_RDATA0);

    if (ops->obsrvrWriteCmd32(ops->ctx, cmdOff, cmd) != 0) {
        arb->readErrorCount++;
        return TB376FC_KEYS_ERR_SPMI_IO;
    }
    if (ops->barrier) {
        ops->barrier(ops->ctx);
    }

    const uint32_t maxIter = arb->pollMaxIter ? arb->pollMaxIter : TB376FC_SPMI_POLL_MAX_ITER;
    uint32_t statusReg = 0U;
    for (uint32_t iter = 0U; iter < maxIter; ++iter) {
        if (ops->obsrvrRead32(ops->ctx, stsOff, &statusReg) != 0) {
            arb->readErrorCount++;
            return TB376FC_KEYS_ERR_SPMI_IO;
        }
        if (statusReg != 0U) {
            break;
        }
    }

    if (statusReg == 0U) {
        arb->timeoutCount++;
        arb->readErrorCount++;
        return TB376FC_KEYS_ERR_TIMEOUT;
    }
    if ((statusReg & TB376FC_PMIC_ARB_STATUS_DONE) == 0U ||
        (statusReg & TB376FC_PMIC_ARB_STATUS_ERR_MASK) != 0U) {
        arb->readErrorCount++;
        return TB376FC_KEYS_ERR_SPMI_IO;
    }

    uint32_t rdata = 0U;
    if (ops->obsrvrRead32(ops->ctx, rdataOff, &rdata) != 0) {
        arb->readErrorCount++;
        return TB376FC_KEYS_ERR_SPMI_IO;
    }
    *outByte = (uint8_t)(rdata & 0xffU);
    arb->readSuccessCount++;
    return TB376FC_KEYS_OK;
}

static inline uint8_t tb376fcSpmiDecodePressedMask(
    uint8_t ponSts,
    int hasVolUp,
    uint8_t volUpSts) {
    uint8_t mask = 0U;
    if ((ponSts & TB376FC_PON_RT_STS_KPDPWR_N) != 0U) {
        mask |= TB376FC_KEYS_MASK_POWER;
    }
    if ((ponSts & TB376FC_PON_RT_STS_RESIN_N) != 0U) {
        mask |= TB376FC_KEYS_MASK_VOL_DOWN;
    }
    // PMXR2230 GPIO6 is active-low (pull-up idle = 0x01, pressed = 0x00).
    // Only decode when VolUp APID was verified readable so missing/error never fabricates VolUp.
    if (hasVolUp && ((volUpSts & TB376FC_GPIO_RT_STS_PIN_LVL) == 0U)) {
        mask |= TB376FC_KEYS_MASK_VOL_UP;
    }
    return mask;
}

static inline int tb376fcSpmiKeysInitArbiter(
    const struct Tb376fcSpmiMmioOps *ops,
    int requireVolUp,
    struct Tb376fcSpmiArbiter *arb,
    uint8_t *outInitialMask) {
    if (!ops || !ops->coreRead32 || !ops->obsrvrRead32 || !ops->obsrvrWriteCmd32 || !arb) {
        return TB376FC_KEYS_ERR_PARAM;
    }
    for (size_t i = 0; i < sizeof(*arb); ++i) {
        ((uint8_t *)arb)[i] = 0U;
    }
    arb->ponApid = -1;
    arb->volUpApid = -1;
    arb->pollMaxIter = TB376FC_SPMI_POLL_MAX_ITER;
    if (outInitialMask) {
        *outInitialMask = 0U;
    }

    uint32_t hwVer = 0U;
    if (ops->coreRead32(ops->ctx, TB376FC_PMIC_ARB_VERSION_OFF, &hwVer) != 0) {
        return TB376FC_KEYS_ERR_SPMI_IO;
    }
    int rc = tb376fcSpmiConfigureLayout(hwVer, arb);
    if (rc != TB376FC_KEYS_OK) {
        return rc;
    }

    rc = tb376fcSpmiFindApidByPpid(ops, arb, TB376FC_SPMI_PPID_PON, &arb->ponApid);
    if (rc != TB376FC_KEYS_OK || arb->ponApid < 0) {
        arb->valid = 0U;
        return (rc == TB376FC_KEYS_OK) ? TB376FC_KEYS_ERR_MISSING_APID : rc;
    }

    const int vupFindRc = tb376fcSpmiFindApidByPpid(ops, arb, TB376FC_SPMI_PPID_VOL_UP, &arb->volUpApid);
    if (vupFindRc == TB376FC_KEYS_ERR_SPMI_IO) {
        arb->valid = 0U;
        return TB376FC_KEYS_ERR_SPMI_IO;
    }
    if (requireVolUp && (vupFindRc != TB376FC_KEYS_OK || arb->volUpApid < 0)) {
        arb->valid = 0U;
        return TB376FC_KEYS_ERR_MISSING_APID;
    }

    uint8_t initPon = 0U;
    rc = tb376fcSpmiObserverReadByte(ops, arb, (uint32_t)arb->ponApid, TB376FC_SPMI_REG_RT_STS, &initPon);
    if (rc != TB376FC_KEYS_OK) {
        arb->valid = 0U;
        return rc;
    }
    arb->lastPonRtSts = initPon;

    uint8_t initVolUp = TB376FC_GPIO_RT_STS_PIN_LVL;  // Safe idle default when absent
    if (arb->volUpApid >= 0) {
        const int vupReadRc = tb376fcSpmiObserverReadByte(
            ops, arb, (uint32_t)arb->volUpApid, TB376FC_SPMI_REG_RT_STS, &initVolUp);
        if (vupReadRc == TB376FC_KEYS_OK) {
            arb->volUpReadable = 1U;
            arb->lastVolUpRtSts = initVolUp;
        } else if (requireVolUp) {
            arb->valid = 0U;
            return vupReadRc;
        }
    }

    if (outInitialMask) {
        *outInitialMask = tb376fcSpmiDecodePressedMask(
            arb->lastPonRtSts, arb->volUpReadable ? 1 : 0, arb->lastVolUpRtSts);
    }
    return TB376FC_KEYS_OK;
}

static inline int tb376fcSpmiKeysSampleRaw(
    const struct Tb376fcSpmiMmioOps *ops,
    struct Tb376fcSpmiArbiter *arb,
    uint8_t *outPonSts,
    uint8_t *outVolUpSts,
    uint8_t *outPressedMask) {
    if (!ops || !arb) {
        return TB376FC_KEYS_ERR_PARAM;
    }
    if (!arb->valid || arb->ponApid < 0) {
        return TB376FC_KEYS_ERR_NOT_READY;
    }

    uint8_t ponVal = 0U;
    int rc = tb376fcSpmiObserverReadByte(ops, arb, (uint32_t)arb->ponApid, TB376FC_SPMI_REG_RT_STS, &ponVal);
    if (rc != TB376FC_KEYS_OK) {
        return rc;  // Fail-closed: leave caller outputs untouched
    }

    uint8_t volVal = TB376FC_GPIO_RT_STS_PIN_LVL;
    if (arb->volUpApid >= 0 && arb->volUpReadable) {
        rc = tb376fcSpmiObserverReadByte(ops, arb, (uint32_t)arb->volUpApid, TB376FC_SPMI_REG_RT_STS, &volVal);
        if (rc != TB376FC_KEYS_OK) {
            return rc;  // Fail-closed: do not emit partial state or fake active-low VolUp press
        }
        arb->lastVolUpRtSts = volVal;
    }

    arb->lastPonRtSts = ponVal;
    const uint8_t mask = tb376fcSpmiDecodePressedMask(
        ponVal, (arb->volUpApid >= 0 && arb->volUpReadable) ? 1 : 0, volVal);

    if (outPonSts) {
        *outPonSts = ponVal;
    }
    if (outVolUpSts) {
        *outVolUpSts = volVal;
    }
    if (outPressedMask) {
        *outPressedMask = mask;
    }
    return TB376FC_KEYS_OK;
}

static inline int tb376fcSpmiKeysRunProbe(
    const struct Tb376fcSpmiMmioOps *ops,
    int requireVolUp,
    struct Tb376fcKeysProbeResult *out) {
    if (!ops || !out) {
        return TB376FC_KEYS_ERR_PARAM;
    }
    for (size_t i = 0; i < sizeof(*out); ++i) {
        ((uint8_t *)out)[i] = 0U;
    }
    out->ponApid = -1;
    out->volUpApid = -1;

    struct Tb376fcSpmiArbiter arb;
    for (size_t i = 0; i < sizeof(arb); ++i) {
        ((uint8_t *)&arb)[i] = 0U;
    }
    arb.ponApid = -1;
    arb.volUpApid = -1;
    uint8_t mask = 0U;
    const int rc = tb376fcSpmiKeysInitArbiter(ops, requireVolUp, &arb, &mask);
    out->status = rc;
    out->hwVersion = arb.hwVersion;
    out->ponApid = arb.ponApid;
    out->volUpApid = arb.volUpApid;
    out->volUpReadable = arb.volUpReadable;
    out->ponRtSts = arb.lastPonRtSts;
    out->volUpRtSts = arb.lastVolUpRtSts;
    out->pressedMask = (rc == TB376FC_KEYS_OK) ? mask : 0U;
    out->readonlyViolationCount = arb.readonlyViolationCount;
    return rc;
}

// Per-key debounce state machine + boot-arg-gated emergency reboot chord detector.
static inline int tb376fcKeysStateInit(
    struct Tb376fcKeysStateMachine *sm,
    uint8_t initialPressedMask,
    const struct Tb376fcKeysDebounceConfig *cfg) {
    if (!sm) {
        return TB376FC_KEYS_ERR_PARAM;
    }
    for (size_t i = 0; i < sizeof(*sm); ++i) {
        ((uint8_t *)sm)[i] = 0U;
    }
    sm->cfg = cfg ? *cfg : tb376fcKeysDefaultDebounceConfig();
    if (sm->cfg.rebootChordHoldMs == 0U) {
        sm->cfg.rebootChordHoldMs = TB376FC_KEYS_DEFAULT_REBOOT_CHORD_MS;
    }
    sm->stableMask = (uint8_t)(initialPressedMask & TB376FC_KEYS_MASK_ALL);
    sm->emittedMask = sm->stableMask;
    return TB376FC_KEYS_OK;
}

static inline void tb376fcKeysStateOnReadError(struct Tb376fcKeysStateMachine *sm) {
    if (!sm) {
        return;
    }
    // Fail-closed: clear pending debounce transitions and emergency chord timer so a
    // bus hang or transient error can never fabricate a key transition or reboot chord.
    sm->pendingMs[0] = 0U;
    sm->pendingMs[1] = 0U;
    sm->pendingMs[2] = 0U;
    sm->chordHoldMs = 0U;
    if (sm->consecutiveErrors < 0xffffffffU) {
        sm->consecutiveErrors++;
    }
}

static inline int tb376fcKeysStateUpdate(
    struct Tb376fcKeysStateMachine *sm,
    uint8_t rawMask,
    uint32_t dtMs,
    struct Tb376fcKeysTickEvent *outEvent) {
    if (!sm || !outEvent) {
        return TB376FC_KEYS_ERR_PARAM;
    }
    for (size_t i = 0; i < sizeof(*outEvent); ++i) {
        ((uint8_t *)outEvent)[i] = 0U;
    }

    const uint8_t maskedRaw = (uint8_t)(rawMask & TB376FC_KEYS_MASK_ALL);
    sm->consecutiveErrors = 0U;

    for (uint32_t k = 0U; k < 3U; ++k) {
        const uint8_t bit = (uint8_t)(1U << k);
        if ((maskedRaw & bit) == (sm->stableMask & bit)) {
            sm->pendingMs[k] = 0U;
        } else {
            const uint32_t nextMs = (sm->pendingMs[k] <= 0xffffffffU - dtMs)
                                        ? (sm->pendingMs[k] + dtMs)
                                        : 0xffffffffU;
            if (nextMs >= sm->cfg.debounceMs) {
                sm->stableMask ^= bit;
                sm->pendingMs[k] = 0U;
            } else {
                sm->pendingMs[k] = nextMs;
            }
        }
    }

    if (sm->stableMask != sm->emittedMask) {
        outEvent->emitHidReport = 1U;
        outEvent->hidReportMask = sm->stableMask;
        outEvent->pressedEdges = (uint8_t)(sm->stableMask & (uint8_t)(~sm->emittedMask));
        outEvent->releasedEdges = (uint8_t)(sm->emittedMask & (uint8_t)(~sm->stableMask));
        sm->emittedMask = sm->stableMask;
        sm->reportsGenerated++;
    }

    if (sm->cfg.rebootChordEnabled && sm->stableMask == TB376FC_KEYS_CHORD_EMERGENCY_REBOOT) {
        const uint32_t nextChord = (sm->chordHoldMs <= 0xffffffffU - dtMs)
                                       ? (sm->chordHoldMs + dtMs)
                                       : 0xffffffffU;
        sm->chordHoldMs = nextChord;
        if (!sm->chordTriggered && sm->chordHoldMs >= sm->cfg.rebootChordHoldMs) {
            sm->chordTriggered = 1U;
            outEvent->triggerEmergencyReboot = 1U;
        }
    } else {
        sm->chordHoldMs = 0U;
        sm->chordTriggered = 0U;
    }

    return TB376FC_KEYS_OK;
}

// Standalone HID Consumer Control (0x0C/0x01) Report Descriptor.
// Strictly declares ONLY Power (0x30), Volume Increment (0xE9), Volume Decrement (0xEA).
// Consumer Menu (0x0C/0x40) is strictly ABSENT (24A446 backboardd BKButtonHapticsController safety).
static inline int tb376fcKeysBuildHidReportDescriptor(
    uint8_t *buf,
    size_t bufCap,
    size_t *outLen) {
    if (!buf || !outLen) {
        return TB376FC_KEYS_ERR_PARAM;
    }
    static const uint8_t kDesc[TB376FC_KEYS_HID_DESC_BYTES] = {
        0x05U, TB376FC_KEYS_HID_USAGE_PAGE_CONSUMER,    // Usage Page (Consumer = 0x0C)
        0x09U, TB376FC_KEYS_HID_USAGE_CONSUMER_CONTROL, // Usage (Consumer Control = 0x01)
        0xa1U, 0x01U,                                   // Collection (Application)
        0x85U, TB376FC_KEYS_HID_REPORT_ID,              //   Report ID (1)
        0x15U, 0x00U,                                   //   Logical Minimum (0)
        0x25U, 0x01U,                                   //   Logical Maximum (1)
        0x75U, 0x01U,                                   //   Report Size (1)
        0x95U, 0x03U,                                   //   Report Count (3)
        0x09U, TB376FC_KEYS_HID_USAGE_POWER,            //   Usage (Power = 0x30)            [bit 0]
        0x09U, TB376FC_KEYS_HID_USAGE_VOL_UP,           //   Usage (Volume Increment = 0xE9) [bit 1]
        0x09U, TB376FC_KEYS_HID_USAGE_VOL_DOWN,         //   Usage (Volume Decrement = 0xEA) [bit 2]
        0x81U, 0x02U,                                   //   Input (Data, Var, Abs)
        0x75U, 0x05U,                                   //   Report Size (5)
        0x95U, 0x01U,                                   //   Report Count (1)
        0x81U, 0x03U,                                   //   Input (Const, Var, Abs)         [bits 3..7 pad]
        0xc0U                                           // End Collection
    };
    if (bufCap < sizeof(kDesc)) {
        return TB376FC_KEYS_ERR_OVERFLOW;
    }
    for (size_t i = 0; i < sizeof(kDesc); ++i) {
        buf[i] = kDesc[i];
    }
    *outLen = sizeof(kDesc);
    return TB376FC_KEYS_OK;
}

// Strict USB HID 1.11 short-item parser and 24A446 safety validator:
// - Verifies balanced Application Collection under Usage Page 0x0C / Usage 0x01
// - Verifies Power (0x30), Volume Increment (0xE9), Volume Decrement (0xEA) are present
// - Verifies bit count aligns to 8 bits (1 byte payload after Report ID)
// - STRICTLY REJECTS Consumer Menu (0x0C/0x40) anywhere (usage, usage min/max range, or 32-bit extended)
static inline int tb376fcKeysValidateHidReportDescriptor(
    const uint8_t *desc,
    size_t len) {
    if (!desc || len == 0U) {
        return TB376FC_KEYS_ERR_PARAM;
    }

    uint32_t usagePage = 0U;
    uint32_t reportSize = 0U;
    uint32_t reportCount = 0U;
    uint32_t reportId = 0U;
    uint32_t totalInputBits = 0U;
    uint32_t collectionDepth = 0U;
    int sawConsumerApp = 0;
    int sawPower = 0;
    int sawVolUp = 0;
    int sawVolDown = 0;

    uint32_t localUsageMin = 0U;
    int hasLocalUsageMin = 0;
    uint32_t localUsageMax = 0U;
    int hasLocalUsageMax = 0;
    uint32_t localUsages[16];
    uint32_t localUsageCount = 0U;

    size_t pos = 0U;
    while (pos < len) {
        const uint8_t prefix = desc[pos++];
        if (prefix == 0xfeU) {
            return TB376FC_KEYS_ERR_BAD_HID_DESC;  // Long items not permitted
        }
        const uint8_t sizeCode = (uint8_t)(prefix & 0x03U);
        const uint8_t itemType = (uint8_t)((prefix >> 2) & 0x03U);
        const uint8_t itemTag = (uint8_t)((prefix >> 4) & 0x0fU);
        const size_t dataLen = (sizeCode == 3U) ? 4U : (size_t)sizeCode;
        if (pos + dataLen > len) {
            return TB376FC_KEYS_ERR_BAD_HID_DESC;
        }

        uint32_t uval = 0U;
        for (size_t b = 0U; b < dataLen; ++b) {
            uval |= ((uint32_t)desc[pos + b]) << (8U * b);
        }
        pos += dataLen;

        if (itemType == 1U) {  // Global
            if (itemTag == 0U) {
                usagePage = uval;
            } else if (itemTag == 7U) {
                reportSize = uval;
            } else if (itemTag == 8U) {
                reportId = uval;
            } else if (itemTag == 9U) {
                reportCount = uval;
            }
        } else if (itemType == 2U) {  // Local
            const uint32_t effectivePage = (dataLen == 4U) ? (uval >> 16) : usagePage;
            const uint32_t effectiveUsage = (dataLen == 4U) ? (uval & 0xffffU) : uval;

            if (itemTag == 0U) {  // Usage
                if (effectivePage == TB376FC_KEYS_HID_USAGE_PAGE_CONSUMER &&
                    effectiveUsage == TB376FC_KEYS_HID_FORBIDDEN_USAGE_MENU) {
                    return TB376FC_KEYS_ERR_FORBIDDEN_HID_USAGE;
                }
                if (localUsageCount < 16U) {
                    localUsages[localUsageCount++] = (effectivePage << 16) | effectiveUsage;
                }
            } else if (itemTag == 1U) {  // Usage Minimum
                localUsageMin = (effectivePage << 16) | effectiveUsage;
                hasLocalUsageMin = 1;
            } else if (itemTag == 2U) {  // Usage Maximum
                localUsageMax = (effectivePage << 16) | effectiveUsage;
                hasLocalUsageMax = 1;
            }
        } else if (itemType == 0U) {  // Main
            if (hasLocalUsageMin && hasLocalUsageMax) {
                const uint32_t minPage = localUsageMin >> 16;
                const uint32_t maxPage = localUsageMax >> 16;
                const uint32_t minU = localUsageMin & 0xffffU;
                const uint32_t maxU = localUsageMax & 0xffffU;
                if (minPage == TB376FC_KEYS_HID_USAGE_PAGE_CONSUMER &&
                    maxPage == TB376FC_KEYS_HID_USAGE_PAGE_CONSUMER &&
                    minU <= TB376FC_KEYS_HID_FORBIDDEN_USAGE_MENU &&
                    maxU >= TB376FC_KEYS_HID_FORBIDDEN_USAGE_MENU) {
                    return TB376FC_KEYS_ERR_FORBIDDEN_HID_USAGE;
                }
            }

            if (itemTag == 10U) {  // Collection
                if (collectionDepth >= 32U) {
                    return TB376FC_KEYS_ERR_BAD_HID_DESC;
                }
                if (uval == 1U && collectionDepth == 0U && localUsageCount > 0U) {
                    const uint32_t colPage = localUsages[0] >> 16;
                    const uint32_t colUsage = localUsages[0] & 0xffffU;
                    if (colPage == TB376FC_KEYS_HID_USAGE_PAGE_CONSUMER &&
                        colUsage == TB376FC_KEYS_HID_USAGE_CONSUMER_CONTROL) {
                        sawConsumerApp = 1;
                    }
                }
                collectionDepth++;
            } else if (itemTag == 12U) {  // End Collection
                if (collectionDepth == 0U) {
                    return TB376FC_KEYS_ERR_BAD_HID_DESC;
                }
                collectionDepth--;
            } else if (itemTag == 8U) {  // Input
                const int isConst = (uval & 0x01U) != 0U;
                totalInputBits += reportSize * reportCount;
                if (!isConst) {
                    for (uint32_t i = 0U; i < localUsageCount; ++i) {
                        const uint32_t p = localUsages[i] >> 16;
                        const uint32_t u = localUsages[i] & 0xffffU;
                        if (p == TB376FC_KEYS_HID_USAGE_PAGE_CONSUMER) {
                            if (u == TB376FC_KEYS_HID_FORBIDDEN_USAGE_MENU) {
                                return TB376FC_KEYS_ERR_FORBIDDEN_HID_USAGE;
                            }
                            if (u == TB376FC_KEYS_HID_USAGE_POWER) {
                                sawPower = 1;
                            } else if (u == TB376FC_KEYS_HID_USAGE_VOL_UP) {
                                sawVolUp = 1;
                            } else if (u == TB376FC_KEYS_HID_USAGE_VOL_DOWN) {
                                sawVolDown = 1;
                            } else {
                                return TB376FC_KEYS_ERR_BAD_HID_DESC;
                            }
                        }
                    }
                }
            }
            // Main items clear all local items per USB HID 1.11 section 6.2.2.8.
            localUsageCount = 0U;
            hasLocalUsageMin = 0;
            hasLocalUsageMax = 0;
        }
    }

    if (collectionDepth != 0 || !sawConsumerApp || reportId != TB376FC_KEYS_HID_REPORT_ID ||
        !sawPower || !sawVolUp || !sawVolDown || totalInputBits != 8U) {
        return TB376FC_KEYS_ERR_BAD_HID_DESC;
    }
    return TB376FC_KEYS_OK;
}

static inline int tb376fcKeysBuildHidInputReport(
    uint8_t pressedMask,
    uint8_t *buf,
    size_t bufCap,
    size_t *outLen) {
    if (!buf || !outLen) {
        return TB376FC_KEYS_ERR_PARAM;
    }
    if (bufCap < TB376FC_KEYS_HID_REPORT_BYTES) {
        return TB376FC_KEYS_ERR_OVERFLOW;
    }
    buf[0] = TB376FC_KEYS_HID_REPORT_ID;
    buf[1] = (uint8_t)(pressedMask & TB376FC_KEYS_MASK_ALL);
    *outLen = TB376FC_KEYS_HID_REPORT_BYTES;
    return TB376FC_KEYS_OK;
}

// PSCI SMC shutdown/restart policy mapping (matching UEFI PsciResetDxe.c and XNU IOPlatformExpert.h)
static inline int tb376fcPsciActionForPeType(unsigned int peType, uint64_t *outFnId) {
    if (!outFnId) {
        return 0;
    }
    *outFnId = 0ULL;
    switch (peType) {
        case TB376FC_PE_HALT_CPU:
        case TB376FC_PE_UPS_DELAY_HALT_CPU:
            *outFnId = TB376FC_PSCI_SYSTEM_OFF;
            return 1;
        case TB376FC_PE_RESTART_CPU:
        case TB376FC_PE_PANIC_RESTART_CPU:
        case TB376FC_PE_PANIC_RESTART_NO_CALLOUTS:
            *outFnId = TB376FC_PSCI_SYSTEM_RESET;
            return 1;
        default:
            return 0;
    }
}

static inline int tb376fcPsciHandleHaltRestart(
    const struct Tb376fcPsciOps *ops,
    unsigned int peType) {
    uint64_t fnId = 0ULL;
    if (!tb376fcPsciActionForPeType(peType, &fnId)) {
        // Non-terminal platform callouts (e.g. kPEPanicSync / kPEPanicBegin / kPEPanicEnd)
        return 0;
    }
    if (!ops || !ops->smc) {
        return -1;
    }
    (void)ops->smc(ops->ctx, fnId, 0ULL, 0ULL, 0ULL);
    return 0;
}

// Exported read-only 31-byte HID Consumer Control report descriptor (defined in Tb376fcSpmiKeys.cpp;
// strictly declares Power 0x30, VolUp 0xE9, VolDown 0xEA and NEVER Consumer Menu 0x40).
extern const uint8_t tb376fc_keys_hid_report_descriptor[TB376FC_KEYS_HID_DESC_BYTES];

// Telemetry globals defined in Tb376fcSpmiKeys.cpp
extern volatile int tb376fc_keys_probe_status;
extern volatile uint32_t tb376fc_keys_hw_version;
extern volatile int32_t tb376fc_keys_pon_apid;
extern volatile int32_t tb376fc_keys_volup_apid;
extern volatile uint32_t tb376fc_keys_volup_readable;
extern volatile uint32_t tb376fc_keys_last_pon_sts;
extern volatile uint32_t tb376fc_keys_last_volup_sts;
extern volatile uint32_t tb376fc_keys_pressed_mask;
extern volatile uint32_t tb376fc_keys_poll_count;
extern volatile uint32_t tb376fc_keys_read_errors;
extern volatile uint32_t tb376fc_keys_hid_reports_sent;
extern volatile uint32_t tb376fc_keys_psci_installed;
extern volatile uint32_t tb376fc_keys_reboot_chord_enabled;
extern volatile uint32_t tb376fc_keys_emergency_reboots;
extern volatile uint32_t tb376fc_keys_injected_presses;

typedef struct Tb376fcKeysInjectState {
    uint8_t  activeMask;
    uint8_t  reserved[3];
    uint32_t remainingMs;
    uint32_t totalInjections;
} Tb376fcKeysInjectState;

static inline int tb376fcKeysInjectRequest(
    struct Tb376fcKeysInjectState *inj,
    uint8_t mask,
    uint32_t holdMs) {
    if (!inj) {
        return TB376FC_KEYS_ERR_PARAM;
    }
    if ((mask & TB376FC_KEYS_MASK_ALL) == 0U || (mask & ~TB376FC_KEYS_MASK_ALL) != 0U) {
        return TB376FC_KEYS_ERR_PARAM;
    }
    // Hard safety gate: NEVER allow synthetic injection to assert the Power+VolDown PSCI reboot chord.
    if ((mask & TB376FC_KEYS_CHORD_EMERGENCY_REBOOT) == TB376FC_KEYS_CHORD_EMERGENCY_REBOOT) {
        return TB376FC_KEYS_ERR_PARAM;
    }
    uint32_t clamped = holdMs;
    if (clamped < TB376FC_KEYS_INJECT_MIN_HOLD_MS) {
        clamped = TB376FC_KEYS_INJECT_MIN_HOLD_MS;
    }
    if (clamped > TB376FC_KEYS_INJECT_MAX_HOLD_MS) {
        clamped = TB376FC_KEYS_INJECT_MAX_HOLD_MS;
    }
    inj->activeMask = mask;
    inj->remainingMs = clamped;
    inj->totalInjections += 1U;
    return TB376FC_KEYS_OK;
}

static inline uint8_t tb376fcKeysInjectConsume(
    struct Tb376fcKeysInjectState *inj,
    uint32_t dtMs) {
    if (!inj || inj->remainingMs == 0U || inj->activeMask == 0U) {
        return 0U;
    }
    const uint8_t out = inj->activeMask;
    if (dtMs >= inj->remainingMs) {
        inj->remainingMs = 0U;
        inj->activeMask = 0U;
    } else {
        inj->remainingMs -= dtMs;
    }
    return out;
}

// Late-registered XNU entrypoints (gated by boot-args tb376fc-keys-probe=1 / tb376fc-keys=1)
#ifndef TB376FC_KEYS_HOST_TEST
void tb376fc_spmi_keys_probe(void);
void tb376fc_spmi_keys_start(void);
int  tb376fc_spmi_keys_inject_mask(uint8_t mask, uint32_t holdMs);
int  tb376fc_spmi_keys_inject_power(uint32_t holdMs);
#else
int tb376fc_spmi_keys_probe_host(
    const struct Tb376fcSpmiMmioOps *ops,
    int requireVolUp,
    struct Tb376fcKeysProbeResult *outResult);

int tb376fc_spmi_keys_poll_step_host(
    const struct Tb376fcSpmiMmioOps *ops,
    struct Tb376fcSpmiArbiter *arb,
    struct Tb376fcKeysStateMachine *sm,
    uint32_t dtMs,
    const struct Tb376fcPsciOps *psciOps,
    struct Tb376fcKeysTickEvent *outEvent,
    uint8_t *outHidReport,
    size_t hidReportCap,
    size_t *outHidReportLen);

int tb376fc_spmi_keys_psci_halt_restart_host(
    const struct Tb376fcPsciOps *ops,
    unsigned int peType);
#endif

#ifdef __cplusplus
}
#endif

#endif  // TB376FC_SPMI_KEYS_H
