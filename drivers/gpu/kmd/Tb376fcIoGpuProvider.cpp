// SPDX-License-Identifier: MIT
// TB376FC TB376FC-GPU ABI Core, State Machine, C Bridge & IOAcceleratorES Skeleton.
// Target: Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, SM8735, iPadOS 27.0.1 / 24A446).
#include "Tb376fcIoGpuProvider.h"
#include "GeneratedIoGpuAbi24A446.h"

#include <string.h>

#ifdef KERNEL
#include "OriginalAcceleratorABI24A446.h"
#include <IOKit/IOLib.h>
#include <IOKit/IOUserClient.h>
#endif

namespace {

constexpr uint32_t kAdreno825ChipId = 0x44030000U;

struct ExpectedClassSpec {
    const char *name;
    uint32_t expectedSize;
    uint64_t expectedMetaSlid;
    uint64_t expectedSuperSlid;  // 0 = kernel-owned superclass (not checked against slid kext addr)
    uint32_t mismatchBit;
};

constexpr ExpectedClassSpec kCore24A446Classes[8] = {
    {
        "IOAcceleratorES",
        TB376FC_24A446_IOACCELERATOR_ES_SIZE,
        TB376FC_24A446_IOACCELERATOR_ES_GMETA_SLID,
        0ULL,
        TB376FC_IOGPU_MISMATCH_ACCEL_ES,
    },
    {
        "IOGPU",
        TB376FC_24A446_IOGPU_SIZE,
        TB376FC_24A446_IOGPU_GMETA_SLID,
        TB376FC_24A446_IOACCELERATOR_ES_GMETA_SLID,
        TB376FC_IOGPU_MISMATCH_IOGPU,
    },
    {
        "IOGPUObject",
        TB376FC_24A446_IOGPU_OBJECT_SIZE,
        TB376FC_24A446_IOGPU_OBJECT_GMETA_SLID,
        0ULL,
        TB376FC_IOGPU_MISMATCH_IOGPU_OBJ,
    },
    {
        "IOGPUDevice",
        TB376FC_24A446_IOGPU_DEVICE_SIZE,
        TB376FC_24A446_IOGPU_DEVICE_GMETA_SLID,
        TB376FC_24A446_IOGPU_OBJECT_GMETA_SLID,
        TB376FC_IOGPU_MISMATCH_IOGPU_DEV,
    },
    {
        "IOGPUDeviceUserClient",
        TB376FC_24A446_IOGPU_DEVICE_UC_SIZE,
        TB376FC_24A446_IOGPU_DEVICE_UC_GMETA_SLID,
        0ULL,
        TB376FC_IOGPU_MISMATCH_IOGPU_UC,
    },
    {
        "IOGPUCommandQueue",
        TB376FC_24A446_IOGPU_CMD_QUEUE_SIZE,
        TB376FC_24A446_IOGPU_CMD_QUEUE_GMETA_SLID,
        TB376FC_24A446_IOGPU_OBJECT_GMETA_SLID,
        TB376FC_IOGPU_MISMATCH_IOGPU_CQ,
    },
    {
        "IOGPUResource",
        TB376FC_24A446_IOGPU_RESOURCE_SIZE,
        TB376FC_24A446_IOGPU_RESOURCE_GMETA_SLID,
        TB376FC_24A446_IOGPU_OBJECT_GMETA_SLID,
        TB376FC_IOGPU_MISMATCH_IOGPU_RES,
    },
    {
        "IOGPUEventMachine",
        TB376FC_24A446_IOGPU_EVENT_MACHINE_SIZE,
        TB376FC_24A446_IOGPU_EVENT_MACHINE_GMETA_SLID,
        0ULL,
        TB376FC_IOGPU_MISMATCH_IOGPU_EM,
    },
};

// Global C bridge storage (POD zero-initialized -> zero __mod_init_func).
Tb376fcIoGpuKmdOps gRegisteredKmdOps{};
uint32_t gKmdOpsBoundFlag = 0U;

uint64_t rotl64(uint64_t x, unsigned shift) {
    return (x << shift) | (x >> (64U - shift));
}

void sipRound(uint64_t &v0, uint64_t &v1, uint64_t &v2, uint64_t &v3) {
    v0 += v1;
    v1 = rotl64(v1, 13U) ^ v0;
    v0 = rotl64(v0, 32U);
    v2 += v3;
    v3 = rotl64(v3, 16U) ^ v2;
    v0 += v3;
    v3 = rotl64(v3, 21U) ^ v0;
    v2 += v1;
    v1 = rotl64(v1, 17U) ^ v2;
    v2 = rotl64(v2, 32U);
}

bool rangesOverlap(uint64_t aBase, uint64_t aEnd, uint64_t bBase, uint64_t bEnd) {
    return (aBase < bEnd) && (bBase < aEnd);
}

bool verifyPacTable(const Tb376fcIoGpuRuntimeOracle *oracle,
                    const char *className,
                    const uint16_t *expectedDivs,
                    uint32_t slotCount) {
    for (uint32_t i = 0U; i < slotCount; ++i) {
        if (!oracle->verifyVtableDiv(oracle->cookie, className, i, expectedDivs[i])) {
            return false;
        }
    }
    return true;
}

bool validateKmdOpsStruct(const Tb376fcIoGpuKmdOps *ops) {
    if (!ops) {
        return false;
    }
    if (ops->abiVersion != TB376FC_IOGPU_KMD_BRIDGE_VERSION) {
        return false;
    }
    if (ops->structBytes != static_cast<uint32_t>(sizeof(Tb376fcIoGpuKmdOps))) {
        return false;
    }
    if (!ops->probeReadOnly) {
        return false;
    }
    return true;
}

}  // namespace

extern "C" {

volatile uint32_t tb376fc_gpu_provider_mode = TB376FC_IOGPU_MODE_OFF;
volatile int tb376fc_gpu_provider_status = TB376FC_IOGPU_ERR_DISABLED;
volatile uint32_t tb376fc_gpu_provider_state = TB376FC_IOGPU_STATE_UNINIT;
volatile uint32_t tb376fc_gpu_provider_abi_mask = 0U;
volatile uint32_t tb376fc_gpu_provider_kmd_bound = 0U;

Tb376fcIoGpuMode tb376fcIoGpuResolveBootMode(uint32_t probeBootArg,
                                             uint32_t activeBootArg) {
    if (probeBootArg != 0U) {
        return TB376FC_IOGPU_MODE_RO_PROBE;
    }
    if (activeBootArg == 1U) {
        return TB376FC_IOGPU_MODE_ACTIVE;
    }
    return TB376FC_IOGPU_MODE_OFF;
}

bool tb376fcIoGpuIsForbiddenPhysRange(uint64_t physAddr, uint64_t lengthBytes) {
    if (lengthBytes == 0ULL) {
        return true;
    }
    if (physAddr > UINT64_MAX - lengthBytes) {
        return true;
    }
    const uint64_t endAddr = physAddr + lengthBytes;
    if (rangesOverlap(physAddr, endAddr,
                      TB376FC_IOGPU_FORBIDDEN_DISP_RDUMP_BASE,
                      TB376FC_IOGPU_FORBIDDEN_DISP_RDUMP_END)) {
        return true;
    }
    if (rangesOverlap(physAddr, endAddr,
                      TB376FC_IOGPU_FORBIDDEN_HIGH_RESV_BASE,
                      TB376FC_IOGPU_FORBIDDEN_HIGH_RESV_END)) {
        return true;
    }
    return false;
}

uint16_t tb376fcIoGpuSipHashDiscriminator(const char *mangledName) {
    if (!mangledName) {
        return 0U;
    }
    const uint64_t k0 = UINT64_C(0x794A1079EBC9D4B5);
    const uint64_t k1 = UINT64_C(0xD48187421B8BEC6F);
    uint64_t v0 = UINT64_C(0x736F6D6570736575) ^ k0;
    uint64_t v1 = UINT64_C(0x646F72616E646F6D) ^ k1;
    uint64_t v2 = UINT64_C(0x6C7967656E657261) ^ k0;
    uint64_t v3 = UINT64_C(0x7465646279746573) ^ k1;

    const size_t len = strlen(mangledName);
    const uint8_t *bytes = reinterpret_cast<const uint8_t *>(mangledName);
    const size_t full = len & ~static_cast<size_t>(7U);

    for (size_t i = 0U; i < full; i += 8U) {
        uint64_t m = 0ULL;
        for (unsigned j = 0U; j < 8U; ++j) {
            m |= static_cast<uint64_t>(bytes[i + j]) << (8U * j);
        }
        v3 ^= m;
        sipRound(v0, v1, v2, v3);
        sipRound(v0, v1, v2, v3);
        v0 ^= m;
    }

    uint64_t b = static_cast<uint64_t>(len & 0xFFU) << 56U;
    for (size_t i = 0U; i < (len - full); ++i) {
        b |= static_cast<uint64_t>(bytes[full + i]) << (8U * i);
    }
    v3 ^= b;
    sipRound(v0, v1, v2, v3);
    sipRound(v0, v1, v2, v3);
    v0 ^= b;

    v2 ^= 0xFFULL;
    for (unsigned r = 0U; r < 4U; ++r) {
        sipRound(v0, v1, v2, v3);
    }
    const uint64_t hash = v0 ^ v1 ^ v2 ^ v3;
    return static_cast<uint16_t>((hash % 0xFFFFULL) + 1ULL);
}

int tb376fcIoGpuVerifyAbiContract(const Tb376fcIoGpuRuntimeOracle *oracle,
                                  bool verifyAllPacSlots,
                                  Tb376fcIoGpuProbeReport *outReport) {
    if (!oracle || !oracle->lookupClass || !outReport) {
        return TB376FC_IOGPU_ERR_INVALID_ARG;
    }

    outReport->iogpuFamilyPresent = false;
    outReport->accelMetaMatched = false;
    outReport->iogpuMetaMatched = false;
    outReport->coreSizesMatched = false;
    outReport->pacDivsVerified = false;
    outReport->verifiedClassCount = 0U;
    outReport->mismatchMask = 0U;

    // Self-check SipHash-2-4 against mathematically proven 24A446 IOGPU anchors.
    if (tb376fcIoGpuSipHashDiscriminator("_ZN9IOService5startEPS_") != TB376FC_24A446_IOGPU_DIV_START ||
        tb376fcIoGpuSipHashDiscriminator("_ZN5IOGPU15configureDeviceEP9IOService") != TB376FC_24A446_IOGPU_DIV_CONFIGURE_DEVICE ||
        tb376fcIoGpuSipHashDiscriminator("_ZN5IOGPU20createIOCommandQueueEv") != TB376FC_24A446_IOGPU_DIV_CREATE_IOCQ ||
        tb376fcIoGpuSipHashDiscriminator("_ZN5IOGPU21createIOCommandBufferEv") != TB376FC_24A446_IOGPU_DIV_CREATE_IOCB) {
        outReport->mismatchMask |= TB376FC_IOGPU_MISMATCH_PAC_DIV;
        outReport->status = TB376FC_IOGPU_ERR_ABI_MISMATCH;
        return TB376FC_IOGPU_ERR_ABI_MISMATCH;
    }

    uint32_t presentCount = 0U;
    bool allSizesOk = true;
    for (size_t i = 0U; i < 8U; ++i) {
        const ExpectedClassSpec &spec = kCore24A446Classes[i];
        Tb376fcIoGpuRuntimeClassInfo info{};
        const bool ok = oracle->lookupClass(oracle->cookie, spec.name, &info);
        if (!ok || !info.present) {
            allSizesOk = false;
            outReport->mismatchMask |= spec.mismatchBit;
            continue;
        }
        presentCount++;
        const bool sizeOk = (info.instanceSize == spec.expectedSize);
        const bool metaOk = (info.metaClassAddr == spec.expectedMetaSlid);
        const bool superOk = (spec.expectedSuperSlid == 0ULL) ||
                             (info.superMetaClassAddr == spec.expectedSuperSlid);
        if (i == 0U) {
            outReport->accelMetaMatched = (sizeOk && metaOk);
        } else if (i == 1U) {
            outReport->iogpuMetaMatched = (sizeOk && metaOk && superOk);
        }
        if (!sizeOk || !metaOk) {
            allSizesOk = false;
            outReport->mismatchMask |= spec.mismatchBit;
        }
        if (!superOk) {
            allSizesOk = false;
            outReport->mismatchMask |= TB376FC_IOGPU_MISMATCH_SUPERCLASS;
        }
        if (sizeOk && metaOk && superOk) {
            outReport->verifiedClassCount++;
        }
    }

    if (presentCount == 0U) {
        outReport->iogpuFamilyPresent = false;
        outReport->status = TB376FC_IOGPU_ERR_NOT_LOADED;
        return TB376FC_IOGPU_ERR_NOT_LOADED;
    }
    outReport->iogpuFamilyPresent = true;
    outReport->coreSizesMatched = (allSizesOk && outReport->verifiedClassCount == 8U);

    if (oracle->verifyVtableDiv) {
        bool pacOk = verifyPacTable(
            oracle, "IOAcceleratorES",
            kTb376fcIoAcceleratorEs24A446VtableDivs,
            TB376FC_24A446_IOACCELERATOR_ES_SLOTS);
        if (pacOk && verifyAllPacSlots) {
            pacOk = pacOk && verifyPacTable(
                oracle, "IOGPU",
                kTb376fcIoGpu24A446VtableDivs,
                TB376FC_24A446_IOGPU_SLOTS);
            pacOk = pacOk && verifyPacTable(
                oracle, "IOGPUDevice",
                kTb376fcIoGpuDevice24A446VtableDivs,
                TB376FC_24A446_IOGPU_DEVICE_SLOTS);
            pacOk = pacOk && verifyPacTable(
                oracle, "IOGPUCommandQueue",
                kTb376fcIoGpuCommandQueue24A446VtableDivs,
                TB376FC_24A446_IOGPU_CMD_QUEUE_SLOTS);
            pacOk = pacOk && verifyPacTable(
                oracle, "IOGPUResource",
                kTb376fcIoGpuResource24A446VtableDivs,
                TB376FC_24A446_IOGPU_RESOURCE_SLOTS);
            pacOk = pacOk && verifyPacTable(
                oracle, "IOGPUEventMachine",
                kTb376fcIoGpuEventMachine24A446VtableDivs,
                TB376FC_24A446_IOGPU_EVENT_MACHINE_SLOTS);
        }
        outReport->pacDivsVerified = pacOk;
        if (!pacOk) {
            outReport->mismatchMask |= TB376FC_IOGPU_MISMATCH_PAC_DIV;
        }
    }

    if (outReport->mismatchMask != 0U) {
        outReport->status = TB376FC_IOGPU_ERR_ABI_MISMATCH;
        return TB376FC_IOGPU_ERR_ABI_MISMATCH;
    }
    outReport->status = TB376FC_IOGPU_OK;
    return TB376FC_IOGPU_OK;
}

int tb376fcIoGpuStateInit(Tb376fcIoGpuProviderState *state,
                          Tb376fcIoGpuMode mode) {
    if (!state) {
        return TB376FC_IOGPU_ERR_INVALID_ARG;
    }
    if (mode != TB376FC_IOGPU_MODE_OFF &&
        mode != TB376FC_IOGPU_MODE_RO_PROBE &&
        mode != TB376FC_IOGPU_MODE_ACTIVE) {
        return TB376FC_IOGPU_ERR_INVALID_ARG;
    }
    memset(state, 0, sizeof(*state));
    state->mode = mode;
    state->lifecycle = (mode == TB376FC_IOGPU_MODE_OFF)
                           ? TB376FC_IOGPU_STATE_OFF
                           : TB376FC_IOGPU_STATE_UNINIT;
    state->lastReport.mode = mode;
    state->lastReport.status = (mode == TB376FC_IOGPU_MODE_OFF)
                                   ? TB376FC_IOGPU_ERR_DISABLED
                                   : TB376FC_IOGPU_OK;
    return TB376FC_IOGPU_OK;
}

int tb376fcIoGpuStateProbeReadOnly(Tb376fcIoGpuProviderState *state,
                                   const Tb376fcIoGpuRuntimeOracle *oracle,
                                   const Tb376fcIoGpuKmdOps *kmdOps,
                                   Tb376fcIoGpuProbeReport *outReport) {
    if (!state || !oracle || !oracle->lookupClass || !outReport) {
        return TB376FC_IOGPU_ERR_INVALID_ARG;
    }
    memset(outReport, 0, sizeof(*outReport));
    outReport->mode = state->mode;
    outReport->writeOpsAttempted = 0U;

    // Strictly refuse RO probe if not in RO_PROBE mode or if any mutating hook is supplied.
    if (state->mode != TB376FC_IOGPU_MODE_RO_PROBE) {
        outReport->status = TB376FC_IOGPU_ERR_RO_VIOLATION;
        return TB376FC_IOGPU_ERR_RO_VIOLATION;
    }
    if (oracle->loadIogpuFamily != nullptr || oracle->registerLateClass != nullptr) {
        outReport->status = TB376FC_IOGPU_ERR_RO_VIOLATION;
        return TB376FC_IOGPU_ERR_RO_VIOLATION;
    }

    const int abiRc = tb376fcIoGpuVerifyAbiContract(oracle, true, outReport);

    // Construct a sanitized read-only KMD view: mutating hooks are explicitly stripped.
    if (validateKmdOpsStruct(kmdOps)) {
        Tb376fcIoGpuKmdOps roKmd{};
        roKmd.abiVersion = kmdOps->abiVersion;
        roKmd.structBytes = kmdOps->structBytes;
        roKmd.cookie = kmdOps->cookie;
        roKmd.probeReadOnly = kmdOps->probeReadOnly;
        roKmd.startDevice = nullptr;
        roKmd.stopDevice = nullptr;
        roKmd.queryCaps = nullptr;
        roKmd.submitNopFence = nullptr;
        roKmd.pollFence = nullptr;
        roKmd.quiesce = nullptr;

        outReport->kmdBound = true;
        outReport->kmdProbeStatus = roKmd.probeReadOnly(roKmd.cookie, &outReport->kmdCaps);
    } else {
        outReport->kmdBound = false;
        outReport->kmdProbeStatus = TB376FC_IOGPU_ERR_KMD_UNBOUND;
    }

    // Never register, start, or publish in RO probe mode.
    state->lateClassRegistered = false;
    state->acceleratorPublished = false;
    state->kmdStarted = false;
    state->abiVerified = (abiRc == TB376FC_IOGPU_OK);
    state->lifecycle = TB376FC_IOGPU_STATE_PROBED_RO;
    outReport->writeOpsAttempted = 0U;
    outReport->status = abiRc;
    state->lastReport = *outReport;
    return abiRc;
}

int tb376fcIoGpuStateActivate(Tb376fcIoGpuProviderState *state,
                              const Tb376fcIoGpuRuntimeOracle *oracle,
                              const Tb376fcIoGpuKmdOps *kmdOps,
                              Tb376fcIoGpuProbeReport *outReport) {
    if (!state || !oracle || !oracle->lookupClass || !outReport) {
        return TB376FC_IOGPU_ERR_INVALID_ARG;
    }
    memset(outReport, 0, sizeof(*outReport));
    outReport->mode = state->mode;

    if (state->mode != TB376FC_IOGPU_MODE_ACTIVE) {
        outReport->status = TB376FC_IOGPU_ERR_DISABLED;
        return TB376FC_IOGPU_ERR_DISABLED;
    }

    int abiRc = tb376fcIoGpuVerifyAbiContract(oracle, true, outReport);
    if (abiRc == TB376FC_IOGPU_ERR_NOT_LOADED && oracle->loadIogpuFamily != nullptr) {
        outReport->writeOpsAttempted++;
        if (!oracle->loadIogpuFamily(oracle->cookie)) {
            state->lifecycle = TB376FC_IOGPU_STATE_FAULTED;
            outReport->status = TB376FC_IOGPU_ERR_NOT_LOADED;
            state->lastReport = *outReport;
            return TB376FC_IOGPU_ERR_NOT_LOADED;
        }
        abiRc = tb376fcIoGpuVerifyAbiContract(oracle, true, outReport);
    }

    if (abiRc != TB376FC_IOGPU_OK) {
        state->abiVerified = false;
        state->lifecycle = TB376FC_IOGPU_STATE_FAULTED;
        outReport->status = abiRc;
        state->lastReport = *outReport;
        return abiRc;
    }

    state->abiVerified = true;
    state->lifecycle = TB376FC_IOGPU_STATE_ABI_VERIFIED;

    if (!oracle->registerLateClass) {
        state->lifecycle = TB376FC_IOGPU_STATE_FAULTED;
        outReport->status = TB376FC_IOGPU_ERR_REG_FAILED;
        state->lastReport = *outReport;
        return TB376FC_IOGPU_ERR_REG_FAILED;
    }
    outReport->writeOpsAttempted++;
    if (!oracle->registerLateClass(oracle->cookie)) {
        state->lifecycle = TB376FC_IOGPU_STATE_FAULTED;
        outReport->status = TB376FC_IOGPU_ERR_REG_FAILED;
        state->lastReport = *outReport;
        return TB376FC_IOGPU_ERR_REG_FAILED;
    }
    state->lateClassRegistered = true;
    state->lifecycle = TB376FC_IOGPU_STATE_REGISTERED;

    // Refuse Metal publication unless a valid KMD bridge is bound and starts cleanly.
    if (!validateKmdOpsStruct(kmdOps) || !kmdOps->startDevice) {
        outReport->kmdBound = false;
        outReport->kmdProbeStatus = TB376FC_IOGPU_ERR_KMD_UNBOUND;
        state->acceleratorPublished = false;
        state->kmdStarted = false;
        state->lifecycle = TB376FC_IOGPU_STATE_ACTIVE_UNPUBLISHED;
        outReport->status = TB376FC_IOGPU_ERR_KMD_UNBOUND;
        state->lastReport = *outReport;
        return TB376FC_IOGPU_ERR_KMD_UNBOUND;
    }

    outReport->kmdBound = true;
    outReport->writeOpsAttempted++;
    const int kmdRc = kmdOps->startDevice(kmdOps->cookie, &outReport->kmdCaps);
    outReport->kmdProbeStatus = kmdRc;
    if (kmdRc != 0 || outReport->kmdCaps.chipId != kAdreno825ChipId) {
        state->kmdStarted = false;
        state->acceleratorPublished = false;
        state->lifecycle = TB376FC_IOGPU_STATE_ACTIVE_UNPUBLISHED;
        outReport->status = TB376FC_IOGPU_ERR_KMD_FAILED;
        state->lastReport = *outReport;
        return TB376FC_IOGPU_ERR_KMD_FAILED;
    }

    state->kmdStarted = true;
    if (outReport->kmdCaps.cpRingReady) {
        state->acceleratorPublished = true;
        state->lifecycle = TB376FC_IOGPU_STATE_ACTIVE_READY;
    } else {
        state->acceleratorPublished = false;
        state->lifecycle = TB376FC_IOGPU_STATE_ACTIVE_UNPUBLISHED;
    }
    outReport->status = TB376FC_IOGPU_OK;
    state->lastReport = *outReport;
    return TB376FC_IOGPU_OK;
}

int tb376fcIoGpuStatePingKmdFence(Tb376fcIoGpuProviderState *state,
                                  const Tb376fcIoGpuKmdOps *kmdOps,
                                  uint32_t *outFence) {
    if (!state || !outFence) {
        return TB376FC_IOGPU_ERR_INVALID_ARG;
    }
    *outFence = 0U;
    if (state->mode != TB376FC_IOGPU_MODE_ACTIVE ||
        state->lifecycle != TB376FC_IOGPU_STATE_ACTIVE_READY ||
        !state->kmdStarted) {
        return TB376FC_IOGPU_ERR_BAD_STATE;
    }
    if (!validateKmdOpsStruct(kmdOps) || !kmdOps->submitNopFence || !kmdOps->pollFence) {
        return TB376FC_IOGPU_ERR_KMD_UNBOUND;
    }
    uint32_t submitted = 0U;
    if (kmdOps->submitNopFence(kmdOps->cookie, &submitted) != 0 || submitted == 0U) {
        return TB376FC_IOGPU_ERR_KMD_FAILED;
    }
    uint32_t observed = 0U;
    if (kmdOps->pollFence(kmdOps->cookie, submitted, &observed) != 0 || observed < submitted) {
        if (kmdOps->quiesce) {
            (void)kmdOps->quiesce(kmdOps->cookie);
        }
        state->lifecycle = TB376FC_IOGPU_STATE_FAULTED;
        state->acceleratorPublished = false;
        return TB376FC_IOGPU_ERR_KMD_FAILED;
    }
    state->lastFence = observed;
    *outFence = observed;
    return TB376FC_IOGPU_OK;
}

int tb376fcIoGpuStateStop(Tb376fcIoGpuProviderState *state,
                          const Tb376fcIoGpuKmdOps *kmdOps) {
    if (!state) {
        return TB376FC_IOGPU_ERR_INVALID_ARG;
    }
    int rc = TB376FC_IOGPU_OK;
    if (state->kmdStarted && validateKmdOpsStruct(kmdOps) && kmdOps->stopDevice) {
        if (kmdOps->stopDevice(kmdOps->cookie) != 0) {
            rc = TB376FC_IOGPU_ERR_KMD_FAILED;
        }
    }
    state->kmdStarted = false;
    state->acceleratorPublished = false;
    if (state->mode != TB376FC_IOGPU_MODE_OFF) {
        state->lifecycle = TB376FC_IOGPU_STATE_STOPPED;
    }
    return rc;
}

int tb376fcIoGpuRegisterKmdOps(const Tb376fcIoGpuKmdOps *ops) {
    if (!validateKmdOpsStruct(ops)) {
        return TB376FC_IOGPU_ERR_INVALID_ARG;
    }
    gRegisteredKmdOps = *ops;
    __atomic_store_n(&gKmdOpsBoundFlag, 1U, __ATOMIC_RELEASE);
    tb376fc_gpu_provider_kmd_bound = 1U;
    return TB376FC_IOGPU_OK;
}

int tb376fcIoGpuUnregisterKmdOps(void) {
    __atomic_store_n(&gKmdOpsBoundFlag, 0U, __ATOMIC_RELEASE);
    memset(&gRegisteredKmdOps, 0, sizeof(gRegisteredKmdOps));
    tb376fc_gpu_provider_kmd_bound = 0U;
    return TB376FC_IOGPU_OK;
}

bool tb376fcIoGpuIsKmdBound(void) {
    return __atomic_load_n(&gKmdOpsBoundFlag, __ATOMIC_ACQUIRE) != 0U;
}

int tb376fcIoGpuGetKmdOpsSnapshot(Tb376fcIoGpuKmdOps *outOps) {
    if (!outOps) {
        return TB376FC_IOGPU_ERR_INVALID_ARG;
    }
    if (__atomic_load_n(&gKmdOpsBoundFlag, __ATOMIC_ACQUIRE) == 0U) {
        memset(outOps, 0, sizeof(*outOps));
        return TB376FC_IOGPU_ERR_KMD_UNBOUND;
    }
    *outOps = gRegisteredKmdOps;
    return TB376FC_IOGPU_OK;
}

}  // extern "C"

#ifdef KERNEL

// ============================================================================
// XNU 24A446 IOAcceleratorES Subclass (Late-Registered; __mod_init_func Stripped)
// ============================================================================
class Tb376fcIoGpuAccelerator : public IOAcceleratorES {
    OSDeclareDefaultStructors(Tb376fcIoGpuAccelerator)
public:
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    void free() override;
    IOReturn newUserClient(task_t owningTask,
                           void *securityID,
                           UInt32 type,
                           OSDictionary *properties,
                           IOUserClient **handler) override;
};

OSDefineMetaClassAndStructors(Tb376fcIoGpuAccelerator, IOAcceleratorES)

bool Tb376fcIoGpuAccelerator::start(IOService *provider) {
    if (tb376fc_gpu_provider_mode != TB376FC_IOGPU_MODE_ACTIVE ||
        tb376fc_gpu_provider_state != TB376FC_IOGPU_STATE_ACTIVE_READY) {
        IOLog("[tb376fc-gpu-abi] fail-closed: refusing start() in mode=%u state=%u\n",
              static_cast<unsigned>(tb376fc_gpu_provider_mode),
              static_cast<unsigned>(tb376fc_gpu_provider_state));
        return false;
    }
    if (!IOService::start(provider)) {
        return false;
    }
    return true;
}

void Tb376fcIoGpuAccelerator::stop(IOService *provider) {
    IOService::stop(provider);
}

void Tb376fcIoGpuAccelerator::free() {
    IOService::free();
}

IOReturn Tb376fcIoGpuAccelerator::newUserClient(task_t owningTask,
                                                void *securityID,
                                                UInt32 type,
                                                OSDictionary *properties,
                                                IOUserClient **handler) {
    if (handler) {
        *handler = nullptr;
    }
    (void)owningTask;
    (void)securityID;
    (void)type;
    (void)properties;
    // Fail-closed until Turnip A8xx / AdrenoMetal userclient protocol is qualified.
    return kIOReturnUnsupported;
}

#endif  // KERNEL
