// SPDX-License-Identifier: MIT
// TB376FC GPU ABI & IOGPUFamily Provider Skeleton (iPadOS 27.0.1 / 24A446).
// Target: Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735 / Adreno 825).
//
// Strictly fail-closed OFF by default:
//   - tb376fc-gpu-provider-probe=1 : Strictly read-only ABI & symbol readiness probe
//                                    (takes precedence over active mode; zero writes,
//                                    zero kext loads, zero OSMetaClass registration).
//   - tb376fc-gpu-provider=1       : Active 24A446 ABI-verified provider skeleton
//                                    (late-registers IOAcceleratorES subclass; refuses
//                                    Metal publication unless KMD bridge is bound+ready).
//
// Exposes a pure-C bridge (Tb376fcIoGpuKmdOps) so libTb376fcAdreno825Kmd.a can bind
// dynamically without circular link-time dependencies.
#ifndef TB376FC_IOGPU_PROVIDER_H
#define TB376FC_IOGPU_PROVIDER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================================
// Constants & Physical Memory Guards (SM8735 / Lenovo TB376FC)
// ============================================================================
#define TB376FC_IOGPU_KMD_BRIDGE_VERSION 1U

// Forbidden SM8735 physical memory windows
#define TB376FC_IOGPU_FORBIDDEN_DISP_RDUMP_BASE UINT64_C(0x00000000FC800000)
#define TB376FC_IOGPU_FORBIDDEN_DISP_RDUMP_END  UINT64_C(0x00000000FD000000)
#define TB376FC_IOGPU_FORBIDDEN_HIGH_RESV_BASE  UINT64_C(0x00000009F4110000)
#define TB376FC_IOGPU_FORBIDDEN_HIGH_RESV_END   UINT64_C(0x0000000A00000000)

// Boot-argument keys
#define TB376FC_IOGPU_BOOTARG_PROBE  "tb376fc-gpu-provider-probe"
#define TB376FC_IOGPU_BOOTARG_ACTIVE "tb376fc-gpu-provider"

// Core 24A446 IOGPUFamily mismatch bitmask bits
#define TB376FC_IOGPU_MISMATCH_ACCEL_ES      (1U << 0)
#define TB376FC_IOGPU_MISMATCH_IOGPU         (1U << 1)
#define TB376FC_IOGPU_MISMATCH_IOGPU_OBJ     (1U << 2)
#define TB376FC_IOGPU_MISMATCH_IOGPU_DEV     (1U << 3)
#define TB376FC_IOGPU_MISMATCH_IOGPU_UC      (1U << 4)
#define TB376FC_IOGPU_MISMATCH_IOGPU_CQ      (1U << 5)
#define TB376FC_IOGPU_MISMATCH_IOGPU_RES     (1U << 6)
#define TB376FC_IOGPU_MISMATCH_IOGPU_EM      (1U << 7)
#define TB376FC_IOGPU_MISMATCH_PAC_DIV       (1U << 8)
#define TB376FC_IOGPU_MISMATCH_SUPERCLASS    (1U << 9)

// ============================================================================
// Status, Mode & Lifecycle Enums
// ============================================================================
typedef enum Tb376fcIoGpuStatus {
    TB376FC_IOGPU_OK                 =  0,
    TB376FC_IOGPU_ERR_INVALID_ARG    = -1,
    TB376FC_IOGPU_ERR_DISABLED       = -2,
    TB376FC_IOGPU_ERR_RO_VIOLATION   = -3,
    TB376FC_IOGPU_ERR_NOT_LOADED     = -4,
    TB376FC_IOGPU_ERR_ABI_MISMATCH   = -5,
    TB376FC_IOGPU_ERR_KMD_UNBOUND    = -6,
    TB376FC_IOGPU_ERR_KMD_FAILED     = -7,
    TB376FC_IOGPU_ERR_REG_FAILED     = -8,
    TB376FC_IOGPU_ERR_BAD_STATE      = -9,
    TB376FC_IOGPU_ERR_FORBIDDEN_PHYS = -10,
} Tb376fcIoGpuStatus;

typedef enum Tb376fcIoGpuMode {
    TB376FC_IOGPU_MODE_OFF      = 0,
    TB376FC_IOGPU_MODE_RO_PROBE = 1,
    TB376FC_IOGPU_MODE_ACTIVE   = 2,
} Tb376fcIoGpuMode;

typedef enum Tb376fcIoGpuLifecycleState {
    TB376FC_IOGPU_STATE_UNINIT             = 0,
    TB376FC_IOGPU_STATE_OFF                = 1,
    TB376FC_IOGPU_STATE_PROBED_RO          = 2,
    TB376FC_IOGPU_STATE_ABI_VERIFIED       = 3,
    TB376FC_IOGPU_STATE_REGISTERED         = 4,
    TB376FC_IOGPU_STATE_ACTIVE_UNPUBLISHED = 5,
    TB376FC_IOGPU_STATE_ACTIVE_READY       = 6,
    TB376FC_IOGPU_STATE_STOPPED            = 7,
    TB376FC_IOGPU_STATE_FAULTED            = 8,
} Tb376fcIoGpuLifecycleState;

// ============================================================================
// Decoupled C Bridge for Adreno 825 KMD (libTb376fcAdreno825Kmd.a)
// ============================================================================
typedef struct Tb376fcIoGpuKmdCaps {
    uint32_t chipId;
    uint16_t speedBin;
    uint16_t oppCount;
    uint32_t iovaWidthBits;
    uint32_t smmuBankMask;
    uint64_t gmuFwVersion;
    bool roHardwareVerified;
    bool cpRingReady;
} Tb376fcIoGpuKmdCaps;

typedef struct Tb376fcIoGpuKmdOps {
    uint32_t abiVersion;
    uint32_t structBytes;
    void *cookie;
    // Strictly read-only hardware probe (zero MMIO writes)
    int (*probeReadOnly)(void *cookie, Tb376fcIoGpuKmdCaps *outCaps);
    // Active hardware bring-up / shutdown / capability query
    int (*startDevice)(void *cookie, Tb376fcIoGpuKmdCaps *outCaps);
    int (*stopDevice)(void *cookie);
    int (*queryCaps)(void *cookie, Tb376fcIoGpuKmdCaps *outCaps);
    // Optional Stage-2 CP fence self-test & fault quiesce hooks
    int (*submitNopFence)(void *cookie, uint32_t *outFence);
    int (*pollFence)(void *cookie, uint32_t targetFence, uint32_t *outObservedFence);
    int (*quiesce)(void *cookie);
} Tb376fcIoGpuKmdOps;

// ============================================================================
// Runtime 24A446 ABI Verification Oracle (Shared by XNU Kernel & Host Tests)
// ============================================================================
typedef struct Tb376fcIoGpuRuntimeClassInfo {
    bool present;
    uint64_t metaClassAddr;
    uint64_t superMetaClassAddr;
    uint32_t instanceSize;
} Tb376fcIoGpuRuntimeClassInfo;

typedef struct Tb376fcIoGpuRuntimeOracle {
    void *cookie;
    // Read-only OSMetaClass query (must never load kexts or mutate state)
    bool (*lookupClass)(void *cookie, const char *className,
                        Tb376fcIoGpuRuntimeClassInfo *outInfo);
    // Optional read-only vtable PAC discriminator check (NULL = skipped)
    bool (*verifyVtableDiv)(void *cookie, const char *className,
                            uint32_t slotIndex, uint16_t expectedDiv);
    // Mutating operations (STRICTLY FORBIDDEN / MUST NOT RUN in RO probe mode)
    bool (*loadIogpuFamily)(void *cookie);
    bool (*registerLateClass)(void *cookie);
} Tb376fcIoGpuRuntimeOracle;

typedef struct Tb376fcIoGpuProbeReport {
    Tb376fcIoGpuMode mode;
    int status;
    bool iogpuFamilyPresent;
    bool accelMetaMatched;
    bool iogpuMetaMatched;
    bool coreSizesMatched;
    bool pacDivsVerified;
    uint32_t verifiedClassCount;
    uint32_t mismatchMask;
    uint32_t writeOpsAttempted;
    bool kmdBound;
    int kmdProbeStatus;
    Tb376fcIoGpuKmdCaps kmdCaps;
} Tb376fcIoGpuProbeReport;

typedef struct Tb376fcIoGpuProviderState {
    Tb376fcIoGpuMode mode;
    Tb376fcIoGpuLifecycleState lifecycle;
    bool abiVerified;
    bool lateClassRegistered;
    bool acceleratorPublished;
    bool kmdStarted;
    uint32_t userClientOpens;
    uint32_t userClientRefusals;
    uint32_t lastFence;
    Tb376fcIoGpuProbeReport lastReport;
} Tb376fcIoGpuProviderState;

// ============================================================================
// Pure C Public API (Host-Testable + XNU arm64e Safe)
// ============================================================================
Tb376fcIoGpuMode tb376fcIoGpuResolveBootMode(uint32_t probeBootArg,
                                             uint32_t activeBootArg);

bool tb376fcIoGpuIsForbiddenPhysRange(uint64_t physAddr, uint64_t lengthBytes);

// Clang ptrauth_string_discriminator (SipHash-2-4, mod 0xffff, + 1)
uint16_t tb376fcIoGpuSipHashDiscriminator(const char *mangledName);

// Validate 24A446 IOGPUFamily class metadata & PAC discriminators (read-only)
int tb376fcIoGpuVerifyAbiContract(const Tb376fcIoGpuRuntimeOracle *oracle,
                                  bool verifyAllPacSlots,
                                  Tb376fcIoGpuProbeReport *outReport);

// Provider state machine
int tb376fcIoGpuStateInit(Tb376fcIoGpuProviderState *state,
                          Tb376fcIoGpuMode mode);

// Strictly read-only probe: refuses if oracle has write hooks set or if mode != RO_PROBE,
// strips mutating KMD pointers, guarantees writeOpsAttempted == 0.
int tb376fcIoGpuStateProbeReadOnly(Tb376fcIoGpuProviderState *state,
                                   const Tb376fcIoGpuRuntimeOracle *oracle,
                                   const Tb376fcIoGpuKmdOps *kmdOps,
                                   Tb376fcIoGpuProbeReport *outReport);

// Active provider bringup: strictly requires mode == ACTIVE, loads/verifies 24A446 ABI,
// runs late registration, binds KMD if present (fail-closed unpublished if KMD unbound).
int tb376fcIoGpuStateActivate(Tb376fcIoGpuProviderState *state,
                              const Tb376fcIoGpuRuntimeOracle *oracle,
                              const Tb376fcIoGpuKmdOps *kmdOps,
                              Tb376fcIoGpuProbeReport *outReport);

// Optional Stage-2 NOP-fence health check via bound KMD bridge (ACTIVE_READY only)
int tb376fcIoGpuStatePingKmdFence(Tb376fcIoGpuProviderState *state,
                                  const Tb376fcIoGpuKmdOps *kmdOps,
                                  uint32_t *outFence);

int tb376fcIoGpuStateStop(Tb376fcIoGpuProviderState *state,
                          const Tb376fcIoGpuKmdOps *kmdOps);

// Global C Bridge Registration (for libTb376fcAdreno825Kmd.a)
int tb376fcIoGpuRegisterKmdOps(const Tb376fcIoGpuKmdOps *ops);
int tb376fcIoGpuUnregisterKmdOps(void);
bool tb376fcIoGpuIsKmdBound(void);
int tb376fcIoGpuGetKmdOpsSnapshot(Tb376fcIoGpuKmdOps *outOps);

// ============================================================================
// XNU 24A446 Kernel Entrypoints & Telemetry Globals (Fail-Closed OFF Default)
// ============================================================================
extern volatile uint32_t tb376fc_gpu_provider_mode;
extern volatile int tb376fc_gpu_provider_status;
extern volatile uint32_t tb376fc_gpu_provider_state;
extern volatile uint32_t tb376fc_gpu_provider_abi_mask;
extern volatile uint32_t tb376fc_gpu_provider_kmd_bound;

int tb376fc_gpu_provider_probe(void);
int tb376fc_gpu_provider_start(void);
int tb376fc_gpu_provider_stop(void);
int tb376fc_gpu_provider_boot_entry(void);
bool tb376fc_gpu_provider_ensure_registered(void);

#ifdef __cplusplus
}
#endif

#endif  // TB376FC_IOGPU_PROVIDER_H
