// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735 / Adreno 825 Gen8.6.0)
// Track 1 (v8): Production Adreno 825 KMD + TZ PAS Zap Loader (pas_id=13) +
// Upgraded CCU/UCHE RB0 Epilogue + Multi-Client NativeAdrenoABI + GpuScanoutClient Bridge
#ifndef TB376FC_ADRENO825_RUNTIME_H
#define TB376FC_ADRENO825_RUNTIME_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TB376FC_A825_MAX_BOS          8192u
#define TB376FC_A825_MAX_QUEUES       32u
#define TB376FC_A825_VA_START         UINT64_C(0x0000000000100000)
#define TB376FC_A825_VA_SIZE          UINT64_C(0x0000FFFFF0000000)
#define TB376FC_A825_CLIENT_VA_BYTES  UINT64_C(0x0000001000000000) // 64 GiB per client connection
#define TB376FC_A825_MAX_BO_BYTES     UINT64_C(256 * 1024 * 1024)  // 256 MiB (supports 3504x2190 scanout & RGBA16F)
#define TB376FC_A825_CHIP_ID          UINT32_C(0x44030000)
#define TB376FC_A825_HW_ID            UINT32_C(0x80060000)
#define TB376FC_A825_UBWC_VERSION     5u

// SM8735 TZ PAS Zap Shader Carveout (verified in tb376fc.dts & running.dts)
#define TB376FC_A825_ZAP_PAS_ID       13u
#define TB376FC_A825_ZAP_CARVEOUT_PA  UINT64_C(0x0000000094e9a000)
#define TB376FC_A825_ZAP_CARVEOUT_LEN UINT64_C(0x0000000000002000)

// TB376FC Relocated High-DRAM Scanout Window (strictly disjoint from [0xfc800000, 0xfd000000))
#define TB376FC_A825_SCANOUT_WIN_PA   UINT64_C(0x00000009e0000000)
#define TB376FC_A825_SCANOUT_WIN_LEN  UINT64_C(0x0000000002000000)
#define TB376FC_A825_SCANOUT_WIDTH    UINT32_C(3504)
#define TB376FC_A825_SCANOUT_HEIGHT   UINT32_C(2190)
#define TB376FC_A825_SCANOUT_STRIDE   UINT32_C(14016)
#define TB376FC_A825_SCANOUT_MAP_LEN  UINT64_C(0x0000000001d48000)

typedef int (*Tb376fcA825RpmhVoteFn)(
    void *cookie,
    const uint32_t *addrs,
    const uint32_t *datas,
    const bool *waits,
    uint32_t count);

typedef struct Tb376fcA825IbDesc {
    uint64_t handle;
    uint64_t iova;
    uint32_t dwords;
    uint32_t reserved;
} Tb376fcA825IbDesc;

typedef struct Tb376fcA825Stats {
    uint32_t started;
    uint32_t faults;
    uint32_t suspends;
    uint32_t submits;
    uint32_t lastFence;
    uint32_t observedFence;
    uint32_t rptr;
    uint32_t wptr;
    uint32_t boLiveCount;
    uint64_t boLiveBytes;
    uint32_t hwId;
    uint32_t speedBin;
    uint32_t gmuVer0;
    uint32_t gmuVer2;
    uint32_t rbbmStatus;
    uint32_t rbbmInt0;
    uint32_t sgfsr;
    uint32_t cb0Fsr;
    uint32_t cb5Fsr;
} Tb376fcA825Stats;

typedef struct Tb376fcA825V8Diag {
    int32_t zapPasStatus;
    int32_t zapInitRc;
    int32_t zapMemSetupRc;
    int32_t zapAuthRc;
    int32_t zapSecureExitRc;
    uint32_t zapSecvidTrustCntl;
    uint32_t zapLoaded;
    uint32_t scanoutModeCalls;
    uint32_t scanoutPresents;
    uint32_t scanoutMaps;
    uint32_t scanoutRejected;
} Tb376fcA825V8Diag;

int tb376fc_a825_register_bridge(
    uintptr_t gccVirt,
    void *rpmhCookie,
    Tb376fcA825RpmhVoteFn rpmhFn);

int tb376fc_a825_bo_alloc(uint64_t bytes, uint32_t alignLog2, uint64_t *outHandle, void **outVirt);
int tb376fc_a825_bo_map(uint64_t handle, uint64_t iova, uint32_t perms, uint32_t writeback);
int tb376fc_a825_bo_unmap(uint64_t handle);
int tb376fc_a825_bo_free(uint64_t handle);
int tb376fc_a825_bo_flush(uint64_t handle);
int tb376fc_a825_bo_query(uint64_t handle, void **outDesc, void **outVirt, uint64_t *outBytes, uint64_t *outIova, uint32_t *outToken);
int tb376fc_a825_bo_find_by_token(uint32_t token, void **outDesc, uint64_t *outBytes);
int tb376fc_a825_bo_set_meta(uint64_t handle, const void *data, uint32_t bytes);
int tb376fc_a825_bo_get_meta(uint64_t handle, void *outData, uint32_t cap, uint32_t *outBytes);

int tb376fc_a825_submit_ib1(const Tb376fcA825IbDesc *ibs, uint32_t count, uint32_t *outFence);
int tb376fc_a825_wait_fence(uint32_t targetFence, uint32_t timeoutMs, uint32_t *outObserved);
int tb376fc_a825_read_timestamp(uint64_t *outCpTicks, uint64_t *outCxTicks);
void tb376fc_a825_get_stats(Tb376fcA825Stats *outStats);
void tb376fc_a825_get_v8_diag(Tb376fcA825V8Diag *outDiag);

int tb376fc_a825_publish_service_and_selftest(void);

#ifdef __cplusplus
}
#endif

#endif  // TB376FC_ADRENO825_RUNTIME_H
