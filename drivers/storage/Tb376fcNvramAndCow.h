/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735 / TUNAP)
 * TB376FC — iPadOS 27.0.1 (24A446) XNU Kernel Driver:
 *   1. Non-Destructive RAM-Backed CHRP/Apple 8 KiB Multi-Bank IONVRAMController
 *      (Resolves `IONVRAMCHRPHandler.cpp:633 - No _nvramController` -> `0xe00002d8`)
 *   2. Crash-Consistent 4 KiB Copy-on-Write Block Overlay + CRC32C Log-Structured Snapshot Engine
 *      (Zero UFS writes: stock Android UFS LUN0 / DBRDISK1 stays strictly untouched)
 *
 * Strictly freestanding C11 (-std=c11 -pedantic) & C++17 compatible, -mgeneral-regs-only (0 FP/SIMD).
 */

#ifndef TB376FC_NVRAM_AND_COW_H
#define TB376FC_NVRAM_AND_COW_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Status and error codes */
enum {
    TB376FC_NVRAM_OK                = 0,
    TB376FC_NVRAM_ERR_BAD_ARG       = -1,
    TB376FC_NVRAM_ERR_DISABLED      = -2,
    TB376FC_NVRAM_ERR_READ_ONLY     = -3,
    TB376FC_NVRAM_ERR_FORBIDDEN_PA  = -4,
    TB376FC_NVRAM_ERR_OUT_OF_RANGE  = -5,
    TB376FC_NVRAM_ERR_NO_SPACE      = -6,
    TB376FC_NVRAM_ERR_NOT_FOUND     = -7,
    TB376FC_NVRAM_ERR_BAD_MAGIC     = -8,
    TB376FC_NVRAM_ERR_BAD_VERSION   = -9,
    TB376FC_NVRAM_ERR_BAD_CHECKSUM  = -10,
    TB376FC_NVRAM_ERR_TRUNCATED     = -11,
    TB376FC_NVRAM_ERR_IO            = -12
};

/* Boot-arg operating modes (fail-closed OFF default; PROBE_RO strictly overrides ACTIVE) */
enum {
    TB376FC_NVRAM_MODE_OFF      = 0,
    TB376FC_NVRAM_MODE_PROBE_RO = 1,
    TB376FC_NVRAM_MODE_ACTIVE   = 2
};

/* Forbidden SM8735 physical address windows (never map or place CoW backing here) */
#define TB376FC_NVRAM_TLMM_UNBACKED_BASE   0x0f000000ULL
#define TB376FC_NVRAM_TLMM_UNBACKED_SIZE   0x00100000ULL
#define TB376FC_NVRAM_DISP_RDUMP_BASE      0xfc800000ULL
#define TB376FC_NVRAM_DISP_RDUMP_SIZE      0x00800000ULL
#define TB376FC_NVRAM_HIGH_CRASH_BASE      0x9f4110000ULL
#define TB376FC_NVRAM_HIGH_CRASH_END       0xa00000000ULL

/* Verified M6/M7 High DRAM safe carveout ceiling & floor */
#define TB376FC_COW_HIGH_DRAM_SAFE_BASE    0x880000000ULL
#define TB376FC_COW_HIGH_DRAM_SAFE_END     0x9f4110000ULL

/* ========================================================================== *
 * Part A: CHRP / Apple 8 KiB Multi-Bank NVRAM Engine (tb376fc_nvram_*)
 * ========================================================================== */

#define TB376FC_NVRAM_BANK_BYTES           8192U /* 0x2000 */
#define TB376FC_NVRAM_DEFAULT_BANKS        2U
#define TB376FC_NVRAM_MAX_BANKS            4U
#define TB376FC_NVRAM_BLOCK_UNIT           16U   /* NVRAM_CHRP_LENGTH_BLOCK_SIZE */
#define TB376FC_NVRAM_CHRP_HDR_BYTES       16U
#define TB376FC_NVRAM_APPLE_HDR_BYTES      32U
#define TB376FC_NVRAM_ADLER_START_OFFSET   20U   /* offsetof(apple_nvram_header, generation) */

#define TB376FC_NVRAM_COMMON_OFFSET        32U   /* 0x0020 */
#define TB376FC_NVRAM_COMMON_TOTAL_BYTES   2048U /* 0x0800 (16B hdr + 2032B data) */
#define TB376FC_NVRAM_SYSTEM_OFFSET        2080U /* 0x0820 */
#define TB376FC_NVRAM_SYSTEM_TOTAL_BYTES   6112U /* 0x17E0 (16B hdr + 6096B data) */

#define TB376FC_NVRAM_SIG_APPLE            0x5AU
#define TB376FC_NVRAM_SIG_COMMON           0x70U
#define TB376FC_NVRAM_SIG_SYSTEM           0x7FU
#define TB376FC_NVRAM_SIG_FREE             0x70U

#define TB376FC_NVRAM_SNAP_MAGIC           0x52564E54U /* "TNVR" LE */
#define TB376FC_NVRAM_SNAP_VERSION         1U

enum {
    TB376FC_NVRAM_VER_UNKNOWN = 0,
    TB376FC_NVRAM_VER_1       = 1, /* "nvram", "common", "system" */
    TB376FC_NVRAM_VER_2       = 2  /* "2nvram", "2common", "2system" */
};

enum {
    TB376FC_NVRAM_PART_COMMON = 1,
    TB376FC_NVRAM_PART_SYSTEM = 2
};

typedef struct Tb376fcChrpNvramHeader {
    uint8_t  sig;
    uint8_t  cksum;
    uint16_t lenBlocks16;
    char     name[12];
} Tb376fcChrpNvramHeader;

typedef struct Tb376fcAppleNvramHeader {
    Tb376fcChrpNvramHeader chrp;
    uint32_t               adler;
    uint32_t               generation;
    uint8_t                padding[8];
} Tb376fcAppleNvramHeader;

typedef struct Tb376fcNvramBankInfo {
    uint32_t version;
    uint32_t generation;
    uint32_t storedAdler;
    uint32_t computedAdler;
    uint32_t commonDataOffset;
    uint32_t commonDataSize;
    uint32_t commonUsedBytes;
    uint32_t systemDataOffset;
    uint32_t systemDataSize;
    uint32_t systemUsedBytes;
} Tb376fcNvramBankInfo;

typedef struct Tb376fcNvramKeyVal {
    const char *key;
    const char *value;
} Tb376fcNvramKeyVal;

typedef struct Tb376fcNvramStore {
    uint8_t  initialized;
    uint8_t  readOnly;
    uint8_t  bankCount;
    uint8_t  selectedBank;
    uint32_t committedBank;
    uint32_t committedGeneration;
    uint32_t syncCount;
    uint32_t eraseCount;
    uint32_t writeCount;
    uint32_t readCount;
    uint32_t rejectedCorruptSyncs;
    uint8_t  banks[TB376FC_NVRAM_MAX_BANKS][TB376FC_NVRAM_BANK_BYTES];
} Tb376fcNvramStore;

typedef struct Tb376fcNvramSnapshotHeader {
    uint32_t magic;
    uint16_t version;
    uint8_t  bankCount;
    uint8_t  selectedBank;
    uint32_t committedBank;
    uint32_t committedGeneration;
    uint32_t syncCount;
    uint32_t payloadBytes;
    uint32_t payloadCrc32c;
    uint32_t headerCrc32c;
} Tb376fcNvramSnapshotHeader;

/* ========================================================================== *
 * Part B: Crash-Consistent 4 KiB Copy-on-Write Block Overlay (tb376fc_cow_*)
 * ========================================================================== */

#define TB376FC_COW_BLOCK_BYTES            4096U
#define TB376FC_COW_BLOCK_SHIFT            12U
#define TB376FC_COW_HASH_EMPTY             0xFFFFFFFFU
#define TB376FC_COW_HASH_TOMBSTONE         0xFFFFFFFEU

#define TB376FC_COW_LOG_MAGIC              0x31474C574F434254ULL /* "TBCOWLG1" LE */
#define TB376FC_COW_LOG_VERSION            1U
#define TB376FC_COW_REC_MAGIC              0x574F4352U           /* "RCOW" LE */

enum {
    TB376FC_COW_REC_WRITE_4K = 0x01U,
    TB376FC_COW_REC_DISCARD  = 0x02U,
    TB376FC_COW_REC_COMMIT   = 0x43U /* 'C' */
};

/* Structurally read-only base block callback (NO write callback exists!) */
typedef int (*Tb376fcCowBaseReadFn)(void *ctx, uint64_t lba, uint32_t blockCount, uint8_t *outBuf);

typedef struct Tb376fcCowSlotMeta {
    uint64_t lba;
    uint64_t lastTxSeq;
    uint32_t generation;
    uint32_t dataCrc32c;
    uint8_t  inUse;
    uint8_t  dirtyUncommitted;
    uint16_t reserved;
} Tb376fcCowSlotMeta;

typedef struct Tb376fcCowDiscardEntry {
    uint64_t lba;
    uint32_t blockCount;
    uint32_t reserved;
} Tb376fcCowDiscardEntry;

#define TB376FC_COW_MAX_PENDING_DISCARDS   32U

typedef struct Tb376fcBlockCowOverlay {
    uint8_t              initialized;
    uint8_t              readOnly;
    uint16_t             reserved0;
    uint64_t             totalBlocks;
    uint64_t             baseIdentityTag;
    uint64_t             backingPhysAddr;
    Tb376fcCowBaseReadFn baseRead;
    void                *baseCtx;

    uint8_t             *pagePool;       /* maxSlots * 4096 bytes */
    Tb376fcCowSlotMeta  *slotMeta;       /* maxSlots entries      */
    uint32_t            *hashBuckets;    /* hashCap entries (power of 2, >= 2 * maxSlots) */
    uint32_t             maxSlots;
    uint32_t             hashCap;
    uint32_t             usedSlots;
    uint32_t             uncommittedWriteCount;

    uint64_t             currentTxSeq;
    uint64_t             committedTxSeq;
    uint64_t             readBlockHits;
    uint64_t             readBaseFallbacks;
    uint64_t             writeBlockOps;
    uint64_t             overwriteBlockOps;
    uint64_t             discardBlockOps;

    uint32_t             pendingDiscardCount;
    Tb376fcCowDiscardEntry pendingDiscards[TB376FC_COW_MAX_PENDING_DISCARDS];
} Tb376fcBlockCowOverlay;

typedef struct Tb376fcCowLogHeader {
    uint64_t magic;
    uint32_t version;
    uint32_t blockBytes;
    uint64_t totalBaseBlocks;
    uint64_t baseIdentityTag;
    uint8_t  reserved[28];
    uint32_t headerCrc32c;
} Tb376fcCowLogHeader;

typedef struct Tb376fcCowLogWriteRecord {
    uint32_t recMagic;
    uint8_t  recType;
    uint8_t  flags;
    uint16_t reserved;
    uint64_t txSeq;
    uint64_t lba;
    uint32_t dataCrc32c;
    uint32_t metaCrc32c;
    /* Followed immediately on wire by uint8_t data[4096] */
} Tb376fcCowLogWriteRecord;

typedef struct Tb376fcCowLogDiscardRecord {
    uint32_t recMagic;
    uint8_t  recType;
    uint8_t  flags;
    uint16_t reserved;
    uint64_t txSeq;
    uint64_t lba;
    uint32_t blockCount;
    uint32_t metaCrc32c;
} Tb376fcCowLogDiscardRecord;

typedef struct Tb376fcCowLogCommitRecord {
    uint32_t recMagic;
    uint8_t  recType;
    uint8_t  flags;
    uint16_t reserved;
    uint64_t txSeq;
    uint32_t opCount;
    uint32_t runningTxCrc32c;
    uint32_t activeDirtyBlocks;
    uint32_t commitCrc32c;
} Tb376fcCowLogCommitRecord;

typedef struct Tb376fcCowReplayStats {
    uint32_t committedTransactions;
    uint32_t appliedWriteRecords;
    uint32_t appliedDiscardRecords;
    uint32_t rolledBackRecords;
    uint64_t rolledBackBytes;
    uint8_t  tornTailDetected;
    uint8_t  reserved[7];
    uint64_t lastCommittedTxSeq;
} Tb376fcCowReplayStats;

/* Observable telemetry globals */
extern volatile uint32_t tb376fc_nvram_boot_mode;
extern volatile uint32_t tb376fc_cow_boot_mode;
extern volatile int      tb376fc_nvram_last_probe_rc;
extern volatile uint32_t tb376fc_nvram_sync_count;
extern volatile uint32_t tb376fc_nvram_active_generation;
extern volatile uint32_t tb376fc_nvram_ufs_write_count; /* Invariant: ALWAYS 0 */
extern volatile uint32_t tb376fc_cow_dirty_blocks;
extern volatile uint64_t tb376fc_cow_committed_tx_seq;

/* Boot-arg & physical-address safety APIs */
int      tb376fc_nvram_resolve_boot_mode(int hasActiveArg, uint32_t activeVal,
                                         int hasProbeArg, uint32_t probeVal);
int      tb376fc_cow_resolve_boot_mode(int hasActiveArg, uint32_t activeVal,
                                       int hasProbeArg, uint32_t probeVal);
int      tb376fc_nvram_is_forbidden_phys_range(uint64_t physAddr, uint64_t byteLen);

/* Pure-integer Castagnoli CRC32C (poly 0x82F63B78, 0 FP/SIMD) */
uint32_t tb376fc_cow_crc32c_update(uint32_t crc, const uint8_t *data, size_t len);
uint32_t tb376fc_cow_crc32c(const uint8_t *data, size_t len);

/* Part A: CHRP / Apple 8 KiB NVRAM bank & multi-bank store APIs */
uint8_t  tb376fc_nvram_chrp_checksum(const Tb376fcChrpNvramHeader *hdr);
uint32_t tb376fc_nvram_adler32(const uint8_t *buf, size_t len);
uint32_t tb376fc_nvram_bank_adler32(const uint8_t bank[TB376FC_NVRAM_BANK_BYTES]);
int      tb376fc_nvram_format_bank(uint8_t outBank[TB376FC_NVRAM_BANK_BYTES],
                                   int version, uint32_t generation,
                                   const Tb376fcNvramKeyVal *commonVars, size_t commonCount,
                                   const Tb376fcNvramKeyVal *systemVars, size_t systemCount);
int      tb376fc_nvram_validate_bank(const uint8_t bank[TB376FC_NVRAM_BANK_BYTES],
                                     Tb376fcNvramBankInfo *outInfo);
int      tb376fc_nvram_get_variable(const uint8_t bank[TB376FC_NVRAM_BANK_BYTES],
                                    int partitionType, const char *key,
                                    char *outVal, size_t outCap, size_t *outLen);
int      tb376fc_nvram_set_variable(uint8_t bank[TB376FC_NVRAM_BANK_BYTES],
                                    int partitionType, const char *key,
                                    const char *valueOrNullToDelete);

int      tb376fc_nvram_store_init(Tb376fcNvramStore *store, uint8_t bankCount,
                                  int version, uint32_t initialGen, int readOnly);
int      tb376fc_nvram_store_seed_bank0(Tb376fcNvramStore *store,
                                        const uint8_t proxyImage[TB376FC_NVRAM_BANK_BYTES],
                                        uint8_t currentBank);
int      tb376fc_nvram_store_select(Tb376fcNvramStore *store, uint32_t bank);
int      tb376fc_nvram_store_erase_bank(Tb376fcNvramStore *store);
int      tb376fc_nvram_store_read(Tb376fcNvramStore *store, uint64_t offset,
                                  uint8_t *outBuf, uint64_t length);
int      tb376fc_nvram_store_write(Tb376fcNvramStore *store, uint64_t offset,
                                   const uint8_t *inBuf, uint64_t length);
int      tb376fc_nvram_store_sync(Tb376fcNvramStore *store);
size_t   tb376fc_nvram_store_snapshot_bytes(uint8_t bankCount);
int      tb376fc_nvram_store_export_snapshot(const Tb376fcNvramStore *store,
                                             uint8_t *outBuf, size_t outCap, size_t *outBytes);
int      tb376fc_nvram_store_import_snapshot(Tb376fcNvramStore *store,
                                             const uint8_t *inBuf, size_t inLen);

/* Part B: Crash-consistent 4 KiB CoW block overlay & log-structured snapshot APIs */
int      tb376fc_cow_init(Tb376fcBlockCowOverlay *ov,
                          uint64_t totalBlocks, uint64_t baseIdentityTag,
                          Tb376fcCowBaseReadFn baseRead, void *baseCtx,
                          uint8_t *pagePool, uint32_t maxSlots,
                          Tb376fcCowSlotMeta *slotMeta,
                          uint32_t *hashBuckets, uint32_t hashCap,
                          uint64_t backingPhysAddr, int readOnly);
void     tb376fc_cow_reset(Tb376fcBlockCowOverlay *ov);
int      tb376fc_cow_has_dirty_block(const Tb376fcBlockCowOverlay *ov, uint64_t lba);
int      tb376fc_cow_read_blocks(Tb376fcBlockCowOverlay *ov, uint64_t lba,
                                 uint32_t blockCount, uint8_t *outBuf);
int      tb376fc_cow_write_blocks(Tb376fcBlockCowOverlay *ov, uint64_t lba,
                                  uint32_t blockCount, const uint8_t *inBuf);
int      tb376fc_cow_discard_blocks(Tb376fcBlockCowOverlay *ov, uint64_t lba,
                                    uint32_t blockCount);
int      tb376fc_cow_read_bytes(Tb376fcBlockCowOverlay *ov, uint64_t byteOffset,
                                uint64_t byteLen, uint8_t *outBuf);
int      tb376fc_cow_write_bytes(Tb376fcBlockCowOverlay *ov, uint64_t byteOffset,
                                 uint64_t byteLen, const uint8_t *inBuf);

size_t   tb376fc_cow_estimate_snapshot_bytes(uint32_t dirtySlots);
int      tb376fc_cow_init_log_buffer(const Tb376fcBlockCowOverlay *ov,
                                     uint8_t *outBuf, size_t outCap, size_t *outUsed);
int      tb376fc_cow_commit_to_log(Tb376fcBlockCowOverlay *ov,
                                   uint8_t *logBuf, size_t logCap, size_t *inOutUsed);
int      tb376fc_cow_export_log_snapshot(Tb376fcBlockCowOverlay *ov,
                                         uint8_t *outBuf, size_t outCap, size_t *outBytes);
int      tb376fc_cow_replay_log(Tb376fcBlockCowOverlay *ov,
                                const uint8_t *logBuf, size_t logLen,
                                Tb376fcCowReplayStats *outStats);

/* XNU kernel entrypoints (IONVRAMController registration + runtime snapshot hooks) */
int      tb376fc_nvram_ensure_registered(void);
int      tb376fc_nvram_probe(void);
int      tb376fc_nvram_start(void);
void     tb376fc_nvram_stop(void);
int      tb376fc_nvram_export_snapshot(uint8_t *outBuf, size_t outCap, size_t *outBytes);
int      tb376fc_nvram_import_snapshot(const uint8_t *inBuf, size_t inLen);

int      tb376fc_cow_kernel_configure(uint64_t totalBlocks, uint64_t baseIdentityTag,
                                      Tb376fcCowBaseReadFn baseRead, void *baseCtx,
                                      uint32_t maxDirtyBlocks);
int      tb376fc_cow_kernel_start(void);
void     tb376fc_cow_kernel_stop(void);
int      tb376fc_cow_kernel_read_blocks(uint64_t lba, uint32_t blockCount, uint8_t *outBuf);
int      tb376fc_cow_kernel_write_blocks(uint64_t lba, uint32_t blockCount, const uint8_t *inBuf);
int      tb376fc_cow_kernel_export_snapshot(uint8_t *outBuf, size_t outCap, size_t *outBytes);
int      tb376fc_cow_kernel_import_snapshot(const uint8_t *inBuf, size_t inLen,
                                            Tb376fcCowReplayStats *outStats);

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_NVRAM_AND_COW_H */
