/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (TB376FC / SM8735P)
 * Shared Format Validators & Hard Per-Request UFS LBA Write-Firewall
 *   - SHNGDAT1: 32 GiB Persistent APFS Data Container + Write-Protected LBA-0 Canary
 *   - SHNGFW01: Read-Only Content-Deduplicated UFS Firmware Container (ADSP + WCN7750)
 *
 * Strictly freestanding C11 / C++17 compatible.
 * Compiler hygiene: -mgeneral-regs-only, 0 FP/SIMD, 0 __mod_init_func, 0 libc dependencies.
 */
#ifndef TB376FC_UFS_FORMATS_H
#define TB376FC_UFS_FORMATS_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#include "Tb376fcUfsRoBlock.h"
#include "Tb376fcUfsFwApi.h"

#ifdef __cplusplus
extern "C" {
#endif

#define TB376FC_SHNGDAT1_HEADER_BYTES      UINT32_C(112)
#define TB376FC_SHNGDAT1_ENTRY_BYTES       UINT32_C(16)
#define TB376FC_SHNGDAT1_MAX_EXTENTS       UINT32_C(2048)
#define TB376FC_SHNGDAT1_SIG_BYTES         VR_SIGNATURE_BYTES
#define TB376FC_SHNGDAT1_CANARY_BYTES      UINT32_C(4096)
#define TB376FC_SHNGDAT1_INNER_HASH_OFF    UINT32_C(4064)

#define TB376FC_SHNGFW01_HEADER_BYTES      UINT32_C(80)
#define TB376FC_SHNGFW01_ENTRY_BYTES       UINT32_C(16)
#define TB376FC_SHNGFW01_MAX_EXTENTS       UINT32_C(512)
#define TB376FC_SHNGFW01_SIG_BYTES         VR_SIGNATURE_BYTES
#define TB376FC_SHNGFW01_SUPER_BYTES       UINT32_C(4096)
#define TB376FC_SHNGFW01_INDEX_OFFSET      UINT64_C(4096)
#define TB376FC_SHNGFW01_MAX_FILES         UINT32_C(512)
#define TB376FC_SHNGFW01_DIRENT_BYTES      UINT32_C(256)
#define TB376FC_SHNGFW01_INDEX_BYTES       (TB376FC_SHNGFW01_MAX_FILES * TB376FC_SHNGFW01_DIRENT_BYTES)
#define TB376FC_SHNGFW01_INDEX_BLOCKS      (TB376FC_SHNGFW01_INDEX_BYTES / TB376FC_UFS_BLOCK_BYTES)
#define TB376FC_SHNGFW01_PATH_MAX          UINT32_C(208)

#define TB376FC_UFS_DATA_MAX_XFER_BLOCKS   UINT32_C(32)
#define TB376FC_UFS_DATA_MAX_XFER_BYTES    (TB376FC_UFS_DATA_MAX_XFER_BLOCKS * TB376FC_UFS_BLOCK_BYTES)

enum {
    TB376FC_UFS_ERR_SHNGDAT_FORMAT   = -30,
    TB376FC_UFS_ERR_SHNGDAT_SIG      = -31,
    TB376FC_UFS_ERR_SHNGDAT_BOUNDS   = -32,
    TB376FC_UFS_ERR_SHNGDAT_OVERLAP  = -33,
    TB376FC_UFS_ERR_SHNGDAT_CANARY   = -34,
    TB376FC_UFS_ERR_SHNGDAT_APFS     = -35,
    TB376FC_UFS_ERR_SHNGFW_FORMAT    = -36,
    TB376FC_UFS_ERR_SHNGFW_SIG       = -37,
    TB376FC_UFS_ERR_SHNGFW_BOUNDS    = -38,
    TB376FC_UFS_ERR_SHNGFW_OVERLAP   = -39,
    TB376FC_UFS_ERR_SHNGFW_HASH      = -40,
    TB376FC_UFS_ERR_FIREWALL_DENIED  = -41
};

typedef struct {
    uint32_t version;
    uint32_t flags;
    uint32_t blockSize;
    uint32_t extentCount;
    uint64_t userdataFirstLba;
    uint64_t userdataLastLba;
    uint64_t containerBytes;
    uint64_t totalBlocks;
    uint64_t dataBlocks;
    uint64_t canaryPhysLba0;
    uint8_t volumeUuid[16];
    uint8_t canaryBlock0Sha256[32];
    uint8_t extentTableSha256[32];
    uint8_t seedIdentitySha256[32];
    Tb376fcShngextExtent extents[TB376FC_SHNGDAT1_MAX_EXTENTS];
    bool descriptorVerified;
    bool canaryVerified;
    bool apfsVerified;
} Tb376fcShngdat1Table;

typedef struct {
    char relpath[TB376FC_SHNGFW01_PATH_MAX];
    uint64_t dataOffset;
    uint64_t dataSize;
    uint8_t sha256[32];
} Tb376fcShngfw01Entry;

typedef struct {
    Tb376fcShngextTable extents;
    uint32_t entryCount;
    uint64_t containerBytes;
    uint8_t indexSha256[32];
    bool ready;
} Tb376fcShngfw01State;

/* CONFIG_XNU_OWNER_DATA_VOLUME_UUID = 61706673-7575-6964-0000-766F6C756D00 */
static inline void tb376fcP0ExpectedDataUuid(uint8_t out[16]) {
    static const uint8_t u[16] = {
        0x61, 0x70, 0x66, 0x73, 0x75, 0x75, 0x69, 0x64,
        0x00, 0x00, 0x76, 0x6f, 0x6c, 0x75, 0x6d, 0x00
    };
    sm8735UfsCopy(out, u, 16u);
}

static inline uint64_t tb376fcApfsFletcher64(const uint8_t *data, size_t len) {
    uint64_t sum1 = 0ULL;
    uint64_t sum2 = 0ULL;
    const uint64_t mod = UINT64_C(0xFFFFFFFF);
    size_t off;
    for (off = 0u; off + 4u <= len; off += 4u) {
        uint32_t w = tb376fcReadLe32(data + off);
        sum1 = (sum1 + (uint64_t)w) % mod;
        sum2 = (sum2 + sum1) % mod;
    }
    uint64_t c0 = mod - ((sum1 + sum2) % mod);
    uint64_t c1 = mod - ((sum1 + c0) % mod);
    return (c0 & mod) | ((c1 & mod) << 32);
}

static inline bool tb376fcP0ExtentArrayDisjoint(
    const Tb376fcShngextExtent *a,
    uint32_t aCount,
    const Tb376fcShngextExtent *b,
    uint32_t bCount) {
    uint32_t i;
    uint32_t j;
    if (!a || !b) {
        return false;
    }
    for (i = 0u; i < aCount; ++i) {
        uint64_t a0 = a[i].lbaStart;
        uint64_t a1 = a0 + a[i].blockCount - 1ULL;
        for (j = 0u; j < bCount; ++j) {
            uint64_t b0 = b[j].lbaStart;
            uint64_t b1 = b0 + b[j].blockCount - 1ULL;
            if (!(a1 < b0 || b1 < a0)) {
                return false; /* Overlap! */
            }
        }
    }
    return true;
}

static inline bool tb376fcP0RangeOverlapsExtents(
    const Tb376fcShngextExtent *exts,
    uint32_t extCount,
    uint64_t lba,
    uint32_t blocks) {
    uint64_t reqEnd;
    uint32_t i;
    if (!exts || extCount == 0u || blocks == 0u) {
        return false;
    }
    if ((uint64_t)(blocks - 1u) > UINT64_MAX - lba) {
        return true;
    }
    reqEnd = lba + (uint64_t)(blocks - 1u);
    for (i = 0u; i < extCount; ++i) {
        uint64_t e0 = exts[i].lbaStart;
        uint64_t e1 = e0 + exts[i].blockCount - 1ULL;
        if (!(reqEnd < e0 || lba > e1)) {
            return true;
        }
    }
    return false;
}

static inline bool tb376fcP0RangeContainedInSingleExtent(
    const Tb376fcShngextExtent *exts,
    uint32_t extCount,
    uint64_t firstLba,
    uint64_t lastLba,
    uint64_t lba,
    uint32_t blocks,
    uint32_t maxBlocks) {
    uint64_t reqEnd;
    uint32_t i;
    if (!exts || extCount == 0u || blocks == 0u || blocks > maxBlocks) {
        return false;
    }
    if (lba < firstLba || lba > lastLba || (uint64_t)(blocks - 1u) > lastLba - lba) {
        return false;
    }
    reqEnd = lba + (uint64_t)(blocks - 1u);
    for (i = 0u; i < extCount; ++i) {
        uint64_t e0 = exts[i].lbaStart;
        uint64_t e1 = e0 + exts[i].blockCount - 1ULL;
        if (lba >= e0 && reqEnd <= e1) {
            return true;
        }
    }
    return false;
}

static inline int tb376fcP0ParseAndVerifyShngdat1(
    const uint8_t *blob,
    size_t blobLen,
    const uint8_t trustedKey[VR_KEY_BYTES],
    const struct vr_crypto *crypto,
    Tb376fcShngdat1Table *out) {
    static const uint8_t magic[8] = {'S', 'H', 'N', 'G', 'D', 'A', 'T', '1'};
    uint8_t expectedUuid[16];
    uint32_t version;
    uint32_t flags;
    uint32_t blockSize;
    uint32_t extentCount;
    uint64_t firstLba;
    uint64_t lastLba;
    uint64_t containerBytes;
    uint64_t dataBlocks;
    uint64_t reserved0;
    size_t tableBytes;
    size_t signedLen;
    size_t expectedLen;
    uint8_t digest[32];
    uint64_t prevEnd = 0ULL;
    uint64_t totalBlocks = 0ULL;
    uint32_t i;

    if (!out) {
        return TB376FC_UFS_ERR_ARG;
    }
    sm8735UfsZero(out, sizeof(*out));
    if (!blob || !trustedKey || !crypto || !crypto->sha256 || !crypto->rsa3072_sha256) {
        return TB376FC_UFS_ERR_ARG;
    }
    if (blobLen < (size_t)(TB376FC_SHNGDAT1_HEADER_BYTES + TB376FC_SHNGDAT1_ENTRY_BYTES + TB376FC_SHNGDAT1_SIG_BYTES)) {
        return TB376FC_UFS_ERR_SHNGDAT_FORMAT;
    }
    if (!tb376fcConstTimeEq(blob, magic, 8u)) {
        return TB376FC_UFS_ERR_SHNGDAT_FORMAT;
    }

    version = tb376fcReadLe32(blob + 8u);
    flags = tb376fcReadLe32(blob + 12u);
    blockSize = tb376fcReadLe32(blob + 16u);
    extentCount = tb376fcReadLe32(blob + 20u);
    firstLba = tb376fcReadLe64(blob + 24u);
    lastLba = tb376fcReadLe64(blob + 32u);
    containerBytes = tb376fcReadLe64(blob + 40u);
    dataBlocks = tb376fcReadLe64(blob + 96u);
    reserved0 = tb376fcReadLe64(blob + 104u);

    if (version != 1u || flags != 0u || blockSize != TB376FC_UFS_BLOCK_BYTES ||
        extentCount == 0u || extentCount > TB376FC_SHNGDAT1_MAX_EXTENTS ||
        dataBlocks < 64ULL || reserved0 != 0ULL) {
        return TB376FC_UFS_ERR_SHNGDAT_FORMAT;
    }

    tb376fcP0ExpectedDataUuid(expectedUuid);
    if (!tb376fcConstTimeEq(blob + 48u, expectedUuid, 16u)) {
        return TB376FC_UFS_ERR_SHNGDAT_FORMAT;
    }

    tableBytes = (size_t)extentCount * (size_t)TB376FC_SHNGDAT1_ENTRY_BYTES;
    signedLen = (size_t)TB376FC_SHNGDAT1_HEADER_BYTES + tableBytes;
    expectedLen = signedLen + (size_t)TB376FC_SHNGDAT1_SIG_BYTES;
    if (blobLen != expectedLen) {
        return TB376FC_UFS_ERR_SHNGDAT_FORMAT;
    }

    if (firstLba != SM8735_USERDATA_FIRST_LBA || lastLba != SM8735_USERDATA_LAST_LBA || firstLba > lastLba) {
        return TB376FC_UFS_ERR_SHNGDAT_BOUNDS;
    }
    if ((containerBytes % TB376FC_UFS_BLOCK_BYTES) != 0ULL) {
        return TB376FC_UFS_ERR_SHNGDAT_FORMAT;
    }

    if (!tb376fcTrustedKeySanity(trustedKey)) {
        return TB376FC_UFS_ERR_SHNGDAT_SIG;
    }
    if (!crypto->sha256(blob, signedLen, digest) ||
        !crypto->rsa3072_sha256(trustedKey, digest, blob + signedLen)) {
        return TB376FC_UFS_ERR_SHNGDAT_SIG;
    }

    for (i = 0u; i < extentCount; ++i) {
        const uint8_t *ent = blob + TB376FC_SHNGDAT1_HEADER_BYTES + (size_t)i * TB376FC_SHNGDAT1_ENTRY_BYTES;
        uint64_t lbaStart = tb376fcReadLe64(ent + 0u);
        uint64_t blockCount = tb376fcReadLe64(ent + 8u);
        uint64_t lbaEnd;

        if (blockCount == 0ULL || lbaStart < firstLba || lbaStart > lastLba ||
            (blockCount - 1ULL) > (lastLba - lbaStart)) {
            sm8735UfsZero(out, sizeof(*out));
            return TB376FC_UFS_ERR_SHNGDAT_BOUNDS;
        }
        lbaEnd = lbaStart + blockCount - 1ULL;
        for (uint32_t j = 0u; j < i; ++j) {
            uint64_t p0 = out->extents[j].lbaStart;
            uint64_t p1 = p0 + out->extents[j].blockCount - 1ULL;
            if (!(lbaEnd < p0 || p1 < lbaStart)) {
                sm8735UfsZero(out, sizeof(*out));
                return TB376FC_UFS_ERR_SHNGDAT_BOUNDS;
            }
        }
        if (blockCount > (UINT64_MAX / TB376FC_UFS_BLOCK_BYTES) - totalBlocks) {
            sm8735UfsZero(out, sizeof(*out));
            return TB376FC_UFS_ERR_SHNGDAT_BOUNDS;
        }
        out->extents[i].lbaStart = lbaStart;
        out->extents[i].blockCount = blockCount;
        out->extents[i].logicalBlockStart = totalBlocks;
        totalBlocks += blockCount;
        (void)prevEnd;
    }

    if (totalBlocks < dataBlocks + 1ULL ||
        totalBlocks > dataBlocks + 512ULL ||
        totalBlocks * (uint64_t)TB376FC_UFS_BLOCK_BYTES != containerBytes) {
        sm8735UfsZero(out, sizeof(*out));
        return TB376FC_UFS_ERR_SHNGDAT_BOUNDS;
    }

    if (!crypto->sha256(blob + TB376FC_SHNGDAT1_HEADER_BYTES, tableBytes, out->extentTableSha256)) {
        sm8735UfsZero(out, sizeof(*out));
        return TB376FC_UFS_ERR_SHNGDAT_SIG;
    }

    out->version = version;
    out->flags = flags;
    out->blockSize = blockSize;
    out->extentCount = extentCount;
    out->userdataFirstLba = firstLba;
    out->userdataLastLba = lastLba;
    out->containerBytes = containerBytes;
    out->totalBlocks = totalBlocks;
    out->dataBlocks = dataBlocks;
    out->canaryPhysLba0 = out->extents[0].lbaStart;
    sm8735UfsCopy(out->volumeUuid, blob + 48u, 16u);
    sm8735UfsCopy(out->canaryBlock0Sha256, blob + 64u, 32u);
    out->descriptorVerified = true;
    return TB376FC_UFS_OK;
}

static inline int tb376fcP0VerifyShngdat1CanaryBlock0(
    const uint8_t *block0,
    size_t block0Len,
    const struct vr_crypto *crypto,
    Tb376fcShngdat1Table *tbl) {
    static const uint8_t magic[8] = {'S', 'H', 'N', 'G', 'D', 'A', 'T', '1'};
    uint8_t fullDigest[32];
    uint8_t innerDigest[32];
    uint32_t i;

    if (!block0 || block0Len != TB376FC_SHNGDAT1_CANARY_BYTES || !crypto ||
        !crypto->sha256 || !tbl || !tbl->descriptorVerified) {
        return TB376FC_UFS_ERR_ARG;
    }
    if (!crypto->sha256(block0, TB376FC_SHNGDAT1_CANARY_BYTES, fullDigest) ||
        !tb376fcConstTimeEq(fullDigest, tbl->canaryBlock0Sha256, 32u)) {
        return TB376FC_UFS_ERR_SHNGDAT_CANARY;
    }
    if (!crypto->sha256(block0, TB376FC_SHNGDAT1_INNER_HASH_OFF, innerDigest) ||
        !tb376fcConstTimeEq(innerDigest, block0 + TB376FC_SHNGDAT1_INNER_HASH_OFF, 32u)) {
        return TB376FC_UFS_ERR_SHNGDAT_CANARY;
    }
    if (!tb376fcConstTimeEq(block0, magic, 8u) ||
        tb376fcReadLe32(block0 + 8u) != 1u ||
        tb376fcReadLe32(block0 + 12u) != 0u ||
        tb376fcReadLe32(block0 + 16u) != TB376FC_UFS_BLOCK_BYTES ||
        tb376fcReadLe32(block0 + 20u) != tbl->extentCount ||
        tb376fcReadLe64(block0 + 24u) != tbl->userdataFirstLba ||
        tb376fcReadLe64(block0 + 32u) != tbl->userdataLastLba ||
        tb376fcReadLe64(block0 + 40u) != tbl->totalBlocks ||
        tb376fcReadLe64(block0 + 48u) != tbl->dataBlocks ||
        !tb376fcConstTimeEq(block0 + 56u, tbl->volumeUuid, 16u) ||
        !tb376fcConstTimeEq(block0 + 72u, tbl->extentTableSha256, 32u)) {
        return TB376FC_UFS_ERR_SHNGDAT_CANARY;
    }
    for (i = 136u; i < TB376FC_SHNGDAT1_INNER_HASH_OFF; ++i) {
        if (block0[i] != 0u) {
            return TB376FC_UFS_ERR_SHNGDAT_CANARY;
        }
    }
    sm8735UfsCopy(tbl->seedIdentitySha256, block0 + 104u, 32u);
    tbl->canaryVerified = true;
    return TB376FC_UFS_OK;
}

static inline int tb376fcP0VerifyApfsNxsbBlock(
    const uint8_t *nxsbBlock,
    size_t blockLen,
    Tb376fcShngdat1Table *tbl) {
    static const uint8_t nxsbMagic[4] = {'N', 'X', 'S', 'B'};
    uint64_t storedCksum;
    uint64_t calcCksum;
    uint32_t blkSize;
    uint64_t blkCount;

    if (!nxsbBlock || blockLen != TB376FC_UFS_BLOCK_BYTES || !tbl || !tbl->canaryVerified) {
        return TB376FC_UFS_ERR_ARG;
    }
    if (!tb376fcConstTimeEq(nxsbBlock + 32u, nxsbMagic, 4u)) {
        return TB376FC_UFS_ERR_SHNGDAT_APFS;
    }
    storedCksum = tb376fcReadLe64(nxsbBlock + 0u);
    calcCksum = tb376fcApfsFletcher64(nxsbBlock + 8u, TB376FC_UFS_BLOCK_BYTES - 8u);
    if (storedCksum != calcCksum) {
        return TB376FC_UFS_ERR_SHNGDAT_APFS;
    }
    blkSize = tb376fcReadLe32(nxsbBlock + 36u);
    blkCount = tb376fcReadLe64(nxsbBlock + 40u);
    if (blkSize != TB376FC_UFS_BLOCK_BYTES || blkCount != tbl->dataBlocks) {
        return TB376FC_UFS_ERR_SHNGDAT_APFS;
    }
    tbl->apfsVerified = true;
    return TB376FC_UFS_OK;
}

/*
 * Translate APFS logical 4K block `apfsBlock` in [0, dataBlocks) -> fileBlock = apfsBlock + 1
 * -> physical UFS LBA + contiguous block run within the containing SHNGDAT1 extent.
 * File block 0 (canary header) is structurally unreachable because apfsBlock + 1 >= 1.
 */
static inline int tb376fcP0MapDataLogicalToPhysRun(
    const Tb376fcShngdat1Table *tbl,
    uint64_t apfsBlock,
    uint32_t requestedBlocks,
    uint32_t maxChunkBlocks,
    uint64_t *outPhysLba,
    uint32_t *outChunkBlocks) {
    uint64_t fileBlock;
    uint32_t lo;
    uint32_t hi;

    if (!tbl || !tbl->descriptorVerified || !tbl->canaryVerified || !tbl->apfsVerified ||
        !outPhysLba || !outChunkBlocks || requestedBlocks == 0u || maxChunkBlocks == 0u) {
        return TB376FC_UFS_ERR_ARG;
    }
    if (apfsBlock >= tbl->dataBlocks || requestedBlocks > tbl->dataBlocks - apfsBlock) {
        return TB376FC_UFS_ERR_SHNGDAT_BOUNDS;
    }

    fileBlock = apfsBlock + 1ULL; /* LBA-0 canary header shift! */
    lo = 0u;
    hi = tbl->extentCount;
    while (lo < hi) {
        uint32_t mid = lo + (hi - lo) / 2u;
        const Tb376fcShngextExtent *ext = &tbl->extents[mid];
        uint64_t extEndLogical = ext->logicalBlockStart + ext->blockCount - 1ULL;
        if (fileBlock < ext->logicalBlockStart) {
            hi = mid;
        } else if (fileBlock > extEndLogical) {
            lo = mid + 1u;
        } else {
            uint64_t offInExt = fileBlock - ext->logicalBlockStart;
            uint64_t avail = ext->blockCount - offInExt;
            uint32_t chunk = (requestedBlocks < avail) ? requestedBlocks : (uint32_t)avail;
            if (chunk > maxChunkBlocks) {
                chunk = maxChunkBlocks;
            }
            uint64_t physLba = ext->lbaStart + offInExt;
            if (physLba == tbl->canaryPhysLba0 ||
                (physLba <= tbl->canaryPhysLba0 && tbl->canaryPhysLba0 <= physLba + (uint64_t)(chunk - 1u))) {
                return TB376FC_UFS_ERR_FIREWALL_DENIED;
            }
            *outPhysLba = physLba;
            *outChunkBlocks = chunk;
            return TB376FC_UFS_OK;
        }
    }
    return TB376FC_UFS_ERR_SHNGDAT_BOUNDS;
}

/*
 * HARD PER-REQUEST UFS WRITE-FIREWALL:
 * Validates UTRD + UPIU + SCSI CDB right before ringing UFSHCI UTRLDBR.
 * Permits ONLY:
 *   1) SYNCHRONIZE CACHE(10) (0x35) on LUN 0 when dataWriteEnabled == true (no data phase),
 *   2) WRITE(10) (0x2A) on LUN 0 when dataWriteEnabled == true AND EVERY target 4K LBA:
 *      - lies strictly inside userdata [6419880..59293690],
 *      - lies strictly inside a single verified SHNGDAT1 extent,
 *      - NEVER touches canaryPhysLba0 (file_block 0),
 *      - has ZERO overlap with SHNGEXT1 (OS/SystemOS/vroot) or SHNGFW01 (firmware)!
 */
static inline int tb376fcP0ValidateWriteOrSyncCommand(
    bool dataWriteEnabled,
    const Tb376fcShngextTable *roRootExtents,
    const Tb376fcShngdat1Table *rwDataExtents,
    const Tb376fcShngextTable *roFwExtents,
    const uint32_t utrdWords[8],
    const uint8_t *upiu32) {
    uint32_t dw0;
    uint32_t ct;
    uint32_t dd;
    uint32_t prdtL;
    uint8_t rawByte0;
    uint8_t transCode;
    uint8_t flags;
    uint8_t lun;
    uint8_t cmdSet;
    uint16_t dataSegLen;
    uint32_t expDataLen;
    const uint8_t *cdb;

    if (!dataWriteEnabled || !roRootExtents || !roRootExtents->verified ||
        !rwDataExtents || !rwDataExtents->descriptorVerified ||
        !rwDataExtents->canaryVerified || !rwDataExtents->apfsVerified ||
        !utrdWords || !upiu32) {
        return TB376FC_UFS_ERR_FIREWALL_DENIED;
    }

    dw0 = utrdWords[0];
    ct = (dw0 >> 28) & 0xfu;
    dd = (dw0 >> 25) & 0x3u;
    prdtL = utrdWords[7] & 0xffffu;
    if (ct != 1u) {
        return TB376FC_UFS_ERR_FIREWALL_DENIED;
    }

    rawByte0 = upiu32[0];
    if ((rawByte0 & 0xc0u) != 0u) {
        return TB376FC_UFS_ERR_FIREWALL_DENIED;
    }
    transCode = rawByte0 & 0x3fu;
    flags = upiu32[1];
    lun = upiu32[2];
    cmdSet = upiu32[4] & 0x0fu;
    dataSegLen = sm8735UfsReadBe16(upiu32 + 10u);
    expDataLen = sm8735UfsReadBe32(upiu32 + 12u);
    cdb = upiu32 + 16u;

    if (transCode != 0x01u || lun != 0x00u || cmdSet != 0u || dataSegLen != 0u) {
        return TB376FC_UFS_ERR_FIREWALL_DENIED;
    }

    /* Case A: SYNCHRONIZE CACHE(10) (0x35) */
    if (cdb[0] == 0x35u) {
        if (dd != 0u || prdtL != 0u || flags != 0x00u || expDataLen != 0u ||
            (cdb[1] & ~0x02u) != 0u) {
            return TB376FC_UFS_ERR_FIREWALL_DENIED;
        }
        return TB376FC_UFS_OK;
    }

    /* Case B: WRITE(10) (0x2A) */
    if (cdb[0] == 0x2au) {
        uint64_t lba = (uint64_t)sm8735UfsReadBe32(cdb + 2u);
        uint16_t blocks = sm8735UfsReadBe16(cdb + 7u);
        uint64_t reqEnd;

        if (dd != 1u || prdtL != 1u || flags != 0x20u ||
            (cdb[1] & ~0x08u) != 0u || cdb[6] != 0u || cdb[9] != 0u) {
            return TB376FC_UFS_ERR_FIREWALL_DENIED;
        }
        if (blocks == 0u || blocks > TB376FC_UFS_DATA_MAX_XFER_BLOCKS ||
            expDataLen != (uint32_t)blocks * TB376FC_UFS_BLOCK_BYTES) {
            return TB376FC_UFS_ERR_FIREWALL_DENIED;
        }
        if (!tb376fcP0RangeContainedInSingleExtent(
                rwDataExtents->extents, rwDataExtents->extentCount,
                SM8735_USERDATA_FIRST_LBA, SM8735_USERDATA_LAST_LBA,
                lba, blocks, TB376FC_UFS_DATA_MAX_XFER_BLOCKS)) {
            return TB376FC_UFS_ERR_FIREWALL_DENIED;
        }
        reqEnd = lba + (uint64_t)(blocks - 1u);
        /* Hard block on LBA-0 SHNGDAT1 canary header! */
        if (lba <= rwDataExtents->canaryPhysLba0 && rwDataExtents->canaryPhysLba0 <= reqEnd) {
            return TB376FC_UFS_ERR_FIREWALL_DENIED;
        }
        /* Defense-in-depth per-request non-overlap with SHNGEXT1 (OS/SystemOS) & SHNGFW01! */
        if (tb376fcP0RangeOverlapsExtents(roRootExtents->extents, roRootExtents->extentCount, lba, blocks)) {
            return TB376FC_UFS_ERR_FIREWALL_DENIED;
        }
        if (roFwExtents && roFwExtents->verified &&
            tb376fcP0RangeOverlapsExtents(roFwExtents->extents, roFwExtents->extentCount, lba, blocks)) {
            return TB376FC_UFS_ERR_FIREWALL_DENIED;
        }
        return TB376FC_UFS_OK;
    }

    return TB376FC_UFS_ERR_FIREWALL_DENIED;
}

static inline int tb376fcP0ParseAndVerifyShngfw01(
    const uint8_t *blob,
    size_t blobLen,
    const uint8_t trustedKey[VR_KEY_BYTES],
    const struct vr_crypto *crypto,
    Tb376fcShngextTable *out) {
    static const uint8_t magic[8] = {'S', 'H', 'N', 'G', 'F', 'W', '0', '1'};
    uint8_t patched[8 + TB376FC_SHNGEXT1_HEADER_BYTES];
    size_t i;
    (void)patched;
    if (!out || !blob || !trustedKey || !crypto || !crypto->sha256 || !crypto->rsa3072_sha256) {
        if (out) sm8735UfsZero(out, sizeof(*out));
        return TB376FC_UFS_ERR_ARG;
    }
    sm8735UfsZero(out, sizeof(*out));
    if (blobLen < (size_t)(TB376FC_SHNGFW01_HEADER_BYTES + TB376FC_SHNGFW01_ENTRY_BYTES + TB376FC_SHNGFW01_SIG_BYTES)) {
        return TB376FC_UFS_ERR_SHNGFW_FORMAT;
    }
    if (!tb376fcConstTimeEq(blob, magic, 8u)) {
        return TB376FC_UFS_ERR_SHNGFW_FORMAT;
    }

    uint32_t version = tb376fcReadLe32(blob + 8u);
    uint32_t flags = tb376fcReadLe32(blob + 12u);
    uint32_t blockSize = tb376fcReadLe32(blob + 16u);
    uint32_t extentCount = tb376fcReadLe32(blob + 20u);
    uint64_t firstLba = tb376fcReadLe64(blob + 24u);
    uint64_t lastLba = tb376fcReadLe64(blob + 32u);
    uint64_t containerBytes = tb376fcReadLe64(blob + 40u);
    if (version != 1u || flags != 0u || blockSize != TB376FC_UFS_BLOCK_BYTES ||
        extentCount == 0u || extentCount > TB376FC_SHNGFW01_MAX_EXTENTS) {
        return TB376FC_UFS_ERR_SHNGFW_FORMAT;
    }
    size_t signedLen = (size_t)TB376FC_SHNGFW01_HEADER_BYTES + (size_t)extentCount * (size_t)TB376FC_SHNGFW01_ENTRY_BYTES;
    if (blobLen != signedLen + (size_t)TB376FC_SHNGFW01_SIG_BYTES) {
        return TB376FC_UFS_ERR_SHNGFW_FORMAT;
    }
    if (firstLba != SM8735_USERDATA_FIRST_LBA || lastLba != SM8735_USERDATA_LAST_LBA || firstLba > lastLba) {
        return TB376FC_UFS_ERR_SHNGFW_BOUNDS;
    }
    if (containerBytes < (uint64_t)(1u + TB376FC_SHNGFW01_INDEX_BLOCKS) * TB376FC_UFS_BLOCK_BYTES ||
        (containerBytes % TB376FC_UFS_BLOCK_BYTES) != 0ULL) {
        return TB376FC_UFS_ERR_SHNGFW_FORMAT;
    }
    uint8_t digest[32];
    if (!tb376fcTrustedKeySanity(trustedKey) ||
        !crypto->sha256(blob, signedLen, digest) ||
        !crypto->rsa3072_sha256(trustedKey, digest, blob + signedLen)) {
        return TB376FC_UFS_ERR_SHNGFW_SIG;
    }

    uint64_t prevEnd = 0ULL;
    uint64_t totalBlocks = 0ULL;
    for (i = 0u; i < extentCount; ++i) {
        const uint8_t *ent = blob + TB376FC_SHNGFW01_HEADER_BYTES + i * TB376FC_SHNGFW01_ENTRY_BYTES;
        uint64_t lbaStart = tb376fcReadLe64(ent + 0u);
        uint64_t blockCount = tb376fcReadLe64(ent + 8u);
        if (blockCount == 0ULL || lbaStart < firstLba || lbaStart > lastLba ||
            (blockCount - 1ULL) > (lastLba - lbaStart)) {
            sm8735UfsZero(out, sizeof(*out));
            return TB376FC_UFS_ERR_SHNGFW_BOUNDS;
        }
        uint64_t lbaEnd = lbaStart + blockCount - 1ULL;
        for (uint32_t j = 0u; j < i; ++j) {
            uint64_t p0 = out->extents[j].lbaStart;
            uint64_t p1 = p0 + out->extents[j].blockCount - 1ULL;
            if (!(lbaEnd < p0 || p1 < lbaStart)) {
                sm8735UfsZero(out, sizeof(*out));
                return TB376FC_UFS_ERR_SHNGFW_BOUNDS;
            }
        }
        if (blockCount > (UINT64_MAX / TB376FC_UFS_BLOCK_BYTES) - totalBlocks) {
            sm8735UfsZero(out, sizeof(*out));
            return TB376FC_UFS_ERR_SHNGFW_BOUNDS;
        }
        out->extents[i].lbaStart = lbaStart;
        out->extents[i].blockCount = blockCount;
        out->extents[i].logicalBlockStart = totalBlocks;
        totalBlocks += blockCount;
        (void)prevEnd;
    }
    if (totalBlocks * (uint64_t)TB376FC_UFS_BLOCK_BYTES != containerBytes) {
        sm8735UfsZero(out, sizeof(*out));
        return TB376FC_UFS_ERR_SHNGFW_BOUNDS;
    }

    out->version = version;
    out->flags = flags;
    out->blockSize = blockSize;
    out->extentCount = extentCount;
    out->userdataFirstLba = firstLba;
    out->userdataLastLba = lastLba;
    out->containerBytes = containerBytes;
    out->totalBlocks = totalBlocks;
    sm8735UfsCopy(out->shngrootHeaderSha256, blob + 48u, 32u);
    out->verified = true;
    return TB376FC_UFS_OK;
}

static inline int tb376fcP0VerifyShngfw01SuperAndIndex(
    const uint8_t *block0,
    size_t block0Len,
    const uint8_t *indexBuf,
    size_t indexBufLen,
    const Tb376fcShngextTable *fwExt,
    const struct vr_crypto *crypto,
    Tb376fcShngfw01Entry *outEntries,
    uint32_t *outEntryCount) {
    static const uint8_t magic[8] = {'S', 'H', 'N', 'G', 'F', 'W', '0', '1'};
    uint8_t fullDigest[32];
    uint8_t innerDigest[32];
    uint8_t idxDigest[32];
    uint32_t entryCount;
    uint64_t containerBytes;
    uint64_t idxOffset;
    uint64_t idxBytes;
    uint32_t i;

    if (!block0 || block0Len != TB376FC_SHNGFW01_SUPER_BYTES ||
        !indexBuf || indexBufLen != TB376FC_SHNGFW01_INDEX_BYTES ||
        !fwExt || !fwExt->verified || !crypto || !crypto->sha256 ||
        !outEntries || !outEntryCount) {
        return TB376FC_UFS_ERR_ARG;
    }
    *outEntryCount = 0u;

    if (!crypto->sha256(block0, TB376FC_SHNGFW01_SUPER_BYTES, fullDigest) ||
        !tb376fcConstTimeEq(fullDigest, fwExt->shngrootHeaderSha256, 32u)) {
        return TB376FC_UFS_ERR_SHNGFW_HASH;
    }
    if (!crypto->sha256(block0, TB376FC_SHNGDAT1_INNER_HASH_OFF, innerDigest) ||
        !tb376fcConstTimeEq(innerDigest, block0 + TB376FC_SHNGDAT1_INNER_HASH_OFF, 32u)) {
        return TB376FC_UFS_ERR_SHNGFW_HASH;
    }
    if (!tb376fcConstTimeEq(block0, magic, 8u) || tb376fcReadLe32(block0 + 8u) != 1u) {
        return TB376FC_UFS_ERR_SHNGFW_FORMAT;
    }
    entryCount = tb376fcReadLe32(block0 + 12u);
    containerBytes = tb376fcReadLe64(block0 + 16u);
    idxOffset = tb376fcReadLe64(block0 + 24u);
    idxBytes = tb376fcReadLe64(block0 + 32u);
    if (entryCount == 0u || entryCount > TB376FC_SHNGFW01_MAX_FILES ||
        containerBytes != fwExt->containerBytes ||
        idxOffset != TB376FC_SHNGFW01_INDEX_OFFSET ||
        idxBytes != TB376FC_SHNGFW01_INDEX_BYTES) {
        return TB376FC_UFS_ERR_SHNGFW_FORMAT;
    }
    for (i = 72u; i < TB376FC_SHNGDAT1_INNER_HASH_OFF; ++i) {
        if (block0[i] != 0u) {
            return TB376FC_UFS_ERR_SHNGFW_FORMAT;
        }
    }
    if (!crypto->sha256(indexBuf, TB376FC_SHNGFW01_INDEX_BYTES, idxDigest) ||
        !tb376fcConstTimeEq(idxDigest, block0 + 40u, 32u)) {
        return TB376FC_UFS_ERR_SHNGFW_HASH;
    }

    const uint64_t minDataOff = TB376FC_SHNGFW01_INDEX_OFFSET + TB376FC_SHNGFW01_INDEX_BYTES;
    for (i = 0u; i < entryCount; ++i) {
        const uint8_t *raw = indexBuf + (size_t)i * TB376FC_SHNGFW01_DIRENT_BYTES;
        Tb376fcShngfw01Entry *dst = &outEntries[i];
        bool seenNul = false;
        uint32_t k;
        sm8735UfsZero(dst, sizeof(*dst));
        for (k = 0u; k < TB376FC_SHNGFW01_PATH_MAX; ++k) {
            uint8_t ch = raw[k];
            if (!seenNul) {
                if (ch == 0u) {
                    seenNul = true;
                    dst->relpath[k] = '\0';
                } else if (ch < 0x20u || ch > 0x7eu) {
                    return TB376FC_UFS_ERR_SHNGFW_FORMAT;
                } else {
                    dst->relpath[k] = (char)ch;
                }
            } else {
                if (ch != 0u) {
                    return TB376FC_UFS_ERR_SHNGFW_FORMAT;
                }
                dst->relpath[k] = '\0';
            }
        }
        if (!seenNul || dst->relpath[0] == '\0' || dst->relpath[0] == '/') {
            return TB376FC_UFS_ERR_SHNGFW_FORMAT;
        }
        dst->dataOffset = tb376fcReadLe64(raw + 208u);
        dst->dataSize = tb376fcReadLe64(raw + 216u);
        sm8735UfsCopy(dst->sha256, raw + 224u, 32u);
        if (dst->dataOffset < minDataOff ||
            (dst->dataOffset % TB376FC_UFS_BLOCK_BYTES) != 0ULL ||
            dst->dataOffset > containerBytes ||
            dst->dataSize > containerBytes - dst->dataOffset) {
            return TB376FC_UFS_ERR_SHNGFW_BOUNDS;
        }
        if (i > 0u) {
            /* Strictly sorted lexicographically by relpath */
            const char *prev = outEntries[i - 1u].relpath;
            uint32_t c = 0u;
            while (c < TB376FC_SHNGFW01_PATH_MAX && prev[c] == dst->relpath[c] && prev[c] != '\0') {
                ++c;
            }
            if (c == TB376FC_SHNGFW01_PATH_MAX || (uint8_t)prev[c] >= (uint8_t)dst->relpath[c]) {
                return TB376FC_UFS_ERR_SHNGFW_FORMAT;
            }
        }
    }

    *outEntryCount = entryCount;
    return TB376FC_UFS_OK;
}

static inline const Tb376fcShngfw01Entry *tb376fcP0LookupFwEntryExact(
    const Tb376fcShngfw01Entry *entries,
    uint32_t entryCount,
    const char *relpath) {
    uint32_t lo;
    uint32_t hi;
    if (!entries || entryCount == 0u || !relpath) {
        return NULL;
    }
    while (*relpath == '/') {
        ++relpath;
    }
    if (*relpath == '\0') {
        return NULL;
    }
    lo = 0u;
    hi = entryCount;
    while (lo < hi) {
        uint32_t mid = lo + (hi - lo) / 2u;
        const char *cand = entries[mid].relpath;
        uint32_t k = 0u;
        int cmp = 0;
        while (k < TB376FC_SHNGFW01_PATH_MAX) {
            uint8_t a = (uint8_t)relpath[k];
            uint8_t b = (uint8_t)cand[k];
            if (a != b) {
                cmp = (a < b) ? -1 : 1;
                break;
            }
            if (a == 0u) {
                cmp = 0;
                break;
            }
            ++k;
        }
        if (k == TB376FC_SHNGFW01_PATH_MAX) {
            cmp = 1;
        }
        if (cmp == 0) {
            return &entries[mid];
        } else if (cmp < 0) {
            hi = mid;
        } else {
            lo = mid + 1u;
        }
    }
    return NULL;
}

static inline const Tb376fcShngfw01Entry *tb376fcP0LookupFwEntry(
    const Tb376fcShngfw01Entry *entries,
    uint32_t entryCount,
    const char *relpath) {
    static const char *const prefixes[2] = { "wcn7750/", "adsp/" };
    const Tb376fcShngfw01Entry *hit;
    uint32_t p;
    if (!entries || entryCount == 0u || !relpath) {
        return NULL;
    }
    while (*relpath == '/') {
        ++relpath;
    }
    hit = tb376fcP0LookupFwEntryExact(entries, entryCount, relpath);
    if (hit) {
        return hit;
    }
    for (p = 0u; p < 2u; ++p) {
        char buf[TB376FC_SHNGFW01_PATH_MAX];
        const char *pfx = prefixes[p];
        uint32_t at = 0u;
        uint32_t r = 0u;
        while (pfx[at] != '\0' && at + 1u < TB376FC_SHNGFW01_PATH_MAX) {
            buf[at] = pfx[at];
            ++at;
        }
        while (relpath[r] != '\0' && at + 1u < TB376FC_SHNGFW01_PATH_MAX) {
            buf[at++] = relpath[r++];
        }
        if (relpath[r] != '\0') {
            continue;
        }
        buf[at] = '\0';
        hit = tb376fcP0LookupFwEntryExact(entries, entryCount, buf);
        if (hit) {
            return hit;
        }
    }
    return NULL;
}

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_UFS_FORMATS_H */
