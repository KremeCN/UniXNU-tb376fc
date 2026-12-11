// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef TB376FC_UFS_RO_BLOCK_H
#define TB376FC_UFS_RO_BLOCK_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#if defined(__clang__)
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wimplicit-int-conversion"
#endif
#include "Sm8735UfsRoProbe.h"
#if defined(__clang__)
#pragma clang diagnostic pop
#endif
#include "verified_root.h"

#ifdef __cplusplus
extern "C" {
#endif

#define TB376FC_UFS_BLOCK_BYTES UINT32_C(4096)
#define TB376FC_UFS_SECTOR_BYTES UINT32_C(512)
#define TB376FC_UFS_TRANSFER_BLOCKS UINT32_C(16)
#define TB376FC_UFS_TRANSFER_BYTES (TB376FC_UFS_TRANSFER_BLOCKS * TB376FC_UFS_BLOCK_BYTES)
#define TB376FC_UFS_CTRL_BYTES UINT32_C(4096)
#define TB376FC_UFS_WINDOW_CHUNK_BYTES (TB376FC_UFS_TRANSFER_BYTES - TB376FC_UFS_BLOCK_BYTES)

#define TB376FC_UFS_REG_UTRLCLR UINT32_C(0x05c)
#define TB376FC_UFS_UTRLCLR_SLOT0_MASK (~UINT32_C(1))
#define TB376FC_UFS_QUIESCE_POLL_US UINT32_C(100000)

#define TB376FC_UFS_MAX_SMR UINT32_C(256)
#define TB376FC_UFS_MAX_CB UINT32_C(256)
/* ARM SMMUv2 CB_FSR fault bits (MULTI|SS|UUT|ASF|TLBLKF|TLBMCF|EF|PF|AFF|TF); excludes RO FORMAT[10:9] (0x400 = AArch64). */
#define TB376FC_SMMU_CB_FSR_FAULT_MASK UINT32_C(0xC00001FE)

#define TB376FC_SHNGEXT1_HEADER_BYTES UINT32_C(80)
#define TB376FC_SHNGEXT1_ENTRY_BYTES UINT32_C(16)
#define TB376FC_SHNGEXT1_MAX_EXTENTS UINT32_C(512)
#define TB376FC_SHNGEXT1_SIG_BYTES VR_SIGNATURE_BYTES

#define TB376FC_SHNGROOT_HEADER_BYTES UINT32_C(4096)
#define TB376FC_SHNGROOT_ENTRY_BYTES UINT32_C(128)
#define TB376FC_SHNGROOT_MAX_ENTRIES UINT32_C(8)
#define TB376FC_SHNGROOT_MAX_WINDOWS UINT32_C(4)
#define TB376FC_SHNGROOT_MAX_OBJECTS UINT32_C(4)
#define TB376FC_SHNGROOT_ALIGN_BYTES UINT64_C(0x100000)
#define TB376FC_SHNGROOT_FLAG_WINDOW UINT32_C(1)
#define TB376FC_SHNGROOT_FLAG_OBJECT UINT32_C(3)

#define TB376FC_UFS_WINDOW_OS UINT32_C(1u << 0)
#define TB376FC_UFS_WINDOW_SYSTEMOS UINT32_C(1u << 1)
#define TB376FC_UFS_WINDOW_ALL (TB376FC_UFS_WINDOW_OS | TB376FC_UFS_WINDOW_SYSTEMOS)
#define TB376FC_UFS_MAX_WINDOWS UINT32_C(2)

#define TB376FC_UFS_PANIC_QUIESCE_MSG "Tb376fcUfsRoBlock: active UFS DMA could not be quiesced"

enum {
    TB376FC_UFS_OK = 0,
    TB376FC_UFS_ERR_ARG = -1,
    TB376FC_UFS_ERR_MMIO = -2,
    TB376FC_UFS_ERR_HW = -3,
    TB376FC_UFS_ERR_SMMU = -4,
    TB376FC_UFS_ERR_DMA = -5,
    TB376FC_UFS_ERR_RO_REJECTED = -6,
    TB376FC_UFS_ERR_TIMEOUT = -7,
    TB376FC_UFS_ERR_QUIESCE_FAILED = -8,
    TB376FC_UFS_ERR_GPT = -9,
    TB376FC_UFS_ERR_SHNGEXT_FORMAT = -10,
    TB376FC_UFS_ERR_SHNGEXT_SIG = -11,
    TB376FC_UFS_ERR_SHNGEXT_BOUNDS = -12,
    TB376FC_UFS_ERR_SHNGROOT_FORMAT = -13,
    TB376FC_UFS_ERR_SHNGROOT_HASH = -14,
    TB376FC_UFS_ERR_VROOT = -15,
    TB376FC_UFS_ERR_BLOCK_INTEGRITY = -16,
    TB376FC_UFS_ERR_OFFLINE = -17,
    TB376FC_UFS_ERR_NOMEM = -18,
    TB376FC_UFS_ERR_IO = -19
};

typedef struct {
    uint32_t numSmrg;
    uint32_t numCb;
    uint32_t smr[TB376FC_UFS_MAX_SMR];
    uint32_t s2cr[TB376FC_UFS_MAX_SMR];
    uint32_t cbCbar[TB376FC_UFS_MAX_CB];
    uint32_t cbCba2r[TB376FC_UFS_MAX_CB];
    uint32_t cbSctlr[TB376FC_UFS_MAX_CB];
    uint32_t cbFsr[TB376FC_UFS_MAX_CB];
    uint32_t initialSgfsr;
    bool captured;
    bool sid60Conflict;
} Tb376fcUfsSmmuFullSnapshot;

typedef struct {
    uint64_t lbaStart;
    uint64_t blockCount;
    uint64_t logicalBlockStart;
} Tb376fcShngextExtent;

typedef struct {
    uint32_t version;
    uint32_t flags;
    uint32_t blockSize;
    uint32_t extentCount;
    uint64_t userdataFirstLba;
    uint64_t userdataLastLba;
    uint64_t containerBytes;
    uint64_t totalBlocks;
    uint8_t shngrootHeaderSha256[32];
    Tb376fcShngextExtent extents[TB376FC_SHNGEXT1_MAX_EXTENTS];
    bool verified;
} Tb376fcShngextTable;

typedef struct {
    char name[32];
    uint64_t offset;
    uint64_t size;
    uint32_t blockSize;
    uint32_t flags;
    uint8_t sha256[32];
} Tb376fcShngrootEntry;

typedef struct {
    uint32_t version;
    uint32_t count;
    uint64_t imageBytes;
    Tb376fcShngrootEntry entries[TB376FC_SHNGROOT_MAX_ENTRIES];
    uint8_t headerSha256[32];
    bool valid;
} Tb376fcShngrootManifest;

typedef struct {
    void *ctx;
    Sm8735UfsRoOps mmio;
    const struct vr_crypto *crypto;
    int (*allocDma)(void *ctx, size_t bytes, uint64_t physMask, uint8_t **outVirt, uint64_t *outPhys, void **outHandle);
    void (*freeDma)(void *ctx, void *handle, uint8_t *virt, size_t bytes);
    int (*allocSealedRo)(void *ctx, size_t bytes, uint8_t **outVirt, void **outHandle);
    int (*sealRo)(void *ctx, void *handle, uint8_t *virt, size_t bytes);
    void (*freeSealedRo)(void *ctx, void *handle, uint8_t *virt, size_t bytes);
    void *(*allocZero)(void *ctx, size_t bytes);
    void (*freeMem)(void *ctx, void *ptr, size_t bytes);
    void (*panicFn)(void *ctx, const char *msg);
    uint32_t quiesceTimeoutUsec;
    uint32_t slotTimeoutPolls;
} Tb376fcUfsRoPlatformOps;

typedef struct {
    const uint8_t *trustedKey;
    const uint8_t *osManifestHeader;
    const uint8_t *systemOsManifestHeader;
    const uint8_t *shngext1Blob;
    size_t shngext1Bytes;
    uint32_t windowMask;
    uint64_t minimumGeneration;
} Tb376fcUfsRoConfig;

typedef struct {
    bool active;
    bool online;
    uint32_t windowId;
    char name[32];
    uint64_t offset;
    uint64_t size;
    uint64_t sectorCount;
    struct vr_view vrView;
    uint8_t *sealedStorage;
    void *sealedHandle;
    size_t sealedBytes;
    size_t envelopeBytes;
    uint8_t *verifiedSnapshot;
} Tb376fcUfsWindowState;

typedef struct {
    Tb376fcUfsRoPlatformOps ops;
    Sm8735UfsStageU0Result u0;
    Tb376fcUfsSmmuFullSnapshot smmuFull;
    Tb376fcShngextTable extents;
    Tb376fcShngrootManifest manifest;
    Tb376fcUfsWindowState windows[TB376FC_UFS_MAX_WINDOWS];
    uint32_t windowCount;

    uint8_t *ctrlVirt;
    uint64_t ctrlPhys;
    void *ctrlHandle;
    size_t ctrlBytes;

    uint8_t *transferVirt;
    uint64_t transferPhys;
    void *transferHandle;
    size_t transferBytes;

    uint64_t gr1Base;
    uint64_t cbBase;
    uint64_t lastLba;
    uint32_t blockSize;
    uint8_t taskTag;
    uint8_t currentPowerMode;

    bool smmuProgrammed;
    bool hcTouched;
    bool extentsSealed;
    bool online;

    bool quiesceClrIssued;
    bool quiesceHceResetIssued;
    bool smmuFaultObserved;
    uint32_t lastQuiesceSgfsr;
    uint32_t lastQuiesceCbFsr;
    uint32_t initialCbFsr;
    uint32_t initFailStep;
    int32_t smmuProgRc;

    uint64_t rawBlockReads;
    uint64_t verifiedBlocks;
    uint32_t integrityFailures;
    uint32_t readFailures;
    uint32_t cdbRejections;
} Tb376fcUfsController;

typedef int (*Tb376fcWriteCallerFn)(void *callerCtx, uint64_t dstOffset, const void *src, size_t bytes);

static inline uint64_t tb376fcReadLe64(const uint8_t *p) {
    return sm8735UfsReadLe64(p);
}

static inline uint32_t tb376fcReadLe32(const uint8_t *p) {
    return sm8735UfsReadLe32(p);
}

static inline int tb376fcConstTimeEq(const uint8_t *a, const uint8_t *b, size_t n) {
    uint8_t diff = 0u;
    size_t i;
    for (i = 0u; i < n; ++i) {
        diff |= a[i] ^ b[i];
    }
    return diff == 0u;
}

static inline bool tb376fcTrustedKeySanity(const uint8_t key[VR_KEY_BYTES]) {
    static const uint8_t keyMagic[8] = {'V', 'R', 'O', 'O', 'T', 'K', 'E', 'Y'};
    if (!key) {
        return false;
    }
    return tb376fcConstTimeEq(key, keyMagic, 8u) &&
           ((key[8] & 0x80u) != 0u) &&
           ((key[391] & 1u) != 0u) &&
           key[392] == 1u && key[393] == 0u && key[394] == 1u;
}

static inline void tb376fcFormatUuid(const uint8_t raw[16], char out[37]) {
    static const char hex[] = "0123456789ABCDEF";
    uint32_t at = 0u;
    uint32_t i;
    for (i = 0u; i < 16u; ++i) {
        if (i == 4u || i == 6u || i == 8u || i == 10u) {
            out[at++] = '-';
        }
        out[at++] = hex[raw[i] >> 4];
        out[at++] = hex[raw[i] & 15u];
    }
    out[at] = '\0';
}

static inline bool tb376fcExtentRangeAllowed(
    const Tb376fcShngextTable *table,
    uint64_t lba,
    uint32_t blockCount) {
    uint64_t reqEnd;
    uint32_t lo;
    uint32_t hi;
    if (!table || !table->verified || blockCount == 0u || blockCount > TB376FC_UFS_TRANSFER_BLOCKS) {
        return false;
    }
    if (lba < table->userdataFirstLba || lba > table->userdataLastLba) {
        return false;
    }
    if ((uint64_t)(blockCount - 1u) > table->userdataLastLba - lba) {
        return false;
    }
    reqEnd = lba + (uint64_t)(blockCount - 1u);

    lo = 0u;
    hi = table->extentCount;
    while (lo < hi) {
        uint32_t mid = lo + (hi - lo) / 2u;
        const Tb376fcShngextExtent *ext = &table->extents[mid];
        uint64_t extEnd = ext->lbaStart + ext->blockCount - 1ULL;
        if (reqEnd < ext->lbaStart) {
            hi = mid;
        } else if (lba > extEnd) {
            lo = mid + 1u;
        } else {
            return lba >= ext->lbaStart && reqEnd <= extEnd;
        }
    }
    return false;
}

static inline int tb376fcParseAndVerifyShngext1(
    const uint8_t *blob,
    size_t blobLen,
    const uint8_t trustedKey[VR_KEY_BYTES],
    const struct vr_crypto *crypto,
    Tb376fcShngextTable *out) {
    static const uint8_t magic[8] = {'S', 'H', 'N', 'G', 'E', 'X', 'T', '1'};
    uint32_t version;
    uint32_t flags;
    uint32_t blockSize;
    uint32_t extentCount;
    uint64_t firstLba;
    uint64_t lastLba;
    uint64_t containerBytes;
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
    if (blobLen < (size_t)(TB376FC_SHNGEXT1_HEADER_BYTES + TB376FC_SHNGEXT1_ENTRY_BYTES + TB376FC_SHNGEXT1_SIG_BYTES)) {
        return TB376FC_UFS_ERR_SHNGEXT_FORMAT;
    }
    if (!tb376fcConstTimeEq(blob, magic, 8u)) {
        return TB376FC_UFS_ERR_SHNGEXT_FORMAT;
    }

    version = tb376fcReadLe32(blob + 8u);
    flags = tb376fcReadLe32(blob + 12u);
    blockSize = tb376fcReadLe32(blob + 16u);
    extentCount = tb376fcReadLe32(blob + 20u);
    firstLba = tb376fcReadLe64(blob + 24u);
    lastLba = tb376fcReadLe64(blob + 32u);
    containerBytes = tb376fcReadLe64(blob + 40u);

    if (version != 1u || flags != 0u || blockSize != TB376FC_UFS_BLOCK_BYTES ||
        extentCount == 0u || extentCount > TB376FC_SHNGEXT1_MAX_EXTENTS) {
        return TB376FC_UFS_ERR_SHNGEXT_FORMAT;
    }

    signedLen = (size_t)TB376FC_SHNGEXT1_HEADER_BYTES + (size_t)extentCount * (size_t)TB376FC_SHNGEXT1_ENTRY_BYTES;
    expectedLen = signedLen + (size_t)TB376FC_SHNGEXT1_SIG_BYTES;
    if (blobLen != expectedLen) {
        return TB376FC_UFS_ERR_SHNGEXT_FORMAT;
    }

    if (firstLba != SM8735_USERDATA_FIRST_LBA || lastLba != SM8735_USERDATA_LAST_LBA ||
        firstLba > lastLba) {
        return TB376FC_UFS_ERR_SHNGEXT_BOUNDS;
    }
    if (containerBytes == 0ULL || (containerBytes % TB376FC_UFS_BLOCK_BYTES) != 0ULL) {
        return TB376FC_UFS_ERR_SHNGEXT_FORMAT;
    }

    if (!tb376fcTrustedKeySanity(trustedKey)) {
        return TB376FC_UFS_ERR_SHNGEXT_SIG;
    }
    if (!crypto->sha256(blob, signedLen, digest) ||
        !crypto->rsa3072_sha256(trustedKey, digest, blob + signedLen)) {
        return TB376FC_UFS_ERR_SHNGEXT_SIG;
    }

    for (i = 0u; i < extentCount; ++i) {
        const uint8_t *ent = blob + TB376FC_SHNGEXT1_HEADER_BYTES + (size_t)i * TB376FC_SHNGEXT1_ENTRY_BYTES;
        uint64_t lbaStart = tb376fcReadLe64(ent + 0u);
        uint64_t blockCount = tb376fcReadLe64(ent + 8u);
        uint64_t lbaEnd;

        if (blockCount == 0ULL || lbaStart < firstLba || lbaStart > lastLba) {
            sm8735UfsZero(out, sizeof(*out));
            return TB376FC_UFS_ERR_SHNGEXT_BOUNDS;
        }
        if ((blockCount - 1ULL) > (lastLba - lbaStart)) {
            sm8735UfsZero(out, sizeof(*out));
            return TB376FC_UFS_ERR_SHNGEXT_BOUNDS;
        }
        lbaEnd = lbaStart + blockCount - 1ULL;
        if (i > 0u && lbaStart <= prevEnd) {
            sm8735UfsZero(out, sizeof(*out));
            return TB376FC_UFS_ERR_SHNGEXT_BOUNDS;
        }
        if (blockCount > (UINT64_MAX / TB376FC_UFS_BLOCK_BYTES) - totalBlocks) {
            sm8735UfsZero(out, sizeof(*out));
            return TB376FC_UFS_ERR_SHNGEXT_BOUNDS;
        }

        out->extents[i].lbaStart = lbaStart;
        out->extents[i].blockCount = blockCount;
        out->extents[i].logicalBlockStart = totalBlocks;
        totalBlocks += blockCount;
        prevEnd = lbaEnd;
    }

    if (totalBlocks * (uint64_t)TB376FC_UFS_BLOCK_BYTES != containerBytes) {
        sm8735UfsZero(out, sizeof(*out));
        return TB376FC_UFS_ERR_SHNGEXT_BOUNDS;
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

static inline int tb376fcParseShngrootV2(
    const uint8_t *block0,
    size_t block0Len,
    const uint8_t expectedHeaderSha256[32],
    uint64_t expectedContainerBytes,
    const struct vr_crypto *crypto,
    Tb376fcShngrootManifest *out) {
    static const uint8_t magic[8] = {'S', 'H', 'N', 'G', 'R', 'O', 'O', 'T'};
    uint8_t fullDigest[32];
    uint8_t prefixDigest[32];
    uint32_t version;
    uint32_t count;
    uint64_t imageBytes;
    uint32_t windowCount = 0u;
    uint32_t objectCount = 0u;
    uint32_t i;
    uint32_t j;

    if (!out) {
        return TB376FC_UFS_ERR_ARG;
    }
    sm8735UfsZero(out, sizeof(*out));
    if (!block0 || block0Len != TB376FC_SHNGROOT_HEADER_BYTES || !expectedHeaderSha256 ||
        !crypto || !crypto->sha256) {
        return TB376FC_UFS_ERR_ARG;
    }

    if (!crypto->sha256(block0, TB376FC_SHNGROOT_HEADER_BYTES, fullDigest) ||
        !tb376fcConstTimeEq(fullDigest, expectedHeaderSha256, 32u)) {
        return TB376FC_UFS_ERR_SHNGROOT_HASH;
    }

    if (!crypto->sha256(block0, 4064u, prefixDigest) ||
        !tb376fcConstTimeEq(prefixDigest, block0 + 4064u, 32u)) {
        return TB376FC_UFS_ERR_SHNGROOT_HASH;
    }

    if (!tb376fcConstTimeEq(block0, magic, 8u)) {
        return TB376FC_UFS_ERR_SHNGROOT_FORMAT;
    }
    version = tb376fcReadLe32(block0 + 8u);
    count = tb376fcReadLe32(block0 + 12u);
    imageBytes = tb376fcReadLe64(block0 + 16u);
    if (version != 2u || count == 0u || count > TB376FC_SHNGROOT_MAX_ENTRIES ||
        imageBytes != expectedContainerBytes) {
        return TB376FC_UFS_ERR_SHNGROOT_FORMAT;
    }

    for (i = 0u; i < count; ++i) {
        const uint8_t *raw = block0 + 24u + (size_t)i * TB376FC_SHNGROOT_ENTRY_BYTES;
        Tb376fcShngrootEntry *ent = &out->entries[i];
        bool seenNul = false;
        uint32_t k;

        for (k = 0u; k < 32u; ++k) {
            uint8_t ch = raw[k];
            if (!seenNul) {
                if (ch == 0u) {
                    seenNul = true;
                    ent->name[k] = '\0';
                } else if (ch < 0x20u || ch > 0x7eu) {
                    sm8735UfsZero(out, sizeof(*out));
                    return TB376FC_UFS_ERR_SHNGROOT_FORMAT;
                } else {
                    ent->name[k] = (char)ch;
                }
            } else {
                if (ch != 0u) {
                    sm8735UfsZero(out, sizeof(*out));
                    return TB376FC_UFS_ERR_SHNGROOT_FORMAT;
                }
                ent->name[k] = '\0';
            }
        }
        if (!seenNul || ent->name[0] == '\0') {
            sm8735UfsZero(out, sizeof(*out));
            return TB376FC_UFS_ERR_SHNGROOT_FORMAT;
        }

        for (k = 88u; k < 128u; ++k) {
            if (raw[k] != 0u) {
                sm8735UfsZero(out, sizeof(*out));
                return TB376FC_UFS_ERR_SHNGROOT_FORMAT;
            }
        }

        ent->offset = tb376fcReadLe64(raw + 32u);
        ent->size = tb376fcReadLe64(raw + 40u);
        ent->blockSize = tb376fcReadLe32(raw + 48u);
        ent->flags = tb376fcReadLe32(raw + 52u);
        sm8735UfsCopy(ent->sha256, raw + 56u, 32u);

        if (ent->offset < TB376FC_SHNGROOT_ALIGN_BYTES ||
            (ent->offset & (TB376FC_SHNGROOT_ALIGN_BYTES - 1ULL)) != 0ULL ||
            ent->size == 0ULL || ent->offset > imageBytes || ent->size > imageBytes - ent->offset) {
            sm8735UfsZero(out, sizeof(*out));
            return TB376FC_UFS_ERR_SHNGROOT_FORMAT;
        }

        if (ent->flags == TB376FC_SHNGROOT_FLAG_WINDOW) {
            if (ent->blockSize != TB376FC_UFS_SECTOR_BYTES || ++windowCount > TB376FC_SHNGROOT_MAX_WINDOWS) {
                sm8735UfsZero(out, sizeof(*out));
                return TB376FC_UFS_ERR_SHNGROOT_FORMAT;
            }
        } else if (ent->flags == TB376FC_SHNGROOT_FLAG_OBJECT) {
            if (ent->blockSize != TB376FC_UFS_BLOCK_BYTES || ++objectCount > TB376FC_SHNGROOT_MAX_OBJECTS) {
                sm8735UfsZero(out, sizeof(*out));
                return TB376FC_UFS_ERR_SHNGROOT_FORMAT;
            }
        } else {
            sm8735UfsZero(out, sizeof(*out));
            return TB376FC_UFS_ERR_SHNGROOT_FORMAT;
        }

        for (j = 0u; j < i; ++j) {
            const Tb376fcShngrootEntry *prev = &out->entries[j];
            bool sameName = true;
            for (k = 0u; k < 32u; ++k) {
                if (prev->name[k] != ent->name[k]) {
                    sameName = false;
                    break;
                }
                if (ent->name[k] == '\0') {
                    break;
                }
            }
            if (sameName) {
                sm8735UfsZero(out, sizeof(*out));
                return TB376FC_UFS_ERR_SHNGROOT_FORMAT;
            }
            if (ent->offset < prev->offset + prev->size && prev->offset < ent->offset + ent->size) {
                sm8735UfsZero(out, sizeof(*out));
                return TB376FC_UFS_ERR_SHNGROOT_FORMAT;
            }
        }
    }

    for (i = 24u + count * TB376FC_SHNGROOT_ENTRY_BYTES; i < 4064u; ++i) {
        if (block0[i] != 0u) {
            sm8735UfsZero(out, sizeof(*out));
            return TB376FC_UFS_ERR_SHNGROOT_FORMAT;
        }
    }

    out->version = version;
    out->count = count;
    out->imageBytes = imageBytes;
    sm8735UfsCopy(out->headerSha256, fullDigest, 32u);
    out->valid = true;
    return TB376FC_UFS_OK;
}

static inline const Tb376fcShngrootEntry *tb376fcFindShngrootEntry(
    const Tb376fcShngrootManifest *manifest,
    const char *name,
    uint32_t expectedFlags,
    uint32_t expectedBlockSize) {
    uint32_t i;
    if (!manifest || !manifest->valid || !name) {
        return NULL;
    }
    for (i = 0u; i < manifest->count; ++i) {
        const Tb376fcShngrootEntry *ent = &manifest->entries[i];
        uint32_t k = 0u;
        bool match = true;
        if (ent->flags != expectedFlags || ent->blockSize != expectedBlockSize) {
            continue;
        }
        while (k < 32u) {
            if (ent->name[k] != name[k]) {
                match = false;
                break;
            }
            if (name[k] == '\0') {
                break;
            }
            ++k;
        }
        if (match && k < 32u) {
            return ent;
        }
    }
    return NULL;
}

static inline int tb376fcValidateCommand(
    const Tb376fcUfsController *ctrl,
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
    uint16_t dataSegLen;
    uint32_t expDataLen;

    if (!ctrl || !utrdWords || !upiu32) {
        return TB376FC_UFS_ERR_RO_REJECTED;
    }

    dw0 = utrdWords[0];
    ct = (dw0 >> 28) & 0xfu;
    dd = (dw0 >> 25) & 0x3u;
    prdtL = utrdWords[7] & 0xffffu;
    if (ct != 1u || (dd != 0u && dd != 2u)) {
        return TB376FC_UFS_ERR_RO_REJECTED;
    }

    rawByte0 = upiu32[0];
    if ((rawByte0 & 0xc0u) != 0u) {
        return TB376FC_UFS_ERR_RO_REJECTED;
    }
    transCode = rawByte0 & 0x3fu;
    flags = upiu32[1];
    lun = upiu32[2];
    dataSegLen = sm8735UfsReadBe16(upiu32 + 10);
    expDataLen = sm8735UfsReadBe32(upiu32 + 12);

    if ((flags & 0x20u) != 0u || (flags & ~0x43u) != 0u || dataSegLen != 0u) {
        return TB376FC_UFS_ERR_RO_REJECTED;
    }

    if (ctrl->extentsSealed) {
        const uint8_t *cdb = upiu32 + 16;
        uint8_t cmdSet = upiu32[4] & 0x0fu;
        uint32_t lba;
        uint16_t blocks;
        if (transCode != 0x01u || cmdSet != 0u || dd != 2u || prdtL != 1u ||
            (flags & 0x60u) != 0x40u || lun != 0x00u || cdb[0] != 0x28u) {
            return TB376FC_UFS_ERR_RO_REJECTED;
        }
        lba = sm8735UfsReadBe32(cdb + 2);
        blocks = sm8735UfsReadBe16(cdb + 7);
        if (blocks == 0u || blocks > TB376FC_UFS_TRANSFER_BLOCKS ||
            expDataLen != (uint32_t)blocks * TB376FC_UFS_BLOCK_BYTES) {
            return TB376FC_UFS_ERR_RO_REJECTED;
        }
        if (!tb376fcExtentRangeAllowed(&ctrl->extents, (uint64_t)lba, blocks)) {
            return TB376FC_UFS_ERR_RO_REJECTED;
        }
        return TB376FC_UFS_OK;
    }

    if (transCode == 0x01u && (upiu32[16] == 0x28u)) {
        const uint8_t *cdb = upiu32 + 16;
        uint32_t lba = sm8735UfsReadBe32(cdb + 2);
        uint16_t blocks = sm8735UfsReadBe16(cdb + 7);
        if (lun != 0x00u || (flags & 0x60u) != 0x40u || dd != 2u || prdtL != 1u ||
            blocks != 1u || expDataLen != TB376FC_UFS_BLOCK_BYTES || lba < 1u || lba > 5u) {
            return TB376FC_UFS_ERR_RO_REJECTED;
        }
        return TB376FC_UFS_OK;
    }

    return (sm8735UfsValidateReadOnlyRequest(utrdWords, upiu32, ctrl->currentPowerMode) == SM8735_UFS_OK)
               ? TB376FC_UFS_OK
               : TB376FC_UFS_ERR_RO_REJECTED;
}

static inline int tb376fcSnapshotSmmuFull(
    const Sm8735UfsRoOps *mmio,
    const Sm8735UfsSmmuSnapshot *u0Smmu,
    Tb376fcUfsSmmuFullSnapshot *out) {
    uint32_t i;
    if (!mmio || !mmio->read32 || !u0Smmu || !out) {
        return TB376FC_UFS_ERR_ARG;
    }
    sm8735UfsZero(out, sizeof(*out));
    if (!u0Smmu->boundsOk || u0Smmu->numSmrg > TB376FC_UFS_MAX_SMR ||
        u0Smmu->numCb > TB376FC_UFS_MAX_CB) {
        return TB376FC_UFS_ERR_SMMU;
    }

    out->numSmrg = u0Smmu->numSmrg;
    out->numCb = u0Smmu->numCb;
    out->initialSgfsr = u0Smmu->sgfsr;
    out->sid60Conflict = u0Smmu->matchingMaskedOrShared || (u0Smmu->matchingSmrCount > 1u);

    for (i = 0u; i < u0Smmu->numSmrg; ++i) {
        if (mmio->read32(mmio->ctx, SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_SMR_BASE + 4ULL * i, &out->smr[i]) != 0 ||
            mmio->read32(mmio->ctx, SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_S2CR_BASE + 4ULL * i, &out->s2cr[i]) != 0) {
            return TB376FC_UFS_ERR_MMIO;
        }
    }

    for (i = 0u; i < u0Smmu->numCb; ++i) {
        uint64_t cbOff = ((uint64_t)u0Smmu->globalPages + i) * u0Smmu->pageSize;
        if (mmio->read32(mmio->ctx, SM8735_APPS_SMMU_BASE + u0Smmu->pageSize + 4ULL * i, &out->cbCbar[i]) != 0 ||
            mmio->read32(mmio->ctx, SM8735_APPS_SMMU_BASE + u0Smmu->pageSize + SM8735_SMMU_GR1_CBA2R_OFF + 4ULL * i, &out->cbCba2r[i]) != 0 ||
            mmio->read32(mmio->ctx, SM8735_APPS_SMMU_BASE + cbOff + SM8735_SMMU_CB_SCTLR_OFF, &out->cbSctlr[i]) != 0 ||
            mmio->read32(mmio->ctx, SM8735_APPS_SMMU_BASE + cbOff + SM8735_SMMU_CB_FSR_OFF, &out->cbFsr[i]) != 0) {
            return TB376FC_UFS_ERR_MMIO;
        }
    }

    out->captured = true;
    return out->sid60Conflict ? TB376FC_UFS_ERR_SMMU : TB376FC_UFS_OK;
}

static inline int tb376fcCheckSmmuFaultFree(Tb376fcUfsController *ctrl) {
    const Sm8735UfsRoOps *mmio = &ctrl->ops.mmio;
    uint32_t sgfsr = 0u;
    uint32_t cbFsr = 0u;
    if (!mmio->read32) {
        return TB376FC_UFS_ERR_ARG;
    }
    if (mmio->read32(mmio->ctx, SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_sGFSR, &sgfsr) != 0) {
        return TB376FC_UFS_ERR_MMIO;
    }
    ctrl->lastQuiesceSgfsr = sgfsr;
    if (sgfsr != 0u) {
        ctrl->smmuFaultObserved = true;
        return TB376FC_UFS_ERR_SMMU;
    }
    if (ctrl->smmuProgrammed && ctrl->cbBase != 0ULL) {
        if (mmio->read32(mmio->ctx, SM8735_APPS_SMMU_BASE + ctrl->cbBase + SM8735_SMMU_CB_FSR_OFF, &cbFsr) != 0) {
            return TB376FC_UFS_ERR_MMIO;
        }
        ctrl->lastQuiesceCbFsr = cbFsr;
        if ((cbFsr & TB376FC_SMMU_CB_FSR_FAULT_MASK) != 0u) {
            ctrl->smmuFaultObserved = true;
            return TB376FC_UFS_ERR_SMMU;
        }
    }
    return TB376FC_UFS_OK;
}

static inline bool tb376fcControllerQuiesce(Tb376fcUfsController *ctrl) {
    const Sm8735UfsRoOps *mmio;
    uint32_t dbr = 0u;
    uint32_t rsr = 0u;
    uint32_t hce = 0u;
    uint32_t timeoutUsec;
    uint32_t maxPolls;
    uint32_t i;
    bool dmaStopped;

    if (!ctrl) {
        return true;
    }

    ctrl->online = false;
    for (i = 0u; i < TB376FC_UFS_MAX_WINDOWS; ++i) {
        ctrl->windows[i].online = false;
    }
    if (!ctrl->hcTouched) {
        return true;
    }

    mmio = &ctrl->ops.mmio;
    if (!mmio->read32 || !mmio->write32) {
        return false;
    }

    timeoutUsec = ctrl->ops.quiesceTimeoutUsec ? ctrl->ops.quiesceTimeoutUsec : TB376FC_UFS_QUIESCE_POLL_US;
    maxPolls = (timeoutUsec + 9u) / 10u;
    if (maxPolls == 0u) {
        maxPolls = 1u;
    }

    if (mmio->read32(mmio->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLDBR, &dbr) != 0 ||
        mmio->read32(mmio->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLRSR, &rsr) != 0) {
        return false;
    }

    if ((dbr & 1u) != 0u) {
        ctrl->quiesceClrIssued = true;
        if (mmio->write32(mmio->ctx, SM8735_UFS_HC_BASE + TB376FC_UFS_REG_UTRLCLR, TB376FC_UFS_UTRLCLR_SLOT0_MASK) != 0) {
            return false;
        }
        sm8735UfsDsb(mmio);
        if (mmio->write32(mmio->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLRSR, 0u) != 0) {
            return false;
        }
        sm8735UfsDsb(mmio);

        for (i = 0u; i < maxPolls; ++i) {
            if (mmio->read32(mmio->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLRSR, &rsr) != 0 ||
                mmio->read32(mmio->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLDBR, &dbr) != 0) {
                return false;
            }
            if (rsr == 0u && dbr == 0u) {
                break;
            }
            sm8735UfsUdelay(mmio, 10u);
        }
    } else if (rsr != 0u) {
        if (mmio->write32(mmio->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLRSR, 0u) != 0) {
            return false;
        }
        sm8735UfsDsb(mmio);

        for (i = 0u; i < maxPolls; ++i) {
            if (mmio->read32(mmio->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLRSR, &rsr) != 0 ||
                mmio->read32(mmio->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLDBR, &dbr) != 0) {
                return false;
            }
            if (rsr == 0u && dbr == 0u) {
                break;
            }
            sm8735UfsUdelay(mmio, 10u);
        }
    }

    dmaStopped = (rsr == 0u && dbr == 0u);
    if (!dmaStopped) {
        ctrl->quiesceHceResetIssued = true;
        if (mmio->write32(mmio->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_HCE, 0u) != 0) {
            return false;
        }
        sm8735UfsDsb(mmio);
        for (i = 0u; i < maxPolls; ++i) {
            if (mmio->read32(mmio->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_HCE, &hce) != 0) {
                return false;
            }
            if ((hce & 1u) == 0u) {
                dmaStopped = true;
                break;
            }
            sm8735UfsUdelay(mmio, 10u);
        }
    }

    if (mmio->read32(mmio->ctx, SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_sGFSR, &ctrl->lastQuiesceSgfsr) != 0) {
        return false;
    }
    if (ctrl->lastQuiesceSgfsr != 0u) {
        ctrl->smmuFaultObserved = true;
    }
    if (ctrl->smmuProgrammed && ctrl->cbBase != 0ULL) {
        if (mmio->read32(mmio->ctx, SM8735_APPS_SMMU_BASE + ctrl->cbBase + SM8735_SMMU_CB_FSR_OFF, &ctrl->lastQuiesceCbFsr) != 0) {
            return false;
        }
        if ((ctrl->lastQuiesceCbFsr & TB376FC_SMMU_CB_FSR_FAULT_MASK) != 0u) {
            ctrl->smmuFaultObserved = true;
        }
    }

    return dmaStopped;
}

static inline void tb376fcInvokeQuiescePanic(Tb376fcUfsController *ctrl) {
    if (ctrl && ctrl->ops.panicFn) {
        ctrl->ops.panicFn(ctrl->ops.ctx, TB376FC_UFS_PANIC_QUIESCE_MSG);
    }
}

static inline int tb376fcSubmitSlot0(
    Tb376fcUfsController *ctrl,
    uint32_t dataDir,
    uint32_t dataBytes) {
    const Sm8735UfsRoOps *mmio;
    uint32_t utrdWords[8];
    uint8_t *utrd;
    uint8_t *ucd;
    uint64_t ucdPhys;
    uint32_t maxPolls;
    uint32_t i;
    uint32_t dbr = 0u;
    uint32_t ocs;
    int rc;

    if (!ctrl || !ctrl->ctrlVirt || !ctrl->transferVirt) {
        return TB376FC_UFS_ERR_ARG;
    }

    mmio = &ctrl->ops.mmio;
    utrd = ctrl->ctrlVirt;
    ucd = ctrl->ctrlVirt + SM8735_UFS_UCD_OFFSET;
    ucdPhys = ctrl->ctrlPhys + SM8735_UFS_UCD_OFFSET;

    if (dataDir == 2u) {
        uint8_t *prdt = ucd + SM8735_UFS_PRDT_OFFSET;
        if (dataBytes == 0u || dataBytes > ctrl->transferBytes || (dataBytes & 3u) != 0u ||
            dataBytes > TB376FC_UFS_TRANSFER_BYTES) {
            return TB376FC_UFS_ERR_DMA;
        }
        sm8735UfsZero(prdt, 16u);
        sm8735UfsWriteLe32(prdt + 0u, (uint32_t)(ctrl->transferPhys & 0xfffffffcULL));
        sm8735UfsWriteLe32(prdt + 4u, (uint32_t)(ctrl->transferPhys >> 32));
        sm8735UfsWriteLe32(prdt + 8u, 0u);
        sm8735UfsWriteLe32(prdt + 12u, dataBytes - 1u);
    }

    utrdWords[0] = (1u << 28) | ((dataDir & 0x3u) << 25);
    utrdWords[1] = 0u;
    utrdWords[2] = 0x0fu;
    utrdWords[3] = 0u;
    utrdWords[4] = (uint32_t)(ucdPhys & 0xffffff80ULL);
    utrdWords[5] = (uint32_t)(ucdPhys >> 32);
    utrdWords[6] = ((SM8735_UFS_RSP_OFFSET / 4u) << 16) | (SM8735_UFS_RSP_MAX_BYTES / 4u);
    utrdWords[7] = ((SM8735_UFS_PRDT_OFFSET / 4u) << 16) | ((dataDir == 2u) ? 1u : 0u);

    rc = tb376fcValidateCommand(ctrl, utrdWords, ucd);
    if (rc != TB376FC_UFS_OK) {
        ctrl->cdbRejections++;
        sm8735UfsZero(utrd, 32u);
        sm8735UfsZero(ucd, 1024u);
        return rc;
    }

    rc = tb376fcCheckSmmuFaultFree(ctrl);
    if (rc != TB376FC_UFS_OK) {
        return rc;
    }

    for (i = 0u; i < 8u; ++i) {
        sm8735UfsWriteLe32(utrd + 4u * i, utrdWords[i]);
    }

    if (dataDir == 2u) {
        sm8735UfsZero(ctrl->transferVirt, dataBytes);
        sm8735UfsCacheFlush(mmio, ctrl->transferVirt, ctrl->transferPhys, ctrl->transferBytes);
    }
    sm8735UfsCacheFlush(mmio, ctrl->ctrlVirt, ctrl->ctrlPhys, ctrl->ctrlBytes);
    sm8735UfsDsb(mmio);

    if (mmio->write32(mmio->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLDBR, 1u) != 0) {
        return TB376FC_UFS_ERR_MMIO;
    }
    sm8735UfsDsb(mmio);

    maxPolls = ctrl->ops.slotTimeoutPolls ? ctrl->ops.slotTimeoutPolls : 200000u;
    for (i = 0u; i < maxPolls; ++i) {
        if (mmio->read32(mmio->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLDBR, &dbr) != 0) {
            return TB376FC_UFS_ERR_MMIO;
        }
        if ((dbr & 1u) == 0u) {
            break;
        }
        sm8735UfsUdelay(mmio, 10u);
    }
    if ((dbr & 1u) != 0u) {
        return TB376FC_UFS_ERR_TIMEOUT;
    }

    sm8735UfsDsb(mmio);
    sm8735UfsCacheFlush(mmio, ctrl->ctrlVirt, ctrl->ctrlPhys, ctrl->ctrlBytes);
    if (dataDir == 2u) {
        sm8735UfsCacheFlush(mmio, ctrl->transferVirt, ctrl->transferPhys, ctrl->transferBytes);
    }

    rc = tb376fcCheckSmmuFaultFree(ctrl);
    if (rc != TB376FC_UFS_OK) {
        return rc;
    }

    ocs = sm8735UfsReadLe32(utrd + 8u) & 0xffu;
    if (ocs != 0u) {
        return TB376FC_UFS_ERR_HW;
    }

    return TB376FC_UFS_OK;
}

static inline int tb376fcExecScsi(
    Tb376fcUfsController *ctrl,
    uint8_t lun,
    const uint8_t cdb[16],
    uint32_t readLen,
    uint8_t *outScsiStatus) {
    uint8_t *ucd = ctrl->ctrlVirt + SM8735_UFS_UCD_OFFSET;
    const uint8_t *rsp = ucd + SM8735_UFS_RSP_OFFSET;
    uint32_t dataDir = (readLen > 0u) ? 2u : 0u;
    int rc;

    sm8735UfsZero(ucd, 1024u);
    ucd[0] = 0x01u;
    ucd[1] = (readLen > 0u) ? 0x40u : 0x00u;
    ucd[2] = lun;
    ucd[3] = ctrl->taskTag++;
    sm8735UfsWriteBe32(ucd + 12u, readLen);
    sm8735UfsCopy(ucd + 16u, cdb, 16u);

    rc = tb376fcSubmitSlot0(ctrl, dataDir, readLen);
    if (rc != TB376FC_UFS_OK) {
        return rc;
    }
    if ((rsp[0] & 0x3fu) != 0x21u || rsp[6] != 0x00u) {
        return TB376FC_UFS_ERR_HW;
    }
    if (outScsiStatus) {
        *outScsiStatus = rsp[7];
    }
    return (rsp[7] == 0x00u) ? TB376FC_UFS_OK : TB376FC_UFS_ERR_HW;
}

static inline int tb376fcControllerReadRawBlocks(
    Tb376fcUfsController *ctrl,
    uint64_t physLba,
    uint32_t blockCount) {
    uint8_t cdb[16];
    uint8_t scsiStatus = 0xffu;
    uint32_t readBytes;
    int rc;

    if (!ctrl || !ctrl->extentsSealed || blockCount == 0u || blockCount > TB376FC_UFS_TRANSFER_BLOCKS) {
        return TB376FC_UFS_ERR_ARG;
    }
    if (physLba > UINT32_MAX || !tb376fcExtentRangeAllowed(&ctrl->extents, physLba, blockCount)) {
        ctrl->cdbRejections++;
        return TB376FC_UFS_ERR_RO_REJECTED;
    }

    readBytes = blockCount * TB376FC_UFS_BLOCK_BYTES;
    sm8735UfsZero(cdb, sizeof(cdb));
    cdb[0] = 0x28u;
    sm8735UfsWriteBe32(cdb + 2u, (uint32_t)physLba);
    sm8735UfsWriteBe16(cdb + 7u, (uint16_t)blockCount);

    rc = tb376fcExecScsi(ctrl, 0x00u, cdb, readBytes, &scsiStatus);
    if (rc != TB376FC_UFS_OK) {
        ctrl->readFailures++;
        ctrl->online = false;
        if (!tb376fcControllerQuiesce(ctrl)) {
            tb376fcInvokeQuiescePanic(ctrl);
            return TB376FC_UFS_ERR_QUIESCE_FAILED;
        }
        return rc;
    }

    ctrl->rawBlockReads += blockCount;
    return TB376FC_UFS_OK;
}

static inline int tb376fcReadLogicalBlocks(
    Tb376fcUfsController *ctrl,
    uint64_t logicalBlockStart,
    uint32_t blockCount,
    uint8_t *dst) {
    uint64_t remaining = blockCount;
    uint64_t curLogical = logicalBlockStart;
    size_t dstOff = 0u;
    uint32_t extIdx = 0u;

    if (!ctrl || !ctrl->extents.verified || !dst || blockCount == 0u) {
        return TB376FC_UFS_ERR_ARG;
    }
    if (logicalBlockStart >= ctrl->extents.totalBlocks ||
        remaining > ctrl->extents.totalBlocks - logicalBlockStart) {
        return TB376FC_UFS_ERR_SHNGEXT_BOUNDS;
    }

    while (remaining > 0ULL) {
        const Tb376fcShngextExtent *ext = NULL;
        uint64_t offsetInExt;
        uint64_t availInExt;
        uint32_t chunkBlocks;
        int rc;

        while (extIdx < ctrl->extents.extentCount) {
            const Tb376fcShngextExtent *cand = &ctrl->extents.extents[extIdx];
            if (curLogical >= cand->logicalBlockStart &&
                curLogical - cand->logicalBlockStart < cand->blockCount) {
                ext = cand;
                break;
            }
            ++extIdx;
        }
        if (!ext) {
            return TB376FC_UFS_ERR_SHNGEXT_BOUNDS;
        }

        offsetInExt = curLogical - ext->logicalBlockStart;
        availInExt = ext->blockCount - offsetInExt;
        chunkBlocks = (uint32_t)((remaining < availInExt) ? remaining : availInExt);
        if (chunkBlocks > TB376FC_UFS_TRANSFER_BLOCKS) {
            chunkBlocks = TB376FC_UFS_TRANSFER_BLOCKS;
        }

        rc = tb376fcControllerReadRawBlocks(ctrl, ext->lbaStart + offsetInExt, chunkBlocks);
        if (rc != TB376FC_UFS_OK) {
            return rc;
        }

        sm8735UfsCopy(dst + dstOff, ctrl->transferVirt, (size_t)chunkBlocks * TB376FC_UFS_BLOCK_BYTES);
        dstOff += (size_t)chunkBlocks * TB376FC_UFS_BLOCK_BYTES;
        curLogical += chunkBlocks;
        remaining -= chunkBlocks;
    }

    return TB376FC_UFS_OK;
}

static inline int tb376fcWindowReadSectors(
    Tb376fcUfsController *ctrl,
    uint32_t windowIndex,
    uint64_t startSector,
    uint64_t sectorCount,
    Tb376fcWriteCallerFn writeCaller,
    void *callerCtx,
    uint64_t *outBytesDelivered) {
    Tb376fcUfsWindowState *win;
    uint64_t totalBytes;
    uint64_t delivered = 0ULL;

    if (outBytesDelivered) {
        *outBytesDelivered = 0ULL;
    }
    if (!ctrl || windowIndex >= ctrl->windowCount || !writeCaller) {
        return TB376FC_UFS_ERR_ARG;
    }
    win = &ctrl->windows[windowIndex];
    if (!ctrl->online || !win->online || !win->verifiedSnapshot || !win->vrView.hashes) {
        return TB376FC_UFS_ERR_OFFLINE;
    }
    if (sectorCount == 0ULL || startSector >= win->sectorCount ||
        sectorCount > win->sectorCount - startSector ||
        sectorCount > UINT64_MAX / TB376FC_UFS_SECTOR_BYTES) {
        return TB376FC_UFS_ERR_ARG;
    }

    totalBytes = sectorCount * TB376FC_UFS_SECTOR_BYTES;
    while (delivered < totalBytes) {
        uint64_t reqOff = startSector * TB376FC_UFS_SECTOR_BYTES + delivered;
        uint64_t rem = totalBytes - delivered;
        uint32_t chunkBytes = (rem > TB376FC_UFS_WINDOW_CHUNK_BYTES)
                                  ? TB376FC_UFS_WINDOW_CHUNK_BYTES
                                  : (uint32_t)rem;
        uint64_t reqEnd = reqOff + chunkBytes;
        uint64_t alignedBegin = reqOff & ~((uint64_t)TB376FC_UFS_BLOCK_BYTES - 1ULL);
        uint64_t padding = (TB376FC_UFS_BLOCK_BYTES - (reqEnd & (TB376FC_UFS_BLOCK_BYTES - 1ULL))) &
                           (TB376FC_UFS_BLOCK_BYTES - 1ULL);
        uint64_t windowTail = win->size - reqEnd;
        uint32_t span;
        uint32_t physBlocks;
        uint64_t containerLogicalBlock;
        uint32_t off;
        int rc;

        if (padding > windowTail) {
            padding = windowTail;
        }
        span = (uint32_t)((reqEnd + padding) - alignedBegin);
        physBlocks = (span + TB376FC_UFS_BLOCK_BYTES - 1u) / TB376FC_UFS_BLOCK_BYTES;
        if (span == 0u || span > TB376FC_UFS_TRANSFER_BYTES ||
            physBlocks == 0u || physBlocks > TB376FC_UFS_TRANSFER_BLOCKS) {
            return TB376FC_UFS_ERR_ARG;
        }

        containerLogicalBlock = (win->offset + alignedBegin) / TB376FC_UFS_BLOCK_BYTES;
        rc = tb376fcReadLogicalBlocks(ctrl, containerLogicalBlock, physBlocks, win->verifiedSnapshot);
        if (rc != TB376FC_UFS_OK) {
            if (outBytesDelivered) {
                *outBytesDelivered = delivered;
            }
            return rc;
        }

        for (off = 0u; off < span; off += TB376FC_UFS_BLOCK_BYTES) {
            uint32_t blockLen = (span - off < TB376FC_UFS_BLOCK_BYTES)
                                    ? (span - off)
                                    : TB376FC_UFS_BLOCK_BYTES;
            uint64_t blockIdx = (alignedBegin / TB376FC_UFS_BLOCK_BYTES) + (off / TB376FC_UFS_BLOCK_BYTES);
            if (vr_verify_block(&win->vrView, blockIdx, win->verifiedSnapshot + off, blockLen,
                                ctrl->ops.crypto) != VR_OK) {
                ctrl->integrityFailures++;
                ctrl->online = false;
                win->online = false;
                if (!tb376fcControllerQuiesce(ctrl)) {
                    tb376fcInvokeQuiescePanic(ctrl);
                }
                if (outBytesDelivered) {
                    *outBytesDelivered = delivered;
                }
                return TB376FC_UFS_ERR_BLOCK_INTEGRITY;
            }
            ctrl->verifiedBlocks++;
        }

        if (writeCaller(callerCtx, delivered, win->verifiedSnapshot + (reqOff - alignedBegin), chunkBytes) != 0) {
            if (outBytesDelivered) {
                *outBytesDelivered = delivered;
            }
            return TB376FC_UFS_ERR_IO;
        }
        delivered += chunkBytes;
    }

    if (outBytesDelivered) {
        *outBytesDelivered = delivered;
    }
    return TB376FC_UFS_OK;
}

static inline void tb376fcReleaseWindowResources(Tb376fcUfsController *ctrl, Tb376fcUfsWindowState *win) {
    if (!ctrl || !win) {
        return;
    }
    win->online = false;
    win->active = false;
    if (win->verifiedSnapshot && ctrl->ops.freeMem) {
        ctrl->ops.freeMem(ctrl->ops.ctx, win->verifiedSnapshot, TB376FC_UFS_TRANSFER_BYTES);
        win->verifiedSnapshot = NULL;
    }
    if (win->sealedStorage && ctrl->ops.freeSealedRo) {
        ctrl->ops.freeSealedRo(ctrl->ops.ctx, win->sealedHandle, win->sealedStorage, win->sealedBytes);
        win->sealedStorage = NULL;
        win->sealedHandle = NULL;
        win->sealedBytes = 0u;
    }
}

static inline bool tb376fcControllerStop(Tb376fcUfsController *ctrl) {
    if (!ctrl) {
        return true;
    }
    if (!tb376fcControllerQuiesce(ctrl)) {
        tb376fcInvokeQuiescePanic(ctrl);
        return false;
    }
    return true;
}

static inline void tb376fcControllerDestroy(Tb376fcUfsController *ctrl) {
    uint32_t i;
    if (!ctrl) {
        return;
    }
    if (!tb376fcControllerQuiesce(ctrl)) {
        tb376fcInvokeQuiescePanic(ctrl);
        return;
    }
    for (i = 0u; i < TB376FC_UFS_MAX_WINDOWS; ++i) {
        tb376fcReleaseWindowResources(ctrl, &ctrl->windows[i]);
    }
    if (ctrl->transferVirt && ctrl->ops.freeDma) {
        ctrl->ops.freeDma(ctrl->ops.ctx, ctrl->transferHandle, ctrl->transferVirt, ctrl->transferBytes);
        ctrl->transferVirt = NULL;
        ctrl->transferHandle = NULL;
        ctrl->transferPhys = 0ULL;
        ctrl->transferBytes = 0u;
    }
    if (ctrl->ctrlVirt && ctrl->ops.freeDma) {
        ctrl->ops.freeDma(ctrl->ops.ctx, ctrl->ctrlHandle, ctrl->ctrlVirt, ctrl->ctrlBytes);
        ctrl->ctrlVirt = NULL;
        ctrl->ctrlHandle = NULL;
        ctrl->ctrlPhys = 0ULL;
        ctrl->ctrlBytes = 0u;
    }
}

static inline int tb376fcLoadWindowPolicy(
    Tb376fcUfsController *ctrl,
    const Tb376fcUfsRoConfig *cfg,
    uint32_t windowId,
    const char *winName,
    const char *vrootName,
    const uint8_t *header544) {
    const Tb376fcShngrootEntry *winEnt;
    const Tb376fcShngrootEntry *vrootEnt;
    struct vr_view hdrView;
    uint64_t expectedTableBytes;
    uint64_t totalEnvelopeBytes;
    size_t allocBytes;
    uint64_t vrootBlocks;
    uint64_t startLogicalBlock;
    uint64_t blocksRead = 0ULL;
    uint8_t *buf = NULL;
    void *handle = NULL;
    uint8_t *readTmp = NULL;
    uint8_t actualSha[32];
    uint32_t idx;
    Tb376fcUfsWindowState *win;
    int rc;

    if (!header544 || ctrl->windowCount >= TB376FC_UFS_MAX_WINDOWS) {
        return TB376FC_UFS_ERR_ARG;
    }
    winEnt = tb376fcFindShngrootEntry(&ctrl->manifest, winName, TB376FC_SHNGROOT_FLAG_WINDOW, TB376FC_UFS_SECTOR_BYTES);
    vrootEnt = tb376fcFindShngrootEntry(&ctrl->manifest, vrootName, TB376FC_SHNGROOT_FLAG_OBJECT, TB376FC_UFS_BLOCK_BYTES);
    if (!winEnt || !vrootEnt) {
        return TB376FC_UFS_ERR_SHNGROOT_FORMAT;
    }
    if ((winEnt->size % TB376FC_UFS_SECTOR_BYTES) != 0ULL) {
        return TB376FC_UFS_ERR_SHNGROOT_FORMAT;
    }

    sm8735UfsZero(&hdrView, sizeof(hdrView));
    if (vr_open_header(header544, VR_HEADER_BYTES + VR_SIGNATURE_BYTES, cfg->trustedKey,
                       cfg->minimumGeneration ? cfg->minimumGeneration : 1ULL,
                       ctrl->ops.crypto, &hdrView) != VR_OK) {
        return TB376FC_UFS_ERR_VROOT;
    }
    if (hdrView.image_bytes != winEnt->size ||
        hdrView.block_count > (UINT64_MAX - VR_HEADER_BYTES - VR_SIGNATURE_BYTES) / 32ULL) {
        return TB376FC_UFS_ERR_VROOT;
    }

    expectedTableBytes = hdrView.block_count * 32ULL;
    totalEnvelopeBytes = (uint64_t)(VR_HEADER_BYTES + VR_SIGNATURE_BYTES) + expectedTableBytes;
    if (vrootEnt->size != expectedTableBytes && vrootEnt->size != totalEnvelopeBytes) {
        return TB376FC_UFS_ERR_VROOT;
    }
    if (totalEnvelopeBytes > SIZE_MAX - 4096u) {
        return TB376FC_UFS_ERR_NOMEM;
    }
    allocBytes = ((size_t)totalEnvelopeBytes + 4095u) & ~(size_t)4095u;

    vrootBlocks = (vrootEnt->size + TB376FC_UFS_BLOCK_BYTES - 1ULL) / TB376FC_UFS_BLOCK_BYTES;
    startLogicalBlock = vrootEnt->offset / TB376FC_UFS_BLOCK_BYTES;
    if (vrootBlocks > ctrl->extents.totalBlocks ||
        startLogicalBlock > ctrl->extents.totalBlocks - vrootBlocks) {
        return TB376FC_UFS_ERR_SHNGEXT_BOUNDS;
    }

    if (ctrl->ops.allocSealedRo(ctrl->ops.ctx, allocBytes, &buf, &handle) != 0 || !buf) {
        return TB376FC_UFS_ERR_NOMEM;
    }
    sm8735UfsZero(buf, allocBytes);

    readTmp = (uint8_t *)ctrl->ops.allocZero(ctrl->ops.ctx, TB376FC_UFS_TRANSFER_BYTES);
    if (!readTmp) {
        ctrl->ops.freeSealedRo(ctrl->ops.ctx, handle, buf, allocBytes);
        return TB376FC_UFS_ERR_NOMEM;
    }

    size_t writeOffset = (vrootEnt->size == expectedTableBytes)
                             ? (size_t)(VR_HEADER_BYTES + VR_SIGNATURE_BYTES)
                             : 0u;
    if (vrootEnt->size == expectedTableBytes) {
        sm8735UfsCopy(buf, header544, VR_HEADER_BYTES + VR_SIGNATURE_BYTES);
    }

    uint64_t bytesCopied = 0ULL;
    while (blocksRead < vrootBlocks) {
        uint64_t remBlocks = vrootBlocks - blocksRead;
        uint32_t chunkBlocks = (remBlocks > TB376FC_UFS_TRANSFER_BLOCKS)
                                   ? TB376FC_UFS_TRANSFER_BLOCKS
                                   : (uint32_t)remBlocks;
        uint64_t remBytes = vrootEnt->size - bytesCopied;
        size_t chunkCopy = (size_t)chunkBlocks * TB376FC_UFS_BLOCK_BYTES;
        if ((uint64_t)chunkCopy > remBytes) {
            chunkCopy = (size_t)remBytes;
        }
        rc = tb376fcReadLogicalBlocks(ctrl, startLogicalBlock + blocksRead, chunkBlocks, readTmp);
        if (rc != TB376FC_UFS_OK) {
            ctrl->ops.freeMem(ctrl->ops.ctx, readTmp, TB376FC_UFS_TRANSFER_BYTES);
            ctrl->ops.freeSealedRo(ctrl->ops.ctx, handle, buf, allocBytes);
            return rc;
        }
        sm8735UfsCopy(buf + writeOffset + (size_t)bytesCopied, readTmp, chunkCopy);
        bytesCopied += chunkCopy;
        blocksRead += chunkBlocks;
    }
    ctrl->ops.freeMem(ctrl->ops.ctx, readTmp, TB376FC_UFS_TRANSFER_BYTES);

    if (!ctrl->ops.crypto->sha256(buf + writeOffset, (size_t)vrootEnt->size, actualSha) ||
        !tb376fcConstTimeEq(actualSha, vrootEnt->sha256, 32u)) {
        ctrl->ops.freeSealedRo(ctrl->ops.ctx, handle, buf, allocBytes);
        return TB376FC_UFS_ERR_SHNGROOT_HASH;
    }

    if (vrootEnt->size == totalEnvelopeBytes &&
        !tb376fcConstTimeEq(buf, header544, VR_HEADER_BYTES + VR_SIGNATURE_BYTES)) {
        ctrl->ops.freeSealedRo(ctrl->ops.ctx, handle, buf, allocBytes);
        return TB376FC_UFS_ERR_VROOT;
    }

    if (ctrl->ops.sealRo(ctrl->ops.ctx, handle, buf, allocBytes) != 0) {
        ctrl->ops.freeSealedRo(ctrl->ops.ctx, handle, buf, allocBytes);
        return TB376FC_UFS_ERR_VROOT;
    }

    idx = ctrl->windowCount;
    win = &ctrl->windows[idx];
    sm8735UfsZero(win, sizeof(*win));
    win->sealedStorage = buf;
    win->sealedHandle = handle;
    win->sealedBytes = allocBytes;
    win->envelopeBytes = (size_t)totalEnvelopeBytes;

    if (vr_open(buf, (size_t)totalEnvelopeBytes, cfg->trustedKey,
                cfg->minimumGeneration ? cfg->minimumGeneration : 1ULL,
                ctrl->ops.crypto, &win->vrView) != VR_OK ||
        win->vrView.image_bytes != winEnt->size ||
        win->vrView.block_count != hdrView.block_count ||
        !tb376fcConstTimeEq(win->vrView.volume_uuid, hdrView.volume_uuid, 16u)) {
        tb376fcReleaseWindowResources(ctrl, win);
        return TB376FC_UFS_ERR_VROOT;
    }

    win->verifiedSnapshot = (uint8_t *)ctrl->ops.allocZero(ctrl->ops.ctx, TB376FC_UFS_TRANSFER_BYTES);
    if (!win->verifiedSnapshot) {
        tb376fcReleaseWindowResources(ctrl, win);
        return TB376FC_UFS_ERR_NOMEM;
    }

    win->windowId = windowId;
    sm8735UfsCopy(win->name, winEnt->name, 32u);
    win->offset = winEnt->offset;
    win->size = winEnt->size;
    win->sectorCount = winEnt->size / TB376FC_UFS_SECTOR_BYTES;
    win->active = true;
    win->online = true;
    ctrl->windowCount++;
    return TB376FC_UFS_OK;
}

static inline int tb376fcControllerInit(
    Tb376fcUfsController *ctrl,
    const Tb376fcUfsRoPlatformOps *ops,
    const Tb376fcUfsRoConfig *cfg) {
    uint32_t minAddrBits;
    uint64_t dmaLimit;
    uint64_t physMask;
    uint32_t val = 0u;
    uint32_t i;
    uint8_t cdb[16];
    uint8_t scsiStatus = 0xffu;
    uint32_t qval = 0u;
    uint8_t *ucd;
    const uint8_t *rsp;
    uint64_t gptSig;
    uint32_t hdrSize;
    uint32_t hdrCrcExpected;
    uint32_t hdrCrcActual;
    uint64_t myLba;
    uint64_t partEntryLba;
    uint32_t numEntries;
    uint32_t entrySize;
    uint32_t entriesCrcExpected;
    uint32_t entriesCrc;
    uint32_t entryTotalBytes;
    uint32_t sectorsToRead;
    uint32_t s;
    uint8_t zeros4[4];
    bool userdataFound = false;
    uint64_t gptUserdataFirst = 0ULL;
    uint64_t gptUserdataLast = 0ULL;
    uint8_t *block0 = NULL;
    int rc;

    if (!ctrl || !ops || !cfg) {
        return TB376FC_UFS_ERR_ARG;
    }
    sm8735UfsZero(ctrl, sizeof(*ctrl));
    sm8735UfsZero(zeros4, sizeof(zeros4));
    ctrl->ops = *ops;
    ctrl->taskTag = 1u;

    if (!ops->mmio.read32 || !ops->mmio.write32 || !ops->crypto ||
        !ops->crypto->sha256 || !ops->crypto->rsa3072_sha256 ||
        !ops->allocDma || !ops->freeDma || !ops->allocSealedRo ||
        !ops->sealRo || !ops->freeSealedRo || !ops->allocZero || !ops->freeMem ||
        !cfg->trustedKey || !cfg->shngext1Blob ||
        cfg->windowMask == 0u || (cfg->windowMask & ~TB376FC_UFS_WINDOW_ALL) != 0u) {
        return TB376FC_UFS_ERR_ARG;
    }
    if ((cfg->windowMask & TB376FC_UFS_WINDOW_OS) != 0u && !cfg->osManifestHeader) {
        return TB376FC_UFS_ERR_ARG;
    }
    if ((cfg->windowMask & TB376FC_UFS_WINDOW_SYSTEMOS) != 0u && !cfg->systemOsManifestHeader) {
        return TB376FC_UFS_ERR_ARG;
    }

    rc = tb376fcParseAndVerifyShngext1(cfg->shngext1Blob, cfg->shngext1Bytes, cfg->trustedKey,
                                       ops->crypto, &ctrl->extents);
    if (rc != TB376FC_UFS_OK) {
        return rc;
    }

    if (sm8735UfsRunStageU0(&ops->mmio, &ctrl->u0) != SM8735_UFS_OK) {
        ctrl->initFailStep = 1u;
        return TB376FC_UFS_ERR_HW;
    }
    rc = tb376fcSnapshotSmmuFull(&ops->mmio, &ctrl->u0.smmu, &ctrl->smmuFull);
    if (rc != TB376FC_UFS_OK) {
        ctrl->initFailStep = 2u;
        return rc;
    }
    if (!ctrl->u0.hc.probed || !ctrl->u0.hc.hceEnabled || !ctrl->u0.hc.devicePresent ||
        ctrl->u0.hc.mcqActive || ctrl->u0.hc.capLsdbsUnsupported || !ctrl->u0.hc.sdbIdle ||
        !ctrl->u0.smmu.planValid || !ctrl->u0.hc.u0TakeoverReady) {
        ctrl->initFailStep = 3u;
        return TB376FC_UFS_ERR_HW;
    }

    minAddrBits = sm8735UfsMin3U32(ctrl->u0.smmu.oasBits, ctrl->u0.smmu.iasBits, ctrl->u0.smmu.ubsBits);
    if (!ctrl->u0.hc.cap64 && minAddrBits > 32u) {
        minAddrBits = 32u;
    }
    if (minAddrBits < 32u) {
        ctrl->initFailStep = 4u;
        return TB376FC_UFS_ERR_SMMU;
    }
    dmaLimit = (minAddrBits >= 64u) ? UINT64_MAX : ((UINT64_C(1) << minAddrBits) - 1ULL);
    uint32_t maskBits = (minAddrBits > 36u) ? 36u : minAddrBits;
    physMask = ((UINT64_C(1) << maskBits) - 1ULL) & ~UINT64_C(0xfff);

    if (ops->allocDma(ops->ctx, TB376FC_UFS_CTRL_BYTES, physMask,
                      &ctrl->ctrlVirt, &ctrl->ctrlPhys, &ctrl->ctrlHandle) != 0) {
        ctrl->initFailStep = 5u;
        return TB376FC_UFS_ERR_NOMEM;
    }
    ctrl->ctrlBytes = TB376FC_UFS_CTRL_BYTES;

    if (ops->allocDma(ops->ctx, TB376FC_UFS_TRANSFER_BYTES, physMask,
                      &ctrl->transferVirt, &ctrl->transferPhys, &ctrl->transferHandle) != 0) {
        ctrl->initFailStep = 5u;
        tb376fcControllerDestroy(ctrl);
        return TB376FC_UFS_ERR_NOMEM;
    }
    ctrl->transferBytes = TB376FC_UFS_TRANSFER_BYTES;

    if (!ctrl->ctrlVirt || !ctrl->transferVirt || ctrl->ctrlPhys == 0ULL || ctrl->transferPhys == 0ULL ||
        (ctrl->ctrlPhys & 0x3ffULL) != 0ULL || (ctrl->transferPhys & 0xfffULL) != 0ULL ||
        ctrl->ctrlPhys > UINT64_MAX - ctrl->ctrlBytes ||
        ctrl->transferPhys > UINT64_MAX - ctrl->transferBytes ||
        (ctrl->ctrlPhys + ctrl->ctrlBytes - 1ULL) > dmaLimit ||
        (ctrl->transferPhys + ctrl->transferBytes - 1ULL) > dmaLimit ||
        !(ctrl->ctrlPhys + ctrl->ctrlBytes <= ctrl->transferPhys ||
          ctrl->transferPhys + ctrl->transferBytes <= ctrl->ctrlPhys)) {
        ctrl->initFailStep = 5u;
        tb376fcControllerDestroy(ctrl);
        return TB376FC_UFS_ERR_DMA;
    }

    ctrl->smmuProgRc = sm8735UfsProgramSmmuBypass(&ops->mmio, &ctrl->u0.smmu);
    if (ctrl->smmuProgRc != SM8735_UFS_OK) {
        ctrl->initFailStep = 6u;
        tb376fcControllerDestroy(ctrl);
        return TB376FC_UFS_ERR_SMMU;
    }
    ctrl->smmuProgrammed = true;
    ctrl->gr1Base = ctrl->u0.smmu.pageSize;
    ctrl->cbBase = ((uint64_t)ctrl->u0.smmu.globalPages + (uint32_t)ctrl->u0.smmu.targetBank) *
                   ctrl->u0.smmu.pageSize;

    /* Clear any sticky pre-existing ABL/UEFI CB_FSR fault bits on our newly bypassed bank before DMA begins. */
    if (ops->mmio.read32(ops->mmio.ctx, SM8735_APPS_SMMU_BASE + ctrl->cbBase + SM8735_SMMU_CB_FSR_OFF,
                         &ctrl->initialCbFsr) == 0 &&
        (ctrl->initialCbFsr & TB376FC_SMMU_CB_FSR_FAULT_MASK) != 0u && ops->mmio.write32) {
        (void)ops->mmio.write32(ops->mmio.ctx, SM8735_APPS_SMMU_BASE + ctrl->cbBase + SM8735_SMMU_CB_FSR_OFF,
                                ctrl->initialCbFsr & TB376FC_SMMU_CB_FSR_FAULT_MASK);
        sm8735UfsDsb(&ops->mmio);
    }

    rc = tb376fcCheckSmmuFaultFree(ctrl);
    if (rc != TB376FC_UFS_OK) {
        ctrl->initFailStep = 7u;
        tb376fcControllerDestroy(ctrl);
        return rc;
    }

    ctrl->hcTouched = true;
    if (ops->mmio.read32(ops->mmio.ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLRSR, &val) != 0) {
        tb376fcControllerDestroy(ctrl);
        return TB376FC_UFS_ERR_MMIO;
    }
    if ((val & 1u) != 0u) {
        if (ops->mmio.write32(ops->mmio.ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLRSR, 0u) != 0) {
            tb376fcControllerDestroy(ctrl);
            return TB376FC_UFS_ERR_MMIO;
        }
        sm8735UfsDsb(&ops->mmio);
        for (i = 0u; i < 10000u; ++i) {
            if (ops->mmio.read32(ops->mmio.ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLRSR, &val) != 0) {
                tb376fcControllerDestroy(ctrl);
                return TB376FC_UFS_ERR_MMIO;
            }
            if ((val & 1u) == 0u) {
                break;
            }
            sm8735UfsUdelay(&ops->mmio, 10u);
        }
        if ((val & 1u) != 0u) {
            tb376fcControllerDestroy(ctrl);
            return TB376FC_UFS_ERR_TIMEOUT;
        }
    }

    sm8735UfsZero(ctrl->ctrlVirt, ctrl->ctrlBytes);
    sm8735UfsCacheFlush(&ops->mmio, ctrl->ctrlVirt, ctrl->ctrlPhys, ctrl->ctrlBytes);
    sm8735UfsDsb(&ops->mmio);

    if (ops->mmio.write32(ops->mmio.ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLBA,
                          (uint32_t)(ctrl->ctrlPhys & 0xfffffc00ULL)) != 0 ||
        ops->mmio.write32(ops->mmio.ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLBAU,
                          (uint32_t)(ctrl->ctrlPhys >> 32)) != 0) {
        tb376fcControllerDestroy(ctrl);
        return TB376FC_UFS_ERR_MMIO;
    }
    sm8735UfsDsb(&ops->mmio);

    if (ops->mmio.write32(ops->mmio.ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLRSR, 1u) != 0) {
        tb376fcControllerDestroy(ctrl);
        return TB376FC_UFS_ERR_MMIO;
    }
    sm8735UfsDsb(&ops->mmio);

    for (i = 0u; i < 10000u; ++i) {
        if (ops->mmio.read32(ops->mmio.ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_HCS, &val) != 0) {
            tb376fcControllerDestroy(ctrl);
            return TB376FC_UFS_ERR_MMIO;
        }
        if ((val & 0x2u) != 0u) {
            break;
        }
        sm8735UfsUdelay(&ops->mmio, 10u);
    }
    if ((val & 0x2u) == 0u) {
        tb376fcControllerDestroy(ctrl);
        return TB376FC_UFS_ERR_TIMEOUT;
    }

    if ((val & 0x8u) != 0u) {
        uint32_t isVal = 0u;
        uint32_t arg2 = 0xffu;
        (void)ops->mmio.write32(ops->mmio.ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_IS, 0x404u);
        sm8735UfsDsb(&ops->mmio);
        if (ops->mmio.write32(ops->mmio.ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UICCMDARG1, 0u) == 0 &&
            ops->mmio.write32(ops->mmio.ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UICCMDARG2, 0u) == 0 &&
            ops->mmio.write32(ops->mmio.ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UICCMDARG3, 0u) == 0 &&
            ops->mmio.write32(ops->mmio.ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UICCMD,
                              SM8735_UFS_UIC_DME_HIBERNATE_EXIT) == 0) {
            sm8735UfsDsb(&ops->mmio);
            for (i = 0u; i < 10000u; ++i) {
                if (ops->mmio.read32(ops->mmio.ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_IS, &isVal) != 0) {
                    break;
                }
                if ((isVal & 0x400u) != 0u) {
                    (void)ops->mmio.read32(ops->mmio.ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UICCMDARG2, &arg2);
                    break;
                }
                sm8735UfsUdelay(&ops->mmio, 10u);
            }
            (void)ops->mmio.write32(ops->mmio.ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_IS, 0x404u);
            sm8735UfsDsb(&ops->mmio);
        }
        (void)arg2;
    }

    ucd = ctrl->ctrlVirt + SM8735_UFS_UCD_OFFSET;
    rsp = ucd + SM8735_UFS_RSP_OFFSET;

    sm8735UfsZero(ucd, 1024u);
    ucd[0] = 0x00u;
    ucd[3] = ctrl->taskTag++;
    rc = tb376fcSubmitSlot0(ctrl, 0u, 0u);
    if (rc != TB376FC_UFS_OK || (rsp[0] & 0x3fu) != 0x20u || rsp[6] != 0x00u) {
        tb376fcControllerDestroy(ctrl);
        return (rc != TB376FC_UFS_OK) ? rc : TB376FC_UFS_ERR_HW;
    }

    sm8735UfsZero(ucd, 1024u);
    ucd[0] = 0x16u;
    ucd[3] = ctrl->taskTag++;
    ucd[5] = 0x01u;
    ucd[12] = 0x03u;
    ucd[13] = 0x02u;
    rc = tb376fcSubmitSlot0(ctrl, 0u, 0u);
    if (rc == TB376FC_UFS_OK && (rsp[0] & 0x3fu) == 0x36u && rsp[6] == 0x00u) {
        qval = sm8735UfsReadBe32(rsp + 20u);
        ctrl->currentPowerMode = (uint8_t)(qval & 0xffu);
        if (ctrl->currentPowerMode == 0x33u) {
            sm8735UfsZero(cdb, sizeof(cdb));
            cdb[0] = 0x1bu;
            cdb[4] = 0x10u;
            rc = tb376fcExecScsi(ctrl, 0xd0u, cdb, 0u, &scsiStatus);
            if (rc != TB376FC_UFS_OK) {
                tb376fcControllerDestroy(ctrl);
                return rc;
            }
            sm8735UfsZero(ucd, 1024u);
            ucd[0] = 0x16u;
            ucd[3] = ctrl->taskTag++;
            ucd[5] = 0x01u;
            ucd[12] = 0x03u;
            ucd[13] = 0x02u;
            if (tb376fcSubmitSlot0(ctrl, 0u, 0u) == TB376FC_UFS_OK &&
                (rsp[0] & 0x3fu) == 0x36u && rsp[6] == 0x00u) {
                ctrl->currentPowerMode = (uint8_t)(sm8735UfsReadBe32(rsp + 20u) & 0xffu);
            }
        }
    }

    sm8735UfsZero(cdb, sizeof(cdb));
    cdb[0] = 0x00u;
    rc = tb376fcExecScsi(ctrl, 0x00u, cdb, 0u, &scsiStatus);
    if (rc == TB376FC_UFS_ERR_HW && scsiStatus == 0x02u) {
        rc = tb376fcExecScsi(ctrl, 0x00u, cdb, 0u, &scsiStatus);
    }

    sm8735UfsZero(cdb, sizeof(cdb));
    cdb[0] = 0x12u;
    cdb[4] = 36u;
    rc = tb376fcExecScsi(ctrl, 0x00u, cdb, 36u, &scsiStatus);
    if (rc != TB376FC_UFS_OK) {
        tb376fcControllerDestroy(ctrl);
        return rc;
    }

    sm8735UfsZero(cdb, sizeof(cdb));
    cdb[0] = 0x25u;
    rc = tb376fcExecScsi(ctrl, 0x00u, cdb, 8u, &scsiStatus);
    if (rc != TB376FC_UFS_OK) {
        tb376fcControllerDestroy(ctrl);
        return rc;
    }
    ctrl->lastLba = (uint64_t)sm8735UfsReadBe32(ctrl->transferVirt + 0u);
    ctrl->blockSize = sm8735UfsReadBe32(ctrl->transferVirt + 4u);
    if (ctrl->lastLba == 0xffffffffULL) {
        sm8735UfsZero(cdb, sizeof(cdb));
        cdb[0] = 0x9eu;
        cdb[1] = 0x10u;
        sm8735UfsWriteBe32(cdb + 10u, 32u);
        rc = tb376fcExecScsi(ctrl, 0x00u, cdb, 32u, &scsiStatus);
        if (rc != TB376FC_UFS_OK) {
            tb376fcControllerDestroy(ctrl);
            return rc;
        }
        ctrl->lastLba = sm8735UfsReadBe64(ctrl->transferVirt + 0u);
        ctrl->blockSize = sm8735UfsReadBe32(ctrl->transferVirt + 8u);
    }
    if (ctrl->blockSize != TB376FC_UFS_BLOCK_BYTES || ctrl->lastLba < ctrl->extents.userdataLastLba) {
        tb376fcControllerDestroy(ctrl);
        return TB376FC_UFS_ERR_GPT;
    }

    sm8735UfsZero(cdb, sizeof(cdb));
    cdb[0] = 0x28u;
    sm8735UfsWriteBe32(cdb + 2u, 1u);
    sm8735UfsWriteBe16(cdb + 7u, 1u);
    rc = tb376fcExecScsi(ctrl, 0x00u, cdb, TB376FC_UFS_BLOCK_BYTES, &scsiStatus);
    if (rc != TB376FC_UFS_OK) {
        tb376fcControllerDestroy(ctrl);
        return rc;
    }

    gptSig = sm8735UfsReadLe64(ctrl->transferVirt + 0u);
    hdrSize = sm8735UfsReadLe32(ctrl->transferVirt + 12u);
    hdrCrcExpected = sm8735UfsReadLe32(ctrl->transferVirt + 16u);
    myLba = sm8735UfsReadLe64(ctrl->transferVirt + 24u);
    partEntryLba = sm8735UfsReadLe64(ctrl->transferVirt + 72u);
    numEntries = sm8735UfsReadLe32(ctrl->transferVirt + 80u);
    entrySize = sm8735UfsReadLe32(ctrl->transferVirt + 84u);
    entriesCrcExpected = sm8735UfsReadLe32(ctrl->transferVirt + 88u);

    if (gptSig != 0x5452415020494645ULL || hdrSize < 92u || hdrSize > TB376FC_UFS_BLOCK_BYTES ||
        myLba != 1ULL || partEntryLba != 2ULL || entrySize != 128u ||
        numEntries <= SM8735_USERDATA_PART_INDEX || numEntries > 128u) {
        tb376fcControllerDestroy(ctrl);
        return TB376FC_UFS_ERR_GPT;
    }

    hdrCrcActual = 0xffffffffu;
    hdrCrcActual = sm8735UfsCrc32Update(hdrCrcActual, ctrl->transferVirt, 16u);
    hdrCrcActual = sm8735UfsCrc32Update(hdrCrcActual, zeros4, 4u);
    hdrCrcActual = sm8735UfsCrc32Update(hdrCrcActual, ctrl->transferVirt + 20u, hdrSize - 20u);
    hdrCrcActual ^= 0xffffffffu;
    if (hdrCrcActual != hdrCrcExpected) {
        tb376fcControllerDestroy(ctrl);
        return TB376FC_UFS_ERR_GPT;
    }

    entryTotalBytes = numEntries * entrySize;
    sectorsToRead = (entryTotalBytes + TB376FC_UFS_BLOCK_BYTES - 1u) / TB376FC_UFS_BLOCK_BYTES;
    entriesCrc = 0xffffffffu;
    for (s = 0u; s < sectorsToRead; ++s) {
        uint32_t offsetInArray = s * TB376FC_UFS_BLOCK_BYTES;
        uint32_t chunk = entryTotalBytes - offsetInArray;
        uint32_t entriesInSector;
        uint32_t e;
        if (chunk > TB376FC_UFS_BLOCK_BYTES) {
            chunk = TB376FC_UFS_BLOCK_BYTES;
        }
        sm8735UfsZero(cdb, sizeof(cdb));
        cdb[0] = 0x28u;
        sm8735UfsWriteBe32(cdb + 2u, 2u + s);
        sm8735UfsWriteBe16(cdb + 7u, 1u);
        rc = tb376fcExecScsi(ctrl, 0x00u, cdb, TB376FC_UFS_BLOCK_BYTES, &scsiStatus);
        if (rc != TB376FC_UFS_OK) {
            tb376fcControllerDestroy(ctrl);
            return rc;
        }
        entriesCrc = sm8735UfsCrc32Update(entriesCrc, ctrl->transferVirt, chunk);
        entriesInSector = chunk / entrySize;
        for (e = 0u; e < entriesInSector; ++e) {
            uint32_t globalIdx = (offsetInArray / entrySize) + e;
            if (globalIdx == SM8735_USERDATA_PART_INDEX) {
                const uint8_t *ent = ctrl->transferVirt + e * entrySize;
                gptUserdataFirst = sm8735UfsReadLe64(ent + 32u);
                gptUserdataLast = sm8735UfsReadLe64(ent + 40u);
                userdataFound = sm8735UfsUtf16NameEquals(ent + 56u, "userdata");
            }
        }
    }
    entriesCrc ^= 0xffffffffu;
    if (entriesCrc != entriesCrcExpected || !userdataFound ||
        gptUserdataFirst != SM8735_USERDATA_FIRST_LBA ||
        gptUserdataLast != SM8735_USERDATA_LAST_LBA) {
        tb376fcControllerDestroy(ctrl);
        return TB376FC_UFS_ERR_GPT;
    }

    ctrl->extentsSealed = true;

    block0 = (uint8_t *)ops->allocZero(ops->ctx, TB376FC_SHNGROOT_HEADER_BYTES);
    if (!block0) {
        tb376fcControllerDestroy(ctrl);
        return TB376FC_UFS_ERR_NOMEM;
    }
    rc = tb376fcReadLogicalBlocks(ctrl, 0ULL, 1u, block0);
    if (rc != TB376FC_UFS_OK) {
        ops->freeMem(ops->ctx, block0, TB376FC_SHNGROOT_HEADER_BYTES);
        tb376fcControllerDestroy(ctrl);
        return rc;
    }
    rc = tb376fcParseShngrootV2(block0, TB376FC_SHNGROOT_HEADER_BYTES,
                                ctrl->extents.shngrootHeaderSha256,
                                ctrl->extents.containerBytes,
                                ops->crypto, &ctrl->manifest);
    ops->freeMem(ops->ctx, block0, TB376FC_SHNGROOT_HEADER_BYTES);
    if (rc != TB376FC_UFS_OK) {
        tb376fcControllerDestroy(ctrl);
        return rc;
    }

    if ((cfg->windowMask & TB376FC_UFS_WINDOW_OS) != 0u) {
        rc = tb376fcLoadWindowPolicy(ctrl, cfg, TB376FC_UFS_WINDOW_OS,
                                     "OS", "OS.vroot", cfg->osManifestHeader);
        if (rc != TB376FC_UFS_OK) {
            tb376fcControllerDestroy(ctrl);
            return rc;
        }
    }
    if ((cfg->windowMask & TB376FC_UFS_WINDOW_SYSTEMOS) != 0u) {
        rc = tb376fcLoadWindowPolicy(ctrl, cfg, TB376FC_UFS_WINDOW_SYSTEMOS,
                                     "SystemOS", "SystemOS.vroot", cfg->systemOsManifestHeader);
        if (rc != TB376FC_UFS_OK) {
            tb376fcControllerDestroy(ctrl);
            return rc;
        }
    }

    ctrl->online = true;
    return TB376FC_UFS_OK;
}

#ifdef __cplusplus
}
#endif

#endif
