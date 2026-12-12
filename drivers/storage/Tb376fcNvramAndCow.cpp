// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735 / TUNAP)
// TB376FC — iPadOS 27.0.1 (24A446) XNU Kernel Driver:
//   Part A: Non-destructive RAM-backed CHRP/Apple 8 KiB Multi-Bank IONVRAMController
//   Part B: Crash-consistent 4 KiB Copy-on-Write Block Overlay + CRC32C Log Engine

#include "Tb376fcNvramAndCow.h"

#ifdef TB376FC_NVRAM_HOST_TEST
#include <cstring>
#else
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/nvram/IONVRAMController.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSNumber.h>
#include <pexpert/pexpert.h>
#include <string.h>
#endif

static_assert(sizeof(Tb376fcChrpNvramHeader) == 16U, "CHRP NVRAM header must be 16 bytes");
static_assert(sizeof(Tb376fcAppleNvramHeader) == 32U, "Apple NVRAM header must be 32 bytes");
static_assert(offsetof(Tb376fcAppleNvramHeader, generation) == 20U, "Apple NVRAM Adler-32 starts at offset 20");
static_assert(sizeof(Tb376fcNvramSnapshotHeader) == 32U, "NVRAM snapshot header must be 32 bytes");
static_assert(sizeof(Tb376fcCowLogHeader) == 64U, "CoW log header must be 64 bytes");
static_assert(sizeof(Tb376fcCowLogWriteRecord) == 32U, "CoW write record header must be 32 bytes");
static_assert(sizeof(Tb376fcCowLogDiscardRecord) == 32U, "CoW discard record must be 32 bytes");
static_assert(sizeof(Tb376fcCowLogCommitRecord) == 32U, "CoW commit record must be 32 bytes");

extern "C" {

volatile uint32_t tb376fc_nvram_boot_mode         = TB376FC_NVRAM_MODE_OFF;
volatile uint32_t tb376fc_cow_boot_mode           = TB376FC_NVRAM_MODE_OFF;
volatile int      tb376fc_nvram_last_probe_rc     = TB376FC_NVRAM_ERR_DISABLED;
volatile uint32_t tb376fc_nvram_sync_count        = 0U;
volatile uint32_t tb376fc_nvram_active_generation = 0U;
volatile uint32_t tb376fc_nvram_ufs_write_count   = 0U; // Strictly 0 forever
volatile uint32_t tb376fc_cow_dirty_blocks        = 0U;
volatile uint64_t tb376fc_cow_committed_tx_seq    = 0ULL;

} // extern "C"

namespace {

struct Crc32cTable {
    uint32_t entries[256];
    constexpr Crc32cTable() : entries{} {
        for (uint32_t i = 0U; i < 256U; ++i) {
            uint32_t c = i;
            for (unsigned b = 0U; b < 8U; ++b) {
                c = (c & 1U) ? ((c >> 1U) ^ 0x82F63B78U) : (c >> 1U);
            }
            entries[i] = c;
        }
    }
};

constexpr Crc32cTable kCrc32cTable{};

bool rangesOverlap(uint64_t aStart, uint64_t aLen, uint64_t bStart, uint64_t bEnd) {
    if (aLen == 0ULL) {
        return (aStart >= bStart && aStart < bEnd);
    }
    const uint64_t aEndMinus1 = aStart + (aLen - 1ULL);
    return (aStart < bEnd) && (aEndMinus1 >= bStart);
}

size_t cstrLenBounded(const char *s, size_t maxLen) {
    if (!s) return 0U;
    size_t n = 0U;
    while (n < maxLen && s[n] != '\0') {
        ++n;
    }
    return n;
}

bool validNvramKey(const char *key, size_t *outKeyLen) {
    if (!key || key[0] == '\0') return false;
    size_t klen = 0U;
    while (key[klen] != '\0') {
        if (key[klen] == '=' || klen >= 512U) {
            return false;
        }
        ++klen;
    }
    if (outKeyLen) *outKeyLen = klen;
    return true;
}

void writeChrpHeader(uint8_t *dst, uint8_t sig, uint16_t totalBytes, const char *nameStr) {
    Tb376fcChrpNvramHeader hdr{};
    hdr.sig = sig;
    hdr.cksum = 0U;
    hdr.lenBlocks16 = static_cast<uint16_t>(totalBytes / TB376FC_NVRAM_BLOCK_UNIT);
    const size_t nlen = cstrLenBounded(nameStr, sizeof(hdr.name));
    if (nlen > 0U) {
        memcpy(hdr.name, nameStr, nlen);
    }
    hdr.cksum = tb376fc_nvram_chrp_checksum(&hdr);
    memcpy(dst, &hdr, sizeof(hdr));
}

int detectAppleHeaderVersion(const uint8_t *buf, uint32_t *outGen) {
    if (!buf) return TB376FC_NVRAM_VER_UNKNOWN;
    Tb376fcAppleNvramHeader ah{};
    memcpy(&ah, buf, sizeof(ah));
    if (ah.chrp.sig == 0x00U || ah.chrp.sig == 0xFFU) {
        return TB376FC_NVRAM_VER_UNKNOWN;
    }
    if (ah.chrp.lenBlocks16 != (TB376FC_NVRAM_APPLE_HDR_BYTES / TB376FC_NVRAM_BLOCK_UNIT)) {
        return TB376FC_NVRAM_VER_UNKNOWN;
    }
    if (tb376fc_nvram_chrp_checksum(&ah.chrp) != ah.chrp.cksum) {
        return TB376FC_NVRAM_VER_UNKNOWN;
    }
    int ver = TB376FC_NVRAM_VER_UNKNOWN;
    if (memcmp(ah.chrp.name, "nvram", 5U) == 0) {
        ver = TB376FC_NVRAM_VER_1;
    } else if (memcmp(ah.chrp.name, "2nvram", 6U) == 0) {
        ver = TB376FC_NVRAM_VER_2;
    }
    if (ver != TB376FC_NVRAM_VER_UNKNOWN && outGen) {
        *outGen = ah.generation;
    }
    return ver;
}

uint32_t measureRegionUsedBytes(const uint8_t *region, uint32_t regionSize) {
    uint32_t pos = 0U;
    while (pos < regionSize && region[pos] != '\0' && region[pos] != 0xFFU) {
        uint32_t end = pos;
        while (end < regionSize && region[end] != '\0') {
            ++end;
        }
        if (end >= regionSize) {
            return regionSize;
        }
        pos = end + 1U;
    }
    return pos;
}

int writeKeyValListToRegion(uint8_t *region, uint32_t regionSize,
                            const Tb376fcNvramKeyVal *vars, size_t count) {
    memset(region, 0, regionSize);
    if (!vars || count == 0U) {
        return TB376FC_NVRAM_OK;
    }
    uint32_t cursor = 0U;
    for (size_t i = 0U; i < count; ++i) {
        size_t klen = 0U;
        if (!validNvramKey(vars[i].key, &klen) || !vars[i].value) {
            return TB376FC_NVRAM_ERR_BAD_ARG;
        }
        const size_t vlen = strlen(vars[i].value);
        const size_t entryBytes = klen + 1U + vlen + 1U;
        if (entryBytes > regionSize - cursor) {
            return TB376FC_NVRAM_ERR_NO_SPACE;
        }
        memcpy(region + cursor, vars[i].key, klen);
        cursor += static_cast<uint32_t>(klen);
        region[cursor++] = '=';
        memcpy(region + cursor, vars[i].value, vlen);
        cursor += static_cast<uint32_t>(vlen);
        region[cursor++] = '\0';
    }
    return TB376FC_NVRAM_OK;
}

} // namespace

extern "C" {

int tb376fc_nvram_resolve_boot_mode(int hasActiveArg, uint32_t activeVal,
                                    int hasProbeArg, uint32_t probeVal) {
    if (hasProbeArg && probeVal != 0U) {
        return TB376FC_NVRAM_MODE_PROBE_RO;
    }
    if (hasActiveArg && activeVal != 0U) {
        return TB376FC_NVRAM_MODE_ACTIVE;
    }
    return TB376FC_NVRAM_MODE_OFF;
}

int tb376fc_cow_resolve_boot_mode(int hasActiveArg, uint32_t activeVal,
                                  int hasProbeArg, uint32_t probeVal) {
    return tb376fc_nvram_resolve_boot_mode(hasActiveArg, activeVal, hasProbeArg, probeVal);
}

int tb376fc_nvram_is_forbidden_phys_range(uint64_t physAddr, uint64_t byteLen) {
    if (byteLen > 0ULL && (byteLen - 1ULL) > (0xFFFFFFFFFFFFFFFFULL - physAddr)) {
        return 1; // Reject 64-bit address wraparound
    }
    // 1. Unbacked TLMM tile gap [0x0f000000, 0x0f100000)
    if (rangesOverlap(physAddr, byteLen,
                      TB376FC_NVRAM_TLMM_UNBACKED_BASE,
                      TB376FC_NVRAM_TLMM_UNBACKED_BASE + TB376FC_NVRAM_TLMM_UNBACKED_SIZE)) {
        return 1;
    }
    // 2. Display / bootloader rdump carveout [0xfc800000, 0xfd000000)
    if (rangesOverlap(physAddr, byteLen,
                      TB376FC_NVRAM_DISP_RDUMP_BASE,
                      TB376FC_NVRAM_DISP_RDUMP_BASE + TB376FC_NVRAM_DISP_RDUMP_SIZE)) {
        return 1;
    }
    // 3. Upper crash / TZ / hypervisor ceiling [0x9f4110000, 0xa00000000)
    if (rangesOverlap(physAddr, byteLen,
                      TB376FC_NVRAM_HIGH_CRASH_BASE,
                      TB376FC_NVRAM_HIGH_CRASH_END)) {
        return 1;
    }
    return 0;
}

uint32_t tb376fc_cow_crc32c_update(uint32_t crc, const uint8_t *data, size_t len) {
    if (!data && len != 0U) {
        return crc;
    }
    uint32_t c = ~crc;
    for (size_t i = 0U; i < len; ++i) {
        c = kCrc32cTable.entries[(c ^ data[i]) & 0xFFU] ^ (c >> 8U);
    }
    return ~c;
}

uint32_t tb376fc_cow_crc32c(const uint8_t *data, size_t len) {
    return tb376fc_cow_crc32c_update(0U, data, len);
}

uint8_t tb376fc_nvram_chrp_checksum(const Tb376fcChrpNvramHeader *hdr) {
    if (!hdr) return 0U;
    const uint8_t *raw = reinterpret_cast<const uint8_t *>(hdr);
    uint16_t sum = hdr->sig;
    for (size_t i = offsetof(Tb376fcChrpNvramHeader, lenBlocks16); i < sizeof(Tb376fcChrpNvramHeader); ++i) {
        sum = static_cast<uint16_t>(sum + raw[i]);
    }
    while (sum > 0xFFU) {
        sum = static_cast<uint16_t>((sum & 0xFFU) + (sum >> 8U));
    }
    return static_cast<uint8_t>(sum & 0xFFU);
}

uint32_t tb376fc_nvram_adler32(const uint8_t *buf, size_t len) {
    if (!buf && len != 0U) return 1U;
    uint32_t lowHalf = 1U;
    uint32_t highHalf = 0U;
    for (size_t offset = 0U; offset < len; ++offset) {
        if ((offset % 5000U) == 0U) {
            lowHalf %= 65521U;
            highHalf %= 65521U;
        }
        lowHalf += buf[offset];
        highHalf += lowHalf;
    }
    lowHalf %= 65521U;
    highHalf %= 65521U;
    return (highHalf << 16U) | lowHalf;
}

uint32_t tb376fc_nvram_bank_adler32(const uint8_t bank[TB376FC_NVRAM_BANK_BYTES]) {
    if (!bank) return 0U;
    return tb376fc_nvram_adler32(bank + TB376FC_NVRAM_ADLER_START_OFFSET,
                                 TB376FC_NVRAM_BANK_BYTES - TB376FC_NVRAM_ADLER_START_OFFSET);
}

int tb376fc_nvram_format_bank(uint8_t outBank[TB376FC_NVRAM_BANK_BYTES],
                              int version, uint32_t generation,
                              const Tb376fcNvramKeyVal *commonVars, size_t commonCount,
                              const Tb376fcNvramKeyVal *systemVars, size_t systemCount) {
    if (!outBank) return TB376FC_NVRAM_ERR_BAD_ARG;
    if (version != TB376FC_NVRAM_VER_1 && version != TB376FC_NVRAM_VER_2) {
        return TB376FC_NVRAM_ERR_BAD_VERSION;
    }

    memset(outBank, 0, TB376FC_NVRAM_BANK_BYTES);
    const char *appleName  = (version == TB376FC_NVRAM_VER_2) ? "2nvram"  : "nvram";
    const char *commonName = (version == TB376FC_NVRAM_VER_2) ? "2common" : "common";
    const char *systemName = (version == TB376FC_NVRAM_VER_2) ? "2system" : "system";

    writeChrpHeader(outBank, TB376FC_NVRAM_SIG_APPLE, TB376FC_NVRAM_APPLE_HDR_BYTES, appleName);
    writeChrpHeader(outBank + TB376FC_NVRAM_COMMON_OFFSET, TB376FC_NVRAM_SIG_COMMON,
                    TB376FC_NVRAM_COMMON_TOTAL_BYTES, commonName);
    writeChrpHeader(outBank + TB376FC_NVRAM_SYSTEM_OFFSET, TB376FC_NVRAM_SIG_SYSTEM,
                    TB376FC_NVRAM_SYSTEM_TOTAL_BYTES, systemName);

    const uint32_t commonDataOff = TB376FC_NVRAM_COMMON_OFFSET + TB376FC_NVRAM_CHRP_HDR_BYTES;
    const uint32_t commonDataSz  = TB376FC_NVRAM_COMMON_TOTAL_BYTES - TB376FC_NVRAM_CHRP_HDR_BYTES;
    const uint32_t systemDataOff = TB376FC_NVRAM_SYSTEM_OFFSET + TB376FC_NVRAM_CHRP_HDR_BYTES;
    const uint32_t systemDataSz  = TB376FC_NVRAM_SYSTEM_TOTAL_BYTES - TB376FC_NVRAM_CHRP_HDR_BYTES;

    int rc = writeKeyValListToRegion(outBank + commonDataOff, commonDataSz, commonVars, commonCount);
    if (rc != TB376FC_NVRAM_OK) return rc;
    rc = writeKeyValListToRegion(outBank + systemDataOff, systemDataSz, systemVars, systemCount);
    if (rc != TB376FC_NVRAM_OK) return rc;

    Tb376fcAppleNvramHeader ah{};
    memcpy(&ah, outBank, sizeof(ah));
    ah.generation = generation;
    memcpy(outBank, &ah, sizeof(ah));
    ah.adler = tb376fc_nvram_bank_adler32(outBank);
    memcpy(outBank, &ah, sizeof(ah));
    return TB376FC_NVRAM_OK;
}

int tb376fc_nvram_validate_bank(const uint8_t bank[TB376FC_NVRAM_BANK_BYTES],
                                Tb376fcNvramBankInfo *outInfo) {
    if (!bank) return TB376FC_NVRAM_ERR_BAD_ARG;
    uint32_t gen = 0U;
    const int ver = detectAppleHeaderVersion(bank, &gen);
    if (ver == TB376FC_NVRAM_VER_UNKNOWN) {
        return TB376FC_NVRAM_ERR_BAD_MAGIC;
    }

    Tb376fcAppleNvramHeader ah{};
    memcpy(&ah, bank, sizeof(ah));
    const uint32_t calcAdler = tb376fc_nvram_bank_adler32(bank);
    if (ah.adler != calcAdler) {
        return TB376FC_NVRAM_ERR_BAD_CHECKSUM;
    }

    Tb376fcNvramBankInfo info{};
    info.version = static_cast<uint32_t>(ver);
    info.generation = gen;
    info.storedAdler = ah.adler;
    info.computedAdler = calcAdler;

    uint32_t curOff = TB376FC_NVRAM_APPLE_HDR_BYTES;
    bool foundCommon = false;
    while (curOff < TB376FC_NVRAM_BANK_BYTES) {
        if (TB376FC_NVRAM_BANK_BYTES - curOff < TB376FC_NVRAM_CHRP_HDR_BYTES) {
            return TB376FC_NVRAM_ERR_TRUNCATED;
        }
        Tb376fcChrpNvramHeader ph{};
        memcpy(&ph, bank + curOff, sizeof(ph));
        const uint32_t partLen = static_cast<uint32_t>(ph.lenBlocks16) * TB376FC_NVRAM_BLOCK_UNIT;
        if (partLen < TB376FC_NVRAM_CHRP_HDR_BYTES || partLen > TB376FC_NVRAM_BANK_BYTES - curOff) {
            return TB376FC_NVRAM_ERR_TRUNCATED;
        }
        if (tb376fc_nvram_chrp_checksum(&ph) != ph.cksum) {
            return TB376FC_NVRAM_ERR_BAD_CHECKSUM;
        }

        const char common1[12] = {'c', 'o', 'm', 'm', 'o', 'n'};
        const char common2[12] = {'2', 'c', 'o', 'm', 'm', 'o', 'n'};
        const char system1[12] = {'s', 'y', 's', 't', 'e', 'm'};
        const char system2[12] = {'2', 's', 'y', 's', 't', 'e', 'm'};

        const uint32_t dataOff = curOff + TB376FC_NVRAM_CHRP_HDR_BYTES;
        const uint32_t dataSz  = partLen - TB376FC_NVRAM_CHRP_HDR_BYTES;
        if (memcmp(ph.name, common1, 12U) == 0 || memcmp(ph.name, common2, 12U) == 0) {
            foundCommon = true;
            info.commonDataOffset = dataOff;
            info.commonDataSize = dataSz;
            info.commonUsedBytes = measureRegionUsedBytes(bank + dataOff, dataSz);
        } else if (memcmp(ph.name, system1, 12U) == 0 || memcmp(ph.name, system2, 12U) == 0) {
            info.systemDataOffset = dataOff;
            info.systemDataSize = dataSz;
            info.systemUsedBytes = measureRegionUsedBytes(bank + dataOff, dataSz);
        }
        curOff += partLen;
    }

    if (!foundCommon) {
        return TB376FC_NVRAM_ERR_NOT_FOUND;
    }
    if (outInfo) {
        *outInfo = info;
    }
    return TB376FC_NVRAM_OK;
}

int tb376fc_nvram_get_variable(const uint8_t bank[TB376FC_NVRAM_BANK_BYTES],
                               int partitionType, const char *key,
                               char *outVal, size_t outCap, size_t *outLen) {
    size_t klen = 0U;
    if (!bank || !validNvramKey(key, &klen)) {
        return TB376FC_NVRAM_ERR_BAD_ARG;
    }
    Tb376fcNvramBankInfo info{};
    const int vrc = tb376fc_nvram_validate_bank(bank, &info);
    if (vrc != TB376FC_NVRAM_OK) return vrc;

    uint32_t dataOff = 0U, dataSz = 0U;
    if (partitionType == TB376FC_NVRAM_PART_COMMON) {
        dataOff = info.commonDataOffset;
        dataSz  = info.commonDataSize;
    } else if (partitionType == TB376FC_NVRAM_PART_SYSTEM) {
        dataOff = info.systemDataOffset;
        dataSz  = info.systemDataSize;
    } else {
        return TB376FC_NVRAM_ERR_BAD_ARG;
    }
    if (dataSz == 0U) return TB376FC_NVRAM_ERR_NOT_FOUND;

    const uint8_t *reg = bank + dataOff;
    uint32_t pos = 0U;
    while (pos < dataSz && reg[pos] != '\0' && reg[pos] != 0xFFU) {
        uint32_t end = pos;
        while (end < dataSz && reg[end] != '\0') {
            ++end;
        }
        if (end >= dataSz) break;
        const uint32_t entryLen = end - pos;
        if (entryLen > klen && reg[pos + klen] == '=' && memcmp(reg + pos, key, klen) == 0) {
            const size_t vlen = static_cast<size_t>(entryLen - (klen + 1U));
            if (outLen) *outLen = vlen;
            if (outVal) {
                if (outCap < vlen + 1U) {
                    return TB376FC_NVRAM_ERR_NO_SPACE;
                }
                if (vlen > 0U) {
                    memcpy(outVal, reg + pos + klen + 1U, vlen);
                }
                outVal[vlen] = '\0';
            }
            return TB376FC_NVRAM_OK;
        }
        pos = end + 1U;
    }
    return TB376FC_NVRAM_ERR_NOT_FOUND;
}

int tb376fc_nvram_set_variable(uint8_t bank[TB376FC_NVRAM_BANK_BYTES],
                               int partitionType, const char *key,
                               const char *valueOrNullToDelete) {
    size_t klen = 0U;
    if (!bank || !validNvramKey(key, &klen)) {
        return TB376FC_NVRAM_ERR_BAD_ARG;
    }
    Tb376fcNvramBankInfo info{};
    const int vrc = tb376fc_nvram_validate_bank(bank, &info);
    if (vrc != TB376FC_NVRAM_OK) return vrc;

    uint32_t dataOff = 0U, dataSz = 0U;
    if (partitionType == TB376FC_NVRAM_PART_COMMON) {
        dataOff = info.commonDataOffset;
        dataSz  = info.commonDataSize;
    } else if (partitionType == TB376FC_NVRAM_PART_SYSTEM) {
        dataOff = info.systemDataOffset;
        dataSz  = info.systemDataSize;
    } else {
        return TB376FC_NVRAM_ERR_BAD_ARG;
    }
    if (dataSz == 0U) return TB376FC_NVRAM_ERR_NOT_FOUND;

    uint8_t *reg = bank + dataOff;
    uint32_t used = 0U;
    uint32_t matchPos = 0xFFFFFFFFU;
    uint32_t matchTotal = 0U;

    while (used < dataSz && reg[used] != '\0' && reg[used] != 0xFFU) {
        uint32_t end = used;
        while (end < dataSz && reg[end] != '\0') {
            ++end;
        }
        if (end >= dataSz) return TB376FC_NVRAM_ERR_TRUNCATED;
        const uint32_t elen = (end - used) + 1U;
        if ((end - used) > klen && reg[used + klen] == '=' && memcmp(reg + used, key, klen) == 0) {
            matchPos = used;
            matchTotal = elen;
        }
        used = end + 1U;
    }

    const size_t newBytes = valueOrNullToDelete ? (klen + 1U + strlen(valueOrNullToDelete) + 1U) : 0U;
    const size_t baseAfterRemove = static_cast<size_t>(used - matchTotal);
    if (newBytes > static_cast<size_t>(dataSz) - baseAfterRemove) {
        return TB376FC_NVRAM_ERR_NO_SPACE;
    }

    if (matchPos != 0xFFFFFFFFU) {
        const uint32_t tailBytes = used - (matchPos + matchTotal);
        if (tailBytes > 0U) {
            memmove(reg + matchPos, reg + matchPos + matchTotal, tailBytes);
        }
        memset(reg + baseAfterRemove, 0, dataSz - baseAfterRemove);
    } else {
        memset(reg + used, 0, dataSz - used);
    }

    if (valueOrNullToDelete) {
        const size_t vlen = strlen(valueOrNullToDelete);
        uint32_t wr = static_cast<uint32_t>(baseAfterRemove);
        memcpy(reg + wr, key, klen);
        wr += static_cast<uint32_t>(klen);
        reg[wr++] = '=';
        if (vlen > 0U) {
            memcpy(reg + wr, valueOrNullToDelete, vlen);
            wr += static_cast<uint32_t>(vlen);
        }
        reg[wr++] = '\0';
    }

    Tb376fcAppleNvramHeader ah{};
    memcpy(&ah, bank, sizeof(ah));
    ah.generation += 1U;
    memcpy(bank, &ah, sizeof(ah));
    ah.adler = tb376fc_nvram_bank_adler32(bank);
    memcpy(bank, &ah, sizeof(ah));
    return TB376FC_NVRAM_OK;
}

int tb376fc_nvram_store_init(Tb376fcNvramStore *store, uint8_t bankCount,
                             int version, uint32_t initialGen, int readOnly) {
    if (!store || bankCount == 0U || bankCount > TB376FC_NVRAM_MAX_BANKS) {
        return TB376FC_NVRAM_ERR_BAD_ARG;
    }
    memset(store, 0, sizeof(*store));
    for (uint8_t b = 0U; b < TB376FC_NVRAM_MAX_BANKS; ++b) {
        memset(store->banks[b], 0xFF, TB376FC_NVRAM_BANK_BYTES);
    }
    const int rc = tb376fc_nvram_format_bank(store->banks[0], version, initialGen, nullptr, 0U, nullptr, 0U);
    if (rc != TB376FC_NVRAM_OK) {
        return rc;
    }
    store->initialized = 1U;
    store->readOnly = readOnly ? 1U : 0U;
    store->bankCount = bankCount;
    store->selectedBank = 0U;
    store->committedBank = 0U;
    store->committedGeneration = initialGen;
    return TB376FC_NVRAM_OK;
}

int tb376fc_nvram_store_seed_bank0(Tb376fcNvramStore *store,
                                   const uint8_t proxyImage[TB376FC_NVRAM_BANK_BYTES],
                                   uint8_t currentBank) {
    if (!store || !store->initialized || !proxyImage || currentBank >= store->bankCount) {
        return TB376FC_NVRAM_ERR_BAD_ARG;
    }
    Tb376fcNvramBankInfo info{};
    const int vrc = tb376fc_nvram_validate_bank(proxyImage, &info);
    if (vrc != TB376FC_NVRAM_OK) {
        return vrc;
    }
    for (uint8_t b = 0U; b < store->bankCount; ++b) {
        memset(store->banks[b], 0xFF, TB376FC_NVRAM_BANK_BYTES);
    }
    memcpy(store->banks[currentBank], proxyImage, TB376FC_NVRAM_BANK_BYTES);
    store->selectedBank = currentBank;
    store->committedBank = currentBank;
    store->committedGeneration = info.generation;
    return TB376FC_NVRAM_OK;
}

int tb376fc_nvram_store_select(Tb376fcNvramStore *store, uint32_t bank) {
    if (!store || !store->initialized) return TB376FC_NVRAM_ERR_BAD_ARG;
    if (bank >= store->bankCount) return TB376FC_NVRAM_ERR_OUT_OF_RANGE;
    store->selectedBank = static_cast<uint8_t>(bank);
    return TB376FC_NVRAM_OK;
}

int tb376fc_nvram_store_erase_bank(Tb376fcNvramStore *store) {
    if (!store || !store->initialized) return TB376FC_NVRAM_ERR_BAD_ARG;
    if (store->readOnly) return TB376FC_NVRAM_ERR_READ_ONLY;
    memset(store->banks[store->selectedBank], 0xFF, TB376FC_NVRAM_BANK_BYTES);
    store->eraseCount += 1U;
    return TB376FC_NVRAM_OK;
}

int tb376fc_nvram_store_read(Tb376fcNvramStore *store, uint64_t offset,
                             uint8_t *outBuf, uint64_t length) {
    if (!store || !store->initialized || (!outBuf && length != 0ULL)) {
        return TB376FC_NVRAM_ERR_BAD_ARG;
    }
    if (offset > TB376FC_NVRAM_BANK_BYTES || length > (TB376FC_NVRAM_BANK_BYTES - offset)) {
        return TB376FC_NVRAM_ERR_OUT_OF_RANGE;
    }
    if (length > 0ULL) {
        memcpy(outBuf, store->banks[store->selectedBank] + static_cast<size_t>(offset),
               static_cast<size_t>(length));
    }
    store->readCount += 1U;
    return TB376FC_NVRAM_OK;
}

int tb376fc_nvram_store_write(Tb376fcNvramStore *store, uint64_t offset,
                              const uint8_t *inBuf, uint64_t length) {
    if (!store || !store->initialized || (!inBuf && length != 0ULL)) {
        return TB376FC_NVRAM_ERR_BAD_ARG;
    }
    if (store->readOnly) return TB376FC_NVRAM_ERR_READ_ONLY;
    if (offset > TB376FC_NVRAM_BANK_BYTES || length > (TB376FC_NVRAM_BANK_BYTES - offset)) {
        return TB376FC_NVRAM_ERR_OUT_OF_RANGE;
    }
    if (length > 0ULL) {
        memcpy(store->banks[store->selectedBank] + static_cast<size_t>(offset),
               inBuf, static_cast<size_t>(length));
    }
    store->writeCount += 1U;
    return TB376FC_NVRAM_OK;
}

int tb376fc_nvram_store_sync(Tb376fcNvramStore *store) {
    if (!store || !store->initialized) return TB376FC_NVRAM_ERR_BAD_ARG;
    if (store->readOnly) return TB376FC_NVRAM_ERR_READ_ONLY;

    Tb376fcNvramBankInfo selInfo{};
    const bool selValid = (tb376fc_nvram_validate_bank(store->banks[store->selectedBank], &selInfo) == TB376FC_NVRAM_OK);
    if (!selValid) {
        store->rejectedCorruptSyncs += 1U;
    }

    bool anyValid = false;
    uint32_t bestBank = 0U;
    uint32_t bestGen  = 0U;
    for (uint8_t b = 0U; b < store->bankCount; ++b) {
        Tb376fcNvramBankInfo bInfo{};
        if (tb376fc_nvram_validate_bank(store->banks[b], &bInfo) == TB376FC_NVRAM_OK) {
            if (!anyValid || bInfo.generation >= bestGen) {
                anyValid = true;
                bestBank = b;
                bestGen  = bInfo.generation;
            }
        }
    }
    if (!anyValid) {
        return TB376FC_NVRAM_ERR_BAD_CHECKSUM;
    }

    store->committedBank = bestBank;
    store->committedGeneration = bestGen;
    store->syncCount += 1U;
    __atomic_store_n(&tb376fc_nvram_sync_count, store->syncCount, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_nvram_active_generation, store->committedGeneration, __ATOMIC_RELEASE);
    return selValid ? TB376FC_NVRAM_OK : TB376FC_NVRAM_ERR_BAD_CHECKSUM;
}

size_t tb376fc_nvram_store_snapshot_bytes(uint8_t bankCount) {
    if (bankCount == 0U || bankCount > TB376FC_NVRAM_MAX_BANKS) return 0U;
    return sizeof(Tb376fcNvramSnapshotHeader) + static_cast<size_t>(bankCount) * TB376FC_NVRAM_BANK_BYTES;
}

int tb376fc_nvram_store_export_snapshot(const Tb376fcNvramStore *store,
                                        uint8_t *outBuf, size_t outCap, size_t *outBytes) {
    if (!store || !store->initialized) return TB376FC_NVRAM_ERR_BAD_ARG;
    const size_t need = tb376fc_nvram_store_snapshot_bytes(store->bankCount);
    if (outBytes) *outBytes = need;
    if (!outBuf) return TB376FC_NVRAM_ERR_BAD_ARG;
    if (outCap < need) return TB376FC_NVRAM_ERR_NO_SPACE;

    const size_t payBytes = static_cast<size_t>(store->bankCount) * TB376FC_NVRAM_BANK_BYTES;
    uint8_t *payDst = outBuf + sizeof(Tb376fcNvramSnapshotHeader);
    for (uint8_t b = 0U; b < store->bankCount; ++b) {
        memcpy(payDst + static_cast<size_t>(b) * TB376FC_NVRAM_BANK_BYTES,
               store->banks[b], TB376FC_NVRAM_BANK_BYTES);
    }

    Tb376fcNvramSnapshotHeader hdr{};
    hdr.magic = TB376FC_NVRAM_SNAP_MAGIC;
    hdr.version = TB376FC_NVRAM_SNAP_VERSION;
    hdr.bankCount = store->bankCount;
    hdr.selectedBank = store->selectedBank;
    hdr.committedBank = store->committedBank;
    hdr.committedGeneration = store->committedGeneration;
    hdr.syncCount = store->syncCount;
    hdr.payloadBytes = static_cast<uint32_t>(payBytes);
    hdr.payloadCrc32c = tb376fc_cow_crc32c(payDst, payBytes);
    hdr.headerCrc32c = tb376fc_cow_crc32c(reinterpret_cast<const uint8_t *>(&hdr),
                                          offsetof(Tb376fcNvramSnapshotHeader, headerCrc32c));
    memcpy(outBuf, &hdr, sizeof(hdr));
    return TB376FC_NVRAM_OK;
}

int tb376fc_nvram_store_import_snapshot(Tb376fcNvramStore *store,
                                        const uint8_t *inBuf, size_t inLen) {
    if (!store || !inBuf) return TB376FC_NVRAM_ERR_BAD_ARG;
    if (store->initialized && store->readOnly) return TB376FC_NVRAM_ERR_READ_ONLY;
    if (inLen < sizeof(Tb376fcNvramSnapshotHeader)) return TB376FC_NVRAM_ERR_TRUNCATED;

    Tb376fcNvramSnapshotHeader hdr{};
    memcpy(&hdr, inBuf, sizeof(hdr));
    if (hdr.magic != TB376FC_NVRAM_SNAP_MAGIC) return TB376FC_NVRAM_ERR_BAD_MAGIC;
    if (hdr.version != TB376FC_NVRAM_SNAP_VERSION) return TB376FC_NVRAM_ERR_BAD_VERSION;
    const uint32_t expHdrCrc = tb376fc_cow_crc32c(reinterpret_cast<const uint8_t *>(&hdr),
                                                  offsetof(Tb376fcNvramSnapshotHeader, headerCrc32c));
    if (hdr.headerCrc32c != expHdrCrc) return TB376FC_NVRAM_ERR_BAD_CHECKSUM;
    if (hdr.bankCount == 0U || hdr.bankCount > TB376FC_NVRAM_MAX_BANKS ||
        hdr.selectedBank >= hdr.bankCount || hdr.committedBank >= hdr.bankCount) {
        return TB376FC_NVRAM_ERR_OUT_OF_RANGE;
    }
    const size_t payBytes = static_cast<size_t>(hdr.bankCount) * TB376FC_NVRAM_BANK_BYTES;
    if (hdr.payloadBytes != payBytes || inLen < sizeof(hdr) + payBytes) {
        return TB376FC_NVRAM_ERR_TRUNCATED;
    }
    const uint8_t *paySrc = inBuf + sizeof(hdr);
    if (tb376fc_cow_crc32c(paySrc, payBytes) != hdr.payloadCrc32c) {
        return TB376FC_NVRAM_ERR_BAD_CHECKSUM;
    }
    Tb376fcNvramBankInfo cInfo{};
    if (tb376fc_nvram_validate_bank(paySrc + static_cast<size_t>(hdr.committedBank) * TB376FC_NVRAM_BANK_BYTES,
                                    &cInfo) != TB376FC_NVRAM_OK) {
        return TB376FC_NVRAM_ERR_BAD_CHECKSUM;
    }

    memset(store, 0, sizeof(*store));
    for (uint8_t b = 0U; b < TB376FC_NVRAM_MAX_BANKS; ++b) {
        memset(store->banks[b], 0xFF, TB376FC_NVRAM_BANK_BYTES);
    }
    for (uint8_t b = 0U; b < hdr.bankCount; ++b) {
        memcpy(store->banks[b], paySrc + static_cast<size_t>(b) * TB376FC_NVRAM_BANK_BYTES,
               TB376FC_NVRAM_BANK_BYTES);
    }
    store->initialized = 1U;
    store->bankCount = hdr.bankCount;
    store->selectedBank = hdr.selectedBank;
    store->committedBank = hdr.committedBank;
    store->committedGeneration = cInfo.generation;
    store->syncCount = hdr.syncCount;
    __atomic_store_n(&tb376fc_nvram_sync_count, store->syncCount, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_nvram_active_generation, store->committedGeneration, __ATOMIC_RELEASE);
    return TB376FC_NVRAM_OK;
}

} // extern "C"

namespace {

uint64_t hashLba64(uint64_t x) {
    x ^= x >> 30U;
    x *= 0xBF58476D1CE4E5B9ULL;
    x ^= x >> 27U;
    x *= 0x94D049BB133111EBULL;
    x ^= x >> 31U;
    return x;
}

void cowRebuildHash(Tb376fcBlockCowOverlay *ov) {
    for (uint32_t i = 0U; i < ov->hashCap; ++i) {
        ov->hashBuckets[i] = TB376FC_COW_HASH_EMPTY;
    }
    const uint32_t mask = ov->hashCap - 1U;
    for (uint32_t s = 0U; s < ov->maxSlots; ++s) {
        if (!ov->slotMeta[s].inUse) continue;
        const uint32_t start = static_cast<uint32_t>(hashLba64(ov->slotMeta[s].lba)) & mask;
        for (uint32_t step = 0U; step < ov->hashCap; ++step) {
            const uint32_t idx = (start + step) & mask;
            if (ov->hashBuckets[idx] == TB376FC_COW_HASH_EMPTY) {
                ov->hashBuckets[idx] = s;
                break;
            }
        }
    }
}

int32_t cowFindSlot(const Tb376fcBlockCowOverlay *ov, uint64_t lba) {
    const uint32_t mask = ov->hashCap - 1U;
    const uint32_t start = static_cast<uint32_t>(hashLba64(lba)) & mask;
    for (uint32_t step = 0U; step < ov->hashCap; ++step) {
        const uint32_t idx = (start + step) & mask;
        const uint32_t bucket = ov->hashBuckets[idx];
        if (bucket == TB376FC_COW_HASH_EMPTY) {
            return -1;
        }
        if (bucket != TB376FC_COW_HASH_TOMBSTONE && ov->slotMeta[bucket].inUse &&
            ov->slotMeta[bucket].lba == lba) {
            return static_cast<int32_t>(bucket);
        }
    }
    return -1;
}

void cowHashInsertNew(Tb376fcBlockCowOverlay *ov, uint64_t lba, uint32_t slotIdx) {
    const uint32_t mask = ov->hashCap - 1U;
    const uint32_t start = static_cast<uint32_t>(hashLba64(lba)) & mask;
    for (uint32_t step = 0U; step < ov->hashCap; ++step) {
        const uint32_t idx = (start + step) & mask;
        const uint32_t bucket = ov->hashBuckets[idx];
        if (bucket == TB376FC_COW_HASH_EMPTY || bucket == TB376FC_COW_HASH_TOMBSTONE) {
            ov->hashBuckets[idx] = slotIdx;
            return;
        }
    }
    cowRebuildHash(ov);
}

int32_t cowFindFreeSlotIndex(const Tb376fcBlockCowOverlay *ov) {
    if (ov->usedSlots >= ov->maxSlots) return -1;
    for (uint32_t s = 0U; s < ov->maxSlots; ++s) {
        if (!ov->slotMeta[s].inUse) {
            return static_cast<int32_t>(s);
        }
    }
    return -1;
}

int cowReadSingleBlockInternal(Tb376fcBlockCowOverlay *ov, uint64_t lba, uint8_t *out4k) {
    const int32_t slot = cowFindSlot(ov, lba);
    if (slot >= 0) {
        memcpy(out4k, ov->pagePool + static_cast<size_t>(slot) * TB376FC_COW_BLOCK_BYTES,
               TB376FC_COW_BLOCK_BYTES);
        ov->readBlockHits += 1ULL;
        return TB376FC_NVRAM_OK;
    }
    ov->readBaseFallbacks += 1ULL;
    if (ov->baseRead) {
        if (ov->baseRead(ov->baseCtx, lba, 1U, out4k) != 0) {
            return TB376FC_NVRAM_ERR_IO;
        }
    } else {
        memset(out4k, 0, TB376FC_COW_BLOCK_BYTES);
    }
    return TB376FC_NVRAM_OK;
}

int cowPutSingleBlockInternal(Tb376fcBlockCowOverlay *ov, uint64_t lba,
                              const uint8_t *in4k, uint64_t txSeq, bool markUncommitted) {
    int32_t slot = cowFindSlot(ov, lba);
    bool isNew = false;
    if (slot < 0) {
        slot = cowFindFreeSlotIndex(ov);
        if (slot < 0) {
            return TB376FC_NVRAM_ERR_NO_SPACE;
        }
        isNew = true;
    } else {
        ov->overwriteBlockOps += 1ULL;
    }

    uint8_t *dst = ov->pagePool + static_cast<size_t>(slot) * TB376FC_COW_BLOCK_BYTES;
    if (dst != in4k) {
        memcpy(dst, in4k, TB376FC_COW_BLOCK_BYTES);
    }
    Tb376fcCowSlotMeta &meta = ov->slotMeta[slot];
    meta.lba = lba;
    meta.lastTxSeq = txSeq;
    meta.generation = isNew ? 1U : (meta.generation + 1U);
    meta.dataCrc32c = tb376fc_cow_crc32c(dst, TB376FC_COW_BLOCK_BYTES);
    meta.inUse = 1U;
    if (markUncommitted) {
        if (!meta.dirtyUncommitted) {
            meta.dirtyUncommitted = 1U;
            ov->uncommittedWriteCount += 1U;
        }
    } else {
        meta.dirtyUncommitted = 0U;
    }

    if (isNew) {
        ov->usedSlots += 1U;
        cowHashInsertNew(ov, lba, static_cast<uint32_t>(slot));
    }
    ov->writeBlockOps += 1ULL;
    __atomic_store_n(&tb376fc_cow_dirty_blocks, ov->usedSlots, __ATOMIC_RELEASE);
    return TB376FC_NVRAM_OK;
}

void cowRemoveRangeInternal(Tb376fcBlockCowOverlay *ov, uint64_t lba, uint32_t blockCount) {
    bool removedAny = false;
    for (uint32_t s = 0U; s < ov->maxSlots; ++s) {
        Tb376fcCowSlotMeta &m = ov->slotMeta[s];
        if (m.inUse && m.lba >= lba && (m.lba - lba) < static_cast<uint64_t>(blockCount)) {
            if (m.dirtyUncommitted && ov->uncommittedWriteCount > 0U) {
                ov->uncommittedWriteCount -= 1U;
            }
            memset(&m, 0, sizeof(m));
            if (ov->usedSlots > 0U) ov->usedSlots -= 1U;
            removedAny = true;
        }
    }
    if (removedAny) {
        cowRebuildHash(ov);
        __atomic_store_n(&tb376fc_cow_dirty_blocks, ov->usedSlots, __ATOMIC_RELEASE);
    }
}

/*
 * Check whether LBA is live right before record offset `beforePos` inside a single
 * verified replay transaction `[txStart, beforePos)`, without mutating `ov`.
 */
bool cowReplayLbaLiveBefore(
    const Tb376fcBlockCowOverlay *ov,
    const uint8_t *logBuf,
    size_t txStart,
    size_t beforePos,
    uint64_t lba) {
    const size_t perWr = sizeof(Tb376fcCowLogWriteRecord) + TB376FC_COW_BLOCK_BYTES;
    int lastState = -1; /* -1=untouched in tx, 0=discarded, 1=written */
    size_t p = txStart;
    while (p < beforePos) {
        const uint8_t rtype = logBuf[p + 4U];
        if (rtype == TB376FC_COW_REC_DISCARD) {
            Tb376fcCowLogDiscardRecord dr{};
            memcpy(&dr, logBuf + p, sizeof(dr));
            if (lba >= dr.lba && (lba - dr.lba) < static_cast<uint64_t>(dr.blockCount)) {
                lastState = 0;
            }
            p += sizeof(dr);
        } else {
            Tb376fcCowLogWriteRecord wr{};
            memcpy(&wr, logBuf + p, sizeof(wr));
            if (wr.lba == lba) {
                lastState = 1;
            }
            p += perWr;
        }
    }
    if (lastState >= 0) {
        return lastState == 1;
    }
    return cowFindSlot(ov, lba) >= 0;
}

/*
 * Exact zero-allocation capacity pre-check for a verified replay transaction `[txStart, commitEnd)`.
 * Guarantees Pass 2 applies all records atomically or returns ERR_NO_SPACE before mutating `ov`.
 */
bool cowReplayTxFitsInCapacity(
    const Tb376fcBlockCowOverlay *ov,
    const uint8_t *logBuf,
    size_t txStart,
    size_t commitEnd) {
    const size_t perWr = sizeof(Tb376fcCowLogWriteRecord) + TB376FC_COW_BLOCK_BYTES;
    const size_t opsEnd = commitEnd - sizeof(Tb376fcCowLogCommitRecord);
    uint32_t liveSlots = ov->usedSlots;
    size_t cur = txStart;

    while (cur < opsEnd) {
        const uint8_t rtype = logBuf[cur + 4U];
        if (rtype == TB376FC_COW_REC_DISCARD) {
            Tb376fcCowLogDiscardRecord dr{};
            memcpy(&dr, logBuf + cur, sizeof(dr));
            uint32_t freed = 0U;

            for (uint32_t s = 0U; s < ov->maxSlots; ++s) {
                if (!ov->slotMeta[s].inUse) continue;
                const uint64_t slba = ov->slotMeta[s].lba;
                if (slba >= dr.lba && (slba - dr.lba) < static_cast<uint64_t>(dr.blockCount) &&
                    cowReplayLbaLiveBefore(ov, logBuf, txStart, cur, slba)) {
                    ++freed;
                }
            }

            size_t p = txStart;
            while (p < cur) {
                const uint8_t prtype = logBuf[p + 4U];
                if (prtype == TB376FC_COW_REC_DISCARD) {
                    p += sizeof(Tb376fcCowLogDiscardRecord);
                    continue;
                }
                Tb376fcCowLogWriteRecord pwr{};
                memcpy(&pwr, logBuf + p, sizeof(pwr));
                const uint64_t plba = pwr.lba;
                if (plba >= dr.lba && (plba - dr.lba) < static_cast<uint64_t>(dr.blockCount) &&
                    cowFindSlot(ov, plba) < 0) {
                    bool superseded = false;
                    size_t q = p + perWr;
                    while (q < cur) {
                        const uint8_t qrtype = logBuf[q + 4U];
                        if (qrtype == TB376FC_COW_REC_DISCARD) {
                            Tb376fcCowLogDiscardRecord qdr{};
                            memcpy(&qdr, logBuf + q, sizeof(qdr));
                            if (plba >= qdr.lba && (plba - qdr.lba) < static_cast<uint64_t>(qdr.blockCount)) {
                                superseded = true;
                                break;
                            }
                            q += sizeof(qdr);
                        } else {
                            Tb376fcCowLogWriteRecord qwr{};
                            memcpy(&qwr, logBuf + q, sizeof(qwr));
                            if (qwr.lba == plba) {
                                superseded = true;
                                break;
                            }
                            q += perWr;
                        }
                    }
                    if (!superseded) {
                        ++freed;
                    }
                }
                p += perWr;
            }

            liveSlots = (freed <= liveSlots) ? (liveSlots - freed) : 0U;
            cur += sizeof(dr);
        } else {
            Tb376fcCowLogWriteRecord wr{};
            memcpy(&wr, logBuf + cur, sizeof(wr));
            if (!cowReplayLbaLiveBefore(ov, logBuf, txStart, cur, wr.lba)) {
                if (liveSlots >= ov->maxSlots) {
                    return false;
                }
                liveSlots += 1U;
            }
            cur += perWr;
        }
    }
    return true;
}

} // namespace

extern "C" {

int tb376fc_cow_init(Tb376fcBlockCowOverlay *ov,
                     uint64_t totalBlocks, uint64_t baseIdentityTag,
                     Tb376fcCowBaseReadFn baseRead, void *baseCtx,
                     uint8_t *pagePool, uint32_t maxSlots,
                     Tb376fcCowSlotMeta *slotMeta,
                     uint32_t *hashBuckets, uint32_t hashCap,
                     uint64_t backingPhysAddr, int readOnly) {
    if (!ov || totalBlocks == 0ULL || totalBlocks > (0xFFFFFFFFFFFFFFFFULL >> TB376FC_COW_BLOCK_SHIFT) ||
        !pagePool || !slotMeta || !hashBuckets || maxSlots == 0U || maxSlots > 0x40000000U ||
        static_cast<size_t>(maxSlots) > (static_cast<size_t>(-1) / TB376FC_COW_BLOCK_BYTES) ||
        hashCap < 2U * maxSlots || (hashCap & (hashCap - 1U)) != 0U) {
        return TB376FC_NVRAM_ERR_BAD_ARG;
    }
    if (backingPhysAddr != 0ULL) {
        const uint64_t poolBytes = static_cast<uint64_t>(maxSlots) * TB376FC_COW_BLOCK_BYTES;
        if (tb376fc_nvram_is_forbidden_phys_range(backingPhysAddr, poolBytes) != 0) {
            return TB376FC_NVRAM_ERR_FORBIDDEN_PA;
        }
    }

    memset(ov, 0, sizeof(*ov));
    ov->initialized = 1U;
    ov->readOnly = readOnly ? 1U : 0U;
    ov->totalBlocks = totalBlocks;
    ov->baseIdentityTag = baseIdentityTag;
    ov->backingPhysAddr = backingPhysAddr;
    ov->baseRead = baseRead;
    ov->baseCtx = baseCtx;
    ov->pagePool = pagePool;
    ov->slotMeta = slotMeta;
    ov->hashBuckets = hashBuckets;
    ov->maxSlots = maxSlots;
    ov->hashCap = hashCap;
    ov->currentTxSeq = 1ULL;
    tb376fc_cow_reset(ov);
    return TB376FC_NVRAM_OK;
}

void tb376fc_cow_reset(Tb376fcBlockCowOverlay *ov) {
    if (!ov || !ov->initialized) return;
    memset(ov->slotMeta, 0, static_cast<size_t>(ov->maxSlots) * sizeof(Tb376fcCowSlotMeta));
    for (uint32_t i = 0U; i < ov->hashCap; ++i) {
        ov->hashBuckets[i] = TB376FC_COW_HASH_EMPTY;
    }
    ov->usedSlots = 0U;
    ov->uncommittedWriteCount = 0U;
    ov->pendingDiscardCount = 0U;
    ov->currentTxSeq = 1ULL;
    ov->committedTxSeq = 0ULL;
    __atomic_store_n(&tb376fc_cow_dirty_blocks, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_cow_committed_tx_seq, 0ULL, __ATOMIC_RELEASE);
}

int tb376fc_cow_has_dirty_block(const Tb376fcBlockCowOverlay *ov, uint64_t lba) {
    if (!ov || !ov->initialized || lba >= ov->totalBlocks) return 0;
    return (cowFindSlot(ov, lba) >= 0) ? 1 : 0;
}

int tb376fc_cow_read_blocks(Tb376fcBlockCowOverlay *ov, uint64_t lba,
                            uint32_t blockCount, uint8_t *outBuf) {
    if (!ov || !ov->initialized || (!outBuf && blockCount != 0U)) {
        return TB376FC_NVRAM_ERR_BAD_ARG;
    }
    if (lba > ov->totalBlocks || static_cast<uint64_t>(blockCount) > (ov->totalBlocks - lba)) {
        return TB376FC_NVRAM_ERR_OUT_OF_RANGE;
    }
    if (static_cast<size_t>(blockCount) > (static_cast<size_t>(-1) / TB376FC_COW_BLOCK_BYTES)) {
        return TB376FC_NVRAM_ERR_OUT_OF_RANGE;
    }
    for (uint32_t i = 0U; i < blockCount; ++i) {
        const int rc = cowReadSingleBlockInternal(
            ov, lba + i, outBuf + static_cast<size_t>(i) * TB376FC_COW_BLOCK_BYTES);
        if (rc != TB376FC_NVRAM_OK) return rc;
    }
    return TB376FC_NVRAM_OK;
}

int tb376fc_cow_write_blocks(Tb376fcBlockCowOverlay *ov, uint64_t lba,
                             uint32_t blockCount, const uint8_t *inBuf) {
    if (!ov || !ov->initialized || (!inBuf && blockCount != 0U)) {
        return TB376FC_NVRAM_ERR_BAD_ARG;
    }
    if (ov->readOnly) return TB376FC_NVRAM_ERR_READ_ONLY;
    if (lba > ov->totalBlocks || static_cast<uint64_t>(blockCount) > (ov->totalBlocks - lba)) {
        return TB376FC_NVRAM_ERR_OUT_OF_RANGE;
    }
    if (static_cast<size_t>(blockCount) > (static_cast<size_t>(-1) / TB376FC_COW_BLOCK_BYTES)) {
        return TB376FC_NVRAM_ERR_OUT_OF_RANGE;
    }

    // Pre-check available capacity so multi-block writes are atomic wrt slot exhaustion
    uint32_t neededNew = 0U;
    for (uint32_t i = 0U; i < blockCount; ++i) {
        if (cowFindSlot(ov, lba + i) < 0) {
            ++neededNew;
        }
    }
    if (neededNew > (ov->maxSlots - ov->usedSlots)) {
        return TB376FC_NVRAM_ERR_NO_SPACE;
    }

    for (uint32_t i = 0U; i < blockCount; ++i) {
        const int rc = cowPutSingleBlockInternal(
            ov, lba + i, inBuf + static_cast<size_t>(i) * TB376FC_COW_BLOCK_BYTES,
            ov->currentTxSeq, true);
        if (rc != TB376FC_NVRAM_OK) return rc;
    }
    return TB376FC_NVRAM_OK;
}

int tb376fc_cow_discard_blocks(Tb376fcBlockCowOverlay *ov, uint64_t lba, uint32_t blockCount) {
    if (!ov || !ov->initialized) return TB376FC_NVRAM_ERR_BAD_ARG;
    if (ov->readOnly) return TB376FC_NVRAM_ERR_READ_ONLY;
    if (lba > ov->totalBlocks || static_cast<uint64_t>(blockCount) > (ov->totalBlocks - lba)) {
        return TB376FC_NVRAM_ERR_OUT_OF_RANGE;
    }
    if (blockCount == 0U) return TB376FC_NVRAM_OK;
    if (ov->pendingDiscardCount >= TB376FC_COW_MAX_PENDING_DISCARDS) {
        return TB376FC_NVRAM_ERR_NO_SPACE;
    }

    cowRemoveRangeInternal(ov, lba, blockCount);
    Tb376fcCowDiscardEntry &de = ov->pendingDiscards[ov->pendingDiscardCount++];
    de.lba = lba;
    de.blockCount = blockCount;
    de.reserved = 0U;
    ov->discardBlockOps += blockCount;
    return TB376FC_NVRAM_OK;
}

int tb376fc_cow_read_bytes(Tb376fcBlockCowOverlay *ov, uint64_t byteOffset,
                           uint64_t byteLen, uint8_t *outBuf) {
    if (!ov || !ov->initialized || (!outBuf && byteLen != 0ULL)) {
        return TB376FC_NVRAM_ERR_BAD_ARG;
    }
    const uint64_t diskBytes = ov->totalBlocks << TB376FC_COW_BLOCK_SHIFT;
    if (byteOffset > diskBytes || byteLen > (diskBytes - byteOffset)) {
        return TB376FC_NVRAM_ERR_OUT_OF_RANGE;
    }
    if (byteLen == 0ULL) return TB376FC_NVRAM_OK;

    uint8_t scratch4k[TB376FC_COW_BLOCK_BYTES];
    uint64_t curOff = byteOffset;
    uint64_t rem = byteLen;
    size_t dstPos = 0U;

    while (rem > 0ULL) {
        const uint64_t lba = curOff >> TB376FC_COW_BLOCK_SHIFT;
        const uint32_t inBlk = static_cast<uint32_t>(curOff & (TB376FC_COW_BLOCK_BYTES - 1ULL));
        const uint32_t chunk = (rem < static_cast<uint64_t>(TB376FC_COW_BLOCK_BYTES - inBlk))
                                   ? static_cast<uint32_t>(rem)
                                   : (TB376FC_COW_BLOCK_BYTES - inBlk);
        if (inBlk == 0U && chunk == TB376FC_COW_BLOCK_BYTES) {
            const int rc = cowReadSingleBlockInternal(ov, lba, outBuf + dstPos);
            if (rc != TB376FC_NVRAM_OK) return rc;
        } else {
            const int rc = cowReadSingleBlockInternal(ov, lba, scratch4k);
            if (rc != TB376FC_NVRAM_OK) return rc;
            memcpy(outBuf + dstPos, scratch4k + inBlk, chunk);
        }
        curOff += chunk;
        rem -= chunk;
        dstPos += chunk;
    }
    return TB376FC_NVRAM_OK;
}

int tb376fc_cow_write_bytes(Tb376fcBlockCowOverlay *ov, uint64_t byteOffset,
                            uint64_t byteLen, const uint8_t *inBuf) {
    if (!ov || !ov->initialized || (!inBuf && byteLen != 0ULL)) {
        return TB376FC_NVRAM_ERR_BAD_ARG;
    }
    if (ov->readOnly) return TB376FC_NVRAM_ERR_READ_ONLY;
    const uint64_t diskBytes = ov->totalBlocks << TB376FC_COW_BLOCK_SHIFT;
    if (byteOffset > diskBytes || byteLen > (diskBytes - byteOffset)) {
        return TB376FC_NVRAM_ERR_OUT_OF_RANGE;
    }
    if (byteLen == 0ULL) return TB376FC_NVRAM_OK;

    // Pre-check available capacity so multi-block byte writes are atomic wrt slot exhaustion
    const uint64_t firstLba = byteOffset >> TB376FC_COW_BLOCK_SHIFT;
    const uint64_t lastLba  = (byteOffset + byteLen - 1ULL) >> TB376FC_COW_BLOCK_SHIFT;
    uint32_t neededNew = 0U;
    for (uint64_t chkLba = firstLba; chkLba <= lastLba; ++chkLba) {
        if (cowFindSlot(ov, chkLba) < 0) {
            ++neededNew;
            if (neededNew > (ov->maxSlots - ov->usedSlots)) {
                return TB376FC_NVRAM_ERR_NO_SPACE;
            }
        }
    }

    uint64_t curOff = byteOffset;
    uint64_t rem = byteLen;
    size_t srcPos = 0U;

    while (rem > 0ULL) {
        const uint64_t lba = curOff >> TB376FC_COW_BLOCK_SHIFT;
        const uint32_t inBlk = static_cast<uint32_t>(curOff & (TB376FC_COW_BLOCK_BYTES - 1ULL));
        const uint32_t chunk = (rem < static_cast<uint64_t>(TB376FC_COW_BLOCK_BYTES - inBlk))
                                   ? static_cast<uint32_t>(rem)
                                   : (TB376FC_COW_BLOCK_BYTES - inBlk);
        if (inBlk == 0U && chunk == TB376FC_COW_BLOCK_BYTES) {
            const int rc = cowPutSingleBlockInternal(ov, lba, inBuf + srcPos, ov->currentTxSeq, true);
            if (rc != TB376FC_NVRAM_OK) return rc;
        } else {
            // Zero-stack partial-block CoW read-modify-write directly in target pagePool slot
            int32_t slot = cowFindSlot(ov, lba);
            if (slot >= 0) {
                uint8_t *slotBuf = ov->pagePool + static_cast<size_t>(slot) * TB376FC_COW_BLOCK_BYTES;
                memcpy(slotBuf + inBlk, inBuf + srcPos, chunk);
                const int rc = cowPutSingleBlockInternal(ov, lba, slotBuf, ov->currentTxSeq, true);
                if (rc != TB376FC_NVRAM_OK) return rc;
            } else {
                const int32_t freeSlot = cowFindFreeSlotIndex(ov);
                if (freeSlot < 0) return TB376FC_NVRAM_ERR_NO_SPACE;
                uint8_t *slotBuf = ov->pagePool + static_cast<size_t>(freeSlot) * TB376FC_COW_BLOCK_BYTES;
                if (ov->baseRead) {
                    if (ov->baseRead(ov->baseCtx, lba, 1U, slotBuf) != 0) {
                        return TB376FC_NVRAM_ERR_IO;
                    }
                    ov->readBaseFallbacks += 1ULL;
                } else {
                    memset(slotBuf, 0, TB376FC_COW_BLOCK_BYTES);
                }
                memcpy(slotBuf + inBlk, inBuf + srcPos, chunk);
                const int rc = cowPutSingleBlockInternal(ov, lba, slotBuf, ov->currentTxSeq, true);
                if (rc != TB376FC_NVRAM_OK) return rc;
            }
        }
        curOff += chunk;
        rem -= chunk;
        srcPos += chunk;
    }
    return TB376FC_NVRAM_OK;
}

size_t tb376fc_cow_estimate_snapshot_bytes(uint32_t dirtySlots) {
    const size_t perRec = sizeof(Tb376fcCowLogWriteRecord) + TB376FC_COW_BLOCK_BYTES;
    const size_t fixed  = sizeof(Tb376fcCowLogHeader) + sizeof(Tb376fcCowLogCommitRecord);
    if (static_cast<size_t>(dirtySlots) > (static_cast<size_t>(-1) - fixed) / perRec) {
        return 0U;
    }
    return fixed + static_cast<size_t>(dirtySlots) * perRec;
}

int tb376fc_cow_init_log_buffer(const Tb376fcBlockCowOverlay *ov,
                                uint8_t *outBuf, size_t outCap, size_t *outUsed) {
    if (!ov || !ov->initialized || !outBuf) return TB376FC_NVRAM_ERR_BAD_ARG;
    if (outCap < sizeof(Tb376fcCowLogHeader)) return TB376FC_NVRAM_ERR_NO_SPACE;

    Tb376fcCowLogHeader hdr{};
    hdr.magic = TB376FC_COW_LOG_MAGIC;
    hdr.version = TB376FC_COW_LOG_VERSION;
    hdr.blockBytes = TB376FC_COW_BLOCK_BYTES;
    hdr.totalBaseBlocks = ov->totalBlocks;
    hdr.baseIdentityTag = ov->baseIdentityTag;
    hdr.headerCrc32c = tb376fc_cow_crc32c(reinterpret_cast<const uint8_t *>(&hdr),
                                          offsetof(Tb376fcCowLogHeader, headerCrc32c));
    memcpy(outBuf, &hdr, sizeof(hdr));
    if (outUsed) *outUsed = sizeof(hdr);
    return TB376FC_NVRAM_OK;
}

int tb376fc_cow_commit_to_log(Tb376fcBlockCowOverlay *ov,
                              uint8_t *logBuf, size_t logCap, size_t *inOutUsed) {
    if (!ov || !ov->initialized || !logBuf || !inOutUsed) {
        return TB376FC_NVRAM_ERR_BAD_ARG;
    }
    if (ov->readOnly) return TB376FC_NVRAM_ERR_READ_ONLY;

    size_t cursor = *inOutUsed;
    if (cursor == 0U) {
        const int irc = tb376fc_cow_init_log_buffer(ov, logBuf, logCap, &cursor);
        if (irc != TB376FC_NVRAM_OK) return irc;
    } else {
        if (cursor < sizeof(Tb376fcCowLogHeader) || cursor > logCap) {
            return TB376FC_NVRAM_ERR_BAD_ARG;
        }
        Tb376fcCowLogHeader hdr{};
        memcpy(&hdr, logBuf, sizeof(hdr));
        const uint32_t expCrc = tb376fc_cow_crc32c(reinterpret_cast<const uint8_t *>(&hdr),
                                                   offsetof(Tb376fcCowLogHeader, headerCrc32c));
        if (hdr.magic != TB376FC_COW_LOG_MAGIC || hdr.headerCrc32c != expCrc) {
            return TB376FC_NVRAM_ERR_BAD_CHECKSUM;
        }
    }

    uint32_t dirtyToEmit = 0U;
    for (uint32_t s = 0U; s < ov->maxSlots; ++s) {
        if (ov->slotMeta[s].inUse && ov->slotMeta[s].dirtyUncommitted) {
            ++dirtyToEmit;
        }
    }
    const size_t perWr = sizeof(Tb376fcCowLogWriteRecord) + TB376FC_COW_BLOCK_BYTES;
    const size_t discBytes = static_cast<size_t>(ov->pendingDiscardCount) * sizeof(Tb376fcCowLogDiscardRecord);
    if (static_cast<size_t>(dirtyToEmit) >
        (static_cast<size_t>(-1) - discBytes - sizeof(Tb376fcCowLogCommitRecord)) / perWr) {
        return TB376FC_NVRAM_ERR_NO_SPACE;
    }
    const size_t txBytes = discBytes + static_cast<size_t>(dirtyToEmit) * perWr + sizeof(Tb376fcCowLogCommitRecord);
    if (txBytes > (logCap - cursor)) {
        return TB376FC_NVRAM_ERR_NO_SPACE;
    }

    const uint64_t txSeq = ov->currentTxSeq;
    uint32_t opCount = 0U;
    uint32_t runningCrc = 0U;

    for (uint32_t d = 0U; d < ov->pendingDiscardCount; ++d) {
        Tb376fcCowLogDiscardRecord dr{};
        dr.recMagic = TB376FC_COW_REC_MAGIC;
        dr.recType = TB376FC_COW_REC_DISCARD;
        dr.txSeq = txSeq;
        dr.lba = ov->pendingDiscards[d].lba;
        dr.blockCount = ov->pendingDiscards[d].blockCount;
        dr.metaCrc32c = tb376fc_cow_crc32c(reinterpret_cast<const uint8_t *>(&dr),
                                           offsetof(Tb376fcCowLogDiscardRecord, metaCrc32c));
        memcpy(logBuf + cursor, &dr, sizeof(dr));
        runningCrc = tb376fc_cow_crc32c_update(runningCrc, logBuf + cursor, sizeof(dr));
        cursor += sizeof(dr);
        ++opCount;
    }

    for (uint32_t s = 0U; s < ov->maxSlots; ++s) {
        const Tb376fcCowSlotMeta &m = ov->slotMeta[s];
        if (!m.inUse || !m.dirtyUncommitted) continue;

        const uint8_t *src4k = ov->pagePool + static_cast<size_t>(s) * TB376FC_COW_BLOCK_BYTES;
        Tb376fcCowLogWriteRecord wr{};
        wr.recMagic = TB376FC_COW_REC_MAGIC;
        wr.recType = TB376FC_COW_REC_WRITE_4K;
        wr.txSeq = txSeq;
        wr.lba = m.lba;
        wr.dataCrc32c = tb376fc_cow_crc32c(src4k, TB376FC_COW_BLOCK_BYTES);
        wr.metaCrc32c = tb376fc_cow_crc32c(reinterpret_cast<const uint8_t *>(&wr),
                                           offsetof(Tb376fcCowLogWriteRecord, metaCrc32c));
        memcpy(logBuf + cursor, &wr, sizeof(wr));
        memcpy(logBuf + cursor + sizeof(wr), src4k, TB376FC_COW_BLOCK_BYTES);
        runningCrc = tb376fc_cow_crc32c_update(runningCrc, logBuf + cursor, perWr);
        cursor += perWr;
        ++opCount;
    }

    Tb376fcCowLogCommitRecord cm{};
    cm.recMagic = TB376FC_COW_REC_MAGIC;
    cm.recType = TB376FC_COW_REC_COMMIT;
    cm.txSeq = txSeq;
    cm.opCount = opCount;
    cm.runningTxCrc32c = runningCrc;
    cm.activeDirtyBlocks = ov->usedSlots;
    cm.commitCrc32c = tb376fc_cow_crc32c(reinterpret_cast<const uint8_t *>(&cm),
                                         offsetof(Tb376fcCowLogCommitRecord, commitCrc32c));
    memcpy(logBuf + cursor, &cm, sizeof(cm));
    cursor += sizeof(cm);

    for (uint32_t s = 0U; s < ov->maxSlots; ++s) {
        if (ov->slotMeta[s].inUse) {
            ov->slotMeta[s].dirtyUncommitted = 0U;
        }
    }
    ov->uncommittedWriteCount = 0U;
    ov->pendingDiscardCount = 0U;
    ov->committedTxSeq = txSeq;
    ov->currentTxSeq = txSeq + 1ULL;
    *inOutUsed = cursor;
    __atomic_store_n(&tb376fc_cow_committed_tx_seq, ov->committedTxSeq, __ATOMIC_RELEASE);
    return TB376FC_NVRAM_OK;
}

int tb376fc_cow_export_log_snapshot(Tb376fcBlockCowOverlay *ov,
                                    uint8_t *outBuf, size_t outCap, size_t *outBytes) {
    if (!ov || !ov->initialized) return TB376FC_NVRAM_ERR_BAD_ARG;
    const size_t need = tb376fc_cow_estimate_snapshot_bytes(ov->usedSlots);
    if (outBytes) *outBytes = need;
    if (need == 0U && ov->usedSlots > 0U) return TB376FC_NVRAM_ERR_NO_SPACE;
    if (!outBuf) return TB376FC_NVRAM_ERR_BAD_ARG;
    if (outCap < need) return TB376FC_NVRAM_ERR_NO_SPACE;

    size_t cursor = 0U;
    const int irc = tb376fc_cow_init_log_buffer(ov, outBuf, outCap, &cursor);
    if (irc != TB376FC_NVRAM_OK) return irc;

    const uint64_t snapSeq = (ov->committedTxSeq > 0ULL) ? ov->committedTxSeq : 1ULL;
    const size_t perWr = sizeof(Tb376fcCowLogWriteRecord) + TB376FC_COW_BLOCK_BYTES;
    uint32_t opCount = 0U;
    uint32_t runningCrc = 0U;

    for (uint32_t s = 0U; s < ov->maxSlots; ++s) {
        const Tb376fcCowSlotMeta &m = ov->slotMeta[s];
        if (!m.inUse) continue;
        const uint8_t *src4k = ov->pagePool + static_cast<size_t>(s) * TB376FC_COW_BLOCK_BYTES;
        Tb376fcCowLogWriteRecord wr{};
        wr.recMagic = TB376FC_COW_REC_MAGIC;
        wr.recType = TB376FC_COW_REC_WRITE_4K;
        wr.txSeq = snapSeq;
        wr.lba = m.lba;
        wr.dataCrc32c = tb376fc_cow_crc32c(src4k, TB376FC_COW_BLOCK_BYTES);
        wr.metaCrc32c = tb376fc_cow_crc32c(reinterpret_cast<const uint8_t *>(&wr),
                                           offsetof(Tb376fcCowLogWriteRecord, metaCrc32c));
        memcpy(outBuf + cursor, &wr, sizeof(wr));
        memcpy(outBuf + cursor + sizeof(wr), src4k, TB376FC_COW_BLOCK_BYTES);
        runningCrc = tb376fc_cow_crc32c_update(runningCrc, outBuf + cursor, perWr);
        cursor += perWr;
        ++opCount;
    }

    Tb376fcCowLogCommitRecord cm{};
    cm.recMagic = TB376FC_COW_REC_MAGIC;
    cm.recType = TB376FC_COW_REC_COMMIT;
    cm.txSeq = snapSeq;
    cm.opCount = opCount;
    cm.runningTxCrc32c = runningCrc;
    cm.activeDirtyBlocks = ov->usedSlots;
    cm.commitCrc32c = tb376fc_cow_crc32c(reinterpret_cast<const uint8_t *>(&cm),
                                         offsetof(Tb376fcCowLogCommitRecord, commitCrc32c));
    memcpy(outBuf + cursor, &cm, sizeof(cm));
    cursor += sizeof(cm);
    if (outBytes) *outBytes = cursor;
    return TB376FC_NVRAM_OK;
}

int tb376fc_cow_replay_log(Tb376fcBlockCowOverlay *ov,
                           const uint8_t *logBuf, size_t logLen,
                           Tb376fcCowReplayStats *outStats) {
    if (!ov || !ov->initialized || !logBuf) return TB376FC_NVRAM_ERR_BAD_ARG;
    if (ov->readOnly) return TB376FC_NVRAM_ERR_READ_ONLY;
    if (logLen < sizeof(Tb376fcCowLogHeader)) return TB376FC_NVRAM_ERR_TRUNCATED;

    Tb376fcCowLogHeader hdr{};
    memcpy(&hdr, logBuf, sizeof(hdr));
    if (hdr.magic != TB376FC_COW_LOG_MAGIC) return TB376FC_NVRAM_ERR_BAD_MAGIC;
    if (hdr.version != TB376FC_COW_LOG_VERSION || hdr.blockBytes != TB376FC_COW_BLOCK_BYTES) {
        return TB376FC_NVRAM_ERR_BAD_VERSION;
    }
    const uint32_t expHdrCrc = tb376fc_cow_crc32c(reinterpret_cast<const uint8_t *>(&hdr),
                                                  offsetof(Tb376fcCowLogHeader, headerCrc32c));
    if (hdr.headerCrc32c != expHdrCrc) return TB376FC_NVRAM_ERR_BAD_CHECKSUM;
    if (hdr.totalBaseBlocks != ov->totalBlocks ||
        (ov->baseIdentityTag != 0ULL && hdr.baseIdentityTag != 0ULL &&
         hdr.baseIdentityTag != ov->baseIdentityTag)) {
        return TB376FC_NVRAM_ERR_OUT_OF_RANGE;
    }

    tb376fc_cow_reset(ov);
    Tb376fcCowReplayStats stats{};
    size_t cursor = sizeof(Tb376fcCowLogHeader);
    const size_t perWr = sizeof(Tb376fcCowLogWriteRecord) + TB376FC_COW_BLOCK_BYTES;

    while (cursor < logLen) {
        // Two-pass transaction verification: verify through valid COMMIT before mutating overlay!
        const size_t txStart = cursor;
        size_t scan = txStart;
        uint64_t txSeq = 0ULL;
        bool hasSeq = false;
        uint32_t seenOps = 0U;
        uint32_t runningCrc = 0U;
        bool committedOk = false;
        size_t commitEnd = txStart;

        while (scan < logLen) {
            if (logLen - scan < 32U) {
                break; // Truncated record header -> torn tail!
            }
            uint32_t magic = 0U;
            memcpy(&magic, logBuf + scan, sizeof(magic));
            const uint8_t rtype = logBuf[scan + 4U];
            if (magic != TB376FC_COW_REC_MAGIC) {
                break;
            }

            if (rtype == TB376FC_COW_REC_WRITE_4K) {
                if (logLen - scan < perWr) break;
                Tb376fcCowLogWriteRecord wr{};
                memcpy(&wr, logBuf + scan, sizeof(wr));
                const uint32_t mc = tb376fc_cow_crc32c(reinterpret_cast<const uint8_t *>(&wr),
                                                       offsetof(Tb376fcCowLogWriteRecord, metaCrc32c));
                if (mc != wr.metaCrc32c || wr.txSeq == 0ULL || wr.lba >= ov->totalBlocks) break;
                if (!hasSeq) {
                    if (wr.txSeq <= stats.lastCommittedTxSeq) break;
                    txSeq = wr.txSeq;
                    hasSeq = true;
                } else if (wr.txSeq != txSeq) {
                    break;
                }
                const uint8_t *d4k = logBuf + scan + sizeof(wr);
                if (tb376fc_cow_crc32c(d4k, TB376FC_COW_BLOCK_BYTES) != wr.dataCrc32c) break;
                runningCrc = tb376fc_cow_crc32c_update(runningCrc, logBuf + scan, perWr);
                ++seenOps;
                scan += perWr;
            } else if (rtype == TB376FC_COW_REC_DISCARD) {
                Tb376fcCowLogDiscardRecord dr{};
                memcpy(&dr, logBuf + scan, sizeof(dr));
                const uint32_t mc = tb376fc_cow_crc32c(reinterpret_cast<const uint8_t *>(&dr),
                                                       offsetof(Tb376fcCowLogDiscardRecord, metaCrc32c));
                if (mc != dr.metaCrc32c || dr.txSeq == 0ULL || dr.blockCount == 0U ||
                    dr.lba > ov->totalBlocks || static_cast<uint64_t>(dr.blockCount) > (ov->totalBlocks - dr.lba)) {
                    break;
                }
                if (!hasSeq) {
                    if (dr.txSeq <= stats.lastCommittedTxSeq) break;
                    txSeq = dr.txSeq;
                    hasSeq = true;
                } else if (dr.txSeq != txSeq) {
                    break;
                }
                runningCrc = tb376fc_cow_crc32c_update(runningCrc, logBuf + scan, sizeof(dr));
                ++seenOps;
                scan += sizeof(dr);
            } else if (rtype == TB376FC_COW_REC_COMMIT) {
                Tb376fcCowLogCommitRecord cm{};
                memcpy(&cm, logBuf + scan, sizeof(cm));
                const uint32_t cc = tb376fc_cow_crc32c(reinterpret_cast<const uint8_t *>(&cm),
                                                       offsetof(Tb376fcCowLogCommitRecord, commitCrc32c));
                if (cc != cm.commitCrc32c || cm.txSeq == 0ULL || cm.txSeq <= stats.lastCommittedTxSeq) {
                    break;
                }
                if (hasSeq && cm.txSeq != txSeq) break;
                if (cm.opCount != seenOps || cm.runningTxCrc32c != runningCrc) break;
                txSeq = cm.txSeq;
                committedOk = true;
                commitEnd = scan + sizeof(cm);
                break;
            } else {
                break;
            }
        }

        if (!committedOk) {
            stats.tornTailDetected = 1U;
            stats.rolledBackRecords = seenOps + ((scan < logLen) ? 1U : 0U);
            stats.rolledBackBytes = static_cast<uint64_t>(logLen - txStart);
            break;
        }

        if (!cowReplayTxFitsInCapacity(ov, logBuf, txStart, commitEnd)) {
            if (outStats) *outStats = stats;
            return TB376FC_NVRAM_ERR_NO_SPACE;
        }

        // Pass 2: transaction verified through COMMIT & capacity checked — apply atomically to overlay
        size_t apply = txStart;
        while (apply + sizeof(Tb376fcCowLogCommitRecord) < commitEnd) {
            const uint8_t rtype = logBuf[apply + 4U];
            if (rtype == TB376FC_COW_REC_DISCARD) {
                Tb376fcCowLogDiscardRecord dr{};
                memcpy(&dr, logBuf + apply, sizeof(dr));
                cowRemoveRangeInternal(ov, dr.lba, dr.blockCount);
                stats.appliedDiscardRecords += 1U;
                apply += sizeof(dr);
            } else {
                Tb376fcCowLogWriteRecord wr{};
                memcpy(&wr, logBuf + apply, sizeof(wr));
                const int prc = cowPutSingleBlockInternal(
                    ov, wr.lba, logBuf + apply + sizeof(wr), txSeq, false);
                if (prc != TB376FC_NVRAM_OK) {
                    return prc;
                }
                stats.appliedWriteRecords += 1U;
                apply += perWr;
            }
        }

        stats.committedTransactions += 1U;
        stats.lastCommittedTxSeq = txSeq;
        ov->committedTxSeq = txSeq;
        ov->currentTxSeq = txSeq + 1ULL;
        __atomic_store_n(&tb376fc_cow_committed_tx_seq, ov->committedTxSeq, __ATOMIC_RELEASE);
        cursor = commitEnd;
    }

    if (outStats) *outStats = stats;
    return TB376FC_NVRAM_OK;
}

} // extern "C"

#ifdef TB376FC_NVRAM_HOST_TEST

namespace {
Tb376fcNvramStore      gHostNvramStore{};
bool                   gHostNvramStarted = false;

Tb376fcBlockCowOverlay gHostCow{};
uint8_t               *gHostCowPages = nullptr;
Tb376fcCowSlotMeta    *gHostCowMeta  = nullptr;
uint32_t              *gHostCowHash  = nullptr;
uint64_t               gHostCowTotalBlocks = 0ULL;
uint64_t               gHostCowIdTag = 0ULL;
Tb376fcCowBaseReadFn   gHostCowBaseRead = nullptr;
void                  *gHostCowBaseCtx = nullptr;
uint32_t               gHostCowMaxSlots = 0U;
bool                   gHostCowConfigured = false;
bool                   gHostCowStarted = false;
} // namespace

extern "C" {

int tb376fc_nvram_ensure_registered(void) {
    return 1;
}

int tb376fc_nvram_probe(void) {
    const uint32_t mode = __atomic_load_n(&tb376fc_nvram_boot_mode, __ATOMIC_ACQUIRE);
    if (mode == TB376FC_NVRAM_MODE_OFF) {
        __atomic_store_n(&tb376fc_nvram_last_probe_rc, TB376FC_NVRAM_ERR_DISABLED, __ATOMIC_RELEASE);
        return TB376FC_NVRAM_ERR_DISABLED;
    }
    __atomic_store_n(&tb376fc_nvram_last_probe_rc, TB376FC_NVRAM_OK, __ATOMIC_RELEASE);
    return TB376FC_NVRAM_OK;
}

int tb376fc_nvram_start(void) {
    const uint32_t mode = __atomic_load_n(&tb376fc_nvram_boot_mode, __ATOMIC_ACQUIRE);
    if (mode == TB376FC_NVRAM_MODE_OFF) return TB376FC_NVRAM_ERR_DISABLED;
    if (mode == TB376FC_NVRAM_MODE_PROBE_RO) return tb376fc_nvram_probe();
    if (!gHostNvramStore.initialized) {
        const int rc = tb376fc_nvram_store_init(&gHostNvramStore, TB376FC_NVRAM_DEFAULT_BANKS,
                                                TB376FC_NVRAM_VER_1, 0U, 0);
        if (rc != TB376FC_NVRAM_OK) return rc;
    }
    gHostNvramStarted = true;
    return TB376FC_NVRAM_OK;
}

void tb376fc_nvram_stop(void) {
    gHostNvramStarted = false;
}

int tb376fc_nvram_export_snapshot(uint8_t *outBuf, size_t outCap, size_t *outBytes) {
    if (!gHostNvramStarted || !gHostNvramStore.initialized) return TB376FC_NVRAM_ERR_DISABLED;
    return tb376fc_nvram_store_export_snapshot(&gHostNvramStore, outBuf, outCap, outBytes);
}

int tb376fc_nvram_import_snapshot(const uint8_t *inBuf, size_t inLen) {
    if (!gHostNvramStarted) return TB376FC_NVRAM_ERR_DISABLED;
    return tb376fc_nvram_store_import_snapshot(&gHostNvramStore, inBuf, inLen);
}

int tb376fc_cow_kernel_configure(uint64_t totalBlocks, uint64_t baseIdentityTag,
                                 Tb376fcCowBaseReadFn baseRead, void *baseCtx,
                                 uint32_t maxDirtyBlocks) {
    if (totalBlocks == 0ULL || maxDirtyBlocks == 0U) return TB376FC_NVRAM_ERR_BAD_ARG;
    tb376fc_cow_kernel_stop();
    gHostCowTotalBlocks = totalBlocks;
    gHostCowIdTag = baseIdentityTag;
    gHostCowBaseRead = baseRead;
    gHostCowBaseCtx = baseCtx;
    gHostCowMaxSlots = maxDirtyBlocks;
    gHostCowConfigured = true;
    return TB376FC_NVRAM_OK;
}

int tb376fc_cow_kernel_start(void) {
    const uint32_t mode = __atomic_load_n(&tb376fc_cow_boot_mode, __ATOMIC_ACQUIRE);
    if (mode == TB376FC_NVRAM_MODE_OFF || !gHostCowConfigured) return TB376FC_NVRAM_ERR_DISABLED;
    if (gHostCowStarted) return TB376FC_NVRAM_OK;

    uint32_t hashCap = 1U;
    while (hashCap < 2U * gHostCowMaxSlots) {
        hashCap <<= 1U;
    }
    gHostCowPages = new uint8_t[static_cast<size_t>(gHostCowMaxSlots) * TB376FC_COW_BLOCK_BYTES]();
    gHostCowMeta  = new Tb376fcCowSlotMeta[gHostCowMaxSlots]();
    gHostCowHash  = new uint32_t[hashCap]();

    const int readOnly = (mode == TB376FC_NVRAM_MODE_PROBE_RO) ? 1 : 0;
    const int rc = tb376fc_cow_init(&gHostCow, gHostCowTotalBlocks, gHostCowIdTag,
                                    gHostCowBaseRead, gHostCowBaseCtx,
                                    gHostCowPages, gHostCowMaxSlots,
                                    gHostCowMeta, gHostCowHash, hashCap, 0ULL, readOnly);
    if (rc != TB376FC_NVRAM_OK) {
        delete[] gHostCowHash;  gHostCowHash = nullptr;
        delete[] gHostCowMeta;  gHostCowMeta = nullptr;
        delete[] gHostCowPages; gHostCowPages = nullptr;
        return rc;
    }
    gHostCowStarted = true;
    return TB376FC_NVRAM_OK;
}

void tb376fc_cow_kernel_stop(void) {
    gHostCowStarted = false;
    delete[] gHostCowHash;  gHostCowHash = nullptr;
    delete[] gHostCowMeta;  gHostCowMeta = nullptr;
    delete[] gHostCowPages; gHostCowPages = nullptr;
    memset(&gHostCow, 0, sizeof(gHostCow));
}

int tb376fc_cow_kernel_read_blocks(uint64_t lba, uint32_t blockCount, uint8_t *outBuf) {
    if (!gHostCowStarted) return TB376FC_NVRAM_ERR_DISABLED;
    return tb376fc_cow_read_blocks(&gHostCow, lba, blockCount, outBuf);
}

int tb376fc_cow_kernel_write_blocks(uint64_t lba, uint32_t blockCount, const uint8_t *inBuf) {
    if (!gHostCowStarted) return TB376FC_NVRAM_ERR_DISABLED;
    return tb376fc_cow_write_blocks(&gHostCow, lba, blockCount, inBuf);
}

int tb376fc_cow_kernel_export_snapshot(uint8_t *outBuf, size_t outCap, size_t *outBytes) {
    if (!gHostCowStarted) return TB376FC_NVRAM_ERR_DISABLED;
    return tb376fc_cow_export_log_snapshot(&gHostCow, outBuf, outCap, outBytes);
}

int tb376fc_cow_kernel_import_snapshot(const uint8_t *inBuf, size_t inLen,
                                       Tb376fcCowReplayStats *outStats) {
    if (!gHostCowStarted) return TB376FC_NVRAM_ERR_DISABLED;
    return tb376fc_cow_replay_log(&gHostCow, inBuf, inLen, outStats);
}

} // extern "C"

#else // !TB376FC_NVRAM_HOST_TEST — XNU 24A446 arm64e kernel implementation

class Tb376fcNvramController : public IONVRAMController {
    OSDeclareDefaultStructors(Tb376fcNvramController)

    IOLock                   *lock_{nullptr};
    IOBufferMemoryDescriptor *storeDesc_{nullptr};
    Tb376fcNvramStore        *store_{nullptr};

    void seedOrSyncFromChosenLocked();
    void updateRegistryTelemetryLocked();

public:
    bool     init(OSDictionary *properties = nullptr) override;
    bool     start(IOService *provider) override;
    void     stop(IOService *provider) override;
    void     free() override;

    void     sync(void) override;
    IOReturn select(uint32_t bank) override;
    IOReturn eraseBank(void) override;
    IOReturn read(IOByteCount offset, UInt8 *buffer, IOByteCount length) override;
    IOReturn write(IOByteCount offset, UInt8 *buffer, IOByteCount length) override;

    int      exportSnapshotSafe(uint8_t *outBuf, size_t outCap, size_t *outBytes);
    int      importSnapshotSafe(const uint8_t *inBuf, size_t inLen);
};

OSDefineMetaClassAndStructors(Tb376fcNvramController, IONVRAMController)

bool Tb376fcNvramController::init(OSDictionary *properties) {
    if (!IONVRAMController::init(properties)) {
        return false;
    }
    lock_ = IOLockAlloc();
    if (!lock_) {
        return false;
    }
    storeDesc_ = IOBufferMemoryDescriptor::withCapacity(sizeof(Tb376fcNvramStore), kIODirectionInOut);
    if (!storeDesc_ || !storeDesc_->getBytesNoCopy()) {
        OSSafeReleaseNULL(storeDesc_);
        IOLockFree(lock_);
        lock_ = nullptr;
        return false;
    }
    store_ = static_cast<Tb376fcNvramStore *>(storeDesc_->getBytesNoCopy());
    if (tb376fc_nvram_store_init(store_, TB376FC_NVRAM_DEFAULT_BANKS,
                                 TB376FC_NVRAM_VER_1, 0U, 0) != TB376FC_NVRAM_OK) {
        store_ = nullptr;
        OSSafeReleaseNULL(storeDesc_);
        IOLockFree(lock_);
        lock_ = nullptr;
        return false;
    }
    setName("TB376FCNvramController");
    return true;
}

void Tb376fcNvramController::seedOrSyncFromChosenLocked() {
    if (!store_) return;
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    if (!chosen) {
        return;
    }
    OSData *proxy = OSDynamicCast(OSData, chosen->getProperty("nvram-proxy-data"));
    OSData *curBankProp = OSDynamicCast(OSData, chosen->getProperty("nvram-current-bank"));
    uint32_t curBank = 0U;
    if (curBankProp && curBankProp->getLength() == sizeof(uint32_t)) {
        memcpy(&curBank, curBankProp->getBytesNoCopy(), sizeof(curBank));
    }
    if (curBank >= store_->bankCount) {
        curBank = 0U;
    }

    if (proxy && proxy->getLength() == TB376FC_NVRAM_BANK_BYTES) {
        (void)tb376fc_nvram_store_seed_bank0(
            store_,
            static_cast<const uint8_t *>(proxy->getBytesNoCopy()),
            static_cast<uint8_t>(curBank));
    } else if (chosen->getProperty("nvram-bank-size") == nullptr) {
        uint32_t bankBytes = TB376FC_NVRAM_BANK_BYTES;
        uint32_t bankCnt   = store_->bankCount;
        uint32_t bankIdx   = 0U;
        chosen->setProperty("nvram-bank-size", &bankBytes, sizeof(bankBytes));
        chosen->setProperty("nvram-bank-count", &bankCnt, sizeof(bankCnt));
        chosen->setProperty("nvram-current-bank", &bankIdx, sizeof(bankIdx));
        chosen->setProperty("nvram-proxy-data", store_->banks[0], TB376FC_NVRAM_BANK_BYTES);
    }
    chosen->release();
}

void Tb376fcNvramController::updateRegistryTelemetryLocked() {
    if (!store_) return;
    setProperty("TB376FC,NVRAMBankSize", static_cast<uint64_t>(TB376FC_NVRAM_BANK_BYTES), 32U);
    setProperty("TB376FC,NVRAMBankCount", static_cast<uint64_t>(store_->bankCount), 32U);
    setProperty("TB376FC,NVRAMCommittedBank", static_cast<uint64_t>(store_->committedBank), 32U);
    setProperty("TB376FC,NVRAMGeneration", static_cast<uint64_t>(store_->committedGeneration), 32U);
    setProperty("TB376FC,NVRAMSyncCount", static_cast<uint64_t>(store_->syncCount), 32U);
    setProperty("TB376FC,UFSWrites", 0ULL, 32U);
    setProperty("TB376FC,NonDestructiveRAMOnly", kOSBooleanTrue);
}

bool Tb376fcNvramController::start(IOService *provider) {
    if (!provider || !lock_ || !store_ || !IONVRAMController::start(provider)) {
        return false;
    }
    IOLockLock(lock_);
    seedOrSyncFromChosenLocked();
    updateRegistryTelemetryLocked();
    IOLockUnlock(lock_);

    // IONVRAMController::registerService calls super::registerService() and
    // getPlatform()->registerNVRAMController(this), binding IODTNVRAM::_nvramController!
    registerService();
    return true;
}

void Tb376fcNvramController::stop(IOService *provider) {
    IONVRAMController::stop(provider);
}

void Tb376fcNvramController::free() {
    store_ = nullptr;
    OSSafeReleaseNULL(storeDesc_);
    if (lock_) {
        IOLockFree(lock_);
        lock_ = nullptr;
    }
    IONVRAMController::free();
}

IOReturn Tb376fcNvramController::select(uint32_t bank) {
    if (!lock_ || !store_) return kIOReturnNotReady;
    IOLockLock(lock_);
    const int rc = tb376fc_nvram_store_select(store_, bank);
    IOLockUnlock(lock_);
    return (rc == TB376FC_NVRAM_OK) ? kIOReturnSuccess : kIOReturnBadArgument;
}

IOReturn Tb376fcNvramController::eraseBank(void) {
    if (!lock_ || !store_) return kIOReturnNotReady;
    IOLockLock(lock_);
    const int rc = tb376fc_nvram_store_erase_bank(store_);
    IOLockUnlock(lock_);
    return (rc == TB376FC_NVRAM_OK) ? kIOReturnSuccess : kIOReturnNotWritable;
}

IOReturn Tb376fcNvramController::read(IOByteCount offset, UInt8 *buffer, IOByteCount length) {
    if (!lock_ || !store_) return kIOReturnNotReady;
    IOLockLock(lock_);
    const int rc = tb376fc_nvram_store_read(store_, static_cast<uint64_t>(offset),
                                            buffer, static_cast<uint64_t>(length));
    IOLockUnlock(lock_);
    return (rc == TB376FC_NVRAM_OK) ? kIOReturnSuccess : kIOReturnBadArgument;
}

IOReturn Tb376fcNvramController::write(IOByteCount offset, UInt8 *buffer, IOByteCount length) {
    if (!lock_ || !store_) return kIOReturnNotReady;
    IOLockLock(lock_);
    const int rc = tb376fc_nvram_store_write(store_, static_cast<uint64_t>(offset),
                                             buffer, static_cast<uint64_t>(length));
    IOLockUnlock(lock_);
    return (rc == TB376FC_NVRAM_OK) ? kIOReturnSuccess : kIOReturnBadArgument;
}

void Tb376fcNvramController::sync(void) {
    if (!lock_ || !store_) return;
    IOLockLock(lock_);
    (void)tb376fc_nvram_store_sync(store_);
    updateRegistryTelemetryLocked();
    IOLockUnlock(lock_);
}

int Tb376fcNvramController::exportSnapshotSafe(uint8_t *outBuf, size_t outCap, size_t *outBytes) {
    if (!lock_ || !store_) return TB376FC_NVRAM_ERR_IO;
    IOLockLock(lock_);
    const int rc = tb376fc_nvram_store_export_snapshot(store_, outBuf, outCap, outBytes);
    IOLockUnlock(lock_);
    return rc;
}

int Tb376fcNvramController::importSnapshotSafe(const uint8_t *inBuf, size_t inLen) {
    if (!lock_ || !store_) return TB376FC_NVRAM_ERR_IO;
    IOLockLock(lock_);
    const int rc = tb376fc_nvram_store_import_snapshot(store_, inBuf, inLen);
    if (rc == TB376FC_NVRAM_OK) {
        updateRegistryTelemetryLocked();
    }
    IOLockUnlock(lock_);
    return rc;
}

namespace {

IOLock                 *gNvramLifecycleLock = nullptr;
uint32_t                gNvramLockInitState = 0U;
Tb376fcNvramController *gPinnedController   = nullptr;
volatile uint32_t       gNvramPublicActive  = 0U;

IOLock *ensureNvramLifecycleLock() {
    if (__atomic_load_n(&gNvramLockInitState, __ATOMIC_ACQUIRE) == 2U) {
        return gNvramLifecycleLock;
    }
    uint32_t expected = 0U;
    if (__atomic_compare_exchange_n(&gNvramLockInitState, &expected, 1U, false,
                                    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        gNvramLifecycleLock = IOLockAlloc();
        __atomic_store_n(&gNvramLockInitState, (gNvramLifecycleLock != nullptr) ? 2U : 0U, __ATOMIC_RELEASE);
        return gNvramLifecycleLock;
    }
    while (__atomic_load_n(&gNvramLockInitState, __ATOMIC_ACQUIRE) == 1U) {
        IOSleep(1U);
    }
    return gNvramLifecycleLock;
}

int queryNvramBootMode() {
    uint32_t activeVal = 0U;
    uint32_t probeVal  = 0U;
    const int hasActive = PE_parse_boot_argn("tb376fc-nvram", &activeVal, sizeof(activeVal)) ? 1 : 0;
    const int hasProbe  = PE_parse_boot_argn("tb376fc-nvram-probe", &probeVal, sizeof(probeVal)) ? 1 : 0;
    const int mode = tb376fc_nvram_resolve_boot_mode(hasActive, activeVal, hasProbe, probeVal);
    __atomic_store_n(&tb376fc_nvram_boot_mode, static_cast<uint32_t>(mode), __ATOMIC_RELEASE);
    return mode;
}

int queryCowBootMode() {
    uint32_t activeVal = 0U;
    uint32_t probeVal  = 0U;
    const int hasActive = PE_parse_boot_argn("tb376fc-cow-overlay", &activeVal, sizeof(activeVal)) ? 1 : 0;
    const int hasProbe  = PE_parse_boot_argn("tb376fc-cow-probe", &probeVal, sizeof(probeVal)) ? 1 : 0;
    const int mode = tb376fc_cow_resolve_boot_mode(hasActive, activeVal, hasProbe, probeVal);
    __atomic_store_n(&tb376fc_cow_boot_mode, static_cast<uint32_t>(mode), __ATOMIC_RELEASE);
    return mode;
}

struct CowKernelRuntime {
    IOLock                   *ioLock{nullptr};
    IOBufferMemoryDescriptor *pageDesc{nullptr};
    Tb376fcCowSlotMeta       *slotMeta{nullptr};
    uint32_t                 *hashBuckets{nullptr};
    uint32_t                  maxSlots{0U};
    uint32_t                  hashCap{0U};
    volatile uint32_t         stopping{0U};
    volatile uint32_t         activeCallers{0U};
    Tb376fcBlockCowOverlay    overlay{};
};

uint64_t             gCowCfgTotalBlocks = 0ULL;
uint64_t             gCowCfgIdentityTag = 0ULL;
Tb376fcCowBaseReadFn gCowCfgBaseRead    = nullptr;
void                *gCowCfgBaseCtx     = nullptr;
uint32_t             gCowCfgMaxSlots    = 0U;
bool                 gCowConfigured     = false;
CowKernelRuntime    *gCowRuntime        = nullptr;

void freeCowRuntimeObject(CowKernelRuntime *rt) {
    if (!rt) return;
    if (rt->hashBuckets) {
        IODeleteData(rt->hashBuckets, uint32_t, rt->hashCap);
    }
    if (rt->slotMeta) {
        IODeleteData(rt->slotMeta, Tb376fcCowSlotMeta, rt->maxSlots);
    }
    OSSafeReleaseNULL(rt->pageDesc);
    if (rt->ioLock) {
        IOLockFree(rt->ioLock);
    }
    IODelete(rt, CowKernelRuntime, 1);
}

void detachAndDrainCowRuntime(IOLock *lk) {
    IOLockLock(lk);
    CowKernelRuntime *rt = gCowRuntime;
    if (rt) {
        __atomic_store_n(&rt->stopping, 1U, __ATOMIC_RELEASE);
        gCowRuntime = nullptr;
    }
    IOLockUnlock(lk);
    if (!rt) return;
    while (__atomic_load_n(&rt->activeCallers, __ATOMIC_ACQUIRE) != 0U) {
        IOSleep(1U);
    }
    freeCowRuntimeObject(rt);
}

CowKernelRuntime *acquireCowRuntime() {
    IOLock *lk = ensureNvramLifecycleLock();
    if (!lk) return nullptr;
    IOLockLock(lk);
    CowKernelRuntime *rt = gCowRuntime;
    if (rt && __atomic_load_n(&rt->stopping, __ATOMIC_ACQUIRE) == 0U) {
        __atomic_fetch_add(&rt->activeCallers, 1U, __ATOMIC_ACQ_REL);
    } else {
        rt = nullptr;
    }
    IOLockUnlock(lk);
    return rt;
}

void releaseCowRuntime(CowKernelRuntime *rt) {
    if (!rt) return;
    IOLock *lk = ensureNvramLifecycleLock();
    if (lk) IOLockLock(lk);
    __atomic_fetch_sub(&rt->activeCallers, 1U, __ATOMIC_ACQ_REL);
    if (lk) IOLockUnlock(lk);
}

} // namespace

extern "C" {

int tb376fc_nvram_probe(void) {
    const int mode = queryNvramBootMode();
    if (mode == TB376FC_NVRAM_MODE_OFF) {
        __atomic_store_n(&tb376fc_nvram_last_probe_rc, TB376FC_NVRAM_ERR_DISABLED, __ATOMIC_RELEASE);
        return TB376FC_NVRAM_ERR_DISABLED;
    }
    uint32_t chosenBankBytes = 0U;
    uint32_t chosenGen = 0U;
    int proxyValid = 0;
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    if (chosen) {
        OSData *bsz = OSDynamicCast(OSData, chosen->getProperty("nvram-bank-size"));
        if (bsz && bsz->getLength() == sizeof(uint32_t)) {
            memcpy(&chosenBankBytes, bsz->getBytesNoCopy(), sizeof(chosenBankBytes));
        }
        OSData *proxy = OSDynamicCast(OSData, chosen->getProperty("nvram-proxy-data"));
        if (proxy && proxy->getLength() == TB376FC_NVRAM_BANK_BYTES) {
            Tb376fcNvramBankInfo info{};
            if (tb376fc_nvram_validate_bank(static_cast<const uint8_t *>(proxy->getBytesNoCopy()), &info) == TB376FC_NVRAM_OK) {
                proxyValid = 1;
                chosenGen = info.generation;
            }
        }
        chosen->release();
    }
    IOLog("[tb376fc-nvram] RO probe mode=%d chosen_bank_bytes=%u proxy_valid=%d gen=%u ufs_writes=0\n",
          mode, chosenBankBytes, proxyValid, chosenGen);
    __atomic_store_n(&tb376fc_nvram_last_probe_rc, TB376FC_NVRAM_OK, __ATOMIC_RELEASE);
    return TB376FC_NVRAM_OK;
}

int tb376fc_nvram_start(void) {
    const int mode = queryNvramBootMode();
    if (mode == TB376FC_NVRAM_MODE_OFF) {
        return TB376FC_NVRAM_ERR_DISABLED;
    }
    if (mode == TB376FC_NVRAM_MODE_PROBE_RO) {
        return tb376fc_nvram_probe();
    }
    if (!tb376fc_nvram_ensure_registered()) {
        return TB376FC_NVRAM_ERR_IO;
    }

    IOLock *lk = ensureNvramLifecycleLock();
    if (!lk) return TB376FC_NVRAM_ERR_IO;

    IOLockLock(lk);
    if (gPinnedController != nullptr) {
        // Pinned singleton stays registered with IODTNVRAM::_nvramController (0 UAF risk)
        __atomic_store_n(&gNvramPublicActive, 1U, __ATOMIC_RELEASE);
        IOLockUnlock(lk);
        return TB376FC_NVRAM_OK;
    }

    IOService *platform = IOService::getPlatform();
    if (!platform) {
        IOLockUnlock(lk);
        return TB376FC_NVRAM_ERR_IO;
    }

    Tb376fcNvramController *ctrl = OSTypeAlloc(Tb376fcNvramController);
    if (!ctrl) {
        IOLockUnlock(lk);
        return TB376FC_NVRAM_ERR_IO;
    }
    if (!ctrl->init(nullptr)) {
        ctrl->release();
        IOLockUnlock(lk);
        return TB376FC_NVRAM_ERR_IO;
    }
    if (!ctrl->attach(platform)) {
        ctrl->release();
        IOLockUnlock(lk);
        return TB376FC_NVRAM_ERR_IO;
    }
    if (!ctrl->start(platform)) {
        ctrl->detach(platform);
        ctrl->release();
        IOLockUnlock(lk);
        return TB376FC_NVRAM_ERR_IO;
    }

    // Keep ctrl retained in gPinnedController forever because XNU's IONVRAMCHRPHandler::setController
    // stores an unretained raw IONVRAMController* in _nvramController!
    gPinnedController = ctrl;
    __atomic_store_n(&gNvramPublicActive, 1U, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_nvram_last_probe_rc, TB376FC_NVRAM_OK, __ATOMIC_RELEASE);
    IOLockUnlock(lk);

    IOLog("[tb376fc-nvram] Registered RAM-backed CHRP IONVRAMController (2x8KiB banks, 0 UFS writes)\n");
    return TB376FC_NVRAM_OK;
}

void tb376fc_nvram_stop(void) {
    IOLock *lk = ensureNvramLifecycleLock();
    if (!lk) return;
    IOLockLock(lk);
    __atomic_store_n(&gNvramPublicActive, 0U, __ATOMIC_RELEASE);
    IOLockUnlock(lk);
}

int tb376fc_nvram_export_snapshot(uint8_t *outBuf, size_t outCap, size_t *outBytes) {
    IOLock *lk = ensureNvramLifecycleLock();
    if (!lk) return TB376FC_NVRAM_ERR_IO;
    IOLockLock(lk);
    Tb376fcNvramController *ctrl = (__atomic_load_n(&gNvramPublicActive, __ATOMIC_ACQUIRE) != 0U)
                                       ? gPinnedController
                                       : nullptr;
    IOLockUnlock(lk);
    if (!ctrl) return TB376FC_NVRAM_ERR_DISABLED;
    return ctrl->exportSnapshotSafe(outBuf, outCap, outBytes);
}

int tb376fc_nvram_import_snapshot(const uint8_t *inBuf, size_t inLen) {
    IOLock *lk = ensureNvramLifecycleLock();
    if (!lk) return TB376FC_NVRAM_ERR_IO;
    IOLockLock(lk);
    Tb376fcNvramController *ctrl = (__atomic_load_n(&gNvramPublicActive, __ATOMIC_ACQUIRE) != 0U)
                                       ? gPinnedController
                                       : nullptr;
    IOLockUnlock(lk);
    if (!ctrl) return TB376FC_NVRAM_ERR_DISABLED;
    return ctrl->importSnapshotSafe(inBuf, inLen);
}

int tb376fc_cow_kernel_configure(uint64_t totalBlocks, uint64_t baseIdentityTag,
                                 Tb376fcCowBaseReadFn baseRead, void *baseCtx,
                                 uint32_t maxDirtyBlocks) {
    if (totalBlocks == 0ULL || maxDirtyBlocks == 0U ||
        maxDirtyBlocks > (0x40000000U / TB376FC_COW_BLOCK_BYTES)) {
        return TB376FC_NVRAM_ERR_BAD_ARG;
    }
    IOLock *lk = ensureNvramLifecycleLock();
    if (!lk) return TB376FC_NVRAM_ERR_IO;
    detachAndDrainCowRuntime(lk);
    IOLockLock(lk);
    gCowCfgTotalBlocks = totalBlocks;
    gCowCfgIdentityTag = baseIdentityTag;
    gCowCfgBaseRead    = baseRead;
    gCowCfgBaseCtx     = baseCtx;
    gCowCfgMaxSlots    = maxDirtyBlocks;
    gCowConfigured     = true;
    IOLockUnlock(lk);
    return TB376FC_NVRAM_OK;
}

int tb376fc_cow_kernel_start(void) {
    const int mode = queryCowBootMode();
    if (mode == TB376FC_NVRAM_MODE_OFF) {
        return TB376FC_NVRAM_ERR_DISABLED;
    }
    IOLock *lk = ensureNvramLifecycleLock();
    if (!lk) return TB376FC_NVRAM_ERR_IO;

    IOLockLock(lk);
    if (!gCowConfigured) {
        IOLockUnlock(lk);
        return TB376FC_NVRAM_ERR_DISABLED;
    }
    if (gCowRuntime != nullptr) {
        IOLockUnlock(lk);
        return TB376FC_NVRAM_OK;
    }

    uint32_t hashCap = 1U;
    while (hashCap < 2U * gCowCfgMaxSlots) {
        if (hashCap > 0x40000000U) {
            IOLockUnlock(lk);
            return TB376FC_NVRAM_ERR_OUT_OF_RANGE;
        }
        hashCap <<= 1U;
    }

    CowKernelRuntime *rt = IONew(CowKernelRuntime, 1);
    if (!rt) {
        IOLockUnlock(lk);
        return TB376FC_NVRAM_ERR_NO_SPACE;
    }
    memset(rt, 0, sizeof(*rt));
    rt->maxSlots = gCowCfgMaxSlots;
    rt->hashCap  = hashCap;
    rt->ioLock   = IOLockAlloc();
    const vm_size_t poolBytes = static_cast<vm_size_t>(gCowCfgMaxSlots) * TB376FC_COW_BLOCK_BYTES;
    const IOOptionBits mdOpts = static_cast<IOOptionBits>(kIODirectionInOut) |
                                static_cast<IOOptionBits>(kIOMemoryKernelUserShared);
    rt->pageDesc = IOBufferMemoryDescriptor::withOptions(
        mdOpts, poolBytes, TB376FC_COW_BLOCK_BYTES);
    rt->slotMeta    = IONewZeroData(Tb376fcCowSlotMeta, gCowCfgMaxSlots);
    rt->hashBuckets = IONewZeroData(uint32_t, hashCap);

    if (!rt->ioLock || !rt->pageDesc || !rt->slotMeta || !rt->hashBuckets ||
        !rt->pageDesc->getBytesNoCopy()) {
        freeCowRuntimeObject(rt);
        IOLockUnlock(lk);
        return TB376FC_NVRAM_ERR_NO_SPACE;
    }

    const int readOnly = (mode == TB376FC_NVRAM_MODE_PROBE_RO) ? 1 : 0;
    const int rc = tb376fc_cow_init(
        &rt->overlay, gCowCfgTotalBlocks, gCowCfgIdentityTag,
        gCowCfgBaseRead, gCowCfgBaseCtx,
        static_cast<uint8_t *>(rt->pageDesc->getBytesNoCopy()),
        rt->maxSlots, rt->slotMeta, rt->hashBuckets, rt->hashCap, 0ULL, readOnly);
    if (rc != TB376FC_NVRAM_OK) {
        freeCowRuntimeObject(rt);
        IOLockUnlock(lk);
        return rc;
    }

    gCowRuntime = rt;
    IOLockUnlock(lk);
    IOLog("[tb376fc-cow] Started 4KiB RAM CoW block overlay (slots=%u, mode=%d, 0 UFS writes)\n",
          gCowCfgMaxSlots, mode);
    return TB376FC_NVRAM_OK;
}

void tb376fc_cow_kernel_stop(void) {
    IOLock *lk = ensureNvramLifecycleLock();
    if (!lk) return;
    detachAndDrainCowRuntime(lk);
}

int tb376fc_cow_kernel_read_blocks(uint64_t lba, uint32_t blockCount, uint8_t *outBuf) {
    CowKernelRuntime *rt = acquireCowRuntime();
    if (!rt) return TB376FC_NVRAM_ERR_DISABLED;
    IOLockLock(rt->ioLock);
    const int rc = tb376fc_cow_read_blocks(&rt->overlay, lba, blockCount, outBuf);
    IOLockUnlock(rt->ioLock);
    releaseCowRuntime(rt);
    return rc;
}

int tb376fc_cow_kernel_write_blocks(uint64_t lba, uint32_t blockCount, const uint8_t *inBuf) {
    CowKernelRuntime *rt = acquireCowRuntime();
    if (!rt) return TB376FC_NVRAM_ERR_DISABLED;
    IOLockLock(rt->ioLock);
    const int rc = tb376fc_cow_write_blocks(&rt->overlay, lba, blockCount, inBuf);
    IOLockUnlock(rt->ioLock);
    releaseCowRuntime(rt);
    return rc;
}

int tb376fc_cow_kernel_export_snapshot(uint8_t *outBuf, size_t outCap, size_t *outBytes) {
    CowKernelRuntime *rt = acquireCowRuntime();
    if (!rt) return TB376FC_NVRAM_ERR_DISABLED;
    IOLockLock(rt->ioLock);
    const int rc = tb376fc_cow_export_log_snapshot(&rt->overlay, outBuf, outCap, outBytes);
    IOLockUnlock(rt->ioLock);
    releaseCowRuntime(rt);
    return rc;
}

int tb376fc_cow_kernel_import_snapshot(const uint8_t *inBuf, size_t inLen,
                                       Tb376fcCowReplayStats *outStats) {
    CowKernelRuntime *rt = acquireCowRuntime();
    if (!rt) return TB376FC_NVRAM_ERR_DISABLED;
    IOLockLock(rt->ioLock);
    const int rc = tb376fc_cow_replay_log(&rt->overlay, inBuf, inLen, outStats);
    IOLockUnlock(rt->ioLock);
    releaseCowRuntime(rt);
    return rc;
}

} // extern "C"

#endif // !TB376FC_NVRAM_HOST_TEST
