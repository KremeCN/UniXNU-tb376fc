// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef TB376FC_SM8735_UFS_RO_PROBE_H
#define TB376FC_SM8735_UFS_RO_PROBE_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

enum {
    SM8735_UFS_OK = 0,
    SM8735_UFS_ERR_ARG = -1,
    SM8735_UFS_ERR_MMIO = -2,
    SM8735_UFS_ERR_CLOCKS_OFF = -3,
    SM8735_UFS_ERR_SMMU_BOUNDS = -4,
    SM8735_UFS_ERR_SMMU_ADDR_WIDTH = -5,
    SM8735_UFS_ERR_SMMU_FAULT = -6,
    SM8735_UFS_ERR_SMMU_NO_SLOT = -7,
    SM8735_UFS_ERR_SMMU_PROGRAM = -8,
    SM8735_UFS_ERR_HC_NOT_READY = -9,
    SM8735_UFS_ERR_MCQ_ACTIVE = -10,
    SM8735_UFS_ERR_DB_BUSY = -11,
    SM8735_UFS_ERR_DMA_INVALID = -12,
    SM8735_UFS_ERR_RO_REJECTED = -13,
    SM8735_UFS_ERR_TIMEOUT = -14,
    SM8735_UFS_ERR_UTP_FAIL = -15,
    SM8735_UFS_ERR_SCSI_FAIL = -16,
    SM8735_UFS_ERR_SECTOR_SIZE = -17,
    SM8735_UFS_ERR_GPT_INVALID = -18,
    SM8735_UFS_ERR_USERDATA_MISMATCH = -19
};

#define SM8735_GCC_BASE UINT64_C(0x00100000)
#define SM8735_GCC_WINDOW UINT64_C(0x100000)

#define SM8735_GCC_UFS_PHY_BCR UINT32_C(0x77000)
#define SM8735_GCC_UFS_PHY_GDSCR UINT32_C(0x77004)
#define SM8735_GCC_UFS_MEM_PHY_GDSCR UINT32_C(0x9e000)
#define SM8735_GCC_GDSCR_PWR_ON UINT32_C(0x80000000)

#define SM8735_GCC_UFS_PHY_AXI_CBCR UINT32_C(0x77018)
#define SM8735_GCC_UFS_PHY_AHB_CBCR UINT32_C(0x77028)
#define SM8735_GCC_UFS_PHY_TX_SYM0_CBCR UINT32_C(0x7702c)
#define SM8735_GCC_UFS_PHY_RX_SYM0_CBCR UINT32_C(0x77030)
#define SM8735_GCC_UFS_PHY_UNIPRO_CORE_CBCR UINT32_C(0x7706c)
#define SM8735_GCC_UFS_PHY_ICE_CORE_CBCR UINT32_C(0x7707c)
#define SM8735_GCC_UFS_PHY_PHY_AUX_CBCR UINT32_C(0x770bc)
#define SM8735_GCC_UFS_PHY_RX_SYM1_CBCR UINT32_C(0x770d8)
#define SM8735_GCC_AGGRE_UFS_PHY_AXI_CBCR UINT32_C(0x770f4)

#define SM8735_APPS_SMMU_BASE UINT64_C(0x15000000)
#define SM8735_APPS_SMMU_WINDOW UINT64_C(0x100000)
#define SM8735_UFS_SMMU_SID UINT32_C(0x60)

#define SM8735_SMMU_GR0_sCR0 UINT32_C(0x000)
#define SM8735_SMMU_GR0_IDR0 UINT32_C(0x020)
#define SM8735_SMMU_GR0_IDR1 UINT32_C(0x024)
#define SM8735_SMMU_GR0_IDR2 UINT32_C(0x028)
#define SM8735_SMMU_GR0_sGFSR UINT32_C(0x048)
#define SM8735_SMMU_GR0_SMR_BASE UINT32_C(0x800)
#define SM8735_SMMU_GR0_S2CR_BASE UINT32_C(0xc00)
#define SM8735_SMMU_GR1_CBA2R_OFF UINT32_C(0x800)
#define SM8735_SMMU_CB_SCTLR_OFF UINT32_C(0x000)
#define SM8735_SMMU_CB_FSR_OFF UINT32_C(0x058)
#define SM8735_SMMU_CBAR_S1_BYPASS UINT32_C(0x10000)
#define SM8735_SMMU_CBA2R_VA64 UINT32_C(0x1)

#define SM8735_UFS_HC_BASE UINT64_C(0x01d84000)
#define SM8735_UFS_HC_WINDOW UINT64_C(0x3000)

#define SM8735_UFS_REG_CAP UINT32_C(0x000)
#define SM8735_UFS_REG_MCQCAP UINT32_C(0x004)
#define SM8735_UFS_REG_VER UINT32_C(0x008)
#define SM8735_UFS_REG_IS UINT32_C(0x020)
#define SM8735_UFS_REG_UICCMD UINT32_C(0x090)
#define SM8735_UFS_REG_UICCMDARG1 UINT32_C(0x094)
#define SM8735_UFS_REG_UICCMDARG2 UINT32_C(0x098)
#define SM8735_UFS_REG_UICCMDARG3 UINT32_C(0x09c)
#define SM8735_UFS_UIC_DME_HIBERNATE_EXIT UINT32_C(0x18)
#define SM8735_UFS_REG_HCS UINT32_C(0x030)
#define SM8735_UFS_REG_HCE UINT32_C(0x034)
#define SM8735_UFS_REG_UTRLBA UINT32_C(0x050)
#define SM8735_UFS_REG_UTRLBAU UINT32_C(0x054)
#define SM8735_UFS_REG_UTRLDBR UINT32_C(0x058)
#define SM8735_UFS_REG_UTRLRSR UINT32_C(0x060)
#define SM8735_UFS_REG_UTMRLRSR UINT32_C(0x080)
#define SM8735_UFS_REG_MEM_CFG UINT32_C(0x300)
#define SM8735_UFS_REG_MCQ_CFG UINT32_C(0x380)

#define SM8735_HIGH_DRAM_BASE UINT64_C(0x8c0000000)
#define SM8735_HIGH_DRAM_END UINT64_C(0xa00000000)

#define SM8735_LUN0_SECTOR_SIZE UINT32_C(4096)
#define SM8735_USERDATA_PART_INDEX UINT32_C(17)
#define SM8735_USERDATA_FIRST_LBA UINT64_C(6419880)
#define SM8735_USERDATA_LAST_LBA UINT64_C(59293690)

#define SM8735_UFS_UCD_OFFSET UINT32_C(0x400)
#define SM8735_UFS_RSP_OFFSET UINT32_C(0x080)
#define SM8735_UFS_RSP_MAX_BYTES UINT32_C(512)
#define SM8735_UFS_PRDT_OFFSET UINT32_C(0x280)

typedef struct {
    void *ctx;
    int (*read32)(void *ctx, uint64_t physAddr, uint32_t *outVal);
    int (*write32)(void *ctx, uint64_t physAddr, uint32_t value);
    void (*dsb)(void *ctx);
    void (*udelay)(void *ctx, uint32_t usec);
    void (*cacheCleanInvalidate)(void *ctx, void *va, uint64_t pa, size_t bytes);
} Sm8735UfsRoOps;

typedef struct {
    uint8_t *ctrlVirt;
    uint64_t ctrlPhys;
    size_t ctrlBytes;
    uint8_t *dataVirt;
    uint64_t dataPhys;
    size_t dataBytes;
} Sm8735UfsDmaBufs;

typedef struct {
    uint32_t bcr;
    uint32_t phyGdscr;
    uint32_t memPhyGdscr;
    uint32_t axi;
    uint32_t ahb;
    uint32_t txSym0;
    uint32_t rxSym0;
    uint32_t uniproCore;
    uint32_t iceCore;
    uint32_t phyAux;
    uint32_t rxSym1;
    uint32_t aggreAxi;
    bool phyGdsOn;
    bool memPhyGdsOn;
    bool axiRunning;
    bool ahbEnabled;
    bool clocksReady;
} Sm8735UfsGccSnapshot;

typedef struct {
    uint32_t scr0;
    uint32_t idr0;
    uint32_t idr1;
    uint32_t idr2;
    uint32_t sgfsr;
    uint32_t numCb;
    uint32_t numS2Cb;
    uint32_t numSmrg;
    uint32_t pageShift;
    uint32_t globalPages;
    uint64_t pageSize;
    uint64_t totalBytes;
    uint32_t exids;
    uint32_t useExids;
    uint32_t sms;
    uint32_t iasBits;
    uint32_t oasBits;
    uint32_t ubsBits;
    bool boundsOk;
    bool highDramCovered;
    bool sgfsrClean;
    uint32_t matchingSmrCount;
    int32_t matchingSmrSlot;
    uint32_t matchingSmrVal;
    uint32_t matchingS2crVal;
    bool matchingMaskedOrShared;
    int32_t exclusiveBank;
    int32_t freeSmrSlot;
    int32_t highestFreeBank;
    int32_t targetSmrSlot;
    int32_t targetBank;
    bool reusedExistingSmr;
    bool planValid;
} Sm8735UfsSmmuSnapshot;

typedef struct {
    bool probed;
    uint32_t cap;
    uint32_t mcqcap;
    uint32_t ver;
    uint32_t is;
    uint32_t hcs;
    uint32_t hce;
    uint32_t utrlba;
    uint32_t utrlbau;
    uint32_t utrldbr;
    uint32_t utrlrsr;
    uint32_t utmrlrsr;
    uint32_t memCfg;
    uint32_t mcqCfg;
    bool cap64;
    bool capMcqs;
    bool capLsdbsUnsupported;
    uint32_t nutrs;
    bool mcqActive;
    bool hceEnabled;
    bool devicePresent;
    bool sdbIdle;
    bool u0TakeoverReady;
} Sm8735UfsHcSnapshot;

typedef struct {
    int status;
    Sm8735UfsGccSnapshot gcc;
    Sm8735UfsSmmuSnapshot smmu;
    Sm8735UfsHcSnapshot hc;
} Sm8735UfsStageU0Result;

typedef struct {
    int status;
    Sm8735UfsStageU0Result u0;
    bool smmuProgrammed;
    int32_t programmedSlot;
    int32_t programmedBank;
    uint32_t postProgramSgfsr;
    bool nopOk;
    bool flagOk;
    uint8_t fDeviceInit;
    bool powerModeOk;
    uint8_t bCurrentPowerModeInitial;
    uint8_t bCurrentPowerModeAfter;
    bool wakeIssued;
    bool wakeOk;
    bool turOk;
    bool inquiryOk;
    char vendor[9];
    char product[17];
    char rev[5];
    bool readCap10Ok;
    uint32_t blockSize;
    uint64_t lastLba;
    bool gptHeaderOk;
    bool gptEntriesOk;
    bool userdataMatchOk;
    uint32_t gptNumEntries;
    uint32_t gptEntrySize;
    uint32_t gptHeaderCrc;
    uint32_t gptEntriesCrc;
    uint64_t userdataFirstLba;
    uint64_t userdataLastLba;
    uint32_t h8ExitRc;
    uint32_t postExecSgfsr;
    uint32_t postExecIs;
    uint32_t postExecHcs;
    uint32_t postExecRsr;
    uint32_t postExecDbr;
    uint32_t postExecOcs;
    uint32_t failStep;
} Sm8735UfsStageU1Result;

static inline void sm8735UfsZero(void *dst, size_t n) {
    uint8_t *p = (uint8_t *)dst;
    size_t i;
    for (i = 0; i < n; ++i) {
        p[i] = 0u;
    }
}

static inline void sm8735UfsCopy(void *dst, const void *src, size_t n) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    size_t i;
    for (i = 0; i < n; ++i) {
        d[i] = s[i];
    }
}

static inline uint16_t sm8735UfsReadLe16(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline uint32_t sm8735UfsReadLe32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static inline uint64_t sm8735UfsReadLe64(const uint8_t *p) {
    return (uint64_t)sm8735UfsReadLe32(p) |
           ((uint64_t)sm8735UfsReadLe32(p + 4) << 32);
}

static inline void sm8735UfsWriteLe32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
    p[2] = (uint8_t)((v >> 16) & 0xffu);
    p[3] = (uint8_t)((v >> 24) & 0xffu);
}

static inline uint16_t sm8735UfsReadBe16(const uint8_t *p) {
    return ((uint16_t)p[0] << 8) | (uint16_t)p[1];
}

static inline uint32_t sm8735UfsReadBe32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static inline uint64_t sm8735UfsReadBe64(const uint8_t *p) {
    return ((uint64_t)sm8735UfsReadBe32(p) << 32) |
           (uint64_t)sm8735UfsReadBe32(p + 4);
}

static inline void sm8735UfsWriteBe16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)((v >> 8) & 0xffu);
    p[1] = (uint8_t)(v & 0xffu);
}

static inline void sm8735UfsWriteBe32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)((v >> 24) & 0xffu);
    p[1] = (uint8_t)((v >> 16) & 0xffu);
    p[2] = (uint8_t)((v >> 8) & 0xffu);
    p[3] = (uint8_t)(v & 0xffu);
}

static inline uint32_t sm8735UfsCrc32Update(uint32_t crc, const uint8_t *buf, size_t len) {
    size_t i;
    for (i = 0; i < len; ++i) {
        uint32_t c = crc ^ (uint32_t)buf[i];
        uint32_t b;
        for (b = 0; b < 8u; ++b) {
            c = (c & 1u) ? ((c >> 1) ^ 0xedb88320u) : (c >> 1);
        }
        crc = c;
    }
    return crc;
}

static inline uint32_t sm8735UfsDecodeAddrBits(uint32_t code) {
    switch (code & 0xfu) {
        case 0u: return 32u;
        case 1u: return 36u;
        case 2u: return 40u;
        case 3u: return 42u;
        case 4u: return 44u;
        case 5u: return 48u;
        default: return 0u;
    }
}

static inline uint32_t sm8735UfsMin3U32(uint32_t a, uint32_t b, uint32_t c) {
    uint32_t m = (a < b) ? a : b;
    return (m < c) ? m : c;
}

static inline void sm8735UfsDsb(const Sm8735UfsRoOps *ops) {
    if (ops->dsb) {
        ops->dsb(ops->ctx);
    }
}

static inline void sm8735UfsUdelay(const Sm8735UfsRoOps *ops, uint32_t usec) {
    if (ops->udelay) {
        ops->udelay(ops->ctx, usec);
    }
}

static inline void sm8735UfsCacheFlush(const Sm8735UfsRoOps *ops, void *va, uint64_t pa, size_t bytes) {
    if (ops->cacheCleanInvalidate) {
        ops->cacheCleanInvalidate(ops->ctx, va, pa, bytes);
    }
}

static inline int sm8735UfsValidateReadOnlyRequest(
    const uint32_t utrdWords[8],
    const uint8_t *upiu32,
    uint8_t currentPowerMode) {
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

    if (!utrdWords || !upiu32) {
        return SM8735_UFS_ERR_RO_REJECTED;
    }

    dw0 = utrdWords[0];
    ct = (dw0 >> 28) & 0xfu;
    dd = (dw0 >> 25) & 0x3u;
    prdtL = utrdWords[7] & 0xffffu;
    if (ct != 1u || (dd != 0u && dd != 2u)) {
        return SM8735_UFS_ERR_RO_REJECTED;
    }

    rawByte0 = upiu32[0];
    if ((rawByte0 & 0xc0u) != 0u) {
        return SM8735_UFS_ERR_RO_REJECTED;
    }
    transCode = rawByte0 & 0x3fu;
    flags = upiu32[1];
    lun = upiu32[2];
    dataSegLen = sm8735UfsReadBe16(upiu32 + 10);
    expDataLen = sm8735UfsReadBe32(upiu32 + 12);

    if ((flags & 0x20u) != 0u) {
        return SM8735_UFS_ERR_RO_REJECTED;
    }
    if ((flags & ~0x43u) != 0u) {
        return SM8735_UFS_ERR_RO_REJECTED;
    }
    if (dataSegLen != 0u) {
        return SM8735_UFS_ERR_RO_REJECTED;
    }

    if (transCode == 0x00u) {
        if (dd != 0u || prdtL != 0u || flags != 0x00u || expDataLen != 0u) {
            return SM8735_UFS_ERR_RO_REJECTED;
        }
        return SM8735_UFS_OK;
    }

    if (transCode == 0x16u) {
        uint8_t queryFunc = upiu32[5];
        uint8_t qOpcode = upiu32[12];
        if (dd != 0u || prdtL != 0u || flags != 0x00u) {
            return SM8735_UFS_ERR_RO_REJECTED;
        }
        if (queryFunc != 0x01u) {
            return SM8735_UFS_ERR_RO_REJECTED;
        }
        if (qOpcode != 0x01u && qOpcode != 0x03u && qOpcode != 0x05u) {
            return SM8735_UFS_ERR_RO_REJECTED;
        }
        return SM8735_UFS_OK;
    }

    if (transCode == 0x01u) {
        const uint8_t *cdb = upiu32 + 16;
        uint8_t dirFlag = flags & 0x60u;
        uint8_t op = cdb[0];

        cmdSet = upiu32[4] & 0x0fu;
        if (cmdSet != 0u) {
            return SM8735_UFS_ERR_RO_REJECTED;
        }
        if (dirFlag == 0x40u) {
            if (dd != 2u || prdtL == 0u || expDataLen == 0u) {
                return SM8735_UFS_ERR_RO_REJECTED;
            }
        } else if (dirFlag == 0x00u) {
            if (dd != 0u || prdtL != 0u || expDataLen != 0u) {
                return SM8735_UFS_ERR_RO_REJECTED;
            }
        } else {
            return SM8735_UFS_ERR_RO_REJECTED;
        }

        switch (op) {
            case 0x00u:
                return (dirFlag == 0x00u) ? SM8735_UFS_OK : SM8735_UFS_ERR_RO_REJECTED;
            case 0x12u:
                return (dirFlag == 0x40u && expDataLen <= 4096u) ? SM8735_UFS_OK : SM8735_UFS_ERR_RO_REJECTED;
            case 0x25u:
                return (dirFlag == 0x40u && expDataLen >= 8u && expDataLen <= 4096u) ? SM8735_UFS_OK : SM8735_UFS_ERR_RO_REJECTED;
            case 0x9eu:
                if ((cdb[1] & 0x1fu) != 0x10u || dirFlag != 0x40u || expDataLen < 12u || expDataLen > 4096u) {
                    return SM8735_UFS_ERR_RO_REJECTED;
                }
                return SM8735_UFS_OK;
            case 0x28u:
                return (dirFlag == 0x40u && expDataLen <= 4096u) ? SM8735_UFS_OK : SM8735_UFS_ERR_RO_REJECTED;
            case 0x1bu:
                if (dirFlag != 0x00u || lun != 0xd0u || currentPowerMode != 0x33u ||
                    (cdb[4] & 0xf2u) != 0x10u) {
                    return SM8735_UFS_ERR_RO_REJECTED;
                }
                return SM8735_UFS_OK;
            default:
                return SM8735_UFS_ERR_RO_REJECTED;
        }
    }

    return SM8735_UFS_ERR_RO_REJECTED;
}

static inline int sm8735UfsRunStageU0(const Sm8735UfsRoOps *ops, Sm8735UfsStageU0Result *out) {
    uint8_t bankRefCount[256];
    uint32_t i;
    int32_t firstFaultFreeSlot = -1;
    int32_t firstZeroFreeSlot = -1;

    if (!ops || !ops->read32 || !out) {
        return SM8735_UFS_ERR_ARG;
    }

    sm8735UfsZero(out, sizeof(*out));
    out->smmu.matchingSmrSlot = -1;
    out->smmu.exclusiveBank = -1;
    out->smmu.freeSmrSlot = -1;
    out->smmu.highestFreeBank = -1;
    out->smmu.targetSmrSlot = -1;
    out->smmu.targetBank = -1;

    if (ops->read32(ops->ctx, SM8735_GCC_BASE + SM8735_GCC_UFS_PHY_BCR, &out->gcc.bcr) != 0 ||
        ops->read32(ops->ctx, SM8735_GCC_BASE + SM8735_GCC_UFS_PHY_GDSCR, &out->gcc.phyGdscr) != 0 ||
        ops->read32(ops->ctx, SM8735_GCC_BASE + SM8735_GCC_UFS_MEM_PHY_GDSCR, &out->gcc.memPhyGdscr) != 0 ||
        ops->read32(ops->ctx, SM8735_GCC_BASE + SM8735_GCC_UFS_PHY_AXI_CBCR, &out->gcc.axi) != 0 ||
        ops->read32(ops->ctx, SM8735_GCC_BASE + SM8735_GCC_UFS_PHY_AHB_CBCR, &out->gcc.ahb) != 0 ||
        ops->read32(ops->ctx, SM8735_GCC_BASE + SM8735_GCC_UFS_PHY_TX_SYM0_CBCR, &out->gcc.txSym0) != 0 ||
        ops->read32(ops->ctx, SM8735_GCC_BASE + SM8735_GCC_UFS_PHY_RX_SYM0_CBCR, &out->gcc.rxSym0) != 0 ||
        ops->read32(ops->ctx, SM8735_GCC_BASE + SM8735_GCC_UFS_PHY_UNIPRO_CORE_CBCR, &out->gcc.uniproCore) != 0 ||
        ops->read32(ops->ctx, SM8735_GCC_BASE + SM8735_GCC_UFS_PHY_ICE_CORE_CBCR, &out->gcc.iceCore) != 0 ||
        ops->read32(ops->ctx, SM8735_GCC_BASE + SM8735_GCC_UFS_PHY_PHY_AUX_CBCR, &out->gcc.phyAux) != 0 ||
        ops->read32(ops->ctx, SM8735_GCC_BASE + SM8735_GCC_UFS_PHY_RX_SYM1_CBCR, &out->gcc.rxSym1) != 0 ||
        ops->read32(ops->ctx, SM8735_GCC_BASE + SM8735_GCC_AGGRE_UFS_PHY_AXI_CBCR, &out->gcc.aggreAxi) != 0) {
        out->status = SM8735_UFS_ERR_MMIO;
        return out->status;
    }

    out->gcc.phyGdsOn = (out->gcc.phyGdscr & SM8735_GCC_GDSCR_PWR_ON) != 0u;
    out->gcc.memPhyGdsOn = (out->gcc.memPhyGdscr & SM8735_GCC_GDSCR_PWR_ON) != 0u;
    out->gcc.axiRunning = ((out->gcc.axi & 1u) != 0u) && ((out->gcc.axi & 0x80000000u) == 0u);
    out->gcc.ahbEnabled = (out->gcc.ahb & 1u) != 0u;
    out->gcc.clocksReady = out->gcc.phyGdsOn && out->gcc.memPhyGdsOn &&
                           out->gcc.axiRunning && out->gcc.ahbEnabled;

    if (ops->read32(ops->ctx, SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_sCR0, &out->smmu.scr0) != 0 ||
        ops->read32(ops->ctx, SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_IDR0, &out->smmu.idr0) != 0 ||
        ops->read32(ops->ctx, SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_IDR1, &out->smmu.idr1) != 0 ||
        ops->read32(ops->ctx, SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_IDR2, &out->smmu.idr2) != 0 ||
        ops->read32(ops->ctx, SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_sGFSR, &out->smmu.sgfsr) != 0) {
        out->status = SM8735_UFS_ERR_MMIO;
        return out->status;
    }

    out->smmu.numCb = out->smmu.idr1 & 0xffu;
    out->smmu.numS2Cb = (out->smmu.idr1 >> 16) & 0xffu;
    out->smmu.numSmrg = out->smmu.idr0 & 0xffu;
    out->smmu.exids = (out->smmu.idr0 >> 8) & 1u;
    out->smmu.useExids = (out->smmu.exids != 0u && (out->smmu.scr0 & (1u << 3)) != 0u) ? 1u : 0u;
    out->smmu.sms = (out->smmu.idr0 >> 27) & 1u;
    out->smmu.pageShift = (out->smmu.idr1 & (1u << 31)) ? 16u : 12u;
    out->smmu.pageSize = (uint64_t)1u << out->smmu.pageShift;
    out->smmu.globalPages = 1u << (((out->smmu.idr1 >> 28) & 0x7u) + 1u);
    out->smmu.totalBytes = ((uint64_t)out->smmu.globalPages + (uint64_t)out->smmu.numCb) * out->smmu.pageSize;

    out->smmu.iasBits = sm8735UfsDecodeAddrBits(out->smmu.idr2 & 0xfu);
    out->smmu.oasBits = sm8735UfsDecodeAddrBits((out->smmu.idr2 >> 4) & 0xfu);
    out->smmu.ubsBits = sm8735UfsDecodeAddrBits((out->smmu.idr2 >> 8) & 0xfu);

    out->smmu.boundsOk =
        (out->smmu.numCb > 0u) &&
        (out->smmu.numCb <= 255u) &&
        (out->smmu.numS2Cb <= out->smmu.numCb) &&
        (out->smmu.numSmrg > 0u) &&
        ((uint64_t)SM8735_SMMU_GR0_S2CR_BASE + 4ULL * out->smmu.numSmrg <= SM8735_APPS_SMMU_WINDOW) &&
        (out->smmu.pageSize + (uint64_t)SM8735_SMMU_GR1_CBA2R_OFF + 4ULL * out->smmu.numCb <=
         (uint64_t)out->smmu.globalPages * out->smmu.pageSize) &&
        (out->smmu.totalBytes <= SM8735_APPS_SMMU_WINDOW);

    out->smmu.highDramCovered = (out->smmu.iasBits >= 36u) &&
                                (out->smmu.oasBits >= 36u) &&
                                (out->smmu.ubsBits >= 36u);
    out->smmu.sgfsrClean = (out->smmu.sgfsr == 0u);

    if (out->smmu.boundsOk) {
        sm8735UfsZero(bankRefCount, sizeof(bankRefCount));
        for (i = 0u; i < out->smmu.numSmrg; ++i) {
            uint32_t smr = 0u;
            uint32_t s2cr = 0u;
            bool valid;
            uint32_t mask;
            uint32_t id;

            if (ops->read32(ops->ctx, SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_SMR_BASE + 4ULL * i, &smr) != 0 ||
                ops->read32(ops->ctx, SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_S2CR_BASE + 4ULL * i, &s2cr) != 0) {
                out->status = SM8735_UFS_ERR_MMIO;
                return out->status;
            }

            valid = out->smmu.useExids ? ((s2cr & (1u << 10)) != 0u) : ((smr & (1u << 31)) != 0u);
            mask = out->smmu.useExids ? ((smr >> 16) & 0xffffu) : ((smr >> 16) & 0x7fffu);
            id = out->smmu.useExids ? (smr & 0xffffu) : (smr & 0x7fffu);

            if (valid) {
                uint32_t s2crType = (s2cr >> 16) & 0x3u;
                uint32_t cbndx = s2cr & 0xffu;
                if (s2crType == 0u && cbndx < out->smmu.numCb && bankRefCount[cbndx] < 255u) {
                    bankRefCount[cbndx] += 1u;
                }
                if (((SM8735_UFS_SMMU_SID ^ id) & ~mask) == 0u) {
                    if (out->smmu.matchingSmrCount == 0u) {
                        out->smmu.matchingSmrSlot = (int32_t)i;
                        out->smmu.matchingSmrVal = smr;
                        out->smmu.matchingS2crVal = s2cr;
                    }
                    out->smmu.matchingSmrCount += 1u;
                    if (mask != 0u || id != SM8735_UFS_SMMU_SID) {
                        out->smmu.matchingMaskedOrShared = true;
                    }
                }
            } else {
                uint32_t s2crType = (s2cr >> 16) & 0x3u;
                if (firstFaultFreeSlot < 0 && s2crType == 2u) {
                    firstFaultFreeSlot = (int32_t)i;
                }
                if (firstZeroFreeSlot < 0 && s2cr == 0u) {
                    firstZeroFreeSlot = (int32_t)i;
                }
            }
        }

        out->smmu.freeSmrSlot = (firstFaultFreeSlot >= 0) ? firstFaultFreeSlot : firstZeroFreeSlot;

        if (out->smmu.matchingSmrCount == 1u && !out->smmu.matchingMaskedOrShared) {
            uint32_t s2crType = (out->smmu.matchingS2crVal >> 16) & 0x3u;
            uint32_t candBank = out->smmu.matchingS2crVal & 0xffu;
            if (s2crType == 0u && candBank >= out->smmu.numS2Cb &&
                candBank < out->smmu.numCb && bankRefCount[candBank] == 1u) {
                out->smmu.exclusiveBank = (int32_t)candBank;
            }
        }

        if (out->smmu.numCb > out->smmu.numS2Cb) {
            uint32_t b = out->smmu.numCb;
            while (b > out->smmu.numS2Cb) {
                uint32_t cbar = 0u;
                uint32_t sctlr = 0u;
                --b;
                if (ops->read32(ops->ctx, SM8735_APPS_SMMU_BASE + out->smmu.pageSize + 4ULL * b, &cbar) != 0 ||
                    ops->read32(ops->ctx,
                                SM8735_APPS_SMMU_BASE +
                                    ((uint64_t)out->smmu.globalPages + b) * out->smmu.pageSize +
                                    SM8735_SMMU_CB_SCTLR_OFF,
                                &sctlr) != 0) {
                    out->status = SM8735_UFS_ERR_MMIO;
                    return out->status;
                }
                if (bankRefCount[b] == 0u && cbar == 0u && sctlr == 0u) {
                    out->smmu.highestFreeBank = (int32_t)b;
                    break;
                }
            }
        }

        if (out->smmu.sms != 0u && out->smmu.highDramCovered && out->smmu.sgfsrClean &&
            out->smmu.matchingSmrCount <= 1u && !out->smmu.matchingMaskedOrShared) {
            if (out->smmu.matchingSmrCount == 1u) {
                out->smmu.targetSmrSlot = out->smmu.matchingSmrSlot;
                out->smmu.reusedExistingSmr = true;
                out->smmu.targetBank = (out->smmu.exclusiveBank >= 0)
                                           ? out->smmu.exclusiveBank
                                           : out->smmu.highestFreeBank;
            } else {
                out->smmu.targetSmrSlot = out->smmu.freeSmrSlot;
                out->smmu.reusedExistingSmr = false;
                out->smmu.targetBank = out->smmu.highestFreeBank;
            }
            out->smmu.planValid = (out->smmu.targetSmrSlot >= 0) && (out->smmu.targetBank >= 0);
        }
    }

    if (!out->gcc.clocksReady) {
        out->status = SM8735_UFS_ERR_CLOCKS_OFF;
        return out->status;
    }

    if (ops->read32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_CAP, &out->hc.cap) != 0 ||
        ops->read32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_MCQCAP, &out->hc.mcqcap) != 0 ||
        ops->read32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_VER, &out->hc.ver) != 0 ||
        ops->read32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_IS, &out->hc.is) != 0 ||
        ops->read32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_HCS, &out->hc.hcs) != 0 ||
        ops->read32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_HCE, &out->hc.hce) != 0 ||
        ops->read32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLBA, &out->hc.utrlba) != 0 ||
        ops->read32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLBAU, &out->hc.utrlbau) != 0 ||
        ops->read32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLDBR, &out->hc.utrldbr) != 0 ||
        ops->read32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLRSR, &out->hc.utrlrsr) != 0 ||
        ops->read32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTMRLRSR, &out->hc.utmrlrsr) != 0) {
        out->status = SM8735_UFS_ERR_MMIO;
        return out->status;
    }

    if (out->hc.ver >= 0x400u) {
        if (ops->read32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_MEM_CFG, &out->hc.memCfg) != 0 ||
            ops->read32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_MCQ_CFG, &out->hc.mcqCfg) != 0) {
            out->status = SM8735_UFS_ERR_MMIO;
            return out->status;
        }
    }

    out->hc.probed = true;
    out->hc.cap64 = (out->hc.cap & (1u << 24)) != 0u;
    out->hc.capMcqs = (out->hc.cap & (1u << 30)) != 0u;
    out->hc.capLsdbsUnsupported = (out->hc.cap & (1u << 29)) != 0u;
    out->hc.nutrs = (out->hc.cap & 0x1fu) + 1u;
    out->hc.mcqActive = (out->hc.ver >= 0x400u) && ((out->hc.memCfg & 0x1u) != 0u);
    out->hc.hceEnabled = (out->hc.hce == 1u);
    out->hc.devicePresent = (out->hc.hcs & 0x1u) != 0u;
    out->hc.sdbIdle = (out->hc.utrldbr == 0u);
    out->hc.u0TakeoverReady = out->gcc.clocksReady && out->smmu.planValid &&
                              out->hc.hceEnabled && out->hc.devicePresent &&
                              !out->hc.mcqActive && !out->hc.capLsdbsUnsupported &&
                              out->hc.sdbIdle;

    if (!out->smmu.boundsOk) {
        out->status = SM8735_UFS_ERR_SMMU_BOUNDS;
        return out->status;
    }
    if (!out->smmu.highDramCovered) {
        out->status = SM8735_UFS_ERR_SMMU_ADDR_WIDTH;
        return out->status;
    }
    if (!out->smmu.sgfsrClean) {
        out->status = SM8735_UFS_ERR_SMMU_FAULT;
        return out->status;
    }

    out->status = SM8735_UFS_OK;
    return SM8735_UFS_OK;
}

static inline int sm8735UfsProgramSmmuBypass(
    const Sm8735UfsRoOps *ops,
    const Sm8735UfsSmmuSnapshot *smmu) {
    uint64_t gr1Base;
    uint64_t cbBase;
    uint32_t slot;
    uint32_t bank;
    uint32_t val = 0u;

    if (!ops || !ops->read32 || !ops->write32 || !smmu || !smmu->planValid ||
        smmu->targetSmrSlot < 0 || smmu->targetBank < 0) {
        return SM8735_UFS_ERR_SMMU_PROGRAM;
    }

    slot = (uint32_t)smmu->targetSmrSlot;
    bank = (uint32_t)smmu->targetBank;
    gr1Base = smmu->pageSize;
    cbBase = ((uint64_t)smmu->globalPages + bank) * smmu->pageSize;

    if (smmu->reusedExistingSmr) {
        if (smmu->useExids) {
            if (ops->write32(ops->ctx, SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_S2CR_BASE + 4ULL * slot, (2u << 16)) != 0) {
                return SM8735_UFS_ERR_MMIO;
            }
            sm8735UfsDsb(ops);
            if (ops->write32(ops->ctx, SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_SMR_BASE + 4ULL * slot, 0u) != 0) {
                return SM8735_UFS_ERR_MMIO;
            }
            sm8735UfsDsb(ops);
        } else {
            if (ops->write32(ops->ctx, SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_SMR_BASE + 4ULL * slot, 0u) != 0) {
                return SM8735_UFS_ERR_MMIO;
            }
            sm8735UfsDsb(ops);
            if (ops->read32(ops->ctx, SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_SMR_BASE + 4ULL * slot, &val) != 0) {
                return SM8735_UFS_ERR_MMIO;
            }
            if ((val & (1u << 31)) != 0u) {
                return SM8735_UFS_ERR_SMMU_PROGRAM;
            }
        }
    }

    if (ops->write32(ops->ctx, SM8735_APPS_SMMU_BASE + cbBase + SM8735_SMMU_CB_SCTLR_OFF, 0u) != 0) {
        return SM8735_UFS_ERR_MMIO;
    }
    sm8735UfsDsb(ops);

    if (ops->write32(ops->ctx, SM8735_APPS_SMMU_BASE + gr1Base + 4ULL * bank, SM8735_SMMU_CBAR_S1_BYPASS) != 0 ||
        ops->write32(ops->ctx, SM8735_APPS_SMMU_BASE + gr1Base + SM8735_SMMU_GR1_CBA2R_OFF + 4ULL * bank, SM8735_SMMU_CBA2R_VA64) != 0) {
        return SM8735_UFS_ERR_MMIO;
    }
    sm8735UfsDsb(ops);

    if (smmu->useExids) {
        if (ops->write32(ops->ctx, SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_S2CR_BASE + 4ULL * slot, bank) != 0) {
            return SM8735_UFS_ERR_MMIO;
        }
        sm8735UfsDsb(ops);
        if (ops->write32(ops->ctx, SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_SMR_BASE + 4ULL * slot, SM8735_UFS_SMMU_SID) != 0) {
            return SM8735_UFS_ERR_MMIO;
        }
        sm8735UfsDsb(ops);
        if (ops->write32(ops->ctx, SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_S2CR_BASE + 4ULL * slot, (1u << 10) | bank) != 0) {
            return SM8735_UFS_ERR_MMIO;
        }
    } else {
        if (ops->write32(ops->ctx, SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_S2CR_BASE + 4ULL * slot, bank) != 0) {
            return SM8735_UFS_ERR_MMIO;
        }
        sm8735UfsDsb(ops);
        if (ops->write32(ops->ctx, SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_SMR_BASE + 4ULL * slot, (1u << 31) | SM8735_UFS_SMMU_SID) != 0) {
            return SM8735_UFS_ERR_MMIO;
        }
    }
    sm8735UfsDsb(ops);

    if (ops->read32(ops->ctx, SM8735_APPS_SMMU_BASE + cbBase + SM8735_SMMU_CB_SCTLR_OFF, &val) != 0 || val != 0u) {
        return SM8735_UFS_ERR_SMMU_PROGRAM;
    }
    if (ops->read32(ops->ctx, SM8735_APPS_SMMU_BASE + gr1Base + 4ULL * bank, &val) != 0 || val != SM8735_SMMU_CBAR_S1_BYPASS) {
        return SM8735_UFS_ERR_SMMU_PROGRAM;
    }
    if (ops->read32(ops->ctx, SM8735_APPS_SMMU_BASE + gr1Base + SM8735_SMMU_GR1_CBA2R_OFF + 4ULL * bank, &val) != 0 || (val & 1u) == 0u) {
        return SM8735_UFS_ERR_SMMU_PROGRAM;
    }
    if (ops->read32(ops->ctx, SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_sGFSR, &val) != 0 || val != 0u) {
        return SM8735_UFS_ERR_SMMU_FAULT;
    }

    return SM8735_UFS_OK;
}

static inline int sm8735UfsSubmitSlot0(
    const Sm8735UfsRoOps *ops,
    const Sm8735UfsDmaBufs *dma,
    uint8_t currentPowerMode,
    uint32_t dataDir,
    uint32_t dataBytes) {
    uint32_t utrdWords[8];
    uint8_t *utrd = dma->ctrlVirt;
    uint8_t *ucd = dma->ctrlVirt + SM8735_UFS_UCD_OFFSET;
    uint64_t ucdPhys = dma->ctrlPhys + SM8735_UFS_UCD_OFFSET;
    uint32_t i;
    uint32_t dbr = 0u;
    uint32_t ocs;
    int rc;

    if (dataDir == 2u) {
        uint8_t *prdt = ucd + SM8735_UFS_PRDT_OFFSET;
        if (dataBytes == 0u || dataBytes > dma->dataBytes || (dataBytes & 3u) != 0u || dataBytes > 0x40000u) {
            return SM8735_UFS_ERR_DMA_INVALID;
        }
        sm8735UfsZero(prdt, 16u);
        sm8735UfsWriteLe32(prdt + 0, (uint32_t)(dma->dataPhys & 0xfffffffcULL));
        sm8735UfsWriteLe32(prdt + 4, (uint32_t)(dma->dataPhys >> 32));
        sm8735UfsWriteLe32(prdt + 8, 0u);
        sm8735UfsWriteLe32(prdt + 12, dataBytes - 1u);
    }

    utrdWords[0] = (1u << 28) | ((dataDir & 0x3u) << 25);
    utrdWords[1] = 0u;
    utrdWords[2] = 0x0fu;
    utrdWords[3] = 0u;
    utrdWords[4] = (uint32_t)(ucdPhys & 0xffffff80ULL);
    utrdWords[5] = (uint32_t)(ucdPhys >> 32);
    utrdWords[6] = ((SM8735_UFS_RSP_OFFSET / 4u) << 16) | (SM8735_UFS_RSP_MAX_BYTES / 4u);
    utrdWords[7] = ((SM8735_UFS_PRDT_OFFSET / 4u) << 16) | ((dataDir == 2u) ? 1u : 0u);

    rc = sm8735UfsValidateReadOnlyRequest(utrdWords, ucd, currentPowerMode);
    if (rc != SM8735_UFS_OK) {
        sm8735UfsZero(utrd, 32u);
        sm8735UfsZero(ucd, 1024u);
        return rc;
    }

    for (i = 0u; i < 8u; ++i) {
        sm8735UfsWriteLe32(utrd + 4u * i, utrdWords[i]);
    }

    if (dataDir == 2u) {
        sm8735UfsZero(dma->dataVirt, dataBytes);
        sm8735UfsCacheFlush(ops, dma->dataVirt, dma->dataPhys, dma->dataBytes);
    }
    sm8735UfsCacheFlush(ops, dma->ctrlVirt, dma->ctrlPhys, dma->ctrlBytes);
    sm8735UfsDsb(ops);

    if (ops->write32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLDBR, 1u) != 0) {
        return SM8735_UFS_ERR_MMIO;
    }
    sm8735UfsDsb(ops);

    for (i = 0u; i < 200000u; ++i) {
        if (ops->read32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLDBR, &dbr) != 0) {
            return SM8735_UFS_ERR_MMIO;
        }
        if ((dbr & 1u) == 0u) {
            break;
        }
        sm8735UfsUdelay(ops, 10u);
    }
    if ((dbr & 1u) != 0u) {
        return SM8735_UFS_ERR_TIMEOUT;
    }

    sm8735UfsDsb(ops);
    sm8735UfsCacheFlush(ops, dma->ctrlVirt, dma->ctrlPhys, dma->ctrlBytes);
    if (dataDir == 2u) {
        sm8735UfsCacheFlush(ops, dma->dataVirt, dma->dataPhys, dma->dataBytes);
    }

    ocs = sm8735UfsReadLe32(utrd + 8) & 0xffu;
    if (ocs != 0u) {
        return SM8735_UFS_ERR_UTP_FAIL;
    }

    return SM8735_UFS_OK;
}

static inline int sm8735UfsExecNop(
    const Sm8735UfsRoOps *ops,
    const Sm8735UfsDmaBufs *dma,
    uint8_t taskTag) {
    uint8_t *ucd = dma->ctrlVirt + SM8735_UFS_UCD_OFFSET;
    const uint8_t *rsp = ucd + SM8735_UFS_RSP_OFFSET;
    int rc;

    sm8735UfsZero(ucd, 1024u);
    ucd[0] = 0x00u;
    ucd[3] = taskTag;

    rc = sm8735UfsSubmitSlot0(ops, dma, 0u, 0u, 0u);
    if (rc != SM8735_UFS_OK) {
        return rc;
    }
    if ((rsp[0] & 0x3fu) != 0x20u || rsp[6] != 0x00u) {
        return SM8735_UFS_ERR_UTP_FAIL;
    }
    return SM8735_UFS_OK;
}

static inline int sm8735UfsExecQueryRead(
    const Sm8735UfsRoOps *ops,
    const Sm8735UfsDmaBufs *dma,
    uint8_t taskTag,
    uint8_t qOpcode,
    uint8_t idn,
    uint32_t *outVal) {
    uint8_t *ucd = dma->ctrlVirt + SM8735_UFS_UCD_OFFSET;
    const uint8_t *rsp = ucd + SM8735_UFS_RSP_OFFSET;
    int rc;

    if (qOpcode != 0x03u && qOpcode != 0x05u) {
        return SM8735_UFS_ERR_RO_REJECTED;
    }

    sm8735UfsZero(ucd, 1024u);
    ucd[0] = 0x16u;
    ucd[3] = taskTag;
    ucd[5] = 0x01u;
    ucd[12] = qOpcode;
    ucd[13] = idn;

    rc = sm8735UfsSubmitSlot0(ops, dma, 0u, 0u, 0u);
    if (rc != SM8735_UFS_OK) {
        return rc;
    }
    if ((rsp[0] & 0x3fu) != 0x36u || rsp[6] != 0x00u) {
        return SM8735_UFS_ERR_UTP_FAIL;
    }
    if (outVal) {
        *outVal = sm8735UfsReadBe32(rsp + 20);
    }
    return SM8735_UFS_OK;
}

static inline int sm8735UfsExecScsi(
    const Sm8735UfsRoOps *ops,
    const Sm8735UfsDmaBufs *dma,
    uint8_t taskTag,
    uint8_t lun,
    const uint8_t cdb[16],
    uint8_t currentPowerMode,
    uint32_t readLen,
    uint8_t *outScsiStatus) {
    uint8_t *ucd = dma->ctrlVirt + SM8735_UFS_UCD_OFFSET;
    const uint8_t *rsp = ucd + SM8735_UFS_RSP_OFFSET;
    uint32_t dataDir = (readLen > 0u) ? 2u : 0u;
    int rc;

    sm8735UfsZero(ucd, 1024u);
    ucd[0] = 0x01u;
    ucd[1] = (readLen > 0u) ? 0x40u : 0x00u;
    ucd[2] = lun;
    ucd[3] = taskTag;
    sm8735UfsWriteBe32(ucd + 12, readLen);
    sm8735UfsCopy(ucd + 16, cdb, 16u);

    rc = sm8735UfsSubmitSlot0(ops, dma, currentPowerMode, dataDir, readLen);
    if (rc != SM8735_UFS_OK) {
        return rc;
    }
    if ((rsp[0] & 0x3fu) != 0x21u || rsp[6] != 0x00u) {
        return SM8735_UFS_ERR_UTP_FAIL;
    }
    if (outScsiStatus) {
        *outScsiStatus = rsp[7];
    }
    return (rsp[7] == 0x00u) ? SM8735_UFS_OK : SM8735_UFS_ERR_SCSI_FAIL;
}

static inline void sm8735UfsTrimAscii(char *dst, const uint8_t *src, size_t n) {
    size_t len = n;
    size_t i;
    while (len > 0u && (src[len - 1u] == ' ' || src[len - 1u] == 0u)) {
        --len;
    }
    for (i = 0u; i < len; ++i) {
        uint8_t c = src[i];
        dst[i] = (c >= 0x20u && c <= 0x7eu) ? (char)c : '?';
    }
    dst[len] = '\0';
}

static inline bool sm8735UfsUtf16NameEquals(const uint8_t *utf16Le72, const char *ascii) {
    size_t i = 0u;
    while (i < 36u && ascii[i] != '\0') {
        uint16_t ch = sm8735UfsReadLe16(utf16Le72 + 2u * i);
        if (ch != (uint16_t)(uint8_t)ascii[i]) {
            return false;
        }
        ++i;
    }
    if (ascii[i] != '\0') {
        return false;
    }
    if (i < 36u && sm8735UfsReadLe16(utf16Le72 + 2u * i) != 0u) {
        return false;
    }
    return true;
}

static inline int sm8735UfsRunStageU1(
    const Sm8735UfsRoOps *ops,
    const Sm8735UfsDmaBufs *dma,
    Sm8735UfsStageU1Result *out) {
    uint32_t minAddrBits;
    uint64_t dmaLimit;
    uint32_t val = 0u;
    uint32_t i;
    uint8_t tag = 1u;
    uint8_t cdb[16];
    uint8_t scsiStatus = 0xffu;
    uint32_t qval = 0u;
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
    int rc;

    if (!ops || !dma || !out) {
        return SM8735_UFS_ERR_ARG;
    }

    sm8735UfsZero(out, sizeof(*out));
    out->programmedSlot = -1;
    out->programmedBank = -1;
    sm8735UfsZero(zeros4, sizeof(zeros4));

    rc = sm8735UfsRunStageU0(ops, &out->u0);
    if (rc != SM8735_UFS_OK) {
        out->status = rc;
        return rc;
    }
    if (!out->u0.hc.probed || !out->u0.hc.hceEnabled || !out->u0.hc.devicePresent) {
        out->status = SM8735_UFS_ERR_HC_NOT_READY;
        return out->status;
    }
    if (out->u0.hc.mcqActive || out->u0.hc.capLsdbsUnsupported) {
        out->status = SM8735_UFS_ERR_MCQ_ACTIVE;
        return out->status;
    }
    if (!out->u0.hc.sdbIdle) {
        out->status = SM8735_UFS_ERR_DB_BUSY;
        return out->status;
    }
    if (!out->u0.smmu.planValid) {
        out->status = out->u0.smmu.sgfsrClean ? SM8735_UFS_ERR_SMMU_NO_SLOT : SM8735_UFS_ERR_SMMU_FAULT;
        return out->status;
    }

    minAddrBits = sm8735UfsMin3U32(out->u0.smmu.oasBits, out->u0.smmu.iasBits, out->u0.smmu.ubsBits);
    if (!out->u0.hc.cap64 && minAddrBits > 32u) {
        minAddrBits = 32u;
    }
    if (minAddrBits < 32u) {
        out->status = SM8735_UFS_ERR_SMMU_ADDR_WIDTH;
        return out->status;
    }
    dmaLimit = (minAddrBits >= 64u) ? UINT64_MAX : ((UINT64_C(1) << minAddrBits) - 1ULL);

    if (!dma->ctrlVirt || !dma->dataVirt || dma->ctrlBytes < 4096u || dma->dataBytes < 4096u ||
        dma->ctrlPhys == 0ULL || dma->dataPhys == 0ULL ||
        (dma->ctrlPhys & 0x3ffULL) != 0ULL || (dma->dataPhys & 0x3ULL) != 0ULL ||
        dma->ctrlPhys > UINT64_MAX - dma->ctrlBytes || dma->dataPhys > UINT64_MAX - dma->dataBytes ||
        (dma->ctrlPhys + dma->ctrlBytes - 1ULL) > dmaLimit ||
        (dma->dataPhys + dma->dataBytes - 1ULL) > dmaLimit ||
        !(dma->ctrlPhys + dma->ctrlBytes <= dma->dataPhys || dma->dataPhys + dma->dataBytes <= dma->ctrlPhys)) {
        out->status = SM8735_UFS_ERR_DMA_INVALID;
        return out->status;
    }

    rc = sm8735UfsProgramSmmuBypass(ops, &out->u0.smmu);
    if (rc != SM8735_UFS_OK) {
        out->status = rc;
        return rc;
    }
    out->smmuProgrammed = true;
    out->programmedSlot = out->u0.smmu.targetSmrSlot;
    out->programmedBank = out->u0.smmu.targetBank;
    if (ops->read32(ops->ctx, SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_sGFSR, &out->postProgramSgfsr) != 0) {
        out->status = SM8735_UFS_ERR_MMIO;
        return out->status;
    }

    if (ops->read32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLRSR, &val) != 0) {
        out->status = SM8735_UFS_ERR_MMIO;
        return out->status;
    }
    if ((val & 1u) != 0u) {
        if (ops->write32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLRSR, 0u) != 0) {
            out->status = SM8735_UFS_ERR_MMIO;
            return out->status;
        }
        sm8735UfsDsb(ops);
        for (i = 0u; i < 10000u; ++i) {
            if (ops->read32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLRSR, &val) != 0) {
                out->status = SM8735_UFS_ERR_MMIO;
                return out->status;
            }
            if ((val & 1u) == 0u) {
                break;
            }
            sm8735UfsUdelay(ops, 10u);
        }
        if ((val & 1u) != 0u) {
            out->failStep = 1u;
            out->status = SM8735_UFS_ERR_TIMEOUT;
            return out->status;
        }
    }

    sm8735UfsZero(dma->ctrlVirt, dma->ctrlBytes);
    sm8735UfsCacheFlush(ops, dma->ctrlVirt, dma->ctrlPhys, dma->ctrlBytes);
    sm8735UfsDsb(ops);

    if (ops->write32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLBA, (uint32_t)(dma->ctrlPhys & 0xfffffc00ULL)) != 0 ||
        ops->write32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLBAU, (uint32_t)(dma->ctrlPhys >> 32)) != 0) {
        out->status = SM8735_UFS_ERR_MMIO;
        return out->status;
    }
    sm8735UfsDsb(ops);

    if (ops->write32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLRSR, 1u) != 0) {
        out->status = SM8735_UFS_ERR_MMIO;
        return out->status;
    }
    sm8735UfsDsb(ops);

    for (i = 0u; i < 10000u; ++i) {
        if (ops->read32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_HCS, &val) != 0) {
            out->status = SM8735_UFS_ERR_MMIO;
            return out->status;
        }
        if ((val & 0x2u) != 0u) {
            break;
        }
        sm8735UfsUdelay(ops, 10u);
    }
    if ((val & 0x2u) == 0u) {
        out->failStep = 2u;
        out->status = SM8735_UFS_ERR_TIMEOUT;
        return out->status;
    }

    if ((val & 0x8u) != 0u) {
        uint32_t isVal = 0u;
        uint32_t arg2 = 0xffu;
        (void)ops->write32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_IS, 0x404u);
        sm8735UfsDsb(ops);
        if (ops->write32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UICCMDARG1, 0u) == 0 &&
            ops->write32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UICCMDARG2, 0u) == 0 &&
            ops->write32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UICCMDARG3, 0u) == 0 &&
            ops->write32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UICCMD, SM8735_UFS_UIC_DME_HIBERNATE_EXIT) == 0) {
            sm8735UfsDsb(ops);
            for (i = 0u; i < 10000u; ++i) {
                if (ops->read32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_IS, &isVal) != 0) {
                    break;
                }
                if ((isVal & 0x400u) != 0u) {
                    (void)ops->read32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UICCMDARG2, &arg2);
                    break;
                }
                sm8735UfsUdelay(ops, 10u);
            }
            (void)ops->write32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_IS, 0x404u);
            sm8735UfsDsb(ops);
        }
        out->h8ExitRc = arg2 & 0xffu;
    }

    rc = sm8735UfsExecNop(ops, dma, tag++);
    if (rc != SM8735_UFS_OK) {
        out->failStep = 3u;
        (void)ops->read32(ops->ctx, SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_sGFSR, &out->postExecSgfsr);
        (void)ops->read32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_IS, &out->postExecIs);
        (void)ops->read32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_HCS, &out->postExecHcs);
        (void)ops->read32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLRSR, &out->postExecRsr);
        (void)ops->read32(ops->ctx, SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLDBR, &out->postExecDbr);
        out->postExecOcs = sm8735UfsReadLe32(dma->ctrlVirt + 8u) & 0xffu;
        out->status = rc;
        return rc;
    }
    out->nopOk = true;

    if (sm8735UfsExecQueryRead(ops, dma, tag++, 0x05u, 0x01u, &qval) == SM8735_UFS_OK) {
        out->flagOk = true;
        out->fDeviceInit = (uint8_t)(qval & 0xffu);
    }

    if (sm8735UfsExecQueryRead(ops, dma, tag++, 0x03u, 0x02u, &qval) == SM8735_UFS_OK) {
        out->powerModeOk = true;
        out->bCurrentPowerModeInitial = (uint8_t)(qval & 0xffu);
        out->bCurrentPowerModeAfter = out->bCurrentPowerModeInitial;
        if (out->bCurrentPowerModeInitial == 0x33u) {
            out->wakeIssued = true;
            sm8735UfsZero(cdb, sizeof(cdb));
            cdb[0] = 0x1bu;
            cdb[4] = 0x10u;
            rc = sm8735UfsExecScsi(ops, dma, tag++, 0xd0u, cdb, out->bCurrentPowerModeInitial, 0u, &scsiStatus);
            if (rc != SM8735_UFS_OK) {
                out->status = rc;
                return rc;
            }
            out->wakeOk = true;
            if (sm8735UfsExecQueryRead(ops, dma, tag++, 0x03u, 0x02u, &qval) == SM8735_UFS_OK) {
                out->bCurrentPowerModeAfter = (uint8_t)(qval & 0xffu);
            }
        }
    }

    sm8735UfsZero(cdb, sizeof(cdb));
    cdb[0] = 0x00u;
    rc = sm8735UfsExecScsi(ops, dma, tag++, 0x00u, cdb, out->bCurrentPowerModeAfter, 0u, &scsiStatus);
    if (rc == SM8735_UFS_ERR_SCSI_FAIL && scsiStatus == 0x02u) {
        rc = sm8735UfsExecScsi(ops, dma, tag++, 0x00u, cdb, out->bCurrentPowerModeAfter, 0u, &scsiStatus);
    }
    if (rc == SM8735_UFS_OK) {
        out->turOk = true;
    }

    sm8735UfsZero(cdb, sizeof(cdb));
    cdb[0] = 0x12u;
    cdb[3] = 0x00u;
    cdb[4] = 36u;
    rc = sm8735UfsExecScsi(ops, dma, tag++, 0x00u, cdb, out->bCurrentPowerModeAfter, 36u, &scsiStatus);
    if (rc != SM8735_UFS_OK) {
        out->status = rc;
        return rc;
    }
    out->inquiryOk = true;
    sm8735UfsTrimAscii(out->vendor, dma->dataVirt + 8, 8u);
    sm8735UfsTrimAscii(out->product, dma->dataVirt + 16, 16u);
    sm8735UfsTrimAscii(out->rev, dma->dataVirt + 32, 4u);

    sm8735UfsZero(cdb, sizeof(cdb));
    cdb[0] = 0x25u;
    rc = sm8735UfsExecScsi(ops, dma, tag++, 0x00u, cdb, out->bCurrentPowerModeAfter, 8u, &scsiStatus);
    if (rc != SM8735_UFS_OK) {
        out->status = rc;
        return rc;
    }
    out->readCap10Ok = true;
    out->lastLba = (uint64_t)sm8735UfsReadBe32(dma->dataVirt + 0);
    out->blockSize = sm8735UfsReadBe32(dma->dataVirt + 4);
    if (out->lastLba == 0xffffffffULL) {
        sm8735UfsZero(cdb, sizeof(cdb));
        cdb[0] = 0x9eu;
        cdb[1] = 0x10u;
        sm8735UfsWriteBe32(cdb + 10, 32u);
        rc = sm8735UfsExecScsi(ops, dma, tag++, 0x00u, cdb, out->bCurrentPowerModeAfter, 32u, &scsiStatus);
        if (rc != SM8735_UFS_OK) {
            out->status = rc;
            return rc;
        }
        out->lastLba = sm8735UfsReadBe64(dma->dataVirt + 0);
        out->blockSize = sm8735UfsReadBe32(dma->dataVirt + 8);
    }
    if (out->blockSize != SM8735_LUN0_SECTOR_SIZE) {
        out->status = SM8735_UFS_ERR_SECTOR_SIZE;
        return out->status;
    }

    sm8735UfsZero(cdb, sizeof(cdb));
    cdb[0] = 0x28u;
    sm8735UfsWriteBe32(cdb + 2, 1u);
    sm8735UfsWriteBe16(cdb + 7, 1u);
    rc = sm8735UfsExecScsi(ops, dma, tag++, 0x00u, cdb, out->bCurrentPowerModeAfter, 4096u, &scsiStatus);
    if (rc != SM8735_UFS_OK) {
        out->status = rc;
        return rc;
    }

    gptSig = sm8735UfsReadLe64(dma->dataVirt + 0);
    hdrSize = sm8735UfsReadLe32(dma->dataVirt + 12);
    hdrCrcExpected = sm8735UfsReadLe32(dma->dataVirt + 16);
    myLba = sm8735UfsReadLe64(dma->dataVirt + 24);
    partEntryLba = sm8735UfsReadLe64(dma->dataVirt + 72);
    numEntries = sm8735UfsReadLe32(dma->dataVirt + 80);
    entrySize = sm8735UfsReadLe32(dma->dataVirt + 84);
    entriesCrcExpected = sm8735UfsReadLe32(dma->dataVirt + 88);

    if (gptSig != 0x5452415020494645ULL || hdrSize < 92u || hdrSize > 4096u ||
        myLba != 1ULL || partEntryLba != 2ULL || entrySize != 128u ||
        numEntries <= SM8735_USERDATA_PART_INDEX || numEntries > 128u) {
        out->status = SM8735_UFS_ERR_GPT_INVALID;
        return out->status;
    }

    hdrCrcActual = 0xffffffffu;
    hdrCrcActual = sm8735UfsCrc32Update(hdrCrcActual, dma->dataVirt, 16u);
    hdrCrcActual = sm8735UfsCrc32Update(hdrCrcActual, zeros4, 4u);
    hdrCrcActual = sm8735UfsCrc32Update(hdrCrcActual, dma->dataVirt + 20u, hdrSize - 20u);
    hdrCrcActual ^= 0xffffffffu;

    out->gptHeaderCrc = hdrCrcActual;
    if (hdrCrcActual != hdrCrcExpected) {
        out->status = SM8735_UFS_ERR_GPT_INVALID;
        return out->status;
    }
    out->gptHeaderOk = true;
    out->gptNumEntries = numEntries;
    out->gptEntrySize = entrySize;

    entryTotalBytes = numEntries * entrySize;
    sectorsToRead = (entryTotalBytes + SM8735_LUN0_SECTOR_SIZE - 1u) / SM8735_LUN0_SECTOR_SIZE;
    entriesCrc = 0xffffffffu;

    for (s = 0u; s < sectorsToRead; ++s) {
        uint32_t offsetInArray = s * SM8735_LUN0_SECTOR_SIZE;
        uint32_t chunk = entryTotalBytes - offsetInArray;
        uint32_t entriesInSector;
        uint32_t e;
        if (chunk > SM8735_LUN0_SECTOR_SIZE) {
            chunk = SM8735_LUN0_SECTOR_SIZE;
        }

        sm8735UfsZero(cdb, sizeof(cdb));
        cdb[0] = 0x28u;
        sm8735UfsWriteBe32(cdb + 2, 2u + s);
        sm8735UfsWriteBe16(cdb + 7, 1u);
        rc = sm8735UfsExecScsi(ops, dma, tag++, 0x00u, cdb, out->bCurrentPowerModeAfter, 4096u, &scsiStatus);
        if (rc != SM8735_UFS_OK) {
            out->status = rc;
            return rc;
        }

        entriesCrc = sm8735UfsCrc32Update(entriesCrc, dma->dataVirt, chunk);

        entriesInSector = chunk / entrySize;
        for (e = 0u; e < entriesInSector; ++e) {
            uint32_t globalIdx = (offsetInArray / entrySize) + e;
            if (globalIdx == SM8735_USERDATA_PART_INDEX) {
                const uint8_t *ent = dma->dataVirt + e * entrySize;
                out->userdataFirstLba = sm8735UfsReadLe64(ent + 32);
                out->userdataLastLba = sm8735UfsReadLe64(ent + 40);
                userdataFound = sm8735UfsUtf16NameEquals(ent + 56, "userdata");
            }
        }
    }

    entriesCrc ^= 0xffffffffu;
    out->gptEntriesCrc = entriesCrc;
    if (entriesCrc != entriesCrcExpected) {
        out->status = SM8735_UFS_ERR_GPT_INVALID;
        return out->status;
    }
    out->gptEntriesOk = true;

    if (!userdataFound ||
        out->userdataFirstLba != SM8735_USERDATA_FIRST_LBA ||
        out->userdataLastLba != SM8735_USERDATA_LAST_LBA) {
        out->status = SM8735_UFS_ERR_USERDATA_MISMATCH;
        return out->status;
    }
    out->userdataMatchOk = true;
    out->status = SM8735_UFS_OK;
    return SM8735_UFS_OK;
}

#ifdef __cplusplus
}
#endif

#endif
