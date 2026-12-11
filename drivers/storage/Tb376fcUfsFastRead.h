/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (TB376FC / SM8735P) — iPadOS 27.0.1 (24A446)
 * UFS 4.0 Fast Read-Path Helpers (strict freestanding C11 / C++17):
 *   - 256 KiB single-PRDT (64 x 4 KiB) read transfer geometry (UFSHCI DATA_BYTE_COUNT_MAX=0x3FFFF)
 *   - 64-bit word-aligned scalar copy & zero (0 FP/SIMD, 0 dc zva, 0 WC-unsafe builtins)
 *   - O(log N) binary-search extent lookup with O(1) sequential hint
 *   - Full-buffer 4K-aligned / 512B-unaligned single-extent window chunk planner
 *   - Adaptive Slot-0 completion poll backoff (1 us -> 5 us -> 10 us)
 *   - Scoped UTRD/UCD/RSP cache-maintenance geometry
 *
 * Compiler hygiene: -mgeneral-regs-only, -fno-builtin, 0 FP/SIMD, 0 dc zva, 0 __mod_init_func.
 */
#ifndef TB376FC_UFS_FAST_READ_H
#define TB376FC_UFS_FAST_READ_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#include "Tb376fcUfsRoBlock.h"

#ifdef __cplusplus
extern "C" {
#endif

/* UFSHCI single-PRDT entry max is 256 KiB (DATA_BYTE_COUNT = 0x3FFFF = 262144 - 1). */
#define TB376FC_UFS_FAST_READ_MAX_BLOCKS UINT32_C(64)
#define TB376FC_UFS_FAST_READ_MAX_BYTES  (TB376FC_UFS_FAST_READ_MAX_BLOCKS * TB376FC_UFS_BLOCK_BYTES)

/* Multi-slot UFSHCI Legacy SDB geometry (up to 8 cache-line-isolated slots out of NUTRS <= 32). */
#define TB376FC_UFS_MAX_HW_SLOTS          UINT32_C(8)
#define TB376FC_UFS_UTRD_BYTES            UINT32_C(32)
#define TB376FC_UFS_MIN_UTRD_ISOLATION_B  UINT32_C(128) /* 128B UTRD spacing isolates Cortex-X4/LLCC line pairs */
#define TB376FC_UFS_UCD_SLOT_STRIDE_BYTES UINT32_C(1024)
#define TB376FC_UFS_EXTRA_UCD_POOL_BYTES  UINT32_C(8192) /* >= (8 - 1) * 1024, 4K page multiple */
#define TB376FC_UFS_TIMEOUT_TOTAL_US      UINT64_C(5000000)

/* SAM-5 / JESD220E clean transient queue-full SCSI statuses (eligible for bounded retry). */
#define TB376FC_UFS_SCSI_STAT_BUSY          UINT8_C(0x08)
#define TB376FC_UFS_SCSI_STAT_TASK_SET_FULL UINT8_C(0x28)
#define TB376FC_UFS_BUSY_RETRY_MAX          UINT32_C(3)

/* APFS SYNCHRONIZE CACHE(10) optimization levels (boot-arg tb376fc-ufs-sync-opt). */
#define TB376FC_UFS_SYNC_OPT_LEGACY        UINT32_C(0)
#define TB376FC_UFS_SYNC_OPT_COALESCE_EXCL UINT32_C(1)
#define TB376FC_UFS_SYNC_OPT_COALESCE_CONC UINT32_C(2)

/* Pure decision codes for tb376fc_ufs_sync_decide(). */
#define TB376FC_UFS_SYNC_ACT_COALESCE_DONE UINT32_C(0)
#define TB376FC_UFS_SYNC_ACT_WAIT_INFLIGHT UINT32_C(1)
#define TB376FC_UFS_SYNC_ACT_ISSUE_HW      UINT32_C(2)

/* Adaptive READ/WRITE completion poll schedule: 64x1us -> 128x5us -> 320x10us -> 250us sleep. */
#define TB376FC_UFS_POLL_FAST_ITERS  UINT32_C(64)
#define TB376FC_UFS_POLL_MED_ITERS   UINT32_C(192)
#define TB376FC_UFS_POLL_SLEEP_ITERS UINT32_C(512)
#define TB376FC_UFS_POLL_FAST_US     UINT32_C(1)
#define TB376FC_UFS_POLL_MED_US      UINT32_C(5)
#define TB376FC_UFS_POLL_SLOW_US     UINT32_C(10)
#define TB376FC_UFS_POLL_SLEEP_US    UINT32_C(250)

/* Non-spinning SYNCHRONIZE CACHE(10) wait schedule: 32x1us -> 16x10us -> 250us -> 500us -> 1000us sleep. */
#define TB376FC_UFS_SYNC_SPIN_FAST_ITERS  UINT32_C(32)
#define TB376FC_UFS_SYNC_SPIN_MED_ITERS   UINT32_C(48)
#define TB376FC_UFS_SYNC_SLEEP_FAST_ITERS UINT32_C(64)
#define TB376FC_UFS_SYNC_SLEEP_MED_ITERS  UINT32_C(128)
#define TB376FC_UFS_SYNC_SLEEP_FAST_US    UINT32_C(250)
#define TB376FC_UFS_SYNC_SLEEP_MED_US     UINT32_C(500)
#define TB376FC_UFS_SYNC_SLEEP_SLOW_US    UINT32_C(1000)

/* Scoped per-slot control-buffer regions (UTRD=32B, UCD active=656B, RSP=64B). */
#define TB376FC_UFS_SLOT0_UTRD_BYTES     UINT32_C(32)
#define TB376FC_UFS_SLOT0_CMD_BYTES      UINT32_C(32)
#define TB376FC_UFS_SLOT0_RSP_FLUSH_LEN  UINT32_C(64)
#define TB376FC_UFS_SLOT0_PRDT_BYTES     UINT32_C(16)
#define TB376FC_UFS_SLOT0_UCD_ACTIVE_LEN (SM8735_UFS_PRDT_OFFSET + TB376FC_UFS_SLOT0_PRDT_BYTES)

/* SCSI Response UPIU byte-1 residual flags (JESD220E Table 10.17: O=0x40, U=0x20). */
#define TB376FC_UFS_RSP_FLAG_RESIDUAL_MASK UINT8_C(0x60)

typedef struct {
    uint64_t physLba;
    uint32_t physBlocks;
    uint64_t alignedBegin;
    uint32_t headPad;
    uint32_t chunkBytes;
    uint32_t span;
} Tb376fcUfsWindowChunkPlan;

#if defined(__GNUC__) || defined(__clang__)
__extension__ typedef uint64_t __attribute__((__may_alias__)) tb376fc_ufs_u64_alias;
#else
typedef uint64_t tb376fc_ufs_u64_alias;
#endif

static inline uint32_t tb376fc_ufs_poll_delay_us(uint32_t iter) {
    if (iter < TB376FC_UFS_POLL_FAST_ITERS) {
        return TB376FC_UFS_POLL_FAST_US;
    }
    if (iter < TB376FC_UFS_POLL_MED_ITERS) {
        return TB376FC_UFS_POLL_MED_US;
    }
    return TB376FC_UFS_POLL_SLOW_US;
}

static inline uint32_t tb376fc_ufs_io_wait_schedule(uint32_t iter, uint32_t *out_should_sleep) {
    if (iter < TB376FC_UFS_POLL_SLEEP_ITERS) {
        if (out_should_sleep) {
            *out_should_sleep = 0u;
        }
        return tb376fc_ufs_poll_delay_us(iter);
    }
    if (out_should_sleep) {
        *out_should_sleep = 1u;
    }
    return TB376FC_UFS_POLL_SLEEP_US;
}

static inline uint32_t tb376fc_ufs_sync_wait_schedule(uint32_t iter, uint32_t *out_should_sleep) {
    if (iter < TB376FC_UFS_SYNC_SPIN_FAST_ITERS) {
        if (out_should_sleep) {
            *out_should_sleep = 0u;
        }
        return TB376FC_UFS_POLL_FAST_US;
    }
    if (iter < TB376FC_UFS_SYNC_SPIN_MED_ITERS) {
        if (out_should_sleep) {
            *out_should_sleep = 0u;
        }
        return TB376FC_UFS_POLL_SLOW_US;
    }
    if (out_should_sleep) {
        *out_should_sleep = 1u;
    }
    if (iter < TB376FC_UFS_SYNC_SLEEP_FAST_ITERS) {
        return TB376FC_UFS_SYNC_SLEEP_FAST_US;
    }
    if (iter < TB376FC_UFS_SYNC_SLEEP_MED_ITERS) {
        return TB376FC_UFS_SYNC_SLEEP_MED_US;
    }
    return TB376FC_UFS_SYNC_SLEEP_SLOW_US;
}

static inline uint32_t tb376fc_ufs_popcount32(uint32_t mask) {
    uint32_t cnt = 0u;
    while (mask != 0u) {
        mask &= (mask - 1u);
        cnt++;
    }
    return cnt;
}

static inline int32_t tb376fc_ufs_find_free_slot(uint32_t leased_mask, uint32_t slot_count) {
    uint32_t limit = (slot_count > TB376FC_UFS_MAX_HW_SLOTS) ? TB376FC_UFS_MAX_HW_SLOTS : slot_count;
    uint32_t i;
    for (i = 0u; i < limit; ++i) {
        if ((leased_mask & (UINT32_C(1) << i)) == 0u) {
            return (int32_t)i;
        }
    }
    return -1;
}

static inline uint32_t tb376fc_ufs_clamp_qd(uint32_t raw_qd) {
    if (raw_qd == 0u) {
        return TB376FC_UFS_MAX_HW_SLOTS;
    }
    if (raw_qd > TB376FC_UFS_MAX_HW_SLOTS) {
        return TB376FC_UFS_MAX_HW_SLOTS;
    }
    return raw_qd;
}

static inline uint32_t tb376fc_ufs_clamp_sync_opt(uint32_t raw_opt) {
    if (raw_opt > TB376FC_UFS_SYNC_OPT_COALESCE_CONC) {
        return TB376FC_UFS_SYNC_OPT_COALESCE_CONC;
    }
    return raw_opt;
}

/*
 * Computes cache-line-isolated UTRD slot stride and effective slot count.
 * Adjacent 32-byte UTRDs share a 64-byte (or 128-byte) ARM64 D-cache line;
 * striding hwSlot = idx * stride eliminates ALL non-coherent DMA false sharing!
 */
static inline void tb376fc_ufs_calc_slot_geometry(
    uint32_t nutrs,
    uint32_t dcache_line_bytes,
    uint32_t req_qd,
    uint32_t *out_stride,
    uint32_t *out_slots) {
    uint32_t eff_nutrs = (nutrs == 0u) ? 1u : ((nutrs > 32u) ? 32u : nutrs);
    uint32_t eff_qd = tb376fc_ufs_clamp_qd(req_qd);
    uint32_t line = dcache_line_bytes;
    uint32_t stride;
    uint32_t max_by_nutrs;
    uint32_t slots;

    if (line < TB376FC_UFS_UTRD_BYTES) {
        line = 64u;
    } else if (line > 256u) {
        line = 256u;
    }

    /* Prefer 128-byte UTRD spacing whenever NUTRS fits all requested slots at stride >= 4
     * (e.g., NUTRS=32, QD=8 -> hwSlots 0,4,8,12,16,20,24,28), eliminating L2/LLCC line-pair sharing! */
    if (line < TB376FC_UFS_MIN_UTRD_ISOLATION_B && eff_nutrs >= 32u &&
        (1u + (eff_nutrs - 1u) / (TB376FC_UFS_MIN_UTRD_ISOLATION_B / TB376FC_UFS_UTRD_BYTES)) >= eff_qd) {
        line = TB376FC_UFS_MIN_UTRD_ISOLATION_B;
    }

    stride = (line + TB376FC_UFS_UTRD_BYTES - 1u) / TB376FC_UFS_UTRD_BYTES;
    if (stride < 1u) {
        stride = 1u;
    }

    if (eff_nutrs <= 1u || eff_qd <= 1u) {
        if (out_stride) *out_stride = 1u;
        if (out_slots) *out_slots = 1u;
        return;
    }

    max_by_nutrs = 1u + (eff_nutrs - 1u) / stride;
    slots = (eff_qd < max_by_nutrs) ? eff_qd : max_by_nutrs;
    if (slots > TB376FC_UFS_MAX_HW_SLOTS) {
        slots = TB376FC_UFS_MAX_HW_SLOTS;
    }
    if (slots <= 1u) {
        stride = 1u;
        slots = 1u;
    }
    if (out_stride) *out_stride = stride;
    if (out_slots) *out_slots = slots;
}

static inline uint32_t tb376fc_ufs_slot_hw_index(uint32_t slot_idx, uint32_t stride) {
    return slot_idx * ((stride == 0u) ? 1u : stride);
}

static inline uint32_t tb376fc_ufs_slot_utrd_offset(uint32_t hw_slot) {
    return hw_slot * TB376FC_UFS_UTRD_BYTES;
}

static inline uint32_t tb376fc_ufs_sync_decide(
    uint32_t force_hw,
    uint32_t sync_opt,
    uint64_t write_seq,
    uint64_t synced_write_seq,
    uint32_t sync_in_flight,
    uint64_t sync_inflight_target_seq) {
    if (force_hw != 0u || sync_opt == TB376FC_UFS_SYNC_OPT_LEGACY) {
        return TB376FC_UFS_SYNC_ACT_ISSUE_HW;
    }
    if (write_seq <= synced_write_seq) {
        return TB376FC_UFS_SYNC_ACT_COALESCE_DONE;
    }
    if (sync_in_flight != 0u && write_seq <= sync_inflight_target_seq) {
        return TB376FC_UFS_SYNC_ACT_WAIT_INFLIGHT;
    }
    return TB376FC_UFS_SYNC_ACT_ISSUE_HW;
}

static inline uint32_t tb376fc_ufs_avg_us(uint64_t total_us, uint64_t count) {
    uint64_t avg;
    if (count == 0ULL) {
        return 0u;
    }
    avg = total_us / count;
    return (avg > UINT32_MAX) ? UINT32_MAX : (uint32_t)avg;
}

/*
 * Returns 1 ONLY for clean SAM-5/JESD220E transient flow-control rejections
 * (OCS==0, RESPONSE UPIU 0x21, no residual O/U, UTP Response==TARGET_SUCCESS,
 * SCSI Status == BUSY(0x08) or TASK_SET_FULL(0x28)). NEVER retries OCS errors,
 * residual errors, CHECK CONDITION, timeouts, SMMU faults, or VR mismatches!
 */
static inline uint32_t tb376fc_ufs_scsi_status_retryable(
    uint32_t ocs,
    uint8_t rsp0,
    uint8_t rsp1,
    uint8_t rsp6,
    uint8_t rsp7) {
    if (ocs != 0u) {
        return 0u;
    }
    if ((rsp0 & UINT8_C(0x3f)) != UINT8_C(0x21)) {
        return 0u;
    }
    if ((rsp1 & TB376FC_UFS_RSP_FLAG_RESIDUAL_MASK) != 0u) {
        return 0u;
    }
    if (rsp6 != 0u) {
        return 0u;
    }
    if (rsp7 == TB376FC_UFS_SCSI_STAT_BUSY || rsp7 == TB376FC_UFS_SCSI_STAT_TASK_SET_FULL) {
        return 1u;
    }
    return 0u;
}

static inline uint32_t tb376fc_ufs_busy_retry_delay_us(uint32_t attempt) {
    if (attempt == 0u) {
        return UINT32_C(100);
    }
    if (attempt == 1u) {
        return UINT32_C(500);
    }
    return UINT32_C(2000);
}

static inline void tb376fc_ufs_fast_zero(void *dst, size_t n) {
    uint8_t *p = (uint8_t *)dst;
    size_t i = 0u;
    if (!p || n == 0u) {
        return;
    }
    if ((((uintptr_t)p) & UINT32_C(7)) == 0u) {
        tb376fc_ufs_u64_alias *w = (tb376fc_ufs_u64_alias *)dst;
        size_t words = n >> 3;
        size_t wi = 0u;
        while (wi + 4u <= words) {
            w[wi + 0u] = 0ULL;
            w[wi + 1u] = 0ULL;
            w[wi + 2u] = 0ULL;
            w[wi + 3u] = 0ULL;
            wi += 4u;
        }
        while (wi < words) {
            w[wi] = 0ULL;
            ++wi;
        }
        i = words << 3;
    }
    while (i < n) {
        p[i] = 0u;
        ++i;
    }
}

static inline void tb376fc_ufs_fast_copy(void *dst, const void *src, size_t n) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    size_t i = 0u;
    if (!d || !s || n == 0u || d == s) {
        return;
    }
    if (((((uintptr_t)d) | ((uintptr_t)s)) & UINT32_C(7)) == 0u) {
        tb376fc_ufs_u64_alias *dw = (tb376fc_ufs_u64_alias *)dst;
        const tb376fc_ufs_u64_alias *sw = (const tb376fc_ufs_u64_alias *)src;
        size_t words = n >> 3;
        size_t wi = 0u;
        while (wi + 4u <= words) {
            uint64_t v0 = sw[wi + 0u];
            uint64_t v1 = sw[wi + 1u];
            uint64_t v2 = sw[wi + 2u];
            uint64_t v3 = sw[wi + 3u];
            dw[wi + 0u] = v0;
            dw[wi + 1u] = v1;
            dw[wi + 2u] = v2;
            dw[wi + 3u] = v3;
            wi += 4u;
        }
        while (wi < words) {
            dw[wi] = sw[wi];
            ++wi;
        }
        i = words << 3;
    }
    while (i < n) {
        d[i] = s[i];
        ++i;
    }
}

/*
 * O(log N) logical-block extent lookup on monotonic logicalBlockStart table,
 * with O(1) hint check for sequential chunks and next-extent crossing.
 */
static inline const Tb376fcShngextExtent *tb376fc_ufs_find_extent_bsearch(
    const Tb376fcShngextExtent *exts,
    uint32_t extCount,
    uint64_t logicalBlock,
    uint32_t *hintIdx) {
    uint32_t lo;
    uint32_t hi;
    if (!exts || extCount == 0u) {
        return NULL;
    }
    if (hintIdx && *hintIdx < extCount) {
        uint32_t h = *hintIdx;
        const Tb376fcShngextExtent *cand = &exts[h];
        if (logicalBlock >= cand->logicalBlockStart &&
            logicalBlock - cand->logicalBlockStart < cand->blockCount) {
            return cand;
        }
        if (h + 1u < extCount) {
            const Tb376fcShngextExtent *next = &exts[h + 1u];
            if (logicalBlock >= next->logicalBlockStart &&
                logicalBlock - next->logicalBlockStart < next->blockCount) {
                *hintIdx = h + 1u;
                return next;
            }
        }
    }
    lo = 0u;
    hi = extCount;
    while (lo < hi) {
        uint32_t mid = lo + (hi - lo) / 2u;
        const Tb376fcShngextExtent *cand = &exts[mid];
        if (logicalBlock < cand->logicalBlockStart) {
            hi = mid;
        } else if (logicalBlock - cand->logicalBlockStart >= cand->blockCount) {
            lo = mid + 1u;
        } else {
            if (hintIdx) {
                *hintIdx = mid;
            }
            return cand;
        }
    }
    return NULL;
}

/*
 * O(log N) physical-LBA containment check for strictly ascending SHNGEXT1 tables
 * (sortedness proven by tb376fcParseAndVerifyShngext1).
 */
static inline bool tb376fc_ufs_range_in_sorted_extents_bsearch(
    const Tb376fcShngextTable *table,
    uint64_t lba,
    uint32_t blocks,
    uint32_t maxBlocks) {
    uint64_t reqEnd;
    uint32_t lo;
    uint32_t hi;
    if (!table || !table->verified || blocks == 0u || blocks > maxBlocks) {
        return false;
    }
    if (lba < table->userdataFirstLba || lba > table->userdataLastLba) {
        return false;
    }
    if ((uint64_t)(blocks - 1u) > table->userdataLastLba - lba) {
        return false;
    }
    reqEnd = lba + (uint64_t)(blocks - 1u);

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
            return (lba >= ext->lbaStart) && (reqEnd <= extEnd);
        }
    }
    return false;
}

/*
 * Plan one VerifiedRoot RO window read chunk that fits strictly inside:
 *   1) a single contiguous SHNGEXT1 physical extent (zero cross-extent snapshot copy!), AND
 *   2) a single DMA transfer buffer of `maxXferBlocks * 4096` bytes (up to 256 KiB single PRDT).
 */
static inline int tb376fc_ufs_plan_window_chunk(
    uint64_t winOffset,
    uint64_t winSize,
    uint64_t reqOff,
    uint64_t remBytes,
    uint32_t maxXferBlocks,
    const Tb376fcShngextExtent *exts,
    uint32_t extCount,
    uint64_t totalContainerBlocks,
    uint32_t *extHint,
    Tb376fcUfsWindowChunkPlan *out) {
    uint64_t alignedBegin;
    uint32_t headPad;
    uint64_t containerLogicalBlock;
    const Tb376fcShngextExtent *ext;
    uint64_t offInExt;
    uint64_t availInExt;
    uint32_t maxBlocksThisExt;
    uint64_t maxChunkBytes;
    uint32_t chunkBytes;
    uint64_t reqEnd;
    uint64_t tailPad;
    uint64_t windowTail;
    uint32_t span;
    uint32_t physBlocks;
    uint64_t physLba;

    if (!out || !exts || extCount == 0u || remBytes == 0ULL || maxXferBlocks == 0u ||
        maxXferBlocks > TB376FC_UFS_FAST_READ_MAX_BLOCKS ||
        (winOffset & (TB376FC_UFS_BLOCK_BYTES - 1ULL)) != 0ULL ||
        reqOff >= winSize || remBytes > winSize - reqOff) {
        return TB376FC_UFS_ERR_ARG;
    }

    alignedBegin = reqOff & ~((uint64_t)TB376FC_UFS_BLOCK_BYTES - 1ULL);
    headPad = (uint32_t)(reqOff - alignedBegin);
    containerLogicalBlock = (winOffset + alignedBegin) / TB376FC_UFS_BLOCK_BYTES;
    if (containerLogicalBlock >= totalContainerBlocks) {
        return TB376FC_UFS_ERR_SHNGEXT_BOUNDS;
    }

    ext = tb376fc_ufs_find_extent_bsearch(exts, extCount, containerLogicalBlock, extHint);
    if (!ext) {
        return TB376FC_UFS_ERR_SHNGEXT_BOUNDS;
    }

    offInExt = containerLogicalBlock - ext->logicalBlockStart;
    availInExt = ext->blockCount - offInExt;
    if (availInExt == 0ULL) {
        return TB376FC_UFS_ERR_SHNGEXT_BOUNDS;
    }
    maxBlocksThisExt = (availInExt > (uint64_t)maxXferBlocks)
                           ? maxXferBlocks
                           : (uint32_t)availInExt;
    maxChunkBytes = (uint64_t)maxBlocksThisExt * (uint64_t)TB376FC_UFS_BLOCK_BYTES - (uint64_t)headPad;
    if (maxChunkBytes == 0ULL) {
        return TB376FC_UFS_ERR_ARG;
    }

    chunkBytes = (remBytes > maxChunkBytes) ? (uint32_t)maxChunkBytes : (uint32_t)remBytes;
    reqEnd = reqOff + (uint64_t)chunkBytes;
    tailPad = ((uint64_t)TB376FC_UFS_BLOCK_BYTES - (reqEnd & ((uint64_t)TB376FC_UFS_BLOCK_BYTES - 1ULL))) &
              ((uint64_t)TB376FC_UFS_BLOCK_BYTES - 1ULL);
    windowTail = winSize - reqEnd;
    if (tailPad > windowTail) {
        tailPad = windowTail;
    }

    span = (uint32_t)((reqEnd + tailPad) - alignedBegin);
    physBlocks = (span + TB376FC_UFS_BLOCK_BYTES - 1u) / TB376FC_UFS_BLOCK_BYTES;
    if (span == 0u || span > maxBlocksThisExt * TB376FC_UFS_BLOCK_BYTES ||
        physBlocks == 0u || physBlocks > maxBlocksThisExt) {
        return TB376FC_UFS_ERR_ARG;
    }

    physLba = ext->lbaStart + offInExt;
    if (physLba > UINT32_MAX || (uint64_t)(physBlocks - 1u) > UINT32_MAX - physLba) {
        return TB376FC_UFS_ERR_SHNGEXT_BOUNDS;
    }

    out->physLba = physLba;
    out->physBlocks = physBlocks;
    out->alignedBegin = alignedBegin;
    out->headPad = headPad;
    out->chunkBytes = chunkBytes;
    out->span = span;
    return TB376FC_UFS_OK;
}

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_UFS_FAST_READ_H */
