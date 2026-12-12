// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * Host ASan+UBSan Regression Suite for:
 *   1. UFS Persist Worker Backoff & Post-Reboot Non-Spinning State Machine (Tb376fcPersistBackoff.h)
 *   2. Atomic CoW Multi-Block Byte Writes & Transaction Replay Capacity Pre-Check (Tb376fcNvramAndCow.cpp)
 *   3. Jetsam 16-char Stock App Name Boundary Safety (no past-NUL read under ASan)
 */
#define TB376FC_NVRAM_HOST_TEST 1

#include <atomic>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "Tb376fcNvramAndCow.h"
#include "Tb376fcPersistBackoff.h"

namespace {

std::atomic<uint32_t> gAsserts{0u};
#define CHECK(expr) do { assert(expr); gAsserts.fetch_add(1u, std::memory_order_relaxed); } while (0)

struct MemBaseDisk {
    std::vector<uint8_t> data;
    uint64_t blocks = 0ULL;
    explicit MemBaseDisk(uint64_t nBlocks) : data(static_cast<size_t>(nBlocks) * TB376FC_COW_BLOCK_BYTES, 0u), blocks(nBlocks) {
        for (uint64_t b = 0ULL; b < nBlocks; ++b) {
            std::memset(data.data() + static_cast<size_t>(b) * TB376FC_COW_BLOCK_BYTES,
                        static_cast<int>(0x10u + (b & 0x7fu)), TB376FC_COW_BLOCK_BYTES);
        }
    }
};

int memBaseRead(void *ctx, uint64_t lba, uint32_t blockCount, uint8_t *outBuf) {
    auto *disk = static_cast<MemBaseDisk *>(ctx);
    if (!disk || lba > disk->blocks || blockCount > disk->blocks - lba) {
        return -1;
    }
    std::memcpy(outBuf,
                disk->data.data() + static_cast<size_t>(lba) * TB376FC_COW_BLOCK_BYTES,
                static_cast<size_t>(blockCount) * TB376FC_COW_BLOCK_BYTES);
    return 0;
}

void suite1PersistBackoffAndNoRebootSpin() {
    // Legacy step_ticks: awake & S2Idle both use 5000 ms (50 ticks) instead of 100 ms (10 Hz) churn.
    CHECK(tb376fc_ufs_persist_step_ticks(0u, 0u) == TB376FC_UFS_PERSIST_AWAKE_TICKS);
    CHECK(tb376fc_ufs_persist_step_ticks(0u, 0u) == 50u);
    CHECK(tb376fc_ufs_persist_step_ticks(2u, 0u) == TB376FC_UFS_PERSIST_S2IDLE_TICKS);
    CHECK(tb376fc_ufs_persist_step_ticks(2u, 0u) == 50u);

    // Unified wait_ms decision:
    // 1) Awake clean or dirty -> 5000 ms (0.2 Hz; reboot wakes via tb376fc_ufs_persist_wake)
    CHECK(tb376fc_ufs_persist_wait_ms(0u, 0u, 0u, 0ULL) == 5000u);
    CHECK(tb376fc_ufs_persist_wait_ms(0u, 0u, 0u, 3ULL) == 5000u);
    CHECK(tb376fc_ufs_persist_wait_ms(1u, 0u, 0u, 0ULL) == 5000u);

    // 2) Clean S2Idle (s2 >= 2, dirty == 0) -> 0 Hz indefinite wait!
    CHECK(tb376fc_ufs_persist_wait_ms(2u, 0u, 0u, 0ULL) == TB376FC_UFS_PERSIST_WAIT_INDEFINITE);
    CHECK(tb376fc_ufs_persist_wait_ms(3u, 0u, 0u, 0ULL) == TB376FC_UFS_PERSIST_WAIT_INDEFINITE);

    // 3) Dirty S2Idle (s2 >= 2, dirty > 0) -> 5000 ms batching flush
    CHECK(tb376fc_ufs_persist_wait_ms(2u, 0u, 0u, 1ULL) == 5000u);

    // 4) Pending reboot NOT yet synced -> 0 ms immediate flush (both awake & S2Idle)
    CHECK(tb376fc_ufs_persist_wait_ms(0u, 1u, 0u, 0ULL) == 0u);
    CHECK(tb376fc_ufs_persist_wait_ms(2u, 1u, 0u, 0ULL) == 0u);
    CHECK(tb376fc_ufs_persist_wait_ms(3u, 1u, 0u, 5ULL) == 0u);

    // 5) Post-reboot sync (reboot_synced == 1, reboot_req still latched == 1) -> 5000 ms, NEVER 0 ms!
    CHECK(tb376fc_ufs_persist_wait_ms(0u, 1u, 1u, 0ULL) == 5000u);
    CHECK(tb376fc_ufs_persist_wait_ms(2u, 1u, 1u, 0ULL) == 5000u);
    CHECK(tb376fc_ufs_persist_wait_ms(2u, 1u, 1u, 9ULL) == 5000u);

    // Simulate persist worker state machine across reboot latch: must NOT spin after reboot_synced == 1!
    uint32_t rebootSynced = 0u;
    uint32_t rebootFlushes = 0u;
    uint32_t sleepCallsAfterSync = 0u;
    for (int iter = 0; iter < 5; ++iter) {
        const uint32_t rbt = 1u; // latched permanently until PSCI SYSTEM_RESET
        const uint32_t waitMs = tb376fc_ufs_persist_wait_ms(2u, rbt, rebootSynced, 0ULL);
        const bool wakeOnReboot = (rebootSynced == 0u);
        if (waitMs > 0u) {
            // Once rebootSynced == 1, wakeOnReboot is false -> real sleep (not 0 ns bypass!)
            CHECK(!wakeOnReboot);
            sleepCallsAfterSync++;
        }
        if (rebootSynced == 0u && rbt != 0u) {
            rebootSynced = 1u;
            rebootFlushes++;
        }
    }
    CHECK(rebootFlushes == 1u);
    CHECK(sleepCallsAfterSync == 4u);
}

void suite2CowAtomicWriteBytes() {
    MemBaseDisk disk(32ULL);
    const uint32_t maxSlots = 4u;
    const uint32_t hashCap = 16u;
    std::vector<uint8_t> pages(maxSlots * TB376FC_COW_BLOCK_BYTES, 0u);
    std::vector<Tb376fcCowSlotMeta> meta(maxSlots);
    std::vector<uint32_t> hash(hashCap, 0u);
    Tb376fcBlockCowOverlay ov{};

    CHECK(tb376fc_cow_init(&ov, disk.blocks, 0x12345678ULL, memBaseRead, &disk,
                           pages.data(), maxSlots, meta.data(), hash.data(), hashCap,
                           0ULL, /*readOnly=*/0) == TB376FC_NVRAM_OK);

    // Fill 3 of 4 slots (LBAs 1, 2, 3)
    std::vector<uint8_t> blk(TB376FC_COW_BLOCK_BYTES, 0xAAu);
    CHECK(tb376fc_cow_write_blocks(&ov, 1ULL, 1u, blk.data()) == TB376FC_NVRAM_OK);
    CHECK(tb376fc_cow_write_blocks(&ov, 2ULL, 1u, blk.data()) == TB376FC_NVRAM_OK);
    CHECK(tb376fc_cow_write_blocks(&ov, 3ULL, 1u, blk.data()) == TB376FC_NVRAM_OK);
    CHECK(ov.usedSlots == 3u);

    // Unaligned cross-block write spanning 2 NEW LBAs (5 and 6) requires 2 slots, only 1 free ->
    // MUST fail atomically with ERR_NO_SPACE and leave LBA 5, LBA 6, and usedSlots untouched!
    std::vector<uint8_t> span(TB376FC_COW_BLOCK_BYTES, 0xEEu);
    const uint64_t off5Mid = 5ULL * TB376FC_COW_BLOCK_BYTES + 2048ULL;
    CHECK(tb376fc_cow_write_bytes(&ov, off5Mid, span.size(), span.data()) == TB376FC_NVRAM_ERR_NO_SPACE);
    CHECK(ov.usedSlots == 3u);
    CHECK(tb376fc_cow_has_dirty_block(&ov, 5ULL) == 0);
    CHECK(tb376fc_cow_has_dirty_block(&ov, 6ULL) == 0);

    // Writing across an EXISTING dirty LBA (3) and ONE new LBA (4) requires only 1 new slot -> MUST succeed!
    const uint64_t off3Mid = 3ULL * TB376FC_COW_BLOCK_BYTES + 2048ULL;
    CHECK(tb376fc_cow_write_bytes(&ov, off3Mid, span.size(), span.data()) == TB376FC_NVRAM_OK);
    CHECK(ov.usedSlots == 4u);
    CHECK(tb376fc_cow_has_dirty_block(&ov, 4ULL) == 1);

    std::vector<uint8_t> rb(span.size(), 0u);
    CHECK(tb376fc_cow_read_bytes(&ov, off3Mid, rb.size(), rb.data()) == TB376FC_NVRAM_OK);
    CHECK(rb == span);
}

void suite3CowAtomicReplayCapacity() {
    MemBaseDisk disk(32ULL);

    // 3a. Build 2-transaction log on 8-slot overlay: Tx1 writes LBAs 0..1 (2 slots), Tx2 writes LBAs 2..4 (3 new slots).
    //     Replaying onto a 4-slot overlay MUST commit Tx1 cleanly (2 slots) and reject Tx2 atomically
    //     with ERR_NO_SPACE leaving 0 blocks from Tx2 applied!
    {
        std::vector<uint8_t> srcPages(8u * TB376FC_COW_BLOCK_BYTES, 0u);
        std::vector<Tb376fcCowSlotMeta> srcMeta(8u);
        std::vector<uint32_t> srcHash(32u, 0u);
        Tb376fcBlockCowOverlay src{};
        CHECK(tb376fc_cow_init(&src, disk.blocks, 0xCAFEBABEULL, memBaseRead, &disk,
                               srcPages.data(), 8u, srcMeta.data(), srcHash.data(), 32u,
                               0ULL, 0) == TB376FC_NVRAM_OK);

        std::vector<uint8_t> logBuf(64u * 1024u, 0u);
        size_t logUsed = 0u;
        std::vector<uint8_t> tx1Data(2u * TB376FC_COW_BLOCK_BYTES, 0x51u);
        CHECK(tb376fc_cow_write_blocks(&src, 0ULL, 2u, tx1Data.data()) == TB376FC_NVRAM_OK);
        CHECK(tb376fc_cow_commit_to_log(&src, logBuf.data(), logBuf.size(), &logUsed) == TB376FC_NVRAM_OK);

        std::vector<uint8_t> tx2Data(3u * TB376FC_COW_BLOCK_BYTES, 0x72u);
        CHECK(tb376fc_cow_write_blocks(&src, 2ULL, 3u, tx2Data.data()) == TB376FC_NVRAM_OK);
        CHECK(tb376fc_cow_commit_to_log(&src, logBuf.data(), logBuf.size(), &logUsed) == TB376FC_NVRAM_OK);

        std::vector<uint8_t> dstPages(4u * TB376FC_COW_BLOCK_BYTES, 0u);
        std::vector<Tb376fcCowSlotMeta> dstMeta(4u);
        std::vector<uint32_t> dstHash(16u, 0u);
        Tb376fcBlockCowOverlay dst{};
        CHECK(tb376fc_cow_init(&dst, disk.blocks, 0xCAFEBABEULL, memBaseRead, &disk,
                               dstPages.data(), 4u, dstMeta.data(), dstHash.data(), 16u,
                               0ULL, 0) == TB376FC_NVRAM_OK);

        Tb376fcCowReplayStats stats{};
        CHECK(tb376fc_cow_replay_log(&dst, logBuf.data(), logUsed, &stats) == TB376FC_NVRAM_ERR_NO_SPACE);
        CHECK(stats.committedTransactions == 1u);
        CHECK(stats.lastCommittedTxSeq == 1ULL);
        CHECK(dst.usedSlots == 2u);
        CHECK(dst.committedTxSeq == 1ULL);
        CHECK(tb376fc_cow_has_dirty_block(&dst, 0ULL) == 1);
        CHECK(tb376fc_cow_has_dirty_block(&dst, 1ULL) == 1);
        // ZERO blocks from Tx2 (LBAs 2, 3, 4) may be partially applied!
        CHECK(tb376fc_cow_has_dirty_block(&dst, 2ULL) == 0);
        CHECK(tb376fc_cow_has_dirty_block(&dst, 3ULL) == 0);
        CHECK(tb376fc_cow_has_dirty_block(&dst, 4ULL) == 0);
    }

    // 3b. DISCARD freeing slots in Tx2 allows 2 new writes to fit inside a 4-slot overlay!
    {
        std::vector<uint8_t> srcPages(4u * TB376FC_COW_BLOCK_BYTES, 0u);
        std::vector<Tb376fcCowSlotMeta> srcMeta(4u);
        std::vector<uint32_t> srcHash(16u, 0u);
        Tb376fcBlockCowOverlay src{};
        CHECK(tb376fc_cow_init(&src, disk.blocks, 0xFEEDFACEULL, memBaseRead, &disk,
                               srcPages.data(), 4u, srcMeta.data(), srcHash.data(), 16u,
                               0ULL, 0) == TB376FC_NVRAM_OK);

        std::vector<uint8_t> logBuf(64u * 1024u, 0u);
        size_t logUsed = 0u;
        std::vector<uint8_t> tx1Data(4u * TB376FC_COW_BLOCK_BYTES, 0x33u);
        CHECK(tb376fc_cow_write_blocks(&src, 0ULL, 4u, tx1Data.data()) == TB376FC_NVRAM_OK);
        CHECK(tb376fc_cow_commit_to_log(&src, logBuf.data(), logBuf.size(), &logUsed) == TB376FC_NVRAM_OK);

        // Tx2 discards LBAs 0..1 (freeing 2 slots) and writes LBAs 10..11 (using 2 slots)
        CHECK(tb376fc_cow_discard_blocks(&src, 0ULL, 2u) == TB376FC_NVRAM_OK);
        std::vector<uint8_t> tx2Data(2u * TB376FC_COW_BLOCK_BYTES, 0x88u);
        CHECK(tb376fc_cow_write_blocks(&src, 10ULL, 2u, tx2Data.data()) == TB376FC_NVRAM_OK);
        CHECK(tb376fc_cow_commit_to_log(&src, logBuf.data(), logBuf.size(), &logUsed) == TB376FC_NVRAM_OK);

        std::vector<uint8_t> dstPages(4u * TB376FC_COW_BLOCK_BYTES, 0u);
        std::vector<Tb376fcCowSlotMeta> dstMeta(4u);
        std::vector<uint32_t> dstHash(16u, 0u);
        Tb376fcBlockCowOverlay dst{};
        CHECK(tb376fc_cow_init(&dst, disk.blocks, 0xFEEDFACEULL, memBaseRead, &disk,
                               dstPages.data(), 4u, dstMeta.data(), dstHash.data(), 16u,
                               0ULL, 0) == TB376FC_NVRAM_OK);

        Tb376fcCowReplayStats stats{};
        CHECK(tb376fc_cow_replay_log(&dst, logBuf.data(), logUsed, &stats) == TB376FC_NVRAM_OK);
        CHECK(stats.committedTransactions == 2u);
        CHECK(dst.usedSlots == 4u);
        CHECK(tb376fc_cow_has_dirty_block(&dst, 0ULL) == 0);
        CHECK(tb376fc_cow_has_dirty_block(&dst, 1ULL) == 0);
        CHECK(tb376fc_cow_has_dirty_block(&dst, 2ULL) == 1);
        CHECK(tb376fc_cow_has_dirty_block(&dst, 3ULL) == 1);
        CHECK(tb376fc_cow_has_dirty_block(&dst, 10ULL) == 1);
        CHECK(tb376fc_cow_has_dirty_block(&dst, 11ULL) == 1);
    }
}

bool jetsamMatchFixed(const char *name) {
    static const char *const stock_apps[] = {
        "MobileSafari", "Files", "SequoiaTranslato", "DockFolderViewSe", "com.apple.WebKi",
    };
    for (size_t i = 0; i < sizeof(stock_apps) / sizeof(stock_apps[0]); ++i) {
        const size_t n = std::strlen(stock_apps[i]);
        if (std::strncmp(name, stock_apps[i], 15) == 0 &&
            (n >= 15 || name[n] == '\0')) {
            return true;
        }
    }
    return false;
}

void suite4JetsamAppNameBoundaryAsan() {
    // Exact 16-byte heap buffers (15 chars + NUL) matching 16-char entries -> ZERO OOB read under ASan!
    auto makeExactHeapStr = [](const char *s) -> char * {
        const size_t len = std::strlen(s);
        char *p = static_cast<char *>(std::malloc(len + 1u));
        std::memcpy(p, s, len + 1u);
        return p;
    };
    char *s1 = makeExactHeapStr("SequoiaTranslat"); // 15 chars + NUL = 16 bytes
    char *s2 = makeExactHeapStr("DockFolderViewS"); // 15 chars + NUL = 16 bytes
    char *s3 = makeExactHeapStr("Files");
    char *s4 = makeExactHeapStr("FilesX");
    CHECK(jetsamMatchFixed(s1));
    CHECK(jetsamMatchFixed(s2));
    CHECK(jetsamMatchFixed(s3));
    CHECK(!jetsamMatchFixed(s4));
    std::free(s1);
    std::free(s2);
    std::free(s3);
    std::free(s4);
}

}  // namespace

int main() {
    suite1PersistBackoffAndNoRebootSpin();
    suite2CowAtomicWriteBytes();
    suite3CowAtomicReplayCapacity();
    suite4JetsamAppNameBoundaryAsan();
    std::printf("[tb376fc-storage-reg-test] PASS: 4/4 suites (%u assertions) — persist 0Hz S2Idle / 0%% post-reboot spin, atomic CoW write_bytes & replay, jetsam ASan boundary!\n",
                gAsserts.load());
    return 0;
}
