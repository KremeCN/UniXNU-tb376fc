// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "NativeAdrenoPool.h"

extern "C" {
uint64_t gPhysBase = 0x8c0000000ULL;
uint64_t gPhysSize = 0x100000000ULL;
boolean_t PE_parse_boot_argn(const char *k, void *out, int sz) {
    if (strcmp(k, "gpu-pool") == 0 && sz == 4) { *(uint32_t *)out = 2u; return 1; }
    return 0;
}
}
static uint32_t gScrubCalls = 0;
static size_t gScrubBytes = 0;
static uint32_t gDropLinesCalls = 0;
static uint32_t gDirtyNotifies = 0;

static void onDirty(void) { gDirtyNotifies++; }

void *NativeAdrenoPoolMapRange(uint64_t, size_t bytes, void **owner) {
    void *buf = malloc(bytes);
    memset(buf, 0xA5, bytes); // simulate non-zero boot DRAM!
    *owner = buf;
    return buf;
}
IOReturn NativeAdrenoPoolScrub(void *mapping, size_t bytes, bool drop_lines) {
    gScrubCalls++;
    gScrubBytes += bytes;
    if (drop_lines) gDropLinesCalls++;
    memset(mapping, 0, bytes);
    return kIOReturnSuccess;
}
static bool allByte(const void *p, size_t n, uint8_t b) {
    const auto *u = static_cast<const uint8_t *>(p);
    for (size_t i = 0; i < n; ++i) if (u[i] != b) return false;
    return true;
}

int main() {
    NativeAdrenoPoolRegisterDirtyNotifier(onDirty);
    assert(native_adreno_pool_add(0x880000000ULL, 32ULL << 20) == kIOReturnSuccess);

    // 1. Cold 4 MiB alloc for PID 140: MUST zero boot 0xA5 -> 100% 0x00!
    NativeAdrenoPoolGrant *g1 = nullptr;
    assert(NativeAdrenoPoolAllocateForOwner(4ULL << 20, 1ULL << 36, true, 140u, true, true, &g1) == kIOReturnSuccess);
    assert(g1 && gScrubCalls == 1 && gScrubBytes == (4ULL << 20));
    assert(allByte(g1->runs[0].mapping, 4ULL << 20, 0x00));
    memset(g1->runs[0].mapping, 0x5C, 4ULL << 20); // PID 140 paints non-zero frame pixels!
    NativeAdrenoPoolNoteView(g1, false);
    NativeAdrenoPoolRelease(g1);
    assert(gDirtyNotifies == 1u);

    // 2. Warm 4 MiB alloc for SAME PID 140 WITHOUT bg scrubber (even with allow_zero_skip=true!):
    //    ZERO-GHOSTING: MUST STILL return 100% 0x00 (sync fallback scrub, ZERO ghost trails!).
    gScrubCalls = 0; gScrubBytes = 0; gDropLinesCalls = 0;
    NativeAdrenoPoolGrant *g2 = nullptr;
    assert(NativeAdrenoPoolAllocateForOwner(4ULL << 20, 1ULL << 36, true, 140u, true, true, &g2) == kIOReturnSuccess);
    assert(g2 && gScrubCalls == 1 && gScrubBytes == (4ULL << 20));
    assert(gDropLinesCalls == 1); // viewed page dropped cache lines!
    assert(allByte(g2->runs[0].mapping, 4ULL << 20, 0x00));
    memset(g2->runs[0].mapping, 0x7E, 4ULL << 20); // dirty again!
    NativeAdrenoPoolNoteView(g2, false);
    NativeAdrenoPoolRelease(g2);

    // 3. Background scrubber runs off render thread: scrubs recycled 4 MiB + pre-zeroes 8 MiB cold reserve!
    gScrubCalls = 0; gScrubBytes = 0; gDropLinesCalls = 0;
    size_t bgTotalPages = 0;
    while (size_t n = NativeAdrenoPoolScrubBackgroundBatch(512u, true, 3072u)) {
        bgTotalPages += n;
    }
    assert(bgTotalPages >= 3072u); // 12 MiB pre-zeroed (4 MiB recycled + 8 MiB cold)!
    assert(gDropLinesCalls >= 1u); // recycled viewed pages had drop_lines=true!
    uint64_t clnKiB = 0, dirtyKiB = 0, recDirtyKiB = 0;
    NativeAdrenoPoolGetCleanStats(&clnKiB, &dirtyKiB, &recDirtyKiB);
    assert(recDirtyKiB == 0 && clnKiB >= (12ULL << 10));

    // 4. Warm 4 MiB alloc for SAME PID 140 AFTER bg scrub:
    //    0 synchronous render-thread scrub AND 100% 0x00 (ZERO ghosting + <2 us fast path)!
    gScrubCalls = 0; gScrubBytes = 0;
    NativeAdrenoPoolGrant *g3 = nullptr;
    assert(NativeAdrenoPoolAllocateForOwner(4ULL << 20, 1ULL << 36, true, 140u, false, true, &g3) == kIOReturnSuccess);
    assert(g3 && gScrubCalls == 0 && gScrubBytes == 0);
    assert(allByte(g3->runs[0].mapping, 4ULL << 20, 0x00));
    assert(native_adreno_pool_zero_skip[1] >= (4ULL << 10));
    memset(g3->runs[0].mapping, 0x33, 4ULL << 20);
    NativeAdrenoPoolRelease(g3);

    // 5. Cross-PID 6 MiB alloc for PID 270 -> hits pre-zeroed clean pages -> 0 sync scrub AND 100% 0x00!
    gScrubCalls = 0; gScrubBytes = 0;
    NativeAdrenoPoolGrant *g4 = nullptr;
    assert(NativeAdrenoPoolAllocateForOwner(6ULL << 20, 1ULL << 36, true, 270u, false, true, &g4) == kIOReturnSuccess);
    assert(g4 && gScrubCalls == 0 && gScrubBytes == 0);
    assert(allByte(g4->runs[0].mapping, 6ULL << 20, 0x00));
    memset(g4->runs[0].mapping, 0x99, 6ULL << 20);
    NativeAdrenoPoolRelease(g4);

    // 6. Lazy full-pool bg scrub: cleans 100% of remaining 32 MiB pool!
    while (NativeAdrenoPoolScrubBackgroundBatch(512u, false, 0u) > 0u) {}
    NativeAdrenoPoolGetCleanStats(&clnKiB, &dirtyKiB, &recDirtyKiB);
    assert(clnKiB == (32ULL << 10) && dirtyKiB == 0 && recDirtyKiB == 0);

    // 7. Partial clean/dirty span test: dirty a 2 MiB slice, then allocate 16 MiB covering mixed clean+dirty!
    NativeAdrenoPoolGrant *g5 = nullptr;
    assert(NativeAdrenoPoolAllocateForOwner(2ULL << 20, 1ULL << 36, true, 300u, false, true, &g5) == kIOReturnSuccess);
    assert(allByte(g5->runs[0].mapping, 2ULL << 20, 0x00));
    memset(g5->runs[0].mapping, 0xCC, 2ULL << 20);
    NativeAdrenoPoolRelease(g5);
    // Without running bg scrubber, allocate 32 MiB (entire pool = 30 MiB clean + 2 MiB dirty):
    // MUST scrub ONLY the 2 MiB dirty sub-span AND return 100% 0x00 across all 32 MiB!
    gScrubCalls = 0; gScrubBytes = 0;
    NativeAdrenoPoolGrant *gAll = nullptr;
    assert(NativeAdrenoPoolAllocateForOwner(32ULL << 20, 1ULL << 36, true, 301u, false, true, &gAll) == kIOReturnSuccess);
    assert(gAll && gScrubCalls == 1 && gScrubBytes == (2ULL << 20));
    for (uint32_t r = 0; r < gAll->count; ++r) {
        assert(allByte(gAll->runs[r].mapping, gAll->runs[r].bytes, 0x00));
    }
    NativeAdrenoPoolRelease(gAll);

    // 8. 200-iteration warm/cold stress loop asserting 100% 0x00 on EVERY SINGLE ALLOCATION!
    for (uint32_t iter = 0; iter < 200u; ++iter) {
        if ((iter & 3u) == 0u) {
            NativeAdrenoPoolScrubBackgroundBatch(512u, true, 4096u);
        }
        const size_t sz = ((iter % 8u) + 1u) * (512ULL << 10);
        NativeAdrenoPoolGrant *g = nullptr;
        assert(NativeAdrenoPoolAllocateForOwner(sz, 1ULL << 36, true, 140u + (iter % 3u), true, true, &g) == kIOReturnSuccess);
        for (uint32_t r = 0; r < g->count; ++r) {
            assert(allByte(g->runs[r].mapping, g->runs[r].bytes, 0x00));
            memset(g->runs[r].mapping, static_cast<int>(0x11 + (iter & 0x7f)), g->runs[r].bytes);
        }
        if (iter & 1u) NativeAdrenoPoolNoteView(g, false);
        NativeAdrenoPoolRelease(g);
    }
    std::printf(
        "PASS: NativeAdrenoPool 100%% Zero-Init (cold+warm+same-PID+cross-PID+bg-scrub+200x stress) bgz=%lluMiB pzero=%lluMiB\n",
        static_cast<unsigned long long>(native_adreno_pool_bg_zero[1] >> 10),
        static_cast<unsigned long long>(native_adreno_pool_zero_skip[1] >> 10));
    return 0;
}
