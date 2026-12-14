// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan unit test suite for Tb376fcPerfTrace ("PRF1") binary ring ABI,
// timestamp conversions, disabled zero-cost path, wrap-around fidelity,
// multi-threaded stress, and USB 0x8E/0x8F framing helpers.
#include "Tb376fcPerfTrace.h"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <thread>
#include <vector>

namespace {

static int gFailures = 0;

#define CHECK(cond)                                                                           \
    do {                                                                                      \
        if (!(cond)) {                                                                        \
            std::fprintf(stderr, "CHECK FAILED (%s:%d): %s\n", __FILE__, __LINE__, #cond);    \
            ++gFailures;                                                                      \
            return false;                                                                     \
        }                                                                                     \
    } while (0)

struct FakeClock {
    uint64_t ticks = 1000000ULL;
    uint64_t step = 240ULL;  // 10 us @ 24 MHz
};

static uint64_t fakeNowTicks(void *ctx) {
    FakeClock *clk = static_cast<FakeClock *>(ctx);
    const uint64_t cur = clk->ticks;
    clk->ticks += clk->step;
    return cur;
}

static bool testAbiSizesOffsetsAndCodec() {
    CHECK(sizeof(Tb376fcPerfHeader) == 64u);
    CHECK(sizeof(Tb376fcPerfEvent) == 32u);
    CHECK(TB376FC_PERF_TRACE_RING_CAPACITY == 262144u);
    CHECK(TB376FC_PERF_TRACE_RING_BYTES == 8388608u);
    CHECK(TB376FC_PERF_TRACE_MAX_TOTAL_BYTES == 8388672u);
    CHECK(TB376FC_USBDBG_PERF_PULL_MAX_DATA == 3520u);
    CHECK(TB376FC_PERF_M2V_FLAG_SPLIT_V2 == 0x0100u);
    CHECK(TB376FC_PERF_M2V_FLAG_COMPOSITOR == 0x0200u);
    CHECK(TB376FC_PERF_M2V_FLAG_ASYNC_ENC == 0x0400u);
    CHECK(TB376FC_PERF_M2V_FLAG_TRUE_THREAD_CPU == 0x0800u);
    CHECK(TB376FC_PERF_M2V_FLAG_WALL_DETAIL == 0x1000u);
    CHECK(TB376FC_PERF_BIND_FLAG_COALESCED == 0x0100u);
    CHECK(TB376FC_PERF_SHADER_FLAG_GMEM == 0x0100u);
    CHECK(TB376FC_PERF_SHADER_FLAG_HAS_DEPTH == 0x0200u);
    CHECK(TB376FC_PERF_SHADER_FLAG_BLEND_EN == 0x0400u);
    CHECK(TB376FC_PERF_SHADER_FLAG_HAS_SPILLS == 0x0800u);
    CHECK(TB376FC_PERF_SHADER_FLAG_LOAD_OP_LOAD == 0x1000u);
    CHECK(TB376FC_PERF_SHADER_FLAG_STORE_OP_STORE == 0x2000u);
    CHECK(TB376FC_PERF_SHADER_FLAG_IS_COMPUTE == 0x4000u);
    CHECK(TB376FC_PERF_SHADER_FLAG_UBWC_COLOR == 0x8000u);
    CHECK(TB376FC_PERF_SHADER_FLAG_STATIC_V2 == 0x0080u);
    CHECK(TB376FC_PERF_RP_FLAG_UBWC_COLOR == 0x1000u);
    CHECK(TB376FC_PERF_RP_FLAG_BLEND_EN == 0x2000u);
    CHECK(TB376FC_PERF_RP_FLAG_HAS_DEPTH == 0x4000u);
    CHECK(TB376FC_PERF_RP_FLAG_PASS_FLAGS_V2 == 0x8000u);
    CHECK(TB376FC_PERF_HDR_FLAG_LEAN == 0x10u);
    CHECK(TB376FC_PERF_FLAG_LEAN == 0x10u);
    CHECK(TB376FC_PERF_MODE_OFF == 0u && TB376FC_PERF_MODE_FULL == 1u && TB376FC_PERF_MODE_LEAN == 2u);
    CHECK(TB376FC_PERF_SCENARIO_INSTANT == 0u && TB376FC_PERF_SCENARIO_START == 1u &&
          TB376FC_PERF_SCENARIO_STOP == 2u && TB376FC_PERF_SCENARIO_PHASE == 3u);
    CHECK(TB376FC_PERF_PHASE_DOWN == 1u && TB376FC_PERF_PHASE_DRAG == 2u &&
          TB376FC_PERF_PHASE_CONSTANT_HOLD == 3u && TB376FC_PERF_PHASE_RELEASE == 4u &&
          TB376FC_PERF_PHASE_INERTIA == 5u && TB376FC_PERF_PHASE_TRANSITION == 6u &&
          TB376FC_PERF_PHASE_IDLE == 7u);
    CHECK(TB376FC_PERF_EVT_METAL_CPU_DETAIL == 17u);
    CHECK(TB376FC_PERF_EVT_RENDER_PASS_GPU_SPAN == 18u);
    CHECK(TB376FC_PERF_EVT_THERMAL_SAMPLE == 19u);
    CHECK(TB376FC_PERF_EVT_METAL_CB_FENCE_BIND == 20u);
    CHECK(TB376FC_PERF_EVT_SHADER_META == 21u);
    CHECK(TB376FC_PERF_EVT_MAX == 21u);

    // Verify exact locked field offsets (zero struct padding)
    CHECK(offsetof(Tb376fcPerfHeader, magic) == 0u);
    CHECK(offsetof(Tb376fcPerfHeader, version) == 4u);
    CHECK(offsetof(Tb376fcPerfHeader, headerBytes) == 8u);
    CHECK(offsetof(Tb376fcPerfHeader, eventBytes) == 12u);
    CHECK(offsetof(Tb376fcPerfHeader, timebaseHz) == 16u);
    CHECK(offsetof(Tb376fcPerfHeader, gpuClkHz) == 20u);
    CHECK(offsetof(Tb376fcPerfHeader, ringCap) == 24u);
    CHECK(offsetof(Tb376fcPerfHeader, count) == 28u);
    CHECK(offsetof(Tb376fcPerfHeader, totalWritten) == 32u);
    CHECK(offsetof(Tb376fcPerfHeader, dropped) == 40u);
    CHECK(offsetof(Tb376fcPerfHeader, startSeq) == 48u);
    CHECK(offsetof(Tb376fcPerfHeader, flags) == 56u);
    CHECK(offsetof(Tb376fcPerfHeader, reserved) == 60u);

    CHECK(offsetof(Tb376fcPerfEvent, tsTicks) == 0u);
    CHECK(offsetof(Tb376fcPerfEvent, pid) == 8u);
    CHECK(offsetof(Tb376fcPerfEvent, type) == 12u);
    CHECK(offsetof(Tb376fcPerfEvent, cpuFlags) == 14u);
    CHECK(offsetof(Tb376fcPerfEvent, arg0) == 16u);
    CHECK(offsetof(Tb376fcPerfEvent, arg1) == 20u);
    CHECK(offsetof(Tb376fcPerfEvent, aux) == 24u);

    // Header encode/decode roundtrip
    Tb376fcPerfHeader inHdr;
    tb376fc_perf_init_empty_header(&inHdr);
    inHdr.count = 1234u;
    inHdr.totalWritten = 70000ULL;
    inHdr.dropped = 4464ULL;
    inHdr.startSeq = 68766ULL;
    inHdr.flags = TB376FC_PERF_HDR_FLAG_ENABLED | TB376FC_PERF_HDR_FLAG_ALLOCATED |
                  TB376FC_PERF_HDR_FLAG_WRAPPED;
    uint8_t wireHdr[64] = {};
    tb376fc_perf_encode_header(&inHdr, wireHdr);
    CHECK(wireHdr[0] == 0x31u && wireHdr[1] == 0x46u && wireHdr[2] == 0x52u && wireHdr[3] == 0x50u);

    Tb376fcPerfHeader outHdr = {};
    CHECK(tb376fc_perf_decode_header(wireHdr, &outHdr) == TB376FC_PERF_OK);
    CHECK(outHdr.magic == TB376FC_PERF_TRACE_MAGIC);
    CHECK(outHdr.version == TB376FC_PERF_TRACE_VERSION);
    CHECK(outHdr.headerBytes == 64u && outHdr.eventBytes == 32u);
    CHECK(outHdr.timebaseHz == 24000000u && outHdr.gpuClkHz == 19200000u);
    CHECK(outHdr.ringCap == 262144u && outHdr.count == 1234u);
    CHECK(outHdr.totalWritten == 70000ULL && outHdr.dropped == 4464ULL && outHdr.startSeq == 68766ULL);
    CHECK(outHdr.flags == inHdr.flags && outHdr.reserved == 0u);

    // Reject corrupted headers (bad magic, bad version, count > ringCap, zero Hz)
    uint8_t badHdr[64];
    std::memcpy(badHdr, wireHdr, sizeof(badHdr));
    badHdr[0] ^= 0x01u;
    CHECK(tb376fc_perf_decode_header(badHdr, &outHdr) == TB376FC_PERF_ERR_ARG);

    std::memcpy(badHdr, wireHdr, sizeof(badHdr));
    tb376fc_perf_put_le32(badHdr + 4u, 99u);
    CHECK(tb376fc_perf_decode_header(badHdr, &outHdr) == TB376FC_PERF_ERR_ARG);

    std::memcpy(badHdr, wireHdr, sizeof(badHdr));
    tb376fc_perf_put_le32(badHdr + 28u, TB376FC_PERF_TRACE_RING_CAPACITY + 1u);
    CHECK(tb376fc_perf_decode_header(badHdr, &outHdr) == TB376FC_PERF_ERR_ARG);

    // Event encode/decode roundtrip
    Tb376fcPerfEvent evIn = {};
    evIn.tsTicks = UINT64_C(0x1122334455667788);
    evIn.pid = 4242u;
    evIn.type = TB376FC_PERF_EVT_GPU_EXEC_SPAN;
    evIn.cpuFlags = static_cast<uint16_t>(5u | TB376FC_PERF_FLAG_GPU_CLK | TB376FC_PERF_RP_FLAG_GMEM);
    evIn.arg0 = 0xCAFEBABEu;
    evIn.arg1 = 3500u;
    evIn.aux = UINT64_C(0xDEADBEEF12345678);
    uint8_t wireEv[32] = {};
    tb376fc_perf_encode_event(&evIn, wireEv);
    Tb376fcPerfEvent evOut = {};
    tb376fc_perf_decode_event(wireEv, &evOut);
    CHECK(evOut.tsTicks == evIn.tsTicks && evOut.pid == evIn.pid &&
          evOut.type == evIn.type && evOut.cpuFlags == evIn.cpuFlags &&
          evOut.arg0 == evIn.arg0 && evOut.arg1 == evIn.arg1 && evOut.aux == evIn.aux);

    // RenderPass & thermal packing helpers
    CHECK(tb376fc_perf_pack_rp_dims(3504u, 2190u) == ((3504u << 16u) | 2190u));
    const uint64_t rpAux = tb376fc_perf_pack_rp_aux(42u, 120u, 2400000u);
    CHECK((rpAux & 0xFFFFu) == 42u);
    CHECK(((rpAux >> 16u) & 0xFFFFu) == 120u);
    CHECK((rpAux >> 32u) == 2400000u);

    CHECK(tb376fc_perf_pack_thermal_arg0(715u, 682u) == ((715u << 16u) | 682u));
    CHECK(tb376fc_perf_pack_thermal_arg1(789u, 0x15u, 10u) == ((789u << 16u) | (0x15u << 8u) | 10u));
    CHECK(tb376fc_perf_pack_thermal_aux(342u, 2u) == ((UINT64_C(342) << 16u) | 2u));

    // CB <-> Fence bind & Shader metadata packing helpers (including clamping)
    const uint64_t bindAux = tb376fc_perf_pack_cb_fence_bind_aux(5u, 2u, 3u);
    CHECK((bindAux & 0xFFFFFFFFULL) == 5ULL);
    CHECK(((bindAux >> 32u) & 0xFFFFULL) == 2ULL);
    CHECK(((bindAux >> 48u) & 0xFFFFULL) == 3ULL);

    const uint32_t smArg0 = tb376fc_perf_pack_shader_meta_arg0(0x1ABCu, 5000u, 14u);
    CHECK((smArg0 & 0xFFFu) == 0xABCu);
    CHECK(((smArg0 >> 12u) & 0xFFFu) == 4095u);
    CHECK(((smArg0 >> 24u) & 0xFFu) == 14u);

    const uint32_t smArg1 = tb376fc_perf_pack_shader_meta_arg1(48u, 32u, 16u, 44u);
    CHECK((smArg1 & 0xFFu) == 48u);
    CHECK(((smArg1 >> 8u) & 0xFFu) == 32u);
    CHECK(((smArg1 >> 16u) & 0xFFu) == 16u);
    CHECK(((smArg1 >> 24u) & 0xFFu) == 44u);

    const uint64_t smAux = tb376fc_perf_pack_shader_meta_aux(9999u, 123u, 4096u, 8u, 0xBEEFu);
    CHECK((smAux & 0xFFFULL) == 4095ULL);
    CHECK(((smAux >> 12u) & 0xFFFULL) == 123ULL);
    CHECK(((smAux >> 24u) & 0xFFFFULL) == 4096ULL);
    CHECK(((smAux >> 40u) & 0xFFULL) == 8ULL);
    CHECK(((smAux >> 48u) & 0xFFFFULL) == 0xBEEFULL);

    // KMD 0x7104 status word + capture generation helpers (OFF/LEAN -> 0, FULL -> 1 | (gen<<8))
    CHECK(tb376fc_perf_pack_kmd_status(TB376FC_PERF_MODE_OFF, 7u) == 0u);
    CHECK(tb376fc_perf_pack_kmd_status(TB376FC_PERF_MODE_LEAN, 7u) == 0u);
    CHECK(tb376fc_perf_status_is_full(0u) == 0u);
    const uint32_t stFull = tb376fc_perf_pack_kmd_status(TB376FC_PERF_MODE_FULL, 0x01234567u);
    CHECK(stFull == (1u | (0x234567u << 8u)));
    CHECK(tb376fc_perf_status_is_full(stFull) == 1u);
    CHECK(tb376fc_perf_status_capture_gen(stFull) == 0x234567u);
    CHECK(tb376fc_perf_status_is_full(1u) == 1u && tb376fc_perf_status_capture_gen(1u) == 0u);

    // Phase sub-marker aux packing/unpacking roundtrip
    const uint64_t phAux = tb376fc_perf_pack_phase_aux(
        TB376FC_PERF_PHASE_CONSTANT_HOLD,
        TB376FC_PERF_SUBSTEP_MT_HOLD,
        2u,
        5u,
        static_cast<uint16_t>(TB376FC_PERF_PHASE_FLAG_EDGE_SWIPE | TB376FC_PERF_PHASE_FLAG_DIRECTION));
    CHECK(tb376fc_perf_phase_unpack_id(phAux) == TB376FC_PERF_PHASE_CONSTANT_HOLD);
    CHECK(tb376fc_perf_phase_unpack_substep(phAux) == TB376FC_PERF_SUBSTEP_MT_HOLD);
    CHECK(tb376fc_perf_phase_unpack_rep(phAux) == 2u);
    CHECK(tb376fc_perf_phase_unpack_profile(phAux) == 5u);
    CHECK(tb376fc_perf_phase_unpack_flags(phAux) ==
          static_cast<uint16_t>(TB376FC_PERF_PHASE_FLAG_EDGE_SWIPE | TB376FC_PERF_PHASE_FLAG_DIRECTION));
    return true;
}

static bool testIntegerTimestampMath() {
    CHECK(tb376fc_perf_ticks24m_to_ns(24000000ULL) == 1000000000ULL);
    CHECK(tb376fc_perf_ticks24m_to_ns(24ULL) == 1000ULL);
    CHECK(tb376fc_perf_ticks24m_to_us(24000000ULL) == 1000000ULL);
    CHECK(tb376fc_perf_ticks19m2_to_ns(19200000ULL) == 1000000000ULL);
    CHECK(tb376fc_perf_ticks19m2_to_us(19200000ULL) == 1000000ULL);
    CHECK(tb376fc_perf_gpu19m2_to_ticks24m(19200000ULL) == 24000000ULL);
    CHECK(tb376fc_perf_ticks24m_to_gpu19m2(24000000ULL) == 19200000ULL);

    // 100-year uptime overflow safety: 100 * 365 * 86400 * 24e6 = 7.56864e16 ticks
    const uint64_t sec100y = UINT64_C(100) * 365ULL * 86400ULL;
    CHECK(tb376fc_perf_ticks24m_to_ns(sec100y * 24000000ULL) == sec100y * 1000000000ULL);
    CHECK(tb376fc_perf_ticks19m2_to_ns(sec100y * 19200000ULL) == sec100y * 1000000000ULL);
    CHECK(tb376fc_perf_ticks_to_ns(1000ULL, 0u) == 0ULL);
    CHECK(tb376fc_perf_ticks_to_us(1000ULL, 0u) == 0ULL);
    CHECK(tb376fc_perf_ticks_to_ns(1000000ULL, 1000000u) == 1000000000ULL);
    CHECK(tb376fc_perf_ticks_to_us(1000000ULL, 1000000u) == 1000000ULL);
    return true;
}

static bool testDisabledZeroCostPath() {
    tb376fc_perf_host_shutdown();

    CHECK(tb376fc_perf_is_enabled() == 0u);
    CHECK(tb376fcPerfTraceEnabled() == 0u);

    // Emit heavily while disabled -> must allocate 0 RAM and record 0 events
    for (uint32_t i = 0u; i < 10000u; ++i) {
        tb376fc_perf_emit(TB376FC_PERF_EVT_DPU_LATCH, 100u, 1u, i, 0u, 0ULL);
        tb376fcPerfTraceRecord(TB376FC_PERF_EVT_TOUCH_REPORT, 0u, 0u, i, i, 0ULL);
        tb376fcPerfTraceRecordAt(1000ULL + i, TB376FC_PERF_EVT_FENCE_IRQ, 0u, 0x10u, i, 0u, 0ULL);
    }

    Tb376fcPerfHeader hdr = {};
    CHECK(tb376fc_perf_snapshot_header(&hdr) == TB376FC_PERF_OK);
    CHECK(hdr.magic == TB376FC_PERF_TRACE_MAGIC);
    CHECK(hdr.count == 0u && hdr.totalWritten == 0ULL && hdr.dropped == 0ULL);
    CHECK((hdr.flags & (TB376FC_PERF_HDR_FLAG_ENABLED | TB376FC_PERF_HDR_FLAG_ALLOCATED)) == 0u);
    CHECK(tb376fc_perf_snapshot_total_bytes() == 64u);

    uint32_t totalBytes = 0u;
    CHECK(tb376fc_perf_pull_prepare(0u, &totalBytes) == TB376FC_PERF_OK);
    CHECK(totalBytes == 64u);
    CHECK(tb376fc_perf_pull_prepare(64u, &totalBytes) == TB376FC_PERF_ERR_ARG);

    uint8_t buf[128] = {};
    const uint32_t got = tb376fc_perf_read_chunk(0u, buf, sizeof(buf));
    CHECK(got == 64u);
    Tb376fcPerfHeader wireHdr = {};
    CHECK(tb376fc_perf_decode_header(buf, &wireHdr) == TB376FC_PERF_OK);
    CHECK(wireHdr.count == 0u && (wireHdr.flags & TB376FC_PERF_HDR_FLAG_ALLOCATED) == 0u);
    CHECK(tb376fc_perf_read_chunk(64u, buf, sizeof(buf)) == 0u);

    tb376fc_perf_host_shutdown();
    return true;
}

static bool testRingWrapAndUnalignedChunkPull() {
    tb376fc_perf_host_shutdown();
    FakeClock clk;
    tb376fc_perf_set_timestamp_hook(fakeNowTicks, &clk);

    CHECK(tb376fc_perf_set_enabled(1u) == TB376FC_PERF_OK);
    CHECK(tb376fc_perf_is_enabled() == 1u);
    CHECK(tb376fcPerfTraceEnabled() == 1u);

    const uint32_t kExtra = 12345u;
    const uint32_t kTotal = TB376FC_PERF_TRACE_RING_CAPACITY + kExtra;
    for (uint32_t seq = 0u; seq < kTotal; ++seq) {
        const uint16_t type = static_cast<uint16_t>(1u + (seq % TB376FC_PERF_EVT_MAX));
        if ((seq & 1u) == 0u) {
            tb376fcPerfTraceRecord(type, 1000u + (seq & 0xFFu), static_cast<uint16_t>(seq & 7u),
                                   seq, seq * 3u, static_cast<uint64_t>(seq) << 16u);
        } else {
            tb376fc_perf_emit(type, 1000u + (seq & 0xFFu), static_cast<uint16_t>(seq & 7u),
                              seq, seq * 3u, static_cast<uint64_t>(seq) << 16u);
        }
    }

    // Disabling must preserve all 262,144 retained events
    CHECK(tb376fc_perf_set_enabled(0u) == TB376FC_PERF_OK);
    CHECK(tb376fc_perf_is_enabled() == 0u);

    // Emitting after disable must be ignored
    tb376fcPerfTraceRecord(TB376FC_PERF_EVT_DPU_LATCH, 999u, 0u, 0xBADu, 0u, 0ULL);

    Tb376fcPerfHeader hdr = {};
    CHECK(tb376fc_perf_snapshot_header(&hdr) == TB376FC_PERF_OK);
    CHECK(hdr.count == TB376FC_PERF_TRACE_RING_CAPACITY);
    CHECK(hdr.totalWritten == kTotal);
    CHECK(hdr.dropped == kExtra);
    CHECK(hdr.startSeq == kExtra);
    CHECK((hdr.flags & TB376FC_PERF_HDR_FLAG_ALLOCATED) != 0u);
    CHECK((hdr.flags & TB376FC_PERF_HDR_FLAG_WRAPPED) != 0u);
    CHECK((hdr.flags & TB376FC_PERF_HDR_FLAG_ENABLED) == 0u);

    // Pull full 8 MiB + 64 B stream using deliberately unaligned chunk sizes (3517 B)
    uint32_t totalBytes = 0u;
    CHECK(tb376fc_perf_pull_prepare(0u, &totalBytes) == TB376FC_PERF_OK);
    CHECK(totalBytes == TB376FC_PERF_TRACE_MAX_TOTAL_BYTES);

    std::vector<uint8_t> blob(totalBytes, 0u);
    uint32_t off = 0u;
    while (off < totalBytes) {
        const uint32_t want = ((off & 1u) == 0u) ? 3517u : 193u;
        const uint32_t got = tb376fc_perf_read_chunk(off, blob.data() + off, want);
        CHECK(got > 0u);
        off += got;
    }
    CHECK(off == totalBytes);
    CHECK(tb376fc_perf_read_chunk(totalBytes, blob.data(), 64u) == 0u);

    // Decode header and verify every single one of the 262,144 retained events in chronological order
    Tb376fcPerfHeader decHdr = {};
    CHECK(tb376fc_perf_decode_header(blob.data(), &decHdr) == TB376FC_PERF_OK);
    CHECK(decHdr.count == TB376FC_PERF_TRACE_RING_CAPACITY);
    CHECK(decHdr.startSeq == kExtra);

    uint64_t prevTs = 0ULL;
    for (uint32_t i = 0u; i < decHdr.count; ++i) {
        Tb376fcPerfEvent ev = {};
        tb376fc_perf_decode_event(blob.data() + 64u + i * 32u, &ev);
        const uint32_t expectedSeq = kExtra + i;
        CHECK(ev.arg0 == expectedSeq);
        CHECK(ev.arg1 == expectedSeq * 3u);
        CHECK(ev.aux == (static_cast<uint64_t>(expectedSeq) << 16u));
        CHECK(ev.type == static_cast<uint16_t>(1u + (expectedSeq % TB376FC_PERF_EVT_MAX)));
        CHECK(ev.tsTicks > prevTs);
        prevTs = ev.tsTicks;
    }

    // Reset clears counters & snapshot
    tb376fc_perf_reset();
    CHECK(tb376fc_perf_snapshot_header(&hdr) == TB376FC_PERF_OK);
    CHECK(hdr.count == 0u && hdr.totalWritten == 0ULL && hdr.dropped == 0ULL && hdr.startSeq == 0ULL);
    CHECK((hdr.flags & TB376FC_PERF_HDR_FLAG_WRAPPED) == 0u);

    tb376fc_perf_host_shutdown();
    return true;
}

static bool testPinnedSnapshotConsistencyWhileLive() {
    tb376fc_perf_host_shutdown();
    CHECK(tb376fc_perf_set_enabled(1u) == TB376FC_PERF_OK);

    for (uint32_t i = 0u; i < 100u; ++i) {
        tb376fcPerfTraceRecordAt(1000ULL + i * 24u, TB376FC_PERF_EVT_DPU_FLIP_SUBMIT, 50u, 1u, i, 0u, 0ULL);
    }

    // Pin snapshot at 100 events (totalBytes = 64 + 3200 = 3264)
    uint32_t pinnedBytes = 0u;
    CHECK(tb376fc_perf_pull_prepare(0u, &pinnedBytes) == TB376FC_PERF_OK);
    CHECK(pinnedBytes == 64u + 100u * 32u);

    // Emit 25 MORE events while tracing is still enabled before reading chunk 0!
    for (uint32_t i = 100u; i < 125u; ++i) {
        tb376fcPerfTraceRecordAt(1000ULL + i * 24u, TB376FC_PERF_EVT_DPU_FLIP_SUBMIT, 50u, 1u, i, 0u, 0ULL);
    }

    // Chunk 0 MUST still reflect the pinned 100-event header matching pinnedBytes!
    uint8_t chunk[512] = {};
    const uint32_t got = tb376fc_perf_read_chunk(0u, chunk, sizeof(chunk));
    CHECK(got == sizeof(chunk));
    Tb376fcPerfHeader hdr = {};
    CHECK(tb376fc_perf_decode_header(chunk, &hdr) == TB376FC_PERF_OK);
    CHECK(hdr.count == 100u && hdr.totalWritten == 100ULL);

    // A subsequent unpinned read at offset 0 refreshes to 125 events
    const uint32_t got2 = tb376fc_perf_read_chunk(0u, chunk, 64u);
    CHECK(got2 == 64u);
    CHECK(tb376fc_perf_decode_header(chunk, &hdr) == TB376FC_PERF_OK);
    CHECK(hdr.count == 125u && hdr.totalWritten == 125ULL);

    tb376fc_perf_host_shutdown();
    return true;
}

static bool testMultithreadedLockFreeStress() {
    tb376fc_perf_host_shutdown();
    CHECK(tb376fc_perf_set_enabled(1u) == TB376FC_PERF_OK);

    constexpr uint32_t kNumWriters = 6u;
    constexpr uint32_t kEventsPerWriter = 50000u;
    std::atomic<bool> stopReaders{false};
    std::atomic<uint64_t> readerChunks{0ULL};
    std::atomic<uint64_t> readerBadHeaders{0ULL};

    std::vector<std::thread> writers;
    for (uint32_t w = 0u; w < kNumWriters; ++w) {
        writers.emplace_back([w]() {
            for (uint32_t i = 0u; i < kEventsPerWriter; ++i) {
                const uint16_t type = static_cast<uint16_t>(1u + ((w + i) % TB376FC_PERF_EVT_MAX));
                tb376fcPerfTraceRecord(type, 100u + w, static_cast<uint16_t>(w & 0xFu),
                                       i, w, (static_cast<uint64_t>(w) << 32u) | i);
            }
        });
    }

    std::vector<std::thread> readers;
    for (uint32_t r = 0u; r < 2u; ++r) {
        readers.emplace_back([&]() {
            uint8_t buf[512];
            while (!stopReaders.load(std::memory_order_acquire)) {
                Tb376fcPerfHeader hdr = {};
                if (tb376fc_perf_snapshot_header(&hdr) == TB376FC_PERF_OK) {
                    if (hdr.magic != TB376FC_PERF_TRACE_MAGIC || hdr.count > hdr.ringCap) {
                        readerBadHeaders.fetch_add(1ULL, std::memory_order_relaxed);
                    }
                }
                const uint32_t got = tb376fc_perf_read_chunk(0u, buf, sizeof(buf));
                if (got >= 64u) {
                    Tb376fcPerfHeader h2 = {};
                    if (tb376fc_perf_decode_header(buf, &h2) != TB376FC_PERF_OK) {
                        readerBadHeaders.fetch_add(1ULL, std::memory_order_relaxed);
                    }
                    readerChunks.fetch_add(1ULL, std::memory_order_relaxed);
                }
            }
        });
    }

    for (auto &t : writers) {
        t.join();
    }
    stopReaders.store(true, std::memory_order_release);
    for (auto &t : readers) {
        t.join();
    }

    CHECK(tb376fc_perf_set_enabled(0u) == TB376FC_PERF_OK);
    CHECK(readerBadHeaders.load() == 0ULL);

    Tb376fcPerfHeader finalHdr = {};
    CHECK(tb376fc_perf_snapshot_header(&finalHdr) == TB376FC_PERF_OK);
    const uint64_t expectedTotal = static_cast<uint64_t>(kNumWriters) * kEventsPerWriter;
    // totalWritten + contendedDrops == expectedTotal; overwritten = totalWritten - ringCap
    // so dropped = (totalWritten - count) + contendedDrops => count + dropped == expectedTotal!
    CHECK(finalHdr.count == TB376FC_PERF_TRACE_RING_CAPACITY);
    CHECK(finalHdr.totalWritten <= expectedTotal);
    CHECK(finalHdr.totalWritten > 0ULL);
    CHECK(static_cast<uint64_t>(finalHdr.count) + finalHdr.dropped == expectedTotal);

    // Verify every retained event has valid writer pid & consistent aux encoding
    uint32_t totalBytes = 0u;
    CHECK(tb376fc_perf_pull_prepare(0u, &totalBytes) == TB376FC_PERF_OK);
    std::vector<uint8_t> blob(totalBytes);
    uint32_t off = 0u;
    while (off < totalBytes) {
        const uint32_t got = tb376fc_perf_read_chunk(off, blob.data() + off, 3520u);
        CHECK(got > 0u);
        off += got;
    }
    for (uint32_t i = 0u; i < finalHdr.count; ++i) {
        Tb376fcPerfEvent ev = {};
        tb376fc_perf_decode_event(blob.data() + 64u + i * 32u, &ev);
        CHECK(ev.type >= 1u && ev.type <= TB376FC_PERF_EVT_MAX);
        CHECK(ev.pid >= 100u && ev.pid < 100u + kNumWriters);
        const uint32_t w = ev.pid - 100u;
        CHECK(ev.arg1 == w);
        CHECK(ev.aux == ((static_cast<uint64_t>(w) << 32u) | ev.arg0));
    }

    tb376fc_perf_host_shutdown();
    return true;
}

static bool testUsbWireHelpersAndZlpAvoidance() {
    // CMD_PERF_CTRL parser
    const uint8_t prf0[4] = { 'P', 'R', 'F', '0' };
    const uint8_t prfr[4] = { 'P', 'R', 'F', 'R' };
    const uint8_t prfe[4] = { 'P', 'R', 'F', 'E' };
    const uint8_t prfd[4] = { 'P', 'R', 'F', 'D' };
    const uint8_t prfl[4] = { 'P', 'R', 'F', 'L' };
    const uint8_t badc[4] = { 'P', 'R', 'F', 'X' };
    CHECK(tb376fc_perf_ctrl_parse_cmd(prf0, 4u) == TB376FC_PERF_CTRL_HEADER);
    CHECK(tb376fc_perf_ctrl_parse_cmd(prfr, 4u) == TB376FC_PERF_CTRL_RESET);
    CHECK(tb376fc_perf_ctrl_parse_cmd(prfe, 4u) == TB376FC_PERF_CTRL_ENABLE);
    CHECK(tb376fc_perf_ctrl_parse_cmd(prfd, 4u) == TB376FC_PERF_CTRL_DISABLE);
    CHECK(tb376fc_perf_ctrl_parse_cmd(prfl, 4u) == TB376FC_PERF_CTRL_ENABLE_LEAN);
    CHECK(tb376fc_perf_ctrl_parse_cmd(badc, 4u) == TB376FC_PERF_CTRL_INVALID);
    CHECK(tb376fc_perf_ctrl_parse_cmd(prf0, 3u) == TB376FC_PERF_CTRL_INVALID);
    CHECK(tb376fc_perf_ctrl_parse_cmd(nullptr, 4u) == TB376FC_PERF_CTRL_INVALID);

    // CMD_PERF_PULL parser (4B default offset 0 & 8B explicit offset)
    const uint8_t prfp4[4] = { 'P', 'R', 'F', 'P' };
    uint8_t prfp8[8] = { 'P', 'R', 'F', 'P', 0, 0, 0, 0 };
    tb376fc_perf_put_le32(prfp8 + 4u, 7040u);
    uint32_t startOff = 999u;
    CHECK(tb376fc_perf_pull_parse_req(prfp4, 4u, &startOff) == 1 && startOff == 0u);
    CHECK(tb376fc_perf_pull_parse_req(prfp8, 8u, &startOff) == 1 && startOff == 7040u);
    CHECK(tb376fc_perf_pull_parse_req(prfp8, 6u, &startOff) == 0);
    CHECK(tb376fc_perf_pull_parse_req(badc, 4u, &startOff) == 0);

    // Reply encoding
    uint8_t rep[8] = {};
    uint8_t isErr = 0u;
    tb376fc_perf_pull_encode_reply(1, 3264u, rep, &isErr);
    CHECK(isErr == 0u && std::memcmp(rep, "OKPP", 4u) == 0 && tb376fc_perf_get_le32(rep + 4u) == 3264u);
    tb376fc_perf_pull_encode_reply(0, 0u, rep, &isErr);
    CHECK(isErr == 1u && std::memcmp(rep, "NOPP", 4u) == 0);

    // Streaming chunker ZLP avoidance: craft totalBytes so (28 + 4 + rem) == 512 (i.e. rem == 480)
    // Header(64) + 13 events(416) = 480 bytes -> 28 + 4 + 480 = 512!
    tb376fc_perf_host_shutdown();
    CHECK(tb376fc_perf_set_enabled(1u) == TB376FC_PERF_OK);
    for (uint32_t i = 0u; i < 13u; ++i) {
        tb376fcPerfTraceRecordAt(100ULL + i, TB376FC_PERF_EVT_METAL_COMMIT, 1u, 0u, i, 0u, 0ULL);
    }
    uint32_t totalBytes = 0u;
    CHECK(tb376fc_perf_pull_prepare(0u, &totalBytes) == TB376FC_PERF_OK);
    CHECK(totalBytes == 480u);

    Tb376fcPerfPullCursor cur = {};
    tb376fc_perf_pull_begin(&cur, 0u, totalBytes);
    uint8_t chunkBuf[3544] = {};
    uint32_t payLen = 0u;
    uint8_t flags = 0u;
    uint8_t lastFlags = 0u;
    std::vector<uint8_t> assembled;
    int chunks = 0;
    while (tb376fc_perf_pull_next_chunk(&cur, tb376fc_perf_read_chunk, 28u, 3556u,
                                        chunkBuf, sizeof(chunkBuf), &payLen, &flags) != 0) {
        const uint32_t totalFrame = 28u + payLen;
        CHECK((totalFrame & 511u) != 0u);  // Strictly NEVER a 512B USB2 HS ZLP multiple!
        const uint32_t off = tb376fc_perf_get_le32(chunkBuf);
        CHECK(off == assembled.size());
        assembled.insert(assembled.end(), chunkBuf + 4u, chunkBuf + payLen);
        lastFlags = flags;
        ++chunks;
    }
    CHECK(chunks == 2);  // Split 479 + 1 to avoid 512B boundary!
    CHECK((lastFlags & TB376FC_USBDBG_PERF_PULL_FLAG_LAST) != 0u);
    CHECK(assembled.size() == totalBytes);

    tb376fc_perf_host_shutdown();
    return true;
}

static bool testLeanModeAndKmdStatusGen() {
    tb376fc_perf_host_shutdown();
    CHECK(tb376fcPerfTraceEnabled() == TB376FC_PERF_MODE_OFF);
    CHECK(tb376fcPerfTraceKmdStatus() == 0u);

    // FULL mode sets bit0 and non-zero capture generation
    CHECK(tb376fc_perf_set_enabled(TB376FC_PERF_MODE_FULL) == TB376FC_PERF_OK);
    CHECK(tb376fcPerfTraceEnabled() == TB376FC_PERF_MODE_FULL);
    const uint32_t stFull1 = tb376fcPerfTraceKmdStatus();
    CHECK((stFull1 & 1u) == 1u);
    const uint32_t gen1 = stFull1 >> 8u;
    CHECK(gen1 >= 1u);
    Tb376fcPerfHeader hdr = {};
    CHECK(tb376fc_perf_snapshot_header(&hdr) == TB376FC_PERF_OK);
    CHECK((hdr.flags & TB376FC_PERF_HDR_FLAG_ENABLED) != 0u);
    CHECK((hdr.flags & TB376FC_PERF_HDR_FLAG_LEAN) == 0u);

    // LEAN mode keeps ring enabled (mode==2), sets HDR_FLAG_LEAN, and clears KMD status to 0
    CHECK(tb376fc_perf_set_enabled(TB376FC_PERF_MODE_LEAN) == TB376FC_PERF_OK);
    CHECK(tb376fcPerfTraceEnabled() == TB376FC_PERF_MODE_LEAN);
    CHECK(tb376fcPerfTraceKmdStatus() == 0u);
    CHECK(tb376fc_perf_snapshot_header(&hdr) == TB376FC_PERF_OK);
    CHECK((hdr.flags & TB376FC_PERF_HDR_FLAG_ENABLED) != 0u);
    CHECK((hdr.flags & TB376FC_PERF_HDR_FLAG_LEAN) != 0u);

    // Disabling after LEAN (PRFD before PRFP pull) MUST preserve sticky HDR_FLAG_LEAN
    CHECK(tb376fc_perf_set_enabled(TB376FC_PERF_MODE_OFF) == TB376FC_PERF_OK);
    CHECK(tb376fc_perf_snapshot_header(&hdr) == TB376FC_PERF_OK);
    CHECK((hdr.flags & TB376FC_PERF_HDR_FLAG_ENABLED) == 0u);
    CHECK((hdr.flags & TB376FC_PERF_HDR_FLAG_LEAN) != 0u);

    // Reset + re-enable FULL advances capture generation so Turnip re-emits SHADER_META
    tb376fc_perf_reset();
    CHECK(tb376fc_perf_set_enabled(TB376FC_PERF_MODE_FULL) == TB376FC_PERF_OK);
    const uint32_t stFull2 = tb376fcPerfTraceKmdStatus();
    CHECK((stFull2 & 1u) == 1u);
    CHECK((stFull2 >> 8u) > gen1);

    // PRFL wire command parses cleanly to TB376FC_PERF_CTRL_ENABLE_LEAN
    static const uint8_t kPrfl[4] = { 'P', 'R', 'F', 'L' };
    CHECK(tb376fc_perf_ctrl_parse_cmd(kPrfl, sizeof(kPrfl)) == TB376FC_PERF_CTRL_ENABLE_LEAN);

    tb376fc_perf_host_shutdown();
    return true;
}

}  // namespace

int main() {
    struct TestCase {
        const char *name;
        bool (*fn)();
    };
    const TestCase cases[] = {
        { "abi_sizes_offsets_and_codec", testAbiSizesOffsetsAndCodec },
        { "integer_timestamp_math", testIntegerTimestampMath },
        { "disabled_zero_cost_path", testDisabledZeroCostPath },
        { "ring_wrap_and_unaligned_chunk_pull", testRingWrapAndUnalignedChunkPull },
        { "pinned_snapshot_consistency_while_live", testPinnedSnapshotConsistencyWhileLive },
        { "multithreaded_lock_free_stress", testMultithreadedLockFreeStress },
        { "usb_wire_helpers_and_zlp_avoidance", testUsbWireHelpersAndZlpAvoidance },
        { "lean_mode_and_kmd_status_gen", testLeanModeAndKmdStatusGen },
    };

    int passed = 0;
    const int total = static_cast<int>(sizeof(cases) / sizeof(cases[0]));
    for (int i = 0; i < total; ++i) {
        if (cases[i].fn()) {
            std::printf("PASS [%d/%d] %s\n", i + 1, total, cases[i].name);
            ++passed;
        } else {
            std::printf("FAIL [%d/%d] %s\n", i + 1, total, cases[i].name);
        }
    }
    std::printf("SUMMARY: %d/%d tests passed (%d failures)\n", passed, total, gFailures);
    return (passed == total && gFailures == 0) ? 0 : 1;
}
