// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan unit test for TB376FC userspace PRF1 perf-trace batching
// (Tb376fcMetalPerfTrace.h) and KMD 0x7104 ingestion/validation/sanitization
// (Tb376fcAdreno825Internal.h) end-to-end into the real PRF1 binary ring
// (drivers/common/Tb376fcPerfTrace.c).
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "Tb376fcPerfTrace.h"
#include "Tb376fcAdreno825Internal.h"
#include "Tb376fcMetalPerfTrace.h"

namespace {

struct MockKernelCtx {
    uint64_t nowTicks = 0ull;
    uint32_t nowCalls = 0u;
    std::vector<Tb376fcPerfEvent> emitted;
};

static uint64_t mockNow(void *ctx) {
    auto *m = static_cast<MockKernelCtx *>(ctx);
    ++m->nowCalls;
    return m->nowTicks;
}

static void mockEmit(
    void *ctx,
    uint64_t tsTicks,
    uint16_t type,
    uint32_t pid,
    uint16_t cpuFlags,
    uint32_t arg0,
    uint32_t arg1,
    uint64_t aux) {
    auto *m = static_cast<MockKernelCtx *>(ctx);
    Tb376fcPerfEvent ev{};
    ev.tsTicks = tsTicks;
    ev.pid = pid;
    ev.type = type;
    ev.cpuFlags = cpuFlags;
    ev.arg0 = arg0;
    ev.arg1 = arg1;
    ev.aux = aux;
    m->emitted.push_back(ev);
}

static void testAbiParity() {
    static_assert(sizeof(TbMetalPerfEvent) == TB376FC_PERF_TRACE_EVENT_BYTES, "metal wire size");
    static_assert(sizeof(Tb376fcA825PerfWireEvent) == TB376FC_PERF_TRACE_EVENT_BYTES, "kmd wire size");
    static_assert(sizeof(Tb376fcPerfEvent) == TB376FC_PERF_TRACE_EVENT_BYTES, "ring wire size");
    static_assert(offsetof(TbMetalPerfEvent, tsTicks)  == offsetof(Tb376fcPerfEvent, tsTicks), "tsTicks");
    static_assert(offsetof(TbMetalPerfEvent, pid)      == offsetof(Tb376fcPerfEvent, pid), "pid");
    static_assert(offsetof(TbMetalPerfEvent, type)     == offsetof(Tb376fcPerfEvent, type), "type");
    static_assert(offsetof(TbMetalPerfEvent, cpuFlags) == offsetof(Tb376fcPerfEvent, cpuFlags), "cpuFlags");
    static_assert(offsetof(TbMetalPerfEvent, arg0)     == offsetof(Tb376fcPerfEvent, arg0), "arg0");
    static_assert(offsetof(TbMetalPerfEvent, arg1)     == offsetof(Tb376fcPerfEvent, arg1), "arg1");
    static_assert(offsetof(TbMetalPerfEvent, aux)      == offsetof(Tb376fcPerfEvent, aux), "aux");
    static_assert(kTbMetalPerfMethodEmitBatch == kA825MethodPerfEmitBatch, "selector parity");
    static_assert(kA825MethodPerfEmitBatch == 0x7104u, "0x7104 selector");
    static_assert(kTbMetalPerfEvtCommit == TB376FC_PERF_EVT_METAL_COMMIT, "evt 3");
    static_assert(kTbMetalPerfEvtWusWait == TB376FC_PERF_EVT_METAL_WUS_WAIT, "evt 4");
    static_assert(kTbMetalPerfEvtM2vEncodeDone == TB376FC_PERF_EVT_M2V_ENCODE_DONE, "evt 5");
    static_assert(kTbMetalPerfEvtRenderPassStats == TB376FC_PERF_EVT_RENDER_PASS_STATS, "evt 15");
    static_assert(kTbMetalPerfRpFlagGmem == TB376FC_PERF_RP_FLAG_GMEM, "gmem flag");
    static_assert(kTbMetalPerfRpFlagSysmem == TB376FC_PERF_RP_FLAG_SYSMEM, "sysmem flag");
    static_assert(kTbMetalPerfRpFlagLoad == TB376FC_PERF_RP_FLAG_LOAD, "load flag");
    static_assert(kTbMetalPerfRpFlagStore == TB376FC_PERF_RP_FLAG_STORE, "store flag");
}

static void testQueryFlags() {
    const uint32_t baseNoPress = tb376fcA825BuildQueryFlags(false);
    const uint32_t basePress = tb376fcA825BuildQueryFlags(true);
    assert((baseNoPress & kA825AbiParamsPerfTrace) == 0u);
    assert((basePress & kA825AbiParamsPerfTrace) == 0u);
    assert(tb376fcA825BuildQueryFlagsEx(false, false) == baseNoPress);
    assert(tb376fcA825BuildQueryFlagsEx(false, true) == (baseNoPress | kA825AbiParamsPerfTrace));
    assert(tb376fcA825BuildQueryFlagsEx(true, true) == (basePress | kA825AbiParamsPerfTrace));
    assert((tb376fcA825BuildQueryFlagsEx(true, true) & kA825AbiParamsImportRwCoherent) == 0u);
}

static void testKmdProbeAndValidation() {
    MockKernelCtx ctx{};
    ctx.nowTicks = UINT64_C(500000000);

    // 1. Fast status probe (inSz == 0): disabled and enabled
    uint32_t outEnabled = 0xCAFEBABEu;
    auto r = tb376fcA825IngestPerfBatch(nullptr, 0u, &outEnabled, sizeof(outEnabled), 0u, 100u, mockNow, mockEmit, &ctx);
    assert(r.status == TB376FC_A825_OK && r.enabled == 0u && outEnabled == 0u);
    assert(ctx.nowCalls == 0u && ctx.emitted.empty());

    r = tb376fcA825IngestPerfBatch(nullptr, 0u, &outEnabled, sizeof(outEnabled), 1u, 100u, mockNow, mockEmit, &ctx);
    assert(r.status == TB376FC_A825_OK && r.enabled == 1u && outEnabled == 1u);
    assert(ctx.nowCalls == 0u && ctx.emitted.empty());

    // Short / null outBuf must not fault
    uint8_t tiny[3] = {0xAAu, 0xBBu, 0xCCu};
    r = tb376fcA825IngestPerfBatch(nullptr, 0u, tiny, sizeof(tiny), 1u, 100u, mockNow, mockEmit, &ctx);
    assert(r.status == TB376FC_A825_OK && tiny[0] == 0xAAu && tiny[1] == 0xBBu && tiny[2] == 0xCCu);
    r = tb376fcA825IngestPerfBatch(nullptr, 0u, nullptr, 0u, 1u, 100u, mockNow, mockEmit, &ctx);
    assert(r.status == TB376FC_A825_OK);

    // 2. Malformed framing: null inBuf, non-multiple of 32, oversized (> 16 * 32 = 512)
    TbMetalPerfEvent batch17[17]{};
    r = tb376fcA825IngestPerfBatch(nullptr, 32u, &outEnabled, sizeof(outEnabled), 1u, 100u, mockNow, mockEmit, &ctx);
    assert(r.status == TB376FC_A825_ERR_ARG);
    for (size_t badSz : {size_t{1u}, size_t{16u}, size_t{31u}, size_t{33u}, size_t{63u}, size_t{193u}, size_t{544u}}) {
        r = tb376fcA825IngestPerfBatch(batch17, badSz, &outEnabled, sizeof(outEnabled), 1u, 100u, mockNow, mockEmit, &ctx);
        assert(r.status == TB376FC_A825_ERR_ARG);
    }
    assert(ctx.nowCalls == 0u && ctx.emitted.empty());

    // 3. Disabled ingestion (dynamic PRFD): valid payload succeeds cleanly with outEnabled=0 and 0 emits
    TbMetalPerfEvent evValid = tbMetalPerfMakeCommitEvent(ctx.nowTicks, 1u, 42u, 2u);
    outEnabled = 1u;
    r = tb376fcA825IngestPerfBatch(&evValid, sizeof(evValid), &outEnabled, sizeof(outEnabled), 0u, 777u, mockNow, mockEmit, &ctx);
    assert(r.status == TB376FC_A825_OK && r.enabled == 0u && outEnabled == 0u && r.accepted == 0u);
    assert(ctx.nowCalls == 0u && ctx.emitted.empty());

    // 4. Exact 6-event (192 B, former Stage2ReportReq size) and max 16-event (512 B) batches succeed cleanly
    TbMetalPerfEvent batch16[16]{};
    for (uint32_t i = 0u; i < 16u; ++i) {
        batch16[i] = tbMetalPerfMakeCommitEvent(ctx.nowTicks - i * 24u, i + 1u, 100u + i, i);
    }
    r = tb376fcA825IngestPerfBatch(batch16, 6u * 32u, &outEnabled, sizeof(outEnabled), 1u, 555u, mockNow, mockEmit, &ctx);
    assert(r.status == TB376FC_A825_OK && r.accepted == 6u && r.rejected == 0u && outEnabled == 1u);
    assert(ctx.emitted.size() == 6u);
    ctx.emitted.clear();

    r = tb376fcA825IngestPerfBatch(batch16, 16u * 32u, &outEnabled, sizeof(outEnabled), 1u, 555u, mockNow, mockEmit, &ctx);
    assert(r.status == TB376FC_A825_OK && r.accepted == 16u && r.rejected == 0u && outEnabled == 1u);
    assert(ctx.emitted.size() == 16u);
}

static void testAllowlistPidFlagsAndTimestamps() {
    MockKernelCtx ctx{};
    ctx.nowTicks = UINT64_C(24000000) * UINT64_C(100); // 100s uptime

    // Exhaustive type allowlist check across 0..255
    for (uint16_t t = 0u; t <= 255u; ++t) {
        const bool expected = (t == 3u || t == 4u || t == 5u || t == 15u);
        assert(tb376fcA825PerfEventTypeAllowed(t) == expected);

        TbMetalPerfEvent ev{};
        ev.tsTicks = ctx.nowTicks;
        ev.pid = 0xDEADBEEFu; // spoofed userspace PID
        ev.type = t;
        ev.cpuFlags = static_cast<uint16_t>(kTbMetalPerfRpFlagGmem | 0x0035u); // tries to set IRQ_CTX + GPU_CLK + cpu=5
        ev.arg0 = 0x11223344u;
        ev.arg1 = 0x55667788u;
        ev.aux = UINT64_C(0x0102030405060708);

        ctx.emitted.clear();
        const auto r = tb376fcA825IngestPerfBatch(&ev, sizeof(ev), nullptr, 0u, 1u, 4242u, mockNow, mockEmit, &ctx);
        if (expected) {
            assert(r.status == TB376FC_A825_OK && r.accepted == 1u && r.rejected == 0u);
            assert(ctx.emitted.size() == 1u);
            assert(ctx.emitted[0].pid == 4242u); // kernel-authoritative PID stamped!
            assert(ctx.emitted[0].cpuFlags == static_cast<uint16_t>(kTbMetalPerfRpFlagGmem | 0x0005u)); // IRQ_CTX|GPU_CLK stripped
            assert(ctx.emitted[0].arg0 == 0x11223344u && ctx.emitted[0].arg1 == 0x55667788u);
            assert(ctx.emitted[0].aux == UINT64_C(0x0102030405060708));
        } else {
            assert(r.status == TB376FC_A825_ERR_ARG && r.accepted == 0u && r.rejected == 1u);
            assert(ctx.emitted.empty());
        }
    }

    // Mixed batch: disallowed records dropped, allowlisted records accepted
    TbMetalPerfEvent mixed[4]{};
    mixed[0] = tbMetalPerfMakeCommitEvent(ctx.nowTicks - 100u, 7u, 99u, 3u);
    mixed[1].tsTicks = ctx.nowTicks;
    mixed[1].type = TB376FC_PERF_EVT_TOUCH_REPORT; // disallowed
    mixed[2].tsTicks = ctx.nowTicks;
    mixed[2].type = TB376FC_PERF_EVT_SCENARIO_MARKER; // disallowed
    mixed[3] = tbMetalPerfMakeRenderPassEvent(ctx.nowTicks - 50u, kTbMetalPerfRpFlagGmem | kTbMetalPerfRpFlagStore,
                                              3504u, 2190u, 2u, 44u, 12u, 160u, 3200000ull);
    ctx.emitted.clear();
    const auto rm = tb376fcA825IngestPerfBatch(mixed, sizeof(mixed), nullptr, 0u, 1u, 9001u, mockNow, mockEmit, &ctx);
    assert(rm.status == TB376FC_A825_OK && rm.accepted == 2u && rm.rejected == 2u);
    assert(ctx.emitted.size() == 2u);
    assert(ctx.emitted[0].type == 3u && ctx.emitted[0].pid == 9001u);
    assert(ctx.emitted[1].type == 15u && ctx.emitted[1].pid == 9001u);

    // Timestamp skew sanitization boundaries (+-5s = +-120,000,000 ticks, zero, uint64 extremes)
    const uint64_t now = UINT64_C(24000000) * UINT64_C(20); // 480,000,000
    const uint64_t skew = kA825PerfMaxClockSkewTicks;       // 120,000,000
    assert(tb376fcA825SanitizePerfTimestamp(0ull, now) == now);
    assert(tb376fcA825SanitizePerfTimestamp(now, now) == now);
    assert(tb376fcA825SanitizePerfTimestamp(now - skew, now) == (now - skew));
    assert(tb376fcA825SanitizePerfTimestamp(now + skew, now) == (now + skew));
    assert(tb376fcA825SanitizePerfTimestamp(now - skew - 1ull, now) == now);
    assert(tb376fcA825SanitizePerfTimestamp(now + skew + 1ull, now) == now);
    assert(tb376fcA825SanitizePerfTimestamp(UINT64_MAX, 500ull) == 500ull);
    assert(tb376fcA825SanitizePerfTimestamp(1ull, UINT64_MAX - 10ull) == (UINT64_MAX - 10ull));
}

static void testPackingHelpers() {
    assert(tbMetalPerfTicks24mToUsClamped(0ull) == 0u);
    assert(tbMetalPerfTicks24mToUsClamped(24000ull) == 1000u);
    assert(tbMetalPerfTicks24mToUsClamped(UINT64_MAX) == UINT32_MAX);

    assert(tbMetalPerfPackCommitArg1(0x123u, true, true) == 0x123u);
    assert(tbMetalPerfPackCommitArg1(0u, false, false) == 0u);
    assert(tbMetalPerfPackCommitArg1(0u, true, false) == (kTbMetalPerfCommitFlagMarker | kTbMetalPerfCommitFlagPresent));
    assert(tbMetalPerfPackCommitArg1(0u, false, true) == (kTbMetalPerfCommitFlagMarker | kTbMetalPerfCommitFlagNative));
    assert(tbMetalPerfPackCommitArg1(0u, true, true) ==
           (kTbMetalPerfCommitFlagMarker | kTbMetalPerfCommitFlagPresent | kTbMetalPerfCommitFlagNative));

    assert(tbMetalPerfPackWusArg0(9u, 1u) == ((1u << 8u) | 9u));
    assert(tbMetalPerfPackWusArg0(kTbMetalPerfWusReasonRaw, 0u) == 0xFEu);

    assert(tbMetalPerfPackRpDims(3504u, 2190u) == tb376fc_perf_pack_rp_dims(3504u, 2190u));
    assert(tbMetalPerfPackRpDims(100000u, 99999u) == 0xFFFFFFFFu);
    assert(tbMetalPerfPackRpArg1(0x12345u, 44u) == ((44u << 16u) | 0x2345u));
    assert(tbMetalPerfPackRpAux(40u, 160u, 3200000ull) == tb376fc_perf_pack_rp_aux(40u, 160u, 3200000u));
    assert(tbMetalPerfPackRpAux(99999u, 88888u, UINT64_C(0x1FFFFFFFF)) == UINT64_MAX);
}

// End-to-end bridge connecting TbMetalPerfRuntime -> KMD 0x7104 ingestion -> real Tb376fcPerfTrace.c ring
static uint64_t gE2eNowTicks = UINT64_C(24000000) * UINT64_C(50);
static uint32_t gE2eEmitSyscalls = 0u;
static uint32_t gE2eProbeSyscalls = 0u;
static constexpr uint32_t kE2eClientPid = 31337u;

static uint64_t e2eNowHook(void *) { return gE2eNowTicks; }

static uint32_t e2eProbeBridge() {
    ++gE2eProbeSyscalls;
    uint32_t en = 0u;
    const auto r = tb376fcA825IngestPerfBatch(
        nullptr, 0u, &en, sizeof(en), tb376fcPerfTraceEnabled(), kE2eClientPid, e2eNowHook, nullptr, nullptr);
    return (r.status == TB376FC_A825_OK) ? en : 0u;
}

static int e2eEmitBridge(const void *events, uint32_t count) {
    ++gE2eEmitSyscalls;
    uint32_t stillEn = 0u;
    const auto r = tb376fcA825IngestPerfBatch(
        events,
        static_cast<size_t>(count) * kTbMetalPerfEventBytes,
        &stillEn,
        sizeof(stillEn),
        tb376fcPerfTraceEnabled(),
        kE2eClientPid,
        e2eNowHook,
        [](void *,
           uint64_t tsTicks,
           uint16_t type,
           uint32_t pid,
           uint16_t cpuFlags,
           uint32_t arg0,
           uint32_t arg1,
           uint64_t aux) {
            tb376fcPerfTraceRecordAt(tsTicks, type, pid, cpuFlags, arg0, arg1, aux);
        },
        nullptr);
    if (r.status != TB376FC_A825_OK) return -1;
    if (stillEn == 0u) return 0;
    return static_cast<int>(r.accepted);
}

static void testEndToEndZeroProdOverheadAndPrf1RingRoundtrip() {
    tb376fc_perf_set_timestamp_hook(e2eNowHook, nullptr);
    assert(tb376fc_perf_set_enabled(0u) == TB376FC_PERF_OK);
    tb376fc_perf_reset();

    // 1. Production mode (disabled): 1 probe at device open, 0 syscalls per frame!
    gE2eProbeSyscalls = 0u;
    gE2eEmitSyscalls = 0u;
    TbMetalPerfRuntime rt;
    rt.init(e2eProbeBridge, e2eEmitBridge);
    assert(gE2eProbeSyscalls == 1u);
    assert(!rt.isEnabled());

    TbMetalPerfBatch b;
    assert(b.push(tbMetalPerfMakeCommitEvent(gE2eNowTicks, 1u, 10u, 2u)));
    assert(b.flush(rt) == 0);
    assert(gE2eEmitSyscalls == 0u);

    // 2. Diagnostic mode (enabled): emit all 4 userspace event types in 1 single 0x7104 syscall!
    assert(tb376fc_perf_set_enabled(1u) == TB376FC_PERF_OK);
    tb376fc_perf_reset();
    gE2eProbeSyscalls = 0u;
    gE2eEmitSyscalls = 0u;
    rt.init(e2eProbeBridge, e2eEmitBridge);
    assert(gE2eProbeSyscalls == 1u);
    assert(rt.isEnabled());

    const uint64_t tCommit = gE2eNowTicks - 24000ull; // -1.0 ms
    const uint64_t tEncode = gE2eNowTicks - 12000ull; // -0.5 ms
    const uint64_t tWus    = gE2eNowTicks - 2400ull;  // -0.1 ms
    const uint64_t tRp     = gE2eNowTicks - 18000ull; // -0.75 ms

    assert(b.push(tbMetalPerfMakeCommitEvent(tCommit, 42u, 0x105u, 3u)));
    assert(b.push(tbMetalPerfMakeEncodeDoneEvent(tEncode, 42u, 14400ull))); // 0.6 ms = 600 us
    assert(b.push(tbMetalPerfMakeWusWaitEvent(tWus, 6u, 1u, 72000ull)));    // 3.0 ms = 3000 us
    assert(b.push(tbMetalPerfMakeRenderPassEvent(
        tRp,
        static_cast<uint16_t>(kTbMetalPerfRpFlagGmem | kTbMetalPerfRpFlagLoad | kTbMetalPerfRpFlagStore),
        3504u, 2190u, 1u, 44u, 40u, 160u, 3200000ull)));
    assert(b.count == 4u);
    assert(b.flush(rt) == 4);
    assert(b.count == 0u);
    assert(gE2eEmitSyscalls == 1u); // ALL 4 events in ONE syscall!

    // Read serialized PRF1 stream back from Tb376fcPerfTrace.c and verify every byte!
    uint32_t totalBytes = 0u;
    assert(tb376fc_perf_pull_prepare(0u, &totalBytes) == TB376FC_PERF_OK);
    assert(totalBytes == TB376FC_PERF_TRACE_HEADER_BYTES + 4u * TB376FC_PERF_TRACE_EVENT_BYTES);
    std::vector<uint8_t> blob(totalBytes);
    assert(tb376fc_perf_read_chunk(0u, blob.data(), totalBytes) == totalBytes);

    Tb376fcPerfHeader hdr{};
    assert(tb376fc_perf_decode_header(blob.data(), &hdr) == TB376FC_PERF_OK);
    assert(hdr.count == 4u && hdr.totalWritten == 4ull && hdr.dropped == 0ull);

    Tb376fcPerfEvent evs[4]{};
    for (uint32_t i = 0u; i < 4u; ++i) {
        tb376fc_perf_decode_event(
            blob.data() + TB376FC_PERF_TRACE_HEADER_BYTES + i * TB376FC_PERF_TRACE_EVENT_BYTES,
            &evs[i]);
        assert(evs[i].pid == kE2eClientPid);
    }
    // 0: METAL_COMMIT
    assert(evs[0].tsTicks == tCommit && evs[0].type == TB376FC_PERF_EVT_METAL_COMMIT &&
           evs[0].arg0 == 42u && evs[0].arg1 == 0x105u && evs[0].aux == 3ull);
    // 1: M2V_ENCODE_DONE
    assert(evs[1].tsTicks == tEncode && evs[1].type == TB376FC_PERF_EVT_M2V_ENCODE_DONE &&
           evs[1].arg0 == 42u && evs[1].arg1 == 600u && evs[1].aux == 14400ull);
    // 2: METAL_WUS_WAIT
    assert(evs[2].tsTicks == tWus && evs[2].type == TB376FC_PERF_EVT_METAL_WUS_WAIT &&
           evs[2].arg0 == ((1u << 8u) | 6u) && evs[2].arg1 == 3000u && evs[2].aux == 72000ull);
    // 3: RENDER_PASS_STATS
    assert(evs[3].tsTicks == tRp && evs[3].type == TB376FC_PERF_EVT_RENDER_PASS_STATS &&
           evs[3].cpuFlags == (TB376FC_PERF_RP_FLAG_GMEM | TB376FC_PERF_RP_FLAG_LOAD | TB376FC_PERF_RP_FLAG_STORE) &&
           evs[3].arg0 == tb376fc_perf_pack_rp_dims(3504u, 2190u) &&
           evs[3].arg1 == ((44u << 16u) | 1u) &&
           evs[3].aux == tb376fc_perf_pack_rp_aux(40u, 160u, 3200000u));

    // 3. Batch chunking when > 16 events passed to flushBatch (20 events -> 2 syscalls: 16 + 4)
    TbMetalPerfEvent big[20]{};
    for (uint32_t i = 0u; i < 20u; ++i) {
        big[i] = tbMetalPerfMakeCommitEvent(gE2eNowTicks, 100u + i, 0u, 1u);
    }
    gE2eEmitSyscalls = 0u;
    assert(rt.flushBatch(big, 20u) == 20);
    assert(gE2eEmitSyscalls == 2u);

    // 4. Batch capacity cap at 16
    TbMetalPerfBatch full;
    for (uint32_t i = 0u; i < 16u; ++i) {
        assert(full.push(big[i]));
    }
    assert(!full.push(big[16]));
    assert(full.flush(rt) == 16);

    // 5. Transient PRFD pause followed by PRFE resume: long-lived daemons drop cleanly while
    // paused without permanently latching off, then resume writing on PRFE.
    assert(tb376fc_perf_set_enabled(0u) == TB376FC_PERF_OK);
    tb376fc_perf_reset();
    gE2eEmitSyscalls = 0u;
    assert(b.push(tbMetalPerfMakeCommitEvent(gE2eNowTicks, 999u, 0u, 1u)));
    assert(b.flush(rt) == 0);
    assert(gE2eEmitSyscalls == 1u);
    assert(rt.isEnabled());

    Tb376fcPerfHeader pausedHdr{};
    assert(tb376fc_perf_snapshot_header(&pausedHdr) == TB376FC_PERF_OK);
    assert(pausedHdr.count == 0u);

    assert(tb376fc_perf_set_enabled(1u) == TB376FC_PERF_OK);
    assert(b.push(tbMetalPerfMakeCommitEvent(gE2eNowTicks + 24u, 1000u, 0u, 1u)));
    assert(b.flush(rt) == 1);
    assert(gE2eEmitSyscalls == 2u);
    Tb376fcPerfHeader resumedHdr{};
    assert(tb376fc_perf_snapshot_header(&resumedHdr) == TB376FC_PERF_OK);
    assert(resumedHdr.count == 1u);

    tb376fc_perf_host_shutdown();
}

} // namespace

int main() {
    testAbiParity();
    testQueryFlags();
    testKmdProbeAndValidation();
    testAllowlistPidFlagsAndTimestamps();
    testPackingHelpers();
    testEndToEndZeroProdOverheadAndPrf1RingRoundtrip();
    std::printf("test_metal_perf_trace: PASS (6 suites, 0x7104 + PRF1 ring end-to-end verified)\n");
    return 0;
}
