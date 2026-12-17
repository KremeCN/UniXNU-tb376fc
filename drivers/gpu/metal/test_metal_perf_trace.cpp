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
#include <string>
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
    static_assert(kTbMetalPerfEvtMetalCpuDetail == TB376FC_PERF_EVT_METAL_CPU_DETAIL, "evt 17");
    static_assert(kTbMetalPerfEvtRenderPassGpu == TB376FC_PERF_EVT_RENDER_PASS_GPU_SPAN, "evt 18");
    static_assert(kTbMetalPerfEvtCbFenceBind == TB376FC_PERF_EVT_METAL_CB_FENCE_BIND, "evt 20");
    static_assert(kTbMetalPerfEvtShaderMeta == TB376FC_PERF_EVT_SHADER_META, "evt 21");
    static_assert(kA825PerfEvtMetalCpuDetail == TB376FC_PERF_EVT_METAL_CPU_DETAIL, "kmd evt 17");
    static_assert(kA825PerfEvtRenderPassGpuSpan == TB376FC_PERF_EVT_RENDER_PASS_GPU_SPAN, "kmd evt 18");
    static_assert(kA825PerfEvtThermalSample == TB376FC_PERF_EVT_THERMAL_SAMPLE, "kmd evt 19");
    static_assert(kA825PerfEvtMetalCbFenceBind == TB376FC_PERF_EVT_METAL_CB_FENCE_BIND, "kmd evt 20");
    static_assert(kA825PerfEvtShaderMeta == TB376FC_PERF_EVT_SHADER_META, "kmd evt 21");
    static_assert(kTbMetalPerfRpFlagGmem == TB376FC_PERF_RP_FLAG_GMEM, "gmem flag");
    static_assert(kTbMetalPerfRpFlagSysmem == TB376FC_PERF_RP_FLAG_SYSMEM, "sysmem flag");
    static_assert(kTbMetalPerfRpFlagLoad == TB376FC_PERF_RP_FLAG_LOAD, "load flag");
    static_assert(kTbMetalPerfRpFlagStore == TB376FC_PERF_RP_FLAG_STORE, "store flag");
    static_assert(kTbMetalPerfM2vFlagSplitV2 == TB376FC_PERF_M2V_FLAG_SPLIT_V2, "split v2 flag");
    static_assert(kTbMetalPerfM2vFlagCompositor == TB376FC_PERF_M2V_FLAG_COMPOSITOR, "compositor flag");
    static_assert(kTbMetalPerfM2vFlagAsyncEnc == TB376FC_PERF_M2V_FLAG_ASYNC_ENC, "async enc flag");
    static_assert(kTbMetalPerfM2vFlagTrueThreadCpu == TB376FC_PERF_M2V_FLAG_TRUE_THREAD_CPU, "true thread cpu flag");
    static_assert(kTbMetalPerfM2vFlagWallDetail == TB376FC_PERF_M2V_FLAG_WALL_DETAIL, "wall detail flag");
    static_assert(kTbMetalPerfBindFlagCoalesced == TB376FC_PERF_BIND_FLAG_COALESCED, "coalesced bind flag");
    static_assert(kTbMetalPerfShaderFlagGmem == TB376FC_PERF_SHADER_FLAG_GMEM, "shader gmem flag");
    static_assert(kTbMetalPerfShaderFlagHasDepth == TB376FC_PERF_SHADER_FLAG_HAS_DEPTH, "shader depth flag");
    static_assert(kTbMetalPerfShaderFlagBlendEn == TB376FC_PERF_SHADER_FLAG_BLEND_EN, "shader blend flag");
    static_assert(kTbMetalPerfShaderFlagHasSpills == TB376FC_PERF_SHADER_FLAG_HAS_SPILLS, "shader spills flag");
    static_assert(kTbMetalPerfShaderFlagLoadOpLoad == TB376FC_PERF_SHADER_FLAG_LOAD_OP_LOAD, "shader load flag");
    static_assert(kTbMetalPerfShaderFlagStoreOpStore == TB376FC_PERF_SHADER_FLAG_STORE_OP_STORE, "shader store flag");
    static_assert(kTbMetalPerfShaderFlagIsCompute == TB376FC_PERF_SHADER_FLAG_IS_COMPUTE, "shader compute flag");
    static_assert(kTbMetalPerfShaderFlagUbwcColor == TB376FC_PERF_SHADER_FLAG_UBWC_COLOR, "shader ubwc flag");
    static_assert(kTbMetalPerfShaderFlagStaticV2 == TB376FC_PERF_SHADER_FLAG_STATIC_V2, "shader static v2 flag");
    static_assert(kTbMetalPerfRpFlagUbwcColor == TB376FC_PERF_RP_FLAG_UBWC_COLOR, "rp ubwc v2 flag");
    static_assert(kTbMetalPerfRpFlagBlendEn == TB376FC_PERF_RP_FLAG_BLEND_EN, "rp blend v2 flag");
    static_assert(kTbMetalPerfRpFlagHasDepth == TB376FC_PERF_RP_FLAG_HAS_DEPTH, "rp depth v2 flag");
    static_assert(kTbMetalPerfRpFlagPassFlagsV2 == TB376FC_PERF_RP_FLAG_PASS_FLAGS_V2, "rp pass flags v2");
    static_assert(kTbMetalPerfFlagLean == TB376FC_PERF_HDR_FLAG_LEAN, "lean flag parity");
    static_assert(kTbMetalPerfFlagLean == TB376FC_PERF_FLAG_LEAN, "lean alias parity");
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

    // Exhaustive type allowlist check across 0..255 (3, 4, 5, 15, 17, 18, 20, 21 allowed; 19 & 22+ kernel-only rejected)
    for (uint16_t t = 0u; t <= 255u; ++t) {
        const bool expected = (t == 3u || t == 4u || t == 5u || t == 15u || t == 17u ||
                               t == 18u || t == 20u || t == 21u);
        assert(tb376fcA825PerfEventTypeAllowed(t) == expected);

        TbMetalPerfEvent ev{};
        ev.tsTicks = ctx.nowTicks;
        ev.pid = 0xDEADBEEFu; // spoofed userspace PID
        ev.type = t;
        ev.cpuFlags = static_cast<uint16_t>(
            0xFF00u | 0x0035u); // sets all sub-flags [15:8] + IRQ_CTX (0x10) + GPU_CLK (0x20) + cpu=5
        ev.arg0 = 0x11223344u;
        ev.arg1 = 0x55667788u;
        ev.aux = UINT64_C(0x0102030405060708);

        ctx.emitted.clear();
        const auto r = tb376fcA825IngestPerfBatch(&ev, sizeof(ev), nullptr, 0u, 1u, 4242u, mockNow, mockEmit, &ctx);
        if (expected) {
            assert(r.status == TB376FC_A825_OK && r.accepted == 1u && r.rejected == 0u);
            assert(ctx.emitted.size() == 1u);
            assert(ctx.emitted[0].pid == 4242u); // kernel-authoritative PID stamped!
            // IRQ_CTX (0x10) is always stripped; GPU_CLK (0x20) is preserved ONLY for type 18 (RENDER_PASS_GPU_SPAN).
            // All sub-flags [15:8] (including TRUE_THREAD_CPU, WALL_DETAIL, COALESCED, UBWC_COLOR) are preserved.
            const uint16_t expFlags = (t == TB376FC_PERF_EVT_RENDER_PASS_GPU_SPAN)
                ? static_cast<uint16_t>(0xFF00u | TB376FC_PERF_FLAG_GPU_CLK | 0x0005u)
                : static_cast<uint16_t>(0xFF00u | 0x0005u);
            assert(ctx.emitted[0].cpuFlags == expFlags);
            assert(ctx.emitted[0].arg0 == 0x11223344u && ctx.emitted[0].arg1 == 0x55667788u);
            assert(ctx.emitted[0].aux == UINT64_C(0x0102030405060708));
        } else {
            assert(r.status == TB376FC_A825_ERR_ARG && r.accepted == 0u && r.rejected == 1u);
            assert(ctx.emitted.empty());
        }
    }
    assert(!tb376fcA825PerfEventTypeAllowed(TB376FC_PERF_EVT_THERMAL_SAMPLE));
    assert(tb376fcA825PerfEventTypeAllowed(TB376FC_PERF_EVT_METAL_CB_FENCE_BIND));
    assert(tb376fcA825PerfEventTypeAllowed(TB376FC_PERF_EVT_SHADER_META));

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
    assert(tbMetalPerfNsToUsClamped(0ull) == 0u);
    assert(tbMetalPerfNsToUsClamped(1234567ull) == 1234u);
    assert(tbMetalPerfNsToUsClamped(UINT64_MAX) == UINT32_MAX);

    assert(tbMetalPerfCbId(0ull) == 0u);
    assert(tbMetalPerfCbId(1ull) == 1u);
    assert(tbMetalPerfCbId(42ull) == 42u);
    assert(tbMetalPerfCbId(UINT64_C(0x100000000)) == 1u); // wrap-around never produces 0
    assert(tbMetalPerfCbId(UINT64_C(0x100000007)) == 7u);

    assert(tbMetalPerfPackM2vFlags(false, false, false) == 0u);
    assert(tbMetalPerfPackM2vFlags(true, false, false) == 0x0100u);
    assert(tbMetalPerfPackM2vFlags(true, true, false) == 0x0300u);
    assert(tbMetalPerfPackM2vFlags(true, true, true) == 0x0700u);
    assert(tbMetalPerfPackM2vFlags(false, true, true) == 0x0600u);
    assert(tbMetalPerfPackM2vFlags(true, true, true, true, false) == 0x0F00u);
    assert(tbMetalPerfPackM2vFlags(true, true, true, true, true) == 0x1F00u);

    const TbMetalPerfEvent bind1 = tbMetalPerfMakeCbFenceBindEvent(1000ull, 77u, 9001u, 2u, 0u, 1u);
    assert(bind1.type == kTbMetalPerfEvtCbFenceBind && bind1.cpuFlags == 0u);
    assert(bind1.arg0 == 77u && bind1.arg1 == 9001u);
    assert(bind1.aux == tb376fc_perf_pack_cb_fence_bind_aux(2u, 0u, 1u));
    const TbMetalPerfEvent bindCoal = tbMetalPerfMakeCbFenceBindEvent(1001ull, 78u, 9002u, 4u, 1u, 2u);
    assert(bindCoal.type == kTbMetalPerfEvtCbFenceBind && bindCoal.cpuFlags == kTbMetalPerfBindFlagCoalesced);
    assert(bindCoal.aux == tb376fc_perf_pack_cb_fence_bind_aux(4u, 1u, 2u));

    assert(tbMetalPerfPackCommitArg1(0x123u, true, true) == 0x123u);
    assert(tbMetalPerfPackCommitArg1(0u, false, false) == 0u);
    assert(tbMetalPerfPackCommitArg1(0u, true, false) == (kTbMetalPerfCommitFlagMarker | kTbMetalPerfCommitFlagPresent));
    assert(tbMetalPerfPackCommitArg1(0u, false, true) == (kTbMetalPerfCommitFlagMarker | kTbMetalPerfCommitFlagNative));
    assert(tbMetalPerfPackCommitArg1(0u, true, true) ==
           (kTbMetalPerfCommitFlagMarker | kTbMetalPerfCommitFlagPresent | kTbMetalPerfCommitFlagNative));

    assert(tbMetalPerfPackWusArg0(9u, 1u) == ((1u << 8u) | 9u));
    assert(tbMetalPerfPackWusArg0(kTbMetalPerfWusReasonRaw, 0u) == 0xFEu);
    assert(tbMetalPerfPackWusArg0(9u, 2u, 0x12345u) == ((0x2345u << 16u) | (2u << 8u) | 9u));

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

    // 5. Transient PRFD / PRFL Lean pause followed by PRFE resume: long-lived daemons
    // immediately transition to PAUSED_REPROBE (skipping thread_info & per-CB 0x7104 traps!),
    // then resume capturing cleanly once a heartbeat probe observes PRFE active.
    assert(tb376fc_perf_set_enabled(0u) == TB376FC_PERF_OK);
    tb376fc_perf_reset();
    gE2eEmitSyscalls = 0u;
    gE2eProbeSyscalls = 0u;
    assert(b.push(tbMetalPerfMakeCommitEvent(gE2eNowTicks, 999u, 0u, 1u)));
    assert(b.flush(rt, gE2eNowTicks) == 0);
    assert(gE2eEmitSyscalls == 1u);
    assert(!rt.isEnabled());
    assert(rt.isPaused());

    // Subsequent commits within 250 ms skip ALL traps (0 emits, 0 probes!)
    assert(b.push(tbMetalPerfMakeCommitEvent(gE2eNowTicks + 24000ull, 9991u, 0u, 1u)));
    assert(b.flush(rt, gE2eNowTicks + 24000ull) == 0);
    assert(gE2eEmitSyscalls == 1u);
    assert(!rt.maybeReprobe(gE2eNowTicks + 24000ull));
    assert(gE2eProbeSyscalls == 0u);

    Tb376fcPerfHeader pausedHdr{};
    assert(tb376fc_perf_snapshot_header(&pausedHdr) == TB376FC_PERF_OK);
    assert(pausedHdr.count == 0u);

    // Re-enable via PRFE -> once >=250ms heartbeat elapses, maybeReprobe resumes FULL capture!
    assert(tb376fc_perf_set_enabled(1u) == TB376FC_PERF_OK);
    const uint64_t tResume = gE2eNowTicks + kTbMetalPerfReprobeIntervalTicks;
    assert(rt.maybeReprobe(tResume));
    assert(rt.isEnabled() && !rt.isPaused());
    assert(gE2eProbeSyscalls == 1u);
    assert(b.push(tbMetalPerfMakeCommitEvent(tResume + 24u, 1000u, 0u, 1u)));
    assert(b.flush(rt, tResume + 24u) == 1);
    assert(gE2eEmitSyscalls == 2u);
    Tb376fcPerfHeader resumedHdr{};
    assert(tb376fc_perf_snapshot_header(&resumedHdr) == TB376FC_PERF_OK);
    assert(resumedHdr.count == 1u);

    tb376fc_perf_host_shutdown();
}

static TbMetalPerfClockSample gMockCallerSample{};
static uint32_t gMockTlsCb = 0u;
static uint32_t gMockTlsSetCalls = 0u;

static TbMetalPerfClockSample mockCallerSample() { return gMockCallerSample; }

static uint32_t mockSetTlsCb(uint32_t cbId) {
    ++gMockTlsSetCalls;
    const uint32_t prev = gMockTlsCb;
    gMockTlsCb = cbId;
    return prev;
}

static void testTlsCbScopeNestingAndZeroOverhead() {
    gMockTlsCb = 0u;
    gMockTlsSetCalls = 0u;

    // 1. Production mode (disabled): single relaxed load, ZERO TLS calls!
    TbMetalPerfRuntime rt;
    rt.init([]() -> uint32_t { return 0u; }, e2eEmitBridge, mockSetTlsCb);
    assert(!rt.isEnabled());
    {
        TbMetalPerfTlsCbScope s(rt, 42u);
        assert(gMockTlsCb == 0u && gMockTlsSetCalls == 0u);
    }
    assert(gMockTlsCb == 0u && gMockTlsSetCalls == 0u);

    // 2. Enabled runtime with missing symbol (older Turnip): safe no-op.
    rt.init([]() -> uint32_t { return 1u; }, e2eEmitBridge, nullptr);
    assert(rt.isEnabled());
    {
        TbMetalPerfTlsCbScope s(rt, 42u);
        assert(gMockTlsCb == 0u && gMockTlsSetCalls == 0u);
    }

    // 3. Enabled runtime with TLS symbol: nested scopes save & restore cleanly, cbId=0 ignored.
    rt.init([]() -> uint32_t { return 1u; }, e2eEmitBridge, mockSetTlsCb);
    assert(rt.isEnabled());
    {
        TbMetalPerfTlsCbScope outer(rt, 101u);
        assert(gMockTlsCb == 101u);
        {
            TbMetalPerfTlsCbScope zeroNoOp(rt, 0u);
            assert(gMockTlsCb == 101u); // cbId=0 never clobbers outer CB ID
        }
        assert(gMockTlsCb == 101u);
        {
            TbMetalPerfTlsCbScope inner(rt, 202u);
            assert(gMockTlsCb == 202u);
            {
                TbMetalPerfTlsCbScope deepest(rt, 303u);
                assert(gMockTlsCb == 303u);
            }
            assert(gMockTlsCb == 202u);
        }
        assert(gMockTlsCb == 101u);
    }
    assert(gMockTlsCb == 0u);
    assert(gMockTlsSetCalls == 6u); // 3 enters + 3 exits (zeroNoOp did 0 calls)
}

static void testSplitCpuTimingAndFenceCorrelation() {
    tb376fc_perf_set_timestamp_hook(e2eNowHook, nullptr);
    assert(tb376fc_perf_set_enabled(1u) == TB376FC_PERF_OK);
    tb376fc_perf_reset();

    TbMetalPerfRuntime rt;
    rt.init(e2eProbeBridge, e2eEmitBridge, mockSetTlsCb);
    assert(rt.isEnabled());

    // 1. Inline app CB with large idle gaps AND caller preemption (wall > cpu during active encoding):
    //    callerCpuUs tracks true kernel CPU; callerWallActiveUs tracks CLOCK_UPTIME_RAW active time;
    //    callerPreemptOrWaitUs isolates preemption/lock wait inside active encoding!
    gMockCallerSample = {1000000ull, 50000000ull, true};
    TbMetalPerfCbTiming appCb{};
    const uint64_t tInit = gE2eNowTicks - (UINT64_C(186000) * 24ull);
    appCb.onInit(tInit);

    // 175 ms idle gap + non-Metal caller work -> NOT counted in active CPU or active wall!
    gMockCallerSample.threadCpuNs += 5000000ull;
    gMockCallerSample.wallNs += 175000000ull;

    // Refused encoder creation (early return without commitEncoder): 10 us CPU, 15 us wall
    {
        TbMetalPerfMakeEncoderScope refusedScope(rt, &appCb, mockCallerSample);
        gMockCallerSample.threadCpuNs += 10000ull;
        gMockCallerSample.wallNs += 15000ull;
    }
    assert(!appCb.encActive && appCb.activeEncCpuNs == 10000ull && appCb.activeEncWallNs == 15000ull);

    // Valid render encoder: 200 us true thread CPU, 1400 us active wall (1200 us preempted/waiting!)
    {
        TbMetalPerfMakeEncoderScope encScope(rt, &appCb, mockCallerSample);
        gMockCallerSample.threadCpuNs += 40000ull;
        gMockCallerSample.wallNs += 50000ull;
        encScope.commitEncoder();
    }
    assert(appCb.encActive);
    gMockCallerSample.threadCpuNs += 150000ull;
    gMockCallerSample.wallNs += 1340000ull;
    {
        TbMetalPerfEndEncoderScope endScope(&appCb, mockCallerSample);
        gMockCallerSample.threadCpuNs += 10000ull;
        gMockCallerSample.wallNs += 10000ull;
    }
    assert(!appCb.encActive && appCb.activeEncCpuNs == 210000ull && appCb.activeEncWallNs == 1415000ull);

    // 10 ms idle gap between endEncoding and commit -> NOT counted!
    gMockCallerSample.threadCpuNs += 3000000ull;
    gMockCallerSample.wallNs += 10000000ull;

    const uint64_t tAppCommit = gE2eNowTicks - (UINT64_C(420) * 24ull);
    appCb.onCommitEnter(tAppCommit, gMockCallerSample, 0x777u);
    gMockCallerSample.threadCpuNs += 20000ull;
    gMockCallerSample.wallNs += 25000ull;
    const uint64_t tAppEnq = tAppCommit + (UINT64_C(25) * 24ull);
    appCb.onBeforeSubmitEnqueue(tAppEnq, gMockCallerSample);
    const uint64_t tAppSubEnter = tAppEnq; // inline: 0 us queue wait
    const uint64_t tAppDone = tAppCommit + (UINT64_C(420) * 24ull);
    const TbMetalPerfClockSample inlineT0 = {2000000ull, 300000000ull, true};
    const TbMetalPerfClockSample inlineT1 = {2300000ull, 300395000ull, true}; // 300 us CPU, 395 us wall
    const TbMetalPerfEncDelta inlineDelta = tbMetalPerfDiffSamples(inlineT0, inlineT1);
    const TbMetalPerfSplitTiming appSplit = appCb.finalize(
        tAppSubEnter, tAppDone, inlineDelta.cpuNs, inlineDelta.wallNs, inlineDelta.isTrueThreadCpu);

    assert(appSplit.commitTs == tAppCommit);
    assert(appSplit.callerCpuUs == 230u);              // 10 + 200 + 20 us true thread CPU
    assert(appSplit.callerWallActiveUs == 1440u);      // 15 + 1400 + 25 us active wall
    assert(appSplit.callerPreemptOrWaitUs == 1210u);   // 1440 - 230 us preempt/wait isolated!
    assert(appSplit.encodeThreadCpuUs == 300u);        // inline submit true CPU
    assert(appSplit.encodeThreadWallActiveUs == 395u); // inline submit active wall
    assert(appSplit.encodeQueueWaitUs == 0u);          // inline path
    assert(appSplit.commitWallUs == 420u);             // commit entry -> submit return
    assert(appSplit.cbLifetimeUs == 186000u);          // full init -> submit return isolated!
    assert(appSplit.isTrueThreadCpu);

    // 2. Quantization clamp safety: if kernel CPU rounding exceeds wall by 1 us, preempt clamps to 0 (no underflow!).
    TbMetalPerfCbTiming jitterCb{};
    jitterCb.onInit(gE2eNowTicks - 2400ull);
    jitterCb.onEncoderBegin({100000ull, 100000ull, true});
    jitterCb.onEncoderEnd({111000ull, 110000ull, true}); // 11 us CPU vs 10 us wall
    const TbMetalPerfSplitTiming jitterSplit = jitterCb.finalize(gE2eNowTicks, gE2eNowTicks, 5000ull, 5000ull, true);
    assert(jitterSplit.callerCpuUs == 11u && jitterSplit.callerWallActiveUs == 10u);
    assert(jitterSplit.callerPreemptOrWaitUs == 0u && jitterSplit.isTrueThreadCpu);

    // 3. Mach thread_info failure fallback: clears isTrueThreadCpu so TRUE_THREAD_CPU bit is NOT emitted.
    TbMetalPerfCbTiming fbCb{};
    fbCb.onInit(gE2eNowTicks - 2400ull);
    fbCb.onEncoderBegin({50000ull, 50000ull, false});
    fbCb.onEncoderEnd({90000ull, 90000ull, false});
    const TbMetalPerfSplitTiming fbSplit = fbCb.finalize(gE2eNowTicks, gE2eNowTicks, 20000ull, 20000ull, true);
    assert(fbSplit.callerCpuUs == 40u && fbSplit.callerWallActiveUs == 40u && fbSplit.callerPreemptOrWaitUs == 0u);
    assert(!fbSplit.isTrueThreadCpu);

    // 4. Compositor async EncodeThread CB across multi-batch burst with preemption + single 128B 0x7104 batch!
    const uint32_t cbId = tbMetalPerfCbId(88ull);
    TbMetalPerfEncThreadAcc encAcc{};
    TbMetalPerfClockSample encClk = {5000000ull, 90000000ull, true, 777ull};
    // Batch 1 (Pass 1): 400 us EncodeThread CPU, 650 us wall (250 us preempt/mutex wait)
    encAcc.onBatchBegin(encClk);
    encAcc.switchOwner(cbId, encClk);
    encClk.threadCpuNs += 400000ull;
    encClk.wallNs += 650000ull;
    encAcc.onBatchEnd(encClk);
    // Idle sleep between batches -> not counted in either CPU or wall
    encClk.threadCpuNs += 50000ull;
    encClk.wallNs += 2000000ull;
    // Batch 2 (Pass 2 + submit): 800 us EncodeThread CPU, 1350 us wall
    encAcc.onBatchBegin(encClk);
    encAcc.switchOwner(cbId, encClk);
    encClk.threadCpuNs += 800000ull;
    encClk.wallNs += 1350000ull;
    const TbMetalPerfEncDelta compEncDelta = encAcc.consumeForSubmit(cbId, encClk);
    assert(compEncDelta.cpuNs == 1200000ull);  // 400 + 800 = 1200 us true thread CPU!
    assert(compEncDelta.wallNs == 2000000ull); // 650 + 1350 = 2000 us active wall!
    assert(compEncDelta.isTrueThreadCpu);
    assert(encAcc.trackedCbCount() == 0u);
    assert(encAcc.unassignedCpuNs == 0ull);

    TbMetalPerfCbTiming compCb{};
    const uint64_t tCompInit = gE2eNowTicks - (UINT64_C(5000) * 24ull);
    const uint64_t tCompCommit = gE2eNowTicks - (UINT64_C(1170) * 24ull);
    const uint64_t tCompEnq = tCompCommit + (UINT64_C(20) * 24ull);
    const uint64_t tCompSubEnter = tCompEnq + (UINT64_C(800) * 24ull); // 800 us EncodeThread queue wait
    const uint64_t tCompDone = gE2eNowTicks;
    compCb.onInit(tCompInit);
    compCb.onEncoderBegin({100000ull, 1000000ull, true});
    compCb.onEncoderEnd({680000ull, 2500000ull, true}); // 580 us CPU, 1500 us wall
    compCb.onCommitEnter(tCompCommit, {900000ull, 4000000ull, true}, 0x901u);
    compCb.onBeforeSubmitEnqueue(tCompEnq, {920000ull, 4020000ull, true}); // +20 us -> 600 us CPU, 1520 us wall

    const TbMetalPerfSplitTiming compSplit = compCb.finalize(
        tCompSubEnter, tCompDone, compEncDelta.cpuNs, compEncDelta.wallNs, compEncDelta.isTrueThreadCpu);
    assert(compSplit.callerCpuUs == 600u);
    assert(compSplit.callerWallActiveUs == 1520u);
    assert(compSplit.callerPreemptOrWaitUs == 920u);
    assert(compSplit.encodeThreadCpuUs == 1200u);
    assert(compSplit.encodeThreadWallActiveUs == 2000u);
    assert(compSplit.encodeQueueWaitUs == 800u);
    assert(compSplit.commitWallUs == 1170u);
    assert(compSplit.cbLifetimeUs == 5000u);
    assert(compSplit.isTrueThreadCpu);

    // Emit all 4 Metal CB records in ONE single 128 B 0x7104 syscall (kmdFenceId == 0u; Turnip binds fence via EVT 20!)
    gE2eEmitSyscalls = 0u;
    TbMetalPerfBatch batch;
    const uint16_t commitFlags = tbMetalPerfPackM2vFlags(false, true, true);
    assert(batch.push(tbMetalPerfMakeCommitEvent(compSplit.commitTs, cbId, compCb.surfaceArg, 3u, 0u, commitFlags)));
    assert(batch.push(tbMetalPerfMakeEncodeDoneSplitEvent(
        tCompDone, cbId, 0u, compSplit.encodeThreadCpuUs, compSplit.callerCpuUs, true, true, compSplit.isTrueThreadCpu)));
    assert(batch.push(tbMetalPerfMakeCpuDetailEvent(
        tCompDone, cbId, compSplit.cbLifetimeUs, compSplit.encodeQueueWaitUs, compSplit.commitWallUs, true, true, compSplit.isTrueThreadCpu)));
    assert(batch.push(tbMetalPerfMakeWallDetailEvent(
        tCompDone, cbId, compSplit.callerWallActiveUs, compSplit.encodeThreadWallActiveUs, compSplit.callerPreemptOrWaitUs, true, true, compSplit.isTrueThreadCpu)));
    assert(batch.flush(rt) == 4);
    assert(gE2eEmitSyscalls == 1u); // ALL 4 events (128 B) in ONE 0x7104 syscall!

    // Also emit companion Turnip EVT_METAL_CB_FENCE_BIND (20) + EVT_SHADER_META (21) through 0x7104!
    TbMetalPerfBatch turnipBatch;
    assert(turnipBatch.push(tbMetalPerfMakeCbFenceBindEvent(tCompDone + 240ull, cbId, 0x12345u, 2u, 0u, 1u)));
    TbMetalPerfEvent shaderMeta{};
    shaderMeta.tsTicks = tCompDone + 240ull;
    shaderMeta.type = kTbMetalPerfEvtShaderMeta;
    shaderMeta.cpuFlags = static_cast<uint16_t>(
        kTbMetalPerfShaderFlagGmem | kTbMetalPerfShaderFlagBlendEn |
        kTbMetalPerfShaderFlagStoreOpStore | kTbMetalPerfShaderFlagUbwcColor);
    shaderMeta.arg0 = tb376fc_perf_pack_shader_meta_arg0(0x3A5u, 140u, 4u);
    shaderMeta.arg1 = tb376fc_perf_pack_shader_meta_arg1(32u, 16u, 16u, 44u);
    shaderMeta.aux = tb376fc_perf_pack_shader_meta_aux(12u, 48u, 0u, 3u, 0xCAFEu);
    assert(turnipBatch.push(shaderMeta));
    assert(turnipBatch.flush(rt) == 2);

    // Overhead exclusion: 50 us CPU / 90 us wall PerfTrace syscall AND 5 us pinned.clear()
    // must NOT be charged to next CB (pinned.clear() stays explicitly unassigned)!
    encClk.threadCpuNs += 50000ull;
    encClk.wallNs += 90000ull;
    encAcc.resetBatchStartAfterOverhead(encClk);
    encClk.threadCpuNs += 5000ull;
    encClk.wallNs += 7000ull; // tiny pinned.clear() under owner=0 (unassigned)
    encAcc.onBatchEnd(encClk);
    assert(encAcc.unassignedCpuNs == 5000ull && encAcc.unassignedWallNs == 7000ull);
    encAcc.onBatchBegin(encClk);
    encAcc.switchOwner(89u, encClk);
    encClk.threadCpuNs += 100000ull;
    encClk.wallNs += 140000ull; // next CB = 100 us CPU, 140 us wall
    const TbMetalPerfEncDelta nextDelta = encAcc.consumeForSubmit(89u, encClk);
    assert(nextDelta.cpuNs == 100000ull && nextDelta.wallNs == 140000ull && nextDelta.isTrueThreadCpu);
    assert(encAcc.unassignedCpuNs == 5000ull && encAcc.unassignedWallNs == 7000ull);

    // Verify exact PRF1 wire decoding of all 6 records from Tb376fcPerfTrace.c!
    uint32_t totalBytes = 0u;
    assert(tb376fc_perf_pull_prepare(0u, &totalBytes) == TB376FC_PERF_OK);
    assert(totalBytes == TB376FC_PERF_TRACE_HEADER_BYTES + 6u * TB376FC_PERF_TRACE_EVENT_BYTES);
    std::vector<uint8_t> blob(totalBytes);
    assert(tb376fc_perf_read_chunk(0u, blob.data(), totalBytes) == totalBytes);

    Tb376fcPerfEvent evs[6]{};
    for (uint32_t i = 0u; i < 6u; ++i) {
        tb376fc_perf_decode_event(
            blob.data() + TB376FC_PERF_TRACE_HEADER_BYTES + i * TB376FC_PERF_TRACE_EVENT_BYTES,
            &evs[i]);
        assert(evs[i].pid == kE2eClientPid);
    }
    // 0: METAL_COMMIT (3) with compositor|async flags, cbId=88, kmdFenceId=0 in aux[63:32]
    assert(evs[0].type == TB376FC_PERF_EVT_METAL_COMMIT);
    assert(evs[0].cpuFlags == (TB376FC_PERF_M2V_FLAG_COMPOSITOR | TB376FC_PERF_M2V_FLAG_ASYNC_ENC));
    assert(evs[0].arg0 == 88u && evs[0].arg1 == 0x901u);
    assert((evs[0].aux & 0xFFFFFFFFull) == 3ull && (evs[0].aux >> 32u) == 0ull);

    // 1: M2V_ENCODE_DONE (5) with SPLIT_V2|COMPOSITOR|ASYNC_ENC|TRUE_THREAD_CPU, arg1=0, aux=encCpu|(callerCpu<<32)
    assert(evs[1].type == TB376FC_PERF_EVT_M2V_ENCODE_DONE);
    assert(evs[1].cpuFlags == (TB376FC_PERF_M2V_FLAG_SPLIT_V2 | TB376FC_PERF_M2V_FLAG_COMPOSITOR |
                               TB376FC_PERF_M2V_FLAG_ASYNC_ENC | TB376FC_PERF_M2V_FLAG_TRUE_THREAD_CPU));
    assert(evs[1].arg0 == 88u && evs[1].arg1 == 0u);
    assert((evs[1].aux & 0xFFFFFFFFull) == 1200ull && (evs[1].aux >> 32u) == 600ull);

    // 2: METAL_CPU_DETAIL (17a) with SPLIT_V2|COMPOSITOR|ASYNC_ENC|TRUE_THREAD_CPU, arg1=cbLifetimeUs, aux=queueWait|(commitWall<<32)
    assert(evs[2].type == TB376FC_PERF_EVT_METAL_CPU_DETAIL);
    assert(evs[2].cpuFlags == (TB376FC_PERF_M2V_FLAG_SPLIT_V2 | TB376FC_PERF_M2V_FLAG_COMPOSITOR |
                               TB376FC_PERF_M2V_FLAG_ASYNC_ENC | TB376FC_PERF_M2V_FLAG_TRUE_THREAD_CPU));
    assert(evs[2].arg0 == 88u && evs[2].arg1 == 5000u);
    assert((evs[2].aux & 0xFFFFFFFFull) == 800ull && (evs[2].aux >> 32u) == 1170ull);

    // 3: METAL_CPU_DETAIL (17b) with WALL_DETAIL: arg1=callerWallActiveUs, aux=encWallActive|(callerPreempt<<32)
    assert(evs[3].type == TB376FC_PERF_EVT_METAL_CPU_DETAIL);
    assert(evs[3].cpuFlags == (TB376FC_PERF_M2V_FLAG_SPLIT_V2 | TB376FC_PERF_M2V_FLAG_COMPOSITOR |
                               TB376FC_PERF_M2V_FLAG_ASYNC_ENC | TB376FC_PERF_M2V_FLAG_TRUE_THREAD_CPU |
                               TB376FC_PERF_M2V_FLAG_WALL_DETAIL));
    assert(evs[3].arg0 == 88u && evs[3].arg1 == 1520u);
    assert((evs[3].aux & 0xFFFFFFFFull) == 2000ull && (evs[3].aux >> 32u) == 920ull);

    // 4: METAL_CB_FENCE_BIND (20) binding cbId=88 -> exact kmdFenceId=0x12345
    assert(evs[4].type == TB376FC_PERF_EVT_METAL_CB_FENCE_BIND);
    assert(evs[4].cpuFlags == 0u && evs[4].arg0 == 88u && evs[4].arg1 == 0x12345u);
    assert(evs[4].aux == tb376fc_perf_pack_cb_fence_bind_aux(2u, 0u, 1u));

    // 5: SHADER_META (21) preserving UBWC_COLOR (0x8000) and all packed IR3 fields
    assert(evs[5].type == TB376FC_PERF_EVT_SHADER_META);
    assert(evs[5].cpuFlags == (TB376FC_PERF_SHADER_FLAG_GMEM | TB376FC_PERF_SHADER_FLAG_BLEND_EN |
                               TB376FC_PERF_SHADER_FLAG_STORE_OP_STORE | TB376FC_PERF_SHADER_FLAG_UBWC_COLOR));
    assert(evs[5].arg0 == shaderMeta.arg0 && evs[5].arg1 == shaderMeta.arg1 && evs[5].aux == shaderMeta.aux);

    tb376fc_perf_host_shutdown();
}

static void testSoakWatchPolicyAndThermalSamplePacking() {
    // 1. Production mode: neither tb376fc-perf-trace=1 nor tb376fc-loop-timeout > 600 -> stops at 36 windows!
    assert(!tb376fcA825WatchContinuousEnabled(false, 0u));
    assert(!tb376fcA825WatchContinuousEnabled(false, 600u));
    assert(tb376fcA825WatchShouldContinue(0u, false, false));
    assert(tb376fcA825WatchShouldContinue(35u, false, false));
    assert(!tb376fcA825WatchShouldContinue(36u, false, false));
    assert(!tb376fcA825WatchShouldContinue(100u, false, false));

    // 2. Diag / soak mode: tb376fc-perf-trace=1 OR tb376fc-loop-timeout > 600 OR runtime PRFE -> continues!
    assert(tb376fcA825WatchContinuousEnabled(true, 0u));
    assert(tb376fcA825WatchContinuousEnabled(false, 601u));
    assert(tb376fcA825WatchContinuousEnabled(false, 1800u));
    assert(tb376fcA825WatchShouldContinue(36u, true, false));
    assert(tb376fcA825WatchShouldContinue(120u, true, false));
    assert(tb376fcA825WatchShouldContinue(36u, false, true));

    // 3. Thermal sample wire layout parity between KMD Internal.h and Tb376fcPerfTrace.h!
    const uint32_t capRawUncapped = 0u;
    const uint32_t capRawSoft = tb376fcA825PackThermalCapState(true, false, true, false, false, 8u);
    const uint32_t capRawSevere = tb376fcA825PackThermalCapState(true, true, false, true, true, 3u);
    assert(tb376fcA825PackThermalCapMask8(capRawUncapped) == 0u);
    assert(tb376fcA825PackThermalCapMask8(capRawSoft) != 0u);
    assert(tb376fcA825PackThermalCapMask8(capRawSevere) != 0u);

    const uint32_t arg0 = tb376fcA825PackThermalArg0(715, 692);
    const uint32_t arg1 = tb376fcA825PackThermalArg1(790, capRawSoft, 10u);
    const uint64_t aux  = tb376fcA825PackThermalAux(345, 2u);
    assert(arg0 == tb376fc_perf_pack_thermal_arg0(715u, 692u));
    assert(arg1 == tb376fc_perf_pack_thermal_arg1(790u, tb376fcA825PackThermalCapMask8(capRawSoft), 10u));
    assert(aux == tb376fc_perf_pack_thermal_aux(345u, 2u));

    // Negative / out-of-range clamping safety
    assert(tb376fcA825PackThermalArg0(-50, 99999) == 0x0000FFFFu);
    assert(tb376fcA825PackThermalAux(-10, 0x10003u) == 3ull);

    // Kernel-originated THERMAL_SAMPLE (19) roundtrip through Tb376fcPerfTrace.c PRF1 ring!
    tb376fc_perf_set_timestamp_hook(e2eNowHook, nullptr);
    assert(tb376fc_perf_set_enabled(1u) == TB376FC_PERF_OK);
    tb376fc_perf_reset();
    tb376fcPerfTraceRecordAt(gE2eNowTicks, TB376FC_PERF_EVT_THERMAL_SAMPLE, 0u, 3u, arg0, arg1, aux);

    uint32_t totalBytes = 0u;
    assert(tb376fc_perf_pull_prepare(0u, &totalBytes) == TB376FC_PERF_OK);
    std::vector<uint8_t> blob(totalBytes);
    assert(tb376fc_perf_read_chunk(0u, blob.data(), totalBytes) == totalBytes);
    Tb376fcPerfEvent ev{};
    tb376fc_perf_decode_event(blob.data() + TB376FC_PERF_TRACE_HEADER_BYTES, &ev);
    assert(ev.tsTicks == gE2eNowTicks && ev.pid == 0u && ev.type == 19u && ev.cpuFlags == 3u);
    assert(((ev.arg0 >> 16u) & 0xFFFFu) == 715u && (ev.arg0 & 0xFFFFu) == 692u);
    assert(((ev.arg1 >> 16u) & 0xFFFFu) == 790u && ((ev.arg1 >> 8u) & 0xFFu) != 0u && (ev.arg1 & 0xFFu) == 10u);
    assert(((ev.aux >> 16u) & 0xFFFFu) == 345u && (ev.aux & 0xFFFFu) == 2u);

    tb376fc_perf_host_shutdown();
}

static uint32_t gLeanMockStatus = 0u;
static uint32_t gLeanLiveProbeCalls = 0u;
static uint32_t gLeanInitProbeCalls = 0u;
static uint32_t gLeanEmitCalls = 0u;
static uint32_t gLeanNowTicksCalls = 0u;
static uint64_t gLeanNowTicks = UINT64_C(24000000) * UINT64_C(10);
static uint32_t gLeanSampleCalls = 0u;

static uint32_t leanInitProbe() {
    ++gLeanInitProbeCalls;
    return gLeanMockStatus;
}

static uint32_t leanLiveProbe() {
    ++gLeanLiveProbeCalls;
    return gLeanMockStatus & kTbMetalPerfStatusFullBit;
}

static int leanEmit(const void *, uint32_t count) {
    ++gLeanEmitCalls;
    return ((gLeanMockStatus & kTbMetalPerfStatusFullBit) != 0u &&
            (gLeanMockStatus & kTbMetalPerfFlagLean) == 0u)
        ? static_cast<int>(count)
        : 0;
}

static uint64_t leanNowTicks() {
    ++gLeanNowTicksCalls;
    return gLeanNowTicks;
}

static TbMetalPerfClockSample leanCountingSample() {
    ++gLeanSampleCalls;
    return {1000ull, 1000ull, true, 101ull};
}

static void testTrueLeanModeAndHeartbeatReprobe() {
    // 1. Production mode (KMD returns 0): single relaxed load == false, 0 clock/probe/emit/sample calls!
    gLeanMockStatus = 0u;
    gLeanInitProbeCalls = gLeanLiveProbeCalls = gLeanEmitCalls = gLeanNowTicksCalls = gLeanSampleCalls = 0u;
    gMockTlsSetCalls = 0u;
    TbMetalPerfRuntime rt;
    rt.init(leanInitProbe, leanEmit, mockSetTlsCb, nullptr, leanLiveProbe);
    assert(gLeanInitProbeCalls == 1u);
    assert(!rt.isEnabled() && !rt.isPaused());
    for (int i = 0; i < 100; ++i) {
        assert(!rt.checkEnabledOrReprobe(leanNowTicks));
        TbMetalPerfCbTiming cb{};
        TbMetalPerfMakeEncoderScope enc(rt, &cb, leanCountingSample);
        TbMetalPerfTlsCbScope tls(rt, 1u + static_cast<uint32_t>(i));
    }
    assert(gLeanNowTicksCalls == 0u);  // prod NEVER even reads clock!
    assert(gLeanLiveProbeCalls == 0u);
    assert(gLeanEmitCalls == 0u);
    assert(gLeanSampleCalls == 0u);
    assert(gMockTlsSetCalls == 0u);

    // 2. Explicit LEAN flag (0x10) at open: skips ALL thread_info / TLS / per-CB traps immediately!
    gLeanMockStatus = kTbMetalPerfFlagLean; // 0x10u
    gLeanInitProbeCalls = gLeanLiveProbeCalls = gLeanEmitCalls = gLeanSampleCalls = 0u;
    rt.init(leanInitProbe, leanEmit, mockSetTlsCb, nullptr, leanLiveProbe);
    assert(!rt.isEnabled() && rt.isPaused());
    {
        TbMetalPerfCbTiming cb{};
        TbMetalPerfMakeEncoderScope enc(rt, &cb, leanCountingSample);
        TbMetalPerfTlsCbScope tls(rt, 42u);
    }
    assert(gLeanSampleCalls == 0u && gMockTlsSetCalls == 0u && gLeanEmitCalls == 0u);

    // 3. Same-boot FULL -> LEAN (PRFL) -> FULL (PRFE) with generation counter in status[31:8]!
    gLeanMockStatus = tb376fc_perf_pack_kmd_status(TB376FC_PERF_MODE_FULL, 1u); // 1 | (1<<8)
    gLeanInitProbeCalls = gLeanLiveProbeCalls = gLeanEmitCalls = gLeanNowTicksCalls = gLeanSampleCalls = 0u;
    gMockTlsSetCalls = 0u;
    rt.init(leanInitProbe, leanEmit, mockSetTlsCb, nullptr, leanLiveProbe);
    assert(rt.isEnabled() && !rt.isPaused());
    assert(rt.checkEnabledOrReprobe(leanNowTicks));
    assert(gLeanNowTicksCalls == 0u); // active full mode skips clock check on commit

    // Flush succeeds in FULL mode
    TbMetalPerfBatch b;
    assert(b.push(tbMetalPerfMakeCommitEvent(gLeanNowTicks, 10u, 0u, 1u)));
    assert(b.flush(rt, gLeanNowTicks) == 1);
    assert(gLeanEmitCalls == 1u && rt.isEnabled());

    // Switch KMD dynamically to LEAN mode (PRFL -> status=0):
    // First flush gets rc=0 and immediately parks Metal in PAUSED_REPROBE!
    gLeanMockStatus = tb376fc_perf_pack_kmd_status(TB376FC_PERF_MODE_LEAN, 2u); // 0u
    assert(b.push(tbMetalPerfMakeCommitEvent(gLeanNowTicks + 2400ull, 11u, 0u, 1u)));
    assert(b.flush(rt, gLeanNowTicks + 2400ull) == 0);
    assert(!rt.isEnabled() && rt.isPaused());
    assert(gLeanEmitCalls == 2u);

    // Next 100 CBs within 200 ms (<250 ms heartbeat): ZERO live probes, ZERO emits, ZERO thread_info, ZERO TLS!
    for (int i = 1; i <= 100; ++i) {
        gLeanNowTicks += UINT64_C(48000); // +2 ms each -> +200 ms total
        assert(!rt.checkEnabledOrReprobe(leanNowTicks));
        TbMetalPerfCbTiming cb{};
        TbMetalPerfMakeEncoderScope enc(rt, &cb, leanCountingSample);
        TbMetalPerfTlsCbScope tls(rt, 100u + static_cast<uint32_t>(i));
    }
    assert(gLeanLiveProbeCalls == 0u);
    assert(gLeanEmitCalls == 2u);
    assert(gLeanSampleCalls == 0u);
    assert(gMockTlsSetCalls == 0u);

    // Cross 250 ms boundary while still in LEAN: exactly 1 zero-thread_info live probe, stays paused!
    gLeanNowTicks += kTbMetalPerfReprobeIntervalTicks;
    assert(!rt.checkEnabledOrReprobe(leanNowTicks));
    assert(gLeanLiveProbeCalls == 1u);
    assert(!rt.isEnabled() && rt.isPaused());
    assert(gLeanSampleCalls == 0u && gLeanEmitCalls == 2u);

    // Switch KMD back to FULL (PRFE, gen=3): stays paused until next 250 ms tick, then resumes!
    gLeanMockStatus = tb376fc_perf_pack_kmd_status(TB376FC_PERF_MODE_FULL, 3u);
    gLeanNowTicks += UINT64_C(2400000); // +100 ms (<250 ms)
    assert(!rt.checkEnabledOrReprobe(leanNowTicks));
    assert(gLeanLiveProbeCalls == 1u);

    gLeanNowTicks += kTbMetalPerfReprobeIntervalTicks; // crosses 250 ms
    assert(rt.checkEnabledOrReprobe(leanNowTicks));
    assert(gLeanLiveProbeCalls == 2u);
    assert(rt.isEnabled() && !rt.isPaused());
    assert(b.push(tbMetalPerfMakeCommitEvent(gLeanNowTicks, 12u, 0u, 1u)));
    assert(b.flush(rt, gLeanNowTicks) == 1);
    assert(gLeanEmitCalls == 3u);

    // 4. TbMetalPerfEnqueueOwnerScope nesting & zero-overhead when disabled/paused
    uint32_t tlsOwner = 0u;
    {
        TbMetalPerfEnqueueOwnerScope s1(rt, &tlsOwner, 51260u);
        assert(tlsOwner == 51260u);
        {
            TbMetalPerfEnqueueOwnerScope s2(rt, &tlsOwner, 51261u);
            assert(tlsOwner == 51261u);
            {
                TbMetalPerfEnqueueOwnerScope sUnassigned(rt, &tlsOwner, 0u);
                assert(tlsOwner == 0u); // explicit unassigned overrides outer CB
            }
            assert(tlsOwner == 51261u);
        }
        assert(tlsOwner == 51260u);
    }
    assert(tlsOwner == 0u);
    rt.reset();
    {
        TbMetalPerfEnqueueOwnerScope sOff(rt, &tlsOwner, 999u);
        assert(tlsOwner == 0u); // disabled runtime writes nothing
    }
}

static void testEncodeThreadPerCbAttributionAndEdgeCases() {
    constexpr uint64_t kEncTid = 9001ull;
    constexpr uint64_t kMs = UINT64_C(1000000);

    // 1. Exact required regression: CB A encodes 4 ms, CB B encodes 1 ms, B submits FIRST!
    //    MUST attribute A = 4 ms, B = 1 ms (NEVER A = 0, B = 5)!
    {
        TbMetalPerfEncThreadAcc acc{};
        TbMetalPerfClockSample clk = {10 * kMs, 100 * kMs, true, kEncTid};
        constexpr uint32_t kCbA = 1001u;
        constexpr uint32_t kCbB = 1002u;

        acc.onBatchBegin(clk);
        // CB A encodes 4 ms CPU / 4.5 ms wall
        acc.switchOwner(kCbA, clk);
        clk.threadCpuNs += 4 * kMs;
        clk.wallNs += 4500000ull;

        // Owner changes to CB B -> flushes 4 ms CPU to A!
        acc.switchOwner(kCbB, clk);
        clk.threadCpuNs += 1 * kMs;
        clk.wallNs += 1200000ull;

        // CB B submits FIRST!
        const TbMetalPerfEncDelta dB = acc.consumeForSubmit(kCbB, clk);
        assert(dB.cpuNs == 1 * kMs);
        assert(dB.wallNs == 1200000ull);
        assert(dB.isTrueThreadCpu);
        assert(acc.trackedCbCount() == 1u); // CB A still intact!

        // PerfTrace flush overhead (50 us) excluded
        clk.threadCpuNs += 50000ull;
        clk.wallNs += 80000ull;
        acc.resetBatchStartAfterOverhead(clk);

        // CB A submits AFTER CB B!
        acc.switchOwner(kCbA, clk);
        const TbMetalPerfEncDelta dA = acc.consumeForSubmit(kCbA, clk);
        assert(dA.cpuNs == 4 * kMs);
        assert(dA.wallNs == 4500000ull);
        assert(dA.isTrueThreadCpu);
        assert(acc.trackedCbCount() == 0u);
        assert(acc.unassignedCpuNs == 0ull);
        acc.onBatchEnd(clk);
    }

    // 2. Interleaved out-of-order CB completion repro (same PID, two concurrent CBs):
    //    CB 51260 starts encoding first (4.1 ms), CB 51261 created later encodes 0.595 ms and
    //    submits first (1.849 ms CB lifetime), then CB 51260 encodes 1.410 ms more and submits!
    {
        TbMetalPerfEncThreadAcc acc{};
        TbMetalPerfClockSample clk = {50 * kMs, 500 * kMs, true, kEncTid};
        constexpr uint32_t kCb51260 = 51260u;
        constexpr uint32_t kCb51261 = 51261u;

        // Batch 1: CB 51260 encodes 4.100 ms
        acc.onBatchBegin(clk);
        acc.switchOwner(kCb51260, clk);
        clk.threadCpuNs += 4100000ull;
        clk.wallNs += 4110000ull;
        acc.onBatchEnd(clk);

        // Batch 2: CB 51261 encodes 0.595 ms and submits first
        acc.onBatchBegin(clk);
        acc.switchOwner(kCb51261, clk);
        clk.threadCpuNs += 595000ull;
        clk.wallNs += 598000ull;
        const TbMetalPerfEncDelta d51261 = acc.consumeForSubmit(kCb51261, clk);
        assert(d51261.cpuNs == 595000ull); // 0.595 ms <= 1.849 ms lifetime (NOT 4.695 ms!)
        assert(d51261.isTrueThreadCpu);
        acc.onBatchEnd(clk);

        // Batch 3: CB 51260 encodes remaining 1.410 ms and submits
        acc.onBatchBegin(clk);
        acc.switchOwner(kCb51260, clk);
        clk.threadCpuNs += 1410000ull;
        clk.wallNs += 1415000ull;
        const TbMetalPerfEncDelta d51260 = acc.consumeForSubmit(kCb51260, clk);
        assert(d51260.cpuNs == 5510000ull); // 4.100 + 1.410 = 5.510 ms attributed to its true owner!
        assert(d51260.isTrueThreadCpu);
        assert(acc.trackedCbCount() == 0u);
        acc.onBatchEnd(clk);
    }

    // 3. Interleaved A / B / A / unassigned / B across multiple batches + unassigned work isolation!
    {
        TbMetalPerfEncThreadAcc acc{};
        TbMetalPerfClockSample clk = {0ull, 0ull, true, kEncTid};
        constexpr uint32_t kCbA = 2001u;
        constexpr uint32_t kCbB = 2002u;

        // Batch 1: unassigned(0.3ms) -> A(1.5ms) -> B(0.8ms) -> A(2.5ms) -> unassigned teardown(0.2ms)
        acc.onBatchBegin(clk);
        clk.threadCpuNs += 300000ull; clk.wallNs += 300000ull; // owner=0 unassigned
        acc.switchOwner(kCbA, clk);
        clk.threadCpuNs += 1500000ull; clk.wallNs += 1700000ull; // A += 1.5ms
        acc.switchOwner(kCbB, clk);
        clk.threadCpuNs += 800000ull; clk.wallNs += 900000ull;   // B += 0.8ms
        acc.switchOwner(kCbA, clk);
        clk.threadCpuNs += 2500000ull; clk.wallNs += 2800000ull; // A += 2.5ms
        acc.switchOwner(0u, clk);
        clk.threadCpuNs += 200000ull; clk.wallNs += 250000ull;   // owner=0 teardown
        acc.onBatchEnd(clk);

        // Idle gap between batches -> not counted anywhere!
        clk.threadCpuNs += 100000ull; clk.wallNs += 5000000ull;

        // Batch 2: unassigned(0.1ms) -> B(0.2ms) -> B submit -> A submit
        acc.onBatchBegin(clk);
        clk.threadCpuNs += 100000ull; clk.wallNs += 100000ull;   // owner=0 unassigned
        acc.switchOwner(kCbB, clk);
        clk.threadCpuNs += 200000ull; clk.wallNs += 250000ull;   // B += 0.2ms
        const TbMetalPerfEncDelta dB = acc.consumeForSubmit(kCbB, clk);
        acc.switchOwner(kCbA, clk);
        const TbMetalPerfEncDelta dA = acc.consumeForSubmit(kCbA, clk);
        acc.onBatchEnd(clk);

        assert(dA.cpuNs == 4000000ull && dA.wallNs == 4500000ull && dA.isTrueThreadCpu);
        assert(dB.cpuNs == 1000000ull && dB.wallNs == 1150000ull && dB.isTrueThreadCpu);
        assert(acc.unassignedCpuNs == 600000ull && acc.unassignedWallNs == 650000ull);
        assert(acc.trackedCbCount() == 0u);
    }

    // 4. Failed / parked / abandoned submits NEVER leak CPU onto another CB!
    {
        TbMetalPerfEncThreadAcc acc{};
        TbMetalPerfClockSample clk = {0ull, 0ull, true, kEncTid};
        constexpr uint32_t kCbFail = 3001u;
        constexpr uint32_t kCbGood = 3002u;
        constexpr uint32_t kCbAband = 3003u;

        acc.onBatchBegin(clk);
        acc.switchOwner(kCbFail, clk);
        clk.threadCpuNs += 3000000ull; clk.wallNs += 3200000ull;
        acc.switchOwner(kCbAband, clk);
        clk.threadCpuNs += 2000000ull; clk.wallNs += 2100000ull;
        acc.switchOwner(kCbGood, clk);
        clk.threadCpuNs += 1000000ull; clk.wallNs += 1100000ull;

        // kCbFail fails locally / gets parked -> discarded, NOT charged to kCbGood!
        acc.switchOwner(kCbFail, clk);
        clk.threadCpuNs += 250000ull; clk.wallNs += 250000ull;
        acc.discardSubmit(kCbFail, clk);
        assert(acc.discardedCpuNs == 3250000ull);

        // kCbAband is explicitly abandoned without submit
        acc.abandonCb(kCbAband);
        assert(acc.discardedCpuNs == 5250000ull);

        // kCbGood submits -> receives strictly its own 1.0 ms!
        acc.switchOwner(kCbGood, clk);
        const TbMetalPerfEncDelta dGood = acc.consumeForSubmit(kCbGood, clk);
        assert(dGood.cpuNs == 1000000ull && dGood.wallNs == 1100000ull && dGood.isTrueThreadCpu);

        // Unknown CB with zero recorded work returns 0 (never steals unassigned/discarded!)
        const TbMetalPerfEncDelta dEmpty = acc.consumeForSubmit(9999u, clk);
        assert(dEmpty.cpuNs == 0ull && dEmpty.wallNs == 0ull && dEmpty.isTrueThreadCpu);
        assert(acc.trackedCbCount() == 0u);
        acc.onBatchEnd(clk);
    }

    // 5. Table-overflow eviction of >64 abandoned CBs drops oldest into discarded (never leaks!)
    {
        TbMetalPerfEncThreadAcc acc{};
        TbMetalPerfClockSample clk = {0ull, 0ull, true, kEncTid};
        acc.onBatchBegin(clk);
        for (uint32_t i = 1u; i <= TbMetalPerfEncThreadAcc::kMaxTrackedCbs + 4u; ++i) {
            acc.switchOwner(4000u + i, clk);
            clk.threadCpuNs += 100000ull; clk.wallNs += 100000ull;
        }
        const uint32_t lastCb = 4000u + TbMetalPerfEncThreadAcc::kMaxTrackedCbs + 4u;
        const TbMetalPerfEncDelta dLast = acc.consumeForSubmit(lastCb, clk);
        assert(dLast.cpuNs == 100000ull); // strictly its own 100 us!
        assert(acc.evictedCbCount == 4u);
        assert(acc.discardedCpuNs == 400000ull);
        acc.onBatchEnd(clk);
    }
}

static void testCrossThreadClocksAndWallFallback() {
    constexpr uint64_t kMs = UINT64_C(1000000);
    const uint64_t tNow = UINT64_C(24000000) * UINT64_C(50);

    // 1. Caller cross-thread encoder begin/end (Thread 101 -> Thread 202):
    //    MUST NOT subtract threadCpuNs across threads (900ms - 500ms = 400ms bogus!);
    //    MUST fall back to wall delta (2ms) and clear isTrueThreadCpu -> WALL_CLOCK_FALLBACK!
    {
        TbMetalPerfCbTiming cb{};
        cb.onInit(tNow - 10000u * 24ull);
        cb.onEncoderBegin({500 * kMs, 1000 * kMs, true, 101ull});
        cb.onEncoderEnd({900 * kMs, 1002 * kMs, true, 202ull});
        const TbMetalPerfSplitTiming sp = cb.finalize(tNow, tNow, 500000ull, 500000ull, true);
        assert(sp.callerCpuUs == 2000u);        // wall fallback (2 ms), NOT 400,000 us!
        assert(sp.callerWallActiveUs == 2000u);
        assert(sp.callerPreemptOrWaitUs == 0u);
        assert(!sp.isTrueThreadCpu);            // marks WALL_CLOCK_FALLBACK!
        const TbMetalPerfEvent ev = tbMetalPerfMakeEncodeDoneSplitEvent(
            tNow, 77u, 0u, sp.encodeThreadCpuUs, sp.callerCpuUs, true, true, sp.isTrueThreadCpu);
        assert((ev.cpuFlags & kTbMetalPerfM2vFlagTrueThreadCpu) == 0u);
    }

    // 2. Caller cross-thread commit enter/enqueue (Thread 101 -> Thread 202)
    {
        TbMetalPerfCbTiming cb{};
        cb.onInit(tNow - 5000u * 24ull);
        cb.onCommitEnter(tNow - 1000u * 24ull, {800 * kMs, 2000 * kMs, true, 101ull}, 0x55u);
        cb.onBeforeSubmitEnqueue(tNow - 500u * 24ull, {50 * kMs, 2000500000ull, true, 202ull});
        const TbMetalPerfSplitTiming sp = cb.finalize(tNow, tNow, 100000ull, 100000ull, true);
        assert(sp.callerCpuUs == 500u && sp.callerWallActiveUs == 500u);
        assert(!sp.isTrueThreadCpu);
    }

    // 3. Inline submit diff across mismatched threads -> wall fallback, isTrueThreadCpu=false
    {
        const TbMetalPerfClockSample s0 = {100 * kMs, 500 * kMs, true, 301ull};
        const TbMetalPerfClockSample s1 = {999 * kMs, 501500000ull, true, 302ull};
        const TbMetalPerfEncDelta d = tbMetalPerfDiffSamples(s0, s1);
        assert(d.cpuNs == 1500000ull && d.wallNs == 1500000ull && !d.isTrueThreadCpu);
    }

    // 4. EncodeThread wall fallback (thread_info failure OR cross-thread mismatch) affects ONLY
    //    the impacted CB; an unaffected CB retains true thread CPU!
    {
        TbMetalPerfEncThreadAcc acc{};
        constexpr uint32_t kCbOk = 5001u;
        constexpr uint32_t kCbFb = 5002u;

        acc.onBatchBegin({10 * kMs, 100 * kMs, true, 401ull});
        acc.switchOwner(kCbOk, {10 * kMs, 100 * kMs, true, 401ull});
        acc.switchOwner(kCbFb, {11 * kMs, 101500000ull, true, 401ull}); // Ok gets 1ms true CPU / 1.5ms wall
        // Simulate thread_info failure (isTrueThreadCpu=false) during Fb's segment
        const TbMetalPerfEncDelta dFb = acc.consumeForSubmit(kCbFb, {104 * kMs, 104 * kMs, false, 401ull});
        assert(dFb.cpuNs == 2500000ull && dFb.wallNs == 2500000ull && !dFb.isTrueThreadCpu);

        // Next valid true-CPU sample for Ok's submit still preserves Ok's isTrueThreadCpu=true!
        acc.resetBatchStartAfterOverhead({12 * kMs, 105 * kMs, true, 401ull});
        acc.switchOwner(kCbOk, {12 * kMs, 105 * kMs, true, 401ull});
        const TbMetalPerfEncDelta dOk = acc.consumeForSubmit(kCbOk, {12500000ull, 105500000ull, true, 401ull});
        assert(dOk.cpuNs == 1500000ull && dOk.wallNs == 2000000ull && dOk.isTrueThreadCpu);
        acc.onBatchEnd({12500000ull, 105500000ull, true, 401ull});
    }
}

static TbMetalPerfClockSample gCbClk{};
static uint32_t gCbFullSampleCalls = 0u;
static uint32_t gCbWallSampleCalls = 0u;

static TbMetalPerfClockSample cbMockFullSample() {
    ++gCbFullSampleCalls;
    return gCbClk;
}

static TbMetalPerfClockSample cbMockWallSample() {
    ++gCbWallSampleCalls;
    TbMetalPerfClockSample s{};
    s.threadId = gCbClk.threadId;
    s.wallNs = gCbClk.wallNs;
    s.threadCpuNs = gCbClk.wallNs;
    s.isTrueThreadCpu = false;
    return s;
}

static uint32_t cbAlwaysFullStatus() { return kTbMetalPerfStatusFullBit; }
static int cbNoopEmit(const void *, uint32_t n) { return static_cast<int>(n); }

static void testCbLevelPerfSamplingAndBatchOptimization() {
    constexpr uint64_t kUs = UINT64_C(1000);
    constexpr uint64_t kMs = UINT64_C(1000000);
    const uint64_t tBase = UINT64_C(24000000) * UINT64_C(60);

    TbMetalPerfRuntime rt;
    rt.init(cbAlwaysFullStatus, cbNoopEmit);
    assert(rt.isEnabled());

    // 1. 64-pass Control Center CB in CB-level mode:
    //    MUST execute ONLY 2 full thread_info() traps total (1st encoder open + before submit enqueue)
    //    instead of 130 traps, while accurately separating active wall, proportional CPU, and preempt!
    {
        gCbClk = {50 * kMs, 200 * kMs, true, 701ull};
        gCbFullSampleCalls = 0u;
        gCbWallSampleCalls = 0u;

        TbMetalPerfCbTiming cb{};
        cb.onInit(tBase);

        // 64 tight passes: each pass runs 40 us wall (30 us CPU, 10 us preempt),
        // with 10 us wall (10 us CPU) CA gap between passes.
        // Active passes: 64 * 40 = 2560 us wall; gaps: 63 * 10 = 630 us wall.
        for (int p = 0; p < 64; ++p) {
            {
                TbMetalPerfMakeEncoderScope mk(rt, &cb, cbMockFullSample, cbMockWallSample);
                mk.commitEncoder();
            }
            gCbClk.wallNs += 40u * kUs;
            gCbClk.threadCpuNs += 30u * kUs;
            {
                TbMetalPerfEndEncoderScope end(&cb, cbMockWallSample, true);
            }
            if (p < 63) {
                gCbClk.wallNs += 10u * kUs;
                gCbClk.threadCpuNs += 10u * kUs;
            }
        }
        // Commit enter: anchor already exists -> ZERO thread_info() call!
        const bool needCommitCpu = !cb.hasCbCpuAnchor;
        assert(!needCommitCpu);
        cb.onCommitEnterCbLevel(tBase + 3200ull * 24ull, cbMockWallSample(), needCommitCpu, 0x321u);
        gCbClk.wallNs += 20u * kUs;
        gCbClk.threadCpuNs += 20u * kUs;
        // Final trap #2 before submit enqueue!
        cb.onBeforeSubmitEnqueue(tBase + 3220ull * 24ull, cbMockFullSample());

        assert(gCbFullSampleCalls == 2u);   // 2 traps instead of 130!
        assert(gCbWallSampleCalls == 128u); // 63 subsequent opens + 64 closes + 1 commit enter

        const TbMetalPerfSplitTiming sp = cb.finalize(
            tBase + 3300ull * 24ull, tBase + 3500ull * 24ull, 500u * kUs, 600u * kUs, true);
        // Total active wall = 64 * 40 + 20 = 2580 us; total span wall = 2580 + 630 = 3210 us.
        // Total span CPU = 64 * 30 + 63 * 10 + 20 = 2570 us.
        // Proportional active CPU = floor(2570 * 2580 / 3210) = 2065 us; preempt = 2580 - 2065 = 515 us.
        assert(sp.callerWallActiveUs == 2580u);
        assert(sp.callerCpuUs == 2065u);
        assert(sp.callerPreemptOrWaitUs == 515u);
        assert(sp.isTrueThreadCpu);
    }

    // 2. Sparse CB with long idle gap (10 ms sleep between 2 passes, gapWall > activeEncWall):
    //    caps active CPU cleanly at min(spanCpu, activeEncWall) without diluting CPU by sleep!
    {
        gCbClk = {10 * kMs, 100 * kMs, true, 702ull};
        gCbFullSampleCalls = 0u;
        gCbWallSampleCalls = 0u;

        TbMetalPerfCbTiming cb{};
        cb.onInit(tBase);
        {
            TbMetalPerfMakeEncoderScope mk(rt, &cb, cbMockFullSample, cbMockWallSample);
            mk.commitEncoder();
        }
        gCbClk.wallNs += 100u * kUs;
        gCbClk.threadCpuNs += 80u * kUs;
        {
            TbMetalPerfEndEncoderScope end(&cb, cbMockWallSample, true);
        }
        // 10 ms sleep (0 CPU)
        gCbClk.wallNs += 10u * kMs;
        {
            TbMetalPerfMakeEncoderScope mk(rt, &cb, cbMockFullSample, cbMockWallSample);
            mk.commitEncoder();
        }
        gCbClk.wallNs += 100u * kUs;
        gCbClk.threadCpuNs += 90u * kUs;
        {
            TbMetalPerfEndEncoderScope end(&cb, cbMockWallSample, true);
        }
        cb.onCommitEnterCbLevel(tBase + 10200ull * 24ull, cbMockWallSample(), false, 0u);
        gCbClk.wallNs += 20u * kUs;
        gCbClk.threadCpuNs += 20u * kUs;
        cb.onBeforeSubmitEnqueue(tBase + 10220ull * 24ull, cbMockFullSample());

        assert(gCbFullSampleCalls == 2u);
        const TbMetalPerfSplitTiming sp = cb.finalize(tBase + 10300ull * 24ull, tBase + 10400ull * 24ull, 50u * kUs, 50u * kUs, true);
        // activeEncWall = 220 us, spanCpu = 190 us < 220 us -> callerCpuUs = 190 us, preempt = 30 us!
        assert(sp.callerWallActiveUs == 220u);
        assert(sp.callerCpuUs == 190u);
        assert(sp.callerPreemptOrWaitUs == 30u);
        assert(sp.isTrueThreadCpu);
    }

    // 3. Zero-encoder CB (empty/present-only): takes full sample at commit enter + before enqueue (2 traps).
    {
        gCbClk = {20 * kMs, 300 * kMs, true, 703ull};
        gCbFullSampleCalls = 0u;
        gCbWallSampleCalls = 0u;
        TbMetalPerfCbTiming cb{};
        cb.onInit(tBase);
        const bool needCommitCpu = !cb.hasCbCpuAnchor;
        assert(needCommitCpu);
        cb.onCommitEnterCbLevel(tBase + 100ull * 24ull, cbMockFullSample(), needCommitCpu, 0x44u);
        gCbClk.wallNs += 60u * kUs;
        gCbClk.threadCpuNs += 45u * kUs;
        cb.onBeforeSubmitEnqueue(tBase + 160ull * 24ull, cbMockFullSample());

        assert(gCbFullSampleCalls == 2u);
        assert(gCbWallSampleCalls == 0u);
        const TbMetalPerfSplitTiming sp = cb.finalize(tBase + 200ull * 24ull, tBase + 250ull * 24ull, 30u * kUs, 30u * kUs, true);
        assert(sp.callerWallActiveUs == 60u);
        assert(sp.callerCpuUs == 45u);
        assert(sp.callerPreemptOrWaitUs == 15u);
        assert(sp.isTrueThreadCpu);
    }

    // 4. Refused encoder (TbMetalPerfMakeEncoderScope destroyed without commitEncoder()):
    //    cleanly closes encActive via wallSampleFn without extra full thread_info() trap.
    {
        gCbClk = {30 * kMs, 400 * kMs, true, 704ull};
        gCbFullSampleCalls = 0u;
        gCbWallSampleCalls = 0u;
        TbMetalPerfCbTiming cb{};
        cb.onInit(tBase);
        {
            TbMetalPerfMakeEncoderScope mk(rt, &cb, cbMockFullSample, cbMockWallSample);
            gCbClk.wallNs += 15u * kUs;
            // no commitEncoder() -> destructor closes via cbMockWallSample!
        }
        assert(!cb.encActive);
        assert(gCbFullSampleCalls == 1u);
        assert(gCbWallSampleCalls == 1u);
        assert(cb.activeEncWallNs == 15u * kUs);
    }

    // 5. Cross-thread mismatch OR thread_info failure in CB-level mode -> WALL_CLOCK_FALLBACK.
    {
        TbMetalPerfCbTiming cbX{};
        cbX.onEncoderBeginCbLevel({50 * kMs, 100 * kMs, true, 801ull}, true);
        cbX.onEncoderEndWall({100 * kMs + 300 * kUs, 100 * kMs + 300 * kUs, false, 802ull}); // migrated thread!
        cbX.onCommitEnterCbLevel(tBase, {100 * kMs + 310 * kUs, 100 * kMs + 310 * kUs, false, 802ull}, false, 0u);
        cbX.onBeforeSubmitEnqueue(tBase + 240ull, {999 * kMs, 100 * kMs + 350 * kUs, true, 802ull});
        const TbMetalPerfSplitTiming spX = cbX.finalize(tBase + 240ull, tBase + 240ull, 100u * kUs, 100u * kUs, true);
        assert(spX.callerWallActiveUs == 340u);
        assert(spX.callerCpuUs == 340u);
        assert(!spX.isTrueThreadCpu);

        TbMetalPerfCbTiming cbFail{};
        cbFail.onEncoderBeginCbLevel({100 * kMs, 100 * kMs, false, 803ull}, true); // thread_info failed!
        cbFail.onEncoderEndWall({100 * kMs + 200 * kUs, 100 * kMs + 200 * kUs, false, 803ull});
        cbFail.onCommitEnterCbLevel(tBase, {100 * kMs + 210 * kUs, 100 * kMs + 210 * kUs, false, 803ull}, false, 0u);
        cbFail.onBeforeSubmitEnqueue(tBase + 240ull, {100 * kMs + 240 * kUs, 100 * kMs + 240 * kUs, false, 803ull});
        const TbMetalPerfSplitTiming spF = cbFail.finalize(tBase + 240ull, tBase + 240ull, 100u * kUs, 100u * kUs, true);
        assert(spF.callerWallActiveUs == 230u && spF.callerCpuUs == 230u && !spF.isTrueThreadCpu);
    }

    // 6. Overflow-safe tbMetalPerfMulDivU64 on large 64-bit nanosecond spans (>18s).
    {
        assert(tbMetalPerfMulDivU64(0ull, 100ull, 10ull) == 0ull);
        assert(tbMetalPerfMulDivU64(100ull, 0ull, 10ull) == 0ull);
        assert(tbMetalPerfMulDivU64(100ull, 10ull, 0ull) == 0ull);
        assert(tbMetalPerfMulDivU64(2570ull, 2580ull, 3210ull) == 2065ull);
        // Large operands whose raw product exceeds UINT64_MAX (2e10 * 2e10 = 4e20 > 1.84e19):
        const uint64_t bigA = UINT64_C(20000000000); // 20s in ns
        const uint64_t bigB = UINT64_C(15000000000); // 15s in ns
        const uint64_t bigD = UINT64_C(20000000000); // 20s in ns
        assert(tbMetalPerfMulDivU64(bigA, bigB, bigD) == bigB);
    }

    // 7. EncodeBatch::run() initialOwnerCbId avoids redundant switchOwner(firstCbId) on closure #0,
    //    onBatchEnd() BEFORE pinned.clear() excludes teardown with 1 fewer trap (2 vs 3), and
    //    onBatchEndUnassigned() closes submit-tail batches with 0 extra traps!
    {
        TbMetalPerfEncThreadAcc acc{};
        TbMetalPerfClockSample s = {10 * kMs, 50 * kMs, true, 901ull};
        acc.onBatchBegin(s, 777u);
        assert(acc.activeOwnerCbId() == 777u);
        s.threadCpuNs += 400u * kUs;
        s.wallNs += 500u * kUs;
        // Closure #0 has cbId=777 == activeOwnerCbId() -> 0 switchOwner call!
        // onBatchEnd(s) BEFORE pinned.clear() flushes CB 777 once with no separate switchOwner(0) trap.
        acc.onBatchEnd(s);
        assert(!acc.batchActive && acc.activeOwnerCbId() == 0u);
        // Simulated pinned.clear() runs outside batchActive -> excluded from CB 777 and next CB!
        s.threadCpuNs += 25u * kUs;
        s.wallNs += 35u * kUs;
        acc.onBatchBegin(s, 777u);
        s.threadCpuNs += 100u * kUs;
        s.wallNs += 120u * kUs;
        const TbMetalPerfEncDelta d = acc.consumeForSubmit(777u, s);
        assert(d.cpuNs == 500u * kUs && d.wallNs == 620u * kUs && d.isTrueThreadCpu);
        assert(acc.activeOwnerCbId() == 0u);
        acc.onBatchEndUnassigned();
        assert(!acc.batchActive && acc.activeOwnerCbId() == 0u);
        assert(acc.unassignedCpuNs == 0ull && acc.unassignedWallNs == 0ull);
    }

    // 8. Source-level contract checks on 0019 patch hunks.
    if (FILE *fp = std::fopen("patches/adreno-metal/0019-perf-trace-userspace-events.patch", "rb")) {
        std::string patch;
        char buf[4096];
        while (size_t n = std::fread(buf, 1, sizeof(buf), fp)) {
            patch.append(buf, n);
        }
        std::fclose(fp);
        assert(patch.find("tbMetalPerfSampleWallNow") != std::string::npos);
        assert(patch.find("perfTiming.onCommitEnterCbLevel(") != std::string::npos);
        assert(patch.find("tTbMetalPerfEncAcc.onBatchBegin(tbMetalPerfSampleNow(),firstCbId);") != std::string::npos);
        assert(patch.find("tTbMetalPerfEncAcc.onBatchEndUnassigned();") != std::string::npos);
    }
}

} // namespace

int main() {
    testAbiParity();
    testQueryFlags();
    testKmdProbeAndValidation();
    testAllowlistPidFlagsAndTimestamps();
    testPackingHelpers();
    testEndToEndZeroProdOverheadAndPrf1RingRoundtrip();
    testTlsCbScopeNestingAndZeroOverhead();
    testSplitCpuTimingAndFenceCorrelation();
    testSoakWatchPolicyAndThermalSamplePacking();
    testTrueLeanModeAndHeartbeatReprobe();
    testEncodeThreadPerCbAttributionAndEdgeCases();
    testCrossThreadClocksAndWallFallback();
    testCbLevelPerfSamplingAndBatchOptimization();
    std::printf("test_metal_perf_trace: PASS (13 suites, CB-level sampling + Lean pause/reprobe + per-CB EncodeThread attribution + cross-thread fallback + 0x7104 PRF1 ring verified)\n");
    return 0;
}
