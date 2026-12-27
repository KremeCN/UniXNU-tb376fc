/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Audio Reliability, S2Idle Deep-Sleep, Ramp/Pop & Per-Channel QA Verification Suite
 * (`test_audio`, ASan + UBSan against Aw882xx + Dsp + QaProbe + StandbyAudioPower).
 *
 * Covers:
 *   Suite 1 (AUD-SLEEP-01): Post-T4 5000 ms S2Idle backoff, 250 ms pre-drop hold poll,
 *                           0 ms immediate revote on screen wake, 5000 ms USB-blocked sleep,
 *                           and T4 allowlist firewall + usb_online==1 fail-closed invariants.
 *   Suite 2 (AUD-RAMP-01):  All-4-amp (0x34..0x37) SYSST PLL & Boost polling (lagging ch3/ch2),
 *                           cold-start 70 ms prefill target, and ironclad hw_mute=1 (0 I2C writes).
 *   Suite 3 (AUD-RAMP-01):  DSP 20 ms Q15 soft ramp-in aligned strictly AFTER amp HMUTE release.
 *   Suite 4 (AUD-POP-01):   Smooth ~6.67 ms (320-frame) stopIO fade-out across low/mid/high vol
 *                           followed by race-free worker ring zeroing strictly AFTER fade-out.
 *   Suite 5 (ch_nz[4]):     Per-slot CoreAudio raw sample counters (ch0..ch3) in QaProbe
 *                           for [L,R,0,0], [L,0,L,R], low-vol/hw_mute=1, and 2s window bounds.
 *   Suite 6 (AUD-ORIENT-01): 4-speaker orientation-aware stereo/quad TDM matrix + 20 ms xfade.
 *   Suite 7 (AUD-ZT-01):    Cold-start ADSP FIFO prime absorption across 0..25 ms FIFO & 0..9 ms
 *                           LPAIF phases -> zt_defer == 0, 0 ppm lock, 1:1 hwReadCursor == hwPlayed.
 *   Suite 8 (AUD-ZT-01):    Constant target_in_flight=6 across aw_on (zero 30 ms cursor freeze,
 *                           p==200, ufln==0 on 35 ms stall, stopIO <= 8 DMA slots).
 *   Suite 9 (AUD-ZT-01):    300s long-stream exact Apple 24A446 HALS_IOClock::Update sim with
 *                           15..35 ms microSD/CPU jitter, +-50 ppm crystal skew, & +45 ms slip.
 *   Suite 10 (AUD-ZT-01):   Bounded 10s mid-stream QA heartbeat cadence, drop/nz/lead/skew accuracy.
 */
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <vector>

#include "Tb376fcAudioInternal.h"
#include "Tb376fcAudioDownstream.h"
#include "Tb376fcAudioMatrix.h"
#include "Tb376fcAudioQaProbe.h"
#include "Tb376fcAudioTap.h"
#include "Tb376fcAudioZeroTs.h"
#include "Tb376fcStandbyAudioPower.h"

extern "C" int tb376fc_audio_aw_power_on_step_paced(
    const Tb376fcAudioHwOps *ops,
    Tb376fcAudioAwState *state,
    uint32_t volume_pct,
    uint32_t *io_phase,
    uint32_t *io_poll_tries,
    uint32_t *io_substep,
    uint32_t *out_wait_us);

static uint32_t gChecks = 0u;
#define CHECK(cond) do { assert(cond); ++gChecks; } while (0)

/* Minimal stub globals defined in Tb376fcAudioStageA1.cpp / linked directly */
namespace {

struct MockAwQuadBus {
    uint16_t regs[4][128];
    uint32_t writeCount;
    uint32_t readCount;
    uint32_t sysstReads[4];
    uint32_t sysintReads[4];
    uint32_t pllLockAfterReads[4];
    uint32_t boostLockAfterReads[4];
    uint16_t sysctrlLog[4][16];
    uint32_t sysctrlLogCnt[4];
    uint8_t failWriteChMask;

    static int addrToCh(uint8_t addr7) {
        switch (addr7) {
            case TB376FC_AUDIO_AW_CH0_ADDR: return 0;
            case TB376FC_AUDIO_AW_CH1_ADDR: return 1;
            case TB376FC_AUDIO_AW_CH2_ADDR: return 2;
            case TB376FC_AUDIO_AW_CH3_ADDR: return 3;
            default: return -1;
        }
    }
};

static int mockI2cRead16(void *ctx, uint8_t addr7, uint8_t reg, uint16_t *outVal) {
    auto *b = static_cast<MockAwQuadBus *>(ctx);
    const int ch = MockAwQuadBus::addrToCh(addr7);
    if (!b || ch < 0 || !outVal || reg >= 128u) return -1;
    b->readCount += 1u;
    if (reg == TB376FC_AUDIO_AW_REG_SYSST) {
        b->sysstReads[ch] += 1u;
        const uint16_t sysctrl = b->regs[ch][TB376FC_AUDIO_AW_REG_SYSCTRL];
        const bool pwdn = (sysctrl & TB376FC_AUDIO_AW_SYSCTRL_PWDN) != 0u;
        const bool amppd = (sysctrl & TB376FC_AUDIO_AW_SYSCTRL_AMPPD) != 0u;
        uint16_t st = 0u;
        if (!pwdn && b->sysstReads[ch] >= b->pllLockAfterReads[ch]) {
            st = static_cast<uint16_t>(st | TB376FC_AUDIO_AW_SYSST_PLL_LOCK_MASK);
        }
        if (!pwdn && !amppd && b->sysstReads[ch] >= b->boostLockAfterReads[ch]) {
            st = static_cast<uint16_t>(st | TB376FC_AUDIO_AW_SYSST_ACTIVE_MASK);
        }
        *outVal = st;
        return 0;
    }
    if (reg == TB376FC_AUDIO_AW_REG_SYSINT) {
        b->sysintReads[ch] += 1u;
        *outVal = b->regs[ch][reg];
        b->regs[ch][reg] = 0u; /* Read-to-clear semantics on real AW88461 hardware */
        return 0;
    }
    *outVal = b->regs[ch][reg];
    return 0;
}

static int mockI2cWrite16(void *ctx, uint8_t addr7, uint8_t reg, uint16_t val) {
    auto *b = static_cast<MockAwQuadBus *>(ctx);
    const int ch = MockAwQuadBus::addrToCh(addr7);
    if (!b || ch < 0 || reg >= 128u) return -1;
    if ((b->failWriteChMask & static_cast<uint8_t>(1u << ch)) != 0u) {
        return TB376FC_AUDIO_ERR_I2C_NACK;
    }
    b->writeCount += 1u;
    b->regs[ch][reg] = val;
    if (reg == TB376FC_AUDIO_AW_REG_SYSCTRL && b->sysctrlLogCnt[ch] < 16u) {
        b->sysctrlLog[ch][b->sysctrlLogCnt[ch]++] = val;
    }
    return 0;
}

static void initMockAwState(MockAwQuadBus *bus, Tb376fcAudioAwState *st) {
    std::memset(bus, 0, sizeof(*bus));
    std::memset(st, 0, sizeof(*st));
    for (uint32_t c = 0u; c < 4u; ++c) {
        bus->regs[c][TB376FC_AUDIO_AW_REG_ID] = TB376FC_AUDIO_AW_CHIPID_2308;
        bus->regs[c][TB376FC_AUDIO_AW_REG_SYSCTRL] = 0xf353u;
        bus->regs[c][TB376FC_AUDIO_AW_REG_SYSCTRL2] = 0xc3ffu;
        st->base_sysctrl[c] = 0xf250u;
        st->base_sysctrl2[c] = 0xc000u;
    }
    st->verified_mask = 0x0fu;
    st->init_vol_raw = TB376FC_AUDIO_AW_VOL_0DB_INIT;
    st->cur_vol_raw = TB376FC_AUDIO_AW_VOL_MUTE_RAW;
    st->initialized = true;
    st->powered_on = false;
    st->muted = true;
    st->hw_mute_locked = false;
}

static void initMockAwQuad(MockAwQuadBus *bus,
                           Tb376fcAudioHwOps *ops,
                           Tb376fcAudioAwState *st,
                           bool hwMuteLock) {
    initMockAwState(bus, st);
    std::memset(ops, 0, sizeof(*ops));
    ops->ctx = bus;
    ops->i2c_read16 = mockI2cRead16;
    ops->i2c_write16 = mockI2cWrite16;
    tb376fc_audio_aw_set_hw_mute_lock(st, hwMuteLock);
}

}  // namespace

// ============================================================================
// Suite 1: AUD-SLEEP-01 (5000 ms post-T4 backoff + 0 ms immediate wake revote)
// ============================================================================
static void suite1_aud_sleep_01_backoff_and_wake(void) {
    // Tier 0 -> legacy 2 ms active poll
    CHECK(tb376fc_t4_audio_idle_poll_ms(0u, 0u, 0u, 0u, 0u, 1u) == 2u);
    // Audio wanted or HW busy -> always 2 ms
    CHECK(tb376fc_t4_audio_idle_poll_ms(4u, 1u, 0u, 0u, 0u, 1u) == 2u);
    CHECK(tb376fc_t4_audio_idle_poll_ms(4u, 0u, 0u, 1u, 0u, 1u) == 2u);
    // Panel ON + rails active -> 50 ms awake idle
    CHECK(tb376fc_t4_audio_idle_poll_ms(4u, 0u, 1u, 0u, 1u, 0u) == 50u);
    // Panel ON + rails dropped -> 0 ms (immediate non-lagging revote!)
    CHECK(tb376fc_t4_audio_idle_poll_ms(4u, 0u, 1u, 0u, 0u, 0u) == 0u);
    // Panel OFF + pre-drop eligible -> 250 ms (so 200 ms hold fires promptly)
    CHECK(tb376fc_t4_audio_idle_poll_ms(4u, 0u, 0u, 0u, 1u, 1u) == 250u);
    // Panel OFF + USB-blocked / pre-T4 -> 5000 ms (instant wake via IOLockWakeup on startIO / panel_on)
    CHECK(TB376FC_T4_AUDIO_SLEEP_POLL_MS == 5000u);
    CHECK(tb376fc_t4_audio_idle_poll_ms(4u, 0u, 0u, 0u, 1u, 0u) == 5000u);
    CHECK(tb376fc_t4_audio_idle_poll_ms(3u, 0u, 0u, 0u, 1u, 0u) == 5000u);
    // Panel OFF + post-T4 drop -> 5000 ms (10x fewer wakeups!)
    CHECK(tb376fc_t4_audio_idle_poll_ms(4u, 0u, 0u, 0u, 0u, 1u) == 5000u);
    CHECK(tb376fc_t4_audio_idle_poll_ms(4u, 0u, 0u, 0u, 0u, 0u) == 5000u);

    // End-to-end T4 lifecycle with 5000 ms backoff + immediate wake revote
    Tb376fcAudioRpmhRefcount st{};
    tb376fc_t4_audio_rpmh_init(&st, 1u, 200u);
    tb376fc_t4_audio_rpmh_note_boot_voted(&st, 1u, 1000ull);
    Tb376fcT4RpmhCmd cmds[3]{};
    uint32_t cnt = 0u;

    // 1) USB plugged in during S2Idle -> cxCollapseAllowed == 0, stays at 5000 ms, never drops
    Tb376fcAudioRpmhEnv usbSleep{ 4u, 0u, 3u, 1u, 0u, 0u, 2000ull };
    CHECK(tb376fc_t4_audio_rpmh_poll_sleep(&st, &usbSleep, cmds, &cnt) == TB376FC_T4_RPMH_ACTION_NONE);
    CHECK(st.cx_collapse_allowed == 0u && st.voted_active == 1u);
    CHECK(tb376fc_t4_audio_idle_poll_ms(4u, 0u, 0u, 0u, st.voted_active, st.cx_collapse_allowed) == 5000u);

    // 2) USB unplugged in S2Idle -> pre-drop 250 ms -> drops at +250 ms -> 5000 ms deep sleep!
    Tb376fcAudioRpmhEnv unp0{ 4u, 0u, 3u, 0u, 0u, 0u, 3000ull };
    CHECK(tb376fc_t4_audio_rpmh_poll_sleep(&st, &unp0, cmds, &cnt) == TB376FC_T4_RPMH_ACTION_NONE);
    CHECK(st.cx_collapse_allowed == 1u && st.voted_active == 1u);
    CHECK(tb376fc_t4_audio_idle_poll_ms(4u, 0u, 0u, 0u, st.voted_active, st.cx_collapse_allowed) == 250u);

    Tb376fcAudioRpmhEnv unp1{ 4u, 0u, 3u, 0u, 0u, 0u, 3250ull };
    CHECK(tb376fc_t4_audio_rpmh_poll_sleep(&st, &unp1, cmds, &cnt) == TB376FC_T4_RPMH_ACTION_DROP);
    CHECK(tb376fc_t4_audio_rpmh_validate_batch(cmds, cnt) == 1);
    tb376fc_t4_audio_rpmh_commit_drop(&st, 1);
    CHECK(st.voted_active == 0u);
    CHECK(tb376fc_t4_audio_idle_poll_ms(4u, 0u, 0u, 0u, st.voted_active, st.cx_collapse_allowed) == 5000u);

    // 3) Screen wakes while rails dropped -> idle poll returns 0 ms (immediate revote),
    //    unless revote just failed -> backs off 50 ms so transient RPMh TCS errors never tight-spin!
    CHECK(tb376fc_t4_audio_idle_poll_ms(4u, 0u, 1u, 0u, st.voted_active, st.cx_collapse_allowed) == 0u);
    CHECK(tb376fc_t4_audio_idle_poll_ms_ex(4u, 0u, 1u, 0u, st.voted_active, st.cx_collapse_allowed, 0u) == 0u);
    CHECK(tb376fc_t4_audio_idle_poll_ms_ex(4u, 0u, 1u, 0u, st.voted_active, st.cx_collapse_allowed, 1u) ==
          TB376FC_T4_AUDIO_IDLE_POLL_MS);
    Tb376fcAudioRpmhEnv wakeEnv{ 4u, 1u, 0u, 0u, 0u, 0u, 3300ull };
    CHECK(tb376fc_t4_audio_rpmh_poll_sleep(&st, &wakeEnv, cmds, &cnt) == TB376FC_T4_RPMH_ACTION_REVOTE);
    CHECK(tb376fc_t4_audio_rpmh_validate_batch(cmds, cnt) == 1);
    CHECK(cmds[0].addr == 0x30000u && cmds[0].data == 9u);
    // Transient revote failure keeps voted_active == 0 and idle_poll_ms_ex backs off to 50 ms
    tb376fc_t4_audio_rpmh_commit_revote(&st, 0);
    CHECK(st.voted_active == 0u);
    CHECK(tb376fc_t4_audio_idle_poll_ms_ex(4u, 0u, 1u, 0u, st.voted_active, st.cx_collapse_allowed, 1u) == 50u);
    // Subsequent retry succeeds -> voted_active == 1 and normal 50 ms awake idle
    CHECK(tb376fc_t4_audio_rpmh_poll_sleep(&st, &wakeEnv, cmds, &cnt) == TB376FC_T4_RPMH_ACTION_REVOTE);
    tb376fc_t4_audio_rpmh_commit_revote(&st, 1);
    CHECK(st.voted_active == 1u);
    CHECK(tb376fc_t4_audio_idle_poll_ms_ex(4u, 0u, 1u, 0u, st.voted_active, st.cx_collapse_allowed, 0u) == 50u);

    // 4) AUD-SLEEP-02: True 0 Hz indefinite S2Idle park predicate
    //    - Post-T4 drop (panel=0, voted_active=0) -> indefinite (1)
    CHECK(tb376fc_t4_audio_should_sleep_indefinitely(4u, 0u, 1u, 0u, 0u, 0u, 1u, 0u) == 1);
    CHECK(tb376fc_t4_audio_should_sleep_indefinitely(4u, 0u, 1u, 0u, 0u, 0u, 0u, 0u) == 1);
    //    - USB-blocked / pre-T4 sleep (panel=0, voted_active=1, cx_collapse_allowed=0, refcount=0) -> indefinite (1)
    CHECK(tb376fc_t4_audio_should_sleep_indefinitely(4u, 0u, 1u, 0u, 0u, 1u, 0u, 0u) == 1);
    CHECK(tb376fc_t4_audio_should_sleep_indefinitely(3u, 0u, 1u, 0u, 0u, 1u, 0u, 0u) == 1);
    //    - Pre-drop 200 ms hold (voted_active=1, cx_collapse_allowed=1) -> MUST stay finite (0)!
    CHECK(tb376fc_t4_audio_should_sleep_indefinitely(4u, 0u, 1u, 0u, 0u, 1u, 1u, 0u) == 0);
    //    - Transient GLINK/DP refcount > 0 -> MUST stay finite (0)!
    CHECK(tb376fc_t4_audio_should_sleep_indefinitely(4u, 0u, 1u, 0u, 0u, 1u, 0u, 1u) == 0);
    //    - Tier 0, audio wanted, hw busy, panel ON, or unlinked display sym -> MUST NOT park indefinitely (0)!
    CHECK(tb376fc_t4_audio_should_sleep_indefinitely(0u, 0u, 1u, 0u, 0u, 0u, 1u, 0u) == 0);
    CHECK(tb376fc_t4_audio_should_sleep_indefinitely(4u, 1u, 1u, 0u, 0u, 0u, 1u, 0u) == 0);
    CHECK(tb376fc_t4_audio_should_sleep_indefinitely(4u, 0u, 1u, 0u, 1u, 0u, 1u, 0u) == 0);
    CHECK(tb376fc_t4_audio_should_sleep_indefinitely(4u, 0u, 1u, 1u, 0u, 0u, 0u, 0u) == 0);
    CHECK(tb376fc_t4_audio_should_sleep_indefinitely(4u, 0u, 0u, 0u, 0u, 0u, 1u, 0u) == 0);
}

// ============================================================================
// Suite 2: AUD-RAMP-01 (All-4-Amp SYSST Lock + Cold Prefill + hw_mute=1 Lock)
// ============================================================================
static void suite2_aud_ramp_01_all4_sysst_and_hw_mute(void) {
    // 2A. Constant steady prefill target helper (AUD-ZT-01: 60 ms constant, zero mid-stream step-down!)
    CHECK(tb376fc_t4_audio_cold_prefill_target(0u, 0u, 8u) == TB376FC_T4_AUDIO_STEADY_PREFILL);
    CHECK(tb376fc_t4_audio_cold_prefill_target(0u, 0u, 6u) == TB376FC_T4_AUDIO_STEADY_PREFILL);
    CHECK(tb376fc_t4_audio_cold_prefill_target(0u, 0u, 4u) == 4u);
    CHECK(tb376fc_t4_audio_cold_prefill_target(1u, 0u, 8u) == TB376FC_T4_AUDIO_STEADY_PREFILL);
    CHECK(tb376fc_t4_audio_cold_prefill_target(0u, 1u, 8u) == TB376FC_T4_AUDIO_STEADY_PREFILL);

    // 2B. hw_mute=1 ironclad invariant: ZERO I2C writes across all power-on / unmute paths!
    MockAwQuadBus bus{};
    Tb376fcAudioAwState aw{};
    initMockAwState(&bus, &aw);
    Tb376fcAudioHwOps ops{};
    ops.ctx = &bus;
    ops.i2c_read16 = mockI2cRead16;
    ops.i2c_write16 = mockI2cWrite16;

    tb376fc_audio_aw_set_hw_mute_lock(&aw, true);
    uint32_t phase = TB376FC_AUDIO_AW_UNMUTE_IDLE;
    uint32_t tries = 0u;
    uint32_t waitUs = 0u;
    CHECK(tb376fc_audio_aw_power_on_step(&ops, &aw, 98u, &phase, &tries, &waitUs) == TB376FC_AUDIO_OK);
    CHECK(phase == TB376FC_AUDIO_AW_UNMUTE_DONE);
    CHECK(bus.writeCount == 0u);
    CHECK(!aw.powered_on && aw.muted);
    CHECK(tb376fc_audio_aw_set_stream_active(&ops, &aw, true, 98u) == TB376FC_AUDIO_OK);
    CHECK(tb376fc_audio_aw_set_mute(&ops, &aw, false) == TB376FC_AUDIO_OK);
    CHECK(bus.writeCount == 0u);
    for (uint32_t c = 0u; c < 4u; ++c) {
        CHECK(bus.regs[c][TB376FC_AUDIO_AW_REG_SYSCTRL] == 0xf353u);
    }

    // 2C. All-4-amp SYSST verification: ch0..ch2 lock PLL on read #1, ch3 lags until read #3;
    //     then ch0,ch1,ch3 lock Boost immediately, ch2 lags until read #5!
    initMockAwState(&bus, &aw);
    bus.pllLockAfterReads[0] = 1u;
    bus.pllLockAfterReads[1] = 1u;
    bus.pllLockAfterReads[2] = 1u;
    bus.pllLockAfterReads[3] = 3u; // ch3 (0x37) lags 2 extra polls!
    bus.boostLockAfterReads[0] = 4u;
    bus.boostLockAfterReads[1] = 4u;
    bus.boostLockAfterReads[2] = 6u; // ch2 (0x35) lags 2 extra boost polls!
    bus.boostLockAfterReads[3] = 4u;

    phase = TB376FC_AUDIO_AW_UNMUTE_IDLE;
    tries = 0u;
    waitUs = 0u;

    // Phase 1: Clear PWDN (0xf352) on all 4 chips while keeping AMPPD|HMUTE|ULS_HMUTE
    CHECK(tb376fc_audio_aw_power_on_step(&ops, &aw, 98u, &phase, &tries, &waitUs) == TB376FC_AUDIO_OK);
    CHECK(phase == TB376FC_AUDIO_AW_UNMUTE_PLL_POLL && waitUs == 1500u);
    for (uint32_t c = 0u; c < 4u; ++c) {
        CHECK(bus.regs[c][TB376FC_AUDIO_AW_REG_SYSCTRL] == 0xf352u);
    }

    // Poll #1 & #2: ch0..ch2 are PLL-locked, ch3 NOT yet -> MUST stay in PLL_POLL!
    CHECK(tb376fc_audio_aw_power_on_step(&ops, &aw, 98u, &phase, &tries, &waitUs) == TB376FC_AUDIO_OK);
    CHECK(phase == TB376FC_AUDIO_AW_UNMUTE_PLL_POLL && tries == 1u);
    CHECK(tb376fc_audio_aw_power_on_step(&ops, &aw, 98u, &phase, &tries, &waitUs) == TB376FC_AUDIO_OK);
    CHECK(phase == TB376FC_AUDIO_AW_UNMUTE_PLL_POLL && tries == 2u);
    for (uint32_t c = 0u; c < 4u; ++c) {
        CHECK((bus.regs[c][TB376FC_AUDIO_AW_REG_SYSCTRL] & TB376FC_AUDIO_AW_SYSCTRL_AMPPD) != 0u);
    }

    // Poll #3: ch3 locks PLL -> advances to Phase 2 (clears AMPPD -> 0xf350) & BOOST_POLL!
    CHECK(tb376fc_audio_aw_power_on_step(&ops, &aw, 98u, &phase, &tries, &waitUs) == TB376FC_AUDIO_OK);
    CHECK(phase == TB376FC_AUDIO_AW_UNMUTE_BOOST_POLL && tries == 0u && waitUs == 1000u);
    for (uint32_t c = 0u; c < 4u; ++c) {
        CHECK(bus.regs[c][TB376FC_AUDIO_AW_REG_SYSCTRL] == 0xf350u);
    }

    // Boost poll #1 & #2: ch2 lags -> MUST stay in BOOST_POLL with HMUTE still asserted!
    CHECK(tb376fc_audio_aw_power_on_step(&ops, &aw, 98u, &phase, &tries, &waitUs) == TB376FC_AUDIO_OK);
    CHECK(phase == TB376FC_AUDIO_AW_UNMUTE_BOOST_POLL && tries == 1u);
    CHECK(tb376fc_audio_aw_power_on_step(&ops, &aw, 98u, &phase, &tries, &waitUs) == TB376FC_AUDIO_OK);
    CHECK(phase == TB376FC_AUDIO_AW_UNMUTE_BOOST_POLL && tries == 2u);
    for (uint32_t c = 0u; c < 4u; ++c) {
        CHECK(bus.regs[c][TB376FC_AUDIO_AW_REG_SYSCTRL] == 0xf350u);
    }

    // Boost poll #3: all 4 amps active -> clears HMUTE|ULS_HMUTE -> exact live 0x7250 on all 4!
    CHECK(tb376fc_audio_aw_power_on_step(&ops, &aw, 98u, &phase, &tries, &waitUs) == TB376FC_AUDIO_OK);
    CHECK(phase == TB376FC_AUDIO_AW_UNMUTE_DONE && aw.powered_on && !aw.muted);
    for (uint32_t c = 0u; c < 4u; ++c) {
        CHECK(bus.regs[c][TB376FC_AUDIO_AW_REG_SYSCTRL] == 0x7250u);
    }
}

// ============================================================================
// Suite 3: AUD-RAMP-01 (DSP 20 ms Soft Ramp-In Aligned AFTER Amp Unmute)
// ============================================================================
static void suite3_aud_ramp_01_dsp_ramp_after_hmute(void) {
    Tb376fcAudioDspLimiter lim{};
    tb376fc_audio_dsp_init(&lim, TB376FC_AUDIO_DEFAULT_RAMP_FRAMES); // 960 frames = 20 ms
    const uint32_t targetQ15 = tb376fc_audio_vol_pct_to_q15(75u, 0u);
    CHECK(targetQ15 > 10000u);

    int32_t src[TB376FC_AUDIO_PERIOD_FRAMES * 4u];
    int32_t dst[TB376FC_AUDIO_PERIOD_FRAMES * 4u];
    for (uint32_t i = 0u; i < TB376FC_AUDIO_PERIOD_FRAMES * 4u; ++i) {
        src[i] = INT32_C(0x20000000); // constant +0.25 FS
    }

    // While AW88461 is still powering up (dspRampReady == false): 4 periods MUST stay strictly 0!
    for (uint32_t p = 0u; p < 4u; ++p) {
        tb376fc_audio_dsp_set_gain_q15(&lim, targetQ15);
        tb376fc_audio_dsp_set_mute(&lim, true, false);
        CHECK(tb376fc_audio_dsp_process_to_tdm32(
            &lim, src, TB376FC_AUDIO_FMT_S32_LE, dst, TB376FC_AUDIO_PERIOD_FRAMES) == TB376FC_AUDIO_OK);
        CHECK(lim.current_gain_q15 == 0u && lim.muted);
        for (uint32_t i = 0u; i < TB376FC_AUDIO_PERIOD_FRAMES * 4u; ++i) {
            CHECK(dst[i] == 0);
        }
    }

    // Amp Phase 3 clears HMUTE -> dspRampReady flips true -> next 2 periods smoothly ramp 0 -> targetQ15!
    tb376fc_audio_dsp_set_gain_q15(&lim, targetQ15);
    tb376fc_audio_dsp_set_mute(&lim, false, false);
    CHECK(tb376fc_audio_dsp_process_to_tdm32(
        &lim, src, TB376FC_AUDIO_FMT_S32_LE, dst, TB376FC_AUDIO_PERIOD_FRAMES) == TB376FC_AUDIO_OK);
    // Mid-ramp after 10 ms (480 frames): gain > 0 and < targetQ15, monotonically non-decreasing!
    CHECK(lim.current_gain_q15 > 0u && lim.current_gain_q15 < targetQ15);
    CHECK(dst[0] > 0 && dst[0] < dst[(TB376FC_AUDIO_PERIOD_FRAMES - 1u) * 4u]);
    int32_t prev = 0;
    for (uint32_t f = 0u; f < TB376FC_AUDIO_PERIOD_FRAMES; ++f) {
        CHECK(dst[f * 4u] >= prev);
        prev = dst[f * 4u];
    }

    // Second 10 ms period finishes the 20 ms ramp cleanly to exact targetQ15!
    CHECK(tb376fc_audio_dsp_process_to_tdm32(
        &lim, src, TB376FC_AUDIO_FMT_S32_LE, dst, TB376FC_AUDIO_PERIOD_FRAMES) == TB376FC_AUDIO_OK);
    CHECK(lim.current_gain_q15 == targetQ15);
    CHECK(dst[(TB376FC_AUDIO_PERIOD_FRAMES - 1u) * 4u] >= prev);
}

// ============================================================================
// Suite 4: AUD-POP-01 (Smooth ~6.67 ms Stop Fade-Out + Quiesce-Before-Zero)
// ============================================================================
static void suite4_aud_pop_01_smooth_fadeout_and_quiesce_zero(void) {
    const uint32_t testGains[] = { 100u, 845u, 7098u, 32768u };
    int32_t ringBuf[TB376FC_AUDIO_PERIOD_FRAMES * 4u];
    int32_t tdmOut[TB376FC_AUDIO_PERIOD_FRAMES * 4u];

    for (uint32_t g : testGains) {
        for (uint32_t i = 0u; i < TB376FC_AUDIO_PERIOD_FRAMES * 4u; ++i) {
            ringBuf[i] = INT32_C(0x30000000);
        }
        Tb376fcAudioDspLimiter lim{};
        tb376fc_audio_dsp_init(&lim, TB376FC_AUDIO_DEFAULT_RAMP_FRAMES);
        lim.muted = false;
        lim.ramp_down_to_mute = false;
        lim.target_gain_q15 = g;
        lim.current_gain_q15 = g;

        const uint32_t savedStep = lim.ramp_step_q15;
        lim.ramp_step_q15 = tb376fc_t4_audio_stop_fade_step(
            lim.current_gain_q15, TB376FC_T4_AUDIO_STOP_FADEOUT_FRAMES);
        CHECK(lim.ramp_step_q15 >= 1u);
        tb376fc_audio_dsp_set_mute(&lim, true, false);
        CHECK(tb376fc_audio_dsp_process_to_tdm32(
            &lim, ringBuf, TB376FC_AUDIO_FMT_S32_LE,
            tdmOut, TB376FC_AUDIO_PERIOD_FRAMES) == TB376FC_AUDIO_OK);
        lim.ramp_step_q15 = savedStep;

        // First sample must be non-zero (no immediate hard cut at frame 0!)
        CHECK(tdmOut[0] > 0);
        // Monotonically non-increasing across the entire period
        int32_t prev = tdmOut[0];
        for (uint32_t f = 0u; f < TB376FC_AUDIO_PERIOD_FRAMES; ++f) {
            CHECK(tdmOut[f * 4u] <= prev);
            CHECK(tdmOut[f * 4u] >= 0);
            prev = tdmOut[f * 4u];
        }
        // Tail frames [320..479] (after 6.67 ms fade-out) MUST be exact 0 and limiter muted!
        CHECK(lim.muted && lim.current_gain_q15 == 0u && !lim.ramp_down_to_mute);
        for (uint32_t f = TB376FC_T4_AUDIO_STOP_FADEOUT_FRAMES; f < TB376FC_AUDIO_PERIOD_FRAMES; ++f) {
            for (uint32_t c = 0u; c < 4u; ++c) {
                CHECK(tdmOut[f * 4u + c] == 0);
            }
        }
        // Ring buffer is STILL intact during fade-out, then worker zeroes it cleanly AFTER!
        CHECK(ringBuf[0] == INT32_C(0x30000000));
        tb376fc_audio_volatile_zero(ringBuf, sizeof(ringBuf));
        for (uint32_t i = 0u; i < TB376FC_AUDIO_PERIOD_FRAMES * 4u; ++i) {
            CHECK(ringBuf[i] == 0);
        }
    }
}

// ============================================================================
// Suite 5: Zero-Risk Per-Channel ch_nz[4] Telemetry in Tb376fcAudioQaProbe
// ============================================================================
static void suite5_ch_nz_per_slot_telemetry(void) {
    Tb376fcAudioQaState qa{};
    tb376fcAudioQaBegin(&qa, 1u, 1000ull, 0u);
    CHECK(qa.ch_nz[0] == 0u && qa.ch_nz[1] == 0u && qa.ch_nz[2] == 0u && qa.ch_nz[3] == 0u);

    int32_t raw[TB376FC_AUDIO_PERIOD_FRAMES * 4u];
    int32_t tdmZero[TB376FC_AUDIO_PERIOD_FRAMES * 4u];
    std::memset(tdmZero, 0, sizeof(tdmZero));

    // Pattern A: [L, R, 0, 0] (e.g. 2-ch stereo truncated into 4-ch buffer!)
    std::memset(raw, 0, sizeof(raw));
    for (uint32_t f = 0u; f < TB376FC_AUDIO_PERIOD_FRAMES; ++f) {
        raw[f * 4u + 0u] = INT32_C(0x01000000);
        raw[f * 4u + 1u] = INT32_C(-0x01000000);
    }
    tb376fcAudioQaObservePeriodEx(&qa, tdmZero, raw, TB376FC_AUDIO_PERIOD_FRAMES, 4u, true, 10u);
    CHECK(qa.ch_nz[0] == 480u && qa.ch_nz[1] == 480u && qa.ch_nz[2] == 0u && qa.ch_nz[3] == 0u);

    // Pattern B: asymmetric slot counts (counts accurately even when tdm32 == 0 during hw_mute/ramp!)
    tb376fcAudioQaBegin(&qa, 2u, 2000ull, 0u);
    CHECK(qa.ch_nz[0] == 0u && qa.ch_nz[1] == 0u && qa.ch_nz[2] == 0u && qa.ch_nz[3] == 0u);
    std::memset(raw, 0, sizeof(raw));
    for (uint32_t f = 0u; f < 480u; ++f) raw[f * 4u + 0u] = 1;
    for (uint32_t f = 0u; f < 240u; ++f) raw[f * 4u + 1u] = -1;
    for (uint32_t f = 0u; f < 120u; ++f) raw[f * 4u + 2u] = 0x100;
    for (uint32_t f = 0u; f < 60u; ++f)  raw[f * 4u + 3u] = -0x100;
    tb376fcAudioQaObservePeriodEx(&qa, tdmZero, raw, 480u, 4u, true, 20u);
    CHECK(qa.ch_nz[0] == 480u && qa.ch_nz[1] == 240u && qa.ch_nz[2] == 120u && qa.ch_nz[3] == 60u);

    // Pattern C: periods beyond first-2s window (>= 200) must NOT mutate ch_nz[4]
    qa.periods_2s = kTb376fcAudioQaMaxPeriods;
    tb376fcAudioQaObservePeriodEx(&qa, tdmZero, raw, 480u, 4u, true, 2010u);
    CHECK(qa.ch_nz[0] == 480u && qa.ch_nz[1] == 240u && qa.ch_nz[2] == 120u && qa.ch_nz[3] == 60u);
}

// ============================================================================
// Suite 6: AUD-ORIENT-01 (4-Speaker Orientation-Aware Stereo & Quad TDM Matrix)
// ============================================================================
static void suite6_aud_orient_01_4sp_matrix(void) {
    constexpr int32_t kL  = INT32_C(0x18000000);
    constexpr int32_t kR  = INT32_C(-0x10000000);
    constexpr int32_t kFL = INT32_C(0x11000000);
    constexpr int32_t kFR = INT32_C(0x22000000);
    constexpr int32_t kRL = INT32_C(-0x11000000);
    constexpr int32_t kRR = INT32_C(-0x22000000);

    // 6A. Stereo [L, R, 0, 0] -> exact 4-speaker TDM mapping across ALL 4 planar orientations!
    // Physical TDM slots: [0=L-up(0x34), 1=L-down(0x36), 2=R-up(0x35), 3=R-down(0x37)]
    struct StereoCase { uint8_t ori; uint8_t code; int32_t exp[4]; };
    const StereoCase sCases[4] = {
        { TB376FC_AUDIO_ORI_LANDSCAPE_LEFT,       14u, { kL, kL, kR, kR } },
        { TB376FC_AUDIO_ORI_LANDSCAPE_RIGHT,      15u, { kR, kR, kL, kL } },
        { TB376FC_AUDIO_ORI_PORTRAIT,             12u, { kR, kL, kR, kL } },
        { TB376FC_AUDIO_ORI_PORTRAIT_UPSIDE_DOWN, 13u, { kL, kR, kL, kR } },
    };
    for (const auto &tc : sCases) {
        Tb376fcAudioMatrixState mat{};
        tb376fc_audio_matrix_init(&mat, 1u, tc.ori);
        int32_t raw[16u * 4u];
        int32_t tdm[16u * 4u];
        for (uint32_t f = 0u; f < 16u; ++f) {
            raw[f * 4u + 0u] = kL; raw[f * 4u + 1u] = kR;
            raw[f * 4u + 2u] = 0;  raw[f * 4u + 3u] = 0;
        }
        std::memcpy(tdm, raw, sizeof(tdm));
        tb376fc_audio_matrix_apply_tdm32(&mat, tdm, raw, 16u, tc.ori, 0);
        CHECK(tb376fc_audio_matrix_qa_code(&mat) == tc.code);
        CHECK(mat.stream_mode == TB376FC_AUDIO_MAT_STEREO_4SP && mat.seen_quad_nz == 0u);
        for (uint32_t f = 0u; f < 16u; ++f) {
            for (uint32_t c = 0u; c < 4u; ++c) {
                CHECK(tdm[f * 4u + c] == tc.exp[c]);
            }
        }
    }

    // 6B. Non-planar orientations (FaceUp=6, FaceDown=7, Ambiguous=1, Unknown=0) hold last planar
    //     orientation without jumping, and default cleanly to LandscapeLeft (4) at boot!
    {
        Tb376fcAudioMatrixState mat{};
        tb376fc_audio_matrix_init(&mat, 1u, TB376FC_AUDIO_ORI_FACE_UP);
        CHECK(mat.cur_orient == TB376FC_AUDIO_ORI_LANDSCAPE_LEFT);
        tb376fc_audio_matrix_reset_stream(&mat, 1u, TB376FC_AUDIO_ORI_PORTRAIT, TB376FC_AUDIO_MAT_XFADE_FRAMES);
        CHECK(mat.cur_orient == TB376FC_AUDIO_ORI_PORTRAIT);
        const uint32_t nonPlanar[4] = { 0u, TB376FC_AUDIO_ORI_AMBIGUOUS, TB376FC_AUDIO_ORI_FACE_UP, TB376FC_AUDIO_ORI_FACE_DOWN };
        for (uint32_t np : nonPlanar) {
            int32_t tdm[4] = { kL, kR, 0, 0 };
            tb376fc_audio_matrix_apply_tdm32(&mat, tdm, nullptr, 1u, np, 0);
            CHECK(mat.cur_orient == TB376FC_AUDIO_ORI_PORTRAIT && mat.orient_switches == 0u);
            CHECK(tdm[0] == kR && tdm[1] == kL && tdm[2] == kR && tdm[3] == kL);
        }
    }

    // 6C. Smooth 20 ms (960-frame) Q15 crossfade on LandscapeLeft -> Portrait rotation:
    //     - slot 1 (stays L) & slot 2 (stays R): bit-exact zero rounding error!
    //     - slot 0 (L -> R) & slot 3 (R -> L): strictly monotonic smooth ramp, zero step click!
    {
        Tb376fcAudioMatrixState mat{};
        tb376fc_audio_matrix_init(&mat, 1u, TB376FC_AUDIO_ORI_LANDSCAPE_LEFT);
        int32_t tdm[TB376FC_AUDIO_PERIOD_FRAMES * 4u];
        // Period 1 (480 frames): trigger LL -> Portrait (halfway through 960-frame crossfade)
        for (uint32_t f = 0u; f < TB376FC_AUDIO_PERIOD_FRAMES; ++f) {
            tdm[f * 4u + 0u] = kL; tdm[f * 4u + 1u] = kR;
            tdm[f * 4u + 2u] = 0;  tdm[f * 4u + 3u] = 0;
        }
        tb376fc_audio_matrix_apply_tdm32(&mat, tdm, nullptr, TB376FC_AUDIO_PERIOD_FRAMES,
                                         TB376FC_AUDIO_ORI_PORTRAIT, 0);
        CHECK(mat.orient_switches == 1u && mat.xfade_rem == 480u);
        CHECK(tdm[0] == kL && tdm[3] == kR); // frame 0 starts smoothly at old orientation!
        int32_t prev0 = tdm[0], prev3 = tdm[3];
        for (uint32_t f = 0u; f < TB376FC_AUDIO_PERIOD_FRAMES; ++f) {
            CHECK(tdm[f * 4u + 1u] == kL); // unchanged slot1 bit-exact!
            CHECK(tdm[f * 4u + 2u] == kR); // unchanged slot2 bit-exact!
            CHECK(tdm[f * 4u + 0u] <= prev0 && tdm[f * 4u + 0u] >= kR); // smooth L -> R
            CHECK(tdm[f * 4u + 3u] >= prev3 && tdm[f * 4u + 3u] <= kL); // smooth R -> L
            prev0 = tdm[f * 4u + 0u];
            prev3 = tdm[f * 4u + 3u];
        }
        // Period 2 (480 frames): finishes crossfade cleanly to Portrait [R, L, R, L]
        for (uint32_t f = 0u; f < TB376FC_AUDIO_PERIOD_FRAMES; ++f) {
            tdm[f * 4u + 0u] = kL; tdm[f * 4u + 1u] = kR;
            tdm[f * 4u + 2u] = 0;  tdm[f * 4u + 3u] = 0;
        }
        tb376fc_audio_matrix_apply_tdm32(&mat, tdm, nullptr, TB376FC_AUDIO_PERIOD_FRAMES,
                                         TB376FC_AUDIO_ORI_PORTRAIT, 0);
        CHECK(mat.xfade_rem == 0u);
        for (uint32_t f = 0u; f < TB376FC_AUDIO_PERIOD_FRAMES; ++f) {
            CHECK(tdm[f * 4u + 1u] == kL && tdm[f * 4u + 2u] == kR);
            CHECK(tdm[f * 4u + 0u] <= prev0 && tdm[f * 4u + 3u] >= prev3);
            prev0 = tdm[f * 4u + 0u];
            prev3 = tdm[f * 4u + 3u];
        }
        // Period 3 (steady state Portrait): exact [R, L, R, L]
        int32_t steady[4] = { kL, kR, 0, 0 };
        tb376fc_audio_matrix_apply_tdm32(&mat, steady, nullptr, 1u, TB376FC_AUDIO_ORI_PORTRAIT, 0);
        CHECK(steady[0] == kR && steady[1] == kL && steady[2] == kR && steady[3] == kL);
    }

    // 6D. True 4-ch Quad [FL, FR, RL, RR] latches QUAD_4SP across all 4 orientations and
    //     NEVER flaps back to stereo when rear channels go quiet!
    struct QuadCase { uint8_t ori; uint8_t code; int32_t exp[4]; };
    const QuadCase qCases[4] = {
        { TB376FC_AUDIO_ORI_LANDSCAPE_LEFT,       24u, { kFL, kRL, kFR, kRR } },
        { TB376FC_AUDIO_ORI_LANDSCAPE_RIGHT,      25u, { kRR, kFR, kRL, kFL } },
        { TB376FC_AUDIO_ORI_PORTRAIT,             22u, { kFR, kFL, kRR, kRL } },
        { TB376FC_AUDIO_ORI_PORTRAIT_UPSIDE_DOWN, 23u, { kRL, kRR, kFL, kFR } },
    };
    for (const auto &qc : qCases) {
        Tb376fcAudioMatrixState mat{};
        tb376fc_audio_matrix_init(&mat, 1u, qc.ori);
        int32_t qFrame[4] = { kFL, kFR, kRL, kRR };
        tb376fc_audio_matrix_apply_tdm32(&mat, qFrame, qFrame, 1u, qc.ori, 0);
        CHECK(tb376fc_audio_matrix_qa_code(&mat) == qc.code && mat.seen_quad_nz == 1u);
        for (uint32_t c = 0u; c < 4u; ++c) CHECK(qFrame[c] == qc.exp[c]);
        // Subsequent quiet rear channels stay latched in QUAD_4SP (no flapping!)
        int32_t qQuietRear[4] = { kFL, kFR, 0, 0 };
        tb376fc_audio_matrix_apply_tdm32(&mat, qQuietRear, qQuietRear, 1u, qc.ori, 0);
        CHECK(mat.stream_mode == TB376FC_AUDIO_MAT_QUAD_4SP && tb376fc_audio_matrix_qa_code(&mat) == qc.code);
    }

    // 6E. Pre-expanded STEREO_* [L, L, R, R] rotates cleanly to LandscapeRight [R, R, L, L]
    {
        Tb376fcAudioMatrixState mat{};
        tb376fc_audio_matrix_init(&mat, 1u, TB376FC_AUDIO_ORI_LANDSCAPE_RIGHT);
        int32_t pre[4] = { kL, kL, kR, kR };
        tb376fc_audio_matrix_apply_tdm32(&mat, pre, nullptr, 1u, TB376FC_AUDIO_ORI_LANDSCAPE_RIGHT, 1);
        CHECK(pre[0] == kR && pre[1] == kR && pre[2] == kL && pre[3] == kL);
        CHECK(tb376fc_audio_matrix_qa_code(&mat) == 15u);
    }

    // 6F. Boot-arg kill-switch tb376fc-audio-4sp=0 -> raw passthrough (zero mutation, qa_code==0)
    {
        Tb376fcAudioMatrixState mat{};
        tb376fc_audio_matrix_init(&mat, 0u, TB376FC_AUDIO_ORI_LANDSCAPE_LEFT);
        int32_t tdm[4] = { kL, kR, 0, 0 };
        tb376fc_audio_matrix_apply_tdm32(&mat, tdm, tdm, 1u, TB376FC_AUDIO_ORI_PORTRAIT, 0);
        CHECK(tb376fc_audio_matrix_qa_code(&mat) == 0u);
        CHECK(tdm[0] == kL && tdm[1] == kR && tdm[2] == 0 && tdm[3] == 0);
    }

    // 6G. End-to-end live pipeline simulation: VirtualAudio [L, R, 0, 0] -> DSP Limiter -> Matrix -> QA Probe!
    //     Proves raw ch_nz == 480/480/0/0 transforms into post-matrix tdm_nz == 480/480/480/480 with m=14!
    {
        Tb376fcAudioDspLimiter lim{};
        tb376fc_audio_dsp_init(&lim, 1u);
        lim.muted = false;
        lim.target_gain_q15 = tb376fc_audio_vol_pct_to_q15(60u, 0u);
        lim.current_gain_q15 = lim.target_gain_q15;

        Tb376fcAudioMatrixState mat{};
        tb376fc_audio_matrix_init(&mat, 1u, TB376FC_AUDIO_ORI_LANDSCAPE_LEFT);
        Tb376fcAudioQaState qa{};
        tb376fcAudioQaBegin(&qa, 7u, 1000ull, 0u);

        int32_t raw[TB376FC_AUDIO_PERIOD_FRAMES * 4u];
        int32_t tdm[TB376FC_AUDIO_PERIOD_FRAMES * 4u];
        std::memset(raw, 0, sizeof(raw));
        for (uint32_t f = 0u; f < TB376FC_AUDIO_PERIOD_FRAMES; ++f) {
            raw[f * 4u + 0u] = INT32_C(0x12000000);
            raw[f * 4u + 1u] = INT32_C(-0x09000000);
        }
        CHECK(tb376fc_audio_dsp_process_to_tdm32(
            &lim, raw, TB376FC_AUDIO_FMT_S32_LE, tdm, TB376FC_AUDIO_PERIOD_FRAMES) == TB376FC_AUDIO_OK);
        tb376fc_audio_matrix_apply_tdm32(
            &mat, tdm, raw, TB376FC_AUDIO_PERIOD_FRAMES, TB376FC_AUDIO_ORI_LANDSCAPE_LEFT, 0);
        tb376fcAudioQaNoteMatrix(&qa, tb376fc_audio_matrix_qa_code(&mat));
        tb376fcAudioQaObservePeriodEx(&qa, tdm, raw, TB376FC_AUDIO_PERIOD_FRAMES, 4u, true, 10u);

        CHECK(qa.mat_code == 14u);
        CHECK(qa.ch_nz[0] == 480u && qa.ch_nz[1] == 480u && qa.ch_nz[2] == 0u && qa.ch_nz[3] == 0u);
        CHECK(qa.tdm_nz[0] == 480u && qa.tdm_nz[1] == 480u && qa.tdm_nz[2] == 480u && qa.tdm_nz[3] == 480u);
        // Verify exact stereo parity on all 4 physical TDM slots: slot0==slot1 (L), slot2==slot3 (R)
        for (uint32_t f = 0u; f < TB376FC_AUDIO_PERIOD_FRAMES; ++f) {
            CHECK(tdm[f * 4u + 0u] > 0 && tdm[f * 4u + 0u] == tdm[f * 4u + 1u]);
            CHECK(tdm[f * 4u + 2u] < 0 && tdm[f * 4u + 2u] == tdm[f * 4u + 3u]);
        }
    }
}

namespace {

struct ExactAppleHalsIoClock {
    static constexpr uint32_t kFilterCap = 12u;
    double ringBufFrames = 15360.0;
    double nominalTicksPerFrame = 500.0;
    double curTicksPerFrame = 500.0;
    uint64_t lastSeed = 0ull;
    uint32_t updateCount = 0u;
    double mSample[3] = { 0.0, 0.0, 0.0 };
    uint64_t mHost[3] = { 0ull, 0ull, 0ull };
    double filterRing[kFilterCap] = {};
    uint32_t filterCount = 0u;
    uint32_t filterIdx = 0u;
    double filterSum = 0.0;
    double anchorSample = 0.0;
    uint64_t anchorHost = 0ull;
    uint32_t futureFaults = 0u;
    uint32_t discFaults = 0u;
    double maxJumpMs = 0.0;
    double maxClkErrPct = 0.0;

    double currentSampleAt(uint64_t nowTicks) const {
        if (updateCount == 0u) return 0.0;
        const double dt = (nowTicks >= anchorHost)
            ? static_cast<double>(nowTicks - anchorHost)
            : -static_cast<double>(anchorHost - nowTicks);
        return anchorSample + dt / curTicksPerFrame;
    }

    // Mirrors Apple 24A446 HALS_IOClock::Update (0x2294adbac..0x2294ae5a8)
    void update(uint64_t inSampleU64, uint64_t inHost, uint64_t inSeed, uint64_t nowTicks) {
        const double inSample = static_cast<double>(inSampleU64);
        if (updateCount > 0u && inSeed == lastSeed && inSample == mSample[2] && inHost == mHost[2]) {
            return;
        }
        if (inHost > nowTicks) {
            futureFaults += 1u;
            if (updateCount < 4u) {
                discFaults += 1u;
                return;
            }
        }
        const double prevHwHead = currentSampleAt(nowTicks);
        if (updateCount == 0u || inSeed != lastSeed) {
            const uint64_t nomWrap = static_cast<uint64_t>(std::llround(nominalTicksPerFrame * ringBufFrames));
            lastSeed = inSeed;
            updateCount = 1u;
            mSample[2] = inSample;
            mHost[2] = inHost;
            mSample[1] = inSample - ringBufFrames;
            mHost[1] = (inHost >= nomWrap) ? (inHost - nomWrap) : 0ull;
            mSample[0] = inSample - 2.0 * ringBufFrames;
            mHost[0] = (mHost[1] >= nomWrap) ? (mHost[1] - nomWrap) : 0ull;
            filterCount = 0u;
            filterIdx = 0u;
            filterSum = 0.0;
            anchorSample = mSample[2];
            anchorHost = mHost[2];
            curTicksPerFrame = nominalTicksPerFrame;
            return;
        }
        if (inSample != mSample[2] + ringBufFrames || inHost <= mHost[2]) {
            discFaults += 1u;
            return;
        }
        mSample[0] = mSample[1];
        mHost[0] = mHost[1];
        mSample[1] = mSample[2];
        mHost[1] = mHost[2];
        mSample[2] = inSample;
        mHost[2] = inHost;
        updateCount += 1u;

        const double dh = static_cast<double>(mHost[1] - mHost[0]);
        if (filterCount == kFilterCap) {
            filterSum -= filterRing[filterIdx];
        } else {
            filterCount += 1u;
        }
        filterRing[filterIdx] = dh;
        filterSum += dh;
        filterIdx = (filterIdx + 1u) % kFilterCap;

        const double newRate = (filterSum / static_cast<double>(filterCount)) / ringBufFrames;
        curTicksPerFrame = newRate;
        anchorSample = mSample[1];
        anchorHost = mHost[1];

        const double newHwHead = currentSampleAt(nowTicks);
        const double jumpMs = std::fabs(newHwHead - prevHwHead) / 48.0;
        if (jumpMs > maxJumpMs) maxJumpMs = jumpMs;
        const double errPct = std::fabs(newRate - nominalTicksPerFrame) * 100.0 / nominalTicksPerFrame;
        if (errPct > maxClkErrPct) maxClkErrPct = errPct;
    }
};

}  // namespace

// ============================================================================
// Suite 7: AUD-ZT-01 (ADSP Early FIFO Absorption, 0 Deferrals & 1:1 Cursor Lock)
// ============================================================================
static void suite7_aud_zt_01_prime_fifo_absorption(void) {
    const uint64_t tpfs[2] = { 500ull, 400ull }; // 24.0 MHz & 19.2 MHz
    const uint32_t fifoAbsorbUs[6] = { 0u, 1500u, 2500u, 8000u, 15000u, 25000u };

    for (uint64_t tpf : tpfs) {
        const uint64_t ticksPerUs = (tpf * 48ull) / 1000ull; // 24 or 19 (exact: 48*500=24000, 48*400=19200 -> /1000)
        (void)ticksPerUs;
        auto usToTicks = [tpf](uint64_t us) -> uint64_t {
            return (us * 48ull * tpf) / 1000ull;
        };

        for (uint32_t fifoUs : fifoAbsorbUs) {
            for (uint32_t phaseMs = 0u; phaseMs < 10u; ++phaseMs) {
                const uint64_t t0 = usToTicks(1000000ull);
                volatile Tb376fcAudioIoAudio2EngineStatus st{};
                tb376fc_audio_zero_ts_reset(&st, t0, 1ull);

                Tb376fcAudioZeroTsState zt{};
                tb376fc_audio_zt_init(
                    &zt, t0, TB376FC_AUDIO_IO_BUFFER_FRAMES,
                    TB376FC_AUDIO_PERIOD_FRAMES, tpf);

                const uint64_t targetInFlight = TB376FC_T4_AUDIO_STEADY_PREFILL; // 6
                uint64_t submitted = targetInFlight;
                uint64_t completed = 0ull;
                uint64_t engineStartCompleted = 0ull;
                uint64_t hwReadCursor = 0ull;
                uint64_t lastObsHwPlayed = 0ull;
                uint32_t primeSilentQuota = 0u;

                // Model ADSP persistent-graph completions:
                // First `burstCount` buffers complete rapidly inside internal FIFO at +0.5 ms spacing,
                // then steady 10.000 ms LPAIF cadence offset by phaseMs!
                const uint32_t burstCount = fifoUs / 10000u;
                const uint32_t remEarlyUs = fifoUs % 10000u;
                uint64_t nextCompUs = 0ull;
                uint32_t compIdx = 0u;
                auto compTimeUs = [&](uint32_t idx) -> uint64_t {
                    if (idx < burstCount) {
                        return 500ull + static_cast<uint64_t>(idx) * 500ull;
                    }
                    const uint32_t k = idx - burstCount; // 0, 1, 2...
                    // First real LPAIF boundary occurs at (10000 - remEarlyUs + phaseMs*1000) % 10000
                    // (at least 1000 us after t0 when burstCount == 0).
                    uint64_t firstRealUs = 10000ull - remEarlyUs;
                    if (phaseMs > 0u) {
                        firstRealUs = ((firstRealUs + static_cast<uint64_t>(phaseMs) * 1000ull) % 10000ull);
                        if (firstRealUs < 1000ull) firstRealUs += 10000ull;
                    }
                    if (burstCount > 0u) {
                        const uint64_t minAfterBurst = 500ull + static_cast<uint64_t>(burstCount) * 500ull;
                        while (firstRealUs <= minAfterBurst) firstRealUs += 10000ull;
                    }
                    return firstRealUs + static_cast<uint64_t>(k) * 10000ull;
                };
                nextCompUs = compTimeUs(0u);

                // Step worker at 1 ms until aligned, then 2 ms up to 2.05 s (6 wraps)
                for (uint64_t nowUs = 1000ull; nowUs <= 2050000ull; nowUs += (zt.phase_aligned ? 2000ull : 1000ull)) {
                    while (nextCompUs <= nowUs && completed < submitted) {
                        completed += 1ull;
                        compIdx += 1u;
                        nextCompUs = compTimeUs(compIdx);
                    }
                    const uint64_t pollTicks = t0 + usToTicks(nowUs);
                    if (zt.phase_aligned == 0u && completed > engineStartCompleted) {
                        const uint64_t absorb = tb376fc_audio_zt_absorb_prime(
                            &zt, completed - engineStartCompleted, pollTicks);
                        if (absorb > 0ull) {
                            engineStartCompleted += absorb;
                            primeSilentQuota += static_cast<uint32_t>(absorb);
                        }
                    }
                    while ((submitted - completed) < targetInFlight) {
                        if (primeSilentQuota > 0u) {
                            primeSilentQuota -= 1u;
                        } else {
                            CHECK(zt.phase_aligned != 0u);
                            hwReadCursor += TB376FC_AUDIO_PERIOD_FRAMES;
                        }
                        submitted += 1ull;
                    }
                    const uint64_t hwPlayed = (completed >= engineStartCompleted)
                        ? ((completed - engineStartCompleted) * TB376FC_AUDIO_PERIOD_FRAMES)
                        : 0ull;
                    // Exact 1:1 cursor lock invariant on EVERY single poll!
                    CHECK(hwReadCursor == hwPlayed);
                    CHECK((submitted - completed) == targetInFlight);

                    if (zt.phase_aligned != 0u && hwPlayed > lastObsHwPlayed) {
                        tb376fc_audio_zt_observe_period(&zt, hwPlayed, pollTicks);
                        lastObsHwPlayed = hwPlayed;
                    }
                    (void)tb376fc_audio_zero_ts_advance_ext(&st, &zt, hwPlayed, pollTicks + usToTicks(150ull), 1ull);
                }

                CHECK(zt.phase_aligned == 1u);
                CHECK(zt.prime_absorbed <= TB376FC_AUDIO_ZT_MAX_PRIME_ABSORB);
                CHECK(zt.total_wraps_pub == 6u);
                CHECK(zt.total_defers == 0u);
                CHECK(zt.last_skew_ppm == 0);
                CHECK(st.sample_time == 6ull * TB376FC_AUDIO_IO_BUFFER_FRAMES);
                CHECK(st.host_time == t0 + 6ull * TB376FC_AUDIO_IO_BUFFER_FRAMES * tpf);
            }
        }
    }

    // Safety cap check: pathological burst of 10 early completions absorbs at most 6, then aligns!
    {
        const uint64_t t0 = UINT64_C(24000000);
        Tb376fcAudioZeroTsState zt{};
        tb376fc_audio_zt_init(&zt, t0, 15360ull, 480ull, 500ull);
        const uint64_t a = tb376fc_audio_zt_absorb_prime(&zt, 10ull, t0 + UINT64_C(2000) * 24ull);
        CHECK(a == TB376FC_AUDIO_ZT_MAX_PRIME_ABSORB);
        CHECK(zt.prime_absorbed == TB376FC_AUDIO_ZT_MAX_PRIME_ABSORB);
        CHECK(zt.phase_aligned == 1u);
    }
}

// ============================================================================
// Suite 8: AUD-ZT-01 (Constant target_in_flight=6, Anti-Freeze & stopIO <= 8 Slots)
// ============================================================================
static void suite8_aud_zt_01_target_in_flight_no_freeze_and_stopio_slots(void) {
    // 8A. Cold start with aw_on at 95 ms: target_in_flight MUST stay 6 (NEVER 7 -> 4!)
    //     so 200 completions in 2000 ms consume EXACTLY 200 periods (not 197!) and survive a 35 ms stall!
    const uint32_t target = tb376fc_t4_audio_cold_prefill_target(0u, 0u, TB376FC_AUDIO_DMA_PERIOD_SLOTS);
    CHECK(target == 6u);

    uint64_t submitted = target;
    uint64_t completed = 0ull;
    uint64_t hwReadCursor = 0ull;
    uint32_t periodsRendered = 0u;
    uint32_t underruns = 0u;
    uint32_t minInFlight = target;

    for (uint32_t tMs = 10u; tMs <= 2000u; tMs += 10u) {
        completed += 1ull; // 1 period every 10 ms
        // Simulate a 45..50 ms microSD/CPU worker stall across t = 500..530 ms (5 completions before service)!
        if (tMs >= 500u && tMs <= 530u) {
            continue;
        }
        const uint32_t inFlight = static_cast<uint32_t>(submitted - completed);
        if (inFlight < minInFlight) minInFlight = inFlight;
        if (inFlight == 0u) underruns += 1u;
        // At t == 90..100 ms (aw_on completion), target stays 6 (no step-down!)
        while ((submitted - completed) < target) {
            hwReadCursor += TB376FC_AUDIO_PERIOD_FRAMES;
            periodsRendered += 1u;
            submitted += 1ull;
        }
        const uint64_t hwPlayed = completed * TB376FC_AUDIO_PERIOD_FRAMES;
        CHECK(hwReadCursor == hwPlayed);
    }
    CHECK(periodsRendered == 200u); // Previously 197 due to 7->4 30 ms freeze!
    CHECK(underruns == 0u);
    CHECK(minInFlight == 1u);       // 60 ms pipeline survived 50 ms stall (old 40 ms would underrun!)

    // 8B. stopIO fade-out (+1) + trailing zero (+1) from steady target_in_flight=6 fits within 8 DMA slots!
    uint32_t stopInFlight = static_cast<uint32_t>(submitted - completed);
    CHECK(stopInFlight == 6u);
    stopInFlight += 1u; // fade-out period
    CHECK(stopInFlight <= TB376FC_AUDIO_DMA_PERIOD_SLOTS);
    stopInFlight += 1u; // trailing zero period
    CHECK(stopInFlight == TB376FC_AUDIO_DMA_PERIOD_SLOTS);

    // 8C. Legacy tb376fc_audio_zero_ts_advance_pll_obs deadband parity (0 ppm inside [1, 13] ms)
    {
        const uint64_t t0 = UINT64_C(24000000);
        const uint64_t tpf = UINT64_C(500);
        volatile Tb376fcAudioIoAudio2EngineStatus st{};
        tb376fc_audio_zero_ts_reset(&st, t0, 5ull);
        uint64_t anchor = t0, lastHt = t0, lastWrap = 0ull, pendObs = 0ull;
        for (uint64_t w = 1ull; w <= 10ull; ++w) {
            const uint64_t now = t0 + w * 15360ull * tpf + UINT64_C(5000) * 24ull; // +5 ms steady margin
            const bool adv = tb376fc_audio_zero_ts_advance_pll_obs(
                &st, w * 15360ull, now, 15360ull, 5ull, &anchor, &lastHt, &lastWrap, &pendObs, tpf);
            CHECK(adv);
            CHECK(anchor == t0); // exact 0 ppm deadband!
            CHECK(st.host_time == t0 + w * 15360ull * tpf);
        }
    }
}

// ============================================================================
// Suite 9: AUD-ZT-01 (300s Long-Stream + Heavy Jitter + +-50 ppm + Apple HALS_IOClock)
// ============================================================================
static void suite9_aud_zt_01_long_stream_hals_ioclk_and_jitter(void) {
    constexpr uint64_t kTpf = 500ull; // 24.0 MHz iPadOS 27 timebase
    constexpr uint64_t kRingFrames = TB376FC_AUDIO_IO_BUFFER_FRAMES; // 15360 (320 ms)
    constexpr uint64_t kPeriodFrames = TB376FC_AUDIO_PERIOD_FRAMES;  // 480 (10 ms)
    constexpr uint64_t kIoCycle = 1024ull;                              // 21.33 ms CoreAudio cycle
    constexpr uint64_t kSafetyOffset = 1536ull;                         // 32.0 ms safety offset
    constexpr uint64_t kT0 = UINT64_C(240000000);

    auto runSim = [&](uint32_t durationSec, int32_t adspSkewPpm, bool heavyJitter, uint32_t slipAtSec, uint32_t slipMs) {
        volatile Tb376fcAudioIoAudio2EngineStatus st{};
        tb376fc_audio_zero_ts_reset(&st, kT0, 1ull);

        ExactAppleHalsIoClock hals{};
        hals.ringBufFrames = static_cast<double>(kRingFrames);
        hals.nominalTicksPerFrame = static_cast<double>(kTpf);
        hals.update(st.sample_time, st.host_time, st.seed, kT0);

        Tb376fcAudioZeroTsState zt{};
        tb376fc_audio_zt_init(&zt, kT0, kRingFrames, kPeriodFrames, kTpf);

        const uint64_t targetInFlight = TB376FC_T4_AUDIO_STEADY_PREFILL;
        uint64_t submitted = targetInFlight;
        uint64_t completed = 0ull;
        uint64_t engineStartCompleted = 0ull;
        uint64_t hwReadCursor = 0ull;
        uint64_t lastObsHwPlayed = 0ull;
        uint32_t primeSilentQuota = 0u;

        // CoreAudio IOThread write cursor (tracks HALS_IOClock::currentSampleAt(now) + safetyOffset)
        uint64_t caWritten = 0ull;
        uint64_t nextCaTick = kT0;
        uint32_t overloads = 0u;
        uint32_t drops = 0u;
        int32_t minLeadMs = 9999;
        int32_t maxLeadMs = -9999;
        bool caStarted = false;

        // Live-silicon 2 ms early ADSP FIFO absorption + exact ADSP XO skew
        // Period duration in ticks = 480 * 500 * (1e6 - adspSkewPpm) / 1e6
        const double periodTicksExact = (static_cast<double>(kPeriodFrames * kTpf) *
            (1000000.0 - static_cast<double>(adspSkewPpm))) / 1000000.0;
        double nextCompTickF = static_cast<double>(kT0) + 8000.0 * 24.0; // first completion at +8.0 ms (2 ms early!)
        bool slipInjected = false;

        const uint64_t endTicks = kT0 + static_cast<uint64_t>(durationSec) * 24000000ull;
        uint64_t nowTicks = kT0 + 1000ull * 24ull;
        uint32_t iter = 0u;

        while (nowTicks <= endTicks) {
            // Deterministic OS poll + brutal microSD/CPU jitter (15..35 ms bursts every ~2 s!)
            uint64_t jitterUs = 120ull + ((iter * 37u) % 450u);
            if (heavyJitter && (iter % 900u == 250u)) {
                jitterUs += 25000ull; // +25 ms microSD PIO burst!
            } else if (heavyJitter && (iter % 1300u == 700u)) {
                jitterUs += 35000ull; // +35 ms heavy CPU+PIO spike!
            }
            const uint64_t pollTicks = nowTicks + jitterUs * 24ull;

            // Inject optional +45 ms ADSP underrun slip at slipAtSec
            if (slipMs > 0u && !slipInjected && pollTicks >= kT0 + static_cast<uint64_t>(slipAtSec) * 24000000ull) {
                nextCompTickF += static_cast<double>(slipMs) * 24000.0;
                slipInjected = true;
            }

            // Advance CoreAudio IOThread cycles up to pollTicks (writes 1024 frames every 21.33 ms)
            while (nextCaTick <= pollTicks) {
                hals.update(st.sample_time, st.host_time, st.seed, nextCaTick);
                const double head = hals.currentSampleAt(nextCaTick);
                const uint64_t targetWrite = static_cast<uint64_t>(std::floor(head)) + kSafetyOffset + kIoCycle;
                if (targetWrite > caWritten) {
                    caWritten = targetWrite;
                    caStarted = true;
                }
                nextCaTick += kIoCycle * kTpf;
            }

            // Complete ADSP DMA periods whose hardware timestamp <= pollTicks
            while (nextCompTickF <= static_cast<double>(pollTicks) && completed < submitted) {
                completed += 1ull;
                nextCompTickF += periodTicksExact;
            }

            if (zt.phase_aligned == 0u && completed > engineStartCompleted) {
                const uint64_t absorb = tb376fc_audio_zt_absorb_prime(
                    &zt, completed - engineStartCompleted, pollTicks);
                if (absorb > 0ull) {
                    engineStartCompleted += absorb;
                    primeSilentQuota += static_cast<uint32_t>(absorb);
                }
            }

            while ((submitted - completed) < targetInFlight) {
                if (primeSilentQuota > 0u) {
                    primeSilentQuota -= 1u;
                } else {
                    hwReadCursor += kPeriodFrames;
                    if (caStarted) {
                        const int64_t leadFrames = static_cast<int64_t>(caWritten) - static_cast<int64_t>(hwReadCursor);
                        const int32_t leadMs = static_cast<int32_t>(leadFrames / 48);
                        if (leadMs < minLeadMs) minLeadMs = leadMs;
                        if (leadMs > maxLeadMs) maxLeadMs = leadMs;
                        if (leadFrames < 0) {
                            drops += 1u;
                            overloads += 1u;
                        } else if (leadFrames > static_cast<int64_t>(kRingFrames - kIoCycle)) {
                            overloads += 1u;
                        }
                    }
                }
                submitted += 1ull;
            }

            const uint64_t hwPlayed = (completed >= engineStartCompleted)
                ? ((completed - engineStartCompleted) * kPeriodFrames)
                : 0ull;
            CHECK(hwReadCursor == hwPlayed);

            if (zt.phase_aligned != 0u && hwPlayed > lastObsHwPlayed) {
                tb376fc_audio_zt_observe_period(&zt, hwPlayed, pollTicks);
                lastObsHwPlayed = hwPlayed;
            }
            (void)tb376fc_audio_zero_ts_advance_ext(&st, &zt, hwPlayed, pollTicks + 150ull * 24ull, 1ull);

            nowTicks += (zt.phase_aligned ? 2000ull : 1000ull) * 24ull;
            iter += 1u;
        }

        struct SimOut {
            Tb376fcAudioZeroTsState zt;
            ExactAppleHalsIoClock hals;
            uint32_t overloads;
            uint32_t drops;
            int32_t minLeadMs;
            int32_t maxLeadMs;
        };
        return SimOut{ zt, hals, overloads, drops, minLeadMs, maxLeadMs };
    };

    // 9A. 300s (5-minute) continuous playback @ 0 ppm XO + brutal 25..35 ms microSD/CPU jitter bursts!
    {
        const auto r = runSim(300u, 0, true, 0u, 0u);
        CHECK(r.zt.total_wraps_pub == 937u);
        CHECK(r.zt.total_defers == 0u);
        CHECK(r.zt.last_skew_ppm == 0);
        CHECK(r.hals.futureFaults == 0u);
        CHECK(r.hals.discFaults == 0u);
        CHECK(r.hals.maxClkErrPct == 0.0);
        CHECK(r.hals.maxJumpMs == 0.0);
        CHECK(r.overloads == 0u);
        CHECK(r.drops == 0u);
        CHECK(r.minLeadMs >= 10 && r.maxLeadMs <= 160);
    }

    // 9B. 180s continuous playback @ +50 ppm fast XO AND -50 ppm slow XO (zero deferrals, <= 100 ppm slew!)
    {
        const auto fast = runSim(180u, +50, true, 0u, 0u);
        CHECK(fast.zt.total_wraps_pub >= 560u);
        CHECK(fast.zt.total_defers == 0u);
        CHECK(fast.hals.futureFaults == 0u);
        CHECK(fast.hals.discFaults == 0u);
        CHECK(fast.hals.maxClkErrPct <= 0.011); // <= 100 ppm smooth crystal tracking!
        CHECK(fast.overloads == 0u && fast.drops == 0u);

        const auto slow = runSim(180u, -50, true, 0u, 0u);
        CHECK(slow.zt.total_wraps_pub >= 560u);
        CHECK(slow.zt.total_defers == 0u);
        CHECK(slow.hals.futureFaults == 0u);
        CHECK(slow.hals.discFaults == 0u);
        CHECK(slow.hals.maxClkErrPct <= 0.011); // <= 100 ppm smooth crystal tracking!
        CHECK(slow.overloads == 0u && slow.drops == 0u);
    }

    // 9C. 240s stream with +45 ms ADSP underrun slip at t=20s -> fast <=1ms/wrap initial recovery,
    //     inaudible 100 ppm tail settle, 0 faults, 0 overloads, and full return to exact 0 ppm deadband!
    {
        const auto slip = runSim(240u, 0, false, 20u, 45u);
        CHECK(slip.zt.total_wraps_pub >= 748u);
        CHECK(slip.zt.total_defers == 0u);
        CHECK(slip.hals.futureFaults == 0u);
        CHECK(slip.hals.discFaults == 0u);
        CHECK(slip.hals.maxClkErrPct <= 0.35);
        CHECK(slip.overloads == 0u && slip.drops == 0u);
        CHECK(slip.zt.last_skew_ppm >= -5 && slip.zt.last_skew_ppm <= 5);
    }

    // 9D. Rapid stopIO -> startIO seed transition: HALS_IOClock resets cleanly with 0 faults!
    {
        volatile Tb376fcAudioIoAudio2EngineStatus st{};
        ExactAppleHalsIoClock hals{};
        tb376fc_audio_zero_ts_reset(&st, kT0, 1ull);
        hals.update(st.sample_time, st.host_time, st.seed, kT0);
        const uint64_t t1 = kT0 + 500000ull * 24ull;
        tb376fc_audio_zero_ts_reset(&st, t1, 2ull);
        hals.update(st.sample_time, st.host_time, st.seed, t1);
        Tb376fcAudioZeroTsState zt{};
        tb376fc_audio_zt_init(&zt, t1, kRingFrames, kPeriodFrames, kTpf);
        const uint64_t w1Now = t1 + kRingFrames * kTpf + 5000ull * 24ull;
        tb376fc_audio_zt_observe_period(&zt, kRingFrames, w1Now);
        CHECK(tb376fc_audio_zero_ts_advance_ext(&st, &zt, kRingFrames, w1Now, 2ull));
        hals.update(st.sample_time, st.host_time, st.seed, w1Now);
        CHECK(hals.futureFaults == 0u && hals.discFaults == 0u && zt.total_defers == 0u);
    }
}

// ============================================================================
// Suite 10: AUD-ZT-01 (Bounded 10s Mid-Stream QA Heartbeat Telemetry)
// ============================================================================
static void suite10_aud_zt_01_bounded_10s_midstream_heartbeat(void) {
    Tb376fcAudioZeroTsState zt{};
    tb376fc_audio_zt_init(&zt, 1000000ull, 15360ull, 480ull, 500ull);
    zt.prime_absorbed = 2u;
    zt.total_wraps_pub = 31u;
    zt.total_defers = 0u;
    zt.last_skew_ppm = 0;

    Tb376fcAudioHbState hb{};
    Tb376fcAudioHbSnapshot snap{};
    tb376fc_audio_hb_begin(&hb, 7u);

    // 10A. Window 1 (0..10s): 80 non-zero periods, 5 mid-stream zero dropout periods, 15 non-zero periods,
    //      plus 10 trailing zero periods (NOT counted as drop until audio resumes!).
    for (uint32_t i = 0u; i < 80u; ++i) {
        tb376fc_audio_hb_observe_period(&hb, 1, 4800ull + i * 480ull, 960ull + i * 480ull); // lead = 80 ms
    }
    for (uint32_t i = 0u; i < 5u; ++i) {
        tb376fc_audio_hb_observe_period(&hb, 0, 4800ull, 960ull);
    }
    for (uint32_t i = 0u; i < 15u; ++i) {
        tb376fc_audio_hb_observe_period(&hb, 1, 5760ull, 480ull); // lead = 110 ms
    }
    for (uint32_t i = 0u; i < 10u; ++i) {
        tb376fc_audio_hb_observe_period(&hb, 0, 5760ull, 480ull); // trailing silence
    }

    // Must NOT emit before 10,000 ms
    CHECK(tb376fc_audio_hb_poll_emit(&hb, 0u, 0u, &zt, &snap) == 0);
    CHECK(tb376fc_audio_hb_poll_emit(&hb, 9999u, 0u, &zt, &snap) == 0);

    // Emits exactly once at 10,000 ms
    CHECK(tb376fc_audio_hb_poll_emit(&hb, 10000u, 1u, &zt, &snap) == 1);
    CHECK(snap.sid == 7u && snap.elapsed_sec == 10u);
    CHECK(snap.total_drop == 5u);  // trailing 10 zeros NOT falsely counted!
    CHECK(snap.ufln == 1u);
    CHECK(snap.zt_pub == 31u && snap.zt_def == 0u && snap.skew_ppm == 0);
    CHECK(snap.lead_min_ms == 80 && snap.lead_max_ms == 110);
    CHECK(snap.nz_pct == 86u);     // 95 / 110 * 100 = 86%
    CHECK(snap.prime_absorbed == 2u);

    // Must NOT re-emit inside [10000, 19999] ms
    CHECK(tb376fc_audio_hb_poll_emit(&hb, 10001u, 1u, &zt, &snap) == 0);
    CHECK(tb376fc_audio_hb_poll_emit(&hb, 19999u, 1u, &zt, &snap) == 0);

    // 10B. Window 2: Audio resumes -> prior 10 trailing zeros now resolve into total_drop = 15!
    //      Even if elapsed_ms jumps to 45,000 ms, emits AT MOST ONCE (no burst) & sets next_emit_ms = 50,000!
    tb376fc_audio_hb_observe_period(&hb, 1, 3360ull, 480ull); // lead = 60 ms
    zt.total_wraps_pub = 140u;
    zt.last_skew_ppm = -32;
    CHECK(tb376fc_audio_hb_poll_emit(&hb, 45000u, 1u, &zt, &snap) == 1);
    CHECK(snap.elapsed_sec == 45u && snap.total_drop == 15u);
    CHECK(snap.lead_min_ms == 60 && snap.lead_max_ms == 60 && snap.nz_pct == 100u);
    CHECK(snap.zt_pub == 140u && snap.skew_ppm == -32);
    CHECK(tb376fc_audio_hb_poll_emit(&hb, 45001u, 1u, &zt, &snap) == 0);
    CHECK(tb376fc_audio_hb_poll_emit(&hb, 49999u, 1u, &zt, &snap) == 0);

    // 10C. Stopped stream NEVER emits!
    tb376fc_audio_hb_stop(&hb);
    CHECK(tb376fc_audio_hb_poll_emit(&hb, 60000u, 1u, &zt, &snap) == 0);
}

// ============================================================================
// Suite 11: AUD-ZT-01 Live v6 Startup Bug Repro (Delayed FIFO Burst, AW88461
//           I2C Jitter Masking & One-Shot Wrap-#1 Calibration Fallback)
// ============================================================================
static void suite11_aud_zt_01_live_v6_startup_repro_and_wrap1_cal(void) {
    constexpr uint64_t kRingFrames = TB376FC_AUDIO_IO_BUFFER_FRAMES; // 15360 (320 ms)
    constexpr uint64_t kPeriodFrames = TB376FC_AUDIO_PERIOD_FRAMES;  // 480 (10 ms)
    constexpr uint64_t kIoCycle = 1024ull;                              // 21.33 ms CoreAudio cycle
    constexpr uint64_t kSafetyOffset = TB376FC_AUDIO_OUTPUT_SAFETY_OFFSET; // 2880 (60 ms)

    // 11A. Exact live v6 delayed-burst failure mode:
    //      Comp #1 arrives at t0 + 14.0 ms (old absorb_prime saw 14 >= 12 -> abs=0 and locked out!),
    //      followed by Comps #2..#6 burst-absorbed 10..20 ms early by persistent ADSP SPF FIFO,
    //      then steady 10.000 ms LPAIF cadence for 100+ wraps (33s) on BOTH 24 MHz and 19.2 MHz!
    const uint64_t tpfs[2] = { 500ull, 400ull };
    const uint32_t earlyBurstMsList[5] = { 10u, 12u, 15u, 18u, 20u };
    for (uint64_t tpf : tpfs) {
        auto usToTicks = [tpf](uint64_t us) -> uint64_t {
            return (us * 48ull * tpf) / 1000ull;
        };
        for (uint32_t earlyMs : earlyBurstMsList) {
            for (int batchedBurst = 0; batchedBurst <= 1; ++batchedBurst) {
                const uint64_t kT0 = usToTicks(10000000ull);
                volatile Tb376fcAudioIoAudio2EngineStatus st{};
                tb376fc_audio_zero_ts_reset(&st, kT0, 2ull);

                ExactAppleHalsIoClock hals{};
                hals.ringBufFrames = static_cast<double>(kRingFrames);
                hals.nominalTicksPerFrame = static_cast<double>(tpf);
                hals.update(st.sample_time, st.host_time, st.seed, kT0);

                Tb376fcAudioZeroTsState zt{};
                tb376fc_audio_zt_init(&zt, kT0, kRingFrames, kPeriodFrames, tpf);
                Tb376fcAudioHbState hb{};
                tb376fc_audio_hb_begin(&hb, 2u);

                // Build exact hardware completion schedule (us since t0):
                // idx 0 (Comp #1): +14.0 ms (defeated old absorb_prime!)
                // idx 1..5 (Comps #2..#6): burst-absorbed by ADSP FIFO pulling steady cadence `earlyMs` early!
                // Steady cadence for idx >= k: (idx + 1)*10000 - earlyMs*1000
                auto compTimeUs = [earlyMs, batchedBurst](uint32_t idx) -> uint64_t {
                    if (idx == 0u) return 14000ull;
                    const uint64_t steadyBase = (static_cast<uint64_t>(idx) + 1ull) * 10000ull;
                    const uint64_t earlyUs = static_cast<uint64_t>(earlyMs) * 1000ull;
                    if (steadyBase > earlyUs + 15000ull) {
                        return steadyBase - earlyUs;
                    }
                    // Comps #2..#3 burst right after Comp #1 (either batched at 15.0 ms or spaced 1.5 ms)
                    return batchedBurst ? 15000ull : (15000ull + static_cast<uint64_t>(idx - 1u) * 1500ull);
                };

                const uint64_t targetInFlight = TB376FC_T4_AUDIO_STEADY_PREFILL;
                uint64_t submitted = targetInFlight;
                uint64_t completed = 0ull;
                uint64_t engineStartCompleted = 0ull;
                uint64_t streamPeriodsConsumed = 0ull;
                uint64_t hwReadCursor = 0ull;
                uint64_t lastObsHwPlayed = 0ull;
                uint32_t primeSilentQuota = 0u;
                uint32_t compIdx = 0u;
                uint64_t nextCompUs = compTimeUs(0u);
                bool audioStarted = false;

                // CoreAudio IOThread (starts non-zero music at t = 150 ms, exact real-silicon ca_nz)
                uint64_t caWritten = 0ull;
                uint64_t nextCaTick = kT0;
                uint32_t overloads = 0u;
                uint32_t drops = 0u;
                uint64_t nowUs = 1000ull;
                uint32_t iter = 0u;
                while (nowUs <= 33000000ull) { // 33s (> 100 wraps!)
                    const uint64_t jitterUs = 100ull + ((iter * 29u) % 350u);
                    const uint64_t pollUs = nowUs + jitterUs;
                    const uint64_t pollTicks = kT0 + usToTicks(pollUs);

                    while (nextCaTick <= pollTicks) {
                        hals.update(st.sample_time, st.host_time, st.seed, nextCaTick);
                        const double head = hals.currentSampleAt(nextCaTick);
                        const uint64_t targetWrite = static_cast<uint64_t>(std::floor(head)) + kSafetyOffset + kIoCycle;
                        if (targetWrite > caWritten) {
                            caWritten = targetWrite;
                        }
                        nextCaTick += kIoCycle * tpf;
                    }

                    while (nextCompUs <= pollUs && completed < submitted) {
                        completed += 1ull;
                        compIdx += 1u;
                        nextCompUs = compTimeUs(compIdx);
                    }

                    const uint64_t accounted = engineStartCompleted + streamPeriodsConsumed;
                    const uint64_t newComps = (completed > accounted) ? (completed - accounted) : 0ull;
                    const bool dspRampReady = (pollUs >= 95000ull);
                    const int canAbsorb = (!audioStarted || !dspRampReady) ? 1 : 0;
                    uint64_t absorbNow = 0ull;
                    if (zt.last_wrap_index == 0ull && newComps > 0ull) {
                        const uint64_t curPlayed = streamPeriodsConsumed * kPeriodFrames;
                        absorbNow = tb376fc_audio_zt_absorb_startup(
                            &zt, curPlayed, newComps, pollTicks, canAbsorb);
                        if (absorbNow > 0ull) {
                            engineStartCompleted += absorbNow;
                            primeSilentQuota += static_cast<uint32_t>(absorbNow);
                            lastObsHwPlayed = curPlayed;
                        }
                    }

                    while (primeSilentQuota > 0u && (submitted - completed) < targetInFlight) {
                        primeSilentQuota -= 1u;
                        submitted += 1ull;
                    }
                    const bool allAbsorbedNow = (newComps > 0ull && absorbNow == newComps && primeSilentQuota == 0u);
                    if (zt.phase_aligned != 0u && !allAbsorbedNow) {
                        while ((submitted - completed) < targetInFlight) {
                            streamPeriodsConsumed += 1ull;
                            hwReadCursor += kPeriodFrames;
                            const bool caNz = (pollUs >= 150000ull && caWritten >= hwReadCursor);
                            if (caNz) audioStarted = true;
                            if (audioStarted) {
                                const int64_t leadFrames = static_cast<int64_t>(caWritten) - static_cast<int64_t>(hwReadCursor);
                                if (leadFrames < 0) {
                                    drops += 1u;
                                    overloads += 1u;
                                } else if (leadFrames > static_cast<int64_t>(kRingFrames - kIoCycle)) {
                                    overloads += 1u;
                                }
                            }
                            tb376fc_audio_hb_observe_period(&hb, caNz ? 1 : 0, caWritten, hwReadCursor);
                            submitted += 1ull;
                        }
                    }

                    const uint64_t hwPlayed = (completed >= engineStartCompleted)
                        ? ((completed - engineStartCompleted) * kPeriodFrames)
                        : 0ull;
                    CHECK(hwReadCursor == hwPlayed);
                    CHECK((submitted - completed) == targetInFlight);

                    if (zt.phase_aligned != 0u && !allAbsorbedNow && hwPlayed > lastObsHwPlayed) {
                        tb376fc_audio_zt_observe_period(&zt, hwPlayed, pollTicks);
                        lastObsHwPlayed = hwPlayed;
                    }
                    (void)tb376fc_audio_zero_ts_advance_ext(&st, &zt, hwPlayed, pollTicks + usToTicks(150ull), 2ull);

                    const bool inStartup = (zt.last_wrap_index == 0ull &&
                                            streamPeriodsConsumed < TB376FC_AUDIO_ZT_STARTUP_ALIGN_PERIODS &&
                                            zt.prime_absorbed < TB376FC_AUDIO_ZT_MAX_PRIME_ABSORB &&
                                            (!audioStarted || !dspRampReady));
                    nowUs += (zt.phase_aligned == 0u || inStartup) ? 1000ull : 2000ull;
                    iter += 1u;
                }

                CHECK(zt.prime_absorbed >= 1u && zt.prime_absorbed <= TB376FC_AUDIO_ZT_MAX_PRIME_ABSORB);
                CHECK(zt.wrap1_calibrated == 0u); // Layer 1 caught it cleanly BEFORE Wrap #1!
                CHECK(zt.total_wraps_pub >= 100u);
                CHECK(zt.total_defers == 0u);
                CHECK(zt.last_skew_ppm == 0);
                CHECK(hals.futureFaults == 0u && hals.discFaults == 0u);
                CHECK(hals.maxClkErrPct <= 0.05);
                CHECK(hals.maxClkErrPct == 0.0);
                CHECK(hals.maxJumpMs == 0.0);
                CHECK(overloads == 0u && drops == 0u && hb.total_drop == 0u);
            }
        }
    }

    // 11B. Live v6 AW88461 bit-bang I2C poll-jitter masking mode:
    //      True HW origin is -0.5 / -1.5 / -3.0 ms early, masked by +5.5 ms AW88461 I2C poll
    //      latency during 0..95 ms (so Comp #1 poll lands at 12.5..15.0 ms -> old abs=0!).
    //      Once aw_on finishes at 95 ms, clean 1 ms polling inside the startup window catches
    //      and absorbs 1 early completion BEFORE audio starts (150 ms) -> zt_def==0, 0.000% err!
    const uint32_t maskedEarlyUs[3] = { 500u, 1500u, 3000u };
    for (uint32_t earlyUs : maskedEarlyUs) {
        constexpr uint64_t kTpf = 500ull;
        const uint64_t kT0 = UINT64_C(240000000);
        volatile Tb376fcAudioIoAudio2EngineStatus st{};
        tb376fc_audio_zero_ts_reset(&st, kT0, 3ull);

        ExactAppleHalsIoClock hals{};
        hals.ringBufFrames = static_cast<double>(kRingFrames);
        hals.nominalTicksPerFrame = static_cast<double>(kTpf);
        hals.update(st.sample_time, st.host_time, st.seed, kT0);

        Tb376fcAudioZeroTsState zt{};
        tb376fc_audio_zt_init(&zt, kT0, kRingFrames, kPeriodFrames, kTpf);

        const uint64_t targetInFlight = TB376FC_T4_AUDIO_STEADY_PREFILL;
        uint64_t submitted = targetInFlight;
        uint64_t completed = 0ull;
        uint64_t engineStartCompleted = 0ull;
        uint64_t streamPeriodsConsumed = 0ull;
        uint64_t hwReadCursor = 0ull;
        uint64_t lastObsHwPlayed = 0ull;
        uint32_t primeSilentQuota = 0u;
        uint64_t nextCompUs = 10000ull - earlyUs;
        bool audioStarted = false;
        uint64_t caWritten = 0ull;
        uint64_t nextCaTick = kT0;
        uint32_t drops = 0u;

        for (uint64_t nowUs = 1000ull; nowUs <= 33000000ull; ) {
            // Simulate +5.5 ms AW88461 bit-bang I2C latency during 0..95 ms, then 0.25 ms clean!
            const uint64_t pollUs = nowUs + ((nowUs < 95000ull) ? 5500ull : 250ull);
            const uint64_t pollTicks = kT0 + pollUs * 24ull;

            while (nextCaTick <= pollTicks) {
                hals.update(st.sample_time, st.host_time, st.seed, nextCaTick);
                const double head = hals.currentSampleAt(nextCaTick);
                const uint64_t targetWrite = static_cast<uint64_t>(std::floor(head)) + kSafetyOffset + kIoCycle;
                if (targetWrite > caWritten) caWritten = targetWrite;
                nextCaTick += kIoCycle * kTpf;
            }
            while (nextCompUs <= pollUs && completed < submitted) {
                completed += 1ull;
                nextCompUs += 10000ull;
            }

            const uint64_t accounted = engineStartCompleted + streamPeriodsConsumed;
            const uint64_t newComps = (completed > accounted) ? (completed - accounted) : 0ull;
            const bool dspRampReady = (pollUs >= 95000ull);
            uint64_t absorbNow = 0ull;
            if (zt.last_wrap_index == 0ull && newComps > 0ull) {
                const uint64_t curPlayed = streamPeriodsConsumed * kPeriodFrames;
                absorbNow = tb376fc_audio_zt_absorb_startup(
                    &zt, curPlayed, newComps, pollTicks, (!audioStarted || !dspRampReady) ? 1 : 0);
                if (absorbNow > 0ull) {
                    engineStartCompleted += absorbNow;
                    primeSilentQuota += static_cast<uint32_t>(absorbNow);
                    lastObsHwPlayed = curPlayed;
                }
            }
            while (primeSilentQuota > 0u && (submitted - completed) < targetInFlight) {
                primeSilentQuota -= 1u;
                submitted += 1ull;
            }
            const bool allAbsorbedNow = (newComps > 0ull && absorbNow == newComps && primeSilentQuota == 0u);
            if (zt.phase_aligned != 0u && !allAbsorbedNow) {
                while ((submitted - completed) < targetInFlight) {
                    streamPeriodsConsumed += 1ull;
                    hwReadCursor += kPeriodFrames;
                    if (pollUs >= 150000ull && caWritten >= hwReadCursor) audioStarted = true;
                    if (audioStarted && caWritten < hwReadCursor) drops += 1u;
                    submitted += 1ull;
                }
            }
            const uint64_t hwPlayed = (completed >= engineStartCompleted)
                ? ((completed - engineStartCompleted) * kPeriodFrames)
                : 0ull;
            CHECK(hwReadCursor == hwPlayed);
            if (zt.phase_aligned != 0u && !allAbsorbedNow && hwPlayed > lastObsHwPlayed) {
                tb376fc_audio_zt_observe_period(&zt, hwPlayed, pollTicks);
                lastObsHwPlayed = hwPlayed;
            }
            (void)tb376fc_audio_zero_ts_advance_ext(&st, &zt, hwPlayed, pollTicks + 150ull * 24ull, 3ull);

            const bool inStartup = (zt.last_wrap_index == 0ull &&
                                    streamPeriodsConsumed < TB376FC_AUDIO_ZT_STARTUP_ALIGN_PERIODS &&
                                    (!audioStarted || !dspRampReady));
            nowUs += (nowUs < 95000ull) ? 5500ull : (inStartup ? 1000ull : 2000ull);
        }

        CHECK(zt.prime_absorbed == 1u);
        CHECK(zt.wrap1_calibrated == 0u);
        CHECK(zt.total_wraps_pub >= 100u);
        CHECK(zt.total_defers == 0u);
        CHECK(zt.last_skew_ppm == 0);
        CHECK(hals.futureFaults == 0u && hals.discFaults == 0u);
        CHECK(hals.maxClkErrPct == 0.0);
        CHECK(drops == 0u);
    }

    // 11C. Active-audio lock-out + Layer-2 one-shot Wrap-#1 calibration fallback:
    //      Once audioStarted && dspRampReady (can_absorb_now == 0), absorb_startup MUST return 0
    //      (NEVER inject silence into live music!). If an unabsorbed early shift still hits Wrap #1,
    //      Wrap #1 calibrates ONCE so zt_def == 0 across Wrap #1..100, next_ht > t0 strictly monotonic,
    //      and steady state locks cleanly back to 0 ppm deadband!
    {
        constexpr uint64_t kTpf = 500ull;
        const uint64_t kT0 = UINT64_C(240000000);
        const uint32_t unabsorbedEarlyUs[3] = { 1500u, 8000u, 15000u };
        for (uint32_t earlyUs : unabsorbedEarlyUs) {
            volatile Tb376fcAudioIoAudio2EngineStatus st{};
            tb376fc_audio_zero_ts_reset(&st, kT0, 4ull);
            Tb376fcAudioZeroTsState zt{};
            tb376fc_audio_zt_init(&zt, kT0, kRingFrames, kPeriodFrames, kTpf);

            // Prove active-audio lock-out (can_absorb_now == 0 -> 0 absorbed, never injects silence!)
            CHECK(tb376fc_audio_zt_absorb_startup(&zt, 4800ull, 2ull, kT0 + 50000ull * 24ull, 0) == 0ull);
            CHECK(zt.prime_absorbed == 0u && zt.phase_aligned == 1u);

            ExactAppleHalsIoClock hals{};
            hals.ringBufFrames = static_cast<double>(kRingFrames);
            hals.nominalTicksPerFrame = static_cast<double>(kTpf);
            hals.update(st.sample_time, st.host_time, st.seed, kT0);

            uint64_t prevHt = kT0;
            for (uint64_t p = 1ull; p <= 3200ull; ++p) { // 100 wraps = 32s
                const uint64_t hwFrames = p * kPeriodFrames;
                const uint64_t hwTimeUs = p * 10000ull - earlyUs;
                const uint64_t pollTicks = kT0 + (hwTimeUs + 150ull) * 24ull;
                tb376fc_audio_zt_observe_period(&zt, hwFrames, pollTicks);
                const bool pub = tb376fc_audio_zero_ts_advance_ext(&st, &zt, hwFrames, pollTicks, 4ull);
                if ((hwFrames % kRingFrames) == 0ull) {
                    CHECK(pub);
                    CHECK(st.host_time > prevHt);
                    CHECK(st.host_time <= pollTicks);
                    prevHt = st.host_time;
                    hals.update(st.sample_time, st.host_time, st.seed, pollTicks);
                }
            }
            CHECK(zt.wrap1_calibrated == 1u);
            CHECK(zt.total_wraps_pub == 100u);
            CHECK(zt.total_defers == 0u);
            CHECK(zt.last_skew_ppm == 0);
            CHECK(hals.futureFaults == 0u && hals.discFaults == 0u);

            // Verify heartbeat reports cal=1 cleanly
            Tb376fcAudioHbState hb{};
            Tb376fcAudioHbSnapshot snap{};
            tb376fc_audio_hb_begin(&hb, 9u);
            tb376fc_audio_hb_observe_period(&hb, 1, 4800ull, 480ull);
            CHECK(tb376fc_audio_hb_poll_emit(&hb, 10000u, 0u, &zt, &snap) == 1);
            CHECK(snap.wrap1_calibrated == 1u && snap.zt_def == 0u && snap.zt_pub == 100u);
        }

        // Verify Wrap-#1 calibration respects safe <= 30 ms clamp & strict monotonicity even on 50 ms anomaly!
        Tb376fcAudioZeroTsState ztClamp{};
        Tb376fcAudioZeroTsStepOut out{};
        tb376fc_audio_zt_init(&ztClamp, kT0, kRingFrames, kPeriodFrames, kTpf);
        const uint64_t extremeNow = kT0 + (320000ull - 50000ull) * 24ull; // 50 ms early
        tb376fc_audio_zt_observe_period(&ztClamp, kRingFrames, extremeNow);
        tb376fc_audio_zt_step(&ztClamp, kRingFrames, extremeNow, &out);
        // Clamped at 30 ms max pull -> next_ht = t0 + 290 ms > extremeNow (270 ms), safely deferred!
        CHECK(out.should_publish == 0u && out.deferred == 1u);
        // Once wall-clock reaches t0 + 290 ms, publishes strictly monotonic next_ht == t0 + 290 ms > t0!
        const uint64_t readyNow = kT0 + 290000ull * 24ull;
        tb376fc_audio_zt_step(&ztClamp, kRingFrames, readyNow, &out);
        CHECK(out.should_publish == 1u && out.wrap1_calibrated == 1u);
        CHECK(out.next_host_time == readyNow && out.next_host_time > kT0);
    }

    // 11D. Rapid stopIO -> startIO with leftover in-flight=7 (> target=6) + hw_mute=1 parity:
    //      Excess in-flight buffer absorbed by engineStartCompleted without desyncing accountedComp!
    {
        constexpr uint64_t kTpf = 500ull;
        const uint64_t kT0 = UINT64_C(240000000);
        volatile Tb376fcAudioIoAudio2EngineStatus st{};
        tb376fc_audio_zero_ts_reset(&st, kT0, 5ull);
        Tb376fcAudioZeroTsState zt{};
        tb376fc_audio_zt_init(&zt, kT0, kRingFrames, kPeriodFrames, kTpf);

        const uint64_t targetInFlight = TB376FC_T4_AUDIO_STEADY_PREFILL; // 6
        uint64_t completed = 100ull;
        uint64_t submitted = 107ull; // 7 leftover in-flight from aborted stopIO drain!
        uint64_t engineStartCompleted = submitted - targetInFlight; // 101
        uint64_t streamPeriodsConsumed = 0ull;
        uint64_t hwReadCursor = 0ull;
        uint64_t lastObsHwPlayed = 0ull;
        uint32_t primeSilentQuota = 0u;

        // First leftover completion at +2 ms (brings in-flight 7 -> 6), then +12 ms, +14 ms (early burst!), +24 ms...
        const uint64_t burstUs[4] = { 2000ull, 13000ull, 15000ull, 25000ull };
        uint32_t bi = 0u;
        uint64_t nextCompUs = burstUs[0];
        for (uint64_t nowUs = 1000ull; nowUs <= 3500000ull; nowUs += 1000ull) {
            while (nextCompUs <= nowUs && completed < submitted) {
                completed += 1ull;
                bi += 1u;
                nextCompUs = (bi < 4u) ? burstUs[bi] : (25000ull + static_cast<uint64_t>(bi - 3u) * 10000ull);
            }
            const uint64_t pollTicks = kT0 + nowUs * 24ull;
            const uint64_t accounted = engineStartCompleted + streamPeriodsConsumed;
            const uint64_t newComps = (completed > accounted) ? (completed - accounted) : 0ull;
            uint64_t absorbNow = 0ull;
            if (zt.last_wrap_index == 0ull && newComps > 0ull) {
                const uint64_t curPlayed = streamPeriodsConsumed * kPeriodFrames;
                absorbNow = tb376fc_audio_zt_absorb_startup(&zt, curPlayed, newComps, pollTicks, (nowUs < 150000ull) ? 1 : 0);
                if (absorbNow > 0ull) {
                    engineStartCompleted += absorbNow;
                    primeSilentQuota += static_cast<uint32_t>(absorbNow);
                    lastObsHwPlayed = curPlayed;
                }
            }
            while (primeSilentQuota > 0u && (submitted - completed) < targetInFlight) {
                primeSilentQuota -= 1u;
                submitted += 1ull;
            }
            const bool allAbsorbedNow = (newComps > 0ull && absorbNow == newComps && primeSilentQuota == 0u);
            if (zt.phase_aligned != 0u && !allAbsorbedNow) {
                while ((submitted - completed) < targetInFlight) {
                    streamPeriodsConsumed += 1ull;
                    hwReadCursor += kPeriodFrames;
                    submitted += 1ull;
                }
            }
            const uint64_t hwPlayed = (completed >= engineStartCompleted)
                ? ((completed - engineStartCompleted) * kPeriodFrames)
                : 0ull;
            CHECK(hwReadCursor == hwPlayed);
            if (zt.phase_aligned != 0u && !allAbsorbedNow && hwPlayed > lastObsHwPlayed) {
                tb376fc_audio_zt_observe_period(&zt, hwPlayed, pollTicks);
                lastObsHwPlayed = hwPlayed;
            }
            (void)tb376fc_audio_zero_ts_advance_ext(&st, &zt, hwPlayed, pollTicks + 150ull * 24ull, 5ull);
        }
        CHECK(zt.prime_absorbed == 1u && zt.wrap1_calibrated == 0u);
        CHECK(zt.total_wraps_pub == 10u && zt.total_defers == 0u && zt.last_skew_ppm == 0);
    }
}

// ============================================================================
// Suite 12: v8 Audio Startup Stutter/Speedup Fixes (Output Latency Parity,
//           Widened [1, 20] ms 0-ppm Deadband & One-Shot Startup Trace)
// ============================================================================
static void suite12_v8_startup_trace_latency_and_deadband(void) {
    // 12A. Device geometry & latency parity with STEADY_PREFILL=6 (6*480 + 480 = 3360 = 70 ms)
    CHECK(TB376FC_T4_AUDIO_STEADY_PREFILL == 6u);
    CHECK(TB376FC_AUDIO_PERIOD_FRAMES == 480u);
    CHECK(TB376FC_T4_AUDIO_OUTPUT_LATENCY == (TB376FC_T4_AUDIO_STEADY_PREFILL + 1u) * TB376FC_AUDIO_PERIOD_FRAMES);
    CHECK(TB376FC_T4_AUDIO_OUTPUT_LATENCY == 3360u);
    CHECK(TB376FC_AUDIO_OUTPUT_SAFETY_OFFSET == 2880u);
    CHECK(TB376FC_AUDIO_IO_BUFFER_FRAMES == 15360u);
    CHECK(TB376FC_AUDIO_ZT_DEADBAND_LO_FRAMES == 48ull);
    CHECK(TB376FC_AUDIO_ZT_DEADBAND_HI_FRAMES == 960ull);

    // 12B. Widened [1, 20] ms deadband: startup wake/absorb margins of 14..19.5 ms
    //      MUST hold exact 0 ppm (0 slew, 0 deferrals, 0.000% HALS_IOClock error) from Wrap #1..20!
    //      Meanwhile, a genuine +25 ms constant offset (> 20 ms) MUST gently slew back into deadband.
    {
        const uint64_t tpfs[2] = { 500ull, 400ull };
        const uint32_t deadbandMarginsUs[4] = { 13500u, 15000u, 18000u, 19500u };
        for (uint64_t tpf : tpfs) {
            auto usToTicks = [tpf](uint64_t us) -> uint64_t {
                return (us * 48ull * tpf) / 1000ull;
            };
            const uint64_t kT0 = usToTicks(10000000ull);
            for (uint32_t marginUs : deadbandMarginsUs) {
                volatile Tb376fcAudioIoAudio2EngineStatus st{};
                tb376fc_audio_zero_ts_reset(&st, kT0, 11ull);

                ExactAppleHalsIoClock hals{};
                hals.ringBufFrames = static_cast<double>(TB376FC_AUDIO_IO_BUFFER_FRAMES);
                hals.nominalTicksPerFrame = static_cast<double>(tpf);
                hals.update(st.sample_time, st.host_time, st.seed, kT0);

                Tb376fcAudioZeroTsState zt{};
                tb376fc_audio_zt_init(
                    &zt, kT0, TB376FC_AUDIO_IO_BUFFER_FRAMES,
                    TB376FC_AUDIO_PERIOD_FRAMES, tpf);

                for (uint64_t w = 1ull; w <= 20ull; ++w) {
                    const uint64_t hwFrames = w * TB376FC_AUDIO_IO_BUFFER_FRAMES;
                    const uint64_t pollTicks = kT0 + hwFrames * tpf + usToTicks(marginUs);
                    tb376fc_audio_zt_observe_period(&zt, hwFrames, pollTicks);
                    CHECK(tb376fc_audio_zero_ts_advance_ext(&st, &zt, hwFrames, pollTicks, 11ull));
                    hals.update(st.sample_time, st.host_time, st.seed, pollTicks);
                    CHECK(zt.last_skew_ppm == 0);
                    CHECK(zt.last_wrap_dh_ticks == TB376FC_AUDIO_IO_BUFFER_FRAMES * tpf);
                    CHECK(zt.last_obs_margin_us == static_cast<int32_t>(marginUs));
                }
                CHECK(zt.total_wraps_pub == 20u && zt.total_defers == 0u);
                CHECK(hals.futureFaults == 0u && hals.discFaults == 0u);
                CHECK(hals.maxClkErrPct == 0.0 && hals.maxJumpMs == 0.0);
            }

            // Genuine +25 ms offset (> 20 ms deadband) MUST engage gentle <= 100 ppm slow tracking!
            {
                Tb376fcAudioZeroTsState zt{};
                Tb376fcAudioZeroTsStepOut out{};
                tb376fc_audio_zt_init(
                    &zt, kT0, TB376FC_AUDIO_IO_BUFFER_FRAMES,
                    TB376FC_AUDIO_PERIOD_FRAMES, tpf);
                const uint64_t hwFrames = TB376FC_AUDIO_IO_BUFFER_FRAMES;
                const uint64_t pollTicks = kT0 + hwFrames * tpf + usToTicks(25000ull);
                tb376fc_audio_zt_observe_period(&zt, hwFrames, pollTicks);
                tb376fc_audio_zt_step(&zt, hwFrames, pollTicks, &out);
                CHECK(out.should_publish == 1u && out.deferred == 0u);
                CHECK(out.skew_ppm < 0 && out.skew_ppm >= -100);
                CHECK(zt.last_obs_margin_us == 25000);
            }
        }
    }

    // 12C. One-shot Startup Trace (st1/st2/st3) end-to-end simulation @ 24 MHz & 19.2 MHz:
    //      Verifies overflow-safe ticks->us, wake_delay_us, first 8 ADSP completion dt_us + abs_mask
    //      + batched completions (batch_max), exact mid-period ca_first_nz_frame/ca_first_outpos,
    //      CoreAudio output_position write cadence (wr_updates_2s / wr_max_gap_ms), and Wraps #1..#6!
    {
        const uint64_t tpfs[2] = { 500ull, 400ull };
        for (uint64_t tpf : tpfs) {
            auto usToTicks = [tpf](uint64_t us) -> uint64_t {
                return (us * 48ull * tpf) / 1000ull;
            };
            // Overflow-safe large-delta saturation & exact microsecond conversion
            CHECK(tb376fc_audio_st_ticks_to_us(0ull, tpf) == 0u);
            CHECK(tb376fc_audio_st_ticks_to_us(usToTicks(12345ull), tpf) == 12345u);
            CHECK(tb376fc_audio_st_ticks_to_us(usToTicks(320000ull), tpf) == 320000u);
            CHECK(tb376fc_audio_st_ticks_to_us(UINT64_C(0xffffffffffffffff), tpf) == UINT32_C(0xffffffff));

            const uint64_t kT0 = usToTicks(58300000ull);
            Tb376fcAudioStartupTrace tr{};
            tb376fc_audio_st_begin(
                &tr, 8u, kT0, tpf,
                TB376FC_AUDIO_IO_BUFFER_FRAMES,
                TB376FC_AUDIO_OUTPUT_SAFETY_OFFSET,
                TB376FC_T4_AUDIO_OUTPUT_LATENCY);
            CHECK(tr.active == 1u && tr.logged == 0u);
            CHECK(tr.ca_first_nz_frame == TB376FC_AUDIO_ST_INVALID_FRAME);
            CHECK(tr.ring_frames == 15360u && tr.safety_offset == 2880u && tr.out_latency == 3360u);

            // Worker wakes 1.2 ms after startIO, prefill takes 0.8 ms -> prefillDone at +2.0 ms
            tb376fc_audio_st_note_wake(&tr, kT0 + usToTicks(1200ull), kT0 + usToTicks(2000ull));
            CHECK(tr.wake_delay_us == 1200u);

            // First 8 ADSP completions:
            //   c0: +3.5 ms (dt=1500 us from prefillDone), absorbed!
            //   c1+c2: batched (2 comps in one poll) at +14.0 ms (dt=10500 us, 0 us), 1 absorbed!
            //   c3..c7: steady 10000 us cadence, none absorbed!
            tb376fc_audio_st_note_comps(&tr, 1ull, 1ull, kT0 + usToTicks(3500ull));
            tb376fc_audio_st_note_comps(&tr, 2ull, 1ull, kT0 + usToTicks(14000ull));
            for (uint32_t i = 0u; i < 5u; ++i) {
                tb376fc_audio_st_note_comps(&tr, 1ull, 0ull, kT0 + usToTicks(24000ull + i * 10000ull));
            }
            // Extra completion #9 must NOT overwrite comp_dt_us[0..7], but CAN still update batch_max!
            tb376fc_audio_st_note_comps(&tr, 3ull, 0ull, kT0 + usToTicks(74000ull));
            CHECK(tr.comp_count == TB376FC_AUDIO_ST_MAX_COMPS);
            CHECK(tr.comp_dt_us[0] == 1500u);
            CHECK(tr.comp_dt_us[1] == 10500u);
            CHECK(tr.comp_dt_us[2] == 0u);
            CHECK(tr.comp_dt_us[3] == 10000u);
            CHECK(tr.comp_dt_us[7] == 10000u);
            CHECK(tr.abs_mask == 0x3u); // bits 0 and 1 set!
            CHECK(tr.batch_max == 3u);

            // First non-zero sample lands at frame 7312 (mid-period 15 + 112 frames), outpos=12480
            tb376fc_audio_st_note_first_nz(&tr, 7312ull, 12480ull);
            // Subsequent call MUST be ignored (first-hit latch!)
            tb376fc_audio_st_note_first_nz(&tr, 9999ull, 20000ull);
            CHECK(tr.ca_first_nz_frame == 7312u && tr.ca_first_outpos == 12480u);

            // CoreAudio output_position cadence (first update at +20ms, +21ms normal, +48ms stall, +21ms normal)
            tb376fc_audio_st_note_outpos(&tr, 3904ull, kT0 + usToTicks(20000ull));
            tb376fc_audio_st_note_outpos(&tr, 3904ull, kT0 + usToTicks(30000ull)); // unchanged -> ignored!
            tb376fc_audio_st_note_outpos(&tr, 4928ull, kT0 + usToTicks(41000ull)); // gap 21 ms
            tb376fc_audio_st_note_outpos(&tr, 5952ull, kT0 + usToTicks(89000ull)); // gap 48 ms!
            tb376fc_audio_st_note_outpos(&tr, 6976ull, kT0 + usToTicks(110000ull)); // gap 21 ms
            CHECK(tr.wr_updates_2s == 4u && tr.wr_max_gap_ms == 48u);

            // Wraps #1..#7: first 6 recorded, #7 safely ignored (bounded array!)
            Tb376fcAudioZeroTsState zt{};
            Tb376fcAudioZeroTsStepOut out{};
            tb376fc_audio_zt_init(
                &zt, kT0, TB376FC_AUDIO_IO_BUFFER_FRAMES,
                TB376FC_AUDIO_PERIOD_FRAMES, tpf);
            for (uint64_t w = 1ull; w <= 7ull; ++w) {
                const uint64_t hwF = w * TB376FC_AUDIO_IO_BUFFER_FRAMES;
                const uint64_t pollT = kT0 + hwF * tpf + usToTicks(5500ull);
                tb376fc_audio_zt_observe_period(&zt, hwF, pollT);
                tb376fc_audio_zt_step(&zt, hwF, pollT, &out);
                CHECK(out.should_publish == 1u);
                tb376fc_audio_st_note_wrap(&tr, &zt, hwF + 480ull, hwF + 5280ull);
            }
            CHECK(tr.wrap_count == TB376FC_AUDIO_ST_MAX_WRAPS);
            for (uint32_t i = 0u; i < TB376FC_AUDIO_ST_MAX_WRAPS; ++i) {
                CHECK(tr.wraps[i].sample_time == (i + 1u) * 15360u);
                CHECK(tr.wraps[i].delta_host_us == 320000u);
                CHECK(tr.wraps[i].obs_margin_us == 5500);
                CHECK(tr.wraps[i].read_idx == 480u);
                CHECK(tr.wraps[i].lead_frames == 4800);
            }

            // 12D. Rapid session reset clears ALL startup trace state cleanly (0 bleed!)
            tr.logged = 1u;
            tb376fc_audio_st_note_comps(&tr, 9ull, 0ull, kT0 + usToTicks(2500000ull));
            CHECK(tr.batch_max == 3u); // once logged==1, no further mutations!
            tb376fc_audio_st_begin(&tr, 9u, kT0 + usToTicks(3000000ull), tpf, 15360u, 2880u, 3360u);
            CHECK(tr.sid == 9u && tr.comp_count == 0u && tr.wrap_count == 0u && tr.abs_mask == 0u);
            CHECK(tr.batch_max == 0u && tr.wr_updates_2s == 0u && tr.wr_max_gap_ms == 0u);
            CHECK(tr.ca_first_nz_frame == TB376FC_AUDIO_ST_INVALID_FRAME && tr.logged == 0u);
        }
    }
}

// ============================================================================
// Suite 13: v9 Per-Chip Paced AW88461 Unmute + 5s PCM/256-Period AUDT Tap
// ============================================================================
static void suite13_v9_paced_aw_unmute_and_audt_tap(void) {
    // 13A. Per-chip paced AW88461 unmute: ironclad hw_mute=1 (0 I2C writes!)
    {
        MockAwQuadBus bus{};
        Tb376fcAudioHwOps ops{};
        Tb376fcAudioAwState aw{};
        initMockAwQuad(&bus, &ops, &aw, true);
        const uint32_t preWr = bus.writeCount;
        const uint32_t preRd = bus.readCount;
        uint32_t phase = TB376FC_AUDIO_AW_UNMUTE_IDLE;
        uint32_t tries = 0u, substep = 0u, waitUs = 999u;
        CHECK(tb376fc_audio_aw_power_on_step_paced(
                  &ops, &aw, 98u, &phase, &tries, &substep, &waitUs) == TB376FC_AUDIO_OK);
        CHECK(phase == TB376FC_AUDIO_AW_UNMUTE_DONE && substep == 0u && waitUs == 0u);
        CHECK(!aw.powered_on && aw.muted && aw.volume_pct == 0u);
        CHECK(bus.writeCount == preWr && bus.readCount == preRd);
    }

    // 13B. Per-chip paced AW88461 unmute: strictly <= 2 I2C xfers per call (1 chip/call!),
    //      lagging ch3 PLL + lagging ch2 Boost, final exact 0x7250 on all 4 amps!
    {
        MockAwQuadBus bus{};
        Tb376fcAudioHwOps ops{};
        Tb376fcAudioAwState aw{};
        initMockAwQuad(&bus, &ops, &aw, false);
        bus.pllLockAfterReads[0] = 1u;
        bus.pllLockAfterReads[1] = 1u;
        bus.pllLockAfterReads[2] = 1u;
        bus.pllLockAfterReads[3] = 3u; // ch3 lags 2 retries!
        bus.boostLockAfterReads[0] = 4u;
        bus.boostLockAfterReads[1] = 4u;
        bus.boostLockAfterReads[2] = 6u; // ch2 lags 2 retries!
        bus.boostLockAfterReads[3] = 4u;

        uint32_t phase = TB376FC_AUDIO_AW_UNMUTE_IDLE;
        uint32_t tries = 0u, substep = 0u, waitUs = 0u;
        uint32_t steps = 0u;
        uint32_t maxOpsPerCall = 0u;
        while (phase < TB376FC_AUDIO_AW_UNMUTE_DONE && steps < 64u) {
            const uint32_t before = bus.writeCount + bus.readCount;
            CHECK(tb376fc_audio_aw_power_on_step_paced(
                      &ops, &aw, 98u, &phase, &tries, &substep, &waitUs) == TB376FC_AUDIO_OK);
            const uint32_t delta = (bus.writeCount + bus.readCount) - before;
            if (delta > maxOpsPerCall) maxOpsPerCall = delta;
            steps++;
        }
        CHECK(phase == TB376FC_AUDIO_AW_UNMUTE_DONE && substep == 0u);
        CHECK(maxOpsPerCall <= 2u); // At most 1 SYSCTRL + 1 SYSCTRL2 write per step (vs 12 in unpaced!)
        CHECK(aw.powered_on && !aw.muted && aw.volume_pct == 98u);
        for (uint32_t c = 0u; c < 4u; ++c) {
            CHECK(bus.regs[c][TB376FC_AUDIO_AW_REG_SYSCTRL] == 0x7250u);
        }
    }

    // 13C. Partial verified_mask (0x05 = ch0 & ch2 only): skips unverified chips cleanly!
    {
        MockAwQuadBus bus{};
        Tb376fcAudioHwOps ops{};
        Tb376fcAudioAwState aw{};
        initMockAwQuad(&bus, &ops, &aw, false);
        aw.verified_mask = 0x05u;
        const uint16_t initCh1 = bus.regs[1][TB376FC_AUDIO_AW_REG_SYSCTRL];
        const uint16_t initCh3 = bus.regs[3][TB376FC_AUDIO_AW_REG_SYSCTRL];
        uint32_t phase = TB376FC_AUDIO_AW_UNMUTE_IDLE;
        uint32_t tries = 0u, substep = 0u, waitUs = 0u;
        for (uint32_t s = 0u; s < 32u && phase < TB376FC_AUDIO_AW_UNMUTE_DONE; ++s) {
            CHECK(tb376fc_audio_aw_power_on_step_paced(
                      &ops, &aw, 98u, &phase, &tries, &substep, &waitUs) == TB376FC_AUDIO_OK);
        }
        CHECK(phase == TB376FC_AUDIO_AW_UNMUTE_DONE);
        CHECK(bus.regs[0][TB376FC_AUDIO_AW_REG_SYSCTRL] == 0x7250u);
        CHECK(bus.regs[2][TB376FC_AUDIO_AW_REG_SYSCTRL] == 0x7250u);
        CHECK(bus.regs[1][TB376FC_AUDIO_AW_REG_SYSCTRL] == initCh1);
        CHECK(bus.regs[3][TB376FC_AUDIO_AW_REG_SYSCTRL] == initCh3);
    }

    // 13D. Tb376fcAudioTap: 256-period timeline + 5.0s 8 kHz boxcar mono PCM + CRC-32!
    {
        static_assert(sizeof(Tb376fcAudioTapPeriodRec) == 16u, "PeriodRec must be 16 B");
        static_assert(TB376FC_AUDIO_TAP_MAX_SERIAL_BYTES == 84160u, "Max AUDT size must be 84160 B");

        auto tap = std::make_unique<Tb376fcAudioTap>();
        std::memset(tap.get(), 0, sizeof(*tap));

        const uint64_t t0 = 500000000ull;
        const uint64_t tpf = 500ull; // 24 MHz
        tb376fc_audio_tap_begin(
            tap.get(), 2u, t0, tpf, 480u, 15360u, 2880u, 3360u, 0u, 0u);
        CHECK(tb376fc_audio_tap_needs_work(tap.get()) == 1);

        // Render a 440 Hz tone at -18 dBFS via live tone generator
        Tb376fcAudioToneGen gen{};
        tb376fc_audio_tone_init(&gen, 440u, TB376FC_AUDIO_S24_CHIME_MINUS18DB, 6000u, false);
        std::vector<int32_t> zeroBuf(480u * 4u, 0);
        std::vector<int32_t> tdmBuf(480u * 4u, 0);
        std::vector<int32_t> rawBuf(480u * 4u, 0);

        uint64_t readCursor = 0ull;
        // 15 silent periods BEFORE ca_nz (matches live sid=2 caz=15)
        for (uint32_t p = 0u; p < 15u; ++p) {
            readCursor += 480ull;
            const uint64_t nowT = t0 + static_cast<uint64_t>(p + 1u) * 480ull * tpf;
            tb376fc_audio_tap_record_period(
                tap.get(), zeroBuf.data(), zeroBuf.data(), 480u, nowT,
                1u, 5u, readCursor + 5100ull, readCursor, 0,
                TB376FC_AUDIO_TAP_FLAG_DSP_READY | TB376FC_AUDIO_TAP_FLAG_AW_ON, 1u, 0u);
        }
        CHECK(tap->tl_count == 15u && tap->pcm_count == 0u && tap->pcm_started == 0u);

        // 510 active periods (5.10 s -> caps cleanly at 256 timeline + 40,000 PCM samples!)
        for (uint32_t p = 0u; p < 510u; ++p) {
            (void)tb376fc_audio_tone_render_tdm32(&gen, nullptr, tdmBuf.data(), 480u);
            std::memcpy(rawBuf.data(), tdmBuf.data(), tdmBuf.size() * sizeof(int32_t));
            if (p == 0u) {
                // Inject 129 leading zeros on period 15 to verify ca_first_nz_frame == 7329!
                std::memset(rawBuf.data(), 0, 129u * 4u * sizeof(int32_t));
            }
            readCursor += 480ull;
            const uint64_t nowT = t0 + static_cast<uint64_t>(15u + p + 1u) * 480ull * tpf;
            tb376fc_audio_tap_record_period(
                tap.get(), tdmBuf.data(), rawBuf.data(), 480u, nowT,
                (p == 0u) ? 2u : 1u, (p == 0u) ? 4u : 5u,
                readCursor + 5100ull, readCursor, 1,
                TB376FC_AUDIO_TAP_FLAG_DSP_READY | TB376FC_AUDIO_TAP_FLAG_AW_ON, 1u, 0u);
            if (p == 16u) {
                tb376fc_audio_tap_mark_last_wrap(tap.get());
            }
        }
        CHECK(tap->tl_count == TB376FC_AUDIO_TAP_TIMELINE_CAP);
        CHECK(tap->pcm_count == TB376FC_AUDIO_TAP_PCM_CAP_SAMPLES);
        CHECK(tap->pcm_started == 1u);
        CHECK(tap->ca_first_nz_frame == 7329u);
        CHECK(tap->ca_first_outpos == 7680u + 5100u);
        CHECK(tb376fc_audio_tap_needs_work(tap.get()) == 0);
        CHECK((tap->timeline[15u + 16u].flags & TB376FC_AUDIO_TAP_FLAG_ZT_WRAP) != 0u);
        CHECK(tap->timeline[15u].comp_batch == 2u && tap->timeline[15u].in_flight == 4u);
        CHECK(tap->timeline[15u].lead_frames == 5100);
        CHECK(tap->timeline[15u].period_zero_samps == 129u);
        CHECK(tap->timeline[25u].period_zero_samps == 0u);
        CHECK(tap->timeline[25u].period_rms_u16 > 2000u && tap->timeline[25u].period_rms_u16 < 4000u);

        // Verify 440 Hz tone zero-crossings in 8 kHz decimated PCM (~880 crossings/sec -> 440 Hz!)
        uint32_t zc = 0u;
        for (uint32_t i = 1000u; i < 9000u; ++i) {
            if ((tap->pcm8k[i - 1u] <= 0 && tap->pcm8k[i] > 0) ||
                (tap->pcm8k[i - 1u] >= 0 && tap->pcm8k[i] < 0)) {
                zc += 1u;
            }
        }
        // 1.0 s window @ 440 Hz -> ~880 zero-crossings (allow +/- 12)
        CHECK(zc >= 868u && zc <= 892u);

        // Stop keeps captured data intact for post-playback 0x8C pull!
        tb376fc_audio_tap_stop(tap.get());
        CHECK(tap->active == 0u && tap->valid == 1u);

        std::vector<uint8_t> ser(TB376FC_AUDIO_TAP_PULL_BUF_CAP, 0u);
        // Undersized cap rejected cleanly
        CHECK(tb376fc_audio_tap_serialize(tap.get(), ser.data(), 1024u) == 0u);
        // Full serialization matches exact 84,160 B + CRC-32!
        const uint32_t tot = tb376fc_audio_tap_serialize(tap.get(), ser.data(), static_cast<uint32_t>(ser.size()));
        CHECK(tot == TB376FC_AUDIO_TAP_MAX_SERIAL_BYTES);
        CHECK(std::memcmp(ser.data(), "AUDT", 4u) == 0);
        uint32_t wireCrc = static_cast<uint32_t>(ser[0x3Cu]) |
                           (static_cast<uint32_t>(ser[0x3Du]) << 8u) |
                           (static_cast<uint32_t>(ser[0x3Eu]) << 16u) |
                           (static_cast<uint32_t>(ser[0x3Fu]) << 24u);
        uint32_t calcCrc = 0xffffffffu;
        calcCrc = tb376fc_audio_tap_crc32_update(calcCrc, ser.data(), 0x3Cu);
        calcCrc = tb376fc_audio_tap_crc32_update(calcCrc, ser.data() + 64u, tot - 64u);
        CHECK((calcCrc ^ 0xffffffffu) == wireCrc);
    }
}

// ============================================================================
// Suite 14: Downstream SPF Quiesce/Resume, DONE_V2 Diag, p256..512, AW88461 Order
// ============================================================================
namespace {

struct MockAdspGlinkLoop {
    Tb376fcIpc2GlinkDesc hostDesc{};
    Tb376fcIpc2GlinkDesc dspDesc{};
    uint8_t h2dRing[8192]{};
    uint8_t d2hRing[8192]{};
    Tb376fcIpc2GlinkTransport host{};
    Tb376fcIpc2GlinkTransport dsp{};
    Tb376fcIpc2MmioOps hostOps{};
    Tb376fcIpc2MmioOps dspOps{};
    uint16_t hostLcid{0u};
    uint16_t dspLcid{1u};
    std::vector<uint32_t> rxOpcodes;
    std::vector<uint32_t> rxTokens;
    std::vector<uint32_t> rxSgCounts;
    bool failStop2Sg{false};
    bool failStopAll{false};
    bool failFlush{false};
    bool failStart2Sg{false};
    bool failStartPlaybackSg{false};
    bool failStartTdmSg{false};
    uint32_t nextDoneStatus{0u};
    bool deferDataDone{false};
    std::vector<uint32_t> pendingDataTokens;

    static int noopRead32(void *, uint64_t, uint32_t *out) {
        if (out) *out = 0u;
        return 0;
    }
    static void noopDsb(void *) {}
    static void hostUdelay(void *ctx, uint32_t) {
        auto *m = static_cast<MockAdspGlinkLoop *>(ctx);
        if (m) m->serviceDsp();
    }
    static int hostDoorbellWrite32(void *ctx, uint64_t, uint32_t) {
        auto *m = static_cast<MockAdspGlinkLoop *>(ctx);
        if (m) m->serviceDsp();
        return 0;
    }
    static int dspDoorbellWrite32(void *, uint64_t, uint32_t) { return 0; }

    void init() {
        std::memset(&hostDesc, 0, sizeof(hostDesc));
        std::memset(&dspDesc, 0, sizeof(dspDesc));
        hostOps = {};
        hostOps.ctx = this;
        hostOps.read32 = noopRead32;
        hostOps.write32 = hostDoorbellWrite32;
        hostOps.dsb = noopDsb;
        hostOps.udelay = hostUdelay;

        dspOps = {};
        dspOps.ctx = this;
        dspOps.read32 = noopRead32;
        dspOps.write32 = dspDoorbellWrite32;
        dspOps.dsb = noopDsb;

        CHECK(tb376fc_ipc2_glink_init_rings(
                  &host, &hostDesc, h2dRing, sizeof(h2dRing), d2hRing, sizeof(d2hRing),
                  &hostOps, 2u, 0u, 0u, false) == TB376FC_IPC2_OK);
        CHECK(tb376fc_ipc2_glink_init_rings(
                  &dsp, &dspDesc, d2hRing, sizeof(d2hRing), h2dRing, sizeof(h2dRing),
                  &dspOps, 0u, 0u, 0u, false) == TB376FC_IPC2_OK);
        /* Wire shared FIFO pointers: host TX == dsp RX, dsp TX == host RX */
        dsp.rx_fifo.tail = &hostDesc.tx_tail;
        dsp.rx_fifo.head = &hostDesc.tx_head;
        host.rx_fifo.tail = &dspDesc.tx_tail;
        host.rx_fifo.head = &dspDesc.tx_head;

        /* Intentless mode (smem_virt == nullptr && FEAT_INTENTLESS) for clean in-memory unit test */
        host.negotiated_features = TB376FC_IPC2_GLINK_FEAT_INTENTLESS;
        dsp.negotiated_features = TB376FC_IPC2_GLINK_FEAT_INTENTLESS;
        host.version_acked = true;
        dsp.version_acked = true;

        host.channels[0].allocated = true;
        host.channels[0].local_open = true;
        host.channels[0].local_open_acked = true;
        host.channels[0].remote_open = true;
        host.channels[0].remote_open_acked = true;
        host.channels[0].lcid = 1u;
        host.channels[0].rcid = 1u;
        std::memcpy(host.channels[0].name, "adsp_apps", 10u);
        hostLcid = 1u;

        dsp.channels[0] = host.channels[0];
        dspLcid = 1u;
    }

    void sendBasicRsp(uint32_t dstPort, uint32_t srcPort, uint32_t token, uint32_t cmdOp, uint32_t st) {
        uint8_t pl[8];
        tb376fc_audio_detail::wrLe32(pl + 0u, cmdOp);
        tb376fc_audio_detail::wrLe32(pl + 4u, st);
        Tb376fcAudioGprHdr h{};
        h.hdr_words = TB376FC_AUDIO_GPR_HDR_WORDS;
        h.dst_domain = TB376FC_AUDIO_GPR_DOMAIN_APPS;
        h.src_domain = TB376FC_AUDIO_GPR_DOMAIN_ADSP;
        h.dst_port = dstPort;
        h.src_port = srcPort;
        h.token = token;
        h.opcode = TB376FC_AUDIO_GPR_IBASIC_RSP_RESULT;
        uint8_t pkt[64];
        uint32_t len = 0u;
        CHECK(tb376fc_audio_gpr_encode(&h, pl, sizeof(pl), pkt, sizeof(pkt), &len) == TB376FC_AUDIO_OK);
        CHECK(tb376fc_ipc2_glink_send_tx_data(&dsp, dspLcid, pkt, len, 0u) == TB376FC_IPC2_OK);
    }

    void sendDoneV2(uint32_t dstPort, uint32_t token, uint32_t st) {
        uint8_t pl[16];
        std::memset(pl, 0, sizeof(pl));
        tb376fc_audio_detail::wrLe32(pl + 12u, st);
        Tb376fcAudioGprHdr h{};
        h.hdr_words = TB376FC_AUDIO_GPR_HDR_WORDS;
        h.dst_domain = TB376FC_AUDIO_GPR_DOMAIN_APPS;
        h.src_domain = TB376FC_AUDIO_GPR_DOMAIN_ADSP;
        h.dst_port = dstPort;
        h.src_port = TB376FC_AUDIO_IID_WR_EP;
        h.token = token;
        h.opcode = TB376FC_AUDIO_DATA_RSP_WR_SH_MEM_EP_DONE_V2_A;
        uint8_t pkt[64];
        uint32_t len = 0u;
        CHECK(tb376fc_audio_gpr_encode(&h, pl, sizeof(pl), pkt, sizeof(pkt), &len) == TB376FC_AUDIO_OK);
        CHECK(tb376fc_ipc2_glink_send_tx_data(&dsp, dspLcid, pkt, len, 0u) == TB376FC_IPC2_OK);
    }

    void sendEosRendered(uint32_t dstPort, uint32_t token) {
        uint8_t pl[4];
        tb376fc_audio_detail::wrLe32(pl, 0u);
        Tb376fcAudioGprHdr h{};
        h.hdr_words = TB376FC_AUDIO_GPR_HDR_WORDS;
        h.dst_domain = TB376FC_AUDIO_GPR_DOMAIN_APPS;
        h.src_domain = TB376FC_AUDIO_GPR_DOMAIN_ADSP;
        h.dst_port = dstPort;
        h.src_port = TB376FC_AUDIO_IID_WR_EP;
        h.token = token;
        h.opcode = TB376FC_AUDIO_DATA_RSP_WR_EOS_RENDERED;
        uint8_t pkt[64];
        uint32_t len = 0u;
        CHECK(tb376fc_audio_gpr_encode(&h, pl, sizeof(pl), pkt, sizeof(pkt), &len) == TB376FC_AUDIO_OK);
        CHECK(tb376fc_ipc2_glink_send_tx_data(&dsp, dspLcid, pkt, len, 0u) == TB376FC_IPC2_OK);
    }

    void serviceDsp() {
        uint8_t buf[512];
        for (uint32_t i = 0u; i < 32u; ++i) {
            Tb376fcIpc2GlinkEvent ev{};
            const int rc = tb376fc_ipc2_glink_poll_rx(&dsp, buf, sizeof(buf), &ev);
            if (rc != TB376FC_IPC2_OK) break;
            if ((ev.cmd == TB376FC_IPC2_GLINK_CMD_TX_DATA || ev.cmd == TB376FC_IPC2_GLINK_CMD_TX_DATA_CONT) &&
                ev.message_complete) {
                Tb376fcAudioGprHdr h{};
                const uint8_t *pl = nullptr;
                uint32_t plen = 0u;
                if (tb376fc_audio_gpr_decode(buf, ev.payload_copied, &h, &pl, &plen) != TB376FC_AUDIO_OK) {
                    continue;
                }
                rxOpcodes.push_back(h.opcode);
                rxTokens.push_back(h.token);
                if (h.opcode == TB376FC_AUDIO_DATA_CMD_WR_SH_MEM_EP_EOS) {
                    /* Fire-and-forget EOS -> async EOS_RENDERED event (no IBASIC_RSP_RESULT!) */
                    CHECK(plen == 4u && tb376fc_audio_detail::rdLe32(pl) == TB376FC_AUDIO_WR_EOS_POLICY_LAST);
                    sendEosRendered(h.src_port, h.token);
                } else if (h.opcode == TB376FC_AUDIO_APM_CMD_GET_SPF_STATE) {
                    uint8_t stPl[4];
                    tb376fc_audio_detail::wrLe32(stPl, 1u);
                    Tb376fcAudioGprHdr rh{};
                    rh.hdr_words = TB376FC_AUDIO_GPR_HDR_WORDS;
                    rh.dst_domain = TB376FC_AUDIO_GPR_DOMAIN_APPS;
                    rh.src_domain = TB376FC_AUDIO_GPR_DOMAIN_ADSP;
                    rh.dst_port = h.src_port;
                    rh.src_port = h.dst_port;
                    rh.token = h.token;
                    rh.opcode = TB376FC_AUDIO_APM_RSP_GET_SPF_STATE;
                    uint8_t rpkt[64];
                    uint32_t rlen = 0u;
                    CHECK(tb376fc_audio_gpr_encode(&rh, stPl, sizeof(stPl), rpkt, sizeof(rpkt), &rlen) == TB376FC_AUDIO_OK);
                    CHECK(tb376fc_ipc2_glink_send_tx_data(&dsp, dspLcid, rpkt, rlen, 0u) == TB376FC_IPC2_OK);
                } else if (h.opcode == TB376FC_AUDIO_PRM_CMD_REQUEST_HW_RSC ||
                           h.opcode == TB376FC_AUDIO_PRM_CMD_RELEASE_HW_RSC) {
                    uint8_t pPl[8] = {};
                    Tb376fcAudioGprHdr rh{};
                    rh.hdr_words = TB376FC_AUDIO_GPR_HDR_WORDS;
                    rh.dst_domain = TB376FC_AUDIO_GPR_DOMAIN_APPS;
                    rh.src_domain = TB376FC_AUDIO_GPR_DOMAIN_ADSP;
                    rh.dst_port = h.src_port;
                    rh.src_port = h.dst_port;
                    rh.token = h.token;
                    rh.opcode = (h.opcode == TB376FC_AUDIO_PRM_CMD_REQUEST_HW_RSC)
                        ? TB376FC_AUDIO_PRM_RSP_REQUEST_HW_RSC
                        : TB376FC_AUDIO_PRM_RSP_RELEASE_HW_RSC;
                    uint8_t rpkt[64];
                    uint32_t rlen = 0u;
                    CHECK(tb376fc_audio_gpr_encode(&rh, pPl, sizeof(pPl), rpkt, sizeof(rpkt), &rlen) == TB376FC_AUDIO_OK);
                    CHECK(tb376fc_ipc2_glink_send_tx_data(&dsp, dspLcid, rpkt, rlen, 0u) == TB376FC_IPC2_OK);
                } else if (h.opcode == TB376FC_AUDIO_APM_CMD_SHMEM_MAP_REGIONS) {
                    uint8_t mPl[4];
                    tb376fc_audio_detail::wrLe32(mPl, 0x1001u);
                    Tb376fcAudioGprHdr rh{};
                    rh.hdr_words = TB376FC_AUDIO_GPR_HDR_WORDS;
                    rh.dst_domain = TB376FC_AUDIO_GPR_DOMAIN_APPS;
                    rh.src_domain = TB376FC_AUDIO_GPR_DOMAIN_ADSP;
                    rh.dst_port = h.src_port;
                    rh.src_port = h.dst_port;
                    rh.token = h.token;
                    rh.opcode = TB376FC_AUDIO_APM_RSP_SHMEM_MAP_REGIONS;
                    uint8_t rpkt[64];
                    uint32_t rlen = 0u;
                    CHECK(tb376fc_audio_gpr_encode(&rh, mPl, sizeof(mPl), rpkt, sizeof(rpkt), &rlen) == TB376FC_AUDIO_OK);
                    CHECK(tb376fc_ipc2_glink_send_tx_data(&dsp, dspLcid, rpkt, rlen, 0u) == TB376FC_IPC2_OK);
                } else if (h.opcode == TB376FC_AUDIO_APM_CMD_GRAPH_STOP) {
                    const uint32_t sgCnt = (plen >= 36u) ? tb376fc_audio_detail::rdLe32(pl + 32u) : 0u;
                    rxSgCounts.push_back(sgCnt);
                    uint32_t st = 0u;
                    if (failStopAll || (failStop2Sg && sgCnt == 2u)) st = 5u;
                    sendBasicRsp(h.src_port, h.dst_port, h.token, h.opcode, st);
                } else if (h.opcode == TB376FC_AUDIO_APM_CMD_GRAPH_FLUSH) {
                    sendBasicRsp(h.src_port, h.dst_port, h.token, h.opcode, failFlush ? 5u : 0u);
                } else if (h.opcode == TB376FC_AUDIO_APM_CMD_GRAPH_START) {
                    const uint32_t sgCnt = (plen >= 36u) ? tb376fc_audio_detail::rdLe32(pl + 32u) : 0u;
                    const uint32_t sg0 = (plen >= 40u) ? tb376fc_audio_detail::rdLe32(pl + 36u) : 0u;
                    uint32_t st = 0u;
                    if (sgCnt == 2u && failStart2Sg) st = 5u;
                    else if (sgCnt == 1u && sg0 == TB376FC_AUDIO_SG_ID_PLAYBACK && failStartPlaybackSg) st = 6u;
                    else if (sgCnt == 1u && sg0 == TB376FC_AUDIO_SG_ID_TDM_DEV && failStartTdmSg) st = 7u;
                    sendBasicRsp(h.src_port, h.dst_port, h.token, h.opcode, st);
                } else if (h.opcode == TB376FC_AUDIO_APM_CMD_GRAPH_OPEN ||
                           h.opcode == TB376FC_AUDIO_APM_CMD_SET_CFG ||
                           h.opcode == TB376FC_AUDIO_APM_CMD_GRAPH_PREPARE ||
                           h.opcode == TB376FC_AUDIO_DATA_CMD_WR_SH_MEM_EP_MEDIA_FMT) {
                    sendBasicRsp(h.src_port, h.dst_port, h.token, h.opcode, 0u);
                } else if (h.opcode == TB376FC_AUDIO_DATA_CMD_WR_SH_MEM_EP_DATA_BUFFER_V2) {
                    if (deferDataDone) {
                        pendingDataTokens.push_back(h.token);
                    } else {
                        sendDoneV2(h.src_port, h.token, nextDoneStatus);
                    }
                }
            }
        }
    }
};

} // namespace

static void suite14_v10_downstream_spf_lifecycle_and_diag(void) {
    // 14A. Exact wire formats for WR_SH_MEM_EP_EOS (0x04001002) & APM_CMD_GRAPH_FLUSH (0x01001005)
    {
        uint8_t pkt[128];
        uint32_t len = 0u;
        CHECK(tb376fc_audio_spf_build_wr_eos(
                  TB376FC_AUDIO_GPR_PORT_APPS_CLIENT, TB376FC_AUDIO_IID_WR_EP,
                  0x55u, TB376FC_AUDIO_WR_EOS_POLICY_LAST, pkt, sizeof(pkt), &len) == TB376FC_AUDIO_OK);
        CHECK(len == 28u);
        Tb376fcAudioGprHdr h{};
        const uint8_t *pl = nullptr;
        uint32_t plen = 0u;
        CHECK(tb376fc_audio_gpr_decode(pkt, len, &h, &pl, &plen) == TB376FC_AUDIO_OK);
        CHECK(h.opcode == TB376FC_AUDIO_DATA_CMD_WR_SH_MEM_EP_EOS);
        CHECK(h.dst_port == TB376FC_AUDIO_IID_WR_EP && h.src_port == TB376FC_AUDIO_GPR_PORT_APPS_CLIENT);
        CHECK(h.token == 0x55u && plen == 4u && tb376fc_audio_detail::rdLe32(pl) == 1u);

        CHECK(tb376fc_audio_spf_build_graph_flush(
                  TB376FC_AUDIO_GPR_PORT_APM_PRIMARY, TB376FC_AUDIO_GPR_PORT_APPS_CLIENT,
                  0x56u, TB376FC_AUDIO_SG_ID_PLAYBACK, pkt, sizeof(pkt), &len) == TB376FC_AUDIO_OK);
        CHECK(tb376fc_audio_gpr_decode(pkt, len, &h, &pl, &plen) == TB376FC_AUDIO_OK);
        CHECK(h.opcode == TB376FC_AUDIO_APM_CMD_GRAPH_FLUSH);
        CHECK(h.dst_port == TB376FC_AUDIO_GPR_PORT_APM_PRIMARY && plen >= 40u);
        /* In-band APM header (16B) + module_param_data (16B: miid=1, pid=0x08001005, sz=8, err=0) + {1, SG_PLAYBACK} */
        CHECK(tb376fc_audio_detail::rdLe32(pl + 16u) == TB376FC_AUDIO_GPR_PORT_APM_PRIMARY);
        CHECK(tb376fc_audio_detail::rdLe32(pl + 20u) == TB376FC_AUDIO_APM_PARAM_SUB_GRAPH_ID_LIST);
        CHECK(tb376fc_audio_detail::rdLe32(pl + 32u) == 1u);
        CHECK(tb376fc_audio_detail::rdLe32(pl + 36u) == TB376FC_AUDIO_SG_ID_PLAYBACK);
    }

    // 14B. Full GLINK roundtrip: quiesce (EOS -> STOP 2-SG -> FLUSH) -> resume (SET_CFG -> PREPARE -> START -> MF)
    {
        auto loop = std::make_unique<MockAdspGlinkLoop>();
        loop->init();
        Tb376fcAudioSpfSession sess{};
        CHECK(tb376fc_audio_spf_session_init(&sess, &loop->host, &loop->hostOps, loop->hostLcid) == TB376FC_AUDIO_OK);
        sess.state = TB376FC_AUDIO_SPF_STARTED;
        sess.mem_map_handle = 0x1001u;
        sess.dma_iova32 = 0x00100000ull;
        sess.dma_bytes = 65536u;
        sess.shm_offset_mode = true;
        sess.submitted_buffers = 10u;
        sess.completed_buffers = 8u; /* 2 stale in-flight before quiesce */

        Tb376fcAudioSpfDiag diag{};
        tb376fc_audio_spf_diag_init(&diag);
        tb376fc_audio_spf_set_diag(&sess, &diag);

        CHECK(tb376fc_audio_spf_stream_quiesce(&sess, &diag, 64u, 10u) == TB376FC_AUDIO_OK);
        CHECK(sess.state == TB376FC_AUDIO_SPF_STOPPED);
        CHECK(diag.graph_quiesced == 1u);
        CHECK(diag.eos_rc == 0 && diag.stop_rc == 0 && diag.flush_rc == 0);
        CHECK(diag.eos_rendered_count == 1u);
        CHECK(tb376fc_audio_pump_in_flight(&sess) == 0u);
        CHECK(loop->rxOpcodes.size() == 3u);
        CHECK(loop->rxOpcodes[0] == TB376FC_AUDIO_DATA_CMD_WR_SH_MEM_EP_EOS);
        CHECK(loop->rxOpcodes[1] == TB376FC_AUDIO_APM_CMD_GRAPH_STOP);
        CHECK(loop->rxOpcodes[2] == TB376FC_AUDIO_APM_CMD_GRAPH_FLUSH);

        loop->rxOpcodes.clear();
        CHECK(tb376fc_audio_spf_stream_resume(&sess, &diag, 64u, 10u) == TB376FC_AUDIO_OK);
        CHECK(sess.state == TB376FC_AUDIO_SPF_STARTED);
        CHECK(diag.graph_quiesced == 0u && diag.stream_cycles == 1u);
        CHECK(diag.setcfg_rc == 0 && diag.prep_rc == 0 && diag.start_rc == 0 && diag.mf_rc == 0);
        CHECK(loop->rxOpcodes.size() == 4u);
        CHECK(loop->rxOpcodes[0] == TB376FC_AUDIO_APM_CMD_SET_CFG);
        CHECK(loop->rxOpcodes[1] == TB376FC_AUDIO_APM_CMD_GRAPH_PREPARE);
        CHECK(loop->rxOpcodes[2] == TB376FC_AUDIO_APM_CMD_GRAPH_START);
        CHECK(loop->rxOpcodes[3] == TB376FC_AUDIO_DATA_CMD_WR_SH_MEM_EP_MEDIA_FMT);

        /* Fallback to single-SG SG_PLAYBACK when 2-SG STOP is rejected */
        loop->rxOpcodes.clear();
        loop->failStop2Sg = true;
        CHECK(tb376fc_audio_spf_stream_quiesce(&sess, &diag, 64u, 10u) == TB376FC_AUDIO_OK);
        CHECK(sess.state == TB376FC_AUDIO_SPF_STOPPED && diag.graph_quiesced == 2u);
        CHECK(tb376fc_audio_spf_stream_resume(&sess, &diag, 64u, 10u) == TB376FC_AUDIO_OK);
        CHECK(sess.state == TB376FC_AUDIO_SPF_STARTED && diag.graph_quiesced == 0u && diag.stream_cycles == 2u);

        /* Fail-closed when BOTH 2-SG and 1-SG STOP fail: stays STARTED so audio never wedges! */
        loop->failStopAll = true;
        CHECK(tb376fc_audio_spf_stream_quiesce(&sess, &diag, 64u, 10u) == TB376FC_AUDIO_ERR_SPF_STATE);
        CHECK(sess.state == TB376FC_AUDIO_SPF_STARTED && diag.graph_quiesced == 0u);

        // 14C. DONE_V2 status error & FIFO token-order verification through real submit_period + poll_done!
        tb376fc_audio_spf_diag_reset_stream(&diag);
        loop->deferDataDone = true;
        loop->pendingDataTokens.clear();
        uint32_t toks[4] = {};
        for (uint32_t i = 0u; i < 4u; ++i) {
            CHECK(tb376fc_audio_spf_session_submit_period(
                      &sess, i * TB376FC_AUDIO_PERIOD_BYTES, TB376FC_AUDIO_PERIOD_BYTES,
                      0ull, &toks[i]) == TB376FC_AUDIO_OK);
        }
        CHECK(diag.tok_count == 4u);
        /* Deliver toks[0] in-order OK, then toks[2] OUT-OF-ORDER with status=3, then toks[1] OK, then toks[3] OK */
        loop->sendDoneV2(sess.src_port, toks[0], 0u);
        loop->sendDoneV2(sess.src_port, toks[2], 3u);
        loop->sendDoneV2(sess.src_port, toks[1], 0u);
        loop->sendDoneV2(sess.src_port, toks[3], 0u);
        uint32_t delta = 0u;
        CHECK(tb376fc_audio_spf_session_poll_done(&sess, &delta) == TB376FC_AUDIO_OK);
        CHECK(delta == 4u && diag.done_count == 4u);
        CHECK(diag.done_err_count == 1u && diag.done_last_err == 3u);
        CHECK(diag.done_ooo_count == 1u && diag.done_last_ooo_tok == toks[2]);
        CHECK(diag.tok_count == 0u);

        tb376fc_audio_spf_set_diag(nullptr, nullptr);
    }

    // 14D. p256..p512 (2.56..5.12s) window telemetry & 1s/4s/5s triggers
    {
        Tb376fcAudioDownstreamWin win{};
        tb376fc_audio_st4_win_begin(&win, 7u, 500ull);
        uint64_t ticks = 1000000ull;
        bool got1s = false, got4s = false, got5s = false;
        for (uint32_t p = 0u; p < 520u; ++p) {
            const uint64_t stepUs = (p == 350u) ? 24500ull : 10000ull; /* 1 stall > 20 ms inside p256..511 */
            ticks += stepUs * 24ull; /* 24 ticks/us @ 24 MHz (tpf=500 -> 500*48/1000 = 24) */
            const uint32_t batch = (p == 350u) ? 2u : 1u;
            const uint32_t flt = (p == 350u) ? 4u : 5u;
            const uint32_t act = tb376fc_audio_st4_win_observe_period(&win, ticks, batch, flt);
            if (act & TB376FC_AUDIO_OBS_SAMPLE_AW_1S) {
                got1s = true;
                tb376fc_audio_st4_win_note_aw(&win, TB376FC_AUDIO_AW_SLOT_1S, 0x0215u, 0x0000u);
            }
            if (act & TB376FC_AUDIO_OBS_SAMPLE_AW_4S) {
                got4s = true;
                tb376fc_audio_st4_win_note_aw(&win, TB376FC_AUDIO_AW_SLOT_4S, 0x0215u, 0x0004u);
            }
            if (act & TB376FC_AUDIO_OBS_EMIT_5S) {
                got5s = true;
                win.logged_5s = 1u;
            }
        }
        CHECK(got1s && got4s && got5s);
        CHECK(win.p256_periods == 256u);
        CHECK(win.p256_max_dt_us == 24500u);
        CHECK(win.p256_max_batch == 2u && win.p256_min_in_flight == 4u && win.p256_dt_gt20ms == 1u);
        CHECK(win.aw_sysst_1s == 0x0215u && win.aw_sysint_1s == 0x0000u);
        CHECK(win.aw_sysst_4s == 0x0215u && win.aw_sysint_4s == 0x0004u);
    }

    // 14E. AW88461 stock start/stop register ordering (ULS_HMUTE before HMUTE + SYSINT clear) & RO diag
    {
        MockAwQuadBus bus{};
        Tb376fcAudioHwOps ops{};
        Tb376fcAudioAwState aw{};
        initMockAwQuad(&bus, &ops, &aw, false);
        for (uint32_t c = 0u; c < 4u; ++c) {
            bus.regs[c][TB376FC_AUDIO_AW_REG_SYSINT] = 0x0010u; /* latched idle NOCLKI */
            bus.pllLockAfterReads[c] = 1u;
            bus.boostLockAfterReads[c] = 2u;
        }
        uint32_t phase = TB376FC_AUDIO_AW_UNMUTE_IDLE;
        uint32_t tries = 0u, substep = 0u, waitUs = 0u, maxOps = 0u;
        for (uint32_t s = 0u; s < 64u && phase < TB376FC_AUDIO_AW_UNMUTE_DONE; ++s) {
            const uint32_t before = bus.writeCount + bus.readCount;
            CHECK(tb376fc_audio_aw_power_on_step_paced(
                      &ops, &aw, 98u, &phase, &tries, &substep, &waitUs) == TB376FC_AUDIO_OK);
            const uint32_t delta = (bus.writeCount + bus.readCount) - before;
            if (delta > maxOps) maxOps = delta;
        }
        CHECK(phase == TB376FC_AUDIO_AW_UNMUTE_DONE && maxOps <= 2u);
        for (uint32_t c = 0u; c < 4u; ++c) {
            /* Exact sequence: 0xf352 -> 0xf350 -> 0x7350 (ULS_HMUTE=0) -> 0x7250 (HMUTE=0) */
            CHECK(bus.sysctrlLogCnt[c] == 4u);
            CHECK(bus.sysctrlLog[c][0] == 0xf352u);
            CHECK(bus.sysctrlLog[c][1] == 0xf350u);
            CHECK(bus.sysctrlLog[c][2] == 0x7350u);
            CHECK(bus.sysctrlLog[c][3] == 0x7250u);
            /* Startup SYSINT cleared by Phase 3b RO read */
            CHECK(bus.sysintReads[c] == 1u && bus.regs[c][TB376FC_AUDIO_AW_REG_SYSINT] == 0u);
        }

        /* RO diag readback: strictly 0 writes & 2 reads! */
        bus.regs[0][TB376FC_AUDIO_AW_REG_SYSINT] = 0x0008u;
        const uint32_t preWr = bus.writeCount;
        const uint32_t preRd = bus.readCount;
        uint16_t st = 0u, in = 0u;
        CHECK(tb376fc_audio_aw_read_diag_ch(&ops, 0u, &st, &in) == TB376FC_AUDIO_OK);
        CHECK(bus.writeCount == preWr && bus.readCount == preRd + 2u);
        CHECK((st & TB376FC_AUDIO_AW_SYSST_ACTIVE_MASK) == TB376FC_AUDIO_AW_SYSST_ACTIVE_MASK);
        CHECK(in == 0x0008u);

        /* Stock stop sequence: ULS_HMUTE (0xf250) -> HMUTE|ULS_HMUTE (0xf350) -> SAFE_MUTE (0xf353) */
        for (uint32_t c = 0u; c < 4u; ++c) bus.sysctrlLogCnt[c] = 0u;
        CHECK(tb376fc_audio_aw_set_stream_active(&ops, &aw, false, 0u) == TB376FC_AUDIO_OK);
        CHECK(!aw.powered_on && aw.muted);
        for (uint32_t c = 0u; c < 4u; ++c) {
            CHECK(bus.sysctrlLogCnt[c] == 3u);
            CHECK(bus.sysctrlLog[c][0] == 0xf250u);
            CHECK(bus.sysctrlLog[c][1] == 0xf350u);
            CHECK(bus.sysctrlLog[c][2] == 0xf353u);
        }
    }
}

static void suite15_dp_audio_gpr_3way_demux(void) {
    /* Verify 3-way concurrent GPR client demux:
     *   - Speaker RX  : dst_port 0x2001 -> handled by Tb376fcAudioSpfSession
     *   - Mic TX      : dst_port 0x2002 -> side callback sentinel 0xfffe
     *   - DP Audio    : dst_port 0x2005 -> side callback sentinel 0xfffd
     * Zero cross-contamination across poll_done AND runSpfCmdSync (quiesce/resume)! */
    struct SideCap {
        uint32_t micCount = 0u;
        uint32_t dpCount = 0u;
        uint32_t otherCount = 0u;
        std::vector<uint32_t> dpTokens;
        std::vector<uint32_t> dpOpcodes;
        std::vector<uint32_t> micTokens;
    };
    auto sideCb = [](void *ctx, uint16_t lcid, uint32_t iid, const void *buf, uint32_t len) {
        auto *c = static_cast<SideCap *>(ctx);
        Tb376fcAudioGprHdr h{};
        const uint8_t *pl = nullptr;
        uint32_t plen = 0u;
        CHECK(tb376fc_audio_gpr_decode(buf, len, &h, &pl, &plen) == TB376FC_AUDIO_OK);
        if (lcid == TB376FC_AUDIO_GPR_TX_SENTINEL_LCID) {
            CHECK(iid == TB376FC_AUDIO_GPR_PORT_TX_CLIENT);
            CHECK(h.dst_port == TB376FC_AUDIO_GPR_PORT_TX_CLIENT);
            c->micCount += 1u;
            c->micTokens.push_back(h.token);
        } else if (lcid == TB376FC_AUDIO_GPR_DP_SENTINEL_LCID) {
            CHECK(iid == TB376FC_AUDIO_GPR_PORT_DP_CLIENT);
            CHECK(h.dst_port == TB376FC_AUDIO_GPR_PORT_DP_CLIENT);
            c->dpCount += 1u;
            c->dpTokens.push_back(h.token);
            c->dpOpcodes.push_back(h.opcode);
        } else {
            c->otherCount += 1u;
        }
    };

    // 15A. Interleaved poll_done() across Speaker (0x2001), Mic (0x2002), and DP Audio (0x2005)
    {
        auto loop = std::make_unique<MockAdspGlinkLoop>();
        loop->init();
        Tb376fcAudioSpfSession sess{};
        CHECK(tb376fc_audio_spf_session_init(&sess, &loop->host, &loop->hostOps, loop->hostLcid) == TB376FC_AUDIO_OK);
        SideCap cap{};
        sess.other_rx_fn = sideCb;
        sess.other_rx_ctx = &cap;
        sess.state = TB376FC_AUDIO_SPF_STARTED;
        sess.mem_map_handle = 0x1001u;
        sess.dma_iova32 = 0x00100000ull;
        sess.dma_bytes = 65536u;
        sess.shm_offset_mode = true;

        Tb376fcAudioSpfDiag diag{};
        tb376fc_audio_spf_diag_init(&diag);
        tb376fc_audio_spf_set_diag(&sess, &diag);

        /* Inject interleaved ADSP->APPS replies for all 3 GPR ports */
        loop->sendDoneV2(TB376FC_AUDIO_GPR_PORT_DP_CLIENT, 0xD001u, 0u);
        loop->sendDoneV2(TB376FC_AUDIO_GPR_PORT_TX_CLIENT, 0xC001u, 0u);
        loop->sendDoneV2(TB376FC_AUDIO_GPR_PORT_APPS_CLIENT, 0xA001u, 0u);
        loop->sendBasicRsp(TB376FC_AUDIO_GPR_PORT_DP_CLIENT, TB376FC_AUDIO_GPR_PORT_APM_PRIMARY,
                           0xD002u, TB376FC_AUDIO_APM_CMD_GRAPH_START, 0u);
        loop->sendDoneV2(TB376FC_AUDIO_GPR_PORT_APPS_CLIENT, 0xA002u, 0u);
        loop->sendDoneV2(TB376FC_AUDIO_GPR_PORT_DP_CLIENT, 0xD003u, 0u);

        uint32_t delta = 0u;
        CHECK(tb376fc_audio_spf_session_poll_done(&sess, &delta) == TB376FC_AUDIO_OK);
        CHECK(delta == 2u && sess.completed_buffers == 2u && diag.done_count == 2u);
        CHECK(sess.last_done_token == 0xA002u);
        CHECK(cap.micCount == 1u && cap.micTokens.size() == 1u && cap.micTokens[0] == 0xC001u);
        CHECK(cap.dpCount == 3u && cap.otherCount == 0u);
        CHECK(cap.dpTokens[0] == 0xD001u && cap.dpTokens[1] == 0xD002u && cap.dpTokens[2] == 0xD003u);
        CHECK(cap.dpOpcodes[1] == TB376FC_AUDIO_GPR_IBASIC_RSP_RESULT);

        // 15B. DP (0x2005) & Mic (0x2002) packets arriving BEFORE Speaker sync reply inside runSpfCmdSync()
        cap = SideCap{};
        loop->sendDoneV2(TB376FC_AUDIO_GPR_PORT_DP_CLIENT, 0xD101u, 0u);
        loop->sendDoneV2(TB376FC_AUDIO_GPR_PORT_TX_CLIENT, 0xC101u, 0u);
        loop->sendBasicRsp(TB376FC_AUDIO_GPR_PORT_DP_CLIENT, TB376FC_AUDIO_GPR_PORT_APM_PRIMARY,
                           0xD102u, TB376FC_AUDIO_APM_CMD_SET_CFG, 0u);
        CHECK(tb376fc_audio_spf_stream_quiesce(&sess, &diag, 64u, 10u) == TB376FC_AUDIO_OK);
        CHECK(sess.state == TB376FC_AUDIO_SPF_STOPPED);
        CHECK(cap.micCount == 1u && cap.micTokens[0] == 0xC101u);
        CHECK(cap.dpCount == 2u && cap.dpTokens[0] == 0xD101u && cap.dpTokens[1] == 0xD102u);
        CHECK(cap.otherCount == 0u);

        tb376fc_audio_spf_set_diag(nullptr, nullptr);
    }

    // 15C. Tier-4 Audio RPMh refcount prevents cx collapse while DP audio holds a stream ref
    {
        Tb376fcAudioRpmhRefcount ref{};
        tb376fc_t4_audio_rpmh_init(&ref, 0u, 2000u);
        Tb376fcAudioRpmhEnv env{};
        env.a1_tier = 4u;
        env.panel_on = 0u;
        env.s2idle_state = TB376FC_T4_S2IDLE_STATE_SLEEP;
        env.usb_online = 0u;
        env.audio_wanted = 0u;
        env.hw_busy = 0u;
        env.now_ms = 5000ull;

        CHECK(tb376fc_t4_audio_cx_collapse_allowed(&env, ref.refcount) == 1u);
        uint32_t needRev = 0u, nCmds = 0u;
        Tb376fcT4RpmhCmd cmds[TB376FC_T4_AUDIO_RPMH_BATCH_LEN]{};
        CHECK(tb376fc_t4_audio_rpmh_acquire(&ref, env.now_ms, &needRev, cmds, &nCmds) == 1);
        CHECK(ref.refcount == 1u);
        CHECK(tb376fc_t4_audio_cx_collapse_allowed(&env, ref.refcount) == 0u);
        CHECK(tb376fc_t4_audio_rpmh_release(&ref, env.now_ms + 100ull) == 1);
        CHECK(ref.refcount == 0u);
        CHECK(tb376fc_t4_audio_cx_collapse_allowed(&env, ref.refcount) == 1u);
    }
}

static void suite16_wifi_stage1_event_stagger(void) {
    /* 1) Early Wi-Fi WLFW bringup completion triggers 250 ms settle and avoids full 6000 ms wait */
    {
        Tb376fcAudioWifiStaggerState st;
        tb376fc_audio_wifi_stagger_init(&st, true, 6000u);
        uint32_t total = 0u;
        uint32_t iters = 0u;
        while (iters < 400u) {
            const bool wifiDone = (total >= 1400u);
            const uint32_t step = tb376fc_audio_wifi_stagger_next_sleep_ms(&st, wifiDone);
            if (step == 0u) break;
            CHECK(step <= TB376FC_AUDIO_WIFI_STAGGER_POLL_MS);
            total += step;
            ++iters;
        }
        CHECK(st.settle_armed);
        CHECK(total == 1400u + TB376FC_AUDIO_WIFI_STAGGER_SETTLE_MS);
        CHECK(st.slept_ms == total);
    }
    /* 2) Settle window is strictly bounded by remaining delay cap */
    {
        Tb376fcAudioWifiStaggerState st;
        tb376fc_audio_wifi_stagger_init(&st, true, 6000u);
        uint32_t total = 0u;
        while (true) {
            const bool wifiDone = (total >= 5900u);
            const uint32_t step = tb376fc_audio_wifi_stagger_next_sleep_ms(&st, wifiDone);
            if (step == 0u) break;
            total += step;
        }
        CHECK(st.settle_armed);
        CHECK(total == 6000u);
        CHECK(st.rem_delay_ms == 0u);
    }
    /* 3) Timeout cap fallback when Wi-Fi never completes */
    {
        Tb376fcAudioWifiStaggerState st;
        tb376fc_audio_wifi_stagger_init(&st, true, 6000u);
        uint32_t total = 0u;
        while (true) {
            const uint32_t step = tb376fc_audio_wifi_stagger_next_sleep_ms(&st, false);
            if (step == 0u) break;
            total += step;
        }
        CHECK(!st.settle_armed);
        CHECK(total == 6000u);
    }
    /* 4) Non-Wi-Fi explicit delay honors full rem_delay_ms even if wifi_stage1_done is true */
    {
        Tb376fcAudioWifiStaggerState st;
        tb376fc_audio_wifi_stagger_init(&st, false, 1500u);
        uint32_t total = 0u;
        while (true) {
            const uint32_t step = tb376fc_audio_wifi_stagger_next_sleep_ms(&st, true);
            if (step == 0u) break;
            total += step;
        }
        CHECK(!st.settle_armed);
        CHECK(total == 1500u);
    }
    /* 5) Zero delay and null safety */
    {
        Tb376fcAudioWifiStaggerState st;
        tb376fc_audio_wifi_stagger_init(&st, true, 0u);
        CHECK(tb376fc_audio_wifi_stagger_next_sleep_ms(&st, false) == 0u);
        CHECK(tb376fc_audio_wifi_stagger_next_sleep_ms(nullptr, true) == 0u);
    }
}

// ============================================================================
// Suite 17: SPF GET_SPF_STATE Timeout Retry & Probe Budget
// ============================================================================
static void suite17_spf_get_state_timeout_retry(void) {
    CHECK(TB376FC_AUDIO_ADSP_GPR_SETTLE_MS >= 200u);
    CHECK(TB376FC_AUDIO_SPF_GET_STATE_MAX_RETRIES == 8u);
    /* Early probes cap wait at 250 polls (500 ms @ 2 ms) so an early dropped GPR packet recovers fast. */
    CHECK(tb376fc_audio_spf_get_state_probe_polls(1000u, 0u, 8u) == 250u);
    CHECK(tb376fc_audio_spf_get_state_probe_polls(1000u, 6u, 8u) == 250u);
    /* Final attempt receives the full caller poll budget. */
    CHECK(tb376fc_audio_spf_get_state_probe_polls(1000u, 7u, 8u) == 1000u);
    CHECK(tb376fc_audio_spf_get_state_probe_polls(100u, 0u, 8u) == 100u);
    CHECK(tb376fc_audio_spf_get_state_probe_polls(0u, 0u, 8u) == 0u);

    /* Retries on both early GPR timeout (-7) and APM state==0, stops at max_retries or fatal error. */
    CHECK(tb376fc_audio_spf_get_state_should_retry(TB376FC_AUDIO_ERR_TIMEOUT, 0u, 0u, 8u));
    CHECK(tb376fc_audio_spf_get_state_should_retry(TB376FC_AUDIO_ERR_TIMEOUT, 0u, 6u, 8u));
    CHECK(!tb376fc_audio_spf_get_state_should_retry(TB376FC_AUDIO_ERR_TIMEOUT, 0u, 7u, 8u));
    CHECK(tb376fc_audio_spf_get_state_should_retry(TB376FC_AUDIO_ERR_SPF_STATE, 0u, 0u, 8u));
    CHECK(!tb376fc_audio_spf_get_state_should_retry(TB376FC_AUDIO_ERR_SPF_STATE, 1u, 0u, 8u));
    CHECK(!tb376fc_audio_spf_get_state_should_retry(TB376FC_AUDIO_ERR_MMIO, 0u, 0u, 8u));
    CHECK(!tb376fc_audio_spf_get_state_should_retry(TB376FC_AUDIO_OK, 1u, 0u, 8u));
}

// ============================================================================
// Suite 18: Speaker SPF Resume Mute Guard, Failed Flush Late DONE_V2 & Single-SG Fallback
// ============================================================================
static bool suite18SilentRenderCb(void *, int32_t *dst, uint32_t period_frames) {
    if (dst && period_frames > 0u) {
        std::memset(dst, 0, static_cast<size_t>(period_frames) * TB376FC_AUDIO_FRAME_BYTES_TDM32);
    }
    return true;
}

static void suite18_spf_resume_flush_and_fallback_sg_guards(void) {
    // 18A. Failed stream_resume keeps SPF STOPPED & tb376fc_audio_spf_can_unmute_amps() == false
    {
        auto loop = std::make_unique<MockAdspGlinkLoop>();
        loop->init();
        Tb376fcAudioSpfSession sess{};
        CHECK(tb376fc_audio_spf_session_init(&sess, &loop->host, &loop->hostOps, loop->hostLcid) == TB376FC_AUDIO_OK);
        sess.state = TB376FC_AUDIO_SPF_STARTED;
        sess.mem_map_handle = 0x1001u;
        sess.dma_iova32 = 0x00100000ull;
        sess.dma_bytes = 65536u;
        sess.shm_offset_mode = true;

        Tb376fcAudioSpfDiag diag{};
        tb376fc_audio_spf_diag_init(&diag);
        tb376fc_audio_spf_set_diag(&sess, &diag);

        CHECK(tb376fc_audio_spf_stream_quiesce(&sess, &diag, 64u, 10u) == TB376FC_AUDIO_OK);
        CHECK(sess.state == TB376FC_AUDIO_SPF_STOPPED && diag.graph_quiesced == 1u);

        /* Reject both 2-SG and single-SG GRAPH_START during stream_resume */
        loop->failStart2Sg = true;
        loop->failStartPlaybackSg = true;
        const int rRc = tb376fc_audio_spf_stream_resume(&sess, &diag, 64u, 10u);
        CHECK(rRc == TB376FC_AUDIO_ERR_SPF_STATE);
        CHECK(sess.state == TB376FC_AUDIO_SPF_STOPPED && diag.graph_quiesced == 1u);
        CHECK(!tb376fc_audio_spf_can_unmute_amps(rRc, sess.state, diag.graph_quiesced, false));
        CHECK(!tb376fc_audio_spf_can_unmute_amps(TB376FC_AUDIO_OK, sess.state, diag.graph_quiesced, false));
        /* submit_period on STOPPED session must fail cleanly without unmuting */
        CHECK(tb376fc_audio_spf_session_submit_period(
                  &sess, 0u, TB376FC_AUDIO_PERIOD_BYTES, 0ull, nullptr) == TB376FC_AUDIO_ERR_BOUNDS);

        /* Once GRAPH_START recovers, stream_resume succeeds and unmute guard allows amps (unless hw_muted) */
        loop->failStart2Sg = false;
        loop->failStartPlaybackSg = false;
        const int rRc2 = tb376fc_audio_spf_stream_resume(&sess, &diag, 64u, 10u);
        CHECK(rRc2 == TB376FC_AUDIO_OK && sess.state == TB376FC_AUDIO_SPF_STARTED && diag.graph_quiesced == 0u);
        CHECK(tb376fc_audio_spf_can_unmute_amps(rRc2, sess.state, diag.graph_quiesced, false));
        CHECK(!tb376fc_audio_spf_can_unmute_amps(rRc2, sess.state, diag.graph_quiesced, true));
        tb376fc_audio_spf_set_diag(nullptr, nullptr);
    }

    // 18B. Failed GRAPH_FLUSH in stream_quiesce + late DONE_V2 NEVER wraps unsigned in_flight or overflows 8-slot ring
    {
        auto loop = std::make_unique<MockAdspGlinkLoop>();
        loop->init();
        loop->deferDataDone = true;
        Tb376fcAudioSpfSession sess{};
        CHECK(tb376fc_audio_spf_session_init(&sess, &loop->host, &loop->hostOps, loop->hostLcid) == TB376FC_AUDIO_OK);
        sess.state = TB376FC_AUDIO_SPF_STARTED;
        sess.mem_map_handle = 0x1001u;
        sess.dma_iova32 = 0x00100000ull;
        sess.dma_bytes = TB376FC_AUDIO_DEFAULT_DMA_BYTES;
        sess.shm_offset_mode = true;

        Tb376fcAudioSpfDiag diag{};
        tb376fc_audio_spf_diag_init(&diag);
        tb376fc_audio_spf_set_diag(&sess, &diag);

        uint32_t preToks[4] = {};
        for (uint32_t i = 0u; i < 4u; ++i) {
            CHECK(tb376fc_audio_spf_session_submit_period(
                      &sess, i * TB376FC_AUDIO_PERIOD_BYTES, TB376FC_AUDIO_PERIOD_BYTES,
                      0ull, &preToks[i]) == TB376FC_AUDIO_OK);
        }
        CHECK(sess.submitted_buffers == 4u && sess.completed_buffers == 0u);
        CHECK(tb376fc_audio_pump_in_flight(&sess) == 4u);

        /* Fail GRAPH_FLUSH during quiesce: must NOT snap completed_buffers = submitted_buffers! */
        loop->failFlush = true;
        CHECK(tb376fc_audio_spf_stream_quiesce(&sess, &diag, 64u, 10u) == TB376FC_AUDIO_OK);
        CHECK(diag.flush_rc == TB376FC_AUDIO_ERR_SPF_STATE);
        CHECK(sess.state == TB376FC_AUDIO_SPF_STOPPED);
        CHECK(sess.completed_buffers == 0u && tb376fc_audio_pump_in_flight(&sess) == 4u);

        CHECK(tb376fc_audio_spf_stream_resume(&sess, &diag, 64u, 10u) == TB376FC_AUDIO_OK);
        CHECK(sess.state == TB376FC_AUDIO_SPF_STARTED);

        /* Pump before late DONE_V2 arrive: target_in_flight=6 on 8-slot ring submits only 2 (total 6 <= 8)! */
        Tb376fcAudioPumpState pump{};
        CHECK(tb376fc_audio_pump_init(&pump, 6u, TB376FC_AUDIO_DMA_PERIOD_SLOTS, TB376FC_AUDIO_PERIOD_FRAMES) ==
              TB376FC_AUDIO_OK);
        std::vector<uint8_t> dmaMem(TB376FC_AUDIO_DEFAULT_DMA_BYTES, 0u);
        std::vector<int32_t> scratch(TB376FC_AUDIO_PERIOD_FRAMES * 4u, 0);
        uint32_t subNow = 0u;
        CHECK(tb376fc_audio_pump_step(&pump, &sess, dmaMem.data(), 0x80000000ull,
                                      suite18SilentRenderCb, nullptr, scratch.data(), &subNow) == TB376FC_AUDIO_OK);
        CHECK(subNow == 2u && sess.submitted_buffers == 6u && tb376fc_audio_pump_in_flight(&sess) == 6u);
        CHECK(sess.max_in_flight <= TB376FC_AUDIO_DMA_PERIOD_SLOTS);

        /* Now deliver all 4 late pre-quiesce DONE_V2 completions: completed stays <= submitted, 0 underflow! */
        for (uint32_t i = 0u; i < 4u; ++i) {
            loop->sendDoneV2(sess.src_port, preToks[i], 0u);
        }
        uint32_t delta = 0u;
        CHECK(tb376fc_audio_spf_session_poll_done(&sess, &delta) == TB376FC_AUDIO_OK);
        CHECK(delta == 4u && sess.completed_buffers == 4u && sess.submitted_buffers == 6u);
        CHECK(tb376fc_audio_pump_in_flight(&sess) == 2u);
        CHECK(sess.max_in_flight <= TB376FC_AUDIO_DMA_PERIOD_SLOTS);

        // 18C. Succeeded GRAPH_FLUSH filters any late pre-flush DONE_V2 still in transit via done_token_floor
        loop->failFlush = false;
        CHECK(tb376fc_audio_spf_stream_quiesce(&sess, &diag, 64u, 10u) == TB376FC_AUDIO_OK);
        CHECK(diag.flush_rc == TB376FC_AUDIO_OK);
        CHECK(sess.completed_buffers == sess.submitted_buffers && tb376fc_audio_pump_in_flight(&sess) == 0u);
        CHECK(tb376fc_audio_spf_stream_resume(&sess, &diag, 64u, 10u) == TB376FC_AUDIO_OK);
        /* Inject duplicate/late pre-flush DONE_V2 with old token preToks[0] */
        loop->sendDoneV2(sess.src_port, preToks[0], 0u);
        delta = 0u;
        CHECK(tb376fc_audio_spf_session_poll_done(&sess, &delta) == TB376FC_AUDIO_OK);
        CHECK(delta == 0u && sess.completed_buffers == sess.submitted_buffers);
        /* Fresh post-resume period token is accepted normally */
        uint32_t freshTok = 0u;
        CHECK(tb376fc_audio_spf_session_submit_period(
                  &sess, 0u, TB376FC_AUDIO_PERIOD_BYTES, 0ull, &freshTok) == TB376FC_AUDIO_OK);
        loop->sendDoneV2(sess.src_port, freshTok, 0u);
        delta = 0u;
        CHECK(tb376fc_audio_spf_session_poll_done(&sess, &delta) == TB376FC_AUDIO_OK);
        CHECK(delta == 1u && sess.completed_buffers == sess.submitted_buffers);
        CHECK(sess.max_in_flight <= TB376FC_AUDIO_DMA_PERIOD_SLOTS);

        tb376fc_audio_spf_set_diag(nullptr, nullptr);
    }

    // 18D. Single-SG fallback GRAPH_START in open_and_start requires BOTH SG_ID_PLAYBACK and SG_ID_TDM_DEV
    {
        /* Case 1: 2-SG fails, SG_ID_PLAYBACK fails, SG_ID_TDM_DEV succeeds -> MUST FAIL (never mask PLAYBACK err!) */
        auto loop1 = std::make_unique<MockAdspGlinkLoop>();
        loop1->init();
        loop1->failStart2Sg = true;
        loop1->failStartPlaybackSg = true;
        loop1->failStartTdmSg = false;
        Tb376fcAudioSpfSession s1{};
        CHECK(tb376fc_audio_spf_session_init(&s1, &loop1->host, &loop1->hostOps, loop1->hostLcid) == TB376FC_AUDIO_OK);
        s1.dma_iova32 = 0x00100000ull;
        s1.dma_bytes = TB376FC_AUDIO_DEFAULT_DMA_BYTES;
        CHECK(tb376fc_audio_spf_session_open_and_start(&s1, 64u, 10u) == TB376FC_AUDIO_ERR_SPF_STATE);
        CHECK(s1.state == TB376FC_AUDIO_SPF_PREPARED);
        CHECK(s1.start_probe_bits == 0x11u);

        /* Case 2: 2-SG fails, SG_ID_PLAYBACK succeeds, SG_ID_TDM_DEV fails -> MUST FAIL */
        auto loop2 = std::make_unique<MockAdspGlinkLoop>();
        loop2->init();
        loop2->failStart2Sg = true;
        loop2->failStartPlaybackSg = false;
        loop2->failStartTdmSg = true;
        Tb376fcAudioSpfSession s2{};
        CHECK(tb376fc_audio_spf_session_init(&s2, &loop2->host, &loop2->hostOps, loop2->hostLcid) == TB376FC_AUDIO_OK);
        s2.dma_iova32 = 0x00100000ull;
        s2.dma_bytes = TB376FC_AUDIO_DEFAULT_DMA_BYTES;
        CHECK(tb376fc_audio_spf_session_open_and_start(&s2, 64u, 10u) == TB376FC_AUDIO_ERR_SPF_STATE);
        CHECK(s2.state == TB376FC_AUDIO_SPF_PREPARED);
        CHECK(s2.start_probe_bits == 0x02u);

        /* Case 3: 2-SG fails, BOTH single-SG starts succeed -> PASS */
        auto loop3 = std::make_unique<MockAdspGlinkLoop>();
        loop3->init();
        loop3->failStart2Sg = true;
        loop3->failStartPlaybackSg = false;
        loop3->failStartTdmSg = false;
        Tb376fcAudioSpfSession s3{};
        CHECK(tb376fc_audio_spf_session_init(&s3, &loop3->host, &loop3->hostOps, loop3->hostLcid) == TB376FC_AUDIO_OK);
        s3.dma_iova32 = 0x00100000ull;
        s3.dma_bytes = TB376FC_AUDIO_DEFAULT_DMA_BYTES;
        CHECK(tb376fc_audio_spf_session_open_and_start(&s3, 64u, 10u) == TB376FC_AUDIO_OK);
        CHECK(s3.state == TB376FC_AUDIO_SPF_STARTED);
        CHECK(s3.start_probe_bits == 0x13u);
    }
}

// ============================================================================
// Suite 19: Partial AW88461 PWDN Cleanup, Idle SPF Quiesce & Mic+DP RPMh Hold
// ============================================================================
static void suite19_aw_partial_pwdn_idle_spf_and_mic_rpmh(void) {
    // 19A. Mid-Phase-1 stopIO after only chip 0 clears PWDN (0xf352):
    //      powered_on MUST be true immediately so stopIO/safety-net returns chip 0 to 0xf353!
    {
        MockAwQuadBus bus{};
        Tb376fcAudioHwOps ops{};
        Tb376fcAudioAwState aw{};
        initMockAwQuad(&bus, &ops, &aw, false);
        uint32_t phase = TB376FC_AUDIO_AW_UNMUTE_IDLE;
        uint32_t tries = 0u, substep = 0u, waitUs = 0u;

        CHECK(!aw.powered_on && aw.muted);
        CHECK(tb376fc_audio_aw_power_on_step_paced(
                  &ops, &aw, 98u, &phase, &tries, &substep, &waitUs) == TB376FC_AUDIO_OK);
        CHECK(phase == TB376FC_AUDIO_AW_UNMUTE_IDLE && substep == 1u);
        CHECK(bus.regs[0][TB376FC_AUDIO_AW_REG_SYSCTRL] == 0xf352u);
        CHECK(bus.regs[1][TB376FC_AUDIO_AW_REG_SYSCTRL] == 0xf353u);
        CHECK(aw.powered_on && aw.muted);
        CHECK(tb376fc_audio_idle_needs_aw_mute(false, false, false, aw.powered_on));

        /* Aborting immediately returns ALL verified chips back to 0xf353 idle! */
        CHECK(tb376fc_audio_aw_set_stream_active(&ops, &aw, false, 0u) == TB376FC_AUDIO_OK);
        CHECK(!aw.powered_on && aw.muted);
        for (uint32_t c = 0u; c < 4u; ++c) {
            CHECK(bus.regs[c][TB376FC_AUDIO_AW_REG_SYSCTRL] == 0xf353u);
        }
        CHECK(!tb376fc_audio_idle_needs_aw_mute(false, false, false, aw.powered_on));
    }

    // 19B. I2C NACK on chip 2 during paced Phase 1 + best-effort shutdown of healthy chips 0, 1, 3
    {
        MockAwQuadBus bus{};
        Tb376fcAudioHwOps ops{};
        Tb376fcAudioAwState aw{};
        initMockAwQuad(&bus, &ops, &aw, false);
        bus.failWriteChMask = static_cast<uint8_t>(1u << 2);
        uint32_t phase = TB376FC_AUDIO_AW_UNMUTE_IDLE;
        uint32_t tries = 0u, substep = 0u, waitUs = 0u;

        CHECK(tb376fc_audio_aw_power_on_step_paced(
                  &ops, &aw, 98u, &phase, &tries, &substep, &waitUs) == TB376FC_AUDIO_OK);
        CHECK(tb376fc_audio_aw_power_on_step_paced(
                  &ops, &aw, 98u, &phase, &tries, &substep, &waitUs) == TB376FC_AUDIO_OK);
        CHECK(aw.powered_on && bus.regs[0][TB376FC_AUDIO_AW_REG_SYSCTRL] == 0xf352u &&
              bus.regs[1][TB376FC_AUDIO_AW_REG_SYSCTRL] == 0xf352u);
        /* Chip 2 NACKs during Phase 1 -> aw.powered_on remains true! */
        CHECK(tb376fc_audio_aw_power_on_step_paced(
                  &ops, &aw, 98u, &phase, &tries, &substep, &waitUs) != TB376FC_AUDIO_OK);
        CHECK(aw.powered_on);

        /* Disable continues past NACKing chip 2 so healthy chips 0, 1, 3 ALL return to 0xf353! */
        CHECK(tb376fc_audio_aw_set_stream_active(&ops, &aw, false, 0u) != TB376FC_AUDIO_OK);
        CHECK(!aw.powered_on && aw.muted);
        CHECK(bus.regs[0][TB376FC_AUDIO_AW_REG_SYSCTRL] == 0xf353u);
        CHECK(bus.regs[1][TB376FC_AUDIO_AW_REG_SYSCTRL] == 0xf353u);
        CHECK(bus.regs[3][TB376FC_AUDIO_AW_REG_SYSCTRL] == 0xf353u);

        /* Non-paced enable with chip 2 NACK also rolls healthy chips 0 & 1 back to 0xf353! */
        CHECK(tb376fc_audio_aw_set_stream_active(&ops, &aw, true, 92u) != TB376FC_AUDIO_OK);
        CHECK(!aw.powered_on && aw.muted);
        CHECK(bus.regs[0][TB376FC_AUDIO_AW_REG_SYSCTRL] == 0xf353u);
        CHECK(bus.regs[1][TB376FC_AUDIO_AW_REG_SYSCTRL] == 0xf353u);
    }

    // 19C. Idle SPF quiesce safety-net predicate & end-to-end quiesce (including hwMuted == true!)
    {
        CHECK(tb376fc_audio_idle_needs_spf_quiesce(false, true, TB376FC_AUDIO_SPF_STARTED, 0u, false));
        CHECK(!tb376fc_audio_idle_needs_spf_quiesce(false, true, TB376FC_AUDIO_SPF_STARTED, 0u, true));
        CHECK(!tb376fc_audio_idle_needs_spf_quiesce(false, true, TB376FC_AUDIO_SPF_STARTED, 1u, false));
        CHECK(!tb376fc_audio_idle_needs_spf_quiesce(false, true, TB376FC_AUDIO_SPF_STOPPED, 0u, false));
        CHECK(!tb376fc_audio_idle_needs_spf_quiesce(true,  true, TB376FC_AUDIO_SPF_STARTED, 0u, false));
        CHECK(!tb376fc_audio_idle_needs_spf_quiesce(false, false, TB376FC_AUDIO_SPF_STARTED, 0u, false));

        /* End-to-end: aborted stopIO->startIO->stopIO leaves SPF STARTED (graph_quiesced == 0) */
        auto loop = std::make_unique<MockAdspGlinkLoop>();
        loop->init();
        Tb376fcAudioSpfSession sess{};
        CHECK(tb376fc_audio_spf_session_init(&sess, &loop->host, &loop->hostOps, loop->hostLcid) == TB376FC_AUDIO_OK);
        sess.state = TB376FC_AUDIO_SPF_STARTED;
        sess.mem_map_handle = 0x1001u;
        sess.dma_iova32 = 0x00100000ull;
        sess.dma_bytes = TB376FC_AUDIO_DEFAULT_DMA_BYTES;
        sess.shm_offset_mode = true;
        Tb376fcAudioSpfDiag diag{};
        tb376fc_audio_spf_diag_init(&diag);
        tb376fc_audio_spf_set_diag(&sess, &diag);

        bool idleQuiesceTried = false;
        CHECK(tb376fc_audio_idle_needs_spf_quiesce(false, true, sess.state, diag.graph_quiesced, idleQuiesceTried));
        CHECK(tb376fc_audio_spf_stream_quiesce(&sess, &diag, 64u, 10u) == TB376FC_AUDIO_OK);
        idleQuiesceTried = true;
        CHECK(sess.state == TB376FC_AUDIO_SPF_STOPPED && diag.graph_quiesced == 1u);
        CHECK(!tb376fc_audio_idle_needs_spf_quiesce(false, true, sess.state, diag.graph_quiesced, idleQuiesceTried));
        tb376fc_audio_spf_set_diag(nullptr, nullptr);
    }

    // 19D. Screen-off Mic TX + DP Audio concurrent RPMh holds & 500 Hz wake-storm suppression
    {
        Tb376fcAudioRpmhRefcount ref{};
        tb376fc_t4_audio_rpmh_init(&ref, 0u, 200u);
        tb376fc_t4_audio_rpmh_note_boot_voted(&ref, 0u, 1000ull);
        Tb376fcAudioRpmhEnv env{ 4u, 0u, TB376FC_T4_S2IDLE_STATE_SLEEP, 0u, 0u, 0u, 2000ull };
        Tb376fcT4RpmhCmd cmds[TB376FC_T4_AUDIO_RPMH_BATCH_LEN]{};
        uint32_t nCmds = 0u, needRev = 0u;

        /* Acquire dedicated Mic stream hold while screen is off (refcount 0 -> 1) */
        CHECK(tb376fc_t4_audio_rpmh_acquire(&ref, env.now_ms, &needRev, cmds, &nCmds) == 1);
        CHECK(ref.refcount == 1u && needRev == 0u);
        CHECK(tb376fc_t4_audio_cx_collapse_allowed(&env, ref.refcount) == 0u);

        /* 100 transient GPR AudioHwAndRpmhGuard calls while Mic holds ref:
         * ZERO spurious wakeAudioWorker() triggers and ZERO S2Idle drops even across 5 seconds! */
        uint32_t spuriousWakes = 0u;
        for (uint32_t i = 0u; i < 100u; ++i) {
            const uint64_t t = 2000ull + static_cast<uint64_t>(i) * 50ull;
            CHECK(tb376fc_t4_audio_rpmh_acquire(&ref, t, &needRev, cmds, &nCmds) == 1);
            CHECK(ref.refcount == 2u && needRev == 0u);
            CHECK(tb376fc_t4_audio_rpmh_release(&ref, t) == 1);
            CHECK(ref.refcount == 1u);
            if (tb376fc_audio_rpmh_guard_should_wake(ref.refcount, env.panel_on, false)) {
                spuriousWakes += 1u;
            }
            env.now_ms = t;
            CHECK(tb376fc_t4_audio_rpmh_poll_sleep(&ref, &env, cmds, &nCmds) == TB376FC_T4_RPMH_ACTION_NONE);
        }
        CHECK(spuriousWakes == 0u && ref.voted_active == 1u);

        /* Concurrent DP Audio hold (refcount 1 -> 2), then DP releases (2 -> 1): Mic still protects rails! */
        CHECK(tb376fc_t4_audio_rpmh_acquire(&ref, 7000ull, &needRev, cmds, &nCmds) == 1);
        CHECK(ref.refcount == 2u);
        CHECK(tb376fc_t4_audio_rpmh_release(&ref, 7100ull) == 1);
        CHECK(ref.refcount == 1u);
        CHECK(!tb376fc_audio_rpmh_guard_should_wake(ref.refcount, 0u, false));
        CHECK(tb376fc_t4_audio_cx_collapse_allowed(&env, ref.refcount) == 0u);

        /* Mic stops & releases hold (1 -> 0): wakes audioWorkerThread ONCE, then drops cleanly after 200 ms! */
        CHECK(tb376fc_t4_audio_rpmh_release(&ref, 7200ull) == 1);
        CHECK(ref.refcount == 0u);
        CHECK(tb376fc_audio_rpmh_guard_should_wake(ref.refcount, 0u, false));
        CHECK(!tb376fc_audio_rpmh_guard_should_wake(ref.refcount, 1u, false)); /* panel ON needs no wake */
        env.now_ms = 7200ull;
        CHECK(tb376fc_t4_audio_rpmh_poll_sleep(&ref, &env, cmds, &nCmds) == TB376FC_T4_RPMH_ACTION_NONE);
        env.now_ms = 7450ull;
        CHECK(tb376fc_t4_audio_rpmh_poll_sleep(&ref, &env, cmds, &nCmds) == TB376FC_T4_RPMH_ACTION_DROP);
        tb376fc_t4_audio_rpmh_commit_drop(&ref, 1);
        CHECK(ref.voted_active == 0u);

        /* Mic starts while rails are dropped: acquire requests revote -> wakes audioWorkerThread once! */
        CHECK(tb376fc_t4_audio_rpmh_acquire(&ref, 8000ull, &needRev, cmds, &nCmds) == 1);
        CHECK(needRev == 1u && nCmds == TB376FC_T4_AUDIO_RPMH_BATCH_LEN);
        tb376fc_t4_audio_rpmh_commit_revote(&ref, 1);
        CHECK(tb376fc_audio_rpmh_guard_should_wake(ref.refcount, 0u, true));
        CHECK(tb376fc_t4_audio_rpmh_release(&ref, 8100ull) == 1);
        CHECK(ref.refcount == 0u);
    }

    /* 19F. Synthetic 4-channel AW88461 ACF container parse, UFS fw_read load, and weak 0 B fallback */
    {
        auto wr16 = [](std::vector<uint8_t> &b, size_t off, uint16_t v) {
            b[off + 0u] = static_cast<uint8_t>(v & 0xffu);
            b[off + 1u] = static_cast<uint8_t>((v >> 8) & 0xffu);
        };
        auto wr32 = [](std::vector<uint8_t> &b, size_t off, uint32_t v) {
            b[off + 0u] = static_cast<uint8_t>(v & 0xffu);
            b[off + 1u] = static_cast<uint8_t>((v >> 8) & 0xffu);
            b[off + 2u] = static_cast<uint8_t>((v >> 16) & 0xffu);
            b[off + 3u] = static_cast<uint8_t>((v >> 24) & 0xffu);
        };

        const uint32_t hdrLen = 0x50u;
        const uint32_t ddtNum = 4u;
        const uint32_t ddtSize = ddtNum * 0x60u;
        const uint32_t profPairs = 5u;
        const uint32_t profLen = 0x3cu + profPairs * 4u;
        std::vector<uint8_t> acf(hdrLen + ddtSize + ddtNum * profLen, 0u);

        wr32(acf, 0x00u, TB376FC_AUDIO_ACF_MAGIC);
        std::memcpy(acf.data() + 0x04u, "SYNTH-TB376FC", 13u);
        std::memcpy(acf.data() + 0x1cu, "synthetic", 9u);
        wr32(acf, 0x34u, ddtSize);
        wr32(acf, 0x38u, ddtNum);
        wr32(acf, 0x3cu, hdrLen);
        wr32(acf, 0x40u, 0x01000000u);

        for (uint32_t ch = 0u; ch < ddtNum; ++ch) {
            const size_t eOff = hdrLen + ch * 0x60u;
            const size_t pOff = hdrLen + ddtSize + ch * profLen;
            wr32(acf, pOff + 0x04u, 0x01000000u);
            wr32(acf, pOff + 0x10u, profPairs * 4u);
            wr32(acf, pOff + 0x20u, 2u);
            wr32(acf, pOff + 0x24u, 2u);

            const uint16_t pairs[5][2] = {
                { TB376FC_AUDIO_AW_REG_SYSCTRL,  0xf353u },
                { TB376FC_AUDIO_AW_REG_SYSCTRL2, 0x0008u },
                { TB376FC_AUDIO_AW_REG_I2SCFG1,  0x14c8u },
                { TB376FC_AUDIO_AW_REG_I2SCFG2,  0x01a0u },
                { TB376FC_AUDIO_AW_REG_I2SCFG3,  0x0210u },
            };
            for (uint32_t p = 0u; p < profPairs; ++p) {
                wr16(acf, pOff + 0x3cu + p * 4u, pairs[p][0]);
                wr16(acf, pOff + 0x3cu + p * 4u + 2u, pairs[p][1]);
            }
            uint32_t sum = 0u;
            for (uint32_t k = 4u; k < profLen; ++k) sum += acf[pOff + k];
            wr32(acf, pOff + 0x00u, sum);
            const uint8_t crc = tb376fc_audio_aw_crc8(acf.data() + pOff, profLen);

            std::memcpy(acf.data() + eOff + 0x04u, "aw88461", 7u);
            wr16(acf, eOff + 0x14u, static_cast<uint16_t>(ch));
            wr32(acf, eOff + 0x1cu, 4u);
            wr32(acf, eOff + 0x20u, profLen);
            wr32(acf, eOff + 0x24u, static_cast<uint32_t>(pOff));
            wr32(acf, eOff + 0x28u, crc);
            std::memcpy(acf.data() + eOff + 0x2cu, "Music", 5u);
            wr32(acf, eOff + 0x4cu, TB376FC_AUDIO_AW_CHIPID_2308);
        }

        Tb376fcAudioAcfImage parsed{};
        CHECK(tb376fc_audio_aw_parse_acf(acf.data(), acf.size(), TB376FC_AUDIO_AW_CHIPID_2308, &parsed) == TB376FC_AUDIO_OK);
        CHECK(parsed.valid && parsed.ddt_entries == 4u);
        for (uint32_t ch = 0u; ch < 4u; ++ch) {
            CHECK(parsed.ch[ch].valid && parsed.ch[ch].reg_count == 5u && parsed.ch[ch].init_vol_raw == 8u);
        }

        /* Weak 0 B in-repo default fails closed when UFS fw_read is unavailable */
        Tb376fcAudioAcfImage loaded{};
        bool usedUfs = true;
        CHECK(tb376fc_audio_aw_load_acf(nullptr, nullptr, nullptr, 0u, &loaded, &usedUfs) == TB376FC_AUDIO_ERR_ACF_FORMAT);
        CHECK(!usedUfs && !loaded.valid);

        /* UFS fw_read path loads and validates synthetic ACF cleanly */
        auto mockFwRead = [](void *ctx, const char *relPath, void *dst, size_t cap, size_t *outBytes) -> int {
            const auto *src = static_cast<const std::vector<uint8_t> *>(ctx);
            if (!src || !relPath || std::strcmp(relPath, "adsp/aw882xx_acf.bin") != 0 || cap < src->size()) {
                return -1;
            }
            std::memcpy(dst, src->data(), src->size());
            *outBytes = src->size();
            return TB376FC_UFS_FW_OK;
        };
        std::vector<uint8_t> scratch(8192u, 0u);
        CHECK(tb376fc_audio_aw_load_acf(mockFwRead, &acf, scratch.data(), scratch.size(), &loaded, &usedUfs) == TB376FC_AUDIO_OK);
        CHECK(usedUfs && loaded.valid);

        /* Tampered payload byte fails CRC8 check */
        acf.back() ^= 0xffu;
        CHECK(tb376fc_audio_aw_parse_acf(acf.data(), acf.size(), TB376FC_AUDIO_AW_CHIPID_2308, &parsed) == TB376FC_AUDIO_ERR_ACF_CRC);
    }
}

int main(void) {
    suite1_aud_sleep_01_backoff_and_wake();
    suite2_aud_ramp_01_all4_sysst_and_hw_mute();
    suite3_aud_ramp_01_dsp_ramp_after_hmute();
    suite4_aud_pop_01_smooth_fadeout_and_quiesce_zero();
    suite5_ch_nz_per_slot_telemetry();
    suite6_aud_orient_01_4sp_matrix();
    suite7_aud_zt_01_prime_fifo_absorption();
    suite8_aud_zt_01_target_in_flight_no_freeze_and_stopio_slots();
    suite9_aud_zt_01_long_stream_hals_ioclk_and_jitter();
    suite10_aud_zt_01_bounded_10s_midstream_heartbeat();
    suite11_aud_zt_01_live_v6_startup_repro_and_wrap1_cal();
    suite12_v8_startup_trace_latency_and_deadband();
    suite13_v9_paced_aw_unmute_and_audt_tap();
    suite14_v10_downstream_spf_lifecycle_and_diag();
    suite15_dp_audio_gpr_3way_demux();
    suite16_wifi_stage1_event_stagger();
    suite17_spf_get_state_timeout_retry();
    suite18_spf_resume_flush_and_fallback_sg_guards();
    suite19_aw_partial_pwdn_idle_spf_and_mic_rpmh();
    std::printf(
        "[tb376fc-audio-test] PASS: 19/19 suites (%u assertions) — AUD-SLEEP-01, AUD-RAMP-01, "
        "AUD-POP-01, ch_nz[4]/tdm_nz[4], AUD-ORIENT-01, AUD-ZT-01, v8 trace, "
        "v9 paced AW88461/AUDT tap, v10 SPF EOS/STOP/FLUSH/RESUME + DONE_V2 + AW88461 diag, "
        "3-way DP GPR demux + RPMh hold, Wi-Fi WLFW event stagger, SPF timeout retry, "
        "SPF resume mute/flush/single-SG fallback guards, partial AW PWDN + idle SPF + Mic RPMh hold\n",
        static_cast<unsigned>(gChecks));
    return 0;
}
