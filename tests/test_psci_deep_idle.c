/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Host ISO C11 ASan+UBSan unit test for `osfmk/arm64/tb376fc_psci_deep_idle.h`:
 *   - `tb376fc_psci_4b2_resolve_def_ipi_us()` opt-in default 0 & [100..5000] us clamp
 *   - `tb376fc_psci_4b2_s2idle_user_idle_level()` S2Idle 128 vs awake 0 timer slop
 *   - Deferred-IPI FSM (`def_ipi_arm`, `cancel`, `selfwake`, `set_s2idle`, `irq_dispatch`)
 *     including AST_URGENT min-deadline bound, memtimer restore on cancel, and ev=wake flush
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "tb376fc_psci_deep_idle.h"

static void
test_resolve_def_ipi_us(void)
{
	/* Mode 4 (Cluster-PD) defaults to 0 (opt-in only) when boot-arg omitted */
	assert(TB376FC_PSCI_DEF_IPI_DEFAULT_US == 0U);
	assert(tb376fc_psci_4b2_resolve_def_ipi_us(TB376FC_PSCI_IDLE_MODE_CLUSTER_PD, 0, 0U) == 0U);

	/* Explicit tb376fc-psci-def-ipi-us=0 kill-switch cleanly disables even in mode 4 */
	assert(tb376fc_psci_4b2_resolve_def_ipi_us(TB376FC_PSCI_IDLE_MODE_CLUSTER_PD, 1, 0U) == 0U);

	/* Explicit non-zero boot-arg clamps to [100..5000] us */
	assert(tb376fc_psci_4b2_resolve_def_ipi_us(TB376FC_PSCI_IDLE_MODE_CLUSTER_PD, 1, 1U) == 100U);
	assert(tb376fc_psci_4b2_resolve_def_ipi_us(TB376FC_PSCI_IDLE_MODE_CLUSTER_PD, 1, 99U) == 100U);
	assert(tb376fc_psci_4b2_resolve_def_ipi_us(TB376FC_PSCI_IDLE_MODE_CLUSTER_PD, 1, 100U) == 100U);
	assert(tb376fc_psci_4b2_resolve_def_ipi_us(TB376FC_PSCI_IDLE_MODE_CLUSTER_PD, 1, 1500U) == 1500U);
	assert(tb376fc_psci_4b2_resolve_def_ipi_us(TB376FC_PSCI_IDLE_MODE_CLUSTER_PD, 1, 5000U) == 5000U);
	assert(tb376fc_psci_4b2_resolve_def_ipi_us(TB376FC_PSCI_IDLE_MODE_CLUSTER_PD, 1, 99999U) == 5000U);

	/* Mode 3 (CPU0 Core-PC without Cluster-PD): default 0, opt-in via boot-arg */
	assert(tb376fc_psci_4b2_resolve_def_ipi_us(TB376FC_PSCI_IDLE_MODE_CPU0_PC, 0, 0U) == 0U);
	assert(tb376fc_psci_4b2_resolve_def_ipi_us(TB376FC_PSCI_IDLE_MODE_CPU0_PC, 1, 1200U) == 1200U);
	assert(tb376fc_psci_4b2_resolve_def_ipi_us(TB376FC_PSCI_IDLE_MODE_CPU0_PC, 1, 0U) == 0U);

	/* Modes 0/1/2 (WFI / Retention / Stage 4B-1) ALWAYS return 0 regardless of boot-arg */
	assert(tb376fc_psci_4b2_resolve_def_ipi_us(TB376FC_PSCI_IDLE_MODE_WFI, 0, 0U) == 0U);
	assert(tb376fc_psci_4b2_resolve_def_ipi_us(TB376FC_PSCI_IDLE_MODE_WFI, 1, 2000U) == 0U);
	assert(tb376fc_psci_4b2_resolve_def_ipi_us(TB376FC_PSCI_IDLE_MODE_RETENTION, 1, 2000U) == 0U);
	assert(tb376fc_psci_4b2_resolve_def_ipi_us(TB376FC_PSCI_IDLE_MODE_PC, 1, 2000U) == 0U);
}

static void
test_user_idle_level(void)
{
	assert(TB376FC_PSCI_S2IDLE_USER_IDLE_LEVEL == 128);
	assert(TB376FC_PSCI_AWAKE_USER_IDLE_LEVEL == 0);
	assert(tb376fc_psci_4b2_s2idle_user_idle_level(0U) == 0);
	assert(tb376fc_psci_4b2_s2idle_user_idle_level(1U) == 128);
	assert(tb376fc_psci_4b2_s2idle_user_idle_level(3U) == 128);
}

static void
test_def_ipi_fsm_coalesce_and_flush(void)
{
	const uint64_t EOAT = UINT64_C(0xffffffffffffffff);
	const uint32_t TICKS_2MS = 48000U; /* 2000 us @ 24 MHz */
	Tb376fcPsci4b2Runtime rt;
	uint32_t i;
	uint32_t need_arm = 0U;
	uint32_t need_disarm = 0U;
	uint32_t need_rearm = 0U;
	uint64_t pop = EOAT;
	uint32_t sgi_mask = 0U;

	tb376fc_psci_4b2_runtime_init(&rt, EOAT);
	rt.memtimer_ready = 1U;
	rt.def_ipi_us = 2000U;
	rt.def_ipi_ticks = TICKS_2MS;
	for (i = 0U; i < TB376FC_PSCI_4B1_MAX_CPUS; ++i) {
		rt.cpu_mpidr[i] = (uint64_t)i << 8;
	}

	/* 1. Inactive while awake: arm returns 0 (immediate SGI path) */
	assert(tb376fc_psci_4b2_def_ipi_arm(&rt, 2U, 0, 1000000ULL, EOAT, &need_arm, &pop) == 0);
	assert(need_arm == 0U && rt.def_ipi_pending_mask == 0U);

	/* 2. Enter S2Idle SLEEP -> def_ipi arms onto memtimer, earlier than existing collapsed pop */
	tb376fc_psci_4b2_def_ipi_set_s2idle(&rt, 1U, 0U, 1000000ULL, EOAT, &need_disarm, &need_rearm, &pop, &sgi_mask);
	assert(rt.def_ipi_s2idle_active == 1U && sgi_mask == 0U);

	rt.collapsed_mask = (1U << 2) | (1U << 3);
	rt.cpu_deadline[2] = 2000000ULL;
	rt.cpu_deadline[3] = 2500000ULL;
	rt.armed_pop = 2000000ULL;

	assert(tb376fc_psci_4b2_def_ipi_arm(&rt, 2U, 0, 1000000ULL, EOAT, &need_arm, &pop) == 1);
	assert(need_arm == 1U && pop == 1000000ULL + TICKS_2MS);
	assert(rt.def_ipi_pending_mask == (1U << 2) && rt.def_ipi_armed == 1ULL);

	/* Re-arming same CPU later retains min(old_dl, new_dl) so worst-case latency <= def_ipi_us */
	assert(tb376fc_psci_4b2_def_ipi_arm(&rt, 2U, 0, 1020000ULL, EOAT, &need_arm, &pop) == 1);
	assert(need_arm == 0U && rt.def_ipi_deadline[2] == 1000000ULL + TICKS_2MS);

	/* 3. Cancel before expiry retracts deferred IPI & restores memtimer to collapsed peer deadline */
	assert(tb376fc_psci_4b2_def_ipi_cancel(&rt, 2U, 0U, 1010000ULL, EOAT,
	    &need_disarm, &need_rearm, &pop, &sgi_mask) == 1);
	assert(rt.def_ipi_pending_mask == 0U && rt.def_ipi_saved == 1ULL);
	assert(need_disarm == 0U && need_rearm == 1U && pop == 2000000ULL && sgi_mask == 0U);

	/* 4. Uncancelled deferred IPI expires via memtimer IRQ dispatch & emits SGI-0 relay */
	assert(tb376fc_psci_4b2_def_ipi_arm(&rt, 3U, 0, 1100000ULL, EOAT, &need_arm, &pop) == 1);
	assert(need_arm == 1U && pop == 1100000ULL + TICKS_2MS);
	tb376fc_psci_4b2_irq_dispatch(&rt, 0U, 1100000ULL + TICKS_2MS, EOAT, &need_rearm, &pop, &sgi_mask);
	assert(sgi_mask == (1U << 3) && rt.def_ipi_fired == 1ULL && rt.def_ipi_mt_relay == 1ULL);
	assert(rt.def_ipi_pending_mask == 0U && need_rearm == 1U && pop == 2000000ULL);

	/* 5. Target self-wake clears pending bit cleanly without relay SGI */
	assert(tb376fc_psci_4b2_def_ipi_arm(&rt, 2U, 0, 1200000ULL, EOAT, &need_arm, &pop) == 1);
	assert(tb376fc_psci_4b2_def_ipi_selfwake(&rt, 2U, 1210000ULL, EOAT,
	    &need_disarm, &need_rearm, &pop, &sgi_mask) == 1);
	assert(rt.def_ipi_pending_mask == 0U && rt.def_ipi_selfwake == 1ULL && sgi_mask == 0U);

	/* 6. S2Idle ev=wake immediately flushes all pending deferred IPIs via SGI-0 */
	assert(tb376fc_psci_4b2_def_ipi_arm(&rt, 2U, 0, 1300000ULL, EOAT, &need_arm, &pop) == 1);
	assert(tb376fc_psci_4b2_def_ipi_arm(&rt, 3U, 0, 1300000ULL, EOAT, &need_arm, &pop) == 1);
	tb376fc_psci_4b2_def_ipi_set_s2idle(&rt, 0U, 0U, 1305000ULL, EOAT,
	    &need_disarm, &need_rearm, &pop, &sgi_mask);
	assert(rt.def_ipi_s2idle_active == 0U && rt.def_ipi_pending_mask == 0U);
	assert(sgi_mask == ((1U << 2) | (1U << 3)) && rt.def_ipi_flushed == 2ULL);
}

static void
test_unclamped_deadline_and_long_timers(void)
{
	const uint64_t EOAT = UINT64_C(0xffffffffffffffff);
	const uint64_t NOW = UINT64_C(2400000000); /* 100 s @ 24 MHz */
	const uint64_t TICKS_60S = UINT64_C(60) * UINT64_C(24000000);   /* 0x55d4a800 (> old 0x50000000 bug!) */
	const uint64_t TICKS_300S = UINT64_C(300) * UINT64_C(24000000); /* > 0x7fffffff decrementer clamp! */
	const uint32_t MIN_GOLD = 108000U;  /* 4.5 ms @ 24 MHz */
	const uint32_t MIN_PRIME = 156000U; /* 6.5 ms @ 24 MHz */
	const uint32_t MIN_L3OFF = 240000U; /* 10.0 ms @ 24 MHz */
	Tb376fcPsci4b2Runtime rt;
	Tb376fcPsci4b2EnterPlan plan;
	uint32_t need_rearm = 0U;
	uint64_t rearm_pop = EOAT;
	uint32_t sgi_mask = 0U;
	uint32_t i;

	/* 1. Pure unclamped deadline resolution matching arm_timer.c:timer_resync_deadlines() */
	assert(tb376fc_psci_4b2_resolve_cpu_deadline(0, EOAT, 0ULL, EOAT, EOAT) == EOAT);
	assert(tb376fc_psci_4b2_resolve_cpu_deadline(1, NOW + 1000ULL, 0ULL, EOAT, EOAT) == EOAT);
	assert(tb376fc_psci_4b2_resolve_cpu_deadline(0, 0ULL, 0ULL, 0ULL, EOAT) == EOAT);
	assert(tb376fc_psci_4b2_is_timerless_pop(NOW, EOAT, EOAT) == 1);

	/* Real 60 s and 300 s timers MUST NOT be classified timerless */
	assert(tb376fc_psci_4b2_resolve_cpu_deadline(0, NOW + TICKS_60S, 0ULL, EOAT, EOAT) == NOW + TICKS_60S);
	assert(tb376fc_psci_4b2_is_timerless_pop(NOW, NOW + TICKS_60S, EOAT) == 0);
	assert(tb376fc_psci_4b2_resolve_cpu_deadline(0, NOW + TICKS_300S, 0ULL, EOAT, EOAT) == NOW + TICKS_300S);
	assert(tb376fc_psci_4b2_is_timerless_pop(NOW, NOW + TICKS_300S, EOAT) == 0);

	/* idle_timer_deadline & running_timers_deadline precedence and expired-rtclock handling */
	assert(tb376fc_psci_4b2_resolve_cpu_deadline(1, NOW + 500ULL, NOW + TICKS_60S, EOAT, EOAT) == NOW + TICKS_60S);
	assert(tb376fc_psci_4b2_resolve_cpu_deadline(0, NOW + TICKS_300S, NOW + TICKS_60S, EOAT, EOAT) == NOW + TICKS_60S);
	assert(tb376fc_psci_4b2_resolve_cpu_deadline(0, NOW + TICKS_300S, NOW + TICKS_60S, NOW + 500000ULL, EOAT) == NOW + 500000ULL);

	/* 2. Truly timerless core in S2Idle enters Core-PC/Cluster-PD with ZERO memtimer arms */
	tb376fc_psci_4b2_runtime_init(&rt, EOAT);
	rt.memtimer_ready = 1U;
	for (i = 0U; i < TB376FC_PSCI_4B1_MAX_CPUS; ++i) {
		rt.cpu_mpidr[i] = (uint64_t)i << 8;
	}
	tb376fc_psci_4b2_plan_enter(
	    TB376FC_PSCI_IDLE_MODE_CLUSTER_PD, 0, 0, 0, 1, 1,
	    0U, 0x01U, TB376FC_T4_S2IDLE_STATE_SLEEP, 0, 0,
	    NOW, EOAT, EOAT, TB376FC_PSCI_4B1_PRIME_MIN_RES_US,
	    MIN_GOLD, MIN_PRIME, MIN_L3OFF, 5U, 4U,
	    UINT64_C(0x80001000), UINT64_C(0x80002000), 1, &rt, &plan);
	assert(plan.base.action == TB376FC_PSCI_ACTION_PC);
	assert(plan.is_cluster_state == 1U);
	assert(plan.need_arm_memtimer == 0U && rt.armed_pop == EOAT);
	assert(rt.cpu_deadline[0] == EOAT);

	/* 3. Real 60 s timer arms memtimer cleanly AND still qualifies for Cluster L3-off */
	tb376fc_psci_4b2_runtime_init(&rt, EOAT);
	rt.memtimer_ready = 1U;
	for (i = 0U; i < TB376FC_PSCI_4B1_MAX_CPUS; ++i) {
		rt.cpu_mpidr[i] = (uint64_t)i << 8;
	}
	tb376fc_psci_4b2_plan_enter(
	    TB376FC_PSCI_IDLE_MODE_CLUSTER_PD, 0, 0, 0, 1, 1,
	    2U, 0x04U, TB376FC_T4_S2IDLE_STATE_SLEEP, 0, 0,
	    NOW, NOW + TICKS_60S, EOAT, TB376FC_PSCI_4B1_PRIME_MIN_RES_US,
	    MIN_GOLD, MIN_PRIME, MIN_L3OFF, 5U, 4U,
	    UINT64_C(0x80001000), UINT64_C(0x80002000), 1, &rt, &plan);
	assert(plan.base.action == TB376FC_PSCI_ACTION_PC);
	assert(plan.is_cluster_state == 1U);
	assert(plan.need_arm_memtimer == 1U && plan.arm_target_pop == NOW + TICKS_60S);
	assert(rt.cpu_deadline[2] == NOW + TICKS_60S && rt.armed_pop == NOW + TICKS_60S);

	/* 4. Real 300 s timer (> 89.48 s clamp): arms memtimer with clamped hw delta,
	 *    intermediate rollover IRQ re-arms without premature SGI, final expiry wakes CPU 2! */
	tb376fc_psci_4b2_runtime_init(&rt, EOAT);
	rt.memtimer_ready = 1U;
	for (i = 0U; i < TB376FC_PSCI_4B1_MAX_CPUS; ++i) {
		rt.cpu_mpidr[i] = (uint64_t)i << 8;
	}
	tb376fc_psci_4b2_plan_enter(
	    TB376FC_PSCI_IDLE_MODE_CLUSTER_PD, 0, 0, 0, 1, 1,
	    2U, 0x05U, TB376FC_T4_S2IDLE_STATE_SLEEP, 0, 0,
	    NOW, NOW + TICKS_300S, EOAT, TB376FC_PSCI_4B1_PRIME_MIN_RES_US,
	    MIN_GOLD, MIN_PRIME, MIN_L3OFF, 5U, 4U,
	    UINT64_C(0x80001000), UINT64_C(0x80002000), 1, &rt, &plan);
	assert(plan.base.action == TB376FC_PSCI_ACTION_PC);
	assert(plan.need_arm_memtimer == 1U && plan.arm_target_pop == NOW + TICKS_300S);
	assert(rt.cpu_deadline[2] == NOW + TICKS_300S);
	/* Hardware delta clamps safely to 0x7fffffff mach ticks (24 MHz -> 19.2 MHz scale 5/4) */
	assert(tb376fc_psci_4b2_scale_mach_to_cnt(TICKS_300S, 5U, 4U) ==
	       tb376fc_psci_4b2_scale_mach_to_cnt(TB376FC_MEMTIMER_MAX_ARM_MACH_TICKS, 5U, 4U));

	/* Intermediate rollover at +89.48 s handled on CPU 0: re-arms to NOW+300s, ZERO SGI to CPU 2 */
	tb376fc_psci_4b2_irq_dispatch(&rt, 0U, NOW + TB376FC_MEMTIMER_MAX_ARM_MACH_TICKS, EOAT,
	    &need_rearm, &rearm_pop, &sgi_mask);
	assert(sgi_mask == 0U && need_rearm == 1U && rearm_pop == NOW + TICKS_300S);

	/* Final expiry at +300 s wakes collapsed CPU 2 via SGI-0 */
	tb376fc_psci_4b2_irq_dispatch(&rt, 0U, NOW + TICKS_300S, EOAT,
	    &need_rearm, &rearm_pop, &sgi_mask);
	assert(sgi_mask == (1U << 2) && need_rearm == 0U && rearm_pop == EOAT);
}

int
main(void)
{
	test_resolve_def_ipi_us();
	test_user_idle_level();
	test_def_ipi_fsm_coalesce_and_flush();
	test_unclamped_deadline_and_long_timers();
	printf("PASS: test_psci_deep_idle (def-ipi opt-in default=0, user-idle slop 128/0, unclamped deadlines, FSM coalesce/relay/selfwake/flush)\n");
	return 0;
}
