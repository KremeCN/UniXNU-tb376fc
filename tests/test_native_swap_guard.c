/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Host ISO C11 ASan+UBSan unit test for `osfmk/vm/tb376fc_swap_guard.h`:
 *   - State (a): normal initial lazy creation before swapfile0 exists
 *   - State (b): failed swapfile0 creation cooldown (< 4 GiB APFS / non-writable)
 *                -> low_on_space & out_of_space return true, Jetsam is NOT suppressed,
 *                enqueue_reg pauses, and vm_swap_put uses 250 ms cooldown breather
 *   - State (c): recovery after free space returns & swapfile0 creation succeeds
 *   - Edge cases: early-boot stop_compaction, cap exhaustion, mid-growth failure,
 *                 compressor RAM exhaustion, hibernate no-block, used > alloced clamp
 */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "tb376fc_swap_guard.h"

static void
test_state_a_initial_lazy_creation(void)
{
	/* Before any swapfile creation attempt: num_files=0, failed=0, success=0 */
	assert(!tb376fc_swap_create_failed_active(0ULL, 0ULL));

	/* Must NOT report low/out of space regardless of can_be_created / unthrottle */
	assert(!tb376fc_vm_swap_low_on_space(0, 24, false, false, 0U, 0U, 2048U, 0ULL, 0ULL));
	assert(!tb376fc_vm_swap_low_on_space(0, 24, false, true,  0U, 0U, 2048U, 0ULL, 0ULL));
	assert(!tb376fc_vm_swap_out_of_space(0, 24, false, false, 0U, 0U, 16U,   0ULL, 0ULL));
	assert(!tb376fc_vm_swap_out_of_space(0, 24, false, true,  0U, 0U, 16U,   0ULL, 0ULL));

	/* Early boot before /private/var APFS mounts (stop_compaction=true): Jetsam stays active */
	assert(!tb376fc_swap_should_suppress_jetsam(true, true, false, false, false));

	/* Post-mount healthy disk before swapfile0 exists: allows lazy creation without premature Jetsam */
	assert(tb376fc_swap_should_suppress_jetsam(true, false, false, false, false));
	assert(tb376fc_vm_swap_should_enqueue_reg(true, false, true, false));
	assert(tb376fc_vm_swap_put_breather_ms(true, false, false) == TB376FC_SWAP_CREATE_WAIT_MS);
}

static void
test_state_b_failed_creation_cooldown(void)
{
	const uint64_t fail_ts = UINT64_C(123456789);

	/* swapfile0 failed (< 4 GiB free or non-writable/RAM fallback) before can_be_created ever set */
	assert(tb376fc_swap_create_failed_active(fail_ts, 0ULL));

	/* Both low_on_space and out_of_space MUST return true (never short-circuit on !can_be_created) */
	assert(tb376fc_vm_swap_low_on_space(0, 24, false, false, 0U, 0U, 2048U, fail_ts, 0ULL));
	assert(tb376fc_vm_swap_low_on_space(0, 24, false, true,  0U, 0U, 2048U, fail_ts, 0ULL));
	assert(tb376fc_vm_swap_out_of_space(0, 24, false, false, 0U, 0U, 16U,   fail_ts, 0ULL));
	assert(tb376fc_vm_swap_out_of_space(0, 24, false, true,  0U, 0U, 16U,   fail_ts, 0ULL));

	/* compressor_needs_to_swap MUST NOT suppress memorystatus_thread_wake() (Jetsam) */
	assert(!tb376fc_swap_should_suppress_jetsam(true, false, true, true, false));
	assert(!tb376fc_swap_should_suppress_jetsam(true, false, true, false, false));
	assert(!tb376fc_swap_should_suppress_jetsam(true, false, false, true, false));

	/* Normal compaction must NOT keep enqueueing segments onto swapout queue while OOS */
	assert(!tb376fc_vm_swap_should_enqueue_reg(true, true, true, false));
	/* Explicit flush_all path remains intact */
	assert(tb376fc_vm_swap_should_enqueue_reg(true, true, false, true));

	/* During 15s creation cooldown (should_create=false), vm_swap_put MUST take a 250 ms breather */
	assert(tb376fc_vm_swap_put_breather_ms(false, false, false) == TB376FC_SWAP_COOLDOWN_BREATHER_MS);
	/* Hibernation flush & stop_compaction never block */
	assert(tb376fc_vm_swap_put_breather_ms(false, true,  false) == 0U);
	assert(tb376fc_vm_swap_put_breather_ms(false, false, true)  == 0U);
}

static void
test_state_c_recovery_and_exhaustion_edges(void)
{
	const uint64_t fail_ts = UINT64_C(123456789);
	const uint64_t ok_ts   = UINT64_C(987654321);

	/* State (c1): space freed -> swapfile0 created with ok_ts > fail_ts (even if fail_ts non-zero) */
	assert(!tb376fc_swap_create_failed_active(fail_ts, ok_ts));
	assert(!tb376fc_vm_swap_low_on_space(1, 24, true, true, 512U, 32U, 2048U, fail_ts, ok_ts));
	assert(!tb376fc_vm_swap_out_of_space(1, 24, true, true, 512U, 32U, 16U,   fail_ts, ok_ts));
	assert(tb376fc_swap_should_suppress_jetsam(true, false, false, false, false));
	assert(tb376fc_vm_swap_should_enqueue_reg(true, false, true, false));

	/* State (c2): fail_ts cleared to 0 on successful creation */
	assert(!tb376fc_swap_create_failed_active(0ULL, ok_ts));
	assert(!tb376fc_vm_swap_low_on_space(1, 24, true, true, 512U, 0U, 2048U, 0ULL, ok_ts));
	assert(!tb376fc_vm_swap_out_of_space(1, 24, true, true, 512U, 0U, 16U,   0ULL, ok_ts));

	/* Mid-growth failure: swapfile0 nearly full (< hiwater/8 = 256) and swapfile1 creation failed */
	assert(tb376fc_swap_create_failed_active(ok_ts + 100ULL, ok_ts));
	assert(tb376fc_vm_swap_low_on_space(1, 24, true, true, 512U, 450U, 2048U, ok_ts + 100ULL, ok_ts));
	assert(!tb376fc_swap_should_suppress_jetsam(true, false, true, false, false));
	/* Plenty of free segs left in swapfile0 -> not yet low even if a later create failed */
	assert(!tb376fc_vm_swap_low_on_space(1, 24, true, true, 512U, 100U, 2048U, ok_ts + 100ULL, ok_ts));

	/* Configured swapfile cap reached (24/24) and exhausted (< 16 free segs) */
	assert(tb376fc_vm_swap_low_on_space(24, 24, true, true, 12288U, 12280U, 2048U, 0ULL, ok_ts));
	assert(tb376fc_vm_swap_out_of_space(24, 24, true, true, 12288U, 12280U, 16U,   0ULL, ok_ts));
	assert(!tb376fc_swap_should_suppress_jetsam(true, false, true, true, false));

	/* Hard compressor RAM shortage ALWAYS wakes Jetsam even when swap is healthy */
	assert(!tb376fc_swap_should_suppress_jetsam(true, false, false, false, true));
	/* Swap disabled -> never suppresses Jetsam or enqueues swapout */
	assert(!tb376fc_swap_should_suppress_jetsam(false, false, false, false, false));
	assert(!tb376fc_vm_swap_should_enqueue_reg(false, false, true, true));

	/* Underflow guard when used > alloced: clamps free_segs to 0 without uint32 wrap */
	assert(tb376fc_vm_swap_low_on_space(24, 24, true, true, 100U, 200U, 2048U, 0ULL, ok_ts));
	assert(tb376fc_vm_swap_out_of_space(24, 24, true, true, 100U, 200U, 16U,   0ULL, ok_ts));

	/* Cooldown underflow guard: now <= fail_ts (concurrent create-thread failure) never wraps uint64 */
	uint64_t elapsed = UINT64_C(999);
	assert(tb376fc_vm_swap_cooldown_check_ticks(UINT64_C(100), UINT64_C(0), &elapsed));
	assert(elapsed == UINT64_C(0));
	elapsed = UINT64_C(999);
	assert(!tb376fc_vm_swap_cooldown_check_ticks(UINT64_C(500), UINT64_C(600), &elapsed));
	assert(elapsed == UINT64_C(0));
	elapsed = UINT64_C(999);
	assert(!tb376fc_vm_swap_cooldown_check_ticks(UINT64_C(600), UINT64_C(600), &elapsed));
	assert(elapsed == UINT64_C(0));
	elapsed = UINT64_C(999);
	assert(!tb376fc_vm_swap_cooldown_check_ticks(UINT64_C(0), UINT64_MAX, &elapsed));
	assert(elapsed == UINT64_C(0));
	assert(!tb376fc_vm_swap_cooldown_check_ticks(UINT64_C(1000), UINT64_C(600), &elapsed));
	assert(elapsed == UINT64_C(400));
	assert(!tb376fc_vm_swap_cooldown_check_ticks(UINT64_MAX, UINT64_C(1), &elapsed));
	assert(elapsed == (UINT64_MAX - UINT64_C(1)));
	assert(!tb376fc_vm_swap_cooldown_check_ticks(UINT64_C(500), UINT64_C(600), (uint64_t *)0));
}

int
main(void)
{
	test_state_a_initial_lazy_creation();
	test_state_b_failed_creation_cooldown();
	test_state_c_recovery_and_exhaustion_edges();
	printf("PASS: test_native_swap_guard (lazy init, failed-create cooldown Jetsam+breather, recovery & cap bounds)\n");
	return 0;
}
