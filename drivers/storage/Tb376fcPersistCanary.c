/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (TB376FC / SM8735P) — iPadOS 27.0.1 (24A446)
 * Persistent APFS Data Canary Verifier & S2Idle-Aware Periodic/Reboot Sync Worker
 *
 * Strictly pure-integer (-mgeneral-regs-only, -fno-builtin, -fno-stack-protector,
 * 0 FP/SIMD, 0 dc zva, 0 __mod_init_func, 0 WC builtins, +0 B static __DATA).
 *
 * S2Idle Hardening:
 *   - Backs off from 100 ms (10 Hz) to 5000 ms (0.2 Hz) during S2Idle (s2idle_state >= 2)
 *     when no reboot is pending, eliminating ~36,000 unnecessary AP wakeups/hour.
 *   - Uses lost-wakeup-free assert_wait_deadline(&g_persist_worker_started, THREAD_UNINT, dl)
 *     + atomic tb376fc_usb_reboot_req re-check + exported tb376fc_ufs_persist_wake()
 *     so USB RBT1 / LOOP_TIMEOUT wakes and flushes APFS+UFS in < 1 ms (well inside 400 ms drain).
 *   - Accumulates ticks_100ms += step_ticks so dirty-epoch APFS+UFS flush remains 5 s.
 */
#include <sys/cdefs.h>
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/proc_internal.h>
#include <sys/kauth.h>
#include <sys/mount_internal.h>
#include <sys/vnode_internal.h>
#include <sys/fcntl.h>
#include <sys/stat.h>
#include <sys/uio_internal.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <kern/sched_prim.h>
#include <pexpert/pexpert.h>

#include "Tb376fcPersistBackoff.h"

extern void IOLog(const char *fmt, ...) __printflike(1, 2);
extern void IOSleep(unsigned milliseconds);

/* Exported by kern_exec.c */
extern volatile int native_owner_data_stage;
extern volatile int native_owner_data_status;

/* Optional USB CMD_REBOOT / loop-timeout trigger & S2Idle state (weak_import) */
extern volatile uint32_t tb376fc_usb_reboot_req __attribute__((weak_import));
extern volatile uint32_t tb376fc_s2idle_current_state __attribute__((weak_import));

/* Exported by Tb376fcUfsStorage.cpp */
extern volatile uint32_t tb376fc_ufs_data_online;
extern volatile uint64_t tb376fc_ufs_data_writes;
extern volatile uint64_t tb376fc_ufs_data_syncs;
extern volatile uint64_t tb376fc_ufs_data_dirty_epoch;
extern int tb376fc_ufs_data_force_sync(void);
extern uint64_t tb376fc_ufs_consume_dirty_epoch(void);

volatile uint64_t tb376fc_ufs_persist_prev_seq = 0;
volatile uint64_t tb376fc_ufs_persist_new_seq = 0;
volatile int tb376fc_ufs_persist_status = -1;
static uint32_t g_persist_worker_started = 0;

#define TB376FC_CANARY_PRIMARY_PATH  "/private/var/mobile/.tb376fc_p0_canary"
#define TB376FC_CANARY_FALLBACK_PATH "/private/var/.tb376fc_p0_canary"
#define TB376FC_CANARY_RECORD_BYTES  64u

static void
canary_zero_volatile(void *dst, size_t len)
{
	volatile uint8_t *p = (volatile uint8_t *)dst;
	size_t i;
	for (i = 0; i < len; ++i) {
		p[i] = 0u;
	}
}

static uint32_t
canary_crc32_ieee(const uint8_t *buf, size_t len)
{
	uint32_t crc = 0xffffffffu;
	size_t i;
	uint32_t b;
	for (i = 0; i < len; ++i) {
		uint32_t c = crc ^ (uint32_t)buf[i];
		for (b = 0; b < 8u; ++b) {
			c = (c & 1u) ? ((c >> 1) ^ 0xedb88320u) : (c >> 1);
		}
		crc = c;
	}
	return crc ^ 0xffffffffu;
}

static void
canary_write_le32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v & 0xffu);
	p[1] = (uint8_t)((v >> 8) & 0xffu);
	p[2] = (uint8_t)((v >> 16) & 0xffu);
	p[3] = (uint8_t)((v >> 24) & 0xffu);
}

static void
canary_write_le64(uint8_t *p, uint64_t v)
{
	canary_write_le32(p, (uint32_t)(v & 0xffffffffULL));
	canary_write_le32(p + 4u, (uint32_t)(v >> 32));
}

static uint32_t
canary_read_le32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
	       ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint64_t
canary_read_le64(const uint8_t *p)
{
	return (uint64_t)canary_read_le32(p) | ((uint64_t)canary_read_le32(p + 4u) << 32);
}

static void
canary_sleep_ms(uint32_t ms)
{
	IOSleep((unsigned)ms);
}

static void
canary_sleep_interruptible_ms(uint32_t ms, int wake_on_reboot, int wake_on_dirty)
{
	if (ms == TB376FC_UFS_PERSIST_WAIT_INDEFINITE) {
		(void)assert_wait((event_t)&g_persist_worker_started, THREAD_UNINT);
	} else {
		uint64_t dl = 0ULL;
		clock_interval_to_deadline(ms, (uint32_t)NSEC_PER_MSEC, &dl);
		(void)assert_wait_deadline((event_t)&g_persist_worker_started, THREAD_UNINT, dl);
	}
	if (__atomic_load_n(&tb376fc_ufs_data_online, __ATOMIC_ACQUIRE) == 0u ||
	    (wake_on_reboot && &tb376fc_usb_reboot_req != NULL &&
	     __atomic_load_n(&tb376fc_usb_reboot_req, __ATOMIC_ACQUIRE) != 0u) ||
	    (wake_on_dirty &&
	     __atomic_load_n(&tb376fc_ufs_data_dirty_epoch, __ATOMIC_ACQUIRE) != 0ULL)) {
		(void)clear_wait(current_thread(), THREAD_AWAKENED);
		return;
	}
	(void)thread_block(THREAD_CONTINUE_NULL);
}

void
tb376fc_ufs_persist_wake(void)
{
	(void)thread_wakeup((event_t)&g_persist_worker_started);
}

static void
persist_encode_canary(uint8_t out[TB376FC_CANARY_RECORD_BYTES], uint64_t seq)
{
	static const uint8_t magic[8] = { 'T', 'B', 'P', '0', 'C', 'A', 'N', '1' };
	size_t i;
	canary_zero_volatile(out, TB376FC_CANARY_RECORD_BYTES);
	for (i = 0; i < 8u; ++i) {
		out[i] = magic[i];
	}
	canary_write_le32(out + 8u, 1u);
	canary_write_le32(out + 12u, 0u);
	canary_write_le64(out + 16u, seq);
	(void)snprintf((char *)(out + 24u), 36u, "boot_seq=%llu\n", (unsigned long long)seq);
	canary_write_le32(out + 60u, canary_crc32_ieee(out, 60u));
}

static int
persist_decode_canary(const uint8_t in[TB376FC_CANARY_RECORD_BYTES], uint64_t *out_seq)
{
	static const uint8_t magic[8] = { 'T', 'B', 'P', '0', 'C', 'A', 'N', '1' };
	size_t i;
	for (i = 0; i < 8u; ++i) {
		if (in[i] != magic[i]) {
			return -1;
		}
	}
	if (canary_read_le32(in + 8u) != 1u) {
		return -1;
	}
	if (canary_crc32_ieee(in, 60u) != canary_read_le32(in + 60u)) {
		return -1;
	}
	*out_seq = canary_read_le64(in + 16u);
	return 0;
}

static int
persist_run_canary_once(vfs_context_t ctx, mount_t data_mount)
{
	const char *chosen_path = TB376FC_CANARY_PRIMARY_PATH;
	vnode_t mobile_vp = NULLVP;
	vnode_t vp = NULLVP;
	uint8_t rec[TB376FC_CANARY_RECORD_BYTES];
	uint64_t prev_seq = 0;
	uint64_t new_seq = 1;
	int found_prev = 0;
	int resid = 0;
	int err;

	if (vnode_lookup("/private/var/mobile", 0, &mobile_vp, ctx) == 0 && mobile_vp != NULLVP) {
		vnode_put(mobile_vp);
		chosen_path = TB376FC_CANARY_PRIMARY_PATH;
	} else {
		chosen_path = TB376FC_CANARY_FALLBACK_PATH;
	}

	err = vnode_open(chosen_path, FREAD | O_NOFOLLOW, 0, 0, &vp, ctx);
	if (err == 0 && vp != NULLVP) {
		canary_zero_volatile(rec, sizeof(rec));
		resid = 0;
		err = vn_rdwr(UIO_READ, vp, (caddr_t)rec, (int)sizeof(rec), 0,
		    UIO_SYSSPACE, IO_NOAUTH, vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx));
		(void)vnode_close(vp, FREAD, ctx);
		vp = NULLVP;
		if (err == 0 && resid == 0 && persist_decode_canary(rec, &prev_seq) == 0 && prev_seq > 0ULL) {
			found_prev = 1;
			new_seq = prev_seq + 1ULL;
		}
	}

	persist_encode_canary(rec, new_seq);
	err = vnode_open(chosen_path, O_CREAT | O_TRUNC | FWRITE | O_NOFOLLOW, 0644, 0, &vp, ctx);
	if (err != 0 || vp == NULLVP) {
		IOLog("[tb376fc-ufs-persist] ERROR vnode_open(%s) failed: err=%d\n", chosen_path, err);
		tb376fc_ufs_persist_status = err ? err : EIO;
		return tb376fc_ufs_persist_status;
	}

	resid = 0;
	err = vn_rdwr(UIO_WRITE, vp, (caddr_t)rec, (int)sizeof(rec), 0,
	    UIO_SYSSPACE, IO_NOAUTH | IO_UNIT, vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx));
	if (err == 0 && resid != 0) {
		err = EIO;
	}
	if (err == 0) {
		struct vnode_attr va;
		canary_zero_volatile(&va, sizeof(va));
		VATTR_INIT(&va);
		VATTR_SET(&va, va_mode, 0644);
		VATTR_SET(&va, va_data_size, (uint64_t)sizeof(rec));
		err = vnode_setattr(vp, &va, ctx);
	}
	if (err == 0) {
		err = VNOP_FSYNC(vp, MNT_WAIT, ctx);
	}
	{
		int close_err = vnode_close(vp, FWRITE, ctx);
		if (err == 0 && close_err != 0) {
			err = close_err;
		}
	}
	if (err != 0) {
		IOLog("[tb376fc-ufs-persist] ERROR canary write/fsync(%s) failed: err=%d\n", chosen_path, err);
		tb376fc_ufs_persist_status = err;
		return err;
	}

	(void)VFS_SYNC(data_mount, MNT_WAIT, ctx);
	(void)tb376fc_ufs_data_force_sync();
	(void)tb376fc_ufs_consume_dirty_epoch();

	tb376fc_ufs_persist_prev_seq = prev_seq;
	tb376fc_ufs_persist_new_seq = new_seq;
	tb376fc_ufs_persist_status = 0;

	if (found_prev) {
		IOLog("[tb376fc-ufs-persist] FOUND prev_boot_seq=%llu -> new_boot_seq=%llu path=%s ufs_writes=%llu ufs_syncs=%llu\n",
		    (unsigned long long)prev_seq, (unsigned long long)new_seq, chosen_path,
		    (unsigned long long)__atomic_load_n(&tb376fc_ufs_data_writes, __ATOMIC_RELAXED),
		    (unsigned long long)__atomic_load_n(&tb376fc_ufs_data_syncs, __ATOMIC_RELAXED));
	} else {
		IOLog("[tb376fc-ufs-persist] INIT prev_boot_seq=0 -> new_boot_seq=%llu path=%s ufs_writes=%llu ufs_syncs=%llu\n",
		    (unsigned long long)new_seq, chosen_path,
		    (unsigned long long)__atomic_load_n(&tb376fc_ufs_data_writes, __ATOMIC_RELAXED),
		    (unsigned long long)__atomic_load_n(&tb376fc_ufs_data_syncs, __ATOMIC_RELAXED));
	}
	return 0;
}

static void
persist_canary_worker_main(void *parameter, wait_result_t wait_result)
{
	(void)parameter;
	(void)wait_result;

	/* Wait up to 90s for kern_exec.c native_owner_data_prepare() to mount /private/var RW. */
	uint32_t waited_ms = 0;
	while (waited_ms < 90000u) {
		int stg = __atomic_load_n(&native_owner_data_stage, __ATOMIC_ACQUIRE);
		int sts = __atomic_load_n(&native_owner_data_status, __ATOMIC_ACQUIRE);
		if (stg == 4 && sts == 0) {
			break;
		}
		if (sts != 0 && sts != -1 && stg > 0) {
			IOLog("[tb376fc-ufs-persist] aborting: /private/var mount failed (stage=%d status=%d)\n", stg, sts);
			return;
		}
		canary_sleep_ms(100u);
		waited_ms += 100u;
	}

	if (__atomic_load_n(&native_owner_data_stage, __ATOMIC_ACQUIRE) != 4 ||
	    __atomic_load_n(&tb376fc_ufs_data_online, __ATOMIC_ACQUIRE) == 0u) {
		IOLog("[tb376fc-ufs-persist] skipped: /private/var not mounted on UFS Data within 90s\n");
		return;
	}

	vfs_context_t ctx = vfs_context_kernel();
	vnode_t var_vp = NULLVP;
	if (vnode_lookup("/private/var", 0, &var_vp, ctx) != 0 || var_vp == NULLVP) {
		IOLog("[tb376fc-ufs-persist] ERROR: vnode_lookup(/private/var) failed\n");
		return;
	}
	mount_t data_mount = vnode_mount(var_vp);
	vnode_put(var_vp);
	var_vp = NULLVP;

	uint32_t persist_test = 1u;
	(void)PE_parse_boot_argn("tb376fc-data-persist-test", &persist_test, sizeof(persist_test));
	if (persist_test != 0u && data_mount != NULL) {
		(void)persist_run_canary_once(ctx, data_mount);
	}

	/*
	 * Background APFS checkpoint + UFS SYNCHRONIZE CACHE(10) daemon:
	 *  - Awake or dirty S2Idle: sleeps 5000 ms (0.2 Hz) to batch dirty writes, then flushes.
	 *  - Clean S2Idle (s2idle >= 2 && dirty_epoch == 0): sleeps indefinitely (0 Hz, 0 AP wakeups!),
	 *    waking in < 1 ms via tb376fc_ufs_persist_wake() on first dirty write, teardown,
	 *    or USB CMD_REBOOT (RBT1) / LOOP_TIMEOUT.
	 *  - Post-reboot sync: stops short-circuiting sleep once reboot_synced == 1 (0% CPU spin).
	 */
	int reboot_synced = 0;
	for (;;) {
		const uint32_t s2 = (&tb376fc_s2idle_current_state != NULL)
		    ? __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE)
		    : 0u;
		const uint32_t rbt = (&tb376fc_usb_reboot_req != NULL)
		    ? __atomic_load_n(&tb376fc_usb_reboot_req, __ATOMIC_ACQUIRE)
		    : 0u;
		const uint64_t dirty = __atomic_load_n(&tb376fc_ufs_data_dirty_epoch, __ATOMIC_ACQUIRE);
		const uint32_t wait_ms = tb376fc_ufs_persist_wait_ms(s2, rbt, (uint32_t)reboot_synced, dirty);
		if (wait_ms > 0u) {
			canary_sleep_interruptible_ms(wait_ms, !reboot_synced,
			    wait_ms == TB376FC_UFS_PERSIST_WAIT_INDEFINITE);
		}
		if (__atomic_load_n(&tb376fc_ufs_data_online, __ATOMIC_ACQUIRE) == 0u || data_mount == NULL) {
			break;
		}
		if (!reboot_synced && &tb376fc_usb_reboot_req != NULL &&
		    __atomic_load_n(&tb376fc_usb_reboot_req, __ATOMIC_ACQUIRE) != 0u) {
			reboot_synced = 1;
			(void)VFS_SYNC(data_mount, MNT_WAIT, ctx);
			(void)tb376fc_ufs_data_force_sync();
			(void)tb376fc_ufs_consume_dirty_epoch();
			IOLog("[tb376fc-ufs-persist] pre-reboot APFS+UFS sync complete (writes=%llu syncs=%llu)\n",
			    (unsigned long long)__atomic_load_n(&tb376fc_ufs_data_writes, __ATOMIC_RELAXED),
			    (unsigned long long)__atomic_load_n(&tb376fc_ufs_data_syncs, __ATOMIC_RELAXED));
			continue;
		}
		if (wait_ms != TB376FC_UFS_PERSIST_WAIT_INDEFINITE &&
		    tb376fc_ufs_consume_dirty_epoch() != 0ULL) {
			(void)VFS_SYNC(data_mount, MNT_WAIT, ctx);
			(void)tb376fc_ufs_data_force_sync();
		}
	}
}

void
tb376fc_ufs_persist_worker_start(void)
{
	if (__atomic_exchange_n(&g_persist_worker_started, 1u, __ATOMIC_ACQ_REL) != 0u) {
		return;
	}
	thread_t thd = THREAD_NULL;
	if (kernel_thread_start(persist_canary_worker_main, NULL, &thd) == KERN_SUCCESS && thd != THREAD_NULL) {
		thread_deallocate(thd);
	}
}
