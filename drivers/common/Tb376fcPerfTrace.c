/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
 * End-to-End Frame Performance Trace Binary Ring Implementation ("PRF1")
 *
 * Strictly freestanding ISO C11 (-pedantic) + arm64e kernel safe:
 *   - -mgeneral-regs-only, 0 FP/SIMD, 0 dc zva, 0 stack-protector, 0 __mod_init_func
 *   - 0 libc builtins (_memcpy/_memset/_bzero avoided via explicit byte loops)
 *   - <= 24 B static __DATA/__BSS; 2 MiB ring allocated lazily via IOMallocData
 *     ONLY when enabled via tb376fc-perf-trace=1 or USB CMD_PERF_CTRL "PRFE".
 */
#if defined(TB376FC_PERF_HOST_TEST) && TB376FC_PERF_HOST_TEST
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif
#endif

#include "Tb376fcPerfTrace.h"

#if !defined(TB376FC_PERF_HOST_TEST) || !TB376FC_PERF_HOST_TEST
#include <kern/clock.h>
#include <pexpert/pexpert.h>
extern void *tb376fc_perf_iomalloc_data(size_t size) __asm__("_IOMallocData");
extern void tb376fc_perf_iofree_data(void *address, size_t size) __asm__("_IOFreeData");
#else
#include <sched.h>
#include <stdlib.h>
#include <time.h>
#endif

/* ============================================================================
 * Internal Ring State (Dynamically Allocated ONLY When Enabled)
 * ============================================================================ */
typedef struct Tb376fcPerfState {
    uint32_t          ringLock;
    uint32_t          snapValid;
    uint32_t          snapPinned;
    uint32_t          leanSession;
    uint64_t          writeSeq;
    uint64_t          contendedDrops;
    Tb376fcPerfHeader snapHdr;
    uint8_t           snapHdrWire[TB376FC_PERF_TRACE_HEADER_BYTES];
    Tb376fcPerfEvent  slots[TB376FC_PERF_TRACE_RING_CAPACITY];
} Tb376fcPerfState;

/* Minimal static __DATA/__BSS footprint: 24 bytes total when disabled. */
static volatile uint32_t g_perf_enabled = 0U; /* 0=OFF, 1=FULL, 2=LEAN */
static volatile uint32_t g_perf_capture_gen = 0U;
static Tb376fcPerfState *g_perf_state = NULL;
static uint32_t g_perf_boot_checked = 0U;
static uint32_t g_perf_boot_arg_enabled = 0U;

#if defined(TB376FC_PERF_HOST_TEST) && TB376FC_PERF_HOST_TEST
static Tb376fcPerfTimestampFn g_perf_host_ts_fn = NULL;
static void *g_perf_host_ts_ctx = NULL;
#endif

/* ============================================================================
 * Low-Level Helpers (0 libc builtins, 0 FP/SIMD)
 * ============================================================================ */
static inline void perf_cpu_relax(void) {
#if defined(__aarch64__)
    __asm__ __volatile__("yield" ::: "memory");
#elif defined(__x86_64__) || defined(__i386__)
    __asm__ __volatile__("pause" ::: "memory");
#else
    __asm__ __volatile__("" ::: "memory");
#endif
}

static inline void perf_zero_bytes(void *dst, size_t n) {
    volatile uint8_t *p = (volatile uint8_t *)dst;
    size_t i = 0U;
    for (i = 0U; i < n; ++i) {
        p[i] = 0U;
    }
}

static inline void perf_copy_bytes(void *dst, const void *src, size_t n) {
    volatile uint8_t *d = (volatile uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    size_t i = 0U;
    for (i = 0U; i < n; ++i) {
        d[i] = s[i];
    }
}

static inline uint64_t perf_now_ticks(void) {
#if !defined(TB376FC_PERF_HOST_TEST) || !TB376FC_PERF_HOST_TEST
    return mach_absolute_time();
#else
    if (g_perf_host_ts_fn != NULL) {
        return g_perf_host_ts_fn(g_perf_host_ts_ctx);
    }
    {
        struct timespec ts;
        if (clock_gettime(CLOCK_MONOTONIC, &ts) == 0) {
            const uint64_t sec = (uint64_t)ts.tv_sec;
            const uint64_t nsec = (uint64_t)ts.tv_nsec;
            return sec * UINT64_C(24000000) + (nsec * UINT64_C(24)) / UINT64_C(1000);
        }
        return 0ULL;
    }
#endif
}

/* Bounded CAS spinlock: safe in IRQ context (never deadlocks on same-CPU reentrancy). */
static int perf_try_lock(uint32_t *lock, uint32_t maxAttempts) {
    uint32_t attempt = 0U;
    for (attempt = 0U; attempt < maxAttempts; ++attempt) {
        uint32_t expected = 0U;
        if (__atomic_compare_exchange_n(
                lock, &expected, 1U, 0, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
            return 1;
        }
        perf_cpu_relax();
#if defined(TB376FC_PERF_HOST_TEST) && TB376FC_PERF_HOST_TEST
        if ((attempt & 63U) == 63U) {
            (void)sched_yield();
        }
#endif
    }
    return 0;
}

static inline void perf_unlock(uint32_t *lock) {
    __atomic_store_n(lock, 0U, __ATOMIC_RELEASE);
}

static Tb376fcPerfState *perf_alloc_state(void) {
#if !defined(TB376FC_PERF_HOST_TEST) || !TB376FC_PERF_HOST_TEST
    Tb376fcPerfState *st = (Tb376fcPerfState *)tb376fc_perf_iomalloc_data(sizeof(Tb376fcPerfState));
    if (st != NULL) {
        perf_zero_bytes(st, sizeof(Tb376fcPerfState));
    }
    return st;
#else
    return (Tb376fcPerfState *)calloc(1U, sizeof(Tb376fcPerfState));
#endif
}

static void perf_free_state(Tb376fcPerfState *st) {
    if (st == NULL) {
        return;
    }
#if !defined(TB376FC_PERF_HOST_TEST) || !TB376FC_PERF_HOST_TEST
    tb376fc_perf_iofree_data(st, sizeof(Tb376fcPerfState));
#else
    free(st);
#endif
}

static void perf_fill_header_locked(const Tb376fcPerfState *st, Tb376fcPerfHeader *outHdr) {
    uint32_t flags = TB376FC_PERF_HDR_FLAG_ALLOCATED;
    uint64_t tw = 0ULL;
    uint64_t cd = 0ULL;
    uint32_t cnt = 0U;
    uint64_t overwritten = 0ULL;

    tb376fc_perf_init_empty_header(outHdr);
    {
        const uint32_t mode = __atomic_load_n(&g_perf_enabled, __ATOMIC_ACQUIRE);
        if (mode != TB376FC_PERF_MODE_OFF) {
            flags |= TB376FC_PERF_HDR_FLAG_ENABLED;
        }
        if (mode == TB376FC_PERF_MODE_LEAN || st->leanSession != 0U) {
            flags |= TB376FC_PERF_HDR_FLAG_LEAN;
        }
    }
    if (__atomic_load_n(&g_perf_boot_arg_enabled, __ATOMIC_ACQUIRE) != 0U) {
        flags |= TB376FC_PERF_HDR_FLAG_BOOT_ARG;
    }

    tw = st->writeSeq;
    cd = __atomic_load_n(&st->contendedDrops, __ATOMIC_ACQUIRE);
    if (tw > (uint64_t)TB376FC_PERF_TRACE_RING_CAPACITY) {
        cnt = TB376FC_PERF_TRACE_RING_CAPACITY;
        overwritten = tw - (uint64_t)TB376FC_PERF_TRACE_RING_CAPACITY;
        flags |= TB376FC_PERF_HDR_FLAG_WRAPPED;
    } else {
        cnt = (uint32_t)tw;
        overwritten = 0ULL;
    }

    outHdr->count        = cnt;
    outHdr->totalWritten = tw;
    outHdr->dropped      = overwritten + cd;
    outHdr->startSeq     = tw - (uint64_t)cnt;
    outHdr->flags        = flags;
    outHdr->reserved     = 0U;
}

static void perf_write_event(
    Tb376fcPerfState *st,
    uint64_t tsTicks,
    uint16_t type,
    uint32_t pid,
    uint16_t cpuFlags,
    uint32_t arg0,
    uint32_t arg1,
    uint64_t aux) {
#if defined(TB376FC_PERF_HOST_TEST) && TB376FC_PERF_HOST_TEST
    const uint32_t kEmitMaxSpins = 65536U;
#else
    const uint32_t kEmitMaxSpins = 4096U;
#endif
    if (!perf_try_lock(&st->ringLock, kEmitMaxSpins)) {
        __atomic_fetch_add(&st->contendedDrops, 1ULL, __ATOMIC_RELAXED);
        return;
    }

    {
        const uint64_t seq = st->writeSeq;
        const uint32_t idx = (uint32_t)(seq & (uint64_t)TB376FC_PERF_TRACE_RING_MASK);
        Tb376fcPerfEvent *slot = &st->slots[idx];
        slot->tsTicks  = tsTicks;
        slot->pid      = pid;
        slot->type     = type;
        slot->cpuFlags = cpuFlags;
        slot->arg0     = arg0;
        slot->arg1     = arg1;
        slot->aux      = aux;
        st->writeSeq   = seq + 1ULL;
    }

    perf_unlock(&st->ringLock);
}

/* ============================================================================
 * Exported Runtime API
 * ============================================================================ */
void tb376fc_perf_init_boot(void) {
    if (__atomic_exchange_n(&g_perf_boot_checked, 1U, __ATOMIC_ACQ_REL) != 0U) {
        return;
    }
#if !defined(TB376FC_PERF_HOST_TEST) || !TB376FC_PERF_HOST_TEST
    {
        uint32_t arg = 0U;
        if (PE_parse_boot_argn("tb376fc-perf-trace", &arg, (int)sizeof(arg)) && arg != 0U) {
            const uint32_t mode = (arg == TB376FC_PERF_MODE_LEAN)
                ? TB376FC_PERF_MODE_LEAN
                : TB376FC_PERF_MODE_FULL;
            __atomic_store_n(&g_perf_boot_arg_enabled, 1U, __ATOMIC_RELEASE);
            (void)tb376fc_perf_set_enabled(mode);
        }
    }
#endif
}

uint32_t tb376fc_perf_is_enabled(void) {
    return __atomic_load_n(&g_perf_enabled, __ATOMIC_RELAXED);
}

int tb376fc_perf_set_enabled(uint32_t enable) {
    const uint32_t mode = (enable == TB376FC_PERF_MODE_OFF)
        ? TB376FC_PERF_MODE_OFF
        : ((enable == TB376FC_PERF_MODE_LEAN) ? TB376FC_PERF_MODE_LEAN : TB376FC_PERF_MODE_FULL);
    if (mode == TB376FC_PERF_MODE_OFF) {
        __atomic_store_n(&g_perf_enabled, TB376FC_PERF_MODE_OFF, __ATOMIC_RELEASE);
        return TB376FC_PERF_OK;
    }

    if (__atomic_load_n(&g_perf_state, __ATOMIC_ACQUIRE) == NULL) {
        Tb376fcPerfState *fresh = perf_alloc_state();
        Tb376fcPerfState *expected = NULL;
        if (fresh == NULL) {
            return TB376FC_PERF_ERR_NOMEM;
        }
        tb376fc_perf_init_empty_header(&fresh->snapHdr);
        tb376fc_perf_encode_header(&fresh->snapHdr, fresh->snapHdrWire);
        if (!__atomic_compare_exchange_n(
                &g_perf_state, &expected, fresh, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            perf_free_state(fresh);
        }
    }

    {
        Tb376fcPerfState *st = __atomic_load_n(&g_perf_state, __ATOMIC_ACQUIRE);
        if (st != NULL && perf_try_lock(&st->ringLock, 65536U)) {
            st->leanSession = (mode == TB376FC_PERF_MODE_LEAN) ? 1U : 0U;
            perf_unlock(&st->ringLock);
        }
    }
    (void)__atomic_fetch_add(&g_perf_capture_gen, 1U, __ATOMIC_ACQ_REL);
    __atomic_store_n(&g_perf_enabled, mode, __ATOMIC_RELEASE);
    return TB376FC_PERF_OK;
}

void tb376fc_perf_reset(void) {
    Tb376fcPerfState *st = __atomic_load_n(&g_perf_state, __ATOMIC_ACQUIRE);
    (void)__atomic_fetch_add(&g_perf_capture_gen, 1U, __ATOMIC_ACQ_REL);
    if (st == NULL) {
        return;
    }
    if (!perf_try_lock(&st->ringLock, 65536U)) {
        return;
    }
    st->writeSeq = 0ULL;
    __atomic_store_n(&st->contendedDrops, 0ULL, __ATOMIC_RELEASE);
    st->snapValid = 0U;
    st->snapPinned = 0U;
    st->leanSession = (__atomic_load_n(&g_perf_enabled, __ATOMIC_ACQUIRE) == TB376FC_PERF_MODE_LEAN) ? 1U : 0U;
    perf_zero_bytes(&st->snapHdr, sizeof(st->snapHdr));
    perf_zero_bytes(st->snapHdrWire, sizeof(st->snapHdrWire));
    perf_unlock(&st->ringLock);
}

void tb376fc_perf_emit(
    uint16_t type,
    uint32_t pid,
    uint16_t cpuFlags,
    uint32_t arg0,
    uint32_t arg1,
    uint64_t aux) {
    Tb376fcPerfState *st = NULL;
    if (__atomic_load_n(&g_perf_enabled, __ATOMIC_RELAXED) == 0U) {
        return;
    }
    st = __atomic_load_n(&g_perf_state, __ATOMIC_ACQUIRE);
    if (st == NULL) {
        return;
    }
    perf_write_event(st, perf_now_ticks(), type, pid, cpuFlags, arg0, arg1, aux);
}

void tb376fc_perf_emit_at(
    uint64_t tsTicks,
    uint16_t type,
    uint32_t pid,
    uint16_t cpuFlags,
    uint32_t arg0,
    uint32_t arg1,
    uint64_t aux) {
    Tb376fcPerfState *st = NULL;
    if (__atomic_load_n(&g_perf_enabled, __ATOMIC_RELAXED) == 0U) {
        return;
    }
    st = __atomic_load_n(&g_perf_state, __ATOMIC_ACQUIRE);
    if (st == NULL) {
        return;
    }
    perf_write_event(st, tsTicks, type, pid, cpuFlags, arg0, arg1, aux);
}

void tb376fcPerfTraceRecord(
    uint16_t type,
    uint32_t pid,
    uint16_t cpuFlags,
    uint32_t arg0,
    uint32_t arg1,
    uint64_t aux) {
    tb376fc_perf_emit(type, pid, cpuFlags, arg0, arg1, aux);
}

void tb376fcPerfTraceRecordAt(
    uint64_t tsTicks,
    uint16_t type,
    uint32_t pid,
    uint16_t cpuFlags,
    uint32_t arg0,
    uint32_t arg1,
    uint64_t aux) {
    tb376fc_perf_emit_at(tsTicks, type, pid, cpuFlags, arg0, arg1, aux);
}

uint32_t tb376fcPerfTraceEnabled(void) {
    return tb376fc_perf_is_enabled();
}

uint32_t tb376fcPerfTraceKmdStatus(void) {
    const uint32_t mode = __atomic_load_n(&g_perf_enabled, __ATOMIC_ACQUIRE);
    const uint32_t gen = __atomic_load_n(&g_perf_capture_gen, __ATOMIC_ACQUIRE);
    return tb376fc_perf_pack_kmd_status(mode, gen);
}

int tb376fc_perf_snapshot_header(Tb376fcPerfHeader *outHdr) {
    Tb376fcPerfState *st = NULL;
    if (outHdr == NULL) {
        return TB376FC_PERF_ERR_ARG;
    }
    st = __atomic_load_n(&g_perf_state, __ATOMIC_ACQUIRE);
    if (st == NULL) {
        tb376fc_perf_init_empty_header(outHdr);
        if (__atomic_load_n(&g_perf_boot_arg_enabled, __ATOMIC_ACQUIRE) != 0U) {
            outHdr->flags |= TB376FC_PERF_HDR_FLAG_BOOT_ARG;
        }
        return TB376FC_PERF_OK;
    }
    if (!perf_try_lock(&st->ringLock, 65536U)) {
        return TB376FC_PERF_ERR_BUSY;
    }
    perf_fill_header_locked(st, outHdr);
    perf_unlock(&st->ringLock);
    return TB376FC_PERF_OK;
}

int tb376fc_perf_pull_prepare(uint32_t startOffset, uint32_t *outTotalBytes) {
    Tb376fcPerfState *st = NULL;
    uint32_t totalBytes = TB376FC_PERF_TRACE_HEADER_BYTES;
    if (outTotalBytes == NULL) {
        return TB376FC_PERF_ERR_ARG;
    }
    st = __atomic_load_n(&g_perf_state, __ATOMIC_ACQUIRE);
    if (st == NULL) {
        *outTotalBytes = TB376FC_PERF_TRACE_HEADER_BYTES;
        return (startOffset < TB376FC_PERF_TRACE_HEADER_BYTES)
            ? TB376FC_PERF_OK
            : TB376FC_PERF_ERR_ARG;
    }
    if (!perf_try_lock(&st->ringLock, 65536U)) {
        *outTotalBytes = 0U;
        return TB376FC_PERF_ERR_BUSY;
    }
    if (startOffset == 0U || st->snapValid == 0U) {
        perf_fill_header_locked(st, &st->snapHdr);
        tb376fc_perf_encode_header(&st->snapHdr, st->snapHdrWire);
        st->snapValid = 1U;
        st->snapPinned = (startOffset == 0U) ? 1U : 0U;
    }
    totalBytes = TB376FC_PERF_TRACE_HEADER_BYTES +
                 (st->snapHdr.count * TB376FC_PERF_TRACE_EVENT_BYTES);
    perf_unlock(&st->ringLock);
    *outTotalBytes = totalBytes;
    return (startOffset < totalBytes) ? TB376FC_PERF_OK : TB376FC_PERF_ERR_ARG;
}

uint32_t tb376fc_perf_snapshot_total_bytes(void) {
    Tb376fcPerfState *st = __atomic_load_n(&g_perf_state, __ATOMIC_ACQUIRE);
    uint32_t cnt = 0U;
    if (st == NULL) {
        return TB376FC_PERF_TRACE_HEADER_BYTES;
    }
    if (!perf_try_lock(&st->ringLock, 65536U)) {
        return TB376FC_PERF_TRACE_HEADER_BYTES;
    }
    if (st->snapValid != 0U) {
        cnt = st->snapHdr.count;
    } else {
        const uint64_t tw = st->writeSeq;
        cnt = (tw > (uint64_t)TB376FC_PERF_TRACE_RING_CAPACITY)
            ? TB376FC_PERF_TRACE_RING_CAPACITY
            : (uint32_t)tw;
    }
    perf_unlock(&st->ringLock);
    return TB376FC_PERF_TRACE_HEADER_BYTES + (cnt * TB376FC_PERF_TRACE_EVENT_BYTES);
}

uint32_t tb376fc_perf_read_chunk(uint32_t byteOffset, uint8_t *dst, uint32_t cap) {
    Tb376fcPerfState *st = NULL;
    uint32_t totalBytes = 0U;
    uint32_t avail = 0U;
    uint32_t toCopy = 0U;
    uint32_t copied = 0U;
    uint32_t curOff = byteOffset;

    if (dst == NULL || cap == 0U) {
        return 0U;
    }

    st = __atomic_load_n(&g_perf_state, __ATOMIC_ACQUIRE);
    if (st == NULL) {
        Tb376fcPerfHeader emptyHdr;
        uint8_t wire[TB376FC_PERF_TRACE_HEADER_BYTES];
        if (byteOffset >= TB376FC_PERF_TRACE_HEADER_BYTES) {
            return 0U;
        }
        tb376fc_perf_init_empty_header(&emptyHdr);
        if (__atomic_load_n(&g_perf_boot_arg_enabled, __ATOMIC_ACQUIRE) != 0U) {
            emptyHdr.flags |= TB376FC_PERF_HDR_FLAG_BOOT_ARG;
        }
        tb376fc_perf_encode_header(&emptyHdr, wire);
        avail = TB376FC_PERF_TRACE_HEADER_BYTES - byteOffset;
        toCopy = (cap < avail) ? cap : avail;
        perf_copy_bytes(dst, wire + byteOffset, toCopy);
        return toCopy;
    }

    if (!perf_try_lock(&st->ringLock, 65536U)) {
        return 0U;
    }

    if (byteOffset == 0U) {
        if (st->snapValid != 0U && st->snapPinned != 0U) {
            st->snapPinned = 0U;
        } else {
            perf_fill_header_locked(st, &st->snapHdr);
            tb376fc_perf_encode_header(&st->snapHdr, st->snapHdrWire);
            st->snapValid = 1U;
            st->snapPinned = 0U;
        }
    } else if (st->snapValid == 0U) {
        perf_fill_header_locked(st, &st->snapHdr);
        tb376fc_perf_encode_header(&st->snapHdr, st->snapHdrWire);
        st->snapValid = 1U;
    }

    totalBytes = TB376FC_PERF_TRACE_HEADER_BYTES +
                 (st->snapHdr.count * TB376FC_PERF_TRACE_EVENT_BYTES);
    if (curOff >= totalBytes) {
        perf_unlock(&st->ringLock);
        return 0U;
    }

    avail = totalBytes - curOff;
    toCopy = (cap < avail) ? cap : avail;

    if (curOff < TB376FC_PERF_TRACE_HEADER_BYTES) {
        uint32_t hdrRem = TB376FC_PERF_TRACE_HEADER_BYTES - curOff;
        uint32_t hdrTake = (toCopy < hdrRem) ? toCopy : hdrRem;
        perf_copy_bytes(dst, st->snapHdrWire + curOff, hdrTake);
        copied += hdrTake;
        curOff += hdrTake;
    }

    while (copied < toCopy) {
        const uint32_t evByteOff = curOff - TB376FC_PERF_TRACE_HEADER_BYTES;
        const uint32_t evIdx = evByteOff >> 5U;
        const uint32_t inEvOff = evByteOff & 31U;
        const uint64_t logicalSeq = st->snapHdr.startSeq + (uint64_t)evIdx;
        const uint32_t slotIdx = (uint32_t)(logicalSeq & (uint64_t)TB376FC_PERF_TRACE_RING_MASK);
        uint8_t evWire[TB376FC_PERF_TRACE_EVENT_BYTES];
        uint32_t evTake = TB376FC_PERF_TRACE_EVENT_BYTES - inEvOff;
        if (evTake > (toCopy - copied)) {
            evTake = toCopy - copied;
        }
        tb376fc_perf_encode_event(&st->slots[slotIdx], evWire);
        perf_copy_bytes(dst + copied, evWire + inEvOff, evTake);
        copied += evTake;
        curOff += evTake;
    }

    perf_unlock(&st->ringLock);
    return copied;
}

#if defined(TB376FC_PERF_HOST_TEST) && TB376FC_PERF_HOST_TEST
void tb376fc_perf_set_timestamp_hook(Tb376fcPerfTimestampFn fn, void *ctx) {
    g_perf_host_ts_fn = fn;
    g_perf_host_ts_ctx = ctx;
}

void tb376fc_perf_host_shutdown(void) {
    Tb376fcPerfState *st = NULL;
    __atomic_store_n(&g_perf_enabled, 0U, __ATOMIC_RELEASE);
    st = __atomic_exchange_n(&g_perf_state, NULL, __ATOMIC_ACQ_REL);
    if (st != NULL) {
        free(st);
    }
    __atomic_store_n(&g_perf_boot_checked, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&g_perf_boot_arg_enabled, 0U, __ATOMIC_RELEASE);
    g_perf_host_ts_fn = NULL;
    g_perf_host_ts_ctx = NULL;
}
#endif
