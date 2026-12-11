/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 NativeAdreno contributors
 * Copyright (c) 2026 KremeCN and UniXNU-tb376fc Contributors
 */
#ifndef NATIVE_ADRENO_POOL_H
#define NATIVE_ADRENO_POOL_H
#include <IOKit/IOTypes.h>
#include <stddef.h>
#include <stdint.h>
/* System BOs from DRAM the kernel does not manage. A board whose kernel runs in a window of its DRAM registers the free runs outside
 * that window here; a write-combined system BO then takes its pages from them instead of wiring the window's memory. XNU has no
 * vm_page for such a page and phystokv panics on it, so nothing but this allocator, the SMMU tables and non-cacheable CPU mappings
 * ever names one:
 *  - the allocator's own state (bitmaps per range) lives in kernel memory;
 *  - the kernel writes the pages only through a write-combined mapping of a run, made for its zero fill and gone after it;
 *  - ZERO-GHOSTING GUARANTEE: EVERY page of EVERY grant leaving NativeAdrenoPoolAllocate / NativeAdrenoPoolAllocateForOwner is
 *    guaranteed 100% zero-initialized (0x00) and cache-clean in DRAM — NEVER returning dirty recycled pixels to same-PID or cross-PID
 *    clients! Background async scrubbing (NativeAdrenoPoolScrubBackgroundBatch) pre-zeroes freed and cold free pages off the render
 *    thread and marks them in the per-range `clean` bitmap; allocations prefer already-clean runs (< 2 us, 0 render-thread scrub) and
 *    synchronously scrub any remaining dirty sub-spans before returning!
 *  - pages a client could map (a grant that had a client view) get their CPU cache lines dropped before that zero fill: a client can
 *    ask IOKit for a cacheable view, and a line it left dirty would otherwise be written over the next owner's data later;
 *  - a grant is reference counted: the BO holds one reference and every client view descriptor one, so its end comes only when no
 *    IOKit mapping of its pages is left;
 *  - Lock order: the allocator's gate is a leaf. It is taken under the driver's lock, under IOKit's memory lock (a view descriptor's
 *    free) or under no lock; nothing is called with it held. Registration has its own lock, taken before the gate, so the kernel
 *    bitmaps of a new range are made without the gate. Zero fill, cache maintenance, and dirty-notifier wakeups run with no lock. */
/* mapping: the run in its range's kernel mapping. viewed: a client could have mapped a page of it since its last zero fill.
 * scrub_page_off / scrub_pages: exact dirty sub-span [scrub_page_off, scrub_page_off + scrub_pages) requiring synchronous scrub
 * (0 ONLY when 100% of pages in the run were already verified zeroed in `clean`). */
struct NativeAdrenoPoolRun {uint64_t physical,bytes;void *mapping;uint64_t viewed;uint32_t scrub_page_off,scrub_pages;};
struct NativeAdrenoPoolGrant {
    uint32_t references,count,capacity,owner_pid;
    uint8_t viewed,retired,untracked;   /* a client view existed; retired for good; a view the kernel could not track existed */
    size_t bytes;
    NativeAdrenoPoolRun runs[1];   /* capacity of them, count used, in BO offset order */
};
extern "C" IOReturn native_adreno_pool_add(uint64_t physical,uint64_t bytes);
extern "C" volatile uint32_t native_adreno_pool_state[12],native_adreno_pool_fallbacks[8],native_adreno_pool_views[5];
extern "C" volatile uint64_t native_adreno_pool_zero[4];
/* Pre-Zeroed Clean-Hit telemetry (preserves exported symbol name for ABI compatibility):
 * [0] runs served directly from pre-zeroed `clean` bitmap with 0 sync scrub, [1] KiB served pre-zeroed. */
extern "C" volatile uint64_t native_adreno_pool_zero_skip[2];
/* Background Async Scrubber telemetry: [0] chunks pre-zeroed off-thread, [1] KiB pre-zeroed off-thread. */
extern "C" volatile uint64_t native_adreno_pool_bg_zero[2];
enum NativeAdrenoPoolFallback : unsigned {NativeAdrenoPoolNoRange,NativeAdrenoPoolTooLarge,NativeAdrenoPoolExhausted,
    NativeAdrenoPoolFragmented,NativeAdrenoPoolLimit,NativeAdrenoPoolNoMetadata,NativeAdrenoPoolKind,NativeAdrenoPoolScrubFailed};
static inline size_t NativeAdrenoPoolRunLimit(size_t pages) {return pages<16?pages:pages/16>16?pages/16:16;}
bool NativeAdrenoPoolUsable();
IOReturn NativeAdrenoPoolAllocate(size_t bytes,uint64_t limit,bool write_combined,NativeAdrenoPoolGrant **out);
IOReturn NativeAdrenoPoolAllocateForOwner(size_t bytes,uint64_t limit,bool write_combined,uint32_t owner_pid,bool allow_zero_skip,bool record_fallback,NativeAdrenoPoolGrant **out);
void NativeAdrenoPoolInvalidateOwner(uint32_t owner_pid);
void NativeAdrenoPoolRetain(NativeAdrenoPoolGrant *);
void NativeAdrenoPoolRelease(NativeAdrenoPoolGrant *);
void NativeAdrenoPoolNoteView(NativeAdrenoPoolGrant *,bool tracked=false);
extern "C" void NativeAdrenoPoolViewClosed(void *grant);
void NativeAdrenoPoolRetire(NativeAdrenoPoolGrant *);
bool NativeAdrenoPoolContains(uint64_t physical,uint64_t bytes);
/* Background Async Pool Scrubber interface:
 * - NativeAdrenoPoolRegisterDirtyNotifier: optional callback invoked (outside poolGate) when dirty pages are returned.
 * - NativeAdrenoPoolScrubBackgroundBatch: claims up to `max_pages` contiguous free dirty pages (prioritizing recycled pages),
 *   zero-fills them outside poolGate via NativeAdrenoPoolScrub, and marks them `clean=1`. Returns pages scrubbed (0 if none).
 * - NativeAdrenoPoolGetCleanStats: reports clean free KiB, total dirty free KiB, and urgent recycled-dirty KiB. */
void NativeAdrenoPoolRegisterDirtyNotifier(void (*notify_fn)(void));
size_t NativeAdrenoPoolScrubBackgroundBatch(size_t max_pages,bool urgent_only,size_t clean_reserve_pages);
void NativeAdrenoPoolGetCleanStats(uint64_t *out_clean_kib,uint64_t *out_dirty_free_kib,uint64_t *out_recycled_dirty_kib);
void *NativeAdrenoPoolMapRange(uint64_t physical,size_t bytes,void **owner);
IOReturn NativeAdrenoPoolScrub(void *mapping,size_t bytes,bool drop_lines);
#endif
