// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef TB376FC_MEMORY_BOUNDS_H
#define TB376FC_MEMORY_BOUNDS_H
#include <stdint.h>
#include <stddef.h>
static inline int m4_memory_layout(uint64_t envelope, uint64_t key, uint64_t page,
    uint64_t *key_offset, uint64_t *total)
{
    if (!key_offset || !total) return 0;
    *key_offset = *total = 0;
    if (!envelope || !key || (page != 4096 && page != 16384) ||
        envelope > UINT64_MAX - (page - 1)) return 0;
    uint64_t offset = (envelope + page - 1) & ~(page - 1);
    if (key > UINT64_MAX - offset || offset + key > UINT64_MAX - (page - 1)) return 0;
    *total = (offset + key + page - 1) & ~(page - 1);
    *key_offset = offset;
    return 1;
}
static inline int m4_range_valid(uint64_t base, uint64_t size)
{ return size && size <= UINT64_MAX - base; }
static inline int m4_range_contains(uint64_t base, uint64_t size, uint64_t at, uint64_t bytes)
{ return m4_range_valid(base, size) && m4_range_valid(at, bytes) && at >= base && bytes <= size && at-base <= size-bytes; }
static inline int m4_range_overlap(uint64_t a, uint64_t n, uint64_t b, uint64_t m)
{ return m4_range_valid(a,n) && m4_range_valid(b,m) && a < b+m && b < a+n; }
static inline uint64_t m4_range_u64(const uint8_t *p)
{ uint64_t v=0; for(unsigned i=0;i<8;++i) v|=(uint64_t)p[i]<<(i*8); return v; }
static inline int m4_range_exclusions(uint64_t owned, uint64_t owned_bytes,
    uint64_t at, uint64_t bytes, const uint8_t *pairs, size_t length)
{
    if (!pairs || !length || (length & 15) || !m4_range_contains(owned,owned_bytes,at,bytes)) return 0;
    uint64_t previous=owned; int empty=0;
    for(size_t i=0;i<length;i+=16) {
        uint64_t b=m4_range_u64(pairs+i), n=m4_range_u64(pairs+i+8);
        if (!b && !n) { empty=1; continue; }
        if (empty || !m4_range_contains(owned,owned_bytes,b,n) || b<previous || m4_range_overlap(at,bytes,b,n)) return 0;
        previous=b+n;
    }
    return 1;
}
#endif
