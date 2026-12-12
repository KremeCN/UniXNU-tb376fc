// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "FdtBootInfo.h"

#if defined(__STDC_HOSTED__) && __STDC_HOSTED__
#include <string.h>
#else
static const void *memchr(const void *p, int c, size_t n)
{
    const unsigned char *s = p;
    for (size_t i = 0; i < n; ++i) {
        if (s[i] == (unsigned char)c) return s + i;
    }
    return 0;
}

static int strcmp(const char *a, const char *b)
{
    while (*a && *a == *b) {
        ++a;
        ++b;
    }
    return (unsigned char)*a - (unsigned char)*b;
}
#endif

static uint32_t be32(const unsigned char *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static uint64_t be64(const unsigned char *p)
{
    return ((uint64_t)be32(p) << 32) | (uint64_t)be32(p + 4);
}

static int range(size_t p, size_t n, size_t end)
{
    return p <= end && n <= end - p;
}

static int separate(size_t a, size_t n, size_t b, size_t m)
{
    return a + n <= b || b + m <= a;
}

/* Prior tokens in /chosen have already been bounded and validated. */
static int duplicate(const unsigned char *b, size_t start, size_t stop,
                     size_t strings, const char *name)
{
    while (start < stop) {
        uint32_t tag = be32(b + start);
        start += 4;
        if (tag == 3u) {
            size_t n = be32(b + start), off = be32(b + start + 4);
            if (!strcmp((const char *)b + strings + off, name)) return 1;
            start = (start + 8u + n + 3u) & ~(size_t)3u;
        }
    }
    return 0;
}

FBI_STATUS fbi_parse(const void *fdt, size_t max_readable, FBI_INFO *out)
{
    const unsigned char *b = fdt;
    size_t total, so, sl, no, nl, ro, re, p, end;
    size_t chosen_content = 0;
    unsigned chosen_count = 0;
    unsigned char children[128], chosen[128];
    unsigned depth = 0;
    int root = 0, ended = 0;
    int has_start = 0, has_end = 0;
    uint64_t raw_start = 0, raw_end = 0;

    if (!fdt || !out || max_readable < 40u || max_readable > FBI_MAX_FDT_BYTES ||
        (uintptr_t)fdt > UINTPTR_MAX - max_readable ||
        (uintptr_t)out > UINTPTR_MAX - sizeof(*out)) {
        return FBI_ARGUMENT;
    }
    /* MD_SEC_CONTEXT_V2.Fdt carries info.fdt_pages as both the exact DTB header
     * pointer and a 4 KiB page-aligned external region, so require 4 KiB alignment. */
    if (((uintptr_t)fdt & 4095u) != 0) {
        return FBI_ALIGNMENT;
    }
    if ((uintptr_t)fdt + max_readable > (uintptr_t)out &&
        (uintptr_t)out + sizeof(*out) > (uintptr_t)fdt) {
        return FBI_ARGUMENT;
    }

    for (size_t i = 0; i < 128u; ++i) {
        children[i] = 0;
        chosen[i] = 0;
    }

    if (be32(b) != 0xd00dfeedu) return FBI_TREE;
    total = be32(b + 4);
    so = be32(b + 8);
    no = be32(b + 12);
    ro = be32(b + 16);
    nl = be32(b + 32);
    sl = be32(b + 36);

    if (total < 40u || total > max_readable || total > FBI_MAX_FDT_BYTES ||
        be32(b + 20) < 17u || be32(b + 24) > 17u ||
        so < 40u || no < 40u || ro < 40u ||
        (so & 3u) || (ro & 7u) || (sl & 3u) ||
        !range(so, sl, total) || !range(no, nl, total) ||
        !separate(so, sl, no, nl)) {
        return FBI_TREE;
    }

    re = ro;
    do {
        if (!range(re, 16u, total)) return FBI_TREE;
        re += 16u;
    } while (be32(b + re - 16u) || be32(b + re - 12u) ||
             be32(b + re - 8u) || be32(b + re - 4u));

    if (!separate(ro, re - ro, so, sl) || !separate(ro, re - ro, no, nl)) {
        return FBI_TREE;
    }

    p = so;
    end = so + sl;
    while (range(p, 4u, end)) {
        size_t token = p;
        uint32_t tag = be32(b + p);
        p += 4u;
        if (tag == 1u) {
            size_t start = p;
            while (p < end && b[p]) ++p;
            if (p == end || depth == 128u) return FBI_TREE;
            if (!depth) {
                if (root || p != start) return FBI_TREE;
                root = 1;
            } else {
                if (p == start || memchr(b + start, '/', p - start)) return FBI_TREE;
                children[depth - 1u] = 1;
            }
            chosen[depth] = (unsigned char)(depth == 1u && !strcmp((const char *)b + start, "chosen"));
            p = (p + 4u) & ~(size_t)3u;
            if (p > end) return FBI_TREE;
            if (chosen[depth]) {
                if (++chosen_count > 1u) return FBI_TREE;
                chosen_content = p;
            }
            children[depth] = 0;
            ++depth;
        } else if (tag == 2u) {
            if (!depth) return FBI_TREE;
            --depth;
        } else if (tag == 3u) {
            size_t len, name, z;
            if (!depth || children[depth - 1u] || !range(p, 8u, end)) return FBI_TREE;
            len = be32(b + p);
            name = be32(b + p + 4u);
            p += 8u;
            if (name >= nl || !range(p, len, end)) return FBI_TREE;
            z = name;
            while (z < nl && b[no + z]) ++z;
            if (z == nl || z == name ||
                (depth == 2u && chosen[1] &&
                 duplicate(b, chosen_content, token, no, (const char *)b + no + name))) {
                return FBI_TREE;
            }
            if (depth == 2u && chosen[1]) {
                const char *prop_name = (const char *)b + no + name;
                if (!strcmp(prop_name, "linux,initrd-start")) {
                    if (len != 4u && len != 8u) return FBI_TREE;
                    has_start = 1;
                    raw_start = (len == 8u) ? be64(b + p) : (uint64_t)be32(b + p);
                } else if (!strcmp(prop_name, "linux,initrd-end")) {
                    if (len != 4u && len != 8u) return FBI_TREE;
                    has_end = 1;
                    raw_end = (len == 8u) ? be64(b + p) : (uint64_t)be32(b + p);
                }
            }
            p = (p + len + 3u) & ~(size_t)3u;
            if (p > end) return FBI_TREE;
        } else if (tag == 4u) {
            continue;
        } else if (tag == 9u) {
            if (depth || !root || p != end) return FBI_TREE;
            ended = 1;
            break;
        } else {
            return FBI_TREE;
        }
    }

    if (!ended || has_start != has_end) {
        return FBI_TREE;
    }

    uint64_t fdt_base = (uint64_t)(uintptr_t)fdt;
    uint64_t fdt_totalsize = (uint64_t)total;
    uint64_t fdt_page_size = (fdt_totalsize + 4095u) & ~(uint64_t)4095u;
    if (fdt_page_size > UINT64_MAX - fdt_base) {
        return FBI_RANGE;
    }
    MD_RANGE fdt_pages = { fdt_base, fdt_page_size };

    uint64_t initrd_start = 0;
    uint64_t initrd_end = 0;
    MD_RANGE initrd_pages = { 0, 0 };

    if (has_start) {
        if (raw_end < raw_start) {
            return FBI_RANGE;
        }
        if (raw_end > raw_start) {
            if (raw_start == 0) {
                return FBI_RANGE;
            }
            uint64_t raw_len = raw_end - raw_start;
            if (raw_len > UINT64_MAX - 511u) {
                return FBI_RANGE;
            }
            uint64_t rounded_len = (raw_len + 511u) & ~(uint64_t)511u;
            if (rounded_len > UINT64_MAX - raw_start) {
                return FBI_RANGE;
            }
            uint64_t rounded_end = raw_start + rounded_len;
            uint64_t page_base = raw_start & ~(uint64_t)4095u;
            if (page_base == 0 || rounded_end > UINT64_MAX - 4095u) {
                return FBI_RANGE;
            }
            uint64_t page_end = (rounded_end + 4095u) & ~(uint64_t)4095u;
            if (page_end <= page_base) {
                return FBI_RANGE;
            }
            uint64_t page_size = page_end - page_base;
            if (fdt_pages.base < page_base + page_size &&
                page_base < fdt_pages.base + fdt_pages.size) {
                return FBI_RANGE;
            }
            initrd_start = raw_start;
            initrd_end = raw_end;
            initrd_pages = (MD_RANGE){ page_base, page_size };
        }
    }

    out->fdt_base = fdt_base;
    out->fdt_totalsize = fdt_totalsize;
    out->fdt_pages = fdt_pages;
    out->initrd_start = initrd_start;
    out->initrd_end = initrd_end;
    out->initrd_pages = initrd_pages;
    return FBI_OK;
}
