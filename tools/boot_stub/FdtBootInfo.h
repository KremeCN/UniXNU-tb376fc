// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef TB376FC_FDT_BOOT_INFO_H
#define TB376FC_FDT_BOOT_INFO_H

#include <stddef.h>
#include <stdint.h>
#include "MinimalDxeLayout.h"

#define FBI_MAX_FDT_BYTES (2u * 1024u * 1024u)

typedef enum {
  FBI_OK = 0,
  FBI_ARGUMENT = 1,
  FBI_ALIGNMENT = 2,
  FBI_TREE = 3,
  FBI_RANGE = 4
} FBI_STATUS;

typedef struct {
  uint64_t fdt_base;
  uint64_t fdt_totalsize;
  MD_RANGE fdt_pages;     /* [fdt_base, align_up(fdt_totalsize, 4096)) */
  uint64_t initrd_start;
  uint64_t initrd_end;
  MD_RANGE initrd_pages;  /* {0, 0} if absent/empty; else 4KiB-enclosing span of 512B-rounded [start, end) */
} FBI_INFO;

FBI_STATUS fbi_parse(const void *fdt, size_t max_readable, FBI_INFO *out);

#endif
