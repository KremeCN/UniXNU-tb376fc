// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef TB376FC_PRODUCTION_DESCRIPTOR_H
#define TB376FC_PRODUCTION_DESCRIPTOR_H
#include "ProductionFlow.h"

#define PD_MAGIC UINT64_C(0x31524450424d4254)
typedef struct {
    uint64_t magic, bytes, backing;
    uint64_t file, file_size, sec, sec_capacity, sec_size, vectors;
    uint64_t context, trace, stack, stack_size, arena, arena_size;
    uint64_t fd, fd_size, fv_offset, fv_size;
    uint64_t kernel_size, wrapper, wrapper_size;
    MD_RANGE fdt, initrd;
} PD_DESCRIPTOR;
/* Valid readable descriptor/input/output and real backing are caller premises.
 * Converts offsets only; no image writes and no transfer authorization. */
/* A readable FDT extent is supplied independently of its header totalsize.
 * Check all external spans before any Image load or mutation. */
int production_external_ranges(uint64_t base, uint64_t backing,
                               MD_RANGE fdt, MD_RANGE initrd);
int production_request(uint64_t base, const PD_DESCRIPTOR *descriptor,
                       MD_RANGE caller_stack, PF_INPUT *input, PF_OUTPUT *output);
#endif
