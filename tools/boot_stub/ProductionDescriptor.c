// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "ProductionDescriptor.h"

static int extent(uint64_t offset, uint64_t size, uint64_t backing) {
    return size && offset <= backing && size <= backing - offset;
}
int production_external_ranges(uint64_t base, uint64_t backing,
                               MD_RANGE fdt, MD_RANGE initrd) {
    if (!base || !backing || backing > UINT64_MAX-base ||
        !fdt.base || !fdt.size || fdt.size > UINT64_MAX-fdt.base ||
        (base < fdt.base+fdt.size && fdt.base < base+backing)) return 0;
    if (!initrd.size) return initrd.base == 0;
    if (!initrd.base || initrd.size > UINT64_MAX-initrd.base ||
        (base < initrd.base+initrd.size && initrd.base < base+backing) ||
        (fdt.base < initrd.base+initrd.size && initrd.base < fdt.base+fdt.size)) return 0;
    return 1;
}
int production_request(uint64_t base, const PD_DESCRIPTOR *d,
                       MD_RANGE caller_stack, PF_INPUT *out, PF_OUTPUT *result) {
    if (!d || !out || !result || !base || (base & 4095) ||
        d->magic != PD_MAGIC || d->bytes != sizeof(*d) ||
        !d->backing || (d->backing & 4095) || d->backing > UINT64_MAX - base ||
        !extent(d->file,d->file_size,d->backing) ||
        !extent(d->sec,d->sec_capacity,d->backing) || !d->sec_size ||
        d->sec_size > d->sec_capacity ||
        !extent(d->context,480,d->backing) || !extent(d->trace,32,d->backing) ||
        !extent(d->fd,d->fd_size,d->backing) ||
        !extent(d->fv_offset,d->fv_size,d->fd_size) ||
        !extent(d->stack,d->stack_size,d->backing) ||
        !extent(d->arena,d->arena_size,d->backing) ||
        !extent(0,d->kernel_size,d->backing) ||
        !extent(d->wrapper,d->wrapper_size,d->backing)) return 0;
    if (!production_external_ranges(base,d->backing,d->fdt,d->initrd)) return 0;
    /* Reject descriptor/output alias before committing the converted request.
     * Pointer readability and physical non-aliasing remain caller premises. */
    uintptr_t dst = (uintptr_t)out, src = (uintptr_t)d, res = (uintptr_t)result;
    if (dst > UINTPTR_MAX - sizeof(*out) || src > UINTPTR_MAX - sizeof(*d) ||
        res > UINTPTR_MAX - sizeof(*result) ||
        (dst < src + sizeof(*d) && src < dst + sizeof(*out)) ||
        (dst < res + sizeof(*result) && res < dst + sizeof(*out)) ||
        (src < res + sizeof(*result) && res < src + sizeof(*d))) return 0;
    PF_INPUT q = {0};
    q.image = (void *)(uintptr_t)base;
    q.backing = d->backing;
    q.owned_image = (MD_RANGE){base,d->backing};
    q.caller_stack = caller_stack;
    q.owned_caller_stack = caller_stack;
    q.owned_out = (MD_RANGE){(uintptr_t)result,sizeof(*result)};
    q.reserved_bytes = 4096; q.minimum_free_bytes = 1048576;
    q.request.FileOffset=d->file; q.request.FileSize=d->file_size;
    q.request.SecOffset=d->sec; q.request.SecCapacity=d->sec_capacity;
    q.request.VectorRva=d->vectors; q.request.ContextOffset=d->context;
    MD_SEC_CONTEXT_V2 *c=&q.request.Context;
    c->Legacy=(MD_SEC_CONTEXT){base,d->backing,d->arena,d->arena_size,
        base+d->stack,d->stack_size,base+d->fd+d->fv_offset,d->fv_size,base+d->trace};
    c->Magic=MD_SEC_V2_MAGIC;c->Version=2;c->Bytes=480;
    c->Sec=(MD_RANGE){base+d->sec,d->sec_size};
    c->Kernel=(MD_RANGE){base,d->kernel_size};
    c->Wrapper=(MD_RANGE){base+d->wrapper,d->wrapper_size};
    c->PeFile=(MD_RANGE){base+d->file,d->file_size};
    c->Fd=(MD_RANGE){base+d->fd,d->fd_size};
    c->Fdt=d->fdt;c->Initrd=d->initrd;
    q.owned_fdt=d->fdt;q.owned_initrd=d->initrd;
    q.complete_pe=c->PeFile;
    *out=q;
    return 1;
}
