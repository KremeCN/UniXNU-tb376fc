// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "Tb376fcVerifiedMemory.h"
#include <vm/vm_kern_xnu.h>
#include <vm/vm_map_internal.h>
#include <mach/vm_statistics.h>
#include <mach/vm_param.h>
#include "Tb376fcMemoryBounds.h"
#include <pexpert/pexpert.h>
#include <pexpert/arm64/boot.h>

kern_return_t
m4_verified_loader_range(uint64_t physical, uint64_t bytes)
{
    const boot_args *args = (const boot_args *)PE_state.bootArgs;
    if (!args || !bytes || bytes > 128ULL * 1024 * 1024 || (physical & 16383) ||
        args->topOfKernelData < args->physBase ||
        !m4_range_contains(args->physBase, args->memSize, physical, bytes) ||
        !m4_range_contains(args->physBase, args->topOfKernelData - args->physBase, physical, bytes))
        return KERN_INVALID_ARGUMENT;
    /* PlaceImage puts policies last; require its exact 16KiB-rounded tail.
     * This excludes all earlier kernel/args/tree/Data/cache/addon allocations. */
    if (physical + bytes > UINT64_MAX - 16383 ||
        ((physical + bytes + 16383) & ~16383ULL) != args->topOfKernelData)
        return KERN_INVALID_ARGUMENT;
    return KERN_SUCCESS;
}

kern_return_t
m4_verified_memory_layout(uint64_t envelope, uint64_t key, vm_size_t *offset, vm_size_t *total)
{
    uint64_t o = 0, n = 0;
    if (!offset || !total) return KERN_INVALID_ARGUMENT;
    *offset = *total = 0;
    if (!m4_memory_layout(envelope, key, PAGE_SIZE, &o, &n) ||
        n > (vm_size_t)-1 || (n & PAGE_MASK)) return KERN_INVALID_ARGUMENT;
    *offset = (vm_size_t)o;
    *total = (vm_size_t)n;
    return KERN_SUCCESS;
}

kern_return_t
m4_verified_memory_allocate(vm_offset_t *address, vm_size_t bytes)
{
    if (!address || !bytes || (bytes & PAGE_MASK)) return KERN_INVALID_ARGUMENT;
    return kmem_alloc(kernel_map, address, bytes, KMA_KOBJECT | KMA_DATA,
        VM_KERN_MEMORY_SECURITY);
}

kern_return_t
m4_verified_memory_seal(vm_offset_t address, vm_size_t bytes)
{
    if (!address || !bytes || ((address | bytes) & PAGE_MASK) ||
        bytes > (vm_offset_t)-1 - address) return KERN_INVALID_ARGUMENT;
    /* XNU27 takes set_max before new_prot; TRUE also removes future write permission. */
    kern_return_t kr = vm_map_protect(kernel_map, address, address + bytes, TRUE, VM_PROT_READ);
    if (kr != KERN_SUCCESS) return kr;
    vm_map_offset_ut cursor = address;
    while (cursor < address + bytes) {
        vm_map_offset_ut region = cursor;
        vm_map_size_ut size = 0;
        struct vm_region_basic_info_64 info = {0};
        mach_msg_type_number_t count = VM_REGION_BASIC_INFO_COUNT_64;
        mach_port_t object = MACH_PORT_NULL;
        kr = vm_map_region(kernel_map, &region, &size, VM_REGION_BASIC_INFO_COUNT_64,
            (vm_region_info_t)&info, &count, &object);
        if (kr != KERN_SUCCESS) return kr;
        if (region != cursor || !size || size > (vm_offset_t)-1 - region ||
            count != VM_REGION_BASIC_INFO_COUNT_64 || info.protection != VM_PROT_READ ||
            info.max_protection != VM_PROT_READ || object != MACH_PORT_NULL)
            return KERN_PROTECTION_FAILURE;
        cursor = size >= address + bytes - cursor ? address + bytes : cursor + size;
    }
    return KERN_SUCCESS;
}

void
m4_verified_memory_free(vm_offset_t address, vm_size_t bytes)
{
    kmem_free(kernel_map, address, bytes);
}
