// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef TB376FC_VERIFIED_MEMORY_H
#define TB376FC_VERIFIED_MEMORY_H
#include <stdint.h>
#include <mach/kern_return.h>
#include <mach/vm_types.h>
#ifdef __cplusplus
extern "C" {
#endif
kern_return_t m4_verified_loader_range(uint64_t physical, uint64_t bytes);
kern_return_t m4_verified_memory_layout(uint64_t envelope, uint64_t key, vm_size_t *key_offset, vm_size_t *total);
kern_return_t m4_verified_memory_allocate(vm_offset_t *address, vm_size_t bytes);
kern_return_t m4_verified_memory_seal(vm_offset_t address, vm_size_t bytes);
void m4_verified_memory_free(vm_offset_t address, vm_size_t bytes);
#ifdef __cplusplus
}
#endif
#endif
