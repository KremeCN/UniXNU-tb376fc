// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "ProductionDescriptor.h"
#include "FdtBootInfo.h"

extern const PD_DESCRIPTOR production_descriptor;
extern unsigned char production_control_start[], production_control_end[];
extern unsigned char production_caller_stack[], production_caller_stack_top[];

PF_STATUS production_boot_entry(uint64_t base, uint64_t observed_fdt) {
    PD_DESCRIPTOR descriptor = production_descriptor;
    if (descriptor.fdt.base != 0) {
        if (observed_fdt != descriptor.fdt.base) return PF_INPUT_ERROR;
    } else {
        FBI_INFO info;
        if (observed_fdt == 0 || observed_fdt > UINTPTR_MAX ||
            descriptor.fdt.size == 0 || descriptor.fdt.size > FBI_MAX_FDT_BYTES ||
            descriptor.initrd.base != 0 || descriptor.initrd.size != 0) {
            return PF_INPUT_ERROR;
        }
        if (fbi_parse((const void *)(uintptr_t)observed_fdt,
                      (size_t)descriptor.fdt.size, &info) != FBI_OK) {
            return PF_INPUT_ERROR;
        }
        descriptor.fdt = info.fdt_pages;
        descriptor.initrd = info.initrd_pages;
    }
    PF_INPUT *input = (PF_INPUT *)(void *)production_control_start;
    PF_OUTPUT *output = (PF_OUTPUT *)(void *)(production_control_start + 2048);
    MD_RANGE stack = {
        (uintptr_t)production_caller_stack,
        (uintptr_t)production_caller_stack_top - (uintptr_t)production_caller_stack
    };
    if ((uintptr_t)production_control_end - (uintptr_t)production_control_start <
        2048 + sizeof(*output)) {
        return PF_INPUT_ERROR;
    }
    if (!production_request(base, &descriptor, stack, input, output)) {
        return PF_INPUT_ERROR;
    }
    input->control_storage = (MD_RANGE){
        (uintptr_t)production_control_start,
        (uintptr_t)production_control_end - (uintptr_t)production_control_start
    };
    return production_enter(input, output);
}
