// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "ProductionDescriptor.h"
#include "FdtBootInfo.h"

extern const PD_DESCRIPTOR production_descriptor;
extern unsigned char production_control_start[], production_control_end[];
extern unsigned char production_caller_stack[], production_caller_stack_top[];

_Static_assert(sizeof(PF_INPUT) <= 2048, "PF_INPUT exceeds 2048-byte control slot");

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
    uintptr_t ctrl_start = (uintptr_t)production_control_start;
    uintptr_t ctrl_end = (uintptr_t)production_control_end;
    uintptr_t stack_lo = (uintptr_t)production_caller_stack;
    uintptr_t stack_hi = (uintptr_t)production_caller_stack_top;
    if (ctrl_end < ctrl_start ||
        ctrl_end - ctrl_start < 2048 + sizeof(PF_OUTPUT) ||
        stack_hi <= stack_lo) {
        return PF_INPUT_ERROR;
    }
    PF_INPUT *input = (PF_INPUT *)(void *)production_control_start;
    PF_OUTPUT *output = (PF_OUTPUT *)(void *)(production_control_start + 2048);
    MD_RANGE stack = {
        stack_lo,
        stack_hi - stack_lo
    };
    if (!production_request(base, &descriptor, stack, input, output)) {
        return PF_INPUT_ERROR;
    }
    input->control_storage = (MD_RANGE){
        ctrl_start,
        ctrl_end - ctrl_start
    };
    return production_enter(input, output);
}
