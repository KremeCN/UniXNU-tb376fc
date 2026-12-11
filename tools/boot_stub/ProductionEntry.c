// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "ProductionFlow.h"

extern uint64_t production_transfer(void *context, uint64_t entry, uint64_t stack_top);

/* Caller owns the input/output and proves real backing and platform state.
 * PF_OK is a layout/load result, not authority to use arbitrary physical RAM.
 * A successful architecture transfer never returns to this function. */
PF_STATUS production_enter(const PF_INPUT *input, PF_OUTPUT *output) {
    PF_STATUS status = pf_prepare(input, output);
    if (status != PF_OK) return status;
    uint64_t top = input->request.Context.Legacy.StackBase +
                   input->request.Context.Legacy.StackSize;
    production_transfer((void *)(uintptr_t)output->loaded.Context,
                        output->loaded.Entry, top);
    return PF_INPUT_ERROR;
}
