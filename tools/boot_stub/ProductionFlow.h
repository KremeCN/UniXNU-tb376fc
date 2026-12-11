// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef TB_PRODUCTION_FLOW_H
#define TB_PRODUCTION_FLOW_H
#include "ImageLoader.h"

/* Numeric claims only: caller proves accessibility, lifetime, permissions,
 * physical non-aliasing and independent non-returning SEC identity.
 * No checkpoint descriptor, saved Linux x0, device or publication transport.
 * Flags=0 is necessary, never proof that a PE is production SEC. */
typedef struct {
  void *image;
  uint64_t backing;
  IL_REQUEST request;
  MD_RANGE owned_image, complete_pe, caller_stack, owned_caller_stack;
  MD_RANGE owned_fdt, owned_initrd, owned_external[MD_MAX_EXTERNAL];
  MD_RANGE owned_out;
  uint64_t reserved_bytes, minimum_free_bytes;
  /* Optional image-backed mutable request/output storage, disjoint from every
   * other live range. Zero keeps the original external-control contract. */
  MD_RANGE control_storage;
} PF_INPUT;
typedef struct {
  IL_RESULT loaded;
  MD_LAYOUT layout;
  uint64_t sec_capacity, context_bytes, stack_bytes, trace_bytes;
} PF_OUTPUT;
typedef enum { PF_OK=0, PF_INPUT_ERROR, PF_LAYOUT_ERROR, PF_PE_ERROR } PF_STATUS;
/* Validation/budget only; does not parse PE or authorize a jump. Output unchanged
 * on failure. pf_prepare additionally delegates complete PE validation and
 * relocation to il_load. Neither function executes SEC. Single-entry; no
 * concurrent mutation of inputs/backing; input and output storage must be
 * independent of Image, external ranges and the active caller stack. */
PF_STATUS pf_budget(const PF_INPUT *input, PF_OUTPUT *out);
PF_STATUS pf_prepare(const PF_INPUT *input, PF_OUTPUT *out);
/* Successful transfer does not return. Requires independently established
 * production SEC identity, mappings and CPU conditions in addition to PF_INPUT. */
PF_STATUS production_enter(const PF_INPUT *input, PF_OUTPUT *out);
#endif
