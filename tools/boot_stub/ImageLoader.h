// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef TB_IMAGE_LOADER_H
#define TB_IMAGE_LOADER_H
#include "MinimalDxeLayout.h"
/* Offsets are relative to the fully file-backed Linux Image buffer. */
typedef struct {
  uint64_t FileOffset, FileSize, SecOffset, SecCapacity, VectorRva;
  uint64_t ContextOffset;
  MD_SEC_CONTEXT_V2 Context;
} IL_REQUEST;
typedef struct { uint64_t Entry, Vectors, Context; } IL_RESULT;
/* No calls/jumps, cache or machine-state changes. Output untouched on failure. */
int il_load(void *image, uint64_t file_backed_size, const IL_REQUEST *request,
            IL_RESULT *result);
#endif
