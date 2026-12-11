// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <IOKit/IOTypes.h>
#include <stdlib.h>
#include <string.h>
struct IOLock { int dummy; };
static inline IOLock *IOLockAlloc() { return (IOLock *)calloc(1, sizeof(IOLock)); }
static inline void IOLockFree(IOLock *l) { free(l); }
static inline void IOLockLock(IOLock *) {}
static inline void IOLockUnlock(IOLock *) {}
static inline void *IOMallocZero(size_t s) { return calloc(1, s); }
static inline void IOFree(void *p, size_t) { free(p); }
static inline uint64_t mach_absolute_time() { static uint64_t t = 100; return t += 10; }
