// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <stddef.h>

void *memcpy(void *destination, const void *source, size_t bytes) {
    volatile unsigned char *out = destination;
    const volatile unsigned char *in = source;
    for (size_t i = 0; i < bytes; ++i) out[i] = in[i];
    return destination;
}

void *memset(void *destination, int value, size_t bytes) {
    volatile unsigned char *out = destination;
    for (size_t i = 0; i < bytes; ++i) out[i] = (unsigned char)value;
    return destination;
}
