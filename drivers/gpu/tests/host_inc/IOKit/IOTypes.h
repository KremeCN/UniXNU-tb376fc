// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>
typedef int IOReturn;
typedef int boolean_t;
enum {
    kIOReturnSuccess = 0, kIOReturnError = 1, kIOReturnNoMemory = 2,
    kIOReturnNoResources = 3, kIOReturnBadArgument = 4, kIOReturnUnsupported = 5,
    kIOReturnNotPermitted = 6, kIOReturnBusy = 7, kIOReturnIOError = 8
};
