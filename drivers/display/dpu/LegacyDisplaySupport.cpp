// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * TB376FC Legacy Display Surface Factory & Boot Progress Stubs (iPadOS 27 / 24A446).
 */
#include <IOKit/IOMemoryDescriptor.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/libkern.h>

extern "C" IOMemoryDescriptor *native_legacy_surface_descriptor(OSObject *);
extern "C" OSObject *native_legacy_surface_create(OSObject *, void *, OSDictionary *);
extern "C" IOReturn native_legacy_surface_allocate(OSObject *);
extern "C" uint64_t native_legacy_surface_width(OSObject *);
extern "C" uint64_t native_legacy_surface_height(OSObject *);
extern "C" uint64_t native_legacy_surface_stride(OSObject *);
extern "C" uint32_t native_legacy_surface_format(OSObject *);
extern "C" uint32_t native_legacy_surface_planes(OSObject *);

extern "C" const unsigned native_legacy_request_layout[6] = { 17, 81, 984, 996, 1008, 2944 };

extern "C" OSObject *native_legacy_default_surface_create(
    OSObject *root, uint32_t width, uint32_t height) {
    if (!root || !width || !height || width > 16384u || height > 16384u) {
        return nullptr;
    }
    const uint64_t stride = (uint64_t(width) * 4u + 127u) & ~uint64_t(127u);
    const uint64_t bytes = (stride * height + 4095u) & ~uint64_t(4095u);
    OSDictionary *properties = OSDictionary::withCapacity(6);
    if (!properties) {
        return nullptr;
    }
    const char *keys[] = {
        "IOSurfaceWidth",
        "IOSurfaceHeight",
        "IOSurfaceBytesPerRow",
        "IOSurfaceBytesPerElement",
        "IOSurfacePixelFormat",
        "IOSurfaceAllocSize",
    };
    const uint64_t values[] = { width, height, stride, 4u, 0x42475241u, bytes };
    bool valid = true;
    for (unsigned i = 0; i < 6 && valid; ++i) {
        OSNumber *number = OSNumber::withNumber(values[i], 64);
        valid = number && properties->setObject(keys[i], number);
        if (number) {
            number->release();
        }
    }
    OSObject *surface = valid ? native_legacy_surface_create(root, nullptr, properties) : nullptr;
    properties->release();
    if (!surface) {
        printf("tb376fc-fb: default surface factory failed\n");
        return nullptr;
    }
    IOReturn status = native_legacy_surface_allocate(surface);
    IOMemoryDescriptor *memory = native_legacy_surface_descriptor(surface);
    valid = status == kIOReturnSuccess && memory && memory->getLength() >= bytes &&
            native_legacy_surface_width(surface) == width &&
            native_legacy_surface_height(surface) == height &&
            native_legacy_surface_stride(surface) == stride &&
            native_legacy_surface_format(surface) == 0x42475241u &&
            native_legacy_surface_planes(surface) == 0u;
    printf("tb376fc-fb: default surface %p status 0x%x valid %u %ux%u stride %llu bytes %llu\n",
           surface, status, valid ? 1u : 0u, width, height,
           static_cast<unsigned long long>(stride), static_cast<unsigned long long>(bytes));
    if (!valid) {
        surface->release();
        return nullptr;
    }
    return surface;
}

extern "C" uint64_t native_legacy_surface_allocation(OSObject *surface) {
    IOMemoryDescriptor *memory = native_legacy_surface_descriptor(surface);
    return memory ? memory->getLength() : 0u;
}

extern "C" {
char boot_progress_ext[8][48];
int boot_progress_prepare_scanout(void) { return 1; }
void boot_progress_cancel_scanout(void) {}
void boot_progress_stage(const char *) {}
int boot_progress_pulse_anchor(uintptr_t, uint64_t, unsigned, unsigned, unsigned) { return 0; }
}
