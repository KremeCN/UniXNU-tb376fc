// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB376FC IONetworkStackUserClient for stock configd InterfaceNamer.
//
// Root cause proven by Boot #4 Preferences 8-frame backtrace + 24A446 configd
// disassembly:
//   Tb376fcUsbNcmIoKit publishes a synthetic IONetworkStack : public IOService
//   without newUserClient()/IOUserClientClass. configd's InterfaceNamer calls
//   IOServiceOpen(IONetworkStack, ..., 0, &connect), receives kIOReturnUnsupported,
//   leaves g_stack_connect == 0, and therefore NEVER publishes Plugin:InterfaceNamer
//   (*QUIET* / *COMPLETE*) to SCDynamicStore until WaitQuietTimeout = 300s!
//   Preferences's main thread blocks in _____wait_for_IOKit_to_quiesce_block_invoke ->
//   _SCDynamicStoreNotifyWait, freezing Settings (0/10 icons painted, 0x8BADF00D at 15s).
//
// Providing IONetworkStackUserClient (admin/root-only via clientHasPrivilege, matching
// stock Apple IONetworkStackUserClient) and attaching IOUserClientClass to IONetworkStack
// lets configd's InterfaceNamer open IONetworkStack, name en0 cleanly, and publish
// Plugin:InterfaceNamer (*QUIET* & *COMPLETE*) immediately at boot.

#ifndef TB376FC_HID2_HOST_TEST

#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>

namespace {
uint32_t gNetStackUcOpens = 0U;
uint32_t gNetStackUcSetProps = 0U;
} // namespace

class IONetworkStackUserClient : public IOUserClient {
    OSDeclareDefaultStructors(IONetworkStackUserClient)

private:
    UInt32 fType;

public:
    virtual bool initWithTask(task_t owningTask, void *securityToken,
                              UInt32 type, OSDictionary *properties) APPLE_KEXT_OVERRIDE;
    virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
    virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
    virtual IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
    virtual IOReturn setProperties(OSObject *properties) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(IONetworkStackUserClient, IOUserClient)

bool IONetworkStackUserClient::initWithTask(task_t owningTask, void *securityToken,
                                            UInt32 type, OSDictionary *properties) {
    if (clientHasPrivilege(securityToken, kIOClientPrivilegeAdministrator) != kIOReturnSuccess) {
        return false;
    }
    fType = type;
    return IOUserClient::initWithTask(owningTask, securityToken, type, properties);
}

bool IONetworkStackUserClient::start(IOService *provider) {
    if (!provider || !IOUserClient::start(provider)) {
        return false;
    }
    const uint32_t n = __atomic_add_fetch(&gNetStackUcOpens, 1U, __ATOMIC_RELAXED);
    if (n <= 4U) {
        IOLog("[tb376fc-netstack-uc] opened #%u type=%u\n", n, static_cast<unsigned>(fType));
    }
    return true;
}

void IONetworkStackUserClient::stop(IOService *provider) {
    IOUserClient::stop(provider);
}

IOReturn IONetworkStackUserClient::clientClose(void) {
    terminate();
    return kIOReturnSuccess;
}

IOReturn IONetworkStackUserClient::setProperties(OSObject *properties) {
    OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
    if (!dict) {
        return kIOReturnBadArgument;
    }
    const uint32_t n = __atomic_add_fetch(&gNetStackUcSetProps, 1U, __ATOMIC_RELAXED);
    if (n <= 8U) {
        int32_t cmd = -1;
        int32_t unit = -1;
        if (OSNumber *cmdNum = OSDynamicCast(OSNumber, dict->getObject("IONetworkStackUserCommand"))) {
            cmd = static_cast<int32_t>(cmdNum->unsigned32BitValue());
        }
        if (OSNumber *unitNum = OSDynamicCast(OSNumber, dict->getObject("IOInterfaceUnit"))) {
            unit = static_cast<int32_t>(unitNum->unsigned32BitValue());
        }
        IOLog("[tb376fc-netstack-uc] setProperties #%u cmd=%d unit=%d\n", n, cmd, unit);
    }
    return kIOReturnSuccess;
}

#endif // !TB376FC_HID2_HOST_TEST
