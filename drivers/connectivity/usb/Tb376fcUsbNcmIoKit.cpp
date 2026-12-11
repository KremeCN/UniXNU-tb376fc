// SPDX-License-Identifier: BSD-2-Clause-Patent
// Late-Registered IOKit Network Stack & Ethernet Interface (en0)
// Keeps IONetworkStack + en0 attached for SpringBoard/configd boot stability while yielding
// IOPrimaryInterface & active Ethernet link priority to Wi-Fi (en1) whenever Wi-Fi is active!
//
// Compiled with __DATA,__mod_init_func stripped and __GLOBAL__sub_I_Tb376fcUsbNcmIoKit.cpp
// globalized so registration happens deterministically via OSMetaClass::preModLoad/postModLoad.
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <libkern/OSReturn.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>

class IONetworkStack : public IOService {
    OSDeclareDefaultStructors(IONetworkStack)
};
OSDefineMetaClassAndStructors(IONetworkStack, IOService)

class IONetworkInterface : public IOService {
    OSDeclareDefaultStructors(IONetworkInterface)
};
OSDefineMetaClassAndStructors(IONetworkInterface, IOService)

class IOEthernetInterface : public IONetworkInterface {
    OSDeclareDefaultStructors(IOEthernetInterface)
};
OSDefineMetaClassAndStructors(IOEthernetInterface, IONetworkInterface)

class IONetworkController : public IOService {
    OSDeclareDefaultStructors(IONetworkController)
};
OSDefineMetaClassAndStructors(IONetworkController, IOService)

class IOEthernetController : public IONetworkController {
    OSDeclareDefaultStructors(IOEthernetController)
};
OSDefineMetaClassAndStructors(IOEthernetController, IONetworkController)

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
extern void tb376fc_ncm_iokit_static_init(void)
    __asm__("__GLOBAL__sub_I_Tb376fcUsbNcmIoKit.cpp");
}

namespace {

static uint32_t gNcmIoKitPublished = 0u;

static bool isWifiPrimaryMode() {
    uint32_t ncmPrim = 0u;
    if (PE_parse_boot_argn("tb376fc-ncm-primary", &ncmPrim, sizeof(ncmPrim)) && ncmPrim != 0u) {
        return false;
    }
    uint32_t wifiMode = 0u, wifiSet = 0u;
    (void)PE_parse_boot_argn("tb376fc-wifi", &wifiMode, sizeof(wifiMode));
    (void)PE_parse_boot_argn("tb376fc-wifi-settings", &wifiSet, sizeof(wifiSet));
    return (wifiMode != 0u || wifiSet != 0u);
}

static const OSMetaClass *findMeta(const char *name) {
    const OSSymbol *sym = OSSymbol::withCString(name);
    if (!sym) return nullptr;
    const OSMetaClass *m = OSMetaClass::getMetaClassWithName(sym);
    sym->release();
    return m;
}

}  // namespace

extern "C" int tb376fc_usb_ncm_iokit_publish(const uint8_t mac[6]) {
    if (!mac) return -1;
    if (__atomic_exchange_n(&gNcmIoKitPublished, 1u, __ATOMIC_ACQ_REL) != 0u) {
        return 0;
    }

    if (findMeta("IOEthernetInterface") == nullptr) {
        void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
        if (!handle) {
            IOLog("[tb376fc-ncm-iokit] ERROR: OSMetaClass::preModLoad failed\n");
            return -2;
        }
        if (OSMetaClass::checkModLoad(handle)) {
            tb376fc_ncm_iokit_static_init();
        }
        const bool good = OSMetaClass::checkModLoad(handle);
        const OSReturn prc = OSMetaClass::postModLoad(handle);
        if (!good || prc != kOSReturnSuccess || findMeta("IOEthernetInterface") == nullptr) {
            IOLog("[tb376fc-ncm-iokit] ERROR: postModLoad failed good=%d rc=0x%x\n",
                  good ? 1 : 0, static_cast<unsigned>(prc));
            return -3;
        }
    }

    IOService *res = IOService::getResourceService();
    if (!res) {
        IOLog("[tb376fc-ncm-iokit] ERROR: getResourceService() NULL\n");
        return -4;
    }

    const bool wifiPrim = isWifiPrimaryMode();
    const uint64_t linkStatus = wifiPrim ? 1ull : 3ull;
    const uint64_t linkSpeed = wifiPrim ? 0ull : 480000000ull;

    bool stackOk = false;
    if (IONetworkStack *stack = OSTypeAlloc(IONetworkStack)) {
        if (stack->init()) {
            stack->setName("IONetworkStack");
            if (stack->attach(res)) {
                stack->registerService();
                stackOk = true;
            }
        }
        stack->release();
    }

    bool ctrlOk = false;
    bool ifaceOk = false;
    IOEthernetController *ctrl = OSTypeAlloc(IOEthernetController);
    if (ctrl && ctrl->init()) {
        ctrl->setName("Tb376fcUsbNcmEthernetController");
        ctrl->setProperty("IOMACAddress", const_cast<uint8_t *>(mac), 6u);
        ctrl->setProperty("IOBuiltin", wifiPrim ? kOSBooleanFalse : kOSBooleanTrue);
        ctrl->setProperty("IOActive", wifiPrim ? kOSBooleanFalse : kOSBooleanTrue);
        ctrl->setProperty("IOLinkStatus", linkStatus, 32u);
        ctrl->setProperty("IOLinkSpeed", linkSpeed, 64u);
        ctrl->setProperty("IOActiveMedium", wifiPrim ? "none" : "1000baseT");
        ctrl->setProperty("IOSelectedMedium", "1000baseT");
        ctrl->setProperty("IOModel", "USB 10/100/1000 LAN");
        ctrl->setProperty("IOVendor", "Lenovo TB376FC");
        if (ctrl->attach(res)) {
            ctrl->registerService();
            ctrlOk = true;

            IOEthernetInterface *iface = OSTypeAlloc(IOEthernetInterface);
            if (iface && iface->init()) {
                iface->setName("en0");
                iface->setProperty("BSD Name", "en0");
                iface->setProperty("IOInterfaceNamePrefix", "en");
                iface->setProperty("IOInterfaceUnit", static_cast<uint64_t>(0u), 32u);
                iface->setProperty("IOInterfaceType", static_cast<uint64_t>(6u), 32u);
                iface->setProperty("IOInterfaceFlags", static_cast<uint64_t>(0x8863u), 32u);
                iface->setProperty("IOInterfaceExtraFlags", static_cast<uint64_t>(0u), 32u);
                iface->setProperty("IOInterfaceState", static_cast<uint64_t>(wifiPrim ? 1u : 3u), 32u);
                iface->setProperty("IOMaxTransferUnit", static_cast<uint64_t>(1500u), 32u);
                iface->setProperty("IOMACAddress", const_cast<uint8_t *>(mac), 6u);
                iface->setProperty("IOPrimaryInterface", wifiPrim ? kOSBooleanFalse : kOSBooleanTrue);
                iface->setProperty("IOBuiltin", wifiPrim ? kOSBooleanFalse : kOSBooleanTrue);
                iface->setProperty("IOActive", wifiPrim ? kOSBooleanFalse : kOSBooleanTrue);
                iface->setProperty("IOLinkStatus", linkStatus, 32u);
                iface->setProperty("IOLinkSpeed", linkSpeed, 64u);
                iface->setProperty("IOActiveMedium", wifiPrim ? "none" : "1000baseT");
                iface->setProperty("IOSelectedMedium", "1000baseT");
                iface->setProperty("IORequiredSpace", static_cast<uint64_t>(0u), 32u);
                if (iface->attach(ctrl)) {
                    iface->registerService();
                    ifaceOk = true;
                }
            }
            OSSafeReleaseNULL(iface);
        }
    }
    OSSafeReleaseNULL(ctrl);

    IOLog("[tb376fc-ncm-iokit] published stack=%u ctrl=%u en0=%u wifi_prim=%u mac=%02x:%02x:%02x:%02x:%02x:%02x\n",
          stackOk ? 1u : 0u, ctrlOk ? 1u : 0u, ifaceOk ? 1u : 0u, wifiPrim ? 1u : 0u,
          mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    return (stackOk && ctrlOk && ifaceOk) ? 0 : -5;
}
