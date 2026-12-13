// SPDX-License-Identifier: BSD-2-Clause-Patent
// Late-Registered IOKit IO80211Controller, IO80211Interface (en1),
// and IO80211APIUserClient (24A446 IO80211.framework IOUC ABI + wifid seatbelt class)
// + gIODTPlane:/arm-io/wlan + /chosen/mac-address-wifi0 for iPadOS 27 (24A446) wifid/CoreWiFi/Settings.
//
// Coexists cleanly with USB NCM (en0 / IONetworkStack / IOEthernetInterface in libTb376fcUsbNetDbgP3S3C.a):
//   - Reuses USB NCM's IOEthernetController / IOEthernetInterface base classes (0 duplicate symbols)
//   - Never creates a duplicate IONetworkStack (preserves en0 + IONetworkStackUserClient!)
//   - Compiled with __DATA,__mod_init_func stripped and __GLOBAL__sub_I_Tb376fcWifiIoKit.cpp globalized
//   - Zero WC-unsafe builtins, zero FP/SIMD, zero dc zva.
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IORegistryEntry.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <libkern/OSReturn.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>

#include "Tb376fcWifiApple80211.h"
#include "Tb376fcWifiPs.h"

extern "C" {
extern volatile uint32_t tb376fc_display_panel_powered __attribute__((weak_import));
extern volatile uint32_t tb376fc_s2idle_current_state __attribute__((weak_import));
extern kmod_info_t g_kernel_kmod_info;
extern void proc_selfname(char *buf, int size);
extern int  proc_selfpid(void);
extern mach_port_t ipc_port_copy_send_mqueue(mach_port_t port);
extern void clock_get_uptime(uint64_t *result);
extern void absolutetime_to_nanoseconds(uint64_t abstime, uint64_t *result);
extern void tb376fc_ncm_iokit_static_init(void)
    __asm__("__GLOBAL__sub_I_Tb376fcUsbNcmIoKit.cpp");
extern void tb376fc_wifi_iokit_static_init(void)
    __asm__("__GLOBAL__sub_I_Tb376fcWifiIoKit.cpp");
extern int tb376fc_wifi_iouc_ioctl(
    int is_set,
    int32_t req_type,
    int32_t *io_val,
    uint8_t *io_buf,
    uint32_t *io_len,
    uint32_t buf_cap,
    uint32_t *out_is_scalar);
}

class IO80211APIUserClient;

namespace {

static constexpr uint32_t kIoucSmallStructBytes = 0x3c30u;  /* 15408 B: cmd(4)+len(4)+data(0x3c00)+req(40) */
static constexpr uint32_t kIoucSmallReqOff      = 0x3c08u;
static constexpr uint32_t kIoucLargeStructBytes = 0x3c030u; /* 245808 B: cmd(4)+len(4)+data(0x3c000)+req(40) */
static constexpr uint32_t kIoucLargeReqOff      = 0x3c008u;
static constexpr uint32_t kIoucBufCap           = 16384u;
static constexpr uint32_t kEventRingBufBytes    = 32768u;   /* 8 pages per monitored client */
static constexpr uint32_t kEventRingStateBytes  = 4096u;    /* 1 page: {u32 readOff, u32 writeOff} */
static constexpr uint32_t kMaxEventPipeClients  = 32u;

static IOLock  *gIoucLock       = nullptr;
static IOLock  *gEventPipeLock  = nullptr;
static uint8_t *gIoucScratch    = nullptr;
static IO80211APIUserClient *gEventPipeClients[kMaxEventPipeClients];
static volatile uint32_t gIoucOpenCount     = 0u;
static volatile uint32_t gIocDiagBudget     = 240u;
static volatile uint32_t gIocDiagCritBudget = 64u;
static volatile uint32_t gEvPipeLogBudget   = 40u;
static uint32_t gIoucSeenGet[20];
static uint32_t gIoucSeenSet[20];
static uint32_t gIocDiagGetCnt[640];
static uint32_t gIocDiagSetCnt[640];

static bool ioucMarkFirstSeen(bool is_set, int32_t req_type) {
    if (req_type < 0 || req_type >= 640) return true;
    uint32_t *bm = is_set ? gIoucSeenSet : gIoucSeenGet;
    const uint32_t w = static_cast<uint32_t>(req_type) >> 5;
    const uint32_t bit = 1u << (static_cast<uint32_t>(req_type) & 31u);
    const uint32_t prev = __atomic_fetch_or(&bm[w], bit, __ATOMIC_RELAXED);
    return (prev & bit) == 0u;
}

static uint32_t ioucBumpCount(bool is_set, int32_t req_type) {
    if (req_type < 0 || req_type >= 640) return 1u;
    uint32_t *arr = is_set ? gIocDiagSetCnt : gIocDiagGetCnt;
    return __atomic_add_fetch(&arr[req_type], 1u, __ATOMIC_RELAXED);
}

static bool ioucShouldLogRepeat(uint32_t cnt, int rc, bool is_set, int32_t req_type) {
    if (cnt == 64u || cnt == 256u || cnt == 1024u || cnt == 4096u) {
        return true;
    }
    /* Log unexpected error repeats (excluding normal GET IOC_11 end-of-scan EIO=5) */
    if (rc != 0 && !(!is_set && req_type == TB376FC_A11_IOC_SCAN_RESULT && rc == TB376FC_A11_ERR_EIO)) {
        if (cnt == 2u || cnt == 10u || cnt == 50u || cnt == 200u) {
            return true;
        }
    }
    return false;
}

static void ioucZero(void *dst, size_t n) {
    volatile uint8_t *p = static_cast<volatile uint8_t *>(dst);
    for (size_t i = 0u; i < n; ++i) {
        p[i] = 0u;
    }
}

static void ioucCopy(void *dst, const void *src, size_t n) {
    volatile uint8_t *d = static_cast<volatile uint8_t *>(dst);
    const uint8_t *s = static_cast<const uint8_t *>(src);
    for (size_t i = 0u; i < n; ++i) {
        d[i] = s[i];
    }
}

static uint32_t ioucRdLe32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

static void ioucWrLe32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xffu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xffu);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xffu);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xffu);
}

static uint32_t ioucInputTotalBytes(const IOExternalMethodArguments *args) {
    if (!args) return 0u;
    if (args->structureInputDescriptor != nullptr) {
        const uint64_t l = args->structureInputDescriptor->getLength();
        return (l > 0xffffffffull) ? 0xffffffffu : static_cast<uint32_t>(l);
    }
    if (args->structureInput != nullptr) {
        return args->structureInputSize;
    }
    return 0u;
}

static uint32_t ioucOutputCapacity(const IOExternalMethodArguments *args) {
    if (!args) return 0u;
    if (args->structureOutputDescriptor != nullptr) {
        return args->structureOutputDescriptorSize;
    }
    if (args->structureOutput != nullptr) {
        return args->structureOutputSize;
    }
    return 0u;
}

static IOReturn ioucReadIn(
    const IOExternalMethodArguments *args,
    uint32_t offset,
    void *dst,
    uint32_t len) {
    if (len == 0u) return kIOReturnSuccess;
    if (!args || !dst) return kIOReturnBadArgument;
    if (args->structureInputDescriptor != nullptr) {
        IOMemoryDescriptor *md = args->structureInputDescriptor;
        const uint64_t total = md->getLength();
        if (static_cast<uint64_t>(offset) + static_cast<uint64_t>(len) > total) {
            return kIOReturnBadArgument;
        }
        const IOReturn pr = md->prepare();
        if (pr != kIOReturnSuccess) return pr;
        const IOByteCount got = md->readBytes(offset, dst, len);
        (void)md->complete();
        return (got == len) ? kIOReturnSuccess : kIOReturnVMError;
    }
    if (args->structureInput != nullptr &&
        static_cast<uint64_t>(offset) + static_cast<uint64_t>(len) <=
            static_cast<uint64_t>(args->structureInputSize)) {
        ioucCopy(dst, static_cast<const uint8_t *>(args->structureInput) + offset, len);
        return kIOReturnSuccess;
    }
    return kIOReturnBadArgument;
}

static IOReturn ioucWriteOut(
    IOExternalMethodArguments *args,
    const void *src,
    uint32_t len) {
    if (!args) return kIOReturnBadArgument;
    if (args->structureOutputDescriptor != nullptr) {
        if (len > args->structureOutputDescriptorSize) {
            return kIOReturnMessageTooLarge;
        }
        if (len > 0u && src != nullptr) {
            IOMemoryDescriptor *md = args->structureOutputDescriptor;
            const IOReturn pr = md->prepare();
            if (pr != kIOReturnSuccess) return pr;
            const IOByteCount wrote = md->writeBytes(0u, src, len);
            (void)md->complete();
            if (wrote != len) return kIOReturnVMError;
        }
        args->structureOutputDescriptorSize = len;
        return kIOReturnSuccess;
    }
    if (args->structureOutput != nullptr) {
        if (len > args->structureOutputSize) {
            return kIOReturnMessageTooLarge;
        }
        if (len > 0u && src != nullptr) {
            ioucCopy(args->structureOutput, src, len);
        }
        args->structureOutputSize = len;
        return kIOReturnSuccess;
    }
    return (len == 0u) ? kIOReturnSuccess : kIOReturnBadArgument;
}

}  // namespace

// Forward declarations matching exact binary layout in Tb376fcUsbNcmIoKit.cpp
// (OSDefineMetaClassAndStructors live in libTb376fcUsbNetDbgP3S3C.a).
class IONetworkInterface : public IOService {
    OSDeclareDefaultStructors(IONetworkInterface)
};
class IOEthernetInterface : public IONetworkInterface {
    OSDeclareDefaultStructors(IOEthernetInterface)
};
class IONetworkController : public IOService {
    OSDeclareDefaultStructors(IONetworkController)
};
class IOEthernetController : public IONetworkController {
    OSDeclareDefaultStructors(IOEthernetController)
};

class IO80211Controller : public IOEthernetController {
    OSDeclareDefaultStructors(IO80211Controller)
};
OSDefineMetaClassAndStructors(IO80211Controller, IOEthernetController)

// 24A446 IO80211.framework UserClient (verified directly against IO80211.framework):
//   Selector 0: Apple80211 ioctl small (input 0x3c30 B = cmd + len + data[0x3c00] + req[40])
//   Selector 1: useIOUCWhenPossible -> 1 B bool (TRUE)
//   Selector 2: IOConnectCallAsyncMethod -> register event pipe async wakePort + callback
//   Selector 3: event pipe init -> allocates ringBuffer (memType 1) + ringState (memType 2)
//   Selector 4: event pipe halt -> unregisters client & releases async wakePort send right
//   Selector 5: useIOUCEventPipe -> 1 B bool (TRUE -> full 4080 B event delivery incl. 540 B M_ASSOC_DONE)
//   Selector 6: Apple80211 ioctl large (input 0x3c030 B = cmd + len + data[0x3c000] + req[40])
//   Selector 7: isDKSupported -> 1 B bool (FALSE)
class IO80211APIUserClient : public IOUserClient {
    OSDeclareDefaultStructors(IO80211APIUserClient)
public:
    virtual bool initWithTask(
        task_t owningTask,
        void *securityToken,
        UInt32 type,
        OSDictionary *properties) override;
    virtual bool start(IOService *provider) override;
    virtual IOReturn clientClose(void) override;
    virtual void free(void) override;
    virtual IOReturn clientMemoryForType(
        UInt32 type,
        IOOptionBits *options,
        IOMemoryDescriptor **memory) override;
    virtual IOReturn externalMethod(
        uint32_t selector,
        IOExternalMethodArguments *arguments,
        IOExternalMethodDispatch *dispatch = NULL,
        OSObject *target = NULL,
        void *reference = NULL) override;

    void teardownEventPipe(bool closing = false);
    bool pushEventLocked(
        uint64_t ts_sec,
        uint64_t ts_usec,
        uint32_t event_code,
        const uint8_t *payload,
        uint32_t payload_len);

private:
    IOBufferMemoryDescriptor *mEventRingBuf;
    IOBufferMemoryDescriptor *mEventRingState;
    OSAsyncReference64        mAsyncRef;
    uint32_t                  mAsyncRefCount;
    uint16_t                  mEventSeq;
    uint8_t                   mPipeInited;
    uint8_t                   mAsyncRegistered;
    uint8_t                   mClosing;
};
OSDefineMetaClassAndStructors(IO80211APIUserClient, IOUserClient)

bool IO80211APIUserClient::initWithTask(
    task_t owningTask,
    void *securityToken,
    UInt32 type,
    OSDictionary *properties) {
    if (!IOUserClient::initWithTask(owningTask, securityToken, type, properties)) {
        return false;
    }
    mEventRingBuf = nullptr;
    mEventRingState = nullptr;
    ioucZero(mAsyncRef, sizeof(mAsyncRef));
    mAsyncRefCount = 0u;
    mEventSeq = 0u;
    mPipeInited = 0u;
    mAsyncRegistered = 0u;
    mClosing = 0u;
    return true;
}

bool IO80211APIUserClient::start(IOService *provider) {
    if (!IOUserClient::start(provider)) {
        return false;
    }
    setProperty("NativeSandboxGrant", kOSBooleanTrue);
    return true;
}

void IO80211APIUserClient::teardownEventPipe(bool closing) {
    OSAsyncReference64 oldRef;
    ioucZero(oldRef, sizeof(oldRef));
    bool hadAsync = false;

    if (gEventPipeLock) {
        IOLockLock(gEventPipeLock);
        if (closing) {
            mClosing = 1u;
        }
        for (uint32_t i = 0u; i < kMaxEventPipeClients; ++i) {
            if (gEventPipeClients[i] == this) {
                gEventPipeClients[i] = nullptr;
            }
        }
        if (mAsyncRegistered) {
            for (uint32_t i = 0u; i < kOSAsyncRef64Count; ++i) {
                oldRef[i] = mAsyncRef[i];
            }
            hadAsync = true;
        }
        ioucZero(mAsyncRef, sizeof(mAsyncRef));
        mAsyncRefCount = 0u;
        mAsyncRegistered = 0u;
        mPipeInited = 0u;
        IOLockUnlock(gEventPipeLock);
    } else {
        if (closing) {
            mClosing = 1u;
        }
        mAsyncRegistered = 0u;
        mPipeInited = 0u;
    }

    if (hadAsync) {
        (void)IOUserClient::releaseAsyncReference64(oldRef);
    }
}

IOReturn IO80211APIUserClient::clientClose(void) {
    teardownEventPipe(true);
    terminate();
    return kIOReturnSuccess;
}

void IO80211APIUserClient::free(void) {
    teardownEventPipe(true);
    OSSafeReleaseNULL(mEventRingBuf);
    OSSafeReleaseNULL(mEventRingState);
    IOUserClient::free();
}

IOReturn IO80211APIUserClient::clientMemoryForType(
    UInt32 type,
    IOOptionBits *options,
    IOMemoryDescriptor **memory) {
    if (!options || !memory) return kIOReturnBadArgument;
    *options = 0u;
    *memory = nullptr;
    if (!gEventPipeLock) return kIOReturnNotReady;
    IOLockLock(gEventPipeLock);
    IOReturn ret = kIOReturnUnsupported;
    if (!mClosing && !isInactive()) {
        if (type == 1u && mEventRingBuf) {
            mEventRingBuf->retain();
            *memory = mEventRingBuf;
            ret = kIOReturnSuccess;
        } else if (type == 2u && mEventRingState) {
            mEventRingState->retain();
            *memory = mEventRingState;
            ret = kIOReturnSuccess;
        }
    }
    IOLockUnlock(gEventPipeLock);
    return ret;
}

bool IO80211APIUserClient::pushEventLocked(
    uint64_t ts_sec,
    uint64_t ts_usec,
    uint32_t event_code,
    const uint8_t *payload,
    uint32_t payload_len) {
    if (!mPipeInited || !mAsyncRegistered || !mEventRingBuf || !mEventRingState) {
        return false;
    }
    uint8_t *ringBuf = static_cast<uint8_t *>(mEventRingBuf->getBytesNoCopy());
    uint32_t *ringState = static_cast<uint32_t *>(mEventRingState->getBytesNoCopy());
    if (!ringBuf || !ringState) {
        return false;
    }
    const uint32_t rdOff = __atomic_load_n(&ringState[0], __ATOMIC_ACQUIRE);
    const uint32_t wrOff = ringState[1];
    uint32_t newWr = wrOff;
    const uint16_t seq = static_cast<uint16_t>(++mEventSeq);
    const int wrote = tb376fc_wifi_a11_event_ring_write(
        ringBuf, kEventRingBufBytes, rdOff, wrOff,
        seq, ts_sec, ts_usec, event_code, "en1",
        payload, payload_len, &newWr);
    if (wrote) {
        __asm__ volatile("dmb ishst" ::: "memory");
        __atomic_store_n(&ringState[1], newWr, __ATOMIC_RELEASE);
        __asm__ volatile("dmb ish" ::: "memory");
    }
    (void)IOUserClient::sendAsyncResult64WithOptions(
        mAsyncRef, kIOReturnSuccess, nullptr, 0u, kIOUserNotifyOptionCanDrop);
    return wrote != 0;
}

IOReturn IO80211APIUserClient::externalMethod(
    uint32_t selector,
    IOExternalMethodArguments *args,
    IOExternalMethodDispatch * /*dispatch*/,
    OSObject * /*target*/,
    void * /*reference*/) {
    if (!args) return kIOReturnBadArgument;

    /* Fast boolean feature queries verified in 24A446 IO80211.framework */
    if (selector == 1u || selector == 5u || selector == 7u) {
        uint8_t val = 0u;
        if (selector == 1u) {
            val = 1u; /* useIOUCWhenPossible = TRUE */
        } else if (selector == 5u) {
            val = (gEventPipeLock != nullptr) ? 1u : 0u; /* useIOUCEventPipe = TRUE */
        }
        return ioucWriteOut(args, &val, 1u);
    }

    if (selector == 3u) {
        /* Apple80211EventMonitoringInitIOUC: allocate shared ringBuffer (32KB) + ringState (4KB) */
        if (!gEventPipeLock) return kIOReturnNotReady;
        const IOOptionBits ringOpts =
            static_cast<IOOptionBits>(kIODirectionInOut) |
            static_cast<IOOptionBits>(kIOMemoryKernelUserShared);
        IOLockLock(gEventPipeLock);
        if (mClosing || isInactive()) {
            IOLockUnlock(gEventPipeLock);
            return kIOReturnNotReady;
        }
        IOBufferMemoryDescriptor *newBuf = nullptr;
        IOBufferMemoryDescriptor *newState = nullptr;
        if (!mEventRingBuf) {
            newBuf = IOBufferMemoryDescriptor::withOptions(
                ringOpts, kEventRingBufBytes, 4096u);
        }
        if (!mEventRingState) {
            newState = IOBufferMemoryDescriptor::withOptions(
                ringOpts, kEventRingStateBytes, 4096u);
        }
        IOBufferMemoryDescriptor *ringBuf = mEventRingBuf ? mEventRingBuf : newBuf;
        IOBufferMemoryDescriptor *ringState = mEventRingState ? mEventRingState : newState;
        if (!ringBuf || !ringState ||
            !ringBuf->getBytesNoCopy() || !ringState->getBytesNoCopy()) {
            IOLockUnlock(gEventPipeLock);
            OSSafeReleaseNULL(newBuf);
            OSSafeReleaseNULL(newState);
            return kIOReturnNoMemory;
        }
        ioucZero(ringBuf->getBytesNoCopy(), kEventRingBufBytes);
        ioucZero(ringState->getBytesNoCopy(), kEventRingStateBytes);
        if (newBuf) mEventRingBuf = newBuf;
        if (newState) mEventRingState = newState;
        mEventSeq = 0u;
        mPipeInited = 1u;
        IOLockUnlock(gEventPipeLock);
        if (__atomic_load_n(&gEvPipeLogBudget, __ATOMIC_RELAXED) > 0u) {
            __atomic_fetch_sub(&gEvPipeLogBudget, 1u, __ATOMIC_RELAXED);
            char pname[20];
            ioucZero(pname, sizeof(pname));
            proc_selfname(pname, static_cast<int>(sizeof(pname)));
            IOLog("[tb376fc-wifi-iouc] evpipe init(%s) ring=%uB\n", pname, kEventRingBufBytes);
        }
        return kIOReturnSuccess;
    }

    if (selector == 2u) {
        /* IOConnectCallAsyncMethod: retain wakePort send right & register for event broadcasts */
        if (!gEventPipeLock) return kIOReturnNotReady;
        if (args->asyncWakePort == MACH_PORT_NULL || !args->asyncReference || args->asyncReferenceCount < 1u) {
            return kIOReturnBadArgument;
        }
        mach_port_t retained = ipc_port_copy_send_mqueue(args->asyncWakePort);
        const uintptr_t rawPort = reinterpret_cast<uintptr_t>(retained);
        if (retained == MACH_PORT_NULL || rawPort == ~static_cast<uintptr_t>(0u)) {
            return kIOReturnIPCError;
        }

        OSAsyncReference64 newRef;
        ioucZero(newRef, sizeof(newRef));
        const uint32_t copyCnt = (args->asyncReferenceCount < kOSAsyncRef64Count)
            ? args->asyncReferenceCount
            : static_cast<uint32_t>(kOSAsyncRef64Count);
        for (uint32_t i = 0u; i < copyCnt; ++i) {
            newRef[i] = args->asyncReference[i];
        }
        /* Exact XNU IOUserClient.cpp:82 kIOUCAsync0Flags (kIOUCAsync64Flag | kIOUCAsyncErrorLoggedFlag) */
        newRef[0] = static_cast<io_user_reference_t>(rawPort) |
                    (args->asyncReference[0] & static_cast<io_user_reference_t>(3ull));

        OSAsyncReference64 oldRef;
        ioucZero(oldRef, sizeof(oldRef));
        bool hadOld = false;
        bool pipeReady = false;
        bool slotOk = false;
        uint32_t activeClients = 0u;

        IOLockLock(gEventPipeLock);
        if (!mClosing && !isInactive() && mPipeInited && mEventRingBuf && mEventRingState) {
            pipeReady = true;
            if (mAsyncRegistered) {
                for (uint32_t i = 0u; i < kOSAsyncRef64Count; ++i) {
                    oldRef[i] = mAsyncRef[i];
                }
                hadOld = true;
            }
            for (uint32_t i = 0u; i < kMaxEventPipeClients; ++i) {
                if (gEventPipeClients[i] == this) {
                    slotOk = true;
                    break;
                }
            }
            if (!slotOk) {
                for (uint32_t i = 0u; i < kMaxEventPipeClients; ++i) {
                    if (gEventPipeClients[i] == nullptr) {
                        gEventPipeClients[i] = this;
                        slotOk = true;
                        break;
                    }
                }
            }
            if (slotOk) {
                for (uint32_t i = 0u; i < kOSAsyncRef64Count; ++i) {
                    mAsyncRef[i] = newRef[i];
                }
                mAsyncRefCount = copyCnt;
                mAsyncRegistered = 1u;
                for (uint32_t i = 0u; i < kMaxEventPipeClients; ++i) {
                    if (gEventPipeClients[i] != nullptr) ++activeClients;
                }
            }
        }
        IOLockUnlock(gEventPipeLock);

        if (hadOld) {
            (void)IOUserClient::releaseAsyncReference64(oldRef);
        }
        if (!pipeReady) {
            (void)IOUserClient::releaseAsyncReference64(newRef);
            return kIOReturnNotReady;
        }
        if (!slotOk) {
            (void)IOUserClient::releaseAsyncReference64(newRef);
            return kIOReturnNoResources;
        }
        if (__atomic_load_n(&gEvPipeLogBudget, __ATOMIC_RELAXED) > 0u) {
            __atomic_fetch_sub(&gEvPipeLogBudget, 1u, __ATOMIC_RELAXED);
            char pname[20];
            ioucZero(pname, sizeof(pname));
            proc_selfname(pname, static_cast<int>(sizeof(pname)));
            IOLog("[tb376fc-wifi-iouc] evpipe async(%s) active=%u\n", pname, activeClients);
        }
        return kIOReturnSuccess;
    }

    if (selector == 4u) {
        teardownEventPipe();
        return kIOReturnSuccess;
    }

    if (selector != 0u && selector != 6u) {
        const uint32_t rem = __atomic_load_n(&gIocDiagBudget, __ATOMIC_RELAXED);
        if (rem > 0u) {
            __atomic_fetch_sub(&gIocDiagBudget, 1u, __ATOMIC_RELAXED);
            IOLog("[tb376fc-wifi-iouc] unsupported sel=%u in=%u out=%u\n",
                  selector, ioucInputTotalBytes(args), ioucOutputCapacity(args));
        }
        return kIOReturnUnsupported;
    }

    const uint32_t req_off = (selector == 6u) ? kIoucLargeReqOff : kIoucSmallReqOff;
    const uint32_t min_in = (selector == 6u) ? kIoucLargeStructBytes : kIoucSmallStructBytes;
    const uint32_t total_in = ioucInputTotalBytes(args);
    if (total_in < min_in) {
        IOLog("[tb376fc-wifi-iouc] short sel=%u in=%u need=%u\n", selector, total_in, min_in);
        return kIOReturnBadArgument;
    }

    /* Read 8-byte prefix (ioctl_cmd, inline_len) and 40-byte trailing struct apple80211req */
    uint8_t hdr8[8];
    uint8_t req40[40];
    ioucZero(hdr8, sizeof(hdr8));
    ioucZero(req40, sizeof(req40));
    IOReturn rr = ioucReadIn(args, 0u, hdr8, sizeof(hdr8));
    if (rr != kIOReturnSuccess) return rr;
    rr = ioucReadIn(args, req_off, req40, sizeof(req40));
    if (rr != kIOReturnSuccess) return rr;

    const uint32_t ioctl_cmd = ioucRdLe32(hdr8 + 0u);
    const uint32_t inline_len = ioucRdLe32(hdr8 + 4u);
    const int32_t req_type = static_cast<int32_t>(ioucRdLe32(req40 + 16u));
    int32_t req_val = static_cast<int32_t>(ioucRdLe32(req40 + 20u));
    const uint32_t hdr_req_len = ioucRdLe32(req40 + 24u);

    const bool is_get = (ioctl_cmd == static_cast<uint32_t>(TB376FC_SIOCGA80211));
    const bool is_set = (ioctl_cmd == static_cast<uint32_t>(TB376FC_SIOCSA80211));
    if (!is_get && !is_set) {
        IOLog("[tb376fc-wifi-iouc] bad cmd=0x%x sel=%u ioc=%d\n", ioctl_cmd, selector, req_type);
        return kIOReturnBadArgument;
    }

    if (!gIoucLock || !gIoucScratch) {
        return kIOReturnNotReady;
    }

    const uint32_t out_cap = ioucOutputCapacity(args);

    IOLockLock(gIoucLock);
    uint8_t *kbuf = gIoucScratch;
    uint32_t cap = 0u;
    uint32_t eff_len = 0u;

    if (is_set) {
        /* 24A446 RawSet stores payload length at +0x0004 (inline_len) with req_len often 0 */
        eff_len = (hdr_req_len != 0u) ? hdr_req_len : inline_len;
        if (eff_len > 0u && eff_len <= kIoucBufCap) {
            cap = eff_len;
            rr = ioucReadIn(args, 8u, kbuf, eff_len);
            if (rr != kIOReturnSuccess) {
                IOLockUnlock(gIoucLock);
                return rr;
            }
        } else if (eff_len > kIoucBufCap) {
            /* Oversized advisory SET payloads (e.g., SET_PROPERTY plist) accepted without copy */
            kbuf = nullptr;
            cap = 0u;
        } else {
            kbuf = nullptr;
            cap = 0u;
        }
    } else {
        /* GET: out_cap holds caller output buffer capacity (or 4 for scalar req_val) */
        cap = (out_cap <= kIoucBufCap) ? out_cap : kIoucBufCap;
        if (cap > 0u) {
            ioucZero(kbuf, cap);
        }
        /* Copy inline input parameters if supplied (e.g. IOC_11 SCAN_RESULT 64B UUID @ +2188) */
        if (inline_len > 0u && inline_len <= cap) {
            rr = ioucReadIn(args, 8u, kbuf, inline_len);
            if (rr != kIOReturnSuccess) {
                IOLockUnlock(gIoucLock);
                return rr;
            }
            eff_len = inline_len;
        } else {
            eff_len = cap;
        }
    }

    uint32_t is_scalar = 0u;
    const int rc = tb376fc_wifi_iouc_ioctl(
        is_set ? 1 : 0, req_type, &req_val, kbuf, &eff_len, cap, &is_scalar);

    IOReturn ret = static_cast<IOReturn>(rc);
    if (rc == 0) {
        if (is_get) {
            if (is_scalar != 0u && out_cap >= 4u) {
                uint8_t v4[4];
                ioucWrLe32(v4, static_cast<uint32_t>(req_val));
                ret = ioucWriteOut(args, v4, 4u);
            } else if (out_cap > 0u) {
                const uint32_t copy_n = (eff_len <= cap) ? eff_len : cap;
                ret = ioucWriteOut(args, (copy_n > 0u) ? kbuf : nullptr, copy_n);
            }
        } else if (out_cap > 0u) {
            /* In-out SET (IOC 94/153/293): report 0 or unchanged output size cleanly */
            ret = ioucWriteOut(args, nullptr, 0u);
        }
    }
    IOLockUnlock(gIoucLock);

    const bool first_seen = ioucMarkFirstSeen(is_set, req_type);
    const uint32_t ioc_cnt = ioucBumpCount(is_set, req_type);
    const bool repeat_or_err = ioucShouldLogRepeat(ioc_cnt, rc, is_set, req_type);
    static volatile uint32_t gScanResTraceCnt = 0u;
    bool scan_res_trace = false;
    if (!is_set && req_type == TB376FC_A11_IOC_SCAN_RESULT) {
        if (rc == 0) {
            const uint32_t seq = __atomic_add_fetch(&gScanResTraceCnt, 1u, __ATOMIC_RELAXED);
            if (seq <= 3u) scan_res_trace = true;
        } else if (rc == TB376FC_A11_ERR_EIO) {
            static volatile uint32_t gScanResEioTraceCnt = 0u;
            if (__atomic_add_fetch(&gScanResEioTraceCnt, 1u, __ATOMIC_RELAXED) <= 2u) {
                scan_res_trace = true;
            }
        }
    }
    const bool crit_trace =
        (req_type == TB376FC_A11_IOC_ASSOCIATE ||
         req_type == TB376FC_A11_IOC_DISASSOCIATE ||
         req_type == TB376FC_A11_IOC_DEAUTH ||
         req_type == TB376FC_A11_IOC_ASSOCIATE_RESULT ||
         req_type == TB376FC_A11_IOC_CONNECTION_ID ||
         (is_set && req_type == TB376FC_A11_IOC_POWER) ||
         ((req_type == TB376FC_A11_IOC_SCAN_REQ ||
           req_type == TB376FC_A11_IOC_SCAN_REQ_MULTIPLE) && rc != 0));

    bool do_log = false;
    if (crit_trace) {
        if (__atomic_load_n(&gIocDiagCritBudget, __ATOMIC_RELAXED) > 0u) {
            __atomic_fetch_sub(&gIocDiagCritBudget, 1u, __ATOMIC_RELAXED);
            do_log = true;
        }
    } else if (first_seen || repeat_or_err || scan_res_trace) {
        if (__atomic_load_n(&gIocDiagBudget, __ATOMIC_RELAXED) > 0u) {
            __atomic_fetch_sub(&gIocDiagBudget, 1u, __ATOMIC_RELAXED);
            do_log = true;
        }
    }
    if (do_log) {
        char pname[20];
        ioucZero(pname, sizeof(pname));
        proc_selfname(pname, static_cast<int>(sizeof(pname)));
        IOLog("[tb376fc-wifi-a11] ioc-diag %s(%s) ioc=%d len=%u val=%d rc=%d cnt=%u\n",
              is_set ? "SET" : "GET", pname, req_type, eff_len, req_val, rc, ioc_cnt);
    }
    return ret;
}

class IO80211Interface : public IOEthernetInterface {
    OSDeclareDefaultStructors(IO80211Interface)
public:
    virtual IOReturn newUserClient(
        task_t owningTask,
        void *securityID,
        UInt32 type,
        OSDictionary *properties,
        IOUserClient **handler) override;
    virtual IOReturn newUserClient(
        task_t owningTask,
        void *securityID,
        UInt32 type,
        IOUserClient **handler) override;
};
OSDefineMetaClassAndStructors(IO80211Interface, IOEthernetInterface)

IOReturn IO80211Interface::newUserClient(
    task_t owningTask,
    void *securityID,
    UInt32 type,
    OSDictionary *properties,
    IOUserClient **handler) {
    if (!handler) return kIOReturnBadArgument;
    *handler = nullptr;

    IO80211APIUserClient *client = OSTypeAlloc(IO80211APIUserClient);
    if (!client) return kIOReturnNoMemory;

    if (!client->initWithTask(owningTask, securityID, type, properties)) {
        client->release();
        return kIOReturnBadArgument;
    }
    if (!client->attach(this)) {
        client->release();
        return kIOReturnUnsupported;
    }
    if (!client->start(this)) {
        client->detach(this);
        client->release();
        return kIOReturnUnsupported;
    }

    const uint32_t seq = __atomic_add_fetch(&gIoucOpenCount, 1u, __ATOMIC_RELAXED);
    if (seq <= 12u) {
        char pname[32];
        ioucZero(pname, sizeof(pname));
        proc_selfname(pname, static_cast<int>(sizeof(pname)));
        IOLog("[tb376fc-wifi-iouc] open #%u pid=%d(%s) type=%u -> OK\n",
              seq, proc_selfpid(), pname, static_cast<unsigned>(type));
    }
    *handler = client;
    return kIOReturnSuccess;
}

IOReturn IO80211Interface::newUserClient(
    task_t owningTask,
    void *securityID,
    UInt32 type,
    IOUserClient **handler) {
    return newUserClient(owningTask, securityID, type, nullptr, handler);
}

namespace {

static uint32_t gWifiIoKitPublished = 0u;
static IO80211Controller *gWifiCtrl = nullptr;
static IO80211Interface *gWifiIface = nullptr;

static const OSMetaClass *findMeta(const char *name) {
    const OSSymbol *sym = OSSymbol::withCString(name);
    if (!sym) return nullptr;
    const OSMetaClass *m = OSMetaClass::getMetaClassWithName(sym);
    sym->release();
    return m;
}

static bool ensureMetaLoaded(const char *probeName, void (*initFn)(void)) {
    if (findMeta(probeName) != nullptr) {
        return true;
    }
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        IOLog("[tb376fc-wifi-iokit] ERROR: preModLoad failed for %s\n", probeName);
        return false;
    }
    if (OSMetaClass::checkModLoad(handle)) {
        initFn();
    }
    const bool good = OSMetaClass::checkModLoad(handle);
    const OSReturn prc = OSMetaClass::postModLoad(handle);
    if (!good || prc != kOSReturnSuccess || findMeta(probeName) == nullptr) {
        IOLog("[tb376fc-wifi-iokit] ERROR: postModLoad(%s) good=%d rc=0x%x\n",
              probeName, good ? 1 : 0, static_cast<unsigned>(prc));
        return false;
    }
    return true;
}

static bool publishDtWlanNode(const uint8_t mac[6]) {
    // 1. Publish /chosen/mac-address-wifi0 (MobileGestalt wifi capability in vmm-present)
    if (IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane)) {
        (void)chosen->setProperty("mac-address-wifi0", const_cast<uint8_t *>(mac), 6u);
        chosen->release();
    }

    // 2. Publish /arm-io/wlan in gIODTPlane (launchd _LimitLoadToDeviceTree: ['wlan'] for com.apple.wifid)
    if (IORegistryEntry *existing = IORegistryEntry::fromPath("/arm-io/wlan", gIODTPlane)) {
        existing->release();
        return true;
    }
    IORegistryEntry *armIo = IORegistryEntry::fromPath("/arm-io", gIODTPlane);
    if (!armIo) {
        armIo = IORegistryEntry::fromPath("/", gIODTPlane);
    }
    if (!armIo) {
        return false;
    }
    bool ok = false;
    IOService *dtWlan = OSTypeAlloc(IOService);
    if (dtWlan && dtWlan->init()) {
        dtWlan->setName("wlan");
        dtWlan->setProperty("name", const_cast<char *>("wlan"), 5u);
        dtWlan->setProperty("compatible", const_cast<char *>("qcom,wcn7750"), 13u);
        dtWlan->setProperty("device_type", const_cast<char *>("wlan"), 5u);
        dtWlan->setProperty("local-mac-address", const_cast<uint8_t *>(mac), 6u);
        if (dtWlan->attachToParent(armIo, gIODTPlane)) {
            ok = true;
        }
    }
    OSSafeReleaseNULL(dtWlan);
    armIo->release();
    return ok;
}

}  // namespace

extern "C" int tb376fc_wifi_iokit_publish(const uint8_t mac[6]) {
    if (!mac) return -1;
    if (__atomic_exchange_n(&gWifiIoKitPublished, 1u, __ATOMIC_ACQ_REL) != 0u) {
        return 0;
    }

    gIoucLock = IOLockAlloc();
    gEventPipeLock = IOLockAlloc();
    gIoucScratch = static_cast<uint8_t *>(IOMallocData(kIoucBufCap));
    if (!gIoucLock || !gEventPipeLock || !gIoucScratch) {
        IOLog("[tb376fc-wifi-iokit] ERROR: failed to allocate IOUC scratch/locks\n");
    }

    const bool dtOk = publishDtWlanNode(mac);

    // Ensure IOEthernetController/IOEthernetInterface base metaclasses exist BEFORE IO80211*
    if (!ensureMetaLoaded("IOEthernetInterface", tb376fc_ncm_iokit_static_init)) {
        return -2;
    }
    if (!ensureMetaLoaded("IO80211Interface", tb376fc_wifi_iokit_static_init)) {
        return -3;
    }

    IOService *res = IOService::getResourceService();
    if (!res) {
        IOLog("[tb376fc-wifi-iokit] ERROR: getResourceService() NULL\n");
        return -4;
    }

    bool ctrlOk = false;
    bool ifaceOk = false;
    IO80211Controller *ctrl = OSTypeAlloc(IO80211Controller);
    if (ctrl && ctrl->init()) {
        ctrl->setName("Tb376fcWcn7750Controller");
        ctrl->setProperty("IOMACAddress", const_cast<uint8_t *>(mac), 6u);
        ctrl->setProperty("IOBuiltin", kOSBooleanTrue);
        ctrl->setProperty("IOActive", kOSBooleanTrue);
        ctrl->setProperty("IOLinkStatus", static_cast<uint64_t>(1u), 32u);
        ctrl->setProperty("IOLinkSpeed", static_cast<uint64_t>(0ull), 64u);
        ctrl->setProperty("IOModel", "Qualcomm WCN7750 Orne Wi-Fi");
        ctrl->setProperty("IOVendor", "Lenovo TB376FC");
        ctrl->setProperty("compatible", "qcom,wcn7750");
        ctrl->setProperty("WiFiHardwareHealthy", kOSBooleanTrue);
        if (ctrl->attach(res)) {
            ctrl->registerService();
            ctrlOk = true;
            ctrl->retain();
            gWifiCtrl = ctrl;

            IO80211Interface *iface = OSTypeAlloc(IO80211Interface);
            if (iface && iface->init()) {
                iface->setName("en1");
                iface->setProperty("BSD Name", "en1");
                iface->setProperty("IOInterfaceName", "en1");
                iface->setProperty("IOInterfaceNamePrefix", "en");
                iface->setProperty("IOInterfaceUnit", static_cast<uint64_t>(1u), 32u);
                iface->setProperty("IOInterfaceType", static_cast<uint64_t>(6u), 32u);
                iface->setProperty("IOInterfaceFlags", static_cast<uint64_t>(0x8863u), 32u);
                iface->setProperty("IOInterfaceExtraFlags", static_cast<uint64_t>(0u), 32u);
                iface->setProperty("IOInterfaceState", static_cast<uint64_t>(3u), 32u);
                iface->setProperty("IOMaxTransferUnit", static_cast<uint64_t>(1500u), 32u);
                iface->setProperty("IOMACAddress", const_cast<uint8_t *>(mac), 6u);
                iface->setProperty("IO80211HardwareMACAddress", const_cast<uint8_t *>(mac), 6u);
                iface->setProperty("IOPrimaryInterface", kOSBooleanTrue);
                iface->setProperty("IOBuiltin", kOSBooleanTrue);
                iface->setProperty("IOActive", kOSBooleanTrue);
                iface->setProperty("WiFiHardwareHealthy", kOSBooleanTrue);
                iface->setProperty("IOLinkStatus", static_cast<uint64_t>(1u), 32u);
                iface->setProperty("IOLinkSpeed", static_cast<uint64_t>(0ull), 64u);
                iface->setProperty("IORequiredSpace", static_cast<uint64_t>(0u), 32u);
                iface->setProperty("IO80211InterfaceIPConfigurationBusy", kOSBooleanFalse);
                iface->setProperty("IOUserClientClass", "IO80211APIUserClient");
                // Allow sandboxed Apple Wi-Fi/Settings/CoreWiFi daemons to open IO80211APIUserClient
                // through our live kernel's native_sandbox_grant() check in IOUserClient.cpp:4438.
                iface->setProperty(
                    "NativeSandboxGrantProcess",
                    "wifid,wifip2pd,Preferences,Settings,airportd,configd,bluetoothd,locationd,"
                    "sharingd,SpringBoard,WirelessCoexMana,CommCenter,networkd,neagent,"
                    "symptomsd,wifianalyticsd,WiFiCloudAssetsX,wifivelocityd,rapportd,"
                    "mDNSResponder,nsurlsessiond,WirelessProximit,CaptiveNetworkSu,"
                    "ControlCenter,MobileWiFi,networkservicepr,eapolclient,IPConfiguration,"
                    "IPConfigurationH,nesessionmanager,UserEventAgent");
                // Verified against 24A446 wifid (0x1002ae840 / 0x100183824):
                // IOPropertyMatch { IO80211InterfaceRole: "Infrastructure" } + IOInterfaceName = "en1"
                iface->setProperty("IO80211InterfaceRole", "Infrastructure");
                if (iface->attach(ctrl)) {
                    iface->registerService();
                    ifaceOk = true;
                    iface->retain();
                    gWifiIface = iface;
                }
            }
            OSSafeReleaseNULL(iface);
        }
    }
    OSSafeReleaseNULL(ctrl);

    IOLog("[tb376fc-wifi-iokit] published dt_wlan=%u ctrl=%u IO80211Interface(en1+IOUC)=%u mac=%02x:%02x:%02x:%02x:%02x:%02x\n",
          dtOk ? 1u : 0u, ctrlOk ? 1u : 0u, ifaceOk ? 1u : 0u,
          mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    return (dtOk && ctrlOk && ifaceOk) ? 0 : -5;
}

extern "C" void tb376fc_wifi_iokit_update_mac(const uint8_t mac[6]) {
    if (!mac) return;
    if (IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane)) {
        (void)chosen->setProperty("mac-address-wifi0", const_cast<uint8_t *>(mac), 6u);
        chosen->release();
    }
    if (gWifiCtrl) {
        (void)gWifiCtrl->setProperty("IOMACAddress", const_cast<uint8_t *>(mac), 6u);
    }
    if (gWifiIface) {
        (void)gWifiIface->setProperty("IOMACAddress", const_cast<uint8_t *>(mac), 6u);
        (void)gWifiIface->setProperty("IO80211HardwareMACAddress", const_cast<uint8_t *>(mac), 6u);
    }
}

extern "C" void tb376fc_wifi_iokit_update_state(uint32_t power_on, uint32_t associated) {
    const uint64_t link_st = associated ? 3ull : (power_on ? 1ull : 0ull);
    const uint64_t speed = associated ? 144000000ull : 0ull;
    if (gWifiCtrl) {
        (void)gWifiCtrl->setProperty("IOActive", power_on ? kOSBooleanTrue : kOSBooleanFalse);
        (void)gWifiCtrl->setProperty("IOLinkStatus", link_st, 32u);
        (void)gWifiCtrl->setProperty("IOLinkSpeed", speed, 64u);
    }
    if (gWifiIface) {
        (void)gWifiIface->setProperty("IOActive", power_on ? kOSBooleanTrue : kOSBooleanFalse);
        (void)gWifiIface->setProperty("IOLinkStatus", link_st, 32u);
        (void)gWifiIface->setProperty("IOLinkSpeed", speed, 64u);
    }
}

extern "C" uint32_t tb376fc_wifi_iouc_broadcast_event(
    uint32_t event_code,
    const void *payload,
    uint32_t payload_len) {
    if (!gEventPipeLock) return 0u;
    if (payload_len > TB376FC_A11_EVRING_MAX_PAYLOAD) {
        payload_len = TB376FC_A11_EVRING_MAX_PAYLOAD;
    }
    uint64_t abstime = 0ull, nsec = 0ull;
    clock_get_uptime(&abstime);
    absolutetime_to_nanoseconds(abstime, &nsec);
    const uint64_t ts_sec = nsec / 1000000000ull;
    const uint64_t ts_usec = (nsec % 1000000000ull) / 1000ull;

    uint32_t delivered = 0u;
    const uint8_t *pbytes = static_cast<const uint8_t *>(payload);
    IOLockLock(gEventPipeLock);
    for (uint32_t i = 0u; i < kMaxEventPipeClients; ++i) {
        IO80211APIUserClient *c = gEventPipeClients[i];
        if (!c) continue;
        if (c->pushEventLocked(ts_sec, ts_usec, event_code, pbytes, payload_len)) {
            ++delivered;
        }
    }
    IOLockUnlock(gEventPipeLock);

    const bool key_ev = (event_code == TB376FC_A11_M_ASSOC_DONE ||
                         event_code == TB376FC_A11_M_POWER_CHANGED ||
                         event_code == TB376FC_A11_M_SCAN_DONE);
    const uint32_t panel_on = (&tb376fc_display_panel_powered != nullptr)
        ? ((__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0u) ? 1u : 0u)
        : 1u;
    const uint32_t s2_state = (&tb376fc_s2idle_current_state != nullptr)
        ? __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE)
        : 0u;
    const bool is_asleep = tb376fc_wifi_ps_is_asleep(panel_on, s2_state);
    if (tb376fc_wifi_ps_should_log_evpipe_tx(event_code, delivered, key_ev, is_asleep) &&
        __atomic_load_n(&gEvPipeLogBudget, __ATOMIC_RELAXED) > 0u) {
        __atomic_fetch_sub(&gEvPipeLogBudget, 1u, __ATOMIC_RELAXED);
        IOLog("[tb376fc-wifi-iouc] evpipe tx ev=%u len=%u clients=%u\n",
              event_code, payload_len, delivered);
    }
    return delivered;
}
