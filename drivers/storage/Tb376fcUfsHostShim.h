// SPDX-License-Identifier: BSD-2-Clause-Patent
// Minimal host-test IOKit/XNU shim for Tb376fcUfsStorage.cpp (ASan + UBSan).
#ifndef TB376FC_UFS_HOST_SHIM_H
#define TB376FC_UFS_HOST_SHIM_H

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <openssl/sha.h>

typedef SHA512_CTX SHA384_CTX;

typedef int IOReturn;
typedef uint64_t UInt64;
typedef uint32_t UInt32;
typedef uint32_t IOOptionBits;
typedef uint64_t IOPhysicalAddress;
typedef uint64_t IOPhysicalLength;
typedef uint64_t IOByteCount;
typedef uint64_t addr64_t;
typedef uint64_t mach_vm_size_t;

enum {
    kIOReturnSuccess = 0,
    kIOReturnError = -1,
    kIOReturnNoMemory = -2,
    kIOReturnBadArgument = -3,
    kIOReturnNotWritable = -4,
    kIOReturnUnsupported = -5,
    kIOReturnNotReady = -6,
    kIOReturnIOError = -7,
    kIOReturnTimeout = -8,
    kIOReturnNotPrivileged = -9
};

enum {
    kIODirectionIn = 1,
    kIODirectionOut = 2,
    kIODirectionInOut = 3
};

struct IOStorageAttributes {};

typedef void (*IOStorageCompletionAction)(void *target, void *parameter, IOReturn status, UInt64 actualByteCount);

struct IOStorageCompletion {
    void *target = nullptr;
    IOStorageCompletionAction action = nullptr;
    void *parameter = nullptr;
};

struct IOLock {
    std::mutex mtx;
};

static inline IOLock *IOLockAlloc() { return new IOLock(); }
static inline void IOLockFree(IOLock *l) { delete l; }
static inline void IOLockLock(IOLock *l) { if (l) l->mtx.lock(); }
static inline void IOLockUnlock(IOLock *l) { if (l) l->mtx.unlock(); }

class OSObject {
    int refs = 1;
public:
    virtual ~OSObject() = default;
    void retain() { ++refs; }
    void release() {
        if (--refs <= 0) {
            free();
        }
    }
    virtual void free() { delete this; }
};

class IODeviceMemory : public OSObject {};
class IOMemoryMap : public OSObject {};

class IOMemoryDescriptor : public OSObject {
    uint8_t *buf_ = nullptr;
    size_t len_ = 0;
    uint32_t dir_ = kIODirectionIn;
public:
    IOMemoryDescriptor(uint8_t *buf, size_t len, uint32_t dir)
        : buf_(buf), len_(len), dir_(dir) {}
    UInt64 getLength() const { return len_; }
    uint32_t getDirection() const { return dir_; }
    IOByteCount writeBytes(IOByteCount offset, const void *bytes, IOByteCount length) {
        if (!buf_ || offset > len_ || length > len_ - offset) {
            return 0;
        }
        std::memcpy(buf_ + offset, bytes, static_cast<size_t>(length));
        return length;
    }
    IOByteCount readBytes(IOByteCount offset, void *bytes, IOByteCount length) {
        if (!buf_ || offset > len_ || length > len_ - offset) {
            return 0;
        }
        std::memcpy(bytes, buf_ + offset, static_cast<size_t>(length));
        return length;
    }
};

class IOService : public OSObject {
    IOService *provider_ = nullptr;
    bool registered_ = false;
public:
    virtual bool init(void *) { return true; }
    virtual bool attach(IOService *provider) { provider_ = provider; return true; }
    virtual void detach(IOService *) { provider_ = nullptr; }
    virtual bool start(IOService *) { return true; }
    virtual void stop(IOService *) {}
    void registerService() { registered_ = true; }
    bool isRegistered() const { return registered_; }
    IOService *getProvider() const { return provider_; }
};

class IOBlockStorageDevice : public IOService {
public:
    virtual IOReturn doEjectMedia() = 0;
    virtual IOReturn doFormatMedia(UInt64 byteCapacity) = 0;
    virtual UInt32 doGetFormatCapacities(UInt64 *capacities, UInt32 capacitiesMaxCount) const = 0;
    virtual char *getVendorString() = 0;
    virtual char *getProductString() = 0;
    virtual char *getRevisionString() = 0;
    virtual char *getAdditionalDeviceInfoString() = 0;
    virtual IOReturn reportBlockSize(UInt64 *blockSize) = 0;
    virtual IOReturn reportEjectability(bool *isEjectable) = 0;
    virtual IOReturn reportMaxValidBlock(UInt64 *maxBlock) = 0;
    virtual IOReturn reportMediaState(bool *mediaPresent, bool *changedState) = 0;
    virtual IOReturn reportRemovability(bool *isRemovable) = 0;
    virtual IOReturn reportWriteProtection(bool *isWriteProtected) = 0;
    virtual IOReturn doSynchronizeCache() { return kIOReturnSuccess; }
    virtual IOReturn doSynchronize(UInt64, UInt64, IOOptionBits) { return doSynchronizeCache(); }
    virtual IOReturn getWriteCacheState(bool *enabled) { if (enabled) *enabled = false; return kIOReturnSuccess; }
    virtual IOReturn setWriteCacheState(bool) { return kIOReturnUnsupported; }
    virtual IOReturn doAsyncReadWrite(IOMemoryDescriptor *buffer, UInt64 block, UInt64 nblks,
                                      IOStorageAttributes *attributes, IOStorageCompletion *completion) = 0;
};

#define OSDeclareDefaultStructors(cls) \
public: \
    cls() = default; \
    ~cls() override = default;

#define OSDefineMetaClassAndStructors(cls, super)

#define OSDynamicCast(cls, obj) dynamic_cast<cls *>(obj)

#endif  // TB376FC_UFS_HOST_SHIM_H
