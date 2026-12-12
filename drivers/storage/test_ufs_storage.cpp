// SPDX-License-Identifier: BSD-2-Clause-Patent
// UFS 4.0 Fast Read-Path & Multi-Slot / Sync-Coalesce Host Suite (ASan + UBSan, -Wall -Wextra -Werror).
#define TB376FC_UFS_HOST_TEST 1
#define TB376FC_MULTI_SLOT_HOST_SHIM 1

// Atomic-refcount + condition-variable + fault-injectable host shim for multi-slot & barrier tests.
#define TB376FC_UFS_HOST_SHIM_H
#include <atomic>
#include <cassert>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <openssl/evp.h>
#include <openssl/pem.h>
#include <openssl/rsa.h>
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
    std::map<void *, std::condition_variable> cvs;
};
static inline IOLock *IOLockAlloc() { return new IOLock(); }
static inline void IOLockFree(IOLock *l) { delete l; }
static inline void IOLockLock(IOLock *l) { if (l) l->mtx.lock(); }
static inline void IOLockUnlock(IOLock *l) { if (l) l->mtx.unlock(); }

static inline void hostIOLockSleep(IOLock *l, void *event) {
    if (!l) return;
    std::unique_lock<std::mutex> lk(l->mtx, std::adopt_lock);
    auto &cv = l->cvs[event];
    cv.wait(lk);
    lk.release();
}

static inline void hostIOLockSleepDeadlineUs(IOLock *l, void *event, uint32_t usec) {
    if (!l) return;
    std::unique_lock<std::mutex> lk(l->mtx, std::adopt_lock);
    auto &cv = l->cvs[event];
    cv.wait_for(lk, std::chrono::microseconds(usec));
    lk.release();
}

static inline void hostIOLockWakeupAll(IOLock *l, void *event) {
    if (!l) return;
    auto it = l->cvs.find(event);
    if (it != l->cvs.end()) {
        it->second.notify_all();
    }
}

static inline uint64_t hostNowUs() {
    using namespace std::chrono;
    return static_cast<uint64_t>(duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count());
}

static std::atomic<uint32_t> gHostDcacheLineBytes{64u};
static inline uint32_t hostDcacheLineBytes() {
    return gHostDcacheLineBytes.load(std::memory_order_relaxed);
}

class OSObject {
    std::atomic<int> refs{1};
public:
    virtual ~OSObject() = default;
    void retain() { refs.fetch_add(1, std::memory_order_relaxed); }
    void release() {
        if (refs.fetch_sub(1, std::memory_order_acq_rel) <= 1) {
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
    int failWriteAfterCalls_ = -1;
    int writeCalls_ = 0;
    bool failReadShort_ = false;
public:
    IOMemoryDescriptor(uint8_t *buf, size_t len, uint32_t dir, int failWriteAfterCalls = -1, bool failReadShort = false)
        : buf_(buf), len_(len), dir_(dir), failWriteAfterCalls_(failWriteAfterCalls), failReadShort_(failReadShort) {}
    UInt64 getLength() const { return len_; }
    uint32_t getDirection() const { return dir_; }
    IOByteCount writeBytes(IOByteCount offset, const void *bytes, IOByteCount length) {
        if (failWriteAfterCalls_ >= 0 && writeCalls_ >= failWriteAfterCalls_) {
            return 0;
        }
        writeCalls_++;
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
        if (failReadShort_ && length > 64u) {
            std::memcpy(bytes, buf_ + offset, 64u);
            return 64u;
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

#include "Tb376fcUfsStorage.cpp"

namespace {

std::atomic<uint32_t> gAsserts{0U};
#define CHECK(expr) do { assert(expr); gAsserts.fetch_add(1u, std::memory_order_relaxed); } while (0)

EVP_PKEY *gPrivKey = nullptr;
std::vector<uint8_t> gTrustedKey;

std::atomic<uint32_t> gSha256Active{0u};
std::atomic<uint32_t> gSha256PeakConcurrent{0u};
std::atomic<uint32_t> gSha256InjectDelayUs{0u};

int hostSha256(const void *data, size_t len, uint8_t out[32]) {
    const uint32_t cur = gSha256Active.fetch_add(1u, std::memory_order_acq_rel) + 1u;
    uint32_t prev = gSha256PeakConcurrent.load(std::memory_order_relaxed);
    while (cur > prev && !gSha256PeakConcurrent.compare_exchange_weak(prev, cur, std::memory_order_relaxed)) {}
    const uint32_t delayUs = gSha256InjectDelayUs.load(std::memory_order_relaxed);
    if (delayUs > 0u) {
        std::this_thread::sleep_for(std::chrono::microseconds(delayUs));
    }
    SHA256(static_cast<const uint8_t *>(data), len, out);
    gSha256Active.fetch_sub(1u, std::memory_order_acq_rel);
    return 1;
}

int hostRsaVerify(const uint8_t key[VR_KEY_BYTES], const uint8_t digest[32], const uint8_t sig[VR_SIGNATURE_BYTES]) {
    if (!tb376fcTrustedKeySanity(key)) return 0;
    BIGNUM *n = BN_bin2bn(key + 8, 384, nullptr);
    BIGNUM *e = BN_bin2bn(key + 392, 3, nullptr);
    RSA *rsa = RSA_new();
    RSA_set0_key(rsa, n, e, nullptr);
    const int ok = RSA_verify(NID_sha256, digest, 32, sig, VR_SIGNATURE_BYTES, rsa);
    RSA_free(rsa);
    return (ok == 1) ? 1 : 0;
}

const struct vr_crypto kHostCrypto = {
    .sha256 = hostSha256,
    .rsa3072_sha256 = hostRsaVerify,
};

void initCryptoKey() {
    if (gPrivKey) return;
    EVP_PKEY_CTX *pctx = EVP_PKEY_CTX_new_id(EVP_PKEY_RSA, nullptr);
    CHECK(pctx != nullptr);
    CHECK(EVP_PKEY_keygen_init(pctx) == 1);
    CHECK(EVP_PKEY_CTX_set_rsa_keygen_bits(pctx, 3072) == 1);
    CHECK(EVP_PKEY_keygen(pctx, &gPrivKey) == 1);
    EVP_PKEY_CTX_free(pctx);

    RSA *rsa = EVP_PKEY_get1_RSA(gPrivKey);
    const BIGNUM *n = nullptr;
    const BIGNUM *e = nullptr;
    RSA_get0_key(rsa, &n, &e, nullptr);
    gTrustedKey.assign(VR_KEY_BYTES, 0u);
    std::memcpy(gTrustedKey.data(), "VROOTKEY", 8u);
    CHECK(BN_bn2binpad(n, gTrustedKey.data() + 8, 384) == 384);
    CHECK(BN_bn2binpad(e, gTrustedKey.data() + 392, 3) == 3);
    RSA_free(rsa);
}

std::vector<uint8_t> signRsa(const uint8_t *msg, size_t len) {
    uint8_t digest[32];
    SHA256(msg, len, digest);
    RSA *rsa = EVP_PKEY_get1_RSA(gPrivKey);
    std::vector<uint8_t> sig(VR_SIGNATURE_BYTES, 0u);
    unsigned int sigLen = 0u;
    CHECK(RSA_sign(NID_sha256, digest, 32, sig.data(), &sigLen, rsa) == 1);
    CHECK(sigLen == VR_SIGNATURE_BYTES);
    RSA_free(rsa);
    return sig;
}

void writeLe64(uint8_t *p, uint64_t v) {
    sm8735UfsWriteLe32(p + 0, static_cast<uint32_t>(v & 0xffffffffULL));
    sm8735UfsWriteLe32(p + 4, static_cast<uint32_t>(v >> 32));
}

struct TraceEvt {
    enum Kind { CACHE_FLUSH, CACHE_CLEAN, DSB, DBR_RING, DBR_POLL_DONE, UDELAY } kind;
    uint64_t pa = 0;
    size_t bytes = 0;
    uint32_t aux = 0;
};

struct SimDmaAlloc {
    uint8_t *virt = nullptr;
    uint64_t phys = 0;
    size_t bytes = 0;
};

struct SimUfsEnv {
    std::mutex envMtx;
    std::condition_variable envCv;

    std::map<uint64_t, uint32_t> regs;
    std::map<uint64_t, std::vector<uint8_t>> nandBlocks;
    std::map<uint64_t, std::vector<uint8_t>> volatileCacheBlocks;
    std::vector<SimDmaAlloc> dmaAllocs;
    uint64_t nextDmaPhys = 0x8d0000000ULL;

    uint64_t readCmds = 0;
    uint64_t writeCmds = 0;
    uint64_t syncCmds = 0;
    uint64_t doorbellWrites = 0;
    uint64_t cacheFlushes = 0;
    uint64_t cacheCleans = 0;

    // Instrumentation & fault-injection knobs
    bool traceEnabled = false;
    std::vector<TraceEvt> trace;
    std::vector<uint64_t> readPrdtPAs;
    std::vector<uint32_t> readBlockCounts;
    std::vector<uint32_t> udelayLog;
    bool recordUdelay = false;

    bool checkSentinelOnRead = false;
    uint8_t expectedSentinel = 0xA5u;
    bool sentinelIntact = false;

    // 32-slot UFSHCI Legacy SDB state
    uint32_t pendingMask = 0u;
    uint32_t busyPollsRemaining[32] = {};
    bool slotIsSync[32] = {};
    bool slotIsWrite[32] = {};
    uint8_t slotTaskTag[32] = {};
    uint32_t injectBusyPollsOnNextDbr = 0u;
    uint32_t injectBusyPollsOnAllReads = 0u;
    uint32_t injectBusyPollsOnSync = 0u;
    bool holdInFlightUntilPollsOrClr = false;
    bool holdSyncUntilReleased = false;
    bool syncCurrentlyHeld = false;
    bool holdWriteUntilReleased = false;
    bool writeCurrentlyHeld = false;
    bool sawUtrlClrWhileInFlight = false;
    bool forceNeverComplete = false;
    bool sawDbrRingWhileNeverComplete = false;
    uint32_t injectIsBitsOnTimeout = 0u;
    uint8_t injectRspFlags = 0u;
    uint8_t injectScsiStatus = 0u;
    uint32_t injectScsiStatusCount = 0u;
    bool injectScsiStatusOnSyncOnly = false;
    bool checkTaskTagEqualsHwSlot = false;
    uint32_t taskTagCollisionCount = 0u;

    // Concurrency & barrier verification metrics
    uint32_t maxConcurrentHwSlots = 0u;
    uint32_t syncPreDrainActiveCount = 0u;
    uint32_t writePreDrainActiveCount = 0u;
    uint32_t readsCompletedDuringHeldSync = 0u;
    uint32_t sleepInUdelayUs = 0u;

    size_t failAllocBytesEq = 0;
    int failAllocAfterCount = -1;
    int allocCount = 0;
    bool panicCalled = false;

    void initMmioAndGpt() {
        std::lock_guard<std::mutex> lk(envMtx);
        regs.clear();
        pendingMask = 0u;
        std::memset(busyPollsRemaining, 0, sizeof(busyPollsRemaining));
        std::memset(slotIsSync, 0, sizeof(slotIsSync));
        std::memset(slotIsWrite, 0, sizeof(slotIsWrite));
        syncCurrentlyHeld = false;
        writeCurrentlyHeld = false;
        regs[SM8735_GCC_BASE + SM8735_GCC_UFS_PHY_GDSCR] = SM8735_GCC_GDSCR_PWR_ON;
        regs[SM8735_GCC_BASE + SM8735_GCC_UFS_MEM_PHY_GDSCR] = SM8735_GCC_GDSCR_PWR_ON;
        regs[SM8735_GCC_BASE + SM8735_GCC_UFS_PHY_AXI_CBCR] = 1u;
        regs[SM8735_GCC_BASE + SM8735_GCC_UFS_PHY_AHB_CBCR] = 1u;

        regs[SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_sCR0] = 0u;
        regs[SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_IDR0] = (1u << 27) | 64u;
        regs[SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_IDR1] = (1u << 28) | 32u;
        regs[SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_IDR2] = (2u << 8) | (2u << 4) | 2u;
        regs[SM8735_APPS_SMMU_BASE + SM8735_SMMU_GR0_sGFSR] = 0u;

        regs[SM8735_UFS_HC_BASE + SM8735_UFS_REG_CAP] = (1u << 24) | 31u;
        regs[SM8735_UFS_HC_BASE + SM8735_UFS_REG_VER] = 0x400u;
        regs[SM8735_UFS_HC_BASE + SM8735_UFS_REG_HCE] = 1u;
        regs[SM8735_UFS_HC_BASE + SM8735_UFS_REG_HCS] = 0x3u;

        const uint32_t numEntries = 32u;
        const uint32_t entrySize = 128u;
        std::vector<uint8_t> entries(4096, 0u);
        uint8_t *ud = entries.data() + SM8735_USERDATA_PART_INDEX * entrySize;
        writeLe64(ud + 32, SM8735_USERDATA_FIRST_LBA);
        writeLe64(ud + 40, SM8735_USERDATA_LAST_LBA);
        const char *name = "userdata";
        for (size_t i = 0; name[i]; ++i) ud[56 + 2 * i] = static_cast<uint8_t>(name[i]);
        const uint32_t entCrc = sm8735UfsCrc32Update(0xffffffffu, entries.data(), numEntries * entrySize) ^ 0xffffffffu;
        nandBlocks[2] = entries;

        std::vector<uint8_t> hdr(4096, 0u);
        std::memcpy(hdr.data(), "EFI PART", 8u);
        sm8735UfsWriteLe32(hdr.data() + 8, 0x00010000u);
        sm8735UfsWriteLe32(hdr.data() + 12, 92u);
        sm8735UfsWriteLe32(hdr.data() + 24, 1u);
        sm8735UfsWriteLe32(hdr.data() + 72, 2u);
        sm8735UfsWriteLe32(hdr.data() + 80, numEntries);
        sm8735UfsWriteLe32(hdr.data() + 84, entrySize);
        sm8735UfsWriteLe32(hdr.data() + 88, entCrc);
        const uint32_t hdrCrc = sm8735UfsCrc32Update(0xffffffffu, hdr.data(), 92u) ^ 0xffffffffu;
        sm8735UfsWriteLe32(hdr.data() + 16, hdrCrc);
        nandBlocks[1] = hdr;
    }

    uint8_t *translatePhysLocked(uint64_t pa, size_t len) {
        for (const auto &a : dmaAllocs) {
            if (pa >= a.phys && len <= a.bytes && pa - a.phys <= a.bytes - len) {
                return a.virt + (pa - a.phys);
            }
        }
        return nullptr;
    }
};

uint8_t peekSlotOpcodeAndTagLocked(SimUfsEnv *env, uint32_t hwSlot, uint8_t *outTag) {
    const uint64_t utrlPhys = (static_cast<uint64_t>(env->regs[SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLBAU]) << 32) |
                              env->regs[SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLBA];
    uint8_t *utrd = env->translatePhysLocked(utrlPhys + static_cast<uint64_t>(hwSlot) * 32ULL, 32u);
    CHECK(utrd != nullptr);
    const uint64_t ucdPhys = (static_cast<uint64_t>(sm8735UfsReadLe32(utrd + 20)) << 32) |
                             (sm8735UfsReadLe32(utrd + 16) & 0xffffff80u);
    uint8_t *ucd = env->translatePhysLocked(ucdPhys, 1024u);
    CHECK(ucd != nullptr);
    if (outTag) *outTag = ucd[3];
    const uint8_t trans = ucd[0] & 0x3fu;
    return (trans == 0x01u) ? ucd[16] : 0xffu;
}

void execSimSlotLocked(SimUfsEnv *env, uint32_t hwSlot) {
    const uint64_t utrlPhys = (static_cast<uint64_t>(env->regs[SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLBAU]) << 32) |
                              env->regs[SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLBA];
    uint8_t *utrd = env->translatePhysLocked(utrlPhys + static_cast<uint64_t>(hwSlot) * 32ULL, 32u);
    CHECK(utrd != nullptr);
    const uint32_t dw0 = sm8735UfsReadLe32(utrd + 0);
    const uint32_t dataDir = (dw0 >> 25) & 0x3u;
    const uint32_t prdtL = sm8735UfsReadLe32(utrd + 28) & 0xffffu;
    const uint64_t ucdPhys = (static_cast<uint64_t>(sm8735UfsReadLe32(utrd + 20)) << 32) |
                             (sm8735UfsReadLe32(utrd + 16) & 0xffffff80u);
    uint8_t *ucd = env->translatePhysLocked(ucdPhys, 1024u);
    CHECK(ucd != nullptr);
    uint8_t *rsp = ucd + SM8735_UFS_RSP_OFFSET;
    uint8_t *prdt = ucd + SM8735_UFS_PRDT_OFFSET;
    std::memset(rsp, 0, 512u);

    const uint8_t trans = ucd[0] & 0x3fu;
    if (trans == 0x00u) {
        rsp[0] = 0x20u;
        rsp[3] = ucd[3];
        sm8735UfsWriteLe32(utrd + 8, 0u);
        return;
    }
    if (trans == 0x16u) {
        rsp[0] = 0x36u;
        rsp[3] = ucd[3];
        sm8735UfsWriteBe32(rsp + 20, 0x11u);
        sm8735UfsWriteLe32(utrd + 8, 0u);
        return;
    }
    CHECK(trans == 0x01u);
    rsp[0] = 0x21u;
    rsp[1] = env->injectRspFlags;
    rsp[3] = ucd[3];
    const uint8_t *cdb = ucd + 16;
    const uint8_t op = cdb[0];

    if (env->checkTaskTagEqualsHwSlot && (op == 0x28u || op == 0x2au || op == 0x35u)) {
        CHECK(ucd[3] == static_cast<uint8_t>(hwSlot));
    }

    if (env->injectScsiStatus != 0u && env->injectScsiStatusCount > 0u &&
        (env->injectScsiStatusOnSyncOnly ? (op == 0x35u) : (op == 0x28u || op == 0x2au || op == 0x35u))) {
        env->injectScsiStatusCount--;
        rsp[6] = 0x00u;
        rsp[7] = env->injectScsiStatus;
        if (env->injectScsiStatus == 0x02u) {
            rsp[36] = 0x0bu; // ABORTED COMMAND
            rsp[46] = 0x4eu; // OVERLAPPED COMMANDS ATTEMPTED
        }
        sm8735UfsWriteLe32(utrd + 8, 0u);
        return;
    }

    uint8_t *dataPtr = nullptr;
    uint64_t dPhys = 0ULL;
    uint32_t prdtBytes = 0u;
    if (dataDir == 1u || dataDir == 2u) {
        CHECK(prdtL == 1u);
        dPhys = (static_cast<uint64_t>(sm8735UfsReadLe32(prdt + 4)) << 32) |
                (sm8735UfsReadLe32(prdt + 0) & 0xfffffffcu);
        const uint32_t rawDbc = sm8735UfsReadLe32(prdt + 12);
        CHECK((rawDbc & ~0x3ffffu) == 0u); /* UFSHCI 18-bit Data Byte Count <= 256 KiB! */
        CHECK((rawDbc & 0x3u) == 0x3u);
        prdtBytes = rawDbc + 1u;
        dataPtr = env->translatePhysLocked(dPhys, prdtBytes);
        CHECK(dataPtr != nullptr);
    }

    if (op == 0x00u) {
        /* TUR */
    } else if (op == 0x12u) {
        std::memset(dataPtr, 0, prdtBytes);
        std::memcpy(dataPtr + 8, "SAMSUNG ", 8);
    } else if (op == 0x25u) {
        sm8735UfsWriteBe32(dataPtr + 0, 62482431u);
        sm8735UfsWriteBe32(dataPtr + 4, 4096u);
    } else if (op == 0x28u) {
        const uint64_t lba = sm8735UfsReadBe32(cdb + 2);
        const uint32_t blocks = sm8735UfsReadBe16(cdb + 7);
        CHECK(prdtBytes == blocks * 4096u);
        if (env->checkSentinelOnRead) {
            bool allMatch = true;
            for (uint32_t k = 0; k < prdtBytes; ++k) {
                if (dataPtr[k] != env->expectedSentinel) {
                    allMatch = false;
                    break;
                }
            }
            env->sentinelIntact = allMatch;
            env->checkSentinelOnRead = false;
        }
        env->readPrdtPAs.push_back(dPhys);
        env->readBlockCounts.push_back(blocks);
        for (uint32_t b = 0; b < blocks; ++b) {
            uint8_t *dst = dataPtr + static_cast<size_t>(b) * 4096u;
            auto vc = env->volatileCacheBlocks.find(lba + b);
            if (vc != env->volatileCacheBlocks.end()) {
                std::memcpy(dst, vc->second.data(), 4096u);
            } else {
                auto nb = env->nandBlocks.find(lba + b);
                if (nb != env->nandBlocks.end()) {
                    std::memcpy(dst, nb->second.data(), 4096u);
                } else {
                    std::memset(dst, 0, 4096u);
                }
            }
        }
        env->readCmds++;
        if (env->syncCurrentlyHeld) {
            env->readsCompletedDuringHeldSync++;
        }
    } else if (op == 0x2au) {
        const uint64_t lba = sm8735UfsReadBe32(cdb + 2);
        const uint32_t blocks = sm8735UfsReadBe16(cdb + 7);
        const bool fua = (cdb[1] & 0x08u) != 0u;
        CHECK(prdtBytes == blocks * 4096u);
        CHECK(blocks <= TB376FC_UFS_DATA_MAX_XFER_BLOCKS);
        for (uint32_t b = 0; b < blocks; ++b) {
            const uint8_t *src = dataPtr + static_cast<size_t>(b) * 4096u;
            std::vector<uint8_t> blk(src, src + 4096u);
            if (fua) {
                env->nandBlocks[lba + b] = blk;
                env->volatileCacheBlocks.erase(lba + b);
            } else {
                env->volatileCacheBlocks[lba + b] = blk;
            }
        }
        env->writeCmds++;
    } else if (op == 0x35u) {
        for (auto &kv : env->volatileCacheBlocks) env->nandBlocks[kv.first] = kv.second;
        env->volatileCacheBlocks.clear();
        env->syncCmds++;
    } else {
        CHECK(false);
    }
    sm8735UfsWriteLe32(utrd + 8, 0u);
}

int simRead32(void *rawCtx, uint64_t pa, uint32_t *outVal) {
    auto *env = static_cast<SimUfsEnv *>(rawCtx);
    std::lock_guard<std::mutex> lk(env->envMtx);
    if (pa == SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLDBR) {
        if (env->forceNeverComplete && env->pendingMask != 0u) {
            *outVal = env->pendingMask;
            return 0;
        }
        bool anyDone = false;
        for (uint32_t s = 0u; s < 32u; ++s) {
            const uint32_t bit = UINT32_C(1) << s;
            if ((env->pendingMask & bit) == 0u) continue;
            if (env->slotIsSync[s] && env->holdSyncUntilReleased) {
                if (!env->syncCurrentlyHeld) {
                    env->syncCurrentlyHeld = true;
                    env->envCv.notify_all();
                }
                continue;
            }
            if (env->slotIsWrite[s] && env->holdWriteUntilReleased) {
                if (!env->writeCurrentlyHeld) {
                    env->writeCurrentlyHeld = true;
                    env->envCv.notify_all();
                }
                continue;
            }
            if (env->busyPollsRemaining[s] > 0u) {
                env->busyPollsRemaining[s]--;
                continue;
            }
            execSimSlotLocked(env, s);
            env->pendingMask &= ~bit;
            if (env->slotIsSync[s]) {
                env->slotIsSync[s] = false;
                env->syncCurrentlyHeld = false;
                env->envCv.notify_all();
            }
            if (env->slotIsWrite[s]) {
                env->slotIsWrite[s] = false;
                env->writeCurrentlyHeld = false;
                env->envCv.notify_all();
            }
            anyDone = true;
        }
        env->regs[pa] = env->pendingMask;
        if (env->traceEnabled && (anyDone || env->pendingMask == 0u)) {
            env->trace.push_back({TraceEvt::DBR_POLL_DONE, pa, 0, env->pendingMask});
        }
        *outVal = env->pendingMask;
        return 0;
    }
    if (pa == SM8735_UFS_HC_BASE + SM8735_UFS_REG_IS && env->injectIsBitsOnTimeout != 0u) {
        *outVal = env->injectIsBitsOnTimeout;
        return 0;
    }
    auto it = env->regs.find(pa);
    *outVal = (it != env->regs.end()) ? it->second : 0u;
    return 0;
}

int simWrite32(void *rawCtx, uint64_t pa, uint32_t val) {
    auto *env = static_cast<SimUfsEnv *>(rawCtx);
    std::lock_guard<std::mutex> lk(env->envMtx);
    if (pa == SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLRSR) {
        env->regs[pa] = val & 1u;
        uint32_t hcs = env->regs[SM8735_UFS_HC_BASE + SM8735_UFS_REG_HCS];
        env->regs[SM8735_UFS_HC_BASE + SM8735_UFS_REG_HCS] = (val & 1u) ? (hcs | 0x2u) : (hcs & ~0x2u);
        return 0;
    }
    if (pa == SM8735_UFS_HC_BASE + TB376FC_UFS_REG_UTRLCLR) {
        const uint32_t cleared = env->pendingMask & ~val;
        if (cleared != 0u) {
            env->sawUtrlClrWhileInFlight = true;
            for (uint32_t s = 0u; s < 32u; ++s) {
                if ((cleared & (UINT32_C(1) << s)) != 0u) {
                    env->busyPollsRemaining[s] = 0u;
                    if (env->slotIsSync[s]) {
                        env->slotIsSync[s] = false;
                        env->syncCurrentlyHeld = false;
                        env->envCv.notify_all();
                    }
                    if (env->slotIsWrite[s]) {
                        env->slotIsWrite[s] = false;
                        env->writeCurrentlyHeld = false;
                        env->envCv.notify_all();
                    }
                }
            }
            env->pendingMask &= val;
            env->regs[SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLDBR] = env->pendingMask;
        }
        env->regs[pa] = val;
        return 0;
    }
    if (pa == SM8735_UFS_HC_BASE + SM8735_UFS_REG_UTRLDBR && val != 0u) {
        env->doorbellWrites++;
        if (env->traceEnabled) env->trace.push_back({TraceEvt::DBR_RING, pa, 0, val});
        for (uint32_t s = 0u; s < 32u; ++s) {
            const uint32_t bit = UINT32_C(1) << s;
            if ((val & bit) == 0u) continue;
            CHECK((env->pendingMask & bit) == 0u);
            uint8_t tag = 0u;
            const uint8_t op = peekSlotOpcodeAndTagLocked(env, s, &tag);
            for (uint32_t other = 0u; other < 32u; ++other) {
                if ((env->pendingMask & (UINT32_C(1) << other)) != 0u && env->slotTaskTag[other] == tag) {
                    env->taskTagCollisionCount++;
                }
            }
            env->slotTaskTag[s] = tag;
            const uint32_t othersActive = tb376fc_ufs_popcount32(env->pendingMask);
            if (op == 0x35u) {
                env->syncPreDrainActiveCount += othersActive;
            } else if (op == 0x2au) {
                env->writePreDrainActiveCount += othersActive;
            }
            env->pendingMask |= bit;
            const uint32_t curActive = tb376fc_ufs_popcount32(env->pendingMask);
            if (curActive > env->maxConcurrentHwSlots) {
                env->maxConcurrentHwSlots = curActive;
            }
            const bool isSyncOp = (op == 0x35u);
            const bool isWriteOp = (op == 0x2au);
            const bool isReadOp = (op == 0x28u);
            uint32_t deferPolls = 0u;
            bool defer = false;
            if (env->forceNeverComplete) {
                if (othersActive > 0u) {
                    env->sawDbrRingWhileNeverComplete = true;
                }
                defer = true;
            } else if (isSyncOp && env->holdSyncUntilReleased) {
                defer = true;
                env->slotIsSync[s] = true;
                env->syncCurrentlyHeld = true;
                env->envCv.notify_all();
            } else if (isWriteOp && env->holdWriteUntilReleased) {
                defer = true;
                env->slotIsWrite[s] = true;
                env->writeCurrentlyHeld = true;
                env->envCv.notify_all();
            } else if (env->injectBusyPollsOnNextDbr > 0u) {
                defer = true;
                deferPolls = env->injectBusyPollsOnNextDbr;
                env->injectBusyPollsOnNextDbr = 0u;
            } else if (isSyncOp && env->injectBusyPollsOnSync > 0u) {
                defer = true;
                deferPolls = env->injectBusyPollsOnSync;
                env->slotIsSync[s] = true;
            } else if (isReadOp && env->injectBusyPollsOnAllReads > 0u) {
                defer = true;
                deferPolls = env->injectBusyPollsOnAllReads;
            } else if (env->holdInFlightUntilPollsOrClr) {
                defer = true;
                deferPolls = 5u + s * 4u;
            }

            if (defer) {
                env->busyPollsRemaining[s] = deferPolls;
                env->slotIsSync[s] = isSyncOp;
                env->slotIsWrite[s] = isWriteOp;
            } else {
                execSimSlotLocked(env, s);
                env->pendingMask &= ~bit;
            }
        }
        env->regs[pa] = env->pendingMask;
        return 0;
    }
    env->regs[pa] = val;
    return 0;
}

void simDsb(void *rawCtx) {
    auto *env = static_cast<SimUfsEnv *>(rawCtx);
    std::lock_guard<std::mutex> lk(env->envMtx);
    if (env->traceEnabled) env->trace.push_back({TraceEvt::DSB, 0, 0, 0});
}

void simUdelay(void *rawCtx, uint32_t usec) {
    auto *env = static_cast<SimUfsEnv *>(rawCtx);
    uint32_t sleepUs = 0u;
    {
        std::lock_guard<std::mutex> lk(env->envMtx);
        if (env->recordUdelay) env->udelayLog.push_back(usec);
        if (env->traceEnabled) env->trace.push_back({TraceEvt::UDELAY, 0, 0, usec});
        sleepUs = env->sleepInUdelayUs;
    }
    if (sleepUs > 0u) {
        std::this_thread::sleep_for(std::chrono::microseconds(sleepUs));
    }
}

void simCacheFlush(void *rawCtx, void *, uint64_t pa, size_t bytes) {
    auto *env = static_cast<SimUfsEnv *>(rawCtx);
    std::lock_guard<std::mutex> lk(env->envMtx);
    env->cacheFlushes++;
    if (env->traceEnabled) env->trace.push_back({TraceEvt::CACHE_FLUSH, pa, bytes, 0});
}

void simCacheClean(void *rawCtx, void *, uint64_t pa, size_t bytes) {
    auto *env = static_cast<SimUfsEnv *>(rawCtx);
    std::lock_guard<std::mutex> lk(env->envMtx);
    env->cacheCleans++;
    if (env->traceEnabled) env->trace.push_back({TraceEvt::CACHE_CLEAN, pa, bytes, 0});
}

int simAllocDma(void *rawCtx, size_t bytes, uint64_t, uint8_t **outVirt, uint64_t *outPhys, void **outHandle) {
    auto *env = static_cast<SimUfsEnv *>(rawCtx);
    std::lock_guard<std::mutex> lk(env->envMtx);
    if (env->failAllocBytesEq != 0u && bytes == env->failAllocBytesEq) return -1;
    if (env->failAllocAfterCount >= 0 && env->allocCount >= env->failAllocAfterCount) return -1;
    env->allocCount++;
    void *ptr = nullptr;
    if (posix_memalign(&ptr, 4096u, bytes) != 0 || !ptr) return -1;
    std::memset(ptr, 0, bytes);
    const uint64_t phys = env->nextDmaPhys;
    env->nextDmaPhys += ((bytes + 4095u) & ~static_cast<size_t>(4095u)) + 4096u;
    env->dmaAllocs.push_back({static_cast<uint8_t *>(ptr), phys, bytes});
    *outVirt = static_cast<uint8_t *>(ptr);
    *outPhys = phys;
    *outHandle = ptr;
    return 0;
}

void simFreeDma(void *rawCtx, void *handle, uint8_t *virt, size_t) {
    auto *env = static_cast<SimUfsEnv *>(rawCtx);
    std::lock_guard<std::mutex> lk(env->envMtx);
    for (auto it = env->dmaAllocs.begin(); it != env->dmaAllocs.end(); ++it) {
        if (it->virt == virt) {
            env->dmaAllocs.erase(it);
            break;
        }
    }
    std::free(handle);
}

int simAllocRo(void *, size_t bytes, uint8_t **outVirt, void **outHandle) {
    void *p = std::calloc(1, bytes);
    if (!p) return -1;
    *outVirt = static_cast<uint8_t *>(p);
    *outHandle = p;
    return 0;
}
int simSealRo(void *, void *, uint8_t *, size_t) { return 0; }
void simFreeRo(void *, void *handle, uint8_t *, size_t) { std::free(handle); }
void *simAllocZero(void *, size_t bytes) { return std::calloc(1, bytes); }
void simFreeMem(void *, void *p, size_t) { std::free(p); }
void simPanic(void *rawCtx, const char *) { static_cast<SimUfsEnv *>(rawCtx)->panicCalled = true; }

Tb376fcUfsRoPlatformOps makeOps(SimUfsEnv *env) {
    Tb376fcUfsRoPlatformOps ops{};
    ops.ctx = env;
    ops.mmio.ctx = env;
    ops.mmio.read32 = simRead32;
    ops.mmio.write32 = simWrite32;
    ops.mmio.dsb = simDsb;
    ops.mmio.udelay = simUdelay;
    ops.mmio.cacheCleanInvalidate = simCacheFlush;
    ops.crypto = &kHostCrypto;
    ops.allocDma = simAllocDma;
    ops.freeDma = simFreeDma;
    ops.allocSealedRo = simAllocRo;
    ops.sealRo = simSealRo;
    ops.freeSealedRo = simFreeRo;
    ops.allocZero = simAllocZero;
    ops.freeMem = simFreeMem;
    ops.panicFn = simPanic;
    return ops;
}

struct BuiltVroot {
    std::vector<uint8_t> header544;
    std::vector<uint8_t> hashTable;
    uint8_t hashTableSha256[32];
};

BuiltVroot buildVroot(const std::vector<uint8_t> &img, uint8_t uuidByte) {
    BuiltVroot out{};
    const uint64_t blkCount = (img.size() + 4095u) / 4096u;
    out.hashTable.resize(static_cast<size_t>(blkCount) * 32u, 0u);
    for (uint64_t b = 0; b < blkCount; ++b) {
        const size_t off = static_cast<size_t>(b) * 4096u;
        const size_t n = std::min<size_t>(4096u, img.size() - off);
        SHA256(img.data() + off, n, out.hashTable.data() + static_cast<size_t>(b) * 32u);
    }
    SHA256(out.hashTable.data(), out.hashTable.size(), out.hashTableSha256);

    uint8_t imgSha[32];
    SHA256(img.data(), img.size(), imgSha);
    uint8_t keySha[32];
    SHA256(gTrustedKey.data(), gTrustedKey.size(), keySha);

    std::vector<uint8_t> hdr(VR_HEADER_BYTES, 0u);
    std::memcpy(hdr.data(), "VROOT01\0", 8u);
    sm8735UfsWriteLe32(hdr.data() + 8, 1u);
    sm8735UfsWriteLe32(hdr.data() + 12, VR_HEADER_BYTES);
    sm8735UfsWriteLe32(hdr.data() + 16, VR_BLOCK_BYTES);
    sm8735UfsWriteLe32(hdr.data() + 20, 0u);
    writeLe64(hdr.data() + 24, img.size());
    writeLe64(hdr.data() + 32, blkCount);
    for (unsigned i = 0; i < 16u; ++i) hdr[40 + i] = static_cast<uint8_t>(uuidByte + i);
    std::memcpy(hdr.data() + 56, imgSha, 32u);
    std::memcpy(hdr.data() + 88, out.hashTableSha256, 32u);
    std::memcpy(hdr.data() + 120, keySha, 32u);
    writeLe64(hdr.data() + 152, 1ULL);

    const std::vector<uint8_t> sig = signRsa(hdr.data(), hdr.size());
    out.header544.insert(out.header544.end(), hdr.begin(), hdr.end());
    out.header544.insert(out.header544.end(), sig.begin(), sig.end());
    return out;
}

struct ProvisionedFixture {
    std::vector<uint8_t> osImg;      // 1.5 MiB (384 blocks)
    std::vector<uint8_t> sysOsImg;   // 10 * 4096 + 1536 = 42496 B (non-4K-multiple tail!)
    std::vector<uint8_t> fwBlob;     // 300 KiB + 77 B
    BuiltVroot osVr;
    BuiltVroot sysOsVr;
    std::vector<uint8_t> shngext1;
    std::vector<uint8_t> shngdat1;
    std::vector<uint8_t> shngfw01;
    std::vector<std::pair<uint64_t, uint64_t>> roExtents; // (lbaStart, blockCount)
};

void writeContainerBytesToNand(
    SimUfsEnv &env,
    const std::vector<std::pair<uint64_t, uint64_t>> &exts,
    uint64_t containerOffset,
    const uint8_t *data,
    size_t len) {
    CHECK((containerOffset & 4095ULL) == 0ULL);
    uint64_t logBlk = containerOffset / 4096ULL;
    size_t pos = 0u;
    while (pos < len) {
        uint64_t physLba = 0ULL;
        uint64_t acc = 0ULL;
        bool found = false;
        for (const auto &e : exts) {
            if (logBlk >= acc && logBlk < acc + e.second) {
                physLba = e.first + (logBlk - acc);
                found = true;
                break;
            }
            acc += e.second;
        }
        CHECK(found);
        std::vector<uint8_t> blk(4096u, 0u);
        const size_t n = std::min<size_t>(4096u, len - pos);
        std::memcpy(blk.data(), data + pos, n);
        env.nandBlocks[physLba] = std::move(blk);
        pos += n;
        logBlk++;
    }
}

ProvisionedFixture provisionFixture(SimUfsEnv &env) {
    ProvisionedFixture fx{};
    env.initMmioAndGpt();

    // 1. Build deterministic OS (1.5 MiB = 384 blocks) and non-4K-multiple SystemOS (42496 B)
    fx.osImg.resize(384u * 4096u);
    for (size_t i = 0; i < fx.osImg.size(); ++i) {
        fx.osImg[i] = static_cast<uint8_t>((i * 131u + (i >> 12) * 17u + 0x29u) & 0xffu);
    }
    fx.sysOsImg.resize(10u * 4096u + 1536u);
    for (size_t i = 0; i < fx.sysOsImg.size(); ++i) {
        fx.sysOsImg[i] = static_cast<uint8_t>((i * 53u + 0x71u) & 0xffu);
    }
    fx.osVr = buildVroot(fx.osImg, 0x10u);
    fx.sysOsVr = buildVroot(fx.sysOsImg, 0x30u);

    // Container layout (1 MiB aligned entries):
    //   0x000000: SHNGROOT header (4 KiB)
    //   0x100000 (logBlk 256): OS (1.5 MiB = 384 blks -> logBlk 256..639)
    //   0x300000 (logBlk 768): OS.vroot (12 KiB = 3 blks)
    //   0x400000 (logBlk 1024): SystemOS (42496 B = 11 blks)
    //   0x500000 (logBlk 1280): SystemOS.vroot (352 B = 1 blk)
    // Total container = 6 MiB = 1536 blocks split across MULTIPLE non-contiguous extents!
    // Crucially: OS starts at logBlk 256 -> split right across extents!
    //   ext0: [0..258]   (259 blks: header + first 3 blks of OS -> tests tiny 3-block extent!)
    //   ext1: [259..386] (128 blks of OS)
    //   ext2: [387..639] (253 blks of OS -> crosses 256 KiB chunks + tail!)
    //   ext3: [640..1535](896 blks: OS.vroot + SystemOS + SystemOS.vroot)
    fx.roExtents = {
        {7000000ULL, 259ULL},
        {7100000ULL, 128ULL},
        {7200000ULL, 253ULL},
        {7300000ULL, 896ULL},
    };
    const uint64_t containerBlocks = 1536ULL;
    const uint64_t containerBytes = containerBlocks * 4096ULL;

    std::vector<uint8_t> shngroot(4096u, 0u);
    std::memcpy(shngroot.data(), "SHNGROOT", 8u);
    sm8735UfsWriteLe32(shngroot.data() + 8, 2u);
    sm8735UfsWriteLe32(shngroot.data() + 12, 4u);
    writeLe64(shngroot.data() + 16, containerBytes);

    auto putEntry = [&](uint32_t idx, const char *name, uint64_t off, uint64_t sz, uint32_t bs, uint32_t fl, const uint8_t sha[32]) {
        uint8_t *e = shngroot.data() + 24u + idx * 128u;
        std::memcpy(e, name, std::strlen(name));
        writeLe64(e + 32, off);
        writeLe64(e + 40, sz);
        sm8735UfsWriteLe32(e + 48, bs);
        sm8735UfsWriteLe32(e + 52, fl);
        std::memcpy(e + 56, sha, 32u);
    };
    uint8_t osSha[32], sysSha[32];
    SHA256(fx.osImg.data(), fx.osImg.size(), osSha);
    SHA256(fx.sysOsImg.data(), fx.sysOsImg.size(), sysSha);
    putEntry(0, "OS", 0x100000ULL, fx.osImg.size(), 512u, TB376FC_SHNGROOT_FLAG_WINDOW, osSha);
    putEntry(1, "OS.vroot", 0x300000ULL, fx.osVr.hashTable.size(), 4096u, TB376FC_SHNGROOT_FLAG_OBJECT, fx.osVr.hashTableSha256);
    putEntry(2, "SystemOS", 0x400000ULL, fx.sysOsImg.size(), 512u, TB376FC_SHNGROOT_FLAG_WINDOW, sysSha);
    putEntry(3, "SystemOS.vroot", 0x500000ULL, fx.sysOsVr.hashTable.size(), 4096u, TB376FC_SHNGROOT_FLAG_OBJECT, fx.sysOsVr.hashTableSha256);
    SHA256(shngroot.data(), 4064u, shngroot.data() + 4064u);
    uint8_t shngrootFullSha[32];
    SHA256(shngroot.data(), 4096u, shngrootFullSha);

    writeContainerBytesToNand(env, fx.roExtents, 0x0ULL, shngroot.data(), shngroot.size());
    writeContainerBytesToNand(env, fx.roExtents, 0x100000ULL, fx.osImg.data(), fx.osImg.size());
    writeContainerBytesToNand(env, fx.roExtents, 0x300000ULL, fx.osVr.hashTable.data(), fx.osVr.hashTable.size());
    writeContainerBytesToNand(env, fx.roExtents, 0x400000ULL, fx.sysOsImg.data(), fx.sysOsImg.size());
    writeContainerBytesToNand(env, fx.roExtents, 0x500000ULL, fx.sysOsVr.hashTable.data(), fx.sysOsVr.hashTable.size());

    // Build SHNGEXT1
    fx.shngext1.assign(TB376FC_SHNGEXT1_HEADER_BYTES + fx.roExtents.size() * TB376FC_SHNGEXT1_ENTRY_BYTES, 0u);
    std::memcpy(fx.shngext1.data(), "SHNGEXT1", 8u);
    sm8735UfsWriteLe32(fx.shngext1.data() + 8, 1u);
    sm8735UfsWriteLe32(fx.shngext1.data() + 12, 0u);
    sm8735UfsWriteLe32(fx.shngext1.data() + 16, 4096u);
    sm8735UfsWriteLe32(fx.shngext1.data() + 20, static_cast<uint32_t>(fx.roExtents.size()));
    writeLe64(fx.shngext1.data() + 24, SM8735_USERDATA_FIRST_LBA);
    writeLe64(fx.shngext1.data() + 32, SM8735_USERDATA_LAST_LBA);
    writeLe64(fx.shngext1.data() + 40, containerBytes);
    std::memcpy(fx.shngext1.data() + 48, shngrootFullSha, 32u);
    for (size_t i = 0; i < fx.roExtents.size(); ++i) {
        writeLe64(fx.shngext1.data() + 80u + i * 16u + 0u, fx.roExtents[i].first);
        writeLe64(fx.shngext1.data() + 80u + i * 16u + 8u, fx.roExtents[i].second);
    }
    const auto extSig = signRsa(fx.shngext1.data(), fx.shngext1.size());
    fx.shngext1.insert(fx.shngext1.end(), extSig.begin(), extSig.end());

    // Build SHNGDAT1 (256 APFS blocks = 1 MiB + 1 canary block = 257 blocks in single extent at LBA 20000000)
    const uint64_t dataBlocks = 256ULL;
    const uint64_t datTotalBlocks = dataBlocks + 1ULL;
    const uint64_t datLba = 20000000ULL;
    std::vector<uint8_t> datExtTable(16u, 0u);
    writeLe64(datExtTable.data() + 0, datLba);
    writeLe64(datExtTable.data() + 8, datTotalBlocks);
    uint8_t datExtSha[32];
    SHA256(datExtTable.data(), datExtTable.size(), datExtSha);
    uint8_t dataUuid[16];
    tb376fcP0ExpectedDataUuid(dataUuid);

    std::vector<uint8_t> canary(4096u, 0u);
    std::memcpy(canary.data(), "SHNGDAT1", 8u);
    sm8735UfsWriteLe32(canary.data() + 8, 1u);
    sm8735UfsWriteLe32(canary.data() + 12, 0u);
    sm8735UfsWriteLe32(canary.data() + 16, 4096u);
    sm8735UfsWriteLe32(canary.data() + 20, 1u);
    writeLe64(canary.data() + 24, SM8735_USERDATA_FIRST_LBA);
    writeLe64(canary.data() + 32, SM8735_USERDATA_LAST_LBA);
    writeLe64(canary.data() + 40, datTotalBlocks);
    writeLe64(canary.data() + 48, dataBlocks);
    std::memcpy(canary.data() + 56, dataUuid, 16u);
    std::memcpy(canary.data() + 72, datExtSha, 32u);
    for (unsigned i = 0; i < 32u; ++i) canary[104 + i] = static_cast<uint8_t>(0x40u + i);
    SHA256(canary.data(), TB376FC_SHNGDAT1_INNER_HASH_OFF, canary.data() + TB376FC_SHNGDAT1_INNER_HASH_OFF);
    uint8_t canarySha[32];
    SHA256(canary.data(), canary.size(), canarySha);
    env.nandBlocks[datLba] = canary;

    std::vector<uint8_t> nxsb(4096u, 0u);
    std::memcpy(nxsb.data() + 32, "NXSB", 4u);
    sm8735UfsWriteLe32(nxsb.data() + 36, 4096u);
    writeLe64(nxsb.data() + 40, dataBlocks);
    const uint64_t fletcher = tb376fcApfsFletcher64(nxsb.data() + 8, 4096u - 8u);
    writeLe64(nxsb.data() + 0, fletcher);
    env.nandBlocks[datLba + 1ULL] = nxsb;

    fx.shngdat1.assign(TB376FC_SHNGDAT1_HEADER_BYTES + 16u, 0u);
    std::memcpy(fx.shngdat1.data(), "SHNGDAT1", 8u);
    sm8735UfsWriteLe32(fx.shngdat1.data() + 8, 1u);
    sm8735UfsWriteLe32(fx.shngdat1.data() + 12, 0u);
    sm8735UfsWriteLe32(fx.shngdat1.data() + 16, 4096u);
    sm8735UfsWriteLe32(fx.shngdat1.data() + 20, 1u);
    writeLe64(fx.shngdat1.data() + 24, SM8735_USERDATA_FIRST_LBA);
    writeLe64(fx.shngdat1.data() + 32, SM8735_USERDATA_LAST_LBA);
    writeLe64(fx.shngdat1.data() + 40, datTotalBlocks * 4096ULL);
    std::memcpy(fx.shngdat1.data() + 48, dataUuid, 16u);
    std::memcpy(fx.shngdat1.data() + 64, canarySha, 32u);
    writeLe64(fx.shngdat1.data() + 96, dataBlocks);
    std::memcpy(fx.shngdat1.data() + 112, datExtTable.data(), 16u);
    const auto datSig = signRsa(fx.shngdat1.data(), fx.shngdat1.size());
    fx.shngdat1.insert(fx.shngdat1.end(), datSig.begin(), datSig.end());

    // Build SHNGFW01 (300 KiB + 77 B blob to exercise 256 KiB + 44 KiB + tail reads!)
    fx.fwBlob.resize(300u * 1024u + 77u);
    for (size_t i = 0; i < fx.fwBlob.size(); ++i) {
        fx.fwBlob[i] = static_cast<uint8_t>((i * 29u + 0x5Au) & 0xffu);
    }
    const uint64_t fwLba = 19000000ULL;
    const uint64_t fwDataStartBlk = 1ULL + TB376FC_SHNGFW01_INDEX_BLOCKS; // 33
    const uint64_t fwDataBlks = (fx.fwBlob.size() + 4095u) / 4096u;       // 76
    const uint64_t fwTotalBlks = fwDataStartBlk + fwDataBlks;
    std::vector<std::pair<uint64_t, uint64_t>> fwExts = {{fwLba, fwTotalBlks}};

    std::vector<uint8_t> fwIndex(TB376FC_SHNGFW01_INDEX_BYTES, 0u);
    std::memcpy(fwIndex.data(), "wifi/big_fw.bin", 15u);
    writeLe64(fwIndex.data() + 208, fwDataStartBlk * 4096ULL);
    writeLe64(fwIndex.data() + 216, fx.fwBlob.size());
    SHA256(fx.fwBlob.data(), fx.fwBlob.size(), fwIndex.data() + 224);
    uint8_t fwIndexSha[32];
    SHA256(fwIndex.data(), fwIndex.size(), fwIndexSha);

    std::vector<uint8_t> fwSuper(4096u, 0u);
    std::memcpy(fwSuper.data(), "SHNGFW01", 8u);
    sm8735UfsWriteLe32(fwSuper.data() + 8, 1u);
    sm8735UfsWriteLe32(fwSuper.data() + 12, 1u); // entryCount
    writeLe64(fwSuper.data() + 16, fwTotalBlks * 4096ULL);
    writeLe64(fwSuper.data() + 24, TB376FC_SHNGFW01_INDEX_OFFSET);
    writeLe64(fwSuper.data() + 32, TB376FC_SHNGFW01_INDEX_BYTES);
    std::memcpy(fwSuper.data() + 40, fwIndexSha, 32u);
    SHA256(fwSuper.data(), 4064u, fwSuper.data() + 4064u);
    uint8_t fwSuperSha[32];
    SHA256(fwSuper.data(), 4096u, fwSuperSha);

    writeContainerBytesToNand(env, fwExts, 0ULL, fwSuper.data(), fwSuper.size());
    writeContainerBytesToNand(env, fwExts, 4096ULL, fwIndex.data(), fwIndex.size());
    writeContainerBytesToNand(env, fwExts, fwDataStartBlk * 4096ULL, fx.fwBlob.data(), fx.fwBlob.size());

    fx.shngfw01.assign(TB376FC_SHNGFW01_HEADER_BYTES + 16u, 0u);
    std::memcpy(fx.shngfw01.data(), "SHNGFW01", 8u);
    sm8735UfsWriteLe32(fx.shngfw01.data() + 8, 1u);
    sm8735UfsWriteLe32(fx.shngfw01.data() + 12, 0u);
    sm8735UfsWriteLe32(fx.shngfw01.data() + 16, 4096u);
    sm8735UfsWriteLe32(fx.shngfw01.data() + 20, 1u);
    writeLe64(fx.shngfw01.data() + 24, SM8735_USERDATA_FIRST_LBA);
    writeLe64(fx.shngfw01.data() + 32, SM8735_USERDATA_LAST_LBA);
    writeLe64(fx.shngfw01.data() + 40, fwTotalBlks * 4096ULL);
    std::memcpy(fx.shngfw01.data() + 48, fwSuperSha, 32u);
    writeLe64(fx.shngfw01.data() + 80, fwLba);
    writeLe64(fx.shngfw01.data() + 88, fwTotalBlks);
    const auto fwSig = signRsa(fx.shngfw01.data(), fx.shngfw01.size());
    fx.shngfw01.insert(fx.shngfw01.end(), fwSig.begin(), fwSig.end());

    return fx;
}

IOReturn runBlockIo(
    IOBlockStorageDevice *dev,
    uint32_t dir,
    uint64_t startSector,
    uint64_t sectorCount,
    uint8_t *buf,
    size_t len,
    uint64_t *outActual = nullptr,
    int failWriteAfterCalls = -1,
    bool failReadShort = false) {
    struct Ctx {
        IOReturn st = kIOReturnError;
        uint64_t actual = 0;
        bool called = false;
    } ctx;
    IOMemoryDescriptor desc(buf, len, dir, failWriteAfterCalls, failReadShort);
    IOStorageCompletion comp{};
    comp.target = &ctx;
    comp.action = [](void *t, void *, IOReturn st, UInt64 act) {
        auto *c = static_cast<Ctx *>(t);
        c->st = st;
        c->actual = act;
        c->called = true;
    };
    const IOReturn rc = dev->doAsyncReadWrite(&desc, startSector, sectorCount, nullptr, &comp);
    if (rc != kIOReturnSuccess) return rc;
    CHECK(ctx.called);
    if (outActual) *outActual = ctx.actual;
    return ctx.st;
}

void teardown(IOService *parent, Tb376fcUfsWindowDevice *wins[2], uint32_t winCnt, Tb376fcUfsDataWindowDevice *dataWin) {
    if (dataWin) {
        dataWin->stop(parent);
        dataWin->detach(parent);
        dataWin->release();
    }
    for (uint32_t i = 0; i < winCnt; ++i) {
        wins[i]->stop(parent);
        wins[i]->detach(parent);
        wins[i]->release();
    }
}

void suite1PureHelpers() {
    // 1a. Adaptive poll delay schedule
    CHECK(tb376fc_ufs_poll_delay_us(0u) == 1u);
    CHECK(tb376fc_ufs_poll_delay_us(63u) == 1u);
    CHECK(tb376fc_ufs_poll_delay_us(64u) == 5u);
    CHECK(tb376fc_ufs_poll_delay_us(191u) == 5u);
    CHECK(tb376fc_ufs_poll_delay_us(192u) == 10u);
    CHECK(tb376fc_ufs_poll_delay_us(500000u) == 10u);

    // 1b. Fast copy & zero across aligned, unaligned, and edge sizes with canary guards
    const size_t sizes[] = {0, 1, 2, 7, 8, 9, 15, 31, 32, 33, 63, 64, 127, 4096, 262144};
    for (size_t sz : sizes) {
        for (size_t dOff : {size_t(0), size_t(1), size_t(3)}) {
            for (size_t sOff : {size_t(0), size_t(1), size_t(5)}) {
                std::vector<uint8_t> src(sz + sOff + 16u, 0xCCu);
                std::vector<uint8_t> dst(sz + dOff + 16u, 0xEEu);
                for (size_t i = 0; i < sz; ++i) src[sOff + i] = static_cast<uint8_t>((i * 37u + 11u) & 0xffu);
                tb376fc_ufs_fast_copy(dst.data() + dOff, src.data() + sOff, sz);
                for (size_t i = 0; i < dOff; ++i) CHECK(dst[i] == 0xEEu);
                for (size_t i = 0; i < sz; ++i) CHECK(dst[dOff + i] == src[sOff + i]);
                for (size_t i = dOff + sz; i < dst.size(); ++i) CHECK(dst[i] == 0xEEu);

                tb376fc_ufs_fast_zero(dst.data() + dOff, sz);
                for (size_t i = 0; i < dOff; ++i) CHECK(dst[i] == 0xEEu);
                for (size_t i = 0; i < sz; ++i) CHECK(dst[dOff + i] == 0u);
                for (size_t i = dOff + sz; i < dst.size(); ++i) CHECK(dst[i] == 0xEEu);
            }
        }
    }

    // 1c. Binary-search extent lookup + sorted LBA firewall over 313 extents (matches live shngext1.bin!)
    Tb376fcShngextTable tbl{};
    tbl.verified = true;
    tbl.extentCount = 313u;
    tbl.userdataFirstLba = SM8735_USERDATA_FIRST_LBA;
    tbl.userdataLastLba = SM8735_USERDATA_LAST_LBA;
    uint64_t logAcc = 0ULL;
    for (uint32_t i = 0u; i < 313u; ++i) {
        tbl.extents[i].lbaStart = SM8735_USERDATA_FIRST_LBA + 1000ULL + static_cast<uint64_t>(i) * 200ULL;
        tbl.extents[i].blockCount = 100ULL;
        tbl.extents[i].logicalBlockStart = logAcc;
        logAcc += 100ULL;
    }
    tbl.totalBlocks = logAcc;

    uint32_t hint = 0u;
    for (uint32_t i = 0u; i < 313u; ++i) {
        const auto *e0 = tb376fc_ufs_find_extent_bsearch(tbl.extents, 313u, i * 100ULL, &hint);
        CHECK(e0 == &tbl.extents[i] && hint == i);
        const auto *eEnd = tb376fc_ufs_find_extent_bsearch(tbl.extents, 313u, i * 100ULL + 99ULL, &hint);
        CHECK(eEnd == &tbl.extents[i] && hint == i);
    }
    // Backward seek
    const auto *eBack = tb376fc_ufs_find_extent_bsearch(tbl.extents, 313u, 50ULL, &hint);
    CHECK(eBack == &tbl.extents[0] && hint == 0u);
    CHECK(tb376fc_ufs_find_extent_bsearch(tbl.extents, 313u, logAcc, &hint) == nullptr);

    // Physical LBA binary search firewall
    CHECK(tb376fc_ufs_range_in_sorted_extents_bsearch(&tbl, tbl.extents[0].lbaStart, 64u, 64u));
    CHECK(tb376fc_ufs_range_in_sorted_extents_bsearch(&tbl, tbl.extents[312].lbaStart + 36ULL, 64u, 64u));
    CHECK(!tb376fc_ufs_range_in_sorted_extents_bsearch(&tbl, tbl.extents[312].lbaStart + 37ULL, 64u, 64u)); // overflows extent!
    CHECK(!tb376fc_ufs_range_in_sorted_extents_bsearch(&tbl, tbl.extents[0].lbaStart + 100ULL, 1u, 64u));   // gap between extents!
    CHECK(!tb376fc_ufs_range_in_sorted_extents_bsearch(&tbl, tbl.extents[0].lbaStart, 65u, 64u));           // > maxBlocks!
    CHECK(!tb376fc_ufs_range_in_sorted_extents_bsearch(&tbl, 1ULL, 1u, 64u));                               // GPT LBA 1!

    // 1d. Chunk planner edge cases: 4K-aligned 256 KiB, 512B-unaligned crossing 256 KiB, non-4K tail
    Tb376fcUfsWindowChunkPlan plan{};
    hint = 0u;
    CHECK(tb376fc_ufs_plan_window_chunk(
              0x100000ULL, 1024ULL * 4096ULL, 0ULL, 262144ULL, 64u,
              tbl.extents, 313u, tbl.totalBlocks, &hint, &plan) == TB376FC_UFS_OK);
    CHECK(plan.chunkBytes == 44u * 4096u); // logBlk 256 is offset 56 into ext[2] (100 blks) -> 44 blks left in ext[2]!
    CHECK(plan.physBlocks == 44u && plan.headPad == 0u && plan.span == 44u * 4096u);

    // Unaligned start at offset 512 inside block 0 of a 100-block extent, requesting 266240 B (520 sectors)
    CHECK(tb376fc_ufs_plan_window_chunk(
              0ULL, 100ULL * 4096ULL, 512ULL, 266240ULL, 64u,
              tbl.extents, 313u, tbl.totalBlocks, &hint, &plan) == TB376FC_UFS_OK);
    CHECK(plan.alignedBegin == 0ULL && plan.headPad == 512u && plan.chunkBytes == 261632u &&
          plan.span == 262144u && plan.physBlocks == 64u);

    // Non-4K-multiple tail window (4096*10 + 1536 = 42496 B), reading 1 sector (512 B) at offset 40960
    CHECK(tb376fc_ufs_plan_window_chunk(
              0ULL, 42496ULL, 40960ULL, 512ULL, 64u,
              tbl.extents, 313u, tbl.totalBlocks, &hint, &plan) == TB376FC_UFS_OK);
    CHECK(plan.alignedBegin == 40960ULL && plan.headPad == 0u && plan.chunkBytes == 512u &&
          plan.span == 1536u && plan.physBlocks == 1u);

    // 1e. Multi-slot geometry, cache-line UTRD striding, sync decision, and non-spinning wait schedules
    {
        uint32_t shouldSleep = 99u;
        CHECK(tb376fc_ufs_io_wait_schedule(0u, &shouldSleep) == 1u && shouldSleep == 0u);
        CHECK(tb376fc_ufs_io_wait_schedule(64u, &shouldSleep) == 5u && shouldSleep == 0u);
        CHECK(tb376fc_ufs_io_wait_schedule(511u, &shouldSleep) == 10u && shouldSleep == 0u);
        CHECK(tb376fc_ufs_io_wait_schedule(512u, &shouldSleep) == 250u && shouldSleep == 1u);

        CHECK(tb376fc_ufs_sync_wait_schedule(0u, &shouldSleep) == 1u && shouldSleep == 0u);
        CHECK(tb376fc_ufs_sync_wait_schedule(32u, &shouldSleep) == 10u && shouldSleep == 0u);
        CHECK(tb376fc_ufs_sync_wait_schedule(48u, &shouldSleep) == 250u && shouldSleep == 1u);
        CHECK(tb376fc_ufs_sync_wait_schedule(64u, &shouldSleep) == 500u && shouldSleep == 1u);
        CHECK(tb376fc_ufs_sync_wait_schedule(128u, &shouldSleep) == 1000u && shouldSleep == 1u);

        CHECK(tb376fc_ufs_popcount32(0u) == 0u);
        CHECK(tb376fc_ufs_popcount32(0x5555u) == 8u);
        CHECK(tb376fc_ufs_popcount32(0xffffffffu) == 32u);
        CHECK(tb376fc_ufs_find_free_slot(0u, 8u) == 0);
        CHECK(tb376fc_ufs_find_free_slot(0x07u, 8u) == 3);
        CHECK(tb376fc_ufs_find_free_slot(0xffu, 8u) == -1);
        CHECK(tb376fc_ufs_clamp_qd(0u) == 8u && tb376fc_ufs_clamp_qd(4u) == 4u && tb376fc_ufs_clamp_qd(99u) == 8u);
        CHECK(tb376fc_ufs_clamp_sync_opt(0u) == 0u && tb376fc_ufs_clamp_sync_opt(2u) == 2u && tb376fc_ufs_clamp_sync_opt(9u) == 2u);

        uint32_t stride = 0u, slots = 0u;
        tb376fc_ufs_calc_slot_geometry(32u, 64u, 8u, &stride, &slots);
        CHECK(stride == 4u && slots == 8u); // NUTRS=32 promotes to 128B isolation: hwSlots 0,4,8,12,16,20,24,28!
        tb376fc_ufs_calc_slot_geometry(16u, 64u, 8u, &stride, &slots);
        CHECK(stride == 2u && slots == 8u); // NUTRS=16 keeps 64B isolation: hwSlots 0,2,4,6,8,10,12,14
        tb376fc_ufs_calc_slot_geometry(32u, 128u, 8u, &stride, &slots);
        CHECK(stride == 4u && slots == 8u); // hwSlots: 0,4,8,12,16,20,24,28
        tb376fc_ufs_calc_slot_geometry(16u, 128u, 8u, &stride, &slots);
        CHECK(stride == 4u && slots == 4u); // hwSlots: 0,4,8,12
        tb376fc_ufs_calc_slot_geometry(32u, 64u, 1u, &stride, &slots);
        CHECK(stride == 1u && slots == 1u);
        CHECK(tb376fc_ufs_slot_hw_index(7u, 4u) == 28u);
        CHECK(tb376fc_ufs_slot_utrd_offset(28u) == 896u);

        // Sync coalescing decisions
        CHECK(tb376fc_ufs_sync_decide(1u, 2u, 0ULL, 0ULL, 0u, 0ULL) == TB376FC_UFS_SYNC_ACT_ISSUE_HW);
        CHECK(tb376fc_ufs_sync_decide(0u, 0u, 0ULL, 0ULL, 0u, 0ULL) == TB376FC_UFS_SYNC_ACT_ISSUE_HW);
        CHECK(tb376fc_ufs_sync_decide(0u, 2u, 5ULL, 5ULL, 0u, 0ULL) == TB376FC_UFS_SYNC_ACT_COALESCE_DONE);
        CHECK(tb376fc_ufs_sync_decide(0u, 2u, 6ULL, 5ULL, 1u, 6ULL) == TB376FC_UFS_SYNC_ACT_WAIT_INFLIGHT);
        CHECK(tb376fc_ufs_sync_decide(0u, 2u, 7ULL, 5ULL, 1u, 6ULL) == TB376FC_UFS_SYNC_ACT_ISSUE_HW);
        CHECK(tb376fc_ufs_avg_us(0ULL, 0ULL) == 0u && tb376fc_ufs_avg_us(1000ULL, 4ULL) == 250u);

        // Clean transient SCSI BUSY / TASK SET FULL retry classifier
        CHECK(tb376fc_ufs_scsi_status_retryable(0u, 0x21u, 0x00u, 0x00u, 0x08u) == 1u);
        CHECK(tb376fc_ufs_scsi_status_retryable(0u, 0x21u, 0x00u, 0x00u, 0x28u) == 1u);
        CHECK(tb376fc_ufs_scsi_status_retryable(0u, 0x21u, 0x00u, 0x00u, 0x02u) == 0u); // CHECK CONDITION: NEVER retry!
        CHECK(tb376fc_ufs_scsi_status_retryable(7u, 0x21u, 0x00u, 0x00u, 0x08u) == 0u); // OCS != 0: NEVER retry!
        CHECK(tb376fc_ufs_scsi_status_retryable(0u, 0x21u, 0x20u, 0x00u, 0x08u) == 0u); // Underflow: NEVER retry!
        CHECK(tb376fc_ufs_scsi_status_retryable(0u, 0x21u, 0x00u, 0x01u, 0x08u) == 0u); // TARGET FAILURE: NEVER retry!
        CHECK(tb376fc_ufs_busy_retry_delay_us(0u) == 100u);
        CHECK(tb376fc_ufs_busy_retry_delay_us(1u) == 500u);
        CHECK(tb376fc_ufs_busy_retry_delay_us(2u) == 2000u);
    }
}

void suite2FastReadAndPipelining() {
    SimUfsEnv env;
    ProvisionedFixture fx = provisionFixture(env);
    IOService parent;
    Tb376fcUfsRoPlatformOps ops = makeOps(&env);
    Tb376fcUfsRoConfig cfg{};
    cfg.trustedKey = gTrustedKey.data();
    cfg.osManifestHeader = fx.osVr.header544.data();
    cfg.systemOsManifestHeader = fx.sysOsVr.header544.data();
    cfg.shngext1Blob = fx.shngext1.data();
    cfg.shngext1Bytes = fx.shngext1.size();
    cfg.windowMask = TB376FC_UFS_WINDOW_ALL;
    cfg.minimumGeneration = 1ULL;

    Tb376fcUfsWindowDevice *wins[2] = {};
    uint32_t winCnt = 0u;
    Tb376fcUfsDataWindowDevice *dataWin = nullptr;
    int dataRc = -1, fwRc = -1;
    CHECK(tb376fc_ufs_create_host(&parent, &ops, simCacheClean, &cfg, true,
                                     fx.shngdat1.data(), fx.shngdat1.size(),
                                     fx.shngfw01.data(), fx.shngfw01.size(),
                                     wins, &winCnt, &dataWin, &dataRc, &fwRc) == TB376FC_UFS_OK);
    CHECK(winCnt == 2u && dataWin != nullptr && dataRc == TB376FC_UFS_OK && fwRc == TB376FC_UFS_OK);
    CHECK(gGlobalUfsOwner->ufsXferBytes == 262144u && gGlobalUfsOwner->ufsXfer2Virt != nullptr);

    // 2a. 64 KiB aligned read inside ext2 -> STRICTLY 1 UFS command (was 2 before!)
    {
        env.readPrdtPAs.clear();
        env.readBlockCounts.clear();
        const uint64_t rBefore = env.readCmds;
        std::vector<uint8_t> got(65536u, 0u);
        uint64_t actual = 0;
        CHECK(runBlockIo(wins[0], kIODirectionIn, 131ULL * 8ULL, 16ULL * 8ULL, got.data(), got.size(), &actual) == kIOReturnSuccess);
        CHECK(actual == 65536u);
        CHECK(env.readCmds - rBefore == 1ULL);
        CHECK(env.readBlockCounts.size() == 1u && env.readBlockCounts[0] == 16u);
        CHECK(std::memcmp(got.data(), fx.osImg.data() + 131u * 4096u, 65536u) == 0);
    }

    // 2b. 256 KiB aligned read inside ext2 -> STRICTLY 1 UFS command (was 5 before!)
    {
        env.readPrdtPAs.clear();
        env.readBlockCounts.clear();
        const uint64_t rBefore = env.readCmds;
        std::vector<uint8_t> got(262144u, 0u);
        CHECK(runBlockIo(wins[0], kIODirectionIn, 131ULL * 8ULL, 64ULL * 8ULL, got.data(), got.size()) == kIOReturnSuccess);
        CHECK(env.readCmds - rBefore == 1ULL);
        CHECK(env.readBlockCounts.size() == 1u && env.readBlockCounts[0] == 64u);
        CHECK(std::memcmp(got.data(), fx.osImg.data() + 131u * 4096u, 262144u) == 0);
    }

    // 2c. Full 1.5 MiB multi-extent read (384 blks: 3 + 128 + 253) -> verify byte-for-byte + ping-pong alternation!
    {
        env.readPrdtPAs.clear();
        env.readBlockCounts.clear();
        const uint64_t rBefore = env.readCmds;
        std::vector<uint8_t> got(fx.osImg.size(), 0u);
        uint64_t actual = 0;
        CHECK(runBlockIo(wins[0], kIODirectionIn, 0ULL, fx.osImg.size() / 512ULL, got.data(), got.size(), &actual) == kIOReturnSuccess);
        CHECK(actual == fx.osImg.size());
        CHECK(got == fx.osImg);
        // 3 blks (ext0) + 64 + 64 (ext1) + 64 + 64 + 64 + 61 (ext2) = 7 UFS commands (was 26+!)
        CHECK(env.readCmds - rBefore == 7ULL);
        CHECK(env.readPrdtPAs.size() == 7u);
        // Verify ping-pong alternation between ufsXferPhys and ufsXfer2Phys!
        const uint64_t pa0 = gGlobalUfsOwner->ufsXferPhys;
        const uint64_t pa1 = gGlobalUfsOwner->ufsXfer2Phys;
        CHECK(pa0 != pa1);
        for (size_t i = 0; i < env.readPrdtPAs.size(); ++i) {
            CHECK(env.readPrdtPAs[i] == ((i % 2u == 0u) ? pa0 : pa1));
        }
    }

    // 2d. Unaligned 512B read crossing ext0->ext1->ext2 and >256 KiB (start sector 5, len 1500 sectors = 768000 B)
    {
        std::vector<uint8_t> got(1500u * 512u, 0u);
        uint64_t actual = 0;
        CHECK(runBlockIo(wins[0], kIODirectionIn, 5ULL, 1500ULL, got.data(), got.size(), &actual) == kIOReturnSuccess);
        CHECK(actual == got.size());
        CHECK(std::memcmp(got.data(), fx.osImg.data() + 5u * 512u, got.size()) == 0);
    }

    // 2e. Non-4K-multiple tail window (SystemOS = 42496 B = 83 sectors): full read + 1-sector tail + 3-sector tail
    {
        std::vector<uint8_t> gotFull(fx.sysOsImg.size(), 0u);
        CHECK(runBlockIo(wins[1], kIODirectionIn, 0ULL, 83ULL, gotFull.data(), gotFull.size()) == kIOReturnSuccess);
        CHECK(gotFull == fx.sysOsImg);

        uint8_t sec1[512] = {};
        CHECK(runBlockIo(wins[1], kIODirectionIn, 80ULL, 1ULL, sec1, sizeof(sec1)) == kIOReturnSuccess);
        CHECK(std::memcmp(sec1, fx.sysOsImg.data() + 80u * 512u, 512u) == 0);

        uint8_t secTail[1536] = {};
        CHECK(runBlockIo(wins[1], kIODirectionIn, 80ULL, 3ULL, secTail, sizeof(secTail)) == kIOReturnSuccess);
        CHECK(std::memcmp(secTail, fx.sysOsImg.data() + 80u * 512u, 1536u) == 0);
    }

    // 2f. SHNGDAT1 256 KiB WRITE stays capped at 2 x 128 KiB (write-firewall preserved!), while 256 KiB READ uses 1 cmd!
    {
        std::vector<uint8_t> pat(262144u);
        for (size_t i = 0; i < pat.size(); ++i) pat[i] = static_cast<uint8_t>((i * 19u + 7u) & 0xffu);
        const uint64_t wBefore = env.writeCmds;
        const uint64_t cBefore = env.cacheCleans;
        CHECK(runBlockIo(dataWin, kIODirectionOut, 8ULL * 8ULL, 64ULL * 8ULL, pat.data(), pat.size()) == kIOReturnSuccess);
        CHECK(env.writeCmds - wBefore == 2ULL);   // 2 x 128 KiB writes!
        CHECK(env.cacheCleans - cBefore == 2ULL); // 2 x dc cvac!

        const uint64_t rBefore = env.readCmds;
        std::vector<uint8_t> rd(262144u, 0u);
        CHECK(runBlockIo(dataWin, kIODirectionIn, 8ULL * 8ULL, 64ULL * 8ULL, rd.data(), rd.size()) == kIOReturnSuccess);
        CHECK(env.readCmds - rBefore == 1ULL);    // 1 x 256 KiB read!
        CHECK(rd == pat);
    }

    // 2g. SHNGFW01 300 KiB + 77 B read -> 2 UFS commands (64 blks + 11 blks) + 1 tail blk = 3 cmds, exact SHA-256!
    {
        const uint64_t rBefore = env.readCmds;
        std::vector<uint8_t> gotFw(fx.fwBlob.size(), 0u);
        size_t outSz = 0u;
        CHECK(tb376fc_ufs_fw_read("wifi/big_fw.bin", gotFw.data(), gotFw.size(), &outSz) == TB376FC_UFS_FW_OK);
        CHECK(outSz == fx.fwBlob.size() && gotFw == fx.fwBlob);
        CHECK(env.readCmds - rBefore == 3ULL); // 64 blks (256 KiB) + 11 blks (44 KiB) + 1 tail blk (77 B)!
    }

    teardown(&parent, wins, winCnt, dataWin);
}

void suite3ZeroPreZeroAndCacheOrder() {
    SimUfsEnv env;
    ProvisionedFixture fx = provisionFixture(env);
    IOService parent;
    Tb376fcUfsRoPlatformOps ops = makeOps(&env);
    Tb376fcUfsRoConfig cfg{};
    cfg.trustedKey = gTrustedKey.data();
    cfg.osManifestHeader = fx.osVr.header544.data();
    cfg.systemOsManifestHeader = fx.sysOsVr.header544.data();
    cfg.shngext1Blob = fx.shngext1.data();
    cfg.shngext1Bytes = fx.shngext1.size();
    cfg.windowMask = TB376FC_UFS_WINDOW_OS;
    cfg.minimumGeneration = 1ULL;

    Tb376fcUfsWindowDevice *wins[2] = {};
    uint32_t winCnt = 0u;
    Tb376fcUfsDataWindowDevice *dataWin = nullptr;
    CHECK(tb376fc_ufs_create_host(&parent, &ops, simCacheClean, &cfg, false,
                                     nullptr, 0, nullptr, 0,
                                     wins, &winCnt, &dataWin, nullptr, nullptr) == TB376FC_UFS_OK);

    // Poison ufsXferVirt with 0xA5 and trace a single 4 KiB read!
    std::memset(gGlobalUfsOwner->ufsXferVirt, 0xA5u, 4096u);
    env.checkSentinelOnRead = true;
    env.expectedSentinel = 0xA5u;
    env.sentinelIntact = false;
    env.trace.clear();
    env.traceEnabled = true;

    uint8_t out4k[4096] = {};
    CHECK(runBlockIo(wins[0], kIODirectionIn, 0ULL, 8ULL, out4k, sizeof(out4k)) == kIOReturnSuccess);
    env.traceEnabled = false;

    // 1. Pre-DMA buffer was NEVER zeroed by CPU before DMA!
    CHECK(env.sentinelIntact);
    CHECK(std::memcmp(out4k, fx.osImg.data(), 4096u) == 0);

    // 2. Verify exact single post-DMA dc civac ordering (0 pre-DMA dc civac on clean dedicated READ buffer)!
    //    0: CACHE_FLUSH(ctrlPa, 32)          -- Slot 0 UTRD
    //    1: CACHE_FLUSH(ctrlPa + 0x400, 656) -- Slot 0 UCD active
    //    2: DSB
    //    3: DBR_RING
    //    4: DSB
    //    5: DBR_POLL_DONE
    //    6: DSB
    //    7: CACHE_FLUSH(ctrlPa, 32)          -- Slot 0 UTRD post-DMA
    //    8: CACHE_FLUSH(ctrlPa + 0x480, 64)  -- Slot 0 RSP header post-DMA
    //    9: CACHE_FLUSH(xferPa, 4096)        -- Single post-DMA dc civac on read data!
    const uint64_t ctrlPa = gGlobalUfsOwner->ctrl.ctrlPhys;
    const uint64_t xferPa = gGlobalUfsOwner->ufsXferPhys;
    CHECK(env.trace.size() == 10u);
    CHECK(env.trace[0].kind == TraceEvt::CACHE_FLUSH && env.trace[0].pa == ctrlPa && env.trace[0].bytes == 32u);
    CHECK(env.trace[1].kind == TraceEvt::CACHE_FLUSH && env.trace[1].pa == ctrlPa + 0x400u && env.trace[1].bytes == 656u);
    CHECK(env.trace[2].kind == TraceEvt::DSB);
    CHECK(env.trace[3].kind == TraceEvt::DBR_RING);
    CHECK(env.trace[4].kind == TraceEvt::DSB);
    CHECK(env.trace[5].kind == TraceEvt::DBR_POLL_DONE);
    CHECK(env.trace[6].kind == TraceEvt::DSB);
    CHECK(env.trace[7].kind == TraceEvt::CACHE_FLUSH && env.trace[7].pa == ctrlPa && env.trace[7].bytes == 32u);
    CHECK(env.trace[8].kind == TraceEvt::CACHE_FLUSH && env.trace[8].pa == ctrlPa + 0x480u && env.trace[8].bytes == 64u);
    CHECK(env.trace[9].kind == TraceEvt::CACHE_FLUSH && env.trace[9].pa == xferPa && env.trace[9].bytes == 4096u);

    // 3. When bufNeedsPreFlush is set (e.g. shared fallback buffer dirtied by a write), pre-DMA dc civac
    //    flushes the ENTIRE slot buffer (sl.bufBytes) once so no dirty tail lines remain beyond dataBytes!
    gGlobalUfsOwner->slots[0].bufNeedsPreFlush = true;
    env.trace.clear();
    env.traceEnabled = true;
    CHECK(runBlockIo(wins[0], kIODirectionIn, 0ULL, 8ULL, out4k, sizeof(out4k)) == kIOReturnSuccess);
    env.traceEnabled = false;
    CHECK(!gGlobalUfsOwner->slots[0].bufNeedsPreFlush);
    CHECK(env.trace.size() == 11u);
    CHECK(env.trace[0].kind == TraceEvt::CACHE_FLUSH && env.trace[0].pa == xferPa &&
          env.trace[0].bytes == gGlobalUfsOwner->slots[0].bufBytes);
    CHECK(env.trace[10].kind == TraceEvt::CACHE_FLUSH && env.trace[10].pa == xferPa && env.trace[10].bytes == 4096u);

    // Verify 128B cache-line-pair UTRD striding on NUTRS=32 (8 slots at hwSlot 0,4,8,12,16,20,24,28)
    CHECK(gGlobalUfsOwner->slotCount == 8u && gGlobalUfsOwner->utrdStride == 4u);
    for (uint32_t s = 0u; s < 8u; ++s) {
        CHECK(gGlobalUfsOwner->slots[s].hwSlot == s * 4u);
    }

    teardown(&parent, wins, winCnt, dataWin);

    // 4. Verify 128B cache-line detection produces stride=4 (hwSlot 0,4,8,12,16,20,24,28)!
    {
        gHostDcacheLineBytes.store(128u, std::memory_order_relaxed);
        SimUfsEnv env128;
        ProvisionedFixture fx128 = provisionFixture(env128);
        IOService parent128;
        Tb376fcUfsRoPlatformOps ops128 = makeOps(&env128);
        Tb376fcUfsRoConfig cfg128{};
        cfg128.trustedKey = gTrustedKey.data();
        cfg128.osManifestHeader = fx128.osVr.header544.data();
        cfg128.shngext1Blob = fx128.shngext1.data();
        cfg128.shngext1Bytes = fx128.shngext1.size();
        cfg128.windowMask = TB376FC_UFS_WINDOW_OS;
        cfg128.minimumGeneration = 1ULL;
        Tb376fcUfsWindowDevice *wins128[2] = {};
        uint32_t winCnt128 = 0u;
        Tb376fcUfsDataWindowDevice *dataWin128 = nullptr;
        CHECK(tb376fc_ufs_create_host(&parent128, &ops128, simCacheClean, &cfg128, false,
                                         nullptr, 0, nullptr, 0,
                                         wins128, &winCnt128, &dataWin128, nullptr, nullptr) == TB376FC_UFS_OK);
        CHECK(gGlobalUfsOwner->slotCount == 8u && gGlobalUfsOwner->utrdStride == 4u);
        for (uint32_t s = 0u; s < 8u; ++s) {
            CHECK(gGlobalUfsOwner->slots[s].hwSlot == s * 4u);
        }
        teardown(&parent128, wins128, winCnt128, dataWin128);
        gHostDcacheLineBytes.store(64u, std::memory_order_relaxed);
    }
}

void suite4AdaptivePollAndErrorQuiesce() {
    // 4a. Adaptive poll delay sequence (64 x 1us, 128 x 5us, 8 x 10us) + writeBytes failure draining in-flight DMA
    {
        SimUfsEnv env;
        ProvisionedFixture fx = provisionFixture(env);
        IOService parent;
        Tb376fcUfsRoPlatformOps ops = makeOps(&env);
        Tb376fcUfsRoConfig cfg{};
        cfg.trustedKey = gTrustedKey.data();
        cfg.osManifestHeader = fx.osVr.header544.data();
        cfg.systemOsManifestHeader = fx.sysOsVr.header544.data();
        cfg.shngext1Blob = fx.shngext1.data();
        cfg.shngext1Bytes = fx.shngext1.size();
        cfg.windowMask = TB376FC_UFS_WINDOW_OS;
        cfg.minimumGeneration = 1ULL;

        Tb376fcUfsWindowDevice *wins[2] = {};
        uint32_t winCnt = 0u;
        Tb376fcUfsDataWindowDevice *dataWin = nullptr;
        CHECK(tb376fc_ufs_create_host(&parent, &ops, simCacheClean, &cfg, false,
                                         nullptr, 0, nullptr, 0,
                                         wins, &winCnt, &dataWin, nullptr, nullptr) == TB376FC_UFS_OK);

        // Adaptive poll verification
        env.injectBusyPollsOnNextDbr = 200u;
        env.udelayLog.clear();
        env.recordUdelay = true;
        uint8_t buf4k[4096] = {};
        CHECK(runBlockIo(wins[0], kIODirectionIn, 0ULL, 8ULL, buf4k, sizeof(buf4k)) == kIOReturnSuccess);
        env.recordUdelay = false;
        CHECK(env.udelayLog.size() == 200u);
        for (size_t i = 0; i < 64u; ++i) CHECK(env.udelayLog[i] == 1u);
        for (size_t i = 64u; i < 192u; ++i) CHECK(env.udelayLog[i] == 5u);
        for (size_t i = 192u; i < 200u; ++i) CHECK(env.udelayLog[i] == 10u);

        // Caller writeBytes failure mid-pipelined read (Chunk 1 actively in flight!) -> must drain Slot 1 & stay online!
        env.holdInFlightUntilPollsOrClr = true;
        std::vector<uint8_t> bigBuf(524288u, 0u);
        uint64_t actual = 999ULL;
        CHECK(runBlockIo(wins[0], kIODirectionIn, 0ULL, 524288ULL / 512ULL, bigBuf.data(), bigBuf.size(), &actual, /*failWriteAfterCalls=*/0) == kIOReturnIOError);
        CHECK(actual == 0ULL);
        CHECK(env.pendingMask == 0u); // Drained cleanly!
        CHECK(gGlobalUfsOwner->ctrl.online);
        env.holdInFlightUntilPollsOrClr = false;

        // Subsequent normal read succeeds after caller writeBytes error!
        CHECK(runBlockIo(wins[0], kIODirectionIn, 0ULL, 8ULL, buf4k, sizeof(buf4k)) == kIOReturnSuccess);
        CHECK(std::memcmp(buf4k, fx.osImg.data(), 4096u) == 0);

        teardown(&parent, wins, winCnt, dataWin);
    }

    // 4b. SHA-256 corruption mid-pipelined read while Chunk 1 is actively in flight -> quiesce via UTRLCLR!
    {
        SimUfsEnv env;
        ProvisionedFixture fx = provisionFixture(env);
        IOService parent;
        Tb376fcUfsRoPlatformOps ops = makeOps(&env);
        Tb376fcUfsRoConfig cfg{};
        cfg.trustedKey = gTrustedKey.data();
        cfg.osManifestHeader = fx.osVr.header544.data();
        cfg.shngext1Blob = fx.shngext1.data();
        cfg.shngext1Bytes = fx.shngext1.size();
        cfg.windowMask = TB376FC_UFS_WINDOW_OS;
        cfg.minimumGeneration = 1ULL;

        Tb376fcUfsWindowDevice *wins[2] = {};
        uint32_t winCnt = 0u;
        Tb376fcUfsDataWindowDevice *dataWin = nullptr;
        CHECK(tb376fc_ufs_create_host(&parent, &ops, simCacheClean, &cfg, false,
                                         nullptr, 0, nullptr, 0,
                                         wins, &winCnt, &dataWin, nullptr, nullptr) == TB376FC_UFS_OK);

        // Corrupt block 0 of OS (LBA 7000000 + 256), keep Chunk 1 in flight during Chunk 0 SHA-256!
        env.nandBlocks[7000000ULL + 256ULL][123] ^= 0x42u;
        env.holdInFlightUntilPollsOrClr = true;
        std::vector<uint8_t> bigBuf(524288u, 0x77u);
        uint64_t actual = 999ULL;
        CHECK(runBlockIo(wins[0], kIODirectionIn, 0ULL, 524288ULL / 512ULL, bigBuf.data(), bigBuf.size(), &actual) == kIOReturnNotPrivileged);
        CHECK(actual == 0ULL);
        CHECK(bigBuf[0] == 0x77u); // 0 unverified bytes copied to caller!
        CHECK(env.sawUtrlClrWhileInFlight);
        CHECK(env.pendingMask == 0u);
        CHECK(!gGlobalUfsOwner->ctrl.online);
        CHECK(gGlobalUfsOwner->ctrl.integrityFailures == 1u);
        CHECK(!env.panicCalled);
        teardown(&parent, wins, winCnt, dataWin);
    }

    // 4c. SCSI Underflow (rsp[1] = 0x20) & Overflow (rsp[1] = 0x40) rejected fail-closed!
    for (uint8_t badFlag : {uint8_t(0x20u), uint8_t(0x40u)}) {
        SimUfsEnv env;
        ProvisionedFixture fx = provisionFixture(env);
        IOService parent;
        Tb376fcUfsRoPlatformOps ops = makeOps(&env);
        Tb376fcUfsRoConfig cfg{};
        cfg.trustedKey = gTrustedKey.data();
        cfg.osManifestHeader = fx.osVr.header544.data();
        cfg.shngext1Blob = fx.shngext1.data();
        cfg.shngext1Bytes = fx.shngext1.size();
        cfg.windowMask = TB376FC_UFS_WINDOW_OS;
        cfg.minimumGeneration = 1ULL;

        Tb376fcUfsWindowDevice *wins[2] = {};
        uint32_t winCnt = 0u;
        Tb376fcUfsDataWindowDevice *dataWin = nullptr;
        CHECK(tb376fc_ufs_create_host(&parent, &ops, simCacheClean, &cfg, false,
                                         nullptr, 0, nullptr, 0,
                                         wins, &winCnt, &dataWin, nullptr, nullptr) == TB376FC_UFS_OK);

        env.injectRspFlags = badFlag;
        uint8_t buf4k[4096] = {};
        CHECK(runBlockIo(wins[0], kIODirectionIn, 0ULL, 8ULL, buf4k, sizeof(buf4k)) == kIOReturnIOError);
        CHECK(!gGlobalUfsOwner->ctrl.online);
        teardown(&parent, wins, winCnt, dataWin);
    }

    // 4d. DMA fallback: 256 KiB alloc fails -> falls back to 128 KiB, AND 2nd ping-pong fails -> single-buffer works!
    {
        SimUfsEnv env;
        ProvisionedFixture fx = provisionFixture(env);
        // alloc 0 = ctrlVirt (4K), alloc 1 = transferVirt (64K), alloc 2 = ufsXferVirt (try 256K -> fail, fallback 128K -> ok), alloc 3 = ufsXfer2Virt -> fail!
        env.failAllocBytesEq = 262144u;
        env.failAllocAfterCount = 3; // Allow ctrlVirt, transferVirt, and 128K primary ufsXferVirt; fail ufsXfer2Virt!
        IOService parent;
        Tb376fcUfsRoPlatformOps ops = makeOps(&env);
        Tb376fcUfsRoConfig cfg{};
        cfg.trustedKey = gTrustedKey.data();
        cfg.osManifestHeader = fx.osVr.header544.data();
        cfg.shngext1Blob = fx.shngext1.data();
        cfg.shngext1Bytes = fx.shngext1.size();
        cfg.windowMask = TB376FC_UFS_WINDOW_OS;
        cfg.minimumGeneration = 1ULL;

        Tb376fcUfsWindowDevice *wins[2] = {};
        uint32_t winCnt = 0u;
        Tb376fcUfsDataWindowDevice *dataWin = nullptr;
        CHECK(tb376fc_ufs_create_host(&parent, &ops, simCacheClean, &cfg, false,
                                         nullptr, 0, nullptr, 0,
                                         wins, &winCnt, &dataWin, nullptr, nullptr) == TB376FC_UFS_OK);
        CHECK(gGlobalUfsOwner->ufsXferBytes == TB376FC_UFS_DATA_MAX_XFER_BYTES);
        CHECK(gGlobalUfsOwner->ufsXfer2Virt == nullptr);

        std::vector<uint8_t> got(fx.osImg.size(), 0u);
        CHECK(runBlockIo(wins[0], kIODirectionIn, 0ULL, fx.osImg.size() / 512ULL, got.data(), got.size()) == kIOReturnSuccess);
        CHECK(got == fx.osImg);
        teardown(&parent, wins, winCnt, dataWin);
    }

    // 4e. AHIT UE auto-recovery on timeout preserved 100%!
    {
        SimUfsEnv env;
        ProvisionedFixture fx = provisionFixture(env);
        IOService parent;
        Tb376fcUfsRoPlatformOps ops = makeOps(&env);
        ops.slotTimeoutPolls = 4u;
        Tb376fcUfsRoConfig cfg{};
        cfg.trustedKey = gTrustedKey.data();
        cfg.osManifestHeader = fx.osVr.header544.data();
        cfg.shngext1Blob = fx.shngext1.data();
        cfg.shngext1Bytes = fx.shngext1.size();
        cfg.windowMask = TB376FC_UFS_WINDOW_OS;
        cfg.minimumGeneration = 1ULL;

        Tb376fcUfsWindowDevice *wins[2] = {};
        uint32_t winCnt = 0u;
        Tb376fcUfsDataWindowDevice *dataWin = nullptr;
        CHECK(tb376fc_ufs_create_host(&parent, &ops, simCacheClean, &cfg, false,
                                         nullptr, 0, nullptr, 0,
                                         wins, &winCnt, &dataWin, nullptr, nullptr) == TB376FC_UFS_OK);

        tb376fc_ufs_ahit_val = TB376FC_UFS_AHIT_10MS_VAL;
        tb376fc_ufs_ahit_configured = 1u;
        env.regs[SM8735_UFS_HC_BASE + TB376FC_UFS_REG_AHIT] = TB376FC_UFS_AHIT_10MS_VAL;
        env.forceNeverComplete = true;
        env.injectIsBitsOnTimeout = TB376FC_UFS_IS_UE_BIT;
        uint8_t buf4k[4096] = {};
        CHECK(runBlockIo(wins[0], kIODirectionIn, 0ULL, 8ULL, buf4k, sizeof(buf4k)) == kIOReturnTimeout);
        CHECK(tb376fc_ufs_ahit_configured == 0u && tb376fc_ufs_ahit_val == 0u);
        CHECK(env.regs[SM8735_UFS_HC_BASE + TB376FC_UFS_REG_AHIT] == 0u);
        teardown(&parent, wins, winCnt, dataWin);
    }
}

void suite5MultiSlotAndParallelSha256() {
    SimUfsEnv env;
    ProvisionedFixture fx = provisionFixture(env);
    IOService parent;
    Tb376fcUfsRoPlatformOps ops = makeOps(&env);
    Tb376fcUfsRoConfig cfg{};
    cfg.trustedKey = gTrustedKey.data();
    cfg.osManifestHeader = fx.osVr.header544.data();
    cfg.systemOsManifestHeader = fx.sysOsVr.header544.data();
    cfg.shngext1Blob = fx.shngext1.data();
    cfg.shngext1Bytes = fx.shngext1.size();
    cfg.windowMask = TB376FC_UFS_WINDOW_ALL;
    cfg.minimumGeneration = 1ULL;

    Tb376fcUfsWindowDevice *wins[2] = {};
    uint32_t winCnt = 0u;
    Tb376fcUfsDataWindowDevice *dataWin = nullptr;
    int dataRc = -1, fwRc = -1;
    CHECK(tb376fc_ufs_create_host(&parent, &ops, simCacheClean, &cfg, true,
                                     fx.shngdat1.data(), fx.shngdat1.size(),
                                     fx.shngfw01.data(), fx.shngfw01.size(),
                                     wins, &winCnt, &dataWin, &dataRc, &fwRc) == TB376FC_UFS_OK);
    CHECK(gGlobalUfsOwner->slotCount == 8u);

    env.maxConcurrentHwSlots = 0u;
    env.injectBusyPollsOnAllReads = 80u;
    env.sleepInUdelayUs = 40u;
    gSha256Active.store(0u);
    gSha256PeakConcurrent.store(0u);
    gSha256InjectDelayUs.store(250u);

    std::atomic<uint32_t> ready{0u};
    std::atomic<bool> go{false};
    std::atomic<bool> failed{false};
    std::vector<std::thread> threads;
    for (int t = 0; t < 8; ++t) {
        threads.emplace_back([&, t]() {
            ready.fetch_add(1u, std::memory_order_acq_rel);
            while (!go.load(std::memory_order_acquire)) {
                std::this_thread::yield();
            }
            const uint64_t blkOff = 131ULL + static_cast<uint64_t>(t) * 8ULL;
            std::vector<uint8_t> buf(8u * 4096u, 0u);
            for (int iter = 0; iter < 3; ++iter) {
                if (runBlockIo(wins[0], kIODirectionIn, blkOff * 8ULL, 8ULL * 8ULL, buf.data(), buf.size()) != kIOReturnSuccess ||
                    std::memcmp(buf.data(), fx.osImg.data() + blkOff * 4096u, buf.size()) != 0) {
                    failed.store(true);
                    return;
                }
            }
        });
    }
    while (ready.load(std::memory_order_acquire) < 8u) {
        std::this_thread::yield();
    }
    go.store(true, std::memory_order_release);
    for (auto &th : threads) th.join();

    gSha256InjectDelayUs.store(0u);
    env.injectBusyPollsOnAllReads = 0u;
    env.sleepInUdelayUs = 0u;

    CHECK(!failed.load());
    CHECK(env.maxConcurrentHwSlots >= 4u);
    CHECK(gGlobalUfsOwner->perfPeakHwQd >= 4u);
    CHECK(gSha256PeakConcurrent.load() >= 2u);
    CHECK(env.pendingMask == 0u);
    CHECK(gGlobalUfsOwner->hwInFlightMask == 0u && gGlobalUfsOwner->leasedMask == 0u);

    teardown(&parent, wins, winCnt, dataWin);
}

void suite6SyncCoalesceAndConcurrentReadDuringSync() {
    SimUfsEnv env;
    ProvisionedFixture fx = provisionFixture(env);
    IOService parent;
    Tb376fcUfsRoPlatformOps ops = makeOps(&env);
    Tb376fcUfsRoConfig cfg{};
    cfg.trustedKey = gTrustedKey.data();
    cfg.osManifestHeader = fx.osVr.header544.data();
    cfg.systemOsManifestHeader = fx.sysOsVr.header544.data();
    cfg.shngext1Blob = fx.shngext1.data();
    cfg.shngext1Bytes = fx.shngext1.size();
    cfg.windowMask = TB376FC_UFS_WINDOW_ALL;
    cfg.minimumGeneration = 1ULL;

    Tb376fcUfsWindowDevice *wins[2] = {};
    uint32_t winCnt = 0u;
    Tb376fcUfsDataWindowDevice *dataWin = nullptr;
    int dataRc = -1, fwRc = -1;
    CHECK(tb376fc_ufs_create_host(&parent, &ops, simCacheClean, &cfg, true,
                                     fx.shngdat1.data(), fx.shngdat1.size(),
                                     fx.shngfw01.data(), fx.shngfw01.size(),
                                     wins, &winCnt, &dataWin, &dataRc, &fwRc) == TB376FC_UFS_OK);
    CHECK(gGlobalUfsOwner->syncOptLevel == TB376FC_UFS_SYNC_OPT_COALESCE_EXCL);
    env.checkTaskTagEqualsHwSlot = true;

    // 6a. Zero-write doSynchronizeCache() coalesced completely (0 HW sync commands!)
    CHECK(env.syncCmds == 0ULL);
    CHECK(dataWin->doSynchronizeCache() == kIOReturnSuccess);
    CHECK(env.syncCmds == 0ULL);
    CHECK(gGlobalUfsOwner->perfSyncCoalesced == 1ULL);

    // 6b. Write 1 block -> sync flushes to NAND (1 HW cmd), then 3 redundant back-to-back syncs coalesce (0 HW cmds!)
    std::vector<uint8_t> wblk(4096u, 0x5Bu);
    CHECK(runBlockIo(dataWin, kIODirectionOut, 10ULL * 8ULL, 8ULL, wblk.data(), wblk.size()) == kIOReturnSuccess);
    CHECK(!env.volatileCacheBlocks.empty());
    CHECK(dataWin->doSynchronizeCache() == kIOReturnSuccess);
    CHECK(env.syncCmds == 1ULL && env.volatileCacheBlocks.empty());
    for (int i = 0; i < 3; ++i) {
        CHECK(dataWin->doSynchronizeCache() == kIOReturnSuccess);
    }
    CHECK(env.syncCmds == 1ULL);
    CHECK(gGlobalUfsOwner->perfSyncCoalesced == 4ULL);

    // 6c. tb376fc_ufs_data_force_sync() NEVER coalesces (pre-reboot atomic safety!)
    CHECK(tb376fc_ufs_data_force_sync() == TB376FC_UFS_OK);
    CHECK(env.syncCmds == 2ULL);

    // 6d. Opt-in syncOptLevel=2 Held HW SYNCHRONIZE CACHE(10):
    //     - Pre-sync barrier drains active slots (syncPreDrainActiveCount == 0)
    //     - Sync thread sleeps non-spinning (perfSyncSleepSteps > 0)
    //     - Duplicate doSynchronizeCache() coalesces onto in-flight sync
    //     - Concurrent RO OS, SystemOS, and APFS Data READs complete while sync is held!
    //     - Concurrent WRITE(10) is STRICTLY BLOCKED until sync completes (writePreDrainActiveCount == 0)!
    {
        gGlobalUfsOwner->syncOptLevel = TB376FC_UFS_SYNC_OPT_COALESCE_CONC;
        std::vector<uint8_t> wblk2(4096u, 0x6Cu);
        CHECK(runBlockIo(dataWin, kIODirectionOut, 11ULL * 8ULL, 8ULL, wblk2.data(), wblk2.size()) == kIOReturnSuccess);
        {
            std::lock_guard<std::mutex> lk(env.envMtx);
            env.syncPreDrainActiveCount = 0u;
            env.writePreDrainActiveCount = 0u;
            env.readsCompletedDuringHeldSync = 0u;
            env.holdSyncUntilReleased = true;
            env.syncCurrentlyHeld = false;
        }
        const uint64_t syncsBefore = env.syncCmds;
        const uint64_t coalBefore = gGlobalUfsOwner->perfSyncCoalesced;

        std::atomic<IOReturn> s1Rc{kIOReturnError};
        std::thread s1([&]() {
            s1Rc.store(dataWin->doSynchronizeCache());
        });

        // Wait until HW sync is actively held in UTRLDBR
        {
            std::unique_lock<std::mutex> lk(env.envMtx);
            env.envCv.wait(lk, [&]() { return env.syncCurrentlyHeld; });
        }
        CHECK(env.syncPreDrainActiveCount == 0u);

        // Give s1 a few ms to pass spin iters and enter IOLockSleepDeadline non-spinning sleep
        std::this_thread::sleep_for(std::chrono::milliseconds(5));

        // Duplicate sync caller coalesces onto s1's in-flight sync!
        std::atomic<IOReturn> s2Rc{kIOReturnError};
        std::atomic<bool> s2Done{false};
        std::thread s2([&]() {
            s2Rc.store(dataWin->doSynchronizeCache());
            s2Done.store(true);
        });
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        CHECK(!s2Done.load()); // Waiting for s1 to finish!

        // Execute OS, SystemOS, and APFS Data READs concurrently while sync is HELD in flight!
        uint8_t roBuf[4096] = {};
        uint8_t sysBuf[4096] = {};
        uint8_t datBuf[4096] = {};
        CHECK(runBlockIo(wins[0], kIODirectionIn, 0ULL, 8ULL, roBuf, sizeof(roBuf)) == kIOReturnSuccess);
        CHECK(std::memcmp(roBuf, fx.osImg.data(), 4096u) == 0);
        CHECK(runBlockIo(wins[1], kIODirectionIn, 0ULL, 8ULL, sysBuf, sizeof(sysBuf)) == kIOReturnSuccess);
        CHECK(std::memcmp(sysBuf, fx.sysOsImg.data(), 4096u) == 0);
        CHECK(runBlockIo(dataWin, kIODirectionIn, 11ULL * 8ULL, 8ULL, datBuf, sizeof(datBuf)) == kIOReturnSuccess);
        CHECK(std::memcmp(datBuf, wblk2.data(), 4096u) == 0);
        CHECK(env.readsCompletedDuringHeldSync >= 3u);
        CHECK(gGlobalUfsOwner->perfReadsDuringSync >= 3ULL);
        CHECK(gGlobalUfsOwner->perfSyncSleepSteps > 0ULL);

        // Now start a WRITE(10) -> must strictly WAIT until held sync finishes!
        const uint64_t writesBefore = env.writeCmds;
        std::vector<uint8_t> wblk3(4096u, 0x7Du);
        std::atomic<IOReturn> w1Rc{kIOReturnError};
        std::atomic<bool> w1Done{false};
        std::thread w1([&]() {
            w1Rc.store(runBlockIo(dataWin, kIODirectionOut, 12ULL * 8ULL, 8ULL, wblk3.data(), wblk3.size()));
            w1Done.store(true);
        });
        std::this_thread::sleep_for(std::chrono::milliseconds(4));
        CHECK(!w1Done.load());
        {
            std::lock_guard<std::mutex> lk(env.envMtx);
            CHECK(env.writeCmds == writesBefore); // 0 writes issued while sync in flight!
            env.holdSyncUntilReleased = false;
        }

        s1.join();
        s2.join();
        w1.join();
        CHECK(s1Rc.load() == kIOReturnSuccess);
        CHECK(s2Rc.load() == kIOReturnSuccess);
        CHECK(w1Rc.load() == kIOReturnSuccess);
        CHECK(env.syncCmds == syncsBefore + 1ULL); // s2 coalesced onto s1!
        CHECK(gGlobalUfsOwner->perfSyncCoalesced == coalBefore + 1ULL);
        CHECK(env.writePreDrainActiveCount == 0u);
        CHECK(env.syncPreDrainActiveCount == 0u);
        CHECK(dataWin->doSynchronizeCache() == kIOReturnSuccess);
        CHECK(env.volatileCacheBlocks.empty());
    }

    // 6e. Kill-switches: syncOptLevel=0 (LEGACY, 0 coalesce) and syncOptLevel=1 (COALESCE_EXCL, blocks read during sync)
    {
        gGlobalUfsOwner->syncOptLevel = TB376FC_UFS_SYNC_OPT_LEGACY;
        const uint64_t s0 = env.syncCmds;
        CHECK(dataWin->doSynchronizeCache() == kIOReturnSuccess);
        CHECK(dataWin->doSynchronizeCache() == kIOReturnSuccess);
        CHECK(env.syncCmds == s0 + 2ULL);

        gGlobalUfsOwner->syncOptLevel = TB376FC_UFS_SYNC_OPT_COALESCE_EXCL;
        const uint64_t s1 = env.syncCmds;
        CHECK(dataWin->doSynchronizeCache() == kIOReturnSuccess);
        CHECK(env.syncCmds == s1); // Coalesced when 0 writes!

        std::vector<uint8_t> wblk4(4096u, 0x8Eu);
        CHECK(runBlockIo(dataWin, kIODirectionOut, 13ULL * 8ULL, 8ULL, wblk4.data(), wblk4.size()) == kIOReturnSuccess);
        {
            std::lock_guard<std::mutex> lk(env.envMtx);
            env.holdSyncUntilReleased = true;
            env.syncCurrentlyHeld = false;
        }
        std::thread syncTh([&]() { CHECK(dataWin->doSynchronizeCache() == kIOReturnSuccess); });
        {
            std::unique_lock<std::mutex> lk(env.envMtx);
            env.envCv.wait(lk, [&]() { return env.syncCurrentlyHeld; });
        }
        std::atomic<bool> rdDone{false};
        std::thread rdTh([&]() {
            uint8_t tmp[4096] = {};
            CHECK(runBlockIo(wins[0], kIODirectionIn, 0ULL, 8ULL, tmp, sizeof(tmp)) == kIOReturnSuccess);
            rdDone.store(true);
        });
        std::this_thread::sleep_for(std::chrono::milliseconds(4));
        CHECK(!rdDone.load()); // Exclusive sync mode blocks concurrent reads!
        {
            std::lock_guard<std::mutex> lk(env.envMtx);
            env.holdSyncUntilReleased = false;
        }
        syncTh.join();
        rdTh.join();
        CHECK(rdDone.load());
        gGlobalUfsOwner->syncOptLevel = TB376FC_UFS_SYNC_OPT_COALESCE_CONC;
    }

    teardown(&parent, wins, winCnt, dataWin);
}

void suite7MultiSlotCorruptionAndQuiesce() {
    SimUfsEnv env;
    ProvisionedFixture fx = provisionFixture(env);
    IOService parent;
    Tb376fcUfsRoPlatformOps ops = makeOps(&env);
    Tb376fcUfsRoConfig cfg{};
    cfg.trustedKey = gTrustedKey.data();
    cfg.osManifestHeader = fx.osVr.header544.data();
    cfg.shngext1Blob = fx.shngext1.data();
    cfg.shngext1Bytes = fx.shngext1.size();
    cfg.windowMask = TB376FC_UFS_WINDOW_OS;
    cfg.minimumGeneration = 1ULL;

    Tb376fcUfsWindowDevice *wins[2] = {};
    uint32_t winCnt = 0u;
    Tb376fcUfsDataWindowDevice *dataWin = nullptr;
    CHECK(tb376fc_ufs_create_host(&parent, &ops, simCacheClean, &cfg, false,
                                     nullptr, 0, nullptr, 0,
                                     wins, &winCnt, &dataWin, nullptr, nullptr) == TB376FC_UFS_OK);

    // Corrupt OS block 0 while 6 threads hammer multi-slot reads!
    env.nandBlocks[7000000ULL + 256ULL][99] ^= 0x5Au;
    env.injectBusyPollsOnAllReads = 15u;
    env.sleepInUdelayUs = 40u;

    std::atomic<bool> go{false};
    std::atomic<IOReturn> t0Rc{kIOReturnSuccess};
    std::vector<uint8_t> t0Buf(32u * 4096u, 0x66u);
    std::vector<std::thread> threads;

    threads.emplace_back([&]() {
        while (!go.load(std::memory_order_acquire)) std::this_thread::yield();
        uint64_t act = 999ULL;
        t0Rc.store(runBlockIo(wins[0], kIODirectionIn, 0ULL, 32ULL * 8ULL, t0Buf.data(), t0Buf.size(), &act));
        CHECK(act == 0ULL);
    });
    for (int t = 1; t < 6; ++t) {
        threads.emplace_back([&, t]() {
            while (!go.load(std::memory_order_acquire)) std::this_thread::yield();
            std::vector<uint8_t> buf(32u * 4096u, 0u);
            const uint64_t blk = 131ULL + static_cast<uint64_t>(t) * 8ULL;
            for (int i = 0; i < 4; ++i) {
                const IOReturn rc = runBlockIo(wins[0], kIODirectionIn, blk * 8ULL, 32ULL * 8ULL, buf.data(), buf.size());
                if (rc == kIOReturnSuccess) {
                    CHECK(std::memcmp(buf.data(), fx.osImg.data() + blk * 4096u, buf.size()) == 0);
                } else {
                    CHECK(rc == kIOReturnNotReady);
                    break;
                }
            }
        });
    }
    go.store(true, std::memory_order_release);
    for (auto &th : threads) th.join();

    CHECK(t0Rc.load() == kIOReturnNotPrivileged);
    CHECK(t0Buf[0] == 0x66u); // 0 unverified bytes leaked!
    CHECK(env.pendingMask == 0u);
    CHECK(!gGlobalUfsOwner->ctrl.online);
    CHECK(gGlobalUfsOwner->ctrl.integrityFailures == 1u);
    CHECK(!env.panicCalled);
    CHECK(gGlobalUfsOwner->hwInFlightMask == 0u && gGlobalUfsOwner->leasedMask == 0u);

    teardown(&parent, wins, winCnt, dataWin);
}

void suite8EightThreadMixedStressAndAhitIdle() {
    SimUfsEnv env;
    ProvisionedFixture fx = provisionFixture(env);
    IOService parent;
    Tb376fcUfsRoPlatformOps ops = makeOps(&env);
    Tb376fcUfsRoConfig cfg{};
    cfg.trustedKey = gTrustedKey.data();
    cfg.osManifestHeader = fx.osVr.header544.data();
    cfg.systemOsManifestHeader = fx.sysOsVr.header544.data();
    cfg.shngext1Blob = fx.shngext1.data();
    cfg.shngext1Bytes = fx.shngext1.size();
    cfg.windowMask = TB376FC_UFS_WINDOW_ALL;
    cfg.minimumGeneration = 1ULL;

    Tb376fcUfsWindowDevice *wins[2] = {};
    uint32_t winCnt = 0u;
    Tb376fcUfsDataWindowDevice *dataWin = nullptr;
    int dataRc = -1, fwRc = -1;
    CHECK(tb376fc_ufs_create_host(&parent, &ops, simCacheClean, &cfg, true,
                                     fx.shngdat1.data(), fx.shngdat1.size(),
                                     fx.shngfw01.data(), fx.shngfw01.size(),
                                     wins, &winCnt, &dataWin, &dataRc, &fwRc) == TB376FC_UFS_OK);

    // Realistic light latency on reads & syncs to exercise multi-slot interleaving + barrier draining
    env.checkTaskTagEqualsHwSlot = true;
    env.injectBusyPollsOnAllReads = 2u;
    env.injectBusyPollsOnSync = 56u; // Enters non-spinning IOLockSleepDeadline during sync!
    env.syncPreDrainActiveCount = 0u;
    env.writePreDrainActiveCount = 0u;

    std::atomic<bool> failed{false};

    // T0 & T1: Aligned & unaligned multi-chunk RO OS reads
    auto roReader = [&](int seed) {
        std::vector<uint8_t> buf(300u * 1024u);
        for (int iter = 0; iter < 12; ++iter) {
            const uint64_t secOff = static_cast<uint64_t>(((iter + seed * 5) * 73) % 600);
            const uint64_t secCnt = static_cast<uint64_t>(1 + (((iter + seed * 3) * 137) % 580));
            if (runBlockIo(wins[0], kIODirectionIn, secOff, secCnt, buf.data(), secCnt * 512u) != kIOReturnSuccess ||
                std::memcmp(buf.data(), fx.osImg.data() + secOff * 512u, secCnt * 512u) != 0) {
                failed.store(true);
                return;
            }
        }
    };
    std::thread t0(roReader, 0);
    std::thread t1(roReader, 1);

    // T2: Non-4K-tail SystemOS reads + full 1.5 MiB OS reads
    std::thread t2([&]() {
        std::vector<uint8_t> tail(fx.sysOsImg.size());
        std::vector<uint8_t> full(fx.osImg.size());
        for (int iter = 0; iter < 5; ++iter) {
            if (runBlockIo(wins[1], kIODirectionIn, 0ULL, 83ULL, tail.data(), tail.size()) != kIOReturnSuccess ||
                tail != fx.sysOsImg) {
                failed.store(true);
                return;
            }
            if (runBlockIo(wins[0], kIODirectionIn, 0ULL, full.size() / 512ULL, full.data(), full.size()) != kIOReturnSuccess ||
                full != fx.osImg) {
                failed.store(true);
                return;
            }
        }
    });

    // T3: Concurrent APFS Data reads (on static NXSB block 0)
    std::thread t3([&]() {
        uint8_t nxsbRead[4096] = {};
        for (int iter = 0; iter < 20; ++iter) {
            if (runBlockIo(dataWin, kIODirectionIn, 0ULL, 8ULL, nxsbRead, sizeof(nxsbRead)) != kIOReturnSuccess ||
                std::memcmp(nxsbRead + 32, "NXSB", 4u) != 0) {
                failed.store(true);
                return;
            }
        }
    });

    // T4: APFS Data aligned writes + sync + readback (blocks 16..31)
    std::thread t4([&]() {
        std::vector<uint8_t> wbuf(64u * 1024u);
        std::vector<uint8_t> rbuf(64u * 1024u);
        for (int iter = 0; iter < 10; ++iter) {
            for (size_t i = 0; i < wbuf.size(); ++i) wbuf[i] = static_cast<uint8_t>((iter * 31u + i) & 0xffu);
            if (runBlockIo(dataWin, kIODirectionOut, 16ULL * 8ULL, 16ULL * 8ULL, wbuf.data(), wbuf.size()) != kIOReturnSuccess ||
                dataWin->doSynchronizeCache() != kIOReturnSuccess ||
                runBlockIo(dataWin, kIODirectionIn, 16ULL * 8ULL, 16ULL * 8ULL, rbuf.data(), rbuf.size()) != kIOReturnSuccess ||
                rbuf != wbuf) {
                failed.store(true);
                return;
            }
        }
    });

    // T5: APFS Data sub-4K 512B unaligned RMW writes + readback (block 64, sectors +3..+5)
    std::thread t5([&]() {
        uint8_t subW[1536] = {};
        uint8_t subR[1536] = {};
        for (int iter = 0; iter < 10; ++iter) {
            for (size_t i = 0; i < sizeof(subW); ++i) subW[i] = static_cast<uint8_t>((iter * 17u + i + 0x33u) & 0xffu);
            if (runBlockIo(dataWin, kIODirectionOut, 64ULL * 8ULL + 3ULL, 3ULL, subW, sizeof(subW)) != kIOReturnSuccess ||
                runBlockIo(dataWin, kIODirectionIn, 64ULL * 8ULL + 3ULL, 3ULL, subR, sizeof(subR)) != kIOReturnSuccess ||
                std::memcmp(subR, subW, sizeof(subW)) != 0) {
                failed.store(true);
                return;
            }
        }
    });

    // T6: Redundant doSynchronizeCache() storm + forced pre-reboot sync
    std::thread t6([&]() {
        for (int iter = 0; iter < 16; ++iter) {
            if (dataWin->doSynchronizeCache() != kIOReturnSuccess) {
                failed.store(true);
                return;
            }
            if ((iter % 4) == 3 && tb376fc_ufs_data_force_sync() != TB376FC_UFS_OK) {
                failed.store(true);
                return;
            }
        }
    });

    // T7: Concurrent SHNGFW01 verified firmware reads
    std::thread t7([&]() {
        std::vector<uint8_t> fw(fx.fwBlob.size());
        for (int iter = 0; iter < 8; ++iter) {
            size_t sz = 0u;
            if (tb376fc_ufs_fw_read("wifi/big_fw.bin", fw.data(), fw.size(), &sz) != TB376FC_UFS_FW_OK ||
                sz != fx.fwBlob.size() || fw != fx.fwBlob) {
                failed.store(true);
                return;
            }
        }
    });

    t0.join(); t1.join(); t2.join(); t3.join();
    t4.join(); t5.join(); t6.join(); t7.join();

    CHECK(!failed.load());
    CHECK(env.writePreDrainActiveCount == 0u);
    CHECK(env.syncPreDrainActiveCount == 0u);
    CHECK(env.taskTagCollisionCount == 0u);
    // Strict idle invariant for AHIT H8 auto-hibernate & S2Idle!
    CHECK(env.pendingMask == 0u);
    CHECK(gGlobalUfsOwner->hwInFlightMask == 0u && gGlobalUfsOwner->leasedMask == 0u);
    CHECK(gGlobalUfsOwner->perfReadCmds > 0ULL && gGlobalUfsOwner->perfWriteCmds > 0ULL);
    CHECK(gGlobalUfsOwner->perfSyncHwCmds > 0ULL && gGlobalUfsOwner->perfSyncCoalesced > 0ULL);

    teardown(&parent, wins, winCnt, dataWin);
}

void suite9BusyRetryAndTaskTagInvariant() {
    // 9a. >300 concurrent reads while Slot 0 sync is held in opt-in mode=2 -> 0 Task Tag wrap collisions!
    {
        SimUfsEnv env;
        ProvisionedFixture fx = provisionFixture(env);
        IOService parent;
        Tb376fcUfsRoPlatformOps ops = makeOps(&env);
        Tb376fcUfsRoConfig cfg{};
        cfg.trustedKey = gTrustedKey.data();
        cfg.osManifestHeader = fx.osVr.header544.data();
        cfg.systemOsManifestHeader = fx.sysOsVr.header544.data();
        cfg.shngext1Blob = fx.shngext1.data();
        cfg.shngext1Bytes = fx.shngext1.size();
        cfg.windowMask = TB376FC_UFS_WINDOW_ALL;
        cfg.minimumGeneration = 1ULL;

        Tb376fcUfsWindowDevice *wins[2] = {};
        uint32_t winCnt = 0u;
        Tb376fcUfsDataWindowDevice *dataWin = nullptr;
        int dataRc = -1, fwRc = -1;
        CHECK(tb376fc_ufs_create_host(&parent, &ops, simCacheClean, &cfg, true,
                                         fx.shngdat1.data(), fx.shngdat1.size(),
                                         fx.shngfw01.data(), fx.shngfw01.size(),
                                         wins, &winCnt, &dataWin, &dataRc, &fwRc) == TB376FC_UFS_OK);
        env.checkTaskTagEqualsHwSlot = true;
        gGlobalUfsOwner->syncOptLevel = TB376FC_UFS_SYNC_OPT_COALESCE_CONC;

        std::vector<uint8_t> wblk(4096u, 0x41u);
        CHECK(runBlockIo(dataWin, kIODirectionOut, 20ULL * 8ULL, 8ULL, wblk.data(), wblk.size()) == kIOReturnSuccess);
        {
            std::lock_guard<std::mutex> lk(env.envMtx);
            env.holdSyncUntilReleased = true;
            env.syncCurrentlyHeld = false;
        }
        std::thread syncTh([&]() { CHECK(dataWin->doSynchronizeCache() == kIOReturnSuccess); });
        {
            std::unique_lock<std::mutex> lk(env.envMtx);
            env.envCv.wait(lk, [&]() { return env.syncCurrentlyHeld; });
        }
        // Issue 320 READ(10) commands (> 255!) while sync is held in Slot 0 -> 0 Task Tag collisions!
        uint8_t rd4k[4096] = {};
        for (int i = 0; i < 320; ++i) {
            CHECK(runBlockIo(wins[0], kIODirectionIn, 0ULL, 8ULL, rd4k, sizeof(rd4k)) == kIOReturnSuccess);
        }
        {
            std::lock_guard<std::mutex> lk(env.envMtx);
            env.holdSyncUntilReleased = false;
        }
        syncTh.join();
        CHECK(env.taskTagCollisionCount == 0u);
        gGlobalUfsOwner->syncOptLevel = TB376FC_UFS_SYNC_OPT_COALESCE_EXCL;

        // 9b. Transient SCSI BUSY (0x08) & TASK SET FULL (0x28) bounded retry on READ, WRITE, SYNC!
        env.injectScsiStatus = TB376FC_UFS_SCSI_STAT_BUSY;
        env.injectScsiStatusCount = 2u;
        CHECK(runBlockIo(wins[0], kIODirectionIn, 0ULL, 8ULL, rd4k, sizeof(rd4k)) == kIOReturnSuccess);
        CHECK(std::memcmp(rd4k, fx.osImg.data(), 4096u) == 0);
        CHECK(gGlobalUfsOwner->perfBusyRetries == 2ULL && gGlobalUfsOwner->ctrl.online);

        env.injectScsiStatus = TB376FC_UFS_SCSI_STAT_TASK_SET_FULL;
        env.injectScsiStatusCount = 2u;
        std::vector<uint8_t> wblk2(4096u, 0x99u);
        CHECK(runBlockIo(dataWin, kIODirectionOut, 21ULL * 8ULL, 8ULL, wblk2.data(), wblk2.size()) == kIOReturnSuccess);
        CHECK(gGlobalUfsOwner->perfBusyRetries == 4ULL && gGlobalUfsOwner->ctrl.online);

        env.injectScsiStatus = TB376FC_UFS_SCSI_STAT_BUSY;
        env.injectScsiStatusCount = 2u;
        CHECK(dataWin->doSynchronizeCache() == kIOReturnSuccess);
        CHECK(gGlobalUfsOwner->perfBusyRetries == 6ULL && env.volatileCacheBlocks.empty() && gGlobalUfsOwner->ctrl.online);

        // 9c. Persistent >3x BUSY exhausts retries and fails closed + quiesces!
        env.injectScsiStatus = TB376FC_UFS_SCSI_STAT_BUSY;
        env.injectScsiStatusCount = 10u;
        CHECK(runBlockIo(wins[0], kIODirectionIn, 0ULL, 8ULL, rd4k, sizeof(rd4k)) == kIOReturnIOError);
        CHECK(gGlobalUfsOwner->perfBusyRetries == 9ULL);
        CHECK(!gGlobalUfsOwner->ctrl.online);
        teardown(&parent, wins, winCnt, dataWin);
    }

    // 9d. CHECK CONDITION (0x02) NEVER retries — fails closed immediately!
    {
        SimUfsEnv env;
        ProvisionedFixture fx = provisionFixture(env);
        IOService parent;
        Tb376fcUfsRoPlatformOps ops = makeOps(&env);
        Tb376fcUfsRoConfig cfg{};
        cfg.trustedKey = gTrustedKey.data();
        cfg.osManifestHeader = fx.osVr.header544.data();
        cfg.shngext1Blob = fx.shngext1.data();
        cfg.shngext1Bytes = fx.shngext1.size();
        cfg.windowMask = TB376FC_UFS_WINDOW_OS;
        cfg.minimumGeneration = 1ULL;
        Tb376fcUfsWindowDevice *wins[2] = {};
        uint32_t winCnt = 0u;
        Tb376fcUfsDataWindowDevice *dataWin = nullptr;
        CHECK(tb376fc_ufs_create_host(&parent, &ops, simCacheClean, &cfg, false,
                                         nullptr, 0, nullptr, 0,
                                         wins, &winCnt, &dataWin, nullptr, nullptr) == TB376FC_UFS_OK);
        env.injectScsiStatus = 0x02u;
        env.injectScsiStatusCount = 1u;
        uint8_t rd4k[4096] = {};
        CHECK(runBlockIo(wins[0], kIODirectionIn, 0ULL, 8ULL, rd4k, sizeof(rd4k)) == kIOReturnIOError);
        CHECK(gGlobalUfsOwner->perfBusyRetries == 0ULL);
        CHECK(!gGlobalUfsOwner->ctrl.online);
        teardown(&parent, wins, winCnt, dataWin);
    }
}

void suite10FlushOrderingFallbackAndQuiesceGuards() {
    // 10a. Concurrent doSynchronizeCache() while exclusive WRITE is in flight (writeSeq == syncedWriteSeq)
    //      MUST wait for the writer and flush its write to NAND (never prematurely COALESCE_DONE!).
    {
        SimUfsEnv env;
        ProvisionedFixture fx = provisionFixture(env);
        IOService parent;
        Tb376fcUfsRoPlatformOps ops = makeOps(&env);
        Tb376fcUfsRoConfig cfg{};
        cfg.trustedKey = gTrustedKey.data();
        cfg.osManifestHeader = fx.osVr.header544.data();
        cfg.systemOsManifestHeader = fx.sysOsVr.header544.data();
        cfg.shngext1Blob = fx.shngext1.data();
        cfg.shngext1Bytes = fx.shngext1.size();
        cfg.windowMask = TB376FC_UFS_WINDOW_ALL;
        cfg.minimumGeneration = 1ULL;

        Tb376fcUfsWindowDevice *wins[2] = {};
        uint32_t winCnt = 0u;
        Tb376fcUfsDataWindowDevice *dataWin = nullptr;
        int dataRc = -1, fwRc = -1;
        CHECK(tb376fc_ufs_create_host(&parent, &ops, simCacheClean, &cfg, true,
                                         fx.shngdat1.data(), fx.shngdat1.size(),
                                         fx.shngfw01.data(), fx.shngfw01.size(),
                                         wins, &winCnt, &dataWin, &dataRc, &fwRc) == TB376FC_UFS_OK);

        // Start clean: writeSeq == syncedWriteSeq == 0
        CHECK(gGlobalUfsOwner->writeSeq == gGlobalUfsOwner->syncedWriteSeq);
        {
            std::lock_guard<std::mutex> lk(env.envMtx);
            env.holdWriteUntilReleased = true;
            env.writeCurrentlyHeld = false;
        }
        std::vector<uint8_t> wblk(4096u, 0x5Au);
        std::thread writerTh([&]() {
            CHECK(runBlockIo(dataWin, kIODirectionOut, 30ULL * 8ULL, 8ULL, wblk.data(), wblk.size()) == kIOReturnSuccess);
        });
        {
            std::unique_lock<std::mutex> lk(env.envMtx);
            env.envCv.wait(lk, [&]() { return env.writeCurrentlyHeld; });
        }
        std::atomic<bool> syncDone{false};
        std::thread syncTh([&]() {
            CHECK(dataWin->doSynchronizeCache() == kIOReturnSuccess);
            syncDone.store(true, std::memory_order_release);
        });
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
        // Sync MUST still be waiting on the active writer, NOT returned early as coalesced!
        CHECK(!syncDone.load(std::memory_order_acquire));
        {
            std::lock_guard<std::mutex> lk(env.envMtx);
            env.holdWriteUntilReleased = false;
        }
        writerTh.join();
        syncTh.join();
        CHECK(syncDone.load(std::memory_order_acquire));
        CHECK(env.syncCmds == 1ULL);
        CHECK(env.volatileCacheBlocks.empty());
        CHECK(gGlobalUfsOwner->syncedWriteSeq == gGlobalUfsOwner->writeSeq);

        // 10b. DataWindowDevice::stop() while a writer is in flight (with previously clean cache)
        //      MUST reject new writers, wait for the in-flight writer, AND flush its dirty data!
        {
            std::lock_guard<std::mutex> lk(env.envMtx);
            env.holdWriteUntilReleased = true;
            env.writeCurrentlyHeld = false;
        }
        std::vector<uint8_t> wblk2(4096u, 0xA5u);
        std::thread writerTh2([&]() {
            CHECK(runBlockIo(dataWin, kIODirectionOut, 31ULL * 8ULL, 8ULL, wblk2.data(), wblk2.size()) == kIOReturnSuccess);
        });
        {
            std::unique_lock<std::mutex> lk(env.envMtx);
            env.envCv.wait(lk, [&]() { return env.writeCurrentlyHeld; });
        }
        std::thread stopTh([&]() {
            dataWin->stop(&parent);
        });
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
        // Any new write arriving during stop() must be rejected immediately (online == false)
        std::vector<uint8_t> wblk3(4096u, 0xCCu);
        CHECK(runBlockIo(dataWin, kIODirectionOut, 32ULL * 8ULL, 8ULL, wblk3.data(), wblk3.size()) == kIOReturnNotReady);
        {
            std::lock_guard<std::mutex> lk(env.envMtx);
            env.holdWriteUntilReleased = false;
        }
        writerTh2.join();
        stopTh.join();
        // Writer 2's dirty block MUST have been flushed to NAND before stop() completed!
        CHECK(env.volatileCacheBlocks.empty());
        CHECK(env.syncCmds == 2ULL);
        CHECK(!gGlobalUfsOwner->dataWriteEnabled);

        dataWin->detach(&parent);
        dataWin->release();
        for (uint32_t i = 0u; i < winCnt; ++i) {
            wins[i]->stop(&parent);
            wins[i]->detach(&parent);
            wins[i]->release();
        }
    }

    // 10c. Low-memory shared fallback write buffer: short readBytes marks bufNeedsPreFlush BEFORE
    //      touching wVirt, and the next small 4K read flushes the ENTIRE sl.bufBytes (128 KiB)!
    {
        SimUfsEnv env;
        ProvisionedFixture fx = provisionFixture(env);
        env.failAllocBytesEq = 262144u;
        env.failAllocAfterCount = 3; // Only ctrlVirt, transferVirt, and 128K slots[0].bufVirt -> ufsWriteVirt == nullptr!
        IOService parent;
        Tb376fcUfsRoPlatformOps ops = makeOps(&env);
        Tb376fcUfsRoConfig cfg{};
        cfg.trustedKey = gTrustedKey.data();
        cfg.osManifestHeader = fx.osVr.header544.data();
        cfg.shngext1Blob = fx.shngext1.data();
        cfg.shngext1Bytes = fx.shngext1.size();
        cfg.windowMask = TB376FC_UFS_WINDOW_OS;
        cfg.minimumGeneration = 1ULL;

        Tb376fcUfsWindowDevice *wins[2] = {};
        uint32_t winCnt = 0u;
        Tb376fcUfsDataWindowDevice *dataWin = nullptr;
        int dataRc = -1, fwRc = -1;
        CHECK(tb376fc_ufs_create_host(&parent, &ops, simCacheClean, &cfg, true,
                                         fx.shngdat1.data(), fx.shngdat1.size(),
                                         nullptr, 0,
                                         wins, &winCnt, &dataWin, &dataRc, &fwRc) == TB376FC_UFS_OK);
        CHECK(gGlobalUfsOwner->ufsWriteVirt == nullptr);
        CHECK(gGlobalUfsOwner->slots[0].bufBytes == TB376FC_UFS_DATA_MAX_XFER_BYTES);
        CHECK(!gGlobalUfsOwner->slots[0].bufNeedsPreFlush);

        // Short readBytes dirties slots[0].bufVirt then fails -> bufNeedsPreFlush MUST be true!
        std::vector<uint8_t> w128(TB376FC_UFS_DATA_MAX_XFER_BYTES, 0x3Cu);
        CHECK(runBlockIo(dataWin, kIODirectionOut, 10ULL * 8ULL,
                         TB376FC_UFS_DATA_MAX_XFER_BLOCKS * 8ULL, w128.data(), w128.size(),
                         nullptr, -1, /*failReadShort=*/true) == kIOReturnIOError);
        CHECK(gGlobalUfsOwner->slots[0].bufNeedsPreFlush);

        // Next small 4 KiB read MUST clean-invalidate ALL 128 KiB (sl.bufBytes), not just 4 KiB!
        uint8_t rd4k[4096] = {};
        env.trace.clear();
        env.traceEnabled = true;
        CHECK(runBlockIo(wins[0], kIODirectionIn, 0ULL, 8ULL, rd4k, sizeof(rd4k)) == kIOReturnSuccess);
        env.traceEnabled = false;
        CHECK(!gGlobalUfsOwner->slots[0].bufNeedsPreFlush);
        CHECK(!env.trace.empty());
        CHECK(env.trace[0].kind == TraceEvt::CACHE_FLUSH &&
              env.trace[0].pa == gGlobalUfsOwner->slots[0].bufPhys &&
              env.trace[0].bytes == gGlobalUfsOwner->slots[0].bufBytes);
        teardown(&parent, wins, winCnt, dataWin);
    }

    // 10d. Timeout on in-flight READ quiesces hardware BEFORE waking barrier waiter (WRITE never rings UTRLDBR)!
    {
        SimUfsEnv env;
        ProvisionedFixture fx = provisionFixture(env);
        IOService parent;
        Tb376fcUfsRoPlatformOps ops = makeOps(&env);
        ops.slotTimeoutPolls = 16u;
        Tb376fcUfsRoConfig cfg{};
        cfg.trustedKey = gTrustedKey.data();
        cfg.osManifestHeader = fx.osVr.header544.data();
        cfg.shngext1Blob = fx.shngext1.data();
        cfg.shngext1Bytes = fx.shngext1.size();
        cfg.windowMask = TB376FC_UFS_WINDOW_OS;
        cfg.minimumGeneration = 1ULL;

        Tb376fcUfsWindowDevice *wins[2] = {};
        uint32_t winCnt = 0u;
        Tb376fcUfsDataWindowDevice *dataWin = nullptr;
        int dataRc = -1, fwRc = -1;
        CHECK(tb376fc_ufs_create_host(&parent, &ops, simCacheClean, &cfg, true,
                                         fx.shngdat1.data(), fx.shngdat1.size(),
                                         nullptr, 0,
                                         wins, &winCnt, &dataWin, &dataRc, &fwRc) == TB376FC_UFS_OK);

        env.forceNeverComplete = true;
        env.sleepInUdelayUs = 500u;
        uint8_t rd4k[4096] = {};
        std::vector<uint8_t> wblk(4096u, 0x7Eu);
        std::thread rdTh([&]() {
            CHECK(runBlockIo(wins[0], kIODirectionIn, 0ULL, 8ULL, rd4k, sizeof(rd4k)) == kIOReturnTimeout);
        });
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        std::thread wrTh([&]() {
            CHECK(runBlockIo(dataWin, kIODirectionOut, 25ULL * 8ULL, 8ULL, wblk.data(), wblk.size()) == kIOReturnNotReady);
        });
        rdTh.join();
        wrTh.join();
        CHECK(!env.sawDbrRingWhileNeverComplete);
        CHECK(env.writeCmds == 0ULL);
        CHECK(env.pendingMask == 0u);
        CHECK(!gGlobalUfsOwner->ctrl.online);
        CHECK(gGlobalUfsOwner->ctrl.readFailures == 1u);
        teardown(&parent, wins, winCnt, dataWin);
    }

    // 10e. syncOptLevel == 2 (COALESCE_CONC) BUSY retry re-drains concurrent readers before re-ringing SYNC!
    {
        SimUfsEnv env;
        ProvisionedFixture fx = provisionFixture(env);
        IOService parent;
        Tb376fcUfsRoPlatformOps ops = makeOps(&env);
        Tb376fcUfsRoConfig cfg{};
        cfg.trustedKey = gTrustedKey.data();
        cfg.osManifestHeader = fx.osVr.header544.data();
        cfg.shngext1Blob = fx.shngext1.data();
        cfg.shngext1Bytes = fx.shngext1.size();
        cfg.windowMask = TB376FC_UFS_WINDOW_OS;
        cfg.minimumGeneration = 1ULL;

        Tb376fcUfsWindowDevice *wins[2] = {};
        uint32_t winCnt = 0u;
        Tb376fcUfsDataWindowDevice *dataWin = nullptr;
        int dataRc = -1, fwRc = -1;
        CHECK(tb376fc_ufs_create_host(&parent, &ops, simCacheClean, &cfg, true,
                                         fx.shngdat1.data(), fx.shngdat1.size(),
                                         nullptr, 0,
                                         wins, &winCnt, &dataWin, &dataRc, &fwRc) == TB376FC_UFS_OK);

        gGlobalUfsOwner->syncOptLevel = TB376FC_UFS_SYNC_OPT_COALESCE_CONC;
        std::vector<uint8_t> wblk(4096u, 0x66u);
        CHECK(runBlockIo(dataWin, kIODirectionOut, 40ULL * 8ULL, 8ULL, wblk.data(), wblk.size()) == kIOReturnSuccess);

        {
            std::lock_guard<std::mutex> lk(env.envMtx);
            env.holdSyncUntilReleased = true;
            env.syncCurrentlyHeld = false;
            env.injectScsiStatus = TB376FC_UFS_SCSI_STAT_BUSY;
            env.injectScsiStatusCount = 1u;
            env.injectScsiStatusOnSyncOnly = true;
            env.injectBusyPollsOnAllReads = 3u;
        }
        std::atomic<bool> stopReaders{false};
        std::thread syncTh([&]() {
            CHECK(dataWin->doSynchronizeCache() == kIOReturnSuccess);
            stopReaders.store(true, std::memory_order_release);
        });
        {
            std::unique_lock<std::mutex> lk(env.envMtx);
            env.envCv.wait(lk, [&]() { return env.syncCurrentlyHeld; });
        }
        std::thread readerTh([&]() {
            uint8_t rbuf[4096] = {};
            while (!stopReaders.load(std::memory_order_acquire)) {
                CHECK(runBlockIo(wins[0], kIODirectionIn, 0ULL, 8ULL, rbuf, sizeof(rbuf)) == kIOReturnSuccess);
            }
        });
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        {
            std::lock_guard<std::mutex> lk(env.envMtx);
            env.holdSyncUntilReleased = false;
        }
        syncTh.join();
        readerTh.join();
        CHECK(env.syncPreDrainActiveCount == 0u);
        CHECK(gGlobalUfsOwner->perfBusyRetries == 1ULL);
        CHECK(env.volatileCacheBlocks.empty());
        teardown(&parent, wins, winCnt, dataWin);
    }
}

}  // namespace

int main() {
    initCryptoKey();
    suite1PureHelpers();
    suite2FastReadAndPipelining();
    suite3ZeroPreZeroAndCacheOrder();
    suite4AdaptivePollAndErrorQuiesce();
    suite5MultiSlotAndParallelSha256();
    suite6SyncCoalesceAndConcurrentReadDuringSync();
    suite7MultiSlotCorruptionAndQuiesce();
    suite8EightThreadMixedStressAndAhitIdle();
    suite9BusyRetryAndTaskTagInvariant();
    suite10FlushOrderingFallbackAndQuiesceGuards();
    EVP_PKEY_free(gPrivKey);
    std::printf("[tb376fc-ufs-test] PASS: 10/10 suites (%u assertions) — QD=8 TaskTag==hwSlot, 128B UTRD isolation, unlocked SHA-256, sync-coalesce + BUSY retry, full-slot preflush, barrier-safe stop/timeout & 8-thread stress!\n",
                gAsserts.load());
    return 0;
}
