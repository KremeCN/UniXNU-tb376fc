// SPDX-License-Identifier: BSD-2-Clause-Patent
// Full N3-hardened VerifiedRoot provider bridge for Tb376fcUfsWindowDevice + IOService epoch sync.
#include <IOKit/IOBSD.h>
#include <IOKit/IOLib.h>
#include <IOKit/IORegistryEntry.h>
#include <IOKit/IOService.h>
#include <kern/clock.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSIterator.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/crypto/sha2.h>
#include <sys/param.h>
#include <sys/types.h>

#ifndef TB376FC_EXPECTED_UFS_WINDOWS
#define TB376FC_EXPECTED_UFS_WINDOWS 1u
#endif

extern "C" {
extern uint64_t m4_storage_epoch_snapshot(void);
extern bool m4_ufs_storage_registered(void);
extern int native_ufs_block_authenticates(IOService *provider, const char *uuid, uint8_t *manifestDigest);
extern volatile uint32_t tb376fc_ufs_ro_windows_published;
extern volatile int tb376fc_ufs_ro_status;

volatile uint32_t native_verified_block_root_device = 0;
volatile uint32_t native_verified_block_root_media_matches = 0;
volatile uint32_t native_verified_block_root_provider_depth = 0;
volatile uint32_t native_verified_block_root_uuid_match = 0;
volatile uint32_t native_verified_block_wrong_uuid_refused = 0;
char native_verified_block_root_uuid[37] = {};

int native_verified_block_root_authorized(dev_t device);
int native_verified_block_manifest_sha384(dev_t device, const char *uuid, uint8_t digest[48]);
int native_verified_block_volume_device(const char *uuid, dev_t *device, char *path, size_t size);
}

static int verifiedVolumeQuery(dev_t device, const char *expectedUUID, uint8_t *manifestDigest)
{
    native_verified_block_root_device = static_cast<uint32_t>(device);
    native_verified_block_root_media_matches = 0;
    native_verified_block_root_provider_depth = 0;
    native_verified_block_root_uuid_match = 0;
    native_verified_block_wrong_uuid_refused = 0;
    bzero(native_verified_block_root_uuid, sizeof(native_verified_block_root_uuid));

    OSDictionary *matching = IOService::serviceMatching("IOMedia");
    OSDictionary *properties = OSDictionary::withCapacity(2);
    OSNumber *mjr = OSNumber::withNumber(static_cast<unsigned>(major(static_cast<uint32_t>(device))), 32);
    OSNumber *mnr = OSNumber::withNumber(static_cast<unsigned>(minor(static_cast<uint32_t>(device))), 32);
    if (!matching || !properties || !mjr || !mnr) {
        OSSafeReleaseNULL(mnr); OSSafeReleaseNULL(mjr);
        OSSafeReleaseNULL(properties); OSSafeReleaseNULL(matching);
        return 0;
    }
    bool ready = properties->setObject(kIOBSDMajorKey, mjr) &&
                 properties->setObject(kIOBSDMinorKey, mnr) &&
                 matching->setObject("IOPropertyMatch", properties);
    mnr->release(); mjr->release(); properties->release();
    OSIterator *iterator = ready ? IOService::getMatchingServices(matching) : nullptr;
    matching->release();
    if (!iterator) return 0;

    bool authenticated = false;
    unsigned matches = 0, depth = 0;
    while (OSObject *object = iterator->getNextObject()) {
        IOService *media = OSDynamicCast(IOService, object);
        if (!media) continue;
        if (++matches != 1) { authenticated = false; break; }
        if (media->isInactive() || !(media->getState() & kIOServiceRegisteredState)) {
            authenticated = false;
            break;
        }
        OSDictionary *snapshot = media->dictionaryWithProperties();
        if (!snapshot) { authenticated = false; break; }
        OSString *uuid = OSDynamicCast(OSString, snapshot->getObject("UUID"));
        if (!uuid || uuid->getLength() != 36 ||
            (expectedUUID && strcmp(expectedUUID, uuid->getCStringNoCopy()))) {
            snapshot->release();
            continue;
        }
        char uuidCopy[37] = {};
        strlcpy(uuidCopy, uuid->getCStringNoCopy(), sizeof(uuidCopy));
        snapshot->release();
        strlcpy(native_verified_block_root_uuid, uuidCopy, sizeof(native_verified_block_root_uuid));

        for (IOService *provider = media; provider && depth < 64; provider = provider->getProvider()) {
            ++depth;
            int ufs = native_ufs_block_authenticates(provider, uuidCopy, manifestDigest);
            if (ufs < 0) continue;
            if (provider->isInactive() || !(provider->getState() & kIOServiceRegisteredState)) {
                authenticated = false;
                break;
            }
            authenticated = (ufs == 1);
            native_verified_block_root_uuid_match = authenticated;
            char wrong[37] = {};
            strlcpy(wrong, uuidCopy, sizeof(wrong));
            wrong[0] ^= 1;
            native_verified_block_wrong_uuid_refused = (native_ufs_block_authenticates(provider, wrong, nullptr) == 0);
            if (!native_verified_block_wrong_uuid_refused) authenticated = false;
            break;
        }
    }
    bool iterValid = iterator->isValid();
    iterator->release();
    native_verified_block_root_media_matches = matches;
    native_verified_block_root_provider_depth = depth;
    if (!iterValid || !authenticated || matches != 1) {
        if (manifestDigest) bzero(manifestDigest, SHA384_DIGEST_LENGTH);
        return 0;
    }
    return 1;
}

extern "C" int native_verified_block_root_authorized(dev_t device)
{
    return verifiedVolumeQuery(device, nullptr, nullptr);
}

extern "C" int native_verified_block_manifest_sha384(dev_t device, const char *uuid, uint8_t digest[48])
{
    if (!digest) return 0;
    bzero(digest, SHA384_DIGEST_LENGTH);
    if (!uuid || strlen(uuid) != 36) return 0;
    return verifiedVolumeQuery(device, uuid, digest);
}

static bool collectReadyUfsWindows(uint64_t deadline, OSArray **outInstances)
{
    *outInstances = nullptr;
    OSArray *collected = OSArray::withCapacity(4);
    if (!collected) return false;
    while (mach_absolute_time() < deadline) {
        if (m4_ufs_storage_registered() &&
            __atomic_load_n(&tb376fc_ufs_ro_status, __ATOMIC_ACQUIRE) == 0 &&
            __atomic_load_n(&tb376fc_ufs_ro_windows_published, __ATOMIC_ACQUIRE) == TB376FC_EXPECTED_UFS_WINDOWS) {
            OSDictionary *match = IOService::serviceMatching("Tb376fcUfsWindowDevice");
            OSIterator *iter = match ? IOService::getMatchingServices(match) : nullptr;
            OSSafeReleaseNULL(match);
            if (iter) {
                collected->flushCollection();
                bool ok = true;
                while (OSObject *obj = iter->getNextObject()) {
                    IOService *svc = OSDynamicCast(IOService, obj);
                    if (!svc || svc->isInactive() || !(svc->getState() & kIOServiceRegisteredState)) {
                        ok = false;
                        break;
                    }
                    if (!collected->setObject(svc)) { ok = false; break; }
                }
                bool valid = iter->isValid();
                iter->release();
                if (valid && ok && collected->getCount() == TB376FC_EXPECTED_UFS_WINDOWS) {
                    *outInstances = collected;
                    return true;
                }
            }
        }
        IOSleep(1);
    }
    collected->release();
    return false;
}

static bool validateUfsWindowsActive(OSArray *instances, const char *uuid)
{
    if (!instances || instances->getCount() != TB376FC_EXPECTED_UFS_WINDOWS) return false;
    unsigned targetHits = 0;
    for (unsigned i = 0; i < instances->getCount(); ++i) {
        IOService *svc = OSDynamicCast(IOService, instances->getObject(i));
        if (!svc || !svc->metaCast("Tb376fcUfsWindowDevice") ||
            svc->isInactive() || !(svc->getState() & kIOServiceRegisteredState)) {
            return false;
        }
        int auth = native_ufs_block_authenticates(svc, uuid, nullptr);
        if (auth < 0) return false;
        if (auth == 1) ++targetHits;
    }
    return targetHits == 1u;
}

static bool waitTargetDescendantReady(OSArray *instances, const char *uuid, size_t pathSize, uint64_t deadline)
{
    IOService *targetWin = nullptr;
    for (unsigned i = 0; i < instances->getCount(); ++i) {
        IOService *win = OSDynamicCast(IOService, instances->getObject(i));
        if (!win || win->isInactive() || !(win->getState() & kIOServiceRegisteredState)) return false;
        int auth = native_ufs_block_authenticates(win, uuid, nullptr);
        if (auth < 0) return false;
        if (auth == 1) {
            if (targetWin) return false;
            targetWin = win;
        }
    }
    if (!targetWin) return false;

    while (mach_absolute_time() < deadline && !targetWin->isInactive() &&
           native_ufs_block_authenticates(targetWin, uuid, nullptr) == 1) {
        IORegistryIterator *children = IORegistryIterator::iterateOver(targetWin, gIOServicePlane, kIORegistryIterateRecursively);
        if (!children) return false;
        bool ready = false;
        while (IORegistryEntry *entry = children->getNextObject()) {
            IOService *media = OSDynamicCast(IOService, entry);
            if (!media || !media->metaCast("IOMedia") || media->isInactive() ||
                !(media->getState() & kIOServiceRegisteredState)) continue;
            OSDictionary *snapshot = media->dictionaryWithProperties();
            if (!snapshot) { children->release(); return false; }
            OSString *identity = OSDynamicCast(OSString, snapshot->getObject("UUID"));
            OSString *name = OSDynamicCast(OSString, snapshot->getObject(kIOBSDNameKey));
            OSNumber *mjr = OSDynamicCast(OSNumber, snapshot->getObject(kIOBSDMajorKey));
            OSNumber *mnr = OSDynamicCast(OSNumber, snapshot->getObject(kIOBSDMinorKey));
            ready = identity && identity->getLength() == 36 &&
                    !strcmp(identity->getCStringNoCopy(), uuid) && name && mjr && mnr &&
                    name->getLength() && name->getLength() < 58 && name->getLength() < pathSize - 6 &&
                    mjr->unsigned64BitValue() <= 255 && mnr->unsigned64BitValue() <= 0xffffff &&
                    static_cast<dev_t>(makedev(mjr->unsigned32BitValue(), mnr->unsigned32BitValue())) != NODEV;
            snapshot->release();
            if (ready) break;
        }
        bool valid = children->isValid();
        children->release();
        if (valid && ready) return mach_absolute_time() < deadline && !targetWin->isInactive();
        IOSleep(1);
    }
    return false;
}

extern "C" int native_verified_block_volume_device(const char *uuid, dev_t *device, char *path, size_t size)
{
    if (!uuid || !device || !path || size < 6 || strlen(uuid) != 36) return 0;
    *device = NODEV;
    path[0] = 0;

    uint64_t deadline = 0;
    clock_interval_to_deadline(30000, kMillisecondScale, &deadline);
    OSArray *instances = nullptr;
    if (!collectReadyUfsWindows(deadline, &instances)) return 0;
    if (!waitTargetDescendantReady(instances, uuid, size, deadline)) {
        instances->release();
        return 0;
    }

    dev_t candidate = NODEV;
    char candidatePath[64] = {};
    for (;;) {
        if (mach_absolute_time() >= deadline) { instances->release(); return 0; }
        uint64_t auditEpoch = m4_storage_epoch_snapshot();
        if (auditEpoch == UINT64_MAX) { IOSleep(1); continue; }
        if (!validateUfsWindowsActive(instances, uuid)) { instances->release(); return 0; }

        OSDictionary *matching = IOService::serviceMatching("IOMedia");
        OSDictionary *properties = OSDictionary::withCapacity(1);
        OSString *wanted = OSString::withCString(uuid);
        if (!matching || !properties || !wanted) {
            OSSafeReleaseNULL(wanted); OSSafeReleaseNULL(properties); OSSafeReleaseNULL(matching);
            instances->release();
            return 0;
        }
        bool ready = properties->setObject("UUID", wanted) && matching->setObject("IOPropertyMatch", properties);
        wanted->release(); properties->release();
        OSIterator *iterator = ready ? IOService::getMatchingServices(matching) : nullptr;
        matching->release();
        if (!iterator) { instances->release(); return 0; }

        unsigned matches = 0;
        bool authenticated = false;
        candidate = NODEV;
        bzero(candidatePath, sizeof(candidatePath));
        while (OSObject *object = iterator->getNextObject()) {
            IOService *media = OSDynamicCast(IOService, object);
            if (!media) continue;
            if (++matches != 1) { authenticated = false; break; }
            OSDictionary *snapshot = media->dictionaryWithProperties();
            if (!snapshot) { iterator->release(); instances->release(); return 0; }
            OSString *identity = OSDynamicCast(OSString, snapshot->getObject("UUID"));
            OSString *name = OSDynamicCast(OSString, snapshot->getObject(kIOBSDNameKey));
            OSNumber *mjr = OSDynamicCast(OSNumber, snapshot->getObject(kIOBSDMajorKey));
            OSNumber *mnr = OSDynamicCast(OSNumber, snapshot->getObject(kIOBSDMinorKey));
            if (identity && identity->getLength() == 36 &&
                !strcmp(identity->getCStringNoCopy(), uuid) && name && mjr && mnr &&
                name->getLength() && name->getLength() < sizeof(candidatePath) - 6 &&
                name->getLength() < size - 6 &&
                mjr->unsigned64BitValue() <= 255 && mnr->unsigned64BitValue() <= 0xffffff) {
                candidate = static_cast<dev_t>(makedev(mjr->unsigned32BitValue(), mnr->unsigned32BitValue()));
                if (native_verified_block_root_authorized(candidate)) {
                    snprintf(candidatePath, sizeof(candidatePath), "/dev/%s", name->getCStringNoCopy());
                    authenticated = true;
                }
            }
            snapshot->release();
        }
        bool iterValid = iterator->isValid();
        iterator->release();
        if (!iterValid || !authenticated || matches != 1 || mach_absolute_time() >= deadline ||
            !validateUfsWindowsActive(instances, uuid)) {
            instances->release();
            return 0;
        }
        if (m4_storage_epoch_snapshot() == auditEpoch) break;
        IOSleep(1);
    }

    instances->release();
    *device = candidate;
    strlcpy(path, candidatePath, size);
    return 1;
}
