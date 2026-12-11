// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (TB376FC / SM8735P) — IOAudio2 Output Device (Tb376fcAudio2Device)
// Full VirtualAudio/CoreAudio Speaker integration: UID="Speaker", Q32.32 48 kHz rates,
// signed Q32.32 [-60..0 dB] volume range map, OSBoolean Mute, 122,880 B KernelUserShared PCM ring,
// base 40 B IOAudio2EngineStatus (slot 174/182), and PAC-verified UserClient control overrides
// (slots 140, 169, 170, 183, 188, 189, 190, 193).
// Strictly -mgeneral-regs-only, 0 FP/SIMD, 0 dc zva, late OSMetaClass registration (0 __mod_init_func).
#include "Tb376fcAudioInternal.h"
#include "Tb376fcStandbyAudioPower.h"

#if !defined(TB376FC_AUDIO_HOST_TEST) || !TB376FC_AUDIO_HOST_TEST
#include "Tb376fcIoAudio2Abi.h"
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <kern/clock.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>

extern "C" {
extern int  task_pid(task_t task);
extern int  proc_selfpid(void);
extern void proc_name(int pid, char *buf, int size);
extern void tb376fc_dp_audio_note_speaker_uc(uint32_t type, int rc, int pid, const char *procName);
}

namespace {

using namespace tb376fc_audio_detail;

static void setDictU32(OSDictionary *d, const char *k, uint32_t v) {
    if (!d || !k) return;
    if (OSNumber *n = OSNumber::withNumber(static_cast<unsigned long long>(v), 32u)) {
        d->setObject(k, n);
        n->release();
    }
}

static void setDictU64(OSDictionary *d, const char *k, uint64_t v) {
    if (!d || !k) return;
    if (OSNumber *n = OSNumber::withNumber(static_cast<unsigned long long>(v), 64u)) {
        d->setObject(k, n);
        n->release();
    }
}

static void setDictStr(OSDictionary *d, const char *k, const char *v) {
    if (!d || !k || !v) return;
    if (OSString *s = OSString::withCString(v)) {
        d->setObject(k, s);
        s->release();
    }
}

static uint64_t rdLe64Ptr(const void *p) {
    const volatile uint8_t *b = static_cast<const volatile uint8_t *>(p);
    const uint64_t lo = static_cast<uint64_t>(rdLe32(b));
    const uint64_t hi = static_cast<uint64_t>(rdLe32(b + 4u));
    return lo | (hi << 32);
}

static bool isSupportedRate48k(uint64_t rawRate) {
    return (rawRate == TB376FC_AUDIO_RATE_48K_Q32_32) ||
           (rawRate == TB376FC_AUDIO_RATE_48K_IEEE_F64);
}

}  // namespace

class Tb376fcAudio2Device : public IOAudio2Device {
    OSDeclareDefaultStructors(Tb376fcAudio2Device)
private:
    IOLock *fStateLock;
    IOBufferMemoryDescriptor *fPcmMem;
    volatile Tb376fcAudioIoAudio2EngineStatus *fEngineStatus;
    Tb376fcAudioPcmRing fPcmRing;
    Tb376fcAudioDspLimiter fLimiter;
    uint64_t fTimestampSeed;
    uint64_t fNonZeroFrames;
    uint32_t fVolumePct;
    uint32_t fMapStreamLogs;
    uint32_t fSetCtrlLogs;
    bool fUserMuted;
    bool fEngineStarted;
    bool fStreamActive;

    void publishControlsLocked(void);
    void publishAudioPropertiesLocked(void);

public:
    bool init(OSDictionary *properties = nullptr) override;
    void free() override;
    IOReturn setProperties(OSObject *properties) override;
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type,
                           OSDictionary *properties, IOUserClient **handler) override;
    IOReturn startIOEngine() override;
    IOReturn stopIOEngine() override;
    IOReturn setControlValue(UInt32 controlID, UInt32 value, UInt32 *outValue) override;
    IOReturn _ioa2SetNominalSampleRate_02615(const void *rateData, size_t rateSize) override;
    IOReturn _ioa2SetStreamCurrentFormat_0179e(UInt32 streamID, const void *fmtData, size_t fmtSize) override;
    IOReturn setStreamActive(UInt32 streamID, UInt32 active) override;
    IOReturn _ioa2ClientMemoryForStream_0c914(UInt32 streamID, IOOptionBits *options,
                                              IOMemoryDescriptor **memory) override;
};

OSDefineMetaClassAndStructors(Tb376fcAudio2Device, IOAudio2Device)
static_assert(sizeof(Tb376fcAudio2Device) > TB376FC_AUDIO_IOAUDIO2_DEV_SIZE,
              "Tb376fcAudio2Device must extend 0xe8 IOAudio2Device base");
static_assert(sizeof(Tb376fcAudioIoAudio2EngineStatus) == TB376FC_AUDIO_ENGINE_STATUS_BYTES,
              "IOAudio2EngineStatus must be exact 40 bytes (5 x uint64_t)");

bool Tb376fcAudio2Device::init(OSDictionary *properties) {
    if (!IOAudio2Device::init(properties)) return false;
    fStateLock = IOLockAlloc();
    if (!fStateLock) return false;
    fPcmMem = nullptr;
    fEngineStatus = nullptr;
    zeroMem(&fPcmRing, sizeof(fPcmRing));
    tb376fc_audio_dsp_init(&fLimiter, TB376FC_AUDIO_DEFAULT_RAMP_FRAMES);
    fTimestampSeed = 1ull;
    fNonZeroFrames = 0ull;
    fVolumePct = TB376FC_AUDIO_DEFAULT_VOL_PCT; /* 75 -> -15 dB slider default */
    fMapStreamLogs = 0u;
    fSetCtrlLogs = 0u;
    fUserMuted = false;
    fEngineStarted = false;
    fStreamActive = true;
    return true;
}

void Tb376fcAudio2Device::free() {
    tb376fc_audio_runtime_attach_status(nullptr, nullptr);
    tb376fc_audio_runtime_attach_ring(nullptr, nullptr, TB376FC_AUDIO_FMT_S32_LE);
    fEngineStatus = nullptr;
    OSSafeReleaseNULL(fPcmMem);
    if (fStateLock) {
        IOLockFree(fStateLock);
        fStateLock = nullptr;
    }
    IOAudio2Device::free();
}

void Tb376fcAudio2Device::publishControlsLocked(void) {
    OSArray *ctrls = OSArray::withCapacity(2u);
    OSDictionary *vol = OSDictionary::withCapacity(12u);
    OSDictionary *mute = OSDictionary::withCapacity(9u);
    OSArray *rangeMap = OSArray::withCapacity(1u);
    OSDictionary *range0 = OSDictionary::withCapacity(4u);

    if (ctrls && vol && mute && rangeMap && range0) {
        /* Exact 24A446 IOAudio2LevelControl range map: [0..100] -> [-60.0 dB .. 0.0 dB] signed Q32.32 */
        setDictU32(range0, "start int value", 0u);
        setDictU64(range0, "start db value", TB376FC_AUDIO_VOL_MIN_DB_Q32_32);
        setDictU32(range0, "integer steps", 100u);
        setDictU64(range0, "db per step", TB376FC_AUDIO_VOL_STEP_DB_Q32_32);
        rangeMap->setObject(range0);

        setDictU32(vol, "control ID", 1u);
        setDictU32(vol, "base class", 0x6c65766cu); /* 'levl' */
        setDictU32(vol, "class", 0x766c6d65u);      /* 'vlme' */
        setDictU32(vol, "scope", 0x6f757470u);      /* 'outp' */
        setDictU32(vol, "element", 0u);
        vol->setObject("read only", kOSBooleanFalse);
        setDictU32(vol, "variant", 0u);
        setDictStr(vol, "name", "Volume");
        setDictU32(vol, "minimum value", 0u);
        setDictU32(vol, "maximum value", 100u);
        setDictU32(vol, "value", fVolumePct);
        setDictU32(vol, "transfer function", 0u);
        vol->setObject("range map", rangeMap);

        /* Exact 24A446 IOAudio2BooleanControl Mute: OSBoolean value (NOT muted at boot!) */
        setDictU32(mute, "control ID", 2u);
        setDictU32(mute, "base class", 0x746f676cu); /* 'togl' */
        setDictU32(mute, "class", 0x6d757465u);      /* 'mute' */
        setDictU32(mute, "scope", 0x6f757470u);      /* 'outp' */
        setDictU32(mute, "element", 0u);
        mute->setObject("read only", kOSBooleanFalse);
        setDictU32(mute, "variant", 0u);
        setDictStr(mute, "name", "Mute");
        mute->setObject("value", fUserMuted ? kOSBooleanTrue : kOSBooleanFalse);

        ctrls->setObject(vol);
        ctrls->setObject(mute);
        setProperty("controls", ctrls);
    }

    OSSafeReleaseNULL(range0);
    OSSafeReleaseNULL(rangeMap);
    OSSafeReleaseNULL(mute);
    OSSafeReleaseNULL(vol);
    OSSafeReleaseNULL(ctrls);
}

void Tb376fcAudio2Device::publishAudioPropertiesLocked(void) {
    /* Exact VirtualAudio.plugin DeviceFactory.cpp ("Speaker" -> Device_Speaker_Aspen) & CoreAudio keys */
    setProperty("IOAudio2", kOSBooleanTrue);
    setProperty("device name", "Speaker");
    setProperty("device manufacturer", "Apple Inc.");
    setProperty("device UID", "Speaker");
    setProperty("model UID", "Speaker");
    setProperty("transport type", 0x626c746eu, 32u); /* 'bltn' Built-In */
    setProperty("is private", kOSBooleanFalse);
    setProperty("clock domain", 1ull, 32u);
    setProperty("sample rate", TB376FC_AUDIO_RATE_48K_Q32_32, 64u);
    setProperty("io buffer frame size", static_cast<uint64_t>(TB376FC_AUDIO_IO_BUFFER_FRAMES), 32u);
    setProperty("output safety offset", static_cast<uint64_t>(TB376FC_AUDIO_OUTPUT_SAFETY_OFFSET), 32u);
    setProperty("output latency", static_cast<uint64_t>(TB376FC_T4_AUDIO_OUTPUT_LATENCY), 32u);

    OSDictionary *curFmt = OSDictionary::withCapacity(9u);
    OSDictionary *availFmt = OSDictionary::withCapacity(10u);
    OSArray *availFmts = OSArray::withCapacity(1u);
    OSDictionary *stream = OSDictionary::withCapacity(7u);
    OSArray *streams = OSArray::withCapacity(1u);
    if (curFmt && availFmt && availFmts && stream && streams) {
        /* 4-ch 32-bit signed packed LPCM @ 48 kHz (Q32.32), matching J820AP enabledChannels=0x0f & SPF TDM-4 */
        setDictU64(curFmt, "sample rate", TB376FC_AUDIO_RATE_48K_Q32_32);
        setDictU32(curFmt, "format ID", 0x6c70636du); /* 'lpcm' */
        setDictU32(curFmt, "format flags", 0x0000000cu); /* SignedInteger | Packed */
        setDictU32(curFmt, "bytes per packet", TB376FC_AUDIO_FRAME_BYTES_TDM32);
        setDictU32(curFmt, "frames per packet", 1u);
        setDictU32(curFmt, "bytes per frame", TB376FC_AUDIO_FRAME_BYTES_TDM32);
        setDictU32(curFmt, "channels per frame", TB376FC_AUDIO_CHANNELS);
        setDictU32(curFmt, "bits per channel", 32u);

        setDictU64(availFmt, "min sample rate", TB376FC_AUDIO_RATE_48K_Q32_32);
        setDictU64(availFmt, "max sample rate", TB376FC_AUDIO_RATE_48K_Q32_32);
        setDictU32(availFmt, "format ID", 0x6c70636du); /* 'lpcm' */
        setDictU32(availFmt, "format flags", 0x0000000cu); /* SignedInteger | Packed */
        setDictU32(availFmt, "bytes per packet", TB376FC_AUDIO_FRAME_BYTES_TDM32);
        setDictU32(availFmt, "frames per packet", 1u);
        setDictU32(availFmt, "bytes per frame", TB376FC_AUDIO_FRAME_BYTES_TDM32);
        setDictU32(availFmt, "channels per frame", TB376FC_AUDIO_CHANNELS);
        setDictU32(availFmt, "bits per channel", 32u);

        availFmts->setObject(availFmt);
        setDictU32(stream, "stream ID", 1u);
        setDictU32(stream, "starting channel", 1u);
        setDictU32(stream, "terminal type", TB376FC_AUDIO_TERMINAL_SPEAKER); /* 'spkr' */
        stream->setObject("current format", curFmt);
        stream->setObject("available formats", availFmts);
        streams->setObject(stream);
        setProperty("output streams", streams);
    }

    OSSafeReleaseNULL(streams);
    OSSafeReleaseNULL(stream);
    OSSafeReleaseNULL(availFmts);
    OSSafeReleaseNULL(availFmt);
    OSSafeReleaseNULL(curFmt);

    publishControlsLocked();
}

IOReturn Tb376fcAudio2Device::setProperties(OSObject *properties) {
    OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
    if (dict) {
        bool changed = false;
        IOLockLock(fStateLock);
        auto applyCtrlDict = [&](OSDictionary *cd) {
            if (!cd) return;
            OSNumber *cidN = OSDynamicCast(OSNumber, cd->getObject("control ID"));
            if (!cidN) return;
            const uint32_t cid = cidN->unsigned32BitValue();
            OSObject *valObj = cd->getObject("value");
            if (cid == 1u) {
                if (OSNumber *valN = OSDynamicCast(OSNumber, valObj)) {
                    const uint32_t val = valN->unsigned32BitValue();
                    fVolumePct = (val > 100u) ? 100u : val;
                    changed = true;
                }
            } else if (cid == 2u) {
                if (OSBoolean *valB = OSDynamicCast(OSBoolean, valObj)) {
                    fUserMuted = valB->getValue();
                    changed = true;
                } else if (OSNumber *valN = OSDynamicCast(OSNumber, valObj)) {
                    fUserMuted = (valN->unsigned32BitValue() != 0u);
                    changed = true;
                }
            }
        };

        if (OSNumber *volN = OSDynamicCast(OSNumber, dict->getObject("volume"))) {
            const uint32_t v = volN->unsigned32BitValue();
            fVolumePct = (v > 100u) ? 100u : v;
            changed = true;
        }
        if (OSBoolean *muteB = OSDynamicCast(OSBoolean, dict->getObject("mute"))) {
            fUserMuted = muteB->getValue();
            changed = true;
        } else if (OSNumber *muteN = OSDynamicCast(OSNumber, dict->getObject("mute"))) {
            fUserMuted = (muteN->unsigned32BitValue() != 0u);
            changed = true;
        }
        applyCtrlDict(dict);
        if (OSArray *ctrlArr = OSDynamicCast(OSArray, dict->getObject("controls"))) {
            const unsigned int n = ctrlArr->getCount();
            for (unsigned int i = 0u; i < n; ++i) {
                applyCtrlDict(OSDynamicCast(OSDictionary, ctrlArr->getObject(i)));
            }
        }
        if (changed) {
            publishControlsLocked();
        }
        const bool eng = fEngineStarted;
        const uint32_t vol = fVolumePct;
        const bool mut = fUserMuted;
        IOLockUnlock(fStateLock);
        if (changed) {
            (void)tb376fc_audio_runtime_notify_engine(eng, vol, mut);
            return kIOReturnSuccess;
        }
    }
    return IOAudio2Device::setProperties(properties);
}

bool Tb376fcAudio2Device::start(IOService *provider) {
    /* CRITICAL: Allocate fPcmMem & publish ALL IORegistry audio properties BEFORE calling
     * IOAudio2Device::start(provider), because base start() invokes registerService(0) immediately! */
    IOLockLock(fStateLock);
    if (!fPcmMem) {
        fPcmMem = IOBufferMemoryDescriptor::withOptions(
            static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryKernelUserShared),
            TB376FC_AUDIO_IO_BUFFER_BYTES,
            4096u);
        if (!fPcmMem || !fPcmMem->getBytesNoCopy()) {
            OSSafeReleaseNULL(fPcmMem);
            IOLockUnlock(fStateLock);
            return false;
        }
        uint8_t *va = static_cast<uint8_t *>(fPcmMem->getBytesNoCopy());
        tb376fc_audio_volatile_zero(va, TB376FC_AUDIO_IO_BUFFER_BYTES);
        (void)tb376fc_audio_ring_init(
            &fPcmRing, va, TB376FC_AUDIO_IO_BUFFER_FRAMES, TB376FC_AUDIO_FRAME_BYTES_TDM32);
    }
    publishAudioPropertiesLocked();
    IOLockUnlock(fStateLock);

    if (!IOAudio2Device::start(provider)) {
        IOLockLock(fStateLock);
        OSSafeReleaseNULL(fPcmMem);
        IOLockUnlock(fStateLock);
        return false;
    }

    /* Obtain exact 40-byte base IOAudio2EngineStatus ([this + 0x90]) via slot 174 */
    void *statusRaw = this->_ioa2GetEngineStatus_0489d();
    IOLockLock(fStateLock);
    fEngineStatus = static_cast<volatile Tb376fcAudioIoAudio2EngineStatus *>(statusRaw);
    if (fEngineStatus) {
        tb376fc_audio_zero_ts_reset(fEngineStatus, mach_absolute_time(), fTimestampSeed);
    }
    tb376fc_audio_runtime_attach_ring(&fPcmRing, &fLimiter, TB376FC_AUDIO_FMT_S32_LE);
    tb376fc_audio_runtime_attach_status(fEngineStatus, &fNonZeroFrames);
    tb376fc_audio_runtime_set_seed(fTimestampSeed);
    const uint32_t vol = fVolumePct;
    const bool mut = fUserMuted;
    IOLockUnlock(fStateLock);

    (void)tb376fc_audio_runtime_notify_engine(false, vol, mut);
    IOLog("[tb376fc-audio] dev start uid=Speaker buf=%u safe=%u lat=%u vol=%u cap_db=%u hw_mute=%u st=%p\n",
          static_cast<unsigned>(TB376FC_AUDIO_IO_BUFFER_FRAMES),
          static_cast<unsigned>(TB376FC_AUDIO_OUTPUT_SAFETY_OFFSET),
          static_cast<unsigned>(TB376FC_T4_AUDIO_OUTPUT_LATENCY),
          static_cast<unsigned>(vol),
          static_cast<unsigned>(tb376fc_audio_runtime_get_cap_db()),
          tb376fc_audio_runtime_is_hw_muted() ? 1u : 0u,
          statusRaw);
    return true;
}

void Tb376fcAudio2Device::stop(IOService *provider) {
    (void)stopIOEngine();
    tb376fc_audio_runtime_attach_status(nullptr, nullptr);
    tb376fc_audio_runtime_attach_ring(nullptr, nullptr, TB376FC_AUDIO_FMT_S32_LE);
    fEngineStatus = nullptr;
    IOAudio2Device::stop(provider);
}

IOReturn Tb376fcAudio2Device::newUserClient(
    task_t owningTask,
    void *securityID,
    UInt32 type,
    OSDictionary *properties,
    IOUserClient **handler) {
    const IOReturn rc = IOAudio2Device::newUserClient(owningTask, securityID, type, properties, handler);
    const int pid = owningTask ? task_pid(owningTask) : proc_selfpid();
    char procBuf[16];
    volatile char *vp = procBuf;
    for (size_t i = 0u; i < sizeof(procBuf); ++i) {
        vp[i] = '\0';
    }
    if (pid > 0) {
        proc_name(pid, procBuf, static_cast<int>(sizeof(procBuf)));
        procBuf[sizeof(procBuf) - 1u] = '\0';
    }
    tb376fc_dp_audio_note_speaker_uc(static_cast<uint32_t>(type), static_cast<int>(rc), pid, procBuf);
    IOLog("[tb376fc-audio] newUserClient type=%u rc=0x%x pid=%d proc=%s\n",
          static_cast<unsigned>(type), static_cast<unsigned>(rc), pid, procBuf[0] ? procBuf : "?");
    return rc;
}

IOReturn Tb376fcAudio2Device::startIOEngine() {
    IOLockLock(fStateLock);
    fTimestampSeed += 1ull;
    const uint64_t seed = fTimestampSeed;
    const uint64_t t0 = mach_absolute_time();
    /* AUD-ZT-01: Publish new seed & anchor atomically BEFORE resetting fEngineStatus so an
     * in-flight worker on (seed - 1) during rapid stopIO->startIO cannot overwrite (0, t0, seed). */
    tb376fc_audio_runtime_set_anchor(seed, t0);
    if (fEngineStatus) {
        tb376fc_audio_zero_ts_reset(fEngineStatus, t0, seed);
    }
    fEngineStarted = true;
    const uint32_t vol = fVolumePct;
    const bool mut = fUserMuted;
    IOLockUnlock(fStateLock);

    (void)tb376fc_audio_runtime_notify_engine(true, vol, mut);
    const IOReturn rc = IOAudio2Device::startIOEngine();
    IOLog("[tb376fc-audio] startIO rc=0x%x seed=%llu vol=%u mut=%u cap_db=%u\n",
          static_cast<unsigned>(rc),
          static_cast<unsigned long long>(seed),
          static_cast<unsigned>(vol),
          mut ? 1u : 0u,
          static_cast<unsigned>(tb376fc_audio_runtime_get_cap_db()));
    return rc;
}

IOReturn Tb376fcAudio2Device::stopIOEngine() {
    IOLockLock(fStateLock);
    const bool wasStarted = fEngineStarted;
    fEngineStarted = false;
    /* AUD-POP-01: Do NOT zero fPcmMem here while audioWorkerThread may still be reading
     * or fading out the active period; worker performs smooth ~6.67 ms fade-out and zeroes
     * ring->buf cleanly after quiescing (zero mid-frame discontinuity / pop!). */
    const uint32_t vol = fVolumePct;
    const bool mut = fUserMuted;
    const uint64_t nz = __atomic_load_n(&fNonZeroFrames, __ATOMIC_RELAXED);
    IOLockUnlock(fStateLock);

    (void)tb376fc_audio_runtime_notify_engine(false, vol, mut);
    const IOReturn rc = IOAudio2Device::stopIOEngine();
    if (wasStarted) {
        IOLog("[tb376fc-audio] stopIO rc=0x%x nz_frm=%llu vol=%u mut=%u\n",
              static_cast<unsigned>(rc),
              static_cast<unsigned long long>(nz),
              static_cast<unsigned>(vol),
              mut ? 1u : 0u);
    }
    return rc;
}

IOReturn Tb376fcAudio2Device::setControlValue(UInt32 controlID, UInt32 value, UInt32 *outValue) {
    if (controlID != 1u && controlID != 2u) {
        return kIOReturnBadArgument;
    }

    IOLockLock(fStateLock);
    if (controlID == 1u) {
        const uint32_t v = (value > 100u) ? 100u : value;
        fVolumePct = v;
        if (outValue) *outValue = v;
    } else {
        const uint32_t m = (value != 0u) ? 1u : 0u;
        fUserMuted = (m != 0u);
        if (outValue) *outValue = m;
    }
    publishControlsLocked();
    const bool eng = fEngineStarted;
    const uint32_t vol = fVolumePct;
    const bool mut = fUserMuted;
    const uint32_t logIdx = ++fSetCtrlLogs;
    IOLockUnlock(fStateLock);

    (void)tb376fc_audio_runtime_notify_engine(eng, vol, mut);
    if (logIdx <= 24u || (logIdx & 7u) == 0u) {
        const uint32_t capDb = tb376fc_audio_runtime_get_cap_db();
        const uint32_t q15 = mut ? 0u : tb376fc_audio_vol_pct_to_q15(vol, capDb);
        IOLog("[tb376fc-audio] setCtrl #%u id=%u vol=%u mut=%u q15=%u eng=%u\n",
              static_cast<unsigned>(logIdx),
              static_cast<unsigned>(controlID),
              static_cast<unsigned>(vol),
              mut ? 1u : 0u,
              static_cast<unsigned>(q15),
              eng ? 1u : 0u);
    }
    return kIOReturnSuccess;
}

IOReturn Tb376fcAudio2Device::_ioa2SetNominalSampleRate_02615(const void *rateData, size_t rateSize) {
    if (!rateData || rateSize < 8u) return kIOReturnBadArgument;
    const uint64_t rate = rdLe64Ptr(rateData);
    return isSupportedRate48k(rate) ? kIOReturnSuccess : kIOReturnUnsupported;
}

IOReturn Tb376fcAudio2Device::_ioa2SetStreamCurrentFormat_0179e(
    UInt32 streamID,
    const void *fmtData,
    size_t fmtSize) {
    if (streamID != 1u || !fmtData || fmtSize < 36u) return kIOReturnBadArgument;
    const uint8_t *b = static_cast<const uint8_t *>(fmtData);
    const uint64_t rate = rdLe64Ptr(b + 0u);
    const uint32_t fmtId = rdLe32(b + 8u);
    const uint32_t bpf = rdLe32(b + 24u);
    const uint32_t ch = rdLe32(b + 28u);
    const uint32_t bpc = rdLe32(b + 32u);
    if ((rate == 0ull || isSupportedRate48k(rate)) &&
        fmtId == 0x6c70636du &&
        ch == TB376FC_AUDIO_CHANNELS &&
        bpc == 32u &&
        bpf == TB376FC_AUDIO_FRAME_BYTES_TDM32) {
        return kIOReturnSuccess;
    }
    return kIOReturnUnsupported;
}

IOReturn Tb376fcAudio2Device::setStreamActive(UInt32 streamID, UInt32 active) {
    if (streamID != 1u) return kIOReturnBadArgument;
    IOLockLock(fStateLock);
    fStreamActive = (active != 0u);
    IOLockUnlock(fStateLock);
    return kIOReturnSuccess;
}

IOReturn Tb376fcAudio2Device::_ioa2ClientMemoryForStream_0c914(
    UInt32 streamID,
    IOOptionBits *options,
    IOMemoryDescriptor **memory) {
    if (!memory) return kIOReturnBadArgument;
    IOLockLock(fStateLock);
    if (streamID == 1u && fPcmMem != nullptr) {
        if (options) *options = 0u;
        fPcmMem->retain();
        *memory = fPcmMem;
        const uint32_t n = ++fMapStreamLogs;
        IOLockUnlock(fStateLock);
        if (n <= 4u) {
            IOLog("[tb376fc-audio] mapStream #%u id=%u bytes=%u\n",
                  static_cast<unsigned>(n),
                  static_cast<unsigned>(streamID),
                  static_cast<unsigned>(TB376FC_AUDIO_IO_BUFFER_BYTES));
        }
        return kIOReturnSuccess;
    }
    IOLockUnlock(fStateLock);
    return kIOReturnNotFound;
}

#endif // !TB376FC_AUDIO_HOST_TEST
