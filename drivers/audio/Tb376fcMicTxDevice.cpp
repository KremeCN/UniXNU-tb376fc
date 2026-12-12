// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (TB376FC / SM8735P) — IOAudio2 Capture Device (Tb376fcMicAudio2Device)
// CoreAudio Capture Device: UID="Digital Mic", name="Digital Mic", transport='bltn',
// "input streams" (stream ID=1, terminal='mic ', 48 kHz 4-ch/2-ch/1-ch S32_LE / S16_LE LPCM),
// multi-selector 'dsrc' control (['imi1','imi2','imi3','imi4'], slot 184 PAC 0x095f),
// 245,760 B KernelUserShared PCM ring, 40 B IOAudio2EngineStatus, and 197/197 PAC-verified slots.
// Strictly -mgeneral-regs-only, 0 FP/SIMD, 0 dc zva, late OSMetaClass registration (0 __mod_init_func).
#include "Tb376fcMicTxInternal.h"

#if !defined(TB376FC_MIC_HOST_TEST) || !TB376FC_MIC_HOST_TEST
#include "Tb376fcIoAudio2Abi.h"
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <kern/clock.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>

/* Direct thunk in libTb376fcAudio.a -> 24A446 IOAudio2Device::requestConfigChange (0xfffffe000a0861a8):
 * bti c; b 0xfffffe000a0861a8 (preserves x0..x4 = this, param0, param1, param2, param3). */
extern "C" void tb376fc_ioa2_request_config_change_raw(
    IOAudio2Device *self,
    UInt32 param0,
    UInt32 param1,
    uint64_t param2,
    uint64_t param3) __asm__("__ZN14IOAudio2Device18_ioa2Slot186_0af16Ev");

namespace {

using namespace tb376fc_mic_detail;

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
    return rdLe64(static_cast<const volatile uint8_t *>(p));
}

static bool isSupportedRate48k(uint64_t rawRate) {
    return (rawRate == TB376FC_MIC_RATE_48K_Q32_32) ||
           (rawRate == TB376FC_MIC_RATE_48K_IEEE_F64);
}

static bool isSupportedDataSource(uint32_t dsrc) {
    return (dsrc == TB376FC_MIC_DSRC_IMI1) ||
           (dsrc == TB376FC_MIC_DSRC_IMI2) ||
           (dsrc == TB376FC_MIC_DSRC_IMI3) ||
           (dsrc == TB376FC_MIC_DSRC_IMI4);
}

static bool isSupportedStreamFmt(uint32_t rawFmt, Tb376fcMicPcmFormat *outFmt) {
    switch (rawFmt) {
        case TB376FC_MIC_FMT_S16_LE_4CH:
        case TB376FC_MIC_FMT_S32_LE_4CH:
        case TB376FC_MIC_FMT_S16_LE_2CH:
        case TB376FC_MIC_FMT_S32_LE_2CH:
        case TB376FC_MIC_FMT_S16_LE_1CH:
        case TB376FC_MIC_FMT_S32_LE_1CH:
            if (outFmt) *outFmt = static_cast<Tb376fcMicPcmFormat>(rawFmt);
            return true;
        default:
            return false;
    }
}

static OSDictionary *makeSelectorItemDict(uint32_t value, const char *name) {
    OSDictionary *d = OSDictionary::withCapacity(3u);
    if (!d) return nullptr;
    setDictU32(d, "value", value);
    setDictStr(d, "name", name);
    setDictU32(d, "kind", 0u);
    return d;
}

static OSDictionary *makeAvailFmtDict(uint32_t channels, uint32_t bitsPerCh, uint32_t frameBytes) {
    OSDictionary *d = OSDictionary::withCapacity(10u);
    if (!d) return nullptr;
    setDictU64(d, "min sample rate", TB376FC_MIC_RATE_48K_Q32_32);
    setDictU64(d, "max sample rate", TB376FC_MIC_RATE_48K_Q32_32);
    setDictU32(d, "format ID", 0x6c70636du);    /* 'lpcm' */
    setDictU32(d, "format flags", 0x0000000cu); /* SignedInteger | Packed */
    setDictU32(d, "bytes per packet", frameBytes);
    setDictU32(d, "frames per packet", 1u);
    setDictU32(d, "bytes per frame", frameBytes);
    setDictU32(d, "channels per frame", channels);
    setDictU32(d, "bits per channel", bitsPerCh);
    return d;
}

}  // namespace

class Tb376fcMicAudio2Device : public IOAudio2Device {
    OSDeclareDefaultStructors(Tb376fcMicAudio2Device)
private:
    IOLock *fStateLock;
    IOBufferMemoryDescriptor *fPcmMem;
    volatile Tb376fcMicIoAudio2EngineStatus *fEngineStatus;
    Tb376fcMicPcmRing fPcmRing;
    Tb376fcMicPcmFormat fStreamFmt;
    Tb376fcMicPcmFormat fPendingStreamFmt;
    uint64_t fTimestampSeed;
    uint64_t fNonZeroFrames;
    uint32_t fGainPct;
    uint32_t fActiveDataSources[TB376FC_MIC_DSRC_MAX_COUNT];
    uint32_t fActiveDataSourceCount;
    uint32_t fMapStreamLogs;
    uint32_t fSetCtrlLogs;
    uint32_t fSetMultiLogs;
    uint32_t fSetRateLogs;
    uint32_t fSetActLogs;
    bool fInputMuted;
    bool fEngineStarted;
    bool fStreamActive;

    void publishControlsLocked(void);
    void publishInputPropertiesLocked(void);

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
    IOReturn _ioa2SetMultiControlValue_032b1(const void *inStruct, void *outStruct,
                                             size_t inSize, size_t *outSize) override;
    IOReturn _ioa2SetNominalSampleRate_02615(const void *rateData, size_t rateSize) override;
    IOReturn _ioa2SetStreamCurrentFormat_0179e(UInt32 streamID, const void *fmtData, size_t fmtSize) override;
    IOReturn setStreamActive(UInt32 streamID, UInt32 active) override;
    IOReturn _ioa2ClientMemoryForStream_0c914(UInt32 streamID, IOOptionBits *options,
                                              IOMemoryDescriptor **memory) override;
    IOReturn _ioa2PerformConfigChange_04617(const void *notification) override;
};

OSDefineMetaClassAndStructors(Tb376fcMicAudio2Device, IOAudio2Device)
static_assert(sizeof(Tb376fcMicAudio2Device) > TB376FC_MIC_IOAUDIO2_DEV_SIZE,
              "Tb376fcMicAudio2Device must extend 0xe8 IOAudio2Device base");

bool Tb376fcMicAudio2Device::init(OSDictionary *properties) {
    if (!IOAudio2Device::init(properties)) return false;
    fStateLock = IOLockAlloc();
    if (!fStateLock) return false;
    fPcmMem = nullptr;
    fEngineStatus = nullptr;
    zeroMem(&fPcmRing, sizeof(fPcmRing));
    /* Match Apple J820AP DeviceTree Digital Mic native format (4-ch 16-bit packed @ 48 kHz, bpf=8) */
    fStreamFmt = TB376FC_MIC_FMT_S16_LE_4CH;
    fPendingStreamFmt = TB376FC_MIC_FMT_S16_LE_4CH;
    fTimestampSeed = 1ull;
    fNonZeroFrames = 0ull;
    fGainPct = TB376FC_MIC_DEFAULT_GAIN_PCT;
    fActiveDataSources[0] = TB376FC_MIC_DSRC_IMI1;
    fActiveDataSources[1] = TB376FC_MIC_DSRC_IMI2;
    fActiveDataSources[2] = TB376FC_MIC_DSRC_IMI3;
    fActiveDataSources[3] = TB376FC_MIC_DSRC_IMI4;
    fActiveDataSourceCount = TB376FC_MIC_DSRC_MAX_COUNT;
    fMapStreamLogs = 0u;
    fSetCtrlLogs = 0u;
    fSetMultiLogs = 0u;
    fSetRateLogs = 0u;
    fSetActLogs = 0u;
    fInputMuted = false;
    fEngineStarted = false;
    fStreamActive = true;
    return true;
}

void Tb376fcMicAudio2Device::free() {
    tb376fc_mic_runtime_attach_status(nullptr, nullptr);
    tb376fc_mic_runtime_attach_ring(nullptr, TB376FC_MIC_FMT_S16_LE_4CH);
    fEngineStatus = nullptr;
    OSSafeReleaseNULL(fPcmMem);
    if (fStateLock) {
        IOLockFree(fStateLock);
        fStateLock = nullptr;
    }
    IOAudio2Device::free();
}

void Tb376fcMicAudio2Device::publishControlsLocked(void) {
    OSArray *ctrls = OSArray::withCapacity(3u);
    OSDictionary *gain = OSDictionary::withCapacity(12u);
    OSDictionary *mute = OSDictionary::withCapacity(9u);
    OSDictionary *dsrc = OSDictionary::withCapacity(11u);
    OSArray *rangeMap = OSArray::withCapacity(1u);
    OSDictionary *range0 = OSDictionary::withCapacity(4u);
    OSArray *selectors = OSArray::withCapacity(TB376FC_MIC_DSRC_MAX_COUNT);
    OSArray *activeVals = OSArray::withCapacity(TB376FC_MIC_DSRC_MAX_COUNT);
    OSDictionary *s0 = makeSelectorItemDict(TB376FC_MIC_DSRC_IMI1, "Internal Mic 1");
    OSDictionary *s1 = makeSelectorItemDict(TB376FC_MIC_DSRC_IMI2, "Internal Mic 2");
    OSDictionary *s2 = makeSelectorItemDict(TB376FC_MIC_DSRC_IMI3, "Internal Mic 3");
    OSDictionary *s3 = makeSelectorItemDict(TB376FC_MIC_DSRC_IMI4, "Internal Mic 4");

    if (ctrls && gain && mute && dsrc && rangeMap && range0 &&
        selectors && activeVals && s0 && s1 && s2 && s3) {
        setDictU32(range0, "start int value", 0u);
        setDictU64(range0, "start db value", TB376FC_MIC_GAIN_MIN_DB_Q32_32);
        setDictU32(range0, "integer steps", 100u);
        setDictU64(range0, "db per step", TB376FC_MIC_GAIN_STEP_DB_Q32_32);
        rangeMap->setObject(range0);

        setDictU32(gain, "control ID", 1u);
        setDictU32(gain, "base class", 0x6c65766cu); /* 'levl' */
        setDictU32(gain, "class", 0x766c6d65u);      /* 'vlme' */
        setDictU32(gain, "scope", TB376FC_MIC_SCOPE_INPUT);
        setDictU32(gain, "element", 0u);
        gain->setObject("read only", kOSBooleanFalse);
        setDictU32(gain, "variant", 0u);
        setDictStr(gain, "name", "Input Gain");
        setDictU32(gain, "minimum value", 0u);
        setDictU32(gain, "maximum value", 100u);
        setDictU32(gain, "value", fGainPct);
        setDictU32(gain, "transfer function", 0u);
        gain->setObject("range map", rangeMap);

        setDictU32(mute, "control ID", 2u);
        setDictU32(mute, "base class", 0x746f676cu); /* 'togl' */
        setDictU32(mute, "class", 0x6d757465u);      /* 'mute' */
        setDictU32(mute, "scope", TB376FC_MIC_SCOPE_INPUT);
        setDictU32(mute, "element", 0u);
        mute->setObject("read only", kOSBooleanFalse);
        setDictU32(mute, "variant", 0u);
        setDictStr(mute, "name", "Input Mute");
        mute->setObject("value", fInputMuted ? kOSBooleanTrue : kOSBooleanFalse);

        selectors->setObject(s0);
        selectors->setObject(s1);
        selectors->setObject(s2);
        selectors->setObject(s3);
        const uint32_t cnt = (fActiveDataSourceCount <= TB376FC_MIC_DSRC_MAX_COUNT)
            ? fActiveDataSourceCount : TB376FC_MIC_DSRC_MAX_COUNT;
        for (uint32_t i = 0u; i < cnt; ++i) {
            if (OSNumber *nv = OSNumber::withNumber(static_cast<unsigned long long>(fActiveDataSources[i]), 32u)) {
                activeVals->setObject(nv);
                nv->release();
            }
        }
        setDictU32(dsrc, "control ID", 3u);
        setDictU32(dsrc, "base class", 0x736c6374u); /* 'slct' */
        setDictU32(dsrc, "class", 0x64737263u);      /* 'dsrc' */
        setDictU32(dsrc, "scope", TB376FC_MIC_SCOPE_INPUT);
        setDictU32(dsrc, "element", 0u);
        dsrc->setObject("read only", kOSBooleanFalse);
        setDictU32(dsrc, "variant", 0u);
        setDictStr(dsrc, "name", "Data Source");
        dsrc->setObject("multi-selector", kOSBooleanTrue);
        dsrc->setObject("selectors", selectors);
        dsrc->setObject("value", activeVals);

        ctrls->setObject(gain);
        ctrls->setObject(mute);
        ctrls->setObject(dsrc);
        setProperty("controls", ctrls);
    }

    OSSafeReleaseNULL(s3);
    OSSafeReleaseNULL(s2);
    OSSafeReleaseNULL(s1);
    OSSafeReleaseNULL(s0);
    OSSafeReleaseNULL(activeVals);
    OSSafeReleaseNULL(selectors);
    OSSafeReleaseNULL(range0);
    OSSafeReleaseNULL(rangeMap);
    OSSafeReleaseNULL(dsrc);
    OSSafeReleaseNULL(mute);
    OSSafeReleaseNULL(gain);
    OSSafeReleaseNULL(ctrls);
}

void Tb376fcMicAudio2Device::publishInputPropertiesLocked(void) {
    /* Exact 24A446 VirtualAudio.plugin DeviceFactory.cpp ("Digital Mic" -> Device_DigitalMic_Aspen)
     * & J820AP AID2029 DeviceTree keys: 4-ch 48 kHz LPCM + 'imi1'..'imi4' multi-selector sub-ports. */
    setProperty("IOAudio2", kOSBooleanTrue);
    setProperty("device name", "Digital Mic");
    setProperty("device manufacturer", "Apple Inc.");
    setProperty("device UID", "Digital Mic");
    setProperty("model UID", "Digital Mic");
    setProperty("transport type", static_cast<uint64_t>(TB376FC_MIC_TRANSPORT_BUILTIN), 32u);
    setProperty("is private", kOSBooleanFalse);
    setProperty("clock domain", 1ull, 32u);
    setProperty("sample rate", TB376FC_MIC_RATE_48K_Q32_32, 64u);
    setProperty("io buffer frame size", static_cast<uint64_t>(TB376FC_MIC_IO_BUFFER_FRAMES), 32u);
    setProperty("input safety offset", static_cast<uint64_t>(TB376FC_MIC_INPUT_SAFETY_OFFSET), 32u);
    setProperty("input latency", static_cast<uint64_t>(TB376FC_MIC_INPUT_LATENCY), 32u);

    const uint32_t curCh = fmtChannels(fStreamFmt);
    const uint32_t curBits = fmtBitsPerSample(fStreamFmt);
    const uint32_t curBpf = fmtFrameBytes(fStreamFmt);

    OSDictionary *curFmt = OSDictionary::withCapacity(9u);
    OSDictionary *availS32_4 = makeAvailFmtDict(TB376FC_MIC_CHANNELS_QUAD, 32u, TB376FC_MIC_FRAME_BYTES_S32_4CH);
    OSDictionary *availS16_4 = makeAvailFmtDict(TB376FC_MIC_CHANNELS_QUAD, 16u, TB376FC_MIC_FRAME_BYTES_S16_4CH);
    OSDictionary *availS32_2 = makeAvailFmtDict(TB376FC_MIC_CHANNELS_STEREO, 32u, TB376FC_MIC_FRAME_BYTES_S32_2CH);
    OSDictionary *availS16_2 = makeAvailFmtDict(TB376FC_MIC_CHANNELS_STEREO, 16u, TB376FC_MIC_FRAME_BYTES_S16_2CH);
    OSDictionary *availS32_1 = makeAvailFmtDict(TB376FC_MIC_CHANNELS_MONO, 32u, 4u);
    OSDictionary *availS16_1 = makeAvailFmtDict(TB376FC_MIC_CHANNELS_MONO, 16u, 2u);
    OSArray *availFmts = OSArray::withCapacity(6u);
    OSDictionary *stream = OSDictionary::withCapacity(7u);
    OSArray *streams = OSArray::withCapacity(1u);
    if (curFmt && availS32_4 && availS16_4 && availS32_2 && availS16_2 &&
        availS32_1 && availS16_1 && availFmts && stream && streams) {
        setDictU64(curFmt, "sample rate", TB376FC_MIC_RATE_48K_Q32_32);
        setDictU32(curFmt, "format ID", 0x6c70636du);    /* 'lpcm' */
        setDictU32(curFmt, "format flags", 0x0000000cu); /* SignedInteger | Packed */
        setDictU32(curFmt, "bytes per packet", curBpf);
        setDictU32(curFmt, "frames per packet", 1u);
        setDictU32(curFmt, "bytes per frame", curBpf);
        setDictU32(curFmt, "channels per frame", curCh);
        setDictU32(curFmt, "bits per channel", curBits);

        availFmts->setObject(availS16_4);
        availFmts->setObject(availS32_4);
        availFmts->setObject(availS16_2);
        availFmts->setObject(availS32_2);
        availFmts->setObject(availS16_1);
        availFmts->setObject(availS32_1);
        setDictU32(stream, "stream ID", 1u);
        setDictU32(stream, "starting channel", 1u);
        setDictU32(stream, "terminal type", TB376FC_MIC_TERMINAL_MICROPHONE);
        stream->setObject("current format", curFmt);
        stream->setObject("available formats", availFmts);
        streams->setObject(stream);
        setProperty("input streams", streams);
    }

    OSSafeReleaseNULL(streams);
    OSSafeReleaseNULL(stream);
    OSSafeReleaseNULL(availFmts);
    OSSafeReleaseNULL(availS16_1);
    OSSafeReleaseNULL(availS32_1);
    OSSafeReleaseNULL(availS16_2);
    OSSafeReleaseNULL(availS32_2);
    OSSafeReleaseNULL(availS16_4);
    OSSafeReleaseNULL(availS32_4);
    OSSafeReleaseNULL(curFmt);

    publishControlsLocked();
}

IOReturn Tb376fcMicAudio2Device::setProperties(OSObject *properties) {
    OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
    if (dict) {
        bool changed = false;
        IOLockLock(fStateLock);
        if (OSNumber *gainN = OSDynamicCast(OSNumber, dict->getObject("gain"))) {
            const uint32_t v = gainN->unsigned32BitValue();
            fGainPct = (v > 100u) ? 100u : v;
            changed = true;
        }
        if (OSBoolean *muteB = OSDynamicCast(OSBoolean, dict->getObject("mute"))) {
            fInputMuted = muteB->getValue();
            changed = true;
        } else if (OSNumber *muteN = OSDynamicCast(OSNumber, dict->getObject("mute"))) {
            fInputMuted = (muteN->unsigned32BitValue() != 0u);
            changed = true;
        }
        if (changed) publishControlsLocked();
        const bool eng = fEngineStarted;
        const uint32_t gain = fGainPct;
        const bool mut = fInputMuted;
        const Tb376fcMicPcmFormat fmt = fStreamFmt;
        IOLockUnlock(fStateLock);
        if (changed) {
            (void)tb376fc_mic_runtime_notify_engine(eng, gain, mut, fmt);
            return kIOReturnSuccess;
        }
    }
    return IOAudio2Device::setProperties(properties);
}

bool Tb376fcMicAudio2Device::start(IOService *provider) {
    IOLockLock(fStateLock);
    if (!fPcmMem) {
        fPcmMem = IOBufferMemoryDescriptor::withOptions(
            static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryKernelUserShared),
            TB376FC_MIC_IO_BUFFER_BYTES_4CH,
            4096u);
        if (!fPcmMem || !fPcmMem->getBytesNoCopy()) {
            OSSafeReleaseNULL(fPcmMem);
            IOLockUnlock(fStateLock);
            return false;
        }
        uint8_t *va = static_cast<uint8_t *>(fPcmMem->getBytesNoCopy());
        tb376fc_mic_volatile_zero(va, TB376FC_MIC_IO_BUFFER_BYTES_4CH);
        (void)tb376fc_mic_ring_init(
            &fPcmRing, va, TB376FC_MIC_IO_BUFFER_FRAMES, fmtFrameBytes(fStreamFmt));
    }
    publishInputPropertiesLocked();
    IOLockUnlock(fStateLock);

    if (!IOAudio2Device::start(provider)) {
        IOLockLock(fStateLock);
        OSSafeReleaseNULL(fPcmMem);
        IOLockUnlock(fStateLock);
        return false;
    }

    void *statusRaw = this->_ioa2GetEngineStatus_0489d();
    IOLockLock(fStateLock);
    fEngineStatus = static_cast<volatile Tb376fcMicIoAudio2EngineStatus *>(statusRaw);
    if (fEngineStatus) {
        tb376fc_mic_zero_ts_reset(fEngineStatus, mach_absolute_time(), fTimestampSeed);
    }
    tb376fc_mic_runtime_attach_ring(&fPcmRing, fStreamFmt);
    tb376fc_mic_runtime_attach_status(fEngineStatus, &fNonZeroFrames);
    const uint32_t gain = fGainPct;
    const bool mut = fInputMuted;
    const Tb376fcMicPcmFormat fmt = fStreamFmt;
    IOLockUnlock(fStateLock);

    (void)tb376fc_mic_runtime_notify_engine(false, gain, mut, fmt);
    IOLog("[tb376fc-mic] dev start uid=DigitalMic ch=%u bpc=%u bpf=%u buf=%u safe=%u lat=%u gain=%u st=%p\n",
          static_cast<unsigned>(fmtChannels(fmt)),
          static_cast<unsigned>(fmtBitsPerSample(fmt)),
          static_cast<unsigned>(fmtFrameBytes(fmt)),
          static_cast<unsigned>(TB376FC_MIC_IO_BUFFER_FRAMES),
          static_cast<unsigned>(TB376FC_MIC_INPUT_SAFETY_OFFSET),
          static_cast<unsigned>(TB376FC_MIC_INPUT_LATENCY),
          static_cast<unsigned>(gain),
          statusRaw);
    return true;
}

void Tb376fcMicAudio2Device::stop(IOService *provider) {
    (void)stopIOEngine();
    tb376fc_mic_runtime_attach_status(nullptr, nullptr);
    tb376fc_mic_runtime_attach_ring(nullptr, TB376FC_MIC_FMT_S16_LE_4CH);
    fEngineStatus = nullptr;
    IOAudio2Device::stop(provider);
}

IOReturn Tb376fcMicAudio2Device::newUserClient(
    task_t owningTask,
    void *securityID,
    UInt32 type,
    OSDictionary *properties,
    IOUserClient **handler) {
    const IOReturn rc = IOAudio2Device::newUserClient(owningTask, securityID, type, properties, handler);
    IOLog("[tb376fc-mic] newUserClient type=%u rc=0x%x\n",
          static_cast<unsigned>(type), static_cast<unsigned>(rc));
    return rc;
}

IOReturn Tb376fcMicAudio2Device::startIOEngine() {
    IOLockLock(fStateLock);
    fTimestampSeed += 1ull;
    const uint64_t seed = fTimestampSeed;
    const uint64_t t0 = mach_absolute_time();
    /* Publish the new seed and anchor before resetting fEngineStatus so an in-flight
     * worker on the previous seed during a rapid restart cannot clobber (0, t0, seed). */
    tb376fc_mic_runtime_set_anchor(seed, t0);
    if (fEngineStatus) {
        tb376fc_mic_zero_ts_reset(fEngineStatus, t0, seed);
    }
    fEngineStarted = true;
    const uint32_t gain = fGainPct;
    const bool mut = fInputMuted;
    const Tb376fcMicPcmFormat fmt = fStreamFmt;
    IOLockUnlock(fStateLock);

    (void)tb376fc_mic_runtime_notify_engine(true, gain, mut, fmt);
    const IOReturn rc = IOAudio2Device::startIOEngine();
    IOLog("[tb376fc-mic] startIO rc=0x%x seed=%llu gain=%u mut=%u fmt=%u\n",
          static_cast<unsigned>(rc),
          static_cast<unsigned long long>(seed),
          static_cast<unsigned>(gain),
          mut ? 1u : 0u,
          static_cast<unsigned>(fmt));
    return rc;
}

IOReturn Tb376fcMicAudio2Device::stopIOEngine() {
    IOLockLock(fStateLock);
    const bool wasStarted = fEngineStarted;
    fEngineStarted = false;
    const uint32_t gain = fGainPct;
    const bool mut = fInputMuted;
    const Tb376fcMicPcmFormat fmt = fStreamFmt;
    const uint64_t nz = __atomic_load_n(&fNonZeroFrames, __ATOMIC_RELAXED);
    IOLockUnlock(fStateLock);

    /* Notify worker before any ring teardown; worker exclusively owns ring zeroing and cursor reset. */
    (void)tb376fc_mic_runtime_notify_engine(false, gain, mut, fmt);
    const IOReturn rc = IOAudio2Device::stopIOEngine();
    if (wasStarted) {
        IOLog("[tb376fc-mic] stopIO rc=0x%x nz_frm=%llu gain=%u mut=%u\n",
              static_cast<unsigned>(rc),
              static_cast<unsigned long long>(nz),
              static_cast<unsigned>(gain),
              mut ? 1u : 0u);
    }
    return rc;
}

IOReturn Tb376fcMicAudio2Device::setControlValue(UInt32 controlID, UInt32 value, UInt32 *outValue) {
    if (controlID != 1u && controlID != 2u && controlID != 3u) return kIOReturnBadArgument;
    if (controlID == 3u && !isSupportedDataSource(value)) return kIOReturnBadArgument;
    IOLockLock(fStateLock);
    if (controlID == 1u) {
        const uint32_t v = (value > 100u) ? 100u : value;
        fGainPct = v;
        if (outValue) *outValue = v;
    } else if (controlID == 2u) {
        const uint32_t m = (value != 0u) ? 1u : 0u;
        fInputMuted = (m != 0u);
        if (outValue) *outValue = m;
    } else {
        fActiveDataSources[0] = value;
        fActiveDataSourceCount = 1u;
        if (outValue) *outValue = value;
    }
    publishControlsLocked();
    const bool eng = fEngineStarted;
    const uint32_t gain = fGainPct;
    const bool mut = fInputMuted;
    const Tb376fcMicPcmFormat fmt = fStreamFmt;
    const uint32_t logIdx = ++fSetCtrlLogs;
    IOLockUnlock(fStateLock);

    (void)tb376fc_mic_runtime_notify_engine(eng, gain, mut, fmt);
    if (logIdx <= 16u || (logIdx & 7u) == 0u) {
        IOLog("[tb376fc-mic] setCtrl #%u id=%u val=0x%x gain=%u mut=%u eng=%u\n",
              static_cast<unsigned>(logIdx),
              static_cast<unsigned>(controlID),
              static_cast<unsigned>(value),
              static_cast<unsigned>(gain),
              mut ? 1u : 0u,
              eng ? 1u : 0u);
    }
    return kIOReturnSuccess;
}

IOReturn Tb376fcMicAudio2Device::_ioa2SetMultiControlValue_032b1(
    const void *inStruct,
    void *outStruct,
    size_t inSize,
    size_t *outSize) {
    if (!inStruct || inSize < 4u || (inSize & 3u) != 0u) return kIOReturnBadArgument;
    const uint8_t *inB = static_cast<const uint8_t *>(inStruct);
    const uint32_t controlID = rdLe32(inB);
    if (controlID != 3u) return kIOReturnBadArgument;

    const size_t rawCount = (inSize - 4u) >> 2;
    if (rawCount > TB376FC_MIC_DSRC_MAX_COUNT) return kIOReturnBadArgument;

    uint32_t accepted[TB376FC_MIC_DSRC_MAX_COUNT];
    uint32_t acceptedCount = 0u;
    for (size_t i = 0u; i < rawCount; ++i) {
        const uint32_t v = rdLe32(inB + 4u + i * 4u);
        if (!isSupportedDataSource(v)) return kIOReturnBadArgument;
        accepted[acceptedCount++] = v;
    }

    const size_t neededOut = static_cast<size_t>(acceptedCount) * 4u;
    if (outSize && outStruct) {
        if (*outSize < neededOut) return kIOReturnBadArgument;
        uint8_t *outB = static_cast<uint8_t *>(outStruct);
        for (uint32_t i = 0u; i < acceptedCount; ++i) {
            wrLe32(outB + static_cast<size_t>(i) * 4u, accepted[i]);
        }
        *outSize = neededOut;
    } else if (outSize) {
        *outSize = 0u;
    }

    IOLockLock(fStateLock);
    for (uint32_t i = 0u; i < acceptedCount; ++i) {
        fActiveDataSources[i] = accepted[i];
    }
    fActiveDataSourceCount = acceptedCount;
    publishControlsLocked();
    const uint32_t logIdx = ++fSetMultiLogs;
    IOLockUnlock(fStateLock);

    if (logIdx <= 16u || (logIdx & 7u) == 0u) {
        const uint32_t v0 = (acceptedCount > 0u) ? accepted[0] : 0u;
        IOLog("[tb376fc-mic] setMultiCtrl #%u id=%u n=%u v0=0x%x\n",
              static_cast<unsigned>(logIdx),
              static_cast<unsigned>(controlID),
              static_cast<unsigned>(acceptedCount),
              static_cast<unsigned>(v0));
    }
    return kIOReturnSuccess;
}

IOReturn Tb376fcMicAudio2Device::_ioa2SetNominalSampleRate_02615(const void *rateData, size_t rateSize) {
    if (!rateData || rateSize < 8u) return kIOReturnBadArgument;
    const uint64_t raw = rdLe64Ptr(rateData);
    const IOReturn rc = isSupportedRate48k(raw) ? kIOReturnSuccess : kIOReturnUnsupported;
    IOLockLock(fStateLock);
    const uint32_t n = ++fSetRateLogs;
    IOLockUnlock(fStateLock);
    if (n <= 8u) {
        IOLog("[tb376fc-mic] setRate #%u hi=0x%x rc=0x%x\n",
              static_cast<unsigned>(n),
              static_cast<unsigned>(raw >> 32),
              static_cast<unsigned>(rc));
    }
    return rc;
}

IOReturn Tb376fcMicAudio2Device::_ioa2SetStreamCurrentFormat_0179e(
    UInt32 streamID,
    const void *fmtData,
    size_t fmtSize) {
    if (streamID != 1u || !fmtData || fmtSize < 36u) return kIOReturnBadArgument;
    const uint8_t *b = static_cast<const uint8_t *>(fmtData);
    const uint64_t rate = rdLe64Ptr(b + 0u);
    const uint32_t fmtId = rdLe32(b + 8u);
    const uint32_t fmtFlags = rdLe32(b + 12u);
    const uint32_t bpf = rdLe32(b + 24u);
    const uint32_t ch = rdLe32(b + 28u);
    const uint32_t bpc = rdLe32(b + 32u);
    if ((rate != 0ull && !isSupportedRate48k(rate)) || fmtId != 0x6c70636du) {
        return kIOReturnUnsupported;
    }
    Tb376fcMicPcmFormat nextFmt = TB376FC_MIC_FMT_S16_LE_4CH;
    if (ch == 4u && bpc == 16u && bpf == TB376FC_MIC_FRAME_BYTES_S16_4CH) {
        nextFmt = TB376FC_MIC_FMT_S16_LE_4CH;
    } else if (ch == 4u && bpc == 32u && bpf == TB376FC_MIC_FRAME_BYTES_S32_4CH) {
        nextFmt = TB376FC_MIC_FMT_S32_LE_4CH;
    } else if (ch == 2u && bpc == 16u && bpf == TB376FC_MIC_FRAME_BYTES_S16_2CH) {
        nextFmt = TB376FC_MIC_FMT_S16_LE_2CH;
    } else if (ch == 2u && bpc == 32u && bpf == TB376FC_MIC_FRAME_BYTES_S32_2CH) {
        nextFmt = TB376FC_MIC_FMT_S32_LE_2CH;
    } else if (ch == 1u && bpc == 16u && bpf == 2u) {
        nextFmt = TB376FC_MIC_FMT_S16_LE_1CH;
    } else if (ch == 1u && bpc == 32u && bpf == 4u) {
        nextFmt = TB376FC_MIC_FMT_S32_LE_1CH;
    } else {
        return kIOReturnUnsupported;
    }
    IOLockLock(fStateLock);
    const Tb376fcMicPcmFormat prevFmt = fStreamFmt;
    const bool needCfg = (nextFmt != prevFmt);
    if (needCfg) {
        fPendingStreamFmt = nextFmt;
    }
    IOLockUnlock(fStateLock);
    IOLog("[tb376fc-mic] setFmt ch=%u bpc=%u bpf=%u flg=0x%x fmt=%u->%u cfg=%u\n",
          static_cast<unsigned>(ch),
          static_cast<unsigned>(bpc),
          static_cast<unsigned>(bpf),
          static_cast<unsigned>(fmtFlags),
          static_cast<unsigned>(prevFmt),
          static_cast<unsigned>(nextFmt),
          needCfg ? 1u : 0u);
    if (needCfg) {
        /* IOAudio2 protocol: send 'conf' Mach notification (slot 186 -> slot 180) so CoreAudio
         * HALS_IOA2Device::HandleConfigChange calls PerformConfigChange (slot 187 -> slot 196),
         * refreshes IORegistry CacheProperties + BuildFormatList + MapIOBuffers, and fires 'pft '. */
        tb376fc_ioa2_request_config_change_raw(
            this, 0x666d7463u /* 'fmtc' */, static_cast<UInt32>(nextFmt), 0ull, 0ull);
    }
    return kIOReturnSuccess;
}

IOReturn Tb376fcMicAudio2Device::setStreamActive(UInt32 streamID, UInt32 active) {
    if (streamID != 1u) return kIOReturnBadArgument;
    IOLockLock(fStateLock);
    fStreamActive = (active != 0u);
    const uint32_t n = ++fSetActLogs;
    IOLockUnlock(fStateLock);
    if (n <= 8u) {
        IOLog("[tb376fc-mic] setAct #%u id=%u act=%u\n",
              static_cast<unsigned>(n),
              static_cast<unsigned>(streamID),
              (active != 0u) ? 1u : 0u);
    }
    return kIOReturnSuccess;
}

IOReturn Tb376fcMicAudio2Device::_ioa2ClientMemoryForStream_0c914(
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
        if (n <= 8u) {
            IOLog("[tb376fc-mic] mapStream #%u id=%u bytes=%u\n",
                  static_cast<unsigned>(n),
                  static_cast<unsigned>(streamID),
                  static_cast<unsigned>(TB376FC_MIC_IO_BUFFER_BYTES_4CH));
        }
        return kIOReturnSuccess;
    }
    IOLockUnlock(fStateLock);
    return kIOReturnNotFound;
}

IOReturn Tb376fcMicAudio2Device::_ioa2PerformConfigChange_04617(const void *notification) {
    IOLockLock(fStateLock);
    Tb376fcMicPcmFormat nextFmt = fPendingStreamFmt;
    if (notification) {
        const uint8_t *nb = static_cast<const uint8_t *>(notification);
        const uint32_t param0 = rdLe32(nb + 8u);
        const uint32_t param1 = rdLe32(nb + 12u);
        Tb376fcMicPcmFormat decoded = nextFmt;
        if (param0 == 0x666d7463u && isSupportedStreamFmt(param1, &decoded)) {
            nextFmt = decoded;
        }
    }
    fStreamFmt = nextFmt;
    fPendingStreamFmt = nextFmt;
    const uint32_t bpf = fmtFrameBytes(nextFmt);
    const bool hasPcm = (fPcmMem && fPcmMem->getBytesNoCopy());
    if (hasPcm) {
        /* Atomically update frame_bytes, cursor, backing zeroing, and devFmt under runtime ringLock
         * so micWorkerThread cannot concurrently convert/produce with a mismatched stride! */
        tb376fc_mic_runtime_reconfig_ring(&fPcmRing, bpf, nextFmt, TB376FC_MIC_IO_BUFFER_BYTES_4CH);
    }
    publishInputPropertiesLocked();
    const bool eng = fEngineStarted;
    const uint32_t gain = fGainPct;
    const bool mut = fInputMuted;
    IOLockUnlock(fStateLock);

    if (!hasPcm) {
        tb376fc_mic_runtime_attach_ring(&fPcmRing, nextFmt);
    }
    (void)tb376fc_mic_runtime_notify_engine(eng, gain, mut, nextFmt);
    IOLog("[tb376fc-mic] perfCfg fmt=%u ch=%u bpc=%u bpf=%u\n",
          static_cast<unsigned>(nextFmt),
          static_cast<unsigned>(fmtChannels(nextFmt)),
          static_cast<unsigned>(fmtBitsPerSample(nextFmt)),
          static_cast<unsigned>(bpf));
    return kIOReturnSuccess;
}

#endif // !TB376FC_MIC_HOST_TEST
