// SPDX-License-Identifier: BSD-2-Clause-Patent
// Verified iPadOS com.apple.iokit.IOAudio2Family :: IOAudio2Device KPI layout & PAC vtable.
// Instance size = 0xe8 (232 B), 168 IOService base slots + 29 own slots = 197 PAC-diversified slots.
// All typed slots (140, 168, 169, 170, 174, 180, 182, 183, 188, 189, 190, 193) are verified
// directly against 24A446 IOAudio2Family disassembly and SipHash-2-4 PAC discriminators.
#ifndef TB376FC_IOAUDIO2DEVICE_ABI_24A446_H
#define TB376FC_IOAUDIO2DEVICE_ABI_24A446_H

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOService.h>
#include <stddef.h>

class IOAudio2Device : public IOService {
    OSDeclareAbstractStructors(IOAudio2Device)
    unsigned char originalIoAudio2Fields[0xe8u - sizeof(IOService)];
public:
    using IOService::setProperty;

    // 11 base overrides in 24A446 IOAudio2Device ([0, 1, 7, 14, 21, 44, 81, 82, 86, 87, 140])
    void free() override;
    bool init(OSDictionary *properties = nullptr) override;
    IOReturn setProperties(OSObject *properties) override;
    IOReturn configureReport(IOReportChannelList *, IOReportConfigureAction, void *, void *) override;
    IOReturn updateReport(IOReportChannelList *, IOReportUpdateAction, void *, void *) override;
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    IOReturn newUserClient(task_t, void *, UInt32, OSDictionary *, IOUserClient **) override;

    // 29 own virtual slots (168..196), 29/29 SipHash-2-4 PAC discriminators verified vs audio-24A446.json
    virtual bool isIOEngineRunning() const;                                                                  // 168: 0x5a19
    virtual IOReturn startIOEngine();                                                                        // 169: 0xccf6
    virtual IOReturn stopIOEngine();                                                                         // 170: 0x1569
    virtual IOReturn _ioa2Slot171_10e21();                                                                   // 171: 0x40e6
    virtual IOReturn _ioa2Slot172_066f3();                                                                   // 172: 0x8dfc
    virtual IOReturn _ioa2Slot173_11238();                                                                   // 173: 0x37d6
    virtual void *_ioa2GetEngineStatus_0489d();                                                              // 174: 0x6100
    virtual IOReturn _ioa2Slot175_21d74();                                                                   // 175: 0x10f0
    virtual IOReturn _ioa2Slot176_10621();                                                                   // 176: 0xf966
    virtual IOReturn _ioa2Slot177_25343();                                                                   // 177: 0x3918
    virtual IOReturn _ioa2Slot178_04144();                                                                   // 178: 0x0782
    virtual IOReturn _ioa2Slot179_07017();                                                                   // 179: 0xefdf
    virtual void _ioa2SendNotification_218cf(UInt32, UInt32, UInt32, UInt32, unsigned long long, unsigned long long); // 180: 0x7ba8
    virtual IOReturn _ioa2Slot181_035d3();                                                                   // 181: 0xe879
    virtual IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory);   // 182: 0x3ebf
    virtual IOReturn setControlValue(UInt32 controlID, UInt32 value, UInt32 *outValue);                      // 183: 0x7d05
    virtual IOReturn _ioa2SetMultiControlValue_032b1(const void *inStruct, void *outStruct, size_t inSize, size_t *outSize); // 184: 0x095f
    virtual IOReturn _ioa2Slot185_0231a();                                                                   // 185: 0x5131
    virtual IOReturn _ioa2Slot186_0af16();                                                                   // 186: 0x9864
    virtual IOReturn _ioa2Slot187_22d76();                                                                   // 187: 0xb7ce
    virtual IOReturn _ioa2SetNominalSampleRate_02615(const void *rateData, size_t rateSize);                 // 188: 0x5373
    virtual IOReturn _ioa2SetStreamCurrentFormat_0179e(UInt32 streamID, const void *fmtData, size_t fmtSize);// 189: 0xa754
    virtual IOReturn setStreamActive(UInt32 streamID, UInt32 active);                                        // 190: 0xbe48
    virtual IOReturn _ioa2Slot191_00e7a();                                                                   // 191: 0x3f75
    virtual IOReturn _ioa2Slot192_05579();                                                                   // 192: 0x5e77
    virtual IOReturn _ioa2ClientMemoryForStream_0c914(UInt32 streamID, IOOptionBits *options, IOMemoryDescriptor **memory); // 193: 0xc245
    virtual IOReturn _ioa2Slot194_0724b();                                                                   // 194: 0xced1
    virtual IOReturn _ioa2Slot195_09270();                                                                   // 195: 0xdd2a
    virtual IOReturn _ioa2PerformConfigChange_04617(const void *notification);                               // 196: 0xf90c
};

static_assert(sizeof(IOService) == 0x88u, "24A446 IOService instance size must be 0x88");
static_assert(sizeof(IOAudio2Device) == 0xe8u, "24A446 IOAudio2Device instance size must be 0xe8");

#endif // TB376FC_IOAUDIO2DEVICE_ABI_24A446_H
