// SPDX-License-Identifier: BSD-2-Clause-Patent
// Persistent WCN7750 Orne @ 3.2 Mbps + Non-Blocking BLE/Classic Scanner,
// HOGP/Classic HID Host -> 24A446 IOHIDDevice, Live Control (com.tb376fc.bt + UDP :37670),
// and Userspace bluetoothd Safe IORegistry / Shadow HCI Bridge.

extern "C" {
extern const uint8_t tb376fc_orne_fw_tlv[];
extern const uint32_t tb376fc_orne_fw_tlv_len;
extern const uint8_t tb376fc_orne_fw_nvm[];
extern const uint32_t tb376fc_orne_fw_nvm_len;
extern const uint8_t tb376fc_orne_fw_ver[];
extern const uint32_t tb376fc_orne_fw_ver_len;
extern volatile uint32_t tb376fc_display_panel_powered __attribute__((weak_import));
extern volatile uint32_t tb376fc_s2idle_current_state __attribute__((weak_import));
extern volatile uint32_t tb376fc_bt_diag_flags;

volatile uint32_t tb376fc_bt_fw_ready = 0u;
volatile uint32_t tb376fc_bt_sk_connected = 0u;
volatile uint32_t tb376fc_bt_std_connected = 0u;
volatile uint64_t tb376fc_bt_kctl_tx_pkts = 0ull;
volatile uint64_t tb376fc_bt_kctl_rx_bytes = 0ull;
volatile uint32_t tb376fc_bt_kctl_setopts = 0u;
volatile uint32_t tb376fc_bt_kctl_getopts = 0u;
}

static uint8_t  gOrneNvmScratch[16384];
static uint32_t gBatch3BtThreadStarted = 0u;
static volatile uint32_t gBtStopRequested = 0u;
static volatile uint32_t gBatch3BtThreadRunning = 0u;
static volatile uint32_t gBatch4VerifyRunning = 0u;
static uint32_t gBtUdpCtrlEnabled = 0u;
static IOLock  *gBtUartLock = nullptr;
static IOLock  *gBtEngineLock = nullptr;
static IOLock  *gBtWakeLock = nullptr;
static uint32_t gBtWakePending = 0u;
static uint32_t gBtWakeEvent = 0u;
static uint32_t gBtFifoWaitEvent = 0u;
static kern_ctl_ref gBtStdKctlRef = nullptr;
static uint32_t gBtStdKctlClientUnit = 0u;
static bool     gBtStdKctlConnected = false;
static kern_ctl_ref gBtCtrlKctlRef = nullptr;
static uint32_t gBtCtrlClientUnit = 0u;
static bool     gBtCtrlConnected = false;
static uint32_t gBtTxLogCount = 0u;
static uint32_t gBtRxLogCount = 0u;

static uint8_t  gLiveOrneBdAddrLsb[6] = { 0xc0u, 0x6fu, 0x37u, 0x00u, 0x00u, 0x02u };
static uint32_t gBtUserBridgeMode = 0u; // 0=safe IOReg only, 1=raw H4 passthrough, 2=Shadow HCI
static uint32_t gBtSettingsMode   = 0u; // tb376fc-bt-settings=1 -> Native Settings Bluetooth Skywalk UART.SK
static uint32_t gBtVscMode        = 0u; // tb376fc-bt-vsc-mode=0|1|2
static uint32_t gBtScoHciEnable   = 1u; // tb376fc-bt-sco=1 (kill-switch =0 -> SCO reject)
static uint32_t gBtPenSnoopEnable = 1u; // tb376fc-bt-pen-snoop=1 (kill-switch =0 -> disable AP501U ATT snoop)
static uint32_t gBtTag28Override  = 0u; // tb376fc-bt-tag28=1 -> patch ornnv10 Tag #28 [0..1] 02 02->00 00 (HCI)
static IOService *gBtRegistrySvc = nullptr;
static socket_t gBtUdpSock = nullptr;
static volatile uint32_t gPendingSelftestMode = 0u;
static Tb376fcBtEngine gBtEngine;

static uint64_t btNowMs(void) {
    uint64_t ns = 0ull;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ull;
}

static inline bool btIsDisplayAsleep(void) {
    const uint32_t s2 = (&tb376fc_s2idle_current_state != nullptr)
        ? __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE) : 0u;
    if (s2 == 4u) return false; /* TB376FC_S2IDLE_STATE_WAKING -> immediately active */
    const uint32_t pwr = (&tb376fc_display_panel_powered != nullptr)
        ? __atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) : 1u;
    return (pwr == 0u) || (s2 == 2u) || (s2 == 3u);
}

static void onEngineLogCb(void * /*ctx*/, const char *line) {
    if (line) IOLog("%s\n", line);
}

static void onEngineKbdCb(void * /*ctx*/, const uint8_t rpt[TB376FC_BT_ENG_KBD_REPORT_BYTES]) {
    tb376fc_bt_hid_inject_kbd(rpt);
}

static void onEngineMouseCb(void * /*ctx*/, const uint8_t rpt[TB376FC_BT_ENG_MOUSE_REPORT_BYTES]) {
    tb376fc_bt_hid_inject_mouse(rpt);
}

static void onEngineConsCb(void * /*ctx*/, const uint8_t rpt[TB376FC_BT_ENG_CONS_REPORT_BYTES]) {
    tb376fc_bt_hid_inject_consumer(rpt);
}

static void logBtHex(const char *tag, const uint8_t *buf, size_t len) {
    char hex[132];
    size_t pos = 0u;
    const size_t cap = (len > 40u) ? 40u : len;
    static const char kHex[] = "0123456789abcdef";
    for (size_t i = 0u; i < cap && pos + 3u < sizeof(hex); ++i) {
        if (i > 0u) hex[pos++] = ' ';
        hex[pos++] = kHex[(buf[i] >> 4) & 0xfu];
        hex[pos++] = kHex[buf[i] & 0xfu];
    }
    hex[pos] = '\0';
    IOLog("[tb376fc-bt] %s len=%u hex=[%s]\n", tag, static_cast<unsigned>(len), hex);
}

static size_t pollBtUartWindow(Tb376fcBtController *ctrl, uint8_t *outBuf, size_t cap, uint32_t maxMs, uint32_t idleBreakMs) {
    size_t total = 0u;
    uint32_t idleMs = 0u;
    for (uint32_t ms = 0u; ms < maxMs && total < cap; ++ms) {
        size_t got = 0u;
        const int rc = tb376fcBtUartRx(ctrl, outBuf + total, cap - total, &got, 8u);
        if (rc != TB376FC_BT_OK) break;
        if (got > 0u) {
            total += got;
            idleMs = 0u;
        } else {
            if (total > 0u && ++idleMs >= idleBreakMs) break;
            IOSleep(1);
        }
    }
    return total;
}

static size_t waitBtExactBytes(Tb376fcBtController *ctrl, uint8_t *buf, size_t need, uint32_t maxMs) {
    size_t total = 0u;
    for (uint32_t iter = 0u; iter < maxMs * 10u && total < need; ++iter) {
        size_t got = 0u;
        if (tb376fcBtUartRx(ctrl, buf + total, need - total, &got, 16u) != TB376FC_BT_OK) break;
        if (got > 0u) total += got;
        else doUdelay(&ctrl->ops, 100u);
    }
    return total;
}

static bool parseBtVerReply(const uint8_t *rx, size_t len, uint32_t *prod, uint16_t *patch, uint16_t *rom, uint32_t *soc) {
    for (size_t i = 0u; i + 21u <= len; ++i) {
        if (rx[i] == 0x04u && rx[i + 1u] == 0x0eu && rx[i + 4u] == 0x00u &&
            rx[i + 5u] == 0xfcu && rx[i + 6u] == 0x00u && rx[i + 7u] == 0x19u) {
            *prod = readLe32(rx + i + 9u);
            *patch = readLe16(rx + i + 13u);
            *rom = readLe16(rx + i + 15u);
            *soc = readLe32(rx + i + 17u);
            return true;
        }
    }
    return false;
}

static int streamBtSegments(Tb376fcBtController *ctrl, const char *label, const uint8_t *img, size_t imgLen, bool waitAck, uint32_t *outChunks) {
    uint8_t cmdBuf[260];
    size_t pos = 0u;
    uint32_t chunks = 0u, acksOk = 0u;
    while (pos < imgLen) {
        const size_t rem = imgLen - pos;
        const uint8_t segLen = static_cast<uint8_t>((rem > TB376FC_BT_TLV_SEG_MAX) ? TB376FC_BT_TLV_SEG_MAX : rem);
        size_t cmdLen = 0u;
        int rc = tb376fcBtBuildEdlTlvSegment(img + pos, segLen, cmdBuf, sizeof(cmdBuf), &cmdLen);
        if (rc != TB376FC_BT_OK) return rc;
        rc = tb376fcBtUartTx(ctrl, cmdBuf, cmdLen);
        if (rc != TB376FC_BT_OK) return rc;
        if (waitAck) {
            uint8_t ack[16];
            zeroBytes(ack, sizeof(ack));
            const size_t alen = waitBtExactBytes(ctrl, ack, 8u, 250u);
            if (alen >= 8u && ack[0] == 0x04u && ack[1] == 0x0eu && ack[4] == 0x00u && ack[5] == 0xfcu && ack[6] == 0x00u) {
                acksOk++;
            } else {
                IOLog("[tb376fc-bt] %s chunk=%u ack err len=%u\n", label, chunks, static_cast<unsigned>(alen));
                return TB376FC_BT_ERR_HCI_STATUS;
            }
        }
        pos += segLen;
        chunks++;
    }
    *outChunks = chunks;
    if (waitAck) {
        IOLog("[tb376fc-bt] %s streamed %u chunks (%u B) acks=%u/%u\n", label, chunks, static_cast<unsigned>(imgLen), acksOk, chunks);
    } else {
        uint8_t tail[64];
        zeroBytes(tail, sizeof(tail));
        const size_t tlen = pollBtUartWindow(ctrl, tail, sizeof(tail), 350u, 25u);
        IOLog("[tb376fc-bt] %s streamed %u chunks (%u B) final_rx=%u\n", label, chunks, static_cast<unsigned>(imgLen), static_cast<unsigned>(tlen));
    }
    return TB376FC_BT_OK;
}

static void publishBtIoRegistry(void) {
    (void)PE_parse_boot_argn("tb376fc-bt-user-bridge", &gBtUserBridgeMode, sizeof(gBtUserBridgeMode));
    if (gBtUserBridgeMode > 2u) gBtUserBridgeMode = 2u;
    (void)PE_parse_boot_argn("tb376fc-bt-settings", &gBtSettingsMode, sizeof(gBtSettingsMode));
    if (gBtSettingsMode > 1u) gBtSettingsMode = 1u;
    (void)PE_parse_boot_argn("tb376fc-bt-vsc-mode", &gBtVscMode, sizeof(gBtVscMode));
    if (gBtVscMode > 2u) gBtVscMode = 0u;
    (void)PE_parse_boot_argn("tb376fc-bt-sco", &gBtScoHciEnable, sizeof(gBtScoHciEnable));
    gBtScoHciEnable = (gBtScoHciEnable != 0u) ? 1u : 0u;
    (void)PE_parse_boot_argn("tb376fc-bt-pen-snoop", &gBtPenSnoopEnable, sizeof(gBtPenSnoopEnable));
    gBtPenSnoopEnable = (gBtPenSnoopEnable != 0u) ? 1u : 0u;
    (void)PE_parse_boot_argn("tb376fc-bt-tag28", &gBtTag28Override, sizeof(gBtTag28Override));
    gBtTag28Override = (gBtTag28Override != 0u) ? 1u : 0u;
    uint32_t btDiagFlagsArg = 0u;
    if (PE_parse_boot_argn("tb376fc-bt-dflags", &btDiagFlagsArg, sizeof(btDiagFlagsArg))) {
        __atomic_store_n(&tb376fc_bt_diag_flags, btDiagFlagsArg, __ATOMIC_RELEASE);
    }

    static const uint8_t kBtMacMsb[6] = { 0x02u, 0x00u, 0x00u, 0x37u, 0x6fu, 0xc0u };
    // 3 = H4BC over POSIX/Skywalk uart.sk.bluetooth (same standard H4 framing and
    // Skywalk transport as 1 = H4, while providing a non-NULL transport stop-notify
    // callback at vtable +0x60 so bluetoothd power-off / Airplane Mode does not hit
    // OS_REASON_PAC_EXCEPTION on an unguarded NULL branch).
    static const uint8_t kEncLe[4] = { 0x03u, 0x00u, 0x00u, 0x00u };
    static const uint8_t kSpdLe[4] = { 0x00u, 0xd4u, 0x30u, 0x00u }; // 3200000 LE
    bool chosenOk = false;
    if (IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane)) {
        chosenOk = chosen->setProperty("mac-address-bluetooth0", const_cast<uint8_t *>(kBtMacMsb), 6u);
        chosen->release();
    }

    // Hotfix: NEVER publish IODeviceTree:/product/product-id globally!
    // Setting global /product/product-id alters MobileGestalt ProductType system-wide for
    // audiomxd / VirtualAudio.plugin (0x74190 -> 0x2e), disconnecting IOAudio2Device(Speaker).
    // Instead, overlays/IOUserClient.cpo supplies kIpadProBcm4378ProdId STRICTLY to bluetoothd
    // when tb376fc-bt-settings != 0, leaving /product completely unpolluted for all other procs.
    const bool prodIdScoped = (gBtSettingsMode != 0u);

    bool dtOk = false;
    // NOTE: 24A446 bluetoothd at 0x100309290 & 0x100308f14 calls IORegistryEntrySearchCFProperty on
    // IOService("bluetooth") followed by UNGUARDED CFDataGetBytes(cf, {0,4}, ...) for BOTH
    // transport-encoding and transport-speed! They MUST be 4-byte LE OSData (CFDataRef), NEVER OSNumber!
    if (gBtUserBridgeMode >= 1u || gBtSettingsMode != 0u) {
        IORegistryEntry *armIo = IORegistryEntry::fromPath("/arm-io", gIODTPlane);
        if (!armIo) armIo = IORegistryEntry::getRegistryRoot();
        if (armIo) {
            IOService *dtBt = OSTypeAlloc(IOService);
            if (dtBt && dtBt->init()) {
                static const char kCompat[] = "qcom,wcn7750-bt\0bcm,bluetooth";
                dtBt->setName("bluetooth");
                dtBt->setProperty("name", const_cast<char *>("bluetooth"), 10u);
                dtBt->setProperty("device_type", const_cast<char *>("bluetooth"), 10u);
                dtBt->setProperty("compatible", const_cast<char *>(kCompat), sizeof(kCompat));
                dtBt->setProperty("transport-encoding", const_cast<uint8_t *>(kEncLe), 4u);
                dtBt->setProperty("transport-speed", const_cast<uint8_t *>(kSpdLe), 4u);
                dtBt->setProperty("local-mac-address", const_cast<uint8_t *>(kBtMacMsb), 6u);
                dtOk = dtBt->attachToParent(armIo, gIODTPlane);
                dtBt->release();
            } else {
                OSSafeReleaseNULL(dtBt);
            }
            if (armIo != IORegistryEntry::getRegistryRoot()) armIo->release();
        }
    }

    bool svcOk = false;
    IOService *provider = IOService::getResourceService();
    if (provider && !gBtRegistrySvc) {
        IOService *btSvc = OSTypeAlloc(IOService);
        if (btSvc && btSvc->init()) {
            btSvc->setName("bluetooth");
            btSvc->setProperty("device_type", "bluetooth");
            btSvc->setProperty("compatible", "qcom,wcn7750-bt");
            btSvc->setProperty("transport-encoding", const_cast<uint8_t *>(kEncLe), 4u);
            btSvc->setProperty("transport-speed", const_cast<uint8_t *>(kSpdLe), 4u);
            btSvc->setProperty("local-mac-address", const_cast<uint8_t *>(kBtMacMsb), 6u);
            btSvc->setProperty("BluetoothModulePowered", kOSBooleanTrue);
            btSvc->setProperty("ControllerPowerState", 1ull, 32u);
            btSvc->setProperty("UserBridgeMode", static_cast<uint64_t>(gBtUserBridgeMode), 32u);
            btSvc->setProperty("IOTTYBaseName", "bluetooth");
            btSvc->setProperty("IOCalloutDevice", "/dev/cu.bluetooth");
            btSvc->setProperty("IODialinDevice", "/dev/tty.bluetooth");
            if (btSvc->attach(provider)) {
                btSvc->registerService();
                gBtRegistrySvc = btSvc; // retained for live scan/HID telemetry updates
                svcOk = true;
            } else {
                btSvc->release();
            }
        } else {
            OSSafeReleaseNULL(btSvc);
        }

        IOService *modSvc = OSTypeAlloc(IOService);
        if (modSvc && modSvc->init()) {
            modSvc->setName("AppleBluetoothModule");
            modSvc->setProperty("Transport", "UART");
            modSvc->setProperty("BluetoothModulePowered", kOSBooleanTrue);
            modSvc->setProperty("VendorID", 0x001Dull, 32u); // Qualcomm
            if (modSvc->attach(provider)) modSvc->registerService();
            modSvc->release();
        } else {
            OSSafeReleaseNULL(modSvc);
        }
    }
    IOLog("[tb376fc-bt][ioreg] published /chosen=%u /product/id=0(bt-scoped=%u) IOService(bluetooth)=%u dt_arm_io=%u bridge=%u settings=%u\n",
          chosenOk ? 1u : 0u, prodIdScoped ? 1u : 0u, svcOk ? 1u : 0u, dtOk ? 1u : 0u,
          static_cast<unsigned>(gBtUserBridgeMode), static_cast<unsigned>(gBtSettingsMode));
}

static void syncBtIoRegistryTelemetry(void) {
    if (!gBtRegistrySvc) return;
    gBtRegistrySvc->setProperty("DiscoveredCount", static_cast<uint64_t>(gBtEngine.devCount), 32u);
    gBtRegistrySvc->setProperty("ScanCycles", static_cast<uint64_t>(gBtEngine.scanCyclesCompleted), 32u);
    const bool hidUp = (gBtEngine.connState == TB376FC_BT_ENG_CONN_BLE_READY ||
                        gBtEngine.connState == TB376FC_BT_ENG_CONN_CLASSIC_READY);
    gBtRegistrySvc->setProperty("HIDConnected", hidUp ? kOSBooleanTrue : kOSBooleanFalse);
    if (gBtEngine.connState != TB376FC_BT_ENG_CONN_IDLE) {
        char peerMac[18];
        tb376fc_bt_eng_format_mac_msb(gBtEngine.connPeerAddr, peerMac);
        gBtRegistrySvc->setProperty("HIDPeerAddr", peerMac);
        gBtRegistrySvc->setProperty("HIDPeerName", gBtEngine.connPeerName);
    }

    OSArray *arr = OSArray::withCapacity(gBtEngine.devCount > 0u ? gBtEngine.devCount : 1u);
    if (!arr) return;
    for (uint32_t i = 0u; i < gBtEngine.devCount; ++i) {
        const Tb376fcBtDiscoveredDev &d = gBtEngine.devs[i];
        OSDictionary *entry = OSDictionary::withCapacity(5u);
        if (!entry) continue;
        char macStr[18];
        tb376fc_bt_eng_format_mac_msb(d.bdAddr, macStr);
        OSString *sAddr = OSString::withCString(macStr);
        OSString *sName = OSString::withCString(d.name);
        OSNumber *nRssi = OSNumber::withNumber(static_cast<uint64_t>(static_cast<int64_t>(d.rssiDbm)), 32u);
        if (sAddr) entry->setObject("Address", sAddr);
        if (sName) entry->setObject("Name", sName);
        if (nRssi) entry->setObject("RSSI", nRssi);
        entry->setObject("IsHID", d.isHid ? kOSBooleanTrue : kOSBooleanFalse);
        arr->setObject(entry);
        OSSafeReleaseNULL(nRssi);
        OSSafeReleaseNULL(sName);
        OSSafeReleaseNULL(sAddr);
        entry->release();
    }
    gBtRegistrySvc->setProperty("DiscoveredDevices", arr);
    arr->release();
}

static bool loadOrnePersistent3200k(Tb376fcBtController *ctrl) {
    Tb376fcBtTlvPatchInfo tlvInfo{};
    Tb376fcBtNvmInfo nvmInfo{};
    Tb376fcBtVerInfo verInfo{};
    if (tb376fcBtParseOrneTlv(tb376fc_orne_fw_tlv, tb376fc_orne_fw_tlv_len, &tlvInfo) != TB376FC_BT_OK || !tlvInfo.sha256Valid) {
        IOLog("[tb376fc-bt] FW TLV verify FAILED\n");
        return false;
    }
    if (tb376fcBtParseVerFile(tb376fc_orne_fw_ver, tb376fc_orne_fw_ver_len, &verInfo) != TB376FC_BT_OK ||
        !verInfo.isOrne || tb376fc_orne_fw_nvm_len > sizeof(gOrneNvmScratch)) {
        IOLog("[tb376fc-bt] FW VER/NVM check FAILED\n");
        return false;
    }
    copyBytes(gOrneNvmScratch, tb376fc_orne_fw_nvm, tb376fc_orne_fw_nvm_len);
    if (tb376fcBtParseOrneNvm(gOrneNvmScratch, tb376fc_orne_fw_nvm_len, &nvmInfo) != TB376FC_BT_OK) {
        IOLog("[tb376fc-bt] FW NVM parse FAILED\n");
        return false;
    }
    /* Exact Orne UpdateNewNvmFormat patches (verified from TB376FC android.hardware.bluetooth@1.0-impl-qti.so):
     *   - TAG 2  data[0..5]: factory BD_ADDR (LAA fallback, LSB first)
     *   - TAG 17 data[1]:    NVM baud rate code (0x11 = 3.2 Mbps; stock was 0x15 = 8 Mbps)
     *   - TAG 27 data[0]:    Controller Deep Sleep / 32 kHz LPO enable bit 0 (tb376fc-bt-tag27-ds=1 keeps stock =1; default 0 clears)
     *   - TAG 27 data[1]:    UART SIBS enable bit 0 (always cleared -> no 0xFE/0xFD/0xFC IBS bytes!) */
    uint32_t btTag27DeepSleep = 0u;
    (void)PE_parse_boot_argn("tb376fc-bt-tag27-ds", &btTag27DeepSleep, sizeof(btTag27DeepSleep));
    btTag27DeepSleep = (btTag27DeepSleep != 0u) ? 1u : 0u;
    if (nvmInfo.hasBdAddrTag) copyBytes(gOrneNvmScratch + nvmInfo.bdAddrValueOffset, ctrl->cfg.bdAddr, 6u);
    if (nvmInfo.hasUartCfgTag && nvmInfo.uartCfgValueOffset + 2u <= tb376fc_orne_fw_nvm_len) {
        gOrneNvmScratch[nvmInfo.uartCfgValueOffset + 1u] = TB376FC_QCA_BAUD_3200000;
    }
    if (nvmInfo.hasIbsTag && nvmInfo.ibsValueOffset + 2u <= tb376fc_orne_fw_nvm_len) {
        const uint8_t ibsBefore0 = gOrneNvmScratch[nvmInfo.ibsValueOffset + 0u];
        const uint8_t ibsBefore1 = gOrneNvmScratch[nvmInfo.ibsValueOffset + 1u];
        tb376fcBtPatchNvmTag27(gOrneNvmScratch + nvmInfo.ibsValueOffset,
                               tb376fc_orne_fw_nvm_len - nvmInfo.ibsValueOffset,
                               btTag27DeepSleep);
        IOLog("[tb376fc-bt] NVM Tag27 ds=%u IBS=0: [%02x %02x]->[%02x %02x]\n",
              static_cast<unsigned>(btTag27DeepSleep),
              static_cast<unsigned>(ibsBefore0), static_cast<unsigned>(ibsBefore1),
              static_cast<unsigned>(gOrneNvmScratch[nvmInfo.ibsValueOffset + 0u]),
              static_cast<unsigned>(gOrneNvmScratch[nvmInfo.ibsValueOffset + 1u]));
    }
    if (gBtTag28Override != 0u && nvmInfo.hasScoCfgTag &&
        nvmInfo.scoCfgValueOffset + 2u <= tb376fc_orne_fw_nvm_len) {
        const uint8_t t28Before0 = gOrneNvmScratch[nvmInfo.scoCfgValueOffset + 0u];
        const uint8_t t28Before1 = gOrneNvmScratch[nvmInfo.scoCfgValueOffset + 1u];
        gOrneNvmScratch[nvmInfo.scoCfgValueOffset + 0u] = 0x00u;
        gOrneNvmScratch[nvmInfo.scoCfgValueOffset + 1u] = 0x00u;
        IOLog("[tb376fc-bt] NVM Tag28 HCI SCO: [%02x %02x]->[00 00] len=%u\n",
              static_cast<unsigned>(t28Before0), static_cast<unsigned>(t28Before1),
              static_cast<unsigned>(nvmInfo.scoCfgLen));
    }

    uint8_t rxBuf[128], cmdBuf[32];
    size_t cmdLen = 0u;
    (void)pollBtUartWindow(ctrl, rxBuf, sizeof(rxBuf), 50u, 15u);

    (void)tb376fcBtBuildEdlVerReq(cmdBuf, sizeof(cmdBuf), &cmdLen);
    int rc = tb376fcBtUartTx(ctrl, cmdBuf, cmdLen);
    zeroBytes(rxBuf, sizeof(rxBuf));
    size_t n = (rc == TB376FC_BT_OK) ? pollBtUartWindow(ctrl, rxBuf, sizeof(rxBuf), 300u, 25u) : 0u;
    uint32_t prod = 0u, soc = 0u;
    uint16_t patch = 0u, rom = 0u;
    if (!parseBtVerReply(rxBuf, n, &prod, &patch, &rom, &soc)) {
        IOLog("[tb376fc-bt] 115200 EDL ver FAILED tx_rc=%d rx=%u\n", rc, static_cast<unsigned>(n));
        return false;
    }

    const uint32_t targetBaud = TB376FC_BT_BAUD_OPER;
    (void)tb376fcBtBuildEdlSetBaudrate(targetBaud, cmdBuf, sizeof(cmdBuf), &cmdLen);
    (void)tb376fcBtUartTx(ctrl, cmdBuf, cmdLen);
    IOSleep(5);
    (void)pollBtUartWindow(ctrl, rxBuf, sizeof(rxBuf), 20u, 5u);
    if (tb376fcBtUartSetBaud(ctrl, targetBaud) != TB376FC_BT_OK) return false;
    (void)pollBtUartWindow(ctrl, rxBuf, sizeof(rxBuf), 120u, 15u);
    IOSleep(15);

    (void)tb376fcBtBuildEdlVerReq(cmdBuf, sizeof(cmdBuf), &cmdLen);
    rc = tb376fcBtUartTx(ctrl, cmdBuf, cmdLen);
    zeroBytes(rxBuf, sizeof(rxBuf));
    n = (rc == TB376FC_BT_OK) ? pollBtUartWindow(ctrl, rxBuf, sizeof(rxBuf), 300u, 25u) : 0u;
    if (!parseBtVerReply(rxBuf, n, &prod, &patch, &rom, &soc)) {
        IOLog("[tb376fc-bt] 3.2Mbps verify FAILED tx_rc=%d rx=%u\n", rc, static_cast<unsigned>(n));
        return false;
    }
    tb376fc_bt_baud_rate = targetBaud;

    const uint8_t patchCfgParams[5] = { 0x28u, 0x01u, 0x00u, 0x00u, 0x00u };
    (void)tb376fcBtH4PackCommand(TB376FC_QCA_OP_EDL_PATCH_CMD, patchCfgParams, 5u, cmdBuf, sizeof(cmdBuf), &cmdLen);
    (void)tb376fcBtUartTx(ctrl, cmdBuf, cmdLen);
    (void)pollBtUartWindow(ctrl, rxBuf, sizeof(rxBuf), 200u, 20u);

    uint32_t tlvChunks = 0u, nvmChunks = 0u;
    if (streamBtSegments(ctrl, "fw-tlv", tb376fc_orne_fw_tlv, tb376fc_orne_fw_tlv_len, false, &tlvChunks) != TB376FC_BT_OK ||
        streamBtSegments(ctrl, "fw-nvm", gOrneNvmScratch, tb376fc_orne_fw_nvm_len, true, &nvmChunks) != TB376FC_BT_OK) {
        return false;
    }
    IOSleep(30);

    (void)tb376fcBtBuildHciReset(cmdBuf, sizeof(cmdBuf), &cmdLen);
    const int rstTxRc = tb376fcBtUartTx(ctrl, cmdBuf, cmdLen);
    const size_t rstRxN = pollBtUartWindow(ctrl, rxBuf, sizeof(rxBuf), 800u, 50u);

    (void)tb376fcBtBuildReadLocalVersion(cmdBuf, sizeof(cmdBuf), &cmdLen);
    const int verTxRc = tb376fcBtUartTx(ctrl, cmdBuf, cmdLen);
    zeroBytes(rxBuf, sizeof(rxBuf));
    n = pollBtUartWindow(ctrl, rxBuf, sizeof(rxBuf), 300u, 25u);
    for (size_t i = 0u; i + 15u <= n; ++i) {
        if (rxBuf[i] == 0x04u && rxBuf[i + 1u] == 0x0eu && rxBuf[i + 4u] == 0x01u &&
            rxBuf[i + 5u] == 0x10u && rxBuf[i + 6u] == 0x00u) {
            IOLog("[tb376fc-bt][fw] PERSISTENT 3.2Mbps RAM FW READY hci_ver=0x%02x mfg=0x%04x lmp_sub=0x%04x\n",
                  static_cast<unsigned>(rxBuf[i + 7u]),
                  static_cast<unsigned>(readLe16(rxBuf + i + 11u)),
                  static_cast<unsigned>(readLe16(rxBuf + i + 13u)));
            ctrl->firmwareLoaded = true;
            tb376fc_bt_fw_loaded = 1u;
            break;
        }
    }
    if (!ctrl->firmwareLoaded) {
        IOLog("[tb376fc-bt] post-nvm ReadLocalVersion FAILED rst_tx=%d rst_rx=%u ver_tx=%d ver_rx=%u\n",
              rstTxRc, static_cast<unsigned>(rstRxN), verTxRc, static_cast<unsigned>(n));
        if (n > 0u) logBtHex("post-nvm-ver-rx", rxBuf, n);
        return false;
    }

    (void)tb376fcBtBuildReadBdAddr(cmdBuf, sizeof(cmdBuf), &cmdLen);
    (void)tb376fcBtUartTx(ctrl, cmdBuf, cmdLen);
    zeroBytes(rxBuf, sizeof(rxBuf));
    n = pollBtUartWindow(ctrl, rxBuf, sizeof(rxBuf), 200u, 20u);
    for (size_t i = 0u; i + 13u <= n; ++i) {
        if (rxBuf[i] == 0x04u && rxBuf[i + 1u] == 0x0eu && rxBuf[i + 4u] == 0x09u &&
            rxBuf[i + 5u] == 0x10u && rxBuf[i + 6u] == 0x00u) {
            copyBytes(gLiveOrneBdAddrLsb, rxBuf + i + 7u, 6u);
            tb376fc_bt_bdaddr_valid = 1u;
            IOLog("[tb376fc-bt][fw] LIVE BD_ADDR=%02x:%02x:%02x:%02x:%02x:%02x (staying powered ON for HCI scanner+HID)\n",
                  rxBuf[i + 12u], rxBuf[i + 11u], rxBuf[i + 10u], rxBuf[i + 9u], rxBuf[i + 8u], rxBuf[i + 7u]);
            break;
        }
    }
    return true;
}

static void drainPendingEngineTxLocked(Tb376fcBtController *ctrl) {
    if (!ctrl || !ctrl->uartInitialized) return;
    uint8_t wire[TB376FC_BT_ENG_MAX_TX_WIRE];
    uint16_t wlen = 0u;
    while (tb376fc_bt_eng_pop_tx(&gBtEngine, wire, sizeof(wire), &wlen)) {
        if (gBtUartLock) IOLockLock(gBtUartLock);
        (void)tb376fcBtUartTx(ctrl, wire, wlen);
        if (gBtUartLock) IOLockUnlock(gBtUartLock);
    }
}

static bool btUdpCmdStartsWithCI(const char *s, const char *prefix) {
    if (!s || !prefix) return false;
    while (*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n') ++s;
    while (*prefix) {
        char a = *s++;
        char b = *prefix++;
        if (a >= 'a' && a <= 'z') a = static_cast<char>(a - 'a' + 'A');
        if (b >= 'a' && b <= 'z') b = static_cast<char>(b - 'a' + 'A');
        if (a != b) return false;
    }
    return true;
}

static void ensureBtUdpControlSocket(void) {
    if (gBtUdpCtrlEnabled == 0u || gBtUdpSock != nullptr) return;
    socket_t so = nullptr;
    if (sock_socket(PF_INET, SOCK_DGRAM, IPPROTO_UDP, nullptr, nullptr, &so) != 0 || !so) {
        return;
    }
    struct sockaddr_in sin{};
    sin.sin_len    = sizeof(sin);
    sin.sin_family = AF_INET;
    sin.sin_port   = htons(static_cast<uint16_t>(TB376FC_BT_ENG_UDP_PORT));
    sin.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (sock_bind(so, reinterpret_cast<const struct sockaddr *>(&sin)) != 0) {
        sock_close(so);
        return;
    }
    gBtUdpSock = so;
    IOLog("[tb376fc-bt][ctl] debug UDP control listening on 127.0.0.1:%u\n",
          TB376FC_BT_ENG_UDP_PORT);
}

extern "C" volatile uint32_t tb376fc_bt_diag_flags;

static void pollBtUdpControlSocket(Tb376fcBtController *ctrl) {
    if (gBtUdpCtrlEnabled == 0u || !gBtUdpSock) return;
    for (unsigned pkt = 0u; pkt < 4u; ++pkt) {
        char cmdBuf[256];
        zeroBytes(cmdBuf, sizeof(cmdBuf));
        struct sockaddr_in peer{};
        struct iovec iov{};
        iov.iov_base = cmdBuf;
        iov.iov_len  = sizeof(cmdBuf) - 1u;
        struct msghdr msg{};
        msg.msg_name    = &peer;
        msg.msg_namelen = sizeof(peer);
        msg.msg_iov     = &iov;
        msg.msg_iovlen  = 1;
        size_t rxLen = 0u;
        const errno_t err = sock_receive(gBtUdpSock, &msg, MSG_DONTWAIT, &rxLen);
        if (err != 0 || rxLen == 0u) break;
        cmdBuf[rxLen < sizeof(cmdBuf) ? rxLen : (sizeof(cmdBuf) - 1u)] = '\0';

        static char sReplyBuf[3072];
        uint32_t selftestReq = 0u;
        int rlen = 0;
        if (btUdpCmdStartsWithCI(cmdBuf, "INJECT_KEY") ||
            btUdpCmdStartsWithCI(cmdBuf, "INJECT_MOUSE")) {
            rlen = snprintf(sReplyBuf, sizeof(sReplyBuf), "ERR FORBIDDEN_OVER_UDP\n");
        } else if (cmdBuf[0] == 'b' && cmdBuf[1] == 'f' && cmdBuf[2] == 'l' &&
            cmdBuf[3] == 'a' && cmdBuf[4] == 'g' && cmdBuf[5] == 's') {
            if (cmdBuf[6] == ' ') {
                uint32_t val = 0u;
                const char *s = cmdBuf + 7;
                if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) s += 2;
                while (*s) {
                    uint32_t d = 16u;
                    if (*s >= '0' && *s <= '9') d = static_cast<uint32_t>(*s - '0');
                    else if (*s >= 'a' && *s <= 'f') d = static_cast<uint32_t>(*s - 'a' + 10);
                    else if (*s >= 'A' && *s <= 'F') d = static_cast<uint32_t>(*s - 'A' + 10);
                    else break;
                    val = (val << 4u) | d;
                    ++s;
                }
                __atomic_store_n(&tb376fc_bt_diag_flags, val, __ATOMIC_RELEASE);
                IOLog("[tb376fc-bt][ctl] diag_flags=0x%08x\n", static_cast<unsigned>(val));
            }
            const uint32_t cur = __atomic_load_n(&tb376fc_bt_diag_flags, __ATOMIC_ACQUIRE);
            rlen = snprintf(sReplyBuf, sizeof(sReplyBuf), "bflags=0x%08x\n", static_cast<unsigned>(cur));
        } else {
            if (gBtEngineLock) IOLockLock(gBtEngineLock);
            rlen = tb376fc_bt_eng_handle_control_cmd(&gBtEngine, cmdBuf, btNowMs(),
                                                     sReplyBuf, sizeof(sReplyBuf), &selftestReq);
            drainPendingEngineTxLocked(ctrl);
            if (gBtEngineLock) IOLockUnlock(gBtEngineLock);
        }
        if (selftestReq != 0u) {
            __atomic_store_n(&gPendingSelftestMode, selftestReq, __ATOMIC_RELEASE);
        }
        if (rlen > 0) {
            struct iovec outIov{};
            outIov.iov_base = sReplyBuf;
            outIov.iov_len  = static_cast<size_t>(rlen);
            struct msghdr outMsg{};
            outMsg.msg_name    = &peer;
            outMsg.msg_namelen = msg.msg_namelen;
            outMsg.msg_iov     = &outIov;
            outMsg.msg_iovlen  = 1;
            size_t sent = 0u;
            (void)sock_send(gBtUdpSock, &outMsg, MSG_DONTWAIT, &sent);
        }
    }
}

static errno_t btCtrlConnect(kern_ctl_ref /*kctlref*/, struct sockaddr_ctl *sac, void **unitinfo) {
    if (!sac || !unitinfo) return EINVAL;
    gBtCtrlClientUnit = sac->sc_unit;
    gBtCtrlConnected  = true;
    *unitinfo = &gXnuCtrl;
    return 0;
}

static errno_t btCtrlDisconnect(kern_ctl_ref /*kctlref*/, u_int32_t unit, void * /*unitinfo*/) {
    if (unit == gBtCtrlClientUnit) {
        gBtCtrlConnected  = false;
        gBtCtrlClientUnit = 0u;
    }
    return 0;
}

static errno_t btCtrlSend(kern_ctl_ref kctlref, u_int32_t unit, void * /*unitinfo*/, mbuf_t m, int /*flags*/) {
    if (!m) return EINVAL;
    const size_t n = mbuf_pkthdr_len(m);
    char cmd[256];
    zeroBytes(cmd, sizeof(cmd));
    if (n > 0u) {
        const size_t copyN = (n < sizeof(cmd) - 1u) ? n : (sizeof(cmd) - 1u);
        (void)mbuf_copydata(m, 0u, copyN, cmd);
        cmd[copyN] = '\0';
    }
    mbuf_freem(m);

    constexpr size_t kReplyCap = 3072u;
    char *kctlReply = static_cast<char *>(IOMallocData(kReplyCap));
    if (!kctlReply) return ENOMEM;
    uint32_t selftestReq = 0u;
    int rlen = 0;
    if (gBtEngineLock) IOLockLock(gBtEngineLock);
    rlen = tb376fc_bt_eng_handle_control_cmd(&gBtEngine, cmd, btNowMs(),
                                             kctlReply, kReplyCap, &selftestReq);
    drainPendingEngineTxLocked(&gXnuCtrl);
    if (gBtEngineLock) IOLockUnlock(gBtEngineLock);
    if (selftestReq != 0u) {
        __atomic_store_n(&gPendingSelftestMode, selftestReq, __ATOMIC_RELEASE);
    }
    if (rlen > 0 && kctlref != nullptr) {
        (void)ctl_enqueuedata(kctlref, unit, kctlReply, static_cast<size_t>(rlen), 0u);
    }
    IOFreeData(kctlReply, kReplyCap);
    return 0;
}

static errno_t btBridgeSetOpt(kern_ctl_ref kctlref, u_int32_t unit, void *unitinfo, int opt, void *data, size_t len) {
    (void)unitinfo;
    __atomic_fetch_add(&tb376fc_bt_kctl_setopts, 1u, __ATOMIC_RELAXED);
    const char *which = (kctlref == gBtKctlRef) ? "uart.sk" : "uart";
    char pname[32];
    zeroBytes(pname, sizeof(pname));
    proc_selfname(pname, sizeof(pname));
    IOLog("[tb376fc-bt][kctl] SETOPT sock=%s unit=%u pid=%d(%s) opt=0x%x len=%u\n",
          which, unit, proc_selfpid(), pname, static_cast<unsigned>(opt), static_cast<unsigned>(len));
    // Support IOSSIOSPEED (0x80085402) baud changes in raw passthrough mode=1
    if (gBtUserBridgeMode == 1u && static_cast<uint32_t>(opt) == 0x80085402u && data && len >= 4u) {
        const uint32_t reqBaud = readLe32(static_cast<const uint8_t *>(data));
        if (reqBaud >= 115200u && reqBaud <= 4000000u && gXnuCtrl.uartInitialized) {
            if (gBtUartLock) IOLockLock(gBtUartLock);
            (void)tb376fcBtUartSetBaud(&gXnuCtrl, reqBaud);
            if (gBtUartLock) IOLockUnlock(gBtUartLock);
        }
    }
    return 0;
}

static errno_t btBridgeGetOpt(kern_ctl_ref kctlref, u_int32_t unit, void *unitinfo, int opt, void *data, size_t *len) {
    (void)unitinfo;
    __atomic_fetch_add(&tb376fc_bt_kctl_getopts, 1u, __ATOMIC_RELAXED);
    const char *which = (kctlref == gBtKctlRef) ? "uart.sk" : "uart";
    const size_t reqLen = len ? *len : 0u;
    if (data && reqLen > 0u) zeroBytes(data, reqLen);
    // TIOCMGET (0x4004746a): report DTR|RTS|CTS|DSR (0x066) ready for AppleConvergedTransport
    if (static_cast<uint32_t>(opt) == 0x4004746au && data && reqLen >= 4u) {
        uint8_t *b = static_cast<uint8_t *>(data);
        b[0] = 0x66u; b[1] = 0x00u; b[2] = 0x00u; b[3] = 0x00u;
    }
    IOLog("[tb376fc-bt][kctl] GETOPT sock=%s unit=%u opt=0x%x req_len=%u\n",
          which, unit, static_cast<unsigned>(opt), static_cast<unsigned>(reqLen));
    return 0;
}

static errno_t btBridgeConnect(kern_ctl_ref kctlref, struct sockaddr_ctl *sac, void **unitinfo) {
    if (!sac || !unitinfo) return EINVAL;
    const bool isSk = (kctlref == gBtKctlRef);
    char pname[32];
    zeroBytes(pname, sizeof(pname));
    proc_selfname(pname, sizeof(pname));
    IOLog("[tb376fc-bt][kctl] CONNECT sock=%s unit=%u pid=%d(%s) fw_ready=%u bridge_mode=%u\n",
          isSk ? "uart.sk" : "uart", sac->sc_unit, proc_selfpid(), pname,
          static_cast<unsigned>(tb376fc_bt_fw_ready), static_cast<unsigned>(gBtUserBridgeMode));
    if (isSk) {
        gBtKctlClientUnit = sac->sc_unit;
        gBtKctlConnected = true;
        __atomic_store_n(&tb376fc_bt_sk_connected, 1u, __ATOMIC_RELEASE);
    } else {
        gBtStdKctlClientUnit = sac->sc_unit;
        gBtStdKctlConnected = true;
        __atomic_store_n(&tb376fc_bt_std_connected, 1u, __ATOMIC_RELEASE);
    }
    *unitinfo = &gXnuCtrl;
    return 0;
}

static errno_t btBridgeDisconnect(kern_ctl_ref kctlref, u_int32_t unit, void *unitinfo) {
    (void)unitinfo;
    const bool isSk = (kctlref == gBtKctlRef);
    if (isSk && unit == gBtKctlClientUnit) {
        gBtKctlConnected = false;
        gBtKctlClientUnit = 0u;
        __atomic_store_n(&tb376fc_bt_sk_connected, 0u, __ATOMIC_RELEASE);
    } else if (!isSk && unit == gBtStdKctlClientUnit) {
        gBtStdKctlConnected = false;
        gBtStdKctlClientUnit = 0u;
        __atomic_store_n(&tb376fc_bt_std_connected, 0u, __ATOMIC_RELEASE);
    }
    return 0;
}

static errno_t btBridgeSend(kern_ctl_ref kctlref, u_int32_t unit, void *unitinfo, mbuf_t m, int flags) {
    (void)unitinfo;
    (void)flags;
    if (!m) return EINVAL;
    const bool isSk = (kctlref == gBtKctlRef);
    const size_t totalLen = mbuf_pkthdr_len(m);
    errno_t rc = 0;
    if (totalLen > 0u && totalLen <= TB376FC_BT_H4_MAX_PACKET) {
        uint8_t txBuf[TB376FC_BT_H4_MAX_PACKET];
        if (mbuf_copydata(m, 0u, totalLen, txBuf) == 0) {
            const uint32_t li = __atomic_fetch_add(&gBtTxLogCount, 1u, __ATOMIC_RELAXED);
            if (li < 24u) {
                const uint16_t op = (totalLen >= 3u) ? readLe16(txBuf + 1u) : 0u;
                IOLog("[tb376fc-bt][kctl] TX<-%s len=%u h4=0x%02x op=0x%04x mode=%u\n",
                      isSk ? "uart.sk" : "uart", static_cast<unsigned>(totalLen),
                      static_cast<unsigned>(txBuf[0]), static_cast<unsigned>(op),
                      static_cast<unsigned>(gBtUserBridgeMode));
                if (li < 8u) logBtHex("kctl-tx", txBuf, totalLen);
            }
            if (gBtUserBridgeMode == 2u) {
                // Virtual Shadow HCI Responder: absorb Broadcom 0xFCxx & replay cached scan results!
                constexpr size_t kShadowCap = 1536u;
                uint8_t *shadowEvts = static_cast<uint8_t *>(IOMallocData(kShadowCap));
                if (!shadowEvts) {
                    rc = ENOMEM;
                } else {
                    size_t evtLen = 0u;
                    if (gBtEngineLock) IOLockLock(gBtEngineLock);
                    evtLen = tb376fc_bt_eng_shadow_hci_handle_cmd(&gBtEngine, txBuf, totalLen,
                                                                 shadowEvts, kShadowCap);
                    if (gBtEngineLock) IOLockUnlock(gBtEngineLock);
                    if (evtLen > 0u && kctlref != nullptr) {
                        (void)ctl_enqueuedata(kctlref, unit, shadowEvts, evtLen, 0u);
                    }
                    IOFreeData(shadowEvts, kShadowCap);
                    __atomic_fetch_add(&tb376fc_bt_kctl_tx_pkts, 1ull, __ATOMIC_RELAXED);
                }
            } else if (gXnuCtrl.uartInitialized) {
                if (gBtUartLock) IOLockLock(gBtUartLock);
                const int trc = tb376fcBtUartTx(&gXnuCtrl, txBuf, totalLen);
                if (gBtUartLock) IOLockUnlock(gBtUartLock);
                if (trc == TB376FC_BT_OK) {
                    __atomic_fetch_add(&tb376fc_bt_kctl_tx_pkts, 1ull, __ATOMIC_RELAXED);
                } else {
                    rc = EIO;
                }
            }
        } else {
            rc = EIO;
        }
    }
    mbuf_freem(m);
    return rc;
}

static void onSkywalkTxWakeCb(void * /*ctx*/) {
    if (!gBtWakeLock) return;
    IOLockLock(gBtWakeLock);
    gBtWakePending = 1u;
    IOLockWakeup(gBtWakeLock, &gBtWakeEvent, true);
    IOLockWakeup(gBtWakeLock, &gBtFifoWaitEvent, true);
    IOLockUnlock(gBtWakeLock);
}

extern "C" void tb376fc_bt_notify_wake(void) {
    onSkywalkTxWakeCb(nullptr);
}

static void waitBtWorkerEventUs(uint32_t waitUs, bool checkTxQueue) {
    if (!gBtWakeLock) {
        IOSleep((waitUs + 999u) / 1000u);
        return;
    }
    if (!checkTxQueue) {
        /* Waiting for GENI HW TX FIFO drain @ 3.2 Mbps (64 B / 200 us):
         * sleep cleanly for waitUs without premature wakeups from bluetoothd TX
         * bursts and without consuming gBtWakePending. */
        IOLockLock(gBtWakeLock);
        uint64_t deadline = 0ull;
        clock_interval_to_deadline(waitUs, kMicrosecondScale, &deadline);
        (void)IOLockSleepDeadline(gBtWakeLock, &gBtFifoWaitEvent, deadline, THREAD_UNINT);
        IOLockUnlock(gBtWakeLock);
        return;
    }
    IOLockLock(gBtWakeLock);
    const uint32_t pending = gBtWakePending;
    gBtWakePending = 0u;
    IOLockUnlock(gBtWakeLock);
    if (pending != 0u) return;
    if (tb376fc_bt_skywalk_uart_tx_avail() != 0u) return;

    IOLockLock(gBtWakeLock);
    if (gBtWakePending == 0u) {
        uint64_t deadline = 0ull;
        clock_interval_to_deadline(waitUs, kMicrosecondScale, &deadline);
        (void)IOLockSleepDeadline(gBtWakeLock, &gBtWakeEvent, deadline, THREAD_UNINT);
    }
    gBtWakePending = 0u;
    IOLockUnlock(gBtWakeLock);
}

static void registerDualBtKernControls(void) {
    if (!gBtUartLock)   gBtUartLock   = IOLockAlloc();
    if (!gBtEngineLock) gBtEngineLock = IOLockAlloc();
    if (!gBtWakeLock)   gBtWakeLock   = IOLockAlloc();

    if (gBtSettingsMode != 0u) {
        const int skrc = tb376fc_bt_skywalk_init(gLiveOrneBdAddrLsb, gBtVscMode);
        if (skrc == 0) {
            tb376fc_bt_skywalk_set_config(gBtScoHciEnable, gBtPenSnoopEnable);
            tb376fc_bt_skywalk_set_tx_wake_cb(onSkywalkTxWakeCb, nullptr);
            tb376fc_bt_kctl_registered = 1u;
            IOLog("[tb376fc-bt] config sco=%u pen_snoop=%u tag28=%u dflags=0x%x async_tx=1088B\n",
                  static_cast<unsigned>(gBtScoHciEnable),
                  static_cast<unsigned>(gBtPenSnoopEnable),
                  static_cast<unsigned>(gBtTag28Override),
                  static_cast<unsigned>(__atomic_load_n(&tb376fc_bt_diag_flags, __ATOMIC_ACQUIRE)));
        } else {
            IOLog("[tb376fc-bt][sk] WARN: skywalk init failed rc=%d (falling back safely)\n", skrc);
            gBtSettingsMode = 0u;
        }
    }

    if (gBtSettingsMode == 0u) {
        // Non-privileged in mode>=1 so uid 501 bluetoothd can open Skywalk/standard BT UART sockets
        const uint32_t uartFlags = (gBtUserBridgeMode >= 1u)
                                   ? CTL_FLAG_REG_SOCK_STREAM
                                   : (CTL_FLAG_PRIVILEGED | CTL_FLAG_REG_SOCK_STREAM);

        if (gBtKctlRef == nullptr) {
            struct kern_ctl_reg reg{};
            strlcpy(reg.ctl_name, TB376FC_BT_KCTL_SK_NAME, sizeof(reg.ctl_name));
            reg.ctl_flags      = uartFlags;
            reg.ctl_sendsize   = 65536u;
            reg.ctl_recvsize   = 65536u;
            reg.ctl_connect    = btBridgeConnect;
            reg.ctl_disconnect = btBridgeDisconnect;
            reg.ctl_send       = btBridgeSend;
            reg.ctl_setopt     = btBridgeSetOpt;
            reg.ctl_getopt     = btBridgeGetOpt;
            if (ctl_register(&reg, &gBtKctlRef) == 0 && gBtKctlRef != nullptr) {
                tb376fc_bt_kctl_registered = 1u;
                IOLog("[tb376fc-bt][kctl] registered %s (priv=%u)\n",
                      TB376FC_BT_KCTL_SK_NAME, (gBtUserBridgeMode == 0u) ? 1u : 0u);
            }
        }
        if (gBtStdKctlRef == nullptr) {
            struct kern_ctl_reg reg{};
            strlcpy(reg.ctl_name, "com.apple.uart.bluetooth", sizeof(reg.ctl_name));
            reg.ctl_flags      = uartFlags;
            reg.ctl_sendsize   = 65536u;
            reg.ctl_recvsize   = 65536u;
            reg.ctl_connect    = btBridgeConnect;
            reg.ctl_disconnect = btBridgeDisconnect;
            reg.ctl_send       = btBridgeSend;
            reg.ctl_setopt     = btBridgeSetOpt;
            reg.ctl_getopt     = btBridgeGetOpt;
            (void)ctl_register(&reg, &gBtStdKctlRef);
        }
    }
    if (gBtCtrlKctlRef == nullptr) {
        struct kern_ctl_reg reg{};
        strlcpy(reg.ctl_name, TB376FC_BT_ENG_KCTL_CTRL_NAME, sizeof(reg.ctl_name));
        reg.ctl_flags      = CTL_FLAG_PRIVILEGED | CTL_FLAG_REG_SOCK_STREAM;
        reg.ctl_sendsize   = 16384u;
        reg.ctl_recvsize   = 32768u;
        reg.ctl_connect    = btCtrlConnect;
        reg.ctl_disconnect = btCtrlDisconnect;
        reg.ctl_send       = btCtrlSend;
        const errno_t err  = ctl_register(&reg, &gBtCtrlKctlRef);
        IOLog("[tb376fc-bt][ctl] registered %s err=%d (priv=1)\n", TB376FC_BT_ENG_KCTL_CTRL_NAME, err);
    }
}

static void batch3BtPumpThreadEntry(void *param, wait_result_t /*wr*/) {
    Tb376fcBtController *ctrl = static_cast<Tb376fcBtController *>(param);
    IOLog("[tb376fc-bt][engine] worker thread started; loading Orne 3.2Mbps FW persistently...\n");

    if (__atomic_load_n(&gBtStopRequested, __ATOMIC_ACQUIRE) != 0u) {
        __atomic_store_n(&gBatch3BtThreadRunning, 0u, __ATOMIC_RELEASE);
        thread_terminate(current_thread());
        return;
    }

    if (gBtUartLock) IOLockLock(gBtUartLock);
    bool ok = true;
    if (!ctrl->btEnAsserted) {
        const int enRc = (ctrl->btEnApid >= 0)
            ? tb376fcBtSequenceBtEn(&ctrl->ops, ctrl->spmiHwVersion,
                                    static_cast<uint32_t>(ctrl->btEnApid), true)
            : TB376FC_BT_ERR_SPMI_APID;
        if (enRc != TB376FC_BT_OK) {
            IOLog("[tb376fc-bt][engine] ERROR: async BT_EN sequence failed rc=%d apid=%d\n",
                  enRc, ctrl->btEnApid);
            tb376fc_bt_start_status = enRc;
            ok = false;
        } else {
            ctrl->btEnAsserted = true;
            tb376fc_bt_en_state = 1u;
        }
    }
    if (ok) {
        ok = loadOrnePersistent3200k(ctrl);
    }
    if (gBtUartLock) IOLockUnlock(gBtUartLock);

    if (!ok || __atomic_load_n(&gBtStopRequested, __ATOMIC_ACQUIRE) != 0u) {
        if (!ok) {
            IOLog("[tb376fc-bt][engine] ERROR: persistent Orne 3.2Mbps FW load failed\n");
        }
        __atomic_store_n(&gBatch3BtThreadRunning, 0u, __ATOMIC_RELEASE);
        thread_terminate(current_thread());
        return;
    }
    __atomic_store_n(&tb376fc_bt_fw_ready, 1u, __ATOMIC_RELEASE);
    if (gBtSettingsMode != 0u) {
        tb376fc_bt_skywalk_set_fw_ready(1u, gLiveOrneBdAddrLsb);
    }
    (void)gBtKctlConnected;
    (void)gBtStdKctlConnected;
    (void)gBtCtrlConnected;
    (void)gBtRxLogCount;

    // Parse BT Scanner + HID Host + Idle-Sleep boot-args (tb376fc-bt-scan defaults ON=1)
    uint32_t btScanArg       = (gBtSettingsMode != 0u) ? 0u : 1u;
    uint32_t btScanMsArg     = 2400u;
    uint32_t btAutoHidArg    = 0u;
    uint32_t btSelftestArg   = 0u;
    uint32_t btIdleSleepArg  = 1u; // default low-power 50ms backoff once initial scan completes!
    uint32_t btHbArg         = 0u;
    uint32_t btUdpCtrlArg    = 0u;
    char targetMacStr[24]    = {0};
    char targetNameStr[32]   = {0};
    (void)PE_parse_boot_argn("tb376fc-bt-scan", &btScanArg, sizeof(btScanArg));
    if (gBtSettingsMode != 0u) {
        btScanArg = 0u; // Native bluetoothd owns the Orne radio when tb376fc-bt-settings=1!
    }
    (void)PE_parse_boot_argn("tb376fc-bt-scan-ms", &btScanMsArg, sizeof(btScanMsArg));
    (void)PE_parse_boot_argn("tb376fc-bt-autoconnect-hid", &btAutoHidArg, sizeof(btAutoHidArg));
    (void)PE_parse_boot_argn("tb376fc-bt-hid-selftest", &btSelftestArg, sizeof(btSelftestArg));
    (void)PE_parse_boot_argn("tb376fc-bt-idle-sleep", &btIdleSleepArg, sizeof(btIdleSleepArg));
    (void)PE_parse_boot_argn("tb376fc-bt-hb", &btHbArg, sizeof(btHbArg));
    (void)PE_parse_boot_argn("tb376fc-bt-udp-ctrl", &btUdpCtrlArg, sizeof(btUdpCtrlArg));
    (void)PE_parse_boot_argn("tb376fc-bt-target-mac", targetMacStr, sizeof(targetMacStr));
    (void)PE_parse_boot_argn("tb376fc-bt-target-name", targetNameStr, sizeof(targetNameStr));
    gBtUdpCtrlEnabled = (btUdpCtrlArg != 0u) ? 1u : 0u;

    const uint32_t btIdleSleepMs = (btIdleSleepArg == 0u) ? 1u
                                 : ((btIdleSleepArg == 1u) ? 50u
                                 : ((btIdleSleepArg > 200u) ? 200u : btIdleSleepArg));

    Tb376fcBtCallbacks cb{};
    cb.onLogLine        = onEngineLogCb;
    cb.onKbdReport      = onEngineKbdCb;
    cb.onMouseReport    = onEngineMouseCb;
    cb.onConsumerReport = onEngineConsCb;

    if (gBtEngineLock) IOLockLock(gBtEngineLock);
    tb376fc_bt_eng_engine_init(&gBtEngine, gLiveOrneBdAddrLsb, mach_absolute_time(), &cb);
    gBtEngine.scanEnabledCfg = (btScanArg != 0u) ? 1u : 0u;
    if (btScanMsArg >= 400u && btScanMsArg <= 20000u) gBtEngine.bleScanWindowMs = btScanMsArg;
    gBtEngine.autoConnectHid = (btAutoHidArg != 0u) ? 1u : 0u;
    if (targetMacStr[0] != '\0' && tb376fc_bt_eng_parse_mac_str(targetMacStr, gBtEngine.targetMac)) {
        gBtEngine.hasTargetMac = 1u;
    }
    if (targetNameStr[0] != '\0') {
        strlcpy(gBtEngine.targetNamePrefix, targetNameStr, sizeof(gBtEngine.targetNamePrefix));
    }
    if (btScanArg != 0u && gBtUserBridgeMode != 1u) {
        tb376fc_bt_eng_start_post_fw_init(&gBtEngine, btNowMs());
        drainPendingEngineTxLocked(ctrl);
    }
    if (gBtEngineLock) IOLockUnlock(gBtEngineLock);

    // Register 24A446 IOHIDDevice Keyboard/Consumer + Mouse/Pointer services
    bool hidReady = (tb376fc_bt_hid_start_services() == 0);
    if (btSelftestArg != 0u) {
        __atomic_store_n(&gPendingSelftestMode, btSelftestArg, __ATOMIC_RELEASE);
    }

    IOLog("[tb376fc-bt][engine] scan=%u scan_ms=%u autoconn=%u selftest=%u idle_sleep_ms=%u bridge=%u hid_svc=%d\n",
          static_cast<unsigned>(btScanArg), static_cast<unsigned>(btScanMsArg),
          static_cast<unsigned>(btAutoHidArg), static_cast<unsigned>(btSelftestArg),
          static_cast<unsigned>(btIdleSleepMs), static_cast<unsigned>(gBtUserBridgeMode),
          hidReady ? 1 : 0);

    static uint8_t sSkRxBuf[2048];
    /* Reuse gOrneNvmScratch (16 KiB, unused after boot FW load) for 1088 B packet-aligned TX:
     * fits every H4 CMD, H4 SCO, and 3-DH5 A2DP ACL (<= 1026 B) in ONE atomic GENI TX! */
    uint8_t *const skPendingTx  = gOrneNvmScratch;
    const size_t   skPendingCap = 1088u;
    Tb376fcBtUartTxAsync skTxAsync;
    zeroBytes(&skTxAsync, sizeof(skTxAsync));
    size_t   skPendingTxLen     = 0u;
    uint32_t skTxErrCount       = 0u;
    uint32_t skRxRearmCount     = 0u;
    uint64_t skTxStallStartMs   = 0ull;
    bool     skTxStallWarned    = false;
    uint64_t skScoCtsAbortMs    = 0ull;
    uint64_t skLastStreamMs     = 0ull;
    bool     skStreamHoldActive = false;
    uint64_t skLastDataMs       = 0ull;
    uint64_t skLastDataPkts     = 0ull;
    uint64_t skLastCmdTxPkts    = 0ull;
    uint64_t skLastCmdEvtPkts   = 0ull;
    uint32_t skCtrlPendingCmds  = 0u;
    uint32_t skLastScoCount     = 0u;
    bool     skHasSeenData      = false;
    uint64_t skLastHbMs         = btNowMs();
    uint64_t lastUdpPollMs      = 0ull;
    uint8_t  rxBuf[256];
    uint32_t idleMs        = 0u;
    uint32_t lastSyncedDev = 0u;
    uint8_t  lastSyncedCon = 0xFFu;
    uint32_t hidRetryTicks = 0u;

    while (ctrl->uartInitialized && __atomic_load_n(&gBtStopRequested, __ATOMIC_ACQUIRE) == 0u) {
        const uint64_t loopNowMs = btNowMs();
        const bool btAsleepPre = btIsDisplayAsleep();
        const bool btDataActivePre = (skLastScoCount > 0u) ||
                                     (skHasSeenData && (loopNowMs - skLastDataMs < TB376FC_BT_STREAM_HOLD_AWAKE_MS));
        const uint64_t udpHoldMs = tb376fc_bt_stream_hold_ms(btAsleepPre ? 1u : 0u, btDataActivePre ? 1u : 0u);
        const bool btStreamingPre = (skLastScoCount > 0u) ||
                                    (skStreamHoldActive && loopNowMs >= skLastStreamMs &&
                                     (loopNowMs - skLastStreamMs < udpHoldMs));
        const uint64_t udpPollPeriodMs = (btAsleepPre && !btStreamingPre) ? 2000ull : 4ull;
        if (gBtUdpCtrlEnabled != 0u && loopNowMs - lastUdpPollMs >= udpPollPeriodMs) {
            lastUdpPollMs = loopNowMs;
            ensureBtUdpControlSocket();
            pollBtUdpControlSocket(ctrl);
        }

        if (!hidReady && ++hidRetryTicks >= 40u) {
            hidRetryTicks = 0u;
            hidReady = (tb376fc_bt_hid_start_services() == 0);
        }
        const uint32_t stReq = __atomic_exchange_n(&gPendingSelftestMode, 0u, __ATOMIC_ACQ_REL);
        if (stReq != 0u) {
            (void)tb376fc_bt_hid_run_selftest(stReq);
        }

        if (gBtSettingsMode != 0u) {
            /* Full-duplex RX-first, zero-spin async Skywalk <-> Orne 3.2 Mbps UART pump:
             *  - Immediate TX wakeup from bt_kpipe_sync_tx via gBtWakeLock (<50 us vs 4 ms sleep).
             *  - Up to 256 B GENI M_CMD_START_TX driven via non-spinning tb376fcBtUartTxAsyncStart/Step.
             *  - Drains physical UART RX BEFORE & AFTER every TX step; sleeps 150 us (0% spin) while
             *    HW clocks out TX FIFO at 3.2 Mbps (64 B / 200 us).
             *  - 40 ms SCO CTS watchdog trips cleanly on sustained CTS hold, disconnecting SCO (0x0406)
             *    so A2DP/HID/ACL stay 100% intact. */
            (void)tb376fc_bt_skywalk_tick(loopNowMs);
            bool skDidIo = false;
            bool txMadeProgress = false;
            for (unsigned round = 0u; round < 16u; ++round) {
                if (__atomic_load_n(&gBtStopRequested, __ATOMIC_ACQUIRE) != 0u) break;
                bool roundIo = false;

                /* Step A: Drain UART RX completely first */
                for (unsigned rxPass = 0u; rxPass < 8u; ++rxPass) {
                    size_t got = 0u;
                    if (gBtUartLock) IOLockLock(gBtUartLock);
                    const int rrc = tb376fcBtUartRx(ctrl, sSkRxBuf, sizeof(sSkRxBuf), &got, 1u);
                    if (gBtUartLock) IOLockUnlock(gBtUartLock);
                    if (rrc == TB376FC_BT_OK && got > 0u) {
                        roundIo = true;
                        skDidIo = true;
                        if (!btAsleepPre) {
                            skLastStreamMs = loopNowMs;
                            skStreamHoldActive = true;
                        }
                        __atomic_fetch_add(&tb376fc_bt_kctl_rx_bytes, got, __ATOMIC_RELAXED);
                        tb376fc_bt_skywalk_on_uart_rx(sSkRxBuf, got);
                    } else {
                        break;
                    }
                }

                /* Step B: Start or step non-blocking packet-aligned async TX (up to 1088 B, 0 spin!) */
                if (!skTxAsync.active) {
                    if (skPendingTxLen == 0u) {
                        skPendingTxLen = tb376fc_bt_skywalk_pop_uart_tx(skPendingTx, skPendingCap);
                    }
                    if (skPendingTxLen > 0u) {
                        bool done = false;
                        int trc = TB376FC_BT_OK;
                        if (gBtUartLock) IOLockLock(gBtUartLock);
                        trc = tb376fcBtUartTxAsyncStart(ctrl, &skTxAsync, skPendingTx, skPendingTxLen, &done);
                        if (gBtUartLock) IOLockUnlock(gBtUartLock);
                        if (trc == TB376FC_BT_OK) {
                            skDidIo = true;
                            txMadeProgress = true;
                            skTxStallStartMs = 0ull;
                            skTxStallWarned = false;
                            skLastStreamMs = loopNowMs;
                            skStreamHoldActive = true;
                            if (done) {
                                skPendingTxLen = 0u;
                                roundIo = true;
                            } else {
                                /* HW TX is now clocking out in background: drain RX then yield 150 us! */
                                break;
                            }
                        } else if (trc == TB376FC_BT_ERR_BUSY) {
                            if (skTxStallStartMs == 0ull) {
                                skTxStallStartMs = loopNowMs;
                                skTxStallWarned = false;
                            }
                            break;
                        } else {
                            skTxErrCount++;
                            int rearmRc = 0;
                            if (gBtUartLock) IOLockLock(gBtUartLock);
                            (void)tb376fcBtUartCancelTxOnly(ctrl);
                            rearmRc = tb376fcBtUartEnsureRxActive(ctrl);
                            if (gBtUartLock) IOLockUnlock(gBtUartLock);
                            if (rearmRc == 1) skRxRearmCount++;
                            const size_t prevPendingLen = skPendingTxLen;
                            const size_t sentBeforeErr = skTxAsync.sent;
                            const uint32_t droppedPartial =
                                tb376fcBtUartTxAsyncOnError(&skTxAsync, &skPendingTxLen);
                            if (skTxErrCount <= 16u) {
                                IOLog("[tb376fc-bt][uart] async-tx-start rc=%d sent=%u/%u drop=%u err=%u rearm=%u\n",
                                      trc, static_cast<unsigned>(sentBeforeErr),
                                      static_cast<unsigned>(prevPendingLen),
                                      static_cast<unsigned>(droppedPartial),
                                      skTxErrCount, skRxRearmCount);
                            }
                            if (droppedPartial != 0u) {
                                skCtrlPendingCmds = 0u;
                                skTxStallStartMs = 0ull;
                                skTxStallWarned = false;
                            } else if (skTxStallStartMs == 0ull) {
                                skTxStallStartMs = loopNowMs;
                                skTxStallWarned = false;
                            }
                            break;
                        }
                    }
                } else {
                    bool done = false;
                    bool progressed = false;
                    int trc = TB376FC_BT_OK;
                    if (gBtUartLock) IOLockLock(gBtUartLock);
                    trc = tb376fcBtUartTxAsyncStep(ctrl, &skTxAsync, &done, &progressed);
                    if (gBtUartLock) IOLockUnlock(gBtUartLock);
                    if (trc == TB376FC_BT_OK) {
                        if (progressed) {
                            txMadeProgress = true;
                            skDidIo = true;
                            skTxStallStartMs = 0ull;
                            skTxStallWarned = false;
                            skLastStreamMs = loopNowMs;
                            skStreamHoldActive = true;
                        }
                        if (done) {
                            skPendingTxLen = 0u;
                            roundIo = true;
                        } else {
                            if (!progressed && skTxStallStartMs == 0ull) {
                                skTxStallStartMs = loopNowMs;
                                skTxStallWarned = false;
                            }
                            /* Let HW drain FIFO without busy-spinning */
                            break;
                        }
                    } else {
                        skTxErrCount++;
                        int rearmRc = 0;
                        if (gBtUartLock) IOLockLock(gBtUartLock);
                        (void)tb376fcBtUartCancelTxOnly(ctrl);
                        rearmRc = tb376fcBtUartEnsureRxActive(ctrl);
                        if (gBtUartLock) IOLockUnlock(gBtUartLock);
                        if (rearmRc == 1) skRxRearmCount++;
                        const size_t prevPendingLen = skPendingTxLen;
                        const size_t sentBeforeErr = skTxAsync.sent;
                        const uint32_t droppedPartial =
                            tb376fcBtUartTxAsyncOnError(&skTxAsync, &skPendingTxLen);
                        if (droppedPartial != 0u) {
                            skCtrlPendingCmds = 0u;
                            skTxStallStartMs = 0ull;
                            skTxStallWarned = false;
                            if (skTxErrCount <= 16u) {
                                IOLog("[tb376fc-bt][uart] async-tx-step drop-partial rc=%d sent=%u/%u err=%u rearm=%u\n",
                                      trc, static_cast<unsigned>(sentBeforeErr),
                                      static_cast<unsigned>(prevPendingLen),
                                      skTxErrCount, skRxRearmCount);
                            }
                        } else if (skTxStallStartMs == 0ull) {
                            skTxStallStartMs = loopNowMs;
                            skTxStallWarned = false;
                        }
                        break;
                    }
                }

                /* Step C: Immediately drain any RX bytes that arrived during TX start/completion */
                {
                    size_t got = 0u;
                    if (gBtUartLock) IOLockLock(gBtUartLock);
                    const int rrc = tb376fcBtUartRx(ctrl, sSkRxBuf, sizeof(sSkRxBuf), &got, 1u);
                    if (gBtUartLock) IOLockUnlock(gBtUartLock);
                    if (rrc == TB376FC_BT_OK && got > 0u) {
                        roundIo = true;
                        skDidIo = true;
                        if (!btAsleepPre) {
                            skLastStreamMs = loopNowMs;
                            skStreamHoldActive = true;
                        }
                        __atomic_fetch_add(&tb376fc_bt_kctl_rx_bytes, got, __ATOMIC_RELAXED);
                        tb376fc_bt_skywalk_on_uart_rx(sSkRxBuf, got);
                    }
                }

                if (!roundIo) break;
            }

            /* Step C2: Non-destructive 50 ms CTS stall warning + 1500 ms hard-wedge watchdog.
             * NEVER cancel mid-H4-packet at 40 ms: transient CTS pauses recover cleanly while
             * Step A/C continue draining UART RX to relieve WCN7750 backpressure! */
            if ((skTxAsync.active || skPendingTxLen > 0u) && !txMadeProgress && skTxStallStartMs != 0ull) {
                const uint64_t stallMs = btNowMs() - skTxStallStartMs;
                const uint32_t scoCnt = tb376fc_bt_skywalk_sco_active_count();
                if (stallMs >= 50ull && !skTxStallWarned) {
                    skTxStallWarned = true;
                    uint32_t geniSt = 0u, txFs = 0u;
                    if (gBtUartLock) IOLockLock(gBtUartLock);
                    (void)readSe(&ctrl->ops, TB376FC_SE_GENI_STATUS, &geniSt);
                    (void)readSe(&ctrl->ops, TB376FC_SE_GENI_TX_FIFO_STATUS, &txFs);
                    if (gBtUartLock) IOLockUnlock(gBtUartLock);
                    const uint8_t b0 = (skPendingTxLen >= 1u) ? skPendingTx[0] : 0u;
                    const uint8_t b1 = (skPendingTxLen >= 2u) ? skPendingTx[1] : 0u;
                    const uint8_t b2 = (skPendingTxLen >= 3u) ? skPendingTx[2] : 0u;
                    const uint8_t b3 = (skPendingTxLen >= 4u) ? skPendingTx[3] : 0u;
                    IOLog("[tb376fc-bt][diag] uart-tx-stall ms=%u sent=%u/%u sco=%u st=0x%08x txfs=0x%08x h4=%02x%02x%02x%02x\n",
                          static_cast<unsigned>(stallMs), static_cast<unsigned>(skTxAsync.sent),
                          static_cast<unsigned>(skPendingTxLen), static_cast<unsigned>(scoCnt),
                          static_cast<unsigned>(geniSt), static_cast<unsigned>(txFs),
                          static_cast<unsigned>(b0), static_cast<unsigned>(b1),
                          static_cast<unsigned>(b2), static_cast<unsigned>(b3));
                }
                if (stallMs >= 1500ull) {
                    skTxErrCount++;
                    int rearmRc = 0;
                    uint32_t geniSt = 0u, txFs = 0u;
                    if (gBtUartLock) IOLockLock(gBtUartLock);
                    (void)readSe(&ctrl->ops, TB376FC_SE_GENI_STATUS, &geniSt);
                    (void)readSe(&ctrl->ops, TB376FC_SE_GENI_TX_FIFO_STATUS, &txFs);
                    (void)tb376fcBtUartCancelTxOnly(ctrl);
                    rearmRc = tb376fcBtUartEnsureRxActive(ctrl);
                    if (gBtUartLock) IOLockUnlock(gBtUartLock);
                    if (rearmRc == 1) skRxRearmCount++;
                    IOLog("[tb376fc-bt][diag] uart-tx-abort stall=%ums sent=%u/%u sco=%u err=%u st=0x%08x txfs=0x%08x\n",
                          static_cast<unsigned>(stallMs), static_cast<unsigned>(skTxAsync.sent),
                          static_cast<unsigned>(skPendingTxLen), static_cast<unsigned>(scoCnt),
                          skTxErrCount, static_cast<unsigned>(geniSt), static_cast<unsigned>(txFs));
                    skTxAsync.active = 0u;
                    skTxAsync.sent = 0u;
                    skPendingTxLen = 0u;
                    skCtrlPendingCmds = 0u;
                    skTxStallStartMs = 0ull;
                    skTxStallWarned = false;
                    if (scoCnt > 0u) {
                        (void)tb376fc_bt_skywalk_sco_cts_abort();
                        skScoCtsAbortMs = loopNowMs;
                    }
                }
            }

            /* Step D: Snapshot worker state in ONE lock & only kick Skywalk RX when unread bytes exist */
            Tb376fcBtWorkerPollState ws;
            zeroBytes(&ws, sizeof(ws));
            tb376fc_bt_skywalk_get_worker_state(&ws);
            if (ws.sk_active != 0u && ws.host_rx_avail > 0u) {
                (void)tb376fc_bt_skywalk_kick_rx();
            }

            const uint64_t nowHbMs = btNowMs();
            if (ws.sco_active_count > 0u) {
                skScoCtsAbortMs = 0ull;
            } else if (skScoCtsAbortMs != 0ull && txMadeProgress &&
                       (nowHbMs - skScoCtsAbortMs) >= 5000ull) {
                /* BT-HFP-02 cooldown fallback: UART TX is healthy again & no SCO active */
                (void)tb376fc_bt_skywalk_sco_cts_try_recover();
                skScoCtsAbortMs = 0ull;
            }
            const bool dataDelta = (ws.data_pkts != skLastDataPkts);
            if (dataDelta) {
                skLastDataPkts = ws.data_pkts;
                skLastDataMs = nowHbMs;
                skHasSeenData = true;
            }
            skLastScoCount = ws.sco_active_count;
            const bool btAsleepPost = btIsDisplayAsleep();
            if (skDidIo &&
                tb376fc_bt_should_bump_stream_on_rx(btAsleepPost ? 1u : 0u,
                                                    dataDelta ? 1u : 0u,
                                                    ws.sco_active_count) != 0u) {
                skLastStreamMs = nowHbMs;
                skStreamHoldActive = true;
            }
            const bool hasDataTraffic = (ws.sco_active_count > 0u) ||
                                        (skHasSeenData && (nowHbMs - skLastDataMs < TB376FC_BT_STREAM_HOLD_AWAKE_MS));
            const uint64_t txCmdDelta = (ws.uart_tx_cmd_pkts >= skLastCmdTxPkts)
                                        ? (ws.uart_tx_cmd_pkts - skLastCmdTxPkts) : 0ull;
            const uint64_t rxCmdEvtDelta = (ws.uart_rx_cmd_evt_pkts >= skLastCmdEvtPkts)
                                           ? (ws.uart_rx_cmd_evt_pkts - skLastCmdEvtPkts) : 0ull;
            skLastCmdTxPkts = ws.uart_tx_cmd_pkts;
            skLastCmdEvtPkts = ws.uart_rx_cmd_evt_pkts;
            const uint32_t txBusyOrQueued = (skTxAsync.active || skPendingTxLen > 0u || ws.uart_tx_avail > 0u) ? 1u : 0u;
            if (tb376fc_bt_sleep_ctrl_hold_step(btAsleepPost ? 1u : 0u,
                                                hasDataTraffic ? 1u : 0u,
                                                ws.sco_active_count,
                                                txCmdDelta,
                                                rxCmdEvtDelta,
                                                txBusyOrQueued,
                                                &skCtrlPendingCmds) != 0u) {
                skStreamHoldActive = false;
            }
            const uint64_t holdMs = tb376fc_bt_stream_hold_ms(btAsleepPost ? 1u : 0u,
                                                              hasDataTraffic ? 1u : 0u);
            if (skStreamHoldActive && nowHbMs >= skLastStreamMs && (nowHbMs - skLastStreamMs >= holdMs)) {
                skStreamHoldActive = false;
                if (btAsleepPost && !hasDataTraffic && ws.sco_active_count == 0u && txBusyOrQueued == 0u) {
                    skCtrlPendingCmds = 0u;
                }
            }
            const bool streaming = (ws.sco_active_count > 0u) || skStreamHoldActive;
            const uint64_t hbPeriodMs = (btAsleepPost && !hasDataTraffic) ? 60000ull : 10000ull;
            if (nowHbMs - skLastHbMs >= hbPeriodMs) {
                skLastHbMs = nowHbMs;
                if (!btAsleepPost || hasDataTraffic || btHbArg != 0u) {
                    Tb376fcBtSkywalkStats st;
                    zeroBytes(&st, sizeof(st));
                    tb376fc_bt_skywalk_get_stats(&st);
                    if (btHbArg != 0u || st.ch_connected != 0u || st.nexus_allocs != 0u) {
                        IOLog("[tb376fc-bt][sk-hb] ch=%u tx=(%llu/%lluB) rx=(%llu/%lluB) acl=%llu/%llu sco=%llu/%llu pen=%llu vsc=%u sc=%u/%u/%x/%x r=%02x c1a=%u d=%u/%u\n",
                              st.ch_connected,
                              static_cast<unsigned long long>(st.tx_slots),
                              static_cast<unsigned long long>(st.tx_bytes),
                              static_cast<unsigned long long>(st.rx_slots),
                              static_cast<unsigned long long>(st.rx_bytes),
                              static_cast<unsigned long long>(st.acl_tx_pkts),
                              static_cast<unsigned long long>(st.acl_rx_pkts),
                              static_cast<unsigned long long>(st.sco_tx_pkts),
                              static_cast<unsigned long long>(st.sco_rx_pkts),
                              static_cast<unsigned long long>(st.pen_gestures),
                              st.vsc_intercepted,
                              static_cast<unsigned>(st.le_scan_active),
                              static_cast<unsigned>(st.le_scan_type),
                              static_cast<unsigned>(st.le_scan_iv),
                              static_cast<unsigned>(st.le_scan_win),
                              static_cast<unsigned>(st.le_scan_raw_en),
                              static_cast<unsigned>(st.classic_scan_en),
                              st.txq_drops, st.rxq_drops);
                    }
                }
            }

            if (skTxAsync.active || skPendingTxLen > 0u) {
                /* 150 us non-spinning wait while GENI HW drains 64B FIFO @ 3.2 Mbps (200 us/64B) */
                waitBtWorkerEventUs(150u, false);
            } else if (!skDidIo) {
                const uint32_t waitUs = tb376fc_bt_worker_idle_wait_us_v2(
                    btAsleepPost ? 1u : 0u,
                    streaming ? 1u : 0u,
                    hasDataTraffic ? 1u : 0u,
                    ws.sk_active,
                    ws.sco_active_count,
                    ws.uart_tx_avail,
                    ws.host_rx_avail,
                    ws.le_pending,
                    ws.active_conn_count);
                waitBtWorkerEventUs(waitUs, true);
            }
            continue;
        }

        size_t got = 0u;
        if (gBtUartLock) IOLockLock(gBtUartLock);
        const int rrc = tb376fcBtUartRx(ctrl, rxBuf, sizeof(rxBuf), &got, 2u);
        if (gBtUartLock) IOLockUnlock(gBtUartLock);
        if (rrc != TB376FC_BT_OK) {
            IOSleep(5);
            continue;
        }

        const uint32_t skConn  = __atomic_load_n(&tb376fc_bt_sk_connected, __ATOMIC_ACQUIRE);
        const uint32_t stdConn = __atomic_load_n(&tb376fc_bt_std_connected, __ATOMIC_ACQUIRE);
        const bool rawPassthrough = (gBtUserBridgeMode == 1u && (skConn != 0u || stdConn != 0u));

        if (got > 0u) {
            __atomic_fetch_add(&tb376fc_bt_kctl_rx_bytes, got, __ATOMIC_RELAXED);
            if (rawPassthrough) {
                if (skConn != 0u && gBtKctlRef != nullptr) {
                    (void)ctl_enqueuedata(gBtKctlRef, gBtKctlClientUnit, rxBuf, got, 0u);
                } else if (stdConn != 0u && gBtStdKctlRef != nullptr) {
                    (void)ctl_enqueuedata(gBtStdKctlRef, gBtStdKctlClientUnit, rxBuf, got, 0u);
                }
                continue;
            }
        }

        bool engineBusy = false;
        if (!rawPassthrough) {
            if (gBtEngineLock) IOLockLock(gBtEngineLock);
            const uint64_t now = btNowMs();
            if (got > 0u) {
                tb376fc_bt_eng_feed_uart_rx(&gBtEngine, rxBuf, got, now);
            }
            tb376fc_bt_eng_tick(&gBtEngine, now);
            drainPendingEngineTxLocked(ctrl);
            engineBusy = tb376fc_bt_eng_is_busy(&gBtEngine);
            if (gBtEngine.devCount != lastSyncedDev || gBtEngine.connState != lastSyncedCon) {
                lastSyncedDev = gBtEngine.devCount;
                lastSyncedCon = gBtEngine.connState;
                syncBtIoRegistryTelemetry();
            }
            if (gBtEngineLock) IOLockUnlock(gBtEngineLock);
            if (got > 0u) continue;
        }

        const bool btAsleepP7 = btIsDisplayAsleep();
        const uint32_t sleepMs = tb376fc_bt_eng_idle_sleep_ms(
            btAsleepP7 ? 1u : 0u,
            rawPassthrough ? 1u : 0u,
            engineBusy ? 1u : 0u,
            btIdleSleepMs);
        idleMs += sleepMs;
        if (idleMs >= 10000u) {
            idleMs = 0u;
            if (btHbArg != 0u && !btAsleepP7) {
                IOLog("[tb376fc-bt][engine] hb fw=%u devs=%u conn=%u kbd=%u mouse=%u rx=%llu\n",
                      static_cast<unsigned>(tb376fc_bt_fw_ready),
                      static_cast<unsigned>(gBtEngine.devCount),
                      static_cast<unsigned>(gBtEngine.connState),
                      static_cast<unsigned>(gBtEngine.kbdReportsEmitted),
                      static_cast<unsigned>(gBtEngine.mouseReportsEmitted),
                      static_cast<unsigned long long>(tb376fc_bt_kctl_rx_bytes));
            }
        }
        if (sleepMs > btIdleSleepMs) {
            waitBtWorkerEventUs(sleepMs * 1000u, true);
        } else {
            IOSleep(sleepMs);
        }
    }
    __atomic_store_n(&gBatch3BtThreadRunning, 0u, __ATOMIC_RELEASE);
    thread_terminate(current_thread());
}
