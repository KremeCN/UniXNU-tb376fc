// SPDX-License-Identifier: BSD-2-Clause-Patent
// Gate 7 v9 Batch 4: Live Quad AW882xx ACF Programming + 24A446 IOAudio2Family & IOGPUFamily Verification
#include "Tb376fcAw882xx.h"
#include "Tb376fcBtTiming.h"
#include <IOKit/IOService.h>
#include <libkern/OSReturn.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
extern const uint8_t tb376fc_aw882xx_acf_bin[];
extern const uint32_t tb376fc_aw882xx_acf_bin_len;
extern kern_return_t OSKextLoadKextWithIdentifier(const char *identifier);
extern int tb376fc_gpu_provider_start(void);
extern volatile uint32_t tb376fc_usb_configured;
extern void tb376fc_native_aes_static_init(void)
    __asm__("__GLOBAL__sub_I_NativeAES.cpp");
extern const uint8_t _IOAESAccelerator_gMetaClass[]
    __asm__("__ZN16IOAESAccelerator10gMetaClassE");
extern volatile uint32_t native_aes_kat_status;
extern volatile uint32_t native_aes_registered;
extern volatile uint32_t native_aes_interface_status;
extern volatile uint32_t native_aes_completed;
extern volatile uint32_t native_aes_unsupported_key;
extern volatile uint32_t native_aes_nonce_key_uses;
extern volatile uint32_t tb376fc_ncm_inet_dns_ok;
extern volatile uint32_t tb376fc_ncm_inet_http_ok;
extern volatile uint32_t tb376fc_ncm_dhcp_seen;
}

static uint32_t gBatch4VerifyStarted = 0u;
static Tb376fcAw882xxAcfParsed gBatch4Acf{};

static inline uint32_t b4Rd32(uintptr_t base, uint64_t off) {
    const uint32_t v = *reinterpret_cast<volatile uint32_t *>(base + static_cast<uintptr_t>(off));
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}

static inline void b4Wr32(uintptr_t base, uint64_t off, uint32_t val) {
    *reinterpret_cast<volatile uint32_t *>(base + static_cast<uintptr_t>(off)) = val;
    __asm__ volatile("dsb st" ::: "memory");
}

struct B4I2c {
    uintptr_t tlmm;
    uint32_t sda, scl;
    uint32_t sdaIn, sclIn, sdaOut, sclOut;
};

static inline void b4SdaLo(const B4I2c *b) { b4Wr32(b->tlmm, b->sda * 0x1000ull + 4u, 0u); b4Wr32(b->tlmm, b->sda * 0x1000ull, b->sdaOut); }
static inline void b4SdaHi(const B4I2c *b) { b4Wr32(b->tlmm, b->sda * 0x1000ull, b->sdaIn); }
static inline bool b4SdaRd(const B4I2c *b) { return (b4Rd32(b->tlmm, b->sda * 0x1000ull + 4u) & 1u) != 0u; }
static inline void b4SclLo(const B4I2c *b) { b4Wr32(b->tlmm, b->scl * 0x1000ull + 4u, 0u); b4Wr32(b->tlmm, b->scl * 0x1000ull, b->sclOut); }
static inline bool b4SclHi(const B4I2c *b) {
    b4Wr32(b->tlmm, b->scl * 0x1000ull, b->sclIn);
    for (uint32_t k = 0u; k < 400u; ++k) {
        if ((b4Rd32(b->tlmm, b->scl * 0x1000ull + 4u) & 1u) != 0u) return true;
        IODelay(5);
    }
    return false;
}

static void b4Start(const B4I2c *b) { b4SdaHi(b); (void)b4SclHi(b); IODelay(5); b4SdaLo(b); IODelay(5); b4SclLo(b); IODelay(5); }
static void b4Stop(const B4I2c *b) { b4SdaLo(b); IODelay(5); (void)b4SclHi(b); IODelay(5); b4SdaHi(b); IODelay(5); }

static bool b4WrByte(const B4I2c *b, uint8_t v) {
    for (int i = 7; i >= 0; --i) {
        if (((v >> i) & 1u) != 0u) b4SdaHi(b); else b4SdaLo(b);
        IODelay(4);
        if (!b4SclHi(b)) return false;
        IODelay(4);
        b4SclLo(b);
        IODelay(4);
    }
    b4SdaHi(b); IODelay(4);
    if (!b4SclHi(b)) return false;
    IODelay(3);
    const bool ack = !b4SdaRd(b);
    IODelay(2);
    b4SclLo(b); IODelay(4);
    return ack;
}

static uint8_t b4RdByte(const B4I2c *b, bool sendAck) {
    uint8_t v = 0u;
    b4SdaHi(b);
    for (int i = 7; i >= 0; --i) {
        IODelay(4); (void)b4SclHi(b); IODelay(3);
        if (b4SdaRd(b)) v |= static_cast<uint8_t>(1u << i);
        IODelay(2); b4SclLo(b); IODelay(3);
    }
    if (sendAck) b4SdaLo(b); else b4SdaHi(b);
    IODelay(4); (void)b4SclHi(b); IODelay(4); b4SclLo(b); b4SdaHi(b); IODelay(4);
    return v;
}

static bool b4I2cRd16(const B4I2c *b, uint8_t addr7, uint8_t reg, uint16_t *out) {
    *out = 0u;
    b4Start(b);
    if (!b4WrByte(b, static_cast<uint8_t>(addr7 << 1)) || !b4WrByte(b, reg)) { b4Stop(b); return false; }
    b4Start(b);
    if (!b4WrByte(b, static_cast<uint8_t>((addr7 << 1) | 1u))) { b4Stop(b); return false; }
    const uint8_t hi = b4RdByte(b, true);
    const uint8_t lo = b4RdByte(b, false);
    b4Stop(b);
    *out = static_cast<uint16_t>((static_cast<uint16_t>(hi) << 8) | lo);
    return true;
}

static bool b4I2cWr16(const B4I2c *b, uint8_t addr7, uint8_t reg, uint16_t val) {
    b4Start(b);
    if (!b4WrByte(b, static_cast<uint8_t>(addr7 << 1)) || !b4WrByte(b, reg) ||
        !b4WrByte(b, static_cast<uint8_t>((val >> 8) & 0xffu)) ||
        !b4WrByte(b, static_cast<uint8_t>(val & 0xffu))) {
        b4Stop(b);
        return false;
    }
    b4Stop(b);
    return true;
}

static const OSMetaClass *b4FindMeta(const char *name) {
    const OSSymbol *sym = OSSymbol::withCString(name);
    if (!sym) return nullptr;
    const OSMetaClass *m = OSMetaClass::getMetaClassWithName(sym);
    sym->release();
    return m;
}

static void runBatch4PhaseA_QuadAw882xxAcf(uintptr_t tlmm) {
    IOLog("[tb376fc-bt][audio-acf] === PHASE A: Quad AW882xx Factory aw882xx_acf.bin (%u B) Program & Verify ===\n",
          static_cast<unsigned>(tb376fc_aw882xx_acf_bin_len));
    const int prc = tb376fcAw882xxParseAcf(tb376fc_aw882xx_acf_bin, tb376fc_aw882xx_acf_bin_len, 0x2308u, &gBatch4Acf);
    if (prc != TB376FC_AUDIO_OK || !gBatch4Acf.valid) {
        IOLog("[tb376fc-bt][audio-acf] ACF parse FAILED rc=%d\n", prc);
        return;
    }
    IOLog("[tb376fc-bt][audio-acf] ACF parsed OK project=%s custom=%s ddt=%u ch_regs=(%u,%u,%u,%u)\n",
          gBatch4Acf.project, gBatch4Acf.custom, static_cast<unsigned>(gBatch4Acf.ddtNum),
          static_cast<unsigned>(gBatch4Acf.ch[0].regCount), static_cast<unsigned>(gBatch4Acf.ch[1].regCount),
          static_cast<unsigned>(gBatch4Acf.ch[2].regCount), static_cast<unsigned>(gBatch4Acf.ch[3].regCount));

    const uint32_t rstGpios[4] = { 38u, 128u, 175u, 15u };
    const uint8_t addrs[4] = { 0x34u, 0x36u, 0x35u, 0x37u };
    const char *names[4] = { "ch0-L-up", "ch1-L-dn", "ch2-R-up", "ch3-R-dn" };

    // Exact Batch 2 Run 3 4/4 reset sequence: set EGPIO_ENABLE(bit12)=1 whenever EGPIO_PRESENT(bit11)=1 (gpio175!)
    for (uint32_t i = 0u; i < 4u; ++i) {
        const uint64_t off = static_cast<uint64_t>(rstGpios[i]) * 0x1000ull;
        const uint32_t pre = b4Rd32(tlmm, off);
        uint32_t outCfg = (pre & 0x3000u) | (1u << 9) | 1u;
        if ((pre & (1u << 11)) != 0u) {
            outCfg |= (1u << 12);
        }
        b4Wr32(tlmm, off + 4u, 0u);
        b4Wr32(tlmm, off, outCfg);
    }
    IOSleep(5);
    for (uint32_t i = 0u; i < 4u; ++i) {
        b4Wr32(tlmm, static_cast<uint64_t>(rstGpios[i]) * 0x1000ull + 4u, 2u);
    }
    IOSleep(15);

    const uint32_t g12Pre = b4Rd32(tlmm, 12u * 0x1000ull);
    const uint32_t g13Pre = b4Rd32(tlmm, 13u * 0x1000ull);
    B4I2c bus{};
    bus.tlmm = tlmm; bus.sda = 12u; bus.scl = 13u;
    bus.sdaIn = (g12Pre & ~((0xfu << 2) | (1u << 9) | 0x3u)) | 0x3u;
    bus.sclIn = (g13Pre & ~((0xfu << 2) | (1u << 9) | 0x3u)) | 0x3u;
    bus.sdaOut = bus.sdaIn | (1u << 9);
    bus.sclOut = bus.sclIn | (1u << 9);
    b4SdaHi(&bus); (void)b4SclHi(&bus); IODelay(20);

    uint32_t passMask = 0u;
    for (uint32_t i = 0u; i < 4u; ++i) {
        const Tb376fcAw882xxChannelProfile *ch = &gBatch4Acf.ch[i];
        uint16_t id = 0u;
        if (!b4I2cRd16(&bus, addrs[i], 0x00u, &id) || id != 0x2308u) {
            IOLog("[tb376fc-bt][audio-acf] %s(0x%02x) CHIPID FAIL got=0x%04x\n", names[i], addrs[i], id);
            continue;
        }
        uint32_t wrOk = 0u, wrFail = 0u;
        for (uint32_t r = 0u; r < ch->regCount; ++r) {
            const uint16_t reg = ch->regs[r].reg;
            uint16_t val = ch->regs[r].val;
            if (reg >= 0x80u || reg == 0x00u || reg == 0x01u || reg == 0x02u || reg == 0x03u ||
                reg == 0x20u || reg == 0x21u || reg == 0x22u || reg == 0x23u || reg == 0x60u) {
                continue;
            }
            if (reg == TB376FC_AW882XX_REG_SYSCTRL) {
                // Keep PWDN(0) | AMPPD(1) | HMUTE(8) | ULS_HMUTE(15) strictly asserted (0x8103, silent safe state)
                val |= static_cast<uint16_t>(TB376FC_AW882XX_SYSCTRL_PWDN |
                                             TB376FC_AW882XX_SYSCTRL_AMPPD |
                                             TB376FC_AW882XX_SYSCTRL_HMUTE |
                                             TB376FC_AW882XX_SYSCTRL_ULS_HMUTE);
            }
            if (b4I2cWr16(&bus, addrs[i], static_cast<uint8_t>(reg), val)) wrOk++; else wrFail++;
        }
        uint16_t sysCtrl = 0u, sysCtrl2 = 0u, i2s1 = 0u, i2s2 = 0u, i2s3 = 0u;
        (void)b4I2cRd16(&bus, addrs[i], 0x04u, &sysCtrl);
        (void)b4I2cRd16(&bus, addrs[i], 0x05u, &sysCtrl2);
        (void)b4I2cRd16(&bus, addrs[i], 0x06u, &i2s1);
        (void)b4I2cRd16(&bus, addrs[i], 0x07u, &i2s2);
        (void)b4I2cRd16(&bus, addrs[i], 0x08u, &i2s3);
        const bool match = (wrFail == 0u && i2s1 == ch->i2sCfg1 && i2s2 == ch->i2sCfg2 && i2s3 == ch->i2sCfg3);
        if (match) passMask |= (1u << i);
        IOLog("[tb376fc-bt][audio-acf] %s(0x%02x) id=0x%04x wr=%u/%u sys=0x%04x/0x%04x "
              "i2s=(0x%04x,0x%04x,0x%04x) exp=(0x%04x,0x%04x,0x%04x) pass=%u\n",
              names[i], addrs[i], id, wrOk, wrOk + wrFail, sysCtrl, sysCtrl2,
              i2s1, i2s2, i2s3, ch->i2sCfg1, ch->i2sCfg2, ch->i2sCfg3, match ? 1u : 0u);
    }
    b4Wr32(tlmm, 12u * 0x1000ull, g12Pre);
    b4Wr32(tlmm, 13u * 0x1000ull, g13Pre);
    IOLog("[tb376fc-bt][audio-acf] SUMMARY verified_mask=0x%x (4/4=0xf)\n", passMask);
}

static void runBatch4PhaseB_IoAudio2(void) {
    IOLog("[tb376fc-bt][ioaudio2] === PHASE B: 24A446 com.apple.iokit.IOAudio2Family Live Verification ===\n");
    const kern_return_t rc = OSKextLoadKextWithIdentifier("com.apple.iokit.IOAudio2Family");
    const OSMetaClass *dev = b4FindMeta("IOAudio2Device");
    const OSMetaClass *uc = b4FindMeta("IOAudio2DeviceUserClient");
    IOLog("[tb376fc-bt][ioaudio2] loadRc=0x%x IOAudio2Device=(%p sz=0x%x exp=0xe8) IOAudio2DeviceUserClient=(%p sz=0x%x exp=0x110)\n",
          static_cast<unsigned>(rc),
          dev, dev ? static_cast<unsigned>(dev->getClassSize()) : 0u,
          uc, uc ? static_cast<unsigned>(uc->getClassSize()) : 0u);
}

[[maybe_unused]] static void runBatch4PhaseC_IoGpu24A446(void) {
    IOLog("[tb376fc-bt][iogpu] === PHASE C: 24A446 com.apple.iokit.IOGPUFamily Live ABI & Subclass Registration ===\n");
    const int rc = tb376fc_gpu_provider_start();
    const char *names[5] = { "IOAcceleratorES", "IOGPU", "AGXAccelerator", "AGXAcceleratorG17G", "Tb376fcIoGpuAccelerator" };
    for (uint32_t i = 0u; i < 5u; ++i) {
        const OSMetaClass *m = b4FindMeta(names[i]);
        IOLog("[tb376fc-bt][iogpu] class %-24s meta=%p sz=0x%x super=%p\n",
              names[i], m, m ? static_cast<unsigned>(m->getClassSize()) : 0u,
              m ? m->getSuperClass() : nullptr);
    }
    IOLog("[tb376fc-bt][iogpu] tb376fc_gpu_provider_start rc=%d\n", rc);
}

static void runBatch4Phase0_SoftwareAes(void) {
    IOLog("[tb376fc-bt][software-aes] === PHASE 0: Late 24A446 SoftwareAES (NativeAES : IOAESAccelerator) ===\n");
    const kern_return_t krc = OSKextLoadKextWithIdentifier("com.apple.iokit.IOCryptoAcceleratorFamily");
    const OSMetaClass *base = b4FindMeta("IOAESAccelerator");
    const void *expectedBase = static_cast<const void *>(_IOAESAccelerator_gMetaClass);
    IOLog("[tb376fc-bt][software-aes] loadRc=0x%x IOAESAccelerator=(%p exp=%p sz=0x%x exp=0x120)\n",
          static_cast<unsigned>(krc), base, expectedBase,
          base ? static_cast<unsigned>(base->getClassSize()) : 0u);
    if (!base || static_cast<const void *>(base) != expectedBase || base->getClassSize() != 0x120u) {
        IOLog("[tb376fc-bt][software-aes] FAIL-CLOSED: IOAESAccelerator ABI mismatch\n");
        return;
    }

    const OSMetaClass *aesMeta = b4FindMeta("NativeAES");
    if (!aesMeta) {
        void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
        if (!handle) {
            IOLog("[tb376fc-bt][software-aes] ERROR: OSMetaClass::preModLoad failed\n");
            return;
        }
        if (OSMetaClass::checkModLoad(handle)) {
            tb376fc_native_aes_static_init();
        }
        const bool good = OSMetaClass::checkModLoad(handle);
        const OSReturn prc = OSMetaClass::postModLoad(handle);
        aesMeta = b4FindMeta("NativeAES");
        if (!good || prc != kOSReturnSuccess || !aesMeta || aesMeta->getSuperClass() != base) {
            IOLog("[tb376fc-bt][software-aes] ERROR: postModLoad failed good=%d rc=0x%x meta=%p\n",
                  good ? 1 : 0, static_cast<unsigned>(prc), aesMeta);
            return;
        }
    }

    IOService *res = IOService::getResourceService();
    if (!res) {
        IOLog("[tb376fc-bt][software-aes] ERROR: getResourceService() NULL\n");
        return;
    }
    bool started = false;
    if (IOService *aes = OSDynamicCast(IOService, aesMeta->alloc())) {
        if (aes->init()) {
            aes->setName("NativeAES");
            if (aes->attach(res)) {
                started = aes->start(res);
                if (!started) aes->detach(res);
            }
        }
        aes->release();
    }
    IOLog("[tb376fc-bt][software-aes] READY started=%d kat=%u iface=%u reg=%u comp=%u nonce=%u unsup=%u\n",
          started ? 1 : 0,
          static_cast<unsigned>(native_aes_kat_status),
          static_cast<unsigned>(native_aes_interface_status),
          static_cast<unsigned>(native_aes_registered),
          static_cast<unsigned>(native_aes_completed),
          static_cast<unsigned>(native_aes_nonce_key_uses),
          static_cast<unsigned>(native_aes_unsupported_key));
}

static bool btVerifySleepInterruptibleMs(uint32_t ms) {
    uint32_t rem = ms;
    while (rem > 0u) {
        if (__atomic_load_n(&gBtStopRequested, __ATOMIC_ACQUIRE) != 0u) return false;
        const uint32_t step = (rem < 50u) ? rem : 50u;
        IOSleep(step);
        rem -= step;
    }
    return (__atomic_load_n(&gBtStopRequested, __ATOMIC_ACQUIRE) == 0u);
}

static void batch4HwVerifyThreadEntry(void *param, wait_result_t /*wr*/) {
    uintptr_t tlmm = reinterpret_cast<uintptr_t>(param);
    uint32_t usbDbgArg = 0u, usbDbgProbeArg = 0u, waitOverrideMs = 0u;
    uint32_t audioDrv = 0u, audioDrvProbe = 0u;
    (void)PE_parse_boot_argn("tb376fc-usb-dbg", &usbDbgArg, sizeof(usbDbgArg));
    (void)PE_parse_boot_argn("tb376fc-usb-dbg-probe", &usbDbgProbeArg, sizeof(usbDbgProbeArg));
    const bool hasWaitOverride =
        (PE_parse_boot_argn("tb376fc-batch4-usb-wait-ms", &waitOverrideMs, sizeof(waitOverrideMs)) != 0);
    (void)PE_parse_boot_argn("tb376fc-audio", &audioDrv, sizeof(audioDrv));
    (void)PE_parse_boot_argn("tb376fc-audio-probe", &audioDrvProbe, sizeof(audioDrvProbe));
    const bool runPhaseA = (tlmm != 0u && audioDrv == 0u && audioDrvProbe == 0u);
    const Tb376fcBatch4BootWaits w = tb376fc_batch4_compute_boot_waits(
        usbDbgArg, usbDbgProbeArg, hasWaitOverride ? 1u : 0u, waitOverrideMs, runPhaseA ? 1u : 0u);

    // Boot-Time Fix: 0ms wait when usb-dbg=0; <=3s cap (100ms poll) when usb-dbg!=0.
    // USB-DBG 64 KiB ring buffers early boot cleanly (0 drops) while unplug saves 26.6-29.6s!
    uint32_t waitedMs = 0u;
    while (waitedMs < w.usb_wait_max_ms) {
        if (__atomic_load_n(&gBtStopRequested, __ATOMIC_ACQUIRE) != 0u) goto done;
        if (__atomic_load_n(&tb376fc_usb_configured, __ATOMIC_ACQUIRE) != 0u) break;
        const uint32_t rem = w.usb_wait_max_ms - waitedMs;
        const uint32_t step = (rem < w.usb_poll_step_ms) ? rem : w.usb_poll_step_ms;
        IOSleep(step);
        waitedMs += step;
    }
    if (w.post_usb_settle_ms > 0u && !btVerifySleepInterruptibleMs(w.post_usb_settle_ms)) goto done;
    IOLog("[tb376fc-bt] boot-timing usb_dbg=%u cfg=%u waited=%ums cap=%ums settle=%ums\n",
          static_cast<unsigned>(usbDbgArg),
          static_cast<unsigned>(__atomic_load_n(&tb376fc_usb_configured, __ATOMIC_ACQUIRE)),
          static_cast<unsigned>(waitedMs),
          static_cast<unsigned>(w.usb_wait_max_ms),
          static_cast<unsigned>(w.post_usb_settle_ms));
    if (__atomic_load_n(&gBtStopRequested, __ATOMIC_ACQUIRE) != 0u) goto done;
    runBatch4Phase0_SoftwareAes();
    if (w.post_aes_ms > 0u && !btVerifySleepInterruptibleMs(w.post_aes_ms)) goto done;
    if (runPhaseA) {
        if (__atomic_load_n(&gBtStopRequested, __ATOMIC_ACQUIRE) != 0u) goto done;
        runBatch4PhaseA_QuadAw882xxAcf(tlmm);
    } else if (audioDrv != 0u || audioDrvProbe != 0u) {
        IOLog("[tb376fc-bt] skipping PhaseA Quad-AW882xx ACF (owned by tb376fc-audio=%u probe=%u)\n",
              static_cast<unsigned>(audioDrv), static_cast<unsigned>(audioDrvProbe));
    }
    if (w.pre_audio2_ms > 0u && !btVerifySleepInterruptibleMs(w.pre_audio2_ms)) goto done;
    if (__atomic_load_n(&gBtStopRequested, __ATOMIC_ACQUIRE) != 0u) goto done;
    runBatch4PhaseB_IoAudio2();
    if (w.pre_gpu_ms > 0u && !btVerifySleepInterruptibleMs(w.pre_gpu_ms)) goto done;
    if (__atomic_load_n(&gBtStopRequested, __ATOMIC_ACQUIRE) != 0u) goto done;
    if (__atomic_load_n(&gGpuBridgeRegistered, __ATOMIC_ACQUIRE) == 0u) {
        runBatch5PhaseC_PersistentAdreno825();
    }
    IOLog("[tb376fc-bt] === ALL HARDWARE & 24A446 KEXT ABI PHASES COMPLETE ===\n");
    for (uint32_t tick = 0u; tick < 6u; ++tick) {
        if (!btVerifySleepInterruptibleMs(10000u)) goto done;
        IOLog("[tb376fc-bt][late-status] t=%us aes=(reg=%u kat=%u comp=%u nonce=%u unsup=%u) net=(dns=%u http=%u dhcp=%u)\n",
              static_cast<unsigned>((tick + 1u) * 10u),
              static_cast<unsigned>(native_aes_registered),
              static_cast<unsigned>(native_aes_kat_status),
              static_cast<unsigned>(native_aes_completed),
              static_cast<unsigned>(native_aes_nonce_key_uses),
              static_cast<unsigned>(native_aes_unsupported_key),
              static_cast<unsigned>(tb376fc_ncm_inet_dns_ok),
              static_cast<unsigned>(tb376fc_ncm_inet_http_ok),
              static_cast<unsigned>(tb376fc_ncm_dhcp_seen));
        logBatch5GpuHeartbeat(static_cast<unsigned>((tick + 1u) * 10u));
    }
done:
    __atomic_store_n(&gBatch4VerifyRunning, 0u, __ATOMIC_RELEASE);
    thread_terminate(current_thread());
}
