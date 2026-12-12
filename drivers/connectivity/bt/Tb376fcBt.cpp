// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735 / TUNAP)
// Self-contained QUPv3_2 SE6 HSUART (0x00898000, INTID 493, 36-bit SID 0x423)
// + Qualcomm WCN7750 ("Orne") Bluetooth Controller & Firmware Loader
#include "Tb376fcBt.h"

#include <string.h>

#ifndef TB376FC_RPMH_DRV2_LOCK_DECLARED
#define TB376FC_RPMH_DRV2_LOCK_DECLARED 1
extern "C" {
#if defined(__APPLE__)
extern void tb376fc_rpmh_drv2_lock(void) __attribute__((weak_import));
extern void tb376fc_rpmh_drv2_unlock(void) __attribute__((weak_import));
#else
extern void tb376fc_rpmh_drv2_lock(void) __attribute__((weak));
extern void tb376fc_rpmh_drv2_unlock(void) __attribute__((weak));
#endif
}
#endif

#if !defined(TB376FC_BT_HOST_TEST) || !TB376FC_BT_HOST_TEST
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IORegistryEntry.h>
#include <IOKit/IOService.h>
#include <kern/thread.h>
extern "C" { int proc_selfpid(void); void proc_selfname(char *buf, int size); }
#include <IOKit/IOService.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/kern_control_private.h>
#include <kern/clock.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>
#include <sys/kpi_socket.h>
#include <sys/socket.h>
#include <sys/uio.h>
#include <netinet/in.h>
#include "Tb376fcBtEngine.h"
#include "Tb376fcBtHidService.h"
#include "Tb376fcBtHciBridge.h"
#include "Tb376fcBtSkywalkTransport.h"
#include <sys/kpi_mbuf.h>
#endif

// ===========================================================================
// Exported POD Telemetry Globals (Zero C++ Global Constructors -> 0 __mod_init_func)
// ===========================================================================
extern "C" {
volatile uint32_t tb376fc_bt_mode = TB376FC_BT_MODE_OFF;
volatile int tb376fc_bt_probe_status = TB376FC_BT_ERR_DISABLED;
volatile int tb376fc_bt_start_status = TB376FC_BT_ERR_DISABLED;
volatile uint32_t tb376fc_bt_qup_hw_ver = 0u;
volatile uint32_t tb376fc_bt_fw_rev = 0u;
volatile uint32_t tb376fc_bt_protocol = 0u;
volatile uint32_t tb376fc_bt_dma_mode = 0u;
volatile uint32_t tb376fc_bt_smmu_bank = 0xffffffffu;
volatile uint32_t tb376fc_bt_smmu_fsr_masked = 0u;
volatile uint32_t tb376fc_bt_smmu_faults = 0u;
volatile uint32_t tb376fc_bt_spmi_hw_ver = 0u;
volatile int32_t tb376fc_bt_spmi_apid = -1;
volatile uint32_t tb376fc_bt_en_state = 0u;
volatile uint32_t tb376fc_bt_baud_rate = 0u;
volatile uint32_t tb376fc_bt_fw_loaded = 0u;
volatile uint32_t tb376fc_bt_bdaddr_valid = 0u;
volatile uint32_t tb376fc_bt_kctl_registered = 0u;
}

namespace {

static constexpr uint32_t kDefaultPollLimit = 100000u;
static constexpr uint32_t kSpmiPollLimit = 2000u;

// Default TB376FC factory Bluetooth address (wcn7750-and-bt.txt: LAA fallback; overridden by persist/boot-arg)
// Stored LSB-first (HCI / Qualcomm NVM wire order).
static constexpr uint8_t kDefaultTb376fcBdAddr[6] = {
    0xc0u, 0x6fu, 0x37u, 0x00u, 0x00u, 0x02u
};

// Silicon-verified SM8735 gcc-tuna.ko RCG2 table for gcc_qupv3_wrap2_s6_clk_src (0x1e77c)
// parent_map: src=0 (bi_tcxo 19.2M)->cfg=0, src=1 (gpll0_out_even 300M)->cfg=6, src=2 (gpll0 600M)->cfg=1
static constexpr Tb376fcBtRcgEntry kSe6RcgTable[] = {
    // 115200 bps = 7,372,800 Hz / (16 * 4) -> 300M * 384 / 15625 = 7,372,800 Hz (0.000% err)
    { 7372800u,   115200u,  4u, TB376FC_GCC_RCG_SRC_SEL_GPLL0_EVEN, 1u, 384u,  15625u, TB376FC_QCA_BAUD_115200  },
    // 921600 bps = 14,745,600 Hz / (16 * 1) -> 300M * 768 / 15625 = 14,745,600 Hz
    { 14745600u,  921600u,  1u, TB376FC_GCC_RCG_SRC_SEL_GPLL0_EVEN, 1u, 768u,  15625u, TB376FC_QCA_BAUD_921600  },
    // 1000000 bps = 32,000,000 Hz / (16 * 2) -> 300M * 8 / 75 = 32,000,000 Hz
    { 32000000u,  1000000u, 2u, TB376FC_GCC_RCG_SRC_SEL_GPLL0_EVEN, 1u, 8u,    75u,    TB376FC_QCA_BAUD_1000000 },
    // 2000000 bps = 32,000,000 Hz / (16 * 1) -> 300M * 8 / 75 = 32,000,000 Hz
    { 32000000u,  2000000u, 1u, TB376FC_GCC_RCG_SRC_SEL_GPLL0_EVEN, 1u, 8u,    75u,    TB376FC_QCA_BAUD_2000000 },
    // 3000000 bps = 48,000,000 Hz / (16 * 1) -> 300M * 4 / 25 = 48,000,000 Hz
    { 48000000u,  3000000u, 1u, TB376FC_GCC_RCG_SRC_SEL_GPLL0_EVEN, 1u, 4u,    25u,    TB376FC_QCA_BAUD_3000000 },
    // 3200000 bps = 51,200,000 Hz / (16 * 1) -> 300M * 64 / 375 = 51,200,000 Hz (0.000% err)
    { 51200000u,  3200000u, 1u, TB376FC_GCC_RCG_SRC_SEL_GPLL0_EVEN, 1u, 64u,   375u,   TB376FC_QCA_BAUD_3200000 },
    // 4000000 bps = 128,000,000 Hz / (16 * 2) -> 600M * 16 / 75 = 128,000,000 Hz (live clk-summary.txt rate)
    { 128000000u, 4000000u, 2u, TB376FC_GCC_RCG_SRC_SEL_GPLL0,      1u, 16u,   75u,    TB376FC_QCA_BAUD_4000000 },
};

static inline void zeroBytes(void *dst, size_t n) {
    uint8_t *p = static_cast<uint8_t *>(dst);
    for (size_t i = 0u; i < n; ++i) {
        p[i] = 0u;
    }
}

static inline void copyBytes(void *dst, const void *src, size_t n) {
    uint8_t *d = static_cast<uint8_t *>(dst);
    const uint8_t *s = static_cast<const uint8_t *>(src);
    for (size_t i = 0u; i < n; ++i) {
        d[i] = s[i];
    }
}

static inline bool bytesEqual(const uint8_t *a, const uint8_t *b, size_t n) {
    for (size_t i = 0u; i < n; ++i) {
        if (a[i] != b[i]) {
            return false;
        }
    }
    return true;
}

static inline uint16_t readLe16(const uint8_t *p) {
    return static_cast<uint16_t>(
        static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}

static inline uint32_t readLe24(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16);
}

static inline uint32_t readLe32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

static inline bool rangesOverlap(uint64_t a0, uint64_t a1, uint64_t b0, uint64_t b1) {
    return (a0 < b1) && (a1 > b0);
}

static inline bool hitsForbiddenWindow(uint64_t physAddr, uint64_t bytes) {
    if (bytes == 0u || bytes - 1ull > UINT64_MAX - physAddr) {
        return true;
    }
    const uint64_t end = physAddr + bytes;
    if (rangesOverlap(physAddr, end, TB376FC_BT_DISP_RDUMP_BEGIN, TB376FC_BT_DISP_RDUMP_END)) {
        return true;
    }
    if (rangesOverlap(physAddr, end, TB376FC_BT_HIGH_DRAM_RSVD_BEGIN, TB376FC_BT_HIGH_DRAM_RSVD_END)) {
        return true;
    }
    return false;
}

static inline void doDsb(const Tb376fcBtMmioOps *ops) {
    if (ops && ops->dsb) {
        ops->dsb(ops->ctx);
    }
}

static inline void doUdelay(const Tb376fcBtMmioOps *ops, uint32_t usec) {
    if (ops && ops->udelay) {
        ops->udelay(ops->ctx, usec);
    }
}

static inline void doMsleep(const Tb376fcBtMmioOps *ops, uint32_t msec) {
    if (ops && ops->msleep) {
        ops->msleep(ops->ctx, msec);
    } else if (ops && ops->udelay && msec > 0u) {
        ops->udelay(ops->ctx, msec * 1000u);
    }
}

static inline int readReg(const Tb376fcBtMmioOps *ops, uint64_t pa, uint32_t *outVal) {
    if (!ops || !ops->read32 || !outVal) {
        return TB376FC_BT_ERR_ARG;
    }
    if (hitsForbiddenWindow(pa, 4ull)) {
        return TB376FC_BT_ERR_FORBIDDEN_PHYS;
    }
    return (ops->read32(ops->ctx, pa, outVal) == 0) ? TB376FC_BT_OK : TB376FC_BT_ERR_MMIO;
}

static inline int writeReg(const Tb376fcBtMmioOps *ops, uint64_t pa, uint32_t val) {
    if (!ops || !ops->write32) {
        return TB376FC_BT_ERR_READONLY_VIOLATION;
    }
    if (hitsForbiddenWindow(pa, 4ull)) {
        return TB376FC_BT_ERR_FORBIDDEN_PHYS;
    }
    return (ops->write32(ops->ctx, pa, val) == 0) ? TB376FC_BT_OK : TB376FC_BT_ERR_MMIO;
}

static inline int readSe(const Tb376fcBtMmioOps *ops, uint32_t off, uint32_t *outVal) {
    return readReg(ops, TB376FC_BT_QUP2_SE6_BASE + static_cast<uint64_t>(off), outVal);
}

static inline int writeSe(const Tb376fcBtMmioOps *ops, uint32_t off, uint32_t val) {
    return writeReg(ops, TB376FC_BT_QUP2_SE6_BASE + static_cast<uint64_t>(off), val);
}

static inline uint32_t rotr32(uint32_t x, uint32_t n) {
    return (x >> n) | (x << (32u - n));
}

// Freestanding SHA-256 constants (FIPS 180-4)
static constexpr uint32_t kSha256K[64] = {
    0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u,
    0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
    0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u,
    0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
    0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu,
    0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
    0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u,
    0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
    0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u,
    0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
    0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u,
    0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
    0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u,
    0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
    0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u,
    0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u
};

static void sha256Transform(uint32_t state[8], const uint8_t block[64]) {
    uint32_t w[64];
    for (uint32_t i = 0u; i < 16u; ++i) {
        w[i] = (static_cast<uint32_t>(block[i * 4u]) << 24) |
               (static_cast<uint32_t>(block[i * 4u + 1u]) << 16) |
               (static_cast<uint32_t>(block[i * 4u + 2u]) << 8) |
               static_cast<uint32_t>(block[i * 4u + 3u]);
    }
    for (uint32_t i = 16u; i < 64u; ++i) {
        const uint32_t s0 = rotr32(w[i - 15u], 7u) ^ rotr32(w[i - 15u], 18u) ^ (w[i - 15u] >> 3);
        const uint32_t s1 = rotr32(w[i - 2u], 17u) ^ rotr32(w[i - 2u], 19u) ^ (w[i - 2u] >> 10);
        w[i] = w[i - 16u] + s0 + w[i - 7u] + s1;
    }
    uint32_t a = state[0], b = state[1], c = state[2], d = state[3];
    uint32_t e = state[4], f = state[5], g = state[6], h = state[7];
    for (uint32_t i = 0u; i < 64u; ++i) {
        const uint32_t s1 = rotr32(e, 6u) ^ rotr32(e, 11u) ^ rotr32(e, 25u);
        const uint32_t ch = (e & f) ^ ((~e) & g);
        const uint32_t t1 = h + s1 + ch + kSha256K[i] + w[i];
        const uint32_t s0 = rotr32(a, 2u) ^ rotr32(a, 13u) ^ rotr32(a, 22u);
        const uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        const uint32_t t2 = s0 + maj;
        h = g;
        g = f;
        f = e;
        e = d + t1;
        d = c;
        c = b;
        b = a;
        a = t1 + t2;
    }
    state[0] += a;
    state[1] += b;
    state[2] += c;
    state[3] += d;
    state[4] += e;
    state[5] += f;
    state[6] += g;
    state[7] += h;
}

}  // namespace

// ===========================================================================
// Mode Selection, Safety Guards, Crypto & Integrity Primitives
// ===========================================================================
extern "C" uint32_t tb376fcBtSelectMode(uint32_t probeArg, uint32_t activeArg) {
    // Strictly RO probe takes precedence over active; default is fail-closed OFF.
    if (probeArg != 0u) {
        return TB376FC_BT_MODE_PROBE;
    }
    if (activeArg == 1u) {
        return TB376FC_BT_MODE_ACTIVE;
    }
    return TB376FC_BT_MODE_OFF;
}

extern "C" bool tb376fcBtValidatePhysRange(uint64_t physAddr, uint64_t bytes, uint64_t alignment) {
    if (physAddr == 0ull || bytes == 0ull) {
        return false;
    }
    if (alignment > 1ull) {
        if ((alignment & (alignment - 1ull)) != 0ull || (physAddr & (alignment - 1ull)) != 0ull) {
            return false;
        }
    }
    if (bytes - 1ull > UINT64_MAX - physAddr) {
        return false;
    }
    const uint64_t lastByte = physAddr + bytes - 1ull;
    if ((lastByte & ~TB376FC_BT_DMA_PHYS_MASK) != 0ull) {
        return false;
    }
    if (hitsForbiddenWindow(physAddr, bytes)) {
        return false;
    }
    return true;
}

extern "C" uint64_t tb376fcBtMakeSmmuStage1Pte(uint64_t physPage, bool writable, uint8_t attrIdx) {
    if (!tb376fcBtValidatePhysRange(physPage, 4096ull, 4096ull)) {
        return 0ull;
    }
    // Iron Law §2.2: unprivileged peripheral DMA (S2CR.PRIVCFG=0) requires AP[2:1]=0b01 (RW) or 0b11 (RO).
    const uint64_t ap = writable ? TB376FC_BT_SMMU_PTE_AP_EL1_EL0_RW
                                 : TB376FC_BT_SMMU_PTE_AP_EL1_EL0_RO;
    return (physPage & UINT64_C(0x0000fffffffff000)) |
           TB376FC_BT_SMMU_PTE_AF |
           TB376FC_BT_SMMU_PTE_SH_INNER |
           (ap << TB376FC_BT_SMMU_PTE_AP_SHIFT) |
           (static_cast<uint64_t>(attrIdx & 0x7u) << 2) |
           TB376FC_BT_SMMU_PTE_VALID_PAGE;
}

extern "C" bool tb376fcBtValidateSmmuStage1Pte(uint64_t pte) {
    if ((pte & 0x3ull) != TB376FC_BT_SMMU_PTE_VALID_PAGE) {
        return false;
    }
    if ((pte & TB376FC_BT_SMMU_PTE_AF) == 0ull) {
        return false;
    }
    const uint64_t ap = (pte >> TB376FC_BT_SMMU_PTE_AP_SHIFT) & TB376FC_BT_SMMU_PTE_AP_MASK;
    if (ap != TB376FC_BT_SMMU_PTE_AP_EL1_EL0_RW && ap != TB376FC_BT_SMMU_PTE_AP_EL1_EL0_RO) {
        return false;
    }
    const uint64_t pa = pte & UINT64_C(0x0000fffffffff000);
    return tb376fcBtValidatePhysRange(pa, 4096ull, 4096ull);
}

extern "C" int tb376fcBtSpmiValidateObserverReadCmd(uint32_t cmdVal) {
    const uint32_t opcode = (cmdVal >> TB376FC_BT_SPMI_CMD_OP_SHIFT) & TB376FC_BT_SPMI_CMD_OP_MASK;
    if (opcode != TB376FC_BT_SPMI_OP_EXT_READL) {
        return TB376FC_BT_ERR_READONLY_VIOLATION;
    }
    // Single-byte read only (byte count field bits [3:0] == 0) and reserved bits [26:12] == 0.
    if ((cmdVal & 0x07fff00fu) != 0u) {
        return TB376FC_BT_ERR_READONLY_VIOLATION;
    }
    return TB376FC_BT_OK;
}

extern "C" void tb376fcBtSha256(const uint8_t *data, size_t len, uint8_t outDigest[32]) {
    if (!outDigest) {
        return;
    }
    uint32_t state[8] = {
        0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
        0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u
    };
    size_t pos = 0u;
    if (data) {
        while (pos + 64u <= len) {
            sha256Transform(state, data + pos);
            pos += 64u;
        }
    }
    uint8_t tail[128];
    zeroBytes(tail, sizeof(tail));
    const size_t rem = data ? (len - pos) : 0u;
    if (rem > 0u) {
        copyBytes(tail, data + pos, rem);
    }
    tail[rem] = 0x80u;
    const size_t padBlocks = (rem < 56u) ? 1u : 2u;
    const uint64_t bitLen = static_cast<uint64_t>(data ? len : 0u) * 8ull;
    const size_t lenOff = padBlocks * 64u - 8u;
    for (size_t i = 0u; i < 8u; ++i) {
        tail[lenOff + i] = static_cast<uint8_t>((bitLen >> (56u - (i * 8u))) & 0xffu);
    }
    sha256Transform(state, tail);
    if (padBlocks == 2u) {
        sha256Transform(state, tail + 64u);
    }
    for (size_t i = 0u; i < 8u; ++i) {
        outDigest[i * 4u + 0u] = static_cast<uint8_t>((state[i] >> 24) & 0xffu);
        outDigest[i * 4u + 1u] = static_cast<uint8_t>((state[i] >> 16) & 0xffu);
        outDigest[i * 4u + 2u] = static_cast<uint8_t>((state[i] >> 8) & 0xffu);
        outDigest[i * 4u + 3u] = static_cast<uint8_t>(state[i] & 0xffu);
    }
}

extern "C" uint16_t tb376fcBtCrc16Ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0xffffu;
    if (!data) {
        return crc;
    }
    for (size_t i = 0u; i < len; ++i) {
        crc ^= static_cast<uint16_t>(static_cast<uint16_t>(data[i]) << 8);
        for (uint32_t b = 0u; b < 8u; ++b) {
            if ((crc & 0x8000u) != 0u) {
                crc = static_cast<uint16_t>((crc << 1) ^ 0x1021u);
            } else {
                crc = static_cast<uint16_t>(crc << 1);
            }
        }
    }
    return crc;
}

// ===========================================================================
// SPMI PMIC Arbiter v7.0.2 / v5 Helpers (pm8550vs@6 gpio4 BT_EN = PPID 0x068b)
// ===========================================================================
namespace {

struct SpmiLayout {
    uint32_t apidMapOff;
    uint32_t maxApids;
    uint32_t obsEeStride;
    uint32_t obsStride;
    uint32_t chnlStride;
};

static bool spmiLayoutForVersion(uint32_t hwVer, SpmiLayout *out) {
    if (!out) {
        return false;
    }
    if (hwVer >= TB376FC_BT_SPMI_V7_MIN && hwVer < TB376FC_BT_SPMI_V7_MAX_EXCL) {
        out->apidMapOff = TB376FC_BT_SPMI_V7_APID_MAP;
        out->maxApids = TB376FC_BT_SPMI_V7_MAX_APIDS;
        out->obsEeStride = TB376FC_BT_SPMI_V7_OBS_EE;
        out->obsStride = TB376FC_BT_SPMI_V7_OBS_STRIDE;
        out->chnlStride = TB376FC_BT_SPMI_V7_CHNL_STRIDE;
        return true;
    }
    if (hwVer >= TB376FC_BT_SPMI_V5_MIN && hwVer < TB376FC_BT_SPMI_V7_MIN) {
        out->apidMapOff = TB376FC_BT_SPMI_V5_APID_MAP;
        out->maxApids = TB376FC_BT_SPMI_V5_MAX_APIDS;
        out->obsEeStride = TB376FC_BT_SPMI_V5_OBS_EE;
        out->obsStride = TB376FC_BT_SPMI_V5_OBS_STRIDE;
        out->chnlStride = TB376FC_BT_SPMI_V5_CHNL_STRIDE;
        return true;
    }
    return false;
}

static int spmiObserverReadByte(
    const Tb376fcBtMmioOps *ops,
    const SpmiLayout *lay,
    uint32_t apid,
    uint8_t regOff,
    uint8_t *outByte) {
    if (!ops || !ops->read32 || !ops->spmiObsrvrReadCmd32 || !lay || !outByte || apid >= lay->maxApids) {
        return TB376FC_BT_ERR_ARG;
    }
    *outByte = 0u;
    const uint64_t chOff = (static_cast<uint64_t>(lay->obsEeStride) * TB376FC_BT_SPMI_EE) +
                           (static_cast<uint64_t>(lay->obsStride) * apid);
    if (chOff + 0x20ull > TB376FC_BT_SPMI_OBSRVR_SIZE) {
        return TB376FC_BT_ERR_ARG;
    }
    const uint32_t cmd = (TB376FC_BT_SPMI_OP_EXT_READL << TB376FC_BT_SPMI_CMD_OP_SHIFT) |
                         ((static_cast<uint32_t>(regOff) & 0xffu) << 4);
    const int valRc = tb376fcBtSpmiValidateObserverReadCmd(cmd);
    if (valRc != TB376FC_BT_OK) {
        return valRc;
    }
    const uint64_t base = TB376FC_BT_SPMI_OBSRVR_BASE + chOff;
    int lastRc = TB376FC_BT_ERR_SPMI_IO;
    for (uint32_t attempt = 0u; attempt < 8u; ++attempt) {
        if (attempt > 0u) {
            doUdelay(ops, 200u * attempt);
        }
        if (ops->spmiObsrvrReadCmd32(ops->ctx, base + TB376FC_BT_SPMI_CMD_OFF, cmd) != 0) {
            lastRc = TB376FC_BT_ERR_SPMI_IO;
            continue;
        }
        doDsb(ops);
        uint32_t st = 0u;
        bool regErr = false;
        for (uint32_t i = 0u; i < kSpmiPollLimit; ++i) {
            if (readReg(ops, base + TB376FC_BT_SPMI_STATUS_OFF, &st) != TB376FC_BT_OK) {
                regErr = true;
                break;
            }
            if (st != 0u) {
                break;
            }
        }
        if (regErr) {
            lastRc = TB376FC_BT_ERR_SPMI_IO;
            continue;
        }
        if (st == 0u) {
            lastRc = TB376FC_BT_ERR_TIMEOUT;
            continue;
        }
        if ((st & TB376FC_BT_SPMI_STATUS_DONE) == 0u || (st & TB376FC_BT_SPMI_STATUS_ERR_MASK) != 0u) {
            lastRc = TB376FC_BT_ERR_SPMI_IO;
            continue;
        }
        uint32_t rdata = 0u;
        if (readReg(ops, base + TB376FC_BT_SPMI_RDATA0_OFF, &rdata) != TB376FC_BT_OK) {
            lastRc = TB376FC_BT_ERR_SPMI_IO;
            continue;
        }
        *outByte = static_cast<uint8_t>(rdata & 0xffu);
        return TB376FC_BT_OK;
    }
    return lastRc;
}

static int spmiChnlWriteByte(
    const Tb376fcBtMmioOps *ops,
    const SpmiLayout *lay,
    uint32_t apid,
    uint8_t regOff,
    uint8_t val) {
    if (!ops || !ops->read32 || !lay || apid >= lay->maxApids) {
        return TB376FC_BT_ERR_ARG;
    }
    if (!ops->write32) {
        return TB376FC_BT_ERR_READONLY_VIOLATION;
    }
    const uint64_t chOff = static_cast<uint64_t>(lay->chnlStride) * apid;
    if (chOff + 0x20ull > TB376FC_BT_SPMI_CHNLS_SIZE) {
        return TB376FC_BT_ERR_ARG;
    }
    const uint64_t base = TB376FC_BT_SPMI_CHNLS_BASE + chOff;
    const uint32_t cmd = (TB376FC_BT_SPMI_OP_EXT_WRITEL << TB376FC_BT_SPMI_CMD_OP_SHIFT) |
                         ((static_cast<uint32_t>(regOff) & 0xffu) << 4);
    int lastRc = TB376FC_BT_ERR_SPMI_IO;
    for (uint32_t attempt = 0u; attempt < 8u; ++attempt) {
        if (attempt > 0u) {
            doUdelay(ops, 200u * attempt);
        }
        int rc = writeReg(ops, base + TB376FC_BT_SPMI_WDATA0_OFF, static_cast<uint32_t>(val));
        if (rc != TB376FC_BT_OK) {
            lastRc = rc;
            continue;
        }
        rc = writeReg(ops, base + TB376FC_BT_SPMI_CMD_OFF, cmd);
        if (rc != TB376FC_BT_OK) {
            lastRc = rc;
            continue;
        }
        doDsb(ops);
        uint32_t st = 0u;
        bool regErr = false;
        for (uint32_t i = 0u; i < kSpmiPollLimit; ++i) {
            if (readReg(ops, base + TB376FC_BT_SPMI_STATUS_OFF, &st) != TB376FC_BT_OK) {
                regErr = true;
                break;
            }
            if (st != 0u) {
                break;
            }
        }
        if (regErr) {
            lastRc = TB376FC_BT_ERR_SPMI_IO;
            continue;
        }
        if (st == 0u) {
            lastRc = TB376FC_BT_ERR_TIMEOUT;
            continue;
        }
        if ((st & TB376FC_BT_SPMI_STATUS_DONE) == 0u || (st & TB376FC_BT_SPMI_STATUS_ERR_MASK) != 0u) {
            lastRc = TB376FC_BT_ERR_SPMI_IO;
            continue;
        }
        return TB376FC_BT_OK;
    }
    return lastRc;
}

static int readTlmmPin(const Tb376fcBtMmioOps *ops, uint32_t gpio, Tb376fcBtTlmmPinState *out) {
    if (!ops || !out || gpio >= TB376FC_BT_TLMM_GPIO_COUNT) {
        return TB376FC_BT_ERR_ARG;
    }
    zeroBytes(out, sizeof(*out));
    out->gpio = gpio;
    const uint64_t base = TB376FC_BT_TLMM_GPIO_BASE +
                          (static_cast<uint64_t>(gpio) * TB376FC_BT_TLMM_GPIO_STRIDE);
    int rc = readReg(ops, base + TB376FC_BT_TLMM_REG_CFG, &out->cfg);
    if (rc != TB376FC_BT_OK) {
        return rc;
    }
    rc = readReg(ops, base + TB376FC_BT_TLMM_REG_IN_OUT, &out->inOut);
    if (rc != TB376FC_BT_OK) {
        return rc;
    }
    out->pull = static_cast<uint8_t>(out->cfg & 0x3u);
    out->func = static_cast<uint8_t>((out->cfg >> 2) & 0xfu);
    out->drive = static_cast<uint8_t>((out->cfg >> 6) & 0x7u);
    out->oe = static_cast<uint8_t>((out->cfg >> 9) & 0x1u);
    out->inLevel = static_cast<uint8_t>(out->inOut & 0x1u);
    out->outLevel = static_cast<uint8_t>((out->inOut >> 1) & 0x1u);
    return TB376FC_BT_OK;
}

static bool btRpmhWaitEq(
    const Tb376fcBtMmioOps *ops,
    uint64_t pa,
    uint32_t expected,
    uint32_t maxTries) {
    for (uint32_t i = 0u; i < maxTries; ++i) {
        uint32_t v = 0u;
        if (readReg(ops, pa, &v) == TB376FC_BT_OK && v == expected) {
            return true;
        }
        doUdelay(ops, 1u);
    }
    return false;
}

static int rpmhSendActiveCmdsLocked(
    const Tb376fcBtMmioOps *ops,
    const uint32_t *addrs,
    const uint32_t *datas,
    const bool *waits,
    size_t count) {
    uint32_t rscId = 0u;
    int rc = readReg(ops, TB376FC_BT_RPMH_RSC_BASE + 0x0u, &rscId);
    if (rc != TB376FC_BT_OK || rscId == 0u || rscId == 0xffffffffu) {
        return TB376FC_BT_ERR_RPMH;
    }
    const uint32_t major = (rscId >> 16) & 0xffu;
    const uint32_t cmdStride = (major > 2u) ? 0x18u : 0x14u;
    const uint32_t waitOff = (major > 2u) ? 0x20u : 0x10u;
    const uint32_t ctrlOff = (major > 2u) ? 0x24u : 0x14u;
    const uint32_t statOff = (major > 2u) ? 0x28u : 0x18u;
    const uint32_t cmdEnOff = (major > 2u) ? 0x2cu : 0x1cu;
    const uint32_t msgIdOff = (major > 2u) ? 0x34u : 0x30u;
    const uint32_t addrOff = (major > 2u) ? 0x38u : 0x34u;
    const uint32_t dataOff = (major > 2u) ? 0x3cu : 0x38u;
    const uint32_t cmdStatOff = (major > 2u) ? 0x40u : 0x3cu;
    static constexpr uint32_t kCmdStatIssued = (1u << 8);
    static constexpr uint32_t kCmdStatCompl = (1u << 16);
    static constexpr uint32_t kShortWait = 2000u;

    uint32_t chosen = 0xffffffffu;
    for (uint32_t tries = 0u; tries < 200u && chosen == 0xffffffffu; ++tries) {
        const bool requireTriggerClear = (tries < 100u);
        for (uint32_t t = 0u; t < TB376FC_BT_RPMH_ACTIVE_TCS_COUNT; ++t) {
            const uint64_t tb = TB376FC_BT_RPMH_RSC_BASE + TB376FC_BT_RPMH_TCS_OFFSET +
                                (static_cast<uint64_t>(t) * TB376FC_BT_RPMH_TCS_DISTANCE);
            uint32_t st = 0u;
            uint32_t ct = 0u;
            if (readReg(ops, tb + statOff, &st) == TB376FC_BT_OK && (st & 0x1u) != 0u &&
                readReg(ops, tb + ctrlOff, &ct) == TB376FC_BT_OK &&
                (!requireTriggerClear || (ct & TB376FC_BT_RPMH_TCS_CTRL_TRIGGER) == 0u)) {
                chosen = t;
                break;
            }
        }
        if (chosen == 0xffffffffu) {
            doUdelay(ops, 10u);
        }
    }
    if (chosen == 0xffffffffu) {
        return TB376FC_BT_ERR_RPMH;
    }

    const uint64_t tcsBase = TB376FC_BT_RPMH_RSC_BASE + TB376FC_BT_RPMH_TCS_OFFSET +
                             (static_cast<uint64_t>(chosen) * TB376FC_BT_RPMH_TCS_DISTANCE);
    const uint64_t irqBase = TB376FC_BT_RPMH_RSC_BASE + TB376FC_BT_RPMH_TCS_OFFSET;
    const uint32_t tcsMask = 1u << chosen;

    // Clear stale bootloader TRIGGER/SYNC_MODE if reclaiming an IDLE slot.
    uint32_t preCtrl = 0u;
    if (readReg(ops, tcsBase + ctrlOff, &preCtrl) == TB376FC_BT_OK &&
        (preCtrl & (TB376FC_BT_RPMH_TCS_CTRL_TRIGGER | TB376FC_BT_RPMH_TCS_CTRL_SYNC)) != 0u) {
        const uint32_t preClrTrig = preCtrl & ~TB376FC_BT_RPMH_TCS_CTRL_TRIGGER;
        const uint32_t preClrBoth = preCtrl & ~(TB376FC_BT_RPMH_TCS_CTRL_TRIGGER | TB376FC_BT_RPMH_TCS_CTRL_SYNC);
        (void)writeReg(ops, tcsBase + ctrlOff, preClrTrig);
        (void)btRpmhWaitEq(ops, tcsBase + ctrlOff, preClrTrig, kShortWait);
        (void)writeReg(ops, tcsBase + ctrlOff, preClrBoth);
        (void)btRpmhWaitEq(ops, tcsBase + ctrlOff, preClrBoth, kShortWait);
    }

    if (writeReg(ops, tcsBase + cmdEnOff, 0u) != TB376FC_BT_OK ||
        !btRpmhWaitEq(ops, tcsBase + cmdEnOff, 0u, kShortWait) ||
        writeReg(ops, tcsBase + waitOff, 0u) != TB376FC_BT_OK ||
        !btRpmhWaitEq(ops, tcsBase + waitOff, 0u, kShortWait)) {
        return TB376FC_BT_ERR_RPMH;
    }
    uint32_t origIrqEn = 0u;
    (void)readReg(ops, irqBase + 0x00u, &origIrqEn);
    auto restoreIrqBit = [ops, tcsMask, origIrqEn]() {
        uint32_t curIrqEn = origIrqEn;
        (void)readReg(ops, irqBase + 0x00u, &curIrqEn);
        (void)writeReg(ops, irqBase + 0x00u, (curIrqEn & ~tcsMask) | (origIrqEn & tcsMask));
    };
    (void)writeReg(ops, irqBase + 0x00u, origIrqEn & ~tcsMask);
    (void)writeReg(ops, irqBase + 0x08u, tcsMask);

    uint32_t enMask = 0u;
    uint32_t wtMask = 0u;
    size_t waitExpected = 0u;
    for (size_t i = 0u; i < count; ++i) {
        const uint64_t cBase = tcsBase + (static_cast<uint64_t>(i) * cmdStride);
        const uint32_t msgId = waits[i] ? TB376FC_BT_RPMH_MSGID_WRITE_WAIT : TB376FC_BT_RPMH_MSGID_WRITE_FIRE;
        if (writeReg(ops, cBase + msgIdOff, msgId) != TB376FC_BT_OK ||
            writeReg(ops, cBase + addrOff, addrs[i]) != TB376FC_BT_OK ||
            writeReg(ops, cBase + dataOff, datas[i]) != TB376FC_BT_OK) {
            restoreIrqBit();
            doDsb(ops);
            return TB376FC_BT_ERR_RPMH;
        }
        enMask |= (1u << i);
        if (waits[i]) {
            wtMask |= (1u << i);
            waitExpected += 1u;
        }
    }
    if (writeReg(ops, tcsBase + waitOff, wtMask) != TB376FC_BT_OK ||
        writeReg(ops, tcsBase + cmdEnOff, enMask) != TB376FC_BT_OK) {
        (void)writeReg(ops, tcsBase + cmdEnOff, 0u);
        (void)writeReg(ops, tcsBase + waitOff, 0u);
        restoreIrqBit();
        doDsb(ops);
        return TB376FC_BT_ERR_RPMH;
    }
    doDsb(ops);

    // Verified qcom_rpmh.ko __tcs_set_trigger(true) with readback waits.
    bool prepOk = true;
    uint32_t ctrlOrig = 0u;
    (void)readReg(ops, tcsBase + ctrlOff, &ctrlOrig);
    const uint32_t clrTrig = ctrlOrig & ~TB376FC_BT_RPMH_TCS_CTRL_TRIGGER;
    const uint32_t clrBoth = ctrlOrig & ~(TB376FC_BT_RPMH_TCS_CTRL_TRIGGER | TB376FC_BT_RPMH_TCS_CTRL_SYNC);
    if (writeReg(ops, tcsBase + ctrlOff, clrTrig) != TB376FC_BT_OK ||
        !btRpmhWaitEq(ops, tcsBase + ctrlOff, clrTrig, kShortWait)) {
        prepOk = false;
    }
    if (prepOk &&
        (writeReg(ops, tcsBase + ctrlOff, clrBoth) != TB376FC_BT_OK ||
         !btRpmhWaitEq(ops, tcsBase + ctrlOff, clrBoth, kShortWait))) {
        prepOk = false;
    }
    if (prepOk &&
        (writeReg(ops, tcsBase + ctrlOff, TB376FC_BT_RPMH_TCS_CTRL_SYNC) != TB376FC_BT_OK ||
         !btRpmhWaitEq(ops, tcsBase + ctrlOff, TB376FC_BT_RPMH_TCS_CTRL_SYNC, kShortWait))) {
        prepOk = false;
    }
    if (!prepOk) {
        (void)writeReg(ops, tcsBase + cmdEnOff, 0u);
        (void)btRpmhWaitEq(ops, tcsBase + cmdEnOff, 0u, kShortWait);
        (void)writeReg(ops, tcsBase + waitOff, 0u);
        (void)btRpmhWaitEq(ops, tcsBase + waitOff, 0u, kShortWait);
        restoreIrqBit();
        doDsb(ops);
        return TB376FC_BT_ERR_RPMH;
    }
    doDsb(ops);
    if (writeReg(ops, tcsBase + ctrlOff, TB376FC_BT_RPMH_TCS_CTRL_SYNC | TB376FC_BT_RPMH_TCS_CTRL_TRIGGER) != TB376FC_BT_OK) {
        (void)writeReg(ops, tcsBase + cmdEnOff, 0u);
        (void)writeReg(ops, tcsBase + waitOff, 0u);
        restoreIrqBit();
        doDsb(ops);
        return TB376FC_BT_ERR_RPMH;
    }
    doDsb(ops);

    // Mandatory 20 us post-TRIGGER delay (~384 XO cycles) before first TCS_STATUS poll so fast
    // Oryon cores never read stale pre-trigger IDLE and abort an in-flight transaction.
    doUdelay(ops, 20u);

    const uint32_t pollLimit = 5000u;
    const uint32_t fallbackTries = 50u;
    bool done = false;
    for (uint32_t i = 0u; i < pollLimit; ++i) {
        uint32_t irqSt = 0u;
        (void)readReg(ops, irqBase + 0x04u, &irqSt);
        uint32_t st = 0u;
        if (readReg(ops, tcsBase + statOff, &st) == TB376FC_BT_OK && (st & 0x1u) != 0u) {
            bool allSettled = true;
            size_t complCnt = 0u;
            for (size_t c = 0u; c < count; ++c) {
                if (!waits[c]) {
                    // Fire-and-forget (MSG_WRITE_FIRE, MSG_RESP_REQ=0): SM8735P RSC v3.0
                    // sets ISSUED=1 on dispatch and never sets COMPL=1 because no ack is requested.
                    continue;
                }
                uint32_t cst = 0u;
                const uint64_t cBase = tcsBase + (static_cast<uint64_t>(c) * cmdStride);
                if (readReg(ops, cBase + cmdStatOff, &cst) == TB376FC_BT_OK) {
                    if ((cst & (kCmdStatIssued | kCmdStatCompl)) == kCmdStatIssued) {
                        allSettled = false;
                        break;
                    }
                    if ((cst & kCmdStatCompl) != 0u) {
                        complCnt += 1u;
                    }
                }
            }
            const bool allWaitCompl = (waitExpected > 0u) && (complCnt == waitExpected);
            const bool confirmed = ((irqSt & tcsMask) != 0u) || allWaitCompl || (i >= fallbackTries);
            if (allSettled && confirmed) {
                doUdelay(ops, 5u);
                uint32_t st2 = 0u;
                if (readReg(ops, tcsBase + statOff, &st2) == TB376FC_BT_OK && (st2 & 0x1u) != 0u) {
                    done = true;
                    break;
                }
            }
        }
        doUdelay(ops, 10u);
    }

    // Verified qcom_rpmh.ko tcs_tx_done teardown: clear TRIGGER/SYNC, CMD_EN=0, WAIT=0, IRQ_CLR.
    if (done) {
        uint32_t curCtrl = 0u;
        (void)readReg(ops, tcsBase + ctrlOff, &curCtrl);
        const uint32_t tdTrig = curCtrl & ~TB376FC_BT_RPMH_TCS_CTRL_TRIGGER;
        const uint32_t tdBoth = curCtrl & ~(TB376FC_BT_RPMH_TCS_CTRL_TRIGGER | TB376FC_BT_RPMH_TCS_CTRL_SYNC);
        (void)writeReg(ops, tcsBase + ctrlOff, tdTrig);
        (void)btRpmhWaitEq(ops, tcsBase + ctrlOff, tdTrig, kShortWait);
        (void)writeReg(ops, tcsBase + ctrlOff, tdBoth);
        (void)btRpmhWaitEq(ops, tcsBase + ctrlOff, tdBoth, kShortWait);
        (void)writeReg(ops, tcsBase + cmdEnOff, 0u);
        (void)btRpmhWaitEq(ops, tcsBase + cmdEnOff, 0u, kShortWait);
        (void)writeReg(ops, tcsBase + waitOff, 0u);
        (void)btRpmhWaitEq(ops, tcsBase + waitOff, 0u, kShortWait);
    }
    (void)writeReg(ops, irqBase + 0x08u, tcsMask);
    restoreIrqBit();
    doDsb(ops);
    return done ? TB376FC_BT_OK : TB376FC_BT_ERR_TIMEOUT;
}

static int rpmhSendActiveCmds(
    const Tb376fcBtMmioOps *ops,
    const uint32_t *addrs,
    const uint32_t *datas,
    const bool *waits,
    size_t count) {
    if (!ops || !ops->read32 || !addrs || !datas || !waits || count == 0u || count > 16u) {
        return TB376FC_BT_ERR_ARG;
    }
    if (!ops->write32) {
        return TB376FC_BT_ERR_READONLY_VIOLATION;
    }
    if (&tb376fc_rpmh_drv2_lock != nullptr) {
        tb376fc_rpmh_drv2_lock();
    }
    const int rc = rpmhSendActiveCmdsLocked(ops, addrs, datas, waits, count);
    if (&tb376fc_rpmh_drv2_unlock != nullptr) {
        tb376fc_rpmh_drv2_unlock();
    }
    return rc;
}

}  // namespace

extern "C" int tb376fcBtSpmiFindApid(
    const Tb376fcBtMmioOps *ops,
    uint32_t hwVer,
    uint16_t ppid,
    int32_t *outApid) {
    if (!ops || !ops->read32 || !outApid) {
        return TB376FC_BT_ERR_ARG;
    }
    *outApid = -1;
    SpmiLayout lay{};
    if (!spmiLayoutForVersion(hwVer, &lay)) {
        return TB376FC_BT_ERR_SPMI_VERSION;
    }
    for (uint32_t apid = 0u; apid < lay.maxApids; ++apid) {
        const uint64_t off = static_cast<uint64_t>(lay.apidMapOff) + (4ull * apid);
        if (off + 4ull > TB376FC_BT_SPMI_CORE_SIZE) {
            break;
        }
        uint32_t regVal = 0u;
        if (readReg(ops, TB376FC_BT_SPMI_CORE_BASE + off, &regVal) != TB376FC_BT_OK) {
            return TB376FC_BT_ERR_SPMI_IO;
        }
        if (regVal == 0u) {
            continue;
        }
        const uint16_t foundPpid = static_cast<uint16_t>((regVal >> 8) & 0x0fffu);
        if (foundPpid == ppid) {
            *outApid = static_cast<int32_t>(apid);
            return TB376FC_BT_OK;
        }
    }
    return TB376FC_BT_ERR_SPMI_APID;
}

extern "C" int tb376fcBtSpmiReadGpioState(
    const Tb376fcBtMmioOps *ops,
    uint32_t hwVer,
    uint32_t apid,
    Tb376fcBtSpmiGpioSnapshot *out) {
    if (!ops || !ops->read32 || !out) {
        return TB376FC_BT_ERR_ARG;
    }
    SpmiLayout lay{};
    if (!spmiLayoutForVersion(hwVer, &lay) || apid >= lay.maxApids) {
        return TB376FC_BT_ERR_SPMI_VERSION;
    }
    const uint64_t chOff = (static_cast<uint64_t>(lay.obsEeStride) * TB376FC_BT_SPMI_EE) +
                           (static_cast<uint64_t>(lay.obsStride) * apid);
    if (chOff + 0x20ull <= TB376FC_BT_SPMI_OBSRVR_SIZE) {
        const uint64_t obsBase = TB376FC_BT_SPMI_OBSRVR_BASE + chOff;
        (void)readReg(ops, obsBase + TB376FC_BT_SPMI_STATUS_OFF, &out->passiveObsStatus);
        (void)readReg(ops, obsBase + TB376FC_BT_SPMI_RDATA0_OFF, &out->passiveObsRdata0);
    }
    if (!ops->spmiObsrvrReadCmd32) {
        // Strictly 0-MMIO-write mode: do not write OBSRVR CMD; preserve passive readback only.
        out->observerQueried = false;
        return TB376FC_BT_OK;
    }
    int rc = spmiObserverReadByte(ops, &lay, apid, TB376FC_PMIC_GPIO_REG_INT_RT_STS, &out->rtSts);
    if (rc != TB376FC_BT_OK) {
        return rc;
    }
    (void)spmiObserverReadByte(ops, &lay, apid, TB376FC_PMIC_GPIO_REG_MODE_CTL, &out->modeCtl);
    (void)spmiObserverReadByte(ops, &lay, apid, TB376FC_PMIC_GPIO_REG_DIG_VIN_CTL, &out->vinCtl);
    (void)spmiObserverReadByte(ops, &lay, apid, TB376FC_PMIC_GPIO_REG_DIG_PULL_CTL, &out->pullCtl);
    (void)spmiObserverReadByte(ops, &lay, apid, TB376FC_PMIC_GPIO_REG_DIG_OUT_SRC, &out->outSrcCtl);
    (void)spmiObserverReadByte(ops, &lay, apid, TB376FC_PMIC_GPIO_REG_DIG_OUT_CTL, &out->outCtl);
    (void)spmiObserverReadByte(ops, &lay, apid, TB376FC_PMIC_GPIO_REG_EN_CTL, &out->enCtl);
    out->observerQueried = true;
    out->btEnEnabled = (out->enCtl & TB376FC_PMIC_GPIO_PERPH_EN) != 0u;
    out->btEnHigh = ((out->rtSts & TB376FC_PMIC_GPIO_RT_STS_PIN_LVL) != 0u) ||
                    ((out->outSrcCtl & TB376FC_PMIC_GPIO_OUT_HIGH) != 0u);
    return TB376FC_BT_OK;
}

extern "C" int tb376fcBtSequenceBtEn(
    const Tb376fcBtMmioOps *ops,
    uint32_t hwVer,
    uint32_t apid,
    bool powerOn) {
    if (!ops || !ops->read32) {
        return TB376FC_BT_ERR_ARG;
    }
    if (!ops->write32) {
        return TB376FC_BT_ERR_READONLY_VIOLATION;
    }
    SpmiLayout lay{};
    if (!spmiLayoutForVersion(hwVer, &lay) || apid >= lay.maxApids) {
        return TB376FC_BT_ERR_SPMI_VERSION;
    }
    // Configure pm8550vs@6 gpio4: vin-2, no-pull, push-pull low-drive, normal output, enabled.
    int rc = spmiChnlWriteByte(ops, &lay, apid, TB376FC_PMIC_GPIO_REG_DIG_VIN_CTL, TB376FC_PMIC_GPIO_VIN_2);
    if (rc != TB376FC_BT_OK) return rc;
    rc = spmiChnlWriteByte(ops, &lay, apid, TB376FC_PMIC_GPIO_REG_DIG_PULL_CTL, TB376FC_PMIC_GPIO_PULL_NONE);
    if (rc != TB376FC_BT_OK) return rc;
    rc = spmiChnlWriteByte(ops, &lay, apid, TB376FC_PMIC_GPIO_REG_DIG_OUT_CTL, TB376FC_PMIC_GPIO_OUT_CMOS_LOW_DRV);
    if (rc != TB376FC_BT_OK) return rc;
    rc = spmiChnlWriteByte(ops, &lay, apid, TB376FC_PMIC_GPIO_REG_MODE_CTL, TB376FC_PMIC_GPIO_MODE_OUTPUT);
    if (rc != TB376FC_BT_OK) return rc;
    rc = spmiChnlWriteByte(ops, &lay, apid, TB376FC_PMIC_GPIO_REG_EN_CTL, TB376FC_PMIC_GPIO_PERPH_EN);
    if (rc != TB376FC_BT_OK) return rc;

    // Drive BT_EN LOW first (always clean reset baseline), hold 100 ms when powering on.
    rc = spmiChnlWriteByte(ops, &lay, apid, TB376FC_PMIC_GPIO_REG_DIG_OUT_SRC, TB376FC_PMIC_GPIO_OUT_LOW);
    if (rc != TB376FC_BT_OK) return rc;
    if (!powerOn) {
        return TB376FC_BT_OK;
    }
    doMsleep(ops, TB376FC_BT_RESET_HOLD_LOW_MS);

    // Raise BT_EN HIGH and wait 60 ms for Orne ROM bootloader UART readiness.
    rc = spmiChnlWriteByte(ops, &lay, apid, TB376FC_PMIC_GPIO_REG_DIG_OUT_SRC, TB376FC_PMIC_GPIO_OUT_HIGH);
    if (rc != TB376FC_BT_OK) return rc;
    doMsleep(ops, TB376FC_BT_RESET_SETTLE_HIGH_MS);
    return TB376FC_BT_OK;
}

// ===========================================================================
// Mode 1: Strictly Read-Only Hardware Probe (write32=nullptr / 0 MMIO writes)
// ===========================================================================
extern "C" int tb376fcBtProbe(const Tb376fcBtMmioOps *ops, Tb376fcBtProbeResult *out) {
    if (!ops || !ops->read32 || !out) {
        return TB376FC_BT_ERR_ARG;
    }

    // Hard-enforce RO invariant: strip write32 regardless of what the caller passed.
    Tb376fcBtMmioOps roOps = *ops;
    roOps.write32 = nullptr;

    zeroBytes(out, sizeof(*out));
    out->zeroMmioWritesEnforced = (roOps.write32 == nullptr && roOps.spmiObsrvrReadCmd32 == nullptr);
    out->smmu.qup2SmrSlot = -1;
    out->smmu.qup2Bank = -1;
    out->smmu.gpi2SmrSlot = -1;
    out->spmi.btEnApid = -1;
    out->spmi.fmdClkApid = -1;

    // 1. Read GCC QUPv3_2 SE6 branch vote, CBCRs, and RCG2 state.
    Tb376fcBtGccSnapshot *gcc = &out->gcc;
    if (readReg(&roOps, TB376FC_BT_GCC_BASE + TB376FC_GCC_APCS_CLK_ENA_VOTE_2, &gcc->voteReg) != TB376FC_BT_OK ||
        readReg(&roOps, TB376FC_BT_GCC_BASE + TB376FC_GCC_QUP2_M_AHB_CBCR, &gcc->mAhbCbcr) != TB376FC_BT_OK ||
        readReg(&roOps, TB376FC_BT_GCC_BASE + TB376FC_GCC_QUP2_S_AHB_CBCR, &gcc->sAhbCbcr) != TB376FC_BT_OK ||
        readReg(&roOps, TB376FC_BT_GCC_BASE + TB376FC_GCC_QUP2_CORE_CBCR, &gcc->coreCbcr) != TB376FC_BT_OK ||
        readReg(&roOps, TB376FC_BT_GCC_BASE + TB376FC_GCC_QUP2_CORE_2X_CBCR, &gcc->core2xCbcr) != TB376FC_BT_OK ||
        readReg(&roOps, TB376FC_BT_GCC_BASE + TB376FC_GCC_QUP2_SE6_CBCR, &gcc->se6Cbcr) != TB376FC_BT_OK ||
        readReg(&roOps, TB376FC_BT_GCC_BASE + TB376FC_GCC_QUP2_SE6_CMD_RCGR, &gcc->se6CmdRcgr) != TB376FC_BT_OK ||
        readReg(&roOps, TB376FC_BT_GCC_BASE + TB376FC_GCC_QUP2_SE6_CFG_RCGR, &gcc->se6CfgRcgr) != TB376FC_BT_OK ||
        readReg(&roOps, TB376FC_BT_GCC_BASE + TB376FC_GCC_QUP2_SE6_M_REG, &gcc->se6M) != TB376FC_BT_OK ||
        readReg(&roOps, TB376FC_BT_GCC_BASE + TB376FC_GCC_QUP2_SE6_N_REG, &gcc->se6N) != TB376FC_BT_OK ||
        readReg(&roOps, TB376FC_BT_GCC_BASE + TB376FC_GCC_QUP2_SE6_D_REG, &gcc->se6D) != TB376FC_BT_OK) {
        out->status = TB376FC_BT_ERR_MMIO;
        return out->status;
    }
    gcc->ahbRunning = ((gcc->mAhbCbcr & TB376FC_GCC_CBCR_CLK_OFF) == 0u) &&
                      ((gcc->sAhbCbcr & TB376FC_GCC_CBCR_CLK_OFF) == 0u);
    gcc->se6Running = ((gcc->se6Cbcr & TB376FC_GCC_CBCR_CLK_OFF) == 0u);

    // 2. Read QUPv3_2 wrapper + SE6 GENI FW revision, protocol, clock, and DMA state (only if AHB clocks on).
    Tb376fcBtGeniSnapshot *geni = &out->geni;
    if (gcc->ahbRunning) {
        if (readReg(&roOps, TB376FC_BT_QUP2_WRAPPER_BASE + TB376FC_BT_QUPV3_HW_VER_REG, &geni->qupHwVersion) != TB376FC_BT_OK ||
            readSe(&roOps, TB376FC_GENI_FW_REVISION_RO, &geni->fwRevision) != TB376FC_BT_OK ||
            readSe(&roOps, TB376FC_GENI_IF_DISABLE_RO, &geni->ifDisable) != TB376FC_BT_OK ||
            readSe(&roOps, TB376FC_SE_GENI_STATUS, &geni->geniStatus) != TB376FC_BT_OK ||
            readSe(&roOps, TB376FC_GENI_SER_M_CLK_CFG, &geni->serMClkCfg) != TB376FC_BT_OK ||
            readSe(&roOps, TB376FC_GENI_SER_S_CLK_CFG, &geni->serSClkCfg) != TB376FC_BT_OK ||
            readSe(&roOps, TB376FC_SE_GENI_DMA_MODE_EN, &geni->dmaModeEn) != TB376FC_BT_OK ||
            readSe(&roOps, TB376FC_SE_HW_PARAM_0, &geni->hwParam0) != TB376FC_BT_OK ||
            readSe(&roOps, TB376FC_SE_HW_PARAM_1, &geni->hwParam1) != TB376FC_BT_OK ||
            readSe(&roOps, TB376FC_SE_UART_TX_TRANS_CFG, &geni->txTransCfg) != TB376FC_BT_OK ||
            readSe(&roOps, TB376FC_SE_UART_RX_TRANS_CFG, &geni->rxTransCfg) != TB376FC_BT_OK ||
            readSe(&roOps, TB376FC_SE_UART_MANUAL_RFR, &geni->manualRfr) != TB376FC_BT_OK) {
            out->status = TB376FC_BT_ERR_MMIO;
            return out->status;
        }
        geni->protocol = (geni->fwRevision >> TB376FC_GENI_FW_PROTO_SHIFT) & TB376FC_GENI_FW_PROTO_MASK;
        geni->fifoDisabled = (geni->ifDisable & TB376FC_GENI_FIFO_IF_DISABLE) != 0u;
        geni->uartProtocolOk = (geni->protocol == TB376FC_GENI_PROTO_UART);
        geni->mClkEnabled = (geni->serMClkCfg & TB376FC_GENI_SER_CLK_EN) != 0u;
        geni->sClkEnabled = (geni->serSClkCfg & TB376FC_GENI_SER_CLK_EN) != 0u;
        const uint32_t major = geni->qupHwVersion >> 28;
        const uint32_t minor = (geni->qupHwVersion >> 16) & 0xfffu;
        const uint32_t depthMask = ((major == 3u && minor >= 10u) || major > 3u) ? 0xffu : 0x3fu;
        geni->txFifoDepth = (geni->hwParam0 >> 16) & depthMask;
        geni->rxFifoDepth = (geni->hwParam1 >> 16) & depthMask;
        geni->fifoWidthBits = (geni->hwParam0 >> 24) & 0x3fu;
    }

    // 3. Read APPS_SMMU (0x15000000) status for QUP2 SID 0x423 (and GPI2 SID 0x436), applying CB_FSR & 0xC00001FEU.
    Tb376fcBtSmmuSnapshot *smmu = &out->smmu;
    if (readReg(&roOps, TB376FC_BT_APPS_SMMU_BASE + TB376FC_BT_SMMU_GR0_IDR0, &smmu->idr0) != TB376FC_BT_OK ||
        readReg(&roOps, TB376FC_BT_APPS_SMMU_BASE + TB376FC_BT_SMMU_GR0_IDR1, &smmu->idr1) != TB376FC_BT_OK ||
        readReg(&roOps, TB376FC_BT_APPS_SMMU_BASE + TB376FC_BT_SMMU_GR0_IDR2, &smmu->idr2) != TB376FC_BT_OK ||
        readReg(&roOps, TB376FC_BT_APPS_SMMU_BASE + TB376FC_BT_SMMU_GR0_sGFSR, &smmu->sgfsr) != TB376FC_BT_OK) {
        out->status = TB376FC_BT_ERR_MMIO;
        return out->status;
    }
    smmu->numSmr = smmu->idr0 & 0xffu;
    smmu->numCb = smmu->idr1 & 0xffu;
    smmu->pageSize = ((smmu->idr1 & (1u << 31)) != 0u) ? 65536u : 4096u;
    const uint32_t numPagePow = (smmu->idr1 >> 28) & 0x7u;
    smmu->globalPages = 1u << (numPagePow + 1u);
    smmu->faultFree = (smmu->sgfsr == 0u);

    const uint32_t maxScanSmr = (smmu->numSmr <= 128u) ? smmu->numSmr : 128u;
    for (uint32_t slot = 0u; slot < maxScanSmr; ++slot) {
        uint32_t smr = 0u;
        if (readReg(&roOps, TB376FC_BT_APPS_SMMU_BASE + TB376FC_BT_SMMU_GR0_SMR_BASE + (4ull * slot), &smr) != TB376FC_BT_OK) {
            break;
        }
        if ((smr & (1u << 31)) == 0u) {
            continue;
        }
        const uint32_t id = smr & 0x7fffu;
        const uint32_t mask = (smr >> 16) & 0x7fffu;
        if ((id & ~mask) == (TB376FC_BT_SMMU_SID_QUP2 & ~mask) && smmu->qup2SmrSlot < 0) {
            smmu->qup2SmrSlot = static_cast<int32_t>(slot);
            (void)readReg(&roOps, TB376FC_BT_APPS_SMMU_BASE + TB376FC_BT_SMMU_GR0_S2CR_BASE + (4ull * slot), &smmu->qup2S2cr);
            const uint32_t s2crType = (smmu->qup2S2cr >> 16) & 0x3u;
            if (s2crType == 0u) {
                const uint32_t bank = smmu->qup2S2cr & 0xffu;
                smmu->qup2Bank = static_cast<int32_t>(bank);
                if (bank < smmu->numCb) {
                    const uint64_t gr1Base = TB376FC_BT_APPS_SMMU_BASE + static_cast<uint64_t>(smmu->pageSize);
                    const uint64_t cbBase = TB376FC_BT_APPS_SMMU_BASE +
                                            (static_cast<uint64_t>(smmu->globalPages + bank) * smmu->pageSize);
                    if (cbBase + TB376FC_BT_SMMU_CB_FSR_OFF + 4ull <= TB376FC_BT_APPS_SMMU_BASE + TB376FC_BT_APPS_SMMU_SIZE) {
                        (void)readReg(&roOps, gr1Base + TB376FC_BT_SMMU_GR1_CBAR_BASE + (4ull * bank), &smmu->qup2Cbar);
                        (void)readReg(&roOps, cbBase + TB376FC_BT_SMMU_CB_FSR_OFF, &smmu->qup2CbFsrRaw);
                        smmu->qup2CbFsrMasked = smmu->qup2CbFsrRaw & TB376FC_BT_SMMU_CB_FSR_FAULT_MASK;
                        smmu->cbarNormalMemattrOk =
                            (smmu->qup2Cbar & TB376FC_BT_SMMU_CBAR_TYPE_MASK) == TB376FC_BT_SMMU_CBAR_TYPE_S1;
                        if (smmu->qup2CbFsrMasked != 0u) {
                            smmu->faultFree = false;
                        }
                    }
                }
            }
        }
        if ((id & ~mask) == (TB376FC_BT_SMMU_SID_GPI2 & ~mask) && smmu->gpi2SmrSlot < 0) {
            smmu->gpi2SmrSlot = static_cast<int32_t>(slot);
        }
    }

    // 4. Read TLMM UART4 + WCN GPIOs (pure reads inside [0x0f100000, 0x0f200000)).
    (void)readTlmmPin(&roOps, TB376FC_BT_GPIO_UART_CTS, &out->ctsPin);
    (void)readTlmmPin(&roOps, TB376FC_BT_GPIO_UART_RTS, &out->rtsPin);
    (void)readTlmmPin(&roOps, TB376FC_BT_GPIO_UART_TX, &out->txPin);
    (void)readTlmmPin(&roOps, TB376FC_BT_GPIO_UART_RX, &out->rxPin);
    (void)readTlmmPin(&roOps, TB376FC_BT_GPIO_SW_CTRL, &out->swCtrlPin);
    (void)readTlmmPin(&roOps, TB376FC_BT_GPIO_WLAN_EN, &out->wlanEnPin);

    // 5. Inspect SPMI v7.0.2 CORE version, pm8550vs@6 gpio4 BT_EN (PPID 0x068b) & gpio3 (PPID 0x068a).
    if (readReg(&roOps, TB376FC_BT_SPMI_CORE_BASE + TB376FC_BT_SPMI_VERSION_OFF, &out->spmi.spmiHwVersion) == TB376FC_BT_OK) {
        int32_t btApid = -1;
        if (tb376fcBtSpmiFindApid(&roOps, out->spmi.spmiHwVersion, TB376FC_BT_SPMI_PPID_BT_EN, &btApid) == TB376FC_BT_OK && btApid >= 0) {
            out->spmi.btEnApid = btApid;
            (void)tb376fcBtSpmiReadGpioState(&roOps, out->spmi.spmiHwVersion, static_cast<uint32_t>(btApid), &out->spmi);
        }
        int32_t fmdApid = -1;
        if (tb376fcBtSpmiFindApid(&roOps, out->spmi.spmiHwVersion, TB376FC_BT_SPMI_PPID_FMD_CLK_EN, &fmdApid) == TB376FC_BT_OK) {
            out->spmi.fmdClkApid = fmdApid;
        }
    }

    if (!gcc->ahbRunning) {
        out->status = TB376FC_BT_ERR_CLOCKS_OFF;
    } else if (!geni->uartProtocolOk) {
        out->status = TB376FC_BT_ERR_BAD_PROTOCOL;
    } else if (!smmu->faultFree) {
        out->status = TB376FC_BT_ERR_SMMU_FAULT;
    } else {
        out->status = TB376FC_BT_OK;
    }
    return out->status;
}

// ===========================================================================
// Active Power (RPMh BCM QUP2 + WCN VRM), GCC Clock & TLMM Setup
// ===========================================================================
extern "C" int tb376fcBtSelectRcgEntry(uint32_t baudRate, Tb376fcBtRcgEntry *outEntry) {
    if (!outEntry) {
        return TB376FC_BT_ERR_ARG;
    }
    const size_t n = sizeof(kSe6RcgTable) / sizeof(kSe6RcgTable[0]);
    for (size_t i = 0u; i < n; ++i) {
        if (kSe6RcgTable[i].baudRate == baudRate) {
            *outEntry = kSe6RcgTable[i];
            return TB376FC_BT_OK;
        }
    }
    return TB376FC_BT_ERR_BAUD_UNSUPPORTED;
}

extern "C" int tb376fcBtVotePowerRails(const Tb376fcBtMmioOps *ops, bool enable) {
    if (!ops || !ops->read32) {
        return TB376FC_BT_ERR_ARG;
    }
    if (!ops->write32) {
        return TB376FC_BT_ERR_READONLY_VIOLATION;
    }

    // Batch 1: QUP2 interconnect/core BCM active votes (QUP2=0x50048, CN0=0x50030, SN0=0x50010).
    const uint32_t bcmAddrs[3] = {
        TB376FC_BT_RPMH_BCM_QUP2,
        TB376FC_BT_RPMH_BCM_CN0,
        TB376FC_BT_RPMH_BCM_SN0
    };
    int rc = TB376FC_BT_OK;
    if (enable) {
        const uint32_t bcmDatas[3] = { TB376FC_BT_RPMH_BCM_DATA_QUP2_ACTIVE, TB376FC_BT_RPMH_BCM_DATA_CN0_ACTIVE, TB376FC_BT_RPMH_BCM_DATA_SN0_ACTIVE };
        const bool bcmWaits[3] = { true, false, true };
        rc = rpmhSendActiveCmds(ops, bcmAddrs, bcmDatas, bcmWaits, 3u);
    } else {
        const uint32_t qAddr[1] = { TB376FC_BT_RPMH_BCM_QUP2 };
        const uint32_t qData[1] = { 0u };
        const bool qWait[1] = { true };
        rc = rpmhSendActiveCmds(ops, qAddr, qData, qWait, 1u);
    }
    if (rc != TB376FC_BT_OK) {
        return rc;
    }

    // Batch 2: WCN/Orne VRM power rails (from cmd-db.txt + regulator-summary.txt).
    if (enable) {
        const uint32_t vrmVoltsAddr[6] = {
            TB376FC_BT_VRM_ADDR_LDOG3 + TB376FC_BT_VRM_REG_VOLTAGE,
            TB376FC_BT_VRM_ADDR_LDOG2 + TB376FC_BT_VRM_REG_VOLTAGE,
            TB376FC_BT_VRM_ADDR_SMPB3 + TB376FC_BT_VRM_REG_VOLTAGE,
            TB376FC_BT_VRM_ADDR_SMPB2 + TB376FC_BT_VRM_REG_VOLTAGE,
            TB376FC_BT_VRM_ADDR_SMPB1 + TB376FC_BT_VRM_REG_VOLTAGE,
            TB376FC_BT_VRM_ADDR_SMPG1 + TB376FC_BT_VRM_REG_VOLTAGE
        };
        const uint32_t vrmVoltsData[6] = {
            TB376FC_BT_VRM_MV_LDOG3,
            TB376FC_BT_VRM_MV_LDOG2,
            TB376FC_BT_VRM_MV_SMPB3,
            TB376FC_BT_VRM_MV_SMPB2,
            TB376FC_BT_VRM_MV_SMPB1,
            TB376FC_BT_VRM_MV_SMPG1
        };
        const bool vrmVoltsWait[6] = { false, false, false, false, false, true };
        rc = rpmhSendActiveCmds(ops, vrmVoltsAddr, vrmVoltsData, vrmVoltsWait, 6u);
        if (rc != TB376FC_BT_OK) {
            return rc;
        }
        const uint32_t vrmModeAddr[5] = {
            TB376FC_BT_VRM_ADDR_LDOG3 + TB376FC_BT_VRM_REG_MODE,
            TB376FC_BT_VRM_ADDR_LDOG2 + TB376FC_BT_VRM_REG_MODE,
            TB376FC_BT_VRM_ADDR_SMPB3 + TB376FC_BT_VRM_REG_MODE,
            TB376FC_BT_VRM_ADDR_SMPB2 + TB376FC_BT_VRM_REG_MODE,
            TB376FC_BT_VRM_ADDR_SMPB1 + TB376FC_BT_VRM_REG_MODE
        };
        const uint32_t vrmModeData[5] = {
            TB376FC_BT_VRM_MODE_AUTO,
            TB376FC_BT_VRM_MODE_AUTO,
            TB376FC_BT_VRM_MODE_HPM,
            TB376FC_BT_VRM_MODE_HPM,
            TB376FC_BT_VRM_MODE_HPM
        };
        const bool vrmModeWait[5] = { false, false, false, false, true };
        rc = rpmhSendActiveCmds(ops, vrmModeAddr, vrmModeData, vrmModeWait, 5u);
        if (rc != TB376FC_BT_OK) {
            return rc;
        }
    }

    // Batch 3: Enable/disable WCN VRM rails + bt_rf_clk1 (rfclka1 = 0x45000).
    const uint32_t enVal = enable ? 1u : 0u;
    const uint32_t vrmEnAddr[7] = {
        TB376FC_BT_VRM_ADDR_LDOG3 + TB376FC_BT_VRM_REG_ENABLE,
        TB376FC_BT_VRM_ADDR_LDOG2 + TB376FC_BT_VRM_REG_ENABLE,
        TB376FC_BT_VRM_ADDR_SMPB3 + TB376FC_BT_VRM_REG_ENABLE,
        TB376FC_BT_VRM_ADDR_SMPB2 + TB376FC_BT_VRM_REG_ENABLE,
        TB376FC_BT_VRM_ADDR_SMPB1 + TB376FC_BT_VRM_REG_ENABLE,
        TB376FC_BT_VRM_ADDR_SMPG1 + TB376FC_BT_VRM_REG_ENABLE,
        TB376FC_BT_VRM_ADDR_RFCLKA1 + TB376FC_BT_VRM_REG_ENABLE
    };
    const uint32_t vrmEnData[7] = { enVal, enVal, enVal, enVal, enVal, enVal, enVal };
    const bool vrmEnWait[7] = { false, false, false, false, false, false, true };
    return rpmhSendActiveCmds(ops, vrmEnAddr, vrmEnData, vrmEnWait, 7u);
}

extern "C" int tb376fcBtConfigureSe6Clock(
    const Tb376fcBtMmioOps *ops,
    uint32_t baudRate,
    uint32_t *outRateHz) {
    if (!ops || !ops->read32) {
        return TB376FC_BT_ERR_ARG;
    }
    if (!ops->write32) {
        return TB376FC_BT_ERR_READONLY_VIOLATION;
    }
    Tb376fcBtRcgEntry entry{};
    int rc = tb376fcBtSelectRcgEntry(baudRate, &entry);
    if (rc != TB376FC_BT_OK) {
        return rc;
    }

    // 1. Vote QUPv3_2 core/AHB/SE6 branch clocks via APCS_CLOCK_BRANCH_ENA_VOTE_2 (0x52010).
    uint32_t vote = 0u;
    rc = readReg(ops, TB376FC_BT_GCC_BASE + TB376FC_GCC_APCS_CLK_ENA_VOTE_2, &vote);
    if (rc != TB376FC_BT_OK) return rc;
    rc = writeReg(ops, TB376FC_BT_GCC_BASE + TB376FC_GCC_APCS_CLK_ENA_VOTE_2,
                  vote | TB376FC_GCC_QUP2_VOTE_ALL_BT);
    if (rc != TB376FC_BT_OK) return rc;

    // 2. Program QUP2 SE6 RCG2 (0x1e77c..0x1e78c) with exact gcc-tuna.ko M/N/D & cfg_sel.
    const uint32_t mVal = static_cast<uint32_t>(entry.m) & 0xffffu;
    const uint32_t nVal = (entry.n != 0u)
                              ? ((~static_cast<uint32_t>(entry.n - entry.m)) & 0xffffu)
                              : 0u;
    const uint32_t dVal = (entry.n != 0u) ? ((~static_cast<uint32_t>(entry.n)) & 0xffffu) : 0u;
    const uint32_t cfgVal = (static_cast<uint32_t>(entry.preDiv) & 0x1fu) |
                            ((static_cast<uint32_t>(entry.cfgSrcSel) & 0x7u) << TB376FC_GCC_RCG_CFG_SRC_SHIFT) |
                            ((entry.n != 0u) ? TB376FC_GCC_RCG_CFG_MODE_DUAL_EDGE : 0u);

    if (writeReg(ops, TB376FC_BT_GCC_BASE + TB376FC_GCC_QUP2_SE6_M_REG, mVal) != TB376FC_BT_OK ||
        writeReg(ops, TB376FC_BT_GCC_BASE + TB376FC_GCC_QUP2_SE6_N_REG, nVal) != TB376FC_BT_OK ||
        writeReg(ops, TB376FC_BT_GCC_BASE + TB376FC_GCC_QUP2_SE6_D_REG, dVal) != TB376FC_BT_OK ||
        writeReg(ops, TB376FC_BT_GCC_BASE + TB376FC_GCC_QUP2_SE6_CFG_RCGR, cfgVal) != TB376FC_BT_OK) {
        return TB376FC_BT_ERR_MMIO;
    }
    uint32_t cmd = 0u;
    (void)readReg(ops, TB376FC_BT_GCC_BASE + TB376FC_GCC_QUP2_SE6_CMD_RCGR, &cmd);
    rc = writeReg(ops, TB376FC_BT_GCC_BASE + TB376FC_GCC_QUP2_SE6_CMD_RCGR, cmd | TB376FC_GCC_RCG_CMD_UPDATE);
    if (rc != TB376FC_BT_OK) return rc;
    doDsb(ops);

    bool updated = false;
    for (uint32_t i = 0u; i < kDefaultPollLimit; ++i) {
        if (readReg(ops, TB376FC_BT_GCC_BASE + TB376FC_GCC_QUP2_SE6_CMD_RCGR, &cmd) == TB376FC_BT_OK &&
            (cmd & TB376FC_GCC_RCG_CMD_UPDATE) == 0u) {
            updated = true;
            break;
        }
        doUdelay(ops, 1u);
    }
    if (!updated) {
        return TB376FC_BT_ERR_TIMEOUT;
    }

    // 3. Confirm SE6 branch clock un-gated (CLK_OFF == 0).
    bool clkOn = false;
    for (uint32_t i = 0u; i < kDefaultPollLimit; ++i) {
        uint32_t cbcr = 0u;
        if (readReg(ops, TB376FC_BT_GCC_BASE + TB376FC_GCC_QUP2_SE6_CBCR, &cbcr) == TB376FC_BT_OK &&
            (cbcr & TB376FC_GCC_CBCR_CLK_OFF) == 0u) {
            clkOn = true;
            break;
        }
        doUdelay(ops, 1u);
    }
    if (!clkOn) {
        return TB376FC_BT_ERR_CLOCKS_OFF;
    }
    if (outRateHz) {
        *outRateHz = entry.rateHz;
    }
    return TB376FC_BT_OK;
}

extern "C" int tb376fcBtConfigureTlmmPins(const Tb376fcBtMmioOps *ops, bool active4Wire) {
    if (!ops || !ops->write32) {
        return TB376FC_BT_ERR_READONLY_VIOLATION;
    }
    // Exact running.dts pinctrl for qupv3_se14_4uart (drive=2mA -> drv_bits=0):
    //   GPIO40 CTS: func1 (active) / func0 (sleep), no pull
    //   GPIO41 RTS: func1 / func0, pull down
    //   GPIO42 TX : func1 / func0, pull up
    //   GPIO43 RX : func1 / func0, no pull (active) / pull down (shutdown)
    const uint32_t fn = active4Wire ? TB376FC_BT_TLMM_FUNC_QUP2_SE6 : TB376FC_BT_TLMM_FUNC_GPIO;
    const uint32_t pins[4] = {
        TB376FC_BT_GPIO_UART_CTS,
        TB376FC_BT_GPIO_UART_RTS,
        TB376FC_BT_GPIO_UART_TX,
        TB376FC_BT_GPIO_UART_RX
    };
    const uint32_t pulls[4] = {
        TB376FC_BT_TLMM_PULL_NONE,
        TB376FC_BT_TLMM_PULL_DOWN,
        TB376FC_BT_TLMM_PULL_UP,
        active4Wire ? TB376FC_BT_TLMM_PULL_NONE : TB376FC_BT_TLMM_PULL_DOWN
    };
    for (uint32_t i = 0u; i < 4u; ++i) {
        const uint64_t pa = TB376FC_BT_TLMM_GPIO_BASE +
                            (static_cast<uint64_t>(pins[i]) * TB376FC_BT_TLMM_GPIO_STRIDE) +
                            TB376FC_BT_TLMM_REG_CFG;
        const uint32_t cfg = (pulls[i] & 0x3u) | ((fn & 0xfu) << 2);  // drv=0 (2mA), oe=0
        const int rc = writeReg(ops, pa, cfg);
        if (rc != TB376FC_BT_OK) {
            return rc;
        }
    }
    return TB376FC_BT_OK;
}

// ===========================================================================
// GENI HSUART 4-Wire FIFO / RTS-CTS Operations (QUP2 SE6 @ 0x00898000)
// ===========================================================================
extern "C" int tb376fcBtUartSetManualRfr(Tb376fcBtController *ctrl, bool assertStop) {
    if (!ctrl || !ctrl->ops.write32) {
        return ctrl ? TB376FC_BT_ERR_READONLY_VIOLATION : TB376FC_BT_ERR_ARG;
    }
    const uint32_t val = assertStop ? (TB376FC_UART_RFR_HIGH | TB376FC_UART_RFR_READY) : 0u;
    const int rc = writeSe(&ctrl->ops, TB376FC_SE_UART_MANUAL_RFR, val);
    doDsb(&ctrl->ops);
    return rc;
}

extern "C" int tb376fcBtUartCancelRxTx(Tb376fcBtController *ctrl) {
    if (!ctrl || !ctrl->ops.read32 || !ctrl->ops.write32) {
        return ctrl ? TB376FC_BT_ERR_READONLY_VIOLATION : TB376FC_BT_ERR_ARG;
    }
    const uint32_t limit = ctrl->cfg.pollLimit ? ctrl->cfg.pollLimit : kDefaultPollLimit;
    uint32_t st = 0u;
    (void)readSe(&ctrl->ops, TB376FC_SE_GENI_STATUS, &st);

    if ((st & TB376FC_GENI_STATUS_M_ACTIVE) != 0u) {
        (void)writeSe(&ctrl->ops, TB376FC_SE_GENI_M_CMD_CTRL_REG, TB376FC_GENI_CMD_CANCEL);
        bool done = false;
        for (uint32_t i = 0u; i < limit; ++i) {
            uint32_t mirq = 0u;
            if (readSe(&ctrl->ops, TB376FC_SE_GENI_M_IRQ_STATUS, &mirq) == TB376FC_BT_OK &&
                (mirq & TB376FC_GENI_M_CMD_CANCEL_DONE) != 0u) {
                (void)writeSe(&ctrl->ops, TB376FC_SE_GENI_M_IRQ_CLEAR, TB376FC_GENI_M_CMD_CANCEL_DONE);
                done = true;
                break;
            }
            doUdelay(&ctrl->ops, 1u);
        }
        if (!done) {
            const uint32_t abortLimit = (limit < 1000u) ? limit : 1000u;
            (void)writeSe(&ctrl->ops, TB376FC_SE_GENI_M_CMD_CTRL_REG, TB376FC_GENI_CMD_ABORT);
            for (uint32_t i = 0u; i < abortLimit; ++i) {
                uint32_t mirq = 0u;
                if (readSe(&ctrl->ops, TB376FC_SE_GENI_M_IRQ_STATUS, &mirq) == TB376FC_BT_OK &&
                    (mirq & TB376FC_GENI_M_CMD_ABORT_DONE) != 0u) {
                    break;
                }
                doUdelay(&ctrl->ops, 1u);
            }
            (void)writeSe(&ctrl->ops, TB376FC_SE_GENI_M_IRQ_CLEAR, TB376FC_GENI_M_CMD_ABORT_DONE);
        }
    }

    if ((st & TB376FC_GENI_STATUS_S_ACTIVE) != 0u) {
        (void)writeSe(&ctrl->ops, TB376FC_SE_GENI_S_CMD_CTRL_REG, TB376FC_GENI_CMD_CANCEL);
        bool done = false;
        for (uint32_t i = 0u; i < limit; ++i) {
            uint32_t sirq = 0u;
            if (readSe(&ctrl->ops, TB376FC_SE_GENI_S_IRQ_STATUS, &sirq) == TB376FC_BT_OK &&
                (sirq & TB376FC_GENI_S_CMD_CANCEL_DONE) != 0u) {
                (void)writeSe(&ctrl->ops, TB376FC_SE_GENI_S_IRQ_CLEAR, TB376FC_GENI_S_CMD_CANCEL_DONE);
                done = true;
                break;
            }
            doUdelay(&ctrl->ops, 1u);
        }
        if (!done) {
            const uint32_t abortLimit = (limit < 1000u) ? limit : 1000u;
            (void)writeSe(&ctrl->ops, TB376FC_SE_GENI_S_CMD_CTRL_REG, TB376FC_GENI_CMD_ABORT);
            for (uint32_t i = 0u; i < abortLimit; ++i) {
                uint32_t sirq = 0u;
                if (readSe(&ctrl->ops, TB376FC_SE_GENI_S_IRQ_STATUS, &sirq) == TB376FC_BT_OK &&
                    (sirq & TB376FC_GENI_S_CMD_ABORT_DONE) != 0u) {
                    break;
                }
                doUdelay(&ctrl->ops, 1u);
            }
            (void)writeSe(&ctrl->ops, TB376FC_SE_GENI_S_IRQ_CLEAR, TB376FC_GENI_S_CMD_ABORT_DONE);
        }
    }
    ctrl->rxSpillHead = 0u;
    ctrl->rxSpillTail = 0u;
    return TB376FC_BT_OK;
}

extern "C" int tb376fcBtUartCancelTxOnly(Tb376fcBtController *ctrl) {
    if (!ctrl || !ctrl->ops.read32 || !ctrl->ops.write32) {
        return ctrl ? TB376FC_BT_ERR_READONLY_VIOLATION : TB376FC_BT_ERR_ARG;
    }
    const uint32_t limit = ctrl->cfg.pollLimit ? ctrl->cfg.pollLimit : kDefaultPollLimit;
    uint32_t st = 0u;
    (void)readSe(&ctrl->ops, TB376FC_SE_GENI_STATUS, &st);

    if ((st & TB376FC_GENI_STATUS_M_ACTIVE) != 0u) {
        (void)writeSe(&ctrl->ops, TB376FC_SE_GENI_M_CMD_CTRL_REG, TB376FC_GENI_CMD_CANCEL);
        bool done = false;
        for (uint32_t i = 0u; i < limit; ++i) {
            uint32_t mirq = 0u;
            if (readSe(&ctrl->ops, TB376FC_SE_GENI_M_IRQ_STATUS, &mirq) == TB376FC_BT_OK &&
                (mirq & TB376FC_GENI_M_CMD_CANCEL_DONE) != 0u) {
                (void)writeSe(&ctrl->ops, TB376FC_SE_GENI_M_IRQ_CLEAR, TB376FC_GENI_M_CMD_CANCEL_DONE);
                done = true;
                break;
            }
            doUdelay(&ctrl->ops, 1u);
        }
        if (!done) {
            (void)writeSe(&ctrl->ops, TB376FC_SE_GENI_M_CMD_CTRL_REG, TB376FC_GENI_CMD_ABORT);
            for (uint32_t i = 0u; i < 1000u; ++i) {
                uint32_t mirq = 0u;
                if (readSe(&ctrl->ops, TB376FC_SE_GENI_M_IRQ_STATUS, &mirq) == TB376FC_BT_OK &&
                    (mirq & TB376FC_GENI_M_CMD_ABORT_DONE) != 0u) {
                    break;
                }
                doUdelay(&ctrl->ops, 1u);
            }
            (void)writeSe(&ctrl->ops, TB376FC_SE_GENI_M_IRQ_CLEAR, TB376FC_GENI_M_CMD_ABORT_DONE);
        }
    }
    /* Deliberately NEVER cancel S_CMD_START_READ (RX) or reset rxSpill! */
    return TB376FC_BT_OK;
}

extern "C" int tb376fcBtUartEnsureRxActive(Tb376fcBtController *ctrl) {
    if (!ctrl || !ctrl->ops.read32 || !ctrl->ops.write32) {
        return ctrl ? TB376FC_BT_ERR_READONLY_VIOLATION : TB376FC_BT_ERR_ARG;
    }
    if (!ctrl->uartInitialized) {
        return TB376FC_BT_ERR_STATE;
    }
    uint32_t st = 0u;
    if (readSe(&ctrl->ops, TB376FC_SE_GENI_STATUS, &st) != TB376FC_BT_OK) {
        return TB376FC_BT_ERR_MMIO;
    }
    if ((st & TB376FC_GENI_STATUS_S_ACTIVE) != 0u) {
        return 0;
    }
    if (writeSe(&ctrl->ops, TB376FC_SE_GENI_S_CMD0, TB376FC_UART_S_CMD_START_READ) != TB376FC_BT_OK) {
        return TB376FC_BT_ERR_MMIO;
    }
    doDsb(&ctrl->ops);
    return 1;
}

extern "C" int tb376fcBtUartSetBaud(Tb376fcBtController *ctrl, uint32_t baudRate) {
    if (!ctrl || !ctrl->ops.read32 || !ctrl->ops.write32) {
        return ctrl ? TB376FC_BT_ERR_READONLY_VIOLATION : TB376FC_BT_ERR_ARG;
    }
    Tb376fcBtRcgEntry rcg{};
    int rc = tb376fcBtSelectRcgEntry(baudRate, &rcg);
    if (rc != TB376FC_BT_OK) {
        return rc;
    }
    // Hold RFR (RTS) de-asserted/stop during clock reconfiguration to prevent peer frame corruption.
    (void)tb376fcBtUartSetManualRfr(ctrl, true);

    uint32_t actualRateHz = 0u;
    rc = tb376fcBtConfigureSe6Clock(&ctrl->ops, baudRate, &actualRateHz);
    if (rc != TB376FC_BT_OK) {
        (void)tb376fcBtUartSetManualRfr(ctrl, false);
        return rc;
    }

    const uint32_t clkCfg = ((rcg.serClkDiv & TB376FC_GENI_CLK_DIV_MASK) << TB376FC_GENI_CLK_DIV_SHIFT) |
                            TB376FC_GENI_SER_CLK_EN;
    if (writeSe(&ctrl->ops, TB376FC_SE_GENI_CLK_SEL, 0u) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_GENI_SER_M_CLK_CFG, clkCfg) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_GENI_SER_S_CLK_CFG, clkCfg) != TB376FC_BT_OK) {
        (void)tb376fcBtUartSetManualRfr(ctrl, false);
        return TB376FC_BT_ERR_MMIO;
    }
    doDsb(&ctrl->ops);
    ctrl->currentBaud = baudRate;
    ctrl->currentSeClkHz = actualRateHz;

    (void)tb376fcBtUartSetManualRfr(ctrl, false);
    return TB376FC_BT_OK;
}

extern "C" int tb376fcBtUartInit(Tb376fcBtController *ctrl) {
    if (!ctrl || !ctrl->ops.read32 || !ctrl->ops.write32) {
        return ctrl ? TB376FC_BT_ERR_READONLY_VIOLATION : TB376FC_BT_ERR_ARG;
    }
    uint32_t fwRev = 0u;
    uint32_t hwVer = 0u;
    uint32_t hwP0 = 0u;
    uint32_t hwP1 = 0u;
    if (readReg(&ctrl->ops, TB376FC_BT_QUP2_WRAPPER_BASE + TB376FC_BT_QUPV3_HW_VER_REG, &hwVer) != TB376FC_BT_OK ||
        readSe(&ctrl->ops, TB376FC_GENI_FW_REVISION_RO, &fwRev) != TB376FC_BT_OK ||
        readSe(&ctrl->ops, TB376FC_SE_HW_PARAM_0, &hwP0) != TB376FC_BT_OK ||
        readSe(&ctrl->ops, TB376FC_SE_HW_PARAM_1, &hwP1) != TB376FC_BT_OK) {
        return TB376FC_BT_ERR_MMIO;
    }
    const uint32_t proto = (fwRev >> TB376FC_GENI_FW_PROTO_SHIFT) & TB376FC_GENI_FW_PROTO_MASK;
    if (proto != TB376FC_GENI_PROTO_UART) {
        return TB376FC_BT_ERR_BAD_PROTOCOL;
    }
    const uint32_t major = hwVer >> 28;
    const uint32_t minor = (hwVer >> 16) & 0xfffu;
    const uint32_t mask = ((major == 3u && minor >= 10u) || major > 3u) ? 0xffu : 0x3fu;
    ctrl->txFifoDepth = (hwP0 >> 16) & mask;
    ctrl->rxFifoDepth = (hwP1 >> 16) & mask;
    if (ctrl->txFifoDepth < 4u) {
        ctrl->txFifoDepth = 16u;
    }
    if (ctrl->rxFifoDepth < 4u) {
        ctrl->rxFifoDepth = 16u;
    }

    (void)tb376fcBtUartCancelRxTx(ctrl);

    // Clear all interrupts & disable GSI/DMA -> deterministic FIFO mode.
    if (writeSe(&ctrl->ops, TB376FC_SE_GSI_EVENT_EN, 0u) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_GENI_M_IRQ_CLEAR, 0xffffffffu) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_GENI_S_IRQ_CLEAR, 0xffffffffu) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_DMA_TX_IRQ_CLR, 0xffffffffu) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_DMA_RX_IRQ_CLR, 0xffffffffu) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_GENI_DMA_MODE_EN, 0u) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_GENI_CGC_CTRL, TB376FC_GENI_DEFAULT_CGC_EN) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_DMA_GENERAL_CFG, TB376FC_GENI_DMA_CGC_DEFAULT) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_GENI_OUTPUT_CTRL, TB376FC_GENI_DEFAULT_IO_OUTPUT_CTRL) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_GENI_FORCE_DEFAULT_REG, TB376FC_GENI_FORCE_DEFAULT) != TB376FC_BT_OK) {
        return TB376FC_BT_ERR_MMIO;
    }

    // 4-wire HSUART 8N1, hardware CTS/RTS flow control, 4 bytes per FIFO word packing.
    const uint32_t txTransCfg = ctrl->cfg.enableFlowControl ? 0u : TB376FC_UART_TX_CTS_DISABLE;
    if (writeSe(&ctrl->ops, TB376FC_SE_UART_LOOPBACK_CFG, 0u) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_GENI_TX_PACKING_CFG0, TB376FC_GENI_UART_PACK_4X8_CFG0) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_GENI_TX_PACKING_CFG1, TB376FC_GENI_UART_PACK_4X8_CFG1) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_GENI_RX_PACKING_CFG0, TB376FC_GENI_UART_PACK_4X8_CFG0) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_GENI_RX_PACKING_CFG1, TB376FC_GENI_UART_PACK_4X8_CFG1) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_GENI_BYTE_GRAN, 0u) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_UART_TX_TRANS_CFG, txTransCfg) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_UART_RX_TRANS_CFG, 0u) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_UART_TX_WORD_LEN, TB376FC_UART_WORD_LEN_8) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_UART_RX_WORD_LEN, TB376FC_UART_WORD_LEN_8) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_UART_TX_STOP_BIT_LEN, TB376FC_UART_TX_STOP_BIT_1) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_UART_TX_PARITY_CFG, 0u) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_UART_RX_PARITY_CFG, 0u) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_UART_RX_STALE_CNT, TB376FC_GENI_UART_STALE_TIMEOUT * TB376FC_GENI_UART_OVERSAMPLING) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_GENI_TX_WATERMARK_REG, 1u) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_GENI_RX_WATERMARK_REG, ctrl->rxFifoDepth - 3u) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_GENI_RX_RFR_WATERMARK_REG, ctrl->rxFifoDepth - 2u) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_GENI_M_IRQ_EN, TB376FC_GENI_M_CMD_DONE | TB376FC_GENI_M_TX_FIFO_WM) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_GENI_S_IRQ_EN, TB376FC_GENI_S_RX_FIFO_WM | TB376FC_GENI_S_RX_FIFO_LAST) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_IRQ_EN, 0u) != TB376FC_BT_OK) {
        return TB376FC_BT_ERR_MMIO;
    }

    const uint32_t initBaud = ctrl->cfg.initialBaud ? ctrl->cfg.initialBaud : TB376FC_BT_BAUD_INIT;
    const int baudRc = tb376fcBtUartSetBaud(ctrl, initBaud);
    if (baudRc != TB376FC_BT_OK) {
        return baudRc;
    }

    // Arm continuous UART RX secondary command.
    if (writeSe(&ctrl->ops, TB376FC_SE_GENI_S_CMD0, TB376FC_UART_S_CMD_START_READ) != TB376FC_BT_OK) {
        return TB376FC_BT_ERR_MMIO;
    }
    doDsb(&ctrl->ops);
    ctrl->uartInitialized = true;
    return TB376FC_BT_OK;
}

extern "C" int tb376fcBtUartTx(Tb376fcBtController *ctrl, const uint8_t *data, size_t len) {
    if (!ctrl || !data || len == 0u || len > 0xffffffu) {
        return TB376FC_BT_ERR_ARG;
    }
    if (!ctrl->ops.read32 || !ctrl->ops.write32) {
        return TB376FC_BT_ERR_READONLY_VIOLATION;
    }
    if (!ctrl->uartInitialized) {
        return TB376FC_BT_ERR_STATE;
    }
    const uint32_t limit = ctrl->cfg.pollLimit ? ctrl->cfg.pollLimit : kDefaultPollLimit;

    // Wait for any previous M_CMD to finish.
    bool idle = false;
    for (uint32_t i = 0u; i < limit; ++i) {
        uint32_t st = 0u;
        if (readSe(&ctrl->ops, TB376FC_SE_GENI_STATUS, &st) == TB376FC_BT_OK &&
            (st & TB376FC_GENI_STATUS_M_ACTIVE) == 0u) {
            idle = true;
            break;
        }
        doUdelay(&ctrl->ops, 1u);
    }
    if (!idle) {
        return TB376FC_BT_ERR_TIMEOUT;
    }

    if (writeSe(&ctrl->ops, TB376FC_SE_GENI_M_IRQ_CLEAR, TB376FC_GENI_M_CMD_DONE | TB376FC_GENI_M_TX_FIFO_WM) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_UART_TX_TRANS_LEN, static_cast<uint32_t>(len)) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_GENI_M_CMD0, TB376FC_UART_M_CMD_START_TX) != TB376FC_BT_OK) {
        return TB376FC_BT_ERR_MMIO;
    }

    size_t sent = 0u;
    uint32_t spins = 0u;
    while (sent < len) {
        uint32_t txFs = 0u;
        if (readSe(&ctrl->ops, TB376FC_SE_GENI_TX_FIFO_STATUS, &txFs) != TB376FC_BT_OK) {
            return TB376FC_BT_ERR_MMIO;
        }
        const uint32_t usedWords = txFs & 0xfffffffu;
        if (usedWords < ctrl->txFifoDepth) {
            const uint32_t freeWords = ctrl->txFifoDepth - usedWords;
            for (uint32_t w = 0u; w < freeWords && sent < len; ++w) {
                uint32_t word = 0u;
                const size_t chunk = (len - sent < 4u) ? (len - sent) : 4u;
                for (size_t b = 0u; b < chunk; ++b) {
                    word |= static_cast<uint32_t>(data[sent + b]) << (8u * b);
                }
                if (writeSe(&ctrl->ops, TB376FC_SE_GENI_TX_FIFOn, word) != TB376FC_BT_OK) {
                    return TB376FC_BT_ERR_MMIO;
                }
                sent += chunk;
            }
            spins = 0u;
        } else {
            if (++spins >= limit) {
                (void)tb376fcBtUartCancelTxOnly(ctrl);
                return TB376FC_BT_ERR_TIMEOUT;
            }
            doUdelay(&ctrl->ops, 1u);
        }
    }

    for (uint32_t i = 0u; i < limit; ++i) {
        uint32_t mirq = 0u;
        if (readSe(&ctrl->ops, TB376FC_SE_GENI_M_IRQ_STATUS, &mirq) == TB376FC_BT_OK &&
            (mirq & TB376FC_GENI_M_CMD_DONE) != 0u) {
            (void)writeSe(&ctrl->ops, TB376FC_SE_GENI_M_IRQ_CLEAR, TB376FC_GENI_M_CMD_DONE);
            ctrl->txBytesTotal += static_cast<uint32_t>(len);
            return TB376FC_BT_OK;
        }
        doUdelay(&ctrl->ops, 1u);
    }
    (void)tb376fcBtUartCancelTxOnly(ctrl);
    return TB376FC_BT_ERR_TIMEOUT;
}

/* Non-spinning asynchronous GENI HSUART TX ():
 * Pushes up to txFifoDepth (64 B) immediately without busy-waiting on M_CMD_DONE.
 * Caller interleaves RX FIFO draining and microsecond sleeps while HW clocks out bytes. */
static int uartTxPushAvailableWords(
    Tb376fcBtController *ctrl,
    Tb376fcBtUartTxAsync *tx,
    bool *outProgressed) {
    if (outProgressed) *outProgressed = false;
    if (tx->sent >= tx->len) return TB376FC_BT_OK;

    uint32_t txFs = 0u;
    if (readSe(&ctrl->ops, TB376FC_SE_GENI_TX_FIFO_STATUS, &txFs) != TB376FC_BT_OK) {
        return TB376FC_BT_ERR_MMIO;
    }
    const uint32_t usedWords = txFs & 0xfffffffu;
    if (usedWords >= ctrl->txFifoDepth) {
        return TB376FC_BT_OK;
    }
    const uint32_t freeWords = ctrl->txFifoDepth - usedWords;
    for (uint32_t w = 0u; w < freeWords && tx->sent < tx->len; ++w) {
        uint32_t word = 0u;
        const size_t rem = tx->len - tx->sent;
        const size_t chunk = (rem < 4u) ? rem : 4u;
        for (size_t b = 0u; b < chunk; ++b) {
            word |= static_cast<uint32_t>(tx->data[tx->sent + b]) << (8u * b);
        }
        if (writeSe(&ctrl->ops, TB376FC_SE_GENI_TX_FIFOn, word) != TB376FC_BT_OK) {
            return TB376FC_BT_ERR_MMIO;
        }
        tx->sent += chunk;
        if (outProgressed) *outProgressed = true;
    }
    return TB376FC_BT_OK;
}

extern "C" int tb376fcBtUartTxAsyncStart(
    Tb376fcBtController *ctrl,
    Tb376fcBtUartTxAsync *tx,
    const uint8_t *data,
    size_t len,
    bool *outDone) {
    if (outDone) *outDone = false;
    if (!ctrl || !tx || !data || len == 0u || len > 0xffffffu) {
        return TB376FC_BT_ERR_ARG;
    }
    if (!ctrl->ops.read32 || !ctrl->ops.write32) {
        return TB376FC_BT_ERR_READONLY_VIOLATION;
    }
    if (!ctrl->uartInitialized) {
        return TB376FC_BT_ERR_STATE;
    }

    if (!tx->active) {
        tx->sent = 0u;
    }

    uint32_t st = 0u;
    if (readSe(&ctrl->ops, TB376FC_SE_GENI_STATUS, &st) != TB376FC_BT_OK) {
        return TB376FC_BT_ERR_MMIO;
    }
    if ((st & TB376FC_GENI_STATUS_M_ACTIVE) != 0u) {
        return TB376FC_BT_ERR_BUSY;
    }

    if (writeSe(&ctrl->ops, TB376FC_SE_GENI_M_IRQ_CLEAR, TB376FC_GENI_M_CMD_DONE | TB376FC_GENI_M_TX_FIFO_WM) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_UART_TX_TRANS_LEN, static_cast<uint32_t>(len)) != TB376FC_BT_OK ||
        writeSe(&ctrl->ops, TB376FC_SE_GENI_M_CMD0, TB376FC_UART_M_CMD_START_TX) != TB376FC_BT_OK) {
        return TB376FC_BT_ERR_MMIO;
    }

    tx->data   = data;
    tx->len    = len;
    tx->sent   = 0u;
    tx->active = 1u;

    bool pushed = false;
    const int prc = uartTxPushAvailableWords(ctrl, tx, &pushed);
    if (prc != TB376FC_BT_OK) {
        tx->active = 0u;
        return prc;
    }
    if (tx->sent >= tx->len) {
        uint32_t mirq = 0u;
        if (readSe(&ctrl->ops, TB376FC_SE_GENI_M_IRQ_STATUS, &mirq) == TB376FC_BT_OK &&
            (mirq & TB376FC_GENI_M_CMD_DONE) != 0u) {
            (void)writeSe(&ctrl->ops, TB376FC_SE_GENI_M_IRQ_CLEAR, TB376FC_GENI_M_CMD_DONE);
            ctrl->txBytesTotal += static_cast<uint32_t>(tx->len);
            tx->active = 0u;
            if (outDone) *outDone = true;
        }
    }
    return TB376FC_BT_OK;
}

extern "C" int tb376fcBtUartTxAsyncStep(
    Tb376fcBtController *ctrl,
    Tb376fcBtUartTxAsync *tx,
    bool *outDone,
    bool *outProgressed) {
    if (outDone) *outDone = false;
    if (outProgressed) *outProgressed = false;
    if (!ctrl || !tx) return TB376FC_BT_ERR_ARG;
    if (!tx->active) {
        if (outDone) *outDone = true;
        return TB376FC_BT_OK;
    }
    if (!ctrl->ops.read32 || !ctrl->ops.write32) {
        return TB376FC_BT_ERR_READONLY_VIOLATION;
    }

    bool progressed = false;
    if (tx->sent < tx->len) {
        const int prc = uartTxPushAvailableWords(ctrl, tx, &progressed);
        if (prc != TB376FC_BT_OK) return prc;
    }
    if (tx->sent >= tx->len) {
        uint32_t mirq = 0u;
        uint32_t st = 0u;
        const bool gotIrq = (readSe(&ctrl->ops, TB376FC_SE_GENI_M_IRQ_STATUS, &mirq) == TB376FC_BT_OK);
        const bool gotSt  = (readSe(&ctrl->ops, TB376FC_SE_GENI_STATUS, &st) == TB376FC_BT_OK);
        if ((gotIrq && (mirq & TB376FC_GENI_M_CMD_DONE) != 0u) ||
            (gotSt && (st & TB376FC_GENI_STATUS_M_ACTIVE) == 0u)) {
            (void)writeSe(&ctrl->ops, TB376FC_SE_GENI_M_IRQ_CLEAR, TB376FC_GENI_M_CMD_DONE);
            ctrl->txBytesTotal += static_cast<uint32_t>(tx->len);
            tx->active = 0u;
            progressed = true;
            if (outDone) *outDone = true;
        }
    }
    if (outProgressed) *outProgressed = progressed;
    return TB376FC_BT_OK;
}

extern "C" int tb376fcBtUartRx(
    Tb376fcBtController *ctrl,
    uint8_t *buf,
    size_t cap,
    size_t *outLen,
    uint32_t maxPolls) {
    if (!ctrl || !buf || cap == 0u || !outLen || !ctrl->ops.read32) {
        return TB376FC_BT_ERR_ARG;
    }
    *outLen = 0u;
    if (!ctrl->uartInitialized) {
        return TB376FC_BT_ERR_STATE;
    }
    const uint32_t polls = maxPolls ? maxPolls : 1u;
    size_t got = 0u;
    // Drain any residual bytes popped from a previous 32-bit GENI RX_FIFO word first.
    while (ctrl->rxSpillHead < ctrl->rxSpillTail && got < cap) {
        buf[got++] = ctrl->rxSpill[ctrl->rxSpillHead++];
    }
    if (ctrl->rxSpillHead >= ctrl->rxSpillTail) {
        ctrl->rxSpillHead = 0u;
        ctrl->rxSpillTail = 0u;
    }
    for (uint32_t p = 0u; p < polls && got < cap; ++p) {
        uint32_t rxFs = 0u;
        if (readSe(&ctrl->ops, TB376FC_SE_GENI_RX_FIFO_STATUS, &rxFs) != TB376FC_BT_OK) {
            return TB376FC_BT_ERR_MMIO;
        }
        const uint32_t wc = rxFs & TB376FC_GENI_RX_FIFO_WC_MASK;
        const bool hasLast = (rxFs & TB376FC_GENI_RX_LAST_BIT) != 0u;
        const uint32_t lastValid = (rxFs >> TB376FC_GENI_RX_LAST_VALID_SHIFT) & TB376FC_GENI_RX_LAST_VALID_MASK;
        size_t availBytes = static_cast<size_t>(wc) * 4u;
        if (hasLast && lastValid != 0u && lastValid < 4u && availBytes >= 4u) {
            availBytes -= (4u - lastValid);
        }
        if (availBytes == 0u) {
            if (got > 0u) {
                break;
            }
            if (p + 1u < polls) {
                doUdelay(&ctrl->ops, 1u);
            }
            continue;
        }
        size_t remAvail = availBytes;
        while (remAvail > 0u && got < cap) {
            uint32_t word = 0u;
            if (readSe(&ctrl->ops, TB376FC_SE_GENI_RX_FIFOn, &word) != TB376FC_BT_OK) {
                return TB376FC_BT_ERR_MMIO;
            }
            const size_t validInWord = (remAvail < 4u) ? remAvail : 4u;
            for (size_t b = 0u; b < validInWord; ++b) {
                const uint8_t byteVal = static_cast<uint8_t>((word >> (8u * b)) & 0xffu);
                if (got < cap) {
                    buf[got++] = byteVal;
                } else if (ctrl->rxSpillTail < 4u) {
                    ctrl->rxSpill[ctrl->rxSpillTail++] = byteVal;
                }
            }
            remAvail -= validInWord;
        }
        if (ctrl->ops.write32) {
            uint32_t clearMask = TB376FC_GENI_S_RX_FIFO_WM;
            if (hasLast && remAvail == 0u) {
                clearMask |= TB376FC_GENI_S_RX_FIFO_LAST;
            }
            (void)writeSe(&ctrl->ops, TB376FC_SE_GENI_S_IRQ_CLEAR, clearMask);
        }
    }
    ctrl->rxBytesTotal += static_cast<uint32_t>(got);
    *outLen = got;
    return TB376FC_BT_OK;
}

// ===========================================================================
// Qualcomm Orne Firmware Parsers (.ver, .tlv, .mbn, ornnv10.bin)
// ===========================================================================
extern "C" int tb376fcBtParseVerFile(const uint8_t *data, size_t len, Tb376fcBtVerInfo *out) {
    if (!data || len == 0u || !out) {
        return TB376FC_BT_ERR_ARG;
    }
    zeroBytes(out, sizeof(*out));
    size_t trimLen = len;
    while (trimLen > 0u &&
           (data[trimLen - 1u] == 0u || data[trimLen - 1u] == '\n' ||
            data[trimLen - 1u] == '\r' || data[trimLen - 1u] == ' ')) {
        --trimLen;
    }
    if (trimLen == 0u || trimLen >= sizeof(out->version)) {
        return TB376FC_BT_ERR_FW_FORMAT;
    }
    for (size_t i = 0u; i < trimLen; ++i) {
        if (data[i] < 0x20u || data[i] >= 0x7fu) {
            return TB376FC_BT_ERR_FW_FORMAT;
        }
        out->version[i] = static_cast<char>(data[i]);
    }
    out->version[trimLen] = '\0';
    out->length = static_cast<uint32_t>(trimLen);
    // Match "BTFW.ORNE." prefix
    static const char kOrnePrefix[] = "BTFW.ORNE.";
    out->isOrne = (trimLen >= 10u) && (memcmp(out->version, kOrnePrefix, 10u) == 0);
    return TB376FC_BT_OK;
}

extern "C" int tb376fcBtParseOrneTlv(const uint8_t *data, size_t len, Tb376fcBtTlvPatchInfo *out) {
    if (!data || !out) {
        return TB376FC_BT_ERR_ARG;
    }
    zeroBytes(out, sizeof(*out));
    if (len < 4u + TB376FC_BT_ORNE_PATCH_HDR_LEN + TB376FC_BT_ORNE_SHA256_LEN) {
        return TB376FC_BT_ERR_FW_TRUNCATED;
    }
    const uint8_t tlvType = data[0];
    const uint32_t tlvLen = readLe24(data + 1u);
    if (tlvType != TB376FC_BT_TLV_TYPE_PATCH) {
        return TB376FC_BT_ERR_FW_FORMAT;
    }
    if (static_cast<size_t>(tlvLen) + 4u != len) {
        return TB376FC_BT_ERR_FW_TRUNCATED;
    }

    const uint8_t *hdr = data + 4u;
    out->tlvType = tlvType;
    out->tlvLen = tlvLen;
    out->totalSize = readLe32(hdr + 0u);
    out->dataLength = readLe32(hdr + 4u);
    out->formatVersion = hdr[8];
    out->signature = hdr[9];
    out->downloadMode = hdr[10];
    out->reserved1 = hdr[11];
    out->productId = readLe16(hdr + 12u);
    out->romBuild = readLe16(hdr + 14u);
    out->patchVersion = readLe16(hdr + 16u);
    out->entryAddr = readLe32(hdr + 32u);

    if (out->totalSize < TB376FC_BT_ORNE_PATCH_HDR_LEN + 4u ||
        out->totalSize + TB376FC_BT_ORNE_SHA256_LEN != tlvLen ||
        out->dataLength + TB376FC_BT_ORNE_PATCH_HDR_LEN != out->totalSize ||
        out->dataLength < 4u) {
        return TB376FC_BT_ERR_FW_FORMAT;
    }

    out->payloadOffset = 4u + TB376FC_BT_ORNE_PATCH_HDR_LEN;
    out->payloadBytes = out->dataLength - 4u;
    out->footerWord = readLe32(data + out->payloadOffset + out->payloadBytes);

    // Cryptographically verify embedded trailing 32-byte SHA-256 over tlv[4 .. 4 + totalSize).
    copyBytes(out->expectedSha256, data + 4u + out->totalSize, 32u);
    tb376fcBtSha256(data + 4u, out->totalSize, out->computedSha256);
    out->sha256Valid = bytesEqual(out->expectedSha256, out->computedSha256, 32u);
    out->hciChunkCount = static_cast<uint32_t>((len + TB376FC_BT_TLV_SEG_MAX - 1u) / TB376FC_BT_TLV_SEG_MAX);
    if (!out->sha256Valid) {
        return TB376FC_BT_ERR_FW_SHA256;
    }
    return TB376FC_BT_OK;
}

extern "C" int tb376fcBtParseOrneMbn(const uint8_t *data, size_t len, Tb376fcBtMbnInfo *out) {
    if (!data || !out) {
        return TB376FC_BT_ERR_ARG;
    }
    zeroBytes(out, sizeof(*out));
    if (len < 52u) {
        return TB376FC_BT_ERR_FW_TRUNCATED;
    }
    // Validate ELF32 little-endian header (EM_RISCV = 0x00F3)
    if (data[0] != 0x7fu || data[1] != 'E' || data[2] != 'L' || data[3] != 'F' ||
        data[4] != TB376FC_BT_ELF_CLASS_32 || data[5] != TB376FC_BT_ELF_DATA_LSB) {
        return TB376FC_BT_ERR_FW_FORMAT;
    }
    out->elfMachine = readLe16(data + 18u);
    out->elfEntry = readLe32(data + 24u);
    const uint32_t phoff = readLe32(data + 28u);
    const uint16_t phentsize = readLe16(data + 42u);
    const uint16_t phnum = readLe16(data + 44u);
    if (out->elfMachine != TB376FC_BT_ELF_MACHINE_RISCV || phentsize != 32u || phnum < 3u || phnum > 4u) {
        return TB376FC_BT_ERR_FW_FORMAT;
    }
    if (static_cast<size_t>(phoff) + static_cast<size_t>(phnum) * 32u > len) {
        return TB376FC_BT_ERR_FW_TRUNCATED;
    }
    out->phnum = phnum;
    for (uint16_t i = 0u; i < phnum; ++i) {
        const uint8_t *p = data + phoff + (static_cast<size_t>(i) * 32u);
        Tb376fcBtMbnPhdrInfo *dst = &out->phdrs[i];
        dst->type = readLe32(p + 0u);
        dst->offset = readLe32(p + 4u);
        dst->vaddr = readLe32(p + 8u);
        dst->paddr = readLe32(p + 12u);
        dst->filesz = readLe32(p + 16u);
        dst->memsz = readLe32(p + 20u);
        dst->flags = readLe32(p + 24u);
        dst->align = readLe32(p + 28u);
        if (static_cast<size_t>(dst->offset) > len ||
            static_cast<size_t>(dst->filesz) > len - static_cast<size_t>(dst->offset)) {
            return TB376FC_BT_ERR_FW_TRUNCATED;
        }
    }

    // PHDR[1] is the MBN v6 Hash Segment; PHDR[2] is the PT_LOAD RISC-V firmware segment.
    const Tb376fcBtMbnPhdrInfo *p0 = &out->phdrs[0];
    const Tb376fcBtMbnPhdrInfo *p1 = &out->phdrs[1];
    const Tb376fcBtMbnPhdrInfo *p2 = &out->phdrs[2];
    if (p1->filesz < TB376FC_BT_MBN_V6_HDR_LEN || p2->type != TB376FC_BT_ELF_PT_LOAD) {
        return TB376FC_BT_ERR_FW_FORMAT;
    }

    const uint8_t *hs = data + p1->offset;
    out->mbnVersion = readLe32(hs + 4u);
    const uint32_t qtiSigSz = readLe32(hs + 8u);
    const uint32_t qtiCertSz = readLe32(hs + 12u);
    const uint32_t codeSz = readLe32(hs + 20u);
    out->sigSize = readLe32(hs + 28u);
    out->certSize = readLe32(hs + 36u);
    const uint32_t qtiMetaSz = readLe32(hs + 40u);
    out->oemMetaSize = readLe32(hs + 44u);
    if (out->mbnVersion != TB376FC_BT_MBN_VERSION_6) {
        return TB376FC_BT_ERR_FW_FORMAT;
    }
    const size_t hashTblOff = static_cast<size_t>(TB376FC_BT_MBN_V6_HDR_LEN) +
                              static_cast<size_t>(qtiMetaSz) +
                              static_cast<size_t>(out->oemMetaSize);
    if (codeSz < static_cast<uint32_t>(phnum) * 32u ||
        hashTblOff + static_cast<size_t>(codeSz) + qtiSigSz + qtiCertSz + out->sigSize + out->certSize > p1->filesz) {
        return TB376FC_BT_ERR_FW_TRUNCATED;
    }
    out->hashTableOffset = static_cast<uint32_t>(hashTblOff);
    out->hashTableBytes = codeSz;
    out->codeOffset = p2->offset;
    out->codeBytes = p2->filesz;

    uint8_t digest0[32];
    uint8_t digest2[32];
    tb376fcBtSha256(data + p0->offset, p0->filesz, digest0);
    tb376fcBtSha256(data + p2->offset, p2->filesz, digest2);
    out->phdr0HashValid = bytesEqual(digest0, hs + hashTblOff + 0u, 32u);
    out->phdr2HashValid = bytesEqual(digest2, hs + hashTblOff + 64u, 32u);
    if (!out->phdr0HashValid || !out->phdr2HashValid) {
        return TB376FC_BT_ERR_FW_SHA256;
    }
    return TB376FC_BT_OK;
}

extern "C" int tb376fcBtParseOrneNvm(const uint8_t *data, size_t len, Tb376fcBtNvmInfo *out) {
    if (!data || !out) {
        return TB376FC_BT_ERR_ARG;
    }
    zeroBytes(out, sizeof(*out));
    if (len < 4u + TB376FC_BT_NVM_TAG_HDR_LEN) {
        return TB376FC_BT_ERR_FW_TRUNCATED;
    }
    const uint8_t tlvType = data[0];
    const uint32_t tlvLen = readLe24(data + 1u);
    if (tlvType != TB376FC_BT_TLV_TYPE_NVM) {
        return TB376FC_BT_ERR_FW_FORMAT;
    }
    if (static_cast<size_t>(tlvLen) + 4u != len) {
        return TB376FC_BT_ERR_FW_TRUNCATED;
    }
    out->tlvType = tlvType;
    out->tlvLen = tlvLen;

    size_t pos = 4u;
    while (pos < len) {
        if (len - pos < TB376FC_BT_NVM_TAG_HDR_LEN) {
            return TB376FC_BT_ERR_FW_TRUNCATED;
        }
        const uint16_t tagId = readLe16(data + pos + 0u);
        const uint16_t tagLen = readLe16(data + pos + 2u);
        pos += TB376FC_BT_NVM_TAG_HDR_LEN;
        if (static_cast<size_t>(tagLen) > len - pos) {
            return TB376FC_BT_ERR_FW_TRUNCATED;
        }
        out->tagCount++;
        if (tagLen > out->maxTagLen) {
            out->maxTagLen = tagLen;
        }
        if (tagId > out->maxTagId) {
            out->maxTagId = tagId;
        }
        if (tagLen > 239u) {
            out->largeTagCount++;
        }

        if (tagId == TB376FC_BT_NVM_TAG_VERSION && tagLen > 0u) {
            out->hasVersionTag = true;
            size_t copyLen = (tagLen < sizeof(out->versionString) - 1u) ? tagLen : (sizeof(out->versionString) - 1u);
            for (size_t i = 0u; i < copyLen; ++i) {
                if (data[pos + i] == 0u) {
                    copyLen = i;
                    break;
                }
                out->versionString[i] = static_cast<char>(data[pos + i]);
            }
            out->versionString[copyLen] = '\0';
        } else if (tagId == TB376FC_BT_NVM_TAG_BDADDR && tagLen == 6u) {
            out->hasBdAddrTag = true;
            out->bdAddrValueOffset = static_cast<uint32_t>(pos);
            copyBytes(out->defaultBdAddr, data + pos, 6u);
        } else if (tagId == TB376FC_BT_NVM_TAG_UART_CFG && tagLen >= 6u) {
            out->hasUartCfgTag = true;
            out->uartCfgValueOffset = static_cast<uint32_t>(pos);
            copyBytes(out->uartCfgBytes, data + pos, 6u);
        } else if (tagId == TB376FC_BT_NVM_TAG_IBS_SLEEP && tagLen >= 1u) {
            out->hasIbsTag = true;
            out->ibsValueOffset = static_cast<uint32_t>(pos);
            out->ibsEnableByte = data[pos];
        } else if (tagId == TB376FC_BT_NVM_TAG_SCO_CFG && tagLen >= 2u) {
            out->hasScoCfgTag = true;
            out->scoCfgValueOffset = static_cast<uint32_t>(pos);
            out->scoCfgLen = tagLen;
        }
        pos += tagLen;
    }

    if (out->tagCount == 0u) {
        return TB376FC_BT_ERR_FW_FORMAT;
    }
    out->hciChunkCount = static_cast<uint32_t>((len + TB376FC_BT_TLV_SEG_MAX - 1u) / TB376FC_BT_TLV_SEG_MAX);
    return TB376FC_BT_OK;
}

extern "C" int tb376fcBtPatchOrneNvm(
    uint8_t *nvmBuf,
    size_t nvmLen,
    const uint8_t bdAddr[6],
    bool setBdAddr,
    bool enableIbs,
    Tb376fcBtNvmInfo *outInfo) {
    if (!nvmBuf || nvmLen == 0u) {
        return TB376FC_BT_ERR_ARG;
    }
    Tb376fcBtNvmInfo info{};
    const int rc = tb376fcBtParseOrneNvm(nvmBuf, nvmLen, &info);
    if (rc != TB376FC_BT_OK) {
        return rc;
    }
    if (setBdAddr && bdAddr && info.hasBdAddrTag) {
        copyBytes(nvmBuf + info.bdAddrValueOffset, bdAddr, 6u);
        copyBytes(info.defaultBdAddr, bdAddr, 6u);
    }
    if (info.hasIbsTag) {
        if (enableIbs) {
            nvmBuf[info.ibsValueOffset] |= 0x01u;
        } else {
            nvmBuf[info.ibsValueOffset] &= static_cast<uint8_t>(~0x01u);
        }
        info.ibsEnableByte = nvmBuf[info.ibsValueOffset];
    }
    if (outInfo) {
        copyBytes(outInfo, &info, sizeof(info));
    }
    return TB376FC_BT_OK;
}

// ===========================================================================
// HCI H4 Command Packetizer & IBS-Aware Streaming Reassembler
// ===========================================================================
extern "C" int tb376fcBtH4PackCommand(
    uint16_t opcode,
    const uint8_t *params,
    uint8_t paramLen,
    uint8_t *outBuf,
    size_t outCap,
    size_t *outLen) {
    if (!outBuf || !outLen || (paramLen > 0u && !params)) {
        return TB376FC_BT_ERR_ARG;
    }
    const size_t total = 4u + static_cast<size_t>(paramLen);
    if (outCap < total) {
        return TB376FC_BT_ERR_OVERFLOW;
    }
    outBuf[0] = TB376FC_HCI_H4_CMD;
    outBuf[1] = static_cast<uint8_t>(opcode & 0xffu);
    outBuf[2] = static_cast<uint8_t>((opcode >> 8) & 0xffu);
    outBuf[3] = paramLen;
    if (paramLen > 0u) {
        copyBytes(outBuf + 4u, params, paramLen);
    }
    *outLen = total;
    return TB376FC_BT_OK;
}

extern "C" int tb376fcBtBuildEdlVerReq(uint8_t *outBuf, size_t outCap, size_t *outLen) {
    const uint8_t sub = TB376FC_QCA_EDL_PATCH_VER_REQ;
    return tb376fcBtH4PackCommand(TB376FC_QCA_OP_EDL_PATCH_CMD, &sub, 1u, outBuf, outCap, outLen);
}

extern "C" int tb376fcBtBuildEdlBuildInfoReq(uint8_t *outBuf, size_t outCap, size_t *outLen) {
    const uint8_t sub = TB376FC_QCA_EDL_GET_BUILD_INFO;
    return tb376fcBtH4PackCommand(TB376FC_QCA_OP_EDL_PATCH_CMD, &sub, 1u, outBuf, outCap, outLen);
}

extern "C" int tb376fcBtBuildEdlSetBaudrate(uint32_t baudRate, uint8_t *outBuf, size_t outCap, size_t *outLen) {
    Tb376fcBtRcgEntry rcg{};
    const int rc = tb376fcBtSelectRcgEntry(baudRate, &rcg);
    if (rc != TB376FC_BT_OK) {
        return rc;
    }
    return tb376fcBtH4PackCommand(TB376FC_QCA_OP_EDL_SET_BAUDRATE, &rcg.qcaBaudCode, 1u, outBuf, outCap, outLen);
}

extern "C" int tb376fcBtBuildEdlTlvSegment(
    const uint8_t *segData,
    uint8_t segLen,
    uint8_t *outBuf,
    size_t outCap,
    size_t *outLen) {
    if (!segData || segLen == 0u || segLen > TB376FC_BT_TLV_SEG_MAX) {
        return TB376FC_BT_ERR_ARG;
    }
    uint8_t params[2u + TB376FC_BT_TLV_SEG_MAX];
    params[0] = TB376FC_QCA_EDL_PATCH_TLV_REQ;
    params[1] = segLen;
    copyBytes(params + 2u, segData, segLen);
    return tb376fcBtH4PackCommand(TB376FC_QCA_OP_EDL_PATCH_CMD, params,
                                  static_cast<uint8_t>(2u + segLen), outBuf, outCap, outLen);
}

extern "C" int tb376fcBtBuildEdlResetReq(uint8_t *outBuf, size_t outCap, size_t *outLen) {
    const uint8_t sub = TB376FC_QCA_EDL_RESET_REQ;
    return tb376fcBtH4PackCommand(TB376FC_QCA_OP_EDL_PATCH_CMD, &sub, 1u, outBuf, outCap, outLen);
}

extern "C" int tb376fcBtBuildSetBdAddr(const uint8_t bdAddr[6], uint8_t *outBuf, size_t outCap, size_t *outLen) {
    if (!bdAddr) {
        return TB376FC_BT_ERR_ARG;
    }
    return tb376fcBtH4PackCommand(TB376FC_QCA_OP_SET_BDADDR, bdAddr, 6u, outBuf, outCap, outLen);
}

extern "C" int tb376fcBtBuildHciReset(uint8_t *outBuf, size_t outCap, size_t *outLen) {
    return tb376fcBtH4PackCommand(TB376FC_HCI_OP_RESET, nullptr, 0u, outBuf, outCap, outLen);
}

extern "C" int tb376fcBtBuildReadLocalVersion(uint8_t *outBuf, size_t outCap, size_t *outLen) {
    return tb376fcBtH4PackCommand(TB376FC_HCI_OP_READ_LOCAL_VERSION, nullptr, 0u, outBuf, outCap, outLen);
}

extern "C" int tb376fcBtBuildReadBdAddr(uint8_t *outBuf, size_t outCap, size_t *outLen) {
    return tb376fcBtH4PackCommand(TB376FC_HCI_OP_READ_BD_ADDR, nullptr, 0u, outBuf, outCap, outLen);
}

extern "C" void tb376fcBtH4ReassemblerInit(Tb376fcBtH4Reassembler *reasm) {
    if (!reasm) {
        return;
    }
    zeroBytes(reasm, sizeof(*reasm));
}

extern "C" int tb376fcBtH4ReassemblerFeedByte(
    Tb376fcBtH4Reassembler *reasm,
    uint8_t byte,
    Tb376fcBtH4Packet *outPkt) {
    if (!reasm || !outPkt) {
        return TB376FC_BT_ERR_ARG;
    }

    if (reasm->state == 0u) {
        // Handle single-byte Qualcomm IBS sleep/wake indications cleanly between H4 packets.
        if (byte == TB376FC_QCA_IBS_WAKE_IND) {
            reasm->ibsWakeIndCount++;
            return 0;
        }
        if (byte == TB376FC_QCA_IBS_SLEEP_IND) {
            reasm->ibsSleepIndCount++;
            return 0;
        }
        if (byte == TB376FC_QCA_IBS_WAKE_ACK) {
            reasm->ibsWakeAckCount++;
            return 0;
        }
        uint16_t hdrLen = 0u;
        switch (byte) {
            case TB376FC_HCI_H4_EVT: hdrLen = 2u; break;  // evt_code(1) + param_len(1)
            case TB376FC_HCI_H4_CMD: hdrLen = 3u; break;  // opcode(2) + param_len(1)
            case TB376FC_HCI_H4_SCO: hdrLen = 3u; break;  // handle(2) + data_len(1)
            case TB376FC_HCI_H4_ACL: hdrLen = 4u; break;  // handle_flags(2) + data_len(2)
            case TB376FC_HCI_H4_ISO: hdrLen = 4u; break;  // handle_flags(2) + data_len(14-bit)
            default:
                reasm->syncErrorCount++;
                return TB376FC_BT_ERR_HCI_PROTO;
        }
        reasm->pktType = byte;
        reasm->hdrTarget = hdrLen;
        reasm->hdrPos = 0u;
        reasm->payloadTarget = 0u;
        reasm->payloadPos = 0u;
        reasm->state = 1u;
        return 0;
    }

    if (reasm->state == 1u) {
        reasm->buf[reasm->hdrPos++] = byte;
        if (reasm->hdrPos < reasm->hdrTarget) {
            return 0;
        }
        uint16_t payLen = 0u;
        if (reasm->pktType == TB376FC_HCI_H4_EVT) {
            payLen = reasm->buf[1];
        } else if (reasm->pktType == TB376FC_HCI_H4_CMD || reasm->pktType == TB376FC_HCI_H4_SCO) {
            payLen = reasm->buf[2];
        } else if (reasm->pktType == TB376FC_HCI_H4_ACL) {
            payLen = readLe16(reasm->buf + 2u);
        } else if (reasm->pktType == TB376FC_HCI_H4_ISO) {
            payLen = static_cast<uint16_t>(readLe16(reasm->buf + 2u) & 0x3fffu);
        }
        if (static_cast<uint32_t>(reasm->hdrTarget) + static_cast<uint32_t>(payLen) > TB376FC_BT_H4_MAX_PACKET) {
            reasm->overflowCount++;
            reasm->state = 0u;
            return TB376FC_BT_ERR_OVERFLOW;
        }
        reasm->payloadTarget = payLen;
        reasm->payloadPos = 0u;
        if (payLen == 0u) {
            outPkt->type = reasm->pktType;
            outPkt->length = reasm->hdrTarget;
            copyBytes(outPkt->payload, reasm->buf, reasm->hdrTarget);
            uint8_t crcHead = outPkt->type;
            // Compute CRC-16/CCITT-FALSE over [type || payload]
            uint16_t crc = tb376fcBtCrc16Ccitt(&crcHead, 1u);
            for (uint16_t i = 0u; i < outPkt->length; ++i) {
                crc ^= static_cast<uint16_t>(static_cast<uint16_t>(outPkt->payload[i]) << 8);
                for (uint32_t b = 0u; b < 8u; ++b) {
                    crc = ((crc & 0x8000u) != 0u)
                              ? static_cast<uint16_t>((crc << 1) ^ 0x1021u)
                              : static_cast<uint16_t>(crc << 1);
                }
            }
            outPkt->crc16 = crc;
            reasm->packetsCompleted++;
            reasm->state = 0u;
            return 1;
        }
        reasm->state = 2u;
        return 0;
    }

    // state == 2: accumulating payload bytes
    reasm->buf[reasm->hdrTarget + reasm->payloadPos] = byte;
    reasm->payloadPos++;
    if (reasm->payloadPos < reasm->payloadTarget) {
        return 0;
    }
    const uint16_t fullLen = static_cast<uint16_t>(reasm->hdrTarget + reasm->payloadTarget);
    outPkt->type = reasm->pktType;
    outPkt->length = fullLen;
    copyBytes(outPkt->payload, reasm->buf, fullLen);
    uint8_t crcHead = outPkt->type;
    uint16_t crc = tb376fcBtCrc16Ccitt(&crcHead, 1u);
    for (uint16_t i = 0u; i < fullLen; ++i) {
        crc ^= static_cast<uint16_t>(static_cast<uint16_t>(outPkt->payload[i]) << 8);
        for (uint32_t b = 0u; b < 8u; ++b) {
            crc = ((crc & 0x8000u) != 0u)
                      ? static_cast<uint16_t>((crc << 1) ^ 0x1021u)
                      : static_cast<uint16_t>(crc << 1);
        }
    }
    outPkt->crc16 = crc;
    reasm->packetsCompleted++;
    reasm->state = 0u;
    return 1;
}

// ===========================================================================
// Active Controller Bring-up, Firmware Download & EDL Recovery
// ===========================================================================
namespace {

static int waitForHciEvent(
    Tb376fcBtController *ctrl,
    Tb376fcBtH4Packet *outEvt,
    uint32_t maxPolls) {
    /* Read 1 byte per tb376fcBtUartRx() call so coalesced trailing HCI events
     * remain preserved inside ctrl->rxSpill[4] and the GENI RX FIFO instead of
     * being discarded in a stack-local buffer when event #1 finishes. */
    for (uint32_t iter = 0u; iter < maxPolls; ++iter) {
        bool anyByte = false;
        for (uint32_t b = 0u; b < TB376FC_BT_H4_MAX_PACKET; ++b) {
            uint8_t byte = 0u;
            size_t got = 0u;
            const int rc = tb376fcBtUartRx(ctrl, &byte, 1u, &got, 1u);
            if (rc != TB376FC_BT_OK) {
                return rc;
            }
            if (got == 0u) {
                break;
            }
            anyByte = true;
            const int feed = tb376fcBtH4ReassemblerFeedByte(&ctrl->rxReasm, byte, outEvt);
            if (feed == 1) {
                return TB376FC_BT_OK;
            }
            if (feed < 0) {
                return feed;
            }
        }
        if (!anyByte) {
            doUdelay(&ctrl->ops, 10u);
        }
    }
    return TB376FC_BT_ERR_TIMEOUT;
}

static int expectCmdComplete(
    Tb376fcBtController *ctrl,
    uint16_t expectedOpcode,
    Tb376fcBtH4Packet *outEvt,
    uint32_t maxPolls) {
    for (uint32_t tries = 0u; tries < 8u; ++tries) {
        Tb376fcBtH4Packet pkt;
        zeroBytes(&pkt, sizeof(pkt));
        const int rc = waitForHciEvent(ctrl, &pkt, maxPolls);
        if (rc != TB376FC_BT_OK) {
            return rc;
        }
        if (pkt.type != TB376FC_HCI_H4_EVT || pkt.length < 6u) {
            continue;
        }
        if (pkt.payload[0] == TB376FC_HCI_EVT_CMD_COMPLETE) {
            const uint16_t op = readLe16(pkt.payload + 3u);
            if (op == expectedOpcode) {
                if (outEvt) {
                    copyBytes(outEvt, &pkt, sizeof(pkt));
                }
                return (pkt.payload[5] == 0x00u) ? TB376FC_BT_OK : TB376FC_BT_ERR_HCI_STATUS;
            }
        }
    }
    return TB376FC_BT_ERR_TIMEOUT;
}

static int streamTlvImageOverEdl(
    Tb376fcBtController *ctrl,
    const uint8_t *img,
    size_t imgLen,
    uint8_t downloadMode,
    uint32_t *outChunksSent) {
    if (!ctrl || !img || imgLen == 0u) {
        return TB376FC_BT_ERR_ARG;
    }
    const uint32_t limit = ctrl->cfg.pollLimit ? ctrl->cfg.pollLimit : kDefaultPollLimit;
    const bool waitVse = (downloadMode == TB376FC_BT_DL_MODE_NONE || downloadMode == TB376FC_BT_DL_MODE_SKIP_CC);
    const bool waitCc = (downloadMode == TB376FC_BT_DL_MODE_NONE || downloadMode == TB376FC_BT_DL_MODE_SKIP_VSE);

    uint8_t cmdBuf[260];
    size_t pos = 0u;
    uint32_t chunks = 0u;
    while (pos < imgLen) {
        const size_t rem = imgLen - pos;
        const uint8_t segLen = static_cast<uint8_t>((rem > TB376FC_BT_TLV_SEG_MAX) ? TB376FC_BT_TLV_SEG_MAX : rem);
        size_t cmdLen = 0u;
        int rc = tb376fcBtBuildEdlTlvSegment(img + pos, segLen, cmdBuf, sizeof(cmdBuf), &cmdLen);
        if (rc != TB376FC_BT_OK) {
            return rc;
        }
        rc = tb376fcBtUartTx(ctrl, cmdBuf, cmdLen);
        if (rc != TB376FC_BT_OK) {
            return rc;
        }
        if (waitVse) {
            Tb376fcBtH4Packet vse;
            zeroBytes(&vse, sizeof(vse));
            rc = waitForHciEvent(ctrl, &vse, limit);
            if (rc != TB376FC_BT_OK || vse.type != TB376FC_HCI_H4_EVT ||
                vse.length < 4u || vse.payload[0] != TB376FC_HCI_EVT_VENDOR ||
                vse.payload[2] != TB376FC_QCA_EDL_CMD_EXE_STATUS_EVT || vse.payload[3] != 0x00u) {
                return (rc != TB376FC_BT_OK) ? rc : TB376FC_BT_ERR_HCI_STATUS;
            }
        }
        if (waitCc) {
            rc = expectCmdComplete(ctrl, TB376FC_QCA_OP_EDL_PATCH_CMD, nullptr, limit);
            if (rc != TB376FC_BT_OK) {
                return rc;
            }
        }
        pos += segLen;
        chunks++;
    }
    if (outChunksSent) {
        *outChunksSent = chunks;
    }
    return TB376FC_BT_OK;
}

}  // namespace

extern "C" void tb376fcBtDefaultConfig(Tb376fcBtConfig *cfg) {
    if (!cfg) {
        return;
    }
    zeroBytes(cfg, sizeof(*cfg));
    cfg->initialBaud = TB376FC_BT_BAUD_INIT;
    cfg->operatingBaud = TB376FC_BT_BAUD_OPER;
    cfg->enableFlowControl = true;
    cfg->enableIbsSleep = true;
    cfg->programBdAddr = true;
    copyBytes(cfg->bdAddr, kDefaultTb376fcBdAddr, 6u);
    cfg->pollLimit = kDefaultPollLimit;
    cfg->skipRpmhVotes = false;
    cfg->skipSpmiReset = false;
}

extern "C" int tb376fcBtStart(
    Tb376fcBtController *ctrl,
    const Tb376fcBtMmioOps *ops,
    const Tb376fcBtConfig *cfg) {
    if (!ctrl || !ops || !ops->read32) {
        return TB376FC_BT_ERR_ARG;
    }
    if (!ops->write32) {
        return TB376FC_BT_ERR_READONLY_VIOLATION;
    }
    zeroBytes(ctrl, sizeof(*ctrl));
    ctrl->ops = *ops;
    if (cfg) {
        ctrl->cfg = *cfg;
    } else {
        tb376fcBtDefaultConfig(&ctrl->cfg);
    }
    ctrl->btEnApid = -1;
    tb376fcBtH4ReassemblerInit(&ctrl->rxReasm);

    // 1. Vote RPMh BCM QUP2 (0x50048) + CN0/SN0 + WCN VRM power rails (smpg1, smpb1..3, ldog2..3, rfclka1).
    if (!ctrl->cfg.skipRpmhVotes) {
        const int rc = tb376fcBtVotePowerRails(&ctrl->ops, true);
        if (rc != TB376FC_BT_OK) {
            return rc;
        }
        ctrl->rpmhVoted = true;
    }

    // 2. Enable GCC QUPv3_2 SE6 clocks at initial 115200 bps (7.3728 MHz).
    const uint32_t initBaud = ctrl->cfg.initialBaud ? ctrl->cfg.initialBaud : TB376FC_BT_BAUD_INIT;
    int rc = tb376fcBtConfigureSe6Clock(&ctrl->ops, initBaud, &ctrl->currentSeClkHz);
    if (rc != TB376FC_BT_OK) {
        return rc;
    }
    ctrl->clocksEnabled = true;

    // 3. Run read-only hardware check to verify GENI UART protocol 2 and zero SMMU SID 0x423 faults.
    rc = tb376fcBtProbe(&ctrl->ops, &ctrl->lastProbe);
    if (rc != TB376FC_BT_OK) {
        if (rc == TB376FC_BT_ERR_SMMU_FAULT) {
            ctrl->faulted = true;
            ctrl->smmuFaultCount++;
        }
        return rc;
    }
    ctrl->spmiHwVersion = ctrl->lastProbe.spmi.spmiHwVersion;
    ctrl->btEnApid = ctrl->lastProbe.spmi.btEnApid;

    // 4. Configure TLMM 4-wire pins (GPIO40..43) + initialize GENI HSUART at 115200 8N1.
    rc = tb376fcBtConfigureTlmmPins(&ctrl->ops, true);
    if (rc != TB376FC_BT_OK) {
        return rc;
    }
    rc = tb376fcBtUartInit(ctrl);
    if (rc != TB376FC_BT_OK) {
        return rc;
    }

    // 5. Sequence SPMI pm8550vs@6 gpio4 BT_EN (LOW 100 ms -> HIGH 60 ms).
    if (!ctrl->cfg.skipSpmiReset) {
        if (ctrl->btEnApid < 0) {
            return TB376FC_BT_ERR_SPMI_APID;
        }
        rc = tb376fcBtSequenceBtEn(&ctrl->ops, ctrl->spmiHwVersion,
                                   static_cast<uint32_t>(ctrl->btEnApid), true);
        if (rc != TB376FC_BT_OK) {
            return rc;
        }
        ctrl->btEnAsserted = true;
    }
    return TB376FC_BT_OK;
}

extern "C" int tb376fcBtLoadFirmware(
    Tb376fcBtController *ctrl,
    const Tb376fcBtFirmwareBundle *bundle,
    Tb376fcBtLoadReport *outReport) {
    if (!ctrl || !bundle || !bundle->tlvData || !bundle->nvmData || !outReport) {
        return TB376FC_BT_ERR_ARG;
    }
    if (!ctrl->uartInitialized || !ctrl->ops.write32) {
        return TB376FC_BT_ERR_STATE;
    }
    zeroBytes(outReport, sizeof(*outReport));
    const uint32_t limit = ctrl->cfg.pollLimit ? ctrl->cfg.pollLimit : kDefaultPollLimit;

    // 1. Cryptographically parse & cross-verify ALL provided Orne firmware files before transmitting a byte.
    Tb376fcBtTlvPatchInfo tlvInfo{};
    int rc = tb376fcBtParseOrneTlv(bundle->tlvData, bundle->tlvLen, &tlvInfo);
    if (rc != TB376FC_BT_OK) {
        outReport->status = rc;
        return rc;
    }
    outReport->tlvVerified = tlvInfo.sha256Valid;

    if (bundle->mbnData && bundle->mbnLen > 0u) {
        Tb376fcBtMbnInfo mbnInfo{};
        rc = tb376fcBtParseOrneMbn(bundle->mbnData, bundle->mbnLen, &mbnInfo);
        if (rc != TB376FC_BT_OK) {
            outReport->status = rc;
            return rc;
        }
        // Cross-check ELF entry + RISC-V payload bytes against ornbtfw10.tlv!
        if (mbnInfo.elfEntry != tlvInfo.entryAddr ||
            mbnInfo.codeBytes != tlvInfo.payloadBytes ||
            !bytesEqual(bundle->mbnData + mbnInfo.codeOffset,
                        bundle->tlvData + tlvInfo.payloadOffset,
                        tlvInfo.payloadBytes)) {
            outReport->status = TB376FC_BT_ERR_FW_MISMATCH;
            return TB376FC_BT_ERR_FW_MISMATCH;
        }
        outReport->mbnVerified = true;
    }

    Tb376fcBtNvmInfo nvmInfo{};
    rc = tb376fcBtParseOrneNvm(bundle->nvmData, bundle->nvmLen, &nvmInfo);
    if (rc != TB376FC_BT_OK) {
        outReport->status = rc;
        return rc;
    }

    if (bundle->verData && bundle->verLen > 0u) {
        Tb376fcBtVerInfo verInfo{};
        rc = tb376fcBtParseVerFile(bundle->verData, bundle->verLen, &verInfo);
        if (rc != TB376FC_BT_OK) {
            outReport->status = rc;
            return rc;
        }
        if (!verInfo.isOrne || !nvmInfo.hasVersionTag ||
            strcmp(verInfo.version, nvmInfo.versionString) != 0) {
            outReport->status = TB376FC_BT_ERR_FW_MISMATCH;
            return TB376FC_BT_ERR_FW_MISMATCH;
        }
        outReport->verMatched = true;
    }

    const uint8_t *nvmTxPtr = bundle->nvmData;
    if (bundle->nvmScratch && bundle->nvmScratchCap >= bundle->nvmLen) {
        copyBytes(bundle->nvmScratch, bundle->nvmData, bundle->nvmLen);
        rc = tb376fcBtPatchOrneNvm(bundle->nvmScratch, bundle->nvmLen,
                                   ctrl->cfg.bdAddr, ctrl->cfg.programBdAddr,
                                   ctrl->cfg.enableIbsSleep, &nvmInfo);
        if (rc != TB376FC_BT_OK) {
            outReport->status = rc;
            return rc;
        }
        nvmTxPtr = bundle->nvmScratch;
        outReport->nvmPatched = true;
    }

    // 2. Query Orne ROM bootloader version via EDL_PATCH_VER_REQ (0xFC00 sub-op 0x19).
    uint8_t cmdBuf[32];
    size_t cmdLen = 0u;
    rc = tb376fcBtBuildEdlVerReq(cmdBuf, sizeof(cmdBuf), &cmdLen);
    if (rc == TB376FC_BT_OK) {
        rc = tb376fcBtUartTx(ctrl, cmdBuf, cmdLen);
    }
    if (rc != TB376FC_BT_OK) {
        outReport->status = rc;
        return rc;
    }
    Tb376fcBtH4Packet verEvt;
    zeroBytes(&verEvt, sizeof(verEvt));
    rc = waitForHciEvent(ctrl, &verEvt, limit);
    if (rc != TB376FC_BT_OK || verEvt.type != TB376FC_HCI_H4_EVT ||
        verEvt.payload[0] != TB376FC_HCI_EVT_VENDOR || verEvt.length < 13u ||
        verEvt.payload[2] != TB376FC_QCA_EDL_PATCH_VER_RES_EVT) {
        // Attempt EDL recovery reset before failing closed.
        if (tb376fcBtBuildEdlResetReq(cmdBuf, sizeof(cmdBuf), &cmdLen) == TB376FC_BT_OK) {
            (void)tb376fcBtUartTx(ctrl, cmdBuf, cmdLen);
            outReport->edlResetsIssued++;
        }
        outReport->status = (rc != TB376FC_BT_OK) ? rc : TB376FC_BT_ERR_EDL_RESET;
        return outReport->status;
    }
    outReport->romVersion = readLe32(verEvt.payload + 7u);
    outReport->socId = readLe32(verEvt.payload + 3u);

    // 3. Ramp baud rate from initial 115200 bps to operating 3.2 Mbps via EDL_SET_BAUDRATE (0xFC48).
    const uint32_t targetBaud = ctrl->cfg.operatingBaud ? ctrl->cfg.operatingBaud : TB376FC_BT_BAUD_OPER;
    if (targetBaud != ctrl->currentBaud) {
        rc = tb376fcBtBuildEdlSetBaudrate(targetBaud, cmdBuf, sizeof(cmdBuf), &cmdLen);
        if (rc == TB376FC_BT_OK) {
            rc = tb376fcBtUartTx(ctrl, cmdBuf, cmdLen);
        }
        if (rc != TB376FC_BT_OK) {
            outReport->status = rc;
            return rc;
        }
        // Switch local GENI UART + GCC RCG2 baud rate cleanly (with RFR flow hold inside SetBaud).
        rc = tb376fcBtUartSetBaud(ctrl, targetBaud);
        if (rc != TB376FC_BT_OK) {
            outReport->status = rc;
            return rc;
        }
        // Wait for controller's single-byte 0x01 baudrate ack (followed optionally by CC).
        uint8_t ackByte = 0u;
        size_t got = 0u;
        bool acked = false;
        for (uint32_t i = 0u; i < limit; ++i) {
            rc = tb376fcBtUartRx(ctrl, &ackByte, 1u, &got, 1u);
            if (rc != TB376FC_BT_OK) {
                outReport->status = rc;
                return rc;
            }
            if (got == 1u) {
                if (ackByte == TB376FC_QCA_IBS_WAKE_IND) {
                    ctrl->rxReasm.ibsWakeIndCount++;
                    continue;
                }
                if (ackByte == TB376FC_QCA_IBS_SLEEP_IND) {
                    ctrl->rxReasm.ibsSleepIndCount++;
                    continue;
                }
                if (ackByte == TB376FC_QCA_IBS_WAKE_ACK) {
                    ctrl->rxReasm.ibsWakeAckCount++;
                    continue;
                }
                if (ackByte == TB376FC_QCA_EDL_BAUDRATE_ACK_BYTE) {
                    acked = true;
                    break;
                }
                // Some ROM revs emit a standard HCI CC directly (starting with 0x04).
                if (ackByte == TB376FC_HCI_H4_EVT) {
                    Tb376fcBtH4Packet ccEvt;
                    zeroBytes(&ccEvt, sizeof(ccEvt));
                    (void)tb376fcBtH4ReassemblerFeedByte(&ctrl->rxReasm, ackByte, &ccEvt);
                    rc = expectCmdComplete(ctrl, TB376FC_QCA_OP_EDL_SET_BAUDRATE, nullptr, limit);
                    acked = (rc == TB376FC_BT_OK);
                    break;
                }
            }
            doUdelay(&ctrl->ops, 10u);
        }
        if (!acked) {
            outReport->status = TB376FC_BT_ERR_TIMEOUT;
            return outReport->status;
        }
    }
    outReport->activeBaud = ctrl->currentBaud;

    // 4. Stream patch RAM (ornbtfw10.tlv) in 243-byte EDL TLV segments.
    rc = streamTlvImageOverEdl(ctrl, bundle->tlvData, bundle->tlvLen,
                               tlvInfo.downloadMode, &outReport->tlvChunksSent);
    if (rc != TB376FC_BT_OK) {
        if (tb376fcBtBuildEdlResetReq(cmdBuf, sizeof(cmdBuf), &cmdLen) == TB376FC_BT_OK) {
            (void)tb376fcBtUartTx(ctrl, cmdBuf, cmdLen);
            outReport->edlResetsIssued++;
        }
        outReport->status = rc;
        return rc;
    }

    // 5. Stream NVM configuration (ornnv10.bin, patched with BD_ADDR + IBS) in 243-byte EDL TLV segments.
    rc = streamTlvImageOverEdl(ctrl, nvmTxPtr, bundle->nvmLen,
                               TB376FC_BT_DL_MODE_SKIP_VSE_CC, &outReport->nvmChunksSent);
    if (rc != TB376FC_BT_OK) {
        if (tb376fcBtBuildEdlResetReq(cmdBuf, sizeof(cmdBuf), &cmdLen) == TB376FC_BT_OK) {
            (void)tb376fcBtUartTx(ctrl, cmdBuf, cmdLen);
            outReport->edlResetsIssued++;
        }
        outReport->status = rc;
        return rc;
    }

    // 6. Send HCI Reset (0x0C03) to activate loaded Orne RAM patch & NVM config.
    rc = tb376fcBtBuildHciReset(cmdBuf, sizeof(cmdBuf), &cmdLen);
    if (rc == TB376FC_BT_OK) {
        rc = tb376fcBtUartTx(ctrl, cmdBuf, cmdLen);
    }
    if (rc == TB376FC_BT_OK) {
        rc = expectCmdComplete(ctrl, TB376FC_HCI_OP_RESET, nullptr, limit);
    }
    if (rc != TB376FC_BT_OK) {
        outReport->status = rc;
        return rc;
    }
    outReport->hciResetDone = true;

    // 7. Program factory BD_ADDR (QCA_SET_BDADDR 0xFC14) if enabled.
    if (ctrl->cfg.programBdAddr) {
        rc = tb376fcBtBuildSetBdAddr(ctrl->cfg.bdAddr, cmdBuf, sizeof(cmdBuf), &cmdLen);
        if (rc == TB376FC_BT_OK) {
            rc = tb376fcBtUartTx(ctrl, cmdBuf, cmdLen);
        }
        if (rc == TB376FC_BT_OK) {
            rc = expectCmdComplete(ctrl, TB376FC_QCA_OP_SET_BDADDR, nullptr, limit);
        }
        if (rc != TB376FC_BT_OK) {
            outReport->status = rc;
            return rc;
        }
        outReport->bdAddrProgrammed = true;
        copyBytes(outReport->programmedBdAddr, ctrl->cfg.bdAddr, 6u);
    }

    // 8. Verify live controller identity via HCI_READ_LOCAL_VERSION (0x1001) & HCI_READ_BD_ADDR (0x1009).
    Tb376fcBtH4Packet ccEvt;
    zeroBytes(&ccEvt, sizeof(ccEvt));
    if (tb376fcBtBuildReadLocalVersion(cmdBuf, sizeof(cmdBuf), &cmdLen) == TB376FC_BT_OK &&
        tb376fcBtUartTx(ctrl, cmdBuf, cmdLen) == TB376FC_BT_OK &&
        expectCmdComplete(ctrl, TB376FC_HCI_OP_READ_LOCAL_VERSION, &ccEvt, limit) == TB376FC_BT_OK &&
        ccEvt.length >= 14u) {
        outReport->localHciVersion = ccEvt.payload[6];
        outReport->localManufacturer = readLe16(ccEvt.payload + 10u);
        outReport->localLmpSubversion = readLe16(ccEvt.payload + 12u);
    }
    if (tb376fcBtBuildReadBdAddr(cmdBuf, sizeof(cmdBuf), &cmdLen) == TB376FC_BT_OK &&
        tb376fcBtUartTx(ctrl, cmdBuf, cmdLen) == TB376FC_BT_OK &&
        expectCmdComplete(ctrl, TB376FC_HCI_OP_READ_BD_ADDR, &ccEvt, limit) == TB376FC_BT_OK &&
        ccEvt.length >= 12u) {
        copyBytes(outReport->programmedBdAddr, ccEvt.payload + 6u, 6u);
    }

    ctrl->firmwareLoaded = true;
    outReport->status = TB376FC_BT_OK;
    return TB376FC_BT_OK;
}

extern "C" int tb376fcBtShutdown(Tb376fcBtController *ctrl) {
    if (!ctrl) {
        return TB376FC_BT_ERR_ARG;
    }
    int firstErr = TB376FC_BT_OK;
    if (ctrl->uartInitialized && ctrl->ops.write32) {
        (void)tb376fcBtUartSetManualRfr(ctrl, true);
        (void)tb376fcBtUartCancelRxTx(ctrl);
        ctrl->uartInitialized = false;
    }
    if (ctrl->btEnAsserted && ctrl->btEnApid >= 0 && ctrl->ops.write32) {
        const int rc = tb376fcBtSequenceBtEn(&ctrl->ops, ctrl->spmiHwVersion,
                                             static_cast<uint32_t>(ctrl->btEnApid), false);
        if (rc != TB376FC_BT_OK && firstErr == TB376FC_BT_OK) {
            firstErr = rc;
        }
        ctrl->btEnAsserted = false;
    }
    if (ctrl->ops.write32) {
        (void)tb376fcBtConfigureTlmmPins(&ctrl->ops, false);
    }
    if (ctrl->rpmhVoted && ctrl->ops.write32) {
        const int rc = tb376fcBtVotePowerRails(&ctrl->ops, false);
        if (rc != TB376FC_BT_OK && firstErr == TB376FC_BT_OK) {
            firstErr = rc;
        }
        ctrl->rpmhVoted = false;
    }
    ctrl->firmwareLoaded = false;
    return firstErr;
}

// ===========================================================================
// XNU 24A446 (arm64e) Kernel Integration Wrapper
// ===========================================================================
#if !defined(TB376FC_BT_HOST_TEST) || !TB376FC_BT_HOST_TEST

namespace {

struct MappedMmioWindow {
    uint64_t physBase;
    uint64_t bytes;
    IODeviceMemory *mem;
    IOMemoryMap *map;
    uintptr_t virt;
};

struct XnuBtHwContext {
    MappedMmioWindow gcc;
    MappedMmioWindow qupWrap;
    MappedMmioWindow qupSe6;
    MappedMmioWindow smmu;
    MappedMmioWindow tlmm;
    MappedMmioWindow spmiCore;
    MappedMmioWindow spmiObsrvr;
    MappedMmioWindow spmiChnls;
    MappedMmioWindow rpmh;
    bool allowWrites;
    bool allowSpmiObsReadCmd;
};

static XnuBtHwContext gXnuHw{};
static Tb376fcBtController gXnuCtrl{};
static Tb376fcBtMmioOps gGpuRpmhOps{};
static volatile uint32_t gGpuBridgeRegistered = 0u;
static kern_ctl_ref gBtKctlRef = nullptr;
static uint32_t gBtKctlClientUnit = 0u;
static bool gBtKctlConnected = false;

static bool mapWindow(uint64_t phys, uint64_t bytes, MappedMmioWindow *out) {
    if (!out || hitsForbiddenWindow(phys, bytes)) {
        return false;
    }
    out->physBase = phys;
    out->bytes = bytes;
    out->mem = IODeviceMemory::withRange(
        static_cast<IOPhysicalAddress>(phys),
        static_cast<IOPhysicalLength>(bytes));
    if (!out->mem) {
        return false;
    }
    out->map = out->mem->map(kIOMapAnywhere | kIOMapInhibitCache);
    if (!out->map) {
        OSSafeReleaseNULL(out->mem);
        return false;
    }
    out->virt = static_cast<uintptr_t>(out->map->getVirtualAddress());
    if (!out->virt || out->map->getLength() < bytes) {
        OSSafeReleaseNULL(out->map);
        OSSafeReleaseNULL(out->mem);
        out->virt = 0u;
        return false;
    }
    return true;
}

static void unmapWindow(MappedMmioWindow *w) {
    if (!w) {
        return;
    }
    w->virt = 0u;
    OSSafeReleaseNULL(w->map);
    OSSafeReleaseNULL(w->mem);
}

static uintptr_t resolveVirt(const XnuBtHwContext *hw, uint64_t pa, bool forWrite) {
    if (!hw || (pa & 3ull) != 0ull || hitsForbiddenWindow(pa, 4ull)) {
        return 0u;
    }
    const MappedMmioWindow *wins[9] = {
        &hw->gcc, &hw->rpmh, &hw->qupWrap, &hw->qupSe6, &hw->smmu, &hw->tlmm,
        &hw->spmiCore, &hw->spmiObsrvr, &hw->spmiChnls
    };
    for (size_t i = 0u; i < 9u; ++i) {
        const MappedMmioWindow *w = wins[i];
        if (w->virt && pa >= w->physBase && pa <= w->physBase + w->bytes - 4ull) {
            if (forWrite && w == &hw->spmiCore) {
                return 0u;  // SPMI CORE is strictly read-only
            }
            return w->virt + static_cast<uintptr_t>(pa - w->physBase);
        }
    }
    return 0u;
}

static int xnuRead32(void *rawCtx, uint64_t pa, uint32_t *outVal) {
    const XnuBtHwContext *hw = static_cast<const XnuBtHwContext *>(rawCtx);
    const uintptr_t va = resolveVirt(hw, pa, false);
    if (!va || !outVal) {
        return -1;
    }
    *outVal = *reinterpret_cast<volatile uint32_t *>(va);
    return 0;
}

static int xnuWrite32(void *rawCtx, uint64_t pa, uint32_t val) {
    const XnuBtHwContext *hw = static_cast<const XnuBtHwContext *>(rawCtx);
    if (!hw || !hw->allowWrites) {
        return -1;
    }
    const uintptr_t va = resolveVirt(hw, pa, true);
    if (!va) {
        return -1;
    }
    *reinterpret_cast<volatile uint32_t *>(va) = val;
    return 0;
}

static int xnuSpmiObsReadCmd32(void *rawCtx, uint64_t pa, uint32_t cmdVal) {
    const XnuBtHwContext *hw = static_cast<const XnuBtHwContext *>(rawCtx);
    if (!hw || !hw->allowSpmiObsReadCmd || !hw->spmiObsrvr.virt) {
        return -1;
    }
    if (pa < hw->spmiObsrvr.physBase || pa > hw->spmiObsrvr.physBase + hw->spmiObsrvr.bytes - 4ull) {
        return -1;
    }
    if (tb376fcBtSpmiValidateObserverReadCmd(cmdVal) != TB376FC_BT_OK) {
        return -1;
    }
    const uintptr_t va = hw->spmiObsrvr.virt + static_cast<uintptr_t>(pa - hw->spmiObsrvr.physBase);
    *reinterpret_cast<volatile uint32_t *>(va) = cmdVal;
    return 0;
}

static void xnuUdelay(void *rawCtx, uint32_t usec) {
    (void)rawCtx;
    IODelay(usec);
}

static void xnuMsleep(void *rawCtx, uint32_t msec) {
    (void)rawCtx;
    IOSleep(msec);
}

static void xnuDsb(void *rawCtx) {
    (void)rawCtx;
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy\n " ::: "memory");
#endif
}

static void unmapBtOnlyWindows(XnuBtHwContext *hw) {
    unmapWindow(&hw->spmiChnls);
    unmapWindow(&hw->spmiObsrvr);
    unmapWindow(&hw->spmiCore);
    unmapWindow(&hw->tlmm);
    unmapWindow(&hw->smmu);
    unmapWindow(&hw->qupSe6);
    unmapWindow(&hw->qupWrap);
    hw->allowSpmiObsReadCmd = false;
}

static void unmapAllWindows(XnuBtHwContext *hw) {
    unmapBtOnlyWindows(hw);
    unmapWindow(&hw->rpmh);
    unmapWindow(&hw->gcc);
    hw->allowWrites = false;
}

static bool mapCommonWindows(XnuBtHwContext *hw, bool activeMode) {
    const bool keepGpuShared = (__atomic_load_n(&gGpuBridgeRegistered, __ATOMIC_ACQUIRE) != 0u);
    if (keepGpuShared) {
        unmapBtOnlyWindows(hw);
    } else {
        unmapAllWindows(hw);
    }
    if ((!hw->gcc.virt && !mapWindow(TB376FC_BT_GCC_BASE, TB376FC_BT_GCC_SIZE, &hw->gcc)) ||
        !mapWindow(TB376FC_BT_QUP2_WRAPPER_BASE, TB376FC_BT_QUP2_WRAPPER_SIZE, &hw->qupWrap) ||
        !mapWindow(TB376FC_BT_QUP2_SE6_BASE, TB376FC_BT_QUP2_SE6_SIZE, &hw->qupSe6) ||
        !mapWindow(TB376FC_BT_APPS_SMMU_BASE, TB376FC_BT_APPS_SMMU_SIZE, &hw->smmu) ||
        !mapWindow(TB376FC_BT_TLMM_GPIO_BASE, TB376FC_BT_TLMM_GPIO_WINDOW_SIZE, &hw->tlmm) ||
        !mapWindow(TB376FC_BT_SPMI_CORE_BASE, TB376FC_BT_SPMI_CORE_SIZE, &hw->spmiCore) ||
        !mapWindow(TB376FC_BT_SPMI_OBSRVR_BASE, TB376FC_BT_SPMI_OBSRVR_SIZE, &hw->spmiObsrvr)) {
        if (keepGpuShared) {
            unmapBtOnlyWindows(hw);
        } else {
            unmapAllWindows(hw);
        }
        return false;
    }
    if (activeMode) {
        if (!mapWindow(TB376FC_BT_SPMI_CHNLS_BASE, TB376FC_BT_SPMI_CHNLS_SIZE, &hw->spmiChnls) ||
            (!hw->rpmh.virt && !mapWindow(TB376FC_BT_RPMH_RSC_BASE, TB376FC_BT_RPMH_RSC_SIZE, &hw->rpmh))) {
            if (keepGpuShared) {
                unmapBtOnlyWindows(hw);
            } else {
                unmapAllWindows(hw);
            }
            return false;
        }
    }
    if (activeMode || !keepGpuShared) {
        hw->allowWrites = activeMode;
    }
    return true;
}

static void publishProbeTelemetry(const Tb376fcBtProbeResult &res) {
    tb376fc_bt_probe_status = res.status;
    tb376fc_bt_qup_hw_ver = res.geni.qupHwVersion;
    tb376fc_bt_fw_rev = res.geni.fwRevision;
    tb376fc_bt_protocol = res.geni.protocol;
    tb376fc_bt_dma_mode = res.geni.dmaModeEn;
    tb376fc_bt_smmu_bank = (res.smmu.qup2Bank >= 0) ? static_cast<uint32_t>(res.smmu.qup2Bank) : 0xffffffffu;
    tb376fc_bt_smmu_fsr_masked = res.smmu.qup2CbFsrMasked;
    tb376fc_bt_smmu_faults = res.smmu.faultFree ? 0u : 1u;
    tb376fc_bt_spmi_hw_ver = res.spmi.spmiHwVersion;
    tb376fc_bt_spmi_apid = res.spmi.btEnApid;
    tb376fc_bt_en_state = res.spmi.btEnHigh ? 1u : 0u;
}

#include "bt_bridge.inc"
#include "bt_gpu_hook.inc"
#include "bt_hw_verify.inc"

}  // namespace

extern "C" int tb376fc_orne_bt_probe(void) {
    uint32_t probeArg = 0u;
    (void)PE_parse_boot_argn("tb376fc-bt-probe", &probeArg, sizeof(probeArg));
    if (probeArg == 0u) {
        // Fail-closed: refuse any MMIO mapping unless tb376fc-bt-probe is explicitly enabled.
        tb376fc_bt_mode = TB376FC_BT_MODE_OFF;
        tb376fc_bt_probe_status = TB376FC_BT_ERR_DISABLED;
        return TB376FC_BT_ERR_DISABLED;
    }
    tb376fc_bt_mode = TB376FC_BT_MODE_PROBE;
    if (!mapCommonWindows(&gXnuHw, false)) {
        tb376fc_bt_probe_status = TB376FC_BT_ERR_MMIO;
        return TB376FC_BT_ERR_MMIO;
    }
    uint32_t allowObs = 0u;
    (void)PE_parse_boot_argn("tb376fc-bt-probe-spmi-obs", &allowObs, sizeof(allowObs));
    gXnuHw.allowSpmiObsReadCmd = (allowObs == 1u);

    Tb376fcBtMmioOps ops{};
    ops.ctx = &gXnuHw;
    ops.read32 = xnuRead32;
    ops.write32 = nullptr;  // Strictly RO probe: 0 MMIO writes
    ops.spmiObsrvrReadCmd32 = (allowObs == 1u) ? xnuSpmiObsReadCmd32 : nullptr;
    ops.udelay = xnuUdelay;
    ops.msleep = xnuMsleep;
    ops.dsb = xnuDsb;

    Tb376fcBtProbeResult res;
    zeroBytes(&res, sizeof(res));
    const int rc = tb376fcBtProbe(&ops, &res);
    publishProbeTelemetry(res);
    IOLog("[tb376fc-bt] RO probe status=%d qup=0x%08x fw=0x%08x proto=%u dma=0x%x smmu_bank=%d fsr=0x%08x spmi_ver=0x%08x bt_en_apid=%d bt_en=%u\n",
          rc, res.geni.qupHwVersion, res.geni.fwRevision, res.geni.protocol,
          res.geni.dmaModeEn, res.smmu.qup2Bank, res.smmu.qup2CbFsrMasked,
          res.spmi.spmiHwVersion, res.spmi.btEnApid, res.spmi.btEnHigh ? 1u : 0u);
    if (__atomic_load_n(&gGpuBridgeRegistered, __ATOMIC_ACQUIRE) != 0u) {
        unmapBtOnlyWindows(&gXnuHw);
    } else {
        unmapAllWindows(&gXnuHw);
    }
    return rc;
}

extern "C" int tb376fc_orne_bt_start(void) {
    uint32_t probeArg = 0u;
    uint32_t activeArg = 0u;
    uint32_t settingsArg = 0u;
    (void)PE_parse_boot_argn("tb376fc-bt-probe", &probeArg, sizeof(probeArg));
    (void)PE_parse_boot_argn("tb376fc-bt", &activeArg, sizeof(activeArg));
    (void)PE_parse_boot_argn("tb376fc-bt-settings", &settingsArg, sizeof(settingsArg));
    if (settingsArg != 0u && activeArg == 0u) {
        activeArg = 1u;
    }
    const uint32_t mode = tb376fcBtSelectMode(probeArg, activeArg);
    if (mode == TB376FC_BT_MODE_PROBE) {
        // Strictly RO probe takes precedence over tb376fc-bt=1: delegate with 0 MMIO writes.
        tb376fc_bt_start_status = TB376FC_BT_ERR_DISABLED;
        return tb376fc_orne_bt_probe();
    }
    if (mode != TB376FC_BT_MODE_ACTIVE) {
        // Fail-closed OFF default: 0 MMIO maps, 0 hardware touches.
        tb376fc_bt_mode = TB376FC_BT_MODE_OFF;
        tb376fc_bt_start_status = TB376FC_BT_ERR_DISABLED;
        return TB376FC_BT_ERR_DISABLED;
    }
    tb376fc_bt_mode = TB376FC_BT_MODE_ACTIVE;
    if (!mapCommonWindows(&gXnuHw, true)) {
        tb376fc_bt_start_status = TB376FC_BT_ERR_MMIO;
        return TB376FC_BT_ERR_MMIO;
    }
    gXnuHw.allowSpmiObsReadCmd = true;

    Tb376fcBtMmioOps ops{};
    ops.ctx = &gXnuHw;
    ops.read32 = xnuRead32;
    ops.write32 = xnuWrite32;
    ops.spmiObsrvrReadCmd32 = xnuSpmiObsReadCmd32;
    ops.udelay = xnuUdelay;
    ops.msleep = xnuMsleep;
    ops.dsb = xnuDsb;

    Tb376fcBtConfig cfg{};
    tb376fcBtDefaultConfig(&cfg);
    // Defer the 160 ms SPMI BT_EN power-cycle to batch3BtPumpThreadEntry so IOKitBSDInit
    // does not stall synchronously; preserve the fail-closed btEnApid discovery check here.
    cfg.skipSpmiReset = true;
    uint32_t baudArg = 0u;
    if (PE_parse_boot_argn("tb376fc-bt-baud", &baudArg, sizeof(baudArg)) && baudArg != 0u) {
        cfg.operatingBaud = baudArg;
    }

    int rc = tb376fcBtStart(&gXnuCtrl, &ops, &cfg);
    if (rc == TB376FC_BT_OK && gXnuCtrl.btEnApid < 0) {
        rc = TB376FC_BT_ERR_SPMI_APID;
    }
    publishProbeTelemetry(gXnuCtrl.lastProbe);
    tb376fc_bt_start_status = rc;
    tb376fc_bt_baud_rate = gXnuCtrl.currentBaud;
    tb376fc_bt_en_state = gXnuCtrl.btEnAsserted ? 1u : 0u;
    if (rc == TB376FC_BT_OK) {
        __atomic_store_n(&gBtStopRequested, 0u, __ATOMIC_RELEASE);
        publishBtIoRegistry();
        registerDualBtKernControls();
        IOLog("[tb376fc-bt] active start OK baud=%u se_clk=%u bt_en_apid=%d kctl=%u\n",
              gXnuCtrl.currentBaud, gXnuCtrl.currentSeClkHz, gXnuCtrl.btEnApid,
              static_cast<unsigned>(tb376fc_bt_kctl_registered));
        if (__atomic_exchange_n(&gBatch3BtThreadStarted, 1u, __ATOMIC_ACQ_REL) == 0u) {
            thread_t bth = nullptr;
            __atomic_store_n(&gBatch3BtThreadRunning, 1u, __ATOMIC_RELEASE);
            if (kernel_thread_start(batch3BtPumpThreadEntry, &gXnuCtrl, &bth) == KERN_SUCCESS) {
                thread_deallocate(bth);
                IOLog("[tb376fc-bt][fw] spawned persistent 3.2Mbps + RX pump thread\n");
            } else {
                __atomic_store_n(&gBatch3BtThreadRunning, 0u, __ATOMIC_RELEASE);
                __atomic_store_n(&gBatch3BtThreadStarted, 0u, __ATOMIC_RELEASE);
            }
        }
        if (__atomic_exchange_n(&gBatch4VerifyStarted, 1u, __ATOMIC_ACQ_REL) == 0u) {
            thread_t vth = nullptr;
            __atomic_store_n(&gBatch4VerifyRunning, 1u, __ATOMIC_RELEASE);
            if (kernel_thread_start(batch4HwVerifyThreadEntry, reinterpret_cast<void *>(gXnuHw.tlmm.virt), &vth) == KERN_SUCCESS) {
                thread_deallocate(vth);
                IOLog("[tb376fc-bt] spawned Audio-ACF + IOAudio2 + IOGPU verification thread\n");
            } else {
                __atomic_store_n(&gBatch4VerifyRunning, 0u, __ATOMIC_RELEASE);
                __atomic_store_n(&gBatch4VerifyStarted, 0u, __ATOMIC_RELEASE);
            }
        }
    } else {
        IOLog("[tb376fc-bt] active start FAILED rc=%d (quiescing BT; STILL spawning GPU+AES worker!)\n", rc);
        (void)tb376fcBtShutdown(&gXnuCtrl);
        // Unmap BT-only MMIO windows, but KEEP gcc + rpmh + allowWrites + gXnuCtrl.ops mapped
        // so the decoupled Persistent Adreno 825 GPU KMD bridge (Phase C) still brings up GPU!
        unmapBtOnlyWindows(&gXnuHw);
        gXnuCtrl.ops = ops;
        __atomic_store_n(&gBtStopRequested, 0u, __ATOMIC_RELEASE);
        if (__atomic_exchange_n(&gBatch4VerifyStarted, 1u, __ATOMIC_ACQ_REL) == 0u) {
            thread_t vth = nullptr;
            __atomic_store_n(&gBatch4VerifyRunning, 1u, __ATOMIC_RELEASE);
            if (kernel_thread_start(batch4HwVerifyThreadEntry, nullptr, &vth) == KERN_SUCCESS) {
                thread_deallocate(vth);
                IOLog("[tb376fc-bt] spawned decoupled SoftwareAES + IOGPU thread (tlmm=0, BT failed rc=%d)\n", rc);
            } else {
                __atomic_store_n(&gBatch4VerifyRunning, 0u, __ATOMIC_RELEASE);
                __atomic_store_n(&gBatch4VerifyStarted, 0u, __ATOMIC_RELEASE);
            }
        }
    }
    return rc;
}

extern "C" void tb376fc_orne_bt_stop(void) {
    /* Quiesce Skywalk firmware-ready status & TX wakeup callback before stopping workers. */
    __atomic_store_n(&tb376fc_bt_fw_ready, 0u, __ATOMIC_RELEASE);
    tb376fc_bt_skywalk_set_fw_ready(0u, nullptr);
    tb376fc_bt_skywalk_set_tx_wake_cb(nullptr, nullptr);
    __atomic_store_n(&gBtStopRequested, 1u, __ATOMIC_RELEASE);
    tb376fc_bt_notify_wake();

    /* Deregister control/UART kctls first so no new callers enter while workers exit */
    if (gBtKctlRef != nullptr) {
        (void)ctl_deregister(gBtKctlRef);
        gBtKctlRef = nullptr;
    }
    if (gBtStdKctlRef != nullptr) {
        (void)ctl_deregister(gBtStdKctlRef);
        gBtStdKctlRef = nullptr;
    }
    if (gBtCtrlKctlRef != nullptr) {
        (void)ctl_deregister(gBtCtrlKctlRef);
        gBtCtrlKctlRef = nullptr;
    }
    tb376fc_bt_kctl_registered = 0u;

    /* Join pump & HW-verify threads BEFORE shutting down UART or unmapping MMIO! */
    for (uint32_t wait = 0u; wait < 500u; ++wait) {
        const uint32_t r3 = __atomic_load_n(&gBatch3BtThreadRunning, __ATOMIC_ACQUIRE);
        const uint32_t r4 = __atomic_load_n(&gBatch4VerifyRunning, __ATOMIC_ACQUIRE);
        if (r3 == 0u && r4 == 0u) break;
        tb376fc_bt_notify_wake();
        IOSleep(10u);
    }

    const bool bothStopped =
        (__atomic_load_n(&gBatch3BtThreadRunning, __ATOMIC_ACQUIRE) == 0u) &&
        (__atomic_load_n(&gBatch4VerifyRunning, __ATOMIC_ACQUIRE) == 0u);

    if (gBtUdpSock != nullptr) {
        sock_close(gBtUdpSock);
        gBtUdpSock = nullptr;
    }
    tb376fc_bt_hid_stop_services();

    if (gBtUartLock) IOLockLock(gBtUartLock);
    (void)tb376fcBtShutdown(&gXnuCtrl);
    if (gBtUartLock) IOLockUnlock(gBtUartLock);

    if (bothStopped) {
        const bool gpuActive = (__atomic_load_n(&gGpuBridgeRegistered, __ATOMIC_ACQUIRE) != 0u);
        if (gpuActive) {
            /* Persistent Adreno 825 GPU KMD holds live GCC + RPMh bridge references.
             * Preserve gcc + rpmh + allowWrites; unmap BT-only windows safely. */
            unmapBtOnlyWindows(&gXnuHw);
        } else {
            unmapAllWindows(&gXnuHw);
            __atomic_store_n(&gBatch4VerifyStarted, 0u, __ATOMIC_RELEASE);
        }
        __atomic_store_n(&gBatch3BtThreadStarted, 0u, __ATOMIC_RELEASE);
    } else {
        IOLog("[tb376fc-bt] WARN: stop timeout waiting for worker join (keeping MMIO mapped)\n");
    }
    __atomic_store_n(&tb376fc_bt_fw_ready, 0u, __ATOMIC_RELEASE);
    tb376fc_bt_mode = TB376FC_BT_MODE_OFF;
}

extern "C" int tb376fc_orne_bt_boot_entry(void) {
    uint32_t probeArg = 0u;
    uint32_t activeArg = 0u;
    uint32_t settingsArg = 0u;
    (void)PE_parse_boot_argn("tb376fc-bt-probe", &probeArg, sizeof(probeArg));
    (void)PE_parse_boot_argn("tb376fc-bt", &activeArg, sizeof(activeArg));
    (void)PE_parse_boot_argn("tb376fc-bt-settings", &settingsArg, sizeof(settingsArg));
    if (settingsArg != 0u && activeArg == 0u) {
        activeArg = 1u;
    }
    const uint32_t mode = tb376fcBtSelectMode(probeArg, activeArg);
    tb376fc_bt_mode = mode;
    if (mode == TB376FC_BT_MODE_PROBE) {
        return tb376fc_orne_bt_probe();
    }
    if (mode == TB376FC_BT_MODE_ACTIVE) {
        return tb376fc_orne_bt_start();
    }
    // Fail-closed OFF default
    tb376fc_bt_probe_status = TB376FC_BT_ERR_DISABLED;
    tb376fc_bt_start_status = TB376FC_BT_ERR_DISABLED;
    return TB376FC_BT_ERR_DISABLED;
}

#else

extern "C" int tb376fc_orne_bt_probe(void) { return TB376FC_BT_ERR_DISABLED; }
extern "C" int tb376fc_orne_bt_start(void) { return TB376FC_BT_ERR_DISABLED; }
extern "C" void tb376fc_orne_bt_stop(void) {}
extern "C" int tb376fc_orne_bt_boot_entry(void) { return TB376FC_BT_ERR_DISABLED; }

#endif  // !TB376FC_BT_HOST_TEST
