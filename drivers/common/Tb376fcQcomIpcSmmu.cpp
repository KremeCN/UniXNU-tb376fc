// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735 / TUNAP)
// Shared Qualcomm IPC (RPMh/SMEM/GLINK/IPCC) & 32-bit Stage-1 SMMU Foundation
#define TB376FC_RPMH_DRV2_LOCK_STRONG_DECL 1
#include "Tb376fcQcomIpcSmmu.h"

#if !defined(TB376FC_IPC2_HOST_TEST) || !TB376FC_IPC2_HOST_TEST
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <libkern/OSAtomic.h>
#include <pexpert/pexpert.h>
#else
#include <pthread.h>
#endif

extern "C" {
volatile int tb376fc_ipc2_probe_status = TB376FC_IPC2_ERR_NOT_READY;
volatile uint32_t tb376fc_ipc2_mode = static_cast<uint32_t>(TB376FC_IPC2_MODE_OFF);
volatile uint32_t tb376fc_ipc2_ipcc_version = 0u;
volatile uint32_t tb376fc_ipc2_smem_ptable_entries = 0u;
volatile uint32_t tb376fc_ipc2_smem_part_mask = 0u;
volatile uint32_t tb376fc_ipc2_smmu_fault_mask = 0u;
volatile uint32_t tb376fc_ipc2_blocked_writes = 0u;
}

namespace {

static inline void ipc2FullBarrier(void) {
#if (!defined(TB376FC_IPC2_HOST_TEST) || !TB376FC_IPC2_HOST_TEST) && (defined(__arm64__) || defined(__aarch64__))
    __asm__ volatile("dsb sy" ::: "memory");
#else
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
}

static inline void zeroMem(void *dst, size_t n) {
    volatile uint8_t *p = static_cast<volatile uint8_t *>(dst);
    for (size_t i = 0u; i < n; ++i) {
        p[i] = 0u;
    }
    __asm__ volatile("" ::: "memory");
}

static inline void copyMem(void *dst, const void *src, size_t n) {
    volatile uint8_t *d = static_cast<volatile uint8_t *>(dst);
    const volatile uint8_t *s = static_cast<const volatile uint8_t *>(src);
    for (size_t i = 0u; i < n; ++i) {
        d[i] = s[i];
    }
    __asm__ volatile("" ::: "memory");
}

static inline uint16_t rdLe16(const volatile void *raw) {
    const volatile uint8_t *p = static_cast<const volatile uint8_t *>(raw);
    const uint16_t b0 = p[0];
    const uint16_t b1 = p[1];
    return static_cast<uint16_t>(b0 | static_cast<uint16_t>(b1 << 8));
}

static inline uint32_t rdLe32(const volatile void *raw) {
    const volatile uint8_t *p = static_cast<const volatile uint8_t *>(raw);
    const uint32_t b0 = p[0];
    const uint32_t b1 = p[1];
    const uint32_t b2 = p[2];
    const uint32_t b3 = p[3];
    return b0 | (b1 << 8) | (b2 << 16) | (b3 << 24);
}

static inline uint64_t rdLe64(const volatile void *raw) {
    const volatile uint8_t *p = static_cast<const volatile uint8_t *>(raw);
    return static_cast<uint64_t>(rdLe32(p)) |
           (static_cast<uint64_t>(rdLe32(p + 4u)) << 32);
}

static inline void wrLe16(volatile void *raw, uint16_t v) {
    volatile uint8_t *p = static_cast<volatile uint8_t *>(raw);
    p[0] = static_cast<uint8_t>(v & 0xffu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xffu);
}

static inline void wrLe32(volatile void *raw, uint32_t v) {
    volatile uint8_t *p = static_cast<volatile uint8_t *>(raw);
    p[0] = static_cast<uint8_t>(v & 0xffu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xffu);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xffu);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xffu);
}

static inline bool rangesOverlap(uint64_t a0, uint64_t a1, uint64_t b0, uint64_t b1) {
    return (a0 < b1) && (b0 < a1);
}

static inline bool isArgDelim(char c) {
    return c == '\0' || c == ' ' || c == '\t' || c == '\r' || c == '\n';
}

static bool hasBootArgOne(const char *args, const char *key) {
    if (!args || !key || key[0] == '\0') {
        return false;
    }
    size_t klen = 0u;
    while (key[klen] != '\0') {
        ++klen;
    }
    for (size_t i = 0u; args[i] != '\0'; ++i) {
        if (i > 0u && !isArgDelim(args[i - 1u])) {
            continue;
        }
        bool match = true;
        for (size_t k = 0u; k < klen; ++k) {
            if (args[i + k] != key[k]) {
                match = false;
                break;
            }
        }
        if (!match || args[i + klen] != '=') {
            continue;
        }
        const char *val = args + i + klen + 1u;
        if (val[0] == '1' && isArgDelim(val[1])) {
            return true;
        }
        if (val[0] == '0' && (val[1] == 'x' || val[1] == 'X') &&
            val[2] == '1' && isArgDelim(val[3])) {
            return true;
        }
    }
    return false;
}

static inline int mmioRead32(const Tb376fcIpc2MmioOps *ops, uint64_t pa, uint32_t *outVal) {
    if (!ops || !ops->read32 || !outVal) {
        return TB376FC_IPC2_ERR_ARG;
    }
    if (tb376fc_ipc2_is_forbidden_pa(pa, 4ull)) {
        return TB376FC_IPC2_ERR_FORBIDDEN_PA;
    }
    return (ops->read32(ops->ctx, pa, outVal) == 0) ? TB376FC_IPC2_OK : TB376FC_IPC2_ERR_MMIO;
}

static inline int mmioWrite32(const Tb376fcIpc2MmioOps *ops, uint64_t pa, uint32_t val) {
    if (!ops || !ops->read32) {
        return TB376FC_IPC2_ERR_ARG;
    }
    if (!ops->write32) {
        return TB376FC_IPC2_ERR_READONLY;
    }
    if (tb376fc_ipc2_is_forbidden_pa(pa, 4ull)) {
        return TB376FC_IPC2_ERR_FORBIDDEN_PA;
    }
    return (ops->write32(ops->ctx, pa, val) == 0) ? TB376FC_IPC2_OK : TB376FC_IPC2_ERR_MMIO;
}

static inline void mmioDsb(const Tb376fcIpc2MmioOps *ops) {
    if (ops && ops->dsb) {
        ops->dsb(ops->ctx);
    }
}

static inline void mmioUdelay(const Tb376fcIpc2MmioOps *ops, uint32_t us) {
    if (ops && ops->udelay) {
        ops->udelay(ops->ctx, us);
    }
}

}  // namespace

// ============================================================================
// 1. Silicon Memory & Boot-Arg Guards
// ============================================================================

extern "C" bool tb376fc_ipc2_is_forbidden_pa(uint64_t pa, uint64_t size) {
    if (size == 0ull) {
        return false;
    }
    if (pa > UINT64_MAX - size) {
        return true;
    }
    const uint64_t end = pa + size;
    if (rangesOverlap(pa, end, TB376FC_IPC2_FORBID_DISP_RDUMP_START, TB376FC_IPC2_FORBID_DISP_RDUMP_END)) {
        return true;
    }
    if (rangesOverlap(pa, end, TB376FC_IPC2_FORBID_HIGH_RESV_START, TB376FC_IPC2_FORBID_HIGH_RESV_END)) {
        return true;
    }
    return false;
}

extern "C" bool tb376fc_ipc2_is_valid_dma36_pa(uint64_t pa, uint64_t size) {
    if (size == 0ull || pa == 0ull) {
        return false;
    }
    if (tb376fc_ipc2_is_forbidden_pa(pa, size)) {
        return false;
    }
    return (pa + size) <= TB376FC_IPC2_PA_36BIT_LIMIT;
}

extern "C" bool tb376fc_ipc2_is_m6_high_dram_pa(uint64_t pa, uint64_t size) {
    if (size == 0ull || pa > UINT64_MAX - size) {
        return false;
    }
    if (tb376fc_ipc2_is_forbidden_pa(pa, size)) {
        return false;
    }
    return pa >= TB376FC_IPC2_M6_HIGH_DRAM_START &&
           (pa + size) <= TB376FC_IPC2_M6_HIGH_DRAM_END;
}

extern "C" Tb376fcIpc2Mode tb376fc_ipc2_resolve_boot_mode(const char *boot_args) {
    // Strict RO probe precedence: tb376fc-ipc2-probe=1 ALWAYS overrides tb376fc-ipc2=1.
    if (hasBootArgOne(boot_args, "tb376fc-ipc2-probe")) {
        return TB376FC_IPC2_MODE_PROBE;
    }
    if (hasBootArgOne(boot_args, "tb376fc-ipc2")) {
        return TB376FC_IPC2_MODE_ACTIVE;
    }
    return TB376FC_IPC2_MODE_OFF;
}

extern "C" int tb376fc_ipc2_validate_slot(const char *slot_tag) {
    if (!slot_tag) {
        return TB376FC_IPC2_ERR_SLOT_MISMATCH;
    }
    if (slot_tag[0] == '_' && slot_tag[1] == 'b' && slot_tag[2] == '\0') {
        return TB376FC_IPC2_OK;
    }
    return TB376FC_IPC2_ERR_SLOT_MISMATCH;
}

// ============================================================================
// 2. Generic TrustZone PAS Loader (ELF32/ELF64 .mdt+.bXX & .mbn + SMC64 SiP)
// ============================================================================

namespace {

static const Tb376fcIpc2PasPreset kPasPresets[] = {
    { TB376FC_IPC2_PAS_ID_ADSP, TB376FC_IPC2_PAS_ID_ADSP_DTB, "adsp",
      TB376FC_IPC2_CARVEOUT_ADSP_PA, TB376FC_IPC2_CARVEOUT_ADSP_SIZE, true },
    { TB376FC_IPC2_PAS_ID_ADSP_DTB, 0u, "adsp_dtb",
      TB376FC_IPC2_CARVEOUT_ADSP_DTB_PA, TB376FC_IPC2_CARVEOUT_ADSP_DTB_SIZE, true },
    { TB376FC_IPC2_PAS_ID_WPSS, 0u, "wpss",
      TB376FC_IPC2_CARVEOUT_WPSS_PA, TB376FC_IPC2_CARVEOUT_WPSS_SIZE, true },
    { TB376FC_IPC2_PAS_ID_GPU_ZAP, 0u, "gpu_zap",
      TB376FC_IPC2_CARVEOUT_GPU_ZAP_PA, TB376FC_IPC2_CARVEOUT_GPU_ZAP_SIZE, false },
    { TB376FC_IPC2_PAS_ID_MPSS, 0u, "mpss", 0ull, 0ull, true },
    { TB376FC_IPC2_PAS_ID_CDSP, 0u, "cdsp", 0ull, 0ull, true }
};

static int invokePasSmc(
    const Tb376fcIpc2SmcOps *smc,
    bool isMutating,
    uint32_t svc,
    uint32_t cmd,
    uint32_t arginfo,
    uint64_t a0,
    uint64_t a1,
    uint64_t a2,
    uint64_t a3,
    Tb376fcIpc2SmcResp *outResp) {
    if (!smc || !smc->call || !outResp) {
        return TB376FC_IPC2_ERR_ARG;
    }
    if (isMutating && !smc->allow_mutating) {
        return TB376FC_IPC2_ERR_READONLY;
    }

    const uint32_t baseFid = TB376FC_IPC2_SCM_MAKE_FID(!smc->use_yielding_fid, svc, cmd);
    Tb376fcIpc2SmcReq curReq;
    zeroMem(&curReq, sizeof(curReq));
    curReq.fid = baseFid;
    curReq.arginfo = arginfo;
    curReq.args[0] = a0;
    curReq.args[1] = a1;
    curReq.args[2] = a2;
    curReq.args[3] = a3;
    curReq.session_id = 0ull;

    for (uint32_t attempt = 0u; attempt < TB376FC_IPC2_SCM_MAX_RETRIES; ++attempt) {
        zeroMem(outResp, sizeof(*outResp));
        const int rc = smc->call(smc->ctx, &curReq, outResp);
        if (rc != 0) {
            return TB376FC_IPC2_ERR_SMC;
        }
        if (outResp->status == TB376FC_IPC2_SCM_RET_OK) {
            return TB376FC_IPC2_OK;
        }
        if (outResp->status == TB376FC_IPC2_SCM_RET_INTERRUPTED) {
            curReq.session_id = outResp->session_id;
            continue;
        }
        if (outResp->status == TB376FC_IPC2_SCM_RET_WAITQ_SLEEP ||
            outResp->status == TB376FC_IPC2_SCM_RET_WAITQ_ACK) {
            const bool isSleep = (outResp->status == TB376FC_IPC2_SCM_RET_WAITQ_SLEEP);
            if (smc->udelay) {
                smc->udelay(smc->ctx, 1000u);
            }
            zeroMem(&curReq, sizeof(curReq));
            curReq.fid = isSleep ? TB376FC_IPC2_SCM_FID_WQ_RESUME : TB376FC_IPC2_SCM_FID_WQ_ACK;
            curReq.arginfo = TB376FC_IPC2_SCM_ARGINFO_1(TB376FC_IPC2_SCM_ARG_VAL);
            curReq.args[0] = isSleep ? outResp->ret[1] : outResp->ret[0];
            curReq.session_id = outResp->session_id;
            continue;
        }
        if (outResp->status == TB376FC_IPC2_SCM_RET_EBUSY ||
            outResp->status == TB376FC_IPC2_SCM_RET_V2_EBUSY) {
            if (smc->udelay) {
                smc->udelay(smc->ctx, 5000u);
            }
            if (curReq.fid != TB376FC_IPC2_SCM_FID_WQ_RESUME &&
                curReq.fid != TB376FC_IPC2_SCM_FID_WQ_ACK) {
                curReq.fid = baseFid;
                curReq.arginfo = arginfo;
                curReq.args[0] = a0;
                curReq.args[1] = a1;
                curReq.args[2] = a2;
                curReq.args[3] = a3;
                curReq.session_id = 0ull;
            }
            continue;
        }
        return TB376FC_IPC2_ERR_SMC;
    }
    return TB376FC_IPC2_ERR_TIMEOUT;
}

}  // namespace

extern "C" int tb376fc_ipc2_pas_get_preset(uint32_t pas_id, Tb376fcIpc2PasPreset *out_preset) {
    if (!out_preset) {
        return TB376FC_IPC2_ERR_ARG;
    }
    zeroMem(out_preset, sizeof(*out_preset));
    for (size_t i = 0u; i < sizeof(kPasPresets) / sizeof(kPasPresets[0]); ++i) {
        if (kPasPresets[i].pas_id == pas_id) {
            *out_preset = kPasPresets[i];
            return TB376FC_IPC2_OK;
        }
    }
    return TB376FC_IPC2_ERR_NOT_FOUND;
}

extern "C" int tb376fc_ipc2_pas_parse_elf(
    const void *buf,
    size_t len,
    Tb376fcIpc2PasImage *out_img) {
    if (!buf || !out_img || len < 52u) {
        return TB376FC_IPC2_ERR_ARG;
    }
    zeroMem(out_img, sizeof(*out_img));
    out_img->hash_seg_index = -1;

    const uint8_t *b = static_cast<const uint8_t *>(buf);
    if (b[0] != 0x7fu || b[1] != 'E' || b[2] != 'L' || b[3] != 'F') {
        return TB376FC_IPC2_ERR_FORMAT;
    }
    const uint8_t elfClass = b[4];
    const uint8_t elfData = b[5];
    const uint8_t elfVer = b[6];
    if ((elfClass != 1u && elfClass != 2u) || elfData != 1u || elfVer != 1u) {
        return TB376FC_IPC2_ERR_FORMAT;
    }

    uint16_t eType = 0u;
    uint16_t eMachine = 0u;
    uint64_t eEntry = 0ull;
    uint64_t ePhoff = 0ull;
    uint16_t eEhsize = 0u;
    uint16_t ePhentsize = 0u;
    uint16_t ePhnum = 0u;

    if (elfClass == 1u) {
        eType = rdLe16(b + 16u);
        eMachine = rdLe16(b + 18u);
        eEntry = rdLe32(b + 24u);
        ePhoff = rdLe32(b + 28u);
        eEhsize = rdLe16(b + 40u);
        ePhentsize = rdLe16(b + 42u);
        ePhnum = rdLe16(b + 44u);
        if (eEhsize < 52u || ePhentsize < 32u) {
            return TB376FC_IPC2_ERR_FORMAT;
        }
    } else {
        if (len < 64u) {
            return TB376FC_IPC2_ERR_BOUNDS;
        }
        eType = rdLe16(b + 16u);
        eMachine = rdLe16(b + 18u);
        eEntry = rdLe64(b + 24u);
        ePhoff = rdLe64(b + 32u);
        eEhsize = rdLe16(b + 52u);
        ePhentsize = rdLe16(b + 54u);
        ePhnum = rdLe16(b + 56u);
        if (eEhsize < 64u || ePhentsize < 56u) {
            return TB376FC_IPC2_ERR_FORMAT;
        }
    }

    if (eType != 2u || ePhnum == 0u || ePhnum > TB376FC_IPC2_PAS_MAX_PHDRS) {
        return TB376FC_IPC2_ERR_FORMAT;
    }
    const uint64_t phTableBytes = static_cast<uint64_t>(ePhnum) * static_cast<uint64_t>(ePhentsize);
    if (ePhoff > len || phTableBytes > static_cast<uint64_t>(len) - ePhoff) {
        return TB376FC_IPC2_ERR_BOUNDS;
    }

    out_img->elf_class = elfClass;
    out_img->e_type = eType;
    out_img->e_machine = eMachine;
    out_img->e_entry = eEntry;
    out_img->phdr_count = ePhnum;
    out_img->ehdr_bytes = ePhoff + phTableBytes;

    uint64_t minPa = UINT64_MAX;
    uint64_t maxPa = 0ull;
    uint64_t maxPaAligned = 0ull;
    uint64_t maxAlign = 0x1000ull;
    bool reloc = false;
    bool allLoadableInBuf = true;

    for (uint16_t i = 0u; i < ePhnum; ++i) {
        const uint8_t *ph = b + ePhoff + static_cast<size_t>(i) * static_cast<size_t>(ePhentsize);
        Tb376fcIpc2PasSegment *seg = &out_img->segments[i];
        seg->index = i;
        if (elfClass == 1u) {
            seg->p_type = rdLe32(ph + 0u);
            seg->p_offset = rdLe32(ph + 4u);
            seg->p_vaddr = rdLe32(ph + 8u);
            seg->p_paddr = rdLe32(ph + 12u);
            seg->p_filesz = rdLe32(ph + 16u);
            seg->p_memsz = rdLe32(ph + 20u);
            seg->p_flags = rdLe32(ph + 24u);
            seg->p_align = rdLe32(ph + 28u);
        } else {
            seg->p_type = rdLe32(ph + 0u);
            seg->p_flags = rdLe32(ph + 4u);
            seg->p_offset = rdLe64(ph + 8u);
            seg->p_vaddr = rdLe64(ph + 16u);
            seg->p_paddr = rdLe64(ph + 24u);
            seg->p_filesz = rdLe64(ph + 32u);
            seg->p_memsz = rdLe64(ph + 40u);
            seg->p_align = rdLe64(ph + 48u);
        }

        const uint32_t qType = seg->p_flags & TB376FC_IPC2_QCOM_MDT_TYPE_MASK;
        seg->is_hash = (qType == TB376FC_IPC2_QCOM_MDT_TYPE_HASH);
        seg->is_relocatable = (seg->p_flags & TB376FC_IPC2_QCOM_MDT_RELOCATABLE) != 0u;
        seg->loadable = (seg->p_type == TB376FC_IPC2_ELF_PT_LOAD) && !seg->is_hash && (seg->p_memsz > 0ull);

        if (i == 0u && !seg->loadable && !seg->is_hash && seg->p_offset == 0ull &&
            seg->p_filesz >= out_img->ehdr_bytes && seg->p_filesz <= static_cast<uint64_t>(len)) {
            out_img->ehdr_bytes = seg->p_filesz;
        }

        if (seg->is_hash) {
            if (out_img->hash_seg_index >= 0) {
                return TB376FC_IPC2_ERR_FORMAT;
            }
            out_img->hash_seg_index = static_cast<int32_t>(i);
            out_img->hash_bytes = seg->p_filesz;
        }

        if (seg->loadable) {
            if (seg->p_filesz > seg->p_memsz || seg->p_paddr > UINT64_MAX - seg->p_memsz) {
                return TB376FC_IPC2_ERR_OVERFLOW;
            }
            if (seg->p_paddr < minPa) {
                minPa = seg->p_paddr;
            }
            const uint64_t segEnd = seg->p_paddr + seg->p_memsz;
            if (segEnd > maxPa) {
                maxPa = segEnd;
            }
            if (segEnd > UINT64_MAX - 0xfffull) {
                return TB376FC_IPC2_ERR_OVERFLOW;
            }
            const uint64_t segEnd4K = (segEnd + 0xfffull) & ~UINT64_C(0xfff);
            if (segEnd4K > maxPaAligned) {
                maxPaAligned = segEnd4K;
            }
            if (seg->p_align > maxAlign) {
                maxAlign = seg->p_align;
            }
            if (seg->is_relocatable) {
                reloc = true;
            }
            if (seg->p_filesz > 0ull) {
                if (seg->p_offset < out_img->ehdr_bytes ||
                    seg->p_offset > static_cast<uint64_t>(len) ||
                    seg->p_filesz > static_cast<uint64_t>(len) - seg->p_offset) {
                    allLoadableInBuf = false;
                }
            }
            out_img->loadable_count += 1u;
        }
    }

    if (out_img->loadable_count == 0u || minPa >= maxPa) {
        return TB376FC_IPC2_ERR_FORMAT;
    }

    out_img->min_paddr = minPa;
    out_img->max_paddr = maxPa;
    out_img->max_paddr_aligned = maxPaAligned;
    out_img->mem_span = maxPa - minPa;
    out_img->mem_span_aligned = maxPaAligned - minPa;
    out_img->max_align = maxAlign;
    out_img->relocatable = reloc;
    if (out_img->hash_bytes > UINT64_MAX - out_img->ehdr_bytes) {
        return TB376FC_IPC2_ERR_OVERFLOW;
    }
    out_img->metadata_bytes = out_img->ehdr_bytes + out_img->hash_bytes;

    // Classify split .mdt vs monolithic .mbn (exact mdt_loader.ko semantics)
    const uint64_t bufLen64 = static_cast<uint64_t>(len);
    bool hashInMonolithic = true;
    if (out_img->hash_seg_index >= 0) {
        const Tb376fcIpc2PasSegment *hs = &out_img->segments[out_img->hash_seg_index];
        if (hs->p_offset < out_img->ehdr_bytes ||
            hs->p_offset > bufLen64 ||
            hs->p_filesz > bufLen64 - hs->p_offset) {
            hashInMonolithic = false;
        }
    }

    if (allLoadableInBuf && hashInMonolithic &&
        !(out_img->hash_seg_index >= 0 && bufLen64 == out_img->metadata_bytes)) {
        out_img->layout = TB376FC_IPC2_FW_LAYOUT_MONOLITHIC_MBN;
        if (out_img->hash_seg_index >= 0) {
            out_img->hash_offset_in_buf = out_img->segments[out_img->hash_seg_index].p_offset;
            out_img->has_embedded_hash = true;
        }
    } else {
        out_img->layout = TB376FC_IPC2_FW_LAYOUT_SPLIT_MDT;
        if (out_img->hash_seg_index >= 0 && bufLen64 == out_img->metadata_bytes) {
            out_img->hash_offset_in_buf = out_img->ehdr_bytes;
            out_img->has_embedded_hash = true;
        }
    }

    return TB376FC_IPC2_OK;
}

extern "C" int tb376fc_ipc2_pas_extract_metadata(
    const Tb376fcIpc2PasImage *img,
    const void *fw_buf,
    size_t fw_len,
    Tb376fcIpc2ReadSegFn read_seg,
    void *read_seg_ctx,
    void *meta_out,
    size_t meta_cap,
    size_t *out_meta_len) {
    if (out_meta_len) {
        *out_meta_len = 0u;
    }
    if (!img || !fw_buf || !meta_out || img->ehdr_bytes == 0ull) {
        return TB376FC_IPC2_ERR_ARG;
    }
    if (img->hash_bytes > UINT64_MAX - img->ehdr_bytes) {
        return TB376FC_IPC2_ERR_OVERFLOW;
    }
    const uint64_t requiredMeta = img->ehdr_bytes + ((img->hash_seg_index >= 0) ? img->hash_bytes : 0ull);
    if (img->ehdr_bytes > fw_len ||
        requiredMeta > meta_cap ||
        img->metadata_bytes > meta_cap ||
        img->metadata_bytes < requiredMeta) {
        return TB376FC_IPC2_ERR_BOUNDS;
    }

    const uint8_t *src = static_cast<const uint8_t *>(fw_buf);
    uint8_t *dst = static_cast<uint8_t *>(meta_out);
    copyMem(dst, src, static_cast<size_t>(img->ehdr_bytes));

    if (img->hash_seg_index >= 0 && img->hash_bytes > 0ull) {
        uint8_t *hashDst = dst + static_cast<size_t>(img->ehdr_bytes);
        if (img->has_embedded_hash) {
            if (img->hash_offset_in_buf > fw_len ||
                img->hash_bytes > static_cast<uint64_t>(fw_len) - img->hash_offset_in_buf) {
                return TB376FC_IPC2_ERR_BOUNDS;
            }
            copyMem(hashDst, src + static_cast<size_t>(img->hash_offset_in_buf),
                    static_cast<size_t>(img->hash_bytes));
        } else {
            if (!read_seg) {
                return TB376FC_IPC2_ERR_ARG;
            }
            size_t got = 0u;
            const int rc = read_seg(
                read_seg_ctx,
                static_cast<uint32_t>(img->hash_seg_index),
                hashDst,
                static_cast<size_t>(img->hash_bytes),
                &got);
            if (rc != TB376FC_IPC2_OK || got != static_cast<size_t>(img->hash_bytes)) {
                return (rc != TB376FC_IPC2_OK) ? rc : TB376FC_IPC2_ERR_BOUNDS;
            }
        }
    }

    if (out_meta_len) {
        *out_meta_len = static_cast<size_t>(img->metadata_bytes);
    }
    return TB376FC_IPC2_OK;
}

extern "C" int tb376fc_ipc2_pas_verify_split_b00_hash(
    const Tb376fcIpc2PasImage *img,
    const void *mdt_buf,
    size_t mdt_len,
    const void *b00_buf,
    size_t b00_len,
    const void *hash_seg_buf,
    size_t hash_seg_len) {
    if (!img || !mdt_buf || !b00_buf || !hash_seg_buf) {
        return TB376FC_IPC2_ERR_ARG;
    }
    if (img->layout != TB376FC_IPC2_FW_LAYOUT_SPLIT_MDT || !img->has_embedded_hash || img->hash_seg_index < 0) {
        return TB376FC_IPC2_ERR_FORMAT;
    }
    if (b00_len != img->ehdr_bytes || hash_seg_len != img->hash_bytes || mdt_len != img->metadata_bytes) {
        return TB376FC_IPC2_ERR_SLOT_MISMATCH;
    }
    const uint8_t *m = static_cast<const uint8_t *>(mdt_buf);
    const uint8_t *b0 = static_cast<const uint8_t *>(b00_buf);
    const uint8_t *hs = static_cast<const uint8_t *>(hash_seg_buf);
    for (size_t i = 0u; i < b00_len; ++i) {
        if (m[i] != b0[i]) {
            return TB376FC_IPC2_ERR_SLOT_MISMATCH;
        }
    }
    for (size_t i = 0u; i < hash_seg_len; ++i) {
        if (m[img->hash_offset_in_buf + i] != hs[i]) {
            return TB376FC_IPC2_ERR_SLOT_MISMATCH;
        }
    }
    return TB376FC_IPC2_OK;
}

extern "C" int tb376fc_ipc2_pas_validate_carveout(
    const Tb376fcIpc2PasImage *img,
    uint64_t carveout_pa,
    uint64_t carveout_size,
    uint64_t *out_reloc_pa) {
    if (out_reloc_pa) {
        *out_reloc_pa = 0ull;
    }
    if (!img || img->loadable_count == 0u || carveout_pa == 0ull || carveout_size == 0ull) {
        return TB376FC_IPC2_ERR_ARG;
    }
    if (!tb376fc_ipc2_is_valid_dma36_pa(carveout_pa, carveout_size)) {
        return tb376fc_ipc2_is_forbidden_pa(carveout_pa, carveout_size)
            ? TB376FC_IPC2_ERR_FORBIDDEN_PA
            : TB376FC_IPC2_ERR_BOUNDS;
    }
    if (img->mem_span == 0ull || img->mem_span > carveout_size) {
        return TB376FC_IPC2_ERR_BOUNDS;
    }
    if (!img->relocatable) {
        if (img->min_paddr < carveout_pa || img->max_paddr > carveout_pa + carveout_size) {
            return TB376FC_IPC2_ERR_BOUNDS;
        }
        if (out_reloc_pa) {
            *out_reloc_pa = carveout_pa;
        }
    } else {
        if (out_reloc_pa) {
            *out_reloc_pa = carveout_pa;
        }
    }
    return TB376FC_IPC2_OK;
}

extern "C" int tb376fc_ipc2_pas_load_segments(
    const Tb376fcIpc2PasImage *img,
    const char *slot_tag,
    const void *fw_buf,
    size_t fw_len,
    Tb376fcIpc2ReadSegFn read_seg,
    void *read_seg_ctx,
    void *carveout_va,
    uint64_t carveout_pa,
    uint64_t carveout_size,
    const Tb376fcIpc2MmioOps *mmio_ops,
    uint32_t *out_loaded_segments) {
    if (out_loaded_segments) {
        *out_loaded_segments = 0u;
    }
    if (!img || !carveout_va) {
        return TB376FC_IPC2_ERR_ARG;
    }
    if (slot_tag != nullptr) {
        const int sRc = tb376fc_ipc2_validate_slot(slot_tag);
        if (sRc != TB376FC_IPC2_OK) {
            return sRc;
        }
    } else if (img->layout == TB376FC_IPC2_FW_LAYOUT_SPLIT_MDT) {
        // Split .mdt images on TB376FC come from sloted modem_b; require explicit "_b" tag!
        return TB376FC_IPC2_ERR_SLOT_MISMATCH;
    }

    uint64_t relocBasePa = 0ull;
    int rc = tb376fc_ipc2_pas_validate_carveout(img, carveout_pa, carveout_size, &relocBasePa);
    if (rc != TB376FC_IPC2_OK) {
        return rc;
    }
    if (img->layout == TB376FC_IPC2_FW_LAYOUT_MONOLITHIC_MBN && !fw_buf) {
        return TB376FC_IPC2_ERR_ARG;
    }
    if (img->layout == TB376FC_IPC2_FW_LAYOUT_SPLIT_MDT && !read_seg) {
        return TB376FC_IPC2_ERR_ARG;
    }

    uint8_t *dstBase = static_cast<uint8_t *>(carveout_va);
    const uint8_t *srcBase = static_cast<const uint8_t *>(fw_buf);
    uint32_t loaded = 0u;

    for (uint32_t i = 0u; i < img->phdr_count; ++i) {
        const Tb376fcIpc2PasSegment *seg = &img->segments[i];
        if (!seg->loadable) {
            continue;
        }
        const uint64_t relOff = img->relocatable
            ? (seg->p_paddr - img->min_paddr)
            : (seg->p_paddr - carveout_pa);
        if (relOff > carveout_size || seg->p_memsz > carveout_size - relOff) {
            return TB376FC_IPC2_ERR_BOUNDS;
        }
        uint8_t *segDst = dstBase + static_cast<size_t>(relOff);
        if (seg->p_filesz > 0ull) {
            if (img->layout == TB376FC_IPC2_FW_LAYOUT_MONOLITHIC_MBN) {
                if (seg->p_offset > fw_len ||
                    seg->p_filesz > static_cast<uint64_t>(fw_len) - seg->p_offset) {
                    return TB376FC_IPC2_ERR_BOUNDS;
                }
                copyMem(segDst, srcBase + static_cast<size_t>(seg->p_offset),
                        static_cast<size_t>(seg->p_filesz));
            } else {
                size_t got = 0u;
                rc = read_seg(read_seg_ctx, seg->index, segDst,
                              static_cast<size_t>(seg->p_filesz), &got);
                if (rc != TB376FC_IPC2_OK) {
                    return rc;
                }
                if (got != static_cast<size_t>(seg->p_filesz)) {
                    return TB376FC_IPC2_ERR_BOUNDS;
                }
            }
        }
        if (seg->p_memsz > seg->p_filesz) {
            zeroMem(segDst + static_cast<size_t>(seg->p_filesz),
                    static_cast<size_t>(seg->p_memsz - seg->p_filesz));
        }
        if (mmio_ops && mmio_ops->cache_clean && seg->p_memsz > 0ull) {
            mmio_ops->cache_clean(
                mmio_ops->ctx, segDst, relocBasePa + relOff,
                static_cast<size_t>(seg->p_memsz));
        }
        loaded += 1u;
    }

    ipc2FullBarrier();
    mmioDsb(mmio_ops);

    if (out_loaded_segments) {
        *out_loaded_segments = loaded;
    }
    return TB376FC_IPC2_OK;
}

extern "C" int tb376fc_ipc2_pas_call_available(
    const Tb376fcIpc2SmcOps *smc,
    uint32_t fid,
    bool *out_avail) {
    if (!smc || !out_avail) {
        return TB376FC_IPC2_ERR_ARG;
    }
    *out_avail = false;
    Tb376fcIpc2SmcResp resp;
    const int rc = invokePasSmc(
        smc, false, TB376FC_IPC2_SCM_SVC_INFO, TB376FC_IPC2_SCM_CMD_IS_CALL_AVAIL,
        TB376FC_IPC2_SCM_ARGINFO_1(TB376FC_IPC2_SCM_ARG_VAL),
        static_cast<uint64_t>(fid), 0ull, 0ull, 0ull, &resp);
    if (rc != TB376FC_IPC2_OK) {
        return rc;
    }
    *out_avail = (resp.ret[0] != 0ull);
    return TB376FC_IPC2_OK;
}

extern "C" int tb376fc_ipc2_pas_is_supported(
    const Tb376fcIpc2SmcOps *smc,
    uint32_t pas_id,
    bool *out_supported) {
    if (!smc || !out_supported || pas_id == 0u || pas_id > 64u) {
        return TB376FC_IPC2_ERR_ARG;
    }
    *out_supported = false;
    Tb376fcIpc2SmcResp resp;
    const int rc = invokePasSmc(
        smc, false, TB376FC_IPC2_SCM_SVC_PIL, TB376FC_IPC2_SCM_CMD_PAS_IS_SUPPORTED,
        TB376FC_IPC2_SCM_ARGINFO_1(TB376FC_IPC2_SCM_ARG_VAL),
        static_cast<uint64_t>(pas_id), 0ull, 0ull, 0ull, &resp);
    if (rc != TB376FC_IPC2_OK) {
        return rc;
    }
    *out_supported = (resp.ret[0] != 0ull);
    return TB376FC_IPC2_OK;
}

extern "C" int tb376fc_ipc2_pas_init_image(
    const Tb376fcIpc2SmcOps *smc,
    uint32_t pas_id,
    uint64_t meta_pa,
    size_t meta_bytes) {
    if (!smc || pas_id == 0u || pas_id > 64u || meta_pa == 0ull || meta_bytes == 0u) {
        return TB376FC_IPC2_ERR_ARG;
    }
    if (!tb376fc_ipc2_is_valid_dma36_pa(meta_pa, static_cast<uint64_t>(meta_bytes))) {
        return tb376fc_ipc2_is_forbidden_pa(meta_pa, static_cast<uint64_t>(meta_bytes))
            ? TB376FC_IPC2_ERR_FORBIDDEN_PA
            : TB376FC_IPC2_ERR_BOUNDS;
    }
    Tb376fcIpc2SmcResp resp;
    return invokePasSmc(
        smc, true, TB376FC_IPC2_SCM_SVC_PIL, TB376FC_IPC2_SCM_CMD_PAS_INIT_IMAGE,
        TB376FC_IPC2_SCM_ARGINFO_2(TB376FC_IPC2_SCM_ARG_VAL, TB376FC_IPC2_SCM_ARG_RW),
        static_cast<uint64_t>(pas_id), meta_pa, 0ull, 0ull, &resp);
}

extern "C" int tb376fc_ipc2_pas_mem_setup(
    const Tb376fcIpc2SmcOps *smc,
    uint32_t pas_id,
    uint64_t addr_pa,
    uint64_t size) {
    if (!smc || pas_id == 0u || pas_id > 64u || addr_pa == 0ull || size == 0ull) {
        return TB376FC_IPC2_ERR_ARG;
    }
    if (!tb376fc_ipc2_is_valid_dma36_pa(addr_pa, size)) {
        return tb376fc_ipc2_is_forbidden_pa(addr_pa, size)
            ? TB376FC_IPC2_ERR_FORBIDDEN_PA
            : TB376FC_IPC2_ERR_BOUNDS;
    }
    Tb376fcIpc2SmcResp resp;
    return invokePasSmc(
        smc, true, TB376FC_IPC2_SCM_SVC_PIL, TB376FC_IPC2_SCM_CMD_PAS_MEM_SETUP,
        TB376FC_IPC2_SCM_ARGINFO_3(TB376FC_IPC2_SCM_ARG_VAL, TB376FC_IPC2_SCM_ARG_VAL, TB376FC_IPC2_SCM_ARG_VAL),
        static_cast<uint64_t>(pas_id), addr_pa, size, 0ull, &resp);
}

extern "C" int tb376fc_ipc2_pas_auth_and_reset(
    const Tb376fcIpc2SmcOps *smc,
    uint32_t pas_id) {
    if (!smc || pas_id == 0u || pas_id > 64u) {
        return TB376FC_IPC2_ERR_ARG;
    }
    Tb376fcIpc2SmcResp resp;
    return invokePasSmc(
        smc, true, TB376FC_IPC2_SCM_SVC_PIL, TB376FC_IPC2_SCM_CMD_PAS_AUTH_AND_RESET,
        TB376FC_IPC2_SCM_ARGINFO_1(TB376FC_IPC2_SCM_ARG_VAL),
        static_cast<uint64_t>(pas_id), 0ull, 0ull, 0ull, &resp);
}

extern "C" int tb376fc_ipc2_pas_shutdown(
    const Tb376fcIpc2SmcOps *smc,
    uint32_t pas_id) {
    if (!smc || pas_id == 0u || pas_id > 64u) {
        return TB376FC_IPC2_ERR_ARG;
    }
    Tb376fcIpc2SmcResp resp;
    return invokePasSmc(
        smc, true, TB376FC_IPC2_SCM_SVC_PIL, TB376FC_IPC2_SCM_CMD_PAS_SHUTDOWN,
        TB376FC_IPC2_SCM_ARGINFO_1(TB376FC_IPC2_SCM_ARG_VAL),
        static_cast<uint64_t>(pas_id), 0ull, 0ull, 0ull, &resp);
}

extern "C" int tb376fc_ipc2_pas_boot_image(
    const Tb376fcIpc2PasBootParams *params,
    Tb376fcIpc2PasBootResult *out_res) {
    if (out_res) {
        zeroMem(out_res, sizeof(*out_res));
    }
    if (!params || !params->fw_buf || !params->meta_scratch_va ||
        !params->carveout_va || !params->smc_ops) {
        if (out_res) out_res->status = TB376FC_IPC2_ERR_ARG;
        return TB376FC_IPC2_ERR_ARG;
    }
    if (!params->smc_ops->allow_mutating) {
        if (out_res) out_res->status = TB376FC_IPC2_ERR_READONLY;
        return TB376FC_IPC2_ERR_READONLY;
    }

    Tb376fcIpc2PasImage img;
    int rc = tb376fc_ipc2_pas_parse_elf(params->fw_buf, params->fw_bytes, &img);
    if (rc != TB376FC_IPC2_OK) {
        if (out_res) out_res->status = rc;
        return rc;
    }
    if (out_res) {
        out_res->pas_id = params->pas_id;
        out_res->layout = img.layout;
    }

    // Validate slot_tag and split-segment reader BEFORE sending any mutating TZ SMC!
    if (params->slot_tag != nullptr) {
        rc = tb376fc_ipc2_validate_slot(params->slot_tag);
        if (rc != TB376FC_IPC2_OK) {
            if (out_res) out_res->status = rc;
            return rc;
        }
    } else if (img.layout == TB376FC_IPC2_FW_LAYOUT_SPLIT_MDT) {
        if (out_res) out_res->status = TB376FC_IPC2_ERR_SLOT_MISMATCH;
        return TB376FC_IPC2_ERR_SLOT_MISMATCH;
    }
    if (img.layout == TB376FC_IPC2_FW_LAYOUT_SPLIT_MDT && !params->read_seg) {
        if (out_res) out_res->status = TB376FC_IPC2_ERR_ARG;
        return TB376FC_IPC2_ERR_ARG;
    }

    uint64_t relocPa = 0ull;
    rc = tb376fc_ipc2_pas_validate_carveout(&img, params->carveout_pa, params->carveout_size, &relocPa);
    if (rc != TB376FC_IPC2_OK) {
        if (out_res) out_res->status = rc;
        return rc;
    }

    size_t metaLen = 0u;
    rc = tb376fc_ipc2_pas_extract_metadata(
        &img, params->fw_buf, params->fw_bytes,
        params->read_seg, params->read_seg_ctx,
        params->meta_scratch_va, params->meta_scratch_cap, &metaLen);
    if (rc != TB376FC_IPC2_OK) {
        if (out_res) out_res->status = rc;
        return rc;
    }
    if (params->mmio_ops && params->mmio_ops->cache_clean) {
        params->mmio_ops->cache_clean(
            params->mmio_ops->ctx, params->meta_scratch_va, params->meta_scratch_pa, metaLen);
    }
    mmioDsb(params->mmio_ops);

    rc = tb376fc_ipc2_pas_init_image(params->smc_ops, params->pas_id, params->meta_scratch_pa, metaLen);
    if (rc != TB376FC_IPC2_OK) {
        if (out_res) out_res->status = rc;
        return rc;
    }
    if (out_res) {
        out_res->metadata_bytes = metaLen;
        out_res->init_image_ok = true;
    }

    const uint64_t setupSize = (img.mem_span_aligned <= params->carveout_size)
        ? img.mem_span_aligned
        : img.mem_span;
    if (img.relocatable) {
        rc = tb376fc_ipc2_pas_mem_setup(params->smc_ops, params->pas_id, relocPa, setupSize);
        if (rc != TB376FC_IPC2_OK) {
            (void)tb376fc_ipc2_pas_shutdown(params->smc_ops, params->pas_id);
            if (out_res) out_res->status = rc;
            return rc;
        }
    }
    if (out_res) {
        out_res->reloc_base_pa = relocPa;
        out_res->mem_setup_size = setupSize;
        out_res->mem_setup_ok = true;
    }

    uint32_t loadedSegs = 0u;
    rc = tb376fc_ipc2_pas_load_segments(
        &img, params->slot_tag, params->fw_buf, params->fw_bytes,
        params->read_seg, params->read_seg_ctx,
        params->carveout_va, params->carveout_pa, params->carveout_size,
        params->mmio_ops, &loadedSegs);
    if (rc != TB376FC_IPC2_OK) {
        (void)tb376fc_ipc2_pas_shutdown(params->smc_ops, params->pas_id);
        if (out_res) out_res->status = rc;
        return rc;
    }
    if (out_res) {
        out_res->loaded_segments = loadedSegs;
        out_res->segments_loaded_ok = true;
    }

    rc = tb376fc_ipc2_pas_auth_and_reset(params->smc_ops, params->pas_id);
    if (rc != TB376FC_IPC2_OK) {
        (void)tb376fc_ipc2_pas_shutdown(params->smc_ops, params->pas_id);
        if (out_res) out_res->status = rc;
        return rc;
    }
    if (out_res) {
        out_res->auth_reset_ok = true;
        out_res->status = TB376FC_IPC2_OK;
    }
    return TB376FC_IPC2_OK;
}

// ============================================================================
// 3. SMEM v12 (0x81d00000, 48B $TOC Entry Stride + ISII + Private/Global Alloc)
// ============================================================================

namespace {

static inline bool isValidSmemCacheline(uint32_t cacheline) {
    return (cacheline == 0u) ||
           (cacheline <= 4096u && (cacheline & (cacheline - 1u)) == 0u);
}

static inline uint32_t cachedHdrStride(uint32_t cacheline) {
    if (!isValidSmemCacheline(cacheline)) {
        return 0u;
    }
    if (cacheline <= 16u) {
        return 16u;
    }
    return cacheline;
}

static bool parsePartHdr(
    const uint8_t *base,
    size_t smemBytes,
    uint32_t offset,
    uint32_t size,
    uint32_t flags,
    uint16_t host0,
    uint16_t host1,
    uint32_t cacheline,
    Tb376fcIpc2SmemPart *out) {
    zeroMem(out, sizeof(*out));
    if (!isValidSmemCacheline(cacheline) ||
        size < 32u || static_cast<uint64_t>(offset) > smemBytes ||
        static_cast<uint64_t>(size) > smemBytes - static_cast<uint64_t>(offset)) {
        return false;
    }
    const uint8_t *ph = base + offset;
    if (rdLe32(ph + 0u) != TB376FC_IPC2_SMEM_PART_MAGIC) {
        return false;
    }
    const uint16_t phHost0 = rdLe16(ph + 4u);
    const uint16_t phHost1 = rdLe16(ph + 6u);
    const uint32_t phSize = rdLe32(ph + 8u);
    const uint32_t offUncached = rdLe32(ph + 12u);
    const uint32_t offCached = rdLe32(ph + 16u);
    if (phHost0 != host0 || phHost1 != host1 || phSize > size ||
        offUncached < 32u || offUncached > offCached || offCached > phSize) {
        return false;
    }
    out->offset = offset;
    out->size = phSize;
    out->flags = flags;
    out->host0 = host0;
    out->host1 = host1;
    out->cacheline = cacheline;
    out->offset_free_uncached = offUncached;
    out->offset_free_cached = offCached;
    out->valid = true;
    return true;
}

static int scanPartForItem(
    uint8_t *base,
    size_t smemBytes,
    const Tb376fcIpc2SmemPart *part,
    bool isPrivatePart,
    uint16_t itemId,
    Tb376fcIpc2SmemSlice *outSlice) {
    const uint64_t partBase = part->offset;
    const uint64_t partSize = part->size;
    if (partBase > smemBytes || partSize > smemBytes - partBase || partSize < 32ull) {
        return TB376FC_IPC2_ERR_BOUNDS;
    }

    // 1. Scan uncached items forward from +32 up to offset_free_uncached.
    uint64_t cur = 32ull;
    const uint64_t limit = part->offset_free_uncached;
    while (cur + 16ull <= limit) {
        const uint8_t *hdr = base + partBase + cur;
        if (rdLe16(hdr + 0u) != TB376FC_IPC2_SMEM_ITEM_CANARY) {
            return TB376FC_IPC2_ERR_FORMAT;
        }
        const uint16_t id = rdLe16(hdr + 2u);
        const uint32_t sz = rdLe32(hdr + 4u);
        const uint16_t padData = rdLe16(hdr + 8u);
        const uint16_t padHdr = rdLe16(hdr + 10u);
        const uint64_t dataOff = cur + 16ull + static_cast<uint64_t>(padHdr);
        if (dataOff > limit || sz > limit - dataOff || padData > sz) {
            return TB376FC_IPC2_ERR_BOUNDS;
        }
        if (id == itemId) {
            outSlice->offset_in_smem = static_cast<uint32_t>(partBase + dataOff);
            outSlice->virt = base + outSlice->offset_in_smem;
            outSlice->size = sz - static_cast<uint32_t>(padData);
            outSlice->cached = false;
            outSlice->from_private_part = isPrivatePart;
            return TB376FC_IPC2_OK;
        }
        cur = dataOff + static_cast<uint64_t>(sz);
    }

    // 2. Scan cached items backward from partSize down to offset_free_cached (Linux smem.c verified:
    //    phdr_to_next_cached_entry = p - e->size - e->padding_hdr - ALIGN(sizeof(*e), cacheline)).
    const uint64_t stride = cachedHdrStride(part->cacheline);
    if (stride == 0ull) {
        return TB376FC_IPC2_ERR_FORMAT;
    }
    const uint64_t floor = part->offset_free_cached;
    if (partSize >= floor + stride) {
        uint64_t hdrPos = partSize - stride;
        while (hdrPos >= floor) {
            const uint8_t *hdr = base + partBase + hdrPos;
            const uint16_t canary = rdLe16(hdr + 0u);
            if (canary != TB376FC_IPC2_SMEM_ITEM_CANARY) {
                // In Linux smem.c / Q6, offset_free_cached points to the next unallocated cached header slot!
                if (hdrPos == floor && canary == 0u) {
                    break;
                }
                return TB376FC_IPC2_ERR_FORMAT;
            }
            const uint16_t id = rdLe16(hdr + 2u);
            const uint32_t sz = rdLe32(hdr + 4u);
            const uint16_t padData = rdLe16(hdr + 8u);
            const uint16_t padHdr = rdLe16(hdr + 10u);
            if (sz > hdrPos || (hdrPos - sz) < floor || padData > sz) {
                return TB376FC_IPC2_ERR_BOUNDS;
            }
            const uint64_t dataOff = hdrPos - sz;
            if (id == itemId) {
                outSlice->offset_in_smem = static_cast<uint32_t>(partBase + dataOff);
                outSlice->virt = base + outSlice->offset_in_smem;
                outSlice->size = sz - static_cast<uint32_t>(padData);
                outSlice->cached = true;
                outSlice->from_private_part = isPrivatePart;
                return TB376FC_IPC2_OK;
            }
            const uint64_t stepBytes = static_cast<uint64_t>(padHdr) + stride;
            if (dataOff < floor + stepBytes) {
                break;
            }
            hdrPos = dataOff - stepBytes;
        }
    }
    return TB376FC_IPC2_ERR_NOT_FOUND;
}

static int acquireTcsrMutex(const Tb376fcIpc2MmioOps *ops) {
    // SM8735P silicon rule: [0x01f40000, 0x01f60000) TCSR_MUTEX is Gunyah EL2 Stage-2 trapped /
    // unclocked (tcsrcc_tuna). Outbound SMEM items are pre-allocated single-writer before PAS reset.
    if (!ops) {
        return TB376FC_IPC2_OK;
    }
    if (!ops->write32) {
        return TB376FC_IPC2_ERR_READONLY;
    }
    mmioDsb(ops);
    return TB376FC_IPC2_OK;
}

static void releaseTcsrMutex(const Tb376fcIpc2MmioOps *ops) {
    if (!ops || !ops->write32) {
        return;
    }
    mmioDsb(ops);
}

}  // namespace

extern "C" int tb376fc_ipc2_smem_find_partition(
    const void *smem_virt,
    size_t smem_bytes,
    uint16_t host_a,
    uint16_t host_b,
    Tb376fcIpc2SmemPart *out_part) {
    if (!smem_virt || !out_part || smem_bytes < 8192u) {
        return TB376FC_IPC2_ERR_ARG;
    }
    zeroMem(out_part, sizeof(*out_part));
    const uint8_t *base = static_cast<const uint8_t *>(smem_virt);
    const uint8_t *pt = base + (smem_bytes - 4096u);
    if (rdLe32(pt + 0u) != TB376FC_IPC2_SMEM_PTABLE_MAGIC || rdLe32(pt + 4u) != 1u) {
        return TB376FC_IPC2_ERR_FORMAT;
    }
    const uint32_t numEntries = rdLe32(pt + 8u);
    if (numEntries > TB376FC_IPC2_SMEM_PTABLE_MAX_ENTS) {
        return TB376FC_IPC2_ERR_BOUNDS;
    }

    for (uint32_t i = 0u; i < numEntries; ++i) {
        const size_t entOff = static_cast<size_t>(TB376FC_IPC2_SMEM_PTABLE_HDR_BYTES) +
            static_cast<size_t>(i) * static_cast<size_t>(TB376FC_IPC2_SMEM_PTABLE_ENT_STRIDE);
        if (entOff + TB376FC_IPC2_SMEM_PTABLE_ENT_STRIDE > 4096u) {
            return TB376FC_IPC2_ERR_BOUNDS;
        }
        const uint8_t *e = pt + entOff;
        const uint32_t offset = rdLe32(e + 0u);
        const uint32_t size = rdLe32(e + 4u);
        const uint32_t flags = rdLe32(e + 8u);
        const uint16_t h0 = rdLe16(e + 12u);
        const uint16_t h1 = rdLe16(e + 14u);
        const uint32_t cacheline = rdLe32(e + 16u);
        if (offset == 0u || size == 0u) {
            continue;
        }
        const bool match = (h0 == host_a && h1 == host_b) || (h0 == host_b && h1 == host_a);
        if (!match) {
            continue;
        }
        if (parsePartHdr(base, smem_bytes, offset, size, flags, h0, h1, cacheline, out_part)) {
            return TB376FC_IPC2_OK;
        }
        return TB376FC_IPC2_ERR_FORMAT;
    }
    return TB376FC_IPC2_ERR_NOT_FOUND;
}

extern "C" int tb376fc_ipc2_smem_probe_ro(
    const void *smem_virt,
    size_t smem_bytes,
    Tb376fcIpc2SmemInfo *out_info) {
    if (!smem_virt || !out_info || smem_bytes < 16384u) {
        return TB376FC_IPC2_ERR_ARG;
    }
    zeroMem(out_info, sizeof(*out_info));
    const uint8_t *base = static_cast<const uint8_t *>(smem_virt);

    out_info->sbl_version = rdLe32(base + 0x5cu) >> 16;
    out_info->initialized = rdLe32(base + 0xc0u);
    out_info->heap_free_offset = rdLe32(base + 0xc4u);
    out_info->heap_available = rdLe32(base + 0xc8u);
    out_info->max_item_count = TB376FC_IPC2_SMEM_LEGACY_ITEMS;

    const uint8_t *pt = base + (smem_bytes - 4096u);
    out_info->ptable_magic_ok = (rdLe32(pt + 0u) == TB376FC_IPC2_SMEM_PTABLE_MAGIC);
    if (!out_info->ptable_magic_ok) {
        out_info->status = TB376FC_IPC2_ERR_FORMAT;
        return out_info->status;
    }
    out_info->ptable_version = rdLe32(pt + 4u);
    out_info->ptable_entries = rdLe32(pt + 8u);
    if (out_info->ptable_version != 1u ||
        out_info->ptable_entries > TB376FC_IPC2_SMEM_PTABLE_MAX_ENTS) {
        out_info->status = TB376FC_IPC2_ERR_BOUNDS;
        return out_info->status;
    }

    // Parse SMEM v12 smem_info ("ISII") trailer right after ptable entries (smem.ko:0xf68..0xf90)
    const size_t isiiOff = static_cast<size_t>(TB376FC_IPC2_SMEM_PTABLE_HDR_BYTES) +
        static_cast<size_t>(out_info->ptable_entries) * static_cast<size_t>(TB376FC_IPC2_SMEM_PTABLE_ENT_STRIDE);
    if (isiiOff + 20u <= 4096u && rdLe32(pt + isiiOff) == TB376FC_IPC2_SMEM_INFO_MAGIC) {
        out_info->has_isii_info = true;
        const uint16_t dynItems = rdLe16(pt + isiiOff + 16u);
        if (dynItems > 0u) {
            out_info->max_item_count = dynItems;
        }
    }

    Tb376fcIpc2SmemPart tmpPart;
    out_info->has_global_part = (tb376fc_ipc2_smem_find_partition(
        smem_virt, smem_bytes, TB376FC_IPC2_SMEM_HOST_GLOBAL, TB376FC_IPC2_SMEM_HOST_GLOBAL,
        &out_info->global_part) == TB376FC_IPC2_OK);
    out_info->has_adsp_part = (tb376fc_ipc2_smem_find_partition(
        smem_virt, smem_bytes, TB376FC_IPC2_SMEM_HOST_APPS, TB376FC_IPC2_SMEM_HOST_ADSP,
        &out_info->adsp_part) == TB376FC_IPC2_OK);
    out_info->has_wpss_part = (tb376fc_ipc2_smem_find_partition(
        smem_virt, smem_bytes, TB376FC_IPC2_SMEM_HOST_APPS, TB376FC_IPC2_SMEM_HOST_WPSS,
        &out_info->wpss_part) == TB376FC_IPC2_OK);
    out_info->has_mpss_part = (tb376fc_ipc2_smem_find_partition(
        smem_virt, smem_bytes, TB376FC_IPC2_SMEM_HOST_APPS, TB376FC_IPC2_SMEM_HOST_MPSS,
        &tmpPart) == TB376FC_IPC2_OK);
    out_info->has_cdsp_part = (tb376fc_ipc2_smem_find_partition(
        smem_virt, smem_bytes, TB376FC_IPC2_SMEM_HOST_APPS, TB376FC_IPC2_SMEM_HOST_CDSP,
        &tmpPart) == TB376FC_IPC2_OK);

    out_info->status = TB376FC_IPC2_OK;
    return TB376FC_IPC2_OK;
}

extern "C" int tb376fc_ipc2_smem_get_item(
    void *smem_virt,
    size_t smem_bytes,
    uint16_t remote_host,
    uint16_t item_id,
    Tb376fcIpc2SmemSlice *out_slice) {
    if (!smem_virt || !out_slice || smem_bytes < 16384u) {
        return TB376FC_IPC2_ERR_ARG;
    }
    zeroMem(out_slice, sizeof(*out_slice));
    uint8_t *base = static_cast<uint8_t *>(smem_virt);

    if (remote_host != TB376FC_IPC2_SMEM_HOST_GLOBAL) {
        // SM8735P silicon rule: NEVER fall back to XBL/TZ XPU-locked HOST_GLOBAL or legacy <512 TOC
        // when querying a subsystem host (ADSP/WPSS/MPSS/CDSP); strictly scan private APPS<->remote $PRT!
        Tb376fcIpc2SmemPart priv;
        if (tb376fc_ipc2_smem_find_partition(
                smem_virt, smem_bytes, TB376FC_IPC2_SMEM_HOST_APPS, remote_host, &priv) != TB376FC_IPC2_OK ||
            !priv.valid) {
            return TB376FC_IPC2_ERR_NOT_FOUND;
        }
        return scanPartForItem(base, smem_bytes, &priv, true, item_id, out_slice);
    }

    Tb376fcIpc2SmemPart glob;
    if (tb376fc_ipc2_smem_find_partition(
            smem_virt, smem_bytes, TB376FC_IPC2_SMEM_HOST_GLOBAL, TB376FC_IPC2_SMEM_HOST_GLOBAL, &glob) == TB376FC_IPC2_OK) {
        const int rc = scanPartForItem(base, smem_bytes, &glob, false, item_id, out_slice);
        if (rc == TB376FC_IPC2_OK) {
            return TB376FC_IPC2_OK;
        }
        if (rc != TB376FC_IPC2_ERR_NOT_FOUND) {
            return rc;
        }
    }

    if (item_id < TB376FC_IPC2_SMEM_LEGACY_ITEMS) {
        const size_t tocOff = 0xd0u + static_cast<size_t>(item_id) * 16u;
        if (tocOff + 16u <= smem_bytes) {
            const uint8_t *e = base + tocOff;
            const uint32_t allocated = rdLe32(e + 0u);
            const uint32_t offset = rdLe32(e + 4u);
            const uint32_t size = rdLe32(e + 8u);
            if (allocated != 0u && size > 0u &&
                static_cast<uint64_t>(offset) <= smem_bytes &&
                static_cast<uint64_t>(size) <= smem_bytes - static_cast<uint64_t>(offset)) {
                out_slice->offset_in_smem = offset;
                out_slice->virt = base + offset;
                out_slice->size = size;
                out_slice->cached = false;
                out_slice->from_private_part = false;
                return TB376FC_IPC2_OK;
            }
        }
    }
    return TB376FC_IPC2_ERR_NOT_FOUND;
}

extern "C" int tb376fc_ipc2_smem_alloc_item(
    void *smem_virt,
    size_t smem_bytes,
    const Tb376fcIpc2MmioOps *hwlock_ops,
    uint16_t remote_host,
    uint16_t item_id,
    uint32_t size,
    bool cached,
    Tb376fcIpc2SmemSlice *out_slice) {
    if (!smem_virt || !out_slice || smem_bytes < 16384u || size == 0u || item_id < 8u) {
        return TB376FC_IPC2_ERR_ARG;
    }
    zeroMem(out_slice, sizeof(*out_slice));
    if (hwlock_ops && !hwlock_ops->write32) {
        return TB376FC_IPC2_ERR_READONLY;
    }

    Tb376fcIpc2SmemInfo info;
    int rc = tb376fc_ipc2_smem_probe_ro(smem_virt, smem_bytes, &info);
    if (rc != TB376FC_IPC2_OK) {
        return rc;
    }
    if (info.has_isii_info && item_id >= info.max_item_count) {
        return TB376FC_IPC2_ERR_BOUNDS;
    }

    rc = acquireTcsrMutex(hwlock_ops);
    if (rc != TB376FC_IPC2_OK) {
        return rc;
    }

    uint8_t *base = static_cast<uint8_t *>(smem_virt);
    Tb376fcIpc2SmemPart targetPart;
    bool hasTargetPart = false;
    bool isPriv = false;
    if (remote_host != TB376FC_IPC2_SMEM_HOST_GLOBAL) {
        // SM8735P silicon rule: NEVER fall back to XBL/TZ XPU-locked HOST_GLOBAL SMEM heap
        // when allocating for a subsystem host (ADSP/WPSS/MPSS/CDSP); require private $PRT!
        if (tb376fc_ipc2_smem_find_partition(
                smem_virt, smem_bytes, TB376FC_IPC2_SMEM_HOST_APPS, remote_host, &targetPart) != TB376FC_IPC2_OK ||
            !targetPart.valid) {
            releaseTcsrMutex(hwlock_ops);
            return TB376FC_IPC2_ERR_NOT_FOUND;
        }
        hasTargetPart = true;
        isPriv = true;
    } else if (tb376fc_ipc2_smem_find_partition(
                   smem_virt, smem_bytes, TB376FC_IPC2_SMEM_HOST_GLOBAL, TB376FC_IPC2_SMEM_HOST_GLOBAL,
                   &targetPart) == TB376FC_IPC2_OK) {
        hasTargetPart = true;
        isPriv = false;
    }

    if (hasTargetPart) {
        rc = scanPartForItem(base, smem_bytes, &targetPart, isPriv, item_id, out_slice);
        if (rc == TB376FC_IPC2_OK) {
            out_slice->already_existed = true;
            releaseTcsrMutex(hwlock_ops);
            return (out_slice->size >= size) ? TB376FC_IPC2_OK : TB376FC_IPC2_ERR_BOUNDS;
        }
        if (rc != TB376FC_IPC2_ERR_NOT_FOUND) {
            releaseTcsrMutex(hwlock_ops);
            return rc;
        }

        uint8_t *partPtr = base + targetPart.offset;
        const uint32_t freeSpace = targetPart.offset_free_cached - targetPart.offset_free_uncached;
        if (!cached) {
            if (size > UINT32_MAX - 24u) {
                releaseTcsrMutex(hwlock_ops);
                return TB376FC_IPC2_ERR_OVERFLOW;
            }
            const uint32_t alignedSz = (size + 7u) & ~7u;
            const uint16_t padData = static_cast<uint16_t>(alignedSz - size);
            const uint32_t need = 16u + alignedSz;
            if (need > freeSpace) {
                releaseTcsrMutex(hwlock_ops);
                return TB376FC_IPC2_ERR_NO_SPACE;
            }
            uint8_t *hdr = partPtr + targetPart.offset_free_uncached;
            const uint32_t dataOffInPart = targetPart.offset_free_uncached + 16u;
            zeroMem(partPtr + dataOffInPart, alignedSz);
            wrLe16(hdr + 0u, TB376FC_IPC2_SMEM_ITEM_CANARY);
            wrLe16(hdr + 2u, item_id);
            wrLe32(hdr + 4u, alignedSz);
            wrLe16(hdr + 8u, padData);
            wrLe16(hdr + 10u, 0u);
            wrLe32(hdr + 12u, 0u);
            ipc2FullBarrier();
            wrLe32(partPtr + 12u, targetPart.offset_free_uncached + need);
            ipc2FullBarrier();

            out_slice->offset_in_smem = targetPart.offset + dataOffInPart;
            out_slice->virt = base + out_slice->offset_in_smem;
            out_slice->size = size;
            out_slice->cached = false;
            out_slice->from_private_part = isPriv;
            releaseTcsrMutex(hwlock_ops);
            return TB376FC_IPC2_OK;
        } else {
            const uint32_t cl = cachedHdrStride(targetPart.cacheline);
            if (cl == 0u) {
                releaseTcsrMutex(hwlock_ops);
                return TB376FC_IPC2_ERR_FORMAT;
            }
            if (size > UINT32_MAX - (2u * cl)) {
                releaseTcsrMutex(hwlock_ops);
                return TB376FC_IPC2_ERR_OVERFLOW;
            }
            const uint32_t alignedSz = (size + cl - 1u) & ~(cl - 1u);
            const uint16_t padData = static_cast<uint16_t>(alignedSz - size);
            const uint16_t padHdr = 0u; // stride = ALIGN(16, cl) already accounts for header alignment!
            const uint32_t need = cl + alignedSz;
            if (need > freeSpace) {
                releaseTcsrMutex(hwlock_ops);
                return TB376FC_IPC2_ERR_NO_SPACE;
            }
            const uint32_t hdrPos = targetPart.offset_free_cached - cl;
            const uint32_t dataPos = hdrPos - alignedSz;
            uint8_t *hdr = partPtr + hdrPos;
            zeroMem(partPtr + dataPos, alignedSz + cl);
            wrLe16(hdr + 0u, TB376FC_IPC2_SMEM_ITEM_CANARY);
            wrLe16(hdr + 2u, item_id);
            wrLe32(hdr + 4u, alignedSz);
            wrLe16(hdr + 8u, padData);
            wrLe16(hdr + 10u, padHdr);
            wrLe32(hdr + 12u, 0u);
            ipc2FullBarrier();
            wrLe32(partPtr + 16u, dataPos);
            ipc2FullBarrier();

            out_slice->offset_in_smem = targetPart.offset + dataPos;
            out_slice->virt = base + out_slice->offset_in_smem;
            out_slice->size = size;
            out_slice->cached = true;
            out_slice->from_private_part = isPriv;
            releaseTcsrMutex(hwlock_ops);
            return TB376FC_IPC2_OK;
        }
    }

    // Fallback to legacy global TOC (items < 512)
    if (item_id >= TB376FC_IPC2_SMEM_LEGACY_ITEMS) {
        releaseTcsrMutex(hwlock_ops);
        return TB376FC_IPC2_ERR_BOUNDS;
    }
    const size_t tocOff = 0xd0u + static_cast<size_t>(item_id) * 16u;
    uint8_t *ent = base + tocOff;
    if (rdLe32(ent + 0u) != 0u) {
        const uint32_t exOff = rdLe32(ent + 4u);
        const uint32_t exSz = rdLe32(ent + 8u);
        releaseTcsrMutex(hwlock_ops);
        if (exOff > smem_bytes || exSz > smem_bytes - exOff || exSz < size) {
            return TB376FC_IPC2_ERR_BOUNDS;
        }
        out_slice->offset_in_smem = exOff;
        out_slice->virt = base + exOff;
        out_slice->size = exSz;
        out_slice->already_existed = true;
        return TB376FC_IPC2_OK;
    }
    if (size > UINT32_MAX - 7u) {
        releaseTcsrMutex(hwlock_ops);
        return TB376FC_IPC2_ERR_OVERFLOW;
    }
    const uint32_t alignedSz = (size + 7u) & ~7u;
    const uint32_t freeOff = rdLe32(base + 0xc4u);
    const uint32_t avail = rdLe32(base + 0xc8u);
    // Final 4 KiB page holds the SMEM $TOC partition table; legacy heap must never overwrite
    // $TOC or overlap the fixed legacy TOC entries [0 .. 0xd0 + 512*16).
    const size_t legacyMinOff = 0xd0u + static_cast<size_t>(TB376FC_IPC2_SMEM_LEGACY_ITEMS) * 16u;
    const size_t tocCeiling = (smem_bytes > 4096u) ? (smem_bytes - 4096u) : 0u;
    if (alignedSz == 0u ||
        alignedSz > avail ||
        freeOff > UINT32_MAX - alignedSz ||
        static_cast<size_t>(freeOff) < legacyMinOff ||
        static_cast<size_t>(freeOff) > tocCeiling ||
        static_cast<size_t>(alignedSz) > tocCeiling - static_cast<size_t>(freeOff)) {
        releaseTcsrMutex(hwlock_ops);
        return TB376FC_IPC2_ERR_NO_SPACE;
    }
    zeroMem(base + freeOff, alignedSz);
    wrLe32(ent + 4u, freeOff);
    wrLe32(ent + 8u, alignedSz);
    wrLe32(ent + 12u, 0u);
    ipc2FullBarrier();
    wrLe32(ent + 0u, 1u);
    wrLe32(base + 0xc4u, freeOff + alignedSz);
    wrLe32(base + 0xc8u, avail - alignedSz);
    ipc2FullBarrier();

    out_slice->offset_in_smem = freeOff;
    out_slice->virt = base + freeOff;
    out_slice->size = alignedSz;
    releaseTcsrMutex(hwlock_ops);
    return TB376FC_IPC2_OK;
}

// ============================================================================
// 4. IPCC (0x406000) Doorbell Trigger & RX Status Dispatcher
// ============================================================================

extern "C" uint32_t tb376fc_ipc2_ipcc_encode(uint16_t client_id, uint16_t signal_id) {
    return (static_cast<uint32_t>(client_id) << 16) | static_cast<uint32_t>(signal_id);
}

extern "C" void tb376fc_ipc2_ipcc_decode(
    uint32_t reg_val,
    uint16_t *out_client_id,
    uint16_t *out_signal_id) {
    if (out_client_id) {
        *out_client_id = static_cast<uint16_t>((reg_val >> 16) & 0xffffu);
    }
    if (out_signal_id) {
        *out_signal_id = static_cast<uint16_t>(reg_val & 0xffffu);
    }
}

extern "C" int tb376fc_ipc2_ipcc_probe_ro(
    const Tb376fcIpc2MmioOps *ops,
    Tb376fcIpc2IpccProbe *out_probe) {
    if (!ops || !ops->read32 || !out_probe) {
        return TB376FC_IPC2_ERR_ARG;
    }
    Tb376fcIpc2MmioOps roOps = *ops;
    roOps.write32 = nullptr;

    zeroMem(out_probe, sizeof(*out_probe));
    out_probe->pending_recv_id = TB376FC_IPC2_IPCC_RECV_NONE;
    int rc = TB376FC_IPC2_OK;
    if ((rc = mmioRead32(&roOps, TB376FC_IPC2_IPCC_BASE + TB376FC_IPC2_IPCC_REG_VERSION, &out_probe->version)) != TB376FC_IPC2_OK ||
        (rc = mmioRead32(&roOps, TB376FC_IPC2_IPCC_BASE + TB376FC_IPC2_IPCC_REG_CONFIG, &out_probe->config)) != TB376FC_IPC2_OK ||
        (rc = mmioRead32(&roOps, TB376FC_IPC2_IPCC_BASE + TB376FC_IPC2_IPCC_REG_GLOBAL_CTRL, &out_probe->global_ctrl)) != TB376FC_IPC2_OK) {
        out_probe->status = rc;
        return rc;
    }
    // Reading IPCC_REG_RECV_ID clears pending RX signals when CLEAR_ON_RD is set;
    // keep probe_ro strictly non-destructive unless CLEAR_ON_RD is already disabled.
    if ((out_probe->global_ctrl & TB376FC_IPC2_IPCC_CTRL_CLEAR_ON_RD) == 0u) {
        if ((rc = mmioRead32(&roOps, TB376FC_IPC2_IPCC_BASE + TB376FC_IPC2_IPCC_REG_RECV_ID, &out_probe->pending_recv_id)) != TB376FC_IPC2_OK) {
            out_probe->status = rc;
            return rc;
        }
    }
    out_probe->present = (out_probe->version != 0u && out_probe->version != 0xffffffffu);
    out_probe->status = out_probe->present ? TB376FC_IPC2_OK : TB376FC_IPC2_ERR_NOT_READY;
    return out_probe->status;
}

extern "C" int tb376fc_ipc2_ipcc_init_ctrl(const Tb376fcIpc2MmioOps *ops) {
    if (!ops || !ops->read32) {
        return TB376FC_IPC2_ERR_ARG;
    }
    if (!ops->write32) {
        return TB376FC_IPC2_ERR_READONLY;
    }
    uint32_t ctrl = 0u;
    int rc = mmioRead32(ops, TB376FC_IPC2_IPCC_BASE + TB376FC_IPC2_IPCC_REG_GLOBAL_CTRL, &ctrl);
    if (rc != TB376FC_IPC2_OK) {
        return rc;
    }
    // Verified in qcom-ipcc.ko:0x40..0x44: disable CLEAR_ON_RD so RECV_ID stays valid until RECV_SIG_CLR
    if ((ctrl & TB376FC_IPC2_IPCC_CTRL_CLEAR_ON_RD) != 0u) {
        rc = mmioWrite32(ops, TB376FC_IPC2_IPCC_BASE + TB376FC_IPC2_IPCC_REG_GLOBAL_CTRL,
                         ctrl & ~TB376FC_IPC2_IPCC_CTRL_CLEAR_ON_RD);
        if (rc != TB376FC_IPC2_OK) {
            return rc;
        }
        mmioDsb(ops);
    }
    return TB376FC_IPC2_OK;
}

extern "C" int tb376fc_ipc2_ipcc_trigger_tx(
    const Tb376fcIpc2MmioOps *ops,
    uint16_t client_id,
    uint16_t signal_id) {
    const int rc = mmioWrite32(
        ops,
        TB376FC_IPC2_IPCC_BASE + TB376FC_IPC2_IPCC_REG_SEND_ID,
        tb376fc_ipc2_ipcc_encode(client_id, signal_id));
    if (rc == TB376FC_IPC2_OK) {
        mmioDsb(ops);
    }
    return rc;
}

extern "C" int tb376fc_ipc2_ipcc_set_rx_enable(
    const Tb376fcIpc2MmioOps *ops,
    uint16_t client_id,
    uint16_t signal_id,
    bool enable) {
    const uint32_t regOff = enable ? TB376FC_IPC2_IPCC_REG_RECV_SIG_EN : TB376FC_IPC2_IPCC_REG_RECV_SIG_DIS;
    const int rc = mmioWrite32(
        ops,
        TB376FC_IPC2_IPCC_BASE + regOff,
        tb376fc_ipc2_ipcc_encode(client_id, signal_id));
    if (rc == TB376FC_IPC2_OK) {
        mmioDsb(ops);
    }
    return rc;
}

extern "C" int tb376fc_ipc2_ipcc_clear_rx(
    const Tb376fcIpc2MmioOps *ops,
    uint16_t client_id,
    uint16_t signal_id) {
    const int rc = mmioWrite32(
        ops,
        TB376FC_IPC2_IPCC_BASE + TB376FC_IPC2_IPCC_REG_RECV_SIG_CLR,
        tb376fc_ipc2_ipcc_encode(client_id, signal_id));
    if (rc == TB376FC_IPC2_OK) {
        mmioDsb(ops);
    }
    return rc;
}

namespace {

static inline void ipccCpuYield(void) {
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("yield" ::: "memory");
#endif
}

static void ipccRegLock(Tb376fcIpc2IpccDispatcher *disp) {
    while (__atomic_exchange_n(&disp->reg_lock, 1u, __ATOMIC_ACQUIRE) != 0u) {
        while (__atomic_load_n(&disp->reg_lock, __ATOMIC_RELAXED) != 0u) {
            ipccCpuYield();
        }
    }
}

static void ipccRegUnlock(Tb376fcIpc2IpccDispatcher *disp) {
    __atomic_store_n(&disp->reg_lock, 0u, __ATOMIC_RELEASE);
}

static void ipccWriteRouteLocked(
    Tb376fcIpc2IpccRoute *slot,
    bool active,
    uint16_t client_id,
    uint16_t signal_id,
    Tb376fcIpc2IpccRxFn handler,
    void *user_ctx,
    uint32_t hit_count) {
    const uint32_t seq = __atomic_load_n(&slot->seq, __ATOMIC_RELAXED);
    __atomic_store_n(&slot->seq, seq + 1u, __ATOMIC_RELEASE);
    __atomic_thread_fence(__ATOMIC_ACQ_REL);
    __atomic_store_n(&slot->active, active, __ATOMIC_RELAXED);
    __atomic_store_n(&slot->client_id, client_id, __ATOMIC_RELAXED);
    __atomic_store_n(&slot->signal_id, signal_id, __ATOMIC_RELAXED);
    __atomic_store_n(&slot->handler, handler, __ATOMIC_RELAXED);
    __atomic_store_n(&slot->user_ctx, user_ctx, __ATOMIC_RELAXED);
    __atomic_store_n(&slot->hit_count, hit_count, __ATOMIC_RELAXED);
    __atomic_store_n(&slot->seq, seq + 2u, __ATOMIC_RELEASE);
}

}  // namespace

extern "C" void tb376fc_ipc2_ipcc_dispatcher_init(Tb376fcIpc2IpccDispatcher *disp) {
    if (disp) {
        zeroMem(disp, sizeof(*disp));
        disp->last_client_id = 0xffffu;
        disp->last_signal_id = 0xffffu;
    }
}

extern "C" int tb376fc_ipc2_ipcc_register_route(
    Tb376fcIpc2IpccDispatcher *disp,
    const Tb376fcIpc2MmioOps *ops,
    uint16_t client_id,
    uint16_t signal_id,
    Tb376fcIpc2IpccRxFn handler,
    void *user_ctx) {
    if (!disp || !handler) {
        return TB376FC_IPC2_ERR_ARG;
    }
    // Serialize concurrent route registrations/updates with reg_lock while
    // dispatch_rx uses a lock-free per-slot seqlock (zero torn handler/ctx and
    // zero free-slot clobber across concurrent threads). Note: ipccRegLock and
    // ipccWriteRouteLocked do not mask local IRQs, so dispatch_rx is strictly for
    // polled / thread context (never same-CPU IRQ preemption of register_route).
    ipccRegLock(disp);

    Tb376fcIpc2IpccRoute *slot = nullptr;
    bool wasActive = false;
    for (uint32_t i = 0u; i < TB376FC_IPC2_IPCC_MAX_ROUTES; ++i) {
        const bool isActive = __atomic_load_n(&disp->routes[i].active, __ATOMIC_ACQUIRE);
        if (isActive &&
            __atomic_load_n(&disp->routes[i].client_id, __ATOMIC_RELAXED) == client_id &&
            __atomic_load_n(&disp->routes[i].signal_id, __ATOMIC_RELAXED) == signal_id) {
            slot = &disp->routes[i];
            wasActive = true;
            break;
        }
        if (!slot && !isActive) {
            slot = &disp->routes[i];
        }
    }
    if (!slot) {
        ipccRegUnlock(disp);
        return TB376FC_IPC2_ERR_NO_SPACE;
    }

    const uint16_t prevCid = __atomic_load_n(&slot->client_id, __ATOMIC_RELAXED);
    const uint16_t prevSid = __atomic_load_n(&slot->signal_id, __ATOMIC_RELAXED);
    const Tb376fcIpc2IpccRxFn prevHandler = __atomic_load_n(&slot->handler, __ATOMIC_RELAXED);
    void *const prevCtx = __atomic_load_n(&slot->user_ctx, __ATOMIC_RELAXED);
    const uint32_t prevHit = __atomic_load_n(&slot->hit_count, __ATOMIC_RELAXED);

    ipccWriteRouteLocked(slot, true, client_id, signal_id, handler, user_ctx, 0u);
    if (ops) {
        const int rc = tb376fc_ipc2_ipcc_set_rx_enable(ops, client_id, signal_id, true);
        if (rc != TB376FC_IPC2_OK) {
            if (wasActive) {
                ipccWriteRouteLocked(slot, true, prevCid, prevSid, prevHandler, prevCtx, prevHit);
            } else {
                ipccWriteRouteLocked(slot, false, 0u, 0u, nullptr, nullptr, 0u);
            }
            ipccRegUnlock(disp);
            return rc;
        }
    }
    ipccRegUnlock(disp);
    return TB376FC_IPC2_OK;
}

// Polled / thread-context RX dispatcher (not safe for same-CPU IRQ preemption of
// tb376fc_ipc2_ipcc_register_route because ipccWriteRouteLocked does not mask local IRQs).
extern "C" int tb376fc_ipc2_ipcc_dispatch_rx(
    Tb376fcIpc2IpccDispatcher *disp,
    const Tb376fcIpc2MmioOps *ops,
    uint32_t max_budget,
    uint32_t *out_dispatched) {
    if (out_dispatched) {
        *out_dispatched = 0u;
    }
    if (!disp || !ops || !ops->read32) {
        return TB376FC_IPC2_ERR_ARG;
    }
    if (!ops->write32) {
        return TB376FC_IPC2_ERR_READONLY;
    }
    const uint32_t budget = (max_budget == 0u) ? 64u : max_budget;
    uint32_t count = 0u;

    for (uint32_t step = 0u; step < budget; ++step) {
        uint32_t raw = TB376FC_IPC2_IPCC_RECV_NONE;
        int rc = mmioRead32(ops, TB376FC_IPC2_IPCC_BASE + TB376FC_IPC2_IPCC_REG_RECV_ID, &raw);
        if (rc != TB376FC_IPC2_OK) {
            return rc;
        }
        if (raw == TB376FC_IPC2_IPCC_RECV_NONE) {
            break;
        }
        uint16_t cid = 0u;
        uint16_t sid = 0u;
        tb376fc_ipc2_ipcc_decode(raw, &cid, &sid);

        // Clear signal BEFORE callback (exact qcom_ipcc_irq_fn order at 0x514..0x524)
        rc = tb376fc_ipc2_ipcc_clear_rx(ops, cid, sid);
        if (rc != TB376FC_IPC2_OK) {
            return rc;
        }

        __atomic_store_n(&disp->last_client_id, cid, __ATOMIC_RELAXED);
        __atomic_store_n(&disp->last_signal_id, sid, __ATOMIC_RELAXED);
        bool matched = false;
        for (uint32_t i = 0u; i < TB376FC_IPC2_IPCC_MAX_ROUTES; ++i) {
            Tb376fcIpc2IpccRoute *r = &disp->routes[i];
            bool snapActive = false;
            uint16_t snapCid = 0u;
            uint16_t snapSid = 0u;
            Tb376fcIpc2IpccRxFn snapFn = nullptr;
            void *snapCtx = nullptr;
            for (;;) {
                const uint32_t s0 = __atomic_load_n(&r->seq, __ATOMIC_ACQUIRE);
                if ((s0 & 1u) != 0u) {
                    ipccCpuYield();
                    continue;
                }
                snapActive = __atomic_load_n(&r->active, __ATOMIC_RELAXED);
                snapCid = __atomic_load_n(&r->client_id, __ATOMIC_RELAXED);
                snapSid = __atomic_load_n(&r->signal_id, __ATOMIC_RELAXED);
                snapFn = __atomic_load_n(&r->handler, __ATOMIC_RELAXED);
                snapCtx = __atomic_load_n(&r->user_ctx, __ATOMIC_RELAXED);
                __atomic_thread_fence(__ATOMIC_ACQUIRE);
                const uint32_t s1 = __atomic_load_n(&r->seq, __ATOMIC_RELAXED);
                if (s0 == s1) {
                    break;
                }
            }
            if (snapActive && snapCid == cid && snapSid == sid && snapFn != nullptr) {
                __atomic_add_fetch(&r->hit_count, 1u, __ATOMIC_RELAXED);
                __atomic_add_fetch(&disp->handled_irqs, 1u, __ATOMIC_RELAXED);
                snapFn(snapCtx, cid, sid);
                matched = true;
                break;
            }
        }
        if (!matched) {
            __atomic_add_fetch(&disp->unhandled_irqs, 1u, __ATOMIC_RELAXED);
        }
        count += 1u;
    }

    if (out_dispatched) {
        *out_dispatched = count;
    }
    return TB376FC_IPC2_OK;
}

// ============================================================================
// 5. Bidirectional GLINK SMEM FIFO Protocol (8B Aligned + Circular Wrap-Around)
// ============================================================================

namespace {

static bool fifoValid(const Tb376fcIpc2GlinkFifo *f) {
    if (!f || !f->buf || !f->tail || !f->head) {
        return false;
    }
    if (f->size < 64u || (f->size & (TB376FC_IPC2_GLINK_ALIGN - 1u)) != 0u) {
        return false;
    }
    const uint32_t t = *f->tail;
    const uint32_t h = *f->head;
    return (t < f->size) && (h < f->size);
}

static Tb376fcIpc2GlinkChannel *findChByLcid(Tb376fcIpc2GlinkTransport *xprt, uint16_t lcid) {
    if (!xprt || lcid == 0u) {
        return nullptr;
    }
    for (uint32_t i = 0u; i < TB376FC_IPC2_GLINK_MAX_CHANNELS; ++i) {
        if (xprt->channels[i].allocated && xprt->channels[i].lcid == lcid) {
            return &xprt->channels[i];
        }
    }
    return nullptr;
}

static Tb376fcIpc2GlinkChannel *findChByRcid(Tb376fcIpc2GlinkTransport *xprt, uint16_t rcid) {
    if (!xprt || rcid == 0u) {
        return nullptr;
    }
    for (uint32_t i = 0u; i < TB376FC_IPC2_GLINK_MAX_CHANNELS; ++i) {
        if (xprt->channels[i].allocated && xprt->channels[i].rcid == rcid) {
            return &xprt->channels[i];
        }
    }
    return nullptr;
}

static Tb376fcIpc2GlinkChannel *findChByName(Tb376fcIpc2GlinkTransport *xprt, const char *name) {
    if (!xprt || !name) {
        return nullptr;
    }
    for (uint32_t i = 0u; i < TB376FC_IPC2_GLINK_MAX_CHANNELS; ++i) {
        if (!xprt->channels[i].allocated) {
            continue;
        }
        bool eq = true;
        for (uint32_t k = 0u; k < TB376FC_IPC2_GLINK_MAX_NAME; ++k) {
            if (xprt->channels[i].name[k] != name[k]) {
                eq = false;
                break;
            }
            if (name[k] == '\0') {
                break;
            }
        }
        if (eq) {
            return &xprt->channels[i];
        }
    }
    return nullptr;
}

static Tb376fcIpc2GlinkChannel *allocChSlot(Tb376fcIpc2GlinkTransport *xprt) {
    for (uint32_t i = 0u; i < TB376FC_IPC2_GLINK_MAX_CHANNELS; ++i) {
        if (!xprt->channels[i].allocated) {
            zeroMem(&xprt->channels[i], sizeof(xprt->channels[i]));
            xprt->channels[i].allocated = true;
            xprt->channels[i].next_local_iid = 1u;
            return &xprt->channels[i];
        }
    }
    return nullptr;
}

static int glinkKickIpcc(Tb376fcIpc2GlinkTransport *xprt) {
    if (!xprt || !xprt->ipcc_ops) {
        return TB376FC_IPC2_OK;
    }
    const int rc = tb376fc_ipc2_ipcc_trigger_tx(xprt->ipcc_ops, xprt->ipcc_client, xprt->ipcc_signal);
    if (rc == TB376FC_IPC2_OK) {
        xprt->doorbell_kicks += 1u;
    }
    return rc;
}

static int glinkWriteFrame(
    Tb376fcIpc2GlinkTransport *xprt,
    const uint8_t *hdr,
    uint32_t hdrLen,
    const uint8_t *body,
    uint32_t bodyLen) {
    if (!xprt || !hdr || hdrLen == 0u || !fifoValid(&xprt->tx_fifo)) {
        return TB376FC_IPC2_ERR_ARG;
    }
    if (hdrLen > UINT32_MAX - bodyLen) {
        return TB376FC_IPC2_ERR_OVERFLOW;
    }
    const uint32_t rawLen = hdrLen + bodyLen;
    const uint32_t wireLen = tb376fc_ipc2_glink_align8(rawLen);
    if (wireLen < rawLen || tb376fc_ipc2_glink_fifo_avail_write(&xprt->tx_fifo) < wireLen) {
        return TB376FC_IPC2_ERR_NO_SPACE;
    }
    // Atomic write matching qcom_glink_smem.ko:0x6a0..0x7d4: copy hdr+body+pad, dsb, update tx_head ONCE!
    Tb376fcIpc2GlinkFifo *fifo = &xprt->tx_fifo;
    uint32_t h = *fifo->head;
    auto pushSlice = [fifo, &h](const uint8_t *src, uint32_t len) {
        if (len == 0u) return;
        const uint32_t first = (len <= fifo->size - h) ? len : (fifo->size - h);
        copyMem(fifo->buf + h, src, first);
        if (len > first) {
            copyMem(fifo->buf, src + first, len - first);
        }
        h += len;
        if (h >= fifo->size) {
            h -= fifo->size;
        }
    };
    pushSlice(hdr, hdrLen);
    if (bodyLen > 0u) {
        pushSlice(body, bodyLen);
    }
    const uint32_t pad = wireLen - rawLen;
    if (pad > 0u) {
        const uint8_t z[8] = { 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u };
        pushSlice(z, pad);
    }
    ipc2FullBarrier();
    *fifo->head = h;
    ipc2FullBarrier();
    xprt->tx_packets += 1u;
    return glinkKickIpcc(xprt);
}

static void maybeLazyBindRxFifo(Tb376fcIpc2GlinkTransport *xprt) {
    if (!xprt || xprt->rx_fifo.buf != nullptr || !xprt->smem_virt || !xprt->smem_desc) {
        return;
    }
    Tb376fcIpc2SmemSlice rxSlice;
    if (tb376fc_ipc2_smem_get_item(
            xprt->smem_virt, xprt->smem_bytes, xprt->remote_host,
            TB376FC_IPC2_SMEM_ITEM_GLINK_FIFO_1, &rxSlice) == TB376FC_IPC2_OK &&
        rxSlice.size >= 64u) {
        const uint32_t alignedRx = rxSlice.size & ~(TB376FC_IPC2_GLINK_ALIGN - 1u);
        (void)tb376fc_ipc2_glink_fifo_init(
            &xprt->rx_fifo,
            static_cast<uint8_t *>(rxSlice.virt),
            alignedRx,
            &xprt->smem_desc->rx_tail,
            &xprt->smem_desc->rx_head);
    }
}

}  // namespace

extern "C" uint32_t tb376fc_ipc2_glink_align8(uint32_t bytes) {
    if (bytes > UINT32_MAX - 7u) {
        return 0u;
    }
    return (bytes + 7u) & ~7u;
}

extern "C" int tb376fc_ipc2_glink_fifo_init(
    Tb376fcIpc2GlinkFifo *fifo,
    uint8_t *buf,
    uint32_t size,
    volatile uint32_t *tail,
    volatile uint32_t *head) {
    if (!fifo || !buf || !tail || !head) {
        return TB376FC_IPC2_ERR_ARG;
    }
    if (size < 64u || (size & (TB376FC_IPC2_GLINK_ALIGN - 1u)) != 0u) {
        return TB376FC_IPC2_ERR_BOUNDS;
    }
    fifo->buf = buf;
    fifo->size = size;
    fifo->tail = tail;
    fifo->head = head;
    return TB376FC_IPC2_OK;
}

extern "C" uint32_t tb376fc_ipc2_glink_fifo_avail_read(const Tb376fcIpc2GlinkFifo *fifo) {
    if (!fifoValid(fifo)) {
        return 0u;
    }
    const uint32_t t = *fifo->tail;
    const uint32_t h = *fifo->head;
    return (h >= t) ? (h - t) : (fifo->size - t + h);
}

extern "C" uint32_t tb376fc_ipc2_glink_fifo_avail_write(const Tb376fcIpc2GlinkFifo *fifo) {
    if (!fifoValid(fifo)) {
        return 0u;
    }
    const uint32_t used = tb376fc_ipc2_glink_fifo_avail_read(fifo);
    const uint32_t cap = fifo->size - TB376FC_IPC2_GLINK_ALIGN;
    return (used < cap) ? (cap - used) : 0u;
}

extern "C" int tb376fc_ipc2_glink_fifo_push(
    Tb376fcIpc2GlinkFifo *fifo,
    const void *src,
    uint32_t len) {
    if (!fifoValid(fifo) || (!src && len > 0u)) {
        return TB376FC_IPC2_ERR_ARG;
    }
    if (len == 0u) {
        return TB376FC_IPC2_OK;
    }
    if (tb376fc_ipc2_glink_fifo_avail_write(fifo) < len) {
        return TB376FC_IPC2_ERR_NO_SPACE;
    }
    const uint8_t *s = static_cast<const uint8_t *>(src);
    uint32_t h = *fifo->head;
    const uint32_t first = (len <= fifo->size - h) ? len : (fifo->size - h);
    copyMem(fifo->buf + h, s, first);
    if (len > first) {
        copyMem(fifo->buf, s + first, len - first);
    }
    h += len;
    if (h >= fifo->size) {
        h -= fifo->size;
    }
    ipc2FullBarrier();
    *fifo->head = h;
    ipc2FullBarrier();
    return TB376FC_IPC2_OK;
}

extern "C" int tb376fc_ipc2_glink_fifo_peek(
    const Tb376fcIpc2GlinkFifo *fifo,
    uint32_t offset,
    void *dst,
    uint32_t len) {
    if (!fifoValid(fifo) || (!dst && len > 0u)) {
        return TB376FC_IPC2_ERR_ARG;
    }
    const uint32_t avail = tb376fc_ipc2_glink_fifo_avail_read(fifo);
    if (offset > avail || len > avail - offset) {
        return TB376FC_IPC2_ERR_BOUNDS;
    }
    if (len == 0u) {
        return TB376FC_IPC2_OK;
    }
    ipc2FullBarrier();
    uint32_t pos = (*fifo->tail + offset) % fifo->size;
    uint8_t *d = static_cast<uint8_t *>(dst);
    const uint32_t first = (len <= fifo->size - pos) ? len : (fifo->size - pos);
    copyMem(d, fifo->buf + pos, first);
    if (len > first) {
        copyMem(d + first, fifo->buf, len - first);
    }
    return TB376FC_IPC2_OK;
}

extern "C" int tb376fc_ipc2_glink_fifo_pop(
    Tb376fcIpc2GlinkFifo *fifo,
    void *dst,
    uint32_t len) {
    if (!fifoValid(fifo)) {
        return TB376FC_IPC2_ERR_ARG;
    }
    if (len == 0u) {
        return TB376FC_IPC2_OK;
    }
    if (dst) {
        const int rc = tb376fc_ipc2_glink_fifo_peek(fifo, 0u, dst, len);
        if (rc != TB376FC_IPC2_OK) {
            return rc;
        }
    } else if (tb376fc_ipc2_glink_fifo_avail_read(fifo) < len) {
        return TB376FC_IPC2_ERR_BOUNDS;
    }
    uint32_t t = (*fifo->tail + len) % fifo->size;
    ipc2FullBarrier();
    *fifo->tail = t;
    ipc2FullBarrier();
    return TB376FC_IPC2_OK;
}

extern "C" int tb376fc_ipc2_glink_init_rings(
    Tb376fcIpc2GlinkTransport *xprt,
    Tb376fcIpc2GlinkDesc *desc,
    uint8_t *tx_buf,
    uint32_t tx_size,
    uint8_t *rx_buf,
    uint32_t rx_size,
    const Tb376fcIpc2MmioOps *ipcc_ops,
    uint16_t remote_host,
    uint16_t ipcc_client,
    uint16_t ipcc_signal,
    bool auto_handshake) {
    if (!xprt || !desc) {
        return TB376FC_IPC2_ERR_ARG;
    }
    zeroMem(xprt, sizeof(*xprt));
    int rc = tb376fc_ipc2_glink_fifo_init(&xprt->tx_fifo, tx_buf, tx_size, &desc->tx_tail, &desc->tx_head);
    if (rc != TB376FC_IPC2_OK) {
        return rc;
    }
    rc = tb376fc_ipc2_glink_fifo_init(&xprt->rx_fifo, rx_buf, rx_size, &desc->rx_tail, &desc->rx_head);
    if (rc != TB376FC_IPC2_OK) {
        return rc;
    }
    xprt->smem_desc = desc;
    xprt->ipcc_ops = ipcc_ops;
    xprt->remote_host = remote_host;
    xprt->ipcc_client = ipcc_client;
    xprt->ipcc_signal = ipcc_signal;
    xprt->auto_handshake = auto_handshake;
    xprt->next_lcid = 1u;
    return TB376FC_IPC2_OK;
}

extern "C" int tb376fc_ipc2_glink_init_from_smem(
    Tb376fcIpc2GlinkTransport *xprt,
    void *smem_virt,
    size_t smem_bytes,
    const Tb376fcIpc2MmioOps *mmio_ops,
    uint16_t remote_host,
    uint16_t ipcc_client,
    uint16_t ipcc_signal,
    uint32_t tx_fifo_bytes,
    bool auto_handshake) {
    if (!xprt || !smem_virt || smem_bytes < 16384u) {
        return TB376FC_IPC2_ERR_ARG;
    }
    const uint32_t txBytes = (tx_fifo_bytes == 0u) ? TB376FC_IPC2_GLINK_DEFAULT_FIFO_SIZE : tx_fifo_bytes;
    if (txBytes < 64u || (txBytes & (TB376FC_IPC2_GLINK_ALIGN - 1u)) != 0u) {
        return TB376FC_IPC2_ERR_BOUNDS;
    }
    zeroMem(xprt, sizeof(*xprt));

    // Verified in qcom_glink_smem.ko:0xfc..0x18c: Item 478 MUST be 32 bytes; Item 479 = APPS TX FIFO
    Tb376fcIpc2SmemSlice descSlice;
    int rc = tb376fc_ipc2_smem_alloc_item(
        smem_virt, smem_bytes, mmio_ops, remote_host,
        TB376FC_IPC2_SMEM_ITEM_GLINK_DESC, TB376FC_IPC2_GLINK_SMEM_DESC_BYTES, false, &descSlice);
    if (rc != TB376FC_IPC2_OK) {
        return rc;
    }
    if (descSlice.size != TB376FC_IPC2_GLINK_SMEM_DESC_BYTES) {
        return TB376FC_IPC2_ERR_FORMAT;
    }

    Tb376fcIpc2SmemSlice txSlice;
    rc = tb376fc_ipc2_smem_alloc_item(
        smem_virt, smem_bytes, mmio_ops, remote_host,
        TB376FC_IPC2_SMEM_ITEM_GLINK_FIFO_0, txBytes, false, &txSlice);
    if (rc != TB376FC_IPC2_OK) {
        return rc;
    }

    const uint32_t alignedTx = txSlice.size & ~(TB376FC_IPC2_GLINK_ALIGN - 1u);
    if (alignedTx < 64u) {
        return TB376FC_IPC2_ERR_BOUNDS;
    }

    Tb376fcIpc2GlinkDesc *desc = static_cast<Tb376fcIpc2GlinkDesc *>(descSlice.virt);
    if (!descSlice.already_existed) {
        desc->tx_head = 0u;
        desc->tx_tail = 0u;
        desc->rx_tail = 0u;
        desc->rx_head = 0u;
    } else {
        // Warm-init / SSR re-attach: sync local cursors to valid peer cursors so the
        // FIFOs start empty without phantom TX bytes or stale RX replay; reset to 0 if OOB.
        const uint32_t peerTxTail = desc->tx_tail;
        if (peerTxTail < alignedTx) {
            desc->tx_head = peerTxTail;
        } else {
            desc->tx_tail = 0u;
            desc->tx_head = 0u;
        }

        Tb376fcIpc2SmemSlice rxSlice;
        if (tb376fc_ipc2_smem_get_item(
                smem_virt, smem_bytes, remote_host,
                TB376FC_IPC2_SMEM_ITEM_GLINK_FIFO_1, &rxSlice) == TB376FC_IPC2_OK &&
            rxSlice.size >= 64u) {
            const uint32_t alignedRx = rxSlice.size & ~(TB376FC_IPC2_GLINK_ALIGN - 1u);
            const uint32_t peerRxHead = desc->rx_head;
            if (peerRxHead < alignedRx) {
                desc->rx_tail = peerRxHead;
            } else {
                desc->rx_head = 0u;
                desc->rx_tail = 0u;
            }
        } else {
            desc->rx_head = 0u;
            desc->rx_tail = 0u;
        }
    }
    ipc2FullBarrier();

    rc = tb376fc_ipc2_glink_fifo_init(
        &xprt->tx_fifo,
        static_cast<uint8_t *>(txSlice.virt),
        alignedTx,
        &desc->tx_tail,
        &desc->tx_head);
    if (rc != TB376FC_IPC2_OK) {
        return rc;
    }

    xprt->smem_virt = smem_virt;
    xprt->smem_bytes = smem_bytes;
    xprt->smem_desc = desc;
    xprt->ipcc_ops = mmio_ops;
    xprt->remote_host = remote_host;
    xprt->ipcc_client = ipcc_client;
    xprt->ipcc_signal = ipcc_signal;
    xprt->auto_handshake = auto_handshake;
    xprt->next_lcid = 1u;
    maybeLazyBindRxFifo(xprt);
    return TB376FC_IPC2_OK;
}

extern "C" int tb376fc_ipc2_glink_send_version(Tb376fcIpc2GlinkTransport *xprt, uint32_t features) {
    if (!xprt) {
        return TB376FC_IPC2_ERR_ARG;
    }
    xprt->local_features = features;
    uint8_t hdr[8];
    wrLe16(hdr + 0u, TB376FC_IPC2_GLINK_CMD_VERSION);
    wrLe16(hdr + 2u, TB376FC_IPC2_GLINK_PROTO_VER);
    wrLe32(hdr + 4u, features);
    const int rc = glinkWriteFrame(xprt, hdr, 8u, nullptr, 0u);
    if (rc == TB376FC_IPC2_OK) {
        xprt->version_sent = true;
    }
    return rc;
}

extern "C" int tb376fc_ipc2_glink_send_version_ack(
    Tb376fcIpc2GlinkTransport *xprt,
    uint16_t version,
    uint32_t features) {
    if (!xprt) {
        return TB376FC_IPC2_ERR_ARG;
    }
    uint8_t hdr[8];
    wrLe16(hdr + 0u, TB376FC_IPC2_GLINK_CMD_VERSION_ACK);
    wrLe16(hdr + 2u, version);
    wrLe32(hdr + 4u, features);
    return glinkWriteFrame(xprt, hdr, 8u, nullptr, 0u);
}

extern "C" int tb376fc_ipc2_glink_open_channel(
    Tb376fcIpc2GlinkTransport *xprt,
    const char *name,
    uint16_t *out_lcid) {
    if (!xprt || !name || !out_lcid || name[0] == '\0') {
        return TB376FC_IPC2_ERR_ARG;
    }
    size_t nlen = 0u;
    while (name[nlen] != '\0') {
        ++nlen;
        if (nlen >= TB376FC_IPC2_GLINK_MAX_NAME) {
            return TB376FC_IPC2_ERR_BOUNDS;
        }
    }
    Tb376fcIpc2GlinkChannel *ch = findChByName(xprt, name);
    bool freshlyAllocated = false;
    if (!ch) {
        ch = allocChSlot(xprt);
        if (!ch) {
            return TB376FC_IPC2_ERR_NO_SPACE;
        }
        copyMem(ch->name, name, nlen + 1u);
        freshlyAllocated = true;
    }
    const uint16_t prevLcid = ch->lcid;
    uint16_t lcid = prevLcid;
    if (lcid == 0u) {
        if (xprt->next_lcid == 0u) {
            xprt->next_lcid = 1u;
        }
        lcid = xprt->next_lcid;
    }

    uint8_t hdr[8];
    wrLe16(hdr + 0u, TB376FC_IPC2_GLINK_CMD_OPEN);
    wrLe16(hdr + 2u, lcid);
    wrLe32(hdr + 4u, static_cast<uint32_t>(nlen + 1u));
    const uint32_t headBefore = (xprt->tx_fifo.head != nullptr) ? *xprt->tx_fifo.head : 0u;
    const int rc = glinkWriteFrame(
        xprt, hdr, 8u, reinterpret_cast<const uint8_t *>(ch->name), static_cast<uint32_t>(nlen + 1u));
    const bool headCommitted = (xprt->tx_fifo.head != nullptr && *xprt->tx_fifo.head != headBefore);
    if (rc != TB376FC_IPC2_OK && !headCommitted) {
        if (freshlyAllocated) {
            zeroMem(ch, sizeof(*ch));
        }
        return rc;
    }
    if (prevLcid == 0u) {
        ch->lcid = lcid;
        xprt->next_lcid = static_cast<uint16_t>(xprt->next_lcid + 1u);
        if (xprt->next_lcid == 0u) {
            xprt->next_lcid = 1u;
        }
    }
    ch->local_open = true;
    ch->local_open_acked = false;
    if (rc != TB376FC_IPC2_OK) {
        // CMD_OPEN(lcid) is already committed in the SMEM TX FIFO; preserve lcid and
        // local_open so subsequent opens never reuse lcid and future peer OPEN_ACK matches.
        *out_lcid = ch->lcid;
        return rc;
    }
    if (xprt->auto_handshake && ch->remote_open && !ch->remote_open_acked && ch->rcid != 0u) {
        if (tb376fc_ipc2_glink_send_open_ack(xprt, ch->rcid) == TB376FC_IPC2_OK) {
            ch->remote_open_acked = true;
        }
    }
    *out_lcid = ch->lcid;
    return TB376FC_IPC2_OK;
}

extern "C" int tb376fc_ipc2_glink_send_open_ack(Tb376fcIpc2GlinkTransport *xprt, uint16_t rcid) {
    if (!xprt || rcid == 0u) {
        return TB376FC_IPC2_ERR_ARG;
    }
    uint8_t hdr[8];
    wrLe16(hdr + 0u, TB376FC_IPC2_GLINK_CMD_OPEN_ACK);
    wrLe16(hdr + 2u, rcid);
    wrLe32(hdr + 4u, 0u);
    const int rc = glinkWriteFrame(xprt, hdr, 8u, nullptr, 0u);
    if (rc == TB376FC_IPC2_OK) {
        if (Tb376fcIpc2GlinkChannel *ch = findChByRcid(xprt, rcid)) {
            ch->remote_open_acked = true;
        }
    }
    return rc;
}

extern "C" int tb376fc_ipc2_glink_close_channel(Tb376fcIpc2GlinkTransport *xprt, uint16_t lcid) {
    Tb376fcIpc2GlinkChannel *ch = findChByLcid(xprt, lcid);
    if (!ch) {
        return TB376FC_IPC2_ERR_NOT_FOUND;
    }
    uint8_t hdr[8];
    wrLe16(hdr + 0u, TB376FC_IPC2_GLINK_CMD_CLOSE);
    wrLe16(hdr + 2u, lcid);
    wrLe32(hdr + 4u, 0u);
    const int rc = glinkWriteFrame(xprt, hdr, 8u, nullptr, 0u);
    if (rc == TB376FC_IPC2_OK) {
        ch->local_open = false;
        ch->local_open_acked = false;
    }
    return rc;
}

extern "C" int tb376fc_ipc2_glink_send_close_ack(Tb376fcIpc2GlinkTransport *xprt, uint16_t rcid) {
    if (!xprt || rcid == 0u) {
        return TB376FC_IPC2_ERR_ARG;
    }
    uint8_t hdr[8];
    wrLe16(hdr + 0u, TB376FC_IPC2_GLINK_CMD_CLOSE_ACK);
    wrLe16(hdr + 2u, rcid);
    wrLe32(hdr + 4u, 0u);
    return glinkWriteFrame(xprt, hdr, 8u, nullptr, 0u);
}

extern "C" int tb376fc_ipc2_glink_send_rx_intent_req(
    Tb376fcIpc2GlinkTransport *xprt,
    uint16_t lcid,
    uint32_t req_size) {
    if (!xprt || req_size == 0u || !findChByLcid(xprt, lcid)) {
        return TB376FC_IPC2_ERR_ARG;
    }
    uint8_t hdr[8];
    wrLe16(hdr + 0u, TB376FC_IPC2_GLINK_CMD_RX_INTENT_REQ);
    wrLe16(hdr + 2u, lcid);
    wrLe32(hdr + 4u, req_size);
    return glinkWriteFrame(xprt, hdr, 8u, nullptr, 0u);
}

static int glinkSendRxIntentReqAckByLcid(
    Tb376fcIpc2GlinkTransport *xprt,
    uint16_t lcid,
    bool granted) {
    uint8_t hdr[8];
    wrLe16(hdr + 0u, TB376FC_IPC2_GLINK_CMD_RX_INTENT_REQ_ACK);
    wrLe16(hdr + 2u, lcid);
    wrLe32(hdr + 4u, granted ? 1u : 0u);
    return glinkWriteFrame(xprt, hdr, 8u, nullptr, 0u);
}

extern "C" int tb376fc_ipc2_glink_send_rx_intent_req_ack(
    Tb376fcIpc2GlinkTransport *xprt,
    uint16_t rcid,
    bool granted) {
    if (!xprt || rcid == 0u) {
        return TB376FC_IPC2_ERR_ARG;
    }
    // Verified in qcom_glink.ko:0x22f0..0x2304: CMD_RX_INTENT_REQ_ACK (8) carries channel->lcid on wire!
    // Resolve remote CID first so lcid/rcid namespace collisions never target the wrong channel.
    uint16_t wireCid = rcid;
    if (Tb376fcIpc2GlinkChannel *ch = findChByRcid(xprt, rcid)) {
        if (ch->lcid != 0u) {
            wireCid = ch->lcid;
        }
    } else if (Tb376fcIpc2GlinkChannel *chByLcid = findChByLcid(xprt, rcid)) {
        wireCid = chByLcid->lcid;
    }
    return glinkSendRxIntentReqAckByLcid(xprt, wireCid, granted);
}

extern "C" int tb376fc_ipc2_glink_post_rx_intent(
    Tb376fcIpc2GlinkTransport *xprt,
    uint16_t lcid,
    uint32_t size,
    uint32_t *out_iid) {
    if (!xprt || !out_iid || size == 0u) {
        return TB376FC_IPC2_ERR_ARG;
    }
    Tb376fcIpc2GlinkChannel *ch = findChByLcid(xprt, lcid);
    if (!ch) {
        return TB376FC_IPC2_ERR_NOT_FOUND;
    }
    Tb376fcIpc2GlinkIntent *slot = nullptr;
    for (uint32_t i = 0u; i < TB376FC_IPC2_GLINK_MAX_INTENTS; ++i) {
        if (!ch->local_intents[i].in_use) {
            slot = &ch->local_intents[i];
            break;
        }
    }
    if (!slot) {
        return TB376FC_IPC2_ERR_NO_SPACE;
    }
    const uint32_t iid = ch->next_local_iid++;
    uint8_t pkt[16];
    wrLe16(pkt + 0u, TB376FC_IPC2_GLINK_CMD_RX_INTENT);
    wrLe16(pkt + 2u, lcid);
    wrLe32(pkt + 4u, 1u);
    wrLe32(pkt + 8u, size);
    wrLe32(pkt + 12u, iid);
    const int rc = glinkWriteFrame(xprt, pkt, 16u, nullptr, 0u);
    if (rc != TB376FC_IPC2_OK) {
        return rc;
    }
    slot->iid = iid;
    slot->size = size;
    slot->in_use = true;
    *out_iid = iid;
    return TB376FC_IPC2_OK;
}

extern "C" int tb376fc_ipc2_glink_send_rx_done(
    Tb376fcIpc2GlinkTransport *xprt,
    uint16_t lcid,
    uint32_t iid,
    bool reuse) {
    if (!xprt || lcid == 0u || iid == 0u) {
        return TB376FC_IPC2_ERR_ARG;
    }
    Tb376fcIpc2GlinkChannel *ch = findChByLcid(xprt, lcid);
    if (!ch) {
        ch = findChByRcid(xprt, lcid);
    }
    uint8_t hdr[8];
    wrLe16(hdr + 0u, reuse ? TB376FC_IPC2_GLINK_CMD_RX_DONE_W_REUSE : TB376FC_IPC2_GLINK_CMD_RX_DONE);
    wrLe16(hdr + 2u, lcid);
    wrLe32(hdr + 4u, iid);
    const int rc = glinkWriteFrame(xprt, hdr, 8u, nullptr, 0u);
    if (rc == TB376FC_IPC2_OK && ch && !reuse) {
        for (uint32_t i = 0u; i < TB376FC_IPC2_GLINK_MAX_INTENTS; ++i) {
            if (ch->local_intents[i].in_use && ch->local_intents[i].iid == iid) {
                ch->local_intents[i].in_use = false;
                break;
            }
        }
    }
    return rc;
}

extern "C" int tb376fc_ipc2_glink_send_tx_data(
    Tb376fcIpc2GlinkTransport *xprt,
    uint16_t lcid,
    const void *payload,
    uint32_t payload_len,
    uint32_t max_chunk_bytes) {
    if (!xprt || !payload || payload_len == 0u) {
        return TB376FC_IPC2_ERR_ARG;
    }
    Tb376fcIpc2GlinkChannel *ch = findChByLcid(xprt, lcid);
    if (!ch || !ch->local_open) {
        return TB376FC_IPC2_ERR_NOT_READY;
    }

    // On SMEM GLINK (qcom_glink_smem.ko:0x28c intentless=0), BIT(0) is GLINK_FEATURE_INTENT_REUSE, NOT intentless!
    const bool intentless = (xprt->smem_virt == nullptr) &&
                            ((xprt->negotiated_features & TB376FC_IPC2_GLINK_FEAT_INTENTLESS) != 0u);
    Tb376fcIpc2GlinkIntent *intent = nullptr;
    uint32_t chosenIid = 0u;
    if (!intentless) {
        // Best-fit smallest remote intent >= payload_len (matches qcom_glink.ko:0x425c..0x4284)
        for (uint32_t i = 0u; i < TB376FC_IPC2_GLINK_MAX_INTENTS; ++i) {
            if (ch->remote_intents[i].in_use && ch->remote_intents[i].size >= payload_len) {
                if (!intent || ch->remote_intents[i].size < intent->size) {
                    intent = &ch->remote_intents[i];
                    chosenIid = intent->iid;
                    if (intent->size == payload_len) {
                        break;
                    }
                }
            }
        }
        if (!intent) {
            return TB376FC_IPC2_ERR_NOT_READY;
        }
    }

    const uint32_t chunkLim = (max_chunk_bytes > 0u) ? max_chunk_bytes : payload_len;
    uint64_t totalWire = 0ull;
    uint32_t simOff = 0u;
    while (simOff < payload_len) {
        const uint32_t rem = payload_len - simOff;
        const uint32_t csz = (rem <= chunkLim) ? rem : chunkLim;
        const uint32_t wlen = tb376fc_ipc2_glink_align8(16u + csz);
        if (wlen == 0u) {
            return TB376FC_IPC2_ERR_OVERFLOW;
        }
        totalWire += wlen;
        simOff += csz;
    }
    if (totalWire > tb376fc_ipc2_glink_fifo_avail_write(&xprt->tx_fifo)) {
        return TB376FC_IPC2_ERR_NO_SPACE;
    }

    const uint8_t *src = static_cast<const uint8_t *>(payload);
    uint32_t off = 0u;
    bool firstChunk = true;
    while (off < payload_len) {
        const uint32_t rem = payload_len - off;
        const uint32_t csz = (rem <= chunkLim) ? rem : chunkLim;
        const uint32_t left = rem - csz;

        uint8_t hdr[16];
        wrLe16(hdr + 0u, firstChunk ? TB376FC_IPC2_GLINK_CMD_TX_DATA : TB376FC_IPC2_GLINK_CMD_TX_DATA_CONT);
        wrLe16(hdr + 2u, lcid);
        wrLe32(hdr + 4u, chosenIid);
        wrLe32(hdr + 8u, csz);
        wrLe32(hdr + 12u, left);

        const uint32_t headBefore = *xprt->tx_fifo.head;
        const int rc = glinkWriteFrame(xprt, hdr, 16u, src + off, csz);
        if (firstChunk && intent && (*xprt->tx_fifo.head != headBefore)) {
            intent->in_use = false;
        }
        if (rc != TB376FC_IPC2_OK) {
            return rc;
        }
        off += csz;
        firstChunk = false;
    }

    if (intent) {
        intent->in_use = false;
    }
    return TB376FC_IPC2_OK;
}

extern "C" int tb376fc_ipc2_glink_poll_rx(
    Tb376fcIpc2GlinkTransport *xprt,
    void *payload_out,
    uint32_t payload_cap,
    Tb376fcIpc2GlinkEvent *out_event) {
    if (!xprt || !out_event) {
        return TB376FC_IPC2_ERR_ARG;
    }
    zeroMem(out_event, sizeof(*out_event));
    maybeLazyBindRxFifo(xprt);

    const uint32_t avail = tb376fc_ipc2_glink_fifo_avail_read(&xprt->rx_fifo);
    if (avail < TB376FC_IPC2_GLINK_HDR_BYTES) {
        return TB376FC_IPC2_ERR_NOT_FOUND;
    }

    uint8_t hdr[8];
    int rc = tb376fc_ipc2_glink_fifo_peek(&xprt->rx_fifo, 0u, hdr, 8u);
    if (rc != TB376FC_IPC2_OK) {
        return rc;
    }
    const uint16_t cmd = rdLe16(hdr + 0u);
    const uint16_t param1 = rdLe16(hdr + 2u);
    const uint32_t param2 = rdLe32(hdr + 4u);

    out_event->cmd = cmd;
    out_event->cid = param1;
    out_event->param2 = param2;

    if (cmd == TB376FC_IPC2_GLINK_CMD_OPEN) {
        if (param2 == 0u || param2 > TB376FC_IPC2_GLINK_MAX_NAME) {
            return TB376FC_IPC2_ERR_FORMAT;
        }
        const uint32_t wireLen = tb376fc_ipc2_glink_align8(8u + param2);
        if (avail < wireLen) {
            return TB376FC_IPC2_ERR_NOT_FOUND;
        }
        char nameBuf[TB376FC_IPC2_GLINK_MAX_NAME];
        zeroMem(nameBuf, sizeof(nameBuf));
        rc = tb376fc_ipc2_glink_fifo_peek(&xprt->rx_fifo, 8u, nameBuf, param2);
        if (rc != TB376FC_IPC2_OK) {
            return rc;
        }
        nameBuf[TB376FC_IPC2_GLINK_MAX_NAME - 1u] = '\0';
        (void)tb376fc_ipc2_glink_fifo_pop(&xprt->rx_fifo, nullptr, wireLen);

        Tb376fcIpc2GlinkChannel *ch = findChByName(xprt, nameBuf);
        if (!ch) {
            ch = allocChSlot(xprt);
        }
        if (ch) {
            copyMem(ch->name, nameBuf, TB376FC_IPC2_GLINK_MAX_NAME);
            ch->rcid = param1;
            ch->remote_open = true;
            if (xprt->auto_handshake && !ch->remote_open_acked && (ch->local_open || xprt->smem_virt != nullptr)) {
                (void)tb376fc_ipc2_glink_send_open_ack(xprt, param1);
            }
        }
        copyMem(out_event->channel_name, nameBuf, TB376FC_IPC2_GLINK_MAX_NAME);
        xprt->rx_packets += 1u;
        return TB376FC_IPC2_OK;
    }

    if (cmd == TB376FC_IPC2_GLINK_CMD_RX_INTENT) {
        // ADSP qcom,gpr (<512 20>) & WPSS IPCRTR send >16 intents in one CMD_RX_INTENT batch.
        // Never reject count > 16 with ERR_FORMAT; always pop full 8 + param2 * 8 bytes and keep best 16 slots.
        // Circular FIFO capacity is strictly (rx_fifo.size - 8) bytes; anything larger can never arrive.
        const uint32_t maxWireLen = (xprt->rx_fifo.size > TB376FC_IPC2_GLINK_ALIGN)
            ? (xprt->rx_fifo.size - TB376FC_IPC2_GLINK_ALIGN)
            : 0u;
        const uint32_t maxPairsInFifo = (maxWireLen > 8u) ? ((maxWireLen - 8u) / 8u) : 0u;
        if (param2 == 0u || param2 > maxPairsInFifo) {
            return TB376FC_IPC2_ERR_FORMAT;
        }
        const uint32_t wireLen = 8u + (param2 * 8u);
        if (avail < wireLen) {
            return TB376FC_IPC2_ERR_NOT_FOUND;
        }
        Tb376fcIpc2GlinkChannel *ch = findChByRcid(xprt, param1);
        if (!ch) {
            ch = findChByLcid(xprt, param1);
        }
        for (uint32_t k = 0u; k < param2; ++k) {
            uint8_t pair[8];
            rc = tb376fc_ipc2_glink_fifo_peek(&xprt->rx_fifo, 8u + (k * 8u), pair, 8u);
            if (rc != TB376FC_IPC2_OK) {
                return rc;
            }
            const uint32_t iSz = rdLe32(pair + 0u);
            const uint32_t iId = rdLe32(pair + 4u);
            if (ch && iSz > 0u) {
                bool stored = false;
                for (uint32_t s = 0u; s < TB376FC_IPC2_GLINK_MAX_INTENTS; ++s) {
                    if (ch->remote_intents[s].iid == iId && ch->remote_intents[s].size > 0u) {
                        ch->remote_intents[s].size = iSz;
                        ch->remote_intents[s].in_use = true;
                        stored = true;
                        break;
                    }
                }
                if (!stored) {
                    for (uint32_t s = 0u; s < TB376FC_IPC2_GLINK_MAX_INTENTS; ++s) {
                        if (!ch->remote_intents[s].in_use) {
                            ch->remote_intents[s].size = iSz;
                            ch->remote_intents[s].iid = iId;
                            ch->remote_intents[s].in_use = true;
                            stored = true;
                            break;
                        }
                    }
                }
                if (!stored) {
                    // All 16 slots occupied: if this intent is larger than the smallest active slot, replace it
                    uint32_t minIdx = TB376FC_IPC2_GLINK_MAX_INTENTS;
                    uint32_t minSz = iSz;
                    for (uint32_t s = 0u; s < TB376FC_IPC2_GLINK_MAX_INTENTS; ++s) {
                        if (ch->remote_intents[s].size < minSz) {
                            minSz = ch->remote_intents[s].size;
                            minIdx = s;
                        }
                    }
                    if (minIdx < TB376FC_IPC2_GLINK_MAX_INTENTS) {
                        ch->remote_intents[minIdx].size = iSz;
                        ch->remote_intents[minIdx].iid = iId;
                        ch->remote_intents[minIdx].in_use = true;
                    }
                }
            }
        }
        (void)tb376fc_ipc2_glink_fifo_pop(&xprt->rx_fifo, nullptr, wireLen);
        xprt->rx_packets += 1u;
        return TB376FC_IPC2_OK;
    }

    if (cmd == 10u) {
        // qcom_glink.ko:0x610..0xa3c: GLINK_CMD_TX_DATA_ZERO_COPY is 24 bytes (0x18), NOT 8 bytes!
        if (avail < 24u) {
            return TB376FC_IPC2_ERR_NOT_FOUND;
        }
        (void)tb376fc_ipc2_glink_fifo_pop(&xprt->rx_fifo, nullptr, 24u);
        xprt->rx_packets += 1u;
        return TB376FC_IPC2_OK;
    }

    if (cmd == TB376FC_IPC2_GLINK_CMD_TX_DATA || cmd == TB376FC_IPC2_GLINK_CMD_TX_DATA_CONT) {
        if (avail < 16u) {
            return TB376FC_IPC2_ERR_NOT_FOUND;
        }
        uint8_t meta[8];
        rc = tb376fc_ipc2_glink_fifo_peek(&xprt->rx_fifo, 8u, meta, 8u);
        if (rc != TB376FC_IPC2_OK) {
            return rc;
        }
        const uint32_t chunkSize = rdLe32(meta + 0u);
        const uint32_t leftSize = rdLe32(meta + 4u);
        const uint32_t maxWireLen = (xprt->rx_fifo.size > TB376FC_IPC2_GLINK_ALIGN)
            ? (xprt->rx_fifo.size - TB376FC_IPC2_GLINK_ALIGN)
            : 0u;
        if (chunkSize > UINT32_MAX - 24u) {
            return TB376FC_IPC2_ERR_FORMAT;
        }
        const uint32_t wireLen = tb376fc_ipc2_glink_align8(16u + chunkSize);
        if (wireLen < 16u + chunkSize) {
            return TB376FC_IPC2_ERR_OVERFLOW;
        }
        if (wireLen > maxWireLen) {
            return TB376FC_IPC2_ERR_FORMAT;
        }
        if (avail < wireLen) {
            return TB376FC_IPC2_ERR_NOT_FOUND;
        }

        Tb376fcIpc2GlinkChannel *ch = findChByRcid(xprt, param1);
        if (!ch) {
            ch = findChByLcid(xprt, param1);
        }

        out_event->chunk_size = chunkSize;
        out_event->left_size = leftSize;

        int rxStatus = TB376FC_IPC2_OK;
        if (cmd == TB376FC_IPC2_GLINK_CMD_TX_DATA && leftSize == 0u && (!ch || !ch->reasm_active)) {
            out_event->message_size = chunkSize;
            out_event->message_complete = true;
            if (payload_out && payload_cap > 0u && chunkSize > 0u) {
                const uint32_t toCopy = (chunkSize <= payload_cap) ? chunkSize : payload_cap;
                rc = tb376fc_ipc2_glink_fifo_peek(&xprt->rx_fifo, 16u, payload_out, toCopy);
                if (rc != TB376FC_IPC2_OK) {
                    rxStatus = rc;
                } else {
                    out_event->payload_copied = toCopy;
                }
            }
        } else if (ch) {
            if (cmd == TB376FC_IPC2_GLINK_CMD_TX_DATA) {
                if (chunkSize > TB376FC_IPC2_GLINK_REASM_CAP ||
                    leftSize > TB376FC_IPC2_GLINK_REASM_CAP - chunkSize) {
                    ch->reasm_active = false;
                    ch->reasm_len = 0u;
                    ch->reasm_expected_left = 0u;
                    rxStatus = TB376FC_IPC2_ERR_OVERFLOW;
                } else {
                    ch->reasm_active = true;
                    ch->reasm_iid = param2;
                    ch->reasm_len = 0u;
                    ch->reasm_expected_left = chunkSize + leftSize;
                }
            } else {
                if (!ch->reasm_active || ch->reasm_iid != param2 ||
                    leftSize > ch->reasm_expected_left ||
                    chunkSize != ch->reasm_expected_left - leftSize) {
                    ch->reasm_active = false;
                    ch->reasm_len = 0u;
                    ch->reasm_expected_left = 0u;
                    rxStatus = TB376FC_IPC2_ERR_FORMAT;
                }
            }
            if (rxStatus == TB376FC_IPC2_OK &&
                chunkSize > TB376FC_IPC2_GLINK_REASM_CAP - ch->reasm_len) {
                ch->reasm_active = false;
                ch->reasm_len = 0u;
                ch->reasm_expected_left = 0u;
                rxStatus = TB376FC_IPC2_ERR_OVERFLOW;
            }
            if (rxStatus == TB376FC_IPC2_OK) {
                rc = tb376fc_ipc2_glink_fifo_peek(
                    &xprt->rx_fifo, 16u, ch->reasm_buf + ch->reasm_len, chunkSize);
                if (rc != TB376FC_IPC2_OK) {
                    ch->reasm_active = false;
                    ch->reasm_len = 0u;
                    ch->reasm_expected_left = 0u;
                    rxStatus = rc;
                } else {
                    ch->reasm_len += chunkSize;
                    ch->reasm_expected_left = leftSize;
                    if (leftSize == 0u) {
                        out_event->message_size = ch->reasm_len;
                        out_event->message_complete = true;
                        if (payload_out && payload_cap > 0u) {
                            const uint32_t toCopy = (ch->reasm_len <= payload_cap) ? ch->reasm_len : payload_cap;
                            copyMem(payload_out, ch->reasm_buf, toCopy);
                            out_event->payload_copied = toCopy;
                        }
                        ch->reasm_active = false;
                    }
                }
            }
        }

        // Always consume the complete wire frame so a single oversized/malformed packet never wedges rx_fifo.
        (void)tb376fc_ipc2_glink_fifo_pop(&xprt->rx_fifo, nullptr, wireLen);
        if (rxStatus == TB376FC_IPC2_OK) {
            xprt->rx_packets += 1u;
        }
        return rxStatus;
    }

    (void)tb376fc_ipc2_glink_fifo_pop(&xprt->rx_fifo, nullptr, 8u);
    if (cmd == TB376FC_IPC2_GLINK_CMD_VERSION) {
        const uint32_t commonFeat = param2 & xprt->local_features;
        xprt->negotiated_features = commonFeat;
        if (xprt->auto_handshake && param1 == TB376FC_IPC2_GLINK_PROTO_VER) {
            if (xprt->smem_virt != nullptr && !xprt->version_sent) {
                (void)tb376fc_ipc2_glink_send_version(xprt, xprt->local_features);
            }
            (void)tb376fc_ipc2_glink_send_version_ack(xprt, TB376FC_IPC2_GLINK_PROTO_VER, commonFeat);
        }
    } else if (cmd == TB376FC_IPC2_GLINK_CMD_VERSION_ACK) {
        xprt->version_acked = (param1 == TB376FC_IPC2_GLINK_PROTO_VER);
        xprt->negotiated_features = param2;
    } else if (cmd == TB376FC_IPC2_GLINK_CMD_OPEN_ACK) {
        if (Tb376fcIpc2GlinkChannel *ch = findChByLcid(xprt, param1)) {
            ch->local_open_acked = true;
        }
    } else if (cmd == TB376FC_IPC2_GLINK_CMD_RX_INTENT_REQ) {
        if (xprt->auto_handshake && xprt->smem_virt != nullptr) {
            Tb376fcIpc2GlinkChannel *ch = findChByRcid(xprt, param1);
            if (!ch) {
                ch = findChByLcid(xprt, param1);
            }
            if (ch && ch->lcid != 0u) {
                bool hasSuitable = false;
                for (uint32_t s = 0u; s < TB376FC_IPC2_GLINK_MAX_INTENTS; ++s) {
                    if (ch->local_intents[s].in_use && ch->local_intents[s].size >= param2) {
                        hasSuitable = true;
                        break;
                    }
                }
                bool ok = hasSuitable;
                if (!hasSuitable && param2 > 0u) {
                    uint32_t newIid = 0u;
                    const uint32_t allocSz = (param2 < 4096u) ? 4096u : param2;
                    ok = (tb376fc_ipc2_glink_post_rx_intent(xprt, ch->lcid, allocSz, &newIid) == TB376FC_IPC2_OK);
                }
                (void)glinkSendRxIntentReqAckByLcid(xprt, ch->lcid, ok);
            }
        }
    } else if (cmd == TB376FC_IPC2_GLINK_CMD_READ_NOTIF) {
        if (xprt->auto_handshake && xprt->smem_virt != nullptr) {
            (void)glinkKickIpcc(xprt);
        }
    } else if (cmd == TB376FC_IPC2_GLINK_CMD_CLOSE) {
        if (Tb376fcIpc2GlinkChannel *ch = findChByRcid(xprt, param1)) {
            ch->remote_open = false;
            ch->remote_open_acked = false;
            if (xprt->auto_handshake) {
                (void)tb376fc_ipc2_glink_send_close_ack(xprt, param1);
            }
        }
    } else if (cmd == TB376FC_IPC2_GLINK_CMD_RX_DONE || cmd == TB376FC_IPC2_GLINK_CMD_RX_DONE_W_REUSE) {
        Tb376fcIpc2GlinkChannel *ch = findChByRcid(xprt, param1);
        if (!ch) {
            ch = findChByLcid(xprt, param1);
        }
        if (ch) {
            if (cmd == TB376FC_IPC2_GLINK_CMD_RX_DONE_W_REUSE) {
                for (uint32_t s = 0u; s < TB376FC_IPC2_GLINK_MAX_INTENTS; ++s) {
                    if (ch->remote_intents[s].iid == param2 && ch->remote_intents[s].size > 0u) {
                        ch->remote_intents[s].in_use = true;
                        break;
                    }
                }
            } else {
                // Peer CMD_RX_DONE (6) retires a remote intent (never clobber our local_intents!).
                for (uint32_t s = 0u; s < TB376FC_IPC2_GLINK_MAX_INTENTS; ++s) {
                    if (ch->remote_intents[s].iid == param2) {
                        ch->remote_intents[s].in_use = false;
                        ch->remote_intents[s].size = 0u;
                        ch->remote_intents[s].iid = 0u;
                        break;
                    }
                }
            }
        }
    }
    xprt->rx_packets += 1u;
    return TB376FC_IPC2_OK;
}

// ============================================================================
// 6. 32-bit apps_smmu@15000000 Stage-1 4K Dynamic Page Table & IOVA Manager
// ============================================================================

namespace {

static inline uint32_t decodeSmmuAddrBits(uint32_t code) {
    switch (code & 0xfu) {
        case 0u: return 32u;
        case 1u: return 36u;
        case 2u: return 40u;
        case 3u: return 42u;
        case 4u: return 44u;
        case 5u: return 48u;
        default: return 0u;
    }
}

static inline uint32_t encodeSmmuPasize(uint32_t oasBits) {
    if (oasBits >= 48u) return 5u;
    if (oasBits >= 44u) return 4u;
    if (oasBits >= 42u) return 3u;
    if (oasBits >= 40u) return 2u;
    return 1u;
}

static inline bool isReservedP3Bank(uint32_t bank) {
    return bank == TB376FC_IPC2_SMMU_BANK_PCIE_QTB ||
           bank == TB376FC_IPC2_SMMU_BANK_LPASS_PRIMARY ||
           bank == TB376FC_IPC2_SMMU_BANK_LPASS_SECOND;
}

static uint64_t *ptPageVirt(const Tb376fcIpc2SmmuDomain *dom, uint32_t idx) {
    if (!dom || !dom->pool_virt || idx >= dom->total_pages) {
        return nullptr;
    }
    uint8_t *base = static_cast<uint8_t *>(dom->pool_virt);
    return reinterpret_cast<uint64_t *>(
        base + static_cast<size_t>(idx) * static_cast<size_t>(TB376FC_IPC2_SMMU_PAGE_SIZE));
}

static int32_t ptPaToIndex(const Tb376fcIpc2SmmuDomain *dom, uint64_t tablePa) {
    if (!dom || tablePa < dom->pool_phys) {
        return -1;
    }
    const uint64_t off = tablePa - dom->pool_phys;
    if ((off & TB376FC_IPC2_SMMU_PAGE_MASK) != 0ull || off >= dom->pool_bytes) {
        return -1;
    }
    const uint32_t idx = static_cast<uint32_t>(off / TB376FC_IPC2_SMMU_PAGE_SIZE);
    if (idx >= dom->total_pages) {
        return -1;
    }
    const uint64_t word = dom->page_alloc_bitmap[idx / 64u];
    if (((word >> (idx & 63u)) & 1ull) == 0ull) {
        return -1;
    }
    return static_cast<int32_t>(idx);
}

static uint64_t *ptPaToVirt(const Tb376fcIpc2SmmuDomain *dom, uint64_t tablePa) {
    const int32_t idx = ptPaToIndex(dom, tablePa);
    return (idx >= 0) ? ptPageVirt(dom, static_cast<uint32_t>(idx)) : nullptr;
}

static int allocPtPage(Tb376fcIpc2SmmuDomain *dom, uint64_t **outVirt, uint64_t *outPa) {
    for (uint32_t idx = 1u; idx < dom->total_pages; ++idx) {
        const uint32_t w = idx / 64u;
        const uint64_t bit = UINT64_C(1) << (idx & 63u);
        if ((dom->page_alloc_bitmap[w] & bit) == 0ull) {
            uint64_t *v = ptPageVirt(dom, idx);
            if (!v) {
                return TB376FC_IPC2_ERR_NO_SPACE;
            }
            zeroMem(v, static_cast<size_t>(TB376FC_IPC2_SMMU_PAGE_SIZE));
            dom->page_alloc_bitmap[w] |= bit;
            dom->active_table_pages += 1u;
            *outVirt = v;
            *outPa = dom->pool_phys + static_cast<uint64_t>(idx) * TB376FC_IPC2_SMMU_PAGE_SIZE;
            return TB376FC_IPC2_OK;
        }
    }
    return TB376FC_IPC2_ERR_NO_SPACE;
}

static void freePtPageByPa(Tb376fcIpc2SmmuDomain *dom, uint64_t tablePa) {
    const int32_t idx = ptPaToIndex(dom, tablePa);
    if (idx <= 0) {
        return;
    }
    const uint32_t u = static_cast<uint32_t>(idx);
    if (uint64_t *v = ptPageVirt(dom, u)) {
        zeroMem(v, static_cast<size_t>(TB376FC_IPC2_SMMU_PAGE_SIZE));
    }
    dom->page_alloc_bitmap[u / 64u] &= ~(UINT64_C(1) << (u & 63u));
    if (dom->active_table_pages > 1u) {
        dom->active_table_pages -= 1u;
    }
}

static void deferFreePtPageByPa(
    const Tb376fcIpc2SmmuDomain *dom,
    uint64_t tablePa,
    uint64_t deferredMask[TB376FC_IPC2_SMMU_MAX_POOL_PAGES / 64u],
    bool *hasDeferred) {
    const int32_t idx = ptPaToIndex(dom, tablePa);
    if (idx <= 0) {
        return;
    }
    const uint32_t u = static_cast<uint32_t>(idx);
    if (u >= TB376FC_IPC2_SMMU_MAX_POOL_PAGES) {
        return;
    }
    deferredMask[u / 64u] |= (UINT64_C(1) << (u & 63u));
    if (hasDeferred) {
        *hasDeferred = true;
    }
}

static void releaseDeferredPtPages(
    Tb376fcIpc2SmmuDomain *dom,
    const uint64_t deferredMask[TB376FC_IPC2_SMMU_MAX_POOL_PAGES / 64u]) {
    const uint32_t limit = (dom->total_pages < TB376FC_IPC2_SMMU_MAX_POOL_PAGES)
        ? dom->total_pages
        : TB376FC_IPC2_SMMU_MAX_POOL_PAGES;
    for (uint32_t idx = 1u; idx < limit; ++idx) {
        if ((deferredMask[idx / 64u] & (UINT64_C(1) << (idx & 63u))) != 0ull) {
            const uint64_t pa =
                dom->pool_phys + static_cast<uint64_t>(idx) * TB376FC_IPC2_SMMU_PAGE_SIZE;
            freePtPageByPa(dom, pa);
        }
    }
}

static void quarantineDeferredPtPages(
    Tb376fcIpc2SmmuDomain *dom,
    const uint64_t deferredMask[TB376FC_IPC2_SMMU_MAX_POOL_PAGES / 64u]) {
    const uint32_t limit = (dom->total_pages < TB376FC_IPC2_SMMU_MAX_POOL_PAGES)
        ? dom->total_pages
        : TB376FC_IPC2_SMMU_MAX_POOL_PAGES;
    for (uint32_t idx = 1u; idx < limit; ++idx) {
        const uint32_t w = idx / 64u;
        const uint64_t bit = UINT64_C(1) << (idx & 63u);
        if ((deferredMask[w] & bit) != 0ull && (dom->quarantine_bitmap[w] & bit) == 0ull) {
            dom->quarantine_bitmap[w] |= bit;
            dom->quarantined_pages += 1u;
        }
    }
}

static void releaseQuarantinedPtPages(Tb376fcIpc2SmmuDomain *dom) {
    const uint32_t limit = (dom->total_pages < TB376FC_IPC2_SMMU_MAX_POOL_PAGES)
        ? dom->total_pages
        : TB376FC_IPC2_SMMU_MAX_POOL_PAGES;
    for (uint32_t idx = 1u; idx < limit; ++idx) {
        const uint32_t w = idx / 64u;
        const uint64_t bit = UINT64_C(1) << (idx & 63u);
        if ((dom->quarantine_bitmap[w] & bit) != 0ull) {
            dom->quarantine_bitmap[w] &= ~bit;
            if (dom->quarantined_pages > 0u) {
                dom->quarantined_pages -= 1u;
            }
            const uint64_t pa =
                dom->pool_phys + static_cast<uint64_t>(idx) * TB376FC_IPC2_SMMU_PAGE_SIZE;
            freePtPageByPa(dom, pa);
        }
    }
}

static void cleanPtPage(const Tb376fcIpc2MmioOps *ops, void *pageVirt, uint64_t pagePa) {
    if (ops && ops->cache_clean) {
        ops->cache_clean(ops->ctx, pageVirt, pagePa, static_cast<size_t>(TB376FC_IPC2_SMMU_PAGE_SIZE));
    }
    if (ops) {
        mmioDsb(ops);
    } else {
        ipc2FullBarrier();
    }
}

static void markDirtyPtPageByPa(
    const Tb376fcIpc2SmmuDomain *dom,
    uint64_t dirtyMask[TB376FC_IPC2_SMMU_MAX_POOL_PAGES / 64u],
    uint64_t tablePa) {
    const int32_t idx = ptPaToIndex(dom, tablePa);
    if (idx <= 0) {
        return;
    }
    const uint32_t u = static_cast<uint32_t>(idx);
    if (u >= TB376FC_IPC2_SMMU_MAX_POOL_PAGES) {
        return;
    }
    dirtyMask[u / 64u] |= (UINT64_C(1) << (u & 63u));
}

static void cleanDirtyPtMask(
    const Tb376fcIpc2SmmuDomain *dom,
    const Tb376fcIpc2MmioOps *ops,
    const uint64_t dirtyMask[TB376FC_IPC2_SMMU_MAX_POOL_PAGES / 64u]) {
    if (!ops || !ops->cache_clean) {
        return;
    }
    const uint32_t limit = (dom->total_pages < TB376FC_IPC2_SMMU_MAX_POOL_PAGES)
        ? dom->total_pages
        : TB376FC_IPC2_SMMU_MAX_POOL_PAGES;
    bool cleanedAny = false;
    for (uint32_t idx = 1u; idx < limit; ++idx) {
        if ((dirtyMask[idx / 64u] & (UINT64_C(1) << (idx & 63u))) != 0ull) {
            if (uint64_t *v = ptPageVirt(dom, idx)) {
                const uint64_t pa =
                    dom->pool_phys + static_cast<uint64_t>(idx) * TB376FC_IPC2_SMMU_PAGE_SIZE;
                ops->cache_clean(ops->ctx, v, pa, static_cast<size_t>(TB376FC_IPC2_SMMU_PAGE_SIZE));
                cleanedAny = true;
            }
        }
    }
    if (cleanedAny) {
        mmioDsb(ops);
    }
}

static void smmuCleanAllTablesBottomUp(
    const Tb376fcIpc2SmmuDomain *dom,
    const Tb376fcIpc2MmioOps *ops) {
    if (!ops) {
        return;
    }
    if (!ops->cache_clean) {
        mmioDsb(ops);
        return;
    }
    uint64_t *l1 = ptPageVirt(dom, 0u);
    if (!l1) {
        mmioDsb(ops);
        return;
    }
    // Strict bottom-up clean order: L3 -> dsb -> L2 -> dsb -> L1 -> dsb.
    bool cleanedL3 = false;
    for (uint32_t l1Idx = 0u; l1Idx < 4u; ++l1Idx) {
        if ((l1[l1Idx] & 0x3ull) != 0x3ull) {
            continue;
        }
        const uint64_t *l2 = ptPaToVirt(dom, l1[l1Idx] & TB376FC_IPC2_LPAE_ADDR_4K_MASK);
        if (!l2) {
            continue;
        }
        for (uint32_t l2Idx = 0u; l2Idx < 512u; ++l2Idx) {
            if ((l2[l2Idx] & 0x3ull) != 0x3ull) {
                continue;
            }
            const uint64_t l3Pa = l2[l2Idx] & TB376FC_IPC2_LPAE_ADDR_4K_MASK;
            uint64_t *l3 = ptPaToVirt(dom, l3Pa);
            if (l3) {
                ops->cache_clean(ops->ctx, l3, l3Pa, static_cast<size_t>(TB376FC_IPC2_SMMU_PAGE_SIZE));
                cleanedL3 = true;
            }
        }
    }
    if (cleanedL3) {
        mmioDsb(ops);
    }

    bool cleanedL2 = false;
    for (uint32_t l1Idx = 0u; l1Idx < 4u; ++l1Idx) {
        if ((l1[l1Idx] & 0x3ull) != 0x3ull) {
            continue;
        }
        const uint64_t l2Pa = l1[l1Idx] & TB376FC_IPC2_LPAE_ADDR_4K_MASK;
        uint64_t *l2 = ptPaToVirt(dom, l2Pa);
        if (l2) {
            ops->cache_clean(ops->ctx, l2, l2Pa, static_cast<size_t>(TB376FC_IPC2_SMMU_PAGE_SIZE));
            cleanedL2 = true;
        }
    }
    if (cleanedL2) {
        mmioDsb(ops);
    }

    ops->cache_clean(ops->ctx, l1, dom->pool_phys, static_cast<size_t>(TB376FC_IPC2_SMMU_PAGE_SIZE));
    mmioDsb(ops);
}

static bool tableIsAllZero(const uint64_t *tbl) {
    for (uint32_t i = 0u; i < 512u; ++i) {
        if (tbl[i] != 0ull) {
            return false;
        }
    }
    return true;
}

static int smmuMap4kInternal(
    Tb376fcIpc2SmmuDomain *dom,
    const Tb376fcIpc2MmioOps *ops,
    uint64_t iova,
    uint64_t pa,
    Tb376fcIpc2SmmuPerm perm,
    Tb376fcIpc2SmmuMemAttr attr,
    uint64_t dirtyL3[TB376FC_IPC2_SMMU_MAX_POOL_PAGES / 64u],
    uint64_t dirtyL2[TB376FC_IPC2_SMMU_MAX_POOL_PAGES / 64u],
    bool *dirtyL1) {
    if (!dom || !dom->initialized) {
        return TB376FC_IPC2_ERR_NOT_READY;
    }
    const uint64_t leafAttrs = tb376fc_ipc2_smmu_make_pte_attrs(perm, attr);
    if (leafAttrs == 0ull) {
        return TB376FC_IPC2_ERR_SMMU_PERM;
    }
    if ((iova & TB376FC_IPC2_SMMU_PAGE_MASK) != 0ull ||
        (pa & TB376FC_IPC2_SMMU_PAGE_MASK) != 0ull ||
        iova < dom->iova_start ||
        iova > dom->iova_end - TB376FC_IPC2_SMMU_PAGE_SIZE) {
        return TB376FC_IPC2_ERR_BOUNDS;
    }
    if (!tb376fc_ipc2_is_valid_dma36_pa(pa, TB376FC_IPC2_SMMU_PAGE_SIZE)) {
        return tb376fc_ipc2_is_forbidden_pa(pa, TB376FC_IPC2_SMMU_PAGE_SIZE)
            ? TB376FC_IPC2_ERR_FORBIDDEN_PA
            : TB376FC_IPC2_ERR_BOUNDS;
    }

    const uint32_t l1Idx = static_cast<uint32_t>((iova >> 30) & 0x3ull);
    const uint32_t l2Idx = static_cast<uint32_t>((iova >> 21) & 0x1ffull);
    const uint32_t l3Idx = static_cast<uint32_t>((iova >> 12) & 0x1ffull);

    uint64_t *l1 = ptPageVirt(dom, 0u);
    if (!l1) {
        return TB376FC_IPC2_ERR_NOT_READY;
    }

    uint64_t *l2 = nullptr;
    uint64_t l2Pa = 0ull;
    bool newL2 = false;
    const uint64_t l1d = l1[l1Idx];
    if ((l1d & 0x3ull) == 0x3ull) {
        l2Pa = l1d & TB376FC_IPC2_LPAE_ADDR_4K_MASK;
        l2 = ptPaToVirt(dom, l2Pa);
        if (!l2) {
            return TB376FC_IPC2_ERR_FORMAT;
        }
    } else if ((l1d & 0x1ull) != 0ull) {
        return TB376FC_IPC2_ERR_ALREADY_MAPPED;
    } else {
        const int rc = allocPtPage(dom, &l2, &l2Pa);
        if (rc != TB376FC_IPC2_OK) {
            return rc;
        }
        newL2 = true;
    }

    uint64_t *l3 = nullptr;
    uint64_t l3Pa = 0ull;
    bool newL3 = false;
    const uint64_t l2d = l2[l2Idx];
    if ((l2d & 0x3ull) == 0x3ull) {
        l3Pa = l2d & TB376FC_IPC2_LPAE_ADDR_4K_MASK;
        l3 = ptPaToVirt(dom, l3Pa);
        if (!l3) {
            if (newL2) {
                freePtPageByPa(dom, l2Pa);
            }
            return TB376FC_IPC2_ERR_FORMAT;
        }
    } else if ((l2d & 0x3ull) == 0x1ull) {
        if (newL2) {
            freePtPageByPa(dom, l2Pa);
        }
        return TB376FC_IPC2_ERR_ALREADY_MAPPED;
    } else {
        const int rc = allocPtPage(dom, &l3, &l3Pa);
        if (rc != TB376FC_IPC2_OK) {
            if (newL2) {
                freePtPageByPa(dom, l2Pa);
            }
            return rc;
        }
        newL3 = true;
    }

    if ((l3[l3Idx] & 0x1ull) != 0ull) {
        if (newL3) {
            freePtPageByPa(dom, l3Pa);
        }
        if (newL2) {
            freePtPageByPa(dom, l2Pa);
        }
        return TB376FC_IPC2_ERR_ALREADY_MAPPED;
    }
    const uint64_t pte = (pa & TB376FC_IPC2_LPAE_ADDR_4K_MASK) | leafAttrs | UINT64_C(0x3);
    if (pte == 0ull) {
        if (newL3) {
            freePtPageByPa(dom, l3Pa);
        }
        if (newL2) {
            freePtPageByPa(dom, l2Pa);
        }
        return TB376FC_IPC2_ERR_SMMU_PERM;
    }

    // Strict bottom-up publication (L3 -> dsb -> L2 -> dsb -> L1):
    // clean newly allocated child PT pages BEFORE linking into their parent descriptor.
    l3[l3Idx] = pte;
    if (newL3) {
        cleanPtPage(ops, l3, l3Pa);
        l2[l2Idx] = (l3Pa & TB376FC_IPC2_LPAE_ADDR_4K_MASK) | UINT64_C(0x3);
        if (!newL2 && dirtyL2) {
            markDirtyPtPageByPa(dom, dirtyL2, l2Pa);
        }
    } else if (dirtyL3) {
        markDirtyPtPageByPa(dom, dirtyL3, l3Pa);
    }
    if (newL2) {
        cleanPtPage(ops, l2, l2Pa);
        l1[l1Idx] = (l2Pa & TB376FC_IPC2_LPAE_ADDR_4K_MASK) | UINT64_C(0x3);
        if (dirtyL1) {
            *dirtyL1 = true;
        }
    }
    dom->mapped_4k_pages += 1u;
    return TB376FC_IPC2_OK;
}

static bool isIovaSpanFree(const Tb376fcIpc2SmmuDomain *dom, uint64_t start, uint64_t bytes);

static int smmuMapRangeInternal(
    Tb376fcIpc2SmmuDomain *dom,
    const Tb376fcIpc2MmioOps *ops,
    uint64_t iova,
    uint64_t pa,
    uint64_t bytes,
    Tb376fcIpc2SmmuPerm perm,
    Tb376fcIpc2SmmuMemAttr attr,
    bool allow_2m_blocks) {
    if (!dom || !dom->initialized) {
        return TB376FC_IPC2_ERR_NOT_READY;
    }
    const uint64_t leafAttrs = tb376fc_ipc2_smmu_make_pte_attrs(perm, attr);
    if (leafAttrs == 0ull) {
        return TB376FC_IPC2_ERR_SMMU_PERM;
    }
    if (bytes == 0ull ||
        (iova & TB376FC_IPC2_SMMU_PAGE_MASK) != 0ull ||
        (pa & TB376FC_IPC2_SMMU_PAGE_MASK) != 0ull ||
        (bytes & TB376FC_IPC2_SMMU_PAGE_MASK) != 0ull ||
        iova > UINT64_MAX - bytes ||
        pa > UINT64_MAX - bytes ||
        iova < dom->iova_start ||
        (iova + bytes) > dom->iova_end) {
        return TB376FC_IPC2_ERR_BOUNDS;
    }
    if (!tb376fc_ipc2_is_valid_dma36_pa(pa, bytes)) {
        return tb376fc_ipc2_is_forbidden_pa(pa, bytes)
            ? TB376FC_IPC2_ERR_FORBIDDEN_PA
            : TB376FC_IPC2_ERR_BOUNDS;
    }
    if (!isIovaSpanFree(dom, iova, bytes)) {
        return TB376FC_IPC2_ERR_ALREADY_MAPPED;
    }

    uint64_t dirtyL3[TB376FC_IPC2_SMMU_MAX_POOL_PAGES / 64u];
    uint64_t dirtyL2[TB376FC_IPC2_SMMU_MAX_POOL_PAGES / 64u];
    zeroMem(dirtyL3, sizeof(dirtyL3));
    zeroMem(dirtyL2, sizeof(dirtyL2));
    bool dirtyL1 = false;

    uint64_t curIova = iova;
    uint64_t curPa = pa;
    uint64_t rem = bytes;
    int mapRc = TB376FC_IPC2_OK;
    while (rem > 0ull) {
        if (allow_2m_blocks &&
            rem >= TB376FC_IPC2_SMMU_BLOCK_2M_SIZE &&
            (curIova & TB376FC_IPC2_SMMU_BLOCK_2M_MASK) == 0ull &&
            (curPa & TB376FC_IPC2_SMMU_BLOCK_2M_MASK) == 0ull) {
            const uint32_t l1Idx = static_cast<uint32_t>((curIova >> 30) & 0x3ull);
            const uint32_t l2Idx = static_cast<uint32_t>((curIova >> 21) & 0x1ffull);
            uint64_t *l1 = ptPageVirt(dom, 0u);
            if (!l1) {
                mapRc = TB376FC_IPC2_ERR_NOT_READY;
                break;
            }
            uint64_t *l2 = nullptr;
            uint64_t l2Pa = 0ull;
            bool newL2 = false;
            const uint64_t l1d = l1[l1Idx];
            if ((l1d & 0x3ull) == 0x3ull) {
                l2Pa = l1d & TB376FC_IPC2_LPAE_ADDR_4K_MASK;
                l2 = ptPaToVirt(dom, l2Pa);
                if (!l2) {
                    mapRc = TB376FC_IPC2_ERR_FORMAT;
                    break;
                }
            } else if ((l1d & 0x1ull) != 0ull) {
                mapRc = TB376FC_IPC2_ERR_ALREADY_MAPPED;
                break;
            } else {
                const int rc = allocPtPage(dom, &l2, &l2Pa);
                if (rc != TB376FC_IPC2_OK) {
                    mapRc = rc;
                    break;
                }
                newL2 = true;
            }
            if ((l2[l2Idx] & 0x1ull) != 0ull) {
                if (newL2) {
                    freePtPageByPa(dom, l2Pa);
                }
                mapRc = TB376FC_IPC2_ERR_ALREADY_MAPPED;
                break;
            }
            l2[l2Idx] = (curPa & TB376FC_IPC2_LPAE_ADDR_2M_MASK) | leafAttrs | UINT64_C(0x1);
            if (newL2) {
                cleanPtPage(ops, l2, l2Pa);
                l1[l1Idx] = (l2Pa & TB376FC_IPC2_LPAE_ADDR_4K_MASK) | UINT64_C(0x3);
                dirtyL1 = true;
            } else {
                markDirtyPtPageByPa(dom, dirtyL2, l2Pa);
            }
            dom->mapped_2m_blocks += 1u;
            curIova += TB376FC_IPC2_SMMU_BLOCK_2M_SIZE;
            curPa += TB376FC_IPC2_SMMU_BLOCK_2M_SIZE;
            rem -= TB376FC_IPC2_SMMU_BLOCK_2M_SIZE;
        } else {
            const int rc = smmuMap4kInternal(
                dom, ops, curIova, curPa, perm, attr, dirtyL3, dirtyL2, &dirtyL1);
            if (rc != TB376FC_IPC2_OK) {
                mapRc = rc;
                break;
            }
            curIova += TB376FC_IPC2_SMMU_PAGE_SIZE;
            curPa += TB376FC_IPC2_SMMU_PAGE_SIZE;
            rem -= TB376FC_IPC2_SMMU_PAGE_SIZE;
        }
    }
    if (mapRc != TB376FC_IPC2_OK) {
        if (curIova > iova) {
            (void)tb376fc_ipc2_smmu_unmap_range(dom, ops, iova, curIova - iova);
        }
        return mapRc;
    }
    if (ops) {
        cleanDirtyPtMask(dom, ops, dirtyL3);
        cleanDirtyPtMask(dom, ops, dirtyL2);
        if (dirtyL1) {
            if (uint64_t *l1 = ptPageVirt(dom, 0u)) {
                cleanPtPage(ops, l1, dom->pool_phys);
            }
        }
    }
    return TB376FC_IPC2_OK;
}

static bool isIovaSpanFree(const Tb376fcIpc2SmmuDomain *dom, uint64_t start, uint64_t bytes) {
    const uint64_t *l1 = ptPageVirt(dom, 0u);
    if (!l1) {
        return false;
    }
    uint64_t cur = start;
    const uint64_t end = start + bytes;
    while (cur < end) {
        const uint32_t l1Idx = static_cast<uint32_t>((cur >> 30) & 0x3ull);
        if ((l1[l1Idx] & 0x3ull) != 0x3ull) {
            const uint64_t next1G = (cur & ~UINT64_C(0x3fffffff)) + UINT64_C(0x40000000);
            cur = (next1G < end) ? next1G : end;
            continue;
        }
        const uint64_t *l2 = ptPaToVirt(dom, l1[l1Idx] & TB376FC_IPC2_LPAE_ADDR_4K_MASK);
        if (!l2) {
            return false;
        }
        const uint32_t l2Idx = static_cast<uint32_t>((cur >> 21) & 0x1ffull);
        const uint64_t l2d = l2[l2Idx];
        if ((l2d & 0x1ull) == 0ull) {
            const uint64_t next2M = (cur & ~TB376FC_IPC2_SMMU_BLOCK_2M_MASK) + TB376FC_IPC2_SMMU_BLOCK_2M_SIZE;
            cur = (next2M < end) ? next2M : end;
            continue;
        }
        if ((l2d & 0x3ull) == 0x1ull) {
            return false;
        }
        const uint64_t *l3 = ptPaToVirt(dom, l2d & TB376FC_IPC2_LPAE_ADDR_4K_MASK);
        if (!l3) {
            return false;
        }
        const uint32_t l3Idx = static_cast<uint32_t>((cur >> 12) & 0x1ffull);
        if ((l3[l3Idx] & 0x1ull) != 0ull) {
            return false;
        }
        cur += TB376FC_IPC2_SMMU_PAGE_SIZE;
    }
    return true;
}

}  // namespace

extern "C" bool tb376fc_ipc2_smmu_is_bank_locked(uint32_t bank) {
    return bank == TB376FC_IPC2_SMMU_BANK_LOCKED_UFS ||
           bank == TB376FC_IPC2_SMMU_BANK_LOCKED_DPU ||
           bank == TB376FC_IPC2_SMMU_BANK_LOCKED_USB ||
           bank == TB376FC_IPC2_SMMU_BANK_LOCKED_TOUCH;
}

extern "C" bool tb376fc_ipc2_smmu_is_smr_slot_locked(int32_t slot) {
    return slot == 0 || slot == 2 || slot == 3 || slot == 5 || slot == 6;
}

extern "C" bool tb376fc_ipc2_smmu_fsr_has_fault(uint32_t cb_fsr) {
    return (cb_fsr & TB376FC_IPC2_SMMU_CB_FSR_FAULT_MASK) != 0u;
}

extern "C" uint32_t tb376fc_ipc2_smmu_sanitize_cbar(uint32_t cbar) {
    if ((cbar & 0x00030000u) == 0x00010000u) {
        return (cbar & ~0x0003f000u) | TB376FC_IPC2_SMMU_CBAR_NORMAL_ATTR;
    }
    return TB376FC_IPC2_SMMU_CBAR_NORMAL_ATTR;
}

extern "C" uint64_t tb376fc_ipc2_smmu_make_pte_attrs(
    Tb376fcIpc2SmmuPerm perm,
    Tb376fcIpc2SmmuMemAttr attr) {
    uint64_t ap = 0ull;
    if (perm == TB376FC_IPC2_SMMU_PERM_RW) {
        ap = TB376FC_IPC2_LPAE_AP_RW; // 0b01
    } else if (perm == TB376FC_IPC2_SMMU_PERM_RO) {
        ap = TB376FC_IPC2_LPAE_AP_RO; // 0b11
    } else {
        return 0ull; // Hard reject AP=0b00 and AP=0b10!
    }

    uint64_t attrIdx = 0ull;
    uint64_t sh = 3ull;
    if (attr == TB376FC_IPC2_SMMU_ATTR_WB) {
        attrIdx = 0ull;
        sh = 3ull;
    } else if (attr == TB376FC_IPC2_SMMU_ATTR_NC) {
        attrIdx = 1ull;
        sh = 2ull;
    } else if (attr == TB376FC_IPC2_SMMU_ATTR_DEVICE) {
        attrIdx = 2ull;
        sh = 2ull;
    } else {
        return 0ull;
    }

    return (attrIdx << 2) |
           (ap << TB376FC_IPC2_LPAE_AP_SHIFT) |
           (sh << 8) |
           TB376FC_IPC2_LPAE_AF |
           TB376FC_IPC2_LPAE_XN_BOTH;
}

extern "C" int tb376fc_ipc2_smmu_domain_init(
    Tb376fcIpc2SmmuDomain *dom,
    uint32_t bank,
    const Tb376fcIpc2SidSpec *sids,
    uint32_t sid_count,
    uint64_t iova_start,
    uint64_t iova_end,
    void *pool_virt,
    uint64_t pool_phys,
    size_t pool_bytes) {
    if (!dom || !pool_virt || !sids || sid_count == 0u ||
        sid_count > TB376FC_IPC2_SMMU_MAX_SIDS_PER_DOM) {
        return TB376FC_IPC2_ERR_ARG;
    }
    zeroMem(dom, sizeof(*dom));

    if (tb376fc_ipc2_smmu_is_bank_locked(bank)) {
        return TB376FC_IPC2_ERR_SMMU_LOCKED;
    }
    if (!isReservedP3Bank(bank)) {
        return TB376FC_IPC2_ERR_BOUNDS;
    }
    for (uint32_t i = 0u; i < sid_count; ++i) {
        if (sids[i].smr_slot >= 0 && tb376fc_ipc2_smmu_is_smr_slot_locked(sids[i].smr_slot)) {
            return TB376FC_IPC2_ERR_SMMU_LOCKED;
        }
    }
    if (iova_start >= iova_end ||
        iova_end > TB376FC_IPC2_SMMU_IOVA_32BIT_LIMIT ||
        (iova_start & TB376FC_IPC2_SMMU_PAGE_MASK) != 0ull ||
        (iova_end & TB376FC_IPC2_SMMU_PAGE_MASK) != 0ull) {
        return TB376FC_IPC2_ERR_BOUNDS;
    }
    if (pool_phys == 0ull ||
        (pool_phys & TB376FC_IPC2_SMMU_PAGE_MASK) != 0ull ||
        pool_bytes < (2u * TB376FC_IPC2_SMMU_PAGE_SIZE) ||
        (pool_bytes & TB376FC_IPC2_SMMU_PAGE_MASK) != 0ull ||
        (reinterpret_cast<uintptr_t>(pool_virt) & 7u) != 0u) {
        return TB376FC_IPC2_ERR_BOUNDS;
    }
    if (!tb376fc_ipc2_is_valid_dma36_pa(pool_phys, static_cast<uint64_t>(pool_bytes))) {
        return tb376fc_ipc2_is_forbidden_pa(pool_phys, static_cast<uint64_t>(pool_bytes))
            ? TB376FC_IPC2_ERR_FORBIDDEN_PA
            : TB376FC_IPC2_ERR_BOUNDS;
    }

    uint32_t pages = static_cast<uint32_t>(pool_bytes / TB376FC_IPC2_SMMU_PAGE_SIZE);
    if (pages > TB376FC_IPC2_SMMU_MAX_POOL_PAGES) {
        pages = TB376FC_IPC2_SMMU_MAX_POOL_PAGES;
    }
    zeroMem(pool_virt, static_cast<size_t>(TB376FC_IPC2_SMMU_PAGE_SIZE));

    dom->bank = bank;
    dom->sid_count = sid_count;
    for (uint32_t i = 0u; i < sid_count; ++i) {
        dom->sids[i] = sids[i];
    }
    dom->iova_start = iova_start;
    dom->iova_end = iova_end;
    dom->alloc_cursor = iova_start;
    dom->pool_virt = pool_virt;
    dom->pool_phys = pool_phys;
    dom->pool_bytes = static_cast<size_t>(pages) * static_cast<size_t>(TB376FC_IPC2_SMMU_PAGE_SIZE);
    dom->total_pages = pages;
    dom->active_table_pages = 1u;
    dom->page_alloc_bitmap[0] = UINT64_C(1); // Page 0 = L1 table
    dom->global_pages_cached = 32u;
    dom->hw_page_size_cached = TB376FC_IPC2_SMMU_PAGE_SIZE;
    dom->initialized = true;
    return TB376FC_IPC2_OK;
}

extern "C" int tb376fc_ipc2_smmu_domain_init_pcie_qtb(
    Tb376fcIpc2SmmuDomain *dom,
    void *pool_virt,
    uint64_t pool_phys,
    size_t pool_bytes,
    int32_t smr_slot_wcn,
    int32_t smr_slot_direct) {
    Tb376fcIpc2SidSpec specs[2];
    specs[0].sid = TB376FC_IPC2_SMMU_SID_PCIE_WCN7750;
    specs[0].mask = TB376FC_IPC2_SMMU_MASK_PCIE_WCN7750;
    specs[0].smr_slot = smr_slot_wcn;
    specs[1].sid = TB376FC_IPC2_SMMU_SID_WCN_DIRECT;
    specs[1].mask = TB376FC_IPC2_SMMU_MASK_WCN_DIRECT;
    specs[1].smr_slot = smr_slot_direct;
    return tb376fc_ipc2_smmu_domain_init(
        dom,
        TB376FC_IPC2_SMMU_BANK_PCIE_QTB,
        specs,
        2u,
        TB376FC_IPC2_SMMU_WCN_IOVA_START,
        TB376FC_IPC2_SMMU_WCN_IOVA_END,
        pool_virt,
        pool_phys,
        pool_bytes);
}

extern "C" int tb376fc_ipc2_smmu_domain_init_lpass_qtb(
    Tb376fcIpc2SmmuDomain *dom,
    bool secondary_bank,
    void *pool_virt,
    uint64_t pool_phys,
    size_t pool_bytes,
    int32_t smr_slot) {
    Tb376fcIpc2SidSpec spec;
    spec.sid = secondary_bank ? TB376FC_IPC2_SMMU_SID_LPASS_ION1 : TB376FC_IPC2_SMMU_SID_LPASS_ION0;
    spec.mask = secondary_bank ? TB376FC_IPC2_SMMU_MASK_LPASS_ION1 : TB376FC_IPC2_SMMU_MASK_LPASS_ION0;
    spec.smr_slot = smr_slot;
    return tb376fc_ipc2_smmu_domain_init(
        dom,
        secondary_bank ? TB376FC_IPC2_SMMU_BANK_LPASS_SECOND : TB376FC_IPC2_SMMU_BANK_LPASS_PRIMARY,
        &spec,
        1u,
        TB376FC_IPC2_SMMU_LPASS_IOVA_START,
        TB376FC_IPC2_SMMU_LPASS_IOVA_END,
        pool_virt,
        pool_phys,
        pool_bytes);
}

extern "C" int tb376fc_ipc2_smmu_map_4k(
    Tb376fcIpc2SmmuDomain *dom,
    uint64_t iova,
    uint64_t pa,
    Tb376fcIpc2SmmuPerm perm,
    Tb376fcIpc2SmmuMemAttr attr) {
    return smmuMap4kInternal(dom, nullptr, iova, pa, perm, attr, nullptr, nullptr, nullptr);
}

extern "C" int tb376fc_ipc2_smmu_map_range(
    Tb376fcIpc2SmmuDomain *dom,
    uint64_t iova,
    uint64_t pa,
    uint64_t bytes,
    Tb376fcIpc2SmmuPerm perm,
    Tb376fcIpc2SmmuMemAttr attr,
    bool allow_2m_blocks) {
    return smmuMapRangeInternal(dom, nullptr, iova, pa, bytes, perm, attr, allow_2m_blocks);
}

extern "C" int tb376fc_ipc2_smmu_alloc_and_map(
    Tb376fcIpc2SmmuDomain *dom,
    const Tb376fcIpc2MmioOps *ops,
    uint64_t pa,
    uint64_t bytes,
    uint64_t align_bytes,
    Tb376fcIpc2SmmuPerm perm,
    Tb376fcIpc2SmmuMemAttr attr,
    uint64_t *out_iova) {
    if (out_iova) {
        *out_iova = 0ull;
    }
    if (!dom || !dom->initialized || !out_iova || bytes == 0ull) {
        return TB376FC_IPC2_ERR_ARG;
    }
    const uint64_t align = (align_bytes == 0ull) ? TB376FC_IPC2_SMMU_PAGE_SIZE : align_bytes;
    if (align < TB376FC_IPC2_SMMU_PAGE_SIZE || (align & (align - 1ull)) != 0ull ||
        (pa & TB376FC_IPC2_SMMU_PAGE_MASK) != 0ull ||
        (bytes & TB376FC_IPC2_SMMU_PAGE_MASK) != 0ull) {
        return TB376FC_IPC2_ERR_BOUNDS;
    }
    if (tb376fc_ipc2_smmu_make_pte_attrs(perm, attr) == 0ull) {
        return TB376FC_IPC2_ERR_SMMU_PERM;
    }
    if (!tb376fc_ipc2_is_valid_dma36_pa(pa, bytes)) {
        return tb376fc_ipc2_is_forbidden_pa(pa, bytes)
            ? TB376FC_IPC2_ERR_FORBIDDEN_PA
            : TB376FC_IPC2_ERR_BOUNDS;
    }
    if (bytes > (dom->iova_end - dom->iova_start)) {
        return TB376FC_IPC2_ERR_NO_SPACE;
    }

    uint64_t foundIova = 0ull;
    bool found = false;
    for (unsigned pass = 0u; pass < 2u && !found; ++pass) {
        uint64_t cur = (pass == 0u) ? dom->alloc_cursor : dom->iova_start;
        const uint64_t limit = (pass == 0u) ? dom->iova_end : dom->alloc_cursor;
        cur = (cur + align - 1ull) & ~(align - 1ull);
        while (cur < limit && cur <= dom->iova_end - bytes) {
            if (isIovaSpanFree(dom, cur, bytes)) {
                foundIova = cur;
                found = true;
                break;
            }
            cur += align;
        }
    }
    if (!found) {
        return TB376FC_IPC2_ERR_NO_SPACE;
    }

    const bool use2M = (align >= TB376FC_IPC2_SMMU_BLOCK_2M_SIZE) &&
                       ((pa & TB376FC_IPC2_SMMU_BLOCK_2M_MASK) == 0ull);
    int rc = smmuMapRangeInternal(
        dom, dom->hw_programmed ? ops : nullptr, foundIova, pa, bytes, perm, attr, use2M);
    if (rc != TB376FC_IPC2_OK) {
        return rc;
    }

    if (ops && dom->hw_programmed) {
        rc = tb376fc_ipc2_smmu_tlb_sync(ops, dom);
        if (rc != TB376FC_IPC2_OK) {
            // Never pass ops == nullptr on a live bank: keep detached PT pages
            // quarantined until a subsequent tlb_sync succeeds.
            (void)tb376fc_ipc2_smmu_unmap_range(dom, ops, foundIova, bytes);
            return rc;
        }
    }
    dom->alloc_cursor = ((foundIova + bytes) < dom->iova_end) ? (foundIova + bytes) : dom->iova_start;
    *out_iova = foundIova;
    return TB376FC_IPC2_OK;
}

extern "C" int tb376fc_ipc2_smmu_unmap_range(
    Tb376fcIpc2SmmuDomain *dom,
    const Tb376fcIpc2MmioOps *ops,
    uint64_t iova,
    uint64_t bytes) {
    if (!dom || !dom->initialized) {
        return TB376FC_IPC2_ERR_NOT_READY;
    }
    if (bytes == 0ull ||
        (iova & TB376FC_IPC2_SMMU_PAGE_MASK) != 0ull ||
        (bytes & TB376FC_IPC2_SMMU_PAGE_MASK) != 0ull ||
        iova > UINT64_MAX - bytes ||
        iova < dom->iova_start ||
        (iova + bytes) > dom->iova_end) {
        return TB376FC_IPC2_ERR_BOUNDS;
    }

    uint64_t *l1 = ptPageVirt(dom, 0u);
    if (!l1) {
        return TB376FC_IPC2_ERR_NOT_READY;
    }
    uint64_t deferredFreeMask[TB376FC_IPC2_SMMU_MAX_POOL_PAGES / 64u];
    zeroMem(deferredFreeMask, sizeof(deferredFreeMask));
    bool hasDeferredFree = false;
    bool mutated = false;
    int unmapRc = TB376FC_IPC2_OK;
    uint64_t curIova = iova;
    uint64_t rem = bytes;
    while (rem > 0ull) {
        const uint32_t l1Idx = static_cast<uint32_t>((curIova >> 30) & 0x3ull);
        const uint32_t l2Idx = static_cast<uint32_t>((curIova >> 21) & 0x1ffull);
        const uint32_t l3Idx = static_cast<uint32_t>((curIova >> 12) & 0x1ffull);
        const uint64_t l1d = l1[l1Idx];
        if ((l1d & 0x3ull) != 0x3ull) {
            unmapRc = TB376FC_IPC2_ERR_NOT_FOUND;
            break;
        }
        const uint64_t l2Pa = l1d & TB376FC_IPC2_LPAE_ADDR_4K_MASK;
        uint64_t *l2 = ptPaToVirt(dom, l2Pa);
        if (!l2) {
            unmapRc = TB376FC_IPC2_ERR_FORMAT;
            break;
        }
        const uint64_t l2d = l2[l2Idx];
        if ((l2d & 0x3ull) == 0x1ull) {
            if ((curIova & TB376FC_IPC2_SMMU_BLOCK_2M_MASK) != 0ull ||
                rem < TB376FC_IPC2_SMMU_BLOCK_2M_SIZE) {
                unmapRc = TB376FC_IPC2_ERR_BOUNDS;
                break;
            }
            l2[l2Idx] = 0ull;
            mutated = true;
            if (dom->mapped_2m_blocks > 0u) {
                dom->mapped_2m_blocks -= 1u;
            }
            if (tableIsAllZero(l2)) {
                l1[l1Idx] = 0ull;
                deferFreePtPageByPa(dom, l2Pa, deferredFreeMask, &hasDeferredFree);
            }
            curIova += TB376FC_IPC2_SMMU_BLOCK_2M_SIZE;
            rem -= TB376FC_IPC2_SMMU_BLOCK_2M_SIZE;
        } else if ((l2d & 0x3ull) == 0x3ull) {
            const uint64_t l3Pa = l2d & TB376FC_IPC2_LPAE_ADDR_4K_MASK;
            uint64_t *l3 = ptPaToVirt(dom, l3Pa);
            if (!l3) {
                unmapRc = TB376FC_IPC2_ERR_FORMAT;
                break;
            }
            if ((l3[l3Idx] & 0x3ull) != 0x3ull) {
                unmapRc = TB376FC_IPC2_ERR_NOT_FOUND;
                break;
            }
            l3[l3Idx] = 0ull;
            mutated = true;
            if (dom->mapped_4k_pages > 0u) {
                dom->mapped_4k_pages -= 1u;
            }
            if (tableIsAllZero(l3)) {
                l2[l2Idx] = 0ull;
                deferFreePtPageByPa(dom, l3Pa, deferredFreeMask, &hasDeferredFree);
                if (tableIsAllZero(l2)) {
                    l1[l1Idx] = 0ull;
                    deferFreePtPageByPa(dom, l2Pa, deferredFreeMask, &hasDeferredFree);
                }
            }
            curIova += TB376FC_IPC2_SMMU_PAGE_SIZE;
            rem -= TB376FC_IPC2_SMMU_PAGE_SIZE;
        } else {
            unmapRc = TB376FC_IPC2_ERR_NOT_FOUND;
            break;
        }
    }

    int syncRc = TB376FC_IPC2_OK;
    bool tlbSynced = !dom->hw_programmed;
    if (mutated && dom->hw_programmed) {
        if (ops) {
            if (ops->cache_clean) {
                ops->cache_clean(ops->ctx, dom->pool_virt, dom->pool_phys, dom->pool_bytes);
                dom->pt_cache_dirty = false;
            }
            mmioDsb(ops);
            syncRc = tb376fc_ipc2_smmu_tlb_sync(ops, dom);
            tlbSynced = (syncRc == TB376FC_IPC2_OK);
        } else {
            // Live bank without MMIO ops cannot flush PT clears to PoC or confirm TLB sync;
            // mark pool dirty for the next tlb_sync and quarantine detached PT pages.
            dom->pt_cache_dirty = true;
            tlbSynced = false;
        }
    }
    if (hasDeferredFree) {
        if (tlbSynced) {
            releaseDeferredPtPages(dom, deferredFreeMask);
        } else {
            quarantineDeferredPtPages(dom, deferredFreeMask);
        }
    }
    if (unmapRc != TB376FC_IPC2_OK) {
        return unmapRc;
    }
    return syncRc;
}

extern "C" int tb376fc_ipc2_smmu_walk(
    const Tb376fcIpc2SmmuDomain *dom,
    uint64_t iova,
    Tb376fcIpc2SmmuWalkResult *out_walk) {
    if (!dom || !dom->initialized || !out_walk) {
        return TB376FC_IPC2_ERR_ARG;
    }
    zeroMem(out_walk, sizeof(*out_walk));
    out_walk->iova = iova;
    if (iova >= TB376FC_IPC2_SMMU_IOVA_32BIT_LIMIT) {
        out_walk->status = TB376FC_IPC2_ERR_BOUNDS;
        return out_walk->status;
    }

    const uint64_t *l1 = ptPageVirt(dom, 0u);
    if (!l1) {
        out_walk->status = TB376FC_IPC2_ERR_NOT_READY;
        return out_walk->status;
    }
    const uint32_t l1Idx = static_cast<uint32_t>((iova >> 30) & 0x3ull);
    const uint32_t l2Idx = static_cast<uint32_t>((iova >> 21) & 0x1ffull);
    const uint32_t l3Idx = static_cast<uint32_t>((iova >> 12) & 0x1ffull);

    out_walk->l1_pte = l1[l1Idx];
    if ((out_walk->l1_pte & 0x3ull) != 0x3ull) {
        out_walk->status = TB376FC_IPC2_ERR_NOT_FOUND;
        return out_walk->status;
    }
    const uint64_t *l2 = ptPaToVirt(dom, out_walk->l1_pte & TB376FC_IPC2_LPAE_ADDR_4K_MASK);
    if (!l2) {
        out_walk->status = TB376FC_IPC2_ERR_FORMAT;
        return out_walk->status;
    }

    out_walk->l2_pte = l2[l2Idx];
    uint64_t leaf = 0ull;
    if ((out_walk->l2_pte & 0x3ull) == 0x1ull) {
        leaf = out_walk->l2_pte;
        out_walk->is_block_2m = true;
        out_walk->resolved_pa = (leaf & TB376FC_IPC2_LPAE_ADDR_2M_MASK) |
                                (iova & TB376FC_IPC2_SMMU_BLOCK_2M_MASK);
    } else if ((out_walk->l2_pte & 0x3ull) == 0x3ull) {
        const uint64_t *l3 = ptPaToVirt(dom, out_walk->l2_pte & TB376FC_IPC2_LPAE_ADDR_4K_MASK);
        if (!l3) {
            out_walk->status = TB376FC_IPC2_ERR_FORMAT;
            return out_walk->status;
        }
        out_walk->l3_pte = l3[l3Idx];
        if ((out_walk->l3_pte & 0x3ull) != 0x3ull) {
            out_walk->status = TB376FC_IPC2_ERR_NOT_FOUND;
            return out_walk->status;
        }
        leaf = out_walk->l3_pte;
        out_walk->is_block_2m = false;
        out_walk->resolved_pa = (leaf & TB376FC_IPC2_LPAE_ADDR_4K_MASK) |
                                (iova & TB376FC_IPC2_SMMU_PAGE_MASK);
    } else {
        out_walk->status = TB376FC_IPC2_ERR_NOT_FOUND;
        return out_walk->status;
    }

    // Strict non-zero PTE, AF=1, AP=0b01/0b11, and forbidden-PA checks
    if (leaf == 0ull || (leaf & TB376FC_IPC2_LPAE_AF) == 0ull) {
        out_walk->status = TB376FC_IPC2_ERR_SMMU_PERM;
        return out_walk->status;
    }
    const uint64_t ap = (leaf & TB376FC_IPC2_LPAE_AP_MASK) >> TB376FC_IPC2_LPAE_AP_SHIFT;
    if (ap != TB376FC_IPC2_LPAE_AP_RW && ap != TB376FC_IPC2_LPAE_AP_RO) {
        out_walk->status = TB376FC_IPC2_ERR_SMMU_PERM;
        return out_walk->status;
    }
    const uint64_t pagePa = out_walk->resolved_pa & ~TB376FC_IPC2_SMMU_PAGE_MASK;
    if (!tb376fc_ipc2_is_valid_dma36_pa(pagePa, TB376FC_IPC2_SMMU_PAGE_SIZE)) {
        out_walk->status = TB376FC_IPC2_ERR_FORBIDDEN_PA;
        return out_walk->status;
    }

    out_walk->perm = (ap == TB376FC_IPC2_LPAE_AP_RW)
        ? TB376FC_IPC2_SMMU_PERM_RW
        : TB376FC_IPC2_SMMU_PERM_RO;
    const uint64_t attrIdx = (leaf >> 2) & 0x7ull;
    out_walk->attr = (attrIdx == 0ull) ? TB376FC_IPC2_SMMU_ATTR_WB
                   : (attrIdx == 1ull) ? TB376FC_IPC2_SMMU_ATTR_NC
                                       : TB376FC_IPC2_SMMU_ATTR_DEVICE;
    out_walk->pte_nonzero_valid = true;
    out_walk->in_m6_high_dram = tb376fc_ipc2_is_m6_high_dram_pa(pagePa, TB376FC_IPC2_SMMU_PAGE_SIZE);
    out_walk->status = TB376FC_IPC2_OK;
    return TB376FC_IPC2_OK;
}

extern "C" int tb376fc_ipc2_smmu_probe_bank_ro(
    const Tb376fcIpc2MmioOps *ops,
    uint32_t bank,
    uint32_t query_sid,
    Tb376fcIpc2SmmuBankInfo *out_info) {
    if (!ops || !ops->read32 || !out_info) {
        return TB376FC_IPC2_ERR_ARG;
    }
    Tb376fcIpc2MmioOps roOps = *ops;
    roOps.write32 = nullptr;

    zeroMem(out_info, sizeof(*out_info));
    out_info->bank = bank;
    out_info->query_sid = query_sid;
    out_info->matched_smr_slot = -1;

    int rc = TB376FC_IPC2_OK;
    if ((rc = mmioRead32(&roOps, TB376FC_IPC2_SMMU_APPS_BASE + TB376FC_IPC2_SMMU_GR0_SCR0, &out_info->scr0)) != TB376FC_IPC2_OK ||
        (rc = mmioRead32(&roOps, TB376FC_IPC2_SMMU_APPS_BASE + TB376FC_IPC2_SMMU_GR0_IDR0, &out_info->idr0)) != TB376FC_IPC2_OK ||
        (rc = mmioRead32(&roOps, TB376FC_IPC2_SMMU_APPS_BASE + TB376FC_IPC2_SMMU_GR0_IDR1, &out_info->idr1)) != TB376FC_IPC2_OK ||
        (rc = mmioRead32(&roOps, TB376FC_IPC2_SMMU_APPS_BASE + TB376FC_IPC2_SMMU_GR0_IDR2, &out_info->idr2)) != TB376FC_IPC2_OK ||
        (rc = mmioRead32(&roOps, TB376FC_IPC2_SMMU_APPS_BASE + TB376FC_IPC2_SMMU_GR0_SGFSR, &out_info->sgfsr)) != TB376FC_IPC2_OK) {
        out_info->status = rc;
        return rc;
    }

    out_info->num_cb = out_info->idr1 & 0xffu;
    out_info->num_smrg = out_info->idr0 & 0xffu;
    const uint32_t exids = (out_info->idr0 >> 8) & 1u;
    out_info->use_exids = (exids != 0u && (out_info->scr0 & (1u << 3)) != 0u) ? 1u : 0u;
    out_info->page_size = UINT64_C(1) << ((out_info->idr1 & (1u << 31)) ? 16u : 12u);
    out_info->global_pages = 1u << (((out_info->idr1 >> 28) & 0x7u) + 1u);
    out_info->ias_bits = decodeSmmuAddrBits(out_info->idr2 & 0xfu);
    out_info->oas_bits = decodeSmmuAddrBits((out_info->idr2 >> 4) & 0xfu);

    const uint64_t totalBytes =
        (static_cast<uint64_t>(out_info->global_pages) + static_cast<uint64_t>(out_info->num_cb)) * out_info->page_size;
    out_info->bounds_ok =
        (out_info->num_cb > 0u) &&
        (bank < out_info->num_cb) &&
        (out_info->num_smrg > 0u) &&
        (static_cast<uint64_t>(TB376FC_IPC2_SMMU_GR0_S2CR_BASE) + 4ull * out_info->num_smrg <= TB376FC_IPC2_SMMU_APPS_SIZE) &&
        (out_info->page_size + static_cast<uint64_t>(TB376FC_IPC2_SMMU_GR1_CBA2R_OFF) + 4ull * out_info->num_cb <=
         static_cast<uint64_t>(out_info->global_pages) * out_info->page_size) &&
        (totalBytes <= TB376FC_IPC2_SMMU_APPS_SIZE);
    out_info->sgfsr_clean = (out_info->sgfsr == 0u);
    if (!out_info->bounds_ok) {
        out_info->status = TB376FC_IPC2_ERR_BOUNDS;
        return out_info->status;
    }

    for (uint32_t slot = 0u; slot < out_info->num_smrg; ++slot) {
        uint32_t smr = 0u;
        uint32_t s2cr = 0u;
        if ((rc = mmioRead32(&roOps, TB376FC_IPC2_SMMU_APPS_BASE + TB376FC_IPC2_SMMU_GR0_SMR_BASE + 4ull * slot, &smr)) != TB376FC_IPC2_OK ||
            (rc = mmioRead32(&roOps, TB376FC_IPC2_SMMU_APPS_BASE + TB376FC_IPC2_SMMU_GR0_S2CR_BASE + 4ull * slot, &s2cr)) != TB376FC_IPC2_OK) {
            out_info->status = rc;
            return rc;
        }
        const bool valid = out_info->use_exids ? ((s2cr & (1u << 10)) != 0u) : ((smr & (1u << 31)) != 0u);
        if (!valid) {
            continue;
        }
        const uint32_t mask = out_info->use_exids ? ((smr >> 16) & 0xffffu) : ((smr >> 16) & 0x7fffu);
        const uint32_t id = out_info->use_exids ? (smr & 0xffffu) : (smr & 0x7fffu);
        if (((query_sid ^ id) & ~mask) == 0u && out_info->matched_smr_slot < 0) {
            out_info->matched_smr_slot = static_cast<int32_t>(slot);
            out_info->matched_smr = smr;
            out_info->matched_s2cr = s2cr;
        }
    }

    const uint64_t gr1 = TB376FC_IPC2_SMMU_APPS_BASE + out_info->page_size;
    const uint64_t cb = TB376FC_IPC2_SMMU_APPS_BASE +
        (static_cast<uint64_t>(out_info->global_pages) + bank) * out_info->page_size;
    uint32_t farLo = 0u;
    uint32_t farHi = 0u;
    if ((rc = mmioRead32(&roOps, gr1 + TB376FC_IPC2_SMMU_GR1_CBAR_OFF + 4ull * bank, &out_info->cbar)) != TB376FC_IPC2_OK ||
        (rc = mmioRead32(&roOps, gr1 + TB376FC_IPC2_SMMU_GR1_CBA2R_OFF + 4ull * bank, &out_info->cba2r)) != TB376FC_IPC2_OK ||
        (rc = mmioRead32(&roOps, cb + TB376FC_IPC2_SMMU_CB_SCTLR, &out_info->sctlr)) != TB376FC_IPC2_OK ||
        (rc = mmioRead32(&roOps, cb + TB376FC_IPC2_SMMU_CB_TCR, &out_info->tcr)) != TB376FC_IPC2_OK ||
        (rc = mmioRead32(&roOps, cb + TB376FC_IPC2_SMMU_CB_TCR2, &out_info->tcr2)) != TB376FC_IPC2_OK ||
        (rc = mmioRead32(&roOps, cb + TB376FC_IPC2_SMMU_CB_TTBR0_LO, &out_info->ttbr0_lo)) != TB376FC_IPC2_OK ||
        (rc = mmioRead32(&roOps, cb + TB376FC_IPC2_SMMU_CB_TTBR0_HI, &out_info->ttbr0_hi)) != TB376FC_IPC2_OK ||
        (rc = mmioRead32(&roOps, cb + TB376FC_IPC2_SMMU_CB_MAIR0, &out_info->mair0)) != TB376FC_IPC2_OK ||
        (rc = mmioRead32(&roOps, cb + TB376FC_IPC2_SMMU_CB_FSR, &out_info->cb_fsr)) != TB376FC_IPC2_OK ||
        (rc = mmioRead32(&roOps, cb + TB376FC_IPC2_SMMU_CB_FAR_LO, &farLo)) != TB376FC_IPC2_OK ||
        (rc = mmioRead32(&roOps, cb + TB376FC_IPC2_SMMU_CB_FAR_HI, &farHi)) != TB376FC_IPC2_OK ||
        (rc = mmioRead32(&roOps, cb + TB376FC_IPC2_SMMU_CB_FSYNR0, &out_info->cb_fsynr0)) != TB376FC_IPC2_OK) {
        out_info->status = rc;
        return rc;
    }

    out_info->cb_far = static_cast<uint64_t>(farLo) | (static_cast<uint64_t>(farHi) << 32);
    out_info->stage1_enabled = (out_info->sctlr & 1u) != 0u;
    out_info->cbar_normal_ok = ((out_info->cbar & 0x0003f000u) == TB376FC_IPC2_SMMU_CBAR_NORMAL_ATTR);
    out_info->fsr_fault_clean = !tb376fc_ipc2_smmu_fsr_has_fault(out_info->cb_fsr);
    out_info->status = TB376FC_IPC2_OK;
    return TB376FC_IPC2_OK;
}

extern "C" int tb376fc_ipc2_smmu_tlb_sync(
    const Tb376fcIpc2MmioOps *ops,
    Tb376fcIpc2SmmuDomain *dom) {
    if (!ops || !ops->read32 || !dom || !dom->initialized) {
        return TB376FC_IPC2_ERR_ARG;
    }
    if (!ops->write32) {
        return TB376FC_IPC2_ERR_READONLY;
    }
    if (tb376fc_ipc2_smmu_is_bank_locked(dom->bank)) {
        return TB376FC_IPC2_ERR_SMMU_LOCKED;
    }
    if (!isReservedP3Bank(dom->bank) || dom->hw_page_size_cached < TB376FC_IPC2_SMMU_PAGE_SIZE) {
        return TB376FC_IPC2_ERR_BOUNDS;
    }
    const uint64_t cbBase = TB376FC_IPC2_SMMU_APPS_BASE +
        (static_cast<uint64_t>(dom->global_pages_cached) + dom->bank) * dom->hw_page_size_cached;
    if (cbBase + dom->hw_page_size_cached > TB376FC_IPC2_SMMU_APPS_BASE + TB376FC_IPC2_SMMU_APPS_SIZE) {
        return TB376FC_IPC2_ERR_BOUNDS;
    }
    if (dom->pt_cache_dirty || dom->quarantined_pages > 0u) {
        // Ensure any uncleaned PTE clears (e.g. from unmap_range with ops == nullptr) reach PoC
        // BEFORE TLBIALL and BEFORE releaseQuarantinedPtPages() can recycle detached PT pages.
        if (ops->cache_clean && dom->pool_virt != nullptr && dom->pool_bytes > 0u) {
            ops->cache_clean(ops->ctx, dom->pool_virt, dom->pool_phys, dom->pool_bytes);
        }
        mmioDsb(ops);
        dom->pt_cache_dirty = false;
    }
    int rc = mmioWrite32(ops, cbBase + TB376FC_IPC2_SMMU_CB_S1_TLBIALL, 0u);
    if (rc != TB376FC_IPC2_OK) {
        return rc;
    }
    mmioDsb(ops);
    rc = mmioWrite32(ops, cbBase + TB376FC_IPC2_SMMU_CB_TLBSYNC, 0u);
    if (rc != TB376FC_IPC2_OK) {
        return rc;
    }
    for (uint32_t i = 0u; i < 1000u; ++i) {
        uint32_t st = 0u;
        rc = mmioRead32(ops, cbBase + TB376FC_IPC2_SMMU_CB_TLBSTATUS, &st);
        if (rc != TB376FC_IPC2_OK) {
            return rc;
        }
        if ((st & 1u) == 0u) {
            dom->tlb_sync_count += 1u;
            if (dom->quarantined_pages > 0u) {
                releaseQuarantinedPtPages(dom);
            }
            return TB376FC_IPC2_OK;
        }
        mmioUdelay(ops, 1u);
    }
    return TB376FC_IPC2_ERR_TIMEOUT;
}

extern "C" int tb376fc_ipc2_smmu_check_faults_ro(
    const Tb376fcIpc2MmioOps *ops,
    uint32_t bank,
    uint32_t global_pages,
    uint64_t page_size,
    uint32_t *out_sgfsr,
    uint32_t *out_cb_fsr,
    uint64_t *out_cb_far) {
    if (!ops || !ops->read32 || !out_sgfsr || !out_cb_fsr || !out_cb_far) {
        return TB376FC_IPC2_ERR_ARG;
    }
    Tb376fcIpc2MmioOps roOps = *ops;
    roOps.write32 = nullptr;

    if (bank >= TB376FC_IPC2_SMMU_MAX_CB || page_size < TB376FC_IPC2_SMMU_PAGE_SIZE) {
        return TB376FC_IPC2_ERR_BOUNDS;
    }
    const uint64_t cbBase = TB376FC_IPC2_SMMU_APPS_BASE +
        (static_cast<uint64_t>(global_pages) + bank) * page_size;
    if (cbBase + page_size > TB376FC_IPC2_SMMU_APPS_BASE + TB376FC_IPC2_SMMU_APPS_SIZE) {
        return TB376FC_IPC2_ERR_BOUNDS;
    }
    uint32_t farLo = 0u;
    uint32_t farHi = 0u;
    int rc = TB376FC_IPC2_OK;
    if ((rc = mmioRead32(&roOps, TB376FC_IPC2_SMMU_APPS_BASE + TB376FC_IPC2_SMMU_GR0_SGFSR, out_sgfsr)) != TB376FC_IPC2_OK ||
        (rc = mmioRead32(&roOps, cbBase + TB376FC_IPC2_SMMU_CB_FSR, out_cb_fsr)) != TB376FC_IPC2_OK ||
        (rc = mmioRead32(&roOps, cbBase + TB376FC_IPC2_SMMU_CB_FAR_LO, &farLo)) != TB376FC_IPC2_OK ||
        (rc = mmioRead32(&roOps, cbBase + TB376FC_IPC2_SMMU_CB_FAR_HI, &farHi)) != TB376FC_IPC2_OK) {
        return rc;
    }
    *out_cb_far = static_cast<uint64_t>(farLo) | (static_cast<uint64_t>(farHi) << 32);
    return (*out_sgfsr == 0u && !tb376fc_ipc2_smmu_fsr_has_fault(*out_cb_fsr))
        ? TB376FC_IPC2_OK
        : TB376FC_IPC2_ERR_SMMU_FAULT;
}

extern "C" int tb376fc_ipc2_smmu_program_bank(
    const Tb376fcIpc2MmioOps *ops,
    Tb376fcIpc2SmmuDomain *dom) {
    if (!ops || !ops->read32 || !dom || !dom->initialized || dom->sid_count == 0u) {
        return TB376FC_IPC2_ERR_ARG;
    }
    if (!ops->write32) {
        return TB376FC_IPC2_ERR_READONLY;
    }
    if (tb376fc_ipc2_smmu_is_bank_locked(dom->bank)) {
        return TB376FC_IPC2_ERR_SMMU_LOCKED;
    }
    if (!isReservedP3Bank(dom->bank)) {
        return TB376FC_IPC2_ERR_BOUNDS;
    }
    if (!tb376fc_ipc2_is_valid_dma36_pa(dom->pool_phys, static_cast<uint64_t>(dom->pool_bytes))) {
        return TB376FC_IPC2_ERR_FORBIDDEN_PA;
    }

    Tb376fcIpc2SmmuBankInfo snap;
    int rc = tb376fc_ipc2_smmu_probe_bank_ro(ops, dom->bank, dom->sids[0].sid, &snap);
    if (rc != TB376FC_IPC2_OK) {
        return rc;
    }
    if (snap.oas_bits < 36u) {
        return TB376FC_IPC2_ERR_BOUNDS;
    }
    if (!snap.sgfsr_clean || !snap.fsr_fault_clean) {
        return TB376FC_IPC2_ERR_SMMU_FAULT;
    }
    for (uint32_t i = 0u; i < dom->sid_count; ++i) {
        const int32_t slot = dom->sids[i].smr_slot;
        if (slot >= 0) {
            if (tb376fc_ipc2_smmu_is_smr_slot_locked(slot)) {
                return TB376FC_IPC2_ERR_SMMU_LOCKED;
            }
            if (static_cast<uint32_t>(slot) >= snap.num_smrg) {
                return TB376FC_IPC2_ERR_BOUNDS;
            }
        }
    }

    dom->global_pages_cached = snap.global_pages;
    dom->hw_page_size_cached = snap.page_size;
    dom->hw_programmed = false;

    smmuCleanAllTablesBottomUp(dom, ops);
    dom->pt_cache_dirty = false;

    const uint64_t gr1 = TB376FC_IPC2_SMMU_APPS_BASE + snap.page_size;
    const uint64_t cb = TB376FC_IPC2_SMMU_APPS_BASE +
        (static_cast<uint64_t>(snap.global_pages) + dom->bank) * snap.page_size;
    const uint32_t cbarVal = tb376fc_ipc2_smmu_sanitize_cbar(snap.cbar);
    const uint32_t ttbrLo = static_cast<uint32_t>(dom->pool_phys & 0xffffffffull);
    const uint32_t ttbrHi = static_cast<uint32_t>((dom->pool_phys >> 32) & 0xffffull);
    const uint32_t tcr2Val = TB376FC_IPC2_SMMU_CB_TCR2_SEP_NONE | encodeSmmuPasize(snap.oas_bits);
    const uint32_t sctlrVal = (1u << 0) | (1u << 2) | (1u << 8); // M | AFE | HUPCF

    auto disableBankAndSmrs = [&](uint32_t smrCount) {
        for (uint32_t k = 0u; k < smrCount; ++k) {
            if (dom->sids[k].smr_slot < 0) {
                continue;
            }
            const uint32_t slot = static_cast<uint32_t>(dom->sids[k].smr_slot);
            if (snap.use_exids) {
                const uint64_t s2crPa =
                    TB376FC_IPC2_SMMU_APPS_BASE + TB376FC_IPC2_SMMU_GR0_S2CR_BASE + 4ull * slot;
                (void)mmioWrite32(ops, s2crPa, dom->bank & 0xffu);
            } else {
                const uint64_t smrPa =
                    TB376FC_IPC2_SMMU_APPS_BASE + TB376FC_IPC2_SMMU_GR0_SMR_BASE + 4ull * slot;
                (void)mmioWrite32(ops, smrPa, 0u);
            }
            mmioDsb(ops);
        }
        (void)mmioWrite32(ops, cb + TB376FC_IPC2_SMMU_CB_SCTLR, 0u);
        mmioDsb(ops);
    };

    // Disable Stage-1 translation before mutating live CB registers (TTBR0/TCR/MAIR/CBAR).
    if ((rc = mmioWrite32(ops, cb + TB376FC_IPC2_SMMU_CB_SCTLR, 0u)) != TB376FC_IPC2_OK) {
        return rc;
    }
    mmioDsb(ops);

    if ((rc = mmioWrite32(ops, gr1 + TB376FC_IPC2_SMMU_GR1_CBA2R_OFF + 4ull * dom->bank, TB376FC_IPC2_SMMU_CBA2R_VA64)) != TB376FC_IPC2_OK ||
        (rc = mmioWrite32(ops, gr1 + TB376FC_IPC2_SMMU_GR1_CBAR_OFF + 4ull * dom->bank, cbarVal)) != TB376FC_IPC2_OK ||
        (rc = mmioWrite32(ops, cb + TB376FC_IPC2_SMMU_CB_TTBR0_LO, ttbrLo)) != TB376FC_IPC2_OK ||
        (rc = mmioWrite32(ops, cb + TB376FC_IPC2_SMMU_CB_TTBR0_HI, ttbrHi)) != TB376FC_IPC2_OK ||
        (rc = mmioWrite32(ops, cb + TB376FC_IPC2_SMMU_CB_TCR, TB376FC_IPC2_SMMU_CB_TCR_32B_4K)) != TB376FC_IPC2_OK ||
        (rc = mmioWrite32(ops, cb + TB376FC_IPC2_SMMU_CB_TCR2, tcr2Val)) != TB376FC_IPC2_OK ||
        (rc = mmioWrite32(ops, cb + TB376FC_IPC2_SMMU_CB_MAIR0, TB376FC_IPC2_SMMU_CB_MAIR0_DEFAULT)) != TB376FC_IPC2_OK ||
        (rc = mmioWrite32(ops, cb + TB376FC_IPC2_SMMU_CB_MAIR1, 0u)) != TB376FC_IPC2_OK) {
        return rc;
    }
    mmioDsb(ops);

    rc = tb376fc_ipc2_smmu_tlb_sync(ops, dom);
    if (rc != TB376FC_IPC2_OK) {
        return rc;
    }

    if ((rc = mmioWrite32(ops, cb + TB376FC_IPC2_SMMU_CB_FSR, 0xffffffffu)) != TB376FC_IPC2_OK ||
        (rc = mmioWrite32(ops, cb + TB376FC_IPC2_SMMU_CB_SCTLR, sctlrVal)) != TB376FC_IPC2_OK) {
        return rc;
    }
    mmioDsb(ops);

    for (uint32_t i = 0u; i < dom->sid_count; ++i) {
        if (dom->sids[i].smr_slot < 0) {
            continue;
        }
        const uint32_t slot = static_cast<uint32_t>(dom->sids[i].smr_slot);
        const uint32_t sid = dom->sids[i].sid;
        const uint32_t mask = dom->sids[i].mask;
        const uint64_t s2crPa = TB376FC_IPC2_SMMU_APPS_BASE + TB376FC_IPC2_SMMU_GR0_S2CR_BASE + 4ull * slot;
        const uint64_t smrPa = TB376FC_IPC2_SMMU_APPS_BASE + TB376FC_IPC2_SMMU_GR0_SMR_BASE + 4ull * slot;
        if (snap.use_exids) {
            // Under EXIDS=1, S2CR[10] (EXIDVALID) is the slot valid bit: disable -> dsb -> write SMR -> dsb -> enable.
            const uint32_t s2crDisable = dom->bank & 0xffu;
            const uint32_t smrVal = ((mask & 0xffffu) << 16) | (sid & 0xffffu);
            const uint32_t s2crEnable = (1u << 10) | (dom->bank & 0xffu);
            if ((rc = mmioWrite32(ops, s2crPa, s2crDisable)) != TB376FC_IPC2_OK) {
                disableBankAndSmrs(i);
                return rc;
            }
            mmioDsb(ops);
            if ((rc = mmioWrite32(ops, smrPa, smrVal)) != TB376FC_IPC2_OK) {
                disableBankAndSmrs(i);
                return rc;
            }
            mmioDsb(ops);
            if ((rc = mmioWrite32(ops, s2crPa, s2crEnable)) != TB376FC_IPC2_OK) {
                disableBankAndSmrs(i);
                return rc;
            }
            mmioDsb(ops);
        } else {
            // Under EXIDS=0, SMR[31] is the slot valid bit: disable SMR -> dsb -> write S2CR -> dsb -> enable SMR.
            const uint32_t s2crVal = dom->bank & 0xffu;
            const uint32_t smrVal = (1u << 31) | ((mask & 0x7fffu) << 16) | (sid & 0x7fffu);
            if ((rc = mmioWrite32(ops, smrPa, 0u)) != TB376FC_IPC2_OK) {
                disableBankAndSmrs(i);
                return rc;
            }
            mmioDsb(ops);
            if ((rc = mmioWrite32(ops, s2crPa, s2crVal)) != TB376FC_IPC2_OK) {
                disableBankAndSmrs(i);
                return rc;
            }
            mmioDsb(ops);
            if ((rc = mmioWrite32(ops, smrPa, smrVal)) != TB376FC_IPC2_OK) {
                disableBankAndSmrs(i);
                return rc;
            }
            mmioDsb(ops);
        }
    }

    uint32_t postSgfsr = 0u;
    uint32_t postFsr = 0u;
    uint64_t postFar = 0ull;
    rc = tb376fc_ipc2_smmu_check_faults_ro(
        ops, dom->bank, snap.global_pages, snap.page_size, &postSgfsr, &postFsr, &postFar);
    if (rc == TB376FC_IPC2_OK) {
        dom->hw_programmed = true;
    } else {
        disableBankAndSmrs(dom->sid_count);
    }
    return rc;
}

// ============================================================================
// 7. Unified Read-Only Probe & Fail-Closed XNU Boot-Arg Gated Runtime
// ============================================================================

#define TB376FC_IPC2_APPS_RSC_BASE UINT64_C(0x0000000017a20000)
#define TB376FC_IPC2_APPS_RSC_SIZE UINT64_C(0x0000000000010000)

extern "C" int tb376fc_ipc2_probe_all_ro(
    const Tb376fcIpc2MmioOps *mmio_ops,
    const Tb376fcIpc2SmcOps *smc_ops,
    const void *smem_virt,
    size_t smem_bytes,
    Tb376fcIpc2ProbeReport *out_report) {
    if (!mmio_ops || !mmio_ops->read32 || !out_report) {
        return TB376FC_IPC2_ERR_ARG;
    }
    // Structural RO barrier: strip write32 and disable mutating SMCs unconditionally.
    Tb376fcIpc2MmioOps roMmio = *mmio_ops;
    roMmio.write32 = nullptr;

    zeroMem(out_report, sizeof(*out_report));

    const int rscRc = mmioRead32(&roMmio, TB376FC_IPC2_APPS_RSC_BASE, &out_report->apps_rsc_id);
    const int ipccRc = tb376fc_ipc2_ipcc_probe_ro(&roMmio, &out_report->ipcc);
    const int b10Rc = tb376fc_ipc2_smmu_probe_bank_ro(
        &roMmio, TB376FC_IPC2_SMMU_BANK_PCIE_QTB, TB376FC_IPC2_SMMU_SID_PCIE_WCN7750,
        &out_report->smmu_pcie_b10);
    const int b11Rc = tb376fc_ipc2_smmu_probe_bank_ro(
        &roMmio, TB376FC_IPC2_SMMU_BANK_LPASS_PRIMARY, TB376FC_IPC2_SMMU_SID_LPASS_ION0,
        &out_report->smmu_lpass_b11);
    const int b12Rc = tb376fc_ipc2_smmu_probe_bank_ro(
        &roMmio, TB376FC_IPC2_SMMU_BANK_LPASS_SECOND, TB376FC_IPC2_SMMU_SID_LPASS_ION1,
        &out_report->smmu_lpass_b12);

    int smemRc = TB376FC_IPC2_OK;
    if (smem_virt && smem_bytes >= 16384u) {
        smemRc = tb376fc_ipc2_smem_probe_ro(smem_virt, smem_bytes, &out_report->smem);
    }

    if (smc_ops && smc_ops->call) {
        Tb376fcIpc2SmcOps roSmc = *smc_ops;
        roSmc.allow_mutating = false;
        out_report->smc_probed = true;
        (void)tb376fc_ipc2_pas_is_supported(&roSmc, TB376FC_IPC2_PAS_ID_ADSP, &out_report->pas_adsp_supported);
        (void)tb376fc_ipc2_pas_is_supported(&roSmc, TB376FC_IPC2_PAS_ID_ADSP_DTB, &out_report->pas_adsp_dtb_supported);
        (void)tb376fc_ipc2_pas_is_supported(&roSmc, TB376FC_IPC2_PAS_ID_WPSS, &out_report->pas_wpss_supported);
        (void)tb376fc_ipc2_pas_is_supported(&roSmc, TB376FC_IPC2_PAS_ID_GPU_ZAP, &out_report->pas_gpu_zap_supported);
    }

    int rc = TB376FC_IPC2_OK;
    if (rscRc != TB376FC_IPC2_OK) rc = rscRc;
    else if (ipccRc != TB376FC_IPC2_OK) rc = ipccRc;
    else if (b10Rc != TB376FC_IPC2_OK) rc = b10Rc;
    else if (b11Rc != TB376FC_IPC2_OK) rc = b11Rc;
    else if (b12Rc != TB376FC_IPC2_OK) rc = b12Rc;
    else if (smemRc != TB376FC_IPC2_OK) rc = smemRc;

    out_report->status = rc;
    return rc;
}

#if !defined(TB376FC_IPC2_HOST_TEST) || !TB376FC_IPC2_HOST_TEST

namespace {

struct Ipc2Window {
    uint64_t pa;
    uint64_t bytes;
    IODeviceMemory *mem;
    IOMemoryMap *map;
    uintptr_t va;
};

struct XnuIpc2State {
    Ipc2Window rsc;
    Ipc2Window smmu;
    Ipc2Window ipcc;
    Ipc2Window tcsr;
    Ipc2Window smem;
    uint64_t smmuPageSize;
    uint32_t smmuGlobalPages;
    bool coreMapped;
    bool opsPublished;
    bool allowWrites;
    bool activeReady;
    bool probeValid;
    bool initAttempted;
    int initRc;
    Tb376fcIpc2MmioOps exposedMmioOps;
    Tb376fcIpc2SmcOps exposedSmcOps;
    Tb376fcIpc2ProbeReport lastReport;
};

static XnuIpc2State gIpc2State;
static uint32_t gIpc2InitState = 0u;
static IOLock * volatile gIpc2InitLock = nullptr;
static IOLock * volatile gRpmhDrv2Lock = nullptr;

static IOLock *ensureSingletonLock(IOLock * volatile *slot) {
    IOLock *lk = __atomic_load_n(slot, __ATOMIC_ACQUIRE);
    if (lk != nullptr) {
        return lk;
    }
    IOLock *cand = IOLockAlloc();
    if (cand == nullptr) {
        return nullptr;
    }
    if (OSCompareAndSwapPtr(nullptr, cand, reinterpret_cast<void * volatile *>(slot))) {
        return cand;
    }
    IOLockFree(cand);
    return __atomic_load_n(slot, __ATOMIC_ACQUIRE);
}

static IOLock *ensureRpmhDrv2Lock(void) {
    return ensureSingletonLock(&gRpmhDrv2Lock);
}

static bool mapWindow(uint64_t pa, uint64_t bytes, IOOptionBits cacheMode, Ipc2Window *out) {
    zeroMem(out, sizeof(*out));
    if (tb376fc_ipc2_is_forbidden_pa(pa, bytes)) {
        return false;
    }
    out->pa = pa;
    out->bytes = bytes;
    out->mem = IODeviceMemory::withRange(
        static_cast<IOPhysicalAddress>(pa),
        static_cast<IOPhysicalLength>(bytes));
    if (!out->mem) {
        return false;
    }
    out->map = out->mem->map(kIOMapAnywhere | cacheMode);
    if (!out->map) {
        OSSafeReleaseNULL(out->mem);
        return false;
    }
    out->va = static_cast<uintptr_t>(out->map->getVirtualAddress());
    if (!out->va || out->map->getLength() < bytes) {
        OSSafeReleaseNULL(out->map);
        OSSafeReleaseNULL(out->mem);
        out->va = 0u;
        return false;
    }
    return true;
}

static void unmapWindow(Ipc2Window *w) {
    w->va = 0u;
    OSSafeReleaseNULL(w->map);
    OSSafeReleaseNULL(w->mem);
}

static bool ensureCoreWindows(XnuIpc2State *st, bool mapTcsrToo) {
    if (!st->coreMapped) {
        if (!mapWindow(TB376FC_IPC2_APPS_RSC_BASE, TB376FC_IPC2_APPS_RSC_SIZE, kIOMapInhibitCache, &st->rsc) ||
            !mapWindow(TB376FC_IPC2_SMMU_APPS_BASE, TB376FC_IPC2_SMMU_APPS_SIZE, kIOMapInhibitCache, &st->smmu) ||
            !mapWindow(TB376FC_IPC2_IPCC_BASE, TB376FC_IPC2_IPCC_SIZE, kIOMapInhibitCache, &st->ipcc) ||
            !mapWindow(TB376FC_IPC2_SMEM_BASE, TB376FC_IPC2_SMEM_SIZE, kIOMapWriteCombineCache, &st->smem)) {
            unmapWindow(&st->smem);
            unmapWindow(&st->ipcc);
            unmapWindow(&st->smmu);
            unmapWindow(&st->rsc);
            return false;
        }
        st->coreMapped = true;
    }
    (void)mapTcsrToo; // SM8735P: NEVER map/touch Gunyah-trapped TCSR_MUTEX @ 0x01f40000
    return true;
}

static bool resolveMmioVa(const XnuIpc2State *st, uint64_t pa, uintptr_t *outVa) {
    const Ipc2Window *wins[4] = { &st->rsc, &st->smmu, &st->ipcc, &st->tcsr };
    for (unsigned i = 0u; i < 4u; ++i) {
        const Ipc2Window *w = wins[i];
        if (!w->va || pa < w->pa) {
            continue;
        }
        const uint64_t off = pa - w->pa;
        if (off <= w->bytes - 4ull && (off & 3ull) == 0ull) {
            *outVa = w->va + static_cast<uintptr_t>(off);
            return true;
        }
    }
    return false;
}

static int xnuRead32(void *raw, uint64_t pa, uint32_t *outVal) {
    const XnuIpc2State *st = static_cast<const XnuIpc2State *>(raw);
    uintptr_t va = 0u;
    if (!st || !outVal || tb376fc_ipc2_is_forbidden_pa(pa, 4ull) || !resolveMmioVa(st, pa, &va)) {
        return -1;
    }
    *outVal = *reinterpret_cast<volatile uint32_t *>(va);
    return 0;
}

static bool isXnuWriteAllowed(const XnuIpc2State *st, uint64_t pa) {
    if (!st || !st->allowWrites || tb376fc_ipc2_is_forbidden_pa(pa, 4ull)) {
        return false;
    }
    if (pa >= TB376FC_IPC2_APPS_RSC_BASE &&
        pa <= TB376FC_IPC2_APPS_RSC_BASE + TB376FC_IPC2_APPS_RSC_SIZE - 4ull) {
        return true;
    }
    if (pa >= TB376FC_IPC2_IPCC_BASE &&
        pa <= TB376FC_IPC2_IPCC_BASE + TB376FC_IPC2_IPCC_SIZE - 4ull) {
        return true;
    }
    if (st->smmuPageSize >= TB376FC_IPC2_SMMU_PAGE_SIZE &&
        pa >= TB376FC_IPC2_SMMU_APPS_BASE &&
        pa <= TB376FC_IPC2_SMMU_APPS_BASE + TB376FC_IPC2_SMMU_APPS_SIZE - 4ull) {
        const uint64_t off = pa - TB376FC_IPC2_SMMU_APPS_BASE;
        const uint64_t gr1 = st->smmuPageSize;
        const uint32_t banks[3] = {
            TB376FC_IPC2_SMMU_BANK_PCIE_QTB,
            TB376FC_IPC2_SMMU_BANK_LPASS_PRIMARY,
            TB376FC_IPC2_SMMU_BANK_LPASS_SECOND
        };
        for (unsigned i = 0u; i < 3u; ++i) {
            const uint64_t b = banks[i];
            if (off == gr1 + TB376FC_IPC2_SMMU_GR1_CBAR_OFF + 4ull * b ||
                off == gr1 + TB376FC_IPC2_SMMU_GR1_CBA2R_OFF + 4ull * b) {
                return true;
            }
            const uint64_t cb = (static_cast<uint64_t>(st->smmuGlobalPages) + b) * st->smmuPageSize;
            if (off >= cb && off <= cb + st->smmuPageSize - 4ull) {
                return true;
            }
        }
        if (off >= TB376FC_IPC2_SMMU_GR0_SMR_BASE && off < TB376FC_IPC2_SMMU_GR0_SMR_BASE + 512ull) {
            const int32_t slot = static_cast<int32_t>((off - TB376FC_IPC2_SMMU_GR0_SMR_BASE) / 4ull);
            return !tb376fc_ipc2_smmu_is_smr_slot_locked(slot);
        }
        if (off >= TB376FC_IPC2_SMMU_GR0_S2CR_BASE && off < TB376FC_IPC2_SMMU_GR0_S2CR_BASE + 512ull) {
            const int32_t slot = static_cast<int32_t>((off - TB376FC_IPC2_SMMU_GR0_S2CR_BASE) / 4ull);
            return !tb376fc_ipc2_smmu_is_smr_slot_locked(slot);
        }
    }
    return false;
}

static int xnuWrite32(void *raw, uint64_t pa, uint32_t val) {
    const XnuIpc2State *st = static_cast<const XnuIpc2State *>(raw);
    uintptr_t va = 0u;
    if (!st || !isXnuWriteAllowed(st, pa) || !resolveMmioVa(st, pa, &va)) {
        tb376fc_ipc2_blocked_writes = tb376fc_ipc2_blocked_writes + 1u;
        return -1;
    }
    *reinterpret_cast<volatile uint32_t *>(va) = val;
    return 0;
}

static void xnuDsb(void *raw) {
    (void)raw;
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy\n " ::: "memory");
#endif
}

static void xnuUdelay(void *raw, uint32_t us) {
    (void)raw;
    IODelay(us);
}

static void xnuCacheClean(void *raw, void *va, uint64_t pa, size_t bytes) {
    (void)raw;
    (void)pa;
    if (!va || !bytes) {
        return;
    }
#if defined(__arm64__) || defined(__aarch64__)
    uint64_t ctr = 0ull;
    __asm__ volatile("mrs %0, ctr_el0\n " : "=r"(ctr));
    uintptr_t line = static_cast<uintptr_t>(4u) << ((ctr >> 16) & 15u);
    if (line < 4u || line > 4096u) {
        line = 64u;
    }
    uintptr_t addr = reinterpret_cast<uintptr_t>(va) & ~(line - 1u);
    const uintptr_t end = reinterpret_cast<uintptr_t>(va) + bytes;
    __asm__ volatile("dsb sy\n " ::: "memory");
    for (; addr < end; addr += line) {
        __asm__ volatile("dc cvac, %0\n " :: "r"(addr) : "memory");
    }
    __asm__ volatile("dsb sy\n " ::: "memory");
#endif
}

static void xnuCacheInvalidate(void *raw, void *va, uint64_t pa, size_t bytes) {
    (void)raw;
    (void)pa;
    if (!va || !bytes) {
        return;
    }
#if defined(__arm64__) || defined(__aarch64__)
    uint64_t ctr = 0ull;
    __asm__ volatile("mrs %0, ctr_el0\n " : "=r"(ctr));
    uintptr_t line = static_cast<uintptr_t>(4u) << ((ctr >> 16) & 15u);
    if (line < 4u || line > 4096u) {
        line = 64u;
    }
    uintptr_t addr = reinterpret_cast<uintptr_t>(va) & ~(line - 1u);
    const uintptr_t end = reinterpret_cast<uintptr_t>(va) + bytes;
    __asm__ volatile("dsb sy\n " ::: "memory");
    for (; addr < end; addr += line) {
        __asm__ volatile("dc civac, %0\n " :: "r"(addr) : "memory");
    }
    __asm__ volatile("dsb sy\n " ::: "memory");
#endif
}

static int xnuSmcCall(void *raw, const Tb376fcIpc2SmcReq *req, Tb376fcIpc2SmcResp *resp) {
    (void)raw;
    if (!req || !resp) {
        return -1;
    }
#if defined(__arm64__) || defined(__aarch64__)
    register uint64_t x0 __asm__("x0") = req->fid;
    register uint64_t x1 __asm__("x1") = req->arginfo;
    register uint64_t x2 __asm__("x2") = req->args[0];
    register uint64_t x3 __asm__("x3") = req->args[1];
    register uint64_t x4 __asm__("x4") = req->args[2];
    register uint64_t x5 __asm__("x5") = req->args[3];
    register uint64_t x6 __asm__("x6") = req->session_id;
    __asm__ volatile(
        "dsb sy\n "
        "smc #0\n "
        "dsb sy\n "
        : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6)
        :
        : "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
    resp->status = static_cast<int64_t>(x0);
    resp->ret[0] = x1;
    resp->ret[1] = x2;
    resp->ret[2] = x3;
    resp->session_id = x6;
    return 0;
#else
    return -1;
#endif
}

static Tb376fcIpc2Mode queryXnuBootArgs(void) {
    uint32_t probeArg = 0u;
    uint32_t activeArg = 0u;
    if (PE_parse_boot_argn("tb376fc-ipc2-probe", &probeArg, sizeof(probeArg)) && probeArg == 1u) {
        return TB376FC_IPC2_MODE_PROBE;
    }
    if (PE_parse_boot_argn("tb376fc-ipc2", &activeArg, sizeof(activeArg)) && activeArg == 1u) {
        return TB376FC_IPC2_MODE_ACTIVE;
    }
    return TB376FC_IPC2_MODE_OFF;
}

static int executeXnuInitLocked(bool wantActive) {
    if (gIpc2State.initAttempted) {
        return gIpc2State.initRc;
    }
    if (!ensureCoreWindows(&gIpc2State, wantActive)) {
        gIpc2State.initRc = TB376FC_IPC2_ERR_MMIO;
        gIpc2State.initAttempted = true;
        tb376fc_ipc2_probe_status = TB376FC_IPC2_ERR_MMIO;
        IOLog("[tb376fc-ipc2] ERROR: failed to map RSC/SMMU/IPCC/SMEM windows\n");
        return TB376FC_IPC2_ERR_MMIO;
    }
    gIpc2State.allowWrites = false;
    __atomic_store_n(&gIpc2State.activeReady, false, __ATOMIC_RELEASE);

    // Run read-only probe against stack-local ops so global ops are never exposed half-initialized.
    Tb376fcIpc2MmioOps probeMmio;
    zeroMem(&probeMmio, sizeof(probeMmio));
    probeMmio.ctx = &gIpc2State;
    probeMmio.read32 = xnuRead32;
    probeMmio.write32 = nullptr;
    probeMmio.dsb = xnuDsb;
    probeMmio.udelay = xnuUdelay;
    probeMmio.cache_clean = xnuCacheClean;
    probeMmio.cache_invalidate = xnuCacheInvalidate;

    Tb376fcIpc2SmcOps probeSmcOps;
    zeroMem(&probeSmcOps, sizeof(probeSmcOps));
    probeSmcOps.ctx = &gIpc2State;
    probeSmcOps.call = xnuSmcCall;
    probeSmcOps.udelay = xnuUdelay;
    probeSmcOps.allow_mutating = false;

    uint32_t probeSmc = 0u;
    (void)PE_parse_boot_argn("tb376fc-ipc2-probe-smc", &probeSmc, sizeof(probeSmc));
    const int rc = tb376fc_ipc2_probe_all_ro(
        &probeMmio,
        (probeSmc == 1u) ? &probeSmcOps : nullptr,
        reinterpret_cast<const void *>(gIpc2State.smem.va),
        static_cast<size_t>(gIpc2State.smem.bytes),
        &gIpc2State.lastReport);

    uint32_t partMask = 0u;
    if (gIpc2State.lastReport.smem.has_global_part) partMask |= (1u << 0);
    if (gIpc2State.lastReport.smem.has_adsp_part) partMask |= (1u << 1);
    if (gIpc2State.lastReport.smem.has_wpss_part) partMask |= (1u << 2);
    if (gIpc2State.lastReport.smem.has_mpss_part) partMask |= (1u << 3);
    if (gIpc2State.lastReport.smem.has_cdsp_part) partMask |= (1u << 4);

    uint32_t fltMask = 0u;
    if (!gIpc2State.lastReport.smmu_pcie_b10.fsr_fault_clean) fltMask |= (1u << 0);
    if (!gIpc2State.lastReport.smmu_lpass_b11.fsr_fault_clean) fltMask |= (1u << 1);
    if (!gIpc2State.lastReport.smmu_lpass_b12.fsr_fault_clean) fltMask |= (1u << 2);

    // Populate global ops with their final RO/RW configuration BEFORE release-publishing opsPublished.
    gIpc2State.exposedMmioOps = probeMmio;
    gIpc2State.exposedSmcOps = probeSmcOps;
    if (wantActive && rc == TB376FC_IPC2_OK) {
        gIpc2State.smmuPageSize = gIpc2State.lastReport.smmu_pcie_b10.page_size;
        gIpc2State.smmuGlobalPages = gIpc2State.lastReport.smmu_pcie_b10.global_pages;
        gIpc2State.allowWrites = true;
        gIpc2State.exposedMmioOps.write32 = xnuWrite32;
        gIpc2State.exposedSmcOps.allow_mutating = true;
        (void)tb376fc_ipc2_ipcc_init_ctrl(&gIpc2State.exposedMmioOps);
    }

    tb376fc_ipc2_probe_status = rc;
    tb376fc_ipc2_ipcc_version = gIpc2State.lastReport.ipcc.version;
    tb376fc_ipc2_smem_ptable_entries = gIpc2State.lastReport.smem.ptable_entries;
    tb376fc_ipc2_smem_part_mask = partMask;
    tb376fc_ipc2_smmu_fault_mask = fltMask;

    __atomic_store_n(&gIpc2State.probeValid, true, __ATOMIC_RELEASE);
    __atomic_store_n(&gIpc2State.opsPublished, true, __ATOMIC_RELEASE);
    if (wantActive && rc == TB376FC_IPC2_OK) {
        __atomic_store_n(&tb376fc_ipc2_mode, static_cast<uint32_t>(TB376FC_IPC2_MODE_ACTIVE), __ATOMIC_RELEASE);
        __atomic_store_n(&gIpc2State.activeReady, true, __ATOMIC_RELEASE);
    } else if (!wantActive) {
        __atomic_store_n(&tb376fc_ipc2_mode, static_cast<uint32_t>(TB376FC_IPC2_MODE_PROBE), __ATOMIC_RELEASE);
    }
    gIpc2State.initRc = rc;
    gIpc2State.initAttempted = true;

    IOLog("[tb376fc-ipc2] probe rc=%d ipcc=0x%08x smem_pt=%u(mask=0x%x,max_items=%u) smmu_flt=0x%x\n",
          rc,
          static_cast<unsigned>(gIpc2State.lastReport.ipcc.version),
          static_cast<unsigned>(gIpc2State.lastReport.smem.ptable_entries),
          static_cast<unsigned>(partMask),
          static_cast<unsigned>(gIpc2State.lastReport.smem.max_item_count),
          static_cast<unsigned>(fltMask));
    return rc;
}

static int runXnuInitOnce(bool wantActive) {
    IOLock *lk = ensureSingletonLock(&gIpc2InitLock);
    if (lk != nullptr) {
        IOLockLock(lk);
        const int rc = executeXnuInitLocked(wantActive);
        IOLockUnlock(lk);
        return rc;
    }
    uint32_t expected = 0u;
    if (__atomic_compare_exchange_n(&gIpc2InitState, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        const int rc = executeXnuInitLocked(wantActive);
        __atomic_store_n(&gIpc2InitState, 2u, __ATOMIC_RELEASE);
        return rc;
    }
    for (uint32_t spin = 0u; spin < 5000u; ++spin) {
        if (__atomic_load_n(&gIpc2InitState, __ATOMIC_ACQUIRE) == 2u) {
            return gIpc2State.initRc;
        }
        IOSleep(1u);
    }
    return TB376FC_IPC2_ERR_TIMEOUT;
}

}  // namespace

extern "C" int tb376fc_ipc2_probe(void) {
    const Tb376fcIpc2Mode mode = queryXnuBootArgs();
    if (mode != TB376FC_IPC2_MODE_PROBE) {
        return TB376FC_IPC2_OK;
    }
    return runXnuInitOnce(false);
}

extern "C" int tb376fc_ipc2_start(void) {
    const Tb376fcIpc2Mode mode = queryXnuBootArgs();
    if (mode == TB376FC_IPC2_MODE_PROBE) {
        return runXnuInitOnce(false);
    }
    if (mode != TB376FC_IPC2_MODE_ACTIVE) {
        __atomic_store_n(&tb376fc_ipc2_mode, static_cast<uint32_t>(TB376FC_IPC2_MODE_OFF), __ATOMIC_RELEASE);
        return TB376FC_IPC2_OK;
    }
    return runXnuInitOnce(true);
}

extern "C" bool tb376fc_ipc2_is_active(void) {
    return __atomic_load_n(&gIpc2State.activeReady, __ATOMIC_ACQUIRE) &&
           __atomic_load_n(&gIpc2State.opsPublished, __ATOMIC_ACQUIRE) &&
           gIpc2State.allowWrites;
}

extern "C" Tb376fcIpc2Mode tb376fc_ipc2_get_mode(void) {
    return static_cast<Tb376fcIpc2Mode>(__atomic_load_n(&tb376fc_ipc2_mode, __ATOMIC_ACQUIRE));
}

extern "C" const Tb376fcIpc2MmioOps *tb376fc_ipc2_get_mmio_ops(void) {
    return __atomic_load_n(&gIpc2State.opsPublished, __ATOMIC_ACQUIRE) ? &gIpc2State.exposedMmioOps : nullptr;
}

extern "C" const Tb376fcIpc2SmcOps *tb376fc_ipc2_get_smc_ops(void) {
    return __atomic_load_n(&gIpc2State.opsPublished, __ATOMIC_ACQUIRE) ? &gIpc2State.exposedSmcOps : nullptr;
}

extern "C" int tb376fc_ipc2_get_smem_region(void **out_virt, size_t *out_bytes) {
    if (!out_virt || !out_bytes) {
        return TB376FC_IPC2_ERR_ARG;
    }
    if (!__atomic_load_n(&gIpc2State.opsPublished, __ATOMIC_ACQUIRE) || !gIpc2State.smem.va) {
        *out_virt = nullptr;
        *out_bytes = 0u;
        return TB376FC_IPC2_ERR_NOT_READY;
    }
    *out_virt = reinterpret_cast<void *>(gIpc2State.smem.va);
    *out_bytes = static_cast<size_t>(gIpc2State.smem.bytes);
    return TB376FC_IPC2_OK;
}

extern "C" int tb376fc_ipc2_get_last_probe(Tb376fcIpc2ProbeReport *out_report) {
    if (!out_report) {
        return TB376FC_IPC2_ERR_ARG;
    }
    if (!__atomic_load_n(&gIpc2State.probeValid, __ATOMIC_ACQUIRE)) {
        return TB376FC_IPC2_ERR_NOT_READY;
    }
    copyMem(out_report, &gIpc2State.lastReport, sizeof(*out_report));
    return TB376FC_IPC2_OK;
}

extern "C" void tb376fc_rpmh_drv2_lock(void) {
    IOLock *lk = ensureRpmhDrv2Lock();
    if (lk != nullptr) {
        IOLockLock(lk);
    }
}

extern "C" void tb376fc_rpmh_drv2_unlock(void) {
    IOLock *lk = __atomic_load_n(&gRpmhDrv2Lock, __ATOMIC_ACQUIRE);
    if (lk != nullptr) {
        IOLockUnlock(lk);
    }
}

#else  // TB376FC_IPC2_HOST_TEST

namespace {
static pthread_mutex_t gHostRpmhDrv2Mtx = PTHREAD_MUTEX_INITIALIZER;
}  // namespace

extern "C" __attribute__((weak)) void tb376fc_rpmh_drv2_lock(void) {
    (void)pthread_mutex_lock(&gHostRpmhDrv2Mtx);
}

extern "C" __attribute__((weak)) void tb376fc_rpmh_drv2_unlock(void) {
    (void)pthread_mutex_unlock(&gHostRpmhDrv2Mtx);
}

extern "C" int tb376fc_ipc2_probe(void) {
    return TB376FC_IPC2_ERR_DISABLED;
}

extern "C" int tb376fc_ipc2_start(void) {
    return TB376FC_IPC2_ERR_DISABLED;
}

extern "C" bool tb376fc_ipc2_is_active(void) {
    return false;
}

extern "C" Tb376fcIpc2Mode tb376fc_ipc2_get_mode(void) {
    return TB376FC_IPC2_MODE_OFF;
}

extern "C" const Tb376fcIpc2MmioOps *tb376fc_ipc2_get_mmio_ops(void) {
    return nullptr;
}

extern "C" const Tb376fcIpc2SmcOps *tb376fc_ipc2_get_smc_ops(void) {
    return nullptr;
}

extern "C" int tb376fc_ipc2_get_smem_region(void **out_virt, size_t *out_bytes) {
    if (out_virt) *out_virt = nullptr;
    if (out_bytes) *out_bytes = 0u;
    return TB376FC_IPC2_ERR_DISABLED;
}

extern "C" int tb376fc_ipc2_get_last_probe(Tb376fcIpc2ProbeReport *out_report) {
    if (!out_report) return TB376FC_IPC2_ERR_ARG;
    return TB376FC_IPC2_ERR_DISABLED;
}

#endif  // TB376FC_IPC2_HOST_TEST
