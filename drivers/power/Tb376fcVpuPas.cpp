/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * PAS ELF32/ELF64 parser and TZ PAS_ID=9 loader for vpu30_2v.mbn.
 */
#include "Tb376fcVpuInternal.h"

using namespace tb376fc_vpu_detail;

namespace {

constexpr uint32_t kPtLoad = 1u;
constexpr uint32_t kQcomMiPbtTypeMask = 0x07000000u;
constexpr uint32_t kQcomMiPbtHash = 0x02000000u;
constexpr uint32_t kQcomMiPbtReloc = 0x08000000u;

}  // namespace

extern "C" {

int tb376fc_iris_vpu_pas_parse_elf(
    const void *fw_buf,
    size_t fw_len,
    Tb376fcVpuPasElfInfo *out_info) {
    if (!fw_buf || !out_info || fw_len < 52u) return TB376FC_VPU_ERR_ELF;
    vpuZero(out_info, sizeof(*out_info));
    out_info->hash_seg_index = -1;
    out_info->min_paddr = UINT64_MAX;

    const uint8_t *b = static_cast<const uint8_t *>(fw_buf);
    if (b[0] != 0x7fu || b[1] != 'E' || b[2] != 'L' || b[3] != 'F') return TB376FC_VPU_ERR_ELF;
    if (b[5] != 1u) return TB376FC_VPU_ERR_ELF; /* little-endian only */

    const uint8_t cls = b[4];
    out_info->elf_class = cls;
    uint64_t phoff = 0ull;
    uint16_t phentsz = 0u;
    uint16_t phnum = 0u;
    uint64_t ehsz = 0ull;

    if (cls == 1u) {
        if (fw_len < 52u) return TB376FC_VPU_ERR_ELF;
        out_info->e_type = rdLe16(b + 16u);
        out_info->e_machine = rdLe16(b + 18u);
        out_info->e_entry = rdLe32(b + 24u);
        phoff = rdLe32(b + 28u);
        ehsz = rdLe16(b + 40u);
        phentsz = rdLe16(b + 42u);
        phnum = rdLe16(b + 44u);
        if (phentsz < 32u) return TB376FC_VPU_ERR_ELF;
    } else if (cls == 2u) {
        if (fw_len < 64u) return TB376FC_VPU_ERR_ELF;
        out_info->e_type = rdLe16(b + 16u);
        out_info->e_machine = rdLe16(b + 18u);
        out_info->e_entry = rdLe64(b + 24u);
        phoff = rdLe64(b + 32u);
        ehsz = rdLe16(b + 52u);
        phentsz = rdLe16(b + 54u);
        phnum = rdLe16(b + 56u);
        if (phentsz < 56u) return TB376FC_VPU_ERR_ELF;
    } else {
        return TB376FC_VPU_ERR_ELF;
    }

    if (phnum == 0u || phnum > TB376FC_VPU_PAS_MAX_PHDRS) return TB376FC_VPU_ERR_ELF;
    const uint64_t phTableBytes = static_cast<uint64_t>(phnum) * static_cast<uint64_t>(phentsz);
    if (phoff > fw_len || phTableBytes > (fw_len - phoff)) return TB376FC_VPU_ERR_ELF;

    out_info->phdr_count = phnum;
    out_info->ehdr_bytes = (ehsz > (phoff + phTableBytes)) ? ehsz : (phoff + phTableBytes);

    for (uint32_t i = 0u; i < phnum; ++i) {
        const uint8_t *ph = b + phoff + static_cast<size_t>(i) * phentsz;
        Tb376fcVpuPasSegment *seg = &out_info->segments[i];
        seg->index = i;
        if (cls == 1u) {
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
        if (seg->p_filesz > 0ull) {
            if (seg->p_offset > fw_len || seg->p_filesz > (fw_len - seg->p_offset)) {
                return TB376FC_VPU_ERR_ELF;
            }
        }
        const uint32_t qtype = seg->p_flags & kQcomMiPbtTypeMask;
        seg->is_hash = (qtype == kQcomMiPbtHash);
        seg->is_relocatable = (seg->p_flags & kQcomMiPbtReloc) != 0u;
        if (seg->is_hash && out_info->hash_seg_index < 0) {
            out_info->hash_seg_index = static_cast<int32_t>(i);
            out_info->hash_offset = seg->p_offset;
            out_info->hash_bytes = seg->p_filesz;
        }
        if (seg->p_type == kPtLoad && !seg->is_hash && seg->p_memsz > 0ull) {
            if (seg->p_filesz > seg->p_memsz) return TB376FC_VPU_ERR_ELF;
            if (seg->p_paddr > UINT64_MAX - seg->p_memsz) return TB376FC_VPU_ERR_ELF;
            seg->loadable = true;
            out_info->loadable_count += 1u;
            if (seg->is_relocatable) out_info->relocatable = true;
            if (seg->p_paddr < out_info->min_paddr) out_info->min_paddr = seg->p_paddr;
            if (seg->p_paddr + seg->p_memsz > out_info->max_paddr) {
                out_info->max_paddr = seg->p_paddr + seg->p_memsz;
            }
        }
    }

    if (out_info->loadable_count == 0u || out_info->min_paddr >= out_info->max_paddr) {
        return TB376FC_VPU_ERR_ELF;
    }
    out_info->mem_span_aligned = alignUpU64(out_info->max_paddr - out_info->min_paddr, 4096ull);
    out_info->metadata_bytes = out_info->ehdr_bytes + out_info->hash_bytes;
    return TB376FC_VPU_OK;
}

int tb376fc_iris_vpu_pas_extract_metadata(
    const Tb376fcVpuPasElfInfo *info,
    const void *fw_buf,
    size_t fw_len,
    void *meta_out,
    size_t meta_cap,
    size_t *out_meta_len) {
    if (!info || !fw_buf || !meta_out || !out_meta_len) return TB376FC_VPU_ERR_ARG;
    if (info->metadata_bytes == 0ull || info->metadata_bytes > meta_cap) return TB376FC_VPU_ERR_NOMEM;
    if (info->ehdr_bytes > fw_len) return TB376FC_VPU_ERR_ELF;
    const uint8_t *src = static_cast<const uint8_t *>(fw_buf);
    uint8_t *dst = static_cast<uint8_t *>(meta_out);
    vpuCopy(dst, src, static_cast<size_t>(info->ehdr_bytes));
    if (info->hash_bytes > 0ull) {
        if (info->hash_offset > fw_len || info->hash_bytes > (fw_len - info->hash_offset)) {
            return TB376FC_VPU_ERR_ELF;
        }
        vpuCopy(dst + info->ehdr_bytes, src + info->hash_offset, static_cast<size_t>(info->hash_bytes));
    }
    *out_meta_len = static_cast<size_t>(info->metadata_bytes);
    return TB376FC_VPU_OK;
}

int tb376fc_iris_vpu_pas_load_and_auth(
    const void *fw_buf,
    size_t fw_len,
    void *meta_scratch_va,
    uint64_t meta_scratch_pa,
    size_t meta_scratch_cap,
    void *carveout_va,
    uint64_t carveout_pa,
    uint64_t carveout_size,
    const Tb376fcVpuMmioOps *mmio,
    const Tb376fcVpuSmcOps *smc) {
    if (!fw_buf || !meta_scratch_va || !carveout_va || !smc) return TB376FC_VPU_ERR_ARG;
    if (!smc->allow_mutating || !smc->pas_init_image || !smc->pas_mem_setup || !smc->pas_auth_and_reset) {
        return TB376FC_VPU_ERR_PAS;
    }
    if (tb376fc_iris_vpu_is_forbidden_pa(meta_scratch_pa, meta_scratch_cap) ||
        tb376fc_iris_vpu_is_forbidden_pa(carveout_pa, carveout_size)) {
        return TB376FC_VPU_ERR_FORBIDDEN_PA;
    }
    static Tb376fcVpuPasElfInfo sElfInfo;
    int rc = tb376fc_iris_vpu_pas_parse_elf(fw_buf, fw_len, &sElfInfo);
    if (rc != TB376FC_VPU_OK) return rc;
    if (sElfInfo.mem_span_aligned > carveout_size) return TB376FC_VPU_ERR_BOUNDS;

    if (smc->pas_is_supported) {
        bool sup = false;
        if (smc->pas_is_supported(smc->ctx, TB376FC_VPU_PAS_ID, &sup) != 0 || !sup) {
            return TB376FC_VPU_ERR_PAS;
        }
    }
    size_t metaLen = 0u;
    rc = tb376fc_iris_vpu_pas_extract_metadata(&sElfInfo, fw_buf, fw_len, meta_scratch_va, meta_scratch_cap, &metaLen);
    if (rc != TB376FC_VPU_OK) return rc;
    mmioClean(mmio, meta_scratch_va, meta_scratch_pa, metaLen);
    mmioDsb(mmio);

    if (smc->pas_init_image(smc->ctx, TB376FC_VPU_PAS_ID, meta_scratch_pa, metaLen) != 0) {
        return TB376FC_VPU_ERR_PAS;
    }
    const uint8_t *src = static_cast<const uint8_t *>(fw_buf);
    uint8_t *dstBase = static_cast<uint8_t *>(carveout_va);
    /* Zero the entire aligned firmware span before loading segments so inter-segment gaps
     * never retain stale data from a prior boot across idle-collapse re-wake. */
    vpuZero(dstBase, static_cast<size_t>(sElfInfo.mem_span_aligned));
    for (uint32_t i = 0u; i < sElfInfo.phdr_count; ++i) {
        const Tb376fcVpuPasSegment &seg = sElfInfo.segments[i];
        if (!seg.loadable) continue;
        const uint64_t relOff = seg.p_paddr - sElfInfo.min_paddr;
        if (relOff > carveout_size || seg.p_memsz > (carveout_size - relOff)) {
            if (smc->allow_mutating && smc->pas_shutdown) {
                (void)smc->pas_shutdown(smc->ctx, TB376FC_VPU_PAS_ID);
            }
            return TB376FC_VPU_ERR_BOUNDS;
        }
        if (seg.p_filesz > 0ull) {
            vpuCopy(dstBase + relOff, src + seg.p_offset, static_cast<size_t>(seg.p_filesz));
        }
        if (seg.p_memsz > seg.p_filesz) {
            vpuZero(dstBase + relOff + seg.p_filesz, static_cast<size_t>(seg.p_memsz - seg.p_filesz));
        }
    }
    mmioClean(mmio, carveout_va, carveout_pa, static_cast<size_t>(sElfInfo.mem_span_aligned));
    mmioDsb(mmio);

    if (smc->pas_mem_setup(smc->ctx, TB376FC_VPU_PAS_ID, carveout_pa, sElfInfo.mem_span_aligned) != 0) {
        if (smc->allow_mutating && smc->pas_shutdown) {
            (void)smc->pas_shutdown(smc->ctx, TB376FC_VPU_PAS_ID);
        }
        return TB376FC_VPU_ERR_PAS;
    }
    if (smc->pas_auth_and_reset(smc->ctx, TB376FC_VPU_PAS_ID) != 0) {
        if (smc->allow_mutating && smc->pas_shutdown) {
            (void)smc->pas_shutdown(smc->ctx, TB376FC_VPU_PAS_ID);
        }
        return TB376FC_VPU_ERR_PAS;
    }
    return TB376FC_VPU_OK;
}

}  // extern "C"
