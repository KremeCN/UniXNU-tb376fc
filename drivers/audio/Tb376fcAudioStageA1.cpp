// SPDX-License-Identifier: BSD-2-Clause-Patent
// Audio ADSP Bringup: Dual-PAS Boot (dtb_pas=36 -> adsp_pas=1) + SMP2P (in=443, out=429) + GLINK ("adsp_apps")
#include "Tb376fcAudioInternal.h"

extern "C" {
volatile int tb376fc_audio_status = TB376FC_AUDIO_ERR_NOT_READY;
volatile uint32_t tb376fc_audio_mode = static_cast<uint32_t>(TB376FC_AUDIO_MODE_OFF);
volatile uint32_t tb376fc_audio_stage = static_cast<uint32_t>(TB376FC_AUDIO_STAGE_IDLE);
volatile uint32_t tb376fc_audio_aw_mask = 0u;
volatile uint32_t tb376fc_audio_spf_state = 0u;
volatile uint32_t tb376fc_audio_ioaudio2_registered = 0u;
volatile uint32_t tb376fc_audio_smmu_faults = 0u;
volatile uint32_t tb376fc_audio_blocked_writes = 0u;
volatile uint32_t tb376fc_audio_hw_mute = 0u;
volatile uint64_t tb376fc_audio_frames_tx = 0ull;
}

namespace {

using namespace tb376fc_audio_detail;

static bool rangesOverlap(uint64_t a0, uint64_t a1, uint64_t b0, uint64_t b1) {
    return (a0 < b1) && (b0 < a1);
}

static bool isWs(char c) {
    return c == ' ' || c == '\t' || c == '\n' || c == '\r';
}

struct FwPrefixReadCtx {
    const char *prefix;
    Tb376fcAudioFwReadFn fn;
    void *fn_ctx;
};

static void buildFwPath(char *dst, size_t cap, const char *prefix, const char *suffix) {
    if (!dst || cap == 0u) return;
    size_t pos = 0u;
    if (prefix) {
        for (size_t i = 0u; prefix[i] != '\0' && pos + 1u < cap; ++i) {
            dst[pos++] = prefix[i];
        }
    }
    if (suffix) {
        for (size_t i = 0u; suffix[i] != '\0' && pos + 1u < cap; ++i) {
            dst[pos++] = suffix[i];
        }
    }
    dst[pos] = '\0';
}

static int readSplitSegFromFw(
    void *raw,
    uint32_t seg_index,
    void *dst_buf,
    size_t expected_bytes,
    size_t *out_bytes_read) {
    if (out_bytes_read) *out_bytes_read = 0u;
    const FwPrefixReadCtx *c = static_cast<const FwPrefixReadCtx *>(raw);
    if (!c || !c->prefix || !c->fn || !dst_buf || seg_index > 99u) {
        return TB376FC_IPC2_ERR_ARG;
    }
    char ext[6];
    ext[0] = '.';
    ext[1] = 'b';
    ext[2] = static_cast<char>('0' + (seg_index / 10u));
    ext[3] = static_cast<char>('0' + (seg_index % 10u));
    ext[4] = '\0';
    char path[96];
    buildFwPath(path, sizeof(path), c->prefix, ext);
    size_t got = 0u;
    const int rc = c->fn(c->fn_ctx, path, dst_buf, expected_bytes, &got);
    if (rc != TB376FC_UFS_FW_OK || got != expected_bytes) {
        return TB376FC_IPC2_ERR_BOUNDS;
    }
    if (out_bytes_read) *out_bytes_read = got;
    return TB376FC_IPC2_OK;
}

static bool strEq16(const uint8_t *entryName, const char *target) {
    for (size_t i = 0u; i < 16u; ++i) {
        const char c = static_cast<char>(entryName[i]);
        if (c != target[i]) return false;
        if (target[i] == '\0') return true;
    }
    return false;
}

static uint8_t *findOrCreateSmp2pEntry(uint8_t *itemBase, const char *name, bool allowCreate) {
    if (rdLe32(itemBase + 0u) != TB376FC_AUDIO_SMP2P_MAGIC) return nullptr;
    const uint16_t total = rdLe16(itemBase + 12u);
    const uint16_t valid = rdLe16(itemBase + 14u);
    if (total == 0u || total > TB376FC_AUDIO_SMP2P_MAX_ENTRIES || valid > total) {
        return nullptr;
    }
    for (uint16_t i = 0u; i < valid; ++i) {
        uint8_t *ent = itemBase + 20u + static_cast<size_t>(i) * 20u;
        if (strEq16(ent, name)) return ent;
    }
    if (!allowCreate || valid >= total) return nullptr;
    uint8_t *ent = itemBase + 20u + static_cast<size_t>(valid) * 20u;
    zeroMem(ent, 20u);
    for (size_t i = 0u; i < 15u && name[i] != '\0'; ++i) {
        ent[i] = static_cast<uint8_t>(name[i]);
    }
    __atomic_thread_fence(__ATOMIC_RELEASE);
    wrLe16(itemBase + 14u, static_cast<uint16_t>(valid + 1u));
    return ent;
}

}  // namespace

extern "C" bool tb376fc_audio_is_forbidden_pa(uint64_t pa, uint64_t size) {
    if (size == 0ull) return false;
    if (pa > UINT64_MAX - size) return true;
    const uint64_t end = pa + size;
    if (rangesOverlap(pa, end, TB376FC_AUDIO_FORBID_TLMM_LO_START, TB376FC_AUDIO_FORBID_TLMM_LO_END)) {
        return true;
    }
    if (rangesOverlap(pa, end, TB376FC_AUDIO_FORBID_SPLASH_START, TB376FC_AUDIO_FORBID_SPLASH_END)) {
        return true;
    }
    if (rangesOverlap(pa, end, TB376FC_AUDIO_FORBID_TZ_HIGH_START, TB376FC_AUDIO_FORBID_TZ_HIGH_END)) {
        return true;
    }
    return tb376fc_ipc2_is_forbidden_pa(pa, size);
}

extern "C" void tb376fc_audio_volatile_zero(void *dst_va, size_t bytes) {
    if (!dst_va || bytes == 0u) return;
    uintptr_t p = reinterpret_cast<uintptr_t>(dst_va);
    size_t rem = bytes;
    while (rem > 0u && (p & 7u) != 0u) {
        *reinterpret_cast<volatile uint8_t *>(p) = 0u;
        ++p;
        --rem;
    }
    volatile uint64_t *p64 = reinterpret_cast<volatile uint64_t *>(p);
    const size_t n64 = rem >> 3;
    for (size_t i = 0u; i < n64; ++i) {
        p64[i] = 0ull;
    }
    p += (n64 << 3);
    rem &= 7u;
    while (rem > 0u) {
        *reinterpret_cast<volatile uint8_t *>(p) = 0u;
        ++p;
        --rem;
    }
}

extern "C" bool tb376fc_audio_resolve_hw_mute(const char *boot_args) {
    uint32_t hwMuteVal = 0u;
    return tb376fc_audio_parse_u32_boot_arg(boot_args, "tb376fc-audio-hw-mute", &hwMuteVal) &&
           (hwMuteVal != 0u);
}

extern "C" Tb376fcAudioMode tb376fc_audio_resolve_boot_mode(const char *boot_args) {
    uint32_t probeVal = 0u;
    if (tb376fc_audio_parse_u32_boot_arg(boot_args, "tb376fc-audio-probe", &probeVal) &&
        probeVal != 0u) {
        return TB376FC_AUDIO_MODE_PROBE;
    }
    uint32_t audioVal = 0u;
    const bool hasAudio = tb376fc_audio_parse_u32_boot_arg(boot_args, "tb376fc-audio", &audioVal);
    uint32_t chimeVal = 0u;
    const bool hasChime = tb376fc_audio_parse_u32_boot_arg(boot_args, "tb376fc-audio-chime", &chimeVal);
    const bool hwMuted = tb376fc_audio_resolve_hw_mute(boot_args);
    /* Safety rule: default chime=0 -> strictly silent ACTIVE mode; explicit chime=0 or hw-mute=1 forbids CHIME. */
    const bool chimeBlocked = hwMuted || (hasChime && (chimeVal == 0u));
    if (!chimeBlocked &&
        ((hasAudio && audioVal == 2u) || (hasChime && chimeVal != 0u))) {
        return TB376FC_AUDIO_MODE_CHIME;
    }
    if (hasAudio && audioVal != 0u) {
        return TB376FC_AUDIO_MODE_ACTIVE;
    }
    return TB376FC_AUDIO_MODE_OFF;
}

extern "C" bool tb376fc_audio_parse_u32_boot_arg(
    const char *boot_args,
    const char *key,
    uint32_t *out_val) {
    if (!boot_args || !key || key[0] == '\0' || !out_val) return false;
    size_t klen = 0u;
    while (key[klen] != '\0') ++klen;
    const char *p = boot_args;
    while (*p != '\0') {
        while (*p != '\0' && isWs(*p)) ++p;
        if (*p == '\0') break;
        const char *st = p;
        while (*p != '\0' && !isWs(*p)) ++p;
        const size_t tokLen = static_cast<size_t>(p - st);
        if (tokLen > klen + 1u && st[klen] == '=') {
            bool eq = true;
            for (size_t i = 0u; i < klen; ++i) {
                if (st[i] != key[i]) { eq = false; break; }
            }
            if (eq) {
                const char *vp = st + klen + 1u;
                const char *vend = p;
                uint32_t base = 10u;
                if ((vend - vp) > 2 && vp[0] == '0' && (vp[1] == 'x' || vp[1] == 'X')) {
                    base = 16u;
                    vp += 2;
                }
                if (vp == vend) return false;
                uint64_t acc = 0ull;
                for (; vp < vend; ++vp) {
                    const char c = *vp;
                    uint32_t d = 0u;
                    if (c >= '0' && c <= '9') d = static_cast<uint32_t>(c - '0');
                    else if (base == 16u && c >= 'a' && c <= 'f') d = static_cast<uint32_t>(10 + (c - 'a'));
                    else if (base == 16u && c >= 'A' && c <= 'F') d = static_cast<uint32_t>(10 + (c - 'A'));
                    else return false;
                    if (d >= base) return false;
                    acc = acc * base + d;
                    if (acc > 0xffffffffull) return false;
                }
                *out_val = static_cast<uint32_t>(acc);
                return true;
            }
        }
    }
    return false;
}

namespace {

static bool runStepHook(
    const Tb376fcAudioStageA1Params *p,
    Tb376fcAudioStageA1Result *res,
    uint32_t stepId,
    const char *desc,
    uint64_t arg0,
    uint64_t arg1) {
    if (res) res->last_step = stepId;
    if (p && p->step_hook) {
        if (!p->step_hook(p->step_ctx, stepId, desc, arg0, arg1)) {
            if (res) {
                res->stopped_by_max_step = true;
                res->status = TB376FC_AUDIO_OK;
            }
            tb376fc_audio_stage = static_cast<uint32_t>(TB376FC_AUDIO_STAGE_STOPPED_STEP);
            return false;
        }
    }
    return true;
}

static bool createTzShmBridge(
    const Tb376fcIpc2SmcOps *smc,
    uint64_t pa,
    size_t capBytes,
    uint64_t *outHandle) {
    if (outHandle) *outHandle = 0ull;
    if (!smc || !smc->call || !smc->allow_mutating || (pa & 0xfffull) != 0ull || capBytes == 0u) {
        return false;
    }
    const uint64_t sz4k = (static_cast<uint64_t>(capBytes) + 0xfffull) & ~0xfffull;
    Tb376fcIpc2SmcReq req{};
    Tb376fcIpc2SmcResp resp{};
    req.fid = TB376FC_AUDIO_SMC_SHMBRIDGE_CREATE;
    req.arginfo = 4u;
    req.args[0] = pa | 0x6ull;          /* pfn_and_ns_perm_flags (R|W) */
    req.args[1] = pa | 0x6ull;          /* ipfn_and_s_perm_flags (R|W) */
    req.args[2] = sz4k | (1ull << 9);   /* size_and_flags: 1 VMID      */
    req.args[3] = 3ull;                 /* VMID_HLOS = 3               */
    if (smc->call(smc->ctx, &req, &resp) != TB376FC_IPC2_OK || resp.status != 0) {
        return false;
    }
    if (outHandle) *outHandle = resp.ret[0];
    return true;
}

static void deleteTzShmBridge(const Tb376fcIpc2SmcOps *smc, uint64_t *ioHandle) {
    if (!smc || !smc->call || !smc->allow_mutating || !ioHandle || *ioHandle == 0ull) return;
    Tb376fcIpc2SmcReq req{};
    Tb376fcIpc2SmcResp resp{};
    req.fid = TB376FC_AUDIO_SMC_SHMBRIDGE_DELETE;
    req.arginfo = 1u;
    req.args[0] = *ioHandle;
    (void)smc->call(smc->ctx, &req, &resp);
    *ioHandle = 0ull;
}

}  // namespace

extern "C" int tb376fc_audio_pas_load_segments_sparse(
    const Tb376fcIpc2PasImage *img,
    const void *mdt_buf,
    size_t mdt_len,
    Tb376fcIpc2ReadSegFn read_seg,
    void *read_seg_ctx,
    void *carveout_va,
    uint64_t carveout_pa,
    uint64_t carveout_size,
    Tb376fcAudioMapSegFn map_seg_fn,
    Tb376fcAudioUnmapSegFn unmap_seg_fn,
    void *map_seg_ctx,
    const Tb376fcIpc2MmioOps *ipc_mmio,
    uint32_t *out_loaded_segments,
    uint32_t *out_holes_skipped) {
    if (out_loaded_segments) *out_loaded_segments = 0u;
    if (out_holes_skipped) *out_holes_skipped = 0u;
    if (!img || (!carveout_va && !map_seg_fn) || (map_seg_fn && !unmap_seg_fn)) {
        return TB376FC_AUDIO_ERR_ARG;
    }
    uint64_t relocBasePa = 0ull;
    int rc = tb376fc_ipc2_pas_validate_carveout(img, carveout_pa, carveout_size, &relocBasePa);
    if (rc != TB376FC_IPC2_OK) return mapIpc2Rc(rc);
    if (img->layout == TB376FC_IPC2_FW_LAYOUT_MONOLITHIC_MBN && !mdt_buf) return TB376FC_AUDIO_ERR_ARG;
    if (img->layout == TB376FC_IPC2_FW_LAYOUT_SPLIT_MDT && !read_seg) return TB376FC_AUDIO_ERR_ARG;

    uint8_t *dstBase = static_cast<uint8_t *>(carveout_va);
    const uint8_t *srcBase = static_cast<const uint8_t *>(mdt_buf);
    uint32_t loaded = 0u;
    uint32_t holes = 0u;
    bool hasPrev = false;
    uint64_t prevPageEnd = 0ull;

    for (uint32_t i = 0u; i < img->phdr_count; ++i) {
        const Tb376fcIpc2PasSegment *seg = &img->segments[i];
        if (!seg->loadable || seg->p_memsz == 0ull) continue;

        const uint64_t relOff = img->relocatable
            ? (seg->p_paddr - img->min_paddr)
            : (seg->p_paddr - carveout_pa);
        if (relOff > carveout_size || seg->p_memsz > carveout_size - relOff ||
            seg->p_filesz > seg->p_memsz) {
            return TB376FC_AUDIO_ERR_BOUNDS;
        }
        const uint64_t segPa = relocBasePa + relOff;
        if (tb376fc_audio_is_forbidden_pa(segPa, seg->p_memsz)) {
            return TB376FC_AUDIO_ERR_FORBIDDEN_PA;
        }
        const uint64_t segPageStart = segPa & ~0xfffull;
        const uint64_t segPageEnd = (segPa + seg->p_memsz + 0xfffull) & ~0xfffull;
        if (hasPrev && segPageStart > prevPageEnd) {
            holes += 1u; /* Non-HLOS sparse gap left 100% unmapped & untouched! */
        }
        hasPrev = true;
        if (segPageEnd > prevPageEnd) prevPageEnd = segPageEnd;

        void *segMapHandle = nullptr;
        uint8_t *segDst = nullptr;
        if (map_seg_fn) {
            const size_t mapBytes = static_cast<size_t>(segPageEnd - segPageStart);
            uint8_t *pageVa = static_cast<uint8_t *>(
                map_seg_fn(map_seg_ctx, segPageStart, mapBytes, &segMapHandle));
            if (!pageVa) return TB376FC_AUDIO_ERR_MMIO;
            segDst = pageVa + static_cast<size_t>(segPa - segPageStart);
        } else {
            segDst = dstBase + static_cast<size_t>(relOff);
        }

        int segRc = TB376FC_AUDIO_OK;
        if (seg->p_filesz > 0ull) {
            if (img->layout == TB376FC_IPC2_FW_LAYOUT_MONOLITHIC_MBN) {
                if (seg->p_offset > mdt_len ||
                    seg->p_filesz > static_cast<uint64_t>(mdt_len) - seg->p_offset) {
                    segRc = TB376FC_AUDIO_ERR_BOUNDS;
                } else {
                    copyMem(segDst, srcBase + static_cast<size_t>(seg->p_offset),
                            static_cast<size_t>(seg->p_filesz));
                }
            } else {
                size_t got = 0u;
                const int rrc = read_seg(read_seg_ctx, seg->index, segDst,
                                         static_cast<size_t>(seg->p_filesz), &got);
                if (rrc != TB376FC_IPC2_OK || got != static_cast<size_t>(seg->p_filesz)) {
                    segRc = TB376FC_AUDIO_ERR_FW_IO;
                }
            }
        }
        if (segRc == TB376FC_AUDIO_OK && seg->p_memsz > seg->p_filesz) {
            /* Zero ONLY [p_filesz .. p_memsz), NEVER sparse holes, NEVER dc zva! */
            tb376fc_audio_volatile_zero(
                segDst + static_cast<size_t>(seg->p_filesz),
                static_cast<size_t>(seg->p_memsz - seg->p_filesz));
        }
        /* Match mdt_loader.ko: WC write barrier ONLY — NEVER dc cvac across carveout! */
        if (ipc_mmio && ipc_mmio->dsb) ipc_mmio->dsb(ipc_mmio->ctx);
        if (map_seg_fn) unmap_seg_fn(map_seg_ctx, segMapHandle);
        if (segRc != TB376FC_AUDIO_OK) return segRc;
        loaded += 1u;
    }

    if (out_loaded_segments) *out_loaded_segments = loaded;
    if (out_holes_skipped) *out_holes_skipped = holes;
    return TB376FC_AUDIO_OK;
}

namespace {

static int pasPrepareAndLoadImpl(
    Tb376fcIpc2PasImage *imgPtr,
    uint32_t pas_id,
    const char *fw_prefix,
    Tb376fcAudioFwReadFn fw_read,
    void *fw_read_ctx,
    void *mdt_buf,
    size_t mdt_cap,
    void *meta_va,
    uint64_t meta_pa,
    size_t meta_cap,
    void *carveout_va,
    uint64_t carveout_pa,
    uint64_t carveout_size,
    Tb376fcAudioMapSegFn map_seg_fn,
    Tb376fcAudioUnmapSegFn unmap_seg_fn,
    void *map_seg_ctx,
    const Tb376fcIpc2MmioOps *ipc_mmio,
    const Tb376fcIpc2SmcOps *smc_ops,
    const Tb376fcAudioStageA1Params *step_params,
    Tb376fcAudioStageA1Result *step_res,
    uint32_t step_base,
    bool defer_auth_reset,
    bool *out_retried_full_size,
    uint32_t *out_holes_skipped,
    uint64_t *out_shm_handle,
    Tb376fcIpc2PasBootResult *out_res) {
    if (out_retried_full_size) *out_retried_full_size = false;
    if (out_holes_skipped) *out_holes_skipped = 0u;
    if (out_shm_handle) *out_shm_handle = 0ull;
    if (out_res) zeroMem(out_res, sizeof(*out_res));
    if (!imgPtr || !fw_prefix || !fw_read || !mdt_buf || !meta_va ||
        (!carveout_va && !map_seg_fn) || !smc_ops || mdt_cap < 128u) {
        if (out_res) out_res->status = TB376FC_AUDIO_ERR_ARG;
        return TB376FC_AUDIO_ERR_ARG;
    }
    if (!smc_ops->allow_mutating) {
        if (out_res) out_res->status = TB376FC_AUDIO_ERR_READONLY;
        return TB376FC_AUDIO_ERR_READONLY;
    }
    if ((meta_pa & 0xfffull) != 0ull || (carveout_pa & 0xfffull) != 0ull ||
        tb376fc_audio_is_forbidden_pa(meta_pa, meta_cap) ||
        tb376fc_audio_is_forbidden_pa(carveout_pa, carveout_size)) {
        if (out_res) out_res->status = TB376FC_AUDIO_ERR_FORBIDDEN_PA;
        return TB376FC_AUDIO_ERR_FORBIDDEN_PA;
    }

    char mdtPath[96];
    buildFwPath(mdtPath, sizeof(mdtPath), fw_prefix, ".mdt");
    size_t mdtBytes = 0u;
    if (fw_read(fw_read_ctx, mdtPath, mdt_buf, mdt_cap, &mdtBytes) != TB376FC_UFS_FW_OK || mdtBytes == 0u) {
        if (out_res) out_res->status = TB376FC_AUDIO_ERR_FW_IO;
        return TB376FC_AUDIO_ERR_FW_IO;
    }

    Tb376fcIpc2PasImage &img = *imgPtr;
    int rc = tb376fc_ipc2_pas_parse_elf(mdt_buf, mdtBytes, &img);
    if (rc != TB376FC_IPC2_OK) {
        const int mrc = mapIpc2Rc(rc);
        if (out_res) out_res->status = mrc;
        return mrc;
    }
    if (out_res) {
        out_res->pas_id = pas_id;
        out_res->layout = img.layout;
    }

    uint64_t relocPa = 0ull;
    rc = tb376fc_ipc2_pas_validate_carveout(&img, carveout_pa, carveout_size, &relocPa);
    if (rc != TB376FC_IPC2_OK) {
        const int mrc = mapIpc2Rc(rc);
        if (out_res) out_res->status = mrc;
        return mrc;
    }

    FwPrefixReadCtx segCtx{ fw_prefix, fw_read, fw_read_ctx };
    tb376fc_audio_volatile_zero(meta_va, meta_cap);
    size_t metaLen = 0u;
    rc = tb376fc_ipc2_pas_extract_metadata(
        &img, mdt_buf, mdtBytes, readSplitSegFromFw, &segCtx, meta_va, meta_cap, &metaLen);
    if (rc != TB376FC_IPC2_OK) {
        const int mrc = mapIpc2Rc(rc);
        if (out_res) out_res->status = mrc;
        return mrc;
    }
    if (ipc_mmio && ipc_mmio->cache_clean) {
        ipc_mmio->cache_clean(ipc_mmio->ctx, meta_va, meta_pa, metaLen);
    }
    if (ipc_mmio && ipc_mmio->dsb) ipc_mmio->dsb(ipc_mmio->ctx);

    if (step_base > 0u && !runStepHook(step_params, step_res, step_base, "pas_init_image", pas_id, meta_pa)) {
        return TB376FC_AUDIO_OK;
    }
    uint64_t shmHandle = 0ull;
    rc = tb376fc_ipc2_pas_init_image(smc_ops, pas_id, meta_pa, metaLen);
    if (rc != TB376FC_IPC2_OK) {
        if (createTzShmBridge(smc_ops, meta_pa, meta_cap, &shmHandle)) {
            if (step_res) step_res->shm_bridge_used = true;
            rc = tb376fc_ipc2_pas_init_image(smc_ops, pas_id, meta_pa, metaLen);
        }
    }
    if (rc != TB376FC_IPC2_OK) {
        deleteTzShmBridge(smc_ops, &shmHandle);
        if (out_res) out_res->status = TB376FC_AUDIO_ERR_PAS;
        return TB376FC_AUDIO_ERR_PAS;
    }
    if (out_shm_handle) *out_shm_handle = shmHandle;
    if (out_res) {
        out_res->metadata_bytes = metaLen;
        out_res->init_image_ok = true;
    }

    uint64_t setupSize = (img.mem_span_aligned <= carveout_size) ? img.mem_span_aligned : img.mem_span;
    if (step_base > 0u && !runStepHook(step_params, step_res, step_base + 1u, "pas_mem_setup", relocPa, setupSize)) {
        (void)tb376fc_ipc2_pas_shutdown(smc_ops, pas_id);
        deleteTzShmBridge(smc_ops, out_shm_handle ? out_shm_handle : &shmHandle);
        return TB376FC_AUDIO_OK;
    }
    if (img.relocatable) {
        rc = tb376fc_ipc2_pas_mem_setup(smc_ops, pas_id, relocPa, setupSize);
        if (rc != TB376FC_IPC2_OK && carveout_size > setupSize) {
            setupSize = carveout_size;
            if (out_retried_full_size) *out_retried_full_size = true;
            rc = tb376fc_ipc2_pas_mem_setup(smc_ops, pas_id, relocPa, setupSize);
        }
        if (rc != TB376FC_IPC2_OK) {
            (void)tb376fc_ipc2_pas_shutdown(smc_ops, pas_id);
            deleteTzShmBridge(smc_ops, out_shm_handle ? out_shm_handle : &shmHandle);
            if (out_res) out_res->status = TB376FC_AUDIO_ERR_PAS;
            return TB376FC_AUDIO_ERR_PAS;
        }
    }
    if (out_res) {
        out_res->reloc_base_pa = relocPa;
        out_res->mem_setup_size = setupSize;
        out_res->mem_setup_ok = true;
    }

    if (step_base > 0u && !runStepHook(step_params, step_res, step_base + 2u, "pas_load_sparse", pas_id, img.loadable_count)) {
        (void)tb376fc_ipc2_pas_shutdown(smc_ops, pas_id);
        deleteTzShmBridge(smc_ops, out_shm_handle ? out_shm_handle : &shmHandle);
        return TB376FC_AUDIO_OK;
    }
    uint32_t loadedSegs = 0u;
    uint32_t holesSkipped = 0u;
    rc = tb376fc_audio_pas_load_segments_sparse(
        &img, mdt_buf, mdtBytes, readSplitSegFromFw, &segCtx,
        carveout_va, carveout_pa, carveout_size,
        map_seg_fn, unmap_seg_fn, map_seg_ctx,
        ipc_mmio, &loadedSegs, &holesSkipped);
    if (out_holes_skipped) *out_holes_skipped = holesSkipped;
    if (rc != TB376FC_AUDIO_OK) {
        (void)tb376fc_ipc2_pas_shutdown(smc_ops, pas_id);
        deleteTzShmBridge(smc_ops, out_shm_handle ? out_shm_handle : &shmHandle);
        if (out_res) out_res->status = rc;
        return rc;
    }
    if (out_res) {
        out_res->loaded_segments = loadedSegs;
        out_res->segments_loaded_ok = true;
    }
    if (defer_auth_reset) {
        if (out_res) out_res->status = TB376FC_AUDIO_OK;
        return TB376FC_AUDIO_OK;
    }

    rc = tb376fc_ipc2_pas_auth_and_reset(smc_ops, pas_id);
    deleteTzShmBridge(smc_ops, out_shm_handle ? out_shm_handle : &shmHandle);
    if (rc != TB376FC_IPC2_OK) {
        (void)tb376fc_ipc2_pas_shutdown(smc_ops, pas_id);
        if (out_res) out_res->status = TB376FC_AUDIO_ERR_PAS;
        return TB376FC_AUDIO_ERR_PAS;
    }
    if (out_res) {
        out_res->auth_reset_ok = true;
        out_res->status = TB376FC_AUDIO_OK;
    }
    return TB376FC_AUDIO_OK;
}

static Tb376fcIpc2PasImage gFallbackPasImg;

static int pasPrepareAndLoad(
    uint32_t pas_id,
    const char *fw_prefix,
    Tb376fcAudioFwReadFn fw_read,
    void *fw_read_ctx,
    void *mdt_buf,
    size_t mdt_cap,
    void *meta_va,
    uint64_t meta_pa,
    size_t meta_cap,
    void *carveout_va,
    uint64_t carveout_pa,
    uint64_t carveout_size,
    Tb376fcAudioMapSegFn map_seg_fn,
    Tb376fcAudioUnmapSegFn unmap_seg_fn,
    void *map_seg_ctx,
    const Tb376fcIpc2MmioOps *ipc_mmio,
    const Tb376fcIpc2SmcOps *smc_ops,
    const Tb376fcAudioStageA1Params *step_params,
    Tb376fcAudioStageA1Result *step_res,
    uint32_t step_base,
    bool defer_auth_reset,
    bool *out_retried_full_size,
    uint32_t *out_holes_skipped,
    uint64_t *out_shm_handle,
    Tb376fcIpc2PasBootResult *out_res) {
    Tb376fcIpc2PasImage *imgScratch =
        (step_params && step_params->pas_img_scratch) ? step_params->pas_img_scratch : &gFallbackPasImg;
    return pasPrepareAndLoadImpl(
        imgScratch, pas_id, fw_prefix, fw_read, fw_read_ctx, mdt_buf, mdt_cap,
        meta_va, meta_pa, meta_cap, carveout_va, carveout_pa, carveout_size,
        map_seg_fn, unmap_seg_fn, map_seg_ctx, ipc_mmio, smc_ops,
        step_params, step_res, step_base, defer_auth_reset,
        out_retried_full_size, out_holes_skipped, out_shm_handle, out_res);
}

}  // namespace

extern "C" int tb376fc_audio_pas_boot_single(
    uint32_t pas_id,
    const char *fw_prefix,
    Tb376fcAudioFwReadFn fw_read,
    void *fw_read_ctx,
    void *mdt_buf,
    size_t mdt_cap,
    void *meta_va,
    uint64_t meta_pa,
    size_t meta_cap,
    void *carveout_va,
    uint64_t carveout_pa,
    uint64_t carveout_size,
    const Tb376fcIpc2MmioOps *ipc_mmio,
    const Tb376fcIpc2SmcOps *smc_ops,
    bool *out_retried_full_size,
    Tb376fcIpc2PasBootResult *out_res) {
    return pasPrepareAndLoad(
        pas_id, fw_prefix, fw_read, fw_read_ctx, mdt_buf, mdt_cap,
        meta_va, meta_pa, meta_cap, carveout_va, carveout_pa, carveout_size,
        nullptr, nullptr, nullptr, ipc_mmio, smc_ops,
        nullptr, nullptr, 0u, false, out_retried_full_size, nullptr, nullptr, out_res);
}

extern "C" int tb376fc_audio_smp2p_init_out(
    void *smem_virt,
    size_t smem_bytes,
    const Tb376fcIpc2MmioOps *ipc_mmio) {
    if (!smem_virt || smem_bytes < 16384u) return TB376FC_AUDIO_ERR_ARG;
    if (ipc_mmio && !ipc_mmio->write32) return TB376FC_AUDIO_ERR_READONLY;

    Tb376fcIpc2SmemSlice outSlice{};
    /* SM8735P silicon safety rules:
     * 1) Query ONLY private APPS<->ADSP $PRT via audioSmemGetPrivateItem (0 HOST_GLOBAL / <512 TOC!).
     * 2) Pass nullptr for hwlock_ops (0x01f43000 TCSR_MUTEX traps at EL2 Stage-2). */
    int rc = audioSmemGetPrivateItem(
        smem_virt, smem_bytes, TB376FC_IPC2_SMEM_HOST_ADSP,
        TB376FC_AUDIO_SMP2P_OUT_SMEM_ID, &outSlice);
    if (rc == TB376FC_IPC2_ERR_NOT_FOUND) {
        Tb376fcIpc2SmemPart adspPart;
        zeroMem(&adspPart, sizeof(adspPart));
        const int pRc = tb376fc_ipc2_smem_find_partition(
            smem_virt, smem_bytes, TB376FC_IPC2_SMEM_HOST_APPS, TB376FC_IPC2_SMEM_HOST_ADSP, &adspPart);
        if (pRc != TB376FC_IPC2_OK || !adspPart.valid) {
            return TB376FC_AUDIO_ERR_NOT_FOUND;
        }
        rc = tb376fc_ipc2_smem_alloc_item(
            smem_virt, smem_bytes, nullptr, TB376FC_IPC2_SMEM_HOST_ADSP,
            TB376FC_AUDIO_SMP2P_OUT_SMEM_ID, TB376FC_AUDIO_SMP2P_ITEM_BYTES, false, &outSlice);
        if (rc == TB376FC_IPC2_OK && !outSlice.from_private_part) {
            return TB376FC_AUDIO_ERR_FORBIDDEN_PA;
        }
    }
    if (rc != TB376FC_IPC2_OK) return mapIpc2Rc(rc);
    if (!outSlice.from_private_part || outSlice.size < TB376FC_AUDIO_SMP2P_ITEM_BYTES) {
        return TB376FC_AUDIO_ERR_BOUNDS;
    }

    uint8_t *hdr = static_cast<uint8_t *>(outSlice.virt);
    if (rdLe32(hdr + 0u) != TB376FC_AUDIO_SMP2P_MAGIC) {
        zeroMem(hdr, TB376FC_AUDIO_SMP2P_ITEM_BYTES);
        wrLe32(hdr + 4u, static_cast<uint32_t>(TB376FC_AUDIO_SMP2P_VER) |
                         (TB376FC_AUDIO_SMP2P_FEAT_SSR_ACK << 8));
        wrLe16(hdr + 8u, TB376FC_IPC2_SMEM_HOST_APPS);
        wrLe16(hdr + 10u, TB376FC_IPC2_SMEM_HOST_ADSP);
        wrLe16(hdr + 12u, TB376FC_AUDIO_SMP2P_MAX_ENTRIES);
        wrLe16(hdr + 14u, 0u);
        wrLe32(hdr + 16u, 0u);
        __atomic_thread_fence(__ATOMIC_RELEASE);
        wrLe32(hdr + 0u, TB376FC_AUDIO_SMP2P_MAGIC);
    }
    (void)findOrCreateSmp2pEntry(hdr, "master-kernel", true);
    (void)findOrCreateSmp2pEntry(hdr, "sleepstate", true);
    (void)findOrCreateSmp2pEntry(hdr, "rdbg", true);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    if (ipc_mmio) {
        return mapIpc2Rc(tb376fc_ipc2_ipcc_trigger_tx(
            ipc_mmio, TB376FC_IPC2_IPCC_CLIENT_LPASS, TB376FC_IPC2_IPCC_SIG_SMP2P));
    }
    return TB376FC_AUDIO_OK;
}

extern "C" int tb376fc_audio_smp2p_set_master_bits(
    void *smem_virt,
    size_t smem_bytes,
    const Tb376fcIpc2MmioOps *ipc_mmio,
    uint32_t set_mask,
    uint32_t clear_mask) {
    int rc = tb376fc_audio_smp2p_init_out(smem_virt, smem_bytes, nullptr);
    if (rc != TB376FC_AUDIO_OK) return rc;
    if (ipc_mmio && !ipc_mmio->write32) return TB376FC_AUDIO_ERR_READONLY;

    Tb376fcIpc2SmemSlice outSlice{};
    rc = mapIpc2Rc(audioSmemGetPrivateItem(
        smem_virt, smem_bytes, TB376FC_IPC2_SMEM_HOST_ADSP,
        TB376FC_AUDIO_SMP2P_OUT_SMEM_ID, &outSlice));
    if (rc != TB376FC_AUDIO_OK) return rc;

    uint8_t *hdr = static_cast<uint8_t *>(outSlice.virt);
    uint8_t *ent = findOrCreateSmp2pEntry(hdr, "master-kernel", true);
    if (!ent) return TB376FC_AUDIO_ERR_NOT_FOUND;

    const uint32_t cur = rdLe32(ent + 16u);
    wrLe32(ent + 16u, (cur & ~clear_mask) | set_mask);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    if (ipc_mmio) {
        return mapIpc2Rc(tb376fc_ipc2_ipcc_trigger_tx(
            ipc_mmio, TB376FC_IPC2_IPCC_CLIENT_LPASS, TB376FC_IPC2_IPCC_SIG_SMP2P));
    }
    return TB376FC_AUDIO_OK;
}

extern "C" int tb376fc_audio_smp2p_poll_slave(
    void *smem_virt,
    size_t smem_bytes,
    const Tb376fcIpc2MmioOps *ipc_mmio,
    bool ack_ssr_restart,
    Tb376fcAudioSmp2pState *out_state) {
    if (!smem_virt || !out_state || smem_bytes < 16384u) return TB376FC_AUDIO_ERR_ARG;
    zeroMem(out_state, sizeof(*out_state));

    Tb376fcIpc2SmemSlice inSlice{};
    const int rc = audioSmemGetPrivateItem(
        smem_virt, smem_bytes, TB376FC_IPC2_SMEM_HOST_ADSP,
        TB376FC_AUDIO_SMP2P_IN_SMEM_ID, &inSlice);
    if (rc != TB376FC_IPC2_OK) return mapIpc2Rc(rc);
    if (inSlice.size < 40u) return TB376FC_AUDIO_ERR_BOUNDS;

    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    uint8_t *inHdr = static_cast<uint8_t *>(inSlice.virt);
    out_state->magic_ok = (rdLe32(inHdr + 0u) == TB376FC_AUDIO_SMP2P_MAGIC);
    if (!out_state->magic_ok) return TB376FC_AUDIO_ERR_NOT_READY;

    out_state->in_local_pid = rdLe16(inHdr + 8u);
    out_state->in_remote_pid = rdLe16(inHdr + 10u);
    out_state->pids_ok = (out_state->in_local_pid == TB376FC_IPC2_SMEM_HOST_ADSP) &&
                         (out_state->in_remote_pid == TB376FC_IPC2_SMEM_HOST_APPS);
    out_state->slave_flags = rdLe32(inHdr + 16u);

    uint8_t *slaveEnt = findOrCreateSmp2pEntry(inHdr, "slave-kernel", false);
    if (slaveEnt) {
        out_state->slave_bits = rdLe32(slaveEnt + 16u);
        out_state->fatal = (out_state->slave_bits & TB376FC_AUDIO_SMP2P_BIT_FATAL) != 0u;
        out_state->ready = (out_state->slave_bits & TB376FC_AUDIO_SMP2P_BIT_READY) != 0u;
        out_state->handover = (out_state->slave_bits & TB376FC_AUDIO_SMP2P_BIT_HANDOVER) != 0u;
        out_state->stop_ack = (out_state->slave_bits & TB376FC_AUDIO_SMP2P_BIT_STOP_ACK) != 0u;
        out_state->shutdown_ack = (out_state->slave_bits & TB376FC_AUDIO_SMP2P_BIT_SHUTDOWN_ACK) != 0u;
    }

    if (out_state->fatal) {
        Tb376fcIpc2SmemSlice crashSlice{};
        if (audioSmemGetPrivateItem(
                smem_virt, smem_bytes, TB376FC_IPC2_SMEM_HOST_ADSP,
                TB376FC_AUDIO_SMEM_ADSP_CRASH, &crashSlice) == TB376FC_IPC2_OK &&
            crashSlice.size > 0u) {
            copyStrBounded(
                out_state->crash_reason, sizeof(out_state->crash_reason),
                static_cast<const uint8_t *>(crashSlice.virt), crashSlice.size);
        }
    }

    if (ack_ssr_restart) {
        Tb376fcIpc2SmemSlice outSlice{};
        if (audioSmemGetPrivateItem(
                smem_virt, smem_bytes, TB376FC_IPC2_SMEM_HOST_ADSP,
                TB376FC_AUDIO_SMP2P_OUT_SMEM_ID, &outSlice) == TB376FC_IPC2_OK &&
            outSlice.size >= 20u) {
            uint8_t *outHdr = static_cast<uint8_t *>(outSlice.virt);
            const uint32_t outFlags = rdLe32(outHdr + 16u);
            const bool doneSet = (out_state->slave_flags & TB376FC_AUDIO_SMP2P_FLAG_RESTART_DONE) != 0u;
            const bool ackSet = (outFlags & TB376FC_AUDIO_SMP2P_FLAG_RESTART_ACK) != 0u;
            if (doneSet != ackSet) {
                const uint32_t nextFlags = doneSet
                    ? (outFlags | TB376FC_AUDIO_SMP2P_FLAG_RESTART_ACK)
                    : (outFlags & ~TB376FC_AUDIO_SMP2P_FLAG_RESTART_ACK);
                wrLe32(outHdr + 16u, nextFlags);
                __atomic_thread_fence(__ATOMIC_RELEASE);
                out_state->ssr_ack_toggled = true;
                if (ipc_mmio && ipc_mmio->write32) {
                    (void)tb376fc_ipc2_ipcc_trigger_tx(
                        ipc_mmio, TB376FC_IPC2_IPCC_CLIENT_LPASS, TB376FC_IPC2_IPCC_SIG_SMP2P);
                }
            }
        }
    }

    if (out_state->fatal) return TB376FC_AUDIO_ERR_SMP2P_FATAL;
    return TB376FC_AUDIO_OK;
}

extern "C" int tb376fc_audio_stage_a1_bringup(
    const Tb376fcAudioStageA1Params *params,
    Tb376fcAudioStageA1Result *out_res) {
    if (!params || !out_res || !params->fw_read || !params->mdt_scratch_va ||
        !params->meta_scratch_va ||
        ((!params->dtb_carveout_va || !params->adsp_carveout_va) && !params->map_carveout_seg) ||
        !params->smc_ops) {
        return TB376FC_AUDIO_ERR_ARG;
    }
    zeroMem(out_res, sizeof(*out_res));

    // Step 4: Prepare outbound SMP2P item 429 in private $PRT BEFORE PAS boot (no pre-PAS IPCC kick!)
    if (params->smem_virt && params->smem_bytes >= 16384u) {
        if (!runStepHook(params, out_res, 4u, "smp2p_init_out_priv", TB376FC_AUDIO_SMP2P_OUT_SMEM_ID, 0u)) {
            return TB376FC_AUDIO_OK;
        }
        const int sRc = tb376fc_audio_smp2p_init_out(
            params->smem_virt, params->smem_bytes, nullptr);
        if (sRc != TB376FC_AUDIO_OK) {
            out_res->status = sRc;
            return sRc;
        }
    }

    // Steps 5..7: adsp_load equivalent — init_image(36) -> mem_setup(36) -> sparse load adsp_dtb
    uint64_t dtbShm = 0ull;
    uint64_t adspShm = 0ull;
    int rc = pasPrepareAndLoad(
        TB376FC_AUDIO_PAS_ID_ADSP_DTB, "adsp/adsp_dtb",
        params->fw_read, params->fw_read_ctx,
        params->mdt_scratch_va, params->mdt_scratch_cap,
        params->meta_scratch_va, params->meta_scratch_pa, params->meta_scratch_cap,
        params->dtb_carveout_va, params->dtb_carveout_pa, params->dtb_carveout_size,
        params->map_carveout_seg, params->unmap_carveout_seg, params->carveout_map_ctx,
        params->ipc_mmio, params->smc_ops,
        params, out_res, 5u, true,
        &out_res->dtb_mem_setup_retried_full, &out_res->dtb_holes_skipped, &dtbShm, &out_res->dtb_boot);
    if (out_res->stopped_by_max_step) return TB376FC_AUDIO_OK;
    if (rc != TB376FC_AUDIO_OK) {
        deleteTzShmBridge(params->smc_ops, &dtbShm);
        out_res->status = rc;
        return rc;
    }

    // Step 8: adsp_start power/QMP vote (cx/mx/lcx/lmx/lnoc/xo + AOSS QMP load_state=adsp val=on)
    if (params->power_vote_hook) {
        if (!runStepHook(params, out_res, 8u, "adsp_power_qmp_vote", 0u, 0u)) {
            (void)tb376fc_ipc2_pas_shutdown(params->smc_ops, TB376FC_AUDIO_PAS_ID_ADSP_DTB);
            deleteTzShmBridge(params->smc_ops, &dtbShm);
            return TB376FC_AUDIO_OK;
        }
        rc = params->power_vote_hook(params->power_vote_ctx);
        if (rc != TB376FC_AUDIO_OK) {
            (void)tb376fc_ipc2_pas_shutdown(params->smc_ops, TB376FC_AUDIO_PAS_ID_ADSP_DTB);
            deleteTzShmBridge(params->smc_ops, &dtbShm);
            out_res->status = rc;
            return rc;
        }
    }

    // Step 9: Authenticate & release DTB PAS (pas_id=36) BEFORE main ADSP PAS (pas_id=1)
    if (!runStepHook(params, out_res, 9u, "pas_auth_reset_dtb", TB376FC_AUDIO_PAS_ID_ADSP_DTB, 0u)) {
        (void)tb376fc_ipc2_pas_shutdown(params->smc_ops, TB376FC_AUDIO_PAS_ID_ADSP_DTB);
        deleteTzShmBridge(params->smc_ops, &dtbShm);
        return TB376FC_AUDIO_OK;
    }
    if (tb376fc_ipc2_pas_auth_and_reset(params->smc_ops, TB376FC_AUDIO_PAS_ID_ADSP_DTB) != TB376FC_IPC2_OK) {
        (void)tb376fc_ipc2_pas_shutdown(params->smc_ops, TB376FC_AUDIO_PAS_ID_ADSP_DTB);
        deleteTzShmBridge(params->smc_ops, &dtbShm);
        out_res->dtb_boot.status = TB376FC_AUDIO_ERR_PAS;
        out_res->status = TB376FC_AUDIO_ERR_PAS;
        return TB376FC_AUDIO_ERR_PAS;
    }
    out_res->dtb_boot.auth_reset_ok = true;
    tb376fc_audio_stage = static_cast<uint32_t>(TB376FC_AUDIO_STAGE_A1_DTB_PAS);

    // Steps 10..12: Separate ADSP meta DMA buffer + sparse segment load (skips 48K & 940K holes!)
    void *adspMetaVa = params->adsp_meta_scratch_va ? params->adsp_meta_scratch_va : params->meta_scratch_va;
    uint64_t adspMetaPa = params->adsp_meta_scratch_va ? params->adsp_meta_scratch_pa : params->meta_scratch_pa;
    size_t adspMetaCap = params->adsp_meta_scratch_va ? params->adsp_meta_scratch_cap : params->meta_scratch_cap;

    rc = pasPrepareAndLoad(
        TB376FC_AUDIO_PAS_ID_ADSP, "adsp/adsp",
        params->fw_read, params->fw_read_ctx,
        params->mdt_scratch_va, params->mdt_scratch_cap,
        adspMetaVa, adspMetaPa, adspMetaCap,
        params->adsp_carveout_va, params->adsp_carveout_pa, params->adsp_carveout_size,
        params->map_carveout_seg, params->unmap_carveout_seg, params->carveout_map_ctx,
        params->ipc_mmio, params->smc_ops,
        params, out_res, 10u, true,
        nullptr, &out_res->adsp_holes_skipped, &adspShm, &out_res->adsp_boot);
    if (out_res->stopped_by_max_step) {
        (void)tb376fc_ipc2_pas_shutdown(params->smc_ops, TB376FC_AUDIO_PAS_ID_ADSP_DTB);
        deleteTzShmBridge(params->smc_ops, &adspShm);
        deleteTzShmBridge(params->smc_ops, &dtbShm);
        return TB376FC_AUDIO_OK;
    }
    if (rc != TB376FC_AUDIO_OK) {
        (void)tb376fc_ipc2_pas_shutdown(params->smc_ops, TB376FC_AUDIO_PAS_ID_ADSP_DTB);
        deleteTzShmBridge(params->smc_ops, &adspShm);
        deleteTzShmBridge(params->smc_ops, &dtbShm);
        out_res->rollback_shutdown_issued = true;
        out_res->status = rc;
        return rc;
    }

    // Step 13: Authenticate & release main ADSP Hexagon (pas_id=1)
    if (!runStepHook(params, out_res, 13u, "pas_auth_reset_adsp", TB376FC_AUDIO_PAS_ID_ADSP, 0u)) {
        (void)tb376fc_ipc2_pas_shutdown(params->smc_ops, TB376FC_AUDIO_PAS_ID_ADSP);
        (void)tb376fc_ipc2_pas_shutdown(params->smc_ops, TB376FC_AUDIO_PAS_ID_ADSP_DTB);
        deleteTzShmBridge(params->smc_ops, &adspShm);
        deleteTzShmBridge(params->smc_ops, &dtbShm);
        return TB376FC_AUDIO_OK;
    }
    if (tb376fc_ipc2_pas_auth_and_reset(params->smc_ops, TB376FC_AUDIO_PAS_ID_ADSP) != TB376FC_IPC2_OK) {
        (void)tb376fc_ipc2_pas_shutdown(params->smc_ops, TB376FC_AUDIO_PAS_ID_ADSP);
        (void)tb376fc_ipc2_pas_shutdown(params->smc_ops, TB376FC_AUDIO_PAS_ID_ADSP_DTB);
        deleteTzShmBridge(params->smc_ops, &adspShm);
        deleteTzShmBridge(params->smc_ops, &dtbShm);
        out_res->rollback_shutdown_issued = true;
        out_res->adsp_boot.status = TB376FC_AUDIO_ERR_PAS;
        out_res->status = TB376FC_AUDIO_ERR_PAS;
        return TB376FC_AUDIO_ERR_PAS;
    }
    out_res->adsp_boot.auth_reset_ok = true;
    tb376fc_audio_stage = static_cast<uint32_t>(TB376FC_AUDIO_STAGE_A1_ADSP_PAS);

    // Step 14: Wait for SMP2P inbound item 443 ("slave-kernel", pid 2->0) READY + GLINK "adsp_apps"
    if (!runStepHook(params, out_res, 14u, "smp2p_wait_ready", TB376FC_AUDIO_SMP2P_IN_SMEM_ID, 0u)) {
        deleteTzShmBridge(params->smc_ops, &adspShm);
        deleteTzShmBridge(params->smc_ops, &dtbShm);
        return TB376FC_AUDIO_OK;
    }
    if (params->smem_virt && params->smem_bytes >= 16384u) {
        const uint32_t maxPolls = (params->smp2p_poll_iters == 0u) ? 500u : params->smp2p_poll_iters;
        const uint32_t delayUs = (params->smp2p_poll_delay_us == 0u) ? 2000u : params->smp2p_poll_delay_us;
        bool readyOk = false;
        for (uint32_t iter = 0u; iter < maxPolls; ++iter) {
            rc = tb376fc_audio_smp2p_poll_slave(
                params->smem_virt, params->smem_bytes, params->ipc_mmio, true, &out_res->smp2p);
            if (rc == TB376FC_AUDIO_ERR_SMP2P_FATAL) {
                (void)tb376fc_ipc2_pas_shutdown(params->smc_ops, TB376FC_AUDIO_PAS_ID_ADSP);
                (void)tb376fc_ipc2_pas_shutdown(params->smc_ops, TB376FC_AUDIO_PAS_ID_ADSP_DTB);
                deleteTzShmBridge(params->smc_ops, &adspShm);
                deleteTzShmBridge(params->smc_ops, &dtbShm);
                out_res->rollback_shutdown_issued = true;
                out_res->status = rc;
                return rc;
            }
            if (rc == TB376FC_AUDIO_OK && out_res->smp2p.ready) {
                readyOk = true;
                break;
            }
            if (params->ipc_mmio && params->ipc_mmio->udelay) {
                params->ipc_mmio->udelay(params->ipc_mmio->ctx, delayUs);
            }
        }
        if (!readyOk) {
            (void)tb376fc_ipc2_pas_shutdown(params->smc_ops, TB376FC_AUDIO_PAS_ID_ADSP);
            (void)tb376fc_ipc2_pas_shutdown(params->smc_ops, TB376FC_AUDIO_PAS_ID_ADSP_DTB);
            deleteTzShmBridge(params->smc_ops, &adspShm);
            deleteTzShmBridge(params->smc_ops, &dtbShm);
            out_res->rollback_shutdown_issued = true;
            out_res->status = TB376FC_AUDIO_ERR_TIMEOUT;
            return TB376FC_AUDIO_ERR_TIMEOUT;
        }
        tb376fc_audio_stage = static_cast<uint32_t>(TB376FC_AUDIO_STAGE_A1_SMP2P_RDY);
    }
    deleteTzShmBridge(params->smc_ops, &adspShm);
    deleteTzShmBridge(params->smc_ops, &dtbShm);

    // 5. Open GLINK "adsp_apps" (GPR) channel ONLY (rebind private item 480 + handle RX_INTENT_REQ!)
    if (params->glink) {
        audioBindPrivateGlinkRxFifo(params->glink);
        if (!params->glink->version_sent) {
            rc = mapIpc2Rc(tb376fc_ipc2_glink_send_version(
                params->glink, TB376FC_IPC2_GLINK_FEAT_INTENTLESS));
            if (rc != TB376FC_AUDIO_OK) {
                out_res->status = rc;
                return rc;
            }
        }
        rc = mapIpc2Rc(tb376fc_ipc2_glink_open_channel(
            params->glink, TB376FC_AUDIO_GLINK_CH_GPR, &out_res->glink_gpr_lcid));
        if (rc != TB376FC_AUDIO_OK) {
            out_res->status = rc;
            return rc;
        }
        /* Pre-reserve a local channel table slot for "PMIC_RTR_ADSP_APPS" (0 wire bytes sent)
         * so ADSP's CMD_OPEN for BATTMGR is guaranteed captured even if ADSP opens >15 other channels. */
        bool hasPmicSlot = false;
        for (uint32_t c = 0u; c < TB376FC_IPC2_GLINK_MAX_CHANNELS; ++c) {
            const Tb376fcIpc2GlinkChannel *ch = &params->glink->channels[c];
            if (!ch->allocated) continue;
            bool eq = true;
            static const char kPmicCh[] = TB376FC_AUDIO_GLINK_CH_PMIC;
            for (size_t k = 0u; k < sizeof(kPmicCh); ++k) {
                if (ch->name[k] != kPmicCh[k]) { eq = false; break; }
            }
            if (eq) { hasPmicSlot = true; break; }
        }
        if (!hasPmicSlot) {
            for (uint32_t c = 0u; c < TB376FC_IPC2_GLINK_MAX_CHANNELS; ++c) {
                Tb376fcIpc2GlinkChannel *ch = &params->glink->channels[c];
                if (!ch->allocated) {
                    static const char kPmicCh[] = TB376FC_AUDIO_GLINK_CH_PMIC;
                    zeroMem(ch, sizeof(*ch));
                    ch->allocated = true;
                    ch->next_local_iid = 1u;
                    copyMem(ch->name, kPmicCh, sizeof(kPmicCh));
                    break;
                }
            }
        }

        const uint32_t gPolls = (params->glink_poll_iters == 0u) ? 500u : params->glink_poll_iters;
        const uint32_t gDelay = (params->glink_poll_delay_us == 0u) ? 2000u : params->glink_poll_delay_us;
        uint8_t scratch[256];
        for (uint32_t step = 0u; step < gPolls; ++step) {
            audioBindPrivateGlinkRxFifo(params->glink);
            Tb376fcIpc2GlinkEvent ev{};
            const int prc = tb376fc_ipc2_glink_poll_rx(params->glink, scratch, sizeof(scratch), &ev);
            if (prc != TB376FC_IPC2_OK && prc != TB376FC_IPC2_ERR_NOT_FOUND) {
                out_res->status = mapIpc2Rc(prc);
                return out_res->status;
            }
            if (prc == TB376FC_IPC2_OK) {
                audioHandleGlinkRxIntentReq(params->glink, &ev);
            }
            for (uint32_t c = 0u; c < TB376FC_IPC2_GLINK_MAX_CHANNELS; ++c) {
                const Tb376fcIpc2GlinkChannel *ch = &params->glink->channels[c];
                if (ch->allocated && ch->lcid == out_res->glink_gpr_lcid &&
                    ch->local_open_acked && ch->remote_open) {
                    out_res->glink_gpr_open = true;
                }
            }
            if (out_res->glink_gpr_open) break;
            if (prc == TB376FC_IPC2_ERR_NOT_FOUND && params->ipc_mmio && params->ipc_mmio->udelay) {
                params->ipc_mmio->udelay(params->ipc_mmio->ctx, gDelay);
            }
        }
        if (!out_res->glink_gpr_open) {
            out_res->status = TB376FC_AUDIO_ERR_TIMEOUT;
            return TB376FC_AUDIO_ERR_TIMEOUT;
        }
        for (uint32_t k = 0u; k < 8u; ++k) {
            uint32_t iid = 0u;
            if (tb376fc_ipc2_glink_post_rx_intent(
                    params->glink, out_res->glink_gpr_lcid, 1024u, &iid) == TB376FC_IPC2_OK) {
                out_res->glink_rx_intents_posted += 1u;
            }
        }
        /* Absorb any immediately queued ADSP CMD_RX_INTENT (<512 20>) or CMD_RX_INTENT_REQ frames */
        for (uint32_t d = 0u; d < 32u; ++d) {
            audioBindPrivateGlinkRxFifo(params->glink);
            Tb376fcIpc2GlinkEvent ev;
            zeroMem(&ev, sizeof(ev));
            const int drc = tb376fc_ipc2_glink_poll_rx(params->glink, scratch, sizeof(scratch), &ev);
            if (drc != TB376FC_IPC2_OK) break;
            audioHandleGlinkRxIntentReq(params->glink, &ev);
        }
        tb376fc_audio_stage = static_cast<uint32_t>(TB376FC_AUDIO_STAGE_A1_GLINK_OPEN);
    }

    // 6. Verify 0 apps_smmu faults on CB11/CB12 (lpass_qtb)
    out_res->smmu_fault_free = true;
    if (params->ipc_mmio && params->ipc_mmio->read32) {
        Tb376fcIpc2SmmuBankInfo b11{}, b12{};
        if (tb376fc_ipc2_smmu_probe_bank_ro(
                params->ipc_mmio, TB376FC_IPC2_SMMU_BANK_LPASS_PRIMARY,
                TB376FC_IPC2_SMMU_SID_LPASS_ION0, &b11) == TB376FC_IPC2_OK &&
            tb376fc_ipc2_smmu_probe_bank_ro(
                params->ipc_mmio, TB376FC_IPC2_SMMU_BANK_LPASS_SECOND,
                TB376FC_IPC2_SMMU_SID_LPASS_ION1, &b12) == TB376FC_IPC2_OK) {
            out_res->smmu_cb11_fsr = b11.cb_fsr;
            out_res->smmu_cb12_fsr = b12.cb_fsr;
            out_res->smmu_fault_free = b11.fsr_fault_clean && b12.fsr_fault_clean && b11.sgfsr_clean;
            if (!out_res->smmu_fault_free) {
                tb376fc_audio_smmu_faults = tb376fc_audio_smmu_faults + 1u;
                out_res->status = TB376FC_AUDIO_ERR_SMMU;
                return TB376FC_AUDIO_ERR_SMMU;
            }
        }
    }

    out_res->status = TB376FC_AUDIO_OK;
    return TB376FC_AUDIO_OK;
}
