/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735 / TUNAP)
 * iPadOS 27.0.1 (24A446, xnu-12377.121.6, arm64e)
 *
 * Shared Qualcomm IPC (RPMh/SMEM/GLINK/IPCC) & 32-bit Stage-1 SMMU Foundation
 * - Generic TrustZone PAS Loader (ELF32/ELF64 split .mdt+.bXX & monolithic .mbn + SMC64 SiP)
 * - SMEM v12 (0x81d00000, 48B $TOC stride + ISII) + IPCC (0x406000) + Bidirectional GLINK FIFO
 * - 32-bit apps_smmu@15000000 Stage-1 4K Dynamic Page Table & IOVA Manager -> High DRAM
 * - Strictly fail-closed OFF by default (boot-args: tb376fc-ipc2=1 / tb376fc-ipc2-probe=1)
 *
 * Dual-mode C11 / C++17 header. Unique symbol prefix: tb376fc_ipc2_* (coexists cleanly with v1).
 */
#ifndef TB376FC_QCOM_IPC_SMMU_V2_H
#define TB376FC_QCOM_IPC_SMMU_V2_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================== */
/* 1. Status Codes, Operating Modes, MMIO Ops & Silicon Memory Iron Laws      */
/* ========================================================================== */

typedef enum Tb376fcIpc2Status {
    TB376FC_IPC2_OK = 0,
    TB376FC_IPC2_ERR_ARG = -1,
    TB376FC_IPC2_ERR_MMIO = -2,
    TB376FC_IPC2_ERR_READONLY = -3,
    TB376FC_IPC2_ERR_FORBIDDEN_PA = -4,
    TB376FC_IPC2_ERR_BOUNDS = -5,
    TB376FC_IPC2_ERR_NOT_FOUND = -6,
    TB376FC_IPC2_ERR_TIMEOUT = -7,
    TB376FC_IPC2_ERR_BUSY = -8,
    TB376FC_IPC2_ERR_UNSUPPORTED = -9,
    TB376FC_IPC2_ERR_FORMAT = -10,
    TB376FC_IPC2_ERR_OVERFLOW = -11,
    TB376FC_IPC2_ERR_NO_SPACE = -12,
    TB376FC_IPC2_ERR_ALREADY_MAPPED = -13,
    TB376FC_IPC2_ERR_SMMU_FAULT = -14,
    TB376FC_IPC2_ERR_SMMU_LOCKED = -15,
    TB376FC_IPC2_ERR_SMMU_PERM = -16,
    TB376FC_IPC2_ERR_SMC = -17,
    TB376FC_IPC2_ERR_SLOT_MISMATCH = -18,
    TB376FC_IPC2_ERR_NOT_READY = -19,
    TB376FC_IPC2_ERR_DISABLED = -20,
    TB376FC_IPC2_ERR_EXISTS = -21
} Tb376fcIpc2Status;

typedef enum Tb376fcIpc2Mode {
    TB376FC_IPC2_MODE_OFF = 0,
    TB376FC_IPC2_MODE_PROBE = 1,
    TB376FC_IPC2_MODE_ACTIVE = 2
} Tb376fcIpc2Mode;

typedef struct Tb376fcIpc2MmioOps {
    void *ctx;
    int (*read32)(void *ctx, uint64_t pa, uint32_t *out_val);
    int (*write32)(void *ctx, uint64_t pa, uint32_t val);
    void (*dsb)(void *ctx);
    void (*udelay)(void *ctx, uint32_t usec);
    void (*cache_clean)(void *ctx, void *va, uint64_t pa, size_t bytes);
    void (*cache_invalidate)(void *ctx, void *va, uint64_t pa, size_t bytes);
} Tb376fcIpc2MmioOps;

/* Hard-Forbidden SM8735 Physical Memory Windows (Silicon Iron Laws) */
#define TB376FC_IPC2_FORBID_DISP_RDUMP_START UINT64_C(0x00000000fc800000)
#define TB376FC_IPC2_FORBID_DISP_RDUMP_END   UINT64_C(0x00000000fd000000)
#define TB376FC_IPC2_FORBID_HIGH_RESV_START  UINT64_C(0x00000009f4110000)
#define TB376FC_IPC2_FORBID_HIGH_RESV_END    UINT64_C(0x0000000a00000000)

/* XNU-Owned High DRAM Window & 36-bit APPS_SMMU OAS Ceiling */
#define TB376FC_IPC2_M6_HIGH_DRAM_START      UINT64_C(0x00000008c0004000)
#define TB376FC_IPC2_M6_HIGH_DRAM_END        UINT64_C(0x00000009c0004000)
#define TB376FC_IPC2_PA_36BIT_LIMIT          UINT64_C(0x0000001000000000)

/* Active Firmware Partition Slot on Lenovo Xiaoxin Pad Pro 13 (TB376FC) */
#define TB376FC_IPC2_ACTIVE_SLOT             "_b"

/* ========================================================================== */
/* 2. Generic TrustZone PAS Loader (ELF32/ELF64 .mdt+.bXX & .mbn + SMC64 SiP) */
/* ========================================================================== */

/* Verified SM8735 PAS IDs */
#define TB376FC_IPC2_PAS_ID_ADSP             UINT32_C(1)
#define TB376FC_IPC2_PAS_ID_MPSS             UINT32_C(4)
#define TB376FC_IPC2_PAS_ID_WPSS             UINT32_C(6)
#define TB376FC_IPC2_PAS_ID_GPU_ZAP          UINT32_C(13)
#define TB376FC_IPC2_PAS_ID_CDSP             UINT32_C(18)
#define TB376FC_IPC2_PAS_ID_ADSP_DTB         UINT32_C(36)

/* Verified SM8735 PAS Carveouts (running.dts) */
#define TB376FC_IPC2_CARVEOUT_ADSP_PA        UINT64_C(0x0000000099e00000)
#define TB376FC_IPC2_CARVEOUT_ADSP_SIZE      UINT64_C(0x0000000003200000) /* 50 MiB */
#define TB376FC_IPC2_CARVEOUT_ADSP_DTB_PA    UINT64_C(0x0000000099d80000)
#define TB376FC_IPC2_CARVEOUT_ADSP_DTB_SIZE  UINT64_C(0x0000000000080000) /* 512 KiB */
#define TB376FC_IPC2_CARVEOUT_WPSS_PA        UINT64_C(0x0000000097000000)
#define TB376FC_IPC2_CARVEOUT_WPSS_SIZE      UINT64_C(0x0000000001900000) /* 25 MiB */
#define TB376FC_IPC2_CARVEOUT_WLAN_MSA_PA    UINT64_C(0x00000000a6400000)
#define TB376FC_IPC2_CARVEOUT_WLAN_MSA_SIZE  UINT64_C(0x0000000000c00000) /* 12 MiB */
#define TB376FC_IPC2_CARVEOUT_GPU_ZAP_PA     UINT64_C(0x0000000094e9a000)
#define TB376FC_IPC2_CARVEOUT_GPU_ZAP_SIZE   UINT64_C(0x0000000000002000) /* 8 KiB */

/* ARM SMCCC SMC64 SiP Owner (0x02) Function IDs (Fast 0xC2000000 & Yielding 0x42000000) */
#define TB376FC_IPC2_SCM_SIP_FAST_BASE       UINT32_C(0xc2000000)
#define TB376FC_IPC2_SCM_SIP_YIELD_BASE      UINT32_C(0x42000000)
#define TB376FC_IPC2_SCM_SVC_PIL             UINT32_C(0x02)
#define TB376FC_IPC2_SCM_SVC_INFO            UINT32_C(0x06)
#define TB376FC_IPC2_SCM_SVC_WAITQ           UINT32_C(0x24)

#define TB376FC_IPC2_SCM_CMD_PAS_INIT_IMAGE     UINT32_C(0x01)
#define TB376FC_IPC2_SCM_CMD_PAS_MEM_SETUP      UINT32_C(0x02)
#define TB376FC_IPC2_SCM_CMD_PAS_AUTH_AND_RESET UINT32_C(0x05)
#define TB376FC_IPC2_SCM_CMD_PAS_SHUTDOWN       UINT32_C(0x06)
#define TB376FC_IPC2_SCM_CMD_PAS_IS_SUPPORTED   UINT32_C(0x07)
#define TB376FC_IPC2_SCM_CMD_IS_CALL_AVAIL      UINT32_C(0x01)
#define TB376FC_IPC2_SCM_CMD_WQ_ACK             UINT32_C(0x01)
#define TB376FC_IPC2_SCM_CMD_WQ_RESUME          UINT32_C(0x02)

#define TB376FC_IPC2_SCM_MAKE_FID(fast, svc, cmd) \
    (((fast) ? TB376FC_IPC2_SCM_SIP_FAST_BASE : TB376FC_IPC2_SCM_SIP_YIELD_BASE) | \
     (((uint32_t)(svc) & 0xffu) << 8) | ((uint32_t)(cmd) & 0xffu))

#define TB376FC_IPC2_SCM_FID_PAS_INIT_IMAGE     UINT32_C(0xc2000201)
#define TB376FC_IPC2_SCM_FID_PAS_MEM_SETUP      UINT32_C(0xc2000202)
#define TB376FC_IPC2_SCM_FID_PAS_AUTH_AND_RESET UINT32_C(0xc2000205)
#define TB376FC_IPC2_SCM_FID_PAS_SHUTDOWN       UINT32_C(0xc2000206)
#define TB376FC_IPC2_SCM_FID_PAS_IS_SUPPORTED   UINT32_C(0xc2000207)
#define TB376FC_IPC2_SCM_FID_IS_CALL_AVAIL      UINT32_C(0xc2000601)
#define TB376FC_IPC2_SCM_FID_WQ_ACK             UINT32_C(0x42002401)
#define TB376FC_IPC2_SCM_FID_WQ_RESUME          UINT32_C(0x42002402)

/* Qualcomm SCM arginfo encoding: [3:0] = nargs, [5:4] = t0, [7:6] = t1, [9:8] = t2 */
#define TB376FC_IPC2_SCM_ARG_VAL             UINT32_C(0)
#define TB376FC_IPC2_SCM_ARG_RO              UINT32_C(1)
#define TB376FC_IPC2_SCM_ARG_RW              UINT32_C(2)
#define TB376FC_IPC2_SCM_ARG_BUFVAL          UINT32_C(3)

#define TB376FC_IPC2_SCM_ARGINFO_1(t0) \
    (UINT32_C(1) | (((uint32_t)(t0) & 3u) << 4))
#define TB376FC_IPC2_SCM_ARGINFO_2(t0, t1) \
    (UINT32_C(2) | (((uint32_t)(t0) & 3u) << 4) | (((uint32_t)(t1) & 3u) << 6))
#define TB376FC_IPC2_SCM_ARGINFO_3(t0, t1, t2) \
    (UINT32_C(3) | (((uint32_t)(t0) & 3u) << 4) | (((uint32_t)(t1) & 3u) << 6) | (((uint32_t)(t2) & 3u) << 8))

/* Qualcomm TZ SMC return codes for session / sleep / busy retry */
#define TB376FC_IPC2_SCM_RET_OK              INT64_C(0)
#define TB376FC_IPC2_SCM_RET_INTERRUPTED     INT64_C(1)
#define TB376FC_IPC2_SCM_RET_WAITQ_SLEEP     INT64_C(2)
#define TB376FC_IPC2_SCM_RET_WAITQ_ACK       INT64_C(3)
#define TB376FC_IPC2_SCM_RET_EBUSY           INT64_C(-6)
#define TB376FC_IPC2_SCM_RET_V2_EBUSY        INT64_C(-12)
#define TB376FC_IPC2_SCM_MAX_RETRIES         UINT32_C(64)

typedef struct Tb376fcIpc2SmcReq {
    uint64_t fid;
    uint64_t arginfo;
    uint64_t args[4];
    uint64_t session_id;
} Tb376fcIpc2SmcReq;

typedef struct Tb376fcIpc2SmcResp {
    int64_t status;      /* x0 */
    uint64_t ret[3];     /* x1, x2, x3 */
    uint64_t session_id; /* x6 */
} Tb376fcIpc2SmcResp;

typedef struct Tb376fcIpc2SmcOps {
    void *ctx;
    int (*call)(void *ctx, const Tb376fcIpc2SmcReq *req, Tb376fcIpc2SmcResp *resp);
    void (*udelay)(void *ctx, uint32_t usec);
    bool allow_mutating;
    bool use_yielding_fid;
} Tb376fcIpc2SmcOps;

/* ELF32/ELF64 .mdt + .bXX and monolithic .mbn structures */
#define TB376FC_IPC2_PAS_MAX_PHDRS           UINT32_C(64)
#define TB376FC_IPC2_ELF_PT_NULL             UINT32_C(0)
#define TB376FC_IPC2_ELF_PT_LOAD             UINT32_C(1)
#define TB376FC_IPC2_QCOM_MDT_TYPE_MASK      (UINT32_C(7) << 24)
#define TB376FC_IPC2_QCOM_MDT_TYPE_HASH      (UINT32_C(2) << 24)
#define TB376FC_IPC2_QCOM_MDT_TYPE_META      (UINT32_C(7) << 24)
#define TB376FC_IPC2_QCOM_MDT_RELOCATABLE    (UINT32_C(1) << 27)

typedef enum Tb376fcIpc2FwLayout {
    TB376FC_IPC2_FW_LAYOUT_UNKNOWN = 0,
    TB376FC_IPC2_FW_LAYOUT_SPLIT_MDT = 1,
    TB376FC_IPC2_FW_LAYOUT_MONOLITHIC_MBN = 2
} Tb376fcIpc2FwLayout;

typedef struct Tb376fcIpc2PasSegment {
    uint32_t index;
    uint32_t p_type;
    uint32_t p_flags;
    uint64_t p_offset;
    uint64_t p_vaddr;
    uint64_t p_paddr;
    uint64_t p_filesz;
    uint64_t p_memsz;
    uint64_t p_align;
    bool loadable;
    bool is_hash;
    bool is_relocatable;
} Tb376fcIpc2PasSegment;

typedef struct Tb376fcIpc2PasImage {
    uint8_t elf_class;            /* 1 = ELF32, 2 = ELF64 */
    uint16_t e_type;
    uint16_t e_machine;
    uint64_t e_entry;
    uint32_t phdr_count;
    uint32_t loadable_count;
    int32_t hash_seg_index;
    Tb376fcIpc2FwLayout layout;
    uint64_t ehdr_bytes;          /* ELF header + phdr table size */
    uint64_t hash_offset_in_buf;  /* Offset of hash segment inside input buffer (if present) */
    uint64_t hash_bytes;
    uint64_t metadata_bytes;      /* ehdr_bytes + hash_bytes required by TZ pas_init_image */
    uint64_t min_paddr;
    uint64_t max_paddr;
    uint64_t max_paddr_aligned;   /* 4 KiB page-aligned end (matches mdt_loader.ko) */
    uint64_t mem_span;            /* max_paddr - min_paddr */
    uint64_t mem_span_aligned;    /* max_paddr_aligned - min_paddr */
    uint64_t max_align;
    bool relocatable;
    bool has_embedded_hash;
    Tb376fcIpc2PasSegment segments[TB376FC_IPC2_PAS_MAX_PHDRS];
} Tb376fcIpc2PasImage;

typedef struct Tb376fcIpc2PasPreset {
    uint32_t pas_id;
    uint32_t dtb_pas_id;
    const char *name;
    uint64_t default_carveout_pa;
    uint64_t default_carveout_size;
    bool requires_slot_b;
} Tb376fcIpc2PasPreset;

typedef int (*Tb376fcIpc2ReadSegFn)(
    void *ctx,
    uint32_t seg_index,
    void *dst_buf,
    size_t expected_bytes,
    size_t *out_bytes_read);

typedef struct Tb376fcIpc2PasBootParams {
    uint32_t pas_id;
    const char *slot_tag;         /* Required "_b" for split .mdt; NULL or "_b" for monolithic .mbn */
    const void *fw_buf;           /* .mdt or monolithic .mbn buffer */
    size_t fw_bytes;
    Tb376fcIpc2ReadSegFn read_seg;/* Required for split .mdt; NULL for monolithic .mbn */
    void *read_seg_ctx;
    void *meta_scratch_va;        /* Contiguous scratch buffer for TZ pas_init_image metadata */
    uint64_t meta_scratch_pa;
    size_t meta_scratch_cap;
    void *carveout_va;            /* Mapped CPU VA of target PAS carveout */
    uint64_t carveout_pa;         /* Physical base of target PAS carveout */
    uint64_t carveout_size;
    const Tb376fcIpc2MmioOps *mmio_ops; /* Optional: used for cache_clean + dsb */
    const Tb376fcIpc2SmcOps *smc_ops;
} Tb376fcIpc2PasBootParams;

typedef struct Tb376fcIpc2PasBootResult {
    int status;
    uint32_t pas_id;
    Tb376fcIpc2FwLayout layout;
    uint64_t reloc_base_pa;
    uint64_t mem_setup_size;
    size_t metadata_bytes;
    uint32_t loaded_segments;
    bool init_image_ok;
    bool mem_setup_ok;
    bool segments_loaded_ok;
    bool auth_reset_ok;
} Tb376fcIpc2PasBootResult;

/* ========================================================================== */
/* 3. SMEM v12 (0x81d00000) + IPCC (0x406000) + Bidirectional GLINK Transport */
/* ========================================================================== */

#define TB376FC_IPC2_SMEM_BASE               UINT64_C(0x0000000081d00000)
#define TB376FC_IPC2_SMEM_SIZE               UINT64_C(0x0000000000200000) /* 2 MiB */
#define TB376FC_IPC2_TCSR_MUTEX_BASE         UINT64_C(0x0000000001f40000)
#define TB376FC_IPC2_TCSR_MUTEX_SIZE         UINT64_C(0x0000000000020000)
#define TB376FC_IPC2_TCSR_MUTEX_STRIDE       UINT64_C(0x0000000000001000)
#define TB376FC_IPC2_TCSR_MUTEX_SMEM_IDX     UINT32_C(3)
#define TB376FC_IPC2_TCSR_MUTEX_APPS_PID     UINT32_C(1)

/* Verified SM8735 smem.ko v12 layout constants ($TOC 48-byte entry stride + ISII trailer!) */
#define TB376FC_IPC2_SMEM_PTABLE_MAGIC       UINT32_C(0x434f5424) /* "$TOC" LE */
#define TB376FC_IPC2_SMEM_PART_MAGIC         UINT32_C(0x54525024) /* "$PRT" LE */
#define TB376FC_IPC2_SMEM_INFO_MAGIC         UINT32_C(0x49495349) /* "ISII" LE */
#define TB376FC_IPC2_SMEM_ITEM_CANARY        UINT16_C(0xa5a5)
#define TB376FC_IPC2_SMEM_PTABLE_HDR_BYTES   UINT32_C(32)
#define TB376FC_IPC2_SMEM_PTABLE_ENT_STRIDE  UINT32_C(48)         /* 0x30 verified in smem.ko! */
#define TB376FC_IPC2_SMEM_PTABLE_MAX_ENTS    UINT32_C(64)
#define TB376FC_IPC2_SMEM_LEGACY_ITEMS       UINT32_C(512)
#define TB376FC_IPC2_SMEM_SBL_VER_12         UINT32_C(12)

/* SMEM Host Processor IDs */
#define TB376FC_IPC2_SMEM_HOST_APPS          UINT16_C(0)
#define TB376FC_IPC2_SMEM_HOST_MPSS          UINT16_C(1)
#define TB376FC_IPC2_SMEM_HOST_ADSP          UINT16_C(2)
#define TB376FC_IPC2_SMEM_HOST_LPASS         UINT16_C(2)
#define TB376FC_IPC2_SMEM_HOST_SLPI          UINT16_C(3)
#define TB376FC_IPC2_SMEM_HOST_CDSP          UINT16_C(5)
#define TB376FC_IPC2_SMEM_HOST_WPSS          UINT16_C(13)
#define TB376FC_IPC2_SMEM_HOST_TME           UINT16_C(14)
#define TB376FC_IPC2_SMEM_HOST_GLOBAL        UINT16_C(0xfffe)

/* Verified SM8735 SMEM Item IDs */
#define TB376FC_IPC2_SMEM_ITEM_ADSP_CRASH    UINT16_C(423) /* 0x1a7 */
#define TB376FC_IPC2_SMEM_ITEM_SMP2P_ADSP_IN UINT16_C(429) /* 0x1ad */
#define TB376FC_IPC2_SMEM_ITEM_SMP2P_ADSP_OUT UINT16_C(443)/* 0x1bb */
#define TB376FC_IPC2_SMEM_ITEM_GLINK_DESC    UINT16_C(478) /* 0x1de (32 bytes!) */
#define TB376FC_IPC2_SMEM_ITEM_GLINK_FIFO_0  UINT16_C(479) /* 0x1df (APPS TX, 16 KiB default) */
#define TB376FC_IPC2_SMEM_ITEM_GLINK_FIFO_1  UINT16_C(480) /* 0x1e0 (APPS RX) */
#define TB376FC_IPC2_SMEM_ITEM_SMP2P_WPSS_IN UINT16_C(616) /* 0x268 */
#define TB376FC_IPC2_SMEM_ITEM_SMP2P_WPSS_OUT UINT16_C(617)/* 0x269 */
#define TB376FC_IPC2_SMEM_ITEM_WPSS_CRASH    UINT16_C(626) /* 0x272 */

typedef struct Tb376fcIpc2SmemPart {
    uint32_t offset;
    uint32_t size;
    uint32_t flags;
    uint16_t host0;
    uint16_t host1;
    uint32_t cacheline;
    uint32_t offset_free_uncached;
    uint32_t offset_free_cached;
    bool valid;
} Tb376fcIpc2SmemPart;

typedef struct Tb376fcIpc2SmemInfo {
    int status;
    uint32_t initialized;
    uint32_t sbl_version;
    uint32_t heap_free_offset;
    uint32_t heap_available;
    uint32_t ptable_version;
    uint32_t ptable_entries;
    uint32_t max_item_count; /* Dynamic from ISII smem_info (+0x10), fallback 512 */
    bool ptable_magic_ok;
    bool has_isii_info;
    bool has_global_part;
    bool has_adsp_part;
    bool has_wpss_part;
    bool has_mpss_part;
    bool has_cdsp_part;
    Tb376fcIpc2SmemPart global_part;
    Tb376fcIpc2SmemPart adsp_part;
    Tb376fcIpc2SmemPart wpss_part;
} Tb376fcIpc2SmemInfo;

typedef struct Tb376fcIpc2SmemSlice {
    void *virt;
    uint32_t offset_in_smem;
    uint32_t size;
    bool cached;
    bool from_private_part;
    bool already_existed;
} Tb376fcIpc2SmemSlice;

/* IPCC MPROC @ 0x00406000 (live silicon version 0x00020a03, GIC SPI 229 / INTID 261) */
#define TB376FC_IPC2_IPCC_BASE               UINT64_C(0x0000000000406000)
#define TB376FC_IPC2_IPCC_SIZE               UINT64_C(0x0000000000001000)
#define TB376FC_IPC2_IPCC_GIC_SPI            UINT32_C(229)
#define TB376FC_IPC2_IPCC_GIC_INTID          UINT32_C(261)

#define TB376FC_IPC2_IPCC_REG_VERSION        UINT32_C(0x000)
#define TB376FC_IPC2_IPCC_REG_CONFIG         UINT32_C(0x004)
#define TB376FC_IPC2_IPCC_REG_GLOBAL_CTRL    UINT32_C(0x008) /* bit 0 = CLEAR_ON_RD */
#define TB376FC_IPC2_IPCC_REG_SEND_ID        UINT32_C(0x00c)
#define TB376FC_IPC2_IPCC_REG_RECV_ID        UINT32_C(0x010)
#define TB376FC_IPC2_IPCC_REG_RECV_SIG_EN    UINT32_C(0x014)
#define TB376FC_IPC2_IPCC_REG_RECV_SIG_DIS   UINT32_C(0x018)
#define TB376FC_IPC2_IPCC_REG_RECV_SIG_CLR   UINT32_C(0x01c)
#define TB376FC_IPC2_IPCC_REG_CLIENT_CLEAR   UINT32_C(0x038)
#define TB376FC_IPC2_IPCC_RECV_NONE          UINT32_C(0xffffffff)
#define TB376FC_IPC2_IPCC_CTRL_CLEAR_ON_RD   (UINT32_C(1) << 0)

/* SM8735 Verified IPCC Client & Signal IDs (running.dts + proc-interrupts.txt) */
#define TB376FC_IPC2_IPCC_CLIENT_AOP         UINT16_C(0x00)
#define TB376FC_IPC2_IPCC_CLIENT_MPSS        UINT16_C(0x02)
#define TB376FC_IPC2_IPCC_CLIENT_LPASS       UINT16_C(0x03)
#define TB376FC_IPC2_IPCC_CLIENT_ADSP        UINT16_C(0x03)
#define TB376FC_IPC2_IPCC_CLIENT_CDSP        UINT16_C(0x06)
#define TB376FC_IPC2_IPCC_CLIENT_APSS        UINT16_C(0x08)
#define TB376FC_IPC2_IPCC_CLIENT_TME         UINT16_C(0x17)
#define TB376FC_IPC2_IPCC_CLIENT_WPSS        UINT16_C(0x18)
#define TB376FC_IPC2_IPCC_CLIENT_SOCCP       UINT16_C(0x2e)

#define TB376FC_IPC2_IPCC_SIG_GLINK          UINT16_C(0x00)
#define TB376FC_IPC2_IPCC_SIG_SMP2P          UINT16_C(0x02)
#define TB376FC_IPC2_IPCC_SIG_PING           UINT16_C(0x03)

#define TB376FC_IPC2_IPCC_MAX_ROUTES         UINT32_C(16)

typedef void (*Tb376fcIpc2IpccRxFn)(void *user_ctx, uint16_t client_id, uint16_t signal_id);

typedef struct Tb376fcIpc2IpccRoute {
    uint32_t seq;
    bool active;
    uint16_t client_id;
    uint16_t signal_id;
    Tb376fcIpc2IpccRxFn handler;
    void *user_ctx;
    uint32_t hit_count;
} Tb376fcIpc2IpccRoute;

typedef struct Tb376fcIpc2IpccDispatcher {
    Tb376fcIpc2IpccRoute routes[TB376FC_IPC2_IPCC_MAX_ROUTES];
    uint32_t reg_lock;
    uint32_t handled_irqs;
    uint32_t unhandled_irqs;
    uint16_t last_client_id;
    uint16_t last_signal_id;
} Tb376fcIpc2IpccDispatcher;

typedef struct Tb376fcIpc2IpccProbe {
    int status;
    uint32_t version;
    uint32_t config;
    uint32_t global_ctrl;
    uint32_t pending_recv_id;
    bool present;
} Tb376fcIpc2IpccProbe;

/* GLINK SMEM Native Transport (32B Item 478 descriptor + 8B-aligned wrap-around FIFOs) */
#define TB376FC_IPC2_GLINK_SMEM_DESC_BYTES   UINT32_C(32)    /* Verified in qcom_glink_smem.ko! */
#define TB376FC_IPC2_GLINK_DEFAULT_FIFO_SIZE UINT32_C(16384) /* 0x4000 verified in qcom_glink_smem.ko! */
#define TB376FC_IPC2_GLINK_PROTO_VER         UINT16_C(1)
#define TB376FC_IPC2_GLINK_FEAT_INTENTLESS   (UINT32_C(1) << 0)
#define TB376FC_IPC2_GLINK_FEAT_MIGRATION    (UINT32_C(1) << 1)
#define TB376FC_IPC2_GLINK_ALIGN             UINT32_C(8)
#define TB376FC_IPC2_GLINK_HDR_BYTES         UINT32_C(8)

#define TB376FC_IPC2_GLINK_CMD_VERSION           UINT16_C(0)
#define TB376FC_IPC2_GLINK_CMD_VERSION_ACK       UINT16_C(1)
#define TB376FC_IPC2_GLINK_CMD_OPEN              UINT16_C(2)
#define TB376FC_IPC2_GLINK_CMD_CLOSE             UINT16_C(3)
#define TB376FC_IPC2_GLINK_CMD_OPEN_ACK          UINT16_C(4)
#define TB376FC_IPC2_GLINK_CMD_RX_INTENT         UINT16_C(5)
#define TB376FC_IPC2_GLINK_CMD_RX_DONE           UINT16_C(6)
#define TB376FC_IPC2_GLINK_CMD_RX_INTENT_REQ     UINT16_C(7)
#define TB376FC_IPC2_GLINK_CMD_RX_INTENT_REQ_ACK UINT16_C(8)
#define TB376FC_IPC2_GLINK_CMD_TX_DATA           UINT16_C(9)
#define TB376FC_IPC2_GLINK_CMD_CLOSE_ACK         UINT16_C(11)
#define TB376FC_IPC2_GLINK_CMD_TX_DATA_CONT      UINT16_C(12)
#define TB376FC_IPC2_GLINK_CMD_READ_NOTIF        UINT16_C(13)
#define TB376FC_IPC2_GLINK_CMD_RX_DONE_W_REUSE   UINT16_C(14)
#define TB376FC_IPC2_GLINK_CMD_SIGNALS           UINT16_C(15)

#define TB376FC_IPC2_GLINK_MAX_CHANNELS      UINT32_C(16)
#define TB376FC_IPC2_GLINK_MAX_NAME          UINT32_C(32)
#define TB376FC_IPC2_GLINK_MAX_INTENTS       UINT32_C(16)
#define TB376FC_IPC2_GLINK_REASM_CAP         UINT32_C(4096)

#define TB376FC_IPC2_GLINK_CH_ADSP_GPR       "adsp_apps"
#define TB376FC_IPC2_GLINK_CH_PMIC_ADSP      "PMIC_RTR_ADSP_APPS"
#define TB376FC_IPC2_GLINK_CH_IPCRTR         "IPCRTR"

typedef struct Tb376fcIpc2GlinkDesc {
    volatile uint32_t tx_tail;
    volatile uint32_t tx_head;
    volatile uint32_t rx_tail;
    volatile uint32_t rx_head;
    volatile uint32_t reserved[4];
} Tb376fcIpc2GlinkDesc;

typedef struct Tb376fcIpc2GlinkFifo {
    uint8_t *buf;
    uint32_t size;
    volatile uint32_t *tail;
    volatile uint32_t *head;
} Tb376fcIpc2GlinkFifo;

typedef struct Tb376fcIpc2GlinkIntent {
    uint32_t iid;
    uint32_t size;
    bool in_use;
} Tb376fcIpc2GlinkIntent;

typedef struct Tb376fcIpc2GlinkChannel {
    bool allocated;
    bool local_open;
    bool local_open_acked;
    bool remote_open;
    bool remote_open_acked;
    uint16_t lcid;
    uint16_t rcid;
    char name[TB376FC_IPC2_GLINK_MAX_NAME];
    Tb376fcIpc2GlinkIntent remote_intents[TB376FC_IPC2_GLINK_MAX_INTENTS];
    Tb376fcIpc2GlinkIntent local_intents[TB376FC_IPC2_GLINK_MAX_INTENTS];
    uint32_t next_local_iid;
    /* Stateful multi-fragment RX reassembly */
    bool reasm_active;
    uint32_t reasm_iid;
    uint32_t reasm_len;
    uint32_t reasm_expected_left;
    uint8_t reasm_buf[TB376FC_IPC2_GLINK_REASM_CAP];
} Tb376fcIpc2GlinkChannel;

typedef struct Tb376fcIpc2GlinkEvent {
    uint16_t cmd;
    uint16_t cid;
    uint32_t param2;
    uint32_t chunk_size;
    uint32_t left_size;
    uint32_t message_size;
    uint32_t payload_copied;
    bool message_complete;
    char channel_name[TB376FC_IPC2_GLINK_MAX_NAME];
} Tb376fcIpc2GlinkEvent;

typedef struct Tb376fcIpc2GlinkTransport {
    Tb376fcIpc2GlinkFifo tx_fifo;
    Tb376fcIpc2GlinkFifo rx_fifo;
    void *smem_virt;
    size_t smem_bytes;
    Tb376fcIpc2GlinkDesc *smem_desc;
    const Tb376fcIpc2MmioOps *ipcc_ops;
    uint16_t remote_host;
    uint16_t ipcc_client;
    uint16_t ipcc_signal;
    uint32_t local_features;
    uint32_t negotiated_features;
    bool version_sent;
    bool version_acked;
    bool auto_handshake;
    uint16_t next_lcid;
    uint32_t tx_packets;
    uint32_t rx_packets;
    uint32_t doorbell_kicks;
    Tb376fcIpc2GlinkChannel channels[TB376FC_IPC2_GLINK_MAX_CHANNELS];
} Tb376fcIpc2GlinkTransport;

/* ========================================================================== */
/* 4. 32-bit apps_smmu@15000000 Stage-1 4K Dynamic Page Table & IOVA Manager  */
/* ========================================================================== */

#define TB376FC_IPC2_SMMU_APPS_BASE          UINT64_C(0x0000000015000000)
#define TB376FC_IPC2_SMMU_APPS_SIZE          UINT64_C(0x0000000000100000)
#define TB376FC_IPC2_SMMU_MAX_CB             UINT32_C(83)
#define TB376FC_IPC2_SMMU_MAX_POOL_PAGES     UINT32_C(512)
#define TB376FC_IPC2_SMMU_MAX_SIDS_PER_DOM   UINT32_C(4)

/* Locked Display/GPU Context Banks & SMR Slots (NEVER mutate!) */
#define TB376FC_IPC2_SMMU_BANK_LOCKED_UFS    UINT32_C(0)
#define TB376FC_IPC2_SMMU_BANK_LOCKED_DPU    UINT32_C(2)
#define TB376FC_IPC2_SMMU_BANK_LOCKED_USB    UINT32_C(3)
#define TB376FC_IPC2_SMMU_BANK_LOCKED_TOUCH  UINT32_C(82)

/* Reserved 32-bit Stage-1 Context Banks & Verified Stream IDs */
#define TB376FC_IPC2_SMMU_BANK_PCIE_QTB      UINT32_C(10) /* WCN7750 ICNSS2 */
#define TB376FC_IPC2_SMMU_BANK_LPASS_PRIMARY UINT32_C(11) /* ADSP Audio DMA 0 */
#define TB376FC_IPC2_SMMU_BANK_LPASS_SECOND  UINT32_C(12) /* ADSP Audio DMA 1 */

#define TB376FC_IPC2_SMMU_SID_PCIE_WCN7750   UINT32_C(0x1400)
#define TB376FC_IPC2_SMMU_MASK_PCIE_WCN7750  UINT32_C(0x0001)
#define TB376FC_IPC2_SMMU_SID_WCN_DIRECT     UINT32_C(0x100f)
#define TB376FC_IPC2_SMMU_MASK_WCN_DIRECT    UINT32_C(0x0000)

#define TB376FC_IPC2_SMMU_SID_LPASS_ION0     UINT32_C(0x1001)
#define TB376FC_IPC2_SMMU_MASK_LPASS_ION0    UINT32_C(0x0080)
#define TB376FC_IPC2_SMMU_SID_LPASS_ION1     UINT32_C(0x1041)
#define TB376FC_IPC2_SMMU_MASK_LPASS_ION1    UINT32_C(0x0020)

/* Default 32-bit IOVA Windows (< 4 GiB -> High DRAM [0x8c0004000, 0x9c0004000)) */
#define TB376FC_IPC2_SMMU_WCN_IOVA_START     UINT64_C(0x00000000b0000000)
#define TB376FC_IPC2_SMMU_WCN_IOVA_END       UINT64_C(0x00000000c0010000)
#define TB376FC_IPC2_SMMU_LPASS_IOVA_START   UINT64_C(0x0000000080000000)
#define TB376FC_IPC2_SMMU_LPASS_IOVA_END     UINT64_C(0x00000000f0000000)
#define TB376FC_IPC2_SMMU_IOVA_32BIT_LIMIT   UINT64_C(0x0000000100000000)

#define TB376FC_IPC2_SMMU_PAGE_SIZE          UINT64_C(0x0000000000001000)
#define TB376FC_IPC2_SMMU_PAGE_MASK          UINT64_C(0x0000000000000fff)
#define TB376FC_IPC2_SMMU_BLOCK_2M_SIZE      UINT64_C(0x0000000000200000)
#define TB376FC_IPC2_SMMU_BLOCK_2M_MASK      UINT64_C(0x00000000001fffff)

/* ARM SMMUv2 / QSMMU-500 Register Offsets & Iron Laws */
#define TB376FC_IPC2_SMMU_GR0_SCR0           UINT32_C(0x000)
#define TB376FC_IPC2_SMMU_GR0_IDR0           UINT32_C(0x020)
#define TB376FC_IPC2_SMMU_GR0_IDR1           UINT32_C(0x024)
#define TB376FC_IPC2_SMMU_GR0_IDR2           UINT32_C(0x028)
#define TB376FC_IPC2_SMMU_GR0_SGFSR          UINT32_C(0x048)
#define TB376FC_IPC2_SMMU_GR0_SMR_BASE       UINT32_C(0x800)
#define TB376FC_IPC2_SMMU_GR0_S2CR_BASE      UINT32_C(0xc00)
#define TB376FC_IPC2_SMMU_GR1_CBAR_OFF       UINT32_C(0x000)
#define TB376FC_IPC2_SMMU_GR1_CBA2R_OFF      UINT32_C(0x800)

#define TB376FC_IPC2_SMMU_CB_SCTLR           UINT32_C(0x000)
#define TB376FC_IPC2_SMMU_CB_TCR2            UINT32_C(0x010)
#define TB376FC_IPC2_SMMU_CB_TTBR0_LO        UINT32_C(0x020)
#define TB376FC_IPC2_SMMU_CB_TTBR0_HI        UINT32_C(0x024)
#define TB376FC_IPC2_SMMU_CB_TCR             UINT32_C(0x030)
#define TB376FC_IPC2_SMMU_CB_MAIR0           UINT32_C(0x038)
#define TB376FC_IPC2_SMMU_CB_MAIR1           UINT32_C(0x03c)
#define TB376FC_IPC2_SMMU_CB_FSR             UINT32_C(0x058)
#define TB376FC_IPC2_SMMU_CB_FAR_LO          UINT32_C(0x060)
#define TB376FC_IPC2_SMMU_CB_FAR_HI          UINT32_C(0x064)
#define TB376FC_IPC2_SMMU_CB_FSYNR0          UINT32_C(0x068)
#define TB376FC_IPC2_SMMU_CB_S1_TLBIVA       UINT32_C(0x600)
#define TB376FC_IPC2_SMMU_CB_S1_TLBIALL      UINT32_C(0x618)
#define TB376FC_IPC2_SMMU_CB_TLBSYNC         UINT32_C(0x7f0)
#define TB376FC_IPC2_SMMU_CB_TLBSTATUS       UINT32_C(0x7f4)

/* Universal SM8735 QSMMU-500 CB_FSR Mask (ignores persistent bit 10 0x400 FSR_FORMAT) */
#define TB376FC_IPC2_SMMU_CB_FSR_FAULT_MASK  UINT32_C(0xC00001FE)
#define TB376FC_IPC2_SMMU_CBAR_NORMAL_ATTR   UINT32_C(0x0001f000)
#define TB376FC_IPC2_SMMU_CBA2R_VA64         UINT32_C(0x00000001)
#define TB376FC_IPC2_SMMU_CB_TCR_32B_4K      UINT32_C(0x00803520)
#define TB376FC_IPC2_SMMU_CB_TCR2_SEP_NONE   (UINT32_C(7) << 15)
#define TB376FC_IPC2_SMMU_CB_MAIR0_DEFAULT   UINT32_C(0x000044ff)

/* Stage-1 LPAE Leaf Permission & Attribute Bits (AP[2:1] MUST be 0b01 RW or 0b11 RO!) */
#define TB376FC_IPC2_LPAE_AP_SHIFT           UINT32_C(6)
#define TB376FC_IPC2_LPAE_AP_MASK            (UINT64_C(0x3) << 6)
#define TB376FC_IPC2_LPAE_AP_RW              UINT64_C(0x1) /* 0b01: EL1+EL0 RW */
#define TB376FC_IPC2_LPAE_AP_RO              UINT64_C(0x3) /* 0b11: EL1+EL0 RO */
#define TB376FC_IPC2_LPAE_AF                 (UINT64_C(1) << 10)
#define TB376FC_IPC2_LPAE_XN_BOTH            (UINT64_C(3) << 53)
#define TB376FC_IPC2_LPAE_ADDR_4K_MASK       UINT64_C(0x0000fffffffff000)
#define TB376FC_IPC2_LPAE_ADDR_2M_MASK       UINT64_C(0x0000ffffffe00000)

typedef enum Tb376fcIpc2SmmuPerm {
    TB376FC_IPC2_SMMU_PERM_NONE = 0,
    TB376FC_IPC2_SMMU_PERM_RW = 1, /* AP[2:1] = 0b01 */
    TB376FC_IPC2_SMMU_PERM_RO = 3  /* AP[2:1] = 0b11 */
} Tb376fcIpc2SmmuPerm;

typedef enum Tb376fcIpc2SmmuMemAttr {
    TB376FC_IPC2_SMMU_ATTR_WB = 0,     /* Attr0 0xFF Normal WB-RWA Inner Shareable */
    TB376FC_IPC2_SMMU_ATTR_NC = 1,     /* Attr1 0x44 Normal Non-Cacheable */
    TB376FC_IPC2_SMMU_ATTR_DEVICE = 2  /* Attr2 0x00 Device-nGnRnE */
} Tb376fcIpc2SmmuMemAttr;

typedef struct Tb376fcIpc2SidSpec {
    uint32_t sid;
    uint32_t mask;
    int32_t smr_slot; /* -1 = skip SMR write or auto-match */
} Tb376fcIpc2SidSpec;

typedef struct Tb376fcIpc2SmmuDomain {
    uint32_t bank;
    uint32_t sid_count;
    Tb376fcIpc2SidSpec sids[TB376FC_IPC2_SMMU_MAX_SIDS_PER_DOM];
    uint64_t iova_start;
    uint64_t iova_end;
    uint64_t alloc_cursor; /* Dynamic 4K IOVA search hint */
    void *pool_virt;
    uint64_t pool_phys;
    size_t pool_bytes;
    uint32_t total_pages;
    uint32_t active_table_pages;
    uint64_t page_alloc_bitmap[TB376FC_IPC2_SMMU_MAX_POOL_PAGES / 64];
    uint64_t quarantine_bitmap[TB376FC_IPC2_SMMU_MAX_POOL_PAGES / 64];
    uint32_t quarantined_pages;
    uint32_t mapped_4k_pages;
    uint32_t mapped_2m_blocks;
    uint32_t tlb_sync_count;
    uint32_t global_pages_cached;
    uint64_t hw_page_size_cached;
    bool hw_programmed;
    bool pt_cache_dirty;
    bool initialized;
} Tb376fcIpc2SmmuDomain;

typedef struct Tb376fcIpc2SmmuWalkResult {
    int status;
    uint64_t iova;
    uint64_t resolved_pa;
    uint64_t l1_pte;
    uint64_t l2_pte;
    uint64_t l3_pte;
    Tb376fcIpc2SmmuPerm perm;
    Tb376fcIpc2SmmuMemAttr attr;
    bool is_block_2m;
    bool pte_nonzero_valid;
    bool in_m6_high_dram;
} Tb376fcIpc2SmmuWalkResult;

typedef struct Tb376fcIpc2SmmuBankInfo {
    int status;
    uint32_t bank;
    uint32_t query_sid;
    uint32_t scr0;
    uint32_t idr0;
    uint32_t idr1;
    uint32_t idr2;
    uint32_t sgfsr;
    uint32_t num_cb;
    uint32_t num_smrg;
    uint32_t global_pages;
    uint64_t page_size;
    uint32_t ias_bits;
    uint32_t oas_bits;
    uint32_t use_exids;
    int32_t matched_smr_slot;
    uint32_t matched_smr;
    uint32_t matched_s2cr;
    uint32_t cbar;
    uint32_t cba2r;
    uint32_t sctlr;
    uint32_t tcr;
    uint32_t tcr2;
    uint32_t ttbr0_lo;
    uint32_t ttbr0_hi;
    uint32_t mair0;
    uint32_t cb_fsr;
    uint64_t cb_far;
    uint32_t cb_fsynr0;
    bool bounds_ok;
    bool stage1_enabled;
    bool cbar_normal_ok;
    bool sgfsr_clean;
    bool fsr_fault_clean;
} Tb376fcIpc2SmmuBankInfo;

typedef struct Tb376fcIpc2ProbeReport {
    int status;
    uint32_t apps_rsc_id;
    Tb376fcIpc2IpccProbe ipcc;
    Tb376fcIpc2SmemInfo smem;
    Tb376fcIpc2SmmuBankInfo smmu_pcie_b10;
    Tb376fcIpc2SmmuBankInfo smmu_lpass_b11;
    Tb376fcIpc2SmmuBankInfo smmu_lpass_b12;
    bool pas_adsp_supported;
    bool pas_adsp_dtb_supported;
    bool pas_wpss_supported;
    bool pas_gpu_zap_supported;
    bool smc_probed;
} Tb376fcIpc2ProbeReport;

/* ========================================================================== */
/* 5. Public C11 / C++17 API (All Symbols Prefixed with tb376fc_ipc2_*)       */
/* ========================================================================== */

/* --- Silicon Memory & Boot-Arg Guards --- */
bool tb376fc_ipc2_is_forbidden_pa(uint64_t pa, uint64_t size);
bool tb376fc_ipc2_is_valid_dma36_pa(uint64_t pa, uint64_t size);
bool tb376fc_ipc2_is_m6_high_dram_pa(uint64_t pa, uint64_t size);
Tb376fcIpc2Mode tb376fc_ipc2_resolve_boot_mode(const char *boot_args);
int tb376fc_ipc2_validate_slot(const char *slot_tag);

/* --- Generic TrustZone PAS Loader (ELF32/ELF64 .mdt+.bXX & .mbn + SMC64) --- */
int tb376fc_ipc2_pas_get_preset(uint32_t pas_id, Tb376fcIpc2PasPreset *out_preset);
int tb376fc_ipc2_pas_parse_elf(const void *buf, size_t len, Tb376fcIpc2PasImage *out_img);
int tb376fc_ipc2_pas_extract_metadata(
    const Tb376fcIpc2PasImage *img,
    const void *fw_buf,
    size_t fw_len,
    Tb376fcIpc2ReadSegFn read_seg,
    void *read_seg_ctx,
    void *meta_out,
    size_t meta_cap,
    size_t *out_meta_len);
int tb376fc_ipc2_pas_verify_split_b00_hash(
    const Tb376fcIpc2PasImage *img,
    const void *mdt_buf,
    size_t mdt_len,
    const void *b00_buf,
    size_t b00_len,
    const void *hash_seg_buf,
    size_t hash_seg_len);
int tb376fc_ipc2_pas_validate_carveout(
    const Tb376fcIpc2PasImage *img,
    uint64_t carveout_pa,
    uint64_t carveout_size,
    uint64_t *out_reloc_pa);
int tb376fc_ipc2_pas_load_segments(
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
    uint32_t *out_loaded_segments);

int tb376fc_ipc2_pas_call_available(const Tb376fcIpc2SmcOps *smc, uint32_t fid, bool *out_avail);
int tb376fc_ipc2_pas_is_supported(const Tb376fcIpc2SmcOps *smc, uint32_t pas_id, bool *out_supported);
int tb376fc_ipc2_pas_init_image(const Tb376fcIpc2SmcOps *smc, uint32_t pas_id, uint64_t meta_pa, size_t meta_bytes);
int tb376fc_ipc2_pas_mem_setup(const Tb376fcIpc2SmcOps *smc, uint32_t pas_id, uint64_t addr_pa, uint64_t size);
int tb376fc_ipc2_pas_auth_and_reset(const Tb376fcIpc2SmcOps *smc, uint32_t pas_id);
int tb376fc_ipc2_pas_shutdown(const Tb376fcIpc2SmcOps *smc, uint32_t pas_id);
int tb376fc_ipc2_pas_boot_image(const Tb376fcIpc2PasBootParams *params, Tb376fcIpc2PasBootResult *out_res);

/* --- SMEM v12 Partition / Item Lookup & Allocation --- */
int tb376fc_ipc2_smem_probe_ro(const void *smem_virt, size_t smem_bytes, Tb376fcIpc2SmemInfo *out_info);
int tb376fc_ipc2_smem_find_partition(
    const void *smem_virt,
    size_t smem_bytes,
    uint16_t host_a,
    uint16_t host_b,
    Tb376fcIpc2SmemPart *out_part);
int tb376fc_ipc2_smem_get_item(
    void *smem_virt,
    size_t smem_bytes,
    uint16_t remote_host,
    uint16_t item_id,
    Tb376fcIpc2SmemSlice *out_slice);
int tb376fc_ipc2_smem_alloc_item(
    void *smem_virt,
    size_t smem_bytes,
    const Tb376fcIpc2MmioOps *hwlock_ops,
    uint16_t remote_host,
    uint16_t item_id,
    uint32_t size,
    bool cached,
    Tb376fcIpc2SmemSlice *out_slice);

/* --- IPCC (0x406000) Doorbell Trigger & RX Dispatcher --- */
uint32_t tb376fc_ipc2_ipcc_encode(uint16_t client_id, uint16_t signal_id);
void tb376fc_ipc2_ipcc_decode(uint32_t reg_val, uint16_t *out_client_id, uint16_t *out_signal_id);
int tb376fc_ipc2_ipcc_probe_ro(const Tb376fcIpc2MmioOps *ops, Tb376fcIpc2IpccProbe *out_probe);
int tb376fc_ipc2_ipcc_init_ctrl(const Tb376fcIpc2MmioOps *ops);
int tb376fc_ipc2_ipcc_trigger_tx(const Tb376fcIpc2MmioOps *ops, uint16_t client_id, uint16_t signal_id);
int tb376fc_ipc2_ipcc_set_rx_enable(const Tb376fcIpc2MmioOps *ops, uint16_t client_id, uint16_t signal_id, bool enable);
int tb376fc_ipc2_ipcc_clear_rx(const Tb376fcIpc2MmioOps *ops, uint16_t client_id, uint16_t signal_id);
void tb376fc_ipc2_ipcc_dispatcher_init(Tb376fcIpc2IpccDispatcher *disp);
int tb376fc_ipc2_ipcc_register_route(
    Tb376fcIpc2IpccDispatcher *disp,
    const Tb376fcIpc2MmioOps *ops,
    uint16_t client_id,
    uint16_t signal_id,
    Tb376fcIpc2IpccRxFn handler,
    void *user_ctx);
/* Polled / non-IRQ context only: ipcc_register_route does not mask local IRQs
 * around its per-slot seqlock writer, so dispatch_rx must not preempt register_route
 * on the same CPU from an interrupt handler. */
int tb376fc_ipc2_ipcc_dispatch_rx(
    Tb376fcIpc2IpccDispatcher *disp,
    const Tb376fcIpc2MmioOps *ops,
    uint32_t max_budget,
    uint32_t *out_dispatched);

/* --- Bidirectional GLINK SMEM FIFO Protocol --- */
uint32_t tb376fc_ipc2_glink_align8(uint32_t bytes);
int tb376fc_ipc2_glink_fifo_init(
    Tb376fcIpc2GlinkFifo *fifo,
    uint8_t *buf,
    uint32_t size,
    volatile uint32_t *tail,
    volatile uint32_t *head);
uint32_t tb376fc_ipc2_glink_fifo_avail_read(const Tb376fcIpc2GlinkFifo *fifo);
uint32_t tb376fc_ipc2_glink_fifo_avail_write(const Tb376fcIpc2GlinkFifo *fifo);
int tb376fc_ipc2_glink_fifo_push(Tb376fcIpc2GlinkFifo *fifo, const void *src, uint32_t len);
int tb376fc_ipc2_glink_fifo_peek(const Tb376fcIpc2GlinkFifo *fifo, uint32_t offset, void *dst, uint32_t len);
int tb376fc_ipc2_glink_fifo_pop(Tb376fcIpc2GlinkFifo *fifo, void *dst, uint32_t len);

int tb376fc_ipc2_glink_init_rings(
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
    bool auto_handshake);
int tb376fc_ipc2_glink_init_from_smem(
    Tb376fcIpc2GlinkTransport *xprt,
    void *smem_virt,
    size_t smem_bytes,
    const Tb376fcIpc2MmioOps *mmio_ops,
    uint16_t remote_host,
    uint16_t ipcc_client,
    uint16_t ipcc_signal,
    uint32_t tx_fifo_bytes,
    bool auto_handshake);
int tb376fc_ipc2_glink_send_version(Tb376fcIpc2GlinkTransport *xprt, uint32_t features);
int tb376fc_ipc2_glink_send_version_ack(Tb376fcIpc2GlinkTransport *xprt, uint16_t version, uint32_t features);
int tb376fc_ipc2_glink_open_channel(Tb376fcIpc2GlinkTransport *xprt, const char *name, uint16_t *out_lcid);
int tb376fc_ipc2_glink_send_open_ack(Tb376fcIpc2GlinkTransport *xprt, uint16_t rcid);
int tb376fc_ipc2_glink_close_channel(Tb376fcIpc2GlinkTransport *xprt, uint16_t lcid);
int tb376fc_ipc2_glink_send_close_ack(Tb376fcIpc2GlinkTransport *xprt, uint16_t rcid);
int tb376fc_ipc2_glink_send_rx_intent_req(Tb376fcIpc2GlinkTransport *xprt, uint16_t lcid, uint32_t req_size);
int tb376fc_ipc2_glink_send_rx_intent_req_ack(Tb376fcIpc2GlinkTransport *xprt, uint16_t rcid, bool granted);
int tb376fc_ipc2_glink_post_rx_intent(Tb376fcIpc2GlinkTransport *xprt, uint16_t lcid, uint32_t size, uint32_t *out_iid);
int tb376fc_ipc2_glink_send_rx_done(Tb376fcIpc2GlinkTransport *xprt, uint16_t lcid, uint32_t iid, bool reuse);
int tb376fc_ipc2_glink_send_tx_data(
    Tb376fcIpc2GlinkTransport *xprt,
    uint16_t lcid,
    const void *payload,
    uint32_t payload_len,
    uint32_t max_chunk_bytes);
int tb376fc_ipc2_glink_poll_rx(
    Tb376fcIpc2GlinkTransport *xprt,
    void *payload_out,
    uint32_t payload_cap,
    Tb376fcIpc2GlinkEvent *out_event);

/* --- 32-bit apps_smmu@15000000 Stage-1 4K Dynamic Page Table Manager --- */
bool tb376fc_ipc2_smmu_is_bank_locked(uint32_t bank);
bool tb376fc_ipc2_smmu_is_smr_slot_locked(int32_t slot);
bool tb376fc_ipc2_smmu_fsr_has_fault(uint32_t cb_fsr);
uint32_t tb376fc_ipc2_smmu_sanitize_cbar(uint32_t cbar);
uint64_t tb376fc_ipc2_smmu_make_pte_attrs(Tb376fcIpc2SmmuPerm perm, Tb376fcIpc2SmmuMemAttr attr);

int tb376fc_ipc2_smmu_domain_init(
    Tb376fcIpc2SmmuDomain *dom,
    uint32_t bank,
    const Tb376fcIpc2SidSpec *sids,
    uint32_t sid_count,
    uint64_t iova_start,
    uint64_t iova_end,
    void *pool_virt,
    uint64_t pool_phys,
    size_t pool_bytes);
int tb376fc_ipc2_smmu_domain_init_pcie_qtb(
    Tb376fcIpc2SmmuDomain *dom,
    void *pool_virt,
    uint64_t pool_phys,
    size_t pool_bytes,
    int32_t smr_slot_wcn,
    int32_t smr_slot_direct);
int tb376fc_ipc2_smmu_domain_init_lpass_qtb(
    Tb376fcIpc2SmmuDomain *dom,
    bool secondary_bank,
    void *pool_virt,
    uint64_t pool_phys,
    size_t pool_bytes,
    int32_t smr_slot);

int tb376fc_ipc2_smmu_map_4k(
    Tb376fcIpc2SmmuDomain *dom,
    uint64_t iova,
    uint64_t pa,
    Tb376fcIpc2SmmuPerm perm,
    Tb376fcIpc2SmmuMemAttr attr);
int tb376fc_ipc2_smmu_map_range(
    Tb376fcIpc2SmmuDomain *dom,
    uint64_t iova,
    uint64_t pa,
    uint64_t bytes,
    Tb376fcIpc2SmmuPerm perm,
    Tb376fcIpc2SmmuMemAttr attr,
    bool allow_2m_blocks);
int tb376fc_ipc2_smmu_alloc_and_map(
    Tb376fcIpc2SmmuDomain *dom,
    const Tb376fcIpc2MmioOps *ops,
    uint64_t pa,
    uint64_t bytes,
    uint64_t align_bytes,
    Tb376fcIpc2SmmuPerm perm,
    Tb376fcIpc2SmmuMemAttr attr,
    uint64_t *out_iova);
int tb376fc_ipc2_smmu_unmap_range(
    Tb376fcIpc2SmmuDomain *dom,
    const Tb376fcIpc2MmioOps *ops,
    uint64_t iova,
    uint64_t bytes);
int tb376fc_ipc2_smmu_walk(
    const Tb376fcIpc2SmmuDomain *dom,
    uint64_t iova,
    Tb376fcIpc2SmmuWalkResult *out_walk);

int tb376fc_ipc2_smmu_probe_bank_ro(
    const Tb376fcIpc2MmioOps *ops,
    uint32_t bank,
    uint32_t query_sid,
    Tb376fcIpc2SmmuBankInfo *out_info);
int tb376fc_ipc2_smmu_program_bank(
    const Tb376fcIpc2MmioOps *ops,
    Tb376fcIpc2SmmuDomain *dom);
int tb376fc_ipc2_smmu_tlb_sync(
    const Tb376fcIpc2MmioOps *ops,
    Tb376fcIpc2SmmuDomain *dom);
int tb376fc_ipc2_smmu_check_faults_ro(
    const Tb376fcIpc2MmioOps *ops,
    uint32_t bank,
    uint32_t global_pages,
    uint64_t page_size,
    uint32_t *out_sgfsr,
    uint32_t *out_cb_fsr,
    uint64_t *out_cb_far);

/* --- Unified Read-Only Probe & Fail-Closed XNU Boot-Arg Gated Entrypoints --- */
int tb376fc_ipc2_probe_all_ro(
    const Tb376fcIpc2MmioOps *mmio_ops,
    const Tb376fcIpc2SmcOps *smc_ops,
    const void *smem_virt,
    size_t smem_bytes,
    Tb376fcIpc2ProbeReport *out_report);

extern volatile int tb376fc_ipc2_probe_status;
extern volatile uint32_t tb376fc_ipc2_mode;
extern volatile uint32_t tb376fc_ipc2_ipcc_version;
extern volatile uint32_t tb376fc_ipc2_smem_ptable_entries;
extern volatile uint32_t tb376fc_ipc2_smem_part_mask;
extern volatile uint32_t tb376fc_ipc2_smmu_fault_mask;
extern volatile uint32_t tb376fc_ipc2_blocked_writes;

int tb376fc_ipc2_probe(void);
int tb376fc_ipc2_start(void);
bool tb376fc_ipc2_is_active(void);
Tb376fcIpc2Mode tb376fc_ipc2_get_mode(void);
const Tb376fcIpc2MmioOps *tb376fc_ipc2_get_mmio_ops(void);
const Tb376fcIpc2SmcOps *tb376fc_ipc2_get_smc_ops(void);
int tb376fc_ipc2_get_smem_region(void **out_virt, size_t *out_bytes);
int tb376fc_ipc2_get_last_probe(Tb376fcIpc2ProbeReport *out_report);

/* --- Shared Apps RSC DRV2 (0x17a20000) Cross-Driver Leaf Lock & Oryon-Safe Active TCS --- */
#ifndef TB376FC_RPMH_DRV2_LOCK_DECLARED
#define TB376FC_RPMH_DRV2_LOCK_DECLARED 1
#if defined(TB376FC_RPMH_DRV2_LOCK_STRONG_DECL)
void tb376fc_rpmh_drv2_lock(void);
void tb376fc_rpmh_drv2_unlock(void);
#elif defined(__APPLE__)
extern void tb376fc_rpmh_drv2_lock(void) __attribute__((weak_import));
extern void tb376fc_rpmh_drv2_unlock(void) __attribute__((weak_import));
#else
extern void tb376fc_rpmh_drv2_lock(void) __attribute__((weak));
extern void tb376fc_rpmh_drv2_unlock(void) __attribute__((weak));
#endif
#endif

#define TB376FC_IPC2_RPMH_TCS_OFFSET        UINT32_C(0x00000d00)
#define TB376FC_IPC2_RPMH_TCS_DISTANCE      UINT32_C(0x000002a0)
#define TB376FC_IPC2_RPMH_IRQ_EN_OFF        UINT32_C(0x00000d00)
#define TB376FC_IPC2_RPMH_IRQ_STAT_OFF      UINT32_C(0x00000d04)
#define TB376FC_IPC2_RPMH_IRQ_CLR_OFF       UINT32_C(0x00000d08)
#define TB376FC_IPC2_RPMH_MSG_WRITE_WAIT    UINT32_C(0x00010108)
#define TB376FC_IPC2_RPMH_MSG_WRITE_FIRE    UINT32_C(0x00010008)
#define TB376FC_IPC2_RPMH_TCS_CTRL_SYNC     (UINT32_C(1) << 16)
#define TB376FC_IPC2_RPMH_TCS_CTRL_TRIGGER  (UINT32_C(1) << 24)
#define TB376FC_IPC2_RPMH_CMD_STAT_ISSUED   (UINT32_C(1) << 8)
#define TB376FC_IPC2_RPMH_CMD_STAT_COMPL    (UINT32_C(1) << 16)
#define TB376FC_IPC2_RPMH_MAX_CMDS          UINT32_C(16)
#define TB376FC_IPC2_RPMH_VRM_VOLT_OFF      UINT32_C(0x00000000)
#define TB376FC_IPC2_RPMH_VRM_ENABLE_OFF    UINT32_C(0x00000004)
#define TB376FC_IPC2_RPMH_VRM_MODE_OFF      UINT32_C(0x00000008)

typedef struct Tb376fcIpc2RpmhIoOps {
    void *ctx;
    uint32_t (*rd32)(void *ctx, uint32_t off);
    void (*wr32)(void *ctx, uint32_t off, uint32_t val);
    void (*udelay)(void *ctx, uint32_t us);
} Tb376fcIpc2RpmhIoOps;

typedef struct Tb376fcIpc2RpmhCmd {
    uint32_t addr;
    uint32_t data;
    bool wait;
} Tb376fcIpc2RpmhCmd;

static inline void tb376fc_ipc2_rpmh_dsb_sy(void) {
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#else
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
}

static inline bool tb376fc_ipc2_rpmh_wait_eq(
    const Tb376fcIpc2RpmhIoOps *ops,
    uint32_t off,
    uint32_t expected,
    uint32_t max_tries) {
    uint32_t i;
    for (i = 0U; i < max_tries; ++i) {
        if (ops->rd32(ops->ctx, off) == expected) {
            return true;
        }
        if (ops->udelay != NULL) {
            ops->udelay(ops->ctx, 1U);
        }
    }
    return false;
}

static inline void tb376fc_ipc2_rpmh_restore_irq_bit(
    const Tb376fcIpc2RpmhIoOps *ops,
    uint32_t tmask,
    uint32_t orig_irq) {
    const uint32_t cur_irq = ops->rd32(ops->ctx, TB376FC_IPC2_RPMH_IRQ_EN_OFF);
    ops->wr32(ops->ctx, TB376FC_IPC2_RPMH_IRQ_EN_OFF, (cur_irq & ~tmask) | (orig_irq & tmask));
}

static inline bool tb376fc_ipc2_rpmh_send_active_tcs_locked(
    const Tb376fcIpc2RpmhIoOps *ops,
    const uint32_t *cand_tcs,
    uint32_t cand_count,
    const Tb376fcIpc2RpmhCmd *cmds,
    uint32_t cmd_count,
    uint32_t poll_limit,
    uint32_t *out_chosen_tcs) {
    const uint32_t limit = (poll_limit != 0U) ? poll_limit : UINT32_C(2000);
    const uint32_t short_limit = (limit < UINT32_C(2000)) ? limit : UINT32_C(2000);
    const uint32_t rsc_id = ops->rd32(ops->ctx, 0U);
    if (rsc_id == 0U || rsc_id == UINT32_C(0xffffffff)) {
        return false;
    }
    const bool v3 = (((rsc_id >> 16U) & UINT32_C(0xff)) > 2U);
    const uint32_t cmd_stride   = v3 ? UINT32_C(0x18) : UINT32_C(0x14);
    const uint32_t wait_off     = v3 ? UINT32_C(0x20) : UINT32_C(0x10);
    const uint32_t ctrl_off     = v3 ? UINT32_C(0x24) : UINT32_C(0x14);
    const uint32_t stat_off     = v3 ? UINT32_C(0x28) : UINT32_C(0x18);
    const uint32_t cmd_en_off   = v3 ? UINT32_C(0x2c) : UINT32_C(0x1c);
    const uint32_t msgid_off    = v3 ? UINT32_C(0x34) : UINT32_C(0x30);
    const uint32_t addr_off     = v3 ? UINT32_C(0x38) : UINT32_C(0x34);
    const uint32_t data_off     = v3 ? UINT32_C(0x3c) : UINT32_C(0x38);
    const uint32_t cmd_stat_off = v3 ? UINT32_C(0x40) : UINT32_C(0x3c);

    uint32_t chosen = UINT32_C(0xffffffff);
    const uint32_t find_limit = (limit < UINT32_C(200)) ? limit : UINT32_C(200);
    const uint32_t req_clr_limit = ((find_limit / 2U) < UINT32_C(100)) ? (find_limit / 2U) : UINT32_C(100);
    uint32_t tries;
    for (tries = 0U; tries < find_limit && chosen == UINT32_C(0xffffffff); ++tries) {
        const bool require_trig_clear = (tries < req_clr_limit);
        uint32_t k;
        for (k = 0U; k < cand_count; ++k) {
            const uint32_t t = cand_tcs[k];
            if (t >= 8U) {
                continue;
            }
            const uint32_t tb = TB376FC_IPC2_RPMH_TCS_OFFSET + (t * TB376FC_IPC2_RPMH_TCS_DISTANCE);
            const uint32_t st = ops->rd32(ops->ctx, tb + stat_off);
            const uint32_t ct = ops->rd32(ops->ctx, tb + ctrl_off);
            if ((st & UINT32_C(1)) != 0U &&
                (!require_trig_clear || (ct & TB376FC_IPC2_RPMH_TCS_CTRL_TRIGGER) == 0U)) {
                chosen = t;
                break;
            }
        }
        if (chosen == UINT32_C(0xffffffff) && ops->udelay != NULL) {
            ops->udelay(ops->ctx, 10U);
        }
    }
    if (chosen == UINT32_C(0xffffffff)) {
        return false;
    }
    if (out_chosen_tcs != NULL) {
        *out_chosen_tcs = chosen;
    }

    const uint32_t tb = TB376FC_IPC2_RPMH_TCS_OFFSET + (chosen * TB376FC_IPC2_RPMH_TCS_DISTANCE);
    const uint32_t tmask = UINT32_C(1) << chosen;

    /* Clear stale bootloader TRIGGER/SYNC_MODE if reclaiming an IDLE slot. */
    {
        const uint32_t pre_ctrl = ops->rd32(ops->ctx, tb + ctrl_off);
        if ((pre_ctrl & (TB376FC_IPC2_RPMH_TCS_CTRL_TRIGGER | TB376FC_IPC2_RPMH_TCS_CTRL_SYNC)) != 0U) {
            const uint32_t pre_clr_trig = pre_ctrl & ~TB376FC_IPC2_RPMH_TCS_CTRL_TRIGGER;
            const uint32_t pre_clr_both = pre_ctrl & ~(TB376FC_IPC2_RPMH_TCS_CTRL_TRIGGER | TB376FC_IPC2_RPMH_TCS_CTRL_SYNC);
            ops->wr32(ops->ctx, tb + ctrl_off, pre_clr_trig);
            (void)tb376fc_ipc2_rpmh_wait_eq(ops, tb + ctrl_off, pre_clr_trig, short_limit);
            ops->wr32(ops->ctx, tb + ctrl_off, pre_clr_both);
            (void)tb376fc_ipc2_rpmh_wait_eq(ops, tb + ctrl_off, pre_clr_both, short_limit);
        }
    }

    ops->wr32(ops->ctx, tb + cmd_en_off, 0U);
    if (!tb376fc_ipc2_rpmh_wait_eq(ops, tb + cmd_en_off, 0U, short_limit)) {
        return false;
    }
    ops->wr32(ops->ctx, tb + wait_off, 0U);
    if (!tb376fc_ipc2_rpmh_wait_eq(ops, tb + wait_off, 0U, short_limit)) {
        return false;
    }

    const uint32_t orig_irq = ops->rd32(ops->ctx, TB376FC_IPC2_RPMH_IRQ_EN_OFF);
    ops->wr32(ops->ctx, TB376FC_IPC2_RPMH_IRQ_EN_OFF, orig_irq & ~tmask);
    ops->wr32(ops->ctx, TB376FC_IPC2_RPMH_IRQ_CLR_OFF, tmask);

    uint32_t en_mask = 0U;
    uint32_t wt_mask = 0U;
    uint32_t wait_expected = 0U;
    uint32_t i;
    for (i = 0U; i < cmd_count; ++i) {
        const uint32_t cb = tb + (i * cmd_stride);
        ops->wr32(ops->ctx, cb + msgid_off,
                  cmds[i].wait ? TB376FC_IPC2_RPMH_MSG_WRITE_WAIT : TB376FC_IPC2_RPMH_MSG_WRITE_FIRE);
        ops->wr32(ops->ctx, cb + addr_off, cmds[i].addr);
        ops->wr32(ops->ctx, cb + data_off, cmds[i].data);
        en_mask |= (UINT32_C(1) << i);
        if (cmds[i].wait) {
            wt_mask |= (UINT32_C(1) << i);
            wait_expected += 1U;
        }
    }
    ops->wr32(ops->ctx, tb + wait_off, wt_mask);
    ops->wr32(ops->ctx, tb + cmd_en_off, en_mask);
    tb376fc_ipc2_rpmh_dsb_sy();

    /* Verified qcom_rpmh.ko __tcs_set_trigger(true) with readback waits. */
    bool prep_ok = true;
    const uint32_t ctrl_orig = ops->rd32(ops->ctx, tb + ctrl_off);
    const uint32_t clr_trig = ctrl_orig & ~TB376FC_IPC2_RPMH_TCS_CTRL_TRIGGER;
    ops->wr32(ops->ctx, tb + ctrl_off, clr_trig);
    if (!tb376fc_ipc2_rpmh_wait_eq(ops, tb + ctrl_off, clr_trig, short_limit)) {
        prep_ok = false;
    }
    if (prep_ok) {
        const uint32_t clr_both = ctrl_orig & ~(TB376FC_IPC2_RPMH_TCS_CTRL_TRIGGER | TB376FC_IPC2_RPMH_TCS_CTRL_SYNC);
        ops->wr32(ops->ctx, tb + ctrl_off, clr_both);
        if (!tb376fc_ipc2_rpmh_wait_eq(ops, tb + ctrl_off, clr_both, short_limit)) {
            prep_ok = false;
        }
    }
    if (prep_ok) {
        ops->wr32(ops->ctx, tb + ctrl_off, TB376FC_IPC2_RPMH_TCS_CTRL_SYNC);
        if (!tb376fc_ipc2_rpmh_wait_eq(ops, tb + ctrl_off, TB376FC_IPC2_RPMH_TCS_CTRL_SYNC, short_limit)) {
            prep_ok = false;
        }
    }
    if (!prep_ok) {
        ops->wr32(ops->ctx, tb + cmd_en_off, 0U);
        (void)tb376fc_ipc2_rpmh_wait_eq(ops, tb + cmd_en_off, 0U, short_limit);
        ops->wr32(ops->ctx, tb + wait_off, 0U);
        (void)tb376fc_ipc2_rpmh_wait_eq(ops, tb + wait_off, 0U, short_limit);
        tb376fc_ipc2_rpmh_restore_irq_bit(ops, tmask, orig_irq);
        tb376fc_ipc2_rpmh_dsb_sy();
        return false;
    }
    tb376fc_ipc2_rpmh_dsb_sy();
    ops->wr32(ops->ctx, tb + ctrl_off, TB376FC_IPC2_RPMH_TCS_CTRL_SYNC | TB376FC_IPC2_RPMH_TCS_CTRL_TRIGGER);
    tb376fc_ipc2_rpmh_dsb_sy();

    /* Mandatory 20 us post-TRIGGER delay (~384 XO cycles) before first TCS_STATUS poll so
     * fast 3.2 GHz Oryon cores never read stale IDLE and abort an in-flight transaction. */
    if (ops->udelay != NULL) {
        ops->udelay(ops->ctx, 20U);
    }

    uint32_t fallback_tries = (limit > UINT32_C(50)) ? UINT32_C(50) : (limit / 2U);
    if (fallback_tries == 0U) {
        fallback_tries = 1U;
    }
    bool done = false;
    for (tries = 0U; tries < limit; ++tries) {
        const uint32_t irq_st = ops->rd32(ops->ctx, TB376FC_IPC2_RPMH_IRQ_STAT_OFF);
        const uint32_t st = ops->rd32(ops->ctx, tb + stat_off);
        if ((st & UINT32_C(1)) != 0U) {
            bool all_settled = true;
            uint32_t compl_cnt = 0U;
            uint32_t issued_cnt = 0U;
            for (i = 0U; i < cmd_count; ++i) {
                const uint32_t cb = tb + (i * cmd_stride);
                const uint32_t cst = ops->rd32(ops->ctx, cb + cmd_stat_off);
                if ((cst & TB376FC_IPC2_RPMH_CMD_STAT_ISSUED) != 0U) {
                    issued_cnt += 1U;
                }
                if (!cmds[i].wait) {
                    /* Fire-and-forget (MSG_WRITE_FIRE, MSG_RESP_REQ=0): SM8735P RSC v3.0
                     * sets ISSUED=1 on dispatch and never sets COMPL=1 because no ack is requested. */
                    continue;
                }
                if ((cst & TB376FC_IPC2_RPMH_CMD_STAT_COMPL) != 0U) {
                    compl_cnt += 1U;
                } else {
                    all_settled = false;
                }
            }
            bool confirmed = false;
            if (wait_expected > 0U) {
                /* Wait-flagged commands MUST observe explicit COMPL on every wait slot;
                 * never let fallback_tries bypass unexecuted (ISSUED=0, COMPL=0) commands. */
                confirmed = (compl_cnt == wait_expected);
            } else {
                const bool irq_fired = ((irq_st & tmask) != 0U);
                const bool all_issued = (issued_cnt == cmd_count);
                confirmed = irq_fired || (all_issued && (tries >= fallback_tries));
            }
            if (all_settled && confirmed) {
                if (ops->udelay != NULL) {
                    ops->udelay(ops->ctx, 5U);
                }
                if ((ops->rd32(ops->ctx, tb + stat_off) & UINT32_C(1)) != 0U) {
                    done = true;
                    break;
                }
            }
        }
        if (ops->udelay != NULL) {
            ops->udelay(ops->ctx, 10U);
        }
    }

    /* Verified qcom_rpmh.ko tcs_tx_done teardown: clear TRIGGER/SYNC, CMD_EN=0, WAIT=0, IRQ_CLR. */
    if (done) {
        const uint32_t cur_ctrl = ops->rd32(ops->ctx, tb + ctrl_off);
        const uint32_t td_trig = cur_ctrl & ~TB376FC_IPC2_RPMH_TCS_CTRL_TRIGGER;
        const uint32_t td_both = cur_ctrl & ~(TB376FC_IPC2_RPMH_TCS_CTRL_TRIGGER | TB376FC_IPC2_RPMH_TCS_CTRL_SYNC);
        ops->wr32(ops->ctx, tb + ctrl_off, td_trig);
        (void)tb376fc_ipc2_rpmh_wait_eq(ops, tb + ctrl_off, td_trig, short_limit);
        ops->wr32(ops->ctx, tb + ctrl_off, td_both);
        (void)tb376fc_ipc2_rpmh_wait_eq(ops, tb + ctrl_off, td_both, short_limit);
        ops->wr32(ops->ctx, tb + cmd_en_off, 0U);
        (void)tb376fc_ipc2_rpmh_wait_eq(ops, tb + cmd_en_off, 0U, short_limit);
        ops->wr32(ops->ctx, tb + wait_off, 0U);
        (void)tb376fc_ipc2_rpmh_wait_eq(ops, tb + wait_off, 0U, short_limit);
    }
    ops->wr32(ops->ctx, TB376FC_IPC2_RPMH_IRQ_CLR_OFF, tmask);
    tb376fc_ipc2_rpmh_restore_irq_bit(ops, tmask, orig_irq);
    tb376fc_ipc2_rpmh_dsb_sy();
    return done;
}

static inline bool tb376fc_ipc2_rpmh_send_active_tcs(
    const Tb376fcIpc2RpmhIoOps *ops,
    const uint32_t *cand_tcs,
    uint32_t cand_count,
    const Tb376fcIpc2RpmhCmd *cmds,
    uint32_t cmd_count,
    uint32_t poll_limit,
    uint32_t *out_chosen_tcs) {
    if (out_chosen_tcs != NULL) {
        *out_chosen_tcs = UINT32_C(0xffffffff);
    }
    if (ops == NULL || ops->rd32 == NULL || ops->wr32 == NULL ||
        cand_tcs == NULL || cand_count == 0U ||
        cmds == NULL || cmd_count == 0U || cmd_count > TB376FC_IPC2_RPMH_MAX_CMDS) {
        return false;
    }
    if (&tb376fc_rpmh_drv2_lock != NULL) {
        tb376fc_rpmh_drv2_lock();
    }
    const bool ok = tb376fc_ipc2_rpmh_send_active_tcs_locked(
        ops, cand_tcs, cand_count, cmds, cmd_count, poll_limit, out_chosen_tcs);
    if (&tb376fc_rpmh_drv2_unlock != NULL) {
        tb376fc_rpmh_drv2_unlock();
    }
    return ok;
}

/* SM8735P proven 3x 1-cmd Active TCS VRM rail sequence: VOLT (+0x0) -> MODE (+0x8) -> ENABLE (+0x4). */
static inline int tb376fc_ipc2_rpmh_vote_vrm_rail(
    const Tb376fcIpc2RpmhIoOps *ops,
    const uint32_t *cand_tcs,
    uint32_t cand_count,
    uint32_t vrm_base,
    uint32_t mv,
    uint32_t mode,
    bool enable,
    uint32_t poll_limit) {
    if (ops == NULL || ops->rd32 == NULL || ops->wr32 == NULL ||
        cand_tcs == NULL || cand_count == 0U) {
        return -1;
    }
    const Tb376fcIpc2RpmhCmd seq[3] = {
        { vrm_base + TB376FC_IPC2_RPMH_VRM_VOLT_OFF,   mv,                true },
        { vrm_base + TB376FC_IPC2_RPMH_VRM_MODE_OFF,   mode,              true },
        { vrm_base + TB376FC_IPC2_RPMH_VRM_ENABLE_OFF, enable ? 1U : 0U,  true }
    };
    uint32_t step;
    for (step = 0U; step < 3U; ++step) {
        if (!tb376fc_ipc2_rpmh_send_active_tcs(
                ops, cand_tcs, cand_count, &seq[step], 1U, poll_limit, NULL)) {
            return -7 - (int)step;
        }
    }
    return 0;
}

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_QCOM_IPC_SMMU_V2_H */
