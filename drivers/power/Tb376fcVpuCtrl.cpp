/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Master Iris 3.3 VPU Controller Lifecycle.
 */
#include "Tb376fcVpuInternal.h"
#include "Tb376fcStandbyTier1.h"

using namespace tb376fc_vpu_detail;

namespace {

/* Static BSS packet scratch buffers (2 KiB each; all HFI v4 packets <= 512 B) */
static uint8_t gVpuTxPkt[2048];
static uint8_t gVpuRxPkt[2048];
static Tb376fcVpuDpbOps gVpuDpbOps = { nullptr, nullptr, nullptr, nullptr };
static Tb376fcVpuScratchOps gVpuScratchOps = { nullptr, nullptr, nullptr };

static void ringDoorbell(Tb376fcVpuController *ctrl) {
    if (!ctrl || !ctrl->mmio.allow_writes) return;
    (void)tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_CPU_IC_SOFTINT, 1u);
    mmioDsb(&ctrl->mmio);
}

static int pushAndDoorbell(Tb376fcVpuController *ctrl, const void *pkt) {
    const Tb376fcVpuHfiHeader *h = static_cast<const Tb376fcVpuHfiHeader *>(pkt);
    int rc = tb376fc_iris_vpu_hfi_queue_push(&ctrl->rings, TB376FC_VPU_HFI_QID_CMDQ, pkt, h->size, &ctrl->mmio);
    if (rc != TB376FC_VPU_OK) return rc;
    ringDoorbell(ctrl);
    return TB376FC_VPU_OK;
}

static int pollMsgQueue(Tb376fcVpuController *ctrl, uint32_t maxPolls, Tb376fcVpuHfiParsedMsg *outMsg) {
    for (uint32_t i = 0u; i < maxPolls; ++i) {
        uint32_t got = 0u;
        int rc = tb376fc_iris_vpu_hfi_queue_pop(
            &ctrl->rings, TB376FC_VPU_HFI_QID_MSGQ, gVpuRxPkt, sizeof(gVpuRxPkt), &got, &ctrl->mmio);
        if (rc == TB376FC_VPU_OK) {
            ctrl->irq_count += 1u;
            rc = tb376fc_iris_vpu_hfi_parse_msg(gVpuRxPkt, got, outMsg);
            if (rc == TB376FC_VPU_OK && outMsg) {
                ctrl->last_rsp_type = outMsg->primary_type;
                ctrl->last_rsp_flags = outMsg->primary_flags;
                ctrl->last_rsp_port = outMsg->primary_port;
                ctrl->last_rsp_err = outMsg->error_code;
                ctrl->last_rsp_pkts = outMsg->num_packets;
            }
            return rc;
        }
        if (rc != TB376FC_VPU_ERR_HFI_EMPTY) return rc;
        mmioUdelay(&ctrl->mmio, 50u);
    }
    return TB376FC_VPU_ERR_TIMEOUT;
}

static int drainAsyncErrors(Tb376fcVpuController *ctrl, uint32_t maxPolls) {
    for (uint32_t i = 0u; i < maxPolls; ++i) {
        uint32_t got = 0u;
        int rc = tb376fc_iris_vpu_hfi_queue_pop(
            &ctrl->rings, TB376FC_VPU_HFI_QID_MSGQ, gVpuRxPkt, sizeof(gVpuRxPkt), &got, &ctrl->mmio);
        if (rc == TB376FC_VPU_OK) {
            ctrl->irq_count += 1u;
            Tb376fcVpuHfiParsedMsg msg;
            if (tb376fc_iris_vpu_hfi_parse_msg(gVpuRxPkt, got, &msg) == TB376FC_VPU_OK) {
                ctrl->last_rsp_type = msg.primary_type;
                ctrl->last_rsp_flags = msg.primary_flags;
                ctrl->last_rsp_port = msg.primary_port;
                ctrl->last_rsp_err = msg.error_code;
                ctrl->last_rsp_pkts = msg.num_packets;
                if (msg.has_error) return TB376FC_VPU_ERR_SESSION;
            }
            continue;
        }
        if (rc != TB376FC_VPU_ERR_HFI_EMPTY) return rc;
        if (i + 1u < maxPolls) mmioUdelay(&ctrl->mmio, 50u);
    }
    return TB376FC_VPU_OK;
}

static int findSessionIdx(const Tb376fcVpuController *ctrl, uint32_t sid) {
    if (!ctrl || sid == 0u) return -1;
    for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
        if (ctrl->sessions[i].active && ctrl->sessions[i].session_id == sid) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

static Tb376fcVpuSession *findSession(Tb376fcVpuController *ctrl, uint32_t sid) {
    const int idx = findSessionIdx(ctrl, sid);
    return (idx >= 0) ? &ctrl->sessions[idx] : nullptr;
}

static int queueDpbSlots(
    Tb376fcVpuController *ctrl,
    uint32_t sid,
    uint32_t baseIndex,
    const Tb376fcVpuDpbSlot *slots,
    uint32_t slotCount) {
    if (!ctrl || !slots || slotCount == 0u) return TB376FC_VPU_ERR_ARG;
    for (uint32_t d = 0u; d < slotCount; ++d) {
        Tb376fcVpuHfiBuffer db;
        vpuZero(&db, sizeof(db));
        db.type = TB376FC_VPU_HFI_BUF_DPB;
        db.index = baseIndex + d;
        db.base_address = slots[d].iova;
        db.buffer_size = slots[d].bytes;
        db.flags = TB376FC_VPU_HFI_BUF_FLAG_CB_NON_SEC_PXL;
        int rc = tb376fc_iris_vpu_hfi_build_buffer(
            gVpuTxPkt, sizeof(gVpuTxPkt), sid, ctrl->rings.next_header_id++,
            ctrl->rings.next_packet_id++, TB376FC_VPU_HFI_PORT_RAW, &db);
        if (rc != TB376FC_VPU_OK) return rc;
        rc = pushAndDoorbell(ctrl, gVpuTxPkt);
        if (rc != TB376FC_VPU_OK) return rc;
    }
    return TB376FC_VPU_OK;
}

}  // namespace

extern "C" {

void tb376fc_iris_vpu_ctrl_set_dpb_ops(const Tb376fcVpuDpbOps *ops) {
    if (ops) {
        gVpuDpbOps.ctx = ops->ctx;
        gVpuDpbOps.acquire_dpb = ops->acquire_dpb;
        gVpuDpbOps.release_dpb = ops->release_dpb;
        gVpuDpbOps.release_superseded_dpb = ops->release_superseded_dpb;
    } else {
        gVpuDpbOps.ctx = nullptr;
        gVpuDpbOps.acquire_dpb = nullptr;
        gVpuDpbOps.release_dpb = nullptr;
        gVpuDpbOps.release_superseded_dpb = nullptr;
    }
}

__attribute__((noinline))
void tb376fc_iris_vpu_ctrl_unmap_scratch(Tb376fcVpuController *ctrl) {
    if (!ctrl) return;
    if (ctrl->powered_on && ctrl->fw_booted) {
        for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
            if (ctrl->sessions[i].active) {
                return; /* Fail-closed: NEVER unmap CB12 scratch before HFI_CMD_CLOSE ACK! */
            }
        }
    }
    if (ctrl->dpb_iova != 0ull) {
        const uint32_t dpbPoolBytes = UINT32_C(0x200000);
        if (ctrl->mmio.smmu_hw_unmap) {
            (void)ctrl->mmio.smmu_hw_unmap(ctrl->mmio.ctx, ctrl->smmu_pixel.bank, ctrl->dpb_iova, dpbPoolBytes);
        }
        (void)tb376fc_iris_vpu_smmu_unmap(&ctrl->smmu_pixel, ctrl->dpb_iova, dpbPoolBytes);
        ctrl->dpb_iova = 0ull;
    }
    if (ctrl->scratch_iova != 0ull) {
        if (ctrl->mmio.smmu_hw_unmap) {
            (void)ctrl->mmio.smmu_hw_unmap(ctrl->mmio.ctx, ctrl->smmu_cmdq.bank, ctrl->scratch_iova, TB376FC_VPU_SCRATCH_MIN_BYTES);
        }
        (void)tb376fc_iris_vpu_smmu_unmap(&ctrl->smmu_cmdq, ctrl->scratch_iova, TB376FC_VPU_SCRATCH_MIN_BYTES);
        ctrl->scratch_iova = 0ull;
    }
    ctrl->scratch_pa = 0ull;
    ctrl->scratch_bytes = 0u;
}

void tb376fc_iris_vpu_ctrl_set_scratch_ops(const Tb376fcVpuScratchOps *ops) {
    if (ops) {
        gVpuScratchOps = *ops;
    } else {
        vpuZero(&gVpuScratchOps, sizeof(gVpuScratchOps));
    }
}

int tb376fc_iris_vpu_resolve_hfi_profile_level(
    uint32_t codec,
    uint32_t profile_flags,
    uint32_t *out_profile,
    uint32_t *out_level,
    uint32_t *out_tier,
    bool *out_send_tier) {
    if (!out_profile || !out_level || !out_tier || !out_send_tier) {
        return TB376FC_VPU_ERR_ARG;
    }
    *out_tier = 0u;
    *out_send_tier = false;
    switch (codec) {
        case TB376FC_VPU_CODEC_H264:
            *out_profile = TB376FC_VPU_HFI_H264_PROFILE_HIGH;
            *out_level = TB376FC_VPU_HFI_H264_LEVEL_6;
            return TB376FC_VPU_OK;
        case TB376FC_VPU_CODEC_HEVC:
            *out_profile = ((profile_flags & TB376FC_VPU_SESS_FLAG_HEVC_MAIN10) != 0u)
                ? TB376FC_VPU_HFI_HEVC_PROFILE_MAIN10
                : TB376FC_VPU_HFI_HEVC_PROFILE_MAIN;
            *out_level = TB376FC_VPU_HFI_HEVC_LEVEL_6;
            *out_tier = TB376FC_VPU_HFI_HEVC_TIER_HIGH;
            *out_send_tier = true;
            return TB376FC_VPU_OK;
        case TB376FC_VPU_CODEC_VP9:
            *out_profile = TB376FC_VPU_HFI_VP9_PROFILE_P0;
            *out_level = TB376FC_VPU_HFI_VP9_LEVEL_6;
            return TB376FC_VPU_OK;
        case TB376FC_VPU_CODEC_AV1:
            *out_profile = TB376FC_VPU_HFI_AV1_PROFILE_MAIN;
            *out_level = TB376FC_VPU_HFI_AV1_LEVEL_6_0;
            *out_tier = TB376FC_VPU_HFI_AV1_TIER_HIGH;
            *out_send_tier = true;
            return TB376FC_VPU_OK;
        default:
            return TB376FC_VPU_ERR_FORMAT;
    }
}

int tb376fc_iris_vpu_ctrl_init(
    Tb376fcVpuController *ctrl,
    Tb376fcVpuBootMode boot_mode,
    const Tb376fcVpuMmioOps *mmio,
    const Tb376fcVpuSmcOps *smc) {
    if (!ctrl || !mmio) return TB376FC_VPU_ERR_ARG;
    vpuZero(ctrl, sizeof(*ctrl));
    ctrl->boot_mode = boot_mode;
    vpuCopy(&ctrl->mmio, mmio, sizeof(*mmio));
    if (smc) vpuCopy(&ctrl->smc, smc, sizeof(*smc));
    ctrl->next_session_id = 1u;

    int rc = tb376fc_iris_vpu_smmu_init(
        &ctrl->smmu_cmdq, TB376FC_VPU_SID_NS_CMDQ, TB376FC_VPU_SMMU_BANK_NS_CMDQ,
        TB376FC_VPU_IOVA_START, TB376FC_VPU_IOVA_START + 0x20000000ull);
    if (rc != TB376FC_VPU_OK) return rc;
    rc = tb376fc_iris_vpu_smmu_init(
        &ctrl->smmu_pixel, TB376FC_VPU_SID_NS_PIXEL, TB376FC_VPU_SMMU_BANK_NS_PIXEL,
        TB376FC_VPU_IOVA_START + 0x20000000ull, TB376FC_VPU_IOVA_END);
    if (rc != TB376FC_VPU_OK) return rc;

    rc = tb376fc_iris_vpu_probe_ro(boot_mode, &ctrl->mmio, &ctrl->last_probe);
    ctrl->last_status = rc;
    if (ctrl->last_probe.vcodec_sampled) {
        ctrl->hw_version = ctrl->last_probe.hw_version;
        tb376fc_iris_vpu_hw_version = ctrl->hw_version;
    }
    tb376fc_iris_vpu_status = rc;
    return rc;
}

int tb376fc_iris_vpu_ctrl_boot_fw(
    Tb376fcVpuController *ctrl,
    const void *fw_buf,
    size_t fw_len,
    void *meta_va,
    uint64_t meta_pa,
    size_t meta_cap,
    void *carveout_va,
    uint64_t carveout_pa,
    uint64_t carveout_size,
    void *uc_va,
    uint64_t uc_pa,
    size_t uc_bytes) {
    if (!ctrl || !fw_buf || !meta_va || !carveout_va || !uc_va) return TB376FC_VPU_ERR_ARG;
    if (ctrl->boot_mode == TB376FC_VPU_BOOT_OFF) return TB376FC_VPU_ERR_DISABLED;

    int rc = tb376fc_iris_vpu_power_up_videocc(&ctrl->mmio);
    if (rc != TB376FC_VPU_OK) { ctrl->last_status = rc; return rc; }
    ctrl->powered_on = true;

    bool pasAuthed = false;
    bool ucMapped = false;
    bool ucHwMapped = false;
    uint64_t ucIova = 0ull;

    uint32_t earlyHwv = 0u;
    if (tb376fc_iris_vpu_vcodec_read32(&ctrl->mmio, TB376FC_VPU_REG_WRAPPER_HW_VERSION, &earlyHwv) == TB376FC_VPU_OK) {
        ctrl->hw_version = earlyHwv;
        tb376fc_iris_vpu_hw_version = earlyHwv;
    }

    rc = tb376fc_iris_vpu_pas_load_and_auth(
        fw_buf, fw_len, meta_va, meta_pa, meta_cap,
        carveout_va, carveout_pa, carveout_size, &ctrl->mmio, &ctrl->smc);
    if (rc != TB376FC_VPU_OK) goto fail;
    pasAuthed = true;

    /* Exact msm_video.ko fw_load (0x1f364): qcom_scm_mem_protect_video_var MUST run right after PAS_AUTH_AND_RESET
     * so Xtensa firmware accepts uc_region=0x25800000 without failing HFI_CTRL_STATUS=0x4! */
    if (ctrl->smc.mem_protect_video_var) {
        int mrc = ctrl->smc.mem_protect_video_var(
            ctrl->smc.ctx,
            TB376FC_VPU_CP_START, TB376FC_VPU_CP_SIZE,
            TB376FC_VPU_CP_NONPIXEL_START, TB376FC_VPU_CP_NONPIXEL_SIZE);
        if (mrc != 0) { rc = TB376FC_VPU_ERR_PAS; goto fail; }
    }

    rc = tb376fc_iris_vpu_smmu_map(&ctrl->smmu_cmdq, uc_pa, uc_bytes, 1u, &ucIova);
    if (rc != TB376FC_VPU_OK) goto fail;
    ucMapped = true;
    if (ctrl->mmio.smmu_hw_map) {
        int hrc = ctrl->mmio.smmu_hw_map(ctrl->mmio.ctx, ctrl->smmu_cmdq.bank, ucIova, uc_pa, uc_bytes, 1u);
        if (hrc != 0) { rc = TB376FC_VPU_ERR_SMMU; goto fail; }
        ucHwMapped = true;
    }

    {
        const bool fullUc = (uc_bytes >= TB376FC_VPU_HFI_UC_REGION_BYTES);
        const uint32_t qhdr0 = fullUc ? TB376FC_VPU_HFI_QTBL_QHDR0_IRIS33 : TB376FC_VPU_HFI_QTBL_QHDR0_COMPACT;
        const uint32_t qDwords = fullUc ? TB376FC_VPU_HFI_IRIS33_Q_DWORDS : TB376FC_VPU_HFI_DEFAULT_Q_DWORDS;
        const uint32_t sfrIova = static_cast<uint32_t>(ucIova + uc_bytes - 4096ull);

        rc = tb376fc_iris_vpu_hfi_rings_init(
            &ctrl->rings, uc_va, uc_pa, static_cast<uint32_t>(ucIova), uc_bytes, qhdr0, qDwords, sfrIova);
        if (rc != TB376FC_VPU_OK) goto fail;
        mmioClean(&ctrl->mmio, uc_va, uc_pa, 4096u);
        if (uc_bytes >= 8192u) {
            mmioClean(&ctrl->mmio, static_cast<uint8_t *>(uc_va) + (uc_bytes - 4096u),
                      uc_pa + (uc_bytes - 4096u), 4096u);
        }

        /* Exact msm_video.ko tuna_reg_preset_table + __switch_gdsc_mode_iris33 + __boot_firmware_iris33 */
        (void)tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_WRAPPER_CORE_PWR_CTRL, 0u);
        uint32_t clkCfg = 0u;
        (void)tb376fc_iris_vpu_vcodec_read32(&ctrl->mmio, TB376FC_VPU_REG_WRAPPER_CLOCK_CONFIG, &clkCfg);
        (void)tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_WRAPPER_CLOCK_CONFIG, clkCfg & ~0x11u);
        (void)tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_PRESET_10830, 0x33332211u);
        (void)tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_PRESET_10834, 0x44444444u);
        (void)tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_PRESET_10838, 0x00001011u);
        (void)tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_CPU_CS_SYNC_RST, 0x00000099u);

        rc = tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_HFI_UC_REGION_ADDR, static_cast<uint32_t>(ucIova));
        if (rc != TB376FC_VPU_OK) goto fail;
        rc = tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_HFI_UC_REGION_SIZE, static_cast<uint32_t>(uc_bytes));
        if (rc != TB376FC_VPU_OK) goto fail;
        rc = tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_HFI_QTBL_ADDR, static_cast<uint32_t>(ucIova));
        if (rc != TB376FC_VPU_OK) goto fail;
        rc = tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_HFI_QTBL_INFO, 1u);
        if (rc != TB376FC_VPU_OK) goto fail;
        rc = tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_HFI_SFR_ADDR, sfrIova);
        if (rc != TB376FC_VPU_OK) goto fail;
        /* Exact tuna_device_region_table span: [0xffade000, 0xffae1000) -> RPMH_VIDEO, AOSS, VIDEO_AON */
        rc = tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_HFI_MMAP_ADDR, TB376FC_VPU_DEV_REG_IOVA_BASE);
        if (rc != TB376FC_VPU_OK) goto fail;
        rc = tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_HFI_MMAP_SIZE, TB376FC_VPU_DEV_REG_SIZE);
        if (rc != TB376FC_VPU_OK) goto fail;
        rc = tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_WRAPPER_INTR_MASK, ~TB376FC_VPU_INTR_MASK_UNMASK_BITS);
        if (rc != TB376FC_VPU_OK) goto fail;
        rc = tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_CPU_CS_SCIACMDARG0, TB376FC_VPU_HFI_CTRL_INIT_IDLE);
        if (rc != TB376FC_VPU_OK) goto fail;

        /* Poll HFI_CTRL_STATUS idle/ready bit (up to 20000 x 100us = 2s to cover 6.71 MiB BSS zero even on XO) */
        bool ready = false;
        for (uint32_t i = 0u; i < 20000u; ++i) {
            uint32_t st = 0u;
            rc = tb376fc_iris_vpu_vcodec_read32(&ctrl->mmio, TB376FC_VPU_REG_CPU_CS_SCIACMDARG1, &st);
            if (rc != TB376FC_VPU_OK) goto fail;
            if ((st & TB376FC_VPU_HFI_CTRL_ERROR_MASK) != 0u) { rc = TB376FC_VPU_ERR_HW_ERROR; goto fail; }
            if ((st & TB376FC_VPU_HFI_CTRL_PC_READY) != 0u || (st & TB376FC_VPU_HFI_CTRL_INIT_IDLE) != 0u) {
                ready = true;
                break;
            }
            mmioUdelay(&ctrl->mmio, 100u);
        }
        if (!ready) { rc = TB376FC_VPU_ERR_TIMEOUT; goto fail; }

        /* Post-boot Xtensa doorbell enable + X2RPMH clear (__boot_firmware_iris33 0x12a10..0x12a30) */
        (void)tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_CPU_CS_H2XSOFTINTEN, 1u);
        (void)tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_CPU_CS_X2RPMH, 0u);

        uint32_t hwv = 0u;
        if (tb376fc_iris_vpu_vcodec_read32(&ctrl->mmio, TB376FC_VPU_REG_WRAPPER_HW_VERSION, &hwv) == TB376FC_VPU_OK) {
            ctrl->hw_version = hwv;
            tb376fc_iris_vpu_hw_version = hwv;
        }
        ctrl->fw_booted = true;
        tb376fc_iris_vpu_fw_booted = 1u;

        /* Send HFI_CMD_INIT + UBWC 4.0 properties and await SYS_INIT ACK */
        rc = tb376fc_iris_vpu_hfi_build_sys_init(
            gVpuTxPkt, sizeof(gVpuTxPkt), ctrl->rings.next_header_id++, &ctrl->rings.next_packet_id);
        if (rc != TB376FC_VPU_OK) goto fail;
        rc = pushAndDoorbell(ctrl, gVpuTxPkt);
        if (rc != TB376FC_VPU_OK) goto fail;

        Tb376fcVpuHfiParsedMsg rsp;
        rc = pollMsgQueue(ctrl, 2000u, &rsp);
        if (rc != TB376FC_VPU_OK) goto fail;
        if (rsp.has_error) { rc = TB376FC_VPU_ERR_HW_ERROR; goto fail; }
    }

    ctrl->sys_inited = true;
    ctrl->dma_quiesce_required = false;
    ctrl->stuck_out_iova = 0ull;
    ctrl->stuck_out_bytes = 0u;
    ctrl->stuck_nal_iova = 0ull;
    ctrl->stuck_nal_bytes = 0u;
    ctrl->last_status = TB376FC_VPU_OK;
    tb376fc_iris_vpu_status = TB376FC_VPU_OK;
    return TB376FC_VPU_OK;

fail:
    /* Ordered rollback: halt Xtensa via PAS_SHUTDOWN(9) before collapsing VideoCC or unmapping UC IOVA. */
    if (pasAuthed && ctrl->smc.allow_mutating && ctrl->smc.pas_shutdown) {
        (void)ctrl->smc.pas_shutdown(ctrl->smc.ctx, TB376FC_VPU_PAS_ID);
    }
    if (ctrl->powered_on && ctrl->mmio.allow_writes) {
        (void)tb376fc_iris_vpu_power_down_videocc(&ctrl->mmio);
    }
    if (ucHwMapped && ctrl->mmio.smmu_hw_unmap) {
        (void)ctrl->mmio.smmu_hw_unmap(
            ctrl->mmio.ctx, ctrl->smmu_cmdq.bank, ucIova, alignUpU32(static_cast<uint32_t>(uc_bytes), 4096u));
    }
    if (ucMapped) {
        (void)tb376fc_iris_vpu_smmu_unmap(&ctrl->smmu_cmdq, ucIova, uc_bytes);
    }
    ctrl->sys_inited = false;
    ctrl->fw_booted = false;
    ctrl->powered_on = false;
    tb376fc_iris_vpu_fw_booted = 0u;
    ctrl->last_status = rc;
    return rc;
}

}  // extern "C"

static uint32_t drainMsgAndDbgQueues(Tb376fcVpuController *ctrl, uint32_t maxPkts);
static int sendSessionCmdWithFlags(
    Tb376fcVpuController *ctrl, uint32_t session_id, uint32_t cmd_type, uint32_t flags, uint32_t port);
static int waitForSessionCmdAck(
    Tb376fcVpuController *ctrl, uint32_t sessionId, uint32_t expectType, uint32_t expectPort, uint32_t maxPolls);

extern "C" {

int tb376fc_iris_vpu_ctrl_create_session(
    Tb376fcVpuController *ctrl,
    uint32_t owner_client_id,
    const Tb376fcVpuSessionConfig *cfg,
    Tb376fcVpuSessionInfo *out_info) {
    if (!ctrl || !cfg || !out_info) return TB376FC_VPU_ERR_ARG;
    if (!ctrl->sys_inited) return TB376FC_VPU_ERR_STATE;
    if (cfg->codec != TB376FC_VPU_CODEC_H264 && cfg->codec != TB376FC_VPU_CODEC_HEVC &&
        cfg->codec != TB376FC_VPU_CODEC_VP9 && cfg->codec != TB376FC_VPU_CODEC_AV1) {
        return TB376FC_VPU_ERR_FORMAT;
    }
    Tb376fcVpu420vLayout lay;
    int rc = tb376fc_iris_vpu_calc_420v_layout(cfg->width, cfg->height, cfg->color_format, &lay);
    if (rc != TB376FC_VPU_OK) return rc;

    /* When per-session scratch callbacks are registered, allow up to TB376FC_VPU_MAX_SESSIONS
     * concurrent hardware sessions (each owning an isolated 10 MiB scratch IOVA). Otherwise keep
     * the single-active-session guard protecting the shared legacy ctrl->scratch_iova window. */
    Tb376fcVpuSession *slot = nullptr;
    if (gVpuScratchOps.acquire_scratch == nullptr) {
        for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
            if (ctrl->sessions[i].active) {
                return TB376FC_VPU_ERR_BUSY;
            }
        }
        slot = &ctrl->sessions[0];
    } else {
        for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
            if (!ctrl->sessions[i].active) {
                slot = &ctrl->sessions[i];
                break;
            }
        }
        if (!slot) {
            return TB376FC_VPU_ERR_BUSY;
        }
    }

    const uint32_t sid = ctrl->next_session_id++;
    if (ctrl->next_session_id == 0u) ctrl->next_session_id = 1u;

    /* 1. SESSION_OPEN (exact msm_video.ko: header.sid=0, payload=sid u32, flags=0x3) */
    ctrl->last_fail_step = 1u;
    rc = tb376fc_iris_vpu_hfi_build_session_open(
        gVpuTxPkt, sizeof(gVpuTxPkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++);
    if (rc != TB376FC_VPU_OK) return rc;
    rc = pushAndDoorbell(ctrl, gVpuTxPkt);
    if (rc != TB376FC_VPU_OK) return rc;
    Tb376fcVpuHfiParsedMsg rsp;
    rc = pollMsgQueue(ctrl, 4000u, &rsp);
    if (rc != TB376FC_VPU_OK || rsp.has_error) return (rc != TB376FC_VPU_OK) ? rc : TB376FC_VPU_ERR_SESSION;

    /* Register slot once FW opens sid so any failure in Steps 2..8 closes the FW session
     * via drain_destroy_session() and keeps CB12 scratch mapped if CLOSE ACK fails. */
    vpuZero(slot, sizeof(*slot));
    slot->active = true;
    slot->session_id = sid;
    slot->owner_client_id = owner_client_id;

    auto abortOpenSession = [&](int errRc) -> int {
        const uint8_t savedStep = ctrl->last_fail_step;
        (void)tb376fc_iris_vpu_ctrl_drain_destroy_session(ctrl, sid);
        ctrl->last_fail_step = savedStep;
        return errRc;
    };

    /* 2. Session & Tuna v4l2 properties (exact instance_cap_data_tuna_v0 + msm_vdec_streamon_input!) */
    ctrl->last_fail_step = 2u;
    const uint32_t workMode = (cfg->work_mode == TB376FC_VPU_WORK_MODE_1STAGE) ?
                              TB376FC_VPU_WORK_MODE_1STAGE : TB376FC_VPU_WORK_MODE_2STAGE;
    const uint32_t packedRes = (cfg->width << 16) | (cfg->height & 0xffffu);
    struct SessProp { uint32_t prop; uint32_t pinfo; uint32_t port; uint32_t val; };
    const SessProp inProps[9] = {
        {TB376FC_VPU_HFI_PROP_CODEC,           TB376FC_VPU_HFI_PAYLOAD_U32_ENUM, TB376FC_VPU_HFI_PORT_NONE,      cfg->codec},
        {TB376FC_VPU_HFI_PROP_DEC_DEFAULT_HDR, TB376FC_VPU_HFI_PAYLOAD_U32,      TB376FC_VPU_HFI_PORT_BITSTREAM, 0u},
        {TB376FC_VPU_HFI_PROP_WORK_MODE,       TB376FC_VPU_HFI_PAYLOAD_U32,      TB376FC_VPU_HFI_PORT_NONE,      workMode},
        {TB376FC_VPU_HFI_PROP_WORK_ROUTE,      TB376FC_VPU_HFI_PAYLOAD_U32,      TB376FC_VPU_HFI_PORT_NONE,      2u},
        {TB376FC_VPU_HFI_PROP_PRIORITY,        TB376FC_VPU_HFI_PAYLOAD_U32,      TB376FC_VPU_HFI_PORT_NONE,      4u},
        {TB376FC_VPU_HFI_PROP_BUF_HOST_MAX_CNT,TB376FC_VPU_HFI_PAYLOAD_U32,      TB376FC_VPU_HFI_PORT_BITSTREAM, 64u},
        {TB376FC_VPU_HFI_PROP_BUF_HOST_MAX_CNT,TB376FC_VPU_HFI_PAYLOAD_U32,      TB376FC_VPU_HFI_PORT_RAW,       64u},
        {TB376FC_VPU_HFI_PROP_CONCEAL_COLOR_8B,TB376FC_VPU_HFI_PAYLOAD_U32,      TB376FC_VPU_HFI_PORT_BITSTREAM, UINT32_C(0x08020010)},
        {TB376FC_VPU_HFI_PROP_RAP_FRAME,       TB376FC_VPU_HFI_PAYLOAD_U32,      TB376FC_VPU_HFI_PORT_BITSTREAM, 1u},
    };
    for (uint32_t i = 0u; i < 9u; ++i) {
        rc = tb376fc_iris_vpu_hfi_build_session_prop_u32(
            gVpuTxPkt, sizeof(gVpuTxPkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
            inProps[i].prop, inProps[i].pinfo, inProps[i].port, inProps[i].val);
        if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
        rc = pushAndDoorbell(ctrl, gVpuTxPkt);
        if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    }
    rc = drainAsyncErrors(ctrl, 50u);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);

    /* 3. Queue Iris 3.3 input internal buffers in exact msm_vdec_queue_input_internal_buffers order:
     *    BIN, COMV (+ COMV_BUF_COUNT right before), NON_COMV, LINE, PERSIST — ALL 5 on PORT_BITSTREAM (1)!
     *    (Verified get_hfi_port_from_buffer_type .rodata+0x1d250[14] == 1 for PERSIST!) */
    ctrl->last_fail_step = 3u;
    uint64_t sessScratchIova = 0ull;
    if (gVpuScratchOps.acquire_scratch != nullptr) {
        rc = gVpuScratchOps.acquire_scratch(
            gVpuScratchOps.ctx, sid, TB376FC_VPU_SCRATCH_MIN_BYTES, &sessScratchIova);
        if (rc != TB376FC_VPU_OK || sessScratchIova == 0ull) {
            return abortOpenSession((rc != TB376FC_VPU_OK) ? rc : TB376FC_VPU_ERR_NOMEM);
        }
        slot->scratch_iova = sessScratchIova;
    } else if (ctrl->scratch_pa != 0ull && ctrl->scratch_bytes >= TB376FC_VPU_SCRATCH_MIN_BYTES) {
        if (ctrl->scratch_iova == 0ull) {
            uint64_t scIova = 0ull;
            rc = tb376fc_iris_vpu_smmu_map(
                &ctrl->smmu_cmdq, ctrl->scratch_pa, TB376FC_VPU_SCRATCH_MIN_BYTES, 1u, &scIova);
            if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
            if (ctrl->mmio.smmu_hw_map &&
                ctrl->mmio.smmu_hw_map(ctrl->mmio.ctx, ctrl->smmu_cmdq.bank, scIova, ctrl->scratch_pa,
                                       TB376FC_VPU_SCRATCH_MIN_BYTES, 1u) != 0) {
                (void)tb376fc_iris_vpu_smmu_unmap(&ctrl->smmu_cmdq, scIova, TB376FC_VPU_SCRATCH_MIN_BYTES);
                return abortOpenSession(TB376FC_VPU_ERR_SMMU);
            }
            ctrl->scratch_iova = scIova;
        }
        sessScratchIova = ctrl->scratch_iova;
        slot->scratch_iova = sessScratchIova;
    }
    if (sessScratchIova != 0ull) {
        struct IntBufSpec { uint32_t type; uint32_t port; uint32_t off; uint32_t sz; };
        const IntBufSpec ibufs[5] = {
            {TB376FC_VPU_HFI_BUF_BIN,      TB376FC_VPU_HFI_PORT_BITSTREAM, UINT32_C(0x200000), UINT32_C(0x600000)}, /* 6 MiB */
            {TB376FC_VPU_HFI_BUF_COMV,     TB376FC_VPU_HFI_PORT_BITSTREAM, UINT32_C(0x800000), UINT32_C(0x100000)}, /* 1 MiB */
            {TB376FC_VPU_HFI_BUF_NON_COMV, TB376FC_VPU_HFI_PORT_BITSTREAM, UINT32_C(0x900000), UINT32_C(0x080000)}, /* 512 KiB */
            {TB376FC_VPU_HFI_BUF_LINE,     TB376FC_VPU_HFI_PORT_BITSTREAM, UINT32_C(0x980000), UINT32_C(0x080000)}, /* 512 KiB */
            {TB376FC_VPU_HFI_BUF_PERSIST,  TB376FC_VPU_HFI_PORT_BITSTREAM, UINT32_C(0x000000), UINT32_C(0x200000)}, /* 2 MiB */
        };
        for (uint32_t i = 0u; i < 5u; ++i) {
            if (ibufs[i].type == TB376FC_VPU_HFI_BUF_COMV) {
                rc = tb376fc_iris_vpu_hfi_build_session_prop_u32(
                    gVpuTxPkt, sizeof(gVpuTxPkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
                    TB376FC_VPU_HFI_PROP_COMV_BUF_COUNT, TB376FC_VPU_HFI_PAYLOAD_U32,
                    TB376FC_VPU_HFI_PORT_BITSTREAM, 4u);
                if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
                rc = pushAndDoorbell(ctrl, gVpuTxPkt);
                if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
            }
            Tb376fcVpuHfiBuffer ib;
            vpuZero(&ib, sizeof(ib));
            ib.type = ibufs[i].type;
            ib.index = 0u;
            ib.base_address = sessScratchIova + ibufs[i].off;
            ib.buffer_size = ibufs[i].sz;
            ib.flags = TB376FC_VPU_HFI_BUF_FLAG_CB_NON_SECURE;
            rc = tb376fc_iris_vpu_hfi_build_buffer(
                gVpuTxPkt, sizeof(gVpuTxPkt), sid, ctrl->rings.next_header_id++,
                ctrl->rings.next_packet_id++, ibufs[i].port, &ib);
            if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
            rc = pushAndDoorbell(ctrl, gVpuTxPkt);
            if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
        }
        rc = drainAsyncErrors(ctrl, 50u);
        if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    }

    /* 4. Exact msm_vdec_subscribe_input_port_settings_change (SUBSCRIBE_MODE mode=1 + ALL 9 initial PSC props)
     *    + msm_vdec_subscribe_property(0) (SUBSCRIBE_MODE mode=2 on PORT_BITSTREAM)! */
    ctrl->last_fail_step = 4u;
    rc = tb376fc_iris_vpu_hfi_build_subscribe_mode(
        gVpuTxPkt, sizeof(gVpuTxPkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
        TB376FC_VPU_HFI_PORT_BITSTREAM, 1u);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pushAndDoorbell(ctrl, gVpuTxPkt);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pollMsgQueue(ctrl, 4000u, &rsp);
    if (rc != TB376FC_VPU_OK || rsp.has_error) return abortOpenSession((rc != TB376FC_VPU_OK) ? rc : TB376FC_VPU_ERR_SESSION);

    rc = tb376fc_iris_vpu_hfi_build_session_prop_u32(
        gVpuTxPkt, sizeof(gVpuTxPkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
        TB376FC_VPU_HFI_PROP_BITSTREAM_RES, TB376FC_VPU_HFI_PAYLOAD_U32, TB376FC_VPU_HFI_PORT_BITSTREAM, packedRes);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pushAndDoorbell(ctrl, gVpuTxPkt);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);

    rc = tb376fc_iris_vpu_hfi_build_session_prop_u32x2(
        gVpuTxPkt, sizeof(gVpuTxPkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
        TB376FC_VPU_HFI_PROP_CROP_OFFSETS, TB376FC_VPU_HFI_PAYLOAD_64_PACKED,
        TB376FC_VPU_HFI_PORT_BITSTREAM, 0u, packedRes);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pushAndDoorbell(ctrl, gVpuTxPkt);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);

    uint32_t hfiProfile = TB376FC_VPU_HFI_H264_PROFILE_HIGH;
    uint32_t hfiLevel = TB376FC_VPU_HFI_H264_LEVEL_6;
    uint32_t hfiTier = 0u;
    bool sendTier = false;
    rc = tb376fc_iris_vpu_resolve_hfi_profile_level(
        cfg->codec, cfg->reserved, &hfiProfile, &hfiLevel, &hfiTier, &sendTier);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);

    const SessProp pscInitProps[7] = {
        {TB376FC_VPU_HFI_PROP_FW_MIN_COUNT,     TB376FC_VPU_HFI_PAYLOAD_U32,       TB376FC_VPU_HFI_PORT_BITSTREAM, 1u},
        {TB376FC_VPU_HFI_PROP_BUF_COUNT_ACTUAL, TB376FC_VPU_HFI_PAYLOAD_U32,       TB376FC_VPU_HFI_PORT_BITSTREAM, 4u},
        {TB376FC_VPU_HFI_PROP_PSC_128,          TB376FC_VPU_HFI_PAYLOAD_U32,       TB376FC_VPU_HFI_PORT_BITSTREAM, 1u},
        {TB376FC_VPU_HFI_PROP_PROFILE,          TB376FC_VPU_HFI_PAYLOAD_U32_ENUM,  TB376FC_VPU_HFI_PORT_BITSTREAM, hfiProfile},
        {TB376FC_VPU_HFI_PROP_LEVEL,            TB376FC_VPU_HFI_PAYLOAD_U32_ENUM,  TB376FC_VPU_HFI_PORT_BITSTREAM, hfiLevel},
        {TB376FC_VPU_HFI_PROP_PSC_155,          TB376FC_VPU_HFI_PAYLOAD_32_PACKED, TB376FC_VPU_HFI_PORT_BITSTREAM, UINT32_C(0x35020202)},
        {TB376FC_VPU_HFI_PROP_PSC_127,          TB376FC_VPU_HFI_PAYLOAD_U32,       TB376FC_VPU_HFI_PORT_BITSTREAM, 0u},
    };
    for (uint32_t i = 0u; i < 7u; ++i) {
        rc = tb376fc_iris_vpu_hfi_build_session_prop_u32(
            gVpuTxPkt, sizeof(gVpuTxPkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
            pscInitProps[i].prop, pscInitProps[i].pinfo, pscInitProps[i].port, pscInitProps[i].val);
        if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
        rc = pushAndDoorbell(ctrl, gVpuTxPkt);
        if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    }
    if (sendTier) {
        rc = tb376fc_iris_vpu_hfi_build_session_prop_u32(
            gVpuTxPkt, sizeof(gVpuTxPkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
            TB376FC_VPU_HFI_PROP_TIER, TB376FC_VPU_HFI_PAYLOAD_U32_ENUM,
            TB376FC_VPU_HFI_PORT_BITSTREAM, hfiTier);
        if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
        rc = pushAndDoorbell(ctrl, gVpuTxPkt);
        if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    }

    rc = tb376fc_iris_vpu_hfi_build_subscribe_mode(
        gVpuTxPkt, sizeof(gVpuTxPkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
        TB376FC_VPU_HFI_PORT_BITSTREAM, 2u);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pushAndDoorbell(ctrl, gVpuTxPkt);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pollMsgQueue(ctrl, 4000u, &rsp);
    if (rc != TB376FC_VPU_OK || rsp.has_error) return abortOpenSession((rc != TB376FC_VPU_OK) ? rc : TB376FC_VPU_ERR_SESSION);

    rc = drainAsyncErrors(ctrl, 20u);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);

    /* 5. START PORT_BITSTREAM (exact msm_vdec_streamon_input completion!) */
    ctrl->last_fail_step = 5u;
    rc = tb376fc_iris_vpu_hfi_build_session_cmd(
        gVpuTxPkt, sizeof(gVpuTxPkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
        TB376FC_VPU_HFI_CMD_START, TB376FC_VPU_HFI_PORT_BITSTREAM);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pushAndDoorbell(ctrl, gVpuTxPkt);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pollMsgQueue(ctrl, 4000u, &rsp);
    if (rc != TB376FC_VPU_OK || rsp.has_error) return abortOpenSession((rc != TB376FC_VPU_OK) ? rc : TB376FC_VPU_ERR_SESSION);

    /* 6. Output port properties + SUBSCRIBE_MODE + DELIVERY_MODE (exact msm_vdec_streamon_output 0x22df0..0x23418)! */
    ctrl->last_fail_step = 6u;
    rc = tb376fc_iris_vpu_hfi_build_session_prop_u32(
        gVpuTxPkt, sizeof(gVpuTxPkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
        TB376FC_VPU_HFI_PROP_COLOR_FORMAT, TB376FC_VPU_HFI_PAYLOAD_U32, TB376FC_VPU_HFI_PORT_RAW, cfg->color_format);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pushAndDoorbell(ctrl, gVpuTxPkt);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);

    if (cfg->color_format == TB376FC_VPU_COLOR_NV12_LINEAR) {
        const uint32_t yStrideScan  = (lay.y_stride << 16) | (lay.y_scanlines & 0xffffu);
        const uint32_t uvStrideScan = (lay.uv_stride << 16) | ((lay.y_scanlines >> 1) & 0xffffu);
        rc = tb376fc_iris_vpu_hfi_build_session_prop_u32x2(
            gVpuTxPkt, sizeof(gVpuTxPkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
            TB376FC_VPU_HFI_PROP_LINEAR_STRIDE, TB376FC_VPU_HFI_PAYLOAD_U64,
            TB376FC_VPU_HFI_PORT_RAW, yStrideScan, uvStrideScan);
        if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
        rc = pushAndDoorbell(ctrl, gVpuTxPkt);
        if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    }
    rc = tb376fc_iris_vpu_hfi_build_subscribe_mode(
        gVpuTxPkt, sizeof(gVpuTxPkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
        TB376FC_VPU_HFI_PORT_RAW, 2u);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pushAndDoorbell(ctrl, gVpuTxPkt);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pollMsgQueue(ctrl, 4000u, &rsp);
    if (rc != TB376FC_VPU_OK || rsp.has_error) return abortOpenSession((rc != TB376FC_VPU_OK) ? rc : TB376FC_VPU_ERR_SESSION);

    /* Exact msm_vdec_set_delivery_mode_property (0x238b4..0x239a4): 0x0100000a, flags=0x3, U32_ARRAY, [2] */
    rc = tb376fc_iris_vpu_hfi_hdr_init(gVpuTxPkt, sizeof(gVpuTxPkt), sid, ctrl->rings.next_header_id++);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    {
        const uint32_t delMode = 2u;
        rc = tb376fc_iris_vpu_hfi_pkt_append(
            gVpuTxPkt, sizeof(gVpuTxPkt), TB376FC_VPU_HFI_CMD_DELIVERY_MODE,
            TB376FC_VPU_HFI_FLAG_HOST_SESS_CMD, TB376FC_VPU_HFI_PAYLOAD_U32_ARRAY,
            TB376FC_VPU_HFI_PORT_RAW, ctrl->rings.next_packet_id++, &delMode, sizeof(delMode));
        if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    }
    rc = pushAndDoorbell(ctrl, gVpuTxPkt);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pollMsgQueue(ctrl, 4000u, &rsp);
    if (rc != TB376FC_VPU_OK || rsp.has_error) return abortOpenSession((rc != TB376FC_VPU_OK) ? rc : TB376FC_VPU_ERR_SESSION);
    rc = drainAsyncErrors(ctrl, 20u);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);

    /* 7. START PORT_RAW (MUST run BEFORE queuing DPB buffers — exact msm_vdec_streamon_output 0x23418!) */
    ctrl->last_fail_step = 7u;
    rc = tb376fc_iris_vpu_hfi_build_session_cmd(
        gVpuTxPkt, sizeof(gVpuTxPkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
        TB376FC_VPU_HFI_CMD_START, TB376FC_VPU_HFI_PORT_RAW);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pushAndDoorbell(ctrl, gVpuTxPkt);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pollMsgQueue(ctrl, 4000u, &rsp);
    if (rc != TB376FC_VPU_OK || rsp.has_error) return abortOpenSession((rc != TB376FC_VPU_OK) ? rc : TB376FC_VPU_ERR_SESSION);

    /* 8. Linear NV12 DPB internal buffers AFTER START(PORT_RAW) (exact msm_vdec_streamon_output 0x2342c!):
     *    size each DPB slot dynamically from UBWC NV12 geometry (512 KiB .. 20 MiB)
     *    supporting 128x128 selftest, 1080p, and 4K 8-bit NV12 decode without a static 2 MiB cap. */
    ctrl->last_fail_step = 8u;
    uint32_t createdDpbBytes = 0u;
    uint32_t createdDpbNextBase = 0u;
    if (cfg->color_format == TB376FC_VPU_COLOR_NV12_LINEAR) {
        Tb376fcVpu420vLayout dpbLay;
        rc = tb376fc_iris_vpu_calc_420v_layout(
            cfg->width, cfg->height, TB376FC_VPU_COLOR_NV12_UBWC, &dpbLay);
        if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
        const uint32_t dpbSlotBytes = tb376fc_vpu_calc_dpb_slot_bytes(
            cfg->width, cfg->height, dpbLay.total_bytes);
        if (dpbSlotBytes == 0u) return abortOpenSession(TB376FC_VPU_ERR_BOUNDS);

        if (gVpuDpbOps.acquire_dpb != nullptr) {
            Tb376fcVpuDpbSlot dpbSlots[TB376FC_VPU_DPB_SLOT_COUNT];
            vpuZero(dpbSlots, sizeof(dpbSlots));
            rc = gVpuDpbOps.acquire_dpb(
                gVpuDpbOps.ctx, sid, TB376FC_VPU_DPB_SLOT_COUNT, dpbSlotBytes, dpbSlots);
            if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
            rc = queueDpbSlots(ctrl, sid, 0u, dpbSlots, TB376FC_VPU_DPB_SLOT_COUNT);
            if (rc == TB376FC_VPU_OK) rc = drainAsyncErrors(ctrl, 50u);
            if (rc != TB376FC_VPU_OK) {
                /* Close session before releasing DPB so FW never touches freed DPB pages. */
                return abortOpenSession(rc);
            }
            createdDpbBytes = dpbSlotBytes;
            createdDpbNextBase = TB376FC_VPU_DPB_SLOT_COUNT;
        } else if (ctrl->scratch_pa != 0ull && ctrl->scratch_bytes >= TB376FC_VPU_SCRATCH_WITH_DPB_BYTES) {
            if (dpbSlotBytes > TB376FC_VPU_DPB_MIN_SLOT_BYTES) {
                return abortOpenSession(TB376FC_VPU_ERR_NOMEM);
            }
            const uint64_t dpbPa = ctrl->scratch_pa + TB376FC_VPU_SCRATCH_MIN_BYTES;
            const uint32_t dpbPoolBytes = UINT32_C(0x200000); /* 2 MiB = 4 x 512 KiB legacy fallback */
            if (ctrl->dpb_iova == 0ull) {
                uint64_t dIova = 0ull;
                rc = tb376fc_iris_vpu_smmu_map(&ctrl->smmu_pixel, dpbPa, dpbPoolBytes, 1u, &dIova);
                if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
                if (ctrl->mmio.smmu_hw_map &&
                    ctrl->mmio.smmu_hw_map(ctrl->mmio.ctx, ctrl->smmu_pixel.bank, dIova, dpbPa,
                                           dpbPoolBytes, 1u) != 0) {
                    (void)tb376fc_iris_vpu_smmu_unmap(&ctrl->smmu_pixel, dIova, dpbPoolBytes);
                    return abortOpenSession(TB376FC_VPU_ERR_SMMU);
                }
                ctrl->dpb_iova = dIova;
            }
            Tb376fcVpuDpbSlot legacySlots[TB376FC_VPU_DPB_SLOT_COUNT];
            for (uint32_t d = 0u; d < TB376FC_VPU_DPB_SLOT_COUNT; ++d) {
                legacySlots[d].iova = ctrl->dpb_iova + static_cast<uint64_t>(d) * TB376FC_VPU_DPB_MIN_SLOT_BYTES;
                legacySlots[d].bytes = TB376FC_VPU_DPB_MIN_SLOT_BYTES;
                legacySlots[d].reserved = 0u;
            }
            rc = queueDpbSlots(ctrl, sid, 0u, legacySlots, TB376FC_VPU_DPB_SLOT_COUNT);
            if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
            rc = drainAsyncErrors(ctrl, 50u);
            if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
            createdDpbBytes = TB376FC_VPU_DPB_MIN_SLOT_BYTES;
            createdDpbNextBase = TB376FC_VPU_DPB_SLOT_COUNT;
        }
    }
    ctrl->last_fail_step = 0u;

    vpuZero(slot, sizeof(*slot));
    slot->active = true;
    slot->session_id = sid;
    slot->owner_client_id = owner_client_id;
    slot->codec = cfg->codec;
    slot->width = cfg->width;
    slot->height = cfg->height;
    slot->color_format = cfg->color_format;
    slot->work_mode = workMode;
    slot->min_out_bufs = 4u;
    slot->dpb_next_base_index = createdDpbNextBase;
    slot->dpb_slot_bytes = createdDpbBytes;
    slot->profile_flags = cfg->reserved;
    slot->scratch_iova = sessScratchIova;
    slot->started = true;
    vpuCopy(&slot->layout, &lay, sizeof(lay));

    vpuZero(out_info, sizeof(*out_info));
    out_info->session_id = sid;
    out_info->codec = cfg->codec;
    out_info->width = lay.width;
    out_info->height = lay.height;
    out_info->color_format = lay.color_format;
    out_info->y_stride = lay.y_stride;
    out_info->y_scanlines = lay.y_scanlines;
    out_info->uv_stride = lay.uv_stride;
    out_info->uv_scanlines = lay.uv_scanlines;
    out_info->min_out_bufs = slot->min_out_bufs;
    out_info->y_offset = lay.y_offset;
    out_info->uv_offset = lay.uv_offset;
    out_info->total_bytes = lay.total_bytes;
    return TB376FC_VPU_OK;
}

int tb376fc_iris_vpu_ctrl_decode_frame(
    Tb376fcVpuController *ctrl,
    uint32_t session_id,
    const uint8_t *nal_va,
    uint64_t nal_pa,
    uint32_t nal_bytes,
    uint8_t *out_va,
    uint64_t out_pa,
    uint32_t out_bytes,
    uint64_t pts_ns,
    uint32_t in_flags,
    Tb376fcVpuDecodeResult *out_res) {
    if (!ctrl || !nal_va || !out_va || !out_res || nal_bytes == 0u) return TB376FC_VPU_ERR_ARG;
    vpuZero(out_res, sizeof(*out_res));
    Tb376fcVpuSession *sess = findSession(ctrl, session_id);
    if (!sess || !sess->started) return TB376FC_VPU_ERR_SESSION;
    if (out_bytes < sess->layout.total_bytes) return TB376FC_VPU_ERR_BOUNDS;

    if (sess->codec == TB376FC_VPU_CODEC_H264 || sess->codec == TB376FC_VPU_CODEC_HEVC) {
        int vrc = tb376fc_iris_vpu_validate_annexb(sess->codec, nal_va, nal_bytes, nullptr, nullptr);
        if (vrc != TB376FC_VPU_OK) return vrc;
    }

    uint64_t nalIova = 0ull, outIova = 0ull;
    int rc = tb376fc_iris_vpu_smmu_map(&ctrl->smmu_cmdq, nal_pa, nal_bytes, 3u, &nalIova);
    if (rc != TB376FC_VPU_OK) return rc;
    rc = tb376fc_iris_vpu_smmu_map(&ctrl->smmu_pixel, out_pa, out_bytes, 1u, &outIova);
    if (rc != TB376FC_VPU_OK) {
        (void)tb376fc_iris_vpu_smmu_unmap(&ctrl->smmu_cmdq, nalIova, nal_bytes);
        return rc;
    }
    if (ctrl->mmio.smmu_hw_map) {
        const uint32_t nalAligned = alignUpU32(nal_bytes, 4096u);
        const uint32_t outAligned = alignUpU32(out_bytes, 4096u);
        /* CB12 binds BOTH SID 0x1940 (CMDQ/BS) and SID 0x1947 (PIXEL) to one shared page table;
         * map disjoint nalIova and outIova once each! */
        if (ctrl->mmio.smmu_hw_map(ctrl->mmio.ctx, ctrl->smmu_cmdq.bank, nalIova, nal_pa, nalAligned, 3u) != 0 ||
            ctrl->mmio.smmu_hw_map(ctrl->mmio.ctx, ctrl->smmu_pixel.bank, outIova, out_pa, outAligned, 1u) != 0) {
            if (ctrl->mmio.smmu_hw_unmap) {
                (void)ctrl->mmio.smmu_hw_unmap(ctrl->mmio.ctx, ctrl->smmu_pixel.bank, outIova, outAligned);
                (void)ctrl->mmio.smmu_hw_unmap(ctrl->mmio.ctx, ctrl->smmu_cmdq.bank, nalIova, nalAligned);
            }
            (void)tb376fc_iris_vpu_smmu_unmap(&ctrl->smmu_pixel, outIova, out_bytes);
            (void)tb376fc_iris_vpu_smmu_unmap(&ctrl->smmu_cmdq, nalIova, nal_bytes);
            return TB376FC_VPU_ERR_SMMU;
        }
    }

    mmioClean(&ctrl->mmio, const_cast<uint8_t *>(nal_va), nal_pa, alignUpU32(nal_bytes, 4096u));
    mmioClean(&ctrl->mmio, out_va, out_pa, out_bytes);
    mmioDsb(&ctrl->mmio);

    const uint32_t idx = sess->buf_index_seq++;
    Tb376fcVpuHfiBuffer inBuf, rawBuf;
    vpuZero(&inBuf, sizeof(inBuf));
    inBuf.type = TB376FC_VPU_HFI_BUF_BITSTREAM;
    inBuf.index = idx;
    inBuf.base_address = nalIova;
    inBuf.buffer_size = alignUpU32(nal_bytes, 256u); /* exact get_hfi_buffer 0x201bc */
    inBuf.data_size = nal_bytes;
    inBuf.timestamp = pts_ns;
    /* Exact msm_video.ko: NEVER tag a non-empty bitstream buffer with WIRE_EOS (0x10) before HFI_CMD_DRAIN! */
    inBuf.flags = TB376FC_VPU_HFI_BUF_FLAG_CB_NON_SECURE;

    vpuZero(&rawBuf, sizeof(rawBuf));
    rawBuf.type = TB376FC_VPU_HFI_BUF_RAW;
    rawBuf.index = idx;
    rawBuf.base_address = outIova;
    rawBuf.buffer_size = out_bytes;
    rawBuf.timestamp = pts_ns;
    rawBuf.flags = TB376FC_VPU_HFI_BUF_FLAG_CB_NON_SEC_PXL;

    rc = tb376fc_iris_vpu_hfi_build_buffer(
        gVpuTxPkt, sizeof(gVpuTxPkt), session_id, ctrl->rings.next_header_id++,
        ctrl->rings.next_packet_id++, TB376FC_VPU_HFI_PORT_RAW, &rawBuf);
    if (rc == TB376FC_VPU_OK) rc = pushAndDoorbell(ctrl, gVpuTxPkt);
    if (rc == TB376FC_VPU_OK) {
        rc = tb376fc_iris_vpu_hfi_build_buffer(
            gVpuTxPkt, sizeof(gVpuTxPkt), session_id, ctrl->rings.next_header_id++,
            ctrl->rings.next_packet_id++, TB376FC_VPU_HFI_PORT_BITSTREAM, &inBuf);
    }
    if (rc == TB376FC_VPU_OK) rc = pushAndDoorbell(ctrl, gVpuTxPkt);
    if (rc == TB376FC_VPU_OK && (in_flags & TB376FC_VPU_HFI_BUF_FLAG_EOS) != 0u) {
        /* Exact venus_hfi_session_drain (0x555e8..0x55608): flags = 0x7 (HOST_CMD_STD), port = BITSTREAM */
        if (tb376fc_iris_vpu_hfi_hdr_init(
                gVpuTxPkt, sizeof(gVpuTxPkt), session_id, ctrl->rings.next_header_id++) == TB376FC_VPU_OK &&
            tb376fc_iris_vpu_hfi_pkt_append(
                gVpuTxPkt, sizeof(gVpuTxPkt), TB376FC_VPU_HFI_CMD_DRAIN,
                TB376FC_VPU_HFI_FLAG_HOST_CMD_STD, TB376FC_VPU_HFI_PAYLOAD_NONE,
                TB376FC_VPU_HFI_PORT_BITSTREAM, ctrl->rings.next_packet_id++, nullptr, 0u) == TB376FC_VPU_OK) {
            (void)pushAndDoorbell(ctrl, gVpuTxPkt);
        }
    }

    bool gotRawDone = false;
    bool sawEmptyEosRaw = false;
    bool pscAborted = false;
    bool pscDpbGrown = false;
    uint32_t rawRequeues = 0u;
    uint32_t pscChanged = 0u;
    uint64_t written = 0ull;
    uint32_t rawOff = 0u;
    uint32_t outFlags = 0u;
    ctrl->last_raw_bytes = 0u;
    ctrl->last_raw_offset = 0u;
    ctrl->last_raw_flags = 0u;
    ctrl->last_decode_msgs = 0u;
    for (uint32_t step = 0u; rc == TB376FC_VPU_OK && step < 64u && !gotRawDone; ++step) {
        Tb376fcVpuHfiParsedMsg rsp;
        rc = pollMsgQueue(ctrl, 6000u, &rsp);
        if (rc != TB376FC_VPU_OK) break;
        ctrl->last_decode_msgs += 1u;
        if (rsp.has_error) { rc = TB376FC_VPU_ERR_HW_ERROR; break; }
        if (rsp.has_psc_event) {
            pscChanged = 1u;
            sess->psc_events += 1u;
            if (rsp.psc_width >= TB376FC_VPU_MIN_DIM && rsp.psc_height >= TB376FC_VPU_MIN_DIM) {
                const uint32_t cf = (rsp.psc_color_format != 0u) ? rsp.psc_color_format : sess->color_format;
                Tb376fcVpu420vLayout newLay;
                if (tb376fc_iris_vpu_calc_420v_layout(rsp.psc_width, rsp.psc_height, cf, &newLay) == TB376FC_VPU_OK) {
                    sess->width = rsp.psc_width;
                    sess->height = rsp.psc_height;
                    sess->color_format = cf;
                    vpuCopy(&sess->layout, &newLay, sizeof(newLay));
                }
            }
            if (rsp.psc_min_out_bufs != 0u) sess->min_out_bufs = rsp.psc_min_out_bufs;

            /* VPU-4K10B-01 Ph.1: On PSC resolution growth, allocate & queue larger DPB slots BEFORE RESUME! */
            if (sess->color_format == TB376FC_VPU_COLOR_NV12_LINEAR && gVpuDpbOps.acquire_dpb != nullptr) {
                Tb376fcVpu420vLayout newDpbLay;
                if (tb376fc_iris_vpu_calc_420v_layout(
                        sess->width, sess->height, TB376FC_VPU_COLOR_NV12_UBWC, &newDpbLay) == TB376FC_VPU_OK) {
                    const uint32_t reqDpbBytes = tb376fc_vpu_calc_dpb_slot_bytes(
                        sess->width, sess->height, newDpbLay.total_bytes);
                    if (reqDpbBytes == 0u) {
                        rc = TB376FC_VPU_ERR_BOUNDS;
                        pscAborted = true;
                        break;
                    }
                    if (tb376fc_vpu_dpb_needs_realloc(sess->dpb_slot_bytes, reqDpbBytes) != 0) {
                        const uint32_t nextBase = sess->dpb_next_base_index;
                        if (nextBase > UINT32_MAX - TB376FC_VPU_DPB_SLOT_COUNT) {
                            rc = TB376FC_VPU_ERR_BOUNDS;
                            pscAborted = true;
                            break;
                        }
                        Tb376fcVpuDpbSlot grownSlots[TB376FC_VPU_DPB_SLOT_COUNT];
                        vpuZero(grownSlots, sizeof(grownSlots));
                        const int drc = gVpuDpbOps.acquire_dpb(
                            gVpuDpbOps.ctx, session_id, TB376FC_VPU_DPB_SLOT_COUNT, reqDpbBytes, grownSlots);
                        if (drc != TB376FC_VPU_OK) {
                            rc = drc;
                            pscAborted = true;
                            break;
                        }
                        const int qrc = queueDpbSlots(
                            ctrl, session_id, nextBase, grownSlots, TB376FC_VPU_DPB_SLOT_COUNT);
                        if (qrc != TB376FC_VPU_OK) {
                            rc = qrc;
                            pscAborted = true;
                            break;
                        }
                        sess->dpb_next_base_index = nextBase + TB376FC_VPU_DPB_SLOT_COUNT;
                        sess->dpb_slot_bytes = reqDpbBytes;
                        pscDpbGrown = true;
                    }
                }
            }
            /* Prevent DMA overrun / SMMU fault if caller output buffer is smaller than new PSC layout! */
            if (out_bytes < sess->layout.total_bytes) {
                rc = TB376FC_VPU_ERR_BOUNDS;
                pscAborted = true;
                break;
            }
            /* Exact msm_vidc_process_resume (0x34218..0x34260): RESUME payload = 0x0100000c on BOTH ports! */
            const uint32_t rPorts[2] = { TB376FC_VPU_HFI_PORT_BITSTREAM, TB376FC_VPU_HFI_PORT_RAW };
            const uint32_t resReason = TB376FC_VPU_HFI_CMD_PSC_RESUME_ID;
            for (uint32_t rp = 0u; rp < 2u; ++rp) {
                if (tb376fc_iris_vpu_hfi_hdr_init(
                        gVpuTxPkt, sizeof(gVpuTxPkt), session_id, ctrl->rings.next_header_id++) == TB376FC_VPU_OK &&
                    tb376fc_iris_vpu_hfi_pkt_append(
                        gVpuTxPkt, sizeof(gVpuTxPkt), TB376FC_VPU_HFI_CMD_RESUME,
                        TB376FC_VPU_HFI_FLAG_HOST_SESS_CMD, TB376FC_VPU_HFI_PAYLOAD_U32,
                        rPorts[rp], ctrl->rings.next_packet_id++, &resReason, 4u) == TB376FC_VPU_OK) {
                    (void)pushAndDoorbell(ctrl, gVpuTxPkt);
                }
            }
        }
        if (rsp.has_buffer_done && rsp.done_buf.type == TB376FC_VPU_HFI_BUF_RAW) {
            written = rsp.done_buf.data_size;
            rawOff = rsp.done_buf.data_offset;
            outFlags = rsp.done_buf.flags;
            pts_ns = rsp.done_buf.timestamp;
            ctrl->last_raw_bytes = rsp.done_buf.data_size;
            ctrl->last_raw_offset = rsp.done_buf.data_offset;
            ctrl->last_raw_flags = rsp.done_buf.flags;
            if (rsp.done_buf.data_size > 0u) {
                gotRawDone = true;
            } else if ((rsp.done_buf.flags & TB376FC_VPU_HFI_BUF_FLAG_WIRE_EOS) != 0u) {
                sawEmptyEosRaw = true;
                break;
            } else if (rawRequeues < 2u) {
                /* Firmware flushed RAW buffer (e.g., on PSC) with data_size=0: re-queue it! */
                rawRequeues += 1u;
                rawBuf.index = sess->buf_index_seq++;
                if (tb376fc_iris_vpu_hfi_build_buffer(
                        gVpuTxPkt, sizeof(gVpuTxPkt), session_id, ctrl->rings.next_header_id++,
                        ctrl->rings.next_packet_id++, TB376FC_VPU_HFI_PORT_RAW, &rawBuf) == TB376FC_VPU_OK) {
                    (void)pushAndDoorbell(ctrl, gVpuTxPkt);
                }
            }
        }
        if (rsp.has_drain_done && !gotRawDone && sawEmptyEosRaw) {
            break;
        }
    }

    bool safeToUnmap = true;
    if (pscAborted || (!gotRawDone && !sawEmptyEosRaw)) {
        /* FW may still hold queued RAW/BITSTREAM buffers (on PSC abort, timeout, HW error, or
         * RX loop exhaustion): STOP both ports and require ACKs before unmapping live IOVAs. */
        int stopRawRc = sendSessionCmdWithFlags(
            ctrl, session_id, TB376FC_VPU_HFI_CMD_STOP,
            TB376FC_VPU_HFI_FLAG_HOST_CMD_STD, TB376FC_VPU_HFI_PORT_RAW);
        if (stopRawRc == TB376FC_VPU_OK) {
            stopRawRc = waitForSessionCmdAck(
                ctrl, session_id, TB376FC_VPU_HFI_CMD_STOP,
                TB376FC_VPU_HFI_PORT_RAW, TB376FC_VPU_TEARDOWN_STOP_POLLS);
        }
        int stopInRc = sendSessionCmdWithFlags(
            ctrl, session_id, TB376FC_VPU_HFI_CMD_STOP,
            TB376FC_VPU_HFI_FLAG_HOST_CMD_STD, TB376FC_VPU_HFI_PORT_BITSTREAM);
        if (stopInRc == TB376FC_VPU_OK) {
            stopInRc = waitForSessionCmdAck(
                ctrl, session_id, TB376FC_VPU_HFI_CMD_STOP,
                TB376FC_VPU_HFI_PORT_BITSTREAM, TB376FC_VPU_TEARDOWN_STOP_POLLS);
        }
        (void)drainMsgAndDbgQueues(ctrl, 32u);
        sess->started = false;
        if (stopRawRc != TB376FC_VPU_OK || stopInRc != TB376FC_VPU_OK) {
            /* Fail-closed: do not unmap live IOVAs while Xtensa may still DMA into them;
             * record stuck IOVAs so the caller can force-reset PAS_ID=9 + VideoCC before freeing. */
            safeToUnmap = false;
            ctrl->dma_quiesce_required = true;
            ctrl->stuck_out_iova = outIova;
            ctrl->stuck_out_bytes = out_bytes;
            ctrl->stuck_nal_iova = nalIova;
            ctrl->stuck_nal_bytes = nal_bytes;
        }
    }

    mmioInval(&ctrl->mmio, out_va, out_pa, out_bytes);
    if (safeToUnmap) {
        if (pscDpbGrown && gVpuDpbOps.release_superseded_dpb) {
            /* PSC flush & switchover complete (decoded at new res or both ports cleanly STOPPED):
             * reclaim superseded smaller DPB pools so multi-PSC growth never leaks dpbPools[]. */
            gVpuDpbOps.release_superseded_dpb(gVpuDpbOps.ctx, session_id);
        }
        if (ctrl->mmio.smmu_hw_unmap) {
            const uint32_t nalAligned = alignUpU32(nal_bytes, 4096u);
            const uint32_t outAligned = alignUpU32(out_bytes, 4096u);
            (void)ctrl->mmio.smmu_hw_unmap(ctrl->mmio.ctx, ctrl->smmu_pixel.bank, outIova, outAligned);
            (void)ctrl->mmio.smmu_hw_unmap(ctrl->mmio.ctx, ctrl->smmu_cmdq.bank, nalIova, nalAligned);
        }
        (void)tb376fc_iris_vpu_smmu_unmap(&ctrl->smmu_pixel, outIova, out_bytes);
        (void)tb376fc_iris_vpu_smmu_unmap(&ctrl->smmu_cmdq, nalIova, nal_bytes);
    }

    if (rc == TB376FC_VPU_OK && !gotRawDone) rc = TB376FC_VPU_ERR_TIMEOUT;
    if (rc == TB376FC_VPU_OK) {
        sess->frames_decoded += 1u;
        ctrl->frames_decoded_total += 1u;
        tb376fc_iris_vpu_frames_decoded = ctrl->frames_decoded_total;
        out_res->status = TB376FC_VPU_OK;
        out_res->session_id = session_id;
        out_res->width = sess->layout.width;
        out_res->height = sess->layout.height;
        out_res->y_stride = sess->layout.y_stride;
        out_res->uv_stride = sess->layout.uv_stride;
        out_res->uv_offset = sess->layout.uv_offset + rawOff;
        out_res->bytes_written = written;
        out_res->pts_ns = pts_ns;
        out_res->flags = outFlags;
        out_res->psc_changed = pscChanged;
    } else {
        out_res->status = rc;
        out_res->session_id = session_id;
        out_res->width = sess->layout.width;
        out_res->height = sess->layout.height;
        out_res->y_stride = sess->layout.y_stride;
        out_res->uv_stride = sess->layout.uv_stride;
        out_res->uv_offset = sess->layout.uv_offset;
        out_res->psc_changed = pscChanged;
    }
    return rc;
}

static uint32_t drainMsgAndDbgQueues(Tb376fcVpuController *ctrl, uint32_t maxPkts) {
    if (!ctrl || !ctrl->rings.initialized) return 0u;
    uint32_t drained = 0u;
    for (uint32_t n = 0u; n < maxPkts; ++n) {
        bool any = false;
        uint32_t got = 0u;
        if (tb376fc_iris_vpu_hfi_queue_pop(
                &ctrl->rings, TB376FC_VPU_HFI_QID_MSGQ, gVpuRxPkt, sizeof(gVpuRxPkt), &got, &ctrl->mmio) == TB376FC_VPU_OK) {
            ctrl->irq_count += 1u;
            ++drained;
            any = true;
        }
        got = 0u;
        if (tb376fc_iris_vpu_hfi_queue_pop(
                &ctrl->rings, TB376FC_VPU_HFI_QID_DBGQ, gVpuRxPkt, sizeof(gVpuRxPkt), &got, &ctrl->mmio) == TB376FC_VPU_OK) {
            ++drained;
            any = true;
        }
        if (!any) break;
    }
    return drained;
}

static int sendSessionCmdWithFlags(
    Tb376fcVpuController *ctrl, uint32_t session_id, uint32_t cmd_type, uint32_t flags, uint32_t port) {
    int rc = tb376fc_iris_vpu_hfi_hdr_init(gVpuTxPkt, sizeof(gVpuTxPkt), session_id, ctrl->rings.next_header_id++);
    if (rc != TB376FC_VPU_OK) return rc;
    rc = tb376fc_iris_vpu_hfi_pkt_append(
        gVpuTxPkt, sizeof(gVpuTxPkt), cmd_type, flags, TB376FC_VPU_HFI_PAYLOAD_NONE,
        port, ctrl->rings.next_packet_id++, nullptr, 0u);
    if (rc != TB376FC_VPU_OK) return rc;
    return pushAndDoorbell(ctrl, gVpuTxPkt);
}

static bool hfiBundleMatchesAck(
    const uint8_t *buf,
    uint32_t bufBytes,
    uint32_t expectSessionId,
    uint32_t expectType,
    uint32_t expectPort,
    bool *outFailed) {
    if (outFailed) *outFailed = false;
    if (!buf || bufBytes < sizeof(Tb376fcVpuHfiHeader)) return false;
    Tb376fcVpuHfiHeader hdr;
    vpuCopy(&hdr, buf, sizeof(hdr));
    if (hdr.size < sizeof(hdr) || hdr.size > bufBytes || (hdr.size & 3u) != 0u) return false;
    if (expectSessionId != 0u && hdr.session_id != 0u && hdr.session_id != expectSessionId) return false;
    uint32_t off = static_cast<uint32_t>(sizeof(hdr));
    for (uint32_t i = 0u; i < hdr.num_packets; ++i) {
        if (off + sizeof(Tb376fcVpuHfiPacket) > hdr.size) return false;
        Tb376fcVpuHfiPacket pkt;
        vpuCopy(&pkt, buf + off, sizeof(pkt));
        if (pkt.size < sizeof(pkt) || (pkt.size & 3u) != 0u || pkt.size > (hdr.size - off)) return false;
        if (pkt.type == expectType) {
            if (expectPort == TB376FC_VPU_HFI_PORT_NONE ||
                pkt.port == TB376FC_VPU_HFI_PORT_NONE ||
                pkt.port == expectPort) {
                if (outFailed &&
                    (pkt.flags & TB376FC_VPU_HFI_FLAG_FW_FAIL) != 0u &&
                    (pkt.flags & TB376FC_VPU_HFI_FLAG_FW_SUCCESS) == 0u) {
                    *outFailed = true;
                }
                return true;
            }
        }
        off += pkt.size;
    }
    return false;
}

static int waitForSessionCmdAck(
    Tb376fcVpuController *ctrl,
    uint32_t sessionId,
    uint32_t expectType,
    uint32_t expectPort,
    uint32_t maxPolls) {
    if (!ctrl || !ctrl->rings.initialized) return TB376FC_VPU_ERR_STATE;
    uint32_t emptyPolls = 0u;
    uint32_t poppedMsgs = 0u;
    while (poppedMsgs < 128u) {
        uint32_t got = 0u;
        const int rc = tb376fc_iris_vpu_hfi_queue_pop(
            &ctrl->rings, TB376FC_VPU_HFI_QID_MSGQ, gVpuRxPkt, sizeof(gVpuRxPkt), &got, &ctrl->mmio);
        if (rc == TB376FC_VPU_OK) {
            ctrl->irq_count += 1u;
            poppedMsgs += 1u;
            Tb376fcVpuHfiParsedMsg rsp;
            if (tb376fc_iris_vpu_hfi_parse_msg(gVpuRxPkt, got, &rsp) == TB376FC_VPU_OK) {
                ctrl->last_rsp_type = rsp.primary_type;
                ctrl->last_rsp_flags = rsp.primary_flags;
                ctrl->last_rsp_port = rsp.primary_port;
                ctrl->last_rsp_err = rsp.error_code;
                ctrl->last_rsp_pkts = rsp.num_packets;
                bool ackFailed = false;
                if (hfiBundleMatchesAck(gVpuRxPkt, got, sessionId, expectType, expectPort, &ackFailed)) {
                    return ackFailed ? TB376FC_VPU_ERR_SESSION : TB376FC_VPU_OK;
                }
            }
            continue;
        }
        if (rc != TB376FC_VPU_ERR_HFI_EMPTY) return rc;
        uint32_t dbgGot = 0u;
        (void)tb376fc_iris_vpu_hfi_queue_pop(
            &ctrl->rings, TB376FC_VPU_HFI_QID_DBGQ, gVpuRxPkt, sizeof(gVpuRxPkt), &dbgGot, &ctrl->mmio);
        if (emptyPolls >= maxPolls) {
            break;
        }
        mmioUdelay(&ctrl->mmio, TB376FC_VPU_TEARDOWN_ACK_STEP_US);
        emptyPolls += 1u;
    }
    return TB376FC_VPU_ERR_TIMEOUT;
}

int tb376fc_iris_vpu_ctrl_drain_destroy_session(
    Tb376fcVpuController *ctrl, uint32_t session_id) {
    if (!ctrl || session_id == 0u) return TB376FC_VPU_ERR_ARG;
    const int sIdx = findSessionIdx(ctrl, session_id);
    if (sIdx < 0) return TB376FC_VPU_ERR_SESSION;
    Tb376fcVpuSession *sess = &ctrl->sessions[sIdx];

    int closeRc = TB376FC_VPU_OK;
    if (ctrl->sys_inited) {
        /* Exact msm_video.ko teardown (venus_hfi_stop @ 0x552b0, venus_hfi_session_close @ 0x55138):
         *   - STOP each active port (BITSTREAM=1, RAW=2) with flags=0x7 (HOST_CMD_STD), waiting up to 50 ms each
         *   - CLOSE session (PORT_NONE=0) with flags=0x7 and confirm CLOSE ACK (up to 50 ms + 1 bounded retry drain)
         *   - NEVER release DPB or allow SMMU CB12 scratch unmap before CLOSE ACK is confirmed!
         *   - Drain all trailing MSGQ & DBGQ packets so Xtensa enters IDLE+WFI cleanly! */
        int stopInRc = sendSessionCmdWithFlags(
            ctrl, session_id, TB376FC_VPU_HFI_CMD_STOP,
            TB376FC_VPU_HFI_FLAG_HOST_CMD_STD, TB376FC_VPU_HFI_PORT_BITSTREAM);
        if (stopInRc == TB376FC_VPU_OK) {
            stopInRc = waitForSessionCmdAck(
                ctrl, session_id, TB376FC_VPU_HFI_CMD_STOP,
                TB376FC_VPU_HFI_PORT_BITSTREAM, TB376FC_VPU_TEARDOWN_STOP_POLLS);
        }

        int stopOutRc = sendSessionCmdWithFlags(
            ctrl, session_id, TB376FC_VPU_HFI_CMD_STOP,
            TB376FC_VPU_HFI_FLAG_HOST_CMD_STD, TB376FC_VPU_HFI_PORT_RAW);
        if (stopOutRc == TB376FC_VPU_OK) {
            stopOutRc = waitForSessionCmdAck(
                ctrl, session_id, TB376FC_VPU_HFI_CMD_STOP,
                TB376FC_VPU_HFI_PORT_RAW, TB376FC_VPU_TEARDOWN_STOP_POLLS);
        }

        closeRc = sendSessionCmdWithFlags(
            ctrl, session_id, TB376FC_VPU_HFI_CMD_CLOSE,
            TB376FC_VPU_HFI_FLAG_HOST_CMD_STD, TB376FC_VPU_HFI_PORT_NONE);
        if (closeRc == TB376FC_VPU_OK) {
            closeRc = waitForSessionCmdAck(
                ctrl, session_id, TB376FC_VPU_HFI_CMD_CLOSE,
                TB376FC_VPU_HFI_PORT_NONE, TB376FC_VPU_TEARDOWN_CLOSE_POLLS);
            /* One bounded retry drain if CLOSE ACK was missed (slow boot load or late STOP finish) */
            if (closeRc == TB376FC_VPU_ERR_TIMEOUT) {
                if (stopInRc == TB376FC_VPU_OK && stopOutRc == TB376FC_VPU_OK) {
                    ringDoorbell(ctrl);
                    closeRc = waitForSessionCmdAck(
                        ctrl, session_id, TB376FC_VPU_HFI_CMD_CLOSE,
                        TB376FC_VPU_HFI_PORT_NONE, TB376FC_VPU_TEARDOWN_CLOSE_POLLS);
                } else {
                    closeRc = waitForSessionCmdAck(
                        ctrl, session_id, TB376FC_VPU_HFI_CMD_CLOSE,
                        TB376FC_VPU_HFI_PORT_NONE, 200u);
                    if (closeRc != TB376FC_VPU_OK) {
                        (void)drainMsgAndDbgQueues(ctrl, 32u);
                        if (sendSessionCmdWithFlags(
                                ctrl, session_id, TB376FC_VPU_HFI_CMD_CLOSE,
                                TB376FC_VPU_HFI_FLAG_HOST_CMD_STD, TB376FC_VPU_HFI_PORT_NONE) == TB376FC_VPU_OK) {
                            closeRc = waitForSessionCmdAck(
                                ctrl, session_id, TB376FC_VPU_HFI_CMD_CLOSE,
                                TB376FC_VPU_HFI_PORT_NONE, TB376FC_VPU_TEARDOWN_CLOSE_POLLS);
                        }
                    }
                }
            } else if (closeRc == TB376FC_VPU_ERR_SESSION) {
                (void)drainMsgAndDbgQueues(ctrl, 32u);
                mmioUdelay(&ctrl->mmio, 1000u);
                if (sendSessionCmdWithFlags(
                        ctrl, session_id, TB376FC_VPU_HFI_CMD_CLOSE,
                        TB376FC_VPU_HFI_FLAG_HOST_CMD_STD, TB376FC_VPU_HFI_PORT_NONE) == TB376FC_VPU_OK) {
                    closeRc = waitForSessionCmdAck(
                        ctrl, session_id, TB376FC_VPU_HFI_CMD_CLOSE,
                        TB376FC_VPU_HFI_PORT_NONE, TB376FC_VPU_TEARDOWN_CLOSE_POLLS);
                }
            }
        }
        (void)drainMsgAndDbgQueues(ctrl, 32u);
    }

    if (closeRc != TB376FC_VPU_OK) {
        /* Fail-closed: FW did NOT confirm HFI_CMD_CLOSE — keep session active, DPB & CB12 scratch mapped! */
        ctrl->last_status = closeRc;
        return closeRc;
    }

    if (gVpuDpbOps.release_dpb) {
        gVpuDpbOps.release_dpb(gVpuDpbOps.ctx, session_id);
    }
    if (gVpuScratchOps.release_scratch) {
        gVpuScratchOps.release_scratch(gVpuScratchOps.ctx, session_id);
    }
    vpuZero(sess, sizeof(*sess));
    return TB376FC_VPU_OK;
}

int tb376fc_iris_vpu_ctrl_close_client_sessions(
    Tb376fcVpuController *ctrl,
    uint32_t owner_client_id,
    uint32_t *out_closed_count,
    bool *out_force_reset) {
    if (out_closed_count) *out_closed_count = 0u;
    if (out_force_reset) *out_force_reset = false;
    if (!ctrl) return TB376FC_VPU_ERR_ARG;

    uint32_t closedCount = 0u;
    int firstErr = TB376FC_VPU_OK;
    for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
        if (ctrl->sessions[i].active && ctrl->sessions[i].owner_client_id == owner_client_id) {
            const int drc = tb376fc_iris_vpu_ctrl_drain_destroy_session(ctrl, ctrl->sessions[i].session_id);
            if (drc == TB376FC_VPU_OK) {
                closedCount += 1u;
            } else if (firstErr == TB376FC_VPU_OK) {
                firstErr = drc;
            }
        }
    }
    if (out_closed_count) *out_closed_count = closedCount;
    if (firstErr == TB376FC_VPU_OK) {
        return TB376FC_VPU_OK;
    }

    /* Escalate failed clientClose teardown to hard PAS + VideoCC reset when no other client
     * holds an active session, preventing orphaned sessions from permanently blocking S2Idle! */
    bool otherClientLive = false;
    for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
        if (ctrl->sessions[i].active && ctrl->sessions[i].owner_client_id != owner_client_id) {
            otherClientLive = true;
            break;
        }
    }
    if (!otherClientLive) {
        const int resetRc = tb376fc_iris_vpu_ctrl_force_reset(ctrl);
        if (out_force_reset) *out_force_reset = (resetRc == TB376FC_VPU_OK);
        return resetRc;
    }
    return firstErr;
}

int tb376fc_iris_vpu_ctrl_prepare_pc_diag(
    Tb376fcVpuController *ctrl, Tb376fcVpuPcDiag *out_diag) {
    Tb376fcVpuPcDiag diag;
    vpuZero(&diag, sizeof(diag));
    if (!ctrl || !ctrl->powered_on || !ctrl->fw_booted || !ctrl->sys_inited || !ctrl->mmio.allow_writes) {
        diag.stage = 1u;
        if (out_diag) vpuCopy(out_diag, &diag, sizeof(diag));
        return TB376FC_VPU_ERR_STATE;
    }

    /* Match msm_video.ko __power_collapse (@0x5327c): flush DBGQ + unread MSGQ BEFORE __prepare_pc_iris33 */
    diag.rx_drained += drainMsgAndDbgQueues(ctrl, 32u);

    /* 1. Exact msm_video.ko __prepare_pc_iris33 (@0x12bd8) precondition:
     *    wait up to 100 ms (400 x 250 us) for HFI_CTRL_STATUS IDLE (BIT 30) + TZ_CPU_STATUS WFI (BIT 0)
     *    or already PC_READY (BIT 8) + WFI (BIT 0), draining any pending RX HFI response packets (MSGQ + DBGQ)
     *    before re-checking IDLE+WFI on every poll (handles transient cst=0x1, tz=0x0 settle under load). */
    diag.stage = 1u;
    int pre = 0;
    uint32_t ctrlSt = 0u;
    uint32_t tzSt = 0u;
    for (uint32_t i = 0u; i <= TB376FC_VPU_PC_PRECHECK_TRIES; ++i) {
        diag.rx_drained += drainMsgAndDbgQueues(ctrl, 32u);
        if (tb376fc_iris_vpu_vcodec_read32(&ctrl->mmio, TB376FC_VPU_PC_REG_CTRL_STATUS, &ctrlSt) != TB376FC_VPU_OK ||
            tb376fc_iris_vpu_vcodec_read32(&ctrl->mmio, TB376FC_VPU_PC_REG_TZ_CPU_STATUS, &tzSt) != TB376FC_VPU_OK) {
            diag.ctrl_status = ctrlSt;
            diag.tz_cpu_status = tzSt;
            if (out_diag) vpuCopy(out_diag, &diag, sizeof(diag));
            return TB376FC_VPU_ERR_MMIO;
        }
        diag.ctrl_status = ctrlSt;
        diag.tz_cpu_status = tzSt;
        if ((ctrlSt & TB376FC_VPU_PC_CTRL_ERR_MASK) != 0u) {
            if (out_diag) vpuCopy(out_diag, &diag, sizeof(diag));
            return TB376FC_VPU_ERR_HW_ERROR;
        }
        pre = tb376fc_vpu_pc_precheck(ctrlSt, tzSt);
        if (pre != 0) {
            break;
        }
        if (i < TB376FC_VPU_PC_PRECHECK_TRIES) {
            mmioUdelay(&ctrl->mmio, TB376FC_VPU_PC_POLL_STEP_US);
        }
    }
    if (pre == 2) {
        diag.stage = 0u;
        if (out_diag) vpuCopy(out_diag, &diag, sizeof(diag));
        return TB376FC_VPU_OK; /* Already PC_READY + WFI */
    }
    if (pre != 1) {
        if (out_diag) vpuCopy(out_diag, &diag, sizeof(diag));
        return TB376FC_VPU_ERR_TIMEOUT; /* Fail-closed: FW not idle/WFI */
    }

    /* 2. Build & enqueue exact 64-byte HFI_CMD_POWER_COLLAPSE (0x01000002) + doorbell */
    diag.stage = 2u;
    uint32_t pcWords[16];
    if (!tb376fc_vpu_build_sys_pc_prep_pkt(
            pcWords, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++)) {
        if (out_diag) vpuCopy(out_diag, &diag, sizeof(diag));
        return TB376FC_VPU_ERR_HFI_PROTO;
    }
    vpuCopy(gVpuTxPkt, pcWords, sizeof(pcWords));
    int rc = pushAndDoorbell(ctrl, gVpuTxPkt);
    if (rc != TB376FC_VPU_OK) {
        if (out_diag) vpuCopy(out_diag, &diag, sizeof(diag));
        return rc;
    }

    /* 3. Poll HFI_CTRL_STATUS BIT(8) (PC_READY) and TZ_CPU_STATUS BIT(0) (WFI)
     *    (250 us step, up to 200 polls = 50 ms) */
    diag.stage = 3u;
    for (uint32_t i = 0u; i < TB376FC_VPU_PC_POLL_TRIES; ++i) {
        diag.rx_drained += drainMsgAndDbgQueues(ctrl, 4u);
        if (tb376fc_iris_vpu_vcodec_read32(&ctrl->mmio, TB376FC_VPU_PC_REG_CTRL_STATUS, &ctrlSt) != TB376FC_VPU_OK ||
            tb376fc_iris_vpu_vcodec_read32(&ctrl->mmio, TB376FC_VPU_PC_REG_TZ_CPU_STATUS, &tzSt) != TB376FC_VPU_OK) {
            diag.ctrl_status = ctrlSt;
            diag.tz_cpu_status = tzSt;
            if (out_diag) vpuCopy(out_diag, &diag, sizeof(diag));
            return TB376FC_VPU_ERR_MMIO;
        }
        diag.ctrl_status = ctrlSt;
        diag.tz_cpu_status = tzSt;
        if ((ctrlSt & TB376FC_VPU_PC_CTRL_ERR_MASK) != 0u) {
            if (out_diag) vpuCopy(out_diag, &diag, sizeof(diag));
            return TB376FC_VPU_ERR_HW_ERROR;
        }
        if (tb376fc_vpu_pc_is_complete(ctrlSt, tzSt) != 0) {
            diag.stage = 0u;
            if (out_diag) vpuCopy(out_diag, &diag, sizeof(diag));
            return TB376FC_VPU_OK;
        }
        mmioUdelay(&ctrl->mmio, TB376FC_VPU_PC_POLL_STEP_US);
    }
    if (out_diag) vpuCopy(out_diag, &diag, sizeof(diag));
    return TB376FC_VPU_ERR_TIMEOUT;
}

int tb376fc_iris_vpu_ctrl_prepare_pc(Tb376fcVpuController *ctrl) {
    return tb376fc_iris_vpu_ctrl_prepare_pc_diag(ctrl, nullptr);
}

int tb376fc_iris_vpu_ctrl_shutdown_diag(
    Tb376fcVpuController *ctrl, Tb376fcVpuPcDiag *out_diag) {
    if (out_diag) vpuZero(out_diag, sizeof(*out_diag));
    if (!ctrl) return TB376FC_VPU_ERR_ARG;
    for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
        if (ctrl->sessions[i].active) {
            const int drc = tb376fc_iris_vpu_ctrl_drain_destroy_session(ctrl, ctrl->sessions[i].session_id);
            if (drc != TB376FC_VPU_OK) {
                if (out_diag) {
                    out_diag->stage = 1u;
                    (void)tb376fc_iris_vpu_vcodec_read32(&ctrl->mmio, TB376FC_VPU_PC_REG_CTRL_STATUS, &out_diag->ctrl_status);
                    (void)tb376fc_iris_vpu_vcodec_read32(&ctrl->mmio, TB376FC_VPU_PC_REG_TZ_CPU_STATUS, &out_diag->tz_cpu_status);
                }
                ctrl->last_status = drc;
                return drc;
            }
        }
    }
    /* Mandatory Iris 3.3 SYS_PC_PREP + WFI gate BEFORE pas_shutdown(9) / VideoCC power-down!
     * Fail-closed: if FW does not reach PC_READY + WFI, leave VPU powered on so it NEVER hangs! */
    if (ctrl->fw_booted && ctrl->sys_inited && ctrl->powered_on && ctrl->mmio.allow_writes) {
        const int pcRc = tb376fc_iris_vpu_ctrl_prepare_pc_diag(ctrl, out_diag);
        if (pcRc != TB376FC_VPU_OK) {
            ctrl->last_status = pcRc;
            return pcRc;
        }
    }
    if (ctrl->fw_booted && ctrl->smc.allow_mutating && ctrl->smc.pas_shutdown) {
        (void)ctrl->smc.pas_shutdown(ctrl->smc.ctx, TB376FC_VPU_PAS_ID);
    }
    if (ctrl->powered_on && ctrl->mmio.allow_writes) {
        (void)tb376fc_iris_vpu_power_down_videocc(&ctrl->mmio);
    }
    ctrl->sys_inited = false;
    ctrl->fw_booted = false;
    ctrl->powered_on = false;
    tb376fc_iris_vpu_fw_booted = 0u;
    tb376fc_iris_vpu_ctrl_unmap_scratch(ctrl);
    return TB376FC_VPU_OK;
}

int tb376fc_iris_vpu_ctrl_shutdown(Tb376fcVpuController *ctrl) {
    return tb376fc_iris_vpu_ctrl_shutdown_diag(ctrl, nullptr);
}

int tb376fc_iris_vpu_ctrl_force_reset(Tb376fcVpuController *ctrl) {
    if (!ctrl) return TB376FC_VPU_ERR_ARG;
    /* Hard-halt Xtensa via TZ PAS_SHUTDOWN(9) and collapse VideoCC BEFORE unmapping any stuck
     * or session DMA IOVAs so the core cannot fault or scribble freed backing memory. */
    if ((ctrl->fw_booted || ctrl->dma_quiesce_required) && ctrl->smc.allow_mutating && ctrl->smc.pas_shutdown) {
        (void)ctrl->smc.pas_shutdown(ctrl->smc.ctx, TB376FC_VPU_PAS_ID);
    }
    if (ctrl->powered_on && ctrl->mmio.allow_writes) {
        (void)tb376fc_iris_vpu_power_down_videocc(&ctrl->mmio);
    }
    if (ctrl->stuck_out_iova != 0ull && ctrl->stuck_out_bytes > 0u) {
        if (ctrl->mmio.smmu_hw_unmap) {
            (void)ctrl->mmio.smmu_hw_unmap(
                ctrl->mmio.ctx, ctrl->smmu_pixel.bank, ctrl->stuck_out_iova,
                alignUpU32(ctrl->stuck_out_bytes, 4096u));
        }
        (void)tb376fc_iris_vpu_smmu_unmap(&ctrl->smmu_pixel, ctrl->stuck_out_iova, ctrl->stuck_out_bytes);
    }
    if (ctrl->stuck_nal_iova != 0ull && ctrl->stuck_nal_bytes > 0u) {
        if (ctrl->mmio.smmu_hw_unmap) {
            (void)ctrl->mmio.smmu_hw_unmap(
                ctrl->mmio.ctx, ctrl->smmu_cmdq.bank, ctrl->stuck_nal_iova,
                alignUpU32(ctrl->stuck_nal_bytes, 4096u));
        }
        (void)tb376fc_iris_vpu_smmu_unmap(&ctrl->smmu_cmdq, ctrl->stuck_nal_iova, ctrl->stuck_nal_bytes);
    }
    for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
        if (ctrl->sessions[i].active) {
            if (gVpuDpbOps.release_dpb) {
                gVpuDpbOps.release_dpb(gVpuDpbOps.ctx, ctrl->sessions[i].session_id);
            }
            if (gVpuScratchOps.release_scratch) {
                gVpuScratchOps.release_scratch(gVpuScratchOps.ctx, ctrl->sessions[i].session_id);
            }
            vpuZero(&ctrl->sessions[i], sizeof(ctrl->sessions[i]));
        }
    }
    ctrl->sys_inited = false;
    ctrl->fw_booted = false;
    ctrl->powered_on = false;
    ctrl->dma_quiesce_required = false;
    ctrl->stuck_out_iova = 0ull;
    ctrl->stuck_out_bytes = 0u;
    ctrl->stuck_nal_iova = 0ull;
    ctrl->stuck_nal_bytes = 0u;
    tb376fc_iris_vpu_fw_booted = 0u;
    tb376fc_iris_vpu_ctrl_unmap_scratch(ctrl);
    return TB376FC_VPU_OK;
}

int tb376fc_vpu_validate_fw_chunk(
    Tb376fcVpuFwUploadState *state,
    bool fw_booted,
    uint32_t staged_fw_bytes,
    uint32_t offset,
    uint32_t total,
    uint32_t chunk,
    bool *out_complete) {
    if (!state || !out_complete) return TB376FC_VPU_ERR_ARG;
    *out_complete = false;
    if (fw_booted || staged_fw_bytes > 0u) return TB376FC_VPU_ERR_STATE;
    if (chunk == 0u || total == 0u || total > TB376FC_VPU_FW_MAX_BYTES ||
        offset > total || chunk > (total - offset)) {
        return TB376FC_VPU_ERR_ARG;
    }
    if (offset == 0u) {
        state->expected_total = total;
        state->next_offset = chunk;
    } else {
        if (state->expected_total != total || offset != state->next_offset) {
            return TB376FC_VPU_ERR_ARG;
        }
        state->next_offset = offset + chunk;
    }
    if (state->next_offset == total) {
        *out_complete = true;
    }
    return TB376FC_VPU_OK;
}

int tb376fc_iris_vpu_ctrl_get_caps(
    const Tb376fcVpuController *ctrl,
    uint32_t staged_fw_bytes,
    bool ufs_fw_avail,
    Tb376fcVpuCapsStatus *out_caps) {
    if (!ctrl || !out_caps) return TB376FC_VPU_ERR_ARG;
    vpuZero(out_caps, sizeof(*out_caps));
    out_caps->abi_version = TB376FC_VPU_ABI_VERSION;
    out_caps->driver_status = ctrl->last_status;
    out_caps->boot_mode = static_cast<uint32_t>(ctrl->boot_mode);
    out_caps->hw_version = ctrl->hw_version;
    out_caps->pas_id = TB376FC_VPU_PAS_ID;
    out_caps->gic_spi = TB376FC_VPU_GIC_SPI;
    out_caps->sid_ns_cmdq = TB376FC_VPU_SID_NS_CMDQ;
    out_caps->sid_ns_pixel = TB376FC_VPU_SID_NS_PIXEL;
    out_caps->caps_mask =
        TB376FC_VPU_CAPS_CODEC_H264 | TB376FC_VPU_CAPS_CODEC_HEVC |
        TB376FC_VPU_CAPS_CODEC_VP9 | TB376FC_VPU_CAPS_CODEC_AV1 |
        TB376FC_VPU_CAPS_FMT_NV12_LINEAR | TB376FC_VPU_CAPS_FMT_NV12_UBWC |
        TB376FC_VPU_CAPS_MAPPED_OUTPUT | TB376FC_VPU_CAPS_OOB_INPUT |
        ((gVpuScratchOps.acquire_scratch != nullptr) ? TB376FC_VPU_CAPS_MULTI_SESSION : 0u) |
        (ufs_fw_avail ? TB376FC_VPU_CAPS_UFS_FW_AVAILABLE : 0u) |
        ((staged_fw_bytes > 0u) ? TB376FC_VPU_CAPS_STAGED_FW_READY : 0u);
    out_caps->max_width = TB376FC_VPU_MAX_DIM;
    out_caps->max_height = TB376FC_VPU_MAX_DIM;
    uint32_t active = 0u;
    for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
        if (ctrl->sessions[i].active) ++active;
    }
    out_caps->active_sessions = active;
    out_caps->fw_booted = ctrl->fw_booted ? 1u : 0u;
    out_caps->vcodec_clocked = (ctrl->powered_on || ctrl->last_probe.gate.all_clocked) ? 1u : 0u;
    out_caps->frames_decoded = ctrl->frames_decoded_total;
    out_caps->smmu_faults = ctrl->smmu_faults;
    out_caps->staged_fw_bytes = staged_fw_bytes;
    out_caps->ubwc_hbb = TB376FC_VPU_UBWC_HBB;
    out_caps->ubwc_mal = TB376FC_VPU_UBWC_MAL_LENGTH;
    out_caps->ubwc_swizzle = TB376FC_VPU_UBWC_BANK_SWIZZLE;
    return TB376FC_VPU_OK;
}

}  // extern "C"
