/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Master Iris 3.3 VPU Controller Lifecycle.
 */
#include "Tb376fcVpuInternal.h"
#include "Tb376fcStandbyTier1.h"

using namespace tb376fc_vpu_detail;

namespace {

static Tb376fcVpuDpbOps gVpuDpbOps = { nullptr, nullptr, nullptr, nullptr };
static Tb376fcVpuScratchOps gVpuScratchOps = { nullptr, nullptr, nullptr };

static void clearAllPendingQueues(Tb376fcVpuController *ctrl) {
    if (!ctrl) return;
    vpuZero(ctrl->sess_pending, sizeof(ctrl->sess_pending));
}

static void clearPendingQueueSlot(Tb376fcVpuController *ctrl, uint32_t idx) {
    if (ctrl && idx < TB376FC_VPU_MAX_SESSIONS) {
        vpuZero(&ctrl->sess_pending[idx], sizeof(ctrl->sess_pending[idx]));
    }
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

static uint32_t countHealthyActiveSessions(const Tb376fcVpuController *ctrl) {
    if (!ctrl) return 0u;
    uint32_t n = 0u;
    for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
        if (ctrl->sessions[i].active && !ctrl->sessions[i].orphaned) {
            ++n;
        }
    }
    return n;
}

static bool hasOrphanedSessions(const Tb376fcVpuController *ctrl) {
    if (!ctrl) return false;
    for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
        if (ctrl->sessions[i].active && ctrl->sessions[i].orphaned) {
            return true;
        }
    }
    return false;
}

static bool hasOtherHealthyActiveSessions(const Tb376fcVpuController *ctrl, uint32_t excludeSid) {
    if (!ctrl) return false;
    for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
        if (ctrl->sessions[i].active &&
            !ctrl->sessions[i].orphaned &&
            ctrl->sessions[i].session_id != excludeSid) {
            return true;
        }
    }
    return false;
}

static void recomputeDmaQuiesceRequired(Tb376fcVpuController *ctrl) {
    if (!ctrl) return;
    bool dirty = false;
    for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
        if (ctrl->sessions[i].active &&
            (ctrl->sessions[i].quiesce_dirty || ctrl->sessions[i].orphaned)) {
            dirty = true;
            break;
        }
    }
    ctrl->dma_quiesce_required = dirty;
    if (!dirty) {
        ctrl->stuck_out_iova = 0ull;
        ctrl->stuck_out_bytes = 0u;
        ctrl->stuck_nal_iova = 0ull;
        ctrl->stuck_nal_bytes = 0u;
    }
}

static void clearPendingQueueForSid(Tb376fcVpuController *ctrl, uint32_t sid) {
    if (!ctrl || sid == 0u) return;
    const int idx = findSessionIdx(ctrl, sid);
    if (idx >= 0) {
        clearPendingQueueSlot(ctrl, static_cast<uint32_t>(idx));
    }
    for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
        if (ctrl->sess_pending[i].session_id == sid) {
            clearPendingQueueSlot(ctrl, i);
        }
    }
}

static bool hasOtherActiveSessions(const Tb376fcVpuController *ctrl, uint32_t sid) {
    return hasOtherHealthyActiveSessions(ctrl, sid);
}

static bool anyOtherPendingFull(const Tb376fcVpuController *ctrl, uint32_t sid) {
    if (!ctrl) return false;
    for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
        if (ctrl->sessions[i].active &&
            !ctrl->sessions[i].orphaned &&
            ctrl->sessions[i].session_id != sid) {
            if (ctrl->sess_pending[i].session_id == ctrl->sessions[i].session_id &&
                ctrl->sess_pending[i].count >= TB376FC_VPU_PENDING_PER_SESS) {
                return true;
            }
        }
    }
    return false;
}

static bool parkPacketForSession(
    Tb376fcVpuController *ctrl,
    uint32_t pktSid,
    const uint8_t *pkt,
    uint32_t pktBytes) {
    if (!ctrl || pktSid == 0u || !pkt || pktBytes == 0u || pktBytes > TB376FC_VPU_PENDING_MAX_BYTES) {
        return false;
    }
    const int idx = findSessionIdx(ctrl, pktSid);
    if (idx < 0 || ctrl->sessions[idx].orphaned) return false;
    Tb376fcVpuSessPendingQueue &q = ctrl->sess_pending[idx];
    if (q.session_id != pktSid) {
        q.session_id = pktSid;
        q.head = 0u;
        q.count = 0u;
    }
    if (q.count >= TB376FC_VPU_PENDING_PER_SESS) {
        return false;
    }
    const uint32_t tail = (q.head + q.count) % TB376FC_VPU_PENDING_PER_SESS;
    q.slots[tail].bytes = pktBytes;
    vpuCopy(q.slots[tail].data, pkt, pktBytes);
    q.count += 1u;
    return true;
}

static bool popParkedPacketForSession(
    Tb376fcVpuController *ctrl,
    uint32_t sid,
    uint8_t *outBuf,
    uint32_t outCap,
    uint32_t *outBytes) {
    if (!ctrl || sid == 0u || !outBuf || !outBytes) return false;
    const int idx = findSessionIdx(ctrl, sid);
    if (idx < 0) return false;
    Tb376fcVpuSessPendingQueue &q = ctrl->sess_pending[idx];
    if (q.session_id != sid || q.count == 0u) return false;
    const Tb376fcVpuParkedPacket &slot = q.slots[q.head];
    const uint32_t bytes = slot.bytes;
    q.head = (q.head + 1u) % TB376FC_VPU_PENDING_PER_SESS;
    q.count -= 1u;
    if (bytes == 0u || bytes > outCap) return false;
    vpuCopy(outBuf, slot.data, bytes);
    *outBytes = bytes;
    return true;
}

static bool popParkedBsDoneForSession(Tb376fcVpuController *ctrl, uint32_t sid) {
    if (!ctrl || sid == 0u) return false;
    const int idx = findSessionIdx(ctrl, sid);
    if (idx < 0) return false;
    Tb376fcVpuSessPendingQueue &q = ctrl->sess_pending[idx];
    if (q.session_id != sid || q.count == 0u) return false;
    for (uint32_t k = 0u; k < q.count; ++k) {
        const uint32_t pos = (q.head + k) % TB376FC_VPU_PENDING_PER_SESS;
        Tb376fcVpuHfiParsedMsg brsp;
        if (tb376fc_iris_vpu_hfi_parse_msg(q.slots[pos].data, q.slots[pos].bytes, &brsp) != TB376FC_VPU_OK) {
            continue;
        }
        const bool isBsDone =
            brsp.has_bs_done ||
            (brsp.has_buffer_done && brsp.done_buf.type == TB376FC_VPU_HFI_BUF_BITSTREAM);
        if (!isBsDone) {
            continue;
        }
        const bool carriesOtherEvents =
            (brsp.has_buffer_done && brsp.done_buf.type == TB376FC_VPU_HFI_BUF_RAW) ||
            brsp.has_psc_event || brsp.has_drain_done || brsp.has_error;
        if (!carriesOtherEvents) {
            for (uint32_t j = k; j + 1u < q.count; ++j) {
                const uint32_t dstPos = (q.head + j) % TB376FC_VPU_PENDING_PER_SESS;
                const uint32_t srcPos = (q.head + j + 1u) % TB376FC_VPU_PENDING_PER_SESS;
                q.slots[dstPos].bytes = q.slots[srcPos].bytes;
                if (q.slots[srcPos].bytes > 0u && q.slots[srcPos].bytes <= TB376FC_VPU_PENDING_MAX_BYTES) {
                    vpuCopy(q.slots[dstPos].data, q.slots[srcPos].data, q.slots[srcPos].bytes);
                }
            }
            q.count -= 1u;
        }
        return true;
    }
    return false;
}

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

static int pollMsgQueue(
    Tb376fcVpuController *ctrl,
    uint32_t targetSid,
    uint32_t maxPolls,
    Tb376fcVpuHfiParsedMsg *outMsg) {
    if (targetSid != 0u) {
        uint32_t parkedBytes = 0u;
        if (popParkedPacketForSession(ctrl, targetSid, ctrl->hfi_rx_pkt, sizeof(ctrl->hfi_rx_pkt), &parkedBytes)) {
            int prc = tb376fc_iris_vpu_hfi_parse_msg(ctrl->hfi_rx_pkt, parkedBytes, outMsg);
            if (prc == TB376FC_VPU_OK && outMsg) {
                ctrl->last_rsp_type = outMsg->primary_type;
                ctrl->last_rsp_flags = outMsg->primary_flags;
                ctrl->last_rsp_port = outMsg->primary_port;
                ctrl->last_rsp_err = outMsg->error_code;
                ctrl->last_rsp_pkts = outMsg->num_packets;
            }
            return prc;
        }
    }
    uint32_t emptyPolls = 0u;
    uint32_t skippedOther = 0u;
    while (emptyPolls < maxPolls && skippedOther < 128u) {
        uint32_t got = 0u;
        int rc = tb376fc_iris_vpu_hfi_queue_pop(
            &ctrl->rings, TB376FC_VPU_HFI_QID_MSGQ, ctrl->hfi_rx_pkt, sizeof(ctrl->hfi_rx_pkt), &got, &ctrl->mmio);
        if (rc == TB376FC_VPU_OK) {
            ctrl->irq_count += 1u;
            Tb376fcVpuHfiParsedMsg parsed;
            rc = tb376fc_iris_vpu_hfi_parse_msg(ctrl->hfi_rx_pkt, got, &parsed);
            if (rc != TB376FC_VPU_OK) return rc;
            if (targetSid != 0u && parsed.session_id != 0u && parsed.session_id != targetSid) {
                (void)parkPacketForSession(ctrl, parsed.session_id, ctrl->hfi_rx_pkt, got);
                skippedOther += 1u;
                continue;
            }
            if (outMsg) *outMsg = parsed;
            ctrl->last_rsp_type = parsed.primary_type;
            ctrl->last_rsp_flags = parsed.primary_flags;
            ctrl->last_rsp_port = parsed.primary_port;
            ctrl->last_rsp_err = parsed.error_code;
            ctrl->last_rsp_pkts = parsed.num_packets;
            return TB376FC_VPU_OK;
        }
        if (rc != TB376FC_VPU_ERR_HFI_EMPTY) return rc;
        emptyPolls += 1u;
        if (emptyPolls < maxPolls) {
            mmioUdelay(&ctrl->mmio, 50u);
        }
    }
    return TB376FC_VPU_ERR_TIMEOUT;
}

static int drainAsyncErrors(Tb376fcVpuController *ctrl, uint32_t targetSid, uint32_t maxPolls) {
    if (targetSid != 0u) {
        uint32_t parkedBytes = 0u;
        while (popParkedPacketForSession(ctrl, targetSid, ctrl->hfi_rx_pkt, sizeof(ctrl->hfi_rx_pkt), &parkedBytes)) {
            Tb376fcVpuHfiParsedMsg msg;
            if (tb376fc_iris_vpu_hfi_parse_msg(ctrl->hfi_rx_pkt, parkedBytes, &msg) == TB376FC_VPU_OK) {
                ctrl->last_rsp_type = msg.primary_type;
                ctrl->last_rsp_flags = msg.primary_flags;
                ctrl->last_rsp_port = msg.primary_port;
                ctrl->last_rsp_err = msg.error_code;
                ctrl->last_rsp_pkts = msg.num_packets;
                if (msg.has_error) return TB376FC_VPU_ERR_SESSION;
            }
        }
    }
    uint32_t skippedOther = 0u;
    for (uint32_t i = 0u; i < maxPolls && skippedOther < 128u; ) {
        uint32_t got = 0u;
        int rc = tb376fc_iris_vpu_hfi_queue_pop(
            &ctrl->rings, TB376FC_VPU_HFI_QID_MSGQ, ctrl->hfi_rx_pkt, sizeof(ctrl->hfi_rx_pkt), &got, &ctrl->mmio);
        if (rc == TB376FC_VPU_OK) {
            ctrl->irq_count += 1u;
            Tb376fcVpuHfiParsedMsg msg;
            if (tb376fc_iris_vpu_hfi_parse_msg(ctrl->hfi_rx_pkt, got, &msg) == TB376FC_VPU_OK) {
                if (targetSid != 0u && msg.session_id != 0u && msg.session_id != targetSid) {
                    (void)parkPacketForSession(ctrl, msg.session_id, ctrl->hfi_rx_pkt, got);
                    skippedOther += 1u;
                    continue;
                }
                ctrl->last_rsp_type = msg.primary_type;
                ctrl->last_rsp_flags = msg.primary_flags;
                ctrl->last_rsp_port = msg.primary_port;
                ctrl->last_rsp_err = msg.error_code;
                ctrl->last_rsp_pkts = msg.num_packets;
                if (msg.has_error) return TB376FC_VPU_ERR_SESSION;
            }
            ++i;
            continue;
        }
        if (rc != TB376FC_VPU_ERR_HFI_EMPTY) return rc;
        ++i;
        if (i < maxPolls) mmioUdelay(&ctrl->mmio, 50u);
    }
    return TB376FC_VPU_OK;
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
            ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), sid, ctrl->rings.next_header_id++,
            ctrl->rings.next_packet_id++, TB376FC_VPU_HFI_PORT_RAW, &db);
        if (rc != TB376FC_VPU_OK) return rc;
        rc = pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
        if (rc != TB376FC_VPU_OK) return rc;
    }
    return TB376FC_VPU_OK;
}

static uint64_t calcIris33BinBytes(uint32_t codec, uint32_t width, uint32_t height) {
    const uint64_t w16 = alignUpU64(width, 16ull);
    const uint64_t h16 = alignUpU64(height, 16ull);
    const uint64_t pixels = w16 * h16;
    const uint64_t numPipes = 2ull; /* SM8735P Iris 3.3 */
    if (codec == TB376FC_VPU_CODEC_HEVC) {
        /* Exact msm_vidc_decoder_bin_size_iris33 (0xe508..0xe548) */
        const uint64_t base = (pixels <= UINT64_C(0xe6000)) ? UINT64_C(0x2b2000) : (pixels * 3ull);
        const uint64_t perPipe = alignUpU64(base / numPipes, 256ull);
        return (perPipe * numPipes) * 2ull;
    }
    /* Exact msm_vidc_decoder_bin_size_iris33 AVC/generic (0xe558..0xe5ec) */
    const uint64_t base = (pixels <= UINT64_C(0xe6000)) ? UINT64_C(0x159000) : ((pixels * 3ull) / 2ull);
    const uint64_t v = base * 2ull;
    const uint64_t a = alignUpU64((v / 2ull) / numPipes, 256ull);
    const uint64_t b = alignUpU64(((v * 3ull) / 2ull) / numPipes, 256ull);
    return (a + b) * numPipes;
}

static uint64_t calcIris33ComvBytes(uint32_t codec, uint32_t width, uint32_t height, uint32_t comvCount) {
    const uint64_t cnt = (comvCount < 3u) ? 3ull : static_cast<uint64_t>(comvCount);
    if (codec == TB376FC_VPU_CODEC_HEVC) {
        /* Exact msm_vidc_decoder_comv_size_iris33 HEVC (0xe778..0xe79c) */
        const uint64_t row = alignUpU64(static_cast<uint64_t>(width) * 16ull, 256ull);
        const uint64_t mbH = (static_cast<uint64_t>(height) + 15ull) >> 4;
        const uint64_t per = alignUpU64(row * mbH, 512ull);
        return cnt * per + 512ull;
    }
    /* Exact msm_vidc_decoder_comv_size_iris33 H.264 (0xe7cc..0xe820) */
    const uint64_t mbW = (static_cast<uint64_t>(width) + 15ull) >> 4;
    const uint64_t mbH = (static_cast<uint64_t>(height) + 15ull) >> 4;
    const uint64_t t1 = alignUpU64((mbW * ((mbH + 1ull) >> 1)) << 8, 512ull);
    const uint64_t w11 = alignUpU64(mbW * 4ull, 16ull);
    const uint64_t w10 = (mbH + 1ull) & ~1ull;
    const uint64_t t2 = alignUpU64((w10 * w11 + 126ull) & ~127ull, 512ull);
    const uint64_t per = t1 + t2 + 512ull;
    return cnt * per + 512ull;
}

static uint64_t calcIris33NonComvBytes(uint32_t codec, uint32_t width, uint32_t height) {
    if (codec == TB376FC_VPU_CODEC_H264) {
        /* Exact msm_vidc_decoder_non_comv_size_iris33 H.264 (0xe8d8..0xe908) */
        uint64_t t = (((static_cast<uint64_t>(height) + 31ull) >> 4) & ~1ull) * 48ull;
        if (t > 1800ull) t = 1800ull;
        return (t * 640ull + UINT64_C(0x100ff)) & UINT64_C(0x3ffc00);
    }
    /* Exact msm_vidc_decoder_non_comv_size_iris33 HEVC (0xe914..0xe978) */
    const uint64_t mw = ((static_cast<uint64_t>(width) + 63ull) >> 4) & ~3ull;
    const uint64_t mh = ((static_cast<uint64_t>(height) + 63ull) >> 4) & ~3ull;
    const uint64_t p = mw * mh;
    uint64_t w9 = p << 5;
    if (w9 > 1201ull) w9 = 1201ull;
    const uint64_t w8 = alignUpU64(p << 2, 256ull);
    const uint64_t w10 = alignUpU64(w9 << 7, 256ull) + UINT64_C(0x1e000);
    const uint64_t w9b = ((w9 << 9) + UINT64_C(0x600)) & UINT64_C(0xff800);
    return (w8 + w9b + w10 + UINT64_C(0xcff)) & ~UINT64_C(0xff);
}

static uint64_t calcIris33LineBytes(uint32_t codec, uint32_t width, uint32_t height) {
    const uint64_t w = width;
    const uint64_t h = height;
    const uint64_t numPipes = 2ull;
    if (codec == TB376FC_VPU_CODEC_H264) {
        /* Exact msm_vidc_decoder_line_size_iris33 H.264 (0xeb40..0xec20 + 0xef38) */
        const uint64_t mbW = (w + 15ull) >> 4;
        const uint64_t w10Al = alignUpU64(w, 16ull);
        const uint64_t w16 = ((h << 6) + UINT64_C(0x3c0)) & ~UINT64_C(0x3ff);
        uint64_t acc = w10Al * 1920ull + w16;
        acc += alignUpU64(w10Al, 256ull);
        acc += alignUpU64(mbW << 6, 256ull);
        acc += alignUpU64(mbW * 384ull, 256ull);
        acc += alignUpU64(mbW << 7, 256ull);
        const uint64_t w0 = (w + 63ull) >> 6;
        const uint64_t w1 = ((h << 1) + UINT64_C(0x7e)) & ~UINT64_C(0x7f);
        acc += alignUpU64(w1 * w0, 256ull);
        const uint64_t h16 = alignUpU64(h, 16ull);
        const uint64_t w17 = alignUpU64((h16 << 2) & ~UINT64_C(0x3f), 256ull);
        const uint64_t w12 = alignUpU64(h16, 256ull);
        acc += (w17 + w12) * numPipes;
        const uint64_t w9b = alignUpU64(acc, 256ull);
        const uint64_t w8a = alignUpU64(w << 3, 256ull) + 7936ull;
        const uint64_t h8 = alignUpU64(h, 8ull);
        const uint64_t w13b = h8 << 5;
        const uint64_t w8b = (w8a > w13b) ? w8a : w13b;
        return (h8 << 6) + (w8b << 1) + w9b;
    }
    /* Exact msm_vidc_decoder_line_size_iris33 HEVC (0xea3c..0xeb38) */
    const uint64_t w64 = alignUpU64(w, 64ull);
    const uint64_t h64 = alignUpU64(h, 64ull);
    const uint64_t h16 = alignUpU64(h, 16ull);
    const uint64_t w10 = (w + 63ull) >> 6;
    const uint64_t w12 = (h + 63ull) >> 6;
    const uint64_t mbW = (w + 15ull) >> 4;
    const uint64_t mbH = (h + 15ull) >> 4;
    const uint64_t h8 = alignUpU64(h, 8ull);
    uint64_t acc = w64 * 1280ull + (h8 << 6) + (w10 << 8) + (mbH << 11);
    acc += alignUpU64(((w << 3) + UINT64_C(0x78)) & ~UINT64_C(0x7f), 256ull);
    acc += alignUpU64(mbW * 384ull, 256ull);
    acc += alignUpU64(w10 << 7, 256ull);
    const uint64_t w15 = alignUpU64(w << 3, 256ull) + 7936ull;
    const uint64_t w9b = (w15 > (h8 << 5)) ? w15 : (h8 << 5);
    acc += (w9b << 1);
    const uint64_t w16 = (h64 << 1) & ~UINT64_C(0x7f);
    acc += alignUpU64(w16 * w10, 256ull);
    const uint64_t w13a = ((h << 1) + UINT64_C(0x3e)) & ~UINT64_C(0xf);
    const uint64_t w0b = (h64 << 1) & ~UINT64_C(0xf);
    const uint64_t w17b = (h16 << 1) & ~UINT64_C(0xf);
    uint64_t w13 = (w13a > w0b) ? w13a : w0b;
    if (w17b > w13) w13 = w17b;
    const uint64_t w11b = alignUpU64(w13, 256ull);
    const uint64_t w2 = alignUpU64(w16, 256ull);
    const uint64_t w10b = w2 + (w12 << 8) + w11b;
    acc += w10b * numPipes + 10495ull;
    return acc & ~UINT64_C(0xff);
}

static uint64_t calcIris33PersistBytes(uint32_t codec) {
    /* Exact msm_vidc_decoder_persist_size_iris33 (0xefd4..0xf004) */
    if (codec == TB376FC_VPU_CODEC_H264) {
        return UINT64_C(0x79a00); /* 498,176 B */
    }
    if (codec == TB376FC_VPU_CODEC_HEVC) {
        return UINT64_C(0x61100); /* 397,568 B */
    }
    return UINT64_C(0x1c7800); /* 1,865,728 B conservative floor for VP9/AV1 */
}

}  // namespace

extern "C" {

int tb376fc_iris_vpu_calc_scratch_layout(
    uint32_t codec,
    uint32_t width,
    uint32_t height,
    uint32_t comv_count,
    Tb376fcVpuScratchLayout *out_layout) {
    if (!out_layout || width < TB376FC_VPU_MIN_DIM || height < TB376FC_VPU_MIN_DIM ||
        width > TB376FC_VPU_MAX_DIM || height > TB376FC_VPU_MAX_DIM) {
        return TB376FC_VPU_ERR_ARG;
    }
    if (codec != TB376FC_VPU_CODEC_H264 && codec != TB376FC_VPU_CODEC_HEVC &&
        codec != TB376FC_VPU_CODEC_VP9 && codec != TB376FC_VPU_CODEC_AV1) {
        return TB376FC_VPU_ERR_FORMAT;
    }
    uint32_t cnt = comv_count;
    if (cnt == 0u) {
        const uint64_t px = static_cast<uint64_t>(width) * static_cast<uint64_t>(height);
        if (px <= UINT64_C(1280) * UINT64_C(720)) {
            cnt = 18u;
        } else if (px <= UINT64_C(1920) * UINT64_C(1088)) {
            cnt = 16u;
        } else {
            cnt = (codec == TB376FC_VPU_CODEC_H264) ? 6u : 4u;
        }
    }
    if (cnt < 4u) cnt = 4u;
    if (cnt > TB376FC_VPU_DPB_MAX_SLOTS) cnt = TB376FC_VPU_DPB_MAX_SLOTS;

    uint64_t binSz = calcIris33BinBytes(codec, width, height);
    uint64_t comvSz = calcIris33ComvBytes(codec, width, height, cnt);
    uint64_t nonComvSz = calcIris33NonComvBytes(codec, width, height);
    uint64_t lineSz = calcIris33LineBytes(codec, width, height);
    uint64_t persistSz = calcIris33PersistBytes(codec);

    /* For VP9/AV1, take the conservative max of H.264 and HEVC requirements. */
    if (codec == TB376FC_VPU_CODEC_VP9 || codec == TB376FC_VPU_CODEC_AV1) {
        const uint64_t b2 = calcIris33BinBytes(TB376FC_VPU_CODEC_HEVC, width, height);
        const uint64_t c2 = calcIris33ComvBytes(TB376FC_VPU_CODEC_HEVC, width, height, cnt);
        const uint64_t n2 = calcIris33NonComvBytes(TB376FC_VPU_CODEC_H264, width, height);
        const uint64_t l2 = calcIris33LineBytes(TB376FC_VPU_CODEC_H264, width, height);
        if (b2 > binSz) binSz = b2;
        if (c2 > comvSz) comvSz = c2;
        if (n2 > nonComvSz) nonComvSz = n2;
        if (l2 > lineSz) lineSz = l2;
    }

    binSz = alignUpU64(binSz, 4096ull);
    comvSz = alignUpU64(comvSz, 4096ull);
    nonComvSz = alignUpU64(nonComvSz, 4096ull);
    lineSz = alignUpU64(lineSz, 4096ull);
    persistSz = alignUpU64(persistSz, 4096ull);

    const uint64_t persistOff = 0ull;
    const uint64_t binOff = persistOff + persistSz;
    const uint64_t comvOff = binOff + binSz;
    const uint64_t nonComvOff = comvOff + comvSz;
    const uint64_t lineOff = nonComvOff + nonComvSz;
    uint64_t total = lineOff + lineSz;
    if (total < TB376FC_VPU_SCRATCH_MIN_BYTES) {
        total = TB376FC_VPU_SCRATCH_MIN_BYTES;
    }
    if (total > TB376FC_VPU_SCRATCH_MAX_BYTES) {
        return TB376FC_VPU_ERR_BOUNDS;
    }

    vpuZero(out_layout, sizeof(*out_layout));
    out_layout->persist_offset = static_cast<uint32_t>(persistOff);
    out_layout->persist_bytes = static_cast<uint32_t>(persistSz);
    out_layout->bin_offset = static_cast<uint32_t>(binOff);
    out_layout->bin_bytes = static_cast<uint32_t>(binSz);
    out_layout->comv_offset = static_cast<uint32_t>(comvOff);
    out_layout->comv_bytes = static_cast<uint32_t>(comvSz);
    out_layout->non_comv_offset = static_cast<uint32_t>(nonComvOff);
    out_layout->non_comv_bytes = static_cast<uint32_t>(nonComvSz);
    out_layout->line_offset = static_cast<uint32_t>(lineOff);
    out_layout->line_bytes = static_cast<uint32_t>(lineSz);
    out_layout->comv_count = cnt;
    out_layout->total_bytes = static_cast<uint32_t>(total);
    return TB376FC_VPU_OK;
}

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
        const uint32_t unmapBytes = (ctrl->scratch_mapped_bytes != 0u)
            ? ctrl->scratch_mapped_bytes
            : TB376FC_VPU_SCRATCH_MIN_BYTES;
        if (ctrl->mmio.smmu_hw_unmap) {
            (void)ctrl->mmio.smmu_hw_unmap(ctrl->mmio.ctx, ctrl->smmu_cmdq.bank, ctrl->scratch_iova, unmapBytes);
        }
        (void)tb376fc_iris_vpu_smmu_unmap(&ctrl->smmu_cmdq, ctrl->scratch_iova, unmapBytes);
        ctrl->scratch_iova = 0ull;
        ctrl->scratch_mapped_bytes = 0u;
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
    clearAllPendingQueues(ctrl);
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
    clearAllPendingQueues(ctrl);

    int rc = tb376fc_iris_vpu_power_up_videocc(&ctrl->mmio);
    if (rc != TB376FC_VPU_OK) { ctrl->last_status = rc; return rc; }
    ctrl->powered_on = true;

    bool pasAuthed = false;
    bool ucMapped = false;
    bool ucHwMapped = false;
    uint64_t ucIova = 0ull;

    /* Exact msm_video.ko __load_fw -> __power_on_iris33 -> __set_registers -> __interrupt_init_iris33:
     * apply register presets, Tuna NoC error logger, and interrupt unmask BEFORE PAS_AUTH_AND_RESET(9)
     * so Xtensa boots into a fully configured wrapper/NoC/MVS0 environment. */
    (void)tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_AON_NOC_LPI_CTRL, 0u);
    {
        uint32_t idleReq = 0u;
        if (tb376fc_iris_vpu_vcodec_read32(&ctrl->mmio, TB376FC_VPU_PC_REG_VCODEC_IDLE_REQ, &idleReq) == TB376FC_VPU_OK) {
            (void)tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_PC_REG_VCODEC_IDLE_REQ, idleReq & ~1u);
        }
        uint32_t cpuLpi = 0u;
        if (tb376fc_iris_vpu_vcodec_read32(&ctrl->mmio, TB376FC_VPU_REG_WRAPPER_NOC_LPI_CTRL, &cpuLpi) == TB376FC_VPU_OK) {
            (void)tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_WRAPPER_NOC_LPI_CTRL, cpuLpi & ~1u);
        }
    }
    (void)tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_WRAPPER_CORE_PWR_CTRL, 0u);
    for (uint32_t pw = 0u; pw < 10u; ++pw) {
        uint32_t pwrSt = 0u;
        if (tb376fc_iris_vpu_vcodec_read32(&ctrl->mmio, TB376FC_VPU_REG_WRAPPER_CORE_PWR_STAT, &pwrSt) == TB376FC_VPU_OK &&
            (pwrSt & TB376FC_VPU_PC_CORE_PWR_ON_BIT) != 0u) {
            break;
        }
        mmioUdelay(&ctrl->mmio, 200u);
    }
    {
        uint32_t clkCfg = 0u;
        (void)tb376fc_iris_vpu_vcodec_read32(&ctrl->mmio, TB376FC_VPU_REG_WRAPPER_CLOCK_CONFIG, &clkCfg);
        (void)tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_WRAPPER_CLOCK_CONFIG, clkCfg & ~0x11u);
        (void)tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_PRESET_10830, 0x33332211u);
        (void)tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_PRESET_10834, 0x44444444u);
        (void)tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_PRESET_10838, 0x00001011u);
        (void)tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_CPU_CS_SYNC_RST, 0x00000099u);
        (void)tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_NOC_ERR_LOG_2, 1u);
        (void)tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_NOC_ERR_LOG_1, 3u);
        (void)tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_NOC_ERR_LOG_0, 1u);
        uint32_t intrMask = ~TB376FC_VPU_INTR_MASK_UNMASK_BITS;
        (void)tb376fc_iris_vpu_vcodec_read32(&ctrl->mmio, TB376FC_VPU_REG_WRAPPER_INTR_MASK, &intrMask);
        rc = tb376fc_iris_vpu_vcodec_write32(
            &ctrl->mmio, TB376FC_VPU_REG_WRAPPER_INTR_MASK, intrMask & ~TB376FC_VPU_INTR_MASK_UNMASK_BITS);
        if (rc != TB376FC_VPU_OK) goto fail;
        uint32_t earlyHwv = 0u;
        if (tb376fc_iris_vpu_vcodec_read32(&ctrl->mmio, TB376FC_VPU_REG_WRAPPER_HW_VERSION, &earlyHwv) == TB376FC_VPU_OK) {
            ctrl->hw_version = earlyHwv;
            tb376fc_iris_vpu_hw_version = earlyHwv;
        }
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
        /* Clean the entire UC region (qtbl + Q0/Q1/Q2 + FW heap + SFR) so dirty zero lines from
         * rings_init can never overwrite firmware HFI responses on subsequent cache maintenance. */
        mmioClean(&ctrl->mmio, uc_va, uc_pa, uc_bytes);
        mmioDsb(&ctrl->mmio);

        /* Exact msm_video.ko __boot_firmware_iris33 (0x127b4..0x12920) */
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
        rc = tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_HFI_MMAP_BUF_ADDR, 0u);
        if (rc != TB376FC_VPU_OK) goto fail;
        /* Exact tuna_device_region_table span: [0xffade000, 0xffae1000) -> RPMH_VIDEO, AOSS, VIDEO_AON */
        rc = tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_HFI_MMAP_ADDR, TB376FC_VPU_DEV_REG_IOVA_BASE);
        if (rc != TB376FC_VPU_OK) goto fail;
        rc = tb376fc_iris_vpu_vcodec_write32(&ctrl->mmio, TB376FC_VPU_REG_HFI_MMAP_SIZE, TB376FC_VPU_DEV_REG_SIZE);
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
            ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), ctrl->rings.next_header_id++, &ctrl->rings.next_packet_id);
        if (rc != TB376FC_VPU_OK) goto fail;
        rc = pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
        if (rc != TB376FC_VPU_OK) goto fail;

        Tb376fcVpuHfiParsedMsg rsp;
        rc = pollMsgQueue(ctrl, 0u, 2000u, &rsp);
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
    clearAllPendingQueues(ctrl);
    tb376fc_iris_vpu_fw_booted = 0u;
    ctrl->last_status = rc;
    return rc;
}

}  // extern "C"

static uint32_t drainMsgAndDbgQueues(Tb376fcVpuController *ctrl, uint32_t maxPkts);
static uint32_t drainSessionMsgQueue(
    Tb376fcVpuController *ctrl, uint32_t sessionId, uint32_t maxPkts, bool drainDbgq);
static int sendSessionCmdWithFlags(
    Tb376fcVpuController *ctrl, uint32_t session_id, uint32_t cmd_type, uint32_t flags, uint32_t port);
static int waitForSessionCmdAck(
    Tb376fcVpuController *ctrl, uint32_t sessionId, uint32_t expectType, uint32_t expectPort,
    uint32_t maxPolls, bool drainDbgq = true);
static int drainDestroySessionCore(
    Tb376fcVpuController *ctrl, uint32_t session_id,
    bool allowDeferredReset, bool escalateFailureToReset, bool *out_force_reset);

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
    uint32_t slotIdx = 0u;
    if (gVpuScratchOps.acquire_scratch == nullptr) {
        for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
            if (ctrl->sessions[i].active) {
                return TB376FC_VPU_ERR_BUSY;
            }
        }
        slot = &ctrl->sessions[0];
        slotIdx = 0u;
    } else {
        for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
            if (!ctrl->sessions[i].active) {
                slot = &ctrl->sessions[i];
                slotIdx = i;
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
        ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++);
    if (rc != TB376FC_VPU_OK) return rc;
    rc = pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
    if (rc != TB376FC_VPU_OK) return rc;
    Tb376fcVpuHfiParsedMsg rsp;
    rc = pollMsgQueue(ctrl, sid, 4000u, &rsp);
    if (rc != TB376FC_VPU_OK || rsp.has_error) return (rc != TB376FC_VPU_OK) ? rc : TB376FC_VPU_ERR_SESSION;

    /* Register slot once FW opens sid so any failure in Steps 2..8 closes the FW session
     * via drain_destroy_session() and keeps CB12 scratch mapped if CLOSE ACK fails. */
    vpuZero(slot, sizeof(*slot));
    clearPendingQueueSlot(ctrl, slotIdx);
    slot->active = true;
    slot->session_id = sid;
    slot->owner_client_id = owner_client_id;

    auto abortOpenSession = [&](int errRc) -> int {
        const uint8_t savedStep = ctrl->last_fail_step;
        const uint32_t savedType = ctrl->last_rsp_type;
        const uint32_t savedFlags = ctrl->last_rsp_flags;
        const uint32_t savedPort = ctrl->last_rsp_port;
        const uint32_t savedErr = ctrl->last_rsp_err;
        const uint32_t savedPkts = ctrl->last_rsp_pkts;
        (void)drainDestroySessionCore(ctrl, sid, false, false, nullptr);
        ctrl->last_fail_step = savedStep;
        ctrl->last_rsp_type = savedType;
        ctrl->last_rsp_flags = savedFlags;
        ctrl->last_rsp_port = savedPort;
        ctrl->last_rsp_err = savedErr;
        ctrl->last_rsp_pkts = savedPkts;
        return errRc;
    };

    /* 2. Session & Tuna v4l2 properties (exact instance_cap_data_tuna_v0 + msm_vdec_streamon_input!)
     *    Enable HFI_PROP_DECODE_ORDER_OUTPUT (0x0300015b = 1 on PORT_BITSTREAM, verified vpu30_2v.mbn
     *    0x14a438) so Iris 3.3 emits each decoded frame immediately in decode order while preserving
     *    internal UBWC DPB references for B-frames (VideoToolbox core handles display-order PTS reorder). */
    ctrl->last_fail_step = 2u;
    const uint32_t workMode = (cfg->work_mode == TB376FC_VPU_WORK_MODE_1STAGE) ?
                              TB376FC_VPU_WORK_MODE_1STAGE : TB376FC_VPU_WORK_MODE_2STAGE;
    const uint32_t packedRes = (cfg->width << 16) | (cfg->height & 0xffffu);
    struct SessProp { uint32_t prop; uint32_t pinfo; uint32_t port; uint32_t val; };
    const SessProp inProps[10] = {
        {TB376FC_VPU_HFI_PROP_CODEC,           TB376FC_VPU_HFI_PAYLOAD_U32_ENUM, TB376FC_VPU_HFI_PORT_NONE,      cfg->codec},
        {TB376FC_VPU_HFI_PROP_DEC_DEFAULT_HDR, TB376FC_VPU_HFI_PAYLOAD_U32,      TB376FC_VPU_HFI_PORT_BITSTREAM, 0u},
        {TB376FC_VPU_HFI_PROP_DECODE_ORDER,    TB376FC_VPU_HFI_PAYLOAD_U32,      TB376FC_VPU_HFI_PORT_BITSTREAM, 1u},
        {TB376FC_VPU_HFI_PROP_WORK_MODE,       TB376FC_VPU_HFI_PAYLOAD_U32,      TB376FC_VPU_HFI_PORT_NONE,      workMode},
        {TB376FC_VPU_HFI_PROP_WORK_ROUTE,      TB376FC_VPU_HFI_PAYLOAD_U32,      TB376FC_VPU_HFI_PORT_NONE,      2u},
        {TB376FC_VPU_HFI_PROP_PRIORITY,        TB376FC_VPU_HFI_PAYLOAD_U32,      TB376FC_VPU_HFI_PORT_NONE,      4u},
        {TB376FC_VPU_HFI_PROP_BUF_HOST_MAX_CNT,TB376FC_VPU_HFI_PAYLOAD_U32,      TB376FC_VPU_HFI_PORT_BITSTREAM, 64u},
        {TB376FC_VPU_HFI_PROP_BUF_HOST_MAX_CNT,TB376FC_VPU_HFI_PAYLOAD_U32,      TB376FC_VPU_HFI_PORT_RAW,       64u},
        {TB376FC_VPU_HFI_PROP_CONCEAL_COLOR_8B,TB376FC_VPU_HFI_PAYLOAD_U32,      TB376FC_VPU_HFI_PORT_BITSTREAM, UINT32_C(0x08020010)},
        {TB376FC_VPU_HFI_PROP_RAP_FRAME,       TB376FC_VPU_HFI_PAYLOAD_U32,      TB376FC_VPU_HFI_PORT_BITSTREAM, 1u},
    };
    for (uint32_t i = 0u; i < 10u; ++i) {
        rc = tb376fc_iris_vpu_hfi_build_session_prop_u32(
            ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
            inProps[i].prop, inProps[i].pinfo, inProps[i].port, inProps[i].val);
        if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
        rc = pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
        if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    }
    rc = drainAsyncErrors(ctrl, sid, 50u);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);

    /* 3. Queue Iris 3.3 input internal buffers in exact msm_vdec_queue_input_internal_buffers order:
     *    BIN, COMV (+ COMV_BUF_COUNT right before), NON_COMV, LINE, PERSIST — ALL 5 on PORT_BITSTREAM (1)!
     *    Dynamically sized from exact msm_video.ko Iris 3.3 formulas for (codec, width, height, comv_count)
     *    so HEVC NON_COMV (876 KiB+) and 1080p/4K BIN/COMV/LINE never overflow the legacy 10 MiB layout! */
    ctrl->last_fail_step = 3u;
    Tb376fcVpuScratchLayout scratchLay;
    rc = tb376fc_iris_vpu_calc_scratch_layout(cfg->codec, cfg->width, cfg->height, 0u, &scratchLay);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);

    uint64_t sessScratchIova = 0ull;
    uint32_t sessScratchBytes = 0u;
    if (gVpuScratchOps.acquire_scratch != nullptr) {
        rc = gVpuScratchOps.acquire_scratch(
            gVpuScratchOps.ctx, sid, scratchLay.total_bytes, &sessScratchIova);
        if (rc != TB376FC_VPU_OK || sessScratchIova == 0ull) {
            return abortOpenSession((rc != TB376FC_VPU_OK) ? rc : TB376FC_VPU_ERR_NOMEM);
        }
        sessScratchBytes = scratchLay.total_bytes;
        slot->scratch_iova = sessScratchIova;
        slot->scratch_bytes = sessScratchBytes;
    } else if (ctrl->scratch_pa != 0ull && ctrl->scratch_bytes >= scratchLay.total_bytes) {
        if (ctrl->scratch_iova == 0ull) {
            uint64_t scIova = 0ull;
            rc = tb376fc_iris_vpu_smmu_map(
                &ctrl->smmu_cmdq, ctrl->scratch_pa, scratchLay.total_bytes, 1u, &scIova);
            if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
            if (ctrl->mmio.smmu_hw_map &&
                ctrl->mmio.smmu_hw_map(ctrl->mmio.ctx, ctrl->smmu_cmdq.bank, scIova, ctrl->scratch_pa,
                                       scratchLay.total_bytes, 1u) != 0) {
                (void)tb376fc_iris_vpu_smmu_unmap(&ctrl->smmu_cmdq, scIova, scratchLay.total_bytes);
                return abortOpenSession(TB376FC_VPU_ERR_SMMU);
            }
            ctrl->scratch_iova = scIova;
            ctrl->scratch_mapped_bytes = scratchLay.total_bytes;
        } else if (ctrl->scratch_mapped_bytes < scratchLay.total_bytes) {
            return abortOpenSession(TB376FC_VPU_ERR_NOMEM);
        }
        sessScratchIova = ctrl->scratch_iova;
        sessScratchBytes = scratchLay.total_bytes;
        slot->scratch_iova = sessScratchIova;
        slot->scratch_bytes = sessScratchBytes;
    } else if (ctrl->scratch_pa != 0ull && ctrl->scratch_bytes > 0u) {
        return abortOpenSession(TB376FC_VPU_ERR_NOMEM);
    }
    if (sessScratchIova != 0ull) {
        struct IntBufSpec { uint32_t type; uint32_t port; uint32_t off; uint32_t sz; };
        const IntBufSpec ibufs[5] = {
            {TB376FC_VPU_HFI_BUF_BIN,      TB376FC_VPU_HFI_PORT_BITSTREAM, scratchLay.bin_offset,      scratchLay.bin_bytes},
            {TB376FC_VPU_HFI_BUF_COMV,     TB376FC_VPU_HFI_PORT_BITSTREAM, scratchLay.comv_offset,     scratchLay.comv_bytes},
            {TB376FC_VPU_HFI_BUF_NON_COMV, TB376FC_VPU_HFI_PORT_BITSTREAM, scratchLay.non_comv_offset, scratchLay.non_comv_bytes},
            {TB376FC_VPU_HFI_BUF_LINE,     TB376FC_VPU_HFI_PORT_BITSTREAM, scratchLay.line_offset,     scratchLay.line_bytes},
            {TB376FC_VPU_HFI_BUF_PERSIST,  TB376FC_VPU_HFI_PORT_BITSTREAM, scratchLay.persist_offset,  scratchLay.persist_bytes},
        };
        for (uint32_t i = 0u; i < 5u; ++i) {
            if (ibufs[i].type == TB376FC_VPU_HFI_BUF_COMV) {
                rc = tb376fc_iris_vpu_hfi_build_session_prop_u32(
                    ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
                    TB376FC_VPU_HFI_PROP_COMV_BUF_COUNT, TB376FC_VPU_HFI_PAYLOAD_U32,
                    TB376FC_VPU_HFI_PORT_BITSTREAM, scratchLay.comv_count);
                if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
                rc = pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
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
                ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), sid, ctrl->rings.next_header_id++,
                ctrl->rings.next_packet_id++, ibufs[i].port, &ib);
            if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
            rc = pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
            if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
        }
        rc = drainAsyncErrors(ctrl, sid, 50u);
        if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    }

    /* 4. Exact msm_vdec_subscribe_input_port_settings_change (codec-specific SUBSCRIBE_MODE mode=1 +
     *    initial PSC props) + msm_vdec_subscribe_property(0) (SUBSCRIBE_MODE mode=2 on PORT_BITSTREAM)! */
    ctrl->last_fail_step = 4u;
    rc = tb376fc_iris_vpu_hfi_build_subscribe_mode_for_codec(
        ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
        cfg->codec, TB376FC_VPU_HFI_PORT_BITSTREAM, 1u);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pollMsgQueue(ctrl, sid, 4000u, &rsp);
    if (rc != TB376FC_VPU_OK || rsp.has_error) return abortOpenSession((rc != TB376FC_VPU_OK) ? rc : TB376FC_VPU_ERR_SESSION);

    rc = tb376fc_iris_vpu_hfi_build_session_prop_u32(
        ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
        TB376FC_VPU_HFI_PROP_BITSTREAM_RES, TB376FC_VPU_HFI_PAYLOAD_U32, TB376FC_VPU_HFI_PORT_BITSTREAM, packedRes);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);

    /* Exact msm_vdec_set_crop_offsets (0x25920..0x25948): w0=(left<<16)|top, w1=(right<<16)|bottom */
    rc = tb376fc_iris_vpu_hfi_build_session_prop_u32x2(
        ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
        TB376FC_VPU_HFI_PROP_CROP_OFFSETS, TB376FC_VPU_HFI_PAYLOAD_64_PACKED,
        TB376FC_VPU_HFI_PORT_BITSTREAM, 0u, 0u);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);

    uint32_t hfiProfile = TB376FC_VPU_HFI_H264_PROFILE_HIGH;
    uint32_t hfiLevel = TB376FC_VPU_HFI_H264_LEVEL_6;
    uint32_t hfiTier = 0u;
    bool sendTier = false;
    rc = tb376fc_iris_vpu_resolve_hfi_profile_level(
        cfg->codec, cfg->reserved, &hfiProfile, &hfiLevel, &hfiTier, &sendTier);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);

    if (cfg->codec == TB376FC_VPU_CODEC_HEVC) {
        /* Exact msm_video.ko HEVC initial PSC props (tuna_vdec_psc_hevc):
         * BIT_DEPTH (0x0300010f) + TIER (0x03000109); omit AVC-only CODED_FRAMES (0x120) & POC (0x128). */
        const uint32_t bitDepthVal = ((cfg->reserved & TB376FC_VPU_SESS_FLAG_HEVC_MAIN10) != 0u)
            ? TB376FC_VPU_HFI_BIT_DEPTH_10B
            : TB376FC_VPU_HFI_BIT_DEPTH_8B;
        const SessProp pscInitHevc[7] = {
            {TB376FC_VPU_HFI_PROP_BIT_DEPTH,        TB376FC_VPU_HFI_PAYLOAD_U32,       TB376FC_VPU_HFI_PORT_BITSTREAM, bitDepthVal},
            {TB376FC_VPU_HFI_PROP_BUF_COUNT_ACTUAL, TB376FC_VPU_HFI_PAYLOAD_U32,       TB376FC_VPU_HFI_PORT_BITSTREAM, 4u},
            {TB376FC_VPU_HFI_PROP_PROFILE,          TB376FC_VPU_HFI_PAYLOAD_U32_ENUM,  TB376FC_VPU_HFI_PORT_BITSTREAM, hfiProfile},
            {TB376FC_VPU_HFI_PROP_LEVEL,            TB376FC_VPU_HFI_PAYLOAD_U32_ENUM,  TB376FC_VPU_HFI_PORT_BITSTREAM, hfiLevel},
            {TB376FC_VPU_HFI_PROP_TIER,             TB376FC_VPU_HFI_PAYLOAD_U32_ENUM,  TB376FC_VPU_HFI_PORT_BITSTREAM, hfiTier},
            {TB376FC_VPU_HFI_PROP_PSC_155,          TB376FC_VPU_HFI_PAYLOAD_32_PACKED, TB376FC_VPU_HFI_PORT_BITSTREAM, UINT32_C(0x35020202)},
            {TB376FC_VPU_HFI_PROP_PSC_127,          TB376FC_VPU_HFI_PAYLOAD_U32,       TB376FC_VPU_HFI_PORT_BITSTREAM, 0u},
        };
        for (uint32_t i = 0u; i < 7u; ++i) {
            rc = tb376fc_iris_vpu_hfi_build_session_prop_u32(
                ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
                pscInitHevc[i].prop, pscInitHevc[i].pinfo, pscInitHevc[i].port, pscInitHevc[i].val);
            if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
            rc = pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
            if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
        }
    } else {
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
                ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
                pscInitProps[i].prop, pscInitProps[i].pinfo, pscInitProps[i].port, pscInitProps[i].val);
            if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
            rc = pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
            if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
        }
        if (sendTier) {
            rc = tb376fc_iris_vpu_hfi_build_session_prop_u32(
                ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
                TB376FC_VPU_HFI_PROP_TIER, TB376FC_VPU_HFI_PAYLOAD_U32_ENUM,
                TB376FC_VPU_HFI_PORT_BITSTREAM, hfiTier);
            if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
            rc = pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
            if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
        }
    }

    rc = tb376fc_iris_vpu_hfi_build_subscribe_mode_for_codec(
        ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
        cfg->codec, TB376FC_VPU_HFI_PORT_BITSTREAM, 2u);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pollMsgQueue(ctrl, sid, 4000u, &rsp);
    if (rc != TB376FC_VPU_OK || rsp.has_error) return abortOpenSession((rc != TB376FC_VPU_OK) ? rc : TB376FC_VPU_ERR_SESSION);

    rc = drainAsyncErrors(ctrl, sid, 20u);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);

    /* 5. START PORT_BITSTREAM (exact msm_vdec_streamon_input completion!) */
    ctrl->last_fail_step = 5u;
    rc = tb376fc_iris_vpu_hfi_build_session_cmd(
        ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
        TB376FC_VPU_HFI_CMD_START, TB376FC_VPU_HFI_PORT_BITSTREAM);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pollMsgQueue(ctrl, sid, 4000u, &rsp);
    if (rc != TB376FC_VPU_OK || rsp.has_error) return abortOpenSession((rc != TB376FC_VPU_OK) ? rc : TB376FC_VPU_ERR_SESSION);

    /* 6. Output port properties + SUBSCRIBE_MODE + DELIVERY_MODE (exact msm_vdec_streamon_output 0x22df0..0x23418)! */
    ctrl->last_fail_step = 6u;
    rc = tb376fc_iris_vpu_hfi_build_session_prop_u32(
        ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
        TB376FC_VPU_HFI_PROP_COLOR_FORMAT, TB376FC_VPU_HFI_PAYLOAD_U32, TB376FC_VPU_HFI_PORT_RAW, cfg->color_format);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);

    if (cfg->color_format == TB376FC_VPU_COLOR_NV12_LINEAR) {
        const uint32_t yStrideScan  = (lay.y_stride << 16) | (lay.y_scanlines & 0xffffu);
        const uint32_t uvStrideScan = (lay.uv_stride << 16) | ((lay.y_scanlines >> 1) & 0xffffu);
        rc = tb376fc_iris_vpu_hfi_build_session_prop_u32x2(
            ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
            TB376FC_VPU_HFI_PROP_LINEAR_STRIDE, TB376FC_VPU_HFI_PAYLOAD_U64,
            TB376FC_VPU_HFI_PORT_RAW, yStrideScan, uvStrideScan);
        if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
        rc = pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
        if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    }
    rc = tb376fc_iris_vpu_hfi_build_subscribe_mode_for_codec(
        ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
        cfg->codec, TB376FC_VPU_HFI_PORT_RAW, 2u);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pollMsgQueue(ctrl, sid, 4000u, &rsp);
    if (rc != TB376FC_VPU_OK || rsp.has_error) return abortOpenSession((rc != TB376FC_VPU_OK) ? rc : TB376FC_VPU_ERR_SESSION);

    /* Exact msm_vdec_set_delivery_mode_property (0x238b4..0x239a4): 0x0100000a, flags=0x3, U32_ARRAY, [2] */
    rc = tb376fc_iris_vpu_hfi_hdr_init(ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), sid, ctrl->rings.next_header_id++);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    {
        const uint32_t delMode = 2u;
        rc = tb376fc_iris_vpu_hfi_pkt_append(
            ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), TB376FC_VPU_HFI_CMD_DELIVERY_MODE,
            TB376FC_VPU_HFI_FLAG_HOST_SESS_CMD, TB376FC_VPU_HFI_PAYLOAD_U32_ARRAY,
            TB376FC_VPU_HFI_PORT_RAW, ctrl->rings.next_packet_id++, &delMode, sizeof(delMode));
        if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    }
    rc = pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pollMsgQueue(ctrl, sid, 4000u, &rsp);
    if (rc != TB376FC_VPU_OK || rsp.has_error) return abortOpenSession((rc != TB376FC_VPU_OK) ? rc : TB376FC_VPU_ERR_SESSION);
    rc = drainAsyncErrors(ctrl, sid, 20u);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);

    /* 7. START PORT_RAW (MUST run BEFORE queuing DPB buffers — exact msm_vdec_streamon_output 0x23418!) */
    ctrl->last_fail_step = 7u;
    rc = tb376fc_iris_vpu_hfi_build_session_cmd(
        ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), sid, ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
        TB376FC_VPU_HFI_CMD_START, TB376FC_VPU_HFI_PORT_RAW);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
    if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
    rc = pollMsgQueue(ctrl, sid, 4000u, &rsp);
    if (rc != TB376FC_VPU_OK || rsp.has_error) return abortOpenSession((rc != TB376FC_VPU_OK) ? rc : TB376FC_VPU_ERR_SESSION);

    /* 8. Linear NV12 DPB internal buffers AFTER START(PORT_RAW) (exact msm_vdec_streamon_output 0x2342c!):
     *    size each DPB slot dynamically from UBWC NV12 geometry (512 KiB .. 20 MiB)
     *    supporting 128x128 selftest, 1080p, and 4K 8-bit NV12 decode without a static 2 MiB cap. */
    ctrl->last_fail_step = 8u;
    uint32_t createdDpbBytes = 0u;
    uint32_t createdDpbNextBase = 0u;
    uint64_t createdDpb0Iova = 0ull;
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
            if (rc == TB376FC_VPU_OK) rc = drainAsyncErrors(ctrl, sid, 50u);
            if (rc != TB376FC_VPU_OK) {
                /* Close session before releasing DPB so FW never touches freed DPB pages. */
                return abortOpenSession(rc);
            }
            createdDpbBytes = dpbSlotBytes;
            createdDpbNextBase = TB376FC_VPU_DPB_SLOT_COUNT;
            createdDpb0Iova = dpbSlots[0].iova;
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
            rc = drainAsyncErrors(ctrl, sid, 50u);
            if (rc != TB376FC_VPU_OK) return abortOpenSession(rc);
            createdDpbBytes = TB376FC_VPU_DPB_MIN_SLOT_BYTES;
            createdDpbNextBase = TB376FC_VPU_DPB_SLOT_COUNT;
            createdDpb0Iova = legacySlots[0].iova;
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
    slot->display_width = cfg->width;
    slot->display_height = cfg->height;
    slot->crop_left = 0u;
    slot->crop_top = 0u;
    slot->color_format = cfg->color_format;
    slot->work_mode = workMode;
    slot->min_out_bufs = 4u;
    slot->dpb_next_base_index = createdDpbNextBase;
    slot->dpb_slot_count = createdDpbNextBase;
    slot->dpb_slot_bytes = createdDpbBytes;
    slot->scratch_bytes = sessScratchBytes;
    slot->comv_count = scratchLay.comv_count;
    slot->buffered_returns = 0u;
    slot->profile_flags = cfg->reserved;
    slot->scratch_iova = sessScratchIova;
    slot->dpb0_iova = createdDpb0Iova;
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

static void unmapSessionRaw(Tb376fcVpuController *ctrl, Tb376fcVpuSession *sess) {
    if (!ctrl || !sess || sess->raw_iova == 0ull || sess->raw_bytes == 0u) return;
    if (ctrl->mmio.smmu_hw_unmap) {
        const uint32_t outAligned = alignUpU32(sess->raw_bytes, 4096u);
        (void)ctrl->mmio.smmu_hw_unmap(
            ctrl->mmio.ctx, ctrl->smmu_pixel.bank, sess->raw_iova, outAligned);
    }
    (void)tb376fc_iris_vpu_smmu_unmap(&ctrl->smmu_pixel, sess->raw_iova, sess->raw_bytes);
    sess->raw_iova = 0ull;
    sess->raw_pa = 0ull;
    sess->raw_bytes = 0u;
    sess->raw_inflight = false;
}

static void unmapSessionStuckNal(Tb376fcVpuController *ctrl, Tb376fcVpuSession *sess) {
    if (!ctrl || !sess || sess->stuck_nal_iova == 0ull || sess->stuck_nal_bytes == 0u) return;
    if (ctrl->stuck_nal_iova == sess->stuck_nal_iova) {
        ctrl->stuck_nal_iova = 0ull;
        ctrl->stuck_nal_bytes = 0u;
    }
    if (ctrl->mmio.smmu_hw_unmap) {
        const uint32_t nalAligned = alignUpU32(sess->stuck_nal_bytes, 4096u);
        (void)ctrl->mmio.smmu_hw_unmap(
            ctrl->mmio.ctx, ctrl->smmu_cmdq.bank, sess->stuck_nal_iova, nalAligned);
    }
    (void)tb376fc_iris_vpu_smmu_unmap(&ctrl->smmu_cmdq, sess->stuck_nal_iova, sess->stuck_nal_bytes);
    sess->stuck_nal_iova = 0ull;
    sess->stuck_nal_bytes = 0u;
}

static int ensureSessionRawMapped(
    Tb376fcVpuController *ctrl,
    Tb376fcVpuSession *sess,
    uint64_t out_pa,
    uint32_t out_bytes) {
    if (!ctrl || !sess || out_bytes == 0u) return TB376FC_VPU_ERR_ARG;
    if (sess->raw_iova != 0ull) {
        if (sess->raw_pa == out_pa && sess->raw_bytes == out_bytes) {
            return TB376FC_VPU_OK;
        }
        if (sess->raw_inflight) {
            return TB376FC_VPU_ERR_BUSY;
        }
        unmapSessionRaw(ctrl, sess);
    }
    uint64_t outIova = 0ull;
    const int rc = tb376fc_iris_vpu_smmu_map(&ctrl->smmu_pixel, out_pa, out_bytes, 1u, &outIova);
    if (rc != TB376FC_VPU_OK) return rc;
    if (ctrl->mmio.smmu_hw_map) {
        const uint32_t outAligned = alignUpU32(out_bytes, 4096u);
        if (ctrl->mmio.smmu_hw_map(
                ctrl->mmio.ctx, ctrl->smmu_pixel.bank, outIova, out_pa, outAligned, 1u) != 0) {
            (void)tb376fc_iris_vpu_smmu_unmap(&ctrl->smmu_pixel, outIova, out_bytes);
            return TB376FC_VPU_ERR_SMMU;
        }
    }
    sess->raw_iova = outIova;
    sess->raw_pa = out_pa;
    sess->raw_bytes = out_bytes;
    sess->raw_inflight = false;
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
    if (!sess || !sess->started || sess->orphaned) return TB376FC_VPU_ERR_SESSION;
    if (sess->drain_active) return TB376FC_VPU_ERR_STATE;
    if (out_bytes < sess->layout.total_bytes) return TB376FC_VPU_ERR_BOUNDS;
    sess->drain_eos_seen = false;

    if (sess->codec == TB376FC_VPU_CODEC_H264 || sess->codec == TB376FC_VPU_CODEC_HEVC) {
        int vrc = tb376fc_iris_vpu_validate_annexb(sess->codec, nal_va, nal_bytes, nullptr, nullptr);
        if (vrc != TB376FC_VPU_OK) return vrc;
    }

    int rc = ensureSessionRawMapped(ctrl, sess, out_pa, out_bytes);
    if (rc != TB376FC_VPU_OK) return rc;
    const uint64_t outIova = sess->raw_iova;

    uint64_t nalIova = 0ull;
    rc = tb376fc_iris_vpu_smmu_map(&ctrl->smmu_cmdq, nal_pa, nal_bytes, 3u, &nalIova);
    if (rc != TB376FC_VPU_OK) return rc;
    if (ctrl->mmio.smmu_hw_map) {
        const uint32_t nalAligned = alignUpU32(nal_bytes, 4096u);
        if (ctrl->mmio.smmu_hw_map(ctrl->mmio.ctx, ctrl->smmu_cmdq.bank, nalIova, nal_pa, nalAligned, 3u) != 0) {
            (void)tb376fc_iris_vpu_smmu_unmap(&ctrl->smmu_cmdq, nalIova, nal_bytes);
            return TB376FC_VPU_ERR_SMMU;
        }
    }

    ctrl->last_nal_iova = nalIova;
    ctrl->last_out_iova = outIova;
    ctrl->last_scr_iova = sess->scratch_iova;
    ctrl->last_dpb0_iova = sess->dpb0_iova;

    mmioClean(&ctrl->mmio, const_cast<uint8_t *>(nal_va), nal_pa, alignUpU32(nal_bytes, 4096u));
    if (!sess->raw_inflight) {
        mmioClean(&ctrl->mmio, out_va, out_pa, out_bytes);
    }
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
    rawBuf.timestamp = 0ull;
    rawBuf.flags = TB376FC_VPU_HFI_BUF_FLAG_CB_NON_SEC_PXL;

    if (!sess->raw_inflight) {
        rc = tb376fc_iris_vpu_hfi_build_buffer(
            ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), session_id, ctrl->rings.next_header_id++,
            ctrl->rings.next_packet_id++, TB376FC_VPU_HFI_PORT_RAW, &rawBuf);
        if (rc == TB376FC_VPU_OK) rc = pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
        if (rc == TB376FC_VPU_OK) sess->raw_inflight = true;
    }
    if (rc == TB376FC_VPU_OK) {
        rc = tb376fc_iris_vpu_hfi_build_buffer(
            ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), session_id, ctrl->rings.next_header_id++,
            ctrl->rings.next_packet_id++, TB376FC_VPU_HFI_PORT_BITSTREAM, &inBuf);
    }
    if (rc == TB376FC_VPU_OK) rc = pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
    const bool wantImmediateRaw = ((in_flags & TB376FC_VPU_HFI_BUF_FLAG_EOS) != 0u);
    if (rc == TB376FC_VPU_OK && wantImmediateRaw) {
        /* Exact venus_hfi_session_drain (0x555e8..0x55608): flags = 0x7 (HOST_CMD_STD), port = BITSTREAM */
        if (tb376fc_iris_vpu_hfi_hdr_init(
                ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), session_id, ctrl->rings.next_header_id++) == TB376FC_VPU_OK &&
            tb376fc_iris_vpu_hfi_pkt_append(
                ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), TB376FC_VPU_HFI_CMD_DRAIN,
                TB376FC_VPU_HFI_FLAG_HOST_CMD_STD, TB376FC_VPU_HFI_PAYLOAD_NONE,
                TB376FC_VPU_HFI_PORT_BITSTREAM, ctrl->rings.next_packet_id++, nullptr, 0u) == TB376FC_VPU_OK) {
            (void)pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
            sess->drain_active = true;
        }
    }

    bool gotRawDone = false;
    bool gotBsDone = false;
    bool bufferedInDpb = false;
    bool sawEmptyEosRaw = false;
    bool pscAborted = false;
    bool pscDpbGrown = false;
    bool pscResumeSent = false;
    uint32_t pendingPscW = 0u;
    uint32_t pendingPscH = 0u;
    uint32_t pendingPscCf = 0u;
    uint32_t pendingPscMinBufs = 0u;
    bool pendingPscHadCrop = false;
    uint32_t rawRequeues = 0u;
    uint32_t pscChanged = 0u;
    uint64_t written = 0ull;
    uint64_t outPtsNs = pts_ns;
    uint32_t rawOff = 0u;
    uint32_t outFlags = 0u;
    ctrl->last_raw_bytes = 0u;
    ctrl->last_raw_offset = 0u;
    ctrl->last_raw_flags = 0u;
    ctrl->last_decode_msgs = 0u;
    ctrl->last_decode_saw_eos = 0u;
    for (uint32_t step = 0u; rc == TB376FC_VPU_OK && step < 64u && !gotRawDone; ++step) {
        Tb376fcVpuHfiParsedMsg rsp;
        const bool settlingBufferedRaw = (gotBsDone && !wantImmediateRaw);
        const uint32_t settlePolls = (sess->frames_decoded == 0u || pscChanged != 0u)
            ? TB376FC_VPU_FIRST_FRAME_SETTLE_POLLS
            : TB376FC_VPU_STREAM_RAW_SETTLE_POLLS;
        const uint32_t pollLimit = settlingBufferedRaw ? settlePolls : 6000u;
        rc = pollMsgQueue(ctrl, session_id, pollLimit, &rsp);
        if (rc != TB376FC_VPU_OK) {
            if (rc == TB376FC_VPU_ERR_TIMEOUT && settlingBufferedRaw) {
                /* Firmware completed BITSTREAM BUFFER_DONE (err=0) and buffered this frame inside
                 * its internal DPB while retaining raw_iova. */
                rc = TB376FC_VPU_OK;
                bufferedInDpb = true;
            }
            break;
        }
        ctrl->last_decode_msgs += 1u;
        if (rsp.has_error) { rc = TB376FC_VPU_ERR_HW_ERROR; break; }
        /* Accumulate PSC geometry/min-output properties even if firmware splits them across
         * separate MSGQ messages ahead of HFI_INFO_PSC_LAST (0x06000006) / SETTINGS_CHANGE. */
        if (rsp.psc_width >= TB376FC_VPU_MIN_DIM && rsp.psc_height >= TB376FC_VPU_MIN_DIM) {
            pendingPscW = rsp.psc_width;
            pendingPscH = rsp.psc_height;
        }
        if (rsp.psc_color_format != 0u) {
            pendingPscCf = rsp.psc_color_format;
        }
        if (rsp.psc_min_out_bufs != 0u) {
            pendingPscMinBufs = rsp.psc_min_out_bufs;
        }
        if (rsp.has_psc_crop) {
            pendingPscHadCrop = true;
        }
        if (rsp.has_psc_event) {
            pscChanged = 1u;
            if (!pscResumeSent) {
                sess->psc_events += 1u;
            }
            bool layChanged = false;
            if (pendingPscW >= TB376FC_VPU_MIN_DIM && pendingPscH >= TB376FC_VPU_MIN_DIM) {
                const uint32_t cf = (pendingPscCf != 0u) ? pendingPscCf : sess->color_format;
                Tb376fcVpu420vLayout newLay;
                if (tb376fc_iris_vpu_calc_420v_layout(pendingPscW, pendingPscH, cf, &newLay) == TB376FC_VPU_OK) {
                    layChanged = (pendingPscW != sess->width || pendingPscH != sess->height || cf != sess->color_format);
                    sess->width = pendingPscW;
                    sess->height = pendingPscH;
                    sess->color_format = cf;
                    vpuCopy(&sess->layout, &newLay, sizeof(newLay));
                    if (!pendingPscHadCrop && layChanged) {
                        const uint32_t prevDw = (sess->display_width != 0u) ? sess->display_width : sess->width;
                        const uint32_t prevDh = (sess->display_height != 0u) ? sess->display_height : sess->height;
                        const bool samePaddedMb =
                            (sess->width == alignUpU32(prevDw, 16u)) &&
                            (sess->height == alignUpU32(prevDh, 16u)) &&
                            (sess->width >= prevDw) && (sess->height >= prevDh);
                        if (!samePaddedMb) {
                            sess->display_width = sess->width;
                            sess->display_height = sess->height;
                            sess->crop_left = 0u;
                            sess->crop_top = 0u;
                        }
                    }
                }
                pendingPscW = 0u;
                pendingPscH = 0u;
                pendingPscCf = 0u;
            }
            if (pendingPscMinBufs != 0u) {
                sess->min_out_bufs = pendingPscMinBufs;
                pendingPscMinBufs = 0u;
            }

            /* On PSC resolution/format change, keep PORT_RAW linear stride synchronized before RESUME. */
            if (layChanged && sess->color_format == TB376FC_VPU_COLOR_NV12_LINEAR) {
                const uint32_t yStrideScan  = (sess->layout.y_stride << 16) | (sess->layout.y_scanlines & 0xffffu);
                const uint32_t uvStrideScan = (sess->layout.uv_stride << 16) | ((sess->layout.y_scanlines >> 1) & 0xffffu);
                if (tb376fc_iris_vpu_hfi_build_session_prop_u32x2(
                        ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), session_id,
                        ctrl->rings.next_header_id++, ctrl->rings.next_packet_id++,
                        TB376FC_VPU_HFI_PROP_LINEAR_STRIDE, TB376FC_VPU_HFI_PAYLOAD_U64,
                        TB376FC_VPU_HFI_PORT_RAW, yStrideScan, uvStrideScan) == TB376FC_VPU_OK) {
                    (void)pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
                }
            }

            /* On PSC resolution growth OR min_out_bufs growth (> 4 DPB slots), allocate & queue
             * required UBWC DPB slots BEFORE HFI_CMD_RESUME! */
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
                    const uint32_t wantSlots = tb376fc_vpu_dpb_clamp_slot_count(sess->min_out_bufs);
                    if (tb376fc_vpu_dpb_needs_realloc(sess->dpb_slot_bytes, reqDpbBytes) != 0) {
                        const uint32_t nextBase = sess->dpb_next_base_index;
                        if (nextBase > UINT32_MAX - wantSlots) {
                            rc = TB376FC_VPU_ERR_BOUNDS;
                            pscAborted = true;
                            break;
                        }
                        Tb376fcVpuDpbSlot grownSlots[TB376FC_VPU_DPB_MAX_SLOTS];
                        vpuZero(grownSlots, sizeof(grownSlots));
                        const int drc = gVpuDpbOps.acquire_dpb(
                            gVpuDpbOps.ctx, session_id, wantSlots, reqDpbBytes, grownSlots);
                        if (drc != TB376FC_VPU_OK) {
                            rc = drc;
                            pscAborted = true;
                            break;
                        }
                        const int qrc = queueDpbSlots(
                            ctrl, session_id, nextBase, grownSlots, wantSlots);
                        if (qrc != TB376FC_VPU_OK) {
                            rc = qrc;
                            pscAborted = true;
                            break;
                        }
                        sess->dpb_next_base_index = nextBase + wantSlots;
                        sess->dpb_slot_count = wantSlots;
                        sess->dpb_slot_bytes = reqDpbBytes;
                        sess->dpb0_iova = grownSlots[0].iova;
                        ctrl->last_dpb0_iova = grownSlots[0].iova;
                        pscDpbGrown = true;
                    } else if (wantSlots > sess->dpb_slot_count && sess->dpb_slot_bytes >= reqDpbBytes) {
                        const uint32_t deltaSlots = wantSlots - sess->dpb_slot_count;
                        const uint32_t nextBase = sess->dpb_next_base_index;
                        if (nextBase > UINT32_MAX - deltaSlots) {
                            rc = TB376FC_VPU_ERR_BOUNDS;
                            pscAborted = true;
                            break;
                        }
                        Tb376fcVpuDpbSlot extraSlots[TB376FC_VPU_DPB_MAX_SLOTS];
                        vpuZero(extraSlots, sizeof(extraSlots));
                        const int drc = gVpuDpbOps.acquire_dpb(
                            gVpuDpbOps.ctx, session_id, deltaSlots, sess->dpb_slot_bytes, extraSlots);
                        if (drc != TB376FC_VPU_OK) {
                            rc = drc;
                            pscAborted = true;
                            break;
                        }
                        const int qrc = queueDpbSlots(
                            ctrl, session_id, nextBase, extraSlots, deltaSlots);
                        if (qrc != TB376FC_VPU_OK) {
                            rc = qrc;
                            pscAborted = true;
                            break;
                        }
                        sess->dpb_next_base_index = nextBase + deltaSlots;
                        sess->dpb_slot_count = wantSlots;
                    }
                }
            }
            /* Prevent DMA overrun / SMMU fault if caller output buffer is smaller than new PSC layout! */
            if (out_bytes < sess->layout.total_bytes) {
                rc = TB376FC_VPU_ERR_BOUNDS;
                pscAborted = true;
                break;
            }
            /* Exact msm_vidc_process_resume (0x34218..0x34260): RESUME payload = 0x0100000c on BOTH ports,
             * sent ONCE per PSC cycle (never duplicated if firmware splits SETTINGS_CHANGE + PSC_LAST)! */
            if (!pscResumeSent) {
                const uint32_t rPorts[2] = { TB376FC_VPU_HFI_PORT_BITSTREAM, TB376FC_VPU_HFI_PORT_RAW };
                const uint32_t resReason = TB376FC_VPU_HFI_CMD_PSC_RESUME_ID;
                for (uint32_t rp = 0u; rp < 2u; ++rp) {
                    if (tb376fc_iris_vpu_hfi_hdr_init(
                            ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), session_id, ctrl->rings.next_header_id++) == TB376FC_VPU_OK &&
                        tb376fc_iris_vpu_hfi_pkt_append(
                            ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), TB376FC_VPU_HFI_CMD_RESUME,
                            TB376FC_VPU_HFI_FLAG_HOST_SESS_CMD, TB376FC_VPU_HFI_PAYLOAD_U32,
                            rPorts[rp], ctrl->rings.next_packet_id++, &resReason, 4u) == TB376FC_VPU_OK) {
                        (void)pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
                    }
                }
                pscResumeSent = true;
            }
        }
        if (rsp.has_psc_crop) {
            const uint32_t cl = rsp.psc_crop_left;
            const uint32_t ct = rsp.psc_crop_top;
            const uint32_t cr = rsp.psc_crop_right;
            const uint32_t cb = rsp.psc_crop_bottom;
            if (cl <= sess->width && cr <= (sess->width - cl) &&
                ct <= sess->height && cb <= (sess->height - ct)) {
                const uint32_t dw = sess->width - cl - cr;
                const uint32_t dh = sess->height - ct - cb;
                if (dw >= TB376FC_VPU_MIN_DIM && dh >= TB376FC_VPU_MIN_DIM &&
                    (dw & 1u) == 0u && (dh & 1u) == 0u) {
                    sess->display_width = dw;
                    sess->display_height = dh;
                    sess->crop_left = cl & ~1u;
                    sess->crop_top = ct & ~1u;
                }
            }
        }
        if (rsp.has_bs_done || (rsp.has_buffer_done && rsp.done_buf.type == TB376FC_VPU_HFI_BUF_BITSTREAM)) {
            gotBsDone = true;
        }
        if (rsp.has_buffer_done && rsp.done_buf.type == TB376FC_VPU_HFI_BUF_RAW) {
            sess->raw_inflight = false;
            written = rsp.done_buf.data_size;
            rawOff = rsp.done_buf.data_offset;
            outFlags = rsp.done_buf.flags;
            outPtsNs = rsp.done_buf.timestamp;
            ctrl->last_raw_bytes = rsp.done_buf.data_size;
            ctrl->last_raw_offset = rsp.done_buf.data_offset;
            ctrl->last_raw_flags = rsp.done_buf.flags;
            if (rsp.done_buf.data_size > 0u) {
                gotRawDone = true;
                if ((rsp.done_buf.flags &
                     (TB376FC_VPU_HFI_BUF_FLAG_WIRE_EOS | TB376FC_VPU_HFI_BUF_FLAG_FW_LAST)) != 0u ||
                    rsp.has_drain_done) {
                    sess->drain_active = false;
                    sess->drain_eos_seen = true;
                    ctrl->last_decode_saw_eos = 1u;
                }
            } else if ((rsp.done_buf.flags & TB376FC_VPU_HFI_BUF_FLAG_WIRE_EOS) != 0u) {
                sawEmptyEosRaw = true;
                sess->drain_active = false;
                sess->drain_eos_seen = true;
                ctrl->last_decode_saw_eos = 1u;
                break;
            } else if (rawRequeues < 2u) {
                /* Firmware flushes empty RAW buffers on PSC (pre-PSC 0x10000000 PSC_LAST and/or
                 * post-PSC 0x20000000 FW_LAST): re-queue RAW so the decoded frame can land! */
                rawRequeues += 1u;
                rawBuf.index = sess->buf_index_seq++;
                if (tb376fc_iris_vpu_hfi_build_buffer(
                        ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), session_id, ctrl->rings.next_header_id++,
                        ctrl->rings.next_packet_id++, TB376FC_VPU_HFI_PORT_RAW, &rawBuf) == TB376FC_VPU_OK &&
                    pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt) == TB376FC_VPU_OK) {
                    sess->raw_inflight = true;
                }
            } else if ((rsp.done_buf.flags & TB376FC_VPU_HFI_BUF_FLAG_FW_LAST) != 0u) {
                /* Exhausted RAW re-queues and firmware still returned 0-byte FW_LAST: terminal empty EOS. */
                sawEmptyEosRaw = true;
                sess->drain_active = false;
                sess->drain_eos_seen = true;
                ctrl->last_decode_saw_eos = 1u;
                break;
            }
        }
        if (rsp.has_drain_done && !gotRawDone && sawEmptyEosRaw) {
            sess->drain_active = false;
            sess->drain_eos_seen = true;
            break;
        }
    }

    /* Ensure firmware's BITSTREAM BUFFER_DONE has been drained before unmapping nalIova so
     * sequential multi-frame decodes (including when an older DPB frame lands in RAW ahead of
     * the current AU's Stage-1 completion) never hit a late SMMU read fault. */
    if (rc == TB376FC_VPU_OK && gotRawDone && !gotBsDone) {
        if (popParkedBsDoneForSession(ctrl, session_id)) {
            gotBsDone = true;
        }
    }
    if (rc == TB376FC_VPU_OK && gotRawDone && !gotBsDone) {
        uint32_t bEmpty = 0u;
        uint32_t bParked = 0u;
        while (bEmpty < 300u && bParked < 64u) {
            uint32_t got = 0u;
            const int brc = tb376fc_iris_vpu_hfi_queue_pop(
                &ctrl->rings, TB376FC_VPU_HFI_QID_MSGQ, ctrl->hfi_rx_pkt, sizeof(ctrl->hfi_rx_pkt), &got, &ctrl->mmio);
            if (brc == TB376FC_VPU_OK) {
                ctrl->irq_count += 1u;
                Tb376fcVpuHfiParsedMsg brsp;
                if (tb376fc_iris_vpu_hfi_parse_msg(ctrl->hfi_rx_pkt, got, &brsp) == TB376FC_VPU_OK) {
                    const bool matchesSid = (brsp.session_id == session_id || brsp.session_id == 0u);
                    const bool isBsDone =
                        brsp.has_bs_done ||
                        (brsp.has_buffer_done && brsp.done_buf.type == TB376FC_VPU_HFI_BUF_BITSTREAM);
                    const bool carriesOtherEvents =
                        (brsp.has_buffer_done && brsp.done_buf.type == TB376FC_VPU_HFI_BUF_RAW) ||
                        brsp.has_psc_event || brsp.has_drain_done || brsp.has_error;
                    if (matchesSid && isBsDone) {
                        if (carriesOtherEvents) {
                            (void)parkPacketForSession(ctrl, session_id, ctrl->hfi_rx_pkt, got);
                        }
                        gotBsDone = true;
                        break;
                    }
                    if (brsp.session_id != 0u) {
                        (void)parkPacketForSession(ctrl, brsp.session_id, ctrl->hfi_rx_pkt, got);
                    }
                }
                bParked += 1u;
                continue;
            }
            if (brc != TB376FC_VPU_ERR_HFI_EMPTY) break;
            bEmpty += 1u;
            if (bEmpty < 300u) mmioUdelay(&ctrl->mmio, 100u);
        }
    }

    bool safeToUnmapNal = true;
    if (pscAborted || (!gotRawDone && !bufferedInDpb && !sawEmptyEosRaw)) {
        /* Preserve the failing HFI response & DBGQ (Q2) text across STOP teardown so diagnostics
         * report the exact firmware error instead of the subsequent HFI_CMD_STOP ACK! */
        const uint32_t savedType = ctrl->last_rsp_type;
        const uint32_t savedFlags = ctrl->last_rsp_flags;
        const uint32_t savedPort = ctrl->last_rsp_port;
        const uint32_t savedErr = ctrl->last_rsp_err;
        const uint32_t savedPkts = ctrl->last_rsp_pkts;
        /* FW may still hold queued RAW/BITSTREAM buffers (on PSC abort, timeout, HW error, or
         * RX loop exhaustion): STOP both ports and require ACKs before unmapping live IOVAs. */
        int stopRawRc = sendSessionCmdWithFlags(
            ctrl, session_id, TB376FC_VPU_HFI_CMD_STOP,
            TB376FC_VPU_HFI_FLAG_HOST_CMD_STD, TB376FC_VPU_HFI_PORT_RAW);
        if (stopRawRc == TB376FC_VPU_OK) {
            stopRawRc = waitForSessionCmdAck(
                ctrl, session_id, TB376FC_VPU_HFI_CMD_STOP,
                TB376FC_VPU_HFI_PORT_RAW, TB376FC_VPU_TEARDOWN_STOP_POLLS, false);
        }
        int stopInRc = sendSessionCmdWithFlags(
            ctrl, session_id, TB376FC_VPU_HFI_CMD_STOP,
            TB376FC_VPU_HFI_FLAG_HOST_CMD_STD, TB376FC_VPU_HFI_PORT_BITSTREAM);
        if (stopInRc == TB376FC_VPU_OK) {
            stopInRc = waitForSessionCmdAck(
                ctrl, session_id, TB376FC_VPU_HFI_CMD_STOP,
                TB376FC_VPU_HFI_PORT_BITSTREAM, TB376FC_VPU_TEARDOWN_STOP_POLLS, false);
        }
        (void)drainSessionMsgQueue(ctrl, session_id, 32u, false);
        ctrl->last_rsp_type = savedType;
        ctrl->last_rsp_flags = savedFlags;
        ctrl->last_rsp_port = savedPort;
        ctrl->last_rsp_err = savedErr;
        ctrl->last_rsp_pkts = savedPkts;
        sess->started = false;
        sess->drain_active = false;
        sess->drain_eos_seen = false;
        if (stopRawRc != TB376FC_VPU_OK || stopInRc != TB376FC_VPU_OK) {
            /* Fail-closed: do not unmap live IOVAs while Xtensa may still DMA into them;
             * record stuck IOVAs so the caller can force-reset PAS_ID=9 + VideoCC before freeing. */
            safeToUnmapNal = false;
            sess->quiesce_dirty = true;
            sess->stuck_nal_iova = nalIova;
            sess->stuck_nal_bytes = nal_bytes;
            ctrl->dma_quiesce_required = true;
            ctrl->stuck_out_iova = outIova;
            ctrl->stuck_out_bytes = out_bytes;
            ctrl->stuck_nal_iova = nalIova;
            ctrl->stuck_nal_bytes = nal_bytes;
        } else {
            unmapSessionRaw(ctrl, sess);
        }
    }

    if (gotRawDone) {
        mmioInval(&ctrl->mmio, out_va, out_pa, out_bytes);
    }
    if (safeToUnmapNal) {
        if (pscDpbGrown && gVpuDpbOps.release_superseded_dpb) {
            /* PSC flush & switchover complete (decoded/buffered at new res or both ports cleanly STOPPED):
             * reclaim superseded smaller DPB pools so multi-PSC growth never leaks dpbPools[]. */
            gVpuDpbOps.release_superseded_dpb(gVpuDpbOps.ctx, session_id);
        }
        if (ctrl->mmio.smmu_hw_unmap) {
            const uint32_t nalAligned = alignUpU32(nal_bytes, 4096u);
            (void)ctrl->mmio.smmu_hw_unmap(ctrl->mmio.ctx, ctrl->smmu_cmdq.bank, nalIova, nalAligned);
        }
        (void)tb376fc_iris_vpu_smmu_unmap(&ctrl->smmu_cmdq, nalIova, nal_bytes);
    }

    const uint32_t dispW =
        (sess->display_width >= TB376FC_VPU_MIN_DIM && sess->display_width <= sess->width)
            ? sess->display_width : sess->layout.width;
    const uint32_t dispH =
        (sess->display_height >= TB376FC_VPU_MIN_DIM && sess->display_height <= sess->height)
            ? sess->display_height : sess->layout.height;
    const uint64_t uvCropOff =
        static_cast<uint64_t>(sess->crop_top >> 1) * static_cast<uint64_t>(sess->layout.uv_stride) +
        static_cast<uint64_t>(sess->crop_left & ~1u);

    if (rc == TB376FC_VPU_OK && !gotRawDone && !bufferedInDpb) rc = TB376FC_VPU_ERR_TIMEOUT;
    if (rc == TB376FC_VPU_OK && gotRawDone) {
        sess->frames_decoded += 1u;
        ctrl->frames_decoded_total += 1u;
        tb376fc_iris_vpu_frames_decoded = ctrl->frames_decoded_total;
        out_res->status = TB376FC_VPU_OK;
        out_res->session_id = session_id;
        out_res->width = dispW;
        out_res->height = dispH;
        out_res->y_stride = sess->layout.y_stride;
        out_res->uv_stride = sess->layout.uv_stride;
        out_res->uv_offset = sess->layout.uv_offset + rawOff + uvCropOff;
        out_res->bytes_written = written;
        out_res->pts_ns = outPtsNs;
        out_res->flags = outFlags;
        out_res->psc_changed = pscChanged;
    } else if (rc == TB376FC_VPU_OK && bufferedInDpb) {
        sess->buffered_returns += 1u;
        out_res->status = TB376FC_VPU_OK;
        out_res->session_id = session_id;
        out_res->width = dispW;
        out_res->height = dispH;
        out_res->y_stride = sess->layout.y_stride;
        out_res->uv_stride = sess->layout.uv_stride;
        out_res->uv_offset = sess->layout.uv_offset + uvCropOff;
        out_res->bytes_written = 0ull;
        out_res->pts_ns = 0ull;
        out_res->flags = 0u;
        out_res->psc_changed = pscChanged;
    } else {
        out_res->status = rc;
        out_res->session_id = session_id;
        out_res->width = dispW;
        out_res->height = dispH;
        out_res->y_stride = sess->layout.y_stride;
        out_res->uv_stride = sess->layout.uv_stride;
        out_res->uv_offset = sess->layout.uv_offset + uvCropOff;
        out_res->psc_changed = pscChanged;
    }
    return rc;
}

int tb376fc_iris_vpu_ctrl_drain_frame(
    Tb376fcVpuController *ctrl,
    uint32_t session_id,
    uint8_t *out_va,
    uint64_t out_pa,
    uint32_t out_bytes,
    Tb376fcVpuDecodeResult *out_res) {
    if (!ctrl || !out_va || !out_res) return TB376FC_VPU_ERR_ARG;
    vpuZero(out_res, sizeof(*out_res));
    Tb376fcVpuSession *sess = findSession(ctrl, session_id);
    if (!sess || !sess->started || sess->orphaned) return TB376FC_VPU_ERR_SESSION;
    if (out_bytes < sess->layout.total_bytes) return TB376FC_VPU_ERR_BOUNDS;

    const uint32_t dispW =
        (sess->display_width >= TB376FC_VPU_MIN_DIM && sess->display_width <= sess->width)
            ? sess->display_width : sess->layout.width;
    const uint32_t dispH =
        (sess->display_height >= TB376FC_VPU_MIN_DIM && sess->display_height <= sess->height)
            ? sess->display_height : sess->layout.height;
    const uint64_t uvCropOff =
        static_cast<uint64_t>(sess->crop_top >> 1) * static_cast<uint64_t>(sess->layout.uv_stride) +
        static_cast<uint64_t>(sess->crop_left & ~1u);

    if (sess->drain_eos_seen && !sess->raw_inflight) {
        /* Terminal WIRE_EOS / FW_LAST was already observed on the final drained frame;
         * return clean 0-byte EOF immediately without queuing a stray RAW buffer! */
        sess->drain_active = false;
        ctrl->last_raw_bytes = 0u;
        ctrl->last_raw_offset = 0u;
        ctrl->last_raw_flags = TB376FC_VPU_HFI_BUF_FLAG_WIRE_EOS;
        ctrl->last_decode_msgs = 0u;
        ctrl->last_decode_saw_eos = 1u;
        out_res->status = TB376FC_VPU_OK;
        out_res->session_id = session_id;
        out_res->width = dispW;
        out_res->height = dispH;
        out_res->y_stride = sess->layout.y_stride;
        out_res->uv_stride = sess->layout.uv_stride;
        out_res->uv_offset = sess->layout.uv_offset + uvCropOff;
        out_res->bytes_written = 0ull;
        out_res->pts_ns = 0ull;
        out_res->flags = TB376FC_VPU_HFI_BUF_FLAG_WIRE_EOS;
        out_res->psc_changed = 0u;
        return TB376FC_VPU_OK;
    }

    int rc = ensureSessionRawMapped(ctrl, sess, out_pa, out_bytes);
    if (rc != TB376FC_VPU_OK) return rc;
    const uint64_t outIova = sess->raw_iova;

    ctrl->last_nal_iova = 0ull;
    ctrl->last_out_iova = outIova;
    ctrl->last_scr_iova = sess->scratch_iova;
    ctrl->last_dpb0_iova = sess->dpb0_iova;

    if (!sess->raw_inflight) {
        mmioClean(&ctrl->mmio, out_va, out_pa, out_bytes);
        mmioDsb(&ctrl->mmio);
        Tb376fcVpuHfiBuffer rawBuf;
        vpuZero(&rawBuf, sizeof(rawBuf));
        rawBuf.type = TB376FC_VPU_HFI_BUF_RAW;
        rawBuf.index = sess->buf_index_seq++;
        rawBuf.base_address = outIova;
        rawBuf.buffer_size = out_bytes;
        rawBuf.timestamp = 0ull;
        rawBuf.flags = TB376FC_VPU_HFI_BUF_FLAG_CB_NON_SEC_PXL;
        rc = tb376fc_iris_vpu_hfi_build_buffer(
            ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), session_id, ctrl->rings.next_header_id++,
            ctrl->rings.next_packet_id++, TB376FC_VPU_HFI_PORT_RAW, &rawBuf);
        if (rc == TB376FC_VPU_OK) rc = pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
        if (rc == TB376FC_VPU_OK) sess->raw_inflight = true;
    }
    if (rc == TB376FC_VPU_OK && !sess->drain_active) {
        rc = tb376fc_iris_vpu_hfi_hdr_init(
            ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), session_id, ctrl->rings.next_header_id++);
        if (rc == TB376FC_VPU_OK) {
            rc = tb376fc_iris_vpu_hfi_pkt_append(
                ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), TB376FC_VPU_HFI_CMD_DRAIN,
                TB376FC_VPU_HFI_FLAG_HOST_CMD_STD, TB376FC_VPU_HFI_PAYLOAD_NONE,
                TB376FC_VPU_HFI_PORT_BITSTREAM, ctrl->rings.next_packet_id++, nullptr, 0u);
        }
        if (rc == TB376FC_VPU_OK) rc = pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
        if (rc == TB376FC_VPU_OK) sess->drain_active = true;
    }

    bool gotRawDone = false;
    bool drainComplete = false;
    uint64_t written = 0ull;
    uint64_t outPtsNs = 0ull;
    uint32_t rawOff = 0u;
    uint32_t outFlags = 0u;
    ctrl->last_raw_bytes = 0u;
    ctrl->last_raw_offset = 0u;
    ctrl->last_raw_flags = 0u;
    ctrl->last_decode_msgs = 0u;
    ctrl->last_decode_saw_eos = 0u;

    for (uint32_t step = 0u; rc == TB376FC_VPU_OK && step < 64u && !gotRawDone && !drainComplete; ++step) {
        Tb376fcVpuHfiParsedMsg rsp;
        rc = pollMsgQueue(ctrl, session_id, 4000u, &rsp);
        if (rc != TB376FC_VPU_OK) break;
        ctrl->last_decode_msgs += 1u;
        if (rsp.has_error) { rc = TB376FC_VPU_ERR_HW_ERROR; break; }
        if (rsp.has_buffer_done && rsp.done_buf.type == TB376FC_VPU_HFI_BUF_RAW) {
            sess->raw_inflight = false;
            written = rsp.done_buf.data_size;
            rawOff = rsp.done_buf.data_offset;
            outFlags = rsp.done_buf.flags;
            outPtsNs = rsp.done_buf.timestamp;
            ctrl->last_raw_bytes = rsp.done_buf.data_size;
            ctrl->last_raw_offset = rsp.done_buf.data_offset;
            ctrl->last_raw_flags = rsp.done_buf.flags;
            const bool isTerminalRaw =
                ((rsp.done_buf.flags &
                  (TB376FC_VPU_HFI_BUF_FLAG_WIRE_EOS | TB376FC_VPU_HFI_BUF_FLAG_FW_LAST)) != 0u) ||
                rsp.has_drain_done;
            if (rsp.done_buf.data_size > 0u) {
                gotRawDone = true;
                if (isTerminalRaw) {
                    sess->drain_active = false;
                    sess->drain_eos_seen = true;
                    ctrl->last_decode_saw_eos = 1u;
                }
            } else if (isTerminalRaw) {
                drainComplete = true;
                sess->drain_active = false;
                sess->drain_eos_seen = true;
                ctrl->last_decode_saw_eos = 1u;
            }
        } else if (rsp.has_drain_done) {
            /* If firmware signaled DRAIN_DONE while RAW is still inflight, briefly wait for an
             * accompanying RAW BUFFER_DONE (final frame or 0-byte EOS) and reconcile raw_inflight. */
            if (sess->raw_inflight) {
                for (uint32_t dStep = 0u; dStep < 4u && sess->raw_inflight; ++dStep) {
                    Tb376fcVpuHfiParsedMsg postRsp;
                    const int prc = pollMsgQueue(ctrl, session_id, 200u, &postRsp);
                    if (prc != TB376FC_VPU_OK) {
                        break;
                    }
                    ctrl->last_decode_msgs += 1u;
                    if (postRsp.has_error) {
                        rc = TB376FC_VPU_ERR_HW_ERROR;
                        break;
                    }
                    if (postRsp.has_buffer_done && postRsp.done_buf.type == TB376FC_VPU_HFI_BUF_RAW) {
                        sess->raw_inflight = false;
                        written = postRsp.done_buf.data_size;
                        rawOff = postRsp.done_buf.data_offset;
                        outFlags = postRsp.done_buf.flags;
                        outPtsNs = postRsp.done_buf.timestamp;
                        ctrl->last_raw_bytes = postRsp.done_buf.data_size;
                        ctrl->last_raw_offset = postRsp.done_buf.data_offset;
                        ctrl->last_raw_flags = postRsp.done_buf.flags;
                        if (postRsp.done_buf.data_size > 0u) {
                            gotRawDone = true;
                            if (rsp.primary_type == TB376FC_VPU_HFI_INFO_DRAIN_LAST ||
                                ((postRsp.done_buf.flags &
                                  (TB376FC_VPU_HFI_BUF_FLAG_WIRE_EOS | TB376FC_VPU_HFI_BUF_FLAG_FW_LAST)) != 0u)) {
                                sess->drain_active = false;
                                sess->drain_eos_seen = true;
                                ctrl->last_decode_saw_eos = 1u;
                            }
                        } else {
                            drainComplete = true;
                            sess->drain_active = false;
                            sess->drain_eos_seen = true;
                            ctrl->last_decode_saw_eos = 1u;
                        }
                        break;
                    }
                }
            }
            if (rc == TB376FC_VPU_OK && !gotRawDone) {
                sess->raw_inflight = false;
                drainComplete = true;
                sess->drain_active = false;
                sess->drain_eos_seen = true;
                ctrl->last_decode_saw_eos = 1u;
            }
        }
    }

    if (rc != TB376FC_VPU_OK || (!gotRawDone && !drainComplete)) {
        if (rc == TB376FC_VPU_OK) rc = TB376FC_VPU_ERR_TIMEOUT;
        const uint32_t savedType = ctrl->last_rsp_type;
        const uint32_t savedFlags = ctrl->last_rsp_flags;
        const uint32_t savedPort = ctrl->last_rsp_port;
        const uint32_t savedErr = ctrl->last_rsp_err;
        const uint32_t savedPkts = ctrl->last_rsp_pkts;
        int stopRawRc = sendSessionCmdWithFlags(
            ctrl, session_id, TB376FC_VPU_HFI_CMD_STOP,
            TB376FC_VPU_HFI_FLAG_HOST_CMD_STD, TB376FC_VPU_HFI_PORT_RAW);
        if (stopRawRc == TB376FC_VPU_OK) {
            stopRawRc = waitForSessionCmdAck(
                ctrl, session_id, TB376FC_VPU_HFI_CMD_STOP,
                TB376FC_VPU_HFI_PORT_RAW, TB376FC_VPU_TEARDOWN_STOP_POLLS, false);
        }
        int stopInRc = sendSessionCmdWithFlags(
            ctrl, session_id, TB376FC_VPU_HFI_CMD_STOP,
            TB376FC_VPU_HFI_FLAG_HOST_CMD_STD, TB376FC_VPU_HFI_PORT_BITSTREAM);
        if (stopInRc == TB376FC_VPU_OK) {
            stopInRc = waitForSessionCmdAck(
                ctrl, session_id, TB376FC_VPU_HFI_CMD_STOP,
                TB376FC_VPU_HFI_PORT_BITSTREAM, TB376FC_VPU_TEARDOWN_STOP_POLLS, false);
        }
        (void)drainSessionMsgQueue(ctrl, session_id, 32u, false);
        ctrl->last_rsp_type = savedType;
        ctrl->last_rsp_flags = savedFlags;
        ctrl->last_rsp_port = savedPort;
        ctrl->last_rsp_err = savedErr;
        ctrl->last_rsp_pkts = savedPkts;
        sess->started = false;
        sess->drain_active = false;
        sess->drain_eos_seen = false;
        if (stopRawRc != TB376FC_VPU_OK || stopInRc != TB376FC_VPU_OK) {
            sess->quiesce_dirty = true;
            ctrl->dma_quiesce_required = true;
            ctrl->stuck_out_iova = outIova;
            ctrl->stuck_out_bytes = out_bytes;
        } else {
            unmapSessionRaw(ctrl, sess);
        }
    }

    if (rc == TB376FC_VPU_OK && gotRawDone) {
        mmioInval(&ctrl->mmio, out_va, out_pa, out_bytes);
        sess->frames_decoded += 1u;
        ctrl->frames_decoded_total += 1u;
        tb376fc_iris_vpu_frames_decoded = ctrl->frames_decoded_total;
        out_res->status = TB376FC_VPU_OK;
        out_res->session_id = session_id;
        out_res->width = dispW;
        out_res->height = dispH;
        out_res->y_stride = sess->layout.y_stride;
        out_res->uv_stride = sess->layout.uv_stride;
        out_res->uv_offset = sess->layout.uv_offset + rawOff + uvCropOff;
        out_res->bytes_written = written;
        out_res->pts_ns = outPtsNs;
        out_res->flags = outFlags;
        out_res->psc_changed = 0u;
    } else if (rc == TB376FC_VPU_OK && drainComplete) {
        out_res->status = TB376FC_VPU_OK;
        out_res->session_id = session_id;
        out_res->width = dispW;
        out_res->height = dispH;
        out_res->y_stride = sess->layout.y_stride;
        out_res->uv_stride = sess->layout.uv_stride;
        out_res->uv_offset = sess->layout.uv_offset + uvCropOff;
        out_res->bytes_written = 0ull;
        out_res->pts_ns = 0ull;
        out_res->flags = outFlags | TB376FC_VPU_HFI_BUF_FLAG_WIRE_EOS;
        out_res->psc_changed = 0u;
    } else {
        out_res->status = rc;
        out_res->session_id = session_id;
        out_res->width = dispW;
        out_res->height = dispH;
        out_res->y_stride = sess->layout.y_stride;
        out_res->uv_stride = sess->layout.uv_stride;
        out_res->uv_offset = sess->layout.uv_offset + uvCropOff;
    }
    return rc;
}

static uint32_t drainSessionMsgQueue(
    Tb376fcVpuController *ctrl,
    uint32_t sessionId,
    uint32_t maxPkts,
    bool drainDbgq) {
    if (!ctrl || !ctrl->rings.initialized) return 0u;
    uint32_t drained = 0u;
    if (sessionId != 0u) {
        clearPendingQueueForSid(ctrl, sessionId);
    }
    const bool otherActive = (sessionId != 0u) && hasOtherActiveSessions(ctrl, sessionId);
    for (uint32_t n = 0u; n < maxPkts; ++n) {
        bool any = false;
        if (!otherActive || !anyOtherPendingFull(ctrl, sessionId)) {
            uint32_t got = 0u;
            if (tb376fc_iris_vpu_hfi_queue_pop(
                    &ctrl->rings, TB376FC_VPU_HFI_QID_MSGQ, ctrl->hfi_rx_pkt, sizeof(ctrl->hfi_rx_pkt), &got, &ctrl->mmio) == TB376FC_VPU_OK) {
                ctrl->irq_count += 1u;
                any = true;
                if (otherActive) {
                    Tb376fcVpuHfiParsedMsg msg;
                    if (tb376fc_iris_vpu_hfi_parse_msg(ctrl->hfi_rx_pkt, got, &msg) == TB376FC_VPU_OK &&
                        msg.session_id != 0u && msg.session_id != sessionId) {
                        (void)parkPacketForSession(ctrl, msg.session_id, ctrl->hfi_rx_pkt, got);
                    } else {
                        ++drained;
                    }
                } else {
                    ++drained;
                }
            }
        }
        if (drainDbgq) {
            uint32_t dbgGot = 0u;
            if (tb376fc_iris_vpu_hfi_queue_pop(
                    &ctrl->rings, TB376FC_VPU_HFI_QID_DBGQ, ctrl->hfi_rx_pkt, sizeof(ctrl->hfi_rx_pkt), &dbgGot, &ctrl->mmio) == TB376FC_VPU_OK) {
                ++drained;
                any = true;
            }
        }
        if (!any) break;
    }
    return drained;
}

static uint32_t drainMsgAndDbgQueues(Tb376fcVpuController *ctrl, uint32_t maxPkts) {
    clearAllPendingQueues(ctrl);
    return drainSessionMsgQueue(ctrl, 0u, maxPkts, true);
}

static int sendSessionCmdWithFlags(
    Tb376fcVpuController *ctrl, uint32_t session_id, uint32_t cmd_type, uint32_t flags, uint32_t port) {
    int rc = tb376fc_iris_vpu_hfi_hdr_init(ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), session_id, ctrl->rings.next_header_id++);
    if (rc != TB376FC_VPU_OK) return rc;
    rc = tb376fc_iris_vpu_hfi_pkt_append(
        ctrl->hfi_tx_pkt, sizeof(ctrl->hfi_tx_pkt), cmd_type, flags, TB376FC_VPU_HFI_PAYLOAD_NONE,
        port, ctrl->rings.next_packet_id++, nullptr, 0u);
    if (rc != TB376FC_VPU_OK) return rc;
    return pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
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
    uint32_t maxPolls,
    bool drainDbgq) {
    if (!ctrl || !ctrl->rings.initialized) return TB376FC_VPU_ERR_STATE;
    uint32_t emptyPolls = 0u;
    uint32_t poppedMsgs = 0u;
    while (poppedMsgs < 128u) {
        uint32_t got = 0u;
        int rc = TB376FC_VPU_ERR_HFI_EMPTY;
        if (sessionId != 0u &&
            popParkedPacketForSession(ctrl, sessionId, ctrl->hfi_rx_pkt, sizeof(ctrl->hfi_rx_pkt), &got)) {
            rc = TB376FC_VPU_OK;
        } else {
            rc = tb376fc_iris_vpu_hfi_queue_pop(
                &ctrl->rings, TB376FC_VPU_HFI_QID_MSGQ, ctrl->hfi_rx_pkt, sizeof(ctrl->hfi_rx_pkt), &got, &ctrl->mmio);
            if (rc == TB376FC_VPU_OK) {
                ctrl->irq_count += 1u;
            }
        }
        if (rc == TB376FC_VPU_OK) {
            poppedMsgs += 1u;
            Tb376fcVpuHfiParsedMsg rsp;
            if (tb376fc_iris_vpu_hfi_parse_msg(ctrl->hfi_rx_pkt, got, &rsp) == TB376FC_VPU_OK) {
                if (sessionId != 0u && rsp.session_id != 0u && rsp.session_id != sessionId) {
                    (void)parkPacketForSession(ctrl, rsp.session_id, ctrl->hfi_rx_pkt, got);
                    continue;
                }
                ctrl->last_rsp_type = rsp.primary_type;
                ctrl->last_rsp_flags = rsp.primary_flags;
                ctrl->last_rsp_port = rsp.primary_port;
                ctrl->last_rsp_err = rsp.error_code;
                ctrl->last_rsp_pkts = rsp.num_packets;
                bool ackFailed = false;
                if (hfiBundleMatchesAck(ctrl->hfi_rx_pkt, got, sessionId, expectType, expectPort, &ackFailed)) {
                    return ackFailed ? TB376FC_VPU_ERR_SESSION : TB376FC_VPU_OK;
                }
            }
            continue;
        }
        if (rc != TB376FC_VPU_ERR_HFI_EMPTY) return rc;
        if (drainDbgq) {
            uint32_t dbgGot = 0u;
            (void)tb376fc_iris_vpu_hfi_queue_pop(
                &ctrl->rings, TB376FC_VPU_HFI_QID_DBGQ, ctrl->hfi_rx_pkt, sizeof(ctrl->hfi_rx_pkt), &dbgGot, &ctrl->mmio);
        }
        if (emptyPolls >= maxPolls) {
            break;
        }
        mmioUdelay(&ctrl->mmio, TB376FC_VPU_TEARDOWN_ACK_STEP_US);
        emptyPolls += 1u;
    }
    return TB376FC_VPU_ERR_TIMEOUT;
}

static int drainDestroySessionCore(
    Tb376fcVpuController *ctrl,
    uint32_t session_id,
    bool allowDeferredReset,
    bool escalateFailureToReset,
    bool *out_force_reset) {
    if (out_force_reset) *out_force_reset = false;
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
                        (void)drainSessionMsgQueue(ctrl, session_id, 32u, true);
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
                (void)drainSessionMsgQueue(ctrl, session_id, 32u, true);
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
        (void)drainSessionMsgQueue(ctrl, session_id, 32u, true);
    }

    if (closeRc != TB376FC_VPU_OK) {
        /* Fail-closed: FW did NOT confirm HFI_CMD_CLOSE — keep session active, DPB & CB12 scratch mapped! */
        ctrl->last_status = closeRc;
        if (hasOtherHealthyActiveSessions(ctrl, session_id)) {
            /* Detach client ownership and mark orphaned so healthy session count excludes it;
             * deferred force_reset() will reclaim this slot once the last healthy session closes. */
            sess->orphaned = true;
            sess->started = false;
            sess->owner_client_id = 0u;
            clearPendingQueueSlot(ctrl, static_cast<uint32_t>(sIdx));
            recomputeDmaQuiesceRequired(ctrl);
        } else if (escalateFailureToReset) {
            sess->orphaned = true;
            sess->started = false;
            sess->owner_client_id = 0u;
            clearPendingQueueSlot(ctrl, static_cast<uint32_t>(sIdx));
            recomputeDmaQuiesceRequired(ctrl);
            const int resetRc = tb376fc_iris_vpu_ctrl_force_reset(ctrl);
            if (out_force_reset) *out_force_reset = (resetRc == TB376FC_VPU_OK);
            return resetRc;
        }
        return closeRc;
    }

    if (ctrl->stuck_out_iova != 0ull && ctrl->stuck_out_iova == sess->raw_iova) {
        ctrl->stuck_out_iova = 0ull;
        ctrl->stuck_out_bytes = 0u;
    }
    unmapSessionRaw(ctrl, sess);
    unmapSessionStuckNal(ctrl, sess);
    if (gVpuDpbOps.release_dpb) {
        gVpuDpbOps.release_dpb(gVpuDpbOps.ctx, session_id);
    }
    if (gVpuScratchOps.release_scratch) {
        gVpuScratchOps.release_scratch(gVpuScratchOps.ctx, session_id);
    }
    clearPendingQueueSlot(ctrl, static_cast<uint32_t>(sIdx));
    vpuZero(sess, sizeof(*sess));
    recomputeDmaQuiesceRequired(ctrl);

    if (allowDeferredReset &&
        countHealthyActiveSessions(ctrl) == 0u &&
        (hasOrphanedSessions(ctrl) || ctrl->dma_quiesce_required)) {
        const int resetRc = tb376fc_iris_vpu_ctrl_force_reset(ctrl);
        if (out_force_reset) *out_force_reset = (resetRc == TB376FC_VPU_OK);
        return resetRc;
    }
    return TB376FC_VPU_OK;
}

int tb376fc_iris_vpu_ctrl_drain_destroy_session(
    Tb376fcVpuController *ctrl, uint32_t session_id) {
    return drainDestroySessionCore(ctrl, session_id, true, false, nullptr);
}

int tb376fc_iris_vpu_ctrl_drain_destroy_session_ex(
    Tb376fcVpuController *ctrl, uint32_t session_id, bool *out_force_reset) {
    return drainDestroySessionCore(ctrl, session_id, true, true, out_force_reset);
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
        if (ctrl->sessions[i].active &&
            !ctrl->sessions[i].orphaned &&
            ctrl->sessions[i].owner_client_id == owner_client_id) {
            const int drc = drainDestroySessionCore(
                ctrl, ctrl->sessions[i].session_id, false, false, nullptr);
            if (drc == TB376FC_VPU_OK) {
                closedCount += 1u;
            } else {
                ctrl->sessions[i].orphaned = true;
                ctrl->sessions[i].started = false;
                ctrl->sessions[i].owner_client_id = 0u;
                clearPendingQueueSlot(ctrl, i);
                recomputeDmaQuiesceRequired(ctrl);
                if (firstErr == TB376FC_VPU_OK) {
                    firstErr = drc;
                }
            }
        }
    }
    if (out_closed_count) *out_closed_count = closedCount;

    /* Whenever healthy (non-orphaned) active sessions reach 0 AND (any orphaned session
     * exists OR dma_quiesce_required is set), execute deferred force_reset() so orphaned
     * slots and stuck DMA mappings are reclaimed and idle collapse / S2Idle stay unblocked. */
    if (countHealthyActiveSessions(ctrl) == 0u &&
        (hasOrphanedSessions(ctrl) || ctrl->dma_quiesce_required)) {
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
    vpuCopy(ctrl->hfi_tx_pkt, pcWords, sizeof(pcWords));
    int rc = pushAndDoorbell(ctrl, ctrl->hfi_tx_pkt);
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
            const int drc = drainDestroySessionCore(ctrl, ctrl->sessions[i].session_id, false, false, nullptr);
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
    clearAllPendingQueues(ctrl);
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
            if (ctrl->sessions[i].raw_iova != 0ull &&
                ctrl->sessions[i].raw_iova != ctrl->stuck_out_iova) {
                unmapSessionRaw(ctrl, &ctrl->sessions[i]);
            }
            if (ctrl->sessions[i].stuck_nal_iova != 0ull &&
                ctrl->sessions[i].stuck_nal_bytes > 0u &&
                ctrl->sessions[i].stuck_nal_iova != ctrl->stuck_nal_iova) {
                unmapSessionStuckNal(ctrl, &ctrl->sessions[i]);
            }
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
    clearAllPendingQueues(ctrl);
    tb376fc_iris_vpu_fw_booted = 0u;
    tb376fc_iris_vpu_ctrl_unmap_scratch(ctrl);
    return TB376FC_VPU_OK;
}

bool tb376fc_iris_vpu_ctrl_should_force_reset_on_quiesce(
    const Tb376fcVpuController *ctrl,
    uint32_t owner_client_id) {
    if (!ctrl || !ctrl->dma_quiesce_required) {
        return false;
    }
    for (uint32_t i = 0u; i < TB376FC_VPU_MAX_SESSIONS; ++i) {
        if (ctrl->sessions[i].active &&
            !ctrl->sessions[i].orphaned &&
            ctrl->sessions[i].owner_client_id != owner_client_id) {
            return false;
        }
    }
    return true;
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
