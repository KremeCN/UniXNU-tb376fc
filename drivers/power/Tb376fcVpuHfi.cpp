/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * HFI v4 3-queue lock-free ring transport & packet builders/parser.
 */
#include "Tb376fcVpuInternal.h"

using namespace tb376fc_vpu_detail;

extern "C" {

static Tb376fcVpuHfiQueueHeader *getQhdr(Tb376fcVpuHfiRings *rings, uint32_t qid) {
    if (!rings || !rings->base_va || qid >= TB376FC_VPU_HFI_NUM_QUEUES) return nullptr;
    const size_t off = static_cast<size_t>(rings->qhdr0_offset) +
                       static_cast<size_t>(qid) * sizeof(Tb376fcVpuHfiQueueHeader);
    if (off + sizeof(Tb376fcVpuHfiQueueHeader) > rings->total_bytes) return nullptr;
    return reinterpret_cast<Tb376fcVpuHfiQueueHeader *>(rings->base_va + off);
}

int tb376fc_iris_vpu_hfi_rings_init(
    Tb376fcVpuHfiRings *rings,
    void *mem_va,
    uint64_t mem_pa,
    uint32_t mem_iova,
    size_t mem_bytes,
    uint32_t qhdr0_offset,
    uint32_t q_dwords,
    uint32_t sfr_iova) {
    if (!rings || !mem_va || q_dwords < 64u) return TB376FC_VPU_ERR_ARG;
    if (qhdr0_offset < sizeof(Tb376fcVpuHfiQtblHeader) || (qhdr0_offset & 3u) != 0u) {
        return TB376FC_VPU_ERR_ARG;
    }
    const uint32_t qBytes = q_dwords * 4u;
    const uint32_t hdrEnd = qhdr0_offset + TB376FC_VPU_HFI_NUM_QUEUES * TB376FC_VPU_HFI_QHDR_BYTES;
    /* Match venus_hfi_queue_init (0x57524): Iris 3.3 full UC places Q0 immediately at hdrEnd (0x1c8) */
    const uint32_t q0Off = (qhdr0_offset == TB376FC_VPU_HFI_QTBL_QHDR0_IRIS33)
        ? hdrEnd
        : alignUpU32(hdrEnd, 4096u);
    const size_t need = static_cast<size_t>(q0Off) + static_cast<size_t>(qBytes) * TB376FC_VPU_HFI_NUM_QUEUES;
    if (need > mem_bytes) return TB376FC_VPU_ERR_NOMEM;

    vpuZero(rings, sizeof(*rings));
    /* Zero the entire UC region (qtbl + Q0/Q1/Q2 + FW heap/PC save area + SFR) so reused
     * UC memory on idle-collapse re-wake never leaks stale prior-boot firmware state. */
    vpuZero(mem_va, mem_bytes);
    /* Initialize SFR buffer header (hfi_sfr_struct.buf_size = 4096) in trailing 4 KiB page! */
    if (mem_bytes >= need + 4096u) {
        uint8_t *sfrVa = static_cast<uint8_t *>(mem_va) + (mem_bytes - 4096u);
        wrLe32(sfrVa, 4096u);
    }

    rings->base_va = static_cast<uint8_t *>(mem_va);
    rings->base_pa = mem_pa;
    rings->base_iova = mem_iova;
    rings->total_bytes = mem_bytes;
    rings->qhdr0_offset = qhdr0_offset;
    rings->q_dwords = q_dwords;
    rings->sfr_iova = sfr_iova;
    rings->next_header_id = 1u;
    rings->next_packet_id = 1u;

    Tb376fcVpuHfiQtblHeader *qtbl = reinterpret_cast<Tb376fcVpuHfiQtblHeader *>(rings->base_va);
    qtbl->version = 0u;
    qtbl->size = hdrEnd;
    qtbl->qhdr0_offset = qhdr0_offset;
    qtbl->qhdr_size = TB376FC_VPU_HFI_QHDR_BYTES;
    qtbl->num_q = TB376FC_VPU_HFI_NUM_QUEUES;
    qtbl->num_active_q = TB376FC_VPU_HFI_NUM_QUEUES;

    for (uint32_t q = 0u; q < TB376FC_VPU_HFI_NUM_QUEUES; ++q) {
        const uint32_t qOff = q0Off + q * qBytes;
        rings->q_offsets[q] = qOff;
        Tb376fcVpuHfiQueueHeader *qh = getQhdr(rings, q);
        if (!qh) return TB376FC_VPU_ERR_BOUNDS;
        qh->status = TB376FC_VPU_HFI_QHDR_STATUS_ACTIVE;
        qh->start_addr = mem_iova + qOff;
        qh->type = TB376FC_VPU_HFI_QHDR_TYPE_BASE | q;
        qh->q_size = q_dwords;
        qh->pkt_size = 0u;
        qh->rx_wm = 1u;
        qh->tx_wm = 1u;
        /* Match venus_hfi_queue_init (0x57394/573b8/57418): CMDQ/MSGQ rx_req=1, DBGQ rx_req=0, tx_req=0 */
        qh->rx_req = (q == TB376FC_VPU_HFI_QID_CMDQ || q == TB376FC_VPU_HFI_QID_MSGQ) ? 1u : 0u;
        qh->tx_req = 0u;
        qh->read_idx = 0u;
        qh->write_idx = 0u;
    }
    rings->initialized = true;
    return TB376FC_VPU_OK;
}

int tb376fc_iris_vpu_hfi_queue_push(
    Tb376fcVpuHfiRings *rings,
    uint32_t qid,
    const void *pkt,
    uint32_t pkt_bytes,
    const Tb376fcVpuMmioOps *mmio) {
    if (!rings || !rings->initialized || !pkt || qid >= TB376FC_VPU_HFI_NUM_QUEUES) {
        return TB376FC_VPU_ERR_ARG;
    }
    if (pkt_bytes < sizeof(Tb376fcVpuHfiHeader) || (pkt_bytes & 3u) != 0u ||
        pkt_bytes > TB376FC_VPU_HFI_MAX_PACKET_BYTES) {
        return TB376FC_VPU_ERR_HFI_PROTO;
    }
    Tb376fcVpuHfiQueueHeader *qh = getQhdr(rings, qid);
    if (!qh || qh->q_size == 0u || qh->q_size != rings->q_dwords) return TB376FC_VPU_ERR_HFI_PROTO;
    mmioInval(mmio, qh, rings->base_pa + rings->qhdr0_offset + qid * sizeof(*qh), sizeof(*qh));

    const uint32_t qDwords = qh->q_size;
    const uint32_t rIdx = qh->read_idx;
    const uint32_t wIdx = qh->write_idx;
    if (rIdx >= qDwords || wIdx >= qDwords) return TB376FC_VPU_ERR_HFI_PROTO;

    const uint32_t needDw = pkt_bytes / 4u;
    const uint32_t freeDw = (rIdx <= wIdx) ? (qDwords - (wIdx - rIdx) - 1u) : (rIdx - wIdx - 1u);
    if (needDw > freeDw) return TB376FC_VPU_ERR_HFI_FULL;

    uint8_t *ringVa = rings->base_va + rings->q_offsets[qid];
    const uint8_t *src = static_cast<const uint8_t *>(pkt);
    uint32_t cur = wIdx;
    for (uint32_t i = 0u; i < needDw; ++i) {
        vpuCopy(ringVa + static_cast<size_t>(cur) * 4u, src + static_cast<size_t>(i) * 4u, 4u);
        cur += 1u;
        if (cur == qDwords) cur = 0u;
    }
    mmioClean(mmio, ringVa, rings->base_pa + rings->q_offsets[qid], static_cast<size_t>(qDwords) * 4u);
    mmioDsb(mmio);
    qh->write_idx = cur;
    mmioClean(mmio, qh, rings->base_pa + rings->qhdr0_offset + qid * sizeof(*qh), sizeof(*qh));
    mmioDsb(mmio);
    return TB376FC_VPU_OK;
}

int tb376fc_iris_vpu_hfi_queue_pop(
    Tb376fcVpuHfiRings *rings,
    uint32_t qid,
    void *out_pkt,
    uint32_t out_cap,
    uint32_t *out_bytes,
    const Tb376fcVpuMmioOps *mmio) {
    if (!rings || !rings->initialized || !out_pkt || !out_bytes || qid >= TB376FC_VPU_HFI_NUM_QUEUES) {
        return TB376FC_VPU_ERR_ARG;
    }
    Tb376fcVpuHfiQueueHeader *qh = getQhdr(rings, qid);
    if (!qh || qh->q_size == 0u || qh->q_size != rings->q_dwords) return TB376FC_VPU_ERR_HFI_PROTO;
    mmioInval(mmio, qh, rings->base_pa + rings->qhdr0_offset + qid * sizeof(*qh), sizeof(*qh));

    const uint32_t qDwords = qh->q_size;
    const uint32_t rIdx = qh->read_idx;
    const uint32_t wIdx = qh->write_idx;
    if (rIdx >= qDwords || wIdx >= qDwords) return TB376FC_VPU_ERR_HFI_PROTO;
    if (rIdx == wIdx) return TB376FC_VPU_ERR_HFI_EMPTY;

    const uint32_t usedDw = (wIdx >= rIdx) ? (wIdx - rIdx) : (qDwords - rIdx + wIdx);
    uint8_t *ringVa = rings->base_va + rings->q_offsets[qid];
    mmioInval(mmio, ringVa, rings->base_pa + rings->q_offsets[qid], static_cast<size_t>(qDwords) * 4u);

    const uint32_t pktBytes = rdLe32(ringVa + static_cast<size_t>(rIdx) * 4u);
    if (pktBytes < sizeof(Tb376fcVpuHfiHeader) || (pktBytes & 3u) != 0u ||
        pktBytes > TB376FC_VPU_HFI_MAX_PACKET_BYTES) {
        return TB376FC_VPU_ERR_HFI_PROTO;
    }
    const uint32_t pktDw = pktBytes / 4u;
    if (pktDw > usedDw) return TB376FC_VPU_ERR_HFI_PROTO;
    if (pktBytes > out_cap) return TB376FC_VPU_ERR_NOMEM;

    uint8_t *dst = static_cast<uint8_t *>(out_pkt);
    uint32_t cur = rIdx;
    for (uint32_t i = 0u; i < pktDw; ++i) {
        vpuCopy(dst + static_cast<size_t>(i) * 4u, ringVa + static_cast<size_t>(cur) * 4u, 4u);
        cur += 1u;
        if (cur == qDwords) cur = 0u;
    }
    mmioDsb(mmio);
    qh->read_idx = cur;
    mmioClean(mmio, qh, rings->base_pa + rings->qhdr0_offset + qid * sizeof(*qh), sizeof(*qh));
    mmioDsb(mmio);
    *out_bytes = pktBytes;
    return TB376FC_VPU_OK;
}

}  // extern "C"

extern "C" {

int tb376fc_iris_vpu_hfi_hdr_init(
    void *buf,
    uint32_t cap,
    uint32_t session_id,
    uint32_t header_id) {
    if (!buf || cap < sizeof(Tb376fcVpuHfiHeader)) return TB376FC_VPU_ERR_ARG;
    vpuZero(buf, sizeof(Tb376fcVpuHfiHeader));
    Tb376fcVpuHfiHeader *h = static_cast<Tb376fcVpuHfiHeader *>(buf);
    h->size = static_cast<uint32_t>(sizeof(Tb376fcVpuHfiHeader));
    h->session_id = session_id;
    h->header_id = header_id;
    h->num_packets = 0u;
    return TB376FC_VPU_OK;
}

int tb376fc_iris_vpu_hfi_pkt_append(
    void *buf,
    uint32_t cap,
    uint32_t type,
    uint32_t flags,
    uint32_t payload_info,
    uint32_t port,
    uint32_t packet_id,
    const void *payload,
    uint32_t payload_bytes) {
    if (!buf || cap < sizeof(Tb376fcVpuHfiHeader)) return TB376FC_VPU_ERR_ARG;
    if (payload_bytes > 0u && !payload) return TB376FC_VPU_ERR_ARG;
    Tb376fcVpuHfiHeader *h = static_cast<Tb376fcVpuHfiHeader *>(buf);
    if (h->size < sizeof(Tb376fcVpuHfiHeader) || (h->size & 3u) != 0u) return TB376FC_VPU_ERR_HFI_PROTO;
    const uint32_t padPay = alignUpU32(payload_bytes, 4u);
    const uint32_t pktSz = static_cast<uint32_t>(sizeof(Tb376fcVpuHfiPacket)) + padPay;
    if (h->size > cap || pktSz > (cap - h->size) || (h->size + pktSz) > TB376FC_VPU_HFI_MAX_PACKET_BYTES) {
        return TB376FC_VPU_ERR_NOMEM;
    }
    uint8_t *dst = static_cast<uint8_t *>(buf) + h->size;
    vpuZero(dst, pktSz);
    Tb376fcVpuHfiPacket *p = reinterpret_cast<Tb376fcVpuHfiPacket *>(dst);
    p->size = pktSz;
    p->type = type;
    p->flags = flags;
    p->payload_info = payload_info;
    p->port = port;
    p->packet_id = packet_id;
    if (payload_bytes > 0u) {
        vpuCopy(dst + sizeof(Tb376fcVpuHfiPacket), payload, payload_bytes);
    }
    h->size += pktSz;
    h->num_packets += 1u;
    return TB376FC_VPU_OK;
}

int tb376fc_iris_vpu_hfi_build_sys_init(
    void *buf,
    uint32_t cap,
    uint32_t header_id,
    uint32_t *io_pkt_id) {
    if (!buf || !io_pkt_id) return TB376FC_VPU_ERR_ARG;
    int rc = tb376fc_iris_vpu_hfi_hdr_init(buf, cap, 0u, header_id);
    if (rc != TB376FC_VPU_OK) return rc;

    uint32_t initVer = 1u;
    rc = tb376fc_iris_vpu_hfi_pkt_append(
        buf, cap, TB376FC_VPU_HFI_CMD_INIT, TB376FC_VPU_HFI_FLAG_HOST_CMD_STD,
        TB376FC_VPU_HFI_PAYLOAD_U32, TB376FC_VPU_HFI_PORT_NONE, (*io_pkt_id)++, &initVer, 4u);
    if (rc != TB376FC_VPU_OK) return rc;

    struct PropKv { uint32_t prop; uint32_t val; };
    const PropKv ubwcProps[6] = {
        {TB376FC_VPU_HFI_PROP_UBWC_MAX_CH, TB376FC_VPU_UBWC_MAX_CHANNELS},
        {TB376FC_VPU_HFI_PROP_UBWC_MAL_LEN, TB376FC_VPU_UBWC_MAL_LENGTH},
        {TB376FC_VPU_HFI_PROP_UBWC_HBB, TB376FC_VPU_UBWC_HBB},
        {TB376FC_VPU_HFI_PROP_UBWC_SWZL1, TB376FC_VPU_UBWC_BANK_SWIZZLE},
        {TB376FC_VPU_HFI_PROP_UBWC_SPREAD, TB376FC_VPU_UBWC_BANK_SPREADING},
        {TB376FC_VPU_HFI_PROP_INTRA_FRAME_PC, 0u},
    };
    for (uint32_t i = 0u; i < 6u; ++i) {
        uint32_t v = ubwcProps[i].val;
        rc = tb376fc_iris_vpu_hfi_pkt_append(
            buf, cap, ubwcProps[i].prop, TB376FC_VPU_HFI_FLAG_NONE,
            TB376FC_VPU_HFI_PAYLOAD_U32, TB376FC_VPU_HFI_PORT_NONE, (*io_pkt_id)++, &v, 4u);
        if (rc != TB376FC_VPU_OK) return rc;
    }
    return TB376FC_VPU_OK;
}

int tb376fc_iris_vpu_hfi_build_session_open(
    void *buf, uint32_t cap, uint32_t session_id, uint32_t header_id, uint32_t packet_id) {
    if (!buf || session_id == 0u) return TB376FC_VPU_ERR_ARG;
    /* Exact msm_video.ko venus_hfi_session_open_locked (0x54ccc):
     * header.session_id = 0, flags = 0x3 (RESPONSE_REQ|INTR_REQ),
     * payload_info = HFI_PAYLOAD_U32 (1), payload = session_id (4 B). */
    int rc = tb376fc_iris_vpu_hfi_hdr_init(buf, cap, 0u, header_id);
    if (rc != TB376FC_VPU_OK) return rc;
    return tb376fc_iris_vpu_hfi_pkt_append(
        buf, cap, TB376FC_VPU_HFI_CMD_OPEN, TB376FC_VPU_HFI_FLAG_HOST_SESS_CMD,
        TB376FC_VPU_HFI_PAYLOAD_U32, TB376FC_VPU_HFI_PORT_NONE, packet_id, &session_id, 4u);
}

int tb376fc_iris_vpu_hfi_build_session_prop_u32(
    void *buf, uint32_t cap, uint32_t session_id, uint32_t header_id, uint32_t packet_id,
    uint32_t prop_type, uint32_t payload_info, uint32_t port, uint32_t val) {
    if (!buf || session_id == 0u) return TB376FC_VPU_ERR_ARG;
    int rc = tb376fc_iris_vpu_hfi_hdr_init(buf, cap, session_id, header_id);
    if (rc != TB376FC_VPU_OK) return rc;
    return tb376fc_iris_vpu_hfi_pkt_append(
        buf, cap, prop_type, TB376FC_VPU_HFI_FLAG_NONE, payload_info, port, packet_id, &val, 4u);
}

int tb376fc_iris_vpu_hfi_build_session_prop_u32x2(
    void *buf, uint32_t cap, uint32_t session_id, uint32_t header_id, uint32_t packet_id,
    uint32_t prop_type, uint32_t payload_info, uint32_t port, uint32_t val0, uint32_t val1) {
    if (!buf || session_id == 0u) return TB376FC_VPU_ERR_ARG;
    int rc = tb376fc_iris_vpu_hfi_hdr_init(buf, cap, session_id, header_id);
    if (rc != TB376FC_VPU_OK) return rc;
    const uint32_t pay[2] = {val0, val1};
    return tb376fc_iris_vpu_hfi_pkt_append(
        buf, cap, prop_type, TB376FC_VPU_HFI_FLAG_NONE, payload_info, port, packet_id, pay, sizeof(pay));
}

int tb376fc_iris_vpu_hfi_build_subscribe_mode_for_codec(
    void *buf, uint32_t cap, uint32_t session_id, uint32_t header_id, uint32_t packet_id,
    uint32_t codec, uint32_t port, uint32_t mode) {
    if (!buf || session_id == 0u) return TB376FC_VPU_ERR_ARG;
    /* Exact msm_video.ko codec-specific PSC & property subscription tables:
     *   - tuna_vdec_psc_avc (.rodata+0x187a8, mode=1) / tuna_vdec_psc_hevc (mode=1)
     *   - tuna_vdec_input_properties_{avc,hevc} (.rodata+0x18830, mode=2, port=1)
     *   - tuna_vdec_output_properties_{avc,hevc} (.rodata+0x18868, mode=2, port=2)
     * NEVER include 0x03000101 (COLOR_FORMAT) on PORT_BITSTREAM or unsupported 0x0300018b! */
    int rc = tb376fc_iris_vpu_hfi_hdr_init(buf, cap, session_id, header_id);
    if (rc != TB376FC_VPU_OK) return rc;
    if (mode == 2u && port == TB376FC_VPU_HFI_PORT_BITSTREAM) {
        const uint32_t inProps[4] = {
            2u, UINT32_C(0x0300016a), UINT32_C(0x03000183), UINT32_C(0x0300017a)
        };
        return tb376fc_iris_vpu_hfi_pkt_append(
            buf, cap, TB376FC_VPU_HFI_CMD_SUBSCRIBE_MODE, TB376FC_VPU_HFI_FLAG_HOST_SESS_CMD,
            TB376FC_VPU_HFI_PAYLOAD_U32_ARRAY, port, packet_id, inProps, sizeof(inProps));
    }
    if (mode == 2u && port == TB376FC_VPU_HFI_PORT_RAW) {
        /* Exact msm_video.ko msm_vidc_allow_property (0x33bf0): filter OUT 0x0300018b!
         * HEVC/VP9/AV1 omit AVC-only 0x03000121. */
        if (codec == TB376FC_VPU_CODEC_H264) {
            const uint32_t outPropsAvc[5] = {
                2u, UINT32_C(0x03000174), UINT32_C(0x03000175), UINT32_C(0x03000162),
                UINT32_C(0x03000121)
            };
            return tb376fc_iris_vpu_hfi_pkt_append(
                buf, cap, TB376FC_VPU_HFI_CMD_SUBSCRIBE_MODE, TB376FC_VPU_HFI_FLAG_HOST_SESS_CMD,
                TB376FC_VPU_HFI_PAYLOAD_U32_ARRAY, port, packet_id, outPropsAvc, sizeof(outPropsAvc));
        }
        const uint32_t outPropsHevc[4] = {
            2u, UINT32_C(0x03000174), UINT32_C(0x03000175), UINT32_C(0x03000162)
        };
        return tb376fc_iris_vpu_hfi_pkt_append(
            buf, cap, TB376FC_VPU_HFI_CMD_SUBSCRIBE_MODE, TB376FC_VPU_HFI_FLAG_HOST_SESS_CMD,
            TB376FC_VPU_HFI_PAYLOAD_U32_ARRAY, port, packet_id, outPropsHevc, sizeof(outPropsHevc));
    }
    if (codec == TB376FC_VPU_CODEC_HEVC) {
        /* Exact tuna_vdec_psc_hevc: replaces H.264-only CODED_FRAMES (0x120) & POC (0x128)
         * with BIT_DEPTH (0x10f) and TIER (0x109). */
        const uint32_t subPayHevc[10] = {
            mode,
            TB376FC_VPU_HFI_PROP_BITSTREAM_RES,
            TB376FC_VPU_HFI_PROP_CROP_OFFSETS,
            TB376FC_VPU_HFI_PROP_BIT_DEPTH,
            TB376FC_VPU_HFI_PROP_BUF_COUNT_ACTUAL,
            TB376FC_VPU_HFI_PROP_PROFILE,
            TB376FC_VPU_HFI_PROP_LEVEL,
            TB376FC_VPU_HFI_PROP_TIER,
            TB376FC_VPU_HFI_PROP_PSC_155,
            TB376FC_VPU_HFI_PROP_PSC_127
        };
        return tb376fc_iris_vpu_hfi_pkt_append(
            buf, cap, TB376FC_VPU_HFI_CMD_SUBSCRIBE_MODE, TB376FC_VPU_HFI_FLAG_HOST_SESS_CMD,
            TB376FC_VPU_HFI_PAYLOAD_U32_ARRAY, port, packet_id, subPayHevc, sizeof(subPayHevc));
    }
    const uint32_t subPay[10] = {
        mode,
        TB376FC_VPU_HFI_PROP_BITSTREAM_RES,
        TB376FC_VPU_HFI_PROP_CROP_OFFSETS,
        TB376FC_VPU_HFI_PROP_FW_MIN_COUNT,
        TB376FC_VPU_HFI_PROP_BUF_COUNT_ACTUAL,
        TB376FC_VPU_HFI_PROP_PSC_128,
        TB376FC_VPU_HFI_PROP_PROFILE,
        TB376FC_VPU_HFI_PROP_LEVEL,
        TB376FC_VPU_HFI_PROP_PSC_155,
        TB376FC_VPU_HFI_PROP_PSC_127
    };
    return tb376fc_iris_vpu_hfi_pkt_append(
        buf, cap, TB376FC_VPU_HFI_CMD_SUBSCRIBE_MODE, TB376FC_VPU_HFI_FLAG_HOST_SESS_CMD,
        TB376FC_VPU_HFI_PAYLOAD_U32_ARRAY, port, packet_id, subPay, sizeof(subPay));
}

int tb376fc_iris_vpu_hfi_build_subscribe_mode(
    void *buf, uint32_t cap, uint32_t session_id, uint32_t header_id, uint32_t packet_id,
    uint32_t port, uint32_t mode) {
    return tb376fc_iris_vpu_hfi_build_subscribe_mode_for_codec(
        buf, cap, session_id, header_id, packet_id, TB376FC_VPU_CODEC_H264, port, mode);
}

int tb376fc_iris_vpu_hfi_build_session_cmd(
    void *buf, uint32_t cap, uint32_t session_id, uint32_t header_id, uint32_t packet_id,
    uint32_t cmd_type, uint32_t port) {
    if (!buf || session_id == 0u) return TB376FC_VPU_ERR_ARG;
    int rc = tb376fc_iris_vpu_hfi_hdr_init(buf, cap, session_id, header_id);
    if (rc != TB376FC_VPU_OK) return rc;
    return tb376fc_iris_vpu_hfi_pkt_append(
        buf, cap, cmd_type, TB376FC_VPU_HFI_FLAG_HOST_SESS_CMD,
        TB376FC_VPU_HFI_PAYLOAD_NONE, port, packet_id, nullptr, 0u);
}

int tb376fc_iris_vpu_hfi_build_buffer(
    void *buf, uint32_t cap, uint32_t session_id, uint32_t header_id, uint32_t packet_id,
    uint32_t port, const Tb376fcVpuHfiBuffer *hfi_buf) {
    if (!buf || !hfi_buf || session_id == 0u) return TB376FC_VPU_ERR_ARG;
    int rc = tb376fc_iris_vpu_hfi_hdr_init(buf, cap, session_id, header_id);
    if (rc != TB376FC_VPU_OK) return rc;
    return tb376fc_iris_vpu_hfi_pkt_append(
        buf, cap, TB376FC_VPU_HFI_CMD_BUFFER, TB376FC_VPU_HFI_FLAG_RESPONSE_REQ,
        TB376FC_VPU_HFI_PAYLOAD_STRUCTURE, port, packet_id, hfi_buf, sizeof(*hfi_buf));
}

int tb376fc_iris_vpu_hfi_parse_msg(
    const void *buf,
    uint32_t buf_bytes,
    Tb376fcVpuHfiParsedMsg *out_msg) {
    if (!buf || !out_msg || buf_bytes < sizeof(Tb376fcVpuHfiHeader)) return TB376FC_VPU_ERR_HFI_PROTO;
    vpuZero(out_msg, sizeof(*out_msg));
    const uint8_t *b = static_cast<const uint8_t *>(buf);
    Tb376fcVpuHfiHeader hdr;
    vpuCopy(&hdr, b, sizeof(hdr));
    if (hdr.size < sizeof(hdr) || hdr.size > buf_bytes || (hdr.size & 3u) != 0u) {
        return TB376FC_VPU_ERR_HFI_PROTO;
    }
    out_msg->session_id = hdr.session_id;
    out_msg->header_id = hdr.header_id;
    out_msg->num_packets = hdr.num_packets;

    uint32_t off = static_cast<uint32_t>(sizeof(hdr));
    for (uint32_t i = 0u; i < hdr.num_packets; ++i) {
        if (off + sizeof(Tb376fcVpuHfiPacket) > hdr.size) return TB376FC_VPU_ERR_HFI_PROTO;
        Tb376fcVpuHfiPacket pkt;
        vpuCopy(&pkt, b + off, sizeof(pkt));
        if (pkt.size < sizeof(pkt) || (pkt.size & 3u) != 0u || pkt.size > (hdr.size - off)) {
            return TB376FC_VPU_ERR_HFI_PROTO;
        }
        const uint8_t *pay = b + off + sizeof(pkt);
        const uint32_t paySz = pkt.size - static_cast<uint32_t>(sizeof(pkt));
        if (i == 0u) {
            out_msg->primary_type = pkt.type;
            out_msg->primary_flags = pkt.flags;
            out_msg->primary_port = pkt.port;
            out_msg->primary_packet_id = pkt.packet_id;
        }
        /* Exact msm_video.ko handle_system_response (0x585b4) & handle_session_response (0x5899c):
         * bit 2 (0x4) = HFI_FW_FLAGS_SESSION_ERROR, bit 3 (0x8) = HFI_FW_FLAGS_SYSTEM_ERROR,
         * bit 1 (0x2) = HFI_FW_FLAGS_INFORMATION (NOT error!). Error types live in [0x04000000, 0x06000000). */
        if ((pkt.flags & TB376FC_VPU_HFI_FLAG_FW_FAIL) != 0u ||
            (pkt.type >= UINT32_C(0x04000000) && pkt.type < UINT32_C(0x06000000))) {
            out_msg->has_error = true;
            out_msg->error_code = pkt.type;
        }
        if (pkt.type == TB376FC_VPU_HFI_MSG_EVENT_NOTIFY ||
            pkt.type == TB376FC_VPU_HFI_CMD_PSC_RESUME_ID ||
            pkt.type == TB376FC_VPU_HFI_CMD_SETTINGS_CHANGE) {
            out_msg->has_psc_event = true;
        }
        if (pkt.type == TB376FC_VPU_HFI_INFO_DRAIN_LAST || pkt.type == TB376FC_VPU_HFI_CMD_DRAIN) {
            out_msg->has_drain_done = true;
        }
        if (pkt.type == TB376FC_VPU_HFI_PROP_BITSTREAM_RES && paySz >= 4u) {
            const uint32_t packed = rdLe32(pay);
            out_msg->psc_width = (packed >> 16) & 0xffffu;
            out_msg->psc_height = packed & 0xffffu;
        } else if (pkt.type == TB376FC_VPU_HFI_PROP_CROP_OFFSETS && paySz >= 8u) {
            /* Exact msm_vdec_input_port_settings_change (0x21838..0x21b30):
             * w0 = (left << 16) | top, w1 = (right << 16) | bottom. */
            const uint32_t w0 = rdLe32(pay);
            const uint32_t w1 = rdLe32(pay + 4u);
            out_msg->has_psc_crop = true;
            out_msg->psc_crop_left = (w0 >> 16) & 0xffffu;
            out_msg->psc_crop_top = w0 & 0xffffu;
            out_msg->psc_crop_right = (w1 >> 16) & 0xffffu;
            out_msg->psc_crop_bottom = w1 & 0xffffu;
        } else if (pkt.type == TB376FC_VPU_HFI_PROP_BUF_COUNT_ACTUAL && paySz >= 4u) {
            out_msg->psc_min_out_bufs = rdLe32(pay);
        } else if (pkt.type == TB376FC_VPU_HFI_PROP_COLOR_FORMAT && paySz >= 4u) {
            out_msg->psc_color_format = rdLe32(pay);
        } else if (pkt.type == TB376FC_VPU_HFI_MSG_BUFFER_DONE && paySz >= sizeof(Tb376fcVpuHfiBuffer)) {
            Tb376fcVpuHfiBuffer parsedBuf;
            vpuCopy(&parsedBuf, pay, sizeof(Tb376fcVpuHfiBuffer));
            if (parsedBuf.type == TB376FC_VPU_HFI_BUF_BITSTREAM) {
                out_msg->has_bs_done = true;
            }
            /* Preserve RAW BUFFER_DONE if a multi-packet header bundles both RAW and BITSTREAM. */
            if (!out_msg->has_buffer_done ||
                parsedBuf.type == TB376FC_VPU_HFI_BUF_RAW ||
                out_msg->done_buf.type != TB376FC_VPU_HFI_BUF_RAW) {
                out_msg->has_buffer_done = true;
                vpuCopy(&out_msg->done_buf, &parsedBuf, sizeof(Tb376fcVpuHfiBuffer));
            }
        }
        off += pkt.size;
    }
    return TB376FC_VPU_OK;
}

}  // extern "C"
