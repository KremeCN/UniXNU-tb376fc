/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Native iPadOS 27 (24A446) Bluetooth Skywalk UART.SK Kernel Pipe Transport
 *
 * Verified against 24A446 /usr/sbin/bluetoothd (0x10026fc88..0x100270a28):
 *   1. PF_SYSTEM / SYSPROTO_CONTROL connect to "com.apple.uart.sk.bluetooth"
 *   2. setsockopt(fd, SYSPROTO_CONTROL, 0x800c5414, { u32 buf_size, u32 tx_slots, u32 rx_slots }, 12)
 *   3. getsockopt(fd, SYSPROTO_CONTROL, 0x40105412, uuid_t[16], &16)
 *   4. os_channel_create(uuid, 0) -> raw H4 HCI frames on TX/RX rings
 *   5. getsockopt(TIOCGETA 0x40487413) / setsockopt(TIOCSETA 0x80487414)
 *
 * Strictly -mgeneral-regs-only, -fno-builtin, -fno-stack-protector, 0 __mod_init_func,
 * 0 libc memcpy/memset/bzero imports.
 */
#include <sys/types.h>
#include <sys/errno.h>
#include <sys/systm.h>
#include <sys/proc.h>
#include <sys/sysctl.h>
#include <sys/kern_control.h>
#include <sys/kpi_mbuf.h>
#include <kern/locks.h>
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <uuid/uuid.h>
#include <skywalk/os_skywalk_private.h>
#include <skywalk/nexus/kpipe/nx_kernel_pipe.h>

#include "Tb376fcBtHciBridge.h"
#include "Tb376fcBtSkywalkTransport.h"

extern void IOLog(const char *format, ...) __attribute__((format(printf, 1, 2)));
extern void IOSleep(unsigned int milliseconds);
extern int  proc_selfpid(void);
extern void proc_selfname(char *buf, int size);
extern volatile uint32_t tb376fc_display_panel_powered __attribute__((weak_import));
extern volatile uint32_t tb376fc_s2idle_current_state __attribute__((weak_import));

/* Exact 24A446 bluetoothd socket options on com.apple.uart.sk.bluetooth */
#define BT_SK_OPT_SETUP_PIPE    0x800c5414u /* _IOW('T', 0x14, 12B {buf_sz, tx_slots, rx_slots}) */
#define BT_SK_OPT_GET_UUID      0x40105412u /* _IOR('T', 0x12, 16B uuid_t) */
#define BT_SK_OPT_TIOCGETA      0x40487413u /* struct termios (72 B) */
#define BT_SK_OPT_TIOCSETA      0x80487414u /* struct termios (72 B) */
#define BT_SK_OPT_TIOCMGET      0x4004746au /* modem bits */
#define BT_SK_OPT_IOSSIOSPEED   0x80085402u /* baud rate */

#define BT_SK_SLOT_BUF_SIZE     1024u
#define BT_SK_RING_SLOTS        64u
#define BT_SK_MAX_INSTANCES     4u
#define BT_SK_TX_LOW_WATERMARK  4096u
#define BT_SK_TX_WAKE_WATERMARK 8192u

typedef struct BtKpipeInst {
    uint32_t             in_use;
    uint32_t             binding;
    uint32_t             ch_attached;
    uint32_t             ch_connected;
    uint32_t             ctl_closed;
    uint32_t             reaping;
    uint32_t             unit;
    pid_t                owner_pid;
    uuid_t               nx_uuid;
    kern_channel_ring_t  tx_ring;
    kern_channel_ring_t  rx_ring;
    kern_pbufpool_t      tx_pp;
    kern_pbufpool_t      rx_pp;
    uint32_t             tx_backpressured;
    uint32_t             rx_more_pending;
    volatile uint32_t    notify_inflight;
} BtKpipeInst;

typedef struct BtSkywalkState {
    uint32_t             initialized;
    volatile uint32_t    fw_ready;
    uint8_t              termios_cache[72];
    uint32_t             termios_valid;

    lck_grp_t           *lck_grp;
    lck_mtx_t           *lock;

    nexus_controller_t   ncd;
    uuid_t               dom_prov_uuid;
    uuid_t               prov_uuid;

    kern_ctl_ref         sk_kctl_ref;
    kern_ctl_ref         std_kctl_ref;

    BtKpipeInst          insts[BT_SK_MAX_INSTANCES];
    int32_t              active_idx; /* index of active connected/latest instance, or -1 */

    uint32_t             nexus_allocs;
    uint32_t             disconnects;
    uint32_t             tx_stalls;
    uint32_t             rx_kicks;
    uint64_t             tx_slots;
    uint64_t             tx_bytes;
    uint64_t             rx_slots;
    uint64_t             rx_bytes;

    Tb376fcBtTxWakeCb    tx_wake_cb;
    void                *tx_wake_ctx;

    Tb376fcBtHciBridge  *bridge;
} BtSkywalkState;

static BtSkywalkState gBtSk;

static void sk_zero(void *dst, size_t n) {
    uint8_t *p = (uint8_t *)dst;
    for (size_t i = 0u; i < n; ++i) p[i] = 0u;
}

static void sk_copy(void *dst, const void *src, size_t n) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    for (size_t i = 0u; i < n; ++i) d[i] = s[i];
}

static void sk_strlcpy(char *dst, const char *src, size_t cap) {
    if (!dst || cap == 0u) return;
    size_t i = 0u;
    if (src) {
        while (i + 1u < cap && src[i] != '\0') {
            dst[i] = src[i];
            ++i;
        }
    }
    dst[i] = '\0';
}

static uint32_t sk_rd_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int sk_uuid_is_null(const uuid_t u) {
    for (size_t i = 0u; i < 16u; ++i) {
        if (u[i] != 0u) return 0;
    }
    return 1;
}

static uint32_t sk_is_display_asleep(void) {
    const uint32_t s2 = (&tb376fc_s2idle_current_state != NULL)
        ? __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE) : 0u;
    if (s2 == 4u) return 0u; /* TB376FC_S2IDLE_STATE_WAKING */
    const uint32_t pwr = (&tb376fc_display_panel_powered != NULL)
        ? __atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) : 1u;
    return ((pwr == 0u) || (s2 == 2u) || (s2 == 3u)) ? 1u : 0u;
}

static void sk_bridge_log_cb(void *ctx, const char *line) {
    (void)ctx;
    if (!line) return;
    const uint32_t verbose = (__atomic_load_n(&tb376fc_bt_diag_flags, __ATOMIC_ACQUIRE) != 0u) ? 1u : 0u;
    if (tb376fc_bt_should_log_bridge_line(line, sk_is_display_asleep(), verbose) != 0u) {
        IOLog("%s\n", line);
    }
}

/* Safe RX/TX ring notifications: retain notify_inflight under gBtSk.lock before calling
 * kern_channel_notify unlocked so pre_disconnect/ring_fini can never race teardown. */
static void sk_notify_ring_finish(kern_channel_ring_t ring, volatile uint32_t *inflight) {
    if (ring != NULL && inflight != NULL) {
        kern_channel_notify(ring, 0u);
        __atomic_fetch_sub(inflight, 1u, __ATOMIC_ACQ_REL);
    }
}

static void sk_wait_notify_drain(BtKpipeInst *inst) {
    if (!inst) return;
    for (unsigned tries = 0u; tries < 500u; ++tries) {
        if (__atomic_load_n(&inst->notify_inflight, __ATOMIC_ACQUIRE) == 0u) {
            return;
        }
        delay(200u);
    }
}

/* Free any stale disconnected instances whose control socket has closed.
 * Must be called with gBtSk.lock NOT held (kern_nexus_controller_free_provider_instance takes SK_LOCK). */
static void sk_reap_stale_instances(void) {
    uuid_t to_free[BT_SK_MAX_INSTANCES];
    uint32_t to_free_idx[BT_SK_MAX_INSTANCES];
    uint32_t nfree = 0u;

    lck_mtx_lock(gBtSk.lock);
    for (uint32_t i = 0u; i < BT_SK_MAX_INSTANCES; ++i) {
        BtKpipeInst *inst = &gBtSk.insts[i];
        if (inst->in_use && !inst->reaping && !inst->ch_attached && !inst->ch_connected &&
            inst->ctl_closed && !sk_uuid_is_null(inst->nx_uuid) &&
            __atomic_load_n(&inst->notify_inflight, __ATOMIC_ACQUIRE) == 0u) {
            inst->reaping = 1u;
            to_free_idx[nfree] = i;
            sk_copy(to_free[nfree], inst->nx_uuid, 16u);
            nfree++;
            if (gBtSk.active_idx == (int32_t)i) {
                gBtSk.active_idx = -1;
            }
        }
    }
    lck_mtx_unlock(gBtSk.lock);

    for (uint32_t i = 0u; i < nfree; ++i) {
        errno_t err = 0;
        if (gBtSk.ncd != NULL) {
            err = kern_nexus_controller_free_provider_instance(gBtSk.ncd, to_free[i]);
        }
        lck_mtx_lock(gBtSk.lock);
        BtKpipeInst *inst = &gBtSk.insts[to_free_idx[i]];
        if (err != EBUSY && !inst->ch_attached &&
            __atomic_load_n(&inst->notify_inflight, __ATOMIC_ACQUIRE) == 0u) {
            sk_zero(inst, sizeof(*inst));
            if (gBtSk.active_idx == (int32_t)to_free_idx[i]) {
                gBtSk.active_idx = -1;
            }
        } else {
            inst->reaping = 0u;
        }
        lck_mtx_unlock(gBtSk.lock);
    }
}

/* ========================================================================== */
/* Skywalk NEXUS_TYPE_KERNEL_PIPE Provider Callbacks                          */
/* ========================================================================== */

static errno_t bt_kpipe_dom_init(kern_nexus_domain_provider_t domprov) {
    (void)domprov;
    return 0;
}

static void bt_kpipe_dom_fini(kern_nexus_domain_provider_t domprov) {
    (void)domprov;
}

static errno_t bt_kpipe_pre_connect(
    kern_nexus_provider_t nxprov,
    proc_t p,
    kern_nexus_t nexus,
    nexus_port_t nexus_port,
    kern_channel_t channel,
    void **ch_ctx) {
    (void)nxprov;
    (void)p;
    (void)nexus_port;
    (void)channel;

    BtKpipeInst *inst = (BtKpipeInst *)kern_nexus_get_context(nexus);
    if (!inst) return EINVAL;

    kern_pbufpool_t tx_pp = NULL;
    kern_pbufpool_t rx_pp = NULL;
    errno_t err = kern_nexus_get_pbufpool(nexus, &tx_pp, &rx_pp);
    if (err != 0 || !tx_pp || !rx_pp) {
        IOLog("[tb376fc-bt][sk] pre_connect get_pbufpool failed err=%d\n", err);
        return err ? err : ENOMEM;
    }

    lck_mtx_lock(gBtSk.lock);
    if (!inst->in_use || inst->reaping) {
        lck_mtx_unlock(gBtSk.lock);
        return ENXIO;
    }
    inst->ch_attached = 1u;
    inst->tx_pp = tx_pp;
    inst->rx_pp = rx_pp;
    lck_mtx_unlock(gBtSk.lock);
    if (ch_ctx) *ch_ctx = inst;
    return 0;
}

static errno_t bt_kpipe_connected(
    kern_nexus_provider_t nxprov,
    kern_nexus_t nexus,
    kern_channel_t channel) {
    (void)nxprov;
    (void)channel;
    BtKpipeInst *inst = (BtKpipeInst *)kern_nexus_get_context(nexus);
    if (!inst) return EINVAL;

    Tb376fcBtTxWakeCb wake_cb = NULL;
    void *wake_ctx = NULL;
    lck_mtx_lock(gBtSk.lock);
    inst->ch_connected = 1u;
    inst->tx_backpressured = 0u;
    inst->rx_more_pending = 0u;
    int32_t idx = (int32_t)(inst - gBtSk.insts);
    if (idx >= 0 && idx < (int32_t)BT_SK_MAX_INSTANCES) {
        gBtSk.active_idx = idx;
    }
    if (gBtSk.bridge) {
        tb376fc_bt_hci_bridge_reset_session(gBtSk.bridge);
    }
    wake_cb = gBtSk.tx_wake_cb;
    wake_ctx = gBtSk.tx_wake_ctx;
    lck_mtx_unlock(gBtSk.lock);
    if (wake_cb != NULL) {
        wake_cb(wake_ctx);
    }

    IOLog("[tb376fc-bt][sk] CHANNEL CONNECTED inst=%d pid=%d fw_ready=%u\n",
          idx, (int)inst->owner_pid, (unsigned)__atomic_load_n(&gBtSk.fw_ready, __ATOMIC_ACQUIRE));
    return 0;
}

static void bt_kpipe_pre_disconnect(
    kern_nexus_provider_t nxprov,
    kern_nexus_t nexus,
    kern_channel_t channel) {
    (void)nxprov;
    (void)channel;
    BtKpipeInst *inst = (BtKpipeInst *)kern_nexus_get_context(nexus);
    if (!inst) return;

    lck_mtx_lock(gBtSk.lock);
    inst->ch_connected = 0u;
    inst->rx_ring = NULL;
    inst->tx_ring = NULL;
    lck_mtx_unlock(gBtSk.lock);

    sk_wait_notify_drain(inst);
}

static int sk_has_connected_channel_locked(void) {
    const int32_t idx = gBtSk.active_idx;
    return (idx >= 0 && idx < (int32_t)BT_SK_MAX_INSTANCES &&
            gBtSk.insts[idx].in_use && gBtSk.insts[idx].ch_connected) ? 1 : 0;
}

static void bt_kpipe_disconnected(
    kern_nexus_provider_t nxprov,
    kern_nexus_t nexus,
    kern_channel_t channel) {
    (void)nxprov;
    (void)channel;
    BtKpipeInst *inst = (BtKpipeInst *)kern_nexus_get_context(nexus);
    if (!inst) return;

    int32_t idx = (int32_t)(inst - gBtSk.insts);
    lck_mtx_lock(gBtSk.lock);
    inst->ch_connected = 0u;
    inst->tx_ring = NULL;
    inst->rx_ring = NULL;
    lck_mtx_unlock(gBtSk.lock);

    sk_wait_notify_drain(inst);

    lck_mtx_lock(gBtSk.lock);
    inst->ch_attached = 0u;
    inst->tx_backpressured = 0u;
    inst->rx_more_pending = 0u;
    inst->tx_pp = NULL;
    inst->rx_pp = NULL;
    gBtSk.disconnects++;
    if (gBtSk.active_idx == idx) {
        gBtSk.active_idx = -1;
    }
    if (!sk_has_connected_channel_locked() && gBtSk.bridge) {
        /* Drain unread Host RX bytes so S2Idle never pins at 1 kHz on a disconnected channel. */
        tb376fc_bt_hci_bridge_drain_host_rx(gBtSk.bridge);
    }
    uint64_t tx_pkts = 0u, rx_pkts = 0u, vsc_cnt = 0u;
    if (gBtSk.bridge) {
        tx_pkts = gBtSk.bridge->host_tx_pkts;
        rx_pkts = gBtSk.bridge->host_rx_pkts;
        vsc_cnt = gBtSk.bridge->vsc_intercepted;
    }
    lck_mtx_unlock(gBtSk.lock);

    IOLog("[tb376fc-bt][sk] CHANNEL DISCONNECTED inst=%d tx_pkts=%llu rx_pkts=%llu vsc=%llu\n",
          idx,
          (unsigned long long)tx_pkts,
          (unsigned long long)rx_pkts,
          (unsigned long long)vsc_cnt);
}

static errno_t bt_kpipe_ring_init(
    kern_nexus_provider_t nxprov,
    kern_nexus_t nexus,
    kern_channel_t channel,
    kern_channel_ring_t ring,
    boolean_t is_tx_ring,
    void **ring_ctx) {
    (void)nxprov;
    (void)channel;
    BtKpipeInst *inst = (BtKpipeInst *)kern_nexus_get_context(nexus);
    if (!inst) return EINVAL;

    lck_mtx_lock(gBtSk.lock);
    if (is_tx_ring) {
        inst->tx_ring = ring;
    } else {
        inst->rx_ring = ring;
    }
    lck_mtx_unlock(gBtSk.lock);

    if (ring_ctx) *ring_ctx = inst;
    return 0;
}

static void bt_kpipe_ring_fini(
    kern_nexus_provider_t nxprov,
    kern_nexus_t nexus,
    kern_channel_ring_t ring) {
    (void)nxprov;
    BtKpipeInst *inst = (BtKpipeInst *)kern_nexus_get_context(nexus);
    if (!inst) return;

    lck_mtx_lock(gBtSk.lock);
    if (inst->tx_ring == ring) inst->tx_ring = NULL;
    if (inst->rx_ring == ring) {
        inst->rx_ring = NULL;
        inst->ch_connected = 0u;
    }
    lck_mtx_unlock(gBtSk.lock);

    sk_wait_notify_drain(inst);
}

static errno_t bt_kpipe_slot_init(
    kern_nexus_provider_t nxprov,
    kern_nexus_t nexus,
    kern_channel_ring_t ring,
    channel_slot_t slot,
    uint32_t slot_id,
    struct kern_slot_prop **slot_prop_addr,
    void **pslot_ctx) {
    (void)nxprov;
    (void)nexus;
    (void)ring;
    (void)slot;
    (void)slot_id;
    if (slot_prop_addr) *slot_prop_addr = NULL;
    if (pslot_ctx) *pslot_ctx = NULL;
    return 0;
}

static void bt_kpipe_slot_fini(
    kern_nexus_provider_t nxprov,
    kern_nexus_t nexus,
    kern_channel_ring_t ring,
    channel_slot_t slot,
    uint32_t slot_id) {
    (void)nxprov;
    (void)nexus;
    (void)ring;
    (void)slot;
    (void)slot_id;
}

static errno_t bt_kpipe_sync_tx(
    kern_nexus_provider_t nxprov,
    kern_nexus_t nexus,
    kern_channel_ring_t tx_ring,
    uint32_t flags) {
    (void)nxprov;
    (void)flags;
    BtKpipeInst *inst = (BtKpipeInst *)kern_nexus_get_context(nexus);
    if (!inst) return 0;

    kern_channel_slot_t slot = kern_channel_get_next_slot(tx_ring, NULL, NULL);
    if (slot == NULL) return 0;

    struct kern_channel_ring_stat_increment stats;
    sk_zero(&stats, sizeof(stats));

    kern_channel_slot_t last_slot = NULL;
    uint32_t synth_rx_bytes = 0u;
    uint32_t fed_total = 0u;

    lck_mtx_lock(gBtSk.lock);
    uint32_t tx_free = gBtSk.bridge ? tb376fc_bt_hci_bridge_uart_tx_free(gBtSk.bridge) : 0u;
    int tx_low = (gBtSk.bridge && tx_free < BT_SK_TX_LOW_WATERMARK) ? 1 : 0;
    if (tx_low) {
        inst->tx_backpressured = 1u;
        gBtSk.tx_stalls++;
    }
    lck_mtx_unlock(gBtSk.lock);

    while (slot != NULL && !tx_low) {
        kern_packet_t ph = kern_channel_slot_get_packet(tx_ring, slot);
        last_slot = slot;
        slot = kern_channel_get_next_slot(tx_ring, slot, NULL);
        if (ph == 0) continue;

        const uint32_t total_len = kern_packet_get_data_length(ph);
        if (total_len == 0u || total_len > 4096u) continue;

        uint32_t rem = total_len;
        uint32_t fed = 0u;
        kern_buflet_t buf = kern_packet_get_next_buflet(ph, NULL);
        while (buf != NULL && rem > 0u) {
            const uint8_t *baddr = (const uint8_t *)kern_buflet_get_data_address(buf);
            const uint32_t doff = kern_buflet_get_data_offset(buf);
            uint32_t blen = kern_buflet_get_data_length(buf);
            if (blen > rem) blen = rem;
            kern_buflet_t next_buf = kern_packet_get_next_buflet(ph, buf);
            const int is_last_buf = (next_buf == NULL || blen == rem) ? 1 : 0;
            if (baddr != NULL && blen > 0u) {
                lck_mtx_lock(gBtSk.lock);
                if (gBtSk.bridge) {
                    synth_rx_bytes += tb376fc_bt_hci_bridge_feed_host_tx(gBtSk.bridge, baddr + doff, blen);
                    gBtSk.tx_bytes += blen;
                    if (is_last_buf) {
                        gBtSk.tx_slots++;
                        tx_free = tb376fc_bt_hci_bridge_uart_tx_free(gBtSk.bridge);
                        if (slot != NULL && tx_free < BT_SK_TX_LOW_WATERMARK) {
                            inst->tx_backpressured = 1u;
                            gBtSk.tx_stalls++;
                            tx_low = 1;
                        }
                    }
                }
                lck_mtx_unlock(gBtSk.lock);
                rem -= blen;
                fed += blen;
            }
            buf = next_buf;
        }
        if (fed > 0u) {
            fed_total += fed;
            stats.kcrsi_slots_transferred++;
            stats.kcrsi_bytes_transferred += fed;
        }
    }

    if (last_slot != NULL) {
        kern_channel_advance_slot(tx_ring, last_slot);
        kern_channel_increment_ring_stats(tx_ring, &stats);
        (void)kern_channel_reclaim(tx_ring);
    }

    if (synth_rx_bytes > 0u || fed_total > 0u) {
        kern_channel_ring_t notify_rx_ring = NULL;
        Tb376fcBtTxWakeCb wake_cb = NULL;
        void *wake_ctx = NULL;
        lck_mtx_lock(gBtSk.lock);
        if (synth_rx_bytes > 0u && inst->in_use && inst->ch_connected && inst->rx_ring != NULL) {
            notify_rx_ring = inst->rx_ring;
            __atomic_fetch_add(&inst->notify_inflight, 1u, __ATOMIC_ACQ_REL);
        }
        if (fed_total > 0u && gBtSk.bridge && tb376fc_bt_hci_bridge_uart_tx_avail(gBtSk.bridge) > 0u) {
            wake_cb = gBtSk.tx_wake_cb;
            wake_ctx = gBtSk.tx_wake_ctx;
        }
        lck_mtx_unlock(gBtSk.lock);
        if (notify_rx_ring != NULL) {
            sk_notify_ring_finish(notify_rx_ring, &inst->notify_inflight);
        }
        if (wake_cb != NULL) {
            wake_cb(wake_ctx);
        }
    }
    return 0;
}

static errno_t bt_kpipe_sync_rx(
    kern_nexus_provider_t nxprov,
    kern_nexus_t nexus,
    kern_channel_ring_t rx_ring,
    uint32_t flags) {
    (void)nxprov;
    (void)flags;
    BtKpipeInst *inst = (BtKpipeInst *)kern_nexus_get_context(nexus);
    if (!inst) return 0;

    /* Reclaim any user-consumed slots first */
    (void)kern_channel_reclaim(rx_ring);

    lck_mtx_lock(gBtSk.lock);
    kern_pbufpool_t rx_pp = inst->rx_pp;
    uint32_t pending = gBtSk.bridge ? tb376fc_bt_hci_bridge_host_rx_avail(gBtSk.bridge) : 0u;
    lck_mtx_unlock(gBtSk.lock);

    if (rx_pp == NULL || pending == 0u) {
        return 0;
    }

    struct kern_channel_ring_stat_increment stats;
    sk_zero(&stats, sizeof(stats));

    kern_channel_slot_t last_slot = NULL;
    kern_channel_slot_t slot = kern_channel_get_next_slot(rx_ring, NULL, NULL);
    int stopped_early = 0;

    while (slot != NULL && pending > 0u) {
        kern_packet_t ph = 0;
        errno_t err = kern_pbufpool_alloc_nosleep(rx_pp, 1u, &ph);
        if (err != 0 || ph == 0) {
            /* Pool temporarily exhausted; keep bytes intact in bridge RX queue for next sync */
            stopped_early = 1;
            break;
        }

        kern_buflet_t buf = kern_packet_get_next_buflet(ph, NULL);
        if (buf == NULL) {
            kern_pbufpool_free(rx_pp, ph);
            stopped_early = 1;
            break;
        }

        uint8_t *baddr = (uint8_t *)kern_buflet_get_data_address(buf);
        if (baddr == NULL) {
            kern_pbufpool_free(rx_pp, ph);
            stopped_early = 1;
            break;
        }

        uint8_t chunk[BT_SK_SLOT_BUF_SIZE];
        size_t got = 0u;
        lck_mtx_lock(gBtSk.lock);
        if (gBtSk.bridge) {
            got = tb376fc_bt_hci_bridge_pop_host_rx(gBtSk.bridge, chunk, sizeof(chunk));
            if (got > 0u) {
                gBtSk.rx_slots++;
                gBtSk.rx_bytes += got;
            }
            pending = tb376fc_bt_hci_bridge_host_rx_avail(gBtSk.bridge);
            inst->rx_more_pending = (pending > 0u) ? 1u : 0u;
        } else {
            pending = 0u;
            inst->rx_more_pending = 0u;
        }
        lck_mtx_unlock(gBtSk.lock);

        if (got == 0u) {
            kern_pbufpool_free(rx_pp, ph);
            break;
        }

        sk_copy(baddr, chunk, got);
        (void)kern_buflet_set_data_offset(buf, 0u);
        (void)kern_buflet_set_data_length(buf, (uint16_t)got);
        (void)kern_packet_finalize(ph);
        (void)kern_channel_slot_attach_packet(rx_ring, slot, ph);

        stats.kcrsi_slots_transferred++;
        stats.kcrsi_bytes_transferred += (uint32_t)got;

        last_slot = slot;
        slot = kern_channel_get_next_slot(rx_ring, slot, NULL);
    }

    if (last_slot != NULL) {
        kern_channel_advance_slot(rx_ring, last_slot);
        kern_channel_increment_ring_stats(rx_ring, &stats);
    }

    if (stopped_early || (slot == NULL && pending > 0u)) {
        lck_mtx_lock(gBtSk.lock);
        const uint32_t still_avail = gBtSk.bridge ? tb376fc_bt_hci_bridge_host_rx_avail(gBtSk.bridge) : 0u;
        inst->rx_more_pending = (still_avail > 0u) ? 1u : 0u;
        lck_mtx_unlock(gBtSk.lock);
    }
    return 0;
}

/* ========================================================================== */
/* Nexus Instance Allocator for com.apple.uart.sk.bluetooth Sessions          */
/* ========================================================================== */

static errno_t sk_ensure_instance_for_unit(uint32_t unit, pid_t pid, uuid_t out_uuid) {
    sk_reap_stale_instances();

    int32_t free_slot = -1;
    for (uint32_t wait_try = 0u; wait_try < 200u; ++wait_try) {
        int found_binding = 0;
        lck_mtx_lock(gBtSk.lock);
        /* Check if this unit already has an active or in-flight instance */
        for (uint32_t i = 0u; i < BT_SK_MAX_INSTANCES; ++i) {
            if (gBtSk.insts[i].in_use && !gBtSk.insts[i].reaping &&
                !gBtSk.insts[i].ctl_closed && gBtSk.insts[i].unit == unit) {
                if (!sk_uuid_is_null(gBtSk.insts[i].nx_uuid)) {
                    sk_copy(out_uuid, gBtSk.insts[i].nx_uuid, 16u);
                    lck_mtx_unlock(gBtSk.lock);
                    return 0;
                }
                if (gBtSk.insts[i].binding) {
                    found_binding = 1;
                    break;
                }
            }
        }
        if (found_binding) {
            lck_mtx_unlock(gBtSk.lock);
            IOSleep(1u);
            continue;
        }
        for (uint32_t i = 0u; i < BT_SK_MAX_INSTANCES; ++i) {
            if (!gBtSk.insts[i].in_use) {
                free_slot = (int32_t)i;
                gBtSk.insts[i].in_use = 1u;
                gBtSk.insts[i].binding = 1u;
                gBtSk.insts[i].unit = unit;
                gBtSk.insts[i].owner_pid = pid;
                break;
            }
        }
        lck_mtx_unlock(gBtSk.lock);
        break;
    }

    if (free_slot < 0) {
        IOLog("[tb376fc-bt][sk] ERROR: all %u kpipe instance slots busy\n", BT_SK_MAX_INSTANCES);
        return EBUSY;
    }

    BtKpipeInst *inst = &gBtSk.insts[free_slot];
    struct kern_nexus_init nx_init;
    sk_zero(&nx_init, sizeof(nx_init));
    nx_init.nxi_version = KERN_NEXUS_CURRENT_VERSION;
    nx_init.nxi_flags = 0u;
    nx_init.nxi_tx_pbufpool = NULL; /* built-in pbufpool */
    nx_init.nxi_rx_pbufpool = NULL;

    uuid_t new_uuid;
    sk_zero(new_uuid, sizeof(new_uuid));
    errno_t err = kern_nexus_controller_alloc_provider_instance(
        gBtSk.ncd, gBtSk.prov_uuid, inst, NULL, &new_uuid, &nx_init);
    if (err != 0) {
        IOLog("[tb376fc-bt][sk] alloc_provider_instance FAILED err=%d\n", err);
        lck_mtx_lock(gBtSk.lock);
        sk_zero(inst, sizeof(*inst));
        lck_mtx_unlock(gBtSk.lock);
        return err;
    }

    nexus_port_t port = NEXUS_PORT_KERNEL_PIPE_CLIENT;
    uuid_t uuid_null;
    sk_zero(uuid_null, sizeof(uuid_null));
    err = kern_nexus_controller_bind_provider_instance(
        gBtSk.ncd, new_uuid, &port, pid, uuid_null, NULL, 0u, NEXUS_BIND_PID);
    if (err != 0) {
        IOLog("[tb376fc-bt][sk] bind_provider_instance(pid=%d) FAILED err=%d\n", (int)pid, err);
        (void)kern_nexus_controller_free_provider_instance(gBtSk.ncd, new_uuid);
        lck_mtx_lock(gBtSk.lock);
        sk_zero(inst, sizeof(*inst));
        lck_mtx_unlock(gBtSk.lock);
        return err;
    }

    lck_mtx_lock(gBtSk.lock);
    sk_copy(inst->nx_uuid, new_uuid, 16u);
    inst->binding = 0u;
    gBtSk.nexus_allocs++;
    lck_mtx_unlock(gBtSk.lock);

    sk_copy(out_uuid, new_uuid, 16u);
    IOLog("[tb376fc-bt][sk] allocated kpipe inst=%d unit=%u pid=%d uuid=%02x%02x%02x%02x-...\n",
          free_slot, unit, (int)pid, new_uuid[0], new_uuid[1], new_uuid[2], new_uuid[3]);
    return 0;
}

/* ========================================================================== */
/* PF_SYSTEM / SYSPROTO_CONTROL Handlers ("com.apple.uart.sk.bluetooth")      */
/* ========================================================================== */

static errno_t bt_sk_kctl_connect(kern_ctl_ref kctlref, struct sockaddr_ctl *sac, void **unitinfo) {
    if (!sac || !unitinfo) return EINVAL;
    const int is_sk = (kctlref == gBtSk.sk_kctl_ref);
    char pname[32];
    sk_zero(pname, sizeof(pname));
    proc_selfname(pname, (int)sizeof(pname));
    IOLog("[tb376fc-bt][sk] CONNECT sock=%s unit=%u pid=%d(%s) fw_ready=%u\n",
          is_sk ? "uart.sk" : "uart", sac->sc_unit, proc_selfpid(), pname,
          (unsigned)__atomic_load_n(&gBtSk.fw_ready, __ATOMIC_ACQUIRE));
    *unitinfo = (void *)(uintptr_t)sac->sc_unit;
    return 0;
}

static errno_t bt_sk_kctl_disconnect(kern_ctl_ref kctlref, u_int32_t unit, void *unitinfo) {
    (void)unitinfo;
    const int is_sk = (kctlref == gBtSk.sk_kctl_ref);
    if (is_sk && gBtSk.lock) {
        lck_mtx_lock(gBtSk.lock);
        for (uint32_t i = 0u; i < BT_SK_MAX_INSTANCES; ++i) {
            if (gBtSk.insts[i].in_use && gBtSk.insts[i].unit == unit) {
                gBtSk.insts[i].ctl_closed = 1u;
            }
        }
        lck_mtx_unlock(gBtSk.lock);
        sk_reap_stale_instances();
    }
    IOLog("[tb376fc-bt][sk] DISCONNECT sock=%s unit=%u\n", is_sk ? "uart.sk" : "uart", unit);
    return 0;
}

static errno_t bt_sk_kctl_send(kern_ctl_ref kctlref, u_int32_t unit, void *unitinfo, mbuf_t m, int flags) {
    (void)kctlref;
    (void)unit;
    (void)unitinfo;
    (void)flags;
    if (!m) return EINVAL;
    /* Legacy write() fallback on non-Skywalk socket if ever used */
    const size_t total = mbuf_pkthdr_len(m);
    if (total > 0u && total <= BT_SK_SLOT_BUF_SIZE) {
        uint8_t tmp[BT_SK_SLOT_BUF_SIZE];
        if (mbuf_copydata(m, 0u, total, tmp) == 0) {
            Tb376fcBtTxWakeCb wake_cb = NULL;
            void *wake_ctx = NULL;
            lck_mtx_lock(gBtSk.lock);
            if (gBtSk.bridge) {
                (void)tb376fc_bt_hci_bridge_feed_host_tx(gBtSk.bridge, tmp, total);
                if (tb376fc_bt_hci_bridge_uart_tx_avail(gBtSk.bridge) > 0u) {
                    wake_cb = gBtSk.tx_wake_cb;
                    wake_ctx = gBtSk.tx_wake_ctx;
                }
            }
            lck_mtx_unlock(gBtSk.lock);
            if (wake_cb != NULL) {
                wake_cb(wake_ctx);
            }
        }
    }
    mbuf_freem(m);
    return 0;
}

static errno_t bt_sk_kctl_setopt(kern_ctl_ref kctlref, u_int32_t unit, void *unitinfo, int opt, void *data, size_t len) {
    (void)unitinfo;
    const int is_sk = (kctlref == gBtSk.sk_kctl_ref);
    const uint32_t uopt = (uint32_t)opt;

    if (is_sk && uopt == BT_SK_OPT_SETUP_PIPE) {
        uint32_t req_buf = BT_SK_SLOT_BUF_SIZE;
        uint32_t req_tx = BT_SK_RING_SLOTS;
        uint32_t req_rx = BT_SK_RING_SLOTS;
        if (data && len >= 12u) {
            const uint8_t *b = (const uint8_t *)data;
            req_buf = sk_rd_le32(b + 0u);
            req_tx  = sk_rd_le32(b + 4u);
            req_rx  = sk_rd_le32(b + 8u);
        }
        IOLog("[tb376fc-bt][sk] SETOPT SETUP_PIPE unit=%u pid=%d req=(buf=%u tx=%u rx=%u)\n",
              unit, proc_selfpid(), req_buf, req_tx, req_rx);
        uuid_t tmp_uuid;
        return sk_ensure_instance_for_unit(unit, (pid_t)proc_selfpid(), tmp_uuid);
    }

    if (uopt == BT_SK_OPT_TIOCSETA && data && len >= sizeof(gBtSk.termios_cache)) {
        lck_mtx_lock(gBtSk.lock);
        sk_copy(gBtSk.termios_cache, data, sizeof(gBtSk.termios_cache));
        gBtSk.termios_valid = 1u;
        lck_mtx_unlock(gBtSk.lock);
        return 0;
    }

    if (uopt == BT_SK_OPT_IOSSIOSPEED) {
        return 0;
    }

    IOLog("[tb376fc-bt][sk] SETOPT sock=%s unit=%u opt=0x%x len=%u\n",
          is_sk ? "uart.sk" : "uart", unit, uopt, (unsigned)len);
    return 0;
}

static errno_t bt_sk_kctl_getopt(kern_ctl_ref kctlref, u_int32_t unit, void *unitinfo, int opt, void *data, size_t *len) {
    (void)unitinfo;
    const int is_sk = (kctlref == gBtSk.sk_kctl_ref);
    const uint32_t uopt = (uint32_t)opt;
    const size_t req_len = len ? *len : 0u;

    if (is_sk && uopt == BT_SK_OPT_GET_UUID) {
        if (!data || !len || req_len < 16u) return EINVAL;
        uuid_t u;
        errno_t err = sk_ensure_instance_for_unit(unit, (pid_t)proc_selfpid(), u);
        if (err != 0) return err;
        sk_copy(data, u, 16u);
        *len = 16u;
        IOLog("[tb376fc-bt][sk] GETOPT GET_UUID unit=%u pid=%d -> %02x%02x%02x%02x-...\n",
              unit, proc_selfpid(), u[0], u[1], u[2], u[3]);
        return 0;
    }

    if (uopt == BT_SK_OPT_TIOCGETA) {
        if (data && req_len > 0u) {
            sk_zero(data, req_len);
            lck_mtx_lock(gBtSk.lock);
            if (gBtSk.termios_valid) {
                const size_t n = (req_len < sizeof(gBtSk.termios_cache)) ? req_len : sizeof(gBtSk.termios_cache);
                sk_copy(data, gBtSk.termios_cache, n);
            }
            lck_mtx_unlock(gBtSk.lock);
        }
        return 0;
    }

    if (uopt == BT_SK_OPT_TIOCMGET && data && req_len >= 4u) {
        uint8_t *b = (uint8_t *)data;
        b[0] = 0x66u; b[1] = 0x00u; b[2] = 0x00u; b[3] = 0x00u; /* DTR|RTS|CTS|DSR */
        return 0;
    }

    if (data && req_len > 0u) sk_zero(data, req_len);
    IOLog("[tb376fc-bt][sk] GETOPT sock=%s unit=%u opt=0x%x req_len=%u\n",
          is_sk ? "uart.sk" : "uart", unit, uopt, (unsigned)req_len);
    return 0;
}

/* ========================================================================== */
/* Read-Only Sysctls (kern.qbt_power_on / kern.qbt_boot) for Sandboxed BlueTool*/
/* ========================================================================== */

static int sysctl_qbt_power_on(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req) {
    (void)oidp;
    (void)arg1;
    (void)arg2;
    /* Wait up to 8 seconds for Orne 3.2 Mbps FW to finish loading if still booting */
    for (unsigned waited = 0u; waited < 160u; ++waited) {
        if (__atomic_load_n(&gBtSk.fw_ready, __ATOMIC_ACQUIRE) != 0u) {
            break;
        }
        IOSleep(50u);
    }
    int val = (__atomic_load_n(&gBtSk.fw_ready, __ATOMIC_ACQUIRE) != 0u) ? 1 : 0;
    static volatile uint32_t sQueryLogCount = 0u;
    const uint32_t qn = __atomic_add_fetch(&sQueryLogCount, 1u, __ATOMIC_RELAXED);
    if (qn <= 6u) {
        char pname[32];
        sk_zero(pname, sizeof(pname));
        proc_selfname(pname, (int)sizeof(pname));
        IOLog("[tb376fc-bt][sk] kern.qbt_power_on #%u pid=%d(%s) -> ready=%d\n",
              qn, proc_selfpid(), pname, val);
    }
    int changed = 0;
    int newval = 0;
    return sysctl_io_number(req, val, sizeof(int), &newval, &changed);
}

static int sysctl_qbt_boot(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req) {
    (void)oidp;
    (void)arg1;
    (void)arg2;
    int val = (__atomic_load_n(&gBtSk.fw_ready, __ATOMIC_ACQUIRE) != 0u) ? 2 : 0;
    int changed = 0;
    int newval = 0;
    return sysctl_io_number(req, val, sizeof(int), &newval, &changed);
}

static struct sysctl_oid gOidQbtPowerOn = {
    .oid_parent = &sysctl__kern_children,
    .oid_link = { NULL },
    .oid_number = OID_AUTO,
    .oid_kind = CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2,
    .oid_arg1 = NULL,
    .oid_arg2 = 0,
    .oid_name = "qbt_power_on",
    .oid_handler = sysctl_qbt_power_on,
    .oid_fmt = "I",
    .oid_descr = "TB376FC QCA WCN7750 BT power-on readiness",
    .oid_version = SYSCTL_OID_VERSION,
    .oid_refcnt = 0,
};

static struct sysctl_oid gOidQbtBoot = {
    .oid_parent = &sysctl__kern_children,
    .oid_link = { NULL },
    .oid_number = OID_AUTO,
    .oid_kind = CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2,
    .oid_arg1 = NULL,
    .oid_arg2 = 0,
    .oid_name = "qbt_boot",
    .oid_handler = sysctl_qbt_boot,
    .oid_fmt = "I",
    .oid_descr = "TB376FC QCA WCN7750 BT boot state",
    .oid_version = SYSCTL_OID_VERSION,
    .oid_refcnt = 0,
};

/* ========================================================================== */
/* Public API                                                                 */
/* ========================================================================== */

int tb376fc_bt_skywalk_init(const uint8_t local_bd_addr_lsb[6], uint32_t vsc_mode) {
    if (gBtSk.initialized) return 0;

    sk_zero(&gBtSk, sizeof(gBtSk));
    gBtSk.active_idx = -1;

    gBtSk.lck_grp = lck_grp_alloc_init("tb376fc_bt_sk", LCK_GRP_ATTR_NULL);
    if (!gBtSk.lck_grp) return ENOMEM;
    gBtSk.lock = lck_mtx_alloc_init(gBtSk.lck_grp, LCK_ATTR_NULL);
    if (!gBtSk.lock) {
        lck_grp_free(gBtSk.lck_grp);
        gBtSk.lck_grp = NULL;
        return ENOMEM;
    }

    gBtSk.bridge = (Tb376fcBtHciBridge *)kalloc_data(sizeof(Tb376fcBtHciBridge), Z_WAITOK | Z_ZERO);
    if (!gBtSk.bridge) {
        IOLog("[tb376fc-bt-sk] ERROR: kalloc_data bridge failed\n");
        lck_mtx_free(gBtSk.lock, gBtSk.lck_grp);
        lck_grp_free(gBtSk.lck_grp);
        sk_zero(&gBtSk, sizeof(gBtSk));
        gBtSk.active_idx = -1;
        return -ENOMEM;
    }
    tb376fc_bt_hci_bridge_init(gBtSk.bridge, local_bd_addr_lsb, (uint8_t)vsc_mode, sk_bridge_log_cb, NULL);

    /* 1. Register Skywalk NEXUS_TYPE_KERNEL_PIPE domain provider */
    struct kern_nexus_domain_provider_init dom_init;
    sk_zero(&dom_init, sizeof(dom_init));
    dom_init.nxdpi_version = KERN_NEXUS_DOMAIN_PROVIDER_CURRENT_VERSION;
    dom_init.nxdpi_flags = 0u;
    dom_init.nxdpi_init = bt_kpipe_dom_init;
    dom_init.nxdpi_fini = bt_kpipe_dom_fini;

    errno_t err = kern_nexus_register_domain_provider(
        NEXUS_TYPE_KERNEL_PIPE,
        (const uint8_t *)"tb376fc_bt_kpipe",
        &dom_init, sizeof(dom_init), &gBtSk.dom_prov_uuid);
    if (err != 0) {
        IOLog("[tb376fc-bt][sk] register_domain_provider FAILED err=%d\n", err);
        goto fail;
    }

    err = kern_nexus_controller_create(&gBtSk.ncd);
    if (err != 0 || !gBtSk.ncd) {
        IOLog("[tb376fc-bt][sk] controller_create FAILED err=%d\n", err);
        if (err == 0) err = ENOMEM;
        goto fail;
    }

    nexus_attr_t nxa = NULL;
    err = kern_nexus_attr_create(&nxa);
    if (err != 0 || !nxa) {
        IOLog("[tb376fc-bt][sk] attr_create FAILED err=%d\n", err);
        if (err == 0) err = ENOMEM;
        goto fail;
    }

    (void)kern_nexus_attr_set(nxa, NEXUS_ATTR_TX_RINGS, 1ull);
    (void)kern_nexus_attr_set(nxa, NEXUS_ATTR_RX_RINGS, 1ull);
    (void)kern_nexus_attr_set(nxa, NEXUS_ATTR_TX_SLOTS, BT_SK_RING_SLOTS);
    (void)kern_nexus_attr_set(nxa, NEXUS_ATTR_RX_SLOTS, BT_SK_RING_SLOTS);
    (void)kern_nexus_attr_set(nxa, NEXUS_ATTR_SLOT_BUF_SIZE, BT_SK_SLOT_BUF_SIZE);
    (void)kern_nexus_attr_set(nxa, NEXUS_ATTR_ANONYMOUS, 0ull); /* PID-bound per bluetoothd session */

    struct kern_nexus_provider_init prov_init;
    sk_zero(&prov_init, sizeof(prov_init));
    prov_init.nxpi_version = KERN_NEXUS_DOMAIN_PROVIDER_CURRENT_VERSION;
    prov_init.nxpi_flags = NXPIF_VIRTUAL_DEVICE;
    prov_init.nxpi_pre_connect = bt_kpipe_pre_connect;
    prov_init.nxpi_connected = bt_kpipe_connected;
    prov_init.nxpi_pre_disconnect = bt_kpipe_pre_disconnect;
    prov_init.nxpi_disconnected = bt_kpipe_disconnected;
    prov_init.nxpi_ring_init = bt_kpipe_ring_init;
    prov_init.nxpi_ring_fini = bt_kpipe_ring_fini;
    prov_init.nxpi_slot_init = bt_kpipe_slot_init;
    prov_init.nxpi_slot_fini = bt_kpipe_slot_fini;
    prov_init.nxpi_sync_tx = bt_kpipe_sync_tx;
    prov_init.nxpi_sync_rx = bt_kpipe_sync_rx;
    prov_init.nxpi_tx_doorbell = NULL;

    err = kern_nexus_controller_register_provider(
        gBtSk.ncd, gBtSk.dom_prov_uuid,
        (const uint8_t *)"com.apple.nexus.tb376fc.bt",
        &prov_init, sizeof(prov_init), nxa, &gBtSk.prov_uuid);
    kern_nexus_attr_destroy(nxa);
    if (err != 0) {
        IOLog("[tb376fc-bt][sk] register_provider FAILED err=%d\n", err);
        goto fail;
    }

    /* 2. Register non-privileged com.apple.uart.sk.bluetooth & com.apple.uart.bluetooth */
    struct kern_ctl_reg reg;
    sk_zero(&reg, sizeof(reg));
    sk_strlcpy(reg.ctl_name, "com.apple.uart.sk.bluetooth", sizeof(reg.ctl_name));
    reg.ctl_flags      = CTL_FLAG_REG_SOCK_STREAM;
    reg.ctl_sendsize   = 65536u;
    reg.ctl_recvsize   = 65536u;
    reg.ctl_connect    = bt_sk_kctl_connect;
    reg.ctl_disconnect = bt_sk_kctl_disconnect;
    reg.ctl_send       = bt_sk_kctl_send;
    reg.ctl_setopt     = bt_sk_kctl_setopt;
    reg.ctl_getopt     = bt_sk_kctl_getopt;
    err = ctl_register(&reg, &gBtSk.sk_kctl_ref);
    if (err != 0) {
        IOLog("[tb376fc-bt][sk] ctl_register(uart.sk) FAILED err=%d\n", err);
        goto fail;
    }

    sk_zero(&reg, sizeof(reg));
    sk_strlcpy(reg.ctl_name, "com.apple.uart.bluetooth", sizeof(reg.ctl_name));
    reg.ctl_flags      = CTL_FLAG_REG_SOCK_STREAM;
    reg.ctl_sendsize   = 65536u;
    reg.ctl_recvsize   = 65536u;
    reg.ctl_connect    = bt_sk_kctl_connect;
    reg.ctl_disconnect = bt_sk_kctl_disconnect;
    reg.ctl_send       = bt_sk_kctl_send;
    reg.ctl_setopt     = bt_sk_kctl_setopt;
    reg.ctl_getopt     = bt_sk_kctl_getopt;
    (void)ctl_register(&reg, &gBtSk.std_kctl_ref);

    /* 3. Register read-only kern.qbt_power_on & kern.qbt_boot sysctls for BlueTool */
    sysctl_register_oid(&gOidQbtPowerOn);
    sysctl_register_oid(&gOidQbtBoot);

    gBtSk.initialized = 1u;
    IOLog("[tb376fc-bt][sk] READY Skywalk kpipe (buf=%u slots=%u) + com.apple.uart.sk.bluetooth + kern.qbt_power_on (vsc_mode=%u)\n",
          BT_SK_SLOT_BUF_SIZE, BT_SK_RING_SLOTS, vsc_mode);
    return 0;

fail:
    if (gBtSk.sk_kctl_ref != NULL) {
        (void)ctl_deregister(gBtSk.sk_kctl_ref);
        gBtSk.sk_kctl_ref = NULL;
    }
    if (gBtSk.ncd != NULL) {
        if (!sk_uuid_is_null(gBtSk.prov_uuid)) {
            (void)kern_nexus_controller_deregister_provider(gBtSk.ncd, gBtSk.prov_uuid);
        }
        kern_nexus_controller_destroy(gBtSk.ncd);
        gBtSk.ncd = NULL;
    }
    if (!sk_uuid_is_null(gBtSk.dom_prov_uuid)) {
        (void)kern_nexus_deregister_domain_provider(gBtSk.dom_prov_uuid);
    }
    if (gBtSk.bridge != NULL) {
        kfree_data(gBtSk.bridge, sizeof(Tb376fcBtHciBridge));
        gBtSk.bridge = NULL;
    }
    if (gBtSk.lock != NULL) {
        lck_mtx_free(gBtSk.lock, gBtSk.lck_grp);
        gBtSk.lock = NULL;
    }
    if (gBtSk.lck_grp != NULL) {
        lck_grp_free(gBtSk.lck_grp);
        gBtSk.lck_grp = NULL;
    }
    sk_zero(&gBtSk, sizeof(gBtSk));
    gBtSk.active_idx = -1;
    return err;
}

void tb376fc_bt_skywalk_set_fw_ready(uint32_t ready, const uint8_t live_bd_addr_lsb[6]) {
    if (gBtSk.initialized && gBtSk.lock && gBtSk.bridge && live_bd_addr_lsb) {
        lck_mtx_lock(gBtSk.lock);
        sk_copy(gBtSk.bridge->local_bd_addr, live_bd_addr_lsb, 6u);
        lck_mtx_unlock(gBtSk.lock);
    }
    __atomic_store_n(&gBtSk.fw_ready, ready ? 1u : 0u, __ATOMIC_RELEASE);
}

uint32_t tb376fc_bt_skywalk_is_active(void) {
    if (!gBtSk.initialized || !gBtSk.lock) return 0u;
    lck_mtx_lock(gBtSk.lock);
    const int32_t idx = gBtSk.active_idx;
    const uint32_t active = (idx >= 0 && idx < (int32_t)BT_SK_MAX_INSTANCES &&
                             gBtSk.insts[idx].in_use && gBtSk.insts[idx].ch_connected) ? 1u : 0u;
    lck_mtx_unlock(gBtSk.lock);
    return active;
}

void tb376fc_bt_skywalk_on_uart_rx(const uint8_t *data, size_t len) {
    if (!gBtSk.initialized || !gBtSk.lock || !data || len == 0u) return;

    kern_channel_ring_t notify_ring = NULL;
    volatile uint32_t *notify_inflight = NULL;
    uint32_t added = 0u;

    lck_mtx_lock(gBtSk.lock);
    if (!sk_has_connected_channel_locked()) {
        /* Drop unsolicited UART RX when no Skywalk channel is connected. */
        lck_mtx_unlock(gBtSk.lock);
        return;
    }
    added = gBtSk.bridge ? tb376fc_bt_hci_bridge_feed_uart_rx(gBtSk.bridge, data, len) : 0u;
    const int32_t idx = gBtSk.active_idx;
    if (added > 0u && idx >= 0 && idx < (int32_t)BT_SK_MAX_INSTANCES) {
        BtKpipeInst *inst = &gBtSk.insts[idx];
        if (inst->in_use && inst->ch_connected && inst->rx_ring != NULL) {
            notify_ring = inst->rx_ring;
            notify_inflight = &inst->notify_inflight;
            __atomic_fetch_add(notify_inflight, 1u, __ATOMIC_ACQ_REL);
        }
    }
    lck_mtx_unlock(gBtSk.lock);

    sk_notify_ring_finish(notify_ring, notify_inflight);
}

size_t tb376fc_bt_skywalk_pop_uart_tx(uint8_t *out, size_t max_len) {
    if (!gBtSk.initialized || !gBtSk.lock || !out || max_len == 0u) return 0u;
    kern_channel_ring_t wake_tx_ring = NULL;
    volatile uint32_t *wake_tx_inflight = NULL;
    lck_mtx_lock(gBtSk.lock);
    const size_t n = gBtSk.bridge ? tb376fc_bt_hci_bridge_pop_uart_tx(gBtSk.bridge, out, max_len) : 0u;
    const int32_t idx = gBtSk.active_idx;
    if (n > 0u && gBtSk.bridge && idx >= 0 && idx < (int32_t)BT_SK_MAX_INSTANCES) {
        BtKpipeInst *inst = &gBtSk.insts[idx];
        if (inst->in_use && inst->ch_connected && inst->tx_backpressured != 0u &&
            tb376fc_bt_hci_bridge_uart_tx_free(gBtSk.bridge) >= BT_SK_TX_WAKE_WATERMARK) {
            inst->tx_backpressured = 0u;
            if (inst->tx_ring != NULL) {
                wake_tx_ring = inst->tx_ring;
                wake_tx_inflight = &inst->notify_inflight;
                __atomic_fetch_add(wake_tx_inflight, 1u, __ATOMIC_ACQ_REL);
            }
        }
    }
    lck_mtx_unlock(gBtSk.lock);
    sk_notify_ring_finish(wake_tx_ring, wake_tx_inflight);
    return n;
}

uint32_t tb376fc_bt_skywalk_kick_rx(void) {
    if (!gBtSk.initialized || !gBtSk.lock) return 0u;
    kern_channel_ring_t notify_ring = NULL;
    volatile uint32_t *notify_inflight = NULL;
    lck_mtx_lock(gBtSk.lock);
    const int32_t idx = gBtSk.active_idx;
    const uint32_t avail = gBtSk.bridge ? tb376fc_bt_hci_bridge_host_rx_avail(gBtSk.bridge) : 0u;
    if (avail > 0u && idx >= 0 && idx < (int32_t)BT_SK_MAX_INSTANCES) {
        BtKpipeInst *inst = &gBtSk.insts[idx];
        if (inst->in_use && inst->ch_connected && inst->rx_ring != NULL) {
            inst->rx_more_pending = 0u;
            gBtSk.rx_kicks++;
            notify_ring = inst->rx_ring;
            notify_inflight = &inst->notify_inflight;
            __atomic_fetch_add(notify_inflight, 1u, __ATOMIC_ACQ_REL);
        }
    }
    lck_mtx_unlock(gBtSk.lock);
    if (notify_ring != NULL) {
        sk_notify_ring_finish(notify_ring, notify_inflight);
        return 1u;
    }
    return 0u;
}

uint32_t tb376fc_bt_skywalk_tick(uint64_t now_ms) {
    if (!gBtSk.initialized || !gBtSk.lock || !gBtSk.bridge) return 0u;
    lck_mtx_lock(gBtSk.lock);
    const uint32_t expired = tb376fc_bt_hci_bridge_tick(gBtSk.bridge, now_ms);
    lck_mtx_unlock(gBtSk.lock);
    return expired;
}

void tb376fc_bt_skywalk_get_stats(Tb376fcBtSkywalkStats *out) {
    if (!out) return;
    sk_zero(out, sizeof(*out));
    if (!gBtSk.initialized || !gBtSk.lock) return;

    lck_mtx_lock(gBtSk.lock);
    out->initialized = gBtSk.initialized;
    out->settings_enabled = 1u;
    const int32_t idx = gBtSk.active_idx;
    if (idx >= 0 && idx < (int32_t)BT_SK_MAX_INSTANCES) {
        out->ctl_connected = gBtSk.insts[idx].ctl_closed ? 0u : 1u;
        out->ch_connected = gBtSk.insts[idx].ch_connected;
    }
    out->nexus_allocs = gBtSk.nexus_allocs;
    out->disconnects = gBtSk.disconnects;
    out->vsc_intercepted = gBtSk.bridge ? (uint32_t)gBtSk.bridge->vsc_intercepted : 0u;
    out->txq_drops = gBtSk.bridge ? gBtSk.bridge->uart_tx_q.drops : 0u;
    out->rxq_drops = gBtSk.bridge ? gBtSk.bridge->host_rx_q.drops : 0u;
    out->tx_stalls = gBtSk.tx_stalls;
    out->rx_kicks = gBtSk.rx_kicks;
    out->tx_slots = gBtSk.tx_slots;
    out->tx_bytes = gBtSk.tx_bytes;
    out->rx_slots = gBtSk.rx_slots;
    out->rx_bytes = gBtSk.rx_bytes;
    out->acl_tx_pkts = gBtSk.bridge ? gBtSk.bridge->acl_tx_pkts : 0ull;
    out->acl_rx_pkts = gBtSk.bridge ? gBtSk.bridge->acl_rx_pkts : 0ull;
    out->sco_tx_pkts = gBtSk.bridge ? gBtSk.bridge->sco_tx_pkts : 0ull;
    out->sco_rx_pkts = gBtSk.bridge ? gBtSk.bridge->sco_rx_pkts : 0ull;
    out->pen_gestures = gBtSk.bridge ? gBtSk.bridge->pen_gestures_emitted : 0ull;
    if (gBtSk.bridge) {
        out->le_scan_active = gBtSk.bridge->le_scan_active;
        out->le_scan_type = gBtSk.bridge->le_scan_last_type;
        out->le_scan_raw_en = gBtSk.bridge->le_scan_last_raw_en;
        out->classic_scan_en = gBtSk.bridge->classic_scan_enable;
        out->le_scan_iv = gBtSk.bridge->le_scan_last_iv;
        out->le_scan_win = gBtSk.bridge->le_scan_last_win;
    }
    lck_mtx_unlock(gBtSk.lock);
}

void tb376fc_bt_skywalk_set_tx_wake_cb(Tb376fcBtTxWakeCb cb, void *ctx) {
    if (!gBtSk.initialized || !gBtSk.lock) return;
    lck_mtx_lock(gBtSk.lock);
    gBtSk.tx_wake_cb = cb;
    gBtSk.tx_wake_ctx = ctx;
    lck_mtx_unlock(gBtSk.lock);
}

void tb376fc_bt_skywalk_set_config(uint32_t sco_hci_enabled, uint32_t pen_snoop_enabled) {
    if (!gBtSk.initialized || !gBtSk.lock || !gBtSk.bridge) return;
    lck_mtx_lock(gBtSk.lock);
    tb376fc_bt_hci_bridge_set_config(
        gBtSk.bridge,
        sco_hci_enabled ? 1u : 0u,
        pen_snoop_enabled ? 1u : 0u);
    lck_mtx_unlock(gBtSk.lock);
}

uint32_t tb376fc_bt_skywalk_sco_active_count(void) {
    if (!gBtSk.initialized || !gBtSk.lock || !gBtSk.bridge) return 0u;
    lck_mtx_lock(gBtSk.lock);
    const uint32_t n = tb376fc_bt_hci_bridge_sco_active_count(gBtSk.bridge);
    lck_mtx_unlock(gBtSk.lock);
    return n;
}

uint32_t tb376fc_bt_skywalk_uart_tx_avail(void) {
    if (!gBtSk.initialized || !gBtSk.lock || !gBtSk.bridge) return 0u;
    lck_mtx_lock(gBtSk.lock);
    const uint32_t n = tb376fc_bt_hci_bridge_uart_tx_avail(gBtSk.bridge);
    lck_mtx_unlock(gBtSk.lock);
    return n;
}

uint32_t tb376fc_bt_skywalk_sco_cts_abort(void) {
    if (!gBtSk.initialized || !gBtSk.lock || !gBtSk.bridge) return 0u;
    lck_mtx_lock(gBtSk.lock);
    const uint32_t n = tb376fc_bt_hci_bridge_sco_cts_abort(gBtSk.bridge);
    lck_mtx_unlock(gBtSk.lock);
    return n;
}

uint32_t tb376fc_bt_skywalk_sco_cts_try_recover(void) {
    if (!gBtSk.initialized || !gBtSk.lock || !gBtSk.bridge) return 0u;
    lck_mtx_lock(gBtSk.lock);
    const uint32_t n = tb376fc_bt_hci_bridge_sco_cts_try_recover(gBtSk.bridge);
    lck_mtx_unlock(gBtSk.lock);
    return n;
}

void tb376fc_bt_skywalk_get_sleep_state(
    uint32_t *out_sco_cnt,
    uint32_t *out_uart_tx,
    uint32_t *out_host_rx,
    uint32_t *out_le_pending) {
    uint32_t sco = 0u, tx = 0u, rx = 0u, le = 0u;
    if (gBtSk.initialized && gBtSk.lock && gBtSk.bridge) {
        lck_mtx_lock(gBtSk.lock);
        sco = tb376fc_bt_hci_bridge_sco_active_count(gBtSk.bridge);
        tx  = tb376fc_bt_hci_bridge_uart_tx_avail(gBtSk.bridge);
        rx  = tb376fc_bt_hci_bridge_host_rx_avail(gBtSk.bridge);
        le  = tb376fc_bt_hci_bridge_is_le_pending(gBtSk.bridge);
        lck_mtx_unlock(gBtSk.lock);
    }
    if (out_sco_cnt)    *out_sco_cnt    = sco;
    if (out_uart_tx)    *out_uart_tx    = tx;
    if (out_host_rx)    *out_host_rx    = rx;
    if (out_le_pending) *out_le_pending = le;
}

void tb376fc_bt_skywalk_get_worker_state(Tb376fcBtWorkerPollState *out) {
    if (!out) return;
    sk_zero(out, sizeof(*out));
    if (!gBtSk.initialized || !gBtSk.lock) return;

    lck_mtx_lock(gBtSk.lock);
    const int32_t idx = gBtSk.active_idx;
    if (idx >= 0 && idx < (int32_t)BT_SK_MAX_INSTANCES &&
        gBtSk.insts[idx].in_use && gBtSk.insts[idx].ch_connected) {
        out->sk_active = 1u;
    }
    if (gBtSk.bridge) {
        out->sco_active_count  = tb376fc_bt_hci_bridge_sco_active_count(gBtSk.bridge);
        out->uart_tx_avail     = tb376fc_bt_hci_bridge_uart_tx_avail(gBtSk.bridge);
        out->host_rx_avail     = tb376fc_bt_hci_bridge_host_rx_avail(gBtSk.bridge);
        out->le_pending        = tb376fc_bt_hci_bridge_is_le_pending(gBtSk.bridge);
        out->active_conn_count = tb376fc_bt_hci_bridge_active_conn_count(gBtSk.bridge);
        out->data_pkts            = gBtSk.bridge->acl_tx_pkts +
                                    gBtSk.bridge->acl_rx_pkts +
                                    gBtSk.bridge->sco_tx_pkts +
                                    gBtSk.bridge->sco_rx_pkts;
        out->uart_tx_cmd_pkts     = gBtSk.bridge->uart_tx_cmd_pkts;
        out->uart_rx_cmd_evt_pkts = gBtSk.bridge->uart_rx_cmd_evt_pkts;
    }
    lck_mtx_unlock(gBtSk.lock);
}
