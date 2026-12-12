// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735 / TUNAP)
// XNU 12377 BSD Ethernet (en0) yielding default-route & configd PrimaryService
// cleanly to Wi-Fi (en1) whenever tb376fc-wifi/tb376fc-wifi-settings is active!
#include "Tb376fcUsbNcm.h"

#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOService.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <string.h>

extern "C" {
#include <sys/errno.h>
#include <sys/kpi_mbuf.h>
#include <sys/kpi_socket.h>
#include <sys/socket.h>
#include <sys/sockio.h>
#include <sys/sockio_private.h>
#include <net/bpf.h>
#include <net/ethernet.h>
#include <net/if.h>
#include <net/if_ether.h>
#include <net/if_media.h>
#include <net/if_types.h>
#include <net/kpi_interface.h>
#include <net/route.h>
#include <net/route_private.h>
#include <netinet/in.h>

extern int rtrequest_scoped(int req, struct sockaddr *dst, struct sockaddr *gateway,
                            struct sockaddr *netmask, int flags, struct rtentry **ret_nrt,
                            unsigned int ifscope);
extern errno_t ether_attach_inet(ifnet_t ifp, protocol_family_t protocol_family);
extern errno_t ether_attach_inet6(ifnet_t ifp, protocol_family_t protocol_family);
extern Tb376fcUsbNcmEngine *tb376fc_usb_ncm_get_engine(void);
extern int tb376fc_usb_ncm_iokit_publish(const uint8_t mac[6]);

volatile uint32_t tb376fc_ncm_en0_attached = 0u;
volatile uint32_t tb376fc_ncm_en0_ipv4_ok = 0u;
volatile uint64_t tb376fc_ncm_en0_rx_pkts = 0ull;
volatile uint64_t tb376fc_ncm_en0_tx_pkts = 0ull;
volatile uint64_t tb376fc_ncm_en0_tx_drops = 0ull;
volatile uint64_t tb376fc_ncm_en0_arp_rx = 0ull;
volatile uint64_t tb376fc_ncm_en0_icmp_rx = 0ull;
volatile uint64_t tb376fc_ncm_en0_arp_tx = 0ull;
volatile uint64_t tb376fc_ncm_en0_icmp_tx = 0ull;
volatile uint32_t tb376fc_ncm_inet_dns_ok = 0u;
volatile uint32_t tb376fc_ncm_inet_http_ok = 0u;
volatile uint32_t tb376fc_ncm_dhcp_seen = 0u;
}

namespace {

static constexpr uint32_t kTxRingSlots = 64u;
static constexpr uint32_t kMaxEthFrameBytes = 1522u;
static constexpr uint32_t kLogFrameLimit = 40u;

struct NcmTxSlot {
    uint16_t len;
    uint8_t data[kMaxEthFrameBytes];
};

static const uint8_t kEthBroadcast[6] = { 0xffu, 0xffu, 0xffu, 0xffu, 0xffu, 0xffu };
static const int kMediaWords[2] = {
    IFM_MAKEWORD(IFM_ETHER, IFM_AUTO, 0, 0),
    IFM_MAKEWORD(IFM_ETHER, IFM_1000_T, IFM_FDX, 0),
};

static ifnet_t gEn0Ifp = nullptr;
static IOLock *gEn0TxLock = nullptr;
static NcmTxSlot gEn0TxRing[kTxRingSlots];
static uint32_t gEn0TxHead = 0u, gEn0TxTail = 0u, gEn0TxCount = 0u;
static uint32_t gEn0LogCount = 0u;
static uint32_t gEn0Started = 0u;
static uint32_t gInetProbeStarted = 0u;
static uint32_t gWifiYieldMode = 0u;

static bool queryWifiYieldMode() {
    uint32_t ncmPrim = 0u;
    if (PE_parse_boot_argn("tb376fc-ncm-primary", &ncmPrim, sizeof(ncmPrim)) && ncmPrim != 0u) {
        return false;
    }
    uint32_t wifiMode = 0u, wifiSet = 0u;
    (void)PE_parse_boot_argn("tb376fc-wifi", &wifiMode, sizeof(wifiMode));
    (void)PE_parse_boot_argn("tb376fc-wifi-settings", &wifiSet, sizeof(wifiSet));
    return (wifiMode != 0u || wifiSet != 0u);
}

static inline uint16_t rdBe16(const uint8_t *p) {
    return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

static inline uint32_t makeIpv4Be(uint8_t a, uint8_t b, uint8_t c, uint8_t d) {
    return static_cast<uint32_t>(a) | (static_cast<uint32_t>(b) << 8) |
           (static_cast<uint32_t>(c) << 16) | (static_cast<uint32_t>(d) << 24);
}

static bool isIpv4DhcpFrame(const uint8_t *frame, uint32_t len) {
    if (len < 42u || rdBe16(frame + 12u) != 0x0800u) return false;
    if (frame[23] != 17u) return false;
    const uint8_t ihl = static_cast<uint8_t>((frame[14] & 0x0fu) * 4u);
    if (ihl < 20u || len < 14u + static_cast<uint32_t>(ihl) + 8u) return false;
    const uint16_t sp = rdBe16(frame + 14u + ihl);
    const uint16_t dp = rdBe16(frame + 14u + ihl + 2u);
    return (sp == 67u || sp == 68u || dp == 67u || dp == 68u);
}

static void traceEthFrame(const char *dir, const uint8_t *frame, uint32_t len, bool isRx) {
    if (len < 14u) return;
    const uint16_t ethType = rdBe16(frame + 12u);
    bool forceLog = false;
    if (ethType == 0x0806u) {
        __atomic_fetch_add(isRx ? &tb376fc_ncm_en0_arp_rx : &tb376fc_ncm_en0_arp_tx, 1ull, __ATOMIC_RELAXED);
    } else if (ethType == 0x0800u && len >= 34u) {
        const uint8_t proto = frame[23];
        const uint8_t ihl = static_cast<uint8_t>((frame[14] & 0x0fu) * 4u);
        if (proto == 1u) {
            __atomic_fetch_add(isRx ? &tb376fc_ncm_en0_icmp_rx : &tb376fc_ncm_en0_icmp_tx, 1ull, __ATOMIC_RELAXED);
        } else if (proto == 17u && len >= 14u + static_cast<uint32_t>(ihl) + 8u) {
            const uint16_t sp = rdBe16(frame + 14u + ihl);
            const uint16_t dp = rdBe16(frame + 14u + ihl + 2u);
            if (sp == 67u || sp == 68u || dp == 67u || dp == 68u) {
                __atomic_fetch_add(&tb376fc_ncm_dhcp_seen, 1u, __ATOMIC_RELAXED);
                if (tb376fc_ncm_dhcp_seen <= 16u) {
                    IOLog("[tb376fc-ncm-en0] %s DHCP udp %u->%u %u.%u.%u.%u->%u.%u.%u.%u len=%u\n",
                          dir, sp, dp,
                          frame[26], frame[27], frame[28], frame[29],
                          frame[30], frame[31], frame[32], frame[33], static_cast<unsigned>(len));
                    return;
                }
            } else if (sp == 53u || dp == 53u) {
                forceLog = true;
            }
        }
    }

    const uint32_t idx = __atomic_fetch_add(&gEn0LogCount, 1u, __ATOMIC_RELAXED);
    if (!forceLog && idx >= kLogFrameLimit) return;
    if (forceLog && idx >= kLogFrameLimit + 24u) return;

    if (ethType == 0x0806u && len >= 42u) {
        IOLog("[tb376fc-ncm-en0] %s ARP op=%u spa=%u.%u.%u.%u tpa=%u.%u.%u.%u len=%u\n",
              dir, static_cast<unsigned>(rdBe16(frame + 20u)),
              frame[28], frame[29], frame[30], frame[31],
              frame[38], frame[39], frame[40], frame[41], static_cast<unsigned>(len));
    } else if (ethType == 0x0800u && len >= 34u) {
        const uint8_t proto = frame[23];
        const uint8_t ihl = static_cast<uint8_t>((frame[14] & 0x0fu) * 4u);
        uint16_t sp = 0u, dp = 0u;
        if ((proto == 6u || proto == 17u) && len >= 14u + static_cast<uint32_t>(ihl) + 4u) {
            sp = rdBe16(frame + 14u + ihl);
            dp = rdBe16(frame + 14u + ihl + 2u);
        }
        IOLog("[tb376fc-ncm-en0] %s IPv4 p=%u %u.%u.%u.%u:%u->%u.%u.%u.%u:%u len=%u\n",
              dir, static_cast<unsigned>(proto),
              frame[26], frame[27], frame[28], frame[29], sp,
              frame[30], frame[31], frame[32], frame[33], dp, static_cast<unsigned>(len));
    }
}

static errno_t ncmEn0Output(ifnet_t ifp, mbuf_t m) {
    if (!m) return 0;
    const size_t rawLen = mbuf_pkthdr_len(m);
    IOLock *txLk = __atomic_load_n(&gEn0TxLock, __ATOMIC_ACQUIRE);
    if (rawLen < ETHER_HDR_LEN || rawLen > kMaxEthFrameBytes || !txLk) {
        __atomic_fetch_add(&tb376fc_ncm_en0_tx_drops, 1ull, __ATOMIC_RELAXED);
        ifnet_stat_increment_out(ifp, 0, 0, 1);
        mbuf_freem(m);
        return 0;
    }
    uint8_t tmp[kMaxEthFrameBytes];
    if (mbuf_copydata(m, 0u, rawLen, tmp) != 0) {
        __atomic_fetch_add(&tb376fc_ncm_en0_tx_drops, 1ull, __ATOMIC_RELAXED);
        ifnet_stat_increment_out(ifp, 0, 0, 1);
        mbuf_freem(m);
        return 0;
    }
    uint32_t wireLen = static_cast<uint32_t>(rawLen);
    if (wireLen < TB376FC_ETH_MIN_WIRE_FRAME_LEN) {
        memset(tmp + wireLen, 0, TB376FC_ETH_MIN_WIRE_FRAME_LEN - wireLen);
        wireLen = TB376FC_ETH_MIN_WIRE_FRAME_LEN;
    }
    bpf_tap_out(ifp, DLT_EN10MB, m, nullptr, 0);
    mbuf_freem(m);

    // When Wi-Fi is active, never allow configd DHCP on en0 to grab a 10.77.0.1 router/DNS
    // from Linux usb0 dnsmasq and hijack Global IPv4 / Safari away from en1!
    if (gWifiYieldMode != 0u && isIpv4DhcpFrame(tmp, wireLen)) {
        return 0;
    }
    traceEthFrame("TX", tmp, wireLen, false);

    bool queued = false;
    IOLockLock(txLk);
    if (gEn0TxCount < kTxRingSlots) {
        NcmTxSlot *slot = &gEn0TxRing[gEn0TxTail];
        slot->len = static_cast<uint16_t>(wireLen);
        memcpy(slot->data, tmp, wireLen);
        gEn0TxTail = (gEn0TxTail + 1u) % kTxRingSlots;
        gEn0TxCount += 1u;
        queued = true;
    }
    IOLockUnlock(txLk);

    if (queued) {
        __atomic_fetch_add(&tb376fc_ncm_en0_tx_pkts, 1ull, __ATOMIC_RELAXED);
        ifnet_stat_increment_out(ifp, 1, wireLen, 0);
    } else {
        __atomic_fetch_add(&tb376fc_ncm_en0_tx_drops, 1ull, __ATOMIC_RELAXED);
        ifnet_stat_increment_out(ifp, 0, 0, 1);
    }
    return 0;
}

static errno_t ncmEn0Ioctl(ifnet_t ifp, unsigned long cmd, void *data) {
    struct ifreq *ifr = static_cast<struct ifreq *>(data);
    switch (cmd) {
        case SIOCSIFADDR:
            ifnet_set_flags(ifp, IFF_UP | IFF_RUNNING, IFF_UP | IFF_RUNNING);
            return 0;
        case SIOCSIFFLAGS:
        case SIOCADDMULTI:
        case SIOCDELMULTI:
            return 0;
        case SIOCSIFMTU:
            if (!ifr || ifr->ifr_mtu < 68 || ifr->ifr_mtu > 1500) return EINVAL;
            return ifnet_set_mtu(ifp, static_cast<u_int32_t>(ifr->ifr_mtu));
        case SIOCGIFDEVMTU:
            if (!ifr) return EINVAL;
            ifr->ifr_devmtu.ifdm_current = static_cast<int>(ifnet_mtu(ifp));
            ifr->ifr_devmtu.ifdm_max = 1500;
            ifr->ifr_devmtu.ifdm_min = 68;
            return 0;
        case SIOCSIFLLADDR:
            if (!ifr) return EINVAL;
            return ifnet_set_lladdr(ifp, ifr->ifr_addr.sa_data, ETHER_ADDR_LEN);
        case SIOCGIFMEDIA64:
        case SIOCGIFXMEDIA64: {
            struct ifmediareq64 *ifmr = static_cast<struct ifmediareq64 *>(data);
            if (!ifmr) return EINVAL;
            ifmr->ifm_current = kMediaWords[0];
            if (gWifiYieldMode != 0u) {
                // Report valid Ethernet media WITHOUT IFM_ACTIVE so configd/IPConfiguration/IPMonitor
                // never runs DHCP on en0 or promotes wired en0 above Wi-Fi en1!
                ifmr->ifm_active = IFM_ETHER;
                ifmr->ifm_status = IFM_AVALID;
            } else {
                ifmr->ifm_active = kMediaWords[1];
                ifmr->ifm_status = IFM_AVALID | IFM_ACTIVE;
            }
            ifmr->ifm_mask = 0;
            if (ifmr->ifmu_ulist == 0) {
                ifmr->ifm_count = 2;
                return 0;
            }
            const int cnt = (ifmr->ifm_count < 2) ? ifmr->ifm_count : 2;
            ifmr->ifm_count = cnt;
            return (cnt > 0) ? copyout(kMediaWords, ifmr->ifmu_ulist, static_cast<size_t>(cnt) * sizeof(int)) : 0;
        }
        default: {
            static uint32_t sUnknownIoctls = 0u;
            if (__atomic_fetch_add(&sUnknownIoctls, 1u, __ATOMIC_RELAXED) < 16u) {
                IOLog("[tb376fc-ncm-en0] ioctl EOPNOTSUPP cmd=0x%lx\n", cmd);
            }
            return EOPNOTSUPP;
        }
    }
}

static void ncmEn0RxFrameCallback(void *ctx, const uint8_t *frame, uint32_t frameLen, uint16_t ntbSequence) {
    (void)ctx;
    (void)ntbSequence;
    ifnet_t ifp = __atomic_load_n(&gEn0Ifp, __ATOMIC_ACQUIRE);
    if (!ifp || !frame || frameLen < ETHER_HDR_LEN || frameLen > kMaxEthFrameBytes) return;
    if (gWifiYieldMode != 0u && isIpv4DhcpFrame(frame, frameLen)) return;
    traceEthFrame("RX", frame, frameLen, true);

    unsigned int maxChunks = 1u;
    mbuf_t m = nullptr;
    if (mbuf_allocpacket(MBUF_DONTWAIT, frameLen, &maxChunks, &m) != 0 || !m) {
        ifnet_stat_increment_in(ifp, 0, 0, 1);
        return;
    }
    if (mbuf_copyback(m, 0, frameLen, frame, MBUF_DONTWAIT) != 0) {
        mbuf_freem(m);
        ifnet_stat_increment_in(ifp, 0, 0, 1);
        return;
    }
    bpf_tap_in(ifp, DLT_EN10MB, m, nullptr, 0);
    void *hdr = mbuf_data(m);
    mbuf_pkthdr_setheader(m, hdr);
    mbuf_adj(m, ETHER_HDR_LEN);
    mbuf_pkthdr_setrcvif(m, ifp);

    struct ifnet_stat_increment_param inc{};
    inc.packets_in = 1;
    inc.bytes_in = frameLen;
    if (ifnet_input(ifp, m, &inc) != 0) {
        mbuf_freem(m);
        ifnet_stat_increment_in(ifp, 0, 0, 1);
    } else {
        __atomic_fetch_add(&tb376fc_ncm_en0_rx_pkts, 1ull, __ATOMIC_RELAXED);
    }
}

static errno_t configureEn0Ipv4AndDefaultRoute(const char *ifName, bool addDefaultGw) {
    socket_t so = nullptr;
    errno_t err = sock_socket(PF_INET, SOCK_DGRAM, 0, nullptr, nullptr, &so);
    if (err != 0 || !so) return err ? err : ENOMEM;

    struct ifreq ifr{};
    strlcpy(ifr.ifr_name, ifName, sizeof(ifr.ifr_name));
    ifr.ifr_flags = static_cast<short>(IFF_UP | IFF_BROADCAST | IFF_RUNNING | IFF_SIMPLEX | IFF_MULTICAST);
    (void)sock_ioctl(so, SIOCSIFFLAGS, &ifr);

    struct ifaliasreq ifra{};
    strlcpy(ifra.ifra_name, ifName, sizeof(ifra.ifra_name));
    auto setSin = [](struct sockaddr *sa, uint32_t ipBe) {
        auto *sin = reinterpret_cast<struct sockaddr_in *>(sa);
        sin->sin_len = sizeof(struct sockaddr_in);
        sin->sin_family = AF_INET;
        sin->sin_addr.s_addr = ipBe;
    };
    setSin(&ifra.ifra_addr, makeIpv4Be(10u, 77u, 0u, 2u));
    setSin(&ifra.ifra_mask, makeIpv4Be(255u, 255u, 255u, 0u));
    setSin(&ifra.ifra_broadaddr, makeIpv4Be(10u, 77u, 0u, 255u));
    err = sock_ioctl(so, SIOCAIFADDR, &ifra);
    sock_close(so);
    if (err != 0) return err;

    if (!addDefaultGw) {
        IOLog("[tb376fc-ncm-en0] wifi-yield active: en0=10.77.0.2/24 local-only (NO 0.0.0.0/0 gw, IFM_ACTIVE=0)\n");
        return 0;
    }

    // Legacy NCM-primary mode only: Add default route 0.0.0.0/0 -> 10.77.0.1
    struct sockaddr_in dst{}, gw{}, mask{};
    dst.sin_len = sizeof(dst); dst.sin_family = AF_INET; dst.sin_addr.s_addr = 0u;
    mask.sin_len = sizeof(mask); mask.sin_family = AF_INET; mask.sin_addr.s_addr = 0u;
    gw.sin_len = sizeof(gw); gw.sin_family = AF_INET; gw.sin_addr.s_addr = makeIpv4Be(10u, 77u, 0u, 1u);
    const int rrc = rtrequest_scoped(
        RTM_ADD,
        reinterpret_cast<struct sockaddr *>(&dst),
        reinterpret_cast<struct sockaddr *>(&gw),
        reinterpret_cast<struct sockaddr *>(&mask),
        RTF_UP | RTF_GATEWAY | RTF_STATIC,
        nullptr,
        IFSCOPE_NONE);
    IOLog("[tb376fc-ncm-en0] default route 0.0.0.0/0 -> 10.77.0.1 rc=%d\n", rrc);
    return 0;
}

static bool probeDnsCaptiveApple(uint32_t *outIpBe) {
    static const uint8_t kDnsQuery[] = {
        0x77u, 0xb4u, 0x01u, 0x00u, 0x00u, 0x01u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u,
        7u, 'c','a','p','t','i','v','e', 5u, 'a','p','p','l','e', 3u, 'c','o','m', 0u,
        0x00u, 0x01u, 0x00u, 0x01u
    };
    socket_t so = nullptr;
    if (sock_socket(PF_INET, SOCK_DGRAM, IPPROTO_UDP, nullptr, nullptr, &so) != 0 || !so) return false;
    struct timeval tv{ 2, 0 };
    (void)sock_setsockopt(so, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    struct sockaddr_in dns{};
    dns.sin_len = sizeof(dns);
    dns.sin_family = AF_INET;
    dns.sin_port = htons(53u);
    dns.sin_addr.s_addr = makeIpv4Be(10u, 77u, 0u, 1u);

    struct msghdr msg{};
    struct iovec iov{ const_cast<uint8_t *>(kDnsQuery), sizeof(kDnsQuery) };
    msg.msg_name = &dns;
    msg.msg_namelen = sizeof(dns);
    msg.msg_iov = &iov;
    msg.msg_iovlen = 1;
    size_t sent = 0u;
    const errno_t serr = sock_send(so, &msg, 0, &sent);
    if (serr != 0 || sent != sizeof(kDnsQuery)) {
        sock_close(so);
        return false;
    }

    uint8_t resp[512];
    memset(resp, 0, sizeof(resp));
    struct msghdr rmsg{};
    struct iovec riov{ resp, sizeof(resp) };
    rmsg.msg_iov = &riov;
    rmsg.msg_iovlen = 1;
    size_t got = 0u;
    const errno_t rerr = sock_receive(so, &rmsg, 0, &got);
    sock_close(so);
    if (rerr != 0 || got < 12u || resp[0] != 0x77u || resp[1] != 0xb4u) {
        return false;
    }

    for (size_t i = 12u; i + 14u <= got; ++i) {
        if (resp[i] == 0x00u && resp[i + 1u] == 0x01u &&
            resp[i + 2u] == 0x00u && resp[i + 3u] == 0x01u &&
            resp[i + 8u] == 0x00u && resp[i + 9u] == 0x04u) {
            *outIpBe = makeIpv4Be(resp[i + 10u], resp[i + 11u], resp[i + 12u], resp[i + 13u]);
            return true;
        }
    }
    return false;
}

static bool probeHttpCaptiveApple(uint32_t ipBe) {
    socket_t so = nullptr;
    if (sock_socket(PF_INET, SOCK_STREAM, IPPROTO_TCP, nullptr, nullptr, &so) != 0 || !so) return false;
    struct timeval tv{ 4, 0 };
    (void)sock_setsockopt(so, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    (void)sock_setsockopt(so, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    struct sockaddr_in dst{};
    dst.sin_len = sizeof(dst);
    dst.sin_family = AF_INET;
    dst.sin_port = htons(80u);
    dst.sin_addr.s_addr = ipBe;
    if (sock_connect(so, reinterpret_cast<struct sockaddr *>(&dst), 0) != 0) {
        sock_close(so);
        return false;
    }
    static const char kReq[] =
        "GET /hotspot-detect.html HTTP/1.0\r\n"
        "Host: captive.apple.com\r\n"
        "User-Agent: TB376FC-iPadOS27-NCM\r\n"
        "Connection: close\r\n\r\n";
    struct msghdr smsg{};
    struct iovec siov{ const_cast<char *>(kReq), sizeof(kReq) - 1u };
    smsg.msg_iov = &siov;
    smsg.msg_iovlen = 1;
    size_t sent = 0u;
    (void)sock_send(so, &smsg, 0, &sent);

    char rx[256];
    memset(rx, 0, sizeof(rx));
    struct msghdr rmsg{};
    struct iovec riov{ rx, sizeof(rx) - 1u };
    rmsg.msg_iov = &riov;
    rmsg.msg_iovlen = 1;
    size_t got = 0u;
    (void)sock_receive(so, &rmsg, 0, &got);
    sock_close(so);
    return (got >= 12u && memcmp(rx, "HTTP/", 5u) == 0);
}

static void batch4InternetProbeThread(void * /*param*/, wait_result_t /*wr*/) {
    for (uint32_t s = 0u; s < 30u; ++s) {
        if (tb376fc_usb_ncm_link_up != 0u) break;
        IOSleep(1000);
    }
    IOSleep(3000);
    uint32_t ipBe = 0u;
    for (uint32_t attempt = 0u; attempt < 8u; ++attempt) {
        if (probeDnsCaptiveApple(&ipBe)) {
            tb376fc_ncm_inet_dns_ok = 1u;
            if (probeHttpCaptiveApple(ipBe)) {
                tb376fc_ncm_inet_http_ok = 1u;
            }
            break;
        }
        IOSleep(2000);
    }
    thread_terminate(current_thread());
}

}  // namespace

extern "C" int tb376fc_usb_ncm_net_start(void) {
    if (tb376fc_usb_ncm_mode != 2u || tb376fc_usb_ncm_status != TB376FC_USBNCM_OK) {
        return TB376FC_USBNCM_ERR_DISABLED;
    }
    if (__atomic_exchange_n(&gEn0Started, 1u, __ATOMIC_ACQ_REL) != 0u) {
        return TB376FC_USBNCM_OK;
    }
    Tb376fcUsbNcmEngine *ncm = tb376fc_usb_ncm_get_engine();
    if (!ncm || !ncm->initialized) {
        __atomic_store_n(&gEn0Started, 0u, __ATOMIC_RELEASE);
        return TB376FC_USBNCM_ERR_STATE;
    }

    IOLock *txLk = IOLockAlloc();
    if (!txLk) {
        __atomic_store_n(&gEn0Started, 0u, __ATOMIC_RELEASE);
        return TB376FC_USBNCM_ERR_NOMEM;
    }
    __atomic_store_n(&gEn0TxLock, txLk, __ATOMIC_RELEASE);

    const bool wifiYield = queryWifiYieldMode();
    gWifiYieldMode = wifiYield ? 1u : 0u;

    static const char kUniqueId[] = "tb376fc-usb-ncm-en0";
    struct ifnet_init_eparams init{};
    init.ver = IFNET_INIT_CURRENT_VERSION;
    init.len = sizeof(init);
    init.flags = IFNET_INIT_LEGACY | IFNET_INIT_NX_NOAUTO;
    init.uniqueid = kUniqueId;
    init.uniqueid_len = static_cast<u_int32_t>(sizeof(kUniqueId) - 1u);
    init.name = "en";
    init.unit = 0u;
    init.family = IFNET_FAMILY_ETHERNET;
    init.type = IFT_ETHER;
    init.output = ncmEn0Output;
    init.demux = ether_demux;
    init.add_proto = ether_add_proto;
    init.del_proto = ether_del_proto;
    init.check_multi = ether_check_multi;
    init.framer_extended = ether_frameout_extended;
    init.softc = ncm;
    init.ioctl = ncmEn0Ioctl;
    init.broadcast_addr = kEthBroadcast;
    init.broadcast_len = ETHER_ADDR_LEN;

    ifnet_t ifp = nullptr;
    if (ifnet_allocate_extended(&init, &ifp) != 0 || !ifp) {
        __atomic_store_n(&gEn0TxLock, nullptr, __ATOMIC_RELEASE);
        IOLockFree(txLk);
        __atomic_store_n(&gEn0Started, 0u, __ATOMIC_RELEASE);
        return TB376FC_USBNCM_ERR_NOMEM;
    }
    (void)ifnet_set_mtu(ifp, 1500u);
    (void)ifnet_set_hdrlen(ifp, ETHER_HDR_LEN);
    (void)ifnet_set_addrlen(ifp, ETHER_ADDR_LEN);
    (void)ifnet_set_baudrate(ifp, UINT64_C(480000000));
    (void)ifnet_set_flags(ifp, IFF_BROADCAST | IFF_SIMPLEX | IFF_MULTICAST | IFF_RUNNING, 0xffffu);
    if (ifnet_attach(ifp, nullptr) != 0) {
        ifnet_release(ifp);
        __atomic_store_n(&gEn0TxLock, nullptr, __ATOMIC_RELEASE);
        IOLockFree(txLk);
        __atomic_store_n(&gEn0Started, 0u, __ATOMIC_RELEASE);
        return TB376FC_USBNCM_ERR_STATE;
    }
    (void)ifnet_set_lladdr(ifp, ncm->deviceMac, ETHER_ADDR_LEN);
    const errno_t inetErr = ether_attach_inet(ifp, PF_INET);
    const errno_t inet6Err = ether_attach_inet6(ifp, PF_INET6);
    const errno_t bpfErr = bpf_attach(ifp, DLT_EN10MB, ETHER_HDR_LEN, nullptr, nullptr);

    __atomic_store_n(&gEn0Ifp, ifp, __ATOMIC_RELEASE);
    tb376fcUsbNcmSetRxCallback(ncm, ncmEn0RxFrameCallback, ifp);
    tb376fc_ncm_en0_attached = 1u;

    const int iokRc = tb376fc_usb_ncm_iokit_publish(ncm->deviceMac);
    const errno_t ipErr = configureEn0Ipv4AndDefaultRoute("en0", !wifiYield);
    if (ipErr == 0) tb376fc_ncm_en0_ipv4_ok = 1u;

    IOLog("[tb376fc-ncm-en0] READY en0 wifi_yield=%u mac=%02x:%02x:%02x:%02x:%02x:%02x ip=10.77.0.2/24 gw=%s "
          "iokit=%d inet=%d inet6=%d bpf=%d ip_cfg=%d\n",
          gWifiYieldMode,
          ncm->deviceMac[0], ncm->deviceMac[1], ncm->deviceMac[2],
          ncm->deviceMac[3], ncm->deviceMac[4], ncm->deviceMac[5],
          wifiYield ? "none" : "10.77.0.1",
          iokRc, inetErr, inet6Err, bpfErr, ipErr);

    if (!wifiYield && __atomic_exchange_n(&gInetProbeStarted, 1u, __ATOMIC_ACQ_REL) == 0u) {
        thread_t thr = nullptr;
        if (kernel_thread_start(batch4InternetProbeThread, nullptr, &thr) == KERN_SUCCESS) {
            thread_deallocate(thr);
        }
    }
    return TB376FC_USBNCM_OK;
}

extern "C" void tb376fc_usb_ncm_net_poll(void) {
    IOLock *txLk = __atomic_load_n(&gEn0TxLock, __ATOMIC_ACQUIRE);
    if (!txLk || tb376fc_usb_ncm_mode != 2u) return;
    Tb376fcUsbNcmEngine *ncm = tb376fc_usb_ncm_get_engine();
    if (!ncm || !ncm->initialized || !ncm->attached || !ncm->engine) return;

    if (ncm->engine->configured && ncm->linkUp && !ncm->txInFlight) {
        for (uint32_t drained = 0u; drained < 8u; ++drained) {
            uint16_t frameLen = 0u;
            uint8_t frameBuf[kMaxEthFrameBytes];
            bool haveFrame = false;
            IOLockLock(txLk);
            if (gEn0TxCount > 0u) {
                frameLen = gEn0TxRing[gEn0TxHead].len;
                memcpy(frameBuf, gEn0TxRing[gEn0TxHead].data, frameLen);
                haveFrame = true;
            }
            IOLockUnlock(txLk);
            if (!haveFrame) break;
            if (tb376fcUsbNcmEnqueueTxFrame(ncm, frameBuf, frameLen) == TB376FC_USBNCM_OK) {
                IOLockLock(txLk);
                if (gEn0TxCount > 0u) {
                    gEn0TxHead = (gEn0TxHead + 1u) % kTxRingSlots;
                    gEn0TxCount -= 1u;
                }
                IOLockUnlock(txLk);
            } else {
                break;
            }
        }
    }
    (void)tb376fc_usb_ncm_poll();
}
