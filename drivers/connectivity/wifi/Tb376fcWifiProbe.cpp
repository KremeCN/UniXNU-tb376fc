/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Forensic Instrumentation:
 * Strict en1-Bound (IP_BOUND_IF) DHCP/DNS/HTTP Internet Probe with sock_send/sock_receive errno.
 * Strictly general-regs-only: 0 FP/SIMD, 0 libc/WC builtins, 0 __mod_init_func.
 * Exact C ABI parity with sealed Tb376fcWifiProbe.o (+0 B static __DATA delta).
 */

#include "Tb376fcWifiProbe.h"
#include "Tb376fcWcn7750Internal.h"
#include "Tb376fcWifiPs.h"

#if !defined(TB376FC_WIFI_HOST_TEST) || !TB376FC_WIFI_HOST_TEST
#include <IOKit/IOLib.h>
#include <pexpert/pexpert.h>
extern "C" {
#include <sys/errno.h>
#include <sys/socket.h>
#include <sys/kpi_socket.h>
#include <sys/time.h>
#include <net/if.h>
#include <net/kpi_interface.h>
#include <netinet/in.h>

extern kern_return_t kernel_thread_start(
    void (*continuation)(void *, int),
    void *parameter,
    thread_t *new_thread);
extern void thread_deallocate(thread_t thread);
}
#endif

using namespace tb376fc_wifi_priv;

extern "C" bool tb376fc_wifi_is_valid_dhcp_ipv4(const uint8_t ip[4]) {
    if (!ip) return false;
    if (ip[0] == 0u || ip[0] == 127u || ip[0] >= 224u) return false;
    if (ip[0] == 169u && ip[1] == 254u) return false;
    return true;
}

extern "C" size_t tb376fc_wifi_build_dns_query(
    uint16_t txid, const char *hostname, uint8_t *out_buf, size_t out_cap) {
    if (!hostname || !out_buf || out_cap < 32u) return 0u;
    wcnZero(out_buf, 12u);
    wrBe16(out_buf + 0u, txid);
    wrBe16(out_buf + 2u, 0x0100u); /* Standard query, RD=1 */
    wrBe16(out_buf + 4u, 1u);      /* QDCOUNT = 1 */

    size_t pos = 12u;
    size_t i = 0u;
    while (hostname[i] != '\0') {
        size_t lblStart = i;
        while (hostname[i] != '\0' && hostname[i] != '.') ++i;
        const size_t lblLen = i - lblStart;
        if (lblLen == 0u || lblLen > 63u || pos + 1u + lblLen + 5u > out_cap) return 0u;
        out_buf[pos++] = static_cast<uint8_t>(lblLen);
        for (size_t k = 0u; k < lblLen; ++k) {
            out_buf[pos++] = static_cast<uint8_t>(hostname[lblStart + k]);
        }
        if (hostname[i] == '.') ++i;
    }
    if (pos + 5u > out_cap) return 0u;
    out_buf[pos++] = 0u;             /* root label */
    wrBe16(out_buf + pos, 1u);     /* QTYPE = A */
    pos += 2u;
    wrBe16(out_buf + pos, 1u);     /* QCLASS = IN */
    pos += 2u;
    return pos;
}

static bool skipDnsName(const uint8_t *buf, size_t len, size_t *io_pos) {
    size_t p = *io_pos;
    uint32_t guard = 0u;
    while (p < len && guard++ < 64u) {
        const uint8_t b = buf[p];
        if (b == 0u) {
            *io_pos = p + 1u;
            return true;
        }
        if ((b & 0xc0u) == 0xc0u) {
            if (p + 2u > len) return false;
            *io_pos = p + 2u;
            return true;
        }
        if ((b & 0xc0u) != 0u) return false;
        p += 1u + static_cast<size_t>(b);
    }
    return false;
}

extern "C" bool tb376fc_wifi_parse_dns_a_resp(
    const uint8_t *resp, size_t resp_len, uint16_t exp_txid, uint8_t out_ipv4[4]) {
    if (!resp || !out_ipv4 || resp_len < 12u) return false;
    if (rdBe16(resp + 0u) != exp_txid) return false;
    const uint16_t flags = rdBe16(resp + 2u);
    if ((flags & 0x8000u) == 0u || (flags & 0x000fu) != 0u) return false; /* QR=1, RCODE=0 */
    const uint16_t qdCnt = rdBe16(resp + 4u);
    const uint16_t anCnt = rdBe16(resp + 6u);
    if (anCnt == 0u) return false;

    size_t p = 12u;
    for (uint16_t q = 0u; q < qdCnt; ++q) {
        if (!skipDnsName(resp, resp_len, &p) || p + 4u > resp_len) return false;
        p += 4u;
    }
    for (uint16_t a = 0u; a < anCnt; ++a) {
        if (!skipDnsName(resp, resp_len, &p) || p + 10u > resp_len) return false;
        const uint16_t rtype = rdBe16(resp + p + 0u);
        const uint16_t rclass = rdBe16(resp + p + 2u);
        const uint16_t rdlen = rdBe16(resp + p + 8u);
        p += 10u;
        if (p + rdlen > resp_len) return false;
        if (rtype == 1u && rclass == 1u && rdlen == 4u) {
            wcnCopy(out_ipv4, resp + p, 4u);
            return true;
        }
        p += rdlen;
    }
    return false;
}

extern "C" uint16_t tb376fc_wifi_parse_http_status(const uint8_t *resp, size_t resp_len) {
    if (!resp || resp_len < 12u) return 0u;
    if (resp[0] != 'H' || resp[1] != 'T' || resp[2] != 'T' || resp[3] != 'P' || resp[4] != '/') {
        return 0u;
    }
    size_t p = 5u;
    while (p < resp_len && resp[p] != ' ' && p < 12u) ++p;
    if (p + 4u > resp_len || resp[p] != ' ') return 0u;
    ++p;
    if (resp[p] < '0' || resp[p] > '9' ||
        resp[p + 1u] < '0' || resp[p + 1u] > '9' ||
        resp[p + 2u] < '0' || resp[p + 2u] > '9') {
        return 0u;
    }
    return static_cast<uint16_t>(
        (resp[p] - '0') * 100u + (resp[p + 1u] - '0') * 10u + (resp[p + 2u] - '0'));
}

#if !defined(TB376FC_WIFI_HOST_TEST) || !TB376FC_WIFI_HOST_TEST

namespace {

struct WifiProbeArgs {
    ifnet_t ifp;
    uint8_t en1_ip[4];
    const volatile uint64_t *tx_counter;
    const volatile uint64_t *rx_counter;
};

static WifiProbeArgs gProbeArgs;
static volatile uint32_t gProbeRunning = 0u;
static volatile uint32_t gProbeDone = 0u;

static bool probeDnsOnce(
    uint32_t ifIdx,
    const uint8_t dnsServer[4],
    uint8_t outIp[4],
    int *outSendErr,
    int *outRecvErr) {
    if (outSendErr) *outSendErr = 0;
    if (outRecvErr) *outRecvErr = 0;
    socket_t so = nullptr;
    const errno_t skErr = sock_socket(PF_INET, SOCK_DGRAM, IPPROTO_UDP, nullptr, nullptr, &so);
    if (skErr != 0 || !so) {
        if (outSendErr) *outSendErr = (skErr != 0) ? static_cast<int>(skErr) : -1;
        return false;
    }
    struct timeval tv;
    tv.tv_sec = 2;
    tv.tv_usec = 0;
    (void)sock_setsockopt(so, IPPROTO_IP, IP_BOUND_IF, &ifIdx, static_cast<int>(sizeof(ifIdx)));
    (void)sock_setsockopt(so, SOL_SOCKET, SO_RCVTIMEO, &tv, static_cast<int>(sizeof(tv)));
    (void)sock_setsockopt(so, SOL_SOCKET, SO_SNDTIMEO, &tv, static_cast<int>(sizeof(tv)));

    uint8_t qbuf[64];
    const uint16_t txid = 0x7750u;
    const size_t qlen = tb376fc_wifi_build_dns_query(txid, "captive.apple.com", qbuf, sizeof(qbuf));
    if (qlen == 0u) {
        sock_close(so);
        if (outSendErr) *outSendErr = EINVAL;
        return false;
    }

    struct sockaddr_in dst;
    wcnZero(&dst, sizeof(dst));
    dst.sin_len = sizeof(dst);
    dst.sin_family = AF_INET;
    dst.sin_port = htons(53u);
    wcnCopy(&dst.sin_addr, dnsServer, 4u);

    struct iovec iov;
    iov.iov_base = qbuf;
    iov.iov_len = qlen;
    struct msghdr msg;
    wcnZero(&msg, sizeof(msg));
    msg.msg_name = &dst;
    msg.msg_namelen = sizeof(dst);
    msg.msg_iov = &iov;
    msg.msg_iovlen = 1;

    size_t sent = 0u;
    bool ok = false;
    const errno_t sErr = sock_send(so, &msg, 0, &sent);
    if (outSendErr) *outSendErr = static_cast<int>(sErr);
    if (sErr == 0 && sent == qlen) {
        uint8_t rbuf[512];
        wcnZero(rbuf, sizeof(rbuf));
        iov.iov_base = rbuf;
        iov.iov_len = sizeof(rbuf);
        wcnZero(&msg, sizeof(msg));
        msg.msg_iov = &iov;
        msg.msg_iovlen = 1;
        size_t got = 0u;
        const errno_t rErr = sock_receive(so, &msg, 0, &got);
        if (outRecvErr) *outRecvErr = static_cast<int>(rErr);
        if (rErr == 0 && got >= 12u) {
            ok = tb376fc_wifi_parse_dns_a_resp(rbuf, got, txid, outIp);
        }
    }
    sock_close(so);
    return ok;
}

static uint16_t probeHttpGet(uint32_t ifIdx, const uint8_t targetIp[4]) {
    socket_t so = nullptr;
    if (sock_socket(PF_INET, SOCK_STREAM, IPPROTO_TCP, nullptr, nullptr, &so) != 0 || !so) {
        return 0u;
    }
    struct timeval tv;
    tv.tv_sec = 3;
    tv.tv_usec = 0;
    (void)sock_setsockopt(so, IPPROTO_IP, IP_BOUND_IF, &ifIdx, static_cast<int>(sizeof(ifIdx)));
    (void)sock_setsockopt(so, SOL_SOCKET, SO_RCVTIMEO, &tv, static_cast<int>(sizeof(tv)));
    (void)sock_setsockopt(so, SOL_SOCKET, SO_SNDTIMEO, &tv, static_cast<int>(sizeof(tv)));

    struct sockaddr_in dst;
    wcnZero(&dst, sizeof(dst));
    dst.sin_len = sizeof(dst);
    dst.sin_family = AF_INET;
    dst.sin_port = htons(80u);
    wcnCopy(&dst.sin_addr, targetIp, 4u);

    uint16_t status = 0u;
    if (sock_connect(so, reinterpret_cast<const struct sockaddr *>(&dst), 0) == 0) {
        static const char kReq[] =
            "GET /hotspot-detect.html HTTP/1.1\r\n"
            "Host: captive.apple.com\r\n"
            "User-Agent: TB376FC-WiFi\r\n"
            "Connection: close\r\n\r\n";
        struct iovec iov;
        iov.iov_base = const_cast<char *>(kReq);
        iov.iov_len = sizeof(kReq) - 1u;
        struct msghdr msg;
        wcnZero(&msg, sizeof(msg));
        msg.msg_iov = &iov;
        msg.msg_iovlen = 1;
        size_t sent = 0u;
        if (sock_send(so, &msg, 0, &sent) == 0 && sent > 0u) {
            uint8_t rbuf[256];
            wcnZero(rbuf, sizeof(rbuf));
            iov.iov_base = rbuf;
            iov.iov_len = sizeof(rbuf);
            wcnZero(&msg, sizeof(msg));
            msg.msg_iov = &iov;
            msg.msg_iovlen = 1;
            size_t got = 0u;
            if (sock_receive(so, &msg, 0, &got) == 0 && got >= 12u) {
                status = tb376fc_wifi_parse_http_status(rbuf, got);
            }
        }
    }
    sock_close(so);
    return status;
}

static bool probeTcpPort443(uint32_t ifIdx, const uint8_t targetIp[4]) {
    socket_t so = nullptr;
    if (sock_socket(PF_INET, SOCK_STREAM, IPPROTO_TCP, nullptr, nullptr, &so) != 0 || !so) {
        return false;
    }
    struct timeval tv;
    tv.tv_sec = 3;
    tv.tv_usec = 0;
    (void)sock_setsockopt(so, IPPROTO_IP, IP_BOUND_IF, &ifIdx, static_cast<int>(sizeof(ifIdx)));
    (void)sock_setsockopt(so, SOL_SOCKET, SO_RCVTIMEO, &tv, static_cast<int>(sizeof(tv)));
    (void)sock_setsockopt(so, SOL_SOCKET, SO_SNDTIMEO, &tv, static_cast<int>(sizeof(tv)));

    struct sockaddr_in dst;
    wcnZero(&dst, sizeof(dst));
    dst.sin_len = sizeof(dst);
    dst.sin_family = AF_INET;
    dst.sin_port = htons(443u);
    wcnCopy(&dst.sin_addr, targetIp, 4u);
    const bool ok = (sock_connect(so, reinterpret_cast<const struct sockaddr *>(&dst), 0) == 0);
    sock_close(so);
    return ok;
}

static uint64_t probeNowMs(void) {
    uint64_t abstime = 0ull, nsec = 0ull;
    clock_get_uptime(&abstime);
    absolutetime_to_nanoseconds(abstime, &nsec);
    return nsec / 1000000ull;
}

/*
 * Deterministic LAN UDP heavy-TX stress (boot-arg `tb376fc-wifi-txstress=<0|N>`, default 0 = inert):
 *   - Waits in 1 s chunks until uptime >= 135 s (guaranteed post-BFU, active bluetoothd c1a=2 &
 *     0x2043 5% BLE scan; prevents false pass during quiet 86..115 s pre-bluetoothd window).
 *   - Sends N paced 64 B UDP frames (4 pkts / 10 ms ~= 400 pkt/s -> 6,000 pkts spans ~15 s) to
 *     en1 gateway x.y.z.1:9 (IP_BOUND_IF, zero WAN dependency).
 *   - Runs at most ONCE per boot (bit 1 of gProbeDone -> +0 B static __DATA).
 *   - Bounded backpressure/stall abort + guaranteed sock_close (0 socket/mbuf leaks).
 */
static void runEn1TxStress(uint32_t ifIdx, const uint8_t en1Ip[4], uint32_t targetN) {
    if (targetN == 0u || !en1Ip) return;
    if ((__atomic_fetch_or(&gProbeDone, 2u, __ATOMIC_ACQ_REL) & 2u) != 0u) return;

    /* Wait until post-BFU active bluetoothd window (up >= 135 s), aborting if en1 goes down */
    for (uint32_t w = 0u; w < 180u; ++w) {
        const uint64_t remMs = tb376fc_wifi_txstress_wait_ms(probeNowMs());
        if (remMs == 0ull) {
            break;
        }
        if (!gProbeArgs.ifp || (ifnet_flags(gProbeArgs.ifp) & IFF_UP) == 0u) {
            const uint64_t upAbort = probeNowMs();
            IOLog("[tb376fc-wifi-txstress] en1 up=%llu gw=%u.%u.%u.1 n=%u sent=0 err=1 e=%d tx=0->0 rx=0->0 ms=0\n",
                  static_cast<unsigned long long>(upAbort),
                  en1Ip[0], en1Ip[1], en1Ip[2], targetN, static_cast<int>(ENETDOWN));
            return;
        }
        IOSleep((remMs >= 1000ull) ? 1000u : static_cast<unsigned int>(remMs));
    }

    const uint64_t t0Ms = probeNowMs();
    const uint64_t tx0 =
        gProbeArgs.tx_counter ? __atomic_load_n(gProbeArgs.tx_counter, __ATOMIC_RELAXED) : 0ull;
    const uint64_t rx0 =
        gProbeArgs.rx_counter ? __atomic_load_n(gProbeArgs.rx_counter, __ATOMIC_RELAXED) : 0ull;

    socket_t so = nullptr;
    const errno_t skErr = sock_socket(PF_INET, SOCK_DGRAM, IPPROTO_UDP, nullptr, nullptr, &so);
    if (skErr != 0 || !so) {
        IOLog("[tb376fc-wifi-txstress] en1 up=%llu gw=%u.%u.%u.1 n=%u sent=0 err=1 e=%d tx=%llu->%llu rx=%llu->%llu ms=0\n",
              static_cast<unsigned long long>(t0Ms),
              en1Ip[0], en1Ip[1], en1Ip[2], targetN, static_cast<int>(skErr),
              static_cast<unsigned long long>(tx0), static_cast<unsigned long long>(tx0),
              static_cast<unsigned long long>(rx0), static_cast<unsigned long long>(rx0));
        return;
    }

    struct timeval tv;
    tv.tv_sec = 1;
    tv.tv_usec = 0;
    (void)sock_setsockopt(so, IPPROTO_IP, IP_BOUND_IF, &ifIdx, static_cast<int>(sizeof(ifIdx)));
    (void)sock_setsockopt(so, SOL_SOCKET, SO_SNDTIMEO, &tv, static_cast<int>(sizeof(tv)));

    uint8_t gwIp[4];
    gwIp[0] = en1Ip[0];
    gwIp[1] = en1Ip[1];
    gwIp[2] = en1Ip[2];
    gwIp[3] = 1u;

    struct sockaddr_in dst;
    wcnZero(&dst, sizeof(dst));
    dst.sin_len = sizeof(dst);
    dst.sin_family = AF_INET;
    dst.sin_port = htons(TB376FC_WIFI_TXSTRESS_UDP_PORT);
    wcnCopy(&dst.sin_addr, gwIp, 4u);

    uint8_t pkt[64];
    wcnZero(pkt, sizeof(pkt));
    pkt[0] = 'T'; pkt[1] = 'B'; pkt[2] = '3'; pkt[3] = '7';
    pkt[4] = '6'; pkt[5] = 'F'; pkt[6] = 'T'; pkt[7] = 'X';

    uint32_t sentN = 0u;
    uint32_t errN = 0u;
    int lastErr = 0;
    uint32_t bpRetriesTotal = 0u;
    uint32_t hardErrStreak = 0u;
    uint64_t lastTxSeen = tx0;
    uint64_t lastTxProgMs = t0Ms;

    for (uint32_t i = 0u; i < targetN; ++i) {
        wrLe32(pkt + 8u, i);
        wrLe32(pkt + 12u, targetN);
        bool pktOk = false;
        for (uint32_t tries = 0u; tries < 40u; ++tries) {
            struct iovec iov;
            iov.iov_base = pkt;
            iov.iov_len = sizeof(pkt);
            struct msghdr msg;
            wcnZero(&msg, sizeof(msg));
            msg.msg_name = &dst;
            msg.msg_namelen = sizeof(dst);
            msg.msg_iov = &iov;
            msg.msg_iovlen = 1;
            size_t sentBytes = 0u;
            const errno_t sErr = sock_send(so, &msg, 0, &sentBytes);
            if (sErr == 0 && sentBytes == sizeof(pkt)) {
                pktOk = true;
                hardErrStreak = 0u;
                break;
            }
            lastErr = static_cast<int>(sErr);
            if (sErr == ENOBUFS || sErr == EAGAIN) {
                ++bpRetriesTotal;
                if (bpRetriesTotal > 300u) {
                    break;
                }
                IOSleep(10);
                continue;
            }
            ++hardErrStreak;
            break;
        }
        if (pktOk) {
            ++sentN;
        } else {
            ++errN;
            if (bpRetriesTotal > 300u || hardErrStreak >= 32u) {
                break;
            }
        }
        if (((i + 1u) % TB376FC_WIFI_TXSTRESS_BURST_PKTS) == 0u) {
            IOSleep(TB376FC_WIFI_TXSTRESS_PACE_MS);
            if (gProbeArgs.tx_counter) {
                const uint64_t curTx = __atomic_load_n(gProbeArgs.tx_counter, __ATOMIC_RELAXED);
                const uint64_t nowMs = probeNowMs();
                if (curTx != lastTxSeen) {
                    lastTxSeen = curTx;
                    lastTxProgMs = nowMs;
                } else if (sentN >= 256u && nowMs >= lastTxProgMs + 3000ull) {
                    lastErr = ETIMEDOUT;
                    break;
                }
            }
        }
    }

    sock_close(so);
    const uint64_t tx1 =
        gProbeArgs.tx_counter ? __atomic_load_n(gProbeArgs.tx_counter, __ATOMIC_RELAXED) : 0ull;
    const uint64_t rx1 =
        gProbeArgs.rx_counter ? __atomic_load_n(gProbeArgs.rx_counter, __ATOMIC_RELAXED) : 0ull;
    const uint64_t dtMs = probeNowMs() - t0Ms;
    IOLog("[tb376fc-wifi-txstress] en1 up=%llu gw=%u.%u.%u.1 n=%u sent=%u err=%u e=%d tx=%llu->%llu rx=%llu->%llu ms=%llu\n",
          static_cast<unsigned long long>(t0Ms),
          en1Ip[0], en1Ip[1], en1Ip[2], targetN, sentN, errN, lastErr,
          static_cast<unsigned long long>(tx0), static_cast<unsigned long long>(tx1),
          static_cast<unsigned long long>(rx0), static_cast<unsigned long long>(rx1),
          static_cast<unsigned long long>(dtMs));
}

static void en1ProbeThread(void * /*param*/, int /*wait_res*/) {
    IOSleep(800); /* settle so configd/IPConfiguration finishes installing en1 scoped route */
    const uint32_t ifIdx = ifnet_index(gProbeArgs.ifp);
    const uint8_t *ip = gProbeArgs.en1_ip;

    /* Try router gateway x.y.z.1 first (local DNS), then AliDNS, Cloudflare, Google */
    uint8_t dnsServers[4][4] = {
        { ip[0], ip[1], ip[2], 1u },
        { 223u, 5u, 5u, 5u },
        { 1u, 1u, 1u, 1u },
        { 8u, 8u, 8u, 8u }
    };
    uint8_t resolvedIp[4] = { 0u, 0u, 0u, 0u };
    bool dnsOk = false;
    int gwSendErr = 0;
    int gwRecvErr = 0;
    for (uint32_t i = 0u; i < 4u && !dnsOk; ++i) {
        int sErr = 0, rErr = 0;
        dnsOk = probeDnsOnce(ifIdx, dnsServers[i], resolvedIp, &sErr, &rErr);
        if (i == 0u) {
            gwSendErr = sErr;
            gwRecvErr = rErr;
        }
    }

    uint16_t httpStatus = 0u;
    bool tlsPortOk = false;
    if (dnsOk) {
        httpStatus = probeHttpGet(ifIdx, resolvedIp);
        if (tb376fc_wifi_probe_should_try_tcp443(httpStatus)) {
            tlsPortOk = probeTcpPort443(ifIdx, resolvedIp);
        }
    }
    const uint64_t txN = gProbeArgs.tx_counter ? __atomic_load_n(gProbeArgs.tx_counter, __ATOMIC_RELAXED) : 0ull;
    const uint64_t rxN = gProbeArgs.rx_counter ? __atomic_load_n(gProbeArgs.rx_counter, __ATOMIC_RELAXED) : 0ull;

    IOLog("[tb376fc-wifi-probe] en1 ip=%u.%u.%u.%u dns=%s dns_ok=%u resolved=%u.%u.%u.%u http=%u https_ok=%u tx=%llu rx=%llu se=%d re=%d\n",
          ip[0], ip[1], ip[2], ip[3],
          dnsOk ? "ok" : "fail", dnsOk ? 1u : 0u,
          resolvedIp[0], resolvedIp[1], resolvedIp[2], resolvedIp[3],
          httpStatus, (httpStatus == 200u || tlsPortOk) ? 1u : 0u,
          static_cast<unsigned long long>(txN), static_cast<unsigned long long>(rxN),
          dnsOk ? 0 : gwSendErr, dnsOk ? 0 : gwRecvErr);

    if (dnsOk && (httpStatus == 200u || tlsPortOk)) {
        __atomic_fetch_or(&gProbeDone, 1u, __ATOMIC_RELEASE);
    }

    uint32_t rawStress = 0u;
    const int hasStress =
        PE_parse_boot_argn("tb376fc-wifi-txstress", &rawStress, sizeof(rawStress)) ? 1 : 0;
    const uint32_t stressN = tb376fc_wifi_txstress_resolve_count(hasStress, rawStress);
    if (stressN > 0u) {
        runEn1TxStress(ifIdx, ip, stressN);
    }

    __atomic_store_n(&gProbeRunning, 0u, __ATOMIC_RELEASE);
}

}  // namespace

extern "C" bool tb376fc_wifi_get_en1_ipv4(void *ifp_opaque, uint8_t out_ip[4]) {
    if (!ifp_opaque || !out_ip) return false;
    ifnet_t ifp = static_cast<ifnet_t>(ifp_opaque);
    ifaddr_t *addrs = nullptr;
    if (ifnet_get_address_list_family(ifp, &addrs, AF_INET) != 0 || !addrs) {
        return false;
    }
    bool found = false;
    for (size_t i = 0u; addrs[i] != nullptr; ++i) {
        struct sockaddr_in sin;
        wcnZero(&sin, sizeof(sin));
        if (ifaddr_address(addrs[i], reinterpret_cast<struct sockaddr *>(&sin), sizeof(sin)) == 0 &&
            sin.sin_family == AF_INET) {
            uint8_t cand[4];
            wcnCopy(cand, &sin.sin_addr, 4u);
            if (tb376fc_wifi_is_valid_dhcp_ipv4(cand)) {
                wcnCopy(out_ip, cand, 4u);
                found = true;
                break;
            }
        }
    }
    ifnet_free_address_list(addrs);
    return found;
}

extern "C" void tb376fc_wifi_launch_en1_probe(
    void *ifp_opaque,
    const uint8_t en1_ip[4],
    const volatile uint64_t *tx_counter,
    const volatile uint64_t *rx_counter) {
    if (!ifp_opaque || !en1_ip) return;
    if ((__atomic_load_n(&gProbeDone, __ATOMIC_ACQUIRE) & 1u) != 0u) return;
    if (__atomic_exchange_n(&gProbeRunning, 1u, __ATOMIC_ACQ_REL) != 0u) return;

    gProbeArgs.ifp = static_cast<ifnet_t>(ifp_opaque);
    wcnCopy(gProbeArgs.en1_ip, en1_ip, 4u);
    gProbeArgs.tx_counter = tx_counter;
    gProbeArgs.rx_counter = rx_counter;

    thread_t thr = nullptr;
    if (kernel_thread_start(en1ProbeThread, nullptr, &thr) != KERN_SUCCESS) {
        __atomic_store_n(&gProbeRunning, 0u, __ATOMIC_RELEASE);
        return;
    }
    if (thr) thread_deallocate(thr);
}

extern "C" void tb376fc_wifi_reset_probe_state(void) {
    __atomic_fetch_and(&gProbeDone, ~1u, __ATOMIC_ACQ_REL);
}

#endif /* !TB376FC_WIFI_HOST_TEST */
