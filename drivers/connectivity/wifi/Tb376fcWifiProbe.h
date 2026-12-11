/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Strict en1-Bound (IP_BOUND_IF) DHCP/DNS/HTTP Internet Probe
 *
 * Strictly general-regs-only, 0 FP/SIMD, 0 libc/WC builtins.
 * Never modifies routing tables or touches en0 USB-NCM (10.77.0.2/24).
 */
#ifndef TB376FC_WIFI_PROBE_H
#define TB376FC_WIFI_PROBE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Pure host-testable DNS & HTTP micro-codecs */
size_t tb376fc_wifi_build_dns_query(
    uint16_t txid, const char *hostname, uint8_t *out_buf, size_t out_cap);

bool tb376fc_wifi_parse_dns_a_resp(
    const uint8_t *resp, size_t resp_len, uint16_t exp_txid, uint8_t out_ipv4[4]);

uint16_t tb376fc_wifi_parse_http_status(const uint8_t *resp, size_t resp_len);

bool tb376fc_wifi_is_valid_dhcp_ipv4(const uint8_t ip[4]);

#if !defined(TB376FC_WIFI_HOST_TEST) || !TB376FC_WIFI_HOST_TEST
/* Query valid DHCP IPv4 on en1 (returns true if non-zero, non-127/8, non-169.254/16) */
bool tb376fc_wifi_get_en1_ipv4(void *ifp_opaque, uint8_t out_ip[4]);

/* Launch one-shot IP_BOUND_IF(en1) DNS + HTTP/HTTPS probe thread (non-blocking) */
void tb376fc_wifi_launch_en1_probe(
    void *ifp_opaque,
    const uint8_t en1_ip[4],
    const volatile uint64_t *tx_counter,
    const volatile uint64_t *rx_counter);

void tb376fc_wifi_reset_probe_state(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_WIFI_PROBE_H */
