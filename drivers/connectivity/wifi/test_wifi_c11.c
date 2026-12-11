/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Pure C11 (-std=c11 -pedantic -Wall -Wextra -Werror) ABI & Functional Smoke Test
 * for Track P1-WiFi (Tb376fcWcn7750.h).
 */

#include <stdio.h>
#include <string.h>

#include "Tb376fcWcn7750.h"

#define C11_REQ(cond)                                                            \
    do {                                                                         \
        if (!(cond)) {                                                           \
            fprintf(stderr, "C11 FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);  \
            return 1;                                                            \
        }                                                                        \
    } while (0)

int main(void) {
    /* 1. Forbidden PA guard checks */
    C11_REQ(tb376fc_wifi_is_forbidden_pa(0x0f000000ULL, 4ULL));
    C11_REQ(tb376fc_wifi_is_forbidden_pa(0x0f0ffffcULL, 8ULL));
    C11_REQ(!tb376fc_wifi_is_forbidden_pa(0x0f100000ULL, 0x1000ULL));
    C11_REQ(tb376fc_wifi_is_forbidden_pa(0xfc800000ULL, 0x1000ULL));
    C11_REQ(tb376fc_wifi_is_forbidden_pa(0xa8000000ULL, 0x1000ULL));
    C11_REQ(tb376fc_wifi_is_forbidden_pa(0xdc000000ULL, 0x1000ULL));
    C11_REQ(tb376fc_wifi_is_forbidden_pa(0x9f4110000ULL, 0x1000ULL));
    C11_REQ(!tb376fc_wifi_is_forbidden_pa(TB376FC_WIFI_WPSS_CARVEOUT_PA, TB376FC_WIFI_WPSS_CARVEOUT_SIZE));
    C11_REQ(!tb376fc_wifi_is_forbidden_pa(TB376FC_WIFI_WLAN_MSA_PA, TB376FC_WIFI_WLAN_MSA_SIZE));
    C11_REQ(!tb376fc_wifi_is_forbidden_pa(TB376FC_WIFI_NON_SEC_BAR_PA, TB376FC_WIFI_NON_SEC_BAR_SIZE));

    /* 2. Fail-closed boot-arg resolution */
    C11_REQ(tb376fc_wifi_resolve_boot_mode(NULL) == TB376FC_WIFI_MODE_OFF);
    C11_REQ(tb376fc_wifi_resolve_boot_mode("serial=3 -v") == TB376FC_WIFI_MODE_OFF);
    C11_REQ(tb376fc_wifi_resolve_boot_mode("tb376fc-wifi=1") == TB376FC_WIFI_MODE_STAGE1);
    C11_REQ(tb376fc_wifi_resolve_boot_mode("tb376fc-wifi=2") == TB376FC_WIFI_MODE_STAGE2);
    C11_REQ(tb376fc_wifi_resolve_boot_mode("tb376fc-wifi-scan=1") == TB376FC_WIFI_MODE_STAGE2);
    C11_REQ(tb376fc_wifi_resolve_boot_mode("tb376fc-wifi-ssid=TestHotspot") == TB376FC_WIFI_MODE_STAGE3);
    C11_REQ(tb376fc_wifi_resolve_boot_mode("tb376fc-wifi-probe=1") == TB376FC_WIFI_MODE_PROBE);
    C11_REQ(tb376fc_wifi_resolve_boot_mode("tb376fc-wifi-probe=1 tb376fc-wifi=2") == TB376FC_WIFI_MODE_STAGE2);
    C11_REQ(tb376fc_wifi_resolve_boot_mode("tb376fc-wifi=3 tb376fc-wifi-ro-probe=1") == TB376FC_WIFI_MODE_PROBE);
    C11_REQ(tb376fc_wifi_resolve_boot_mode("tb376fc-wifi=2 tb376fc-wifi=0") == TB376FC_WIFI_MODE_OFF);

    /* 3. QRTR v1 pack/unpack round-trip */
    uint8_t qrtr[128];
    uint8_t qmi[64];
    size_t qmiLen = 0u;
    C11_REQ(tb376fc_wifi_wlfw_encode_ind_register(1u, qmi, sizeof(qmi), &qmiLen) == TB376FC_WIFI_OK);
    C11_REQ(qmiLen > 7u);
    size_t fLen = tb376fc_wifi_qrtr_pack_v1(1u, 0x4001u, 7u, 12u, 1u, qmi, qmiLen, qrtr, sizeof(qrtr));
    C11_REQ(fLen >= 36u && (fLen & 3u) == 0u);

    uint8_t ver = 0u;
    uint32_t ptype = 0u, snode = 0u, sport = 0u;
    const uint8_t *pay = NULL;
    size_t payLen = 0u;
    C11_REQ(tb376fc_wifi_qrtr_unpack(qrtr, fLen, &ver, &ptype, &snode, &sport, &pay, &payLen) == TB376FC_WIFI_OK);
    C11_REQ(ver == 1u && ptype == 1u && snode == 1u && sport == 0x4001u && payLen == qmiLen);
    C11_REQ(memcmp(pay, qmi, qmiLen) == 0);

    /* 4. Status snapshot & host-test disabled entrypoints */
    Tb376fcWifiStatusSnapshot snap;
    C11_REQ(tb376fc_wifi_get_status(&snap) == TB376FC_WIFI_OK);
    C11_REQ(snap.magic == 0x57373735u);
    C11_REQ(tb376fc_wifi_probe() == TB376FC_WIFI_ERR_DISABLED);
    C11_REQ(tb376fc_wifi_start() == TB376FC_WIFI_ERR_DISABLED);

    printf("PASS [test_wifi_c11]: pure C11 ABI & fail-closed guards verified\n");
    return 0;
}
