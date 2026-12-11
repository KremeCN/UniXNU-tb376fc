/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Host C11 -pedantic + ASan+UBSan unit test for Hotfix:
 * Verifies strict 4-condition per-process isolation of /product/product-id
 * (tb376fc-bt-settings != 0, proc_selfname == "bluetoothd", IODeviceTree:/product,
 * key == "product-id" absent on real entry) so audiomxd / VirtualAudio / CoreAudio /
 * SpringBoard / Settings NEVER see the BCM_4378 product-id override.
 */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef struct FakeRegEntry {
    int in_dt_plane;
    const char *dt_name;
    int has_real_product_id;
    uint8_t real_product_id[20];
} FakeRegEntry;

static const uint8_t kExpectedBcm4378ProdId[20] = {
    0x4eu, 0x9bu, 0xbfu, 0x98u, 0xc3u, 0xd9u, 0xb4u, 0xe5u, 0x84u, 0x50u,
    0xebu, 0x4du, 0x7au, 0x2cu, 0xc2u, 0xa4u, 0x46u, 0x44u, 0x18u, 0xcfu
};

/* Mirrors tb376fcCopyBtProductIdIfApplicable + IOCopyPropertyCompatible policy in overlays/IOUserClient.cpp */
static const uint8_t *
sim_query_property(
    const FakeRegEntry *entry,
    const FakeRegEntry *dt_product_singleton,
    const char *key,
    uint32_t bt_settings_arg,
    const char *proc_name,
    size_t *out_len)
{
    *out_len = 0u;
    if (!entry || !key) {
        return NULL;
    }
    if (strcmp(key, "product-id") == 0 && entry->has_real_product_id) {
        *out_len = sizeof(entry->real_product_id);
        return entry->real_product_id;
    }
    if (key[0] != 'p' || strcmp(key, "product-id") != 0) {
        return NULL;
    }
    if (bt_settings_arg == 0u) {
        return NULL;
    }
    if (!proc_name || strcmp(proc_name, "bluetoothd") != 0) {
        return NULL;
    }
    if (!entry->in_dt_plane || !entry->dt_name || entry->dt_name[0] != 'p' ||
        strcmp(entry->dt_name, "product") != 0) {
        return NULL;
    }
    if (!dt_product_singleton || entry != dt_product_singleton) {
        return NULL;
    }
    *out_len = sizeof(kExpectedBcm4378ProdId);
    return kExpectedBcm4378ProdId;
}

int main(void)
{
    FakeRegEntry dt_product = { 1, "product", 0, {0} };
    FakeRegEntry dt_chosen = { 1, "chosen", 0, {0} };
    FakeRegEntry dt_nested_product = { 1, "product", 0, {0} }; /* e.g. /arm-io/product, NOT /product */
    FakeRegEntry svc_product = { 0, "product", 0, {0} };       /* IOService plane, NOT gIODTPlane */

    size_t len = 0u;
    const uint8_t *val = NULL;

    /* 1. Fail-closed when tb376fc-bt-settings=0: even bluetoothd gets NULL */
    val = sim_query_property(&dt_product, &dt_product, "product-id", 0u, "bluetoothd", &len);
    assert(val == NULL && len == 0u);

    /* 2. Strict process isolation when tb376fc-bt-settings=1 */
    static const char *const kBlockedProcs[] = {
        "audiomxd",
        "coreaudiod",
        "SpringBoard",
        "Preferences",
        "Settings",
        "backboardd",
        "MobileGestaltHelper",
        "BlueTool",
        "bluetoothd2",
        "bluetooth",
        "xbluetoothd",
        ""
    };
    for (size_t i = 0u; i < sizeof(kBlockedProcs) / sizeof(kBlockedProcs[0]); ++i) {
        val = sim_query_property(&dt_product, &dt_product, "product-id", 1u, kBlockedProcs[i], &len);
        assert(val == NULL && len == 0u);
    }

    /* 3. Exact bluetoothd + IODeviceTree:/product + "product-id" + tb376fc-bt-settings=1 -> 20B BCM_4378 */
    val = sim_query_property(&dt_product, &dt_product, "product-id", 1u, "bluetoothd", &len);
    assert(val != NULL && len == 20u);
    assert(memcmp(val, kExpectedBcm4378ProdId, 20u) == 0);
    /* Verify real /product entry was never mutated */
    assert(dt_product.has_real_product_id == 0);

    /* 4. Wrong key -> NULL even for bluetoothd on /product */
    assert(sim_query_property(&dt_product, &dt_product, "product-name", 1u, "bluetoothd", &len) == NULL);
    assert(sim_query_property(&dt_product, &dt_product, "model", 1u, "bluetoothd", &len) == NULL);
    assert(sim_query_property(&dt_product, &dt_product, "", 1u, "bluetoothd", &len) == NULL);

    /* 5. Wrong node (/chosen, nested /arm-io/product, non-DT plane) -> NULL even for bluetoothd */
    assert(sim_query_property(&dt_chosen, &dt_product, "product-id", 1u, "bluetoothd", &len) == NULL);
    assert(sim_query_property(&dt_nested_product, &dt_product, "product-id", 1u, "bluetoothd", &len) == NULL);
    assert(sim_query_property(&svc_product, &dt_product, "product-id", 1u, "bluetoothd", &len) == NULL);

    /* 6. Real property precedence: if a real product-id exists, never override it */
    FakeRegEntry dt_real = { 1, "product", 1, { 0x11u, 0x22u, 0x33u } };
    val = sim_query_property(&dt_real, &dt_real, "product-id", 1u, "bluetoothd", &len);
    assert(val == dt_real.real_product_id && len == 20u && val[0] == 0x11u);

    printf("PASS [test_bt_prodid_gate]: BT PRODUCT-ID ISOLATION UNIT TESTS PASSED\n");
    return 0;
}
