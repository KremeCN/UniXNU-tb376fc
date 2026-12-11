// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC) — Track P1-BT
// 24A446 IOHIDDevice Keyboard/Consumer + Mouse/Pointer/Scroll Injector Interface.
#ifndef TB376FC_BT_HID_SERVICE_H
#define TB376FC_BT_HID_SERVICE_H

#include "Tb376fcBtEngine.h"

#ifdef __cplusplus
extern "C" {
#endif

enum {
    TB376FC_BTHID_ROLE_KEYBOARD = 1U,
    TB376FC_BTHID_ROLE_MOUSE    = 2U
};

int  tb376fc_bt_hid_ensure_registered(void);
int  tb376fc_bt_hid_start_services(void);
void tb376fc_bt_hid_stop_services(void);

void tb376fc_bt_hid_inject_kbd(const uint8_t report[TB376FC_BT_ENG_KBD_REPORT_BYTES]);
void tb376fc_bt_hid_inject_mouse(const uint8_t report[TB376FC_BT_ENG_MOUSE_REPORT_BYTES]);
void tb376fc_bt_hid_inject_consumer(const uint8_t report[TB376FC_BT_ENG_CONS_REPORT_BYTES]);
int  tb376fc_bt_hid_run_selftest(uint32_t mode);

#ifdef __cplusplus
}
#endif

#endif // TB376FC_BT_HID_SERVICE_H
