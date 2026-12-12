// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC) — Bluetooth HID Service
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

// Zero-overhead inlined lifecycle helpers (0 B __DATA, 0 indirect calls) shared by
// Tb376fcBtHidService.cpp (XNU IOKit) and test_bt_hid.cpp (ASan+UBSan concurrency test).
template <typename LockT, typename SvcT, typename LockFn, typename UnlockFn>
static inline SvcT *tb376fc_bt_hid_acquire_service_locked(
    LockT *lk, SvcT *const *slot, LockFn &&lockFn, UnlockFn &&unlockFn) {
    if (!lk || !slot) return nullptr;
    lockFn(lk);
    SvcT *svc = *slot;
    if (svc) svc->retain();
    unlockFn(lk);
    return svc;
}

template <typename LockT, typename LockFn, typename UnlockFn>
static inline void tb376fc_bt_hid_mark_stopped_locked(
    LockT *lk, bool *baseStarted, LockFn &&lockFn, UnlockFn &&unlockFn) {
    if (!baseStarted) return;
    if (lk) {
        lockFn(lk);
        __atomic_store_n(baseStarted, false, __ATOMIC_RELEASE);
        unlockFn(lk);
    } else {
        __atomic_store_n(baseStarted, false, __ATOMIC_RELEASE);
    }
}

template <typename LockT, typename LockFn, typename UnlockFn, typename EmitFn>
static inline int tb376fc_bt_hid_emit_locked(
    LockT *lk, const bool *baseStarted, LockFn &&lockFn, UnlockFn &&unlockFn, EmitFn &&emitFn) {
    if (!lk || !baseStarted) return -1;
    lockFn(lk);
    int rc = -1;
    if (*baseStarted) {
        rc = emitFn();
    }
    unlockFn(lk);
    return rc;
}
#endif

#endif // TB376FC_BT_HID_SERVICE_H
