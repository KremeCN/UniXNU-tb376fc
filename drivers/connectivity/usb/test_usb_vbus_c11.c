/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Strict ISO C11 (-pedantic) verification of Tb376fcDwc3VbusTrack.h */
#include "Tb376fcDwc3VbusTrack.h"

#include <stdio.h>
#include <stdlib.h>

#define CHECK_C11(cond, msg)                                                      \
    do {                                                                          \
        if (!(cond)) {                                                            \
            fprintf(stderr, "[test_usb_vbus_c11] FAIL (%s:%d): %s\n",              \
                    __FILE__, __LINE__, (msg));                                   \
            return 1;                                                             \
        }                                                                         \
    } while (0)

int main(void) {
    Tb376fcUsbVbusFsm fsm;
    Tb376fcUsbVbusSample s;
    uint32_t quiet_ms = 0U;

    /* Boot-arg gate checks */
    CHECK_C11(tb376fc_usb_vbus_parse_enable_from_bootargs("tb376fc-usb=1") == 0U,
              "Default must be OFF");
    CHECK_C11(tb376fc_usb_vbus_parse_enable_from_bootargs("tb376fc-a1-tier=1") == 0U,
              "tier=1 must be OFF");
    CHECK_C11(tb376fc_usb_vbus_parse_enable_from_bootargs("tb376fc-a1-tier=2") == 1U,
              "tier=2 must be ON");
    CHECK_C11(tb376fc_usb_vbus_parse_enable_from_bootargs("tb376fc-a1-tier=2 tb376fc-usb-vbus-track=0") == 0U,
              "explicit =0 must override tier=2");
    CHECK_C11(tb376fc_usb_vbus_parse_enable_from_bootargs("tb376fc-a1-tier=0 tb376fc-usb-vbus-track=1") == 1U,
              "explicit =1 must override tier=0");

    /* Register bitmask & forbidden PA firewall checks */
    CHECK_C11(tb376fc_usb_vbus_is_forbidden_write_pa(TB376FC_USB_VBUS_GCC_USB30_PRIM_BCR_PA) == 1,
              "GCC_USB30_PRIM_BCR must be forbidden");
    CHECK_C11(tb376fc_usb_vbus_is_forbidden_write_pa(TB376FC_USB_VBUS_GCC_QUSB2PHY_BCR_PA) == 1,
              "GCC_QUSB2PHY_PRIM_BCR must be forbidden");
    CHECK_C11(tb376fc_usb_vbus_is_forbidden_write_pa(UINT64_C(0x17a20000)) == 1,
              "RPMh APPS_RSC_DRV2 (shared ldob2/ldob4) must be forbidden");
    CHECK_C11(tb376fc_usb_qscratch_hs_suspend_val(UINT32_C(0x10101234)) == UINT32_C(0x10001234),
              "HS suspend clears bit 20 and preserves bit 28 + other bits");
    CHECK_C11(tb376fc_usb_qscratch_hs_resume_val(UINT32_C(0x00001234)) == UINT32_C(0x10101234),
              "HS resume sets bits 28 and 20");
    CHECK_C11(tb376fc_usb_qscratch_ss_suspend_val(UINT32_C(0x01005678)) == UINT32_C(0x00005678),
              "SS suspend clears bit 24");
    CHECK_C11(tb376fc_usb_qscratch_ss_resume_val(UINT32_C(0x00005678)) == UINT32_C(0x01005678),
              "SS resume sets bit 24");
    CHECK_C11(tb376fc_usb_gusb2_suspend_val(UINT32_C(0x80000001)) == UINT32_C(0x00000041),
              "GUSB2 suspend sets SUSPHY and clears PHYSOFTRST");
    CHECK_C11(tb376fc_usb_gusb3_suspend_val(UINT32_C(0x80000001)) == UINT32_C(0x00020001),
              "GUSB3 suspend sets SUSPHY and clears PHYSOFTRST");

    /* Basic 2-sample FSM & 1000 ms poll check */
    tb376fc_usb_vbus_fsm_init(&fsm, 1U);
    s.telemetry_valid = 1U;
    s.sample_seq = 1U;
    s.usb_online = 0U;
    s.has_vbus_mv = 1U;
    s.usb_vbus_mv = 50U;
    s.otg_host_active = 0U;
    CHECK_C11(tb376fc_usb_vbus_fsm_step(&fsm, &s) == TB376FC_USB_VBUS_ACT_NONE,
              "Sample 1 must debounce (no suspend yet)");
    s.sample_seq = 2U;
    CHECK_C11(tb376fc_usb_vbus_fsm_step(&fsm, &s) == TB376FC_USB_VBUS_ACT_SUSPEND,
              "Sample 2 must request suspend");
    tb376fc_usb_vbus_fsm_commit_suspend(&fsm, 1U);
    CHECK_C11(tb376fc_usb_vbus_compute_poll_sleep_ms(1U, 1U, 1U, 0U, 0U, &quiet_ms, 1U) == 1000U,
              "Suspended poll must be 1000 ms");

    s.sample_seq = 3U;
    s.usb_online = 1U;
    s.usb_vbus_mv = 5000U;
    CHECK_C11(tb376fc_usb_vbus_fsm_step(&fsm, &s) == TB376FC_USB_VBUS_ACT_RESUME,
              "VBUS return must request immediate resume");
    tb376fc_usb_vbus_fsm_commit_resume(&fsm, 1U);
    CHECK_C11(fsm.state == TB376FC_USB_VBUS_STATE_ACTIVE, "FSM back to ACTIVE");

    /* HYG-01 monotonic wall-clock conversion checks (24 MHz & ns scaling) */
    CHECK_C11(tb376fc_usb_ns_to_sec(UINT64_C(160000000000)) == UINT64_C(160),
              "160s in ns must convert to 160s");
    CHECK_C11(tb376fc_usb_ns_to_ms(UINT64_C(5000000000)) == UINT64_C(5000),
              "5s in ns must convert to 5000ms");
    CHECK_C11(tb376fc_usb_ticks_to_sec_hz(UINT64_C(3840000000), UINT64_C(0), UINT64_C(24000000)) == UINT64_C(160),
              "3.84e9 ticks @ 24 MHz must be 160s (NOT 200s!)");
    CHECK_C11(tb376fc_usb_ticks_to_sec_hz(UINT64_C(100), UINT64_C(200), UINT64_C(24000000)) == UINT64_C(0),
              "Backwards tick delta must saturate safely to 0");

    /* USB-SLEEP-01: S2Idle tethered 500 ms backoff & NCM gate checks */
    CHECK_C11(TB376FC_USB_S2IDLE_POLL_MS == UINT32_C(500), "S2Idle tethered poll constant must be 500 ms");
    CHECK_C11(tb376fc_usb_s2idle_is_asleep(TB376FC_USB_S2IDLE_STATE_ACTIVE) == 0U, "ACTIVE not asleep");
    CHECK_C11(tb376fc_usb_s2idle_is_asleep(TB376FC_USB_S2IDLE_STATE_DIMMED) == 0U, "DIMMED not asleep");
    CHECK_C11(tb376fc_usb_s2idle_is_asleep(TB376FC_USB_S2IDLE_STATE_BLANKED) == 1U, "BLANKED (2) is asleep");
    CHECK_C11(tb376fc_usb_s2idle_is_asleep(TB376FC_USB_S2IDLE_STATE_QUIESCED) == 1U, "QUIESCED (3) is asleep");
    CHECK_C11(tb376fc_usb_s2idle_is_asleep(TB376FC_USB_S2IDLE_STATE_WAKING) == 0U, "WAKING (4) not asleep");

    CHECK_C11(tb376fc_usb_s2idle_should_gate_ncm(0U, 0U, TB376FC_USB_S2IDLE_STATE_QUIESCED) == 0U,
              "vbus_track=0 rollback never gates NCM");
    CHECK_C11(tb376fc_usb_s2idle_should_gate_ncm(1U, 1U, TB376FC_USB_S2IDLE_STATE_QUIESCED) == 0U,
              "vbus_suspended=1 already halted");
    CHECK_C11(tb376fc_usb_s2idle_should_gate_ncm(1U, 0U, TB376FC_USB_S2IDLE_STATE_BLANKED) == 1U,
              "Tethered BLANKED gates NCM");
    CHECK_C11(tb376fc_usb_s2idle_should_gate_ncm(1U, 0U, TB376FC_USB_S2IDLE_STATE_QUIESCED) == 1U,
              "Tethered QUIESCED gates NCM");
    CHECK_C11(tb376fc_usb_s2idle_should_gate_ncm(1U, 0U, TB376FC_USB_S2IDLE_STATE_WAKING) == 0U,
              "WAKING immediately un-gates NCM");

    quiet_ms = 50U;
    CHECK_C11(tb376fc_usb_vbus_compute_poll_sleep_ms_s2idle(
                  1U, 1U, 1U, 0U, TB376FC_USB_S2IDLE_STATE_QUIESCED, 1U, 1U, &quiet_ms, 500U) == 1000U,
              "Unplugged VBUS-suspended 1000 ms beats S2Idle 500 ms");
    quiet_ms = 50U;
    CHECK_C11(tb376fc_usb_vbus_compute_poll_sleep_ms_s2idle(
                  0U, 0U, 1U, 1U, TB376FC_USB_S2IDLE_STATE_QUIESCED, 0U, 0U, &quiet_ms, 5U) == 5U,
              "vbus_track=0 rollback keeps exact legacy 5 ms during S2Idle");
    quiet_ms = 50U;
    CHECK_C11(tb376fc_usb_vbus_compute_poll_sleep_ms_s2idle(
                  1U, 0U, 1U, 1U, TB376FC_USB_S2IDLE_STATE_QUIESCED, 1U, 0U, &quiet_ms, 5U) == 500U,
              "Tethered S2Idle backs off to 500 ms even when outbound/NCM active=1");
    CHECK_C11(tb376fc_usb_vbus_compute_poll_sleep_ms_s2idle(
                  1U, 0U, 1U, 1U, TB376FC_USB_S2IDLE_STATE_QUIESCED, 1U, 1U, &quiet_ms, 500U) == 1U && quiet_ms == 0U,
              "Host USB-DBG RX cmd while asleep triggers 1 ms burst turnaround");
    CHECK_C11(tb376fc_usb_s2idle_effective_hb_ms(0U, 1U, TB376FC_USB_S2IDLE_STATE_QUIESCED) == 0U,
              "C11: disabled USB-DBG heartbeat stays 0");
    CHECK_C11(tb376fc_usb_s2idle_effective_hb_ms(5000U, 1U, TB376FC_USB_S2IDLE_STATE_ACTIVE) == 5000U,
              "C11: awake USB-DBG heartbeat stays 5000 ms");
    CHECK_C11(tb376fc_usb_s2idle_effective_hb_ms(5000U, 1U, TB376FC_USB_S2IDLE_STATE_QUIESCED) == 60000U,
              "C11: S2Idle USB-DBG heartbeat stretches to 60000 ms");
    CHECK_C11(tb376fc_usb_s2idle_effective_hb_ms(5000U, 0U, TB376FC_USB_S2IDLE_STATE_QUIESCED) == 5000U,
              "C11: vbus_track=0 rollback preserves 5000 ms heartbeat");

    printf("[test_usb_vbus_c11] PASS: strict ISO C11 -pedantic verified (gate, masks, firewall, 2-sample FSM, wall-clock ns, USB-SLEEP-01)\n");
    return 0;
}
