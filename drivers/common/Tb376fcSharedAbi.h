/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (TB376FC / SM8735P)
 * Shared Cross-Driver C ABI Registry
 *
 * Canonical `extern "C"` entrypoint, telemetry, and weak-hook declarations
 * shared across independent TB376FC driver libraries so every driver compiles
 * standalone and links cleanly with zero symbol mismatches.
 */
#ifndef TB376FC_SHARED_ABI_H
#define TB376FC_SHARED_ABI_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#include "Tb376fcUfsFwApi.h"

#ifdef __cplusplus
extern "C" {
#endif

/* --------------------------------------------------------------------------
 * 1. UFS 4.0 Storage, Firmware Container & Persist Worker Hooks
 *    Defined in drivers/storage/Tb376fcUfsStorage.cpp
 * -------------------------------------------------------------------------- */
extern volatile uint32_t tb376fc_ufs_ro_windows_published;
extern volatile int      tb376fc_ufs_ro_status;
extern volatile uint64_t tb376fc_ufs_ro_verified_blocks;
extern volatile uint32_t tb376fc_ufs_ro_integrity_failures;
extern volatile uint32_t tb376fc_ufs_data_online;
extern volatile int      tb376fc_ufs_data_status;
extern volatile int32_t  tb376fc_ufs_data_decision;
extern volatile uint64_t tb376fc_ufs_data_reads;
extern volatile uint64_t tb376fc_ufs_data_writes;
extern volatile uint64_t tb376fc_ufs_data_syncs;
extern volatile uint64_t tb376fc_ufs_data_firewall_rejects;
extern volatile uint64_t tb376fc_ufs_data_dirty_epoch;
extern volatile uint32_t tb376fc_ufs_fw_online;
extern volatile int      tb376fc_ufs_fw_status;
extern volatile uint64_t tb376fc_ufs_fw_reads;
extern volatile uint32_t tb376fc_ufs_ahit_configured;
extern volatile uint32_t tb376fc_ufs_ahit_val;

int      tb376fc_ufs_data_force_sync(void);
uint64_t tb376fc_ufs_consume_dirty_epoch(void);
bool     tb376fc_ufs_data_boot_arg_enabled(void);
void     tb376fc_ufs_persist_worker_start(void);

/* --------------------------------------------------------------------------
 * 2. Speaker Audio & Shared ADSP GLINK / GPR / LPASS SMMU Multiplexer
 *    Defined in drivers/audio/Tb376fcAudio.cpp
 * -------------------------------------------------------------------------- */
extern volatile uint32_t tb376fc_audio_t4_rpmh_active;
extern volatile uint32_t tb376fc_audio_t4_rpmh_refcount;
extern volatile uint32_t tb376fc_audio_t4_rpmh_drops;
extern volatile uint32_t tb376fc_audio_t4_rpmh_revotes;

int      tb376fc_audio_probe(void);
int      tb376fc_audio_start(void);
int      tb376fc_audio_stop(void);
bool     tb376fc_audio_is_active(void);
bool     tb376fc_audio_ensure_ioaudio2_registered(void);
void     tb376fc_audio_notify_wake(void);
uint32_t tb376fc_audio_tap_pull(uint8_t *out_buf, uint32_t out_cap);

/* Shared ADSP GLINK bridge (used by SmartBattery "PMIC_RTR_ADSP_APPS") */
bool tb376fc_audio_glink_is_ready(void);
int  tb376fc_audio_glink_open_channel(const char *channel_name, uint16_t *out_lcid);
int  tb376fc_audio_glink_send(uint16_t lcid, const void *payload, uint32_t payload_len);
int  tb376fc_audio_glink_recv(uint16_t lcid, void *out_buf, uint32_t out_cap, uint32_t *out_len);

/* Multi-owner GLINK/GPR & LPASS SMMU DMA mux (used by Mic TX and DP Audio) */
bool tb376fc_audio_mux_is_ready(void);
int  tb376fc_audio_mux_glink_open(const char *channel_name, uint32_t owner_tag, uint16_t *out_lcid);
int  tb376fc_audio_mux_glink_send(uint16_t lcid, const void *payload, uint32_t payload_len);
int  tb376fc_audio_mux_glink_recv(uint16_t lcid, uint32_t owner_filter,
                                  void *out_buf, uint32_t out_cap, uint32_t *out_len);
int  tb376fc_audio_gpr_tx_send(const void *gpr_pkt, uint32_t pkt_len);
int  tb376fc_audio_gpr_tx_recv(void *out_buf, uint32_t out_cap, uint32_t *out_len);
int  tb376fc_audio_gpr_dp_recv(void *out_buf, uint32_t out_cap, uint32_t *out_len);
int  tb376fc_audio_rpmh_stream_hold(bool hold);
int  tb376fc_audio_lpass_smmu_map_dma(uint64_t pa, uint32_t bytes, uint32_t *out_iova);
int  tb376fc_audio_lpass_smmu_unmap_dma(uint32_t iova, uint32_t bytes);

/* --------------------------------------------------------------------------
 * 3. Microphone TX Capture Driver
 *    Defined in drivers/audio/Tb376fcMicTx.cpp
 * -------------------------------------------------------------------------- */
extern volatile int32_t  tb376fc_mic_status;
extern volatile uint64_t tb376fc_mic_frames_rx;
extern volatile uint64_t tb376fc_mic_nonzero_frames;
extern volatile uint32_t tb376fc_mic_peak_abs;
extern volatile uint32_t tb376fc_mic_swr_enumerated;
extern volatile uint32_t tb376fc_mic_dma_errors;
extern volatile uint32_t tb376fc_mic_speaker_writes_must_be_zero;

int  tb376fc_mic_probe(void);
int  tb376fc_mic_start(void);
int  tb376fc_mic_stop(void);
bool tb376fc_mic_is_active(void);
bool tb376fc_mic_ensure_ioaudio2_registered(void);

/* --------------------------------------------------------------------------
 * 4. Smart Battery, Charging Telemetry & Standby Telemetry Ring
 *    Defined in drivers/power/Tb376fcSmartBattery.cpp
 * -------------------------------------------------------------------------- */
extern volatile int      tb376fc_pwr_probe_status;
extern volatile uint32_t tb376fc_pwr_last_source;
extern volatile uint32_t tb376fc_pwr_last_soc_pct;
extern volatile uint32_t tb376fc_pwr_last_vbat_mv;
extern volatile int32_t  tb376fc_pwr_last_curr_ma;
extern volatile int32_t  tb376fc_pwr_last_temp_centi_c;
extern volatile uint32_t tb376fc_pwr_last_usb_online;
extern volatile uint32_t tb376fc_pwr_update_count;
extern volatile uint32_t tb376fc_pwr_adapter_watts;
extern volatile uint32_t tb376fc_pwr_standby_active;

void     tb376fc_pwr_probe(void);
void     tb376fc_pwr_start(void);
uint32_t tb376fc_pwr_ring_pull(uint8_t *out_buf, uint32_t out_cap);
void     tb376fc_pwr_ring_set_active(uint32_t active);
void     tb376fc_pwr_ring_note_wake(uint32_t wake_reason);
void     tb376fc_pwr_ring_reset(void);

/* --------------------------------------------------------------------------
 * 5. RTC, Backlight & S2Idle Power Coordinator
 *    Defined in drivers/power/Tb376fcBacklight.cpp
 * -------------------------------------------------------------------------- */
int  tb376fc_rtc_ensure_registered(void);
int  tb376fc_rtc_bl_probe(void);
int  tb376fc_rtc_bl_start(void);
void tb376fc_rtc_bl_stop(void);
int  tb376fc_rtc_kernel_get_utc(uint64_t *out_sec, uint32_t *out_nsec);
int  tb376fc_rtc_kernel_set_utc_soft(uint64_t new_utc_sec);
int  tb376fc_bl_kernel_set_dbv(uint16_t dbv, int blanked);
int  tb376fc_s2idle_kernel_notify_hall(int hall_closed);
int  tb376fc_s2idle_kernel_notify_activity(void);

/* --------------------------------------------------------------------------
 * 6. Qualcomm Iris 3.3 Hardware Video Decoder (VPU)
 *    Defined in drivers/power/Tb376fcVpu.cpp
 * -------------------------------------------------------------------------- */
extern volatile uint32_t tb376fc_iris_vpu_fw_booted;
extern volatile uint32_t tb376fc_vpu_idle_collapses;
extern volatile uint32_t tb376fc_vpu_rewakes;

int  tb376fc_iris_vpu_ensure_registered(void);
int  tb376fc_iris_vpu_probe(void);
int  tb376fc_iris_vpu_start(void);
int  tb376fc_iris_vpu_stop(void);
void tb376fc_vpu_notify_s2idle(uint32_t s2idle_state);

/* --------------------------------------------------------------------------
 * 7. Connectivity Drivers (Wi-Fi, Bluetooth, USB/OTG/NCM, microSD)
 *    Defined in drivers/connectivity/{wifi,bt,usb,sdcard}/
 * -------------------------------------------------------------------------- */
extern volatile uint32_t tb376fc_usb_mode;
extern volatile uint32_t tb376fc_usb_connected;
extern volatile uint32_t tb376fc_usb_configured;
extern volatile uint32_t tb376fc_usb_otg_host_active;

int      tb376fc_wifi_start(void);
uint32_t tb376fc_wifi_get_ps_active(void);
int      tb376fc_orne_bt_start(void);
void     tb376fc_bt_notify_wake(void);
int      tb376fc_dwc3_usb_start(void);
int      tb376fc_dwc3_usb_poll(void);
uint32_t tb376fc_usb_is_suspended(void);
int      tb376fc_usb_otg_start(void);
void     tb376fc_usb_otg_notify_wake(void);
uint32_t tb376fc_otg_ring_pull(uint8_t *out_buf, uint32_t out_cap);
int      tb376fc_sdcard_start(void);
void     tb376fc_ufs_persist_wake(void);

/* --------------------------------------------------------------------------
 * 8. Display (DPU / ProMotion / Backlight) & DisplayPort Alt-Mode / DP Audio
 *    Defined in drivers/display/{dpu,dp}/
 * -------------------------------------------------------------------------- */
extern volatile uint32_t tb376fc_display_panel_powered;
extern volatile uint32_t tb376fc_display_dcs_asleep;
extern volatile uint32_t tb376fc_display_dsi_ulps;
extern volatile uint32_t tb376fc_dfps_active_hz;
extern volatile uint32_t tb376fc_dfps_uflow0;
extern volatile uint32_t tb376fc_dfps_uflow1;
extern volatile uint32_t tb376fc_s2idle_current_state;
extern volatile uint32_t tb376fc_bl_ready;
extern volatile uint32_t tb376fc_bl_level;
extern volatile uint32_t tb376fc_bl_svc_registered;

uint32_t tb376fc_display_wake_in_progress(void);
int      tb376fc_display_set_brightness(uint32_t level);
int      tb376fc_bl_set_panel_power(uint32_t active);
void     tb376fc_bl_on_display_client_open(void);
uint32_t tb376fc_dpu_llcc_is_active(void);
int      tb376fc_dp_altmode_start(void);
void     tb376fc_dp_altmode_stop(void);
void     tb376fc_dp_audio_note_speaker_uc(uint32_t type, int rc, int pid, const char *proc_name);

/* --------------------------------------------------------------------------
 * 9. Camera CAMSS Kernel Driver
 *    Defined in drivers/camera/kernel/Tb376fcCameraXnu.cpp
 * -------------------------------------------------------------------------- */
extern volatile int      tb376fc_cam_status;
extern volatile uint32_t tb376fc_cam_mode;
extern volatile uint32_t tb376fc_cam_rear_id;
extern volatile uint32_t tb376fc_cam_front_id;
extern volatile uint32_t tb376fc_cam_audit_off;

int  tb376fc_camera_start(void);
void tb376fc_camera_will_sleep(void);

/* --------------------------------------------------------------------------
 * 10. Adreno 825 GPU Kernel Mode Driver & Thermal Governor
 *     Defined in drivers/gpu/kmd/Tb376fcAdreno825*.cpp
 * -------------------------------------------------------------------------- */
extern volatile uint32_t tb376fc_epss_row0_active;

int      tb376fc_gpu_provider_start(void);
uint32_t tb376fc_gpu_get_pwr_telemetry(uint8_t *out_opp);
bool     native_adreno_fences(uint32_t *submitted, uint32_t *retired);
bool     native_adreno_fences_detail(uint32_t *submitted, uint32_t *retired, uint32_t *last_ts);
void     tb376fc_a825_mark_dpu_scanout_pa(uint64_t pa0);
void     tb376fc_a825_set_dpu_latch_pending(bool pending, uint64_t shown_pa0);
void     tb376fc_a825_wake_autoloop(void);
void     tb376fc_a825_notify_wake(void);

/* --------------------------------------------------------------------------
 * 11. Sensors (QSH IMU, Hall/ALS/Orientation) & Input (Touch, Stylus, Keys)
 *     Defined in drivers/sensors/ and drivers/input/
 * -------------------------------------------------------------------------- */
extern volatile uint32_t tb376fc_imu_last_orient;
extern volatile uint32_t tb376fc_als_live_samples;
extern volatile uint32_t tb376fc_keys_pressed_mask;
extern volatile uint32_t tb376fc_keys_hid_reports_sent;
extern volatile uint32_t native_touch_seq;

int      tb376fc_imu_start(void);
void     tb376fc_imu_notify_wake(void);
int      tb376fc_imu_inject_orientation(uint8_t orient);
void     tb376fc_imu_clear_injection(void);
void     tb376fc_hid2_notify_wake(void);
uint32_t tb376fc_hid2_smart_cover_open_holdoff_active(void);
int      tb376fc_spmi_keys_inject_power(uint32_t hold_ms);

/* --------------------------------------------------------------------------
 * 12. Cross-Subsystem Weak/Optional Integration Hooks
 *     Implemented by companion drivers (haptics) when linked into a unified
 *     kernel image.
 * -------------------------------------------------------------------------- */
int  tb376fc_vib_probe_run(void);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* TB376FC_SHARED_ABI_H */
