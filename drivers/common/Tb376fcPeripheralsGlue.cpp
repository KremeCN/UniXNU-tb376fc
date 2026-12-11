// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * TB376FC Peripherals & Deferred Subsystem Bootstrap Glue
 *
 * Dispatches boot-arg-gated peripheral drivers (NVRAM, RTC/Backlight/S2Idle,
 * SmartBattery, HID/Sensors) and launches a deferred worker thread for
 * firmware-backed subsystems (QCOM IPC/SMMU, ADSP Audio, WCN7750 Wi-Fi)
 * once UFS storage firmware windows are online.
 *
 * Also supplies weak fail-closed stubs for legacy early-bringup probes
 * referenced by IOKitBSDInit so the standalone kernel links cleanly without
 * deprecated bringup archives.
 */
#include <stdint.h>

typedef int kern_return_t;
typedef void *thread_t;
typedef void (*thread_continue_t)(void *param, int wait_result);
#define KERN_SUCCESS 0

extern "C" {
int PE_parse_boot_argn(const char *arg_string, void *arg_ptr, int max_arg);
void IOLog(const char *format, ...) __attribute__((format(printf, 1, 2)));
void IOSleep(unsigned int milliseconds);
kern_return_t kernel_thread_start(thread_continue_t continuation, void *parameter, thread_t *new_thread);
void thread_deallocate(thread_t thread);

int tb376fc_nvram_probe(void);
int tb376fc_nvram_start(void);
int tb376fc_rtc_bl_probe(void);
int tb376fc_rtc_bl_start(void);
int tb376fc_pwr_probe(void);
int tb376fc_pwr_start(void);
int tb376fc_hid2_probe(void);
int tb376fc_hid2_start(void);

extern volatile int tb376fc_ufs_ro_status __attribute__((weak_import));
int tb376fc_ipc2_probe(void) __attribute__((weak_import));
int tb376fc_ipc2_start(void) __attribute__((weak_import));
int tb376fc_audio_probe(void) __attribute__((weak_import));
int tb376fc_audio_start(void) __attribute__((weak_import));
int tb376fc_wifi_probe(void) __attribute__((weak_import));
int tb376fc_wifi_start(void) __attribute__((weak_import));
}

extern "C" volatile uint32_t tb376fc_track_d_started = 0u;
extern "C" volatile uint32_t tb376fc_track_d_active_mask = 0u;
extern "C" volatile int32_t tb376fc_track_d_nvram_rc = 0;
extern "C" volatile int32_t tb376fc_track_d_rtc_rc = 0;
extern "C" volatile int32_t tb376fc_track_d_hid2_rc = 0;
extern "C" volatile int32_t tb376fc_ipc2_boot_rc = 0;
extern "C" volatile int32_t tb376fc_audio_boot_rc = 0;
extern "C" volatile int32_t tb376fc_wifi_boot_rc = 0;

namespace {

enum : uint32_t {
    kMaskNvramActive       = (1u << 0),
    kMaskRtcActive         = (1u << 1),
    kMaskBatteryActive     = (1u << 2),
    kMaskPeripheralsActive = (1u << 3),
    kMaskAudioActive       = (1u << 4),
    kMaskWifiActive        = (1u << 5),
    kMaskNvramProbe        = (1u << 8),
    kMaskRtcProbe          = (1u << 9),
    kMaskBatteryProbe      = (1u << 10),
    kMaskPeripheralsProbe  = (1u << 11),
    kMaskAudioProbe        = (1u << 12),
    kMaskWifiProbe         = (1u << 13),
    kMaskRtcGuardedSkip    = (1u << 16),
};

static inline bool readBootArgU32(const char *name, uint32_t *outVal) {
    uint32_t v = 0u;
    if (!PE_parse_boot_argn(name, &v, static_cast<int>(sizeof(v)))) {
        *outVal = 0u;
        return false;
    }
    *outVal = v;
    return true;
}

static uint32_t gAudioBootMode = 0u; /* 0=off, 1=probe, 2=active */
static uint32_t gWifiBootMode = 0u;  /* 0=off, 1=probe, 2=active */
static uint32_t gIpc2BootMode = 0u;  /* 0=off, 1=probe, 2=active */

static void deferredSubsysThread(void *, int) {
    /* Wait up to 6s for IOFindBSDRoot -> tb376fc_ufs_ro_block_start (firmware window ready). */
    for (uint32_t i = 0u; i < 120u; ++i) {
        if (&tb376fc_ufs_ro_status != nullptr &&
            __atomic_load_n(&tb376fc_ufs_ro_status, __ATOMIC_ACQUIRE) == 0) {
            break;
        }
        IOSleep(50u);
    }

    if (gIpc2BootMode == 2u && &tb376fc_ipc2_start != nullptr) {
        __atomic_store_n(&tb376fc_ipc2_boot_rc, tb376fc_ipc2_start(), __ATOMIC_RELEASE);
    } else if (gIpc2BootMode == 1u && &tb376fc_ipc2_probe != nullptr) {
        __atomic_store_n(&tb376fc_ipc2_boot_rc, tb376fc_ipc2_probe(), __ATOMIC_RELEASE);
    }

    if (gAudioBootMode == 1u && &tb376fc_audio_probe != nullptr) {
        __atomic_store_n(&tb376fc_audio_boot_rc, tb376fc_audio_probe(), __ATOMIC_RELEASE);
    } else if (gAudioBootMode == 2u && &tb376fc_audio_start != nullptr) {
        __atomic_store_n(&tb376fc_audio_boot_rc, tb376fc_audio_start(), __ATOMIC_RELEASE);
    }

    if (gWifiBootMode == 1u && &tb376fc_wifi_probe != nullptr) {
        __atomic_store_n(&tb376fc_wifi_boot_rc, tb376fc_wifi_probe(), __ATOMIC_RELEASE);
    } else if (gWifiBootMode == 2u && &tb376fc_wifi_start != nullptr) {
        __atomic_store_n(&tb376fc_wifi_boot_rc, tb376fc_wifi_start(), __ATOMIC_RELEASE);
    }
}

}  // namespace

extern "C" void tb376fc_track_d_peripherals_start(void) {
    if (__atomic_exchange_n(&tb376fc_track_d_started, 1u, __ATOMIC_ACQ_REL) != 0u) {
        return;
    }

    uint32_t nvramProbe = 0u, nvramActive = 0u;
    uint32_t rtcBlProbe = 0u, rtcActive = 0u, s2idleActive = 0u;
    uint32_t dsiBlVal = 0u, genBlVal = 0u;
    uint32_t battProbe = 0u, battActive = 0u, smartBattAlias = 0u;
    uint32_t periphProbe = 0u, periphActive = 0u;

    (void)readBootArgU32("tb376fc-nvram-probe", &nvramProbe);
    (void)readBootArgU32("tb376fc-nvram", &nvramActive);
    (void)readBootArgU32("tb376fc-rtc-bl-probe", &rtcBlProbe);
    (void)readBootArgU32("tb376fc-rtc", &rtcActive);
    (void)readBootArgU32("tb376fc-s2idle", &s2idleActive);
    const bool hasDsiBl = readBootArgU32("tb376fc-dsi-backlight", &dsiBlVal);
    (void)readBootArgU32("tb376fc-backlight", &genBlVal);
    (void)readBootArgU32("tb376fc-battery-probe", &battProbe);
    (void)readBootArgU32("tb376fc-battery", &battActive);
    (void)readBootArgU32("tb376fc-smart-battery", &smartBattAlias);
    if (battActive == 0u && smartBattAlias == 1u) {
        battActive = 1u;
    }
    (void)readBootArgU32("tb376fc-peripherals-probe", &periphProbe);
    (void)readBootArgU32("tb376fc-peripherals", &periphActive);

    uint32_t mask = 0u;
    if (nvramProbe == 1u) {
        __atomic_store_n(&tb376fc_track_d_nvram_rc, tb376fc_nvram_probe(), __ATOMIC_RELEASE);
        mask |= kMaskNvramProbe;
    } else if (nvramActive == 1u) {
        __atomic_store_n(&tb376fc_track_d_nvram_rc, tb376fc_nvram_start(), __ATOMIC_RELEASE);
        mask |= kMaskNvramActive;
    }

    if (rtcBlProbe == 1u) {
        IOSleep(25u);
        __atomic_store_n(&tb376fc_track_d_rtc_rc, tb376fc_rtc_bl_probe(), __ATOMIC_RELEASE);
        mask |= kMaskRtcProbe;
    } else if (rtcActive == 1u || s2idleActive == 1u || (hasDsiBl && dsiBlVal == 1u)) {
        if (genBlVal == 1u && (!hasDsiBl || dsiBlVal != 0u)) {
            __atomic_store_n(&tb376fc_track_d_rtc_rc, -16, __ATOMIC_RELEASE);
            mask |= kMaskRtcGuardedSkip;
        } else {
            IOSleep(25u);
            __atomic_store_n(&tb376fc_track_d_rtc_rc, tb376fc_rtc_bl_start(), __ATOMIC_RELEASE);
            mask |= kMaskRtcActive;
        }
    }

    if (battProbe == 1u) {
        IOSleep(25u);
        (void)tb376fc_pwr_probe();
        mask |= kMaskBatteryProbe;
    } else if (battActive == 1u) {
        IOSleep(25u);
        (void)tb376fc_pwr_start();
        mask |= kMaskBatteryActive;
    }

    if (periphProbe == 1u) {
        __atomic_store_n(&tb376fc_track_d_hid2_rc, tb376fc_hid2_probe(), __ATOMIC_RELEASE);
        mask |= kMaskPeripheralsProbe;
    } else if (periphActive == 1u) {
        __atomic_store_n(&tb376fc_track_d_hid2_rc, tb376fc_hid2_start(), __ATOMIC_RELEASE);
        mask |= kMaskPeripheralsActive;
    }

    /* Firmware-backed subsystems: QCOM IPC2, ADSP Audio, WCN7750 Wi-Fi */
    uint32_t ipc2Active = 0u, ipc2Probe = 0u;
    uint32_t audProbe = 0u, audActive = 0u;
    uint32_t wifiProbe = 0u, wifiActive = 0u;
    (void)readBootArgU32("tb376fc-ipc2", &ipc2Active);
    (void)readBootArgU32("tb376fc-ipc2-probe", &ipc2Probe);
    (void)readBootArgU32("tb376fc-audio-probe", &audProbe);
    (void)readBootArgU32("tb376fc-audio", &audActive);
    (void)readBootArgU32("tb376fc-wifi-probe", &wifiProbe);
    (void)readBootArgU32("tb376fc-wifi", &wifiActive);

    if (ipc2Probe != 0u) {
        gIpc2BootMode = 1u;
    } else if (ipc2Active != 0u) {
        gIpc2BootMode = 2u;
    }

    if (audProbe != 0u) {
        gAudioBootMode = 1u;
        mask |= kMaskAudioProbe;
    } else if (audActive != 0u) {
        gAudioBootMode = 2u;
        mask |= kMaskAudioActive;
    }

    if (wifiProbe != 0u) {
        gWifiBootMode = 1u;
        mask |= kMaskWifiProbe;
    } else if (wifiActive != 0u) {
        gWifiBootMode = 2u;
        mask |= kMaskWifiActive;
    }

    __atomic_store_n(&tb376fc_track_d_active_mask, mask, __ATOMIC_RELEASE);
    IOLog("[tb376fc-periph] glue mask=0x%x nvram=%d rtc=%d hid2=%d audio_m=%u wifi_m=%u\n",
          static_cast<unsigned>(mask),
          static_cast<int>(tb376fc_track_d_nvram_rc),
          static_cast<int>(tb376fc_track_d_rtc_rc),
          static_cast<int>(tb376fc_track_d_hid2_rc),
          gAudioBootMode, gWifiBootMode);

    if (gIpc2BootMode != 0u || gAudioBootMode != 0u || gWifiBootMode != 0u) {
        thread_t thr = nullptr;
        if (kernel_thread_start(deferredSubsysThread, nullptr, &thr) == KERN_SUCCESS && thr != nullptr) {
            thread_deallocate(thr);
        }
    }
}

/*
 * Weak fail-closed stubs for deprecated early-bringup probes referenced by
 * IOKitBSDInit. Active production subsystems are owned by the modular drivers
 * above (tb376fc_ipc2_*, tb376fc_audio_*, tb376fc_wifi_*, Adreno825Runtime).
 */
extern "C" {
__attribute__((weak)) int tb376fc_qcom_ipc_probe(void) { return -14; }
__attribute__((weak)) int tb376fc_qcom_ipc_start(void) { return -14; }
__attribute__((weak)) volatile int tb376fc_qcom_ipc_probe_status = -14;
__attribute__((weak)) volatile uint32_t tb376fc_qcom_ipc_rpmh_rsc_id = 0u;
__attribute__((weak)) volatile uint32_t tb376fc_qcom_ipc_ipcc_version = 0u;
__attribute__((weak)) volatile uint32_t tb376fc_qcom_ipc_smem_entries = 0u;
__attribute__((weak)) volatile uint32_t tb376fc_qcom_ipc_smmu_fault_banks = 0u;
__attribute__((weak)) volatile uint32_t tb376fc_qcom_ipc_blocked_writes = 0u;
__attribute__((weak)) volatile uint32_t tb376fc_qcom_ipc_active_enabled = 0u;

__attribute__((weak)) int tb376fc_audio_aw882xx_probe(void) { return -14; }
__attribute__((weak)) int tb376fc_audio_aw882xx_start(void) { return -14; }
__attribute__((weak)) volatile int tb376fc_audio_probe_status = -14;
__attribute__((weak)) volatile int tb376fc_audio_aw882xx_status = -14;
__attribute__((weak)) volatile uint32_t tb376fc_audio_speaker_id_level = 0u;
__attribute__((weak)) volatile uint32_t tb376fc_audio_detected_amp_mask = 0u;
__attribute__((weak)) volatile uint32_t tb376fc_audio_wcd939x_present = 0u;
__attribute__((weak)) volatile uint32_t tb376fc_audio_blocked_writes = 0u;

__attribute__((weak)) int tb376fc_adsp_audio_probe(void) { return -14; }
__attribute__((weak)) int tb376fc_adsp_audio_start(void) { return -14; }
__attribute__((weak)) volatile int tb376fc_adsp_audio_probe_status = -14;
__attribute__((weak)) volatile int tb376fc_adsp_audio_start_status = -14;
__attribute__((weak)) volatile uint32_t tb376fc_adsp_audio_active = 0u;
__attribute__((weak)) volatile uint32_t tb376fc_adsp_audio_smmu_faults = 0u;
__attribute__((weak)) volatile uint32_t tb376fc_adsp_batt_capacity_pct = 0u;
__attribute__((weak)) volatile uint32_t tb376fc_adsp_batt_voltage_uv = 0u;

__attribute__((weak)) int tb376fc_wcn7750_probe(void) { return -14; }
__attribute__((weak)) int tb376fc_wcn7750_start(void) { return -14; }
__attribute__((weak)) volatile uint32_t tb376fc_wcn7750_mode = 0u;
__attribute__((weak)) volatile int tb376fc_wcn7750_probe_status = -14;
__attribute__((weak)) volatile int tb376fc_wcn7750_start_status = -14;
__attribute__((weak)) volatile uint32_t tb376fc_wcn7750_smmu_fsr = 0u;
__attribute__((weak)) volatile uint32_t tb376fc_wcn7750_blocked_writes = 0u;
__attribute__((weak)) volatile uint32_t tb376fc_wcn7750_qmi_state = 0u;
__attribute__((weak)) volatile uint32_t tb376fc_wcn7750_active_enabled = 0u;

__attribute__((weak)) int tb376fc_gpu_kmd_probe(void) { return -14; }
__attribute__((weak)) int tb376fc_gpu_kmd_start(void) { return -14; }
__attribute__((weak)) volatile uint32_t tb376fc_gpu_kmd_mode = 0u;
__attribute__((weak)) volatile int tb376fc_gpu_kmd_status = -14;
__attribute__((weak)) volatile uint32_t tb376fc_gpu_kmd_chipid = 0u;
__attribute__((weak)) volatile uint32_t tb376fc_gpu_kmd_speed_bin = 0u;
__attribute__((weak)) volatile uint32_t tb376fc_gpu_kmd_smmu_faults = 0u;
}
