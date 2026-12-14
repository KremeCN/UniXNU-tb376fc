/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
 * Read-Only USB-PD/45W Charging, PM7550BA + Dual SMB1500 Telemetry &
 * IOPMPowerSource Driver + 24 KiB Standby Telemetry Ring.
 *
 * Strict Safety Posture:
 *   - 100% READ-ONLY default (tb376fc-chg-ctrl=0): 0 GLINK SET TX, 0 SPMI write maps.
 *   - Positive-allowlist SPMI RO map: ONLY Core (0x0c400000) & Observer (0x0c440000)
 *     OP_EXT_READL single-byte reads; ALL other SPMI apertures strictly forbidden.
 *   - Structural compile-time + runtime GLINK firewall hard-blocking 0x0036 (SHIP_MODE),
 *     0x004a (USB_SET_ICL), 0x0033 (USB_SET), 0x0035 (WLS_SET), and 0x0061 props 41
 *     (TN_SHIPMODE), 12 (INPUT_SUSPEND), 14 (BYPASS_SETTING), 26..29 (DEBUG_*).
 *   - Read-only SPMI telemetry (PM7550BA QBG_MAIN 0x074f + BCL + VADC),
 *     TSENS v2 (4 controllers / 39 sensors), voltage-sag slew-clamp, boot-sentinel
 *     filter, and IR compensation.
 */
#ifndef TB376FC_SMART_BATTERY_H
#define TB376FC_SMART_BATTERY_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#include "Tb376fcStandbyRing.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 1. Hardware MMIO & Forbidden Physical Window Constants (SM8735P / TB376FC)
 * ============================================================================ */
#define TB376FC_PWR_FORBIDDEN_TLMM_GAP_LO       UINT64_C(0x000000000f000000)
#define TB376FC_PWR_FORBIDDEN_TLMM_GAP_HI       UINT64_C(0x000000000f100000)
#define TB376FC_PWR_FORBIDDEN_DISP_RDUMP_LO     UINT64_C(0x00000000fc800000)
#define TB376FC_PWR_FORBIDDEN_DISP_RDUMP_HI     UINT64_C(0x00000000fd000000)
#define TB376FC_PWR_FORBIDDEN_HIGH_DRAM_LO      UINT64_C(0x00000009f4110000)
#define TB376FC_PWR_FORBIDDEN_HIGH_DRAM_HI      UINT64_C(0x0000000a00000000)

/*
 * SPMI PMIC Arbiter v7.0.2 (positive allowlist):
 * Inside [0x0c400000, 0x0c900000), ONLY Core [0x0c400000, 0x0c403000) and
 * Observer [0x0c440000, 0x0c4c0000) are ever permitted. All other SPMI regions
 * (CNFG, INTR, and write CHNLS) are structurally excluded without referencing
 * any write aperture base address.
 */
#define TB376FC_PWR_SPMI_BUS_WINDOW_LO          UINT64_C(0x000000000c400000)
#define TB376FC_PWR_SPMI_BUS_WINDOW_HI          UINT64_C(0x000000000c900000)
#define TB376FC_PWR_SPMI_CORE_PHYS              UINT64_C(0x000000000c400000)
#define TB376FC_PWR_SPMI_CORE_SIZE              UINT64_C(0x0000000000003000)
#define TB376FC_PWR_SPMI_OBSRVR_PHYS            UINT64_C(0x000000000c440000)
#define TB376FC_PWR_SPMI_OBSRVR_SIZE            UINT64_C(0x0000000000080000)

#define TB376FC_PWR_SPMI_EE                     UINT32_C(0)
#define TB376FC_PWR_PMIC_ARB_VER_OFF            UINT32_C(0x0000)
#define TB376FC_PWR_PMIC_ARB_V5_MIN             UINT32_C(0x20010000)
#define TB376FC_PWR_PMIC_ARB_V7_MIN             UINT32_C(0x70000000)
#define TB376FC_PWR_PMIC_ARB_V7_MAX_EXCL        UINT32_C(0x80000000)

#define TB376FC_PWR_PMIC_ARB_V5_APID_MAP        UINT32_C(0x0900)
#define TB376FC_PWR_PMIC_ARB_V5_MAX_APIDS       UINT32_C(512)
#define TB376FC_PWR_PMIC_ARB_V5_OBS_EE          UINT32_C(0x10000)
#define TB376FC_PWR_PMIC_ARB_V5_OBS_STRIDE      UINT32_C(0x80)

#define TB376FC_PWR_PMIC_ARB_V7_APID_MAP        UINT32_C(0x2000)
#define TB376FC_PWR_PMIC_ARB_V7_MAX_APIDS       UINT32_C(1024)
#define TB376FC_PWR_PMIC_ARB_V7_OBS_EE          UINT32_C(0x8000)
#define TB376FC_PWR_PMIC_ARB_V7_OBS_STRIDE      UINT32_C(0x20)

#define TB376FC_PWR_PMIC_ARB_CMD_OFF            UINT32_C(0x00)
#define TB376FC_PWR_PMIC_ARB_STATUS_OFF         UINT32_C(0x08)
#define TB376FC_PWR_PMIC_ARB_RDATA0_OFF         UINT32_C(0x18)
#define TB376FC_PWR_PMIC_ARB_OP_EXT_READL       UINT32_C(1)
#define TB376FC_PWR_PMIC_ARB_STATUS_DONE        UINT32_C(0x01)
#define TB376FC_PWR_PMIC_ARB_STATUS_ERR_MASK    UINT32_C(0x0e)
#define TB376FC_PWR_SPMI_POLL_MAX_ITER          UINT32_C(2000)

/* Verified TB376FC SPMI PPIDs (running.dts + adsp_dtb.b01 + android16-thermal-battery.json) */
#define TB376FC_PWR_PPID_PMK8550_PON            UINT16_C(0x0013)
#define TB376FC_PWR_PPID_PMK8550_SDAM2          UINT16_C(0x0071)
#define TB376FC_PWR_PPID_PMK8550_VADC_SDAM0     UINT16_C(0x0090)
#define TB376FC_PWR_PPID_PMK8550_VADC_SDAM1     UINT16_C(0x0091)
#define TB376FC_PWR_PPID_PMK8550_VADC_ADSP      UINT16_C(0x0092)
#define TB376FC_PWR_PPID_PMK8550_SDAM71         UINT16_C(0x00b6)
#define TB376FC_PWR_PPID_PMXR2230_TEMP_ALARM    UINT16_C(0x010a)
#define TB376FC_PWR_PPID_PMXR2230_BCL           UINT16_C(0x0147)
#define TB376FC_PWR_PPID_PM7550BA_TEMP_ALARM    UINT16_C(0x070a)
#define TB376FC_PWR_PPID_PM7550BA_BCL           UINT16_C(0x0747)
#define TB376FC_PWR_PPID_PM7550BA_QBG_SDAM      UINT16_C(0x074e)
#define TB376FC_PWR_PPID_PM7550BA_QBG_MAIN      UINT16_C(0x074f)
#define TB376FC_PWR_PPID_PM7550BA_SDAM0         UINT16_C(0x0770)

/* PMIC Peripheral RO Register Offsets & Scaling Constants */
#define TB376FC_PWR_REG_DIG_MAJOR               UINT8_C(0x01)
#define TB376FC_PWR_REG_PERPH_TYPE              UINT8_C(0x04)
#define TB376FC_PWR_REG_PERPH_SUBTYPE           UINT8_C(0x05)
#define TB376FC_PWR_REG_STATUS1                 UINT8_C(0x08)
#define TB376FC_PWR_REG_RT_STS                  UINT8_C(0x10)
#define TB376FC_PWR_REG_EN_CTL1                 UINT8_C(0x46)
#define TB376FC_PWR_BCL_EN_MASK                 UINT8_C(0x80)
#define TB376FC_PWR_BCL_REG_VBAT_ADC_LO         UINT8_C(0x76)
#define TB376FC_PWR_BCL_REG_VBAT_ADC_HI         UINT8_C(0x77)
#define TB376FC_PWR_BCL_REG_IBAT_ADC            UINT8_C(0x86)
#define TB376FC_PWR_BCL_V5_LSB_NV               INT64_C(194637)
#define TB376FC_PWR_BCL_V4_LSB_UV               INT64_C(49827)
#define TB376FC_PWR_BCL_V5_INVALID_CODE         INT16_C(0x7fff)
#define TB376FC_PWR_BCL_V4_INVALID_CODE         UINT8_C(0x7f)

#define TB376FC_PWR_QBG_PERPH_TYPE              UINT8_C(0x0d)
#define TB376FC_PWR_QBG_REG_LAST_VBAT_LO        UINT8_C(0x80)
#define TB376FC_PWR_QBG_REG_VBAT1_LO            UINT8_C(0x90)
#define TB376FC_PWR_QBG_REG_IBAT1_LO            UINT8_C(0x94)
#define TB376FC_PWR_QBG_REG_VBAT_AVG_LO         UINT8_C(0xb0)
#define TB376FC_PWR_QBG_REG_VBAT_OCV_LO         UINT8_C(0xc0)
#define TB376FC_PWR_QBG_VBAT_LSB_NV             UINT64_C(194637)
#define TB376FC_PWR_QBG_IBAT_MAX_ABS_MA         INT32_C(15000)

#define TB376FC_PWR_DEFAULT_RINT_MOHM           UINT32_C(35)
#define TB376FC_PWR_SLEW_DISCHARGE_MS_PER_PCT   UINT32_C(60000)
#define TB376FC_PWR_SLEW_CHARGE_MS_PER_PCT      UINT32_C(30000)
#define TB376FC_PWR_GLINK_CH_PMIC_RTR           "PMIC_RTR_ADSP_APPS"
#define TB376FC_PWR_BATTMGR_STALE_MS            UINT32_C(30000)
#define TB376FC_PWR_POLL_DEFAULT_MS             UINT32_C(2000)
#define TB376FC_PWR_POLL_MIN_MS                 UINT32_C(250)
#define TB376FC_PWR_POLL_MAX_MS                 UINT32_C(30000)
#define TB376FC_PWR_POLL_SLEEP_LOG_MS           UINT32_C(5000)
#define TB376FC_PWR_POLL_SLEEP_PLUGGED_MS       UINT32_C(5000)
#define TB376FC_PWR_POLL_SLEEP_UNPLUGGED_MS     UINT32_C(15000)

#define TB376FC_PWR_ADSP_SENTINEL_VBAT_MAX_UV   UINT32_C(3300000)
#define TB376FC_PWR_ADSP_SENTINEL_IBAT_MIN_UA   INT32_C(2500000)
#define TB376FC_PWR_ADSP_SENTINEL_SOC_PCT       UINT32_C(50)
#define TB376FC_PWR_ADSP_SENTINEL_VBAT_EXACT_UV UINT32_C(3200000)

#define TB376FC_PWR_ADC5_GEN3_DATA0_BASE        UINT8_C(0x5c)
#define TB376FC_PWR_ADC5_GEN3_INVALID_CODE      UINT16_C(0x8000)
#define TB376FC_PWR_ADC5_FULL_SCALE_CODE        UINT32_C(0x7fff)
#define TB376FC_PWR_ADC5_VREF_UV                UINT64_C(1875000)
#define TB376FC_PWR_SDAM71_REG_USB_MODE         UINT8_C(0x50)

#define TB376FC_PWR_VBAT_VALID_MIN_UV           UINT32_C(2500000)
#define TB376FC_PWR_VBAT_VALID_MAX_UV           UINT32_C(4650000)
#define TB376FC_PWR_VBUS_ONLINE_MIN_UV          UINT32_C(4000000)
#define TB376FC_PWR_VBUS_CONNECTED_MIN_UV       UINT32_C(3500000)

/* On-SoC TSENS v2 Read-Only MMIO Constants (4 controllers, 39 sensors) */
#define TB376FC_PWR_TSENS_COUNT                 UINT32_C(4)
#define TB376FC_PWR_TSENS_MAX_SENSORS_PER_CTRL  UINT32_C(16)
#define TB376FC_PWR_TSENS_MAP_BYTES             UINT64_C(0x00001000)
#define TB376FC_PWR_TSENS0_TM_PHYS              UINT64_C(0x0c228000)
#define TB376FC_PWR_TSENS0_SROT_PHYS            UINT64_C(0x0c222000)
#define TB376FC_PWR_TSENS1_TM_PHYS              UINT64_C(0x0c229000)
#define TB376FC_PWR_TSENS1_SROT_PHYS            UINT64_C(0x0c223000)
#define TB376FC_PWR_TSENS2_TM_PHYS              UINT64_C(0x0c22a000)
#define TB376FC_PWR_TSENS2_SROT_PHYS            UINT64_C(0x0c224000)
#define TB376FC_PWR_TSENS3_TM_PHYS              UINT64_C(0x0c22b000)
#define TB376FC_PWR_TSENS3_SROT_PHYS            UINT64_C(0x0c225000)

#define TB376FC_PWR_TSENS_SROT_HW_VER_OFF       UINT32_C(0x000)
#define TB376FC_PWR_TSENS_SROT_CTRL_OFF         UINT32_C(0x004)
#define TB376FC_PWR_TSENS_SROT_EN_BIT           UINT32_C(0x00000001)
#define TB376FC_PWR_TSENS_TM_SN_STATUS_OFF      UINT32_C(0x0a0)
#define TB376FC_PWR_TSENS_TM_TRDY_OFF           UINT32_C(0x0e4)
#define TB376FC_PWR_TSENS_SN_VALID_MASK         UINT32_C(0x00200000)
#define TB376FC_PWR_TSENS_SN_TEMP_MASK          UINT32_C(0x00000fff)
#define TB376FC_PWR_TSENS_MIN_DECI_DEGC         INT32_C(-400)
#define TB376FC_PWR_TSENS_MAX_DECI_DEGC         INT32_C(2040)

/* ============================================================================
 * 2. pmic_glink BATTMGR / qti_battery_charger Wire Protocol & Pack Constants
 * ============================================================================ */
#define TB376FC_PWR_GLINK_HDR_BYTES             UINT32_C(12)
#define TB376FC_PWR_GLINK_OWNER_BATTMGR         UINT32_C(0x800a)
#define TB376FC_PWR_GLINK_TYPE_REQ_RESP         UINT32_C(1)
#define TB376FC_PWR_GLINK_TYPE_NOTIFY           UINT32_C(2)

/* Opcodes (qti_battery_charger.ko verified) */
#define TB376FC_PWR_OP_BATTMGR_CHG_STATE        UINT32_C(0x0001)
#define TB376FC_PWR_OP_BATTMGR_NOTIFICATION     UINT32_C(0x0004)
#define TB376FC_PWR_OP_BC_NOTIFY_IND            UINT32_C(0x0007)
#define TB376FC_PWR_OP_BATTMGR_BAT_INFO         UINT32_C(0x0009)
#define TB376FC_PWR_OP_BATTMGR_BAT_STATUS       UINT32_C(0x000a)
#define TB376FC_PWR_OP_BC_BATT_STATUS_GET       UINT32_C(0x0030)
#define TB376FC_PWR_OP_BC_BATT_STATUS_SET       UINT32_C(0x0031) /* Opt-in bounded only (props 10, 24) */
#define TB376FC_PWR_OP_BC_USB_STATUS_GET        UINT32_C(0x0032)
#define TB376FC_PWR_OP_BC_USB_STATUS_SET        UINT32_C(0x0033) /* HARD-BLOCKED */
#define TB376FC_PWR_OP_BC_WLS_STATUS_GET        UINT32_C(0x0034)
#define TB376FC_PWR_OP_BC_WLS_STATUS_SET        UINT32_C(0x0035) /* HARD-BLOCKED */
#define TB376FC_PWR_OP_BC_SHIP_MODE             UINT32_C(0x0036) /* HARD-BLOCKED (ship_mode_en_store) */
#define TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT UINT32_C(0x0048) /* Opt-in bounded 24B {hdr,0,end,delta} */
#define TB376FC_PWR_OP_USB_SET_ICL              UINT32_C(0x004a) /* HARD-BLOCKED */
#define TB376FC_PWR_OP_TN_OEM_STATUS_GET        UINT32_C(0x0060)
#define TB376FC_PWR_OP_TN_OEM_STATUS_SET        UINT32_C(0x0061) /* Only prop 11 opt-in */
#define TB376FC_PWR_OP_BC_GENERIC_NOTIFY        UINT32_C(0x0080)

#define TB376FC_PWR_BC_BATT_PROP_COUNT          UINT32_C(29)
#define TB376FC_PWR_BC_USB_PROP_COUNT           UINT32_C(16)
#define TB376FC_PWR_BC_WLS_PROP_COUNT           UINT32_C(11)
#define TB376FC_PWR_TN_OEM_PROP_COUNT           UINT32_C(43)

/* Async BC_NOTIFY_IND notification payload codes */
#define TB376FC_PWR_NOTIFY_BATT                 UINT32_C(0x0030)
#define TB376FC_PWR_NOTIFY_USB_PLUGIN           UINT32_C(0x0032)
#define TB376FC_PWR_NOTIFY_WLS                  UINT32_C(0x0034)
#define TB376FC_PWR_NOTIFY_TN_OEM               UINT32_C(0x0060)
#define TB376FC_PWR_NOTIFY_QI_PEN               UINT32_C(0x0065)
#define TB376FC_PWR_NOTIFY_HBOOST               UINT32_C(0x0079)
#define TB376FC_PWR_NOTIFY_GENERIC              UINT32_C(0x0080)

/* SM8735P qti_battery_charger.ko verified battery_property_id (n=29) */
typedef enum Tb376fcPwrBcBattProp {
    TB376FC_PWR_BC_BATT_STATUS              = 0,  /* 1=Charging, 2=Discharging, 3=NotCharging, 4=Full */
    TB376FC_PWR_BC_BATT_HEALTH              = 1,  /* 1=Good, 2=Overheat, 3=Dead, 4=OverVoltage, 6=Cold */
    TB376FC_PWR_BC_BATT_PRESENT             = 2,
    TB376FC_PWR_BC_BATT_CHG_TYPE            = 3,  /* 1=None, 2=Trickle, 3=Fast, 4=Standard, 5=Adaptive */
    TB376FC_PWR_BC_BATT_CAPACITY            = 4,  /* centipercent 0..10000 */
    TB376FC_PWR_BC_BATT_SOH                 = 5,  /* percent 0..100 */
    TB376FC_PWR_BC_BATT_VOLT_OCV            = 6,  /* uV */
    TB376FC_PWR_BC_BATT_VOLT_NOW            = 7,  /* uV */
    TB376FC_PWR_BC_BATT_VOLT_MAX            = 8,  /* uV (4500000) */
    TB376FC_PWR_BC_BATT_CURR_NOW            = 9,  /* signed uA (+charging, -discharging) */
    TB376FC_PWR_BC_BATT_CHG_CTRL_LIM        = 10, /* thermal FCC limit uA (opt-in writable) */
    TB376FC_PWR_BC_BATT_CHG_CTRL_LIM_MAX    = 11, /* max FCC uA */
    TB376FC_PWR_BC_BATT_TEMP                = 12, /* centi-degC (or deci-degC) */
    TB376FC_PWR_BC_BATT_TECHNOLOGY          = 13,
    TB376FC_PWR_BC_BATT_CHG_COUNTER         = 14, /* uAh */
    TB376FC_PWR_BC_BATT_CYCLE_COUNT         = 15,
    TB376FC_PWR_BC_BATT_CHG_FULL_DESIGN     = 16, /* uAh (10200000) */
    TB376FC_PWR_BC_BATT_CHG_FULL            = 17, /* uAh (10130000) */
    TB376FC_PWR_BC_BATT_MODEL_NAME          = 18, /* 144 B string resp */
    TB376FC_PWR_BC_BATT_TTF_AVG             = 19, /* minutes */
    TB376FC_PWR_BC_BATT_TTE_AVG             = 20, /* minutes */
    TB376FC_PWR_BC_BATT_RESISTANCE          = 21, /* uOhm */
    TB376FC_PWR_BC_BATT_POWER_NOW           = 22, /* uW */
    TB376FC_PWR_BC_BATT_POWER_AVG           = 23, /* uW */
    TB376FC_PWR_BC_BATT_CHG_CTRL_EN         = 24, /* 0/1 (opt-in writable via 0x0031) */
    TB376FC_PWR_BC_BATT_CHG_CTRL_START_THR  = 25, /* [50..95]% (readback; written via 0x0048) */
    TB376FC_PWR_BC_BATT_CHG_CTRL_END_THR    = 26, /* [55..100]% (readback; written via 0x0048) */
    TB376FC_PWR_BC_BATT_CURR_AVG            = 27  /* signed uA */
} Tb376fcPwrBcBattProp;

/* SM8735P qti_battery_charger.ko verified usb_property_id (n=16) */
typedef enum Tb376fcPwrBcUsbProp {
    TB376FC_PWR_BC_USB_ONLINE               = 0,
    TB376FC_PWR_BC_USB_VOLT_NOW             = 1,  /* uV */
    TB376FC_PWR_BC_USB_VOLT_MAX             = 2,  /* uV (negotiated PD max) */
    TB376FC_PWR_BC_USB_CURR_NOW             = 3,  /* uA */
    TB376FC_PWR_BC_USB_CURR_MAX             = 4,  /* uA (negotiated PD max) */
    TB376FC_PWR_BC_USB_INPUT_CURR_LIMIT     = 5,  /* uA */
    TB376FC_PWR_BC_USB_TYPE                 = 6,  /* legacy/unmapped on SM8735P stock; use USB_REAL_TYPE */
    TB376FC_PWR_BC_USB_ADAP_TYPE            = 7,  /* standard 0..9 or 0x80..0x82 HVDCP */
    TB376FC_PWR_BC_USB_TEMP                 = 10, /* deci/centi-degC */
    TB376FC_PWR_BC_USB_REAL_TYPE            = 11  /* usb_real_type_show (0..9, 0x80..0x82 HVDCP) */
} Tb376fcPwrBcUsbProp;

/* Tinno/Lenovo OEM properties (0x0060 GET / 0x0061 SET, n=43) */
typedef enum Tb376fcPwrTnOemProp {
    TB376FC_PWR_TN_OEM_CC_ORIENTATION       = 0,
    TB376FC_PWR_TN_OEM_MAIN_CHARGE          = 1,
    TB376FC_PWR_TN_OEM_FG_EXIST             = 2,
    TB376FC_PWR_TN_OEM_CP_EXIST             = 3,  /* Dual SMB1500 active */
    TB376FC_PWR_TN_OEM_TEMP                 = 6,
    TB376FC_PWR_TN_OEM_CURRENT              = 7,
    TB376FC_PWR_TN_OEM_VOLTAGE              = 8,
    TB376FC_PWR_TN_OEM_IBUS                 = 9,  /* USB input bus current */
    TB376FC_PWR_TN_OEM_CYCLE_COUNT          = 10,
    TB376FC_PWR_TN_OEM_MONITOR_CMD          = 11, /* ONLY opt-in safe 0x0061 write (0/1) */
    TB376FC_PWR_TN_OEM_INPUT_SUSPEND        = 12, /* HARD-FORBIDDEN */
    TB376FC_PWR_TN_OEM_BYPASS_SETTING       = 14, /* HARD-FORBIDDEN */
    TB376FC_PWR_TN_OEM_SOH                  = 22,
    TB376FC_PWR_TN_OEM_BATTERY_CV           = 23,
    TB376FC_PWR_TN_OEM_CHG_FV               = 24, /* Float voltage */
    TB376FC_PWR_TN_OEM_DEBUG_SOC            = 26, /* HARD-FORBIDDEN */
    TB376FC_PWR_TN_OEM_DEBUG_TEMP           = 27, /* HARD-FORBIDDEN */
    TB376FC_PWR_TN_OEM_DEBUG_VOLT           = 28, /* HARD-FORBIDDEN */
    TB376FC_PWR_TN_OEM_DEBUG_CYCLE          = 29, /* HARD-FORBIDDEN */
    TB376FC_PWR_TN_OEM_ABNORMAL_STATE       = 30,
    TB376FC_PWR_TN_OEM_SHIPMODE             = 41  /* HARD-FORBIDDEN */
} Tb376fcPwrTnOemProp;

/* USB Type & Qualcomm Extended Adapter Type Enums */
typedef enum Tb376fcPwrUsbType {
    TB376FC_PWR_USB_TYPE_UNKNOWN            = 0,
    TB376FC_PWR_USB_TYPE_SDP                = 1,
    TB376FC_PWR_USB_TYPE_DCP                = 2,
    TB376FC_PWR_USB_TYPE_CDP                = 3,
    TB376FC_PWR_USB_TYPE_ACA                = 4,
    TB376FC_PWR_USB_TYPE_C                  = 5,
    TB376FC_PWR_USB_TYPE_PD                 = 6,
    TB376FC_PWR_USB_TYPE_PD_DRP             = 7,
    TB376FC_PWR_USB_TYPE_PD_PPS             = 8,
    TB376FC_PWR_USB_TYPE_BRICK_ID           = 9
} Tb376fcPwrUsbType;

#define TB376FC_PWR_ADAP_HVDCP                  UINT32_C(0x80)
#define TB376FC_PWR_ADAP_HVDCP_3                UINT32_C(0x81)
#define TB376FC_PWR_ADAP_HVDCP_3P5              UINT32_C(0x82)

/* Battery Health Enum (BATT_HEALTH prop 1) */
#define TB376FC_PWR_BATT_HEALTH_UNKNOWN         UINT32_C(0)
#define TB376FC_PWR_BATT_HEALTH_GOOD            UINT32_C(1)
#define TB376FC_PWR_BATT_HEALTH_OVERHEAT        UINT32_C(2)
#define TB376FC_PWR_BATT_HEALTH_DEAD            UINT32_C(3)
#define TB376FC_PWR_BATT_HEALTH_OVERVOLTAGE     UINT32_C(4)
#define TB376FC_PWR_BATT_HEALTH_COLD            UINT32_C(6)

/* Verified TB376FC 1S2P Battery Pack & USB-PD Constants */
#define TB376FC_PWR_PACK_DESIGN_UAH             UINT32_C(10200000)
#define TB376FC_PWR_PACK_DESIGN_MAH             UINT32_C(10200)
#define TB376FC_PWR_PACK_FULL_UAH               UINT32_C(10130000)
#define TB376FC_PWR_PACK_FULL_MAH               UINT32_C(10130)
#define TB376FC_PWR_PACK_MAX_UV                 UINT32_C(4500000)
#define TB376FC_PWR_PACK_CUTOFF_UV              UINT32_C(3100000)
#define TB376FC_PWR_PACK_NOMINAL_FLOAT_UV       UINT32_C(4350000)
#define TB376FC_PWR_UI_MAX_CAPACITY             UINT32_C(100)
#define TB376FC_PWR_WARN_SOC_PCT                UINT32_C(10)
#define TB376FC_PWR_CRIT_SOC_PCT                UINT32_C(3)
#define TB376FC_PWR_ADAPTER_ID_TB376FC          UINT32_C(0x209e)
#define TB376FC_PWR_MAX_ADAPTER_WATTS           UINT32_C(45)
#define TB376FC_PWR_FAST_CHARGE_MIN_WATTS       UINT32_C(18)
#define TB376FC_PWR_SLOW_CHARGE_MAX_WATTS       UINT32_C(7)
#define TB376FC_PWR_TIME_UNKNOWN_MIN            UINT32_C(0xffff)
#define TB376FC_PWR_DESIGN_CYCLE_COUNT          UINT32_C(1000)  /* DesignCycleCount9C */
#define TB376FC_PWR_PACK_CHEM_ID                UINT32_C(0x0100)
#define TB376FC_PWR_PACK_MFG_DATE_SBS           ((((UINT32_C(2025) - UINT32_C(1980)) << 9U) | (UINT32_C(3) << 5U) | UINT32_C(1)))
#define TB376FC_PWR_USB_HVC_MAX_ENTRIES         UINT32_C(4)

/* Apple IOPMPowerSource kIOPSFamilyCode values (spec 3.4 verified) */
#define TB376FC_PWR_IOPS_FAMILY_DISCONNECTED    INT32_C(0)
#define TB376FC_PWR_IOPS_FAMILY_USB_HOST        INT32_C(-536854526) /* 0xe0004002 */
#define TB376FC_PWR_IOPS_FAMILY_USB_BRICK       INT32_C(-536854525) /* 0xe0004003 */
#define TB376FC_PWR_IOPS_FAMILY_USBC_PD         INT32_C(-536854518) /* 0xe000400a */

/* Opt-In Bounded Write Safety Constants (used ONLY when tb376fc-chg-ctrl=1) */
#define TB376FC_PWR_THERM_FCC_MIN_UA            UINT32_C(1000000)
#define TB376FC_PWR_THERM_FCC_MAX_UA            UINT32_C(7000000)
#define TB376FC_PWR_THERM_FCC_STEP_UA           UINT32_C(500000)
#define TB376FC_PWR_THERM_COOL_HYST_DECI_C      INT32_C(20) /* 2.0 C cooling hysteresis */
#define TB376FC_PWR_CHG_START_THR_MIN           UINT32_C(50)
#define TB376FC_PWR_CHG_START_THR_MAX           UINT32_C(95)
#define TB376FC_PWR_CHG_END_THR_MIN             UINT32_C(55)
#define TB376FC_PWR_CHG_END_THR_MAX             UINT32_C(100)
#define TB376FC_PWR_CHG_THR_MIN_HYST            UINT32_C(5)
#define TB376FC_PWR_CHG_THR_MIN_DELTA           UINT32_C(5)
#define TB376FC_PWR_CHG_THR_MAX_DELTA           UINT32_C(50)
#define TB376FC_PWR_CHG_LIMIT_DEFAULT_START     UINT32_C(75)
#define TB376FC_PWR_CHG_LIMIT_DEFAULT_END       UINT32_C(80)
#define TB376FC_PWR_CHG_CTRL_MAX_STEPS          UINT32_C(8)

/* ChargerData.NotChargingReason bitmask */
#define TB376FC_PWR_NOTCHG_NONE                 UINT32_C(0)
#define TB376FC_PWR_NOTCHG_FULL                 UINT32_C(1u << 0)
#define TB376FC_PWR_NOTCHG_OVERHEAT             UINT32_C(1u << 1)
#define TB376FC_PWR_NOTCHG_COLD                 UINT32_C(1u << 2)
#define TB376FC_PWR_NOTCHG_HEALTH_FAULT         UINT32_C(1u << 3)
#define TB376FC_PWR_NOTCHG_CHARGE_LIMIT         UINT32_C(1u << 4)
#define TB376FC_PWR_NOTCHG_ADSP_PAUSED          UINT32_C(1u << 5)

/* Error / Status Codes */
#define TB376FC_PWR_OK                          0
#define TB376FC_PWR_ERR_ARG                     (-1)
#define TB376FC_PWR_ERR_READONLY_VIOLATION      (-2)
#define TB376FC_PWR_ERR_FORBIDDEN_WRITE         (-2) /* Unified firewall rejection code */
#define TB376FC_PWR_ERR_FORBIDDEN_PA            (-3)
#define TB376FC_PWR_ERR_BAD_VERSION             (-4)
#define TB376FC_PWR_ERR_MISSING_APID            (-5)
#define TB376FC_PWR_ERR_TIMEOUT                 (-6)
#define TB376FC_PWR_ERR_IO                      (-7)
#define TB376FC_PWR_ERR_PROTO                   (-8)
#define TB376FC_PWR_ERR_HW_ABSENT               (-9)
#define TB376FC_PWR_ERR_NO_SPACE                (-10)

/* ============================================================================
 * 3. Structural Compile-Time Firewall Macros (C11 + C++17)
 * ============================================================================ */
#define TB376FC_PWR_IS_HARD_FORBIDDEN_TX(op, prop) \
    ((((uint32_t)(op)) == TB376FC_PWR_OP_BC_SHIP_MODE) || \
     (((uint32_t)(op)) == TB376FC_PWR_OP_USB_SET_ICL) || \
     (((uint32_t)(op)) == TB376FC_PWR_OP_BC_USB_STATUS_SET) || \
     (((uint32_t)(op)) == TB376FC_PWR_OP_BC_WLS_STATUS_SET) || \
     ((((uint32_t)(op)) == TB376FC_PWR_OP_TN_OEM_STATUS_SET) && \
      (((uint32_t)(prop)) != (uint32_t)TB376FC_PWR_TN_OEM_MONITOR_CMD)) || \
     ((((uint32_t)(op)) == TB376FC_PWR_OP_BC_BATT_STATUS_SET) && \
      (((uint32_t)(prop)) != (uint32_t)TB376FC_PWR_BC_BATT_CHG_CTRL_LIM) && \
      (((uint32_t)(prop)) != (uint32_t)TB376FC_PWR_BC_BATT_CHG_CTRL_EN)))

#define TB376FC_PWR_IS_RO_GET_OP(op) \
    ((((uint32_t)(op)) == TB376FC_PWR_OP_BATTMGR_BAT_INFO) || \
     (((uint32_t)(op)) == TB376FC_PWR_OP_BATTMGR_BAT_STATUS) || \
     (((uint32_t)(op)) == TB376FC_PWR_OP_BC_BATT_STATUS_GET) || \
     (((uint32_t)(op)) == TB376FC_PWR_OP_BC_USB_STATUS_GET) || \
     (((uint32_t)(op)) == TB376FC_PWR_OP_BC_WLS_STATUS_GET) || \
     (((uint32_t)(op)) == TB376FC_PWR_OP_TN_OEM_STATUS_GET))

#ifdef __cplusplus
#define TB376FC_PWR_STATIC_CHECK_TX(op, prop) \
    static_assert(!TB376FC_PWR_IS_HARD_FORBIDDEN_TX((op), (prop)), \
                  "Compile-time firewall blocked forbidden PMIC_GLINK TX opcode/property")
#else
#define TB376FC_PWR_STATIC_CHECK_TX(op, prop) \
    _Static_assert(!TB376FC_PWR_IS_HARD_FORBIDDEN_TX((op), (prop)), \
                   "Compile-time firewall blocked forbidden PMIC_GLINK TX opcode/property")
#endif

/* ============================================================================
 * 4. Hardware Ops, Firewall Policy & State Structures
 * ============================================================================ */
typedef struct Tb376fcPwrFirewallPolicy {
    bool     chgCtrlEnabled;   /* Default false (tb376fc-chg-ctrl=0: 100% RO) */
    uint32_t adspLimMaxUa;     /* Upper bound from BATT_CHG_CTRL_LIM_MAX (0 => 7A cap) */
    uint32_t currentStartThr;  /* Known start threshold % (0 if unset) */
    uint32_t currentEndThr;    /* Known end threshold % (0 if unset) */
} Tb376fcPwrFirewallPolicy;

typedef struct Tb376fcPwrChgCtrlConfig {
    bool     enabled;          /* tb376fc-chg-ctrl=1 (default false = 100% RO) */
    bool     limit80Enabled;   /* True for 55..99% cap (default 80% -> 75/80) */
    uint32_t limitStartThr;    /* [50..95] */
    uint32_t limitEndThr;      /* [55..100], >= limitStartThr + 5 */
} Tb376fcPwrChgCtrlConfig;

typedef struct Tb376fcPwrChgCtrlState {
    Tb376fcPwrChgCtrlConfig cfg;
    bool     hasAppliedFcc;
    uint32_t lastAppliedFccUa;
    int32_t  lastAppliedTempDeciC;
    bool     hasAppliedLimit;
    uint32_t appliedStartThr;
    uint32_t appliedEndThr;
    uint32_t appliedLimitEn;
    bool     hasAppliedMonitor;
    uint32_t appliedMonitorCmd;
    uint32_t txSentCount;
    uint32_t txDedupCount;
    uint32_t txRejectedCount;
    uint32_t txErrorCount;
} Tb376fcPwrChgCtrlState;

typedef struct Tb376fcPwrPollPolicyState {
    uint32_t basePollMs;
    bool     standbyLogEnabled;
    bool     s2idleSleep;
    bool     usbOnline;
    bool     hasUsbSample;
    bool     usbEdgePending;
    uint32_t lastIntervalMs;
    uint32_t wakeResetCount;
    uint32_t backoffCount;
} Tb376fcPwrPollPolicyState;

typedef struct Tb376fcPwrChgCtrlStep {
    uint32_t opcode;
    uint32_t propertyId;
    uint32_t value;
} Tb376fcPwrChgCtrlStep;

typedef struct Tb376fcPwrSpmiOps {
    void *ctx;
    int (*coreRead32)(void *ctx, uint32_t offset, uint32_t *outVal);
    int (*obsrvrRead32)(void *ctx, uint32_t offset, uint32_t *outVal);
    int (*obsrvrWriteCmd32)(void *ctx, uint32_t offset, uint32_t cmdVal);
    void (*barrier)(void *ctx);
} Tb376fcPwrSpmiOps;

typedef struct Tb376fcPwrTsensOps {
    void *ctx;
    int (*srotRead32)(void *ctx, uint32_t ctrlIdx, uint32_t offset, uint32_t *outVal);
    int (*tmRead32)(void *ctx, uint32_t ctrlIdx, uint32_t offset, uint32_t *outVal);
} Tb376fcPwrTsensOps;

typedef struct Tb376fcPwrSpmiArbiter {
    uint32_t hwVersion;
    uint32_t apidMapOff;
    uint32_t maxApids;
    uint32_t obsEeStride;
    uint32_t obsStride;
    uint32_t pollMaxIter;
    int32_t  ponApid;
    int32_t  qbgPm7550Apid;
    int32_t  bclPm7550Apid;
    int32_t  bclPmxrApid;
    int32_t  vadcAdspApid;
    int32_t  vadcSdam0Apid;
    int32_t  usbModeSdamApid;
    int32_t  tempAlarmPm7550Apid;
    int32_t  tempAlarmPmxrApid;
    uint32_t readSuccessCount;
    uint32_t readErrorCount;
    uint32_t timeoutCount;
    uint32_t readonlyViolationCount;
    bool     valid;
} Tb376fcPwrSpmiArbiter;

typedef struct Tb376fcPwrSpmiSample {
    bool     arbiterValid;
    bool     vbatValid;
    bool     ibatValid;
    bool     usbOnlineValid;
    bool     usbOnline;
    bool     ponValid;
    uint8_t  ponRtSts;
    uint8_t  usbModeByte;
    uint8_t  bclStatus;
    uint8_t  tempAlarmStage;
    uint32_t vbatUv;
    uint32_t vbatOcvUv;
    int32_t  ibatMa;
    uint32_t vbusUv;
    uint32_t vbatSourcePpid;
} Tb376fcPwrSpmiSample;

typedef struct Tb376fcPwrTsensSample {
    bool     valid;
    uint32_t controllersEnabled;
    uint32_t sensorsValid;
    uint32_t hwVersion0;
    int32_t  maxDeciDegC;
    int32_t  minDeciDegC;
    int32_t  avgDeciDegC;
} Tb376fcPwrTsensSample;

typedef struct Tb376fcPwrBattmgrState {
    bool     online;
    bool     valid;
    bool     batteryPresent;
    bool     usbOnline;
    bool     hasUsbOnline;
    bool     hasUsbVoltNow;
    bool     hasUsbVoltMax;
    bool     hasUsbCurrNow;
    bool     hasUsbCurrMax;
    bool     hasUsbIcl;
    bool     hasUsbType;
    bool     hasUsbAdapType;
    bool     hasUsbTemp;
    bool     hasCapacity;
    bool     hasVoltage;
    bool     hasCurrent;
    bool     hasTemp;
    bool     hasHealth;
    bool     hasTtf;
    bool     hasTte;
    bool     hasOemCpExist;
    bool     hasChgCtrlEn;
    bool     hasChgCtrlStartThr;
    bool     hasChgCtrlEndThr;
    uint32_t chargeStatus;        /* 1=Charging, 2=Discharging, 3=NotCharging, 4=Full */
    uint32_t health;              /* 1=Good, 2=Overheat, 3=Dead, 4=OverVoltage, 6=Cold */
    uint32_t chargeType;          /* 1=None, 2=Trickle, 3=Fast, 4=Standard, 5=Adaptive */
    uint32_t capacityPercent;     /* 0..100 */
    uint32_t capacityCentiPct;    /* 0..10000 */
    uint32_t sohPercent;          /* 0..100 */
    uint32_t voltageNowUv;
    uint32_t voltageOcvUv;
    uint32_t voltageMaxUv;
    int32_t  currentNowUa;        /* +uA = charging, -uA = discharging */
    uint32_t chgCtrlLimUa;
    uint32_t chgCtrlLimMaxUa;
    uint32_t chgCtrlEn;
    uint32_t chgCtrlStartThr;
    uint32_t chgCtrlEndThr;
    int32_t  powerNowUw;
    int32_t  tempDeciDegC;
    int32_t  tempCentiDegC;
    uint32_t chargeFullDesignUah;
    uint32_t chargeFullUah;
    uint32_t chargeCounterUah;
    uint32_t cycleCount;
    uint32_t timeToFullMin;
    uint32_t timeToEmptyMin;
    uint32_t resistanceUohm;
    uint32_t usbVoltageNowUv;
    uint32_t usbVoltageMaxUv;
    uint32_t usbCurrentNowUa;
    uint32_t usbCurrentMaxUa;
    uint32_t usbInputCurrLimitUa;
    uint32_t usbType;             /* Tb376fcPwrUsbType */
    uint32_t usbAdapType;         /* 0..9 or 0x80..0x82 */
    int32_t  usbTempCentiDegC;
    uint32_t oemCcOrientation;
    uint32_t oemMainCharge;
    uint32_t oemFgExist;
    uint32_t oemCpExist;          /* Dual SMB1500 active (0/1) */
    uint32_t oemIbusUa;
    uint32_t oemSohPercent;
    uint32_t oemChgFvMv;
    uint32_t oemAbnormalState;
    uint32_t lastNotifyCode;
    uint32_t notifyCount;
    uint32_t setAckCount;
    uint32_t setErrCount;
    uint32_t rxPacketCount;
    uint32_t rxErrorCount;
    char     modelName[64];
} Tb376fcPwrBattmgrState;

typedef struct Tb376fcPwrSocFilter {
    bool     initialized;
    uint32_t bootSoc0Pct;
    uint32_t filteredSocPct;
    uint32_t lastRawOcvPct;
    uint32_t lastCompOcvPct;
    uint32_t downAccumMs;
    uint32_t upAccumMs;
    uint32_t rIntMohm;
    uint32_t lastSource;
} Tb376fcPwrSocFilter;

typedef enum Tb376fcPwrTelemetrySource {
    TB376FC_PWR_SRC_NONE          = 0,
    TB376FC_PWR_SRC_SPMI_RO       = 1,
    TB376FC_PWR_SRC_ADSP_BATTMGR  = 2
} Tb376fcPwrTelemetrySource;

/* Normalized iPadOS 27.0.1 (24A446) IOPMPowerSource / AppleSmartBattery state */
typedef struct Tb376fcPwrResolvedStatus {
    Tb376fcPwrTelemetrySource source;
    bool     hardwarePresent;
    bool     batteryInstalled;
    bool     externalConnected;
    bool     externalChargeCapable;
    bool     isCharging;
    bool     fullyCharged;
    bool     atWarnLevel;
    bool     atCriticalLevel;
    bool     temperatureValid;
    bool     fastCharge;
    bool     chargePumpPresent;
    bool     chargeLimitValid;
    uint32_t currentCapacityPct;
    uint32_t currentCapacityCentiPct;
    uint32_t maxCapacityPct;
    uint32_t appleRawCurrentMah;
    uint32_t appleRawMaxMah;
    uint32_t designCapacityMah;
    uint32_t voltageMv;
    uint32_t bootVoltageMv;
    int32_t  amperageMa;
    int32_t  temperatureCentiDegC;
    uint32_t batteryHealthCode;
    uint32_t cycleCount;
    int32_t  timeRemainingMin;
    uint32_t avgTimeToEmptyMin;
    uint32_t avgTimeToFullMin;
    int32_t  adapterFamilyCode;
    uint32_t adapterId;
    uint32_t adapterWatts;
    uint32_t adapterVoltageMv;
    uint32_t adapterCurrentMa;
    uint32_t usbVbusMv;
    uint32_t usbType;
    uint32_t usbAdapType;
    uint32_t chargingCurrentMa;
    uint32_t chargingVoltageMv;
    uint32_t notChargingReason;
    uint32_t slowChargingReason;
    uint32_t chargeLimitEn;
    uint32_t chargeLimitStartPct;
    uint32_t chargeLimitEndPct;
    uint32_t legacyFlags;
    char     adapterDescription[24];
} Tb376fcPwrResolvedStatus;

/* USB-PD HVC PDO Menu Entry (AdapterDetails.UsbHvcMenu verified 24A446) */
typedef struct Tb376fcPwrUsbHvcEntry {
    uint32_t index;
    uint32_t maxVoltageMv;
    uint32_t maxCurrentMa;
} Tb376fcPwrUsbHvcEntry;

/* Read-only session lifetime telemetry tracker (LifetimeData verified 24A446) */
typedef struct Tb376fcPwrLifetimeState {
    bool     initialized;
    bool     hasTemp;
    uint32_t cycleCountLastQmax;
    int32_t  maxTempDeciDegC;
    int32_t  minTempDeciDegC;
    int32_t  avgTempDeciDegC;
    uint32_t tempSamples;
    int64_t  tempSumDeciDegC;
    uint32_t maxPackVoltageMv;
    uint32_t minPackVoltageMv;
    uint32_t maxChargeCurrentMa;
    int32_t  maxDischargeCurrentMa;
    uint32_t maxFccMah;
    uint32_t minFccMah;
    uint64_t operatingMsAccum;
    uint32_t totalOperatingTimeMin;
} Tb376fcPwrLifetimeState;

/* Host-testable mirror of published iPadOS 27 IOPMPowerSource registry keys */
typedef struct Tb376fcPwrIopmPropertyModel {
    bool     externalConnected;
    bool     externalChargeCapable;
    bool     isCharging;
    bool     fullyCharged;
    bool     hasAdapterDetails;
    bool     hasRawAdapterDetails;
    bool     hasBestAdapterIndex;
    int32_t  bestAdapterIndex;
    int32_t  adapterInfo;
    int32_t  adapterFamilyCode;
    uint32_t adapterId;
    uint32_t adapterWatts;
    uint32_t adapterVoltageMv;
    uint32_t adapterCurrentMa;
    uint32_t adapterPowerTier;
    int32_t  usbHvcIndex;
    uint32_t usbHvcCount;
    Tb376fcPwrUsbHvcEntry usbHvcMenu[TB376FC_PWR_USB_HVC_MAX_ENTRIES];
    bool     adapterIsWireless;
    bool     adapterSharedSource;
    bool     adapterFastCharge;
    uint32_t chargerChargingCurrentMa;
    uint32_t chargerChargingVoltageMv;
    uint32_t chargerNotChargingReason;
    uint32_t chargerSlowChargingReason;
    uint32_t chargerLimitEn;
    uint32_t chargerLimitStartPct;
    uint32_t chargerLimitEndPct;
    uint32_t chargerPumpPresent;
    uint32_t stateOfChargePct;
    uint32_t avgTimeToEmptyMin;
    uint32_t avgTimeToFullMin;
    uint32_t designCycleCount9C;
    uint32_t batteryDataDesignCapacityMah;
    uint32_t batteryDataCycleCount;
    uint32_t batteryDataManufactureDate;
    uint32_t batteryDataDateOfFirstUse;
    uint32_t batteryDataChemId;
    uint32_t batteryDataCellVoltageMv;
    uint32_t batteryDataQmaxMah;
    uint32_t batteryHealthMaxCapacityPct;
    uint32_t batteryHealthServiceOption;
    uint32_t batteryHealthServiceFlags;
    Tb376fcPwrLifetimeState lifetime;
    char     adapterDescription[24];
    char     adapterName[32];
    char     adapterManufacturer[24];
    char     adapterSerial[24];
    char     batterySerial[24];
    char     batteryHealth[24];
} Tb376fcPwrIopmPropertyModel;

typedef struct Tb376fcPwrProbeReport {
    int status;
    Tb376fcPwrSpmiSample spmi;
    Tb376fcPwrTsensSample tsens;
    Tb376fcPwrResolvedStatus resolved;
    uint32_t readonlyViolationCount;
} Tb376fcPwrProbeReport;

typedef int (*Tb376fcPwrGlinkSendFn)(void *ctx, const void *msg, uint32_t msgBytes);

/* ============================================================================
 * 5. Public C API (SPMI Telemetry + Firewall / Adapter / Standby Ring)
 * ============================================================================ */
bool tb376fc_pwr_is_forbidden_phys_range(uint64_t physAddr, uint64_t byteLen);

int tb376fc_pwr_spmi_configure_layout(uint32_t hwVersion, Tb376fcPwrSpmiArbiter *arb);
int tb376fc_pwr_spmi_find_apid(
    const Tb376fcPwrSpmiOps *ops,
    const Tb376fcPwrSpmiArbiter *arb,
    uint16_t targetPpid,
    int32_t *outApid);
uint32_t tb376fc_pwr_spmi_build_observer_cmd(uint8_t regOff);
int tb376fc_pwr_spmi_validate_observer_cmd(uint32_t cmdVal);
int tb376fc_pwr_spmi_observer_read_byte(
    const Tb376fcPwrSpmiOps *ops,
    Tb376fcPwrSpmiArbiter *arb,
    uint32_t apid,
    uint8_t regOff,
    uint8_t *outByte);

int tb376fc_pwr_decode_bcl_vbat_uv(uint8_t digMajor, uint8_t loByte, uint8_t hiByte, uint32_t *outUv);
int tb376fc_pwr_decode_qbg_vbat_uv(uint8_t loByte, uint8_t hiByte, uint32_t *outUv);
int tb376fc_pwr_decode_qbg_ibat_ma(uint8_t loByte, uint8_t hiByte, int32_t *outMa);
int tb376fc_pwr_decode_adc5_volt_uv(
    uint8_t loByte,
    uint8_t hiByte,
    uint32_t prescaleNum,
    uint32_t prescaleDen,
    uint32_t *outUv);

int tb376fc_pwr_spmi_init(const Tb376fcPwrSpmiOps *ops, Tb376fcPwrSpmiArbiter *arb);
int tb376fc_pwr_spmi_sample_ro(
    const Tb376fcPwrSpmiOps *ops,
    Tb376fcPwrSpmiArbiter *arb,
    Tb376fcPwrSpmiSample *outSample);

int tb376fc_pwr_tsens_decode_sn_status(uint32_t rawReg, int32_t *outDeciDegC);
int tb376fc_pwr_tsens_sample_ro(const Tb376fcPwrTsensOps *ops, Tb376fcPwrTsensSample *outSample);

/* Structural GLINK TX Firewall (100% RO default; bounded opt-in allowlist) */
void tb376fc_pwr_firewall_policy_init_ro(Tb376fcPwrFirewallPolicy *policy);
int tb376fc_pwr_firewall_validate_tx(
    const Tb376fcPwrFirewallPolicy *policy,
    uint32_t opcode,
    uint32_t propertyId,
    uint32_t value);
int tb376fc_pwr_firewall_validate_packet(
    const Tb376fcPwrFirewallPolicy *policy,
    const void *pkt,
    size_t pktBytes);
int tb376fc_pwr_battmgr_build_set_guarded(
    const Tb376fcPwrFirewallPolicy *policy,
    uint32_t opcode,
    uint32_t batteryOrPortId,
    uint32_t propertyId,
    uint32_t value,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outBytes);
uint32_t tb376fc_pwr_thermal_limit_ua_for_temp(int32_t maxTempDeciDegC, uint32_t adspLimMaxUa);

/* S2Idle Unplugged ADSP GLINK Poll Cadence Policy */
void tb376fc_pwr_poll_policy_init(
    Tb376fcPwrPollPolicyState *st,
    uint32_t basePollMs,
    bool standbyLogEnabled);
bool tb376fc_pwr_poll_policy_set_s2idle(
    Tb376fcPwrPollPolicyState *st,
    bool s2idleSleep);
bool tb376fc_pwr_poll_policy_note_usb(
    Tb376fcPwrPollPolicyState *st,
    bool usbOnline);
void tb376fc_pwr_poll_policy_note_usb_edge(
    Tb376fcPwrPollPolicyState *st);
uint32_t tb376fc_pwr_poll_policy_next_interval_ms(
    Tb376fcPwrPollPolicyState *st);

/* Phase 2 Opt-In Bounded Charge Control Planner & Executor (tb376fc-chg-ctrl=1 only) */
void tb376fc_pwr_chg_ctrl_init_ro(Tb376fcPwrChgCtrlState *ctrl);
int tb376fc_pwr_chg_ctrl_configure(
    Tb376fcPwrChgCtrlState *ctrl,
    bool enabled,
    uint32_t limitEndPct);
void tb376fc_pwr_chg_ctrl_reset_applied(Tb376fcPwrChgCtrlState *ctrl);
bool tb376fc_pwr_chg_ctrl_is_vote_applied(
    const Tb376fcPwrChgCtrlState *ctrl,
    uint32_t opcode,
    uint32_t propertyId,
    uint32_t value);
uint32_t tb376fc_pwr_chg_ctrl_plan_steps(
    const Tb376fcPwrChgCtrlState *ctrl,
    const Tb376fcPwrFirewallPolicy *policy,
    const Tb376fcPwrBattmgrState *battmgr,
    const Tb376fcPwrTsensSample *tsens,
    bool parked,
    Tb376fcPwrChgCtrlStep *outSteps,
    uint32_t maxSteps);
int tb376fc_pwr_chg_ctrl_send_one(
    const Tb376fcPwrFirewallPolicy *policy,
    uint32_t opcode,
    uint32_t propertyId,
    uint32_t value,
    Tb376fcPwrGlinkSendFn sendFn,
    void *sendCtx);
int tb376fc_pwr_chg_ctrl_execute(
    Tb376fcPwrChgCtrlState *ctrl,
    Tb376fcPwrFirewallPolicy *policy,
    const Tb376fcPwrBattmgrState *battmgr,
    const Tb376fcPwrTsensSample *tsens,
    bool parked,
    Tb376fcPwrGlinkSendFn sendFn,
    void *sendCtx,
    uint32_t *outSentCount);

void tb376fc_pwr_battmgr_init(Tb376fcPwrBattmgrState *state);
bool tb376fc_pwr_battmgr_is_boot_sentinel(
    const Tb376fcPwrBattmgrState *battmgr,
    const Tb376fcPwrSpmiSample *spmi);
bool tb376fc_pwr_battmgr_notify_needs_refresh(uint32_t notifyCode);
int tb376fc_pwr_battmgr_build_query(
    uint32_t opcode,
    uint32_t batteryOrPortId,
    uint32_t propertyId,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outBytes);
int tb376fc_pwr_battmgr_decode_packet(
    Tb376fcPwrBattmgrState *state,
    const void *pkt,
    size_t pktBytes);

uint32_t tb376fc_pwr_ocv_uv_to_soc_pct(uint32_t vbatUv);
uint32_t tb376fc_pwr_ir_compensate_vbat_uv(uint32_t vbatUv, int32_t ibatMa, uint32_t rIntMohm);
void tb376fc_pwr_soc_filter_init(Tb376fcPwrSocFilter *filter, uint32_t rIntMohm);
uint32_t tb376fc_pwr_soc_filter_update(
    Tb376fcPwrSocFilter *filter,
    Tb376fcPwrTelemetrySource source,
    uint32_t rawVbatUv,
    bool ibatValid,
    int32_t ibatMa,
    bool externalConnected,
    bool adspSocValid,
    uint32_t adspSocPct,
    uint32_t elapsedMs);
const char *tb376fc_pwr_health_to_string(uint32_t healthCode);
int tb376fc_pwr_resolve_snapshot(
    const Tb376fcPwrSpmiSample *spmi,
    const Tb376fcPwrTsensSample *tsens,
    const Tb376fcPwrBattmgrState *battmgr,
    uint32_t bootVoltageMv,
    Tb376fcPwrResolvedStatus *outResolved);
int tb376fc_pwr_resolve_snapshot_filtered(
    const Tb376fcPwrSpmiSample *spmi,
    const Tb376fcPwrTsensSample *tsens,
    const Tb376fcPwrBattmgrState *battmgr,
    uint32_t bootVoltageMv,
    uint32_t elapsedMs,
    Tb376fcPwrSocFilter *filter,
    Tb376fcPwrResolvedStatus *outResolved);
void tb376fc_pwr_lifetime_init(Tb376fcPwrLifetimeState *lt);
void tb376fc_pwr_lifetime_update(
    Tb376fcPwrLifetimeState *lt,
    const Tb376fcPwrResolvedStatus *st,
    uint32_t elapsedMs);
uint32_t tb376fc_pwr_adapter_power_tier(uint32_t adapterWatts, bool externalConnected);
int tb376fc_pwr_build_iopm_model(
    const Tb376fcPwrResolvedStatus *resolved,
    Tb376fcPwrIopmPropertyModel *outModel);
int tb376fc_pwr_build_iopm_model_ex(
    const Tb376fcPwrResolvedStatus *resolved,
    const Tb376fcPwrLifetimeState *lifetime,
    Tb376fcPwrIopmPropertyModel *outModel);

int tb376fc_pwr_run_probe_ro(
    const Tb376fcPwrSpmiOps *spmiOps,
    const Tb376fcPwrTsensOps *tsensOps,
    Tb376fcPwrProbeReport *outReport);

/* GLINK drain early-stop policy: determine whether the bounded 40 ms GLINK reply drain loop may exit early on an
 * empty 5 ms slice. Keep draining across the full 40 ms window on the initial GLINK burst
 * (glinkPollCycles <= 1) or while USB is online before kFastUsbProps (USB_VOLT_NOW and
 * USB_CURR_MAX/ICL) arrive, eliminating the transient 0W/1W initial adapter publish while
 * keeping steady-state and unplugged S2Idle early-break latency untouched. */
static inline bool tb376fc_pwr_glink_drain_can_stop_early(
    uint32_t glinkPollCycles,
    uint32_t sentCnt,
    uint32_t gotOk,
    uint32_t sliceGot,
    bool usbOnline,
    bool hasUsbVoltNow,
    bool hasUsbCurrentCap) {
    if (sentCnt > 0U && gotOk >= sentCnt) {
        return true;
    }
    if (sliceGot != 0U || gotOk < 8U) {
        return false;
    }
    if (glinkPollCycles <= 1U) {
        return false;
    }
    if (usbOnline && (!hasUsbVoltNow || !hasUsbCurrentCap)) {
        return false;
    }
    return true;
}

/* IOPMPowerSource::updateStatus() publish coalescing policy:
 * While awake, SmartBattery polls every 2 s to keep lock-free atomic telemetry
 * (tb376fc_pwr_last_* + tb376fc_pwr_update_count) and session lifetime min/max
 * accumulators fresh. Rebuilding the ~55-object OSDictionary tree and firing
 * IOPMPowerSource::updateStatus() -> kIOPMMessageBatteryStatusHasChanged on every
 * 2 s poll wakes all userspace power daemons even when only mV/mA jittered.
 * Publish immediately on initial boot, any state/SoC/USB/adapter/health/charge-limit
 * change, or >= 1.0 degC battery temp shift; otherwise coalesce to a 30 s awake /
 * 60 s S2Idle heartbeat. */
#define TB376FC_PWR_IOPM_PUBLISH_AWAKE_MS       UINT32_C(30000)
#define TB376FC_PWR_IOPM_PUBLISH_S2IDLE_MS      UINT32_C(60000)
#define TB376FC_PWR_IOPM_TEMP_DELTA_CENTI_C     INT32_C(100)

typedef struct Tb376fcPwrPublishState {
    bool     hasPublished;
    uint64_t lastPublishMs;
    uint32_t lastSource;
    uint32_t lastCapacityPct;
    uint32_t lastAdapterWatts;
    uint32_t lastAdapterId;
    int32_t  lastAdapterFamilyCode;
    uint32_t lastHealthCode;
    uint32_t lastNotChargingReason;
    uint32_t lastSlowChargingReason;
    uint32_t lastChargeLimitEn;
    uint32_t lastChargeLimitStartPct;
    uint32_t lastChargeLimitEndPct;
    int32_t  lastTempCentiDegC;
    bool     lastExternalConnected;
    bool     lastExternalChargeCapable;
    bool     lastIsCharging;
    bool     lastFullyCharged;
    bool     lastAtWarnLevel;
    bool     lastAtCriticalLevel;
    bool     lastFastCharge;
    bool     lastTempValid;
    bool     lastChargeLimitValid;
    uint32_t publishCount;
    uint32_t coalescedCount;
} Tb376fcPwrPublishState;

static inline void tb376fc_pwr_publish_state_init(Tb376fcPwrPublishState *ps) {
    if (!ps) {
        return;
    }
    ps->hasPublished = false;
    ps->lastPublishMs = 0ULL;
    ps->lastSource = 0U;
    ps->lastCapacityPct = 0U;
    ps->lastAdapterWatts = 0U;
    ps->lastAdapterId = 0U;
    ps->lastAdapterFamilyCode = 0;
    ps->lastHealthCode = 0U;
    ps->lastNotChargingReason = 0U;
    ps->lastSlowChargingReason = 0U;
    ps->lastChargeLimitEn = 0U;
    ps->lastChargeLimitStartPct = 0U;
    ps->lastChargeLimitEndPct = 0U;
    ps->lastTempCentiDegC = 0;
    ps->lastExternalConnected = false;
    ps->lastExternalChargeCapable = false;
    ps->lastIsCharging = false;
    ps->lastFullyCharged = false;
    ps->lastAtWarnLevel = false;
    ps->lastAtCriticalLevel = false;
    ps->lastFastCharge = false;
    ps->lastTempValid = false;
    ps->lastChargeLimitValid = false;
    ps->publishCount = 0U;
    ps->coalescedCount = 0U;
}

static inline bool tb376fc_pwr_should_publish_iopm(
    const Tb376fcPwrPublishState *ps,
    const Tb376fcPwrResolvedStatus *st,
    uint64_t nowMs,
    bool s2idleParked) {
    if (!ps || !st || !ps->hasPublished) {
        return true;
    }
    if ((uint32_t)st->source != ps->lastSource ||
        st->currentCapacityPct != ps->lastCapacityPct ||
        st->externalConnected != ps->lastExternalConnected ||
        st->externalChargeCapable != ps->lastExternalChargeCapable ||
        st->isCharging != ps->lastIsCharging ||
        st->fullyCharged != ps->lastFullyCharged ||
        st->atWarnLevel != ps->lastAtWarnLevel ||
        st->atCriticalLevel != ps->lastAtCriticalLevel ||
        st->adapterWatts != ps->lastAdapterWatts ||
        st->adapterId != ps->lastAdapterId ||
        st->adapterFamilyCode != ps->lastAdapterFamilyCode ||
        st->fastCharge != ps->lastFastCharge ||
        st->batteryHealthCode != ps->lastHealthCode ||
        st->notChargingReason != ps->lastNotChargingReason ||
        st->slowChargingReason != ps->lastSlowChargingReason ||
        st->chargeLimitValid != ps->lastChargeLimitValid ||
        st->temperatureValid != ps->lastTempValid) {
        return true;
    }
    if (st->chargeLimitValid &&
        (st->chargeLimitEn != ps->lastChargeLimitEn ||
         st->chargeLimitStartPct != ps->lastChargeLimitStartPct ||
         st->chargeLimitEndPct != ps->lastChargeLimitEndPct)) {
        return true;
    }
    if (st->temperatureValid) {
        const int64_t dTemp =
            (int64_t)st->temperatureCentiDegC - (int64_t)ps->lastTempCentiDegC;
        const int64_t absTemp = (dTemp < 0) ? -dTemp : dTemp;
        if (absTemp >= (int64_t)TB376FC_PWR_IOPM_TEMP_DELTA_CENTI_C) {
            return true;
        }
    }
    const uint64_t periodMs = s2idleParked
        ? (uint64_t)TB376FC_PWR_IOPM_PUBLISH_S2IDLE_MS
        : (uint64_t)TB376FC_PWR_IOPM_PUBLISH_AWAKE_MS;
    if (nowMs < ps->lastPublishMs || (nowMs - ps->lastPublishMs) >= periodMs) {
        return true;
    }
    return false;
}

static inline void tb376fc_pwr_publish_state_commit(
    Tb376fcPwrPublishState *ps,
    const Tb376fcPwrResolvedStatus *st,
    uint64_t nowMs) {
    if (!ps || !st) {
        return;
    }
    ps->hasPublished = true;
    ps->lastPublishMs = nowMs;
    ps->lastSource = (uint32_t)st->source;
    ps->lastCapacityPct = st->currentCapacityPct;
    ps->lastAdapterWatts = st->adapterWatts;
    ps->lastAdapterId = st->adapterId;
    ps->lastAdapterFamilyCode = st->adapterFamilyCode;
    ps->lastHealthCode = st->batteryHealthCode;
    ps->lastNotChargingReason = st->notChargingReason;
    ps->lastSlowChargingReason = st->slowChargingReason;
    ps->lastChargeLimitEn = st->chargeLimitEn;
    ps->lastChargeLimitStartPct = st->chargeLimitStartPct;
    ps->lastChargeLimitEndPct = st->chargeLimitEndPct;
    ps->lastTempCentiDegC = st->temperatureCentiDegC;
    ps->lastExternalConnected = st->externalConnected;
    ps->lastExternalChargeCapable = st->externalChargeCapable;
    ps->lastIsCharging = st->isCharging;
    ps->lastFullyCharged = st->fullyCharged;
    ps->lastAtWarnLevel = st->atWarnLevel;
    ps->lastAtCriticalLevel = st->atCriticalLevel;
    ps->lastFastCharge = st->fastCharge;
    ps->lastTempValid = st->temperatureValid;
    ps->lastChargeLimitValid = st->chargeLimitValid;
    ps->publishCount += 1U;
}

/* Resolve standby tier from explicit tb376fc-standby-tier (preferred) or
 * tb376fc-a1-tier fallback, normalizing stage-3 sub-tiers (31/32 -> 3) and
 * clamping values above 4 to 4. */
static inline uint32_t tb376fc_pwr_resolve_standby_tier(
    bool hasStandbyTier,
    uint32_t standbyTierVal,
    bool hasA1Tier,
    uint32_t a1TierVal) {
    uint32_t raw = 0U;
    if (hasStandbyTier) {
        raw = standbyTierVal;
    } else if (hasA1Tier) {
        raw = a1TierVal;
    } else {
        return 0U;
    }
    if (raw == 31U || raw == 32U) {
        return 3U;
    }
    return (raw <= 4U) ? raw : 4U;
}

/* Kernel / Runtime Entrypoints & Pluggable ADSP pmic_glink Feed */
void tb376fc_pwr_probe(void);
void tb376fc_pwr_start(void);
int tb376fc_pwr_feed_glink_rx(const void *pkt, size_t pktBytes);
void tb376fc_pwr_set_glink_online(bool online, Tb376fcPwrGlinkSendFn sendFn, void *sendCtx);
bool tb376fc_pwr_is_active(void);

#ifdef __cplusplus
} /* extern "C" */

/* C++17 Compile-Time Structural Firewall Template */
template <uint32_t Opcode, uint32_t PropId>
struct Tb376fcPwrCompileTimeFirewall {
    static constexpr bool kForbidden = TB376FC_PWR_IS_HARD_FORBIDDEN_TX(Opcode, PropId);
    static constexpr bool kReadOnlyGet = TB376FC_PWR_IS_RO_GET_OP(Opcode);
    static_assert(!kForbidden,
                  "Compile-time firewall: forbidden PMIC_GLINK write opcode/property");
};
#endif

#endif /* TB376FC_SMART_BATTERY_H */
