/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735 / TUNAP)
 * Lenovo Xiaoxin Pad Pro 13 (TB376FC / SM8735P) — RTC, Backlight & S2Idle Driver:
 *   1. Non-Destructive PMK8550 SPMI RTC + 24A446 IORTC Subclass (0 SPMI HW writes ever)
 *   2. CSOT NT36536 Dual-DSI 12-Bit MIPI DCS 0x51 Backlight & Perceptual Smooth Ramp
 *   3. Safe S2Idle & Hall-Folio Quiesce Coordinator (USB debug/NCM kept alive; 0 PSCI off)
 *
 * Strictly freestanding C11 (-std=c11 -pedantic) & C++17 compatible, -mgeneral-regs-only (0 FP/SIMD).
 */

#ifndef TB376FC_RTC_BACKLIGHT_S2IDLE_H
#define TB376FC_RTC_BACKLIGHT_S2IDLE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Status and error codes */
enum {
    TB376FC_RTC_OK                  = 0,
    TB376FC_RTC_ERR_BAD_ARG         = -1,
    TB376FC_RTC_ERR_DISABLED        = -2,
    TB376FC_RTC_ERR_READ_ONLY       = -3,
    TB376FC_RTC_ERR_FORBIDDEN_PA    = -4,
    TB376FC_RTC_ERR_CLOCKS_OFF      = -5,
    TB376FC_RTC_ERR_HW_ABSENT       = -6,
    TB376FC_RTC_ERR_UNSTABLE        = -7,
    TB376FC_RTC_ERR_BUSY            = -8,
    TB376FC_RTC_ERR_TIMEOUT         = -9,
    TB376FC_RTC_ERR_OUT_OF_RANGE    = -10,
    TB376FC_RTC_ERR_IO              = -11,
    TB376FC_RTC_ERR_SMMU_STAGE1     = -12
};

/* Boot-arg operating modes (fail-closed OFF default; PROBE_RO overrides all active flags) */
enum {
    TB376FC_RTC_BL_MODE_OFF      = 0,
    TB376FC_RTC_BL_MODE_PROBE_RO = 1,
    TB376FC_RTC_BL_MODE_ACTIVE   = 2
};

typedef struct Tb376fcRtcBlBootConfig {
    int      topMode;          /* TB376FC_RTC_BL_MODE_* */
    uint8_t  rtcEnabled;       /* 1 if tb376fc-rtc=1 and not PROBE_RO (still 0 HW writes!) */
    uint8_t  backlightEnabled; /* 1 ONLY if tb376fc-backlight=1 and not PROBE_RO */
    uint8_t  s2idleEnabled;    /* 1 if tb376fc-s2idle=1 and not PROBE_RO */
    uint8_t  probeReadOnly;    /* 1 if tb376fc-rtc-bl-probe=1 */
} Tb376fcRtcBlBootConfig;

/* Architectural constants & forbidden SM8735 physical windows */
#define TB376FC_RTC_CNTFRQ_HZ                19200000ULL
#define TB376FC_RTC_DEFAULT_FLOOR_SEC        1767225600ULL /* 2026-01-01T00:00:00Z floor */

#define TB376FC_RTC_FORBIDDEN_TLMM_GAP_BASE  0x0f000000ULL
#define TB376FC_RTC_FORBIDDEN_TLMM_GAP_SIZE  0x00100000ULL
#define TB376FC_RTC_FORBIDDEN_RDUMP_BASE     0xfc800000ULL
#define TB376FC_RTC_FORBIDDEN_RDUMP_SIZE     0x00800000ULL
#define TB376FC_RTC_FORBIDDEN_SPLASH_END     0xff400000ULL
#define TB376FC_RTC_FORBIDDEN_HIGH_BASE      0x9f4110000ULL
#define TB376FC_RTC_FORBIDDEN_HIGH_END       0xa00000000ULL

/* ========================================================================== *
 * 1. PMK8550 SPMI Read-Only RTC Constants & State (0 SPMI HW Writes Ever)
 * ========================================================================== */

#define TB376FC_RTC_SPMI_CORE_PHYS           0x0c400000ULL
#define TB376FC_RTC_SPMI_CORE_SIZE           0x00003000ULL
#define TB376FC_RTC_SPMI_OBSRVR_PHYS         0x0c440000ULL
#define TB376FC_RTC_SPMI_OBSRVR_SIZE         0x00080000ULL
/* Forbidden mutating SPMI apertures */
#define TB376FC_RTC_SPMI_CNFG_PHYS           0x0c42d000ULL
#define TB376FC_RTC_SPMI_CNFG_SIZE           0x00004000ULL
#define TB376FC_RTC_SPMI_INTR_PHYS           0x0c4c0000ULL
#define TB376FC_RTC_SPMI_INTR_SIZE           0x00010000ULL
#define TB376FC_RTC_SPMI_CHNLS_PHYS          0x0c500000ULL
#define TB376FC_RTC_SPMI_CHNLS_SIZE          0x00400000ULL

#define TB376FC_RTC_SPMI_V7_MIN              0x70000000U
#define TB376FC_RTC_SPMI_V7_MAX_EXCL         0x80000000U
#define TB376FC_RTC_SPMI_V7_APID_MAP         0x2000U
#define TB376FC_RTC_SPMI_V7_MAX_APIDS        1024U
#define TB376FC_RTC_SPMI_V7_OBS_STRIDE       0x20U

#define TB376FC_RTC_SPMI_CMD_OFF             0x00U
#define TB376FC_RTC_SPMI_STATUS_OFF          0x08U
#define TB376FC_RTC_SPMI_RDATA0_OFF          0x18U
#define TB376FC_RTC_SPMI_OP_EXT_READL        1U

/* PMK8550 (SID=0) RTC peripheral PPIDs & register offsets */
#define TB376FC_RTC_PPID_PMK8550_DTS         0x0061U /* running.dts: rtc@6100 */
#define TB376FC_RTC_PPID_PMK8550_LEGACY      0x0060U /* legacy rtc@6000       */
#define TB376FC_RTC_REG_PERPH_TYPE           0x04U
#define TB376FC_RTC_REG_PERPH_SUBTYPE        0x05U
#define TB376FC_RTC_REG_EN_CTL1              0x46U
#define TB376FC_RTC_REG_RDATA0               0x48U
#define TB376FC_RTC_REG_RDATA1               0x49U
#define TB376FC_RTC_REG_RDATA2               0x4AU
#define TB376FC_RTC_REG_RDATA3               0x4BU

#define TB376FC_RTC_PERPH_TYPE_EXPECTED      0x09U
#define TB376FC_RTC_EN_BIT                   0x80U
#define TB376FC_RTC_MAX_RIPPLE_RETRIES       8U

typedef struct Tb376fcRtcSpmiRoOps {
    void *ctx;
    int (*coreRead32)(void *ctx, uint32_t coreOff, uint32_t *outVal);
    int (*obsRead32)(void *ctx, uint32_t obsOff, uint32_t *outVal);
    /* Observer CMD trigger ONLY accepts OP_EXT_READL (1); never writes PMIC registers */
    int (*obsTriggerReadCmd32)(void *ctx, uint32_t obsOff, uint32_t cmdVal);
    uint64_t (*readCntvct)(void *ctx);
} Tb376fcRtcSpmiRoOps;

typedef struct Tb376fcRtcState {
    uint8_t  initialized;
    uint8_t  hwAnchored;
    uint16_t resolvedPpid;
    int32_t  resolvedApid;
    uint8_t  perphType;
    uint8_t  perphSubtype;
    uint8_t  rtcEnCtl;
    uint8_t  reserved0;
    uint32_t anchorHwSeconds;
    uint64_t anchorCntvct;
    uint64_t floorUtcSeconds;
    int64_t  swOffsetSeconds;     /* Signed software delta set by setUTCTimeOfDay (0 HW writes!) */
    int64_t  monotonicOffsetUsec; /* IORTC get/setMonotonicClockOffset */
    uint32_t rippleRetryCount;
    uint32_t spmiReadCount;
    uint32_t spmiWriteCount;      /* Invariant: ALWAYS 0 */
} Tb376fcRtcState;

/* ========================================================================== *
 * 2. CSOT NT36536 Dual-DSI 12-Bit MIPI DCS 0x51 Backlight & Ramp (tb376fc_bl_*)
 * ========================================================================== */

#define TB376FC_BL_DISPCC_PHYS               0x0af00000ULL
#define TB376FC_BL_DISPCC_SIZE               0x00020000ULL
#define TB376FC_BL_DISPCC_MDP_CBCR           0x08010U
#define TB376FC_BL_DISPCC_AHB_CBCR           0x080b0U
#define TB376FC_BL_DISPCC_CORE_GDSCR         0x09000U
#define TB376FC_BL_GDSCR_PWR_ON              0x80000000U
#define TB376FC_BL_CBCR_CLK_OFF              0x80000000U

#define TB376FC_BL_DSI0_PHYS                 0x0ae94000ULL
#define TB376FC_BL_DSI1_PHYS                 0x0ae96000ULL
#define TB376FC_BL_DSI_SIZE                  0x00001000ULL

/* SM8735 apps_smmu@15000000 RO preflight (Display SID 0x800 / Context Bank 2) */
#define TB376FC_BL_APPS_SMMU_PHYS            0x15000000ULL
#define TB376FC_BL_APPS_SMMU_SIZE            0x00100000ULL
#define TB376FC_BL_DISP_SMMU_UNSEC_SID       0x00000800U
#define TB376FC_BL_SMMU_DEFAULT_DISP_BANK    2U
#define TB376FC_BL_SMMU_GR0_SCR0             0x000U
#define TB376FC_BL_SMMU_GR0_IDR0             0x020U
#define TB376FC_BL_SMMU_GR0_IDR1             0x024U
#define TB376FC_BL_SMMU_GR0_SMR_BASE         0x800U
#define TB376FC_BL_SMMU_GR0_S2CR_BASE        0xC00U
#define TB376FC_BL_SMMU_CB_SCTLR_OFF         0x000U
#define TB376FC_BL_SMMU_CB_SCTLR_M           (1U << 0)

/* Qualcomm dsi-ctrl-hw-v2.9 register offsets (+0x004 shifted dsi_6g layout) */
#define TB376FC_BL_DSI_HW_VERSION            0x000U
#define TB376FC_BL_DSI_CTRL                  0x004U
#define TB376FC_BL_DSI_STATUS                0x008U
#define TB376FC_BL_DSI_FIFO_STATUS           0x00CU
#define TB376FC_BL_DSI_CMD_DMA_CTRL          0x040U
#define TB376FC_BL_DSI_DMA_BASE              0x04CU
#define TB376FC_BL_DSI_DMA_LEN               0x050U
#define TB376FC_BL_DSI_CMD_DMA_SW_TRIGGER    0x090U
#define TB376FC_BL_DSI_INT_CTRL              0x110U
#define TB376FC_BL_DSI_CLK_CTRL              0x11CU

#define TB376FC_BL_DSI_CTRL_EN               (1U << 0)
#define TB376FC_BL_DSI_CTRL_CMD_EN           (1U << 2)
#define TB376FC_BL_DSI_STATUS_CMD_BUSY_MASK  0x00000003U /* CMD_ENGINE_BUSY | CMD_DMA_BUSY */
#define TB376FC_BL_DSI_DMA_LP_MODE_BIT       (1U << 26)
#define TB376FC_BL_DSI_DMA_EMBEDDED_BIT      (1U << 28)
#define TB376FC_BL_DSI_INT_CMD_DMA_DONE      (1U << 0)

/* NT36536 12-bit DBV safety bounds */
#define TB376FC_BL_DBV_BLANKED               0x0000U
#define TB376FC_BL_DBV_MIN_UNBLANKED         0x0020U /* Never allow pitch-black unblanked desktop! */
#define TB376FC_BL_DBV_DIM_DEFAULT           0x0060U
#define TB376FC_BL_DBV_DEFAULT_DESKTOP       0x055CU /* ~160 nits indoor comfort */
#define TB376FC_BL_DBV_MAX                   0x0FFFU /* 4095 (12-bit max) */

#define TB376FC_BL_MIN_MILLINITS             2000U
#define TB376FC_BL_MAX_SDR_MILLINITS         600000U
#define TB376FC_BL_PEAK_HDR_MILLINITS        800000U

#define TB376FC_MIPI_DT_DCS_SHORT_WRITE_1    0x15U
#define TB376FC_MIPI_DT_DCS_LONG_WRITE       0x39U
#define TB376FC_MIPI_DCS_SET_BRIGHTNESS      0x51U

typedef struct Tb376fcBlDsiHwOps {
    void *ctx;
    int (*read32)(void *ctx, uint64_t physAddr, uint32_t *outVal);
    int (*write32)(void *ctx, uint64_t physAddr, uint32_t val); /* NULL in PROBE_RO mode */
    int (*stageCmdDmaBuf)(void *ctx, uint32_t ctrlIdx, const uint8_t pkt8[8], uint32_t *outDmaIova);
} Tb376fcBlDsiHwOps;

typedef struct Tb376fcBlDcsPacket {
    uint8_t  wireHeader[4];   /* [DI, WC_LO/P0, WC_HI/P1, HammingECC] */
    uint8_t  wirePayload[3];  /* [0x51, DBV[11:8], DBV[7:0]] for Long Write */
    uint8_t  payloadLen;      /* 3 for 0x39 Long Write, 0 for 0x15 Short Write */
    uint16_t wireCrc16;       /* MIPI CRC-16-CCITT (reflected 0x8408) over wirePayload */
    uint16_t dbv12;           /* Effective 12-bit DBV */
    uint8_t  qcomDmaBytes[8]; /* 8-byte aligned Qualcomm dsi_6g CMD_MODE_DMA descriptor */
} Tb376fcBlDcsPacket;

typedef struct Tb376fcBacklightRamp {
    uint8_t  initialized;
    uint8_t  blanked;
    uint16_t currentDbv;
    uint16_t targetDbv;
    uint16_t savedUserDbv;
    uint16_t maxStepPerTick;
    uint16_t reserved;
    uint32_t dsiTxCount;
    uint32_t gdscAbortCount;
    uint32_t busyAbortCount;
    uint32_t smmuAbortCount;
} Tb376fcBacklightRamp;

/* ========================================================================== *
 * 3. Safe S2Idle & Hall-Folio Quiesce Coordinator (tb376fc_s2idle_*)
 * ========================================================================== */

enum {
    TB376FC_S2IDLE_STATE_ACTIVE          = 0,
    TB376FC_S2IDLE_STATE_DIMMED          = 1,
    TB376FC_S2IDLE_STATE_DISPLAY_BLANKED = 2,
    TB376FC_S2IDLE_STATE_QUIESCED        = 3,
    TB376FC_S2IDLE_STATE_WAKING          = 4
};

enum {
    TB376FC_S2IDLE_GPU_OPP_QUIESCED = 1U, /* 264 MHz floor (Adreno 825 OPP 1) */
    TB376FC_S2IDLE_GPU_OPP_ACTIVE   = 4U  /* 644 MHz SVS_L1 desktop default */
};

typedef struct Tb376fcS2IdleConfig {
    uint32_t dimTimeoutMs;
    uint32_t blankTimeoutMs;
    uint32_t quiesceSettleMs;
    uint16_t dimDbv;
    uint16_t activeRefreshHz;  /* 144 Hz */
    uint16_t idleRefreshHz;    /* 60 Hz  */
    uint8_t  activeGpuOpp;     /* 4 (644 MHz) */
    uint8_t  quiescedGpuOpp;   /* 1 (264 MHz) */
} Tb376fcS2IdleConfig;

typedef struct Tb376fcS2IdlePolicyOut {
    int      state;
    uint8_t  displayBlanked;
    uint8_t  usbDebugKeepAlive;     /* Invariant: ALWAYS 1 */
    uint8_t  psciSystemOffAllowed;  /* Invariant: ALWAYS 0 */
    uint8_t  cxCollapseAllowed;     /* Invariant: ALWAYS 0 */
    uint16_t targetDbv;
    uint16_t currentDbv;
    uint16_t targetRefreshHz;
    uint8_t  gpuOppHint;
    uint8_t  stateChanged;
} Tb376fcS2IdlePolicyOut;

typedef struct Tb376fcS2IdleCoordinator {
    uint8_t              initialized;
    uint8_t              hallClosed;
    uint16_t             reserved0;
    int                  state;
    Tb376fcS2IdleConfig  cfg;
    Tb376fcBacklightRamp ramp;
    uint64_t             lastActivityMs;
    uint64_t             blankedSinceMs;
    uint32_t             quiesceCount;
    uint32_t             wakeCount;
} Tb376fcS2IdleCoordinator;

/* Observable telemetry globals (strictly disjoint from Tb376fcDpuDisplay symbols) */
extern volatile uint32_t tb376fc_rtc_bl_boot_mode;
extern volatile int      tb376fc_rtc_last_probe_rc;
extern volatile uint64_t tb376fc_rtc_last_utc_sec;
extern volatile int64_t  tb376fc_rtc_sw_offset_sec;
extern volatile uint32_t tb376fc_rtc_spmi_writes; /* Invariant: ALWAYS 0 */
extern volatile uint32_t tb376fc_bl_dcs_dbv;
extern volatile uint32_t tb376fc_bl_dcs_tx_count;
extern volatile uint32_t tb376fc_s2idle_current_state;

/* Safety & boot-arg resolution APIs */
void     tb376fc_rtc_bl_resolve_boot_config(int hasProbe, uint32_t probeVal,
                                            int hasRtc, uint32_t rtcVal,
                                            int hasBl, uint32_t blVal,
                                            int hasS2Idle, uint32_t s2idleVal,
                                            Tb376fcRtcBlBootConfig *outCfg);
int      tb376fc_rtc_is_forbidden_phys_range(uint64_t physAddr, uint64_t byteLen);

/* 1. Non-Destructive PMK8550 SPMI RTC APIs */
uint32_t tb376fc_rtc_spmi_build_read_cmd(uint8_t regOff);
int      tb376fc_rtc_spmi_validate_read_cmd(uint32_t cmdVal);
int      tb376fc_rtc_spmi_read_byte_ro(const Tb376fcRtcSpmiRoOps *ops, uint32_t apid,
                                       uint8_t regOff, uint8_t *outByte);
int      tb376fc_rtc_probe_and_anchor_ro(Tb376fcRtcState *st,
                                         const Tb376fcRtcSpmiRoOps *ops,
                                         uint64_t floorUtcSec);
int      tb376fc_rtc_read_utc(const Tb376fcRtcState *st, uint64_t nowCntvct,
                              uint64_t *outSec, uint32_t *outNsec);
int      tb376fc_rtc_set_utc_soft(Tb376fcRtcState *st, uint64_t nowCntvct, uint64_t newUtcSec);
int      tb376fc_rtc_format_nvram_offset(int64_t swOffsetSec, char *outBuf, size_t outCap);
int      tb376fc_rtc_parse_nvram_offset(const char *str, int64_t *outOffsetSec);

/* 1b. RTC Wall-Clock Anchor (`tb376fc-utc`) & UFS Offset Persistence */
#define TB376FC_RTC_MAX_VALID_UTC_SEC        4102444800ULL /* 2100-01-01T00:00:00Z */
#define TB376FC_RTC_OFFSET_RECORD_BYTES      48U
#define TB376FC_RTC_OFFSET_VERSION           1U
#define TB376FC_RTC_OFFSET_DIR_PATH          "/private/var/ngpu"
#define TB376FC_RTC_OFFSET_FILE_PATH         "/private/var/ngpu/rtc-offset.bin"

typedef struct Tb376fcRtcOffsetRecord {
    int64_t  swOffsetSeconds;
    uint64_t savedUtcSeconds;
    uint32_t savedHwSeconds;
    uint32_t flags;
} Tb376fcRtcOffsetRecord;

extern volatile uint64_t tb376fc_rtc_utc_bootarg_sec;
extern volatile uint32_t tb376fc_rtc_persist_loaded;
extern volatile uint32_t tb376fc_rtc_persist_writes;
extern volatile int      tb376fc_rtc_persist_last_err;

uint32_t tb376fc_rtc_crc32(const uint8_t *data, size_t len);
int      tb376fc_rtc_parse_utc_bootarg(const char *str, uint64_t *outUtcSec);
uint64_t tb376fc_rtc_resolve_effective_floor(uint64_t platformFloor, uint64_t bootArgUtcSec);
int      tb376fc_rtc_encode_offset_record(const Tb376fcRtcState *st, uint64_t nowCntvct,
                                          uint32_t flags, uint8_t outBuf[TB376FC_RTC_OFFSET_RECORD_BYTES]);
int      tb376fc_rtc_decode_offset_record(const uint8_t *buf, size_t len,
                                          Tb376fcRtcOffsetRecord *outRec);
int      tb376fc_rtc_apply_persisted_record(Tb376fcRtcState *st,
                                            const Tb376fcRtcOffsetRecord *rec,
                                            uint64_t nowCntvct,
                                            uint64_t bootArgUtcSec,
                                            int *outDidUpdate,
                                            uint64_t *outAppliedUtc);

/* 2. CSOT NT36536 Dual-DSI 12-bit MIPI DCS 0x51 Backlight & Ramp APIs */
uint8_t  tb376fc_bl_mipi_hamming24_ecc(uint32_t hdr24);
uint16_t tb376fc_bl_mipi_crc16_ccitt(const uint8_t *payload, size_t len);
uint16_t tb376fc_bl_clamp_dbv(uint32_t rawDbv, int blanked);
uint16_t tb376fc_bl_map_millinits_to_dbv(uint32_t millinits, int blanked);
uint16_t tb376fc_bl_map_u10_to_dbv(uint32_t level1024, int blanked);
uint16_t tb376fc_bl_map_u16_to_dbv(uint32_t level65535, int blanked);
int      tb376fc_bl_encode_dcs_0x51_long(uint16_t rawDbv, int blanked, Tb376fcBlDcsPacket *outPkt);
int      tb376fc_bl_encode_dcs_0x51_short(uint16_t rawDbv, int blanked, Tb376fcBlDcsPacket *outPkt);
int      tb376fc_bl_check_apps_smmu_bypass_ro(const Tb376fcBlDsiHwOps *ops, int *outStage1Active);
int      tb376fc_bl_probe_dual_dsi_ro(const Tb376fcBlDsiHwOps *ops,
                                      uint32_t *outGdscr, uint32_t *outDsi0Status, uint32_t *outDsi1Status);
int      tb376fc_bl_tx_dual_dsi_dbv(const Tb376fcBlDsiHwOps *ops,
                                    Tb376fcBacklightRamp *rampOpt,
                                    uint16_t rawDbv, int blanked);

void     tb376fc_bl_ramp_init(Tb376fcBacklightRamp *ramp, uint16_t initialDbv, uint16_t maxStepPerTick);
void     tb376fc_bl_ramp_set_target(Tb376fcBacklightRamp *ramp, uint16_t userDbv, int blanked);
uint16_t tb376fc_bl_ramp_step(Tb376fcBacklightRamp *ramp, int *outChanged);

/* 3. Safe S2Idle & Hall-Folio Quiesce Coordinator APIs */
Tb376fcS2IdleConfig tb376fc_s2idle_default_config(void);
int      tb376fc_s2idle_init(Tb376fcS2IdleCoordinator *coord,
                             const Tb376fcS2IdleConfig *cfgOpt,
                             uint16_t initialUserDbv, uint64_t nowMs);
int      tb376fc_s2idle_on_user_activity(Tb376fcS2IdleCoordinator *coord,
                                         uint64_t nowMs, Tb376fcS2IdlePolicyOut *outPol);
int      tb376fc_s2idle_on_hall_lid(Tb376fcS2IdleCoordinator *coord,
                                    int hallClosed, uint64_t nowMs,
                                    Tb376fcS2IdlePolicyOut *outPol);
int      tb376fc_s2idle_set_user_brightness(Tb376fcS2IdleCoordinator *coord,
                                            uint16_t userDbv, uint64_t nowMs,
                                            Tb376fcS2IdlePolicyOut *outPol);
int      tb376fc_s2idle_step(Tb376fcS2IdleCoordinator *coord,
                             uint64_t nowMs, Tb376fcS2IdlePolicyOut *outPol);

/* 3b. Guarded Short-Cycle S2Idle Sleep/Wake APIs
 *     Triple-guarded wake: SPMI Power Key | Hall/Activity | PMK8550 RO RTC Alarm | ARM CNTVCT Watchdog.
 *     Hard invariants: USB debug keep-alive=1, PSCI off=0, CX collapse=0, SPMI HW writes=0,
 *     sleep duration clamped strictly to [500..10000 ms] so Pad can NEVER sleep dead. */
#define TB376FC_S2IDLE_MIN_SLEEP_MS          500U
#define TB376FC_S2IDLE_MAX_SLEEP_MS          10000U
#define TB376FC_S2IDLE_DEFAULT_SLEEP_MS      2000U
#define TB376FC_S2IDLE_WDG_GRACE_MS          250U

enum Tb376fcS2IdleWakeSource {
    TB376FC_S2IDLE_WAKE_NONE        = 0U,
    TB376FC_S2IDLE_WAKE_SPMI_PWRKEY = 1U,
    TB376FC_S2IDLE_WAKE_HALL_OPEN   = 2U,
    TB376FC_S2IDLE_WAKE_RTC_ALARM   = 3U,
    TB376FC_S2IDLE_WAKE_CNTVCT_WDG  = 4U,
    TB376FC_S2IDLE_WAKE_STOPPING    = 5U
};

typedef struct Tb376fcS2IdleCyclePlan {
    uint32_t targetSleepMs;     /* Clamped strictly to [500..10000] */
    uint8_t  rtcValid;
    uint8_t  reserved0[3];
    uint64_t enterMonoMs;
    uint64_t wdgDeadlineMonoMs; /* ARM CNTVCT monotonic hardware watchdog deadline */
    uint64_t enterUtcMs;
    uint64_t alarmUtcMs;        /* PMK8550 RO RTC soft alarm deadline */
    uint32_t startKeyReports;
    uint32_t startTouchSeq;
} Tb376fcS2IdleCyclePlan;

typedef struct Tb376fcS2IdleCycleSample {
    uint64_t nowMonoMs;
    uint64_t nowUtcMs;
    uint8_t  rtcValid;
    uint8_t  stopping;
    uint8_t  activityWake;
    uint8_t  reserved0;
    uint32_t keysPressedMask;   /* bit 0 = SPMI Power key */
    uint32_t keysHidReports;
    uint32_t touchSeq;
} Tb376fcS2IdleCycleSample;

typedef struct Tb376fcS2IdleCycleResult {
    uint32_t enterOk;
    uint32_t wakeOk;
    uint32_t durMs;
    uint32_t wakeSource;
    uint32_t blBefore;
    uint32_t blDuring;
    uint32_t blAfter;
    uint32_t dpuUfDelta;
    uint32_t spmiWrites;
    uint32_t usbKeepAlive;
    uint32_t errCode;
    int      blOffRc;
    int      blOnRc;
    uint64_t rtcDeltaMs;
} Tb376fcS2IdleCycleResult;

extern volatile uint32_t tb376fc_s2idle_cycles_completed;
extern volatile uint32_t tb376fc_s2idle_last_dur_ms;
extern volatile uint32_t tb376fc_s2idle_last_wake_src;
extern volatile uint32_t tb376fc_s2idle_last_err;

uint32_t    tb376fc_s2idle_clamp_sleep_ms(uint32_t rawMs);
const char *tb376fc_s2idle_wake_src_name(uint32_t wakeSrc);
int         tb376fc_s2idle_cycle_plan_init(Tb376fcS2IdleCyclePlan *plan,
                                           uint32_t reqSleepMs,
                                           uint64_t enterMonoMs,
                                           int rtcValid,
                                           uint64_t enterUtcMs,
                                           uint32_t startKeyReports,
                                           uint32_t startTouchSeq);
uint32_t    tb376fc_s2idle_cycle_poll(const Tb376fcS2IdleCyclePlan *plan,
                                      const Tb376fcS2IdleCycleSample *sample,
                                      uint32_t *outElapsedMs);
uint32_t    tb376fc_s2idle_cycle_validate(const Tb376fcS2IdleCycleResult *res, int blReady);

/* XNU kernel entrypoints (Tb376fcPmk8550Rtc : public IORTC + probe/start/stop) */
int      tb376fc_rtc_ensure_registered(void);
int      tb376fc_rtc_bl_probe(void);
int      tb376fc_rtc_bl_start(void);
void     tb376fc_rtc_bl_stop(void);
int      tb376fc_rtc_kernel_get_utc(uint64_t *outSec, uint32_t *outNsec);
int      tb376fc_rtc_kernel_set_utc_soft(uint64_t newUtcSec);
int      tb376fc_bl_kernel_set_dbv(uint16_t dbv, int blanked);
int      tb376fc_s2idle_kernel_notify_hall(int hallClosed);
int      tb376fc_s2idle_kernel_notify_activity(void);
int      tb376fc_s2idle_run_short_cycle(uint32_t sleepMs, Tb376fcS2IdleCycleResult *outRes);

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_RTC_BACKLIGHT_S2IDLE_H */
