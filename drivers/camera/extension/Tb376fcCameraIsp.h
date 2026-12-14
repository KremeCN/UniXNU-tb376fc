// SPDX-License-Identifier: BSD-2-Clause-Patent
// Portable + ARM64 NEON RAW10 -> NV12 ('420v') Software ISP, Gray-World AWB,
// Center-Weighted Luma AE, and Synthetic RAW10 Test Pattern Generator
// for Lenovo TB376FC (SM8735P, iPadOS 27.0.1 / 24A446) .
#ifndef TB376FC_CAMERA_ISP_H
#define TB376FC_CAMERA_ISP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum Tb376fcBayerOrder {
    TB376FC_BAYER_RGGB = 0,
    TB376FC_BAYER_GRBG = 1,
    TB376FC_BAYER_GBRG = 2,
    TB376FC_BAYER_BGGR = 3,
} Tb376fcBayerOrder;

typedef enum Tb376fcRawPacking {
    TB376FC_ISP_RAW_MIPI10  = 0, // MIPI CSI-2 RAW10 DT=0x2B (5 bytes per 4 pixels)
    TB376FC_ISP_RAW_PLAIN16 = 1, // Unpacked 16-bit LE per pixel (low 10 bits)
} Tb376fcRawPacking;

typedef enum Tb376fcDemosaicMode {
    TB376FC_DEMOSAIC_AUTO        = 0, // 2x2 quad when out <= raw/2, else full-res demosaic
    TB376FC_DEMOSAIC_QUAD_2X2    = 1, // Fast 2x2 Bayer quad (ideal for 3264x2448 -> 1632x1224 / 720p)
    TB376FC_DEMOSAIC_MALVAR_5X5  = 2, // Full-res Malvar-He-Cutler 5x5 gradient-corrected
    TB376FC_DEMOSAIC_FULLRES_2X2 = 3, // Full-res 2x2-window Bayer (0-LSB CPU/Metal 4K fast-path)
} Tb376fcDemosaicMode;

typedef struct Tb376fcIspParams {
    uint32_t raw_width;
    uint32_t raw_height;
    uint32_t raw_stride;
    Tb376fcRawPacking raw_packing;
    Tb376fcBayerOrder bayer_order;
    Tb376fcDemosaicMode demosaic_mode;

    uint32_t out_width;    // Must be even >= 2
    uint32_t out_height;   // Must be even >= 2
    uint32_t y_stride;     // >= out_width
    uint32_t uv_stride;    // >= out_width

    uint16_t black_level;  // Typically 64 for GC08A8 & OV13B10
    uint16_t awb_gain_r_q8; // Q8.8 fixed point (256 = 1.0x)
    uint16_t awb_gain_g_q8; // Q8.8 fixed point (256 = 1.0x)
    uint16_t awb_gain_b_q8; // Q8.8 fixed point (256 = 1.0x)
    uint16_t digital_gain_q8; // Q8.8 fixed point (256 = 1.0x)
    bool mirror_x;         // Horizontal mirror (combine with flip_y for exact 180 deg rotation)
    bool flip_y;           // Vertical flip (zero-init false; preserves Bayer quad phase)
    bool full_range;       // false = '420v' video range [16..235], true = '420f' full range [0..255]
    int16_t ccm_q10[9];    // Linear-space 3x3 CCM in Q10 fixed point (1024 = 1.0x), row-major
    bool ccm_enable;       // false = identity CCM bypass (zero-init backwards-compatible)
} Tb376fcIspParams;

typedef struct Tb376fcIspStats {
    uint64_t sum_r;        // Linear post-BL pre-AWB R accumulator
    uint64_t sum_g;        // Linear post-BL pre-AWB G accumulator
    uint64_t sum_b;        // Linear post-BL pre-AWB B accumulator
    uint32_t awb_samples;  // Valid non-clipped samples used for gray-world AWB

    uint64_t sum_y_center; // Center 50% weighted Y (0..255 video range)
    uint32_t center_samples;
    uint64_t sum_y_outer;  // Outer 50% Y
    uint32_t outer_samples;
    uint8_t  mean_luma;    // Center-weighted mean Y (16..235)
    uint8_t  used_neon;    // 1 if ARM64 NEON path ran, 0 if scalar
    uint8_t  used_malvar;  // 1 if Malvar 5x5 ran, 0 if 2x2 quad
    uint8_t  reserved;

    uint64_t focus_energy;       // Squared step-2 Brenner + vertical gradient sum over center 25% ROI
    uint32_t focus_samples;      // Number of center-ROI gradient samples accumulated
    uint32_t focus_score;        // AE-decoupled video-range-normalized Q8 sharpness score
    uint32_t highlight_samples;  // Clipped/near-clipped luma samples (video Y >= 228)
    uint16_t highlight_permille; // Highlight-clipped share in permille [0..1000]
    uint16_t reserved_hl;
} Tb376fcIspStats;

typedef struct Tb376fcAwbState {
    uint16_t gain_r_q8;    // Q8.8 [128..768]
    uint16_t gain_g_q8;    // Q8.8 (256)
    uint16_t gain_b_q8;    // Q8.8 [128..768]
    uint32_t frames;
} Tb376fcAwbState;

typedef struct Tb376fcAeConfig {
    uint8_t  target_luma;          // Default 118 (mid-gray BT.709 video range)
    uint8_t  deadband;             // Default 6 (+/- luma tolerance)
    uint16_t min_gain_q8;          // Default 256 (1.0x)
    uint16_t max_gain_q8;          // Default 4096 (16.0x)
    uint32_t min_exposure_lines;   // Default 4
    uint32_t max_exposure_lines;   // Default 2400 (GC08A8) / 3100 (OV13B10)
    uint32_t flicker_period_lines; // Optional 50/60 Hz half-cycle in lines (0 = disabled)
} Tb376fcAeConfig;

typedef struct Tb376fcAeState {
    uint32_t exposure_lines;
    uint16_t gain_q8;             // Analog gain Q8.8 (256 = 1.0x)
    uint16_t reserved;
    int32_t  integral_err;        // Clamped PI integral term
    uint32_t frames;
} Tb376fcAeState;

#define TB376FC_AE_SYNC_SETTLE_FRAMES UINT8_C(2)
#define TB376FC_AE_SYNC_MAX_WAIT      UINT8_C(6)

typedef struct Tb376fcAeSyncState {
    uint8_t awaiting_apply;       // 1 while waiting for TB376FC_CAM_IPC_FLAG_AE_UPDATED
    uint8_t wait_frames;          // Bounded timeout counter while awaiting_apply
    uint8_t settle_left;          // Sensor exposure pipeline settle frames after apply
    uint8_t reserved;
} Tb376fcAeSyncState;

#define TB376FC_AF_DAC_INF        180u
#define TB376FC_AF_DAC_HYPERFOCAL 216u
#define TB376FC_AF_DAC_DEFAULT    243u
#define TB376FC_AF_DAC_MACRO      579u
#define TB376FC_AF_DAC_HW_MAX     1023u

// Rear OV13B10 4:3 output geometry (Apple standard 4:3 HD 1080p, 1.56 MP, 2.33 MiB NV12).
// Fed by factory mode=0 (4208x3120, 100% wide-angle Rear 4:3 FOV): cuts ISP pixels -53%,
// raw rows unpacked -31%, and keeps 27 NV12 surfaces inside the 64 MiB GPU client import cache.
#define TB376FC_CAM_EXT_REAR_4X3_OUT_W 1440u
#define TB376FC_CAM_EXT_REAR_4X3_OUT_H 1080u

// Rear OV13B10 4K UHD 16:9 output geometry (8.29 MP, 11.87 MiB NV12).
// Fed by factory-verified mode=1 (4208x2368 RAW10 @ 30 fps) via exact 1:1 Bayer-phase-preserving
// center-crop (rx=184, ry=104, 3840x2160) with zero sensor register changes or stream reopen.
#define TB376FC_CAM_EXT_REAR_4K_OUT_W  3840u
#define TB376FC_CAM_EXT_REAR_4K_OUT_H  2160u

// Resolution-aware NV12 IOSurface pool ceiling (64 MiB GPU client import cache / Jetsam budget).
#define TB376FC_CAM_POOL_MAX_BYTES        (64u * 1024u * 1024u)
#define TB376FC_CAM_POOL_HD_SURFACE_LIMIT (4u * 1024u * 1024u)

typedef struct Tb376fcCamNv12PoolBudget {
    uint32_t y_stride;
    uint32_t uv_stride;
    uint64_t surface_bytes;
    uint32_t min_buffers;
    uint32_t max_buffers;
    uint32_t retain_depth;
    uint32_t bp_pin_threshold;
} Tb376fcCamNv12PoolBudget;

// Compute Jetsam-safe, 64-byte-aligned NV12 IOSurface pool parameters for `out_width x out_height`.
// Keeps 8..14 buffers (retain=4) for <=1080p streams and caps 4K/high-res streams <= 64 MiB.
// Returns false on invalid/odd/oversized geometry.
bool tb376fc_cam_compute_nv12_pool_budget(uint32_t out_width,
                                          uint32_t out_height,
                                          Tb376fcCamNv12PoolBudget *out_budget);

typedef enum Tb376fcAfPhase {
    TB376FC_AF_WAIT_AE_STABLE = 0,
    TB376FC_AF_COARSE_SWEEP   = 1,
    TB376FC_AF_FINE_SWEEP     = 2,
    TB376FC_AF_LOCKED         = 3,
    TB376FC_AF_GOLDEN_REFINE  = 4,
} Tb376fcAfPhase;

#define TB376FC_AF_FLAG_AWAITING_APPLY   ((uint8_t)(1u << 0))
#define TB376FC_AF_FLAG_LOCKED_FLAT      ((uint8_t)(1u << 1))
#define TB376FC_AF_FLAG_REFRESH_BASELINE ((uint8_t)(1u << 2))
#define TB376FC_AF_FLAG_WIN_VALID        ((uint8_t)(1u << 3))
#define TB376FC_AF_MAX_APPLY_WAIT        UINT8_C(6)
#define TB376FC_AF_MAX_CONSEC_ERRS       UINT32_C(5)

typedef struct Tb376fcAfState {
    uint8_t  phase;          // Tb376fcAfPhase
    uint8_t  step_idx;       // Current step index within COARSE (0..7) or FINE (0..fine_count-1)
    uint8_t  settle_left;    // Remaining settle frames after a DAC write before sampling
    uint8_t  wait_frames;    // Frame counter in WAIT_AE_STABLE (0..12)
    uint8_t  cooldown_left;  // Remaining lock cooldown frames (45 -> 0)
    uint8_t  defocus_streak; // Hysteresis-weighted streak toward re-trigger
    uint8_t  lock_luma;      // Mean luma snapshot when focus locked
    uint8_t  fine_count;     // Active fine sweep points (<= 7)
    uint16_t cur_dac;        // Currently commanded DAC [180..579]
    uint16_t best_dac;       // Best DAC found in current sweep
    uint16_t fine_dacs[7];   // Fine sweep DAC positions
    uint8_t  af_flags;       // TB376FC_AF_FLAG_*
    uint8_t  apply_wait;     // Bounded frame wait for TB376FC_CAM_IPC_FLAG_FOCUS_UPDATED
    uint32_t fine_scores[7]; // Fine sweep measured focus_score per step
    uint32_t best_score;     // Best focus_score in current sweep
    uint32_t min_score;      // Minimum focus_score in coarse sweep
    uint32_t lock_score;     // Baseline focus_score recorded upon locking

    // Golden-section narrowing bracket + 3-sample median filter + optional slew damper
    uint8_t  golden_left;    // Remaining golden-section refinement probes (0..2)
    uint8_t  gs_has_mid;     // 1 when an interior sample exists inside (gs_lo_dac, gs_hi_dac)
    uint8_t  win_idx;        // Ring write cursor [0..2] for 3-sample median filter
    uint8_t  luma_win[3];    // 3-sample sliding luma window for spike-immune scene detection
    uint16_t gs_lo_dac;
    uint16_t gs_mid_dac;
    uint16_t gs_hi_dac;
    uint16_t gs_probe_dac;
    uint16_t target_dac;     // Final destination DAC when frame-paced slew ramping is active
    uint16_t slew_max_step;  // Optional per-frame slew cap (0 = single command, kernel ramps)
    uint32_t gs_lo_score;
    uint32_t gs_mid_score;
    uint32_t gs_hi_score;
    uint32_t score_win[3];   // 3-sample sliding focus_score window for noise immunity
} Tb376fcAfState;

typedef struct Tb376fcIspQuadCrop {
    uint32_t qx; // Quad X offset (raw pixel col offset = qx * 2, always Bayer-phase-preserving even)
    uint32_t qy; // Quad Y offset (raw pixel row offset = qy * 2, always Bayer-phase-preserving even)
    uint32_t qw; // Cropped quad width  (<= raw_width / 2)
    uint32_t qh; // Cropped quad height (<= raw_height / 2)
} Tb376fcIspQuadCrop;

typedef struct Tb376fcIspFullresCrop {
    uint32_t rx; // Raw X offset (always Bayer-phase-preserving even)
    uint32_t ry; // Raw Y offset (always Bayer-phase-preserving even)
    uint32_t rw; // Active raw crop width  (<= raw_width, even)
    uint32_t rh; // Active raw crop height (<= raw_height, even)
} Tb376fcIspFullresCrop;

// Compute deterministic Bayer-phase-preserving full-resolution crop window:
//   - Exact 1:1 center-crop when source dimensions are within ~16% of output size
//     (e.g., Rear OV13B10 4208x2368 -> 3840x2160 4K: rx=184, ry=104, rw=3840, rh=2160;
//      4208x3120 -> 4032x3024: rx=88, ry=48, rw=4032, rh=3024).
//   - Otherwise aspect-preserving even-aligned center-crop for 1:1 square output pixels.
Tb376fcIspFullresCrop tb376fc_isp_compute_fullres_crop(uint32_t raw_width,
                                                       uint32_t raw_height,
                                                       uint32_t out_width,
                                                       uint32_t out_height);

// Compute deterministic Bayer-phase-preserving quad crop window:
//   - Exact 1:1 center-crop when source quads are within ~12.5% of output size
//     (e.g., Rear OV13B10 2104x1184 -> 1920x1080: qx=92, qy=52, qw=1920, qh=1080).
//   - Otherwise aspect-preserving center-crop for 1:1 square output pixels
//     (e.g., Front GC08A8 1632x1224 -> 1280x720: qx=0, qy=153, qw=1632, qh=918).
Tb376fcIspQuadCrop tb376fc_isp_compute_quad_crop(uint32_t raw_width,
                                                 uint32_t raw_height,
                                                 uint32_t out_width,
                                                 uint32_t out_height);

// Initialize sRGB gamma LUT (idempotent, thread-safe).
void tb376fc_isp_init_tables(void);

// Direct access to the 1024-entry sRGB gamma LUT (10-bit linear -> 8-bit sRGB).
const uint8_t *tb376fc_isp_srgb_lut(void);

// Unpack a single MIPI CSI-2 RAW10 row (5 bytes / 4 px) into 10-bit uint16_t pixels.
// `width` must be a multiple of 4; `raw_bytes` must be >= (width / 4) * 5.
bool tb376fc_isp_unpack_raw10_row(const uint8_t *raw_row,
                                  size_t raw_bytes,
                                  uint16_t *out_pixels,
                                  uint32_t width);

// Pack a single 10-bit uint16_t row into MIPI CSI-2 RAW10 (5 bytes / 4 px).
bool tb376fc_isp_pack_raw10_row(const uint16_t *in_pixels,
                                uint32_t width,
                                uint8_t *raw_row,
                                size_t raw_bytes);

// Default byte stride for pre-faulting reusable RAW10 snapshot buffers (4 KiB covers both
// 4 KiB host/Linux pages and 16 KiB Apple arm64e pages with zero architecture divergence).
#define TB376FC_ISP_PREFAULT_DEFAULT_PAGE_BYTES 4096u

// Compute expected RAW10 snapshot buffer byte size from mode descriptor fields without 32-bit
// overflow. Uses max(raw_frame_bytes, raw_stride * raw_height), falling back to fallback_bytes
// if both are zero.
size_t tb376fc_isp_expected_raw_copy_bytes(uint32_t raw_frame_bytes,
                                           uint32_t raw_stride,
                                           uint32_t raw_height,
                                           size_t fallback_bytes);

// Pre-fault every virtual page spanning [buf, buf + bytes) using volatile byte stores so
// demand-zero or compressed pages are resident RW before live DMA slot_gen snapshots run.
// `page_bytes == 0` uses TB376FC_ISP_PREFAULT_DEFAULT_PAGE_BYTES (4096 B).
// Returns the number of page-touch writes performed (0 if buf == NULL or bytes == 0).
size_t tb376fc_isp_prefault_buffer(uint8_t *buf,
                                   size_t bytes,
                                   size_t page_bytes);

// Compute 64-byte cache-line-aligned byte range [out_start, out_end) for stripe `stripe_idx`
// of `num_stripes` covering `total_bytes` with zero gaps and zero overlaps.
void tb376fc_isp_stripe_byte_range(size_t total_bytes,
                                   size_t stripe_idx,
                                   size_t num_stripes,
                                   size_t *out_start,
                                   size_t *out_end);

// Full-frame 4-stripe parallel raw DMA snapshot copy (USER_INTERACTIVE GCD P-core fan-out
// on Apple; deterministic 4-stripe partition on host). Copies all [0, total_bytes) so every
// downstream consumer (Quad ISP, Malvar ISP, 3A stats, Metal GPU upload) sees 100% valid rows.
void tb376fc_isp_copy_raw_parallel(uint8_t *dst,
                                   const uint8_t *src,
                                   size_t total_bytes);

// Execute RAW10 -> NV12 ('420v' BT.709 video-range) ISP pipeline.
// Uses ARM64 NEON when compiled for aarch64/arm64e and portable C++17 otherwise.
// Returns 0 on success, negative error code on invalid parameters.
int tb376fc_isp_raw10_to_nv12(const Tb376fcIspParams *params,
                              const uint8_t *raw_buf,
                              size_t raw_buf_bytes,
                              uint8_t *y_plane,
                              size_t y_plane_bytes,
                              uint8_t *uv_plane,
                              size_t uv_plane_bytes,
                              Tb376fcIspStats *out_stats);

// Initialize / update Gray-World AWB controller with EMA smoothing.
void tb376fc_awb_init(Tb376fcAwbState *awb);
void tb376fc_awb_init_for_sensor(Tb376fcAwbState *awb,
                                 uint32_t sensor_slot,
                                 bool is_color_bar);
void tb376fc_awb_update(Tb376fcAwbState *awb, const Tb376fcIspStats *stats);

// Populate stock sensor-calibrated linear-space 3x3 CCM (Q10, exact row sum = 1024).
// Front GC08A8 (slot=0): stock cc14_ipe_v2 Indoor Normal; Rear OV13B10 (slot=1): stock D65.
// TPG (slot=2) or is_color_bar=true: identity matrix with *out_enable = false.
void tb376fc_isp_default_ccm(uint32_t sensor_slot,
                             bool is_color_bar,
                             int16_t out_q10[9],
                             bool *out_enable);

// Initialize / update Center-Weighted Luma AE PI controller.
// Returns true if exposure_lines or gain_q8 changed and should be pushed via SetAeGain.
void tb376fc_ae_default_config(Tb376fcAeConfig *cfg, uint32_t max_exposure_lines);
uint32_t tb376fc_ae_flicker_period_lines(uint32_t line_time_ns, uint32_t mains_hz);
void tb376fc_ae_init(Tb376fcAeState *ae, uint32_t initial_exposure, uint16_t initial_gain_q8);
bool tb376fc_ae_update_ex(Tb376fcAeState *ae,
                          const Tb376fcAeConfig *cfg,
                          uint8_t mean_luma,
                          uint16_t highlight_permille);
bool tb376fc_ae_update(Tb376fcAeState *ae, const Tb376fcAeConfig *cfg, uint8_t mean_luma);
void tb376fc_ae_sync_init(Tb376fcAeSyncState *sync);
void tb376fc_ae_sync_on_write(Tb376fcAeSyncState *sync);
bool tb376fc_ae_sync_can_update(Tb376fcAeSyncState *sync, bool ae_applied_flag);

// Compute center-25% ROI step-2 Brenner + vertical sharpness stats on an NV12 Y plane
// (used by Metal GPU path for bit-exact parity with the L1d-hot CPU/NEON stripe path).
void tb376fc_isp_compute_focus_stats_ex(const uint8_t *y_plane,
                                        uint32_t out_width,
                                        uint32_t out_height,
                                        uint32_t y_stride,
                                        bool full_range,
                                        Tb376fcIspStats *stats);
void tb376fc_isp_compute_focus_stats(const uint8_t *y_plane,
                                     uint32_t out_width,
                                     uint32_t out_height,
                                     uint32_t y_stride,
                                     Tb376fcIspStats *stats);

// Initialize / update Rear OV13B10 Contrast-AF state machine (GT9772 VCM).
// Returns true when a new DAC has been selected in *out_dac and should be sent via SetFocus.
uint16_t tb376fc_af_clamp_hw_dac(int32_t raw_dac);
uint16_t tb376fc_af_clamp_active_dac(int32_t raw_dac);
uint16_t tb376fc_af_slew_step(uint16_t cur_dac, uint16_t target_dac, uint16_t max_step);
void tb376fc_af_init(Tb376fcAfState *af, uint32_t initial_dac);
void tb376fc_af_set_slew_limit(Tb376fcAfState *af, uint16_t max_step);
void tb376fc_af_on_format_change(Tb376fcAfState *af);
bool tb376fc_af_update_synced(Tb376fcAfState *af,
                              uint8_t mean_luma,
                              uint8_t target_luma,
                              uint32_t focus_score,
                              bool focus_applied,
                              uint32_t *out_dac);
bool tb376fc_af_update(Tb376fcAfState *af,
                       uint8_t mean_luma,
                       uint8_t target_luma,
                       uint32_t focus_score,
                       uint32_t *out_dac);
bool tb376fc_af_should_disable_on_error(int ipc_rc,
                                        uint32_t vcm_ready,
                                        uint32_t *io_consec_errs);

// Generate a synthetic MIPI RAW10 Bayer frame (8 SMPTE color bars + animated sweep bar)
// for host testing and on-device self-test before switching to live sensor frames.
// `scale_q8`: 256 = nominal brightness; `r_tint_q8`/`b_tint_q8`: 256 = neutral (can inject color cast for AWB tests).
int tb376fc_isp_generate_raw10_pattern(uint8_t *raw_buf,
                                       size_t raw_buf_bytes,
                                       uint32_t width,
                                       uint32_t height,
                                       uint32_t stride,
                                       Tb376fcBayerOrder bayer_order,
                                       uint16_t black_level,
                                       uint32_t frame_seq,
                                       uint16_t scale_q8,
                                       uint16_t r_tint_q8,
                                       uint16_t b_tint_q8);

#ifdef __cplusplus
}
#endif

#endif // TB376FC_CAMERA_ISP_H
