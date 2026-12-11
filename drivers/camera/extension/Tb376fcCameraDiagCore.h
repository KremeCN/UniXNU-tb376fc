// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo TB376FC (SM8735P, iPadOS 27.0.1 / 24A446)
// Portable C11/C++17 Core Helpers for `tb376fc-e2e-probe` and `UVCAssistant` breadcrumbs.
#ifndef TB376FC_E2E_PROBE_CORE_H
#define TB376FC_E2E_PROBE_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TB376FC_E2E_LOG_SYSCTL       "kern.tb376fc_e2e_log"
#define TB376FC_E2E_LOG_MAX_PAYLOAD  156u
#define TB376FC_E2E_LOG_BUF_BYTES    160u

typedef struct Tb376fcE2eIpsSummary {
    char app_name[48];
    char exc_type[40];
    char exc_subtype[40];
    char asi_reason[96];
    char top_frames[128];
    bool valid;
} Tb376fcE2eIpsSummary;

// Sanitize arbitrary text to printable ASCII [0x20..0x7E], bounded to <= TB376FC_E2E_LOG_MAX_PAYLOAD.
// Returns resulting byte length (excluding NUL).
size_t tb376fc_e2e_sanitize_line(const char *in, char *out, size_t out_cap);

// Emit a single sanitized line via sysctlbyname("kern.tb376fc_e2e_log") on __APPLE__
// (silent no-op when sysctl is absent / tb376fc-e2e-probe=0). If also_stdout is true, prints to stdout.
int tb376fc_e2e_emit_line(const char *line, bool also_stdout);

// Printf-style convenience wrapper for emitting a sanitized E2E breadcrumb line.
int tb376fc_e2e_emitf(bool also_stdout, const char *fmt, ...)
    __attribute__((format(printf, 2, 3)));

// Camera capture schedule per (30s cycle period):
//   cycle 0 (T+30s): false (0 mW discovery + presetHigh + zoom check only)
//   cycle 1 (T+60s): true  (1 s capture test)
//   every 10 min thereafter: cycle 21 (T+660s), 41 (T+1260s), ... -> true; false otherwise.
bool tb376fc_e2e_should_capture_camera(uint32_t cycle_idx);

// Parse an iOS 17+/27 JSON .ips crash report (or legacy plain-text .crash header) into a compact summary.
bool tb376fc_e2e_parse_ips_summary(const char *text, size_t len, Tb376fcE2eIpsSummary *out);

// Parse Darwin NET_RT_DUMP (AF_INET) buffer to find the default route (0.0.0.0/0 -> IPv4 gateway).
// Returns true if a default gateway was found, populating out_gw ("a.b.c.d") and *out_ifindex.
bool tb376fc_e2e_parse_rt_default_gw(const uint8_t *buf,
                                     size_t len,
                                     char *out_gw,
                                     size_t gw_cap,
                                     uint32_t *out_ifindex);

// Strictly read-only bounded BFS search (depth 0..max_depth, never following symlinks,
// skipping dot-entries, ZERO writes) for the first non-empty regular file (S_ISREG && st_size > 0).
// Sets *out_root_ents to depth-0 non-dot entry count and *out_found_depth to depth of hit (-1 if none).
bool tb376fc_e2e_find_first_reg_file_ro(const char *root_dir,
                                        int max_depth,
                                        char *out_path,
                                        size_t out_cap,
                                        int *out_root_ents,
                                        int *out_found_depth);

// Extended NV12 Y-plane integrity metrics (smoothness, video-range compliance, liveness hash).
typedef struct Tb376fcE2eYMetrics {
    uint32_t mean;
    uint32_t min_val;
    uint32_t max_val;
    uint32_t adj_diff;   // mean |y[r][c+1] - y[r][c]| across sampled interior pixels
    uint32_t oor_count;  // sampled pixels outside [16..235] (0 for clean '420v')
    uint32_t hash32;     // FNV-1a 32-bit hash of sampled interior pixels (frame liveness)
} Tb376fcE2eYMetrics;

// Analyze NV12 Y-plane luma, spatial smoothness, [16..235] range compliance & hash (strictly read-only).
bool tb376fc_e2e_analyze_y_plane(const uint8_t *y_plane,
                                 size_t width,
                                 size_t height,
                                 size_t stride,
                                 Tb376fcE2eYMetrics *out);

// Sample NV12 Y-plane luma statistics (mean, min, max) over interior grid (strictly read-only).
bool tb376fc_e2e_sample_y_plane(const uint8_t *y_plane,
                                size_t width,
                                size_t height,
                                size_t stride,
                                uint32_t *out_mean,
                                uint32_t *out_min,
                                uint32_t *out_max);

#ifdef __cplusplus
}
#endif

#endif // TB376FC_E2E_PROBE_CORE_H
