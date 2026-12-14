/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Standalone arm64e iPadOS 27 CLI verification probe (`vpu_vt_probe`) for the
 * Qualcomm Iris 3.3 VPU UserClient & VideoToolbox hardware decoder bridge.
 *
 * Strictly verify-only diagnostic binary (never staged in `--mode prod`).
 *
 * Modes:
 *   --direct / --mode direct   (default) Exercises Tb376fcIrisVpuUserClient directly:
 *                              caps, boot, CREATE_SESSION, IOConnectMapMemory64(type=1),
 *                              AVCC->Annex-B, DECODE_FRAME, GET_OUTPUT_INFO, '420v' copy.
 *   --vt     / --mode vt       Tests system auto-discovery (H8.videodecoder) and 128x128
 *                              H.264 IDR decode via VTDecompressionSession(RequireHW=true).
 *   --all    / --mode all      Runs --direct and --vt sequentially.
 *   --mode multi               Decodes 10 sequential 128x128 H.264 frames (IDR + 9 P-frames)
 *                              in ONE VT session, verifying luma progression, latency, and
 *                              zero active-session leak on teardown.
 *   --mode 1080p               Decodes a 1920x1080 H.264 Main IDR via VT(RequireHW=true),
 *                              verifying full-frame IOSurface NV12 pixels and latency.
 *   --mode hevc                Decodes a 128x128 HEVC 8-bit Main IDR (VPS+SPS+PPS+IDR)
 *                              via VT(RequireHW=true), verifying HW HEVC pixels and latency.
 *   --mode full                Runs direct + vt + multi + 1080p + hevc sequentially.
 */
#include "Tb376fcVpuIpcClient.h"
#include "Tb376fcVpuVtCore.h"
#include "Tb376fcVpuVtPlugin.h"

#include <CoreFoundation/CoreFoundation.h>
#include <CoreMedia/CoreMedia.h>
#include <CoreVideo/CoreVideo.h>
#include <VideoToolbox/VideoToolbox.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <time.h>
#include <unistd.h>
#include <vector>

namespace {

static double monoNowMs() {
    struct timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<double>(ts.tv_sec) * 1000.0 + static_cast<double>(ts.tv_nsec) * 1e-6;
}

static bool pixelNear(uint8_t got, uint8_t expect, int tol = 4) {
    const int d = static_cast<int>(got) - static_cast<int>(expect);
    return (d >= -tol && d <= tol);
}

static int queryActiveSessions(uint32_t *outActive) {
    if (!outActive) return -1;
    *outActive = 0u;
    Tb376fcVpuIpcClient client;
    tb376fc_vpu_ipc_init(&client, nullptr);
    if (tb376fc_vpu_ipc_open(&client) != 0) return -1;
    Tb376fcVpuCapsStatus caps{};
    const int rc = tb376fc_vpu_ipc_get_caps(&client, &caps);
    tb376fc_vpu_ipc_close(&client);
    if (rc != 0) return -1;
    *outActive = caps.active_sessions;
    return 0;
}

static void waitActiveSessionsAtMost(uint32_t maxExpected, uint32_t *outActive) {
    uint32_t cur = 0u;
    for (int attempt = 0; attempt < 25; ++attempt) {
        if (queryActiveSessions(&cur) == 0 && cur <= maxExpected) {
            break;
        }
        usleep(10000);
    }
    if (outActive) *outActive = cur;
}

/* Verified 128x128 Baseline H.264 NAL units (decodes to NV12 Y=135, U=170, V=81) */
static const uint8_t kProbeSps[] = {
    0x67, 0x42, 0xc0, 0x1e, 0xda, 0x08, 0x11, 0xb0, 0x11, 0x00, 0x00, 0x03,
    0x00, 0x01, 0x00, 0x00, 0x03, 0x00, 0x3c, 0x0f, 0x16, 0x2e, 0xa0
};
static const uint8_t kProbePps[] = {
    0x68, 0xce, 0x0f, 0x2c, 0x80
};
static const uint8_t kProbeIdr[] = {
    0x65, 0x88, 0x84, 0x19, 0xc4, 0x62, 0x80, 0x63, 0x80, 0x00, 0x80, 0x74,
    0x70, 0x00, 0x10, 0x15, 0x93, 0x93, 0x93, 0x93, 0x93, 0x93, 0x93, 0xae,
    0xba, 0xeb, 0xae, 0xba, 0xeb, 0xae, 0xba, 0xeb, 0xae, 0xba, 0xeb, 0xae,
    0xba, 0xeb, 0xae, 0xba, 0xeb, 0xae, 0xba, 0xeb, 0xae, 0xba, 0xeb, 0xae,
    0xba, 0xeb, 0xae, 0xba, 0xeb, 0xae, 0xba, 0xeb, 0xae, 0xba, 0xeb, 0xae,
    0xba, 0xeb, 0xae, 0xba, 0xeb, 0xc0
};

/* Verified 10-frame 128x128 Baseline H.264 stream (IDR + 9 inter-predicted P-frames,
 * expected NV12 luma progression Y = {40, 60, 79, 102, 120, 140, 161, 180, 200, 220}) */
static const uint8_t kMultiSps[22] = {
    0x67, 0x42, 0xc0, 0x1e, 0xda, 0x08, 0x11, 0xa1, 0x00, 0x00, 0x03, 0x00, 0x01, 0x00, 0x00, 0x03,
    0x00, 0x3c, 0x0f, 0x16, 0x2e, 0xa0,
};
static const uint8_t kMultiPps[4] = {
    0x68, 0xce, 0x32, 0xc8,
};
static const uint8_t kMultiFrame0[68] = {
    0x65, 0x88, 0x84, 0x3f, 0x11, 0x8a, 0x00, 0x02, 0x22, 0xf1, 0xc0, 0x00, 0x40, 0x9a, 0x38, 0x00,
    0x08, 0x1a, 0xc9, 0xc9, 0xc9, 0xc9, 0xc9, 0xc9, 0xc9, 0xd7, 0x5d, 0x75, 0xd7, 0x5d, 0x75, 0xd7,
    0x5d, 0x75, 0xd7, 0x5d, 0x75, 0xd7, 0x5d, 0x75, 0xd7, 0x5d, 0x75, 0xd7, 0x5d, 0x75, 0xd7, 0x5d,
    0x75, 0xd7, 0x5d, 0x75, 0xd7, 0x5d, 0x75, 0xd7, 0x5d, 0x75, 0xd7, 0x5d, 0x75, 0xd7, 0x5d, 0x75,
    0xd7, 0x5d, 0x75, 0xe0,
};
static const uint8_t kMultiFrame1[94] = {
    0x41, 0x9a, 0x23, 0xe6, 0xff, 0xff, 0x82, 0x28, 0xa0, 0x00, 0x20, 0x13, 0xe3, 0x80, 0x00, 0x80,
    0x24, 0x70, 0x00, 0x10, 0x0f, 0xc4, 0xf8, 0x9f, 0x13, 0xe2, 0x7c, 0x4f, 0x89, 0xf1, 0x3e, 0x7f,
    0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc,
    0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3,
    0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf,
    0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe,
};
static const uint8_t kMultiFrame2[93] = {
    0x41, 0x9a, 0x43, 0xe6, 0xff, 0xff, 0x82, 0x28, 0xa0, 0x00, 0x77, 0xc7, 0x00, 0x03, 0x11, 0xc0,
    0x00, 0x40, 0x0f, 0x13, 0xac, 0x4f, 0x89, 0xf1, 0x3e, 0x27, 0xc4, 0xf8, 0x9f, 0x3e, 0xb3, 0xf9,
    0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7,
    0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f,
    0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f,
    0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe0,
};
static const uint8_t kMultiFrame3[91] = {
    0x41, 0x9a, 0x63, 0xe6, 0xff, 0xff, 0x82, 0x28, 0xa0, 0x00, 0xf8, 0xe0, 0x18, 0xe0, 0x00, 0x57,
    0x13, 0x8a, 0xe2, 0x7c, 0x4f, 0x89, 0xf1, 0x3e, 0x27, 0xc4, 0xf9, 0xf1, 0x5c, 0xfe, 0x7f, 0x3f,
    0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe,
    0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9,
    0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7,
    0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf8,
};
static const uint8_t kMultiFrame4[83] = {
    0x41, 0x9a, 0x83, 0xe3, 0x71, 0x40, 0x00, 0x9d, 0x1c, 0x07, 0x13, 0xe2, 0x7c, 0x4f, 0x89, 0xf1,
    0x3e, 0x27, 0xc4, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f,
    0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc,
    0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3,
    0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf,
    0xe7, 0xf3, 0xf8,
};
static const uint8_t kMultiFrame5[85] = {
    0x41, 0x9a, 0xa3, 0xe3, 0x71, 0x40, 0x00, 0xe4, 0x70, 0x07, 0x63, 0x7f, 0xb1, 0x3e, 0x27, 0xc4,
    0xf8, 0x9f, 0x13, 0xe2, 0x7c, 0x5f, 0xf6, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe,
    0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9,
    0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7,
    0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f,
    0xcf, 0xe7, 0xf3, 0xf9, 0xfc,
};
static const uint8_t kMultiFrame6[91] = {
    0x41, 0x9a, 0xc3, 0xe6, 0xff, 0xff, 0x82, 0x28, 0xa0, 0x00, 0x4b, 0xc7, 0x00, 0x03, 0x31, 0xc0,
    0x03, 0x89, 0xde, 0x27, 0xc4, 0xf8, 0x9f, 0x13, 0xe2, 0x7c, 0x4f, 0x9f, 0x79, 0xfc, 0xfe, 0x7f,
    0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc,
    0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3,
    0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf,
    0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf0,
};
static const uint8_t kMultiFrame7[92] = {
    0x41, 0x9a, 0xe3, 0xe6, 0xff, 0xff, 0x82, 0x28, 0xa0, 0x00, 0x7b, 0xc7, 0x00, 0x01, 0x00, 0x58,
    0xe0, 0x00, 0x6b, 0x13, 0xe2, 0x7c, 0x4f, 0x89, 0xf1, 0x3e, 0x27, 0xc4, 0xf9, 0xfc, 0xfe, 0x7f,
    0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc,
    0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3,
    0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf,
    0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf8,
};
static const uint8_t kMultiFrame8[94] = {
    0x41, 0x9b, 0x03, 0xe6, 0xff, 0xff, 0x82, 0x28, 0xa0, 0x00, 0x20, 0x15, 0xe3, 0x80, 0x00, 0x80,
    0x9c, 0x70, 0x00, 0x10, 0x08, 0xc4, 0xf8, 0x9f, 0x13, 0xe2, 0x7c, 0x4f, 0x89, 0xf1, 0x3e, 0x7f,
    0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc,
    0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3,
    0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf,
    0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe,
};
static const uint8_t kMultiFrame9[116] = {
    0x41, 0x9b, 0x23, 0xfc, 0x29, 0x14, 0x03, 0x14, 0x03, 0x14, 0x03, 0x14, 0x03, 0x14, 0x03, 0x14,
    0x03, 0x14, 0x03, 0x14, 0x03, 0x14, 0x03, 0x14, 0x03, 0x14, 0x03, 0x14, 0x03, 0x14, 0x03, 0x14,
    0x03, 0x14, 0x03, 0x14, 0x03, 0x1c, 0x01, 0x8e, 0x01, 0xc6, 0xfe, 0xc4, 0xf8, 0x9f, 0x13, 0xe2,
    0x7c, 0x4f, 0x89, 0xf1, 0x7f, 0xb3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9,
    0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7,
    0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f,
    0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f, 0x3f, 0x9f, 0xcf, 0xe7, 0xf3, 0xf9, 0xfc, 0xfe, 0x7f,
    0x3f, 0x9f, 0xcf, 0xe0,
};

struct NalSlice {
    const uint8_t *data;
    size_t len;
    uint8_t expectY;
    uint8_t expectU;
    uint8_t expectV;
};

static const NalSlice kMultiFrames[10] = {
    {kMultiFrame0, sizeof(kMultiFrame0),  40u, 160u,  90u},
    {kMultiFrame1, sizeof(kMultiFrame1),  60u, 152u,  98u},
    {kMultiFrame2, sizeof(kMultiFrame2),  79u, 144u, 106u},
    {kMultiFrame3, sizeof(kMultiFrame3), 102u, 136u, 114u},
    {kMultiFrame4, sizeof(kMultiFrame4), 120u, 128u, 122u},
    {kMultiFrame5, sizeof(kMultiFrame5), 140u, 121u, 129u},
    {kMultiFrame6, sizeof(kMultiFrame6), 161u, 112u, 138u},
    {kMultiFrame7, sizeof(kMultiFrame7), 180u, 104u, 146u},
    {kMultiFrame8, sizeof(kMultiFrame8), 200u,  96u, 154u},
    {kMultiFrame9, sizeof(kMultiFrame9), 220u,  89u, 162u},
};

/* Verified 1920x1080 Main Profile Level 4.0 H.264 IDR (decodes to NV12 Y=148, U=96, V=176) */
static const uint8_t kFhdSps[24] = {
    0x67, 0x4d, 0x40, 0x28, 0xda, 0x01, 0xe0, 0x08, 0x9f, 0x96, 0x10, 0x00, 0x00, 0x03, 0x00, 0x10,
    0x00, 0x00, 0x03, 0x03, 0xc0, 0xf1, 0x83, 0x2a,
};
static const uint8_t kFhdPps[4] = {
    0x68, 0xef, 0x32, 0xc8,
};
static const uint8_t kFhdIdr[420] = {
    0x65, 0x88, 0x84, 0x3f, 0xfe, 0x24, 0x47, 0xc0, 0x9e, 0xa4, 0xe6, 0x02, 0x8f, 0xc9, 0xcb, 0x83,
    0xa3, 0x04, 0x14, 0x62, 0x56, 0xbc, 0xad, 0x47, 0x12, 0xdc, 0xa7, 0x53, 0x93, 0x70, 0x00, 0x00,
    0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x03, 0x94, 0x3d, 0xc1, 0xbd,
    0xaa, 0x56, 0xe6, 0x39, 0xa0, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x01, 0x81, 0x00, 0x00,
    0x03, 0x00, 0x8a, 0x80, 0x00, 0x00, 0x42, 0xc0, 0x00, 0x00, 0x35, 0x00, 0x00, 0x03, 0x00, 0x32,
    0x40, 0x00, 0x00, 0x38, 0x80, 0x00, 0x00, 0x3f, 0x80, 0x00, 0x00, 0x4c, 0x80, 0x00, 0x00, 0x86,
    0x80, 0x00, 0x01, 0x01, 0x00, 0x00, 0x03, 0x01, 0x8a, 0x00, 0x00, 0x03, 0x03, 0xb0, 0x00, 0x00,
    0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03,
    0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00,
    0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00,
    0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03,
    0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00,
    0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00,
    0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03,
    0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00,
    0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00,
    0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03,
    0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00,
    0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00,
    0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03,
    0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00,
    0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00,
    0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03,
    0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00,
    0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00,
    0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03,
    0x00, 0x00, 0x40, 0x41,
};

/* Verified 128x128 HEVC 8-bit Main IDR (VPS+SPS+PPS+IDR_N_LP, decodes to NV12 Y=142, U=180, V=76) */
static const uint8_t kHevcVps[24] = {
    0x40, 0x01, 0x0c, 0x01, 0xff, 0xff, 0x01, 0x60, 0x00, 0x00, 0x03, 0x00, 0x90, 0x00, 0x00, 0x03,
    0x00, 0x00, 0x03, 0x00, 0x1e, 0xba, 0x02, 0x40,
};
static const uint8_t kHevcSps[40] = {
    0x42, 0x01, 0x01, 0x01, 0x60, 0x00, 0x00, 0x03, 0x00, 0x90, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03,
    0x00, 0x1e, 0xa0, 0x10, 0x20, 0x20, 0x59, 0x6e, 0xa4, 0x93, 0x2b, 0x9a, 0x02, 0x00, 0x00, 0x03,
    0x00, 0x02, 0x00, 0x00, 0x03, 0x00, 0x3c, 0x10,
};
static const uint8_t kHevcPps[6] = {
    0x44, 0x01, 0xc1, 0x71, 0xa1, 0x12,
};
static const uint8_t kHevcIdr[26] = {
    0x28, 0x01, 0xaf, 0x3e, 0xeb, 0x41, 0xe1, 0x67, 0xe1, 0xa0, 0xd9, 0x32, 0x1f, 0xc1, 0x58, 0x7d,
    0x43, 0x46, 0x92, 0x67, 0xa7, 0x6e, 0x22, 0xc4, 0x01, 0x15,
};

static int runDirectProbe() {
    Tb376fcVpuIpcClient client;
    tb376fc_vpu_ipc_init(&client, nullptr);

    int rc = tb376fc_vpu_ipc_open(&client);
    if (rc != 0) {
        std::printf("[vpu_vt_probe:direct] FAIL open rc=%d\n", rc);
        return 1;
    }

    Tb376fcVpuCapsStatus caps{};
    rc = tb376fc_vpu_ipc_get_caps(&client, &caps);
    if (rc != 0) {
        std::printf("[vpu_vt_probe:direct] FAIL get_caps rc=%d\n", rc);
        tb376fc_vpu_ipc_close(&client);
        return 1;
    }
    std::printf("[vpu_vt_probe:direct] caps=0x%08x abi=0x%08x hw=0x%08x fw=%u sess=%u\n",
                caps.caps_mask, caps.abi_version, caps.hw_version,
                caps.fw_booted, caps.active_sessions);

    if (caps.fw_booted == 0u) {
        rc = tb376fc_vpu_ipc_boot_firmware(&client);
        if (rc != 0) {
            std::printf("[vpu_vt_probe:direct] FAIL boot_firmware rc=%d\n", rc);
            tb376fc_vpu_ipc_close(&client);
            return 1;
        }
    }

    Tb376fcVpuSessionConfig cfg{};
    cfg.codec = TB376FC_VPU_CODEC_H264;
    cfg.width = 128u;
    cfg.height = 128u;
    cfg.color_format = TB376FC_VPU_COLOR_NV12_LINEAR;
    cfg.work_mode = TB376FC_VPU_WORK_MODE_2STAGE;
    Tb376fcVpuSessionInfo sinfo{};
    rc = tb376fc_vpu_ipc_create_session(&client, &cfg, &sinfo);
    if (rc != 0) {
        std::printf("[vpu_vt_probe:direct] FAIL create_session rc=%d\n", rc);
        tb376fc_vpu_ipc_close(&client);
        return 1;
    }

    /* Build Annex-B parameter sets + 4-byte AVCC IDR -> Annex-B */
    uint8_t psBuf[64]{};
    size_t psLen = 0u;
    if (tb376fc_iris_vpu_append_annexb_nal(kProbeSps, sizeof(kProbeSps), psBuf, sizeof(psBuf), &psLen) != TB376FC_VPU_OK ||
        tb376fc_iris_vpu_append_annexb_nal(kProbePps, sizeof(kProbePps), psBuf, sizeof(psBuf), &psLen) != TB376FC_VPU_OK) {
        std::printf("[vpu_vt_probe:direct] FAIL pack param sets\n");
        tb376fc_vpu_ipc_close(&client);
        return 1;
    }
    uint8_t avccIdr[4u + sizeof(kProbeIdr)]{};
    const uint32_t idrLen = static_cast<uint32_t>(sizeof(kProbeIdr));
    avccIdr[0] = static_cast<uint8_t>((idrLen >> 24) & 0xffu);
    avccIdr[1] = static_cast<uint8_t>((idrLen >> 16) & 0xffu);
    avccIdr[2] = static_cast<uint8_t>((idrLen >> 8) & 0xffu);
    avccIdr[3] = static_cast<uint8_t>(idrLen & 0xffu);
    std::memcpy(avccIdr + 4u, kProbeIdr, sizeof(kProbeIdr));

    uint8_t annexbBuf[256]{};
    size_t annexbBytes = 0u;
    bool hasIdr = false;
    uint32_t nalCount = 0u;
    if (tb376fc_iris_vpu_avcc_to_annexb(
            TB376FC_VPU_CODEC_H264, psBuf, psLen, avccIdr, sizeof(avccIdr), 4u,
            annexbBuf, sizeof(annexbBuf), &annexbBytes, &hasIdr, &nalCount) != TB376FC_VPU_OK) {
        std::printf("[vpu_vt_probe:direct] FAIL avcc_to_annexb\n");
        tb376fc_vpu_ipc_close(&client);
        return 1;
    }

    Tb376fcVpuDecodeResult res{};
    Tb376fcVpuOutputInfo outInfo{};
    rc = tb376fc_vpu_ipc_decode_frame(
        &client, annexbBuf, annexbBytes, 1000ull,
        TB376FC_VPU_HFI_BUF_FLAG_KEYFRAME | TB376FC_VPU_HFI_BUF_FLAG_EOS,
        &res, &outInfo);
    if (rc != 0) {
        std::printf("[vpu_vt_probe:direct] FAIL decode_frame rc=%d hw_st=%d\n", rc, res.status);
        tb376fc_vpu_ipc_close(&client);
        return 1;
    }

    CFDictionaryRef ioSurfProps = CFDictionaryCreate(
        kCFAllocatorDefault, nullptr, nullptr, 0,
        &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    const void *pbKeys[1] = { kCVPixelBufferIOSurfacePropertiesKey };
    const void *pbVals[1] = { ioSurfProps };
    CFDictionaryRef pbAttrs = ioSurfProps
        ? CFDictionaryCreate(
              kCFAllocatorDefault, pbKeys, pbVals, 1,
              &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks)
        : nullptr;

    CVPixelBufferRef pb = nullptr;
    const CVReturn cvr = CVPixelBufferCreate(
        kCFAllocatorDefault, outInfo.width, outInfo.height,
        kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange, pbAttrs, &pb);
    if (pbAttrs) CFRelease(pbAttrs);
    if (ioSurfProps) CFRelease(ioSurfProps);
    if (cvr != kCVReturnSuccess || !pb) {
        std::printf("[vpu_vt_probe:direct] FAIL CVPixelBufferCreate cvr=%d\n", static_cast<int>(cvr));
        tb376fc_vpu_ipc_close(&client);
        return 1;
    }

    const bool hasIosurf = (CVPixelBufferGetIOSurface(pb) != nullptr);
    CVPixelBufferLockBaseAddress(pb, 0);
    uint8_t *dstY = static_cast<uint8_t *>(CVPixelBufferGetBaseAddressOfPlane(pb, 0));
    uint8_t *dstUv = static_cast<uint8_t *>(CVPixelBufferGetBaseAddressOfPlane(pb, 1));
    const size_t dstYStride = CVPixelBufferGetBytesPerRowOfPlane(pb, 0);
    const size_t dstYH = CVPixelBufferGetHeightOfPlane(pb, 0);
    const size_t dstUvStride = CVPixelBufferGetBytesPerRowOfPlane(pb, 1);
    const size_t dstUvH = CVPixelBufferGetHeightOfPlane(pb, 1);

    const int copyRc = tb376fc_iris_vpu_copy_nv12_to_420v_planes(
        static_cast<const uint8_t *>(client.mapped_va), client.mapped_bytes,
        outInfo.y_offset, outInfo.y_stride,
        outInfo.uv_offset, outInfo.uv_stride,
        outInfo.width, outInfo.height,
        dstY, dstYStride * dstYH, static_cast<uint32_t>(dstYStride),
        dstUv, dstUvStride * dstUvH, static_cast<uint32_t>(dstUvStride));
    const uint8_t y0 = dstY ? dstY[0] : 0u;
    const uint8_t u0 = dstUv ? dstUv[0] : 0u;
    const uint8_t v0 = dstUv ? dstUv[1] : 0u;
    CVPixelBufferUnlockBaseAddress(pb, 0);
    CVPixelBufferRelease(pb);
    tb376fc_vpu_ipc_close(&client);

    if (copyRc != TB376FC_VPU_OK || y0 == 0u || !hasIosurf) {
        std::printf("[vpu_vt_probe:direct] FAIL copyRc=%d iosurf=%d y0=%u uv=(%u,%u)\n",
                    copyRc, hasIosurf ? 1 : 0,
                    static_cast<unsigned>(y0), static_cast<unsigned>(u0), static_cast<unsigned>(v0));
        return 1;
    }
    std::printf("PASS [vpu_vt_probe:direct] sid=%u gen=%u map=%zu iosurf=%d %ux%u bytes=%llu y0=%u uv=(%u,%u)\n",
                sinfo.session_id, outInfo.map_generation, client.mapped_bytes,
                hasIosurf ? 1 : 0,
                outInfo.width, outInfo.height,
                static_cast<unsigned long long>(outInfo.bytes_written),
                static_cast<unsigned>(y0), static_cast<unsigned>(u0), static_cast<unsigned>(v0));
    return 0;
}

struct VtFrameSample {
    OSStatus status = noErr;
    bool hasIosurface = false;
    uint32_t width = 0u;
    uint32_t height = 0u;
    uint8_t y0 = 0u;
    uint8_t yMid = 0u;
    uint8_t yEnd = 0u;
    uint8_t u0 = 0u;
    uint8_t v0 = 0u;
};

struct VtProbeState {
    bool called = false;
    bool hasIosurface = false;
    OSStatus status = noErr;
    uint32_t width = 0u;
    uint32_t height = 0u;
    uint8_t y0 = 0u;
    uint8_t yMid = 0u;
    uint8_t yEnd = 0u;
    uint8_t u0 = 0u;
    uint8_t v0 = 0u;
    std::vector<VtFrameSample> frames;
};

static void vtProbeOutputCallback(
    void *decompressionOutputRefCon,
    void * /*sourceFrameRefCon*/,
    OSStatus status,
    VTDecodeInfoFlags /*infoFlags*/,
    CVImageBufferRef imageBuffer,
    CMTime /*pts*/,
    CMTime /*duration*/) {
    auto *st = static_cast<VtProbeState *>(decompressionOutputRefCon);
    if (!st) return;
    VtFrameSample fs{};
    fs.status = status;
    st->called = true;
    st->status = status;
    if (status == noErr && imageBuffer != nullptr) {
        fs.width = static_cast<uint32_t>(CVPixelBufferGetWidth(imageBuffer));
        fs.height = static_cast<uint32_t>(CVPixelBufferGetHeight(imageBuffer));
        fs.hasIosurface = (CVPixelBufferGetIOSurface(imageBuffer) != nullptr);
        if (CVPixelBufferLockBaseAddress(imageBuffer, kCVPixelBufferLock_ReadOnly) == kCVReturnSuccess) {
            const uint8_t *y = static_cast<const uint8_t *>(CVPixelBufferGetBaseAddressOfPlane(imageBuffer, 0));
            const uint8_t *uv = static_cast<const uint8_t *>(CVPixelBufferGetBaseAddressOfPlane(imageBuffer, 1));
            const size_t yStride = CVPixelBufferGetBytesPerRowOfPlane(imageBuffer, 0);
            if (y && fs.width > 0u && fs.height > 0u && yStride >= fs.width) {
                fs.y0 = y[0];
                fs.yMid = y[(fs.height / 2u) * yStride + (fs.width / 2u)];
                fs.yEnd = y[(fs.height - 1u) * yStride + (fs.width - 1u)];
            }
            if (uv) {
                fs.u0 = uv[0];
                fs.v0 = uv[1];
            }
            CVPixelBufferUnlockBaseAddress(imageBuffer, kCVPixelBufferLock_ReadOnly);
        }
    }
    st->width = fs.width;
    st->height = fs.height;
    st->hasIosurface = fs.hasIosurface;
    st->y0 = fs.y0;
    st->yMid = fs.yMid;
    st->yEnd = fs.yEnd;
    st->u0 = fs.u0;
    st->v0 = fs.v0;
    st->frames.push_back(fs);
}

static bool ensureVtHwSupport(
    const char *tag,
    bool needHevc,
    bool *outAutoH264,
    bool *outAutoHevc) {
    static const char kH8Path[] = "/System/Library/VideoDecoders/H8.videodecoder";
    const bool h8Exists = (access(kH8Path, R_OK) == 0);
    const bool autoH264 = VTIsHardwareDecodeSupported(kCMVideoCodecType_H264);
    const bool autoHevc = VTIsHardwareDecodeSupported(kCMVideoCodecType_HEVC);
    int dlopenOk = -1;
    int32_t regRc = 0;
    if (!autoH264 || !autoHevc) {
        if (h8Exists) {
            void *h = dlopen(kH8Path, RTLD_NOW);
            dlopenOk = (h != nullptr) ? 1 : 0;
            if (!h) {
                const char *err = dlerror();
                std::printf("[vpu_vt_probe:%s] dlopen(%s) err=%s\n", tag, kH8Path, err ? err : "unknown");
            }
        }
        regRc = tb376fc_vpu_vt_register_decoders();
    }
    const bool hwH264 = VTIsHardwareDecodeSupported(kCMVideoCodecType_H264);
    const bool hwHevc = VTIsHardwareDecodeSupported(kCMVideoCodecType_HEVC);
    std::printf("[vpu_vt_probe:%s] h8_file=%d dlopen=%d auto=(%d,%d) reg_rc=%d hw=(%d,%d)\n",
                tag, h8Exists ? 1 : 0, dlopenOk,
                autoH264 ? 1 : 0, autoHevc ? 1 : 0, static_cast<int>(regRc),
                hwH264 ? 1 : 0, hwHevc ? 1 : 0);
    if (outAutoH264) *outAutoH264 = autoH264;
    if (outAutoHevc) *outAutoHevc = autoHevc;
    return needHevc ? hwHevc : hwH264;
}

static OSStatus createHwVtSession(
    CMVideoFormatDescriptionRef fmtDesc,
    VtProbeState *probeSt,
    VTDecompressionSessionRef *outSess,
    bool *outIsHw) {
    const void *specKeys[1] = { kVTVideoDecoderSpecification_RequireHardwareAcceleratedVideoDecoder };
    const void *specVals[1] = { kCFBooleanTrue };
    CFDictionaryRef decSpec = CFDictionaryCreate(
        kCFAllocatorDefault, specKeys, specVals, 1,
        &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);

    const int32_t pixFmt = static_cast<int32_t>(kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange);
    CFNumberRef pixNum = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &pixFmt);
    CFDictionaryRef ioSurfProps = CFDictionaryCreate(
        kCFAllocatorDefault, nullptr, nullptr, 0,
        &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    const void *pbKeys[2] = {
        kCVPixelBufferPixelFormatTypeKey,
        kCVPixelBufferIOSurfacePropertiesKey
    };
    const void *pbVals[2] = { pixNum, ioSurfProps };
    CFDictionaryRef pbAttrs = CFDictionaryCreate(
        kCFAllocatorDefault, pbKeys, pbVals, 2,
        &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);

    VTDecompressionOutputCallbackRecord cbRec{};
    cbRec.decompressionOutputCallback = vtProbeOutputCallback;
    cbRec.decompressionOutputRefCon = probeSt;

    VTDecompressionSessionRef sess = nullptr;
    const OSStatus st = VTDecompressionSessionCreate(
        kCFAllocatorDefault, fmtDesc, decSpec, pbAttrs, &cbRec, &sess);
    if (decSpec) CFRelease(decSpec);
    if (pbAttrs) CFRelease(pbAttrs);
    if (ioSurfProps) CFRelease(ioSurfProps);
    if (pixNum) CFRelease(pixNum);
    if (st != noErr || !sess) {
        return (st != noErr) ? st : kVTAllocationFailedErr;
    }

    CFBooleanRef usingHw = nullptr;
    (void)VTSessionCopyProperty(
        sess, kVTDecompressionPropertyKey_UsingHardwareAcceleratedVideoDecoder,
        kCFAllocatorDefault, &usingHw);
    if (outIsHw) *outIsHw = (usingHw != nullptr && CFBooleanGetValue(usingHw));
    if (usingHw) CFRelease(usingHw);
    *outSess = sess;
    return noErr;
}

static OSStatus decodeLengthPrefixedNal(
    VTDecompressionSessionRef sess,
    CMVideoFormatDescriptionRef fmtDesc,
    const uint8_t *nalData,
    size_t nalLen,
    int64_t ptsUs,
    bool isKeyframe) {
    std::vector<uint8_t> avcc(4u + nalLen, 0u);
    const uint32_t n32 = static_cast<uint32_t>(nalLen);
    avcc[0] = static_cast<uint8_t>((n32 >> 24) & 0xffu);
    avcc[1] = static_cast<uint8_t>((n32 >> 16) & 0xffu);
    avcc[2] = static_cast<uint8_t>((n32 >> 8) & 0xffu);
    avcc[3] = static_cast<uint8_t>(n32 & 0xffu);
    std::memcpy(avcc.data() + 4u, nalData, nalLen);

    CMBlockBufferRef blockBuf = nullptr;
    OSStatus st = CMBlockBufferCreateWithMemoryBlock(
        kCFAllocatorDefault, avcc.data(), avcc.size(), kCFAllocatorNull,
        nullptr, 0u, avcc.size(), 0u, &blockBuf);
    CMSampleBufferRef sampleBuf = nullptr;
    if (st == noErr && blockBuf != nullptr) {
        CMSampleTimingInfo timing{};
        timing.duration = CMTimeMake(1, 30);
        timing.presentationTimeStamp = CMTimeMake(ptsUs, 1000000);
        timing.decodeTimeStamp = kCMTimeInvalid;
        const size_t sampleSize = avcc.size();
        st = CMSampleBufferCreateReady(
            kCFAllocatorDefault, blockBuf, fmtDesc, 1, 1, &timing, 1, &sampleSize, &sampleBuf);
        if (st == noErr && sampleBuf != nullptr && !isKeyframe) {
            CFArrayRef arr = CMSampleBufferGetSampleAttachmentsArray(sampleBuf, true);
            if (arr && CFArrayGetCount(arr) > 0) {
                CFMutableDictionaryRef d = const_cast<CFMutableDictionaryRef>(
                    static_cast<CFDictionaryRef>(CFArrayGetValueAtIndex(arr, 0)));
                if (d) {
                    CFDictionarySetValue(d, kCMSampleAttachmentKey_NotSync, kCFBooleanTrue);
                }
            }
        }
    }
    VTDecodeInfoFlags infoFlags = 0u;
    if (st == noErr && sampleBuf != nullptr) {
        st = VTDecompressionSessionDecodeFrame(sess, sampleBuf, 0u, nullptr, &infoFlags);
        if (st == noErr) {
            st = VTDecompressionSessionWaitForAsynchronousFrames(sess);
        }
    }
    if (sampleBuf) CFRelease(sampleBuf);
    if (blockBuf) CFRelease(blockBuf);
    return st;
}

static int runVtProbe() {
    bool autoH264 = false, autoHevc = false;
    if (!ensureVtHwSupport("vt", false, &autoH264, &autoHevc)) {
        return 1;
    }

    const uint8_t *psPtrs[2] = { kProbeSps, kProbePps };
    const size_t psSizes[2] = { sizeof(kProbeSps), sizeof(kProbePps) };
    CMVideoFormatDescriptionRef fmtDesc = nullptr;
    OSStatus st = CMVideoFormatDescriptionCreateFromH264ParameterSets(
        kCFAllocatorDefault, 2u, psPtrs, psSizes, 4, &fmtDesc);
    if (st != noErr || !fmtDesc) {
        std::printf("[vpu_vt_probe:vt] FAIL CreateFromH264ParameterSets st=%d\n", static_cast<int>(st));
        return 1;
    }

    VtProbeState probeSt{};
    VTDecompressionSessionRef sess = nullptr;
    bool isHw = false;
    st = createHwVtSession(fmtDesc, &probeSt, &sess, &isHw);
    if (st != noErr || !sess) {
        std::printf("[vpu_vt_probe:vt] FAIL VTDecompressionSessionCreate st=%d\n", static_cast<int>(st));
        CFRelease(fmtDesc);
        return 1;
    }

    st = decodeLengthPrefixedNal(sess, fmtDesc, kProbeIdr, sizeof(kProbeIdr), 1000, true);
    if (st == noErr) {
        (void)VTDecompressionSessionFinishDelayedFrames(sess);
        (void)VTDecompressionSessionWaitForAsynchronousFrames(sess);
    }
    VTDecompressionSessionInvalidate(sess);
    CFRelease(sess);
    CFRelease(fmtDesc);

    if (st != noErr || !probeSt.called || probeSt.status != noErr || !isHw || !probeSt.hasIosurface) {
        std::printf("[vpu_vt_probe:vt] FAIL st=%d called=%d cb_st=%d is_hw=%d iosurf=%d\n",
                    static_cast<int>(st), probeSt.called ? 1 : 0,
                    static_cast<int>(probeSt.status), isHw ? 1 : 0,
                    probeSt.hasIosurface ? 1 : 0);
        return 1;
    }
    std::printf("PASS [vpu_vt_probe:vt] auto=(%d,%d) hw=%d iosurf=%d %ux%u y0=%u uv=(%u,%u)\n",
                autoH264 ? 1 : 0, autoHevc ? 1 : 0,
                isHw ? 1 : 0, probeSt.hasIosurface ? 1 : 0,
                probeSt.width, probeSt.height,
                static_cast<unsigned>(probeSt.y0),
                static_cast<unsigned>(probeSt.u0),
                static_cast<unsigned>(probeSt.v0));
    return 0;
}

static int runMultiProbe() {
    bool autoH264 = false, autoHevc = false;
    if (!ensureVtHwSupport("multi", false, &autoH264, &autoHevc)) {
        return 1;
    }

    uint32_t sessBefore = 0u;
    (void)queryActiveSessions(&sessBefore);

    const uint8_t *psPtrs[2] = { kMultiSps, kMultiPps };
    const size_t psSizes[2] = { sizeof(kMultiSps), sizeof(kMultiPps) };
    CMVideoFormatDescriptionRef fmtDesc = nullptr;
    OSStatus st = CMVideoFormatDescriptionCreateFromH264ParameterSets(
        kCFAllocatorDefault, 2u, psPtrs, psSizes, 4, &fmtDesc);
    if (st != noErr || !fmtDesc) {
        std::printf("[vpu_vt_probe:multi] FAIL CreateFromH264ParameterSets st=%d\n", static_cast<int>(st));
        return 1;
    }

    VtProbeState probeSt{};
    VTDecompressionSessionRef sess = nullptr;
    bool isHw = false;
    st = createHwVtSession(fmtDesc, &probeSt, &sess, &isHw);
    if (st != noErr || !sess) {
        std::printf("[vpu_vt_probe:multi] FAIL VTDecompressionSessionCreate st=%d\n", static_cast<int>(st));
        CFRelease(fmtDesc);
        return 1;
    }

    double totalMs = 0.0;
    double maxMs = 0.0;
    for (uint32_t i = 0u; i < 10u; ++i) {
        const double t0 = monoNowMs();
        st = decodeLengthPrefixedNal(
            sess, fmtDesc, kMultiFrames[i].data, kMultiFrames[i].len,
            static_cast<int64_t>(i) * 33333LL, (i == 0u));
        const double dt = monoNowMs() - t0;
        totalMs += dt;
        if (dt > maxMs) maxMs = dt;
        if (st != noErr) {
            std::printf("[vpu_vt_probe:multi] FAIL frame=%u st=%d dt_ms=%.2f\n", i, static_cast<int>(st), dt);
            break;
        }
    }

    if (st == noErr) {
        (void)VTDecompressionSessionFinishDelayedFrames(sess);
        (void)VTDecompressionSessionWaitForAsynchronousFrames(sess);
    }
    VTDecompressionSessionInvalidate(sess);
    CFRelease(sess);
    CFRelease(fmtDesc);

    uint32_t sessAfter = 0u;
    waitActiveSessionsAtMost(sessBefore, &sessAfter);
    const bool leaked = (sessAfter > sessBefore);

    uint32_t ioSurfCount = 0u;
    bool pixelsOk = (probeSt.frames.size() == 10u);
    for (size_t i = 0u; i < probeSt.frames.size() && i < 10u; ++i) {
        const VtFrameSample &f = probeSt.frames[i];
        if (f.hasIosurface) ++ioSurfCount;
        if (f.status != noErr || !f.hasIosurface || f.width != 128u || f.height != 128u ||
            !pixelNear(f.y0, kMultiFrames[i].expectY, 6) ||
            !pixelNear(f.u0, kMultiFrames[i].expectU, 6) ||
            !pixelNear(f.v0, kMultiFrames[i].expectV, 6) ||
            (i > 0u && f.y0 <= probeSt.frames[i - 1u].y0)) {
            pixelsOk = false;
            std::printf("[vpu_vt_probe:multi] FAIL frame[%zu] st=%d iosurf=%d %ux%u got=(%u,%u,%u) exp=(%u,%u,%u)\n",
                        i, static_cast<int>(f.status), f.hasIosurface ? 1 : 0, f.width, f.height,
                        static_cast<unsigned>(f.y0), static_cast<unsigned>(f.u0), static_cast<unsigned>(f.v0),
                        static_cast<unsigned>(kMultiFrames[i].expectY),
                        static_cast<unsigned>(kMultiFrames[i].expectU),
                        static_cast<unsigned>(kMultiFrames[i].expectV));
        }
    }

    if (st != noErr || !isHw || !pixelsOk || leaked) {
        std::printf("[vpu_vt_probe:multi] FAIL st=%d hw=%d frames=%zu/10 iosurf=%u leak=%d sess=(%u->%u)\n",
                    static_cast<int>(st), isHw ? 1 : 0, probeSt.frames.size(),
                    ioSurfCount, leaked ? 1 : 0, sessBefore, sessAfter);
        return 1;
    }
    std::printf("PASS [vpu_vt_probe:multi] frames=%zu/10 hw=%d iosurf=%u/10 128x128 y=[%u..%u] total_ms=%.2f avg_ms=%.2f max_ms=%.2f leak=0\n",
                probeSt.frames.size(), isHw ? 1 : 0, ioSurfCount,
                static_cast<unsigned>(probeSt.frames.front().y0),
                static_cast<unsigned>(probeSt.frames.back().y0),
                totalMs, totalMs / 10.0, maxMs);
    return 0;
}

static int run1080pProbe() {
    bool autoH264 = false, autoHevc = false;
    if (!ensureVtHwSupport("1080p", false, &autoH264, &autoHevc)) {
        return 1;
    }

    uint32_t sessBefore = 0u;
    (void)queryActiveSessions(&sessBefore);

    const uint8_t *psPtrs[2] = { kFhdSps, kFhdPps };
    const size_t psSizes[2] = { sizeof(kFhdSps), sizeof(kFhdPps) };
    CMVideoFormatDescriptionRef fmtDesc = nullptr;
    OSStatus st = CMVideoFormatDescriptionCreateFromH264ParameterSets(
        kCFAllocatorDefault, 2u, psPtrs, psSizes, 4, &fmtDesc);
    if (st != noErr || !fmtDesc) {
        std::printf("[vpu_vt_probe:1080p] FAIL CreateFromH264ParameterSets st=%d\n", static_cast<int>(st));
        return 1;
    }

    VtProbeState probeSt{};
    VTDecompressionSessionRef sess = nullptr;
    bool isHw = false;
    st = createHwVtSession(fmtDesc, &probeSt, &sess, &isHw);
    if (st != noErr || !sess) {
        std::printf("[vpu_vt_probe:1080p] FAIL VTDecompressionSessionCreate st=%d\n", static_cast<int>(st));
        CFRelease(fmtDesc);
        return 1;
    }

    const double t0 = monoNowMs();
    st = decodeLengthPrefixedNal(sess, fmtDesc, kFhdIdr, sizeof(kFhdIdr), 1000, true);
    const double dtMs = monoNowMs() - t0;

    if (st == noErr) {
        (void)VTDecompressionSessionFinishDelayedFrames(sess);
        (void)VTDecompressionSessionWaitForAsynchronousFrames(sess);
    }
    VTDecompressionSessionInvalidate(sess);
    CFRelease(sess);
    CFRelease(fmtDesc);

    uint32_t sessAfter = 0u;
    waitActiveSessionsAtMost(sessBefore, &sessAfter);
    const bool leaked = (sessAfter > sessBefore);

    const bool pxOk =
        probeSt.called && probeSt.status == noErr && probeSt.hasIosurface &&
        probeSt.width == 1920u && probeSt.height == 1080u &&
        pixelNear(probeSt.y0, 148u, 6) &&
        pixelNear(probeSt.yMid, 148u, 6) &&
        pixelNear(probeSt.yEnd, 148u, 6) &&
        pixelNear(probeSt.u0, 96u, 6) &&
        pixelNear(probeSt.v0, 176u, 6);

    if (st != noErr || !isHw || !pxOk || leaked) {
        std::printf("[vpu_vt_probe:1080p] FAIL st=%d cb_st=%d hw=%d iosurf=%d %ux%u y=(%u,%u,%u) uv=(%u,%u) ms=%.2f leak=%d\n",
                    static_cast<int>(st), static_cast<int>(probeSt.status), isHw ? 1 : 0,
                    probeSt.hasIosurface ? 1 : 0, probeSt.width, probeSt.height,
                    static_cast<unsigned>(probeSt.y0), static_cast<unsigned>(probeSt.yMid),
                    static_cast<unsigned>(probeSt.yEnd), static_cast<unsigned>(probeSt.u0),
                    static_cast<unsigned>(probeSt.v0), dtMs, leaked ? 1 : 0);
        return 1;
    }
    std::printf("PASS [vpu_vt_probe:1080p] hw=%d iosurf=%d %ux%u y=(%u,%u,%u) uv=(%u,%u) ms=%.2f leak=0\n",
                isHw ? 1 : 0, probeSt.hasIosurface ? 1 : 0, probeSt.width, probeSt.height,
                static_cast<unsigned>(probeSt.y0), static_cast<unsigned>(probeSt.yMid),
                static_cast<unsigned>(probeSt.yEnd), static_cast<unsigned>(probeSt.u0),
                static_cast<unsigned>(probeSt.v0), dtMs);
    return 0;
}

static int runHevcProbe() {
    bool autoH264 = false, autoHevc = false;
    if (!ensureVtHwSupport("hevc", true, &autoH264, &autoHevc)) {
        return 1;
    }

    uint32_t sessBefore = 0u;
    (void)queryActiveSessions(&sessBefore);

    const uint8_t *psPtrs[3] = { kHevcVps, kHevcSps, kHevcPps };
    const size_t psSizes[3] = { sizeof(kHevcVps), sizeof(kHevcSps), sizeof(kHevcPps) };
    CMVideoFormatDescriptionRef fmtDesc = nullptr;
    OSStatus st = CMVideoFormatDescriptionCreateFromHEVCParameterSets(
        kCFAllocatorDefault, 3u, psPtrs, psSizes, 4, nullptr, &fmtDesc);
    if (st != noErr || !fmtDesc) {
        std::printf("[vpu_vt_probe:hevc] FAIL CreateFromHEVCParameterSets st=%d\n", static_cast<int>(st));
        return 1;
    }

    VtProbeState probeSt{};
    VTDecompressionSessionRef sess = nullptr;
    bool isHw = false;
    st = createHwVtSession(fmtDesc, &probeSt, &sess, &isHw);
    if (st != noErr || !sess) {
        std::printf("[vpu_vt_probe:hevc] FAIL VTDecompressionSessionCreate st=%d\n", static_cast<int>(st));
        CFRelease(fmtDesc);
        return 1;
    }

    const double t0 = monoNowMs();
    st = decodeLengthPrefixedNal(sess, fmtDesc, kHevcIdr, sizeof(kHevcIdr), 1000, true);
    const double dtMs = monoNowMs() - t0;

    if (st == noErr) {
        (void)VTDecompressionSessionFinishDelayedFrames(sess);
        (void)VTDecompressionSessionWaitForAsynchronousFrames(sess);
    }
    VTDecompressionSessionInvalidate(sess);
    CFRelease(sess);
    CFRelease(fmtDesc);

    uint32_t sessAfter = 0u;
    waitActiveSessionsAtMost(sessBefore, &sessAfter);
    const bool leaked = (sessAfter > sessBefore);

    const bool pxOk =
        probeSt.called && probeSt.status == noErr && probeSt.hasIosurface &&
        probeSt.width == 128u && probeSt.height == 128u &&
        pixelNear(probeSt.y0, 142u, 6) &&
        pixelNear(probeSt.yMid, 142u, 6) &&
        pixelNear(probeSt.u0, 180u, 6) &&
        pixelNear(probeSt.v0, 76u, 6);

    if (st != noErr || !isHw || !pxOk || leaked) {
        std::printf("[vpu_vt_probe:hevc] FAIL st=%d cb_st=%d hw=%d iosurf=%d %ux%u y=(%u,%u) uv=(%u,%u) ms=%.2f leak=%d\n",
                    static_cast<int>(st), static_cast<int>(probeSt.status), isHw ? 1 : 0,
                    probeSt.hasIosurface ? 1 : 0, probeSt.width, probeSt.height,
                    static_cast<unsigned>(probeSt.y0), static_cast<unsigned>(probeSt.yMid),
                    static_cast<unsigned>(probeSt.u0), static_cast<unsigned>(probeSt.v0),
                    dtMs, leaked ? 1 : 0);
        return 1;
    }
    std::printf("PASS [vpu_vt_probe:hevc] auto=(%d,%d) hw=%d iosurf=%d %ux%u y=(%u,%u) uv=(%u,%u) ms=%.2f leak=0\n",
                autoH264 ? 1 : 0, autoHevc ? 1 : 0, isHw ? 1 : 0,
                probeSt.hasIosurface ? 1 : 0, probeSt.width, probeSt.height,
                static_cast<unsigned>(probeSt.y0), static_cast<unsigned>(probeSt.yMid),
                static_cast<unsigned>(probeSt.u0), static_cast<unsigned>(probeSt.v0), dtMs);
    return 0;
}

}  // namespace

int main(int argc, char **argv) {
    bool doDirect = true;
    bool doVt = false;
    bool doMulti = false;
    bool do1080p = false;
    bool doHevc = false;

    const char *modeArg = nullptr;
    if (argc >= 3 && std::strcmp(argv[1], "--mode") == 0) {
        modeArg = argv[2];
    } else if (argc >= 2) {
        const char *a = argv[1];
        if (std::strncmp(a, "--mode=", 7) == 0) {
            modeArg = a + 7;
        } else if (std::strcmp(a, "--vt") == 0) {
            modeArg = "vt";
        } else if (std::strcmp(a, "--all") == 0) {
            modeArg = "all";
        } else if (std::strcmp(a, "--direct") == 0) {
            modeArg = "direct";
        } else if (std::strcmp(a, "--multi") == 0) {
            modeArg = "multi";
        } else if (std::strcmp(a, "--1080p") == 0) {
            modeArg = "1080p";
        } else if (std::strcmp(a, "--hevc") == 0) {
            modeArg = "hevc";
        } else if (std::strcmp(a, "--full") == 0) {
            modeArg = "full";
        }
    }

    if (modeArg != nullptr) {
        doDirect = false;
        if (std::strcmp(modeArg, "direct") == 0) {
            doDirect = true;
        } else if (std::strcmp(modeArg, "vt") == 0) {
            doVt = true;
        } else if (std::strcmp(modeArg, "all") == 0) {
            doDirect = true;
            doVt = true;
        } else if (std::strcmp(modeArg, "multi") == 0) {
            doMulti = true;
        } else if (std::strcmp(modeArg, "1080p") == 0) {
            do1080p = true;
        } else if (std::strcmp(modeArg, "hevc") == 0) {
            doHevc = true;
        } else if (std::strcmp(modeArg, "full") == 0) {
            doDirect = true;
            doVt = true;
            doMulti = true;
            do1080p = true;
            doHevc = true;
        } else {
            std::printf("[vpu_vt_probe] FAIL unknown mode '%s'\n", modeArg);
            return 2;
        }
    }

    int rc = 0;
    if (doDirect) rc |= runDirectProbe();
    if (doVt) rc |= runVtProbe();
    if (doMulti) rc |= runMultiProbe();
    if (do1080p) rc |= run1080pProbe();
    if (doHevc) rc |= runHevcProbe();
    return rc;
}
