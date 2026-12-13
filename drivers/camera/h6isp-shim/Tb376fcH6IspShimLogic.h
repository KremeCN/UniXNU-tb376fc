/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Pure-C helper logic shared between Tb376fcH6IspShim.m (arm64e cameracaptured shim)
 * and test_camera_ext.cpp (host ASan+UBSan unit tests). Strict ISO C11 & C++20 clean. */
#ifndef TB376FC_H6ISP_SHIM_LOGIC_H
#define TB376FC_H6ISP_SHIM_LOGIC_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* CoreVideo 4CC helpers */
#define TB376FC_4CC(a, b, c, d) \
    (((uint32_t)(uint8_t)(a) << 24) | ((uint32_t)(uint8_t)(b) << 16) | \
     ((uint32_t)(uint8_t)(c) << 8)  | ((uint32_t)(uint8_t)(d)))

/* Returns non-zero for Apple M4 Universal Lossless ('&'), Universal Lossy ('-','/','|'),
 * and HTPC ('q') compressed pixel formats that Adreno metal2vulkan does not support. */
static inline int tb376fc_is_apple_compressed_4cc(uint32_t fmt) {
    const uint8_t c0 = (uint8_t)((fmt >> 24) & 0xffU);
    return (c0 == (uint8_t)'&' ||
            c0 == (uint8_t)'-' ||
            c0 == (uint8_t)'/' ||
            c0 == (uint8_t)'|' ||
            c0 == (uint8_t)'q') ? 1 : 0;
}

/* Maps any Apple compressed 4CC (e.g. FaceTime's single-format '-8v0') to its exact
 * uncompressed CoreVideo equivalent (matching CMCapture _FigCaptureUncompressedPixelFormatForPixelFormat).
 * Uncompressed inputs are returned unchanged. */
static inline uint32_t tb376fc_uncompressed_4cc(uint32_t fmt) {
    if (!tb376fc_is_apple_compressed_4cc(fmt)) {
        return fmt;
    }
    const uint32_t lo = fmt & 0x00ffffffU;
    switch (lo) {
        case 0x00387630U: /* '8v0' -> '420v' (8-bit 4:2:0 video range) */
            return TB376FC_4CC('4', '2', '0', 'v');
        case 0x00386630U: /* '8f0' -> '420f' (8-bit 4:2:0 full range) */
            return TB376FC_4CC('4', '2', '0', 'f');
        case 0x00424741U: /* 'BGA' -> 'BGRA' */
            return TB376FC_4CC('B', 'G', 'R', 'A');
        case 0x00787630U: /* 'xv0' -> 'x420' (10-bit 4:2:0 video range) */
            return TB376FC_4CC('x', '4', '2', '0');
        case 0x00786630U: /* 'xf0' -> 'xf20' (10-bit 4:2:0 full range) */
            return TB376FC_4CC('x', 'f', '2', '0');
        case 0x00783232U: /* 'x22' -> 'x422' (10-bit 4:2:2 video range) */
            return TB376FC_4CC('x', '4', '2', '2');
        case 0x00786632U: /* 'xf2' -> 'xf22' (10-bit 4:2:2 full range) */
            return TB376FC_4CC('x', 'f', '2', '2');
        case 0x00783434U: /* 'x44' -> 'x444' (10-bit 4:4:4 video range) */
            return TB376FC_4CC('x', '4', '4', '4');
        case 0x00786634U: /* 'xf4' -> 'xf44' (10-bit 4:4:4 full range) */
            return TB376FC_4CC('x', 'f', '4', '4');
        case 0x00686630U: /* 'hf0' -> 'hf20' (16-bit half-float 4:2:0) */
            return TB376FC_4CC('h', 'f', '2', '0');
        case 0x00387632U: /* '8v2' -> '422v' (8-bit 4:2:2 video range) */
            return TB376FC_4CC('4', '2', '2', 'v');
        case 0x00386632U: /* '8f2' -> '422f' (8-bit 4:2:2 full range) */
            return TB376FC_4CC('4', '2', '2', 'f');
        default:
            /* Safe fallback for any unrecognized Apple compressed 4CC */
            return TB376FC_4CC('4', '2', '0', 'v');
    }
}

/* Client-visible FigCaptureSourceDeviceType for TB376FC cameras:
 *   - Rear  (pos == 1, OV13B10) -> 2 (AVCaptureDeviceTypeBuiltInWideAngleCamera)
 *   - Front (pos == 2, GC08A8)  -> 2 (AVCaptureDeviceTypeBuiltInWideAngleCamera)
 * Using WideAngle(2) for BOTH Rear and Front avoids iPadOS 27 BuiltInUltraWideCamera(7)
 * CenterStage/virtual-device requirements that caused AVFCapture/FaceTime (avconferenced)
 * to reject Front switching (uc open slot=0 never fired on DeviceType=7), while still
 * letting Code Scanner pick Rear pos=1 WideAngle(2) and FaceTime discover/switch Front<->Rear. */
static inline int tb376fc_client_devtype_for_position(int pos) {
    if (pos == 1 || pos == 2) {
        return 2;
    }
    return 0;
}

/* Returns non-zero if client-sent underlyingDeviceType was rewritten by Hook 1 and must
 * be normalized back to 15 (External) when paired with our server-side DeviceType=15 source. */
static inline int tb376fc_is_mapped_client_udt(int udt) {
    return (udt == 2 || udt == 7) ? 1 : 0;
}

/* Exact whitespace-delimited token check in kern.bootargs (e.g. "tb376fc-e2e-probe=1"). */
static inline int tb376fc_bootargs_has_flag(const char *bootargs, const char *flag) {
    if (!bootargs || !flag || flag[0] == '\0') {
        return 0;
    }
    size_t flen = 0U;
    while (flag[flen] != '\0') {
        flen += 1U;
    }
    const char *p = bootargs;
    while (*p != '\0') {
        while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') {
            ++p;
        }
        if (*p == '\0') {
            break;
        }
        const char *tok = p;
        while (*p != '\0' && *p != ' ' && *p != '\t' && *p != '\r' && *p != '\n') {
            ++p;
        }
        if ((size_t)(p - tok) == flen) {
            size_t k = 0U;
            while (k < flen && tok[k] == flag[k]) {
                k += 1U;
            }
            if (k == flen) {
                return 1;
            }
        }
    }
    return 0;
}

/* Abbreviate CMCapture BWGraph node class names (strip leading "BW"/"Fig" & trailing "Node")
 * so full active graph topologies fit in a single <= 151 B E2E log line. Returns output len. */
static inline size_t tb376fc_abbreviate_bw_node_name(const char *cls_name, char *out, size_t out_cap) {
    if (!out || out_cap == 0U) {
        return 0U;
    }
    out[0] = '\0';
    if (!cls_name || cls_name[0] == '\0') {
        return 0U;
    }
    const char *s = cls_name;
    size_t len = 0U;
    while (s[len] != '\0') {
        len += 1U;
    }
    if (len > 2U && s[0] == 'B' && s[1] == 'W') {
        s += 2U;
        len -= 2U;
    } else if (len > 3U && s[0] == 'F' && s[1] == 'i' && s[2] == 'g') {
        s += 3U;
        len -= 3U;
    }
    if (len > 4U &&
        s[len - 4U] == 'N' && s[len - 3U] == 'o' &&
        s[len - 2U] == 'd' && s[len - 1U] == 'e') {
        len -= 4U;
    }
    if (len > 20U) {
        len = 20U;
    }
    if (len >= out_cap) {
        len = out_cap - 1U;
    }
    for (size_t i = 0U; i < len; ++i) {
        out[i] = s[i];
    }
    out[len] = '\0';
    return len;
}

/* Signed exit latency in ms: (now_ns - pts_ns) / 1e6, clamped to [-999999, 999999].
 * Negative values immediately expose future-dated PTS; positive values measure standing lag. */
static inline int32_t tb376fc_sink_age_ms(int64_t now_ns, int64_t pts_ns) {
    int64_t diff_ms = (now_ns - pts_ns) / INT64_C(1000000);
    if (diff_ms > INT64_C(999999)) {
        return 999999;
    }
    if (diff_ms < INT64_C(-999999)) {
        return -999999;
    }
    return (int32_t)diff_ms;
}

/* Zero-ANE VideoEffects policy for TB376FC (SM8735P has no Apple Neural Engine):
 * ALWAYS disables neural VideoEffects (BackgroundBlur/Portrait, StudioLight,
 * ReactionEffects, BackgroundReplacement, CinematicFraming/CenterStage) in BOTH
 * verify & prod boots unless opt-in kill-switch `tb376fc-cam-vfx=1` is set. */
static inline int tb376fc_cam_vfx_disabled_for_bootargs(const char *bootargs) {
    return tb376fc_bootargs_has_flag(bootargs, "tb376fc-cam-vfx=1") ? 0 : 1;
}

static inline int tb376fc_ascii_lower(int c) {
    return (c >= 'A' && c <= 'Z') ? (c - 'A' + 'a') : c;
}

static inline int tb376fc_eq_ci(const char *a, const char *b) {
    if (!a || !b) {
        return 0;
    }
    size_t i = 0U;
    while (a[i] != '\0' && b[i] != '\0') {
        if (tb376fc_ascii_lower((unsigned char)a[i]) !=
            tb376fc_ascii_lower((unsigned char)b[i])) {
            return 0;
        }
        i += 1U;
    }
    return (a[i] == '\0' && b[i] == '\0') ? 1 : 0;
}

static inline int tb376fc_contains_ci(const char *hay, const char *needle) {
    if (!hay || !needle || needle[0] == '\0') {
        return 0;
    }
    for (size_t i = 0U; hay[i] != '\0'; ++i) {
        size_t j = 0U;
        while (needle[j] != '\0' && hay[i + j] != '\0' &&
               tb376fc_ascii_lower((unsigned char)hay[i + j]) ==
               tb376fc_ascii_lower((unsigned char)needle[j])) {
            j += 1U;
        }
        if (needle[j] == '\0') {
            return 1;
        }
    }
    return 0;
}

static inline int tb376fc_has_vfx_stem_ci(const char *s) {
    if (!s || s[0] == '\0') {
        return 0;
    }
    /* Exclude still-photo PortraitEffectsMatte* and UnavailableReasons* keys/selectors. */
    if (tb376fc_contains_ci(s, "matte") || tb376fc_contains_ci(s, "unavailable")) {
        return 0;
    }
    return (tb376fc_contains_ci(s, "backgroundblur") ||
            tb376fc_contains_ci(s, "studiolight") ||
            tb376fc_contains_ci(s, "reactioneffect") ||
            tb376fc_contains_ci(s, "backgroundreplacement") ||
            tb376fc_contains_ci(s, "portraiteffect") ||
            tb376fc_contains_ci(s, "cinematicframing") ||
            tb376fc_contains_ci(s, "centerstage")) ? 1 : 0;
}

/* Matches 0-arg BOOL format/parameter capability getters (e.g. isBackgroundBlurSupported*). */
static inline int tb376fc_is_vfx_support_sel(const char *sel) {
    return (tb376fc_has_vfx_stem_ci(sel) &&
            tb376fc_contains_ci(sel, "supported")) ? 1 : 0;
}

/* Matches 0-arg BOOL source/session/pipeline config getters forced to NO on non-ANE TB376FC. */
static inline int tb376fc_is_vfx_config_getter_sel(const char *sel) {
    if (!sel) {
        return 0;
    }
    if (tb376fc_has_vfx_stem_ci(sel) &&
        (tb376fc_contains_ci(sel, "enabled") || tb376fc_contains_ci(sel, "supported"))) {
        return 1;
    }
    return (tb376fc_eq_ci(sel, "gesturesEnabled") ||
            tb376fc_eq_ci(sel, "isGesturesEnabled")) ? 1 : 0;
}

/* Matches 1-arg BOOL source/session/pipeline config setters clamped to NO on non-ANE TB376FC. */
static inline int tb376fc_is_vfx_config_setter_sel(const char *sel) {
    if (!sel || sel[0] != 's' || sel[1] != 'e' || sel[2] != 't') {
        return 0;
    }
    if (tb376fc_has_vfx_stem_ci(sel) && tb376fc_contains_ci(sel, "enabled:")) {
        return 1;
    }
    return tb376fc_eq_ci(sel, "setGesturesEnabled:") ? 1 : 0;
}

/* Matches NSNumber capability/flag keys in attributesDictionary / _formatDictionary. */
static inline int tb376fc_is_vfx_bool_dict_key(const char *key) {
    return (tb376fc_has_vfx_stem_ci(key) &&
            (tb376fc_contains_ci(key, "supported") ||
             tb376fc_contains_ci(key, "enabled") ||
             tb376fc_contains_ci(key, "available"))) ? 1 : 0;
}

/* Stale-frame drop guard on BWPixelTransferNode: default ON in BOTH verify & prod;
 * opt-out kill-switch `tb376fc-cam-drop-stale=0` in kern.bootargs disables it. */
static inline int tb376fc_cam_drop_stale_enabled_for_bootargs(const char *bootargs) {
    return tb376fc_bootargs_has_flag(bootargs, "tb376fc-cam-drop-stale=0") ? 0 : 1;
}

#define TB376FC_PTX_STALE_MIN_AGE_MS  75
#define TB376FC_PTX_STALE_MAX_AGE_MS  5000
#define TB376FC_PTX_ACTIVE_MAX_DT_MS  200
#define TB376FC_PTX_MAX_CONSEC_DROPS  2U

typedef struct Tb376fcPtxDropState {
    int64_t  last_now_ns;
    uint32_t consec_drops;
    uint32_t total_drops;
    uint32_t total_passes;
    int64_t  drop_age_sum_ms;
    int32_t  drop_age_max_ms;
    uint32_t drop_age_cnt;
} Tb376fcPtxDropState;

/* Decide whether BWPixelTransferNode should drop an incoming video sample buffer BEFORE
 * GPU/VTPixelTransfer submission to bound standing FIFO lag during GPU contention.
 * Drops ONLY when ALL hold:
 *   1) enabled != 0
 *   2) has_image_buf != 0 && is_still_capture == 0 (never drop metadata / EOF / still captures)
 *   3) pts_valid != 0 && 75 ms < age_ms < 5000 ms
 *   4) active video stream: last_now_ns > 0 && now_ns >= last_now_ns && dt_ms < 200 ms
 *   5) anti-starvation floor: consec_drops < 2 (>= 10 FPS hard floor, zero blackout risk)
 * Returns 1 to drop, 0 to pass through. */
static inline int tb376fc_ptx_should_drop_stale_ex(Tb376fcPtxDropState *st,
                                                   int enabled,
                                                   int has_image_buf,
                                                   int is_still_capture,
                                                   int pts_valid,
                                                   int64_t now_ns,
                                                   int64_t pts_ns) {
    if (!st || !has_image_buf || is_still_capture) {
        return 0;
    }
    const int64_t prev_ns = st->last_now_ns;
    const int active_stream =
        (prev_ns > 0 && now_ns >= prev_ns &&
         ((now_ns - prev_ns) / INT64_C(1000000)) < (int64_t)TB376FC_PTX_ACTIVE_MAX_DT_MS)
            ? 1 : 0;
    st->last_now_ns = now_ns;

    if (!enabled || !pts_valid || !active_stream) {
        st->consec_drops = 0U;
        st->total_passes += 1U;
        return 0;
    }
    const int32_t age_ms = tb376fc_sink_age_ms(now_ns, pts_ns);
    if (age_ms > TB376FC_PTX_STALE_MIN_AGE_MS &&
        age_ms < TB376FC_PTX_STALE_MAX_AGE_MS &&
        st->consec_drops < TB376FC_PTX_MAX_CONSEC_DROPS) {
        st->consec_drops += 1U;
        st->total_drops += 1U;
        st->drop_age_sum_ms += (int64_t)age_ms;
        if (st->drop_age_cnt == 0U || age_ms > st->drop_age_max_ms) {
            st->drop_age_max_ms = age_ms;
        }
        st->drop_age_cnt += 1U;
        return 1;
    }
    st->consec_drops = 0U;
    st->total_passes += 1U;
    return 0;
}

static inline int tb376fc_ptx_should_drop_stale(Tb376fcPtxDropState *st,
                                                int enabled,
                                                int has_image_buf,
                                                int pts_valid,
                                                int64_t now_ns,
                                                int64_t pts_ns) {
    return tb376fc_ptx_should_drop_stale_ex(st, enabled, has_image_buf, 0, pts_valid, now_ns, pts_ns);
}

/* Non-Apple-FDR CoreRepairCore XPC suppression for TB376FC:
 * On SM8735P (no Apple FDR/SEP/Savage camera calibration), CMCapture's
 * _FigCaptureDeviceCoreRepairStatusesByKeys() calls _CRGetComponentState() ->
 * synchronous NSXPCConnection("com.apple.CoreRepairCoreXPCService"), which stalls
 * for ~46.8s while holding dispatch_once(&sOnceToken), deadlocking the first cold
 * Rear AVCaptureSession start (-11819 / -11803 / -16409).
 * Default ON (block) in BOTH verify & prod; opt-in kill-switch `tb376fc-cam-corerepair=1`. */
static inline int tb376fc_cam_corerepair_disabled_for_bootargs(const char *bootargs) {
    return tb376fc_bootargs_has_flag(bootargs, "tb376fc-cam-corerepair=1") ? 0 : 1;
}

/* Matches CoreRepairCore XPC service names (e.g. "com.apple.CoreRepairCoreXPCService"). */
static inline int tb376fc_is_corerepair_xpc_service(const char *service_name) {
    return tb376fc_contains_ci(service_name, "corerepaircore");
}

/* Non-Apple-AVE Movie Video Codec Policy for TB376FC:
 * On SM8735P (no Apple AVE HW video encoder), VideoToolbox has ZERO 'hvc1'/ProRes
 * encoders (VCPHEVCRegisterEncoder is a stub), so BWVideoCompressorNode fails
 * VTCompressionSessionCreate('hvc1') with -12908 and drops every movie frame
 * (0-track 2980 B .mov). H264SW.videocodec provides a real in-process software
 * 'avc1' encoder inside cameracaptured.
 * Default ON (disable HW-only HEVC/ProRes & route to 'avc1') in BOTH verify & prod;
 * opt-in kill-switch `tb376fc-cam-hevc=1` restores stock HEVC/ProRes advertisement. */
static inline int tb376fc_cam_hevc_disabled_for_bootargs(const char *bootargs) {
    return tb376fc_bootargs_has_flag(bootargs, "tb376fc-cam-hevc=1") ? 0 : 1;
}

/* Matches HW-only video recording capability keys in FigCaptureSourceExtendedAttributes.
 * Explicitly excludes "HEIF" (still photos) and "AVH264Settings". */
static inline int tb376fc_is_hw_only_video_codec_attr_key(const char *key) {
    if (!key || key[0] == '\0') {
        return 0;
    }
    return (tb376fc_eq_ci(key, "HEVC") ||
            tb376fc_eq_ci(key, "PrefersHEVC") ||
            tb376fc_eq_ci(key, "HEVCPreferred") ||
            tb376fc_eq_ci(key, "ProResSupported")) ? 1 : 0;
}

/* Matches AVVideoCodecKey strings that require missing Apple AVE hardware encoders. */
static inline int tb376fc_is_unsupported_hw_video_codec(const char *codec) {
    if (!codec || codec[0] == '\0') {
        return 0;
    }
    return (tb376fc_eq_ci(codec, "hvc1") ||
            tb376fc_eq_ci(codec, "hev1") ||
            tb376fc_eq_ci(codec, "hevc") ||
            tb376fc_eq_ci(codec, "muxa") ||
            tb376fc_eq_ci(codec, "apch") ||
            tb376fc_eq_ci(codec, "apcn") ||
            tb376fc_eq_ci(codec, "apcs") ||
            tb376fc_eq_ci(codec, "apco") ||
            tb376fc_eq_ci(codec, "ap4h") ||
            tb376fc_eq_ci(codec, "ap4x") ||
            tb376fc_eq_ci(codec, "aprn") ||
            tb376fc_eq_ci(codec, "aprh")) ? 1 : 0;
}

/* Matches HEVC ProfileLevel strings (e.g. "HEVC_Main_AutoLevel") incompatible with H264SW. */
static inline int tb376fc_is_hevc_profile_level(const char *profile) {
    return tb376fc_contains_ci(profile, "hevc");
}

/* Matches VideoToolbox encoderSpecification keys that forbid software H264SW encoding. */
static inline int tb376fc_is_hw_only_encoder_spec_key(const char *key) {
    if (!key || key[0] == '\0') {
        return 0;
    }
    return (tb376fc_eq_ci(key, "RequireHardwareAcceleratedVideoEncoder") ||
            tb376fc_eq_ci(key, "EncoderID") ||
            tb376fc_eq_ci(key, "RequireParavirtualizedEncoder")) ? 1 : 0;
}

/* Matches HEVC-only video settings keys dropped when rewriting codec to "avc1". */
static inline int tb376fc_is_hevc_only_video_setting_key(const char *key) {
    if (!key || key[0] == '\0') {
        return 0;
    }
    return (tb376fc_eq_ci(key, "AVVideoHEVCLookaheadFrames") ||
            tb376fc_eq_ci(key, "AVVideoHEVCExtraRetainedBufferCount")) ? 1 : 0;
}

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_H6ISP_SHIM_LOGIC_H */
