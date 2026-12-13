// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, SM8735P, iPadOS 27.0.1 / 24A446)
// Minimal `/System/Library/MediaCapture/H6ISP.mediacapture` Shim
//
// Purpose (proven on 24A446 CMCapture.framework):
//   When `cameracaptured` runs with `kern.hv_vmm_present == 0` (so CMIOExtension
//   cameras enumerate natively as `AVCaptureDeviceTypeExternal` with distinct
//   Front/Rear positions and zero `-12780` `"Depth"` rejection), Apple's
//   `+[BWFigCaptureDeviceVendor sharedCaptureDeviceVendor]` calls
//   `_FigCaptureGetCaptureDeviceCreateFunction()` (`0x1b0801110`), which matches
//   `IOServiceMatching("AppleH6CamIn")` -> `dlopen("/System/Library/MediaCapture/H6ISP.mediacapture", RTLD_LOCAL)`
//   and then `dlsym(handle, "H6ISPCaptureDeviceCreate")` (never calling `dlclose`).
//
//   We intentionally export ZERO `*CaptureDeviceCreate` symbols so
//   `BWFigCaptureDeviceVendor` never believes a built-in Apple ISP exists (otherwise
//   `deviceIDs` inserts a phantom built-in device at index 0). Instead, our
//   constructor hooks `-[BWFigCaptureDeviceVendor initWithDefaultDeviceCreateFunction:cmioExtensionDeviceCreateFunction:cmioDiscoverySession:]`
//   via standard ObjC runtime APIs (`objc_getClass`, `class_getInstanceMethod`,
//   `class_getInstanceVariable`, `ivar_getOffset`, `method_setImplementation`):
//   when `defaultCreateFn == NULL`, it passes a valid placeholder function pointer
//   past the `0x1b080abd0: cbz x22` nil-bail check, then immediately clears
//   `self->_defaultDeviceCreateFunction` back to `NULL` before returning `self`.
//
//   This restores the exact runtime invariant (`_defaultDeviceCreateFunction == NULL`)
//   that `BWFigCaptureDeviceVendor` already executes under `hv_vmm_present == 1`,
//   while enabling clean native `AVCaptureDeviceTypeExternal` CMIO streaming.
//
// Build contract:
//   - `-target arm64e-apple-ios27.0 -fno-objc-arc -fvisibility=hidden -dynamiclib`
//   - `-install_name /System/Library/MediaCapture/H6ISP.mediacapture`
//   - Links ONLY `/usr/lib/libobjc.A.dylib` and `/usr/lib/libSystem.B.dylib`
//   - ZERO exported symbols (`nm -gU` empty; zero `*CaptureDeviceCreate` exports)

#include <dispatch/dispatch.h>
#include <dlfcn.h>
#include <errno.h>
#include <mach/mach.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <os/lock.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>
#include <time.h>

#include "Tb376fcH6IspShimLogic.h"

typedef int (*Tb376fcDeviceCreateFn)(void *, void *, void *);
typedef id (*Tb376fcVendorInitFn)(id, SEL, Tb376fcDeviceCreateFn, void *, id);
typedef void (*Tb376fcSetFormatsFn)(id, SEL, id);
typedef id (*Tb376fcInitWithAttrsFn)(id, SEL, id);
typedef id (*Tb376fcAttrsDictFn)(id, SEL);
typedef void (*Tb376fcSetSrcCfgFn)(id, SEL, id);
typedef void (*Tb376fcSetIntFn)(id, SEL, int);
typedef int (*Tb376fcGetIntFn)(id, SEL);
typedef void (*Tb376fcSetUint32Fn)(id, SEL, uint32_t);
typedef uint32_t (*Tb376fcGetUint32Fn)(id, SEL);
typedef id (*Tb376fcBackingInitFn)(id, SEL, uint32_t, id, id, id, id, id, id);
typedef void (*Tb376fcIqLiveFn)(id, SEL, long long, id, id);
typedef BOOL (*Tb376fcGraphStartFn)(id, SEL, id *);
typedef void (*Tb376fcRenderSbufFn)(id, SEL, void *, id);
typedef void (*Tb376fcSetBoolFn)(id, SEL, BOOL);
typedef id (*Tb376fcXpcInitSvcFn)(id, SEL, id);
typedef void (*Tb376fcSetObjFn)(id, SEL, id);
typedef id (*Tb376fcGetObjFn)(id, SEL);
typedef id (*Tb376fcVcompInitFn)(id, SEL, id, BOOL, BOOL, float, BOOL, int, id);

typedef struct Tb376fcCMTime {
    int64_t  value;
    int32_t  timescale;
    uint32_t flags;
    int64_t  epoch;
} Tb376fcCMTime;
_Static_assert(sizeof(Tb376fcCMTime) == 24U, "Tb376fcCMTime must match 24-byte CMTime ABI");

typedef struct Tb376fcVideoDims {
    int32_t width;
    int32_t height;
} Tb376fcVideoDims;

static Tb376fcVendorInitFn g_orig_vendor_init = NULL;
static IMP g_orig_set_supported_fmts = NULL;
static IMP g_orig_set_preferred_fmts = NULL;
static IMP g_orig_init_with_attrs = NULL;
static IMP g_orig_vid_conn_set_outfmt = NULL;
static IMP g_orig_vid_conn_get_outfmt = NULL;
static IMP g_orig_ptn_set_outfmt = NULL;
static IMP g_orig_ptn_set_pref_fmts = NULL;
static IMP g_orig_ptn_set_max_lossy = NULL;
static IMP g_orig_ptn_set_max_in_lossy = NULL;
static IMP g_orig_ptn_set_max_out_lossy = NULL;
static IMP g_orig_iq_set_max_lossy = NULL;
static IMP g_orig_iq_live = NULL;
static Tb376fcAttrsDictFn g_orig_ext_attrs_dict = NULL;
static Tb376fcSetSrcCfgFn g_orig_conn_set_src = NULL;
static Tb376fcSetIntFn g_orig_conn_set_udt = NULL;
static Tb376fcGetIntFn g_orig_conn_get_udt = NULL;
static Tb376fcBackingInitFn g_orig_backing_init = NULL;
static Tb376fcGraphStartFn g_orig_graph_start = NULL;
static Tb376fcRenderSbufFn g_orig_iq_render = NULL;
static Tb376fcRenderSbufFn g_orig_rq_render = NULL;
static Tb376fcRenderSbufFn g_orig_ptn_render = NULL;
static Tb376fcXpcInitSvcFn g_orig_xpc_init_svc = NULL;
static Tb376fcSetObjFn g_orig_movie_set_vid_settings = NULL;
static Tb376fcGetObjFn g_orig_movie_get_vid_settings = NULL;
static Tb376fcVcompInitFn g_orig_vcomp_init = NULL;
static ptrdiff_t g_default_fn_ivar_offset = -1;
static ptrdiff_t g_conn_udt_ivar_offset = -1;
static ptrdiff_t g_conn_src_ivar_offset = -1;
static ptrdiff_t g_fmt_dict_ivar_offset = -1;
static ptrdiff_t g_graph_nodes_ivar_offset = -1;
static int g_hook_installed = 0;
static int g_e2e_diag_enabled = 0;
static int g_vfx_disabled = 1;
static int g_drop_stale_enabled = 1;
static int g_corerepair_disabled = 1;
static int g_hevc_disabled = 1;
static uint32_t g_strip_comp_logs = 0;
static uint32_t g_remap_fmt_logs = 0;
static uint32_t g_ptn_lossy_logs = 0;
static uint32_t g_iq_live_logs = 0;
static uint32_t g_devtype_logs = 0;
static uint32_t g_conn_norm_logs = 0;
static uint32_t g_fmt_union_logs = 0;
static uint32_t g_graph_logs = 0;
static uint32_t g_sink_logs = 0;
static uint32_t g_ptx_logs = 0;
static uint32_t g_corerepair_skip_logs = 0;
static uint32_t g_hevc_rewrite_logs = 0;
static int g_e2e_log_mode = 0; /* 0=sysctl, 1=IOKit SEL_E2E_LOG, 2=disabled */
static uint32_t g_iokit_open_fails = 0;
static char g_patched_attrs_assoc_key = 0;
static os_unfair_lock g_patched_attrs_lock = OS_UNFAIR_LOCK_INIT;
static char g_movie_vidsettings_assoc_key = 0;
static os_unfair_lock g_movie_vidsettings_lock = OS_UNFAIR_LOCK_INIT;

/* Runtime-loaded IOKit symbols for strict 0 mW TB376FC_CAM_SEL_E2E_LOG (selector 6)
 * fallback when cameracaptured Seatbelt blocks sysctlbyname("kern.tb376fc_e2e_log").
 * Zero extra static link dependencies; nm -gU stays empty. */
typedef void *(*Tb376fcIOServiceMatchingFn)(const char *);
typedef mach_port_t (*Tb376fcIOServiceGetMatchingFn)(mach_port_t, void *);
typedef kern_return_t (*Tb376fcIOObjectReleaseFn)(mach_port_t);
typedef kern_return_t (*Tb376fcIOServiceOpenFn)(mach_port_t, task_port_t, uint32_t, mach_port_t *);
typedef kern_return_t (*Tb376fcIOServiceCloseFn)(mach_port_t);
typedef kern_return_t (*Tb376fcIOConnectCallStructFn)(mach_port_t, uint32_t, const void *, size_t, void *, size_t *);

typedef struct Tb376fcH6E2eLogReq {
    uint32_t length;
    uint32_t flags;
    char     text[152];
} Tb376fcH6E2eLogReq;
_Static_assert(sizeof(Tb376fcH6E2eLogReq) == 160U, "Tb376fcH6E2eLogReq must be 160 bytes");

static void *g_io_syms[6];
static dispatch_once_t g_iokit_once = 0;
static os_unfair_lock g_iokit_log_lock = OS_UNFAIR_LOCK_INIT;
static mach_port_t g_iokit_log_conn = MACH_PORT_NULL;

static void tb376fc_h6isp_resolve_iokit(void *ctx) {
    (void)ctx;
    static const char *const kIoNames[6] = {
        "IOServiceMatching",
        "IOServiceGetMatchingService",
        "IOObjectRelease",
        "IOServiceOpen",
        "IOServiceClose",
        "IOConnectCallStructMethod",
    };
    void *h = RTLD_DEFAULT;
    g_io_syms[0] = dlsym(h, kIoNames[0]);
    if (!g_io_syms[0]) {
        h = dlopen("/System/Library/Frameworks/IOKit.framework/IOKit", RTLD_LAZY);
        if (!h) return;
        g_io_syms[0] = dlsym(h, kIoNames[0]);
    }
    for (unsigned i = 1U; i < 6U; ++i) {
        g_io_syms[i] = dlsym(h, kIoNames[i]);
    }
}

static void tb376fc_h6isp_iokit_e2e_log(const char *msg) {
    dispatch_once_f(&g_iokit_once, NULL, tb376fc_h6isp_resolve_iokit);
    for (unsigned i = 0U; i < 6U; ++i) {
        if (!g_io_syms[i]) {
            __atomic_store_n(&g_e2e_log_mode, 2, __ATOMIC_RELAXED);
            return;
        }
    }

    Tb376fcH6E2eLogReq req;
    memset(&req, 0, sizeof(req));
    size_t w = 0u;
    for (size_t i = 0u; msg[i] != '\0' && w < 151u; ++i) {
        unsigned char c = (unsigned char)msg[i];
        if (c == '\r' || c == '\n' || c == '\t') {
            if (w > 0u && req.text[w - 1u] != ' ') req.text[w++] = ' ';
        } else {
            req.text[w++] = (c >= 0x20u && c <= 0x7eu) ? (char)c : '?';
        }
    }
    while (w > 0u && req.text[w - 1u] == ' ') --w;
    if (w == 0u) return;
    req.text[w] = '\0';
    req.length = (uint32_t)w;

    os_unfair_lock_lock(&g_iokit_log_lock);
    if (__atomic_load_n(&g_e2e_log_mode, __ATOMIC_RELAXED) == 2) {
        os_unfair_lock_unlock(&g_iokit_log_lock);
        return;
    }
    if (g_iokit_log_conn == MACH_PORT_NULL) {
        void *match = ((Tb376fcIOServiceMatchingFn)g_io_syms[0])("Tb376fcCameraService");
        if (!match) {
            os_unfair_lock_unlock(&g_iokit_log_lock);
            return;
        }
        mach_port_t svc = ((Tb376fcIOServiceGetMatchingFn)g_io_syms[1])(0u, match);
        if (svc == MACH_PORT_NULL) {
            if (__atomic_fetch_add(&g_iokit_open_fails, 1U, __ATOMIC_RELAXED) + 1U >= 2U) {
                __atomic_store_n(&g_e2e_log_mode, 2, __ATOMIC_RELAXED);
            }
            os_unfair_lock_unlock(&g_iokit_log_lock);
            return;
        }
        mach_port_t conn = MACH_PORT_NULL;
        kern_return_t kr = ((Tb376fcIOServiceOpenFn)g_io_syms[3])(svc, mach_task_self(), 0u, &conn);
        (void)((Tb376fcIOObjectReleaseFn)g_io_syms[2])(svc);
        if (kr != KERN_SUCCESS || conn == MACH_PORT_NULL) {
            if (__atomic_fetch_add(&g_iokit_open_fails, 1U, __ATOMIC_RELAXED) + 1U >= 2U) {
                __atomic_store_n(&g_e2e_log_mode, 2, __ATOMIC_RELAXED);
            }
            os_unfair_lock_unlock(&g_iokit_log_lock);
            return;
        }
        g_iokit_log_conn = conn;
        __atomic_store_n(&g_iokit_open_fails, 0U, __ATOMIC_RELAXED);
    }
    kern_return_t callKr = ((Tb376fcIOConnectCallStructFn)g_io_syms[5])(
        g_iokit_log_conn, 6U /* TB376FC_CAM_SEL_E2E_LOG */, &req, sizeof(req), NULL, NULL);
    if (callKr != KERN_SUCCESS) {
        (void)((Tb376fcIOServiceCloseFn)g_io_syms[4])(g_iokit_log_conn);
        g_iokit_log_conn = MACH_PORT_NULL;
    }
    os_unfair_lock_unlock(&g_iokit_log_lock);
}

static void tb376fc_h6isp_log(const char *msg) {
    if (!msg || msg[0] == '\0') {
        return;
    }
    const int mode = __atomic_load_n(&g_e2e_log_mode, __ATOMIC_RELAXED);
    if (mode == 2) {
        return;
    }
    if (mode == 0) {
        size_t len = strlen(msg);
        if (len > 156u) {
            len = 156u;
        }
        errno = 0;
        if (sysctlbyname("kern.tb376fc_e2e_log", NULL, NULL, (void *)msg, len) == 0) {
            return;
        }
        if (errno == ENOENT) {
            __atomic_store_n(&g_e2e_log_mode, 2, __ATOMIC_RELAXED);
            return;
        }
        __atomic_store_n(&g_e2e_log_mode, 1, __ATOMIC_RELAXED);
    }
    tb376fc_h6isp_iokit_e2e_log(msg);
}

static int tb376fc_h6isp_placeholder_create(void *allocator, void *options, void *out_device) {
    (void)allocator;
    (void)options;
    (void)out_device;
    // kFigError_NotSupported (-12782); never expected to be called once ivar is reset to NULL.
    return -12782;
}

static id tb376fc_vendor_init_hook(id self,
                                   SEL _cmd,
                                   Tb376fcDeviceCreateFn default_create_fn,
                                   void *cmio_create_fn,
                                   id cmio_discovery_session) {
    Tb376fcVendorInitFn orig = g_orig_vendor_init;
    if (!orig) {
        return nil;
    }
    if (default_create_fn != NULL) {
        return orig(self, _cmd, default_create_fn, cmio_create_fn, cmio_discovery_session);
    }

    id result = orig(self, _cmd, &tb376fc_h6isp_placeholder_create, cmio_create_fn, cmio_discovery_session);
    if (result != nil && g_default_fn_ivar_offset > 0) {
        Tb376fcDeviceCreateFn *slot =
            (Tb376fcDeviceCreateFn *)((uint8_t *)result + g_default_fn_ivar_offset);
        *slot = NULL;
        char line[128];
        snprintf(line,
                 sizeof(line),
                 "h6isp vendor_init ok off=%td cmio=%d sess=%d",
                 g_default_fn_ivar_offset,
                 cmio_create_fn != NULL ? 1 : 0,
                 cmio_discovery_session != nil ? 1 : 0);
        tb376fc_h6isp_log(line);
    } else {
        char line[96];
        snprintf(line,
                 sizeof(line),
                 "h6isp vendor_init res=%d off=%td",
                 result != nil ? 1 : 0,
                 g_default_fn_ivar_offset);
        tb376fc_h6isp_log(line);
    }
    return result;
}

static id tb376fc_make_nsnum_uint(uint32_t v) {
    Class numCls = objc_getClass("NSNumber");
    if (!numCls) {
        return nil;
    }
    id allocObj = ((id (*)(id, SEL))objc_msgSend)((id)numCls, sel_registerName("alloc"));
    if (!allocObj) {
        return nil;
    }
    return ((id (*)(id, SEL, unsigned int))objc_msgSend)(
        allocObj, sel_registerName("initWithUnsignedInt:"), (unsigned int)v);
}

static id tb376fc_copy_uncompressed_formats(id formats,
                                            unsigned long *out_cnt,
                                            unsigned long *out_comp,
                                            unsigned long *out_uncomp) {
    if (out_cnt) *out_cnt = 0UL;
    if (out_comp) *out_comp = 0UL;
    if (out_uncomp) *out_uncomp = 0UL;
    if (formats == nil) {
        return nil;
    }

    SEL selCount = sel_registerName("count");
    SEL selObjAt = sel_registerName("objectAtIndex:");
    SEL selUint  = sel_registerName("unsignedIntValue");
    SEL selResp  = sel_registerName("respondsToSelector:");

    const unsigned long cnt = ((unsigned long (*)(id, SEL))objc_msgSend)(formats, selCount);
    if (cnt == 0UL) {
        return nil;
    }

    unsigned long compCnt = 0UL;
    unsigned long uncompCnt = 0UL;
    for (unsigned long i = 0UL; i < cnt; ++i) {
        id item = ((id (*)(id, SEL, unsigned long))objc_msgSend)(formats, selObjAt, i);
        if (item != nil && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(item, selResp, selUint)) {
            const uint32_t fmt = ((uint32_t (*)(id, SEL))objc_msgSend)(item, selUint);
            if (tb376fc_is_apple_compressed_4cc(fmt)) {
                compCnt += 1UL;
            } else {
                uncompCnt += 1UL;
            }
        } else {
            uncompCnt += 1UL;
        }
    }

    if (out_cnt) *out_cnt = cnt;
    if (out_comp) *out_comp = compCnt;
    if (out_uncomp) *out_uncomp = uncompCnt;

    if (compCnt == 0UL) {
        return nil;
    }

    Class mutArrCls = objc_getClass("NSMutableArray");
    if (!mutArrCls) {
        return nil;
    }
    id allocObj = ((id (*)(id, SEL))objc_msgSend)((id)mutArrCls, sel_registerName("alloc"));
    if (!allocObj) {
        return nil;
    }
    const unsigned long cap = (uncompCnt > 0UL) ? uncompCnt : compCnt;
    id filtered = ((id (*)(id, SEL, unsigned long))objc_msgSend)(
        allocObj, sel_registerName("initWithCapacity:"), cap);
    if (!filtered) {
        return nil;
    }
    SEL selAdd = sel_registerName("addObject:");
    if (uncompCnt > 0UL) {
        for (unsigned long i = 0UL; i < cnt; ++i) {
            id item = ((id (*)(id, SEL, unsigned long))objc_msgSend)(formats, selObjAt, i);
            int skip = 0;
            if (item != nil && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(item, selResp, selUint)) {
                const uint32_t fmt = ((uint32_t (*)(id, SEL))objc_msgSend)(item, selUint);
                if (tb376fc_is_apple_compressed_4cc(fmt)) {
                    skip = 1;
                }
            }
            if (!skip && item != nil) {
                ((void (*)(id, SEL, id))objc_msgSend)(filtered, selAdd, item);
            }
        }
    } else {
        /* Bug 2A fix: FaceTime (avconferenced) requests single-element @['-8v0'] (uncompCnt==0).
         * Map every compressed 4CC to its uncompressed equivalent (deduplicated) so Metal2VK
         * NEVER receives Apple M4 lossy/lossless compressed IOSurfaces! */
        uint32_t seen[32];
        unsigned long storedCnt = 0UL;
        unsigned long addedCnt = 0UL;
        for (unsigned long i = 0UL; i < cnt; ++i) {
            id item = ((id (*)(id, SEL, unsigned long))objc_msgSend)(formats, selObjAt, i);
            if (item != nil && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(item, selResp, selUint)) {
                const uint32_t fmt = ((uint32_t (*)(id, SEL))objc_msgSend)(item, selUint);
                const uint32_t ufmt = tb376fc_uncompressed_4cc(fmt);
                int dup = 0;
                for (unsigned long j = 0UL; j < storedCnt; ++j) {
                    if (seen[j] == ufmt) {
                        dup = 1;
                        break;
                    }
                }
                if (!dup) {
                    if (storedCnt < 32UL) {
                        seen[storedCnt++] = ufmt;
                    }
                    addedCnt += 1UL;
                    id numObj = tb376fc_make_nsnum_uint(ufmt);
                    if (numObj != nil) {
                        ((void (*)(id, SEL, id))objc_msgSend)(filtered, selAdd, numObj);
                        ((void (*)(id, SEL))objc_msgSend)(numObj, sel_registerName("release"));
                    }
                }
            }
        }
        if (out_uncomp) *out_uncomp = addedCnt;
    }
    return filtered; /* caller owns (+1) and MUST release */
}

static void tb376fc_apply_filtered_formats(id self, SEL _cmd, id formats, Tb376fcSetFormatsFn orig, const char *tag) {
    if (!orig) {
        return;
    }
    unsigned long cnt = 0UL, compCnt = 0UL, uncompCnt = 0UL;
    id filtered = tb376fc_copy_uncompressed_formats(formats, &cnt, &compCnt, &uncompCnt);
    if (!filtered) {
        orig(self, _cmd, formats);
        return;
    }
    const uint32_t logIdx = __atomic_fetch_add(&g_strip_comp_logs, 1U, __ATOMIC_RELAXED);
    if (logIdx < 2U) {
        char line[112];
        snprintf(line, sizeof(line), "h6isp strip_%s #%u in=%lu drop=%lu keep=%lu",
                 tag, logIdx + 1U, cnt, compCnt, uncompCnt);
        tb376fc_h6isp_log(line);
    }
    orig(self, _cmd, filtered);
    ((void (*)(id, SEL))objc_msgSend)(filtered, sel_registerName("release"));
}

static void tb376fc_set_supported_pixel_formats_hook(id self, SEL _cmd, id formats) {
    tb376fc_apply_filtered_formats(self, _cmd, formats, (Tb376fcSetFormatsFn)g_orig_set_supported_fmts, "sup");
}

static void tb376fc_set_preferred_pixel_formats_hook(id self, SEL _cmd, id formats) {
    tb376fc_apply_filtered_formats(self, _cmd, formats, (Tb376fcSetFormatsFn)g_orig_set_preferred_fmts, "pref");
}

static id tb376fc_init_with_pixel_buffer_attrs_hook(id self, SEL _cmd, id attrs) {
    Tb376fcInitWithAttrsFn orig = (Tb376fcInitWithAttrsFn)g_orig_init_with_attrs;
    if (!orig) {
        return nil;
    }
    id res = orig(self, _cmd, attrs);
    if (res != nil) {
        id cur = ((id (*)(id, SEL))objc_msgSend)(res, sel_registerName("supportedPixelFormats"));
        unsigned long cnt = 0UL, compCnt = 0UL, uncompCnt = 0UL;
        id filtered = tb376fc_copy_uncompressed_formats(cur, &cnt, &compCnt, &uncompCnt);
        if (filtered != nil) {
            const uint32_t logIdx = __atomic_fetch_add(&g_strip_comp_logs, 1U, __ATOMIC_RELAXED);
            if (logIdx < 2U) {
                char line[112];
                snprintf(line, sizeof(line), "h6isp strip_attr #%u in=%lu drop=%lu keep=%lu",
                         logIdx + 1U, cnt, compCnt, uncompCnt);
                tb376fc_h6isp_log(line);
            }
            ((void (*)(id, SEL, id))objc_msgSend)(res, sel_registerName("setSupportedPixelFormats:"), filtered);
            ((void (*)(id, SEL))objc_msgSend)(filtered, sel_registerName("release"));
        }
    }
    return res;
}

static int tb376fc_zero_lossy_compression_hook(id self, SEL _cmd) {
    (void)self;
    (void)_cmd;
    return 0;
}

static int tb376fc_zero_lossy_compression_fmt_hook(id self, SEL _cmd, uint32_t fmt) {
    (void)self;
    (void)_cmd;
    (void)fmt;
    return 0;
}

static uint32_t tb376fc_remap_compressed_4cc_logged(uint32_t fmt, const char *tag) {
    if (!tb376fc_is_apple_compressed_4cc(fmt)) {
        return fmt;
    }
    const uint32_t ufmt = tb376fc_uncompressed_4cc(fmt);
    const uint32_t logIdx = __atomic_fetch_add(&g_remap_fmt_logs, 1U, __ATOMIC_RELAXED);
    if (logIdx < 2U) {
        char line[112];
        snprintf(line, sizeof(line), "h6isp remap_%s #%u 0x%08x->0x%08x",
                 tag, logIdx + 1U, (unsigned)fmt, (unsigned)ufmt);
        tb376fc_h6isp_log(line);
    }
    return ufmt;
}

static void tb376fc_vid_conn_set_outfmt_hook(id self, SEL _cmd, uint32_t fmt) {
    if (g_orig_vid_conn_set_outfmt) {
        ((Tb376fcSetUint32Fn)g_orig_vid_conn_set_outfmt)(
            self, _cmd, tb376fc_remap_compressed_4cc_logged(fmt, "vcset"));
    }
}

static uint32_t tb376fc_vid_conn_get_outfmt_hook(id self, SEL _cmd) {
    if (!g_orig_vid_conn_get_outfmt) {
        return 0U;
    }
    const uint32_t fmt = ((Tb376fcGetUint32Fn)g_orig_vid_conn_get_outfmt)(self, _cmd);
    return tb376fc_remap_compressed_4cc_logged(fmt, "vcget");
}

static void tb376fc_ptn_set_outfmt_hook(id self, SEL _cmd, uint32_t fmt) {
    if (g_orig_ptn_set_outfmt) {
        ((Tb376fcSetUint32Fn)g_orig_ptn_set_outfmt)(
            self, _cmd, tb376fc_remap_compressed_4cc_logged(fmt, "ptn"));
    }
}

static void tb376fc_ptn_set_pref_fmts_hook(id self, SEL _cmd, id formats) {
    tb376fc_apply_filtered_formats(self, _cmd, formats, (Tb376fcSetFormatsFn)g_orig_ptn_set_pref_fmts, "ptnpref");
}

static void tb376fc_clamp_lossy_and_call(id self, SEL _cmd, int lvl, IMP orig, const char *tag) {
    if (lvl != 0) {
        const uint32_t logIdx = __atomic_fetch_add(&g_ptn_lossy_logs, 1U, __ATOMIC_RELAXED);
        if (logIdx < 4U) {
            char line[96];
            snprintf(line, sizeof(line), "h6isp ptn_lossy #%u %s=%d->0", logIdx + 1U, tag, lvl);
            tb376fc_h6isp_log(line);
        }
    }
    if (orig) {
        ((Tb376fcSetIntFn)orig)(self, _cmd, 0);
    }
}

static void tb376fc_ptn_set_max_lossy_hook(id self, SEL _cmd, int lvl) {
    tb376fc_clamp_lossy_and_call(self, _cmd, lvl, g_orig_ptn_set_max_lossy, "all");
}

static void tb376fc_ptn_set_max_in_lossy_hook(id self, SEL _cmd, int lvl) {
    tb376fc_clamp_lossy_and_call(self, _cmd, lvl, g_orig_ptn_set_max_in_lossy, "in");
}

static void tb376fc_ptn_set_max_out_lossy_hook(id self, SEL _cmd, int lvl) {
    tb376fc_clamp_lossy_and_call(self, _cmd, lvl, g_orig_ptn_set_max_out_lossy, "out");
}

static void tb376fc_iq_set_max_lossy_hook(id self, SEL _cmd, int lvl) {
    tb376fc_clamp_lossy_and_call(self, _cmd, lvl, g_orig_iq_set_max_lossy, "iq");
}

static void tb376fc_iq_live_hook(id self, SEL _cmd, long long cfgId, id fmt, id input) {
    if (g_orig_iq_live) {
        ((Tb376fcIqLiveFn)g_orig_iq_live)(self, _cmd, cfgId, fmt, input);
    }
    const uint32_t logIdx = __atomic_fetch_add(&g_iq_live_logs, 1U, __ATOMIC_RELAXED);
    if (logIdx < 4U) {
        uint32_t pf = 0U;
        unsigned long w = 0UL, h = 0UL;
        if (fmt != nil) {
            SEL sResp = sel_registerName("respondsToSelector:");
            SEL sPf = sel_registerName("pixelFormat");
            SEL sW  = sel_registerName("width");
            SEL sH  = sel_registerName("height");
            if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(fmt, sResp, sPf)) {
                pf = ((uint32_t (*)(id, SEL))objc_msgSend)(fmt, sPf);
            }
            if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(fmt, sResp, sW)) {
                w = ((unsigned long (*)(id, SEL))objc_msgSend)(fmt, sW);
            }
            if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(fmt, sResp, sH)) {
                h = ((unsigned long (*)(id, SEL))objc_msgSend)(fmt, sH);
            }
        }
        char line[112];
        snprintf(line, sizeof(line), "h6isp iq_live #%u cfg=%lld fmt=0x%08x %lux%lu",
                 logIdx + 1U, cfgId, (unsigned)pf, w, h);
        tb376fc_h6isp_log(line);
    }
}

static id tb376fc_make_nsstr(const char *s) {
    Class strCls = objc_getClass("NSString");
    if (!strCls || !s) {
        return nil;
    }
    id allocObj = ((id (*)(id, SEL))objc_msgSend)((id)strCls, sel_registerName("alloc"));
    if (!allocObj) {
        return nil;
    }
    return ((id (*)(id, SEL, const char *))objc_msgSend)(
        allocObj, sel_registerName("initWithUTF8String:"), s);
}

static id tb376fc_make_nsnum_int(int v) {
    Class numCls = objc_getClass("NSNumber");
    if (!numCls) {
        return nil;
    }
    id allocObj = ((id (*)(id, SEL))objc_msgSend)((id)numCls, sel_registerName("alloc"));
    if (!allocObj) {
        return nil;
    }
    return ((id (*)(id, SEL, int))objc_msgSend)(
        allocObj, sel_registerName("initWithInt:"), v);
}

static void tb376fc_objc_release(id obj) {
    if (obj != nil) {
        ((void (*)(id, SEL))objc_msgSend)(obj, sel_registerName("release"));
    }
}

/* Scrub any non-zero NSNumber VideoEffects capability/enabled keys to @NO in a mutable
 * attributesDictionary or _formatDictionary. Type-guarded via isKindOfClass:NSNumber so
 * dictionary/array values are never corrupted. */
static unsigned long tb376fc_scrub_vfx_dict(id mutDict) {
    if (!g_vfx_disabled || mutDict == nil) {
        return 0UL;
    }
    Class numCls = objc_getClass("NSNumber");
    if (!numCls) {
        return 0UL;
    }
    id keys = ((id (*)(id, SEL))objc_msgSend)(mutDict, sel_registerName("allKeys"));
    if (keys == nil) {
        return 0UL;
    }
    SEL selCount   = sel_registerName("count");
    SEL selObjAt   = sel_registerName("objectAtIndex:");
    SEL selResp    = sel_registerName("respondsToSelector:");
    SEL selUtf8    = sel_registerName("UTF8String");
    SEL selObjKey  = sel_registerName("objectForKey:");
    SEL selIsKind  = sel_registerName("isKindOfClass:");
    SEL selIntVal  = sel_registerName("intValue");
    SEL selSetObj  = sel_registerName("setObject:forKey:");
    const unsigned long n = ((unsigned long (*)(id, SEL))objc_msgSend)(keys, selCount);
    id numNo = nil;
    unsigned long scrubbed = 0UL;
    for (unsigned long i = 0UL; i < n; ++i) {
        id k = ((id (*)(id, SEL, unsigned long))objc_msgSend)(keys, selObjAt, i);
        if (k == nil || !((BOOL (*)(id, SEL, SEL))objc_msgSend)(k, selResp, selUtf8)) {
            continue;
        }
        const char *ks = ((const char *(*)(id, SEL))objc_msgSend)(k, selUtf8);
        if (!tb376fc_is_vfx_bool_dict_key(ks)) {
            continue;
        }
        id v = ((id (*)(id, SEL, id))objc_msgSend)(mutDict, selObjKey, k);
        if (v != nil &&
            ((BOOL (*)(id, SEL, Class))objc_msgSend)(v, selIsKind, numCls) &&
            ((int (*)(id, SEL))objc_msgSend)(v, selIntVal) != 0) {
            if (numNo == nil) {
                id a = ((id (*)(id, SEL))objc_msgSend)((id)numCls, sel_registerName("alloc"));
                if (a != nil) {
                    numNo = ((id (*)(id, SEL, BOOL))objc_msgSend)(a, sel_registerName("initWithBool:"), NO);
                }
            }
            if (numNo != nil) {
                ((void (*)(id, SEL, id, id))objc_msgSend)(mutDict, selSetObj, numNo, k);
                scrubbed += 1UL;
            }
        }
    }
    tb376fc_objc_release(numNo);
    return scrubbed;
}

/* Scrub HW-only HEVC/ProRes capability flags ("HEVC", "PrefersHEVC", "HEVCPreferred",
 * "ProResSupported") to @NO in a mutable attributesDictionary so AVCaptureMovieFileOutput
 * and Camera.app advertise and default to software-backed H.264 ("avc1"). */
static unsigned long tb376fc_scrub_hw_video_codec_attrs(id mutDict) {
    if (!g_hevc_disabled || mutDict == nil) {
        return 0UL;
    }
    Class numCls = objc_getClass("NSNumber");
    if (!numCls) {
        return 0UL;
    }
    id keys = ((id (*)(id, SEL))objc_msgSend)(mutDict, sel_registerName("allKeys"));
    if (keys == nil) {
        return 0UL;
    }
    SEL selCount  = sel_registerName("count");
    SEL selObjAt  = sel_registerName("objectAtIndex:");
    SEL selResp   = sel_registerName("respondsToSelector:");
    SEL selUtf8   = sel_registerName("UTF8String");
    SEL selObjKey = sel_registerName("objectForKey:");
    SEL selIsKind = sel_registerName("isKindOfClass:");
    SEL selIntVal = sel_registerName("intValue");
    SEL selSetObj = sel_registerName("setObject:forKey:");
    const unsigned long n = ((unsigned long (*)(id, SEL))objc_msgSend)(keys, selCount);
    id numNo = nil;
    unsigned long scrubbed = 0UL;
    for (unsigned long i = 0UL; i < n; ++i) {
        id k = ((id (*)(id, SEL, unsigned long))objc_msgSend)(keys, selObjAt, i);
        if (k == nil || !((BOOL (*)(id, SEL, SEL))objc_msgSend)(k, selResp, selUtf8)) {
            continue;
        }
        const char *ks = ((const char *(*)(id, SEL))objc_msgSend)(k, selUtf8);
        if (!tb376fc_is_hw_only_video_codec_attr_key(ks)) {
            continue;
        }
        id v = ((id (*)(id, SEL, id))objc_msgSend)(mutDict, selObjKey, k);
        if (v != nil &&
            ((BOOL (*)(id, SEL, Class))objc_msgSend)(v, selIsKind, numCls) &&
            ((int (*)(id, SEL))objc_msgSend)(v, selIntVal) != 0) {
            if (numNo == nil) {
                id a = ((id (*)(id, SEL))objc_msgSend)((id)numCls, sel_registerName("alloc"));
                if (a != nil) {
                    numNo = ((id (*)(id, SEL, BOOL))objc_msgSend)(a, sel_registerName("initWithBool:"), NO);
                }
            }
            if (numNo != nil) {
                ((void (*)(id, SEL, id, id))objc_msgSend)(mutDict, selSetObj, numNo, k);
                scrubbed += 1UL;
            }
        }
    }
    tb376fc_objc_release(numNo);
    return scrubbed;
}

static int tb376fc_uid_is_tb376fc(id uidObj) {
    if (uidObj == nil) {
        return 0;
    }
    SEL selUtf8 = sel_registerName("UTF8String");
    if (!((BOOL (*)(id, SEL, SEL))objc_msgSend)(uidObj, sel_registerName("respondsToSelector:"), selUtf8)) {
        return 0;
    }
    const char *u = ((const char *(*)(id, SEL))objc_msgSend)(uidObj, selUtf8);
    return (u != NULL && strncmp(u, "A7376FC0-", 9) == 0) ? 1 : 0;
}

/* Hook 1 (): Client-visible DeviceType across XPC via
 * -[FigCaptureSourceExtendedAttributes attributesDictionary]:
 *   - Rear  (pos == 1, OV13B10) -> 2 (AVCaptureDeviceTypeBuiltInWideAngleCamera)
 *   - Front (pos == 2, GC08A8)  -> 2 (AVCaptureDeviceTypeBuiltInWideAngleCamera)
 * So:
 *   - AVFCapture preserves Front=2, Rear=1 positions (never zeroes to Unspecified)
 *   - Code Scanner discovers Rear WideAngle(2, pos=1) cleanly
 *   - FaceTime (TelephonyUtilities/AVConference) & CameraUI reliably discover and switch Front<->Rear
 *     (DeviceType=7 UltraWide without CenterStage/built-in calibration caused Switch-to-Front failure)
 *   - cameracaptured keeps server-side _deviceType == 15 (External) -> 0 -12780 errors. */
static id tb376fc_ext_attrs_dict_hook(id self, SEL _cmd) {
    Tb376fcAttrsDictFn orig = g_orig_ext_attrs_dict;
    if (!orig) {
        return nil;
    }
    id origDict = orig(self, _cmd);
    if (origDict == nil) {
        return nil;
    }

    const int devType = ((int (*)(id, SEL))objc_msgSend)(self, sel_registerName("deviceType"));
    const int pos     = ((int (*)(id, SEL))objc_msgSend)(self, sel_registerName("position"));
    const int targetDevType = tb376fc_client_devtype_for_position(pos);
    id uidObj         = ((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("uniqueID"));
    if (devType != 15 || targetDevType == 0 || !tb376fc_uid_is_tb376fc(uidObj)) {
        return origDict;
    }

    os_unfair_lock_lock(&g_patched_attrs_lock);
    id cached = objc_getAssociatedObject(self, &g_patched_attrs_assoc_key);
    os_unfair_lock_unlock(&g_patched_attrs_lock);
    if (cached != nil) {
        return cached;
    }

    id mut = ((id (*)(id, SEL))objc_msgSend)(origDict, sel_registerName("mutableCopy"));
    if (mut == nil) {
        return origDict;
    }
    id kDevType = tb376fc_make_nsstr("DeviceType");
    id vBuiltIn = tb376fc_make_nsnum_int(targetDevType);
    if (kDevType != nil && vBuiltIn != nil) {
        ((void (*)(id, SEL, id, id))objc_msgSend)(
            mut, sel_registerName("setObject:forKey:"), vBuiltIn, kDevType);
    }
    tb376fc_objc_release(kDevType);
    tb376fc_objc_release(vBuiltIn);
    const unsigned long vfxScrub = tb376fc_scrub_vfx_dict(mut);
    const unsigned long hevcScrub = tb376fc_scrub_hw_video_codec_attrs(mut);

    id immCopy = ((id (*)(id, SEL))objc_msgSend)(mut, sel_registerName("copy"));
    tb376fc_objc_release(mut);
    if (immCopy == nil) {
        return origDict;
    }

    /* Atomic write-once cache install: once associated on self, never overwrite so
     * concurrent cameracaptured XPC queries can never drop another thread's return value. */
    os_unfair_lock_lock(&g_patched_attrs_lock);
    id existing = objc_getAssociatedObject(self, &g_patched_attrs_assoc_key);
    if (existing != nil) {
        os_unfair_lock_unlock(&g_patched_attrs_lock);
        tb376fc_objc_release(immCopy);
        return existing;
    }
    objc_setAssociatedObject(self, &g_patched_attrs_assoc_key, immCopy, OBJC_ASSOCIATION_RETAIN);
    os_unfair_lock_unlock(&g_patched_attrs_lock);
    tb376fc_objc_release(immCopy);

    const uint32_t logIdx = __atomic_fetch_add(&g_devtype_logs, 1U, __ATOMIC_RELAXED);
    if (logIdx < 8U) {
        char line[96];
        snprintf(line, sizeof(line), "h6isp devtype #%u pos=%d 15->%d vfx=%lu hevc=%lu",
                 logIdx + 1U, pos, targetDevType, vfxScrub, hevcScrub);
        tb376fc_h6isp_log(line);
    }
    return immCopy;
}

static void tb376fc_normalize_conn_udt(id self) {
    if (self == nil || g_conn_udt_ivar_offset <= 0 || g_conn_src_ivar_offset <= 0) {
        return;
    }
    int *udtSlot = (int *)((uint8_t *)self + g_conn_udt_ivar_offset);
    const int origUdt = *udtSlot;
    if (!tb376fc_is_mapped_client_udt(origUdt)) {
        return;
    }
    id srcCfg = *(id *)((uint8_t *)self + g_conn_src_ivar_offset);
    if (srcCfg == nil) {
        return;
    }
    const int srcDevType = ((int (*)(id, SEL))objc_msgSend)(srcCfg, sel_registerName("sourceDeviceType"));
    if (srcDevType == 15) {
        *udtSlot = 15;
        const uint32_t logIdx = __atomic_fetch_add(&g_conn_norm_logs, 1U, __ATOMIC_RELAXED);
        if (logIdx < 8U) {
            char line[96];
            snprintf(line, sizeof(line), "h6isp conn_norm #%u %d->15", logIdx + 1U, origUdt);
            tb376fc_h6isp_log(line);
        }
    }
}

/* Hook 2 (): Clients sending underlyingDeviceType=2 (WideAngle) or 7 (UltraWide) for our
 * server-side DeviceType=15 CMIO sources get normalized back to 15 before pipeline matching. */
static void tb376fc_conn_set_src_hook(id self, SEL _cmd, id srcCfg) {
    if (g_orig_conn_set_src) {
        g_orig_conn_set_src(self, _cmd, srcCfg);
    }
    tb376fc_normalize_conn_udt(self);
}

static void tb376fc_conn_set_udt_hook(id self, SEL _cmd, int udt) {
    if (tb376fc_is_mapped_client_udt(udt) && self != nil && g_conn_src_ivar_offset > 0) {
        id srcCfg = *(id *)((uint8_t *)self + g_conn_src_ivar_offset);
        if (srcCfg != nil) {
            const int srcDevType = ((int (*)(id, SEL))objc_msgSend)(
                srcCfg, sel_registerName("sourceDeviceType"));
            if (srcDevType == 15) {
                udt = 15;
            }
        }
    }
    if (g_orig_conn_set_udt) {
        g_orig_conn_set_udt(self, _cmd, udt);
    }
}

static int tb376fc_conn_get_udt_hook(id self, SEL _cmd) {
    int val = g_orig_conn_get_udt ? g_orig_conn_get_udt(self, _cmd) : 0;
    if (tb376fc_is_mapped_client_udt(val) && self != nil && g_conn_src_ivar_offset > 0) {
        id srcCfg = *(id *)((uint8_t *)self + g_conn_src_ivar_offset);
        if (srcCfg != nil) {
            const int srcDevType = ((int (*)(id, SEL))objc_msgSend)(
                srcCfg, sel_registerName("sourceDeviceType"));
            if (srcDevType == 15) {
                return 15;
            }
        }
    }
    return val;
}

static id tb376fc_union_preset_arrays(id arrA, id arrB) {
    if (arrA == nil && arrB == nil) {
        return nil;
    }
    Class mutArrCls = objc_getClass("NSMutableArray");
    if (!mutArrCls) {
        return nil;
    }
    id allocObj = ((id (*)(id, SEL))objc_msgSend)((id)mutArrCls, sel_registerName("alloc"));
    if (!allocObj) {
        return nil;
    }
    id out = ((id (*)(id, SEL, unsigned long))objc_msgSend)(
        allocObj, sel_registerName("initWithCapacity:"), 16UL);
    if (!out) {
        return nil;
    }
    SEL selCount = sel_registerName("count");
    SEL selObjAt = sel_registerName("objectAtIndex:");
    SEL selContains = sel_registerName("containsObject:");
    SEL selAdd = sel_registerName("addObject:");
    id srcs[2] = { arrA, arrB };
    for (int s = 0; s < 2; ++s) {
        if (srcs[s] == nil) continue;
        const unsigned long n = ((unsigned long (*)(id, SEL))objc_msgSend)(srcs[s], selCount);
        for (unsigned long i = 0UL; i < n; ++i) {
            id item = ((id (*)(id, SEL, unsigned long))objc_msgSend)(srcs[s], selObjAt, i);
            if (item != nil && !((BOOL (*)(id, SEL, id))objc_msgSend)(out, selContains, item)) {
                ((void (*)(id, SEL, id))objc_msgSend)(out, selAdd, item);
            }
        }
    }
    id imm = ((id (*)(id, SEL))objc_msgSend)(out, sel_registerName("copy"));
    tb376fc_objc_release(out);
    return imm; /* +1 */
}

static id tb376fc_merge_rate_dicts(id dictA, id dictB) {
    if (dictA == nil && dictB == nil) {
        return nil;
    }
    Class mutDictCls = objc_getClass("NSMutableDictionary");
    if (!mutDictCls) {
        return nil;
    }
    id allocObj = ((id (*)(id, SEL))objc_msgSend)((id)mutDictCls, sel_registerName("alloc"));
    if (!allocObj) {
        return nil;
    }
    id out = ((id (*)(id, SEL, unsigned long))objc_msgSend)(
        allocObj, sel_registerName("initWithCapacity:"), 16UL);
    if (!out) {
        return nil;
    }
    SEL selAddEntries = sel_registerName("addEntriesFromDictionary:");
    if (dictB != nil) {
        ((void (*)(id, SEL, id))objc_msgSend)(out, selAddEntries, dictB);
    }
    if (dictA != nil) {
        ((void (*)(id, SEL, id))objc_msgSend)(out, selAddEntries, dictA);
    }
    id imm = ((id (*)(id, SEL))objc_msgSend)(out, sel_registerName("copy"));
    tb376fc_objc_release(out);
    return imm; /* +1 */
}

/* Hook 3 (): Union AVCaptureSessionPresets + preset min/max frame-rate dicts across
 * same-resolution ('420v','420f') pairs on our TB376FC sources so AVFCapture's strict
 * BuiltInWideAngleCamera '420f' preset lookup never returns nil. */
static id tb376fc_backing_init_hook(id self,
                                    SEL _cmd,
                                    uint32_t mediaType,
                                    id attributes,
                                    id cachedProperties,
                                    id formats,
                                    id missingFormatNames,
                                    id syncIDs,
                                    id unsyncIDs) {
    if (mediaType == 0x76696465U /* 'vide' */ &&
        attributes != nil && formats != nil && g_fmt_dict_ivar_offset > 0) {
        SEL selObjForKey = sel_registerName("objectForKey:");
        id kDevType = tb376fc_make_nsstr("DeviceType");
        id kUid     = tb376fc_make_nsstr("UniqueID");
        id dtVal    = kDevType ? ((id (*)(id, SEL, id))objc_msgSend)(attributes, selObjForKey, kDevType) : nil;
        id uidVal   = kUid ? ((id (*)(id, SEL, id))objc_msgSend)(attributes, selObjForKey, kUid) : nil;
        const int devType = (dtVal != nil) ? ((int (*)(id, SEL))objc_msgSend)(dtVal, sel_registerName("intValue")) : 0;
        const int isOurs  = (devType == 15 && tb376fc_uid_is_tb376fc(uidVal));
        tb376fc_objc_release(kDevType);
        tb376fc_objc_release(kUid);

        if (isOurs) {
            SEL selCount = sel_registerName("count");
            SEL selObjAt = sel_registerName("objectAtIndex:");
            SEL selFmt   = sel_registerName("format");
            SEL selDims  = sel_registerName("dimensions");
            const unsigned long cnt = ((unsigned long (*)(id, SEL))objc_msgSend)(formats, selCount);
            if (cnt >= 1UL && cnt <= 32UL) {
                id fmtObjs[32];
                id origDicts[32];
                id newDicts[32];
                uint32_t pfs[32];
                Tb376fcVideoDims dims[32];
                for (unsigned long i = 0UL; i < cnt; ++i) {
                    fmtObjs[i]   = ((id (*)(id, SEL, unsigned long))objc_msgSend)(formats, selObjAt, i);
                    origDicts[i] = fmtObjs[i] ? *(id *)((uint8_t *)fmtObjs[i] + g_fmt_dict_ivar_offset) : nil;
                    newDicts[i]  = nil;
                    pfs[i]       = fmtObjs[i] ? ((uint32_t (*)(id, SEL))objc_msgSend)(fmtObjs[i], selFmt) : 0U;
                    dims[i]      = fmtObjs[i] ? ((Tb376fcVideoDims (*)(id, SEL))objc_msgSend)(fmtObjs[i], selDims)
                                              : (Tb376fcVideoDims){0, 0};
                }

                id kPresets = tb376fc_make_nsstr("AVCaptureSessionPresets");
                id kMinFps  = tb376fc_make_nsstr("VideoDefaultMinFrameRatesForPresets");
                id kMaxFps  = tb376fc_make_nsstr("VideoDefaultMaxFrameRatesForPresets");
                SEL selSetObj = sel_registerName("setObject:forKey:");
                unsigned long merged = 0UL;
                unsigned long vfxScrubTot = 0UL;

                for (unsigned long i = 0UL; i < cnt; ++i) {
                    if (origDicts[i] == nil) continue;
                    const uint32_t wantPartner =
                        (pfs[i] == 0x34323076U /* '420v' */) ? 0x34323066U /* '420f' */
                      : (pfs[i] == 0x34323066U /* '420f' */) ? 0x34323076U /* '420v' */ : 0U;
                    unsigned long partner = cnt;
                    if (wantPartner != 0U) {
                        for (unsigned long j = 0UL; j < cnt; ++j) {
                            if (j != i && origDicts[j] != nil && pfs[j] == wantPartner &&
                                dims[j].width == dims[i].width && dims[j].height == dims[i].height) {
                                partner = j;
                                break;
                            }
                        }
                    }
                    if (partner >= cnt && !g_vfx_disabled) continue;

                    id mut = ((id (*)(id, SEL))objc_msgSend)(origDicts[i], sel_registerName("mutableCopy"));
                    if (mut == nil) continue;
                    if (partner < cnt) {
                        if (kPresets != nil) {
                            id pA = ((id (*)(id, SEL, id))objc_msgSend)(origDicts[i], selObjForKey, kPresets);
                            id pB = ((id (*)(id, SEL, id))objc_msgSend)(origDicts[partner], selObjForKey, kPresets);
                            id uP = tb376fc_union_preset_arrays(pA, pB);
                            if (uP != nil) {
                                ((void (*)(id, SEL, id, id))objc_msgSend)(mut, selSetObj, uP, kPresets);
                                tb376fc_objc_release(uP);
                            }
                        }
                        if (kMinFps != nil) {
                            id mA = ((id (*)(id, SEL, id))objc_msgSend)(origDicts[i], selObjForKey, kMinFps);
                            id mB = ((id (*)(id, SEL, id))objc_msgSend)(origDicts[partner], selObjForKey, kMinFps);
                            id uM = tb376fc_merge_rate_dicts(mA, mB);
                            if (uM != nil) {
                                ((void (*)(id, SEL, id, id))objc_msgSend)(mut, selSetObj, uM, kMinFps);
                                tb376fc_objc_release(uM);
                            }
                        }
                        if (kMaxFps != nil) {
                            id xA = ((id (*)(id, SEL, id))objc_msgSend)(origDicts[i], selObjForKey, kMaxFps);
                            id xB = ((id (*)(id, SEL, id))objc_msgSend)(origDicts[partner], selObjForKey, kMaxFps);
                            id uX = tb376fc_merge_rate_dicts(xA, xB);
                            if (uX != nil) {
                                ((void (*)(id, SEL, id, id))objc_msgSend)(mut, selSetObj, uX, kMaxFps);
                                tb376fc_objc_release(uX);
                            }
                        }
                    }
                    const unsigned long scrubbed = tb376fc_scrub_vfx_dict(mut);
                    vfxScrubTot += scrubbed;
                    if (partner < cnt || scrubbed > 0UL) {
                        newDicts[i] = ((id (*)(id, SEL))objc_msgSend)(mut, sel_registerName("copy"));
                        if (newDicts[i] != nil && partner < cnt) {
                            merged += 1UL;
                        }
                    }
                    tb376fc_objc_release(mut);
                }

                for (unsigned long i = 0UL; i < cnt; ++i) {
                    if (newDicts[i] != nil && fmtObjs[i] != nil) {
                        id *slot = (id *)((uint8_t *)fmtObjs[i] + g_fmt_dict_ivar_offset);
                        id oldD = *slot;
                        *slot = newDicts[i]; /* transfers +1 ownership */
                        tb376fc_objc_release(oldD);
                    }
                }
                tb376fc_objc_release(kPresets);
                tb376fc_objc_release(kMinFps);
                tb376fc_objc_release(kMaxFps);

                if (merged > 0UL || vfxScrubTot > 0UL) {
                    const uint32_t logIdx = __atomic_fetch_add(&g_fmt_union_logs, 1U, __ATOMIC_RELAXED);
                    if (logIdx < 8U) {
                        char line[96];
                        snprintf(line, sizeof(line), "h6isp fmt_union #%u cnt=%lu merged=%lu vfx=%lu",
                                 logIdx + 1U, cnt, merged, vfxScrubTot);
                        tb376fc_h6isp_log(line);
                    }
                }
            }
        }
    }
    return g_orig_backing_init
        ? g_orig_backing_init(self, _cmd, mediaType, attributes, cachedProperties, formats,
                              missingFormatNames, syncIDs, unsyncIDs)
        : nil;
}

/* ============================================================================
 * (strictly gated on tb376fc-e2e-probe=1; ZERO hooks & 0 ns in prod):
 *   A) BWGraph start: active node topology dump (`h6isp graph #N ...`)
 *   B) BWImageQueueSinkNode & BWRemoteQueueSinkNode exit `now - PTS` age_ms
 *      (`h6isp sink <IQ|RQ> inst=%u f=%u age=%d/%dms gap=%ums fmt=%08x %lux%lu`)
 *      using dlsym(RTLD_DEFAULT) so H6ISP keeps 0 new dylib link dependencies.
 * ============================================================================ */
typedef Tb376fcCMTime (*Tb376fcGetPtsFn)(void *);
typedef void *(*Tb376fcGetHostClkFn)(void);
typedef Tb376fcCMTime (*Tb376fcClkGetTimeFn)(void *);
typedef void *(*Tb376fcGetImgBufFn)(void *);
typedef uint32_t (*Tb376fcCvGetFmtFn)(void *);
typedef size_t (*Tb376fcCvGetDimFn)(void *);
typedef const void *(*Tb376fcCmGetAttachFn)(void *, const void *, uint32_t *);

#define TB376FC_STILL_ATTACH_KEY_COUNT 4U
static void *g_cm_syms[8];
static const void *g_still_attach_keys[TB376FC_STILL_ATTACH_KEY_COUNT];
static dispatch_once_t g_cm_syms_once = 0;

static void tb376fc_resolve_cm_syms(void *ctx) {
    (void)ctx;
    static const char *const kNames[8] = {
        "CMSampleBufferGetPresentationTimeStamp",
        "CMClockGetHostTimeClock",
        "CMClockGetTime",
        "CMSampleBufferGetImageBuffer",
        "CVPixelBufferGetPixelFormatType",
        "CVPixelBufferGetWidth",
        "CVPixelBufferGetHeight",
        "CMGetAttachment",
    };
    for (unsigned i = 0U; i < 8U; ++i) {
        g_cm_syms[i] = dlsym(RTLD_DEFAULT, kNames[i]);
    }
    static const char *const kStillSymNames[TB376FC_STILL_ATTACH_KEY_COUNT] = {
        "kFigCaptureSampleBufferAttachmentKey_StillSettings",
        "kFigCaptureSampleBufferAttachmentKey_StillImageSettings",
        "kFigCaptureSampleBufferAttachmentKey_StillImageCaptureSettings",
        "kFigCaptureSampleBufferAttachmentKey_CaptureStillImageNow",
    };
    static const char *const kStillKeyLiterals[TB376FC_STILL_ATTACH_KEY_COUNT] = {
        "StillSettings",
        "StillImageSettings",
        "StillImageCaptureSettings",
        "CaptureStillImageNow",
    };
    for (unsigned i = 0U; i < TB376FC_STILL_ATTACH_KEY_COUNT; ++i) {
        const void *const *symPtr = (const void *const *)dlsym(RTLD_DEFAULT, kStillSymNames[i]);
        if (symPtr != NULL && *symPtr != NULL) {
            g_still_attach_keys[i] = *symPtr;
        } else {
            g_still_attach_keys[i] = (const void *)tb376fc_make_nsstr(kStillKeyLiterals[i]);
        }
    }
}

static int tb376fc_sbuf_is_still_capture(void *sbuf) {
    if (sbuf == NULL || g_cm_syms[7] == NULL) {
        return 0;
    }
    Tb376fcCmGetAttachFn getAttach = (Tb376fcCmGetAttachFn)g_cm_syms[7];
    for (unsigned i = 0U; i < TB376FC_STILL_ATTACH_KEY_COUNT; ++i) {
        if (g_still_attach_keys[i] != NULL &&
            getAttach(sbuf, g_still_attach_keys[i], NULL) != NULL) {
            return 1;
        }
    }
    return 0;
}

__attribute__((noinline))
static int64_t tb376fc_cmtime_to_ns(Tb376fcCMTime t, int *out_valid) {
    if ((t.flags & 1U) == 0U || t.timescale <= 0) {
        *out_valid = 0;
        return 0;
    }
    *out_valid = 1;
    if (t.timescale == 1000000000) return t.value;
    return (t.value / (int64_t)t.timescale) * INT64_C(1000000000) +
           ((t.value % (int64_t)t.timescale) * INT64_C(1000000000)) / (int64_t)t.timescale;
}

static BOOL tb376fc_responds(id obj, SEL sel) {
    return obj && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(obj, sel_registerName("respondsToSelector:"), sel);
}

static BOOL tb376fc_graph_start_hook(id self, SEL _cmd, id *outErr) {
    BOOL ok = g_orig_graph_start ? g_orig_graph_start(self, _cmd, outErr) : NO;
    const uint32_t logIdx = __atomic_fetch_add(&g_graph_logs, 1U, __ATOMIC_RELAXED);
    if (logIdx >= 24U || self == nil) return ok;
    SEL sNodes = sel_registerName("nodes");
    id nodes = tb376fc_responds(self, sNodes)
        ? ((id (*)(id, SEL))objc_msgSend)(self, sNodes)
        : (g_graph_nodes_ivar_offset > 0 ? *(id *)((uint8_t *)self + g_graph_nodes_ivar_offset) : nil);
    unsigned long cnt = 0UL;
    char names[120];
    names[0] = '\0';
    size_t pos = 0U;
    int part = 0;
    if (tb376fc_responds(nodes, sel_registerName("count"))) {
        cnt = ((unsigned long (*)(id, SEL))objc_msgSend)(nodes, sel_registerName("count"));
        SEL sAt = sel_registerName("objectAtIndex:");
        for (unsigned long i = 0UL; i < cnt; ++i) {
            id nd = ((id (*)(id, SEL, unsigned long))objc_msgSend)(nodes, sAt, i);
            char abbr[24];
            size_t alen = tb376fc_abbreviate_bw_node_name(nd ? object_getClassName(nd) : "nil", abbr, sizeof(abbr));
            if (alen == 0U) continue;
            if (pos > 0U && pos + 1U + alen >= sizeof(names)) {
                char line[156];
                if (part == 0) {
                    snprintf(line, sizeof(line), "h6isp graph #%u ok=%d cnt=%lu %s",
                             logIdx + 1U, ok ? 1 : 0, cnt, names);
                } else {
                    snprintf(line, sizeof(line), "h6isp graph+ #%u %s", logIdx + 1U, names);
                }
                tb376fc_h6isp_log(line);
                part += 1;
                pos = 0U;
                names[0] = '\0';
            }
            if (pos) names[pos++] = ',';
            memcpy(names + pos, abbr, alen);
            pos += alen;
            names[pos] = '\0';
        }
    }
    char line[156];
    if (part == 0) {
        snprintf(line, sizeof(line), "h6isp graph #%u ok=%d cnt=%lu %s",
                 logIdx + 1U, ok ? 1 : 0, cnt, names[0] ? names : "none");
    } else {
        snprintf(line, sizeof(line), "h6isp graph+ #%u %s", logIdx + 1U, names);
    }
    tb376fc_h6isp_log(line);
    return ok;
}

typedef struct Tb376fcSinkSlot {
    uintptr_t ptr;
    uint32_t  inst_id;
    int       is_rq;
    uint32_t  frames;
    int64_t   last_now_ns;
    int64_t   age_sum_ms;
    int32_t   age_max_ms;
    uint32_t  age_cnt;
    uint32_t  gap_max_ms;
} Tb376fcSinkSlot;

#define TB376FC_SINK_SLOTS 8U
static os_unfair_lock  g_sink_lock = OS_UNFAIR_LOCK_INIT;
static Tb376fcSinkSlot g_sink_slots[TB376FC_SINK_SLOTS];
static uint32_t        g_sink_next_id = 0U;

static void tb376fc_sink_note_sample(int is_rq, id self, void *sbuf) {
    if (!self || !sbuf || __atomic_load_n(&g_sink_logs, __ATOMIC_RELAXED) >= 40U) return;
    dispatch_once_f(&g_cm_syms_once, NULL, tb376fc_resolve_cm_syms);
    if (!g_cm_syms[0]) return;

    int ptsOk = 0, nowOk = 0;
    const int64_t ptsNs = tb376fc_cmtime_to_ns(((Tb376fcGetPtsFn)g_cm_syms[0])(sbuf), &ptsOk);
    int64_t nowNs = 0;
    if (g_cm_syms[1] && g_cm_syms[2]) {
        void *clk = ((Tb376fcGetHostClkFn)g_cm_syms[1])();
        if (clk) nowNs = tb376fc_cmtime_to_ns(((Tb376fcClkGetTimeFn)g_cm_syms[2])(clk), &nowOk);
    }
    if (!nowOk) nowNs = (int64_t)clock_gettime_nsec_np(CLOCK_UPTIME_RAW);

    const int32_t ageMs = ptsOk ? tb376fc_sink_age_ms(nowNs, ptsNs) : -999999;
    uint32_t fmt = 0U;
    size_t w = 0U, h = 0U;
    void *pb = g_cm_syms[3] ? ((Tb376fcGetImgBufFn)g_cm_syms[3])(sbuf) : NULL;
    if (pb) {
        if (g_cm_syms[4]) fmt = ((Tb376fcCvGetFmtFn)g_cm_syms[4])(pb);
        if (g_cm_syms[5]) w   = ((Tb376fcCvGetDimFn)g_cm_syms[5])(pb);
        if (g_cm_syms[6]) h   = ((Tb376fcCvGetDimFn)g_cm_syms[6])(pb);
    }

    char line[156];
    int doLog = 0;
    const uintptr_t key = (uintptr_t)self;

    os_unfair_lock_lock(&g_sink_lock);
    uint32_t idx = TB376FC_SINK_SLOTS;
    for (uint32_t i = 0U; i < TB376FC_SINK_SLOTS; ++i) {
        if (g_sink_slots[i].ptr == key && g_sink_slots[i].is_rq == is_rq) {
            idx = i;
            break;
        }
    }
    if (idx == TB376FC_SINK_SLOTS) {
        idx = g_sink_next_id % TB376FC_SINK_SLOTS;
        g_sink_next_id += 1U;
        memset(&g_sink_slots[idx], 0, sizeof(g_sink_slots[idx]));
        g_sink_slots[idx].ptr = key;
        g_sink_slots[idx].inst_id = g_sink_next_id;
        g_sink_slots[idx].is_rq = is_rq;
    }
    Tb376fcSinkSlot *sl = &g_sink_slots[idx];
    sl->frames += 1U;
    if (sl->last_now_ns > 0 && nowNs > sl->last_now_ns) {
        uint64_t g = (uint64_t)(nowNs - sl->last_now_ns) / UINT64_C(1000000);
        uint32_t g32 = (g > 99999U) ? 99999U : (uint32_t)g;
        if (g32 > sl->gap_max_ms) sl->gap_max_ms = g32;
    }
    sl->last_now_ns = nowNs;
    if (ptsOk) {
        sl->age_sum_ms += (int64_t)ageMs;
        if (sl->age_cnt == 0U || ageMs > sl->age_max_ms) sl->age_max_ms = ageMs;
        sl->age_cnt += 1U;
    }
    if (sl->frames == 15U || (sl->frames % 60U) == 0U) {
        if (__atomic_fetch_add(&g_sink_logs, 1U, __ATOMIC_RELAXED) < 40U) {
            int32_t avgAge = sl->age_cnt ? (int32_t)(sl->age_sum_ms / (int64_t)sl->age_cnt) : -999;
            int32_t maxAge = sl->age_cnt ? sl->age_max_ms : -999;
            snprintf(line, sizeof(line),
                     "h6isp sink %s inst=%u f=%u age=%d/%dms gap=%ums fmt=%08x %lux%lu",
                     is_rq ? "RQ" : "IQ", (unsigned)sl->inst_id, (unsigned)sl->frames,
                     (int)avgAge, (int)maxAge, (unsigned)sl->gap_max_ms,
                     (unsigned)fmt, (unsigned long)w, (unsigned long)h);
            doLog = 1;
        }
        sl->age_sum_ms = 0;
        sl->age_cnt = 0U;
        sl->gap_max_ms = 0U;
    }
    os_unfair_lock_unlock(&g_sink_lock);

    if (doLog) tb376fc_h6isp_log(line);
}

static void tb376fc_iq_render_hook(id self, SEL _cmd, void *sbuf, id input) {
    tb376fc_sink_note_sample(0, self, sbuf);
    if (g_orig_iq_render) {
        g_orig_iq_render(self, _cmd, sbuf, input);
    }
}

static void tb376fc_rq_render_hook(id self, SEL _cmd, void *sbuf, id input) {
    tb376fc_sink_note_sample(1, self, sbuf);
    if (g_orig_rq_render) {
        g_orig_rq_render(self, _cmd, sbuf, input);
    }
}

/* ============================================================================
 * Stale-Frame Drop Guard on BWPixelTransferNode `-renderSampleBuffer:forInput:`
 *   Default ON in BOTH verify & prod (kill-switch `tb376fc-cam-drop-stale=0`).
 *   Drops stale video frames (>75ms, <5000ms) pre-GPU with >=10 FPS anti-starvation
 *   floor (`consec_drops < 2`) so transient GPU contention cannot build standing lag.
 *   Diagnostic `h6isp ptx` logging runs ONLY when `tb376fc-e2e-probe=1` (0 ns in prod).
 * ============================================================================ */
typedef struct Tb376fcPtxSlot {
    uintptr_t           ptr;
    Tb376fcPtxDropState st;
} Tb376fcPtxSlot;

#define TB376FC_PTX_SLOTS 8U
static os_unfair_lock g_ptx_lock = OS_UNFAIR_LOCK_INIT;
static Tb376fcPtxSlot g_ptx_slots[TB376FC_PTX_SLOTS];
static uint32_t       g_ptx_next_idx = 0U;

static void tb376fc_ptn_render_hook(id self, SEL _cmd, void *sbuf, id input) {
    if (self != nil && sbuf != NULL && g_drop_stale_enabled) {
        dispatch_once_f(&g_cm_syms_once, NULL, tb376fc_resolve_cm_syms);
        void *pb = g_cm_syms[3] ? ((Tb376fcGetImgBufFn)g_cm_syms[3])(sbuf) : NULL;
        const int isStill = (pb != NULL) ? tb376fc_sbuf_is_still_capture(sbuf) : 0;
        if (pb != NULL && !isStill && g_cm_syms[0] != NULL) {
            int ptsOk = 0, nowOk = 0;
            const int64_t ptsNs = tb376fc_cmtime_to_ns(((Tb376fcGetPtsFn)g_cm_syms[0])(sbuf), &ptsOk);
            int64_t nowNs = 0;
            if (g_cm_syms[1] && g_cm_syms[2]) {
                void *clk = ((Tb376fcGetHostClkFn)g_cm_syms[1])();
                if (clk) nowNs = tb376fc_cmtime_to_ns(((Tb376fcClkGetTimeFn)g_cm_syms[2])(clk), &nowOk);
            }
            if (!nowOk) nowNs = (int64_t)clock_gettime_nsec_np(CLOCK_UPTIME_RAW);

            const uintptr_t key = (uintptr_t)self;
            int doDrop = 0;
            int doLog = 0;
            char line[128];

            os_unfair_lock_lock(&g_ptx_lock);
            uint32_t idx = TB376FC_PTX_SLOTS;
            for (uint32_t i = 0U; i < TB376FC_PTX_SLOTS; ++i) {
                if (g_ptx_slots[i].ptr == key) {
                    idx = i;
                    break;
                }
            }
            if (idx == TB376FC_PTX_SLOTS) {
                idx = g_ptx_next_idx % TB376FC_PTX_SLOTS;
                g_ptx_next_idx += 1U;
                memset(&g_ptx_slots[idx], 0, sizeof(g_ptx_slots[idx]));
                g_ptx_slots[idx].ptr = key;
            }
            Tb376fcPtxDropState *st = &g_ptx_slots[idx].st;
            doDrop = tb376fc_ptx_should_drop_stale_ex(st, 1, 1, isStill, ptsOk, nowNs, ptsNs);
            if (doDrop && g_e2e_diag_enabled) {
                const uint32_t d = st->total_drops;
                if ((d == 1U || d == 5U || (d % 15U) == 0U) &&
                    __atomic_fetch_add(&g_ptx_logs, 1U, __ATOMIC_RELAXED) < 20U) {
                    const int32_t avgAge = st->drop_age_cnt
                        ? (int32_t)(st->drop_age_sum_ms / (int64_t)st->drop_age_cnt)
                        : 0;
                    snprintf(line, sizeof(line), "h6isp ptx drop=%u pass=%u age=%d/%d",
                             (unsigned)d, (unsigned)st->total_passes,
                             (int)avgAge, (int)st->drop_age_max_ms);
                    st->drop_age_sum_ms = 0;
                    st->drop_age_max_ms = 0;
                    st->drop_age_cnt = 0U;
                    doLog = 1;
                }
            }
            os_unfair_lock_unlock(&g_ptx_lock);

            if (doLog) {
                tb376fc_h6isp_log(line);
            }
            if (doDrop) {
                return;
            }
        }
    }
    if (g_orig_ptn_render) {
        g_orig_ptn_render(self, _cmd, sbuf, input);
    }
}

/* ============================================================================
 * Zero-ANE VideoEffects Disable (ALWAYS active in verify & prod; opt-in kill-switch
 * `tb376fc-cam-vfx=1` in kern.bootargs to re-enable):
 *   SM8735P has no Apple Neural Engine (ANE); BWBackgroundBlurNode runs neural
 *   segmentation/bokeh/hand-gesture inference on CPU+Metal fallback, adding 0.3-1s
 *   FaceTime lag, 2x-4x frame gaps, >200 MiB GPU memory churn, and reopen stalls.
 *   Dynamically binds only exact BOOL getters (0 args -> NO) and BOOL setters
 *   (1 arg -> orig(NO)) on CMCapture format/config classes via class_copyMethodList.
 * ============================================================================ */
typedef struct Tb376fcVfxSetterEntry {
    Class            cls;
    SEL              sel;
    Tb376fcSetBoolFn orig;
} Tb376fcVfxSetterEntry;

#define TB376FC_VFX_MAX_SETTERS 48U
static Tb376fcVfxSetterEntry g_vfx_setters[TB376FC_VFX_MAX_SETTERS];
static unsigned              g_vfx_setter_cnt = 0U;

static BOOL tb376fc_vfx_ret_no(id self, SEL _cmd) {
    (void)self;
    (void)_cmd;
    return NO;
}

static void tb376fc_vfx_set_bool_no(id self, SEL _cmd, BOOL val) {
    (void)val;
    const unsigned cnt = __atomic_load_n(&g_vfx_setter_cnt, __ATOMIC_ACQUIRE);
    for (Class c = object_getClass(self); c != NULL; c = class_getSuperclass(c)) {
        for (unsigned i = 0U; i < cnt; ++i) {
            if (g_vfx_setters[i].cls == c && g_vfx_setters[i].sel == _cmd) {
                g_vfx_setters[i].orig(self, _cmd, NO);
                return;
            }
        }
    }
}

static void tb376fc_hook_vfx_class(Class cls, int is_config, unsigned *out_get, unsigned *out_set) {
    if (!cls) {
        return;
    }
    unsigned int mcnt = 0U;
    Method *mlist = class_copyMethodList(cls, &mcnt);
    if (!mlist) {
        return;
    }
    for (unsigned int i = 0U; i < mcnt; ++i) {
        Method m = mlist[i];
        SEL sel = method_getName(m);
        const char *name = sel ? sel_getName(sel) : NULL;
        const char *enc = method_getTypeEncoding(m);
        if (!name || !enc) {
            continue;
        }
        const unsigned int nargs = method_getNumberOfArguments(m);
        if (nargs == 2U && (enc[0] == 'B' || enc[0] == 'c')) {
            const int match = is_config
                ? tb376fc_is_vfx_config_getter_sel(name)
                : tb376fc_is_vfx_support_sel(name);
            if (match) {
                IMP orig = method_getImplementation(m);
                if (orig && orig != (IMP)tb376fc_vfx_ret_no) {
                    (void)method_setImplementation(m, (IMP)tb376fc_vfx_ret_no);
                    if (out_get) *out_get += 1U;
                }
            }
        } else if (is_config && nargs == 3U && enc[0] == 'v' && tb376fc_is_vfx_config_setter_sel(name)) {
            char arg2[8];
            arg2[0] = '\0';
            method_getArgumentType(m, 2U, arg2, sizeof(arg2));
            if (arg2[0] == 'B' || arg2[0] == 'c') {
                IMP orig = method_getImplementation(m);
                const unsigned cur = __atomic_load_n(&g_vfx_setter_cnt, __ATOMIC_RELAXED);
                if (orig && orig != (IMP)tb376fc_vfx_set_bool_no && cur < TB376FC_VFX_MAX_SETTERS) {
                    g_vfx_setters[cur].cls  = cls;
                    g_vfx_setters[cur].sel  = sel;
                    g_vfx_setters[cur].orig = (Tb376fcSetBoolFn)orig;
                    __atomic_store_n(&g_vfx_setter_cnt, cur + 1U, __ATOMIC_RELEASE);
                    (void)method_setImplementation(m, (IMP)tb376fc_vfx_set_bool_no);
                    if (out_set) *out_set += 1U;
                }
            }
        }
    }
    free(mlist);
}

/* ============================================================================
 * CoreRepairCore XPC Deadlock Suppression (default ON in verify & prod;
 * opt-in kill-switch `tb376fc-cam-corerepair=1`):
 *   Blocks synchronous NSXPCConnection("com.apple.CoreRepairCoreXPCService")
 *   from _FigCaptureDeviceCoreRepairStatusesByKeys -> _CRGetComponentState,
 *   which otherwise stalls for ~46.8s under dispatch_once on non-Apple-FDR
 *   hardware and deadlocks the first cold Rear AVCaptureSession (-11819/-11803).
 *   -[NSXPCConnection dealloc] is verified nil-safe for freshly alloc'd objects,
 *   and _CRGetComponentState handles nil NSXPCConnection cleanly (returns 0).
 * ============================================================================ */
static id tb376fc_xpc_init_svc_hook(id self, SEL _cmd, id serviceName) {
    if (g_corerepair_disabled && serviceName != nil) {
        SEL selUtf8 = sel_registerName("UTF8String");
        if (tb376fc_responds(serviceName, selUtf8)) {
            const char *name = ((const char *(*)(id, SEL))objc_msgSend)(serviceName, selUtf8);
            if (tb376fc_is_corerepair_xpc_service(name)) {
                const uint32_t logIdx = __atomic_fetch_add(&g_corerepair_skip_logs, 1U, __ATOMIC_RELAXED);
                if (logIdx < 4U) {
                    char line[128];
                    snprintf(line, sizeof(line), "h6isp xpc_skip #%u svc=%.64s", logIdx + 1U, name);
                    tb376fc_h6isp_log(line);
                }
                tb376fc_objc_release(self);
                return nil;
            }
        }
    }
    return g_orig_xpc_init_svc ? g_orig_xpc_init_svc(self, _cmd, serviceName) : nil;
}

/* ============================================================================
 * Movie Recording SW H.264 Fallback Sanitizer (default ON in verify & prod;
 * opt-in kill-switch `tb376fc-cam-hevc=1`):
 *   Layer 1 (above + FigCaptureSourceAttributes getters): disables HEVC/ProRes
 *   capability advertisement so AVCaptureMovieFileOutput & Camera.app choose
 *   "avc1" + Apple's AVH264Settings natively.
 *   Layer 2 (below): sanitizes FigCaptureMovieFileRecordingSettings and
 *   BWVideoCompressorNode compressionSettings if any caller explicitly requests
 *   an AVE-only codec ("hvc1"/"hev1"/ProRes), an HEVC ProfileLevel, or a
 *   hardware-only encoderSpecification key, routing cleanly to H264SW ("avc1").
 *   Returns +1 retained immutable NSDictionary when modified, or nil when clean.
 * ============================================================================ */
static id tb376fc_copy_sanitized_video_settings_depth(id dict, int depth, int *outChanged) {
    if (outChanged) {
        *outChanged = 0;
    }
    if (!g_hevc_disabled || dict == nil || depth > 1) {
        return nil;
    }
    Class dictCls = objc_getClass("NSDictionary");
    if (!dictCls) {
        return nil;
    }
    SEL selIsKind = sel_registerName("isKindOfClass:");
    if (!((BOOL (*)(id, SEL, Class))objc_msgSend)(dict, selIsKind, dictCls)) {
        return nil;
    }

    SEL selObjKey  = sel_registerName("objectForKey:");
    SEL selUtf8    = sel_registerName("UTF8String");
    SEL selCount   = sel_registerName("count");
    SEL selObjAt   = sel_registerName("objectAtIndex:");
    SEL selAllKeys = sel_registerName("allKeys");
    SEL selSetObj  = sel_registerName("setObject:forKey:");
    SEL selRemKey  = sel_registerName("removeObjectForKey:");

    id kCodec = tb376fc_make_nsstr("AVVideoCodecKey");
    id kComp  = tb376fc_make_nsstr("AVVideoCompressionPropertiesKey");
    id kEnc   = tb376fc_make_nsstr("AVVideoEncoderSpecificationKey");
    id kProf  = tb376fc_make_nsstr("ProfileLevel");

    int rewriteCodec = 0;
    if (kCodec != nil) {
        id codecVal = ((id (*)(id, SEL, id))objc_msgSend)(dict, selObjKey, kCodec);
        if (codecVal != nil && tb376fc_responds(codecVal, selUtf8)) {
            const char *cs = ((const char *(*)(id, SEL))objc_msgSend)(codecVal, selUtf8);
            if (tb376fc_is_unsupported_hw_video_codec(cs)) {
                rewriteCodec = 1;
            }
        }
    }

    int stripProfile = 0;
    id compProps = (kComp != nil) ? ((id (*)(id, SEL, id))objc_msgSend)(dict, selObjKey, kComp) : nil;
    if (compProps != nil && ((BOOL (*)(id, SEL, Class))objc_msgSend)(compProps, selIsKind, dictCls) &&
        kProf != nil) {
        id profVal = ((id (*)(id, SEL, id))objc_msgSend)(compProps, selObjKey, kProf);
        if (profVal != nil && tb376fc_responds(profVal, selUtf8)) {
            const char *ps = ((const char *(*)(id, SEL))objc_msgSend)(profVal, selUtf8);
            if (tb376fc_is_hevc_profile_level(ps)) {
                stripProfile = 1;
            }
        }
    }

    int stripEncSpec = 0;
    id encSpec = (kEnc != nil) ? ((id (*)(id, SEL, id))objc_msgSend)(dict, selObjKey, kEnc) : nil;
    if (encSpec != nil && ((BOOL (*)(id, SEL, Class))objc_msgSend)(encSpec, selIsKind, dictCls)) {
        id specKeys = ((id (*)(id, SEL))objc_msgSend)(encSpec, selAllKeys);
        const unsigned long sn = specKeys ? ((unsigned long (*)(id, SEL))objc_msgSend)(specKeys, selCount) : 0UL;
        for (unsigned long i = 0UL; i < sn; ++i) {
            id sk = ((id (*)(id, SEL, unsigned long))objc_msgSend)(specKeys, selObjAt, i);
            if (sk != nil && tb376fc_responds(sk, selUtf8)) {
                const char *ks = ((const char *(*)(id, SEL))objc_msgSend)(sk, selUtf8);
                if (tb376fc_is_hw_only_encoder_spec_key(ks)) {
                    stripEncSpec = 1;
                    break;
                }
            }
        }
    }

    id mut = nil;
    int anyChanged = (rewriteCodec || stripProfile || stripEncSpec) ? 1 : 0;

    if (depth == 0) {
        id topKeys = ((id (*)(id, SEL))objc_msgSend)(dict, selAllKeys);
        const unsigned long tn = topKeys ? ((unsigned long (*)(id, SEL))objc_msgSend)(topKeys, selCount) : 0UL;
        for (unsigned long i = 0UL; i < tn; ++i) {
            id tk = ((id (*)(id, SEL, unsigned long))objc_msgSend)(topKeys, selObjAt, i);
            if (tk == nil) continue;
            if (tb376fc_responds(tk, selUtf8)) {
                const char *tks = ((const char *(*)(id, SEL))objc_msgSend)(tk, selUtf8);
                if (tb376fc_eq_ci(tks, "AVVideoCompressionPropertiesKey") ||
                    tb376fc_eq_ci(tks, "AVVideoEncoderSpecificationKey")) {
                    continue;
                }
            }
            id tv = ((id (*)(id, SEL, id))objc_msgSend)(dict, selObjKey, tk);
            if (tv != nil && ((BOOL (*)(id, SEL, Class))objc_msgSend)(tv, selIsKind, dictCls)) {
                int subChanged = 0;
                id subSan = tb376fc_copy_sanitized_video_settings_depth(tv, 1, &subChanged);
                if (subChanged && subSan != nil) {
                    if (mut == nil) {
                        mut = ((id (*)(id, SEL))objc_msgSend)(dict, sel_registerName("mutableCopy"));
                    }
                    if (mut != nil) {
                        ((void (*)(id, SEL, id, id))objc_msgSend)(mut, selSetObj, subSan, tk);
                        anyChanged = 1;
                    }
                }
                tb376fc_objc_release(subSan);
            }
        }
    }

    if (!anyChanged) {
        tb376fc_objc_release(kCodec);
        tb376fc_objc_release(kComp);
        tb376fc_objc_release(kEnc);
        tb376fc_objc_release(kProf);
        tb376fc_objc_release(mut);
        return nil;
    }

    if (mut == nil) {
        mut = ((id (*)(id, SEL))objc_msgSend)(dict, sel_registerName("mutableCopy"));
    }
    if (mut == nil) {
        tb376fc_objc_release(kCodec);
        tb376fc_objc_release(kComp);
        tb376fc_objc_release(kEnc);
        tb376fc_objc_release(kProf);
        return nil;
    }

    if (rewriteCodec && kCodec != nil) {
        id avcStr = tb376fc_make_nsstr("avc1");
        if (avcStr != nil) {
            ((void (*)(id, SEL, id, id))objc_msgSend)(mut, selSetObj, avcStr, kCodec);
            tb376fc_objc_release(avcStr);
        }
        id mutKeys = ((id (*)(id, SEL))objc_msgSend)(mut, selAllKeys);
        const unsigned long mn = mutKeys ? ((unsigned long (*)(id, SEL))objc_msgSend)(mutKeys, selCount) : 0UL;
        for (unsigned long i = 0UL; i < mn; ++i) {
            id mk = ((id (*)(id, SEL, unsigned long))objc_msgSend)(mutKeys, selObjAt, i);
            if (mk != nil && tb376fc_responds(mk, selUtf8)) {
                const char *mks = ((const char *(*)(id, SEL))objc_msgSend)(mk, selUtf8);
                if (tb376fc_is_hevc_only_video_setting_key(mks)) {
                    ((void (*)(id, SEL, id))objc_msgSend)(mut, selRemKey, mk);
                }
            }
        }
    }

    if (stripProfile && compProps != nil && kComp != nil && kProf != nil) {
        id mutComp = ((id (*)(id, SEL))objc_msgSend)(compProps, sel_registerName("mutableCopy"));
        if (mutComp != nil) {
            ((void (*)(id, SEL, id))objc_msgSend)(mutComp, selRemKey, kProf);
            id immComp = ((id (*)(id, SEL))objc_msgSend)(mutComp, sel_registerName("copy"));
            tb376fc_objc_release(mutComp);
            if (immComp != nil) {
                ((void (*)(id, SEL, id, id))objc_msgSend)(mut, selSetObj, immComp, kComp);
                tb376fc_objc_release(immComp);
            }
        }
    }

    if (stripEncSpec && encSpec != nil && kEnc != nil) {
        id mutSpec = ((id (*)(id, SEL))objc_msgSend)(encSpec, sel_registerName("mutableCopy"));
        if (mutSpec != nil) {
            id specKeys = ((id (*)(id, SEL))objc_msgSend)(encSpec, selAllKeys);
            const unsigned long sn = specKeys ? ((unsigned long (*)(id, SEL))objc_msgSend)(specKeys, selCount) : 0UL;
            for (unsigned long i = 0UL; i < sn; ++i) {
                id sk = ((id (*)(id, SEL, unsigned long))objc_msgSend)(specKeys, selObjAt, i);
                if (sk != nil && tb376fc_responds(sk, selUtf8)) {
                    const char *ks = ((const char *(*)(id, SEL))objc_msgSend)(sk, selUtf8);
                    if (tb376fc_is_hw_only_encoder_spec_key(ks)) {
                        ((void (*)(id, SEL, id))objc_msgSend)(mutSpec, selRemKey, sk);
                    }
                }
            }
            id immSpec = ((id (*)(id, SEL))objc_msgSend)(mutSpec, sel_registerName("copy"));
            tb376fc_objc_release(mutSpec);
            if (immSpec != nil) {
                ((void (*)(id, SEL, id, id))objc_msgSend)(mut, selSetObj, immSpec, kEnc);
                tb376fc_objc_release(immSpec);
            }
        }
    }

    id imm = ((id (*)(id, SEL))objc_msgSend)(mut, sel_registerName("copy"));
    tb376fc_objc_release(mut);
    tb376fc_objc_release(kCodec);
    tb376fc_objc_release(kComp);
    tb376fc_objc_release(kEnc);
    tb376fc_objc_release(kProf);
    if (imm != nil && outChanged) {
        *outChanged = 1;
    }
    return imm; /* +1 */
}

static id tb376fc_copy_sanitized_video_settings(id dict, int *outChanged) {
    return tb376fc_copy_sanitized_video_settings_depth(dict, 0, outChanged);
}

static void tb376fc_movie_set_video_settings_hook(id self, SEL _cmd, id settings) {
    int changed = 0;
    id sanitized = tb376fc_copy_sanitized_video_settings(settings, &changed);
    if (changed && sanitized != nil) {
        const uint32_t logIdx = __atomic_fetch_add(&g_hevc_rewrite_logs, 1U, __ATOMIC_RELAXED);
        if (logIdx < 8U) {
            char line[96];
            snprintf(line, sizeof(line), "h6isp movie_set_vid #%u -> avc1", logIdx + 1U);
            tb376fc_h6isp_log(line);
        }
        if (g_orig_movie_set_vid_settings) {
            g_orig_movie_set_vid_settings(self, _cmd, sanitized);
        }
        tb376fc_objc_release(sanitized);
        return;
    }
    tb376fc_objc_release(sanitized);
    if (g_orig_movie_set_vid_settings) {
        g_orig_movie_set_vid_settings(self, _cmd, settings);
    }
}

static id tb376fc_movie_get_video_settings_hook(id self, SEL _cmd) {
    id origDict = g_orig_movie_get_vid_settings ? g_orig_movie_get_vid_settings(self, _cmd) : nil;
    if (origDict == nil || !g_hevc_disabled) {
        return origDict;
    }
    int changed = 0;
    id sanitized = tb376fc_copy_sanitized_video_settings(origDict, &changed);
    if (!changed || sanitized == nil) {
        tb376fc_objc_release(sanitized);
        return origDict;
    }
    /* Write-once associated cache for XPC-decoded settings that bypassed setVideoSettings:. */
    os_unfair_lock_lock(&g_movie_vidsettings_lock);
    id existing = objc_getAssociatedObject(self, &g_movie_vidsettings_assoc_key);
    if (existing != nil) {
        os_unfair_lock_unlock(&g_movie_vidsettings_lock);
        tb376fc_objc_release(sanitized);
        return existing;
    }
    objc_setAssociatedObject(self, &g_movie_vidsettings_assoc_key, sanitized, OBJC_ASSOCIATION_RETAIN);
    os_unfair_lock_unlock(&g_movie_vidsettings_lock);
    tb376fc_objc_release(sanitized);
    const uint32_t logIdx = __atomic_fetch_add(&g_hevc_rewrite_logs, 1U, __ATOMIC_RELAXED);
    if (logIdx < 8U) {
        char line[96];
        snprintf(line, sizeof(line), "h6isp movie_get_vid #%u -> avc1", logIdx + 1U);
        tb376fc_h6isp_log(line);
    }
    return sanitized;
}

static id tb376fc_vcomp_init_hook(id self,
                                  SEL _cmd,
                                  id compressionSettings,
                                  BOOL overCaptureEnabled,
                                  BOOL stereoVideoCompressionEnabled,
                                  float maxVideoFrameRate,
                                  BOOL delayedCompressorCleanupEnabled,
                                  int maxLossyCompressionLevel,
                                  id cameraInfoByPortType) {
    if (!g_orig_vcomp_init) {
        tb376fc_objc_release(self);
        return nil;
    }
    int changed = 0;
    id sanitized = tb376fc_copy_sanitized_video_settings(compressionSettings, &changed);
    id useSettings = (changed && sanitized != nil) ? sanitized : compressionSettings;
    if (changed && sanitized != nil) {
        const uint32_t logIdx = __atomic_fetch_add(&g_hevc_rewrite_logs, 1U, __ATOMIC_RELAXED);
        if (logIdx < 8U) {
            char line[96];
            snprintf(line, sizeof(line), "h6isp vcomp_init #%u -> avc1", logIdx + 1U);
            tb376fc_h6isp_log(line);
        }
    }
    id result = g_orig_vcomp_init(self,
                                  _cmd,
                                  useSettings,
                                  overCaptureEnabled,
                                  stereoVideoCompressionEnabled,
                                  maxVideoFrameRate,
                                  delayedCompressorCleanupEnabled,
                                  maxLossyCompressionLevel,
                                  cameraInfoByPortType);
    tb376fc_objc_release(sanitized);
    return result;
}

static int tb376fc_swizzle_class_own_inst(Class cls, const char *selName, IMP repl, IMP *outOrig) {
    if (!cls || !selName || !repl || !outOrig) {
        return 0;
    }
    SEL sel = sel_registerName(selName);
    Method m = class_getInstanceMethod(cls, sel);
    if (!m) {
        return 0;
    }
    IMP orig = method_getImplementation(m);
    if (!orig || orig == repl) {
        return 0;
    }
    *outOrig = orig;
    __atomic_thread_fence(__ATOMIC_RELEASE);
    Class sup = class_getSuperclass(cls);
    Method supM = sup ? class_getInstanceMethod(sup, sel) : NULL;
    if (supM == m) {
        return class_addMethod(cls, sel, repl, method_getTypeEncoding(m)) ? 2 : 0;
    }
    (void)method_setImplementation(m, repl);
    return 1;
}

static int tb376fc_swizzle_inst(Class cls, const char *selName, IMP repl, IMP *outOrig) {
    if (!cls) {
        return 0;
    }
    Method m = class_getInstanceMethod(cls, sel_registerName(selName));
    IMP orig = m ? method_getImplementation(m) : NULL;
    if (!orig) {
        return 0;
    }
    if (outOrig) {
        *outOrig = orig;
        __atomic_thread_fence(__ATOMIC_RELEASE);
    }
    (void)method_setImplementation(m, repl);
    return 1;
}

static int tb376fc_swizzle_cls(Class cls, const char *selName, IMP repl) {
    if (!cls) {
        return 0;
    }
    Method m = class_getClassMethod(cls, sel_registerName(selName));
    if (!m) {
        return 0;
    }
    (void)method_setImplementation(m, repl);
    return 1;
}

__attribute__((constructor))
static void tb376fc_h6isp_ctor(void) {
    if (g_hook_installed) {
        return;
    }

    Class cls = objc_getClass("BWFigCaptureDeviceVendor");
    if (!cls) {
        tb376fc_h6isp_log("h6isp ctor skip: no BWFigCaptureDeviceVendor");
        return;
    }

    SEL sel = sel_registerName(
        "initWithDefaultDeviceCreateFunction:cmioExtensionDeviceCreateFunction:cmioDiscoverySession:");
    Method m = class_getInstanceMethod(cls, sel);
    Ivar iv = class_getInstanceVariable(cls, "_defaultDeviceCreateFunction");
    if (!m || !iv) {
        char line[112];
        snprintf(line,
                 sizeof(line),
                 "h6isp ctor skip: m=%d iv=%d",
                 m != NULL ? 1 : 0,
                 iv != NULL ? 1 : 0);
        tb376fc_h6isp_log(line);
        return;
    }

    ptrdiff_t off = ivar_getOffset(iv);
    if (off <= 0 || off >= 256) {
        char line[96];
        snprintf(line, sizeof(line), "h6isp ctor skip: bad off=%td", off);
        tb376fc_h6isp_log(line);
        return;
    }

    IMP orig_imp = method_getImplementation(m);
    if (!orig_imp) {
        tb376fc_h6isp_log("h6isp ctor skip: null orig_imp");
        return;
    }

    g_default_fn_ivar_offset = off;
    g_orig_vendor_init = (Tb376fcVendorInitFn)orig_imp;
    __atomic_thread_fence(__ATOMIC_RELEASE);
    (void)method_setImplementation(m, (IMP)tb376fc_vendor_init_hook);
    g_hook_installed = 1;

    /* Read kern.bootargs once up front (size-query + 4096 B stack fast path + dynamic fallback
     * so long boot-args >= 1024 B never fail with ENOMEM and silently drop flags):
     *   - tb376fc-e2e-probe=1      -> enables graph/sink/ptx logs (0 ns in prod)
     *   - tb376fc-cam-vfx=1        -> opt-in kill-switch to re-enable VideoEffects (default OFF)
     *   - tb376fc-cam-drop-stale=0 -> opt-out kill-switch to disable BWPixelTransferNode stale drop */
    {
        char stackBuf[4096];
        char *heapBuf = NULL;
        const char *src = stackBuf;
        size_t needLen = 0U;
        memset(stackBuf, 0, sizeof(stackBuf));
        if (sysctlbyname("kern.bootargs", NULL, &needLen, NULL, 0) == 0 &&
            needLen >= sizeof(stackBuf) && needLen < (64U * 1024U)) {
            heapBuf = (char *)calloc(1U, needLen + 1U);
            if (heapBuf) {
                size_t readLen = needLen;
                if (sysctlbyname("kern.bootargs", heapBuf, &readLen, NULL, 0) == 0) {
                    heapBuf[needLen] = '\0';
                    src = heapBuf;
                }
            }
        } else {
            size_t readLen = sizeof(stackBuf) - 1U;
            if (sysctlbyname("kern.bootargs", stackBuf, &readLen, NULL, 0) == 0) {
                stackBuf[sizeof(stackBuf) - 1U] = '\0';
            }
        }
        g_e2e_diag_enabled    = tb376fc_bootargs_has_flag(src, "tb376fc-e2e-probe=1");
        g_vfx_disabled        = tb376fc_cam_vfx_disabled_for_bootargs(src);
        g_drop_stale_enabled  = tb376fc_cam_drop_stale_enabled_for_bootargs(src);
        g_corerepair_disabled = tb376fc_cam_corerepair_disabled_for_bootargs(src);
        g_hevc_disabled       = tb376fc_cam_hevc_disabled_for_bootargs(src);
        if (heapBuf) {
            free(heapBuf);
        }
    }

    char line[152];
    int crHooked = 0;
    if (g_corerepair_disabled) {
        Class xpcCls = objc_getClass("NSXPCConnection");
        crHooked = tb376fc_swizzle_class_own_inst(
            xpcCls, "initWithServiceName:", (IMP)tb376fc_xpc_init_svc_hook, (IMP *)&g_orig_xpc_init_svc);
    }
    Class reqCls = objc_getClass("BWVideoFormatRequirements");
    const int hookedFmt  = tb376fc_swizzle_inst(reqCls, "setSupportedPixelFormats:",
                                                (IMP)tb376fc_set_supported_pixel_formats_hook, &g_orig_set_supported_fmts);
    const int hookedPref = tb376fc_swizzle_inst(reqCls, "setPreferredPixelFormats:",
                                                (IMP)tb376fc_set_preferred_pixel_formats_hook, &g_orig_set_preferred_fmts);
    const int hookedAttr = tb376fc_swizzle_inst(reqCls, "initWithPixelBufferAttributes:",
                                                (IMP)tb376fc_init_with_pixel_buffer_attrs_hook, &g_orig_init_with_attrs);

    Class paramCls = objc_getClass("FigCaptureCameraParameters");
    static const char *const kLossySels[4] = {
        "previewMaxLossyCompressionLevel",
        "videoDataMaxLossyCompressionLevel",
        "stillImageMaxLossyCompressionLevel",
        "movieFileMaxLossyCompressionLevelForPixelFormat:",
    };
    int hookedLossyMask = 0;
    for (unsigned i = 0U; i < 4U; ++i) {
        IMP fn = (i == 3U) ? (IMP)tb376fc_zero_lossy_compression_fmt_hook : (IMP)tb376fc_zero_lossy_compression_hook;
        if (tb376fc_swizzle_cls(paramCls, kLossySels[i], fn)) hookedLossyMask |= (1 << i);
    }

    int hookedRemapMask = 0;
    Class vidConnCls = objc_getClass("FigVideoCaptureConnectionConfiguration");
    Class ptnCls = objc_getClass("BWPixelTransferNode");
    Class iqCls = objc_getClass("BWImageQueueSinkNode");
    struct { Class cls; const char *sel; IMP repl; IMP *orig; } remapTbl[9] = {
        { vidConnCls, "setOutputFormat:", (IMP)tb376fc_vid_conn_set_outfmt_hook, &g_orig_vid_conn_set_outfmt },
        { vidConnCls, "outputFormat", (IMP)tb376fc_vid_conn_get_outfmt_hook, &g_orig_vid_conn_get_outfmt },
        { ptnCls, "setOutputPixelFormat:", (IMP)tb376fc_ptn_set_outfmt_hook, &g_orig_ptn_set_outfmt },
        { ptnCls, "setPreferredOutputPixelFormats:", (IMP)tb376fc_ptn_set_pref_fmts_hook, &g_orig_ptn_set_pref_fmts },
        { ptnCls, "setMaxLossyCompressionLevel:", (IMP)tb376fc_ptn_set_max_lossy_hook, &g_orig_ptn_set_max_lossy },
        { ptnCls, "setMaxInputLossyCompressionLevel:", (IMP)tb376fc_ptn_set_max_in_lossy_hook, &g_orig_ptn_set_max_in_lossy },
        { ptnCls, "setMaxOutputLossyCompressionLevel:", (IMP)tb376fc_ptn_set_max_out_lossy_hook, &g_orig_ptn_set_max_out_lossy },
        { iqCls, "setMaxLossyCompressionLevel:", (IMP)tb376fc_iq_set_max_lossy_hook, &g_orig_iq_set_max_lossy },
        { iqCls, "configurationWithID:updatedFormat:didBecomeLiveForInput:", (IMP)tb376fc_iq_live_hook, &g_orig_iq_live },
    };
    for (unsigned i = 0U; i < 9U; ++i) {
        if (tb376fc_swizzle_inst(remapTbl[i].cls, remapTbl[i].sel, remapTbl[i].repl, remapTbl[i].orig)) {
            hookedRemapMask |= (1 << i);
        }
    }

    /* Install BuiltInWideAngleCamera client-boundary bridge (all-or-nothing):
     *   - Hook 2: FigCaptureConnectionConfiguration underlyingDeviceType 2->15 normalization
     *   - Hook 3: FigCaptureSourceBacking '420v'/'420f' preset + framerate dict union
     *   - Hook 1: FigCaptureSourceExtendedAttributes attributesDictionary DeviceType 15->2 (XPC only)
     * Hook 1 is installed ONLY when Hooks 2 & 3 succeed so client/server invariants stay 100% atomic. */
    int hookedConn = 0, hookedBacking = 0, hookedAttrs = 0;
    Class connCls = objc_getClass("FigCaptureConnectionConfiguration");
    Class backingCls = objc_getClass("FigCaptureSourceBacking");
    Class fmtCls = objc_getClass("FigCaptureSourceFormat");
    Class extAttrsCls = objc_getClass("FigCaptureSourceExtendedAttributes");

    Method mSetSrc = connCls ? class_getInstanceMethod(connCls, sel_registerName("setSourceConfiguration:")) : NULL;
    Method mSetUdt = connCls ? class_getInstanceMethod(connCls, sel_registerName("setUnderlyingDeviceType:")) : NULL;
    Method mGetUdt = connCls ? class_getInstanceMethod(connCls, sel_registerName("underlyingDeviceType")) : NULL;
    Ivar ivUdt = connCls ? class_getInstanceVariable(connCls, "_underlyingDeviceType") : NULL;
    Ivar ivSrc = connCls ? class_getInstanceVariable(connCls, "_sourceConfiguration") : NULL;

    Method mBackingInit = backingCls ? class_getInstanceMethod(
        backingCls,
        sel_registerName("initWithMediaType:attributes:cachedProperties:formats:missingFormatNames:synchronizedStreamUniqueIDs:unsynchronizedStreamUniqueIDs:")) : NULL;
    Ivar ivFmtDict = fmtCls ? class_getInstanceVariable(fmtCls, "_formatDictionary") : NULL;

    Method mAttrsDict = extAttrsCls ? class_getInstanceMethod(extAttrsCls, sel_registerName("attributesDictionary")) : NULL;

    if (mSetSrc && mSetUdt && mGetUdt && ivUdt && ivSrc && mBackingInit && ivFmtDict && mAttrsDict) {
        const ptrdiff_t udtOff = ivar_getOffset(ivUdt);
        const ptrdiff_t srcOff = ivar_getOffset(ivSrc);
        const ptrdiff_t fmtOff = ivar_getOffset(ivFmtDict);
        if (udtOff > 0 && udtOff < 256 && srcOff > 0 && srcOff < 256 && fmtOff > 0 && fmtOff < 256) {
            g_conn_udt_ivar_offset = udtOff;
            g_conn_src_ivar_offset = srcOff;
            g_fmt_dict_ivar_offset = fmtOff;

            g_orig_conn_set_src = (Tb376fcSetSrcCfgFn)method_getImplementation(mSetSrc);
            g_orig_conn_set_udt = (Tb376fcSetIntFn)method_getImplementation(mSetUdt);
            g_orig_conn_get_udt = (Tb376fcGetIntFn)method_getImplementation(mGetUdt);
            g_orig_backing_init = (Tb376fcBackingInitFn)method_getImplementation(mBackingInit);
            g_orig_ext_attrs_dict = (Tb376fcAttrsDictFn)method_getImplementation(mAttrsDict);
            __atomic_thread_fence(__ATOMIC_RELEASE);

            if (g_orig_conn_set_src && g_orig_conn_set_udt && g_orig_conn_get_udt &&
                g_orig_backing_init && g_orig_ext_attrs_dict) {
                (void)method_setImplementation(mSetSrc, (IMP)tb376fc_conn_set_src_hook);
                (void)method_setImplementation(mSetUdt, (IMP)tb376fc_conn_set_udt_hook);
                (void)method_setImplementation(mGetUdt, (IMP)tb376fc_conn_get_udt_hook);
                hookedConn = 1;

                (void)method_setImplementation(mBackingInit, (IMP)tb376fc_backing_init_hook);
                hookedBacking = 1;

                (void)method_setImplementation(mAttrsDict, (IMP)tb376fc_ext_attrs_dict_hook);
                hookedAttrs = 1;
            }
        }
    }

    /* Zero-ANE VideoEffects disable (active in BOTH verify & prod unless tb376fc-cam-vfx=1). */
    unsigned vfxGet = 0U, vfxSet = 0U;
    if (g_vfx_disabled) {
        static const char *const kVfxFmtClasses[3] = {
            "FigCaptureSourceFormat",
            "FigCaptureSourceVideoFormat",
            "FigCaptureCameraParameters",
        };
        for (unsigned i = 0U; i < 3U; ++i) {
            Class vc = objc_getClass(kVfxFmtClasses[i]);
            tb376fc_hook_vfx_class(vc, 0, &vfxGet, NULL);
            if (i == 2U && vc) {
                tb376fc_hook_vfx_class(object_getClass((id)vc), 0, &vfxGet, NULL);
            }
        }
        static const char *const kVfxCfgClasses[6] = {
            "FigCaptureSourceConfiguration",
            "FigCaptureSessionConfiguration",
            "FigCaptureVideoPreviewSinkConfiguration",
            "FigCaptureVideoDataSinkConfiguration",
            "FigCaptureVideoDataSinkPipelineConfiguration",
            "FigCapturePreviewSinkPipelineConfiguration",
        };
        for (unsigned i = 0U; i < 6U; ++i) {
            tb376fc_hook_vfx_class(objc_getClass(kVfxCfgClasses[i]), 1, &vfxGet, &vfxSet);
        }
    }

    /* Non-Apple-AVE Movie Video Codec Fallback (active in BOTH verify & prod unless
     * opt-in kill-switch `tb376fc-cam-hevc=1`):
     *   Layer 1: FigCaptureSourceAttributes.{hevcSupported,hevcPreferred,proResSupported} -> NO
     *            (+ attributesDictionary scrubbing in tb376fc_ext_attrs_dict_hook).
     *   Layer 2: FigCaptureMovieFileRecordingSettings.{setVideoSettings:,videoSettings} &
     *            BWVideoCompressorNode.initWithCompressionSettings:... -> rewrite AVE-only codecs
     *            to software H264SW ("avc1"). */
    unsigned hevcAttrHooks = 0U, hevcPipeHooks = 0U;
    if (g_hevc_disabled) {
        Class srcAttrCls = objc_getClass("FigCaptureSourceAttributes");
        static const char *const kHevcAttrSels[3] = {
            "hevcSupported",
            "hevcPreferred",
            "proResSupported",
        };
        for (unsigned i = 0U; i < 3U; ++i) {
            if (tb376fc_swizzle_inst(srcAttrCls, kHevcAttrSels[i], (IMP)tb376fc_vfx_ret_no, NULL)) {
                hevcAttrHooks += 1U;
            }
        }
        Class movieRecCls = objc_getClass("FigCaptureMovieFileRecordingSettings");
        if (tb376fc_swizzle_class_own_inst(
                movieRecCls, "setVideoSettings:",
                (IMP)tb376fc_movie_set_video_settings_hook, (IMP *)&g_orig_movie_set_vid_settings)) {
            hevcPipeHooks += 1U;
        }
        if (tb376fc_swizzle_class_own_inst(
                movieRecCls, "videoSettings",
                (IMP)tb376fc_movie_get_video_settings_hook, (IMP *)&g_orig_movie_get_vid_settings)) {
            hevcPipeHooks += 1U;
        }
        Class vcompCls = objc_getClass("BWVideoCompressorNode");
        if (tb376fc_swizzle_class_own_inst(
                vcompCls,
                "initWithCompressionSettings:overCaptureEnabled:stereoVideoCompressionEnabled:"
                "maxVideoFrameRate:delayedCompressorCleanupEnabled:maxLossyCompressionLevel:"
                "cameraInfoByPortType:",
                (IMP)tb376fc_vcomp_init_hook, (IMP *)&g_orig_vcomp_init)) {
            hevcPipeHooks += 1U;
        }
    }

    /* Stale-Frame Drop Guard on BWPixelTransferNode ONLY (never hooks base BWNode).
     * Active in BOTH verify & prod unless opt-out `tb376fc-cam-drop-stale=0`. */
    int ptxHooked = 0;
    if (g_drop_stale_enabled) {
        ptxHooked = tb376fc_swizzle_class_own_inst(
            ptnCls, "renderSampleBuffer:forInput:", (IMP)tb376fc_ptn_render_hook, (IMP *)&g_orig_ptn_render);
    }

    /* Strictly gate hooks on kern.bootargs `tb376fc-e2e-probe=1`:
     * ZERO hooks installed & 0 ns overhead on production boots (`tb376fc-e2e-probe=0`). */
    int r25Graph = 0, r25Iq = 0, r25Rq = 0;
    if (g_e2e_diag_enabled) {
        Class graphCls = objc_getClass("BWGraph");
        if (graphCls) {
            Ivar ivNodes = class_getInstanceVariable(graphCls, "_nodes");
            if (ivNodes) {
                ptrdiff_t noff = ivar_getOffset(ivNodes);
                if (noff > 0 && noff < 512) {
                    g_graph_nodes_ivar_offset = noff;
                }
            }
            r25Graph = tb376fc_swizzle_class_own_inst(
                graphCls, "start:", (IMP)tb376fc_graph_start_hook, (IMP *)&g_orig_graph_start);
        }
        r25Iq = tb376fc_swizzle_class_own_inst(
            iqCls, "renderSampleBuffer:forInput:", (IMP)tb376fc_iq_render_hook, (IMP *)&g_orig_iq_render);
        Class rqCls = objc_getClass("BWRemoteQueueSinkNode");
        r25Rq = tb376fc_swizzle_class_own_inst(
            rqCls, "renderSampleBuffer:forInput:", (IMP)tb376fc_rq_render_hook, (IMP *)&g_orig_rq_render);
    }

    snprintf(line, sizeof(line),
             "h6isp ctor hooked off=%td fmt=%d/%d/%d lossy=0x%x remap=0x%x rot=%d/%d/%d diag=%d/%d/%d vfx=%d:%u/%u ptx=%d:%d cr=%d:%d hevc=%d:%u/%u",
             off, hookedFmt, hookedPref, hookedAttr, hookedLossyMask, hookedRemapMask,
             hookedConn, hookedBacking, hookedAttrs, r25Graph, r25Iq, r25Rq,
             g_vfx_disabled, vfxGet, vfxSet, g_drop_stale_enabled, ptxHooked,
             g_corerepair_disabled, crHooked, g_hevc_disabled, hevcAttrHooks, hevcPipeHooks);
    tb376fc_h6isp_log(line);
}
