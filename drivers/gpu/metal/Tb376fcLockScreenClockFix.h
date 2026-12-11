// SPDX-License-Identifier: MIT
// Landscape-native Lock Screen (CoverSheet / PosterKit / PBUIPosterVariantViewController)
// salient-rect normalization and adaptive clock geometry fix for TB376FC on iPadOS 27.
//
// Included by NativeAdrenoMetalPlugin.mm (requires Gpu, makeGpu, streamTextFlush, <objc/runtime.h>,
// <objc/message.h>, <atomic>, <cmath>).
#pragma once

static std::atomic<unsigned> gTbLockAccelPort{0u};

struct TbLockRect { double x, y, w, h; };
struct TbLockSize { double w, h; };
static inline bool tbLockRectIsNull(TbLockRect r) {
    return std::isinf(r.x) || std::isinf(r.y) || std::isnan(r.x) || std::isnan(r.y) ||
           r.x > 1e100 || r.y > 1e100;
}
static inline bool tbLockRectIsEmpty(TbLockRect r) {
    return tbLockRectIsNull(r) || r.w <= 0.0 || r.h <= 0.0 || std::isnan(r.w) || std::isnan(r.h);
}
static inline double tbLockRectMinY(TbLockRect r) { return r.h < 0.0 ? (r.y + r.h) : r.y; }

static inline int8_t tbLockResolveOrientationFromBounds(TbLockRect ecb, int64_t ifaceOri) {
    if (ecb.w > 100.0 && ecb.h > 100.0 && !tbLockRectIsNull(ecb)) {
        return (ecb.h >= ecb.w) ? 0 : 1;
    }
    if (ifaceOri == 1 || ifaceOri == 2) return 0;
    if (ifaceOri == 3 || ifaceOri == 4) return 1;
    return -1;
}

static inline TbLockRect tbLockNormalizeSalientForScene(TbLockRect r, TbLockRect sf, int64_t iOri, int64_t dOri) {
    if (tbLockRectIsEmpty(r) || tbLockRectIsNull(sf) || sf.w <= 100.0 || sf.h <= 100.0) {
        return r;
    }
    const bool scenePortrait = (iOri == 1 || iOri == 2);
    const bool devLandscape = (dOri == 3 || dOri == 4);
    if (scenePortrait && devLandscape && sf.h > sf.w &&
        (r.y + r.h > sf.w || r.y >= sf.w)) {
        const double scale = sf.w / sf.h;
        r.y *= scale;
        r.h *= scale;
        if (r.w <= sf.w) {
            r.w *= (sf.h / sf.w);
        }
    }
    return r;
}

static inline bool tbLockDecideEditorPreferredTimeMaxY(
    int64_t editingCtx,
    bool userConfigured,
    bool inDesiredUpdate,
    int64_t adaptiveTimeMode,
    double maxY,
    TbLockSize canvasSize,
    TbLockRect viewFrame,
    double *outMaxY) {
    if (outMaxY) *outMaxY = maxY;
    if (inDesiredUpdate || userConfigured || adaptiveTimeMode >= 2) {
        return true;
    }
    if (editingCtx == 0 && adaptiveTimeMode <= 1) {
        return false;
    }
    if (editingCtx != 0 && adaptiveTimeMode <= 1 && maxY > 0.0 && maxY <= 1.0) {
        if (!tbLockRectIsNull(viewFrame) && viewFrame.h > 100.0 && canvasSize.h > viewFrame.h * 1.1) {
            double scaled = maxY * (canvasSize.h / viewFrame.h);
            if (scaled > 1.0) scaled = 1.0;
            if (outMaxY) *outMaxY = scaled;
        }
    }
    return true;
}

static Gpu *gTbLockClockGpu = nullptr;
static std::atomic<int32_t> gTbLockCsOri{-1};       // -1=unknown, 0=portrait, 1=landscape
static std::atomic<int32_t> gTbLockMaxYPx100{-1};
static std::atomic<int32_t> gTbLockMaxYLx100{-1};
static std::atomic<int32_t> gTbLockLastEcbW{0};
static std::atomic<int32_t> gTbLockLastEcbH{0};

static constexpr size_t kTbLockMaxCsProviders = 8;
static std::atomic<uintptr_t> gTbLockCsProviders[kTbLockMaxCsProviders] = {};
static thread_local int8_t gTbLockTlsPortrait = -1; // -1=none, 0=portrait, 1=landscape
static thread_local bool gTbLockInDesiredTimeUpdate = false;
static thread_local int64_t gTbLockProminentOriOverride = 0; // 0=none, 1..4=UIInterfaceOrientation

static inline int64_t tbLockMapDeviceToInterfaceOri(int64_t devOri) {
    if (devOri == 1) return 1;
    if (devOri == 2) return 2;
    if (devOri == 3) return 4;
    if (devOri == 4) return 3;
    return 0;
}

static inline TbLockSize tbLockOrientSizeForOrientation(TbLockSize sz, int64_t ori) {
    if (sz.w <= 100.0 || sz.h <= 100.0) return sz;
    const double big = (sz.w >= sz.h) ? sz.w : sz.h;
    const double sml = (sz.w >= sz.h) ? sz.h : sz.w;
    if (ori == 3 || ori == 4) return TbLockSize{big, sml};
    if (ori == 1 || ori == 2) return TbLockSize{sml, big};
    return sz;
}

static inline int64_t tbLockOriFromRect(TbLockRect r) {
    if (tbLockRectIsNull(r) || std::fabs(r.w - r.h) < 1.0) return 0;
    const double big = (r.w >= r.h) ? r.w : r.h;
    const double sml = (r.w >= r.h) ? r.h : r.w;
    // Only full-screen window/root/screen geometry (never narrow clock subviews or popovers!)
    if (big < 700.0 || sml < 400.0) return 0;
    return (r.w > r.h) ? 4 : 1;
}

static int64_t tbLockQueryMainScreenOrientation(void) {
    @try {
        Class scrCls = objc_getClass("UIScreen");
        SEL selMain = sel_registerName("mainScreen");
        if (!scrCls || ![(id)scrCls respondsToSelector:selMain]) return 0;
        id scr = ((id (*)(id, SEL))objc_msgSend)((id)scrCls, selMain);
        if (scr && [scr respondsToSelector:sel_registerName("bounds")]) {
            const TbLockRect b = ((TbLockRect (*)(id, SEL))objc_msgSend)(scr, sel_registerName("bounds"));
            return tbLockOriFromRect(b);
        }
    } @catch (...) {
    }
    return 0;
}

static int64_t tbLockQueryWindowOrientation(id win) {
    if (!win) return 0;
    @try {
        // Priority 1: Live window bounds geometry (1752x1095 -> 4, 1095x1752 -> 1; zero magic constants!)
        if ([win respondsToSelector:sel_registerName("bounds")]) {
            const int64_t bo = tbLockOriFromRect(((TbLockRect (*)(id, SEL))objc_msgSend)(win, sel_registerName("bounds")));
            if (bo >= 1 && bo <= 4) return bo;
        }
        if ([win respondsToSelector:sel_registerName("_windowInterfaceOrientation")]) {
            const int64_t o = (int64_t)((NSInteger (*)(id, SEL))objc_msgSend)(win, sel_registerName("_windowInterfaceOrientation"));
            if (o >= 1 && o <= 4) return o;
        }
        if ([win respondsToSelector:sel_registerName("windowScene")]) {
            id ws = ((id (*)(id, SEL))objc_msgSend)(win, sel_registerName("windowScene"));
            if (ws && [ws respondsToSelector:sel_registerName("coordinateSpace")]) {
                id cs = ((id (*)(id, SEL))objc_msgSend)(ws, sel_registerName("coordinateSpace"));
                if (cs && [cs respondsToSelector:sel_registerName("bounds")]) {
                    const int64_t co = tbLockOriFromRect(((TbLockRect (*)(id, SEL))objc_msgSend)(cs, sel_registerName("bounds")));
                    if (co >= 1 && co <= 4) return co;
                }
            }
            if (ws && [ws respondsToSelector:sel_registerName("interfaceOrientation")]) {
                const int64_t o = (int64_t)((NSInteger (*)(id, SEL))objc_msgSend)(ws, sel_registerName("interfaceOrientation"));
                if (o >= 1 && o <= 4) return o;
            }
        }
    } @catch (...) {
    }
    return 0;
}

static int64_t tbLockQueryConnectedSceneOrientation(void) {
    int64_t ifaceFallback = 0;
    int64_t devFallback = 0;
    @try {
        Class appCls = objc_getClass("UIApplication");
        SEL selShared = sel_registerName("sharedApplication");
        if (appCls && [(id)appCls respondsToSelector:selShared]) {
            id app = ((id (*)(id, SEL))objc_msgSend)((id)appCls, selShared);
            if (app && [app respondsToSelector:sel_registerName("connectedScenes")]) {
                id scenes = ((id (*)(id, SEL))objc_msgSend)(app, sel_registerName("connectedScenes"));
                if (scenes && [scenes respondsToSelector:sel_registerName("allObjects")]) {
                    NSArray *arr = ((NSArray *(*)(id, SEL))objc_msgSend)(scenes, sel_registerName("allObjects"));
                    for (id sc in arr) {
                        if ([sc respondsToSelector:sel_registerName("windows")]) {
                            NSArray *wins = ((NSArray *(*)(id, SEL))objc_msgSend)(sc, sel_registerName("windows"));
                            for (id w in wins) {
                                const int64_t wo = tbLockQueryWindowOrientation(w);
                                if (wo >= 1 && wo <= 4) return wo;
                            }
                        }
                        if ([sc respondsToSelector:sel_registerName("coordinateSpace")]) {
                            id cs = ((id (*)(id, SEL))objc_msgSend)(sc, sel_registerName("coordinateSpace"));
                            if (cs && [cs respondsToSelector:sel_registerName("bounds")]) {
                                const int64_t co = tbLockOriFromRect(((TbLockRect (*)(id, SEL))objc_msgSend)(cs, sel_registerName("bounds")));
                                if (co >= 1 && co <= 4) return co;
                            }
                        }
                        if (!ifaceFallback && [sc respondsToSelector:sel_registerName("interfaceOrientation")]) {
                            const int64_t o = (int64_t)((NSInteger (*)(id, SEL))objc_msgSend)(sc, sel_registerName("interfaceOrientation"));
                            if (o >= 1 && o <= 4) ifaceFallback = o;
                        }
                        if (!devFallback && [sc respondsToSelector:sel_registerName("_FBSScene")]) {
                            id fbs = ((id (*)(id, SEL))objc_msgSend)(sc, sel_registerName("_FBSScene"));
                            if (fbs && [fbs respondsToSelector:sel_registerName("settings")]) {
                                id st = ((id (*)(id, SEL))objc_msgSend)(fbs, sel_registerName("settings"));
                                if (st && [st respondsToSelector:sel_registerName("pui_deviceOrientation")]) {
                                    const int64_t d = (int64_t)((NSInteger (*)(id, SEL))objc_msgSend)(st, sel_registerName("pui_deviceOrientation"));
                                    const int64_t m = tbLockMapDeviceToInterfaceOri(d);
                                    if (m >= 1 && m <= 4) devFallback = m;
                                }
                            }
                        }
                    }
                }
            }
        }
    } @catch (...) {
    }
    if (ifaceFallback >= 1 && ifaceFallback <= 4) return ifaceFallback;
    const int64_t mso = tbLockQueryMainScreenOrientation();
    if (mso >= 1 && mso <= 4) return mso;
    return devFallback;
}

static int64_t tbLockResolveProminentOrientation(id pdvc) {
    int64_t envFallback = 0;
    @try {
        // Priority 1: Live view & window geometry on pdvc and parent PREditorRootViewController chain!
        // Boot #16 proved MercuryPosterExtension editor scene reports pui_deviceOrientation==1 even while
        // the live view/window/screen bounds are already landscape 1752x1095 (w > h -> 4, h > w -> 1).
        id cur = pdvc;
        for (int depth = 0; depth < 6 && cur; ++depth) {
            if ([cur respondsToSelector:sel_registerName("viewIfLoaded")]) {
                id v = ((id (*)(id, SEL))objc_msgSend)(cur, sel_registerName("viewIfLoaded"));
                if (v) {
                    if ([v respondsToSelector:sel_registerName("bounds")]) {
                        const int64_t vo = tbLockOriFromRect(((TbLockRect (*)(id, SEL))objc_msgSend)(v, sel_registerName("bounds")));
                        if (vo >= 1 && vo <= 4) return vo;
                    }
                    if ([v respondsToSelector:sel_registerName("window")]) {
                        const int64_t wo = tbLockQueryWindowOrientation(((id (*)(id, SEL))objc_msgSend)(v, sel_registerName("window")));
                        if (wo >= 1 && wo <= 4) return wo;
                    }
                }
            }
            if (!envFallback && [cur respondsToSelector:sel_registerName("editor")]) {
                id ed = ((id (*)(id, SEL))objc_msgSend)(cur, sel_registerName("editor"));
                if (ed && [ed respondsToSelector:sel_registerName("environment")]) {
                    id env = ((id (*)(id, SEL))objc_msgSend)(ed, sel_registerName("environment"));
                    if (env && [env respondsToSelector:sel_registerName("deviceOrientation")]) {
                        const int64_t d = (int64_t)((NSInteger (*)(id, SEL))objc_msgSend)(env, sel_registerName("deviceOrientation"));
                        const int64_t m = tbLockMapDeviceToInterfaceOri(d);
                        if (m >= 1 && m <= 4) envFallback = m;
                    }
                }
            }
            if (![cur respondsToSelector:sel_registerName("parentViewController")]) break;
            cur = ((id (*)(id, SEL))objc_msgSend)(cur, sel_registerName("parentViewController"));
        }
    } @catch (...) {
    }
    const int64_t sco = tbLockQueryConnectedSceneOrientation();
    if (sco >= 1 && sco <= 4) return sco;
    return envFallback;
}

static void tbLockRegisterCsProvider(id provider) {
    if (!provider) return;
    const uintptr_t p = (uintptr_t)(__bridge void *)provider;
    for (size_t i = 0; i < kTbLockMaxCsProviders; ++i) {
        if (gTbLockCsProviders[i].load(std::memory_order_relaxed) == p) return;
    }
    for (size_t i = 0; i < kTbLockMaxCsProviders; ++i) {
        uintptr_t expected = 0;
        if (gTbLockCsProviders[i].compare_exchange_strong(expected, p, std::memory_order_relaxed)) return;
    }
    gTbLockCsProviders[0].store(p, std::memory_order_relaxed);
}

static bool tbLockIsCsProvider(id provider) {
    if (!provider) return false;
    const uintptr_t p = (uintptr_t)(__bridge void *)provider;
    for (size_t i = 0; i < kTbLockMaxCsProviders; ++i) {
        if (gTbLockCsProviders[i].load(std::memory_order_relaxed) == p) return true;
    }
    return false;
}

static void tbLockClockEmit(const char *msg) {
    if (!gTbLockClockGpu || !msg || !msg[0]) return;
    streamTextFlush(*gTbLockClockGpu, msg);
}

static bool tbLockSwizzleOwnInstanceMethod(Class cls, SEL sel, IMP newImp, IMP *outOrig) {
    if (!cls || !sel || !newImp) return false;
    Method m = class_getInstanceMethod(cls, sel);
    if (!m) return false;
    Class superCls = class_getSuperclass(cls);
    if (superCls && class_getInstanceMethod(superCls, sel) == m) return false;
    IMP orig = method_getImplementation(m);
    if (!orig || orig == newImp) return false;
    if (outOrig) __atomic_store_n(outOrig, orig, __ATOMIC_RELEASE);
    method_setImplementation(m, newImp);
    return true;
}

static id tbLockGetCoverSheetVC() {
    Class lsmCls = objc_getClass("SBLockScreenManager");
    SEL selShared = sel_registerName("sharedInstanceIfExists");
    if (!lsmCls || ![(id)lsmCls respondsToSelector:selShared]) return nil;
    id lsm = ((id (*)(id, SEL))objc_msgSend)((id)lsmCls, selShared);
    SEL selCsvc = sel_registerName("coverSheetViewController");
    if (!lsm || ![lsm respondsToSelector:selCsvc]) return nil;
    return ((id (*)(id, SEL))objc_msgSend)(lsm, selCsvc);
}

static int8_t tbLockQueryCoverSheetOrientation(id csvcOpt, TbLockRect *outEcb, id *outCsvcWin) {
    TbLockRect ecb = {0.0, 0.0, 0.0, 0.0};
    int64_t ifaceOri = 0;
    id csvcWin = nil;
    @try {
        id csvc = csvcOpt ? csvcOpt : tbLockGetCoverSheetVC();
        if (csvc) {
            SEL selCsv = sel_registerName("coverSheetView");
            SEL selEcb = sel_registerName("effectiveContainerBounds");
            if ([csvc respondsToSelector:selCsv]) {
                id csv = ((id (*)(id, SEL))objc_msgSend)(csvc, selCsv);
                if (csv && [csv respondsToSelector:selEcb]) {
                    ecb = ((TbLockRect (*)(id, SEL))objc_msgSend)(csv, selEcb);
                }
            }
            SEL selIface = sel_registerName("interfaceOrientation");
            if ([csvc respondsToSelector:selIface]) {
                ifaceOri = (int64_t)((NSInteger (*)(id, SEL))objc_msgSend)(csvc, selIface);
            }
            SEL selVil = sel_registerName("viewIfLoaded");
            if ([csvc respondsToSelector:selVil]) {
                id v = ((id (*)(id, SEL))objc_msgSend)(csvc, selVil);
                if (v && [v respondsToSelector:sel_registerName("window")]) {
                    csvcWin = ((id (*)(id, SEL))objc_msgSend)(v, sel_registerName("window"));
                }
            }
        }
    } @catch (...) {
    }
    if (outEcb) *outEcb = ecb;
    if (outCsvcWin) *outCsvcWin = csvcWin;
    const int8_t ori = tbLockResolveOrientationFromBounds(ecb, ifaceOri);
    if (ori >= 0) {
        gTbLockCsOri.store((int32_t)ori, std::memory_order_relaxed);
    }
    if (ecb.w > 100.0 && ecb.h > 100.0 && !tbLockRectIsNull(ecb)) {
        gTbLockLastEcbW.store((int32_t)ecb.w, std::memory_order_relaxed);
        gTbLockLastEcbH.store((int32_t)ecb.h, std::memory_order_relaxed);
    }
    return (ori >= 0) ? ori : (int8_t)gTbLockCsOri.load(std::memory_order_relaxed);
}

static int8_t tbLockTimeViewPortraitOverride(id tv) {
    if (gTbLockProminentOriOverride >= 1 && gTbLockProminentOriOverride <= 4) {
        const int8_t res = (gTbLockProminentOriOverride == 1 || gTbLockProminentOriOverride == 2) ? 0 : 1;
        gTbLockCsOri.store((int32_t)res, std::memory_order_relaxed);
        return res;
    }
    if (!tv) return -1;
    id tvWin = nil;
    @try {
        if ([tv respondsToSelector:sel_registerName("window")]) {
            tvWin = ((id (*)(id, SEL))objc_msgSend)(tv, sel_registerName("window"));
        }
    } @catch (...) {
    }
    id csvcWin = nil;
    const int8_t csOri = tbLockQueryCoverSheetOrientation(nil, nullptr, &csvcWin);
    if (tvWin && csvcWin && tvWin != csvcWin) {
        return -1;
    }
    if (csOri >= 0) return csOri;
    const int64_t wo = tbLockQueryWindowOrientation(tvWin);
    if (wo >= 1 && wo <= 4) {
        const int8_t res = (wo == 1 || wo == 2) ? 0 : 1;
        gTbLockCsOri.store((int32_t)res, std::memory_order_relaxed);
        return res;
    }
    const int64_t sco = tbLockQueryConnectedSceneOrientation();
    if (sco >= 1 && sco <= 4) {
        const int8_t res = (sco == 1 || sco == 2) ? 0 : 1;
        gTbLockCsOri.store((int32_t)res, std::memory_order_relaxed);
        return res;
    }
    return -1;
}

struct TbTlsPortraitScope {
    int8_t prev;
    explicit TbTlsPortraitScope(id tv) : prev(gTbLockTlsPortrait) {
        const int8_t o = tbLockTimeViewPortraitOverride(tv);
        if (o >= 0) gTbLockTlsPortrait = o;
    }
    ~TbTlsPortraitScope() { gTbLockTlsPortrait = prev; }
};

static TbLockRect (*gTbLockOrigPbuiSalient)(id, SEL) = nullptr;
static TbLockRect tbLockPbuiPreferredSalientRect(id self, SEL _cmd) {
    TbLockRect r = gTbLockOrigPbuiSalient ? gTbLockOrigPbuiSalient(self, _cmd) : TbLockRect{INFINITY, INFINITY, 0.0, 0.0};
    if (tbLockRectIsEmpty(r)) return r;
    @try {
        SEL selScene = sel_registerName("_applicableScene");
        if ([self respondsToSelector:selScene]) {
            id scene = ((id (*)(id, SEL))objc_msgSend)(self, selScene);
            if (scene && [scene respondsToSelector:sel_registerName("settings")]) {
                id settings = ((id (*)(id, SEL))objc_msgSend)(scene, sel_registerName("settings"));
                if (settings &&
                    [settings respondsToSelector:sel_registerName("frame")] &&
                    [settings respondsToSelector:sel_registerName("interfaceOrientation")] &&
                    [settings respondsToSelector:sel_registerName("pui_deviceOrientation")]) {
                    const TbLockRect sf = ((TbLockRect (*)(id, SEL))objc_msgSend)(settings, sel_registerName("frame"));
                    const int64_t iOri = (int64_t)((NSInteger (*)(id, SEL))objc_msgSend)(settings, sel_registerName("interfaceOrientation"));
                    const int64_t dOri = (int64_t)((NSInteger (*)(id, SEL))objc_msgSend)(settings, sel_registerName("pui_deviceOrientation"));
                    r = tbLockNormalizeSalientForScene(r, sf, iOri, dOri);
                }
            }
        }
    } @catch (...) {
    }
    return r;
}

static void tbLockRefreshCoverSheetClock(id csvc) {
    if (!csvc) return;
    @try {
        (void)tbLockQueryCoverSheetOrientation(csvc, nullptr, nullptr);
        if ([csvc respondsToSelector:sel_registerName("dateView")]) {
            id dv = ((id (*)(id, SEL))objc_msgSend)(csvc, sel_registerName("dateView"));
            if (dv && [dv respondsToSelector:sel_registerName("prominentDisplayViewController")]) {
                id pdvc = ((id (*)(id, SEL))objc_msgSend)(dv, sel_registerName("prominentDisplayViewController"));
                if (pdvc && [pdvc respondsToSelector:sel_registerName("_displayView")]) {
                    id dview = ((id (*)(id, SEL))objc_msgSend)(pdvc, sel_registerName("_displayView"));
                    if (dview && [dview respondsToSelector:sel_registerName("timeView")]) {
                        id tv = ((id (*)(id, SEL))objc_msgSend)(dview, sel_registerName("timeView"));
                        if (tv) {
                            TbTlsPortraitScope scope(tv);
                            if ([tv respondsToSelector:sel_registerName("_updateAdaptiveFontProviderConfiguration")]) {
                                ((void (*)(id, SEL))objc_msgSend)(tv, sel_registerName("_updateAdaptiveFontProviderConfiguration"));
                            }
                            if ([tv respondsToSelector:sel_registerName("_updateCurrentFont")]) {
                                ((void (*)(id, SEL))objc_msgSend)(tv, sel_registerName("_updateCurrentFont"));
                            }
                            if ([tv respondsToSelector:sel_registerName("setNeedsLayout")]) {
                                ((void (*)(id, SEL))objc_msgSend)(tv, sel_registerName("setNeedsLayout"));
                            }
                            if ([tv respondsToSelector:sel_registerName("layoutIfNeeded")]) {
                                ((void (*)(id, SEL))objc_msgSend)(tv, sel_registerName("layoutIfNeeded"));
                            }
                        }
                    }
                }
            }
            if (dv && [dv respondsToSelector:sel_registerName("_updateAdaptiveTime")]) {
                ((void (*)(id, SEL))objc_msgSend)(dv, sel_registerName("_updateAdaptiveTime"));
            }
        }
        if ([csvc respondsToSelector:sel_registerName("viewIfLoaded")] &&
            [csvc respondsToSelector:sel_registerName("_updateDateTimeView")]) {
            if (((id (*)(id, SEL))objc_msgSend)(csvc, sel_registerName("viewIfLoaded")) != nil) {
                ((void (*)(id, SEL))objc_msgSend)(csvc, sel_registerName("_updateDateTimeView"));
            }
        }
    } @catch (...) {
    }
}

static void (*gTbLockOrigUpdateFont)(id, SEL, id, id, double, double, id, id, id, BOOL) = nullptr;
static void tbLockUpdateFont(id self, SEL _cmd, id font, id compactFont, double maxYP, double maxYL,
                          id vibrancy, id numSys, id style, BOOL permCompact) {
    if (gTbLockOrigUpdateFont) {
        gTbLockOrigUpdateFont(self, _cmd, font, compactFont, maxYP, maxYL, vibrancy, numSys, style, permCompact);
    }
    gTbLockMaxYPx100.store((int32_t)(maxYP * 100.0), std::memory_order_relaxed);
    gTbLockMaxYLx100.store((int32_t)(maxYL * 100.0), std::memory_order_relaxed);
    static thread_local bool inRelayout = false;
    if (!inRelayout) {
        inRelayout = true;
        tbLockRefreshCoverSheetClock(self);
        inRelayout = false;
    }
}

static void (*gTbLockOrigTvLayoutSubviews)(id, SEL) = nullptr;
static void tbLockTvLayoutSubviews(id self, SEL _cmd) {
    TbTlsPortraitScope scope(self);
    if (gTbLockOrigTvLayoutSubviews) gTbLockOrigTvLayoutSubviews(self, _cmd);
}

static void (*gTbLockOrigTvUpdateAFPC)(id, SEL) = nullptr;
static void tbLockTvUpdateAFPC(id self, SEL _cmd) {
    TbTlsPortraitScope scope(self);
    if (gTbLockOrigTvUpdateAFPC) gTbLockOrigTvUpdateAFPC(self, _cmd);
}

static void (*gTbLockOrigTvDidMoveToWindow)(id, SEL) = nullptr;
static void tbLockTvDidMoveToWindow(id self, SEL _cmd) {
    TbTlsPortraitScope scope(self);
    if (gTbLockOrigTvDidMoveToWindow) gTbLockOrigTvDidMoveToWindow(self, _cmd);
}

static void (*gTbLockOrigTvSetBaseFont)(id, SEL, id) = nullptr;
static void tbLockTvSetBaseFont(id self, SEL _cmd, id font) {
    TbTlsPortraitScope scope(self);
    if (gTbLockOrigTvSetBaseFont) gTbLockOrigTvSetBaseFont(self, _cmd, font);
}

static void (*gTbLockOrigTvSetAdaptiveHeight)(id, SEL, double) = nullptr;
static void tbLockTvSetAdaptiveHeight(id self, SEL _cmd, double h) {
    TbTlsPortraitScope scope(self);
    if (gTbLockOrigTvSetAdaptiveHeight) gTbLockOrigTvSetAdaptiveHeight(self, _cmd, h);
}

static BOOL (*gTbLockOrigTvIsPortrait)(id, SEL) = nullptr;
static BOOL tbLockTvIsPortrait(id self, SEL _cmd) {
    const int8_t o = tbLockTimeViewPortraitOverride(self);
    if (o >= 0) return (o == 0) ? YES : NO;
    return gTbLockOrigTvIsPortrait ? gTbLockOrigTvIsPortrait(self, _cmd) : NO;
}

static id (*gTbLockOrigLayoutContext)(id, SEL, BOOL, NSInteger, id, id, id) = nullptr;
static id tbLockLayoutContextWithPortrait(id self, SEL _cmd, BOOL portrait, NSInteger devCat,
                                       id maxWP, id maxWL, id text) {
    if (gTbLockTlsPortrait >= 0) {
        portrait = (gTbLockTlsPortrait == 0) ? YES : NO;
    }
    return gTbLockOrigLayoutContext ? gTbLockOrigLayoutContext(self, _cmd, portrait, devCat, maxWP, maxWL, text) : nil;
}

static BOOL (*gTbLockOrigProviderUpdateCtx)(id, SEL, id) = nullptr;
static BOOL tbLockProviderUpdateLayoutContext(id self, SEL _cmd, id ctx) {
    if (gTbLockTlsPortrait >= 0) {
        tbLockRegisterCsProvider(self);
    }
    return gTbLockOrigProviderUpdateCtx ? gTbLockOrigProviderUpdateCtx(self, _cmd, ctx) : NO;
}

static id (*gTbLockOrigFontFromFont)(id, SEL, id, double, double, id, double *) = nullptr;
static id tbLockFontFromFont(id self, SEL _cmd, id font, double height, double portraitFraction,
                          id string, double *baselineAdj) {
    int8_t o = gTbLockTlsPortrait;
    if (o < 0 && tbLockIsCsProvider(self)) {
        o = (int8_t)gTbLockCsOri.load(std::memory_order_relaxed);
    }
    if (o < 0 && objc_getClass("CSCoverSheetViewController") == nil) {
        const int32_t cached = gTbLockCsOri.load(std::memory_order_relaxed);
        if (cached >= 0) {
            o = (int8_t)cached;
        } else {
            const int64_t sco = tbLockQueryConnectedSceneOrientation();
            if (sco >= 1 && sco <= 4) o = (sco == 1 || sco == 2) ? 0 : 1;
        }
    }
    if (o >= 0) {
        portraitFraction = (o == 0) ? 1.0 : 0.0;
    }
    return gTbLockOrigFontFromFont
        ? gTbLockOrigFontFromFont(self, _cmd, font, height, portraitFraction, string, baselineAdj)
        : font;
}

// PosterKit extension hooks (MercuryPosterExtension, etc. — NEVER SpringBoard or PosterBoard)
static void (*gTbLockOrigRootDesiredMaxH)(id, SEL, double, NSInteger) = nullptr;
static void tbLockRootUpdateForDesiredTimeMaxHeight(id self, SEL _cmd, double height, NSInteger ori) {
    const bool prev = gTbLockInDesiredTimeUpdate;
    gTbLockInDesiredTimeUpdate = true;
    if (gTbLockOrigRootDesiredMaxH) gTbLockOrigRootDesiredMaxH(self, _cmd, height, ori);
    gTbLockInDesiredTimeUpdate = prev;
}

static void (*gTbLockOrigEditorUpdateMaxY)(id, SEL, double, NSInteger) = nullptr;
static void tbLockEditorUpdateForPreferredTimeMaxY(id self, SEL _cmd, double maxY, NSInteger ori) {
    int64_t ctx = 0;
    BOOL userCfg = NO;
    int64_t mode = 0;
    TbLockSize canvas = {0.0, 0.0};
    TbLockRect vf = {0.0, 0.0, 0.0, 0.0};
    @try {
        if ([self respondsToSelector:sel_registerName("editingContext")]) {
            ctx = (int64_t)((NSInteger (*)(id, SEL))objc_msgSend)(self, sel_registerName("editingContext"));
        }
        if ([self respondsToSelector:sel_registerName("isAdaptiveTimeHeightUserConfigured")]) {
            userCfg = ((BOOL (*)(id, SEL))objc_msgSend)(self, sel_registerName("isAdaptiveTimeHeightUserConfigured"));
        }
        if ([self respondsToSelector:sel_registerName("preferences")]) {
            id prefs = ((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("preferences"));
            if (prefs && [prefs respondsToSelector:sel_registerName("adaptiveTimeMode")]) {
                mode = (int64_t)((NSInteger (*)(id, SEL))objc_msgSend)(prefs, sel_registerName("adaptiveTimeMode"));
            }
        }
        if ([self respondsToSelector:sel_registerName("environment")]) {
            id env = ((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("environment"));
            if (env && [env respondsToSelector:sel_registerName("canvasSize")]) {
                canvas = ((TbLockSize (*)(id, SEL))objc_msgSend)(env, sel_registerName("canvasSize"));
            }
        }
        if ([self respondsToSelector:sel_registerName("rootViewController")]) {
            id rvc = ((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("rootViewController"));
            if (rvc && [rvc respondsToSelector:sel_registerName("viewIfLoaded")]) {
                id v = ((id (*)(id, SEL))objc_msgSend)(rvc, sel_registerName("viewIfLoaded"));
                if (v && [v respondsToSelector:sel_registerName("frame")]) {
                    vf = ((TbLockRect (*)(id, SEL))objc_msgSend)(v, sel_registerName("frame"));
                }
            }
        }
    } @catch (...) {
    }
    double outY = maxY;
    const bool allow = tbLockDecideEditorPreferredTimeMaxY(
        ctx, userCfg != NO, gTbLockInDesiredTimeUpdate, mode, maxY, canvas, vf, &outY);
    static std::atomic<uint32_t> edLog{0};
    if (edLog.fetch_add(1u, std::memory_order_relaxed) < 6u) {
        char b[86];
        snprintf(b, sizeof b, "clked a=%d c=%lld u=%d d=%d m=%lld y=%.3f->%.3f o=%ld",
                 allow ? 1 : 0, (long long)ctx, userCfg ? 1 : 0, gTbLockInDesiredTimeUpdate ? 1 : 0,
                 (long long)mode, maxY, outY, (long)ori);
        tbLockClockEmit(b);
    }
    if (!allow) return;
    if (gTbLockOrigEditorUpdateMaxY) gTbLockOrigEditorUpdateMaxY(self, _cmd, outY, ori);
}

static void (*gTbLockOrigPrUpdateSalient)(id, SEL, TbLockRect, id) = nullptr;
static NSInteger (*gTbLockOrigPdvcIfaceOri)(id, SEL) = nullptr;
static NSInteger (*gTbLockOrigPdvcFakedOri)(id, SEL) = nullptr;
static TbLockSize (*gTbLockOrigPdvcScreenSize)(id, SEL) = nullptr;

static NSInteger tbLockPdvcInterfaceOrientation(id self, SEL _cmd) {
    if (gTbLockProminentOriOverride >= 1 && gTbLockProminentOriOverride <= 4) {
        return (NSInteger)gTbLockProminentOriOverride;
    }
    return gTbLockOrigPdvcIfaceOri ? gTbLockOrigPdvcIfaceOri(self, _cmd) : 0;
}

static NSInteger tbLockPdvcFakedOrientation(id self, SEL _cmd) {
    if (gTbLockProminentOriOverride >= 1 && gTbLockProminentOriOverride <= 4) {
        return (NSInteger)gTbLockProminentOriOverride;
    }
    const int64_t r = tbLockResolveProminentOrientation(self);
    if (r >= 1 && r <= 4) return (NSInteger)r;
    return gTbLockOrigPdvcFakedOri ? gTbLockOrigPdvcFakedOri(self, _cmd) : 1;
}

static TbLockSize tbLockPdvcScreenViewSize(id self, SEL _cmd) {
    const TbLockSize sz = gTbLockOrigPdvcScreenSize ? gTbLockOrigPdvcScreenSize(self, _cmd) : TbLockSize{0.0, 0.0};
    const int64_t ori = (gTbLockProminentOriOverride >= 1 && gTbLockProminentOriOverride <= 4)
                            ? gTbLockProminentOriOverride
                            : tbLockResolveProminentOrientation(self);
    return tbLockOrientSizeForOrientation(sz, ori);
}

static void tbLockPrUpdateSalientContentRect(id self, SEL _cmd, TbLockRect salientRect, id titleStyleCfg) {
    // 24A446 PosterKit bug (0x1a93bc790..0x1a93bc7f8): during viewDidLoad before viewDidAppear:,
    // [self interfaceOrientation] == 0 (or == 1 under iPadOS 27 PUIDynamicRotationIsActive),
    // querying preferredTimeMaxYForOrientation:0/1 -> 0.00 -> tiny 171pt clock flash!
    NSInteger curOri = 0;
    @try {
        if (gTbLockOrigPdvcIfaceOri) {
            curOri = gTbLockOrigPdvcIfaceOri(self, sel_registerName("interfaceOrientation"));
        } else if ([self respondsToSelector:sel_registerName("interfaceOrientation")]) {
            curOri = ((NSInteger (*)(id, SEL))objc_msgSend)(self, sel_registerName("interfaceOrientation"));
        }
    } @catch (...) {
    }
    const int64_t prevOri = gTbLockProminentOriOverride;
    const int64_t resolved = tbLockResolveProminentOrientation(self);
    const bool curIsPort = (curOri == 1 || curOri == 2);
    const bool resIsPort = (resolved == 1 || resolved == 2);
    if (resolved >= 1 && resolved <= 4 && (curOri == 0 || curIsPort != resIsPort)) {
        gTbLockProminentOriOverride = resolved;
        // Refresh timeView's CSAdaptiveFontProvider layout context BEFORE pr_updateAdaptiveTimeForMaxY:
        // so maximumAdaptiveTextHeight clamps to landscape 481pt (not stale portrait 600+pt)!
        @try {
            if ([self respondsToSelector:sel_registerName("_displayView")]) {
                id dv = ((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("_displayView"));
                id tv = (dv && [dv respondsToSelector:sel_registerName("timeView")])
                            ? ((id (*)(id, SEL))objc_msgSend)(dv, sel_registerName("timeView"))
                            : nil;
                if (tv) {
                    TbTlsPortraitScope tvScope(tv);
                    if ([tv respondsToSelector:sel_registerName("_updateAdaptiveFontProviderConfiguration")])
                        ((void (*)(id, SEL))objc_msgSend)(tv, sel_registerName("_updateAdaptiveFontProviderConfiguration"));
                }
            }
        } @catch (...) {
        }
        static std::atomic<uint32_t> prLog{0};
        if (prLog.fetch_add(1u, std::memory_order_relaxed) < 8u) {
            char msg[86];
            snprintf(msg, sizeof msg, "prSal ori=%ld->%lld null=%d %.20s",
                     (long)curOri, (long long)resolved, tbLockRectIsNull(salientRect) ? 1 : 0, getprogname() ?: "?");
            tbLockClockEmit(msg);
        }
    }
    if (gTbLockOrigPrUpdateSalient) gTbLockOrigPrUpdateSalient(self, _cmd, salientRect, titleStyleCfg);
    gTbLockProminentOriOverride = prevOri;
}

static void tbLockWalkAndRefreshEditors(id vc, Class rvcCls, int depth, unsigned *foundCount, char *detailBuf, size_t detailCap) {
    if (!vc || !rvcCls || depth > 8 || !foundCount || *foundCount >= 8u) return;
    @try {
        if ([vc isKindOfClass:rvcCls]) {
            ++(*foundCount);
            if ([vc respondsToSelector:sel_registerName("lookPropertiesDidChange")]) {
                ((void (*)(id, SEL))objc_msgSend)(vc, sel_registerName("lookPropertiesDidChange"));
            }
            // Also refresh CSProminentTimeView's adaptive font provider & portrait fraction in case
            // it initialized before window attach (stale portrait=YES -> maxHeight=600+ tall/skinny digits!).
            if ([vc respondsToSelector:sel_registerName("currentLook")] &&
                [vc respondsToSelector:sel_registerName("timeViewControllerForLook:")]) {
                id lk = ((id (*)(id, SEL))objc_msgSend)(vc, sel_registerName("currentLook"));
                id pdvc = lk ? ((id (*)(id, SEL, id))objc_msgSend)(vc, sel_registerName("timeViewControllerForLook:"), lk) : nil;
                if (pdvc && [pdvc respondsToSelector:sel_registerName("_displayView")]) {
                    id dview = ((id (*)(id, SEL))objc_msgSend)(pdvc, sel_registerName("_displayView"));
                    id tv = (dview && [dview respondsToSelector:sel_registerName("timeView")])
                                ? ((id (*)(id, SEL))objc_msgSend)(dview, sel_registerName("timeView"))
                                : nil;
                    if (tv) {
                        TbTlsPortraitScope scope(tv);
                        if ([tv respondsToSelector:sel_registerName("_updateAdaptiveFontProviderConfiguration")])
                            ((void (*)(id, SEL))objc_msgSend)(tv, sel_registerName("_updateAdaptiveFontProviderConfiguration"));
                        if ([tv respondsToSelector:sel_registerName("_updateCurrentFont")])
                            ((void (*)(id, SEL))objc_msgSend)(tv, sel_registerName("_updateCurrentFont"));
                        if ([tv respondsToSelector:sel_registerName("setNeedsLayout")])
                            ((void (*)(id, SEL))objc_msgSend)(tv, sel_registerName("setNeedsLayout"));
                        if ([tv respondsToSelector:sel_registerName("layoutIfNeeded")])
                            ((void (*)(id, SEL))objc_msgSend)(tv, sel_registerName("layoutIfNeeded"));
                        if (detailBuf && detailCap > 0 && !detailBuf[0]) {
                            double minA = -1, maxA = -1, curH = -1, lw = 0, lh = 0;
                            if ([pdvc respondsToSelector:sel_registerName("minimumAdaptiveTimeTextHeight")])
                                minA = ((double (*)(id, SEL))objc_msgSend)(pdvc, sel_registerName("minimumAdaptiveTimeTextHeight"));
                            if ([pdvc respondsToSelector:sel_registerName("maximumAdaptiveTimeTextHeight")])
                                maxA = ((double (*)(id, SEL))objc_msgSend)(pdvc, sel_registerName("maximumAdaptiveTimeTextHeight"));
                            if ([pdvc respondsToSelector:sel_registerName("adaptiveTimeTextHeight")])
                                curH = ((double (*)(id, SEL))objc_msgSend)(pdvc, sel_registerName("adaptiveTimeTextHeight"));
                            if ([tv respondsToSelector:sel_registerName("textLabel")]) {
                                id tl = ((id (*)(id, SEL))objc_msgSend)(tv, sel_registerName("textLabel"));
                                if (tl && [tl respondsToSelector:sel_registerName("frame")]) {
                                    TbLockRect lf = ((TbLockRect (*)(id, SEL))objc_msgSend)(tl, sel_registerName("frame"));
                                    lw = lf.w; lh = lf.h;
                                }
                            }
                            snprintf(detailBuf, detailCap, " m=%.0f..%.0f h=%.0f l=%.0fx%.0f", minA, maxA, curH, lw, lh);
                        }
                    }
                }
            }
            if ([vc respondsToSelector:sel_registerName("viewIfLoaded")]) {
                id v = ((id (*)(id, SEL))objc_msgSend)(vc, sel_registerName("viewIfLoaded"));
                if (v) {
                    if ([v respondsToSelector:sel_registerName("setNeedsLayout")])
                        ((void (*)(id, SEL))objc_msgSend)(v, sel_registerName("setNeedsLayout"));
                    if ([v respondsToSelector:sel_registerName("layoutIfNeeded")])
                        ((void (*)(id, SEL))objc_msgSend)(v, sel_registerName("layoutIfNeeded"));
                }
            }
        }
        if ([vc respondsToSelector:sel_registerName("presentedViewController")]) {
            id pvc = ((id (*)(id, SEL))objc_msgSend)(vc, sel_registerName("presentedViewController"));
            if (pvc && pvc != vc) tbLockWalkAndRefreshEditors(pvc, rvcCls, depth + 1, foundCount, detailBuf, detailCap);
        }
        if ([vc respondsToSelector:sel_registerName("childViewControllers")]) {
            NSArray *kids = ((NSArray *(*)(id, SEL))objc_msgSend)(vc, sel_registerName("childViewControllers"));
            for (id kid in kids) {
                if (kid && kid != vc) tbLockWalkAndRefreshEditors(kid, rvcCls, depth + 1, foundCount, detailBuf, detailCap);
            }
        }
    } @catch (...) {
    }
}

static void tbLockRefreshExistingPosterEditors(const char *tag) {
    Class rvcCls = objc_getClass("PREditorRootViewController");
    if (!rvcCls) return;
    unsigned found = 0;
    char det[48] = {};
    @try {
        Class appCls = objc_getClass("UIApplication");
        SEL selShared = sel_registerName("sharedApplication");
        if (!appCls || ![(id)appCls respondsToSelector:selShared]) return;
        id app = ((id (*)(id, SEL))objc_msgSend)((id)appCls, selShared);
        if (!app || ![app respondsToSelector:sel_registerName("connectedScenes")]) return;
        id scenes = ((id (*)(id, SEL))objc_msgSend)(app, sel_registerName("connectedScenes"));
        if (!scenes || ![scenes respondsToSelector:sel_registerName("allObjects")]) return;
        NSArray *sArr = ((NSArray *(*)(id, SEL))objc_msgSend)(scenes, sel_registerName("allObjects"));
        for (id sc in sArr) {
            if (![sc respondsToSelector:sel_registerName("windows")]) continue;
            NSArray *wins = ((NSArray *(*)(id, SEL))objc_msgSend)(sc, sel_registerName("windows"));
            for (id w in wins) {
                if (![w respondsToSelector:sel_registerName("rootViewController")]) continue;
                id rvc = ((id (*)(id, SEL))objc_msgSend)(w, sel_registerName("rootViewController"));
                if (rvc) tbLockWalkAndRefreshEditors(rvc, rvcCls, 0, &found, det, sizeof det);
            }
        }
    } @catch (...) {
    }
    static std::atomic<uint32_t> syncLog{0};
    if (syncLog.fetch_add(1u, std::memory_order_relaxed) < 8u) {
        char msg[86];
        snprintf(msg, sizeof msg, "edSync %.4s n=%u o=%lld%s",
                 tag ? tag : "?", found, (long long)tbLockQueryConnectedSceneOrientation(), det);
        tbLockClockEmit(msg);
    }
}

static void tbLockInstallTimeViewFontHooks(void) {
    static std::atomic<bool> tvInstalled{false};
    if (tvInstalled.exchange(true)) return;
    if (Class tvCls = objc_getClass("CSProminentTimeView")) {
        tbLockSwizzleOwnInstanceMethod(tvCls, sel_registerName("layoutSubviews"),
                                    (IMP)tbLockTvLayoutSubviews, (IMP *)&gTbLockOrigTvLayoutSubviews);
        tbLockSwizzleOwnInstanceMethod(tvCls, sel_registerName("_updateAdaptiveFontProviderConfiguration"),
                                    (IMP)tbLockTvUpdateAFPC, (IMP *)&gTbLockOrigTvUpdateAFPC);
        tbLockSwizzleOwnInstanceMethod(tvCls, sel_registerName("didMoveToWindow"),
                                    (IMP)tbLockTvDidMoveToWindow, (IMP *)&gTbLockOrigTvDidMoveToWindow);
        tbLockSwizzleOwnInstanceMethod(tvCls, sel_registerName("setBaseFont:"),
                                    (IMP)tbLockTvSetBaseFont, (IMP *)&gTbLockOrigTvSetBaseFont);
        tbLockSwizzleOwnInstanceMethod(tvCls, sel_registerName("setAdaptiveTextHeight:"),
                                    (IMP)tbLockTvSetAdaptiveHeight, (IMP *)&gTbLockOrigTvSetAdaptiveHeight);
        tbLockSwizzleOwnInstanceMethod(tvCls, sel_registerName("_isPortrait"),
                                    (IMP)tbLockTvIsPortrait, (IMP *)&gTbLockOrigTvIsPortrait);
    }
    if (Class ctxCls = objc_getClass("CSAdaptiveFontLayoutContext")) {
        SEL selCtx = sel_registerName("layoutContextWithPortrait:deviceCategory:maximumWidthPortrait:maximumWidthLandscape:text:");
        if (Method m = class_getClassMethod(ctxCls, selCtx)) {
            gTbLockOrigLayoutContext = (id (*)(id, SEL, BOOL, NSInteger, id, id, id))method_getImplementation(m);
            method_setImplementation(m, (IMP)tbLockLayoutContextWithPortrait);
        }
    }
    if (Class provCls = objc_getClass("CSAdaptiveFontProvider")) {
        tbLockSwizzleOwnInstanceMethod(provCls, sel_registerName("updateLayoutContext:"),
                                    (IMP)tbLockProviderUpdateLayoutContext, (IMP *)&gTbLockOrigProviderUpdateCtx);
        tbLockSwizzleOwnInstanceMethod(provCls,
                                    sel_registerName("fontFromFont:forHeight:portraitFraction:string:baselineAdjustment:"),
                                    (IMP)tbLockFontFromFont, (IMP *)&gTbLockOrigFontFromFont);
    }
}

static void tbLockInstallPosterKitEditorFix(void) {
    static std::atomic<bool> installed{false};
    // Strictly PosterKit editor extensions (e.g. MercuryPosterExtension) — NEVER SpringBoard or PosterBoard!
    // Boot #6 & #16 proved PosterBoard (Collections) renders 1:1 (0.399 == 0.402 Lock Screen) with ZERO hooks.
    const char *pn = getprogname();
    if (!pn || !strcmp(pn, "PosterBoard") || !strcmp(pn, "SpringBoard")) return;
    if (objc_getClass("CSCoverSheetViewController") != nil) return;
    Class pdvcCls = objc_getClass("CSProminentDisplayViewController");
    Class edCls = objc_getClass("PREditor");
    if (!pdvcCls && !edCls) return;
    if (installed.exchange(true)) return;
    if (edCls) {
        tbLockSwizzleOwnInstanceMethod(edCls, sel_registerName("_updateForPreferredTimeMaxY:orientation:"),
                                    (IMP)tbLockEditorUpdateForPreferredTimeMaxY, (IMP *)&gTbLockOrigEditorUpdateMaxY);
        if (Class rvcCls = objc_getClass("PREditorRootViewController")) {
            tbLockSwizzleOwnInstanceMethod(rvcCls, sel_registerName("_updateForDesiredTimeMaxHeight:orientation:"),
                                        (IMP)tbLockRootUpdateForDesiredTimeMaxHeight, (IMP *)&gTbLockOrigRootDesiredMaxH);
        }
    }
    if (pdvcCls) {
        tbLockSwizzleOwnInstanceMethod(pdvcCls,
                                    sel_registerName("pr_updateSalientContentRectangle:titleStyleConfiguration:"),
                                    (IMP)tbLockPrUpdateSalientContentRect, (IMP *)&gTbLockOrigPrUpdateSalient);
        tbLockSwizzleOwnInstanceMethod(pdvcCls, sel_registerName("_fakedOrientationForScreenState"),
                                    (IMP)tbLockPdvcFakedOrientation, (IMP *)&gTbLockOrigPdvcFakedOri);
        tbLockSwizzleOwnInstanceMethod(pdvcCls, sel_registerName("_screenViewSize"),
                                    (IMP)tbLockPdvcScreenViewSize, (IMP *)&gTbLockOrigPdvcScreenSize);
        SEL selIface = sel_registerName("interfaceOrientation");
        if (Method m = class_getInstanceMethod(pdvcCls, selIface)) {
            gTbLockOrigPdvcIfaceOri = (NSInteger (*)(id, SEL))method_getImplementation(m);
            if (!class_addMethod(pdvcCls, selIface, (IMP)tbLockPdvcInterfaceOrientation, method_getTypeEncoding(m))) {
                tbLockSwizzleOwnInstanceMethod(pdvcCls, selIface, (IMP)tbLockPdvcInterfaceOrientation,
                                            (IMP *)&gTbLockOrigPdvcIfaceOri);
            }
        }
    }
    tbLockInstallTimeViewFontHooks();
}

__attribute__((constructor)) static void tbLockPosterKitEditorFixEarlyCtor(void) {
    tbLockInstallPosterKitEditorFix();
}

static void tbLockEmitSettledClockTelemetry(const char *tag, id csvc, bool full) {
    if (!csvc) return;
    @try {
        double minA = -1.0, maxA = -1.0, maxH = -1.0, pfs = 0.0, lw = 0.0, lh = 0.0;
        double wbW = 0.0, wbH = 0.0;
        double oy = -1.0, pr = -1.0;
        BOOL hs = NO;
        TbLockRect sal = {INFINITY, INFINITY, 0.0, 0.0};
        const char *pfn = "?";
        int isP = (int)gTbLockCsOri.load(std::memory_order_relaxed);
        isP = (isP == 0) ? 1 : ((isP == 1) ? 0 : -1);
        if (full) {
            if ([csvc respondsToSelector:sel_registerName("_adaptiveTimeMaxYFromConfigurationAndPosterPreferences")]) {
                oy = ((double (*)(id, SEL))objc_msgSend)(csvc, sel_registerName("_adaptiveTimeMaxYFromConfigurationAndPosterPreferences"));
            }
            if ([csvc respondsToSelector:sel_registerName("adaptiveTimeHonorsPreferredSalientContentRectangle")]) {
                hs = ((BOOL (*)(id, SEL))objc_msgSend)(csvc, sel_registerName("adaptiveTimeHonorsPreferredSalientContentRectangle"));
            }
            if ([csvc respondsToSelector:sel_registerName("_effectivePreferredSalientContentRectangle")]) {
                sal = ((TbLockRect (*)(id, SEL))objc_msgSend)(csvc, sel_registerName("_effectivePreferredSalientContentRectangle"));
            }
            if ([csvc respondsToSelector:sel_registerName("_posterPersistedTimeMaxY")]) {
                pr = ((double (*)(id, SEL))objc_msgSend)(csvc, sel_registerName("_posterPersistedTimeMaxY"));
            }
        }
        if ([csvc respondsToSelector:sel_registerName("dateView")]) {
            id dv = ((id (*)(id, SEL))objc_msgSend)(csvc, sel_registerName("dateView"));
            if (dv) {
                if ([dv respondsToSelector:sel_registerName("maximumAdaptiveTimeTextHeight")]) {
                    maxH = ((double (*)(id, SEL))objc_msgSend)(dv, sel_registerName("maximumAdaptiveTimeTextHeight"));
                }
                if ([dv respondsToSelector:sel_registerName("prominentDisplayViewController")]) {
                    id pdvc = ((id (*)(id, SEL))objc_msgSend)(dv, sel_registerName("prominentDisplayViewController"));
                    if (pdvc) {
                        if ([pdvc respondsToSelector:sel_registerName("minimumAdaptiveTimeTextHeight")]) {
                            minA = ((double (*)(id, SEL))objc_msgSend)(pdvc, sel_registerName("minimumAdaptiveTimeTextHeight"));
                        }
                        if ([pdvc respondsToSelector:sel_registerName("maximumAdaptiveTimeTextHeight")]) {
                            maxA = ((double (*)(id, SEL))objc_msgSend)(pdvc, sel_registerName("maximumAdaptiveTimeTextHeight"));
                        }
                        if ([pdvc respondsToSelector:sel_registerName("_displayView")]) {
                            id dview = ((id (*)(id, SEL))objc_msgSend)(pdvc, sel_registerName("_displayView"));
                            if (dview && [dview respondsToSelector:sel_registerName("timeView")]) {
                                id tv = ((id (*)(id, SEL))objc_msgSend)(dview, sel_registerName("timeView"));
                                if (tv) {
                                    if ([tv respondsToSelector:sel_registerName("window")]) {
                                        id win = ((id (*)(id, SEL))objc_msgSend)(tv, sel_registerName("window"));
                                        if (win && [win respondsToSelector:sel_registerName("bounds")]) {
                                            TbLockRect wb = ((TbLockRect (*)(id, SEL))objc_msgSend)(win, sel_registerName("bounds"));
                                            wbW = wb.w; wbH = wb.h;
                                        }
                                    }
                                    if ([tv respondsToSelector:sel_registerName("primaryFont")]) {
                                        id pf = ((id (*)(id, SEL))objc_msgSend)(tv, sel_registerName("primaryFont"));
                                        if (pf) {
                                            if ([pf respondsToSelector:sel_registerName("fontName")]) {
                                                id ns = ((id (*)(id, SEL))objc_msgSend)(pf, sel_registerName("fontName"));
                                                if (ns && [ns respondsToSelector:sel_registerName("UTF8String")]) {
                                                    const char *u = ((const char *(*)(id, SEL))objc_msgSend)(ns, sel_registerName("UTF8String"));
                                                    if (u) pfn = u;
                                                }
                                            }
                                            if ([pf respondsToSelector:sel_registerName("pointSize")]) {
                                                pfs = ((double (*)(id, SEL))objc_msgSend)(pf, sel_registerName("pointSize"));
                                            }
                                        }
                                    }
                                    if ([tv respondsToSelector:sel_registerName("textLabel")]) {
                                        id tl = ((id (*)(id, SEL))objc_msgSend)(tv, sel_registerName("textLabel"));
                                        if (tl && [tl respondsToSelector:sel_registerName("frame")]) {
                                            TbLockRect lf = ((TbLockRect (*)(id, SEL))objc_msgSend)(tl, sel_registerName("frame"));
                                            lw = lf.w; lh = lf.h;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        if (full) {
            char ba[86];
            snprintf(ba, sizeof ba, "%sa oy=%d hs=%d sy=%d pr=%d p=%.2f/%.2f h=%.0f",
                     tag,
                     std::isinf(oy) ? 9999 : (int)oy,
                     hs ? 1 : 0,
                     tbLockRectIsNull(sal) ? -1 : (int)tbLockRectMinY(sal),
                     (int)pr,
                     gTbLockMaxYPx100.load(std::memory_order_relaxed) / 100.0,
                     gTbLockMaxYLx100.load(std::memory_order_relaxed) / 100.0,
                     std::isinf(maxH) ? 9999.0 : maxH);
            tbLockClockEmit(ba);
            char bb[86];
            snprintf(bb, sizeof bb, "%sb e=%dx%d w=%.0fx%.0f P=%d m=%.0f..%.0f %.14s@%.0f l=%.0fx%.0f",
                     tag,
                     gTbLockLastEcbW.load(std::memory_order_relaxed),
                     gTbLockLastEcbH.load(std::memory_order_relaxed),
                     wbW, wbH, isP, minA, maxA, pfn, pfs, lw, lh);
            tbLockClockEmit(bb);
        } else {
            char b[86];
            snprintf(b, sizeof b, "%s P=%d m=%.0f..%.0f %.20s@%.0f l=%.0fx%.0f",
                     tag, isP, minA, maxA, pfn, pfs, lw, lh);
            tbLockClockEmit(b);
        }
    } @catch (...) {
    }
}

static void tbLockInstallLockScreenClockFix(unsigned port) {
    if (port) gTbLockAccelPort.store(port, std::memory_order_relaxed);
    if (!gTbLockClockGpu) gTbLockClockGpu = makeGpu(port);
    tbLockInstallPosterKitEditorFix();

    static std::atomic<bool> installed{false};
    Class csVcCls = objc_getClass("CSCoverSheetViewController");
    if (!csVcCls) {
        static std::atomic<bool> edSyncScheduled{false};
        const char *pn = getprogname();
        if (pn && strcmp(pn, "PosterBoard") != 0 && objc_getClass("PREditorRootViewController") &&
            !edSyncScheduled.exchange(true)) {
            dispatch_async(dispatch_get_main_queue(), ^{
                tbLockRefreshExistingPosterEditors("imm");
            });
            dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(150 * NSEC_PER_MSEC)),
                           dispatch_get_main_queue(), ^{
                tbLockRefreshExistingPosterEditors("150m");
            });
        }
        return;
    }
    if (installed.exchange(true)) return;

        tbLockSwizzleOwnInstanceMethod(csVcCls,
                                sel_registerName("updateFont:compactFont:preferredTimeMaxYPortrait:preferredTimeMaxYLandscape:vibrancyConfiguration:numberingSystem:contentStyle:permanentCompactTimeEnabled:"),
                                (IMP)tbLockUpdateFont, (IMP *)&gTbLockOrigUpdateFont);

    if (Class pbuiCls = objc_getClass("PBUIPosterVariantViewController")) {
        tbLockSwizzleOwnInstanceMethod(pbuiCls, sel_registerName("preferredSalientContentRectangle"),
                                    (IMP)tbLockPbuiPreferredSalientRect, (IMP *)&gTbLockOrigPbuiSalient);
    }

    tbLockInstallTimeViewFontHooks();

    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(2 * NSEC_PER_SEC)), dispatch_get_main_queue(), ^{
        id csvc = tbLockGetCoverSheetVC();
        tbLockRefreshCoverSheetClock(csvc);
        tbLockEmitSettledClockTelemetry("clk2s", csvc, false);
    });
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(6 * NSEC_PER_SEC)), dispatch_get_main_queue(), ^{
        id csvc = tbLockGetCoverSheetVC();
        tbLockRefreshCoverSheetClock(csvc);
        tbLockEmitSettledClockTelemetry("clk6", csvc, true);
    });
}

