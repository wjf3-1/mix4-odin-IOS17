#include <dispatch/dispatch.h>
#include <notify.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

typedef struct { double x, y, w, h; } wp_rect_t;

static dispatch_source_t g_wp_timer = NULL;
static int g_wp_ticks = 0;
static bool g_th_hooked = false;

static int g_tok_torch = -1;
static int g_tok_hap   = -1;
static uint32_t g_hap_seq = 0;
static unsigned long g_wp_torch_lvl = 0;
static unsigned long g_wp_torch_last = 3;

static void post_torch(unsigned long lvl) {
    if (lvl > 4) lvl = 4;
    g_wp_torch_lvl = lvl;
    if (lvl > 0) g_wp_torch_last = lvl;
    if (g_tok_torch < 0) (void)notify_register_check("com.polaris.torch", &g_tok_torch);
    if (g_tok_torch >= 0) {
        (void)notify_set_state(g_tok_torch, (uint64_t)lvl);
        (void)notify_post("com.polaris.torch");
    }
}

static void post_buzz(int ms) {
    if (ms < 12) ms = 12;
    if (ms > 300) ms = 300;
    if (g_tok_hap < 0) (void)notify_register_check("com.polaris.haptics", &g_tok_hap);
    if (g_tok_hap >= 0) {
        uint64_t st = ((uint64_t)(++g_hap_seq) << 16) | (uint64_t)(ms & 0xffff);
        (void)notify_set_state(g_tok_hap, st);
        (void)notify_post("com.polaris.haptics");
    }
}

static IMP orig_sb_set_lvl = NULL, orig_sb_on = NULL, orig_sb_off = NULL;
static IMP orig_av_set_lvl = NULL, orig_av_on = NULL, orig_av_off = NULL;
static IMP orig_imp = NULL, orig_imp_i = NULL, orig_sel = NULL, orig_not = NULL;

static void hk_sb_set_lvl(id self, SEL _cmd, unsigned long lvl) {
    post_torch(lvl);
    post_buzz(25);
    if (orig_sb_set_lvl) ((void(*)(id, SEL, unsigned long))orig_sb_set_lvl)(self, _cmd, lvl);
}
static void hk_sb_on(id self, SEL _cmd, id reason) {
    post_torch(g_wp_torch_last ? g_wp_torch_last : 3);
    post_buzz(25);
    if (orig_sb_on) ((void(*)(id, SEL, id))orig_sb_on)(self, _cmd, reason);
}
static void hk_sb_off(id self, SEL _cmd, id reason) {
    post_torch(0);
    post_buzz(20);
    if (orig_sb_off) ((void(*)(id, SEL, id))orig_sb_off)(self, _cmd, reason);
}
static bool hk_av_set_lvl(id self, SEL _cmd, float lvl, id *err) {
    unsigned long il = (lvl <= 0.01f) ? 0 : (lvl < 0.35f ? 1 : (lvl < 0.65f ? 2 : (lvl < 0.88f ? 3 : 4)));
    post_torch(il);
    post_buzz(22);
    return orig_av_set_lvl ? ((bool(*)(id, SEL, float, id *))orig_av_set_lvl)(self, _cmd, lvl, err) : true;
}
static bool hk_av_on(id self, SEL _cmd, id *err) {
    post_torch(g_wp_torch_last ? g_wp_torch_last : 3);
    post_buzz(25);
    return orig_av_on ? ((bool(*)(id, SEL, id *))orig_av_on)(self, _cmd, err) : true;
}
static void hk_av_off(id self, SEL _cmd) {
    post_torch(0);
    post_buzz(20);
    if (orig_av_off) ((void(*)(id, SEL))orig_av_off)(self, _cmd);
}
static void hk_imp(id self, SEL _cmd) {
    post_buzz(26);
    if (orig_imp) ((void(*)(id, SEL))orig_imp)(self, _cmd);
}
static void hk_imp_i(id self, SEL _cmd, double intensity) {
    int ms = (intensity < 0.4) ? 18 : ((intensity > 0.8) ? 35 : 26);
    post_buzz(ms);
    if (orig_imp_i) ((void(*)(id, SEL, double))orig_imp_i)(self, _cmd, intensity);
}
static void hk_sel(id self, SEL _cmd) {
    post_buzz(16);
    if (orig_sel) ((void(*)(id, SEL))orig_sel)(self, _cmd);
}
static void hk_not(id self, SEL _cmd, long type) {
    post_buzz(type == 2 ? 55 : 35);
    if (orig_not) ((void(*)(id, SEL, long))orig_not)(self, _cmd, type);
}

static void install_torch_haptics_hooks(void) {
    if (g_th_hooked) return;
    Class cls;
    Method m;
    if ((cls = objc_getClass("SBUIFlashlightController")) != NULL) {
        if ((m = class_getInstanceMethod(cls, sel_registerName("setLevel:"))))
            orig_sb_set_lvl = method_setImplementation(m, (IMP)hk_sb_set_lvl);
        if ((m = class_getInstanceMethod(cls, sel_registerName("turnFlashlightOnForReason:"))))
            orig_sb_on = method_setImplementation(m, (IMP)hk_sb_on);
        if ((m = class_getInstanceMethod(cls, sel_registerName("turnFlashlightOffForReason:"))))
            orig_sb_off = method_setImplementation(m, (IMP)hk_sb_off);
        g_th_hooked = true;
    }
    if ((cls = objc_getClass("AVFlashlight")) != NULL) {
        if ((m = class_getInstanceMethod(cls, sel_registerName("setFlashlightLevel:withError:"))))
            orig_av_set_lvl = method_setImplementation(m, (IMP)hk_av_set_lvl);
        if ((m = class_getInstanceMethod(cls, sel_registerName("turnPowerOnWithError:"))))
            orig_av_on = method_setImplementation(m, (IMP)hk_av_on);
        if ((m = class_getInstanceMethod(cls, sel_registerName("turnPowerOff"))))
            orig_av_off = method_setImplementation(m, (IMP)hk_av_off);
    }
    if ((cls = objc_getClass("UIImpactFeedbackGenerator")) != NULL) {
        if ((m = class_getInstanceMethod(cls, sel_registerName("impactOccurred"))))
            orig_imp = method_setImplementation(m, (IMP)hk_imp);
        if ((m = class_getInstanceMethod(cls, sel_registerName("impactOccurredWithIntensity:"))))
            orig_imp_i = method_setImplementation(m, (IMP)hk_imp_i);
    }
    if ((cls = objc_getClass("UISelectionFeedbackGenerator")) != NULL) {
        if ((m = class_getInstanceMethod(cls, sel_registerName("selectionChanged"))))
            orig_sel = method_setImplementation(m, (IMP)hk_sel);
    }
    if ((cls = objc_getClass("UINotificationFeedbackGenerator")) != NULL) {
        if ((m = class_getInstanceMethod(cls, sel_registerName("notificationOccurred:"))))
            orig_not = method_setImplementation(m, (IMP)hk_not);
    }
}

static void wp_install(void) {
    install_torch_haptics_hooks();
    g_wp_ticks++;
    if (g_wp_ticks > 20) {
        if (g_wp_timer) { dispatch_source_cancel(g_wp_timer); g_wp_timer = NULL; }
        return;
    }
    Class appCls = objc_getClass("UIApplication");
    if (!appCls) return;
    id app = ((id(*)(id, SEL))objc_msgSend)((id)appCls, sel_registerName("sharedApplication"));
    if (!app) return;

    id targetWin = nil;
    id scenes = ((id(*)(id, SEL))objc_msgSend)(app, sel_registerName("connectedScenes"));
    if (scenes) {
        id arr = ((id(*)(id, SEL))objc_msgSend)(scenes, sel_registerName("allObjects"));
        unsigned long sc = ((unsigned long(*)(id, SEL))objc_msgSend)(arr, sel_registerName("count"));
        for (unsigned long i = 0; i < sc && !targetWin; i++) {
            id scObj = ((id(*)(id, SEL, unsigned long))objc_msgSend)(arr, sel_registerName("objectAtIndex:"), i);
            if (!((bool(*)(id, SEL, SEL))objc_msgSend)(scObj, sel_registerName("respondsToSelector:"), sel_registerName("windows"))) continue;
            id wins = ((id(*)(id, SEL))objc_msgSend)(scObj, sel_registerName("windows"));
            unsigned long wc = ((unsigned long(*)(id, SEL))objc_msgSend)(wins, sel_registerName("count"));
            for (unsigned long j = 0; j < wc; j++) {
                id w = ((id(*)(id, SEL, unsigned long))objc_msgSend)(wins, sel_registerName("objectAtIndex:"), j);
                const char *cname = object_getClassName(w);
                if (cname && strstr(cname, "Wallpaper")) {
                    targetWin = w;
                    break;
                }
            }
        }
    }
    if (!targetWin) return;

    id existing = ((id(*)(id, SEL, long))objc_msgSend)(targetWin, sel_registerName("viewWithTag:"), 0x504F4C57L);
    if (existing) {
        ((void(*)(id, SEL, id))objc_msgSend)(targetWin, sel_registerName("bringSubviewToFront:"), existing);
        return;
    }

    Class nsStr = objc_getClass("NSString");
    Class uiImg = objc_getClass("UIImage");
    Class uiIV  = objc_getClass("UIImageView");
    id path = ((id(*)(id, SEL, const char *))objc_msgSend)((id)nsStr, sel_registerName("stringWithUTF8String:"), "/private/var/local/ios17_wallpaper.jpg");
    id img = ((id(*)(id, SEL, id))objc_msgSend)((id)uiImg, sel_registerName("imageWithContentsOfFile:"), path);
    if (!img) return;

    wp_rect_t bounds = ((wp_rect_t(*)(id, SEL))objc_msgSend)(targetWin, sel_registerName("bounds"));
    id iv = ((id(*)(id, SEL))objc_msgSend)((id)uiIV, sel_registerName("alloc"));
    iv = ((id(*)(id, SEL, wp_rect_t))objc_msgSend)(iv, sel_registerName("initWithFrame:"), bounds);
    ((void(*)(id, SEL, id))objc_msgSend)(iv, sel_registerName("setImage:"), img);
    ((void(*)(id, SEL, long))objc_msgSend)(iv, sel_registerName("setContentMode:"), 2);
    ((void(*)(id, SEL, bool))objc_msgSend)(iv, sel_registerName("setClipsToBounds:"), true);
    ((void(*)(id, SEL, bool))objc_msgSend)(iv, sel_registerName("setUserInteractionEnabled:"), false);
    ((void(*)(id, SEL, unsigned long))objc_msgSend)(iv, sel_registerName("setAutoresizingMask:"), 18);
    ((void(*)(id, SEL, long))objc_msgSend)(iv, sel_registerName("setTag:"), 0x504F4C57L);

    ((void(*)(id, SEL, id))objc_msgSend)(targetWin, sel_registerName("addSubview:"), iv);
    ((void(*)(id, SEL, id))objc_msgSend)(targetWin, sel_registerName("bringSubviewToFront:"), iv);
}


/* ===== InputUI: full backdrop/blur offload + sandbox-allowed kb.log tracer ===== */
#include <sys/stat.h>

static uint64_t kb_now_us(void) {
    uint64_t t;
    __asm__ volatile("mrs %0, cntvct_el0" : "=r"(t));
    return (t * 10ULL) / 192ULL; /* 19.2 MHz -> microseconds */
}

static void kb_trace(const char *tag) {
    char p[180];
    snprintf(p, sizeof(p), "/KBDBG_%s", tag);
    (void)access(p, F_OK);
}

static void kb_log(const char *fmt, ...) {
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    /* Emit sanitized tag to kernel Sandbox log (UDP 5140) so sandboxed InputUI is 100% visible */
    for (char *q = buf; *q; q++) {
        if (*q == ' ' || *q == '\n' || *q == '/' || *q == '\'' || *q == '(' || *q == ')') *q = '_';
    }
    kb_trace(buf);
    FILE *f = fopen("/private/var/mobile/Library/Caches/polaris_uifix.log", "a");
    if (f) { fprintf(f, "%s\n", buf); fclose(f); }
}

static const char *objc_cstr(id obj) {
    if (!obj) return "(nil)";
    SEL u8 = sel_registerName("UTF8String");
    if (class_getInstanceMethod(object_getClass(obj), u8)) {
        const char *s = ((const char *(*)(id, SEL))objc_msgSend)(obj, u8);
        return s ? s : "(null)";
    }
    return "(obj)";
}

static IMP orig_bd_is_en = NULL;
static IMP orig_bd_set_en = NULL;
static IMP orig_bd_set_sc = NULL;
static IMP orig_bd_set_ipf = NULL;
static IMP orig_flt_set_val = NULL;
static IMP orig_kb_tdown_key = NULL;
static IMP orig_kb_setkp = NULL;

static bool hk_bd_is_en(id self, SEL _cmd) {
    (void)self; (void)_cmd;
    return false;
}
static void hk_bd_set_en(id self, SEL _cmd, bool en) {
    (void)en;
    if (orig_bd_set_en) ((void(*)(id, SEL, bool))orig_bd_set_en)(self, _cmd, false);
}
static void hk_bd_set_sc(id self, SEL _cmd, double sc) {
    if (sc > 0.25) sc = 0.25;
    if (orig_bd_set_sc) ((void(*)(id, SEL, double))orig_bd_set_sc)(self, _cmd, sc);
}
static void hk_bd_set_ipf(id self, SEL _cmd, bool v) {
    (void)v;
    if (orig_bd_set_ipf) ((void(*)(id, SEL, bool))orig_bd_set_ipf)(self, _cmd, false);
}
static void hk_flt_set_val(id self, SEL _cmd, id val, id key) {
    if (key) {
        const char *ks = objc_cstr(key);
        if (strcmp(ks, "inputQuality") == 0) {
            static id s_low = nil;
            if (!s_low) {
                Class ns = objc_getClass("NSString");
                if (ns) {
                    s_low = ((id(*)(id, SEL, const char *))objc_msgSend)((id)ns, sel_registerName("stringWithUTF8String:"), "low");
                    if (s_low) ((id(*)(id, SEL))objc_msgSend)(s_low, sel_registerName("retain"));
                }
            }
            if (s_low) val = s_low;
        } else if (strcmp(ks, "inputRadius") == 0) {
            static id s_zero = nil;
            if (!s_zero) {
                Class nn = objc_getClass("NSNumber");
                if (nn) {
                    s_zero = ((id(*)(id, SEL, double))objc_msgSend)((id)nn, sel_registerName("numberWithDouble:"), 0.0);
                    if (s_zero) ((id(*)(id, SEL))objc_msgSend)(s_zero, sel_registerName("retain"));
                }
            }
            if (s_zero) val = s_zero;
        }
    }
    if (orig_flt_set_val) ((void(*)(id, SEL, id, id))orig_flt_set_val)(self, _cmd, val, key);
}

static void hk_kb_setkp(id self, SEL _cmd, id name) {
    uint64_t t0 = kb_now_us();
    if (orig_kb_setkp) ((void(*)(id, SEL, id))orig_kb_setkp)(self, _cmd, name);
    uint64_t dt_ms = (kb_now_us() - t0) / 1000ULL;
    kb_log("[KB] setKeyplaneName('%s') dt=%llums\n", objc_cstr(name), (unsigned long long)dt_ms);
}

static bool is_more_switch_key(const char *nm, const char *disp, int it) {
    if (it == 10) return true; /* UIKBInteractionTypeMore */
    if (nm && strstr(nm, "More")) return true;
    if (disp && (strcmp(disp, "123") == 0 || strcmp(disp, "ABC") == 0 || strcmp(disp, "#+=") == 0 ||
                 strcmp(disp, "123 ") == 0 || strcmp(disp, "符") == 0)) return true;
    return false;
}

typedef struct { double x, y; } wp_pt_t;
static void hk_kb_tdown_key(id self, SEL _cmd, id key, id info, wp_pt_t pt, id ctx) {
    id kp_before = ((id(*)(id, SEL))objc_msgSend)(self, sel_registerName("keyplaneName"));
    const char *before_s = kp_before ? objc_cstr(kp_before) : "";
    char before_copy[64];
    snprintf(before_copy, sizeof(before_copy), "%s", before_s);

    const char *knm = "", *kdisp = "", *krep = "";
    int kit = -1;
    if (key) {
        knm = objc_cstr(((id(*)(id, SEL))objc_msgSend)(key, sel_registerName("name")));
        kdisp = objc_cstr(((id(*)(id, SEL))objc_msgSend)(key, sel_registerName("displayString")));
        krep = objc_cstr(((id(*)(id, SEL))objc_msgSend)(key, sel_registerName("representedString")));
        kit = ((int(*)(id, SEL))objc_msgSend)(key, sel_registerName("interactionType"));
    }

    if (orig_kb_tdown_key) ((void(*)(id, SEL, id, id, wp_pt_t, id))orig_kb_tdown_key)(self, _cmd, key, info, pt, ctx);

    id kp_after = ((id(*)(id, SEL))objc_msgSend)(self, sel_registerName("keyplaneName"));
    const char *after_s = kp_after ? objc_cstr(kp_after) : "";

    if (key && (is_more_switch_key(knm, kdisp, kit) || pt.x < 120.0)) {
        kb_log("[KB] TDOWN(%.0f,%.0f) key='%s' disp='%s' rep='%s' it=%d before='%s' after='%s'\n",
               pt.x, pt.y, knm, kdisp, krep, kit, before_copy, after_s);
    }
    if (key && is_more_switch_key(knm, kdisp, kit)) {
        if (strcmp(before_copy, after_s) == 0) {
            id target_kp = ((id(*)(id, SEL, id))objc_msgSend)(self, sel_registerName("keyplaneForKey:"), key);
            if (target_kp) {
                id tname = ((id(*)(id, SEL))objc_msgSend)(target_kp, sel_registerName("name"));
                kb_log("[KB] FORCE changeToKeyplane('%s')\n", objc_cstr(tname));
                ((void(*)(id, SEL, id))objc_msgSend)(self, sel_registerName("changeToKeyplane:"), target_kp);
            } else {
                const char *fallback = (strstr(before_copy, "number") || strstr(before_copy, "Number") || strstr(before_copy, "symbol"))
                    ? "alphabetic" : "numbers-and-punctuation";
                Class ns = objc_getClass("NSString");
                id ns_fb = ((id(*)(id, SEL, const char *))objc_msgSend)((id)ns, sel_registerName("stringWithUTF8String:"), fallback);
                kb_log("[KB] FORCE setKeyplaneName('%s')\n", fallback);
                ((void(*)(id, SEL, id))objc_msgSend)(self, sel_registerName("setKeyplaneName:"), ns_fb);
            }
        }
    }
}

static void install_kb_star_hooks(const char *who) {
    static bool kb_hooked = false;
    if (kb_hooked) return;
    Class cls = objc_getClass("UIKeyboardLayoutStar");
    if (!cls) return;
    Method m;
    int cnt = 0;
    if ((m = class_getInstanceMethod(cls, sel_registerName("touchDownWithKey:withTouchInfo:atPoint:executionContext:")))) {
        orig_kb_tdown_key = method_setImplementation(m, (IMP)hk_kb_tdown_key); cnt++;
    }
    if ((m = class_getInstanceMethod(cls, sel_registerName("setKeyplaneName:")))) {
        orig_kb_setkp = method_setImplementation(m, (IMP)hk_kb_setkp); cnt++;
    }
    if (cnt > 0) {
        kb_hooked = true;
        kb_log("[KB] %s hooked UIKeyboardLayoutStar (%d methods, pid=%d)\n", who, cnt, (int)getpid());
    }
}

static void install_inputui_hooks(void) {
    static bool hooked = false;
    if (hooked) return;
    Class cls;
    Method m;
    int cnt = 0;
    if ((cls = objc_getClass("CABackdropLayer")) != NULL) {
        if ((m = class_getInstanceMethod(cls, sel_registerName("isEnabled")))) {
            orig_bd_is_en = method_setImplementation(m, (IMP)hk_bd_is_en); cnt++;
        }
        if ((m = class_getInstanceMethod(cls, sel_registerName("setEnabled:")))) {
            orig_bd_set_en = method_setImplementation(m, (IMP)hk_bd_set_en); cnt++;
        }
        if ((m = class_getInstanceMethod(cls, sel_registerName("setScale:")))) {
            orig_bd_set_sc = method_setImplementation(m, (IMP)hk_bd_set_sc); cnt++;
        }
        if ((m = class_getInstanceMethod(cls, sel_registerName("setAllowsInPlaceFiltering:")))) {
            orig_bd_set_ipf = method_setImplementation(m, (IMP)hk_bd_set_ipf); cnt++;
        }
    }
    if ((cls = objc_getClass("CAFilter")) != NULL) {
        if ((m = class_getInstanceMethod(cls, sel_registerName("setValue:forKey:")))) {
            orig_flt_set_val = method_setImplementation(m, (IMP)hk_flt_set_val); cnt++;
        }
    }
    install_kb_star_hooks("InputUI");
    if (cnt > 0) hooked = true;
}

static Class g_st_tel_cls = Nil;
static IMP g_st_orig1[4] = {0};
static IMP g_st_orig2[4] = {0};
static const char *const g_st_sels1[4] = {
    "setData:",
    "setVolatileData:",
    "updateDataWithBlock:",
    "updateVolatileDataWithBlock:",
};
static const char *const g_st_sels2[4] = {
    "setData:completion:",
    "setVolatileData:completion:",
    "updateDataWithBlock:completion:",
    "updateVolatileDataWithBlock:completion:",
};

static void hk_st_dispatch1(id self, SEL _cmd, id arg1, int idx) {
    if (g_st_tel_cls && [self isKindOfClass:g_st_tel_cls]) return;
    if (g_st_orig1[idx]) ((void (*)(id, SEL, id))g_st_orig1[idx])(self, _cmd, arg1);
}
static void hk_st_s1_0(id s, SEL c, id a) { hk_st_dispatch1(s, c, a, 0); }
static void hk_st_s1_1(id s, SEL c, id a) { hk_st_dispatch1(s, c, a, 1); }
static void hk_st_s1_2(id s, SEL c, id a) { hk_st_dispatch1(s, c, a, 2); }
static void hk_st_s1_3(id s, SEL c, id a) { hk_st_dispatch1(s, c, a, 3); }

static void hk_st_dispatch2(id self, SEL _cmd, id arg1, void (^comp)(void), int idx) {
    if (g_st_tel_cls && [self isKindOfClass:g_st_tel_cls]) {
        if (comp) comp();
        return;
    }
    if (g_st_orig2[idx]) ((void (*)(id, SEL, id, void (^)(void)))g_st_orig2[idx])(self, _cmd, arg1, comp);
}
static void hk_st_s2_0(id s, SEL c, id a, void (^b)(void)) { hk_st_dispatch2(s, c, a, b, 0); }
static void hk_st_s2_1(id s, SEL c, id a, void (^b)(void)) { hk_st_dispatch2(s, c, a, b, 1); }
static void hk_st_s2_2(id s, SEL c, id a, void (^b)(void)) { hk_st_dispatch2(s, c, a, b, 2); }
static void hk_st_s2_3(id s, SEL c, id a, void (^b)(void)) { hk_st_dispatch2(s, c, a, b, 3); }

static void install_sb_telephony_silence(void) {
    static bool done = false;
    if (done) return;
    Class cls = objc_getClass("STTelephonyStatusDomainPublisher");
    if (!cls) return;
    g_st_tel_cls = cls;
    IMP imps1[4] = { (IMP)hk_st_s1_0, (IMP)hk_st_s1_1, (IMP)hk_st_s1_2, (IMP)hk_st_s1_3 };
    IMP imps2[4] = { (IMP)hk_st_s2_0, (IMP)hk_st_s2_1, (IMP)hk_st_s2_2, (IMP)hk_st_s2_3 };
    for (int i = 0; i < 4; i++) {
        Method m = class_getInstanceMethod(cls, sel_registerName(g_st_sels1[i]));
        if (m) g_st_orig1[i] = method_setImplementation(m, imps1[i]);
    }
    for (int i = 0; i < 4; i++) {
        Method m = class_getInstanceMethod(cls, sel_registerName(g_st_sels2[i]));
        if (m) g_st_orig2[i] = method_setImplementation(m, imps2[i]);
    }
    done = true;
}


/* ===== Odin Lock Screen Charging Wattage (Apple SF Pro Native) ===== */
#import <Foundation/Foundation.h>
#import <UIKit/UIKit.h>
#include <dlfcn.h>

typedef uint32_t odin_io_object_t;
typedef uint32_t odin_io_service_t;
typedef CFMutableDictionaryRef (*fn_IOServiceMatching_t)(const char *name);
typedef odin_io_service_t (*fn_IOServiceGetMatchingService_t)(uint32_t mainPort, CFDictionaryRef matching);
typedef CFTypeRef (*fn_IORegistryEntryCreateCFProperty_t)(odin_io_object_t entry, CFStringRef key, CFAllocatorRef alloc, uint32_t opts);
typedef int (*fn_IOObjectRelease_t)(odin_io_object_t obj);

static fn_IOServiceMatching_t p_IOServiceMatching = NULL;
static fn_IOServiceGetMatchingService_t p_IOServiceGetMatchingService = NULL;
static fn_IORegistryEntryCreateCFProperty_t p_IORegistryEntryCreateCFProperty = NULL;
static fn_IOObjectRelease_t p_IOObjectRelease = NULL;
static bool g_iokit_resolved = false;

static void odin_resolve_iokit(void) {
    if (g_iokit_resolved) return;
    g_iokit_resolved = true;
    void *h = dlopen("/System/Library/Frameworks/IOKit.framework/IOKit", RTLD_LAZY);
    if (!h) return;
    p_IOServiceMatching = (fn_IOServiceMatching_t)dlsym(h, "IOServiceMatching");
    p_IOServiceGetMatchingService = (fn_IOServiceGetMatchingService_t)dlsym(h, "IOServiceGetMatchingService");
    p_IORegistryEntryCreateCFProperty = (fn_IORegistryEntryCreateCFProperty_t)dlsym(h, "IORegistryEntryCreateCFProperty");
    p_IOObjectRelease = (fn_IOObjectRelease_t)dlsym(h, "IOObjectRelease");
}

static int64_t odin_iokit_i64(odin_io_service_t svc, CFStringRef key, bool *ok) {
    if (ok) *ok = false;
    CFTypeRef val = p_IORegistryEntryCreateCFProperty(svc, key, kCFAllocatorDefault, 0);
    if (!val) return 0;
    int64_t out = 0;
    if (CFGetTypeID(val) == CFNumberGetTypeID()) {
        CFNumberGetValue((CFNumberRef)val, kCFNumberSInt64Type, &out);
        if (ok) *ok = true;
    } else if (CFGetTypeID(val) == CFBooleanGetTypeID()) {
        out = CFBooleanGetValue((CFBooleanRef)val) ? 1 : 0;
        if (ok) *ok = true;
    }
    CFRelease(val);
    return out;
}

/* Returns real-time charging power in mW (0 when unplugged or < 500 mW). */
static uint32_t odin_read_charging_mw(void) {
    odin_resolve_iokit();
    if (!p_IOServiceMatching || !p_IOServiceGetMatchingService ||
        !p_IORegistryEntryCreateCFProperty || !p_IOObjectRelease) {
        return 0;
    }
    CFMutableDictionaryRef match = p_IOServiceMatching("OdinBatteryRuntime");
    if (!match) return 0;
    odin_io_service_t svc = p_IOServiceGetMatchingService(0, match);
    if (!svc) return 0;

    bool ok = false;
    int64_t usbOn = odin_iokit_i64(svc, CFSTR("OdinUsbOnline"), &ok);
    if (!ok) usbOn = odin_iokit_i64(svc, CFSTR("ExternalConnected"), &ok);

    uint32_t bestMw = 0;
    if (usbOn > 0) {
        int64_t chgMw = odin_iokit_i64(svc, CFSTR("OdinChargeMw"), &ok);
        if (ok && chgMw > 0 && chgMw < 300000) bestMw = (uint32_t)chgMw;

        int64_t usbMv = odin_iokit_i64(svc, CFSTR("OdinUsbMv"), &ok);
        int64_t usbMa = odin_iokit_i64(svc, CFSTR("OdinUsbMa"), &ok);
        if (usbMv > 0 && usbMa > 0) {
            uint64_t mw = ((uint64_t)usbMv * (uint64_t)usbMa) / 1000ULL;
            if (mw > bestMw && mw < 300000ULL) bestMw = (uint32_t)mw;
        }

        int64_t packMv = odin_iokit_i64(svc, CFSTR("OdinBattPackMv"), &ok);
        int64_t battMa = odin_iokit_i64(svc, CFSTR("OdinBattMa"), &ok);
        if (packMv > 0 && battMa > 0 && battMa < 30000) {
            uint64_t mw = ((uint64_t)packMv * (uint64_t)battMa) / 1000ULL;
            if (mw > bestMw && mw < 300000ULL) bestMw = (uint32_t)mw;
        }

        int64_t smbM = odin_iokit_i64(svc, CFSTR("OdinSmbMasterMa"), &ok);
        int64_t smbS = odin_iokit_i64(svc, CFSTR("OdinSmbSlaveMa"), &ok);
        if (usbMv > 0 && (smbM > 0 || smbS > 0)) {
            uint64_t mw = ((uint64_t)usbMv * (uint64_t)((smbM > 0 ? smbM : 0) + (smbS > 0 ? smbS : 0))) / 1000ULL;
            if (mw > bestMw && mw < 300000ULL) bestMw = (uint32_t)mw;
        }
    }

    p_IOObjectRelease(svc);
    return (bestMw >= 500u) ? bestMw : 0u;
}

static NSString *odin_wattage_suffix(void) {
    uint32_t mw = odin_read_charging_mw();
    if (mw < 500u) return nil;
    if (mw >= 100000u) {
        return [NSString stringWithFormat:@" · %uW", (mw + 500u) / 1000u];
    }
    uint32_t deci = (mw + 50u) / 100u;
    return [NSString stringWithFormat:@" · %u.%uW", deci / 10u, deci % 10u];
}

static BOOL odin_is_lockscreen_battery_text(NSString *s) {
    if (!s || ![s isKindOfClass:[NSString class]]) return NO;
    NSUInteger len = [s length];
    if (len < 4 || len > 40) return NO;
    if ([s rangeOfString:@"%"].location == NSNotFound) return NO;
    if ([s hasPrefix:@"目前电量"] ||
        [s hasPrefix:@"已充电"] ||
        [s hasPrefix:@"目前電量"] ||
        [s hasPrefix:@"已充電"] ||
        [s rangeOfString:@"Charged"].location != NSNotFound ||
        [s rangeOfString:@"charged"].location != NSNotFound) {
        return YES;
    }
    return NO;
}

static NSString *odin_strip_wattage_suffix(NSString *s) {
    NSRange r = [s rangeOfString:@" · " options:NSBackwardsSearch];
    if (r.location != NSNotFound && [s hasSuffix:@"W"]) {
        return [s substringToIndex:r.location];
    }
    return s;
}

static NSString *odin_format_charging_string(NSString *s, NSString **baseOut) {
    if (!odin_is_lockscreen_battery_text(s)) return s;
    NSString *base = odin_strip_wattage_suffix(s);
    if (baseOut) *baseOut = base;
    NSString *suf = odin_wattage_suffix();
    if (!suf) return base;
    return [base stringByAppendingString:suf];
}

static NSAttributedString *odin_format_charging_attr(NSAttributedString *as, NSString **baseOut) {
    if (!as || ![as isKindOfClass:[NSAttributedString class]]) return as;
    NSString *raw = [as string];
    if (!odin_is_lockscreen_battery_text(raw)) return as;
    NSString *base = odin_strip_wattage_suffix(raw);
    if (baseOut) *baseOut = base;
    NSString *suf = odin_wattage_suffix();
    NSUInteger baseLen = [base length];
    if (baseLen == 0) return as;

    NSMutableAttributedString *mas = [[[NSMutableAttributedString alloc] initWithAttributedString:as] autorelease];
    if ([mas length] > baseLen) {
        [mas deleteCharactersInRange:NSMakeRange(baseLen, [mas length] - baseLen)];
    }
    if (suf) {
        NSDictionary *attrs = [mas attributesAtIndex:(baseLen - 1) effectiveRange:NULL];
        NSAttributedString *tail = [[[NSAttributedString alloc] initWithString:suf attributes:attrs] autorelease];
        [mas appendAttributedString:tail];
    }
    return mas;
}

static NSMapTable *g_chg_str_labels = NULL;
static NSMapTable *g_chg_attr_labels = NULL;
static BOOL g_chg_refreshing = NO;
static dispatch_source_t g_chg_timer = NULL;

static void odin_track_label(id obj, NSString *base, BOOL isAttr) {
    if (!obj || !base) return;
    if (!g_chg_str_labels) g_chg_str_labels = [[NSMapTable weakToStrongObjectsMapTable] retain];
    if (!g_chg_attr_labels) g_chg_attr_labels = [[NSMapTable weakToStrongObjectsMapTable] retain];
    if (isAttr) {
        [g_chg_attr_labels setObject:base forKey:obj];
    } else {
        [g_chg_str_labels setObject:base forKey:obj];
    }
}

static void odin_untrack_label(id obj) {
    if (!obj) return;
    if (g_chg_str_labels) [g_chg_str_labels removeObjectForKey:obj];
    if (g_chg_attr_labels) [g_chg_attr_labels removeObjectForKey:obj];
}

static IMP orig_legib_setString = NULL;
static IMP orig_legib_setAttr = NULL;
static IMP orig_prom_setTransient = NULL;
static IMP orig_prom_setOverride = NULL;
static IMP orig_batt_setPrimary = NULL;
static IMP orig_uilabel_setText = NULL;
static IMP orig_uilabel_setAttr = NULL;

static void hk_legib_setString(id self, SEL _cmd, NSString *str) {
    NSString *base = nil;
    NSString *out = str;
    if (!g_chg_refreshing && odin_is_lockscreen_battery_text(str)) {
        out = odin_format_charging_string(str, &base);
        odin_track_label(self, base, NO);
    } else if (!g_chg_refreshing) {
        odin_untrack_label(self);
    }
    if (orig_legib_setString) ((void(*)(id, SEL, NSString *))orig_legib_setString)(self, _cmd, out);
}

static void hk_legib_setAttr(id self, SEL _cmd, NSAttributedString *as) {
    NSString *base = nil;
    NSAttributedString *out = as;
    if (!g_chg_refreshing && as && odin_is_lockscreen_battery_text([as string])) {
        out = odin_format_charging_attr(as, &base);
        odin_track_label(self, base, YES);
    } else if (!g_chg_refreshing) {
        odin_untrack_label(self);
    }
    if (orig_legib_setAttr) ((void(*)(id, SEL, NSAttributedString *))orig_legib_setAttr)(self, _cmd, out);
}

static void hk_prom_setTransient(id self, SEL _cmd, NSString *text, double timeout) {
    NSString *out = odin_format_charging_string(text, NULL);
    if (orig_prom_setTransient) ((void(*)(id, SEL, NSString *, double))orig_prom_setTransient)(self, _cmd, out, timeout);
}

static void hk_prom_setOverride(id self, SEL _cmd, NSString *text) {
    NSString *base = nil;
    NSString *out = text;
    if (!g_chg_refreshing && odin_is_lockscreen_battery_text(text)) {
        out = odin_format_charging_string(text, &base);
        odin_track_label(self, base, NO);
    } else if (!g_chg_refreshing) {
        odin_untrack_label(self);
    }
    if (orig_prom_setOverride) ((void(*)(id, SEL, NSString *))orig_prom_setOverride)(self, _cmd, out);
}

static void hk_batt_setPrimary(id self, SEL _cmd, NSString *text, id battery) {
    NSString *out = odin_format_charging_string(text, NULL);
    if (orig_batt_setPrimary) ((void(*)(id, SEL, NSString *, id))orig_batt_setPrimary)(self, _cmd, out, battery);
}

static void hk_uilabel_setText(id self, SEL _cmd, NSString *text) {
    NSString *base = nil;
    NSString *out = text;
    if (!g_chg_refreshing && odin_is_lockscreen_battery_text(text)) {
        out = odin_format_charging_string(text, &base);
        odin_track_label(self, base, NO);
        UILabel *lbl = (UILabel *)self;
        [lbl setAdjustsFontSizeToFitWidth:YES];
        [lbl setMinimumScaleFactor:0.75];
    } else if (!g_chg_refreshing) {
        odin_untrack_label(self);
    }
    if (orig_uilabel_setText) ((void(*)(id, SEL, NSString *))orig_uilabel_setText)(self, _cmd, out);
}

static void hk_uilabel_setAttr(id self, SEL _cmd, NSAttributedString *as) {
    NSString *base = nil;
    NSAttributedString *out = as;
    if (!g_chg_refreshing && as && odin_is_lockscreen_battery_text([as string])) {
        out = odin_format_charging_attr(as, &base);
        odin_track_label(self, base, YES);
        UILabel *lbl = (UILabel *)self;
        [lbl setAdjustsFontSizeToFitWidth:YES];
        [lbl setMinimumScaleFactor:0.75];
    } else if (!g_chg_refreshing) {
        odin_untrack_label(self);
    }
    if (orig_uilabel_setAttr) ((void(*)(id, SEL, NSAttributedString *))orig_uilabel_setAttr)(self, _cmd, out);
}

static void odin_refresh_charging_labels(void) {
    if (g_chg_refreshing) return;
    g_chg_refreshing = YES;

    if (g_chg_str_labels && [g_chg_str_labels count] > 0) {
        NSArray *keys = [[g_chg_str_labels keyEnumerator] allObjects];
        for (id obj in keys) {
            NSString *base = [g_chg_str_labels objectForKey:obj];
            if (!base) continue;
            if ([obj isKindOfClass:[UIView class]]) {
                UIView *v = (UIView *)obj;
                if (![v window] || [v isHidden]) continue;
            }
            NSString *updated = odin_format_charging_string(base, NULL);
            if ([obj respondsToSelector:@selector(setOverrideString:)] && [obj respondsToSelector:@selector(overrideString)]) {
                NSString *cur = ((NSString *(*)(id, SEL))objc_msgSend)(obj, @selector(overrideString));
                if (![updated isEqualToString:cur]) {
                    ((void(*)(id, SEL, NSString *))objc_msgSend)(obj, @selector(setOverrideString:), updated);
                }
            } else if ([obj respondsToSelector:@selector(setString:)] && [obj respondsToSelector:@selector(string)]) {
                NSString *cur = ((NSString *(*)(id, SEL))objc_msgSend)(obj, @selector(string));
                if (![updated isEqualToString:cur]) {
                    ((void(*)(id, SEL, NSString *))objc_msgSend)(obj, @selector(setString:), updated);
                }
            } else if ([obj isKindOfClass:[UILabel class]]) {
                UILabel *lbl = (UILabel *)obj;
                if (![updated isEqualToString:[lbl text]]) {
                    [lbl setText:updated];
                }
            }
        }
    }

    if (g_chg_attr_labels && [g_chg_attr_labels count] > 0) {
        NSArray *keys = [[g_chg_attr_labels keyEnumerator] allObjects];
        for (id obj in keys) {
            NSString *base = [g_chg_attr_labels objectForKey:obj];
            if (!base) continue;
            if ([obj isKindOfClass:[UIView class]]) {
                UIView *v = (UIView *)obj;
                if (![v window] || [v isHidden]) continue;
            }
            if ([obj respondsToSelector:@selector(attributedText)] && [obj respondsToSelector:@selector(setAttributedText:)]) {
                NSAttributedString *cur = ((NSAttributedString *(*)(id, SEL))objc_msgSend)(obj, @selector(attributedText));
                if (cur && odin_is_lockscreen_battery_text([cur string])) {
                    NSAttributedString *upd = odin_format_charging_attr(cur, NULL);
                    if (upd && ![[upd string] isEqualToString:[cur string]]) {
                        ((void(*)(id, SEL, NSAttributedString *))objc_msgSend)(obj, @selector(setAttributedText:), upd);
                    }
                }
            }
        }
    }

    g_chg_refreshing = NO;
}

static void install_lockscreen_wattage_hooks(void) {
    static bool hooked_ui = false;
    static bool hooked_legib = false;
    static bool hooked_prom = false;
    static bool hooked_elem = false;
    static bool hooked_batt = false;

    if (!hooked_ui) {
        Class cls = objc_getClass("UILabel");
        if (cls) {
            Method m1 = class_getInstanceMethod(cls, @selector(setText:));
            if (m1) orig_uilabel_setText = method_setImplementation(m1, (IMP)hk_uilabel_setText);
            Method m2 = class_getInstanceMethod(cls, @selector(setAttributedText:));
            if (m2) orig_uilabel_setAttr = method_setImplementation(m2, (IMP)hk_uilabel_setAttr);
            hooked_ui = true;
        }
    }
    if (!hooked_legib) {
        Class cls = objc_getClass("SBUILegibilityLabel");
        if (cls) {
            Method m1 = class_getInstanceMethod(cls, sel_registerName("setString:"));
            if (m1) orig_legib_setString = method_setImplementation(m1, (IMP)hk_legib_setString);
            Method m2 = class_getInstanceMethod(cls, sel_registerName("setAttributedText:"));
            if (m2) orig_legib_setAttr = method_setImplementation(m2, (IMP)hk_legib_setAttr);
            hooked_legib = true;
        }
    }
    if (!hooked_prom) {
        Class cls = objc_getClass("CSProminentDisplayViewController");
        if (cls) {
            Method m = class_getInstanceMethod(cls, sel_registerName("setTransientSubtitleText:withTimeout:"));
            if (m) orig_prom_setTransient = method_setImplementation(m, (IMP)hk_prom_setTransient);
            hooked_prom = true;
        }
    }
    if (!hooked_elem) {
        Class cls = objc_getClass("CSProminentTextElementView");
        if (cls) {
            Method m = class_getInstanceMethod(cls, sel_registerName("setOverrideString:"));
            if (m) orig_prom_setOverride = method_setImplementation(m, (IMP)hk_prom_setOverride);
            hooked_elem = true;
        }
    }
    if (!hooked_batt) {
        Class cls = objc_getClass("CSSingleBatteryChargingView");
        if (cls) {
            Method m = class_getInstanceMethod(cls, sel_registerName("setPrimaryBatteryText:forBattery:"));
            if (m) orig_batt_setPrimary = method_setImplementation(m, (IMP)hk_batt_setPrimary);
            hooked_batt = true;
        }
    }

    if (!g_chg_timer) {
        g_chg_timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, dispatch_get_main_queue());
        if (g_chg_timer) {
            dispatch_source_set_timer(g_chg_timer, dispatch_time(DISPATCH_TIME_NOW, 2ULL * NSEC_PER_SEC), 2ULL * NSEC_PER_SEC, 250000000ULL);
            dispatch_source_set_event_handler(g_chg_timer, ^{ odin_refresh_charging_labels(); });
            dispatch_resume(g_chg_timer);
        }
    }
}

__attribute__((constructor))
static void polaris_wp_init(void) {
    const char *prog = getprogname();
    if (!prog) return;
    if (strcmp(prog, "InputUI") == 0) {
        install_inputui_hooks();
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 1ULL * NSEC_PER_SEC), dispatch_get_main_queue(), ^{ install_inputui_hooks(); });
        return;
    }
    if (strcmp(prog, "SpringBoard") != 0) return;
    install_sb_telephony_silence();
    install_lockscreen_wattage_hooks();
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 2ULL * NSEC_PER_SEC), dispatch_get_main_queue(), ^{ install_sb_telephony_silence(); });
    install_kb_star_hooks("SpringBoard");
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 5ULL * NSEC_PER_SEC), dispatch_get_main_queue(), ^{ install_kb_star_hooks("SpringBoard"); });
    g_wp_timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, dispatch_get_main_queue());
    if (g_wp_timer) {
        dispatch_source_set_timer(g_wp_timer, dispatch_time(DISPATCH_TIME_NOW, 3ULL * NSEC_PER_SEC), 2ULL * NSEC_PER_SEC, 500000000ULL);
        dispatch_source_set_event_handler(g_wp_timer, ^{ install_sb_telephony_silence(); install_lockscreen_wattage_hooks(); wp_install(); });
        dispatch_resume(g_wp_timer);
    }
}
