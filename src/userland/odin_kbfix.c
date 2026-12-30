/*
 * libodin_kbfix.dylib: iOS 17.7 UIKeyboard geometry + Dictation spin fix
 * for Xiaomi MIX 4 (1080x2400 @3x = 360.0pt x 800.0pt portrait).
 *
 * Fix 1 (360pt keyboard width):
 *   UIScreen.mainScreen.bounds.size.width is 360.0pt (< Apple's 375.0pt min).
 *   UIKeyboardLayoutStar and UIKeyboardImpl fall back to 320.0pt, shifting the
 *   360pt keyplane right by +20pt (+60px) and clipping 'p'/Backspace.
 *   We return screenTraits.keyboardWidth (360.0pt) in portrait non-floating mode.
 *
 * Fix 2 (100% CPU Dictation notification ping-pong loop):
 *   Live stack sampling of Preferences th[0] (100% CPU) caught an infinite loop:
 *     -[UISystemKeyboardDockController updateDockItemsVisibility]
 *       -> -[UIKeyboardInputMode dictationLanguage]
 *       -> -[UIKeyboardInputModeController isDictationLanguageEnabled:]
 *       -> -[UIKeyboardInputModeController updateEnabledDictationLanguages:]
 *       -> -[UIKeyboardInputModeController updateEnabledDictationAndSLSLanguagesWithCompletionBlock:]
 *       -> AssistantServices async main-queue callback
 *       -> -[NSNotificationCenter postNotificationName:...]
 *       -> -[UISystemKeyboardDockController updateDockItemsVisibility] (repeats forever!)
 *   Because Siri/Dictation is unconfigured (dictationIsEnabled=0, empty
 *   enabledDictationLanguages), every dock visibility update triggers an
 *   AssistantServices round-trip that re-posts the notification and re-runs
 *   TIGetDefaultInputModesForLanguage thousands of times/sec, starving all
 *   keyboard touches and rendering.
 *   Short-circuiting the Dictation query hooks eliminates the 100% CPU spin.
 *
 * Links ONLY /usr/lib/libSystem.B.dylib (zero UIKit/ObjC/Foundation link deps).
 */
#include <CoreGraphics/CGGeometry.h>
#include <dlfcn.h>
#include <mach-o/dyld.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef void *(*objc_getClass_t)(const char *);
typedef void *(*sel_registerName_t)(const char *);
typedef void *(*class_getClassMethod_t)(void *, void *);
typedef void *(*class_getInstanceMethod_t)(void *, void *);
typedef void *(*method_getImplementation_t)(void *);
typedef void *(*method_setImplementation_t)(void *, void *);
typedef double (*msgSend_double_t)(void *, void *);
typedef long (*msgSend_long_t)(void *, void *);
typedef bool (*msgSend_bool_t)(void *, void *);
typedef void *(*msgSend_id_t)(void *, void *);
typedef CGRect (*msgSend_rect_t)(void *, void *);
typedef CGSize (*kbSize_imp_t)(void *, void *, void *, void *, long);
typedef CGSize (*kbDefSize_imp_t)(void *, void *, long);

static kbSize_imp_t g_orig_kbSize = NULL;
static kbDefSize_imp_t g_orig_kbDefSize = NULL;
static void *g_sel_keyboardWidth = NULL;
static void *g_sel_idiom = NULL;
static void *g_sel_isFloating = NULL;
static void *g_sel_isMinor = NULL;
static void *g_sel_mainScreen = NULL;
static void *g_sel_bounds = NULL;
static void *g_cls_UIScreen = NULL;
static void *g_msgSend = NULL;
static volatile int g_uikit_hooked = 0;

static CGSize
odin_keyboardSizeForInputMode(void *self, void *cmd, void *mode, void *traits, long kbType)
{
	CGSize sz = g_orig_kbSize(self, cmd, mode, traits, kbType);
	if (traits && g_msgSend && sz.width > 0.0) {
		long idiom = ((msgSend_long_t)g_msgSend)(traits, g_sel_idiom);
		bool floating = ((msgSend_bool_t)g_msgSend)(traits, g_sel_isFloating);
		bool minor = ((msgSend_bool_t)g_msgSend)(traits, g_sel_isMinor);
		if (idiom == 0 && !floating && minor) {
			double kw = ((msgSend_double_t)g_msgSend)(traits, g_sel_keyboardWidth);
			if (kw > sz.width && kw <= 600.0) {
				sz.width = kw;
			}
		}
	}
	return sz;
}

static CGSize
odin_defaultSizeForInterfaceOrientation(void *self, void *cmd, long orient)
{
	CGSize sz = g_orig_kbDefSize(self, cmd, orient);
	if ((orient == 1 || orient == 2) && sz.width > 0.0 && sz.width < 359.5 &&
	    g_cls_UIScreen && g_msgSend) {
		void *scr = ((msgSend_id_t)g_msgSend)(g_cls_UIScreen, g_sel_mainScreen);
		if (scr) {
			CGRect b = ((msgSend_rect_t)g_msgSend)(scr, g_sel_bounds);
			double sw = b.size.width < b.size.height ? b.size.width : b.size.height;
			if (sw > sz.width && sw <= 600.0) {
				sz.width = sw;
			}
		}
	}
	return sz;
}

static void *
odin_return_nil(void *self, void *cmd)
{
	(void)self;
	(void)cmd;
	return NULL;
}

static bool
odin_return_false0(void *self, void *cmd)
{
	(void)self;
	(void)cmd;
	return false;
}

static bool
odin_return_false1(void *self, void *cmd, void *arg1)
{
	(void)self;
	(void)cmd;
	(void)arg1;
	return false;
}

static void
odin_return_void1(void *self, void *cmd, void *arg1)
{
	(void)self;
	(void)cmd;
	(void)arg1;
}

static void
try_hooks(void)
{
	if (g_uikit_hooked) return;
	void *objc = dlopen("/usr/lib/libobjc.A.dylib", RTLD_NOLOAD);
	if (!objc) return;

	objc_getClass_t fn_getClass = (objc_getClass_t)dlsym(objc, "objc_getClass");
	sel_registerName_t fn_sel = (sel_registerName_t)dlsym(objc, "sel_registerName");
	class_getClassMethod_t fn_getCM = (class_getClassMethod_t)dlsym(objc, "class_getClassMethod");
	class_getInstanceMethod_t fn_getIM = (class_getInstanceMethod_t)dlsym(objc, "class_getInstanceMethod");
	method_getImplementation_t fn_getIMP = (method_getImplementation_t)dlsym(objc, "method_getImplementation");
	method_setImplementation_t fn_setIMP = (method_setImplementation_t)dlsym(objc, "method_setImplementation");
	void *fn_msgSend = dlsym(objc, "objc_msgSend");
	if (!fn_getClass || !fn_sel || !fn_getCM || !fn_getIM || !fn_getIMP || !fn_setIMP || !fn_msgSend) {
		return;
	}

	if (!dlopen("/System/Library/PrivateFrameworks/UIKitCore.framework/UIKitCore", RTLD_NOLOAD)) {
		return;
	}

	g_msgSend = fn_msgSend;

	/* Fix 1: 360pt portrait keyboard width */
	void *cls = fn_getClass("UIKeyboardLayoutStar");
	if (cls) {
		void *m = fn_getCM(cls, fn_sel("keyboardSizeForInputMode:screenTraits:keyboardType:"));
		if (m) {
			g_sel_keyboardWidth = fn_sel("keyboardWidth");
			g_sel_idiom = fn_sel("idiom");
			g_sel_isFloating = fn_sel("isFloating");
			g_sel_isMinor = fn_sel("isKeyboardMinorEdgeWidth");
			g_orig_kbSize = (kbSize_imp_t)fn_getIMP(m);
			fn_setIMP(m, (void *)odin_keyboardSizeForInputMode);
		}
	}

	cls = fn_getClass("UIKeyboardImpl");
	if (cls) {
		void *m = fn_getCM(cls, fn_sel("defaultSizeForInterfaceOrientation:"));
		if (m) {
			g_cls_UIScreen = fn_getClass("UIScreen");
			g_sel_mainScreen = fn_sel("mainScreen");
			g_sel_bounds = fn_sel("bounds");
			g_orig_kbDefSize = (kbDefSize_imp_t)fn_getIMP(m);
			fn_setIMP(m, (void *)odin_defaultSizeForInterfaceOrientation);
		}
	}

	/* Fix 2: Break UISystemKeyboardDockController <-> AssistantServices Dictation 100% CPU loop */
	cls = fn_getClass("UIKeyboardInputMode");
	if (cls) {
		void *m = fn_getIM(cls, fn_sel("dictationLanguage"));
		if (m) fn_setIMP(m, (void *)odin_return_nil);
	}

	cls = fn_getClass("UIKeyboardInputModeController");
	if (cls) {
		void *m = fn_getIM(cls, fn_sel("isDictationLanguageEnabled:"));
		if (m) fn_setIMP(m, (void *)odin_return_false1);
		m = fn_getIM(cls, fn_sel("updateEnabledDictationAndSLSLanguagesWithCompletionBlock:"));
		if (m) fn_setIMP(m, (void *)odin_return_void1);
		m = fn_getCM(cls, fn_sel("shouldShowDictationMic"));
		if (m) fn_setIMP(m, (void *)odin_return_false0);
	}

	cls = fn_getClass("UIDictationController");
	if (cls) {
		void *m = fn_getCM(cls, fn_sel("fetchCurrentInputModeSupportsDictation"));
		if (m) fn_setIMP(m, (void *)odin_return_false0);
		m = fn_getCM(cls, fn_sel("dictationIsFunctional"));
		if (m) fn_setIMP(m, (void *)odin_return_false0);
	}

	g_uikit_hooked = 1;
}

static void
on_image_added(const struct mach_header *mh, intptr_t slide)
{
	(void)mh;
	(void)slide;
	if (!g_uikit_hooked) {
		try_hooks();
	}
}

__attribute__((constructor))
static void
odin_kbfix_init(void)
{
	try_hooks();
	if (!g_uikit_hooked) {
		_dyld_register_func_for_add_image(on_image_added);
	}
}
