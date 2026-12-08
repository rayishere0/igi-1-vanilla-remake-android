/* Android implementation of the platform layer (SDL2).
 *
 * SDL2's Android port owns the window, the OpenGL ES context, the audio
 * device, the activity lifecycle and the input (hardware keyboard,
 * touchscreen, Bluetooth mouse). The game's fixed function desktop GL runs
 * on top of that context through gl4es -- the same role vitaGL plays on
 * the Vita, so the renderer (render_gl.c / render_backend.c) is unchanged
 * except for the touch-button drawing (bk_buttons style 1) and the
 * platform_android_draw_overlays() hook in render_gl.c.
 *
 * Controls:
 *   - Bluetooth / USB keyboard: the shared SDL scancode tables
 *     (platform_common.c), exactly like the desktop build. The Android
 *     BACK key posts one Escape (see handle_key_event).
 *   - Touchscreen: the Android-native touch layer
 *     (shim/src/android_touch.c, proven by
 *     tools/android_touch_harness). SDL finger events feed it directly;
 *     it maps them to game actions with no Vita/button/mouse-emulation
 *     layer in between: on-screen buttons + virtual joystick, a drag
 *     aims (relative mouse look), a tap clicks in the menus; SPLIT mode
 *     (igi.cfg touch_mode=split) makes the left half a virtual movement
 *     stick and the right half the aim pad when the buttons are off.
 *     The joystick floats by default (old-port design; igi.cfg
 *     stick_floating=0 for the fixed circle): a touch near its rest spot
 *     or in the left 42% below 30% height anchors it where the thumb
 *     lands, and the ring is drawn there.
 *     This file only adapts: it builds one AtFrame per pump (button
 *     rects, live menu widgets, game cursor) and applies the AtOut
 *     events through the game's own sinks.
 *   - Bluetooth / USB mouse: relative motion and buttons, like the desktop.
 *
 * On-screen buttons: Ray's previous completed IGI 1 project's controls
 * (old C#/.NET port design, transferred as logic/layout only -- see the
 * button table below for the anchored design-unit layout): right Fire
 * (drag aims) + left Fire (fire only), Aim/Scope, Reload, Jump, Crouch
 * (toggle), Peek, ZoomIn/Out, Weapon + PrevWeapon, Use, Binoculars,
 * Sprint, floating stick (green ring + grey knob, no figure), and Ray's
 * plain-text "Menu" / "Map" (no disc, no icon, no door button).
 * Cutscenes use the old port's hold-anywhere skip: any finger held for
 * 0.9 s fills the bottom-right "HOLD TO SKIP" ring, then Escape is sent;
 * releasing early drains the ring, and a tap never skips. Round buttons are dark translucent discs with a thin outline
 * and a solid icon (bk_buttons style 1), at the old port's radii
 * (Fire 80 / left Fire 68 / button 62 / small 50 / corner 36 design
 * units on a 1920x1080 reference), hit-tested at 1.15x radius.
 * Customise Controls (drag / pinch 0.4-2.5x / hide / global opacity)
 * and touch sensitivity/opacity settings follow the old design too.
 *
 * The buttons drive the game's own actions through igi_button_action()
 * (runtime/src/igi_controls.c, old-port action names): Fire / Aim /
 * Use / Peek / Zoom HOLD; Reload / Jump / Weapon / PrevWeapon / Map /
 * Binoculars / Sprint TAP (~100 ms hold so the 30 Hz tick sees the
 * key); Crouch latches. Fire and Aim fall back to the real mouse
 * buttons (left / right) when the player has no keyboard key bound for
 * the action, decided per press from igi_action_key. A finger dragging
 * on the RIGHT Fire keeps firing AND aims; the left Fire never aims.
 *
 * Menus: raw touches, no cursor steering. A tap is converted through
 * to_game() -- render_backend_menu_transform(), the SAME transform the
 * backend draws the menu with, so drawing and hit-testing cannot drift
 * -- then the touch layer focuses + activates the widget under it
 * (exact containment + 8px margin, nothing wider: a tap on the side bars
 * outside the menu rect activates nothing). A tap hitting no widget does
 * NOTHING. A steered real click survives only where the game demands
 * one: dialog buttons (which ignore the -7 activate) and the map
 * computer (a relative trackpad, not an absolute pointer).
 *
 * Cursor: SDL_ShowCursor(SDL_DISABLE) hides the host cursor. The game's
 * OWN cursor sprite is NOT suppressed by the render backend (there is no
 * backend suppression -- the old comment claiming one was stale and has
 * been corrected), so it stays visible in the menus; no platform-side
 * suppression hack is invented here.
 *
 * Suspend / resume: on SDL_APP_WILLENTERBACKGROUND the audio is paused,
 * gameplay auto-pauses (Escape held until foreground), and the game loop
 * parks at the input checkpoint; on SDL_APP_DIDENTERFOREGROUND it resumes
 * into the pause menu. */
#if defined(__ANDROID__)
#include "platform.h"
#include "android_customize.h"
#include "android_settings.h"
#include "android_touch.h"
#include "bench.h"
#include "igi_controls.h"
#include "igi_fixes.h"
#include "pad_input.h"
#include <GL/gl.h>
#include "render_backend.h"
#include "runtime.h"

#include <SDL.h>
#include <math.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static SDL_Window *window;
static SDL_GLContext gl;
static int mode_w = 640, mode_h = 480;
static int window_shown;
static int gl_ready;

/* Forward declarations for functions defined in later sections of this file. */
static void mouse_motion(int32_t mx, int32_t my);

/* ---- suspend / resume --------------------------------------------------- */

static _Atomic int g_suspended;   /* 1 while the app is backgrounded */
static int autopause_escape_held; /* auto-pause Escape held while suspended */

static void android_power_checkpoint(void)
{
    /* Park the game loop while suspended (no new GPU work is queued) and
     * keep pumping SDL events so the resume is seen. Mirrors the Vita's
     * vita_power_checkpoint. */
    while (atomic_load(&g_suspended)) {
        SDL_Event e;
        if (SDL_WaitEventTimeout(&e, 50)) {
            if (e.type == SDL_APP_DIDENTERFOREGROUND) {
                atomic_store(&g_suspended, 0);
                dsound_audio_pause(0);
                if (autopause_escape_held) {
                    autopause_escape_held = 0;
                    pad_key(0x01u /* DIK_ESCAPE */, 0);
                }
                rt_log("android: resume -- continuing");
            } else if (e.type == SDL_APP_TERMINATING) {
                platform_shutdown();
                exit(0);
            }
        }
    }
}

/* ---- settings ----------------------------------------------------------- */

static int front_touch_on = 1;
static int touch_mode = PAD_TOUCH_DRAG;
/* The visible on-screen buttons (drawn by the game's own HUD).
 * On by default (igi.cfg onscreen_buttons=0 turns them off); the layout,
 * drawing (bk_buttons style 1) and hit-testing are the "on-screen touch
 * buttons" section below.
 *
 * TOUCH-CONTROL DESIGN: the old port's layout/feel (see the file
 * header and the button table), with Ray's later choices preserved:
 * plain-text "Menu"/"Map", no door-and-arrow button, joystick green
 * ring + grey knob with no figure in it. Do NOT reuse the Vita's
 * button look (semi-transparent rounded rects with a one-letter label).
 */
static int onscreen_buttons_on;
/* Floating stick (default on, igi.cfg stick_floating=0 for the fixed
 * circle): a touch in the stick zone anchors it where the thumb lands.
 * The anchor + active flag come from the touch layer's AtOut each pump
 * (at_apply); the ring is drawn at the anchor while active, and not at
 * all while idle. */
static int stick_floating_on;
static float touch_sensitivity = 1.0f;  /* igi.cfg touch_sensitivity 0.2..3.0 */
static float android_stick_fx, android_stick_fy;   /* floating stick anchor, drawable px */
static int android_stick_floating_active;          /* a floating stick is currently held */

/* (Re-)read the settings and apply them to the input state. */
static void platform_android_apply_settings(void)
{
    android_settings_init();
    front_touch_on = android_settings_front_touch();
    touch_mode = android_settings_touch_mode();
    onscreen_buttons_on = android_settings_onscreen_buttons();
    stick_floating_on = android_settings_stick_floating();
    touch_sensitivity = android_settings_touch_sensitivity();
    android_customize_load();   /* controls_layout.cfg overrides, if saved */
    rt_log("android: touch %s, mode %s, on-screen buttons %s, floating stick %s, "
           "touch sensitivity %.2f, touch opacity %.2f",
           front_touch_on ? "on" : "off", touch_mode == PAD_TOUCH_SPLIT ? "split" : "drag",
           onscreen_buttons_on ? "on" : "off", stick_floating_on ? "on" : "off",
           (double)touch_sensitivity, (double)android_customize_opacity());
}

/* ---- window / GL -------------------------------------------------------- */

void platform_init(void)
{
    /* Touch is handled by the finger system (front_touch) directly. SDL's
     * default touch-to-mouse emulation would also turn every finger-down
     * into a synthetic left-mouse click -- which fires the gun in gameplay
     * -- and every drag into synthetic mouse motion, which double-counts
     * the look. A real Bluetooth/USB mouse still sends its own button and
     * motion events; only the touch synthesis is off. */
    SDL_SetHint(SDL_HINT_TOUCH_MOUSE_EVENTS, "0");
    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_AUDIO | SDL_INIT_EVENTS | SDL_INIT_TIMER) != 0)
        rt_fatal(NULL, "SDL_Init: %s", SDL_GetError());
    platform_android_apply_settings();
    /* The first-run check (main.c already verified pc/IGI.exe exists before
     * the game loads); log where the game data lives so a missing-file report
     * names the path. */
    const char *root = android_storage_path();
    rt_log("android: game data at %s/pc", root ? root : "(unknown)");
}

void platform_create_window(int w, int h, const char *title)
{
    (void)title;
    if (window)
        return;
    /* Use Android's desktop mode rather than the current SDL display mode.
     * The latter can report the game's old 640x480 mode on Android, which
     * creates a 4:3 fullscreen surface and makes Android pillarbox the whole
     * activity on wide phones. */
    SDL_DisplayMode dm;
    if (SDL_GetDesktopDisplayMode(0, &dm) != 0) {
        dm.w = w;
        dm.h = h;
    }
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_ES);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 2);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 0);
    SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
    window = SDL_CreateWindow("Project IGI", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED, dm.w, dm.h,
                              SDL_WINDOW_OPENGL | SDL_WINDOW_FULLSCREEN_DESKTOP | SDL_WINDOW_ALLOW_HIGHDPI);
    if (!window)
        rt_fatal(NULL, "SDL_CreateWindow: %s", SDL_GetError());
    int ww = 0, wh = 0, dw = 0, dh = 0;
    SDL_GetWindowSize(window, &ww, &wh);
    SDL_GL_GetDrawableSize(window, &dw, &dh);
    rt_log("android: desktop mode %dx%d, window %dx%d, drawable %dx%d", dm.w, dm.h, ww, wh, dw, dh);
    mode_w = w;
    mode_h = h;
}

void platform_show_window(int show)
{
    if (!window || show == window_shown)
        return;
    window_shown = show;
    if (show)
        SDL_ShowWindow(window);
    else
        SDL_HideWindow(window);
}

void platform_set_title(const char *title)
{
    if (window)
        SDL_SetWindowTitle(window, title);
}

void platform_set_video_mode(int w, int h)
{
    if (!window)
        platform_create_window(w, h, "Project IGI");
    if (w != mode_w || h != mode_h) {
        mode_w = w;
        mode_h = h;
    }
    if (!gl) {
        gl = SDL_GL_CreateContext(window);
        if (!gl)
            rt_fatal(NULL, "SDL_GL_CreateContext: %s", SDL_GetError());
        /* gl4es provides desktop GL on this GLES context; it initialises on
         * the first GL call, which happens after platform_gl_init makes the
         * context current on the render thread. */
        gl_ready = 1;
    }
    platform_show_window(1);
}

void platform_get_video_mode(int *w, int *h)
{
    *w = mode_w;
    *h = mode_h;
}

void platform_get_drawable_size(int *w, int *h)
{
    if (window)
        SDL_GL_GetDrawableSize(window, w, h);
    else {
        *w = mode_w;
        *h = mode_h;
    }
}

void platform_swap(void)
{
    if (window)
        SDL_GL_SwapWindow(window);
}

void platform_gl_init(void)
{
    if (window && gl && SDL_GL_MakeCurrent(window, gl) != 0)
        rt_fatal(NULL, "SDL_GL_MakeCurrent: %s", SDL_GetError());
}

void platform_gl_release(void)
{
    if (window)
        SDL_GL_MakeCurrent(window, NULL);
}

void platform_service_main(void)
{
    /* No main-thread servicing needed on Android (unlike macOS). */
}

void platform_shutdown(void)
{
    render_shutdown();
    SDL_Quit();
}

void platform_show_cursor(int show)
{
    /* The SDL (host) cursor is never enabled on Android: there is no mouse
     * pointer to show on a touch-only phone. NOTE (corrected 2026-12-06):
     * the game's OWN cursor sprite is NOT suppressed by the render backend
     * -- no backend suppression exists -- so the in-menu cursor sprite
     * stays visible; its position is still tracked for hit-testing and
     * the D-pad highlight. No platform-side suppression is invented here;
     * hiding the sprite, if Ray wants it, is a backend change. */
    (void)show;
    SDL_ShowCursor(SDL_DISABLE);
}

static int mouse_capture_wanted;

void platform_capture_mouse(int on)
{
    mouse_capture_wanted = on;
    if (!window)
        return;
    /* Relative mouse mode (a Bluetooth / USB mouse); harmless on touch-only. */
    SDL_SetWindowGrab(window, on ? SDL_TRUE : SDL_FALSE);
    SDL_SetRelativeMouseMode(on ? SDL_TRUE : SDL_FALSE);
}

/* ---- mouse -------------------------------------------------------------- */

/* Drawable pixels -> the game's logical menu coordinates, through the SAME
 * transform the backend draws the menu with (render_backend_menu_transform:
 * screen = game * scale + offset, uniform scale, both spaces y down).
 * The inverse is game = (screen - offset) / scale, clamped to the game
 * rect (mode_w x mode_h, the render target, 640x480). Before the first
 * frame the transform is the identity (scale 1, offsets 0). Because the
 * hit test uses this transform, a tap can only land inside the menu rect
 * the backend drew -- taps on the side bars outside it activate nothing,
 * and drawing and hit-testing cannot drift apart. */
static void to_game(int dx, int dy, int32_t *gx, int32_t *gy)
{
    float sx, sy, ox, oy;
    render_backend_menu_transform(&sx, &sy, &ox, &oy);
    if (sx <= 0.0f)
        sx = 1.0f;
    if (sy <= 0.0f)
        sy = sx;
    int x = (int)(((float)dx - ox) / sx);
    int y = (int)(((float)dy - oy) / sy);
    *gx = x < 0 ? 0 : x >= mode_w ? mode_w - 1 : x;
    *gy = y < 0 ? 0 : y >= mode_h ? mode_h - 1 : y;
}

static void post_mouse_move(void)
{
    user32_post_message(0x0200, 0, ((uint32_t)g_mouse.y << 16) | ((uint32_t)g_mouse.x & 0xFFFFu));
}

/* SDL mouse events use window coordinates, while finger events above are
 * normalized to the drawable. Convert mice to the same drawable space before
 * applying the viewport/UI transform (important on HiDPI Android). */
static void mouse_to_drawable(int wx, int wy, int *dx, int *dy)
{
    int ww = 0, wh = 0, dw = 0, dh = 0;
    if (window)
        SDL_GetWindowSize(window, &ww, &wh);
    platform_get_drawable_size(&dw, &dh);
    if (ww <= 0 || wh <= 0) {
        *dx = wx;
        *dy = wy;
        return;
    }
    *dx = (int)((int64_t)wx * dw / ww);
    *dy = (int)((int64_t)wy * dh / wh);
}

/* Relative mouse motion (looking), the cursor kept on the screen. */
static void mouse_motion(int32_t mx, int32_t my)
{
    if (!mx && !my)
        return;
    g_mouse.dx += mx;
    g_mouse.dy += my;
    g_mouse.x += mx;
    g_mouse.y += my;
    if (g_mouse.x < 0) g_mouse.x = 0;
    if (g_mouse.y < 0) g_mouse.y = 0;
    if (g_mouse.x >= mode_w) g_mouse.x = mode_w - 1;
    if (g_mouse.y >= mode_h) g_mouse.y = mode_h - 1;
    post_mouse_move();
}

/* ---- on-screen touch buttons --------------------------------------------
 * The old port's controls (see the file header).
 * The platform builds the layout (drawable pixels) from one anchored
 * design-unit table, submits it once per presented frame with
 * render_onscreen_buttons (drawn over the HUD by the renderer, bk_buttons
 * style 1: thin white circle outlines + line icons, plain white text, no
 * fill, no background, no glow), and hit-tests the same rects in the touch
 * code.
 *
 * The buttons drive the game's own actions through igi_button_action()
 * (runtime/src/igi_controls.c, OpenIGI defaults -- see the file header).
 * There is NO pad-control key table in this file: no button goes through
 * a pad control, and nothing here adds, replaces or rewrites bindings.
 * HOLD vs TAP is this file's job (see android_button_set):
 *   HOLD: the action is held while the finger is down (both Fires, Aim,
 *     Use -- timed interactions cancel on release -- Peek, ZoomIn/Out,
 *     Menu; the joystick has no action).
 *   TAP: one ~100 ms press per fresh finger-down (Reload, Jump, Weapon,
 *     PrevWeapon, Map, Binoculars, Sprint). The key is held for ~100 ms so the game's
 *     30 Hz tick sees it (OpenIGI GamepadEdgeHoldMilliseconds); the
 *     release is done by android_tap_tick() in front_touch(), even if the
 *     finger already lifted, and a finger held past the deadline does NOT
 *     re-press (the game toggles Sprint/Map on the press, so a hold must
 *     not repeat).
 *
 * SPRINT and PrevWeapon are the mappings NOT in the old port's touch set
 * (its TouchButton enum has no Sprint); they are kept from this port's
 * existing set. Left Fire, Peek, ZoomIn and ZoomOut are the old port's
 * buttons, restored here (Ray: apply the old project's controls).
 *
 * FIRE / AIM mouse fallback (see android_button_drive): a fresh retail
 * config binds Fire and AlternateFire to mouse buttons only, so they have
 * no keyboard key and igi_action_press would do nothing. When
 * igi_action_key resolves no key for the action, the button drives the
 * real mouse button instead (pad_mouse_button: left = Fire, right = Aim).
 * Decided per press from the resolved key -- never from an assumed
 * binding-table device value -- and the chosen path is remembered until
 * release so a press/release pair can never split across paths. */

#define DIK_ESCAPE 0x01u      /* DirectInput code for Escape */
#define TAP_HOLD_MS 100u     /* TAP buttons: hold the synthetic key ~100 ms */

enum AndroidButtonId {
    AB_MENU, AB_MAP, AB_STICK, AB_FIRE, AB_AIM, AB_SPRINT, AB_JUMP, AB_RELOAD, AB_USE, AB_WEAPON, AB_CROUCH,
    AB_PREV, AB_BINO,
    AB_FIRE_LEFT, AB_PEEK, AB_ZOOM_IN, AB_ZOOM_OUT,
    AB_COUNT
};
/* Saved controls_layout.cfg entries are matched by name, so removing the
 * old tap-Skip button does not disturb the rest of a saved layout (a stale
 * SKIP line is ignored). AB_COUNT (17) is bounded by BUTTONS_MAX /
 * AT_MAX_BUTTONS / CUST_MAX_BUTTONS. */
enum AndroidButtonKind { ABK_ACTION, ABK_KEY, ABK_STICK };
/* Where a button anchors, in old-port design units (1920x1080 reference,
 * scaled by drawable height / 1080 -- a fixed physical size that does not
 * grow with the menu UI, anchored to the screen edges). */
enum AndroidButtonAnchor { ABA_TL, ABA_TR, ABA_BL, ABA_BR, ABA_BC };
typedef struct AndroidButtonDef {
    uint8_t icon;       /* AND_ICON_* (render_backend.h), 0 = text only */
    uint8_t pill;       /* text in a thin outline; 0 = bare text ("Menu") */
    uint8_t ring;       /* draw the thin circle outline around the icon */
    const char *text;   /* "Menu", or NULL for icon buttons */
    const char *label;  /* customise-mode label under the element */
    uint8_t anchor;     /* ABA_* */
    float dx, dy;       /* centre offset in design units from the anchored
                           edge (BC: dx from screen centre, dy from bottom) */
    float d;            /* diameter in design units (0 = text-sized):
                           Fire 160, left Fire 136, button 124, small 100,
                           corner 72, stick 240 (reach 120) -- the old
                           port's radii 80/68/62/50/36 doubled */
    int kind;           /* ABK_ACTION / ABK_KEY / ABK_STICK */
    IgiButtonAction action;   /* ABK_ACTION: the game action (igi_controls.h) */
    int mouse_button;   /* ABK_ACTION, Fire/Aim only: pad_mouse_button button when the action
                           has no keyboard key (-1 = keyboard only, never a mouse button) */
    int tap;            /* ABK_ACTION: 1 = TAP (~100 ms per fresh press), 0 = HOLD */
    int toggle;         /* ABK_ACTION: 1 = LATCH -- each fresh tap flips the held
                           state and it stays until the next tap (Crouch) */
    uint8_t dik;        /* ABK_KEY: the DirectInput code (Escape) */
    const char *name;   /* save-file name for controls_layout.cfg */
} AndroidButtonDef;
/* Layout: the old port's TouchControls layout (design units, anchored):
 *   right cluster  Fire (300,230) r80 aims while dragged; Scope/Aim
 *     (470,400) r62; Reload (505,190) r62; Jump (300,430) r62;
 *     Crouch (110,170) r50; Peek (110,315) r50; ZoomOut (110,495) r36;
 *     ZoomIn (110,600) r36 -- offsets from the right/bottom edges.
 *   left           stick rest (250,230) reach 120; left Fire (250,540)
 *     r68, fire-only. Sprint (kept from this port, not old-port) sits
 *     clear of the cluster at (660,520) r50.
 *   bottom centre  Weapon (0,90) r62, Use (0,250) r50; PrevWeapon
 *     (kept) at (-170,90) r36 beside Weapon.
 *   top-right      corner row y=80: Binoculars r36 at right-offset 370,
 *     then Ray's plain-text "Map" (230) and "Menu" (90) -- text, no
 *     disc, no icon (his later choice, overriding the old corner icons).
 *     There is no Skip button: cutscene skipping is hold-anywhere.
 * A saved custom layout (controls_layout.cfg) overrides centre/diameter
 * per button in android_buttons_layout(); without one these defaults
 * stand. Layout, hit-testing (1.15x radius) and drawing all read the
 * same rects, so they cannot drift apart. */
static const AndroidButtonDef android_buttons[AB_COUNT] = {
    /* icon               pill ring text    label       anchor  dx      dy     d     kind        action                  mouse tap tog dik         name */
    { AND_ICON_NONE,     0, 0, "Menu",  "MENU",     ABA_TR,  90.0f,  70.0f,   0.0f, ABK_KEY,    0,                      -1,   0, 0, DIK_ESCAPE, "MENU" },
    { AND_ICON_NONE,     0, 0, "Map",   "MAP",      ABA_TR, 230.0f,  70.0f,   0.0f, ABK_ACTION, IGI_BUTTON_MAP,         -1,   1, 0, 0,          "MAP" },
    { AND_ICON_STICK,    0, 0, NULL,    "JOYSTICK", ABA_BL, 250.0f, 230.0f, 240.0f, ABK_STICK,  0,                      -1,   0, 0, 0,          "STICK" },
    { AND_ICON_BULLET,   0, 1, NULL,    "FIRE / AIM", ABA_BR, 300.0f, 230.0f, 160.0f, ABK_ACTION, IGI_BUTTON_FIRE,       0,   0, 0, 0,          "FIRE" },
    { AND_ICON_CROSSHAIR,0, 1, NULL,    "AIM",      ABA_BR, 470.0f, 400.0f, 124.0f, ABK_ACTION, IGI_BUTTON_AIM,         1,   0, 0, 0,          "AIM" },
    { AND_ICON_RUN,      0, 1, NULL,    "SPRINT",   ABA_BR, 660.0f, 520.0f, 100.0f, ABK_ACTION, IGI_BUTTON_SPRINT,      -1,  1, 0, 0,          "SPRINT" },
    { AND_ICON_JUMP,     0, 1, NULL,    "JUMP",     ABA_BR, 300.0f, 430.0f, 124.0f, ABK_ACTION, IGI_BUTTON_JUMP,        -1,  1, 0, 0,          "JUMP" },
    { AND_ICON_RELOAD,   0, 1, NULL,    "RELOAD",   ABA_BR, 505.0f, 190.0f, 124.0f, ABK_ACTION, IGI_BUTTON_RELOAD,      -1,  1, 0, 0,          "RELOAD" },
    { AND_ICON_USE,      0, 1, NULL,    "USE",      ABA_BC,   0.0f, 250.0f, 100.0f, ABK_ACTION, IGI_BUTTON_USE,         -1,  0, 0, 0,          "USE" },
    { AND_ICON_NEXT,     0, 1, NULL,    "WEAPON",   ABA_BC,   0.0f,  90.0f, 124.0f, ABK_ACTION, IGI_BUTTON_WEAPON,      -1,  1, 0, 0,          "WEAPON" },
    { AND_ICON_CROUCH,   0, 1, NULL,    "CROUCH",   ABA_BR, 110.0f, 170.0f, 100.0f, ABK_ACTION, IGI_BUTTON_CROUCH,      -1,  0, 1, 0,          "CROUCH" },
    { AND_ICON_PREV,     0, 1, NULL,    "PREV",     ABA_BC,-170.0f,  90.0f,  72.0f, ABK_ACTION, IGI_BUTTON_PREV_WEAPON, -1,  1, 0, 0,          "PREV" },
    { AND_ICON_GOGGLES,  0, 1, NULL,    "BINOCULARS", ABA_TR, 370.0f, 80.0f,  72.0f, ABK_ACTION, IGI_BUTTON_BINOCULARS,  -1,  1, 0, 0,          "BINO" },
    { AND_ICON_BULLET,   0, 1, NULL,    "FIRE L",   ABA_BL, 250.0f, 540.0f, 136.0f, ABK_ACTION, IGI_BUTTON_FIRE,         0,   0, 0, 0,          "FIRE_LEFT" },
    { AND_ICON_PEEK,     0, 1, NULL,    "PEEK",     ABA_BR, 110.0f, 315.0f, 100.0f, ABK_ACTION, IGI_BUTTON_PEEK,        -1,  0, 0, 0,          "PEEK" },
    { AND_ICON_ZOOM_IN,  0, 1, NULL,    "ZOOM +",   ABA_BR, 110.0f, 600.0f,  72.0f, ABK_ACTION, IGI_BUTTON_ZOOM_IN,     -1,  0, 0, 0,          "ZOOM_IN" },
    { AND_ICON_ZOOM_OUT, 0, 1, NULL,    "ZOOM -",   ABA_BR, 110.0f, 495.0f,  72.0f, ABK_ACTION, IGI_BUTTON_ZOOM_OUT,    -1,  0, 0, 0,          "ZOOM_OUT" },
};

/* Button-table accessors for the customise module (android_customize.h):
 * the table lives here, so names, defaults and rects are answered here. */
int android_button_count(void)
{
    return AB_COUNT;
}

const char *android_button_name(int id)
{
    if (id < 0 || id >= AB_COUNT)
        return NULL;
    return android_buttons[id].name;
}

int android_button_id_by_name(const char *name)
{
    if (!name)
        return -1;
    for (int i = 0; i < AB_COUNT; i++)
        if (android_buttons[i].name && strcmp(name, android_buttons[i].name) == 0)
            return i;
    return -1;
}

/* Default centre (drawable px) + diameter (fraction of drawable height)
 * for a button, from its anchored design-unit offsets. Design units are
 * the old port's 1920x1080 reference, scaled by height only, so buttons
 * keep a fixed physical size on any aspect and stay anchored to their
 * edge. Text buttons report d = 0. */
static void android_button_default_px(int id, int dw, int dh,
                                      float *cx, float *cy, float *d_frac)
{
    const AndroidButtonDef *d = &android_buttons[id];
    float s = (float)dh / 1080.0f;
    float x, y;
    switch (d->anchor) {
    case ABA_TR: x = (float)dw - d->dx * s; y = d->dy * s; break;
    case ABA_BL: x = d->dx * s;             y = (float)dh - d->dy * s; break;
    case ABA_BR: x = (float)dw - d->dx * s; y = (float)dh - d->dy * s; break;
    case ABA_BC: x = (float)dw * 0.5f + d->dx * s; y = (float)dh - d->dy * s; break;
    case ABA_TL: default: x = d->dx * s;    y = d->dy * s; break;
    }
    if (cx) *cx = x;
    if (cy) *cy = y;
    if (d_frac) *d_frac = d->d / 1080.0f;
}

void android_button_default(int id, float *cx, float *cy, float *d)
{
    if (id < 0 || id >= AB_COUNT)
        return;
    int dw, dh;
    platform_get_drawable_size(&dw, &dh);
    if (dw <= 0 || dh <= 0) {
        dw = 1920;
        dh = 1080;
    }
    float px_, py_;
    android_button_default_px(id, dw, dh, &px_, &py_, d);
    if (cx)
        *cx = px_ / (float)dw;
    if (cy)
        *cy = py_ / (float)dh;
}

typedef struct AndroidButtonRect {
    float x, y, w, h;   /* drawable pixels (hit rect; also what bk_buttons draws) */
    float cx, cy;       /* centre, drawable pixels */
} AndroidButtonRect;
static AndroidButtonRect android_rects[AB_COUNT];
static uint8_t android_btn_held[AB_COUNT];   /* the button is currently driven down */
static uint8_t android_btn_want[AB_COUNT];   /* a finger is on the button this frame */
static uint8_t android_btn_via_mouse[AB_COUNT];  /* this press drives mouse/wheel, not key */
static uint8_t android_btn_mouse_plus1[AB_COUNT]; /* active pad_mouse_button + 1, 0 = none/wheel */
static uint8_t tap_pending[AB_COUNT];        /* a TAP release is due (deadline below) */
static uint32_t tap_deadline_ms[AB_COUNT];
static int android_stick_finger = -1;          /* finger id driving the joystick */
static float android_stick_kx, android_stick_ky;   /* joystick knob offset from centre, px */

/* Fill android_rects from the table for the current drawable. Cheap; called
 * once per frame and once per input pump so the two always agree. */
static void android_buttons_layout(void)
{
    int dw, dh;
    platform_get_drawable_size(&dw, &dh);
    if (dw <= 0 || dh <= 0) {
        dw = 640;
        dh = 480;
    }
    float px = (float)dh / 181.0f;   /* same glyph scale as bk_buttons */
    for (int i = 0; i < AB_COUNT; i++) {
        const AndroidButtonDef *d = &android_buttons[i];
        float cx, cy, dd;
        android_button_default_px(i, dw, dh, &cx, &cy, &dd);
        float text_scale = 1.0f;
        /* A saved custom layout (controls_layout.cfg) overrides the
         * anchored defaults: normalized centre + diameter fraction
         * (text buttons store a size scale in the diameter column). */
        float ocx, ocy, od;
        if (android_customize_override(i, &ocx, &ocy, &od, NULL)) {
            cx = ocx * (float)dw;
            cy = ocy * (float)dh;
            if (d->d > 0.0f && od > 0.0f)
                dd = od;
            else if (d->d <= 0.0f && od > 0.0f)
                text_scale = od;
        }
        float w, h;
        if (dd > 0.0f) {
            w = h = dd * (float)dh;
        } else {
            /* Text button: the rect is the text plus padding (the hit
             * area; the text is centred in it). Plain text, no disc. */
            float tw = ((float)strlen(d->text) * 4.0f - 1.0f) * px;
            float pad = 2.0f * px;
            w = (tw + 2.0f * pad) * text_scale;
            h = (5.0f * px + 2.0f * pad) * text_scale;
        }
        android_rects[i].x = cx - w * 0.5f;
        android_rects[i].y = cy - h * 0.5f;
        android_rects[i].w = w;
        android_rects[i].h = h;
        android_rects[i].cx = cx;
        android_rects[i].cy = cy;
    }
}

/* The button's currently laid-out rect (drawable pixels), for the customise
 * module's hit-testing and clamping. Recomputes the layout first, so the
 * rect is current even mid-drag. */
int android_button_rect(int id, float *x, float *y, float *w, float *h)
{
    if (id < 0 || id >= AB_COUNT)
        return 0;
    android_buttons_layout();
    if (x)
        *x = android_rects[id].x;
    if (y)
        *y = android_rects[id].y;
    if (w)
        *w = android_rects[id].w;
    if (h)
        *h = android_rects[id].h;
    return 1;
}

/* 1 when this button is in the currently visible set. The single source of
 * truth, used by both the drawing and the hit-testing, so a button can never
 * be drawn but untappable or tappable but invisible. No buttons while an
 * in-engine cutscene is playing (igi_ui_state() == WINDOW_STATE_CUTSCENE,
 * state 16 -- hold-anywhere skip owns the screen); Map only while the map
 * computer is up; the full set in gameplay, except the contextual hides
 * below (RELOAD without a magazine, AIM without a sight -- a query that
 * cannot determine the weapon leaves the button visible; ZoomIn/Out stay
 * always-visible small buttons, as no reliable optic-zoomed query exists)
 * and player-hidden elements; nothing in the menus. */
static int android_button_visible(int id)
{
    /* Customise mode shows every button, so each one can be grabbed. */
    if (android_customize_active())
        return 1;   /* every element, hidden ones dimmed, so all can be arranged */
    if (android_customize_hidden(id))
        return 0;   /* player-hidden element (customiser HIDE) */
    if (id == AB_STICK && stick_floating_on && !android_stick_floating_active)
        return 0;
    if (igi_ui_state() == WINDOW_STATE_CUTSCENE)
        return 0;   /* hold-anywhere skip prompt only, no buttons */
    if (igi_computer_active())
        return id == AB_MAP;   /* map computer: Map only (tap to close) */
    int32_t mcx, mcy;
    if (igi_menu_cursor(&mcx, &mcy))
        return 0;
    if (pad_in_gameplay()) {
        if (id == AB_RELOAD && igi_current_weapon_has_magazine() == 0)
            return 0;
        if (id == AB_AIM && igi_current_weapon_has_sight() == 0)
            return 0;
        return 1;
    }
    return 0;
}

/* Fallback bits verified from retail ACTION_TABLE for actions frequently
 * queried before profile tables finish binding resolution. */
static uint32_t fallback_action_bit(IgiButtonAction action)
{
    /* Bits established in igi_controls.c's pad_defaults table. Only used
     * when the old-port action NAME does not resolve in the live action
     * table (logged once in android_button_drive). */
    switch (action) {
    case IGI_BUTTON_WEAPON:      return 0x00002000u;
    case IGI_BUTTON_PREV_WEAPON: return 0x00080000u;
    case IGI_BUTTON_BINOCULARS:  return 0x00010000u;
    case IGI_BUTTON_PEEK:        return 0x00008000u;
    case IGI_BUTTON_ZOOM_IN:     return 0x00100000u;
    case IGI_BUTTON_ZOOM_OUT:    return 0x00200000u;
    default:                     return 0;
    }
}

/* Drive one button's action down (down = 1) or up (down = 0). On press we
 * pick keyboard vs mouse button/wheel and latch that path in
 * android_btn_via_mouse[id] + android_btn_mouse_plus1[id] until release. */
/* HOLD actions shared by two buttons (Fire: right + left) are
 * refcounted, so releasing one thumb never stops the other firing. */
static int android_action_hold[IGI_BUTTON_COUNT];
static int android_action_driver[IGI_BUTTON_COUNT] = {
    -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1 };

static void android_button_drive(int id, int down)
{
    const AndroidButtonDef *d = &android_buttons[id];
    switch (d->kind) {
    case ABK_ACTION: {
        if (!d->tap && !d->toggle) {
            if (down) {
                if (++android_action_hold[d->action] > 1)
                    return;   /* already driven by the other button */
                android_action_driver[d->action] = id;
            } else {
                if (android_action_hold[d->action] > 0 &&
                    --android_action_hold[d->action] > 0)
                    return;   /* still held by the other button */
                /* Final release: drive it through the path the FIRST
                 * press took (mouse vs key), whichever thumb lifted
                 * last -- otherwise a mouse-held Fire could stick. */
                int drv = android_action_driver[d->action];
                if (drv >= 0 && drv != id) {
                    android_btn_via_mouse[id] = android_btn_via_mouse[drv];
                    android_btn_mouse_plus1[id] = android_btn_mouse_plus1[drv];
                    android_btn_via_mouse[drv] = 0;
                    android_btn_mouse_plus1[drv] = 0;
                }
                android_action_driver[d->action] = -1;
            }
        }
        const char *aname = igi_button_action_name(d->action);
        uint32_t bit = aname ? igi_action_bit(aname) : 0;
        if (!bit && fallback_action_bit(d->action)) {
            bit = fallback_action_bit(d->action);
            static uint32_t logged_fallback;
            if (down && !(logged_fallback & bit)) {
                logged_fallback |= bit;
                rt_log("touch: action \"%s\" did not resolve by name, "
                       "using established fallback bit 0x%08X",
                       aname ? aname : "?", bit);
            }
        }
        if (down) {
            igi_controls_dump_once();
            int wheel = 0, mb = -1;
            android_btn_via_mouse[id] = 0;
            android_btn_mouse_plus1[id] = 0;
            if (bit && !igi_action_key(bit) &&
                igi_action_mouse_fallback(bit, &wheel, &mb)) {
                android_btn_via_mouse[id] = 1;
                if (wheel) {
                    g_mouse.dz += wheel;
                    rt_log("touch: %s via wheel delta=%d", d->name ? d->name : "BTN", wheel);
                } else if (mb >= 0) {
                    android_btn_mouse_plus1[id] = (uint8_t)(mb + 1);
                    pad_mouse_button(mb, 1);
                    rt_log("touch: %s via mouse button=%d", d->name ? d->name : "BTN", mb);
                }
                break;
            }
            if (d->mouse_button >= 0 && (!bit || !igi_action_key(bit))) {
                android_btn_via_mouse[id] = 1;
                android_btn_mouse_plus1[id] = (uint8_t)(d->mouse_button + 1);
                pad_mouse_button(d->mouse_button, 1);
                break;
            }
            if (bit && !igi_action_key(bit))
                igi_action_press(bit, 1);
            else
                igi_button_action(d->action, 1);
        } else {
            if (android_btn_via_mouse[id]) {
                if (android_btn_mouse_plus1[id] > 0)
                    pad_mouse_button((int)android_btn_mouse_plus1[id] - 1, 0);
                android_btn_mouse_plus1[id] = 0;
                android_btn_via_mouse[id] = 0;
                break;
            }
            if (bit && !igi_action_key(bit))
                igi_action_press(bit, 0);
            else
                igi_button_action(d->action, 0);
        }
        break;
    }
    case ABK_KEY:
        /* Menu: Escape key. */
        pad_key(d->dik, down);
        break;
    default:   /* ABK_STICK: no press action; the deflection drives movement */
        break;
    }
}

/* Press or release a button (edge-triggered: only on change of finger
 * presence), driving its action. TAP buttons fire once per fresh
 * finger-down and are released by android_tap_tick() after ~100 ms; HOLD
 * buttons follow the finger. */
static void android_button_set(int id, int down)
{
    if (id < 0 || id >= AB_COUNT)
        return;
    const AndroidButtonDef *d = &android_buttons[id];
    int was_want = android_btn_want[id];
    android_btn_want[id] = down ? 1 : 0;
    if (d->toggle) {
        /* Latch: each fresh tap flips the held state, and it stays until
         * the next tap. Crouch is hold-to-crouch in the game (a 100 ms TAP
         * only crouches briefly -- Ray's device test), so the port holds
         * the key down. Finger lift is a no-op; a mode change releases
         * the latch via android_buttons_release_all(). The button renders
         * pressed while latched (android_btn_held). */
        if (down && !was_want) {
            int held = !android_btn_held[id];
            android_btn_held[id] = (uint8_t)held;
            android_button_drive(id, held);
        }
        return;
    }
    if (d->tap) {
        if (down && !was_want) {
            android_btn_held[id] = 1;
            tap_deadline_ms[id] = SDL_GetTicks() + TAP_HOLD_MS;
            tap_pending[id] = 1;
            android_button_drive(id, 1);
        }
        /* The lift is a no-op here: android_tap_tick() releases the key
         * at the deadline even if the finger already lifted, and a finger
         * held past the deadline does not re-press. */
        return;
    }
    if (down == android_btn_held[id])
        return;
    android_btn_held[id] = (uint8_t)down;
    android_button_drive(id, down);
}

/* Release TAP buttons whose ~100 ms hold has expired. Called every pump
 * from front_touch(), before the touch-mode dispatch. */
static void android_tap_tick(void)
{
    uint32_t now = SDL_GetTicks();
    for (int i = 0; i < AB_COUNT; i++) {
        if (!tap_pending[i])
            continue;
        if ((int32_t)(now - tap_deadline_ms[i]) < 0)
            continue;   /* not due yet (signed compare: SDL_GetTicks wraps) */
        tap_pending[i] = 0;
        if (android_btn_held[i]) {
            android_btn_held[i] = 0;
            android_button_drive(i, 0);
        }
    }
}

/* Let go of every button at once (mode change, or the game leaving
 * gameplay). Forces the release even for TAP buttons whose deadline has
 * not passed yet -- a mode change must never leave a key held. */
static void android_buttons_release_all(void)
{
    for (int i = 0; i < AB_COUNT; i++) {
        android_btn_want[i] = 0;
        tap_pending[i] = 0;
        if (android_btn_held[i]) {
            android_btn_held[i] = 0;
            android_button_drive(i, 0);
        }
    }
    android_stick_finger = -1;
    android_stick_kx = android_stick_ky = 0.0f;
    android_stick_fx = android_stick_fy = 0.0f;
    android_stick_floating_active = 0;
}

/* Fill one ButtonsCmd entry from the table + layout + held state. */
static void android_button_to_cmd(int id, OnscreenButton *b)
{
    const AndroidButtonDef *d = &android_buttons[id];
    const AndroidButtonRect *r = &android_rects[id];
    memset(b, 0, sizeof(*b));
    b->x = r->x;
    b->y = r->y;
    b->w = r->w;
    b->h = r->h;
    b->pressed = android_btn_held[id] || android_customize_is_grabbed(id);
    b->lit = (id == AB_USE && igi_usable_nearby() == 1);
    b->style = 1;
    b->icon = d->icon;
    b->pill = d->pill;
    b->ring = d->ring;
    if (d->text)
        strncpy(b->text, d->text, sizeof(b->text) - 1);
    else if (android_customize_active() && d->label)
        /* Customise mode: a label under every element (old port). The
         * renderer draws text under the icon. */
        strncpy(b->text, d->label, sizeof(b->text) - 1);
    /* Effective opacity = global (0.2..1.0, default 0.75) x per-element.
     * Hidden elements draw dimmed in customise mode so they can be found
     * and unhidden; they are not drawn at all in gameplay. */
    float alpha = 1.0f;
    android_customize_override(id, NULL, NULL, NULL, &alpha);
    b->alpha = android_customize_opacity() * alpha;
    if (android_customize_active() && android_customize_hidden(id))
        b->alpha *= 0.25f;
    if (id == AB_STICK) {
        b->kx = android_stick_kx;
        b->ky = android_stick_ky;
        /* Floating stick, active: move the whole button to the anchor --
         * the backend draws the ring at the rect centre and the knob at
         * centre + (kx, ky), so the ring follows the thumb. The rect keeps
         * its laid-out size (the ring radius the touch layer engaged with).
         * Idle, the button is not drawn at all (android_button_visible). */
        if (stick_floating_on && android_stick_floating_active) {
            b->x = android_stick_fx - r->w * 0.5f;
            b->y = android_stick_fy - r->h * 0.5f;
        }
    }
}

/* ---- cutscene hold-to-skip (old-port logic) ------------------------------
 * Any finger held anywhere for 0.9 s fills the bottom-right ring; releasing
 * early drains it at 3x the fill rate (it does not snap back to zero). The
 * prompt shows for 3 s when a cutscene starts and while/just after holding,
 * fading over 0.25 s. Completing the hold sends Escape (the retail break
 * key the old tap-Skip button also sent -- still not device-proven) and
 * keeps it held until the cutscene state ends, as the old port's title
 * player expected. A finger still down after a completed skip cannot skip
 * the next cutscene in the same unbroken cutscene state: it must lift first.
 * There is deliberately no tap-Skip button. */
#define SKIP_HOLD_SECONDS 0.9f
#define SKIP_SHOWN_SECONDS 3.0f
#define SKIP_FADE_SECONDS 0.25f
#define SKIP_DRAIN_RATE 3.0f
static int64_t skip_touch_ids[8];
static int skip_touch_count;
static int skip_was_playing;
static int skip_must_release;
static int skip_breaking;
static int skip_escape_held;
static float skip_progress;
static float skip_opacity;
static float skip_since_active;
static uint32_t skip_last_ms;

static void cutscene_skip_touch_down(int64_t id)
{
    for (int i = 0; i < skip_touch_count; i++)
        if (skip_touch_ids[i] == id)
            return;
    if (skip_touch_count < 8)
        skip_touch_ids[skip_touch_count++] = id;
}

static void cutscene_skip_touch_up(int64_t id)
{
    for (int i = 0; i < skip_touch_count; i++) {
        if (skip_touch_ids[i] == id) {
            skip_touch_ids[i] = skip_touch_ids[--skip_touch_count];
            return;
        }
    }
}

static void cutscene_skip_update(int playing)
{
    uint32_t now = SDL_GetTicks();
    float seconds = skip_last_ms ? (float)(int32_t)(now - skip_last_ms) / 1000.0f : 0.0f;
    skip_last_ms = now;
    if (seconds < 0.0f)
        seconds = 0.0f;
    if (seconds > 0.1f)
        seconds = 0.1f;
    int held = skip_touch_count > 0;
    if (!playing) {
        skip_was_playing = 0;
        skip_breaking = 0;
        skip_progress = 0.0f;
        skip_opacity -= seconds / SKIP_FADE_SECONDS;
        if (skip_opacity < 0.0f)
            skip_opacity = 0.0f;
        skip_must_release = skip_must_release && held;
        if (skip_escape_held) {
            skip_escape_held = 0;
            pad_key(DIK_ESCAPE, 0);
        }
        return;
    }
    if (!skip_was_playing) {
        skip_was_playing = 1;
        skip_since_active = 0.0f;
        skip_must_release = 0;
    }
    skip_must_release = skip_must_release && held;
    int holding = held && !skip_must_release && !skip_breaking;
    skip_since_active = (holding || skip_breaking) ? 0.0f : skip_since_active + seconds;
    skip_opacity += ((skip_since_active < SKIP_SHOWN_SECONDS) ? 1.0f : -1.0f) *
                    seconds / SKIP_FADE_SECONDS;
    if (skip_opacity < 0.0f)
        skip_opacity = 0.0f;
    if (skip_opacity > 1.0f)
        skip_opacity = 1.0f;
    if (skip_breaking)
        return;
    if (holding) {
        skip_progress += seconds / SKIP_HOLD_SECONDS;
        if (skip_progress > 1.0f)
            skip_progress = 1.0f;
    } else {
        skip_progress -= seconds * SKIP_DRAIN_RATE / SKIP_HOLD_SECONDS;
        if (skip_progress < 0.0f)
            skip_progress = 0.0f;
    }
    if (skip_progress >= 1.0f) {
        skip_breaking = 1;
        skip_must_release = 1;
        skip_escape_held = 1;
        pad_key(DIK_ESCAPE, 1);
        rt_log("touch: cutscene hold-to-skip fired (Escape held until cutscene ends)");
    }
}

/* Called once per presented frame (render_gl.c, next to the Vita's hook):
 * submit this frame's buttons to the renderer. Map only while the map
 * computer is up (so it can be tapped to close it), the hold-to-skip prompt
 * in a cutscene, the full set in gameplay, nothing in the menus. */
void platform_android_draw_overlays(void)
{
    /* Customise mode draws the buttons even when they are turned off, so
     * the layout can be arranged before it is switched back on. The skip
     * prompt draws even with buttons off: hold-anywhere is the cutscene
     * control, not an on-screen button. */
    if (!onscreen_buttons_on && !android_customize_active() && skip_opacity <= 0.0f)
        return;
    ButtonsCmd c;
    memset(&c, 0, sizeof(c));
    if (onscreen_buttons_on || android_customize_active()) {
        android_buttons_layout();
        for (int i = 0; i < AB_COUNT && c.n < BUTTONS_MAX; i++) {
            if (!android_button_visible(i))
                continue;
            android_button_to_cmd(i, &c.b[c.n]);
            c.n++;
        }
    }
    if (android_customize_active()) {
        int dw, dh;
        platform_get_drawable_size(&dw, &dh);
        for (int k = 0; k < ANDROID_CUSTOMIZE_TOOLBAR_N && c.n < BUTTONS_MAX; k++) {
            OnscreenButton *b = &c.b[c.n++];
            memset(b, 0, sizeof(*b));
            android_customize_toolbar_rect(k, dw, dh, &b->x, &b->y, &b->w, &b->h);
            b->style = 1;
            b->pill = 1;
            b->alpha = 1.0f;
            strncpy(b->text, android_customize_toolbar_label(k),
                    sizeof(b->text) - 1);
        }
    }
    if (skip_opacity > 0.0f && !android_customize_active() && c.n < BUTTONS_MAX) {
        int dw, dh;
        platform_get_drawable_size(&dw, &dh);
        float scale = (float)dh / 1080.0f;
        float radius = 34.0f * scale;      /* old port: 17 units at touch scale 2 */
        float thickness = 6.0f * scale;    /* old port: 3 units at touch scale 2 */
        float cx = (float)dw - 80.0f * scale - radius;
        float cy = (float)dh - 80.0f * scale - radius;
        OnscreenButton *b = &c.b[c.n++];
        memset(b, 0, sizeof(*b));
        b->x = cx - radius - thickness;
        b->y = cy - radius - thickness;
        b->w = (radius + thickness) * 2.0f;
        b->h = b->w;
        b->style = 1;
        b->icon = AND_ICON_SKIP_RING;
        b->alpha = skip_opacity;
        b->progress = skip_progress;
        strncpy(b->text, "HOLD TO SKIP", sizeof(b->text) - 1);
    }
    if (c.n > 0)
        render_onscreen_buttons(&c);
}

/* ---- touchscreen (Android-native layer: adapter only) ------------------
 * The gesture/mapping work lives in shim/src/android_touch.c (pure C, no
 * SDL, proven by tools/android_touch_harness). This section only adapts:
 * SDL finger events go straight into the layer (handle_event), one
 * AtFrame is built per pump (button rects, live menu widgets, game
 * cursor, menu transform), and the AtOut events are applied through the
 * game's own sinks (android_button_set for buttons -- TAP/HOLD and the
 * Fire/Aim mouse fallback live there -- pad_key, mouse_motion,
 * pad_mouse_button, igi_menu_focus_widget / igi_menu_activate_widget).
 * The virtual stick's movement wants are published for platform_pump,
 * which merges them into the movement pad controls. */

static uint8_t vstick_want[4];   /* touch stick wants, up/down/left/right */

/* Apply one AtOut from the touch layer. */
static void at_apply(const AtOut *out)
{
    for (int i = 0; i < out->n_events; i++) {
        const AtEvent *e = &out->ev[i];
        switch (e->kind) {
        case AT_EV_BUTTON:
            android_button_set(e->a, e->b);
            break;
        case AT_EV_KEY:
            pad_key((uint8_t)e->a, e->b);
            break;
        case AT_EV_MOUSE_MOVE:
            mouse_motion(e->a, e->b);
            break;
        case AT_EV_MOUSE_BUTTON:
            pad_mouse_button(e->a, e->b);
            break;
        case AT_EV_MENU_FOCUS:
            igi_menu_focus_widget(e->a);
            break;
        case AT_EV_MENU_ACTIVATE:
            igi_menu_activate_widget(e->w);
            break;
        }
    }
    android_stick_kx = out->stick_kx;
    android_stick_ky = out->stick_ky;
    /* Floating stick: the anchor the ring is drawn at while the stick is
     * active. out->stick_active is also set by the fixed joystick, but in
     * floating mode the fixed joystick can never engage (the touch layer
     * skips its button in the hit-test), so floating-on + active is
     * exactly the floating stick. */
    android_stick_fx = out->stick_fx;
    android_stick_fy = out->stick_fy;
    android_stick_floating_active = stick_floating_on && out->stick_active;
    memcpy(vstick_want, out->stick_want, sizeof(vstick_want));
}

/* Fill one AtFrame for this pump. */
static void at_build_frame(AtFrame *in, AtMode mode)
{
    memset(in, 0, sizeof(*in));
    int dw, dh;
    platform_get_drawable_size(&dw, &dh);
    in->dw = dw;
    in->dh = dh;
    in->mode = mode;
    in->buttons_on = onscreen_buttons_on;
    in->split_mode = touch_mode == PAD_TOUCH_SPLIT;
    in->stick_floating = stick_floating_on;
    in->touch_sensitivity = touch_sensitivity;
    float sx, sy, ox, oy;
    render_backend_menu_transform(&sx, &sy, &ox, &oy);
    in->menu_scale = sx;
    in->menu_scale_y = sy;
    in->menu_ox = ox;
    in->menu_oy = oy;
    int32_t cx, cy;
    if (igi_menu_cursor(&cx, &cy)) {
        in->cursor_x = cx;
        in->cursor_y = cy;
    } else {
        in->cursor_x = g_mouse.x;
        in->cursor_y = g_mouse.y;
    }
    in->capturing_key = pad_capturing_key();
    if (onscreen_buttons_on) {
        android_buttons_layout();
        for (int i = 0; i < AB_COUNT && in->n_buttons < AT_MAX_BUTTONS; i++) {
            AtButton *b = &in->buttons[in->n_buttons++];
            b->id = i;
            b->x = android_rects[i].x;
            b->y = android_rects[i].y;
            b->w = android_rects[i].w;
            b->h = android_rects[i].h;
            b->cx = android_rects[i].cx;
            b->cy = android_rects[i].cy;
            b->visible = android_button_visible(i);
            b->is_stick = (i == AB_STICK);
            b->is_fire = (i == AB_FIRE || i == AB_FIRE_LEFT);
            b->fire_aims = (i == AB_FIRE);   /* left Fire never aims */
        }
    }
    if (mode != AT_MODE_GAMEPLAY) {
        int focus = -1;
        IgiMenuWidget v[64];
        int n = igi_menu_widgets(v, 64, &focus);
        for (int i = 0; i < n && in->n_widgets < AT_MAX_WIDGETS; i++) {
            AtWidget *w = &in->widgets[in->n_widgets++];
            w->x = v[i].x;
            w->y = v[i].y;
            w->w = v[i].w;
            w->h = v[i].h;
            w->index = v[i].index;
            w->widget = v[i].widget;
            w->is_value = v[i].is_value;
            w->is_dialog = v[i].is_dialog;
        }
    }
}

/* ---- raw menu pointer ----------------------------------------------- */

/* Raw menu pointer: in menu mode a touch is a mouse, not a gesture for
 * the interpreting layer. The finger's game coords go straight to the
 * game's own mouse (relative DirectInput motion + Win32 position), so
 * the game's menu code does the hover/click itself. No widget
 * enumeration, no focus, no seek, no dialog special case. The map
 * computer gets the same raw treatment (Ray, 2026-12-07): its own
 * cursor also moves only by relative motion, so a raw delta feed is
 * exactly what it wants -- tap to place the cursor, drag to pan -- and
 * the interpreting layer's seek/trackpad never runs for it. Gameplay
 * (joystick/buttons/aim) keeps the interpreting layer. */
static int raw_menu_button_down;   /* a raw press is currently held */
static int64_t raw_finger_id = -1; /* finger owning the raw pointer, -1 none */
static int raw_target_valid;       /* menu: finger target stored for the servo */
static int32_t raw_target_gx, raw_target_gy;

/* Deferred computer click (Ray, 2026-12-07): the map computer's click
 * handler reads the game's own cursor, which only moves once the game
 * consumes the tap's delta on its next tick -- clicking at once lands
 * at the cursor's old position (a misclick). So a computer tap places
 * the cursor and the click waits: it fires once the delta is read
 * (g_mouse.dx/dy cleared by the game) and RAW_CLICK_MIN_PUMPS have
 * passed, or on timeout. Menus keep the immediate click (their handler
 * reads the posted position, and Ray confirmed they work). */
static int raw_click_pending;         /* a computer click is waiting to fire */
static int raw_click_pumps;           /* pumps since the tap was placed */
static int raw_click_finger_down;     /* the tap's finger is still down */
static int raw_click_release_pending; /* holding a fired click past SDL_FINGERUP until deadline */
static uint32_t raw_click_down_ms;
static uint32_t raw_click_release_at_ms;
#define RAW_CLICK_MIN_PUMPS 2
#define RAW_CLICK_MAX_PUMPS 180   /* homing+placement is multi-tick now */
#define RAW_CLICK_HOLD_MS 100u    /* hold quick clicks across >=2 ticks at 30 Hz */

/* Computer homing (Ray, 2026-12-08: "wherever i click, the cursor SHOULD
 * go to that clicked coordinates, no matter what"). The crosshair's
 * current position is NOT readable from guest memory with anything this
 * repo establishes: WINDOW_MOUSE is a menu window's cursor, and the
 * computer keeps its own cursor (igi_fixes.h), driven only by relative
 * DirectInput counts. The old bridge anchored its delta on g_mouse.x/y
 * -- the PREVIOUS tap target, set by the bridge itself -- so any initial
 * offset or accumulated error persisted forever, and every motion event
 * re-added nearly the full delta (non-idempotent: a tap with jitter
 * overshot by an amount that depended on the event count). That is why
 * the crosshair never landed on the tap.
 *
 * Without a position read there can be no servo, so establish a known
 * origin instead: on finger-down, post large negative counts in stages
 * (each gated on the game consuming the last, so a per-read delta clamp
 * in retail 0x46AC30 cannot eat the excess) to saturate the crosshair
 * into the top-left corner, then post ONE placement delta of
 * target*counts-per-pixel from that origin. The deferred click fires
 * only after the placement is consumed. Motion before placement just
 * retargets (never re-posts a full delta); motion after settling posts
 * incremental drag deltas. The one remaining error source is the
 * assumed sensitivity in at_computer_counts_per_pixel() (retail default
 * 0.4; the profile value is not readable here) -- placement error is
 * target*(0.4/sens_actual - 1) game pixels. Exactness needs the
 * crosshair field or the sensitivity field from RE of 0x46AC30; the
 * probe diagnostic in igi_fixes.c logs what that function is handed. */
enum { RAW_COMP_IDLE, RAW_COMP_HOMING, RAW_COMP_PLACING, RAW_COMP_SETTLED };
static int raw_comp_phase;
static int32_t raw_comp_tx, raw_comp_ty;         /* latest finger target, game px */
static int raw_comp_place_pumps;

static void raw_comp_tick(void)
{
    if (raw_comp_phase != RAW_COMP_PLACING)
        return;
    int32_t cx, cy;
    if (igi_computer_cursor(&cx, &cy)) {
        if ((cx >= raw_comp_tx - 2 && cx <= raw_comp_tx + 2 &&
             cy >= raw_comp_ty - 2 && cy <= raw_comp_ty + 2) ||
            ++raw_comp_place_pumps >= 2) {
            raw_comp_phase = RAW_COMP_SETTLED;
        }
    } else if (++raw_comp_place_pumps >= 2) {
        raw_comp_phase = RAW_COMP_SETTLED;
    }
}

static int raw_menu_active(void)
{
    /* While customising, the touch layer owns every finger: the menu behind
     * takes no taps, so no menu item can fire under the overlay. */
    if (android_customize_active())
        return 0;
    /* The map computer is raw too: its crosshair and click state come from
     * direct placement + mouse button. The Map button (tap it to close the
     * computer) is handled separately in handle_event -- it is a real button,
     * not a mouse click -- so the raw bridge must not swallow a tap on it. */
    if (igi_computer_active())
        return 1;
    /* Never during a cutscene: hold-anywhere skip owns touch there. */
    if (igi_ui_state() == WINDOW_STATE_CUTSCENE)
        return 0;
    int32_t cx, cy;
    if (igi_menu_cursor(&cx, &cy))
        return 1;
    return !pad_in_gameplay();
}

static void raw_menu_place(float nx, float ny, int is_down)
{
    int dw, dh;
    platform_get_drawable_size(&dw, &dh);
    int32_t gx, gy;
    to_game((int)(nx * (float)dw), (int)(ny * (float)dh), &gx, &gy);
    if (igi_computer_active()) {
        /* Place the map computer crosshair directly at (gx, gy) in guest
         * memory ([comp+0x24], [comp+0x28]) rather than blindly slamming and
         * guessing sensitivity via DirectInput counts. */
        g_mouse.dx = 0;
        g_mouse.dy = 0;
        g_mouse.x = gx;
        g_mouse.y = gy;
        raw_comp_tx = gx;
        raw_comp_ty = gy;
        igi_computer_place_cursor(gx, gy);
        if (is_down) {
            if (raw_menu_button_down) {       /* supersede a held click */
                pad_mouse_button(0, 0);
                raw_menu_button_down = 0;
                raw_click_release_pending = 0;
            }
            raw_comp_place_pumps = 0;
            raw_comp_phase = RAW_COMP_PLACING;
        } else {
            raw_comp_phase = RAW_COMP_SETTLED;
        }
        return;
    }
    /* Menu: place the guest's cursor object ([0x57BC6C]+0x24/+0x28) directly at
     * (gx, gy) and keep it pinned across 0x424CE0 updates, rather than feeding
     * relative DirectInput deltas (which IGI scales by 320/255 and 240/255,
     * truncates with fistp, clamps to +-255 per tick, and accumulates across
     * multiple pumps while waiting on the 30 Hz pause step). */
    raw_target_gx = gx;
    raw_target_gy = gy;
    raw_target_valid = 1;
    g_mouse.dx = 0;
    g_mouse.dy = 0;
    g_mouse.x = gx;
    g_mouse.y = gy;
    igi_menu_place_cursor(gx, gy);
    if (is_down) {
        float sx, sy, ox, oy;
        render_backend_menu_transform(&sx, &sy, &ox, &oy);
        rt_log("touch: RAW menu place gx=%d gy=%d scale=%.3f,%.3f off=%.1f,%.1f",
               gx, gy, sx, sy, ox, oy);
    }
}

/* Re-assert the touched menu cursor target while the finger is held so the
 * cursor stays locked to the finger if the menu resets or re-centers it. */
static void raw_menu_service(void)
{
    if (raw_finger_id < 0 || !raw_target_valid)
        return;
    if (igi_computer_active()) {
        int32_t cx, cy;
        if (!igi_computer_cursor(&cx, &cy) ||
            cx < raw_comp_tx - 1 || cx > raw_comp_tx + 1 ||
            cy < raw_comp_ty - 1 || cy > raw_comp_ty + 1) {
            g_mouse.dx = 0;
            g_mouse.dy = 0;
            igi_computer_place_cursor(raw_comp_tx, raw_comp_ty);
        }
        return;
    }
    int32_t cx, cy;
    if (!igi_menu_cursor_screen(&cx, &cy))
        return;
    if (cx != raw_target_gx || cy != raw_target_gy) {
        g_mouse.dx = 0;
        g_mouse.dy = 0;
        igi_menu_place_cursor(raw_target_gx, raw_target_gy);
    }
}

/* AB_MAP when normalised touch point (nx, ny) lands on the computer
 * overlay's Map button (drawable px + 15% pad), or -1 otherwise. Map is
 * the only button over the map computer. */
static int raw_comp_btn = -1;
static int64_t raw_comp_btn_finger = -1;

static int raw_computer_button(float nx, float ny)
{
    static const int comp_btns[1] = { AB_MAP };
    int dw, dh;
    platform_get_drawable_size(&dw, &dh);
    float px = nx * (float)dw, py = ny * (float)dh;
    for (int i = 0; i < 1; i++) {
        int id = comp_btns[i];
        float rx, ry, rw, rh;
        if (!android_button_rect(id, &rx, &ry, &rw, &rh))
            continue;
        float padx = rw * 0.15f, pady = rh * 0.15f;
        if (px >= rx - padx && px < rx + rw + padx &&
            py >= ry - pady && py < ry + rh + pady)
            return id;
    }
    return -1;
}

static void front_touch(void)
{
    /* Release TAP buttons whose ~100 ms hold has expired (see
     * android_button_set / android_tap_tick). Runs even with touch off. */
    android_tap_tick();
    if (!front_touch_on) {
        cutscene_skip_update(0);
        return;
    }
    /* Customise Controls: the touch layer is owned by the customise module
     * (drag a button to move it, pinch one to resize it, tap the menu button
     * or BACK to save and leave). The menu behind stays up but takes no
     * input, and at_poll does not run, so no game action can fire while
     * customising. On entry, drop everything the old mode held, so nothing
     * sticks. */
    static int customising = 0;
    if (android_customize_active()) {
        cutscene_skip_update(0);   /* customiser owns touch; no skip hold */
        if (!customising) {
            customising = 1;
            at_reset();
            android_buttons_release_all();
            memset(vstick_want, 0, sizeof(vstick_want));
        }
        int dw, dh;
        platform_get_drawable_size(&dw, &dh);
        android_customize_poll(dw, dh);
        return;
    }
    customising = 0;
    /* Mode: 0 = menus / map computer, 1 = gameplay. Menus and the map
     * computer are RAW (handle_event drives the mouse directly; the
     * interpreting layer is skipped below), gameplay shows the full
     * button set. The computer shows only Map (tap it to close the
     * map); gameplay shows the full set. */
    int computer = igi_computer_active();
    int32_t menu_cursor_x = 0, menu_cursor_y = 0;
    int menu_open = !computer && igi_menu_cursor(&menu_cursor_x, &menu_cursor_y);
    int cutscene = igi_ui_state() == WINDOW_STATE_CUTSCENE;
    int mode;
    /* Pausing does not change the guest's gameplay state. When a menu window
     * is open over gameplay (pause/options/mission dialogs), route touch to
     * its click path instead of treating it as camera aim. */
    if (!computer && pad_in_gameplay() && !menu_open)
        mode = 1;
    else if (cutscene)
        /* A cutscene is NOT gameplay (state 16, not 9) and NOT a menu.
         * Mode 1 is only a routing shell here: the hold-to-skip branch
         * below returns before at_poll, so no finger becomes an aim or
         * button finger and no gameplay control can fire. */
        mode = 1;
    else
        mode = 0;
    /* On a change of mode, let go of anything the old mode held and forget
     * its touch, so nothing sticks and the new mode starts fresh. */
    static int last_mode = -1;
    if (mode != last_mode) {
        rt_log("touch: mode %d->%d menu_open=%d computer=%d pad_gp=%d raw_down=%d",
               last_mode, mode, menu_open, computer, pad_in_gameplay(),
               raw_menu_button_down);
        if (at_mouse_button_held())
            pad_mouse_button(0, 0);
        if (raw_menu_button_down) {
            pad_mouse_button(0, 0);
            raw_menu_button_down = 0;
        }
        /* A deferred computer click dies with the mode (the computer
         * closed under it): it must never fire into the new mode. */
        raw_click_pending = 0;
        raw_click_release_pending = 0;
        raw_comp_phase = RAW_COMP_IDLE;
        raw_finger_id = -1;
        raw_target_valid = 0;
        raw_comp_btn = -1;
        raw_comp_btn_finger = -1;
        /* A held stick direction dies too: vstick_want keeps its last
         * gameplay value otherwise (at_poll stops running in mode 0),
         * and the direction would stay pressed into the menu. */
        memset(vstick_want, 0, sizeof(vstick_want));
        int dik = at_arrow_key_held();
        if (dik)
            pad_key((uint8_t)dik, 0);
        at_reset();
        android_buttons_release_all();
        last_mode = mode;
    }
    /* Cutscene hold-to-skip: active only in the cutscene state with no
     * menu/computer/customiser over it. Entering it releases every gameplay
     * control (a FIRE finger held across the cutscene start must not keep
     * firing) and forgets touch roles; the physical finger count is tracked
     * separately in handle_event, so that same held finger can still fill
     * the ring, exactly as the old port's AnyDown read did. */
    {
        static int was_skip_playing = 0;
        int skip_playing = cutscene && !computer && !menu_open;
        if (skip_playing && !was_skip_playing) {
            if (at_mouse_button_held())
                pad_mouse_button(0, 0);
            int dik = at_arrow_key_held();
            if (dik)
                pad_key((uint8_t)dik, 0);
            at_reset();
            android_buttons_release_all();
            memset(vstick_want, 0, sizeof(vstick_want));
        }
        was_skip_playing = skip_playing;
        cutscene_skip_update(skip_playing);
        if (skip_playing)
            return;
    }
    /* Deferred click: fire once the placed cursor has reached the tap point,
     * then hold for at least RAW_CLICK_HOLD_MS even if the finger already
     * lifted, so a quick tap in a 30 Hz pause menu or map computer is never
     * released in < 33 ms between ticks. */
    if (raw_click_release_pending &&
        (int32_t)(SDL_GetTicks() - raw_click_release_at_ms) >= 0) {
        raw_click_release_pending = 0;
        if (raw_menu_button_down) {
            pad_mouse_button(0, 0);
            raw_menu_button_down = 0;
        }
    }
    raw_comp_tick();
    if (mode == 0)
        raw_menu_service();
    if (raw_click_pending) {
        raw_click_pumps++;
        int ready = (raw_comp_phase == RAW_COMP_SETTLED && raw_click_pumps >= RAW_CLICK_MIN_PUMPS);
        if (ready || raw_click_pumps >= RAW_CLICK_MAX_PUMPS) {
            pad_mouse_button(0, 1);
            raw_menu_button_down = 1;
            raw_click_down_ms = SDL_GetTicks();
            raw_click_pending = 0;
            raw_click_pumps = 0;
            rt_log("touch: RAW computer click fired phase=%d", raw_comp_phase);
            if (!raw_click_finger_down) {
                raw_click_release_at_ms = raw_click_down_ms + RAW_CLICK_HOLD_MS;
                raw_click_release_pending = 1;
            }
        }
    }
    AtFrame in;
    AtOut out;
    at_build_frame(&in, mode == 1 ? AT_MODE_GAMEPLAY :
                        (computer ? AT_MODE_COMPUTER : AT_MODE_MENU));
    /* Raw pointer (menus and the map computer): the touch is already a
     * mouse (handle_event placed the cursor and pressed the button), so
     * the interpreting layer must not also act on the same tap. Skip its
     * poll/apply; the finger table is still retired by at_poll_end. The
     * Map button (tap it to close the computer) is driven from
     * handle_event, not from here, so skipping the poll loses nothing. */
    if (mode == 0)
        return;
    at_poll(&in, &out);
    static int poll_count = 0;
    if ((++poll_count % 60) == 0 || out.n_events > 0) {
        rt_log("touch: poll mode=%d computer=%d capkey=%d widgets=%d scale=%.3f ox=%.1f oy=%.1f events=%d",
               mode, computer, in.capturing_key, in.n_widgets, in.menu_scale, in.menu_ox, in.menu_oy, out.n_events);
        int ww = 0, wh = 0, dw2 = 0, dh2 = 0;
        SDL_GetWindowSize(window, &ww, &wh);
        platform_get_drawable_size(&dw2, &dh2);
        rt_log("touch:   window %dx%d drawable %dx%d", ww, wh, dw2, dh2);
        if (at_dbg_tap_seen) {
            rt_log("touch:   last_tap seen=%d gx=%d gy=%d hit=%d", at_dbg_tap_seen, at_dbg_tap_gx, at_dbg_tap_gy, at_dbg_tap_hit);
            at_dbg_tap_seen = 0;
        }
        for (int i = 0; i < in.n_widgets && i < 8; i++)
            rt_log("touch:   widget[%d] x=%d y=%d w=%d h=%d idx=%d is_value=%d is_dialog=%d",
                   i, in.widgets[i].x, in.widgets[i].y, in.widgets[i].w, in.widgets[i].h,
                   in.widgets[i].index, in.widgets[i].is_value, in.widgets[i].is_dialog);
        /* Button rects, so a logcat shows exactly where the touch layer
         * thinks each button is (drawable pixels) and whether it is
         * visible -- the first thing to check if a button still does
         * not respond on device. */
        for (int i = 0; i < in.n_buttons; i++) {
            const AtButton *b = &in.buttons[i];
            if (b->visible)
                rt_log("touch:   btn[%d] id=%d x=%.0f y=%.0f w=%.0f h=%.0f cx=%.0f cy=%.0f stick=%d fire=%d",
                       i, b->id, b->x, b->y, b->w, b->h, b->cx, b->cy, b->is_stick, b->is_fire);
        }
        for (int i = 0; i < out.n_events && i < 4; i++)
            rt_log("touch:   ev[%d] kind=%d a=%d b=%d w=%u", i, out.ev[i].kind, out.ev[i].a, out.ev[i].b, out.ev[i].w);
    }
    at_apply(&out);
}

/* The touch virtual stick's movement directions. platform_pump merges
 * the touch stick's wants into the game's movement actions, one press
 * per direction (cstick_held latches one press per direction).
 * The actions are resolved BY NAME (MoveUp/MoveDown/MoveLeft/MoveRight)
 * so they follow the player's own bindings: igi_action_press presses
 * the key the player bound to the action (or the retail default's key).
 * They are NOT driven through pad_control(PAD_LSTICK_*): that presses
 * the IGI_VK_LSTICK_* virtual keys, which are only bound to movement
 * when the pad scheme is on (IGI_PAD_CONTROLS=1, never set on Android)
 * and the profile was created with the pad defaults -- on Ray's retail
 * profile those keys are unbound, so the stick drove nothing. That was
 * the joystick being dead: the stick, its wants and its knob all worked,
 * only the last link (the key) was dead. */
static const char *stick_action_names[4] = { "MoveUp", "MoveDown", "MoveLeft", "MoveRight" };
static uint32_t stick_action_bits[4];
static uint8_t cstick_held[4];

/* ---- events ------------------------------------------------------------- */

static void handle_key_event(const SDL_Event *e)
{
    /* While customising, the keyboard does not reach the game: BACK (or a
     * hardware Escape) saves the layout and leaves; every other key is
     * swallowed, so no key can drive the menu behind the overlay. */
    if (android_customize_active()) {
        uint8_t dik = platform_sdl_to_dik(e->key.keysym.scancode);
        if (e->type == SDL_KEYDOWN && !e->key.repeat &&
            (e->key.keysym.scancode == SDL_SCANCODE_AC_BACK || dik == DIK_ESCAPE))
            android_customize_close(1);
        return;
    }
    int down = e->type == SDL_KEYDOWN;
    /* P2-5: the Android BACK key is exactly one Escape. SDL delivers it
     * as one SDL_KEYDOWN / SDL_KEYUP pair (SDL_SCANCODE_AC_BACK) and
     * consumes the event in SDLActivity.handleKeyEvent, so the system
     * never also fires onBackPressed -- but the fresh code mapped the
     * scancode to nothing (platform_sdl_to_dik returns 0 for it), so BACK
     * did nothing at all. platform_key posts the key the way a real
     * keyboard Escape does (DirectInput state + buffer + Win32 messages);
     * the !repeat guard keeps a held BACK from re-opening/re-closing the
     * pause menu. BACK in gameplay opens pause once; BACK in pause closes
     * it once; BACK on the main menu is the game's own Escape (no
     * unexpected exit -- the game handles it). */
    if (e->key.keysym.scancode == SDL_SCANCODE_AC_BACK) {
        if (!e->key.repeat)
            platform_key(DIK_ESCAPE, down);
        return;
    }
    uint8_t dik = platform_sdl_to_dik(e->key.keysym.scancode);
    if (dik && !e->key.repeat) {
        g_key_state[dik] = down ? 0x80 : 0;
        platform_push_key(dik, down);
    }
    uint32_t vk = platform_sdl_to_vk(e->key.keysym.scancode);
    if (vk) {
        uint32_t lparam = 1u | ((uint32_t)(dik & 0x7F) << 16) | (dik & 0x80 ? 1u << 24 : 0u);
        if (!down)
            lparam |= 0xC0000000u;
        else if (e->key.repeat)
            lparam |= 0x40000000u;
        int sys = (e->key.keysym.mod & KMOD_ALT) != 0;
        user32_post_message(down ? (sys ? 0x0104u : 0x0100u) : (sys ? 0x0105u : 0x0101u), vk, lparam);
        if (down && (vk == 0x08 || vk == 0x0D || vk == 0x1B || vk == 0x09))
            user32_post_message(0x0102, vk, lparam);
    }
}

static void handle_event(const SDL_Event *e)
{
    static int no_host_input = -1;
    if (no_host_input < 0)
        no_host_input = bench_enabled();
    if (no_host_input && e->type != SDL_QUIT && e->type != SDL_APP_TERMINATING &&
        e->type != SDL_APP_WILLENTERBACKGROUND && e->type != SDL_APP_DIDENTERFOREGROUND)
        return;
    switch (e->type) {
    case SDL_QUIT:
        user32_post_message(0x0010, 0, 0);   /* WM_CLOSE */
        break;
    case SDL_APP_TERMINATING:
        rt_log("android: terminating");
        platform_shutdown();
        exit(0);
        break;
    case SDL_APP_WILLENTERBACKGROUND:
        if (!atomic_exchange(&g_suspended, 1)) {
            rt_log("android: backgrounded -- pausing");
            dsound_audio_pause(1);
            skip_touch_count = 0;   /* a finger-up may never arrive while suspended */
            /* Auto-pause (old-port design): backgrounding mid-mission
             * opens the pause menu, so the player returns to the pause
             * menu, not to live gameplay (or the main menu). Only from
             * plain gameplay: never when a menu/computer/customise is
             * already up, and not during a cutscene (skipping the
             * cutscene first, as the old port does, is a follow-up --
             * Escape here would skip it and then not pause). Escape is
             * held until foreground so the 30 Hz tick cannot miss it;
             * the exchange above makes this idempotent. */
            int32_t mcx, mcy;
            if (pad_in_gameplay() && !igi_computer_active() &&
                !android_customize_active() &&
                igi_ui_state() != WINDOW_STATE_CUTSCENE &&
                !igi_menu_cursor(&mcx, &mcy)) {
                pad_key(DIK_ESCAPE, 1);
                autopause_escape_held = 1;
                rt_log("android: auto-pause (Escape held until foreground)");
            }
        }
        break;
    case SDL_APP_DIDENTERFOREGROUND:
        if (atomic_exchange(&g_suspended, 0)) {
            rt_log("android: foregrounded -- continuing");
            dsound_audio_pause(0);
            if (autopause_escape_held) {
                autopause_escape_held = 0;
                pad_key(DIK_ESCAPE, 0);
            }
        }
        break;
    case SDL_APP_LOWMEMORY:
        rt_log("android: low memory warning");
        break;
    case SDL_KEYDOWN:
    case SDL_KEYUP:
        handle_key_event(e);
        break;
    case SDL_TEXTINPUT:
        for (const unsigned char *p = (const unsigned char *)e->text.text; *p; p++)
            if (*p >= 0x20 && *p < 0x80)
                user32_post_message(0x0102, *p, 1);
        break;
    case SDL_MOUSEMOTION:
        {
            int dx, dy, dw, dh, ww, wh;
            mouse_to_drawable(e->motion.x, e->motion.y, &dx, &dy);
            g_mouse.dx += e->motion.xrel;
            g_mouse.dy += e->motion.yrel;
            if (window) {
                SDL_GetWindowSize(window, &ww, &wh);
                platform_get_drawable_size(&dw, &dh);
                if (ww > 0 && wh > 0) {
                    g_mouse.dx += (int)((int64_t)e->motion.xrel * dw / ww) - e->motion.xrel;
                    g_mouse.dy += (int)((int64_t)e->motion.yrel * dh / wh) - e->motion.yrel;
                }
            }
            to_game(dx, dy, &g_mouse.x, &g_mouse.y);
        }
        user32_post_message(0x0200, 0, ((uint32_t)g_mouse.y << 16) | ((uint32_t)g_mouse.x & 0xFFFFu));
        break;
    case SDL_MOUSEBUTTONDOWN:
    case SDL_MOUSEBUTTONUP: {
        int down = e->type == SDL_MOUSEBUTTONDOWN;
        int b = e->button.button == SDL_BUTTON_LEFT ? 0 : e->button.button == SDL_BUTTON_RIGHT ? 1 :
                e->button.button == SDL_BUTTON_MIDDLE ? 2 : 3;
        g_mouse.buttons[b] = down ? 0x80 : 0;
        int dx, dy;
        mouse_to_drawable(e->button.x, e->button.y, &dx, &dy);
        to_game(dx, dy, &g_mouse.x, &g_mouse.y);
        static const uint32_t msgs[3][2] = { { 0x0202, 0x0201 }, { 0x0205, 0x0204 }, { 0x0208, 0x0207 } };
        if (b < 3)
            user32_post_message(msgs[b][down], 0, ((uint32_t)g_mouse.y << 16) | ((uint32_t)g_mouse.x & 0xFFFFu));
        break;
    }
    case SDL_MOUSEWHEEL:
        g_mouse.dz += e->wheel.y * 120;
        break;
    case SDL_FINGERDOWN: {
        int dw, dh;
        platform_get_drawable_size(&dw, &dh);
        cutscene_skip_touch_down(e->tfinger.fingerId);
        at_finger_down(e->tfinger.fingerId, e->tfinger.x, e->tfinger.y, dw, dh);
        rt_log("touch: FINGERDOWN id=%lld x=%.3f y=%.3f dw=%d dh=%d", (long long)e->tfinger.fingerId, e->tfinger.x, e->tfinger.y, dw, dh);
        /* Map computer + raw: a tap on Map or Pause drives the overlay button
         * instead of landing as a mouse click on the map underneath. */
        if (igi_computer_active()) {
            int btn = raw_computer_button(e->tfinger.x, e->tfinger.y);
            if (btn >= 0) {
                raw_comp_btn = btn;
                raw_comp_btn_finger = e->tfinger.fingerId;
                android_button_set(btn, 1);
                rt_log("touch: RAW computer button %d down", btn);
                break;
            }
        }
        if (raw_menu_active() &&
            (raw_finger_id < 0 || raw_finger_id == e->tfinger.fingerId)) {
            /* One finger owns the raw pointer: a second finger/palm
             * must not teleport the cursor or re-press the button
             * while the first holds it. */
            raw_finger_id = e->tfinger.fingerId;
            raw_menu_place(e->tfinger.x, e->tfinger.y, 1);
            if (igi_computer_active()) {
                /* Defer the click until the cursor has moved to the tap
                 * point (see the raw_click_* state above): clicking now
                 * lands at the cursor's old position. */
                raw_click_pending = 1;
                raw_click_pumps = 0;
                raw_click_finger_down = 1;
                raw_click_release_pending = 0;
                rt_log("touch: RAW computer click deferred gx=%d gy=%d", g_mouse.x, g_mouse.y);
            } else {
                raw_click_release_pending = 0;
                raw_click_finger_down = 1;
                raw_click_pumps = 0;
                pad_mouse_button(0, 1);
                raw_menu_button_down = 1;
                raw_click_down_ms = SDL_GetTicks();
                rt_log("touch: RAW menu down gx=%d gy=%d", g_mouse.x, g_mouse.y);
            }
        }
        break;
    }
    case SDL_FINGERMOTION: {
        int dw, dh;
        platform_get_drawable_size(&dw, &dh);
        at_finger_move(e->tfinger.fingerId, e->tfinger.x, e->tfinger.y, dw, dh);
        rt_log("touch: FINGERMOTION id=%lld x=%.3f y=%.3f", (long long)e->tfinger.fingerId, e->tfinger.x, e->tfinger.y);
        if (raw_menu_active() && raw_finger_id == e->tfinger.fingerId)
            raw_menu_place(e->tfinger.x, e->tfinger.y, 0);
        break;
    }
    case SDL_FINGERUP:
        cutscene_skip_touch_up(e->tfinger.fingerId);
        at_finger_up(e->tfinger.fingerId);
        rt_log("touch: FINGERUP id=%lld", (long long)e->tfinger.fingerId);
        if (raw_comp_btn >= 0 && raw_comp_btn_finger == e->tfinger.fingerId) {
            android_button_set(raw_comp_btn, 0);
            raw_comp_btn = -1;
            raw_comp_btn_finger = -1;
        }
        if (raw_finger_id == e->tfinger.fingerId) {
            raw_click_finger_down = 0;
            if (raw_menu_button_down) {
                uint32_t held_ms = SDL_GetTicks() - raw_click_down_ms;
                if (held_ms < RAW_CLICK_HOLD_MS) {
                    /* Keep the press held long enough for a 30 Hz menu tick
                     * even when the user taps and lifts within a few ms. */
                    raw_click_release_at_ms = raw_click_down_ms + RAW_CLICK_HOLD_MS;
                    raw_click_release_pending = 1;
                } else {
                    pad_mouse_button(0, 0);
                    raw_menu_button_down = 0;
                }
            }
            raw_finger_id = -1;
            raw_target_valid = 0;
        }
        break;
    case SDL_WINDOWEVENT:
        if (e->window.event == SDL_WINDOWEVENT_FOCUS_GAINED) {
            user32_post_message(0x001C, 1, 0);   /* WM_ACTIVATEAPP */
            user32_post_message(0x0006, 1, 0);   /* WM_ACTIVATE */
        } else if (e->window.event == SDL_WINDOWEVENT_FOCUS_LOST) {
            memset(g_key_state, 0, sizeof(g_key_state));
        }
        break;
    default:
        break;
    }
}

void platform_pump(void)
{
    android_power_checkpoint();   /* park the loop while suspended */
    platform_scripted_input();
    if (bench_enabled())
        return;   /* the benchmark drives the game; real input would disturb it */
    SDL_Event e;
    while (SDL_PollEvent(&e))
        handle_event(&e);

    /* Touch: the Android-native layer (front_touch above) runs every
     * pump from the finger table it owns. */
    front_touch();
    /* Retire lifted fingers only after front_touch has consumed this frame's
     * report. The next poll then runs the normal release/tap path. */
    at_poll_end();


    /* Touch virtual stick: the on-screen joystick's movement wants
     * (vstick_want, published by the touch layer) drive the four
     * movement actions, one press per direction (cstick_held latch;
     * igi_action_press resolves the player's bound key per action). */
    for (int i = 0; i < 4; i++) {
        uint8_t w = vstick_want[i];
        if (w != cstick_held[i]) {
            cstick_held[i] = w;
            if (!stick_action_bits[i]) {
                stick_action_bits[i] = igi_action_bit(stick_action_names[i]);
                if (!stick_action_bits[i])
                    rt_log("touch: stick %s has no action bit, that direction cannot move",
                           stick_action_names[i]);
            }
            if (stick_action_bits[i]) {
                uint8_t key = igi_action_key(stick_action_bits[i]);
                rt_log("touch: stick dir=%d want=%d bit=0x%08X key=0x%02X",
                       i, w, stick_action_bits[i], key);
                igi_action_press(stick_action_bits[i], w);
            }
        }
    }
}

void platform_wait(void)
{
    SDL_Event e;
    if (SDL_WaitEventTimeout(&e, 10))
        handle_event(&e);
    platform_pump();
}

#endif
