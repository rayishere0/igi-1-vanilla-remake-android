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
 *     igi.cfg stick_floating=1 makes the on-screen joystick floating
 *     instead: any left-half touch not on a button anchors the stick
 *     where the thumb lands, and the ring is drawn there.
 *     This file only adapts: it builds one AtFrame per pump (button
 *     rects, live menu widgets, game cursor) and applies the AtOut
 *     events through the game's own sinks.
 *   - Bluetooth / USB mouse: relative motion and buttons, like the desktop.
 *
 * On-screen buttons (layout 1:1 from Ray's screenshot
 * workspace/user/media_library/image/image-a6076f75.png, 1315x533, measured
 * 2026-12-07 -- the screenshot wins on any conflict with the old table):
 * a "Menu" text button top-right for the pause menu, "Map" text top-left,
 * virtual joystick bottom-left (green ring, grey knob), LARGE
 * circular FIRE right-centre with a solid diagonal bullet, AIM crosshair
 * above it, and a bottom row of RELOAD (circular arrows) / USE (hand) /
 * CROUCH (crouching person). All
 * round buttons are dark translucent discs with a thin light outline and a
 * solid white icon (bk_buttons style 1). Drawn by the game's own HUD via
 * platform_android_draw_overlays(), hit-tested against the same rects.
 * The green HUD text "Mp5 SD3" + "49" below Fire is the game's own
 * weapon/ammo readout, NOT a touch button. No Goggles/Binoculars button
 * is drawn (none is visible in the screenshot). The reference shows TWO
 * crouching-person icons (mid-right small, bottom row); the port has only
 * one crouch action (IGI_BUTTON_CROUCH, a toggle), so only the bottom-row
 * one is kept -- see the layout comment below and LAYOUT.md.
 *
 * The buttons drive the game's own actions through igi_button_action()
 * (runtime/src/igi_controls.c, OpenIGI defaults): Fire HOLD, Aim HOLD
 * (AlternateFire -- the weapon's second use, sights -- never the zoom
 * action, never right mouse), Reload / Jump / Use / Weapon / Map / Sprint
 * TAP (~100 ms hold so the 30 Hz tick sees the key). Sprint is the ONE
 * mapping not from OpenIGI (its TouchButton enum has no Sprint) and drives
 * ToggleWalkRun. Fire and Aim fall back to the real mouse buttons (left /
 * right) when the player has no keyboard key bound for the action -- a
 * fresh retail config binds both to mouse buttons only, and
 * igi_action_press would otherwise do nothing; the fallback is decided
 * per press from igi_action_key, never from an assumed binding-table
 * device value. A finger dragging on FIRE keeps firing AND aims (thumb
 * aims and shoots at once).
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
 * Suspend / resume mirrors the Vita: on SDL_APP_WILLENTERBACKGROUND the
 * audio is paused and the game loop parks at the input checkpoint (no new
 * GPU work while backgrounded); on SDL_APP_DIDENTERFOREGROUND it resumes
 * where it was. */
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
 * TOUCH-CONTROL DESIGN (Ray; reference
 * workspace/user/media_library/image/image-a6076f75.png, 1315x533,
 * re-measured 2026-12-07 -- the old image-416dfcc9.png layout is
 * superseded). Style: dark translucent disc + thin light outline + solid
 * white icon, 1:1 with the image; joystick green ring + red figure + grey
 * knob; "Map" / "Skip" plain white text, no disc. Do NOT reuse the Vita's
 * button look (semi-transparent rounded rects with a one-letter label);
 * the Android controls use this reference style instead. Do not invent a
 * different control style.
 *
 * MEASUREMENT NOTE -- the task brief's fractions for this screenshot were
 * checked against the file and corrected where they disagreed (bbox +
 * bright-pixel components): door (0.965, 0.327) not (0.953, 0.28); fire
 * (0.870, 0.631) not (0.848, 0.578); bottom row cy 0.841 not 0.898;
 * joystick centre (0.124, 0.792) not (0.090, 0.867) -- the brief's
 * joystick point was the grey knob, not the ring centre. Diameters in the
 * table are d = fraction of drawable HEIGHT (that is what the table means),
 * converted from the screenshot's width-fractions at the reference aspect
 * (1315/533 = 2.47) to a phone aspect of 2.22 (2400x1080): d = d_width *
 * 2.22. So a button that is 0.080 of the screenshot width is d 0.178 here.
 * On a phone with a different aspect the buttons keep their height-relative
 * size and drift slightly against the screenshot's width-relative size --
 * flagged in GAPS.md; Ray to confirm on device. */
static int onscreen_buttons_on;
/* Floating stick (igi.cfg stick_floating=1): the on-screen joystick
 * floats -- any left-half touch not on a button anchors it where the
 * thumb lands (default 0: the fixed circle). The anchor + active flag
 * come from the touch layer's AtOut each pump (at_apply); the ring is
 * drawn at the anchor while active, and not at all while idle. */
static int stick_floating_on;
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
    android_customize_load();   /* controls_layout.cfg overrides, if saved */
    rt_log("android: touch %s, mode %s, on-screen buttons %s, floating stick %s",
           front_touch_on ? "on" : "off", touch_mode == PAD_TOUCH_SPLIT ? "split" : "drag",
           onscreen_buttons_on ? "on" : "off", stick_floating_on ? "on" : "off");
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
 * Ray's 1:1 design (reference image-416dfcc9.png).
 * The platform builds the layout (drawable pixels) from one table of
 * fractions, submits it once per presented frame with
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
 *   HOLD: the action is held while the finger is down (Fire, Aim, Menu,
 *     joystick has no action).
 *   TAP: one ~100 ms press per fresh finger-down (Reload, Jump, Use,
 *     Weapon, Map, Sprint). The key is held for ~100 ms so the game's
 *     30 Hz tick sees it (OpenIGI GamepadEdgeHoldMilliseconds); the
 *     release is done by android_tap_tick() in front_touch(), even if the
 *     finger already lifted, and a finger held past the deadline does NOT
 *     re-press (the game toggles Sprint/Map on the press, so a hold must
 *     not repeat).
 *
 * SPRINT is the one mapping NOT from OpenIGI (its TouchButton enum has no
 * Sprint) and drives ToggleWalkRun as a TAP; each tap flips walk/run.
 * Binoculars has an action but no button, and there is still no Peek /
 * ZoomIn / ZoomOut / left-Fire button: Ray has not decided those, so they
 * are pending his call, not invented here.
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
    AB_SKIP,
    AB_COUNT
};
/* AB_COUNT is 12 == BUTTONS_MAX: the table is FULL. No further button can
 * be added without raising BUTTONS_MAX (render_backend.h) and AT_MAX_BUTTONS
 * (android_touch.h, currently 16, so the touch layer still has room). */
enum AndroidButtonKind { ABK_ACTION, ABK_KEY, ABK_STICK };
typedef struct AndroidButtonDef {
    uint8_t icon;       /* AND_ICON_* (render_backend.h), 0 = text only */
    uint8_t pill;       /* text in a thin outline; 0 = bare text ("Map") */
    uint8_t ring;       /* draw the thin circle outline around the icon (0 = bare icon: hamburger, joystick) */
    const char *text;   /* "Map", or NULL for icon buttons */
    float cx, cy;       /* centre, fractions of drawable width / height */
    float d;            /* diameter, fraction of drawable height (0 = text-sized) */
    int kind;           /* ABK_ACTION / ABK_KEY / ABK_STICK */
    IgiButtonAction action;   /* ABK_ACTION: the game action (igi_controls.h) */
    int mouse_button;   /* ABK_ACTION, Fire/Aim only: pad_mouse_button button when the action
                           has no keyboard key (-1 = keyboard only, never a mouse button) */
    int tap;            /* ABK_ACTION: 1 = TAP (~100 ms per fresh press), 0 = HOLD */
    int toggle;         /* ABK_ACTION: 1 = LATCH -- each fresh tap flips the held
                           state and it stays until the next tap (Crouch: the
                           game's Crouch is hold-to-crouch, so a 100 ms TAP
                           only crouches briefly; the latch makes it a real
                           toggle). 0 = momentary (TAP) or hold (HOLD). */
    uint8_t dik;        /* ABK_KEY: the DirectInput code (Escape) */
    const char *name;   /* save-file name for controls_layout.cfg ("MENU", "FIRE", ...);
                           NULL until the button's name lands (AB_SKIP: add "SKIP") */
} AndroidButtonDef;
/* Layout (landscape, fractions of the drawable), measured 1:1 from the
 * reference image-a6076f75.png (1315x533, 2026-12-07) -- see the
 * MEASUREMENT NOTE above. cx is a fraction of drawable width, cy a
 * fraction of drawable height, d a fraction of drawable height.
 *
 * Reference buttons, in the screenshot's own positions: "Menu" text
 * top-right, joystick bottom-left, LARGE fire right-centre, aim crosshair
 * above fire, bottom row reload / use(hand) / crouch left-to-right.
 * "Map" is NOT in the reference (its top-right text sat where "Menu" is);
 * it lives top-LEFT now (0.073, 0.073), where the old hamburger was,
 * far from "Menu" so the two can never overlap or be confused.
 * The reference's small mid-right crouching-person button (measured
 * ~(0.971, 0.655)) is NOT in the table: it would be a second button for
 * the same IGI_BUTTON_CROUCH toggle (the port has no prone / second
 * stance action), and AB_COUNT is full at 12 with Skip. If Ray wants
 * that slot filled, it needs a new action first -- see LAYOUT.md / GAPS.md.
 *
 * Buttons the reference does NOT show (Sprint, Jump, Weapon-switch) are
 * kept, restyled to the same disc+outline+white-icon look, in a vertical
 * column at cx 0.760 (Weapon 0.680 / Jump 0.550 / Sprint 0.420) -- the
 * empty centre-right strip between the joystick and the fire cluster.
 * They clear Fire (left edge 0.830) and the bottom row (top edge 0.775)
 * with room to spare; d 0.095, smaller than the reference's small buttons,
 * so the column fits without touching anything. Skip keeps the old top-right
 * text spot (0.927, 0.073): it only ever shows in a cutscene, when Map is
 * not shown, so the spot is free for it. Map moved top-left (see above).
 *
 * The table is const: the layout is fixed at the 1:1 defaults. A saved custom
 * layout (controls_layout.cfg, shim/src/android_customize.c) overrides the
 * fractions per button in android_buttons_layout(); without one the defaults
 * below stand.
 * android_buttons_layout() reads this table, so the layout, hit-testing
 * and drawing all agree. */
static const AndroidButtonDef android_buttons[AB_COUNT] = {
    /*                          icon                    pill ring text    cx      cy      d       kind        action                 mouse tap tog dik       name */
    { AND_ICON_NONE,      0, 0, "Menu", 0.927f, 0.073f, 0.0f,   ABK_KEY,   0,                   -1,   0, 0, DIK_ESCAPE, "MENU" },   /* menu (text, top-right; Skip shares this spot in cutscenes) */
    { AND_ICON_NONE,      0, 0, "Map",  0.073f, 0.073f, 0.0f,   ABK_ACTION, IGI_BUTTON_MAP,    -1,   1, 0, 0, "MAP" },          /* map (top-left, clear of "Menu") */
    { AND_ICON_STICK,     0, 0, NULL,   0.124f, 0.792f, 0.185f, ABK_STICK, 0,                   -1,   0, 0, 0, "STICK" },          /* joystick */
    { AND_ICON_BULLET,    0, 1, NULL,   0.870f, 0.631f, 0.178f, ABK_ACTION, IGI_BUTTON_FIRE,    0,   0, 0, 0, "FIRE" },          /* fire */
    { AND_ICON_CROSSHAIR, 0, 1, NULL,   0.966f, 0.504f, 0.118f, ABK_ACTION, IGI_BUTTON_AIM,     1,   0, 0, 0, "AIM" },          /* aim */
    { AND_ICON_RUN,       0, 1, NULL,   0.760f, 0.420f, 0.095f, ABK_ACTION, IGI_BUTTON_SPRINT, -1,   1, 0, 0, "SPRINT" },          /* sprint */
    { AND_ICON_JUMP,      0, 1, NULL,   0.760f, 0.550f, 0.095f, ABK_ACTION, IGI_BUTTON_JUMP,   -1,   1, 0, 0, "JUMP" },          /* jump */
    { AND_ICON_RELOAD,    0, 1, NULL,   0.788f, 0.841f, 0.132f, ABK_ACTION, IGI_BUTTON_RELOAD, -1,   1, 0, 0, "RELOAD" },          /* reload */
    { AND_ICON_USE,       0, 1, NULL,   0.871f, 0.841f, 0.133f, ABK_ACTION, IGI_BUTTON_USE,    -1,   1, 0, 0, "USE" },          /* use (hand) */
    { AND_ICON_WEAPON,    0, 1, NULL,   0.760f, 0.680f, 0.095f, ABK_ACTION, IGI_BUTTON_WEAPON, -1,   1, 0, 0, "WEAPON" },          /* weapon */
    { AND_ICON_CROUCH,    0, 1, NULL,   0.942f, 0.841f, 0.131f, ABK_ACTION, IGI_BUTTON_CROUCH, -1,   0, 1, 0, "CROUCH" },          /* crouch (person) */
    { AND_ICON_NONE,      0, 0, "Skip", 0.927f, 0.073f, 0.0f,   ABK_KEY,   0,                   -1,   0, 0, DIK_ESCAPE, "SKIP" },   /* skip (cutscene only) */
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

void android_button_default(int id, float *cx, float *cy, float *d)
{
    if (id < 0 || id >= AB_COUNT)
        return;
    if (cx)
        *cx = android_buttons[id].cx;
    if (cy)
        *cy = android_buttons[id].cy;
    if (d)
        *d = android_buttons[id].d;
}

typedef struct AndroidButtonRect {
    float x, y, w, h;   /* drawable pixels (hit rect; also what bk_buttons draws) */
    float cx, cy;       /* centre, drawable pixels */
} AndroidButtonRect;
static AndroidButtonRect android_rects[AB_COUNT];
static uint8_t android_btn_held[AB_COUNT];   /* the button is currently driven down */
static uint8_t android_btn_want[AB_COUNT];   /* a finger is on the button this frame */
static uint8_t android_btn_via_mouse[AB_COUNT];  /* this press drives the mouse button, not the key */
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
        float cx = d->cx * (float)dw, cy = d->cy * (float)dh;
        float dd = d->d;
        /* A saved custom layout (controls_layout.cfg) overrides the table
         * fractions; without one the 1:1 defaults above stand. A resized
         * diameter only applies to buttons that have one (a text button
         * such as "Map" stays text-sized). */
        float ocx, ocy, od;
        if (android_customize_override(i, &ocx, &ocy, &od)) {
            cx = ocx * (float)dw;
            cy = ocy * (float)dh;
            if (d->d > 0.0f && od > 0.0f)
                dd = od;
        }
        float w, h;
        if (dd > 0.0f) {
            w = h = dd * (float)dh;
        } else {
            /* Text button: the rect is the text plus padding (the hit area;
             * the text is centred in it, the pill outline follows the rect). */
            float tw = ((float)strlen(d->text) * 4.0f - 1.0f) * px;
            float pad = (d->pill ? 2.5f : 2.0f) * px;
            w = tw + 2.0f * pad;
            h = 5.0f * px + 2.0f * pad;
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
 * be drawn but untappable or tappable but invisible. Skip ONLY while an
 * in-engine cutscene is playing (igi_ui_state() == WINDOW_STATE_CUTSCENE,
 * state 16); Map only while the map computer is up; the full set in
 * gameplay, except the contextual hides below (RELOAD without a magazine,
 * AIM without a sight -- a query that cannot determine the weapon leaves
 * the button visible); nothing in the menus. Skip and Map never co-exist, which is
 * why they share one top-right text spot in the table. The cutscene check
 * is first: a cutscene is not gameplay (pad_in_gameplay() is state 9),
 * so without it Skip would never be visible at all. */
static int android_button_visible(int id)
{
    /* Customise mode shows every button (even Map, which gameplay hides),
     * so each one can be grabbed. */
    if (android_customize_active())
        return 1;
    /* Floating stick: while it is on and idle, the fixed stick ring is not
     * drawn at its home spot (the stick appears where the thumb lands, so
     * there is no fixed ring to show); once a floating stick is active the
     * ring IS drawn, at the anchor (android_button_to_cmd overrides its
     * rect). Customise mode above still shows it, so it can be grabbed. */
    if (id == AB_STICK && stick_floating_on && !android_stick_floating_active)
        return 0;
    if (igi_ui_state() == WINDOW_STATE_CUTSCENE)
        return id == AB_SKIP;
    if (igi_computer_active())
        return id == AB_MAP;
    if (pad_in_gameplay()) {
        /* Contextual buttons: hide only on a positive "does not apply"
         * from the weapon query (igi_controls.c). -1 (the weapon cannot
         * be determined) leaves the button visible -- never hide a button
         * on a guess. No ALT button exists in this port (AB_COUNT is
         * full at 12), so there is nothing to hide for the M203 /
         * proximity mine. */
        if (id == AB_RELOAD && igi_current_weapon_has_magazine() == 0)
            return 0;
        if (id == AB_AIM && igi_current_weapon_has_sight() == 0)
            return 0;
        return 1;
    }
    return 0;
}

/* The action names igi_controls.c resolves (its button_action_name table),
 * for Fire/Aim only: the two actions a fresh retail config binds to mouse
 * buttons, so the platform checks for a keyboard key before deciding the
 * path. Kept in sync with runtime/src/igi_controls.c by hand -- only the
 * two names are duplicated, and only to ask igi_action_key. */
static const char *android_action_name(IgiButtonAction action)
{
    switch (action) {
    case IGI_BUTTON_FIRE: return "Fire";
    case IGI_BUTTON_AIM: return "AlternateFire";
    default: return NULL;
    }
}

/* Drive one button's action down (down = 1) or up (down = 0). The path for
 * Fire/Aim is decided on the press and remembered until the release, so a
 * press/release pair can never split across the keyboard and mouse paths
 * if the bindings change mid-press. */
static void android_button_drive(int id, int down)
{
    const AndroidButtonDef *d = &android_buttons[id];
    switch (d->kind) {
    case ABK_ACTION: {
        if (id == AB_WEAPON) {
            /* Weapon: NextWeapon is the one TAP action a retail profile
             * plausibly binds to the mouse wheel, and it was the only
             * such button with no fallback when no keyboard key resolves
             * (Fire/Aim drive mouse buttons for exactly this case). The
             * fallback is decoded from the live binding by name
             * (igi_action_mouse_fallback), never a guessed sign. If the
             * name itself ever misses, drive the established bit
             * 0x00002000 (pad_defaults in igi_controls.c) directly
             * instead of a guessed fallback name. The chosen path is
             * remembered until release, like Fire/Aim. */
            static int weapon_mouse_button = -1;
            uint32_t bit = igi_action_bit("NextWeapon");
            int established = 0;
            if (!bit) {
                bit = 0x00002000u;
                established = 1;
            }
            if (down) {
                igi_controls_dump_once();
                int wheel = 0, mb = -1;
                android_btn_via_mouse[id] = 0;
                weapon_mouse_button = -1;
                if (!igi_action_key(bit) &&
                    igi_action_mouse_fallback(bit, &wheel, &mb)) {
                    android_btn_via_mouse[id] = 1;
                    weapon_mouse_button = mb;
                    if (wheel) {
                        g_mouse.dz += wheel;
                        rt_log("touch: WEAPON via wheel delta=%d (no keyboard binding)", wheel);
                    } else if (mb >= 0) {
                        pad_mouse_button(mb, 1);
                        rt_log("touch: WEAPON via mouse button=%d (no keyboard binding)", mb);
                    }
                    break;
                }
                if (established)
                    rt_log("touch: WEAPON via established bit 0x00002000 (name not in table)");
            } else if (android_btn_via_mouse[id]) {
                if (weapon_mouse_button >= 0)
                    pad_mouse_button(weapon_mouse_button, 0);
                weapon_mouse_button = -1;
                android_btn_via_mouse[id] = 0;
                break;   /* a wheel notch has no release */
            }
            if (established)
                igi_action_press(bit, down);
            else
                igi_button_action(d->action, down);
            break;
        }
        if (d->mouse_button >= 0) {
            if (down) {
                /* Fire / Aim: keyboard key first; no key (fresh retail
                 * config: mouse-bound only) -> the real mouse button. */
                const char *name = android_action_name(d->action);
                uint32_t bit = name ? igi_action_bit(name) : 0;
                uint8_t key = bit ? igi_action_key(bit) : 0;
                android_btn_via_mouse[id] = key ? 0 : 1;
            }
            if (android_btn_via_mouse[id])
                pad_mouse_button(d->mouse_button, down);
            else
                igi_button_action(d->action, down);
        } else {
            igi_button_action(d->action, down);
        }
        break;
    }
    case ABK_KEY:
        /* Menu: Escape, the game's own pause key. A plain
         * keyboard key, not a pad control. */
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
    b->pressed = android_btn_held[id] || android_customize_is_grabbed(id) ||
                 (id == AB_USE && igi_usable_nearby() == 1);
    /* USE's active state: when something is usable nearby the button draws
     * in its pressed look (darker disc, full-white icon -- bk_buttons style
     * 1 varies only `pressed`, the renderer has no glow / active state for
     * buttons). A real glow (e.g. a yellow ring) needs a render-side change
     * in render_backend.c, outside this change; until then the pressed look
     * is the only visual channel available here. -1 (undetermined) or 0
     * leaves USE exactly as it is. */
    b->style = 1;
    b->icon = d->icon;
    b->pill = d->pill;
    b->ring = d->ring;
    if (d->text)
        strncpy(b->text, d->text, sizeof(b->text) - 1);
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

/* Called once per presented frame (render_gl.c, next to the Vita's hook):
 * submit this frame's buttons to the renderer. Map only while the map
 * computer is up (so it can be tapped to close it), Skip only in a
 * cutscene, the full set in gameplay, nothing in the menus. */
void platform_android_draw_overlays(void)
{
    /* Customise mode draws the buttons even when they are turned off, so
     * the layout can be arranged before it is switched back on. */
    if (!onscreen_buttons_on && !android_customize_active())
        return;
    android_buttons_layout();
    ButtonsCmd c;
    memset(&c, 0, sizeof(c));
    for (int i = 0; i < AB_COUNT && c.n < BUTTONS_MAX; i++) {
        if (!android_button_visible(i))
            continue;
        android_button_to_cmd(i, &c.b[c.n]);
        c.n++;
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
            b->is_fire = (i == AB_FIRE);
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
static int raw_click_release_pending; /* pumps left holding a fired click whose finger already lifted */
#define RAW_CLICK_MIN_PUMPS 2
#define RAW_CLICK_MAX_PUMPS 180   /* homing+placement is multi-tick now */
#define RAW_CLICK_HOLD_PUMPS 3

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
static int raw_comp_slams_left;
static int raw_comp_phase_pumps;
static int32_t raw_comp_tx, raw_comp_ty;         /* latest finger target, game px */
static int32_t raw_comp_placed_x, raw_comp_placed_y;
static float raw_comp_acc_x, raw_comp_acc_y;     /* drag remainder, counts */
#define RAW_COMP_SLAMS 6
#define RAW_COMP_SLAM_COUNTS 512   /* 6x512 = 3072 counts/axis total */
#define RAW_COMP_PHASE_MAX_PUMPS 45

static void raw_comp_post_slam(void)
{
    g_mouse.dx -= RAW_COMP_SLAM_COUNTS;
    g_mouse.dy -= RAW_COMP_SLAM_COUNTS;
    raw_comp_phase_pumps = 0;
}

static void raw_comp_post_place(void)
{
    float cpp = at_computer_counts_per_pixel();
    g_mouse.dx += (int32_t)lroundf((float)raw_comp_tx * cpp);
    g_mouse.dy += (int32_t)lroundf((float)raw_comp_ty * cpp);
    raw_comp_placed_x = raw_comp_tx;
    raw_comp_placed_y = raw_comp_ty;
    raw_comp_phase = RAW_COMP_PLACING;
    raw_comp_phase_pumps = 0;
}

/* Advance homing/placement once per pump. A stage advances only when
 * the game has consumed its delta (g_mouse.dx/dy cleared), except that
 * extra slams may stack on a timeout -- stacking negative counts is
 * harmless (the corner clamp absorbs them), while placing on top of an
 * unconsumed slam would net out and land in the corner, so the
 * slam->place transition always waits for consumption. */
static void raw_comp_tick(void)
{
    if (raw_comp_phase == RAW_COMP_HOMING) {
        int consumed = (g_mouse.dx == 0 && g_mouse.dy == 0);
        if (consumed) {
            if (--raw_comp_slams_left > 0)
                raw_comp_post_slam();
            else
                raw_comp_post_place();
        } else if (++raw_comp_phase_pumps >= RAW_COMP_PHASE_MAX_PUMPS &&
                   raw_comp_slams_left > 1) {
            raw_comp_slams_left--;
            raw_comp_post_slam();
        }
    } else if (raw_comp_phase == RAW_COMP_PLACING) {
        if (g_mouse.dx != 0 || g_mouse.dy != 0)
            return;   /* placement not consumed yet */
        if (raw_comp_tx != raw_comp_placed_x || raw_comp_ty != raw_comp_placed_y) {
            /* Finger moved while placing: correct from the placed point. */
            float cpp = at_computer_counts_per_pixel();
            g_mouse.dx += (int32_t)lroundf((float)(raw_comp_tx - raw_comp_placed_x) * cpp);
            g_mouse.dy += (int32_t)lroundf((float)(raw_comp_ty - raw_comp_placed_y) * cpp);
            raw_comp_placed_x = raw_comp_tx;
            raw_comp_placed_y = raw_comp_ty;
            raw_comp_phase_pumps = 0;
        } else {
            raw_comp_phase = RAW_COMP_SETTLED;
        }
    }
}

static int raw_menu_active(void)
{
    /* While customising, the touch layer owns every finger: the menu behind
     * takes no taps, so no menu item can fire under the overlay. */
    if (android_customize_active())
        return 0;
    /* The map computer is raw too: its cursor moves by relative motion
     * only, so the same delta feed that drives menus drives it. The
     * Map button (tap it to close the computer) is handled separately
     * in handle_event -- it is a real button, not a mouse click -- so
     * the raw bridge must not swallow a tap that lands on it. */
    if (igi_computer_active())
        return 1;
    /* Never during a cutscene: the cutscene is routed through the touch
     * layer (front_touch, mode 1) so the Skip button can be hit-tested.
     * Without this guard a cutscene tap would ALSO land as a raw left
     * mouse click at the tap point (raw_menu_place + pad_mouse_button),
     * on top of the Skip Escape -- and igi_menu_cursor() already returns
     * 0 in a cutscene, so the raw path has no cursor to place anyway. */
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
        /* Homing placement (see the raw_comp_* note above): never anchor
         * on g_mouse or the menu cursor -- neither is the crosshair. */
        g_mouse.x = gx;
        g_mouse.y = gy;
        if (is_down) {
            if (raw_menu_button_down) {       /* supersede a held click */
                pad_mouse_button(0, 0);
                raw_menu_button_down = 0;
                raw_click_release_pending = 0;
            }
            raw_comp_tx = gx;
            raw_comp_ty = gy;
            raw_comp_acc_x = raw_comp_acc_y = 0.0f;
            raw_comp_slams_left = RAW_COMP_SLAMS;
            raw_comp_phase = RAW_COMP_HOMING;
            raw_comp_post_slam();
        } else if (raw_comp_phase == RAW_COMP_SETTLED) {
            /* Drag-follow: incremental and anchor-free, remainder kept
             * so slow drags do not lose sub-count motion. */
            float cpp = at_computer_counts_per_pixel();
            raw_comp_acc_x += (float)(gx - raw_comp_tx) * cpp;
            raw_comp_acc_y += (float)(gy - raw_comp_ty) * cpp;
            int32_t mx = (int32_t)raw_comp_acc_x, my = (int32_t)raw_comp_acc_y;
            raw_comp_acc_x -= (float)mx;
            raw_comp_acc_y -= (float)my;
            g_mouse.dx += mx;
            g_mouse.dy += my;
            raw_comp_tx = gx;
            raw_comp_ty = gy;
        } else {
            raw_comp_tx = gx;   /* retarget; placement uses the latest */
            raw_comp_ty = gy;
        }
        return;
    }
    /* Menu: relative delta only, like the Vita front touch: the game's
     * menu cursor moves by relative DirectInput motion, so feed it the
     * delta from where the cursor is (game cursor + motion not yet
     * read) to the tap point. Do NOT post WM_MOUSEMOVE as well --
     * posting it double-applies the move and overshoots (that was the
     * stutter), and do NOT write the cursor directly (the game
     * overwrites it from its own cursor each tick, so a direct write
     * is undone and flickers). The Win32 mouse position (g_mouse) is
     * still set, so a button press lands at the tap point. */
    raw_target_gx = gx;
    raw_target_gy = gy;
    raw_target_valid = 1;
    /* While a previous delta is still unread, do not re-place on
     * motion: the cursor read is then stale (the game has not moved
     * the cursor by the pending delta yet, and it scales the motion
     * it reads), so correcting against it stacks deltas and the
     * cursor oscillates around the finger -- the hold stutter. The
     * next motion after the game consumes the delta places from the
     * cursor's real position, so the cursor tracks the finger in
     * game-tick steps with no jitter. Finger-down always places. */
    if (!is_down && (g_mouse.dx != 0 || g_mouse.dy != 0)) {
        g_mouse.x = gx;
        g_mouse.y = gy;
        return;
    }
    int32_t cx, cy;
    int cursor_ok = igi_menu_cursor(&cx, &cy);
    if (cursor_ok) {
        cx += g_mouse.dx;
        cy += g_mouse.dy;
    } else {
        cx = g_mouse.x;
        cy = g_mouse.y;
    }
    if (is_down) {
        float sx, sy, ox, oy;
        render_backend_menu_transform(&sx, &sy, &ox, &oy);
        rt_log("touch: RAW menu place gx=%d gy=%d cursor_ok=%d cursor=%d,%d pending=%d,%d scale=%.3f,%.3f off=%.1f,%.1f",
               gx, gy, cursor_ok, cx, cy, g_mouse.dx, g_mouse.dy, sx, sy, ox, oy);
    }
    g_mouse.dx += gx - cx;
    g_mouse.dy += gy - cy;
    g_mouse.x = gx;
    g_mouse.y = gy;
}

/* Menu cursor servo, once per pump while the raw finger is held: after
 * the game consumes a placed delta, re-feed the residual to the finger
 * target. The menu scales the motion it reads by an unproven gain k;
 * a single full-gap delta lands at k*gap, and without re-feeding a
 * held-still finger never corrects (no motion events arrive). Residual
 * re-feed on consumption converges for any 0<k<2, relative-delta only,
 * no WM_MOUSEMOVE, no direct cursor write. Gated to the owning finger
 * being down so it can never steer after release or against a mouse. */
static void raw_menu_service(void)
{
    if (raw_finger_id < 0 || !raw_target_valid || igi_computer_active())
        return;
    if (g_mouse.dx != 0 || g_mouse.dy != 0)
        return;   /* previous delta not consumed yet */
    int32_t cx, cy;
    if (!igi_menu_cursor(&cx, &cy))
        return;
    int32_t ex = raw_target_gx - cx, ey = raw_target_gy - cy;
    if (ex >= -1 && ex <= 1 && ey >= -1 && ey <= 1)
        return;   /* on target (1 game px deadband) */
    g_mouse.dx += ex;
    g_mouse.dy += ey;
    g_mouse.x = raw_target_gx;
    g_mouse.y = raw_target_gy;
}

/* 1 when a normalised touch point (nx, ny) lands on the Map button's
 * rect (drawable pixels, with the same 15% pad the touch layer uses).
 * Only used while the map computer is up and raw: the Map button is a
 * real button (tap it to close the computer), not a mouse click, so a
 * tap on it must drive the button instead of landing as a raw click on
 * the map underneath. */
static int raw_on_map_button(float nx, float ny)
{
    float rx, ry, rw, rh;
    if (!android_button_rect(AB_MAP, &rx, &ry, &rw, &rh))
        return 0;
    int dw, dh;
    platform_get_drawable_size(&dw, &dh);
    float px = nx * (float)dw, py = ny * (float)dh;
    float padx = rw * 0.15f, pady = rh * 0.15f;
    return px >= rx - padx && px < rx + rw + padx &&
           py >= ry - pady && py < ry + rh + pady;
}

static void front_touch(void)
{
    /* Release TAP buttons whose ~100 ms hold has expired (see
     * android_button_set / android_tap_tick). Runs even with touch off. */
    android_tap_tick();
    if (!front_touch_on)
        return;
    /* Customise Controls: the touch layer is owned by the customise module
     * (drag a button to move it, pinch one to resize it, tap the menu button
     * or BACK to save and leave). The menu behind stays up but takes no
     * input, and at_poll does not run, so no game action can fire while
     * customising. On entry, drop everything the old mode held, so nothing
     * sticks. */
    static int customising = 0;
    if (android_customize_active()) {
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
        /* A cutscene is NOT gameplay (state 16, not 9) and NOT a menu
         * (igi_menu_cursor() returns 0 there), but the touch layer must
         * still run: android_button_visible() shows ONLY Skip in a
         * cutscene, and at_poll hit-tests only visible buttons, so the
         * Skip tap reaches android_button_set while every other button
         * is untappable. Without this, front_touch returned early in
         * mode 0 and Skip could never fire -- the button would draw but
         * no tap would ever reach it. A finger landing anywhere else in
         * a cutscene becomes an aim finger (mouse motion the game
         * almost certainly ignores mid-cutscene); that is unproven, see
         * GAPS.md. Entering a cutscene keeps mode 1, so no mode-change
         * release fires; at_poll releases buttons that just went
         * invisible, except a FIRE finger held across the cutscene start
         * keeps its role (touch-layer behaviour, unchanged). */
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
    /* Deferred computer click: fire it once the cursor has had time to
     * move to the tap point (see the state note above), then release it
     * a few pumps later if the finger already lifted, so the game's
     * 30 Hz tick still sees the press. */
    if (raw_click_release_pending > 0) {
        if (--raw_click_release_pending == 0) {
            pad_mouse_button(0, 0);
            raw_menu_button_down = 0;
        }
    }
    raw_comp_tick();
    if (mode == 0)
        raw_menu_service();
    if (raw_click_pending) {
        raw_click_pumps++;
        int delta_read = (g_mouse.dx == 0 && g_mouse.dy == 0);
        if ((raw_comp_phase == RAW_COMP_SETTLED && delta_read &&
             raw_click_pumps >= RAW_CLICK_MIN_PUMPS) ||
            raw_click_pumps >= RAW_CLICK_MAX_PUMPS) {
            pad_mouse_button(0, 1);
            raw_menu_button_down = 1;
            raw_click_pending = 0;
            rt_log("touch: RAW computer click fired pumps=%d delta_read=%d",
                   raw_click_pumps, delta_read);
            /* Servo diagnostic: does WINDOW_MOUSE secretly track the
             * crosshair? Values settling near tx,ty after placement
             * would mean a position read exists; ok=0 or stale values
             * confirm it does not (see the raw_comp_* note). */
            {
                int32_t mcx = -1, mcy = -1;
                int mc_ok = igi_menu_cursor(&mcx, &mcy);
                rt_log("touch: RAW computer diag tx=%d ty=%d phase=%d menu_cursor ok=%d %d,%d g_mouse=%d,%d",
                       raw_comp_tx, raw_comp_ty, raw_comp_phase, mc_ok, mcx, mcy,
                       g_mouse.x, g_mouse.y);
            }
            if (!raw_click_finger_down)
                raw_click_release_pending = RAW_CLICK_HOLD_PUMPS;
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
        }
        break;
    case SDL_APP_DIDENTERFOREGROUND:
        if (atomic_exchange(&g_suspended, 0)) {
            rt_log("android: foregrounded -- continuing");
            dsound_audio_pause(0);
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
        at_finger_down(e->tfinger.fingerId, e->tfinger.x, e->tfinger.y, dw, dh);
        rt_log("touch: FINGERDOWN id=%lld x=%.3f y=%.3f dw=%d dh=%d", (long long)e->tfinger.fingerId, e->tfinger.x, e->tfinger.y, dw, dh);
        /* Map computer + raw: a tap on the Map button closes the
         * computer (a real button), so it must drive the button, not
         * land as a raw mouse click on the map underneath. Every other
         * computer tap goes raw. */
        if (igi_computer_active() && raw_on_map_button(e->tfinger.x, e->tfinger.y)) {
            android_button_set(AB_MAP, 1);
            rt_log("touch: RAW computer Map button down");
            break;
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
                pad_mouse_button(0, 1);
                raw_menu_button_down = 1;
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
        at_finger_up(e->tfinger.fingerId);
        rt_log("touch: FINGERUP id=%lld", (long long)e->tfinger.fingerId);
        if (raw_finger_id == e->tfinger.fingerId) {
            if (raw_click_pending)
                raw_click_finger_down = 0;   /* the deferred click still fires on schedule */
            if (raw_menu_button_down) {
                pad_mouse_button(0, 0);
                raw_menu_button_down = 0;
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
