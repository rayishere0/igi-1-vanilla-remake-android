/* Android implementation of the platform layer (SDL2).
 *
 * SDL2's Android port owns the window, the OpenGL ES context, the audio
 * device, the activity lifecycle and the input (hardware keyboard, Bluetooth
 * / USB game controller, touchscreen, Bluetooth mouse). The game's fixed
 * function desktop GL runs on top of that context through gl4es (see
 * ANDROID_PLAN.md) -- the same role vitaGL plays on the Vita, so the
 * renderer (render_gl.c / render_backend.c) is unchanged.
 *
 * Controls (clean rewrite, 2026-12-06; the old file's pad-key table, the
 * Aim rewire and the menu-row widening are gone -- see the notes in each
 * section):
 *   - Bluetooth / USB keyboard: the shared SDL scancode tables
 *     (platform_common.c), exactly like the desktop build.
 *   - Bluetooth / USB game controller (SDL_GameController): buttons and both
 *     sticks drive the pad controls (pad_input.h), the same mapping the Vita
 *     uses, so Options -> Controls bindings apply. (The physical controller
 *     path is unchanged by this rewrite; only the ON-SCREEN buttons moved
 *     off the pad controls.)
 *   - Touchscreen: on-screen buttons + virtual joystick (below), a drag
 *     aims (relative mouse look) and a tap clicks in the menus; SPLIT mode
 *     (igi.cfg touch_mode=split) makes the left half a virtual movement
 *     stick and the right half the aim pad when the buttons are off. The
 *     translation follows the Vita's front_touch logic
 *     (shim/src/platform_vita.c).
 *   - Bluetooth / USB mouse: relative motion and buttons, like the desktop.
 *
 * On-screen buttons (layout 1:1 from Ray's screenshot, parent conversation
 * 2026-12-06 01:23 IST, image-416dfcc9.png, cropped 1280x720; the old
 * repo's button table supplies the fractions and diameters, the screenshot
 * wins on any conflict): hamburger top-left for the pause menu, "Map" text
 * top-right, virtual joystick bottom-left, LARGE circular FIRE bottom-right,
 * AIM / SPRINT / USE in a vertical column on the right, WEAPON / RELOAD /
 * JUMP in a small cluster below Fire. Plain subtle white thin outlines, no
 * padding, no glow, no glass. Drawn by the game's own HUD (bk_buttons
 * style 1) via platform_android_draw_overlays(), hit-tested against the
 * same rects. No Goggles/Binoculars button is drawn (none is visible in
 * the screenshot) and there is NO separate Crouch button in this layout
 * (the old file had none either -- only a stale comment claiming a stance
 * control; see the Crouch note in the button table). The perf overlay
 * ("fps: 30.04") and the cropped debug text ("Z YT") are not buttons.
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
 * Menus: raw touches, no cursor steering, no deferred click. A tap is
 * converted through to_game() -- render_backend_menu_transform(), the SAME
 * transform the backend draws the menu with, so drawing and hit-testing
 * cannot drift -- then menu_tap_activate() presses the widget under it
 * (exact containment + 8px margin, nothing wider: a tap on the side bars
 * outside the menu rect activates nothing). A tap hitting no widget does
 * NOTHING. The seek + deferred-click machinery stays map-computer-only.
 *
 * Customise Controls: the pause-menu entry calls Android_EnterCustomise
 * (runtime/src/android_customise.c), which sets g_customise_mode; this
 * file's customise branch then lets the finger drag buttons to move them
 * and long-press ~0.6 s + drag the bottom-right handle to resize, saving
 * controls_layout.cfg. The thunk and the probe hookup live in
 * android_customise.c; this file only owns the layout table, the
 * load/save and the touch branch.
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
#include "android_customise.h"
#include "android_settings.h"
#include "android_startup.h"
#include "bench.h"
#include "gyro_settings.h"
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
static int android_pad_connected(void);   /* 1 while an SDL_GameController is open */
static void controller_open(int device_index);
static void gyro_open(void);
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
static float stick_sensitivity = 1.0f;
/* The visible on-screen buttons (drawn by the game's own HUD).
 * On by default (igi.cfg onscreen_buttons=0 turns them off); the layout,
 * drawing (bk_buttons style 1) and hit-testing are the "on-screen touch
 * buttons + Skip" section below.
 *
 * TOUCH-CONTROL DESIGN (Ray, 2026-12-04; reference
 * workspace/user/media_library/image/image-18d6a48c.png, re-measured
 * against image-416dfcc9.png 2026-12-06 -- IGI on a phone, snowy
 * mission). NOTHING fancy: subtle white only, no extra padding, no
 * heavy backgrounds, no glass, no glow, plain and simple, 1:1 with the
 * image. Layout (landscape): top-left a small hamburger/menu icon (thin
 * white outline); top-right plain white "Map" text; left side a white
 * circular joystick; right side a large circular fire button with a
 * bullet icon, a crosshair/aim button, a running-man (sprint) icon, a
 * door/use icon, and a small bottom-right cluster (jump, reload, next
 * weapon) -- all thin white outlines, semi-transparent, minimal. Do NOT
 * reuse the Vita's button look (semi-transparent rounded rects with a
 * one-letter label); the Android controls use this reference style
 * instead. Do not invent a different control style. */
static int onscreen_buttons_on;

/* Custom touch layout: load the saved button positions/sizes at startup;
 * defined in the on-screen-buttons section below. */
void android_customise_load_layout(void);

/* (Re-)read the settings and apply them to the input state. */
static void platform_android_apply_settings(void)
{
    android_settings_init();
    front_touch_on = android_settings_front_touch();
    touch_mode = android_settings_touch_mode();
    stick_sensitivity = android_settings_stick_sensitivity();
    onscreen_buttons_on = android_settings_onscreen_buttons();
    rt_log("android: touch %s, mode %s, stick sensitivity x%.2f, on-screen buttons %s",
           front_touch_on ? "on" : "off", touch_mode == PAD_TOUCH_SPLIT ? "split" : "drag",
           (double)stick_sensitivity, onscreen_buttons_on ? "on" : "off");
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
    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_AUDIO | SDL_INIT_EVENTS | SDL_INIT_TIMER |
                 SDL_INIT_GAMECONTROLLER | SDL_INIT_SENSOR) != 0)
        rt_fatal(NULL, "SDL_Init: %s", SDL_GetError());
    platform_android_apply_settings();
    android_customise_load_layout();   /* custom touch layout, if one was saved */
    gyro_open();   /* P1-1: the gyroscope, off by default (gyro_enabled) */
    /* P2-6: a pad already connected at launch is latched. SDL also sends
     * CONTROLLERDEVICEADDED for pre-connected controllers during init; the
     * scan below is belt-and-braces so the launch pad is open even if that
     * event was consumed before the pump started. */
    for (int i = 0; i < SDL_NumJoysticks(); i++) {
        if (SDL_IsGameController(i)) {
            controller_open(i);
            break;
        }
    }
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
        const char *vs = getenv("IGI_VSYNC");
        SDL_GL_SetSwapInterval(vs && vs[0] == '0' ? 0 : 1);
        gl_ready = 1;
        /* First video-mode set: the startup sequence (splash + intro video,
         * both skippable) runs here, before the game shows its menu. It
         * makes the context current, plays, then releases it, so the
         * render thread can take it over. Runs once (android_startup_run
         * is a no-op after the first call). */
        android_startup_run();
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
    float scale, ox, oy;
    render_backend_menu_transform(&scale, &ox, &oy);
    if (scale <= 0.0f)
        scale = 1.0f;
    int x = (int)(((float)dx - ox) / scale);
    int y = (int)(((float)dy - oy) / scale);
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

/* ---- on-screen touch buttons + Skip ----------------------------------------
 * Ray's 1:1 design (ANDROID_PLAN.md §9; reference image-416dfcc9.png).
 * ONE overlay/button system for the gameplay controls and the Skip button:
 * the platform builds the layout (drawable pixels) from one table of
 * fractions, submits it once per presented frame with
 * render_onscreen_buttons (drawn over the HUD by the renderer, bk_buttons
 * style 1: thin white circle outlines + line icons, plain white text, no
 * fill, no background, no glow), and hit-tests the same rects in the touch
 * code. The startup sequence (splash + intro video) reuses this exact
 * system for its Skip button (same button, same drawing, same rect).
 *
 * The buttons drive the game's own actions through igi_button_action()
 * (runtime/src/igi_controls.c, OpenIGI defaults -- see the file header).
 * There is NO pad-control key table in this file: no button goes through
 * a pad control, and nothing here adds, replaces or rewrites bindings.
 * HOLD vs TAP is this file's job (see android_button_set):
 *   HOLD: the action is held while the finger is down (Fire, Aim, Menu,
 *     Skip, joystick has no action).
 *   TAP: one ~100 ms press per fresh finger-down (Reload, Jump, Use,
 *     Weapon, Map, Sprint). The key is held for ~100 ms so the game's
 *     30 Hz tick sees it (OpenIGI GamepadEdgeHoldMilliseconds); the
 *     release is done by android_tap_tick() in front_touch(), even if the
 *     finger already lifted, and a finger held past the deadline does NOT
 *     re-press (the game toggles Crouch/Sprint/Map on the press, so a
 *     hold must not repeat).
 *
 * CROUCH (P1-4): Ray wants a Crouch button, so this layout HAS one -- a
 * plain white "Crouch" text button (bare text, like "Map") just right of
 * the joystick, in the same thin-white style. There is no stance-figure
 * icon in the renderer's icon set (AND_ICON_* has no crouch icon), so it
 * is text until a renderer-side icon exists; the placement is Ray's call
 * to adjust. The action exists -- igi_button_action(IGI_BUTTON_CROUCH)
 * drives "Crouch" as a TAP (the game toggles stand/crouch on the press)
 * -- and leaving Play clears the toggle (android_buttons_release_all on
 * every mode change). Binoculars has an action but no button, and there
 * is still no Peek / ZoomIn / ZoomOut / left-Fire button: Ray has not
 * decided those, so they are pending his call, not invented here.
 *
 * SPRINT is the one mapping NOT from OpenIGI (its TouchButton enum has no
 * Sprint) and drives ToggleWalkRun as a TAP; each tap flips walk/run.
 *
 * FIRE / AIM mouse fallback (see android_button_drive): a fresh retail
 * config binds Fire and AlternateFire to mouse buttons only, so they have
 * no keyboard key and igi_action_press would do nothing. When
 * igi_action_key resolves no key for the action, the button drives the
 * real mouse button instead (pad_mouse_button: left = Fire, right = Aim).
 * Decided per press from the resolved key -- never from an assumed
 * binding-table device value -- and the chosen path is remembered until
 * release so a press/release pair can never split across paths. */

#define AND_UI_CUTSCENE 16u   /* igi_ui_state() while an in-engine cutscene plays */
#define DIK_ESCAPE 0x01u      /* DirectInput code for Escape */
#define DIK_LEFT 0xCBu       /* DirectInput code for Left Arrow (menu value widgets) */
#define DIK_RIGHT 0xCDu      /* DirectInput code for Right Arrow (menu value widgets) */
#define TAP_HOLD_MS 100u     /* TAP buttons: hold the synthetic key ~100 ms */

enum AndroidButtonId {
    AB_MENU, AB_MAP, AB_STICK, AB_FIRE, AB_AIM, AB_SPRINT, AB_JUMP, AB_RELOAD, AB_USE, AB_WEAPON,
    AB_CROUCH,   /* P1-4: plain "Crouch" text, just right of the joystick (Ray's call on placement) */
    AB_SKIP,   /* cutscenes only (and the startup splash/video) */
    AB_COUNT
};
enum AndroidButtonKind { ABK_ACTION, ABK_KEY, ABK_STICK };
typedef struct AndroidButtonDef {
    uint8_t icon;       /* AND_ICON_* (render_backend.h), 0 = text only */
    uint8_t pill;       /* text in a thin outline ("Skip"); 0 = bare text ("Map") */
    uint8_t ring;       /* draw the thin circle outline around the icon (0 = bare icon: hamburger, joystick) */
    const char *text;   /* "Map", "Skip", or NULL for icon buttons */
    float cx, cy;       /* centre, fractions of drawable width / height */
    float d;            /* diameter, fraction of drawable height (0 = text-sized) */
    int kind;           /* ABK_ACTION / ABK_KEY / ABK_STICK */
    IgiButtonAction action;   /* ABK_ACTION: the game action (igi_controls.h) */
    int mouse_button;   /* ABK_ACTION, Fire/Aim only: pad_mouse_button button when the action
                           has no keyboard key (-1 = keyboard only, never a mouse button) */
    int tap;            /* ABK_ACTION: 1 = TAP (~100 ms per fresh press), 0 = HOLD */
    uint8_t dik;        /* ABK_KEY: the DirectInput code (Escape) */
} AndroidButtonDef;
/* Layout (landscape, fractions of the drawable), from the old repo's
 * button table (measured 1:1 from the reference image-94cd741d.png, the
 * snowy-mission phone shot) against Ray's 2026-12-06 screenshot
 * image-416dfcc9.png (cropped 1280x720 -- absolute fractions cannot be
 * read off the crop directly, so the table stands and the screenshot
 * governs the arrangement). Hamburger top-left (bare lines, no ring);
 * "Map" top-right (bare text); bottom-left joystick; right side a LARGE
 * fire circle (diagonal bullet) with the aim crosshair above it, the
 * door/use icon above that on the right edge at mid-height, and the jump
 * figure below the aim; a small bottom-right cluster along the very
 * bottom edge (next weapon, reload, sprint). Fire is the largest button.
 * Skip shares Map's top-right spot but never shows at the same time.
 *
 * NOTE -- joystick size: the task text calls the joystick a "large
 * circle", but the old measured table has it small (d 0.063 of drawable
 * height, ~68 px on a 1080p drawable, vs Fire 0.133). The table value is
 * kept -- it was measured 1:1 from the earlier reference -- and the
 * discrepancy is flagged for Ray to confirm on device; if the joystick
 * reads small next to Fire, grow d (0.10-0.12 keeps it below Fire).
 *
 * The table is MUTABLE (not const): the custom touch layout
 * (<storage>/controls_layout.cfg) overrides cx/cy/d at startup, and
 * customise mode edits the entries in place. It is initialised with the
 * 1:1 defaults, which are the fallback for any button missing from the
 * file. android_buttons_layout() reads this table, so an override changes
 * the layout, hit-testing and drawing all at once. */
static AndroidButtonDef android_buttons[AB_COUNT] = {
    /*                          icon                    pill ring text    cx      cy      d       kind        action                 mouse tap dik */
    { AND_ICON_HAMBURGER, 0, 0, NULL,   0.030f, 0.061f, 0.050f, ABK_KEY,   0,                   -1,   0, DIK_ESCAPE },   /* menu */
    { AND_ICON_NONE,      0, 0, "Map",  0.927f, 0.073f, 0.0f,   ABK_ACTION, IGI_BUTTON_MAP,    -1,   1, 0 },          /* map */
    { AND_ICON_STICK,     0, 0, NULL,   0.139f, 0.877f, 0.063f, ABK_STICK, 0,                   -1,   0, 0 },          /* joystick */
    { AND_ICON_BULLET,    0, 1, NULL,   0.867f, 0.758f, 0.133f, ABK_ACTION, IGI_BUTTON_FIRE,    0,   0, 0 },          /* fire */
    { AND_ICON_CROSSHAIR, 0, 1, NULL,   0.961f, 0.645f, 0.093f, ABK_ACTION, IGI_BUTTON_AIM,     1,   0, 0 },          /* aim */
    { AND_ICON_RUN,       0, 1, NULL,   0.920f, 0.947f, 0.085f, ABK_ACTION, IGI_BUTTON_SPRINT, -1,   1, 0 },          /* sprint */
    { AND_ICON_JUMP,      0, 1, NULL,   0.970f, 0.795f, 0.079f, ABK_ACTION, IGI_BUTTON_JUMP,   -1,   1, 0 },          /* jump */
    { AND_ICON_RELOAD,    0, 1, NULL,   0.855f, 0.948f, 0.079f, ABK_ACTION, IGI_BUTTON_RELOAD, -1,   1, 0 },          /* reload */
    { AND_ICON_USE,       0, 1, NULL,   0.962f, 0.493f, 0.086f, ABK_ACTION, IGI_BUTTON_USE,    -1,   1, 0 },          /* use */
    { AND_ICON_WEAPON,    0, 1, NULL,   0.798f, 0.947f, 0.079f, ABK_ACTION, IGI_BUTTON_WEAPON, -1,   1, 0 },          /* weapon */
    { AND_ICON_NONE,      0, 0, "Crouch", 0.215f, 0.877f, 0.0f, ABK_ACTION, IGI_BUTTON_CROUCH, -1,   1, 0 },          /* crouch (P1-4) */
    { AND_ICON_NONE,      1, 0, "Skip", 0.927f, 0.073f, 0.0f,   ABK_KEY,   0,                   -1,   0, DIK_ESCAPE },   /* skip */
};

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
        float w, h;
        if (d->d > 0.0f) {
            w = h = d->d * (float)dh;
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

/* 1 when this button is in the currently visible set. The single source of
 * truth, used by both the drawing and the hit-testing, so a button can never
 * be drawn but untappable or tappable but invisible. Skip and Map share the
 * top-right spot but never show together. */
static int android_button_visible(int id)
{
    /* P1-9: while a pad is connected the touch HUD is hidden (the pad's own
     * controls do the same jobs: Start pauses/skips, Back toggles the map).
     * The customiser is the exception: its buttons must stay visible so the
     * layout can still be edited with a pad connected. */
    if (android_pad_connected() && !g_customise_mode)
        return 0;
    if (igi_ui_state() == AND_UI_CUTSCENE)
        return id == AB_SKIP;
    if (igi_computer_active())
        return id == AB_MAP;
    if (pad_in_gameplay())
        return id != AB_SKIP;
    return 0;
}

/* The visible button a drawable point is inside, or -1. Nearest centre,
 * not first match in enum order -- when two buttons are close, a tap near
 * the boundary must land on the button the finger is actually on, not the
 * earlier-enum one whose padded rect also contains the point.
 *
 * P1-4 hit slack: the old port hits a round button within radius x 1.15
 * (TouchControls.TouchButtonSpot.Hit). The fresh rects are the button's
 * diameter d, padded by 10% of w on each side, so the hit half-extent is
 * 0.5d + 0.1d = 0.60d -- MORE than the old 1.15 x (d/2) = 0.575d along
 * each axis, i.e. the fresh rect CONTAINS the old hit circle. The only
 * extra area is the rect's corners (out to ~0.85d diagonally, where the
 * old circle stops); the nearest-centre rule above resolves those, and
 * the buttons are spaced wider than the sum of two hit extents (e.g. Fire
 * to Aim is ~257 px on a 2400x1080 drawable, vs 86 + 60 px of hit
 * extent), so a corner tap cannot steal a neighbouring button. The 10%
 * pad + nearest-centre is therefore equivalent-or-more-generous, and the
 * rects are left as they are. */
static int android_button_hit(float x, float y)
{
    int best = -1;
    float best_d2 = 1e30f;
    for (int i = 0; i < AB_COUNT; i++) {
        if (!android_button_visible(i))
            continue;
        const AndroidButtonRect *r = &android_rects[i];
        float padx = r->w * 0.10f, pady = r->h * 0.10f;
        if (x < r->x - padx || x >= r->x + r->w + padx ||
            y < r->y - pady || y >= r->y + r->h + pady)
            continue;
        float dx = x - (r->x + r->w * 0.5f), dy = y - (r->y + r->h * 0.5f);
        float d2 = dx * dx + dy * dy;
        if (d2 < best_d2) {
            best_d2 = d2;
            best = i;
        }
    }
    return best;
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
        /* Menu / Skip: Escape, the game's own pause/skip key. A plain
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
    b->pressed = android_btn_held[id];
    b->style = 1;
    b->icon = d->icon;
    b->pill = d->pill;
    b->ring = d->ring;
    if (d->text)
        strncpy(b->text, d->text, sizeof(b->text) - 1);
    if (id == AB_STICK) {
        b->kx = android_stick_kx;
        b->ky = android_stick_ky;
    }
}

/* The Skip button's rect, for the startup sequence (splash + intro video),
 * which hit-tests the same button before the game loop runs. */
void android_skip_button_rect(float *x, float *y, float *w, float *h)
{
    android_buttons_layout();
    *x = android_rects[AB_SKIP].x;
    *y = android_rects[AB_SKIP].y;
    *w = android_rects[AB_SKIP].w;
    *h = android_rects[AB_SKIP].h;
}

/* Fill a ButtonsCmd with just the Skip button (pressed = held), for the
 * startup sequence's own drawing. The in-game cutscene Skip uses the same
 * button through platform_android_draw_overlays below. */
void android_skip_buttons_cmd(ButtonsCmd *c, int pressed)
{
    android_buttons_layout();
    memset(c, 0, sizeof(*c));
    android_button_to_cmd(AB_SKIP, &c->b[0]);
    c->b[0].pressed = pressed ? 1 : 0;
    c->n = 1;
}

/* ---- Customise Controls --------------------------------------------------
 * The pause menu's "Customise Controls" entry sets g_customise_mode (via the
 * Android_EnterCustomise script function, runtime/src/android_customise.c);
 * front_touch() then enters this branch instead of the normal gameplay/menu
 * branch. The buttons are drawn over dimmed gameplay; dragging a button
 * moves it; a ~0.6 s long-press on a button shows a resize handle at its
 * bottom-right corner, and dragging (outward from the button) resizes it.
 * The joystick can be moved and resized the same way. While in customise
 * mode the buttons do NOT trigger game actions. The layout is saved to
 * <storage>/controls_layout.cfg on Done / Back / drag-end, and loaded at
 * startup (overriding the 1:1 defaults). The thunk, the probe hookup and
 * g_customise_mode live in android_customise.c; this file owns the layout
 * table, the load/save and this touch branch. */

/* P1-8: the on-screen buttons' opacity (old port default 0.75, range
 * 0.2-1.0, cycled by the customiser's Opacity pill). It is stored, cycled
 * and persisted here, but NOT applied yet: the renderer draws the buttons
 * at a fixed opacity (bk_buttons has no opacity input -- OnscreenButton
 * carries none), so applying it needs a renderer-side field (a follow-up
 * for whoever owns render_backend.h/.c), not a change in this file. */
static float customise_opacity = 0.75f;

/* Short names for the layout file (one line per button: "FIRE 0.867 0.758
 * 0.133"). AB_SKIP is not customisable (fixed top-right, cutscenes only).
 * A saved file from the old layout may contain a GOGGLES line; it is
 * ignored (no such button in this table). */
static const char *android_button_file_name(int id)
{
    switch (id) {
    case AB_MENU: return "MENU";
    case AB_MAP: return "MAP";
    case AB_STICK: return "STICK";
    case AB_FIRE: return "FIRE";
    case AB_AIM: return "AIM";
    case AB_SPRINT: return "SPRINT";
    case AB_JUMP: return "JUMP";
    case AB_RELOAD: return "RELOAD";
    case AB_USE: return "USE";
    case AB_WEAPON: return "WEAPON";
    case AB_CROUCH: return "CROUCH";
    default: return NULL;
    }
}

static int android_button_file_id(const char *name)
{
    for (int i = 0; i < AB_COUNT; i++) {
        const char *n = android_button_file_name(i);
        if (n && strcmp(n, name) == 0)
            return i;
    }
    return -1;
}

/* Load the saved layout at startup, overriding the 1:1 defaults in
 * android_buttons[]. A missing file (or a missing button in it) leaves that
 * button at its default. Values are clamped so a corrupt file cannot place
 * buttons off-screen. The file also carries the customiser's opacity
 * ("OPACITY 0.75", P1-8); a missing line leaves the 0.75 default. */
void android_customise_load_layout(void)
{
    const char *path = android_controls_path();
    if (!path)
        return;
    FILE *f = fopen(path, "r");
    if (!f)
        return;   /* no saved layout: the 1:1 defaults stand */
    int loaded = 0;
    char line[128];
    while (fgets(line, sizeof(line), f)) {
        if (strncmp(line, "OPACITY", 7) == 0) {
            float op = 0.0f;
            if (sscanf(line + 7, "%f", &op) == 1) {
                if (op < 0.2f) op = 0.2f; else if (op > 1.0f) op = 1.0f;
                customise_opacity = op;
            }
            continue;
        }
        char name[32];
        float cx, cy, d;
        if (sscanf(line, "%31s %f %f %f", name, &cx, &cy, &d) != 4)
            continue;
        int id = android_button_file_id(name);
        if (id < 0)
            continue;
        if (cx < 0.0f) cx = 0.0f; else if (cx > 1.0f) cx = 1.0f;
        if (cy < 0.0f) cy = 0.0f; else if (cy > 1.0f) cy = 1.0f;
        if (d < 0.04f) d = 0.04f; else if (d > 0.20f) d = 0.20f;
        android_buttons[id].cx = cx;
        android_buttons[id].cy = cy;
        android_buttons[id].d = d;
        loaded++;
    }
    fclose(f);
    if (loaded > 0)
        rt_log("android: custom controls layout loaded (%d buttons) from %s", loaded, path);
}

/* Write the current layout (all customisable buttons) to the file. */
static void android_customise_save_layout(void)
{
    const char *path = android_controls_path();
    if (!path)
        return;
    FILE *f = fopen(path, "w");
    if (!f) {
        rt_log("android: cannot save controls layout to %s", path);
        return;
    }
    /* P1-8: the opacity first (the old port's touch_layout.json does the
     * same), then one line per button. The file stays controls_layout.cfg. */
    fprintf(f, "OPACITY %.2f\n", (double)customise_opacity);
    for (int i = 0; i < AB_COUNT; i++) {
        const char *name = android_button_file_name(i);
        if (!name)
            continue;
        fprintf(f, "%s %.3f %.3f %.3f\n", name, (double)android_buttons[i].cx,
                (double)android_buttons[i].cy, (double)android_buttons[i].d);
    }
    fclose(f);
    rt_log("android: custom controls layout saved to %s", path);
}

#define CUSTOMISE_LONG_PRESS_MS 600u   /* hold ~0.6 s to enter resize mode */
#define CUSTOMISE_DRAG_PX 12.0f        /* move past this to count as a drag */
static SDL_FingerID customise_finger = (SDL_FingerID)-1;  /* finger on a button */
static int customise_finger_button = -1;
static uint32_t customise_finger_down_ms;
static float customise_finger_down_x, customise_finger_down_y;
static int customise_dragging;    /* finger is dragging the button (move) */
static int customise_resizing;    /* finger is dragging to resize */
static SDL_FingerID customise_done_finger = (SDL_FingerID)-1;
static AndroidButtonRect customise_done_rect;    /* "Done" pill, top-centre */
static AndroidButtonRect customise_hint_rect;    /* hint text, below Done */
/* P1-8: the Opacity pill's finger + rect (left of Done), and the pinch
 * state: the previous two-finger distance (0 = no pinch in progress) and
 * whether this drag pinched (saved on finger lift, like a move/resize). */
static SDL_FingerID customise_opacity_finger = (SDL_FingerID)-1;
static AndroidButtonRect customise_opacity_rect;   /* "Opacity 0.75" pill */
static float customise_last_pinch_dist;
static int customise_pinched;

/* Rects for the Done pill, the hint, and (while resizing) the handle. The
 * Done pill is top-centre (0.5, 0.06); the hint sits below it (0.5, 0.13).
 * The handle is a small ring at the resizing button's bottom-right corner. */
static void android_customise_layout(void)
{
    int dw, dh;
    platform_get_drawable_size(&dw, &dh);
    if (dw <= 0 || dh <= 0) {
        dw = 640;
        dh = 480;
    }
    float px = (float)dh / 181.0f;   /* same glyph scale as bk_buttons */
    /* "Done": 4 glyphs wide (btn_text_w = 4*4*px - px) plus a thin pad. */
    float tw = 4.0f * 4.0f * px - px;
    float w = tw + 2.0f * px, h = 5.0f * px + 2.0f * px;
    customise_done_rect.w = w;
    customise_done_rect.h = h;
    customise_done_rect.x = 0.5f * (float)dw - w * 0.5f;
    customise_done_rect.y = 0.06f * (float)dh - h * 0.5f;
    customise_done_rect.cx = 0.5f * (float)dw;
    customise_done_rect.cy = 0.06f * (float)dh;
    /* P1-8: the "Opacity 0.75" pill (12 glyphs), left of Done with a small
     * gap. Its label is rebuilt every frame from customise_opacity (see
     * platform_android_draw_overlays), so the rect is sized for the longest
     * value ("Opacity 1.00", also 12 glyphs). */
    float otw = 12.0f * 4.0f * px - px;
    float ow = otw + 2.0f * px, oh = 5.0f * px + 2.0f * px;
    customise_opacity_rect.w = ow;
    customise_opacity_rect.h = oh;
    customise_opacity_rect.x = customise_done_rect.x - 2.0f * px - ow;
    customise_opacity_rect.y = customise_done_rect.y;
    customise_opacity_rect.cx = customise_opacity_rect.x + ow * 0.5f;
    customise_opacity_rect.cy = customise_done_rect.cy;
    /* Hint: "Drag: move. Hold/pinch: resize" (30 glyphs; the label field
     * holds 31, so the hint is kept terse). Plain text, no pill. */
    float hw = 30.0f * 4.0f * px - px;
    customise_hint_rect.w = hw;
    customise_hint_rect.h = 5.0f * px;
    customise_hint_rect.x = 0.5f * (float)dw - hw * 0.5f;
    customise_hint_rect.y = 0.13f * (float)dh - 2.5f * px;
    customise_hint_rect.cx = 0.5f * (float)dw;
    customise_hint_rect.cy = 0.13f * (float)dh;
}

/* Nearest-centre hit test over the 10 customisable buttons, ignoring the
 * game's menu/gameplay state (in customise mode the buttons are always
 * shown, even on the frame the pause menu is still popping). */
static int android_customise_hit(float x, float y)
{
    int best = -1;
    float best_d2 = 1e30f;
    for (int i = 0; i < AB_COUNT; i++) {
        if (i == AB_SKIP)
            continue;
        const AndroidButtonRect *r = &android_rects[i];
        float padx = r->w * 0.10f, pady = r->h * 0.10f;
        if (x < r->x - padx || x >= r->x + r->w + padx ||
            y < r->y - pady || y >= r->y + r->h + pady)
            continue;
        float dx = x - (r->x + r->w * 0.5f), dy = y - (r->y + r->h * 0.5f);
        float d2 = dx * dx + dy * dy;
        if (d2 < best_d2) {
            best_d2 = d2;
            best = i;
        }
    }
    return best;
}

#define TAP_CLICK_HOLD 8         /* keep the synthesized click down for several polls */
#define STICK_RADIUS_FRAC 0.094f /* drawable width for full stick deflection */
#define STICK_DEADZONE_FRAC 0.038f

/* P0-5: per-direction stick hysteresis (the old port's TouchControls
 * StickDeadZone 0.35 / StickReleaseZone 0.22, Hold() per direction). A
 * direction engages once the deflection along it passes 0.40 of the
 * stick's radius (the fresh 40% engage threshold is kept -- it is within
 * 0.05 of the old 0.35 -- floored at the fresh dead zone in pixels) and
 * releases only when the deflection comes back under 0.22 of radius, so
 * movement no longer cuts out while the thumb is still visibly deflected
 * on the way back. `held` is the direction's latched state; `along` is
 * the signed deflection along that direction, `radius` the full-deflection
 * distance in the same units. The same helper serves the on-screen
 * joystick, the SPLIT anchored stick, and the pad's left stick. */
static uint8_t stick_held_dir[4];   /* latched per-direction state: up/down/left/right */
static int stick_dir_hold(uint8_t *held, float along, float radius, float engage_floor)
{
    float engage = 0.40f * radius;
    if (engage < engage_floor)
        engage = engage_floor;
    float release = 0.22f * radius;
    if (*held) {
        if (along < release)
            *held = 0;
    } else if (along > engage) {
        *held = 1;
    }
    return *held;
}
static void stick_held_clear(void)
{
    stick_held_dir[0] = stick_held_dir[1] = stick_held_dir[2] = stick_held_dir[3] = 0;
}

typedef struct AndroidFinger {
    SDL_FingerID id;
    float x, y;      /* drawable pixels */
    float down_x, down_y;
    int active;
    int released;    /* keep a same-poll tap visible for one input frame */
} AndroidFinger;

#define MAX_FINGERS 8
static AndroidFinger fingers[MAX_FINGERS];
static int touch_menu_tap_pending, touch_menu_tap_x, touch_menu_tap_y;
static int touch_skip_release_click;

typedef struct TouchReport {
    int n;
    struct {
        SDL_FingerID id;
        int x, y;    /* drawable pixels */
        int released;
    } r[MAX_FINGERS];
} TouchReport;

/* Exit customise mode: save the layout, clear the flag, and re-open the
 * pause menu (the entry popped it). The pause menu opens on an Escape tap
 * in gameplay, so queue one -- platform_push_key is the same mechanism real
 * keyboard input uses (handle_key_event), so the game sees a real Escape
 * tap. Save on ANY exit (Done or Back) so work is not lost. */
static void android_customise_exit(void)
{
    if (!g_customise_mode)
        return;
    android_customise_save_layout();
    customise_finger = (SDL_FingerID)-1;
    customise_finger_button = -1;
    customise_dragging = 0;
    customise_resizing = 0;
    customise_done_finger = (SDL_FingerID)-1;
    customise_opacity_finger = (SDL_FingerID)-1;
    customise_last_pinch_dist = 0.0f;
    customise_pinched = 0;
    g_customise_mode = 0;
    android_buttons_release_all();
    platform_push_key(DIK_ESCAPE, 1);
    platform_push_key(DIK_ESCAPE, 0);
    rt_log("android: customise controls mode off (layout saved)");
}

/* Customise-mode touch (called from front_touch when g_customise_mode is 1,
 * instead of the normal gameplay/menu branch). One finger at a time moves or
 * resizes a button; the Done button exits. No game actions are triggered. */
static void front_customise_touch(const TouchReport *t)
{
    int dw, dh;
    platform_get_drawable_size(&dw, &dh);
    if (dw <= 0 || dh <= 0) {
        dw = 640;
        dh = 480;
    }
    android_buttons_layout();
    android_customise_layout();
    uint32_t now = SDL_GetTicks();

    /* P1-8: pinch-to-resize (the old port's UpdateCustomization): two
     * fingers on the screen resize the dragged/selected button by the
     * ratio of their distance (clamped to the same 0.04..0.20 diameter the
     * long-press resize uses -- the old 0.4-2.5x scale on a ~0.08 default
     * is the same span). The target is the button the drag finger holds,
     * else the button under the first pinch finger, else (like the old
     * port's MovementStick fallback) nothing. While pinching, the
     * single-finger drag/resize below is suppressed, so a pinch never also
     * moves the button. */
    int pinching = 0;
    {
        int pa = -1, pb = -1;
        for (int i = 0; i < t->n; i++) {
            if (t->r[i].released)
                continue;
            if (pa < 0)
                pa = i;
            else if (pb < 0)
                pb = i;
        }
        if (pa >= 0 && pb >= 0) {
            int target = customise_finger_button;
            if (target < 0)
                target = android_customise_hit((float)t->r[pa].x, (float)t->r[pa].y);
            if (target >= 0) {
                float dx = (float)t->r[pb].x - (float)t->r[pa].x;
                float dy = (float)t->r[pb].y - (float)t->r[pa].y;
                float dist = sqrtf(dx * dx + dy * dy);
                if (customise_last_pinch_dist > 10.0f && dist > 10.0f) {
                    float ratio = dist / customise_last_pinch_dist;
                    if (fabsf(ratio - 1.0f) > 0.005f) {
                        float nd = android_buttons[target].d * ratio;
                        if (nd < 0.04f) nd = 0.04f;
                        if (nd > 0.20f) nd = 0.20f;
                        android_buttons[target].d = nd;
                        customise_pinched = 1;
                    }
                }
                customise_last_pinch_dist = dist;
                pinching = 1;
            }
        } else {
            customise_last_pinch_dist = 0.0f;
        }
    }

    /* The drag/resize finger, recognised by id (roles are decided once, at
     * finger-down, like the gameplay roles in front_gameplay_touch). */
    int drag_idx = -1, done_idx = -1, opacity_idx = -1;
    for (int i = 0; i < t->n; i++) {
        if (customise_finger != (SDL_FingerID)-1 && t->r[i].id == customise_finger)
            drag_idx = i;
        if (customise_done_finger != (SDL_FingerID)-1 && t->r[i].id == customise_done_finger)
            done_idx = i;
        if (customise_opacity_finger != (SDL_FingerID)-1 && t->r[i].id == customise_opacity_finger)
            opacity_idx = i;
    }
    if (customise_finger != (SDL_FingerID)-1) {
        if (drag_idx < 0 || t->r[drag_idx].released) {
            /* Finger lifted: keep the new position/size, save on drag-end. */
            if (customise_dragging || customise_resizing || customise_pinched)
                android_customise_save_layout();
            customise_finger = (SDL_FingerID)-1;
            customise_finger_button = -1;
            customise_dragging = 0;
            customise_resizing = 0;
            customise_pinched = 0;
            customise_last_pinch_dist = 0.0f;
        } else if (!pinching) {
            float fx = (float)t->r[drag_idx].x, fy = (float)t->r[drag_idx].y;
            float moved = fabsf(fx - customise_finger_down_x) + fabsf(fy - customise_finger_down_y);
            AndroidButtonDef *d = &android_buttons[customise_finger_button];
            if (customise_resizing) {
                /* Resizing: the button's diameter follows the
                 * centre-to-finger distance (dragging the handle outward
                 * grows it, inward shrinks it), clamped to 0.04..0.20. */
                float cx = d->cx * (float)dw, cy = d->cy * (float)dh;
                float dist = sqrtf((fx - cx) * (fx - cx) + (fy - cy) * (fy - cy));
                float nd = 2.0f * dist / (float)dh;
                if (nd < 0.04f) nd = 0.04f;
                if (nd > 0.20f) nd = 0.20f;
                d->d = nd;
            } else if (customise_dragging) {
                /* Moving: the button's centre follows the finger. */
                float ncx = fx / (float)dw, ncy = fy / (float)dh;
                if (ncx < 0.0f) ncx = 0.0f; else if (ncx > 1.0f) ncx = 1.0f;
                if (ncy < 0.0f) ncy = 0.0f; else if (ncy > 1.0f) ncy = 1.0f;
                d->cx = ncx;
                d->cy = ncy;
            } else if (moved > CUSTOMISE_DRAG_PX) {
                customise_dragging = 1;   /* past the tap slop: a drag */
            } else if (now - customise_finger_down_ms >= CUSTOMISE_LONG_PRESS_MS) {
                /* Held ~0.6 s without moving: resize mode (the handle
                 * appears at the button's bottom-right corner). */
                customise_resizing = 1;
                rt_log("android: customise resize on button %d", customise_finger_button);
            }
        }
    }
    /* The Done finger: release on Done exits; a drag off it cancels. */
    if (customise_done_finger != (SDL_FingerID)-1) {
        if (done_idx < 0 || t->r[done_idx].released) {
            int over = done_idx >= 0 &&
                (float)t->r[done_idx].x >= customise_done_rect.x &&
                (float)t->r[done_idx].x < customise_done_rect.x + customise_done_rect.w &&
                (float)t->r[done_idx].y >= customise_done_rect.y &&
                (float)t->r[done_idx].y < customise_done_rect.y + customise_done_rect.h;
            customise_done_finger = (SDL_FingerID)-1;
            if (over)
                android_customise_exit();
        }
    }
    /* P1-8: the Opacity finger: release on the pill cycles the opacity
     * (the old port's cycle: 1.0 -> 0.70 -> 0.45 -> 0.25 -> 1.0, from the
     * 0.75 default the first tap lands on 0.45); a drag off it cancels.
     * The new value is saved at once, so it survives even if the player
     * leaves customise mode with Back instead of Done. */
    if (customise_opacity_finger != (SDL_FingerID)-1) {
        if (opacity_idx < 0 || t->r[opacity_idx].released) {
            int over = opacity_idx >= 0 &&
                (float)t->r[opacity_idx].x >= customise_opacity_rect.x &&
                (float)t->r[opacity_idx].x < customise_opacity_rect.x + customise_opacity_rect.w &&
                (float)t->r[opacity_idx].y >= customise_opacity_rect.y &&
                (float)t->r[opacity_idx].y < customise_opacity_rect.y + customise_opacity_rect.h;
            customise_opacity_finger = (SDL_FingerID)-1;
            if (over) {
                customise_opacity = customise_opacity >= 0.90f ? 0.70f :
                                    customise_opacity >= 0.65f ? 0.45f :
                                    customise_opacity >= 0.40f ? 0.25f : 1.0f;
                android_customise_save_layout();
                rt_log("android: customise opacity %.2f", (double)customise_opacity);
            }
        }
    }
    /* New fingers: Done first, then Opacity, then a button. Only one drag finger at a
     * time; extra fingers are ignored. */
    for (int i = 0; i < t->n; i++) {
        if (t->r[i].released)
            continue;
        SDL_FingerID id = t->r[i].id;
        if ((customise_finger != (SDL_FingerID)-1 && id == customise_finger) ||
            (customise_done_finger != (SDL_FingerID)-1 && id == customise_done_finger) ||
            (customise_opacity_finger != (SDL_FingerID)-1 && id == customise_opacity_finger))
            continue;
        float fx = (float)t->r[i].x, fy = (float)t->r[i].y;
        if (fx >= customise_done_rect.x && fx < customise_done_rect.x + customise_done_rect.w &&
            fy >= customise_done_rect.y && fy < customise_done_rect.y + customise_done_rect.h) {
            customise_done_finger = id;
            continue;
        }
        if (fx >= customise_opacity_rect.x && fx < customise_opacity_rect.x + customise_opacity_rect.w &&
            fy >= customise_opacity_rect.y && fy < customise_opacity_rect.y + customise_opacity_rect.h) {
            customise_opacity_finger = id;
            continue;
        }
        if (customise_finger == (SDL_FingerID)-1) {
            int hit = android_customise_hit(fx, fy);
            if (hit >= 0) {
                customise_finger = id;
                customise_finger_button = hit;
                customise_finger_down_ms = now;
                customise_finger_down_x = fx;
                customise_finger_down_y = fy;
                customise_dragging = 0;
                customise_resizing = 0;
            }
        }
    }
}

/* Called once per presented frame (render_gl.c, next to the Vita's hook):
 * submit this frame's buttons to the renderer. Skip only during a cutscene,
 * Map only while the map computer is up (so it can be tapped to close it),
 * the full set in gameplay, nothing in the menus. */
/* ---- cutscene skip hold (P0-9) -------------------------------------------
 * The old port's CutsceneSkipHold (Services/CutsceneSkipHold.cs): skipping
 * needs the break key (or, on touch, a finger anywhere) HELD for 0.9 s;
 * letting go early drains the ring at 3x speed; a prompt shows for 3 s at
 * the cutscene's start (fading over 0.25 s); a key still held after one
 * skip cannot skip the next -- it must be released first. The fresh code
 * skipped on one tap of the Skip button, which a stray thumb set off.
 *
 * The state below is that machine, driven once per pump from front_touch's
 * cutscene branch (mode 2). The prompt is the Skip button itself: it is
 * the only affordance a touch player has, so unlike the old text prompt
 * it stays visible for the whole cutscene instead of fading after 3 s
 * (the 3 s timer still runs -- skip_prompt_opacity -- for a future
 * renderer-side fade). The progress ring is drawn by
 * platform_android_draw_overlays as a growing ring around the Skip
 * button. On completion the hold sends ONE Escape tap (the game's own
 * skip key, held ~100 ms through the TAP mechanism so the 30 Hz tick
 * sees it).
 *
 * NOTE: there are currently no in-engine cutscenes to skip (P0-7 FFmpeg
 * is unbuilt), so this is verified by code trace against
 * CutsceneSkipHold.cs only -- full verification needs P0-7. The startup
 * splash/intro video's Skip is NOT this machine: it lives in
 * android_startup.c (another file) and still skips on tap. */
static float skip_progress;        /* 0..1: how far the hold has got */
static float skip_prompt_opacity;  /* 0..1: the 3 s prompt's fade */
static float skip_since_active;    /* seconds since a hold/break last reset the prompt timer */
static int skip_must_release;      /* a held finger cannot start (or continue) a hold until lifted */
static int skip_breaking;          /* this cutscene's hold already completed */
static int skip_active;            /* a cutscene is playing (the machine is running) */
static uint32_t skip_last_tick;    /* SDL_GetTicks at the last update */
#define SKIP_HOLD_SECONDS 0.9f
#define SKIP_SHOWN_SECONDS 3.0f
#define SKIP_FADE_SECONDS 0.25f
#define SKIP_DRAIN_RATE 3.0f

static void skip_reset(void)
{
    skip_progress = 0.0f;
    skip_prompt_opacity = 0.0f;
    skip_since_active = 0.0f;
    skip_must_release = 0;
    skip_breaking = 0;
    skip_active = 0;
    skip_last_tick = SDL_GetTicks();
}

/* One update of the hold machine. `held` is 1 while any finger is down in
 * cutscene mode (the old touch rule: a finger held anywhere skips it). */
static void skip_cutscene_update(const TouchReport *t)
{
    uint32_t now = SDL_GetTicks();
    float dt = (float)(now - skip_last_tick) / 1000.0f;
    skip_last_tick = now;
    if (dt < 0.0f)
        dt = 0.0f;
    if (dt > 0.1f)
        dt = 0.1f;   /* a stalled pump must not jump the ring */
    if (!skip_active) {
        /* A cutscene starting: the prompt shows for a moment, so the
         * player learns there is one. */
        skip_active = 1;
        skip_since_active = 0.0f;
        skip_must_release = 0;
    }
    int held = 0;
    for (int i = 0; i < t->n; i++)
        if (!t->r[i].released) {
            held = 1;
            break;
        }
    /* The button highlights while a finger is down (the pressed state is
     * only the highlight here -- the Escape itself is driven below, once,
     * on completion, never while holding). */
    android_btn_held[AB_SKIP] = held ? 1 : 0;
    if (!held)
        skip_must_release = 0;   /* the must-release rule: lifting clears it */
    int holding = held && !skip_must_release && !skip_breaking;
    skip_since_active = holding || skip_breaking ? 0.0f : skip_since_active + dt;
    int shown = skip_since_active < SKIP_SHOWN_SECONDS;
    skip_prompt_opacity += (shown ? 1.0f : -1.0f) * dt / SKIP_FADE_SECONDS;
    if (skip_prompt_opacity < 0.0f)
        skip_prompt_opacity = 0.0f;
    else if (skip_prompt_opacity > 1.0f)
        skip_prompt_opacity = 1.0f;
    if (skip_breaking)
        return;
    skip_progress = holding
        ? fminf(1.0f, skip_progress + dt / SKIP_HOLD_SECONDS)
        : fmaxf(0.0f, skip_progress - dt * SKIP_DRAIN_RATE / SKIP_HOLD_SECONDS);
    if (skip_progress < 1.0f)
        return;
    /* The hold completed: one Escape tap, and this finger cannot skip the
     * next cutscene until it lifts (must-release). The tap is held ~100 ms
     * through the TAP mechanism (android_tap_tick releases it), so the
     * game's 30 Hz tick sees it. */
    skip_breaking = 1;
    skip_must_release = 1;
    android_button_drive(AB_SKIP, 1);
    android_btn_held[AB_SKIP] = 1;
    tap_pending[AB_SKIP] = 1;
    tap_deadline_ms[AB_SKIP] = now + TAP_HOLD_MS;
    rt_log("android: cutscene skip hold complete (Escape tapped)");
}

void platform_android_draw_overlays(void)
{
    if (!onscreen_buttons_on)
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
    /* P0-9: the skip-hold progress ring -- a thin ring around the Skip
     * button that grows with the hold (0.25x to 1x the button's height).
     * It is submitted as a second, draw-only entry in the same ButtonsCmd
     * (not a button: it is never hit-tested). Only while a hold is in
     * progress during a cutscene. */
    if (igi_ui_state() == AND_UI_CUTSCENE && skip_progress > 0.01f) {
        ButtonsCmd r;
        memset(&r, 0, sizeof(r));
        OnscreenButton *rb = &r.b[r.n++];
        float rd = android_rects[AB_SKIP].h * (0.25f + 0.75f * skip_progress);
        rb->x = android_rects[AB_SKIP].cx - rd * 0.5f;
        rb->y = android_rects[AB_SKIP].cy - rd * 0.5f;
        rb->w = rd;
        rb->h = rd;
        rb->style = 1;
        rb->ring = 1;
        render_onscreen_buttons(&r);
    }
    /* Customise mode: the Done pill, the Opacity pill, the hint, and (while
     * resizing) the handle at the resizing button's bottom-right corner, in
     * a second ButtonsCmd. The gameplay buttons above are already submitted
     * (the game is in gameplay with the pause menu popped, so they are
     * visible); this adds the customise chrome on top. */
    if (g_customise_mode) {
        android_customise_layout();
        ButtonsCmd d;
        memset(&d, 0, sizeof(d));
        OnscreenButton *b = &d.b[d.n++];
        memset(b, 0, sizeof(*b));
        b->x = customise_done_rect.x;
        b->y = customise_done_rect.y;
        b->w = customise_done_rect.w;
        b->h = customise_done_rect.h;
        b->style = 1;
        b->pill = 1;
        b->pressed = customise_done_finger != (SDL_FingerID)-1;
        strncpy(b->text, "Done", sizeof(b->text) - 1);
        /* P1-8: the Opacity pill, cycling the buttons' opacity on tap (the
         * old port's opacity cycle: 1.0 -> 0.70 -> 0.45 -> 0.25). The value
         * is stored and persisted here; the renderer does not apply it yet
         * (see customise_opacity). */
        b = &d.b[d.n++];
        memset(b, 0, sizeof(*b));
        b->x = customise_opacity_rect.x;
        b->y = customise_opacity_rect.y;
        b->w = customise_opacity_rect.w;
        b->h = customise_opacity_rect.h;
        b->style = 1;
        b->pill = 1;
        b->pressed = customise_opacity_finger != (SDL_FingerID)-1;
        snprintf(b->text, sizeof(b->text), "Opacity %.2f", (double)customise_opacity);
        b = &d.b[d.n++];
        memset(b, 0, sizeof(*b));
        b->x = customise_hint_rect.x;
        b->y = customise_hint_rect.y;
        b->w = customise_hint_rect.w;
        b->h = customise_hint_rect.h;
        b->style = 1;
        strncpy(b->text, "Drag: move. Hold/pinch: resize", sizeof(b->text) - 1);
        if (customise_resizing && customise_finger_button >= 0) {
            const AndroidButtonRect *r = &android_rects[customise_finger_button];
            int dw2, dh2;
            platform_get_drawable_size(&dw2, &dh2);
            if (dh2 <= 0)
                dh2 = 480;
            float hs = 0.030f * (float)dh2;
            b = &d.b[d.n++];
            memset(b, 0, sizeof(*b));
            b->x = r->x + r->w - hs * 0.5f;
            b->y = r->y + r->h - hs * 0.5f;
            b->w = hs;
            b->h = hs;
            b->style = 1;
            b->ring = 1;
        }
        if (d.n > 0)
            render_onscreen_buttons(&d);
    }
}

/* ---- touchscreen -------------------------------------------------------- */
/* Modelled on the Vita's front_touch (shim/src/platform_vita.c): the same
 * modes and the same pad_input API, driven by SDL finger events instead of
 * the Vita's touch panels. SDL gives normalised coordinates (0..1); they are
 * scaled to drawable pixels when the finger is recorded, so everything below
 * works in drawable pixels like the Vita's panel units.
 *
 * Menus / map computer: the first finger only; a short, still touch taps
 * (raw activation, below -- no cursor steering). Gameplay: a drag aims
 * (relative motion, the finger that drives the view keeps it); SPLIT mode
 * makes the left half a virtual movement stick anchored where it landed
 * when the on-screen buttons are off. With the buttons on, the joystick is
 * the stick and any finger not on a button aims; a finger dragging on FIRE
 * keeps firing and aims at the same time. */

/* Sizes as fractions of the drawable, so the feel is the same on any screen
 * (the Vita's constants are for its 960x544 drawable: TAP_MOVE 24 panel
 * units on a 1920 panel, STICK_RADIUS 90 px). */
#define TAP_MOVE_FRAC 0.05f      /* tolerate normal finger movement on a tap */
#define TAP_FRAMES 60            /* accept a press lasting up to about a second */
static void touch_report_build(TouchReport *t)
{
    int dw, dh;
    platform_get_drawable_size(&dw, &dh);
    (void)dh;
    t->n = 0;
    for (int i = 0; i < MAX_FINGERS; i++) {
        if (!fingers[i].active)
            continue;
        t->r[t->n].id = fingers[i].id;
        t->r[t->n].x = (int)fingers[i].x;
        t->r[t->n].y = (int)fingers[i].y;
        t->r[t->n].released = fingers[i].released;
        t->n++;
    }
}

static void touch_finger_down(SDL_FingerID id, float nx, float ny)
{
    int dw, dh;
    platform_get_drawable_size(&dw, &dh);
    for (int i = 0; i < MAX_FINGERS; i++) {
        if (fingers[i].active && fingers[i].id == id) {
            fingers[i].x = nx * dw;
            fingers[i].y = ny * dh;
            if (fingers[i].released) {
                fingers[i].down_x = fingers[i].x;
                fingers[i].down_y = fingers[i].y;
            }
            fingers[i].released = 0;
            return;
        }
    }
    for (int i = 0; i < MAX_FINGERS; i++) {
        if (!fingers[i].active) {
            fingers[i].active = 1;
            fingers[i].id = id;
            fingers[i].x = nx * dw;
            fingers[i].y = ny * dh;
            fingers[i].down_x = fingers[i].x;
            fingers[i].down_y = fingers[i].y;
            fingers[i].released = 0;
            return;
        }
    }
}

static void touch_finger_up(SDL_FingerID id)
{
    for (int i = 0; i < MAX_FINGERS; i++)
        if (fingers[i].active && fingers[i].id == id) {
            /* SDL can deliver DOWN and UP in the same event-pump iteration.
             * Keep the final point for front_touch() so a quick menu tap is
             * not lost just because the game loop did not poll between them. */
            int dw, dh;
            int32_t cx, cy;
            platform_get_drawable_size(&dw, &dh);
            float moved = fabsf(fingers[i].x - fingers[i].down_x) + fabsf(fingers[i].y - fingers[i].down_y);
            if (moved <= fmaxf(8.0f, TAP_MOVE_FRAC * dw) && igi_menu_cursor(&cx, &cy)) {
                touch_menu_tap_pending = 1;
                touch_menu_tap_x = (int)fingers[i].x;
                touch_menu_tap_y = (int)fingers[i].y;
            }
            fingers[i].released = 1;
            return;
        }
}

/* Aim scale: a drag across the full width gives 5760 mouse counts (P0-4:
 * the old port's LookCountsPerPixel 4.5 counts per back-buffer pixel, at
 * its 720p first-run tier the back-buffer is 1280 wide, so 4.5 x 1280 =
 * 5760 counts per full-width drag; the fresh value was ~960).
 *
 * !!! DEVICE MEASUREMENT STILL OWED -- do not present 5760 as verified.
 * The 6x increase assumes a mouse count turns the view by the same angle
 * in both engines, which is NOT proven from source: the old port's rate
 * at default sensitivity is 0.00058 rad/count (MouseLookSettings:
 * 0.000175 x 20^0.4), while the fresh tree's own bench says a full turn
 * takes 2400 counts at default sensitivity (bench.c TURN_UNITS), i.e.
 * 0.00262 rad/count -- ~4.5x faster per count. If the bench number is
 * right, the old port's full-width drag (5760 old counts x 0.00058 =
 * 3.34 rad = 191 degrees) needs only ~1276 fresh counts, i.e. a 1.33x
 * increase over the old 960, and 5760 would spin ~2.4 turns per drag.
 * Measure on device (degrees per full-width drag, old vs new, at default
 * sensitivity) and set this so the degrees match; until then 5760 is the
 * source-derived estimate, not a verified constant.
 *
 * The 2-frame average the old port applies ((look + lastLook) * 0.5) is
 * ALREADY in front_gameplay_touch (gp_prev_dx/gp_prev_dy, aim + fire
 * fingers), so this function is only the scale. */
static float touch_look_scale(void)
{
    int dw, dh;
    platform_get_drawable_size(&dw, &dh);
    return dw > 0 ? 5760.0f / (float)dw : 2.4f;
}

/* P1-5: the map computer's own counts conversion (the old port's
 * SteerComputerPointer, GameHost.TouchControls.cs): the computer moves its
 * pointer by mouse counts alone -- retail 0x46AC30 moves half its 640 px
 * width for 255 counts at the profile's sensitivity -- so a finger pixel
 * is 2 x 255 / (640 x sensitivity) counts. The profile's mouse
 * sensitivity is NOT readable from guest memory here, so the retail
 * default 0.4 is used (TODO: read the profile's Mouse Sensitivity and
 * follow it; until then a player who changed the retail slider will see
 * the computer drag drift off 1:1, though the tap-to-place seek below
 * self-corrects through its closed loop). */
static float computer_counts_per_pixel(void)
{
    float sens = 0.4f;   /* retail default Mouse Sensitivity (see above) */
    if (sens < 0.05f)
        sens = 0.05f;
    return 2.0f * 255.0f / (640.0f * sens);
}

/* The computer drag's scale: counts per DRAWABLE pixel dragged. The drag
 * delta is in drawable pixels; the menu transform's scale converts them
 * to game pixels, and computer_counts_per_pixel converts those to counts.
 * Deliberately NOT touch_look_scale: the old port's computer drag is a
 * 1:1 finger-to-pointer map (the sensitivity cancels in its formula),
 * not a look speed, so the P0-4 look-scale change must not speed it up. */
static float touch_computer_scale(void)
{
    float scale, ox, oy;
    render_backend_menu_transform(&scale, &ox, &oy);
    if (scale <= 0.0f)
        scale = 1.0f;
    return computer_counts_per_pixel() / scale;
}

enum FrontMode { FRONT_LOOK, FRONT_MENU, FRONT_COMPUTER };

static int tap_click;   /* > 0: a tap click is held, released after this many polls */
static int menu_active, menu_clicking, menu_last_x, menu_last_y, menu_origin_x, menu_origin_y;
static int menu_moved, menu_frames;
static float menu_acc_x, menu_acc_y;
/* Raw touches. A MENU tap directly activates the widget under it
 * (menu_tap_activate) and never steers the cursor -- there is no cursor
 * to steer (the host cursor is disabled). menu_click_pending /
 * menu_seek_step are the MAP COMPUTER's only: the computer is a relative
 * trackpad, so a tap there still converges the cursor on the point and
 * clicks on arrival. menu_click_x/y is that pending point, in game coords. */
static int menu_click_pending;
static int menu_click_x, menu_click_y;
static int menu_click_wait;
static int menu_click_computer;   /* the pending click is a map-computer tap (seek uses counts), not a dialog button */
/* A seek step is posted and the cursor has not yet visibly moved from it. */
static int menu_seek_posted;
static int32_t menu_seek_from_x, menu_seek_from_y;
/* An arrow key pressed by a tap on a value widget (ListBox/ToggleBox) is
 * held for a couple of polls before release, so the game's once-per-frame
 * input poll sees it down. A press+release in one frame would be missed
 * (pad_key is reference-counted and the game reads g_key_state once per
 * frame). */
static int arrow_key_held;
static int arrow_key_frames;

static void front_menu_reset(void)
{
    if (menu_clicking)
        pad_mouse_button(0, 0);
    menu_active = menu_clicking = menu_moved = menu_frames = 0;
    menu_acc_x = menu_acc_y = 0.0f;
    menu_click_pending = menu_click_wait = 0;
    menu_seek_posted = 0;
}

/* One closed-loop step steering the menu cursor toward (gx, gy) in game
 * coords. Like pad_input.c menu_seek: post about half the gap (the menu
 * scales the motion it reads, so a single full delta undershoots), and
 * re-read the game's own cursor each poll so the correction converges.
 * Returns 1 when the cursor is on the goal (within a couple of pixels).
 * MAP COMPUTER ONLY -- menus never call this (raw touches).
 *
 * P1-5: for the computer (computer == 1) the half-gap is converted to
 * mouse counts with the old port's formula (computer_counts_per_pixel):
 * the computer's pointer moves by counts alone, so posting raw game
 * pixels as counts undershoots by the counts-per-pixel factor and takes
 * ~15 steps to converge; the conversion lands it in ~2. The closed loop
 * still corrects any residual error (wrong sensitivity, a missed read),
 * so the seek converges on the tapped point whatever the profile's
 * sensitivity is. For dialog buttons (computer == 0) the unconverted
 * half-gap stays: the menu window's cursor scales the motion it reads,
 * and the conversion does not apply there. This is the same direction as
 * Ray's acd653cf rework (one-step converge, 8px tolerance): the
 * conversion makes the first step land most of the way, and the loop
 * finishes it -- it does not conflict with that rework, it is the reason
 * a one-step converge can work on the computer at all. */
static int menu_seek_step(int32_t gx, int32_t gy, int computer)
{
    int32_t cx, cy;
    if (!igi_menu_cursor(&cx, &cy)) {
        cx = g_mouse.x;
        cy = g_mouse.y;
    }
    /* Wait until the last step's motion has actually moved the cursor
     * before posting the next one. The menu scales the motion it reads
     * and reads it a frame after it moves, so posting again too early
     * stacks deltas and the cursor shoots past the target. The correction
     * is measured against the game's OWN cursor, not the effective
     * position (cursor + pending delta): a posted delta does not move the
     * cursor by that much, so the prediction was wrong. This is the same
     * rule pad_input.c menu_seek follows for the D-pad. */
    if (menu_seek_posted) {
        if (g_mouse.dx || g_mouse.dy || (cx == menu_seek_from_x && cy == menu_seek_from_y))
            return 0;   /* still in flight */
        menu_seek_posted = 0;
    }
    int32_t ex = gx - cx, ey = gy - cy;
    if ((ex < 0 ? -ex : ex) <= 2 && (ey < 0 ? -ey : ey) <= 2)
        return 1;
    int32_t dx, dy;
    if (computer) {
        /* Game pixels -> mouse counts, half the gap at a time. */
        float cpp = computer_counts_per_pixel();
        dx = (int32_t)((float)ex * 0.5f * cpp);
        dy = (int32_t)((float)ey * 0.5f * cpp);
        if (dx == 0)
            dx = ex < 0 ? -1 : 1;   /* close the last pixel or two */
        if (dy == 0)
            dy = ey < 0 ? -1 : 1;
    } else {
        dx = ex / 2, dy = ey / 2;
        if (dx == 0)
            dx = ex;   /* close the last pixel or two */
        if (dy == 0)
            dy = ey;
    }
    g_mouse.dx += dx;
    g_mouse.dy += dy;
    g_mouse.x = cx + dx;
    g_mouse.y = cy + dy;
    menu_seek_from_x = cx;
    menu_seek_from_y = cy;
    menu_seek_posted = 1;
    post_mouse_move();
    return 0;
}

/* Press the live widget under a tap point (game coords), if any. Returns 1
 * if a widget was pressed, 2 if a dialog button was tapped (a real click is
 * pending -- see below), 0 if the tap hit no widget. The widget rects are
 * the game's own clickable areas (igi_menu_widgets), so this is exact --
 * it needs no pixel-perfect cursor and cannot land on the wrong item.
 * The D-pad presses widgets this way (the -7 command field); the tap does
 * the same.
 *
 * Exact containment only: the tap must be inside the widget rect (plus a
 * small 8px margin for finger imprecision -- far too small to reach a
 * neighbouring row). The menus are scaled big through the menu transform
 * (2.25x on a 2400x1080 phone), so rows are already big on screen; nothing
 * here widens a tap target beyond its own rect, so a tap on the side bars
 * outside the menu rect activates nothing.
 *
 * A tap FIRST moves the menu focus to the widget under it
 * (igi_menu_focus_widget -- the game's own set-focus, 0x4186E0), so the
 * action lands on THAT widget. Before this, the tap never moved the
 * focus: the window cursor stayed on the default (first) widget, and a
 * value row's arrow key went to that first widget no matter where the
 * finger tapped -- inside a sub-screen (Configurations, Customize) every
 * tap toggled only the first option.
 *
 * A tap on a VALUE widget (ListBox/ToggleBox, v[i].is_value -- 1 iff the
 * widget's parent frame is a value row, classified from the menu-script
 * data by Phase 4, never from the widget's own width) sends an arrow key
 * instead of -7 -- a value widget changes value only on LEFT/RIGHT arrow
 * keys (proven by the D-pad path), never on -7. Tap in the LEFT third of
 * the rect (the `<` arrow zone) -> DIK_LEFT; tap in the RIGHT third or
 * the centre (the `>` arrow zone / the value itself) -> DIK_RIGHT. One
 * tap = one step. The key is held for 2 polls (released in front_touch
 * via arrow_key_held) so the game's once-per-frame input poll sees it
 * down. The focus is moved to the tapped row first, so the arrow key
 * changes THAT row. A plain button (MenuText) keeps -7
 * (igi_menu_activate_widget()).
 * Dialog buttons (Sim/Nao, OK/Cancelar, v[i].is_dialog) ignore -7 and
 * only respond to a real mouse click. The tap therefore does NOT press
 * them here; it steers the game's cursor onto the button and clicks it
 * with the D-pad's own mechanism -- menu_click_pending (steered by
 * menu_seek_step in front_touch, fired with pad_mouse_button(0, 1) on
 * arrival, exactly like the map computer's deferred tap and the D-pad's
 * Cross). Returns 2 so the callers do not clear the pending click. */
static int menu_tap_activate(int32_t gx, int32_t gy)
{
    const int32_t margin = 8;
    IgiMenuWidget v[64];
    int focus = -1;
    int n = igi_menu_widgets(v, 64, &focus);
    (void)focus;
    for (int i = 0; i < n; i++) {
        int32_t x0 = v[i].x, x1 = v[i].x + v[i].w;
        if (gx >= x0 - margin && gx < x1 + margin &&
            gy >= v[i].y - margin && gy < v[i].y + v[i].h + margin) {
            /* Move the focus to the widget under the tap first, so the
             * action below lands on THIS widget, not the one the focus
             * happened to sit on (the first option). */
            igi_menu_focus_widget(v[i].index);
            if (v[i].is_dialog) {
                /* Dialog button: -7 does nothing on it. Steer the cursor
                 * onto its centre and click it for real, reusing the
                 * map computer / D-pad deferred-click mechanism
                 * (menu_click_pending, front_touch). The click fires when
                 * the cursor arrives; a new touch supersedes it. */
                menu_click_pending = 1;
                menu_click_computer = 0;   /* a menu cursor, not the computer pointer */
                menu_click_x = v[i].x + v[i].w / 2;
                menu_click_y = v[i].y + v[i].h / 2;
                menu_click_wait = 0;
                return 2;
            }
            if (v[i].is_value) {
                /* Value widget: arrow key by tap zone. Left third ->
                 * previous value; right third / centre -> next value
                 * (a ToggleBox flips on either arrow). Release any key
                 * still held from an earlier tap first, so no key sticks.
                 * The focus is already on this row (above), so the key
                 * changes THIS row. */
                uint8_t dik = (gx < v[i].x + v[i].w / 3) ? DIK_LEFT : DIK_RIGHT;
                if (arrow_key_held) {
                    pad_key(arrow_key_held, 0);
                    arrow_key_held = 0;
                }
                pad_key(dik, 1);
                arrow_key_held = dik;
                arrow_key_frames = 2;
                return 1;
            }
            igi_menu_activate_widget(v[i].widget);
            return 1;
        }
    }
    return 0;
}

static void front_menu_touch(const TouchReport *t, int computer)
{
    int dw, dh;
    platform_get_drawable_size(&dw, &dh);
    int tap_move = (int)(TAP_MOVE_FRAC * dw);
    if (tap_move < 8)
        tap_move = 8;
    int down = 0;
    for (int i = 0; i < t->n; i++)
        down |= !t->r[i].released;
    if (!down) {
        if (menu_clicking)
            pad_mouse_button(0, 0);
        /* A tap (a short, still touch) clicks on release -- but only once
         * the cursor has actually arrived on the tapped point. If it is
         * still travelling (a quick tap), defer the click: keep steering
         * to the tap point and fire it when the cursor arrives (handled
         * in front_touch via menu_click_pending). No click while the
         * controls screen waits for a key -- it would bind the mouse
         * button, which the pad does not have in play. */
        if (!touch_skip_release_click && menu_active && !menu_clicking && !tap_click && menu_moved <= tap_move &&
            menu_frames <= TAP_FRAMES && (computer ? igi_computer_active() : !pad_capturing_key())) {
            int32_t gx, gy;
            to_game(menu_last_x, menu_last_y, &gx, &gy);
            /* Menus' small buttons (OK, Cancel, Resume, etc.) are more
             * reliable when activated by their live widget rectangle than by
             * a queued mouse-up at the last interpolated cursor position. */
            if (!computer) {
                int r = menu_tap_activate(gx, gy);
                if (r == 1) {
                    menu_active = menu_clicking = 0;
                    menu_click_pending = 0;
                    menu_seek_posted = 0;
                    return;
                }
                if (r == 2) {
                    /* Dialog button: a real click is pending
                     * (menu_click_pending, steered in front_touch). Consume
                     * the touch but keep the pending click. */
                    menu_active = menu_clicking = 0;
                    return;
                }
            }
            /* Raw touches. A menu tap that hit no widget does NOTHING --
             * no cursor steering, no deferred click (the host cursor is
             * disabled). The seek + deferred-click below is the MAP
             * COMPUTER's relative-motion path only (computer == 1); the
             * computer is untouched. (A dialog button's deferred click is
             * set by menu_tap_activate above and steered in front_touch.) */
            if (computer) {
                /* The computer uses a relative trackpad cursor, not the
                 * finger's absolute point. Converge the game cursor on
                 * the touch point and click only after the guest reports
                 * arrival. */
                if (menu_seek_step(gx, gy, 1)) {
                    pad_mouse_button(0, 1);
                    tap_click = TAP_CLICK_HOLD;
                } else {
                    menu_click_pending = 1;
                    menu_click_computer = 1;   /* the computer pointer: seek in counts */
                    menu_click_x = gx;
                    menu_click_y = gy;
                    menu_click_wait = 0;
                }
            }
        }
        touch_skip_release_click = 0;
        menu_active = menu_clicking = 0;
        return;
    }
    int x = t->r[0].x, y = t->r[0].y;
    if (!menu_active) {
        menu_active = 1;
        menu_last_x = x;
        menu_last_y = y;
        menu_origin_x = x;
        menu_origin_y = y;
        menu_moved = menu_frames = 0;
        menu_acc_x = menu_acc_y = 0.0f;
        menu_click_pending = 0;   /* a new touch supersedes a deferred tap */
        menu_seek_posted = 0;     /* ... and any seek step still in flight */
    }
    if (!computer) {
        /* Raw touches -- the finger no longer steers the cursor (no
         * menu_seek_step every poll). A tap is detected here (short,
         * still touch: menu_moved/menu_frames) and activated directly on
         * release via menu_tap_activate(); a drag does nothing in a menu.
         * The cursor POSITION is still tracked by the game for
         * hit-testing and the D-pad highlight, but touch does not move
         * it. */
        menu_frames++;
        int dpx = x - menu_origin_x, dpy = y - menu_origin_y;
        if (dpx < 0) dpx = -dpx;
        if (dpy < 0) dpy = -dpy;
        menu_moved = dpx + dpy;
        menu_last_x = x;
        menu_last_y = y;
        return;
    }
    /* Map computer: relative motion from the finger's drag (trackpad).
     * P1-5: the drag uses the computer's own counts scale (1:1 finger to
     * pointer), not the look scale. */
    int dx = x - menu_last_x, dy = y - menu_last_y;
    menu_moved += (dx < 0 ? -dx : dx) + (dy < 0 ? -dy : dy);
    menu_frames++;
    float scale = touch_computer_scale();
    menu_acc_x += (float)dx * scale;
    menu_acc_y += (float)dy * scale;
    menu_last_x = x;
    menu_last_y = y;
    int32_t mx = (int32_t)menu_acc_x, my = (int32_t)menu_acc_y;
    menu_acc_x -= (float)mx;
    menu_acc_y -= (float)my;
    mouse_motion(mx, my);
}

/* Gameplay touch state. */
static int gp_aim_id = -1, gp_aim_active, gp_aim_x, gp_aim_y;
static int gp_fire_id = -1, gp_fire_x, gp_fire_y;   /* finger on FIRE (fires AND aims when dragged) */
static int gp_stick_id = -1, gp_stick_ax, gp_stick_ay;
static float gp_acc_x, gp_acc_y;
/* OpenIGI 2-frame look smoothing: the previous frame's look delta, so the
 * applied delta is the average of this frame and the last (removes the
 * quantization jitter that made a drag stutter). Reset on re-anchor. */
static float gp_prev_dx, gp_prev_dy;
static float gp_fire_prev_dx, gp_fire_prev_dy;
/* The virtual stick's desired per-direction state (up/down/left/right),
 * merged with the physical left stick in platform_pump. */
static uint8_t vstick_want[4];

static void front_gameplay_reset(void)
{
    gp_aim_id = -1;
    gp_aim_active = 0;
    gp_fire_id = -1;
    gp_stick_id = -1;
    gp_acc_x = gp_acc_y = 0.0f;
    gp_prev_dx = gp_prev_dy = 0.0f;
    gp_fire_prev_dx = gp_fire_prev_dy = 0.0f;
    stick_held_clear();   /* P0-5: a mode change drops every latched stick direction */
    vstick_want[0] = vstick_want[1] = vstick_want[2] = vstick_want[3] = 0;
}

static void front_gameplay_touch(const TouchReport *t)
{
    int dw, dh;
    platform_get_drawable_size(&dw, &dh);
    float scale = touch_look_scale();
    int stick_radius = (int)(STICK_RADIUS_FRAC * dw);
    int stick_dead = (int)(STICK_DEADZONE_FRAC * dw);
    if (stick_radius < 40)
        stick_radius = 40;
    if (stick_dead < 10)
        stick_dead = 10;

    /* OpenIGI roles: a finger's role is decided ONCE, at finger-down, by
     * where it lands, and never changes while it is down. A Look finger
     * stays Look even if it drags over a button (so the drag neither
     * stutters nor presses the button it crosses -- a Look drag must
     * never fire); a Button finger stays Button; the stick / joystick
     * finger stays the stick. The current aim, fire, stick and joystick
     * fingers are therefore recognised by id first and are NOT
     * re-hit-tested against the buttons each frame. Only a finger that
     * is none of those is hit-tested, to decide whether it is a Button
     * finger or a new aim / stick finger. The FIRE finger is the one
     * exception to "Button fingers never aim": it keeps firing AND its
     * drag aims (thumb aims and shoots at once). */
    int joy_id = -1;
    float joy_x = 0.0f, joy_y = 0.0f;
    int new_aim_id = -1, new_aim_x = 0, new_aim_y = 0;
    int new_fire_id = -1, new_fire_x = 0, new_fire_y = 0;
    int new_stick_id = -1, stick_x = 0, stick_y = 0;
    int have_stick = 0;
    if (onscreen_buttons_on)
        android_buttons_layout();
    uint8_t want[AB_COUNT] = { 0 };
    for (int i = 0; i < t->n; i++) {
        int px = t->r[i].x, py = t->r[i].y;
        SDL_FingerID id = t->r[i].id;
        if (gp_aim_active && id == (SDL_FingerID)gp_aim_id) {
            new_aim_id = (int)id;
            new_aim_x = px;
            new_aim_y = py;
            continue;
        }
        if (gp_fire_id >= 0 && id == (SDL_FingerID)gp_fire_id) {
            new_fire_id = (int)id;
            new_fire_x = px;
            new_fire_y = py;
            want[AB_FIRE] = 1;   /* keep firing while the finger is down */
            continue;
        }
        if (gp_stick_id >= 0 && id == (SDL_FingerID)gp_stick_id) {
            new_stick_id = (int)id;
            stick_x = px;
            stick_y = py;
            have_stick = 1;
            continue;
        }
        if (android_stick_finger >= 0 && id == (SDL_FingerID)android_stick_finger) {
            joy_id = (int)id;
            joy_x = (float)px;
            joy_y = (float)py;
            want[AB_STICK] = 1;   /* keep the stick showing pressed */
            continue;
        }
        /* A new finger: on a button (when on) it is a Button finger;
         * otherwise it is a candidate aim / stick finger. In SPLIT mode
         * the left half is the virtual stick, the right half aims; in
         * DRAG mode every finger aims. With the buttons on, the SPLIT
         * left-half stick is off (the joystick is the stick) and every
         * finger not on a button aims. */
        if (onscreen_buttons_on) {
            int hit = android_button_hit((float)px, (float)py);
            if (hit >= 0) {
                if (hit == AB_STICK) {
                    joy_id = (int)id;
                    joy_x = (float)px;
                    joy_y = (float)py;
                } else if (hit == AB_FIRE) {
                    new_fire_id = (int)id;
                    new_fire_x = px;
                    new_fire_y = py;
                }
                want[hit] = 1;
                continue;
            }
        }
        int left = !onscreen_buttons_on && touch_mode == PAD_TOUCH_SPLIT && px < dw / 2;
        if (left) {
            if (new_stick_id < 0) {
                new_stick_id = (int)id;
                stick_x = px;
                stick_y = py;
                have_stick = 1;
            }
        } else {
            if (new_aim_id < 0) {
                new_aim_id = (int)id;
                new_aim_x = px;
                new_aim_y = py;
            }
        }
    }
    if (onscreen_buttons_on) {
        for (int i = 0; i < AB_COUNT; i++) {
            if (i == AB_SKIP)
                continue;   /* Skip never shows in gameplay */
            android_button_set(i, want[i]);
        }
    }

    /* Aim: relative motion of the aim finger (and of the FIRE finger, which
     * aims while it fires), applied only when the SAME finger drove the
     * view last frame too; a finger newly promoted to aim just re-anchors,
     * so a recycled touch id can never make the view jump. OpenIGI
     * 2-frame smoothing: the applied delta is the average of this frame's
     * and the previous frame's delta, so the drag tracks the finger 1:1
     * with no jump on finger-down and no stutter while dragging. The
     * accumulated delta is flushed once, below, so the two sources add
     * instead of fighting. */
    int aim_moved = new_aim_id >= 0 && gp_aim_active && new_aim_id == gp_aim_id;
    int fire_moved = new_fire_id >= 0 && gp_fire_id >= 0 && new_fire_id == gp_fire_id;
    if (aim_moved) {
        int dx = new_aim_x - gp_aim_x, dy = new_aim_y - gp_aim_y;
        float fdx = (float)dx * scale, fdy = (float)dy * scale;
        float sdx = (fdx + gp_prev_dx) * 0.5f, sdy = (fdy + gp_prev_dy) * 0.5f;
        gp_prev_dx = fdx;
        gp_prev_dy = fdy;
        gp_acc_x += sdx;
        gp_acc_y += sdy;
    } else {
        gp_prev_dx = gp_prev_dy = 0.0f;
    }
    if (fire_moved) {
        int dx = new_fire_x - gp_fire_x, dy = new_fire_y - gp_fire_y;
        float fdx = (float)dx * scale, fdy = (float)dy * scale;
        float sdx = (fdx + gp_fire_prev_dx) * 0.5f, sdy = (fdy + gp_fire_prev_dy) * 0.5f;
        gp_fire_prev_dx = fdx;
        gp_fire_prev_dy = fdy;
        gp_acc_x += sdx;
        gp_acc_y += sdy;
    } else {
        gp_fire_prev_dx = gp_fire_prev_dy = 0.0f;
    }
    if (!aim_moved && !fire_moved)
        gp_acc_x = gp_acc_y = 0.0f;
    {
        int32_t mx = (int32_t)gp_acc_x, my = (int32_t)gp_acc_y;
        gp_acc_x -= (float)mx;
        gp_acc_y -= (float)my;
        mouse_motion(mx, my);
    }
    gp_aim_active = new_aim_id >= 0;
    gp_aim_id = new_aim_id;
    gp_aim_x = new_aim_x;
    gp_aim_y = new_aim_y;
    gp_fire_id = new_fire_id;
    gp_fire_x = new_fire_x;
    gp_fire_y = new_fire_y;

    /* Virtual movement stick (SPLIT left half): publish the wanted
     * directions; platform_pump merges them with the physical stick. */
    if (have_stick) {
        if (new_stick_id != gp_stick_id) {
            gp_stick_ax = stick_x;
            gp_stick_ay = stick_y;
        }
        gp_stick_id = new_stick_id;
        int ox = stick_x - gp_stick_ax, oy = stick_y - gp_stick_ay;
        /* P0-5: per-direction hysteresis (see stick_dir_hold) -- engage at
         * 0.40 of radius, release under 0.22. */
        vstick_want[0] = stick_dir_hold(&stick_held_dir[0], (float)-oy, (float)stick_radius, (float)stick_dead);
        vstick_want[1] = stick_dir_hold(&stick_held_dir[1], (float)oy, (float)stick_radius, (float)stick_dead);
        vstick_want[2] = stick_dir_hold(&stick_held_dir[2], (float)-ox, (float)stick_radius, (float)stick_dead);
        vstick_want[3] = stick_dir_hold(&stick_held_dir[3], (float)ox, (float)stick_radius, (float)stick_dead);
    } else {
        gp_stick_id = -1;
        stick_held_clear();
        vstick_want[0] = vstick_want[1] = vstick_want[2] = vstick_want[3] = 0;
    }

    /* On-screen joystick (when on): the finger on it anchors at the
     * joystick's centre and drives the movement stick by deflection,
     * replacing the SPLIT left-half stick above (which is off when the
     * buttons are on). The knob follows the finger, clamped inside the
     * ring; directions flip at ~40% deflection, as the pad's 40/128. */
    if (onscreen_buttons_on) {
        if (joy_id >= 0) {
            float cx = android_rects[AB_STICK].cx, cy = android_rects[AB_STICK].cy;
            float r = android_rects[AB_STICK].w * 0.5f;
            float dx = joy_x - cx, dy = joy_y - cy;
            float len = sqrtf(dx * dx + dy * dy);
            float cl = len > r * 0.70f ? r * 0.70f : len;   /* knob stays in the ring */
            if (len > 0.001f) {
                android_stick_kx = dx / len * cl;
                android_stick_ky = dy / len * cl;
            } else {
                android_stick_kx = android_stick_ky = 0.0f;
            }
            /* P0-5: per-direction hysteresis (see stick_dir_hold) -- engage
             * at 0.40 of the ring radius, release under 0.22. */
            vstick_want[0] = stick_dir_hold(&stick_held_dir[0], -dy, r, (float)stick_dead);
            vstick_want[1] = stick_dir_hold(&stick_held_dir[1], dy, r, (float)stick_dead);
            vstick_want[2] = stick_dir_hold(&stick_held_dir[2], -dx, r, (float)stick_dead);
            vstick_want[3] = stick_dir_hold(&stick_held_dir[3], dx, r, (float)stick_dead);
            android_stick_finger = joy_id;
        } else {
            android_stick_finger = -1;
            android_stick_kx = android_stick_ky = 0.0f;
            stick_held_clear();
            vstick_want[0] = vstick_want[1] = vstick_want[2] = vstick_want[3] = 0;
        }
    }
}

/* Motion never creates a finger. In particular, ignore any late motion that
 * SDL delivers after UP so it cannot resurrect a released tap as a stuck
 * active finger. */
static void touch_finger_motion(SDL_FingerID id, float nx, float ny)
{
    int dw, dh;
    platform_get_drawable_size(&dw, &dh);
    for (int i = 0; i < MAX_FINGERS; i++) {
        if (fingers[i].active && !fingers[i].released && fingers[i].id == id) {
            fingers[i].x = nx * dw;
            fingers[i].y = ny * dh;
            return;
        }
    }
}

static void front_touch(void)
{
    /* Release a held tap click once the game has had polls to see it. */
    if (tap_click && --tap_click == 0)
        pad_mouse_button(0, 0);
    /* Release an arrow key pressed by a tap on a value widget
     * (ListBox/ToggleBox) after 2 polls, so the game's once-per-frame
     * input poll sees it down for at least one frame. */
    if (arrow_key_held && --arrow_key_frames <= 0) {
        pad_key(arrow_key_held, 0);
        arrow_key_held = 0;
    }
    /* Release TAP buttons whose ~100 ms hold has expired (see
     * android_button_set / android_tap_tick). */
    android_tap_tick();
    if (!front_touch_on)
        return;
    TouchReport t;
    touch_report_build(&t);
    /* Customise Controls mode: the buttons are dragged/resized here,
     * never as game input. The game is in gameplay (the pause menu was
     * popped by the entry's Click), so no mode computation is needed;
     * every touch is swallowed by the customise branch. */
    if (g_customise_mode) {
        front_customise_touch(&t);
        return;
    }
    /* Mode: 0 = menus / map computer, 1 = gameplay, 2 = in-engine cutscene.
     * The cutscene shows only the Skip button (Escape); the computer shows
     * only Map (tap it to close the map); gameplay shows the full set. */
    int computer = igi_computer_active();
    int32_t menu_cursor_x = 0, menu_cursor_y = 0;
    int menu_open = !computer && igi_menu_cursor(&menu_cursor_x, &menu_cursor_y);
    int mode;
    if (onscreen_buttons_on && igi_ui_state() == AND_UI_CUTSCENE)
        mode = 2;
    /* Pausing does not change the guest's gameplay state. When a menu window
     * is open over gameplay (pause/options/mission dialogs), route touch to
     * its click path instead of treating it as camera aim. */
    else if (!computer && pad_in_gameplay() && !menu_open)
        mode = 1;
    else
        mode = 0;
    /* On a change of mode, let go of anything the old mode held and forget
     * its touch, so nothing sticks and the new mode starts fresh. */
    static int last_mode = -1;
    if (mode != last_mode) {
        if (last_mode == 1)
            front_gameplay_reset();
        else if (last_mode == 0)
            front_menu_reset();
        if (mode == 2 || last_mode == 2)
            skip_reset();   /* a cutscene starting (or ending) restarts the hold */
        android_buttons_release_all();
        last_mode = mode;
    }
    /* P1-9 / P0-8: while a pad is connected, touch gameplay, computer and
     * cutscene input is gated off (the pad's Start/Back do those jobs) and
     * anything the touch held is released. Menus are NOT gated (touch
     * still drives the pointer there, as in the old port), and customise
     * mode is excepted. Disconnect restores touch: the next pump runs the
     * normal branches with nothing held. */
    if (android_pad_connected() && !g_customise_mode &&
        (mode == 1 || mode == 2 || (mode == 0 && computer))) {
        android_buttons_release_all();
        if (mode == 1)
            front_gameplay_reset();
        else if (mode == 0)
            front_menu_reset();
        else
            skip_reset();
        return;
    }
    if (mode == 2) {
        /* Cutscene: Skip is a HOLD (P0-9), not a tap -- a finger anywhere
         * for 0.9 s, with a progress ring; anything else is ignored while
         * the cutscene plays. */
        skip_cutscene_update(&t);
        return;
    }
    if (mode == 1) {
        touch_menu_tap_pending = 0;
        front_gameplay_touch(&t);
        return;
    }
    /* Menus / map computer. While the computer is up, a finger on the Map
     * button closes the map (MapComputer) instead of working the trackpad;
     * the touch is swallowed while it is held. */
    if (onscreen_buttons_on && computer) {
        touch_menu_tap_pending = 0;
        android_buttons_layout();
        int on_map = 0;
        for (int i = 0; i < t.n; i++) {
            if (android_button_hit((float)t.r[i].x, (float)t.r[i].y) == AB_MAP) {
                on_map = 1;
                break;
            }
        }
        android_button_set(AB_MAP, on_map);
        if (on_map)
            return;
    }
    /* SDL may deliver a complete tap between two game polls. Capture the
     * release in the event handler and consume it here so widget activation
     * does not depend on the old finger being visible for an extra frame. */
    if (mode == 0 && !computer && touch_menu_tap_pending) {
        int32_t gx, gy;
        to_game(touch_menu_tap_x, touch_menu_tap_y, &gx, &gy);
        touch_menu_tap_pending = 0;
        menu_active = menu_clicking = 0;
        if (!pad_capturing_key()) {
            int r = menu_tap_activate(gx, gy);
            if (r == 1) {
                menu_click_pending = 0;
                menu_seek_posted = 0;
                /* The same finger-up remains in TouchReport for one poll. Do not
                 * activate it again through front_menu_touch's release path. */
                touch_skip_release_click = 1;
            } else if (r == 2) {
                /* Dialog button: a real click is pending (menu_click_pending,
                 * steered in front_touch below). Do NOT clear it, and do not
                 * let the release path re-activate this tap. */
                touch_skip_release_click = 1;
            }
        }
        /* Raw touches -- if the tap hit no widget, do NOTHING (no cursor
         * steering, no deferred click). The deferred-click machinery below
         * is the map computer's and a dialog button's (both set
         * menu_click_pending); a menu tap on empty space is inert. */
    }
    /* A deferred tap click -- MAP COMPUTER ONLY: the computer's release
     * path sets menu_click_pending when the cursor has not yet arrived on
     * the tapped point (relative motion). Keep steering to the tap point
     * and fire the click once the cursor is on it; give up after a short
     * wait so a stale tap never clicks later. Only while no finger is
     * down -- a new touch supersedes it (front_menu_touch clears it).
     * Menu taps never set this (raw touches: direct activation or
     * nothing). */
    if (menu_click_pending && t.n == 0 && !tap_click) {
        if (menu_seek_step(menu_click_x, menu_click_y, menu_click_computer)) {
            pad_mouse_button(0, 1);
            tap_click = TAP_CLICK_HOLD;
            menu_click_pending = 0;
        } else if (++menu_click_wait > 60) {
            menu_click_pending = 0;
        }
    }
    front_menu_touch(&t, computer);
}

/* ---- gyroscope aim (P1-1) -------------------------------------------------
 * The old port's gyro (MainActivity.setupGyro + GameHost.TouchControls):
 * TYPE_GYROSCOPE at SENSOR_DELAY_GAME; rates (rad/s) integrated per event
 * into angle deltas, dt = (timestamp - last)/1e9, events with dt <= 0 or
 * dt > 0.1 s dropped; landscape axes swapped and negated (yawDelta =
 * -values[0]*dt, pitchDelta = -values[1]*dt); converted to mouse counts
 * through the gyro's own sensitivity (geometric, like mouse: radians per
 * count = 0.000175 x 20^sensitivity); per-axis invert toggles; off by
 * default, sensitivity 0.5. Motion is drained every frame in Play even
 * while disabled (no stale pile-up on enable), and applied only in Play
 * with no pad connected.
 *
 * Here the sensor comes through SDL (SDL_SENSORUPDATE, SDL_SENSOR_GYRO;
 * SDL's gyro values are rad/s on the same device axes as Android's
 * SensorEvent, so the old mapping applies unchanged). The settings live
 * in gyro_settings.h (a separate subagent wires the options rows to
 * them). The axis SIGNS are a best guess for landscape and must be
 * verified on a real device -- see gyro_settings.h. */
int gyro_enabled;          /* off by default */
float gyro_sensitivity = 0.5f;
int gyro_invert_yaw;
int gyro_invert_pitch;
static SDL_Sensor *gyro_sensor;
static double gyro_acc_yaw, gyro_acc_pitch;   /* radians accumulated since the last pump */
static float gyro_rem_x, gyro_rem_y;          /* sub-count remainders */
static uint64_t gyro_last_us;                 /* hardware timestamp of the last event, µs */
static uint32_t gyro_last_ms;                 /* SDL timestamp of the last event, ms */

static void gyro_open(void)
{
    int n = SDL_NumSensors();
    for (int i = 0; i < n; i++) {
        if (SDL_SensorGetDeviceType(i) == SDL_SENSOR_GYRO) {
            gyro_sensor = SDL_SensorOpen(i);
            if (gyro_sensor)
                rt_log("android: gyroscope opened: %s", SDL_SensorGetDeviceName(i));
            else
                rt_log("android: gyroscope found but SDL_SensorOpen failed: %s", SDL_GetError());
            return;
        }
    }
    rt_log("android: no gyroscope sensor found (gyro aim unavailable)");
}

/* Drain the accumulated gyro motion once per pump (called from
 * platform_pump). The drain runs even while disabled or out of Play, so
 * enabling the gyro mid-session never spins the view from a stale
 * pile-up. Applied only in Play with no pad connected, like the old
 * port. */
static void gyro_apply(void)
{
    double yaw = gyro_acc_yaw, pitch = gyro_acc_pitch;
    gyro_acc_yaw = gyro_acc_pitch = 0.0;
    if (!gyro_enabled || !pad_in_gameplay() || android_pad_connected())
        return;
    if (yaw == 0.0 && pitch == 0.0)
        return;
    if (gyro_invert_yaw)
        yaw = -yaw;
    /* The old port flips the pitch when GyroInvertPitch differs from the
     * profile's InvertMouse; retail's InvertMouse is off by default and
     * is not readable from guest memory here, so it is assumed off: the
     * toggle alone flips the pitch. If Ray turns Invert Mouse on in
     * Options -> Controls, the gyro pitch will feel inverted until the
     * guest value is read (follow-up). */
    if (gyro_invert_pitch)
        pitch = -pitch;
    float sens = gyro_sensitivity;
    if (sens < 0.0f)
        sens = 0.0f;
    else if (sens > 1.0f)
        sens = 1.0f;
    /* MouseLookSettings.FromSensitivity: radians per count, geometric
     * between 0.000175 and 0.0035. */
    float rpc = 0.000175f * powf(20.0f, sens);
    float cpr = 1.0f / (rpc < 0.00001f ? 0.00001f : rpc);
    gyro_rem_x += (float)(yaw * (double)cpr);
    gyro_rem_y += (float)(pitch * (double)cpr);
    int32_t mx = (int32_t)gyro_rem_x, my = (int32_t)gyro_rem_y;
    gyro_rem_x -= (float)mx;
    gyro_rem_y -= (float)my;
    mouse_motion(mx, my);
}

/* ---- game controller ---------------------------------------------------- */
/* SDL_GameController (a Bluetooth / USB pad on Android). Buttons and sticks
 * drive the same pad controls the Vita uses (pad_input.h), so Options ->
 * Controls bindings apply unchanged. This is the PHYSICAL controller
 * path only; the on-screen buttons do not go through it. */

static SDL_GameController *controller;
static const struct {
    SDL_GameControllerButton button;
    PadControl control;
} controller_map[] = {
    { SDL_CONTROLLER_BUTTON_A, PAD_CROSS },
    { SDL_CONTROLLER_BUTTON_B, PAD_CIRCLE },
    { SDL_CONTROLLER_BUTTON_X, PAD_SQUARE },
    { SDL_CONTROLLER_BUTTON_Y, PAD_TRIANGLE },
    { SDL_CONTROLLER_BUTTON_LEFTSHOULDER, PAD_L },
    { SDL_CONTROLLER_BUTTON_RIGHTSHOULDER, PAD_R },
    { SDL_CONTROLLER_BUTTON_BACK, PAD_SELECT },
    { SDL_CONTROLLER_BUTTON_START, PAD_START },
    { SDL_CONTROLLER_BUTTON_DPAD_UP, PAD_DPAD_UP },
    { SDL_CONTROLLER_BUTTON_DPAD_DOWN, PAD_DPAD_DOWN },
    { SDL_CONTROLLER_BUTTON_DPAD_LEFT, PAD_DPAD_LEFT },
    { SDL_CONTROLLER_BUTTON_DPAD_RIGHT, PAD_DPAD_RIGHT },
    { SDL_CONTROLLER_BUTTON_LEFTSTICK, PAD_L3 },
    { SDL_CONTROLLER_BUTTON_RIGHTSTICK, PAD_R3 },
};
#define N_CONTROLLER_BUTTONS (sizeof(controller_map) / sizeof(controller_map[0]))

/* (The old L2/R2 ext map lived here; the triggers now drive PAD_L2/PAD_R
 * directly from the axis handler below, so the map is gone.) */

/* Left stick directions, and the right stick's last axes (read in
 * platform_pump, scaled by elapsed time like the Vita's right stick). */
static const PadControl stick_controls[4] = { PAD_LSTICK_UP, PAD_LSTICK_DOWN, PAD_LSTICK_LEFT, PAD_LSTICK_RIGHT };
static uint8_t cstick_held[4];
static uint8_t pad_stick_held[4];   /* P0-5 hysteresis latch for the pad's left stick */
static int16_t ctrl_lx, ctrl_ly, ctrl_rx, ctrl_ry;
static int16_t ctrl_lt, ctrl_rt;   /* P0-8: trigger axes, 0..32767 */
static uint64_t last_look;

/* P0-8: the gamepad numbers from the old port (GameHost.TouchControls.cs,
 * GamepadState.cs, MouseLookSettings.cs).
 *   - stick dead zone 0.18, WITH rescaling, so full deflection is still
 *     full deflection (the old DeadZoned).
 *   - trigger threshold 0.35 (axes, 0..1).
 *   - right-stick look: up to one full turn per second (2*pi rad/s) at
 *     full deflection, times the controller-sensitivity gain (a two-piece
 *     geometric curve anchored so 0.4 = exactly 1x).
 *   - the radians are converted to mouse counts through the profile's
 *     mouse sensitivity, so the counts come back out as exactly the
 *     radians asked for. The conversion is anchored at the fresh tree's
 *     own bench (bench.c TURN_UNITS: 2400 counts per full turn at default
 *     sensitivity), scaled geometrically in the sensitivity with the old
 *     20x law -- see ctrl_counts_per_radian. The profile's mouse
 *     sensitivity itself is NOT readable from guest memory here, so the
 *     retail default 0.4 is used (TODO: read it; until then a player who
 *     changed the retail Mouse Sensitivity slider will see the pad turn
 *     rate drift with it).
 * The old flat rate was 900 counts/s at full deflection (the checklist's
 * "9 counts/s" misread LOOK_PER_UNIT; the code said 900). The new rate
 * is 2400 counts/s at full deflection with gain 1 -- 2.67x faster, and
 * the gain curve now moves it instead of the flat stick_sensitivity
 * multiplier (which feeds the gain curve instead). */
#define CTRL_DEADZONE_FRAC 0.18f
#define CTRL_TRIGGER_THRESHOLD 0.35f

/* Dead zone with rescaling: deflection in -1..1, 0 inside the zone, and
 * the remainder stretched so full deflection is still full deflection. */
static float ctrl_deadzoned(int v)
{
    float f = (float)v / 32768.0f;
    float m = fabsf(f);
    if (m <= CTRL_DEADZONE_FRAC)
        return 0.0f;
    return (f < 0.0f ? -1.0f : 1.0f) * (m - CTRL_DEADZONE_FRAC) / (1.0f - CTRL_DEADZONE_FRAC);
}

/* The controller look's gain from the controller sensitivity: the old
 * two-piece geometric curve anchored at the default (0.4 = exactly 1x).
 * The fresh tree has no 0..1 controller-sensitivity slider; the
 * user-facing control is igi.cfg stick_sensitivity (a multiplier,
 * default 1.0), so the effective slider is 0.4 x that multiplier,
 * clamped to 0..1: gain 1 at the default, ~0.32x at x0.5, ~3.3x at x2.0.
 * Below the default the curve steepens to 0.1x at 0 (2.5 decades per
 * unit); above it follows the mouse geometric law (20x per unit). */
static float ctrl_look_gain(void)
{
    float s = 0.4f * stick_sensitivity;
    if (s < 0.0f)
        s = 0.0f;
    else if (s > 1.0f)
        s = 1.0f;
    float offset = s - 0.4f;
    if (offset <= 0.0f)
        return powf(10.0f, 2.5f * offset);
    return powf(20.0f, offset);   /* MaxRadiansPerCount / MinRadiansPerCount */
}

/* Mouse counts per radian at the profile's mouse sensitivity. Anchored at
 * the bench's 2400 counts per full turn at the default sensitivity 0.4,
 * scaled geometrically (the old 20x law) in the sensitivity -- which is
 * assumed at its 0.4 default here (see the note above). */
static float ctrl_counts_per_radian(void)
{
    return 2400.0f / 6.283185307179586f;   /* TURN_UNITS / 2*pi */
}

/* Right stick deflection (dead-zoned, -1..1) -> mouse counts per second
 * (gameplay), or a fixed slow menu cursor (menus), like the Vita's
 * look_speed. In gameplay the deflection is a turn rate (2*pi rad/s at
 * full deflection, times the gain), converted to counts; in menus the
 * old 650 counts/s curve on the deflection is kept. */
static float ctrl_look_speed(float defl)
{
    if (defl == 0.0f)
        return 0.0f;
    if (pad_in_gameplay())
        return defl * 6.283185307179586f * ctrl_look_gain() * ctrl_counts_per_radian();
    float n = fabsf(defl);
    float s = 650.0f * (0.25f * n + 0.75f * n * n);
    return defl < 0.0f ? -s : s;
}

static int android_pad_connected(void)
{
    return controller != NULL;
}

static void controller_open(int device_index)
{
    if (controller)
        return;
    if (!SDL_IsGameController(device_index))
        return;
    controller = SDL_GameControllerOpen(device_index);
    if (controller)
        rt_log("android: controller opened: %s", SDL_GameControllerName(controller));
}

static void controller_close(void)
{
    if (!controller)
        return;
    SDL_GameControllerClose(controller);
    controller = NULL;
    /* P0-8 / P1-9: disconnect releases everything the pad held -- a pad
     * that disconnects sends no button-up events, so without this its keys
     * would stick. The touch HUD comes back on the next pump (the P1-9
     * gate in front_touch lifts as soon as android_pad_connected is 0). */
    for (unsigned i = 0; i < N_CONTROLLER_BUTTONS; i++)
        pad_control(controller_map[i].control, 0);
    pad_control(PAD_R, 0);    /* right trigger (Fire) */
    pad_control(PAD_L2, 0);   /* left trigger (Aim) */
    ctrl_lx = ctrl_ly = ctrl_rx = ctrl_ry = 0;
    ctrl_lt = ctrl_rt = 0;
    last_look = 0;
    pad_stick_held[0] = pad_stick_held[1] = pad_stick_held[2] = pad_stick_held[3] = 0;
    for (int i = 0; i < 4; i++)
        if (cstick_held[i]) {
            cstick_held[i] = 0;
            pad_control(stick_controls[i], 0);
        }
    rt_log("android: controller disconnected (pad-held keys released, touch restored)");
}

/* ---- events ------------------------------------------------------------- */

static void handle_key_event(const SDL_Event *e)
{
    int down = e->type == SDL_KEYDOWN;
    /* Customise Controls mode: Escape (hardware keyboard) or the
     * Android Back button exits customise mode (saving the layout) and the
     * key is swallowed -- it must not also pause/unpause the game. The Back
     * button has no DIK mapping (platform_sdl_to_dik returns 0 for it), so
     * it is recognised by scancode here. */
    if (g_customise_mode && down && !e->key.repeat &&
        (e->key.keysym.scancode == SDL_SCANCODE_ESCAPE ||
         e->key.keysym.scancode == SDL_SCANCODE_AC_BACK)) {
        android_customise_exit();
        return;
    }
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
    case SDL_FINGERDOWN:
        touch_finger_down(e->tfinger.fingerId, e->tfinger.x, e->tfinger.y);
        break;
    case SDL_FINGERMOTION:
        touch_finger_motion(e->tfinger.fingerId, e->tfinger.x, e->tfinger.y);
        break;
    case SDL_FINGERUP:
        touch_finger_up(e->tfinger.fingerId);
        break;
    case SDL_SENSORUPDATE:
        /* P1-1: gyroscope rates (rad/s) integrated per event into angle
         * deltas. SDL gives the hardware timestamp in µs when the device
         * provides one, else the SDL ms stamp; the first event only
         * anchors the clock. Events with dt <= 0 or dt > 0.1 s are
         * dropped, exactly like the old Java (dt = (ts - last)/1e9). The
         * accumulated radians are drained in platform_pump (gyro_apply),
         * even while disabled. */
        if (gyro_sensor && e->sensor.which == SDL_SensorGetInstanceID(gyro_sensor)) {
            double dt = -1.0;
            if (e->sensor.timestamp_us && gyro_last_us)
                dt = (double)(e->sensor.timestamp_us - gyro_last_us) / 1000000.0;
            else if (e->sensor.timestamp && gyro_last_ms)
                dt = (double)(e->sensor.timestamp - gyro_last_ms) / 1000.0;
            gyro_last_us = e->sensor.timestamp_us;
            gyro_last_ms = e->sensor.timestamp;
            if (dt > 0.0 && dt <= 0.1) {
                /* Landscape axes, swapped and negated (old Java: "a best
                 * guess for landscape, must be verified on a real
                 * device"). */
                gyro_acc_yaw += (double)(-e->sensor.data[0]) * dt;
                gyro_acc_pitch += (double)(-e->sensor.data[1]) * dt;
            }
        }
        break;
    case SDL_CONTROLLERDEVICEADDED:
        controller_open(e->cdevice.which);
        break;
    case SDL_CONTROLLERDEVICEREMOVED:
        /* P2-6: only our own controller's removal closes it -- a second
         * pad disconnecting must not drop the first pad. (For REMOVED,
         * which is the instance id; for ADDED above it is the device
         * index.) */
        if (controller && e->cdevice.which == SDL_JoystickInstanceID(SDL_GameControllerGetJoystick(controller)))
            controller_close();
        break;
    case SDL_CONTROLLERBUTTONDOWN:
    case SDL_CONTROLLERBUTTONUP: {
        /* P2-6: a second pad cannot inject input -- button events from
         * any controller but the opened one are ignored. */
        if (!controller || e->cbutton.which != SDL_JoystickInstanceID(SDL_GameControllerGetJoystick(controller)))
            break;
        int down = e->type == SDL_CONTROLLERBUTTONDOWN;
        for (unsigned i = 0; i < N_CONTROLLER_BUTTONS; i++)
            if (controller_map[i].button == e->cbutton.button)
                pad_control(controller_map[i].control, down);
        break;
    }
    case SDL_CONTROLLERAXISMOTION:
        /* P2-6: axes from any controller but the opened one are ignored. */
        if (!controller || e->caxis.which != SDL_JoystickInstanceID(SDL_GameControllerGetJoystick(controller)))
            break;
        switch (e->caxis.axis) {
        case SDL_CONTROLLER_AXIS_LEFTX: ctrl_lx = e->caxis.value; break;
        case SDL_CONTROLLER_AXIS_LEFTY: ctrl_ly = e->caxis.value; break;
        case SDL_CONTROLLER_AXIS_RIGHTX: ctrl_rx = e->caxis.value; break;
        case SDL_CONTROLLER_AXIS_RIGHTY: ctrl_ry = e->caxis.value; break;
        /* P0-8: the triggers are axes (0..32767), thresholded at 0.35
         * (GamepadState.TriggerThreshold). RT is Fire (PAD_R, the pad
         * scheme's Fire control, held while past the threshold); LT is
         * Aim (PAD_L2, a spare: no pad control is bound to AlternateFire
         * by default, so the player binds PAD_L2 to it in Options ->
         * Controls -- see the report). */
        case SDL_CONTROLLER_AXIS_TRIGGERLEFT:
            ctrl_lt = e->caxis.value;
            pad_control(PAD_L2, e->caxis.value > (int16_t)(CTRL_TRIGGER_THRESHOLD * 32767.0f));
            break;
        case SDL_CONTROLLER_AXIS_TRIGGERRIGHT:
            ctrl_rt = e->caxis.value;
            pad_control(PAD_R, e->caxis.value > (int16_t)(CTRL_TRIGGER_THRESHOLD * 32767.0f));
            break;
        default: break;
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

    /* Touch (front panel): menu tap-to-click, gameplay drag-to-look, SPLIT
     * virtual stick. Runs every pump from the finger table, like the Vita. */
    front_touch();
    gyro_apply();   /* P1-1: drain the accumulated gyro motion (even while disabled) */
    /* Retire lifted fingers only after front_touch has consumed this frame's
     * report. The next poll then runs the normal release/tap path. */
    for (int i = 0; i < MAX_FINGERS; i++)
        if (fingers[i].active && fingers[i].released)
            fingers[i].active = 0;

    /* Controller sticks: left stick = four movement controls (OR'd with the
     * touch virtual stick -- pad_control is not reference counted, so the
     * two sources share one press per direction, like the Vita); right
     * stick = relative mouse look, scaled by elapsed time.
     * The virtual-stick merge MUST run on a touch-only phone
     * (controller == NULL). It used to live inside `if (controller)`, so
     * vstick_want was never published and the joystick could never move
     * the player -- the Vita merges it unconditionally every pump. Only
     * the physical right-stick look stays controller-gated. */
    {
        /* P0-8 / P0-5: the pad's left stick uses the same Hold() hysteresis
         * as the touch stick (engage 0.40, release 0.22, per direction, on
         * the raw -1..1 deflection). The 0.40 engage IS the stick's dead
         * zone -- nothing below 0.40 moves -- so the 0.18 dead zone is
         * subsumed by it, not applied on top: dead-zoning first would push
         * the engage point to ~0.51 raw. The 0.18 DeadZoned rescale
         * applies to the right stick's look (ctrl_deadzoned, below). */
        float lx = 0.0f, ly = 0.0f;
        if (controller) {
            lx = (float)ctrl_lx / 32768.0f;
            ly = (float)ctrl_ly / 32768.0f;
        }
        uint8_t want[4] = {
            (uint8_t)stick_dir_hold(&pad_stick_held[0], -ly, 1.0f, 0.0f),
            (uint8_t)stick_dir_hold(&pad_stick_held[1], ly, 1.0f, 0.0f),
            (uint8_t)stick_dir_hold(&pad_stick_held[2], -lx, 1.0f, 0.0f),
            (uint8_t)stick_dir_hold(&pad_stick_held[3], lx, 1.0f, 0.0f),
        };
        for (int i = 0; i < 4; i++) {
            uint8_t w = want[i] || vstick_want[i];
            if (w != cstick_held[i]) {
                cstick_held[i] = w;
                pad_control(stick_controls[i], w);
            }
        }
    }
    if (controller) {
        uint64_t now = SDL_GetPerformanceCounter();
        if (last_look) {
            float dt = (float)(now - last_look) / (float)SDL_GetPerformanceFrequency();
            if (dt > 0.1f)
                dt = 0.1f;
            if (dt > 0.0f) {
                /* P0-8: the right stick is dead-zoned (0.18, rescaled)
                 * and its deflection is a turn rate through
                 * ctrl_look_speed. */
                float rx = ctrl_deadzoned(ctrl_rx), ry = ctrl_deadzoned(ctrl_ry);
                static float acc_x, acc_y;
                acc_x += ctrl_look_speed(rx) * dt;
                acc_y += ctrl_look_speed(ry) * dt;
                int32_t mx = (int32_t)acc_x, my = (int32_t)acc_y;
                acc_x -= (float)mx;
                acc_y -= (float)my;
                mouse_motion(mx, my);
            }
        }
        last_look = now;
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
