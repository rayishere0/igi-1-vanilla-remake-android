/* Android implementation of the platform layer (SDL2).
 *
 * SDL2's Android port owns the window, the OpenGL ES context, the audio
 * device, the activity lifecycle and the input (hardware keyboard,
 * touchscreen, Bluetooth mouse). The game's fixed function desktop GL runs
 * on top of that context through gl4es -- the same role vitaGL plays on
 * the Vita, so the renderer (render_gl.c / render_backend.c) is unchanged
 * except for the old-port touch drawing (bk_buttons style 2) and the
 * platform_android_draw_overlays() hook in render_gl.c.
 *
 * Controls:
 *   - Bluetooth / USB keyboard: shared SDL scancode tables; BACK posts
 *     one Escape.
 *   - Touchscreen: Ray's previous completed IGI 1 project's controls
 *     (old_touch_controls.c + android_touch.c), the sole implementation.
 *     Modes None/Pointer/Play/Cutscene/Computer/Customizing; anchored
 *     1920x1080 design-unit layout; floating stick; right Fire drag aims;
 *     plain standard-text Menu/Map; no Sprint/PrevWeapon/door/figure.
 *     Persistence is touch_layout.json; the deleted controls_layout.cfg
 *     and igi.cfg touch keys are ignored. Menus/map computer keep Ray's
 *     raw direct-cursor bridge below. Cutscenes keep hold-anywhere skip.
 *   - Bluetooth / USB mouse: relative motion and buttons, like the desktop.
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
#include "old_touch_controls.h"
#include "android_settings.h"
#include "android_touch.h"
#include "bench.h"
#include "igi_controls.h"
#include "igi_fixes.h"
#include "freecam.h"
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

#define DIK_ESCAPE 0x01u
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

/* ---- settings / old-port touch controls -------------------------------- */

static float android_stick_fx, android_stick_fy;
static float android_stick_kx, android_stick_ky;
static int android_stick_active;

static void platform_android_apply_settings(void)
{
    android_settings_init();
    old_touch_init(android_storage_path());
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

/* ---- cutscene hold-to-skip (old-port logic) ------------------------------
 * Any finger held anywhere for 0.9 s fills the bottom-right ring; releasing
 * early drains it at 3x the fill rate (it does not snap back to zero). The
 * prompt shows for 3 s when a cutscene starts and while/just after holding,
 * fading over 0.25 s. Completing the hold sends Escape (the retail break
 * key the old tap-Skip button also sent -- still not device-proven) and
 * keeps it held until the cutscene state ends, as the old port's title
 * player expected. A finger still down after a completed skip cannot skip
 * the next cutscene in the same unbroken cutscene state: it must lift first.
 * There is deliberately no tap-Skip button.
 *
 * Post-mission-completion cutscene (Ray): no hold-to-skip option at
 * all there -- no prompt/ring and no skip action. igi_fixes.c
 * classifies that scene by state sequence (entered from gameplay
 * since the last loading screen/standalone menu; see igi_fixes.h for
 * the named failure modes). Suppression forces progress/opacity to
 * zero, releases any held Escape, and requires the finger to lift
 * before a later ordinary cutscene can be skipped, so a hold started
 * before completion cannot fire into or through it. */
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

static void cutscene_skip_update(int playing, int suppressed)
{
    uint32_t now = SDL_GetTicks();
    float seconds = skip_last_ms ? (float)(int32_t)(now - skip_last_ms) / 1000.0f : 0.0f;
    skip_last_ms = now;
    if (seconds < 0.0f)
        seconds = 0.0f;
    if (seconds > 0.1f)
        seconds = 0.1f;
    int held = skip_touch_count > 0;
    if (suppressed) {
        skip_was_playing = 0;
        skip_breaking = 0;
        skip_progress = 0.0f;
        skip_opacity = 0.0f;
        skip_since_active = 0.0f;
        skip_must_release = held;
        if (skip_escape_held) {
            skip_escape_held = 0;
            pad_key(DIK_ESCAPE, 0);
        }
        return;
    }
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
        /* skip_must_release is NOT cleared here: it is only set by a
         * fired skip or by post-mission suppression, and a finger that
         * has not lifted since must not skip this cutscene either. A
         * finger merely held over from gameplay has it clear and can
         * fill the ring, as before. */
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
    int dw, dh;
    platform_get_drawable_size(&dw, &dh);
    OldTouchMode mode;
    if (old_touch_customizing())
        mode = OTC_MODE_CUSTOMIZING;
    else if (igi_computer_active())
        mode = OTC_MODE_COMPUTER;
    else if (igi_ui_state() == WINDOW_STATE_CUTSCENE)
        mode = OTC_MODE_CUTSCENE;
    else {
        int32_t cx, cy;
        mode = (pad_in_gameplay() && !igi_menu_cursor(&cx, &cy))
             ? OTC_MODE_PLAY : OTC_MODE_POINTER;
    }
    ButtonsCmd c;
    int have = old_touch_build_cmd(mode, dw, dh, android_stick_active,
                                   android_stick_fx, android_stick_fy,
                                   android_stick_kx, android_stick_ky, &c);
    if (skip_opacity > 0.0f && !old_touch_customizing() && c.n < BUTTONS_MAX &&
        !(igi_ui_state() == WINDOW_STATE_CUTSCENE && igi_cutscene_post_mission())) {
        float scale = (float)dh / 1080.0f;
        float radius = 34.0f * scale;
        float thickness = 6.0f * scale;
        float cx = (float)dw - 80.0f * scale - radius;
        float cy = (float)dh - 80.0f * scale - radius;
        OnscreenButton *b = &c.b[c.n++];
        memset(b, 0, sizeof(*b));
        b->x = cx - radius - thickness;
        b->y = cy - radius - thickness;
        b->w = (radius + thickness) * 2.0f;
        b->h = b->w;
        b->style = 2;
        b->icon = AND_ICON_SKIP_RING;
        b->alpha = skip_opacity;
        b->progress = skip_progress;
        strncpy(b->text, "HOLD TO SKIP", sizeof(b->text) - 1);
        b->text_size = 30.0f * scale;
        b->text_r = b->text_g = b->text_b = 255;
        have = 1;
    }
    if (have && c.n > 0)
        render_onscreen_buttons(&c);
}

/* ---- touchscreen adapter ----------------------------------------------
 * Finger ingestion/roles/stick/look live in android_touch.c; layout,
 * actions and customiser live in old_touch_controls.c. This file adapts
 * SDL events and game state to those modules and keeps Ray's raw
 * menu/computer cursor bridge. */

static uint8_t vstick_want[4];   /* touch stick wants, up/down/left/right */

/* Apply one AtOut from the touch layer. */
static void at_apply(const AtOut *out)
{
    if (freecam_enabled()) {
        /* Free-cam debug: gameplay touch flies the camera instead of
         * driving Jones (he stands still; the world keeps running).
         * Stick = fly, look drag = rotate, Jump/Crouch held = up/down,
         * Scope held = fast. Menu/Map still pass so Ray can toggle it
         * off from pause -> Cheats; every other button is swallowed. */
        static int fc_up, fc_down, fc_fast;
        for (int i = 0; i < out->n_events; i++) {
            const AtEvent *e = &out->ev[i];
            if (e->kind == AT_EV_MOUSE_MOVE) {
                freecam_look(e->a, e->b);
            } else if (e->kind == AT_EV_BUTTON) {
                switch (e->a) {
                case OTC_JUMP:   fc_up = e->b; break;
                case OTC_CROUCH: fc_down = e->b; break;
                case OTC_SCOPE:  fc_fast = e->b; break;
                case OTC_MENU:
                case OTC_MAP:
                    old_touch_set(e->a, e->b, SDL_GetTicks());
                    break;
                default:
                    break;   /* swallowed: Jones does not act */
                }
            }
        }
        freecam_hold(fc_up, fc_down, fc_fast);
        freecam_stick(out->stick_x, out->stick_y, out->stick_active);
        android_stick_fx = out->stick_ox;
        android_stick_fy = out->stick_oy;
        android_stick_kx = out->stick_kx;
        android_stick_ky = out->stick_ky;
        android_stick_active = out->stick_active;
        memset(vstick_want, 0, sizeof(vstick_want));   /* Jones stands still */
        return;
    }
    for (int i = 0; i < out->n_events; i++) {
        const AtEvent *e = &out->ev[i];
        if (e->kind == AT_EV_BUTTON)
            old_touch_set(e->a, e->b, SDL_GetTicks());
        else if (e->kind == AT_EV_MOUSE_MOVE)
            mouse_motion(e->a, e->b);
    }
    android_stick_fx = out->stick_ox;
    android_stick_fy = out->stick_oy;
    android_stick_kx = out->stick_kx;
    android_stick_ky = out->stick_ky;
    android_stick_active = out->stick_active;
    memcpy(vstick_want, out->stick_want, sizeof(vstick_want));
}

static void at_build_frame(AtFrame *in, AtMode mode)
{
    memset(in, 0, sizeof(*in));
    int dw, dh;
    platform_get_drawable_size(&dw, &dh);
    in->dw = dw;
    in->dh = dh;
    in->mode = mode;
    in->sensitivity = old_touch_sensitivity();
    old_touch_stick_rest(dw, dh, &in->stick_cx, &in->stick_cy, &in->stick_reach);
    OldTouchSpot spots[OTC_COUNT];
    int n = old_touch_layout((OldTouchMode)mode, dw, dh, android_stick_active,
                             android_stick_fx, android_stick_fy,
                             android_stick_kx, android_stick_ky,
                             spots, OTC_COUNT);
    for (int i = 0; i < n && in->n_buttons < AT_MAX_BUTTONS; i++) {
        AtButton *b = &in->buttons[in->n_buttons++];
        b->id = spots[i].id;
        b->cx = spots[i].cx;
        b->cy = spots[i].cy;
        b->radius = spots[i].radius;
        b->x = spots[i].x;
        b->y = spots[i].y;
        b->w = spots[i].w;
        b->h = spots[i].h;
        b->visible = spots[i].visible;
        b->is_stick = spots[i].id == OTC_STICK;
        b->aims = spots[i].aims;
        b->text_only = spots[i].text_only;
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
    if (old_touch_customizing())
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

/* OTC_MAP when the touch lands on the computer overlay's plain-text Map
 * (old computer Close anchor), or -1 otherwise. */
static int raw_comp_btn = -1;
static int64_t raw_comp_btn_finger = -1;

static int raw_computer_button(float nx, float ny)
{
    int dw, dh;
    platform_get_drawable_size(&dw, &dh);
    return old_touch_computer_map_hit(nx, ny, dw, dh) ? OTC_MAP : -1;
}

static void front_touch(void)
{
    old_touch_tick(SDL_GetTicks());
    static int customising = 0;
    if (old_touch_customizing()) {
        cutscene_skip_update(0, 0);
        if (!customising) {
            customising = 1;
            at_reset();
            old_touch_release_all();
            memset(vstick_want, 0, sizeof(vstick_want));
        }
        int dw, dh;
        platform_get_drawable_size(&dw, &dh);
        TouchReport report;
        at_touch_report(&report);
        old_touch_customizer_poll(&report, dw, dh);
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
        at_reset();
        old_touch_release_all();
        last_mode = mode;
    }
    /* Cutscene hold-to-skip: active only in the cutscene state with no
     * menu/computer/customiser over it. Entering it releases every gameplay
     * control (a FIRE finger held across the cutscene start must not keep
     * firing) and forgets touch roles; the physical finger count is tracked
     * separately in handle_event, so that same held finger can still fill
     * the ring, exactly as the old port's AnyDown read did. */
    {
        static int was_cutscene_touch = 0;
        static int was_skip_suppressed = 0;
        int post_mission = cutscene && igi_cutscene_post_mission();
        int skip_playing = cutscene && !computer && !menu_open && !post_mission;
        int skip_suppressed = cutscene && !computer && !menu_open && post_mission;
        int cutscene_touch = skip_playing || skip_suppressed;
        if (cutscene_touch && !was_cutscene_touch) {
            at_reset();
            old_touch_release_all();
            memset(vstick_want, 0, sizeof(vstick_want));
        }
        if (skip_suppressed && !was_skip_suppressed)
            rt_log("touch: hold-to-skip suppressed in post-mission cutscene");
        was_cutscene_touch = cutscene_touch;
        was_skip_suppressed = skip_suppressed;
        cutscene_skip_update(skip_playing, skip_suppressed);
        /* Return for every cutscene, suppressed or not: gameplay touch
         * polling must never run under a cutscene. */
        if (cutscene_touch)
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
    if (mode == 0)
        return;
    AtFrame in;
    AtOut out;
    at_build_frame(&in, AT_MODE_PLAY);
    at_poll(&in, &out);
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
    if (old_touch_customizing()) {
        uint8_t dik = platform_sdl_to_dik(e->key.keysym.scancode);
        if (e->type == SDL_KEYDOWN && !e->key.repeat &&
            (e->key.keysym.scancode == SDL_SCANCODE_AC_BACK || dik == DIK_ESCAPE))
            old_touch_customizer_close(1);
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
                !old_touch_customizing() &&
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
        old_touch_note_touch();
        at_finger_down(e->tfinger.fingerId, e->tfinger.x, e->tfinger.y, dw, dh);
        rt_log("touch: FINGERDOWN id=%lld x=%.3f y=%.3f dw=%d dh=%d", (long long)e->tfinger.fingerId, e->tfinger.x, e->tfinger.y, dw, dh);
        /* Map computer + raw: a tap on Map or Pause drives the overlay button
         * instead of landing as a mouse click on the map underneath. */
        if (igi_computer_active()) {
            int btn = raw_computer_button(e->tfinger.x, e->tfinger.y);
            if (btn >= 0) {
                raw_comp_btn = btn;
                raw_comp_btn_finger = e->tfinger.fingerId;
                old_touch_set(btn, 1, SDL_GetTicks());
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
        /* No per-motion rt_log: it is a synchronous vsnprintf + stderr +
         * log-file fflush + logcat write on the game thread, inside the
         * SDL drain, at touch-report rate -- it delayed applying the
         * whole event batch and stole frame time. Down/up stay logged. */
        if (raw_menu_active() && raw_finger_id == e->tfinger.fingerId)
            raw_menu_place(e->tfinger.x, e->tfinger.y, 0);
        break;
    }
    case SDL_FINGERUP:
        cutscene_skip_touch_up(e->tfinger.fingerId);
        at_finger_up(e->tfinger.fingerId);
        rt_log("touch: FINGERUP id=%lld", (long long)e->tfinger.fingerId);
        if (raw_comp_btn >= 0 && raw_comp_btn_finger == e->tfinger.fingerId) {
            old_touch_set(raw_comp_btn, 0, SDL_GetTicks());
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
