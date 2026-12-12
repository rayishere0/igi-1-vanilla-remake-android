/* Game-specific behaviour fixes applied through entry hooks (rt_probe) that the
 * recompiler inserts into the functions listed in tools/recomp/gen.py GAME_HOOKS. */
#include "igi_fixes.h"
#include "igi_cheats.h"
#include "igi_cigarette.h"
#include "igi_ragdoll.h"
#include "igi_controls.h"
#include "bench.h"
#include "runtime.h"
#include "tick_rate.h"
#include "tick_test.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---- cutscene window ------------------------------------------------------
 * During an in-engine cutscene (the mission 1/2 ANYA fly-over briefing and the
 * end-of-mission scene) a UI window (render function 0x418970) sits in state 16.
 * Its render walks the window's embedded 2D queue node (window+0x266c), which in
 * the original game is empty while the scene plays. In the port that node still
 * holds the in-game menu's "Game Paused" screen (menusystem/ingamemenu.qvm): the
 * dark translucent fill and green gradient band (untextured) plus the "Game
 * Paused"/menu item glyphs (textured, font3.fnt), all drawn as pre-transformed
 * 2D over the letterboxed scene. None of this shows in the original game.
 *
 * The scene itself, the letterbox bars and the subtitle line are drawn through
 * other paths, so the whole 2D queue node of the cutscene window is suppressed
 * while it is in that state -- not just the untextured part, which left the menu
 * text visible. igi_skip_cutscene_2d() is the single authority; the draw backend
 * (shim/src/d3d7.c) calls it for every pre-transformed 2D draw. */

/* WINDOW_STATE_CUTSCENE (16u) lives in runtime/include/igi_fixes.h now --
 * the platform layer needs it too (hold-anywhere skip). */
#define WINDOW_STATE_GAMEPLAY 9u     /* the gameplay HUD window */
#define WINDOW_NODE_OFFSET 0x266Cu   /* 2D queue node embedded in the window */
#define NODE_STATE_OFFSET 0xCu       /* argument passed to the per-node setup */

/* A menu window keeps its own mouse cursor at window+0x27CC (WINDOW_MOUSE):
 * +0xC x, +0x10 y, in game-screen coordinates (the same space as the widget
 * rects and the controls list, see runtime/src/igi_controls.c). The menu moves
 * it only by the relative DirectInput mouse motion (window update 0x418415 adds
 * the read delta each frame; it ignores any absolute position), and every menu
 * widget is hit-tested against it by the shared 0x4248A0. So the front touch
 * must drive it by posting a relative delta to reach the finger, not by jumping
 * an absolute position -- analogous to the map computer (see
 * shim/src/platform_vita.c front_menu_touch and igi_computer_active). */
#define WINDOW_MOUSE 0x27CCu
#define WINDOW_MOUSE_X 0xCu
#define WINDOW_MOUSE_Y 0x10u

/* Every menu window holds its focusable widgets as an inline array of object
 * pointers at window+0x3C, with the count at window+0xBC and the index of the
 * widget in focus at window+0xC0 (confirmed in IGI.exe: FUN_004186e0 sets focus
 * via *(window+0x3C+index*4), FUN_004187f0 clears the array and count on reset,
 * FUN_00418fe0 finds a widget's index to focus it when the cursor enters it).
 * Each widget keeps its screen rectangle at +0x20 x, +0x24 y, +0x28 w, +0x2C h
 * (the same fields the controls list uses) and a back-pointer to its window at
 * +0x44; the shared hit-test FUN_004248A0 flags it hovered (+0x4b)/focused
 * (+0x4d) when the window cursor is inside that rect. So moving the window
 * cursor onto a widget's centre focuses it and a click there presses it -- the
 * port drives D-pad menu navigation this way (shim/src/pad_input.c). */
#define WINDOW_WIDGETS 0x3Cu       /* inline array of widget object pointers */
#define WINDOW_WIDGET_COUNT 0xBCu  /* number of focusable widgets */
#define WINDOW_FOCUS_INDEX 0xC0u   /* index of the widget in focus */
#define WINDOW_FOCUSED_WIDGET 0x38u /* pointer to the widget in focus (0x4186E0) */
#define WIDGET_FOCUSED 0x4du       /* the widget's focused flag (0x4186E0) */
#define WIDGET_X 0x20u
#define WIDGET_Y 0x24u
#define WIDGET_W 0x28u
#define WIDGET_H 0x2Cu
#define WIDGET_PARENT 0x14u    /* the widget's container (row MenuFrame) */
#define WIDGET_MAX 64u             /* a sane cap on a window's widget array */
/* A row MenuFrame's size (the menu scripts build every label + value row as
 * one 454x25 frame; see igi_fixes.h). A widget whose parent frame is at
 * least this wide and at most one row tall is a value widget. */
#define ROW_FRAME_MIN_W 400
#define ROW_FRAME_MAX_H 30

static uint32_t cutscene_window;     /* window object seen in the cutscene state */
/* Post-mission cutscene classification (see igi_fixes.h). The state-16
 * window is used for both the briefing fly-over and the end-of-mission
 * scene, and no guest mission-complete/objectives flag is established
 * anywhere in this repo, so the discriminator is the state sequence
 * around entry, which the hooks below do prove: the briefing is
 * entered from the loading screen / menus before any gameplay in the
 * mission, the completion scene is entered from gameplay (state 9)
 * with no loading screen or standalone menu in between. Latching at
 * first cutscene render and aggregating the other states per
 * presented frame keeps a HUD/menu window rendering in the same frame
 * as the cutscene from flipping the classification. Failure modes,
 * named: a mid-mission state-16 cutscene entered from gameplay would
 * also classify as post-mission, and a completion scene preceded by
 * a loading screen would classify as ordinary. */
static int cutscene_active;          /* a state-16 window rendered this/last frame */
static int cutscene_post_mission;    /* latched classification for this cutscene */
static int gameplay_since_load;      /* state 9 seen since loading/standalone menu */
static int frame_cutscene_seen, frame_gameplay_seen, frame_menu_seen;
static uint32_t ui_window, ui_state = IGI_UI_NONE;   /* last UI window rendered and its state */
static uint32_t ui_frames;           /* frames presented since a UI window was last rendered */
static uint32_t flushing_state;      /* node state of the 2D queue entry being drawn */
#define COMPUTER_SEEN_FRAMES 5u
static uint32_t computer_frames = COMPUTER_SEEN_FRAMES + 1u; /* frames since map computer last updated */
static uint32_t comp_obj;            /* active map computer object (0x46AC30 arg0) */
static int comp_place_pending;
static int32_t comp_place_x, comp_place_y;
static uint32_t menu_mobj;           /* cursor object (0x424CE0 arg0 / menu_window+0x27C8) */
static int menu_place_pending;
static int32_t menu_place_x, menu_place_y;

uint32_t win32_tick_count(void);   /* shim/src/kernel32.c (also declared below, by save_config) */

/* ---- remembered menu window (pause-menu cursor fix) -----------------------
 * The probe below overwrites ui_window/ui_state on EVERY window render, so
 * while the pause menu is up over gameplay the gameplay HUD window (state 9)
 * can render after it and steal "last rendered" -- and after >2 presented
 * frames without any window render ui_state falls back to IGI_UI_NONE. Both
 * make igi_menu_cursor() fail intermittently, which flips the front touch
 * between menu and gameplay mode (each flip resets the touch layer and
 * releases the mouse button) and makes raw_menu_place fall back to the stale
 * g_mouse anchor -- the pause-menu cursor jitter. The main menu has no HUD
 * window rendering behind it, so it never sees this; the pause menu does.
 * (pad_input.c menu_seek already works around the same phenomenon for the
 * D-pad: "a dialog over gameplay whose gameplay window drew last".)
 *
 * So the menu window is remembered separately from the last-rendered window:
 * any render in a menu state (anything but gameplay 9 / cutscene 16)
 * refreshes it, and it stays live for MENU_GRACE_MS after that render. The
 * HUD rendering after the menu no longer erases it, and a few missed frames
 * no longer drop the cursor. A menu window renders at least once per game
 * tick (30 Hz in gameplay, 60 Hz in menus), so 300 ms is many ticks of slack
 * and still expires promptly once the menu is really gone (Resume/quit),
 * after which input is gameplay again. The cutscene window clears it
 * positively (a cutscene is never a menu). */
#define MENU_GRACE_MS 300u
#define WINDOW_STATE_MENU_ACTIVE 2u   /* a menu screen is active (see save_config) */
#define WINDOW_STATE_OFFSET 0x28u     /* the window's state field (probe below) */
static uint32_t menu_window;      /* last window rendered in a menu state */
static uint32_t menu_state;       /* its state */
static uint32_t menu_last_ms;     /* win32_tick_count() at that render */
static uint32_t gameplay_last_ms; /* win32_tick_count() at the last state-9 (gameplay HUD) render */
static uint32_t menu_frames_since = 999u;     /* presented frames since last menu render */
static uint32_t gameplay_frames_since = 999u; /* presented frames since last HUD render */

/* 1 while a menu screen is up. NOT purely render-recency: a static
 * pause menu does not necessarily re-render every frame (nothing on it
 * changed), so a 300 ms grace expires under a perfectly live menu --
 * menu_fit drops, the fitted rect flips to the full viewport, the
 * touch transform flips with it, and the next press (which dirties the
 * menu and re-renders it) flips both back. That flip-flop is the
 * pause-menu cursor stutter Ray reports on press and hold, and PR #5's
 * sticky over-gameplay latch could not fix it because the latch itself
 * cleared when this grace expired.
 *
 * So the menu is latched by its own state field: while the remembered
 * window still reads state 2 (screen active -- the state save_config
 * watches it leave), the menu is up however long since it last
 * rendered. The grace remains as the fallback for transition states
 * (closing/switching screens render in other states, then stop): once
 * the window leaves state 2 and stops rendering, the menu expires
 * MENU_GRACE_MS after its last render, as before. Gameplay (9) and
 * cutscene (16) are never menu-live. */
static int menu_live(void)
{
    if (!menu_window)
        return 0;
    uint32_t state = RD32(menu_window + WINDOW_STATE_OFFSET);
    if (state == WINDOW_STATE_GAMEPLAY || state == WINDOW_STATE_CUTSCENE)
        return 0;
    int live;
    if (state == WINDOW_STATE_MENU_ACTIVE) {
        /* Diagnostic, once per menu window: proof the latch is what
         * holds the menu (and its transform) steady past the grace. */
        static uint32_t latch_logged_window;
        if (win32_tick_count() - menu_last_ms > MENU_GRACE_MS &&
            latch_logged_window != menu_window) {
            latch_logged_window = menu_window;
            rt_log("menu: latch held window=%08X state=%u age_ms=%u",
                   menu_window, state, win32_tick_count() - menu_last_ms);
        }
        live = 1;
    } else {
        /* Transition states: expiry needs BOTH the wall-clock grace and
         * presented frames without the menu -- a paused/hitched loop
         * that presents slowly must not expire a menu no frame was
         * presented without. After a real close gameplay presents at
         * full rate, so exit latency grows by at most a few frames. */
        live = win32_tick_count() - menu_last_ms <= MENU_GRACE_MS ||
               menu_frames_since <= 3u;
    }
    static int was_live;
    if (was_live && !live)
        rt_log("menu: live->dead ms=%u frames_since=%u state=%u",
               win32_tick_count() - menu_last_ms, menu_frames_since, state);
    was_live = live;
    return live;
}

int igi_skip_cutscene_2d(void)
{
    if (!cutscene_window || !flushing_state)
        return 0;
    if (flushing_state != cutscene_window + WINDOW_NODE_OFFSET + NODE_STATE_OFFSET)
        return 0;
    return RD32(cutscene_window + 0x28u) == WINDOW_STATE_CUTSCENE;
}

int igi_cutscene_post_mission(void)
{
    return cutscene_active && cutscene_post_mission;
}

void igi_end_frame(void)
{
    flushing_state = 0;
    /* Aggregate this frame's window states (see classification note
     * above): gameplay only counts when no cutscene shared the frame,
     * and a menu-only frame (main menu, debrief, mission select --
     * not pause, which shares its frames with the HUD) resets the
     * sequence so the next briefing classifies as ordinary. */
    if (!frame_cutscene_seen) {
        cutscene_active = 0;
        cutscene_post_mission = 0;
        if (frame_gameplay_seen)
            gameplay_since_load = 1;
        else if (frame_menu_seen)
            gameplay_since_load = 0;
    }
    frame_cutscene_seen = frame_gameplay_seen = frame_menu_seen = 0;
    igi_controls_end_frame();
    if (++ui_frames > 2u)
        ui_state = IGI_UI_NONE;   /* no UI window drawn lately (videos, loading) */
    if (menu_frames_since < 999u)
        menu_frames_since++;
    if (gameplay_frames_since < 999u)
        gameplay_frames_since++;
    if (computer_frames <= COMPUTER_SEEN_FRAMES)
        computer_frames++;
    else {
        comp_place_pending = 0;
        comp_obj = 0;
    }
    if (!menu_live())
        menu_place_pending = 0;
}

uint32_t igi_ui_state(void)
{
    /* The effective UI state: a menu window rendered recently wins over
     * whatever rendered last (see the remembered-menu note above). So while
     * the pause menu is up, the state reads as the menu's even on frames
     * where the gameplay HUD window rendered after it -- pad_in_gameplay()
     * stays false, the front touch stays in menu mode, and the on-screen
     * buttons stay hidden. Once the menu is really gone the raw
     * last-rendered state shows through again. */
    if (menu_live())
        return menu_state;
    return ui_state;
}

/* 1 while a menu window is up OVER gameplay (the pause menu, its options and
 * its dialogs): a menu window rendered recently AND the gameplay HUD window
 * rendered recently too. The main menu has no HUD window rendering behind
 * it, so this is false there. The renderer uses it to draw menus that sit
 * over a 3D scene in the fitted (near-4:3) menu rect while the scene itself
 * still fills the screen.
 *
 * STICKY: once a menu has been seen over gameplay it stays over gameplay
 * until the menu closes. The HUD window does not render every frame while
 * the game is paused, so the raw "HUD rendered within 300 ms" test can
 * flicker off mid-pause; each flicker flips the fitted rect (and the
 * touch transform that reads it) between the fitted 1440x1080 rect and
 * the full 2400x1080 viewport, and the cursor jumps/dances between the
 * two scales. Latching it until menu_live() goes false keeps the rect
 * (and the cursor) on one scale for the whole pause. The main menu never
 * sets the latch (no HUD renders behind it), so it stays full-stretch. */
static int menu_over_gameplay_latched;
int igi_menu_over_gameplay(void)
{
    if (!menu_live()) {
        menu_over_gameplay_latched = 0;
        return 0;
    }
    if (win32_tick_count() - gameplay_last_ms <= MENU_GRACE_MS ||
        gameplay_frames_since <= 3u)
        menu_over_gameplay_latched = 1;
    return menu_over_gameplay_latched;
}

int igi_computer_active(void)
{
    return computer_frames <= COMPUTER_SEEN_FRAMES;
}

void igi_screen_size(int32_t *w, int32_t *h)
{
    int32_t sw = (int32_t)RD32(0x00C28B44u);
    int32_t sh = (int32_t)RD32(0x00C28B48u);
    if (sw <= 0 || sw > 8192) sw = 640;
    if (sh <= 0 || sh > 8192) sh = 480;
    if (w) *w = sw;
    if (h) *h = sh;
}

static void clamp_screen_xy(int32_t *x, int32_t *y)
{
    int32_t sw = 640, sh = 480;
    igi_screen_size(&sw, &sh);
    if (*x < 0) *x = 0;
    if (*x >= sw) *x = sw - 1;
    if (*y < 0) *y = 0;
    if (*y >= sh) *y = sh - 1;
}

/* Menu cursor object (task 0x57BC60 / menu_window+0x27C8): its +0x24/+0x28
 * hold the render-target cursor coords drawn by 0x424C40 and converted into
 * 640x480 WINDOW_MOUSE by 0x418419. (0x57BC6C is the cursor bitmap list.) */
static uint32_t current_menu_mobj(void)
{
    if (menu_mobj >= GUEST_IMAGE_BASE && menu_mobj + 0x40u <= g_guest_mem_size)
        return menu_mobj;
    if (menu_live()) {
        uint32_t m = RD32(menu_window + 0x27C8u);
        if (m >= GUEST_IMAGE_BASE && m + 0x40u <= g_guest_mem_size)
            return m;
    }
    return 0;
}

void igi_menu_place_cursor(int32_t x, int32_t y)
{
    int32_t sw = 640, sh = 480;
    igi_screen_size(&sw, &sh);
    clamp_screen_xy(&x, &y);
    menu_place_x = x;
    menu_place_y = y;
    menu_place_pending = 1;
    uint32_t mobj = current_menu_mobj();
    if (mobj) {
        WR32(mobj + 0x24u, (uint32_t)x);
        WR32(mobj + 0x28u, (uint32_t)y);
    }
    WR32(0x0057BC58u, (uint32_t)x);
    WR32(0x0057BC5Cu, (uint32_t)y);
    if (menu_live()) {
        WR32(menu_window + WINDOW_MOUSE + WINDOW_MOUSE_X, (uint32_t)(x + (320 - sw / 2)));
        WR32(menu_window + WINDOW_MOUSE + WINDOW_MOUSE_Y, (uint32_t)(y + (240 - sh / 2)));
    }
}

int igi_computer_cursor(int32_t *x, int32_t *y)
{
    if (!igi_computer_active() || comp_obj < GUEST_IMAGE_BASE ||
        comp_obj + 0x30u > g_guest_mem_size)
        return 0;
    double fx = RDF32(comp_obj + 0x24u);
    double fy = RDF32(comp_obj + 0x28u);
    if (x) *x = (int32_t)(fx >= 0.0 ? fx + 0.5 : fx - 0.5);
    if (y) *y = (int32_t)(fy >= 0.0 ? fy + 0.5 : fy - 0.5);
    return 1;
}

static void clamp_computer_xy(float *fx, float *fy)
{
    int32_t sw = 640, sh = 480;
    igi_screen_size(&sw, &sh);
    float min_x = (float)sw * 0.0484375f;
    float max_x = (float)sw * (1.0f - 0.0453125f);
    float min_y = (float)sh * 0.054166667f;
    float max_y = (float)sh * (1.0f - 0.09583333f);
    if (*fx < min_x) *fx = min_x;
    if (*fx > max_x) *fx = max_x;
    if (*fy < min_y) *fy = min_y;
    if (*fy > max_y) *fy = max_y;
}

void igi_computer_place_cursor(int32_t x, int32_t y)
{
    float fx = (float)x, fy = (float)y;
    clamp_computer_xy(&fx, &fy);
    comp_place_x = (int32_t)(fx + 0.5f);
    comp_place_y = (int32_t)(fy + 0.5f);
    comp_place_pending = 1;
    if (comp_obj >= GUEST_IMAGE_BASE && comp_obj + 0x30u <= g_guest_mem_size) {
        WRF32(comp_obj + 0x24u, (double)fx);
        WRF32(comp_obj + 0x28u, (double)fy);
    }
}

/* The current menu window's own mouse cursor (window+0x27CC+0xC/+0x10), in
 * game-screen coordinates, when a menu screen is up (a menu window rendered
 * recently -- the remembered menu window, not necessarily the one rendered
 * last: while the pause menu is up the gameplay HUD window may render after
 * it). 1 on success. Used by the front touch to move the cursor to the
 * touched point by a relative delta (shim/src/platform_vita.c), so a tap
 * lands exactly where the finger is with no drift, whatever the resolution
 * or aspect. */
int igi_menu_cursor(int32_t *x, int32_t *y)
{
    /* The cursor of the REMEMBERED menu window, not the last-rendered one:
     * while the pause menu is up the gameplay HUD window may render after
     * it, and the cursor still belongs to the menu window (it is the one
     * the game's hit-test uses, in centered 640x480 widget space). */
    if (!menu_live())
        return 0;
    *x = (int32_t)RD32(menu_window + WINDOW_MOUSE + WINDOW_MOUSE_X);
    *y = (int32_t)RD32(menu_window + WINDOW_MOUSE + WINDOW_MOUSE_Y);
    return 1;
}

int igi_menu_cursor_screen(int32_t *x, int32_t *y)
{
    if (!menu_live())
        return 0;
    uint32_t mobj = current_menu_mobj();
    if (mobj) {
        *x = (int32_t)RD32(mobj + 0x24u);
        *y = (int32_t)RD32(mobj + 0x28u);
        return 1;
    }
    int32_t sw = 640, sh = 480;
    igi_screen_size(&sw, &sh);
    *x = (int32_t)RD32(menu_window + WINDOW_MOUSE + WINDOW_MOUSE_X) - (320 - sw / 2);
    *y = (int32_t)RD32(menu_window + WINDOW_MOUSE + WINDOW_MOUSE_Y) - (240 - sh / 2);
    return 1;
}

/* Press a focusable widget the way the game's own keyboard focus does: a widget
 * fires when its command field (+0x50) is -7 on the next update (FUN_00421070
 * checks exactly that, and FUN_00418580 sets it when Enter/Space activates the
 * focused widget). The D-pad walks the window's widgets and presses the one it is
 * on this way (shim/src/pad_input.c), which is exact -- it needs no pixel-perfect
 * cursor on a small button and so cannot land on the wrong one. `widget` must be
 * one of the objects igi_menu_widgets returned for the live window; 0 is ignored. */
#define WIDGET_COMMAND 0x50u
#define WIDGET_CMD_ACTIVATE 0xFFFFFFF9u   /* -7: "activate this widget" */
void igi_menu_activate_widget(uint32_t widget)
{
    int32_t cx, cy;
    if (!widget || !igi_menu_cursor(&cx, &cy))
        return;
    /* Confirm the object is still a focusable widget of the live window. */
    uint32_t count = RD32(menu_window + WINDOW_WIDGET_COUNT);
    if (count > WIDGET_MAX)
        return;
    for (uint32_t i = 0; i < count; i++)
        if (RD32(menu_window + WINDOW_WIDGETS + i * 4u) == widget) {
            WR32(widget + WIDGET_COMMAND, WIDGET_CMD_ACTIVATE);
            return;
        }
}

/* Move the menu focus to the widget at `index` in the live window's array,
 * replicating the game's own set-focus (0x4186E0) exactly: clear the old
 * focused widget's +0x4d flag, write the index to window+0xC0, write the
 * widget pointer to window+0x38, set the new widget's +0x4d flag. The
 * game's arrow keys then apply to that widget. A touch tap on a value row
 * calls this before sending the arrow key, so the key changes THAT row
 * instead of the one the focus happened to sit on (the first option). */
void igi_menu_focus_widget(int index)
{
    /* The remembered menu window, not the last-rendered one (which may be
     * the gameplay HUD window while the pause menu is up). */
    if (!menu_live() || index < 0)
        return;
    uint32_t count = RD32(menu_window + WINDOW_WIDGET_COUNT);
    if (count == 0u || count > WIDGET_MAX || (uint32_t)index >= count)
        return;
    uint32_t old = RD32(menu_window + WINDOW_FOCUSED_WIDGET);
    if (old)
        WR8(old + WIDGET_FOCUSED, 0);
    uint32_t widget = RD32(menu_window + WINDOW_WIDGETS + (uint32_t)index * 4u);
    WR32(menu_window + WINDOW_FOCUS_INDEX, (uint32_t)index);
    WR32(menu_window + WINDOW_FOCUSED_WIDGET, widget);
    if (widget)
        WR8(widget + WIDGET_FOCUSED, 1);
}

/* The current menu window's focusable widgets and their screen rectangles, for
 * the pad's D-pad navigation (shim/src/pad_input.c). Fills up to `max` rects in
 * document order (the window's own order, top to bottom on every stock screen),
 * returns the number of widgets, and reports the window's current focus index.
 * 0 when no menu window is up. A widget with a zero or negative size is skipped
 * (a hidden or placeholder entry), so the pad only lands on real, clickable
 * items. */
int igi_menu_widgets(IgiMenuWidget *out, int max, int *focus)
{
    int32_t cx, cy;
    if (!igi_menu_cursor(&cx, &cy))
        return 0;
    uint32_t count = RD32(menu_window + WINDOW_WIDGET_COUNT);
    if (count == 0u || count > WIDGET_MAX)
        return 0;
    int focus_idx = (int)RD32(menu_window + WINDOW_FOCUS_INDEX);
    int n = 0;
    for (uint32_t i = 0; i < count && n < max; i++) {
        uint32_t w = RD32(menu_window + WINDOW_WIDGETS + i * 4u);
        if (!w)
            continue;
        int32_t ww = (int32_t)RD32(w + WIDGET_W), wh = (int32_t)RD32(w + WIDGET_H);
        if (ww <= 0 || wh <= 0)
            continue;   /* hidden / placeholder */
        out[n].widget = w;
        out[n].index = (int)i;
        out[n].x = (int32_t)RD32(w + WIDGET_X);
        out[n].y = (int32_t)RD32(w + WIDGET_Y);
        out[n].w = ww;
        out[n].h = wh;
        /* Value widget or plain button, by the widget's role (see
         * igi_fixes.h): a ListBox/ToggleBox sits in a wide one-row-high
         * row MenuFrame; a MenuText button's parent is the screen's tall
         * rows frame or a small dialog frame. The parent frame's rect
         * uses the same task layout as the widget's own (+0x20..+0x2C). */
        out[n].is_value = 0;
        out[n].is_dialog = 0;
        uint32_t parent = RD32(w + WIDGET_PARENT);
        if (parent) {
            int32_t pw = (int32_t)RD32(parent + WIDGET_W);
            int32_t ph = (int32_t)RD32(parent + WIDGET_H);
            out[n].is_value = (pw >= ROW_FRAME_MIN_W && ph <= ROW_FRAME_MAX_H);
            /* Dialog/OK button: a plain button (not a value widget) in a
             * small dialog frame (narrow parent). The OK frame is 80 px
             * wide and a Yes/No dialog is a small popup; the main/pause
             * menu buttons sit in the tall rows frame (440-455 px). */
            if (!out[n].is_value)
                out[n].is_dialog = (pw < ROW_FRAME_MIN_W);
        }
        n++;
    }
    if (focus)
        *focus = focus_idx;
    return n;
}

/* ---- saving the options ---------------------------------------------------
 * The game writes its settings (pc/config.qvm, via 0x405BD0 "LOCAL:config.qsc")
 * only at a normal exit; the options screens just change them in memory. On the
 * Vita the app is closed with the PS button, so settings were never kept. The
 * port also saves whenever a menu screen is left: the window leaves state 2
 * (screen active) for 6 (main menu screen closing) or 14 (in-game menu switching
 * screens). At most once every two seconds. */
#define WINDOW_STATE_ACTIVE 2u
uint32_t win32_tick_count(void);   /* shim/src/kernel32.c */

#define GAME_SAVE_CONFIG 0x00405BD0u
#define GAME_CONFIG_PATH 0x005362F4u   /* "LOCAL:config.qsc" */

static void save_config(Ctx *c)
{
    static uint32_t last_ms;
    uint32_t now = win32_tick_count();
    if (last_ms && now - last_ms < 2000u)
        return;
    last_ms = now;
    if (memcmp(g_mem + GAME_CONFIG_PATH, "LOCAL:config.qsc", 17) != 0)
        return;   /* not the expected executable */
    const uint32_t arg = GAME_CONFIG_PATH;
    guest_call(c, GAME_SAVE_CONFIG, 1, &arg);
}

/* ---- idle time ------------------------------------------------------------
 * The main loop calls the scheduler (0x402260) over and over; a loop pass in
 * which it neither advanced the step counter ([*0x567C8C]+0x34) nor presented a
 * frame was spent waiting for the next fixed step. Benchmarks and the overlay
 * report busy time as frame time minus this. */
extern uint64_t g_idle_us;        /* shim/src/kernel32.c */
extern uint32_t g_frame_serial;   /* shim/src/render_gl.c: presented frames */
uint64_t win32_perf_counter(void);

static void scheduler_idle(void)
{
    static uint64_t last_us;
    static uint32_t last_steps, last_renders, last_frame;
    uint64_t now = win32_perf_counter();
    uint32_t g = RD32(0x00567C8Cu);
    uint32_t steps = g ? RD32(g + 0x34u) : 0u;
    uint32_t renders = g ? RD32(g + 0x38u) : 0u;
    if (last_us && steps == last_steps && g_frame_serial == last_frame)
        g_idle_us += now - last_us;
    else if (last_us && bench_enabled())
        /* The previous pass ran an update ([+0x34]), a render ([+0x38]) or both. */
        bench_step((steps != last_steps ? BENCH_STEP_UPDATE : 0u) |
                   (renders != last_renders ? BENCH_STEP_RENDER : 0u), now - last_us);
    last_us = now;
    last_steps = steps;
    last_renders = renders;
    last_frame = g_frame_serial;
}

/* ---- loading screen -------------------------------------------------------
 * 0x48A440(steps) puts the loading screen up, 0x48A620(screen, n) advances its
 * progress bar by n steps and 0x48A5D0(screen) takes it down. Only logged here
 * (load times); the pictures reach the screen through the front buffer Blts
 * (shim/src/ddraw.c). */
static void loading_screen(uint32_t func, uint32_t sp)
{
    static uint64_t start_us, last_us;
    static uint32_t done;
    uint64_t now = win32_perf_counter();
    if (func == 0x0048A440u) {
        /* A loading screen starts a new mission sequence: the cutscene
         * after it is the briefing, never the completion scene. */
        gameplay_since_load = 0;
        cutscene_active = 0;
        cutscene_post_mission = 0;
        start_us = last_us = now;
        done = 0;
        rt_log("loading screen: up, %u steps", RD32(sp + 4u));
    } else if (func == 0x0048A620u) {
        done += RD32(sp + 8u);
        if (done > 0u)
            rt_log("loading screen: step %u after %.2f s (+%.2f s)", done, (double)(now - start_us) / 1e6,
                   (double)(now - last_us) / 1e6);
        last_us = now;
    } else if (start_us) {
        rt_log("loading screen: down after %.2f s", (double)(now - start_us) / 1e6);
        start_us = 0;
    }
}

/* TEMP DIAGNOSTIC: dump the mission-select window so the ScrollListBox object,
 * its rect and its selected-index field can be found empirically. Enabled by
 * IGI_MISSION_DUMP=1. Removed before the final change. */
static void mission_dump(uint32_t window)
{
    static int on = -1;
    if (on < 0)
        on = getenv("IGI_MISSION_DUMP") != NULL;
    if (!on)
        return;
    static uint32_t last;
    static int frames;
    if (window != last) {
        last = window;
        frames = 0;
    }
    if (frames++ % 60u != 0u)
        return;
    uint32_t count = RD32(window + WINDOW_WIDGET_COUNT);
    rt_log("[mdump] window %08X state %u widgetcount %u focus %u cursor %d,%d | g539560=%d g539564=%d",
           window, RD32(window + 0x28u), count, RD32(window + WINDOW_FOCUS_INDEX),
           (int32_t)RD32(window + 0x27CCu + 0xCu), (int32_t)RD32(window + 0x27CCu + 0x10u),
           (int32_t)RD32(0x00539560u), (int32_t)RD32(0x00539564u));
    for (uint32_t i = 0; i < count && i < WIDGET_MAX; i++) {
        uint32_t w = RD32(window + WINDOW_WIDGETS + i * 4u);
        if (w)
            rt_log("[mdump]  widget[%u] %08X rect %d,%d %dx%d cmd %08X", i, w, (int32_t)RD32(w + WIDGET_X),
                   (int32_t)RD32(w + WIDGET_Y), (int32_t)RD32(w + WIDGET_W), (int32_t)RD32(w + WIDGET_H),
                   RD32(w + 0x50u));
    }
    /* window+0x30 is the screen's root container task (rect 0,0 640x480). Dump its
     * first 0x120 bytes as dwords so its child pointers (one being the
     * ScrollListBox) can be read; then follow each pointer-looking field one level
     * and print its rect, so the list-sized rect (x~140..315, y~210) stands out. */
    /* Every widget/task of this window keeps a back-pointer to the window at +0x44
     * (prior RE). Scan the heap around the window's own address for every object
     * whose +0x44 == window and print its rect plus candidate index fields, so the
     * ScrollListBox (a tall list-sized rect, x~140..315) and its selected-index
     * field are revealed. */
    uint32_t lo = window > 0x20000u ? window - 0x20000u : 0x02000000u;
    uint32_t hi = window + 0x20000u;
    if (hi > 0x03000000u)
        hi = 0x03000000u;
    for (uint32_t a = lo & ~3u; a < hi; a += 4u) {
        if (RD32(a + 0x44u) != window)
            continue;
        int32_t x = (int32_t)RD32(a + 0x20u), y = (int32_t)RD32(a + 0x24u);
        int32_t w = (int32_t)RD32(a + 0x28u), h = (int32_t)RD32(a + 0x2Cu);
        if (w <= 0 || w >= 640 || h <= 0 || h >= 480)
            continue;
        /* The mission ScrollListBox: a tall list at x~140, h~230 with the vtable's
         * item array at +0x180 ({index,nameptr} entries). Narrow to it. */
        if (x >= 130 && x <= 150 && w >= 150 && w <= 200 && h >= 200) {
            rt_log("[mdump]  SCROLLBOX %08X rect %d,%d %dx%d full dump:", a, x, y, w, h);
            for (uint32_t off = 0u; off < 0x200u; off += 0x10u)
                rt_log("[mdump]   +%03X: %08X %08X %08X %08X", off, RD32(a + off), RD32(a + off + 4u),
                       RD32(a + off + 8u), RD32(a + off + 0xCu));
            uint32_t vt = RD32(a);
            for (uint32_t s = 0u; s < 0x40u; s += 4u)
                rt_log("[mdump]   vt+%02X: %08X", s, RD32(vt + s));
            /* IGI_SB_SET=OFF:VAL writes VAL (decimal) to this object+OFF (hex) every
             * dumped frame, to find which field is nActiveID (the preview changes). */
            static int parsed;
            static uint32_t set_off;
            static int32_t set_val;
            static int set_on;
            if (!parsed) {
                parsed = 1;
                const char *e = getenv("IGI_SB_SET");
                if (e) {
                    set_off = (uint32_t)strtoul(e, NULL, 16);
                    const char *c2 = strchr(e, ':');
                    if (c2) {
                        set_val = atoi(c2 + 1);
                        set_on = 1;
                    }
                }
            }
            if (set_on) {
                WR32(a + set_off, (uint32_t)set_val);
                rt_log("[mdump]  SET +%03X = %d", set_off, set_val);
            }
        }
    }
}

void rt_probe(Ctx *c, uint32_t func)
{
    uint32_t sp = c->r[4];
    switch (func) {
    case 0x00418970u: {
        uint32_t obj = RD32(sp + 4u);
        uint32_t state = RD32(obj + 0x28u);
        if (state == WINDOW_STATE_CUTSCENE) {
            frame_cutscene_seen = 1;
            if (!cutscene_active) {
                cutscene_active = 1;
                cutscene_post_mission = gameplay_since_load;
                rt_log("cutscene: entered classification=%s (gameplay_since_load=%d)",
                       cutscene_post_mission ? "post-mission" : "ordinary",
                       gameplay_since_load);
            }
            cutscene_window = obj;
        } else if (state == WINDOW_STATE_GAMEPLAY) {
            frame_gameplay_seen = 1;
        } else {
            frame_menu_seen = 1;
        }
        if (state == WINDOW_STATE_ACTIVE)
            mission_dump(obj);
        static int log_states = -1;
        if (log_states < 0)
            log_states = getenv("IGI_STATE_LOG") != NULL;
        if (log_states && (obj != ui_window || state != ui_state))
            rt_log("ui window %08X state %u", obj, state);
        if (obj == ui_window && ui_state == WINDOW_STATE_ACTIVE && state != WINDOW_STATE_ACTIVE)
            save_config(c);   /* a menu screen is being left (OK/back on the options, main or in-game menu) */
        ui_window = obj;
        ui_state = state;
        ui_frames = 0;
        if (state == WINDOW_STATE_CUTSCENE) {
            /* A cutscene is never a menu: drop the remembered menu window
             * positively (its first render), so the cutscene is never
             * mistaken for a menu even within the grace period. */
            menu_window = 0;
            menu_frames_since = 999u;
        } else if (state == WINDOW_STATE_GAMEPLAY) {
            gameplay_last_ms = win32_tick_count();
            gameplay_frames_since = 0;
        } else {
            /* A menu-state render refreshes the remembered menu window (see
             * the note by menu_window): the HUD window rendering after it
             * must not erase it. Transitions are logged (capped) so a
             * logcat shows whether the remembered window/state flips
             * under a static pause menu. */
            if (obj != menu_window || state != menu_state) {
                static uint32_t menu_transitions;
                if (menu_transitions < 40u || (menu_transitions % 60u) == 0u)
                    rt_log("menu: window %08X state %u", obj, state);
                menu_transitions++;
            }
            menu_window = obj;
            menu_state = state;
            menu_last_ms = win32_tick_count();
            menu_frames_since = 0;
        }
        break;
    }
    case 0x00402820u: {
        /* SetRate(hz): gameplay runs the game's update and render at 30 Hz (menus
         * at 60). igi.cfg game_hz=N / IGI_GAME_HZ=N replaces the 30 (see
         * runtime/src/tick_rate.c). Updates stay fixed-step, so a rate the CPU
         * can't sustain renders less often. */
        WR32(sp + 4u, tick_set_rate(RD32(sp), RD32(sp + 4u)));
        tick_test_set_rate(RD32(sp), RD32(sp + 4u));
        break;
    }
    case 0x00402260u:
        tick_test_scheduler();
        scheduler_idle();
        break;
    case 0x00497700u:
        flushing_state = 0;
        break;
    case 0x00497860u:
        /* Called from the queue flush (0x49773D) with the node state of each entry. */
        flushing_state = RD32(sp) == 0x0049773Du ? RD32(sp + 4u) : flushing_state;
        break;
    case 0x0048A440u:
    case 0x0048A620u:
    case 0x0048A5D0u:
        loading_screen(func, sp);
        break;
    case 0x00424CE0u: {
        uint32_t mobj = RD32(sp + 4u);
        if (mobj >= GUEST_IMAGE_BASE && mobj + 0x40u <= g_guest_mem_size)
            menu_mobj = mobj;
        if (menu_place_pending) {
            int32_t x = menu_place_x, y = menu_place_y;
            clamp_screen_xy(&x, &y);
            uint32_t target = current_menu_mobj();
            if (target) {
                WR32(target + 0x24u, (uint32_t)x);
                WR32(target + 0x28u, (uint32_t)y);
            }
            WR32(0x0057BC58u, (uint32_t)x);
            WR32(0x0057BC5Cu, (uint32_t)y);
            WR32(0x00BC20F4u, 0u);
            WR32(0x00BC20F8u, 0u);
            WR32(0x00C28F84u, 0u);
            WR32(0x00C28F88u, 0u);
            menu_place_pending = 0;
        }
        break;
    }
    case 0x0046AC30u: {
        /* 0x46AC30 arg0 ([sp+4]) is the map computer object whose +0x24/+0x28
         * floats hold the crosshair screen coordinates. */
        comp_obj = RD32(sp + 4u);
        computer_frames = 0;
        if (comp_place_pending && comp_obj >= GUEST_IMAGE_BASE &&
            comp_obj + 0x30u <= g_guest_mem_size) {
            float fx = (float)comp_place_x, fy = (float)comp_place_y;
            clamp_computer_xy(&fx, &fy);
            WRF32(comp_obj + 0x24u, (double)fx);
            WRF32(comp_obj + 0x28u, (double)fy);
            /* Zero the normalized mouse deltas in player input ([[0x5BE2CC]+0x14]+0x1B0/0x1B4)
             * so 0x46AC30 does not add residual deltas on top of the placed crosshair. */
            uint32_t p_in = RD32(0x005BE2CCu);
            if (p_in >= GUEST_IMAGE_BASE && p_in + 0x18u <= g_guest_mem_size) {
                uint32_t ebp = RD32(p_in + 0x14u);
                if (ebp >= GUEST_IMAGE_BASE && ebp + 0x1B8u <= g_guest_mem_size) {
                    WR32(ebp + 0x1B0u, 0u);
                    WR32(ebp + 0x1B4u, 0u);
                }
            }
            comp_place_pending = 0;
        }
        break;
    }
    case 0x004234E0u:
        igi_controls_probe(c, func, sp);
        return;   /* every frame of the controls screen */
    case 0x00423DB0u:
    case 0x00423EB0u:
    case 0x004ED5E0u:
        igi_controls_probe(c, func, sp);
        break;
    case 0x004A53B3u:
    case 0x004B8810u:
        igi_language_probe(c, func, sp);
        return;   /* frequent: kept out of the probe log */
    case 0x00402FF0u:
        vita_menu_probe(c, func, sp);
        break;   /* once at start-up: register the Vita options script functions
                  * (the Cheat_* functions register in the same call, from the
                  * same rows table in runtime/src/vita_menu.c) */
    case 0x00454EE0u:
        /* HumanPlayer update: the cheats applier
         * (runtime/src/igi_cheats.c) + cigarette scheduler player seam
         * (runtime/src/igi_cigarette.c). Fires every step. */
        igi_cheats_probe(c, func, sp);
        igi_cigarette_probe(c, func, sp);
        igi_ragdoll_probe(c, func, sp);   /* death poll + sim (ragdoll= cfg) */
        break;
    case 0x0045CF90u:   /* HumanSoldier update */
    case 0x0044F410u:   /* HumanAI update */
    case 0x0045D080u:   /* Human body update (cigarette force seam) */
    case 0x0045CCF0u:   /* HumanSoldier signal handler (frame packer) */
        /* Cigarette scheduler soldier/AI seams. New GAME_HOOKS entries:
         * gen.py re-runs at CMake configure, full rebuild required. */
        igi_cigarette_probe(c, func, sp);
        igi_ragdoll_probe(c, func, sp);   /* soldier registry; other funcs no-op */
        return;   /* per soldier per step: kept out of the probe log */
    default:
        break;
    }
    static int log_probes = -1;
    if (log_probes < 0)
        log_probes = getenv("IGI_PROBE_LOG") != NULL;
    if (log_probes)
        rt_log("probe %08X from %08X args %08X %08X %08X %08X", func, RD32(sp), RD32(sp + 4u), RD32(sp + 8u),
               RD32(sp + 12u), RD32(sp + 16u));
}
