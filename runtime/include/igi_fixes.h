/* Game-specific fixes driven by recompiler entry hooks. */
#ifndef IGI_FIXES_H
#define IGI_FIXES_H

#include <stdint.h>

/* True while the 2D queue of the in-engine cutscene window (state 16) is being
 * drawn: its whole queue holds the stray in-game "Game Paused" menu overlay and
 * must stay hidden (the scene, letterbox and subtitles come through other paths). */
int igi_skip_cutscene_2d(void);
/* Called once per presented frame. */
void igi_end_frame(void);

/* State field of the UI window rendered last (5/2/6/0 menus, 16 in-engine
 * cutscene, 9 gameplay), or IGI_UI_NONE when none was drawn in the last frames.
 * A menu window rendered recently wins: while the pause menu is up, the state
 * reads as the menu's even on frames where the gameplay HUD window rendered
 * after it (the remembered menu window -- see igi_fixes.c), so the pause menu
 * is never mistaken for gameplay. */
#define IGI_UI_NONE 0xFFFFFFFFu
/* In-engine cutscene window state (16). The define used to live only in
 * runtime/src/igi_fixes.c; it is exposed here so the platform layer can run
 * hold-anywhere cutscene skip only while a cutscene is playing. */
#define WINDOW_STATE_CUTSCENE 16u
uint32_t igi_ui_state(void);

/* 1 while the current in-engine cutscene is classified as the
 * post-mission-completion scene. No guest mission-complete flag is
 * established in this repo, so classification is by proven state
 * sequence: a cutscene entered after gameplay since the last loading
 * screen / standalone menu is the end-of-mission scene; a cutscene
 * entered straight from loading/menu (the briefing) is ordinary.
 * A hypothetical mid-mission state-16 cutscene would therefore also
 * classify as post-mission -- see igi_fixes.c. */
int igi_cutscene_post_mission(void);

/* 1 while a menu window is up over gameplay (the pause menu, its options and
 * its dialogs): a menu window rendered recently and the gameplay HUD window
 * rendered recently too. False on the main menu, where no HUD window renders.
 * The renderer draws such menus in the fitted (near-4:3) menu rect while the
 * 3D scene behind them still fills the screen. */
int igi_menu_over_gameplay(void);

/* 1 while the map computer screen is up. That screen keeps its own mouse cursor,
 * which it moves only by the relative mouse motion from DirectInput (it ignores
 * the absolute position and WM_MOUSEMOVE); its tabs are clicked with that cursor.
 * The front touch panel must therefore drive it by relative motion, not by
 * jumping the cursor to the finger (shim/src/platform_vita.c). */
int igi_computer_active(void);

/* The current menu screen's own mouse cursor (game-screen coordinates), when a
 * menu window is up: 1 with the position stored, else 0. The menus (main menu,
 * options, mission select, the controls screen) keep this cursor and move it
 * only by the relative DirectInput mouse motion, hit-testing every widget
 * against it. The front touch reads it and posts a relative delta to place it
 * exactly on the touched point, with no accumulated drift (platform_vita.c). */
int igi_menu_cursor(int32_t *x, int32_t *y);
/* Same cursor in render-target screen coords (0..screen_w-1, 0..screen_h-1),
 * matching the coordinate space passed to igi_menu_place_cursor(). */
int igi_menu_cursor_screen(int32_t *x, int32_t *y);

/* One focusable widget of the current menu window, with its screen rectangle
 * (game-screen coordinates, the space of the menu cursor). */
typedef struct IgiMenuWidget {
    uint32_t widget;      /* the widget object */
    int index;            /* its index in the window's widget array */
    int32_t x, y, w, h;   /* its screen rectangle */
    /* 1 for a value widget (a ListBox or a ToggleBox: a row that holds a
     * setting and changes it on LEFT/RIGHT arrow keys), 0 for a plain button
     * (a MenuText, fired by the -7 command). Classification is by the
     * widget's ROLE, from the menu scripts that built it -- never by the
     * widget's own width (an earlier width test read the row MenuFrame's
     * 454 px against the ListBox's 150 px width argument and could never
     * be true). Every value row the scripts build is a label + widget in
     * one row MenuFrame, 454x25 (tools/vita_menu/build_menu.py row(),
     * runtime/src/igi_menu_patch.c row(), and the stock Configurations
     * rows they mirror); a plain button's parent is the screen's rows
     * frame (tall, spanning all its rows) or a small dialog/OK frame.
     * So a widget is a value widget when its PARENT frame (word 5,
     * +0x14 -- the container pointer) is a row frame: wide (>= 400 px)
     * and one row tall (<= 30 px). The band is deliberately around the
     * script fact (454x25), not an exact match: the stock rows mirror
     * the port's but their exact frame arguments are not in this repo.
     * A widget with no parent pointer (0) is a button (safe default).
     * Benign near-miss: the screen title's frame (455x26) also passes,
     * but the title has no value to change, so arrows on it do nothing.
     * The D-pad path already relies on the same role fact the other way
     * round: left/right fall through as arrow keys on a lone value
     * widget (shim/src/pad_input.c menu_side_widget), because the game
     * itself cycles a focused value widget on those keys. */
    int is_value;
    /* 1 for a dialog/OK button (Sim/Nao, OK/Cancelar): a plain button
     * (not a value widget) whose parent frame is a small dialog frame,
     * not the screen's tall rows frame. Such a button ignores the -7
     * command and only answers a real mouse click, so the touch path
     * presses it with a steered real click (platform_android.c) instead
     * of -7. A button is a dialog button when its parent is narrow
     * (< 400 px): the OK frame is 80 px wide and a Yes/No dialog frame
     * is a small popup, while the main/pause menu buttons sit in the
     * tall rows frame (440-455 px wide). A widget with no parent (0) is
     * not a dialog button (safe default: -7). */
    int is_dialog;
} IgiMenuWidget;

/* The current menu window's focusable widgets, in the window's own order (top to
 * bottom on the stock screens), with their screen rectangles. Fills up to `max`
 * entries, returns the count and stores the window's current focus index in
 * *focus (may be NULL). 0 when no live menu window is up. The pad's D-pad walks
 * these to move the game's own menu cursor between items, exactly as the
 * controls screen walks its binding rows (shim/src/pad_input.c). */
int igi_menu_widgets(IgiMenuWidget *out, int max, int *focus);

/* Press a focusable widget (one of the objects igi_menu_widgets returned) the way
 * the game's keyboard focus does, by setting its command field so it fires on the
 * next update. The D-pad presses the widget it navigated to this way, which needs
 * no pixel-perfect cursor and always hits the intended widget. 0 is ignored. */
void igi_menu_activate_widget(uint32_t widget);

/* Move the menu focus to the widget at `index` in the live window's array,
 * the way the game does when the cursor enters a widget (0x4186E0): clear
 * the old focused widget's flag, write the index and the widget pointer,
 * set the new widget's flag. The game's arrow keys then apply to that
 * widget, so a tap on a value row changes THAT row instead of the one in
 * focus. Out-of-range index or no live menu window: no-op. */
void igi_menu_focus_widget(int index);

/* Place the guest's menu mouse cursor directly at (x, y) in game screen
 * coords (0..screen_w-1, 0..screen_h-1), bypassing DirectInput relative delta
 * scaling (320/255) and per-tick clamp (+-255). */
void igi_menu_place_cursor(int32_t x, int32_t y);

/* Current map computer crosshair position ([comp+0x24], [comp+0x28]), or 0
 * when the map computer is not active. */
int igi_computer_cursor(int32_t *x, int32_t *y);

/* Place the map computer crosshair directly at (x, y) in game screen coords
 * (clamped to 0x46AC30 bounds and overriding relative mouse deltas). */
void igi_computer_place_cursor(int32_t x, int32_t y);

/* Game back-buffer size ([0xC28B44], [0xC28B48]), falling back to 640x480. */
void igi_screen_size(int32_t *w, int32_t *h);

#endif
