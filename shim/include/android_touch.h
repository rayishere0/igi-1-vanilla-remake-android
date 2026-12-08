/* Android-native touch layer (shim/src/android_touch.c).
 *
 * REPLACES the Vita-derived front-touch path that used to live in
 * shim/src/platform_android.c (modelled on shim/src/platform_vita.c's
 * front_touch). That path is deleted; this module is the only touch
 * gesture/mapping code. platform_android.c is now a thin adapter: it feeds
 * SDL finger events in, builds one AtFrame per pump, and applies the
 * AtOut events through the game's own sinks (igi_button_action /
 * pad_key / mouse_motion / pad_mouse_button / igi_menu_focus_widget /
 * igi_menu_activate_widget). Nothing here knows about SDL, the Vita, the
 * guest's memory, or the renderer.
 *
 * Three separated concerns:
 *   (a) ingestion: at_finger_down/move/up -- SDL normalised coords ->
 *       drawable pixels, one stable record per finger id, kept for one
 *       extra poll after release so a tap delivered between two pumps is
 *       not lost.
 *   (b) gesture recognition: at_poll -- role assignment (a finger's role
 *       is decided once, at finger-down, by where it lands, and never
 *       changes while it is down), tap vs drag, 2-frame look smoothing,
 *       virtual-stick hysteresis, menu tap activation.
 *   (c) mapping: the AtOut event list -- button down/up, key down/up,
 *       relative mouse motion (counts), mouse-button clicks, menu
 *       focus/activate. The game actions themselves are resolved by the
 *       adapter (igi_button_action by OpenIGI name, with the Fire/Aim
 *       mouse fallback); this module only says WHICH button/key moved.
 *
 * What the game consumes (the contract this module targets):
 *   - Look: relative mouse counts (g_mouse.dx/dy, read by DirectInput).
 *     The game's own Mouse Sensitivity then turns counts into angle.
 *     bench.c TURN_UNITS: 2400 counts per full turn at the default
 *     sensitivity 0.4, i.e. 0.002618 rad/count in THIS tree.
 *   - Move: four direction wants (up/down/left/right), merged with the
 *     physical pad's left stick in platform_pump and driven through
 *     pad_control (IGI_VK_LSTICK_*). The game has no analogue stick: a
 *     direction is either on or off.
 *   - Buttons: igi_button_action() by OpenIGI action name (Fire,
 *     AlternateFire, Reload, Jump, Crouch, Activate, NextWeapon,
 *     MapComputer, ToggleWalkRun); Menu is plain DIK_ESCAPE. Cutscene
 * hold-to-skip is platform state (any finger down), not a button.
 *   - Menus: igi_menu_widgets() rects; a tap focuses then activates the
 *     widget under it (value rows take DIK_LEFT/RIGHT by tap third);
 *     dialog buttons ignore the -7 activate and need a real mouse click,
 *     so they get a steered click instead. The map computer is a
 *     relative trackpad: drags move its pointer by counts, taps seek
 *     then click on arrival.
 */
#ifndef ANDROID_TOUCH_H
#define ANDROID_TOUCH_H

#include <stdint.h>

#define AT_MAX_FINGERS 8
#define AT_MAX_BUTTONS 24
#define AT_MAX_WIDGETS 64
#define AT_MAX_EVENTS 48

/* One finger, as the legacy customise/skip code in platform_android.c
 * still reads it (TouchReport). id is the SDL finger id (int64). */
typedef struct {
    int64_t id;
    int x, y;       /* drawable pixels */
    int released;   /* lifted since the last poll; kept one extra poll */
} AtFingerRec;

typedef struct {
    int n;
    AtFingerRec r[AT_MAX_FINGERS];
} TouchReport;

/* One on-screen button, as laid out by the adapter (fractions already
 * resolved to drawable pixels). id is echoed back in BUTTON events; the
 * adapter maps it to its button table. is_stick / is_fire give the two
 * buttons with special gesture roles. */
typedef struct {
    int id;
    float x, y, w, h;   /* hit rect, drawable pixels */
    float cx, cy;       /* centre, drawable pixels (joystick anchor) */
    int visible;
    int is_stick;
    int is_fire;        /* a Fire button (either hand) */
    int fire_aims;      /* right Fire only: dragging it also aims.
                           Left Fire is fire-only (old-port design). */
} AtButton;

/* One live menu widget, as igi_menu_widgets() reports it (game coords). */
typedef struct {
    int32_t x, y, w, h;
    int index;          /* index in the live window's widget array */
    uint32_t widget;    /* guest address, for igi_menu_activate_widget */
    int is_value;       /* ListBox/ToggleBox: takes arrow keys, not -7 */
    int is_dialog;      /* dialog button: ignores -7, needs a real click */
} AtWidget;

typedef enum { AT_MODE_MENU, AT_MODE_COMPUTER, AT_MODE_GAMEPLAY } AtMode;

/* Everything at_poll needs for one pump. */
typedef struct {
    int dw, dh;             /* drawable size, pixels */
    AtMode mode;
    int buttons_on;         /* on-screen buttons visible */
    int split_mode;         /* left half = anchored stick (buttons off) */
    int stick_floating;     /* floating stick (buttons on, the old-port
                               default): a touch near the stick's rest spot,
                               or in the left 42% below 30% height, anchors
                               the stick where it lands */
    float touch_sensitivity; /* old-port touch sensitivity 0.2..3.0 (0 = 1.0):
                               scales look counts; stick reach divides by
                               it clamped to 0.5..2.0 */
    int n_buttons;
    AtButton buttons[AT_MAX_BUTTONS];
    int n_widgets;
    AtWidget widgets[AT_MAX_WIDGETS];
    int32_t cursor_x, cursor_y; /* game's menu cursor, game coords */
    int capturing_key;      /* controls screen waiting for a key: no clicks */
    float menu_scale;       /* menu transform scale X (screen = game*scale+off) */
    float menu_scale_y;     /* menu transform scale Y (may differ: stretched fill) */
    float menu_ox, menu_oy; /* menu transform offsets, drawable pixels */
} AtFrame;

typedef enum {
    AT_EV_BUTTON,       /* a=id (button), b=down */
    AT_EV_KEY,          /* a=DIK code, b=down */
    AT_EV_MOUSE_MOVE,   /* a=dx, b=dy, mouse counts */
    AT_EV_MOUSE_BUTTON, /* a=button (0 left), b=down */
    AT_EV_MENU_FOCUS,   /* a=widget index */
    AT_EV_MENU_ACTIVATE /* w=widget guest address */
} AtEventKind;

typedef struct {
    AtEventKind kind;
    int a, b;
    uint32_t w;
} AtEvent;

typedef struct {
    int n_events;
    AtEvent ev[AT_MAX_EVENTS];
    uint8_t stick_want[4];  /* up/down/left/right movement wants */
    float stick_kx, stick_ky; /* joystick knob offset, px (drawing) */
    float stick_fx, stick_fy; /* anchored stick origin, drawable px (drawing):
                               * the floating stick's landing point, or the
                               * SPLIT left-half stick's; valid while stick_active */
    int stick_active;
} AtOut;

/* (a) ingestion: normalised SDL coords (0..1) + drawable size. */
void at_finger_down(int64_t id, float nx, float ny, int dw, int dh);
void at_finger_move(int64_t id, float nx, float ny, int dw, int dh);
void at_finger_up(int64_t id);
/* Current finger table, for the legacy customise/skip readers. */
void at_touch_report(TouchReport *t);
/* Forget all touch state (mode change): releases are emitted by the
 * adapter (android_buttons_release_all), this only clears gestures. */
void at_reset(void);
/* What at_reset would leave held: the adapter releases these on a mode
 * change before calling at_reset (a held click / arrow key must never
 * survive into the new mode). */
int at_mouse_button_held(void); /* 1 while a tap click is held down */
int at_arrow_key_held(void);    /* DIK code of a held arrow key, else 0 */
/* (b)+(c) one pump: recognise gestures, emit the mapping events. */
void at_poll(const AtFrame *in, AtOut *out);
/* Retire fingers lifted before this poll (call after at_poll). */
void at_poll_end(void);

/* Per-direction stick hysteresis: a direction engages past 0.35 of the radius
 * (floored at engage_floor) and releases only under 0.22 of radius, so
 * movement does not cut out while the thumb is still visibly deflected
 * on the way back. `held` is the direction's latched state. */
int at_stick_dir_hold(uint8_t *held, float along, float radius, float engage_floor);

/* Debug exports for platform_android.c diagnostic logging. */
extern int at_dbg_tap_seen;
extern int32_t at_dbg_tap_gx, at_dbg_tap_gy;
extern int at_dbg_tap_hit;
void at_dbg_finger_state(int *active_down, int *active_released);

/* Counts per game pixel for the map computer's pointer (the raw bridge
 * scales the computer's delta by this; the menu cursor is 1:1). */
float at_computer_counts_per_pixel(void);

#endif /* ANDROID_TOUCH_H */
