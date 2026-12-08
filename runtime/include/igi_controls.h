/* Pad controls as keys of their own in IGI's key bindings (runtime/src/igi_controls.c).
 *
 * Every control of the pad is sent to the game as a key code no keyboard
 * produces (IGI_VK_*). The game's controls screen offers them like any other
 * key, shows them by the pad's names and saves them in pc/config.qvm, so the
 * player binds the pad's controls to IGI's actions in Options -> Controls. */
#ifndef IGI_CONTROLS_H
#define IGI_CONTROLS_H

#include <stdint.h>

/* DirectInput scan codes that no keyboard sends and that the game has no name
 * for (DIK_F12 0x58 and DIK_F13 0x64 surround the first range). */
#define IGI_VK_CROSS 0x59u
#define IGI_VK_CIRCLE 0x5Au
#define IGI_VK_SQUARE 0x5Bu
#define IGI_VK_TRIANGLE 0x5Cu
#define IGI_VK_L 0x5Du
#define IGI_VK_R 0x5Eu
#define IGI_VK_SELECT 0x5Fu
#define IGI_VK_DPAD_UP 0x61u
#define IGI_VK_DPAD_DOWN 0x62u
#define IGI_VK_DPAD_LEFT 0x63u
#define IGI_VK_DPAD_RIGHT 0x67u
#define IGI_VK_LSTICK_UP 0x68u
#define IGI_VK_LSTICK_DOWN 0x69u
#define IGI_VK_LSTICK_LEFT 0x6Au
#define IGI_VK_LSTICK_RIGHT 0x6Bu
#define IGI_VK_REAR_UP 0x6Cu
#define IGI_VK_REAR_DOWN 0x6Du
#define IGI_VK_NONE 0x6Eu   /* "Not set": what actions without a pad control are bound to */
/* Spare inputs, UNBOUND by default: a player gives an action a second control
 * with one of these without stealing a control from another action (every
 * default control is used once, so any other control would be moved). External
 * pad buttons read with sceCtrlPeekBufferPositiveExt2 (L2/R2/L3/R3 never fire on
 * a handheld, only on a PS TV / DualShock) and the extra rear-touch zones of the
 * four-zone mode (rear_zones=4 in igi.cfg; see shim/src/platform_vita.c). */
#define IGI_VK_L2 0x6Fu
#define IGI_VK_R2 0x70u
#define IGI_VK_L3 0x71u
#define IGI_VK_R3 0x72u
#define IGI_VK_REAR_UL 0x73u
#define IGI_VK_REAR_UR 0x74u
#define IGI_VK_REAR_DL 0x75u
#define IGI_VK_REAR_DR 0x76u

/* 1 when the pad's virtual keys are the default bindings and keyboard bindings
 * get replaced (the Vita; IGI_PAD_CONTROLS=1 elsewhere, for testing). */
int igi_controls_pad_scheme(void);

/* The keyboard key (DIK code; pad keys included) the active player has bound to
 * an action (bit of the game's action table: 4 = MoveUp), 0 for none. */
uint8_t igi_controls_key_for(uint32_t action);
#define IGI_ACTION_MOVE_UP 0x00000004u

#if defined(__ANDROID__)
/* ---- on-screen buttons (Android): the OpenIGI-default game actions --------
 *
 * The buttons the Platform phase draws (shim/src/platform_android.c) drive
 * the game's own actions, by the names OpenIGI's TouchAction uses -- the
 * same names as the retail action table (0x536558 {char name[32]; u32 bit}):
 *
 *   button        game action      press     notes
 *   FIRE          Fire             HOLD      key down while the finger is down
 *   AIM           AlternateFire    HOLD      the weapon's second use (sights);
 *                                     NOT the zoom action, NOT right mouse
 *   RELOAD        Reload           TAP       one press+release per tap
 *   JUMP          Jump             TAP
 *   CROUCH        Crouch           TAP(*)    one tap crouches, the next stands
 *                                     up (the game toggles on the press)
 *   USE           Activate         TAP
 *   WEAPON        NextWeapon       TAP       each tap = next weapon
 *   MAP           MapComputer      TAP       the game toggles the map per press
 *   BINOCULARS    Binoculars       TAP       the game toggles per press
 *   PEEK          Peek             HOLD      lean while held (old port)
 *   ZOOM IN/OUT   ZoomIn/ZoomOut   HOLD      step an optic's zoom (old port);
 *                                     always visible: no reliable
 *                                     optic-zoomed query exists yet
 *   SPRINT        ToggleWalkRun    TAP(*)    each tap flips walk/run; this one
 *                                     mapping is NOT from OpenIGI (its
 *                                     TouchButton enum has Crouch, Binoculars,
 *                                     Peek, Talk -- no Sprint), it is the
 *                                     closest game action to the screenshot's
 *                                     running figure.
 *
 * HOLD vs TAP is the CALLER's (Platform phase's) job: igi_action_press is
 * level-triggered (down = 1 holds the key, down = 0 releases it) and owns
 * no latch. A TAP must hold the synthetic key ~100 ms so the game's 30 Hz
 * tick sees it (OpenIGI's GamepadEdgeHoldMilliseconds). (*) SPRINT is a tap
 * because the game toggles ToggleWalkRun on the press. CROUCH was a tap on
 * the same assumption, but Ray's device test (2026-12-07) showed a tap
 * only crouches briefly -- the game's Crouch is hold-to-crouch, not a
 * press-toggle -- so the Platform phase latches it instead: each tap flips
 * the held state, and it stays until the next tap (a real toggle).
 *
 * The action bit is resolved at run time from the action table BY NAME
 * (igi_action_bit), never hardcoded: only "AlternateFire" has no known bit
 * in this repo, and if the table has no such action the button logs once
 * and does nothing, rather than driving a guessed bit.
 *
 * KEYBOARD vs MOUSE: igi_action_key resolves the player's keyboard binding
 * for the action, else the retail default's keyboard key (the game itself
 * falls back to the defaults for actions missing from a config). An action
 * bound only to a mouse button (Fire / AlternateFire on a fresh retail
 * config) has NO keyboard key: igi_action_press logs once and does
 * nothing, and the Platform phase must drive those buttons as mouse
 * buttons instead (pad_mouse_button: left = Fire, right = Aim) -- or the
 * player binds a keyboard key in Options -> Controls. The mouse device
 * value in the binding table is NOT assumed here (no DEVICE_MOUSE
 * constant exists in this repo); what Fire / AlternateFire / NextWeapon
 * are bound to on Ray's device is still to be confirmed in
 * Options -> Controls. */
typedef enum IgiButtonAction {
    IGI_BUTTON_FIRE,
    IGI_BUTTON_AIM,
    IGI_BUTTON_RELOAD,
    IGI_BUTTON_JUMP,
    IGI_BUTTON_CROUCH,
    IGI_BUTTON_USE,
    IGI_BUTTON_WEAPON,
    IGI_BUTTON_MAP,
    IGI_BUTTON_BINOCULARS,
    IGI_BUTTON_SPRINT,
    IGI_BUTTON_PREV_WEAPON,
    IGI_BUTTON_PEEK,        /* "Peek" (old port): lean, HOLD */
    IGI_BUTTON_ZOOM_IN,     /* "ZoomIn" (old port): optic zoom, HOLD */
    IGI_BUTTON_ZOOM_OUT,    /* "ZoomOut" (old port): optic zoom, HOLD */
    IGI_BUTTON_COUNT
} IgiButtonAction;

/* Action-table name for a button action, or NULL if invalid. */
const char *igi_button_action_name(IgiButtonAction button);
/* The game's action bit for an action NAME from its action table, 0 when the
 * table has no such action. */
uint32_t igi_action_bit(const char *name);
/* The keyboard key (DIK code) the current player has bound to `action` (an
 * action bit), else the retail default's keyboard key for it, else 0. */
uint8_t igi_action_key(uint32_t action);
/* Press (down = 1) or release (down = 0) the key igi_action_key resolves for
 * `action`. No-op (logged once) when the action has no keyboard binding. */
void igi_action_press(uint32_t action, int down);
/* Mouse/wheel fallback for an action with no keyboard key: reads the
 * live binding and decodes it by its key-table name. Returns 1 and sets
 * exactly one of *wheel_delta (+/-120) / *mouse_button (0/1/2/3), else 0. */
int igi_action_mouse_fallback(uint32_t action, int *wheel_delta, int *mouse_button);
/* One-time live action-table/binding dump to logcat (diagnostic). */
void igi_controls_dump_once(void);
/* Press/release one on-screen button's action (the table above). */
void igi_button_action(IgiButtonAction button, int down);

/* Contextual buttons (Android): what the player's current weapon offers, so
 * the Platform phase can hide buttons that do not apply and light up USE
 * when something is usable. Each query is tri-state: 1 = yes, 0 = no,
 * -1 = cannot be determined. -1 is the safe fallback: the Platform phase
 * leaves the button exactly as it is (visible, unlit) -- a button is never
 * hidden and USE never glows on a guess. See runtime/src/igi_controls.c
 * for what is established and what is still missing. */
int igi_current_weapon_has_magazine(void);
int igi_current_weapon_has_sight(void);
int igi_usable_nearby(void);
#endif

/* Called once the executable is in memory, before it runs. */
void igi_controls_init(void);

/* The controls screen's binding list, while that screen is up. */
typedef struct IgiControlsList {
    int capturing;        /* waiting for the key of the selected action */
    int32_t x, y, w, h;   /* the list on the screen, in mouse coordinates */
    int row_h;            /* height of a row */
    int rows;             /* number of actions */
    int offset;           /* first row shown */
    int32_t cursor_x, cursor_y;   /* the game's mouse cursor */
} IgiControlsList;
int igi_controls_list(IgiControlsList *out);
/* Scrolls the list so that it shows rows from `offset` on (clamped). */
void igi_controls_list_scroll(int offset);

/* With the pad scheme: the key capture that a click on a row starts next sets
 * that action's second control instead of its first (Triangle on a row). */
void igi_controls_request_second(void);

/* Called once per presented frame. */
void igi_controls_end_frame(void);

/* Recompiler hooks (tools/recomp/gen.py GAME_HOOKS, via rt_probe). */
struct Ctx;
void igi_controls_probe(struct Ctx *c, uint32_t func, uint32_t sp);

#endif
