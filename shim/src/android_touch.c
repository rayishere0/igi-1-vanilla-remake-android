/* Android-native touch layer. See shim/include/android_touch.h for the
 * design and the contract with the game. Pure C: no SDL, no guest memory,
 * no renderer -- so tools/android_touch_harness builds it on Linux and
 * proves it with synthetic touch events.
 *
 * Parameters -- every one derived from a source in this tree, none guessed:
 *
 * LOOK (drag to aim). The game turns by relative mouse counts; the counts
 * then pass through the game's own Mouse Sensitivity. The conversion the
 * game applies is anchored by this tree's own bench (shim/src/bench.c
 * TURN_UNITS): 2400 counts per full turn at the default sensitivity 0.4,
 * i.e. 2*PI/2400 = 0.002618 rad/count. The feel to preserve is the old
 * port's full-width drag: its LookCountsPerPixel was 4.5 counts per
 * back-buffer pixel at its 720p first-run tier (back-buffer 1280 wide),
 * so a full-width drag was 4.5 * 1280 = 5760 old counts; the old port's
 * own rate (MouseLookSettings: 0.000175 * 20^sensitivity, at 0.4 that is
 * 0.000175 * 3.314 = 0.000580 rad/count) turns those into
 * 5760 * 0.000580 = 3.34 rad = 191 degrees. The same 191 degrees in THIS
 * tree needs 3.34 / 0.002618 = 1276 counts per full-width drag. That is
 * LOOK_COUNTS_PER_FULL_WIDTH. The old platform_android.c used 5760
 * directly (2.4 turns per drag); the comment there already showed the
 * arithmetic was wrong, and this value replaces it. Degrees per
 * full-width drag is the harness's first assertion.
 *
 * SMOOTHING. The old port's 2-frame look average ((look + lastLook) * 0.5)
 * is kept: it removes the quantisation jitter that made a drag stutter.
 * It is applied per aim source (aim finger, fire finger) separately.
 *
 * STICK. Per-direction hysteresis (old port TouchControls StickDeadZone
 * 0.35 / StickReleaseZone 0.22): engage at 0.35 of radius, release under
 * 0.22, floored at the dead zone in pixels. Radius: the on-screen
 * joystick's ring radius from its laid-out rect; the SPLIT anchored stick
 * uses 0.094 of drawable width (the Vita's 90 px on its 960-wide panel,
 * carried over as the Android value) with a 0.038-width dead-zone floor.
 * The joystick knob is clamped to 0.70 of the ring radius (drawing only).
 *
 * FLOATING STICK (igi.cfg stick_floating, default ON -- the old port's
 * design; =0 restores the fixed circle). A touch starting near the
 * stick's rest spot (within 2.8x its reach) or in the left 42% of the
 * screen below 30% height, not on a button, anchors the stick where the
 * thumb lands, exactly like the SPLIT anchored stick -- same hysteresis,
 * same latch -- except the radius is the
 * on-screen joystick's ring radius from its laid-out rect (engage floor 0,
 * like the fixed joystick), so the drawn ring matches the feel. The fixed
 * stick button is skipped by the hit-test while floating is on (it is only
 * a visual hint then), and the anchor + knob offset go out in AtOut
 * (stick_fx/fy, stick_kx/ky) for the adapter to draw the ring there. While
 * the stick is idle in floating mode the ring is not drawn at all.
 *
 * TAP. A tap is a touch that moves at most max(8 px, 0.05 * drawable
 * width) and lasts at most 60 polls (~1 s). A tap click is held 8 polls
 * so the game's once-per-frame poll sees it; a value-widget arrow key is
 * held 2 polls for the same reason.
 *
 * COMPUTER (map computer). Retail 0x46AC30 moves half its 640 px width
 * for 255 counts at the profile's sensitivity, so a game pixel is
 * 2 * 255 / (640 * sensitivity) counts; the profile sensitivity is not
 * readable from guest memory here, so the retail default 0.4 is used
 * (2 * 255 / (640 * 0.4) = 1.992 counts/px), divided by the menu
 * transform scale to get counts per drawable pixel. A tap seeks the
 * pointer in half-gap steps (2 px tolerance) and clicks on arrival.
 *
 * MENU TAP. A tap activates the widget under it directly (exact
 * containment + 8 px finger margin; a tap on empty space does NOTHING --
 * no cursor steering, no deferred click). Focus moves to the tapped
 * widget first, so a value row's arrow key changes THAT row. Value rows
 * take DIK_LEFT (left third) / DIK_RIGHT (rest). Dialog buttons ignore
 * the -7 activate, so they get a steered real click instead (same seek
 * machinery as the computer, in game pixels).
 */
#include "android_touch.h"

#include <math.h>
#include <string.h>

#define AT_DI_K_LEFT 0xCBu
#define AT_DI_K_RIGHT 0xCDu

/* Look: counts per full-width drag (derived above). */
#define AT_LOOK_COUNTS_PER_FULL_WIDTH 1276.0f
/* Tap tolerance: fraction of drawable width, floored at 8 px. */
#define AT_TAP_MOVE_FRAC 0.05f
#define AT_TAP_FRAMES 60
/* SPLIT anchored stick: radius / dead-zone floor, fractions of width. */
#define AT_STICK_RADIUS_FRAC 0.094f
#define AT_STICK_DEADZONE_FRAC 0.038f
/* Joystick knob clamp, fraction of ring radius. */
#define AT_KNOB_CLAMP 0.70f
/* Stick hysteresis: engage / release, fractions of radius. */
#define AT_STICK_ENGAGE 0.35f   /* old port StickDeadZone */
#define AT_STICK_RELEASE 0.22f
/* Menu tap: finger margin around a widget rect, game pixels. */
#define AT_WIDGET_MARGIN 14
/* Deferred click: polls the click is held / polls before giving up. */
#define AT_TAP_CLICK_HOLD 8
#define AT_SEEK_GIVE_UP 60
#define AT_ARROW_HOLD_POLLS 2

/* ---- ingestion -------------------------------------------------------- */

typedef struct {
    int64_t id;
    float x, y;         /* drawable pixels */
    float down_x, down_y;
    int active;
    int released;       /* lifted since the last poll */
    int frames;         /* polls since finger-down */
} AtFinger;

static AtFinger fingers[AT_MAX_FINGERS];

int at_dbg_tap_seen = 0;
int32_t at_dbg_tap_gx = 0, at_dbg_tap_gy = 0;
int at_dbg_tap_hit = 0;

static AtFinger *finger_find(int64_t id)
{
    for (int i = 0; i < AT_MAX_FINGERS; i++)
        if (fingers[i].active && fingers[i].id == id)
            return &fingers[i];
    return NULL;
}

void at_finger_down(int64_t id, float nx, float ny, int dw, int dh)
{
    AtFinger *f = finger_find(id);
    if (f) {
        f->x = nx * dw;
        f->y = ny * dh;
        if (f->released) {
            f->down_x = f->x;
            f->down_y = f->y;
            f->frames = 0;
        }
        f->released = 0;
        return;
    }
    for (int i = 0; i < AT_MAX_FINGERS; i++) {
        if (!fingers[i].active) {
            fingers[i].active = 1;
            fingers[i].id = id;
            fingers[i].x = nx * dw;
            fingers[i].y = ny * dh;
            fingers[i].down_x = fingers[i].x;
            fingers[i].down_y = fingers[i].y;
            fingers[i].released = 0;
            fingers[i].frames = 0;
            return;
        }
    }
}

void at_finger_move(int64_t id, float nx, float ny, int dw, int dh)
{
    /* Motion never creates a finger, and late motion after UP cannot
     * resurrect a released tap as a stuck active finger. */
    AtFinger *f = finger_find(id);
    if (f && !f->released) {
        f->x = nx * dw;
        f->y = ny * dh;
    }
}

void at_finger_up(int64_t id)
{
    AtFinger *f = finger_find(id);
    if (f)
        f->released = 1;
}

void at_touch_report(TouchReport *t)
{
    t->n = 0;
    for (int i = 0; i < AT_MAX_FINGERS; i++) {
        if (!fingers[i].active)
            continue;
        t->r[t->n].id = fingers[i].id;
        t->r[t->n].x = (int)fingers[i].x;
        t->r[t->n].y = (int)fingers[i].y;
        t->r[t->n].released = fingers[i].released;
        t->n++;
    }
}

void at_poll_end(void)
{
    for (int i = 0; i < AT_MAX_FINGERS; i++)
        if (fingers[i].active && fingers[i].released)
            fingers[i].active = 0;
}

void at_dbg_finger_state(int *active_down, int *active_released)
{
    int d = 0, r = 0;
    for (int i = 0; i < AT_MAX_FINGERS; i++) {
        if (fingers[i].active && !fingers[i].released) d++;
        if (fingers[i].active && fingers[i].released) r++;
    }
    *active_down = d;
    *active_released = r;
}

/* ---- shared helpers --------------------------------------------------- */

int at_stick_dir_hold(uint8_t *held, float along, float radius, float engage_floor)
{
    float engage = AT_STICK_ENGAGE * radius;
    if (engage < engage_floor)
        engage = engage_floor;
    float release = AT_STICK_RELEASE * radius;
    if (*held) {
        if (along < release)
            *held = 0;
    } else if (along > engage) {
        *held = 1;
    }
    return *held;
}

static void emit(AtOut *out, AtEventKind kind, int a, int b, uint32_t w)
{
    if (out->n_events >= AT_MAX_EVENTS)
        return;
    out->ev[out->n_events].kind = kind;
    out->ev[out->n_events].a = a;
    out->ev[out->n_events].b = b;
    out->ev[out->n_events].w = w;
    out->n_events++;
}

static float touch_sensitivity(const AtFrame *in)
{
    float s = in->touch_sensitivity;
    if (!(s >= 0.2f))
        s = (s > 0.0f) ? 0.2f : 1.0f;   /* 0/unset = 1.0 */
    if (s > 3.0f)
        s = 3.0f;
    return s;
}

static float look_scale(const AtFrame *in)
{
    /* 1276 counts per full-width drag (the old port's 4.5 counts/px at
     * its 720p tier, converted -- see the header), times the touch
     * sensitivity setting (old port: look = 4.5 * sensitivity). */
    return (in->dw > 0 ? AT_LOOK_COUNTS_PER_FULL_WIDTH / (float)in->dw : 0.5f)
           * touch_sensitivity(in);
}

/* Stick reach shrinks as sensitivity rises (old port: reach /
 * clamp(sensitivity, 0.5, 2.0)). */
static float stick_reach_scale(const AtFrame *in)
{
    float s = touch_sensitivity(in);
    if (s < 0.5f) s = 0.5f;
    if (s > 2.0f) s = 2.0f;
    return 1.0f / s;
}

/* Drawable pixels -> game coords, through the menu transform the backend
 * draws with (screen = game * scale + offset). Clamped to 640x480. */
static void to_game(const AtFrame *in, int dx, int dy, int32_t *gx, int32_t *gy)
{
    float sx = in->menu_scale > 0.0f ? in->menu_scale : 1.0f;
    float sy = in->menu_scale_y > 0.0f ? in->menu_scale_y : sx;
    int x = (int)(((float)dx - in->menu_ox) / sx);
    int y = (int)(((float)dy - in->menu_oy) / sy);
    *gx = x < 0 ? 0 : x >= 640 ? 639 : x;
    *gy = y < 0 ? 0 : y >= 480 ? 479 : y;
}

/* Counts per game pixel for the map computer's pointer (exported for the
 * raw bridge in platform_android.c, which feeds the computer the same way:
 * the computer's cursor moves by relative counts, ~1.992 per game pixel at
 * the retail default sensitivity 0.4 -- NOT 1:1 like the menu cursor). */
float at_computer_counts_per_pixel(void)
{
    return 2.0f * 255.0f / (640.0f * 0.4f); /* retail default sensitivity 0.4 */
}

static float computer_scale(const AtFrame *in)
{
    float scale = in->menu_scale > 0.0f ? in->menu_scale : 1.0f;
    return at_computer_counts_per_pixel() / scale;
}

/* ---- gesture state ---------------------------------------------------- */

/* Gameplay roles: a finger's role is decided once, at finger-down, by
 * where it lands, and never changes while it is down. */
static int64_t gp_aim_id = -1, gp_fire_id = -1, gp_stick_id = -1, gp_joy_id = -1;
static int gp_aim_active;
static int gp_aim_x, gp_aim_y, gp_fire_x, gp_fire_y, gp_stick_ax, gp_stick_ay;
static float gp_acc_x, gp_acc_y, gp_prev_dx, gp_prev_dy, gp_fire_prev_dx, gp_fire_prev_dy;
static uint8_t gp_stick_held[4];   /* latched per-direction state */
static uint8_t gp_btn_held[AT_MAX_BUTTONS];
/* Generic button fingers (every button except the right Fire and the
 * stick, which have their own roles): finger id -> button id, decided
 * once at finger-down and kept by id, so dragging off a button neither
 * releases it nor presses whatever is underneath (old-port roles). */
static int64_t gp_btn_finger[AT_MAX_FINGERS] = { -1, -1, -1, -1, -1, -1, -1, -1 };
static int gp_btn_finger_btn[AT_MAX_FINGERS] = { -1, -1, -1, -1, -1, -1, -1, -1 };

/* Menu / computer state. */
static int tap_click;               /* polls left holding a tap click */
static int arrow_key_held;          /* DIK code, 0 = none */
static int arrow_key_frames;
static int menu_click_pending;      /* a steered click is travelling */
static int menu_click_x, menu_click_y;  /* game coords */
static int menu_click_wait;
static int menu_click_computer;     /* 1 = computer counts, 0 = game pixels */
static int menu_move_only;          /* pending seek is a cursor move, no click */
static int menu_seek_posted;
static int32_t menu_seek_from_x, menu_seek_from_y;
static float menu_acc_x, menu_acc_y;    /* computer drag remainder */
static int menu_dragging;           /* computer: finger down, tracking */
static int menu_last_x, menu_last_y;
static int menu_moved, menu_frames;

int at_mouse_button_held(void) { return tap_click > 0; }
int at_arrow_key_held(void) { return arrow_key_held; }

void at_reset(void)
{
    gp_aim_id = gp_fire_id = gp_stick_id = gp_joy_id = -1;
    gp_aim_active = 0;
    gp_acc_x = gp_acc_y = 0.0f;
    gp_prev_dx = gp_prev_dy = 0.0f;
    gp_fire_prev_dx = gp_fire_prev_dy = 0.0f;
    memset(gp_stick_held, 0, sizeof(gp_stick_held));
    memset(gp_btn_held, 0, sizeof(gp_btn_held));
    for (int i = 0; i < AT_MAX_FINGERS; i++) {
        gp_btn_finger[i] = -1;
        gp_btn_finger_btn[i] = -1;
    }
    tap_click = 0;
    arrow_key_held = 0;
    arrow_key_frames = 0;
    menu_click_pending = 0;
    menu_click_wait = 0;
    menu_seek_posted = 0;
    menu_acc_x = menu_acc_y = 0.0f;
    menu_dragging = 0;
    menu_moved = menu_frames = 0;
}

/* ---- menu seek / tap -------------------------------------------------- */

/* One closed-loop step steering the menu cursor toward (gx, gy) in game
 * coords. Posts about half the gap (the menu scales the motion it reads)
 * and re-reads the game's own cursor each poll so the correction
 * converges. Returns 1 when the cursor is on the goal (within 2 px).
 * For the computer the half-gap is converted to mouse counts (the
 * computer's pointer moves by counts alone); for dialog buttons the
 * unconverted half-gap stays (the menu window's cursor scales it). */
static int menu_seek_step(const AtFrame *in, AtOut *out, int32_t gx, int32_t gy, int computer)
{
    int32_t cx = in->cursor_x, cy = in->cursor_y;
    if (menu_seek_posted) {
        /* Wait until the last step's motion has actually moved the cursor
         * before posting the next one, or the deltas stack and overshoot. */
        if (cx == menu_seek_from_x && cy == menu_seek_from_y)
            return 0;   /* still in flight (cursor has not moved yet) */
        menu_seek_posted = 0;
    }
    int32_t ex = gx - cx, ey = gy - cy;
    if ((ex < 0 ? -ex : ex) <= 2 && (ey < 0 ? -ey : ey) <= 2)
        return 1;
    int32_t dx, dy;
    if (computer) {
        float cpp = at_computer_counts_per_pixel();
        dx = (int32_t)((float)ex * 0.5f * cpp);
        dy = (int32_t)((float)ey * 0.5f * cpp);
        if (dx == 0)
            dx = ex < 0 ? -1 : 1;
        if (dy == 0)
            dy = ey < 0 ? -1 : 1;
    } else {
        /* Menu (dialog) click: jump to the target in one step instead
         * of halving toward it. Halving + waiting for the game cursor
         * to move each step takes many polls and the tap is re-issued
         * (restarting the seek) before it ever arrives, so the click
         * rarely fires. One full step lands on the target; the
         * posted-wait above still prevents stacked-delta overshoot. */
        dx = ex;
        dy = ey;
    }
    emit(out, AT_EV_MOUSE_MOVE, dx, dy, 0);
    menu_seek_from_x = cx;
    menu_seek_from_y = cy;
    menu_seek_posted = 1;
    return 0;
}

/* Press the live widget under a tap point (game coords), if any.
 * Returns 1 if a widget was pressed, 2 if a dialog button was tapped (a
 * real click is pending), 0 if the tap hit no widget. Focus moves to the
 * tapped widget first, so the action lands on THAT widget. */
static int menu_tap_activate(const AtFrame *in, AtOut *out, int32_t gx, int32_t gy)
{
    for (int i = 0; i < in->n_widgets; i++) {
        const AtWidget *v = &in->widgets[i];
        int32_t x0 = v->x, x1 = v->x + v->w;
        if (gx >= x0 - AT_WIDGET_MARGIN && gx < x1 + AT_WIDGET_MARGIN &&
            gy >= v->y - AT_WIDGET_MARGIN && gy < v->y + v->h + AT_WIDGET_MARGIN) {
            emit(out, AT_EV_MENU_FOCUS, v->index, 0, 0);
            if (v->is_dialog) {
                menu_click_pending = 1;
                menu_click_computer = 0;
                menu_click_x = v->x + v->w / 2;
                menu_click_y = v->y + v->h / 2;
                menu_click_wait = 0;
                menu_move_only = 0;
                return 2;
            }
            if (v->is_value) {
                int dik = (gx < v->x + v->w / 3) ? AT_DI_K_LEFT : AT_DI_K_RIGHT;
                if (arrow_key_held)
                    emit(out, AT_EV_KEY, arrow_key_held, 0, 0);
                emit(out, AT_EV_KEY, dik, 1, 0);
                arrow_key_held = dik;
                arrow_key_frames = AT_ARROW_HOLD_POLLS;
                return 1;
            }
            emit(out, AT_EV_MENU_ACTIVATE, 0, 0, v->widget);
            return 1;
        }
    }
    return 0;
}

/* ---- per-mode polls --------------------------------------------------- */

static const AtButton *button_by_id(const AtFrame *in, int id)
{
    for (int i = 0; i < in->n_buttons; i++)
        if (in->buttons[i].id == id)
            return &in->buttons[i];
    return NULL;
}

/* Nearest-centre hit test over the visible buttons. Round buttons use
 * the old port's generous thumb rule: a finger within 1.15x the radius
 * of the centre hits. Text buttons (w != h) expand their rect by 15%.
 * The nearest-centre rule settles any overlap the generosity creates.
 * A drawn button is always hittable and vice versa, because both go
 * through android_button_visible. */
static int button_hit(const AtFrame *in, float x, float y)
{
    int best = -1;
    float best_d2 = 1e30f;
    for (int i = 0; i < in->n_buttons; i++) {
        const AtButton *b = &in->buttons[i];
        if (!b->visible)
            continue;
        /* Floating stick: the fixed stick button is not a button while
         * floating is on (it is only a visual hint) -- a touch on it, or
         * anywhere else in the stick zone, anchors the floating stick
         * instead. Every other button still wins over the stick zone. */
        if (in->stick_floating && b->is_stick)
            continue;
        float dx = x - b->cx, dy = y - b->cy;
        float d2 = dx * dx + dy * dy;
        if (b->w == b->h) {                 /* round: 1.15x radius */
            float reach = b->w * 0.5f * 1.15f;
            if (d2 > reach * reach)
                continue;
        } else {                            /* text: rect + 15% */
            float padx = b->w * 0.15f, pady = b->h * 0.15f;
            if (x < b->x - padx || x >= b->x + b->w + padx ||
                y < b->y - pady || y >= b->y + b->h + pady)
                continue;
        }
        if (d2 < best_d2) {
            best_d2 = d2;
            best = b->id;
        }
    }
    return best;
}

static void button_set(AtOut *out, int id, int down)
{
    if (id < 0 || id >= AT_MAX_BUTTONS)
        return;
    if ((int)gp_btn_held[id] == down)
        return;
    gp_btn_held[id] = (uint8_t)down;
    emit(out, AT_EV_BUTTON, id, down, 0);
}

static void gameplay_poll(const AtFrame *in, AtOut *out)
{
    float scale = look_scale(in);
    int stick_radius = (int)(AT_STICK_RADIUS_FRAC * in->dw);
    int stick_dead = (int)(AT_STICK_DEADZONE_FRAC * in->dw);
    if (stick_radius < 40)
        stick_radius = 40;
    if (stick_dead < 10)
        stick_dead = 10;

    /* Classify fingers by role: roles already owned are recognised by id
     * first and never re-hit-tested; only a new finger is hit-tested. A
     * Look finger stays Look even if it drags over a button (a Look drag
     * must never fire); the FIRE finger is the exception -- it keeps
     * firing AND its drag aims. */
    int new_aim_id = -1, new_aim_x = 0, new_aim_y = 0;
    int new_fire_id = -1, new_fire_x = 0, new_fire_y = 0;
    int new_stick_id = -1, stick_x = 0, stick_y = 0, have_stick = 0;
    int joy_id = -1;
    float joy_x = 0.0f, joy_y = 0.0f;
    uint8_t want[AT_MAX_BUTTONS];
    memset(want, 0, sizeof(want));

    for (int i = 0; i < AT_MAX_FINGERS; i++) {
        /* A finger that went down AND up between two pumps (frames == 0:
         * never polled while down) still counts for this one poll, so a
         * quick tap on a button is not lost at low pump rates;
         * at_poll_end retires it and the next poll emits the release.
         * A finger polled while down (frames > 0) is done when released,
         * as before -- a look drag ending over a button never fires it. */
        if (!fingers[i].active || (fingers[i].released && fingers[i].frames > 0))
            continue;
        int64_t id = fingers[i].id;
        int px = (int)fingers[i].x, py = (int)fingers[i].y;
        if (gp_aim_active && id == gp_aim_id) {
            new_aim_id = (int)id;
            new_aim_x = px;
            new_aim_y = py;
            continue;
        }
        if (gp_fire_id >= 0 && id == gp_fire_id) {
            new_fire_id = (int)id;
            new_fire_x = px;
            new_fire_y = py;
            continue;
        }
        if (gp_stick_id >= 0 && id == gp_stick_id) {
            new_stick_id = (int)id;
            stick_x = px;
            stick_y = py;
            have_stick = 1;
            continue;
        }
        if (gp_joy_id >= 0 && id == gp_joy_id) {
            joy_id = (int)id;
            joy_x = (float)px;
            joy_y = (float)py;
            continue;
        }
        /* A generic button finger keeps its button by id (see
         * gp_btn_finger): dragging off it neither releases it nor
         * presses what is underneath. */
        int btn_role = -1;
        for (int k = 0; k < AT_MAX_FINGERS; k++)
            if (gp_btn_finger[k] == id && gp_btn_finger_btn[k] >= 0)
                btn_role = gp_btn_finger_btn[k];
        if (btn_role >= 0) {
            if (btn_role < AT_MAX_BUTTONS)
                want[btn_role] = 1;
            continue;
        }
        /* A new finger is classified by where it LANDS (down_x/down_y),
         * never by where it has dragged to by the first poll. */
        float lx = fingers[i].down_x, ly = fingers[i].down_y;
        if (in->buttons_on) {
            int hit = button_hit(in, lx, ly);
            if (hit >= 0) {
                const AtButton *b = button_by_id(in, hit);
                if (b && b->is_stick && !in->stick_floating) {
                    joy_id = (int)id;
                    joy_x = (float)px;
                    joy_y = (float)py;
                } else if (b && b->is_fire && b->fire_aims) {
                    /* Right Fire: fires AND its drag aims. */
                    new_fire_id = (int)id;
                    new_fire_x = px;
                    new_fire_y = py;
                } else {
                    /* Every other button -- left Fire included (fire
                     * only, its drag never aims) -- takes a button role. */
                    for (int k = 0; k < AT_MAX_FINGERS; k++)
                        if (gp_btn_finger_btn[k] < 0) {
                            gp_btn_finger[k] = id;
                            gp_btn_finger_btn[k] = hit;
                            break;
                        }
                }
                want[hit] = 1;
                continue;
            }
        }
        /* Not on a button: the movement stick or aim. Old-port stick
         * zone: near the stick's rest spot (within 2.8x its reach) OR
         * the left 42% of the screen below 30% height. The stick
         * anchors where the thumb lands (floating, the default; SPLIT
         * with buttons off uses the same zone). Everywhere else aims.
         * With the fixed stick (stick_floating=0, buttons on) there is
         * no zone: only the stick button itself moves. */
        int stick_zone = 0;
        if ((!in->buttons_on && in->split_mode) ||
            (in->buttons_on && in->stick_floating)) {
            stick_zone = lx < (float)in->dw * 0.42f &&
                         ly > (float)in->dh * 0.30f;
            if (!stick_zone && in->buttons_on) {
                for (int k = 0; k < in->n_buttons; k++) {
                    const AtButton *b = &in->buttons[k];
                    if (!b->is_stick)
                        continue;
                    float dx = lx - b->cx, dy = ly - b->cy;
                    float near = b->w * 0.5f * 2.8f;   /* 2.8x reach */
                    if (dx * dx + dy * dy <= near * near)
                        stick_zone = 1;
                }
            }
        }
        if (stick_zone) {
            if (new_stick_id < 0) {
                new_stick_id = (int)id;
                stick_x = px;
                stick_y = py;
                have_stick = 1;
                /* Anchor at the landing point, not the first poll's
                 * position (gp_stick_ax is set from stick_x below on a
                 * new stick, so hand it the landing point now and let
                 * the deflection use the current position). */
                if (id != gp_stick_id) {
                    gp_stick_ax = (int)lx;
                    gp_stick_ay = (int)ly;
                    gp_stick_id = id;   /* marks the anchor as set */
                }
            }
        } else {
            if (new_aim_id < 0) {
                new_aim_id = (int)id;
                new_aim_x = px;
                new_aim_y = py;
            }
        }
    }
    /* Retire button-role slots whose finger is gone (lifted and polled,
     * or never seen): the want loop above already left them unset, so
     * button_set below emits the release. A between-polls fast tap
     * (frames == 0, released) was counted above and retires next poll. */
    for (int k = 0; k < AT_MAX_FINGERS; k++) {
        if (gp_btn_finger_btn[k] < 0)
            continue;
        int alive = 0;
        for (int i = 0; i < AT_MAX_FINGERS; i++)
            if (fingers[i].active && fingers[i].id == gp_btn_finger[k] &&
                !(fingers[i].released && fingers[i].frames > 0))
                alive = 1;
        if (!alive) {
            gp_btn_finger[k] = -1;
            gp_btn_finger_btn[k] = -1;
        }
    }
    /* The right-FIRE finger keeps firing while down (its want is set
     * here, not by hit-testing: it was classified by id above). Left
     * Fire is a button role and is already in want[]. */
    if (new_fire_id >= 0) {
        for (int i = 0; i < in->n_buttons; i++)
            if (in->buttons[i].is_fire && in->buttons[i].fire_aims)
                want[in->buttons[i].id] = 1;
    }
    if (joy_id >= 0) {
        for (int i = 0; i < in->n_buttons; i++)
            if (in->buttons[i].is_stick)
                want[in->buttons[i].id] = 1;
    }
    if (in->buttons_on) {
        for (int i = 0; i < in->n_buttons; i++)
            button_set(out, in->buttons[i].id, want[in->buttons[i].id]);
    }

    /* Aim: relative motion of the aim finger (and of the FIRE finger),
     * applied only when the SAME finger drove the view last frame too; a
     * finger newly promoted to aim just re-anchors. 2-frame smoothing per
     * source; the accumulated delta is flushed once, so the two sources
     * add instead of fighting. */
    int aim_moved = new_aim_id >= 0 && gp_aim_active && new_aim_id == (int)gp_aim_id;
    int fire_moved = new_fire_id >= 0 && gp_fire_id >= 0 && new_fire_id == (int)gp_fire_id;
    if (aim_moved) {
        float fdx = (float)(new_aim_x - gp_aim_x) * scale;
        float fdy = (float)(new_aim_y - gp_aim_y) * scale;
        gp_acc_x += (fdx + gp_prev_dx) * 0.5f;
        gp_acc_y += (fdy + gp_prev_dy) * 0.5f;
        gp_prev_dx = fdx;
        gp_prev_dy = fdy;
    } else {
        gp_prev_dx = gp_prev_dy = 0.0f;
    }
    if (fire_moved) {
        float fdx = (float)(new_fire_x - gp_fire_x) * scale;
        float fdy = (float)(new_fire_y - gp_fire_y) * scale;
        gp_acc_x += (fdx + gp_fire_prev_dx) * 0.5f;
        gp_acc_y += (fdy + gp_fire_prev_dy) * 0.5f;
        gp_fire_prev_dx = fdx;
        gp_fire_prev_dy = fdy;
    } else {
        gp_fire_prev_dx = gp_fire_prev_dy = 0.0f;
    }
    if (!aim_moved && !fire_moved)
        gp_acc_x = gp_acc_y = 0.0f;
    {
        int32_t mx = (int32_t)gp_acc_x, my = (int32_t)gp_acc_y;
        gp_acc_x -= (float)mx;
        gp_acc_y -= (float)my;
        if (mx || my)
            emit(out, AT_EV_MOUSE_MOVE, mx, my, 0);
    }
    gp_aim_active = new_aim_id >= 0;
    gp_aim_id = new_aim_id;
    gp_aim_x = new_aim_x;
    gp_aim_y = new_aim_y;
    gp_fire_id = new_fire_id;
    gp_fire_x = new_fire_x;
    gp_fire_y = new_fire_y;

    /* Virtual movement stick (SPLIT, or the floating stick with
     * the buttons on): anchored where it landed. */
    if (have_stick) {
        /* The anchor was set to the landing point at classification. */
        gp_stick_id = new_stick_id;
        /* Radius: the SPLIT stick is width-based (see above); the floating
         * stick uses the on-screen joystick's ring radius from its laid-out
         * rect, engage floor 0 -- the same geometry the adapter draws the
         * ring with, so the ring and the feel agree. Without a laid-out
         * stick button, fall back to the SPLIT radius. */
        float st_radius = (float)stick_radius * stick_reach_scale(in);
        float st_dead = (float)stick_dead * stick_reach_scale(in);
        if (in->buttons_on && in->stick_floating) {
            const AtButton *stick_btn = NULL;
            for (int i = 0; i < in->n_buttons; i++)
                if (in->buttons[i].is_stick)
                    stick_btn = &in->buttons[i];
            if (stick_btn && stick_btn->w > 0.0f) {
                st_radius = stick_btn->w * 0.5f * stick_reach_scale(in);
                st_dead = 0.0f;
            }
        }
        int ox = stick_x - gp_stick_ax, oy = stick_y - gp_stick_ay;
        out->stick_want[0] = (uint8_t)at_stick_dir_hold(&gp_stick_held[0], (float)-oy, st_radius, st_dead);
        out->stick_want[1] = (uint8_t)at_stick_dir_hold(&gp_stick_held[1], (float)oy, st_radius, st_dead);
        out->stick_want[2] = (uint8_t)at_stick_dir_hold(&gp_stick_held[2], (float)-ox, st_radius, st_dead);
        out->stick_want[3] = (uint8_t)at_stick_dir_hold(&gp_stick_held[3], (float)ox, st_radius, st_dead);
        /* Drawing: the anchor + the knob offset from it, clamped to 0.70
         * of the radius like the fixed joystick. The adapter draws the
         * ring at the anchor while the stick is active (floating mode);
         * with the buttons off (SPLIT) nothing is drawn, so these are
         * harmless there. */
        float klen = sqrtf((float)(ox * ox + oy * oy));
        float kcl = klen > st_radius * AT_KNOB_CLAMP ? st_radius * AT_KNOB_CLAMP : klen;
        if (klen > 0.001f) {
            out->stick_kx = (float)ox / klen * kcl;
            out->stick_ky = (float)oy / klen * kcl;
        }
        out->stick_active = 1;
        out->stick_fx = (float)gp_stick_ax;
        out->stick_fy = (float)gp_stick_ay;
    } else {
        gp_stick_id = -1;
        /* Do NOT clear the latch here: the on-screen joystick below
         * shares it (only one stick is ever active), and clearing it in
         * this branch every poll would wipe the joystick's hysteresis.
         * The latch is cleared once, below, when NO stick is active. */
    }

    /* On-screen joystick (buttons on): anchored at its centre, knob
     * clamped inside the ring; directions flip at ~40% deflection. */
    if (in->buttons_on) {
        if (joy_id >= 0) {
            const AtButton *stick = NULL;
            for (int i = 0; i < in->n_buttons; i++)
                if (in->buttons[i].is_stick)
                    stick = &in->buttons[i];
            if (stick) {
                float r = stick->w * 0.5f;              /* ring (drawing) */
                float er = r * stick_reach_scale(in);   /* effective reach */
                float dx = joy_x - stick->cx, dy = joy_y - stick->cy;
                float len = sqrtf(dx * dx + dy * dy);
                float cl = len > r * AT_KNOB_CLAMP ? r * AT_KNOB_CLAMP : len;
                if (len > 0.001f) {
                    out->stick_kx = dx / len * cl;
                    out->stick_ky = dy / len * cl;
                }
                out->stick_active = 1;
                /* Engage floor 0: the engage point is purely 0.35 of the
                 * ring radius. The old code passed the width-based dead
                 * zone here (0.038 * drawable width = 91 px on a 2400-wide
                 * screen) against a ring radius of 0.063 * height / 2 =
                 * 34 px -- the floor exceeded the whole ring, so the
                 * joystick could never engage a direction at all (a
                 * Vita-carryover unit mismatch: floor in width px, radius
                 * in height px). The width floor is kept only for the
                 * SPLIT stick below, whose radius IS width-based (there
                 * 0.038*dw = 0.40 of radius, so it changes nothing). */
                out->stick_want[0] = (uint8_t)at_stick_dir_hold(&gp_stick_held[0], -dy, er, 0.0f);
                out->stick_want[1] = (uint8_t)at_stick_dir_hold(&gp_stick_held[1], dy, er, 0.0f);
                out->stick_want[2] = (uint8_t)at_stick_dir_hold(&gp_stick_held[2], -dx, er, 0.0f);
                out->stick_want[3] = (uint8_t)at_stick_dir_hold(&gp_stick_held[3], dx, er, 0.0f);
            }
            gp_joy_id = joy_id;
        } else {
            gp_joy_id = -1;
            /* Do not zero the knob/anchor here while the anchored
             * (floating) stick is active: that branch already set them
             * above, and this else would wipe the ring the adapter is
             * about to draw at the anchor. */
            if (!have_stick) {
                out->stick_kx = out->stick_ky = 0.0f;
                out->stick_active = 0;
            }
        }
    }
    /* No stick active at all: drop the latched directions. */
    if (!have_stick && gp_joy_id < 0)
        memset(gp_stick_held, 0, sizeof(gp_stick_held));
}

static void menu_poll(const AtFrame *in, AtOut *out, int computer)
{
    int tap_move = (int)(AT_TAP_MOVE_FRAC * in->dw);
    if (tap_move < 8)
        tap_move = 8;

    int any_down = 0;
    for (int i = 0; i < AT_MAX_FINGERS; i++)
        if (fingers[i].active && !fingers[i].released)
            any_down = 1;

    if (!any_down) {
        /* Let go of any button a lifted finger held (computer: Map). */
        for (int i = 0; i < in->n_buttons; i++)
            button_set(out, in->buttons[i].id, 0);
        /* Released fingers: a tap (short, still touch) activates on
         * release. Only when no finger is still down: a second finger
         * lifting mid-touch must not fire a tap. */
        for (int i = 0; i < AT_MAX_FINGERS; i++) {
            if (!fingers[i].active || !fingers[i].released)
                continue;
            float moved = fabsf(fingers[i].x - fingers[i].down_x) + fabsf(fingers[i].y - fingers[i].down_y);
            if (moved <= (float)tap_move && fingers[i].frames <= AT_TAP_FRAMES && !in->capturing_key) {
                int32_t gx, gy;
                to_game(in, (int)fingers[i].x, (int)fingers[i].y, &gx, &gy);
                if (!computer) {
                    at_dbg_tap_seen = 1;
                    at_dbg_tap_gx = gx;
                    at_dbg_tap_gy = gy;
                    at_dbg_tap_hit = menu_tap_activate(in, out, gx, gy);
                    if (at_dbg_tap_hit == 0) {
                        /* Tap missed every widget: still move the cursor
                         * to the tap point so it follows the touch
                         * everywhere, not only on buttons. Move only,
                         * no click when the seek arrives. */
                        menu_click_pending = 1;
                        menu_click_computer = 0;
                        menu_click_x = gx;
                        menu_click_y = gy;
                        menu_click_wait = 0;
                        menu_move_only = 1;
                    }
                } else {
                    /* Computer: converge the pointer on the tap, click on
                     * arrival (deferred click below). */
                    if (menu_seek_step(in, out, gx, gy, 1)) {
                        emit(out, AT_EV_MOUSE_BUTTON, 0, 1, 0);
                        tap_click = AT_TAP_CLICK_HOLD;
                    } else {
                        menu_click_pending = 1;
                        menu_click_computer = 1;
                        menu_click_x = gx;
                        menu_click_y = gy;
                        menu_click_wait = 0;
                        menu_move_only = 0;
                    }
                }
            }
        }
        menu_dragging = 0;
        /* Deferred click: keep steering to the tap point and fire once
         * the cursor is on it; give up after a short wait so a stale tap
         * never clicks later. Only while no finger is down -- a new touch
         * supersedes it. */
        if (menu_click_pending && !tap_click) {
            if (menu_seek_step(in, out, menu_click_x, menu_click_y, menu_click_computer)) {
                if (!menu_move_only) {
                    emit(out, AT_EV_MOUSE_BUTTON, 0, 1, 0);
                    tap_click = AT_TAP_CLICK_HOLD;
                }
                menu_click_pending = 0;
            } else if (++menu_click_wait > AT_SEEK_GIVE_UP) {
                menu_click_pending = 0;
            }
        }
        return;
    }

    /* A finger is down. In a menu a drag does nothing (taps activate on
     * release); on the computer it is a relative trackpad drag. A finger
     * on a visible button (Map, to close the computer) drives that button
     * instead of the trackpad. */
    if (!computer)
        return;
    const AtFinger *f0 = NULL;
    for (int i = 0; i < AT_MAX_FINGERS; i++)
        if (fingers[i].active && !fingers[i].released) {
            f0 = &fingers[i];
            break;
        }
    if (!f0)
        return;
    int hit = in->buttons_on ? button_hit(in, f0->x, f0->y) : -1;
    if (hit >= 0) {
        /* On a button: drive it, swallow the trackpad. */
        for (int i = 0; i < in->n_buttons; i++)
            button_set(out, in->buttons[i].id, in->buttons[i].id == hit);
        menu_dragging = 0;
        return;
    }
    for (int i = 0; i < in->n_buttons; i++)
        button_set(out, in->buttons[i].id, 0);
    if (!menu_dragging) {
        menu_dragging = 1;
        menu_last_x = (int)f0->x;
        menu_last_y = (int)f0->y;
        menu_moved = menu_frames = 0;
        menu_acc_x = menu_acc_y = 0.0f;
        menu_click_pending = 0; /* a new touch supersedes a deferred tap */
        menu_seek_posted = 0;
        return;
    }
    int dx = (int)f0->x - menu_last_x, dy = (int)f0->y - menu_last_y;
    menu_moved += (dx < 0 ? -dx : dx) + (dy < 0 ? -dy : dy);
    menu_frames++;
    float scale = computer_scale(in);
    menu_acc_x += (float)dx * scale;
    menu_acc_y += (float)dy * scale;
    menu_last_x = (int)f0->x;
    menu_last_y = (int)f0->y;
    int32_t mx = (int32_t)menu_acc_x, my = (int32_t)menu_acc_y;
    menu_acc_x -= (float)mx;
    menu_acc_y -= (float)my;
    if (mx || my)
        emit(out, AT_EV_MOUSE_MOVE, mx, my, 0);
}

/* ---- one pump --------------------------------------------------------- */

void at_poll(const AtFrame *in, AtOut *out)
{
    memset(out, 0, sizeof(*out));
    /* Age every active finger one poll (tap duration). */
    for (int i = 0; i < AT_MAX_FINGERS; i++)
        if (fingers[i].active && !fingers[i].released)
            fingers[i].frames++;
    /* Release a held tap click once the game has had polls to see it. */
    if (tap_click && --tap_click == 0)
        emit(out, AT_EV_MOUSE_BUTTON, 0, 0, 0);
    /* Release a value-widget arrow key after 2 polls. */
    if (arrow_key_held && --arrow_key_frames <= 0) {
        emit(out, AT_EV_KEY, arrow_key_held, 0, 0);
        arrow_key_held = 0;
    }
    switch (in->mode) {
    case AT_MODE_GAMEPLAY:
        gameplay_poll(in, out);
        break;
    case AT_MODE_COMPUTER:
        menu_poll(in, out, 1);
        break;
    case AT_MODE_MENU:
    default:
        menu_poll(in, out, 0);
        break;
    }
}
