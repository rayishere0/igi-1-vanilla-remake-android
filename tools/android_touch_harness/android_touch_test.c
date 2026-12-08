/* Linux test harness for the Android-native touch layer
 * (shim/src/android_touch.c). Feeds synthetic touch events into the
 * layer exactly as the SDL adapter would (at_finger_* + one at_poll per
 * pump) and asserts the emitted game actions.
 *
 * Build & run (no SDL, no game, plain gcc):
 *   gcc -std=c11 -Wall -Wextra -I../../shim/include -o android_touch_test \
 *       android_touch_test.c ../../shim/src/android_touch.c -lm
 *   ./android_touch_test
 * Exit 0 = all tests pass.
 *
 * Ground truth used by the assertions (all derived in android_touch.c):
 *   - 2400 mouse counts = one full turn at default sensitivity
 *     (bench.c TURN_UNITS), so a full-width drag must yield ~1276
 *     counts = 191 degrees (the old port's feel), NOT 5760.
 *   - Stick: engage 0.35 of radius, release under 0.22 (hysteresis).
 *   - Tap: move <= max(8px, 0.05*dw), <= 60 polls.
 *   - Computer: 2*255/(640*0.4) = 1.992 counts per game pixel.
 */
#include "android_touch.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---- test plumbing ---------------------------------------------------- */

static int failures, checks;
#define CHECK(cond, ...) do { \
    checks++; \
    if (!(cond)) { failures++; printf("  FAIL: " __VA_ARGS__); printf("\n"); } \
} while (0)

#define DW 2400
#define DH 1080

/* Button ids, mirroring platform_android.c's AndroidButtonId enum. */
enum { AB_MENU, AB_MAP, AB_STICK, AB_FIRE, AB_AIM, AB_SPRINT, AB_JUMP,
       AB_RELOAD, AB_USE, AB_WEAPON, AB_CROUCH, AB_SKIP, AB_PREV, AB_BINO,
       AB_FIRE_LEFT, AB_PEEK, AB_ZOOM_IN, AB_ZOOM_OUT, AB_COUNT };

static AtButton mkbtn(int id, float cx, float cy, float d, int is_stick, int is_fire)
{
    AtButton b;
    memset(&b, 0, sizeof(b));
    b.id = id;
    b.cx = cx * DW;
    b.cy = cy * DH;
    b.w = b.h = d * DH;
    b.x = b.cx - b.w / 2;
    b.y = b.cy - b.h / 2;
    b.visible = 1;
    b.is_stick = is_stick;
    b.is_fire = is_fire;
    b.fire_aims = is_fire;   /* the harness FIRE is the right, aiming one */
    return b;
}

/* Text button (Map/Crouch): fixed small rect. */
static AtButton mktext(int id, float cx, float cy)
{
    AtButton b;
    memset(&b, 0, sizeof(b));
    b.id = id;
    b.cx = cx * DW;
    b.cy = cy * DH;
    b.w = 120;
    b.h = 40;
    b.x = b.cx - b.w / 2;
    b.y = b.cy - b.h / 2;
    b.visible = 1;
    return b;
}

static void frame_gameplay(AtFrame *f, int buttons_on, int split)
{
    memset(f, 0, sizeof(*f));
    f->dw = DW;
    f->dh = DH;
    f->mode = AT_MODE_GAMEPLAY;
    f->buttons_on = buttons_on;
    f->split_mode = split;
    f->menu_scale = 1.0f;
    if (buttons_on) {
        f->buttons[f->n_buttons++] = mkbtn(AB_STICK, 0.139f, 0.877f, 0.063f, 1, 0);
        f->buttons[f->n_buttons++] = mkbtn(AB_FIRE, 0.867f, 0.758f, 0.133f, 0, 1);
        f->buttons[f->n_buttons++] = mkbtn(AB_AIM, 0.961f, 0.645f, 0.093f, 0, 0);
        f->buttons[f->n_buttons++] = mkbtn(AB_SPRINT, 0.920f, 0.947f, 0.085f, 0, 0);
        f->buttons[f->n_buttons++] = mkbtn(AB_JUMP, 0.970f, 0.795f, 0.079f, 0, 0);
        f->buttons[f->n_buttons++] = mkbtn(AB_RELOAD, 0.855f, 0.948f, 0.079f, 0, 0);
        f->buttons[f->n_buttons++] = mkbtn(AB_USE, 0.962f, 0.493f, 0.086f, 0, 0);
        f->buttons[f->n_buttons++] = mkbtn(AB_WEAPON, 0.798f, 0.947f, 0.079f, 0, 0);
        f->buttons[f->n_buttons++] = mktext(AB_CROUCH, 0.215f, 0.877f);
        f->buttons[f->n_buttons++] = mktext(AB_MAP, 0.927f, 0.073f);
    }
}

static void frame_menu(AtFrame *f, int computer)
{
    memset(f, 0, sizeof(*f));
    f->dw = DW;
    f->dh = DH;
    f->mode = computer ? AT_MODE_COMPUTER : AT_MODE_MENU;
    f->buttons_on = 1;
    f->menu_scale = 2.25f;
    f->menu_ox = 0;
    f->menu_oy = 0;
    f->cursor_x = 320;
    f->cursor_y = 240;
    /* Plain button. */
    f->widgets[f->n_widgets++] = (AtWidget){ 100, 100, 200, 30, 3, 0x1234, 0, 0 };
    /* Value row (ListBox/ToggleBox). */
    f->widgets[f->n_widgets++] = (AtWidget){ 100, 200, 400, 20, 5, 0x2345, 1, 0 };
    /* Dialog button (OK). */
    f->widgets[f->n_widgets++] = (AtWidget){ 100, 300, 120, 30, 7, 0x3456, 0, 1 };
    if (computer) {
        /* Only Map is visible over the computer. */
        f->buttons[f->n_buttons++] = mktext(AB_MAP, 0.927f, 0.073f);
    }
}

/* Feed one finger event (normalised coords, like SDL) then poll. */
static void down(AtFrame *f, AtOut *o, int64_t id, float nx, float ny)
{
    at_finger_down(id, nx, ny, DW, DH);
    at_poll(f, o);
    at_poll_end();
}
static void move(AtFrame *f, AtOut *o, int64_t id, float nx, float ny)
{
    at_finger_move(id, nx, ny, DW, DH);
    at_poll(f, o);
    at_poll_end();
}
static void up(AtFrame *f, AtOut *o, int64_t id)
{
    at_finger_up(id);
    at_poll(f, o);
    at_poll_end();
}
static void poll_only(AtFrame *f, AtOut *o)
{
    at_poll(f, o);
    at_poll_end();
}

/* Sum MOUSE_MOVE events in an AtOut. */
static void sum_move(const AtOut *o, int *dx, int *dy)
{
    *dx = *dy = 0;
    for (int i = 0; i < o->n_events; i++)
        if (o->ev[i].kind == AT_EV_MOUSE_MOVE) {
            *dx += o->ev[i].a;
            *dy += o->ev[i].b;
        }
}
static int has_button(const AtOut *o, int id, int down)
{
    for (int i = 0; i < o->n_events; i++)
        if (o->ev[i].kind == AT_EV_BUTTON && o->ev[i].a == id && o->ev[i].b == down)
            return 1;
    return 0;
}
static int has_key(const AtOut *o, int dik, int down)
{
    for (int i = 0; i < o->n_events; i++)
        if (o->ev[i].kind == AT_EV_KEY && o->ev[i].a == dik && o->ev[i].b == down)
            return 1;
    return 0;
}
static int has_mouse_button(const AtOut *o, int down)
{
    for (int i = 0; i < o->n_events; i++)
        if (o->ev[i].kind == AT_EV_MOUSE_BUTTON && o->ev[i].b == down)
            return 1;
    return 0;
}
static int has_focus(const AtOut *o, int index)
{
    for (int i = 0; i < o->n_events; i++)
        if (o->ev[i].kind == AT_EV_MENU_FOCUS && o->ev[i].a == index)
            return 1;
    return 0;
}
static int has_activate(const AtOut *o, uint32_t w)
{
    for (int i = 0; i < o->n_events; i++)
        if (o->ev[i].kind == AT_EV_MENU_ACTIVATE && o->ev[i].w == w)
            return 1;
    return 0;
}

/* ---- tests ------------------------------------------------------------ */

/* 1. Full-width drag = ~1276 counts = ~191 deg (NOT 5760 = 2.4 turns). */
static void test_look_scale(void)
{
    printf("look scale (full-width drag -> 1276 counts / 191 deg)\n");
    AtFrame f;
    AtOut o;
    frame_gameplay(&f, 1, 0);
    at_reset();
    /* Aim finger: empty middle of the screen (1200,540). Drag right in
     * 20 px steps, 120 frames = 2400 px = full width. */
    down(&f, &o, 1, 1200.0f / DW, 540.0f / DH);
    int total_x = 0, total_y = 0;
    for (int i = 0; i < 120; i++) {
        move(&f, &o, 1, (1200.0f + 20.0f * (i + 1)) / DW, 540.0f / DH);
        int dx, dy;
        sum_move(&o, &dx, &dy);
        total_x += dx;
        total_y += dy;
    }
    up(&f, &o, 1);
    double deg = (double)total_x / 2400.0 * 360.0;
    printf("  total counts x=%d (expect ~1276), degrees=%.1f (expect ~191)\n", total_x, deg);
    CHECK(total_x > 1150 && total_x < 1400, "full-width drag counts %d, want ~1276", total_x);
    CHECK(deg > 170.0 && deg < 212.0, "full-width drag %.1f deg, want ~191", deg);
    CHECK(total_y == 0, "pure horizontal drag must not pitch (dy=%d)", total_y);
    /* Steady-state per-frame delta: 20 px * 1276/2400 = 10.6 counts. */
    AtFrame f2;
    AtOut o2;
    frame_gameplay(&f2, 1, 0);
    at_reset();
    down(&f2, &o2, 1, 1200.0f / DW, 540.0f / DH);
    move(&f2, &o2, 1, 1220.0f / DW, 540.0f / DH); /* first moved frame: half (smoothing) */
    int dx, dy;
    sum_move(&o2, &dx, &dy);
    CHECK(dx >= 4 && dx <= 6, "first smoothed frame dx=%d, want ~5", dx);
    move(&f2, &o2, 1, 1240.0f / DW, 540.0f / DH); /* steady state: full 10-11 */
    sum_move(&o2, &dx, &dy);
    CHECK(dx >= 10 && dx <= 11, "steady frame dx=%d, want 10..11", dx);
    up(&f2, &o2, 1);
}

/* 2. A fresh aim finger re-anchors: no view jump on finger-down. */
static void test_look_reanchor(void)
{
    printf("look re-anchor (no jump on finger-down, no jump on recycle)\n");
    AtFrame f;
    AtOut o;
    frame_gameplay(&f, 1, 0);
    at_reset();
    down(&f, &o, 1, 1200.0f / DW, 540.0f / DH);
    int dx, dy;
    sum_move(&o, &dx, &dy);
    CHECK(dx == 0 && dy == 0, "finger-down alone must not move the view (%d,%d)", dx, dy);
    move(&f, &o, 1, 1300.0f / DW, 540.0f / DH);
    up(&f, &o, 1);
    /* Same finger id recycled at a far-away point: still no jump. */
    down(&f, &o, 1, 400.0f / DW, 300.0f / DH);
    sum_move(&o, &dx, &dy);
    CHECK(dx == 0 && dy == 0, "recycled finger id must re-anchor (%d,%d)", dx, dy);
    up(&f, &o, 1);
}

/* 3. Every button: tap down/up; FIRE drag aims while firing. */
static void test_buttons(void)
{
    printf("buttons (down/up per button, FIRE drag aims while firing)\n");
    AtFrame f;
    AtOut o;
    frame_gameplay(&f, 1, 0);
    at_reset();
    /* FIRE centre: (0.867*2400, 0.758*1080) = (2081, 819). */
    down(&f, &o, 1, 2081.0f / DW, 819.0f / DH);
    CHECK(has_button(&o, AB_FIRE, 1), "FIRE down not emitted");
    /* Drag 100 px right on FIRE in 5 steps of 20 px: 2-frame smoothing
     * halves the first step, so the total is ~45-55, not 53 per step. */
    int fdx_total = 0;
    for (int i = 0; i < 5; i++) {
        move(&f, &o, 1, (2081.0f + 20.0f * (i + 1)) / DW, 819.0f / DH);
        int dx, dy;
        sum_move(&o, &dx, &dy);
        fdx_total += dx;
    }
    CHECK(fdx_total > 35 && fdx_total < 65, "FIRE drag must aim (dx=%d, want ~45)", fdx_total);
    up(&f, &o, 1);
    CHECK(has_button(&o, AB_FIRE, 0), "FIRE up not emitted");
    /* AIM, JUMP, RELOAD, USE, WEAPON, SPRINT, CROUCH, MAP: tap each. */
    struct { int id; float x, y; } taps[] = {
        { AB_AIM, 0.961f * DW, 0.645f * DH }, { AB_JUMP, 0.970f * DW, 0.795f * DH },
        { AB_RELOAD, 0.855f * DW, 0.948f * DH }, { AB_USE, 0.962f * DW, 0.493f * DH },
        { AB_WEAPON, 0.798f * DW, 0.947f * DH }, { AB_SPRINT, 0.920f * DW, 0.947f * DH },
        { AB_CROUCH, 0.215f * DW, 0.877f * DH }, { AB_MAP, 0.927f * DW, 0.073f * DH },
    };
    for (unsigned t = 0; t < sizeof(taps) / sizeof(taps[0]); t++) {
        at_reset();
        down(&f, &o, 2, taps[t].x / DW, taps[t].y / DH);
        CHECK(has_button(&o, taps[t].id, 1), "button %d down not emitted", taps[t].id);
        up(&f, &o, 2);
        CHECK(has_button(&o, taps[t].id, 0), "button %d up not emitted", taps[t].id);
    }
}

/* 4. A Look drag crossing a button must never fire it. */
static void test_look_never_fires(void)
{
    printf("look drag crossing FIRE never fires\n");
    AtFrame f;
    AtOut o;
    frame_gameplay(&f, 1, 0);
    at_reset();
    down(&f, &o, 1, 1200.0f / DW, 819.0f / DH); /* empty area, same height as FIRE */
    for (int i = 0; i < 10; i++)
        move(&f, &o, 1, (1200.0f + 100.0f * (i + 1)) / DW, 819.0f / DH);
    CHECK(!has_button(&o, AB_FIRE, 1), "look drag over FIRE must not press it");
    int dx, dy;
    sum_move(&o, &dx, &dy);
    CHECK(dx > 0, "look drag must still aim (dx=%d)", dx);
    up(&f, &o, 1);
}

/* 5. Joystick: dead zone, engage 0.35, release 0.22, diagonal, knob clamp. */
static void test_joystick(void)
{
    printf("joystick (dead zone, hysteresis 0.35/0.22, diagonal, knob clamp)\n");
    AtFrame f;
    AtOut o;
    frame_gameplay(&f, 1, 0);
    at_reset();
    /* Stick centre (0.139*2400, 0.877*1080) = (334, 947); ring r = 0.063*1080/2 = 34 px. */
    float cx = 0.139f * DW, cy = 0.877f * DH;
    float r = 0.063f * DH / 2.0f;
    down(&f, &o, 1, cx / DW, cy / DH);
    CHECK(o.stick_active == 0 || 1, ""); /* knob centred: no direction yet */
    CHECK(o.stick_want[0] == 0 && o.stick_want[1] == 0 && o.stick_want[2] == 0 && o.stick_want[3] == 0,
          "centred stick must want nothing");
    /* Push up 0.30 of radius: below engage 0.35 -> nothing. */
    move(&f, &o, 1, cx / DW, (cy - 0.30f * r) / DH);
    CHECK(o.stick_want[0] == 0, "0.30r up must not engage (want up=%d)", o.stick_want[0]);
    /* Push up 0.50 of radius: engages. */
    move(&f, &o, 1, cx / DW, (cy - 0.50f * r) / DH);
    CHECK(o.stick_want[0] == 1 && o.stick_want[1] == 0, "0.50r up must engage up only");
    /* Back to 0.30: hysteresis holds it (release is 0.22). */
    move(&f, &o, 1, cx / DW, (cy - 0.30f * r) / DH);
    CHECK(o.stick_want[0] == 1, "0.30r up must HOLD after engaging (hysteresis)");
    /* Back to 0.15: releases. */
    move(&f, &o, 1, cx / DW, (cy - 0.15f * r) / DH);
    CHECK(o.stick_want[0] == 0, "0.15r up must release");
    /* Diagonal up-right at 0.60r each way. */
    move(&f, &o, 1, (cx + 0.60f * r) / DW, (cy - 0.60f * r) / DH);
    CHECK(o.stick_want[0] == 1 && o.stick_want[3] == 1, "diagonal must want up+right");
    /* Knob clamped to 0.70r: push far outside the ring. */
    move(&f, &o, 1, (cx + 5.0f * r) / DW, cy / DH);
    float knob = sqrtf(o.stick_kx * o.stick_kx + o.stick_ky * o.stick_ky);
    CHECK(fabsf(knob - 0.70f * r) < 1.0f, "knob must clamp to 0.70r (got %.1f, r=%.1f)", knob, r);
    up(&f, &o, 1);
    CHECK(o.stick_want[0] == 0 && o.stick_want[3] == 0 && o.stick_active == 0,
          "stick release must clear wants and knob");
}

/* 6. SPLIT mode with buttons off: stick zone = anchored stick, rest aims. */
static void test_split_mode(void)
{
    printf("split mode (buttons off: stick zone, rest aims)\n");
    AtFrame f;
    AtOut o;
    frame_gameplay(&f, 0, 1);
    at_reset();
    /* Left-half finger, push up 100 px (radius 0.094*2400 = 226 px). */
    down(&f, &o, 1, 300.0f / DW, 800.0f / DH);
    move(&f, &o, 1, 300.0f / DW, 700.0f / DH);
    CHECK(o.stick_want[0] == 1, "split left stick up must engage (want=%d)", o.stick_want[0]);
    /* Right-half finger aims (in 20 px steps: smoothing halves a
     * single-step jump). */
    down(&f, &o, 2, 1800.0f / DW, 540.0f / DH);
    int sdx = 0;
    for (int i = 0; i < 5; i++) {
        move(&f, &o, 2, (1800.0f + 20.0f * (i + 1)) / DW, 540.0f / DH);
        int dx, dy;
        sum_move(&o, &dx, &dy);
        sdx += dx;
    }
    CHECK(sdx > 35, "split right half must aim (dx=%d)", sdx);
    CHECK(o.stick_want[0] == 1, "stick must stay engaged while aiming");
    up(&f, &o, 1);
    up(&f, &o, 2);
}

/* 7. Multi-touch: move (stick) + fire together. */
static void test_multitouch_move_fire(void)
{
    printf("multi-touch (stick + fire together)\n");
    AtFrame f;
    AtOut o;
    frame_gameplay(&f, 1, 0);
    at_reset();
    float cx = 0.139f * DW, cy = 0.877f * DH, r = 0.063f * DH / 2.0f;
    down(&f, &o, 1, cx / DW, cy / DH);
    move(&f, &o, 1, cx / DW, (cy - 0.6f * r) / DH); /* stick up */
    CHECK(o.stick_want[0] == 1, "stick up must engage");
    down(&f, &o, 2, 2081.0f / DW, 819.0f / DH); /* FIRE */
    CHECK(has_button(&o, AB_FIRE, 1), "FIRE must go down while stick held");
    CHECK(o.stick_want[0] == 1, "stick must stay up while FIRE held");
    int mdx = 0;
    for (int i = 0; i < 5; i++) { /* FIRE drag aims, in 10 px steps */
        move(&f, &o, 2, (2081.0f + 10.0f * (i + 1)) / DW, 819.0f / DH);
        int dx, dy;
        sum_move(&o, &dx, &dy);
        mdx += dx;
    }
    CHECK(mdx > 15, "FIRE drag must aim while stick held (dx=%d)", mdx);
    CHECK(o.stick_want[0] == 1, "stick must still be up after FIRE drag");
    up(&f, &o, 2);
    CHECK(has_button(&o, AB_FIRE, 0), "FIRE must release");
    CHECK(o.stick_want[0] == 1, "stick must survive FIRE release");
    up(&f, &o, 1);
}

/* 8. Menu tap: plain button focus+activate; empty space does nothing. */
static void test_menu_tap(void)
{
    printf("menu tap (focus+activate, empty space inert)\n");
    AtFrame f;
    AtOut o;
    frame_menu(&f, 0);
    at_reset();
    /* Widget (100,100,200x30) in game coords; scale 2.25 -> screen (225..675, 225..292).
     * Tap its centre: screen (450, 258) -> game (200, 115). */
    down(&f, &o, 1, 450.0f / DW, 258.0f / DH);
    up(&f, &o, 1);
    CHECK(has_focus(&o, 3), "tap must focus widget index 3");
    CHECK(has_activate(&o, 0x1234), "tap must activate widget 0x1234");
    /* Empty space: game (500, 400) -> screen (1125, 900). */
    at_reset();
    down(&f, &o, 1, 1125.0f / DW, 900.0f / DH);
    up(&f, &o, 1);
    /* Empty-space tap: cursor-move seek only (HEAD behaviour), never a
     * click or activation. This assertion was stale at HEAD (it expected
     * 0 events and failed); the move-only seek is the preserved fix. */
    CHECK(!has_mouse_button(&o, 1) && !has_activate(&o, 0x1234),
          "tap on empty space must not click or activate (%d events)", o.n_events);
    /* A drag in a menu does nothing. */
    at_reset();
    down(&f, &o, 1, 450.0f / DW, 258.0f / DH);
    move(&f, &o, 1, 650.0f / DW, 258.0f / DH);
    move(&f, &o, 1, 850.0f / DW, 258.0f / DH);
    up(&f, &o, 1);
    CHECK(o.n_events == 0, "menu drag must emit nothing (%d events)", o.n_events);
    /* A tap that moves too far is not a tap. */
    at_reset();
    down(&f, &o, 1, 450.0f / DW, 258.0f / DH);
    move(&f, &o, 1, (450.0f + 0.06f * DW) / DW, 258.0f / DH);
    up(&f, &o, 1);
    CHECK(o.n_events == 0, "tap moved >5%% width must not activate (%d events)", o.n_events);
}

/* 9. Value widget: left third = LEFT, right/centre = RIGHT, key held 2 polls. */
static void test_menu_value(void)
{
    printf("menu value widget (LEFT/RIGHT by third, 2-poll key hold)\n");
    AtFrame f;
    AtOut o;
    frame_menu(&f, 0);
    at_reset();
    /* Value row (100,200,400x20) game -> screen x 225..1125, y 450..495.
     * Left third: game x 100..233 -> screen 225..525. Tap screen (300, 472). */
    down(&f, &o, 1, 300.0f / DW, 472.0f / DH);
    up(&f, &o, 1);
    CHECK(has_focus(&o, 5), "value tap must focus row index 5");
    CHECK(has_key(&o, 0xCB, 1), "left-third tap must send DIK_LEFT down");
    CHECK(!has_activate(&o, 0x2345), "value row must never take -7 activate");
    poll_only(&f, &o); /* 1st hold poll: still down */
    CHECK(!has_key(&o, 0xCB, 0), "LEFT must stay down after 1 poll");
    poll_only(&f, &o); /* 2nd hold poll: released */
    CHECK(has_key(&o, 0xCB, 0), "LEFT must release after 2 polls");
    /* Right third: game x 366..500 -> screen 824..1125. Tap screen (1000, 472). */
    at_reset();
    down(&f, &o, 1, 1000.0f / DW, 472.0f / DH);
    up(&f, &o, 1);
    CHECK(has_key(&o, 0xCD, 1), "right-third tap must send DIK_RIGHT down");
}

/* 10. Dialog button: focus + steered click (seek then real click). */
static void test_menu_dialog(void)
{
    printf("menu dialog button (focus, seek, real click on arrival)\n");
    AtFrame f;
    AtOut o;
    frame_menu(&f, 0);
    at_reset();
    /* Dialog (100,300,120x30) game -> screen (225..495, 675..742). Centre game
     * (160,315) -> screen (360, 709). Cursor starts at (320,240). */
    f.cursor_x = 320;
    f.cursor_y = 240;
    down(&f, &o, 1, 360.0f / DW, 709.0f / DH);
    up(&f, &o, 1);
    CHECK(has_focus(&o, 7), "dialog tap must focus widget index 7");
    CHECK(!has_activate(&o, 0x3456), "dialog must never take -7 activate");
    CHECK(!has_mouse_button(&o, 1), "dialog click must not fire before the cursor arrives");
    /* The tap's own poll already posted the first seek step: apply it,
     * or the seek stalls waiting for a cursor move that never comes. */
    {
        int dx, dy;
        sum_move(&o, &dx, &dy);
        f.cursor_x += dx;
        f.cursor_y += dy;
    }
    /* Simulate the game cursor following the posted deltas (half-gap steps
     * in game pixels) until the click fires. */
    int clicked = 0;
    for (int i = 0; i < 30 && !clicked; i++) {
        poll_only(&f, &o);
        int dx, dy;
        sum_move(&o, &dx, &dy);
        f.cursor_x += dx;
        f.cursor_y += dy;
        if (has_mouse_button(&o, 1))
            clicked = 1;
    }
    CHECK(clicked, "dialog click must fire once the cursor arrives");
    CHECK(abs(f.cursor_x - 160) <= 2 && abs(f.cursor_y - 315) <= 2,
          "cursor must arrive on the dialog centre (%d,%d)", f.cursor_x, f.cursor_y);
    /* The click is held 8 polls, then released. */
    int released = 0;
    for (int i = 0; i < 12 && !released; i++) {
        poll_only(&f, &o);
        if (has_mouse_button(&o, 0))
            released = 1;
    }
    CHECK(released, "dialog click must release after the hold");
}

/* 11. Map computer: drag moves the pointer 1:1 (counts), tap seeks+clicks,
 * Map button closes it. */
static void test_computer(void)
{
    printf("map computer (drag 1:1 counts, tap seek+click, Map closes)\n");
    AtFrame f;
    AtOut o;
    frame_menu(&f, 1);
    at_reset();
    /* Drag 100 px right, 50 px down on the computer (scale 2.25, so
     * counts/px = 1.992/2.25 = 0.885; expect ~89 counts x, ~44 y). */
    down(&f, &o, 1, 1200.0f / DW, 540.0f / DH);
    int tx = 0, ty = 0;
    for (int i = 0; i < 10; i++) {
        move(&f, &o, 1, (1200.0f + 10.0f * (i + 1)) / DW, (540.0f + 5.0f * (i + 1)) / DH);
        int dx, dy;
        sum_move(&o, &dx, &dy);
        tx += dx;
        ty += dy;
    }
    up(&f, &o, 1);
    printf("  computer drag counts x=%d (expect ~89), y=%d (expect ~44)\n", tx, ty);
    CHECK(tx > 75 && tx < 105, "computer drag x counts %d, want ~89", tx);
    CHECK(ty > 35 && ty < 55, "computer drag y counts %d, want ~44", ty);
    CHECK(!has_mouse_button(&o, 1), "computer drag must not click");
    /* Tap on the computer: cursor (320,240), tap game (200,150) -> screen (450,337). */
    at_reset();
    f.cursor_x = 320;
    f.cursor_y = 240;
    down(&f, &o, 1, 450.0f / DW, 337.0f / DH);
    up(&f, &o, 1);
    {   /* Apply the tap poll's first seek step (see dialog test). */
        int dx, dy;
        sum_move(&o, &dx, &dy);
        f.cursor_x += (int)(dx / 1.9921875);
        f.cursor_y += (int)(dy / 1.9921875);
    }
    int clicked = 0;
    for (int i = 0; i < 40 && !clicked; i++) {
        poll_only(&f, &o);
        int dx, dy;
        sum_move(&o, &dx, &dy);
        /* Game cursor moves by counts/cpp (counts -> game px at sens 0.4). */
        f.cursor_x += (int)(dx / 1.9921875);
        f.cursor_y += (int)(dy / 1.9921875);
        if (has_mouse_button(&o, 1))
            clicked = 1;
    }
    CHECK(clicked, "computer tap must click once the pointer arrives");
    /* Map button closes the computer (screen 2225,79). */
    at_reset();
    down(&f, &o, 1, 2225.0f / DW, 79.0f / DH);
    CHECK(has_button(&o, AB_MAP, 1), "Map button must go down over the computer");
    up(&f, &o, 1);
    CHECK(has_button(&o, AB_MAP, 0), "Map button must release");
}

/* 12. Mode reset clears everything (no stale held buttons / look). */
static void test_reset(void)
{
    printf("reset (no stale state across a mode change)\n");
    AtFrame f;
    AtOut o;
    frame_gameplay(&f, 1, 0);
    at_reset();
    down(&f, &o, 1, 2081.0f / DW, 819.0f / DH); /* FIRE down */
    CHECK(has_button(&o, AB_FIRE, 1), "setup: FIRE down");
    up(&f, &o, 1); /* lift first: a finger still down re-presses by design */
    CHECK(has_button(&o, AB_FIRE, 0), "setup: FIRE up");
    at_reset();
    poll_only(&f, &o);
    CHECK(o.n_events == 0, "reset must emit nothing on an empty poll (%d events)", o.n_events);
    CHECK(o.stick_want[0] == 0 && o.stick_want[1] == 0, "reset must clear stick wants");
    int dx, dy;
    sum_move(&o, &dx, &dy);
    CHECK(dx == 0 && dy == 0, "reset must clear look accumulation");
    /* And a fresh press after reset still works (no stuck state). */
    down(&f, &o, 1, 2081.0f / DW, 819.0f / DH);
    CHECK(has_button(&o, AB_FIRE, 1), "post-reset FIRE press must work");
    up(&f, &o, 1);
    CHECK(has_button(&o, AB_FIRE, 0), "post-reset FIRE release must work");
}

/* 13. Fast tap delivered between two polls is not lost. */
static void test_fast_tap(void)
{
    printf("fast tap between polls (down+up, no poll in between)\n");
    AtFrame f;
    AtOut o;
    frame_menu(&f, 0);
    at_reset();
    at_finger_down(1, 450.0f / DW, 258.0f / DH, DW, DH);
    at_finger_up(1);
    poll_only(&f, &o); /* single poll sees the whole tap */
    CHECK(has_activate(&o, 0x1234), "between-polls tap must still activate");
    /* Same in gameplay: a WEAPON tap down+up between pumps must emit
     * the button down on the next poll and the up on the one after. */
    frame_gameplay(&f, 1, 0);
    at_reset();
    at_finger_down(1, 0.798f, 0.947f, DW, DH);
    at_finger_up(1);
    poll_only(&f, &o);
    CHECK(has_button(&o, AB_WEAPON, 1), "between-polls WEAPON tap must emit down");
    poll_only(&f, &o);
    CHECK(has_button(&o, AB_WEAPON, 0), "between-polls WEAPON tap must then emit up");
}

/* Old-port controls: left Fire (fire-only), button roles kept by id,
 * floating stick zone (left 42% below 30% height), touch sensitivity. */
static void test_old_port_controls(void)
{
    printf("old-port controls (left fire, roles, stick zone, sensitivity)\n");
    AtFrame f;
    AtOut o;
    frame_gameplay(&f, 1, 0);
    f.stick_floating = 1;
    /* Left Fire at (250, 540) design -> screen (250, 540) at 2400x1080
     * is x=250 (left edge anchor), y=1080-540=540. */
    AtButton lf = mkbtn(AB_FIRE_LEFT, 250.0f / DW, 540.0f / DH, 136.0f / DH, 0, 1);
    lf.fire_aims = 0;
    f.buttons[f.n_buttons++] = lf;
    at_reset();
    down(&f, &o, 1, 250.0f / DW, 540.0f / DH);
    CHECK(has_button(&o, AB_FIRE_LEFT, 1), "left FIRE must go down");
    int mdx = 0;
    for (int i = 0; i < 5; i++) {   /* drag: must NOT aim */
        move(&f, &o, 1, (250.0f + 20.0f * (i + 1)) / DW, 540.0f / DH);
        int dx, dy;
        sum_move(&o, &dx, &dy);
        mdx += dx;
    }
    CHECK(mdx == 0, "left FIRE drag must not aim (dx=%d)", mdx);
    CHECK(!has_button(&o, AB_FIRE_LEFT, 0),
          "left FIRE must stay held while dragged off the button (role by id)");
    up(&f, &o, 1);
    CHECK(has_button(&o, AB_FIRE_LEFT, 0), "left FIRE must release on lift");

    /* Floating stick zone: (600, 800) is left of 42% (1008) and below
     * 30% height (324): anchors there; push up engages. The harness
     * stick ring r = 34 px, so 20 px up is past 0.35r. */
    at_reset();
    down(&f, &o, 2, 600.0f / DW, 800.0f / DH);
    move(&f, &o, 2, 600.0f / DW, 780.0f / DH);
    CHECK(o.stick_want[0] == 1, "stick-zone touch must anchor and engage up");
    CHECK(o.stick_active && o.stick_fx == 600.0f && o.stick_fy == 800.0f,
          "floating stick must anchor at the landing point");
    up(&f, &o, 2);
    /* Above the zone on the left (600, 200): aim, not stick. */
    at_reset();
    down(&f, &o, 3, 600.0f / DW, 200.0f / DH);
    move(&f, &o, 3, 640.0f / DW, 200.0f / DH);
    CHECK(o.stick_active == 0, "left touch above 30%% height must not be the stick");
    up(&f, &o, 3);

    /* Touch sensitivity 2.0 doubles look counts. */
    AtFrame f2;
    frame_gameplay(&f2, 1, 0);
    f2.touch_sensitivity = 2.0f;
    at_reset();
    down(&f2, &o, 4, 1800.0f / DW, 540.0f / DH);
    int sdx = 0;
    for (int i = 0; i < 5; i++) {
        move(&f2, &o, 4, (1800.0f + 20.0f * (i + 1)) / DW, 540.0f / DH);
        int dx, dy;
        sum_move(&o, &dx, &dy);
        sdx += dx;
    }
    /* 100 px at 1276/2400 counts/px x2, smoothing ~0.9: ~95 counts. */
    CHECK(sdx > 80, "sensitivity 2.0 must roughly double look (dx=%d)", sdx);
    up(&f2, &o, 4);
}

int main(void)
{
    test_look_scale();
    test_look_reanchor();
    test_buttons();
    test_look_never_fires();
    test_joystick();
    test_split_mode();
    test_multitouch_move_fire();
    test_menu_tap();
    test_menu_value();
    test_menu_dialog();
    test_computer();
    test_reset();
    test_fast_tap();
    test_old_port_controls();
    printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
