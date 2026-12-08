/* Customise Controls (see shim/include/android_customize.h).
 *
 * Pure touch-layer state: it reads the finger table (at_touch_report) and
 * owns the layout overrides, nothing else. It never drives a game action, so
 * the normal button path (at_poll / android_button_set) is untouched while
 * customising -- front_touch() simply does not run it.
 *
 * Gestures, all inside customise mode only:
 *   - finger down on a button grabs it; moving the finger drags the button's
 *     centre with it (the grab offset is kept, so the button does not jump
 *     under the finger); the centre is clamped so the whole button stays on
 *     screen. Lifting drops it.
 *   - a second finger landing on the grabbed button starts a pinch: the
 *     button's diameter follows the finger spacing (position frozen while
 *     pinching). Text buttons ("Map") have no diameter and do not resize.
 *   - a tap -- down and up with at most 12 px of movement -- on the MENU
 *     (hamburger) button saves the layout and leaves customise mode. BACK /
 *     Escape does the same (platform_android.c intercepts it).
 *
 * One grab at a time; a finger that was already down when the mode opened is
 * ignored until it lifts. */
#if defined(__ANDROID__)
#include "android_customize.h"

#include "android_settings.h"
#include "android_touch.h"
#include "runtime.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CUST_MAX_BUTTONS 20     /* matches BUTTONS_MAX / AT_MAX_BUTTONS */
#define CUST_D_MIN 0.03f       /* pinch clamp: diameter, fraction of drawable height */
#define CUST_D_MAX 0.30f
#define CUST_TAP_MOVE_PX 12    /* down+up within this is a tap (Done on MENU) */
#define CUST_PINCH_PAD_FRAC 0.5f   /* 2nd finger must land within the grabbed rect +50% */

/* ---- saved overrides (fractions; d = diameter fraction, 0 = text-sized) ---- */

static float ov_cx[CUST_MAX_BUTTONS], ov_cy[CUST_MAX_BUTTONS], ov_d[CUST_MAX_BUTTONS], ov_alpha[CUST_MAX_BUTTONS];
static uint8_t ov_has[CUST_MAX_BUTTONS];
static int ov_loaded;

/* ---- mode state ---- */

static int active;
static int grabbed = -1;               /* button being dragged, -1 = none */
static int64_t grab_finger = -1;
static float grab_off_x, grab_off_y;   /* finger minus button centre at grab, px */
static int grab_moved;                 /* the grab finger moved past the tap threshold */
static int grab_down_x, grab_down_y;

static int pinching;
static int64_t pinch_finger = -1;
static float pinch_d0, pinch_dist0;    /* diameter and finger spacing at pinch start */

/* Fingers already down when the mode opened: ignored until they lift. */
static int64_t ignored[AT_MAX_FINGERS];
static int n_ignored;

void android_customize_load(void)
{
    if (ov_loaded)
        return;
    ov_loaded = 1;
    for (int i = 0; i < CUST_MAX_BUTTONS; i++)
        ov_alpha[i] = 1.0f;
    const char *path = android_controls_path();
    if (!path)
        return;
    FILE *f = fopen(path, "r");
    if (!f) {
        rt_log("customise: no %s (defaults apply)", path);
        return;
    }
    char line[128];
    int n = 0, bad = 0;
    while (fgets(line, sizeof(line), f)) {
        /* Comment and blank lines fail the sscanf and are skipped. */
        char name[32];
        float cx, cy, d, alpha = 1.0f;
        int m = sscanf(line, "%31s %f %f %f %f", name, &cx, &cy, &d, &alpha);
        if (m < 4)
            continue;
        int id = android_button_id_by_name(name);
        if (id < 0 || id >= CUST_MAX_BUTTONS) {
            bad++;
            continue;
        }
        /* NaN fails every comparison below, so it is rejected here too. */
        if (!(cx >= 0.0f && cx <= 1.0f && cy >= 0.0f && cy <= 1.0f &&
              d >= 0.0f && d <= CUST_D_MAX)) {
            bad++;
            continue;
        }
        if (alpha < 0.10f) alpha = 0.10f;
        if (alpha > 1.00f) alpha = 1.00f;
        ov_cx[id] = cx;
        ov_cy[id] = cy;
        ov_d[id] = d;
        ov_alpha[id] = alpha;
        ov_has[id] = 1;
        n++;
    }
    fclose(f);
    rt_log("customise: read %d button overrides from %s (%d bad lines)", n, path, bad);
}

/* Write the whole layout (defaults for buttons with no override), so the file
 * is always a complete, hand-editable record. */
static void save(void)
{
    const char *path = android_controls_path();
    if (!path) {
        rt_log("customise: no storage path, layout not saved");
        return;
    }
    FILE *f = fopen(path, "w");
    if (!f) {
        rt_log("customise: cannot write %s", path);
        return;
    }
    fputs("# Custom touch-button layout: NAME cx cy d alpha\n"
          "# cx/cy are centre fractions of drawable width/height; d is the diameter\n"
          "# as a fraction of drawable height (0 = text-sized, e.g. Map).\n", f);
    int n = android_button_count();
    for (int i = 0; i < n && i < CUST_MAX_BUTTONS; i++) {
        const char *name = android_button_name(i);
        if (!name)
            continue;   /* unnamed (AB_SKIP until its name lands): not persisted */
        float cx, cy, d, alpha = 1.0f;
        if (ov_has[i]) {
            cx = ov_cx[i];
            cy = ov_cy[i];
            d = ov_d[i];
            alpha = ov_alpha[i];
        } else {
            android_button_default(i, &cx, &cy, &d);
        }
        fprintf(f, "%s %.4f %.4f %.4f %.2f\n", name, cx, cy, d, alpha);
    }
    fclose(f);
    rt_log("customise: layout saved to %s", path);
}

int android_customize_active(void)
{
    return active;
}

void android_customize_open(void)
{
    TouchReport t;
    at_touch_report(&t);
    n_ignored = 0;
    for (int i = 0; i < t.n && n_ignored < AT_MAX_FINGERS; i++)
        if (!t.r[i].released)
            ignored[n_ignored++] = t.r[i].id;
    grabbed = -1;
    grab_finger = -1;
    pinching = 0;
    pinch_finger = -1;
    active = 1;
    rt_log("customise: open (%d fingers already down, ignored)", n_ignored);
}

void android_customize_close(int save_now)
{
    if (!active)
        return;
    if (save_now)
        save();
    active = 0;
    grabbed = -1;
    grab_finger = -1;
    pinching = 0;
    pinch_finger = -1;
    rt_log("customise: close (%s)", save_now ? "saved" : "discarded");
}

void android_customize_reset(void)
{
    memset(ov_has, 0, sizeof(ov_has));
    for (int i = 0; i < CUST_MAX_BUTTONS; i++)
        ov_alpha[i] = 1.0f;
    grabbed = -1;
    grab_finger = -1;
    pinching = 0;
    pinch_finger = -1;
    const char *path = android_controls_path();
    if (path)
        remove(path);
    rt_log("customise: layout reset to defaults");
}

int android_customize_override(int id, float *cx, float *cy, float *d, float *alpha)
{
    if (id < 0 || id >= CUST_MAX_BUTTONS || !ov_has[id]) {
        if (alpha)
            *alpha = 1.0f;
        return 0;
    }
    if (cx)
        *cx = ov_cx[id];
    if (cy)
        *cy = ov_cy[id];
    if (d)
        *d = ov_d[id];
    if (alpha)
        *alpha = ov_alpha[id] > 0.0f ? ov_alpha[id] : 1.0f;
    return 1;
}

void android_customize_set_alpha(int id, float alpha)
{
    if (id < 0 || id >= CUST_MAX_BUTTONS)
        return;
    if (!ov_has[id]) {
        float dcx, dcy, dd;
        android_button_default(id, &dcx, &dcy, &dd);
        ov_cx[id] = dcx;
        ov_cy[id] = dcy;
        ov_d[id] = dd;
    }
    if (alpha < 0.10f) alpha = 0.10f;
    if (alpha > 1.00f) alpha = 1.00f;
    ov_alpha[id] = alpha;
    ov_has[id] = 1;
}

int android_customize_is_grabbed(int id)
{
    return active && id == grabbed;
}

/* ---- gesture helpers ---- */

static const AtFingerRec *find_finger(const TouchReport *t, int64_t id)
{
    for (int i = 0; i < t->n; i++)
        if (t->r[i].id == id)
            return &t->r[i];
    return NULL;
}

static int is_ignored(int64_t id)
{
    for (int i = 0; i < n_ignored; i++)
        if (ignored[i] == id)
            return 1;
    return 0;
}

static void forget_ignored(int64_t id)
{
    for (int i = 0; i < n_ignored; i++)
        if (ignored[i] == id) {
            ignored[i] = ignored[--n_ignored];
            return;
        }
}

/* Clamp a centre so the whole rect stays on screen. */
static void clamp_centre(float *cx, float *cy, float w, float h, int dw, int dh)
{
    float hx = w * 0.5f, hy = h * 0.5f;
    if (hx * 2.0f > (float)dw)
        hx = (float)dw * 0.5f;
    if (hy * 2.0f > (float)dh)
        hy = (float)dh * 0.5f;
    if (*cx < hx)
        *cx = hx;
    if (*cx > (float)dw - hx)
        *cx = (float)dw - hx;
    if (*cy < hy)
        *cy = hy;
    if (*cy > (float)dh - hy)
        *cy = (float)dh - hy;
}

/* Record a centre for a button, keeping its current diameter (override or
 * default) so a drag never resets a pinch. */
static void store_centre(int id, float cx, float cy)
{
    if (!ov_has[id]) {
        float dcx, dcy, dd;
        android_button_default(id, &dcx, &dcy, &dd);
        ov_d[id] = dd;
    }
    ov_cx[id] = cx;
    ov_cy[id] = cy;
    ov_has[id] = 1;
}

void android_customize_poll(int dw, int dh)
{
    if (!active || dw <= 0 || dh <= 0)
        return;
    TouchReport t;
    at_touch_report(&t);

    /* Retire ignored fingers once they lift. */
    for (int i = 0; i < t.n; i++)
        if (t.r[i].released)
            forget_ignored(t.r[i].id);

    /* --- check top bar overlay buttons --- */
    float bar_y = (float)dh * 0.03f;
    float btn_w = (float)dh * 0.14f;
    float btn_h = (float)dh * 0.07f;
    float start_x = (float)dw * 0.5f - btn_w * 3.3f;
    float spacing = (float)dh * 0.02f;

    for (int i = 0; i < t.n; i++) {
        if (!t.r[i].released || is_ignored(t.r[i].id))
            continue;
        float fx = (float)t.r[i].x, fy = (float)t.r[i].y;
        if (fy >= bar_y && fy <= bar_y + btn_h) {
            for (int k = 0; k < 6; k++) {
                float bx0 = start_x + (float)k * (btn_w + spacing);
                float bx1 = bx0 + btn_w;
                if (fx >= bx0 && fx <= bx1) {
                    if (k == 0) { /* DONE */
                        android_customize_close(1);
                        return;
                    }
                    if (k == 1) { /* RESET */
                        android_customize_reset();
                        return;
                    }
                    if (k == 2) { /* SIZE- */
                        if (grabbed >= 0) {
                            float dcx, dcy, dd;
                            android_button_default(grabbed, &dcx, &dcy, &dd);
                            float cd = ov_has[grabbed] ? ov_d[grabbed] : dd;
                            ov_d[grabbed] = fmaxf(CUST_D_MIN, cd - 0.02f);
                            if (!ov_has[grabbed]) store_centre(grabbed, dcx, dcy);
                        } else {
                            for (int id = 0; id < CUST_MAX_BUTTONS; id++) {
                                float dcx, dcy, dd;
                                android_button_default(id, &dcx, &dcy, &dd);
                                float cd = ov_has[id] ? ov_d[id] : dd;
                                if (dd > 0.0f) {
                                    ov_d[id] = fmaxf(CUST_D_MIN, cd - 0.02f);
                                    if (!ov_has[id]) store_centre(id, dcx, dcy);
                                }
                            }
                        }
                    }
                    if (k == 3) { /* SIZE+ */
                        if (grabbed >= 0) {
                            float dcx, dcy, dd;
                            android_button_default(grabbed, &dcx, &dcy, &dd);
                            float cd = ov_has[grabbed] ? ov_d[grabbed] : dd;
                            ov_d[grabbed] = fminf(CUST_D_MAX, cd + 0.02f);
                            if (!ov_has[grabbed]) store_centre(grabbed, dcx, dcy);
                        } else {
                            for (int id = 0; id < CUST_MAX_BUTTONS; id++) {
                                float dcx, dcy, dd;
                                android_button_default(id, &dcx, &dcy, &dd);
                                float cd = ov_has[id] ? ov_d[id] : dd;
                                if (dd > 0.0f) {
                                    ov_d[id] = fminf(CUST_D_MAX, cd + 0.02f);
                                    if (!ov_has[id]) store_centre(id, dcx, dcy);
                                }
                            }
                        }
                    }
                    if (k == 4) { /* ALPHA- */
                        if (grabbed >= 0) {
                            float ca = ov_has[grabbed] ? ov_alpha[grabbed] : 1.0f;
                            android_customize_set_alpha(grabbed, ca - 0.15f);
                        } else {
                            for (int id = 0; id < CUST_MAX_BUTTONS; id++) {
                                float ca = ov_has[id] ? ov_alpha[id] : 1.0f;
                                android_customize_set_alpha(id, ca - 0.15f);
                            }
                        }
                    }
                    if (k == 5) { /* ALPHA+ */
                        if (grabbed >= 0) {
                            float ca = ov_has[grabbed] ? ov_alpha[grabbed] : 1.0f;
                            android_customize_set_alpha(grabbed, ca + 0.15f);
                        } else {
                            for (int id = 0; id < CUST_MAX_BUTTONS; id++) {
                                float ca = ov_has[id] ? ov_alpha[id] : 1.0f;
                                android_customize_set_alpha(id, ca - 0.15f);
                            }
                        }
                    }
                    return;
                }
            }
        }
    }

    /* --- pinch resize: the grabbed button's diameter follows the spacing --- */
    if (pinching) {
        const AtFingerRec *a = find_finger(&t, grab_finger);
        const AtFingerRec *b = find_finger(&t, pinch_finger);
        if (!a || a->released || !b || b->released) {
            pinching = 0;   /* keep the size reached; the grab continues below */
            pinch_finger = -1;
        } else {
            float dx = (float)(a->x - b->x), dy = (float)(a->y - b->y);
            float dist = sqrtf(dx * dx + dy * dy);
            if (pinch_dist0 > 1.0f && dist > 1.0f) {
                float dcx, dcy, dd;
                android_button_default(grabbed, &dcx, &dcy, &dd);
                if (dd > 0.0f) {   /* text buttons have no diameter: no resize */
                    float nd = pinch_d0 * dist / pinch_dist0;
                    if (nd < CUST_D_MIN)
                        nd = CUST_D_MIN;
                    if (nd > CUST_D_MAX)
                        nd = CUST_D_MAX;
                    if (!ov_has[grabbed])
                        store_centre(grabbed, dcx, dcy);
                    ov_d[grabbed] = nd;
                }
            }
            return;   /* position frozen while pinching */
        }
    }

    /* --- grabbed button follows its finger --- */
    if (grabbed >= 0) {
        const AtFingerRec *f = find_finger(&t, grab_finger);
        if (!f || f->released) {
            /* Finger lifted: a tap (no real move) on the MENU button is Done. */
            int done = 0;
            if (!grab_moved) {
                const char *name = android_button_name(grabbed);
                if (name && strcmp(name, "MENU") == 0)
                    done = 1;
            }
            grabbed = -1;
            grab_finger = -1;
            if (done)
                android_customize_close(1);
            return;
        }
        if (abs(f->x - grab_down_x) + abs(f->y - grab_down_y) > CUST_TAP_MOVE_PX)
            grab_moved = 1;
        /* A second finger landing on the grabbed button starts a pinch. */
        for (int i = 0; i < t.n; i++) {
            if (t.r[i].released || t.r[i].id == grab_finger || is_ignored(t.r[i].id))
                continue;
            float rx, ry, rw, rh;
            if (!android_button_rect(grabbed, &rx, &ry, &rw, &rh))
                continue;
            float padx = rw * CUST_PINCH_PAD_FRAC, pady = rh * CUST_PINCH_PAD_FRAC;
            if ((float)t.r[i].x >= rx - padx && (float)t.r[i].x <= rx + rw + padx &&
                (float)t.r[i].y >= ry - pady && (float)t.r[i].y <= ry + rh + pady) {
                float dcx, dcy, dd;
                android_button_default(grabbed, &dcx, &dcy, &dd);
                if (dd > 0.0f) {
                    float dx = (float)(f->x - t.r[i].x), dy = (float)(f->y - t.r[i].y);
                    float dist = sqrtf(dx * dx + dy * dy);
                    if (dist > 1.0f) {
                        pinching = 1;
                        pinch_finger = t.r[i].id;
                        pinch_dist0 = dist;
                        pinch_d0 = ov_has[grabbed] ? ov_d[grabbed] : dd;
                        return;
                    }
                }
            }
        }
        /* Drag: centre follows the finger, keeping the grab offset. */
        float rx, ry, rw, rh;
        if (android_button_rect(grabbed, &rx, &ry, &rw, &rh)) {
            float cx = (float)f->x - grab_off_x;
            float cy = (float)f->y - grab_off_y;
            clamp_centre(&cx, &cy, rw, rh, dw, dh);
            store_centre(grabbed, cx / (float)dw, cy / (float)dh);
        }
        return;
    }

    /* --- no grab: a fresh finger down on a button grabs it --- */
    for (int i = 0; i < t.n; i++) {
        if (t.r[i].released || is_ignored(t.r[i].id))
            continue;
        int best = -1;
        float best_d2 = 1e30f;
        int n = android_button_count();
        for (int id = 0; id < n && id < CUST_MAX_BUTTONS; id++) {
            float rx, ry, rw, rh;
            if (!android_button_rect(id, &rx, &ry, &rw, &rh))
                continue;
            /* Same 10% pad as the gameplay hit test (android_touch.c). */
            float padx = rw * 0.10f, pady = rh * 0.10f;
            if ((float)t.r[i].x < rx - padx || (float)t.r[i].x >= rx + rw + padx ||
                (float)t.r[i].y < ry - pady || (float)t.r[i].y >= ry + rh + pady)
                continue;
            float ccx = rx + rw * 0.5f, ccy = ry + rh * 0.5f;
            float dx = (float)t.r[i].x - ccx, dy = (float)t.r[i].y - ccy;
            float d2 = dx * dx + dy * dy;
            if (d2 < best_d2) {
                best_d2 = d2;
                best = id;
            }
        }
        if (best >= 0) {
            float rx, ry, rw, rh;
            android_button_rect(best, &rx, &ry, &rw, &rh);
            grabbed = best;
            grab_finger = t.r[i].id;
            grab_off_x = (float)t.r[i].x - (rx + rw * 0.5f);
            grab_off_y = (float)t.r[i].y - (ry + rh * 0.5f);
            grab_moved = 0;
            grab_down_x = t.r[i].x;
            grab_down_y = t.r[i].y;
            return;   /* one grab at a time */
        }
    }
}

#endif
