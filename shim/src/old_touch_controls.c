/* Old completed IGI 1 port touch controls: sole Android implementation.
 * See old_touch_controls.h. Layout/action/customiser logic is transferred
 * from the old project's design; no C# code is copied. */
#if defined(__ANDROID__)
#include "old_touch_controls.h"
#include <GL/gl.h>
#include "render_backend.h"

#include "platform.h"
#include "igi_controls.h"
#include "igi_fixes.h"
#include "pad_input.h"
#include "runtime.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define OTC_VERSION 2
/* 70 ms > 2 x 33.3 ms, so a tap still spans at least two 30 Hz guest
 * input samples at any phase (the old 100 ms guarantee), with 30 ms
 * less release tail. The press itself fires immediately either way. */
#define OTC_TAP_HOLD_MS 70u
#define OTC_DIK_ESCAPE 0x01u

typedef enum Anchor { A_BR, A_BL, A_BC, A_TR } Anchor;
typedef enum Drive { D_HOLD, D_TAP, D_TOGGLE, D_KEY, D_STICK } Drive;

typedef struct ElementDef {
    const char *config_name;  /* touch_layout.json element id */
    const char *label;        /* customiser label */
    const char *text;         /* in-play standard text, or NULL */
    int icon;
    Anchor anchor;
    float dx, dy;             /* centre offset, design units */
    float radius;             /* design units */
    Drive drive;
    IgiButtonAction action;
    int mouse_button;         /* Fire/Scope fallback, -1 = none */
    int aims;
} ElementDef;

/* Old-port layout order is also hit-test priority order. Corner row:
 * Menu, Map, Binoculars at right offsets 80 / 173.6 / 267.2, top 80.
 * Menu/Map are Ray's plain standard text instead of the old icon discs;
 * there is no Sprint, PrevWeapon, Talk or door button. */
static const ElementDef defs[OTC_COUNT] = {
    [OTC_FIRE_RIGHT] = { "FireRight", "FIRE / AIM", NULL, AND_ICON_BULLET,
                         A_BR, 300, 230, 80, D_HOLD, IGI_BUTTON_FIRE, 0, 1 },
    [OTC_SCOPE]      = { "Scope", "SCOPE", NULL, AND_ICON_OLD_SCOPE,
                         A_BR, 470, 400, 62, D_HOLD, IGI_BUTTON_AIM, 1, 0 },
    [OTC_RELOAD]     = { "Reload", "RELOAD", NULL, AND_ICON_OLD_RELOAD,
                         A_BR, 505, 190, 62, D_TAP, IGI_BUTTON_RELOAD, -1, 0 },
    [OTC_JUMP]       = { "Jump", "JUMP", NULL, AND_ICON_OLD_JUMP,
                         A_BR, 300, 430, 62, D_TAP, IGI_BUTTON_JUMP, -1, 0 },
    [OTC_CROUCH]     = { "Crouch", "CROUCH", NULL, AND_ICON_OLD_CROUCH,
                         A_BR, 110, 170, 50, D_TOGGLE, IGI_BUTTON_CROUCH, -1, 0 },
    [OTC_PEEK]       = { "Peek", "PEEK", NULL, AND_ICON_OLD_PEEK,
                         A_BR, 110, 315, 50, D_HOLD, IGI_BUTTON_PEEK, -1, 0 },
    [OTC_ZOOM_IN]    = { "ZoomIn", "ZOOM +", NULL, AND_ICON_OLD_PLUS,
                         A_BR, 110, 600, 36, D_HOLD, IGI_BUTTON_ZOOM_IN, -1, 0 },
    [OTC_ZOOM_OUT]   = { "ZoomOut", "ZOOM -", NULL, AND_ICON_OLD_MINUS,
                         A_BR, 110, 495, 36, D_HOLD, IGI_BUTTON_ZOOM_OUT, -1, 0 },
    [OTC_FIRE_LEFT]  = { "FireLeft", "FIRE (L)", NULL, AND_ICON_BULLET,
                         A_BL, 250, 540, 68, D_HOLD, IGI_BUTTON_FIRE, 0, 0 },
    [OTC_WEAPON]     = { "WeaponCard", "WEAPON", NULL, AND_ICON_OLD_WEAPON,
                         A_BC, 0, 90, 62, D_TAP, IGI_BUTTON_WEAPON, -1, 0 },
    [OTC_USE]        = { "Use", "ACTION", NULL, AND_ICON_OLD_USE,
                         A_BC, 0, 250, 50, D_HOLD, IGI_BUTTON_USE, -1, 0 },
    [OTC_MENU]       = { "Pause", "MENU", "Menu", AND_ICON_OLD_TEXT,
                         A_TR, 80, 80, 36, D_KEY, 0, -1, 0 },
    [OTC_MAP]        = { "Map", "MAP", "Map", AND_ICON_OLD_TEXT,
                         A_TR, 173.6f, 80, 36, D_TAP, IGI_BUTTON_MAP, -1, 0 },
    [OTC_BINOCULARS] = { "Binoculars", "BINOCS", NULL, AND_ICON_OLD_BINOCULARS,
                         A_TR, 267.2f, 80, 36, D_TAP, IGI_BUTTON_BINOCULARS, -1, 0 },
    [OTC_STICK]      = { "MovementStick", "JOYSTICK", NULL, AND_ICON_STICK,
                         A_BL, 250, 230, 120, D_STICK, 0, -1, 0 },
};

typedef struct ElementConfig {
    float norm_x, norm_y;   /* <=0 = default anchor */
    float scale;            /* effective clamp 0.5..2.0 */
    int hidden;
} ElementConfig;

static ElementConfig config[OTC_COUNT];
static float global_opacity = 0.75f;
static float touch_sensitivity = 1.0f;
static int in_use;
static int loaded;
static char layout_path[1100];
static int layout_from_file;

static uint8_t want[OTC_COUNT];
static uint8_t held[OTC_COUNT];
static uint8_t via_mouse[OTC_COUNT];
static uint8_t mouse_plus1[OTC_COUNT];
static uint8_t tap_pending[OTC_COUNT];
static uint32_t tap_deadline[OTC_COUNT];
static int action_hold[IGI_BUTTON_COUNT];
static int action_driver[IGI_BUTTON_COUNT];

static float clampf(float v, float lo, float hi)
{
    if (!(v >= lo))
        return lo;
    return v > hi ? hi : v;
}

static int element_by_config_name(const char *name)
{
    for (int i = 0; i < OTC_COUNT; i++)
        if (strcmp(name, defs[i].config_name) == 0)
            return i;
    return -1;
}

static void reset_config(void)
{
    for (int i = 0; i < OTC_COUNT; i++) {
        config[i].norm_x = 0.0f;
        config[i].norm_y = 0.0f;
        config[i].scale = 1.0f;
        config[i].hidden = 0;
    }
    global_opacity = 0.75f;
    touch_sensitivity = 1.0f;
}

static int file_exists(const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f)
        return 0;
    fclose(f);
    return 1;
}

void old_touch_init(const char *storage_root)
{
    if (loaded)
        return;
    loaded = 1;
    reset_config();
    for (int i = 0; i < IGI_BUTTON_COUNT; i++)
        action_driver[i] = -1;
    layout_path[0] = 0;
    layout_from_file = 0;
    int legacy_ignored = 0;
    if (storage_root && *storage_root) {
        char legacy[1100];
        snprintf(layout_path, sizeof(layout_path), "%s/touch_layout.json", storage_root);
        snprintf(legacy, sizeof(legacy), "%s/controls_layout.cfg", storage_root);
        legacy_ignored = file_exists(legacy);
        FILE *f = fopen(layout_path, "r");
        if (f) {
            char line[256];
            while (fgets(line, sizeof(line), f)) {
                char name[64];
                float a, b, c;
                if (sscanf(line, "Opacity:%f", &a) == 1) {
                    global_opacity = clampf(a, 0.2f, 1.0f);
                } else if (sscanf(line, "Sensitivity:%f", &a) == 1) {
                    touch_sensitivity = clampf(a, 0.2f, 3.0f);
                } else if (sscanf(line, "Hidden:%63[^:]:%f", name, &a) == 2) {
                    int id = element_by_config_name(name);
                    if (id >= 0)
                        config[id].hidden = a != 0.0f;
                } else if (sscanf(line, "%63[^:]:%f:%f:%f", name, &a, &b, &c) == 4) {
                    int id = element_by_config_name(name);
                    if (id >= 0 && a > 0.0f && a <= 1.0f && b > 0.0f && b <= 1.0f) {
                        config[id].norm_x = a;
                        config[id].norm_y = b;
                        config[id].scale = clampf(c, 0.5f, 2.0f);
                    }
                }
            }
            fclose(f);
            layout_from_file = 1;
        }
    }
    rt_log("controls: old-port touch controls v%d layout=%s opacity=%.2f sensitivity=%.2f legacy_controls_layout=%s",
           OTC_VERSION,
           layout_from_file ? layout_path : "defaults",
           (double)global_opacity, (double)touch_sensitivity,
           legacy_ignored ? "ignored" : "absent");
}

void old_touch_note_touch(void) { in_use = 1; }
int old_touch_in_use(void) { return in_use; }
float old_touch_opacity(void) { return global_opacity; }
float old_touch_sensitivity(void) { return touch_sensitivity; }

static void save_layout(void)
{
    if (!layout_path[0])
        return;
    FILE *f = fopen(layout_path, "w");
    if (!f) {
        rt_log("controls: cannot write %s", layout_path);
        return;
    }
    fprintf(f, "ControlsVersion:%d\n", OTC_VERSION);
    fprintf(f, "Opacity:%.2f\n", (double)global_opacity);
    fprintf(f, "Sensitivity:%.2f\n", (double)touch_sensitivity);
    for (int i = 0; i < OTC_COUNT; i++) {
        if (config[i].norm_x > 0.0f && config[i].norm_y > 0.0f)
            fprintf(f, "%s:%.4f:%.4f:%.2f\n", defs[i].config_name,
                    (double)config[i].norm_x, (double)config[i].norm_y,
                    (double)clampf(config[i].scale, 0.5f, 2.0f));
        if (config[i].hidden)
            fprintf(f, "Hidden:%s:1\n", defs[i].config_name);
    }
    fclose(f);
    layout_from_file = 1;
    rt_log("controls: old-port layout saved to %s", layout_path);
}

static float design_scale(int dh)
{
    return dh > 0 ? (float)dh / 1080.0f : 1.0f;
}

static void default_centre(int id, int dw, int dh, float *cx, float *cy)
{
    const ElementDef *d = &defs[id];
    float s = design_scale(dh);
    switch (d->anchor) {
    case A_BR: *cx = (float)dw - d->dx * s; *cy = (float)dh - d->dy * s; break;
    case A_BL: *cx = d->dx * s;             *cy = (float)dh - d->dy * s; break;
    case A_BC: *cx = (float)dw * 0.5f + d->dx * s; *cy = (float)dh - d->dy * s; break;
    case A_TR: default: *cx = (float)dw - d->dx * s; *cy = d->dy * s; break;
    }
}

static void element_spot(int id, int dw, int dh, OldTouchSpot *spot)
{
    const ElementDef *d = &defs[id];
    float s = design_scale(dh);
    float scale = clampf(config[id].scale, 0.5f, 2.0f);
    float cx, cy;
    if (config[id].norm_x > 0.0f && config[id].norm_y > 0.0f) {
        cx = config[id].norm_x * (float)dw;
        cy = config[id].norm_y * (float)dh;
    } else {
        default_centre(id, dw, dh, &cx, &cy);
    }
    memset(spot, 0, sizeof(*spot));
    spot->id = id;
    spot->cx = cx;
    spot->cy = cy;
    spot->radius = d->radius * s * scale;
    spot->text_only = d->text != NULL;
    spot->aims = d->aims;
    if (spot->text_only) {
        /* Standard-text hit box around the corner-row anchor. */
        spot->w = (id == OTC_MENU ? 118.0f : 96.0f) * s * scale;
        spot->h = 72.0f * s * scale;
    } else {
        spot->w = spot->h = spot->radius * 2.0f;
    }
    spot->x = cx - spot->w * 0.5f;
    spot->y = cy - spot->h * 0.5f;
    spot->visible = 1;
}

void old_touch_stick_rest(int dw, int dh, float *cx, float *cy, float *reach)
{
    OldTouchSpot spot;
    element_spot(OTC_STICK, dw, dh, &spot);
    if (cx) *cx = spot.cx;
    if (cy) *cy = spot.cy;
    if (reach) *reach = spot.radius;
}

int old_touch_layout(OldTouchMode mode, int dw, int dh,
                     int stick_active, float stick_ox, float stick_oy,
                     float stick_kx, float stick_ky,
                     OldTouchSpot *spots, int max_spots)
{
    (void)stick_kx; (void)stick_ky;
    if (!spots || max_spots <= 0 || dw <= 0 || dh <= 0)
        return 0;
    if (mode != OTC_MODE_PLAY && mode != OTC_MODE_COMPUTER &&
        mode != OTC_MODE_CUSTOMIZING)
        return 0;
    if (!in_use && mode != OTC_MODE_CUSTOMIZING)
        return 0;
    int n = 0;
    for (int id = 0; id < OTC_COUNT && n < max_spots; id++) {
        if (mode == OTC_MODE_COMPUTER && id != OTC_MAP)
            continue;
        if (mode == OTC_MODE_PLAY && config[id].hidden)
            continue;
        OldTouchSpot *spot = &spots[n];
        element_spot(id, dw, dh, spot);
        if (mode == OTC_MODE_COMPUTER) {
            /* Old computer Close anchor, carrying Ray's plain "Map" text. */
            float s = design_scale(dh);
            spot->cx = (float)dw - 90.0f * s;
            spot->cy = 90.0f * s;
            spot->x = spot->cx - spot->w * 0.5f;
            spot->y = spot->cy - spot->h * 0.5f;
        }
        if (id == OTC_STICK && stick_active) {
            spot->cx = stick_ox;
            spot->cy = stick_oy;
            spot->x = spot->cx - spot->w * 0.5f;
            spot->y = spot->cy - spot->h * 0.5f;
        }
        n++;
    }
    return n;
}

int old_touch_computer_map_hit(float nx, float ny, int dw, int dh)
{
    OldTouchSpot spots[1];
    int was_in_use = in_use;
    in_use = 1;
    int n = old_touch_layout(OTC_MODE_COMPUTER, dw, dh, 0, 0, 0, 0, 0, spots, 1);
    in_use = was_in_use;
    if (!n)
        return 0;
    float px = nx * (float)dw, py = ny * (float)dh;
    float padx = spots[0].w * 0.15f, pady = spots[0].h * 0.15f;
    return px >= spots[0].x - padx && px < spots[0].x + spots[0].w + padx &&
           py >= spots[0].y - pady && py < spots[0].y + spots[0].h + pady;
}

/* ---- action driving ---------------------------------------------------- */

static uint32_t fallback_bit(IgiButtonAction action)
{
    switch (action) {
    case IGI_BUTTON_WEAPON: return 0x00002000u;
    case IGI_BUTTON_BINOCULARS: return 0x00010000u;
    case IGI_BUTTON_PEEK: return 0x00008000u;
    case IGI_BUTTON_ZOOM_IN: return 0x00100000u;
    case IGI_BUTTON_ZOOM_OUT: return 0x00200000u;
    default: return 0;
    }
}

static void drive(int id, int down)
{
    const ElementDef *d = &defs[id];
    if (d->drive == D_STICK)
        return;
    if (d->drive == D_KEY) {
        pad_key(OTC_DIK_ESCAPE, down);
        return;
    }
    if (d->drive == D_HOLD) {
        if (down) {
            if (++action_hold[d->action] > 1)
                return;
            action_driver[d->action] = id;
        } else {
            if (action_hold[d->action] > 0 && --action_hold[d->action] > 0)
                return;
            int drv = action_driver[d->action];
            if (drv >= 0 && drv != id) {
                via_mouse[id] = via_mouse[drv];
                mouse_plus1[id] = mouse_plus1[drv];
                via_mouse[drv] = 0;
                mouse_plus1[drv] = 0;
            }
            action_driver[d->action] = -1;
        }
    }
    const char *name = igi_button_action_name(d->action);
    uint32_t bit = name ? igi_action_bit(name) : 0;
    if (!bit)
        bit = fallback_bit(d->action);
    if (down) {
        igi_controls_dump_once();
        int wheel = 0, mb = -1;
        via_mouse[id] = 0;
        mouse_plus1[id] = 0;
        if (bit && !igi_action_key(bit) &&
            igi_action_mouse_fallback(bit, &wheel, &mb)) {
            via_mouse[id] = 1;
            if (wheel)
                g_mouse.dz += wheel;
            else if (mb >= 0) {
                mouse_plus1[id] = (uint8_t)(mb + 1);
                pad_mouse_button(mb, 1);
            }
            return;
        }
        if (d->mouse_button >= 0 && (!bit || !igi_action_key(bit))) {
            via_mouse[id] = 1;
            mouse_plus1[id] = (uint8_t)(d->mouse_button + 1);
            pad_mouse_button(d->mouse_button, 1);
            return;
        }
        if (bit && !igi_action_key(bit))
            igi_action_press(bit, 1);
        else
            igi_button_action(d->action, 1);
    } else {
        if (via_mouse[id]) {
            if (mouse_plus1[id] > 0)
                pad_mouse_button((int)mouse_plus1[id] - 1, 0);
            mouse_plus1[id] = 0;
            via_mouse[id] = 0;
            return;
        }
        if (bit && !igi_action_key(bit))
            igi_action_press(bit, 0);
        else
            igi_button_action(d->action, 0);
    }
}

void old_touch_set(int id, int down, uint32_t now_ms)
{
    if (id < 0 || id >= OTC_COUNT)
        return;
    const ElementDef *d = &defs[id];
    int was_want = want[id];
    want[id] = down ? 1 : 0;
    if (d->drive == D_TOGGLE) {
        if (down && !was_want) {
            held[id] = (uint8_t)!held[id];
            drive(id, held[id]);
        }
        return;
    }
    if (d->drive == D_TAP || d->drive == D_KEY) {
        if (down && !was_want) {
            held[id] = 1;
            tap_pending[id] = 1;
            tap_deadline[id] = now_ms + OTC_TAP_HOLD_MS;
            drive(id, 1);
        }
        return;
    }
    if (d->drive == D_HOLD && down != held[id]) {
        held[id] = (uint8_t)down;
        drive(id, down);
    }
}

void old_touch_tick(uint32_t now_ms)
{
    for (int i = 0; i < OTC_COUNT; i++) {
        if (!tap_pending[i] || (int32_t)(now_ms - tap_deadline[i]) < 0)
            continue;
        tap_pending[i] = 0;
        if (held[i]) {
            held[i] = 0;
            drive(i, 0);
        }
    }
}

void old_touch_release_all(void)
{
    for (int i = 0; i < OTC_COUNT; i++) {
        want[i] = 0;
        tap_pending[i] = 0;
        if (held[i]) {
            held[i] = 0;
            drive(i, 0);
        }
    }
    memset(action_hold, 0, sizeof(action_hold));
    for (int i = 0; i < IGI_BUTTON_COUNT; i++)
        action_driver[i] = -1;
}

/* ---- customiser -------------------------------------------------------- */

static int customizing;
static int selected = -1;
static int drag_element = -1;
static int64_t drag_finger = -1;
static float last_pinch_dist;
static int64_t ignored_fingers[AT_MAX_FINGERS];
static int n_ignored;
static int customizer_first_poll;

int old_touch_customizing(void) { return customizing; }

void old_touch_customizer_open(void)
{
    customizing = 1;
    in_use = 1;
    selected = -1;
    drag_element = -1;
    drag_finger = -1;
    last_pinch_dist = 0.0f;
    n_ignored = 0;
    customizer_first_poll = 1;
    old_touch_release_all();
    rt_log("controls: old-port customiser open");
}

void old_touch_customizer_close(int save)
{
    if (!customizing)
        return;
    if (save)
        save_layout();
    customizing = 0;
    customizer_first_poll = 0;
    drag_element = -1;
    drag_finger = -1;
    rt_log("controls: old-port customiser close (%s)", save ? "saved" : "discarded");
}

typedef struct ToolbarButton {
    float right;    /* distance from right edge to button's right side, du */
    float width;
    const char *label;
} ToolbarButton;

/* Old toolbar, with HIDE added to its left. Geometry uses the old
 * customiser scale: GlobalUiScale (1.2) x height/1080. */
static const ToolbarButton toolbar[] = {
    { 1030, 180, "HIDE" },
    { 840, 180, NULL },          /* OPACITY: NN% */
    { 650, 100, "SIZE -" },
    { 540, 100, "SIZE +" },
    { 430, 190, "RESET" },
    { 230, 220, "SAVE & EXIT" },
};
#define TOOLBAR_N ((int)(sizeof(toolbar) / sizeof(toolbar[0])))

static float custom_scale(int dh)
{
    return 1.2f * design_scale(dh);
}

static void toolbar_rect(int k, int dw, int dh, float *x, float *y, float *w, float *h)
{
    float s = custom_scale(dh);
    *w = toolbar[k].width * s;
    *h = 60.0f * s;
    *x = (float)dw - toolbar[k].right * s;
    *y = 10.0f * s;
}

static int finger_ignored(int64_t id)
{
    for (int i = 0; i < n_ignored; i++)
        if (ignored_fingers[i] == id)
            return 1;
    return 0;
}

static void ensure_config_pos(int id, int dw, int dh)
{
    if (config[id].norm_x <= 0.0f || config[id].norm_y <= 0.0f) {
        float cx, cy;
        default_centre(id, dw, dh, &cx, &cy);
        config[id].norm_x = dw > 0 ? cx / (float)dw : 0.5f;
        config[id].norm_y = dh > 0 ? cy / (float)dh : 0.5f;
    }
}

void old_touch_reset_layout(void)
{
    reset_config();
    selected = -1;
    drag_element = -1;
    drag_finger = -1;
    if (layout_path[0])
        remove(layout_path);
    layout_from_file = 0;
    rt_log("controls: old-port layout reset to defaults");
}

void old_touch_customizer_poll(const TouchReport *report, int dw, int dh)
{
    if (!customizing || !report || dw <= 0 || dh <= 0)
        return;
    /* Fingers already down on the first customiser poll are ignored. */
    if (customizer_first_poll) {
        customizer_first_poll = 0;
        n_ignored = 0;
        for (int i = 0; i < report->n && n_ignored < AT_MAX_FINGERS; i++)
            if (!report->r[i].ended)
                ignored_fingers[n_ignored++] = report->r[i].id;
    }
    for (int i = 0; i < report->n; i++) {
        if (!report->r[i].ended)
            continue;
        for (int j = 0; j < n_ignored; j++)
            if (ignored_fingers[j] == report->r[i].id)
                ignored_fingers[j] = ignored_fingers[--n_ignored];
    }

    /* Pinch: first two live fingers scale selected/dragged/stick. */
    const AtFingerRec *live[2] = { NULL, NULL };
    int n_live = 0;
    for (int i = 0; i < report->n && n_live < 2; i++)
        if (!report->r[i].ended && !finger_ignored(report->r[i].id))
            live[n_live++] = &report->r[i];
    if (n_live == 2) {
        float dx = (float)(live[0]->x - live[1]->x);
        float dy = (float)(live[0]->y - live[1]->y);
        float dist = sqrtf(dx * dx + dy * dy);
        if (last_pinch_dist > 1.0f && dist > 1.0f) {
            float ratio = dist / last_pinch_dist;
            if (ratio < 0.995f || ratio > 1.005f) {
                int target = selected >= 0 ? selected
                             : drag_element >= 0 ? drag_element : OTC_STICK;
                ensure_config_pos(target, dw, dh);
                config[target].scale = clampf(config[target].scale * ratio, 0.4f, 2.5f);
            }
        }
        last_pinch_dist = dist;
        return;
    }
    last_pinch_dist = 0.0f;

    /* Toolbar and element selection/dragging fire on finger-began. */
    for (int i = 0; i < report->n; i++) {
        const AtFingerRec *f = &report->r[i];
        if (!f->began || f->ended || finger_ignored(f->id))
            continue;
        int handled = 0;
        for (int k = 0; k < TOOLBAR_N; k++) {
            float x, y, w, h;
            toolbar_rect(k, dw, dh, &x, &y, &w, &h);
            if ((float)f->x < x || (float)f->x > x + w ||
                (float)f->y < y || (float)f->y > y + h)
                continue;
            int target = selected >= 0 ? selected : OTC_FIRE_RIGHT;
            switch (k) {
            case 0:
                ensure_config_pos(target, dw, dh);
                config[target].hidden = !config[target].hidden;
                break;
            case 1:
                global_opacity = global_opacity >= 0.90f ? 0.70f
                               : global_opacity >= 0.65f ? 0.45f
                               : global_opacity >= 0.40f ? 0.25f : 1.0f;
                break;
            case 2:
                ensure_config_pos(target, dw, dh);
                config[target].scale = clampf(config[target].scale - 0.1f, 0.5f, 2.0f);
                break;
            case 3:
                ensure_config_pos(target, dw, dh);
                config[target].scale = clampf(config[target].scale + 0.1f, 0.5f, 2.0f);
                break;
            case 4:
                old_touch_reset_layout();
                break;
            case 5:
                old_touch_customizer_close(1);
                return;
            }
            handled = 1;
            break;
        }
        if (handled)
            continue;
        OldTouchSpot spots[OTC_COUNT];
        int n = old_touch_layout(OTC_MODE_CUSTOMIZING, dw, dh, 0, 0, 0, 0, 0,
                                 spots, OTC_COUNT);
        for (int j = 0; j < n; j++) {
            OldTouchSpot *spot = &spots[j];
            int hit;
            if (spot->text_only) {
                hit = (float)f->x >= spot->x && (float)f->x <= spot->x + spot->w &&
                      (float)f->y >= spot->y && (float)f->y <= spot->y + spot->h;
            } else {
                float dx = (float)f->x - spot->cx, dy = (float)f->y - spot->cy;
                float reach = spot->radius * (spot->id == OTC_STICK ? 1.225f : 1.15f);
                hit = dx * dx + dy * dy <= reach * reach;
            }
            if (hit) {
                selected = spot->id;
                drag_element = spot->id;
                drag_finger = f->id;
                ensure_config_pos(drag_element, dw, dh);
                break;
            }
        }
    }

    /* Drag: centre snaps to the finger (old behaviour), clamped. */
    if (drag_element >= 0) {
        for (int i = 0; i < report->n; i++) {
            const AtFingerRec *f = &report->r[i];
            if (f->id != drag_finger)
                continue;
            if (f->ended) {
                drag_element = -1;
                drag_finger = -1;
            } else {
                config[drag_element].norm_x = clampf((float)f->x / (float)dw, 0.05f, 0.95f);
                config[drag_element].norm_y = clampf((float)f->y / (float)dh, 0.05f, 0.95f);
            }
            break;
        }
    }
}

/* ---- renderer command -------------------------------------------------- */

static OnscreenButton *next_cmd(ButtonsCmd *cmd)
{
    if (cmd->n >= BUTTONS_MAX)
        return NULL;
    OnscreenButton *b = &cmd->b[cmd->n++];
    memset(b, 0, sizeof(*b));
    b->style = 2;
    b->alpha = global_opacity;
    b->text_r = b->text_g = b->text_b = 255;
    return b;
}

static void set_text(OnscreenButton *b, const char *text, float size,
                     int align, int r, int g, int bl)
{
    strncpy(b->text, text, sizeof(b->text) - 1);
    b->text_size = size;
    b->text_align = (uint8_t)align;
    b->text_r = (uint8_t)r;
    b->text_g = (uint8_t)g;
    b->text_b = (uint8_t)bl;
}

int old_touch_build_cmd(OldTouchMode mode, int dw, int dh,
                        int stick_active, float stick_ox, float stick_oy,
                        float stick_kx, float stick_ky,
                        ButtonsCmd *cmd)
{
    if (!cmd || dw <= 0 || dh <= 0)
        return 0;
    memset(cmd, 0, sizeof(*cmd));
    float s = design_scale(dh);

    if (mode == OTC_MODE_CUSTOMIZING) {
        float cs = custom_scale(dh);
        OnscreenButton *dim = next_cmd(cmd);
        if (dim) {
            dim->icon = AND_ICON_OLD_PANEL;
            dim->x = 0; dim->y = 0; dim->w = (float)dw; dim->h = (float)dh;
            dim->alpha = 130.0f / 255.0f;
        }
        OnscreenButton *strip = next_cmd(cmd);
        if (strip) {
            strip->icon = AND_ICON_OLD_PANEL;
            strip->x = 0; strip->y = 0; strip->w = (float)dw; strip->h = 76.0f * cs;
            strip->alpha = 230.0f / 255.0f;
            strip->pressed = 1;   /* renderer: dark strip + white hairline */
        }
        OnscreenButton *title = next_cmd(cmd);
        if (title) {
            title->icon = AND_ICON_OLD_TEXT;
            title->x = 16.0f * cs; title->y = 14.0f * cs;
            title->w = 620.0f * cs; title->h = 44.0f * cs;
            title->alpha = 1.0f;
            set_text(title, "TACTICAL HUD CONFIGURATION // DRAG TO MOVE",
                     22.0f * cs, 1, 255, 255, 255);
        }
        for (int k = 0; k < TOOLBAR_N; k++) {
            OnscreenButton *b = next_cmd(cmd);
            if (!b)
                break;
            toolbar_rect(k, dw, dh, &b->x, &b->y, &b->w, &b->h);
            b->y -= 2.0f * cs;   /* old drawn/hit 2du offset */
            b->icon = AND_ICON_OLD_PANEL;
            b->pill = 1;
            b->pressed = (k == TOOLBAR_N - 1);
            b->alpha = 1.0f;
            if (k == 1) {
                char label[32];
                snprintf(label, sizeof(label), "OPACITY: %d%%",
                         (int)(global_opacity * 100.0f + 0.5f));
                set_text(b, label, 18.0f * cs, 0, 255, 255, 255);
            } else {
                set_text(b, toolbar[k].label, 18.0f * cs, 0,
                         k == TOOLBAR_N - 1 ? 10 : 255,
                         k == TOOLBAR_N - 1 ? 10 : 255,
                         k == TOOLBAR_N - 1 ? 10 : 255);
            }
        }
        OnscreenButton *tip = next_cmd(cmd);
        if (tip) {
            tip->icon = AND_ICON_OLD_TEXT;
            tip->x = 0; tip->y = (float)dh - 44.0f * cs;
            tip->w = (float)dw; tip->h = 32.0f * cs;
            tip->alpha = 1.0f;
            set_text(tip, "TAP & DRAG TO POSITION - USE SIZE +/- TO RESCALE - TAP SAVE & EXIT WHEN DONE",
                     14.0f * cs, 0, 200, 200, 200);
        }
    }

    OldTouchSpot spots[OTC_COUNT];
    int n = old_touch_layout(mode, dw, dh, stick_active, stick_ox, stick_oy,
                             stick_kx, stick_ky, spots, OTC_COUNT);
    for (int i = 0; i < n; i++) {
        OldTouchSpot *spot = &spots[i];
        const ElementDef *d = &defs[spot->id];
        OnscreenButton *b = next_cmd(cmd);
        if (!b)
            break;
        b->x = spot->x; b->y = spot->y; b->w = spot->w; b->h = spot->h;
        b->icon = (uint8_t)d->icon;
        b->ring = spot->text_only ? 0 : 1;
        b->pressed = held[spot->id] || want[spot->id] ||
                     (mode == OTC_MODE_CUSTOMIZING && spot->id == drag_element);
        b->selected = mode == OTC_MODE_CUSTOMIZING && spot->id == selected;
        b->lit = spot->id == OTC_USE && igi_usable_nearby() == 1;
        if (mode == OTC_MODE_CUSTOMIZING && config[spot->id].hidden)
            b->alpha *= 0.30f;
        if (spot->id == OTC_STICK) {
            b->kx = stick_kx;
            b->ky = stick_ky;
            b->alpha *= stick_active ? 1.0f : 0.85f;
        }
        if (d->text) {
            set_text(b, d->text, 34.0f * s * clampf(config[spot->id].scale, 0.5f, 2.0f),
                     0, 255, 255, 255);
        }
        if (mode == OTC_MODE_CUSTOMIZING) {
            OnscreenButton *label = next_cmd(cmd);
            if (!label)
                break;
            float cs = custom_scale(dh);
            label->icon = AND_ICON_OLD_LABEL;
            label->x = spot->cx - 90.0f * cs;
            label->y = spot->y + spot->h + 2.0f * cs;
            label->w = 180.0f * cs;
            label->h = 20.0f * cs;
            label->alpha = config[spot->id].hidden ? 0.35f : 1.0f;
            if (spot->id == selected)
                set_text(label, d->label, 12.0f * cs, 0, 255, 255, 255);
            else
                set_text(label, d->label, 12.0f * cs, 0, 190, 190, 190);
        }
    }
    return cmd->n > 0;
}

#endif
