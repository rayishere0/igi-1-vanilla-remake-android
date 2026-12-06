/* The port's run-time settings, backed by igi.cfg. See shim/include/vita_settings.h.
 *
 * Each setting is a small enum (a choice among a few values). The table below
 * maps a setting to the igi.cfg key(s) it owns, the choices it cycles through
 * (with their file text), and an apply() that pushes the live value into the
 * subsystem that uses it. Reading parses the file once; writing rewrites it,
 * keeping every line the port does not own so a hand-edited file survives. */
#include "vita_settings.h"

#include "gyro_settings.h"
#include "pad_input.h"
#include "runtime.h"
#if defined(__ANDROID__)
#include "android_settings.h"  /* android_storage_path: the unified igi.cfg (P0-6) */
#endif

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* cp1252 is the game's menu encoding; the labels here are plain ASCII. */

/* ---- current values ---- */

static int s_loaded;
static int s_value[VS_COUNT];     /* the current choice of each setting */

/* ---- per-choice data ---- */

/* A choice: the value written to the file and its menu label per language.
 * Only English and Portuguese are given; other languages fall back to English
 * (idx 0), matching the controls screen. */
#define L_EN 0
#define L_PT 1
#define N_SET_LANGS 2

typedef struct Choice {
    const char *file;             /* value as written to igi.cfg (primary key) */
    const char *label[N_SET_LANGS];
} Choice;

/* Right-stick sensitivity steps (file value is the multiplier). */
static const Choice sens_choices[] = {
    { "0.5",  { "x0.5",  "x0.5"  } },
    { "0.75", { "x0.75", "x0.75" } },
    { "1.0",  { "x1.0",  "x1.0"  } },
    { "1.5",  { "x1.5",  "x1.5"  } },
    { "2.0",  { "x2.0",  "x2.0"  } },
};
#define SENS_DEFAULT 2   /* x1.0 */

static const Choice aspect_choices[] = {
    { "fill", { "16:9", "16:9" } },
    { "keep", { "4:3",  "4:3"  } },
};

static const Choice touch_choices[] = {
    { "drag",  { "Drag",  "Arrastar" } },
    { "split", { "Split", "Dividido" } },
};

static const Choice onoff_choices[] = {
    { "0", { "Off", "Desl." } },
    { "1", { "On",  "Lig."  } },
};

/* Field-of-view steps, vertical degrees. The file text is the degree value
 * (the same as the choice's label), so the render backend reads it straight
 * off. The default (75 deg) is the game's own vertical FOV for a 4:3 frame
 * (the standard for a PC shooter of this era); at the default the render
 * backend leaves the game's projection alone, so the default view is
 * bit-identical to the game as shipped. */
static const Choice fov_choices[] = {
    { "60",  { "60",  "60"  } },
    { "70",  { "70",  "70"  } },
    { "75",  { "75",  "75"  } },
    { "80",  { "80",  "80"  } },
    { "90",  { "90",  "90"  } },
    { "100", { "100", "100" } },
    { "110", { "110", "110" } },
    { "120", { "120", "120" } },
};
#define FOV_DEFAULT 2   /* 75 deg, the game's own vertical FOV */

/* Resolution tiers (P0-1; old port AndroidGameWindow.cs:72-110, SettingsScreen.cs:28):
 * 0 = 540p ultra, 1 = 720p performance, 2 = 900p balanced, 3 = native max.
 * A tier sets r_scale = clamp(tierHeight/windowHeight, 0.25, 1.0); e.g. on a
 * 2400x1080 phone tier 1 renders 1600x720 and the resolve upscales it.
 * The file text is the tier height (or "native"), so a hand-edited value
 * still parses. Default tier 1 (720p): the old port's first-run tier. */
static const Choice resolution_choices[] = {
    { "540",    { "540p Ultra",       "540p Ultra"       } },
    { "720",    { "720p Performance", "720p Performance" } },
    { "900",    { "900p Balanced",    "900p Balanced"    } },
    { "native", { "Native Max",       "Native Max"       } },
};
#define RESOLUTION_DEFAULT 1   /* 720p performance */

/* Frame-cap steps (P1-7; old port ReconstructionCVars.FrameLimit, default 30
 * on Android; SettingsScreen.cs FpsCapValues [30, 60, 90, 120, 0]). The file
 * text is the fps value; 0 = uncapped. */
static const Choice frame_cap_choices[] = {
    { "30",  { "30 FPS",   "30 FPS"   } },
    { "60",  { "60 FPS",   "60 FPS"   } },
    { "90",  { "90 FPS",   "90 FPS"   } },
    { "120", { "120 FPS",  "120 FPS"  } },
    { "0",   { "Uncapped", "Sem limite" } },
};
#define FRAME_CAP_DEFAULT 0   /* 30 FPS */

/* Gyroscope sensitivity steps (P1-1; old port PlayerProfile.GyroSensitivity,
 * default 0.5; SettingsScreen.cs slider 0-1 step 0.05). */
static const Choice gyro_sens_choices[] = {
    { "0.25", { "0.25", "0.25" } },
    { "0.5",  { "0.5",  "0.5"  } },
    { "0.75", { "0.75", "0.75" } },
    { "1.0",  { "1.0",  "1.0"  } },
};
#define GYRO_SENS_DEFAULT 1   /* 0.5 */

/* ---- the settings table ---- */

typedef struct SettingDef {
    const char *name[N_SET_LANGS];   /* the row's title */
    const Choice *choices;
    int count;
    int def;                         /* default choice index */
} SettingDef;

static const SettingDef defs[VS_COUNT] = {
    [VS_ASPECT] = {
        { "Aspect ratio", "Propor\xE7\xE3o" },
        aspect_choices, 2, 0 },
    [VS_TOUCH_MODE] = {
        { "Touch aim", "Mira por toque" },
        touch_choices, 2, 0 },
    [VS_ONSCREEN_BUTTONS] = {
        { "On-screen buttons", "Bot\xF5\x65s na tela" },
        onoff_choices, 2, 0 },
    [VS_SENSITIVITY] = {
        { "Look sensitivity", "Sensib. da mira" },
        sens_choices, 5, SENS_DEFAULT },
    [VS_FOV] = {
        { "FOV", "FOV" },
        fov_choices, 8, FOV_DEFAULT },
    [VS_RESOLUTION] = {
        { "Resolution Quality", "Resolu\xE7\xE3o" },
        resolution_choices, 4, RESOLUTION_DEFAULT },
    [VS_DRS] = {
        { "Dynamic Resolution", "Resolu\xE7\xE3o din\xE2mica" },
        onoff_choices, 2, 0 },
    [VS_FRAME_CAP] = {
        { "Max Frame Rate", "Taxa de quadros m\xE1x." },
        frame_cap_choices, 5, FRAME_CAP_DEFAULT },
    [VS_VSYNC] = {
        { "VSync", "VSync" },
        onoff_choices, 2, 1 },
    [VS_FPS] = {
        { "FPS overlay", "Mostrar FPS" },
        onoff_choices, 2, 0 },
    [VS_GYRO] = {
        { "Gyroscope aim", "Mira por girosc\xF3pio" },
        onoff_choices, 2, 0 },
    [VS_GYRO_SENS] = {
        { "Gyroscope sensitivity", "Sensib. do girosc\xF3pio" },
        gyro_sens_choices, 4, GYRO_SENS_DEFAULT },
    [VS_GYRO_INV_YAW] = {
        { "Invert gyro left/right", "Inverter girosc\xF3pio E/D" },
        onoff_choices, 2, 0 },
    [VS_GYRO_INV_PITCH] = {
        { "Invert gyro up/down", "Inverter girosc\xF3pio C/B" },
        onoff_choices, 2, 0 },
};

/* ---- igi.cfg path ---- */

static const char *cfg_path(void)
{
#if defined(__vita__)
    return "ux0:data/igi/igi.cfg";
#elif defined(__ANDROID__)
    /* P0-6: ONE store for both surfaces. The platform layer reads
     * <external>/igi.cfg (android_settings.c), so the menu screen writes the
     * same file — the old split (menu wrote <external>/pc/igi.cfg, the
     * platform read <external>/igi.cfg) meant a menu change never applied.
     * Falls back to the legacy <game dir>/igi.cfg when the SDL external
     * path is not known yet (before SDL init). */
    static char path[1100];
    const char *ext = android_storage_path();
    if (ext && *ext) {
        snprintf(path, sizeof(path), "%s/igi.cfg", ext);
        return path;
    }
    if (g_game_dir[0]) {
        snprintf(path, sizeof(path), "%s/igi.cfg", g_game_dir);
        return path;
    }
    return "igi.cfg";
#else
    static char path[1100];
    const char *env = getenv("IGI_CFG");
    if (env && *env)
        return env;
    if (g_game_dir[0]) {
        snprintf(path, sizeof(path), "%s/igi.cfg", g_game_dir);
        return path;
    }
    return "igi.cfg";
#endif
}

#if defined(__ANDROID__)
/* Migrate the legacy menu-store file (<external>/pc/igi.cfg) into the unified
 * store once, the first time the unified file is missing. The legacy file is
 * left in place (it is still read as a fallback while SDL is not up). */
static void migrate_legacy_cfg(void)
{
    const char *unified = cfg_path();
    FILE *probe = fopen(unified, "r");
    if (probe) {
        fclose(probe);
        return;
    }
    if (!g_game_dir[0])
        return;
    char legacy[1100];
    snprintf(legacy, sizeof(legacy), "%s/igi.cfg", g_game_dir);
    if (strcmp(legacy, unified) == 0)
        return;
    FILE *src = fopen(legacy, "r");
    if (!src)
        return;
    FILE *dst = fopen(unified, "w");
    if (dst) {
        char buf[512];
        size_t n;
        while ((n = fread(buf, 1, sizeof(buf), src)) > 0)
            fwrite(buf, 1, n, dst);
        fclose(dst);
        rt_log("settings: migrated legacy %s to %s", legacy, unified);
    }
    fclose(src);
}
#endif

/* ---- parsing ---- */

/* The value text of key=... in `line` (NUL-terminated line, no newline), or NULL. */
static const char *line_value(const char *line, const char *key)
{
    size_t n = strlen(key);
    if (strncmp(line, key, n) != 0 || line[n] != '=')
        return NULL;
    return line + n + 1;
}

/* Choice index whose file text is a prefix of `val`, else -1. */
static int choice_of(const SettingDef *d, const char *val)
{
    for (int i = 0; i < d->count; i++)
        if (strncmp(val, d->choices[i].file, strlen(d->choices[i].file)) == 0)
            return i;
    return -1;
}

static int clampi(int v, int lo, int hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

void vita_settings_init(void)
{
    if (s_loaded)
        return;
    s_loaded = 1;
    for (int i = 0; i < VS_COUNT; i++)
        s_value[i] = defs[i].def;

#if defined(__ANDROID__)
    migrate_legacy_cfg();
#endif

    FILE *f = fopen(cfg_path(), "r");
    if (f) {
        char line[512];
        while (fgets(line, sizeof(line), f)) {
            line[strcspn(line, "\r\n")] = 0;
            const char *v;
            if ((v = line_value(line, "aspect"))) {
                int c = choice_of(&defs[VS_ASPECT], v);
                if (c >= 0)
                    s_value[VS_ASPECT] = c;
            } else if ((v = line_value(line, "touch_mode"))) {
                int c = choice_of(&defs[VS_TOUCH_MODE], v);
                if (c >= 0)
                    s_value[VS_TOUCH_MODE] = c;
            } else if ((v = line_value(line, "onscreen_buttons"))) {
                s_value[VS_ONSCREEN_BUTTONS] = v[0] != '0';
            } else if ((v = line_value(line, "stick_sensitivity"))) {
                float m = strtof(v, NULL);
                /* Nearest step; keeps a hand-written value within range. */
                int best = SENS_DEFAULT;
                float bestd = 1e9f;
                for (int i = 0; i < defs[VS_SENSITIVITY].count; i++) {
                    float d = strtof(defs[VS_SENSITIVITY].choices[i].file, NULL) - m;
                    if (d < 0)
                        d = -d;
                    if (d < bestd) {
                        bestd = d;
                        best = i;
                    }
                }
                s_value[VS_SENSITIVITY] = best;
            } else if ((v = line_value(line, "fov"))) {
                float m = strtof(v, NULL);
                /* Nearest step; keeps a hand-written value within range. */
                int best = FOV_DEFAULT;
                float bestd = 1e9f;
                for (int i = 0; i < defs[VS_FOV].count; i++) {
                    float d = strtof(defs[VS_FOV].choices[i].file, NULL) - m;
                    if (d < 0)
                        d = -d;
                    if (d < bestd) {
                        bestd = d;
                        best = i;
                    }
                }
                s_value[VS_FOV] = best;
            } else if ((v = line_value(line, "resolution"))) {
                /* Nearest tier; a hand-written height >= 1000 is native
                 * (the drawable is at least that tall on a modern phone). */
                if (strcmp(v, "native") == 0) {
                    s_value[VS_RESOLUTION] = 3;
                } else {
                    float h = strtof(v, NULL);
                    int best = RESOLUTION_DEFAULT;
                    if (h >= 1000.0f) {
                        best = 3;
                    } else {
                        float bestd = 1e9f;
                        for (int i = 0; i < 3; i++) {
                            float d = strtof(resolution_choices[i].file, NULL) - h;
                            if (d < 0)
                                d = -d;
                            if (d < bestd) {
                                bestd = d;
                                best = i;
                            }
                        }
                    }
                    s_value[VS_RESOLUTION] = best;
                }
            } else if ((v = line_value(line, "dynamic_resolution"))) {
                s_value[VS_DRS] = v[0] != '0';
            } else if ((v = line_value(line, "frame_cap"))) {
                float m = strtof(v, NULL);
                /* Nearest step; 0 (or negative) is uncapped. */
                int best = FRAME_CAP_DEFAULT;
                if (m <= 0.0f) {
                    best = 4;
                } else {
                    float bestd = 1e9f;
                    for (int i = 0; i < 4; i++) {
                        float d = strtof(frame_cap_choices[i].file, NULL) - m;
                        if (d < 0)
                            d = -d;
                        if (d < bestd) {
                            bestd = d;
                            best = i;
                        }
                    }
                }
                s_value[VS_FRAME_CAP] = best;
            } else if ((v = line_value(line, "vsync"))) {
                s_value[VS_VSYNC] = v[0] != '0';
            } else if ((v = line_value(line, "show_fps"))) {
                s_value[VS_FPS] = v[0] != '0';
            } else if ((v = line_value(line, "gyro"))) {
                s_value[VS_GYRO] = v[0] != '0';
            } else if ((v = line_value(line, "gyro_sensitivity"))) {
                float m = strtof(v, NULL);
                /* Nearest step; keeps a hand-written value within range. */
                int best = GYRO_SENS_DEFAULT;
                float bestd = 1e9f;
                for (int i = 0; i < defs[VS_GYRO_SENS].count; i++) {
                    float d = strtof(defs[VS_GYRO_SENS].choices[i].file, NULL) - m;
                    if (d < 0)
                        d = -d;
                    if (d < bestd) {
                        bestd = d;
                        best = i;
                    }
                }
                s_value[VS_GYRO_SENS] = best;
            } else if ((v = line_value(line, "gyro_invert_yaw"))) {
                s_value[VS_GYRO_INV_YAW] = v[0] != '0';
            } else if ((v = line_value(line, "gyro_invert_pitch"))) {
                s_value[VS_GYRO_INV_PITCH] = v[0] != '0';
            }
        }
        fclose(f);
    }
    for (int i = 0; i < VS_COUNT; i++)
        s_value[i] = clampi(s_value[i], 0, defs[i].count - 1);
    vita_settings_sync_gyro();
    rt_log("settings: aspect=%s touch=%s osb=%d sens=%s fov=%s res=%s drs=%d cap=%s vsync=%d fps=%d gyro=%d gsens=%s giy=%d gip=%d",
           aspect_choices[s_value[VS_ASPECT]].file, touch_choices[s_value[VS_TOUCH_MODE]].file,
           s_value[VS_ONSCREEN_BUTTONS],
           sens_choices[s_value[VS_SENSITIVITY]].file,
           fov_choices[s_value[VS_FOV]].file,
           resolution_choices[s_value[VS_RESOLUTION]].file,
           s_value[VS_DRS],
           frame_cap_choices[s_value[VS_FRAME_CAP]].file,
           s_value[VS_VSYNC], s_value[VS_FPS],
           s_value[VS_GYRO],
           gyro_sens_choices[s_value[VS_GYRO_SENS]].file,
           s_value[VS_GYRO_INV_YAW], s_value[VS_GYRO_INV_PITCH]);
}

/* ---- typed getters ---- */

static int get(VitaSetting s)
{
    vita_settings_init();
    return s_value[s];
}

int vita_settings_aspect_keep(void) { return get(VS_ASPECT) == 1; }
int vita_settings_touch_mode(void) { return get(VS_TOUCH_MODE) == 1 ? PAD_TOUCH_SPLIT : PAD_TOUCH_DRAG; }
int vita_settings_onscreen_buttons(void) { return get(VS_ONSCREEN_BUTTONS); }

float vita_settings_stick_sensitivity(void)
{
    return strtof(sens_choices[get(VS_SENSITIVITY)].file, NULL);
}

float vita_settings_fov_degrees(void)
{
    return strtof(fov_choices[get(VS_FOV)].file, NULL);
}

int vita_settings_fov_is_default(void)
{
    return get(VS_FOV) == FOV_DEFAULT;
}

int vita_settings_resolution_tier(void)
{
    return get(VS_RESOLUTION);
}

int vita_settings_resolution_tier_height(void)
{
    int t = get(VS_RESOLUTION);
    return t == 0 ? 540 : t == 1 ? 720 : t == 2 ? 900 : 0;  /* 0 = native */
}

int vita_settings_drs_enabled(void)
{
    return get(VS_DRS);
}

int vita_settings_frame_cap(void)
{
    return (int)strtof(frame_cap_choices[get(VS_FRAME_CAP)].file, NULL);
}

int vita_settings_vsync(void)
{
    return get(VS_VSYNC);
}

int vita_settings_fps_overlay(void)
{
    return get(VS_FPS);
}

/* Push the VS_GYRO* settings into the gyro variables the input layer reads
 * (defined in platform_android.c, declared in gyro_settings.h). The store
 * owns the persisted values; the sensor code only reads the variables. */
void vita_settings_sync_gyro(void)
{
    vita_settings_init();
    gyro_enabled = get(VS_GYRO);
    gyro_sensitivity = strtof(gyro_sens_choices[get(VS_GYRO_SENS)].file, NULL);
    gyro_invert_yaw = get(VS_GYRO_INV_YAW);
    gyro_invert_pitch = get(VS_GYRO_INV_PITCH);
}

/* ---- menu-facing queries ---- */

int vita_setting_count(VitaSetting s)
{
    return s < VS_COUNT ? defs[s].count : 0;
}

int vita_setting_get(VitaSetting s)
{
    return s < VS_COUNT ? get(s) : 0;
}

static unsigned set_lang_col(unsigned lang)
{
    /* igi_controls.c LANG_PORTUGUESE == 6; everything else falls back to English. */
    return lang == 6u ? L_PT : L_EN;
}

const char *vita_setting_value_label(VitaSetting s, unsigned lang)
{
    if (s >= VS_COUNT)
        return "";
    return defs[s].choices[get(s)].label[set_lang_col(lang)];
}

const char *vita_setting_name(VitaSetting s, unsigned lang)
{
    if (s >= VS_COUNT)
        return "";
    return defs[s].name[set_lang_col(lang)];
}

const char *vita_setting_choice_label(VitaSetting s, int choice)
{
    if (s >= VS_COUNT || choice < 0 || choice >= defs[s].count)
        return "";
    return defs[s].choices[choice].label[L_EN];
}

/* ---- live apply ---- */

/* Each subsystem re-reads the getters when asked. These are weak so the module
 * builds and self-tests on hosts that leave a subsystem out; the real ones live
 * in render_gl.c and platform_vita.c. */
void render_apply_settings(void) __attribute__((weak));
void render_apply_settings(void) {}
void platform_vita_apply_settings(void) __attribute__((weak));
void platform_vita_apply_settings(void) {}

static void apply(VitaSetting s)
{
    switch (s) {
    case VS_ASPECT:
    case VS_RESOLUTION:
    case VS_DRS:
    case VS_FRAME_CAP:
    case VS_VSYNC:
    case VS_FPS:
        /* Render-side settings: the renderer re-reads the getters (aspect,
         * tier, DRS, cap, VSync, overlay) and re-queues what changed. */
        render_apply_settings();
        break;
    case VS_TOUCH_MODE:
    case VS_ONSCREEN_BUTTONS:
    case VS_SENSITIVITY:
        platform_vita_apply_settings();
        break;
    case VS_GYRO:
    case VS_GYRO_SENS:
    case VS_GYRO_INV_YAW:
    case VS_GYRO_INV_PITCH:
        /* Gyro: only the shared variables change (the sensor code reads
         * them every pump); nothing else to re-apply. */
        vita_settings_sync_gyro();
        break;
    default:
        break;
    }
}

/* ---- write-back ---- */

/* The igi.cfg key a setting owns and the value text to write for a choice. */
typedef struct KV {
    const char *key, *val;
} KV;

static int setting_keys(VitaSetting s, int choice, KV out[2])
{
    switch (s) {
    case VS_ASPECT:           out[0] = (KV){ "aspect", aspect_choices[choice].file }; return 1;
    case VS_TOUCH_MODE:       out[0] = (KV){ "touch_mode", touch_choices[choice].file }; return 1;
    case VS_ONSCREEN_BUTTONS: out[0] = (KV){ "onscreen_buttons", onoff_choices[choice].file }; return 1;
    case VS_SENSITIVITY:      out[0] = (KV){ "stick_sensitivity", sens_choices[choice].file }; return 1;
    case VS_FOV:              out[0] = (KV){ "fov", fov_choices[choice].file }; return 1;
    case VS_RESOLUTION:       out[0] = (KV){ "resolution", resolution_choices[choice].file }; return 1;
    case VS_DRS:              out[0] = (KV){ "dynamic_resolution", onoff_choices[choice].file }; return 1;
    case VS_FRAME_CAP:        out[0] = (KV){ "frame_cap", frame_cap_choices[choice].file }; return 1;
    case VS_VSYNC:            out[0] = (KV){ "vsync", onoff_choices[choice].file }; return 1;
    case VS_FPS:              out[0] = (KV){ "show_fps", onoff_choices[choice].file }; return 1;
    case VS_GYRO:             out[0] = (KV){ "gyro", onoff_choices[choice].file }; return 1;
    case VS_GYRO_SENS:        out[0] = (KV){ "gyro_sensitivity", gyro_sens_choices[choice].file }; return 1;
    case VS_GYRO_INV_YAW:     out[0] = (KV){ "gyro_invert_yaw", onoff_choices[choice].file }; return 1;
    case VS_GYRO_INV_PITCH:   out[0] = (KV){ "gyro_invert_pitch", onoff_choices[choice].file }; return 1;
    default:
        return 0;
    }
}

/* All igi.cfg keys the module owns (used to drop stale lines on write).
 * The removed settings' keys (front_touch, rear_touch, rear_zones, overlay,
 * update_check) are no longer owned: a hand-edited igi.cfg that still has
 * them keeps them as unknown lines (inert -- nothing reads them). */
static const char *const owned_keys[] = {
    "aspect", "touch_mode", "onscreen_buttons",
    "stick_sensitivity", "fov",
    "resolution", "dynamic_resolution", "frame_cap", "vsync", "show_fps",
    "gyro", "gyro_sensitivity", "gyro_invert_yaw", "gyro_invert_pitch",
};
#define N_OWNED (int)(sizeof(owned_keys) / sizeof(owned_keys[0]))

static int is_owned_key(const char *line)
{
    for (int i = 0; i < N_OWNED; i++) {
        size_t n = strlen(owned_keys[i]);
        if (strncmp(line, owned_keys[i], n) == 0 && line[n] == '=')
            return 1;
    }
    return 0;
}

/* Rewrite igi.cfg: keep every line the port does not own, in place, and emit
 * the owned keys with their current values (updating a line in place when it is
 * already there, else appending the missing ones at the end). */
static void write_cfg(void)
{
    const char *path = cfg_path();

    /* The owned keys and the value each must get now. */
    KV pairs[16];
    int np = 0;
    for (int s = 0; s < VS_COUNT; s++) {
        KV kv[2];
        int n = setting_keys((VitaSetting)s, s_value[s], kv);
        for (int i = 0; i < n && np < (int)(sizeof(pairs) / sizeof(pairs[0])); i++)
            pairs[np++] = kv[i];
    }

    /* Read the existing file (keeping unknown lines verbatim). */
    char (*lines)[512] = NULL;
    int nlines = 0, cap = 0;
    FILE *in = fopen(path, "r");
    if (in) {
        char buf[512];
        while (fgets(buf, sizeof(buf), in)) {
            if (nlines == cap) {
                cap = cap ? cap * 2 : 64;
                char (*grown)[512] = realloc(lines, (size_t)cap * sizeof(*lines));
                if (!grown)
                    break;
                lines = grown;
            }
            buf[strcspn(buf, "\r\n")] = 0;
            snprintf(lines[nlines++], sizeof(lines[0]), "%s", buf);
        }
        fclose(in);
    }

    FILE *out = fopen(path, "w");
    if (!out) {
        rt_log("settings: cannot write %s", path);
        free(lines);
        return;
    }
    char wrote[16] = { 0 };   /* 1 once a pair has been emitted */
    for (int l = 0; l < nlines; l++) {
        if (is_owned_key(lines[l])) {
            /* An owned line: rewrite the first unwritten pair with this key in
             * place (keeping its position in the file); any other owned line
             * (a duplicate, or a key no longer written such as rear_zones when
             * the rear panel is off) is dropped. */
            for (int p = 0; p < np; p++) {
                size_t kn = strlen(pairs[p].key);
                if (!wrote[p] && strncmp(lines[l], pairs[p].key, kn) == 0 && lines[l][kn] == '=') {
                    fprintf(out, "%s=%s\n", pairs[p].key, pairs[p].val);
                    wrote[p] = 1;
                    break;
                }
            }
            continue;
        }
        fputs(lines[l], out);
        fputc('\n', out);
    }
    /* Append the owned keys not already present in the file. */
    for (int p = 0; p < np; p++)
        if (!wrote[p])
            fprintf(out, "%s=%s\n", pairs[p].key, pairs[p].val);
    fclose(out);
    free(lines);
}

void vita_setting_set(VitaSetting s, int value)
{
    vita_settings_init();
    if (s >= VS_COUNT)
        return;
    value = clampi(value, 0, defs[s].count - 1);
    if (value == s_value[s])
        return;
    s_value[s] = value;
    apply(s);
    write_cfg();
    rt_log("settings: %s -> %s", defs[s].name[L_EN], defs[s].choices[value].label[L_EN]);
}

void vita_setting_cycle(VitaSetting s, int delta)
{
    vita_settings_init();
    if (s >= VS_COUNT)
        return;
    int n = defs[s].count;
    int v = ((s_value[s] + delta) % n + n) % n;
    vita_setting_set(s, v);
}
