/* Central store for the port's run-time settings (ux0:data/igi/igi.cfg).
 *
 * One source of truth for every tunable the port exposes: the file is parsed
 * once into typed values (vita_settings_init), read through the getters below
 * (the renderer, the touch layer and the update check call them instead of
 * reading the file themselves) and changed through the setters, which apply the
 * value live where they can and write igi.cfg back, keeping every line the port
 * does not own (comments, blank lines and unknown keys) and the file's order.
 *
 * The native Vita options screen (runtime/src/vita_menu.c, reached from the
 * game's own Options menu) is only a front end over these setters; a
 * hand-edited igi.cfg stays valid and is read back the same way on the next
 * launch.
 *
 * The file path is "ux0:data/igi/igi.cfg" on the Vita; on the desktop it is
 * $IGI_CFG, or <game dir>/igi.cfg when that is set, so the same code can be
 * exercised without a handheld. */
#ifndef VITA_SETTINGS_H
#define VITA_SETTINGS_H

/* Setting ids, in the order the options screen shows them. PR #9: the
 * Rear touchpad, Front touch, Performance overlay and Check for updates
 * rows are gone from the Customize screen (Vita-only hardware, a debug
 * overlay, and an unneeded update check), so their settings are removed
 * too. The kept rows are Aspect, Touch aim, On-screen buttons and Look
 * sensitivity. (The kept rows currently have no effect on Android -- the
 * Customize screen edits the Vita store <external>/pc/igi.cfg while Android
 * reads <external>/igi.cfg. That store mismatch is a separate issue.)
 *
 * Logic carry-over (P0-1/P0-2/P1-7/P2-1, gyro rows for P1-1): nine more
 * rows, appended after FOV so the PR #12 order is preserved — Resolution
 * Quality tiers, Dynamic Resolution, Max Frame Rate, VSync, FPS overlay,
 * then the gyroscope rows (Gyro on/off, Gyro sensitivity, Invert gyro
 * left/right, Invert gyro up/down). The gyro variables themselves live in
 * platform_android.c (input subagent); this store owns their persisted
 * values and syncs them (see vita_settings_sync_gyro). */
typedef enum VitaSetting {
    VS_ASPECT,            /* 0 fill (16:9), 1 keep (4:3) */
    VS_TOUCH_MODE,        /* 0 drag, 1 split */
    VS_ONSCREEN_BUTTONS,  /* 0 off, 1 on */
    VS_SENSITIVITY,       /* index into the sensitivity steps */
    VS_FOV,               /* index into the FOV steps (vertical degrees) */
    VS_RESOLUTION,        /* index into the resolution tiers (P0-1) */
    VS_DRS,               /* 0 off, 1 on (P0-2; default off, old port) */
    VS_FRAME_CAP,         /* index into the frame-cap steps (P1-7) */
    VS_VSYNC,             /* 0 off, 1 on (P1-7; default on) */
    VS_FPS,               /* 0 off, 1 on: FPS overlay (P2-1; default off) */
    VS_GYRO,              /* 0 off, 1 on: gyroscope aim (P1-1) */
    VS_GYRO_SENS,         /* index into the gyro sensitivity steps */
    VS_GYRO_INV_YAW,      /* 0 off, 1 on: invert gyro left/right */
    VS_GYRO_INV_PITCH,    /* 0 off, 1 on: invert gyro up/down */
    VS_COUNT
} VitaSetting;

/* Parse igi.cfg into the typed values (defaults where a key is absent or bad).
 * Safe to call more than once and from any thread before the menus run; the
 * first getter call also triggers it. */
void vita_settings_init(void);

/* The number of choices a setting cycles through, and the current one (0-based,
 * always a valid index). */
int vita_setting_count(VitaSetting s);
int vita_setting_get(VitaSetting s);
/* Set the choice (clamped to range), apply it live where possible and write
 * igi.cfg. A no-op when the value does not change. */
void vita_setting_set(VitaSetting s, int value);
/* Step the choice by +1/-1 with wrap-around (what a menu click does). */
void vita_setting_cycle(VitaSetting s, int delta);

/* Short label of a setting's current choice, in the game's cp1252 encoding, for
 * the menu row (e.g. "16:9", "4 zones", "x1.5", "On"). `lang` is a game
 * language id (igi_controls.c LANG_*); unknown languages fall back to English. */
const char *vita_setting_value_label(VitaSetting s, unsigned lang);
/* English short label of a specific choice (0-based), for a ListBox's items. */
const char *vita_setting_choice_label(VitaSetting s, int choice);
/* The setting's own name for the menu row (e.g. "Aspect ratio"). */
const char *vita_setting_name(VitaSetting s, unsigned lang);

/* ---- typed getters used by the rest of the port ---- */

/* Aspect: 1 keep 4:3 (black bars), 0 fill the display (16:9). */
int vita_settings_aspect_keep(void);
/* Touch aim mode: 0 drag, 1 split (shim/include/pad_input.h PAD_TOUCH_*). */
int vita_settings_touch_mode(void);
int vita_settings_onscreen_buttons(void);   /* 1 draw the on-screen buttons */
float vita_settings_stick_sensitivity(void); /* right-stick multiplier */
/* Field of view, vertical degrees. 1 while the FOV choice is the default
 * (75 deg); at the default the render backend leaves the game's projection
 * alone, so the default view is bit-identical to the game as shipped. */
float vita_settings_fov_degrees(void);
int vita_settings_fov_is_default(void);

/* ---- logic carry-over getters (P0-1 / P0-2 / P1-7 / P2-1) ---- */

/* Resolution tier (0..3) and the tier's target height in pixels: 540, 720,
 * 900, or 0 for native (tier 3 renders at the drawable height). Default
 * tier 1 (720p), the old port's first-run tier. */
int vita_settings_resolution_tier(void);
int vita_settings_resolution_tier_height(void);
/* Dynamic resolution (P0-2): 1 while the DRS ladder is running. Default
 * off — the old port's r_dynamic_resolution CVar defaults to false. */
int vita_settings_drs_enabled(void);
/* Frame cap in fps (P1-7): 30, 60, 90, 120, or 0 = uncapped. Default 30,
 * the old port's r_frame_limit default on Android. */
int vita_settings_frame_cap(void);
/* VSync (P1-7): 1 on (default, old port r_vsync), 0 off. */
int vita_settings_vsync(void);
/* FPS overlay (P2-1): 1 shows the renderer's perf overlay. Default off. */
int vita_settings_fps_overlay(void);
/* Sync the gyro_* variables (platform_android.c, gyro_settings.h) from the
 * VS_GYRO* settings; called at init and on every gyro change. */
void vita_settings_sync_gyro(void);

#endif
