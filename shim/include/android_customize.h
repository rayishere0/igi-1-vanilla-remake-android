/* Customise Controls: drag the on-screen buttons to reposition them (pinch
 * one to resize it), saved persistently, applied on launch.
 *
 * Design (see DESIGN.md): the entry point is a "Customise Controls" row in
 * the game's own Options / pause menu (tools/vita_menu/build_menu.py), whose
 * Click script calls the Customise_Open native function
 * (runtime/src/vita_menu.c). The drag screen itself is NOT a game MenuScreen
 * -- the .qvm menu system has no draggable widget and no way for a script to
 * receive finger positions -- so customise mode is a state of the touch
 * layer: while it is active, front_touch() hands every pump to
 * android_customize_poll() instead of at_poll(), so no game action can fire,
 * and the buttons are drawn over the menu behind (which stays up, paused,
 * and takes no input).
 *
 * Layout: one line per button in <storage>/controls_layout.cfg
 * ("FIRE 0.867 0.758 0.133 1.00 0": centre fractions, diameter fraction
 * of drawable height, per-element alpha, hidden flag), plus one
 * "OPACITY 0.75" line for the global touch opacity. Older 4/5-column
 * files still load. The platform's android_buttons_layout() consults
 * android_customize_override() per button and falls back to the built-in
 * old-port defaults when no saved value exists.
 *
 * Toolbar (old-port customiser): SAVE & EXIT / RESET / SIZE+ / SIZE- /
 * OPACITY (cycles 100/70/45/25%) / HIDE (per-element hide toggle).
 * Tap an element to select it (labels are drawn under every element);
 * drag to move, pinch to resize (0.4..2.5x its default size).
 * Exit: SAVE & EXIT, a tap on the Menu button, or BACK / Escape -- all
 * save and leave. "Reset Controls" (the menu row next to the entry)
 * restores the defaults immediately and deletes the file.
 *
 * The accessors declared here are provided by shim/src/platform_android.c
 * (the button table lives there; this module only ever addresses buttons by
 * index, never by its private enum). */
#ifndef ANDROID_CUSTOMIZE_H
#define ANDROID_CUSTOMIZE_H

/* ---- provided by platform_android.c ---- */

/* Number of on-screen buttons (AB_COUNT). */
int android_button_count(void);
/* The button's save-file name ("MENU", "FIRE", ...), or NULL. A button
 * with no name is draggable but is never written to the layout file -- that
 * is the case until the parallel AB_SKIP work lands its "SKIP" name. */
const char *android_button_name(int id);
/* Button index for a save-file name, or -1. */
int android_button_id_by_name(const char *name);
/* The built-in old-port defaults: centre fractions of drawable width/height and
 * the diameter fraction of drawable height (0 = text-sized, e.g. "Map"). */
void android_button_default(int id, float *cx, float *cy, float *d);
/* The button's currently laid-out rect (drawable pixels, y down). Recomputes
 * the layout first, so the rect is current. 0 when id is out of range. */
int android_button_rect(int id, float *x, float *y, float *w, float *h);

/* ---- this module ---- */

/* Read controls_layout.cfg into the overrides (once; a no-op afterwards).
 * Called at start-up from platform_android_apply_settings(). */
void android_customize_load(void);
/* 1 while customise mode is active. */
int android_customize_active(void);
/* Enter customise mode (from the menu script function). Fingers already down
 * are ignored until they lift, so the tap that opened the mode can neither
 * grab a button nor trigger Done. */
void android_customize_open(void);
/* Leave customise mode. save = 1 writes controls_layout.cfg first; 0
 * abandons the session's drags (no caller uses 0 yet -- there is no Cancel
 * affordance in the UI). */
void android_customize_close(int save);
/* Restore the built-in defaults now (snaps the layout back at once) and
 * delete controls_layout.cfg. Safe to call while customising or not. */
void android_customize_reset(void);
/* The saved override for a button (centre fractions, diameter fraction, alpha), or
 * 0 when there is none and the caller should use the defaults. */
int android_customize_override(int id, float *cx, float *cy, float *d, float *alpha);
void android_customize_set_alpha(int id, float alpha);
/* 1 when this element is hidden by the player (not drawn or hit-tested
 * in gameplay; drawn dimmed in customise mode so it can be unhidden). */
int android_customize_hidden(int id);
/* Global touch opacity 0.2..1.0 (default 0.75): igi.cfg touch_opacity,
 * overridden by the layout file's OPACITY line, cycled by the toolbar. */
float android_customize_opacity(void);
/* Toolbar geometry, shared by the drawing (platform_android.c) and the
 * hit-test here so they cannot drift. k: 0 SAVE & EXIT, 1 RESET,
 * 2 SIZE+, 3 SIZE-, 4 OPACITY, 5 HIDE. */
#define ANDROID_CUSTOMIZE_TOOLBAR_N 6
void android_customize_toolbar_rect(int k, int dw, int dh,
                                    float *x, float *y, float *w, float *h);
const char *android_customize_toolbar_label(int k);
/* 1 while this button is the one being dragged (its pressed highlight). */
int android_customize_is_grabbed(int id);
/* One pump while customise mode is active: grab / drag / pinch-resize from
 * the finger table, or tap-the-menu-button to save and leave. dw/dh are the
 * drawable size in pixels. */
void android_customize_poll(int dw, int dh);

#endif
