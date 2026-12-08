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
 * ("FIRE 0.867 0.758 0.133"), the file android_settings.h already reserves
 * for this ("a layout save never clobbers the settings"). The platform's
 * android_buttons_layout() consults android_customize_override() per button
 * and falls back to the built-in 1:1 defaults when no saved value exists.
 *
 * Exit: tap the menu (hamburger) button without dragging it, or press BACK /
 * Escape -- both save and leave. "Reset Controls" (the menu row next to the
 * entry) restores the defaults immediately and deletes the file.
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
/* The built-in 1:1 defaults: centre fractions of drawable width/height and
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
/* 1 while this button is the one being dragged (its pressed highlight). */
int android_customize_is_grabbed(int id);
/* One pump while customise mode is active: grab / drag / pinch-resize from
 * the finger table, or tap-the-menu-button to save and leave. dw/dh are the
 * drawable size in pixels. */
void android_customize_poll(int dw, int dh);

#endif
