/* Android run-time settings, backed by igi.cfg (shim/src/android_settings.c).
 *
 * The same key=value file the Vita reads (shim/src/vita_settings.c), kept in
 * the app's storage next to the pc/ directory. The game reads it at start-up;
 * editing it needs no rebuild. Only the keys below are used on Android; the
 * in-game options screen for them is Phase 2 (the Vita menu pattern). */
#ifndef IGI_ANDROID_SETTINGS_H
#define IGI_ANDROID_SETTINGS_H

#include "pad_input.h"

/* The app's external storage directory (SDL_AndroidGetExternalStoragePath),
 * cached after the first call. The game data lives under it: pc/IGI.exe and
 * the .AFP files at its root. NULL before SDL is initialised. */
const char *android_storage_path(void);

/* Path of the old-port touch layout file (<storage>/touch_layout.json).
 * The deleted recomp controls_layout.cfg is never read. */
const char *android_controls_path(void);

/* Read <storage>/igi.cfg once. Safe to call again (a no-op after the first). */
void android_settings_init(void);

/* Raw value of a key in igi.cfg, or NULL. Used by main.c for the native /
 * terrain-exact settings (the same keys the Vita reads). */
const char *android_cfg_get(const char *key);

/* Touch controls are owned solely by old_touch_controls.c. Their
 * opacity/sensitivity/layout live in touch_layout.json; igi.cfg touch
 * keys from the deleted implementation are deliberately not read. */
/* Aspect framing. igi.cfg aspect=keep|widescreen, default widescreen: the
 * game fills the whole phone display and the renderer widens the
 * horizontal FOV to match, so nothing is stretched and circles stay
 * round. aspect=keep restores the 4:3 pillarbox (black bars on the
 * sides). The renderer's Vita settings store defaults to fill and reads a
 * different igi.cfg path, so Android owns this key itself. */
int android_settings_aspect_keep(void);

#endif
