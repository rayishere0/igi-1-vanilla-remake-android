/* Android startup sequence: splash screen + intro video, both skippable.
 * Runs once, the first time the game sets the video mode, before the main
 * menu. Ray, 2026-12-05. See shim/src/android_startup.c for the details. */
#ifndef IGI_ANDROID_STARTUP_H
#define IGI_ANDROID_STARTUP_H

/* Run the startup sequence (splash -> intro video -> return). No-op after
 * the first call. Safe to call only after the window and GL context exist
 * (platform_set_video_mode, first video-mode set). */
void android_startup_run(void);

/* First-run game-data staging into <external-files>/pc/ (bundled APK assets
 * first, then the SAF folder picker; skips entirely when pc/IGI.exe is
 * already present at the expected size). Call from main() before load_exe,
 * after SDL is initialised. Never fatal: if no game data ends up in place,
 * it logs the expected path and load_exe fails on that path as before.
 * See shim/src/android_startup.c for the details. */
void android_gamedata_extract(void);

#endif
