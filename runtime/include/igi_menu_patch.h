/* Patch of the game's compiled menus for the Cheats/Customise entries.
 *
 * Users copy the UNMODIFIED retail game data, so the port cannot ship the
 * edited menu scripts. Instead it edits the on-disk
 * menusystem/mainmenu.qvm and ingamemenu.qvm at start-up (keeping the
 * pre-patch bytes as <file>.orig the first time), adding the Cheats screen
 * (id 979) plus Cheats / Customise Controls / Reset Controls entries and
 * stripping any legacy "Vita" entry/screen 980 an earlier build left -- the
 * same change tools/vita_menu/build_menu.py makes, reimplemented in C. The
 * row titles are supplied at run time by the menu-text hook
 * (runtime/src/igi_controls.c), so no language/<lang>/menusystem.res has to
 * be touched.
 *
 * See runtime/src/igi_menu_patch.c. */
#ifndef IGI_MENU_PATCH_H
#define IGI_MENU_PATCH_H

/* Patch menusystem/mainmenu.qvm and ingamemenu.qvm under g_game_dir unless
 * they already carry the Cheats/Customise entries with no Vita entry.
 * Safe to call once at start-up; a missing file, an unexpected layout or a
 * parse failure leaves that file untouched. */
void igi_menu_patch_init(void);

#endif
