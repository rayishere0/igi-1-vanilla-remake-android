/* Cheats: the per-step applier for the four Cheats toggles. See
 * runtime/src/igi_cheats.c.
 *
 * The menu side (the toggle rows, their Cheat_Get/Set script functions and
 * their titles) lives in runtime/src/vita_menu.c, which registers them from
 * the same 0x402FF0 hook; the toggle state itself lives in
 * shim/include/vita_settings.h (VS_CHEAT_*, igi.cfg keys cheat_health,
 * cheat_ammo, cheat_noreload, cheat_weapons). This module only applies that
 * state to the running game, once per player update step. */
#ifndef IGI_CHEATS_H
#define IGI_CHEATS_H

#include <stdint.h>

struct Ctx;

/* Probe on 0x454EE0 (HumanPlayer/HumanSoldier* update), added to GAME_HOOKS
 * in tools/recomp/gen.py and wired in runtime/src/igi_fixes.c. Runs the
 * applier when the updated node is the player; a no-op for soldiers, in
 * menus, and when every cheat is off. */
void igi_cheats_probe(struct Ctx *c, uint32_t func, uint32_t sp);

#endif
