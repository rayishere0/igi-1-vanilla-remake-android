/* Cigarette-break scheduler (runtime/src/igi_cigarette.c).
 *
 * Seams (tools/recomp/gen.py GAME_HOOKS, dispatched in igi_fixes.c):
 *   0x454EE0 HumanPlayer update  -> player node (mission reset/clock)
 *   0x45CF90 HumanSoldier update -> soldier registry + clip force writes
 *   0x44F410 HumanAI update      -> AI registry (alert/combat record)
 * The 0x454EE0 probe alone is NOT trusted to reach soldiers: the
 * invisibility census (igi_cheats.c) waited for a soldier team that
 * never arrived through it, so soldiers are enumerated from their own
 * update hook instead. Adding the two new hooks requires a regen
 * (gen.py re-runs at CMake configure; full rebuild). */
#ifndef IGI_CIGARETTE_H
#define IGI_CIGARETTE_H

#include <stdint.h>

struct Ctx;

/* func is one of the three hook addresses above; sp is the guest stack
 * pointer at function entry (node = RD32(sp + 4)). */
void igi_cigarette_probe(struct Ctx *c, uint32_t func, uint32_t sp);

#endif
