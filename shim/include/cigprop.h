/* Cigarette prop + ember + smoke for the guard cigarette-break clip 96
 * (alert throw clip 97). Host-drawn: retail has no attach-to-bone facility.
 *
 * Detection, however the clip was triggered (patrol Animation command,
 * cig_probe force, future scheduler):
 *  - primary: the Human update probe (igi_cheats.c) sees a soldier whose
 *    input-frame slot 23 (Human+524, inferred) holds 96/97;
 *  - fallback: the skinning seam (native_skin.c) sees a human skeleton
 *    whose right hand (bone 18) reaches the mouth -- the drag hold --
 *    and back-dates the clip clock to drag 1's hold.
 * Hand/mouth world positions come from the skinning seam: skin_mesh is
 * handed the object and skeleton; palette translations are
 * world-oriented but origin-relative (retail weapon attach computes
 * object position + bone position), so world = obj_pos + bone_t.
 * The cigarette axis is bone 18's
 * local +Z through its palette rotation (FK-verified against the clip:
 * butt lands ~1 cm from the mouth at a drag hold).
 *
 * igi.cfg: cig_prop=1 (default) / 0 disables. */
#ifndef IGI_CIGPROP_H
#define IGI_CIGPROP_H

#include <stdint.h>

int cigprop_enabled(void);

/* Skinning seam: called at skin_mesh entry with its object/skeleton
 * guest addresses. Cheap plausibility checks inside; no-op when off. */
void cigprop_skin_capture(uint32_t obj, uint32_t skel);

/* Human update probe seam: node + whether it routed as the player. */
void cigprop_probe_node(uint32_t node, int is_player);

/* Scheduler seam (runtime/src/igi_cigarette.c): the scheduler forced
 * clip 96 / interrupted to 97 on this soldier node, so the prop does
 * not depend on the Human probe ever seeing the soldier. No-op when
 * cig_prop=0. Clip times: shim/include/cig_timing.h. */
void cigprop_scheduler_start(uint32_t node);
void cigprop_scheduler_alert(uint32_t node);

/* Per presented frame (render_gl.c render_present, before overlays):
 * advances particles/throw, builds geometry, queues the backend draw. */
void cigprop_frame(void);

#endif
