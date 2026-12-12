/* Stage-1/2 active ragdoll (runtime/src/igi_ragdoll.c). igi.cfg
 * ragdoll=0 off (default), 1 diagnostics (host sim, zero guest
 * writes), 2 palette writeback. */
#ifndef IGI_RAGDOLL_H
#define IGI_RAGDOLL_H
#include <stdint.h>
struct Ctx;
void igi_ragdoll_probe(struct Ctx *c, uint32_t func, uint32_t sp);
/* skin_mesh entry, before any skinning reads the palette. */
void igi_ragdoll_skin_capture(uint32_t mesh, uint32_t desc,
                              uint32_t skel, uint32_t rigid);
/* Read-only world-sighting diagnostics, called at mesh_raycast /
 * static_draw entry before NATIVE_ENTRY. Inert when ragdoll=0. */
void igi_ragdoll_world_raycast_capture(uint32_t esp);
void igi_ragdoll_world_static_capture(uint32_t esp);
#endif
