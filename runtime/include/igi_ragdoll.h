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
/* World sightings, called at mesh_raycast / static_draw entry
 * before NATIVE_ENTRY (statics are the collision registry, raycast
 * is diagnostics). Host reads only. Inert when ragdoll=0. */
void igi_ragdoll_world_raycast_capture(uint32_t esp);
void igi_ragdoll_world_static_capture(uint32_t esp);
/* Visibility: bounding-sphere radius for an object about to be
 * tested against the view volume (site 0 = object_cull 0x4D0510,
 * 1 = mesh_draw 0x4A1570). Returns retail_units unchanged except
 * for a known sim_on corpse in ragdoll=2, where the sphere is grown
 * host-side to cover the simulated body the palette actually draws.
 * No guest field is written; the caller passes the result to the
 * guest's own sphere test, so the inside flag stays guest-computed.
 * Inert when ragdoll=0. */
float igi_ragdoll_cull_radius(uint32_t obj, float retail_units,
                              uint32_t ret_addr, int site);
void igi_ragdoll_cull_result(uint32_t obj, int site, int outside);
/* Read-only: terrain_collect listed this object (kind 4/5). */
void igi_ragdoll_collect_capture(uint32_t obj, uint32_t kind);
#endif
