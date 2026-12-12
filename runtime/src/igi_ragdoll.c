/* Stage-1/2/3 Euphoria-style active ragdoll: our own behaviour recreation
 * (literal Euphoria is proprietary middleware; no 1:1 is claimed, and
 * "no glitches" is the acceptance bar, not a guarantee). Solver:
 * runtime/include/ragdoll_solver.h, host-proven by
 * tools/ragdoll_solver_test.c. This file is only the seams.
 *
 * igi.cfg ragdoll=0 (default, fully inert) / 1 diagnostics (registry,
 * binding, death detection and the host sim run and log; ZERO guest
 * writes) / 2 writeback (the sim pose is written into the bound dead
 * skeleton's palette at skin_mesh entry, every call). Unproven guest
 * behaviour stays behind =2 and every gate fails closed to retail.
 *
 * Stage 2 gameplay: stationary crumple (gravity untouched, moving
 * soldiers unchanged) and a damage-class impulse (restrained at
 * ratio<=1, capped overkill extension only if the guest preserves
 * overkill Damage; no weapon is identified). The solver also gained
 * generic world colliders. Stage 3 feeds real world geometry:
 * render triangles (LOD slot 0) of static_draw objects, decoded
 * host-side from the guest vertex/face-group arrays native_mesh.c
 * already reads, extracted around the corpse at sim start and on
 * bounded refresh, double-sided in the solver with the latched
 * ground kept (terrain is NOT triangles yet). It also grows the
 * host-side culling sphere of a sim_on corpse to the body the
 * palette draws, in object_cull/mesh_draw only, no guest field
 * written. Corpse
 * lifetime, would-push solidity, world sightings and clip deltas are
 * read-only diagnostics for the same reason: no retail despawn timer,
 * safe player-position write, or weapon identity exists in the seams.
 * Limb sinking: measured visual-envelope contact tracks (the mesh
 * was 3-7 cm proud of the old capsules) with dense edge sampling, a
 * sleep penetration gate, trunk-only seed-inside, registry refresh,
 * nearest-triangle selection and a clamped planted-feet plane raise.
 * Limits in game: latched ground plane for terrain (slopes still sink
 * uphill / float downhill; terrain triangles are their own pass),
 * static render triangles only (no dynamic/mesh_draw
 * props, bent objects, humans, or anything never submitted to
 * static_draw this mission; LOD slot 0 content is device-unproven),
 * no hit body part, corpses not solid, our 90 s
 * writeback hand-back unchanged, max 2 awake sims.
 *
 * Seams (same evidence as igi_cigarette.c / cigprop.c): soldiers from
 * the HumanSoldier probe 0x45CF90, death polled from the player tick
 * 0x454EE0 (a dead soldier may stop ticking), palettes at skin_mesh
 * entry before skinning reads them. skin_mesh arg 2 is a mesh
 * descriptor, not the node, so binding is positional while alive --
 * tight (<0.75 m horizontal) and unique (0.5 m margin), unlike the
 * cigarette prop's 3 m claim -- and the skel address is kept after
 * death with no shape gate (a fallen body fails upright gates).
 * skin_mesh's rigid flag selects only the vertex transform; the
 * skeleton palette is the same either way, so rigid (LOD) calls bind
 * and refresh snapshots too, gated by palette_seed_ok() -- the same
 * translation geometry rd_init() demands -- rather than by the flag.
 * The solver runs in a local frame (float32 at absolute z ~42581 m
 * has ~4 mm spacing, which fed every stage-1 sim energy until it
 * went INVALID); positions are converted back with rd_to_world_d()
 * for logs and rd_body_map_d() for writeback.
 * Writeback applies each rigid body's world delta since seed to the
 * exact seed palette (T mapped, R pre-multiplied), so the unproven
 * bone-local frame convention is never guessed. +3318 is read only. */
#include "igi_ragdoll.h"
#include "ragdoll_solver.h"

#include "recomp.h"
#include "render.h"
#include "runtime.h"
#include "vita_settings.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define HOOK_PLAYER_UPDATE  0x00454EE0u
#define HOOK_SOLDIER_UPDATE 0x0045CF90u
#define HUMAN_TYPE       0x1Cu
#define HUMAN_POS        0x20u   /* double[3], engine units, z = pelvis */
#define HUMAN_MODELS     0x6Cu
#define HUMAN_TEAM       252u
#define HUMAN_DAMAGE     0x254u
#define HUMAN_MAX_HEALTH 0x258u
#define HUMAN_DEAD_FLAG  0x2F4u  /* bit 0x20000 */
#define HUMAN_STATE      764u
#define HUMAN_ACTIVE     3318u   /* read only, never write */
#define HUMAN_SKELETON   3320u
#define HUMAN_DEAD_BYTE  0xCF5u
#define HUMAN_SIZE       0xD20u
#define TASK_TYPES       0x00AF5EE0u
#define TASK_TYPE_COUNT  0x180u
#define SKEL_BONES       0x08u
#define BONE_SIZE        0x84u
#define BONE_T           0x18u   /* T float[3] units, rotation rows +0x24 */
#define G_CAM_POS        0x00BCAB08u
#define G_UNIT           0x00BCABECu
#define UNITS_PER_METRE  4096.0
#define MAX_SOLDIERS     48
#define MAX_AWAKE        2
#define CORPSE_KEEP_S    90.0
#define BIND_MAX_M       0.75
#define BIND_MARGIN_M    0.50
#define WG_OBJS_MAX      48
#define WG_CAND_MAX      64

typedef struct Soldier {
    uint32_t node, skel;
    int32_t team, state, skeleton;
    double pos[3], vel[3], last_seen, pos_at;
    float damage_prev;
    int seen_alive, dead, sim_on, sim_failed;
    double death_at, sample_at;
    unsigned ticks_post;
    /* Last-alive snapshot: raw palette (T engine units + R rows) and
     * the world origin it was relative to, metres. */
    float palette[RD_BONES][12], origin[3];
    int have_snapshot, snapshot_rigid;
    double snapshot_at;
    unsigned refresh_ok, refresh_reject;
    int corpse_marks, corpse_state, corpse_active;
    RdSim sim;
    float last_write[RD_BONES][12];
    int have_write;
    unsigned skin_calls, rigid_calls, writes, write_skips;
    double last_skin_at, solid_log_at;
    unsigned skin_at_death;
    float damage_last;
    int solid_logs;
    double census_at;
    uint32_t census_mesh, census_desc, census_rigid;
    int census_nverts, census_dead, census_sim, census_valid;
    /* World-collision cache identity (triangles live in the pool
     * mesh attached to sim; see wg_build). */
    double wg_centre[3], wg_at;
    int wg_objs[WG_OBJS_MAX], wg_objs_n, wg_zero_logs;
    unsigned wg_versions[WG_OBJS_MAX];
    int wg_dropped[16], wg_dropped_n;
    unsigned wg_generation;       /* registry generation at last build */
    /* Candidate signature of the last actual build (registry index +
     * snapshot version, sorted by index): a registry/changed/zero
     * refresh whose nearby candidates are identical extracts nothing.
     * The global generation bumps for ANY new/moving static anywhere
     * in the mission, so without this a door 200 m away rebuilt the
     * whole triangle cache every 0.5 s. */
    int wg_sig_ids[WG_CAND_MAX], wg_sig_n, wg_sig_valid;
    unsigned wg_sig_versions[WG_CAND_MAX];
    double vis_need_m, vis_need_node[3];
    int vis_need_valid;
    /* Visibility diagnostics (see igi_ragdoll_cull_radius). */
    unsigned vis_cull[2], vis_outside[2], vis_collect;
    uint32_t vis_kind;
    double vis_cull_at[2], vis_collect_at;
    int vis_seen, vis_gap_logged, vis_logs;
} Soldier;
static unsigned vis_gaps;

static Soldier soldiers[MAX_SOLDIERS];
static uint32_t player_node;
static double player_pos[3];
static int have_player_pos;
static double game_time, last_wall, step_acc, census_at;
static int last_mode = -1;
/* Census counters are per-interval: reset after each census log and
 * on mission reset, so a line says what happened in its own 10 s. */
static unsigned cen_skins, cen_shape, cen_world, cen_ambig, cen_far, cen_player;
static unsigned cen_palette, cen_binds, cen_binds_rigid, cen_shape_near;
static unsigned cen_dead_near, cen_refresh_ok, cen_refresh_reject;
static int reject_logs, shape_near_logs;
/* Perf instrumentation (1 s interval, logged only while a sim is
 * awake or a build ran): solver vs extraction split, worst player
 * tick, steps/tick, dropped accumulator time, builds vs signature
 * skips. clock_gettime per step round and per build only. */
static double perf_tick_solver_ms, perf_tick_extract_ms;
static double perf_solver_ms, perf_extract_ms, perf_worst_tick_ms;
static double perf_worst_solver_ms, perf_worst_extract_ms;
static double perf_dropped_s, perf_at;
static unsigned perf_steps, perf_builds, perf_skipped, perf_ticks;
static unsigned perf_cache_detections;  /* solver contact-cache rebuilds */
static int perf_max_awake, perf_max_steps, perf_max_tris;
static void census_counters_reset(void)
{
    cen_skins = cen_shape = cen_world = cen_ambig = cen_far = cen_player = 0;
    cen_palette = cen_binds = cen_binds_rigid = cen_shape_near = 0;
    cen_dead_near = cen_refresh_ok = cen_refresh_reject = 0;
}

static int mode(void) { return vita_setting_get(VS_RAGDOLL); }
static double now_wall(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec / 1e9;
}
static int guest_ok(uint32_t a, uint32_t n)
{ return a >= 0x10000u && a + n >= a && a + n < g_guest_mem_size; }
static uint32_t find_task_type(const char *name)
{
    for (uint32_t i = 0; i < TASK_TYPE_COUNT; i++) {
        uint32_t e = TASK_TYPES + i * 0x30u, n = RD32(e);
        if (RD8(e + 0x25u) && n >= GUEST_IMAGE_BASE && n < g_guest_mem_size &&
            strncmp((const char *)g_mem + n, name, 64) == 0)
            return i;
    }
    return 0xFFFFu;
}
static uint32_t soldier_type(void)
{
    static uint32_t t = 0xFFFFu;
    if (t == 0xFFFFu) t = find_task_type("HumanSoldier");
    return t;
}
static uint32_t player_type(void)
{
    static uint32_t t = 0xFFFFu;
    if (t == 0xFFFFu) t = find_task_type("HumanPlayer");
    return t;
}
static int node_alive(uint32_t node)
{
    if (RD8(node + HUMAN_DEAD_BYTE) || (RD32(node + HUMAN_DEAD_FLAG) & 0x20000u))
        return 0;
    float max = (float)RDF32(node + HUMAN_MAX_HEALTH);
    float dmg = (float)RDF32(node + HUMAN_DAMAGE);
    return !(max > 0.0f && dmg >= max);
}
static Soldier *soldier_for(uint32_t node, int create)
{
    Soldier *free_slot = NULL, *oldest = NULL;
    for (int i = 0; i < MAX_SOLDIERS; i++) {
        if (soldiers[i].node == node) return &soldiers[i];
        if (!soldiers[i].node && !free_slot) free_slot = &soldiers[i];
        if (!soldiers[i].sim_on &&
            (!oldest || soldiers[i].last_seen < oldest->last_seen))
            oldest = &soldiers[i];
    }
    if (!create || (!free_slot && !oldest)) return NULL;
    Soldier *s = free_slot ? free_slot : oldest;
    memset(s, 0, sizeof(*s));
    s->node = node;
    return s;
}
static void read_pos(uint32_t node, double p[3])
{
    for (int i = 0; i < 3; i++)
        p[i] = RDF64(node + HUMAN_POS + 8u * (uint32_t)i) / UNITS_PER_METRE;
}

/* ---- stage-2 diagnostics + stage-3 world geometry -------------------
 * Everything below is host state plus bounded guest READS. No guest
 * function is called and no guest byte is written here, so ragdoll=1
 * stays zero guest writes overall and ragdoll=0 never reaches it.
 * Why the rest is diagnostics and not features: no retail corpse
 * timer/removal condition, no safe player-position write, no proven
 * collision-record/raycast parameters, and no weapon identity exist
 * in this repo. Render triangles are the exception: their decoder
 * is proven by native_mesh.c, so statics collide for real below. */

static void type_name_buf(uint32_t type, char out[33])
{
    int n = 0;
    if (type < TASK_TYPE_COUNT) {
        uint32_t e = TASK_TYPES + type * 0x30u;
        if (guest_ok(e, 0x30u) && RD8(e + 0x25u)) {
            uint32_t a = RD32(e);
            if (a >= GUEST_IMAGE_BASE && guest_ok(a, 32u))
                for (int i = 0; i < 32; i++) {
                    unsigned ch = RD8(a + (uint32_t)i);
                    if (ch < 32u || ch > 126u) break;
                    out[n++] = (char)ch;
                }
        }
    }
    if (!n) out[n++] = '?';
    out[n] = '\0';
}

/* World sightings: mesh_raycast (0x4C1840) and static_draw (0x49DF60)
 * entry arguments, observed before NATIVE_ENTRY so a declined native
 * path (and, for statics, the frustum cull) still counts: a wall
 * submitted once this mission stays registered when the camera turns
 * away. Fixed hash registry, bounded probing, counters plus an
 * identity/transform snapshot at most once a second per static in
 * the hot path, no hot-path logging, no triangle copying here.
 * Cached addresses are never trusted blindly: extraction revalidates
 * type+model and the whole chain before reading geometry. Raycast
 * sightings stay diagnostics only (unclassified population); only
 * static_draw objects are collision sources. */
#define WORLD_OBJS 2048
#define WORLD_CALLERS 32
typedef struct WorldObj {
    uint32_t obj, type, a4;
    double pos[3], last_seen;
    int seen;              /* 1 raycast, 2 static_draw */
    int tris, coll_idx, m28;
    unsigned calls;
    /* Static snapshot: model obj+0x6C, raw origin obj+0x20 (double
     * engine units -- metres would lose the double discipline),
     * rotation rows obj+0x70, scale obj+0x98. version bumps only
     * when the snapshot actually changes (moving statics). */
    uint32_t model;
    double origin_u[3], snap_at;
    float rot[9], scale[3];
    unsigned version;
    int snapshot;
} WorldObj;
typedef struct WorldCaller {
    uint32_t ret;
    unsigned calls, valid_on_entry;
    int seg_min, seg_max, cls_first, coll_first, surf_first;
    unsigned cls_varies, coll_varies, surf_varies;
    double seg_len_max;
} WorldCaller;
static WorldObj world_objs[WORLD_OBJS];
static WorldCaller world_callers[WORLD_CALLERS];
static int world_callers_n;
static unsigned world_ray_calls, world_static_calls, world_overflow, world_rejects;
static unsigned world_generation;  /* bumps on any new/changed static snapshot */

static WorldObj *world_obj_for(uint32_t obj, int create)
{
    unsigned h = (obj * 2654435761u) >> 21;
    for (int i = 0; i < 32; i++) {
        WorldObj *w = &world_objs[(h + (unsigned)i) % WORLD_OBJS];
        if (w->obj == obj) return w;
        if (!w->obj) {
            if (!create) return NULL;
            memset(w, 0, sizeof(*w));
            w->obj = obj; w->tris = -1; w->coll_idx = -1; w->m28 = -1;
            return w;
        }
    }
    world_overflow++;
    return NULL;
}
/* The proven native_raycast.c chain, read-only, every step bounded:
 * models obj+0x6C, index obj+0xA4, m=models[idx], mesh=*( *(m+0xC)+0xC ),
 * mesh+0x28, collision records mesh+0x2C + (idx<<5), tri count coll+0. */
static void world_chain(WorldObj *w, int coll_idx)
{
    w->type = RD16(w->obj + HUMAN_TYPE);
    w->a4 = RD32(w->obj + 0xA4u);
    read_pos(w->obj, w->pos);
    uint32_t models = RD32(w->obj + HUMAN_MODELS);
    if (w->a4 > 255u || coll_idx < 0 || coll_idx > 15 ||
        !guest_ok(models, (w->a4 + 1u) * 4u)) return;
    uint32_t m = RD32(models + w->a4 * 4u);
    if (!guest_ok(m, 0x10u)) return;
    uint32_t inner = RD32(m + 0xCu);
    if (!guest_ok(inner, 0x10u)) return;
    uint32_t mesh = RD32(inner + 0xCu);
    if (!guest_ok(mesh, 0x30u)) return;
    w->m28 = RD32(mesh + 0x28u) != 0;
    uint32_t base = RD32(mesh + 0x2Cu);
    uint32_t coll = base + ((uint32_t)coll_idx << 5);
    if (!base || coll < base || !guest_ok(coll, 0x20u)) return;
    uint32_t tris = RD32(coll);
    w->tris = tris <= 1000000u ? (int)tris : -2;
    w->coll_idx = coll_idx;
}
/* Identity/transform snapshot of one static. An address reused as a
 * different type/model restarts as a new object (diagnostics and all)
 * instead of colliding with the previous object's transform. */
static void world_snapshot(WorldObj *w)
{
    uint32_t type = RD16(w->obj + HUMAN_TYPE);
    uint32_t model = RD32(w->obj + HUMAN_MODELS);
    if (w->snapshot && (type != w->type || model != w->model)) {
        uint32_t obj = w->obj; unsigned calls = w->calls;
        memset(w, 0, sizeof(*w));
        w->obj = obj; w->calls = calls; w->seen = 2;
        w->tris = -1; w->coll_idx = -1; w->m28 = -1;
    }
    double origin[3]; float rot[9], scale[3];
    for (int k = 0; k < 3; k++) {
        origin[k] = RDF64(w->obj + HUMAN_POS + 8u * (uint32_t)k);
        scale[k] = (float)RDF32(w->obj + 0x98u + 4u * (uint32_t)k);
    }
    for (int k = 0; k < 9; k++)
        rot[k] = (float)RDF32(w->obj + 0x70u + 4u * (uint32_t)k);
    int changed = !w->snapshot || type != w->type || model != w->model ||
                  memcmp(origin, w->origin_u, sizeof(origin)) ||
                  memcmp(rot, w->rot, sizeof(rot)) ||
                  memcmp(scale, w->scale, sizeof(scale));
    w->type = type; w->model = model;
    memcpy(w->origin_u, origin, sizeof(origin));
    memcpy(w->rot, rot, sizeof(rot));
    memcpy(w->scale, scale, sizeof(scale));
    read_pos(w->obj, w->pos);
    w->snap_at = game_time; w->snapshot = 1;
    if (changed) { w->version++; world_generation++; }
}
void igi_ragdoll_world_raycast_capture(uint32_t esp)
{
    /* Raycast sightings are pure diagnostics (collision sources are
     * statics only) and mesh_raycast is a hot AI/LOS path: mode 1. */
    if (mode() != 1 || !guest_ok(esp, 12u)) return;
    uint32_t ret = RD32(esp), obj = RD32(esp + 4u), q = RD32(esp + 8u);
    if (!guest_ok(obj, 0xA8u) || !guest_ok(q, 0x24u)) { world_rejects++; return; }
    world_ray_calls++;
    int seg_n = (int32_t)RD32(q + 8u);
    int cls = RD8(q + 0xCu), coll = (int32_t)RD32(q + 0x14u);
    int surf = RD32(q + 0x18u) != 0;
    WorldCaller *c = NULL;
    for (int i = 0; i < world_callers_n; i++)
        if (world_callers[i].ret == ret) { c = &world_callers[i]; break; }
    if (!c && world_callers_n < WORLD_CALLERS) {
        c = &world_callers[world_callers_n++];
        memset(c, 0, sizeof(*c));
        c->ret = ret; c->seg_min = c->seg_max = seg_n;
        c->cls_first = cls; c->coll_first = coll; c->surf_first = surf;
    }
    if (c) {
        c->calls++;
        if (seg_n < c->seg_min) c->seg_min = seg_n;
        if (seg_n > c->seg_max) c->seg_max = seg_n;
        c->cls_varies += cls != c->cls_first;
        c->coll_varies += coll != c->coll_first;
        c->surf_varies += surf != c->surf_first;
        uint32_t res = RD32(q + 0x20u);
        if (guest_ok(res, 0x70u) && RD32(res + 0x58u)) c->valid_on_entry++;
        if ((c->calls & 63u) == 1u) {   /* sampled, not per hot call */
            uint32_t a = RD32(q), b = RD32(q + 4u);
            if (guest_ok(a, 24u) && guest_ok(b, 24u)) {
                double d[3], l = 0.0;
                for (int k = 0; k < 3; k++) {
                    d[k] = (RDF64(b + 8u*(uint32_t)k) - RDF64(a + 8u*(uint32_t)k))
                         / UNITS_PER_METRE;
                    l += d[k] * d[k];
                }
                l = sqrt(l);
                if (isfinite(l) && l > c->seg_len_max) c->seg_len_max = l;
            }
        }
    }
    WorldObj *w = world_obj_for(obj, 1);
    if (!w) return;
    w->calls++; w->last_seen = game_time;
    if (!(w->seen & 1)) { w->seen |= 1; world_chain(w, coll); }
}
void igi_ragdoll_world_static_capture(uint32_t esp)
{
    if (!mode() || !guest_ok(esp, 8u)) return;
    uint32_t ref = RD32(esp + 4u);
    if (!guest_ok(ref, 4u)) { world_rejects++; return; }
    uint32_t obj = RD32(ref);
    if (!guest_ok(obj, 0xF0u)) { world_rejects++; return; }
    world_static_calls++;
    WorldObj *w = world_obj_for(obj, 1);
    if (!w) return;
    w->calls++; w->last_seen = game_time;
    if (!(w->seen & 2)) {
        int had_ray = w->seen & 1;
        w->seen |= 2;
        world_snapshot(w);
        /* Record 0 is a diagnostics probe only, not an assumed correct
         * collision index; gameplay uses render triangles below. */
        if (!had_ray) world_chain(w, 0);
    } else if (game_time - w->snap_at >= 1.0) {
        world_snapshot(w);      /* moving statics track, 1 s throttle */
        if (w->tris == -1 && !(w->seen & 1)) world_chain(w, 0);
    }
}
static void world_census(void)
{
    int ray = 0, st = 0, both = 0, with_tris = 0, stale = 0, checked = 0;
    for (int i = 0; i < WORLD_OBJS; i++) {
        WorldObj *w = &world_objs[i];
        if (!w->obj) continue;
        ray += (w->seen & 1) != 0; st += (w->seen & 2) != 0;
        both += w->seen == 3; with_tris += w->tris > 0;
        if (checked < 32) {   /* bounded staleness sample, reads only */
            checked++;
            if (!guest_ok(w->obj, 0xA8u) || RD16(w->obj + HUMAN_TYPE) != w->type)
                stale++;
        }
    }
    rt_log("ragdoll-world: ray_calls=%u static_calls=%u callers=%d objs_ray=%d "
           "objs_static=%d overlap=%d with_coll_tris=%d overflow=%u rejects=%u "
           "stale_sample=%d/%d (collision source=static render tris)",
           world_ray_calls, world_static_calls, world_callers_n, ray, st, both,
           with_tris, world_overflow, world_rejects, stale, checked);
    for (int i = 0; i < world_callers_n && i < 8; i++) {
        WorldCaller *c = &world_callers[i];
        rt_log("ragdoll-world: caller ret=%08x calls=%u seg_n=%d..%d class=%d"
               "(varies %u) coll_idx=%d(varies %u) surface=%d(varies %u) "
               "seg_len_max_sampled=%.1fm result_valid_on_entry=%u",
               c->ret, c->calls, c->seg_min, c->seg_max, c->cls_first,
               c->cls_varies, c->coll_first, c->coll_varies, c->surf_first,
               c->surf_varies, c->seg_len_max, c->valid_on_entry);
    }
}
static void world_nearest(const double p[3])
{
    int within5 = 0, within10 = 0, within20 = 0, n = 0;
    WorldObj *best[8]; double bd[8];
    for (int i = 0; i < WORLD_OBJS; i++) {
        WorldObj *w = &world_objs[i];
        if (!w->obj || !isfinite(w->pos[0]+w->pos[1]+w->pos[2])) continue;
        double d = hypot(w->pos[0]-p[0], w->pos[1]-p[1]);
        within5 += d <= 5.0; within10 += d <= 10.0; within20 += d <= 20.0;
        if (n == 8 && d >= bd[7]) continue;
        int j = n < 8 ? n++ : 7;
        while (j > 0 && bd[j-1] > d) { bd[j] = bd[j-1]; best[j] = best[j-1]; j--; }
        bd[j] = d; best[j] = w;
    }
    rt_log("ragdoll-world: corpse objects within 5/10/20m=%d/%d/%d nearest=%d",
           within5, within10, within20, n);
    for (int i = 0; i < n; i++) {
        char name[33]; type_name_buf(best[i]->type, name);
        rt_log("ragdoll-world: near obj=%08x type=%u:%s dist=%.1fm tris=%d "
               "coll_idx=%d a4=%u m28=%d seen=%s age=%.1fs pos=%.1f,%.1f,%.1f",
               best[i]->obj, best[i]->type, name, bd[i], best[i]->tris,
               best[i]->coll_idx, best[i]->a4, best[i]->m28,
               best[i]->seen == 3 ? "both" : best[i]->seen & 1 ? "ray" : "static",
               game_time - best[i]->last_seen,
               best[i]->pos[0], best[i]->pos[1], best[i]->pos[2]);
    }
}

/* ---- world collision: render triangles of static_draw objects -------
 * Decoder proven by native_mesh.c (the software mesh renderer reads
 * the same geometry block in plain guest memory) and native_static.c:
 * chain model[0] -> +0xC -> +0xC = mesh, mesh+0x20 type 0/3,
 * mesh+0x24 geom, geom+0 primitive (4 = triangle list, gated),
 * vertex count/array/stride and the face-group chain per type below,
 * group vertex base into the guest vertex array (NOT the D3D VB
 * base), cnt/3 triangles. LOD slot 0 only: the canonical mesh
 * object_cull bounds and mesh_draw renders, no guest LOD call; what
 * slot 0 contains versus the drawn LOD is the main device risk.
 * Transform as static_draw draws it: origin + R . (scale . v),
 * per-axis scale for both types, double all the way into the local
 * sim frame (absolute float32 would re-import the PR #40 ulp bug).
 * Transparent groups are INCLUDED and tagged (chain-link fences and
 * glass live there, native_tquad.c; foliage cards become solid,
 * bounded by the region clip), untextured groups included and
 * tagged, humans and the corpse's own node excluded, children not
 * walked (unclassified), mesh_draw/bend/terrain not sources.
 * Terrain keeps the latched plane: slopes fail soft onto it.
 * Every deref guest_ok, every count capped, any gate failure skips
 * and counts -- never clamped into something else, never fails the
 * sim (fallback is PR #41 behaviour: latched plane only).
 *
 * Memory: RdSim embeds no triangles. A pool of 4 caller-owned
 * RdTriMesh serves at most 2 awake sims plus the most recent settled
 * corpses; settled sim_on corpses can outnumber the pool (90 s
 * keep), so claiming may detach the OLDEST SLEEPING corpse, which
 * keeps its pose and latched ground -- a sleeping body is not
 * re-simulated (no wake path exists), so nothing can pass a wall
 * because of it. Awake sims are never evicted. */
#define WG_POOL         4
#define WG_REGION_XY    7.0     /* m half-extent: 3 m travel refresh +
                                 * one tick of travel + limb reach +
                                 * margin; 10 m only fed the BVH far
                                 * triangles no limb could reach
                                 * before the next refresh */
#define WG_REGION_ZLO   (-4.0)  /* local z, latched ground = 0 */
#define WG_REGION_ZHI   7.0
#define WG_GROUPS_MAX   512
#define WG_VERTS_MAX    32768u
#define WG_EXAMINED_MAX 65536
#define WG_BUF_MAX      8192    /* extracted before nearest selection */
#define WG_OBJ_TRIS_MAX 1536    /* one building cannot spend the cache */
#define WG_OBJ_EXAMINED_MAX 8192
static RdTriMesh wg_pool[WG_POOL];
static Soldier *wg_owner[WG_POOL];
static RdTriangle wg_buf[WG_BUF_MAX];   /* one build at a time, game thread */
static int wg_flags[WG_BUF_MAX];        /* 1 transparent, 2 untextured */
static RdTriangle wg_sel[RD_TRI_MAX];
static int wg_sel_flags[RD_TRI_MAX], wg_sel_idx[WG_BUF_MAX];
static double wg_sel_score[WG_BUF_MAX];

typedef struct WgStats {
    int registry, registry_static, objs_near, objs, examined;
    int chain_rejects, prim_rejects, tri_rejects, overflow;
    int nonunit_scale, seed_inside;
    int cand, cand_dropped, objs_skipped, extracted, obj_caps;
    int region_rejects, edge_rejects, degenerate_rejects;
    int groups_trunc, verts_rejects, radius_rejects;
    char seed_ids[96];
} WgStats;
typedef struct WgCand {
    WorldObj *w;
    uint32_t mesh, geom;
    int mesh_type;
    double surf;                /* dist(centre, corpse) - radius, m */
    double key, radius;         /* clamped surf; smaller wins ties */
} WgCand;

static int wg_claim(Soldier *s)
{
    if (s->sim.tri_mesh) return 1;
    int free_slot = -1, oldest = -1;
    for (int i = 0; i < WG_POOL; i++) {
        Soldier *o = wg_owner[i];
        if (o && (!o->sim_on || o->sim.tri_mesh != &wg_pool[i])) {
            if (o->sim.tri_mesh == &wg_pool[i])
                rd_attach_tri_mesh(&o->sim, NULL);
            o = wg_owner[i] = NULL;         /* stopped/reset/reused */
        }
        if (!o) { if (free_slot < 0) free_slot = i; }
        else if (o->sim.sleeping &&
                 (oldest < 0 || o->death_at < wg_owner[oldest]->death_at))
            oldest = i;
    }
    int i = free_slot >= 0 ? free_slot : oldest;
    if (i < 0) return 0;                    /* all awake: cannot happen at 2 */
    if (wg_owner[i]) {
        rt_log("ragdoll-world: pool evict sleeping node=%08x age=%.1fs "
               "(pose+ground kept, sleeping is not re-simulated)",
               wg_owner[i]->node, game_time - wg_owner[i]->death_at);
        rd_attach_tri_mesh(&wg_owner[i]->sim, NULL);
    }
    wg_owner[i] = s;
    rd_attach_tri_mesh(&s->sim, &wg_pool[i]);
    return 1;
}
/* One mesh-local point (engine units) -> local sim frame, metres.
 * Double throughout; float only in rd_from_world_d's result. */
static int wg_point(const WorldObj *w, const RdSim *s, const double v_in[3],
                    double out[3])
{
    double v[3], world_m[3];
    for (int k = 0; k < 3; k++) {
        v[k] = v_in[k] * (double)w->scale[k];
        if (!isfinite(v[k]) || fabs(v[k]) > 500.0 * UNITS_PER_METRE) return 0;
    }
    for (int r = 0; r < 3; r++)
        world_m[r] = (w->origin_u[r]
            + (double)w->rot[3*r]   * v[0]
            + (double)w->rot[3*r+1] * v[1]
            + (double)w->rot[3*r+2] * v[2]) / UNITS_PER_METRE;
    RdVec l = rd_from_world_d(s, world_m);
    out[0] = l.x; out[1] = l.y; out[2] = l.z;
    return isfinite(l.x + l.y + l.z);
}
/* Revalidate one registry static and walk to its slot-0 geometry.
 * Transform sanity (finite origin, scale 0.02..20, rotation rows
 * near unit) is what makes a stale/reused address fail closed
 * instead of producing a kilometre-wide invisible wall. */
static int wg_chain(WorldObj *w, WgCand *c, WgStats *st)
{
    if (!w->snapshot || !guest_ok(w->obj, 0xF0u) ||
        RD16(w->obj + HUMAN_TYPE) != w->type ||
        RD32(w->obj + HUMAN_MODELS) != w->model) { st->chain_rejects++; return 0; }
    for (int k = 0; k < 3; k++) {
        double row = 0.0;
        if (!isfinite(w->origin_u[k]) || !isfinite(w->scale[k]) ||
            fabsf(w->scale[k]) < 0.02f || fabsf(w->scale[k]) > 20.0f) {
            st->chain_rejects++; return 0;
        }
        for (int j = 0; j < 3; j++) {
            double r = w->rot[3*k+j];
            if (!isfinite(r)) { st->chain_rejects++; return 0; }
            row += r * r;
        }
        if (row < 0.64 || row > 1.5625) { st->chain_rejects++; return 0; }
    }
    uint32_t model = w->model;
    if (!guest_ok(model, 0x40u) || !RD16(model + 0x3Cu)) { st->chain_rejects++; return 0; }
    uint32_t lod0 = RD32(model);
    if (!guest_ok(lod0, 0x14u)) { st->chain_rejects++; return 0; }
    uint32_t inner = RD32(lod0 + 0xCu);
    if (!guest_ok(inner, 0x10u)) { st->chain_rejects++; return 0; }
    uint32_t mesh = RD32(inner + 0xCu);
    if (!guest_ok(mesh, 0x40u)) { st->chain_rejects++; return 0; }
    uint32_t type = RD32(mesh + 0x20u), geom = RD32(mesh + 0x24u);
    if ((type != 0 && type != 3) || !guest_ok(geom, 0x34u)) {
        st->chain_rejects++; return 0;
    }
    if (RD32(geom) != 4u) { st->prim_rejects++; return 0; }  /* TRIANGLES */
    c->w = w; c->mesh = mesh; c->geom = geom; c->mesh_type = (int)type;
    return 1;
}
/* 1 accept, 0 region, -1 edge >50 m, -2 degenerate (logged apart:
 * a dropped 50 m floor slab and an out-of-region triangle are very
 * different device stories). */
static int wg_tri_accept(const RdTriangle *t, const double c[3])
{
    double lo[3], hi[3];
    for (int k = 0; k < 3; k++) {
        lo[k] = hi[k] = rd_comp(t->v[0], k);
        for (int i = 1; i < 3; i++) {
            double q = rd_comp(t->v[i], k);
            if (q < lo[k]) lo[k] = q;
            if (q > hi[k]) hi[k] = q;
        }
    }
    if (hi[0] < c[0]-WG_REGION_XY || lo[0] > c[0]+WG_REGION_XY ||
        hi[1] < c[1]-WG_REGION_XY || lo[1] > c[1]+WG_REGION_XY ||
        hi[2] < WG_REGION_ZLO || lo[2] > WG_REGION_ZHI) return 0;
    RdVec e1 = rd_sub(t->v[1], t->v[0]), e2 = rd_sub(t->v[2], t->v[0]);
    RdVec e3 = rd_sub(t->v[2], t->v[1]);
    if (rd_dot(e1, e1) > 2500.0f || rd_dot(e2, e2) > 2500.0f ||
        rd_dot(e3, e3) > 2500.0f) return -1;   /* squared: no sqrts */
    return rd_len(rd_cross(e1, e2)) > 2e-6f ? 1 : -2;  /* area > 1e-6 m2 */
}
/* Per-object transformed-vertex cache: indexed geometry shares each
 * vertex across ~6 triangles, and wg_point is a double-precision
 * transform, so re-transforming 3 vertices per examined triangle
 * (up to 65536) was most of an extraction spike. On a miss the exact
 * same wg_point arithmetic runs, so output is bit-identical. */
static float wg_vcache[WG_VERTS_MAX][3];
static unsigned wg_vstamp[WG_VERTS_MAX];
static unsigned char wg_vok[WG_VERTS_MAX];
static unsigned wg_vgen;
/* Decode one candidate into wg_buf from n, per-object caps below.
 * Returns triangles added. */
static int wg_extract_obj(const WgCand *c, const RdSim *s, const double ctr[3],
                          int n, WgStats *st)
{
    WorldObj *w = c->w;
    int t3 = c->mesh_type == 3;
    uint32_t geom = c->geom;
    uint32_t nverts = RD32(geom + (t3 ? 0x10u : 0x0Cu));
    uint32_t verts  = RD32(geom + (t3 ? 0x14u : 0x10u));
    uint32_t stride = t3 ? 0x28u : 0x20u;
    uint32_t g      = RD32(geom + (t3 ? 0x1Cu : 0x14u));
    uint32_t hdr    = t3 ? 0x20u : 0x1Cu;
    if (nverts < 3 || nverts > WG_VERTS_MAX ||
        !guest_ok(verts, nverts * stride)) { st->verts_rejects++; return 0; }
    if (fabsf(w->scale[0]-1.0f) > 0.001f || fabsf(w->scale[1]-1.0f) > 0.001f ||
        fabsf(w->scale[2]-1.0f) > 0.001f) st->nonunit_scale++;
    if (++wg_vgen == 0) { memset(wg_vstamp, 0, sizeof(wg_vstamp)); wg_vgen = 1; }
    int added = 0, examined_obj = 0, gi = 0;
    for (; g && gi < WG_GROUPS_MAX; gi++) {
        if (!guest_ok(g, hdr)) break;
        uint32_t ni = RD16(g + 0x0Cu), next = RD16(g + 0x0Eu);
        uint32_t base = RD16(g + (t3 ? 0x14u : 0x12u));
        int flags = (RD16(g + (t3 ? 0x18u : 0x16u)) ? 1 : 0)
                  | (RD16(g + 0x10u) == 0xFFFFu ? 2 : 0);
        if (guest_ok(g + hdr, ni * 2u))
            for (uint32_t i = 0; i + 2 < ni; i += 3) {
                if (added >= WG_OBJ_TRIS_MAX ||
                    examined_obj >= WG_OBJ_EXAMINED_MAX) {
                    st->obj_caps++;
                    return added;
                }
                if (n + added >= WG_BUF_MAX || st->examined >= WG_EXAMINED_MAX) {
                    st->overflow++;
                    return added;
                }
                st->examined++; examined_obj++;
                RdTriangle t; int ok = 1;
                t.friction = -1.0f;
                t.id = (int)(w - world_objs);
                for (int k = 0; k < 3 && ok; k++) {
                    uint32_t vi = base + RD16(g + hdr + 2u * (i + (uint32_t)k));
                    if (vi >= nverts) { ok = 0; break; }
                    if (wg_vstamp[vi] != wg_vgen) {
                        uint32_t a = verts + vi * stride;
                        double v[3], l[3] = { 0, 0, 0 };
                        for (int j = 0; j < 3; j++)
                            v[j] = RDF32(a + 4u * (uint32_t)j);
                        wg_vok[vi] = (unsigned char)wg_point(w, s, v, l);
                        for (int j = 0; j < 3; j++) wg_vcache[vi][j] = (float)l[j];
                        wg_vstamp[vi] = wg_vgen;
                    }
                    ok = wg_vok[vi];
                    t.v[k] = rd_v(wg_vcache[vi][0], wg_vcache[vi][1],
                                  wg_vcache[vi][2]);
                }
                int acc = ok ? wg_tri_accept(&t, ctr) : -2;
                if (acc != 1) {
                    st->tri_rejects++;
                    if (acc == 0) st->region_rejects++;
                    else if (acc == -1) st->edge_rejects++;
                    else st->degenerate_rejects++;
                    continue;
                }
                wg_flags[n + added] = flags;
                wg_buf[n + added++] = t;
            }
        if (next == 0xFFFFu) break;
        g += next + hdr;               /* native_mesh.c group chain */
    }
    if (g && gi >= WG_GROUPS_MAX) st->groups_trunc++;
    return added;
}
/* Seed-inside guard, initial build only. The old any-of-48-points
 * AABB test deleted whole low objects for the sim's life: an 8 cm toe
 * clip into a crate, standing on a lower tread/crate, or a foot in the
 * empty notch of an L/table AABB all made that object non-solid --
 * exactly the crates/steps/barriers a limb rests on. Now only a TRUNK
 * centre (pelvis/spine/chest) truly embedded in a small low object
 * drops it. A toe/hand already through a face stays believed-inside
 * that face (the solver's stated rule), but the crate still collides
 * with every other limb; the sleep penetration gate flags the rest.
 * AABB of the extracted triangles (per-object caps can truncate a
 * larger object, another reason the insets are generous). */
static int wg_seed_inside(const RdSim *s, int n, int added)
{
    if (!added) return 0;
    double lo[3] = { 1e9, 1e9, 1e9 }, hi[3] = { -1e9, -1e9, -1e9 };
    for (int i = n; i < n + added; i++)
        for (int v = 0; v < 3; v++)
            for (int k = 0; k < 3; k++) {
                double q = rd_comp(wg_buf[i].v[v], k);
                if (q < lo[k]) lo[k] = q;
                if (q > hi[k]) hi[k] = q;
            }
    if (hi[0]-lo[0] > 2.5 || hi[1]-lo[1] > 2.5 || hi[2]-lo[2] > 1.0) return 0;
    for (int i = 0; i < 3; i++) {           /* trunk centres only */
        RdVec q = s->b[i].pos;
        if (q.x >= lo[0]+0.12 && q.x <= hi[0]-0.12 &&
            q.y >= lo[1]+0.12 && q.y <= hi[1]-0.12 &&
            q.z >= lo[2] && q.z <= hi[2]-0.12) return 1;
    }
    return 0;
}
static int wg_cand_better(const WgCand *a, const WgCand *b)
{
    return a->key < b->key || (a->key == b->key && a->radius < b->radius);
}
static int wg_sel_cmp(const void *a, const void *b)
{
    double d = wg_sel_score[*(const int *)a] - wg_sel_score[*(const int *)b];
    return d < 0.0 ? -1 : d > 0.0 ? 1 : 0;
}
/* Over the install base, keep the nearest by triangle-AABB
 * distance to the CACHE centre (not the seed pelvis, wrong after
 * travel). The old build extracted in face-group order straight into
 * a 2048 buffer, so one containing building could spend it all on
 * roof/far walls before its floor or any prop, and the solver's own
 * nearest-set eviction never ran. Returns triangles in wg_sel. */
#define WG_INSTALL_BASE (RD_TRI_MAX < 1024 ? RD_TRI_MAX : 1024)  /* far fill */
#define WG_NEAR_M       3.5     /* wall/crate behind the guard lives here */
static int wg_select(int tris, const double ctr[3])
{
    if (tris <= WG_INSTALL_BASE) {
        memcpy(wg_sel, wg_buf, (size_t)tris * sizeof(wg_sel[0]));
        memcpy(wg_sel_flags, wg_flags, (size_t)tris * sizeof(wg_sel_flags[0]));
        return tris;
    }
    for (int i = 0; i < tris; i++) {
        double d2 = 0.0;
        for (int k = 0; k < 3; k++) {
            double lo = 1e9, hi = -1e9;
            for (int v = 0; v < 3; v++) {
                double q = rd_comp(wg_buf[i].v[v], k);
                if (q < lo) lo = q;
                if (q > hi) hi = q;
            }
            double d = ctr[k] < lo ? lo - ctr[k]
                     : ctr[k] > hi ? ctr[k] - hi : 0.0;
            d2 += d * d;
        }
        wg_sel_idx[i] = i; wg_sel_score[i] = d2;
    }
    /* Adaptive cap: every triangle within WG_NEAR_M of the cache
     * centre is kept (up to the solver hard cap), far triangles only
     * fill to WG_INSTALL_BASE. A wall behind the guard is near by
     * construction; anything dropped is >3.5 m away and the 3 m
     * travel refresh rebuilds before the body can reach it. */
    int near_n = 0;
    for (int i = 0; i < tris; i++) near_n += wg_sel_score[i] <= WG_NEAR_M*WG_NEAR_M;
    int target = near_n > WG_INSTALL_BASE ? near_n : WG_INSTALL_BASE;
    if (target > RD_TRI_MAX) target = RD_TRI_MAX;
    if (target > tris) target = tris;
    qsort(wg_sel_idx, (size_t)tris, sizeof(wg_sel_idx[0]), wg_sel_cmp);
    for (int i = 0; i < target; i++) {
        wg_sel[i] = wg_buf[wg_sel_idx[i]];
        wg_sel_flags[i] = wg_flags[wg_sel_idx[i]];
    }
    return target;
}
/* Diagnostic only: highest near-horizontal selected triangle over the
 * pelvis xy, local z in -1..+0.3 m, or -999. Never moves the plane
 * (max nearby floor = tabletops become an invisible floor). */
static double wg_floor_tri_z(int tris, const double ctr[3])
{
    double best = -999.0;
    for (int i = 0; i < tris; i++) {
        const RdTriangle *t = &wg_sel[i];
        RdVec n = rd_norm(rd_cross(rd_sub(t->v[1], t->v[0]),
                                   rd_sub(t->v[2], t->v[0])));
        if (fabsf(n.z) <= 0.8f) continue;
        double lo[2] = { 1e9, 1e9 }, hi[2] = { -1e9, -1e9 }, z = 0.0;
        for (int v = 0; v < 3; v++) {
            z += t->v[v].z / 3.0;
            for (int k = 0; k < 2; k++) {
                double q = rd_comp(t->v[v], k);
                if (q < lo[k]) lo[k] = q;
                if (q > hi[k]) hi[k] = q;
            }
        }
        if (ctr[0] >= lo[0] && ctr[0] <= hi[0] && ctr[1] >= lo[1] &&
            ctr[1] <= hi[1] && z >= -1.0 && z <= 0.3 && z > best) best = z;
    }
    return best;
}
/* Build/refresh one sim's triangle cache around its pelvis. Player
 * tick only, never render. Sort key is CLAMPED surface distance with
 * smaller radius winning ties: unclamped, a containing building
 * (r=30, centre 10 m away, surf -20) beat the crate at his feet
 * (+0.2) and could spend the whole cache first. Extraction buffer
 * and per-object caps are above the solver cap, then wg_select keeps
 * the nearest RD_TRI_MAX. Latched ground always kept. A zero-triangle
 * refresh keeps a previously installed cache instead of clearing it. */
static void perf_extract_done(double t0, int built)
{
    double ms = (now_wall() - t0) * 1000.0;
    perf_tick_extract_ms += ms; perf_extract_ms += ms;
    if (ms > perf_worst_extract_ms) perf_worst_extract_ms = ms;
    if (built) perf_builds++; else perf_skipped++;
}
/* Returns 1 if extraction actually ran, 0 on a signature skip. */
static int wg_build(Soldier *s, int initial, const char *reason)
{
    double t0 = now_wall();
    WgStats st; memset(&st, 0, sizeof(st));
    double ctr[3] = { s->sim.b[0].pos.x, s->sim.b[0].pos.y, s->sim.b[0].pos.z };
    const char *fallback = "none";
    int installed = 0, tris = 0, transparent = 0;
    double floor_z = -999.0;
    if (!wg_claim(s)) {
        fallback = "pool-full";
    } else {
        WgCand cand[WG_CAND_MAX]; int nc = 0;
        for (int i = 0; i < WORLD_OBJS; i++) {
            WorldObj *w = &world_objs[i];
            if (!w->obj) continue;
            st.registry++;
            if (!(w->seen & 2)) continue;
            st.registry_static++;
            if (w->obj == s->node || w->type == soldier_type() ||
                w->type == player_type()) continue;
            int dropped = 0;
            for (int j = 0; j < s->wg_dropped_n; j++)
                dropped |= s->wg_dropped[j] == i;
            if (dropped) continue;
            WgCand c;
            if (!wg_chain(w, &c, &st)) continue;
            double mc[3], centre[3];
            for (int k = 0; k < 3; k++)
                mc[k] = RDF32(c.mesh + 0x30u + 4u * (uint32_t)k);
            double big = fmax(fabs((double)w->scale[0]),
                              fmax(fabs((double)w->scale[1]), fabs((double)w->scale[2])));
            double radius = (double)RDF32(c.mesh + 0x3Cu) * big / UNITS_PER_METRE;
            if (!wg_point(w, &s->sim, mc, centre) || !isfinite(radius) ||
                radius < 0.0 || radius > 120.0) { st.radius_rejects++; continue; }
            double d = sqrt((centre[0]-ctr[0])*(centre[0]-ctr[0]) +
                            (centre[1]-ctr[1])*(centre[1]-ctr[1]) +
                            (centre[2]-ctr[2])*(centre[2]-ctr[2]));
            c.surf = d - radius;
            c.key = fmax(c.surf, 0.0); c.radius = radius;
            if (c.surf > 10.0) continue;   /* region corner is ~11.6 m;
                                            * extreme-corner-only objects
                                            * are unreachable pre-refresh */
            st.objs_near++;
            if (nc == WG_CAND_MAX && !wg_cand_better(&c, &cand[nc-1])) {
                st.cand_dropped++; continue;
            }
            if (nc == WG_CAND_MAX) st.cand_dropped++;   /* evicted last */
            int j = nc < WG_CAND_MAX ? nc++ : WG_CAND_MAX - 1;
            while (j > 0 && wg_cand_better(&c, &cand[j-1])) {
                cand[j] = cand[j-1]; j--;
            }
            cand[j] = c;
        }
        st.cand = nc;
        {   /* Candidate signature, sorted by registry index so a
             * distance-order swap is not a change. Non-travel refresh
             * with identical nearby objects+versions would extract
             * the same geometry into a barely-moved region: skip it,
             * keep the old cache AND its centre (travel is still
             * measured from the cache that exists). Initial and
             * travel builds always extract. */
            int ids[WG_CAND_MAX]; unsigned vers[WG_CAND_MAX];
            for (int i = 0; i < nc; i++) {
                int id = (int)(cand[i].w - world_objs), j = i;
                while (j > 0 && ids[j-1] > id) {
                    ids[j] = ids[j-1]; vers[j] = vers[j-1]; j--;
                }
                ids[j] = id; vers[j] = cand[i].w->version;
            }
            int same = s->wg_sig_valid && nc == s->wg_sig_n &&
                !memcmp(ids, s->wg_sig_ids, (size_t)nc * sizeof(ids[0])) &&
                !memcmp(vers, s->wg_sig_versions, (size_t)nc * sizeof(vers[0]));
            if (same && !initial && strcmp(reason, "travel")) {
                s->wg_at = game_time;
                s->wg_generation = world_generation;
                perf_extract_done(t0, 0);
                return 0;
            }
            memcpy(s->wg_sig_ids, ids, (size_t)nc * sizeof(ids[0]));
            memcpy(s->wg_sig_versions, vers, (size_t)nc * sizeof(vers[0]));
            s->wg_sig_n = nc; s->wg_sig_valid = 1;
        }
        int old_objs[WG_OBJS_MAX], old_n = s->wg_objs_n;
        unsigned old_versions[WG_OBJS_MAX];
        memcpy(old_objs, s->wg_objs, sizeof(old_objs));
        memcpy(old_versions, s->wg_versions, sizeof(old_versions));
        s->wg_objs_n = 0;
        int i = 0;
        for (; i < nc && s->wg_objs_n < WG_OBJS_MAX &&
                        tris < WG_BUF_MAX; i++) {
            int added = wg_extract_obj(&cand[i], &s->sim, ctr, tris, &st);
            if (initial && wg_seed_inside(&s->sim, tris, added)) {
                st.seed_inside++;
                {   size_t u = strlen(st.seed_ids);
                    if (u + 12 < sizeof(st.seed_ids))
                        snprintf(st.seed_ids + u, sizeof(st.seed_ids) - u,
                                 "%s%d", u ? "," : "",
                                 (int)(cand[i].w - world_objs)); }
                if (s->wg_dropped_n < 16)
                    s->wg_dropped[s->wg_dropped_n++] = (int)(cand[i].w - world_objs);
                continue;              /* rollback: tris not advanced */
            }
            if (!added) continue;
            tris += added;
            s->wg_objs[s->wg_objs_n] = (int)(cand[i].w - world_objs);
            s->wg_versions[s->wg_objs_n++] = cand[i].w->version;
        }
        st.objs_skipped = nc - i;
        st.extracted = tris;
        tris = wg_select(tris, ctr);
        floor_z = wg_floor_tri_z(tris, ctr);
        for (int j = 0; j < tris; j++) transparent += (wg_sel_flags[j] & 1) != 0;
        if (tris) installed = rd_set_triangles(&s->sim, wg_sel, tris, 0);
        else if (!initial && s->sim.tri_n > 0) {
            /* Keep the good cache; centre/at/generation still advance
             * below so a travel refresh cannot retrigger every tick. */
            memcpy(s->wg_objs, old_objs, sizeof(old_objs));
            memcpy(s->wg_versions, old_versions, sizeof(old_versions));
            s->wg_objs_n = old_n;
            installed = s->sim.tri_n;
            fallback = "refresh-kept-old";
        } else {
            rd_clear_triangles(&s->sim);
            fallback = !st.registry_static ? "no-static-registry"
                     : !st.objs_near ? "no-nearby-objects" : "all-rejected";
        }
        st.objs = s->wg_objs_n;
        if (tris && !installed) fallback = "solver-rejected-all";
    }
    memcpy(s->wg_centre, ctr, sizeof(ctr));
    s->wg_at = game_time;
    s->wg_generation = world_generation;
    if (installed) s->wg_zero_logs = 0;
    else if (!initial && ++s->wg_zero_logs > 3) {
        perf_extract_done(t0, 1);
        return 1;
    }
    rt_log("ragdoll-world: colliders node=%08x build=%s reason=%s objs_near=%d objs=%d "
           "tris=%d extracted=%d installed=%d transparent=%d rejects chain=%d prim=%d tri=%d "
           "solver=%d overflow=%d examined=%d nonunit_scale=%d seed_inside=%d "
           "seed_inside_ids=%s cand=%d cand_dropped=%d objs_skipped=%d obj_caps=%d "
           "region_rejects=%d edge_rejects=%d degenerate=%d groups_trunc=%d "
           "verts_rejects=%d radius_rejects=%d floor_tri_z=%+.0fcm "
           "registry_static=%d registry=%d centre=%.1f,%.1f,%.1f fallback=%s",
           s->node, initial ? "initial" : "refresh", reason, st.objs_near, st.objs,
           tris, st.extracted, installed, transparent, st.chain_rejects,
           st.prim_rejects, st.tri_rejects, s->sim.tri_rejected, st.overflow,
           st.examined, st.nonunit_scale, st.seed_inside,
           st.seed_ids[0] ? st.seed_ids : "-", st.cand, st.cand_dropped,
           st.objs_skipped, st.obj_caps, st.region_rejects, st.edge_rejects,
           st.degenerate_rejects, st.groups_trunc, st.verts_rejects,
           st.radius_rejects, floor_z < -900.0 ? -999.0 : floor_z * 100.0,
           st.registry_static, st.registry, ctr[0], ctr[1], ctr[2], fallback);
    perf_extract_done(t0, 1);
    return 1;
}
/* Awake only: travelled >3 m, or 0.5 s with no triangles, an
 * extracted object changed, or the REGISTRY grew/changed at all.
 * The last is the stationary-crumple fix: a corpse with any triangles
 * installed used to keep its death-instant cache forever, so a crate
 * first submitted a frame later stayed non-solid for the whole sim.
 * The candidate signature in wg_build makes the common case (the
 * change was nowhere near this corpse) a registry scan only, and
 * step_sims runs at most one actual refresh extraction per player
 * tick, travel first.
 * Sleeping sims keep their last cache and are not re-simulated. */
static int wg_refresh_check(Soldier *s, int travel_phase)
{
    if (!s->sim_on || s->sim.sleeping) return 0;
    double dx = s->sim.b[0].pos.x - s->wg_centre[0];
    double dy = s->sim.b[0].pos.y - s->wg_centre[1];
    if (hypot(dx, dy) > 3.0)
        return travel_phase ? wg_build(s, 0, "travel") : 0;
    if (travel_phase || game_time - s->wg_at < 0.5) return 0;
    if (!s->sim.tri_n) return wg_build(s, 0, "zero");
    for (int i = 0; i < s->wg_objs_n; i++)
        if (world_objs[s->wg_objs[i]].version != s->wg_versions[i])
            return wg_build(s, 0, "changed");
    if (world_generation != s->wg_generation)
        return wg_build(s, 0, "registry");
    return 0;
}

/* Clip-delta shot diagnostics. Proven fields (igi_cheats.c): player
 * children +8 / next child+0, Gun+292 subclass type, +296 record,
 * +324 clip (fire decrements it unconditionally), record +0 id,
 * +0x648 clip size, +0x6D8 gun type. The roster array/count defines
 * in igi_cheats.c are unexercised there (it calls the guest lookup);
 * here they are read directly, bounded and validated, because a guest
 * call would break ragdoll=1's zero guest writes. If the direct read
 * is wrong the log says roster=0/rejects instead of guessing weapons.
 * No impulse ever depends on this; it exists so one labelled device
 * pass (fire each gun once, noreload off) names the ids. */
#define WEAPON_RECORDS 0x0056E258u
#define WEAPON_COUNT   0x0057B18Cu
static uint32_t roster_types[128];
static int roster_n, roster_tried;
static struct { uint32_t child; int32_t id, clip; uint32_t type; } guns[32];
static int guns_n;
static int32_t last_shot_id = -1;
static uint32_t last_shot_type;
static int last_shot_rounds;
static double last_shot_at = -1e9;
static unsigned shots_seen, clip_rejects, hit_logs;
static void clip_diag(void)
{
    if (!roster_tried) {
        roster_tried = 1;
        uint32_t count = guest_ok(WEAPON_COUNT, 4u) ? RD32(WEAPON_COUNT) : 0;
        if (count > 128u) count = 0;
        for (uint32_t i = 0; i < count; i++) {
            uint32_t rec = WEAPON_RECORDS + i * 1768u;
            if (!guest_ok(rec, 1768u)) { clip_rejects++; continue; }
            uint32_t t = RD16(rec + 0x6D8u);
            int32_t size = (int32_t)RD32(rec + 0x648u);
            if (t >= TASK_TYPE_COUNT || size < 0 || size > 10000) {
                clip_rejects++; continue;
            }
            roster_types[roster_n++] = t;
        }
        rt_log("ragdoll: clip-diag roster_direct_read=%d rejects=%u "
               "(0 = direct roster route wrong, no weapon claimed)",
               roster_n, clip_rejects);
    }
    if (!roster_n || !guest_ok(player_node, HUMAN_SIZE)) return;
    uint32_t visited[64];
    int nv = 0;
    for (uint32_t child = RD32(player_node + 8u); child && nv < 64;
         child = guest_ok(child, 4u) ? RD32(child) : 0) {
        int repeat = 0;
        for (int i = 0; i < nv; i++) repeat |= visited[i] == child;
        if (repeat || !guest_ok(child, 0x150u)) { clip_rejects++; break; }
        visited[nv++] = child;
        uint32_t type = RD16(child + 292u);
        int is_gun = 0;
        for (int i = 0; i < roster_n; i++) is_gun |= roster_types[i] == type;
        if (!is_gun) continue;
        uint32_t rec = RD32(child + 296u);
        int32_t clip = (int32_t)RD32(child + 324u);
        if (!guest_ok(rec, 1768u)) { clip_rejects++; continue; }
        int32_t id = (int32_t)RD32(rec);
        int32_t size = (int32_t)RD32(rec + 0x648u);
        int g = -1;
        for (int i = 0; i < guns_n; i++) if (guns[i].child == child) g = i;
        if (g < 0) {
            if (guns_n >= 32) continue;
            g = guns_n++;
            guns[g].child = child; guns[g].clip = clip;
            char name[33]; type_name_buf(type, name);
            rt_log("ragdoll: gun-seen gun=%08x id=%d type=%u:%s clip=%d size=%d",
                   child, id, type, name, clip, size);
        }
        if (clip >= 0 && guns[g].clip >= 0 && clip < guns[g].clip) {
            shots_seen++;
            last_shot_id = id; last_shot_type = type;
            last_shot_rounds = guns[g].clip - clip; last_shot_at = game_time;
            if (shots_seen <= 40) {
                char name[33]; type_name_buf(type, name);
                rt_log("ragdoll: shot gun=%08x id=%d type=%u:%s clip=%d->%d "
                       "size=%d noreload=%d", child, id, type, name,
                       guns[g].clip, clip, size,
                       vita_setting_get(VS_CHEAT_NORELOAD));
            }
        }
        guns[g].id = id; guns[g].type = type; guns[g].clip = clip;
    }
}

/* Corpse watch list: separate from the 48 soldier slots so lifetime
 * evidence survives our own 90 s writeback hand-back and slot eviction
 * without extending any timer. Read-only; every poll revalidates the
 * address and type before reading, first disappearance is logged once
 * and the entry dropped -- no stale pointer is held blindly. */
#define CORPSE_WATCHES 16
typedef struct CorpseWatch {
    uint32_t node, skel;
    double death_at, death_pos[3], last_skin_at;
    unsigned skin_calls, ticks_post;
    int marks, state, active, silence_logged;
    float damage_last;
} CorpseWatch;
static CorpseWatch watches[CORPSE_WATCHES];
static void watch_add(Soldier *s)
{
    CorpseWatch *w = NULL;
    for (int i = 0; i < CORPSE_WATCHES; i++) {
        if (watches[i].node == s->node) return;
        if (!watches[i].node) { w = &watches[i]; break; }
        if (!w || watches[i].death_at < w->death_at) w = &watches[i];
    }
    if (w->node)
        rt_log("ragdoll: corpse-watch evict oldest node=%08x age=%.1fs",
               w->node, game_time - w->death_at);
    memset(w, 0, sizeof(*w));
    w->node = s->node; w->skel = s->skel; w->death_at = s->death_at;
    memcpy(w->death_pos, s->pos, sizeof(w->death_pos));
    w->last_skin_at = s->last_skin_at;
    w->state = s->corpse_state; w->active = s->corpse_active;
    w->damage_last = s->damage_last;
}
static void watch_skin(uint32_t skel)
{
    for (int i = 0; i < CORPSE_WATCHES; i++)
        if (watches[i].node && watches[i].skel == skel) {
            watches[i].skin_calls++; watches[i].last_skin_at = game_time;
        }
}
static void poll_watches(void)
{
    static const double marks[] =
        { 1, 5, 30, 60, 89, 91, 120, 180, 240, 300, 360, 600 };
    for (int i = 0; i < CORPSE_WATCHES; i++) {
        CorpseWatch *w = &watches[i];
        if (!w->node) continue;
        double age = game_time - w->death_at;
        double dist = have_player_pos
            ? hypot(w->death_pos[0]-player_pos[0], w->death_pos[1]-player_pos[1]) : -1.0;
        const char *gone = NULL;
        if (!guest_ok(w->node, HUMAN_SIZE)) gone = "address-invalid";
        else if (soldier_type() != 0xFFFFu &&
                 RD16(w->node + HUMAN_TYPE) != soldier_type()) gone = "type-changed";
        else if (!RD8(w->node + HUMAN_ACTIVE)) gone = "active3318=0";
        else if (node_alive(w->node)) gone = "dead-markers-cleared(reuse?)";
        if (gone) {
            int ok = guest_ok(w->node, HUMAN_SIZE);
            double p[3] = {0,0,0};
            if (ok) read_pos(w->node, p);
            rt_log("ragdoll: corpse-gone node=%08x age=%.1fs why=%s state=%d "
                   "active3318=%d deadbyte=%d flag=%08x type=%u pos=%.2f,%.2f,%.2f "
                   "player_dist=%.1f skin_calls_since_death=%u last_skin_age=%.1fs",
                   w->node, age, gone,
                   ok ? (int)(int32_t)RD32(w->node + HUMAN_STATE) : -1,
                   ok ? RD8(w->node + HUMAN_ACTIVE) : -1,
                   ok ? RD8(w->node + HUMAN_DEAD_BYTE) : -1,
                   ok ? RD32(w->node + HUMAN_DEAD_FLAG) : 0,
                   ok ? RD16(w->node + HUMAN_TYPE) : 0, p[0], p[1], p[2], dist,
                   w->skin_calls, w->last_skin_at > 0 ? game_time - w->last_skin_at : -1.0);
            memset(w, 0, sizeof(*w));
            continue;
        }
        /* Post-death Damage rises: logged, never acted on. Top-up/wake
         * is deliberately not shipped until a log shows dead Damage
         * moves at all (the guest hit position also stays at the death
         * spot, not the tossed visual). */
        float dmg = (float)RDF32(w->node + HUMAN_DAMAGE);
        if (isfinite(dmg) && dmg > w->damage_last + 0.001f) {
            rt_log("ragdoll: corpse-damage node=%08x t=%.2fs delta=%.3f total=%.3f "
                   "action=none(logged only)", w->node, age,
                   (double)(dmg - w->damage_last), (double)dmg);
            w->damage_last = dmg;
        }
        int state = (int32_t)RD32(w->node + HUMAN_STATE);
        int active = RD8(w->node + HUMAN_ACTIVE);
        int due = w->marks < 12 && age >= marks[w->marks];
        if (due || state != w->state || active != w->active) {
            while (w->marks < 12 && age >= marks[w->marks]) w->marks++;
            w->state = state; w->active = active;
            double p[3]; read_pos(w->node, p);
            Soldier *s = soldier_for(w->node, 0);
            rt_log("ragdoll: corpse node=%08x t=%.1fs state=%d active3318=%d "
                   "deadbyte=%d flag=%08x type=%u pos=%.2f,%.2f,%.2f player_dist=%.1f "
                   "skin_calls_since_death=%u last_skin_age=%.1fs bound_skel=%08x "
                   "sim=%d sleeping=%d writes=%u (89/91 bracket OUR 90s hand-back)",
                   w->node, age, state, active, RD8(w->node + HUMAN_DEAD_BYTE),
                   RD32(w->node + HUMAN_DEAD_FLAG), RD16(w->node + HUMAN_TYPE),
                   p[0], p[1], p[2], dist, w->skin_calls,
                   w->last_skin_at > 0 ? game_time - w->last_skin_at : -1.0, w->skel,
                   s ? s->sim_on : 0, s && s->sim_on ? s->sim.sleeping : 0,
                   s ? s->writes : 0);
        }
        /* Skin silence is not despawn (culling/LOD): candidate only. */
        if (!w->silence_logged && w->skel && w->skin_calls &&
            dist >= 0.0 && dist < 15.0 && game_time - w->last_skin_at > 10.0) {
            w->silence_logged = 1;
            rt_log("ragdoll: corpse-skin-silence node=%08x age=%.1fs silence=%.1fs "
                   "player_dist=%.1f active3318=%d (candidate only, not despawn)",
                   w->node, age, game_time - w->last_skin_at, dist, active);
        }
        if (age > 660.0) memset(w, 0, sizeof(*w));
    }
}

/* Would-push solidity diagnostic: settled core capsules vs the player
 * in 2D, assumed (unproven) player radius 0.30 m. Logs the push we
 * WOULD apply; Jones's +0x20 has never been safely written in this
 * port, so nothing is written. Bounded and rate-limited per corpse. */
static double player_prev[3];
static int have_player_prev;
static void corpse_solid_diag(void)
{
    if (!have_player_pos) return;
    double speed = 0.0;
    if (have_player_prev)
        speed = hypot(player_pos[0]-player_prev[0],
                      player_pos[1]-player_prev[1]) * 30.0;
    static const int core[6] = { 0, 1, 2, 3, 10, 13 };
    double pens[MAX_SOLDIERS];
    memset(pens, 0, sizeof(pens));
    for (int i = 0; i < MAX_SOLDIERS; i++) {
        Soldier *s = &soldiers[i];
        if (!s->sim_on || !s->sim.sleeping) continue;
        double fx = s->sim.frame.x, fy = s->sim.frame.y, fz = s->sim.frame.z;
        if (hypot(player_pos[0]-fx, player_pos[1]-fy) > 2.5) continue;
        double dz = player_pos[2] - fz;
        if (dz < -0.2 || dz > 1.3) continue;
        double best = 0.0, bdx = 0.0, bdy = 0.0, top = 0.0;
        int bbody = -1;
        for (int k = 0; k < 6; k++) {
            const RdBody *b = &s->sim.b[core[k]];
            RdVec a = rd_point(b, b->a_local), c = rd_point(b, b->b_local);
            double ax = fx + a.x, ay = fy + a.y, cx = fx + c.x, cy = fy + c.y;
            if (fz + (a.z > c.z ? a.z : c.z) + b->radius > top)
                top = fz + (a.z > c.z ? a.z : c.z) + b->radius;
            double ex = cx-ax, ey = cy-ay, l2 = ex*ex + ey*ey;
            double t = l2 > 1e-9 ? ((player_pos[0]-ax)*ex + (player_pos[1]-ay)*ey) / l2 : 0.0;
            t = t < 0.0 ? 0.0 : t > 1.0 ? 1.0 : t;
            double dx = player_pos[0] - (ax + ex*t), dy = player_pos[1] - (ay + ey*t);
            double d = hypot(dx, dy), pen = 0.30 + b->radius - d;
            if (pen > best) {
                best = pen; bbody = core[k];
                bdx = d > 1e-6 ? dx/d : 1.0; bdy = d > 1e-6 ? dy/d : 0.0;
            }
        }
        pens[i] = best;
        if (best > 0.01 && s->solid_logs < 40 && game_time - s->solid_log_at >= 0.5) {
            double second = 0.0;
            for (int j = 0; j < MAX_SOLDIERS; j++)
                if (j != i && pens[j] > second) second = pens[j];
            s->solid_logs++; s->solid_log_at = game_time;
            rt_log("ragdoll: solid-diag node=%08x age=%.1fs body=%d(%s) pen=%.3fm "
                   "dir=%.2f,%.2f would_push=%.3f,%.3f,0 player=%.2f,%.2f,%.2f "
                   "player_speed=%.2fm/s dz_pelvis=%.2f corpse_top=%.2f "
                   "second_pen=%.3f assumed_player_r=0.30 NO WRITE",
                   s->node, game_time - s->death_at, bbody,
                   bbody >= 0 ? rd_body_defs[bbody].name : "none", best, bdx, bdy,
                   bdx*best, bdy*best, player_pos[0], player_pos[1], player_pos[2],
                   speed, dz, top, second);
        }
    }
    memcpy(player_prev, player_pos, sizeof(player_prev));
    have_player_prev = 1;
}

/* ---- corpse visibility -------------------------------------------------
 * Writeback moves only the palette; every view test in the tree
 * bounds the retail node/mesh sphere at the death spot, so a tossed
 * or flat body vanishes when that sphere leaves the frustum and
 * reappears at another angle. Fix: grow the sphere HOST-side to the
 * simulated body in the two object-identified gates we own
 * (object_cull 0x4D0510 site 0, mesh_draw 0x4A1570 site 1) and let
 * the guest's own sphere test keep deciding inside/outside -- no
 * guest field is written, never a forced pass (a stale *inside=1
 * could draw with the entirely-inside state). ragdoll=0 inert,
 * =1 counts/logs with the retail radius, =2 expands. Native-off
 * keeps retail culling (probes are entry-only; no exit hook exists).
 * The octree collect is counted read-only, never appended to: if a
 * corpse still gaps, the vis-gap line names which gate is left. */
/* Compact sim_on list, rebuilt at the end of each player tick.
 * sim_corpse_for runs on EVERY object_cull/mesh_draw/collect call;
 * scanning soldiers[] there touched 48 cache lines ~90 KB apart
 * (Soldier embeds RdSim) per rendered object, ragdoll or not. Now
 * no corpse = one integer test, else a short dense array. A corpse
 * starting/stopping mid-tick joins/leaves at that tick's rebuild,
 * before the render that follows it. */
static Soldier *sim_list[MAX_SOLDIERS];
static int sim_list_n;
static void sim_list_rebuild(void)
{
    sim_list_n = 0;
    for (int i = 0; i < MAX_SOLDIERS; i++)
        if (soldiers[i].node && soldiers[i].sim_on)
            sim_list[sim_list_n++] = &soldiers[i];
}
static Soldier *sim_corpse_for(uint32_t obj)
{
    for (int i = 0; i < sim_list_n; i++)
        if (sim_list[i]->node == obj && sim_list[i]->sim_on)
            return sim_list[i];
    return NULL;
}
float igi_ragdoll_cull_radius(uint32_t obj, float retail_units,
                              uint32_t ret_addr, int site)
{
    if (!mode() || site < 0 || site > 1) return retail_units;
    Soldier *s = sim_corpse_for(obj);
    if (!s || !guest_ok(obj, 0x38u)) return retail_units;
    s->vis_cull[site]++; s->vis_cull_at[site] = game_time;
    double node[3]; read_pos(obj, node);   /* live node: sphere centre */
    if (s->sim.sleeping && s->vis_need_valid &&
        !memcmp(node, s->vis_need_node, sizeof(node))) {
        /* Sleeping pose + unmoved node: the 241-point envelope walk
         * below would recompute the same radius every cull call. */
        float need = (float)(s->vis_need_m * UNITS_PER_METRE);
        return (mode() >= 2 && isfinite(retail_units) &&
                retail_units > 0.0f && need > retail_units)
             ? need : retail_units;
    }
    double far = 0.0;
    for (int i = 0; i < RD_BODIES; i++) {
        const RdBody *b = &s->sim.b[i];
        for (int k = 0; k < b->n_contact_pts; k++) {
            RdVec r; float rad;
            if (!rd_world_point(b, k, &r, &rad)) continue;
            RdVec e = rd_add(b->pos, r);   /* visual envelope, not bones */
            double dx = s->sim.frame.x + e.x - node[0];
            double dy = s->sim.frame.y + e.y - node[1];
            double dz = s->sim.frame.z + e.z - node[2];
            double d = sqrt(dx*dx + dy*dy + dz*dz) + rad;
            if (isfinite(d) && d > far) far = d;
        }
    }
    /* +1.5 m: the mesh sphere centre is the mesh centre rotated by
     * the node, not the node itself, and skinned vertices / the held
     * weapon sit outside the solver capsules. Cap 16 m (the sim
     * invalidates past 12 m from origin). Never shrink, never touch
     * a NaN/non-positive retail radius. */
    double need_m = far + 1.5;
    if (need_m > 16.0) need_m = 16.0;
    s->vis_need_m = need_m; s->vis_need_valid = s->sim.sleeping;
    memcpy(s->vis_need_node, node, sizeof(node));
    float need = (float)(need_m * UNITS_PER_METRE);
    float used = (mode() >= 2 && isfinite(retail_units) &&
                  retail_units > 0.0f && need > retail_units)
               ? need : retail_units;
    if (!(s->vis_seen & (1 << site))) {
        s->vis_seen |= 1 << site;
        rt_log("ragdoll: vis node=%08x site=%s ret=%08x retail_r=%.2fm "
               "need_r=%.2fm used_r=%.2fm node_to_pelvis=%.2fm mode=%d",
               obj, site ? "mesh" : "objcull", ret_addr,
               (double)retail_units / UNITS_PER_METRE, need_m,
               (double)used / UNITS_PER_METRE,
               hypot(s->sim.frame.x + s->sim.b[0].pos.x - node[0],
                     s->sim.frame.y + s->sim.b[0].pos.y - node[1]), mode());
    }
    return used;
}
void igi_ragdoll_cull_result(uint32_t obj, int site, int outside)
{
    if (!mode() || site < 0 || site > 1 || !outside) return;
    Soldier *s = sim_corpse_for(obj);
    if (s) s->vis_outside[site]++;
}
void igi_ragdoll_collect_capture(uint32_t obj, uint32_t kind)
{
    if (!mode()) return;
    Soldier *s = sim_corpse_for(obj);
    if (!s) return;
    s->vis_collect++; s->vis_kind = kind; s->vis_collect_at = game_time;
}
/* One line per skin gap, read-only (+0xEC/+3318 are live reads):
 * collect stale = octree cell pyramid; collect recent, culls stale
 * = the guest human draw has its own gate; cull recent and outside
 * rising = radius/centre still wrong; cull recent, not outside, no
 * skin = downstream of the sphere (LOD/submission). */
static void visibility_diag(void)
{
    if (!have_player_pos) return;
    for (int i = 0; i < MAX_SOLDIERS; i++) {
        Soldier *s = &soldiers[i];
        if (!s->sim_on || s->vis_gap_logged || s->vis_logs >= 20 ||
            s->skin_calls <= s->skin_at_death ||
            game_time - s->last_skin_at <= 0.5) continue;
        double px = s->sim.frame.x + s->sim.b[0].pos.x;
        double py = s->sim.frame.y + s->sim.b[0].pos.y;
        double dist = hypot(player_pos[0]-px, player_pos[1]-py);
        if (dist > 25.0) continue;
        s->vis_gap_logged = 1; s->vis_logs++; vis_gaps++;
        double node[3] = {0,0,0};
        int ok = guest_ok(s->node, HUMAN_SIZE);
        if (ok) read_pos(s->node, node);
        rt_log("ragdoll: vis-gap node=%08x age=%.1fs skin_gap=%.2fs player_dist=%.1f "
               "node_to_pelvis=%.2fm collect=%u(kind=%u,%.2fs ago) "
               "objcull=%u(out=%u,%.2fs ago) mesh=%u(out=%u,%.2fs ago) ec=%u "
               "active3318=%d sleeping=%d writes=%u skips=%u",
               s->node, game_time - s->death_at, game_time - s->last_skin_at, dist,
               hypot(px-node[0], py-node[1]), s->vis_collect, s->vis_kind,
               s->vis_collect ? game_time - s->vis_collect_at : -1.0,
               s->vis_cull[0], s->vis_outside[0],
               s->vis_cull[0] ? game_time - s->vis_cull_at[0] : -1.0,
               s->vis_cull[1], s->vis_outside[1],
               s->vis_cull[1] ? game_time - s->vis_cull_at[1] : -1.0,
               ok ? RD32(s->node + 0xECu) : 0,
               ok ? RD8(s->node + HUMAN_ACTIVE) : -1, s->sim.sleeping,
               s->writes, s->write_skips);
    }
}

/* ---- death / sim start ------------------------------------------------- */

static void start_sim(Soldier *s, float delta, float max_health)
{
    int awake = 0;
    for (int i = 0; i < MAX_SOLDIERS; i++)
        awake += soldiers[i].sim_on && !soldiers[i].sim.sleeping;
    const char *why = NULL;
    if (!s->skel || !s->have_snapshot) why = "unbound/no snapshot";
    else if (game_time - s->snapshot_at > 2.0) why = "stale snapshot";
    else if (awake >= MAX_AWAKE) why = "2 awake sims already";
    if (why) {
        s->sim_failed = 1;
        rt_log("ragdoll: death node=%08x stays retail: %s (bound=%08x snapshot_age=%.2fs "
               "snapshot_rigid=%d refresh_ok=%u refresh_reject=%u)",
               s->node, why, s->skel, s->have_snapshot ? game_time - s->snapshot_at : -1.0,
               s->snapshot_rigid, s->refresh_ok, s->refresh_reject);
        return;
    }
    float bones[RD_BONES][3];
    for (int i = 0; i < RD_BONES; i++)
        for (int k = 0; k < 3; k++)
            bones[i][k] = s->origin[k] + s->palette[i][k] / (float)UNITS_PER_METRE;
    for (int i = 1; i < RD_BONES; i++)   /* unused marker bones may be NaN */
        if (!isfinite(bones[i][0]+bones[i][1]+bones[i][2]))
            memcpy(bones[i], bones[0], sizeof(bones[i]));
    double dh = hypot(bones[0][0]-s->pos[0], bones[0][1]-s->pos[1]);
    double dz = bones[0][2] - s->pos[2];
    /* Clamped planted-feet raise only (rd_planted_ground): no-op if
     * node z is terrain+0.97, rescues a crouch if it follows the
     * animated pelvis. Slopes stay the latched plane, plainly. */
    double node_g = s->pos[2] - 0.97, sole = 0.0;
    double toe_z[2] = { bones[27][2], bones[32][2] };
    double ank_z[2] = { bones[25][2], bones[30][2] };
    int planted = 0;
    double ground_d = rd_planted_ground(node_g, toe_z, ank_z,
                                        hypot(s->vel[0], s->vel[1]),
                                        &planted, &sole);
    float ground = (float)ground_d;
    const char *ground_src = ground_d > node_g ? "feet-raise" : "node";
    int seed_tried = dh <= 1.0 && fabs(dz) <= 0.7;
    if (!seed_tried || !rd_init(&s->sim, bones, ground)) {
        s->sim_failed = 1;
        rt_log("ragdoll: death node=%08x stays retail: seed rejected pelvis=%.2f,%.2f,%.2f "
               "node=%.2f,%.2f,%.2f dh=%.2f dz=%.2f ground=%.2f snapshot_rigid=%d "
               "solver=%s body=%d dist=%.3f",
               s->node, (double)bones[0][0],(double)bones[0][1],(double)bones[0][2],
               s->pos[0],s->pos[1],s->pos[2], dh, dz, (double)ground, s->snapshot_rigid,
               seed_tried ? rd_invalid_reason_name(s->sim.bad.reason) : "not-tried",
               seed_tried ? s->sim.bad.body : -1,
               seed_tried ? (double)s->sim.bad.dist : -1.0);
        return;
    }
    /* Damage-class only, never a weapon name: ratio<=1 is the stage-1
     * restrained hit; the heavy overkill extension fires only if the
     * guest actually preserves Damage above Max (unknown; logged).
     * Stationary factor from the proven tracked velocity history;
     * heavy overrides the crumple inside the solver. */
    float ratio = max_health > 0.0f ? delta / max_health : 0.3f;
    int cls; float class_e;
    float speed = rd_damage_class(ratio, &cls, &class_e);
    float stationary = rd_stationary_from_speed(
        (float)hypot(s->vel[0], s->vel[1]));
    rd_set_death_profile(&s->sim, stationary, cls, s->node);
    s->wg_objs_n = s->wg_dropped_n = s->wg_zero_logs = 0;
    s->wg_sig_valid = 0; s->vis_need_valid = 0;
    s->vis_seen = s->vis_gap_logged = s->vis_logs = 0;
    s->vis_cull[0] = s->vis_cull[1] = s->vis_outside[0] = s->vis_outside[1] = 0;
    s->vis_collect = 0;
    wg_build(s, 1, "initial");   /* real triangles before the hit moves anything */
    rd_add_velocity(&s->sim, rd_v((float)s->vel[0], (float)s->vel[1], 0.0f));
    /* Proxy only: no hit part/direction exists in the seams. Horizontal
     * player->soldier normalised FIRST (stage 1 added the lift before
     * normalising, so lift vanished with distance), then explicit z.
     * Wrong for AI-vs-AI/grenades -- logged as proxy. */
    double hx = have_player_pos ? s->pos[0]-player_pos[0] : 0.0;
    double hy = have_player_pos ? s->pos[1]-player_pos[1] : 1.0;
    double hl = hypot(hx, hy);
    if (hl < 0.25) { hx = 0.0; hy = 1.0; hl = 1.0; }
    RdVec dir = rd_v((float)(hx/hl), (float)(hy/hl),
                     cls == RD_IMPULSE_HEAVY ? 0.05f : 0.08f);
    rd_impulse(&s->sim, dir, speed);
    s->sim_on = 1;
    if (mode() == 1) world_nearest(s->pos);   /* 9 log lines: diag only */
    rt_log("ragdoll: sim start node=%08x skel=%08x mode=%d ground=%.2f feet_z=%.2f,%.2f "
           "vel=%.2f,%.2f stationary=%.2f damage_class=%s class_e=%.2f "
           "proxy_impulse=%.2fm/s dir=%.2f,%.2f,%.2f delta=%.3f ratio=%.3f "
           "shot_id=%d shot_age=%.3fs "
           "snapshot_rigid=%d snapshot_age=%.2fs refresh_ok=%u refresh_reject=%u "
           "seed_expand=%.1fdeg joint=%d axis=%d ground_src=%s "
           "sole_minus_node=%+.0fcm toe_lo=%+.0fcm toe_hi=%+.0fcm ank_lo=%+.0fcm "
           "pelvis_minus_node=%+.0fcm pos_age=%.2fs planted=%d",
           s->node, s->skel, mode(), (double)ground, (double)bones[25][2],
           (double)bones[30][2], s->vel[0], s->vel[1], (double)stationary,
           cls == RD_IMPULSE_HEAVY ? "heavy-overkill" : "normal",
           (double)class_e, (double)speed,
           (double)rd_norm(dir).x, (double)rd_norm(dir).y,
           (double)rd_norm(dir).z, (double)delta, (double)ratio,
           last_shot_id, game_time - last_shot_at,
           s->snapshot_rigid, game_time - s->snapshot_at, s->refresh_ok,
           s->refresh_reject, (double)s->sim.seed_expand_deg,
           s->sim.seed_expand_joint, s->sim.seed_expand_axis, ground_src,
           (sole - node_g) * 100.0,
           (fmin(toe_z[0], toe_z[1]) - node_g) * 100.0,
           (fmax(toe_z[0], toe_z[1]) - node_g) * 100.0,
           (fmin(ank_z[0], ank_z[1]) - node_g) * 100.0,
           ((double)bones[0][2] - s->pos[2]) * 100.0,
           s->pos_at > 0.0 ? game_time - s->pos_at : -1.0, planted);
}

static void poll_deaths(void)
{
    for (int i = 0; i < MAX_SOLDIERS; i++) {
        Soldier *s = &soldiers[i];
        if (!s->node) continue;
        if (!guest_ok(s->node, HUMAN_SIZE) ||
            (soldier_type() != 0xFFFFu && RD16(s->node + HUMAN_TYPE) != soldier_type())) {
            if (s->sim_on || s->dead)
                rt_log("ragdoll: sim stop node=%08x node invalid/type changed age=%.1fs, retail",
                       s->node, s->dead ? game_time - s->death_at : -1.0);
            memset(s, 0, sizeof(*s));
            continue;
        }
        if (!s->dead) {
            if (node_alive(s->node)) {
                s->seen_alive = 1;
                float dmg = (float)RDF32(s->node + HUMAN_DAMAGE);
                if (isfinite(dmg) && dmg > s->damage_prev + 0.001f && hit_logs < 40) {
                    hit_logs++;
                    float mx = (float)RDF32(s->node + HUMAN_MAX_HEALTH);
                    char nm[33]; type_name_buf(last_shot_type, nm);
                    rt_log("ragdoll: hit node=%08x lethal=0 dmg=%.3f/%.3f delta=%.3f "
                           "ratio=%.3f prev_dmg=%.3f dist=%.2fm vel=%.2f,%.2f "
                           "shot_id=%d shot_type=%u:%s shot_rounds=%d shot_age=%.3fs "
                           "noreload=%d (log only, no alive writes)",
                           s->node, (double)dmg, (double)mx,
                           (double)(dmg - s->damage_prev),
                           mx > 0 ? (double)((dmg - s->damage_prev)/mx) : -1.0,
                           (double)s->damage_prev,
                           have_player_pos ? hypot(s->pos[0]-player_pos[0],
                                                   s->pos[1]-player_pos[1]) : -1.0,
                           s->vel[0], s->vel[1], last_shot_id, last_shot_type, nm,
                           last_shot_rounds, game_time - last_shot_at,
                           vita_setting_get(VS_CHEAT_NORELOAD));
                }
                s->damage_prev = dmg;
                continue;
            }
            s->dead = 1;
            s->death_at = s->sample_at = game_time;
            s->corpse_marks = 0;
            s->corpse_state = (int32_t)RD32(s->node + HUMAN_STATE);
            s->corpse_active = RD8(s->node + HUMAN_ACTIVE);
            float dmg = (float)RDF32(s->node + HUMAN_DAMAGE);
            float max = (float)RDF32(s->node + HUMAN_MAX_HEALTH);
            rt_log("ragdoll: death node=%08x team=%d skel_id=%d state=%d dmg=%.3f/%.3f "
                   "delta=%.3f deadbyte=%d flag=%08x active3318=%d pos=%.2f,%.2f,%.2f "
                   "bound_skel=%08x seen_alive=%d snapshot_rigid=%d snapshot_age=%.2fs",
                   s->node, s->team, s->skeleton,
                   (int32_t)RD32(s->node + HUMAN_STATE), (double)dmg, (double)max,
                   (double)(dmg - s->damage_prev), RD8(s->node + HUMAN_DEAD_BYTE),
                   RD32(s->node + HUMAN_DEAD_FLAG), RD8(s->node + HUMAN_ACTIVE),
                   s->pos[0], s->pos[1], s->pos[2], s->skel, s->seen_alive,
                   s->snapshot_rigid,
                   s->have_snapshot ? game_time - s->snapshot_at : -1.0);
            s->skin_at_death = s->skin_calls;
            s->damage_last = dmg;
            watch_add(s);
            if (s->seen_alive && s->skeleton == 1)
                start_sim(s, dmg - s->damage_prev, max);
            else
                s->sim_failed = 1;
            continue;
        }
        /* Corpse lifetime sampling lives in poll_watches(). */
        if (s->sim_on && (!RD8(s->node + HUMAN_ACTIVE) ||
                          game_time - s->death_at > CORPSE_KEEP_S)) {
            rt_log("ragdoll: sim stop node=%08x active3318=%d age=%.1fs, retail",
                   s->node, RD8(s->node + HUMAN_ACTIVE), game_time - s->death_at);
            s->sim_on = 0;
        }
    }
}

/* Fixed-step budget. The old loop ran up to 4 rounds per player
 * tick and KEPT the remaining debt (reset only past 0.25 s), so one
 * slow frame bought several ticks of 4x solver work -- the lag fed
 * itself, 8 rd_step calls a tick at 2 awake. Now: debt is capped at
 * 2 rounds (excess dropped and counted, never deferred), at most 2
 * rounds a tick, and if the first round alone blew the wall budget
 * the rest of the debt is dropped too. Under sustained lag the
 * corpse falls in slight slow motion instead of dragging the game
 * down with it; at normal rate (1 round a 30 Hz tick, 1 per two
 * 60 Hz ticks) nothing changes. Collision is never disabled to
 * meet the budget -- fewer steps, same steps. */
#define RD_STEP_DT      (1.0/30.0)
#define RD_MAX_ROUNDS   2
#define RD_ROUND_BUDGET_MS 9.0
static void step_sims(double dt)
{
    int awake = 0;
    for (int i = 0; i < MAX_SOLDIERS; i++) {
        awake += soldiers[i].sim_on && !soldiers[i].sim.sleeping;
        if (soldiers[i].sim_on && soldiers[i].sim.tri_n > perf_max_tris)
            perf_max_tris = soldiers[i].sim.tri_n;
    }
    if (!awake) { step_acc = 0.0; return; }  /* none/sleeping: near zero,
                                              * no debt, no perf log */
    if (awake > perf_max_awake) perf_max_awake = awake;
    /* At most one actual refresh extraction per tick, travel first;
     * signature skips are scans and do not spend the slot. The other
     * sim refreshes next tick (33 ms), not the same frame. */
    int built = 0;
    for (int phase = 1; phase >= 0 && !built; phase--)
        for (int i = 0; i < MAX_SOLDIERS && !built; i++)
            built = wg_refresh_check(&soldiers[i], phase);
    step_acc += dt;
    if (step_acc > RD_MAX_ROUNDS * RD_STEP_DT) {
        perf_dropped_s += step_acc - RD_MAX_ROUNDS * RD_STEP_DT;
        step_acc = RD_MAX_ROUNDS * RD_STEP_DT;
    }
    int n = 0;
    while (step_acc >= RD_STEP_DT && n < RD_MAX_ROUNDS) {
        double t0 = now_wall();
        step_acc -= RD_STEP_DT;
        n++;
        for (int i = 0; i < MAX_SOLDIERS; i++) {
            Soldier *s = &soldiers[i];
            if (!s->sim_on) continue;
            int was_sleeping = s->sim.sleeping;
            unsigned det0 = s->sim.cache_detections;
            int step_ok = rd_step(&s->sim, 1.0f/30.0f);
            perf_cache_detections += s->sim.cache_detections - det0;
            if (!step_ok) {
                s->sim_on = 0; s->sim_failed = 1;
                const RdInvalid *d = &s->sim.bad;
                double w[3]; rd_to_world_d(&s->sim, d->pos, w);
                rt_log("ragdoll: sim INVALID node=%08x t=%.2fs reason=%s body=%d(%s) "
                       "dist=%.2fm world=%.2f,%.2f,%.2f local=%.2f,%.2f,%.2f "
                       "vel=%.2f,%.2f,%.2f speed=%.2fm/s spin=%.2f,%.2f,%.2f "
                       "spin_mag=%.2frad/s worst_joint=%d(%s) axis=%d viol=%.1fdeg "
                       "gap=%.3fm, handed back to retail",
                       s->node, (double)d->time, rd_invalid_reason_name(d->reason),
                       d->body,
                       d->body >= 0 && d->body < RD_BODIES ? rd_body_defs[d->body].name : "none",
                       (double)d->dist, w[0], w[1], w[2],
                       (double)d->pos.x, (double)d->pos.y, (double)d->pos.z,
                       (double)d->vel.x, (double)d->vel.y, (double)d->vel.z,
                       (double)rd_len(d->vel),
                       (double)d->angvel.x, (double)d->angvel.y, (double)d->angvel.z,
                       (double)rd_len(d->angvel), d->joint,
                       d->joint >= 0 && d->joint < RD_JOINTS ? s->sim.j[d->joint].name : "none",
                       d->axis, (double)d->violation_deg, (double)d->gap);
            } else if (s->sim.sleeping && !was_sleeping) {
                double pelvis[3], head[3];
                rd_to_world_d(&s->sim, s->sim.b[0].pos, pelvis);
                rd_to_world_d(&s->sim, s->sim.b[3].pos, head);
                rt_log("ragdoll: sim slept node=%08x t=%.2fs pelvis=%.2f,%.2f,%.2f "
                       "head=%.2f,%.2f,%.2f contacts=%u tris=%d tri_contacts=%u "
                       "(face=%u edge=%u ccd=%u) ground_contacts=%u tri_overflow=%u "
                       "tri_last_id=%d seed_expand=%.1fdeg "
                       "joint=%d(%s) axis=%d pen=%.1fcm seg=%s "
                       "pen_ground=%.1fcm pen_tri=%.1fcm(id=%d) pen_contacts=%d "
                       "refusals=%u slept_pen=%d", s->node, (double)s->sim.time,
                       pelvis[0], pelvis[1], pelvis[2], head[0], head[1], head[2],
                       s->sim.contacts, s->sim.tri_n, s->sim.tri_contacts,
                       s->sim.tri_face_contacts, s->sim.tri_edge_contacts,
                       s->sim.tri_ccd_contacts, s->sim.ground_contacts,
                       s->sim.tri_overflow, s->sim.tri_last_id,
                       (double)s->sim.seed_expand_deg,
                       s->sim.seed_expand_joint,
                       s->sim.seed_expand_joint >= 0 && s->sim.seed_expand_joint < RD_JOINTS
                           ? s->sim.j[s->sim.seed_expand_joint].name : "none",
                       s->sim.seed_expand_axis,
                       (double)(s->sim.last_pen.worst * 100.0f),
                       s->sim.last_pen.body >= 0 && s->sim.last_pen.body < RD_BODIES
                           ? rd_body_defs[s->sim.last_pen.body].name : "none",
                       (double)(s->sim.last_pen.ground * 100.0f),
                       (double)(s->sim.last_pen.triangle * 100.0f),
                       s->sim.last_pen.tri_id, s->sim.last_pen.contacts,
                       s->sim.pen_sleep_refusals, s->sim.slept_penetrated);
            }
        }
        double ms = (now_wall() - t0) * 1000.0;
        perf_tick_solver_ms += ms; perf_solver_ms += ms; perf_steps++;
        if (ms > perf_worst_solver_ms) perf_worst_solver_ms = ms;
        if (ms > RD_ROUND_BUDGET_MS && step_acc >= RD_STEP_DT) {
            perf_dropped_s += step_acc;     /* debt dropped, not deferred */
            step_acc = 0.0;
        }
    }
    if (n > perf_max_steps) perf_max_steps = n;
}

/* ---- probes ------------------------------------------------------------ */

void igi_ragdoll_probe(struct Ctx *c, uint32_t func, uint32_t sp)
{
    (void)c;
    if (!mode()) return;
    uint32_t node = RD32(sp + 4u);
    if (func == HOOK_SOLDIER_UPDATE) {
        if (!guest_ok(node, HUMAN_SIZE)) return;
        Soldier *s = soldier_for(node, 1);
        if (!s) return;
        if (s->dead) { s->ticks_post++; return; }
        double p[3]; read_pos(node, p);
        if (!isfinite(p[0]+p[1]+p[2])) return;
        if (s->pos_at > 0.0 && game_time > s->pos_at) {
            double dt = game_time - s->pos_at;
            if (dt >= 0.01 && dt < 0.5)
                for (int k = 0; k < 3; k++) {
                    double v = (p[k] - s->pos[k]) / dt;
                    if (fabs(v) < 8.0) s->vel[k] = s->vel[k]*0.6 + v*0.4;
                }
        }
        memcpy(s->pos, p, sizeof(p));
        s->pos_at = s->last_seen = game_time;
        s->team = (int32_t)RD32(node + HUMAN_TEAM);
        s->state = (int32_t)RD32(node + HUMAN_STATE);
        s->skeleton = (int32_t)RD32(node + HUMAN_SKELETON);
        return;
    }
    if (func != HOOK_PLAYER_UPDATE || !guest_ok(node, HUMAN_SIZE)) return;
    perf_tick_solver_ms = perf_tick_extract_ms = 0.0;
    double wall = now_wall(), dt = 0.0;
    if (last_wall > 0.0) {
        dt = wall - last_wall;
        if (dt <= 0.0 || dt >= 0.25) dt = 0.0;
        game_time += dt;
    }
    last_wall = wall;
    if (node != player_node) {
        memset(soldiers, 0, sizeof(soldiers));
        memset(watches, 0, sizeof(watches));
        memset(world_objs, 0, sizeof(world_objs));
        memset(world_callers, 0, sizeof(world_callers));
        world_callers_n = 0; guns_n = 0; have_player_prev = 0;
        memset(wg_owner, 0, sizeof(wg_owner)); vis_gaps = 0;
        world_ray_calls = world_static_calls = world_overflow = world_rejects = 0;
        world_generation = 0;
        shots_seen = hit_logs = 0; last_shot_id = -1; last_shot_at = -1e9;
        census_counters_reset(); reject_logs = shape_near_logs = 0;
        player_node = node; step_acc = 0.0; census_at = perf_at = game_time;
        sim_list_n = 0;
        rt_log("ragdoll: mission reset player=%08x mode=%d (1=diagnostics 2=writeback)",
               node, mode());
    }
    if (mode() != last_mode) {
        last_mode = mode();
        rt_log("ragdoll: v6 perf+reaction mode=%d envelope-tracks sleep-pen-gate crumple damage-class world=static-render-triangles(lod0,latched-ground+feet-raise,slopes-not-terrain) visibility=expanded-sphere(native only) max_awake=2",
               last_mode);
    }
    read_pos(node, player_pos);
    have_player_pos = isfinite(player_pos[0]+player_pos[1]+player_pos[2]);
    clip_diag();
    poll_deaths();
    poll_watches();
    step_sims(dt);
    visibility_diag();
    if (mode() == 1) corpse_solid_diag();   /* would-push: diagnostics */
    sim_list_rebuild();
    {   double tick_ms = perf_tick_solver_ms + perf_tick_extract_ms;
        if (tick_ms > perf_worst_tick_ms) perf_worst_tick_ms = tick_ms;
        perf_ticks++;
        if (game_time - perf_at >= 1.0) {
            if (perf_steps || perf_builds || perf_skipped)
                rt_log("ragdoll: perf solver=%.1fms extract=%.1fms worst_tick=%.1fms "
                       "worst_round=%.1fms worst_build=%.1fms steps=%u ticks=%u "
                       "max_steps_tick=%d awake=%d tris=%d builds=%u sig_skips=%u "
                       "cache_detections=%u dropped=%.2fs (1s)",
                       perf_solver_ms, perf_extract_ms, perf_worst_tick_ms,
                       perf_worst_solver_ms, perf_worst_extract_ms, perf_steps,
                       perf_ticks, perf_max_steps, perf_max_awake, perf_max_tris,
                       perf_builds, perf_skipped, perf_cache_detections,
                       perf_dropped_s);
            perf_at = game_time;
            perf_solver_ms = perf_extract_ms = perf_worst_tick_ms = 0.0;
            perf_worst_solver_ms = perf_worst_extract_ms = perf_dropped_s = 0.0;
            perf_steps = perf_builds = perf_skipped = perf_ticks = 0;
            perf_cache_detections = 0;
            perf_max_awake = perf_max_steps = perf_max_tris = 0;
        }
    }
    if (game_time - census_at >= 10.0) {
        census_at = game_time;
        int n=0, bound=0, dead=0, sim=0;
        for (int i = 0; i < MAX_SOLDIERS; i++) {
            n += soldiers[i].node != 0; bound += soldiers[i].skel != 0;
            dead += soldiers[i].dead; sim += soldiers[i].sim_on;
        }
        rt_log("ragdoll: census mode=%d soldiers=%d bound=%d dead=%d simulating=%d "
               "skins=%u binds=%u binds_rigid=%u refresh_ok=%u refresh_reject=%u "
               "rejects shape=%u shape_near=%u palette=%u world=%u far=%u "
               "ambiguous=%u dead_near=%u player=%u (interval)",
               mode(), n, bound, dead, sim, cen_skins, cen_binds, cen_binds_rigid,
               cen_refresh_ok, cen_refresh_reject, cen_shape, cen_shape_near,
               cen_palette, cen_world, cen_far, cen_ambig, cen_dead_near, cen_player);
        int nw = 0, sleeping = 0;
        for (int i = 0; i < CORPSE_WATCHES; i++) nw += watches[i].node != 0;
        for (int i = 0; i < MAX_SOLDIERS; i++)
            sleeping += soldiers[i].sim_on && soldiers[i].sim.sleeping;
        rt_log("ragdoll: diag census shots=%u clip_rejects=%u roster=%d watches=%d sleeping=%d vis_gaps=%u",
               shots_seen, clip_rejects, roster_n, nw, sleeping, vis_gaps);
        if (mode() == 1) world_census();
        census_counters_reset();
    }
}

/* ---- skin seam --------------------------------------------------------- */

static int read_palette(uint32_t skel, float pal[RD_BONES][12], uint32_t *bones_out)
{
    if (!guest_ok(skel, 0x10u)) return 0;
    uint32_t bones = RD32(skel + SKEL_BONES);
    if (!guest_ok(bones, RD_BONES * BONE_SIZE)) return 0;
    *bones_out = bones;
    for (int b = 0; b < RD_BONES; b++)
        for (int k = 0; k < 12; k++)
            pal[b][k] = (float)RDF32(bones + (uint32_t)b*BONE_SIZE + BONE_T + 4u*(uint32_t)k);
    return 1;
}
/* D3D world translation -> absolute metres (cigprop.c, device-proven
 * route: camera-relative engine units times G_UNIT). */
static int world_origin(float o[3])
{
    float k = (float)RDF32(G_UNIT);
    if (!isfinite(k) || k <= 0.0f) return 0;
    for (int i = 0; i < 3; i++)
        o[i] = g_rs.world[12+i] / (k * (float)UNITS_PER_METRE)
             + (float)(RDF64(G_CAM_POS + 8u*(uint32_t)i) / UNITS_PER_METRE);
    return isfinite(o[0]+o[1]+o[2]) && fabsf(o[0])+fabsf(o[1])+fabsf(o[2]) > 0.01f;
}
static void desc_name(uint32_t desc, char name[17])
{
    int n = 0;
    if (guest_ok(desc, 0x30u))
        for (int i = 0; i < 16; i++) {
            unsigned ch = RD8(desc + 0x14u + (uint32_t)i);
            if (ch < 32u || ch > 126u) break;
            name[n++] = (char)ch;
        }
    name[n] = '\0';
}

/* Translation geometry rd_init() will demand, checked before a
 * palette is trusted as a snapshot or a binding: pelvis-to-head and
 * every solver segment finite and plausible. This is what makes
 * rigid/LOD calls safe to accept -- an incomplete LOD palette fails
 * here and the previous snapshot is kept, instead of the rigid flag
 * (vertex transform only) discarding every distant soldier. */
static double bone_dist_m(const float pal[RD_BONES][12], int a, int b)
{
    double d[3];
    for (int k = 0; k < 3; k++)
        d[k] = ((double)pal[b][k] - (double)pal[a][k]) / UNITS_PER_METRE;
    return sqrt(d[0]*d[0] + d[1]*d[1] + d[2]*d[2]);
}
static int palette_seed_ok(const float pal[RD_BONES][12])
{
    double trunk = bone_dist_m(pal, 0, 5);
    if (!isfinite(trunk) || trunk < 0.25 || trunk > 1.6) return 0;
    for (int i = 0; i < RD_BODIES; i++) {
        double l = bone_dist_m(pal, rd_body_defs[i].a, rd_body_defs[i].b);
        if (!isfinite(l) || l < 0.02 || l > 0.9) return 0;
    }
    return 1;
}
static int bind_eligible(const Soldier *s)
{
    return s->node && !s->skel && !s->dead && s->skeleton == 1 &&
           game_time - s->last_seen <= 2.0 && guest_ok(s->node, HUMAN_SIZE) &&
           node_alive(s->node);
}

static void write_pose(Soldier *s, uint32_t bones, const float entry[RD_BONES][12],
                       const float origin[3], int origin_ok)
{
    float org[3];
    memcpy(org, origin_ok ? origin : s->origin, sizeof(org));
    if (hypot(org[0]-s->origin[0], org[1]-s->origin[1]) > 3.0 ||
        fabsf(org[2]-s->origin[2]) > 3.0f) {
        if (s->write_skips++ < 4)
            rt_log("ragdoll: write skipped node=%08x origin moved %.2f,%.2f,%.2f vs seed "
                   "%.2f,%.2f,%.2f", s->node, (double)org[0],(double)org[1],(double)org[2],
                   (double)s->origin[0],(double)s->origin[1],(double)s->origin[2]);
        return;
    }
    if (s->have_write && (s->writes < 4 || s->writes % 300 == 0)) {
        float dt_max = 0.0f, dr_max = 0.0f;
        for (int b = 0; b < RD_BONES; b++)
            for (int k = 0; k < 12; k++) {
                float d = fabsf(entry[b][k] - s->last_write[b][k]);
                if (k < 3) { if (d > dt_max) dt_max = d; }
                else if (d > dr_max) dr_max = d;
            }
        rt_log("ragdoll: palette node=%08x entry_matches_last_write=%d max_t_diff=%.3fm "
               "max_r_diff=%.4f writes=%u (guest rewrites palette: %s)",
               s->node, dt_max < 4.0f && dr_max < 0.001f,
               (double)(dt_max/(float)UNITS_PER_METRE), (double)dr_max, s->writes,
               dt_max < 4.0f ? "no" : "yes");
    }
    /* Build and validate the whole pose before any guest write. */
    float out[RD_BONES][12];
    int valid[RD_BONES];
    for (int b = 0; b < RD_BONES; b++) {
        valid[b] = 1;
        for (int k = 0; k < 12; k++) valid[b] &= isfinite(s->palette[b][k]) != 0;
        if (!valid[b]) continue;
        const RdBody *body = &s->sim.b[rd_bone_body[b]];
        RdQuat d = rd_body_delta(body);
        /* Double throughout: sim positions are local, and the float
         * wrapper would round the absolute result to ~4 mm at
         * z ~42581 m. */
        double seed[3], w[3];
        for (int k = 0; k < 3; k++)
            seed[k] = (double)s->origin[k] + (double)s->palette[b][k] / UNITS_PER_METRE;
        rd_body_map_d(body, seed, w);
        for (int k = 0; k < 3; k++)
            out[b][k] = (float)((w[k] - (double)org[k]) * UNITS_PER_METRE);
        /* Rows of D, then D * seed R (skinning: world = R*local + T). */
        RdVec col[3] = { rd_qrot(d, rd_v(1,0,0)), rd_qrot(d, rd_v(0,1,0)),
                         rd_qrot(d, rd_v(0,0,1)) };
        float dm[3][3] = { {col[0].x,col[1].x,col[2].x},
                           {col[0].y,col[1].y,col[2].y},
                           {col[0].z,col[1].z,col[2].z} };
        for (int r = 0; r < 3; r++)
            for (int k = 0; k < 3; k++)
                out[b][3+3*r+k] = dm[r][0]*s->palette[b][3+k]
                                 + dm[r][1]*s->palette[b][6+k]
                                 + dm[r][2]*s->palette[b][9+k];
        for (int k = 0; k < 12; k++)
            if (!isfinite(out[b][k]) || (k < 3 && fabsf(out[b][k]) > 40.0f*(float)UNITS_PER_METRE))
                return;               /* whole pose refused, retail */
    }
    for (int b = 0; b < RD_BONES; b++) {
        if (!valid[b]) continue;
        for (int k = 0; k < 12; k++)
            WRF32(bones + (uint32_t)b*BONE_SIZE + BONE_T + 4u*(uint32_t)k, out[b][k]);
        memcpy(s->last_write[b], out[b], sizeof(out[b]));
    }
    s->have_write = 1;
    s->writes++;
}

void igi_ragdoll_skin_capture(uint32_t mesh, uint32_t desc, uint32_t skel, uint32_t rigid)
{
    int m = mode();
    if (!m || !skel) return;
    cen_skins++;
    float pal[RD_BONES][12]; uint32_t bones;
    if (!read_palette(skel, pal, &bones)) return;
    float origin[3] = {0,0,0};
    int origin_ok = world_origin(origin);
    int nverts = guest_ok(mesh, 0x20u) ? (int32_t)RD32(mesh + 0x10u) : -1;

    Soldier *bound = NULL;
    for (int i = 0; i < MAX_SOLDIERS; i++)
        if (soldiers[i].node && soldiers[i].skel == skel) {
            bound = &soldiers[i];
            break;
        }
    if (bound) {
        bound->skin_calls++;
        bound->last_skin_at = game_time;
        bound->vis_gap_logged = 0;
        watch_skin(skel);
        bound->rigid_calls += rigid != 0;
        /* Log when what is being skinned changes (at most every 2 s),
         * else a 30 s heartbeat -- not a line every 5 s per soldier. */
        int changed = !bound->census_valid || mesh != bound->census_mesh ||
                      desc != bound->census_desc || rigid != bound->census_rigid ||
                      nverts != bound->census_nverts ||
                      bound->dead != bound->census_dead ||
                      bound->sim_on != bound->census_sim;
        if (!bound->census_valid ||
            (changed && game_time - bound->census_at >= 2.0) ||
            game_time - bound->census_at >= 30.0) {
            bound->census_at = game_time;
            bound->census_valid = 1;
            bound->census_mesh = mesh; bound->census_desc = desc;
            bound->census_rigid = rigid; bound->census_nverts = nverts;
            bound->census_dead = bound->dead; bound->census_sim = bound->sim_on;
            char name[17]; desc_name(desc, name);
            rt_log("ragdoll: skin-census node=%08x skel=%08x calls=%u rigid=%u mesh=%08x "
                   "desc=%08x name='%s' rigid_arg=%u nverts=%d dead=%d sim=%d "
                   "snapshot_age=%.2fs snapshot_rigid=%d refresh_ok=%u refresh_reject=%u",
                   bound->node, skel, bound->skin_calls, bound->rigid_calls, mesh, desc,
                   name, rigid, nverts, bound->dead, bound->sim_on,
                   bound->have_snapshot ? game_time - bound->snapshot_at : -1.0,
                   bound->snapshot_rigid, bound->refresh_ok, bound->refresh_reject);
        }
        if (bound->sim_on) {
            if (m >= 2) write_pose(bound, bones, pal, origin, origin_ok);
            return;
        }
        if (bound->dead || !guest_ok(bound->node, HUMAN_SIZE) ||
            !node_alive(bound->node)) return;
        /* Last-alive snapshot from ANY call, rigid included: the
         * palette is the same skeleton whatever the vertex transform.
         * Re-verified against the node and the solver's own seed
         * geometry; a call that fails keeps the previous snapshot. */
        double px = origin[0] + pal[0][0]/UNITS_PER_METRE;
        double py = origin[1] + pal[0][1]/UNITS_PER_METRE;
        double pz = origin[2] + pal[0][2]/UNITS_PER_METRE;
        if (origin_ok && isfinite(px+py+pz) &&
            hypot(px-bound->pos[0], py-bound->pos[1]) <= 1.0 &&
            fabs(pz - bound->pos[2]) <= 0.7 && palette_seed_ok(pal)) {
            memcpy(bound->palette, pal, sizeof(pal));
            memcpy(bound->origin, origin, sizeof(origin));
            bound->have_snapshot = 1;
            bound->snapshot_rigid = rigid != 0;
            bound->snapshot_at = game_time;
            bound->refresh_ok++; cen_refresh_ok++;
        } else {
            bound->refresh_reject++; cen_refresh_reject++;
        }
        return;
    }
    /* Initial binding only: upright human, world known, rigid or not.
     * Foot height from the LOWER ankle, so a raised leg does not fail
     * an otherwise upright soldier. */
    float dz_head = (pal[5][2]-pal[0][2]) / (float)UNITS_PER_METRE;
    float ankle_z = fminf(pal[25][2], pal[30][2]);
    float dz_foot = (pal[0][2]-ankle_z) / (float)UNITS_PER_METRE;
    if (!isfinite(dz_head+dz_foot) || dz_head < 0.35f || dz_head > 1.4f ||
        dz_foot < 0.3f || dz_foot > 1.4f) {
        cen_shape++;
        /* Capped sample of the shape rejects that were actually near
         * an eligible unbound soldier: the rest is scenery. */
        if (origin_ok) {
            double px = origin[0] + pal[0][0]/UNITS_PER_METRE;
            double py = origin[1] + pal[0][1]/UNITS_PER_METRE;
            Soldier *near = NULL; double nd = 1e9;
            for (int i = 0; i < MAX_SOLDIERS; i++) {
                Soldier *c = &soldiers[i];
                if (!bind_eligible(c)) continue;
                double d = hypot(px-c->pos[0], py-c->pos[1]);
                if (d < nd) { nd = d; near = c; }
            }
            if (near && nd <= 2.0) {
                cen_shape_near++;
                if (shape_near_logs < 12) {
                    shape_near_logs++;
                    char name[17]; desc_name(desc, name);
                    rt_log("ragdoll: shape-near skel=%08x rigid_arg=%u nverts=%d name='%s' "
                           "dz_head=%.2f dz_foot=%.2f dz_ankles=%.2f,%.2f nearest=%08x "
                           "dist=%.2f palette_seed_ok=%d",
                           skel, rigid, nverts, name, (double)dz_head, (double)dz_foot,
                           (double)((pal[0][2]-pal[25][2])/(float)UNITS_PER_METRE),
                           (double)((pal[0][2]-pal[30][2])/(float)UNITS_PER_METRE),
                           near->node, nd, palette_seed_ok(pal));
                }
            }
        }
        return;
    }
    if (!origin_ok) { cen_world++; return; }
    if (!palette_seed_ok(pal)) { cen_palette++; return; }
    double px = origin[0] + pal[0][0]/UNITS_PER_METRE;
    double py = origin[1] + pal[0][1]/UNITS_PER_METRE;
    double pz = origin[2] + pal[0][2]/UNITS_PER_METRE;
    if (have_player_pos && hypot(px-player_pos[0], py-player_pos[1]) < 1.0) {
        cen_player++; return;
    }
    Soldier *best = NULL; double bd = 1e9, second = 1e9, dead_d = 1e9;
    for (int i = 0; i < MAX_SOLDIERS; i++) {
        Soldier *s = &soldiers[i];
        if (s->node && s->dead) {
            double d = hypot(px-s->pos[0], py-s->pos[1]);
            if (d < dead_d) dead_d = d;
            continue;
        }
        if (!bind_eligible(s)) continue;
        double d = hypot(px-s->pos[0], py-s->pos[1]);
        if (d < bd) { second = bd; bd = d; best = s; }
        else if (d < second) second = d;
    }
    if (!best || bd > BIND_MAX_M || fabs(pz - best->pos[2]) > 0.7) {
        cen_far++;
        if (reject_logs < 12 && best) {
            reject_logs++;
            rt_log("ragdoll: bind reject skel=%08x rigid_arg=%u pelvis=%.2f,%.2f,%.2f "
                   "nearest=%08x dist=%.2f dz=%.2f second=%.2f",
                   skel, rigid, px, py, pz, best->node, bd,
                   pz-best->pos[2], second > 1e8 ? -1.0 : second);
        }
        return;
    }
    /* A corpse nearer than the best living soldier means this palette
     * is at least as likely to be the corpse's: never bind it. */
    if (dead_d < bd) { cen_dead_near++; return; }
    if (second < 1e8 && second - bd < BIND_MARGIN_M) { cen_ambig++; return; }
    best->skel = skel;
    memcpy(best->palette, pal, sizeof(pal));
    memcpy(best->origin, origin, sizeof(origin));
    best->have_snapshot = 1;
    best->snapshot_rigid = rigid != 0;
    best->snapshot_at = game_time;
    cen_binds++; cen_binds_rigid += rigid != 0;
    char name[17]; desc_name(desc, name);
    uint32_t models = guest_ok(best->node, HUMAN_SIZE) ? RD32(best->node+HUMAN_MODELS) : 0;
    rt_log("ragdoll: bind node=%08x skel=%08x dist=%.3f second=%.3f dz=%.3f desc=%08x "
           "name='%s' models=%08x team=%d rigid_arg=%u nverts=%d "
           "origin=%.2f,%.2f,%.2f nodepos=%.2f,%.2f,%.2f",
           best->node, skel, bd, second > 1e8 ? -1.0 : second, pz-best->pos[2], desc,
           name, models, best->team, rigid, nverts, (double)origin[0],(double)origin[1],
           (double)origin[2], best->pos[0], best->pos[1], best->pos[2]);
}
