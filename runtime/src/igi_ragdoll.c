/* Stage-1 Euphoria-style active ragdoll: our own behaviour recreation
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
 * Known stage-1 limits, by design: one latched ground plane
 * (node z - 0.97 m at last alive), no walls/slopes/stairs/props, no
 * hit body part (damage delta + player-direction proxy only, capped),
 * weapon-chain bones 20-22 carried by the right hand, corpse/corpses
 * do not collide, max 2 awake sims.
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
    double census_at;
    uint32_t census_mesh, census_desc, census_rigid;
    int census_nverts, census_dead, census_sim, census_valid;
} Soldier;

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
static uint32_t soldier_type(void)
{
    static uint32_t t = 0xFFFFu;
    if (t != 0xFFFFu) return t;
    for (uint32_t i = 0; i < TASK_TYPE_COUNT; i++) {
        uint32_t e = TASK_TYPES + i * 0x30u, n = RD32(e);
        if (RD8(e + 0x25u) && n >= GUEST_IMAGE_BASE && n < g_guest_mem_size &&
            strncmp((const char *)g_mem + n, "HumanSoldier", 64) == 0)
            return t = i;
    }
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
    float ground = (float)(s->pos[2] - 0.97);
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
    rd_add_velocity(&s->sim, rd_v((float)s->vel[0], (float)s->vel[1], 0.0f));
    /* Proxy only: no hit part/direction exists in the seams. Direction
     * player->soldier, magnitude from the killing damage delta, capped
     * in the solver. Wrong for AI-vs-AI/grenades -- logged as proxy. */
    float ratio = max_health > 0.0f ? delta / max_health : 0.3f;
    float speed = 1.0f + 1.6f * rd_clampf(ratio, 0.0f, 1.0f);
    RdVec dir = have_player_pos
        ? rd_v((float)(s->pos[0]-player_pos[0]), (float)(s->pos[1]-player_pos[1]), 0.12f)
        : rd_v(0, 1, 0.12f);
    rd_impulse(&s->sim, dir, speed);
    s->sim_on = 1;
    rt_log("ragdoll: sim start node=%08x skel=%08x mode=%d ground=%.2f feet_z=%.2f,%.2f "
           "vel=%.2f,%.2f proxy_impulse=%.2fm/s dir=%.2f,%.2f delta=%.3f "
           "snapshot_rigid=%d snapshot_age=%.2fs refresh_ok=%u refresh_reject=%u "
           "seed_expand=%.1fdeg joint=%d axis=%d",
           s->node, s->skel, mode(), (double)ground, (double)bones[25][2],
           (double)bones[30][2], s->vel[0], s->vel[1], (double)speed,
           (double)rd_norm(dir).x, (double)rd_norm(dir).y, (double)delta,
           s->snapshot_rigid, game_time - s->snapshot_at, s->refresh_ok,
           s->refresh_reject, (double)s->sim.seed_expand_deg,
           s->sim.seed_expand_joint, s->sim.seed_expand_axis);
}

static void poll_deaths(void)
{
    for (int i = 0; i < MAX_SOLDIERS; i++) {
        Soldier *s = &soldiers[i];
        if (!s->node) continue;
        if (!guest_ok(s->node, HUMAN_SIZE) ||
            (soldier_type() != 0xFFFFu && RD16(s->node + HUMAN_TYPE) != soldier_type())) {
            if (s->sim_on)
                rt_log("ragdoll: sim stop node=%08x node invalid/type changed, retail", s->node);
            memset(s, 0, sizeof(*s));
            continue;
        }
        if (!s->dead) {
            if (node_alive(s->node)) {
                s->seen_alive = 1;
                s->damage_prev = (float)RDF32(s->node + HUMAN_DAMAGE);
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
            if (s->seen_alive && s->skeleton == 1)
                start_sim(s, dmg - s->damage_prev, max);
            else
                s->sim_failed = 1;
            continue;
        }
        /* Corpse lifetime evidence without the 1/s spam: t ~1/5/30 s,
         * plus any state/active change. */
        {
            static const double marks[3] = { 1.0, 5.0, 30.0 };
            double age = game_time - s->death_at;
            int state = (int32_t)RD32(s->node + HUMAN_STATE);
            int active = RD8(s->node + HUMAN_ACTIVE);
            int due = s->corpse_marks < 3 && age >= marks[s->corpse_marks];
            int changed = state != s->corpse_state || active != s->corpse_active;
            if (due || changed) {
                while (s->corpse_marks < 3 && age >= marks[s->corpse_marks])
                    s->corpse_marks++;
                s->corpse_state = state; s->corpse_active = active;
                s->sample_at = game_time;
                double p[3]; read_pos(s->node, p);
                rt_log("ragdoll: corpse node=%08x t=%.1fs state=%d active3318=%d "
                       "pos=%.2f,%.2f,%.2f soldier_ticks_post=%u skin_calls=%u rigid=%u "
                       "writes=%u skips=%u sim=%d sleeping=%d",
                       s->node, age, state, active,
                       p[0], p[1], p[2], s->ticks_post, s->skin_calls, s->rigid_calls,
                       s->writes, s->write_skips, s->sim_on,
                       s->sim_on ? s->sim.sleeping : 0);
            }
        }
        if (s->sim_on && (!RD8(s->node + HUMAN_ACTIVE) ||
                          game_time - s->death_at > CORPSE_KEEP_S)) {
            rt_log("ragdoll: sim stop node=%08x active3318=%d age=%.1fs, retail",
                   s->node, RD8(s->node + HUMAN_ACTIVE), game_time - s->death_at);
            s->sim_on = 0;
        }
    }
}

static void step_sims(double dt)
{
    step_acc += dt;
    int n = 0;
    while (step_acc >= 1.0/30.0 && n++ < 4) {
        step_acc -= 1.0/30.0;
        for (int i = 0; i < MAX_SOLDIERS; i++) {
            Soldier *s = &soldiers[i];
            if (!s->sim_on) continue;
            int was_sleeping = s->sim.sleeping;
            if (!rd_step(&s->sim, 1.0f/30.0f)) {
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
                       "head=%.2f,%.2f,%.2f contacts=%u seed_expand=%.1fdeg "
                       "joint=%d(%s) axis=%d", s->node, (double)s->sim.time,
                       pelvis[0], pelvis[1], pelvis[2], head[0], head[1], head[2],
                       s->sim.contacts, (double)s->sim.seed_expand_deg,
                       s->sim.seed_expand_joint,
                       s->sim.seed_expand_joint >= 0 && s->sim.seed_expand_joint < RD_JOINTS
                           ? s->sim.j[s->sim.seed_expand_joint].name : "none",
                       s->sim.seed_expand_axis);
            }
        }
    }
    if (step_acc > 0.25) step_acc = 0.0;   /* pause: never catch up */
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
    double wall = now_wall(), dt = 0.0;
    if (last_wall > 0.0) {
        dt = wall - last_wall;
        if (dt <= 0.0 || dt >= 0.25) dt = 0.0;
        game_time += dt;
    }
    last_wall = wall;
    if (node != player_node) {
        memset(soldiers, 0, sizeof(soldiers));
        census_counters_reset(); reject_logs = shape_near_logs = 0;
        player_node = node; step_acc = 0.0; census_at = game_time;
        rt_log("ragdoll: mission reset player=%08x mode=%d (1=diagnostics 2=writeback)",
               node, mode());
    }
    if (mode() != last_mode) {
        last_mode = mode();
        rt_log("ragdoll: v2 stage1 mode=%d bodies=16 local-frame rigid-snapshots ground=latched-plane max_awake=2",
               last_mode);
    }
    read_pos(node, player_pos);
    have_player_pos = isfinite(player_pos[0]+player_pos[1]+player_pos[2]);
    poll_deaths();
    step_sims(dt);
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
