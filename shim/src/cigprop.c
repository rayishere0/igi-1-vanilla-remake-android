/* Cigarette prop + ember + smoke. See shim/include/cigprop.h.
 *
 * Clip 96 timeline constants live in shim/include/cig_timing.h
 * (shared with the scheduler; update there for clip v2): drag holds,
 * exhale gaps and the throw beat below drive ember brightening, smoke
 * emission and the ballistic throw, keyed off a host-side clip clock
 * started at detection. The prop itself follows the live hand bone, so
 * small clock error only shifts ember/smoke phase, never the mesh. */
#include "cigprop.h"
#include "cig_timing.h"

#if defined(__APPLE__)
#define GL_SILENCE_DEPRECATION
#include <OpenGL/gl.h>
#elif defined(__vita__)
#include <vitaGL.h>
#else
#include <GL/gl.h>
#endif
#include "render.h"
#include "render_queue.h"
#include "render_backend.h"

#include "runtime.h"
#include "vita_settings.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

/* Guest layout (native_mesh.c / native_skin.c / igi_cheats.c). */
#define OBJ_POS     0x20u   /* double[3] */
#define OBJ_ROT     0x70u   /* float[9] rows, world = rot * local + pos */
#define OBJ_SCALE   0x98u   /* float[3] */
#define SKEL_BONES  0x08u   /* bone array pointer */
#define BONE_SIZE   0x84u
#define BONE_T      0x18u   /* translation float[3], rotation rows +0x24 */
#define HUMAN_SLOT23 524u   /* input-frame slot 23 float (inferred) */
/* Guest world/palette positions are engine units, 4096 per metre
 * (anim rest/root tracks, BonePose positions, obj +0x20 -- all
 * units; weapon attach sums obj_pos + bone_t in that space).
 * Everything host-side below is metres: convert at read. D3D
 * render space is a THIRD space -- camera-relative engine units
 * times the guest unit factor k (G_UNIT; native_static.c
 * world_matrix and native_tquad.c both build translation and 3x3
 * that way) -- so both render conversions use 4096*k, read live,
 * never guessed. Guessing 1-or-4096 from the near plane landed
 * the origin on the guard but shrank every local offset by the
 * missing factor (~4x on device, 2026-12-12): grip 1.61 m in the
 * log, cigarette and smoke drawn at his thigh. The
 * shape gate's metre spans rejected 100% of captures before
 * this conversion existed (PR #31 census shape=skins). */
#define UNITS_PER_METRE 4096.0f
#define HUMAN_STATE  764u   /* body state int (35 = play animation) */
#define G_CAM_ROT    0x00BCAAE0u /* float[9] world-to-view rows */
#define G_CAM_POS    0x00BCAB08u /* double[3] world position, engine units */
#define G_UNIT       0x00BCABECu /* float k: engine units -> D3D render space */

#define MAX_TRACKS 32
#define MAX_PROPS  4
#define MAX_PARTICLES 256
#define MAX_VERTS 2048

/* Clip timing constants (drag table, throw, appear, length):
 * shim/include/cig_timing.h -- the one place clip v2 updates. */

typedef struct SkinTrack {
    uint32_t skel, obj;
    double seen;
    float hand[3], mouth[3], axis[3], root[3], facing[3], right[3];
    float hand_local[3], hand_clip[3], mouth_local_z, dist;
    float grip[3], local_hand[3], local_mouth[3], local_grip[3];
    float finger_len[2];
    float world[3]; int world_valid;
} SkinTrack;

typedef struct Prop {
    int active, thrown, resting;
    uint32_t skel, obj, node;
    double clip_start, last_frame;
    float hand[3], mouth[3], axis[3], root[3], facing[3], right[3];
    float grip[3];
    double anchor_logged;
    float prev_hand[3], hand_vel[3];
    float throw_pos[3], throw_vel[3], throw_axis[3], ground_z;
    double throw_time;
    unsigned drags_logged;
    float wisp_acc, exhale_acc;
    int smoke_logged;
} Prop;

typedef struct Particle {
    float pos[3], vel[3], age, life, size, alpha;
    int live;
} Particle;

static SkinTrack tracks[MAX_TRACKS];
static Prop props[MAX_PROPS];
static Particle particles[MAX_PARTICLES];
static unsigned rng_state = 0x9E3779B9u;
static double last_frame_time;
static float scene_view[16], scene_proj[16];
static int scene_vp[4];
static float scene_vp_minz, scene_vp_maxz;
static float scene_render_scale; /* render units per metre, same pass */
static float scene_cam[3];      /* camera at that same human skin */
static int scene_valid;
static uint32_t player_skel;
static double player_skel_seen;
/* Census diagnostics (1 s): discriminate detection vs queue vs draw. */
static unsigned cen_skins, cen_reject, cen_humans, cen_draws;
static float cen_hand_mouth_min;
static double cen_last;
/* Reject reasons: which plausibility gate fired. Ray's PR #30 log had
 * reject == skins with humans=0, so the census must name the gate and
 * dump one raw sample per reason instead of a single opaque count. */
enum { REJ_ARGS, REJ_BONES, REJ_NONFINITE, REJ_SHAPE, REJ_OBJPOS,
       REJ_OBJROT, REJ_COUNT };
static unsigned cen_rej[REJ_COUNT];
static int rej_sampled[REJ_COUNT];
static void rej(int reason, uint32_t obj, uint32_t skel, uint32_t bones,
                const float lt[20][3], const double pos[3],
                const float rot[9])
{
    cen_reject++;
    cen_rej[reason]++;
    if (rej_sampled[reason])
        return;
    rej_sampled[reason] = 1;
    static const char *names[REJ_COUNT] = {
        "args", "bones", "nonfinite", "shape", "objpos", "objrot" };
    float rn[3] = { 0, 0, 0 };
    if (rot)
        for (int r = 0; r < 3; r++)
            rn[r] = sqrtf(rot[3*r]*rot[3*r] + rot[3*r+1]*rot[3*r+1] +
                          rot[3*r+2]*rot[3*r+2]);
    rt_log("cigprop: reject-sample reason=%s obj=%08x skel=%08x bones=%08x "
           "b0=%.2f,%.2f,%.2f b5z=%.2f b7z=%.2f b18=%.2f,%.2f,%.2f "
           "objpos=%.2f,%.2f,%.2f rotnorm=%.2f,%.2f,%.2f",
           names[reason], obj, skel, bones,
           lt ? lt[0][0] : 0, lt ? lt[0][1] : 0, lt ? lt[0][2] : 0,
           lt ? lt[5][2] : 0, lt ? lt[7][2] : 0,
           lt ? lt[18][0] : 0, lt ? lt[18][1] : 0, lt ? lt[18][2] : 0,
           pos ? pos[0] : 0, pos ? pos[1] : 0, pos ? pos[2] : 0,
           rn[0], rn[1], rn[2]);
}

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec / 1e9;
}

int cigprop_enabled(void)
{
    return vita_setting_get(VS_CIG_PROP) != 0;
}

static float frand(void)
{
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 17;
    rng_state ^= rng_state << 5;
    return (float)(rng_state & 0xFFFFFFu) / 16777216.0f;
}

static void vsub(const float a[3], const float b[3], float o[3])
{
    o[0] = a[0] - b[0]; o[1] = a[1] - b[1]; o[2] = a[2] - b[2];
}
static float vlen(const float a[3])
{
    return sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
}
static void vnorm(float a[3])
{
    float l = vlen(a);
    if (l > 1e-6f) { a[0] /= l; a[1] /= l; a[2] /= l; }
}
static void vcopy(float d[3], const float s[3])
{
    d[0] = s[0]; d[1] = s[1]; d[2] = s[2];
}
static int finite3(const float a[3])
{
    return isfinite(a[0]) && isfinite(a[1]) && isfinite(a[2]);
}

/* D3D render units per metre (4096*k), or 0 if k is not sane yet. */
static float render_per_metre(void)
{
    float k = (float)RDF32(G_UNIT);
    return (isfinite(k) && k > 0.0f) ? k * UNITS_PER_METRE : 0.0f;
}
static void cam_pos_m(float o[3])
{
    for (int i = 0; i < 3; i++)
        o[i] = (float)(RDF64(G_CAM_POS + 8u * (uint32_t)i) / UNITS_PER_METRE);
}
static int guest_ok(uint32_t a, uint32_t n)
{
    return a >= 0x10000u && a + n >= a && a + n < g_guest_mem_size;
}

/* ---- detection / attachment ------------------------------------------- */

static Prop *prop_for_skel(uint32_t skel)
{
    for (int i = 0; i < MAX_PROPS; i++)
        if (props[i].active && skel && props[i].skel == skel)
            return &props[i];
    return NULL;
}

static Prop *prop_alloc(void)
{
    for (int i = 0; i < MAX_PROPS; i++)
        if (!props[i].active) {
            memset(&props[i], 0, sizeof(props[i]));
            props[i].active = 1;
            return &props[i];
        }
    return NULL;
}

static void prop_attach(Prop *p, const SkinTrack *t, double clip_start,
                        const char *how)
{
    p->skel = t ? t->skel : 0;
    p->obj = t ? t->obj : 0;
    p->clip_start = clip_start;
    p->last_frame = now_s();
    if (t) {
        vcopy(p->hand, t->hand); vcopy(p->mouth, t->mouth);
        vcopy(p->axis, t->axis); vcopy(p->root, t->root);
        vcopy(p->facing, t->facing); vcopy(p->right, t->right);
        vcopy(p->grip, t->grip);
        vcopy(p->prev_hand, t->grip);
    }
    rt_log("cigprop: attached node=%08x skel=%08x obj=%08x via %s",
           p->node, p->skel, p->obj, how);
}

static void prop_throw(Prop *p, const char *why)
{
    if (!p->active || p->thrown)
        return;
    p->thrown = 1;
    p->throw_time = now_s();
    vcopy(p->throw_pos, p->grip);
    vcopy(p->throw_axis, p->axis);
    /* Hand velocity scaled up for a readable arc, plus a flick out
     * to the guard's right/forward. Alert throw (clip 97) is harder. */
    float k = 1.6f;
    p->throw_vel[0] = p->hand_vel[0] * k + p->right[0] * 0.7f + p->facing[0] * 0.3f;
    p->throw_vel[1] = p->hand_vel[1] * k + p->right[1] * 0.7f + p->facing[1] * 0.3f;
    p->throw_vel[2] = p->hand_vel[2] * k + 0.4f;
    p->ground_z = p->root[2] + 0.02f;
    rt_log("cigprop: thrown node=%08x (%s)", p->node, why);
}

/* Anchor a live track to the soldier NODE, not the render matrix:
 * palette is origin-relative with facing baked in, and retail
 * attachments are object position (Human+32) + bone translation
 * (0x4600C0). g_rs.world at skin entry may be stale/previous-draw;
 * it is used only to claim which skeleton is the guard. Node z is
 * pelvis height, so root (ground, for throw) is 0.97 m below. */
static void prop_apply_track(Prop *p, const SkinTrack *t)
{
    vcopy(p->axis, t->axis); vcopy(p->facing, t->facing);
    vcopy(p->right, t->right);
    if (p->node && guest_ok(p->node, 0x40u)) {
        float np[3];
        for (int i = 0; i < 3; i++) {
            np[i] = (float)(RDF64(p->node + OBJ_POS + 8u * (uint32_t)i)
                            / UNITS_PER_METRE);
            p->hand[i] = np[i] + t->local_hand[i];
            p->mouth[i] = np[i] + t->local_mouth[i];
            p->grip[i] = np[i] + t->local_grip[i];
            p->root[i] = np[i];
        }
        p->root[2] -= 0.97f;
    } else {
        vcopy(p->hand, t->hand); vcopy(p->mouth, t->mouth);
        vcopy(p->grip, t->grip); vcopy(p->root, t->root);
        p->root[2] -= 0.97f;
    }
}

/* ---- skinning seam ----------------------------------------------------- */

/* Scene transforms from an ACCEPTED HUMAN skin only. Capturing on
 * any skin let a later non-human pass (the census shows ~1/frame:
 * the first-person weapon/near-camera rig) overwrite view/proj/
 * viewport with its own, more zoomed projection. Device screenshot
 * 2026-12-12: cigarette ~1.8x too long/thick and displaced radially
 * from screen centre onto the beanie, while seam v4 showed k=0.001,
 * identity world 3x3 and joint-correct palette (b0=0, standing
 * b18=-0.03,0.22,0.23 vs FK -0.037,0.226,0.234) -- a projection
 * zoom, not an anchor or 0.97 m root error (that offset never
 * touches the live grip). Last accepted human matrices persist
 * across frames with no human skin. Camera is captured with them,
 * not re-read at present. */
static void capture_scene(void)
{
    int mats_ok = fabsf(g_rs.proj[0]) > 0.01f &&
                  fabsf(g_rs.proj[5]) > 0.01f &&
                  (fabsf(g_rs.view[12]) > 0.001f ||
                   fabsf(g_rs.view[13]) > 0.001f ||
                   fabsf(g_rs.view[14]) > 0.001f ||
                   fabsf(g_rs.view[0] - 1.0f) > 0.001f ||
                   fabsf(g_rs.view[5] - 1.0f) > 0.001f);
    if (g_rs.vp_w <= 0 || g_rs.vp_h <= 0 || !mats_ok)
        return;
    memcpy(scene_view, g_rs.view, sizeof(scene_view));
    memcpy(scene_proj, g_rs.proj, sizeof(scene_proj));
    scene_vp[0] = g_rs.vp_x; scene_vp[1] = g_rs.vp_y;
    scene_vp[2] = g_rs.vp_w; scene_vp[3] = g_rs.vp_h;
    scene_vp_minz = g_rs.vp_minz; scene_vp_maxz = g_rs.vp_maxz;
    scene_render_scale = render_per_metre();
    cam_pos_m(scene_cam);
    scene_valid = 1;
}

void cigprop_skin_capture(uint32_t obj, uint32_t skel)
{
    if (!cigprop_enabled())
        return;
    cen_skins++;
    if (!guest_ok(obj, 0xA8u) || !guest_ok(skel, 0x10u)) {
        rej(REJ_ARGS, obj, skel, 0, NULL, NULL, NULL);
        return;
    }
    uint32_t bones = RD32(skel + SKEL_BONES);
    if (!guest_ok(bones, 20u * BONE_SIZE)) {
        rej(REJ_BONES, obj, skel, bones, NULL, NULL, NULL);
        return;
    }
    /* Bone translations (object-local, engine units -> metres). */
    float lt[20][3];
    for (int b = 0; b < 20; b++) {
        uint32_t a = bones + (uint32_t)b * BONE_SIZE + BONE_T;
        lt[b][0] = (float)RDF32(a) / UNITS_PER_METRE;
        lt[b][1] = (float)RDF32(a + 4u) / UNITS_PER_METRE;
        lt[b][2] = (float)RDF32(a + 8u) / UNITS_PER_METRE;
        /* Only the bones actually read must be finite; native_skin.c
         * touches only vertex-referenced bones, so an unused NaN bone
         * must not reject a human. */
        if ((b == 0 || b == 5 || b == 7 || b == 17 || b == 18 ||
             b == 19) && !finite3(lt[b])) {
            rej(REJ_NONFINITE, obj, skel, bones, lt, NULL, NULL);
            return;
        }
    }
    /* Human plausibility on RELATIVE heights only. The PR #30 log
     * rejected 100% of captures: absolute-z gates (pelvis 0.6-1.3)
     * assume origin-relative palette translations, but if the
     * palette carries world elevation every guard on raised terrain
     * fails. Relative spans hold in either space: head ~0.86 above
     * pelvis, mouth ~0.55, hand within reach. */
    float dz_head = lt[5][2] - lt[0][2];
    float dz_mouth = lt[7][2] - lt[0][2];
    float dz_hand = lt[18][2] - lt[0][2];
    float dxy_hand = sqrtf((lt[18][0]-lt[0][0])*(lt[18][0]-lt[0][0]) +
                           (lt[18][1]-lt[0][1])*(lt[18][1]-lt[0][1]));
    float dxy_head = sqrtf((lt[5][0]-lt[0][0])*(lt[5][0]-lt[0][0]) +
                           (lt[5][1]-lt[0][1])*(lt[5][1]-lt[0][1]));
    if (dz_head < 0.35f || dz_head > 1.4f ||
        dz_mouth < 0.2f || dz_mouth > 1.1f ||
        dz_hand < -1.2f || dz_hand > 1.4f ||
        dxy_hand > 2.5f || dxy_head > 1.5f) {
        rej(REJ_SHAPE, obj, skel, bones, lt, NULL, NULL);
        return;
    }
    /* v3 (Ray 2026-12-12 log: shape 30 + objpos 60 of 90 skins/s =
     * 1 non-human + 2 human skin calls per ~30 fps frame; every human
     * failed objpos). skin_mesh's second argument is NOT a scene
     * Object: native_skin.c never reads it (only overwrites its stack
     * slot with the VB base), and nativebench.py puts a name string at
     * obj+0x14 -- a mesh/model descriptor, whose name bytes read as a
     * double[3] at +0x20 are garbage/non-finite, which is all the
     * objpos gate ever checked. Do not read pos/rot/scale from it.
     * The palette is origin-relative and world-oriented (drawable
     * 3x3 applied above the root, world position added at use --
     * old-port BoneObject.Pose / 0x4D38C0; retail weapon attach is
     * object position + bone position). The position added at use in
     * the D3D draw is the world-matrix translation, captured here
     * from g_rs.world at skin time. If it is identity/stale the track
     * is marked world_valid=0 and the seam log says so -- the
     * scheduler attach then falls back to FK, it does not reject. */
    float world[3] = { g_rs.world[12], g_rs.world[13], g_rs.world[14] };
    float wscale = render_per_metre();  /* 4096*k, never guessed */
    if (wscale > 0.0f)
        for (int i = 0; i < 3; i++)
            world[i] /= wscale;
    /* Guest D3D world matrices are CAMERA-RELATIVE (native_static.c
     * world_matrix: obj pos - G_CAM_POS, times the unit; native_tquad.c
     * same), while soldier nodes are absolute. Comparing them directly
     * meant the scheduler could never claim its guard and the FK
     * fallback drew instead. Restore absolute metres here; the draw
     * subtracts the camera again (view is rotation-only). */
    {
        float cam[3]; cam_pos_m(cam);
        if (finite3(cam))
            for (int i = 0; i < 3; i++)
                world[i] += cam[i];
    }
    int world_valid = wscale > 0.0f && finite3(world) &&
                      (fabsf(world[0]) + fabsf(world[1]) +
                       fabsf(world[2])) > 0.01f;
    capture_scene(); /* accepted human: the world pass */
    cen_humans++;
    SkinTrack t;
    memset(&t, 0, sizeof(t));
    t.skel = skel; t.obj = obj; t.seen = now_s();
    vcopy(t.world, world); t.world_valid = world_valid;
    float mouth_local[3] = { lt[7][0], lt[7][1], lt[7][2] + 0.03f };
    const float *src[3] = { lt[18], mouth_local, lt[0] };
    float *dst[3] = { t.hand, t.mouth, t.root };
    for (int k = 0; k < 3; k++)
        for (int r = 0; r < 3; r++)
            dst[k][r] = (world_valid ? world[r] : 0.0f) + src[k][r];
    if (world_valid)
        t.root[2] = world[2];   /* ground under the guard */
    /* Facing/right from the pelvis palette rotation (world-oriented):
     * columns 1 and 0 of bone 0's rows. Flattened: smoke/throw only. */
    float br0[9];
    for (int i = 0; i < 9; i++)
        br0[i] = (float)RDF32(bones + BONE_T + 0x0Cu + 4u * (uint32_t)i);
    t.right[0] = br0[0]; t.right[1] = br0[3]; t.right[2] = 0.0f;
    t.facing[0] = br0[1]; t.facing[1] = br0[4]; t.facing[2] = 0.0f;
    if (!finite3(t.right) || vlen(t.right) < 0.3f) {
        t.right[0] = 1; t.right[1] = 0; t.right[2] = 0;
        t.facing[0] = 0; t.facing[1] = 1; t.facing[2] = 0;
    }
    vnorm(t.right); vnorm(t.facing);
    /* Grip and axis from palette TRANSLATIONS only. Bone 18 is the
     * mid-finger joint, 19 the fingertip/end joint 9.21 cm past it
     * (skeleton 001); anchoring at 18 put the cigarette up the fingers,
     * and the palette rotation convention is unproven. Grip 55% of
     * 18->19 (visible fingertip region; 19 overshoots past the mouth
     * in clip 96 holds), 12 mm to the mouth side; axis opposite the
     * curled distal fingers, butt/filter -> ember. */
    {
        float f[3], q[3], n[3];
        vsub(lt[19], lt[18], f); vsub(lt[17], lt[18], q);
        t.finger_len[0] = vlen(q); t.finger_len[1] = vlen(f);
        n[0] = q[1]*f[2] - q[2]*f[1];
        n[1] = q[2]*f[0] - q[0]*f[2];
        n[2] = q[0]*f[1] - q[1]*f[0];
        vnorm(n); vnorm(f);
        for (int r = 0; r < 3; r++) {
            t.local_grip[r] = lt[18][r] + 0.55f * (lt[19][r] - lt[18][r])
                            + 0.012f * n[r];
            t.axis[r] = -f[r];
            t.grip[r] = (world_valid ? world[r] : 0.0f) + t.local_grip[r];
        }
        vcopy(t.local_hand, lt[18]);
        vcopy(t.local_mouth, mouth_local);
    }
    vcopy(t.hand_local, lt[18]);
    t.hand_local[2] = lt[18][2] - lt[0][2] + 0.97f; /* height above ground */
    /* Clip-space hand (undo facing) for pose checks against FK
     * constants, from pelvis-relative T so it holds in either
     * palette space; z restored to height above ground. */
    float rel[3] = { lt[18][0]-lt[0][0], lt[18][1]-lt[0][1],
                     lt[18][2]-lt[0][2] };
    t.hand_clip[0] = rel[0] * t.right[0] + rel[1] * t.right[1];
    t.hand_clip[1] = rel[0] * t.facing[0] + rel[1] * t.facing[1];
    t.hand_clip[2] = rel[2];
    t.hand_clip[2] += 0.97f;
    for (int r = 0; r < 3; r++) {
        t.mouth[r] += t.facing[r] * 0.035f;
        t.local_mouth[r] += t.facing[r] * 0.035f;
    }
    t.mouth_local_z = lt[7][2] - lt[0][2] + 0.97f;
    float dm[3]; vsub(t.hand, t.mouth, dm);
    t.dist = vlen(dm);
    if (cen_hand_mouth_min <= 0.0f || t.dist < cen_hand_mouth_min)
        cen_hand_mouth_min = t.dist;

    {
        static int seam_logged;
        if (seam_logged < 6) {
            seam_logged++;
            char name[17]; int ni = 0;
            for (int i = 0; i < 16; i++) {
                unsigned ch = RD8(obj + 0x14u + (uint32_t)i);
                if (ch < 32u || ch > 126u) break;
                name[ni++] = (char)ch;
            }
            name[ni] = '\0';
            float k = (float)RDF32(G_UNIT);
            float ik = (isfinite(k) && k != 0.0f) ? 1.0f / k : 0.0f;
            rt_log("cigprop: seam v4 skel=%08x meshdesc=%08x name='%s' "
                   "b0=%.2f,%.2f,%.2f b18=%.2f,%.2f,%.2f "
                   "world_t=%.2f,%.2f,%.2f world_valid=%d "
                   "k=%.6g render_per_metre=%.3f proj_near=%.3f "
                   "world3x3_over_k=[%.2f %.2f %.2f|%.2f %.2f %.2f|"
                   "%.2f %.2f %.2f] hand-mouth=%.3f",
                   skel, obj, name, lt[0][0], lt[0][1], lt[0][2],
                   lt[18][0], lt[18][1], lt[18][2],
                   world[0], world[1], world[2], world_valid,
                   (double)k, (double)wscale,
                   fabsf(g_rs.proj[10]) > 1e-6f
                       ? (double)(-g_rs.proj[14] / g_rs.proj[10]) : 0.0,
                   g_rs.world[0]*ik, g_rs.world[1]*ik, g_rs.world[2]*ik,
                   g_rs.world[4]*ik, g_rs.world[5]*ik, g_rs.world[6]*ik,
                   g_rs.world[8]*ik, g_rs.world[9]*ik, g_rs.world[10]*ik,
                   t.dist);
        }
    }
    SkinTrack *slot = NULL;
    for (int i = 0; i < MAX_TRACKS; i++) {
        if (tracks[i].skel == skel) { slot = &tracks[i]; break; }
        if (!slot || tracks[i].seen < slot->seen)
            slot = &tracks[i];
    }
    *slot = t;

    if (player_skel && t.seen - player_skel_seen > 2.0)
        player_skel = 0;   /* stale: skeleton address may be reused */
    /* Late claim: scheduler attached FK before this guard was drawn;
     * bind the first world-valid track at the node position. A
     * skeleton another prop already claimed is never taken: with up
     * to two simultaneous breaks, the second guard must not steal
     * the first guard's hand. */
    if (t.world_valid && !prop_for_skel(skel))
        for (int i = 0; i < MAX_PROPS; i++)
            if (props[i].active && !props[i].skel && !props[i].thrown &&
                props[i].node) {
                float d[3] = { t.root[0]-props[i].root[0],
                               t.root[1]-props[i].root[1],
                               t.root[2]-props[i].root[2] };
                if (vlen(d) < 3.0f) {
                    props[i].skel = skel; props[i].obj = obj;
                    rt_log("cigprop: late-claim node=%08x skel=%08x "
                           "dist=%.2fm", props[i].node, skel,
                           (double)vlen(d));
                }
            }
    Prop *p = prop_for_skel(skel);
    if (p && skel == player_skel && !p->thrown) {
        p->active = 0;   /* that was Jones, not a guard */
        return;
    }
    if (p && !p->thrown) {
        float elapsed = (float)(t.seen - p->clip_start);
        /* Alert without a probe signal: hand snaps to the rifle focus
         * pose (FK: x~0.05 y~0.38 z~0.97) mid-break -> throw. */
        if (elapsed > 1.0f && elapsed < CIG_THROW_T - 0.64f &&
            t.hand_clip[1] > 0.32f && t.hand_clip[0] < 0.12f &&
            t.hand_clip[2] > 0.88f && t.hand_clip[2] < 1.08f) {
            prop_apply_track(p, &t);
            prop_throw(p, "alert focus pose");
            return;
        }
        /* Resync: a fresh hand-to-mouth outside the expected hold
         * window means the clock started mid-clip; snap to the next
         * unlogged drag so ember/smoke phase matches the hand. */
        if (t.dist < 0.06f && elapsed > 0.5f) {
            int in_hold = 0, next = 0;
            for (int i = 0; i < CIG_DRAG_COUNT; i++) {
                if (elapsed >= CIG_DRAG[i][1] - 0.5f &&
                    elapsed <= CIG_DRAG[i][2] + 0.5f)
                    in_hold = 1;
                if (p->drags_logged & (1u << i))
                    next = i + 1;
            }
            if (!in_hold && next < CIG_DRAG_COUNT)
                p->clip_start = t.seen - (double)CIG_DRAG[next][1];
        }
        prop_apply_track(p, &t);
        p->obj = obj;
        return;
    }
    if (p)
        return;
    /* Pose fallback: hand at the mouth at drag height = a drag hold.
     * Threshold 12 cm: FK hold is 4.0-4.2 cm to the true mouth point,
     * but the palette mouth here is approximated (bone 7 + offsets).
     * Back-date the clock to drag 1's hold so ember/smoke phase and
     * the end-of-clip throw land on the authored beats. A retail
     * hand-to-face gesture could false-trigger; it then follows that
     * hand for one clip length and throws -- visible, bounded, logged. */
    if (t.world_valid && skel != player_skel && t.dist < 0.12f && t.hand_local[2] > 1.35f) {
        p = prop_alloc();
        if (p)
            prop_attach(p, &t, t.seen - (double)CIG_DRAG[0][1], "drag pose");
    }
}

/* ---- probe seam -------------------------------------------------------- */

static void attach_for_node(uint32_t node, const char *how);

void cigprop_probe_node(uint32_t node, int is_player)
{
    if (!cigprop_enabled() || !guest_ok(node, 0x320u))
        return;
    if (is_player) {
        /* Remember Jones's skeleton so the pose fallback never puts
         * the cigarette in the player's hand. */
        double np[3];
        for (int i = 0; i < 3; i++)
            np[i] = RDF64(node + OBJ_POS + 8u * (uint32_t)i) / UNITS_PER_METRE;
        double t = now_s();
        for (int i = 0; i < MAX_TRACKS; i++) {
            if (!tracks[i].skel || t - tracks[i].seen > 1.0)
                continue;
            float d[3] = { tracks[i].root[0] - (float)np[0],
                           tracks[i].root[1] - (float)np[1],
                           tracks[i].root[2] - (float)np[2] };
            if (vlen(d) < 1.0f) {
                player_skel = tracks[i].skel;
                player_skel_seen = t;
            }
        }
        return;
    }
    float slot = (float)RDF32(node + HUMAN_SLOT23);
    int state = (int32_t)RD32(node + HUMAN_STATE);
    int clip96 = slot > 95.5f && slot < 96.5f;
    int clip97 = slot > 96.5f && slot < 97.5f;
    Prop *mine = NULL;
    for (int i = 0; i < MAX_PROPS; i++)
        if (props[i].active && props[i].node == node)
            mine = &props[i];
    if (clip96 && !mine) {
        attach_for_node(node, "slot23=96");
    } else if (clip97 && mine && !mine->thrown) {
        prop_throw(mine, "alert clip 97");
    } else if (mine && !mine->thrown && !clip96 && !clip97 && state != 35 &&
               now_s() - mine->clip_start > 1.0 &&
               now_s() - mine->clip_start < (double)CIG_THROW_T - 1.0) {
        /* Break interrupted (alert/movement cancel): throw it away. */
        prop_throw(mine, "break interrupted");
    }
}

/* Attach a prop to a soldier node starting clip 96 now: nearest skin
 * track to the node position, else FK fallback from node pos/facing
 * until the skin seam claims the skeleton. Shared by the probe seam
 * (slot23=96) and the scheduler seam (forced clip). The prop stays
 * invisible until CIG_PROP_APPEAR_T (retrieve phase, cig_timing.h). */
static void attach_for_node(uint32_t node, const char *how)
{
    double np[3];
    for (int i = 0; i < 3; i++)
        np[i] = RDF64(node + OBJ_POS + 8u * (uint32_t)i) / UNITS_PER_METRE;
    SkinTrack *best = NULL;
    float best_d = 3.0f;
    double t = now_s();
    for (int i = 0; i < MAX_TRACKS; i++) {
        if (!tracks[i].skel || !tracks[i].world_valid ||
            t - tracks[i].seen > 1.0 || prop_for_skel(tracks[i].skel))
            continue;   /* claimed by another break: nearest FREE track */
        float d[3] = { tracks[i].root[0] - (float)np[0],
                       tracks[i].root[1] - (float)np[1],
                       tracks[i].root[2] - (float)np[2] };
        float dl = vlen(d);
        rt_log("cigprop: attach-cand node=%08x nodepos=%.2f,%.2f,%.2f "
               "skel=%08x world=%.2f,%.2f,%.2f dist=%.2fm", node,
               np[0], np[1], np[2], tracks[i].skel, tracks[i].world[0],
               tracks[i].world[1], tracks[i].world[2], (double)dl);
        if (dl < best_d) { best_d = dl; best = &tracks[i]; }
    }
    Prop *p = prop_alloc();
    if (!p)
        return;
    p->node = node;
    if (best && !prop_for_skel(best->skel)) {
        prop_attach(p, best, t, how);
    } else {
        float rot[9];
        for (int i = 0; i < 9; i++)
            rot[i] = (float)RDF32(node + OBJ_ROT + 4u * (uint32_t)i);
        SkinTrack ft; memset(&ft, 0, sizeof(ft));
        ft.root[0] = (float)np[0]; ft.root[1] = (float)np[1];
        ft.root[2] = (float)np[2] - 0.97f; /* node z is pelvis, FK heights are above ground */
        ft.right[0] = rot[0]; ft.right[1] = rot[3]; ft.right[2] = rot[6];
        ft.facing[0] = rot[1]; ft.facing[1] = rot[4]; ft.facing[2] = rot[7];
        vnorm(ft.right); vnorm(ft.facing);
        vcopy(ft.hand, ft.root); ft.hand[2] += 0.83f;
        vcopy(ft.grip, ft.hand);
        vcopy(ft.mouth, ft.root); ft.mouth[2] += 1.58f;
        vcopy(ft.axis, ft.facing);
        char how_fk[64];
        snprintf(how_fk, sizeof(how_fk), "%s (FK fallback)", how);
        prop_attach(p, &ft, t, how_fk);
    }
}

void cigprop_scheduler_start(uint32_t node)
{
    if (!cigprop_enabled() || !guest_ok(node, 0x320u))
        return;
    for (int i = 0; i < MAX_PROPS; i++)
        if (props[i].active && props[i].node == node && !props[i].thrown)
            return;   /* already attached (probe seam beat us) */
    attach_for_node(node, "scheduler");
}

void cigprop_scheduler_alert(uint32_t node)
{
    if (!cigprop_enabled())
        return;
    for (int i = 0; i < MAX_PROPS; i++)
        if (props[i].active && props[i].node == node && !props[i].thrown) {
            /* Before the retrieve phase there is no cigarette to throw. */
            if (now_s() - props[i].clip_start < (double)CIG_PROP_APPEAR_T)
                props[i].active = 0;
            else
                prop_throw(&props[i], "scheduler alert/cancel");
        }
}

/* FK fallback hand pose by clip time (clip-space constants, FK table):
 * side (0.29,0.21,0.83), hold (0.05,0.14,1.61), mouth (0.01,0.11,1.60). */
static float smooth01(float x)
{
    x = x < 0 ? 0 : x > 1 ? 1 : x;
    return x * x * (3.0f - 2.0f * x);
}
static void fk_fallback_pose(Prop *p, float elapsed)
{
    float raise = 0.0f;
    /* Retrieve/light: pocket -> mouth hold -> rest (v2 phases). */
    if (elapsed >= CIG_RETRIEVE_START_T && elapsed <= CIG_RETRIEVE_END_T) {
        if (elapsed < CIG_LIGHT_HOLD_START_T)
            raise = smooth01((elapsed - CIG_RETRIEVE_START_T) /
                             (CIG_LIGHT_HOLD_START_T - CIG_RETRIEVE_START_T));
        else if (elapsed <= CIG_LIGHT_HOLD_END_T)
            raise = 1.0f;
        else
            raise = 1.0f - smooth01((elapsed - CIG_LIGHT_HOLD_END_T) /
                                    (CIG_RETRIEVE_END_T -
                                     CIG_LIGHT_HOLD_END_T));
    }
    for (int i = 0; i < CIG_DRAG_COUNT; i++) {
        if (elapsed >= CIG_DRAG[i][0] && elapsed <= CIG_DRAG[i][3]) {
            if (elapsed < CIG_DRAG[i][1])
                raise = smooth01((elapsed - CIG_DRAG[i][0]) /
                                 (CIG_DRAG[i][1] - CIG_DRAG[i][0]));
            else if (elapsed <= CIG_DRAG[i][2])
                raise = 1.0f;
            else
                raise = 1.0f - smooth01((elapsed - CIG_DRAG[i][2]) /
                                        (CIG_DRAG[i][3] - CIG_DRAG[i][2]));
        }
    }
    static const float side[3] = { 0.29f, 0.21f, 0.83f };
    static const float hold[3] = { 0.05f, 0.14f, 1.61f };
    static const float mouth[3] = { 0.01f, 0.11f, 1.60f };
    /* root + right*x + facing*y + up*z. */
    float lh[3];
    for (int r = 0; r < 3; r++)
        lh[r] = side[r] + (hold[r] - side[r]) * raise;
    for (int r = 0; r < 3; r++) {
        p->hand[r] = p->root[r] + p->right[r] * lh[0] + p->facing[r] * lh[1];
        p->mouth[r] = p->root[r] + p->right[r] * mouth[0] +
                      p->facing[r] * mouth[1];
    }
    p->hand[2] = p->root[2] + lh[2];
    p->mouth[2] = p->root[2] + mouth[2];
    /* Axis: side (0.85,0.46,0.27) -> hold (0.50,0.86,0.14) clip-space. */
    static const float ax_side[3] = { 0.85f, 0.46f, 0.27f };
    static const float ax_hold[3] = { 0.50f, 0.86f, 0.14f };
    for (int r = 0; r < 3; r++) {
        float a0 = ax_side[0] + (ax_hold[0] - ax_side[0]) * raise;
        float a1 = ax_side[1] + (ax_hold[1] - ax_side[1]) * raise;
        float a2 = ax_side[2] + (ax_hold[2] - ax_side[2]) * raise;
        p->axis[r] = p->right[r] * a0 + p->facing[r] * a1;
        if (r == 2)
            p->axis[r] = a2;
    }
    vnorm(p->axis);
    vcopy(p->grip, p->hand);
}

/* ---- particles --------------------------------------------------------- */

static void spawn_particle(const float pos[3], const float vel[3],
                           float life, float size, float alpha)
{
    for (int i = 0; i < MAX_PARTICLES; i++) {
        if (particles[i].live)
            continue;
        Particle *q = &particles[i];
        q->live = 1; q->age = 0; q->life = life;
        q->size = size; q->alpha = alpha;
        vcopy(q->pos, pos); vcopy(q->vel, vel);
        return;
    }
}

static float ember_level(float elapsed, int *drag_idx)
{
    float level = 0.25f;   /* idle ember between drags */
    *drag_idx = -1;
    for (int i = 0; i < CIG_EMBER_COUNT; i++) {
        float hs = CIG_EMBER[i][0], he = CIG_EMBER[i][1];
        if (elapsed >= hs - 0.10f && elapsed <= he + 0.35f) {
            float up = smooth01((elapsed - (hs - 0.10f)) / 0.40f);
            float down = 1.0f - smooth01((elapsed - (he - 0.10f)) / 0.45f);
            float e = up < down ? up : down;
            level = 0.25f + 0.75f * e;
            *drag_idx = i - 1;   /* -1 light hold, 0..8 drags 1..9 */
            if (i == 0)
                *drag_idx = -2;
        }
    }
    return level;
}

static int exhale_active(float elapsed)
{
    for (int i = 0; i < CIG_EXHALE_COUNT; i++)
        if (elapsed >= CIG_EXHALE[i][0] && elapsed <= CIG_EXHALE[i][1])
            return i;
    return -1;
}

/* ---- geometry ---------------------------------------------------------- */

static CigPropVertex verts[MAX_VERTS];
static uint32_t nverts;
static float vert_scale = 1.0f;   /* metres -> guest view units */
static float draw_origin[3];      /* camera pos: guest view is rotation-only */

static void push_vert(const float pos[3], uint8_t r, uint8_t g, uint8_t b,
                      uint8_t a, float u, float v)
{
    if (nverts >= MAX_VERTS)
        return;
    CigPropVertex *w = &verts[nverts++];
    w->pos[0] = (pos[0] - draw_origin[0]) * vert_scale;
    w->pos[1] = (pos[1] - draw_origin[1]) * vert_scale;
    w->pos[2] = (pos[2] - draw_origin[2]) * vert_scale;
    w->color[0] = r; w->color[1] = g; w->color[2] = b; w->color[3] = a;
    w->uv[0] = u; w->uv[1] = v;
}

/* Cylinder segment a->b with flat colour, 8 sides, capped at b. */
static void push_cylinder(const float a[3], const float b[3], float radius,
                          uint8_t r, uint8_t g, uint8_t bl)
{
    float axis[3]; vsub(b, a, axis); vnorm(axis);
    float helper[3] = { 0, 0, 1 };
    if (fabsf(axis[2]) > 0.9f) { helper[0] = 1; helper[2] = 0; }
    float u[3] = { axis[1]*helper[2] - axis[2]*helper[1],
                   axis[2]*helper[0] - axis[0]*helper[2],
                   axis[0]*helper[1] - axis[1]*helper[0] };
    vnorm(u);
    float v[3] = { axis[1]*u[2] - axis[2]*u[1],
                   axis[2]*u[0] - axis[0]*u[2],
                   axis[0]*u[1] - axis[1]*u[0] };
    enum { N = 8 };
    float ring_a[N][3], ring_b[N][3];
    for (int i = 0; i < N; i++) {
        float c = cosf((float)i / N * 6.2831853f) * radius;
        float s = sinf((float)i / N * 6.2831853f) * radius;
        for (int k = 0; k < 3; k++) {
            ring_a[i][k] = a[k] + u[k] * c + v[k] * s;
            ring_b[i][k] = b[k] + u[k] * c + v[k] * s;
        }
    }
    for (int i = 0; i < N; i++) {
        int j = (i + 1) % N;
        push_vert(ring_a[i], r, g, bl, 255, 0, 0);
        push_vert(ring_b[i], r, g, bl, 255, 0, 0);
        push_vert(ring_b[j], r, g, bl, 255, 0, 0);
        push_vert(ring_a[i], r, g, bl, 255, 0, 0);
        push_vert(ring_b[j], r, g, bl, 255, 0, 0);
        push_vert(ring_a[j], r, g, bl, 255, 0, 0);
        /* cap at b */
        push_vert(b, r, g, bl, 255, 0, 0);
        push_vert(ring_b[j], r, g, bl, 255, 0, 0);
        push_vert(ring_b[i], r, g, bl, 255, 0, 0);
    }
}

static void push_cigarette(const float hand[3], const float axis[3],
                           float ember)
{
    /* 85 mm around the fingertip grip: butt 15 mm behind, ember 70 ahead. */
    float butt[3], filt[3], tip0[3], tip[3];
    for (int k = 0; k < 3; k++) {
        butt[k] = hand[k] - axis[k] * 0.015f;
        filt[k] = hand[k] + axis[k] * 0.007f;
        tip0[k] = hand[k] + axis[k] * 0.062f;
        tip[k]  = hand[k] + axis[k] * 0.070f;
    }
    push_cylinder(butt, filt, 0.0055f, 196, 154, 108);       /* tan filter */
    push_cylinder(filt, tip0, 0.0055f, 242, 240, 235);       /* white body */
    uint8_t er = (uint8_t)(120.0f + 135.0f * ember);
    uint8_t eg = (uint8_t)(30.0f + 90.0f * ember);
    push_cylinder(tip0, tip, 0.0052f, er, eg, 18);          /* ember */
}

void cigprop_frame(void)
{
    double t = now_s();
    float dt = last_frame_time ? (float)(t - last_frame_time) : 0.016f;
    last_frame_time = t;
    if (dt < 0.0f) dt = 0.0f;
    if (dt > 0.1f) dt = 0.1f;
    if (!cigprop_enabled()) {
        for (int i = 0; i < MAX_PROPS; i++)
            props[i].active = 0;
        for (int i = 0; i < MAX_PARTICLES; i++)
            particles[i].live = 0;
        return;
    }

    /* Particles: rise, expand (in draw), fade. */
    for (int i = 0; i < MAX_PARTICLES; i++) {
        Particle *q = &particles[i];
        if (!q->live)
            continue;
        q->age += dt;
        if (q->age >= q->life) { q->live = 0; continue; }
        q->vel[2] += 0.12f * dt;                    /* buoyancy */
        q->vel[0] *= 1.0f - 0.6f * dt;
        q->vel[1] *= 1.0f - 0.6f * dt;
        for (int k = 0; k < 3; k++)
            q->pos[k] += q->vel[k] * dt;
    }

    nverts = 0;
    /* Metres -> D3D render space is 4096*k (G_UNIT), captured with
     * the scene matrices. No near-plane guess: that shrank every
     * local offset ~4x and drew the prop at the guard's thigh. */
    if (scene_valid && scene_render_scale > 0.0f &&
        scene_render_scale != vert_scale) {
        vert_scale = scene_render_scale;
        rt_log("cigprop: draw scale=%.3f render/m (k=%.6g)",
               (double)vert_scale, RDF32(G_UNIT));
    }
    /* Camera-relative draw, matching guest world matrices. Only when
     * the captured view translation is ~zero (rotation-only); a view
     * that already carries translation must not be shifted twice. */
    draw_origin[0] = draw_origin[1] = draw_origin[2] = 0.0f;
    if (scene_valid && fabsf(scene_view[12]) < 0.01f &&
        fabsf(scene_view[13]) < 0.01f && fabsf(scene_view[14]) < 0.01f)
        vcopy(draw_origin, scene_cam); /* same pass as view/proj */
    int any = 0;
    for (int i = 0; i < MAX_PROPS; i++) {
        Prop *p = &props[i];
        if (!p->active)
            continue;
        float elapsed = (float)(t - p->clip_start);
        /* Refresh from the skin track; FK fallback if it went stale. */
        SkinTrack *tr = NULL;
        for (int j = 0; j < MAX_TRACKS; j++)
            if (tracks[j].skel && tracks[j].skel == p->skel)
                tr = &tracks[j];
        if (!p->thrown) {
            if (tr && t - tr->seen < 0.5) {
                prop_apply_track(p, tr);
            } else if (!p->skel) {
                fk_fallback_pose(p, elapsed);
            } else if (tr && t - tr->seen > 3.0) {
                p->active = 0;   /* guard gone (culled/dead/mission change) */
                continue;
            }
            float fdt = (float)(t - p->last_frame);
            if (fdt > 0.001f) {
                for (int k = 0; k < 3; k++)
                    p->hand_vel[k] = (p->grip[k] - p->prev_hand[k]) / fdt;
                if (vlen(p->hand_vel) > 3.0f) {
                    vnorm(p->hand_vel);
                    for (int k = 0; k < 3; k++)
                        p->hand_vel[k] *= 3.0f;
                }
                vcopy(p->prev_hand, p->grip);
            }
            p->last_frame = t;
            if (t - p->anchor_logged >= 1.0) {
                p->anchor_logged = t;
                float d[3]; vsub(p->grip, p->root, d);
                rt_log("cigprop: anchor src=%s node=%08x skel=%08x "
                       "grip=%.2f,%.2f,%.2f guard=%.2f,%.2f,%.2f "
                       "grip_h=%.2fm dist=%.2fm axis=%.2f,%.2f,%.2f "
                       "finger=%.3f/%.3fm cam=%.2f,%.2f,%.2f view_t=%.3f,%.3f,%.3f "
                       "proj0=%.3f proj5=%.3f vp=%dx%d",
                       (tr && t - tr->seen < 0.5)
                           ? (p->node ? "live-node" : "live") : "FK",
                       p->node, p->skel, p->grip[0], p->grip[1], p->grip[2],
                       p->root[0], p->root[1], p->root[2],
                       (double)d[2], (double)vlen(d),
                       p->axis[0], p->axis[1], p->axis[2],
                       tr ? (double)tr->finger_len[0] : 0.0,
                       tr ? (double)tr->finger_len[1] : 0.0,
                       draw_origin[0], draw_origin[1], draw_origin[2],
                       scene_view[12], scene_view[13], scene_view[14],
                       (double)scene_proj[0], (double)scene_proj[5],
                       scene_vp[2], scene_vp[3]);
            }
            if (elapsed >= CIG_THROW_T)
                prop_throw(p, "clip throw beat");
        }
        /* Retrieve phase: no cigarette in hand yet (cig_timing.h). */
        if (!p->thrown && elapsed < CIG_PROP_APPEAR_T)
            continue;
        int drag_idx;
        float ember = ember_level(elapsed, &drag_idx);
        if (!p->thrown) {
            if (drag_idx == -2 && !(p->drags_logged & (1u << 9))) {
                p->drags_logged |= 1u << 9;
                rt_log("cigprop: light ember node=%08x", p->node);
            }
            if (drag_idx >= 0 && !(p->drags_logged & (1u << drag_idx))) {
                p->drags_logged |= 1u << drag_idx;
                rt_log("cigprop: drag %d ember node=%08x", drag_idx + 1,
                       p->node);
            }
            /* Ember wisp between drags. */
            p->wisp_acc += dt * 5.0f;
            while (p->wisp_acc >= 1.0f) {
                p->wisp_acc -= 1.0f;
                float tip[3], vel[3] = { (frand()-0.5f)*0.03f,
                                         (frand()-0.5f)*0.03f, 0.10f };
                for (int k = 0; k < 3; k++)
                    tip[k] = p->grip[k] + p->axis[k] * 0.070f;
                spawn_particle(tip, vel, 1.6f, 0.026f, 0.30f);
            }
            /* Exhale burst from the mouth, guard's left-forward. */
            if (exhale_active(elapsed) >= 0) {
                if (!p->smoke_logged) {
                    p->smoke_logged = 1;
                    rt_log("cigprop: smoke exhale node=%08x", p->node);
                }
                p->exhale_acc += dt * 16.0f;
                while (p->exhale_acc >= 1.0f) {
                    p->exhale_acc -= 1.0f;
                    float vel[3];
                    for (int k = 0; k < 3; k++)
                        vel[k] = (p->facing[k] * 0.85f - p->right[k] * 0.45f) *
                                 0.45f + (frand() - 0.5f) * 0.06f;
                    vel[2] += 0.03f;
                    spawn_particle(p->mouth, vel, 1.5f, 0.055f, 0.42f);
                }
            }
            push_cigarette(p->grip, p->axis, ember);
            any = 1;
        } else {
            /* Ballistic throw + tumble, rest and fade on the ground. */
            float age = (float)(t - p->throw_time);
            if (!p->resting) {
                p->throw_vel[2] -= 9.8f * dt;
                for (int k = 0; k < 3; k++)
                    p->throw_pos[k] += p->throw_vel[k] * dt;
                float ang = age * 9.0f;
                float ax[3];
                vcopy(ax, p->throw_axis);
                float c = cosf(ang), s = sinf(ang);
                p->axis[0] = ax[0] * c - ax[2] * s;
                p->axis[1] = ax[1];
                p->axis[2] = ax[0] * s + ax[2] * c;
                vnorm(p->axis);
                if (p->throw_pos[2] <= p->ground_z && p->throw_vel[2] < 0) {
                    p->throw_pos[2] = p->ground_z;
                    p->resting = 1;
                }
                if (frand() < dt * 20.0f) {
                    float vel[3] = { 0, 0, 0.06f };
                    spawn_particle(p->throw_pos, vel, 0.7f, 0.014f, 0.14f);
                }
            }
            float fade = age > 4.0f ? 1.0f - (age - 4.0f) / 2.0f : 1.0f;
            if (fade <= 0.0f || age > 8.0f) {
                p->active = 0;
                continue;
            }
            push_cigarette(p->throw_pos, p->axis, 0.35f * fade);
            any = 1;
        }
        if (elapsed > CIG_CLIP_SECONDS + 8.0f)
            p->active = 0;
    }
    uint32_t opaque = nverts;

    /* Smoke billboards from the guest camera rotation rows. */
    float cam_right[3], cam_up[3];
    for (int k = 0; k < 3; k++) {
        cam_right[k] = (float)RDF32(G_CAM_ROT + 4u * (uint32_t)k);
        cam_up[k] = (float)RDF32(G_CAM_ROT + 4u * (uint32_t)(3 + k));
    }
    vnorm(cam_right); vnorm(cam_up);
    for (int i = 0; i < MAX_PARTICLES; i++) {
        Particle *q = &particles[i];
        if (!q->live)
            continue;
        float f = q->age / q->life;
        float size = q->size * (1.0f + 3.5f * f);
        float alpha = q->alpha * (f < 0.15f ? f / 0.15f : 1.0f - f);
        if (alpha <= 0.003f)
            continue;
        uint8_t a = (uint8_t)(alpha * 255.0f);
        float c[4][3];
        const float sgn[4][2] = { {-1,-1},{1,-1},{1,1},{-1,1} };
        for (int k = 0; k < 4; k++)
            for (int r = 0; r < 3; r++)
                c[k][r] = q->pos[r] + (cam_right[r] * sgn[k][0] +
                                       cam_up[r] * sgn[k][1]) * size;
        push_vert(c[0], 205, 208, 212, a, 0, 0);
        push_vert(c[1], 205, 208, 212, a, 1, 0);
        push_vert(c[2], 205, 208, 212, a, 1, 1);
        push_vert(c[0], 205, 208, 212, a, 0, 0);
        push_vert(c[2], 205, 208, 212, a, 1, 1);
        push_vert(c[3], 205, 208, 212, a, 0, 1);
        any = 1;
    }
    if (t - cen_last >= 1.0) {
        cen_last = t;
        int attached = 0, live_particles = 0;
        for (int i = 0; i < MAX_PROPS; i++)
            attached += props[i].active != 0;
        for (int i = 0; i < MAX_PARTICLES; i++)
            live_particles += particles[i].live != 0;
        rt_log("cigprop: census skins=%u reject=%u humans=%u attached=%d "
               "draws=%u particles=%d hand_mouth_min=%.1fcm scene=%d "
               "rej[args=%u bones=%u nonfinite=%u shape=%u objpos=%u "
               "objrot=%u]",
               cen_skins, cen_reject, cen_humans, attached, cen_draws,
               live_particles, (double)cen_hand_mouth_min * 100.0,
               scene_valid, cen_rej[REJ_ARGS], cen_rej[REJ_BONES],
               cen_rej[REJ_NONFINITE], cen_rej[REJ_SHAPE],
               cen_rej[REJ_OBJPOS], cen_rej[REJ_OBJROT]);
        cen_skins = cen_reject = cen_humans = cen_draws = 0;
        memset(cen_rej, 0, sizeof(cen_rej));
        cen_hand_mouth_min = 0.0f;
    }
    if (!any || !scene_valid || scene_render_scale <= 0.0f || nverts == 0)
        return;
    CigPropCmd cmd;
    memset(&cmd, 0, sizeof(cmd));
    memcpy(cmd.view, scene_view, sizeof(cmd.view));
    memcpy(cmd.proj, scene_proj, sizeof(cmd.proj));
    cmd.vp_x = scene_vp[0]; cmd.vp_y = scene_vp[1];
    cmd.vp_w = scene_vp[2]; cmd.vp_h = scene_vp[3];
    cmd.vp_minz = scene_vp_minz; cmd.vp_maxz = scene_vp_maxz;
    cmd.opaque_count = opaque;
    cmd.smoke_count = nverts - opaque;
    CigPropVertex *dst = rq_data((size_t)nverts * sizeof(CigPropVertex));
    memcpy(dst, verts, (size_t)nverts * sizeof(CigPropVertex));
    cmd.verts = dst;
    cen_draws++;
    rq_exec(bk_cigprop, &cmd, sizeof(cmd));
}
