/* Stage-1 active-ragdoll solver: our own behaviour recreation, NOT
 * Euphoria (proprietary middleware; no literal 1:1 is possible or
 * claimed). Sixteen orientated rigid bodies (pelvis, spine, chest,
 * head, upper/forearm/hand and thigh/shin/foot per side) in maximal
 * coordinates, solved with substepped position-based dynamics
 * (XPBD-style small substeps, generalised inverse mass per contact
 * direction): ball joints at the anatomical anchors, rotation-vector
 * anatomical limits (hinge knee/elbow, asymmetric hip/shoulder,
 * spine/neck/ankle/wrist), capsule self-collision between non-adjacent
 * segments, one latched ground plane, fading muscle tone toward the
 * seed pose, damping, sleep and finite/range validation.
 *
 * Frames: every body uses the character frame as its neutral frame
 * (+X right, +Y forward, +Z up), so a neutral joint is the identity
 * relative rotation. Seed twist comes from the observed geometry, not
 * a shortest-arc swing: a limb's local X is its elbow/knee bend-plane
 * normal (character right when the limb is near-straight), the pelvis
 * takes the hip line, the chest/head the shoulder line, the spine
 * splits the two, and trunk Z follows long trunk axes rather than the
 * short, S-curved retail bone offsets. Shortest-arc seeding put real
 * rifle-aim elbows 80-113 degrees outside their hinge limits and the
 * solver snapped the arms in the first step; bend-plane frames make a
 * bent elbow/knee a pure hinge rotation by construction. Stored
 * limits are then widened, per axis and only where needed, to include
 * the observed seed angle itself (retail finger/toe curl and trunk
 * twist exceed textbook ranges; the corpse may return to the angle
 * the soldier died at, not beyond it). The widening is recorded in
 * RdSim.seed_expand_* for the log.
 *
 * Coordinates: the sim runs in a LOCAL frame -- x/y relative to the
 * seed pelvis, z relative to the ground plane (so ground_z is 0) --
 * with the absolute offset kept in RdSim.frame / RdBody.frame. This
 * is not cosmetic. Device ground z was ~42581 m, where float32
 * spacing is 3.90625 mm; PBD derives velocity as (pos-prev)/h with
 * h = 1/240 s then, so one ulp was a 0.9375 m/s velocity quantum,
 * sub-ulp constraint corrections vanished or doubled, and every sim
 * gained energy until a body crossed the 12 m range gate (reproduced
 * on the host; host tests at the origin could never see it). All
 * RdBody/RdSim positions are local; use rd_to_world_d() to log
 * absolute coordinates and rd_body_map()/rd_body_map_d() for
 * writeback (both add the frame back in double).
 *
 * Header-only and guest-free so tools/ragdoll_solver_test.c can prove
 * it on the host. Units: metres, seconds, radians internally. */
#ifndef IGI_RAGDOLL_SOLVER_H
#define IGI_RAGDOLL_SOLVER_H

#include <math.h>
#include <string.h>

#define RD_BODIES 16
#define RD_JOINTS 15
#define RD_BONES 33
#define RD_DEG 0.017453292519943295f

typedef struct RdVec { float x, y, z; } RdVec;
typedef struct RdQuat { float w, x, y, z; } RdQuat;

static inline RdVec rd_v(float x, float y, float z) { RdVec r = { x, y, z }; return r; }
static inline RdVec rd_add(RdVec a, RdVec b) { return rd_v(a.x+b.x, a.y+b.y, a.z+b.z); }
static inline RdVec rd_sub(RdVec a, RdVec b) { return rd_v(a.x-b.x, a.y-b.y, a.z-b.z); }
static inline RdVec rd_scale(RdVec a, float s) { return rd_v(a.x*s, a.y*s, a.z*s); }
static inline float rd_dot(RdVec a, RdVec b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
static inline RdVec rd_cross(RdVec a, RdVec b)
{ return rd_v(a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x); }
static inline float rd_len(RdVec a) { return sqrtf(rd_dot(a, a)); }
static inline RdVec rd_norm(RdVec a)
{ float l = rd_len(a); return l > 1e-9f ? rd_scale(a, 1.0f/l) : rd_v(0,0,0); }
static inline float rd_clampf(float v, float lo, float hi)
{ return v < lo ? lo : v > hi ? hi : v; }
static inline int rd_finite_v(RdVec a)
{ return isfinite(a.x) && isfinite(a.y) && isfinite(a.z); }

static inline RdQuat rd_qident(void) { RdQuat q = { 1, 0, 0, 0 }; return q; }
static inline RdQuat rd_qmul(RdQuat a, RdQuat b)
{
    RdQuat r = { a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z,
                 a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
                 a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
                 a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w };
    return r;
}
static inline RdQuat rd_qinv(RdQuat q) { RdQuat r = { q.w, -q.x, -q.y, -q.z }; return r; }
static inline RdQuat rd_qnorm(RdQuat q)
{
    float l = sqrtf(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    if (!(l > 1e-9f) || !isfinite(l)) return rd_qident();
    q.w/=l; q.x/=l; q.y/=l; q.z/=l; return q;
}
static inline RdVec rd_qrot(RdQuat q, RdVec v)
{
    RdVec u = rd_v(q.x, q.y, q.z);
    return rd_add(v, rd_scale(rd_cross(u, rd_add(rd_scale(v, q.w), rd_cross(u, v))), 2.0f));
}
/* Rotation vector (axis*angle, angle in [0,pi]) <-> quaternion. */
static inline RdQuat rd_qfrom_rv(RdVec r)
{
    float a = rd_len(r);
    if (a < 1e-9f) return rd_qident();
    float s = sinf(a*0.5f)/a;
    RdQuat q = { cosf(a*0.5f), r.x*s, r.y*s, r.z*s };
    return q;
}
static inline RdVec rd_rv_of(RdQuat q)
{
    q = rd_qnorm(q);
    if (q.w < 0.0f) { q.w=-q.w; q.x=-q.x; q.y=-q.y; q.z=-q.z; }
    float s = sqrtf(q.x*q.x + q.y*q.y + q.z*q.z);
    if (s < 1e-9f) return rd_v(0,0,0);
    float a = 2.0f*atan2f(s, q.w);
    return rd_scale(rd_v(q.x, q.y, q.z), a/s);
}
/* Shortest arc taking unit a to unit b. */
static inline RdQuat rd_qswing(RdVec a, RdVec b)
{
    float d = rd_clampf(rd_dot(a, b), -1.0f, 1.0f);
    if (d > 0.99999f) return rd_qident();
    if (d < -0.99999f) {          /* opposite: any perpendicular axis */
        RdVec ax = rd_norm(rd_cross(a, fabsf(a.z) < 0.9f ? rd_v(0,0,1) : rd_v(1,0,0)));
        return rd_qfrom_rv(rd_scale(ax, 3.14159265f));
    }
    RdVec c = rd_cross(a, b);
    RdQuat q = { 1.0f + d, c.x, c.y, c.z };
    return rd_qnorm(q);
}
static inline RdQuat rd_qbasis(RdVec x, RdVec y, RdVec z)
{
    /* Columns x,y,z -> quaternion (standard trace branch). */
    float m00=x.x,m10=x.y,m20=x.z, m01=y.x,m11=y.y,m21=y.z, m02=z.x,m12=z.y,m22=z.z;
    float t = m00+m11+m22; RdQuat q;
    if (t > 0.0f) { float s=sqrtf(t+1.0f)*2.0f;
        q=(RdQuat){0.25f*s,(m21-m12)/s,(m02-m20)/s,(m10-m01)/s};
    } else if (m00>m11 && m00>m22) { float s=sqrtf(1.0f+m00-m11-m22)*2.0f;
        q=(RdQuat){(m21-m12)/s,0.25f*s,(m01+m10)/s,(m02+m20)/s};
    } else if (m11>m22) { float s=sqrtf(1.0f+m11-m00-m22)*2.0f;
        q=(RdQuat){(m02-m20)/s,(m01+m10)/s,0.25f*s,(m12+m21)/s};
    } else { float s=sqrtf(1.0f+m22-m00-m11)*2.0f;
        q=(RdQuat){(m10-m01)/s,(m02+m20)/s,(m12+m21)/s,0.25f*s}; }
    return rd_qnorm(q);
}

typedef struct RdBody {
    RdVec pos, prev, vel, angvel;
    RdQuat q, qprev;
    RdVec seed_pos; RdQuat seed_q;
    RdVec a_local, b_local;       /* segment ends (collision/length) */
    RdVec frame;                  /* absolute offset of the local frame */
    float inv_mass, inv_inertia, radius, radius_a, radius_b, width;
    int contact;
} RdBody;

typedef struct RdJoint {
    int parent, child;
    RdVec anchor_p, anchor_c;     /* local anchors, exact at seed */
    float lo[3], hi[3];           /* rotation-vector limits, radians */
    RdQuat seed_rel;              /* muscle-tone target */
    const char *name;
} RdJoint;

/* Why a sim was handed back to retail. Validation thresholds are
 * unchanged from stage 1 (non-finite, >12 m from the seed pelvis,
 * centre 1 m below ground); this only records which one tripped,
 * on which body, with the state needed to tell an explosion from a
 * bad seed in one log line. */
enum { RD_OK = 0, RD_INVALID_SEED, RD_INVALID_NONFINITE,
       RD_INVALID_RANGE, RD_INVALID_BELOW_GROUND };
typedef struct RdInvalid {
    int reason, body, joint, axis; /* joint/axis: worst limit violation */
    float time, violation_deg, gap, dist;
    RdVec pos, vel, angvel;        /* local frame */
} RdInvalid;
static inline const char *rd_invalid_reason_name(int r)
{
    switch (r) {
    case RD_INVALID_SEED: return "seed";
    case RD_INVALID_NONFINITE: return "nonfinite";
    case RD_INVALID_RANGE: return "range>12m";
    case RD_INVALID_BELOW_GROUND: return "below-ground-1m";
    default: return "ok";
    }
}

/* A rotation vector and the same axis turned the other way round
 * (angle - 2pi) are the same rotation. rd_rv_of returns the short
 * one, which flips direction discontinuously at 180 degrees: a
 * shoulder legally at rv=(132,-121,24) degrees reads back one
 * substep later as (-132,120,-24), 120 degrees outside its box, and
 * clamping that manufactured a 12 m/s launch (measured, retail
 * clip 30). Always judge a joint by whichever representation is
 * nearer its limit box. */
static inline RdVec rd_rv_near_box(RdVec rv, const float lo[3], const float hi[3])
{
    float a = rd_len(rv);
    if (a < 1e-6f) return rv;
    RdVec alt = rd_scale(rv, (a - 6.28318531f) / a);
    float v[2][3] = { {rv.x,rv.y,rv.z}, {alt.x,alt.y,alt.z} }, cost[2] = {0,0};
    for (int i = 0; i < 2; i++)
        for (int k = 0; k < 3; k++) {
            float d = v[i][k] < lo[k] ? lo[k]-v[i][k]
                    : v[i][k] > hi[k] ? v[i][k]-hi[k] : 0.0f;
            cost[i] += d*d;
        }
    return cost[1] < cost[0] ? alt : rv;
}

typedef struct RdSim {
    RdBody b[RD_BODIES];
    RdJoint j[RD_JOINTS];
    float ground_z, time, tone;   /* local ground (0); tone fades out */
    RdVec origin;                 /* seed pelvis, local */
    RdVec frame;                  /* absolute (pelvis x, pelvis y, ground z) */
    int sleeping, invalid;
    RdInvalid bad;
    float seed_expand_deg;        /* largest seed limit widening */
    int seed_expand_joint, seed_expand_axis;
    float quiet_for;
    unsigned contacts;
    /* Penetration still allowed at the end of this substep (see
     * rd_contact_budgets): per ground point and per body pair. */
    float ground_allow[RD_BODIES][4], self_allow[RD_BODIES][RD_BODIES];
    unsigned adj_mask[RD_BODIES];
} RdSim;

/* bone_a, bone_b, mass kg, self-collision capsule radius, ground
 * radius at each segment end, half width (torso side points),
 * effective length for inertia. Masses: standard segment fractions
 * of ~78 kg. End radii differ because the bone line is not the
 * middle of the flesh: a planted retail ankle sits ~8 cm over the
 * ground plane and the toe bone essentially on it, so one 5 cm
 * capsule radius started every sim with ~7 cm of toe penetration
 * and PBD kicked the feet up ~40 degrees in the first step. */
typedef struct RdBodyDef {
    int a, b; float mass, radius, radius_a, radius_b, width, eff_len;
    const char *name;
} RdBodyDef;
static const RdBodyDef rd_body_defs[RD_BODIES] = {
    { 0, 1, 11.0f, .14f, .14f, .13f, .13f, .36f, "pelvis" },
    { 1, 3, 10.0f, .13f, .13f, .14f, .12f, .40f, "spine" },
    { 3, 4, 12.0f, .15f, .15f, .12f, .17f, .42f, "chest" },
    { 4, 5,  5.0f, .11f, .09f, .11f, .00f, .26f, "head" },
    { 8, 9,  2.2f, .065f,.065f,.055f,.00f, .28f, "l_upper_arm" },
    { 9,10,  1.4f, .055f,.055f,.040f,.00f, .26f, "l_forearm" },
    {10,12,  0.5f, .045f,.040f,.020f,.00f, .16f, "l_hand" },
    {14,15,  2.2f, .065f,.065f,.055f,.00f, .28f, "r_upper_arm" },
    {15,16,  1.4f, .055f,.055f,.040f,.00f, .26f, "r_forearm" },
    {16,18,  0.5f, .045f,.040f,.020f,.00f, .16f, "r_hand" },
    {23,24,  7.5f, .095f,.095f,.070f,.00f, .44f, "l_thigh" },
    {24,25,  3.6f, .070f,.070f,.055f,.00f, .45f, "l_shin" },
    {25,27,  1.1f, .050f,.065f,.015f,.00f, .22f, "l_foot" },
    {28,29,  7.5f, .095f,.095f,.070f,.00f, .44f, "r_thigh" },
    {29,30,  3.6f, .070f,.070f,.055f,.00f, .45f, "r_shin" },
    {30,32,  1.1f, .050f,.065f,.015f,.00f, .22f, "r_foot" },
};
/* parent, child, anchor bone, limits deg [xlo,xhi,ylo,yhi,zlo,zhi].
 * Sign check (+X right,+Y fwd,+Z up): a hanging limb flexes forward
 * under +X, a shin flexes backward under -X, the trunk flexes forward
 * under -X; +Y abducts the LEFT limb, -Y the right. Knee/elbow are
 * true hinges: zero abduction and zero twist, no hyperextension. */
typedef struct RdJointDef {
    int p, c, bone; float lim[6]; const char *name;
} RdJointDef;
static const RdJointDef rd_joint_defs[RD_JOINTS] = {
    {0, 1, 1, {-35, 15, -15, 15, -12, 12}, "lumbar"},
    {1, 2, 3, {-30, 15, -15, 15, -18, 18}, "thoracic"},
    {2, 3, 4, {-40, 30, -25, 25, -45, 45}, "neck"},
    {2, 4, 8, {-50,150, -30,130, -70, 70}, "l_shoulder"},
    {4, 5, 9, {  0,135,   0,  0,   0,  0}, "l_elbow"},
    {5, 6,10, {-50, 60, -25, 25, -20, 20}, "l_wrist"},
    {2, 7,14, {-50,150,-130, 30, -70, 70}, "r_shoulder"},
    {7, 8,15, {  0,135,   0,  0,   0,  0}, "r_elbow"},
    {8, 9,16, {-50, 60, -25, 25, -20, 20}, "r_wrist"},
    {0,10,23, {-20,110, -15, 40, -35, 35}, "l_hip"},
    {10,11,24,{-130,  0,   0,  0,   0,  0}, "l_knee"},
    {11,12,25,{ -40, 20, -15, 15, -15, 15}, "l_ankle"},
    {0,13,28, {-20,110, -40, 15, -35, 35}, "r_hip"},
    {13,14,29,{-130,  0,   0,  0,   0,  0}, "r_knee"},
    {14,15,30,{ -40, 20, -15, 15, -15, 15}, "r_ankle"},
};
/* Which body carries each palette bone when writing back. Markers keep
 * their exact seed offset inside that body. 20-22 is the weapon chain:
 * carried by the right hand (handling unproven on device, logged). */
static const int rd_bone_body[RD_BONES] = {
    0,1,1,2,3,3,3,3, 4,5,6,6,6,6, 7,8,9,9,9,9, 9,9,9,
    10,11,12,12,12, 13,14,15,15,15
};

/* ---- seed frames ---------------------------------------------------- */
/* Frame with Z along z and X as near x_hint as orthogonality allows. */
static RdQuat rd_frame_z(RdVec x_hint, RdVec z)
{
    z = rd_norm(z);
    if (rd_len(z) < 0.5f) z = rd_v(0,0,1);
    RdVec x = rd_sub(x_hint, rd_scale(z, rd_dot(x_hint, z)));
    if (rd_len(x) < 1e-6f) x = rd_cross(rd_v(0,1,0), z);
    if (rd_len(x) < 1e-6f) x = rd_cross(rd_v(1,0,0), z);
    x = rd_norm(x);
    return rd_qbasis(x, rd_cross(z, x), z);
}
static RdQuat rd_frame_y(RdVec x_hint, RdVec y)   /* foot: segment is +Y */
{
    y = rd_norm(y);
    if (rd_len(y) < 0.5f) y = rd_v(0,1,0);
    RdVec x = rd_sub(x_hint, rd_scale(y, rd_dot(x_hint, y)));
    if (rd_len(x) < 1e-6f) x = rd_cross(y, rd_v(0,0,1));
    if (rd_len(x) < 1e-6f) x = rd_cross(y, rd_v(1,0,0));
    x = rd_norm(x);
    return rd_qbasis(x, y, rd_cross(x, y));
}
/* Bend-plane normal of a two-segment limb, signed so elbow flexion is
 * +X (cross(upper, fore)) and knee flexion -X (cross(shin, thigh)).
 * Near-straight limbs have no reliable plane -- a few mm of snapshot
 * noise swings the normal wildly -- so below ~6 degrees of bend the
 * flattened hip-right is used instead (measured over 302 upright
 * retail skeleton-1 FK samples: a 0.02 sine threshold let hip twist
 * reach 114 degrees on near-straight legs, 0.10 keeps every hip
 * within ~9 degrees of its limits). */
static RdVec rd_hinge_axis(RdVec first, RdVec second, RdVec right)
{
    RdVec h = rd_cross(rd_norm(first), rd_norm(second));
    return rd_len(h) > 0.10f ? rd_norm(h) : right;
}
static void rd_seed_frames(const RdVec p[RD_BONES], RdQuat q[RD_BODIES])
{
    RdVec hip = rd_sub(p[28], p[23]), sho = rd_sub(p[14], p[8]);
    RdVec right = rd_v(hip.x, hip.y, 0.0f);
    right = rd_len(right) > 0.05f ? rd_norm(right) : rd_v(1,0,0);
    if (rd_len(hip) < 0.05f) hip = right;
    if (rd_len(sho) < 0.05f) sho = hip;
    RdVec pelvis_z = rd_sub(p[2], p[0]), chest_z = rd_sub(p[4], p[1]);
    RdVec spine_x = rd_add(rd_norm(hip), rd_norm(sho));
    q[0] = rd_frame_z(hip, pelvis_z);
    q[1] = rd_frame_z(rd_len(spine_x) > 0.2f ? spine_x : hip,
                      rd_add(rd_norm(pelvis_z), rd_norm(chest_z)));
    q[2] = rd_frame_z(sho, chest_z);
    q[3] = rd_frame_z(sho, rd_sub(p[5], p[4]));
    static const int arm[2][7] = { {4,5,6, 8,9,10,12}, {7,8,9, 14,15,16,18} };
    static const int leg[2][7] = { {10,11,12, 23,24,25,27}, {13,14,15, 28,29,30,32} };
    for (int i = 0; i < 2; i++) {
        const int *a = arm[i], *l = leg[i];
        RdVec upper = rd_sub(p[a[4]], p[a[3]]), fore = rd_sub(p[a[5]], p[a[4]]);
        RdVec h = rd_hinge_axis(upper, fore, right);
        q[a[0]] = rd_frame_z(h, rd_scale(upper, -1.0f));
        q[a[1]] = rd_frame_z(h, rd_scale(fore, -1.0f));
        q[a[2]] = rd_frame_z(h, rd_sub(p[a[5]], p[a[6]]));
        RdVec thigh = rd_sub(p[l[4]], p[l[3]]), shin = rd_sub(p[l[5]], p[l[4]]);
        h = rd_hinge_axis(shin, thigh, right);
        q[l[0]] = rd_frame_z(h, rd_scale(thigh, -1.0f));
        q[l[1]] = rd_frame_z(h, rd_scale(shin, -1.0f));
        q[l[2]] = rd_frame_y(h, rd_sub(p[l[6]], p[l[5]]));
    }
}

/* Seed from 33 world bone translations (metres, absolute coordinates
 * of any magnitude: they are recentred before any float arithmetic
 * beyond the subtraction, which is done in double). Returns 0 (and
 * leaves the sim invalid, RdSim.bad filled) on non-finite/implausible
 * input: fail closed. */
static int rd_init(RdSim *s, const float bones[RD_BONES][3], float ground_z)
{
    memset(s, 0, sizeof(*s));
    s->tone = 1.0f; s->invalid = 1;
    s->bad.reason = RD_INVALID_SEED; s->bad.body = s->bad.joint = -1;
    s->seed_expand_joint = s->seed_expand_axis = -1;
    if (!isfinite(ground_z) || !isfinite(bones[0][0]) ||
        !isfinite(bones[0][1]) || !isfinite(bones[0][2])) return 0;
    s->frame = rd_v(bones[0][0], bones[0][1], ground_z);
    s->ground_z = 0.0f;
    RdVec p[RD_BONES];
    for (int i = 0; i < RD_BONES; i++) {
        p[i] = rd_v((float)((double)bones[i][0] - (double)s->frame.x),
                    (float)((double)bones[i][1] - (double)s->frame.y),
                    (float)((double)bones[i][2] - (double)s->frame.z));
        if (!rd_finite_v(p[i])) { s->bad.body = i; return 0; }
    }
    if (rd_len(rd_sub(p[5], p[0])) < 0.25f || rd_len(rd_sub(p[5], p[0])) > 1.6f)
        return 0;
    s->origin = p[0];
    for (int i = 0; i < RD_BODIES; i++) {
        const RdBodyDef *d = &rd_body_defs[i];
        float l = rd_len(rd_sub(p[d->b], p[d->a]));
        if (l < 0.02f || l > 0.9f) { s->bad.body = i; s->bad.dist = l; return 0; }
    }
    RdQuat frames[RD_BODIES];
    rd_seed_frames(p, frames);
    for (int i = 0; i < RD_BODIES; i++) {
        const RdBodyDef *d = &rd_body_defs[i];
        RdBody *b = &s->b[i];
        b->frame = s->frame;
        b->pos = b->prev = b->seed_pos = rd_scale(rd_add(p[d->a], p[d->b]), 0.5f);
        b->q = b->qprev = b->seed_q = frames[i];
        b->a_local = rd_qrot(rd_qinv(b->q), rd_sub(p[d->a], b->pos));
        b->b_local = rd_qrot(rd_qinv(b->q), rd_sub(p[d->b], b->pos));
        b->inv_mass = 1.0f / d->mass;
        float inertia = d->mass * (d->eff_len*d->eff_len/12.0f + d->radius*d->radius*0.5f);
        b->inv_inertia = 1.0f / inertia;
        b->radius = d->radius; b->radius_a = d->radius_a;
        b->radius_b = d->radius_b; b->width = d->width;
    }
    for (int i = 0; i < RD_JOINTS; i++) {
        const RdJointDef *d = &rd_joint_defs[i];
        RdJoint *j = &s->j[i];
        j->parent = d->p; j->child = d->c; j->name = d->name;
        j->anchor_p = rd_qrot(rd_qinv(s->b[d->p].q), rd_sub(p[d->bone], s->b[d->p].pos));
        j->anchor_c = rd_qrot(rd_qinv(s->b[d->c].q), rd_sub(p[d->bone], s->b[d->c].pos));
        for (int k = 0; k < 3; k++) {
            j->lo[k] = d->lim[2*k] * RD_DEG;
            j->hi[k] = d->lim[2*k+1] * RD_DEG;
        }
        j->seed_rel = rd_qnorm(rd_qmul(rd_qinv(s->b[d->p].q), s->b[d->c].q));
        /* Include the observed seed angle (see header): widening one
         * axis to the angle the soldier is already at cannot create a
         * pose the retail animation did not reach, and refusing it
         * snaps the limb through the difference in one substep, which
         * PBD then reads back as velocity. */
        RdVec rv = rd_rv_near_box(rd_rv_of(j->seed_rel), j->lo, j->hi);
        float v[3] = { rv.x, rv.y, rv.z };
        for (int k = 0; k < 3; k++) {
            float need = v[k] < j->lo[k] ? j->lo[k]-v[k]
                       : v[k] > j->hi[k] ? v[k]-j->hi[k] : 0.0f;
            if (need / RD_DEG > s->seed_expand_deg) {
                s->seed_expand_deg = need / RD_DEG;
                s->seed_expand_joint = i; s->seed_expand_axis = k;
            }
            if (v[k] < j->lo[k]) j->lo[k] = v[k];
            if (v[k] > j->hi[k]) j->hi[k] = v[k];
        }
    }
    for (int i = 0; i < RD_JOINTS; i++) {
        s->adj_mask[s->j[i].parent] |= 1u << s->j[i].child;
        s->adj_mask[s->j[i].child] |= 1u << s->j[i].parent;
    }
    s->invalid = 0;
    s->bad.reason = RD_OK;
    return 1;
}

/* Capped hit impulse: mostly chest/pelvis, some whole body, so the
 * corpse tips and folds instead of translating like a crate. Speed is
 * a velocity delta in m/s, already capped by the caller and re-capped
 * here. No body-part claim is made anywhere upstream. */
static void rd_impulse(RdSim *s, RdVec dir, float speed)
{
    dir = rd_norm(dir);
    speed = rd_clampf(speed, 0.0f, 3.0f);
    if (rd_len(dir) < 0.5f || speed <= 0.0f) return;
    for (int i = 0; i < RD_BODIES; i++)
        s->b[i].vel = rd_add(s->b[i].vel, rd_scale(dir, speed*0.35f));
    s->b[2].vel = rd_add(s->b[2].vel, rd_scale(dir, speed*0.85f));
    s->b[3].vel = rd_add(s->b[3].vel, rd_scale(dir, speed*0.55f));
    s->b[0].vel = rd_add(s->b[0].vel, rd_scale(dir, speed*0.25f));
    s->sleeping = 0; s->quiet_for = 0.0f;
}
static void rd_add_velocity(RdSim *s, RdVec v)
{
    float l = rd_len(v);
    if (!isfinite(l)) return;
    if (l > 4.0f) v = rd_scale(v, 4.0f/l);
    for (int i = 0; i < RD_BODIES; i++) s->b[i].vel = rd_add(s->b[i].vel, v);
}

/* Generalised inverse mass of body b at offset r along unit n. */
static float rd_w(const RdBody *b, RdVec r, RdVec n)
{
    RdVec c = rd_cross(r, n);
    return b->inv_mass + b->inv_inertia * rd_dot(c, c);
}
static void rd_move(RdBody *b, RdVec r, RdVec corr)
{
    b->pos = rd_add(b->pos, rd_scale(corr, b->inv_mass));
    b->q = rd_qnorm(rd_qmul(rd_qfrom_rv(rd_scale(rd_cross(r, corr), b->inv_inertia)), b->q));
}
/* Push point (b1,r1) and (b2,r2) apart/together by vector c applied
 * to b1's point minus b2's (b2 may be NULL: immovable). */
static void rd_project(RdBody *b1, RdVec r1, RdBody *b2, RdVec r2, RdVec c, float stiff)
{
    float l = rd_len(c);
    if (l < 1e-9f) return;
    RdVec n = rd_scale(c, 1.0f/l);
    float w = rd_w(b1, r1, n) + (b2 ? rd_w(b2, r2, n) : 0.0f);
    if (w < 1e-12f) return;
    RdVec corr = rd_scale(c, stiff / w);
    rd_move(b1, r1, corr);
    if (b2) rd_move(b2, r2, rd_scale(corr, -1.0f));
}
static RdVec rd_point(const RdBody *b, RdVec local)
{ return rd_add(b->pos, rd_qrot(b->q, local)); }

static void rd_solve_joint(RdSim *s, RdJoint *j, float tone_step)
{
    RdBody *p = &s->b[j->parent], *c = &s->b[j->child];
    /* Ball joint. */
    RdVec rp = rd_qrot(p->q, j->anchor_p), rc = rd_qrot(c->q, j->anchor_c);
    rd_project(p, rp, c, rc, rd_sub(rd_add(c->pos, rc), rd_add(p->pos, rp)), 1.0f);
    /* Anatomical limits on the relative rotation vector. Rotation-
     * vector component clamping couples swing and twist slightly at
     * extreme shoulder poses. rd_rv_near_box first, or the 180-degree
     * representation flip reads as a huge violation (see there). */
    RdQuat rel = rd_qnorm(rd_qmul(rd_qinv(p->q), c->q));
    RdVec rv = rd_rv_near_box(rd_rv_of(rel), j->lo, j->hi);
    RdVec cl = rd_v(rd_clampf(rv.x, j->lo[0], j->hi[0]),
                    rd_clampf(rv.y, j->lo[1], j->hi[1]),
                    rd_clampf(rv.z, j->lo[2], j->hi[2]));
    float wp = p->inv_inertia, wc = c->inv_inertia;
    if (rd_len(rd_sub(cl, rv)) > 1e-7f) {
        RdQuat want = rd_qfrom_rv(cl);
        RdVec err = rd_qrot(p->q, rd_rv_of(rd_qmul(want, rd_qinv(rel))));
        c->q = rd_qnorm(rd_qmul(rd_qfrom_rv(rd_scale(err, 0.85f*wc/(wp+wc))), c->q));
        p->q = rd_qnorm(rd_qmul(rd_qfrom_rv(rd_scale(err, -0.85f*wp/(wp+wc))), p->q));
    }
    /* Fading muscle tone: a weak motor toward the seed relative pose,
     * so the body resists for a fraction of a second, then goes limp.
     * Never strong enough to hold a body up against gravity. */
    if (tone_step > 0.0f) {
        rel = rd_qnorm(rd_qmul(rd_qinv(p->q), c->q));
        RdVec err = rd_qrot(p->q, rd_rv_of(rd_qmul(j->seed_rel, rd_qinv(rel))));
        if (rd_len(err) > 1e-6f) {
            c->q = rd_qnorm(rd_qmul(rd_qfrom_rv(rd_scale(err, tone_step*wc/(wp+wc))), c->q));
            p->q = rd_qnorm(rd_qmul(rd_qfrom_rv(rd_scale(err, -tone_step*wp/(wp+wc))), p->q));
        }
    }
}

static void rd_closest_seg(RdVec p1, RdVec q1, RdVec p2, RdVec q2, RdVec *o1, RdVec *o2)
{
    RdVec d1 = rd_sub(q1,p1), d2 = rd_sub(q2,p2), r = rd_sub(p1,p2);
    float a=rd_dot(d1,d1), e=rd_dot(d2,d2), f=rd_dot(d2,r), c=rd_dot(d1,r), b=rd_dot(d1,d2);
    float den = a*e - b*b;
    float s = den > 1e-12f ? rd_clampf((b*f - c*e)/den, 0.0f, 1.0f) : 0.0f;
    float t = e > 1e-12f ? (b*s + f)/e : 0.0f;
    if (t < 0.0f) { t = 0.0f; s = a > 1e-12f ? rd_clampf(-c/a, 0.0f, 1.0f) : 0.0f; }
    else if (t > 1.0f) { t = 1.0f; s = a > 1e-12f ? rd_clampf((b-c)/a, 0.0f, 1.0f) : 0.0f; }
    *o1 = rd_add(p1, rd_scale(d1, s));
    *o2 = rd_add(p2, rd_scale(d2, t));
}
static inline int rd_adjacent(const RdSim *s, int a, int b)
{
    for (int i = 0; i < RD_JOINTS; i++)
        if ((s->j[i].parent==a && s->j[i].child==b) ||
            (s->j[i].parent==b && s->j[i].child==a)) return 1;
    return 0;
}
/* Penetration recovery is rate-limited; new penetration is not.
 * PBD reads any positional correction back as velocity (correction
 * / h), so clearing 4 cm of seed capsule overlap in 1/240 s
 * manufactures ~10 m/s -- but simply capping every correction lets
 * full-stiffness joints drag a resting limb 13 cm through the floor
 * (measured). So each substep budgets the penetration that already
 * existed at its start, shrinking it at RD_RECOVERY_MPS, and the
 * solvers remove everything beyond the budget at full stiffness:
 * an impact (no prior penetration) is stopped dead as before, a
 * seed overlap or a trapped limb eases out over tens of ms, and
 * nothing ever sinks deeper than it started the substep. */
#ifndef RD_RECOVERY_MPS
#define RD_RECOVERY_MPS 0.5f
#endif
static float rd_ground_pen(const RdSim *s, const RdBody *b, int k, RdVec *r_out)
{
    RdVec pts[4] = { b->a_local, b->b_local,
                     rd_v(b->width,0,0), rd_v(-b->width,0,0) };
    float rad[4] = { b->radius_a, b->radius_b, b->radius, b->radius };
    RdVec r = rd_qrot(b->q, pts[k]);
    if (r_out) *r_out = r;
    return s->ground_z + rad[k] - (b->pos.z + r.z);
}
static float rd_self_overlap(const RdSim *s, int a, int b, RdVec *o1, RdVec *o2)
{
    const RdBody *A = &s->b[a], *B = &s->b[b];
    rd_closest_seg(rd_point(A,A->a_local), rd_point(A,A->b_local),
                   rd_point(B,B->a_local), rd_point(B,B->b_local), o1, o2);
    return (A->radius + B->radius) * 0.82f - rd_len(rd_sub(*o1, *o2));
}
static int rd_self_pair(const RdSim *s, int a, int b)
{
    /* Adjacent segments and the torso stack are anatomically allowed
     * to touch; capsule radii there would fight the joints. */
    return !(s->adj_mask[a] & (1u << b)) && !(a < 4 && b < 4);
}
static void rd_contact_budgets(RdSim *s, float h)
{
    float ease = RD_RECOVERY_MPS * h;
    for (int i = 0; i < RD_BODIES; i++)
        for (int k = 0; k < (s->b[i].width > 0.0f ? 4 : 2); k++) {
            float pen = rd_ground_pen(s, &s->b[i], k, NULL);
            s->ground_allow[i][k] = pen > ease ? pen - ease : 0.0f;
        }
    for (int a = 0; a < RD_BODIES; a++)
        for (int b = a+1; b < RD_BODIES; b++) {
            RdVec o1, o2;
            float ov = rd_self_pair(s, a, b) ? rd_self_overlap(s, a, b, &o1, &o2) : 0.0f;
            s->self_allow[a][b] = ov > ease ? ov - ease : 0.0f;
        }
}
static void rd_solve_self(RdSim *s)
{
    for (int a = 0; a < RD_BODIES; a++)
        for (int b = a+1; b < RD_BODIES; b++) {
            if (!rd_self_pair(s, a, b)) continue;
            RdBody *A = &s->b[a], *B = &s->b[b];
            RdVec o1, o2;
            float excess = rd_self_overlap(s, a, b, &o1, &o2) - s->self_allow[a][b];
            if (excess <= 0.0f) continue;
            RdVec d = rd_sub(o1, o2);
            float dist = rd_len(d);
            RdVec n = dist > 1e-7f ? rd_scale(d, 1.0f/dist) : rd_v(1,0,0);
            rd_project(A, rd_sub(o1,A->pos), B, rd_sub(o2,B->pos),
                       rd_scale(n, excess), 0.7f);
        }
}
static void rd_solve_ground(RdSim *s)
{
    for (int i = 0; i < RD_BODIES; i++) {
        RdBody *b = &s->b[i];
        int n = b->width > 0.0f ? 4 : 2;
        for (int k = 0; k < n; k++) {
            RdVec r;
            float pen = rd_ground_pen(s, b, k, &r);
            if (pen <= 0.0f) continue;
            b->contact = 1; s->contacts++;
            if (pen > s->ground_allow[i][k])
                rd_project(b, r, NULL, rd_v(0,0,0),
                           rd_v(0,0,pen - s->ground_allow[i][k]), 1.0f);
        }
    }
}

static void rd_record_invalid(RdSim *s, int reason, int body)
{
    s->invalid = 1;
    RdInvalid *d = &s->bad;
    memset(d, 0, sizeof(*d));
    d->reason = reason; d->body = body; d->joint = -1; d->axis = -1;
    d->time = s->time;
    if (body >= 0) {
        d->pos = s->b[body].pos; d->vel = s->b[body].vel;
        d->angvel = s->b[body].angvel;
        d->dist = rd_len(rd_sub(s->b[body].pos, s->origin));
    }
    for (int j = 0; j < RD_JOINTS; j++) {
        const RdBody *pp = &s->b[s->j[j].parent], *c = &s->b[s->j[j].child];
        float gap = rd_len(rd_sub(rd_point(pp, s->j[j].anchor_p),
                                  rd_point(c, s->j[j].anchor_c)));
        if (isfinite(gap) && gap > d->gap) d->gap = gap;
        RdVec rv = rd_rv_near_box(rd_rv_of(rd_qmul(rd_qinv(pp->q), c->q)),
                                  s->j[j].lo, s->j[j].hi);
        float v[3] = { rv.x, rv.y, rv.z };
        for (int k = 0; k < 3; k++) {
            float viol = v[k] < s->j[j].lo[k] ? s->j[j].lo[k]-v[k]
                       : v[k] > s->j[j].hi[k] ? v[k]-s->j[j].hi[k] : 0.0f;
            if (viol / RD_DEG > d->violation_deg) {
                d->violation_deg = viol / RD_DEG; d->joint = j; d->axis = k;
            }
        }
    }
}

/* One fixed step (call at 30 Hz). 32 substeps x 3 constraint passes:
 * XPBD wants small substeps, not many iterations -- at the original
 * 8x6, 3 of 302 upright retail samples whipped a hand to the 12 m/s
 * cap with 20-27 mm joint gaps when a limb was trapped between a
 * limit, self-collision and the floor, and 8x12 made it worse.
 * Tone and contact friction are per-second rates, so they no longer
 * change strength with the substep count (the old per-substep 0.82 /
 * 0.86 factors and 0.010 tone step, preserved at their 240 Hz rates).
 * Returns 0 when validation fails: caller must hand the corpse back
 * to retail and never write this pose. */
static int rd_step(RdSim *s, float dt)
{
    if (s->invalid) return 0;
    if (s->sleeping) { s->time += dt; return 1; }
    dt = rd_clampf(dt, 0.001f, 0.05f);
    const int sub = 32, iters = 3;
    float h = dt / (float)sub;
    float vel_damp = expf(-0.12f*h), ang_damp = expf(-0.6f*h);
    float friction = expf(-47.6f*h), contact_ang = expf(-36.2f*h);
    float joint_damp = 1.0f - expf(-5.0f*h);
    for (int u = 0; u < sub; u++) {
        rd_contact_budgets(s, h);
        s->time += h;
        s->tone = expf(-s->time / 0.28f);       /* limp after ~0.8 s */
        for (int i = 0; i < RD_BODIES; i++) {
            RdBody *b = &s->b[i];
            b->contact = 0;
            b->vel.z -= 9.81f * h;
            b->vel = rd_scale(b->vel, vel_damp);
            b->angvel = rd_scale(b->angvel, ang_damp);
            b->prev = b->pos; b->qprev = b->q;
            b->pos = rd_add(b->pos, rd_scale(b->vel, h));
            b->q = rd_qnorm(rd_qmul(rd_qfrom_rv(rd_scale(b->angvel, h)), b->q));
        }
        float tone_step = s->tone * 2.4f * h;
        for (int it = 0; it < iters; it++) {
            for (int i = 0; i < RD_JOINTS; i++)
                rd_solve_joint(s, &s->j[i], it == 0 ? tone_step : 0.0f);
            if (it >= 2) rd_solve_self(s);
            rd_solve_ground(s);
        }
        for (int i = 0; i < RD_BODIES; i++) {
            RdBody *b = &s->b[i];
            b->vel = rd_scale(rd_sub(b->pos, b->prev), 1.0f/h);
            b->angvel = rd_scale(rd_rv_of(rd_qmul(b->q, rd_qinv(b->qprev))), 1.0f/h);
            float vl = rd_len(b->vel), al = rd_len(b->angvel);
            if (vl > 12.0f) b->vel = rd_scale(b->vel, 12.0f/vl);
            if (al > 25.0f) b->angvel = rd_scale(b->angvel, 25.0f/al);
            if (b->contact) {                   /* ground friction */
                b->vel.x *= friction; b->vel.y *= friction;
                if (b->vel.z < 0.0f) b->vel.z = 0.0f;
                b->angvel = rd_scale(b->angvel, contact_ang);
            }
        }
        /* Joint angular damping (5/s, inertia-weighted): flesh and
         * joint capsules, not free bearings. Without it a trapped
         * hand oscillates at 2-8 rad/s indefinitely and the sim
         * never sleeps (measured, retail clip 66). */
        for (int j = 0; j < RD_JOINTS; j++) {
            RdBody *pp = &s->b[s->j[j].parent], *cc = &s->b[s->j[j].child];
            RdVec rel = rd_sub(cc->angvel, pp->angvel);
            float wp = pp->inv_inertia, wc = cc->inv_inertia;
            cc->angvel = rd_sub(cc->angvel, rd_scale(rel, joint_damp*wc/(wp+wc)));
            pp->angvel = rd_add(pp->angvel, rd_scale(rel, joint_damp*wp/(wp+wc)));
        }
    }
    float fastest = 0.0f, spin = 0.0f;
    for (int i = 0; i < RD_BODIES; i++) {
        RdBody *b = &s->b[i];
        if (!rd_finite_v(b->pos) || !rd_finite_v(b->vel) ||
            !rd_finite_v(b->angvel)) {
            rd_record_invalid(s, RD_INVALID_NONFINITE, i); return 0;
        }
        if (rd_len(rd_sub(b->pos, s->origin)) > 12.0f) {
            rd_record_invalid(s, RD_INVALID_RANGE, i); return 0;
        }
        if (b->pos.z < s->ground_z - 1.0f) {
            rd_record_invalid(s, RD_INVALID_BELOW_GROUND, i); return 0;
        }
        if (rd_len(b->vel) > fastest) fastest = rd_len(b->vel);
        if (rd_len(b->angvel) > spin) spin = rd_len(b->angvel);
    }
    if ((s->time > 0.8f && fastest < 0.09f && spin < 0.35f) ||
        (s->time > 3.5f && fastest < 0.30f && spin < 1.0f)) {
        s->quiet_for += dt;
        if (s->quiet_for > 0.5f) {
            s->sleeping = 1;
            for (int i = 0; i < RD_BODIES; i++)
                s->b[i].vel = s->b[i].angvel = rd_v(0,0,0);
        }
    } else s->quiet_for = 0.0f;
    return 1;
}

/* World delta of a body since seed: p' = R*(p-seed_pos)+pos. Palette
 * writeback applies this to the exact seed palette, so no bone-local
 * frame convention has to be guessed. Seed and result are ABSOLUTE;
 * the local frame is removed/restored in double, so a sim at
 * z = 42581 m maps as precisely as one at the origin (the float
 * wrapper still rounds its return value to float32 spacing there,
 * ~4 mm -- prefer rd_body_map_d for writeback). */
static RdQuat rd_body_delta(const RdBody *b)
{ return rd_qnorm(rd_qmul(b->q, rd_qinv(b->seed_q))); }
static void rd_body_map_d(const RdBody *b, const double seed_world[3],
                          double out[3])
{
    RdVec local = rd_v((float)(seed_world[0] - (double)b->frame.x),
                       (float)(seed_world[1] - (double)b->frame.y),
                       (float)(seed_world[2] - (double)b->frame.z));
    RdVec m = rd_add(b->pos, rd_qrot(rd_body_delta(b),
                                     rd_sub(local, b->seed_pos)));
    out[0] = (double)b->frame.x + (double)m.x;
    out[1] = (double)b->frame.y + (double)m.y;
    out[2] = (double)b->frame.z + (double)m.z;
}
static inline RdVec rd_body_map(const RdBody *b, RdVec seed_p)
{
    double seed[3] = { seed_p.x, seed_p.y, seed_p.z }, out[3];
    rd_body_map_d(b, seed, out);
    return rd_v((float)out[0], (float)out[1], (float)out[2]);
}
/* Absolute coordinates of a local sim position, for logging. */
static inline void rd_to_world_d(const RdSim *s, RdVec local, double out[3])
{
    out[0] = (double)s->frame.x + (double)local.x;
    out[1] = (double)s->frame.y + (double)local.y;
    out[2] = (double)s->frame.z + (double)local.z;
}
static inline RdVec rd_joint_rv_deg(const RdSim *s, int j)
{
    RdVec r = rd_rv_near_box(
        rd_rv_of(rd_qmul(rd_qinv(s->b[s->j[j].parent].q), s->b[s->j[j].child].q)),
        s->j[j].lo, s->j[j].hi);
    return rd_scale(r, 1.0f/RD_DEG);
}
static inline float rd_joint_gap(const RdSim *s, int j)
{
    const RdBody *p=&s->b[s->j[j].parent], *c=&s->b[s->j[j].child];
    return rd_len(rd_sub(rd_point(p,s->j[j].anchor_p), rd_point(c,s->j[j].anchor_c)));
}
#endif
