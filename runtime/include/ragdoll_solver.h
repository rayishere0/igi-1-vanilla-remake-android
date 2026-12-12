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
 * relative rotation. A body's seed orientation is the character frame
 * swung (shortest arc, no invented twist) so its neutral segment
 * direction matches the observed bone segment. Limits are therefore
 * relative to anatomical neutral, not to the death pose. Twist of a
 * posed limb is unobservable from bone translations alone and is
 * seeded as neutral twist -- stated, not hidden.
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
    float inv_mass, inv_inertia, radius, width;
    int contact;
} RdBody;

typedef struct RdJoint {
    int parent, child;
    RdVec anchor_p, anchor_c;     /* local anchors, exact at seed */
    float lo[3], hi[3];           /* rotation-vector limits, radians */
    RdQuat seed_rel;              /* muscle-tone target */
    const char *name;
} RdJoint;

typedef struct RdSim {
    RdBody b[RD_BODIES];
    RdJoint j[RD_JOINTS];
    float ground_z, time, tone;   /* tone 1 at death, fades out */
    RdVec origin;
    int sleeping, invalid;
    float quiet_for;
    unsigned contacts;
} RdSim;

/* bone_a, bone_b, mass kg, capsule radius, half width (torso side
 * points), effective length for inertia, neutral segment direction in
 * character space. Masses: standard segment fractions of ~78 kg. */
typedef struct RdBodyDef {
    int a, b; float mass, radius, width, eff_len; RdVec neutral;
    const char *name;
} RdBodyDef;
static const RdBodyDef rd_body_defs[RD_BODIES] = {
    { 0, 1, 11.0f, .14f, .13f, .36f, {0,0, 1}, "pelvis" },
    { 1, 3, 10.0f, .13f, .12f, .40f, {0,0, 1}, "spine" },
    { 3, 4, 12.0f, .15f, .17f, .42f, {0,0, 1}, "chest" },
    { 4, 5,  5.0f, .11f, .00f, .26f, {0,0, 1}, "head" },
    { 8, 9,  2.2f, .065f,.00f, .28f, {0,0,-1}, "l_upper_arm" },
    { 9,10,  1.4f, .055f,.00f, .26f, {0,0,-1}, "l_forearm" },
    {10,12,  0.5f, .045f,.00f, .16f, {0,0,-1}, "l_hand" },
    {14,15,  2.2f, .065f,.00f, .28f, {0,0,-1}, "r_upper_arm" },
    {15,16,  1.4f, .055f,.00f, .26f, {0,0,-1}, "r_forearm" },
    {16,18,  0.5f, .045f,.00f, .16f, {0,0,-1}, "r_hand" },
    {23,24,  7.5f, .095f,.00f, .44f, {0,0,-1}, "l_thigh" },
    {24,25,  3.6f, .070f,.00f, .45f, {0,0,-1}, "l_shin" },
    {25,27,  1.1f, .050f,.00f, .22f, {0,1, 0}, "l_foot" },
    {28,29,  7.5f, .095f,.00f, .44f, {0,0,-1}, "r_thigh" },
    {29,30,  3.6f, .070f,.00f, .45f, {0,0,-1}, "r_shin" },
    {30,32,  1.1f, .050f,.00f, .22f, {0,1, 0}, "r_foot" },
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

/* Seed from 33 world bone translations (metres). Returns 0 (and leaves
 * the sim invalid) on non-finite/implausible input: fail closed. */
static int rd_init(RdSim *s, const float bones[RD_BONES][3], float ground_z)
{
    memset(s, 0, sizeof(*s));
    s->ground_z = ground_z; s->tone = 1.0f; s->invalid = 1;
    RdVec p[RD_BONES];
    for (int i = 0; i < RD_BONES; i++) {
        p[i] = rd_v(bones[i][0], bones[i][1], bones[i][2]);
        if (!rd_finite_v(p[i])) return 0;
    }
    if (rd_len(rd_sub(p[5], p[0])) < 0.25f || rd_len(rd_sub(p[5], p[0])) > 1.6f)
        return 0;
    s->origin = p[0];
    /* Character frame from the hip line, flattened. */
    RdVec right = rd_sub(p[28], p[23]); right.z = 0.0f;
    if (rd_len(right) < 0.05f) right = rd_v(1,0,0);
    right = rd_norm(right);
    RdVec up = rd_v(0,0,1), fwd = rd_cross(up, right);
    RdQuat qc = rd_qbasis(right, fwd, up);
    for (int i = 0; i < RD_BODIES; i++) {
        const RdBodyDef *d = &rd_body_defs[i];
        RdBody *b = &s->b[i];
        RdVec seg = rd_sub(p[d->b], p[d->a]);
        if (rd_len(seg) < 0.02f || rd_len(seg) > 0.9f) return 0;
        b->pos = b->prev = b->seed_pos = rd_scale(rd_add(p[d->a], p[d->b]), 0.5f);
        b->q = b->qprev = b->seed_q = rd_qnorm(rd_qmul(
            rd_qswing(rd_qrot(qc, d->neutral), rd_norm(seg)), qc));
        b->a_local = rd_qrot(rd_qinv(b->q), rd_sub(p[d->a], b->pos));
        b->b_local = rd_qrot(rd_qinv(b->q), rd_sub(p[d->b], b->pos));
        b->inv_mass = 1.0f / d->mass;
        float inertia = d->mass * (d->eff_len*d->eff_len/12.0f + d->radius*d->radius*0.5f);
        b->inv_inertia = 1.0f / inertia;
        b->radius = d->radius; b->width = d->width;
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
    }
    s->invalid = 0;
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
     * extreme shoulder poses; it cannot pass a limit on any axis,
     * which is the acceptance property that matters here. */
    RdQuat rel = rd_qnorm(rd_qmul(rd_qinv(p->q), c->q));
    RdVec rv = rd_rv_of(rel);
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
static int rd_adjacent(const RdSim *s, int a, int b)
{
    for (int i = 0; i < RD_JOINTS; i++)
        if ((s->j[i].parent==a && s->j[i].child==b) ||
            (s->j[i].parent==b && s->j[i].child==a)) return 1;
    return 0;
}
static void rd_solve_self(RdSim *s)
{
    for (int a = 0; a < RD_BODIES; a++)
        for (int b = a+1; b < RD_BODIES; b++) {
            if (rd_adjacent(s, a, b)) continue;
            /* Torso stack and same-side hand/upper-arm are anatomically
             * allowed to touch; capsule radii there would fight the
             * joints, so only cross limbs / limb-vs-trunk collide. */
            if (a < 4 && b < 4) continue;
            RdBody *A = &s->b[a], *B = &s->b[b];
            RdVec o1, o2;
            rd_closest_seg(rd_point(A,A->a_local), rd_point(A,A->b_local),
                           rd_point(B,B->a_local), rd_point(B,B->b_local), &o1, &o2);
            RdVec d = rd_sub(o1, o2);
            float dist = rd_len(d), want = (A->radius + B->radius) * 0.82f;
            if (dist >= want) continue;
            RdVec n = dist > 1e-7f ? rd_scale(d, 1.0f/dist) : rd_v(1,0,0);
            rd_project(A, rd_sub(o1,A->pos), B, rd_sub(o2,B->pos),
                       rd_scale(n, want-dist), 0.7f);
        }
}
static void rd_solve_ground(RdSim *s)
{
    for (int i = 0; i < RD_BODIES; i++) {
        RdBody *b = &s->b[i];
        RdVec pts[4] = { b->a_local, b->b_local,
                         rd_v(b->width,0,0), rd_v(-b->width,0,0) };
        int n = b->width > 0.0f ? 4 : 2;
        for (int k = 0; k < n; k++) {
            RdVec r = rd_qrot(b->q, pts[k]);
            float pen = s->ground_z + b->radius - (b->pos.z + r.z);
            if (pen > 0.0f) {
                rd_project(b, r, NULL, rd_v(0,0,0), rd_v(0,0,pen), 1.0f);
                b->contact = 1; s->contacts++;
            }
        }
    }
}

/* One fixed step (call at 30 Hz). 8 substeps x 6 constraint passes.
 * Returns 0 when validation fails: caller must hand the corpse back
 * to retail and never write this pose. */
static int rd_step(RdSim *s, float dt)
{
    if (s->invalid) return 0;
    if (s->sleeping) { s->time += dt; return 1; }
    dt = rd_clampf(dt, 0.001f, 0.05f);
    const int sub = 8, iters = 6;
    float h = dt / (float)sub;
    for (int u = 0; u < sub; u++) {
        s->time += h;
        s->tone = expf(-s->time / 0.28f);       /* limp after ~0.8 s */
        for (int i = 0; i < RD_BODIES; i++) {
            RdBody *b = &s->b[i];
            b->contact = 0;
            b->vel.z -= 9.81f * h;
            b->vel = rd_scale(b->vel, expf(-0.12f*h));
            b->angvel = rd_scale(b->angvel, expf(-0.6f*h));
            b->prev = b->pos; b->qprev = b->q;
            b->pos = rd_add(b->pos, rd_scale(b->vel, h));
            b->q = rd_qnorm(rd_qmul(rd_qfrom_rv(rd_scale(b->angvel, h)), b->q));
        }
        float tone_step = s->tone * 0.010f;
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
                b->vel.x *= 0.82f; b->vel.y *= 0.82f;
                if (b->vel.z < 0.0f) b->vel.z = 0.0f;
                b->angvel = rd_scale(b->angvel, 0.86f);
            }
        }
    }
    float fastest = 0.0f, spin = 0.0f;
    for (int i = 0; i < RD_BODIES; i++) {
        RdBody *b = &s->b[i];
        if (!rd_finite_v(b->pos) || !rd_finite_v(b->vel) ||
            rd_len(rd_sub(b->pos, s->origin)) > 12.0f ||
            b->pos.z < s->ground_z - 1.0f) { s->invalid = 1; return 0; }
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
 * frame convention has to be guessed. */
static RdQuat rd_body_delta(const RdBody *b)
{ return rd_qnorm(rd_qmul(b->q, rd_qinv(b->seed_q))); }
static RdVec rd_body_map(const RdBody *b, RdVec seed_p)
{ return rd_add(b->pos, rd_qrot(rd_body_delta(b), rd_sub(seed_p, b->seed_pos))); }
static inline RdVec rd_joint_rv_deg(const RdSim *s, int j)
{
    RdVec r = rd_rv_of(rd_qmul(rd_qinv(s->b[s->j[j].parent].q), s->b[s->j[j].child].q));
    return rd_scale(r, 1.0f/RD_DEG);
}
static inline float rd_joint_gap(const RdSim *s, int j)
{
    const RdBody *p=&s->b[s->j[j].parent], *c=&s->b[s->j[j].child];
    return rd_len(rd_sub(rd_point(p,s->j[j].anchor_p), rd_point(c,s->j[j].anchor_c)));
}
#endif
